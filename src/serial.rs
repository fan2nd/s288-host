use crate::control::{Control, Failure, Link, Operation, Phase, Request, Snapshot};
use crate::editor::{Command, Mode};
use crate::protocol::{encode, take_feedback, Feedback, Setpoint};
use serialport::{ClearBuffer, SerialPort};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const READ_SLICE: Duration = Duration::from_millis(8);
const RESPONSE_WINDOW: Duration = Duration::from_millis(45);

#[derive(Default)]
struct Shared {
    state: Mutex<Control>,
    wake: Condvar,
}

struct Worker {
    shared: Arc<Shared>,
    handle: Mutex<Option<thread::JoinHandle<()>>>,
}

impl Worker {
    fn shutdown(&self) {
        {
            let mut state = self.shared.state.lock().unwrap();
            state.shutdown = true;
            state.disconnect();
            self.shared.wake.notify_one();
        }
        if let Some(handle) = self.handle.lock().unwrap().take() {
            let _ = handle.join();
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[derive(Clone)]
pub struct SerialManager(Arc<Worker>);

type Port = Box<dyn SerialPort>;
type OpenResult = Result<Port, String>;

impl SerialManager {
    pub fn new() -> Self {
        Self::with_opener(|path| {
            serialport::new(path, 6_000_000)
                .data_bits(serialport::DataBits::Eight)
                .flow_control(serialport::FlowControl::None)
                .parity(serialport::Parity::None)
                .stop_bits(serialport::StopBits::One)
                .timeout(READ_SLICE)
                .open()
                .map_err(|e| format!("无法打开 {path} · {e}"))
        })
    }

    fn with_opener(open: impl FnMut(&str) -> OpenResult + Send + 'static) -> Self {
        let shared = Arc::new(Shared::default());
        let worker = shared.clone();
        let handle = thread::Builder::new()
            .name("s288-serial".into())
            .spawn(move || worker.run(open))
            .expect("无法启动串口工作线程");
        Self(Arc::new(Worker {
            shared,
            handle: Mutex::new(Some(handle)),
        }))
    }

    pub fn shutdown(&self) {
        self.0.shutdown();
    }

    pub fn snapshot(&self) -> Snapshot {
        self.0.shared.state.lock().unwrap().view.clone()
    }

    fn update(
        &self,
        action: impl FnOnce(&mut Control) -> Result<(), String>,
    ) -> Result<(), String> {
        let mut state = self.0.shared.state.lock().unwrap();
        action(&mut state)?;
        self.0.shared.wake.notify_one();
        Ok(())
    }

    pub fn refresh(&self) -> Result<(), String> {
        self.update(|s| {
            if s.view.link != Link::Offline {
                return Err("请先断开串口".into());
            }
            s.view.refreshing = true;
            Ok(())
        })
    }

    pub fn connect(&self, path: &str) -> Result<(), String> {
        self.update(|s| s.connect(path))
    }

    pub fn disconnect(&self) -> Result<(), String> {
        self.update(|s| {
            s.disconnect();
            Ok(())
        })
    }

    pub fn scan(&self) -> Result<(), String> {
        self.update(Control::scan)
    }

    pub fn apply(&self, id: u8, mode: Mode, setpoint: Setpoint) -> Result<(), String> {
        let command = Command::new(id, mode, setpoint)?;
        self.update(|s| s.apply(command))
    }

    pub fn switch(&self) -> Result<(), String> {
        self.update(|s| {
            s.switch();
            Ok(())
        })
    }

    pub fn stop(&self, selected: u8) -> Result<(), String> {
        self.update(|s| s.stop(selected))
    }
}

enum Task {
    ListPorts,
    Open(String),
    Exchange(Request),
    Close,
    Exit,
}

impl Shared {
    // 只在决定下一步时持锁。停止无需排在定时任务或普通操作之后。
    fn next(&self) -> Task {
        let mut state = self.state.lock().unwrap();
        loop {
            match state.view.link {
                Link::Offline if state.shutdown => return Task::Exit,
                Link::Offline if state.view.refreshing => return Task::ListPorts,
                Link::Opening => return Task::Open(state.view.port.clone()),
                Link::Closing if !matches!(state.view.phase, Phase::Stopping(_)) => {
                    return Task::Close
                }
                Link::Offline => (),
                Link::Online | Link::Closing => {
                    if let Some(request) = state.request() {
                        if let Some(delay) = state
                            .next_send
                            .and_then(|at| at.checked_duration_since(Instant::now()))
                        {
                            state = self.wake.wait_timeout(state, delay).unwrap().0;
                            continue;
                        }
                        return Task::Exchange(request);
                    }
                }
            }
            state = self.wake.wait(state).unwrap();
        }
    }

    fn run(&self, mut open: impl FnMut(&str) -> OpenResult) {
        let mut port = None;
        loop {
            match self.next() {
                Task::Exit => break,
                Task::ListPorts => {
                    let result = serialport::available_ports();
                    let mut state = self.state.lock().unwrap();
                    state.view.refreshing = false;
                    match result {
                        Ok(ports) => {
                            state.view.ports = ports.into_iter().map(|p| p.port_name).collect();
                            state.view.ports.sort();
                        }
                        Err(e) => state.view.status = format!("读取串口列表失败 · {e}"),
                    }
                }
                Task::Open(path) => match open(&path) {
                    Ok(p) => {
                        port = Some(p);
                        self.state.lock().unwrap().opened();
                    }
                    Err(e) => self.state.lock().unwrap().closed(Some(e)),
                },
                Task::Close => {
                    drop(port.take());
                    self.state.lock().unwrap().closed(None);
                }
                Task::Exchange(request) => {
                    let device = port.as_deref_mut().expect("在线状态必须有串口");
                    let response = self.exchange(device, request);
                    self.state.lock().unwrap().complete(request, response);
                }
            }
        }
    }

    fn exchange(&self, port: &mut dyn SerialPort, req: Request) -> Result<Feedback, Failure> {
        let packet = match req.op {
            Operation::Motion(c) => c.encoded.packet,
            Operation::Stop | Operation::Scan => {
                encode(req.id, Setpoint::default())
                    .map_err(Failure::Io)?
                    .packet
            }
        };
        // 丢弃上一事务残留字节。协议没有请求序号，同 ID 迟到包仍由控制层处理。
        port.clear(ClearBuffer::Input)
            .map_err(|e| Failure::Io(format!("清理接收缓冲失败 · {e}")))?;
        port.set_timeout(READ_SLICE)
            .map_err(|e| Failure::Io(e.to_string()))?;
        if !self.state.lock().unwrap().may_write(req) {
            return Err(Failure::Superseded);
        }
        port.write_all(&packet)
            .map_err(|e| Failure::Io(format!("串口写入失败 · {e}")))?;
        let deadline = Instant::now() + RESPONSE_WINDOW;
        self.state.lock().unwrap().written(req);
        let mut stream = Vec::with_capacity(64);
        let mut buf = [0; 64];
        loop {
            if !self.state.lock().unwrap().current(req) {
                return Err(Failure::Interrupted);
            }
            let remaining = deadline
                .checked_duration_since(Instant::now())
                .ok_or(Failure::Timeout)?;
            if remaining < READ_SLICE {
                port.set_timeout(remaining)
                    .map_err(|e| Failure::Io(e.to_string()))?;
            }
            match port.read(&mut buf) {
                Ok(0) => return Err(Failure::Io("串口已断开".into())),
                Ok(n) => {
                    if Instant::now() >= deadline {
                        return Err(Failure::Timeout);
                    }
                    stream.extend_from_slice(&buf[..n]);
                    while let Some(feedback) = take_feedback(&mut stream) {
                        if feedback.motor_id == req.id {
                            return Ok(feedback);
                        }
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::Interrupted
                    ) => {}
                Err(e) => return Err(Failure::Io(format!("串口读取失败 · {e}"))),
            }
        }
    }
}

#[cfg(all(test, unix))]
#[path = "serial_tests.rs"]
mod tests;
