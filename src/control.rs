use crate::editor::{Command, Mode};
use crate::protocol::{Feedback, MAX_ID};
use std::collections::HashMap;
use std::time::{Duration, Instant};

pub const MOTORS: usize = MAX_ID as usize + 1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Link {
    #[default]
    Offline,
    Opening,
    Online,
    Closing,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    #[default]
    Idle,
    Scanning(u8),
    Sending(u8),
    Running(u8),
    Stopping(u8),
    Unconfirmed(u8),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub feedback: Feedback,
    pub at: Instant,
}

#[derive(Default, Clone, PartialEq)]
pub struct Snapshot {
    pub link: Link,
    pub port: String,
    pub phase: Phase,
    pub status: String,
    pub pending_port: Option<String>,
    pub samples: [Option<Sample>; MOTORS],
    // 断开会使读数失效，但不能替设备清除已报告的故障。
    issues: HashMap<String, [Option<String>; MOTORS]>,
    pub discovered: [bool; MOTORS],
    pub count: u64,
    pub sent: HashMap<(u8, Mode), Command>,
    pub ports: Vec<String>,
    pub refreshing: bool,
}

impl Snapshot {
    pub fn issue(&self, id: u8) -> Option<&str> {
        self.issues.get(&self.port)?[id as usize].as_deref()
    }

    pub fn can_apply(&self, id: u8) -> bool {
        self.link == Link::Online
            && id <= MAX_ID
            && (self.phase == Phase::Idle || self.phase == Phase::Running(id))
            && self.issue(id).is_none()
    }

    pub fn can_stop(&self) -> bool {
        self.link == Link::Online
            && !matches!(self.phase, Phase::Stopping(_))
            && self.pending_port.as_ref().is_none_or(|p| p == &self.port)
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Operation {
    Scan,
    Motion(Command),
    Stop,
}

#[derive(Clone, Copy, Debug)]
pub struct Request {
    pub id: u8,
    pub op: Operation,
    pub revision: u64,
}

#[derive(Debug)]
pub enum Failure {
    Superseded,
    Timeout,
    Interrupted,
    Io(String),
}

impl Failure {
    fn message(self) -> String {
        match self {
            Self::Superseded => "写入前已被替换".into(),
            Self::Timeout => "反馈超时".into(),
            Self::Interrupted => "前一指令回包未确认".into(),
            Self::Io(msg) => msg,
        }
    }
}

pub fn device_issue(f: Feedback) -> String {
    if f.timeout {
        "设备超时保护已触发，请在设备侧处理".into()
    } else if f.error != 0 {
        format!("设备故障 0x{:08X}", f.error)
    } else {
        format!("设备模式异常（{}）", f.mode)
    }
}

#[derive(Default)]
pub struct Control {
    pub view: Snapshot,
    pub shutdown: bool,
    pub next_send: Option<Instant>,
    command: Option<Command>,
    revision: u64,
    // 被打断或丢失回包时，紧接着的停止窗口可能收到上一次的同 ID 状态。
    uncertain: Option<String>,
    close_error: Option<String>,
}

impl Control {
    pub fn connect(&mut self, path: &str) -> Result<(), String> {
        if self.view.link != Link::Offline || path.is_empty() || self.shutdown {
            return Err("请选择可用串口".into());
        }
        self.revision += 1;
        self.view.port = path.into();
        self.view.link = Link::Opening;
        self.view.status = format!("正在打开 {path}");
        Ok(())
    }

    pub fn opened(&mut self) {
        if self.view.link == Link::Opening {
            self.view.link = Link::Online;
            self.view.status = "串口已打开 · 未探测".into();
        }
    }

    pub fn disconnect(&mut self) {
        if self.view.link == Link::Offline {
            return;
        }
        self.switch();
        if matches!(self.view.phase, Phase::Scanning(_)) {
            self.cancel_scan();
        }
        self.view.link = Link::Closing;
    }

    pub fn closed(&mut self, error: Option<String>) {
        let v = &mut self.view;
        v.link = Link::Offline;
        v.samples = [None; MOTORS];
        v.discovered = [false; MOTORS];
        v.sent.clear();
        v.count = 0;
        if let Some(reason) = error.or(self.close_error.take()) {
            v.status = reason;
        } else if !matches!(v.phase, Phase::Unconfirmed(_)) {
            v.status = "已断开串口".into();
        }
    }

    pub fn scan(&mut self) -> Result<(), String> {
        if self.view.link != Link::Online || self.view.phase != Phase::Idle {
            return Err("请先连接串口并结束控制".into());
        }
        self.view.phase = Phase::Scanning(0);
        self.view.discovered = [false; MOTORS];
        self.view.status = "正在扫描".into();
        Ok(())
    }

    fn cancel_scan(&mut self) {
        self.revision += 1;
        self.view.phase = Phase::Idle;
        self.view.status = "已取消扫描".into();
    }

    pub fn apply(&mut self, command: Command) -> Result<(), String> {
        if !self.view.can_apply(command.id) {
            return Err("当前无法下发，请核对串口、设备和停止状态".into());
        }
        self.command = Some(command);
        self.next_send = None;
        self.view.phase = Phase::Sending(command.id);
        self.view.status = format!("正在向 ID {} 下发", command.id);
        Ok(())
    }

    fn begin_stop(&mut self, id: u8) {
        self.revision += 1;
        self.command = None;
        self.next_send = None;
        self.view.phase = Phase::Stopping(id);
        self.view.status = format!("正在停止 ID {id}");
    }

    pub fn switch(&mut self) {
        if let Phase::Running(id) | Phase::Sending(id) = self.view.phase {
            self.begin_stop(id);
        }
    }

    pub fn stop(&mut self, selected: u8) -> Result<(), String> {
        if !self.view.can_stop() {
            return Err("请在原串口重试停止".into());
        }
        match self.view.phase {
            Phase::Scanning(_) => self.cancel_scan(),
            Phase::Idle if selected > MAX_ID => return Err("无效的电机 ID".into()),
            Phase::Idle => self.begin_stop(selected),
            Phase::Unconfirmed(id) => self.begin_stop(id),
            _ => self.switch(),
        }
        Ok(())
    }

    pub fn request(&self) -> Option<Request> {
        let (id, op) = match self.view.phase {
            Phase::Scanning(id) => (id, Operation::Scan),
            Phase::Sending(id) | Phase::Running(id) => (id, Operation::Motion(self.command?)),
            Phase::Stopping(id) => (id, Operation::Stop),
            _ => return None,
        };
        Some(Request {
            id,
            op,
            revision: self.revision,
        })
    }

    pub fn current(&self, request: Request) -> bool {
        self.revision == request.revision
    }

    pub fn may_write(&self, request: Request) -> bool {
        self.current(request)
            && match request.op {
                Operation::Motion(c) => self.command == Some(c),
                _ => true,
            }
    }

    pub fn written(&mut self, request: Request) {
        if let Operation::Motion(c) = request.op {
            self.view.sent.insert((c.id, c.mode), c);
        }
        if self.current(request) && matches!(request.op, Operation::Stop) {
            self.view.status = format!("ID {} 零力矩指令已写出 · 等待状态", request.id);
        }
    }

    pub fn complete(&mut self, request: Request, response: Result<Feedback, Failure>) {
        if matches!(response, Err(Failure::Superseded)) {
            return;
        }
        let id = request.id;
        let index = id as usize;
        if !self.current(request) {
            if matches!(request.op, Operation::Motion(_)) {
                self.uncertain = Some(Failure::Interrupted.message());
            }
            return;
        }
        let io_error = matches!(response, Err(Failure::Io(_)));
        if let Ok(feedback) = response {
            if !feedback.healthy() {
                self.view.issues.entry(self.view.port.clone()).or_default()[index] =
                    Some(device_issue(feedback));
            } else if let Some(issues) = self.view.issues.get_mut(&self.view.port) {
                issues[index] = None;
            }
            self.view.count += 1;
            self.view.discovered[index] = true;
            self.view.samples[index] = Some(Sample {
                feedback,
                at: Instant::now(),
            });
        } else {
            self.view.samples[index] = None;
        }
        let result = response
            .map_err(Failure::message)
            .and_then(|_| match self.view.issue(id) {
                Some(issue) => Err(issue.to_owned()),
                None => Ok(()),
            });
        match request.op {
            Operation::Scan => {
                if io_error {
                    self.view.phase = Phase::Idle;
                    self.close_error = result.err();
                    self.view.link = Link::Closing;
                } else if id < MAX_ID {
                    self.view.phase = Phase::Scanning(id + 1);
                } else {
                    let count = self.view.discovered.iter().filter(|v| **v).count();
                    self.view.status = format!("扫描完成 · {count} 台应答");
                    self.view.phase = Phase::Idle;
                }
            }
            Operation::Motion(command) => {
                if let Err(reason) = result {
                    self.begin_stop(id);
                    self.uncertain = Some(reason);
                } else if self.command == Some(command) {
                    self.view.phase = Phase::Running(id);
                    self.view.status = format!("ID {id} · {}控制发送中", command.mode.label());
                    self.next_send = Some(Instant::now() + Duration::from_millis(18));
                }
            }
            Operation::Stop => {
                let prior = self.uncertain.take();
                if prior.is_some() || result.is_err() {
                    let reason = [prior, result.err()]
                        .into_iter()
                        .flatten()
                        .collect::<Vec<_>>()
                        .join(" · ");
                    self.view.phase = Phase::Unconfirmed(id);
                    self.view.pending_port = Some(self.view.port.clone());
                    self.view.status = reason;
                    if io_error {
                        self.view.link = Link::Closing;
                    }
                } else {
                    self.view.phase = Phase::Idle;
                    self.view.pending_port = None;
                    self.view.status = format!("零力矩指令已写出 · 已收到 ID {id} 状态");
                }
            }
        }
    }
}
