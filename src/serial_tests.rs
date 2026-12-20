use super::*;
use crate::editor::Mode;
use crate::protocol::{crc32_core, encode, Setpoint, CMD_LEN, FB_LEN, MAX_ID};
use serialport::{SerialPort, TTYPort};
use std::io::{ErrorKind, Read, Write};
use std::sync::{mpsc, Mutex};
use std::time::{Duration, Instant};

const WAIT: Duration = Duration::from_secs(2);

fn wait_until(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + WAIT;
    while !condition() {
        assert!(Instant::now() < deadline, "后台状态未按期更新");
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn pair() -> (TTYPort, TTYPort) {
    // macOS 的 ptsname 使用共享缓冲区，多个测试同时分配 PTY 会串线。
    static PAIR_LOCK: Mutex<()> = Mutex::new(());
    let _guard = PAIR_LOCK.lock().unwrap();
    TTYPort::pair().unwrap()
}

fn setup() -> (SerialManager, mpsc::Receiver<TTYPort>) {
    let (tx, rx) = mpsc::channel();
    let manager = SerialManager::with_opener(move |_: &str| {
        let (device, mut host) = pair();
        host.set_timeout(Duration::from_millis(8)).unwrap();
        tx.send(device).unwrap();
        Ok(Box::new(host) as Box<dyn SerialPort>)
    });
    (manager, rx)
}

fn connect(manager: &SerialManager, devices: &mpsc::Receiver<TTYPort>) -> TTYPort {
    manager.connect("test").unwrap();
    let mut device = devices.recv_timeout(WAIT).unwrap();
    device.set_timeout(WAIT).unwrap();
    wait_until(|| manager.snapshot().link == Link::Online);
    device
}

fn expect_quiet(device: &mut TTYPort) {
    device.set_timeout(Duration::from_millis(100)).unwrap();
    let error = device.read(&mut [0; CMD_LEN]).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::TimedOut);
    device.set_timeout(WAIT).unwrap();
}

fn torque(torque_nm: f64) -> Setpoint {
    Setpoint {
        torque_nm,
        ..Default::default()
    }
}

fn expect_frame(device: &mut TTYPort, id: u8, value: f64) {
    let mut packet = [0; CMD_LEN];
    device.read_exact(&mut packet).unwrap();
    assert_eq!(packet[2], 0x90 | id, "目标或超时保护位错误");
    assert_eq!(packet, encode(id, torque(value)).unwrap().packet);
}

fn feedback(mode: u8) -> [u8; FB_LEN] {
    let mut packet = [0; FB_LEN];
    packet[..3].copy_from_slice(&[0xfc, 0xee, mode]);
    let crc = crc32_core(&packet[2..22]);
    packet[22..].copy_from_slice(&crc.to_le_bytes());
    packet
}

fn reply(device: &mut TTYPort, id: u8) {
    device.write_all(&feedback(0x10 | id)).unwrap();
}

#[test]
fn connection_and_idle_switch_are_silent_scan_is_one_protected_pass() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.switch().unwrap();
    assert!(host.apply(15, Mode::Torque, torque(1.)).is_err());
    expect_quiet(&mut device);

    host.scan().unwrap();
    for id in 0..=MAX_ID {
        expect_frame(&mut device, id, 0.);
        if id != 2 {
            reply(&mut device, id);
        }
    }
    wait_until(|| host.snapshot().phase == Phase::Idle);
    let state = host.snapshot();
    assert_eq!(state.count, 14);
    assert!(state.samples[2].is_none());
    assert_eq!(state.samples[14].as_ref().unwrap().feedback.motor_id, 14);
    expect_quiet(&mut device);

    host.scan().unwrap();
    expect_frame(&mut device, 0, 0.);
    host.stop(7).unwrap();
    wait_until(|| host.snapshot().phase == Phase::Idle);
    expect_quiet(&mut device);
}

#[test]
fn unplug_during_scan_reports_link_error_and_allows_reconnect() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.scan().unwrap();
    expect_frame(&mut device, 0, 0.);
    drop(device);
    wait_until(|| host.snapshot().link == Link::Offline);
    let state = host.snapshot();
    assert_eq!(state.phase, Phase::Idle);
    assert!(
        state.status.contains("失败") || state.status.contains("串口已断开"),
        "扫描时掉线应保留串口错误原因，实际显示 {}",
        state.status
    );
    let mut device = connect(&host, &devices);
    expect_quiet(&mut device);
}

#[test]
fn switch_stops_previous_motor_and_requires_explicit_application() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.apply(7, Mode::Torque, torque(1.)).unwrap();
    expect_frame(&mut device, 7, 1.);
    reply(&mut device, 7);
    wait_until(|| host.snapshot().phase == Phase::Running(7));
    host.switch().unwrap();
    expect_frame(&mut device, 7, 0.);
    host.switch().unwrap();
    assert!(host.apply(3, Mode::Torque, torque(2.)).is_err());
    reply(&mut device, 7);
    wait_until(|| host.snapshot().phase == Phase::Idle);
    expect_quiet(&mut device);

    host.apply(3, Mode::Torque, torque(2.)).unwrap();
    expect_frame(&mut device, 3, 2.);
    // 新目标尚未回包，用户又选了 ID 5，此时停止仍须发往 3。
    host.stop(5).unwrap();
    expect_frame(&mut device, 3, 0.);
    reply(&mut device, 3);
    wait_until(|| host.snapshot().phase == Phase::Unconfirmed(3));
    expect_quiet(&mut device);
}

#[test]
fn timeout_rejects_corrupt_wrong_id_and_late_frames_until_explicit_retry() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.apply(6, Mode::Torque, torque(1.)).unwrap();
    expect_frame(&mut device, 6, 1.);
    reply(&mut device, 6);
    expect_frame(&mut device, 6, 1.);
    let mut bad = feedback(0x16);
    bad[22] ^= 1;
    device.write_all(&bad).unwrap();
    reply(&mut device, 4);
    expect_frame(&mut device, 6, 0.);
    reply(&mut device, 6);
    wait_until(|| host.snapshot().phase == Phase::Unconfirmed(6));
    assert!(host.apply(4, Mode::Torque, torque(2.)).is_err());
    assert!(host.scan().is_err());
    expect_quiet(&mut device);

    host.stop(4).unwrap();
    expect_frame(&mut device, 6, 0.);
    device.write_all(&feedback(0x96)).unwrap(); // 设备超时保护已触发
    wait_until(|| host.snapshot().phase == Phase::Unconfirmed(6));
    assert!(host.apply(4, Mode::Torque, torque(2.)).is_err());
    host.stop(4).unwrap();
    expect_frame(&mut device, 6, 0.);
    reply(&mut device, 6);
    wait_until(|| host.snapshot().phase == Phase::Idle);
    expect_quiet(&mut device);
}

#[test]
fn lost_reply_to_changed_setpoint_never_resumes_old_motion() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.apply(2, Mode::Torque, torque(1.)).unwrap();
    expect_frame(&mut device, 2, 1.);
    reply(&mut device, 2);
    wait_until(|| host.snapshot().phase == Phase::Running(2));
    host.apply(2, Mode::Torque, torque(-1.)).unwrap();
    expect_frame(&mut device, 2, -1.);
    expect_frame(&mut device, 2, 0.);
    wait_until(|| host.snapshot().phase == Phase::Unconfirmed(2));
    reply(&mut device, 2);
    expect_quiet(&mut device);
    assert!(host.apply(2, Mode::Torque, torque(1.)).is_err());
}

#[test]
fn disconnect_attempts_stop_and_reconnect_preserves_only_the_interlock() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.apply(1, Mode::Torque, torque(-1.)).unwrap();
    expect_frame(&mut device, 1, -1.);
    reply(&mut device, 1);
    expect_frame(&mut device, 1, -1.);
    host.disconnect().unwrap();
    expect_frame(&mut device, 1, 0.);
    wait_until(|| host.snapshot().link == Link::Offline);

    let mut device = connect(&host, &devices);
    let state = host.snapshot();
    assert_eq!(state.phase, Phase::Unconfirmed(1));
    assert!(state.samples.iter().all(Option::is_none));
    assert!(host.apply(2, Mode::Torque, torque(1.)).is_err());
    expect_quiet(&mut device);
    host.stop(2).unwrap();
    expect_frame(&mut device, 1, 0.);
    reply(&mut device, 1);
    wait_until(|| host.snapshot().phase == Phase::Idle);
    expect_quiet(&mut device);
}

#[test]
fn replacing_a_cycle_before_write_does_not_cancel_the_new_setpoint() {
    let shared = Shared::default();
    let old = {
        let mut state = shared.state.lock().unwrap();
        state.connect("test").unwrap();
        state.opened();
        state
            .apply(Command::new(3, Mode::Torque, torque(1.)).unwrap())
            .unwrap();
        let first = state.request().unwrap();
        state.written(first);
        state.complete(
            first,
            Ok(crate::protocol::parse_feedback(&feedback(0x13)).unwrap()),
        );
        let cycle = state.request().unwrap();
        state
            .apply(Command::new(3, Mode::Torque, torque(-1.)).unwrap())
            .unwrap();
        cycle
    };
    let (mut device, mut port) = pair();
    let result = shared.exchange(&mut port, old);
    let mut state = shared.state.lock().unwrap();
    state.complete(old, result);
    assert_eq!(state.view.phase, Phase::Sending(3));
    let Operation::Motion(next) = state.request().unwrap().op else {
        panic!("丢失新指令")
    };
    assert_eq!(next.input, torque(-1.));
    expect_quiet(&mut device);
}

#[test]
fn reconnect_drops_readings_but_needs_a_healthy_status_after_a_device_fault() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.scan().unwrap();
    for id in 0..=MAX_ID {
        expect_frame(&mut device, id, 0.);
        let mut packet = feedback(0x10 | id);
        match id {
            1 => packet[14] = 1,    // 设备故障
            2 => packet[19] = 0x20, // 仅有警告
            _ => (),
        }
        let crc = crc32_core(&packet[2..22]);
        packet[22..].copy_from_slice(&crc.to_le_bytes());
        device.write_all(&packet).unwrap();
    }
    wait_until(|| host.snapshot().phase == Phase::Idle);
    assert!(!host.snapshot().can_apply(1));
    assert!(host.snapshot().can_apply(2));
    host.disconnect().unwrap();
    wait_until(|| host.snapshot().link == Link::Offline);
    host.connect("other").unwrap();
    let _other = devices.recv_timeout(WAIT).unwrap();
    wait_until(|| host.snapshot().link == Link::Online);
    assert!(host.snapshot().can_apply(1));
    host.disconnect().unwrap();
    wait_until(|| host.snapshot().link == Link::Offline);

    let mut device = connect(&host, &devices);
    assert!(host.snapshot().samples[1].is_none());
    assert!(host.apply(1, Mode::Torque, torque(1.)).is_err());
    host.stop(1).unwrap();
    expect_frame(&mut device, 1, 0.);
    reply(&mut device, 1);
    wait_until(|| host.snapshot().phase == Phase::Idle);
    assert!(host.snapshot().can_apply(1));
    expect_quiet(&mut device);
}

#[test]
fn another_port_cannot_release_a_pending_stop() {
    let (host, devices) = setup();
    let mut device = connect(&host, &devices);
    host.stop(3).unwrap();
    expect_frame(&mut device, 3, 0.);
    wait_until(|| host.snapshot().phase == Phase::Unconfirmed(3));
    host.disconnect().unwrap();
    wait_until(|| host.snapshot().link == Link::Offline);
    host.connect("other").unwrap();
    let mut other = devices.recv_timeout(WAIT).unwrap();
    wait_until(|| host.snapshot().link == Link::Online);
    assert!(host.stop(3).is_err());
    assert!(host.scan().is_err());
    assert!(host.apply(2, Mode::Torque, torque(1.)).is_err());
    expect_quiet(&mut other);
}
