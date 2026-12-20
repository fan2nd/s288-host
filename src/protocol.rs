use std::f64::consts::TAU;
use std::ops::RangeInclusive;

pub const CMD_LEN: usize = 20;
pub const FB_LEN: usize = 26;
pub const MAX_ID: u8 = 14;
const FOC: u8 = 1;
const TIMEOUT_BIT: u8 = 0x80;
const RATIO: f64 = 70070.0 / 243.0;
const TORQUE_SCALE: f64 = 256_000.0;
const SPEED_SCALE: f64 = 2.56;
const POSITION_SCALE: f64 = 32_768.0;
const KP_SCALE: f64 = 1_280_000.0;
const KD_SCALE: f64 = 128_000_000.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Setpoint {
    pub position_deg: f64,
    pub velocity_deg_s: f64,
    pub torque_nm: f64,
    pub kp: f64,
    pub kd: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Encoded {
    pub packet: [u8; CMD_LEN],
    pub values: Setpoint,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feedback {
    pub motor_id: u8,
    pub mode: u8,
    pub timeout: bool,
    pub temp: i8,
    pub voltage: f32,
    pub torque: f32,
    pub speed: f32,
    pub position: f32,
    pub error: u32,
    pub warning: u8,
}

impl Feedback {
    pub fn healthy(&self) -> bool {
        self.mode == FOC && !self.timeout && self.error == 0
    }
}

pub fn crc32_core(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for word in data.as_chunks::<4>().0 {
        for byte in [word[3], word[2], word[1], word[0]] {
            crc ^= u32::from(byte) << 24;
            for _ in 0..8 {
                crc = if crc & 0x8000_0000 != 0 {
                    (crc << 1) ^ 0x04C1_1DB7
                } else {
                    crc << 1
                };
            }
        }
    }
    crc
}

fn checked(name: &str, value: f64, range: RangeInclusive<f64>) -> Result<f64, String> {
    if range.contains(&value) {
        Ok(value)
    } else {
        Err(format!("{name}无效或超出协议范围"))
    }
}

// 控制帧和反馈帧的三个转子端字段使用相同的比例。
fn torque_nm(raw: i16) -> f64 {
    f64::from(raw) / TORQUE_SCALE * RATIO
}

fn speed_rad_s(raw: i16) -> f64 {
    f64::from(raw) / SPEED_SCALE * TAU / RATIO
}

fn position_rad(raw: i32) -> f64 {
    f64::from(raw) / POSITION_SCALE * TAU / RATIO
}

pub fn encode(motor_id: u8, setpoint: Setpoint) -> Result<Encoded, String> {
    if motor_id > MAX_ID {
        return Err(format!("电机 ID 必须为 0–{MAX_ID}"));
    }
    let torque = checked("力矩", setpoint.torque_nm, -36.908174..=36.908174)?;
    let speed = checked(
        "速度",
        setpoint.velocity_deg_s.to_radians(),
        -278.90143..=278.90143,
    )?;
    let position = checked(
        "位置",
        setpoint.position_deg.to_radians(),
        -1428.018898..=1428.018898,
    )?;
    let kp = checked("位置增益", setpoint.kp, 0.0..=2128.523254)?;
    let kd = checked("阻尼增益", setpoint.kd, 0.0..=21.285233)?;

    // 按协议向零截断一次。预览值和实际下发帧使用同一组整数。
    let tor = (torque / RATIO * TORQUE_SCALE) as i16;
    let spd = (speed * RATIO * SPEED_SCALE / TAU) as i16;
    let pos = (position * RATIO * POSITION_SCALE / TAU) as i32;
    let p = (kp / (RATIO * RATIO) * KP_SCALE) as i16;
    let d = (kd / (RATIO * RATIO) * KD_SCALE) as i16;
    let mut packet = [0_u8; CMD_LEN];
    packet[0..2].copy_from_slice(&[0xFE, 0xEE]);
    packet[2] = motor_id | (FOC << 4) | TIMEOUT_BIT;
    packet[4..6].copy_from_slice(&tor.to_le_bytes());
    packet[6..8].copy_from_slice(&spd.to_le_bytes());
    packet[8..12].copy_from_slice(&pos.to_le_bytes());
    packet[12..14].copy_from_slice(&p.to_le_bytes());
    packet[14..16].copy_from_slice(&d.to_le_bytes());
    let crc = crc32_core(&packet[..16]);
    packet[16..20].copy_from_slice(&crc.to_le_bytes());
    let values = Setpoint {
        torque_nm: torque_nm(tor),
        velocity_deg_s: speed_rad_s(spd).to_degrees(),
        position_deg: position_rad(pos).to_degrees(),
        kp: f64::from(p) / KP_SCALE * RATIO * RATIO,
        kd: f64::from(d) / KD_SCALE * RATIO * RATIO,
    };
    Ok(Encoded { packet, values })
}

pub fn parse_feedback(frame: &[u8]) -> Option<Feedback> {
    if frame.len() != FB_LEN
        || frame[0..2] != [0xFC, 0xEE]
        || u32::from_le_bytes(frame[22..26].try_into().ok()?) != crc32_core(&frame[2..22])
    {
        return None;
    }
    let motor_id = frame[2] & 0x0F;
    if motor_id > MAX_ID {
        return None;
    }
    let temp = frame[3] as i8;
    let voltage = frame[5] as f32 / 2.0;
    let torque = torque_nm(i16::from_le_bytes([frame[6], frame[7]])) as f32;
    let speed = speed_rad_s(i16::from_le_bytes([frame[8], frame[9]])) as f32;
    let position = position_rad(i32::from_le_bytes(frame[10..14].try_into().ok()?)) as f32;
    let error = u32::from_le_bytes(frame[14..18].try_into().ok()?);
    let outpos = u16::from_le_bytes([frame[18], frame[19]]);
    Some(Feedback {
        motor_id,
        mode: (frame[2] >> 4) & 0x07,
        timeout: frame[2] & TIMEOUT_BIT != 0,
        temp,
        voltage,
        torque,
        speed,
        position,
        error,
        warning: ((outpos >> 13) & 7) as u8,
    })
}

pub fn take_feedback(stream: &mut Vec<u8>) -> Option<Feedback> {
    loop {
        let start = stream.windows(2).position(|pair| pair == [0xFC, 0xEE]);
        let Some(start) = start else {
            if stream.len() > FB_LEN {
                stream.drain(..stream.len() - 1);
            }
            return None;
        };
        if start > 0 {
            stream.drain(..start);
        }
        if stream.len() < FB_LEN {
            return None;
        }
        if let Some(feedback) = parse_feedback(&stream[..FB_LEN]) {
            stream.drain(..FB_LEN);
            return Some(feedback);
        }
        stream.drain(..1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_frame_matches_s288_crc() {
        let frame = encode(7, Setpoint::default()).unwrap().packet;
        assert_eq!(
            frame,
            [
                0xfe, 0xee, 0x97, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0xde, 0x95, 0x65, 0x95
            ]
        );
        let mut reference = frame[..16].to_vec();
        reference[2] = 0x17;
        assert_eq!(crc32_core(&reference), 0x82be4a43);
    }

    #[test]
    fn rejects_broadcast_and_invalid_inputs_instead_of_masking_or_clamping() {
        let zero = Setpoint::default();
        assert_eq!(encode(0, zero).unwrap().packet[2], 0x90);
        assert_eq!(encode(14, zero).unwrap().packet[2], 0x9e);
        for id in [15, 16, u8::MAX] {
            assert!(encode(id, zero).is_err());
        }
        for invalid in [
            Setpoint {
                torque_nm: 37.0,
                ..zero
            },
            Setpoint {
                velocity_deg_s: f64::INFINITY,
                ..zero
            },
            Setpoint {
                position_deg: f64::NAN,
                ..zero
            },
            Setpoint { kp: -0.01, ..zero },
            Setpoint { kd: 22.0, ..zero },
        ] {
            assert!(encode(7, invalid).is_err());
        }
    }

    #[test]
    fn sub_step_motion_and_gain_encode_as_zero() {
        for speed in [-0.14, 0.14] {
            let tiny = Setpoint {
                velocity_deg_s: speed,
                kp: 0.01,
                ..Setpoint::default()
            };
            assert_eq!(encode(7, tiny), encode(7, Setpoint::default()));
        }
    }

    #[test]
    fn preview_uses_quantized_output_side_values() {
        let setpoint = Setpoint {
            torque_nm: 1.234,
            velocity_deg_s: -7.65,
            position_deg: -37.0,
            kp: 10.0,
            kd: 0.5,
        };
        let Encoded { packet, values } = encode(7, setpoint).unwrap();
        assert_eq!(
            &packet[4..16],
            &[0x47, 0x04, 0xf1, 0xff, 0x8c, 0x2e, 0xf1, 0xff, 0x99, 0x00, 0x01, 0x03]
        );
        assert!((values.torque_nm - 1.233388792).abs() < 1e-9);
        assert!((values.velocity_deg_s + 7.315229413).abs() < 1e-9);
        assert!((values.position_deg + 36.999973171).abs() < 1e-9);
        assert!((values.kp - 9.938781638).abs() < 1e-9);
        assert!((values.kd - 0.499537456).abs() < 1e-9);
    }

    fn state_frame(mode: u8, error: u32, warning: u8) -> [u8; FB_LEN] {
        let mut frame = [0; FB_LEN];
        frame[..6].copy_from_slice(&[0xfc, 0xee, mode, 42, 55, 48]);
        frame[14..18].copy_from_slice(&error.to_le_bytes());
        frame[18..20].copy_from_slice(&[0xd2, 0x04 | (warning << 5)]);
        let crc = crc32_core(&frame[2..22]);
        frame[22..].copy_from_slice(&crc.to_le_bytes());
        frame
    }

    #[test]
    fn separates_warnings_from_timeout_mode_and_fault() {
        let warning = parse_feedback(&state_frame(0x17, 0, 5)).unwrap();
        assert_eq!(warning.warning, 5);
        assert!(warning.healthy());
        let timeout = parse_feedback(&state_frame(0x97, 0, 0)).unwrap();
        assert_eq!(timeout.mode, 1);
        assert!(timeout.timeout);
        assert!(!timeout.healthy());
        assert!(!parse_feedback(&state_frame(0x07, 0, 0)).unwrap().healthy());
        assert!(!parse_feedback(&state_frame(0x17, 1 << 24, 0))
            .unwrap()
            .healthy());
        assert!(parse_feedback(&state_frame(0x1f, 0, 0)).is_none());
    }

    #[test]
    fn parser_ignores_command_echo_and_accepts_feedback() {
        let mut stream = encode(7, Setpoint::default()).unwrap().packet.to_vec();
        stream.extend_from_slice(&state_frame(0x17, 0, 0));
        let feedback = take_feedback(&mut stream).expect("valid FC EE feedback");
        assert_eq!(feedback.motor_id, 7);
        assert_eq!(feedback.temp, 42);
        assert!((feedback.voltage - 24.0).abs() < f32::EPSILON);
        assert!(stream.is_empty());
    }

    #[test]
    fn parser_rejects_bad_crc() {
        let mut frame = state_frame(0x17, 0, 0);
        frame[10] ^= 0xff;
        assert!(parse_feedback(&frame).is_none());
    }
}
