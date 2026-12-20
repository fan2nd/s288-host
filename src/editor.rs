use crate::protocol::{encode, Encoded, Setpoint};
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Mode {
    Position,
    Velocity,
    Torque,
    Mit,
}

impl Mode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Position => "位置",
            Self::Velocity => "速度",
            Self::Torque => "力矩",
            Self::Mit => "MIT",
        }
    }

    pub fn fields(self) -> &'static [usize] {
        match self {
            Self::Position => &[0, 3, 4],
            Self::Velocity => &[1, 4],
            Self::Torque => &[2],
            Self::Mit => &[0, 1, 2, 3, 4],
        }
    }
}

pub struct Field {
    pub name: &'static str,
    pub unit: &'static str,
    pub min: f64,
    pub max: f64,
    pub step: f64,
}

impl Field {
    pub fn parse(&self, text: &str) -> Option<f64> {
        text.trim()
            .parse()
            .ok()
            .filter(|v| (self.min..=self.max).contains(v))
    }
}

pub const FIELDS: [Field; 5] = [
    Field {
        name: "目标位置",
        unit: "°",
        min: -180.,
        max: 180.,
        step: 0.1,
    },
    Field {
        name: "目标速度",
        unit: "°/s",
        min: -60.,
        max: 60.,
        step: 0.1,
    },
    Field {
        name: "前馈力矩",
        unit: "N·m",
        min: -3.,
        max: 3.,
        step: 0.01,
    },
    Field {
        name: "位置增益 Kp",
        unit: "N·m/rad",
        min: 0.,
        max: 10.,
        step: 0.01,
    },
    Field {
        name: "阻尼增益 Kd",
        unit: "(N·m)/(rad/s)",
        min: 0.,
        max: 10.,
        step: 0.01,
    },
];

pub fn values(s: Setpoint) -> [f64; 5] {
    [s.position_deg, s.velocity_deg_s, s.torque_nm, s.kp, s.kd]
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Target {
    pub port: String,
    pub id: u8,
    pub mode: Mode,
}

#[derive(Clone)]
pub struct Draft(pub [String; 5]);

impl Default for Draft {
    fn default() -> Self {
        Self(["0", "0", "0", "10", "0.5"].map(str::to_owned))
    }
}

pub type Drafts = HashMap<Target, Draft>;

impl Draft {
    pub fn parse(&self, mode: Mode) -> Result<Setpoint, usize> {
        let mut fields = [0.; 5];
        for &i in mode.fields() {
            fields[i] = FIELDS[i].parse(&self.0[i]).ok_or(i)?;
        }
        let [position_deg, velocity_deg_s, torque_nm, kp, kd] = fields;
        Ok(Setpoint {
            position_deg,
            velocity_deg_s,
            torque_nm,
            kp,
            kd,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub id: u8,
    pub mode: Mode,
    pub input: Setpoint,
    pub encoded: Encoded,
}

impl Command {
    pub fn new(id: u8, mode: Mode, input: Setpoint) -> Result<Self, String> {
        for (i, value) in values(input).into_iter().enumerate() {
            let field = &FIELDS[i];
            if !(field.min..=field.max).contains(&value)
                || (!mode.fields().contains(&i) && value != 0.)
            {
                return Err(format!("请核对{}的范围和控制模式", field.name));
            }
        }
        Ok(Self {
            id,
            mode,
            input,
            encoded: encode(id, input)?,
        })
    }

    pub fn difference(self, last: Option<Self>) -> &'static str {
        match last {
            None => "尚未发送",
            Some(sent) if self == sent => "与上次发送一致",
            Some(sent) if self.encoded == sent.encoded => "已修改 · 下发值相同",
            Some(_) => "有修改未应用",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_modes_map_only_their_own_parameters() {
        let mut draft = Draft(["45", "12", "2", "8", "0.4"].map(str::to_owned));
        assert_eq!(
            values(draft.parse(Mode::Mit).unwrap()),
            [45., 12., 2., 8., 0.4]
        );
        assert_eq!(
            values(draft.parse(Mode::Position).unwrap()),
            [45., 0., 0., 8., 0.4]
        );
        assert_eq!(
            values(draft.parse(Mode::Velocity).unwrap()),
            [0., 12., 0., 0., 0.4]
        );
        assert_eq!(
            values(draft.parse(Mode::Torque).unwrap()),
            [0., 0., 2., 0., 0.]
        );
        draft.0[1] = "-".into();
        assert_eq!(draft.parse(Mode::Mit), Err(1));
        assert!(draft.parse(Mode::Position).is_ok());
        draft.0[1] = "-60.01".into();
        assert_eq!(draft.parse(Mode::Velocity), Err(1));
        draft.0[1] = "-60".into();
        assert_eq!(draft.parse(Mode::Velocity).unwrap().velocity_deg_s, -60.);
    }

    #[test]
    fn numeric_edits_can_differ_without_changing_the_wire_value() {
        let mut draft = Draft::default();
        let cmd =
            |d: &Draft| Command::new(2, Mode::Velocity, d.parse(Mode::Velocity).unwrap()).unwrap();
        let sent = Some(cmd(&draft));
        draft.0[1] = "0.14".into();
        assert_eq!(cmd(&draft).difference(sent), "已修改 · 下发值相同");
        assert_eq!(cmd(&draft).encoded.values.velocity_deg_s, 0.);
        draft.0[1] = "-4".into();
        assert_eq!(cmd(&draft).difference(sent), "有修改未应用");
        draft.0[1] = "0.00".into();
        assert_eq!(cmd(&draft).difference(sent), "与上次发送一致");
    }
}
