use serde::{Deserialize, Serialize};

pub fn cmd_key(name: &str) -> String { format!("extrahand/{name}/cmd") }
pub fn state_key(name: &str) -> String { format!("extrahand/{name}/state") }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "snake_case", deny_unknown_fields)]
pub enum Cmd {
    /// motors on; the fingers hold where they are
    Enable {},
    /// motors off, right now
    Stop {},
    ClearFault {},
    Open { #[serde(default, skip_serializing_if = "Option::is_none")] speed_deg_s: Option<f64> },
    /// close until the fingers touch something, then keep squeezing at the torque limit
    Grip {
        #[serde(default, skip_serializing_if = "Option::is_none")] close_deg: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")] torque_nm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")] speed_deg_s: Option<f64>,
    },
    /// one angle per finger
    Move { deg: Vec<f64>, #[serde(default, skip_serializing_if = "Option::is_none")] speed_deg_s: Option<f64> },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode { #[default] Off, Ready, Fault }

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GripState { #[default] Idle, Closing, Holding, Missed, Dropped }

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct FingerState {
    pub deg: f64,
    /// where the finger was told to end up, and the point on the way there sent this cycle
    pub goal: f64,
    pub sent: f64,
    pub vel: f64,
    /// motor effort from -1 to 1, and the rough torque it stands for
    pub load: f64,
    pub nm: f64,
    pub amps: f64,
    pub temp: f64,
    pub volts: f64,
    pub touching: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct State {
    pub t: f64,
    pub name: String,
    /// serial port in use, so a screen can show whether this is the simulator
    pub port: String,
    pub simulated: bool,
    pub mode: Mode,
    pub grip: GripState,
    /// goes up by one with each accepted command, so a client knows its command is in this state
    pub seq: u64,
    pub fault: Option<String>,
    pub warning: Option<String>,
    pub fingers: Vec<FingerState>,
    pub open_deg: f64,
    pub close_deg: f64,
    pub torque_limit_nm: f64,
    /// torque cap in use right now: below the limit when a grip asked for less
    pub torque_nm: f64,
    pub loop_hz: f64,
}
