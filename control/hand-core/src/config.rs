use anyhow::{bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    /// used in the Zenoh keys: extrahand/<name>/state and extrahand/<name>/cmd
    pub name: String,
    pub limits: Limits,
    pub grip: Grip,
    pub finger: Vec<Finger>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    pub open_deg: f64,
    pub close_deg: f64,
    /// normal and fastest finger speed
    pub speed_deg_s: f64,
    pub max_speed_deg_s: f64,
    /// most torque any motor may use
    pub torque_nm: f64,
    /// torque of the servo at 100 % load, from the seller's data until it is measured
    pub stall_nm: f64,
    pub temp_warn_c: f64,
    pub temp_stop_c: f64,
    pub volt_min: f64,
    pub volt_max: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Grip {
    /// a finger that stops this far short of its command is touching something
    pub gap_deg: f64,
    pub still_deg_s: f64,
    pub settle_s: f64,
    /// where the fingertips run into each other with nothing between them, less a margin for play
    pub empty_deg: f64,
    pub margin_deg: f64,
    /// fingers that must touch before the hand reports "holding"
    pub min_fingers: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Finger {
    pub id: u8,
    /// servo reading with the finger straight, and which way it closes: written by `hand-driver calibrate`
    pub zero_deg: f64,
    pub sign: f64,
    #[serde(default)]
    pub calibrated: bool,
}

impl Finger {
    pub fn to_finger(&self, servo_deg: f64) -> f64 { self.sign * (servo_deg - self.zero_deg) }
    pub fn to_servo(&self, finger_deg: f64) -> f64 { self.zero_deg + self.sign * finger_deg }
}

impl Config {
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("cannot read {}", path.display()))?;
        let c: Config = toml::from_str(&text).with_context(|| format!("{} has a mistake", path.display()))?;
        c.check()?;
        Ok(c)
    }
    pub fn check(&self) -> Result<()> {
        let l = &self.limits;
        ensure!(!self.finger.is_empty(), "the hand has no fingers");
        ensure!(l.open_deg < l.close_deg, "open_deg must be below close_deg");
        ensure!(l.torque_nm > 0.0 && l.torque_nm <= 0.6 * l.stall_nm, "torque_nm must be above 0 and at most 60 % of stall_nm");
        ensure!(l.speed_deg_s > 0.0 && l.speed_deg_s <= l.max_speed_deg_s, "speed_deg_s must be above 0 and at most max_speed_deg_s");
        ensure!(l.temp_warn_c < l.temp_stop_c && l.temp_stop_c <= 70.0, "temp_stop_c must be above temp_warn_c and at most 70");
        ensure!(l.volt_min < l.volt_max, "volt_min must be below volt_max");
        ensure!((1..=self.finger.len()).contains(&self.grip.min_fingers), "min_fingers does not fit this hand");
        ensure!(self.grip.empty_deg - self.grip.margin_deg > l.open_deg && self.grip.empty_deg <= l.close_deg, "empty_deg must be between open_deg and close_deg");
        for (i, f) in self.finger.iter().enumerate() {
            if self.finger[..i].iter().any(|g| g.id == f.id) { bail!("two fingers use servo id {}", f.id); }
            ensure!(f.sign == 1.0 || f.sign == -1.0, "finger {}: sign must be 1 or -1", i + 1);
            for d in [l.open_deg, l.close_deg] {
                // the servo's reading jumps at +-180, so the finger's travel must stay clear of it
                ensure!(f.to_servo(d).abs() < 170.0, "finger {}: its travel crosses the servo's wrap point. Turn the servo to its middle, refit the horn, then calibrate again", i + 1);
            }
        }
        Ok(())
    }
    pub fn n(&self) -> usize { self.finger.len() }
    pub fn torque_frac(&self, nm: f64) -> f64 { (nm.min(self.limits.torque_nm) / self.limits.stall_nm).clamp(0.0, 1.0) }
}
