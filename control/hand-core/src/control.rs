use crate::config::Config;
use crate::msg::{Cmd, FingerState, GripState, Mode, State};

/// One servo's answer, in the servo's own frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reading { pub deg: f64, pub vel: f64, pub load: f64, pub volts: f64, pub temp: f64, pub amps: f64, pub status: u8 }

/// What to write to the servos this cycle. `goals` are servo angles and are only sent while `on`.
#[derive(Clone, Debug, PartialEq)]
pub struct Output { pub on: bool, pub goals: Vec<f64>, pub torque_frac: f64 }

/// a bad reading must last this long before it stops the hand
const FAULT_AFTER_S: f64 = 0.3;
/// lost contact with a servo stops the hand sooner
const LOST_AFTER_S: f64 = 0.15;
/// far enough ahead of a finger to keep the motor at its torque cap
const LEAD_DEG: f64 = 8.0;

pub struct Controller {
    cfg: Config,
    st: State,
    speed: f64,
    torque_nm: f64,
    bad: Vec<f64>,
    lost: f64,
    fresh: bool,
    blocked: Vec<f64>,
    arrived_for: f64,
}

impl Controller {
    pub fn new(cfg: Config, port: &str, simulated: bool) -> Self {
        let n = cfg.n();
        let st = State { name: cfg.name.clone(), port: port.into(), simulated, fingers: vec![FingerState::default(); n],
            open_deg: cfg.limits.open_deg, close_deg: cfg.limits.close_deg, torque_limit_nm: cfg.limits.torque_nm, torque_nm: cfg.limits.torque_nm, ..Default::default() };
        Self { speed: cfg.limits.speed_deg_s, torque_nm: cfg.limits.torque_nm, bad: vec![0.0; n], lost: 0.0, fresh: false, blocked: vec![0.0; n], arrived_for: 0.0, cfg, st }
    }
    pub fn state(&self) -> &State { &self.st }
    pub fn set_loop_hz(&mut self, hz: f64) { self.st.loop_hz = hz; }

    fn fault(&mut self, why: String) {
        if self.st.mode != Mode::Fault { self.st.fault = Some(why); }
        self.st.mode = Mode::Fault;
        self.st.grip = GripState::Idle;
    }

    pub fn command(&mut self, c: &Cmd) -> Result<(), String> {
        let l = self.cfg.limits.clone();
        match c {
            Cmd::Stop {} => { if self.st.mode == Mode::Ready { self.st.mode = Mode::Off; } self.st.grip = GripState::Idle; }
            Cmd::ClearFault {} => { if self.st.mode == Mode::Fault { self.st.mode = Mode::Off; self.st.fault = None; self.bad.fill(0.0); self.lost = 0.0; } }
            Cmd::Enable {} => {
                if self.st.mode == Mode::Fault { return Err(format!("clear the fault first: {}", self.st.fault.clone().unwrap_or_default())); }
                if !self.fresh { return Err("no reading from the servos yet".into()); }
                if let Some(i) = self.cfg.finger.iter().position(|f| !f.calibrated) { return Err(format!("finger {} is not calibrated: run hand-driver calibrate", i + 1)); }
                for (i, f) in self.st.fingers.iter().enumerate() {
                    if f.deg < l.open_deg - 12.0 || f.deg > l.close_deg + 12.0 { return Err(format!("finger {} reads {:.0} deg, outside its travel: check the calibration", i + 1, f.deg)); }
                }
                if self.st.mode == Mode::Off {
                    for f in &mut self.st.fingers { f.sent = f.deg.clamp(l.open_deg, l.close_deg); f.goal = f.sent; }       // no jump when the motors come on
                    self.st.mode = Mode::Ready;
                }
            }
            Cmd::Open { speed_deg_s } => { let v = self.motion(*speed_deg_s)?; self.go(vec![l.open_deg; self.cfg.n()], v, l.torque_nm); self.st.grip = GripState::Idle; }
            Cmd::Move { deg, speed_deg_s } => {
                if deg.len() != self.cfg.n() { return Err(format!("this hand has {} fingers, the command has {}", self.cfg.n(), deg.len())); }
                if let Some(d) = deg.iter().find(|d| !d.is_finite() || **d < l.open_deg - 1e-6 || **d > l.close_deg + 1e-6) { return Err(format!("{d} deg is outside {} to {}", l.open_deg, l.close_deg)); }
                let v = self.motion(*speed_deg_s)?; self.go(deg.clone(), v, l.torque_nm); self.st.grip = GripState::Idle;
            }
            Cmd::Grip { close_deg, torque_nm, speed_deg_s } => {
                let d = close_deg.unwrap_or(l.close_deg); let tq = torque_nm.unwrap_or(l.torque_nm);
                if !(d > l.open_deg && d <= l.close_deg + 1e-6) { return Err(format!("{d} deg is outside {} to {}", l.open_deg, l.close_deg)); }
                if !(tq > 0.0 && tq <= l.torque_nm + 1e-9) { return Err(format!("{tq} N m is outside 0 to {}", l.torque_nm)); }
                let v = self.motion(*speed_deg_s)?; self.go(vec![d; self.cfg.n()], v, tq);
                self.blocked.fill(0.0); self.arrived_for = 0.0; self.st.grip = GripState::Closing;
            }
        }
        self.st.seq += 1;
        Ok(())
    }
    fn motion(&self, speed: Option<f64>) -> Result<f64, String> {
        if self.st.mode != Mode::Ready { return Err("the motors are off: enable the hand first".into()); }
        let v = speed.unwrap_or(self.cfg.limits.speed_deg_s);
        if v > 0.0 && v <= self.cfg.limits.max_speed_deg_s { Ok(v) } else { Err(format!("speed must be above 0 and at most {} deg/s", self.cfg.limits.max_speed_deg_s)) }
    }
    fn go(&mut self, deg: Vec<f64>, speed: f64, torque: f64) {
        // a blocked finger's command has run far ahead of it: start from near the finger, so letting go does not wait for the command to come back
        for (f, d) in self.st.fingers.iter_mut().zip(deg) { f.goal = d; f.sent = f.sent.clamp(f.deg - LEAD_DEG, f.deg + LEAD_DEG).clamp(self.cfg.limits.open_deg, self.cfg.limits.close_deg); }
        self.speed = speed; self.torque_nm = torque; self.st.torque_nm = torque;
    }

    /// One control cycle. `r` is this cycle's answer from the servos, or why there is none.
    pub fn step(&mut self, dt: f64, r: Result<&[Reading], String>) -> Output {
        self.st.t += dt;
        match r {
            Ok(r) => { self.lost = 0.0; self.fresh = true; self.take(r); self.health(dt, r); }
            Err(e) => { self.lost += dt; if self.lost > LOST_AFTER_S { self.fresh = false; self.fault(format!("lost contact with the servos: {e}")); } }
        }
        if self.st.mode == Mode::Ready {
            let d = self.speed * dt;
            for f in &mut self.st.fingers { f.sent += (f.goal - f.sent).clamp(-d, d); }
            if self.lost == 0.0 { self.sense_grip(dt); }
        } else {
            for f in &mut self.st.fingers { f.touching = false; f.sent = f.deg; f.goal = f.deg; }
        }
        self.output()
    }
    pub fn output(&self) -> Output {
        let goals = self.cfg.finger.iter().zip(&self.st.fingers).map(|(c, f)| c.to_servo(f.sent)).collect();
        Output { on: self.st.mode == Mode::Ready, goals, torque_frac: self.cfg.torque_frac(self.torque_nm) }
    }
    fn take(&mut self, r: &[Reading]) {
        for ((c, f), r) in self.cfg.finger.iter().zip(&mut self.st.fingers).zip(r) {
            f.deg = c.to_finger(r.deg); f.vel = c.sign * r.vel; f.load = c.sign * r.load; f.nm = f.load * self.cfg.limits.stall_nm;
            f.amps = r.amps; f.temp = r.temp; f.volts = r.volts;
        }
    }
    fn health(&mut self, dt: f64, r: &[Reading]) {
        let l = self.cfg.limits.clone(); self.st.warning = None;
        for (i, r) in r.iter().enumerate() {
            let why = if r.temp >= l.temp_stop_c { Some(format!("finger {} is too hot: {:.0} C", i + 1, r.temp)) }
                else if r.volts < l.volt_min { Some(format!("supply is low: {:.1} V at finger {}", r.volts, i + 1)) }
                else if r.volts > l.volt_max { Some(format!("supply is high: {:.1} V at finger {}", r.volts, i + 1)) }
                else if r.status != 0 { Some(format!("servo {} reports {}", self.cfg.finger[i].id, status_text(r.status))) }
                else { None };
            if let Some(w) = why {
                self.bad[i] += dt;
                if self.bad[i] > FAULT_AFTER_S { self.fault(w); } else { self.st.warning = Some(w); }
            } else {
                self.bad[i] = 0.0;
                if r.temp >= l.temp_warn_c { self.st.warning = Some(format!("finger {} is warm: {:.0} C", i + 1, r.temp)); }
            }
        }
    }
    /// Contact without a sensor: a finger that stays still well short of its command is pressing on something.
    /// Past `empty_deg` that something is only the other fingers.
    fn sense_grip(&mut self, dt: f64) {
        let g = &self.cfg.grip; let mut settled = true; let mut all_stuck = true; let mut ramp_done = true;
        for (f, b) in self.st.fingers.iter_mut().zip(&mut self.blocked) {
            let gap = f.sent - f.deg; let still = f.vel.abs() < g.still_deg_s;
            if gap > g.gap_deg && still { *b += dt; } else if gap < 0.5 * g.gap_deg { *b = 0.0; }
            let stuck = *b >= g.settle_s; f.touching = stuck && f.deg < g.empty_deg - g.margin_deg;
            all_stuck &= stuck; settled &= stuck || (still && gap.abs() <= g.gap_deg);
            ramp_done &= (f.goal - f.sent).abs() < 1e-9;
        }
        let touching = self.st.fingers.iter().filter(|f| f.touching).count();
        self.arrived_for = if ramp_done { self.arrived_for + dt } else { 0.0 };
        match self.st.grip {
            GripState::Closing if all_stuck || (ramp_done && ((settled && self.arrived_for >= g.settle_s) || self.arrived_for > 2.0)) =>
                self.st.grip = if touching >= g.min_fingers { GripState::Holding } else { GripState::Missed },
            GripState::Holding if touching < g.min_fingers => self.st.grip = GripState::Dropped,
            _ => {}
        }
    }
}

fn status_text(s: u8) -> String {
    let v: Vec<&str> = [(0, "a voltage error"), (1, "a position sensor error"), (2, "overheating"), (3, "too much current"), (5, "an overload")].iter().filter(|(b, _)| s >> b & 1 == 1).map(|x| x.1).collect();
    if v.is_empty() { format!("status {s}") } else { v.join(" and ") }
}

#[cfg(test)]
mod tests {
    use super::*;
    const DT: f64 = 0.01;

    fn cfg() -> Config { toml::from_str::<Config>(include_str!("../../config/v2.toml")).map(|mut c| { for (i, f) in c.finger.iter_mut().enumerate() { f.calibrated = true; f.zero_deg = 10.0 * i as f64; f.sign = if i == 1 { -1.0 } else { 1.0 }; } c }).unwrap() }

    /// fingers that follow the command with a lag and stop at `wall`
    struct Fake { c: Config, deg: Vec<f64>, wall: Vec<f64>, temp: f64, volts: f64, dead: bool, on: bool }
    impl Fake {
        fn new() -> (Self, Controller) { let c = cfg(); (Fake { deg: vec![0.0; 3], wall: vec![999.0; 3], temp: 30.0, volts: 7.4, dead: false, on: false, c: c.clone() }, Controller::new(c, "test", true)) }
        fn run(&mut self, k: &mut Controller, s: f64) -> Output {
            let mut o = k.output();
            for _ in 0..(s / DT).round() as usize {
                let mut r = vec![];
                for i in 0..3 {
                    let was = self.deg[i];
                    if o.on { let g = self.c.finger[i].to_finger(o.goals[i]); self.deg[i] = (was + (g - was) * 0.4).min(self.wall[i]); }
                    let f = &self.c.finger[i];
                    r.push(Reading { deg: f.to_servo(self.deg[i]), vel: f.sign * (self.deg[i] - was) / DT, load: 0.0, volts: self.volts, temp: self.temp, amps: 0.0, status: 0 });
                }
                o = if self.dead { k.step(DT, Err("no answer from servo 2".into())) } else { k.step(DT, Ok(&r)) };
                self.on = o.on;
            }
            o
        }
    }
    fn ready() -> (Fake, Controller) { let (mut f, mut k) = Fake::new(); f.run(&mut k, 0.05); k.command(&Cmd::Enable {}).unwrap(); (f, k) }
    const GRIP: Cmd = Cmd::Grip { close_deg: None, torque_nm: None, speed_deg_s: None };

    #[test] fn enabling_does_not_move_the_fingers() { let (mut f, mut k) = Fake::new(); f.deg = vec![20.0, -5.0, 40.0]; f.run(&mut k, 0.05); k.command(&Cmd::Enable {}).unwrap(); f.run(&mut k, 0.5); for (a, b) in f.deg.iter().zip([20.0, -5.0, 40.0]) { assert!((a - b).abs() < 1e-6); } }
    #[test] fn needs_enable_reading_and_calibration() {
        let (mut f, mut k) = Fake::new(); assert!(k.command(&Cmd::Enable {}).is_err()); f.run(&mut k, 0.05); assert!(k.command(&GRIP).is_err());
        let mut c = cfg(); c.finger[2].calibrated = false; let mut k = Controller::new(c, "t", true); f.run(&mut k, 0.05); assert!(k.command(&Cmd::Enable {}).unwrap_err().contains("finger 3"));
    }
    #[test] fn speed_is_limited() { let (mut f, mut k) = ready(); k.command(&Cmd::Move { deg: vec![60.0; 3], speed_deg_s: Some(30.0) }).unwrap(); f.run(&mut k, 1.0); assert!((k.state().fingers[0].sent - 30.0).abs() < 0.5); f.run(&mut k, 1.5); assert!((f.deg[1] - 60.0).abs() < 0.1); }
    #[test] fn bad_commands_are_refused() {
        let (mut f, mut k) = ready(); let s = k.state().seq;
        for c in [Cmd::Move { deg: vec![0.0; 2], speed_deg_s: None }, Cmd::Move { deg: vec![0.0, 0.0, 90.0], speed_deg_s: None }, Cmd::Move { deg: vec![f64::NAN; 3], speed_deg_s: None }, Cmd::Move { deg: vec![0.0; 3], speed_deg_s: Some(1e4) },
                  Cmd::Grip { close_deg: None, torque_nm: Some(2.0), speed_deg_s: None }, Cmd::Grip { close_deg: Some(f64::NAN), torque_nm: None, speed_deg_s: None }, Cmd::Open { speed_deg_s: Some(f64::NAN) }] { assert!(k.command(&c).is_err(), "{c:?}"); }
        assert_eq!(k.state().seq, s); f.run(&mut k, 0.5); assert!(f.deg[0].abs() < 1e-6);
    }
    #[test] fn grip_holds_then_notices_a_drop() {
        let (mut f, mut k) = ready(); f.wall = vec![3.0, 5.0, 4.0]; k.command(&GRIP).unwrap(); f.run(&mut k, 0.2); assert_eq!(k.state().grip, GripState::Closing);
        f.run(&mut k, 2.0); assert_eq!(k.state().grip, GripState::Holding); assert!(k.state().fingers.iter().all(|f| f.touching)); f.run(&mut k, 5.0); assert_eq!(k.state().grip, GripState::Holding);
        f.wall = vec![13.1, 13.6, 13.1]; f.run(&mut k, 0.8); assert_eq!(k.state().grip, GripState::Dropped);
    }
    #[test] fn letting_go_starts_at_once() { let (mut f, mut k) = ready(); f.wall = vec![3.0; 3]; k.command(&GRIP).unwrap(); f.run(&mut k, 3.0); assert_eq!(k.state().grip, GripState::Holding); k.command(&Cmd::Open { speed_deg_s: None }).unwrap(); f.run(&mut k, 0.3); assert!(f.deg[0] < 2.0, "{}", f.deg[0]); }
    #[test] fn empty_grip_is_a_miss() { let (mut f, mut k) = ready(); k.command(&GRIP).unwrap(); f.run(&mut k, 2.5); assert_eq!(k.state().grip, GripState::Missed); }
    #[test] fn fingers_meeting_each_other_is_a_miss() { let (mut f, mut k) = ready(); f.wall = vec![13.1, 13.6, 13.1]; k.command(&GRIP).unwrap(); f.run(&mut k, 2.5); assert_eq!(k.state().grip, GripState::Missed); }
    #[test] fn one_finger_is_not_a_grip() { let (mut f, mut k) = ready(); f.wall[0] = 5.0; k.command(&GRIP).unwrap(); f.run(&mut k, 2.5); assert_eq!(k.state().grip, GripState::Missed); }
    #[test] fn stop_turns_the_motors_off_at_once() { let (mut f, mut k) = ready(); k.command(&GRIP).unwrap(); f.run(&mut k, 0.2); k.command(&Cmd::Stop {}).unwrap(); assert!(!k.output().on); assert!(k.command(&GRIP).is_err()); }
    #[test] fn hot_servo_stops_the_hand() { let (mut f, mut k) = ready(); f.temp = 60.0; f.run(&mut k, 1.0); assert!(f.on && k.state().warning.is_some()); f.temp = 66.0; f.run(&mut k, 0.2); assert!(f.on); f.run(&mut k, 0.3); assert!(!f.on); assert!(k.command(&Cmd::Enable {}).unwrap_err().contains("hot"));
        k.command(&Cmd::ClearFault {}).unwrap(); assert_eq!(k.state().mode, Mode::Off); f.run(&mut k, 0.5); assert_eq!(k.state().mode, Mode::Fault); }
    #[test] fn low_supply_and_lost_servo_stop_the_hand() {
        let (mut f, mut k) = ready(); f.volts = 5.0; f.run(&mut k, 0.5); assert_eq!(k.state().mode, Mode::Fault);
        let (mut f, mut k) = ready(); f.dead = true; f.run(&mut k, 0.1); assert!(f.on); f.run(&mut k, 0.1); assert!(!f.on); assert!(k.state().fault.as_ref().unwrap().contains("servo 2"));
        k.command(&Cmd::ClearFault {}).unwrap(); assert!(k.command(&Cmd::Enable {}).is_err());
    }
    #[test] fn reversed_finger_reads_the_right_way() { let c = cfg(); for f in &c.finger { assert!((f.to_finger(f.to_servo(33.0)) - 33.0).abs() < 1e-9); } }
    #[test] fn shipped_settings_are_valid() { for t in [include_str!("../../config/v2.toml"), include_str!("../../config/v3.toml"), include_str!("../../config/sim_v2.toml"), include_str!("../../config/sim_v3.toml")] { toml::from_str::<Config>(t).unwrap().check().unwrap(); } }
    #[test] fn wrap_point_is_caught() { let mut c = cfg(); c.finger[0].zero_deg = 150.0; assert!(c.check().is_err()); }
}
