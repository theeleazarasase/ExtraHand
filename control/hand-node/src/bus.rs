//! STS3215 servos on the Waveshare board. All fingers are read in one exchange and written in one, so they move together.
use anyhow::{anyhow, bail, ensure, Context, Result};
use hand_core::control::Reading;
use rustypot::DynamixelProtocolHandler;
use serialport::SerialPort;
use std::{path::Path, time::Duration};

const MODEL_STS3215: u16 = 777;
const BAUD: u32 = 1_000_000;
// servo registers
const ID: u8 = 5; const MODEL: u8 = 3; const MODE: u8 = 33; const TORQUE_ON: u8 = 40; const ACCEL: u8 = 41; const LOCK: u8 = 55; const PRESENT: u8 = 56;
const PRESENT_LEN: u8 = 15;

pub struct Bus { p: DynamixelProtocolHandler, port: Box<dyn SerialPort>, ids: Vec<u8>, pub name: String, pub simulated: bool }

/// "auto" picks the only USB serial adapter. The simulator is a pseudo-terminal, which has no baud rate.
pub fn find_port(want: &str) -> Result<String> {
    if want != "auto" { return Ok(want.into()); }
    let mut p = usb_ports()?;
    match p.len() { 1 => Ok(p.remove(0)), 0 => bail!("no USB serial adapter found: plug in the Waveshare board, or give --port"), _ => bail!("more than one USB serial adapter, choose with --port: {}", p.join(", ")) }
}
pub fn usb_ports() -> Result<Vec<String>> {
    Ok(serialport::available_ports()?.into_iter().filter(|p| matches!(p.port_type, serialport::SerialPortType::UsbPort(_)) && !p.port_name.contains("/tty.")).map(|p| p.port_name).collect())
}

fn e<T>(r: std::result::Result<T, Box<dyn std::error::Error>>) -> Result<T> { r.map_err(|e| anyhow!("{e}")) }
fn u16le(b: &[u8]) -> u16 { u16::from_le_bytes([b[0], b[1]]) }
/// the servo writes negative numbers as a sign bit plus a size
fn signed(v: u16, bit: u32) -> f64 { let m = (v & ((1 << bit) - 1)) as f64; if v >> bit & 1 == 1 { -m } else { m } }
pub fn deg_to_raw(d: f64) -> u16 { ((d + 180.0) * 4096.0 / 360.0).round().clamp(0.0, 4095.0) as u16 }
pub fn raw_to_deg(r: f64) -> f64 { r * 360.0 / 4096.0 - 180.0 }

pub fn decode(b: &[u8]) -> Result<Reading> {
    ensure!(b.len() == PRESENT_LEN as usize, "short answer from a servo");
    Ok(Reading { deg: raw_to_deg(signed(u16le(&b[0..]), 15)), vel: signed(u16le(&b[2..]), 15) * 360.0 / 4096.0, load: signed(u16le(&b[4..]), 10) / 1000.0,
        volts: b[6] as f64 * 0.1, temp: b[7] as f64, status: b[9], amps: signed(u16le(&b[13..]), 15) * 0.0065 })
}
/// acceleration, position, time, speed, torque limit: registers 41 to 49, so the torque limit is repeated with every goal
pub fn encode_goal(deg: f64, speed_deg_s: f64, torque_frac: f64) -> Vec<u8> {
    let sp = (speed_deg_s * 4096.0 / 360.0).round().clamp(1.0, 4000.0) as u16; let tq = (torque_frac * 1000.0).round().clamp(0.0, 1000.0) as u16;
    let mut v = vec![254]; for x in [deg_to_raw(deg), 0, sp, tq] { v.extend(x.to_le_bytes()); } v
}

impl Bus {
    pub fn open(port: &str, ids: &[u8]) -> Result<Self> {
        let real = std::fs::canonicalize(Path::new(port)).with_context(|| format!("no serial port at {port}"))?.to_string_lossy().into_owned();
        let simulated = real.starts_with("/dev/ttys") || real.starts_with("/dev/pts/");
        let port = serialport::new(&real, if simulated { 0 } else { BAUD }).timeout(Duration::from_millis(25)).open().with_context(|| format!("cannot open {real} (another program may be using it)"))?;
        Ok(Self { p: DynamixelProtocolHandler::v1(), port, ids: ids.to_vec(), name: if simulated { "simulator".into() } else { real }, simulated })
    }
    pub fn ping(&mut self, id: u8) -> bool { (0..2).any(|_| self.p.ping(self.port.as_mut(), id).unwrap_or(false)) }
    /// Every servo answers, is the right model, and is in position mode.
    pub fn check(&mut self) -> Result<()> {
        for id in self.ids.clone() {
            ensure!(self.ping(id), "servo {id} does not answer: check its cable, power and id (hand-driver scan)");
            let m = u16le(&e(self.p.read(self.port.as_mut(), id, MODEL, 2))?); ensure!(m == MODEL_STS3215, "servo {id} is model {m}, expected an STS3215 ({MODEL_STS3215})");
            let mode = e(self.p.read(self.port.as_mut(), id, MODE, 1))?[0]; ensure!(mode == 0, "servo {id} is in mode {mode}, it must be in position mode (0)");
        }
        Ok(())
    }
    pub fn read(&mut self) -> Result<Vec<Reading>> { let ids = self.ids.clone(); e(self.p.sync_read(self.port.as_mut(), &ids, PRESENT, PRESENT_LEN))?.iter().map(|b| decode(b)).collect() }
    pub fn write_goals(&mut self, deg: &[f64], speed_deg_s: f64, torque_frac: f64) -> Result<()> {
        let d: Vec<_> = deg.iter().map(|d| encode_goal(*d, speed_deg_s, torque_frac)).collect(); let ids = self.ids.clone();
        e(self.p.sync_write(self.port.as_mut(), &ids, ACCEL, &d))
    }
    pub fn motors(&mut self, on: bool) -> Result<()> { let ids = self.ids.clone(); e(self.p.sync_write(self.port.as_mut(), &ids, TORQUE_ON, &vec![vec![on as u8]; ids.len()])) }
    /// Permanent: the id is stored in the servo.
    pub fn set_id(&mut self, from: u8, to: u8) -> Result<()> {
        ensure!((1..=253).contains(&to), "ids go from 1 to 253"); ensure!(from != to, "it already has that id"); ensure!(self.ping(from), "no servo answers at id {from}"); ensure!(!self.ping(to), "id {to} is already used on this cable");
        e(self.p.write(self.port.as_mut(), from, TORQUE_ON, &[0]))?; e(self.p.write(self.port.as_mut(), from, LOCK, &[0]))?;
        let _ = self.p.write(self.port.as_mut(), from, ID, &[to]);                    // the answer may already come from the new id
        std::thread::sleep(Duration::from_millis(50));
        ensure!(self.ping(to), "the servo did not take the new id: try again"); e(self.p.write(self.port.as_mut(), to, LOCK, &[1]))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn angles_survive_the_trip() { for d in [-170.0, -20.0, 0.0, 33.3, 170.0] { assert!((raw_to_deg(deg_to_raw(d) as f64) - d).abs() < 0.05); } assert_eq!(deg_to_raw(0.0), 2048); }
    #[test] fn goal_bytes() { assert_eq!(encode_goal(0.0, 90.0, 0.229), vec![254, 0, 8, 0, 0, 0, 4, 229, 0]); }
    #[test] fn reading_bytes() {
        let r = decode(&[0, 8, 100, 128, 50, 4, 74, 31, 0, 0, 1, 0, 0, 20, 0]).unwrap();       // moving backward, load -5 %
        assert_eq!((r.deg, r.load, r.temp, r.status), (0.0, -0.05, 31.0, 0)); assert!((r.vel + 8.789).abs() < 0.01 && (r.volts - 7.4).abs() < 1e-9 && (r.amps - 0.13).abs() < 1e-9); assert!(decode(&[0; 4]).is_err());
    }
}
