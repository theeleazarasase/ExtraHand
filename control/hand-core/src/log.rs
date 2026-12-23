use crate::{config::Config, msg::State};
use anyhow::Result;
use std::{fs::File, io::{BufWriter, Write}, path::Path};

/// One row per control cycle. The first line holds the settings as JSON, so a log explains itself.
pub struct Log { w: BufWriter<File> }
impl Log {
    pub fn create(path: &Path, cfg: &Config, port: &str, simulated: bool) -> Result<Self> {
        if let Some(d) = path.parent() { std::fs::create_dir_all(d)?; }
        let mut w = BufWriter::new(File::create(path)?);
        writeln!(w, "# {}", serde_json::json!({ "config": cfg, "port": port, "simulated": simulated }))?;
        write!(w, "t,mode,grip")?;
        for i in 1..=cfg.n() { for c in ["sent", "deg", "vel", "load", "amps", "temp", "volts"] { write!(w, ",{c}{i}")?; } }
        writeln!(w)?;
        Ok(Self { w })
    }
    pub fn row(&mut self, t: f64, s: &State) -> Result<()> {
        write!(self.w, "{t:.4},{},{}", s.mode as u8, s.grip as u8)?;
        for f in &s.fingers { write!(self.w, ",{:.3},{:.3},{:.2},{:.3},{:.3},{:.0},{:.1}", f.sent, f.deg, f.vel, f.load, f.amps, f.temp, f.volts)?; }
        writeln!(self.w)?;
        Ok(())
    }
    pub fn flush(&mut self) -> Result<()> { Ok(self.w.flush()?) }
}
