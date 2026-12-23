use anyhow::{anyhow, bail, Result};
use hand_core::msg::{cmd_key, state_key, Cmd, State};
use std::{sync::{Arc, Mutex}, time::{Duration, Instant}};
use zenoh::{Session, Wait};

type Latest = Arc<Mutex<Option<(Instant, State)>>>;

/// The other end of the driver, used by the task runner and the screen.
#[derive(Clone)]
pub struct Client { session: Session, name: String, latest: Latest }

impl Client {
    pub fn connect(at: &str, name: &str) -> Result<Self> {
        let session = crate::net::join(at)?;
        let latest: Latest = Default::default(); let l = latest.clone();
        session.declare_subscriber(state_key(name)).callback(move |s| {
            if let Ok(st) = serde_json::from_slice::<State>(&s.payload().to_bytes()) { *l.lock().unwrap() = Some((Instant::now(), st)); }
        }).background().wait().map_err(|e| anyhow!("{e}"))?;
        Ok(Self { session, name: name.into(), latest })
    }
    /// The newest state, or nothing if the driver has been silent for half a second.
    pub fn state(&self) -> Option<State> { self.latest.lock().unwrap().as_ref().filter(|(t, _)| t.elapsed() < Duration::from_millis(500)).map(|(_, s)| s.clone()) }
    pub fn wait_state(&self, s: f64) -> Result<State> {
        let end = Instant::now() + Duration::from_secs_f64(s);
        loop { if let Some(st) = self.state() { return Ok(st); } if Instant::now() > end { bail!("no hand-driver is running for \"{}\"", self.name); } std::thread::sleep(Duration::from_millis(10)); }
    }
    /// Sends a command and waits for the driver to accept or refuse it. Returns its number, see `State::seq`.
    pub fn send(&self, c: &Cmd) -> Result<u64> {
        let r = self.session.get(cmd_key(&self.name)).payload(serde_json::to_vec(c)?).timeout(Duration::from_secs(1)).wait().map_err(|e| anyhow!("{e}"))?;
        match r.recv() {
            Err(_) => bail!("the driver did not answer: is hand-driver running?"),
            Ok(r) => match r.result() {
                Ok(s) => Ok(serde_json::from_slice(&s.payload().to_bytes())?),
                Err(e) => bail!("{}", String::from_utf8_lossy(&e.payload().to_bytes())),
            },
        }
    }
}
