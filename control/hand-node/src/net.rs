use anyhow::{anyhow, Result};
use zenoh::{Config, Session, Wait};

/// This computer only, so nobody else on the network can move the hand.
pub const LOCAL: &str = "tcp/127.0.0.1:7447";

fn config(listen: &[&str], connect: &[&str]) -> Result<Config> {
    let mut c = Config::default();
    for (k, v) in [("mode", "\"peer\"".to_string()), ("scouting/multicast/enabled", "false".into()), ("listen/endpoints", serde_json::to_string(listen)?), ("connect/endpoints", serde_json::to_string(connect)?)] {
        c.insert_json5(k, &v).map_err(|e| anyhow!("zenoh setting {k}: {e}"))?;
    }
    Ok(c)
}
pub fn serve(at: &str) -> Result<Session> { zenoh::open(config(&[at], &[])?).wait().map_err(|e| anyhow!("cannot open {at} (is another hand-driver running?): {e}")) }
pub fn join(at: &str) -> Result<Session> { zenoh::open(config(&[], &[at])?).wait().map_err(|e| anyhow!("cannot start Zenoh: {e}")) }
