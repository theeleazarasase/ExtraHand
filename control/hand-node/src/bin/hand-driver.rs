//! The only program that talks to the servos. Runs the 100 Hz loop, takes commands over Zenoh, publishes the state, writes the log.
use anyhow::{anyhow, ensure, Context, Result};
use clap::{Parser, Subcommand};
use hand_core::{config::Config, control::Controller, log::Log, msg::{cmd_key, state_key, Cmd, Mode}};
use hand_node::{bus::{self, Bus}, net};
use std::{io::Write, path::{Path, PathBuf}, sync::{atomic::{AtomicBool, Ordering}, mpsc, Arc}, time::{Duration, Instant}};
use zenoh::{query::Query, Wait};

#[derive(Parser)] #[command(about = "Driver for the extraHand servos")]
struct Args { #[command(subcommand)] cmd: What }
#[derive(Subcommand)]
enum What {
    /// run the hand
    Run { #[arg(long, default_value = "config/v2.toml")] config: PathBuf, #[arg(long, default_value = "auto")] port: String, /// write every cycle to this CSV
        #[arg(long)] log: Option<PathBuf>, #[arg(long, default_value = net::LOCAL)] at: String, #[arg(long, default_value_t = 100.0)] hz: f64 },
    /// list USB serial adapters and the servos that answer
    Scan { #[arg(long, default_value = "auto")] port: String },
    /// give one servo a new id: connect only that servo
    SetId { #[arg(long, default_value = "auto")] port: String, #[arg(long, default_value_t = 1)] from: u8, #[arg(long)] to: u8 },
    /// turn one bare servo to its middle and leave it there, before the horn goes on
    Center { #[arg(long, default_value = "auto")] port: String, #[arg(long)] id: u8 },
    /// find each finger's straight position and closing direction, and save them in the config
    Calibrate { #[arg(long, default_value = "config/v2.toml")] config: PathBuf, #[arg(long, default_value = "auto")] port: String },
}

fn main() -> Result<()> {
    match Args::parse().cmd {
        What::Run { config, port, log, at, hz } => run(&config, &port, log.as_deref(), &at, hz),
        What::Scan { port } => {
            for p in bus::usb_ports()? { println!("USB adapter: {p}"); }
            let mut b = Bus::open(&bus::find_port(&port)?, &[])?; let f: Vec<_> = (1..=20).filter(|i| b.ping(*i)).collect();
            println!("servos on {}: {}", b.name, if f.is_empty() { "none (checked ids 1 to 20)".into() } else { format!("{f:?}") }); Ok(())
        }
        What::SetId { port, from, to } => { let mut b = Bus::open(&bus::find_port(&port)?, &[])?; let n = (1..=20).filter(|i| b.ping(*i)).count(); ensure!(n <= 1, "{n} servos are connected: leave only the one to change"); b.set_id(from, to)?; println!("servo {from} is now servo {to}"); Ok(()) }
        What::Center { port, id } => {
            let mut b = Bus::open(&bus::find_port(&port)?, &[id])?; b.check()?; let from = b.read()?[0].deg; println!("servo {id} is at {from:.0} deg, turning to its middle");
            let mut go = || -> Result<f64> { b.write_goals(&[from], 60.0, 0.2)?; b.motors(true)?; b.write_goals(&[0.0], 60.0, 0.2)?; std::thread::sleep(Duration::from_secs_f64(from.abs() / 40.0 + 0.7)); Ok(b.read()?[0].deg) };
            let r = go(); let _ = b.motors(false); let at = r?; ensure!(at.abs() < 4.0, "it stopped at {at:.0} deg: is something blocking it?"); println!("done, at {at:.1} deg. Fit the horn now, without turning the shaft"); Ok(())
        }
        What::Calibrate { config, port } => calibrate(&config, &port),
    }
}

fn run(path: &Path, port: &str, log: Option<&Path>, at: &str, hz: f64) -> Result<()> {
    ensure!((20.0..=250.0).contains(&hz), "hz must be from 20 to 250");
    let cfg = Config::load(path)?; let ids: Vec<u8> = cfg.finger.iter().map(|f| f.id).collect();
    let mut bus = Bus::open(&bus::find_port(port)?, &ids)?; bus.check()?; bus.motors(false)?;
    let mut ctl = Controller::new(cfg.clone(), &bus.name, bus.simulated); let mut log = log.map(|p| Log::create(p, &cfg, &bus.name, bus.simulated)).transpose()?;
    let quit = Arc::new(AtomicBool::new(false)); { let q = quit.clone(); ctrlc::set_handler(move || q.store(true, Ordering::Relaxed))?; }
    let z = net::serve(at)?; let (tx, rx) = mpsc::sync_channel::<Query>(32);
    let _q = z.declare_queryable(cmd_key(&cfg.name)).callback(move |q| { let _ = tx.try_send(q); }).wait().map_err(|e| anyhow!("{e}"))?;
    let publ = z.declare_publisher(state_key(&cfg.name)).wait().map_err(|e| anyhow!("{e}"))?;
    println!("hand \"{}\" ready on {}{}", cfg.name, bus.name, if bus.simulated { " (simulated)" } else { "" });
    let dt = 1.0 / hz; let start = Instant::now(); let mut next = start; let mut last = start; let mut was_on = false; let mut n = 0u64; let mut rate = hz; let mut told = None; let servo_speed = cfg.limits.max_speed_deg_s * 1.3;
    hand_node::urgent();
    let res = loop {
        if quit.load(Ordering::Relaxed) { break Ok(()); }
        for q in rx.try_iter() { answer(&mut ctl, q); }
        let now = Instant::now(); let real_dt = (now - last).as_secs_f64().clamp(1e-4, 0.05); last = now; if n > 0 { rate += 0.02 * (1.0 / real_dt - rate); }
        let r = bus.read(); let out = ctl.step(if n == 0 { dt } else { real_dt }, r.as_deref().map_err(|e| e.to_string())); ctl.set_loop_hz(rate);
        // the goal goes out before the motors come on, so they never jump to an old goal
        let w = if out.on { bus.write_goals(&out.goals, servo_speed, out.torque_frac).and_then(|_| if was_on { Ok(()) } else { bus.motors(true) }) } else if was_on || n % 50 == 0 { bus.motors(false) } else { Ok(()) };
        was_on = if out.on { was_on || w.is_ok() } else { was_on && w.is_err() };                              // retry until the write goes through
        if let Err(e) = w { if n % 100 == 0 { eprintln!("write failed: {e}"); } }
        let s = ctl.state(); if let Some(l) = &mut log { if let Err(e) = l.row((now - start).as_secs_f64(), s) { break Err(e.context("cannot write the log")); } }
        let _ = publ.put(serde_json::to_vec(s)?).wait();
        if (s.mode == Mode::Fault) && told != s.fault { eprintln!("STOPPED: {}", s.fault.clone().unwrap_or_default()); } told = s.fault.clone();
        n += 1; next += Duration::from_secs_f64(dt); let now = Instant::now(); if next > now { std::thread::sleep(next - now); } else { next = now; }
    };
    for _ in 0..3 { let _ = bus.motors(false); std::thread::sleep(Duration::from_millis(5)); }                // always leave with the motors off
    if let Some(l) = &mut log { l.flush()?; } println!("motors off"); res
}

fn answer(ctl: &mut Controller, q: Query) {
    let r = q.payload().ok_or("empty command".to_string()).and_then(|p| serde_json::from_slice::<Cmd>(&p.to_bytes()).map_err(|e| format!("not a command: {e}"))).and_then(|c| ctl.command(&c));
    let _ = match r { Ok(()) => q.reply(q.key_expr().clone(), ctl.state().seq.to_string()).wait(), Err(e) => q.reply_err(e).wait() };
}

fn calibrate(path: &Path, port: &str) -> Result<()> {
    let cfg = Config::load(path)?; let ids: Vec<u8> = cfg.finger.iter().map(|f| f.id).collect(); let mut b = Bus::open(&bus::find_port(port)?, &ids)?; b.check()?; b.motors(false)?;
    println!("The motors are off, so you can move the fingers by hand.");
    let mut doc: toml_edit::DocumentMut = std::fs::read_to_string(path)?.parse()?; let mut new = cfg.clone();
    for i in 0..cfg.n() {
        ask(&format!("Finger {}: hold it straight, square to the palm, then press Enter", i + 1))?; let zero = mean(&mut b, i)?;
        ask(&format!("Finger {}: curl it about halfway closed, then press Enter", i + 1))?; let d = mean(&mut b, i)? - zero;
        ensure!((10.0..100.0).contains(&d.abs()), "finger {} moved {:.0} deg between the two positions, expected 10 to 100. Nothing was saved", i + 1, d.abs());
        let f = &mut new.finger[i]; f.zero_deg = (zero * 100.0).round() / 100.0; f.sign = d.signum(); f.calibrated = true;
        let t = doc["finger"].as_array_of_tables_mut().and_then(|a| a.get_mut(i)).context("no [[finger]] in the config")?; t["zero_deg"] = toml_edit::value(f.zero_deg); t["sign"] = toml_edit::value(f.sign); t["calibrated"] = toml_edit::value(true);
        println!("  straight at {:.1} deg on the servo, closes {}", f.zero_deg, if f.sign > 0.0 { "forward" } else { "backward" });
    }
    new.check()?; std::fs::write(path, doc.to_string())?; println!("saved in {}", path.display()); Ok(())
}
fn ask(t: &str) -> Result<()> { print!("{t}: "); std::io::stdout().flush()?; let mut s = String::new(); ensure!(std::io::stdin().read_line(&mut s)? > 0, "cancelled"); Ok(()) }
fn mean(b: &mut Bus, i: usize) -> Result<f64> { let mut s = 0.0; for _ in 0..20 { s += b.read()?[i].deg; std::thread::sleep(Duration::from_millis(10)); } Ok(s / 20.0) }
