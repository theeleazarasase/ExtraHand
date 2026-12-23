//! Runs saved steps, sends single commands, and runs the motion that measures the real servos.
use anyhow::{bail, ensure, Result};
use clap::{Parser, Subcommand};
use hand_core::{msg::{Cmd, GripState, Mode, State}, task::{Flow, Step, Task}};
use hand_node::{net, Client};
use std::{io::Write, path::PathBuf, time::{Duration, Instant}};

#[derive(Parser)] #[command(about = "Task runner for extraHand")]
struct Args { #[arg(long, default_value = "v2", global = true)] hand: String, #[arg(long, default_value = net::LOCAL, global = true)] at: String, #[command(subcommand)] cmd: What }
#[derive(Subcommand)]
enum What {
    /// run a task file
    Run { file: PathBuf },
    /// turn the motors off
    Stop,
    /// print the hand's state once
    Status,
    /// send one command as JSON, for example '{"do":"open"}'
    Send { json: String },
    /// move the empty hand through steps, slow sweeps and faster waves. Log it with hand-driver --log
    Measure,
}

fn main() -> Result<()> {
    let a = Args::parse(); let c = Client::connect(&a.at, &a.hand)?; let s = c.wait_state(3.0)?;
    match a.cmd {
        What::Stop => { c.send(&Cmd::Stop {})?; println!("motors off"); }
        What::Send { json } => { c.send(&serde_json::from_str(&json)?)?; println!("accepted"); }
        What::Status => print(&s),
        What::Run { file } => { let t = Task::load(&file)?; if let Err(e) = run(&c, &t) { let _ = c.send(&Cmd::Stop {}); bail!("{e}. The motors are off"); } }
        What::Measure => { let r = measure(&c, &s); let _ = c.send(&Cmd::Stop {}); r?; println!("done, motors off"); }
    }
    Ok(())
}
fn print(s: &State) {
    println!("{} on {}: {:?}, grip {:?}, {:.0} Hz{}", s.name, s.port, s.mode, s.grip, s.loop_hz, s.fault.as_ref().or(s.warning.as_ref()).map(|w| format!(", {w}")).unwrap_or_default());
    for (i, f) in s.fingers.iter().enumerate() { println!("  finger {}: {:6.1} deg, load {:4.0} %, {:.2} A, {:.0} C, {:.1} V{}", i + 1, f.deg, 100.0 * f.load, f.amps, f.temp, f.volts, if f.touching { ", touching" } else { "" }); }
}
fn live(c: &Client) -> Result<State> { let s = c.wait_state(0.5)?; if s.mode == Mode::Fault { bail!("the hand stopped: {}", s.fault.unwrap_or_default()); } Ok(s) }
const TICK: Duration = Duration::from_millis(20);

fn run(c: &Client, t: &Task) -> Result<()> {
    println!("{}", t.name); let mut seq = 0;
    for r in 0..t.repeat {
        if t.repeat > 1 { println!("round {} of {}", r + 1, t.repeat); }
        for (i, s) in t.step.iter().enumerate() {
            match s {
                Step::Hand(m) => { println!("{:2}. {}", i + 1, serde_json::to_value(m)?["do"].as_str().unwrap_or("")); seq = c.send(m)?; }
                Step::Flow(Flow::Ask { text }) => { print!("{:2}. {text}: ", i + 1); std::io::stdout().flush()?; let mut l = String::new(); ensure!(std::io::stdin().read_line(&mut l)? > 0, "cancelled"); live(c)?; }
                Step::Flow(Flow::Wait { s, expect }) => {
                    println!("{:2}. wait {s} s", i + 1); let end = Instant::now() + Duration::from_secs_f64(*s);
                    while Instant::now() < end { let st = live(c)?; if let Some(x) = expect { ensure!(st.seq < seq || st.grip == *x, "the grip went from {x:?} to {:?}", st.grip); } std::thread::sleep(TICK); }
                }
                Step::Flow(Flow::Expect { grip, within_s }) => {
                    let end = Instant::now() + Duration::from_secs_f64(*within_s);
                    loop {
                        let st = live(c)?; let now = if st.seq >= seq { st.grip } else { GripState::Closing };          // ignore states from before the last command
                        if now == *grip { println!("{:2}. grip is {now:?} at {}", i + 1, st.fingers.iter().map(|f| format!("{:.1}", f.deg)).collect::<Vec<_>>().join(", ") + " deg"); break; }
                        ensure!(now == GripState::Closing && Instant::now() < end, "expected the grip to be {grip:?}, it is {now:?}"); std::thread::sleep(TICK);
                    }
                }
            }
        }
    }
    println!("task done"); Ok(())
}

/// About 22 s, empty hand, -18 to 8 deg: the fingertips meet at about 13 deg.
fn measure(c: &Client, s: &State) -> Result<()> {
    let n = s.fingers.len(); let go = |d: f64, v: f64| c.send(&Cmd::Move { deg: vec![d; n], speed_deg_s: Some(v) }).map(|_| ()); let nap = |s: f64| std::thread::sleep(Duration::from_secs_f64(s)); let fast = 200.0;
    c.send(&Cmd::Enable {})?; go(-18.0, 60.0)?; nap(1.5);
    println!("steps"); for d in [8.0, -12.0, 3.0, 0.0, 3.0, -18.0] { live(c)?; go(d, fast)?; nap(0.8); }
    println!("slow sweep"); go(8.0, 10.0)?; nap(2.8); live(c)?; go(-18.0, 10.0)?; nap(2.8); go(-5.0, 60.0)?; nap(0.6);
    println!("waves"); let t0 = Instant::now(); let total = 8.0; let mut ph = 0.0; let mut last = 0.0;
    loop { let t = t0.elapsed().as_secs_f64(); if t > total { break; } let hz = 0.4 * (3.0f64 / 0.4).powf(t / total); ph += std::f64::consts::TAU * hz * (t - last); last = t; live(c)?; go(-5.0 + 10.0 * ph.sin(), fast)?; std::thread::sleep(TICK); }
    go(-18.0, 60.0)?; nap(0.8); Ok(())
}
