//! Control screen. It only talks to hand-driver over Zenoh, so closing it never changes what the hand is doing.
use anyhow::Result;
use clap::Parser;
use hand_core::msg::{Cmd, GripState, Mode};
use hand_node::{net, Client};
use slint::{ComponentHandle, Model, ModelRc, SharedString, Timer, TimerMode, VecModel};
use std::{cell::RefCell, rc::Rc, sync::{mpsc, Arc, Mutex}, time::Duration};
mod twin;
slint::include_modules!();

#[derive(Parser)] #[command(about = "Control screen for extraHand")]
struct Args { #[arg(long, default_value = "v2")] hand: String, /// show the live twin (sim/twin.py must be running) instead of the manual controls
    #[arg(long)] twin: bool, #[arg(long, default_value = "tcp/127.0.0.1:7448")] twin_at: String, /// save the twin window as a video while it runs
    #[arg(long, hide = true)] film: Option<std::path::PathBuf>,
    #[arg(long, default_value = net::LOCAL)] at: String, /// save a picture of the window after 2 s, then close
    #[arg(long)] shot: Option<std::path::PathBuf>,
    /// for tests: "click X Y", "key esc" and "wait S", separated by commas, before the picture
    #[arg(long, hide = true)] act: Option<String> }

fn main() -> Result<()> {
    let a = Args::parse(); let c = Client::connect(&a.at, &a.hand)?; if a.twin { return twin::run(&a, c); } let w = HandWindow::new()?; w.set_hand(a.hand.to_uppercase().into());
    // commands go out on their own thread so the window never waits for the driver. Stop has its own path and skips the queue.
    let said: Arc<Mutex<String>> = Default::default(); let (tx, rx) = mpsc::channel::<Cmd>();
    { let (c, said) = (c.clone(), said.clone()); std::thread::spawn(move || while let Ok(mut m) = rx.recv() {
        while let (Cmd::Move { .. }, Ok(n)) = (&m, rx.try_recv()) { let keep = matches!(n, Cmd::Move { .. }); if !keep { report(&c, &said, &m); } m = n; }      // while dragging, only the newest position matters
        report(&c, &said, &m);
    }); }
    let send = move |m: Cmd| { let _ = tx.send(m); };
    { let s = send.clone(); w.on_enable(move || s(Cmd::Enable {})); } { let s = send.clone(); w.on_clear(move || s(Cmd::ClearFault {})); } { let s = send.clone(); w.on_open(move || s(Cmd::Open { speed_deg_s: None })); }
    { let s = send.clone(); w.on_grip_now(move |t| s(Cmd::Grip { close_deg: None, torque_nm: Some((t as f64 * 1000.0).floor() / 1000.0), speed_deg_s: None })); }
    { let (c, said) = (c.clone(), said.clone()); w.on_stop(move || { let (c, said) = (c.clone(), said.clone()); std::thread::spawn(move || report(&c, &said, &Cmd::Stop {})); }); }
    let goals = Rc::new(VecModel::<f32>::default()); let rows = Rc::new(VecModel::<FingerRow>::default()); w.set_goals(ModelRc::from(goals.clone())); w.set_fingers(ModelRc::from(rows.clone()));
    { let (s, g) = (send.clone(), goals.clone()); w.on_move(move |_, _| s(Cmd::Move { deg: g.iter().map(|v| v as f64).collect(), speed_deg_s: None })); }

    let timer = Timer::default(); let weak = w.as_weak(); let seen = RefCell::new((false, 0u64));
    timer.start(TimerMode::Repeated, Duration::from_millis(33), move || {
        let Some(w) = weak.upgrade() else { return }; let st = c.state(); w.set_online(st.is_some());
        let Some(s) = st else { w.set_on(false); w.set_fault(false); w.set_grip("No connection".into()); w.set_grip_good(false); w.set_grip_bad(false); w.set_note("Start hand-driver to connect".into()); return };
        let on = s.mode == Mode::Ready; w.set_on(on); w.set_fault(s.mode == Mode::Fault); w.set_port(s.port.clone().into()); w.set_simulated(s.simulated);
        w.set_open_deg(s.open_deg as f32); w.set_close_deg(s.close_deg as f32); w.set_rate(format!("{:.0} Hz", s.loop_hz).into()); w.set_volts(format!("{:.1} V", s.fingers.iter().map(|f| f.volts).fold(f64::MAX, f64::min)).into());
        let mut k = seen.borrow_mut(); if !k.0 { w.set_torque_max(s.torque_limit_nm as f32); w.set_torque(s.torque_limit_nm as f32); }
        let (t, good, bad) = match (s.mode, s.grip) { (Mode::Off, _) => ("Motors off", false, false), (Mode::Fault, _) => ("Stopped", false, true), (_, GripState::Idle) => ("Ready", false, false), (_, GripState::Closing) => ("Closing", false, false),
            (_, GripState::Holding) => ("Holding an object", true, false), (_, GripState::Missed) => ("Nothing in the grip", false, true), (_, GripState::Dropped) => ("Dropped it", false, true) };
        w.set_grip(t.into()); w.set_grip_good(good); w.set_grip_bad(bad); w.set_note(SharedString::from(s.fault.clone().or(s.warning.clone()).unwrap_or_else(|| said.lock().unwrap().clone())));
        let new: Vec<_> = s.fingers.iter().map(|f| FingerRow { deg: f.deg as f32, sent: f.sent as f32, load: f.load as f32, amps: f.amps as f32, temp: f.temp as f32, touching: f.touching }).collect();
        if rows.row_count() != new.len() { rows.set_vec(new); } else { for (i, r) in new.into_iter().enumerate() { rows.set_row_data(i, r); } }
        // the sliders follow the hand after every command, except while one is being dragged (its own moves carry the same goals)
        if !k.0 || !on || s.seq != k.1 { let g: Vec<f32> = s.fingers.iter().map(|f| f.goal as f32).collect(); if goals.row_count() != g.len() { goals.set_vec(g); } else if s.grip != GripState::Idle || !on || k.1 == 0 || is_open(&s) { for (i, v) in g.into_iter().enumerate() { goals.set_row_data(i, v); } } }
        *k = (true, s.seq);
    });
    let shot = Timer::default(); let mut acts = vec![]; let mut at = 1.0f64;
    for s in a.act.iter().flat_map(|s| s.split(',')) { let v: Vec<String> = s.split_whitespace().map(String::from).collect(); if v[0] == "wait" { at += v[1].parse::<f64>()?; continue; }
        let (k, weak) = (Timer::default(), w.as_weak()); k.start(TimerMode::SingleShot, Duration::from_secs_f64(at), move || { if let Some(w) = weak.upgrade() { act(w.window(), &v); } }); at += 0.1; acts.push(k); }
    if let Some(p) = a.shot { let weak = w.as_weak(); shot.start(TimerMode::SingleShot, Duration::from_secs_f64(at + 1.0), move || { if let Some(w) = weak.upgrade() { match w.window().take_snapshot() { Ok(b) => { let mut o = format!("P6 {} {} 255\n", b.width(), b.height()).into_bytes(); for q in b.as_slice() { o.extend([q.r, q.g, q.b]); } let _ = std::fs::write(&p, o); } Err(e) => eprintln!("no picture: {e}") } } let _ = slint::quit_event_loop(); }); }
    w.run()?; Ok(())
}
fn act(w: &slint::Window, v: &[String]) {
    use slint::platform::{Key, PointerEventButton::Left, WindowEvent as E};
    if v[0] == "key" { let k: SharedString = if v[1] == "esc" { Key::Escape.into() } else { " ".into() }; w.dispatch_event(E::KeyPressed { text: k.clone() }); w.dispatch_event(E::KeyReleased { text: k }); return; }
    let y: f32 = v[2].parse().unwrap_or(0.0); let h = w.size().to_logical(w.scale_factor()).height;       // negative: up from the bottom edge
    let p = slint::LogicalPosition::new(v[1].parse().unwrap_or(0.0), if y < 0.0 { h + y } else { y });
    for e in [E::PointerMoved { position: p }, E::PointerPressed { position: p, button: Left }, E::PointerReleased { position: p, button: Left }] { w.dispatch_event(e); }
}
fn is_open(s: &hand_core::msg::State) -> bool { s.fingers.iter().all(|f| (f.goal - s.open_deg).abs() < 1e-6) }
fn report(c: &Client, said: &Mutex<String>, m: &Cmd) { let t = c.send(m).err().map(|e| e.to_string()).unwrap_or_default(); *said.lock().unwrap() = t; }
