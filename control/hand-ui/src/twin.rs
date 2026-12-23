//! The live twin's window: shows the picture and numbers that sim/twin.py sends. Stop goes straight to the driver, not through the twin.
use crate::{report, Args, Learned, TwinWindow};
use anyhow::{anyhow, Result};
use hand_core::msg::{Cmd, Mode};
use hand_node::{net, Client};
use serde::Deserialize;
use slint::{ComponentHandle, Image, Model, ModelRc, Rgb8Pixel, SharedPixelBuffer, Timer, TimerMode, VecModel};
use std::{io::Write, process::{Command, Stdio}, rc::Rc, sync::{Arc, Mutex}, time::{Duration, Instant}};
use zenoh::Wait;

#[derive(Deserialize, Clone)] struct Row { name: String, before: String, now: String, unit: String, changed: bool }
#[derive(Deserialize, Clone)] struct Info { busy: bool, stage: i32, round: i32, rounds: i32, text: String, gap: f64, errors: Vec<f32>, learned: Vec<Row> }
#[derive(Default)] struct Inbox { picture: Option<SharedPixelBuffer<Rgb8Pixel>>, info: Option<(Instant, Info)> }

pub fn run(a: &Args, c: Client) -> Result<()> {
    let z = net::join(&a.twin_at)?; let key = format!("extrahand/{}/twin", a.hand); let inbox: Arc<Mutex<Inbox>> = Default::default(); let ze = |e: zenoh::Error| anyhow!("{e}");
    { let i = inbox.clone(); z.declare_subscriber(format!("{key}/picture")).callback(move |s| {
        let b = s.payload().to_bytes(); if b.len() < 8 { return; } let n = |k: usize| u32::from_le_bytes([b[k], b[k + 1], b[k + 2], b[k + 3]]); let (w, h) = (n(0), n(4));
        if b.len() as u64 == 8 + 3 * w as u64 * h as u64 { i.lock().unwrap().picture = Some(SharedPixelBuffer::clone_from_slice(&b[8..], w, h)); }
    }).background().wait().map_err(ze)?; }
    { let i = inbox.clone(); z.declare_subscriber(format!("{key}/info")).callback(move |s| if let Ok(v) = serde_json::from_slice(&s.payload().to_bytes()) { i.lock().unwrap().info = Some((Instant::now(), v)); }).background().wait().map_err(ze)?; }
    let w = TwinWindow::new()?; w.set_hand(a.hand.to_uppercase().into()); let say = Arc::new(z.declare_publisher(format!("{key}/do")).wait().map_err(ze)?); let said: Arc<Mutex<String>> = Default::default();
    { let s = say.clone(); w.on_begin(move || { let _ = s.put(r#"{"do":"start"}"#).wait(); }); } { let s = say.clone(); w.on_look(move |a, e, q| { let _ = s.put(format!("{{\"view\":[{a},{e},{q}]}}")).wait(); }); }
    { let (s, c, said) = (say.clone(), c.clone(), said.clone()); w.on_stop(move || { let (s, c, said) = (s.clone(), c.clone(), said.clone()); std::thread::spawn(move || { report(&c, &said, &Cmd::Stop {}); let _ = s.put(r#"{"do":"stop"}"#).wait(); }); }); }
    let errors = Rc::new(VecModel::<f32>::default()); let rows = Rc::new(VecModel::<Learned>::default()); w.set_errors(ModelRc::from(errors.clone())); w.set_learned(ModelRc::from(rows.clone()));
    let mut film = a.film.as_ref().map(|p| (p.clone(), None::<std::process::Child>)); let (weak, timer, born, mut n, mut gap) = (w.as_weak(), Timer::default(), Instant::now(), 0u64, 0.0f64); let shot = a.shot.clone();
    let mut acts: Vec<(f64, Vec<String>)> = vec![]; let mut at = 1.0; for s in a.act.iter().flat_map(|s| s.split(',')) { let v: Vec<String> = s.split_whitespace().map(String::from).collect(); if v[0] == "wait" { at += v[1].parse::<f64>()?; } else { acts.push((at, v)); at += 0.1; } } let end = at + 0.5; acts.reverse();
    timer.start(TimerMode::Repeated, Duration::from_millis(33), move || {
        let Some(w) = weak.upgrade() else { return }; let st = c.state(); w.set_online(st.is_some()); n += 1;
        let (pic, info) = { let mut b = inbox.lock().unwrap(); (b.picture.take(), b.info.clone().filter(|i| i.0.elapsed() < Duration::from_secs(1)).map(|i| i.1)) };
        if let Some(p) = pic { w.set_picture(Image::from_rgb8(p)); w.set_has_picture(true); } w.set_twin(info.is_some());
        if let Some(s) = &st { w.set_simulated(s.simulated); }
        let fault = st.as_ref().filter(|s| s.mode == Mode::Fault).and_then(|s| s.fault.clone()); let said = said.lock().unwrap().clone();
        if let Some(i) = &info {
            gap += 0.25 * (i.gap - gap); w.set_gap(format!("{gap:.1}°").into()); w.set_gap_big(gap > 0.8); w.set_busy(i.busy); w.set_stage(i.stage); w.set_lap(i.round); w.set_rounds(i.rounds); w.set_error_top(i.errors.iter().fold(0.5, |a, b| a.max(*b)));
            if errors.iter().ne(i.errors.iter().copied()) { errors.set_vec(i.errors.clone()); } let l: Vec<_> = i.learned.iter().map(|r| Learned { name: r.name.as_str().into(), before: r.before.as_str().into(), now: r.now.as_str().into(), unit: r.unit.as_str().into(), changed: r.changed }).collect(); if rows.iter().ne(l.iter().cloned()) { rows.set_vec(l); }
        } else { w.set_busy(false); }
        w.set_trouble(fault.is_some() || !said.is_empty() || st.is_none()); w.set_note(if st.is_none() { "No connection to the hand: start hand-driver".into() } else if let Some(f) = fault { format!("Stopped: {f}").into() } else if !said.is_empty() { said.into() } else { info.map(|i| i.text).unwrap_or("The twin is not running: start sim/twin.py".into()).into() });
        let t = born.elapsed().as_secs_f64(); while acts.last().is_some_and(|a| a.0 <= t) { crate::act(w.window(), &acts.pop().unwrap().1); }
        if let (Some((p, ff)), true) = (&mut film, n % 3 == 0) { if let Ok(b) = w.window().take_snapshot() {
            let f = ff.get_or_insert_with(|| Command::new("ffmpeg").args(["-y", "-loglevel", "error", "-use_wallclock_as_timestamps", "1", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", &format!("{}x{}", b.width(), b.height()), "-i", "-", "-vf", "fps=30,scale=1920:-2", "-c:v", "h264_videotoolbox", "-b:v", "9M", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]).arg(p).stdin(Stdio::piped()).spawn().expect("ffmpeg"));
            let _ = f.stdin.as_mut().unwrap().write_all(b.as_bytes());
        } }
        if (shot.is_some() || film.is_some()) && t > end { if let (Some(p), Ok(b)) = (&shot, w.window().take_snapshot()) { let mut o = format!("P6 {} {} 255\n", b.width(), b.height()).into_bytes(); for q in b.as_slice() { o.extend([q.r, q.g, q.b]); } let _ = std::fs::write(p, o); } if let Some((_, Some(f))) = &mut film { drop(f.stdin.take()); let _ = f.wait(); } film = None; let _ = slint::quit_event_loop(); }
    });
    w.run()?; let _ = say.put(r#"{"do":"stop"}"#).wait(); Ok(())           // no screen, no unattended loop
}
