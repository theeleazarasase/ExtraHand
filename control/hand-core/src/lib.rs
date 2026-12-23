//! extraHand logic with no hardware and no network code, so all of it is tested on any computer.
//! * [`config`]: the hand's TOML settings (fingers, limits, grip sensing) and servo <-> finger angles
//! * [`control`]: the state machine: enable, stop, faults, smooth moves, grip sensing
//! * [`msg`]: commands and state as they travel over Zenoh (JSON)
//! * [`log`]: the CSV that a real run and a simulated run both write
//! * [`task`]: saved steps in TOML
pub mod config;
pub mod control;
pub mod log;
pub mod msg;
pub mod task;
