//! What connects the hand logic to the world: the servo bus and Zenoh.
pub mod bus;
pub mod client;
pub mod net;
pub use client::Client;

/// Marks this thread as time-critical, so other programs do not hold up the servo loop. macOS only; elsewhere it does nothing.
pub fn urgent() {
    #[cfg(target_os = "macos")] {
        extern "C" { fn pthread_set_qos_class_self_np(class: u32, relative: i32) -> i32; }
        // SAFETY: a plain call into the system library that only changes this thread's priority. 0x21 is "user interactive".
        let _ = unsafe { pthread_set_qos_class_self_np(0x21, 0) };
    }
}
