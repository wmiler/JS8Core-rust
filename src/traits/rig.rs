//! Port of: `include/js8core/rig.hpp`
//! Radio CAT frequency/mode and PTT control interface (`RigControl`).

/// Callback invoked by [`RigControl`] whenever radio frequency, mode, online status, or PTT changes.
/// Callback invoked by [`RigControl`] when a CAT communication or serial/network error occurs.

use crate::types::RigState;

pub type RigStateHandler = Box<dyn FnMut(&RigState) + Send>;
pub type RigErrorHandler = Box<dyn FnMut(&str) + Send>;

/// Non-blocking radio CAT and PTT control backend (e.g. Hamlib `rigctld` or direct serial CAT).
pub trait RigControl: Send {
    /// Starts the rig control session and begins reporting state changes via `on_state`.
    fn start(&mut self, on_state: RigStateHandler, on_error: RigErrorHandler) -> bool;
    /// Stops the rig control session and ensures PTT is released.
    fn stop(&mut self);
    /// Asynchronously applies the desired VFO frequency, mode, and PTT state tagged with `sequence_number`.
    fn apply(&mut self, desired: &RigState, sequence_number: u32);
    /// Requests an immediate asynchronous poll of the radio's current frequency, mode, and PTT state.
    fn request_status(&mut self, sequence_number: u32);
}
