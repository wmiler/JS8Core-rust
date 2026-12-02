//! Port of: `namespace js8core::events` in `include/js8core/engine.hpp`

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DecodeStarted {
    pub submodes: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SyncStart {
    pub position: i32,
    pub size: i32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SyncReading {
    Candidate(i32),
    Decoded(f32),
}

impl Default for SyncReading {
    fn default() -> Self {
        Self::Candidate(0)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SyncState {
    pub mode: i32,
    pub frequency: f32,
    pub dt: f32,
    pub sync: SyncReading,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Decoded {
    pub utc: i32,
    pub snr: i32,
    pub xdt: f32,
    pub frequency: f32,
    pub data: String,
    pub frame_type: i32,
    pub quality: f32,
    pub mode: i32,
    /// Candidate cycle-clock correction calculated from the received frame.
    pub drift_ms: i32,
    /// Ring alignment (ms) at capture time. The signal is on time with
    /// `capture_drift_ms - 1000 * xdt`.
    pub capture_drift_ms: i64,
    /// True only for a CRC-validated frame recovered by the optional pilot path.
    pub tracking_used: bool,
    /// This new CRC result was obtained on the optional tracked-cancellation residual.
    pub after_tracked_sic: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DecodeFinished {
    pub decoded: usize,
    /// Committed tracked cancellations across the active submodes (at most two each).
    pub tracked_cancellations: usize,
    pub optional_work_skipped: bool,
    pub canceled: bool,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Spectrum {
    pub bins: Vec<f32>,
    pub bin_hz: f32,
    pub power_db: f32,
    pub peak_db: f32,
}

/// Variant order matches `js8core::events::Variant` in `engine.hpp`.
#[derive(Debug, Clone, PartialEq)]
pub enum EventVariant {
    DecodeStarted(DecodeStarted),
    SyncStart(SyncStart),
    SyncState(SyncState),
    Decoded(Decoded),
    DecodeFinished(DecodeFinished),
    Spectrum(Spectrum),
}
