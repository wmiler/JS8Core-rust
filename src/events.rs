//! Port of: `namespace js8core::events` in `include/js8core/engine.hpp`
//! Outbound telemetry and decode events emitted by [`crate::engine::Js8Engine`] via
//! [`crate::engine::EngineCallbacks::on_event`].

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

/// Optional Costas synchronization diagnostic telemetry emitted when [`crate::engine::Js8Engine::set_sync_stats`] is enabled.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SyncState {
    /// JS8 submode identifier associated with this sync candidate.
    pub mode: i32,
    /// Candidate audio frequency offset in Hz.
    pub frequency: f32,
    /// Candidate time offset relative to the nominal cycle boundary, in seconds.
    pub dt: f32,
    /// Normalized Costas synchronization correlation metric.
    pub sync: SyncReading,
}

/// A decoded JS8 frame produced by the multi-pass weak-signal decoder.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Decoded {
    /// UTC timestamp encoded as `HHMMSS` (for example, `142530` for `14:25:30 UTC`).
    pub utc: i32,
    /// Estimated signal-to-noise ratio in dB (referenced to a 2500 Hz noise bandwidth).
    pub snr: i32,
    /// Time offset relative to the nominal UTC submode cycle boundary, in seconds.
    pub xdt: f32,
    /// Audio passband carrier frequency offset in Hz.
    pub frequency: f32,
    /// Unpacked 12-character JS8 frame payload (or `<...>` for raw data frames).
    pub data: String,
    /// Frame type bitmask (`1` = first frame, `2` = last frame, `4` = raw data frame).
    pub frame_type: i32,
    /// Decoder quality metric in `[0.0, 1.0]` reflecting sync and soft-decision confidence.
    pub quality: f32,
    /// JS8 submode identifier (`0` = Normal, `1` = Fast, `2` = Turbo, `4` = Slow, `8` = Ultra).
    pub mode: i32,
    /// Recommended station clock drift adjustment in milliseconds inferred from `xdt`.
    pub drift_ms: i32,
    /// Active engine clock drift offset in milliseconds at the moment the audio window was captured.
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

/// Real-time audio passband power spectrum snapshot emitted roughly every 100 ms during capture.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Spectrum {
    /// Linear power spectral density bins spanning DC to Nyquist (`sample_rate / 2`).
    pub bins: Vec<f32>,
    /// Frequency spacing between adjacent elements in [`Spectrum::bins`], in Hz.
    pub bin_hz: f32,
    /// Mean input signal power over the FFT window, in dBFS.
    pub power_db: f32,
    /// Peak sample magnitude over the FFT window, in dBFS.
    pub peak_db: f32,
}

/// Top-level event envelope delivered to [`crate::engine::EngineCallbacks::on_event`].
#[derive(Debug, Clone, PartialEq)]
pub enum EventVariant {
    DecodeStarted(DecodeStarted),
    SyncStart(SyncStart),
    /// A Costas sync diagnostic measurement (when sync stats are enabled).
    SyncState(SyncState),
    /// A successfully decoded JS8 frame.
    Decoded(Decoded),
    DecodeFinished(DecodeFinished),
    /// A periodic waterfall / passband power spectrum snapshot.
    Spectrum(Spectrum),
}
