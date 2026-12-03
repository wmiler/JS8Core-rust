//! Port of: `include/js8core/decoder_state.hpp`
//! Passband ring-buffer state (`DecodeState`) and per-submode window parameters (`DecodeParams`).

use crate::protocol::constants::{
    JS8_NS_MAX, JS8_NSPS, JS8_NT_MAX, JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE,
};
use crate::types::SymbolTracking;

pub const K_JS8_NSPS: usize = JS8_NSPS;
/// Number of frequency bins in real-time passband [`crate::events::Spectrum`] snapshots.
pub const K_JS8_NSMAX: usize = JS8_NS_MAX;
/// Maximum ring buffer duration in seconds (`60` seconds = two Slow cycles / four Normal cycles).
pub const K_JS8_NTMAX: usize = JS8_NT_MAX;
/// Baseband sample rate for [`DecodeState::samples`] (`12_000` Hz).
pub const K_JS8_RX_SAMPLE_RATE: usize = JS8_RX_SAMPLE_RATE as usize;
pub const K_JS8_NUM_SYMBOLS: usize = JS8_NUM_SYMBOLS;

/// Per-cycle search passband, submode window offsets, and multi-pass DSP configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodeParams {
    pub utc: i32,
    pub nfqso: i32,
    pub newdat: bool,
    /// Lower audio passband search bound in Hz (typically `200` Hz).
    pub nfa: i32,
    /// Upper audio passband search bound in Hz (typically `2500` Hz).
    pub nfb: i32,
    /// Emits [`crate::events::SyncState`] diagnostic events when `true`.
    pub sync_stats: bool,
    /// Current write cursor position within [`DecodeState::samples`].
    pub kin: i32,
    /// Ring buffer start sample offset for Normal (`SubmodeId::A`).
    pub kpos_a: i32,
    /// Ring buffer start sample offset for Fast (`SubmodeId::B`).
    pub kpos_b: i32,
    /// Ring buffer start sample offset for Turbo (`SubmodeId::C`).
    pub kpos_c: i32,
    /// Ring buffer start sample offset for Slow (`SubmodeId::E`).
    pub kpos_e: i32,
    /// Ring buffer start sample offset for Ultra (`SubmodeId::I`).
    pub kpos_i: i32,
    /// Ring buffer window length in samples for Normal (`SubmodeId::A`).
    pub ksz_a: i32,
    /// Ring buffer window length in samples for Fast (`SubmodeId::B`).
    pub ksz_b: i32,
    /// Ring buffer window length in samples for Turbo (`SubmodeId::C`).
    pub ksz_c: i32,
    /// Ring buffer window length in samples for Slow (`SubmodeId::E`).
    pub ksz_e: i32,
    /// Ring buffer window length in samples for Ultra (`SubmodeId::I`).
    pub ksz_i: i32,
    /// Bitmask of JS8 submodes scheduled for this decode pass (`1 << (SubmodeId::A as i32)`, etc.).
    pub nsubmodes: i32,
    /// Fine time/frequency symbol tracking mode applied after initial sync acquisition.
    pub symbol_tracking: SymbolTracking,
    /// Enables tracked successive interference cancellation (SIC) across overlapping signals.
    pub tracked_sic: bool,
    /// Enables extended Costas synchronization search on weak or drifting signals.
    pub deep_sync: bool,
    /// Enables coherent multi-symbol likelihood accumulation in the soft demapper.
    pub coherent_likelihood: bool,
    /// Enables adaptive interference cancellation scaling across decode passes.
    pub adaptive_sic: bool,
    /// Enables ordered-statistics decoding (`OSD-4`) rescue when belief propagation fails to converge.
    pub ldpc_rescue: bool,
    /// Enables decision-directed symbol redemodulation after initial sync lock.
    pub aided_redemodulation: bool,
    /// Enables adaptive passband noise whitening prior to soft-symbol extraction.
    pub adaptive_whitening: bool,
    /// Enables quadratic phase-drift tracking across long submode frames.
    pub quadratic_phase: bool,
}

impl Default for DecodeParams {
    fn default() -> Self {
        Self {
            utc: 0,
            nfqso: 0,
            newdat: false,
            nfa: 0,
            nfb: 0,
            sync_stats: false,
            kin: 0,
            kpos_a: 0,
            kpos_b: 0,
            kpos_c: 0,
            kpos_e: 0,
            kpos_i: 0,
            ksz_a: 0,
            ksz_b: 0,
            ksz_c: 0,
            ksz_e: 0,
            ksz_i: 0,
            nsubmodes: 0,
            symbol_tracking: SymbolTracking::Both,
            tracked_sic: true,
            deep_sync: true,
            coherent_likelihood: true,
            adaptive_sic: true,
            ldpc_rescue: true,
            aided_redemodulation: true,
            adaptive_whitening: true,
            quadratic_phase: true,
        }
    }
}

/// Snapshot of the `60 s` (`720_000`-sample) `12_000` Hz RX ring buffer passed to the decoder.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DecodeState {
    /// Circular `12_000` Hz mono `i16` PCM buffer spanning [`K_JS8_NTMAX`] seconds.
    pub samples: Vec<i16>,
    /// Submode window coordinates, passband bounds, and DSP feature flags.
    pub params: DecodeParams,
    /// Station clock drift offset in milliseconds active when `samples` were captured.
    pub drift_ms_at_capture: i64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpectrumState {
    pub savg: Box<[f32; K_JS8_NSMAX]>,
    pub slin: Box<[f32; K_JS8_NSMAX]>,
}

impl Default for SpectrumState {
    fn default() -> Self {
        Self {
            savg: Box::new([0.0; K_JS8_NSMAX]),
            slin: Box::new([0.0; K_JS8_NSMAX]),
        }
    }
}
