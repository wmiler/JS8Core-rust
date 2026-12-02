//! Port of: `include/js8core/decoder_state.hpp`

use crate::protocol::constants::{
    JS8_NS_MAX, JS8_NSPS, JS8_NT_MAX, JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE,
};
use crate::types::SymbolTracking;

pub const K_JS8_NSPS: usize = JS8_NSPS;
pub const K_JS8_NSMAX: usize = JS8_NS_MAX;
pub const K_JS8_NTMAX: usize = JS8_NT_MAX;
pub const K_JS8_RX_SAMPLE_RATE: usize = JS8_RX_SAMPLE_RATE as usize;
pub const K_JS8_NUM_SYMBOLS: usize = JS8_NUM_SYMBOLS;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodeParams {
    pub utc: i32,
    pub nfqso: i32,
    pub newdat: bool,
    pub nfa: i32,
    pub nfb: i32,
    pub sync_stats: bool,
    pub kin: i32,
    pub kpos_a: i32,
    pub kpos_b: i32,
    pub kpos_c: i32,
    pub kpos_e: i32,
    pub kpos_i: i32,
    pub ksz_a: i32,
    pub ksz_b: i32,
    pub ksz_c: i32,
    pub ksz_e: i32,
    pub ksz_i: i32,
    pub nsubmodes: i32,
    pub symbol_tracking: SymbolTracking,
    pub tracked_sic: bool,
    pub deep_sync: bool,
    pub coherent_likelihood: bool,
    pub adaptive_sic: bool,
    pub ldpc_rescue: bool,
    pub aided_redemodulation: bool,
    pub adaptive_whitening: bool,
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

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DecodeState {
    pub samples: Vec<i16>,
    pub params: DecodeParams,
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
