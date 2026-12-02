//! `js8core` — Independent JS8 modem library.
//! # js8core
//!
//! Pure-Rust implementation of the **JS8** weak-signal amateur radio digital mode protocol,
//! continuous-phase 8-FSK GFSK modulator, multi-pass `(174, 87)` LDPC + OSD-4 decoder, and
//! real-time transceiver engine.
//!
//! ## Submode Overview
//!
//! | Submode | ID | Cycle | Symbol Duration | Start Delay |
//! | :--- | :---: | :---: | :---: | :---: |
//! | **Normal** | `A` (`0`) | 15 s | 160 ms | 500 ms |
//! | **Fast** | `B` (`1`) | 10 s | 100 ms | 200 ms |
//! | **Turbo** | `C` (`2`) | 6 s | 50 ms | 100 ms |
//! | **Slow** | `E` (`3`) | 30 s | 320 ms | 500 ms |
//! | **Ultra** | `I` (`4`) | 4 s | 32 ms | 100 ms |
//!
//! ## Quick Start
//!
//! ```no_run
//! use js8core::engine::{
//!     EngineCallbacks, EngineConfig, EngineDependencies, make_engine,
//! };
//! use js8core::events::EventVariant;
//! use js8core::protocol::constants::JS8_RX_SAMPLE_RATE;
//! use js8core::protocol::submode::SubmodeId;
//! use js8core::types::SymbolTracking;
//!
//! let config = EngineConfig {
//!     sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
//!     submodes: (1 << (SubmodeId::A as i32)) | (1 << (SubmodeId::C as i32)),
//!     symbol_tracking: SymbolTracking::Both,
//!     ..Default::default()
//! };
//!
//! let callbacks = EngineCallbacks {
//!     on_event: Some(Box::new(|ev| {
//!         if let EventVariant::Decoded(dec) = ev {
//!             println!("{:06} UTC | {:+3} dB | {}", dec.utc, dec.snr, dec.data);
//!         }
//!     })),
//!     ..Default::default()
//! };
//!
//! let engine = make_engine(config, callbacks, EngineDependencies::default());
//! assert!(engine.start());
//! engine.stop();
//! ```

#![allow(
    clippy::collapsible_if,
    clippy::needless_range_loop,
    clippy::manual_div_ceil,
    clippy::manual_is_multiple_of,
    clippy::needless_return,
    clippy::question_mark,
    clippy::needless_option_as_deref,
    clippy::chunks_exact_to_as_chunks
)]

// #![warn(missing_docs)]

/// Library version pulled directly from `Cargo.toml` (replaces `js8core/version.hpp`).
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
/// Crate major version string.
pub const VERSION_MAJOR: &str = env!("CARGO_PKG_VERSION_MAJOR");
/// Crate minor version string.
pub const VERSION_MINOR: &str = env!("CARGO_PKG_VERSION_MINOR");
/// Crate patch version string.
pub const VERSION_PATCH: &str = env!("CARGO_PKG_VERSION_PATCH");

pub mod decode_control;
pub mod decoder_state;
/// Platform traits
pub mod traits;
pub mod types;

/// JS8 protocol constants, Costas sync arrays, submode definitions, and Varicode framing.
pub mod protocol;
/// Receive DSP decimation and fractional sample-rate conversion.
pub mod dsp;
/// Transmit continuous-phase 8-FSK GFSK modulator and sample-rate conversion.
pub mod tx;
/// Multi-pass weak-signal demodulator, symbol tracking, soft-demapper, and `(174, 87)` LDPC/OSD-4 decoder.
pub mod decoder;
/// JS8 Modem engine
pub mod engine;
pub mod events;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_is_populated() {
        assert!(!VERSION.is_empty());
    }
}
