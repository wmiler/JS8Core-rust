//! JS8 physical-layer and link-layer protocol definitions.
//!
//! Includes waveform timing constants ([`crate::protocol::constants`]), 7x7 Costas synchronization arrays
//! ([`crate::protocol::costas`]), submode timing descriptors ([`crate::protocol::submode`]), JS8 dictionary compression
//! ([`crate::protocol::jsc`]), and Varicode message fragmentation and frame packing ([`crate::protocol::varicode`]).

pub mod constants;
pub mod costas;
pub mod jsc;
pub mod submode;
pub mod time_utils;
pub mod varicode;
