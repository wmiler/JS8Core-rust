//! Multi-pass JS8 weak-signal demodulator, synchronization, soft-demapper, and `(174, 87)` LDPC/OSD-4 FEC decoder.

pub mod adaptive_sic;
pub mod aided_redemodulation;
pub mod coherent_costas;
pub mod decode_quality;
pub mod frame_history;
pub mod ldpc;
pub mod legacy_decoder;
#[cfg(feature = "soft-demapper")]
pub mod soft_likelihoods;
pub mod symbol_tracking;
pub mod tables;
pub mod tracked_reference;
