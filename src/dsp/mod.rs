//! Receive audio digital signal processing (DSP) and sample-rate conversion.
//!
//! Converts incoming soundcard capture streams (such as `48_000` Hz or `44_100` Hz) down to the
//! internal `12_000` Hz JS8 baseband rate via anti-aliased decimation (`Resampler`)
//! or polyphase fractional resampling (`FractionalRxResampler`).

pub mod flatten;
pub mod resampler;
