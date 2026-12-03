//! Transmit waveform synthesis and audio sample-rate conversion.
//!
//! Provides the continuous-phase 8-FSK Gaussian-filtered (`BT = 2.0`) baseband modulator
//! (`Modulator`) and the polyphase/linear TX output resampler
//! (`Resampler`).

pub mod modulator;
