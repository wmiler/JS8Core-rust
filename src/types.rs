//! Port of: `include/js8core/types.hpp`
//! Shared audio, radio CAT/PTT, diagnostic logging, clock, and demodulator configuration types.

use std::time::{Duration, Instant, SystemTime};

/// Monotonic steady-clock timestamp alias used for audio buffer capture and playback scheduling.
pub type SteadyTimePoint = Instant;
pub type SteadyDuration = Duration;
pub type WallTimePoint = SystemTime;

pub type FrequencyHz = u64;
pub type FrequencyDeltaHz = i64;

/// PCM sample encoding format used across [`crate::traits::AudioInput`] and [`crate::traits::AudioOutput`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SampleType {
    /// Signed 16-bit host-endian linear PCM (`i16`).
    #[default]
    Int16,
    /// 32-bit IEEE 754 floating-point PCM normalized to `[-1.0, 1.0]` (`f32`).
    Float32,
}

/// Pilot-anchored receive fallback (`Both` is the configuration default).
/// `Disabled` preserves the legacy path; tracking follows its complete SIC sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SymbolTracking {
    /// Disable post-sync symbol timing and frequency drift tracking.
    Disabled,
    /// Track carrier frequency drift across the 79-symbol frame only.
    Frequency,
    /// Track symbol timing drift across the 79-symbol frame only.
    Timing,
    #[default]
    /// Track both symbol timing drift and carrier frequency drift simultaneously.
    Both,
}

/// Audio stream sample rate, channel layout, and sample encoding descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AudioFormat {
    /// Audio sample rate in Hz (for example, `12_000` for RX or `48_000` for TX).
    pub sample_rate: i32,
    /// Number of interleaved audio channels (`1` = mono, `2` = stereo).
    pub channels: i32,
    /// PCM sample representation format.
    pub sample_type: SampleType,
}

#[allow(non_camel_case_types)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Mode {
    #[default]
    Unk,
    CW,
    CW_R,
    USB,
    LSB,
    FSK,
    FSK_R,
    DIG_U,
    DIG_L,
    AM,
    FM,
    DIG_FM,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Split {
    #[default]
    Unknown,
    Off,
    On,
}

/// Transceiver CAT frequency, operating mode, split VFO, and PTT state snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RigState {
    /// `true` when the radio CAT link is connected and responding to queries.
    pub online: bool,
    /// Receive VFO dial frequency in Hz (for example, `14_078_000` for 20 m JS8).
    pub rx_frequency: FrequencyHz,
    /// Transmit VFO dial frequency in Hz (equals `rx_frequency` when split is disabled).
    pub tx_frequency: FrequencyHz,
    /// Active transceiver operating mode string or identifier (such as USB / PKTUSB).
    pub mode: Mode,
    /// `true` when split VFO transmit operation is active on the radio.
    pub split: Split,
    /// `true` when the transceiver transmitter is keyed (PTT asserted).
    pub ptt: bool,
}

/// Severity level for diagnostic messages emitted to [`crate::traits::Logger`] and [`crate::engine::EngineCallbacks::on_log`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum LogLevel {
    /// Fine-grained internal DSP and state-machine trace output.
    Trace,
    /// Developer debugging diagnostics.
    Debug,
    /// Normal operational status events (default) (cycle alignment, decode triggers, audio format).
    #[default]
    Info,
    /// Recoverable anomalies (clock drift warnings, buffer drops, rig timeouts).
    Warn,
    /// Non-fatal runtime, audio device, or CAT communication errors.
    Error,
}

impl From<LogLevel> for log::Level {
    fn from(level: LogLevel) -> Self {
        match level {
            LogLevel::Trace => log::Level::Trace,
            LogLevel::Debug => log::Level::Debug,
            LogLevel::Info => log::Level::Info,
            LogLevel::Warn => log::Level::Warn,
            LogLevel::Error => log::Level::Error,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_cpp_definitions() {
        let fmt = AudioFormat::default();
        assert_eq!(fmt.sample_rate, 0);
        assert_eq!(fmt.channels, 0);
        assert_eq!(fmt.sample_type, SampleType::Int16);

        let rig = RigState::default();
        assert!(!rig.online);
        assert_eq!(rig.rx_frequency, 0);
        assert_eq!(rig.tx_frequency, 0);
        assert_eq!(rig.mode, Mode::Unk);
        assert_eq!(rig.split, Split::Unknown);
        assert!(!rig.ptt);

        assert_eq!(SymbolTracking::default(), SymbolTracking::Both);
    }
}
