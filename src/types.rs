//! Port of: `include/js8core/types.hpp`

use std::time::{Duration, Instant, SystemTime};

pub type SteadyTimePoint = Instant;
pub type SteadyDuration = Duration;
pub type WallTimePoint = SystemTime;

pub type FrequencyHz = u64;
pub type FrequencyDeltaHz = i64;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SampleType {
    #[default]
    Int16,
    Float32,
}

/// Pilot-anchored receive fallback (`Both` is the configuration default).
/// `Disabled` preserves the legacy path; tracking follows its complete SIC sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SymbolTracking {
    Disabled,
    Frequency,
    Timing,
    #[default]
    Both,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AudioFormat {
    pub sample_rate: i32,
    pub channels: i32,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RigState {
    pub online: bool,
    pub rx_frequency: FrequencyHz,
    pub tx_frequency: FrequencyHz,
    pub mode: Mode,
    pub split: Split,
    pub ptt: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum LogLevel {
    Trace,
    Debug,
    #[default]
    Info,
    Warn,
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
