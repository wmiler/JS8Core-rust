//! Port of: `include/js8core/protocol/time_utils.hpp`

/// Compact UTC time-of-day encoding used by existing JS8 consumers.
/// Format: `HHMMSS` in base ten; neither separator nor timezone is stored.
pub const fn code_time(hour: u32, minute: u32, second: u32) -> u32 {
    (hour * 100 + minute) * 100 + second
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HourMinuteSecond {
    pub hour: u32,
    pub minute: u32,
    pub second: u32,
}

/// Decodes a compact `HHMMSS` integer back into hours, minutes, and seconds.
pub const fn decode_time(packed: u32) -> HourMinuteSecond {
    HourMinuteSecond {
        hour: packed / 10000,
        minute: (packed / 100) % 100,
        second: packed % 100,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn code_and_decode_roundtrip() {
        let packed = code_time(14, 35, 9);
        assert_eq!(packed, 143509);

        let unpacked = decode_time(packed);
        assert_eq!(
            unpacked,
            HourMinuteSecond {
                hour: 14,
                minute: 35,
                second: 9,
            }
        );
    }

    #[test]
    fn midnight_and_end_of_day() {
        assert_eq!(code_time(0, 0, 0), 0);
        assert_eq!(
            decode_time(0),
            HourMinuteSecond {
                hour: 0,
                minute: 0,
                second: 0,
            }
        );

        assert_eq!(code_time(23, 59, 59), 235959);
        assert_eq!(
            decode_time(235959),
            HourMinuteSecond {
                hour: 23,
                minute: 59,
                second: 59,
            }
        );
    }
}
