//! Port of: `include/js8core/protocol/constants.hpp` + `src/protocol/constants.cpp`
//! Core JS8 waveform, symbol, and forward-error-correction constants.

// Sample rate and symbol constants (mirrors legacy commons.h defines).
pub const JS8_NSPS: usize = 6192;
pub const JS8_NS_MAX: usize = 6827;
pub const JS8_NT_MAX: usize = 60;
/// Internal baseband RX/TX processing sample rate in Hz (`12_000` Hz).
pub const JS8_RX_SAMPLE_RATE: u32 = 12000;
/// Total number of 8-FSK symbols per JS8 transmission frame (`79` symbols: 3x7 Costas + 58 data).
pub const JS8_NUM_SYMBOLS: usize = 79;

// Submode-specific parameters.
pub const JS8A_SYMBOL_SAMPLES: usize = 1920;
pub const JS8A_TX_SECONDS: u32 = 15;
pub const JS8A_START_DELAY_MS: u64 = 500;

pub const JS8B_SYMBOL_SAMPLES: usize = 1200;
pub const JS8B_TX_SECONDS: u32 = 10;
pub const JS8B_START_DELAY_MS: u64 = 200;

pub const JS8C_SYMBOL_SAMPLES: usize = 600;
pub const JS8C_TX_SECONDS: u32 = 6;
pub const JS8C_START_DELAY_MS: u64 = 100;

pub const JS8E_SYMBOL_SAMPLES: usize = 3840;
pub const JS8E_TX_SECONDS: u32 = 30;
pub const JS8E_START_DELAY_MS: u64 = 500;

pub const JS8I_SYMBOL_SAMPLES: usize = 384;
pub const JS8I_TX_SECONDS: u32 = 4;
pub const JS8I_START_DELAY_MS: u64 = 100;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn submode_baud_rates_align_with_rx_sample_rate() {
        // JS8A is 6.25 Bd (12000 / 1920 = 25 / 4)
        assert_eq!((JS8_RX_SAMPLE_RATE * 4) % JS8A_SYMBOL_SAMPLES as u32, 0);
        // JS8B is 10 Bd (12000 / 1200)
        assert_eq!(JS8_RX_SAMPLE_RATE % JS8B_SYMBOL_SAMPLES as u32, 0);
        // JS8C is 20 Bd (12000 / 600)
        assert_eq!(JS8_RX_SAMPLE_RATE % JS8C_SYMBOL_SAMPLES as u32, 0);
        // JS8I is 31.25 Bd (12000 / 384 = 125 / 4)
        assert_eq!((JS8_RX_SAMPLE_RATE * 4) % JS8I_SYMBOL_SAMPLES as u32, 0);
        // JS8E is 3.125 Bd (double JS8A symbol duration)
        assert_eq!(JS8E_SYMBOL_SAMPLES, JS8A_SYMBOL_SAMPLES * 2);
    }
}
