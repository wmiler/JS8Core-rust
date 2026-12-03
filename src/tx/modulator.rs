//! Port of: `include/js8core/tx/modulator.hpp` + `src/tx/modulator.cpp`
//! Continuous-phase 8-FSK GFSK modulator (`BT = 2.0`) with UTC cycle alignment and VOX lead-in tone support.

use std::f64::consts::TAU;
use std::sync::atomic::{AtomicI64, AtomicU8, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};

const MAX_VOX_LEAD_MS: i32 = 5000;
const RAMP_DENOMINATOR: i64 = 200; // five-millisecond ramp at 12 kHz
const TONE_TAIL_SYMBOLS: f64 = 0.017;
const TAIL_GAIN_STEP: f64 = 0.98;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    Synchronizing = 0,
    Active = 1,
    Idle = 2,
}

impl State {
    const fn from_u8(val: u8) -> Self {
        match val {
            0 => Self::Synchronizing,
            1 => Self::Active,
            _ => Self::Idle,
        }
    }
}

/// Waveform timing, carrier offset, and cycle-alignment parameters passed to [`Modulator::start`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModulatorConfig {
    /// Number of 12 kHz baseband samples per JS8 symbol (for example, `1920` for Normal or `600` for Turbo).
    pub symbol_samples: i32,
    /// Guard interval after the UTC cycle boundary before tone modulation begins, in milliseconds.
    pub start_delay_ms: i32,
    /// Total UTC transmission period for the target submode, in milliseconds.
    pub period_ms: i32,
    /// Audio carrier offset frequency within the transceiver passband, in Hz.
    pub audio_frequency_hz: f64,
    /// Additional user-configured transmit start delay in seconds.
    pub tx_delay_s: f64,
    /// When `true`, emits a continuous unmodulated carrier at `audio_frequency_hz` for antenna/ATU tuning.
    pub tuning: bool,
    /// Duration of the pre-frame VOX wake-up tone in milliseconds (`0` disables VOX lead-in).
    pub vox_lead_ms: i32,
    /// Optional Unix epoch timestamp in milliseconds of the audio buffer start (`None` starts immediately).
    pub playback_epoch_ms: Option<i64>,
}

/// Returns the delay before the next complete JS8 slot. A request that arrives
/// partway through a slot always waits for the following boundary; shortening
/// the lead-in would transmit a partial frame.
const fn slot_wait_ms(
    period_offset_ms: i64,
    tx_delay_ms: i64,
    start_delay_ms: i64,
    period_ms: i64,
) -> i64 {
    if period_offset_ms + tx_delay_ms >= period_ms {
        return period_ms - period_offset_ms + start_delay_ms;
    }
    if period_offset_ms < start_delay_ms {
        return start_delay_ms - period_offset_ms;
    }
    period_ms - period_offset_ms + start_delay_ms
}

fn current_unix_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}

const fn slot_phase_ms(unix_ms: i64, period_ms: i64) -> i64 {
    unix_ms.rem_euclid(period_ms)
}

/// Stateful continuous-phase 8-FSK GFSK baseband waveform synthesizer operating at `12_000` Hz.
pub struct Modulator {
    tones: [i32; JS8_NUM_SYMBOLS],
    state: AtomicU8,
    tuning: bool,
    symbol_samples: i32,
    base_rate: i32,
    tone_spacing: f64,
    audio_frequency: f64,
    audio_frequency0: f64,
    phi: f64,
    dphi: f64,
    amp: f64,
    vox_lead_frames: i64,
    vox_sample: i64,
    silent_frames: AtomicI64,
    clock_offset_ms: AtomicI64,
    ic: u64,
    isym0: u64,
}

impl Default for Modulator {
    fn default() -> Self {
        Self::new()
    }
}

impl Modulator {
    /// Creates an idle [`Modulator`] ready to synthesize JS8 frames or tune carriers.
    pub const fn new() -> Self {
        Self {
            tones: [0; JS8_NUM_SYMBOLS],
            state: AtomicU8::new(State::Idle as u8),
            tuning: false,
            symbol_samples: 0,
            base_rate: JS8_RX_SAMPLE_RATE as i32,
            tone_spacing: 0.0,
            audio_frequency: 0.0,
            audio_frequency0: 0.0,
            phi: 0.0,
            dphi: 0.0,
            amp: 1.0,
            vox_lead_frames: 0,
            vox_sample: 0,
            silent_frames: AtomicI64::new(0),
            clock_offset_ms: AtomicI64::new(0),
            ic: 0,
            isym0: u64::MAX,
        }
    }

    /// Updates the station clock offset in milliseconds used when aligning to UTC cycle boundaries.
    pub fn set_clock_offset_ms(&self, correction_ms: i64) {
        self.clock_offset_ms.store(correction_ms, Ordering::Relaxed);
    }

    pub fn state(&self) -> State {
        State::from_u8(self.state.load(Ordering::SeqCst))
    }

    /// Returns `true` when the modulator has finished its frame (or has not been started).
    pub fn is_idle(&self) -> bool {
        self.state() == State::Idle
    }

    /// Returns `true` when the modulator has passed its cycle start delay and is actively generating RF audio.
    pub fn is_active(&self) -> bool {
        self.state() == State::Active
    }

    /// Loads a 79-symbol tone array and begins synthesizing samples according to `config`.
    pub fn start(&mut self, tones: &[i32; JS8_NUM_SYMBOLS], cfg: ModulatorConfig) {
        if cfg.symbol_samples <= 0 || cfg.period_ms <= 0 {
            self.stop();
            return;
        }

        self.tones = *tones;
        self.tuning = cfg.tuning;
        self.symbol_samples = cfg.symbol_samples;
        self.base_rate = JS8_RX_SAMPLE_RATE as i32;
        self.tone_spacing = f64::from(self.base_rate) / f64::from(self.symbol_samples);
        self.audio_frequency = cfg.audio_frequency_hz;
        self.audio_frequency0 = 0.0;
        self.phi = 0.0;
        self.dphi = 0.0;
        self.amp = 1.0;
        self.ic = 0;
        self.isym0 = u64::MAX;
        self.vox_sample = 0;
        self.silent_frames.store(0, Ordering::SeqCst);

        let lead_ms = if self.tuning {
            0
        } else {
            cfg.vox_lead_ms.clamp(0, MAX_VOX_LEAD_MS)
        };
        self.vox_lead_frames = i64::from(lead_ms) * i64::from(self.base_rate) / 1000;

        if !self.tuning {
            let reference_ms = cfg.playback_epoch_ms.unwrap_or_else(current_unix_ms);
            let corrected_ms = reference_ms + self.clock_offset_ms.load(Ordering::Relaxed);
            let period_ms = i64::from(cfg.period_ms);
            let offset = slot_phase_ms(corrected_ms, period_ms);
            let delay = ((cfg.tx_delay_s * 1000.0) as i64).max(0);

            let mut wait = slot_wait_ms(offset, delay, i64::from(cfg.start_delay_ms), period_ms);
            if lead_ms > 0 && wait < i64::from(lead_ms) {
                wait += period_ms;
            }

            self.silent_frames
                .store(wait * i64::from(self.base_rate) / 1000, Ordering::SeqCst);
        }

        let next_state = if self.silent_frames.load(Ordering::SeqCst) > 0 {
            State::Synchronizing
        } else {
            State::Active
        };
        self.state.store(next_state as u8, Ordering::SeqCst);
    }

    /// Immediately halts modulation and resets the modulator to the idle state.
    pub fn stop(&mut self) {
        self.state.store(State::Idle as u8, Ordering::SeqCst);
        self.silent_frames.store(0, Ordering::SeqCst);
        self.ic = 0;
        self.phi = 0.0;
    }

    /// Advances the phase accumulator by one `12_000` Hz sample and returns the normalized `f32` amplitude.
    pub fn next_sample(&mut self) -> f32 {
        let state = self.state();
        if state == State::Idle {
            return 0.0;
        }

        if state == State::Synchronizing {
            let remaining = self.silent_frames.load(Ordering::SeqCst);
            if remaining > 0 {
                if self.silent_frames.fetch_sub(1, Ordering::SeqCst) == 1 {
                    self.state.store(State::Active as u8, Ordering::SeqCst);
                }

                if self.vox_lead_frames > 0 && remaining <= self.vox_lead_frames {
                    let ramp = (i64::from(self.base_rate) / RAMP_DENOMINATOR).max(1);
                    let gain = 1.0_f64
                        .min((self.vox_sample + 1) as f64 / ramp as f64)
                        .min(remaining as f64 / ramp as f64);
                    let sample = (gain
                        * (TAU * self.audio_frequency * (self.vox_sample as f64)
                            / f64::from(self.base_rate))
                        .sin()) as f32;
                    self.vox_sample += 1;
                    return sample;
                }
                return 0.0;
            }
            self.state.store(State::Active as u8, Ordering::SeqCst);
        }

        let tail_start = if self.tuning {
            i64::MAX
        } else {
            (((JS8_NUM_SYMBOLS as f64) - TONE_TAIL_SYMBOLS) * f64::from(self.symbol_samples)) as i64
        };
        let frame_end = if self.tuning {
            i64::MAX
        } else {
            (JS8_NUM_SYMBOLS as i64) * i64::from(self.symbol_samples)
        };

        if (self.ic as i64) >= frame_end {
            self.state.store(State::Idle as u8, Ordering::SeqCst);
            self.phi = 0.0;
            return 0.0;
        }

        let symbol = if self.tuning {
            0
        } else {
            (self.ic / (self.symbol_samples as u64)) as usize
        };

        if (symbol as u64) != self.isym0 || self.audio_frequency != self.audio_frequency0 {
            let frequency =
                self.audio_frequency + f64::from(self.tones[symbol]) * self.tone_spacing;
            self.dphi = TAU * frequency / f64::from(self.base_rate);
            self.isym0 = symbol as u64;
            self.audio_frequency0 = self.audio_frequency;
        }

        self.phi += self.dphi;
        if self.phi > TAU {
            self.phi -= TAU;
        }

        if (self.ic as i64) > tail_start {
            self.amp *= TAIL_GAIN_STEP;
        }

        let sample = (self.amp * self.phi.sin()) as f32;
        self.ic += 1;

        if self.amp <= 0.0 {
            self.state.store(State::Idle as u8, Ordering::SeqCst);
            self.phi = 0.0;
        }

        sample
    }

    /// Returns milliseconds remaining until active tone modulation begins, or `0` once active.
    pub fn milliseconds_until_active(&self) -> i32 {
        match self.state() {
            State::Idle => -1,
            State::Active => 0,
            State::Synchronizing => {
                let frames = self.silent_frames.load(Ordering::SeqCst);
                if frames <= 0 {
                    return 0;
                }
                let rate = i64::from(JS8_RX_SAMPLE_RATE);
                ((frames * 1000 + rate - 1) / rate) as i32
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tuning_mode_activates_immediately_and_generates_tone() {
        let mut mod_tx = Modulator::new();
        let tones = [0; JS8_NUM_SYMBOLS];

        mod_tx.start(
            &tones,
            ModulatorConfig {
                symbol_samples: 1920,
                start_delay_ms: 500,
                period_ms: 15_000,
                audio_frequency_hz: 1500.0,
                tx_delay_s: 0.0,
                tuning: true,
                vox_lead_ms: 0,
                playback_epoch_ms: None,
            },
        );

        assert!(mod_tx.is_active());
        assert_eq!(mod_tx.milliseconds_until_active(), 0);

        let s0 = mod_tx.next_sample();
        let s1 = mod_tx.next_sample();
        assert!(s0.abs() <= 1.0);
        assert_ne!(s0, s1);

        mod_tx.stop();
        assert!(mod_tx.is_idle());
    }

    #[test]
    fn normal_frame_completes_after_79_symbols() {
        let mut mod_tx = Modulator::new();
        let tones = [0; JS8_NUM_SYMBOLS];

        // Epoch at exact slot start (0 ms) with 0 ms start delay -> immediate Active
        mod_tx.start(
            &tones,
            ModulatorConfig {
                symbol_samples: 384, // JS8I for fast test
                start_delay_ms: 1,
                period_ms: 4_000,
                audio_frequency_hz: 1000.0,
                tx_delay_s: 0.0,
                tuning: false,
                vox_lead_ms: 0,
                playback_epoch_ms: Some(0),
            },
        );

        assert_eq!(mod_tx.state(), State::Synchronizing);
        // Drain the 12 synchronization frames (1 ms at 12 kHz)
        for _ in 0..12 {
            assert_eq!(mod_tx.next_sample(), 0.0);
        }
        assert!(mod_tx.is_active());

        let total_samples = JS8_NUM_SYMBOLS * 384;
        for _ in 0..total_samples {
            let _ = mod_tx.next_sample();
        }
        // Next sample transitions to Idle
        assert_eq!(mod_tx.next_sample(), 0.0);
        assert!(mod_tx.is_idle());
    }
}
