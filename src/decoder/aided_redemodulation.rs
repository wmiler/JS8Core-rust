//! Port of: `src/decoder/aided_redemodulation.hpp` + `src/decoder/aided_redemodulation.cpp`
//! Decision-directed symbol redemodulation refining soft LLRs after initial sync lock.

use std::f64::consts::TAU;

use num_complex::{Complex32, Complex64};

use crate::decode_control::DecodeControl;
use crate::decoder::symbol_tracking::{PilotTrackingEstimate, extract_tracked_symbols};
use crate::decoder::tables::{CHANNEL_SYMBOLS, CODE_LENGTH, DATA_SYMBOLS};
use crate::protocol::costas::CostasArray;

#[derive(Debug, Clone, PartialEq, Default)]
pub struct AidedSymbols {
    pub samples: Vec<Complex32>,
    pub timing_samples: f64,
    pub frequency_hz: f64,
    pub sync_power: f32,
}

#[derive(Debug, Clone, Copy, Default)]
struct Adjustment {
    time: f64,
    frequency: f64,
    time_drift: f64,
    frequency_drift: f64,
}

fn projection(symbol: &[Complex32], tone: u8) -> f64 {
    let step = Complex64::from_polar(1.0, -TAU * f64::from(tone) / (symbol.len() as f64));
    let mut phase = Complex64::new(1.0, 0.0);
    let mut sum = Complex64::new(0.0, 0.0);

    for &value in symbol {
        let c64 = Complex64::new(f64::from(value.re), f64::from(value.im));
        sum += c64 * phase;
        phase *= step;
    }

    sum.norm_sqr()
}

fn pilot_power(frame: &[Complex32], sps: usize, costas: &CostasArray) -> [f64; 3] {
    let mut power = [0.0f64; 3];
    for (block, row) in costas.iter().enumerate() {
        for (pilot, &tone) in row.iter().enumerate() {
            let offset = (block * 36 + pilot) * sps;
            power[block] += projection(&frame[offset..offset + sps], tone);
        }
    }
    power
}

/// Refine the actual ordinary extraction using the tentative data tones.
/// Validate on the known Costas symbols before returning fresh complex samples.
pub fn redemodulate_near_miss(
    channel: &[Complex32],
    start: i32,
    sps: usize,
    sample_rate: f64,
    tentative: &[i8; CODE_LENGTH],
    costas: &CostasArray,
    control: Option<&DecodeControl>,
) -> AidedSymbols {
    let allowed = || control.is_none_or(|c| c.allow_optional());
    if !allowed()
        || start < 0
        || !(12..=128).contains(&sps)
        || sample_rate <= 0.0
        || !sample_rate.is_finite()
        || sample_rate <= 0.0
        || (start as usize) + CHANNEL_SYMBOLS * sps > channel.len()
    {
        return AidedSymbols::default();
    }

    let start_u = start as usize;
    let sps_f = sps as f64;
    let chan_syms_f = CHANNEL_SYMBOLS as f64;

    let mut tones = [0i32; DATA_SYMBOLS];
    for (i, tone) in tones.iter_mut().enumerate() {
        *tone = 4 * i32::from(tentative[3 * i])
            + 2 * i32::from(tentative[3 * i + 1])
            + i32::from(tentative[3 * i + 2]);
    }

    // Center the eight tones before interpolating so high and low tones have
    // comparable interpolation error.
    let mut centered = Vec::with_capacity(channel.len());
    let step = Complex64::from_polar(1.0, -TAU * 3.5 / sps_f);
    let mut phase = Complex64::new(1.0, 0.0);
    for &sample in channel {
        let c64 = Complex64::new(f64::from(sample.re), f64::from(sample.im));
        let prod = phase * c64;
        centered.push(Complex32::new(prod.re as f32, prod.im as f32));
        phase *= step;
    }

    let tone_hz = sample_rate / sps_f;

    let score = |trial: &Adjustment| -> f64 {
        let mut power = 0.0f64;
        for (i, &tone) in tones.iter().enumerate() {
            let symbol = i + if i < 29 { 7 } else { 14 };
            let sym_f = symbol as f64;
            let relative = (sym_f - 39.0) / chan_syms_f;
            let first = (start_u as f64) + sym_f * sps_f + trial.time + relative * trial.time_drift;
            let index_f = first.floor();
            if index_f < 0.0 {
                return 0.0;
            }
            let index = index_f as usize;
            if index + sps >= centered.len() {
                return 0.0;
            }

            let fraction = (first - index_f) as f32;
            let frequency = trial.frequency + relative * trial.frequency_drift;
            let rotation = Complex64::from_polar(
                1.0,
                -TAU * (f64::from(tone) - 3.5 + frequency / tone_hz) / sps_f,
            );
            let mut oscillator = Complex64::new(1.0, 0.0);
            let mut sum = Complex64::new(0.0, 0.0);
            let mut energy = 0.0f64;

            for n in index..index + sps {
                let value = centered[n] + fraction * (centered[n + 1] - centered[n]);
                let v64 = Complex64::new(f64::from(value.re), f64::from(value.im));
                sum += oscillator * v64;
                oscillator *= rotation;
                energy += v64.norm_sqr();
            }

            if energy > 0.0 {
                power += sum.norm_sqr() / (sps_f * energy);
            }
        }
        power
    };

    let mut best = Adjustment::default();
    let mut best_score = score(&best);
    let baseline_score = best_score;

    for scale in [1.0, 0.5, 0.25, 0.125] {
        let steps = [
            scale * sps_f / 14.0,
            scale * tone_hz / 10.0,
            scale * sps_f / 9.0,
            scale * tone_hz / 3.0,
        ];

        for (axis, &step_size) in steps.iter().enumerate() {
            let center = best;
            for direction in [-1.0, 1.0] {
                if !allowed() {
                    return AidedSymbols::default();
                }
                let mut trial = center;
                match axis {
                    0 => trial.time += direction * step_size,
                    1 => trial.frequency += direction * step_size,
                    2 => trial.time_drift += direction * step_size,
                    _ => trial.frequency_drift += direction * step_size,
                }
                let fit = score(&trial);
                if fit > best_score {
                    best_score = fit;
                    best = trial;
                }
            }
        }
    }

    if best_score <= 1.01 * baseline_score || !allowed() {
        return AidedSymbols::default();
    }

    let mut correction = PilotTrackingEstimate {
        timing_valid: true,
        frequency_valid: true,
        timing_samples_per_symbol: best.time_drift / chan_syms_f,
        frequency_hz_per_symbol: best.frequency_drift / chan_syms_f,
        ..Default::default()
    };
    correction.timing_at_start_samples = best.time - 39.0 * correction.timing_samples_per_symbol;
    correction.frequency_at_start_hz = best.frequency - 39.5 * correction.frequency_hz_per_symbol;

    let refined = extract_tracked_symbols(
        channel,
        sample_rate,
        sps,
        start_u as f64,
        &correction,
        control,
    );
    if refined.is_empty() {
        return AidedSymbols::default();
    }

    let before = pilot_power(
        &channel[start_u..start_u + CHANNEL_SYMBOLS * sps],
        sps,
        costas,
    );
    let after = pilot_power(&refined, sps, costas);

    let mut original = 0.0f64;
    let mut improved = 0.0f64;
    for (&b_val, &a_val) in before.iter().zip(after.iter()) {
        if a_val <= 0.9 * b_val {
            return AidedSymbols::default();
        }
        original += b_val;
        improved += a_val;
    }

    if improved <= 1.005 * original || !allowed() {
        return AidedSymbols::default();
    }

    AidedSymbols {
        samples: refined,
        timing_samples: correction.timing_at_start_samples,
        frequency_hz: correction.frequency_at_start_hz,
        sync_power: improved as f32,
    }
}
