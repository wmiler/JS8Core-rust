//! Port of: `src/decoder/adaptive_sic.hpp` + `src/decoder/adaptive_sic.cpp`

use std::f64::consts::TAU;

use num_complex::{Complex32, Complex64};

use crate::decode_control::DecodeControl;
use crate::decoder::tracked_reference::{
    TrackedTrajectory, cancel_tracked_reference, make_tracked_reference,
};
use crate::decoder_state::{K_JS8_NTMAX, K_JS8_NUM_SYMBOLS, K_JS8_RX_SAMPLE_RATE};

const SYMBOLS: usize = K_JS8_NUM_SYMBOLS;

#[derive(Debug, Clone, PartialEq, Default)]
pub struct AdaptiveCancellation {
    pub trajectory: TrackedTrajectory,
    pub reference: Vec<Complex32>,
    pub residual: Vec<f32>,
}

#[inline]
fn allowed(control: Option<&DecodeControl>) -> bool {
    control.is_none_or(|c| c.allow_optional())
}

#[inline]
fn frame_start(trajectory: &TrackedTrajectory) -> f64 {
    trajectory.epoch_sample + trajectory.timing_offset_samples
}

#[inline]
fn symbol_period(trajectory: &TrackedTrajectory) -> f64 {
    f64::from(trajectory.symbol_samples) + trajectory.timing_samples_per_symbol
}

#[inline]
fn complete_frame(trajectory: &TrackedTrajectory, samples: usize) -> bool {
    let first = frame_start(trajectory);
    let period = symbol_period(trajectory);
    first >= 0.0 && period >= 32.0 && first + (SYMBOLS as f64) * period <= (samples as f64)
}

fn geometry_score(
    audio: &[f32],
    tones: &[i32; SYMBOLS],
    trajectory: &TrackedTrajectory,
    fold: usize,
) -> f64 {
    if !complete_frame(trajectory, audio.len()) {
        return 0.0;
    }

    let first = frame_start(trajectory);
    let period = symbol_period(trajectory);
    let sym_samples = f64::from(trajectory.symbol_samples);
    let carrier = trajectory.frequency_hz / trajectory.sample_rate_hz;
    let drift = trajectory.frequency_hz_per_symbol / (trajectory.sample_rate_hz * sym_samples);

    let mut score = 0.0f64;
    let mut block = 0usize;
    while block < SYMBOLS {
        let mut cc = 0.0f64;
        let mut ss = 0.0f64;
        let mut cs = 0.0f64;
        let mut xc = 0.0f64;
        let mut xs = 0.0f64;

        let end = (block + 5).min(SYMBOLS);
        for symbol in block..end {
            let sym_f = symbol as f64;
            let mut tap = fold;
            while tap < 32 {
                let fraction = ((tap as f64) + 0.5) / 32.0;
                let sample_f = trajectory.epoch_sample + (sym_f + fraction) * sym_samples;
                let sample = sample_f as isize;
                if sample < 0 || (sample as usize) >= audio.len() {
                    tap += 2;
                    continue;
                }
                let sample_u = sample as usize;
                let position = ((sample_u as f64) - first) / period;
                if position < 0.0 || position >= (SYMBOLS as f64) {
                    tap += 2;
                    continue;
                }
                let index = position as usize;
                let elapsed = (sample_u as f64) - trajectory.epoch_sample;
                let phase = TAU
                    * (carrier * elapsed
                        + 0.5 * drift * elapsed * elapsed
                        + f64::from(tones[index]) * (position - (index as f64)));
                let (s, c) = phase.sin_cos();
                let a_val = f64::from(audio[sample_u]);

                cc += c * c;
                ss += s * s;
                cs += c * s;
                xc += a_val * c;
                xs += a_val * s;

                tap += 2;
            }
        }

        let determinant = cc * ss - cs * cs;
        if determinant > 0.1 * cc * ss {
            score += (ss * xc * xc - 2.0 * cs * xc * xs + cc * xs * xs) / determinant;
        }

        block += 5;
    }

    score
}

fn refine_geometry(
    audio: &[f32],
    tones: &[i32; SYMBOLS],
    seed: &TrackedTrajectory,
    control: Option<&DecodeControl>,
) -> TrackedTrajectory {
    let mut best = *seed;
    let mut score = geometry_score(audio, tones, seed, 0);
    let training_baseline = score;

    let sym_samples = f64::from(seed.symbol_samples);
    let tone_spacing = seed.sample_rate_hz / sym_samples;
    let syms_f = SYMBOLS as f64;
    let midpoint = (syms_f - 1.0) / 2.0;

    for scale in [1.0, 0.5, 0.25, 0.125, 0.0625] {
        for axis in 0..4 {
            let center = best;
            for direction in [-1.0, 1.0] {
                if !allowed(control) {
                    return *seed;
                }
                let step = scale * direction;
                let mut trial = center;
                match axis {
                    0 => {
                        trial.timing_offset_samples += step * sym_samples / 32.0;
                    }
                    1 => {
                        trial.frequency_hz += step * tone_spacing / 8.0;
                    }
                    2 => {
                        let slope = step * tone_spacing / (4.0 * syms_f);
                        trial.frequency_hz_per_symbol += slope;
                        trial.frequency_hz -= midpoint * slope;
                    }
                    _ => {
                        let slope = step * sym_samples / (32.0 * syms_f);
                        trial.timing_samples_per_symbol += slope;
                        trial.timing_offset_samples -= midpoint * slope;
                    }
                }

                let trial_score = geometry_score(audio, tones, &trial, 0);
                if trial_score > score {
                    score = trial_score;
                    best = trial;
                }
            }
        }
    }

    const MARGIN: f64 = 1.002;
    let validation_baseline = geometry_score(audio, tones, seed, 1);
    let validation_score = geometry_score(audio, tones, &best, 1);

    if score > MARGIN * training_baseline && validation_score > MARGIN * validation_baseline {
        let mut fixed_clock = best;
        fixed_clock.timing_offset_samples +=
            midpoint * (best.timing_samples_per_symbol - seed.timing_samples_per_symbol);
        fixed_clock.timing_samples_per_symbol = seed.timing_samples_per_symbol;
        let fixed_score = geometry_score(audio, tones, &fixed_clock, 1);

        const CLOCK_MARGIN: f64 = 1.001;
        if validation_score <= CLOCK_MARGIN * fixed_score {
            if fixed_score > MARGIN * validation_baseline
                && geometry_score(audio, tones, &fixed_clock, 0) > MARGIN * training_baseline
            {
                return fixed_clock;
            }
            return *seed;
        }
        return best;
    }

    *seed
}

/// Check a complete, aligned frame before spending any of the refinement quota.
pub fn fixed_cancellation_sufficient(
    audio: &[f32],
    residual: &[f32],
    reference: &[Complex32],
    symbol_samples: i32,
) -> bool {
    if symbol_samples < 32 {
        return false;
    }
    let sps = symbol_samples as usize;
    if audio.len() != reference.len()
        || residual.len() != reference.len()
        || audio.len() != SYMBOLS * sps
    {
        return false;
    }

    let mut input_energy = 0.0f64;
    let mut residual_energy = 0.0f64;
    let mut input_power = 0.0f64;
    let mut residual_power = 0.0f64;

    let mut first = 0usize;
    while first < audio.len() {
        let mut input = Complex64::new(0.0, 0.0);
        let mut remaining = Complex64::new(0.0, 0.0);

        for n in first..first + sps {
            let r = reference[n];
            let tone = Complex64::new(f64::from(r.re), -f64::from(r.im));
            let before = f64::from(audio[n]);
            let after = f64::from(residual[n]);

            input += tone * before;
            remaining += tone * after;
            input_energy += before * before;
            residual_energy += after * after;
        }

        input_power += input.norm_sqr();
        residual_power += remaining.norm_sqr();
        first += sps;
    }

    input_power.is_finite()
        && input_energy.is_finite()
        && residual_power < 0.001 * input_power
        && residual_energy < 0.1 * input_energy
}

/// Build an optional replacement for the ordinary FFT subtraction of a
/// CRC-validated frame.
pub fn propose_adaptive_cancellation(
    audio: &[f32],
    tones: &[i32; SYMBOLS],
    seed: &TrackedTrajectory,
    control: Option<&DecodeControl>,
) -> AdaptiveCancellation {
    if !allowed(control)
        || audio.len() > K_JS8_NTMAX * K_JS8_RX_SAMPLE_RATE
        || !complete_frame(seed, audio.len())
        || seed.symbol_samples < 32
        || seed.epoch_sample < 0.0
        || seed.epoch_sample >= (audio.len() as f64)
        || !seed.sample_rate_hz.is_finite()
        || seed.sample_rate_hz <= 0.0
        || !seed.frequency_hz.is_finite()
        || !seed.frequency_hz_per_symbol.is_finite()
    {
        return AdaptiveCancellation::default();
    }

    let trajectory = refine_geometry(audio, tones, seed, control);
    let reference = make_tracked_reference(tones, &trajectory, audio.len(), control);
    if reference.is_empty() {
        return AdaptiveCancellation::default();
    }

    let fit = cancel_tracked_reference(audio, &reference, seed.symbol_samples, control);
    if fit.residual.is_empty() {
        return AdaptiveCancellation::default();
    }

    AdaptiveCancellation {
        trajectory,
        reference,
        residual: fit.residual,
    }
}

/// Evaluate all three inputs against the same decoded waveform and support.
pub fn improves_cancellation(
    audio: &[f32],
    baseline: &[f32],
    candidate: &AdaptiveCancellation,
    control: Option<&DecodeControl>,
) -> bool {
    if !allowed(control)
        || audio.len() != baseline.len()
        || audio.len() != candidate.reference.len()
        || audio.len() != candidate.residual.len()
        || !complete_frame(&candidate.trajectory, audio.len())
    {
        return false;
    }

    let start = frame_start(&candidate.trajectory);
    let period = symbol_period(&candidate.trajectory);
    let mut power = [0.0f64; 3];

    for symbol in 0..SYMBOLS {
        if !allowed(control) {
            return false;
        }
        let sym_f = symbol as f64;
        let first = (start + sym_f * period).ceil() as usize;
        let last = (start + (sym_f + 1.0) * period).ceil() as usize;
        let mut correlations = [Complex64::new(0.0, 0.0); 3];
        for n in first..last {
            let r_val = candidate.reference[n];
            let r = Complex64::new(f64::from(r_val.re), -f64::from(r_val.im));
            correlations[0] += r * f64::from(audio[n]);
            correlations[1] += r * f64::from(baseline[n]);
            correlations[2] += r * f64::from(candidate.residual[n]);
        }
        for (p, &corr) in power.iter_mut().zip(correlations.iter()) {
            *p += corr.norm_sqr();
        }
    }
    let p0 = power.first().copied().unwrap_or(f64::NAN);
    let p1 = power.get(1).copied().unwrap_or(f64::NAN);
    let p2 = power.get(2).copied().unwrap_or(f64::NAN);
    p0.is_finite() && p1.is_finite() && p2 < 0.95 * p0.min(p1) && allowed(control)
}
