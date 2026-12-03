//! Port of: `src/decoder/tracked_reference.hpp` + `src/decoder/tracked_reference.cpp`
//! Reference 8-FSK waveform reconstruction for tracked successive interference cancellation (SIC).

use std::f64::consts::TAU;

use num_complex::Complex32;

use crate::decode_control::DecodeControl;
use crate::protocol::constants::JS8_NUM_SYMBOLS;

const MAXIMUM_SAMPLES: usize = 60 * 12000;

/// All sample coordinates refer to the full-rate received window. Frequency is
/// the received lowest-tone frequency at the nominal acquisition epoch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackedTrajectory {
    pub sample_rate_hz: f64,
    pub symbol_samples: i32,
    pub epoch_sample: f64,
    pub frequency_hz: f64,
    pub frequency_hz_per_symbol: f64,
    pub timing_offset_samples: f64,
    pub timing_samples_per_symbol: f64,
}

impl Default for TrackedTrajectory {
    fn default() -> Self {
        Self {
            sample_rate_hz: 12000.0,
            symbol_samples: 0,
            epoch_sample: 0.0,
            frequency_hz: 0.0,
            frequency_hz_per_symbol: 0.0,
            timing_offset_samples: 0.0,
            timing_samples_per_symbol: 0.0,
        }
    }
}

/// IEEE 754 `remainder(x, y)` equivalent (`x - round_ties_even(x / y) * y`)
/// so phase angles stay tightly in `[-PI, PI]` before `sin`/`cos`.
#[inline]
fn ieee_remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round_ties_even() * y
}

/// Unit-amplitude analytic reference, zero outside its actual fractional frame
/// support. Rejects partial frames, invalid geometry, and aliased frequencies.
pub fn make_tracked_reference(
    tones: &[i32; JS8_NUM_SYMBOLS],
    t: &TrackedTrajectory,
    received_samples: usize,
    control: Option<&DecodeControl>,
) -> Vec<Complex32> {
    if control.is_some_and(|c| !c.allow_optional()) {
        return Vec::new();
    }

    let parameters = [
        t.sample_rate_hz,
        t.epoch_sample,
        t.frequency_hz,
        t.frequency_hz_per_symbol,
        t.timing_offset_samples,
        t.timing_samples_per_symbol,
    ];
    if !parameters.iter().all(|v| v.is_finite())
        || t.sample_rate_hz <= 0.0
        || t.symbol_samples < 32
        || received_samples == 0
        || received_samples > MAXIMUM_SAMPLES
    {
        return Vec::new();
    }

    let sym_samples = f64::from(t.symbol_samples);
    let period = sym_samples + t.timing_samples_per_symbol;
    let first = t.epoch_sample + t.timing_offset_samples;
    let last = first + (JS8_NUM_SYMBOLS as f64) * period;

    if !last.is_finite()
        || period <= 0.0
        || first < 0.0
        || last > (received_samples as f64)
        || t.timing_offset_samples.abs() > 0.25 * sym_samples
        || (t.timing_offset_samples + (JS8_NUM_SYMBOLS as f64) * t.timing_samples_per_symbol).abs()
            > 0.25 * sym_samples
    {
        return Vec::new();
    }

    let frequency_first =
        t.frequency_hz + t.frequency_hz_per_symbol * (first - t.epoch_sample) / sym_samples;
    let frequency_last =
        t.frequency_hz + t.frequency_hz_per_symbol * (last - t.epoch_sample) / sym_samples;
    let top = frequency_first.max(frequency_last) + 7.0 * t.sample_rate_hz / period;

    if !top.is_finite()
        || frequency_first.min(frequency_last) <= 0.0
        || top >= 0.5 * t.sample_rate_hz
    {
        return Vec::new();
    }

    let mut cycles = [0.0f64; JS8_NUM_SYMBOLS + 1];
    for (i, &tone) in tones.iter().enumerate() {
        if !(0..=7).contains(&tone) {
            return Vec::new();
        }
        cycles[i + 1] = cycles[i] + f64::from(tone);
    }

    let mut reference = vec![Complex32::new(0.0, 0.0); received_samples];
    let n_start = first.ceil() as usize;
    let n_end = last.ceil() as usize;

    for n in n_start..n_end {
        if (n & 1023) == 0 && control.is_some_and(|c| !c.allow_optional()) {
            return Vec::new();
        }
        let n_f = n as f64;
        let position = (n_f - first) / period;
        let symbol = position.floor() as usize;
        if symbol >= tones.len() {
            continue;
        }
        let elapsed = n_f - t.epoch_sample;
        let phase_cycles = cycles[symbol]
            + f64::from(tones[symbol]) * (position - (symbol as f64))
            + (t.frequency_hz / t.sample_rate_hz) * elapsed
            + 0.5 * (t.frequency_hz_per_symbol / t.sample_rate_hz) * elapsed * elapsed
                / sym_samples;

        if !phase_cycles.is_finite() {
            return Vec::new();
        }

        let angle = ieee_remainder(TAU * phase_cycles, TAU);
        let (sin_a, cos_a) = angle.sin_cos();
        reference[n] = Complex32::new(cos_a as f32, sin_a as f32);
    }

    if control.is_some_and(|c| !c.allow_optional()) {
        return Vec::new();
    }

    reference
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct TrackedCancellation {
    /// Empty means rejection; the caller's audio is never changed by this helper.
    pub residual: Vec<f32>,
    pub removed_fraction: f64,
}

/// For an already CRC-validated waveform only. Fit smooth local real/imaginary
/// channel coefficients, then require a finite net energy reduction of at least
/// 3% before returning replacement audio.
pub fn cancel_tracked_reference(
    audio: &[f32],
    reference: &[Complex32],
    symbol_samples: i32,
    control: Option<&DecodeControl>,
) -> TrackedCancellation {
    let mut result = TrackedCancellation::default();
    if control.is_some_and(|c| !c.allow_optional()) {
        return result;
    }

    if audio.is_empty()
        || audio.len() > MAXIMUM_SAMPLES
        || audio.len() != reference.len()
        || symbol_samples < 32
        || (symbol_samples as usize) > audio.len() / 4
    {
        return result;
    }

    let count = audio.len();
    let mut first = count;
    let mut last = 0usize;
    let mut input_energy = 0.0f64;

    for n in 0..count {
        if (n & 1023) == 0 && control.is_some_and(|c| !c.allow_optional()) {
            return result;
        }
        let val = reference[n];
        if !audio[n].is_finite() || !val.re.is_finite() || !val.im.is_finite() {
            return result;
        }
        let re = f64::from(val.re);
        let im = f64::from(val.im);
        let power = re * re + im * im;
        if power != 0.0 {
            if (power - 1.0).abs() > 1e-5 {
                return result;
            }
            first = first.min(n);
            last = n + 1;
        }
        let a_n = f64::from(audio[n]);
        input_energy += a_n * a_n;
    }

    if first >= last || input_energy <= f64::MIN_POSITIVE {
        return result;
    }

    // Reference support must be contiguous.
    for val in &reference[first..last] {
        if val.norm_sqr() == 0.0 {
            return result;
        }
    }

    let length = 4 * (symbol_samples as usize);
    let hop = length / 2;
    let hann: Vec<f64> = (0..length)
        .map(|i| 0.5 - 0.5 * (TAU * (i as f64) / (length as f64)).cos())
        .collect();

    let mut modeled = vec![0.0f64; count];
    let mut weights = vec![0.0f64; count];

    let mut center = first as isize;
    let stop = (last + hop) as isize;
    let half_len = (length / 2) as isize;

    while center < stop {
        if control.is_some_and(|c| !c.allow_optional()) {
            return result;
        }
        let start = center - half_len;
        let left = (first as isize).max(start) as usize;
        let right = (last as isize).min(start + (length as isize)) as usize;

        let mut cc = 0.0f64;
        let mut ss = 0.0f64;
        let mut cs = 0.0f64;
        let mut xc = 0.0f64;
        let mut xs = 0.0f64;
        let mut energy = 0.0f64;

        for n in left..right {
            let w = hann[(n as isize - start) as usize];
            let r = reference[n];
            let r_re = f64::from(r.re);
            let r_im = f64::from(r.im);
            let a_n = f64::from(audio[n]);

            cc += w * r_re * r_re;
            ss += w * r_im * r_im;
            cs += w * r_re * r_im;
            xc += w * a_n * r_re;
            xs += w * a_n * r_im;
            energy += w * a_n * a_n;
        }

        let mut a = 0.0f64;
        let mut b = 0.0f64;
        let determinant = cc * ss - cs * cs;
        if cc > 0.0 && ss > 0.0 && determinant > 0.1 * cc * ss && energy > 0.0 {
            let fit_a = (xc * ss - xs * cs) / determinant;
            let fit_b = (xs * cc - xc * cs) / determinant;
            let explained = fit_a * xc + fit_b * xs;
            if explained >= energy * 0.01_f64.max(16.0 / (cc + ss)) {
                a = fit_a;
                b = fit_b;
            }
        }

        for n in left..right {
            let w = hann[(n as isize - start) as usize];
            let r = reference[n];
            modeled[n] += w * (a * f64::from(r.re) + b * f64::from(r.im));
            weights[n] += w;
        }

        center += hop as isize;
    }

    let mut residual = audio.to_vec();
    let mut residual_energy = 0.0f64;

    for n in 0..count {
        if (n & 1023) == 0 && control.is_some_and(|c| !c.allow_optional()) {
            return result;
        }
        if weights[n] > 0.0 {
            residual[n] = (f64::from(audio[n]) - modeled[n] / weights[n]) as f32;
        }
        if !residual[n].is_finite() {
            return result;
        }
        let res_n = f64::from(residual[n]);
        residual_energy += res_n * res_n;
    }

    let removed = (input_energy - residual_energy) / input_energy;
    if !removed.is_finite() || removed < 0.03 {
        return result;
    }
    if control.is_some_and(|c| !c.allow_optional()) {
        return result;
    }

    result.removed_fraction = removed;
    result.residual = residual;
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn synthesize_and_cancel_pure_signal() {
        let tones = [0i32; JS8_NUM_SYMBOLS];
        let traj = TrackedTrajectory {
            sample_rate_hz: 12_000.0,
            symbol_samples: 384,
            epoch_sample: 1000.0,
            frequency_hz: 1500.0,
            ..Default::default()
        };
        let received_samples = 40_000;
        let reference = make_tracked_reference(&tones, &traj, received_samples, None);
        assert_eq!(reference.len(), received_samples);
        // Create received audio = 0.5 * Re(reference) + 0.25 * Im(reference)
        let audio: Vec<f32> = reference.iter().map(|c| 0.5 * c.re + 0.25 * c.im).collect();
        let cancelled = cancel_tracked_reference(&audio, &reference, 384, None);
        assert!(cancelled.removed_fraction > 0.99);
        assert_eq!(cancelled.residual.len(), received_samples);
    }
}
