//! Port of: `src/decoder/symbol_tracking.hpp` + `src/decoder/symbol_tracking.cpp`
//! Fine symbol timing, carrier frequency offset, and quadratic phase-drift tracking across 79-symbol frames.

use std::f64::consts::{PI, TAU};

use num_complex::{Complex32, Complex64};

use crate::decode_control::DecodeControl;
use crate::protocol::constants::JS8_NUM_SYMBOLS;
use crate::protocol::costas::{CostasArray, CostasRow};

const MAX_SPS: usize = 128;
const RADIUS: usize = 8;
const FREQUENCY_RADIUS: f64 = 0.75; // in tone spacings
const TIMING_RADIUS: f64 = 0.25; // in symbol durations

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PilotStatus {
    #[default]
    Unavailable,
    Weak,
    SearchLimit,
    Accepted,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PilotMeasurement {
    pub status: PilotStatus,
    pub center_symbol: f64,
    pub frequency_hz: f64,
    pub timing_samples: f64,
    pub coherence: f64,
    pub timing_observable: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SymbolCorrection {
    pub frequency_hz: f64,
    pub timing_samples: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PilotTrackingEstimate {
    pub pilots: [PilotMeasurement; 3],
    pub frequency_valid: bool,
    pub timing_valid: bool,
    /// Frequency is evaluated at symbol centers; timing at symbol starts.
    pub frequency_at_start_hz: f64,
    pub frequency_hz_per_symbol: f64,
    pub timing_at_start_samples: f64,
    pub timing_samples_per_symbol: f64,
}

impl PilotTrackingEstimate {
    /// Invalid components and out-of-frame requests return zero correction.
    pub fn correction(&self, symbol: i32) -> SymbolCorrection {
        if !(0..79).contains(&symbol) {
            return SymbolCorrection::default();
        }
        let sym = f64::from(symbol);
        SymbolCorrection {
            frequency_hz: if self.frequency_valid {
                self.frequency_at_start_hz + (sym + 0.5) * self.frequency_hz_per_symbol
            } else {
                0.0
            },
            timing_samples: if self.timing_valid {
                self.timing_at_start_samples + sym * self.timing_samples_per_symbol
            } else {
                0.0
            },
        }
    }
}

struct PilotWindow {
    samples: Box<[[Complex64; MAX_SPS + 1]; 7]>,
    energy: [f64; 7],
    available: bool,
}

impl PilotWindow {
    fn new() -> Self {
        Self {
            samples: Box::new([[Complex64::new(0.0, 0.0); MAX_SPS + 1]; 7]),
            energy: [0.0; 7],
            available: false,
        }
    }
}

struct FractionalReader<'a> {
    samples: &'a [Complex64],
    weights: [f64; 2 * RADIUS],
    base: usize,
    integer: bool,
    available: bool,
}

impl<'a> FractionalReader<'a> {
    fn new(samples: &'a [Complex64], first: f64, count: usize) -> Self {
        let mut reader = Self {
            samples,
            weights: [0.0; 2 * RADIUS],
            base: 0,
            integer: false,
            available: false,
        };

        let radius_f = RADIUS as f64;
        if !first.is_finite()
            || first < radius_f
            || count == 0
            || first + ((count - 1) as f64) > (samples.len() as f64) - radius_f - 1.0
        {
            return reader;
        }

        let floor_first = first.floor();
        reader.base = floor_first as usize;
        let fraction = first - floor_first;
        reader.integer = fraction == 0.0;

        if !reader.integer {
            let mut sum = 0.0f64;
            for (tap, weight) in reader.weights.iter_mut().enumerate() {
                let distance = (tap as f64) - ((RADIUS - 1) as f64) - fraction;
                let sinc = if distance == 0.0 {
                    1.0
                } else {
                    (PI * distance).sin() / (PI * distance)
                };
                let w = sinc * 0.5 * (1.0 + (PI * distance / radius_f).cos());
                *weight = w;
                sum += w;
            }
            for weight in &mut reader.weights {
                *weight /= sum;
            }
        }

        reader.available = true;
        reader
    }

    #[inline]
    fn available(&self) -> bool {
        self.available
    }

    #[inline]
    fn at(&self, offset: usize) -> Complex64 {
        let index = self.base + offset;
        if self.integer {
            return self.samples[index];
        }
        let mut value = Complex64::new(0.0, 0.0);
        for (tap, &weight) in self.weights.iter().enumerate() {
            value += weight * self.samples[index - (RADIUS - 1) + tap];
        }
        value
    }
}

fn center_channel(channel: &[Complex32], sps: usize) -> Vec<Complex64> {
    let mut centered = Vec::with_capacity(channel.len());
    let sps_f = sps as f64;
    for (i, &value) in channel.iter().enumerate() {
        if !value.re.is_finite() || !value.im.is_finite() {
            return Vec::new();
        }
        let phase = -TAU * 3.5 * (i as f64) / sps_f;
        let c64 = Complex64::new(f64::from(value.re), f64::from(value.im));
        centered.push(c64 * Complex64::from_polar(1.0, phase));
    }
    centered
}

/// Interpolate after centering the eight tones around zero. This matters for
/// 12-sample symbols: uncentered upper tones straddle the complex Nyquist wrap.
fn prepare_window(centered: &[Complex64], sps: usize, first: f64) -> PilotWindow {
    let mut window = PilotWindow::new();
    let reader = FractionalReader::new(centered, first, 7 * sps + 1);
    if !reader.available() {
        return window;
    }

    for pilot in 0..7 {
        for n in 0..=sps {
            let value = reader.at(pilot * sps + n);
            window.samples[pilot][n] = value;
            let weight = if n == 0 || n == sps { 0.5 } else { 1.0 };
            window.energy[pilot] += weight * value.norm_sqr();
        }
    }

    window.available = true;
    window
}

#[derive(Debug, Clone, Copy)]
struct Evidence {
    score: f64,
    strong_pilots: i32,
}

impl Default for Evidence {
    fn default() -> Self {
        Self {
            score: -1.0,
            strong_pilots: 0,
        }
    }
}

fn correlate(
    window: &PilotWindow,
    sps: usize,
    tones: &CostasRow,
    frequency_tones: f64,
) -> Evidence {
    if !window.available {
        return Evidence::default();
    }

    let mut evidence = Evidence {
        score: 0.0,
        strong_pilots: 0,
    };
    let sps_f = sps as f64;

    for pilot in 0..7 {
        if window.energy[pilot] <= f64::MIN_POSITIVE {
            continue;
        }
        let step = Complex64::from_polar(
            1.0,
            -TAU * (f64::from(tones[pilot]) - 3.5 + frequency_tones) / sps_f,
        );
        let mut oscillator = Complex64::new(1.0, 0.0);
        let mut sum = Complex64::new(0.0, 0.0);

        // Trapezoidal integration references the actual symbol boundaries.
        for n in 0..=sps {
            let weight = if n == 0 || n == sps { 0.5 } else { 1.0 };
            sum += weight * window.samples[pilot][n] * oscillator;
            oscillator *= step;
        }

        let coherence = (sum.norm_sqr() / (sps_f * window.energy[pilot])).clamp(0.0, 1.0);
        evidence.score += coherence / 7.0;
        if coherence >= 0.4 {
            evidence.strong_pilots += 1;
        }
    }

    evidence
}

fn measure(
    centered: &[Complex64],
    sps: usize,
    start: f64,
    block: usize,
    tones: &CostasRow,
    tone_hz: f64,
    control: Option<&DecodeControl>,
) -> PilotMeasurement {
    let sps_f = sps as f64;
    let mut result = PilotMeasurement {
        center_symbol: (block as f64) * 36.0 + 3.5,
        ..Default::default()
    };

    let first = start + (block as f64) * 36.0 * sps_f;
    let mut best_score = -1.0f64;
    let mut best_timing = 0.0f64;
    let mut best_frequency = 0.0f64;

    let search = |timing_center: f64,
                  frequency_center: f64,
                  time_steps: i32,
                  frequency_steps: i32,
                  time_step: f64,
                  frequency_step: f64,
                  best_score: &mut f64,
                  best_timing: &mut f64,
                  best_frequency: &mut f64| {
        for t in -time_steps..=time_steps {
            let timing = timing_center + f64::from(t) * time_step;
            if timing.abs() > TIMING_RADIUS * sps_f {
                continue;
            }
            let window = prepare_window(centered, sps, first + timing);
            for f in -frequency_steps..=frequency_steps {
                if control.is_some_and(|c| !c.allow_optional()) {
                    return;
                }
                let frequency = frequency_center + f64::from(f) * frequency_step;
                if frequency.abs() > FREQUENCY_RADIUS {
                    continue;
                }
                let score = correlate(&window, sps, tones, frequency).score;
                if score > *best_score {
                    *best_score = score;
                    *best_timing = timing;
                    *best_frequency = frequency;
                }
            }
        }
    };

    search(
        0.0,
        0.0,
        4,
        6,
        sps_f / 16.0,
        0.125,
        &mut best_score,
        &mut best_timing,
        &mut best_frequency,
    );
    if control.is_some_and(|c| !c.allow_optional()) || best_score < 0.0 {
        return result;
    }

    search(
        best_timing,
        best_frequency,
        2,
        2,
        sps_f / 64.0,
        0.03125,
        &mut best_score,
        &mut best_timing,
        &mut best_frequency,
    );
    if control.is_some_and(|c| !c.allow_optional()) {
        return result;
    }

    let score_at = |timing: f64, frequency: f64| -> Evidence {
        correlate(
            &prepare_window(centered, sps, first + timing),
            sps,
            tones,
            frequency,
        )
    };

    let refine = |left: f64, middle: f64, right: f64, step: f64| -> f64 {
        let curvature = left - 2.0 * middle + right;
        if left < 0.0 || right < 0.0 || curvature >= -1e-9 {
            return 0.0;
        }
        (0.5 * (left - right) / curvature).clamp(-0.5, 0.5) * step
    };

    let frequency_step = 0.03125f64;
    let timing_step = sps_f / 64.0;

    best_frequency += refine(
        score_at(best_timing, best_frequency - frequency_step).score,
        best_score,
        score_at(best_timing, best_frequency + frequency_step).score,
        frequency_step,
    );
    best_score = score_at(best_timing, best_frequency).score;
    best_timing += refine(
        score_at(best_timing - timing_step, best_frequency).score,
        best_score,
        score_at(best_timing + timing_step, best_frequency).score,
        timing_step,
    );
    let peak = score_at(best_timing, best_frequency);
    result.frequency_hz = best_frequency * tone_hz;
    result.timing_samples = best_timing;
    result.coherence = peak.score;
    result.status = PilotStatus::Weak;
    if peak.score < 0.5 || peak.strong_pilots < 5 {
        return result;
    }
    result.status = PilotStatus::SearchLimit;
    if best_frequency.abs() >= FREQUENCY_RADIUS - frequency_step
        || best_timing.abs() >= TIMING_RADIUS * sps_f - timing_step
    {
        return result;
    }
    let early = score_at(best_timing - sps_f / 8.0, best_frequency).score;
    let late = score_at(best_timing + sps_f / 8.0, best_frequency).score;
    result.timing_observable =
        early >= 0.0 && late >= 0.0 && peak.score - 0.5 * (early + late) >= 0.015;
    result.status = PilotStatus::Accepted;
    result
}
#[derive(Default)]
struct Line {
    intercept: f64,
    slope: f64,
    residual: f64,
}
fn fit(pilots: &[PilotMeasurement; 3], frequency: bool) -> Line {
    let mut weight = 0.0f64;
    let mut mean_x = 0.0f64;
    let mut mean_y = 0.0f64;
    for pilot in pilots {
        let y = if frequency {
            pilot.frequency_hz
        } else {
            pilot.timing_samples
        };
        weight += pilot.coherence;
        mean_x += pilot.coherence * pilot.center_symbol;
        mean_y += pilot.coherence * y;
    }
    mean_x /= weight;
    mean_y /= weight;
    let mut covariance = 0.0f64;
    let mut variance = 0.0f64;
    for pilot in pilots {
        let y = if frequency {
            pilot.frequency_hz
        } else {
            pilot.timing_samples
        };
        let dx = pilot.center_symbol - mean_x;
        covariance += pilot.coherence * dx * (y - mean_y);
        variance += pilot.coherence * dx * dx;
    }
    let slope = covariance / variance;
    let intercept = mean_y - slope * mean_x;
    let mut residual = 0.0f64;
    for pilot in pilots {
        let y = if frequency {
            pilot.frequency_hz
        } else {
            pilot.timing_samples
        };
        residual = residual.max((y - intercept - slope * pilot.center_symbol).abs());
    }
    Line {
        intercept,
        slope,
        residual,
    }
}
/// Read-only, tone-zero-centered complex baseband. frame_start_sample is the
/// acquired start, not necessarily an integer.
pub fn estimate_pilot_tracking(
    channel: &[Complex32],
    sample_rate_hz: f64,
    samples_per_symbol: usize,
    frame_start_sample: f64,
    costas: &CostasArray,
    control: Option<&DecodeControl>,
) -> PilotTrackingEstimate {
    let mut result = PilotTrackingEstimate::default();
    if control.is_some_and(|c| !c.allow_optional()) {
        return result;
    }
    if !sample_rate_hz.is_finite()
        || sample_rate_hz <= 0.0
        || !frame_start_sample.is_finite()
        || !(12..=MAX_SPS).contains(&samples_per_symbol)
        || channel.is_empty()
    {
        return result;
    }
    for block in costas {
        for &tone in block {
            if tone > 7 {
                return result;
            }
        }
    }
    let centered = center_channel(channel, samples_per_symbol);
    if centered.is_empty() {
        return result;
    }
    let sps_f = samples_per_symbol as f64;
    let tone_hz = sample_rate_hz / sps_f;
    for block in 0..3 {
        result.pilots[block] = measure(
            &centered,
            samples_per_symbol,
            frame_start_sample,
            block,
            &costas[block],
            tone_hz,
            control,
        );
    }
    if control.is_some_and(|c| !c.allow_optional()) {
        return PilotTrackingEstimate::default();
    }
    if !result
        .pilots
        .iter()
        .all(|p| p.status == PilotStatus::Accepted)
    {
        return result;
    }
    let frequency = fit(&result.pilots, true);
    let timing = fit(&result.pilots, false);
    result.frequency_valid = frequency.residual <= 0.06 * tone_hz
        && frequency.intercept.abs() <= FREQUENCY_RADIUS * tone_hz
        && (frequency.intercept + 79.0 * frequency.slope).abs() <= FREQUENCY_RADIUS * tone_hz;
    result.timing_valid = timing.residual <= 0.04 * sps_f
        && timing.intercept.abs() <= TIMING_RADIUS * sps_f
        && (timing.intercept + 79.0 * timing.slope).abs() <= TIMING_RADIUS * sps_f
        && result.pilots.iter().all(|p| p.timing_observable);
    if result.frequency_valid {
        result.frequency_at_start_hz = frequency.intercept;
        result.frequency_hz_per_symbol = frequency.slope;
    }
    if result.timing_valid {
        result.timing_at_start_samples = timing.intercept;
        result.timing_samples_per_symbol = timing.slope;
    }
    result
}
/// Extract 79 contiguous symbol windows without changing the input.
pub fn extract_tracked_symbols(
    channel: &[Complex32],
    sample_rate_hz: f64,
    samples_per_symbol: usize,
    frame_start_sample: f64,
    estimate: &PilotTrackingEstimate,
    control: Option<&DecodeControl>,
) -> Vec<Complex32> {
    if control.is_some_and(|c| !c.allow_optional()) {
        return Vec::new();
    }
    if !sample_rate_hz.is_finite()
        || sample_rate_hz <= 0.0
        || !frame_start_sample.is_finite()
        || !(12..=MAX_SPS).contains(&samples_per_symbol)
        || channel.is_empty()
    {
        return Vec::new();
    }
    let frequency = if estimate.frequency_valid {
        estimate.frequency_at_start_hz
    } else {
        0.0
    };
    let slope = if estimate.frequency_valid {
        estimate.frequency_hz_per_symbol
    } else {
        0.0
    };
    let timing = if estimate.timing_valid {
        estimate.timing_at_start_samples
    } else {
        0.0
    };
    let timing_slope = if estimate.timing_valid {
        estimate.timing_samples_per_symbol
    } else {
        0.0
    };
    if !frequency.is_finite()
        || !slope.is_finite()
        || !timing.is_finite()
        || !timing_slope.is_finite()
    {
        return Vec::new();
    }
    let sps_f = samples_per_symbol as f64;
    let tone_hz = sample_rate_hz / sps_f;
    if frequency.abs() > FREQUENCY_RADIUS * tone_hz
        || (frequency + 79.0 * slope).abs() > FREQUENCY_RADIUS * tone_hz
        || timing.abs() > TIMING_RADIUS * sps_f
        || (timing + 79.0 * timing_slope).abs() > TIMING_RADIUS * sps_f
    {
        return Vec::new();
    }
    let count = JS8_NUM_SYMBOLS * samples_per_symbol;
    if frequency == 0.0
        && slope == 0.0
        && timing == 0.0
        && timing_slope == 0.0
        && frame_start_sample >= 0.0
        && frame_start_sample.floor() == frame_start_sample
        && frame_start_sample + (count as f64) <= (channel.len() as f64)
    {
        let first = frame_start_sample as usize;
        let input = &channel[first..first + count];
        if input.iter().any(|v| !v.re.is_finite() || !v.im.is_finite()) {
            return Vec::new();
        }
        return input.to_vec();
    }
    let centered = center_channel(channel, samples_per_symbol);
    if centered.is_empty() {
        return Vec::new();
    }
    let mut symbols = vec![Complex32::new(0.0, 0.0); count];
    for symbol in 0..JS8_NUM_SYMBOLS {
        if control.is_some_and(|c| !c.allow_optional()) {
            return Vec::new();
        }
        let sym_f = symbol as f64;
        let first = frame_start_sample + sym_f * sps_f + timing + sym_f * timing_slope;
        let reader = FractionalReader::new(&centered, first, samples_per_symbol);
        if !reader.available() {
            return Vec::new();
        }
        for n in 0..samples_per_symbol {
            let position = first + (n as f64);
            let elapsed_symbols = (position - frame_start_sample) / sps_f;
            let cycles = 3.5 * position / sps_f
                - (frequency * elapsed_symbols + 0.5 * slope * elapsed_symbols * elapsed_symbols)
                    / tone_hz;
            let value = reader.at(n) * Complex64::from_polar(1.0, TAU * cycles);
            let sample = Complex32::new(value.re as f32, value.im as f32);
            if !sample.re.is_finite() || !sample.im.is_finite() {
                return Vec::new();
            }
            symbols[symbol * samples_per_symbol + n] = sample;
        }
    }
    if control.is_some_and(|c| !c.allow_optional()) {
        return Vec::new();
    }
    symbols
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::costas::{CostasType, costas};
    #[test]
    fn zero_corrections_at_integer_start_copy_verbatim() {
        let sps = 20;
        let channel: Vec<Complex32> = (0..(10 + 79 * sps))
            .map(|i| Complex32::new(i as f32, -(i as f32)))
            .collect();
        let est = PilotTrackingEstimate::default();
        let extracted = extract_tracked_symbols(&channel, 600.0, sps, 10.0, &est, None);
        assert_eq!(extracted.len(), 79 * sps);
        assert_eq!(extracted.first(), channel.get(10));
    }
    #[test]
    fn pilot_tracking_estimates_frequency_and_timing_drift() {
        let sps = 20;
        let sample_rate = 600.0; // tone_hz = 30.0 Hz
        let sync = costas(CostasType::Modified);
        let frame_start = 40.0;
        let cfo_hz = 4.2;
        let drift_hz_per_sym = -0.02;
        // Synthesize 79 symbols with known Costas blocks and linear frequency drift
        let total = 40 + 79 * sps + 40;
        let mut channel = vec![Complex32::new(0.0, 0.0); total];
        let mut tones = [0u8; 79];
        for block in 0..3 {
            tones[block * 36..block * 36 + 7].copy_from_slice(&sync[block]);
        }
        let mut phase_cycles = 0.0f64;
        for (idx, sample) in channel.iter_mut().enumerate().skip(40).take(79 * sps) {
            let rel = (idx - 40) as f64;
            let sym = (rel / (sps as f64)).floor() as usize;
            let inst_freq =
                f64::from(tones[sym]) * 30.0 + cfo_hz + drift_hz_per_sym * (rel / (sps as f64));
            let c64 = Complex64::from_polar(1.0, TAU * phase_cycles);
            *sample = Complex32::new(c64.re as f32, c64.im as f32);
            phase_cycles += inst_freq / sample_rate;
        }
        let est = estimate_pilot_tracking(&channel, sample_rate, sps, frame_start, sync, None);
        assert!(est.frequency_valid);
        assert!((est.frequency_at_start_hz - cfo_hz).abs() < 0.5);
        assert!((est.frequency_hz_per_symbol - drift_hz_per_sym).abs() < 0.01);
    }
}
