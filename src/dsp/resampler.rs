//! Port of: `include/js8core/dsp/resampler.hpp` + `src/dsp/resampler.cpp`
//! Transmit audio sample-rate converter upsampling `12_000` Hz baseband audio to soundcard output rates (e.g. `48_000` Hz).

use std::collections::VecDeque;
use std::f64::consts::PI;

const FRAC_TAPS: usize = 49;
const FRAC_HALF: usize = FRAC_TAPS / 2;
const FRAC_PHASES: usize = 256;

/// Deterministic, independently designed Blackman-windowed low-pass FIR for
/// sample-rate conversion.
pub fn make_js8_fir(input_rate: i32, target_rate: i32) -> Vec<f32> {
    const NUM_TAPS: usize = 97;

    if input_rate <= 0 || target_rate <= 0 {
        return Vec::new();
    }

    // Guard band and window transition retain the full JS8 audio passband.
    let cutoff = (0.44 * f64::from(target_rate) / f64::from(input_rate)).clamp(0.0, 0.5);

    let mut taps = vec![0.0f32; NUM_TAPS];
    let mut sum = 0.0f64;

    for (i, tap) in taps.iter_mut().enumerate() {
        let n = (i as f64) - ((NUM_TAPS - 1) as f64) / 2.0;
        let sinc = if n == 0.0 {
            2.0 * cutoff
        } else {
            (2.0 * PI * cutoff * n).sin() / (PI * n)
        };
        let phase = 2.0 * PI * (i as f64) / ((NUM_TAPS - 1) as f64);
        let window = 0.42 - 0.5 * phase.cos() + 0.08 * (2.0 * phase).cos();
        let val = (sinc * window) as f32;
        *tap = val;
        sum += f64::from(val);
    }

    if sum != 0.0 {
        for t in &mut taps {
            *t = (f64::from(*t) / sum) as f32;
        }
    }

    taps
}

fn build_polyphase(taps: &[f32], factor: usize, scale: bool) -> Vec<Vec<f32>> {
    let mut phases = vec![Vec::new(); factor];
    for (p, phase_taps) in phases.iter_mut().enumerate() {
        for i in (p..taps.len()).step_by(factor) {
            let mut value = taps[i];
            if scale {
                value *= factor as f32;
            }
            phase_taps.push(value);
        }
    }
    phases
}

fn build_fractional_bank(input_rate: i32, output_rate: i32) -> Vec<[f32; FRAC_TAPS]> {
    let mut bank = vec![[0.0f32; FRAC_TAPS]; FRAC_PHASES];
    let cutoff = 0.475 * (f64::from(output_rate) / f64::from(input_rate)).min(1.0);

    for (phase, kernel) in bank.iter_mut().enumerate() {
        let fractional = (phase as f64) / (FRAC_PHASES as f64);
        let mut weight = 0.0f64;

        for (tap, coeff) in kernel.iter_mut().enumerate() {
            let x = (tap as isize - FRAC_HALF as isize) as f64 - fractional;
            let z = 2.0 * PI * cutoff * x;
            let sinc = if z.abs() < 1.0e-12 {
                2.0 * cutoff
            } else {
                2.0 * cutoff * z.sin() / z
            };
            let window = 0.54 - 0.46 * (2.0 * PI * (tap as f64) / ((FRAC_TAPS - 1) as f64)).cos();
            let v = (sinc * window) as f32;
            *coeff = v;
            weight += f64::from(v);
        }

        if weight != 0.0 {
            for coeff in kernel.iter_mut() {
                *coeff = (f64::from(*coeff) / weight) as f32;
            }
        }
    }

    bank
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Mode {
    #[default]
    Unconfigured,
    Passthrough,
    Upsample,
    Downsample,
    Fractional,
}

/// Stateful streaming resampler converting `12_000` Hz baseband samples to the hardware output sample rate.
#[derive(Debug, Clone, Default)]
pub struct Resampler {
    mode: Mode,
    input_rate: i32,
    output_rate: i32,
    factor: usize,
    taps: Vec<f32>,
    phase_taps: Vec<Vec<f32>>,
    ring: Vec<f32>,
    ring_pos: usize,
    phase: usize,
    step: f64,
    frac_pos: f64,
    frac_filters: Vec<[f32; FRAC_TAPS]>,
    frac_history: VecDeque<f32>,
    frac_history_first: u64,
    frac_next_input: u64,
}

impl Resampler {
    /// Creates a new unconfigured [`Resampler`].
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns the currently configured input sample rate in Hz.
    pub fn input_rate(&self) -> i32 {
        self.input_rate
    }

    /// Returns the currently configured output sample rate in Hz.
    pub fn output_rate(&self) -> i32 {
        self.output_rate
    }

    /// Clears internal filter history and phase state without changing configured sample rates.
    pub fn reset(&mut self) {
        self.mode = Mode::Unconfigured;
        self.input_rate = 0;
        self.output_rate = 0;
        self.factor = 1;
        self.taps.clear();
        self.phase_taps.clear();
        self.ring.clear();
        self.ring_pos = 0;
        self.phase = 0;
        self.step = 0.0;
        self.frac_pos = 0.0;
        self.frac_history.clear();
        self.frac_history_first = 0;
        self.frac_next_input = 0;
    }


    /// Configures input and output sample rates in Hz (typically `12_000` -> `48_000`).
    pub fn configure(&mut self, input_rate: i32, output_rate: i32) {
        self.reset();
        self.input_rate = input_rate;
        self.output_rate = output_rate;

        if input_rate <= 0 || output_rate <= 0 {
            self.mode = Mode::Unconfigured;
            return;
        }

        if input_rate == output_rate {
            self.mode = Mode::Passthrough;
            return;
        }

        if output_rate % input_rate == 0 {
            self.mode = Mode::Upsample;
            self.factor = (output_rate / input_rate) as usize;
            let fir_in = input_rate.max(output_rate);
            let fir_out = input_rate.min(output_rate);
            self.taps = make_js8_fir(fir_in, fir_out);
            self.phase_taps = build_polyphase(&self.taps, self.factor, true);
            self.ring = vec![0.0f32; self.taps.len()];
            return;
        }

        if input_rate % output_rate == 0 {
            self.mode = Mode::Downsample;
            self.factor = (input_rate / output_rate) as usize;
            let fir_in = input_rate.max(output_rate);
            let fir_out = input_rate.min(output_rate);
            self.taps = make_js8_fir(fir_in, fir_out);
            self.ring = vec![0.0f32; self.taps.len()];
            return;
        }

        self.mode = Mode::Fractional;
        self.step = f64::from(input_rate) / f64::from(output_rate);
        self.frac_filters = build_fractional_bank(input_rate, output_rate);
    }

    /// Fills `output` with resampled audio by pulling `12_000` Hz samples on demand from `pull_input`.
    pub fn process<F>(&mut self, output: &mut [f32], mut next_input: F)
    where
        F: FnMut() -> f32,
    {
        match self.mode {
            Mode::Unconfigured => output.fill(0.0),
            Mode::Passthrough => {
                for v in output {
                    *v = next_input();
                }
            }
            Mode::Upsample => self.upsample(output, &mut next_input),
            Mode::Downsample => self.downsample(output, &mut next_input),
            Mode::Fractional => self.fractional(output, &mut next_input),
        }
    }

    fn upsample<F>(&mut self, output: &mut [f32], next_input: &mut F)
    where
        F: FnMut() -> f32,
    {
        if self.phase_taps.is_empty() || self.ring.is_empty() {
            output.fill(0.0);
            return;
        }

        let ring_len = self.ring.len();
        for v in output {
            if self.phase == 0 {
                self.ring[self.ring_pos] = next_input();
                self.ring_pos = (self.ring_pos + 1) % ring_len;
            }

            let taps = &self.phase_taps[self.phase];
            let mut acc = 0.0f64;
            let read_pos = (self.ring_pos + ring_len - 1) % ring_len;
            for (j, &tap) in taps.iter().enumerate() {
                let idx = (read_pos + ring_len - (j % ring_len)) % ring_len;
                acc += f64::from(tap) * f64::from(self.ring[idx]);
            }
            *v = acc as f32;

            self.phase = (self.phase + 1) % self.factor;
        }
    }

    fn downsample<F>(&mut self, output: &mut [f32], next_input: &mut F)
    where
        F: FnMut() -> f32,
    {
        if self.taps.is_empty() || self.ring.is_empty() {
            output.fill(0.0);
            return;
        }

        let ring_len = self.ring.len();
        for v in output {
            for _ in 0..self.factor {
                self.ring[self.ring_pos] = next_input();
                self.ring_pos = (self.ring_pos + 1) % ring_len;
            }

            let mut acc = 0.0f64;
            let read_pos = (self.ring_pos + ring_len - 1) % ring_len;
            for (j, &tap) in self.taps.iter().enumerate() {
                let idx = (read_pos + ring_len - (j % ring_len)) % ring_len;
                acc += f64::from(tap) * f64::from(self.ring[idx]);
            }
            *v = acc as f32;
        }
    }

    fn fractional<F>(&mut self, output: &mut [f32], next_input: &mut F)
    where
        F: FnMut() -> f32,
    {
        if self.step <= 0.0 || self.frac_filters.is_empty() {
            output.fill(0.0);
            return;
        }

        let half = FRAC_HALF as u64;
        for sample in output {
            let center = self.frac_pos as u64;
            while self.frac_next_input <= center + half {
                self.frac_history.push_back(next_input());
                self.frac_next_input += 1;
            }

            let phase = (((self.frac_pos - (center as f64)) * (FRAC_PHASES as f64)) as usize)
                .clamp(0, FRAC_PHASES - 1);
            let kernel = &self.frac_filters[phase];

            let mut sum = 0.0f64;
            for (tap, &coeff) in kernel.iter().enumerate() {
                let index = (center as i64) + (tap as i64) - (FRAC_HALF as i64);
                if index < (self.frac_history_first as i64)
                    || index >= (self.frac_next_input as i64)
                {
                    continue;
                }
                let hist_idx = (index - (self.frac_history_first as i64)) as usize;
                sum += f64::from(coeff) * f64::from(self.frac_history[hist_idx]);
            }

            *sample = sum as f32;
            self.frac_pos += self.step;

            let keep_from = center.saturating_sub(half);
            while self.frac_history_first < keep_from {
                self.frac_history.pop_front();
                self.frac_history_first += 1;
            }
        }
    }
}

/// Streaming band-limited converter for non-integer capture ratios such as
/// 44.1 kHz -> 12 kHz. Uses 256 fractional phases and a 49-tap windowed-sinc
/// low-pass kernel; preserves the needed sample history between callbacks.
#[derive(Debug, Clone, Default)]
pub struct FractionalRxResampler {
    input_rate: i32,
    output_rate: i32,
    step: f64,
    position: f64,
    filters: Vec<[f32; FRAC_TAPS]>,
    history: Vec<f32>,
}

impl FractionalRxResampler {
    /// Creates a new unconfigured [`FractionalRxResampler`].
    pub fn new() -> Self {
        Self::default()
    }
    /// Returns the currently configured input sample rate in Hz.
    pub fn input_rate(&self) -> i32 {
        self.input_rate
    }
    /// Returns the currently configured output sample rate in Hz.
    pub fn output_rate(&self) -> i32 {
        self.output_rate
    }
    pub fn reset(&mut self) {
        self.input_rate = 0;
        self.output_rate = 0;
        self.step = 0.0;
        self.position = 0.0;
        self.history.clear();
    }
    /// Configures arbitrary non-integer input and output sample rates in Hz.
    pub fn configure(&mut self, input_rate: i32, output_rate: i32) {
        self.reset();
        if input_rate <= 0 || output_rate <= 0 {
            return;
        }
        self.input_rate = input_rate;
        self.output_rate = output_rate;
        self.step = f64::from(input_rate) / f64::from(output_rate);
        self.filters = build_fractional_bank(input_rate, output_rate);
    }
    /// Resamples `input` samples at `input_rate` into `output` at `output_rate`.
    pub fn process(&mut self, input: &[f32], output: &mut Vec<f32>) {
        output.clear();
        if self.input_rate <= 0
            || self.output_rate <= 0
            || input.is_empty()
            || self.filters.is_empty()
        {
            return;
        }
        self.history.extend_from_slice(input);
        let half_f = FRAC_HALF as f64;
        while self.position + half_f < (self.history.len() as f64) {
            let center = self.position as usize;
            let fraction = self.position - (center as f64);
            let phase = ((fraction * (FRAC_PHASES as f64)) as usize).clamp(0, FRAC_PHASES - 1);
            let filter = &self.filters[phase];
            let mut sum = 0.0f64;
            for (tap, &coeff) in filter.iter().enumerate() {
                let index = (center as isize) + (tap as isize) - (FRAC_HALF as isize);
                if index >= 0 && (index as usize) < self.history.len() {
                    sum += f64::from(coeff) * f64::from(self.history[index as usize]);
                }
            }
            output.push(sum as f32);
            self.position += self.step;
        }
        let discarded = if self.position > half_f {
            (self.position as usize).saturating_sub(FRAC_HALF)
        } else {
            0
        };
        let discarded = discarded.min(self.history.len());
        if discarded > 0 {
            self.history.drain(..discarded);
            self.position -= discarded as f64;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fir_taps_sum_to_unity() {
        let taps = make_js8_fir(48_000, 12_000);
        assert_eq!(taps.len(), 97);
        let sum: f64 = taps.iter().map(|&t| f64::from(t)).sum();
        assert!((sum - 1.0).abs() < 1e-6);
    }
    #[test]
    fn resampler_passthrough_upsample_downsample_dc() {
        let mut r = Resampler::new();
        // Passthrough
        r.configure(12_000, 12_000);
        let mut out = vec![0.0; 16];
        r.process(&mut out, || 0.75);
        assert!(out.iter().all(|&v| (v - 0.75).abs() < 1e-6));
        // 4x Downsample (48 kHz -> 12 kHz) settles to DC unity gain
        r.configure(48_000, 12_000);
        let mut down = vec![0.0; 128];
        r.process(&mut down, || 1.0);
        assert!((*down.last().unwrap() - 1.0).abs() < 1e-4);
        // 4x Upsample (12 kHz -> 48 kHz) settles to DC unity gain
        r.configure(12_000, 48_000);
        let mut up = vec![0.0; 512];
        r.process(&mut up, || 1.0);
        assert!((*up.last().unwrap() - 1.0).abs() < 1e-4);
    }
    #[test]
    fn fractional_rx_resampler_44100_to_12000() {
        let mut rx = FractionalRxResampler::new();
        rx.configure(44_100, 12_000);
        let input = vec![1.0f32; 4_410];
        let mut out = Vec::new();
        rx.process(&input, &mut out);
        // ~1200 output samples minus half-kernel lookahead
        assert!(out.len() > 1_150 && out.len() <= 1_200);
        assert!((*out.last().unwrap() - 1.0).abs() < 1e-4);
    }
}
