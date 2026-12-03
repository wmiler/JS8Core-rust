//! Port of: `src/decoder/coherent_costas.hpp` + `src/decoder/coherent_costas.cpp`
//! Coherent 3x7 Costas array correlation for weak-signal time/frequency acquisition.

use std::f64::consts::TAU;

use num_complex::{Complex32, Complex64};

use crate::decode_control::DecodeControl;
use crate::protocol::costas::CostasArray;

const PILOT_BLOCK_STRIDE: usize = 36;
const MAX_SAMPLES_PER_SYMBOL: usize = 128;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CoherentCostasScore {
    /// Complete blocks with nonzero, finite observed energy have a score in `[0, 1]`.
    pub blocks: [Option<f64>; 3],
    /// Second-best block coherence. One bright block cannot carry a hypothesis.
    pub support: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoherentCostasPeak {
    pub frame_start: i32,
    pub frequency_offset_hz: f64,
    pub support: f64,
}

/// Reusable phase-continuous baseband reference for a single submode. Only
/// phase within each known pilot block is constrained.
#[derive(Debug, Clone)]
pub struct CoherentCostasReference {
    samples_per_symbol: usize,
    conjugate_templates: [Vec<Complex64>; 3],
}

impl CoherentCostasReference {
    pub fn make(samples_per_symbol: usize, costas: &CostasArray) -> Option<Self> {
        if !(8..=MAX_SAMPLES_PER_SYMBOL).contains(&samples_per_symbol) {
            return None;
        }

        let mut conjugate_templates = [Vec::new(), Vec::new(), Vec::new()];
        for (block, waveform) in conjugate_templates.iter_mut().enumerate() {
            waveform.reserve(costas[block].len() * samples_per_symbol);
            let mut phase = Complex64::new(1.0, 0.0);

            for &tone in &costas[block] {
                if tone >= 8 {
                    return None;
                }
                let step = Complex64::from_polar(
                    1.0,
                    -TAU * f64::from(tone) / (samples_per_symbol as f64),
                );
                for _ in 0..samples_per_symbol {
                    waveform.push(phase);
                    phase *= step;
                }
            }
        }

        Some(Self {
            samples_per_symbol,
            conjugate_templates,
        })
    }

    /// `channel` is a contiguous view of observed samples (no padding). Its
    /// lowest tone is at 0 Hz. A positive trial offset matches a positively
    /// shifted signal. No score is returned unless at least two blocks are usable.
    pub fn score(
        &self,
        channel: &[Complex32],
        frame_start: i32,
        sample_rate_hz: f64,
        trial_offset_hz: f64,
    ) -> Option<CoherentCostasScore> {
        if !sample_rate_hz.is_finite()
            || sample_rate_hz <= 0.0
            || !trial_offset_hz.is_finite()
            || trial_offset_hz.abs() >= 0.5 * sample_rate_hz
        {
            return None;
        }

        let correction = Complex64::from_polar(1.0, -TAU * (trial_offset_hz / sample_rate_hz));
        let mut result = CoherentCostasScore::default();
        let mut powers = [0.0f64; 3];
        let mut usable = 0usize;

        for (block, waveform) in self.conjugate_templates.iter().enumerate() {
            let start = i64::from(frame_start)
                + (block as i64) * (PILOT_BLOCK_STRIDE as i64) * (self.samples_per_symbol as i64);
            if start < 0 || (start as usize) > channel.len() {
                continue;
            }
            let start_u = start as usize;
            if waveform.len() > channel.len() - start_u {
                continue;
            }

            let samples = &channel[start_u..start_u + waveform.len()];
            let mut sum = Complex64::new(0.0, 0.0);
            let mut rotation = Complex64::new(1.0, 0.0);
            let mut energy = 0.0f64;

            for (&sample, &tmpl) in samples.iter().zip(waveform.iter()) {
                let value = Complex64::new(f64::from(sample.re), f64::from(sample.im));
                energy += value.norm_sqr();
                sum += value * tmpl * rotation;
                rotation *= correction;
            }

            if !energy.is_finite() || energy <= 0.0 {
                continue;
            }

            let coherence = (sum.norm_sqr() / ((waveform.len() as f64) * energy)).clamp(0.0, 1.0);
            result.blocks[block] = Some(coherence);
            powers[usable] = coherence;
            usable += 1;
        }

        if usable < 2 {
            return None;
        }

        powers.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        result.support = powers.get(1).copied().unwrap_or(0.0);
        Some(result)
    }

    /// Fixed local grid around the seed and channel center. A denied or canceled
    /// search never returns a partial peak.
    pub fn search(
        &self,
        channel: &[Complex32],
        seed_start: i32,
        sample_rate_hz: f64,
        mut min_offset_hz: f64,
        mut max_offset_hz: f64,
        control: &DecodeControl,
    ) -> Option<CoherentCostasPeak> {
        if !sample_rate_hz.is_finite()
            || sample_rate_hz <= 0.0
            || !min_offset_hz.is_finite()
            || !max_offset_hz.is_finite()
            || min_offset_hz > max_offset_hz
        {
            return None;
        }

        let tone_hz = sample_rate_hz / (self.samples_per_symbol as f64);
        let radius_hz = tone_hz / 2.0;
        min_offset_hz = min_offset_hz.max(-radius_hz);
        max_offset_hz = max_offset_hz.min(radius_hz);
        if min_offset_hz > max_offset_hz {
            return None;
        }

        let step = ((self.samples_per_symbol as i32 + 7) / 8).clamp(1, 4);
        let timing_radius = (self.samples_per_symbol / 2) as i32;

        let at = |time: i64, hz: f64, best: &mut Option<CoherentCostasPeak>| -> bool {
            if !control.allow_optional() {
                return false;
            }
            if time < i64::from(i32::MIN)
                || time > i64::from(i32::MAX)
                || (time - i64::from(seed_start)).abs() > i64::from(timing_radius)
            {
                return true;
            }
            let start = time as i32;
            if let Some(evidence) = self.score(channel, start, sample_rate_hz, hz) {
                if best.is_none_or(|b| evidence.support > b.support) {
                    *best = Some(CoherentCostasPeak {
                        frame_start: start,
                        frequency_offset_hz: hz,
                        support: evidence.support,
                    });
                }
            }
            true
        };

        let mut best: Option<CoherentCostasPeak> = None;

        for t in -4..=4 {
            let delta = ((t as f64) * (f64::from(timing_radius) / 4.0)).round() as i64;
            for f in 0..=14 {
                let frac = (f as f64) / 14.0;
                let hz = min_offset_hz + (max_offset_hz - min_offset_hz) * frac;
                if !at(i64::from(seed_start) + delta, hz, &mut best) {
                    return None;
                }
            }
        }

        if let Some(center) = best {
            let step_hz = (max_offset_hz - min_offset_hz) / 56.0;
            for t in (1 - step)..step {
                for f in -2..=2 {
                    let hz = (center.frequency_offset_hz + f64::from(f) * step_hz)
                        .clamp(min_offset_hz, max_offset_hz);
                    if !at(i64::from(center.frame_start) + i64::from(t), hz, &mut best) {
                        return None;
                    }
                }
            }
        }

        if control.allow_optional() { best } else { None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::costas::{CostasType, costas};

    #[test]
    fn coherent_costas_detects_shifted_pilot_blocks() {
        let sps = 12usize;
        let sample_rate = 1000.0;
        let sync = costas(CostasType::Modified);
        let ref_obj = CoherentCostasReference::make(sps, sync).unwrap();

        // Synthesize 79 symbols with known Costas tones at blocks 0, 1, 2
        // shifted by +4.5 Hz, starting at sample offset 24
        let frame_start = 24usize;
        let offset_hz = 4.5f64;
        let total_samples = frame_start + 79 * sps + 24;
        let mut channel = vec![Complex32::new(0.0, 0.0); total_samples];

        for block in 0..3 {
            for (col, &tone) in sync[block].iter().enumerate() {
                let sym_start = frame_start + (block * 36 + col) * sps;
                for n in 0..sps {
                    let phase = TAU * f64::from(tone) * (n as f64) / (sps as f64);
                    channel[sym_start + n] = Complex32::from_polar(1.0, phase as f32);
                }
            }
        }

        // Apply frequency shift across the entire channel
        for (i, sample) in channel.iter_mut().enumerate() {
            let shift =
                Complex32::from_polar(1.0, (TAU * offset_hz * (i as f64) / sample_rate) as f32);
            *sample *= shift;
        }

        let ctrl = DecodeControl::new();
        let peak = ref_obj
            .search(&channel, 22, sample_rate, -20.0, 20.0, &ctrl)
            .expect("should find coherent Costas peak");

        assert_eq!(peak.frame_start, frame_start as i32);
        assert!((peak.frequency_offset_hz - offset_hz).abs() < 1.0);
        assert!(peak.support > 0.9);
    }
}
