//! Port of: `soft_likelihood.hpp` + `soft_likelihood.cpp` + `soft_likelihoods.hpp` + `soft_likelihoods.cpp`
//! Coherent and non-coherent 8-FSK soft-bit log-likelihood ratio (LLR) demapper with adaptive whitening.
//! Gated behind `#[cfg(feature = "soft-demapper")]` (mirrors `JS8CORE_SOFT_DEMAPPER`).

use std::f64::consts::{LN_2, PI};

use num_complex::{Complex32, Complex64};

use crate::decode_control::DecodeControl;
use crate::decoder::tables::{CHANNEL_SYMBOLS, CODE_LENGTH, DATA_SYMBOLS, SYNC_SYMBOLS, TONE_ROWS};
use crate::protocol::costas::CostasArray;

// ---------------------------------------------------------------------------
// Noncoherent exponential pilot demapper (`soft_likelihood.cpp`)
// ---------------------------------------------------------------------------

pub type ToneMagnitudes = [f32; TONE_ROWS];
pub type SymbolLlrs = [f32; 3];
pub type FrameToneMagnitudes = [[f32; CHANNEL_SYMBOLS]; TONE_ROWS];
pub type FrameLlrs = [f32; CODE_LENGTH];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PilotTone {
    pub magnitudes: ToneMagnitudes,
    pub active_tone: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoftToneModel {
    /// `N = E[|Z|^2]` for a noise-only complex bin.
    pub noise_energy: f64,
    /// `S / (S + N)`, with `S` the active tone's excess energy.
    pub signal_fraction: f64,
}

const MIN_PILOTS: usize = 14;
const MAX_PILOTS: usize = SYNC_SYMBOLS;
const MAX_LLR: f64 = 12.0;

#[inline]
fn energy(magnitude: f32) -> f64 {
    if !magnitude.is_finite() || magnitude < 0.0 {
        f64::NAN
    } else {
        let m = f64::from(magnitude);
        m * m
    }
}

fn median_slice(values: &mut [f64]) -> f64 {
    let mid = values.len() / 2;
    values.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    let upper = values[mid];
    if values.len() % 2 != 0 {
        upper
    } else {
        let lower = values[..mid]
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        0.5 * (upper + lower)
    }
}

pub fn estimate_soft_tone_model(pilots: &[PilotTone]) -> Option<SoftToneModel> {
    if !(MIN_PILOTS..=MAX_PILOTS).contains(&pilots.len()) {
        return None;
    }

    let mut active = [0.0f64; MAX_PILOTS];
    let mut inactive = [0.0f64; MAX_PILOTS * 7];
    let mut on = 0usize;
    let mut off = 0usize;

    for pilot in pilots {
        if pilot.active_tone >= pilot.magnitudes.len() {
            return None;
        }
        for (tone, &mag) in pilot.magnitudes.iter().enumerate() {
            let e = energy(mag);
            if !e.is_finite() {
                return None;
            }
            if tone == pilot.active_tone {
                active[on] = e;
                on += 1;
            } else {
                inactive[off] = e;
                off += 1;
            }
        }
    }

    let noise = median_slice(&mut inactive[..off]) / LN_2;
    let total = median_slice(&mut active[..on]) / LN_2;
    if !(noise > 0.0 && total > noise) {
        return None;
    }

    Some(SoftToneModel {
        noise_energy: noise,
        signal_fraction: (total - noise) / total,
    })
}

pub fn soft_symbol_llrs(magnitudes: &ToneMagnitudes, model: &SoftToneModel) -> Option<SymbolLlrs> {
    if !model.noise_energy.is_finite()
        || model.noise_energy <= 0.0
        || !(0.0..=1.0).contains(&model.signal_fraction)
    {
        return None;
    }

    let mut scores = [0.0f64; 8];
    for (tone, score) in scores.iter_mut().enumerate() {
        let s = (energy(magnitudes[tone]) * model.signal_fraction) / model.noise_energy;
        if !s.is_finite() {
            return None;
        }
        *score = s;
    }

    let mut llrs = [0.0f32; 3];
    for (bit, out) in llrs.iter_mut().enumerate() {
        let mask = 4usize >> bit;
        let mut peak = [f64::NEG_INFINITY; 2];
        for (tone, &sc) in scores.iter().enumerate() {
            let idx = usize::from((tone & mask) != 0);
            peak[idx] = peak[idx].max(sc);
        }

        let mut sum = [0.0f64; 2];
        for (tone, &sc) in scores.iter().enumerate() {
            let idx = usize::from((tone & mask) != 0);
            sum[idx] += (sc - peak[idx]).exp();
        }

        let llr = (peak.get(1).copied().unwrap_or(0.0) - peak.first().copied().unwrap_or(0.0))
            + (sum.get(1).copied().unwrap_or(1.0).ln() - sum.first().copied().unwrap_or(1.0).ln());
        *out = llr.clamp(-MAX_LLR, MAX_LLR) as f32;
    }

    Some(llrs)
}

pub fn soft_frame_llrs(
    magnitudes: &FrameToneMagnitudes,
    costas: &CostasArray,
    frame_start: i32,
    samples_per_symbol: i32,
    available_samples: i32,
) -> Option<FrameLlrs> {
    if samples_per_symbol <= 0 || available_samples <= 0 {
        return None;
    }

    const BLOCK_SIZE: usize = 7;
    const BLOCK_STRIDE: usize = BLOCK_SIZE + DATA_SYMBOLS / 2;

    let sps_i64 = i64::from(samples_per_symbol);
    let avail_i64 = i64::from(available_samples);
    let frame_start_i64 = i64::from(frame_start);

    let complete = |symbol: usize| -> bool {
        let start = frame_start_i64 + (symbol as i64) * sps_i64;
        start >= 0 && start + sps_i64 <= avail_i64
    };

    let read_tones = |symbol: usize| -> ToneMagnitudes {
        let mut tones = [0.0f32; TONE_ROWS];
        for (tone, out) in tones.iter_mut().enumerate() {
            *out = magnitudes[tone][symbol];
        }
        tones
    };

    let mut pilots = [PilotTone {
        magnitudes: [0.0; TONE_ROWS],
        active_tone: 0,
    }; MAX_PILOTS];
    let mut pilot_count = 0usize;

    for (block, row) in costas.iter().enumerate() {
        for (column, &tone) in row.iter().enumerate() {
            let symbol = block * BLOCK_STRIDE + column;
            if complete(symbol) {
                pilots[pilot_count] = PilotTone {
                    magnitudes: read_tones(symbol),
                    active_tone: usize::from(tone),
                };
                pilot_count += 1;
            }
        }
    }

    let model = estimate_soft_tone_model(&pilots[..pilot_count])?;

    let mut llrs = [0.0f32; CODE_LENGTH];
    let mut bit = 0usize;
    for symbol in 0..CHANNEL_SYMBOLS {
        if symbol % BLOCK_STRIDE < BLOCK_SIZE {
            continue;
        }
        if complete(symbol) {
            let result = soft_symbol_llrs(&read_tones(symbol), &model)?;
            llrs[bit..bit + 3].copy_from_slice(&result);
        }
        bit += 3;
    }

    Some(llrs)
}

// ---------------------------------------------------------------------------
// Coherent, Rician & Adaptive-Whitening Likelihoods (`soft_likelihoods.cpp`)
// ---------------------------------------------------------------------------

pub type ToneObservations = [[Complex32; 8]; 79];
pub type BitLikelihoods = [f32; 174];

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DisturbanceModel {
    /// `E[|complex noise|^2]`, not per-quadrature variance.
    pub variance: [f64; 8],
    pub amplitude: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PilotChannel {
    pub gain: Complex64,
    pub radians_per_symbol: f64,
    pub radians_per_tone: f64,
    pub validation_error: f64,
    /// Quadratic contribution at `+/- 39` symbols from the frame midpoint.
    pub edge_phase_radians: f64,
}

impl Default for PilotChannel {
    fn default() -> Self {
        Self {
            gain: Complex64::new(0.0, 0.0),
            radians_per_symbol: 0.0,
            radians_per_tone: 0.0,
            validation_error: 1.0,
            edge_phase_radians: 0.0,
        }
    }
}

#[inline]
fn allowed(control: Option<&DecodeControl>) -> bool {
    control.is_none_or(|c| c.allow_optional())
}

#[inline]
fn finite_c32(z: Complex32) -> bool {
    z.re.is_finite() && z.im.is_finite()
}

#[inline]
fn norm_c32(z: Complex32) -> f64 {
    let re = f64::from(z.re);
    let im = f64::from(z.im);
    re * re + im * im
}

fn nth_median(values: &mut [f64]) -> f64 {
    let mid = values.len() / 2;
    values.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    values[mid]
}

fn valid_disturbance(model: &DisturbanceModel) -> bool {
    model.amplitude.is_finite()
        && model.amplitude > 0.0
        && model
            .variance
            .iter()
            .all(|&v| v.is_finite() && v > f64::MIN_POSITIVE)
}

fn log_i0(x: f64) -> f64 {
    if x < 20.0 {
        let mut term = 1.0f64;
        let mut sum = 1.0f64;
        for n in 1..64 {
            let nf = f64::from(n);
            term *= (x * x / 4.0) / (nf * nf);
            sum += term;
            if term < sum * 1e-15 {
                break;
            }
        }
        return sum.ln();
    }
    let inv = 1.0 / x;
    x - 0.5 * (2.0 * PI * x).ln()
        + (1.0 + inv / 8.0 + 9.0 * inv * inv / 128.0 + 225.0 * inv * inv * inv / 3072.0).ln()
}

fn log_sum(scores: &[f64; 8], mask: usize, set: bool) -> f64 {
    let mut largest = f64::NEG_INFINITY;
    for (k, &sc) in scores.iter().enumerate() {
        if ((k & mask) != 0) == set {
            largest = largest.max(sc);
        }
    }
    let mut sum = 0.0f64;
    for (k, &sc) in scores.iter().enumerate() {
        if ((k & mask) != 0) == set {
            sum += (sc - largest).exp();
        }
    }
    largest + sum.ln()
}

#[inline]
fn channel_phase(channel: &PilotChannel, time: f64, tone: f64) -> f64 {
    let normalized = time / 39.0;
    channel.radians_per_symbol * time
        + channel.radians_per_tone * tone
        + channel.edge_phase_radians * normalized * normalized
}

#[derive(Clone, Copy)]
struct PilotPoint {
    s: usize,
    k: usize,
    z: Complex64,
    w: f64,
}

fn prediction_error(channel: &PilotChannel, held: &[PilotPoint], block_limit: f64) -> Option<f64> {
    let mut residual = 0.0f64;
    let mut observed = 0.0f64;
    let mut block_error = [0.0f64; 3];
    let mut block_energy = [0.0f64; 3];

    for p in held {
        let angle = channel_phase(channel, (p.s as f64) - 39.0, (p.k as f64) - 3.5);
        let mean = channel.gain * Complex64::from_polar(1.0, angle);
        let e = p.w * (p.z - mean).norm_sqr();
        let power = p.w * p.z.norm_sqr();
        residual += e;
        observed += power;
        block_error[p.s / 36] += e;
        block_energy[p.s / 36] += power;
    }
    if !observed.is_finite() || !residual.is_finite() || observed <= 0.0 {
        return None;
    }
    for b in 0..3 {
        if block_energy[b] <= 0.0 || block_error[b] > block_limit * block_energy[b] {
            return None;
        }
    }
    Some(residual / observed)
}
fn append_symbol(result: &mut BitLikelihoods, data: usize, scores: &[f64; 8]) {
    for bit in 0..3 {
        let mask = 1usize << (2 - bit);
        let diff = log_sum(scores, mask, true) - log_sum(scores, mask, false);
        result[3 * data + bit] = diff.clamp(-20.0, 20.0) as f32;
    }
}
pub fn estimate_disturbance(
    observations: &ToneObservations,
    costas: &CostasArray,
    whiten: bool,
    control: Option<&DecodeControl>,
) -> Option<DisturbanceModel> {
    if !allowed(control) {
        return None;
    }
    let mut model = DisturbanceModel::default();
    let mut powers = Vec::with_capacity(79);
    for k in 0..8 {
        powers.clear();
        for s in 0..79 {
            let z = observations[s][k];
            if !finite_c32(z) {
                return None;
            }
            if s % 36 < 7 && usize::from(costas[s / 36][s % 36]) == k {
                continue;
            }
            powers.push(norm_c32(z));
        }
        model.variance[k] = nth_median(&mut powers) / LN_2;
    }
    let mut var_copy = model.variance;
    let pooled = nth_median(&mut var_copy);
    if !pooled.is_finite() || pooled <= f64::MIN_POSITIVE {
        return None;
    }
    for v in &mut model.variance {
        *v = if whiten {
            (0.85 * *v + 0.15 * pooled).clamp(0.25 * pooled, 64.0 * pooled)
        } else {
            pooled
        };
    }
    let mut signal = Vec::with_capacity(21);
    for (b, row) in costas.iter().enumerate() {
        for (j, &tone) in row.iter().enumerate() {
            let k = usize::from(tone);
            let pwr = norm_c32(observations[36 * b + j][k]);
            signal.push((pwr - model.variance[k]).max(0.0));
        }
    }
    model.amplitude = nth_median(&mut signal).sqrt();
    if !valid_disturbance(&model) || !allowed(control) {
        return None;
    }
    Some(model)
}
pub fn estimate_pilot_channel(
    observations: &ToneObservations,
    costas: &CostasArray,
    noise: &DisturbanceModel,
    control: Option<&DecodeControl>,
) -> Option<PilotChannel> {
    if !valid_disturbance(noise) || !allowed(control) {
        return None;
    }
    let mut train = Vec::with_capacity(12);
    let mut held = Vec::with_capacity(9);
    for (b, row) in costas.iter().enumerate() {
        for (j, &tone) in row.iter().enumerate() {
            let s = b * 36 + j;
            let k = usize::from(tone);
            let z32 = observations[s][k];
            if !finite_c32(z32) {
                return None;
            }
            let pt = PilotPoint {
                s,
                k,
                z: Complex64::new(f64::from(z32.re), f64::from(z32.im)),
                w: 1.0 / noise.variance[k],
            };
            if j % 2 != 0 {
                held.push(pt);
            } else {
                train.push(pt);
            }
        }
    }
    let mut energy = 0.0f64;
    let mut weight = 0.0f64;
    for p in &train {
        energy += p.w * p.z.norm_sqr();
        weight += p.w;
    }
    if !energy.is_finite() || !weight.is_finite() || energy <= 0.0 || weight <= 0.0 {
        return None;
    }
    let fit = |omega: f64, beta: f64| -> Complex64 {
        let mut sum = Complex64::new(0.0, 0.0);
        for p in &train {
            let angle = -omega * ((p.s as f64) - 39.0) - beta * ((p.k as f64) - 3.5);
            sum += p.w * p.z * Complex64::from_polar(1.0, angle);
        }
        sum / weight
    };
    let mut best = -1.0f64;
    let mut omega = 0.0f64;
    let mut beta = 0.0f64;
    for f in -16..=16 {
        if !allowed(control) {
            return None;
        }
        for t in -16..=16 {
            let w = f64::from(f) * 0.005;
            let v = f64::from(t) * 0.1;
            let score = fit(w, v).norm_sqr();
            if score > best {
                best = score;
                omega = w;
                beta = v;
            }
        }
    }
    let coarse_omega = omega;
    let coarse_beta = beta;
    for f in -5..=5 {
        if !allowed(control) {
            return None;
        }
        for t in -5..=5 {
            let w = coarse_omega + f64::from(f) * 0.0005;
            let v = coarse_beta + f64::from(t) * 0.01;
            let score = fit(w, v).norm_sqr();
            if score > best {
                best = score;
                omega = w;
                beta = v;
            }
        }
    }
    if omega.abs() >= 0.078 || beta.abs() >= 1.58 || best * weight < 0.5 * energy {
        return None;
    }
    for f in -16..=16 {
        if !allowed(control) {
            return None;
        }
        let wf = f64::from(f) * 0.005;
        if (wf - omega).abs() < 0.04 {
            continue;
        }
        for t in -16..=16 {
            if fit(wf, f64::from(t) * 0.1).norm_sqr() > 0.85 * best {
                return None;
            }
        }
    }
    let mut result = PilotChannel {
        gain: fit(omega, beta),
        radians_per_symbol: omega,
        radians_per_tone: beta,
        validation_error: 0.0,
        edge_phase_radians: 0.0,
    };
    let error = prediction_error(&result, &held, 0.65)?;
    if error > 0.45 {
        return None;
    }
    result.validation_error = error;
    if !allowed(control) {
        return None;
    }
    Some(result)
}
pub fn estimate_quadratic_channel(
    observations: &ToneObservations,
    costas: &CostasArray,
    noise: &DisturbanceModel,
    control: Option<&DecodeControl>,
) -> Option<PilotChannel> {
    if !valid_disturbance(noise) || !allowed(control) {
        return None;
    }
    let dummy = PilotPoint {
        s: 0,
        k: 0,
        z: Complex64::new(0.0, 0.0),
        w: 0.0,
    };
    let mut train = [dummy; 12];
    let mut held = [dummy; 9];
    let mut weight = 0.0f64;
    let mut energy = 0.0f64;
    for (b, row) in costas.iter().enumerate() {
        for (j, &tone) in row.iter().enumerate() {
            let s = 36 * b + j;
            let k = usize::from(tone);
            let z32 = observations[s][k];
            if k >= 8 || !finite_c32(z32) {
                return None;
            }
            let point = PilotPoint {
                s,
                k,
                z: Complex64::new(f64::from(z32.re), f64::from(z32.im)),
                w: 1.0 / noise.variance[k],
            };
            if j % 2 != 0 {
                held[3 * b + j / 2] = point;
            } else {
                train[4 * b + j / 2] = point;
                weight += point.w;
                energy += point.w * point.z.norm_sqr();
            }
        }
    }
    if !(energy > 0.0 && weight > 0.0) || !energy.is_finite() || !weight.is_finite() {
        return None;
    }
    const RATE_STEPS: usize = 12;
    const TIMING_STEPS: usize = 8;
    const DRIFT_STEPS: usize = 8;
    const RATE_SPACING: f64 = 0.01;
    const TIMING_SPACING: f64 = 0.2;
    const DRIFT_SPACING: f64 = 0.4;
    const RATE_LEN: usize = 2 * RATE_STEPS + 1;
    const TIMING_LEN: usize = 2 * TIMING_STEPS + 1;
    const DRIFT_LEN: usize = 2 * DRIFT_STEPS + 1;
    type Rotation = [Complex64; 12];
    let mut rate_rotation = [[Complex64::new(0.0, 0.0); 12]; RATE_LEN];
    let mut timing_rotation = [[Complex64::new(0.0, 0.0); 12]; TIMING_LEN];
    for (i, pt) in train.iter().enumerate() {
        for r in -(RATE_STEPS as i32)..=(RATE_STEPS as i32) {
            let r_idx = (r + RATE_STEPS as i32) as usize;
            rate_rotation[r_idx][i] =
                Complex64::from_polar(1.0, -f64::from(r) * RATE_SPACING * ((pt.s as f64) - 39.0));
        }
        for t in -(TIMING_STEPS as i32)..=(TIMING_STEPS as i32) {
            let t_idx = (t + TIMING_STEPS as i32) as usize;
            timing_rotation[t_idx][i] =
                Complex64::from_polar(1.0, -f64::from(t) * TIMING_SPACING * ((pt.k as f64) - 3.5));
        }
    }
    #[derive(Clone, Copy, Default)]
    struct Fit {
        channel: PilotChannel,
        power: f64,
    }
    let mut best = Fit::default();
    let mut affine = Fit::default();
    let mut grid = vec![[[0.0f64; TIMING_LEN]; RATE_LEN]; DRIFT_LEN];
    for d in -(DRIFT_STEPS as i32)..=(DRIFT_STEPS as i32) {
        if !allowed(control) {
            return None;
        }
        let d_idx = (d + DRIFT_STEPS as i32) as usize;
        let curvature = f64::from(d) * DRIFT_SPACING;
        let mut weighted: Rotation = [Complex64::new(0.0, 0.0); 12];
        for (i, pt) in train.iter().enumerate() {
            let x = ((pt.s as f64) - 39.0) / 39.0;
            weighted[i] = pt.w * pt.z * Complex64::from_polar(1.0, -curvature * x * x) / weight;
        }
        for r in -(RATE_STEPS as i32)..=(RATE_STEPS as i32) {
            let r_idx = (r + RATE_STEPS as i32) as usize;
            let mut combined: Rotation = [Complex64::new(0.0, 0.0); 12];
            for i in 0..12 {
                combined[i] = weighted[i] * rate_rotation[r_idx][i];
            }
            for t in -(TIMING_STEPS as i32)..=(TIMING_STEPS as i32) {
                let t_idx = (t + TIMING_STEPS as i32) as usize;
                let mut gain = Complex64::new(0.0, 0.0);
                for i in 0..12 {
                    gain += combined[i] * timing_rotation[t_idx][i];
                }
                let power = gain.norm_sqr();
                grid[d_idx][r_idx][t_idx] = power;
                if power > best.power {
                    best = Fit {
                        channel: PilotChannel {
                            gain,
                            radians_per_symbol: f64::from(r) * RATE_SPACING,
                            radians_per_tone: f64::from(t) * TIMING_SPACING,
                            validation_error: 0.0,
                            edge_phase_radians: curvature,
                        },
                        power,
                    };
                }
                if d == 0 && power > affine.power {
                    affine = Fit {
                        channel: PilotChannel {
                            gain,
                            radians_per_symbol: f64::from(r) * RATE_SPACING,
                            radians_per_tone: f64::from(t) * TIMING_SPACING,
                            validation_error: 0.0,
                            edge_phase_radians: 0.0,
                        },
                        power,
                    };
                }
            }
        }
    }
    let refine = |fit: &mut Fit, drift: bool| {
        let d_lim: i32 = i32::from(drift);
        for scale in [0.5, 0.25, 0.125, 0.0625] {
            if !allowed(control) {
                return;
            }
            let center = fit.channel;
            for d in -d_lim..=d_lim {
                for r in -1..=1 {
                    for t in -1..=1 {
                        let mut trial = center;
                        trial.radians_per_symbol += scale * f64::from(r) * RATE_SPACING;
                        trial.radians_per_tone += scale * f64::from(t) * TIMING_SPACING;
                        trial.edge_phase_radians += scale * f64::from(d) * DRIFT_SPACING;
                        let mut gain = Complex64::new(0.0, 0.0);
                        for p in &train {
                            let angle =
                                -channel_phase(&trial, (p.s as f64) - 39.0, (p.k as f64) - 3.5);
                            gain += p.w * p.z * Complex64::from_polar(1.0, angle);
                        }
                        trial.gain = gain / weight;
                        let power = trial.gain.norm_sqr();
                        if power > fit.power {
                            *fit = Fit {
                                channel: trial,
                                power,
                            };
                        }
                    }
                }
            }
        }
    };
    refine(&mut best, true);
    let mut result = best.channel;
    if !allowed(control)
        || result.edge_phase_radians.abs() < 0.35
        || result.edge_phase_radians.abs() >= 3.15
        || result.radians_per_tone.abs() >= 1.58
        || result.radians_per_symbol.abs() >= 0.115
        || result.radians_per_symbol.abs() + 2.0 * result.edge_phase_radians.abs() / 39.0 >= 0.22
        || best.power * weight < 0.6 * energy
    {
        return None;
    }
    for d in -(DRIFT_STEPS as i32)..=(DRIFT_STEPS as i32) {
        if !allowed(control) {
            return None;
        }
        let d_idx = (d + DRIFT_STEPS as i32) as usize;
        for r in -(RATE_STEPS as i32)..=(RATE_STEPS as i32) {
            let r_idx = (r + RATE_STEPS as i32) as usize;
            let timings = &grid[d_idx][r_idx];
            let separated_carrier =
                (f64::from(d) * DRIFT_SPACING - result.edge_phase_radians).abs() >= 1.8
                    || (f64::from(r) * RATE_SPACING - result.radians_per_symbol).abs() >= 0.055;
            for t in -(TIMING_STEPS as i32)..=(TIMING_STEPS as i32) {
                let t_idx = (t + TIMING_STEPS as i32) as usize;
                let separated_timing =
                    (f64::from(t) * TIMING_SPACING - result.radians_per_tone).abs() >= 0.9;
                if (separated_carrier || separated_timing) && timings[t_idx] > 0.94 * best.power {
                    return None;
                }
            }
        }
    }
    refine(&mut affine, false);
    let error = prediction_error(&result, &held, 0.45)?;
    let affine_error = prediction_error(&affine.channel, &held, f64::INFINITY)?;
    if !allowed(control)
        || error > 0.28
        || affine_error - error < 0.04
        || error > 0.85 * affine_error
        || best.power < 1.025 * affine.power
    {
        return None;
    }
    result.validation_error = error;
    Some(result)
}
pub fn make_soft_likelihoods(
    observations: &ToneObservations,
    noise: &DisturbanceModel,
    channel: Option<&PilotChannel>,
    control: Option<&DecodeControl>,
) -> Option<BitLikelihoods> {
    if !valid_disturbance(noise) {
        return None;
    }
    for symbol in observations {
        for &z in symbol {
            if !finite_c32(z) {
                return None;
            }
        }
    }
    if let Some(ch) = channel {
        if !ch.gain.re.is_finite()
            || !ch.gain.im.is_finite()
            || !ch.radians_per_symbol.is_finite()
            || !ch.radians_per_tone.is_finite()
            || !ch.edge_phase_radians.is_finite()
            || !ch.validation_error.is_finite()
            || !(0.0..=0.45).contains(&ch.validation_error)
        {
            return None;
        }
    }
    let mut result = [0.0f32; 174];
    let mut data = 0usize;
    for (s, obs) in observations.iter().enumerate() {
        if !allowed(control) {
            return None;
        }
        if s % 36 < 7 {
            continue;
        }
        let mut scores = [0.0f64; 8];
        for (k, score) in scores.iter_mut().enumerate() {
            let z32 = obs[k];
            if !finite_c32(z32) {
                return None;
            }
            let z = Complex64::new(f64::from(z32.re), f64::from(z32.im));
            let variance = noise.variance[k];
            let sc = if let Some(ch) = channel {
                let angle = channel_phase(ch, (s as f64) - 39.0, (k as f64) - 3.5);
                let mean = ch.gain * Complex64::from_polar(1.0, angle);
                let mean_norm = mean.norm_sqr();
                (2.0 * (z * mean.conj()).re - mean_norm)
                    / (variance + ch.validation_error * mean_norm)
            } else {
                let a = noise.amplitude;
                log_i0(2.0 * a * z.norm() / variance) - (a * a) / variance
            };
            if !sc.is_finite() {
                return None;
            }
            *score = sc;
        }
        append_symbol(&mut result, data, &scores);
        data += 1;
    }
    if !allowed(control) {
        return None;
    }
    Some(result)
}
pub fn make_adaptive_likelihoods(
    observations: &ToneObservations,
    costas: &CostasArray,
    noise: &DisturbanceModel,
    control: Option<&DecodeControl>,
) -> Option<BitLikelihoods> {
    if !valid_disturbance(noise) || !allowed(control) {
        return None;
    }
    const PILOT_MEDIAN: f64 = 1.0 / 7.0 + 1.0 / 6.0 + 1.0 / 5.0 + 1.0 / 4.0;
    const DATA_MEDIAN: f64 = 1.0 / 8.0 + 1.0 / 7.0 + 1.0 / 6.0 + 1.0 / 5.0;
    let mut local = [0.0f64; 79];
    for (s, obs) in observations.iter().enumerate() {
        if !allowed(control) {
            return None;
        }
        let mut ratios = [0.0f64; 8];
        let pilot = if s % 36 < 7 {
            i32::from(costas[s / 36][s % 36])
        } else {
            -1
        };
        let mut used = 0usize;
        for (k, &z) in obs.iter().enumerate() {
            if !finite_c32(z) {
                return None;
            }
            if (k as i32) != pilot {
                ratios[used] = norm_c32(z) / noise.variance[k];
                used += 1;
            }
        }
        ratios[..used].select_nth_unstable_by(3, |a, b| a.total_cmp(b));
        let fourth = ratios.get(3).copied().unwrap_or(0.0);
        local[s] = fourth
            / if pilot >= 0 {
                PILOT_MEDIAN
            } else {
                DATA_MEDIAN
            };
    }
    let mut local_copy = local;
    let reference = nth_median(&mut local_copy);
    if !reference.is_finite() || reference <= 0.0 {
        return None;
    }
    let min_tone = noise.variance.iter().copied().fold(f64::INFINITY, f64::min);
    let max_tone = noise
        .variance
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let mut has_burst = false;
    for (s, loc) in local.iter_mut().enumerate() {
        let excess = (*loc / reference - 2.0).max(0.0);
        *loc = 1.0 + (0.75 * excess).min(31.0);
        if s % 36 >= 7 && *loc >= 2.0 {
            has_burst = true;
        }
    }
    if !has_burst && max_tone < 2.5 * min_tone {
        return None;
    }
    let signal = noise.amplitude * noise.amplitude;
    let mut result = [0.0f32; 174];
    let mut data = 0usize;
    for (s, obs) in observations.iter().enumerate() {
        if s % 36 < 7 {
            continue;
        }
        if !allowed(control) {
            return None;
        }
        let mut scores = [0.0f64; 8];
        for (k, score) in scores.iter_mut().enumerate() {
            let variance = noise.variance[k] * local[s];
            let power = norm_c32(obs[k]);
            let sc =
                (power / variance) * (signal / (signal + variance)) - (signal / variance).ln_1p();
            if !sc.is_finite() {
                return None;
            }
            *score = sc;
        }
        append_symbol(&mut result, data, &scores);
        data += 1;
    }
    if !allowed(control) {
        return None;
    }
    Some(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::costas::{CostasType, costas};
    #[test]
    fn noncoherent_soft_demapper_produces_confident_llrs() {
        let sync = costas(CostasType::Modified);
        let mut mags = [[1.0f32; CHANNEL_SYMBOLS]; TONE_ROWS];
        // Set strong pilot tones (amplitude 10 vs noise 1)
        for block in 0..3 {
            for col in 0..7 {
                let sym = block * 36 + col;
                let tone = usize::from(sync[block][col]);
                mags[tone][sym] = 10.0;
            }
        }
        // First data symbol (index 7) set to tone 7 (bits 1, 1, 1)
        mags[7][7] = 10.0;
        let llrs = soft_frame_llrs(&mags, sync, 0, 12, 79 * 12).expect("soft frame LLRs");
        assert!(llrs.first().copied().unwrap() > 5.0);
        assert!(llrs.get(1).copied().unwrap() > 5.0);
        assert!(llrs.get(2).copied().unwrap() > 5.0);
    }
    #[test]
    fn coherent_and_rician_soft_likelihoods_match_pilot_phase() {
        let sync = costas(CostasType::Modified);
        let mut obs: ToneObservations = [[Complex32::new(0.2, -0.1); 8]; 79];
        for block in 0..3 {
            for col in 0..7 {
                let sym = block * 36 + col;
                let k = usize::from(sync[block][col]);
                obs[sym][k] = Complex32::new(8.0, 0.0);
            }
        }
        // Data symbol 0 (channel symbol 7) on tone 5 (binary 101)
        obs[7][5] = Complex32::new(8.0, 0.0);
        let noise = estimate_disturbance(&obs, sync, false, None).expect("disturbance model");
        let channel = estimate_pilot_channel(&obs, sync, &noise, None).expect("pilot channel");
        let llrs =
            make_soft_likelihoods(&obs, &noise, Some(&channel), None).expect("soft likelihoods");
        assert!(llrs.first().copied().unwrap() > 5.0); // bit 0 == 1
        assert!(llrs.get(1).copied().unwrap() < -5.0); // bit 1 == 0
        assert!(llrs.get(2).copied().unwrap() > 5.0); // bit 2 == 1
    }
}
