//! Port of: `include/js8core/decoder.hpp` + `src/decoder/legacy_decoder.cpp`
//! Top-level JS8 frame encoder (`legacy_encode`) and multi-pass weak-signal passband decoder (`decode_with_control`).

use std::cell::RefCell;
use std::f32::consts::PI;
use std::f64::consts::PI as F64_PI;
use std::sync::Arc;

use nalgebra::{Matrix6, Vector6};
use num_complex::Complex32;
use realfft::{RealFftPlanner, RealToComplex};
use rustfft::{Fft, FftPlanner};

use crate::decode_control::DecodeControl;
use crate::decoder::adaptive_sic::{
    fixed_cancellation_sufficient, improves_cancellation, propose_adaptive_cancellation,
};
use crate::decoder::aided_redemodulation::redemodulate_near_miss;
use crate::decoder::coherent_costas::{CoherentCostasPeak, CoherentCostasReference};
use crate::decoder::decode_quality::hard_errors_acceptable;
use crate::decoder::frame_history::{Frame, FrameMap, ReportedFrame, different_frame_near};
use crate::decoder::ldpc::{
    BpNearMiss, belief_propagation, crc_ok, crc12, decode_message, ordered_statistics_decode,
    parity_bit, refine_reliabilities, word_for,
};
use crate::decoder::symbol_tracking::{estimate_pilot_tracking, extract_tracked_symbols};
use crate::decoder::tables::{
    BASELINE_SAMPLE_PERCENT, CHANNEL_SYMBOLS, CODE_LENGTH, COMPLEX_CAPACITY, DATA_SYMBOLS,
    FILTER_LENGTH, FRAME_CHARACTERS, FREQ_SEARCH_STEPS, MAX_CANDIDATES, MIN_SYNC, ModeProfile,
    OVERSAMPLE, PAYLOAD_BITS, PROFILE_A, PROFILE_B, PROFILE_C, PROFILE_E, PROFILE_I,
    STEPS_PER_SYMBOL, SYNC_SYMBOLS, TAU, TONE_ROWS,
};
use crate::decoder::tracked_reference::{
    TrackedTrajectory, cancel_tracked_reference, make_tracked_reference,
};
use crate::decoder_state::{DecodeState, K_JS8_NTMAX, K_JS8_RX_SAMPLE_RATE};
use crate::events::{
    DecodeFinished, DecodeStarted, Decoded, EventVariant, SyncReading, SyncStart, SyncState,
};
use crate::protocol::costas::{CostasArray, costas};
use crate::protocol::varicode;
use crate::types::SymbolTracking;

#[cfg(feature = "soft-demapper")]
use crate::decoder::soft_likelihoods::{
    DisturbanceModel, PilotChannel, ToneObservations, estimate_disturbance, estimate_pilot_channel,
    estimate_quadratic_channel, make_adaptive_likelihoods, make_soft_likelihoods, soft_frame_llrs,
};

const DEEP_SYNC_SEED_LIMIT: usize = 8;
const DEEP_SYNC_DECODE_LIMIT: usize = 3;
const DEEP_SYNC_SEED_FLOOR: f32 = 1.0;
const DEEP_SYNC_SUPPORT: f64 = 0.16;

const OSD_ORDER: i32 = 2;
const REFINE_ROUNDS: i32 = 3;
const REFINE_FEEDBACK: f32 = 0.6;
const OSD_MIN_SYNC_MATCHES: i32 = 9;
const OSD_MAX_DISCREPANCY: f32 = 0.065;
const OSD_MIN_RUNNER_UP_GAP: f32 = 0.0025;

#[derive(Debug, Clone, Copy)]
struct RetryBudget {
    rescue: i32,
    redemodulation: i32,
    whitening: i32,
    quadratic: i32,
}

fn frame_readable(candidate: &Frame) -> bool {
    let frame = &candidate.text;
    if (candidate.frame_type & 4) != 0 {
        return varicode::unpack_fast_data_message(frame).is_some();
    }
    if varicode::unpack_data_message(frame).is_some() {
        return true;
    }
    if let Some(hb) = varicode::unpack_heartbeat_message(frame) {
        if hb.parts.len() >= 2 {
            return true;
        }
    }
    if let Some(comp) = varicode::unpack_compound_message(frame) {
        if comp.parts.len() >= 2 {
            return true;
        }
    }
    varicode::unpack_directed_message(frame).is_some()
}

/// Kahan-compensated accumulator for Nuttall window precision.
#[derive(Clone, Copy)]
struct Accumulator {
    value: f32,
    correction: f32,
}

impl Accumulator {
    #[inline]
    const fn new(initial: f32) -> Self {
        Self {
            value: initial,
            correction: 0.0,
        }
    }

    #[inline]
    fn add(&mut self, term: f32) {
        let adjusted = term - self.correction;
        let next = self.value + adjusted;
        self.correction = (next - self.value) - adjusted;
        self.value = next;
    }

    #[inline]
    const fn get(self) -> f32 {
        self.value
    }
}

#[derive(Debug, Clone, Copy)]
struct Candidate {
    frequency: f32,
    offset: f32,
    score: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CandidateSearch {
    Ordinary,
    Tracking,
    Deep,
}

#[derive(Default)]
struct DeepSyncWindow {
    count: usize,
    decoded: FrameMap,
}

struct AttemptResult {
    frame: Frame,
    subtracted: bool,
}

const BASELINE_NODES: [f64; 6] = {
    let mut nodes = [0.0f64; 6];
    let slice = F64_PI / 12.0;
    // Const cosine approximation isn't needed if computed lazily, so we compute in ChannelDecoder::new
    let mut i = 0;
    while i < 6 {
        nodes[i] = slice * (2.0 * (i as f64) + 1.0);
        i += 1;
    }
    nodes
};

struct ChannelDecoder {
    mode: ModeProfile,
    costas_arr: &'static CostasArray,
    taper: [Vec<f32>; 2],
    baseline_nodes: [f64; 6],

    window: Vec<f32>,
    sync_waveforms: [[Vec<Complex32>; 7]; 3],
    symbol_fft_buf: Vec<Complex32>,
    subtract_filter: Vec<Complex32>,
    subtract_work: Vec<Complex32>,
    baseband_spectrum: Vec<Complex32>,
    spectrum: Vec<Complex32>,
    channel: Vec<Complex32>,
    samples: Vec<f32>,
    baseband_input: Vec<f32>,

    spectra: Vec<Vec<f32>>,
    average_spectrum: Vec<f32>,
    windowed: Vec<f32>,

    coefficients: Vector6<f64>,
    reported: Vec<ReportedFrame>,

    // Cached `rustfft` plans matching every pocketfft call in `legacy_decoder.cpp`
    fft_nmax_fwd: Arc<dyn Fft<f32>>,
    fft_nmax_inv: Arc<dyn Fft<f32>>,
    r2c_ds_span: Arc<dyn RealToComplex<f32>>,
    fft_ds_out_inv: Arc<dyn Fft<f32>>,
    r2c_fft_span: Arc<dyn RealToComplex<f32>>,
    fft_sym_fwd: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl ChannelDecoder {
    fn new(
        mode: ModeProfile,
        planner: &mut FftPlanner<f32>,
        real_planner: &mut realfft::RealFftPlanner<f32>,
    ) -> Self {
        let costas_arr = costas(mode.costas_type);

        let mut taper0 = vec![0.0f32; mode.taper_span + 1];
        let mut taper1 = vec![0.0f32; mode.taper_span + 1];
        for i in 0..=mode.taper_span {
            let c = ((i as f32) * PI / (mode.taper_span as f32)).cos();
            taper0[i] = 0.5 * (1.0 - c);
            taper1[i] = 0.5 * (1.0 + c);
        }

        let mut baseline_nodes = [0.0f64; 6];
        for (i, &angle) in BASELINE_NODES.iter().enumerate() {
            baseline_nodes[i] = 0.5 * (1.0 - angle.cos());
        }

        let fft_nmax_fwd = planner.plan_fft_forward(mode.nmax);
        let fft_nmax_inv = planner.plan_fft_inverse(mode.nmax);
        let r2c_ds_span = real_planner.plan_fft_forward(mode.ds_fft_span);
        let fft_ds_out_inv = planner.plan_fft_inverse(mode.ds_fft_out);
        let r2c_fft_span = real_planner.plan_fft_forward(mode.fft_span);
        let fft_sym_fwd = planner.plan_fft_forward(mode.downsample_sps);

        let max_scratch = fft_nmax_fwd
            .get_inplace_scratch_len()
            .max(fft_nmax_inv.get_inplace_scratch_len())
            .max(r2c_ds_span.get_scratch_len())
            .max(fft_ds_out_inv.get_inplace_scratch_len())
            .max(r2c_fft_span.get_scratch_len())
            .max(fft_sym_fwd.get_inplace_scratch_len());

        let mut dec = Self {
            mode,
            costas_arr,
            taper: [taper0, taper1],
            baseline_nodes,
            window: vec![0.0; mode.fft_span],
            sync_waveforms: std::array::from_fn(|_| {
                std::array::from_fn(|_| vec![Complex32::new(0.0, 0.0); mode.downsample_sps])
            }),
            symbol_fft_buf: vec![Complex32::new(0.0, 0.0); mode.downsample_sps],
            subtract_filter: vec![Complex32::new(0.0, 0.0); mode.nmax],
            subtract_work: vec![Complex32::new(0.0, 0.0); mode.nmax],
            baseband_spectrum: vec![Complex32::new(0.0, 0.0); mode.ds_fft_span / 2 + 1],
            spectrum: vec![Complex32::new(0.0, 0.0); mode.fft_span / 2 + 1],
            channel: vec![Complex32::new(0.0, 0.0); COMPLEX_CAPACITY],
            samples: vec![0.0; mode.nmax],
            baseband_input: vec![0.0; mode.ds_fft_span],
            spectra: vec![vec![0.0; mode.spectra]; mode.nsps],
            average_spectrum: vec![0.0; mode.nsps],
            windowed: vec![0.0; mode.fft_span],
            coefficients: Vector6::zeros(),
            reported: Vec::new(),
            fft_nmax_fwd,
            fft_nmax_inv,
            r2c_ds_span,
            fft_ds_out_inv,
            r2c_fft_span,
            fft_sym_fwd,
            scratch: vec![Complex32::new(0.0, 0.0); max_scratch],
        };

        dec.build_window();
        dec.build_sync_waveforms();
        dec.build_subtraction_filter();
        dec
    }

    fn build_window(&mut self) {
        const A0: f32 = 0.3635819;
        const A1: f32 = -0.4891775;
        const A2: f32 = 0.1365995;
        const A3: f32 = -0.0106411;

        let len_f = self.window.len() as f32;
        let mut total = 0.0f32;
        for (i, w) in self.window.iter_mut().enumerate() {
            let mut acc = Accumulator::new(A0);
            let i_f = i as f32;
            acc.add(A1 * (2.0 * PI * i_f / len_f).cos());
            acc.add(A2 * (4.0 * PI * i_f / len_f).cos());
            acc.add(A3 * (6.0 * PI * i_f / len_f).cos());
            let val = acc.get();
            *w = val;
            total += val;
        }

        let scale = len_f / (300.0 * total);
        for w in &mut self.window {
            *w *= scale;
        }
    }

    fn build_sync_waveforms(&mut self) {
        let sps_f = self.mode.downsample_sps as f32;
        for block in 0..3 {
            for column in 0..7 {
                let step = TAU * f32::from(self.costas_arr[block][column]) / sps_f;
                let mut phase = 0.0f32;
                for i in 0..self.mode.downsample_sps {
                    self.sync_waveforms[block][column][i] = Complex32::from_polar(1.0, phase);
                    phase = (phase + step) % TAU;
                }
            }
        }
    }

    fn build_subtraction_filter(&mut self) {
        let radius = (FILTER_LENGTH / 2) as isize;
        let filter_len_f = FILTER_LENGTH as f32;
        let nmax = self.mode.nmax;
        self.subtract_filter.fill(Complex32::new(0.0, 0.0));
        let mut tap_sum = 0.0f32;
        for lag in -radius..=radius {
            let amplitude = (PI * (lag as f32) / filter_len_f).cos();
            let weight = amplitude * amplitude;
            tap_sum += weight;
            let sample = if lag < 0 {
                (nmax as isize + lag) as usize
            } else {
                lag as usize
            };
            self.subtract_filter[sample] = Complex32::new(weight, 0.0);
        }
        let norm = 1.0 / (tap_sum * (nmax as f32));
        for tap in &mut self.subtract_filter {
            *tap *= norm;
        }
        self.fft_nmax_fwd
            .process_with_scratch(&mut self.subtract_filter, &mut self.scratch);
    }
    fn prepare_baseband(&mut self) {
        self.baseband_input.fill(0.0);
        self.baseband_input[..self.mode.nmax].copy_from_slice(&self.samples);
        let scratch_len = self.r2c_ds_span.get_scratch_len();
        let _ = self.r2c_ds_span.process_with_scratch(
            &mut self.baseband_input,
            &mut self.baseband_spectrum,
            &mut self.scratch[..scratch_len],
        );
    }
    fn extract_channel(&mut self, frequency: f32) {
        let resolution = 12000.0 / (self.mode.ds_fft_span as f32);
        let baud = 12000.0 / (self.mode.nsps as f32);
        let top_hz = frequency + 8.5 * baud;
        let bottom_hz = frequency - 1.5 * baud;
        let center = (frequency / resolution).round() as isize;
        let top = ((top_hz / resolution).round() as usize).min(self.mode.ds_fft_span / 2);
        let bottom = ((bottom_hz / resolution).round() as isize).max(0) as usize;
        let taper_count = self.mode.taper_span + 1;
        let width = top - bottom + 1;
        self.channel[..self.mode.ds_fft_out].fill(Complex32::new(0.0, 0.0));
        self.channel[..width].copy_from_slice(&self.baseband_spectrum[bottom..bottom + width]);
        for i in 0..taper_count {
            self.channel[i] *= self.taper.first().unwrap()[i];
            let tail_idx = width - taper_count + i;
            self.channel[tail_idx] *= self.taper.get(1).unwrap()[i];
        }
        let rotation =
            (center - (bottom as isize)).rem_euclid(self.mode.ds_fft_out as isize) as usize;
        self.channel[..self.mode.ds_fft_out].rotate_left(rotation);
        // Unscaled inverse FFT matching FFTW_BACKWARD / pocketfft scale=1.0
        self.fft_ds_out_inv
            .process_with_scratch(&mut self.channel[..self.mode.ds_fft_out], &mut self.scratch);
        let scale = 1.0 / ((self.mode.ds_fft_span as f32) * (self.mode.ds_fft_out as f32)).sqrt();
        for c in &mut self.channel[..self.mode.ds_fft_out] {
            *c *= scale;
        }
    }
    fn evaluate_baseline(&self, x: f32) -> f32 {
        let xd = f64::from(x);
        let mut value = 0.0f64;
        let mut power = 1.0f64;
        for i in 0..3 {
            value += (self.coefficients[2 * i] + self.coefficients[2 * i + 1] * xd) * power;
            power *= xd * xd;
        }
        value as f32
    }
    fn compute_baseline(&mut self, first: usize, last: usize) {
        let bottom = (500.0 / self.mode.bin_hz + 0.5) as usize;
        let top = (2500.0 / self.mode.bin_hz + 0.5) as usize;
        let span = top - bottom + 1;
        let arm = span / (2 * self.baseline_nodes.len());
        for val in &mut self.average_spectrum[bottom..bottom + span] {
            *val = 10.0 * val.max(1.0e-30).log10();
        }
        let mut x_vec = Vector6::<f64>::zeros();
        let mut y_vec = Vector6::<f64>::zeros();
        for (i, &node_frac) in self.baseline_nodes.iter().enumerate() {
            let node = (span as f64) * node_frac;
            let base = bottom + (node.round() as usize);
            let from = base.saturating_sub(arm).max(bottom);
            let to = (base + arm).min(bottom + span);
            let mut window = self.average_spectrum[from..to].to_vec();
            let pick = window.len() * BASELINE_SAMPLE_PERCENT / 100;
            window.select_nth_unstable_by(pick, |a, b| a.total_cmp(b));
            x_vec[i] = node;
            y_vec[i] = f64::from(window[pick]);
        }
        let mut vandermonde = Matrix6::<f64>::zeros();
        vandermonde.column_mut(0).fill(1.0);
        for col in 1..6 {
            let prev = vandermonde.column(col - 1).into_owned();
            vandermonde.set_column(col, &prev.component_mul(&x_vec));
        }
        if let Some(coeffs) = vandermonde.lu().solve(&y_vec) {
            self.coefficients = coeffs;
        }
        let last_index = (span - 1) as f32;
        self.average_spectrum.fill(0.0);
        for i in first..=last {
            let mapped = ((i - first) as f32) * last_index / ((last - first) as f32);
            self.average_spectrum[i] = self.evaluate_baseline(mapped) + 0.65;
        }
    }
    fn alignment_score(&self, offset: i32, frequency_delta: f32, available: usize) -> f32 {
        let down_rate = 12000.0 / (self.mode.downsample_factor as f32);
        let phase_step = TAU / down_rate;
        let sps = self.mode.downsample_sps;
        let mut rotation = vec![Complex32::new(1.0, 0.0); sps];
        if frequency_delta != 0.0 {
            let step = phase_step * frequency_delta;
            let mut phase = 0.0f32;
            for rot in &mut rotation {
                *rot = Complex32::from_polar(1.0, phase);
                phase = (phase + step) % TAU;
                if phase < 0.0 {
                    phase += TAU;
                }
            }
        }
        let mut score = 0.0f32;
        for block in 0..3 {
            for column in 0..7 {
                let start = (36 * block * sps) as i32 + offset + (column * sps) as i32;
                if start < 0 || (start as usize) + sps > available {
                    continue;
                }
                let start_u = start as usize;
                let mut sum = Complex32::new(0.0, 0.0);
                for i in 0..sps {
                    let wave = self.sync_waveforms[block][column][i];
                    sum += self.channel[start_u + i] * (rotation[i] * wave).conj();
                }
                score += sum.norm_sqr();
            }
        }
        score
    }
    fn find_candidates(
        &mut self,
        mut low_hz: i32,
        mut high_hz: i32,
        control: Option<&DecodeControl>,
        search: CandidateSearch,
    ) -> Vec<Candidate> {
        let optional = search != CandidateSearch::Ordinary;
        if low_hz >= high_hz || high_hz <= 0 || low_hz > 4910 {
            return Vec::new();
        }
        self.average_spectrum.fill(0.0);
        let scratch_len = self.r2c_fft_span.get_scratch_len();
        for j in 0..self.mode.spectra {
            if control.is_some_and(|c| c.is_canceled() || (optional && !c.allow_optional())) {
                return Vec::new();
            }
            let start = j * self.mode.time_step;
            let stop = start + self.mode.fft_span;
            if stop > self.mode.nmax {
                break;
            }
            for i in 0..self.mode.fft_span {
                self.windowed[i] = self.samples[start + i] * self.window[i];
            }
            let _ = self.r2c_fft_span.process_with_scratch(
                &mut self.windowed,
                &mut self.spectrum,
                &mut self.scratch[..scratch_len],
            );
            for i in 0..self.mode.nsps {
                let power = self.spectrum[i].norm_sqr();
                self.spectra[i][j] = power;
                self.average_spectrum[i] += power;
            }
        }
        let requested_width = high_hz - low_hz;
        if low_hz < 100 {
            low_hz = 100;
            if requested_width < 100 {
                high_hz = low_hz + requested_width;
            }
        }
        if high_hz > 4910 {
            high_hz = 4910;
            if requested_width < 100 {
                low_hz = high_hz - requested_width;
            }
        }
        let first = ((low_hz as f32) / self.mode.bin_hz).round().max(0.0) as usize;
        let last = ((high_hz as f32) / self.mode.bin_hz).round() as usize;
        if first >= last || last + OVERSAMPLE * (TONE_ROWS - 1) >= self.mode.nsps {
            return Vec::new();
        }
        self.compute_baseline(first, last);
        let mut entries = Vec::with_capacity(last - first + 1);
        let search_rad = self.mode.search_radius as i32;
        for bin in first..=last {
            if control.is_some_and(|c| c.is_canceled() || (optional && !c.allow_optional())) {
                return Vec::new();
            }
            let mut best = f32::NEG_INFINITY;
            let mut best_offset = -search_rad;
            for delta in -search_rad..=search_rad {
                let mut sums = [[0.0f32; 3]; 2];
                for block in 0..3 {
                    for column in 0..7 {
                        let time = delta
                            + (self.mode.start_step as i32)
                            + ((STEPS_PER_SYMBOL * column + block * 36 * STEPS_PER_SYMBOL) as i32);
                        if time < 0 || (time as usize) >= self.mode.spectra {
                            continue;
                        }
                        let t_u = time as usize;
                        let sync_tone = usize::from(self.costas_arr[block][column]);
                        sums[0][block] += self.spectra[bin + OVERSAMPLE * sync_tone][t_u];
                        for tone in 0..7 {
                            sums[1][block] += self.spectra[bin + OVERSAMPLE * tone][t_u];
                        }
                    }
                }
                let ratio = |from: usize, to: usize| -> f32 {
                    let mut signal = 0.0f32;
                    let mut total = 0.0f32;
                    for i in from..=to {
                        signal += sums[0][i];
                        total += sums[1][i];
                    }
                    signal / ((total - signal) / 6.0)
                };
                let score = ratio(0, 2).max(ratio(0, 1)).max(ratio(1, 2));
                if score.is_finite() && score > best {
                    best = score;
                    best_offset = delta;
                }
            }
            entries.push(Candidate {
                frequency: self.mode.bin_hz * (bin as f32),
                offset: ((best_offset + (self.mode.start_step as i32) + 2) as f32)
                    * self.mode.step_seconds
                    - self.mode.start_seconds,
                score: best,
            });
        }
        if entries.is_empty() {
            return Vec::new();
        }
        let mut scores: Vec<f32> = entries.iter().map(|e| e.score).collect();
        let rank = scores.len() * 4 / 10;
        scores.select_nth_unstable_by(rank, |a, b| a.total_cmp(b));
        let reference = scores[rank];
        if !reference.is_finite() || reference <= 1.0e-12 {
            return Vec::new();
        }
        for entry in &mut entries {
            entry.score /= reference;
        }
        let mut order: Vec<usize> = (0..entries.len()).collect();
        order.sort_by(|&a, &b| entries[b].score.total_cmp(&entries[a].score));
        let mut removed = vec![false; entries.len()];
        let mut selected = Vec::new();
        let floor = if search == CandidateSearch::Deep {
            DEEP_SYNC_SEED_FLOOR
        } else {
            MIN_SYNC
        };
        let limit = if search == CandidateSearch::Deep {
            DEEP_SYNC_SEED_LIMIT
        } else {
            MAX_CANDIDATES
        };
        for index in order {
            if removed[index] {
                continue;
            }
            let candidate = entries[index];
            if !candidate.score.is_finite() || candidate.score < floor {
                break;
            }
            selected.push(candidate);
            if selected.len() >= limit {
                break;
            }
            for other in 0..entries.len() {
                if !removed[other]
                    && (entries[other].frequency - candidate.frequency).abs() <= self.mode.az
                {
                    removed[other] = true;
                }
            }
        }
        selected
    }
    #[allow(clippy::too_many_arguments)]
    fn finalize_decode<E: FnMut(EventVariant)>(
        &mut self,
        frame: Frame,
        result_sync: f32,
        cancel_signal: bool,
        sync_stats: bool,
        do_subtract: bool,
        is_deep: bool,
        frequency: f32,
        offset: f32,
        refined_offset: f32,
        best_time: i32,
        received_samples: usize,
        linear_base: f32,
        tone_power: &[[f32; CHANNEL_SYMBOLS]; TONE_ROWS],
        snr: &mut f32,
        emit: &mut E,
        trajectory: Option<&mut Option<TrackedTrajectory>>,
        fitted_trajectory: Option<TrackedTrajectory>,
        adaptive_budget: Option<&mut i32>,
        control: Option<&DecodeControl>,
    ) -> AttemptResult {
        if sync_stats {
            emit(EventVariant::SyncState(SyncState {
                mode: self.mode.event_mode,
                frequency,
                dt: offset,
                sync: SyncReading::Decoded(result_sync),
            }));
        }

        let mut tones = [0i32; CHANNEL_SYMBOLS];
        let _ = legacy_encode(frame.frame_type, self.costas_arr, &frame.text, &mut tones);

        let mut subtracted = false;
        if cancel_signal && do_subtract && !is_deep {
            let seed = TrackedTrajectory {
                sample_rate_hz: 12000.0,
                symbol_samples: self.mode.nsps as i32,
                epoch_sample: f64::from(best_time) * f64::from(self.mode.downsample_factor as u32),
                frequency_hz: f64::from(frequency),
                ..Default::default()
            };
            let reference = self.make_reference(&tones, frequency);
            subtracted = self.subtract_reference(
                &reference,
                refined_offset,
                &tones,
                &seed,
                received_samples,
                adaptive_budget,
                control,
            );
        }

        let mut signal_power = 0.0f32;
        for (i, &tone) in tones.iter().enumerate() {
            let value = tone_power[tone as usize][i];
            signal_power += value * value;
        }
        *snr =
            (10.0 * ((signal_power / linear_base - 1.0).max(1.259e-10)).log10() - 32.0).max(-60.0);

        if let Some(traj_out) = trajectory {
            *traj_out = fitted_trajectory;
        }

        AttemptResult { frame, subtracted }
    }

    #[allow(clippy::too_many_arguments)]
    fn attempt_decode<E: FnMut(EventVariant)>(
        &mut self,
        sync_stats: bool,
        subtract: bool,
        frequency: &mut f32,
        offset: &mut f32,
        hard_errors: &mut i32,
        snr: &mut f32,
        rescue_budget: &mut i32,
        emit: &mut E,
        tracking: SymbolTracking,
        received_samples: usize,
        trajectory: Option<&mut Option<TrackedTrajectory>>,
        control: Option<&DecodeControl>,
        deep: Option<&CoherentCostasPeak>,
        coherent_likelihood: bool,
        adaptive_budget: Option<&mut i32>,
        retry_budget: Option<&mut RetryBudget>,
    ) -> Option<AttemptResult> {
        let mut trajectory = trajectory;
        if let Some(traj) = trajectory.as_deref_mut() {
            *traj = None;
        }
        let allowed = || {
            control.is_none_or(|c| {
                if deep.is_some() {
                    c.allow_optional()
                } else {
                    !c.is_canceled() && (tracking == SymbolTracking::Disabled || c.allow_optional())
                }
            })
        };
        if !allowed() {
            return None;
        }
        let frequency_resolution = 12000.0 / (self.mode.fft_span as f32);
        let down_rate = 12000.0 / (self.mode.downsample_factor as f32);
        let down_period = 1.0 / down_rate;
        let bin = (*frequency / frequency_resolution).round() as usize;
        let linear_base =
            10.0f32.powf(0.1 * (self.average_spectrum[bin] - self.mode.baseline_offset));
        let acquisition_frequency = *frequency;
        self.extract_channel(*frequency);
        let mut best_time = 0i32;
        let mut best_delta = 0.0f32;
        if let Some(peak) = deep {
            best_time = peak.frame_start;
            best_delta = peak.frequency_offset_hz as f32;
            let resolution = 12000.0 / (self.mode.ds_fft_span as f32);
            *frequency = (*frequency / resolution).round() * resolution;
        } else {
            let mut origin = ((*offset + self.mode.start_seconds) * down_rate).round() as i32;
            let q_sym = self.mode.quarter_symbol as i32;
            let mut best_score = 0.0f32;
            for candidate in (origin - q_sym)..=(origin + q_sym) {
                let score = self.alignment_score(candidate, 0.0, self.mode.payload_samples);
                if score > best_score {
                    best_score = score;
                    best_time = candidate;
                }
            }
            origin = ((best_time as f32) * down_period * down_rate).round() as i32;
            best_score = 0.0;
            let freq_steps = FREQ_SEARCH_STEPS as i32;
            for step in -freq_steps..=freq_steps {
                let delta = (step as f32) * 0.5;
                let score = self.alignment_score(origin, delta, self.mode.payload_samples);
                if score > best_score {
                    best_score = score;
                    best_delta = delta;
                }
            }
            let mut best_retime = 0.0f32;
            best_time = origin;
            for candidate in (origin - q_sym / 2)..=(origin + q_sym / 2) {
                let score = self.alignment_score(candidate, best_delta, self.mode.payload_samples);
                if score > best_retime {
                    best_retime = score;
                    best_time = candidate;
                }
            }
        }
        let refined_offset = (best_time as f32) * down_period;
        let origin = (refined_offset * down_rate).round() as i32;
        let received_limit = self
            .mode
            .ds_fft_out
            .min(received_samples / self.mode.downsample_factor);
        let demodulation_limit = if deep.is_some() {
            received_limit
        } else {
            self.mode.payload_samples
        };
        let mut rotation_limit = demodulation_limit;
        let last_data_end =
            ((CHANNEL_SYMBOLS - SYNC_SYMBOLS / 3) * self.mode.downsample_sps) as i32;
        let mut retry_budget = retry_budget;
        #[cfg(feature = "soft-demapper")]
        let mut observations: Option<Box<ToneObservations>> = None;
        #[cfg(feature = "soft-demapper")]
        let mut disturbance: Option<DisturbanceModel> = None;
        #[cfg(feature = "soft-demapper")]
        let mut affine_channel: Option<PilotChannel> = None;
        let try_whitening = retry_budget.as_ref().is_some_and(|rb| rb.whitening > 0);
        let try_quadratic = retry_budget.as_ref().is_some_and(|rb| rb.quadratic > 0);
        #[cfg(feature = "soft-demapper")]
        if (coherent_likelihood || try_whitening || try_quadratic)
            && control.is_none_or(|c| c.allow_optional())
            && (tracking != SymbolTracking::Disabled
                || (best_time >= 0
                    && best_time + last_data_end <= (demodulation_limit as i32)
                    && (best_time as usize) + self.mode.payload_samples <= received_limit))
        {
            observations = Some(Box::new([[Complex32::new(0.0, 0.0); 8]; 79]));
            if tracking == SymbolTracking::Disabled {
                rotation_limit =
                    rotation_limit.max((best_time as usize) + self.mode.payload_samples);
            }
        }
        let phase_step = -best_delta * (TAU / down_rate);
        let rotation_step = Complex32::from_polar(1.0, phase_step);
        let mut rotation = Complex32::new(1.0, 0.0);
        for c in &mut self.channel[..rotation_limit] {
            rotation *= rotation_step;
            *c *= rotation;
        }
        *offset = refined_offset;
        *frequency += best_delta;
        let sync = self.alignment_score(origin, 0.0, demodulation_limit);
        let mut tone_power = [[0.0f32; CHANNEL_SYMBOLS]; TONE_ROWS];
        let sps = self.mode.downsample_sps;
        let mut tracked_symbols: Vec<Complex32> = Vec::new();
        let mut fitted_trajectory: Option<TrackedTrajectory> = None;
        let mut do_subtract = subtract;
        if tracking != SymbolTracking::Disabled {
            self.extract_channel(acquisition_frequency);
            let available =
                (received_samples / self.mode.downsample_factor).min(self.mode.ds_fft_out);
            let mut tracking_channel = self.channel[..available].to_vec();
            for (i, c) in tracking_channel.iter_mut().enumerate() {
                *c *= Complex32::from_polar(1.0, -TAU * best_delta * ((i + 1) as f32) / down_rate);
            }
            let mut estimate = estimate_pilot_tracking(
                &tracking_channel,
                f64::from(down_rate),
                sps,
                f64::from(best_time),
                self.costas_arr,
                control,
            );
            if tracking == SymbolTracking::Frequency {
                estimate.timing_valid = false;
            }
            if tracking == SymbolTracking::Timing {
                estimate.frequency_valid = false;
            }
            if !estimate.frequency_valid && !estimate.timing_valid {
                return None;
            }
            tracked_symbols = extract_tracked_symbols(
                &tracking_channel,
                f64::from(down_rate),
                sps,
                f64::from(best_time),
                &estimate,
                control,
            );
            if tracked_symbols.is_empty() {
                return None;
            }
            let channel_resolution = 12000.0 / (self.mode.ds_fft_span as f32);
            *frequency = (acquisition_frequency / channel_resolution).round() * channel_resolution
                + best_delta;
            if estimate.frequency_valid {
                *frequency += estimate.frequency_at_start_hz as f32;
            }
            if estimate.timing_valid {
                *offset += (estimate.timing_at_start_samples as f32) / down_rate;
            }
            if trajectory.is_some() && estimate.frequency_valid && estimate.timing_valid {
                let ds_factor = f64::from(self.mode.downsample_factor as u32);
                fitted_trajectory = Some(TrackedTrajectory {
                    sample_rate_hz: 12000.0,
                    symbol_samples: self.mode.nsps as i32,
                    epoch_sample: f64::from(best_time) * ds_factor,
                    frequency_hz: f64::from(*frequency),
                    frequency_hz_per_symbol: estimate.frequency_hz_per_symbol,
                    timing_offset_samples: estimate.timing_at_start_samples * ds_factor,
                    timing_samples_per_symbol: estimate.timing_samples_per_symbol * ds_factor,
                });
            }
            do_subtract = false;
        }
        for symbol in 0..CHANNEL_SYMBOLS {
            if !allowed() {
                return None;
            }
            let start = best_time + (symbol * sps) as i32;
            let legacy_symbol = !tracked_symbols.is_empty()
                || (start >= 0 && (start as usize) + sps <= demodulation_limit);
            #[allow(unused_mut)]
            let mut demodulate = legacy_symbol;
            #[cfg(feature = "soft-demapper")]
            {
                demodulate |= observations.is_some();
            }
            if !demodulate {
                continue;
            }
            if !tracked_symbols.is_empty() {
                let first = symbol * sps;
                self.symbol_fft_buf[..sps].copy_from_slice(&tracked_symbols[first..first + sps]);
            } else {
                let start_u = start as usize;
                self.symbol_fft_buf[..sps].copy_from_slice(&self.channel[start_u..start_u + sps]);
            }
            self.fft_sym_fwd
                .process_with_scratch(&mut self.symbol_fft_buf[..sps], &mut self.scratch);
            #[cfg(feature = "soft-demapper")]
            if let Some(obs) = observations.as_deref_mut() {
                obs[symbol].copy_from_slice(&self.symbol_fft_buf[..TONE_ROWS]);
            }
            if legacy_symbol {
                for row in 0..TONE_ROWS {
                    tone_power[row][symbol] = self.symbol_fft_buf[row].norm() / 1000.0;
                }
            }
        }
        let mut sync_matches = 0i32;
        for (block, row_tones) in self.costas_arr.iter().enumerate() {
            let base = block * 36;
            for (column, &expected_tone) in row_tones.iter().enumerate() {
                let position = base + column;
                let mut best_row = 0usize;
                for row in 1..TONE_ROWS {
                    if tone_power[row][position] > tone_power[best_row][position] {
                        best_row = row;
                    }
                }
                if usize::from(expected_tone) == best_row {
                    sync_matches += 1;
                }
            }
        }
        if sync_matches <= 6 {
            return None;
        }
        if sync_stats {
            emit(EventVariant::SyncState(SyncState {
                mode: self.mode.event_mode,
                frequency: *frequency,
                dt: *offset,
                sync: SyncReading::Candidate(sync_matches),
            }));
        }
        let normalize = |values: &mut [f32; CODE_LENGTH]| {
            let n = values.len() as f32;
            let mut sum = 0.0f32;
            let mut squares = 0.0f32;
            for &v in values.iter() {
                sum += v;
                squares += v * v;
            }
            let mean = sum / n;
            let mean_square = squares / n;
            let variance = mean_square - mean * mean;
            let sigma = (if variance > 0.0 {
                variance
            } else {
                mean_square
            })
            .sqrt();
            if !sigma.is_finite() || sigma <= 1.0e-12 {
                values.fill(0.0);
                return;
            }
            for v in values.iter_mut() {
                *v = (*v / sigma) * 2.83;
            }
        };
        let max_tone_llrs =
            |tp: &[[f32; CHANNEL_SYMBOLS]; TONE_ROWS], logarithmic: bool| -> [f32; CODE_LENGTH] {
                let mut llrs = [0.0f32; CODE_LENGTH];
                for symbol in 0..DATA_SYMBOLS {
                    let sym_idx = symbol + if symbol < 29 { 7 } else { 14 };
                    let mut power = [0.0f32; TONE_ROWS];
                    for row in 0..TONE_ROWS {
                        let val = tp[row][sym_idx];
                        power[row] = if logarithmic { (val + 1e-32).ln() } else { val };
                    }
                    let p0 = power.first().copied().unwrap_or(0.0);
                    let p1 = power.get(1).copied().unwrap_or(0.0);
                    let p2 = power.get(2).copied().unwrap_or(0.0);
                    let p3 = power.get(3).copied().unwrap_or(0.0);
                    let p4 = power.get(4).copied().unwrap_or(0.0);
                    let p5 = power.get(5).copied().unwrap_or(0.0);
                    let p6 = power.get(6).copied().unwrap_or(0.0);
                    let p7 = power.get(7).copied().unwrap_or(0.0);
                    llrs[3 * symbol] = p4.max(p5).max(p6).max(p7) - p0.max(p1).max(p2).max(p3);
                    llrs[3 * symbol + 1] = p2.max(p3).max(p6).max(p7) - p0.max(p1).max(p4).max(p5);
                    llrs[3 * symbol + 2] = p1.max(p3).max(p5).max(p7) - p0.max(p2).max(p4).max(p6);
                }
                normalize(&mut llrs);
                llrs
            };
        let mut amplitude_llr = max_tone_llrs(&tone_power, false);
        let pristine_amplitude_llr = amplitude_llr;
        let pass_two_llrs = |tp: &[[f32; CHANNEL_SYMBOLS]; TONE_ROWS],
                             available: usize|
         -> [f32; CODE_LENGTH] {
            #[cfg(feature = "soft-demapper")]
            if tracking == SymbolTracking::Disabled {
                if let Some(soft) =
                    soft_frame_llrs(tp, self.costas_arr, best_time, sps as i32, available as i32)
                {
                    return soft;
                }
            }
            let _ = available;
            max_tone_llrs(tp, true)
        };
        let mut payload = [0i8; PAYLOAD_BITS];
        let mut codeword = [0i8; CODE_LENGTH];
        let optional_allowed = || control.is_none_or(|c| c.allow_optional());
        let accepts_codeword = |pass: i32,
                                result_sync: f32,
                                cw: &[i8; CODE_LENGTH],
                                pl: &[i8; PAYLOAD_BITS],
                                he: &mut i32|
         -> bool {
            if cw.iter().all(|&bit| bit == 0) {
                return false;
            }
            if !hard_errors_acceptable(pass, *he, result_sync) {
                *he = -1;
                return false;
            }
            crc_ok(pl)
        };
        let make_frame = |pl: &[i8; PAYLOAD_BITS]| -> Frame {
            let b72 = i32::from(pl.get(72).copied().unwrap_or(0));
            let b73 = i32::from(pl.get(73).copied().unwrap_or(0));
            let b74 = i32::from(pl.get(74).copied().unwrap_or(0));
            Frame {
                frame_type: (b72 << 2) | (b73 << 1) | b74,
                text: decode_message(pl),
            }
        };
        let suitable_last_try = |frame: &Frame, hz: f32, dt: f32, rep: &[ReportedFrame]| -> bool {
            frame_readable(frame) && !different_frame_near(rep, hz, dt, frame)
        };
        let mut adaptive_budget = adaptive_budget;
        let max_rescue_checks = 14;
        let max_aided_checks = 8;
        let mut near_miss = BpNearMiss::default();
        let mut near_miss_llrs = [0.0f32; CODE_LENGTH];
        let mut source_pass = 0i32;
        let gather_near_miss = retry_budget
            .as_ref()
            .is_some_and(|rb| sync_matches >= 9 && (rb.rescue > 0 || rb.redemodulation > 0));
        if gather_near_miss {
            near_miss.failed_checks = max_rescue_checks + 1;
        }

        let run_bp = |llrs: &[f32; CODE_LENGTH],
                      pass: i32,
                      iterations: i32,
                      early_abort: bool,
                      bp_control: Option<&DecodeControl>,
                      pl: &mut [i8; PAYLOAD_BITS],
                      cw: &mut [i8; CODE_LENGTH],
                      he: &mut i32,
                      nm: &mut BpNearMiss,
                      src_pass: &mut i32,
                      nm_llrs: &mut [f32; CODE_LENGTH]| {
            let before = nm.failed_checks;
            let nm_opt = if gather_near_miss {
                Some(&mut *nm)
            } else {
                None
            };
            match belief_propagation(llrs, iterations, early_abort, nm_opt, bp_control) {
                Some(res) => {
                    *he = res.hard_errors;
                    *pl = res.payload;
                    *cw = res.codeword;
                }
                None => {
                    *he = -1;
                }
            }
            if nm.failed_checks < before {
                *src_pass = pass;
                *nm_llrs = *llrs;
            }
        };
        let max_passes = if deep.is_some() { 4 } else { 6 };
        for pass in 1..=max_passes {
            if !allowed() {
                return None;
            }
            let mut rescue_llr = [0.0f32; CODE_LENGTH];
            if pass == 6 {
                if tracking != SymbolTracking::Disabled || sync_matches < OSD_MIN_SYNC_MATCHES {
                    break;
                }
                let evidence: f32 = pristine_amplitude_llr.iter().map(|v| v.abs()).sum();
                if evidence <= 0.0 || !optional_allowed() {
                    break;
                }
                let mut refined = [0.0f32; CODE_LENGTH];
                refine_reliabilities(
                    &pristine_amplitude_llr,
                    REFINE_ROUNDS,
                    REFINE_FEEDBACK,
                    &mut refined,
                );
                if let Some(osd) = ordered_statistics_decode(
                    &pristine_amplitude_llr,
                    OSD_ORDER,
                    true,
                    Some(&refined),
                    control,
                ) {
                    *hard_errors = osd.hard_errors;
                    payload = osd.payload;
                    codeword = osd.codeword;
                    if *hard_errors < 0
                        || osd.discrepancy > OSD_MAX_DISCREPANCY * evidence
                        || osd.runner_up - osd.discrepancy < OSD_MIN_RUNNER_UP_GAP * evidence
                    {
                        *hard_errors = -1;
                        break;
                    }
                } else {
                    *hard_errors = -1;
                    break;
                }
            } else if pass == 5 {
                if sync_matches < 9 || *rescue_budget <= 0 {
                    continue;
                }
                *rescue_budget -= 1;
                rescue_llr = pristine_amplitude_llr;
                for val in &mut rescue_llr {
                    *val *= 1.5;
                }
            } else if pass == 3 {
                amplitude_llr[..24].fill(0.0);
            } else if pass == 4 {
                amplitude_llr[24..48].fill(0.0);
            }
            if pass == 2 {
                let llrs = pass_two_llrs(&tone_power, demodulation_limit.min(received_limit));
                run_bp(
                    &llrs,
                    pass,
                    60,
                    true,
                    None,
                    &mut payload,
                    &mut codeword,
                    hard_errors,
                    &mut near_miss,
                    &mut source_pass,
                    &mut near_miss_llrs,
                );
            } else if pass == 5 {
                run_bp(
                    &rescue_llr,
                    pass,
                    150,
                    false,
                    None,
                    &mut payload,
                    &mut codeword,
                    hard_errors,
                    &mut near_miss,
                    &mut source_pass,
                    &mut near_miss_llrs,
                );
            } else if pass <= 5 {
                run_bp(
                    &amplitude_llr,
                    pass,
                    60,
                    true,
                    None,
                    &mut payload,
                    &mut codeword,
                    hard_errors,
                    &mut near_miss,
                    &mut source_pass,
                    &mut near_miss_llrs,
                );
            }
            *snr = -99.0;
            #[allow(unused_mut)]
            let mut accepted = accepts_codeword(pass, sync, &codeword, &payload, hard_errors);
            #[cfg(feature = "soft-demapper")]
            if !accepted && pass == 2 && coherent_likelihood && optional_allowed() {
                if let Some(obs) = observations.as_deref() {
                    disturbance = estimate_disturbance(obs, self.costas_arr, true, control);
                    if let Some(dist) = disturbance {
                        affine_channel =
                            estimate_pilot_channel(obs, self.costas_arr, &dist, control);
                        if let Some(llrs) =
                            make_soft_likelihoods(obs, &dist, affine_channel.as_ref(), control)
                        {
                            run_bp(
                                &llrs,
                                pass,
                                60,
                                true,
                                None,
                                &mut payload,
                                &mut codeword,
                                hard_errors,
                                &mut near_miss,
                                &mut source_pass,
                                &mut near_miss_llrs,
                            );
                            accepted =
                                accepts_codeword(pass, sync, &codeword, &payload, hard_errors)
                                    && optional_allowed();
                        }
                    }
                }
            }
            if !accepted {
                continue;
            }
            let frame = make_frame(&payload);
            if pass == 6 && !suitable_last_try(&frame, *frequency, *offset, &self.reported) {
                continue;
            }
            if if pass == 6 {
                !optional_allowed()
            } else {
                !allowed()
            } {
                return None;
            }
            return Some(self.finalize_decode(
                frame,
                sync,
                pass != 6,
                sync_stats,
                do_subtract,
                deep.is_some(),
                *frequency,
                *offset,
                refined_offset,
                best_time,
                received_samples,
                linear_base,
                &tone_power,
                snr,
                emit,
                trajectory,
                fitted_trajectory,
                adaptive_budget,
                control,
            ));
        }
        // Whitening retry
        #[cfg(feature = "soft-demapper")]
        if try_whitening && sync_matches >= OSD_MIN_SYNC_MATCHES && optional_allowed() {
            if let Some(obs) = observations.as_deref() {
                if !coherent_likelihood {
                    disturbance = estimate_disturbance(obs, self.costas_arr, true, control);
                }
                if let Some(dist) = disturbance {
                    if let Some(llrs) =
                        make_adaptive_likelihoods(obs, self.costas_arr, &dist, control)
                    {
                        if let Some(rb) = retry_budget.as_deref_mut() {
                            rb.whitening -= 1;
                        }
                        match belief_propagation(&llrs, 60, true, None, control) {
                            Some(res) => {
                                *hard_errors = res.hard_errors;
                                payload = res.payload;
                                codeword = res.codeword;
                            }
                            None => *hard_errors = -1,
                        }
                        if accepts_codeword(2, sync, &codeword, &payload, hard_errors)
                            && optional_allowed()
                        {
                            let frame = make_frame(&payload);
                            if suitable_last_try(&frame, *frequency, *offset, &self.reported) {
                                return Some(self.finalize_decode(
                                    frame,
                                    sync,
                                    false,
                                    sync_stats,
                                    do_subtract,
                                    deep.is_some(),
                                    *frequency,
                                    *offset,
                                    refined_offset,
                                    best_time,
                                    received_samples,
                                    linear_base,
                                    &tone_power,
                                    snr,
                                    emit,
                                    trajectory,
                                    fitted_trajectory,
                                    adaptive_budget,
                                    control,
                                ));
                            }
                        }
                    }
                }
            }
        }
        // Helper closure for quadratic phase retry
        let mut try_quadratic_pass = |this: &mut Self,
                                      rb_opt: &mut Option<&mut RetryBudget>,
                                      pl: &mut [i8; PAYLOAD_BITS],
                                      cw: &mut [i8; CODE_LENGTH],
                                      he: &mut i32,
                                      tp: &mut [[f32; CHANNEL_SYMBOLS]; TONE_ROWS],
                                      snr_out: &mut f32,
                                      emit_fn: &mut E,
                                      traj_out: &mut Option<&mut Option<TrackedTrajectory>>,
                                      adap_out: &mut Option<&mut i32>|
         -> Option<AttemptResult> {
            #[cfg(feature = "soft-demapper")]
            {
                if !try_quadratic
                    || sync_matches < OSD_MIN_SYNC_MATCHES
                    || affine_channel.is_some_and(|ch| ch.validation_error < 0.04)
                    || !optional_allowed()
                {
                    return None;
                }
                let obs = observations.as_deref()?;
                if disturbance.is_none() && !coherent_likelihood && !try_whitening {
                    disturbance = estimate_disturbance(obs, this.costas_arr, true, control);
                }
                let dist = disturbance?;
                if let Some(rb) = rb_opt.as_deref_mut() {
                    rb.quadratic -= 1;
                }
                let channel = estimate_quadratic_channel(obs, this.costas_arr, &dist, control)?;
                let llrs = make_soft_likelihoods(obs, &dist, Some(&channel), control)?;
                let res = belief_propagation(&llrs, 60, true, None, control)?;
                *he = res.hard_errors;
                *pl = res.payload;
                *cw = res.codeword;
                if !accepts_codeword(2, sync, cw, pl, he) || !optional_allowed() {
                    return None;
                }
                let frame = make_frame(pl);
                if !suitable_last_try(&frame, *frequency, *offset, &this.reported) {
                    return None;
                }
                for symbol in 0..CHANNEL_SYMBOLS {
                    for row in 0..TONE_ROWS {
                        tp[row][symbol] = obs[symbol][row].norm() / 1000.0;
                    }
                }
                return Some(this.finalize_decode(
                    frame,
                    sync,
                    false,
                    sync_stats,
                    do_subtract,
                    deep.is_some(),
                    *frequency,
                    *offset,
                    refined_offset,
                    best_time,
                    received_samples,
                    linear_base,
                    tp,
                    snr_out,
                    emit_fn,
                    traj_out.take(),
                    fitted_trajectory,
                    adap_out.take(),
                    control,
                ));
            }
            #[cfg(not(feature = "soft-demapper"))]
            {
                let _ = (
                    this, rb_opt, pl, cw, he, tp, snr_out, emit_fn, traj_out, adap_out,
                );
                None
            }
        };
        if source_pass == 0 || !optional_allowed() {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        }
        // Near-miss BP rescue scaling
        if retry_budget.as_ref().is_some_and(|rb| rb.rescue > 0) {
            if let Some(rb) = retry_budget.as_deref_mut() {
                rb.rescue -= 1;
            }
            let seed_llrs = near_miss_llrs;
            let seed_pass = source_pass;
            for scale in [1.0f32, 0.85, 1.15] {
                if scale == 1.0 && seed_pass == 5 {
                    continue;
                }
                if !optional_allowed() {
                    return None;
                }
                let mut llrs = seed_llrs;
                for val in &mut llrs {
                    *val *= scale;
                }
                run_bp(
                    &llrs,
                    seed_pass,
                    90,
                    false,
                    control,
                    &mut payload,
                    &mut codeword,
                    hard_errors,
                    &mut near_miss,
                    &mut source_pass,
                    &mut near_miss_llrs,
                );
                if !accepts_codeword(seed_pass, sync, &codeword, &payload, hard_errors) {
                    continue;
                }
                if !optional_allowed() {
                    return None;
                }
                let frame = make_frame(&payload);
                if suitable_last_try(&frame, *frequency, *offset, &self.reported) {
                    return Some(self.finalize_decode(
                        frame,
                        sync,
                        true,
                        sync_stats,
                        do_subtract,
                        deep.is_some(),
                        *frequency,
                        *offset,
                        refined_offset,
                        best_time,
                        received_samples,
                        linear_base,
                        &tone_power,
                        snr,
                        emit,
                        trajectory,
                        fitted_trajectory,
                        adaptive_budget,
                        control,
                    ));
                }
            }
        }
        // Aided redemodulation
        let can_redemod = retry_budget
            .as_ref()
            .is_some_and(|rb| rb.redemodulation > 0)
            && near_miss.failed_checks <= max_aided_checks
            && best_time >= 0
            && best_time + last_data_end <= (demodulation_limit as i32)
            && (best_time as usize) + self.mode.payload_samples <= received_limit
            && optional_allowed();
        if !can_redemod {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        }
        if let Some(rb) = retry_budget.as_deref_mut() {
            rb.redemodulation -= 1;
        }
        self.extract_channel(acquisition_frequency);
        rotation = Complex32::new(1.0, 0.0);
        for c in &mut self.channel[..received_limit] {
            rotation *= rotation_step;
            *c *= rotation;
        }
        let aided = redemodulate_near_miss(
            &self.channel[..received_limit],
            best_time,
            self.mode.downsample_sps,
            f64::from(down_rate),
            &near_miss.bits,
            costas(self.mode.costas_type),
            control,
        );
        if aided.samples.is_empty() {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        }

        let ds_sps = self.mode.downsample_sps;
        for symbol in 0..CHANNEL_SYMBOLS {
            if !optional_allowed() {
                return None;
            }
            self.symbol_fft_buf[..ds_sps]
                .copy_from_slice(&aided.samples[symbol * ds_sps..(symbol + 1) * ds_sps]);
            self.fft_sym_fwd
                .process_with_scratch(&mut self.symbol_fft_buf[..ds_sps], &mut self.scratch);
            for row in 0..TONE_ROWS {
                tone_power[row][symbol] = self.symbol_fft_buf[row].norm() / 1000.0;
            }
        }

        let pass2 = pass_two_llrs(&tone_power, received_limit);
        let Some(aided_bp) = belief_propagation(&pass2, 60, true, None, control) else {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        };
        *hard_errors = aided_bp.hard_errors;
        payload = aided_bp.payload;
        codeword = aided_bp.codeword;

        if !accepts_codeword(2, aided.sync_power, &codeword, &payload, hard_errors)
            || !optional_allowed()
        {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        }

        let channel_resolution = 12000.0 / (self.mode.ds_fft_span as f32);
        let aided_hz = (acquisition_frequency / channel_resolution).round() * channel_resolution
            + best_delta
            + (aided.frequency_hz as f32);
        let aided_dt = refined_offset + ((aided.timing_samples as f32) / down_rate);
        let frame = make_frame(&payload);
        if !suitable_last_try(&frame, aided_hz, aided_dt, &self.reported) {
            return try_quadratic_pass(
                self,
                &mut retry_budget,
                &mut payload,
                &mut codeword,
                hard_errors,
                &mut tone_power,
                snr,
                emit,
                &mut trajectory,
                &mut adaptive_budget,
            );
        }

        *frequency = aided_hz;
        *offset = aided_dt;
        Some(self.finalize_decode(
            frame,
            aided.sync_power,
            false,
            sync_stats,
            do_subtract,
            deep.is_some(),
            *frequency,
            *offset,
            refined_offset,
            best_time,
            received_samples,
            linear_base,
            &tone_power,
            snr,
            emit,
            trajectory,
            fitted_trajectory,
            adaptive_budget,
            control,
        ))
    }

    // -----------------------------------------------------------------------
    // Signal reconstruction
    // -----------------------------------------------------------------------

    fn make_reference(&self, tones: &[i32; CHANNEL_SYMBOLS], frequency: f32) -> Vec<Complex32> {
        let carrier = TAU * frequency / 12000.0;
        let mut phase = 0.0f32;
        let nsps = self.mode.nsps;
        let nsps_f = nsps as f32;

        let mut reference = Vec::with_capacity(CHANNEL_SYMBOLS * nsps);
        for &tone in tones {
            let step = carrier + TAU * (tone as f32) / nsps_f;
            for _ in 0..nsps {
                reference.push(Complex32::from_polar(1.0, phase));
                phase = (phase + step) % TAU;
            }
        }
        reference
    }

    #[allow(clippy::too_many_arguments)]
    fn subtract_reference(
        &mut self,
        reference: &[Complex32],
        offset: f32,
        tones: &[i32; CHANNEL_SYMBOLS],
        seed: &TrackedTrajectory,
        received_samples: usize,
        adaptive_budget: Option<&mut i32>,
        control: Option<&DecodeControl>,
    ) -> bool {
        let start = (offset * 12000.0) as isize;
        let reference_start = if start < 0 { (-start) as usize } else { 0 };
        let signal_start = if start > 0 { start as usize } else { 0 };

        if reference_start >= reference.len() || signal_start >= self.samples.len() {
            return false;
        }

        let count = (reference.len() - reference_start).min(self.samples.len() - signal_start);
        for i in 0..count {
            self.subtract_work[i] =
                reference[reference_start + i].conj() * self.samples[signal_start + i];
        }
        self.subtract_work[count..].fill(Complex32::new(0.0, 0.0));

        self.fft_nmax_fwd
            .process_with_scratch(&mut self.subtract_work, &mut self.scratch);

        for (w, &f) in self
            .subtract_work
            .iter_mut()
            .zip(self.subtract_filter.iter())
        {
            *w *= f;
        }

        // Unscaled inverse FFT (filter was already pre-normalized by 1/N).
        self.fft_nmax_inv
            .process_with_scratch(&mut self.subtract_work, &mut self.scratch);

        let fixed_sample = |i: usize, samples: &[f32], work: &[Complex32]| -> f32 {
            samples[signal_start + i] - 2.0 * (work[i] * reference[reference_start + i]).re
        };

        let received = &self.samples[..received_samples.min(self.samples.len())];
        let complete = start >= 0
            && signal_start + reference.len() <= received.len()
            && seed.epoch_sample >= 0.0
            && seed.epoch_sample + (reference.len() as f64) <= (received.len() as f64);

        if complete {
            if let Some(budget) = adaptive_budget {
                if *budget > 0 && control.is_none_or(|c| c.allow_optional()) {
                    let fixed: Vec<f32> = (0..count)
                        .map(|i| fixed_sample(i, &self.samples, &self.subtract_work))
                        .collect();
                    if !fixed_cancellation_sufficient(
                        &received[signal_start..signal_start + count],
                        &fixed,
                        reference,
                        self.mode.nsps as i32,
                    ) && control.is_none_or(|c| c.allow_optional())
                    {
                        *budget -= 1;
                        let adaptive =
                            propose_adaptive_cancellation(received, tones, seed, control);
                        if !adaptive.residual.is_empty() {
                            let mut baseline = received.to_vec();
                            baseline[signal_start..signal_start + count].copy_from_slice(&fixed);
                            if improves_cancellation(received, &baseline, &adaptive, control) {
                                self.samples[..adaptive.residual.len()]
                                    .copy_from_slice(&adaptive.residual);
                                return true;
                            }
                        }
                    }
                    self.samples[signal_start..signal_start + count].copy_from_slice(&fixed);
                    return true;
                }
            }
        }

        for i in 0..count {
            self.samples[signal_start + i] = fixed_sample(i, &self.samples, &self.subtract_work);
        }
        true
    }

    // -----------------------------------------------------------------------
    // Frame entry point
    // -----------------------------------------------------------------------

    #[allow(clippy::too_many_arguments)]
    fn run<F>(
        &mut self,
        data: &DecodeState,
        position: i32,
        size: i32,
        emit: &mut F,
        tracked_cancellations: &mut usize,
        control: &DecodeControl,
        deferred: Option<&mut DeepSyncWindow>,
    ) -> usize
    where
        F: FnMut(EventVariant),
    {
        if control.is_canceled() {
            return 0;
        }

        let pos = position.max(0) as usize;
        let count = (size.max(0) as usize).min(self.mode.nmax);
        let ring_cap = K_JS8_NTMAX * K_JS8_RX_SAMPLE_RATE;
        if pos >= ring_cap || count == 0 {
            return 0;
        }

        if data.params.sync_stats {
            emit(EventVariant::SyncStart(SyncStart {
                position: pos as i32,
                size: count as i32,
            }));
        }

        self.samples.fill(0.0);
        let available = ring_cap - pos;
        if available < count {
            let first = available;
            let second = count - first;
            for i in 0..first {
                self.samples[i] = f32::from(data.samples.get(pos + i).copied().unwrap_or(0));
            }
            for i in 0..second {
                self.samples[first + i] = f32::from(data.samples.get(i).copied().unwrap_or(0));
            }
        } else {
            for i in 0..count {
                self.samples[i] = f32::from(data.samples.get(pos + i).copied().unwrap_or(0));
            }
        }

        let mut decoded: FrameMap = FrameMap::new();
        self.reported.clear();
        let mut rescue_budget = 32;
        let mut adaptive_budget = 4;
        let mut retry_budget = RetryBudget {
            rescue: if data.params.ldpc_rescue { 4 } else { 0 },
            redemodulation: if data.params.aided_redemodulation {
                2
            } else {
                0
            },
            whitening: if data.params.adaptive_whitening { 4 } else { 0 },
            quadratic: if data.params.quadratic_phase { 3 } else { 0 },
        };
        let k_costas = costas(self.mode.costas_type);
        for pass in 1..=3 {
            if control.is_canceled() {
                break;
            }
            let mut candidates = self.find_candidates(
                data.params.nfa,
                data.params.nfb,
                Some(control),
                CandidateSearch::Ordinary,
            );
            if candidates.is_empty() {
                break;
            }
            let preferred = data.params.nfqso as f32;
            candidates.sort_by(|a, b| {
                let da = (a.frequency - preferred).abs();
                let db = (b.frequency - preferred).abs();
                if da < 10.0 && db >= 10.0 {
                    std::cmp::Ordering::Less
                } else if db < 10.0 && da >= 10.0 {
                    std::cmp::Ordering::Greater
                } else {
                    da.total_cmp(&db)
                        .then_with(|| a.frequency.total_cmp(&b.frequency))
                }
            });
            self.prepare_baseband();
            let subtract = pass < 3;
            let mut changed = false;
            for candidate in candidates {
                if control.is_canceled() {
                    break;
                }
                let mut frequency = candidate.frequency;
                let mut offset = candidate.offset;
                let mut hard_errors = -1;
                let mut snr = 0.0f32;
                let result = self.attempt_decode(
                    data.params.sync_stats,
                    subtract,
                    &mut frequency,
                    &mut offset,
                    &mut hard_errors,
                    &mut snr,
                    &mut rescue_budget,
                    emit,
                    SymbolTracking::Disabled,
                    count,
                    None,
                    Some(control),
                    None,
                    data.params.coherent_likelihood,
                    if data.params.adaptive_sic {
                        Some(&mut adaptive_budget)
                    } else {
                        None
                    },
                    Some(&mut retry_budget),
                );
                let Some(res) = result else {
                    continue;
                };
                changed |= res.subtracted;
                let rounded_snr = snr.round() as i32;
                let frame_key = res.frame;
                match decoded.get_mut(&frame_key) {
                    Some(existing) if *existing >= rounded_snr => continue,
                    Some(existing) => {
                        *existing = rounded_snr;
                    }
                    None => {
                        decoded.insert(frame_key.clone(), rounded_snr);
                    }
                }
                emit(EventVariant::Decoded(Decoded {
                    utc: data.params.utc,
                    drift_ms: 0,
                    capture_drift_ms: 0,
                    snr: rounded_snr,
                    xdt: offset - self.mode.start_seconds,
                    frequency,
                    data: frame_key.text.clone(),
                    frame_type: frame_key.frame_type,
                    quality: 1.0 - (hard_errors as f32) / 60.0,
                    mode: self.mode.event_mode,
                    tracking_used: false,
                    after_tracked_sic: false,
                }));
                self.reported.push(ReportedFrame {
                    frequency,
                    offset,
                    frame: frame_key,
                });
            }
            if !changed {
                break;
            }
        }
        // Optional symbol tracking pass
        if matches!(
            data.params.symbol_tracking,
            SymbolTracking::Frequency | SymbolTracking::Timing | SymbolTracking::Both
        ) {
            let mut pending: Vec<(Frame, TrackedTrajectory)> = Vec::new();
            let mut tracking_pass =
                |decoder: &mut Self,
                 after_cancellation: bool,
                 pending: &mut Vec<(Frame, TrackedTrajectory)>| {
                    if !control.allow_optional() {
                        return;
                    }
                    let candidates = decoder.find_candidates(
                        data.params.nfa,
                        data.params.nfb,
                        Some(control),
                        CandidateSearch::Tracking,
                    );
                    if !control.allow_optional() {
                        return;
                    }
                    decoder.prepare_baseband();
                    let mut tracking_budget = 8;
                    let mut tracking_rescue_budget = 8;
                    for candidate in candidates {
                        if !control.allow_optional() {
                            return;
                        }
                        let nominal_start = (candidate.offset + decoder.mode.start_seconds)
                            * (K_JS8_RX_SAMPLE_RATE as f32);
                        let margin = (8 * decoder.mode.downsample_factor) as f32;
                        let nsps_f = decoder.mode.nsps as f32;
                        if nominal_start + nsps_f / 2.0 < margin
                            || nominal_start - nsps_f / 2.0
                                + (CHANNEL_SYMBOLS as f32) * nsps_f
                                + margin
                                > (count as f32)
                        {
                            continue;
                        }
                        if tracking_budget <= 0 {
                            break;
                        }
                        for bin_shift in [0.0f32, -0.5, 0.5] {
                            if !control.allow_optional() || tracking_budget <= 0 {
                                break;
                            }
                            let mut frequency =
                                candidate.frequency + bin_shift * (12000.0 / nsps_f);
                            if !(100.0..=4910.0).contains(&frequency) {
                                continue;
                            }
                            tracking_budget -= 1;
                            let mut offset = candidate.offset;
                            let mut snr = 0.0f32;
                            let mut hard_errors = -1;
                            let mut trajectory: Option<TrackedTrajectory> = None;
                            let want_traj = data.params.tracked_sic && !after_cancellation;
                            let result = decoder.attempt_decode(
                                data.params.sync_stats,
                                false,
                                &mut frequency,
                                &mut offset,
                                &mut hard_errors,
                                &mut snr,
                                &mut tracking_rescue_budget,
                                emit,
                                data.params.symbol_tracking,
                                count,
                                if want_traj {
                                    Some(&mut trajectory)
                                } else {
                                    None
                                },
                                Some(control),
                                None,
                                data.params.coherent_likelihood,
                                None,
                                None,
                            );
                            let Some(res) = result else {
                                continue;
                            };
                            if decoded.contains_key(&res.frame) {
                                break;
                            }
                            let rounded_snr = snr.round() as i32;
                            let frame_key = res.frame;
                            decoded.insert(frame_key.clone(), rounded_snr);
                            emit(EventVariant::Decoded(Decoded {
                                utc: data.params.utc,
                                drift_ms: 0,
                                capture_drift_ms: 0,
                                snr: rounded_snr,
                                xdt: offset - decoder.mode.start_seconds,
                                frequency,
                                data: frame_key.text.clone(),
                                frame_type: frame_key.frame_type,
                                quality: 1.0 - (hard_errors as f32) / 60.0,
                                mode: decoder.mode.event_mode,
                                tracking_used: true,
                                after_tracked_sic: after_cancellation,
                            }));
                            if let Some(traj) = trajectory {
                                pending.push((frame_key, traj));
                            }
                            break;
                        }
                    }
                };
            tracking_pass(self, false, &mut pending);
            if data.params.tracked_sic && data.params.symbol_tracking == SymbolTracking::Both {
                let mut changed = false;
                let mut cancellation_budget = 2;
                for (frame, trajectory) in &pending {
                    if !control.allow_optional() || cancellation_budget <= 0 {
                        break;
                    }
                    cancellation_budget -= 1;
                    let mut tones = [0i32; CHANNEL_SYMBOLS];
                    if legacy_encode(frame.frame_type, k_costas, &frame.text, &mut tones).is_err() {
                        continue;
                    }
                    let reference =
                        make_tracked_reference(&tones, trajectory, count, Some(control));
                    if reference.is_empty() {
                        continue;
                    }
                    let residual = cancel_tracked_reference(
                        &self.samples[..count],
                        &reference,
                        self.mode.nsps as i32,
                        Some(control),
                    );
                    if residual.residual.is_empty() || !control.allow_optional() {
                        continue;
                    }
                    self.samples[..residual.residual.len()].copy_from_slice(&residual.residual);
                    *tracked_cancellations += 1;
                    changed = true;
                }
                if changed {
                    tracking_pass(self, true, &mut pending);
                }
            }
        }
        let decoded_count = decoded.len();
        if let Some(window) = deferred {
            if !control.is_canceled() {
                window.count = count;
                window.decoded = decoded;
            }
        }
        decoded_count
    }
    fn deep_sync<F>(
        &mut self,
        data: &DecodeState,
        window: &mut DeepSyncWindow,
        emit: &mut F,
        control: &DecodeControl,
    ) -> usize
    where
        F: FnMut(EventVariant),
    {
        let available = self
            .mode
            .ds_fft_out
            .min(window.count / self.mode.downsample_factor);
        if available < 43 * self.mode.downsample_sps || !control.allow_optional() {
            return 0;
        }
        let low = data.params.nfa.max(100);
        let high = data.params.nfb.min(4910);
        if low >= high {
            return 0;
        }
        let seeds = self.find_candidates(low, high, Some(control), CandidateSearch::Deep);
        if seeds.is_empty() || !control.allow_optional() {
            return 0;
        }
        let k_costas = costas(self.mode.costas_type);
        let Some(reference) = CoherentCostasReference::make(self.mode.downsample_sps, k_costas)
        else {
            return 0;
        };
        self.prepare_baseband();
        let resolution = 12000.0 / (self.mode.ds_fft_span as f32);
        let down_rate = 12000.0 / (self.mode.downsample_factor as f32);
        let tone_hz = f64::from(down_rate) / (self.mode.downsample_sps as f64);
        struct Hypothesis {
            seed_frequency: f32,
            frequency: f64,
            peak: CoherentCostasPeak,
        }
        let mut peaks: Vec<Hypothesis> = Vec::with_capacity(seeds.len());
        for seed in seeds {
            if !control.allow_optional() {
                return 0;
            }
            self.extract_channel(seed.frequency);
            let center = f64::from((seed.frequency / resolution).round() * resolution);
            let start = ((seed.offset + self.mode.start_seconds) * down_rate).round() as i32;
            if let Some(peak) = reference.search(
                &self.channel[..available],
                start,
                f64::from(down_rate),
                f64::from(low) - center,
                f64::from(high) - center,
                control,
            ) {
                if peak.support >= DEEP_SYNC_SUPPORT {
                    peaks.push(Hypothesis {
                        seed_frequency: seed.frequency,
                        frequency: center + peak.frequency_offset_hz,
                        peak,
                    });
                }
            }
        }
        peaks.sort_by(|a, b| b.peak.support.total_cmp(&a.peak.support));
        let mut attempted: Vec<Hypothesis> = Vec::with_capacity(DEEP_SYNC_DECODE_LIMIT);
        let mut added = 0usize;
        for hypothesis in peaks {
            if attempted.len() == DEEP_SYNC_DECODE_LIMIT || !control.allow_optional() {
                break;
            }
            let duplicate = attempted.iter().any(|other| {
                (hypothesis.frequency - other.frequency).abs() < tone_hz / 4.0
                    && (hypothesis.peak.frame_start - other.peak.frame_start).abs()
                        <= (self.mode.quarter_symbol as i32)
            });
            if duplicate {
                continue;
            }
            let mut frequency = hypothesis.seed_frequency;
            let mut offset = 0.0f32;
            let mut snr = 0.0f32;
            let mut hard_errors = -1;
            let mut no_rescue = 0;
            let frame = self.attempt_decode(
                false,
                false,
                &mut frequency,
                &mut offset,
                &mut hard_errors,
                &mut snr,
                &mut no_rescue,
                emit,
                SymbolTracking::Disabled,
                window.count,
                None,
                Some(control),
                Some(&hypothesis.peak),
                data.params.coherent_likelihood,
                None,
                None,
            );
            attempted.push(hypothesis);
            let Some(res) = frame else {
                continue;
            };
            if !control.allow_optional() {
                break;
            }
            let rounded_snr = snr.round() as i32;
            if window.decoded.contains_key(&res.frame) {
                continue;
            }
            let frame_key = res.frame;
            window.decoded.insert(frame_key.clone(), rounded_snr);
            added += 1;
            emit(EventVariant::Decoded(Decoded {
                utc: data.params.utc,
                drift_ms: 0,
                capture_drift_ms: 0,
                snr: rounded_snr,
                xdt: offset - self.mode.start_seconds,
                frequency,
                data: frame_key.text,
                frame_type: frame_key.frame_type,
                quality: 1.0 - (hard_errors as f32) / 60.0,
                mode: self.mode.event_mode,
                tracking_used: false,
                after_tracked_sic: false,
            }));
        }
        added
    }
}
// ---------------------------------------------------------------------------
// Public entry points (legacy_decode, decode_with_control, legacy_encode)
// ---------------------------------------------------------------------------
struct SubmodeSet {
    a: Option<Box<ChannelDecoder>>,
    b: Option<Box<ChannelDecoder>>,
    c: Option<Box<ChannelDecoder>>,
    e: Option<Box<ChannelDecoder>>,
    i: Option<Box<ChannelDecoder>>,
}
/// Encodes a 12-character JS8 frame string and 3-bit flag field into a 79-symbol 8-FSK tone sequence.
pub fn legacy_decode<F>(state: &DecodeState, emit: F) -> usize
where
    F: FnMut(EventVariant),
{
    decode_with_control(state, emit, &DecodeControl::default())
}
/// Runs the multi-pass JS8 weak-signal passband decoder over `state`, emitting [`crate::events::EventVariant`] items to `on_event`.
pub fn decode_with_control<F>(
    state: &DecodeState,
    mut emit_fn: F,
    requested: &DecodeControl,
) -> usize
where
    F: FnMut(EventVariant),
{
    thread_local! {
    static DECODERS: RefCell<SubmodeSet> = const {
    std::cell::RefCell::new(SubmodeSet {
    a: None,
    b: None,
    c: None,
    e: None,
    i: None,
    })
    };
    }
    let mut tracked_cancellations = 0usize;
    let canceled = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let skipped = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let control = if requested.cancel_requested.is_some() || requested.optional_allowed.is_some() {
        let req_cancel = requested.clone();
        let canc_flag = std::sync::Arc::clone(&canceled);
        let req_opt = requested.clone();
        let skip_flag = std::sync::Arc::clone(&skipped);
        DecodeControl {
            cancel_requested: Some(std::sync::Arc::new(move || {
                let is_c = canc_flag.load(std::sync::atomic::Ordering::Relaxed)
                    || req_cancel.is_canceled();
                canc_flag.store(is_c, std::sync::atomic::Ordering::Relaxed);
                is_c
            })),
            optional_allowed: Some(std::sync::Arc::new(move || {
                if !skip_flag.load(std::sync::atomic::Ordering::Relaxed)
                    && !req_opt.allow_optional()
                {
                    skip_flag.store(true, std::sync::atomic::Ordering::Relaxed);
                }
                !skip_flag.load(std::sync::atomic::Ordering::Relaxed)
            })),
        }
    } else {
        DecodeControl::default()
    };
    let submodes = state.params.nsubmodes;
    let mut total = 0usize;
    let mut deep_a = DeepSyncWindow::default();
    let mut deep_b = DeepSyncWindow::default();
    let mut deep_c = DeepSyncWindow::default();
    let mut deep_e = DeepSyncWindow::default();
    let mut deep_i = DeepSyncWindow::default();
    emit_fn(EventVariant::DecodeStarted(DecodeStarted { submodes }));
    DECODERS.with(|cell| {
        let mut set = cell.borrow_mut();
        let mut planner = FftPlanner::<f32>::new();
        let mut real_planner = RealFftPlanner::<f32>::new();
        let mut run_mode = |slot: &mut Option<Box<ChannelDecoder>>,
                            profile: ModeProfile,
                            pos: i32,
                            sz: i32,
                            deferred: &mut DeepSyncWindow|
         -> usize {
            if (submodes & (1 << profile.bit_index)) == 0 {
                return 0;
            }
            let dec = slot.get_or_insert_with(|| {
                Box::new(ChannelDecoder::new(
                    profile,
                    &mut planner,
                    &mut real_planner,
                ))
            });
            dec.run(
                state,
                pos,
                sz,
                &mut emit_fn,
                &mut tracked_cancellations,
                &control,
                if state.params.deep_sync {
                    Some(deferred)
                } else {
                    None
                },
            )
        };
        total += run_mode(
            &mut set.i,
            PROFILE_I,
            state.params.kpos_i,
            state.params.ksz_i,
            &mut deep_i,
        );
        total += run_mode(
            &mut set.e,
            PROFILE_E,
            state.params.kpos_e,
            state.params.ksz_e,
            &mut deep_e,
        );
        total += run_mode(
            &mut set.c,
            PROFILE_C,
            state.params.kpos_c,
            state.params.ksz_c,
            &mut deep_c,
        );
        total += run_mode(
            &mut set.b,
            PROFILE_B,
            state.params.kpos_b,
            state.params.ksz_b,
            &mut deep_b,
        );
        total += run_mode(
            &mut set.a,
            PROFILE_A,
            state.params.kpos_a,
            state.params.ksz_a,
            &mut deep_a,
        );
        if state.params.deep_sync {
            let mut finish = |slot: &mut Option<Box<ChannelDecoder>>,
                              window: &mut DeepSyncWindow| {
                if window.count > 0 {
                    if let Some(dec) = slot.as_deref_mut() {
                        total += dec.deep_sync(state, window, &mut emit_fn, &control);
                    }
                }
            };
            finish(&mut set.i, &mut deep_i);
            finish(&mut set.e, &mut deep_e);
            finish(&mut set.c, &mut deep_c);
            finish(&mut set.b, &mut deep_b);
            finish(&mut set.a, &mut deep_a);
        }
    });
    let _ = control.is_canceled();
    emit_fn(EventVariant::DecodeFinished(DecodeFinished {
        decoded: total,
        tracked_cancellations,
        optional_work_skipped: skipped.load(std::sync::atomic::Ordering::Relaxed),
        canceled: canceled.load(std::sync::atomic::Ordering::Relaxed),
    }));
    total
}
/// Encodes a 12-character JS8 frame (type in 0..=7) into 79 8-FSK tones (0..=7),
/// inserting the 3 Costas sync arrays, 12-bit CRC, and 87 LDPC parity bits.
pub fn legacy_encode(
    frame_type: i32,
    costas: &CostasArray,
    message: &str,
    tones: &mut [i32; CHANNEL_SYMBOLS],
) -> Result<(), &'static str> {
    let msg_bytes = message.as_bytes();
    if msg_bytes.len() < FRAME_CHARACTERS {
        return Err("Message shorter than 12 characters");
    }
    for &ch in &msg_bytes[..FRAME_CHARACTERS] {
        if word_for(ch) == 0xFF {
            return Err("Invalid character in message");
        }
    }
    let mut bytes = [0u8; 11];
    let mut i = 0;
    let mut j = 0;
    while i < FRAME_CHARACTERS {
        let word = (u32::from(word_for(msg_bytes[i])) << 18)
            | (u32::from(word_for(msg_bytes[i + 1])) << 12)
            | (u32::from(word_for(msg_bytes[i + 2])) << 6)
            | u32::from(word_for(msg_bytes[i + 3]));
        bytes[j] = (word >> 16) as u8;
        bytes[j + 1] = (word >> 8) as u8;
        bytes[j + 2] = word as u8;
        i += 4;
        j += 3;
    }

    bytes[9] = ((frame_type as u8) & 0x07) << 5;
    let crc = crc12(&bytes);
    bytes[9] |= ((crc >> 7) & 0x1F) as u8;
    bytes[10] = ((crc & 0x7F) << 1) as u8;
    for (block, array) in costas.iter().enumerate() {
        let base = block * 36;
        for (col, &tone) in array.iter().enumerate() {
            tones[base + col] = i32::from(tone);
        }
    }
    let mut parity_idx = 7usize;
    let mut data_idx = 43usize;
    let mut bit_count = 0usize;
    let mut byte_index = 0usize;
    let mut byte_mask: u8 = 0x80;
    let mut parity_word: u8 = 0;
    let mut data_word: u8 = 0;
    for row in 0..PAYLOAD_BITS {
        let mut parity = false;
        for col in 0..PAYLOAD_BITS {
            let message_bit = (bytes[col / 8] & (1u8 << (7 - (col % 8)))) != 0;
            parity ^= parity_bit(row, col) && message_bit;
        }
        parity_word = (parity_word << 1) | u8::from(parity);
        data_word = (data_word << 1) | u8::from((bytes[byte_index] & byte_mask) != 0);
        if byte_mask == 1 {
            byte_index += 1;
            byte_mask = 0x80;
        } else {
            byte_mask >>= 1;
        }
        bit_count += 1;
        if bit_count == 3 {
            tones[parity_idx] = i32::from(parity_word);
            tones[data_idx] = i32::from(data_word);
            parity_idx += 1;
            data_idx += 1;
            parity_word = 0;
            data_word = 0;
            bit_count = 0;
        }
    }
    Ok(())
}
