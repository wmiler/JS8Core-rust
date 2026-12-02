//! Release-mode performance benchmark across all five JS8 submodes (A, B, C, E, I).
//! Run with:
//!   cargo test --release --test bench_submodes -- --nocapture

use std::f64::consts::TAU;
use std::time::Instant;

use js8core::decode_control::DecodeControl;
use js8core::decoder::legacy_decoder::{decode_with_control, legacy_encode};
use js8core::decoder_state::{DecodeParams, DecodeState, K_JS8_NTMAX};
use js8core::events::EventVariant;
use js8core::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use js8core::protocol::costas::{CostasType, costas};
use js8core::protocol::submode::{SubmodeId, submodes};
use js8core::protocol::varicode::build_message_frames;
use js8core::tx::modulator::{Modulator, ModulatorConfig};
use js8core::types::SymbolTracking;

const RING_FRAMES: usize = K_JS8_NTMAX * (JS8_RX_SAMPLE_RATE as usize);

struct DeterministicAwgn {
    state: u64,
}

impl DeterministicAwgn {
    fn new(seed: u64) -> Self {
        Self { state: seed.max(1) }
    }

    fn next_normal(&mut self) -> f64 {
        let mut next_u = || {
            let mut x = self.state;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.state = x;
            ((x >> 11) as f64 + 0.5) / ((1u64 << 53) as f64)
        };
        let u1 = next_u().max(1e-12);
        let u2 = next_u();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }
}

fn submode_value_for(id: SubmodeId) -> i32 {
    match id {
        SubmodeId::A => 0,
        SubmodeId::B => 1,
        SubmodeId::C => 2,
        SubmodeId::E => 4,
        SubmodeId::I => 8,
    }
}

#[test]
fn benchmark_all_submodes_release() {
    let audio_freq_hz = 1500.0;
    let message_text = "BENCHMARK 73";

    println!();
    println!(
        "{:<8} | {:>6} | {:>10} | {:>11} | {:>11} | {:>10}",
        "Submode", "Period", "TX+Mod", "Clean Dec", "AWGN Dec", "Realtime X"
    );
    println!("{}", "-".repeat(72));

    let mut state = DecodeState {
        samples: vec![0i16; RING_FRAMES],
        params: DecodeParams {
            nfa: 200,
            nfb: 2500,
            nfqso: 1500,
            symbol_tracking: SymbolTracking::Both,
            tracked_sic: true,
            deep_sync: true,
            coherent_likelihood: true,
            adaptive_sic: true,
            ldpc_rescue: true,
            aided_redemodulation: true,
            adaptive_whitening: true,
            quadratic_phase: true,
            ..Default::default()
        },
        drift_ms_at_capture: 0,
    };

    for mode in submodes() {
        let submode_val = submode_value_for(mode.id);
        let built =
            build_message_frames("W1AW", "FN31", "", message_text, false, false, submode_val);
        let frame = &built.frames[0];
        let sync = costas(if mode.id == SubmodeId::A {
            CostasType::Original
        } else {
            CostasType::Modified
        });

        let period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
        let mut clean_pcm = vec![0i16; period_samples];

        // 1. Benchmark Encode + Modulate
        let t_tx = Instant::now();
        let mut tones = [0i32; JS8_NUM_SYMBOLS];
        legacy_encode(frame.flags, sync, &frame.text, &mut tones)
            .expect("legacy_encode should succeed");

        let mut modulator = Modulator::new();
        modulator.start(
            &tones,
            ModulatorConfig {
                symbol_samples: mode.symbol_samples,
                start_delay_ms: mode.start_delay_ms,
                period_ms: mode.tx_seconds * 1000,
                audio_frequency_hz: audio_freq_hz,
                tx_delay_s: 0.0,
                tuning: false,
                vox_lead_ms: 0,
                playback_epoch_ms: Some(0),
            },
        );
        for dst in clean_pcm.iter_mut() {
            let s = modulator.next_sample() * 16_384.0;
            *dst = s.round().clamp(-32_768.0, 32_767.0) as i16;
        }
        let tx_elapsed = t_tx.elapsed();

        // Configure DecodeParams window for this submode
        state.samples.fill(0);
        state.samples[..period_samples].copy_from_slice(&clean_pcm);
        state.params = DecodeParams {
            nfa: 200,
            nfb: 2500,
            nfqso: 1500,
            nsubmodes: 1 << (mode.id as i32),
            kin: period_samples as i32,
            newdat: true,
            symbol_tracking: SymbolTracking::Both,
            tracked_sic: true,
            deep_sync: true,
            coherent_likelihood: true,
            adaptive_sic: true,
            ldpc_rescue: true,
            aided_redemodulation: true,
            adaptive_whitening: true,
            quadratic_phase: true,
            ..Default::default()
        };
        match mode.id {
            SubmodeId::A => {
                state.params.kpos_a = 0;
                state.params.ksz_a = period_samples as i32;
            }
            SubmodeId::B => {
                state.params.kpos_b = 0;
                state.params.ksz_b = period_samples as i32;
            }
            SubmodeId::C => {
                state.params.kpos_c = 0;
                state.params.ksz_c = period_samples as i32;
            }
            SubmodeId::E => {
                state.params.kpos_e = 0;
                state.params.ksz_e = period_samples as i32;
            }
            SubmodeId::I => {
                state.params.kpos_i = 0;
                state.params.ksz_i = period_samples as i32;
            }
        }

        let control = DecodeControl::default();

        // Warm-up run (initializes thread-local FFT plans)
        decode_with_control(&state, |_| {}, &control);

        // 2. Benchmark Clean Decode (average of 3 runs)
        let mut clean_decoded = 0usize;
        let t_clean = Instant::now();
        for _ in 0..3 {
            decode_with_control(
                &state,
                |ev| {
                    if matches!(ev, EventVariant::Decoded(_)) {
                        clean_decoded += 1;
                    }
                },
                &control,
            );
        }
        let clean_avg = t_clean.elapsed() / 3;
        assert!(
            clean_decoded >= 3,
            "expected clean decode for {}",
            mode.name
        );

        // 3. Benchmark 0 dB AWGN Decode (average of 3 runs)
        let mut rng = DeterministicAwgn::new(0x1234_5678_9ABC_DEF0 + (mode.id as u64));
        let signal_amp = 4_000.0f64;
        let noise_sigma = 4_381.0f64;
        for (i, dst) in state.samples[..period_samples].iter_mut().enumerate() {
            let sig = (f64::from(clean_pcm[i]) / 16_384.0) * signal_amp;
            let noisy = sig + noise_sigma * rng.next_normal();
            *dst = noisy.round().clamp(-32_768.0, 32_767.0) as i16;
        }

        let mut awgn_decoded = 0usize;
        let t_awgn = Instant::now();
        for _ in 0..3 {
            decode_with_control(
                &state,
                |ev| {
                    if matches!(ev, EventVariant::Decoded(_)) {
                        awgn_decoded += 1;
                    }
                },
                &control,
            );
        }
        let awgn_avg = t_awgn.elapsed() / 3;
        assert!(awgn_decoded >= 3, "expected AWGN decode for {}", mode.name);

        let realtime_x = (mode.tx_seconds as f64) / awgn_avg.as_secs_f64();
        println!(
            "{:<8} | {:>5}s | {:>8.2}ms | {:>9.2}ms | {:>9.2}ms | {:>9.1}x",
            mode.name,
            mode.tx_seconds,
            tx_elapsed.as_secs_f64() * 1000.0,
            clean_avg.as_secs_f64() * 1000.0,
            awgn_avg.as_secs_f64() * 1000.0,
            realtime_x,
        );
    }
    println!();
}
