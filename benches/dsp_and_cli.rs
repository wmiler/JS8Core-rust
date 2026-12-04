//! Dedicated Cargo benchmark suite for `js8core` DSP and `js8cli` end-to-end throughput.
//!
//! Run with:
//!   cargo bench
//! (Build `js8cli` in release mode first with `cargo build --release` to include the CLI table.)

use std::env;
use std::f64::consts::TAU;
use std::fs;
use std::hint::black_box;
use std::path::PathBuf;
use std::process::Command;
use std::time::{Duration, Instant};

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
const ITERATIONS: usize = 5;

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

fn cli_name_for(id: SubmodeId) -> &'static str {
    match id {
        SubmodeId::A => "normal",
        SubmodeId::B => "fast",
        SubmodeId::C => "turbo",
        SubmodeId::E => "slow",
        SubmodeId::I => "ultra",
    }
}

fn measure_stats<F: FnMut()>(iters: usize, mut f: F) -> (Duration, Duration, Duration) {
    let mut min_d = Duration::MAX;
    let mut max_d = Duration::ZERO;
    let mut total = Duration::ZERO;

    for _ in 0..iters {
        let t0 = Instant::now();
        f();
        let dt = t0.elapsed();
        min_d = min_d.min(dt);
        max_d = max_d.max(dt);
        total += dt;
    }

    let avg = total / (iters as u32);
    (min_d, avg, max_d)
}

fn is_bencher_mode() -> bool {
    env::args().any(|a| a == "bencher" || a == "--output-format=bencher")
}

fn emit_bencher_line(name: &str, avg: Duration, min_d: Duration, max_d: Duration) {
    let ns = avg.as_nanos();
    let spread = max_d.saturating_sub(min_d).as_nanos() / 2;
    println!("test {name} ... bench: {ns} ns/iter (+/- {spread})");
}

fn bench_dsp_submodes() {
    println!();
    println!("=== js8core DSP & Decoder Benchmark ({ITERATIONS} iterations/submode) ===");
    println!(
        "{:<8} | {:>6} | {:>10} | {:>11} | {:>11} | {:>11} | {:>10}",
        "Submode", "Period", "TX+Mod Avg", "Clean Avg", "AWGN Min", "AWGN Avg", "Realtime X"
    );
    println!("{}", "-".repeat(82));

    let mut state = DecodeState {
        samples: vec![0i16; RING_FRAMES],
        params: DecodeParams::default(),
        drift_ms_at_capture: 0,
    };

    for mode in submodes() {
        let submode_val = submode_value_for(mode.id);
        let built = build_message_frames(
            "W1AW",
            "FN31",
            "",
            "BENCHMARK 73",
            false,
            false,
            submode_val,
        );
        let frame = &built.frames[0];
        let sync = costas(if mode.id == SubmodeId::A {
            CostasType::Original
        } else {
            CostasType::Modified
        });

        let period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
        let mut clean_pcm = vec![0i16; period_samples];

        // 1. TX Encode + Modulate
        let (_, tx_avg, _) = measure_stats(ITERATIONS, || {
            let mut tones = [0i32; JS8_NUM_SYMBOLS];
            legacy_encode(
                black_box(frame.flags),
                sync,
                black_box(&frame.text),
                &mut tones,
            )
            .expect("legacy_encode");

            let mut modulator = Modulator::new();
            modulator.start(
                &tones,
                ModulatorConfig {
                    symbol_samples: mode.symbol_samples,
                    start_delay_ms: mode.start_delay_ms,
                    period_ms: mode.tx_seconds * 1000,
                    audio_frequency_hz: 1500.0,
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
            black_box(&clean_pcm);
        });

        // Configure DecodeParams window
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
        // Warm up FFT plans
        decode_with_control(&state, |_| {}, &control);

        // 2. Clean RX Decode
        let (_, clean_avg, _) = measure_stats(ITERATIONS, || {
            let mut hits = 0usize;
            decode_with_control(
                &state,
                |ev| {
                    if matches!(ev, EventVariant::Decoded(_)) {
                        hits += 1;
                    }
                },
                &control,
            );
            assert!(hits >= 1, "expected clean decode for {}", mode.name);
        });

        // 3. 0 dB AWGN RX Decode
        let mut rng = DeterministicAwgn::new(0x1234_5678_9ABC_DEF0 + (mode.id as u64));
        let signal_amp = 4_000.0f64;
        let noise_sigma = 4_381.0f64;
        for (i, dst) in state.samples[..period_samples].iter_mut().enumerate() {
            let sig = (f64::from(clean_pcm[i]) / 16_384.0) * signal_amp;
            let noisy = sig + noise_sigma * rng.next_normal();
            *dst = noisy.round().clamp(-32_768.0, 32_767.0) as i16;
        }

        let (awgn_min, awgn_avg, _) = measure_stats(ITERATIONS, || {
            let mut hits = 0usize;
            decode_with_control(
                &state,
                |ev| {
                    if matches!(ev, EventVariant::Decoded(_)) {
                        hits += 1;
                    }
                },
                &control,
            );
            assert!(hits >= 1, "expected AWGN decode for {}", mode.name);
        });

        let realtime_x = (mode.tx_seconds as f64) / awgn_avg.as_secs_f64();
        println!(
            "{:<8} | {:>5}s | {:>8.2}ms | {:>9.2}ms | {:>9.2}ms | {:>9.2}ms | {:>9.1}x",
            mode.name,
            mode.tx_seconds,
            tx_avg.as_secs_f64() * 1000.0,
            clean_avg.as_secs_f64() * 1000.0,
            awgn_min.as_secs_f64() * 1000.0,
            awgn_avg.as_secs_f64() * 1000.0,
            realtime_x,
        );

        if is_bencher_mode() {
            let slug = mode.name.to_lowercase();
            emit_bencher_line(&format!("dsp_{slug}_tx_mod"), tx_avg, tx_avg, tx_avg);
            emit_bencher_line(
                &format!("dsp_{slug}_rx_clean"),
                clean_avg,
                clean_avg,
                clean_avg,
            );
            emit_bencher_line(&format!("dsp_{slug}_rx_awgn"), awgn_avg, awgn_min, awgn_avg);
        }
    }
}

fn find_js8cli_binary() -> Option<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let release_bin = manifest_dir.join("target").join("release").join("js8cli");
    if release_bin.is_file() {
        return Some(release_bin);
    }
    let debug_bin = manifest_dir.join("target").join("debug").join("js8cli");
    if debug_bin.is_file() {
        return Some(debug_bin);
    }
    None
}

fn bench_js8cli_end_to_end() {
    let Some(bin_path) = find_js8cli_binary() else {
        println!();
        println!(
            "Skipping js8cli end-to-end process benchmark (run `cargo build --release` first)."
        );
        return;
    };

    println!();
    println!(
        "=== js8cli End-to-End Binary Benchmark ({}) ===",
        bin_path.display()
    );
    println!(
        "{:<8} | {:>6} | {:>11} | {:>11} | {:>10}",
        "Submode", "Period", "CLI TX Wall", "CLI RX Wall", "Realtime X"
    );
    println!("{}", "-".repeat(58));

    let temp_dir = env::temp_dir();
    for mode in submodes() {
        let cli_mode = cli_name_for(mode.id);
        let pcm_path = temp_dir.join(format!("js8core_bench_{cli_mode}.raw"));
        let pcm_str = pcm_path.to_string_lossy().into_owned();

        // 1. CLI TX Wall Time
        let t_tx = Instant::now();
        let tx_out = Command::new(&bin_path)
            .args([
                "--mode",
                "tx",
                "--call",
                "W1AW",
                "--grid",
                "FN31",
                "--submode",
                cli_mode,
                "--freq",
                "1500",
                "--text",
                "BENCHMARK 73",
                "--out",
                &pcm_str,
            ])
            .output()
            .expect("spawn js8cli --mode tx");
        let tx_elapsed = t_tx.elapsed();
        assert!(tx_out.status.success(), "js8cli TX failed for {cli_mode}");
        // 2. CLI RX Wall Time (subtract 500ms EOF flush sleep in run_rx)
        let t_rx = Instant::now();
        let rx_out = Command::new(&bin_path)
            .args([
                "--mode",
                "rx",
                "--submode",
                cli_mode,
                "--align-cycle",
                "--in",
                &pcm_str,
            ])
            .output()
            .expect("spawn js8cli --mode rx");
        let rx_total = t_rx.elapsed();
        let _ = fs::remove_file(&pcm_path);
        assert!(rx_out.status.success(), "js8cli RX failed for {cli_mode}");
        let stdout = String::from_utf8_lossy(&rx_out.stdout);
        assert!(
            stdout.contains("BENCHMARK 73"),
            "expected decoded spot for {cli_mode}, got {stdout:?}"
        );
        let rx_active = rx_total.saturating_sub(Duration::from_millis(500));
        let rt_x = (mode.tx_seconds as f64) / rx_active.as_secs_f64().max(1e-6);
        println!(
            "{:<8} | {:>5}s | {:>9.2}ms | {:>9.2}ms | {:>9.1}x",
            mode.name,
            mode.tx_seconds,
            tx_elapsed.as_secs_f64() * 1000.0,
            rx_active.as_secs_f64() * 1000.0,
            rt_x,
        );

        if is_bencher_mode() {
            emit_bencher_line(
                &format!("cli_{cli_mode}_tx"),
                tx_elapsed,
                tx_elapsed,
                tx_elapsed,
            );
            emit_bencher_line(
                &format!("cli_{cli_mode}_rx"),
                rx_active,
                rx_active,
                rx_active,
            );
        }
    }
    println!();
}
fn main() {
    bench_dsp_submodes();
    bench_js8cli_end_to_end();
}
