//! Full end-to-end integration test:
//! `build_message_frames` -> `legacy_encode` -> `Modulator` -> `Js8Engine::submit_capture` -> `EventVariant::Decoded` -> `unpack_data_message`

use std::f64::consts::TAU;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, SystemTime};

use js8core::decoder::legacy_decoder::legacy_encode;
use js8core::engine::clock_math::{phase_ms, unix_ms};
use js8core::engine::{EngineCallbacks, EngineConfig, EngineDependencies, make_engine};
use js8core::events::{Decoded, EventVariant};
use js8core::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use js8core::protocol::costas::{CostasType, costas};
use js8core::protocol::submode::{SubmodeId, find as find_submode};
use js8core::protocol::varicode::{
    build_message_frames, unpack_compound_message, unpack_data_message, unpack_fast_data_message,
    unpack_heartbeat_message,
};
use js8core::traits::AudioInputBuffer;
use js8core::tx::modulator::{Modulator, ModulatorConfig};
use js8core::types::{AudioFormat, SampleType, SymbolTracking};

#[test]
fn encode_modulate_capture_and_decode_roundtrip() {
    // Use JS8 Turbo (Submode C = 2, 6-second period, 600 samples/symbol, 100 ms start delay)
    let submode_val = 2;
    let mode = find_submode(SubmodeId::C).expect("Submode C exists");
    let audio_freq_hz = 1500.0;
    let message_text = "HELLO RUST 73";

    // 1. Frame the message using the JS8 Varicode protocol layer
    let built = build_message_frames("W1AW", "FN31", "", message_text, false, false, submode_val);
    println!("BUILT FRAMES: {:?}", built.frames);
    assert!(
        !built.frames.is_empty(),
        "expected at least one encoded frame"
    );

    // 2. Encode each 12-character frame into 79 8-FSK tones and modulate at 12 kHz
    let sync = costas(CostasType::Modified);
    let mut pcm_bytes = Vec::new();

    for frame in &built.frames {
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

        let total_period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
        for _ in 0..total_period_samples {
            let sample = modulator.next_sample();
            let scaled = (sample * 16_384.0).round().clamp(-32_768.0, 32_767.0) as i16;
            pcm_bytes.extend_from_slice(&scaled.to_ne_bytes());
        }
    }

    // Pad 1 second of trailing silence so the slot window cleanly passes `required`
    let trailing_samples = JS8_RX_SAMPLE_RATE as usize;
    pcm_bytes.resize(pcm_bytes.len() + trailing_samples * 2, 0);

    // 3. Spin up Js8Engine with Turbo submode enabled and collect Decoded events
    let decoded_events = Arc::new((Mutex::new(Vec::<Decoded>::new()), Condvar::new()));
    let decoded_sink = Arc::clone(&decoded_events);

    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::C as i32),
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if let EventVariant::Decoded(dec) = ev {
                println!("DECODED EVENT: {dec:?}");
                let (lock, cv) = &*decoded_sink;
                lock.lock().unwrap().push(dec.clone());
                cv.notify_all();
            }
        })),
        on_error: Some(Box::new(|err| panic!("unexpected engine error: {err}"))),
        on_log: Some(Box::new(|lvl, msg| println!("[{lvl:?}] {msg}"))),
    };

    let engine = make_engine(config, callbacks, EngineDependencies::default());
    assert!(engine.start(), "engine should start");

    // Align the engine's 60-second UTC minute ring to exact 0 ms so the first
    // submitted buffer starts at sample 0 (`kin = 0`).
    let now_ms = unix_ms(SystemTime::now());
    let minute_phase = phase_ms(now_ms, 60_000);
    engine.set_time_drift_ms(-minute_phase);

    // 4. Stream the modulated audio into `submit_capture` in 480-sample (40 ms) chunks
    let format = AudioFormat {
        sample_rate: JS8_RX_SAMPLE_RATE as i32,
        channels: 1,
        sample_type: SampleType::Int16,
    };
    let chunk_bytes = 480 * 2;

    for chunk in pcm_bytes.chunks(chunk_bytes) {
        let buf = AudioInputBuffer {
            data: chunk,
            format,
            captured_at: None,
        };
        assert!(engine.submit_capture(&buf), "submit_capture should succeed");
        std::thread::sleep(Duration::from_millis(1));
    }
    // 5. Wait for the background decoder thread to emit all expected frames
    let expected_frame_count = built.frames.len();
    let (lock, cv) = &*decoded_events;
    let guard = lock.lock().unwrap();
    let (mut guard, _) = cv
        .wait_timeout_while(guard, Duration::from_secs(5), |events| {
            events.len() < expected_frame_count
        })
        .unwrap();

    // Sort decoded frames by UTC/xdt arrival order and verify frequency + text
    guard.sort_by(|a, b| a.xdt.total_cmp(&b.xdt));
    assert!(
        guard.len() >= expected_frame_count,
        "expected at least {} decoded frames, got {}",
        expected_frame_count,
        guard.len()
    );

    let mut unpacked_parts = Vec::new();
    for dec in guard.iter().take(expected_frame_count) {
        assert!(
            (dec.frequency - (audio_freq_hz as f32)).abs() < 5.0,
            "expected frequency ~{audio_freq_hz} Hz, got {}",
            dec.frequency
        );

        if (dec.frame_type & 4) != 0
            && let Some(fast) = unpack_fast_data_message(&dec.data)
        {
            println!("UNPACKED FAST DATA: {fast:?}");
            unpacked_parts.push(fast);
            continue;
        }
        if let Some(data) = unpack_data_message(&dec.data) {
            println!("UNPACKED DATA: {data:?}");
            unpacked_parts.push(data);
        } else if let Some(hb) = unpack_heartbeat_message(&dec.data) {
            println!("UNPACKED HEARTBEAT: {hb:?}");
            unpacked_parts.push(hb.parts.join(" "));
        } else if let Some(comp) = unpack_compound_message(&dec.data) {
            println!("UNPACKED COMPOUND: {comp:?}");
            unpacked_parts.push(comp.parts.join(" "));
        } else {
            panic!("failed to unpack decoded frame: {:?}", dec.data);
        }
    }

    let full_text = unpacked_parts.join(" ");
    println!("FULL DECODED MESSAGE: {full_text:?}");
    assert!(
        full_text.contains(message_text),
        "expected decoded message to contain {message_text:?}, got {full_text:?}"
    );

    drop(guard);
    engine.stop();
}

fn unpack_any_frame(dec: &Decoded) -> String {
    if (dec.frame_type & 4) != 0
        && let Some(fast) = unpack_fast_data_message(&dec.data)
    {
        return fast;
    }
    if let Some(data) = unpack_data_message(&dec.data) {
        return data;
    }
    if let Some(hb) = unpack_heartbeat_message(&dec.data) {
        return hb.parts.join(" ");
    }
    if let Some(comp) = unpack_compound_message(&dec.data) {
        return comp.parts.join(" ");
    }
    panic!("failed to unpack decoded frame: {:?}", dec.data);
}

fn synthesize_message_samples(
    my_call: &str,
    my_grid: &str,
    message_text: &str,
    submode_id: SubmodeId,
    audio_freq_hz: f64,
    amplitude: f32,
) -> (Vec<f32>, usize) {
    let submode_val = 1 << (submode_id as i32);
    let mode = find_submode(submode_id).expect("valid submode");
    let built = build_message_frames(
        my_call,
        my_grid,
        "",
        message_text,
        false,
        false,
        submode_val,
    );
    assert!(
        !built.frames.is_empty(),
        "expected at least one encoded frame for {message_text:?}"
    );

    let sync = costas(if submode_id == SubmodeId::A {
        CostasType::Original
    } else {
        CostasType::Modified
    });

    let mut samples = Vec::new();
    for frame in &built.frames {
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

        let total_period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
        for _ in 0..total_period_samples {
            samples.push(modulator.next_sample() * amplitude);
        }
    }

    (samples, built.frames.len())
}

fn float_to_pcm_bytes(samples: &[f32]) -> Vec<u8> {
    let mut pcm = Vec::with_capacity(samples.len() * 2);
    for &s in samples {
        let clamped = s.round().clamp(-32_768.0, 32_767.0) as i16;
        pcm.extend_from_slice(&clamped.to_ne_bytes());
    }
    pcm
}

struct DeterministicAwgn {
    state: u64,
}

impl DeterministicAwgn {
    fn new(seed: u64) -> Self {
        Self { state: seed.max(1) }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    fn next_uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / ((1u64 << 53) as f64)
    }

    fn next_normal(&mut self) -> f64 {
        let u1 = self.next_uniform().max(1e-12);
        let u2 = self.next_uniform();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }
}

#[test]
fn awgn_and_frequency_drift_tracking_decode() {
    let base_freq_hz = 1400.0;
    let drift_hz = 1.5;
    let message_text = "DRIFT TEST 99";
    let signal_amp = 4_000.0f32;

    let (mut samples, expected_frame_count) = synthesize_message_samples(
        "K1JT",
        "FN20",
        message_text,
        SubmodeId::C,
        base_freq_hz,
        signal_amp,
    );
    samples.resize(samples.len() + (JS8_RX_SAMPLE_RATE as usize), 0.0);

    let mut rng = DeterministicAwgn::new(0x5EED_1234_ABCD_9876);
    let noise_sigma = 4_381.0f64;
    let total_len = samples.len() as f64;
    let sample_rate = f64::from(JS8_RX_SAMPLE_RATE);
    let mut phase = 0.0f64;

    for (i, sample) in samples.iter_mut().enumerate() {
        let inst_drift = drift_hz * ((i as f64) / total_len);
        phase += TAU * inst_drift / sample_rate;
        let shifted = f64::from(*sample) * phase.cos();
        let noisy = shifted + noise_sigma * rng.next_normal();
        *sample = noisy as f32;
    }

    let pcm_bytes = float_to_pcm_bytes(&samples);

    let decoded_events = Arc::new((Mutex::new(Vec::<Decoded>::new()), Condvar::new()));
    let decoded_sink = Arc::clone(&decoded_events);

    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::C as i32),
        symbol_tracking: SymbolTracking::Both,
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if let EventVariant::Decoded(dec) = ev {
                println!("AWGN+DRIFT DECODED: {dec:?}");
                let (lock, cv) = &*decoded_sink;
                lock.lock().unwrap().push(dec.clone());
                cv.notify_all();
            }
        })),
        on_error: Some(Box::new(|err| panic!("unexpected engine error: {err}"))),
        on_log: None,
    };

    let engine = make_engine(config, callbacks, EngineDependencies::default());
    assert!(engine.start(), "engine should start");

    let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
    engine.set_time_drift_ms(-minute_phase);

    let format = AudioFormat {
        sample_rate: JS8_RX_SAMPLE_RATE as i32,
        channels: 1,
        sample_type: SampleType::Int16,
    };
    for chunk in pcm_bytes.chunks(480 * 2) {
        let buf = AudioInputBuffer {
            data: chunk,
            format,
            captured_at: None,
        };
        assert!(engine.submit_capture(&buf));
        std::thread::sleep(Duration::from_millis(1));
    }

    let (lock, cv) = &*decoded_events;
    let (mut guard, _) = cv
        .wait_timeout_while(lock.lock().unwrap(), Duration::from_secs(6), |events| {
            events.len() < expected_frame_count
        })
        .unwrap();

    guard.sort_by(|a, b| a.xdt.total_cmp(&b.xdt));
    assert!(
        guard.len() >= expected_frame_count,
        "expected at least {expected_frame_count} decoded frames under AWGN+drift, got {}",
        guard.len()
    );

    let mut unpacked_parts = Vec::new();
    for dec in guard.iter().take(expected_frame_count) {
        assert!(
            (dec.frequency - (base_freq_hz as f32)).abs() < 10.0,
            "expected frequency near {base_freq_hz} Hz, got {}",
            dec.frequency
        );
        unpacked_parts.push(unpack_any_frame(dec));
    }

    let full_text = unpacked_parts.join(" ");
    assert!(
        full_text.contains(message_text),
        "expected decoded text to contain {message_text:?}, got {full_text:?}"
    );

    drop(guard);
    engine.stop();
}

#[test]
fn multi_submode_simultaneous_decode() {
    let fast_freq_hz = 1100.0;
    let fast_text = "FAST SIGNAL 1";
    let (fast_samples, fast_frames) = synthesize_message_samples(
        "W1AW",
        "FN31",
        fast_text,
        SubmodeId::B,
        fast_freq_hz,
        10_000.0,
    );

    let turbo_freq_hz = 1900.0;
    let turbo_text = "TURBO SIGNAL 2";
    let (turbo_samples, turbo_frames) = synthesize_message_samples(
        "N0CALL",
        "EM12",
        turbo_text,
        SubmodeId::C,
        turbo_freq_hz,
        10_000.0,
    );

    let mix_len = fast_samples.len().max(turbo_samples.len()) + (JS8_RX_SAMPLE_RATE as usize);
    let mut mixed = vec![0.0f32; mix_len];
    for (i, &s) in fast_samples.iter().enumerate() {
        mixed[i] += s;
    }
    for (i, &s) in turbo_samples.iter().enumerate() {
        mixed[i] += s;
    }

    let pcm_bytes = float_to_pcm_bytes(&mixed);

    let decoded_events = Arc::new((Mutex::new(Vec::<Decoded>::new()), Condvar::new()));
    let decoded_sink = Arc::clone(&decoded_events);

    let submode_mask = (1 << (SubmodeId::B as i32)) | (1 << (SubmodeId::C as i32));
    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: submode_mask,
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if let EventVariant::Decoded(dec) = ev {
                println!("MULTI-SUBMODE DECODED: {dec:?}");
                let (lock, cv) = &*decoded_sink;
                lock.lock().unwrap().push(dec.clone());
                cv.notify_all();
            }
        })),
        on_error: Some(Box::new(|err| panic!("unexpected engine error: {err}"))),
        on_log: None,
    };

    let engine = make_engine(config, callbacks, EngineDependencies::default());
    assert!(engine.start(), "engine should start");

    let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
    engine.set_time_drift_ms(-minute_phase);

    let format = AudioFormat {
        sample_rate: JS8_RX_SAMPLE_RATE as i32,
        channels: 1,
        sample_type: SampleType::Int16,
    };
    for chunk in pcm_bytes.chunks(480 * 2) {
        let buf = AudioInputBuffer {
            data: chunk,
            format,
            captured_at: None,
        };
        assert!(engine.submit_capture(&buf));
        std::thread::sleep(Duration::from_millis(1));
    }

    let total_expected = fast_frames + turbo_frames;
    let (lock, cv) = &*decoded_events;
    let (mut guard, _) = cv
        .wait_timeout_while(lock.lock().unwrap(), Duration::from_secs(6), |events| {
            let have_fast = events.iter().any(|d| d.mode == (SubmodeId::B as i32));
            let have_turbo = events.iter().any(|d| d.mode == (SubmodeId::C as i32));
            !(have_fast && have_turbo && events.len() >= total_expected)
        })
        .unwrap();

    guard.sort_by(|a, b| a.xdt.total_cmp(&b.xdt));

    let mut fast_decoded = Vec::new();
    let mut turbo_decoded = Vec::new();
    for dec in guard.iter() {
        if dec.mode == (SubmodeId::B as i32) && (dec.frequency - (fast_freq_hz as f32)).abs() < 10.0
        {
            fast_decoded.push(unpack_any_frame(dec));
        } else if dec.mode == (SubmodeId::C as i32)
            && (dec.frequency - (turbo_freq_hz as f32)).abs() < 10.0
        {
            turbo_decoded.push(unpack_any_frame(dec));
        }
    }
    let fast_full = fast_decoded.join(" ");
    let turbo_full = turbo_decoded.join(" ");
    assert!(
        fast_full.contains(fast_text),
        "expected JS8 Fast decode to contain {fast_text:?}, got {fast_full:?}"
    );
    assert!(
        turbo_full.contains(turbo_text),
        "expected JS8 Turbo decode to contain {turbo_text:?}, got {turbo_full:?}"
    );

    drop(guard);
    engine.stop();
}
