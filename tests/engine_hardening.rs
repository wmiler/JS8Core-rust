//! Engine hardening and edge-case integration tests matching upstream `JS8Core/tools`:
//!   1. Callback reentrancy (`callback_reentrancy_test.cpp`)
//!   2. Host callback panic/error isolation (`host_callback_hardening_test.cpp`)
//!   3. Session start/stop/restart & threaded TX abort lifecycle (`session_lifecycle_test.cpp`, `tx_threaded_lifecycle_test.cpp`)
//!   4. Rig CAT/PTT command generation & sequencing (`rig_command_generation_test.cpp`, `rig_integration_test.cpp`)
//!   5. Near-miss passband & corrupted-frame rejection (`near_miss_test.cpp`)

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use js8core::decode_control::DecodeControl;
use js8core::decoder::legacy_decoder::{decode_with_control, legacy_encode};
use js8core::decoder_state::{DecodeParams, DecodeState, K_JS8_NTMAX};
use js8core::engine::clock_math::{phase_ms, unix_ms};
use js8core::engine::{
    EngineCallbacks, EngineConfig, EngineDependencies, Js8Engine, TxMessageRequest, make_engine,
};
use js8core::events::EventVariant;
use js8core::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use js8core::protocol::costas::{CostasType, costas};
use js8core::protocol::submode::{SubmodeId, find as find_submode};
use js8core::protocol::varicode::build_message_frames;
use js8core::traits::{
    AudioErrorHandler, AudioInputBuffer, AudioOutput, AudioOutputBuffer, AudioOutputFill,
    AudioStreamParams, RigControl, RigErrorHandler, RigStateHandler,
};
use js8core::tx::modulator::{Modulator, ModulatorConfig};
use js8core::types::{AudioFormat, RigState, SampleType, SymbolTracking};

/// Helper: synthesize clean 12 kHz mono s16le PCM bytes for a JS8 frame.
fn synthesize_turbo_pcm(call: &str, grid: &str, text: &str, freq_hz: f64) -> Vec<u8> {
    let mode = find_submode(SubmodeId::C).expect("Turbo submode");
    let built = build_message_frames(call, grid, "", text, false, false, 2);
    let frame = &built.frames[0];
    let mut tones = [0i32; JS8_NUM_SYMBOLS];
    legacy_encode(
        frame.flags,
        costas(CostasType::Modified),
        &frame.text,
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
            audio_frequency_hz: freq_hz,
            tx_delay_s: 0.0,
            tuning: false,
            vox_lead_ms: 0,
            playback_epoch_ms: Some(0),
        },
    );

    // 6s active transmission + 1s trailing silence
    let total_samples = ((mode.tx_seconds + 1) as usize) * (JS8_RX_SAMPLE_RATE as usize);
    let mut bytes = Vec::with_capacity(total_samples * 2);
    for _ in 0..total_samples {
        let s = modulator.next_sample() * 16_384.0;
        let pcm = s.round().clamp(-32_768.0, 32_767.0) as i16;
        bytes.extend_from_slice(&pcm.to_ne_bytes());
    }
    bytes
}

/// Helper: push 12 kHz s16le PCM bytes into `engine` in 40 ms chunks.
fn feed_pcm_12k(engine: &Arc<dyn Js8Engine>, pcm_bytes: &[u8]) {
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
        assert!(engine.submit_capture(&buf));
        thread::sleep(Duration::from_millis(1));
    }
}

/// Silent mock `AudioOutput` that pulls TX frames from `Js8Engine` on a background thread.
struct MockAudioOutput {
    running: Arc<AtomicBool>,
    frames_pulled: Arc<AtomicUsize>,
    worker: Option<thread::JoinHandle<()>>,
}

impl MockAudioOutput {
    fn new(frames_pulled: Arc<AtomicUsize>) -> Self {
        Self {
            running: Arc::new(AtomicBool::new(false)),
            frames_pulled,
            worker: None,
        }
    }
}

impl AudioOutput for MockAudioOutput {
    fn start(
        &mut self,
        params: &AudioStreamParams,
        mut fill: AudioOutputFill,
        _on_error: AudioErrorHandler,
    ) -> bool {
        self.stop();
        let format = params.format;
        let frames_per_buf = params.frames_per_buffer.max(480);
        let running = Arc::clone(&self.running);
        let counter = Arc::clone(&self.frames_pulled);
        running.store(true, Ordering::Release);

        self.worker = Some(thread::spawn(move || {
            let bytes_per_sample = match format.sample_type {
                SampleType::Float32 => 4,
                SampleType::Int16 => 2,
            };
            let mut raw =
                vec![0u8; frames_per_buf * (format.channels.max(1) as usize) * bytes_per_sample];
            while running.load(Ordering::Acquire) {
                raw.fill(0);
                let mut buf = AudioOutputBuffer {
                    data: &mut raw,
                    format,
                    playback_at: Some(Instant::now()),
                };
                let n = fill(&mut buf);
                if n > 0 {
                    counter.fetch_add(n, Ordering::Relaxed);
                }
                thread::sleep(Duration::from_millis(10));
            }
        }));
        true
    }

    fn stop(&mut self) {
        self.running.store(false, Ordering::Release);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

/// Mock `RigControl` recording every `apply()` state transition and echoing it back immediately.
struct MockRigControl {
    applied_states: Arc<Mutex<Vec<RigState>>>,
    on_state: Option<Arc<Mutex<RigStateHandler>>>,
}

impl MockRigControl {
    fn new(applied_states: Arc<Mutex<Vec<RigState>>>) -> Self {
        Self {
            applied_states,
            on_state: None,
        }
    }
}

impl RigControl for MockRigControl {
    fn start(&mut self, on_state: RigStateHandler, _on_error: RigErrorHandler) -> bool {
        let cb = Arc::new(Mutex::new(on_state));
        self.on_state = Some(Arc::clone(&cb));
        thread::spawn(move || {
            let initial = RigState {
                online: true,
                rx_frequency: 14_078_000,
                tx_frequency: 14_078_000,
                ptt: false,
                ..Default::default()
            };
            (cb.lock().unwrap())(&initial);
        });
        true
    }

    fn stop(&mut self) {
        self.on_state.take();
    }

    fn apply(&mut self, desired: &RigState, _sequence_number: u32) {
        let mut confirmed = *desired;
        confirmed.online = true;
        self.applied_states.lock().unwrap().push(confirmed);
        if let Some(cb) = &self.on_state {
            let cb_clone = Arc::clone(cb);
            thread::spawn(move || {
                (cb_clone.lock().unwrap())(&confirmed);
            });
        }
    }

    fn request_status(&mut self, _sequence_number: u32) {
        if let Some(cb) = &self.on_state {
            let st = RigState {
                online: true,
                rx_frequency: 14_078_000,
                tx_frequency: 14_078_000,
                ptt: false,
                ..Default::default()
            };
            (cb.lock().unwrap())(&st);
        }
    }
}

// ---------------------------------------------------------------------------
// 1. Callback Reentrancy Test (`callback_reentrancy_test.cpp`)
// ---------------------------------------------------------------------------

#[test]
fn callback_reentrancy_does_not_deadlock() {
    let weak_engine: Arc<Mutex<Option<Weak<dyn Js8Engine>>>> = Arc::new(Mutex::new(None));
    let weak_clone = Arc::clone(&weak_engine);
    let reentrant_calls = Arc::new(AtomicUsize::new(0));
    let calls_clone = Arc::clone(&reentrant_calls);

    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::C as i32),
        symbol_tracking: SymbolTracking::Both,
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if matches!(ev, EventVariant::Decoded(_))
                && let Some(eng) = weak_clone
                    .lock()
                    .unwrap()
                    .as_ref()
                    .and_then(|w| w.upgrade())
            {
                // Re-enter engine methods directly from inside `on_event`
                let _ = eng.is_transmitting();
                eng.set_tx_ready(true);
                eng.stop_transmit();
                calls_clone.fetch_add(1, Ordering::SeqCst);
            }
        })),
        on_error: None,
        on_log: None,
    };

    let engine = make_engine(config, callbacks, EngineDependencies::default());
    *weak_engine.lock().unwrap() = Some(Arc::downgrade(&engine));

    assert!(engine.start());

    let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
    engine.set_time_drift_ms(-minute_phase);

    let pcm = synthesize_turbo_pcm("W1AW", "FN31", "REENTRANT OK", 1500.0);
    feed_pcm_12k(&engine, &pcm);

    // Fails on CI runner with hard 400ms lock
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline && reentrant_calls.load(Ordering::SeqCst) < 1 {
        thread::sleep(Duration::from_millis(20));
    }

    engine.stop();

    assert!(
        reentrant_calls.load(Ordering::SeqCst) >= 1,
        "expected reentrant callback to fire and complete without deadlocking"
    );
}

// ---------------------------------------------------------------------------
// 2. Host Callback Panic Isolation (`host_callback_hardening_test.cpp`)
// ---------------------------------------------------------------------------

#[test]
fn host_callback_panic_is_isolated_from_engine_workers() {
    let seen = Arc::new(AtomicUsize::new(0));
    let seen_clone = Arc::clone(&seen);

    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::C as i32),
        symbol_tracking: SymbolTracking::Both,
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if matches!(ev, EventVariant::Decoded(_)) {
                let count = seen_clone.fetch_add(1, Ordering::SeqCst);
                if count == 0 {
                    panic!("simulated host callback panic on first spot");
                }
            }
        })),
        on_error: None,
        on_log: None,
    };
    let engine = make_engine(config, callbacks, EngineDependencies::default());

    assert!(engine.start());

    let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
    engine.set_time_drift_ms(-minute_phase);
    // First transmission triggers panic inside on_event
    let pcm1 = synthesize_turbo_pcm("W1AW", "FN31", "FIRST SPOT", 1300.0);
    feed_pcm_12k(&engine, &pcm1);
    // Fails on CI runner with hard 400ms lock
    let deadline1 = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline1 && seen.load(Ordering::SeqCst) < 1 {
        thread::sleep(Duration::from_millis(20));
    }

    // Engine worker pool must survive and decode a second transmission cleanly
    let pcm2 = synthesize_turbo_pcm("W1AW", "FN31", "SECOND SPOT", 1700.0);
    feed_pcm_12k(&engine, &pcm2);

    // Fails on CI runner with hard 400ms lock
    let deadline2 = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline2 && seen.load(Ordering::SeqCst) < 2 {
        thread::sleep(Duration::from_millis(20));
    }
    engine.stop();
    assert!(
        seen.load(Ordering::SeqCst) >= 2,
        "expected engine to survive callback panic and decode subsequent spot"
    );
}
// ---------------------------------------------------------------------------
// 3. Session Lifecycle & Threaded TX Abort (session_lifecycle_test.cpp / tx_threaded_lifecycle_test.cpp)
// ---------------------------------------------------------------------------
#[test]
fn session_restart_and_tx_abort_lifecycle_is_clean() {
    let pulled = Arc::new(AtomicUsize::new(0));
    let deps = EngineDependencies {
        audio_out: Some(Box::new(MockAudioOutput::new(Arc::clone(&pulled)))),
        ..Default::default()
    };
    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::C as i32),
        ..Default::default()
    };
    let engine = make_engine(config, EngineCallbacks::default(), deps);
    for cycle in 0..3 {
        assert!(engine.start(), "start failed on cycle {cycle}");
        engine.set_tx_ready(true);
        let req = TxMessageRequest {
            my_call: "W1AW".to_string(),
            my_grid: "FN31".to_string(),
            selected_call: String::new(),
            text: format!("CYCLE {cycle}"),
            force_identify: false,
            force_data: false,
            submode: 2, // Turbo
            audio_frequency_hz: 1500.0,
            tx_delay_s: 0.0,
        };

        assert!(engine.transmit_message(&req));

        thread::sleep(Duration::from_millis(60));
        assert!(engine.is_transmitting());
        // Abort mid-transmission and stop engine cleanly

        engine.stop_transmit();

        thread::sleep(Duration::from_millis(30));
        assert!(!engine.is_transmitting());
        engine.stop();
    }
}
// ---------------------------------------------------------------------------
// 4. Rig CAT/PTT Command Sequencing (rig_command_generation_test.cpp / rig_integration_test.cpp)
// ---------------------------------------------------------------------------
#[test]
fn rig_ptt_is_asserted_and_released_around_transmission() {
    let applied = Arc::new(Mutex::new(Vec::<RigState>::new()));
    let pulled = Arc::new(AtomicUsize::new(0));
    let deps = EngineDependencies {
        audio_out: Some(Box::new(MockAudioOutput::new(Arc::clone(&pulled)))),
        rig: Some(Box::new(MockRigControl::new(Arc::clone(&applied)))),
        ..Default::default()
    };
    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: 1 << (SubmodeId::I as i32), // Ultra (4s) for quick TX completion
        ..Default::default()
    };
    let engine = make_engine(config, EngineCallbacks::default(), deps);

    assert!(engine.start());

    engine.set_tx_ready(true);
    let cycle_phase = phase_ms(unix_ms(SystemTime::now()), 4_000);
    engine.set_time_drift_ms(-cycle_phase);
    thread::sleep(Duration::from_millis(30));
    let req = TxMessageRequest {
        my_call: "W1AW".to_string(),
        my_grid: "FN31".to_string(),
        selected_call: String::new(),
        text: "RIG PTT".to_string(),
        force_identify: false,
        force_data: false,
        submode: 8, // Ultra
        audio_frequency_hz: 1500.0,
        tx_delay_s: 0.0,
    };

    assert!(engine.transmit_message(&req));

    // Wait for PTT assertion
    let deadline = Instant::now() + Duration::from_secs(6);
    while Instant::now() < deadline {
        if applied.lock().unwrap().iter().any(|s| s.ptt) {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        applied.lock().unwrap().iter().any(|s| s.ptt),
        "expected RigControl::apply to assert PTT=true"
    );
    // Abort/finish transmission and verify PTT=false release command is generated

    engine.stop_transmit();

    let release_deadline = Instant::now() + Duration::from_secs(6);
    while Instant::now() < release_deadline {
        if applied
            .lock()
            .unwrap()
            .last()
            .map(|s| !s.ptt)
            .unwrap_or(false)
        {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    let states = applied.lock().unwrap();
    assert!(
        states.len() >= 2 && states.first().unwrap().ptt && !states.last().unwrap().ptt,
        "expected PTT sequence [true -> false], got {:?}",
        *states
    );
    drop(states);

    engine.stop();
}
// ---------------------------------------------------------------------------
// 5. Near-Miss Passband & Corrupted Frame Rejection (near_miss_test.cpp)
// ---------------------------------------------------------------------------
#[test]
fn out_of_passband_and_corrupted_costas_frames_produce_no_false_decodes() {
    let mode = find_submode(SubmodeId::C).expect("Turbo submode");
    let period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
    let ring_frames = K_JS8_NTMAX * (JS8_RX_SAMPLE_RATE as usize);
    // Case A: Valid signal at 2850 Hz decoded with passband restricted to [200, 2200] Hz
    let built = build_message_frames("W1AW", "FN31", "", "OUT OF BAND", false, false, 2);
    let frame = &built.frames[0];
    let mut tones = [0i32; JS8_NUM_SYMBOLS];
    legacy_encode(
        frame.flags,
        costas(CostasType::Modified),
        &frame.text,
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
            audio_frequency_hz: 2850.0,
            tx_delay_s: 0.0,
            tuning: false,
            vox_lead_ms: 0,
            playback_epoch_ms: Some(0),
        },
    );
    let mut state = DecodeState {
        samples: vec![0i16; ring_frames],
        params: DecodeParams {
            nfa: 200,
            nfb: 2200,
            nfqso: 1500,
            nsubmodes: 1 << (SubmodeId::C as i32),
            kin: period_samples as i32,
            kpos_c: 0,
            ksz_c: period_samples as i32,
            newdat: true,
            symbol_tracking: SymbolTracking::Both,
            ..Default::default()
        },
        drift_ms_at_capture: 0,
    };
    for dst in state.samples[..period_samples].iter_mut() {
        let s = modulator.next_sample() * 16_384.0;
        *dst = s.round().clamp(-32_768.0, 32_767.0) as i16;
    }
    let control = DecodeControl::default();
    let mut out_of_band_hits = 0usize;
    decode_with_control(
        &state,
        |ev| {
            if matches!(ev, EventVariant::Decoded(_)) {
                out_of_band_hits += 1;
            }
        },
        &control,
    );
    assert_eq!(
        out_of_band_hits, 0,
        "signal at 2850 Hz must not decode inside [200, 2200] Hz passband"
    );
    // Case B: Corrupted Costas sync + scrambled data tones inside passband
    let mut bad_tones = tones;
    for (idx, t) in bad_tones.iter_mut().enumerate() {
        *t = (*t + (idx as i32 % 5) + 1) % 8;
    }
    let mut bad_mod = Modulator::new();
    bad_mod.start(
        &bad_tones,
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
    state.samples.fill(0);
    for dst in state.samples[..period_samples].iter_mut() {
        let s = bad_mod.next_sample() * 16_384.0;
        *dst = s.round().clamp(-32_768.0, 32_767.0) as i16;
    }
    let mut false_hits = 0usize;
    decode_with_control(
        &state,
        |ev| {
            if matches!(ev, EventVariant::Decoded(_)) {
                false_hits += 1;
            }
        },
        &control,
    );
    assert_eq!(
        false_hits, 0,
        "corrupted Costas/CRC waveform must produce zero false-positive decodes"
    );
}
