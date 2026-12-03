//! Port of: `include/js8core/engine.hpp` + `src/engine/engine.cpp`
//! Asynchronous real-time JS8 transceiver engine (`Js8Engine`) coordinating audio capture,
//! multi-submode decode scheduling, continuous-phase GFSK transmission, and radio CAT/PTT control.

pub mod clock_math;

use std::cell::Cell;
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicI64, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle, ThreadId};
use std::time::{Duration, Instant, SystemTime};

use num_complex::Complex64;

use crate::decode_control::DecodeControl;
use crate::decoder::ldpc::word_for;
use crate::decoder::legacy_decoder::{decode_with_control, legacy_encode};
use crate::decoder_state::{
    DecodeParams, DecodeState, K_JS8_NSMAX, K_JS8_NTMAX, K_JS8_RX_SAMPLE_RATE,
};
use crate::dsp::resampler::{FractionalRxResampler, Resampler};
use crate::events::{Decoded, EventVariant, Spectrum};
use crate::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use crate::protocol::costas::{CostasType, costas};
use crate::protocol::submode::{Submode, SubmodeId, find as find_submode, submodes};
use crate::protocol::varicode::build_message_frames;
use crate::traits::{
    AudioInput, AudioInputBuffer, AudioOutput, AudioOutputBuffer, AudioStreamParams, Logger,
    RigControl, Scheduler, Storage, UdpChannel,
};
use crate::tx::modulator::{Modulator, ModulatorConfig};
use crate::types::{LogLevel, RigState, SampleType, SteadyTimePoint, SymbolTracking};

const CAPTURE_RATE: i32 = JS8_RX_SAMPLE_RATE as i32;
const RING_FRAMES: usize = K_JS8_NTMAX * K_JS8_RX_SAMPLE_RATE;
const SPECTRUM_INTERVAL: Duration = Duration::from_millis(100);
const SPECTRUM_BINS: usize = K_JS8_NSMAX;
const SPECTRUM_MAX_INPUT: usize = 4096;
const SPECTRUM_MIN_INPUT: usize = 64;
const BOOST_GAIN: f64 = 3.1623;
const TURBO_RETRY_FRAMES: i32 = CAPTURE_RATE;
const TIMESTAMP_TOLERANCE_MS: i64 = 250;

thread_local! {
    static TX_RENDER_ENGINE: Cell<usize> = const { Cell::new(0) };
}

struct ScopedTxAudioCallback {
    previous: usize,
}

impl ScopedTxAudioCallback {
    fn new(engine_ptr: usize) -> Self {
        let previous = TX_RENDER_ENGINE.with(|c| {
            let prev = c.get();
            c.set(engine_ptr);
            prev
        });
        Self { previous }
    }
}

impl Drop for ScopedTxAudioCallback {
    fn drop(&mut self) {
        TX_RENDER_ENGINE.with(|c| c.set(self.previous));
    }
}

// ---------------------------------------------------------------------------
// Public Configuration, Requests, Callbacks & Dependencies
// ---------------------------------------------------------------------------

/// Runtime DSP and audio configuration passed to [`make_engine`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineConfig {
    /// Expected input audio sample rate in Hz (`0` accepts any positive rate and resamples to 12 kHz).
    pub sample_rate_hz: i32,
    /// Bitmask of enabled JS8 submodes (`1 << (SubmodeId::A as i32)`, etc.; `0` enables default submodes).
    pub submodes: i32,
    /// Output audio sample rate in Hz for TX synthesis (typically `48_000` or `12_000`).
    pub tx_output_rate_hz: i32,
    /// Linear output amplitude scaling factor clamped to `[0.0, 1.0]`.
    pub tx_output_gain: f32,
    /// Enables +10 dB soft-limited (`tanh`) TX output boost when `true`.
    pub tx_output_gain_boost_enabled: bool,
    /// Fine time/frequency symbol tracking strategy during weak-signal demodulation.
    pub symbol_tracking: SymbolTracking,
    /// Enables tracked successive interference cancellation (SIC) across overlapping signals.
    pub tracked_sic: bool,
    /// Time budget in milliseconds for optional multi-pass rescue stages under load (`0..=10_000`).
    pub optional_decode_budget_ms: i32,
    /// Enables extended Costas synchronization search on weak or drifting signals.
    pub deep_sync: bool,
    /// Enables coherent multi-symbol likelihood accumulation in the soft demapper.
    pub coherent_likelihood: bool,
    /// Enables adaptive interference cancellation scaling across decode passes.
    pub adaptive_sic: bool,
    /// Enables ordered-statistics decoding (`OSD-4`) rescue when belief propagation fails to converge.
    pub ldpc_rescue: bool,
    /// Enables decision-directed symbol redemodulation after initial sync lock.
    pub aided_redemodulation: bool,
    /// Enables adaptive passband noise whitening prior to soft-symbol extraction.
    pub adaptive_whitening: bool,
    /// Enables quadratic phase-drift tracking across long submode frames.
    pub quadratic_phase: bool,
}

impl Default for EngineConfig {
    fn default() -> Self {
        Self {
            sample_rate_hz: 0,
            submodes: 0,
            tx_output_rate_hz: 48_000,
            tx_output_gain: 1.0,
            tx_output_gain_boost_enabled: false,
            symbol_tracking: SymbolTracking::Both,
            tracked_sic: true,
            optional_decode_budget_ms: 250,
            deep_sync: true,
            coherent_likelihood: true,
            adaptive_sic: true,
            ldpc_rescue: true,
            aided_redemodulation: true,
            adaptive_whitening: true,
            quadratic_phase: true,
        }
    }
}

/// Request payload for encoding and transmitting a free-text or directed JS8 message.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TxMessageRequest {
    /// Message text to fragment into Varicode frames and transmit.
    pub text: String,
    /// Local station callsign (e.g. `"W1AW"`).
    pub my_call: String,
    /// Local station Maidenhead grid locator (e.g. `"FN31"`).
    pub my_grid: String,
    /// Optional target station callsign for directed messages (leave empty for CQ/broadcast).
    pub selected_call: String,
    /// Target JS8 submode (`0` = Normal, `1` = Fast, `2` = Turbo, `4` = Slow, `8` = Ultra).
    pub submode: i32,
    /// Audio carrier offset within the transceiver passband, in Hz.
    pub audio_frequency_hz: f64,
    /// Additional transmit start delay in seconds (`0.0` aligns to the next UTC submode cycle boundary).
    pub tx_delay_s: f64,
    /// Forces station callsign/grid identification framing even on short messages.
    pub force_identify: bool,
    /// Forces raw data framing rather than compressed/standard Varicode text framing.
    pub force_data: bool,
}

/// Request payload for transmitting a single pre-packed 12-character JS8 frame directly.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TxFrameRequest {
    /// Exact 12-character JS8 alphabet frame string.
    pub frame: String,
    /// 3-bit frame type flag field (`0..=7`).
    pub bits: i32,
    /// Target JS8 submode (`0` = Normal, `1` = Fast, `2` = Turbo, `4` = Slow, `8` = Ultra).
    pub submode: i32,
    /// Audio carrier offset within the transceiver passband, in Hz.
    pub audio_frequency_hz: f64,
    /// Additional transmit start delay in seconds.
    pub tx_delay_s: f64,
}

/// Callback invoked when the engine emits a [`crate::events::EventVariant`] (`Decoded`, `Spectrum`, or `SyncState`).
pub type EngineEventCallback = Box<dyn FnMut(&EventVariant) + Send>;
/// Callback invoked when a non-fatal runtime, audio, or rig error occurs.
pub type EngineErrorCallback = Box<dyn FnMut(&str) + Send>;
/// Callback invoked when the engine emits a leveled diagnostic log message.
pub type EngineLogCallback = Box<dyn FnMut(LogLevel, &str) + Send>;

/// Host event, error, and diagnostic log callbacks registered with [`make_engine`].
#[derive(Default)]
pub struct EngineCallbacks {
    /// Handler receiving decoded frames, spectrum snapshots, and optional sync statistics.
    pub on_event: Option<EngineEventCallback>,
    /// Handler receiving runtime and hardware error strings.
    pub on_error: Option<EngineErrorCallback>,
    /// Handler receiving informational and diagnostic log entries.
    pub on_log: Option<EngineLogCallback>,
}

/// Optional host platform backends injected into [`make_engine`].
#[derive(Default)]
pub struct EngineDependencies {
    /// Live audio capture device backend (`None` when feeding PCM manually via [`Js8Engine::submit_capture`]).
    pub audio_in: Option<Box<dyn AudioInput>>,
    /// Live audio playback backend for TX synthesis (`None` for RX-only operation).
    pub audio_out: Option<Box<dyn AudioOutput>>,
    /// Radio CAT frequency/mode and PTT controller (`None` for VOX or offline operation).
    pub rig: Option<Box<dyn RigControl>>,
    /// Optional host timer scheduler backend.
    pub scheduler: Option<Arc<dyn Scheduler>>,
    /// Optional host key-value persistence backend.
    pub storage: Option<Arc<dyn Storage>>,
    /// Optional structured host logger.
    pub logger: Option<Arc<dyn Logger>>,
    /// Optional UDP datagram channel backend.
    pub udp: Option<Box<dyn UdpChannel>>,
}

/// Thread-safe handle to a running or stopped JS8 transceiver engine instance.
pub trait Js8Engine: Send + Sync {
    /// Starts background decoder/spectrum workers and any configured [`AudioInput`] or [`RigControl`] backends.
    fn start(&self) -> bool;
    /// Stops audio capture, aborts active transmissions, releases rig PTT, and halts the engine session.
    fn stop(&self);
    /// Submits a buffer of captured PCM audio samples into the RX ring buffer for decoding and spectrum analysis.
    fn submit_capture(&self, buffer: &AudioInputBuffer<'_>) -> bool;
    /// Encodes `request` into JS8 Varicode frames and queues them for transmission at the next cycle boundary.
    fn transmit_message(&self, request: &TxMessageRequest) -> bool;
    /// Encodes and queues a single pre-framed 12-character JS8 frame for transmission.
    fn transmit_frame(&self, request: &TxFrameRequest) -> bool;
    /// Starts transmitting a continuous unmodulated tuning carrier at `audio_frequency_hz`.
    fn start_tune(&self, audio_frequency_hz: f64, submode: i32, tx_delay_s: f64) -> bool;
    /// Immediately aborts any active or queued transmission and requests rig PTT release.
    fn stop_transmit(&self);
    /// Returns `true` while a transmission or tune carrier is queued or actively modulating.
    fn is_transmitting(&self) -> bool;
    /// Returns `true` when the TX modulator has passed its cycle start delay and is actively emitting RF tones.
    fn is_transmitting_audio(&self) -> bool;
    /// Returns milliseconds remaining until active tone modulation begins, or `-1` when idle.
    fn tx_milliseconds_until_audio(&self) -> i32;
    /// Overrides host TX readiness gating (`true` permits modulation once rig state is ready).
    fn set_tx_ready(&self, ready: bool);
    /// Enables or disables +10 dB soft-limited TX output gain boost at runtime.
    fn set_tx_boost_enabled(&self, enabled: bool);
    /// Sets the VOX wake-up lead tone duration in milliseconds prior to frame modulation.
    fn set_vox_lead_ms(&self, milliseconds: i32);
    /// Updates the bitmask of active JS8 submodes monitored by the RX scheduler.
    fn set_submodes(&self, submodes: i32);
    /// Enables or disables emission of [`crate::events::SyncState`] diagnostic events during decoding.
    fn set_sync_stats(&self, enabled: bool);
    /// Applies a manual clock drift offset in milliseconds to align RX/TX windows with UTC submode cycles.
    fn set_time_drift_ms(&self, drift_ms: i64);
    /// Returns the currently configured clock drift offset in milliseconds.
    fn time_drift_ms(&self) -> i64;
}

/// Constructs a new [`Js8Engine`] instance wrapped in an [`Arc`] with the given configuration, callbacks, and backends.
pub fn make_engine(
    config: EngineConfig,
    callbacks: EngineCallbacks,
    deps: EngineDependencies,
) -> Arc<dyn Js8Engine> {
    Arc::new(Js8EngineImpl::new(config, callbacks, deps))
}

// ---------------------------------------------------------------------------
// Internal Helpers
// ---------------------------------------------------------------------------

fn submode_for_value(value: i32) -> Option<Submode> {
    match value {
        0 => find_submode(SubmodeId::A),
        1 => find_submode(SubmodeId::B),
        2 => find_submode(SubmodeId::C),
        4 => find_submode(SubmodeId::E),
        8 => find_submode(SubmodeId::I),
        _ => find_submode(SubmodeId::A),
    }
}

const fn costas_for_value(value: i32) -> CostasType {
    if value == 0 {
        CostasType::Original
    } else {
        CostasType::Modified
    }
}

fn default_submode_mask() -> i32 {
    let mut mask = 0;
    for sm in submodes() {
        if sm.enabled {
            mask |= 1 << (sm.id as i32);
        }
    }
    mask
}

/// Breaks a `SystemTime` into `(hour, min, sec, ms_in_second)` in UTC.
fn utc_hms_ms(tp: SystemTime) -> (i32, i32, i32, i32) {
    let ms = clock_math::unix_ms(tp);
    let total_secs = ms.div_euclid(1000);
    let ms_in_sec = ms.rem_euclid(1000) as i32;
    let secs_in_day = total_secs.rem_euclid(86_400) as i32;
    let hour = secs_in_day / 3600;
    let min = (secs_in_day % 3600) / 60;
    let sec = secs_in_day % 60;
    (hour, min, sec, ms_in_sec)
}

fn fft_in_place(data: &mut [Complex64]) {
    let n = data.len();
    if n < 2 {
        return;
    }

    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while (j & bit) != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            data.swap(i, j);
        }
    }

    let mut len = 2usize;
    while len <= n {
        let angle = -TAU / (len as f64);
        let step = Complex64::from_polar(1.0, angle);
        for base in (0..n).step_by(len) {
            let mut twiddle = Complex64::new(1.0, 0.0);
            for k in 0..(len / 2) {
                let even = data[base + k];
                let odd = data[base + k + len / 2] * twiddle;
                data[base + k] = even + odd;
                data[base + k + len / 2] = even - odd;
                twiddle *= step;
            }
        }
        len <<= 1;
    }
}

#[derive(Debug, Clone, Copy)]
struct SlotPlan {
    id: SubmodeId,
    period: i32,
    required: i32,
    retry: i32,
    window: i32,
    next: i32,
    last_attempt: i32,
}

fn slot_ready(slot: &mut SlotPlan, position: i32, previous: i32) -> Option<(i32, i32)> {
    let cycle = slot.period;
    let ring_frames_i32 = RING_FRAMES as i32;
    let cycle_index = (position / cycle) % (ring_frames_i32 / cycle);
    let jump = (position - previous).abs();

    let wrapped = position < slot.window && position < (slot.window - cycle + slot.required).max(0);

    if wrapped || position < previous || jump > cycle || slot.window < 0 || slot.next < 0 {
        slot.window = cycle_index * cycle;
        slot.next = slot.window + cycle;
        slot.last_attempt = -1;
    }

    while position >= slot.next {
        slot.window = slot.next;
        slot.next += cycle;
        slot.last_attempt = -1;
    }

    let due = slot.window + slot.required <= position
        && (slot.last_attempt < slot.window || position - slot.last_attempt >= slot.retry);
    if !due {
        return None;
    }

    let start = slot.window;
    let size = slot.required.max(position - slot.window);
    slot.last_attempt = position;
    Some((start, size))
}

// ---------------------------------------------------------------------------
// Engine Implementation State
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
#[allow(dead_code)]
struct TxFrame {
    tones: [i32; JS8_NUM_SYMBOLS],
    bits: i32,
    frame: String,
}

#[derive(Debug, Clone, Copy, Default)]
struct TxSettings {
    submode: i32,
    audio_frequency_hz: f64,
    tx_delay_s: f64,
    tuning: bool,
}

struct TxState {
    queue: VecDeque<TxFrame>,
    current: Option<TxFrame>,
    settings: TxSettings,
    modulator: Modulator,
    resampler: Resampler,
    float_buf: Vec<f32>,
    log_counter: i32,
    output_logged: bool,
    playback_epoch_ms: i64,
    input_sample_index: i64,
}
impl Default for TxState {
    fn default() -> Self {
        Self {
            queue: VecDeque::new(),
            current: None,
            settings: TxSettings::default(),
            modulator: Modulator::new(),
            resampler: Resampler::new(),
            float_buf: Vec::new(),
            log_counter: 0,
            output_logged: false,
            playback_epoch_ms: 0,
            input_sample_index: 0,
        }
    }
}
#[derive(Debug, Clone)]
struct DecodeRequest {
    params: DecodeParams,
    drift_ms: i64,
    epoch: u64,
    session: u64,
    enqueued_at: Instant,
    oldest_frame: i64,
}
struct SpectrumTask {
    samples: Vec<i16>,
    frames: usize,
    channels: i32,
    sample_rate: i32,
    session: u64,
    epoch: u64,
}
struct PendingEvent {
    event: EventVariant,
    session: u64,
    epoch: u64,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LifecycleState {
    Stopped,
    Starting,
    Running,
    Stopping,
}
struct LifecycleData {
    state: LifecycleState,
    owner: Option<ThreadId>,
    cancel_start: bool,
}
struct CaptureData {
    ring: DecodeState,
    slots: Vec<SlotPlan>,
    previous_position: i32,
    capture_log_counter: i32,
    ring_drift_ms: i64,
    expected_capture_at: Option<SteadyTimePoint>,
    capture_delivery_timestamps: bool,
    rx_resampler: Resampler,
    rx_fractional: FractionalRxResampler,
    rx_rate: i32,
    rx_pending: Vec<f32>,
    rx_float: Vec<f32>,
    rx_input: Vec<i16>,
    last_spectrum_time: Option<Instant>,
}
struct SpectrumWorkerState {
    queue: VecDeque<SpectrumTask>,
    stop: bool,
}
struct SpectrumComputeBufs {
    n: usize,
    window: Vec<f64>,
    samples: Vec<f64>,
    fft: Vec<Complex64>,
}
struct EventQueueState {
    queue: VecDeque<PendingEvent>,
    dispatch_active: bool,
    dispatch_thread: Option<ThreadId>,
}
struct RigCommand {
    on: bool,
    generation: u64,
}
struct RigQueueState {
    state: RigState,
    state_known: bool,
    ptt_requested: bool,
    stopping: bool,
    commands: VecDeque<RigCommand>,
    generation: u64,
    enqueued: u64,
    completed: u64,
}
struct DecodeQueueState {
    queue: VecDeque<DecodeRequest>,
    stop: bool,
}
struct TxShutdownState {
    requested: bool,
    stopping: bool,
}
struct Js8EngineImpl {
    config: EngineConfig,
    callbacks: Mutex<EngineCallbacks>,
    audio_in: Mutex<Option<Box<dyn AudioInput>>>,
    audio_out: Mutex<Option<Box<dyn AudioOutput>>>,
    rig: Mutex<Option<Box<dyn RigControl>>>,
    has_rig: bool,
    _scheduler: Option<Arc<dyn Scheduler>>,
    _storage: Option<Arc<dyn Storage>>,
    logger: Option<Arc<dyn Logger>>,
    _udp: Option<Mutex<Box<dyn UdpChannel>>>,
    capture: Mutex<CaptureData>,
    total_frames: AtomicI64,
    time_drift_ms: AtomicI64,
    active_submodes: AtomicI32,
    realign_requested: AtomicBool,
    running: AtomicBool,
    awaiting_first_buffer: AtomicBool,
    capture_epoch: AtomicU64,
    lifecycle: Mutex<LifecycleData>,
    lifecycle_cv: Condvar,
    session_generation: AtomicU64,
    tx_lifecycle_lock: Mutex<()>,
    tx_output_stopping: AtomicBool,
    tx_shutdown: Mutex<TxShutdownState>,
    tx_shutdown_cv: Condvar,
    tx_shutdown_pending: AtomicBool,
    tx: Mutex<TxState>,
    tx_active: AtomicBool,
    tx_output_started: AtomicBool,
    tx_ready: AtomicBool,
    host_tx_ready_override: AtomicI32,
    tx_boost_enabled: AtomicBool,
    vox_lead_ms: AtomicI32,
    event_state: Mutex<EventQueueState>,
    event_cv: Condvar,
    rig_state: Mutex<RigQueueState>,
    rig_cv: Condvar,
    rig_sequence: AtomicU32,
    decode_state: Mutex<DecodeQueueState>,
    decode_cv: Condvar,
    decode_pressure: AtomicBool,
    spectrum_state: Mutex<SpectrumWorkerState>,
    spectrum_cv: Condvar,
    sync_stats: AtomicBool,
    workers: Mutex<Vec<JoinHandle<()>>>,
}
impl Js8EngineImpl {
    fn new(
        mut config: EngineConfig,
        callbacks: EngineCallbacks,
        deps: EngineDependencies,
    ) -> Arc<Self> {
        config.optional_decode_budget_ms = config.optional_decode_budget_ms.clamp(0, 10_000);
        if config.submodes == 0 {
            config.submodes = default_submode_mask();
        }
        let mut ring = DecodeState {
            samples: vec![0i16; RING_FRAMES],
            params: DecodeParams {
                nfa: 200,
                nfb: 2500,
                nfqso: 1500,
                symbol_tracking: config.symbol_tracking,
                tracked_sic: config.tracked_sic,
                deep_sync: config.deep_sync,
                coherent_likelihood: config.coherent_likelihood,
                adaptive_sic: config.adaptive_sic,
                ldpc_rescue: config.ldpc_rescue,
                aided_redemodulation: config.aided_redemodulation,
                adaptive_whitening: config.adaptive_whitening,
                quadratic_phase: config.quadratic_phase,
                ..Default::default()
            },
            drift_ms_at_capture: 0,
        };
        ring.params.nsubmodes = config.submodes;
        let has_rig = deps.rig.is_some();
        let has_audio_out = deps.audio_out.is_some();
        let engine = Arc::new(Self {
            config,
            callbacks: Mutex::new(callbacks),
            audio_in: Mutex::new(deps.audio_in),
            audio_out: Mutex::new(deps.audio_out),
            rig: Mutex::new(deps.rig),
            has_rig,
            _scheduler: deps.scheduler,
            _storage: deps.storage,
            logger: deps.logger,
            _udp: deps.udp.map(Mutex::new),
            capture: Mutex::new(CaptureData {
                ring,
                slots: Vec::new(),
                previous_position: 0,
                capture_log_counter: 0,
                ring_drift_ms: 0,
                expected_capture_at: None,
                capture_delivery_timestamps: false,
                rx_resampler: Resampler::new(),
                rx_fractional: FractionalRxResampler::new(),
                rx_rate: 0,
                rx_pending: Vec::new(),
                rx_float: Vec::new(),
                rx_input: Vec::new(),
                last_spectrum_time: None,
            }),
            total_frames: AtomicI64::new(0),
            time_drift_ms: AtomicI64::new(0),
            active_submodes: AtomicI32::new(config.submodes),
            realign_requested: AtomicBool::new(false),
            running: AtomicBool::new(false),
            awaiting_first_buffer: AtomicBool::new(true),
            capture_epoch: AtomicU64::new(0),
            lifecycle: Mutex::new(LifecycleData {
                state: LifecycleState::Stopped,
                owner: None,
                cancel_start: false,
            }),
            lifecycle_cv: Condvar::new(),
            session_generation: AtomicU64::new(0),
            tx_lifecycle_lock: Mutex::new(()),
            tx_output_stopping: AtomicBool::new(false),
            tx_shutdown: Mutex::new(TxShutdownState {
                requested: false,
                stopping: false,
            }),
            tx_shutdown_cv: Condvar::new(),
            tx_shutdown_pending: AtomicBool::new(false),
            tx: Mutex::new(TxState::default()),
            tx_active: AtomicBool::new(false),
            tx_output_started: AtomicBool::new(false),
            tx_ready: AtomicBool::new(true),
            host_tx_ready_override: AtomicI32::new(-1),
            tx_boost_enabled: AtomicBool::new(config.tx_output_gain_boost_enabled),
            vox_lead_ms: AtomicI32::new(0),
            event_state: Mutex::new(EventQueueState {
                queue: VecDeque::new(),
                dispatch_active: false,
                dispatch_thread: None,
            }),
            event_cv: Condvar::new(),
            rig_state: Mutex::new(RigQueueState {
                state: RigState::default(),
                state_known: false,
                ptt_requested: false,
                stopping: false,
                commands: VecDeque::new(),
                generation: 0,
                enqueued: 0,
                completed: 0,
            }),
            rig_cv: Condvar::new(),
            rig_sequence: AtomicU32::new(0),
            decode_state: Mutex::new(DecodeQueueState {
                queue: VecDeque::new(),
                stop: false,
            }),
            decode_cv: Condvar::new(),
            decode_pressure: AtomicBool::new(false),
            spectrum_state: Mutex::new(SpectrumWorkerState {
                queue: VecDeque::new(),
                stop: false,
            }),
            spectrum_cv: Condvar::new(),
            sync_stats: AtomicBool::new(false),
            workers: Mutex::new(Vec::new()),
        });
        {
            let mut deferred = Vec::new();
            let now = engine.aligned_now();
            {
                let mut cap = engine.capture.lock().unwrap();
                engine.align_ring_locked(&mut cap, now, Some(&mut deferred));
                engine.build_slot_plans_locked(&mut cap, Some(&mut deferred));
            }
            for msg in deferred {
                engine.log_info(&msg);
            }
        }
        let mut handles = Vec::new();
        {
            let e = Arc::clone(&engine);
            handles.push(thread::spawn(move || e.decode_loop()));
        }
        {
            let e = Arc::clone(&engine);
            handles.push(thread::spawn(move || e.spectrum_loop()));
        }
        if has_rig {
            let e = Arc::clone(&engine);
            handles.push(thread::spawn(move || e.rig_loop()));
        }
        if has_audio_out {
            let e = Arc::clone(&engine);
            handles.push(thread::spawn(move || e.tx_shutdown_loop()));
        }
        *engine.workers.lock().unwrap() = handles;
        engine
    }
    fn ptr_id(&self) -> usize {
        self as *const Self as usize
    }
    fn report_error(&self, message: &str) {
        if let Some(logger) = &self.logger {
            logger.log(LogLevel::Error, message);
        }
        if let Ok(mut cbs) = self.callbacks.lock() {
            if let Some(on_err) = cbs.on_error.as_mut() {
                let _ = catch_unwind(AssertUnwindSafe(|| on_err(message)));
            }
        }
    }
    fn log_info(&self, message: &str) {
        if let Some(logger) = &self.logger {
            logger.log(LogLevel::Info, message);
        }
        if let Ok(mut cbs) = self.callbacks.lock() {
            if let Some(on_log) = cbs.on_log.as_mut() {
                let _ = catch_unwind(AssertUnwindSafe(|| on_log(LogLevel::Info, message)));
            }
        }
    }
    fn aligned_now(&self) -> SystemTime {
        clock_math::corrected_time(self.time_drift_ms.load(Ordering::Acquire))
    }
    fn align_ring_locked(
        &self,
        cap: &mut CaptureData,
        wall: SystemTime,
        deferred_logs: Option<&mut Vec<String>>,
    ) {
        cap.ring_drift_ms = self.time_drift_ms.load(Ordering::Acquire);
        self.capture_epoch.fetch_add(1, Ordering::AcqRel);
        {
            let mut dec = self.decode_state.lock().unwrap();
            dec.queue.clear();
            self.decode_pressure.store(false, Ordering::Release);
        }
        self.event_cv.notify_all();
        cap.ring.samples.fill(0);
        let minute_phase =
            clock_math::phase_ms(clock_math::unix_ms(wall), (K_JS8_NTMAX as i64) * 1000);
        let offset = clock_math::sample_at_phase(minute_phase, CAPTURE_RATE);
        cap.ring.params.kin = offset;
        self.total_frames
            .store(i64::from(offset), Ordering::Release);
        cap.previous_position = offset;
        for slot in &mut cap.slots {
            slot.window = -1;
            slot.next = -1;
            slot.last_attempt = -1;
        }
        let msg = format!(
            "Ring buffer aligned to UTC minute: ms_in_minute={}, offset_samples={}, sample_rate={}, drift_ms={}",
            minute_phase,
            offset,
            CAPTURE_RATE,
            self.time_drift_ms.load(Ordering::Acquire)
        );
        if let Some(logs) = deferred_logs {
            logs.push(msg);
        } else {
            self.log_info(&msg);
        }
    }

    fn build_slot_plans_locked(
        &self,
        cap: &mut CaptureData,
        mut deferred_logs: Option<&mut Vec<String>>,
    ) {
        let now = self.aligned_now();
        let (_hour, _min, sec, ms_in_sec) = utc_hms_ms(now);
        let total_ms = sec * 1000 + ms_in_sec;
        for mode in submodes() {
            let period = mode.tx_seconds * CAPTURE_RATE;
            let period_ms = mode.tx_seconds * 1000;
            let ms_into_period = total_ms % period_ms;
            let mut ms_until_next = (period_ms - ms_into_period + mode.start_delay_ms) % period_ms;
            if ms_until_next == 0 {
                ms_until_next = period_ms;
            }
            let mut required = mode.symbol_samples * (JS8_NUM_SYMBOLS as i32)
                + (((0.5 + (mode.start_delay_ms as f64) / 1000.0) * f64::from(CAPTURE_RATE))
                    as i32);
            let mut retry = period;
            if mode.id == SubmodeId::C {
                required = mode.symbol_samples * (JS8_NUM_SYMBOLS as i32);
                retry = TURBO_RETRY_FRAMES;
            }
            cap.slots.push(SlotPlan {
                id: mode.id,
                period,
                required,
                retry,
                window: -1,
                next: -1,
                last_attempt: -1,
            });
            let msg = format!(
                "Submode {}: period={}s, delay={}ms, current={}.{:03}s, next_in={}ms ({} samples)",
                mode.name,
                mode.tx_seconds,
                mode.start_delay_ms,
                sec,
                ms_in_sec,
                ms_until_next,
                (ms_until_next * CAPTURE_RATE) / 1000
            );
            if let Some(logs) = deferred_logs.as_deref_mut() {
                logs.push(msg);
            } else {
                self.log_info(&msg);
            }
        }
    }
    fn set_window(params: &mut DecodeParams, id: SubmodeId, start: i32, size: i32) {
        match id {
            SubmodeId::A => {
                params.kpos_a = start;
                params.ksz_a = size;
            }
            SubmodeId::B => {
                params.kpos_b = start;
                params.ksz_b = size;
            }
            SubmodeId::C => {
                params.kpos_c = start;
                params.ksz_c = size;
            }
            SubmodeId::E => {
                params.kpos_e = start;
                params.ksz_e = size;
            }
            SubmodeId::I => {
                params.kpos_i = start;
                params.ksz_i = size;
            }
        }
    }
    fn schedule_decodes_locked(
        &self,
        cap: &mut CaptureData,
        deferred_logs: &mut Vec<String>,
        session: u64,
    ) {
        let has_on_event = self.callbacks.lock().unwrap().on_event.is_some();
        if !has_on_event {
            return;
        }
        let position = cap.ring.params.kin;
        let previous = cap.previous_position;
        let active = self.active_submodes.load(Ordering::Acquire);
        let mut any = false;
        cap.ring.params.nsubmodes = 0;
        for slot in &mut cap.slots {
            if (active & (1 << (slot.id as i32))) == 0 {
                continue;
            }
            let Some((start, size)) = slot_ready(slot, position, previous) else {
                continue;
            };
            let wrapped = start % (RING_FRAMES as i32);
            Self::set_window(&mut cap.ring.params, slot.id, wrapped, size);
            cap.ring.params.nsubmodes |= 1 << (slot.id as i32);
            any = true;
            let (h, m, s, ms) = utc_hms_ms(SystemTime::now());
            deferred_logs.push(format!(
"Decode ready at UTC {:02}:{:02}:{:02}.{:03}, submode_id={}, kpos_abs={}, kpos_wrapped={}, ksz={}, k={}, k0={}, total_samples={}",
h,
m,
s,
ms,
slot.id as i32,
start,
wrapped,
size,
position,
previous,
self.total_frames.load(Ordering::Acquire)
));
        }
        cap.previous_position = position;
        if !any {
            return;
        }
        let (h, m, s, _) = utc_hms_ms(self.aligned_now());
        cap.ring.params.utc = h * 10_000 + m * 100 + s;
        cap.ring.params.newdat = true;
        cap.ring.params.sync_stats = self.sync_stats.load(Ordering::Acquire);
        let frames_now = self.total_frames.load(Ordering::Acquire);
        self.enqueue_decode(DecodeRequest {
            params: cap.ring.params,
            drift_ms: cap.ring_drift_ms,
            epoch: self.capture_epoch.load(Ordering::Acquire),
            session,
            enqueued_at: Instant::now(),
            oldest_frame: frames_now,
        });
    }
    fn submit_capture_for_session(
        &self,
        buffer: &AudioInputBuffer<'_>,
        capture_session: u64,
    ) -> bool {
        if buffer.format.sample_type != SampleType::Int16 {
            self.report_error("Unsupported sample type");
            return false;
        }
        if self.config.sample_rate_hz != 0
            && buffer.format.sample_rate != self.config.sample_rate_hz
        {
            self.report_error("Unexpected sample rate");
            return false;
        }
        if buffer.format.sample_rate <= 0 {
            self.report_error("Invalid RX sample rate");
            return false;
        }
        let channels = buffer.format.channels;
        if channels <= 0 {
            return false;
        }
        let channels_u = channels as usize;
        let bytes_per_frame = std::mem::size_of::<i16>() * channels_u;
        let frames = buffer.data.len() / bytes_per_frame;
        let mut deferred_logs = Vec::new();
        {
            let mut cap = self.capture.lock().unwrap();
            if capture_session != self.session_generation.load(Ordering::Acquire) {
                return true;
            }
            let first = self.awaiting_first_buffer.swap(false, Ordering::AcqRel);
            if first {
                cap.capture_delivery_timestamps = false;
                cap.expected_capture_at = None;
            }
            let mut discontinuity = false;
            if let Some(captured_at) = buffer.captured_at {
                if !cap.capture_delivery_timestamps {
                    if let Some(expected) = cap.expected_capture_at {
                        let offset_ms = if captured_at >= expected {
                            captured_at.duration_since(expected).as_millis() as i64
                        } else {
                            -(expected.duration_since(captured_at).as_millis() as i64)
                        };
                        if offset_ms < -TIMESTAMP_TOLERANCE_MS {
                            cap.capture_delivery_timestamps = true;
                            deferred_logs.push(
                            "Capture timestamps lag audio sample timeline; using sample continuity"
                                .to_string(),
                        );
                        } else {
                            discontinuity = offset_ms > TIMESTAMP_TOLERANCE_MS;
                        }
                    }
                }
            }
            let realign = self.realign_requested.swap(false, Ordering::AcqRel);
            let rate_changed = cap.rx_rate != buffer.format.sample_rate;
            if first || realign || discontinuity || rate_changed {
                let mut wall = self.aligned_now();
                if let Some(captured_at) = buffer.captured_at {
                    let now_steady = Instant::now();
                    if captured_at >= now_steady {
                        wall += captured_at.duration_since(now_steady);
                    } else {
                        wall -= now_steady.duration_since(captured_at);
                    }
                }
                self.align_ring_locked(&mut cap, wall, Some(&mut deferred_logs));
                cap.rx_resampler.reset();
                cap.rx_fractional.reset();
                cap.rx_pending.clear();
            }
            cap.rx_rate = buffer.format.sample_rate;
            let rx_rate = cap.rx_rate;
            let integral = (rx_rate % CAPTURE_RATE) == 0;
            if integral && cap.rx_resampler.input_rate() != rx_rate {
                cap.rx_resampler.configure(rx_rate, CAPTURE_RATE);
            }
            if !integral && cap.rx_fractional.input_rate() != rx_rate {
                cap.rx_fractional.configure(rx_rate, CAPTURE_RATE);
            }
            if let Some(captured_at) = buffer.captured_at {
                let dur = Duration::from_secs_f64((frames as f64) / f64::from(rx_rate));
                cap.expected_capture_at = Some(captured_at + dur);
            } else {
                cap.expected_capture_at = None;
            }

            // Safely unpack unaligned little-endian i16 bytes
            cap.rx_input.clear();
            cap.rx_input.reserve(frames * channels_u);
            for chunk in buffer.data.chunks_exact(2).take(frames * channels_u) {
                cap.rx_input
                    .push(i16::from_ne_bytes(chunk.try_into().unwrap()));
            }
            cap.capture_log_counter += 1;
            if frames > 0 && cap.capture_log_counter % 100 == 0 {
                let mut sum = 0.0f64;
                for i in 0..frames {
                    let v = f64::from(cap.rx_input[i * channels_u]);
                    sum += v * v;
                }
                deferred_logs.push(format!(
                    "Audio submit: frames={}, rms={:.1}, total_samples={}, kin={}",
                    frames,
                    (sum / (frames as f64)).sqrt(),
                    self.total_frames.load(Ordering::Acquire),
                    cap.ring.params.kin
                ));
            }
            for i in 0..frames {
                let sample = f32::from(cap.rx_input[i * channels_u]);
                cap.rx_pending.push(sample);
            }
            let produced;
            if integral {
                let factor = (rx_rate / CAPTURE_RATE) as usize;
                produced = cap.rx_pending.len() / factor;
                cap.rx_float.resize(produced, 0.0);
                if produced > 0 {
                    let mut consumed = 0usize;
                    let CaptureData {
                        rx_resampler,
                        rx_float,
                        rx_pending,
                        ..
                    } = &mut *cap;
                    rx_resampler.process(&mut rx_float[..produced], || {
                        let s = rx_pending[consumed];
                        consumed += 1;
                        s
                    });
                    rx_pending.drain(..consumed);
                }
            } else {
                let CaptureData {
                    rx_fractional,
                    rx_pending,
                    rx_float,
                    ..
                } = &mut *cap;
                rx_fractional.process(rx_pending, rx_float);
                produced = rx_float.len();
                rx_pending.clear();
            }
            if produced > 0 {
                let size = cap.ring.samples.len();
                let cursor = cap.ring.params.kin as usize;
                for i in 0..produced {
                    let clamped = (cap.rx_float[i].round() as i32).clamp(-32_768, 32_767) as i16;
                    cap.ring.samples[(cursor + i) % size] = clamped;
                }
                cap.ring.params.kin = ((cursor + produced) % size) as i32;
                self.total_frames
                    .fetch_add(produced as i64, Ordering::AcqRel);
            }
            if frames > 0 {
                let now = Instant::now();
                let should_spec = cap
                    .last_spectrum_time
                    .is_none_or(|prev| now.duration_since(prev) >= SPECTRUM_INTERVAL);
                if should_spec {
                    cap.last_spectrum_time = Some(now);
                    self.queue_spectrum(
                        &cap.rx_input,
                        frames,
                        channels_u,
                        buffer.format.sample_rate,
                        capture_session,
                    );
                }
            }
            self.schedule_decodes_locked(&mut cap, &mut deferred_logs, capture_session);
        }
        for msg in deferred_logs {
            self.log_info(&msg);
        }
        true
    }
    fn valid_tx_frame(frame: &str, bits: i32) -> bool {
        let bytes = frame.as_bytes();
        bytes.len() == 12 && (0..=7).contains(&bits) && bytes.iter().all(|&b| word_for(b) != 0xFF)
    }
    fn tx_permitted(&self) -> bool {
        let lc = self.lifecycle.lock().unwrap();
        lc.state == LifecycleState::Running && self.running.load(Ordering::Acquire)
    }
    fn start_tx_output(self: &Arc<Self>) -> bool {
        if !self.request_ptt(true) {
            self.report_error("Rig not online or state unavailable; TX refused");
            return false;
        }
        if self.tx_output_started.load(Ordering::Acquire) {
            return true;
        }
        let mut out_guard = self.audio_out.lock().unwrap();
        let Some(audio_out) = out_guard.as_mut() else {
            return true;
        };
        let mut params = AudioStreamParams::default();
        params.format.sample_rate = self.config.tx_output_rate_hz;
        params.format.channels = 1;
        params.format.sample_type = SampleType::Int16;
        let engine_fill = Arc::clone(self);
        let engine_err = Arc::clone(self);
        let ok = audio_out.start(
            &params,
            Box::new(move |buf| engine_fill.render_tx_audio(buf)),
            Box::new(move |msg| engine_err.report_error(msg)),
        );
        if !ok {
            self.report_error("Failed to start audio output");
        }
        self.tx_output_started.store(ok, Ordering::Release);
        if ok && (!self.running.load(Ordering::Acquire) || !self.tx_active.load(Ordering::Acquire))
        {
            self.tx_output_started.store(false, Ordering::Release);
            audio_out.stop();
            return false;
        }
        ok
    }
    fn render_tx_audio(&self, buffer: &mut AudioOutputBuffer<'_>) -> usize {
        let _scope = ScopedTxAudioCallback::new(self.ptr_id());
        let bytes_per_sample = match buffer.format.sample_type {
            SampleType::Float32 => std::mem::size_of::<f32>(),
            SampleType::Int16 => std::mem::size_of::<i16>(),
        };
        if bytes_per_sample == 0 || buffer.format.channels <= 0 {
            return 0;
        }
        let channels_u = buffer.format.channels as usize;
        let frames = buffer.data.len() / (bytes_per_sample * channels_u);
        if frames == 0 {
            return 0;
        }
        let output_rate = buffer.format.sample_rate;
        if output_rate <= 0 {
            buffer.data.fill(0);
            return buffer.data.len();
        }
        let mut deferred_logs = Vec::new();
        let bytes_written = {
            let mut tx = self.tx.lock().unwrap();
            if !tx.output_logged {
                deferred_logs.push(format!(
                    "TX output format: rate={} Hz, channels={}, type={}",
                    output_rate,
                    buffer.format.channels,
                    if buffer.format.sample_type == SampleType::Float32 {
                        "float"
                    } else {
                        "int16"
                    }
                ));
                tx.output_logged = true;
            }
            if tx.resampler.input_rate() != CAPTURE_RATE
                || tx.resampler.output_rate() != output_rate
            {
                tx.resampler.configure(CAPTURE_RATE, output_rate);
            }
            if tx.float_buf.len() < frames {
                tx.float_buf.resize(frames, 0.0);
            }

            let wall_now = SystemTime::now();
            let steady_now = Instant::now();
            let mut wall_playback = wall_now;
            if let Some(playback_at) = buffer.playback_at {
                if playback_at >= steady_now {
                    wall_playback += playback_at.duration_since(steady_now);
                } else {
                    wall_playback -= steady_now.duration_since(playback_at);
                }
            }

            tx.playback_epoch_ms = clock_math::unix_ms(wall_playback);
            tx.input_sample_index = 0;
            let TxState {
                resampler,
                float_buf,
                modulator,
                queue,
                current,
                settings,
                playback_epoch_ms,
                input_sample_index,
                ..
            } = &mut *tx;
            resampler.process(&mut float_buf[..frames], || {
                let sample = self.next_tx_sample_parts(
                    modulator,
                    queue,
                    current,
                    settings,
                    *playback_epoch_ms,
                    *input_sample_index,
                );
                *input_sample_index += 1;
                sample
            });
            let mut gain = self.config.tx_output_gain.clamp(0.0, 1.0);
            let boost = self.tx_boost_enabled.load(Ordering::Acquire);
            if boost {
                gain *= BOOST_GAIN as f32;
            }
            if gain != 1.0 {
                for s in &mut tx.float_buf[..frames] {
                    *s *= gain;
                }
            }
            tx.log_counter += 1;
            if tx.log_counter % 250 == 0 {
                let mut sum = 0.0f64;
                let mut peak = 0.0f32;
                let mut limited = 0usize;
                for &v in &tx.float_buf[..frames] {
                    let vd = f64::from(v);
                    sum += vd * vd;
                    peak = peak.max(v.abs());
                    if v.abs() > 1.0 {
                        limited += 1;
                    }
                }
                deferred_logs.push(format!(
"TX audio: rate={}, channels={}, frames={}, gain={:.3}, rms={:.4}, peak={:.4}, soft_limited={}, active={}, tuning={}, queue={}",
output_rate,
buffer.format.channels,
frames,
gain,
(sum / (frames as f64)).sqrt(),
peak,
limited,
i32::from(self.tx_active.load(Ordering::Acquire)),
i32::from(tx.settings.tuning),
tx.queue.len()
));
            }
            let mut offset = 0usize;
            if buffer.format.sample_type == SampleType::Float32 {
                for &raw in &tx.float_buf[..frames] {
                    let sample = if boost {
                        raw.tanh()
                    } else {
                        raw.clamp(-1.0, 1.0)
                    };
                    let bytes = sample.to_ne_bytes();
                    for _ in 0..channels_u {
                        buffer.data[offset..offset + 4].copy_from_slice(&bytes);
                        offset += 4;
                    }
                }
            } else {
                for &raw in &tx.float_buf[..frames] {
                    let v = if boost {
                        raw.tanh()
                    } else {
                        raw.clamp(-1.0, 1.0)
                    };
                    let sample = (v * 32_767.0).round() as i16;
                    let bytes = sample.to_ne_bytes();
                    for _ in 0..channels_u {
                        buffer.data[offset..offset + 2].copy_from_slice(&bytes);
                        offset += 2;
                    }
                }
            }
            offset
        };
        for msg in deferred_logs {
            self.log_info(&msg);
        }
        bytes_written
    }
    #[allow(clippy::too_many_arguments)]
    fn next_tx_sample_parts(
        &self,
        modulator: &mut Modulator,
        queue: &mut VecDeque<TxFrame>,
        current: &mut Option<TxFrame>,
        settings: &TxSettings,
        playback_epoch_ms: i64,
        input_sample_index: i64,
    ) -> f32 {
        if !self.tx_active.load(Ordering::Acquire) {
            return 0.0;
        }
        if modulator.is_idle() {
            *current = None;
            if !queue.is_empty() {
                self.start_next_frame_parts(
                    modulator,
                    queue,
                    current,
                    settings,
                    playback_epoch_ms,
                    input_sample_index,
                );
            } else if !settings.tuning {
                self.tx_active.store(false, Ordering::Release);
                let _ = self.request_ptt(false);
                return 0.0;
            }
        }
        if modulator.is_active() && !self.tx_ready.load(Ordering::Acquire) {
            return 0.0;
        }
        modulator.next_sample()
    }
    fn start_next_frame_parts(
        &self,
        modulator: &mut Modulator,
        queue: &mut VecDeque<TxFrame>,
        current: &mut Option<TxFrame>,
        settings: &TxSettings,
        playback_epoch_ms: i64,
        input_sample_index: i64,
    ) {
        let Some(frame) = queue.pop_front() else {
            return;
        };
        let Some(mode) = submode_for_value(settings.submode) else {
            queue.clear();
            self.tx_active.store(false, Ordering::Release);
            return;
        };
        let tones = frame.tones;
        *current = Some(frame);
        let playback_epoch = (playback_epoch_ms > 0)
            .then(|| playback_epoch_ms + input_sample_index * 1000 / i64::from(CAPTURE_RATE));
        modulator.start(
            &tones,
            ModulatorConfig {
                symbol_samples: mode.symbol_samples,
                start_delay_ms: mode.start_delay_ms,
                period_ms: mode.tx_seconds * 1000,
                audio_frequency_hz: settings.audio_frequency_hz,
                tx_delay_s: settings.tx_delay_s,
                tuning: settings.tuning,
                vox_lead_ms: self.vox_lead_ms.load(Ordering::Acquire),
                playback_epoch_ms: playback_epoch,
            },
        );
    }
    fn compute_spectrum(
        bufs: &mut SpectrumComputeBufs,
        data: &[i16],
        frames: usize,
        channels: usize,
        sample_rate: i32,
    ) -> Option<Spectrum> {
        if data.is_empty() || frames == 0 || sample_rate <= 0 {
            return None;
        }
        let limit = frames.min(SPECTRUM_MAX_INPUT);
        let mut n = limit.next_power_of_two();
        if n > limit {
            n >>= 1;
        }
        if n < SPECTRUM_MIN_INPUT {
            return None;
        }
        if n != bufs.n {
            bufs.n = n;
            bufs.window.resize(n, 0.0);
            bufs.samples.resize(n, 0.0);
            bufs.fft.resize(n, Complex64::new(0.0, 0.0));
            for i in 0..n {
                bufs.window[i] = 0.5 * (1.0 - (TAU * (i as f64) / ((n - 1) as f64)).cos());
            }
        }
        let mut power_sum = 0.0f64;
        let mut peak = 0.0f64;
        for i in 0..n {
            let v = f64::from(data[i * channels]);
            power_sum += v * v;
            peak = peak.max(v.abs());
            bufs.samples[i] = v * bufs.window[i];
        }
        for i in 0..n {
            bufs.fft[i] = Complex64::new(bufs.samples[i], 0.0);
        }
        fft_in_place(&mut bufs.fft);
        let mut bins = vec![0.0f32; SPECTRUM_BINS];
        let scale = 1.0 / ((n * n) as f64);
        let source_bins = n / 2;
        let source_bin_hz = f64::from(sample_rate) / (n as f64);
        let target_bin_hz = (f64::from(sample_rate) / 2.0) / (SPECTRUM_BINS as f64);
        for (i, bin_out) in bins.iter_mut().enumerate() {
            let pos = ((i as f64) * target_bin_hz) / source_bin_hz;
            let index = pos as usize;
            let frac = (pos - (index as f64)) as f32;
            let v0 = if index < source_bins {
                (bufs.fft[index].norm_sqr() * scale) as f32
            } else {
                0.0
            };
            let v1 = if index + 1 < source_bins {
                (bufs.fft[index + 1].norm_sqr() * scale) as f32
            } else {
                v0
            };
            *bin_out = v0 + frac * (v1 - v0);
        }
        Some(Spectrum {
            bins,
            bin_hz: target_bin_hz as f32,
            power_db: if power_sum > 0.0 {
                (10.0 * (power_sum / (n as f64)).log10()) as f32
            } else {
                0.0
            },
            peak_db: if peak > 0.0 {
                (20.0 * peak.log10()) as f32
            } else {
                0.0
            },
        })
    }
    fn estimate_drift(task: &DecodeState, decoded: &Decoded) -> i32 {
        let Some(mode) = submode_for_value(decoded.mode) else {
            return task.drift_ms_at_capture as i32;
        };
        let origins = [
            task.params.kpos_a,
            task.params.kpos_b,
            task.params.kpos_c,
            task.params.kpos_e,
            task.params.kpos_i,
        ];
        let origin = origins.get(mode.id as usize).copied().unwrap_or(0);
        clock_math::suggested_drift_ms(
            task.drift_ms_at_capture,
            origin,
            CAPTURE_RATE,
            mode.start_delay_ms,
            mode.tx_seconds * 1000,
            f64::from(decoded.xdt),
        )
    }
    fn emit_event(
        &self,
        event: EventVariant,
        session: u64,
        epoch: u64,
        capture_frame: Option<i64>,
    ) {
        if self.callbacks.lock().unwrap().on_event.is_none() {
            return;
        }
        let current = || {
            self.running.load(Ordering::Acquire)
                && session == self.session_generation.load(Ordering::Acquire)
                && (epoch == 0 || epoch == self.capture_epoch.load(Ordering::Acquire))
                && capture_frame.is_none_or(|cf| {
                    self.total_frames.load(Ordering::Acquire) - cf < (RING_FRAMES as i64)
                })
        };
        if !current() {
            return;
        }
        {
            let mut ev_state = self.event_state.lock().unwrap();
            if !current() {
                return;
            }
            let discardable = |item: &PendingEvent| {
                item.session != self.session_generation.load(Ordering::Acquire)
                    || (item.epoch != 0 && item.epoch != self.capture_epoch.load(Ordering::Acquire))
                    || matches!(
                        item.event,
                        EventVariant::Spectrum(_) | EventVariant::SyncState(_)
                    )
            };
            const MAX_PENDING_EVENTS: usize = 128;
            if matches!(event, EventVariant::Spectrum(_)) {
                if let Some(old) = ev_state
                    .queue
                    .iter_mut()
                    .find(|item| matches!(item.event, EventVariant::Spectrum(_)))
                {
                    *old = PendingEvent {
                        event,
                        session,
                        epoch,
                    };
                    return;
                }
            }
            while ev_state.queue.len() >= MAX_PENDING_EVENTS {
                if let Some(pos) = ev_state.queue.iter().position(discardable) {
                    ev_state.queue.remove(pos);
                } else if matches!(
                    event,
                    EventVariant::Spectrum(_) | EventVariant::SyncState(_)
                ) {
                    return;
                } else {
                    let (guard, _) = self
                        .event_cv
                        .wait_timeout_while(ev_state, Duration::from_millis(20), |st| {
                            st.queue.len() >= MAX_PENDING_EVENTS
                                && current()
                                && !st.queue.iter().any(discardable)
                        })
                        .unwrap();
                    ev_state = guard;
                    if !current() {
                        return;
                    }
                }
            }
            ev_state.queue.push_back(PendingEvent {
                event,
                session,
                epoch,
            });
            if ev_state.dispatch_active {
                return;
            }
            ev_state.dispatch_active = true;
            ev_state.dispatch_thread = Some(thread::current().id());
        }
        loop {
            let next = {
                let mut ev_state = self.event_state.lock().unwrap();
                match ev_state.queue.pop_front() {
                    Some(item) => item,
                    None => {
                        ev_state.dispatch_active = false;
                        ev_state.dispatch_thread = None;
                        self.event_cv.notify_all();
                        return;
                    }
                }
            };
            self.event_cv.notify_all();
            if !self.running.load(Ordering::Acquire)
                || next.session != self.session_generation.load(Ordering::Acquire)
                || (next.epoch != 0 && next.epoch != self.capture_epoch.load(Ordering::Acquire))
            {
                continue;
            }
            let mut cb_guard = self.callbacks.lock().unwrap();
            if let Some(on_event) = cb_guard.on_event.as_mut() {
                let _ = catch_unwind(AssertUnwindSafe(|| on_event(&next.event)));
            }
        }
    }

    fn queue_spectrum(
        &self,
        data: &[i16],
        frames: usize,
        channels: usize,
        sample_rate: i32,
        session: u64,
    ) {
        if !self.running.load(Ordering::Acquire) {
            return;
        }
        let samples = frames.min(SPECTRUM_MAX_INPUT);
        let needed = samples * channels;
        if needed == 0 || data.len() < needed {
            return;
        }
        let mut st = self.spectrum_state.lock().unwrap();
        if st.stop || !self.running.load(Ordering::Acquire) {
            return;
        }
        st.queue.clear();
        st.queue.push_back(SpectrumTask {
            samples: data[..needed].to_vec(),
            frames: samples,
            channels: channels as i32,
            sample_rate,
            session,
            epoch: self.capture_epoch.load(Ordering::Acquire),
        });
        self.spectrum_cv.notify_one();
    }

    fn spectrum_loop(&self) {
        let mut bufs = SpectrumComputeBufs {
            n: 0,
            window: Vec::new(),
            samples: Vec::new(),
            fft: Vec::new(),
        };

        loop {
            let task = {
                let mut st = self.spectrum_state.lock().unwrap();
                while st.queue.is_empty() && !st.stop {
                    st = self.spectrum_cv.wait(st).unwrap();
                }
                if st.stop {
                    return;
                }
                st.queue.pop_front()
            };

            let Some(task) = task else {
                continue;
            };
            if !self.running.load(Ordering::Acquire)
                || task.session != self.session_generation.load(Ordering::Acquire)
                || task.epoch != self.capture_epoch.load(Ordering::Acquire)
            {
                continue;
            }
            if let Some(spectrum) = Self::compute_spectrum(
                &mut bufs,
                &task.samples,
                task.frames,
                task.channels as usize,
                task.sample_rate,
            ) {
                self.emit_event(
                    EventVariant::Spectrum(spectrum),
                    task.session,
                    task.epoch,
                    None,
                );
            }
        }
    }

    fn enqueue_decode(&self, req: DecodeRequest) {
        const MAX_PENDING_DECODES: usize = 6;
        let mut st = self.decode_state.lock().unwrap();
        if st.stop {
            return;
        }
        while st.queue.len() >= MAX_PENDING_DECODES {
            st.queue.pop_front();
        }
        st.queue.push_back(req);
        self.decode_pressure
            .store(st.queue.len() > 1, Ordering::Release);
        self.decode_cv.notify_one();
    }

    fn decode_loop(&self) {
        let mut scratch = DecodeState {
            samples: vec![0i16; RING_FRAMES],
            params: DecodeParams::default(),
            drift_ms_at_capture: 0,
        };

        loop {
            let req = {
                let mut st = self.decode_state.lock().unwrap();
                while st.queue.is_empty() && !st.stop {
                    st = self.decode_cv.wait(st).unwrap();
                }
                if st.stop {
                    return;
                }
                let next = st.queue.pop_front();
                self.decode_pressure
                    .store(st.queue.len() > 1, Ordering::Release);
                next
            };

            let Some(req) = req else {
                continue;
            };

            let current_request = || {
                self.running.load(Ordering::Acquire)
                    && req.session == self.session_generation.load(Ordering::Acquire)
                    && req.epoch == self.capture_epoch.load(Ordering::Acquire)
                    && self.total_frames.load(Ordering::Acquire) - req.oldest_frame
                        < (RING_FRAMES as i64)
            };

            if !current_request() {
                continue;
            }

            {
                let cap = self.capture.lock().unwrap();
                if req.epoch != self.capture_epoch.load(Ordering::Acquire) {
                    continue;
                }
                scratch.samples.copy_from_slice(&cap.ring.samples);
                scratch.params = req.params;
                scratch.drift_ms_at_capture = req.drift_ms;
            }

            let budget = Duration::from_millis(self.config.optional_decode_budget_ms as u64);
            let deadline = req.enqueued_at + budget;
            let req_session = req.session;
            let req_epoch = req.epoch;
            let req_oldest = req.oldest_frame;

            let control = DecodeControl {
                cancel_requested: Some(Arc::new({
                    let running = &self.running as *const AtomicBool as usize;
                    let sess_gen = &self.session_generation as *const AtomicU64 as usize;
                    let cap_epoch = &self.capture_epoch as *const AtomicU64 as usize;
                    let tot_frames = &self.total_frames as *const AtomicI64 as usize;
                    move || unsafe {
                        let r = &*(running as *const AtomicBool);
                        let sg = &*(sess_gen as *const AtomicU64);
                        let ce = &*(cap_epoch as *const AtomicU64);
                        let tf = &*(tot_frames as *const AtomicI64);
                        !r.load(Ordering::Acquire)
                            || req_session != sg.load(Ordering::Acquire)
                            || req_epoch != ce.load(Ordering::Acquire)
                            || tf.load(Ordering::Acquire) - req_oldest >= (RING_FRAMES as i64)
                    }
                })),
                optional_allowed: Some(Arc::new({
                    let running = &self.running as *const AtomicBool as usize;
                    let sess_gen = &self.session_generation as *const AtomicU64 as usize;
                    let cap_epoch = &self.capture_epoch as *const AtomicU64 as usize;
                    let tot_frames = &self.total_frames as *const AtomicI64 as usize;
                    let pressure = &self.decode_pressure as *const AtomicBool as usize;
                    move || unsafe {
                        let r = &*(running as *const AtomicBool);
                        let sg = &*(sess_gen as *const AtomicU64);
                        let ce = &*(cap_epoch as *const AtomicU64);
                        let tf = &*(tot_frames as *const AtomicI64);
                        let pr = &*(pressure as *const AtomicBool);
                        let is_curr = r.load(Ordering::Acquire)
                            && req_session == sg.load(Ordering::Acquire)
                            && req_epoch == ce.load(Ordering::Acquire)
                            && tf.load(Ordering::Acquire) - req_oldest < (RING_FRAMES as i64);
                        is_curr && !pr.load(Ordering::Acquire) && Instant::now() < deadline
                    }
                })),
            };

            let drift_at_capture = scratch.drift_ms_at_capture;
            decode_with_control(
                &scratch,
                |mut ev| {
                    if let EventVariant::Decoded(ref mut dec) = ev {
                        dec.capture_drift_ms = drift_at_capture;
                        dec.drift_ms = Self::estimate_drift(&scratch, dec);
                    }
                    self.emit_event(ev, req.session, req.epoch, Some(req.oldest_frame));
                },
                &control,
            );
        }
    }

    fn request_ptt(&self, on: bool) -> bool {
        let mut st = self.rig_state.lock().unwrap();
        if st.stopping {
            return false;
        }
        if !on {
            if !self.has_rig {
                st.ptt_requested = false;
                return true;
            }
            if !st.ptt_requested && st.commands.is_empty() {
                return true;
            }
            st.ptt_requested = false;
            st.enqueued += 1;
            let generation = st.generation;
            st.commands.push_back(RigCommand {
                on: false,
                generation,
            });
            self.rig_cv.notify_one();
            return true;
        }

        if !self.has_rig {
            return true;
        }
        if !st.state_known || !st.state.online {
            return false;
        }
        st.ptt_requested = true;
        st.enqueued += 1;
        let generation = st.generation;
        st.commands.push_back(RigCommand {
            on: true,
            generation,
        });
        self.rig_cv.notify_one();
        true
    }

    fn rig_loop(&self) {
        loop {
            let (cmd, state_snapshot) = {
                let mut st = self.rig_state.lock().unwrap();
                while st.commands.is_empty() && !st.stopping {
                    st = self.rig_cv.wait(st).unwrap();
                }
                if st.stopping {
                    return;
                }
                let Some(cmd) = st.commands.pop_front() else {
                    continue;
                };
                if cmd.generation != st.generation {
                    st.completed += 1;
                    self.rig_cv.notify_all();
                    continue;
                }
                (cmd, st.state)
            };

            let mut desired = state_snapshot;
            desired.ptt = cmd.on;
            let seq = self.rig_sequence.fetch_add(1, Ordering::Relaxed) + 1;
            if let Some(rig) = self.rig.lock().unwrap().as_mut() {
                rig.apply(&desired, seq);
            }
            let mut st = self.rig_state.lock().unwrap();
            st.completed += 1;
            self.rig_cv.notify_all();
        }
    }
    fn tx_shutdown_loop(&self) {
        loop {
            {
                let mut st = self.tx_shutdown.lock().unwrap();
                while !st.requested && !st.stopping {
                    st = self.tx_shutdown_cv.wait(st).unwrap();
                }
                if st.stopping {
                    return;
                }
                st.requested = false;
            }
            self.stop_tx_output();
            self.tx_shutdown_pending.store(false, Ordering::Release);
            self.tx_shutdown_cv.notify_all();
        }
    }
    fn stop_tx_output(&self) {
        let _lock = self.tx_lifecycle_lock.lock().unwrap();
        self.tx_output_stopping.store(true, Ordering::Release);
        if self.tx_output_started.swap(false, Ordering::AcqRel) {
            if let Some(audio_out) = self.audio_out.lock().unwrap().as_mut() {
                audio_out.stop();
            }
        }
        self.tx_output_stopping.store(false, Ordering::Release);
        self.tx_shutdown_cv.notify_all();
    }
    fn wait_for_tx_output_stopped(&self) {
        let mut st = self.tx_shutdown.lock().unwrap();
        while self.tx_shutdown_pending.load(Ordering::Acquire)
            || self.tx_output_stopping.load(Ordering::Acquire)
        {
            st = self.tx_shutdown_cv.wait(st).unwrap();
        }
    }
    fn update_tx_ready(&self) {
        let override_val = self.host_tx_ready_override.load(Ordering::Acquire);
        let ready = if override_val >= 0 {
            override_val != 0
        } else {
            let st = self.rig_state.lock().unwrap();
            if !self.has_rig {
                true
            } else {
                st.state_known && st.state.online && (!st.ptt_requested || st.state.ptt)
            }
        };
        self.tx_ready.store(ready, Ordering::Release);
    }
}
impl Drop for Js8EngineImpl {
    fn drop(&mut self) {
        {
            let mut st = self.tx_shutdown.lock().unwrap();
            st.stopping = true;
            st.requested = false;
        }
        self.tx_shutdown_cv.notify_all();
        {
            let mut st = self.rig_state.lock().unwrap();
            st.stopping = true;
            st.commands.clear();
        }
        self.rig_cv.notify_all();
        {
            let mut st = self.decode_state.lock().unwrap();
            st.stop = true;
            st.queue.clear();
        }
        self.decode_cv.notify_all();
        {
            let mut st = self.spectrum_state.lock().unwrap();
            st.stop = true;
            st.queue.clear();
        }
        self.spectrum_cv.notify_all();
        for handle in self.workers.lock().unwrap().drain(..) {
            let _ = handle.join();
        }
    }
}
// ---------------------------------------------------------------------------
// Public Js8Engine Trait Implementation
// ---------------------------------------------------------------------------
trait EngineArcExt {
    fn start_arc(self: &Arc<Self>) -> bool;
    fn transmit_message_arc(self: &Arc<Self>, request: &TxMessageRequest) -> bool;
    fn transmit_frame_arc(self: &Arc<Self>, request: &TxFrameRequest) -> bool;
    fn start_tune_arc(
        self: &Arc<Self>,
        audio_frequency_hz: f64,
        submode: i32,
        tx_delay_s: f64,
    ) -> bool;
}
impl EngineArcExt for Js8EngineImpl {
    fn start_arc(self: &Arc<Self>) -> bool {
        let current_tid = thread::current().id();
        {
            let mut lc = self.lifecycle.lock().unwrap();
            if lc.owner == Some(current_tid) {
                self.report_error("Js8Engine::start called reentrantly");
                return false;
            }
            while matches!(
                lc.state,
                LifecycleState::Starting | LifecycleState::Stopping
            ) {
                lc = self.lifecycle_cv.wait(lc).unwrap();
            }
            if lc.state == LifecycleState::Running {
                return true;
            }
            lc.state = LifecycleState::Starting;
            lc.owner = Some(current_tid);
            lc.cancel_start = false;
        }
        let finish_failed_start = |this: &Self, stop_rig: bool, stop_audio: bool| {
            this.running.store(false, Ordering::Release);
            this.awaiting_first_buffer.store(true, Ordering::Release);
            if stop_audio {
                if let Some(ain) = this.audio_in.lock().unwrap().as_mut() {
                    ain.stop();
                }
            }
            if stop_rig {
                if let Some(rig) = this.rig.lock().unwrap().as_mut() {
                    rig.stop();
                }
            }
            {
                let mut st = this.rig_state.lock().unwrap();
                st.state = RigState::default();
                st.state_known = false;
                st.ptt_requested = false;
                st.commands.clear();
                st.generation += 1;
            }
            this.rig_cv.notify_all();
            this.update_tx_ready();
            {
                let mut lc = this.lifecycle.lock().unwrap();
                lc.state = LifecycleState::Stopped;
                lc.owner = None;
                lc.cancel_start = false;
            }
            this.lifecycle_cv.notify_all();
        };
        let mut rig_started = false;
        let has_rig = self.rig.lock().unwrap().is_some();
        if has_rig {
            let ok = {
                let mut rig_guard = self.rig.lock().unwrap();
                if let Some(rig) = rig_guard.as_mut() {
                    let e_state = Arc::clone(self);
                    let e_err = Arc::clone(self);
                    rig.start(
                        Box::new(move |rig_st| {
                            {
                                let mut st = e_state.rig_state.lock().unwrap();
                                st.state = *rig_st;
                                st.state_known = true;
                            }
                            e_state.update_tx_ready();
                        }),
                        Box::new(move |msg| e_err.report_error(msg)),
                    )
                } else {
                    true
                }
            };
            if !ok {
                self.report_error("Failed to start rig control");
                finish_failed_start(self, false, false);
                return false;
            }
            rig_started = true;
            let seq = self.rig_sequence.fetch_add(1, Ordering::Relaxed) + 1;
            if let Some(rig) = self.rig.lock().unwrap().as_mut() {
                rig.request_status(seq);
            }
        }
        self.update_tx_ready();
        let session = self.session_generation.fetch_add(1, Ordering::AcqRel) + 1;
        {
            let mut cap = self.capture.lock().unwrap();
            let now = self.aligned_now();
            self.align_ring_locked(&mut cap, now, None);
            cap.rx_resampler.reset();
            cap.rx_fractional.reset();
            cap.rx_rate = 0;
            cap.rx_pending.clear();
            cap.last_spectrum_time = None;
        }
        self.awaiting_first_buffer.store(true, Ordering::Release);
        self.running.store(true, Ordering::Release);
        let mut audio_started = false;
        if let Some(audio_in) = self.audio_in.lock().unwrap().as_mut() {
            let mut params = AudioStreamParams::default();
            params.format.sample_rate = if self.config.sample_rate_hz != 0 {
                self.config.sample_rate_hz
            } else {
                CAPTURE_RATE
            };
            params.format.channels = 1;
            params.format.sample_type = SampleType::Int16;
            let e_frames = Arc::clone(self);
            let e_err = Arc::clone(self);
            let ok = audio_in.start(
                &params,
                Box::new(move |buf| {
                    let _ = e_frames.submit_capture_for_session(buf, session);
                }),
                Box::new(move |msg| e_err.report_error(msg)),
            );
            if !ok {
                self.report_error("Failed to start audio input");
                finish_failed_start(self, rig_started, false);
                return false;
            }
            audio_started = true;
        }
        let canceled = {
            let mut lc = self.lifecycle.lock().unwrap();
            if lc.cancel_start {
                lc.cancel_start = false;
                true
            } else {
                lc.state = LifecycleState::Running;
                lc.owner = None;
                false
            }
        };
        self.lifecycle_cv.notify_all();
        if canceled {
            finish_failed_start(self, rig_started, audio_started);
            return false;
        }
        true
    }
    fn transmit_message_arc(self: &Arc<Self>, request: &TxMessageRequest) -> bool {
        if !self.tx_permitted() {
            self.report_error("Engine not running; TX refused");
            return false;
        }
        if request.text.is_empty() {
            return false;
        }
        if submode_for_value(request.submode).is_none() {
            self.report_error("Invalid submode for transmit");
            return false;
        }
        let built = build_message_frames(
            &request.my_call,
            &request.my_grid,
            &request.selected_call,
            &request.text,
            request.force_identify,
            request.force_data,
            request.submode,
        );
        if built.frames.is_empty() {
            self.report_error("No frames generated for message");
            return false;
        }
        let costas_arr = costas(costas_for_value(request.submode));
        let mut prepared = Vec::with_capacity(built.frames.len());
        for frame in built.frames {
            if !Self::valid_tx_frame(&frame.text, frame.flags) {
                self.report_error("Invalid generated frame");
                return false;
            }
            let mut tones = [0i32; JS8_NUM_SYMBOLS];
            if legacy_encode(frame.flags, costas_arr, &frame.text, &mut tones).is_err() {
                self.report_error("Failed to encode frame");
                return false;
            }
            prepared.push(TxFrame {
                tones,
                bits: frame.flags,
                frame: frame.text,
            });
        }
        self.wait_for_tx_output_stopped();
        {
            let mut tx = self.tx.lock().unwrap();
            tx.settings = TxSettings {
                submode: request.submode,
                audio_frequency_hz: request.audio_frequency_hz,
                tx_delay_s: request.tx_delay_s,
                tuning: false,
            };
            tx.modulator.stop();
            tx.modulator
                .set_clock_offset_ms(self.time_drift_ms.load(Ordering::Acquire));
            tx.current = None;
            tx.queue.clear();
            for item in prepared {
                tx.queue.push_back(item);
            }
            self.tx_active.store(true, Ordering::Release);
            let playback_ms = tx.playback_epoch_ms;
            let sample_idx = tx.input_sample_index;
            let TxState {
                modulator,
                queue,
                current,
                settings,
                ..
            } = &mut *tx;
            self.start_next_frame_parts(
                modulator,
                queue,
                current,
                settings,
                playback_ms,
                sample_idx,
            );
        }
        if !self.start_tx_output() {
            self.stop_transmit();
            return false;
        }
        true
    }
    fn transmit_frame_arc(self: &Arc<Self>, request: &TxFrameRequest) -> bool {
        if !self.tx_permitted() {
            self.report_error("Engine not running; TX refused");
            return false;
        }
        if !Self::valid_tx_frame(&request.frame, request.bits) {
            self.report_error("Invalid frame for transmit");
            return false;
        }
        if submode_for_value(request.submode).is_none() {
            self.report_error("Invalid submode for transmit");
            return false;
        }
        let mut tones = [0i32; JS8_NUM_SYMBOLS];
        if legacy_encode(
            request.bits,
            costas(costas_for_value(request.submode)),
            &request.frame,
            &mut tones,
        )
        .is_err()
        {
            self.report_error("Failed to encode frame");
            return false;
        }
        self.wait_for_tx_output_stopped();
        {
            let mut tx = self.tx.lock().unwrap();
            tx.settings = TxSettings {
                submode: request.submode,
                audio_frequency_hz: request.audio_frequency_hz,
                tx_delay_s: request.tx_delay_s,
                tuning: false,
            };
            tx.modulator.stop();
            tx.modulator
                .set_clock_offset_ms(self.time_drift_ms.load(Ordering::Acquire));
            tx.current = None;
            tx.queue.clear();
            tx.queue.push_back(TxFrame {
                tones,
                bits: request.bits,
                frame: request.frame.clone(),
            });
            self.tx_active.store(true, Ordering::Release);
            let playback_ms = tx.playback_epoch_ms;
            let sample_idx = tx.input_sample_index;
            let TxState {
                modulator,
                queue,
                current,
                settings,
                ..
            } = &mut *tx;
            self.start_next_frame_parts(
                modulator,
                queue,
                current,
                settings,
                playback_ms,
                sample_idx,
            );
        }
        if !self.start_tx_output() {
            self.stop_transmit();
            return false;
        }
        true
    }
    fn start_tune_arc(
        self: &Arc<Self>,
        audio_frequency_hz: f64,
        submode: i32,
        tx_delay_s: f64,
    ) -> bool {
        if !self.tx_permitted() {
            self.report_error("Engine not running; TX refused");
            return false;
        }
        let Some(mode) = submode_for_value(submode) else {
            self.report_error("Invalid submode for tune");
            return false;
        };
        self.wait_for_tx_output_stopped();
        {
            let mut tx = self.tx.lock().unwrap();
            tx.settings = TxSettings {
                submode,
                audio_frequency_hz,
                tx_delay_s,
                tuning: true,
            };
            tx.modulator.stop();
            tx.modulator
                .set_clock_offset_ms(self.time_drift_ms.load(Ordering::Acquire));
            tx.current = None;
            tx.queue.clear();
            self.tx_active.store(true, Ordering::Release);
            let tones = [0i32; JS8_NUM_SYMBOLS];
            tx.modulator.start(
                &tones,
                ModulatorConfig {
                    symbol_samples: mode.symbol_samples,
                    start_delay_ms: mode.start_delay_ms,
                    period_ms: mode.tx_seconds * 1000,
                    audio_frequency_hz,
                    tx_delay_s,
                    tuning: true,
                    vox_lead_ms: 0,
                    playback_epoch_ms: None,
                },
            );
        }
        if !self.start_tx_output() {
            self.stop_transmit();
            return false;
        }
        true
    }
}
impl Js8Engine for Arc<Js8EngineImpl> {
    fn start(&self) -> bool {
        self.start_arc()
    }
    fn stop(&self) {
        let current_tid = thread::current().id();
        {
            let mut lc = self.lifecycle.lock().unwrap();
            if lc.owner == Some(current_tid) {
                if lc.state == LifecycleState::Starting {
                    lc.cancel_start = true;
                } else {
                    self.report_error("Js8Engine::stop called reentrantly");
                }
                return;
            }
            while matches!(
                lc.state,
                LifecycleState::Starting | LifecycleState::Stopping
            ) {
                lc = self.lifecycle_cv.wait(lc).unwrap();
            }
            if lc.state == LifecycleState::Stopped {
                return;
            }
            lc.state = LifecycleState::Stopping;
            lc.owner = Some(current_tid);
        }
        self.session_generation.fetch_add(1, Ordering::AcqRel);
        self.running.store(false, Ordering::Release);
        self.awaiting_first_buffer.store(true, Ordering::Release);
        {
            let mut spec = self.spectrum_state.lock().unwrap();
            spec.queue.clear();
        }
        {
            let mut dec = self.decode_state.lock().unwrap();
            dec.queue.clear();
            self.decode_pressure.store(false, Ordering::Release);
        }
        {
            let mut ev = self.event_state.lock().unwrap();
            ev.queue.clear();
        }
        self.event_cv.notify_all();
        if let Some(ain) = self.audio_in.lock().unwrap().as_mut() {
            ain.stop();
        }
        self.stop_transmit();
        if let Some(rig) = self.rig.lock().unwrap().as_mut() {
            rig.stop();
        }
        {
            let mut st = self.rig_state.lock().unwrap();
            st.state = RigState::default();
            st.state_known = false;
            st.ptt_requested = false;
            st.commands.clear();
            st.generation += 1;
        }
        self.rig_cv.notify_all();
        self.update_tx_ready();
        {
            let mut lc = self.lifecycle.lock().unwrap();
            lc.state = LifecycleState::Stopped;
            lc.owner = None;
            lc.cancel_start = false;
        }
        self.lifecycle_cv.notify_all();
    }
    fn submit_capture(&self, buffer: &AudioInputBuffer<'_>) -> bool {
        if !self.running.load(Ordering::Acquire) {
            return false;
        }
        let session = self.session_generation.load(Ordering::Acquire);
        if session == 0 {
            return false;
        }
        self.submit_capture_for_session(buffer, session)
    }
    fn transmit_message(&self, request: &TxMessageRequest) -> bool {
        self.transmit_message_arc(request)
    }
    fn transmit_frame(&self, request: &TxFrameRequest) -> bool {
        self.transmit_frame_arc(request)
    }
    fn start_tune(&self, audio_frequency_hz: f64, submode: i32, tx_delay_s: f64) -> bool {
        self.start_tune_arc(audio_frequency_hz, submode, tx_delay_s)
    }
    fn stop_transmit(&self) {
        self.tx_active.store(false, Ordering::Release);
        {
            let mut tx = self.tx.lock().unwrap();
            tx.queue.clear();
            tx.current = None;
            tx.modulator.stop();
            tx.resampler.reset();
            tx.settings.tuning = false;
            tx.output_logged = false;
            tx.playback_epoch_ms = 0;
            tx.input_sample_index = 0;
        }
        let in_tx_callback = TX_RENDER_ENGINE.with(|c| c.get() == self.ptr_id());
        if in_tx_callback {
            let mut st = self.tx_shutdown.lock().unwrap();
            if !st.stopping {
                st.requested = true;
                self.tx_shutdown_pending.store(true, Ordering::Release);
                self.tx_shutdown_cv.notify_one();
            }
        } else {
            self.wait_for_tx_output_stopped();
            self.stop_tx_output();
        }
        let _ = self.request_ptt(false);
    }
    fn is_transmitting(&self) -> bool {
        self.tx_active.load(Ordering::Acquire)
    }
    fn is_transmitting_audio(&self) -> bool {
        if !self.tx_active.load(Ordering::Acquire) {
            return false;
        }
        let tx = self.tx.lock().unwrap();
        tx.modulator.is_active()
    }
    fn tx_milliseconds_until_audio(&self) -> i32 {
        if !self.tx_active.load(Ordering::Acquire) {
            return -1;
        }
        let tx = self.tx.lock().unwrap();
        tx.modulator.milliseconds_until_active()
    }
    fn set_tx_ready(&self, ready: bool) {
        self.host_tx_ready_override
            .store(i32::from(ready), Ordering::Release);
        self.update_tx_ready();
    }
    fn set_tx_boost_enabled(&self, enabled: bool) {
        self.tx_boost_enabled.store(enabled, Ordering::Release);
    }
    fn set_vox_lead_ms(&self, milliseconds: i32) {
        self.vox_lead_ms.store(milliseconds, Ordering::Release);
    }
    fn set_submodes(&self, mut submodes: i32) {
        if submodes == 0 {
            submodes = default_submode_mask();
        }
        self.active_submodes.store(submodes, Ordering::Release);
    }
    fn set_sync_stats(&self, enabled: bool) {
        self.sync_stats.store(enabled, Ordering::Release);
    }
    fn set_time_drift_ms(&self, drift_ms: i64) {
        self.time_drift_ms.store(drift_ms, Ordering::Release);
        {
            let tx = self.tx.lock().unwrap();
            tx.modulator.set_clock_offset_ms(drift_ms);
        }
        self.realign_requested.store(true, Ordering::Release);
    }
    fn time_drift_ms(&self) -> i64 {
        self.time_drift_ms.load(Ordering::Acquire)
    }
}
