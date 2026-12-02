# JS8Core-rust
Port of JS8Core to Rust, use with CAUTION!

A pure-Rust implementation of the **JS8** weak-signal amateur radio digital mode protocol, DSP modem, multi-pass LDPC/OSD decoder, and real-time transceiver engine.

## Features

- **Zero C/C++ Runtime Dependencies**: Self-contained Rust implementation of the JS8 Varicode framing, 8-FSK GFSK modulation, FFT synchronization, symbol tracking, soft-demapping, and `(174, 87)` LDPC + Ordered Statistics Decoding (OSD-4).
- **All Five JS8 Submodes**: Simultaneous multi-submode passband decoding for **Normal (A)**, **Fast (B)**, **Turbo (C)**, **Slow (E)**, and **Ultra (I)**.
- **High Throughput**: Decodes full 12 kHz passbands at **260x–450x real-time** in `--release` builds under 0 dB AWGN with symbol tracking and successive interference cancellation (SIC) enabled.
- **Platform-Agnostic Engine**: Decouples audio I/O, rig CAT/PTT control, timers, logging, storage, and UDP networking behind `Send` trait abstractions.
- **Standalone CLI Transceiver (`js8cli`)**: Included binary for offline waveform generation, offline/piped audio decoding, and interactive terminal operation.

---

## JS8 Submode Specifications

| Submode | ID | Cycle Period | Symbol Duration | Samples / Symbol (12 kHz) | Start Delay |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Normal** | `A` (`0`) | 15 s | 160 ms | 1,920 | 500 ms |
| **Fast** | `B` (`1`) | 10 s | 100 ms | 1,200 | 200 ms |
| **Turbo** | `C` (`2`) | 6 s | 50 ms | 600 | 100 ms |
| **Slow** | `E` (`3`) | 30 s | 320 ms | 3,840 | 500 ms |
| **Ultra** | `I` (`4`) | 4 s | 32 ms | 384 | 100 ms |

---

## Crate Architecture

```text
src/
├── lib.rs                    # Crate root and top-level re-exports
├── types.rs                  # Core audio, rig, tracking, and time-point types
├── events.rs                 # Decoded, Spectrum, SyncState, and EventVariant definitions
├── decode_control.rs         # Cooperative cancellation and optional-pass budget control
├── decoder_state.rs          # Ring buffer state and per-submode decode window parameters
├── traits/                   # Host platform abstraction traits
│   ├── audio.rs              # AudioInput, AudioOutput, AudioInputBuffer, AudioOutputBuffer
│   ├── clock.rs              # Scheduler and TimerHandle
│   ├── logger.rs             # Logger and LogSink
│   ├── network.rs            # UdpChannel, Endpoint, Datagram
│   ├── rig.rs                # RigControl (non-blocking CAT/PTT state updates)
│   └── storage.rs            # Key-value Storage trait
├── protocol/                 # JS8 framing, Varicode, and synchronization sequences
│   ├── constants.rs          # Sample rates (12 kHz RX / 48 kHz TX), symbol counts (79), LDPC sizes
│   ├── costas.rs             # Original and Modified 7x7 Costas synchronization arrays
│   ├── submode.rs            # SubmodeId, Submode profiles, and lookup helpers
│   ├── time_utils.rs         # UTC slot and cycle alignment utilities
│   ├── jsc.rs / jsc_map_data.rs # JS8Call compressed dictionary tables
│   └── varicode/             # Huffman coding, callsign/grid packing, directed/compound frames
├── tx/                       # Transmit DSP chain
│   ├── modulator.rs          # Continuous-phase 8-FSK GFSK Modulator with raised-cosine shaping
│   └── resampler.rs          # Rational sample-rate conversion for TX/RX audio streams
├── dsp/                      # Receive DSP front-end
│   └── resampler.rs          # Fractional and integer RX decimators/resamplers
├── decoder/                  # Multi-pass weak-signal demodulator and FEC
│   ├── legacy_decoder.rs     # Multi-pass ChannelDecoder, SIC subtraction, and legacy_encode
│   ├── ldpc.rs               # (174, 87) Belief Propagation and Wu-Hadjicostis OSD-4 solver
│   ├── soft_likelihoods.rs   # Coherent and non-coherent symbol LLR extraction
│   ├── symbol_tracking.rs    # Fine time and frequency drift estimator (`SymbolTracking::Both`)
│   ├── coherent_costas.rs    # Phase-coherent Costas peak detector
│   ├── tracked_reference.rs  # Phase-tracked waveform synthesis for SIC cancellation
│   ├── aided_redemodulation.rs # Disturbance estimation and adaptive likelihood refinement
│   └── frame_history.rs      # Cross-cycle frame history for multi-frame tracking
└── engine/                   # Real-time ring buffer, slot scheduler, and worker pool
    ├── mod.rs                # Js8Engine trait, Js8EngineImpl, RX/TX pipelines, worker threads
    └── clock_math.rs         # UTC phase alignment and clock drift estimation

example/
└── js8cli.rs                 # Standalone CLI transceiver and passband monitor binary

benches/
└── dsp_and_cli.rs            # In-process DSP/FEC and end-to-end `js8cli` benchmark suite

tests/
├── end_to_end.rs             # Clean, AWGN+drift, and multi-submode integration tests
├── engine_hardening.rs       # Reentrancy, panic isolation, session lifecycle, rig PTT, and near-miss tests
└── bench_submodes.rs         # Release-mode throughput benchmark across all 5 submodes
```

---

## Library Usage

### 1. Running the Real-Time Engine (`Js8Engine`)

```rust
use js8core::engine::{
    EngineCallbacks, EngineConfig, EngineDependencies, TxMessageRequest, make_engine,
};
use js8core::events::EventVariant;
use js8core::protocol::constants::JS8_RX_SAMPLE_RATE;
use js8core::protocol::submode::SubmodeId;
use js8core::traits::AudioInputBuffer;
use js8core::types::{AudioFormat, SampleType, SymbolTracking};

fn main() {
    // Enable Normal (A) and Turbo (C) submodes simultaneously
    let submode_mask = (1 << (SubmodeId::A as i32)) | (1 << (SubmodeId::C as i32));

    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: submode_mask,
        symbol_tracking: SymbolTracking::Both,
        ..Default::default()
    };

    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(|event| {
            if let EventVariant::Decoded(dec) = event {
                println!(
                    "{:06} UTC | {:+3} dB | {:6.1} Hz | {}",
                    dec.utc, dec.snr, dec.frequency, dec.data
                );
            }
        })),
        on_error: Some(Box::new(|err| eprintln!("Engine error: {err}"))),
        on_log: None,
    };

    let engine = make_engine(config, callbacks, EngineDependencies::default());
    assert!(engine.start());

    // Push 12 kHz mono s16le PCM buffers from your audio capture device:
    let format = AudioFormat {
        sample_rate: 12_000,
        channels: 1,
        sample_type: SampleType::Int16,
    };
    let pcm_chunk = vec![0u8; 480 * 2]; // 40 ms frame
    engine.submit_capture(&AudioInputBuffer {
        data: &pcm_chunk,
        format,
        captured_at: None,
    });

    // Queue an outbound JS8 message (requires an AudioOutput backend in EngineDependencies)
    engine.set_tx_ready(true);
    let _ = engine.transmit_message(&TxMessageRequest {
        my_call: "W1AW".into(),
        my_grid: "FN31".into(),
        selected_call: String::new(),
        text: "CQ DX".into(),
        force_identify: false,
        force_data: false,
        submode: 0, // Normal
        audio_frequency_hz: 1500.0,
        tx_delay_s: 0.0,
    });

    engine.stop();
}
```

### 2. Direct Offline Encoding & Modulation

```rust
use js8core::decoder::legacy_decoder::legacy_encode;
use js8core::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use js8core::protocol::costas::{CostasType, costas};
use js8core::protocol::submode::{SubmodeId, find as find_submode};
use js8core::protocol::varicode::build_message_frames;
use js8core::tx::modulator::{Modulator, ModulatorConfig};

let mode = find_submode(SubmodeId::C).unwrap(); // Turbo (6 s)
let built = build_message_frames("W1AW", "FN31", "", "HELLO RUST", false, false, 2);

let mut tones = [0i32; JS8_NUM_SYMBOLS];
legacy_encode(
    built.frames[0].flags,
    costas(CostasType::Modified),
    &built.frames[0].text,
    &mut tones,
)
.unwrap();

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

let total_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
let samples: Vec<f32> = (0..total_samples).map(|_| modulator.next_sample()).collect();
```

---

## `js8cli` Command-Line Transceiver

`js8cli` (`example/js8cli.rs`) provides offline waveform synthesis, live/offline passband decoding, and interactive terminal operation using 12 kHz, 1-channel, 
signed 16-bit little-endian (`s16le`) PCM audio. Additionally provides live soundcard RX/TX via `cpal`, Hamlib `rigctld` CAT/PTT control, 
a JS8Call-compatible JSON-over-UDP API.

### Build

Built with cargo 1.100.1 (3acc79c0c 2026-11-05)


```bash
cargo build --release
# Binary output: target/release/js8cli
```

> [!NOTE]
> On Linux, building with live soundcard support (`cli-hardware`, enabled by default) requires ALSA development headers (`sudo apt install libasound2-dev`). To build the core DSP library without hardware dependencies, pass `--no-default-features --features soft-demapper`.

### CLI Options

| Flag | Description | Default |
| :--- | :--- | :--- |
| `--mode <rx\|tx\|interactive>` | Operating mode | `rx` |
| `--call <CALLSIGN>` | Station callsign | `N0CALL` |
| `--grid <GRID>` | Maidenhead grid locator | `FN20` |
| `--to <CALLSIGN>` | Target callsign for directed transmissions | *(none)* |
| `--text <MESSAGE>` | Message text for `--mode tx` | `"CQ DX"` |
| `--submode <NAME\|all>` | `normal`, `fast`, `turbo`, `slow`, `ultra`, or `all` | `normal` |
| `--freq <HZ>` | Audio passband offset in Hz | `1500` |
| `--audio-in <NAME\|default>` | Live soundcard input device via `cpal` | *(none)* |
| `--audio-out <NAME\|default>` | Live soundcard output device via `cpal` | *(none)* |
| `--list-devices` | List available `cpal` audio input/output devices and exit | `false` |
| `--rigctld <HOST:PORT>` | Connect to Hamlib `rigctld` TCP server (e.g. `127.0.0.1:4532`) | *(none)* |
| `--udp <HOST:PORT>` | Bind JS8Call JSON-over-UDP API server (e.g. `127.0.0.1:2242`) | *(none)* |
| `--udp-dest <HOST:PORT>` | Initial destination peer for unsolicited UDP spot broadcasts | *(none)* |
| `--autoreply` | Enable automatic replies to directed `SNR?`, `GRID?`, `INFO?`, `STATUS?`, and `ACK` queries | `false` |
| `--info <TEXT>` | Station info text returned in response to directed `INFO?` / `STATUS?` queries | `"JS8CORE RUST CLI"` |
| `--beacon-interval <SEC>` | Periodically transmit a heartbeat or CQ beacon every `<SEC>` seconds when idle | *(disabled)* |
| `--beacon-text <TEXT>` | Custom beacon payload for `--beacon-interval` | `"@ALLCALL HB <GRID>"` |
| `--in <PATH\|->` | Input `12 kHz s16le` PCM file or `-` for `stdin` | `-` |
| `--out <PATH\|->` | Output `12 kHz s16le` PCM file or `-` for `stdout` | `js8_tx.raw` |
| `--align-cycle` | Align file playback to UTC cycle start (for offline TX files) | `false` |
| `--verbose` | Print internal engine logs to `stderr` | `false` |

### Examples

```bash
# 1. List available soundcards
./target/release/js8cli --list-devices

# 2. Monitor live soundcard RX across all JS8 submodes and broadcast spots over UDP
./target/release/js8cli \
  --mode rx \
  --audio-in default \
  --submode all \
  --udp 127.0.0.1:2242

# 3. Full live transceiver with soundcard RX/TX, Hamlib rigctld CAT/PTT, JS8Call UDP API, 
# directed auto-replies (SNR?/GRID?/INFO?/ACK), and 60-minute heartbeat
rigctld -m 1040 -r /dev/ttyUSB0 -s 38400 &
./target/release/js8cli \
  --mode interactive \
  --call W1AW \
  --grid FN31 \
  --submode normal \
  --audio-in default \
  --audio-out default \
  --rigctld 127.0.0.1:4532 \
  --udp 127.0.0.1:2242
  --autoreply \
  --info "10W QRP END-FED" \
  --beacon-interval 3600

# 4. Generate a 12 kHz s16le PCM file for a JS8 Turbo message
./target/release/js8cli \
  --mode tx \
  --call W1AW \
  --grid FN31 \
  --submode turbo \
  --freq 1500 \
  --text "HELLO RUST 73" \
  --out /tmp/js8_test.raw

# 5. Decode an offline PCM recording across all submodes
./target/release/js8cli \
  --mode rx \
  --submode all \
  --align-cycle \
  --in /tmp/js8_test.raw

# 6. Monitor live soundcard audio on Linux via ALSA
arecord -q -f S16_LE -r 12000 -c 1 | ./target/release/js8cli --mode rx --submode all --in -

# 7. Run interactive CLI transceiver mode (commands: /freq <Hz>, /abort, /quit)
./target/release/js8cli --mode interactive --call W1AW --grid FN31 --submode normal --out /tmp/tx_out.raw
```

#### Interactive Mode Commands
- `<message>`: Queue a JS8 transmission at the current audio offset
- `/freq <Hz>`: Set the TX audio passband offset in Hz
- `/autoreply [on|off]`: Toggle or set automatic replies to directed `SNR?`, `GRID?`, `INFO?`, `STATUS?`, and `ACK` messages
- `/beacon <sec|off>`: Start, update, or disable periodic CQ/heartbeat beacon transmissions
- `/hb`: Transmit a one-shot `@ALLCALL HB <GRID>` immediately
- `/cq`: Transmit a one-shot `CQ DX <CALL> <GRID>` immediately
- `/devices`: List available `cpal` audio input/output devices
- `/abort`: Abort the active transmission
- `/quit` or `/exit`: Stop the engine and exit

#### Supported JS8Call UDP API Messages (`--udp`)
- **Outbound Events**: `RX.SPOT`, `RX.DIRECTED`, `STATION.CALLSIGN`, `STATION.GRID`, `STATION.STATUS`, `RIG.FREQ`, `RX.BAND_ACTIVITY`, `TX.FRAME`
- **Inbound Commands**: `STATION.GET_CALLSIGN`, `STATION.GET_GRID`, `STATION.GET_STATUS`, `RIG.GET_FREQ`, `RIG.SET_FREQ`, `RX.GET_BAND_ACTIVITY`, `TX.SEND_MESSAGE`, `TX.SET_TEXT`

---

## Testing & Benchmarks

```bash
# Run all library, CLI, and integration tests
cargo test

# Run Clippy across all targets
cargo clippy --all-targets

# Run the release-mode multi-submode performance benchmark
cargo test --release --test bench_submodes -- --nocapture

# Build the release binary and run the full DSP + end-to-end CLI benchmark suite
cargo build --release && cargo bench
```

### Sample Release Benchmark (`cargo bench`)

=== js8core DSP & Decoder Benchmark (5 iterations/submode) ===
| Submode | Period | TX+Mod Avg | Clean RX Avg | 0 dB AWGN Avg | DSP Realtime X |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Normal** | 15 s | 1.64 ms | 56.30 ms | 33.56 ms | **446.9x** |
| **Fast** | 10 s | 1.05 ms | 34.29 ms | 32.35 ms | **309.1x** |
| **Turbo** | 6 s | 0.62 ms | 23.68 ms | 20.02 ms | **299.6x** |
| **Slow** | 30 s | 3.23 ms | 51.52 ms | 71.06 ms | **422.2x** |
| **Ultra** | 4 s | 0.37 ms | 22.22 ms | 15.22 ms | **262.7x** |

=== js8cli End-to-End Binary Benchmark (/home/wmiler/repos/rust/target/release/js8cli) ===
| Submode  | Period | CLI TX Wall | CLI RX Wall | Realtime X |
| :--- | :---: | :---: | :---: | :---: |
| **Normal**   |    15s |    116.45ms |    424.09ms |      **35.4x** |
| **Fast**     |    10s |    119.20ms |    291.78ms |      **34.3x** |
| **Turbo**    |     6s |    144.93ms |    186.37ms |      **32.2x** |
| **Slow**     |    30s |    149.21ms |    818.99ms |      **36.6x** |
| **Ultra**    |     4s |    145.93ms |    133.33ms |      **30.0x** |

### Cargo Features

- `soft-demapper` *(enabled by default)*: Enables coherent and non-coherent soft symbol log-likelihood extraction for improved weak-signal sensitivity.
- `cli-hardware` *(enabled by default)*: Enables `cpal` live soundcard I/O and `serde_json` UDP API support for the `js8cli` binary. To build only the zero-hardware core library:
  ```bash
  cargo build --release --lib --no-default-features --features soft-demapper
  ```

