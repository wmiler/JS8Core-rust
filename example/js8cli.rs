//! `js8cli` - Standalone CLI JS8 transceiver and passband monitor powered by `js8core`.
//!
//! Examples:
//!   # 1. Generate 12 kHz s16le PCM audio for a JS8 message:
//!   cargo run --release -- --mode tx --call W1AW --grid FN31 --submode normal --freq 1500 --text "HELLO RUST" --out tx.raw
//!
//!   # 2. Decode from a 12 kHz s16le PCM file (or `-` for stdin from `arecord` / `parec` / `sox`):
//!   cargo run --release -- --mode rx --submode all --in tx.raw
//!
//!   # 3. Interactive CLI transceiver (type messages to TX while monitoring RX from stdin or file):
//!   arecord -q -f S16_LE -r 12000 -c 1 | cargo run --release -- --mode interactive --call W1AW --grid FN31

use serde_json::{Value, json};
use std::collections::VecDeque;
use std::env;
use std::fs::File;
use std::io::{self, BufRead, BufReader, BufWriter, Read, Write};
use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::process;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{SampleFormat, SampleRate, StreamConfig};

use js8core::decoder::legacy_decoder::legacy_encode;
use js8core::engine::clock_math::{phase_ms, unix_ms};
use js8core::engine::{
    EngineCallbacks, EngineConfig, EngineDependencies, Js8Engine, TxMessageRequest, make_engine,
};
use js8core::events::{Decoded, EventVariant};
use js8core::protocol::constants::{JS8_NUM_SYMBOLS, JS8_RX_SAMPLE_RATE};
use js8core::protocol::costas::{CostasType, costas};
use js8core::protocol::submode::{SubmodeId, find as find_submode};
use js8core::protocol::varicode::{
    build_message_frames, unpack_compound_message, unpack_data_message, unpack_fast_data_message,
    unpack_heartbeat_message,
};
use js8core::traits::{
    AudioErrorHandler, AudioInput, AudioInputBuffer, AudioInputHandler, AudioOutput,
    AudioOutputBuffer, AudioOutputFill, AudioStreamParams, Datagram, Endpoint, RigControl,
    RigErrorHandler, RigStateHandler, UdpChannel,
};
use js8core::tx::modulator::{Modulator, ModulatorConfig};
use js8core::types::{AudioFormat, Mode, RigState, SampleType, Split, SymbolTracking};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CliMode {
    Rx,
    Tx,
    Interactive,
}

#[derive(Debug, Clone)]
struct CliArgs {
    mode: CliMode,
    call: String,
    grid: String,
    to: String,
    text: String,
    submode_arg: String,
    freq_hz: f64,
    input_path: String,
    output_path: String,
    audio_in_dev: Option<String>,
    audio_out_dev: Option<String>,
    rigctld_addr: Option<String>,
    udp_bind: Option<String>,
    udp_dest: Option<String>,
    align_now: bool,
    verbose: bool,
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            mode: CliMode::Rx,
            call: "N0CALL".to_string(),
            grid: "FN20".to_string(),
            to: String::new(),
            text: "CQ DX".to_string(),
            submode_arg: "normal".to_string(),
            freq_hz: 1500.0,
            input_path: "-".to_string(),
            output_path: "js8_tx.raw".to_string(),
            audio_in_dev: None,
            audio_out_dev: None,
            rigctld_addr: None,
            udp_bind: None,
            udp_dest: None,
            align_now: false,
            verbose: false,
        }
    }
}

fn list_cpal_devices() {
    let host = cpal::default_host();
    println!("Audio Host: {}", host.id().name());
    println!("\nInput Devices:");
    if let Ok(devs) = host.input_devices() {
        for (idx, dev) in devs.enumerate() {
            let name = dev.name().unwrap_or_else(|_| "<unknown>".into());
            println!("  [{idx}] {name}");
        }
    }
    println!("\nOutput Devices:");
    if let Ok(devs) = host.output_devices() {
        for (idx, dev) in devs.enumerate() {
            let name = dev.name().unwrap_or_else(|_| "<unknown>".into());
            println!("  [{idx}] {name}");
        }
    }
}

fn print_usage() {
    eprintln!(
        "\
js8core CLI Transceiver & Monitor (12 kHz, 1-ch, s16le PCM)

USAGE:
  js8core [OPTIONS]

OPTIONS:
  --mode <rx|tx|interactive>   Operating mode (default: rx)
  --call <CALLSIGN>            Station callsign (default: N0CALL)
  --grid <GRID>                Maidenhead grid locator (default: FN20)
  --to <CALLSIGN>              Target callsign for directed TX (optional)
  --text <MESSAGE>             Message text for --mode tx (default: \"CQ DX\")
  --submode <NAME|all>         normal, fast, turbo, slow, ultra, or all (default: normal)
  --freq <HZ>                  Audio passband frequency in Hz (default: 1500)
  --audio-in                   Soundcard audio input
  --audio-out                  Soundcard audio output
  --list-devices               List available cpal audio input/output devices and exit
  --rigctld                    rigctld interface
  --udp                        Bind JS8Call JSON-over-UDP API server ie 127.0.0.1:2242
  --udp-dest                   Initial destination peer for unsolicited UDP spot broadcasts
  --autoreply                  Enable automatic replies to directed SNR?, GRID?, INFO?, STATUS?, and ACK queries
  --info <TEXT>                Station info text returned in response to directed INFO? / STATUS? queries
  --beacon-interval <SEC>      Periodically transmit a heartbeat or CQ beacon every <SEC> seconds when idle
  --beacon-text <TEXT>         Custom beacon payload for --beacon-interval
  --in <PATH|->                Input 12 kHz s16le PCM file or '-' for stdin (default: -)
  --out <PATH|->               Output 12 kHz s16le PCM file or '-' for stdout (default: js8_tx.raw)
  --align-cycle                Align simulated file playback to UTC cycle start (for offline TX files)
  --verbose                    Print engine diagnostic logs to stderr
  -h, --help                   Show this help message"
    );
}

fn parse_args() -> CliArgs {
    let mut args = CliArgs::default();
    let mut it = env::args().skip(1);

    while let Some(flag) = it.next() {
        match flag.as_str() {
            "-h" | "--help" => {
                print_usage();
                process::exit(0);
            }
            "--mode" => {
                let v = it.next().unwrap_or_default();
                args.mode = match v.to_ascii_lowercase().as_str() {
                    "rx" => CliMode::Rx,
                    "tx" => CliMode::Tx,
                    "interactive" | "trx" => CliMode::Interactive,
                    other => {
                        eprintln!("Unknown --mode {other:?}");
                        process::exit(2);
                    }
                };
            }
            "--call" => args.call = it.next().unwrap_or(args.call).to_ascii_uppercase(),
            "--grid" => args.grid = it.next().unwrap_or(args.grid).to_ascii_uppercase(),
            "--to" => args.to = it.next().unwrap_or_default().to_ascii_uppercase(),
            "--text" => args.text = it.next().unwrap_or(args.text),
            "--submode" => args.submode_arg = it.next().unwrap_or(args.submode_arg),
            "--freq" => {
                let v = it.next().unwrap_or_default();
                args.freq_hz = v.parse().unwrap_or_else(|_| {
                    eprintln!("Invalid --freq {v:?}");
                    process::exit(2);
                });
            }
            "--in" => args.input_path = it.next().unwrap_or(args.input_path),
            "--out" => args.output_path = it.next().unwrap_or(args.output_path),
            "--list-devices" => {
                list_cpal_devices();
                process::exit(0);
            }
            "--audio-in" => args.audio_in_dev = Some(it.next().unwrap_or_else(|| "default".into())),
            "--audio-out" => {
                args.audio_out_dev = Some(it.next().unwrap_or_else(|| "default".into()))
            }
            "--rigctld" => args.rigctld_addr = Some(it.next().unwrap_or_default()),
            "--udp" => args.udp_bind = Some(it.next().unwrap_or_else(|| "127.0.0.1:2242".into())),
            "--udp-dest" => args.udp_dest = Some(it.next().unwrap_or_default()),
            "--align-cycle" => args.align_now = true,
            "--verbose" => args.verbose = true,
            other => {
                eprintln!("Unknown argument: {other}");
                print_usage();
                process::exit(2);
            }
        }
    }
    args
}

fn parse_submode_single(name: &str) -> Option<(SubmodeId, i32)> {
    match name.to_ascii_lowercase().as_str() {
        "a" | "normal" => Some((SubmodeId::A, 0)),
        "b" | "fast" => Some((SubmodeId::B, 1)),
        "c" | "turbo" => Some((SubmodeId::C, 2)),
        "e" | "slow" => Some((SubmodeId::E, 4)),
        "i" | "ultra" => Some((SubmodeId::I, 8)),
        _ => None,
    }
}

fn parse_submode_mask(name: &str) -> Option<i32> {
    if name.eq_ignore_ascii_case("all") {
        return Some(
            (1 << (SubmodeId::A as i32))
                | (1 << (SubmodeId::B as i32))
                | (1 << (SubmodeId::C as i32))
                | (1 << (SubmodeId::E as i32)),
        );
    }
    let mut mask = 0;
    for part in name.split(',') {
        let (id, _) = parse_submode_single(part.trim())?;
        mask |= 1 << (id as i32);
    }
    (mask != 0).then_some(mask)
}

fn submode_label(mode: i32) -> &'static str {
    match mode {
        0 => "Normal",
        1 => "Fast",
        2 => "Turbo",
        3 | 4 => "Slow",
        8 => "Ultra",
        _ => "Unknown",
    }
}

fn format_decoded_payload(dec: &Decoded) -> String {
    if (dec.frame_type & 4) != 0
        && let Some(fast) = unpack_fast_data_message(&dec.data)
    {
        return fast;
    }
    if let Some(data) = unpack_data_message(&dec.data) {
        return data;
    }
    if let Some(hb) = unpack_heartbeat_message(&dec.data) {
        return hb
            .parts
            .iter()
            .filter(|p| !p.is_empty())
            .cloned()
            .collect::<Vec<_>>()
            .join(" ");
    }
    if let Some(comp) = unpack_compound_message(&dec.data) {
        return comp
            .parts
            .iter()
            .map(|p| p.trim())
            .filter(|p| !p.is_empty())
            .collect::<Vec<_>>()
            .join(" ");
    }
    format!("[raw: {}]", dec.data)
}

fn print_spot(dec: &Decoded) {
    let text = format_decoded_payload(dec);
    println!(
        "{:06} UTC | {:+3} dB | {:+5.2}s | {:6.1} Hz | {:<6} | {}",
        dec.utc,
        dec.snr,
        dec.xdt,
        dec.frequency,
        submode_label(dec.mode),
        text
    );
    let _ = io::stdout().flush();
}

fn select_cpal_input(selector: &str) -> Option<cpal::Device> {
    let host = cpal::default_host();
    if selector.eq_ignore_ascii_case("default") {
        return host.default_input_device();
    }
    let needle = selector.to_ascii_lowercase();
    host.input_devices().ok()?.find(|d| {
        d.name()
            .map(|n| n.to_ascii_lowercase().contains(&needle))
            .unwrap_or(false)
    })
}

fn select_cpal_output(selector: &str) -> Option<cpal::Device> {
    let host = cpal::default_host();
    if selector.eq_ignore_ascii_case("default") {
        return host.default_output_device();
    }
    let needle = selector.to_ascii_lowercase();
    host.output_devices().ok()?.find(|d| {
        d.name()
            .map(|n| n.to_ascii_lowercase().contains(&needle))
            .unwrap_or(false)
    })
}

struct CpalAudioInput {
    device_selector: String,
    stop_tx: Option<Sender<()>>,
    worker: Option<thread::JoinHandle<()>>,
}

impl CpalAudioInput {
    fn new(device_selector: String) -> Self {
        Self {
            device_selector,
            stop_tx: None,
            worker: None,
        }
    }
}

impl AudioInput for CpalAudioInput {
    fn start(
        &mut self,
        params: &AudioStreamParams,
        on_frames: AudioInputHandler,
        on_error: AudioErrorHandler,
    ) -> bool {
        self.stop();
        let _ = params;
        let selector = self.device_selector.clone();
        let err_cb = Arc::new(Mutex::new(on_error));
        let err_worker = Arc::clone(&err_cb);
        let (ready_tx, ready_rx) = mpsc::sync_channel::<Result<(), String>>(1);
        let (stop_tx, stop_rx) = mpsc::channel::<()>();

        let handle = thread::spawn(move || {
            let Some(device) = select_cpal_input(&selector) else {
                let _ = ready_tx.send(Err(format!("Audio input device {selector:?} not found")));
                return;
            };

            let Ok(default_cfg) = device.default_input_config() else {
                let _ = ready_tx.send(Err("Failed to query default input config".to_string()));
                return;
            };

            let target_rate = if let Ok(mut ranges) = device.supported_input_configs() {
                if ranges.any(|r| {
                    r.min_sample_rate().0 <= JS8_RX_SAMPLE_RATE
                        && r.max_sample_rate().0 >= JS8_RX_SAMPLE_RATE
                }) {
                    SampleRate(JS8_RX_SAMPLE_RATE)
                } else {
                    default_cfg.sample_rate()
                }
            } else {
                default_cfg.sample_rate()
            };

            let channels = default_cfg.channels();
            let sample_format = default_cfg.sample_format();
            let config = StreamConfig {
                channels,
                sample_rate: target_rate,
                buffer_size: cpal::BufferSize::Default,
            };

            let engine_format = AudioFormat {
                sample_rate: target_rate.0 as i32,
                channels: 1,
                sample_type: SampleType::Int16,
            };

            let handler = Arc::new(Mutex::new(on_frames));
            let err_stream = Arc::clone(&err_worker);
            let err_callback = move |err: cpal::StreamError| {
                err_stream.lock().unwrap()(&format!("cpal input error: {err}"));
            };

            let ch_usize = channels.max(1) as usize;
            let stream_res = match sample_format {
                SampleFormat::I16 => {
                    let h = Arc::clone(&handler);
                    device.build_input_stream(
                        &config,
                        move |data: &[i16], _| {
                            let frames = data.len() / ch_usize;
                            let mut bytes = Vec::with_capacity(frames * 2);
                            for frame in data.chunks_exact(ch_usize) {
                                bytes.extend_from_slice(&frame[0].to_ne_bytes());
                            }
                            let buf = AudioInputBuffer {
                                data: &bytes,
                                format: engine_format,
                                captured_at: Some(Instant::now()),
                            };
                            h.lock().unwrap()(&buf);
                        },
                        err_callback,
                        None,
                    )
                }
                SampleFormat::F32 => {
                    let h = Arc::clone(&handler);
                    device.build_input_stream(
                        &config,
                        move |data: &[f32], _| {
                            let frames = data.len() / ch_usize;
                            let mut bytes = Vec::with_capacity(frames * 2);
                            for frame in data.chunks_exact(ch_usize) {
                                let s =
                                    (frame[0] * 32_767.0).round().clamp(-32_768.0, 32_767.0) as i16;
                                bytes.extend_from_slice(&s.to_ne_bytes());
                            }
                            let buf = AudioInputBuffer {
                                data: &bytes,
                                format: engine_format,
                                captured_at: Some(Instant::now()),
                            };
                            h.lock().unwrap()(&buf);
                        },
                        err_callback,
                        None,
                    )
                }
                SampleFormat::U16 => {
                    let h = Arc::clone(&handler);
                    device.build_input_stream(
                        &config,
                        move |data: &[u16], _| {
                            let frames = data.len() / ch_usize;
                            let mut bytes = Vec::with_capacity(frames * 2);
                            for frame in data.chunks_exact(ch_usize) {
                                let s = (i32::from(frame[0]) - 32_768) as i16;
                                bytes.extend_from_slice(&s.to_ne_bytes());
                            }
                            let buf = AudioInputBuffer {
                                data: &bytes,
                                format: engine_format,
                                captured_at: Some(Instant::now()),
                            };
                            h.lock().unwrap()(&buf);
                        },
                        err_callback,
                        None,
                    )
                }
                other => {
                    let _ = ready_tx.send(Err(format!("Unsupported cpal input format: {other:?}")));
                    return;
                }
            };

            let stream = match stream_res {
                Ok(s) => {
                    if let Err(e) = s.play() {
                        let _ =
                            ready_tx.send(Err(format!("Failed to start cpal input stream: {e}")));
                        return;
                    }
                    s
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("Failed to build cpal input stream: {e}")));
                    return;
                }
            };

            let _ = ready_tx.send(Ok(()));
            let _ = stop_rx.recv();
            drop(stream);
        });

        match ready_rx.recv() {
            Ok(Ok(())) => {
                self.stop_tx = Some(stop_tx);
                self.worker = Some(handle);
                true
            }
            Ok(Err(msg)) => {
                err_cb.lock().unwrap()(&msg);
                let _ = handle.join();
                false
            }
            Err(_) => {
                err_cb.lock().unwrap()("Audio input worker terminated unexpectedly");
                let _ = handle.join();
                false
            }
        }
    }

    fn stop(&mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

struct CpalAudioOutput {
    device_selector: String,
    stop_tx: Option<Sender<()>>,
    worker: Option<thread::JoinHandle<()>>,
}

impl CpalAudioOutput {
    fn new(device_selector: String) -> Self {
        Self {
            device_selector,
            stop_tx: None,
            worker: None,
        }
    }
}

impl AudioOutput for CpalAudioOutput {
    fn start(
        &mut self,
        params: &AudioStreamParams,
        fill: AudioOutputFill,
        on_error: AudioErrorHandler,
    ) -> bool {
        self.stop();
        let _ = params;
        let selector = self.device_selector.clone();
        let err_cb = Arc::new(Mutex::new(on_error));
        let err_worker = Arc::clone(&err_cb);
        let (ready_tx, ready_rx) = mpsc::sync_channel::<Result<(), String>>(1);
        let (stop_tx, stop_rx) = mpsc::channel::<()>();

        let handle = thread::spawn(move || {
            let Some(device) = select_cpal_output(&selector) else {
                let _ = ready_tx.send(Err(format!("Audio output device {selector:?} not found")));
                return;
            };

            let Ok(default_cfg) = device.default_output_config() else {
                let _ = ready_tx.send(Err("Failed to query default output config".to_string()));
                return;
            };

            let sample_rate = default_cfg.sample_rate();
            let channels = default_cfg.channels();
            let sample_format = default_cfg.sample_format();
            let config = StreamConfig {
                channels,
                sample_rate,
                buffer_size: cpal::BufferSize::Default,
            };

            let engine_format = AudioFormat {
                sample_rate: sample_rate.0 as i32,
                channels: 1,
                sample_type: SampleType::Int16,
            };

            let fill_cb = Arc::new(Mutex::new(fill));
            let err_stream = Arc::clone(&err_worker);
            let err_callback = move |err: cpal::StreamError| {
                err_stream.lock().unwrap()(&format!("cpal output error: {err}"));
            };

            let ch_usize = channels.max(1) as usize;
            let stream_res = match sample_format {
                SampleFormat::F32 => {
                    let f = Arc::clone(&fill_cb);
                    device.build_output_stream(
                        &config,
                        move |out: &mut [f32], _| {
                            let frames = out.len() / ch_usize;
                            let mut raw = vec![0u8; frames * 2];
                            let mut buf = AudioOutputBuffer {
                                data: &mut raw,
                                format: engine_format,
                                playback_at: Some(Instant::now()),
                            };
                            let written = f.lock().unwrap()(&mut buf);
                            for (i, frame) in out.chunks_exact_mut(ch_usize).enumerate() {
                                let val = if i < written {
                                    let s = i16::from_ne_bytes([raw[i * 2], raw[i * 2 + 1]]);
                                    f32::from(s) / 32_768.0
                                } else {
                                    0.0
                                };
                                frame.fill(val);
                            }
                        },
                        err_callback,
                        None,
                    )
                }
                SampleFormat::I16 => {
                    let f = Arc::clone(&fill_cb);
                    device.build_output_stream(
                        &config,
                        move |out: &mut [i16], _| {
                            let frames = out.len() / ch_usize;
                            let mut raw = vec![0u8; frames * 2];
                            let mut buf = AudioOutputBuffer {
                                data: &mut raw,
                                format: engine_format,
                                playback_at: Some(Instant::now()),
                            };
                            let written = f.lock().unwrap()(&mut buf);
                            for (i, frame) in out.chunks_exact_mut(ch_usize).enumerate() {
                                let val = if i < written {
                                    i16::from_ne_bytes([raw[i * 2], raw[i * 2 + 1]])
                                } else {
                                    0
                                };
                                frame.fill(val);
                            }
                        },
                        err_callback,
                        None,
                    )
                }
                other => {
                    let _ =
                        ready_tx.send(Err(format!("Unsupported cpal output format: {other:?}")));
                    return;
                }
            };

            let stream = match stream_res {
                Ok(s) => {
                    if let Err(e) = s.play() {
                        let _ =
                            ready_tx.send(Err(format!("Failed to start cpal output stream: {e}")));
                        return;
                    }
                    s
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("Failed to build cpal output stream: {e}")));
                    return;
                }
            };

            let _ = ready_tx.send(Ok(()));
            let _ = stop_rx.recv();
            drop(stream);
        });

        match ready_rx.recv() {
            Ok(Ok(())) => {
                self.stop_tx = Some(stop_tx);
                self.worker = Some(handle);
                true
            }
            Ok(Err(msg)) => {
                err_cb.lock().unwrap()(&msg);
                let _ = handle.join();
                false
            }
            Err(_) => {
                err_cb.lock().unwrap()("Audio output worker terminated unexpectedly");
                let _ = handle.join();
                false
            }
        }
    }

    fn stop(&mut self) {
        if let Some(tx) = self.stop_tx.take() {
            let _ = tx.send(());
        }
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}
enum RigWorkerMsg {
    Apply(RigState, u32),
    PollStatus(u32),
    Stop,
}
fn parse_hamlib_mode(s: &str) -> Mode {
    match s.trim().to_ascii_uppercase().as_str() {
        "USB" => Mode::USB,
        "LSB" => Mode::LSB,
        "PKTUSB" | "DATA-U" | "DIGU" => Mode::USB,
        "PKTLSB" | "DATA-L" | "DIGL" => Mode::LSB,
        "CW" | "CWR" => Mode::CW,
        "FM" | "PKTFM" => Mode::FM,
        "AM" => Mode::AM,
        _ => Mode::default(),
    }
}
fn hamlib_mode_str(mode: Mode) -> Option<&'static str> {
    match mode {
        Mode::USB => Some("USB"),
        Mode::LSB => Some("LSB"),
        Mode::CW => Some("CW"),
        Mode::FM => Some("FM"),
        Mode::AM => Some("AM"),
        _ => None,
    }
}
struct HamlibRigControl {
    addr: String,
    tx: Option<Sender<RigWorkerMsg>>,
    worker: Option<thread::JoinHandle<()>>,
}
impl HamlibRigControl {
    fn new(addr: String) -> Self {
        Self {
            addr,
            tx: None,
            worker: None,
        }
    }
    fn send_cmd(
        stream: &mut TcpStream,
        reader: &mut BufReader<TcpStream>,
        cmd: &str,
    ) -> io::Result<String> {
        stream.write_all(cmd.as_bytes())?;
        stream.flush()?;
        let mut line = String::new();
        reader.read_line(&mut line)?;
        Ok(line.trim().to_string())
    }
    fn poll_rig_state(
        stream: &mut TcpStream,
        reader: &mut BufReader<TcpStream>,
        state: &mut RigState,
    ) -> io::Result<()> {
        if let Ok(freq_str) = Self::send_cmd(
            stream, reader, "f
",
        ) && let Ok(hz) = freq_str.parse::<u64>()
        {
            state.rx_frequency = hz;
            if state.split == Split::default() {
                state.tx_frequency = hz;
            }
        }
        if let Ok(ptt_str) = Self::send_cmd(
            stream, reader, "t
",
        ) && let Ok(ptt_val) = ptt_str.parse::<i32>()
        {
            state.ptt = ptt_val != 0;
        }
        if let Ok(mode_str) = Self::send_cmd(
            stream, reader, "m
",
        ) {
            let mut passband = String::new();
            let _ = reader.read_line(&mut passband);
            if !mode_str.starts_with("RPRT") {
                state.mode = parse_hamlib_mode(&mode_str);
            }
        }
        state.online = true;
        Ok(())
    }
}
impl RigControl for HamlibRigControl {
    fn start(&mut self, mut on_state: RigStateHandler, mut on_error: RigErrorHandler) -> bool {
        self.stop();
        let addr = self.addr.clone();
        let (tx, rx): (Sender<RigWorkerMsg>, Receiver<RigWorkerMsg>) = mpsc::channel();
        self.tx = Some(tx);
        self.worker = Some(thread::spawn(move || {
            let mut stream = match TcpStream::connect(&addr) {
                Ok(s) => s,
                Err(e) => {
                    on_error(&format!("Failed to connect to rigctld at {addr}: {e}"));
                    return;
                }
            };
            let _ = stream.set_read_timeout(Some(Duration::from_millis(1000)));
            let _ = stream.set_write_timeout(Some(Duration::from_millis(1000)));
            let Ok(read_clone) = stream.try_clone() else {
                on_error("Failed to clone rigctld TCP socket");
                return;
            };
            let mut reader = BufReader::new(read_clone);
            let mut current = RigState::default();
            if Self::poll_rig_state(&mut stream, &mut reader, &mut current).is_ok() {
                on_state(&current);
            }
            while let Ok(msg) = rx.recv() {
                match msg {
                    RigWorkerMsg::Stop => {
                        let _ = Self::send_cmd(
                            &mut stream,
                            &mut reader,
                            "T 0
",
                        );
                        break;
                    }
                    RigWorkerMsg::PollStatus(_seq) => {
                        if Self::poll_rig_state(&mut stream, &mut reader, &mut current).is_ok() {
                            on_state(&current);
                        } else {
                            current.online = false;
                            on_state(&current);
                        }
                    }
                    RigWorkerMsg::Apply(desired, _seq) => {
                        if desired.rx_frequency > 0 && desired.rx_frequency != current.rx_frequency
                        {
                            let cmd = format!(
                                "F {}
",
                                desired.rx_frequency
                            );
                            let _ = Self::send_cmd(&mut stream, &mut reader, &cmd);
                        }
                        if desired.mode != Mode::default()
                            && desired.mode != current.mode
                            && let Some(mode_name) = hamlib_mode_str(desired.mode)
                        {
                            let cmd = format!(
                                "M {mode_name} 0
"
                            );
                            let _ = Self::send_cmd(&mut stream, &mut reader, &cmd);
                        }
                        let ptt_cmd = if desired.ptt {
                            "T 1
"
                        } else {
                            "T 0
"
                        };
                        if let Err(e) = Self::send_cmd(&mut stream, &mut reader, ptt_cmd) {
                            on_error(&format!("rigctld PTT command failed: {e}"));
                            current.online = false;
                        } else {
                            current.ptt = desired.ptt;
                            if desired.rx_frequency > 0 {
                                current.rx_frequency = desired.rx_frequency;
                            }
                            if desired.tx_frequency > 0 {
                                current.tx_frequency = desired.tx_frequency;
                            }
                            if desired.mode != Mode::default() {
                                current.mode = desired.mode;
                            }
                            current.online = true;
                        }
                        on_state(&current);
                    }
                }
            }
        }));
        true
    }
    fn stop(&mut self) {
        if let Some(tx) = self.tx.take() {
            let _ = tx.send(RigWorkerMsg::Stop);
        }
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
    fn apply(&mut self, desired: &RigState, sequence_number: u32) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(RigWorkerMsg::Apply(*desired, sequence_number));
        }
    }
    fn request_status(&mut self, sequence_number: u32) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(RigWorkerMsg::PollStatus(sequence_number));
        }
    }
}
// ---------------------------------------------------------------------------
// JS8Call JSON-over-UDP API (UdpChannel Implementation)
// ---------------------------------------------------------------------------
type UdpRecvCb = Box<dyn FnMut(&Endpoint, &[u8]) + Send + 'static>;
type UdpErrCb = Box<dyn FnMut(&str) + Send + 'static>;
struct StdUdpChannel {
    socket: Option<Arc<UdpSocket>>,
    on_receive: Option<UdpRecvCb>,
    on_error: Option<UdpErrCb>,
    running: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}
impl StdUdpChannel {
    fn new() -> Self {
        Self {
            socket: None,
            on_receive: None,
            on_error: None,
            running: Arc::new(AtomicBool::new(false)),
            worker: None,
        }
    }
}
impl UdpChannel for StdUdpChannel {
    fn set_handlers(&mut self, on_receive: UdpRecvCb, on_error: UdpErrCb) {
        self.on_receive = Some(on_receive);
        self.on_error = Some(on_error);
    }
    fn bind(&mut self, endpoint: &Endpoint) -> bool {
        self.close();
        let target = format!("{}:{}", endpoint.host, endpoint.port);
        let sock = match UdpSocket::bind(&target) {
            Ok(s) => s,
            Err(e) => {
                if let Some(err_cb) = &mut self.on_error {
                    err_cb(&format!("Failed to bind UDP socket {target}: {e}"));
                }
                return false;
            }
        };
        let _ = sock.set_read_timeout(Some(Duration::from_millis(100)));
        let sock = Arc::new(sock);
        self.socket = Some(Arc::clone(&sock));
        let Some(mut recv_cb) = self.on_receive.take() else {
            return false;
        };
        let mut err_cb = self.on_error.take();
        let running = Arc::clone(&self.running);
        running.store(true, Ordering::Release);
        self.worker = Some(thread::spawn(move || {
            let mut buf = [0u8; 8192];
            while running.load(Ordering::Acquire) {
                match sock.recv_from(&mut buf) {
                    Ok((len, src)) => {
                        let peer = Endpoint {
                            host: src.ip().to_string(),
                            port: src.port(),
                        };
                        recv_cb(&peer, &buf[..len]);
                    }
                    Err(ref e)
                        if e.kind() == io::ErrorKind::WouldBlock
                            || e.kind() == io::ErrorKind::TimedOut => {}
                    Err(e) => {
                        if running.load(Ordering::Acquire)
                            && let Some(cb) = &mut err_cb
                        {
                            cb(&format!("UDP recv error: {e}"));
                        }
                        break;
                    }
                }
            }
        }));
        true
    }
    fn send(&mut self, datagram: &Datagram) -> bool {
        let Some(sock) = &self.socket else {
            return false;
        };
        let dest = format!(
            "{}:{}",
            datagram.destination.host, datagram.destination.port
        );
        sock.send_to(&datagram.payload, &dest).is_ok()
    }
    fn close(&mut self) {
        self.running.store(false, Ordering::Release);
        self.socket.take();
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}
struct UdpSharedState {
    channel: StdUdpChannel,
    peers: Vec<Endpoint>,
    recent_spots: VecDeque<Value>,
    dial_hz: u64,
    offset_hz: f64,
    submode_val: i32,
}
#[derive(Clone)]
struct Js8CallUdpBridge {
    call: String,
    grid: String,
    state: Arc<Mutex<UdpSharedState>>,
}
impl Js8CallUdpBridge {
    fn start(
        bind_addr: String,
        initial_dest: Option<String>,
        args: &CliArgs,
        engine: &Arc<dyn Js8Engine>,
        shared_freq: &Arc<Mutex<f64>>,
    ) -> Option<Self> {
        let (_, submode_val) = parse_submode_single(&args.submode_arg).unwrap_or((SubmodeId::A, 0));
        let mut peers = Vec::new();
        if let Some(dest_str) = initial_dest
            && let Ok(addr) = dest_str.parse::<SocketAddr>()
        {
            peers.push(Endpoint {
                host: addr.ip().to_string(),
                port: addr.port(),
            });
        }
        let state = Arc::new(Mutex::new(UdpSharedState {
            channel: StdUdpChannel::new(),
            peers,
            recent_spots: VecDeque::with_capacity(64),
            dial_hz: 14_078_000,
            offset_hz: args.freq_hz,
            submode_val,
        }));
        let bridge = Self {
            call: args.call.clone(),
            grid: args.grid.clone(),
            state: Arc::clone(&state),
        };
        let rx_bridge = bridge.clone();
        let rx_engine = Arc::clone(engine);
        let rx_freq = Arc::clone(shared_freq);
        let bind_ep = if let Ok(addr) = bind_addr.parse::<SocketAddr>() {
            Endpoint {
                host: addr.ip().to_string(),
                port: addr.port(),
            }
        } else {
            Endpoint {
                host: "127.0.0.1".to_string(),
                port: 2242,
            }
        };
        let opened = {
            let mut st = state.lock().unwrap();
            st.channel.set_handlers(
                Box::new(move |peer, payload| {
                    let dgram = Datagram {
                        destination: peer.clone(),
                        payload: payload.to_vec(),
                    };
                    rx_bridge.handle_datagram(&dgram, &rx_engine, &rx_freq);
                }),
                Box::new(|err| eprintln!("[UDP Error] {err}")),
            );
            st.channel.bind(&bind_ep)
        };
        if opened {
            eprintln!("JS8Call UDP API listening on {bind_addr}");
            Some(bridge)
        } else {
            None
        }
    }
    fn stop(&self) {
        self.state.lock().unwrap().channel.close();
    }
    fn send_json_to(&self, peer: &Endpoint, msg_type: &str, value: &str, params: Value) {
        let mut payload = json!({
        "type": msg_type,
        "value": value,
        "params": params,
        })
        .to_string();
        payload.push('\n');
        let dgram = Datagram {
            destination: peer.clone(),
            payload: payload.into_bytes(),
        };
        let _ = self.state.lock().unwrap().channel.send(&dgram);
    }
    fn broadcast_json(&self, msg_type: &str, value: &str, params: Value) {
        let peers = self.state.lock().unwrap().peers.clone();
        for peer in &peers {
            self.send_json_to(peer, msg_type, value, params.clone());
        }
    }
    fn emit_decoded(&self, dec: &Decoded) {
        let text = format_decoded_payload(dec);
        let tokens: Vec<&str> = text.split_whitespace().collect();
        let from_call = tokens.first().copied().unwrap_or("");
        let to_call = tokens.get(1).copied().unwrap_or("");
        let grid = tokens
            .last()
            .copied()
            .filter(|t| t.len() == 4 && t.chars().take(2).all(|c| c.is_ascii_alphabetic()))
            .unwrap_or("");
        let (dial_hz, speed) = {
            let st = self.state.lock().unwrap();
            (st.dial_hz, st.submode_val)
        };
        let offset_hz = dec.frequency.round() as u64;
        let rf_freq = dial_hz + offset_hz;
        let spot_params = json!({
        "CALL": from_call,
        "GRID": grid,
        "SNR": dec.snr,
        "FREQ": rf_freq,
        "DIAL": dial_hz,
        "OFFSET": offset_hz,
        "SPEED": speed,
        "TDRIFT": dec.xdt,
        "UTC": dec.utc,
        "TEXT": text,
        "EXTRA": "",
        "_ID": unix_ms(SystemTime::now()),
        });
        {
            let mut st = self.state.lock().unwrap();
            if st.recent_spots.len() >= 64 {
                st.recent_spots.pop_front();
            }
            st.recent_spots.push_back(spot_params.clone());
        }
        self.broadcast_json("RX.SPOT", "", spot_params.clone());
        if !to_call.is_empty() && (to_call == self.call || to_call.starts_with('@')) {
            let mut dir_params = spot_params;
            dir_params["FROM"] = json!(from_call);
            dir_params["TO"] = json!(to_call);
            dir_params["CMD"] = json!(tokens.get(2).copied().unwrap_or(""));
            self.broadcast_json("RX.DIRECTED", &text, dir_params);
        }
    }
    fn handle_datagram(
        &self,
        dgram: &Datagram,
        engine: &Arc<dyn Js8Engine>,
        shared_freq: &Arc<Mutex<f64>>,
    ) {
        let sender = &dgram.destination;
        {
            let mut st = self.state.lock().unwrap();
            if !st
                .peers
                .iter()
                .any(|p| p.host == sender.host && p.port == sender.port)
            {
                st.peers.push(sender.clone());
            }
        }
        let Ok(raw_str) = std::str::from_utf8(&dgram.payload) else {
            return;
        };
        for line in raw_str.lines() {
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            let Ok(msg) = serde_json::from_str::<Value>(trimmed) else {
                continue;
            };
            let msg_type = msg.get("type").and_then(Value::as_str).unwrap_or("");
            let value_str = msg.get("value").and_then(Value::as_str).unwrap_or("");
            let params = msg.get("params").cloned().unwrap_or_else(|| json!({}));
            let req_id = params.get("_ID").cloned().unwrap_or(Value::Null);
            match msg_type {
                "STATION.GET_CALLSIGN" => {
                    self.send_json_to(
                        sender,
                        "STATION.CALLSIGN",
                        &self.call,
                        json!({ "_ID": req_id }),
                    );
                }
                "STATION.GET_GRID" => {
                    self.send_json_to(sender, "STATION.GRID", &self.grid, json!({ "_ID": req_id }));
                }
                "STATION.GET_STATUS" => {
                    let (dial, offset, speed) = {
                        let st = self.state.lock().unwrap();
                        (st.dial_hz, st.offset_hz.round() as u64, st.submode_val)
                    };
                    self.send_json_to(
                        sender,
                        "STATION.STATUS",
                        "",
                        json!({
                        "DIAL": dial,
                        "OFFSET": offset,
                        "FREQ": dial + offset,
                        "SPEED": speed,
                        "TX": engine.is_transmitting(),
                        "_ID": req_id,
                        }),
                    );
                }
                "RIG.GET_FREQ" => {
                    let (dial, offset) = {
                        let st = self.state.lock().unwrap();
                        (st.dial_hz, st.offset_hz.round() as u64)
                    };
                    self.send_json_to(
                        sender,
                        "RIG.FREQ",
                        "",
                        json!({
                        "DIAL": dial,
                        "OFFSET": offset,
                        "FREQ": dial + offset,
                        "_ID": req_id,
                        }),
                    );
                }
                "RIG.SET_FREQ" => {
                    let new_offset = params.get("OFFSET").and_then(Value::as_f64);
                    let new_dial = params.get("DIAL").and_then(Value::as_u64);
                    let (dial, offset) = {
                        let mut st = self.state.lock().unwrap();
                        if let Some(off) = new_offset {
                            st.offset_hz = off;
                            *shared_freq.lock().unwrap() = off;
                        }
                        if let Some(d) = new_dial {
                            st.dial_hz = d;
                        }
                        (st.dial_hz, st.offset_hz.round() as u64)
                    };
                    self.send_json_to(
                        sender,
                        "RIG.FREQ",
                        "",
                        json!({
                        "DIAL": dial,
                        "OFFSET": offset,
                        "FREQ": dial + offset,
                        "_ID": req_id,
                        }),
                    );
                }
                "RX.GET_BAND_ACTIVITY" => {
                    let spots: Vec<Value> = self
                        .state
                        .lock()
                        .unwrap()
                        .recent_spots
                        .iter()
                        .cloned()
                        .collect();
                    self.send_json_to(
                        sender,
                        "RX.BAND_ACTIVITY",
                        "",
                        json!({
                        "BAND_ACTIVITY": spots,
                        "_ID": req_id,
                        }),
                    );
                }
                "TX.SEND_MESSAGE" | "TX.SET_TEXT" => {
                    let text = if !value_str.is_empty() {
                        value_str.to_string()
                    } else {
                        params
                            .get("TEXT")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string()
                    };
                    if text.is_empty() {
                        continue;
                    }
                    let selected_call = params
                        .get("TO")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_ascii_uppercase();
                    let (offset, speed) = {
                        let mut st = self.state.lock().unwrap();
                        if let Some(off) = params.get("OFFSET").and_then(Value::as_f64) {
                            st.offset_hz = off;
                            *shared_freq.lock().unwrap() = off;
                        }
                        if let Some(sp) = params.get("SPEED").and_then(Value::as_i64) {
                            st.submode_val = sp as i32;
                        }
                        (st.offset_hz, st.submode_val)
                    };
                    let req = TxMessageRequest {
                        my_call: self.call.clone(),
                        my_grid: self.grid.clone(),
                        selected_call,
                        text: text.clone(),
                        force_identify: false,
                        force_data: false,
                        submode: speed,
                        audio_frequency_hz: offset,
                        tx_delay_s: 0.0,
                    };
                    let ok = engine.transmit_message(&req);
                    self.send_json_to(
                        sender,
                        "TX.FRAME",
                        &text,
                        json!({
                        "QUEUED": ok,
                        "OFFSET": offset.round() as u64,
                        "SPEED": speed,
                        "_ID": req_id,
                        }),
                    );
                }
                _ => {}
            }
        }
    }
}
/// Offline TX generator: encodes `args.text` and writes 12 kHz s16le PCM to `args.output_path`.
fn run_tx_offline(args: &CliArgs) {
    let (submode_id, submode_val) = parse_submode_single(&args.submode_arg).unwrap_or_else(|| {
        eprintln!(
            "TX mode requires a single submode (normal, fast, turbo, slow, ultra), got {:?}",
            args.submode_arg
        );
        process::exit(2);
    });
    let mode = find_submode(submode_id).expect("valid submode");

    let built = build_message_frames(
        &args.call,
        &args.grid,
        &args.to,
        &args.text,
        false,
        false,
        submode_val,
    );
    if built.frames.is_empty() {
        eprintln!("Failed to frame message {:?}", args.text);
        process::exit(1);
    }

    let sync = costas(if submode_id == SubmodeId::A {
        CostasType::Original
    } else {
        CostasType::Modified
    });

    let mut out: Box<dyn Write> = if args.output_path == "-" {
        Box::new(BufWriter::new(io::stdout().lock()))
    } else {
        let f = File::create(&args.output_path).unwrap_or_else(|e| {
            eprintln!("Failed to create {:?}: {e}", args.output_path);
            process::exit(1);
        });
        Box::new(BufWriter::new(f))
    };

    let mut total_samples = 0usize;
    for (idx, frame) in built.frames.iter().enumerate() {
        let mut tones = [0i32; JS8_NUM_SYMBOLS];
        legacy_encode(frame.flags, sync, &frame.text, &mut tones).unwrap_or_else(|e| {
            eprintln!("Failed to encode frame {}: {e}", idx + 1);
            process::exit(1);
        });

        let mut modulator = Modulator::new();
        modulator.start(
            &tones,
            ModulatorConfig {
                symbol_samples: mode.symbol_samples,
                start_delay_ms: mode.start_delay_ms,
                period_ms: mode.tx_seconds * 1000,
                audio_frequency_hz: args.freq_hz,
                tx_delay_s: 0.0,
                tuning: false,
                vox_lead_ms: 0,
                playback_epoch_ms: Some(0),
            },
        );

        let period_samples = (mode.tx_seconds as usize) * (JS8_RX_SAMPLE_RATE as usize);
        for _ in 0..period_samples {
            let s = modulator.next_sample() * 16_384.0;
            let pcm = s.round().clamp(-32_768.0, 32_767.0) as i16;
            out.write_all(&pcm.to_ne_bytes()).unwrap();
            total_samples += 1;
        }
    }
    // Trailing 1s silence padding so offline RX slot detectors complete cleanly
    let silence = vec![0u8; (JS8_RX_SAMPLE_RATE as usize) * 2];
    out.write_all(&silence).unwrap();
    out.flush().unwrap();
    eprintln!(
        "Encoded {} frame(s) ({:.2}s @ 12 kHz, {:.1} Hz, {}) -> {}",
        built.frames.len(),
        (total_samples as f64) / f64::from(JS8_RX_SAMPLE_RATE),
        args.freq_hz,
        mode.name,
        args.output_path
    );
}
/// File/sink AudioOutput backend used in --mode interactive to write TX PCM frames.
struct FileAudioOutput {
    path: String,
    running: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}
impl FileAudioOutput {
    fn new(path: String) -> Self {
        Self {
            path,
            running: Arc::new(AtomicBool::new(false)),
            worker: None,
        }
    }
}
impl AudioOutput for FileAudioOutput {
    fn start(
        &mut self,
        params: &AudioStreamParams,
        mut fill: AudioOutputFill,
        mut on_error: AudioErrorHandler,
    ) -> bool {
        self.stop();
        let path = self.path.clone();
        let format = params.format;
        let frames_per_buf = params.frames_per_buffer.max(480);
        let running = Arc::clone(&self.running);
        running.store(true, Ordering::Release);
        self.worker = Some(thread::spawn(move || {
            let file = match File::options().create(true).append(true).open(&path) {
                Ok(f) => f,
                Err(e) => {
                    on_error(&format!("Failed to open TX output {path:?}: {e}"));
                    return;
                }
            };
            let mut writer = BufWriter::new(file);
            let bytes_per_sample = match format.sample_type {
                SampleType::Float32 => 4,
                SampleType::Int16 => 2,
            };
            let buf_bytes = frames_per_buf * (format.channels.max(1) as usize) * bytes_per_sample;
            let mut raw = vec![0u8; buf_bytes];
            while running.load(Ordering::Acquire) {
                raw.fill(0);
                let mut out_buf = AudioOutputBuffer {
                    data: &mut raw,
                    format,
                    playback_at: Some(Instant::now()),
                };
                let written_frames = fill(&mut out_buf);
                if written_frames == 0 {
                    break;
                }
                let valid_bytes =
                    written_frames * (format.channels.max(1) as usize) * bytes_per_sample;
                if let Err(e) = writer.write_all(&raw[..valid_bytes]) {
                    on_error(&format!("TX write error: {e}"));
                    break;
                }
                thread::sleep(Duration::from_millis(20));
            }
            let _ = writer.flush();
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

fn build_cli_engine(
    args: &CliArgs,
    with_tx_out: bool,
    udp_sink: Option<Arc<Mutex<Option<Js8CallUdpBridge>>>>,
) -> Arc<dyn Js8Engine> {
    let mask = parse_submode_mask(&args.submode_arg).unwrap_or_else(|| {
        eprintln!("Invalid --submode {:?}", args.submode_arg);
        process::exit(2);
    });
    let verbose = args.verbose;
    let config = EngineConfig {
        sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
        submodes: mask,
        symbol_tracking: SymbolTracking::Both,
        ..Default::default()
    };
    let callbacks = EngineCallbacks {
        on_event: Some(Box::new(move |ev| {
            if let EventVariant::Decoded(dec) = ev {
                print_spot(dec);
                if let Some(sink) = &udp_sink
                    && let Some(bridge) = sink.lock().unwrap().as_ref()
                {
                    bridge.emit_decoded(dec);
                }
            }
        })),

        on_error: Some(Box::new(|err| {
            eprintln!("[Engine Error] {err}");
        })),
        on_log: if verbose {
            Some(Box::new(|lvl, msg| {
                eprintln!("[{lvl:?}] {msg}");
            }))
        } else {
            None
        },
    };
    let audio_in: Option<Box<dyn AudioInput>> = args
        .audio_in_dev
        .as_ref()
        .map(|dev| Box::new(CpalAudioInput::new(dev.clone())) as Box<dyn AudioInput>);
    let audio_out: Option<Box<dyn AudioOutput>> = if !with_tx_out {
        None
    } else if let Some(dev) = &args.audio_out_dev {
        Some(Box::new(CpalAudioOutput::new(dev.clone())))
    } else {
        Some(Box::new(FileAudioOutput::new(args.output_path.clone())))
    };
    let rig: Option<Box<dyn RigControl>> = args
        .rigctld_addr
        .as_ref()
        .map(|addr| Box::new(HamlibRigControl::new(addr.clone())) as Box<dyn RigControl>);
    let deps = EngineDependencies {
        audio_in,
        audio_out,
        rig,
        ..Default::default()
    };
    make_engine(config, callbacks, deps)
}
fn stream_rx_reader<R: Read>(engine: &Arc<dyn Js8Engine>, mut reader: R, pace_offline: bool) {
    let format = AudioFormat {
        sample_rate: JS8_RX_SAMPLE_RATE as i32,
        channels: 1,
        sample_type: SampleType::Int16,
    };
    let mut chunk = vec![0u8; 480 * 2]; // 40 ms @ 12 kHz
    loop {
        let mut filled = 0usize;
        while filled < chunk.len() {
            match reader.read(&mut chunk[filled..]) {
                Ok(0) => break,
                Ok(n) => filled += n,
                Err(e) => {
                    eprintln!("Audio read error: {e}");
                    return;
                }
            }
        }
        if filled < 2 {
            break;
        }
        // Ensure even byte count for i16 samples
        let valid = filled & !1;
        let buf = AudioInputBuffer {
            data: &chunk[..valid],
            format,
            captured_at: None,
        };
        if !engine.submit_capture(&buf) {
            break;
        }
        if pace_offline {
            thread::sleep(Duration::from_millis(1));
        }
    }
}
fn run_rx(args: &CliArgs) {
    let udp_slot: Arc<Mutex<Option<Js8CallUdpBridge>>> = Arc::new(Mutex::new(None));
    let shared_freq = Arc::new(Mutex::new(args.freq_hz));
    let engine = build_cli_engine(args, false, Some(Arc::clone(&udp_slot)));
    if let Some(bind_addr) = &args.udp_bind {
        *udp_slot.lock().unwrap() = Js8CallUdpBridge::start(
            bind_addr.clone(),
            args.udp_dest.clone(),
            args,
            &engine,
            &shared_freq,
        );
    }
    if !engine.start() {
        eprintln!("Failed to start js8core engine");
        process::exit(1);
    }
    if args.align_now {
        let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
        engine.set_time_drift_ms(-minute_phase);
    }
    if let Some(dev) = &args.audio_in_dev {
        eprintln!(
            "Monitoring live soundcard ({dev:?}, submodes={}) — press Enter or Ctrl+C to stop...",
            args.submode_arg
        );
        let mut line = String::new();
        let _ = io::stdin().read_line(&mut line);
    } else {
        eprintln!(
            "Monitoring JS8 passband (submodes={}, input={})...",
            args.submode_arg, args.input_path
        );
        if args.input_path == "-" {
            let stdin = io::stdin();
            stream_rx_reader(&engine, stdin.lock(), false);
        } else {
            let file = File::open(&args.input_path).unwrap_or_else(|e| {
                eprintln!("Failed to open {:?}: {e}", args.input_path);
                process::exit(1);
            });
            stream_rx_reader(&engine, BufReader::new(file), true);
            thread::sleep(Duration::from_millis(500));
        }
    }
    engine.stop();
    if let Some(b) = udp_slot.lock().unwrap().take() {
        b.stop();
    }
}
fn run_interactive(args: &CliArgs) {
    let (_, submode_val) = parse_submode_single(&args.submode_arg).unwrap_or((SubmodeId::A, 0));
    let udp_slot: Arc<Mutex<Option<Js8CallUdpBridge>>> = Arc::new(Mutex::new(None));
    let shared_freq = Arc::new(Mutex::new(args.freq_hz));
    let engine = build_cli_engine(args, true, Some(Arc::clone(&udp_slot)));
    if let Some(bind_addr) = &args.udp_bind {
        *udp_slot.lock().unwrap() = Js8CallUdpBridge::start(
            bind_addr.clone(),
            args.udp_dest.clone(),
            args,
            &engine,
            &shared_freq,
        );
    }
    if args.rigctld_addr.is_none() {
        engine.set_tx_ready(true);
    }
    if !engine.start() {
        eprintln!("Failed to start js8core engine");
        process::exit(1);
    }
    let rx_handle = if args.audio_in_dev.is_none() && args.input_path != "-" {
        let path = args.input_path.clone();
        let eng = Arc::clone(&engine);
        Some(thread::spawn(move || {
            if let Ok(file) = File::open(&path) {
                stream_rx_reader(&eng, BufReader::new(file), false);
            }
        }))
    } else {
        None
    };
    let rx_desc = args
        .audio_in_dev
        .as_deref()
        .unwrap_or(args.input_path.as_str());
    let tx_desc = args
        .audio_out_dev
        .as_deref()
        .unwrap_or(args.output_path.as_str());
    let rig_desc = args.rigctld_addr.as_deref().unwrap_or("disabled");
    eprintln!(
        "Interactive JS8 Transceiver | Call: {} | Grid: {} | Audio Offset: {:.1} Hz | RX: {} | TX: {} | Rig: {}",
        args.call, args.grid, args.freq_hz, rx_desc, tx_desc, rig_desc
    );
    eprintln!("Commands: <message> to TX, `/freq <Hz>`, `/devices`, `/abort`, or `/quit`.");

    let stdin = io::stdin();
    for line in stdin.lock().lines() {
        let Ok(line) = line else {
            break;
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed == "/quit" || trimmed == "/exit" {
            break;
        }
        if trimmed == "/devices" {
            list_cpal_devices();
            continue;
        }
        if trimmed == "/abort" {
            engine.stop_transmit();
            eprintln!("TX aborted.");
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("/freq ") {
            if let Ok(hz) = rest.trim().parse::<f64>() {
                *shared_freq.lock().unwrap() = hz;
                eprintln!("TX frequency set to {hz:.1} Hz");
            } else {
                eprintln!("Invalid frequency: {rest}");
            }
            continue;
        }
        let freq = *shared_freq.lock().unwrap();
        let req = TxMessageRequest {
            my_call: args.call.clone(),
            my_grid: args.grid.clone(),
            selected_call: args.to.clone(),
            text: trimmed.to_string(),
            force_identify: false,
            force_data: false,
            submode: submode_val,
            audio_frequency_hz: freq,
            tx_delay_s: 0.0,
        };
        if engine.transmit_message(&req) {
            eprintln!("Queued TX @ {freq:.1} Hz: {trimmed}");
        } else {
            eprintln!("Failed to queue TX");
        }
    }
    engine.stop();
    if let Some(b) = udp_slot.lock().unwrap().take() {
        b.stop();
    }
    if let Some(h) = rx_handle {
        let _ = h.join();
    }
}
fn main() {
    let args = parse_args();
    match args.mode {
        CliMode::Tx => run_tx_offline(&args),
        CliMode::Rx => run_rx(&args),
        CliMode::Interactive => run_interactive(&args),
    }
}

/// Tests
#[cfg(test)]
mod tests {
    use super::*;
    use js8core::protocol::varicode::{
        pack_compound_message, pack_data_message, pack_fast_data_message, pack_heartbeat_message,
    };

    #[test]
    fn submode_parsing_handles_aliases_and_masks() {
        assert_eq!(parse_submode_single("normal"), Some((SubmodeId::A, 0)));
        assert_eq!(parse_submode_single("A"), Some((SubmodeId::A, 0)));
        assert_eq!(parse_submode_single("fast"), Some((SubmodeId::B, 1)));
        assert_eq!(parse_submode_single("turbo"), Some((SubmodeId::C, 2)));
        assert_eq!(parse_submode_single("slow"), Some((SubmodeId::E, 4)));
        assert_eq!(parse_submode_single("ultra"), Some((SubmodeId::I, 8)));
        assert_eq!(parse_submode_single("invalid"), None);

        // `all` enables Normal, Fast, Turbo, and Slow (bits 0..=3 = 0b1111 = 15)
        assert_eq!(parse_submode_mask("all"), Some(0b1111));
        assert_eq!(parse_submode_mask("ALL"), Some(0b1111));

        // Comma-separated list combines individual submode bitmasks
        assert_eq!(
            parse_submode_mask("normal,turbo"),
            Some((1 << 0) | (1 << 2))
        );
        assert_eq!(parse_submode_mask("fast, invalid"), None);
        assert_eq!(parse_submode_mask(""), None);
    }

    #[test]
    fn submode_labels_match_ids() {
        assert_eq!(submode_label(0), "Normal");
        assert_eq!(submode_label(1), "Fast");
        assert_eq!(submode_label(2), "Turbo");
        assert_eq!(submode_label(4), "Slow");
        assert_eq!(submode_label(8), "Ultra");
        assert_eq!(submode_label(99), "Unknown");
    }

    #[test]
    fn format_decoded_payload_unpacks_all_frame_types() {
        // 1. Standard data frame
        let packed_data = pack_data_message("HELLO RUST").expect("pack_data_message");
        let dec_data = Decoded {
            data: packed_data.frame,
            frame_type: 1,
            ..Default::default()
        };
        assert_eq!(format_decoded_payload(&dec_data).trim(), "HELLO RUST");

        // 2. Fast data frame (`frame_type & 4 != 0`)
        let packed_fast = pack_fast_data_message("FAST 73").expect("pack_fast_data_message");
        let dec_fast = Decoded {
            data: packed_fast.frame,
            frame_type: 4,
            ..Default::default()
        };
        assert_eq!(format_decoded_payload(&dec_fast).trim(), "FAST 73");

        // 3. Heartbeat frame (`text`, `callsign`)
        let packed_hb =
            pack_heartbeat_message("@ALLCALL HB FN31", "W1AW").expect("pack_heartbeat_message");
        let dec_hb = Decoded {
            data: packed_hb.frame,
            frame_type: 0,
            ..Default::default()
        };
        assert_eq!(format_decoded_payload(&dec_hb), "W1AW FN31");

        // 4. Compound directed frame
        let packed_comp = pack_compound_message("`VE3/K1JT FN20").expect("pack_compound_message");
        let dec_comp = Decoded {
            data: packed_comp.frame,
            frame_type: 0,
            ..Default::default()
        };
        assert_eq!(format_decoded_payload(&dec_comp), "VE3/K1JT FN20");
    }

    #[test]
    fn udp_api_bridge_handles_station_rig_and_tx_commands() {
        let probe = UdpSocket::bind("127.0.0.1:0").expect("bind ephemeral port");
        let bind_addr = probe.local_addr().unwrap().to_string();
        drop(probe);

        let args = CliArgs {
            mode: CliMode::Interactive,
            call: "W1AW".to_string(),
            grid: "FN31".to_string(),
            submode_arg: "turbo".to_string(),
            freq_hz: 1500.0,
            udp_bind: Some(bind_addr.clone()),
            ..Default::default()
        };

        let udp_slot: Arc<Mutex<Option<Js8CallUdpBridge>>> = Arc::new(Mutex::new(None));
        let shared_freq = Arc::new(Mutex::new(args.freq_hz));
        let engine = build_cli_engine(&args, false, Some(Arc::clone(&udp_slot)));
        engine.set_tx_ready(true);
        assert!(engine.start());

        let bridge = Js8CallUdpBridge::start(bind_addr.clone(), None, &args, &engine, &shared_freq)
            .expect("UDP bridge should start");
        *udp_slot.lock().unwrap() = Some(bridge.clone());

        let client = UdpSocket::bind("127.0.0.1:0").expect("bind client UDP socket");
        client
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();

        // 1. Query station callsign
        client
            .send_to(
                br#"{"type":"STATION.GET_CALLSIGN","value":"","params":{"_ID":101}}"#,
                &bind_addr,
            )
            .unwrap();
        let mut buf = [0u8; 4096];
        let (n, _) = client.recv_from(&mut buf).unwrap();
        let reply: Value = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(reply["type"], "STATION.CALLSIGN");
        assert_eq!(reply["value"], "W1AW");
        assert_eq!(reply["params"]["_ID"], 101);

        // 2. Update audio offset via RIG.SET_FREQ
        client
            .send_to(
                br#"{"type":"RIG.SET_FREQ","value":"","params":{"OFFSET":1850,"_ID":102}}"#,
                &bind_addr,
            )
            .unwrap();
        let (n, _) = client.recv_from(&mut buf).unwrap();
        let freq_reply: Value = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(freq_reply["type"], "RIG.FREQ");
        assert_eq!(freq_reply["params"]["OFFSET"], 1850);
        assert!((*shared_freq.lock().unwrap() - 1850.0).abs() < 1e-6);

        // 3. Broadcast an RX.SPOT event to registered UDP peers
        bridge.emit_decoded(&Decoded {
            utc: 123400,
            snr: -5,
            xdt: 0.1,
            frequency: 1850.0,
            data: pack_data_message("CQ DX W1AW").unwrap().frame,
            frame_type: 1,
            mode: 2,
            ..Default::default()
        });
        let (n, _) = client.recv_from(&mut buf).unwrap();
        let spot_msg: Value = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(spot_msg["type"], "RX.SPOT");
        assert_eq!(spot_msg["params"]["SNR"], -5);
        assert_eq!(spot_msg["params"]["OFFSET"], 1850);

        bridge.stop();
        engine.stop();
    }

    #[test]
    fn offline_tx_and_rx_roundtrip_via_temp_file() {
        let temp_path =
            std::env::temp_dir().join(format!("js8cli_unit_test_{}.raw", std::process::id()));
        let path_str = temp_path.to_string_lossy().into_owned();

        // 1. Synthesize a Turbo transmission to disk
        let tx_args = CliArgs {
            mode: CliMode::Tx,
            call: "W1AW".to_string(),
            grid: "FN31".to_string(),
            to: String::new(),
            text: "TEST CLI".to_string(),
            submode_arg: "turbo".to_string(),
            freq_hz: 1500.0,
            input_path: "-".to_string(),
            output_path: path_str.clone(),
            ..Default::default()
        };
        run_tx_offline(&tx_args);

        let metadata = std::fs::metadata(&temp_path).expect("TX output file should exist");
        // 6s period + 1s trailing silence = 7s * 12000 samples/s * 2 bytes/sample = 168,000 bytes
        assert!(metadata.len() >= 168_000);

        // 2. Feed the generated PCM back through `stream_rx_reader` and verify decode
        let decoded = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&decoded);

        let config = EngineConfig {
            sample_rate_hz: JS8_RX_SAMPLE_RATE as i32,
            submodes: 1 << (SubmodeId::C as i32),
            symbol_tracking: SymbolTracking::Both,
            ..Default::default()
        };
        let callbacks = EngineCallbacks {
            on_event: Some(Box::new(move |ev| {
                if let EventVariant::Decoded(dec) = ev {
                    sink.lock().unwrap().push(format_decoded_payload(dec));
                }
            })),
            on_error: Some(Box::new(|err| panic!("unexpected engine error: {err}"))),
            on_log: None,
        };

        let engine = make_engine(config, callbacks, EngineDependencies::default());
        assert!(engine.start());

        let minute_phase = phase_ms(unix_ms(SystemTime::now()), 60_000);
        engine.set_time_drift_ms(-minute_phase);

        let file = File::open(&temp_path).expect("open generated TX file");
        stream_rx_reader(&engine, BufReader::new(file), true);
        thread::sleep(Duration::from_millis(500));
        engine.stop();

        let _ = std::fs::remove_file(&temp_path);

        let joined = decoded.lock().unwrap().join(" ");
        assert!(
            joined.contains("TEST CLI"),
            "expected decoded output to contain \"TEST CLI\", got {joined:?}"
        );
    }
}
