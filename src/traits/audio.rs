//! Port of: `include/js8core/audio.hpp`
//! Audio capture (`AudioInput`) and playback (`AudioOutput`) host interfaces.

/// Stream configuration parameters passed when starting an [`AudioInput`] or [`AudioOutput`].
/// A borrowed view of captured PCM audio samples passed into [`crate::engine::Js8Engine::submit_capture`].
/// A mutable buffer passed to [`AudioOutputFill`] to pull synthesized TX audio samples from the engine.
/// Callback invoked by [`AudioInput`] whenever a new buffer of captured audio is available.
/// Callback invoked by [`AudioOutput`] to fill `buffer` with outgoing TX audio; returns frames written.
/// Callback invoked by [`AudioInput`] or [`AudioOutput`] when a stream or device error occurs.

use crate::types::{AudioFormat, SteadyTimePoint};

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AudioDeviceInfo {
    pub id: String,
    pub name: String,
    pub supported_formats: Vec<AudioFormat>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AudioStreamParams {
    pub format: AudioFormat,
    pub frames_per_buffer: usize,
}

/// Buffers use interleaved channel samples in native platform endianness.
/// `captured_at` is the steady-clock timestamp of the FIRST sample in this
/// buffer (not callback delivery time or last sample), used for UTC slot alignment.
#[derive(Debug)]
pub struct AudioInputBuffer<'a> {
    pub data: &'a [u8],
    pub format: AudioFormat,
    pub captured_at: Option<SteadyTimePoint>,
}

#[derive(Debug)]
pub struct AudioOutputBuffer<'a> {
    pub data: &'a mut [u8],
    pub format: AudioFormat,
    pub playback_at: Option<SteadyTimePoint>,
}

pub type AudioInputHandler = Box<dyn FnMut(&AudioInputBuffer<'_>) + Send>;
pub type AudioOutputFill = Box<dyn FnMut(&mut AudioOutputBuffer<'_>) -> usize + Send>;
pub type AudioErrorHandler = Box<dyn FnMut(&str) + Send>;

/// Host audio capture backend (e.g. `cpal`, ALSA, CoreAudio, WASAPI, or file/pipe reader).
pub trait AudioInput: Send {
    /// Opens and starts capturing audio with `params`, delivering frames to `on_frames`.
    fn start(
        &mut self,
        params: &AudioStreamParams,
        on_frames: AudioInputHandler,
        on_error: AudioErrorHandler,
    ) -> bool;
    /// Stops capturing and releases underlying audio device resources.
    fn stop(&mut self);
}

/// Host audio playback backend used by the engine during transmissions and tuning.
pub trait AudioOutput: Send {
    /// Opens and starts audio playback with `params`, pulling TX frames via `fill`.
    fn start(
        &mut self,
        params: &AudioStreamParams,
        fill: AudioOutputFill,
        on_error: AudioErrorHandler,
    ) -> bool;
    /// Stops audio playback and releases underlying audio device resources.
    fn stop(&mut self);
}
