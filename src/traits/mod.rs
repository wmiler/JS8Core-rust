//! Platform abstraction traits (`audio`, `clock`, `logger`, `network`, `rig`, `storage`).
//! Host platform abstraction traits injected into [`crate::engine::Js8Engine`] via
//! [`crate::engine::EngineDependencies`].
//!
//! All traits require `Send` so the engine can manage audio I/O, rig CAT/PTT control,
//! timers, logging, key-value storage, and UDP networking across its worker threads.

pub mod audio;
pub mod clock;
pub mod logger;
pub mod network;
pub mod rig;
pub mod storage;

pub use audio::{
    AudioDeviceInfo, AudioErrorHandler, AudioInput, AudioInputBuffer, AudioInputHandler,
    AudioOutput, AudioOutputBuffer, AudioOutputFill, AudioStreamParams,
};
pub use clock::{Scheduler, TimerHandle};
pub use logger::{LogSink, Logger};
pub use network::{Datagram, DatagramHandler, Endpoint, NetworkErrorHandler, UdpChannel};
pub use rig::{RigControl, RigErrorHandler, RigStateHandler};
pub use storage::Storage;
