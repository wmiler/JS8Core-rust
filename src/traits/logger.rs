//! Port of: `include/js8core/logger.hpp`

use crate::types::LogLevel;

pub type LogSink = Box<dyn FnMut(LogLevel, &str) + Send>;

pub trait Logger: Send + Sync {
    fn log(&self, level: LogLevel, message: &str);
}
