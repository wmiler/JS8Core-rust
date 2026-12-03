//! Port of: `include/js8core/clock.hpp`
//! Monotonic clock and one-shot / periodic timer scheduling traits (`Scheduler`, `TimerHandle`).

use crate::types::{SteadyDuration, SteadyTimePoint};

pub type TimerHandle = u64;

pub trait Scheduler: Send + Sync {
    fn now(&self) -> SteadyTimePoint;
    fn call_after(&self, delay: SteadyDuration, fn_cb: Box<dyn FnOnce() + Send>) -> TimerHandle;
    fn call_every(&self, period: SteadyDuration, fn_cb: Box<dyn FnMut() + Send>) -> TimerHandle;
    fn cancel(&self, handle: TimerHandle);
}
