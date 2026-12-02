//! Port of: `include/js8core/decode_control.hpp`

use std::fmt;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

pub type ControlPredicate = Arc<dyn Fn() -> bool + Send + Sync>;

#[derive(Clone, Default)]
pub struct DecodeControl {
    pub cancel_requested: Option<ControlPredicate>,
    pub optional_allowed: Option<ControlPredicate>,
}

impl DecodeControl {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_canceled(&self) -> bool {
        match &self.cancel_requested {
            Some(cb) => catch_unwind(AssertUnwindSafe(|| cb())).unwrap_or(true),
            None => false,
        }
    }

    pub fn allow_optional(&self) -> bool {
        if self.is_canceled() {
            return false;
        }
        match &self.optional_allowed {
            Some(cb) => catch_unwind(AssertUnwindSafe(|| cb())).unwrap_or(false),
            None => true,
        }
    }
}

impl fmt::Debug for DecodeControl {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DecodeControl")
            .field("cancel_requested", &self.cancel_requested.is_some())
            .field("optional_allowed", &self.optional_allowed.is_some())
            .finish()
    }
}
