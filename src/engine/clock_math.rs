//! Port of: `src/engine/clock_math.hpp`
//! UTC epoch timestamp, submode cycle phase, and clock-drift calculation helpers.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// All JS8 cycle positions are residues of UTC milliseconds. Normalize the
/// residue explicitly so that timestamps preceding the epoch work as well.
#[inline]
pub const fn positive_mod(value: i64, period: i64) -> i64 {
    value.rem_euclid(period)
}

/// Converts a [`std::time::SystemTime`] into signed milliseconds since the Unix epoch.
#[inline]
pub fn unix_ms(instant: SystemTime) -> i64 {
    match instant.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_millis() as i64,
        Err(e) => -(e.duration().as_millis() as i64),
    }
}

/// Returns [`std::time::SystemTime::now`] shifted by `drift_ms` milliseconds.
#[inline]
pub fn corrected_time(correction_ms: i64) -> SystemTime {
    let now = SystemTime::now();
    if correction_ms >= 0 {
        now + Duration::from_millis(correction_ms as u64)
    } else {
        now - Duration::from_millis(correction_ms.unsigned_abs())
    }
}

/// Computes the positive phase offset in milliseconds within a repeating period of `period_ms`.
#[inline]
pub const fn phase_ms(epoch_ms: i64, cycle_ms: i64) -> i64 {
    positive_mod(epoch_ms, cycle_ms)
}

/// Converts a cycle phase offset in milliseconds into a sample index at `sample_rate_hz`.
#[inline]
pub const fn sample_at_phase(phase: i64, sample_rate: i32) -> i32 {
    (phase * (sample_rate as i64) / 1000) as i32
}

#[inline]
fn ieee_remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round_ties_even() * y
}

/// Calculate a candidate receiver clock correction from a detected frame.
/// The decoder's window origin is measured in 12-kHz samples from the UTC
/// minute. `xdt_seconds` is the observed frame timing displacement in seconds.
pub fn suggested_drift_ms(
    capture_correction_ms: i64,
    window_start_sample: i32,
    sample_rate: i32,
    start_delay_ms: i32,
    cycle_ms: i32,
    xdt_seconds: f64,
) -> i32 {
    if sample_rate <= 0 || cycle_ms <= 0 || !xdt_seconds.is_finite() {
        return capture_correction_ms as i32;
    }
    let observed_ms = f64::from(window_start_sample) * 1000.0 / f64::from(sample_rate)
        + xdt_seconds * 1000.0
        - f64::from(start_delay_ms);
    let signed_phase = ieee_remainder(observed_ms, f64::from(cycle_ms));
    let adjustment_ms = (-signed_phase).round() as i64;
    ((capture_correction_ms + adjustment_ms) % i64::from(cycle_ms)) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positive_mod_handles_negative_timestamps() {
        assert_eq!(positive_mod(-250, 15_000), 14_750);
        assert_eq!(positive_mod(30_500, 15_000), 500);
    }

    #[test]
    fn suggested_drift_computes_nearest_periodic_residual() {
        // Window at sample 6000 (500 ms) with start_delay 500 ms and xdt = +0.25 s (+250 ms)
        // -> signal arrived 250 ms late -> adjustment = -250 ms
        let drift = suggested_drift_ms(0, 6_000, 12_000, 500, 15_000, 0.25);
        assert_eq!(drift, -250);
    }
}
