//! Port of: `src/decoder/decode_quality.hpp`

/// Apply to every decode pass, including OSD. The stricter pass-4 limit is
/// specific to that erasure pass.
pub const fn hard_errors_acceptable(pass: i32, hard_errors: i32, sync: f32) -> bool {
    hard_errors >= 0
        && hard_errors < 60
        && !(sync < 2.0 && hard_errors > 35)
        && !(pass > 2 && hard_errors > 39)
        && !(pass == 4 && hard_errors > 30)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hard_error_thresholds_match_pass_and_sync_rules() {
        // Negative or >= 60 hard errors are never acceptable
        assert!(!hard_errors_acceptable(1, -1, 5.0));
        assert!(!hard_errors_acceptable(1, 60, 5.0));
        assert!(hard_errors_acceptable(1, 59, 5.0));

        // Low sync (< 2.0) caps hard errors at 35
        assert!(hard_errors_acceptable(1, 35, 1.9));
        assert!(!hard_errors_acceptable(1, 36, 1.9));

        // Pass > 2 caps hard errors at 39
        assert!(hard_errors_acceptable(3, 39, 5.0));
        assert!(!hard_errors_acceptable(3, 40, 5.0));

        // Pass 4 (erasure pass) strictly caps hard errors at 30
        assert!(hard_errors_acceptable(4, 30, 5.0));
        assert!(!hard_errors_acceptable(4, 31, 5.0));
    }
}
