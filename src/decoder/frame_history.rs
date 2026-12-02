//! Port of: `src/decoder/frame_history.hpp`

use std::collections::HashMap;

/// Frame identity is shared by event deduplication and the nearby-report guard.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Frame {
    pub frame_type: i32,
    pub text: String,
}

pub type FrameMap = HashMap<Frame, i32>;

#[derive(Debug, Clone, PartialEq)]
pub struct ReportedFrame {
    pub frequency: f32,
    pub offset: f32,
    pub frame: Frame,
}

/// An OSD candidate near a different reported frame may be a subtraction
/// residual. An exact nearby match takes precedence over any conflict.
pub fn different_frame_near(
    reported: &[ReportedFrame],
    frequency: f32,
    offset: f32,
    candidate: &Frame,
) -> bool {
    const LAST_TRY_NEAR_HZ: f32 = 3.0;
    const LAST_TRY_NEAR_SECONDS: f32 = 0.05;

    let mut near = false;
    for entry in reported {
        if (frequency - entry.frequency).abs() > LAST_TRY_NEAR_HZ
            || (offset - entry.offset).abs() > LAST_TRY_NEAR_SECONDS
        {
            continue;
        }
        if &entry.frame == candidate {
            return false;
        }
        near = true;
    }
    near
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearby_different_frame_is_flagged_as_residual() {
        let reported = vec![ReportedFrame {
            frequency: 1500.0,
            offset: 0.50,
            frame: Frame {
                frame_type: 0,
                text: "CQ DX K1JT FN20".to_string(),
            },
        }];

        let different = Frame {
            frame_type: 0,
            text: "CQ DX K1JT FN21".to_string(),
        };

        // Within 3.0 Hz and 0.05 s of a different frame -> true (likely residual)
        assert!(different_frame_near(&reported, 1501.5, 0.52, &different));

        // Exact same frame nearby -> false (takes precedence)
        assert!(!different_frame_near(
            &reported,
            1501.5,
            0.52,
            &reported.first().unwrap().frame
        ));

        // Farther than 3.0 Hz away -> false
        assert!(!different_frame_near(&reported, 1505.0, 0.52, &different));
    }
}
