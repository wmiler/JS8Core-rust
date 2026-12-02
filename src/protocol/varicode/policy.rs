//! Port of: `src/protocol/varicode_policy.hpp`

/// The inclusive range is the set of directed command IDs recognized by the
/// interoperable implementation, including the `-1` generic call/heartbeat ID.
pub const fn accepts_directed_command(id: i32) -> bool {
    id >= -1 && id <= 31
}

/// Which incoming operations expect an automatic response.
pub const fn requests_response(id: i32) -> bool {
    matches!(
        id,
        0  // SNR?
        | 3  // HEARING?
        | 4  // GRID?
        | 6  // STATUS?
        | 16 // INFO?
        | 30 // AGN?
        | 11 // QUERY
        | 12 // QUERY MSGS / QUERY MSGS?
        | 13 // QUERY CALL
        | 9  // MSG
        | 10 // MSG TO:
        | 2  // NACK
        | 14 // ACK
    )
}

/// ID-specific buffering for the public API. The message frame builder
/// independently buffers recognized commands whose spelling contains a space.
pub const fn buffers_following_data(id: i32) -> bool {
    matches!(
        id,
        5  // relay (" >")
        | 9  // MSG
        | 10 // MSG TO:
        | 11 // QUERY
        | 12 // QUERY MSGS
        | 13 // QUERY CALL
        | 15 // GRID
        | 24 // CMD
    )
}

/// Message framing policy: checksum length is measured in bits. A buffered
/// GRID message does not carry this checksum, whereas the commands below do.
pub const fn trailing_checksum_bits(id: i32) -> u32 {
    match id {
        5 | 9 | 10 | 11 | 12 | 13 | 24 => 16,
        _ => 0,
    }
}

/// Convert dBm to the JS8 UI/reference power ladder (1/2/5 decade series).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PowerReference {
    pub dbm: i32,
    pub milliwatts: i32,
}

const fn make_power_references() -> [PowerReference; 19] {
    let mut result = [PowerReference {
        dbm: 0,
        milliwatts: 0,
    }; 19];
    let mut decade_mw = 1;
    let mut index = 0;

    while index < result.len() {
        if index != 0 && index % 3 == 0 {
            decade_mw *= 10;
        }
        let step = index % 3;
        let magnitude = match step {
            0 => 1,
            1 => 2,
            _ => 5,
        };
        let step_db = match step {
            0 => 0,
            1 => 3,
            _ => 7,
        };
        let dbm = (index as i32 / 3) * 10 + step_db;
        result[index] = PowerReference {
            dbm,
            milliwatts: decade_mw * magnitude,
        };
        index += 1;
    }

    result
}

pub const POWER_REFERENCES: [PowerReference; 19] = make_power_references();

// Compile-time assertions mirroring C++ `static_assert`
const _: () = {
    assert!(POWER_REFERENCES[0].dbm == 0);
    assert!(POWER_REFERENCES[0].milliwatts == 1);
    assert!(POWER_REFERENCES[18].dbm == 60);
    assert!(POWER_REFERENCES[18].milliwatts == 1_000_000);
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_policies_match_spec() {
        assert!(accepts_directed_command(-1));
        assert!(accepts_directed_command(0));
        assert!(accepts_directed_command(31));
        assert!(!accepts_directed_command(-2));
        assert!(!accepts_directed_command(32));

        assert!(requests_response(0)); // SNR?
        assert!(!requests_response(15)); // GRID (not a query)

        assert!(buffers_following_data(15)); // GRID buffers data
        assert_eq!(trailing_checksum_bits(15), 0); // ...without 16-bit checksum
        assert_eq!(trailing_checksum_bits(9), 16); // MSG carries 16-bit checksum
    }

    #[test]
    fn power_ladder_steps_match_1_2_5_series() {
        assert_eq!(
            POWER_REFERENCES[0],
            PowerReference {
                dbm: 0,
                milliwatts: 1
            }
        );
        assert_eq!(
            POWER_REFERENCES[1],
            PowerReference {
                dbm: 3,
                milliwatts: 2
            }
        );
        assert_eq!(
            POWER_REFERENCES[2],
            PowerReference {
                dbm: 7,
                milliwatts: 5
            }
        );
        assert_eq!(
            POWER_REFERENCES[3],
            PowerReference {
                dbm: 10,
                milliwatts: 10
            }
        );
        assert_eq!(
            POWER_REFERENCES[18],
            PowerReference {
                dbm: 60,
                milliwatts: 1_000_000
            }
        );
    }
}
