//! Port of: `src/protocol/varicode_tables.hpp`

use crate::protocol::varicode::HuffTable;

pub const ALPHABET: &str = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";
pub const ALPHABET_72: &str = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+/?.";
pub const ALPHANUMERIC: &str = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /@";
pub const ALPHABET_BASE: usize = 41;

const HUFFMAN_ENTRIES: [(&str, &str); 44] = [
    (" ", "01"),
    ("E", "100"),
    ("T", "1101"),
    ("A", "0011"),
    ("O", "11111"),
    ("I", "11100"),
    ("N", "10111"),
    ("S", "10100"),
    ("H", "00011"),
    ("R", "00000"),
    ("D", "111011"),
    ("L", "110011"),
    ("C", "110001"),
    ("U", "101101"),
    ("M", "101011"),
    ("W", "001011"),
    ("F", "001001"),
    ("G", "000101"),
    ("Y", "000011"),
    ("P", "1111011"),
    ("B", "1111001"),
    (".", "1110100"),
    ("V", "1100101"),
    ("K", "1100100"),
    ("-", "1100001"),
    ("+", "1100000"),
    ("?", "1011001"),
    ("!", "1011000"),
    ("\"", "1010101"),
    ("X", "1010100"),
    ("0", "0010101"),
    ("J", "0010100"),
    ("1", "0010001"),
    ("Q", "0010000"),
    ("2", "0001001"),
    ("Z", "0001000"),
    ("3", "0000101"),
    ("5", "0000100"),
    ("4", "11110101"),
    ("9", "11110100"),
    ("8", "11110001"),
    ("6", "11110000"),
    ("7", "11101011"),
    ("/", "11101010"),
];

pub fn default_huff_table() -> HuffTable {
    HUFFMAN_ENTRIES
        .iter()
        .map(|&(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

pub const fn is_snr_command_id(id: i32) -> bool {
    matches!(id, 25 | 29)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DirectedCommand {
    pub key: &'static str,
    pub value: i32,
}

pub const DIRECTED_COMMANDS: [DirectedCommand; 38] = [
    DirectedCommand {
        key: " HEARTBEAT",
        value: -1,
    },
    DirectedCommand {
        key: " HB",
        value: -1,
    },
    DirectedCommand {
        key: " CQ",
        value: -1,
    },
    DirectedCommand {
        key: " SNR?",
        value: 0,
    },
    DirectedCommand { key: "?", value: 0 },
    DirectedCommand {
        key: " DIT DIT",
        value: 1,
    },
    DirectedCommand {
        key: " HEARING?",
        value: 3,
    },
    DirectedCommand {
        key: " GRID?",
        value: 4,
    },
    DirectedCommand { key: ">", value: 5 },
    DirectedCommand {
        key: " STATUS?",
        value: 6,
    },
    DirectedCommand {
        key: " STATUS",
        value: 7,
    },
    DirectedCommand {
        key: " HEARING",
        value: 8,
    },
    DirectedCommand {
        key: " MSG",
        value: 9,
    },
    DirectedCommand {
        key: " MSG TO:",
        value: 10,
    },
    DirectedCommand {
        key: " QUERY",
        value: 11,
    },
    DirectedCommand {
        key: " QUERY MSGS",
        value: 12,
    },
    DirectedCommand {
        key: " QUERY MSGS?",
        value: 12,
    },
    DirectedCommand {
        key: " QUERY CALL",
        value: 13,
    },
    DirectedCommand {
        key: " GRID",
        value: 15,
    },
    DirectedCommand {
        key: " INFO?",
        value: 16,
    },
    DirectedCommand {
        key: " INFO",
        value: 17,
    },
    DirectedCommand {
        key: " FB",
        value: 18,
    },
    DirectedCommand {
        key: " HW CPY?",
        value: 19,
    },
    DirectedCommand {
        key: " SK",
        value: 20,
    },
    DirectedCommand {
        key: " RR",
        value: 21,
    },
    DirectedCommand {
        key: " QSL?",
        value: 22,
    },
    DirectedCommand {
        key: " QSL",
        value: 23,
    },
    DirectedCommand {
        key: " CMD",
        value: 24,
    },
    DirectedCommand {
        key: " SNR",
        value: 25,
    },
    DirectedCommand {
        key: " NO",
        value: 26,
    },
    DirectedCommand {
        key: " YES",
        value: 27,
    },
    DirectedCommand {
        key: " 73",
        value: 28,
    },
    DirectedCommand {
        key: " NACK",
        value: 2,
    },
    DirectedCommand {
        key: " ACK",
        value: 14,
    },
    DirectedCommand {
        key: " HEARTBEAT SNR",
        value: 29,
    },
    DirectedCommand {
        key: " AGN?",
        value: 30,
    },
    DirectedCommand {
        key: "  ",
        value: 31,
    },
    DirectedCommand {
        key: " ",
        value: 31,
    },
];

pub const BASE_CALL_COUNT: u32 = 37 * 36 * 10 * 27 * 27 * 27;

pub const SPECIAL_CALLS: [&str; 54] = [
    "<....>",
    "@ALLCALL",
    "@JS8NET",
    "@DX/NA",
    "@DX/SA",
    "@DX/EU",
    "@DX/AS",
    "@DX/AF",
    "@DX/OC",
    "@DX/AN",
    "@REGION/1",
    "@REGION/2",
    "@REGION/3",
    "@GROUP/0",
    "@GROUP/1",
    "@GROUP/2",
    "@GROUP/3",
    "@GROUP/4",
    "@GROUP/5",
    "@GROUP/6",
    "@GROUP/7",
    "@GROUP/8",
    "@GROUP/9",
    "@COMMAND",
    "@CONTROL",
    "@NET",
    "@NTS",
    "@RESERVE/0",
    "@RESERVE/1",
    "@RESERVE/2",
    "@RESERVE/3",
    "@RESERVE/4",
    "@APRSIS",
    "@RAGCHEW",
    "@JS8",
    "@EMCOMM",
    "@ARES",
    "@MARS",
    "@AMRRON",
    "@RACES",
    "@RAYNET",
    "@RADAR",
    "@SKYWARN",
    "@CQ",
    "@HB",
    "@QSO",
    "@QSOPARTY",
    "@CONTEST",
    "@FIELDDAY",
    "@SOTA",
    "@IOTA",
    "@POTA",
    "@QRP",
    "@QRO",
];

/// Looks up a special `@GROUP` / `<....>` callsign code (`BASE_CALL_COUNT + i + 1`).
pub fn lookup_base_call(call: &str) -> Option<u32> {
    SPECIAL_CALLS
        .iter()
        .position(|&entry| entry == call)
        .map(|i| BASE_CALL_COUNT + (i as u32) + 1)
}

/// Reverse lookup from special callsign code back to its `@GROUP` / `<....>` string.
pub const fn base_call_by_code(code: u32) -> Option<&'static str> {
    if code <= BASE_CALL_COUNT {
        return None;
    }
    let idx = (code - BASE_CALL_COUNT - 1) as usize;
    if idx < SPECIAL_CALLS.len() {
        Some(SPECIAL_CALLS[idx])
    } else {
        None
    }
}

pub const CQ_TYPES: [(u8, &str); 8] = [
    (0, "CQ CQ CQ"),
    (1, "CQ DX"),
    (2, "CQ QRP"),
    (3, "CQ CONTEST"),
    (4, "CQ FIELD"),
    (5, "CQ FD"),
    (6, "CQ CQ"),
    (7, "CQ"),
];

pub const HEARTBEAT_TYPES: [(u8, &str); 8] = [
    (0, "HB"),
    (1, "HB"),
    (2, "HB"),
    (3, "HB"),
    (4, "HB"),
    (5, "HB"),
    (6, "HB"),
    (7, "HB"),
];

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrameType {
    Heartbeat = 0,
    Compound = 1,
    CompoundDirected = 2,
    Directed = 3,
    Data = 4,
    DataCompressed = 6,
}

impl FrameType {
    pub const fn from_u8(val: u8) -> Option<Self> {
        match val {
            0 => Some(Self::Heartbeat),
            1 => Some(Self::Compound),
            2 => Some(Self::CompoundDirected),
            3 => Some(Self::Directed),
            4 => Some(Self::Data),
            6 => Some(Self::DataCompressed),
            _ => None,
        }
    }
}

pub const BASE_GRID_COUNT: u16 = 180 * 180;
pub const USER_GRID_START: u16 = BASE_GRID_COUNT + 10;
pub const MAX_GRID: u16 = (1 << 15) - 1;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alphabet_lengths_match_radix_bases() {
        assert_eq!(ALPHABET.len(), ALPHABET_BASE);
        assert_eq!(ALPHABET_72.len(), 67);
        assert_eq!(ALPHANUMERIC.len(), 39);
    }

    #[test]
    fn special_calls_roundtrip() {
        let code = lookup_base_call("@ALLCALL").unwrap();
        assert_eq!(code, BASE_CALL_COUNT + 2);
        assert_eq!(base_call_by_code(code), Some("@ALLCALL"));
        assert_eq!(base_call_by_code(BASE_CALL_COUNT), None);
    }
}
