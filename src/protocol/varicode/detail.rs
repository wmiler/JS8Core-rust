//! Port of: `src/protocol/varicode_internal.hpp` + `src/protocol/varicode_support.cpp`

use crate::protocol::varicode::Unpacked72;
use crate::protocol::varicode::policy::POWER_REFERENCES;

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ParsedMessage {
    pub msg_type: String,
    pub grid: String,
    pub callsign: String,
    pub command: String,
    pub number: String,
    pub command_end: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MatchedCommand {
    pub command: String,
    pub end: usize,
}

pub(crate) const PUNCTUATION_COMMANDS: [&str; 10] = [
    "AGN?",
    "QSL?",
    "HW CPY?",
    "MSG TO:",
    "SNR?",
    "INFO?",
    "GRID?",
    "STATUS?",
    "QUERY MSGS?",
    "HEARING?",
];

pub(crate) const WORD_COMMANDS: [&str; 21] = [
    "STATUS",
    "HEARING",
    "QUERY CALL",
    "QUERY MSGS",
    "QUERY",
    "CMD",
    "MSG",
    "NACK",
    "ACK",
    "73",
    "YES",
    "NO",
    "HEARTBEAT SNR",
    "SNR",
    "QSL",
    "RR",
    "SK",
    "FB",
    "INFO",
    "GRID",
    "DIT DIT",
];

#[inline]
pub(crate) fn skip_space(text: &str, mut pos: usize) -> usize {
    let bytes = text.as_bytes();
    while pos < bytes.len() && bytes[pos].is_ascii_whitespace() {
        pos += 1;
    }
    pos
}

#[inline]
pub(crate) fn equals_ci(text: &str, pos: usize, needle: &str) -> bool {
    text.get(pos..pos + needle.len())
        .is_some_and(|slice| slice.eq_ignore_ascii_case(needle))
}

pub(crate) fn grid4_at(text: &str, pos: usize) -> bool {
    let Some(&[b0, b1, b2, b3]) = text.as_bytes().get(pos..pos + 4) else {
        return false;
    };
    let c0 = b0.to_ascii_uppercase();
    let c1 = b1.to_ascii_uppercase();
    (b'A'..=b'R').contains(&c0)
        && (b'A'..=b'R').contains(&c1)
        && b2.is_ascii_digit()
        && b3.is_ascii_digit()
}

pub(crate) fn grid_length_at(text: &str, pos: usize) -> usize {
    if !grid4_at(text, pos) {
        return 0;
    }
    if let Some(&[b4, b5]) = text.as_bytes().get(pos + 4..pos + 6) {
        let c4 = b4.to_ascii_uppercase();
        let c5 = b5.to_ascii_uppercase();
        if (b'A'..=b'X').contains(&c4) && (b'A'..=b'X').contains(&c5) {
            return 6;
        }
    }
    4
}

#[inline]
pub(crate) fn is_callsign_char(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'@' || b == b'/'
}

#[inline]
pub fn trim_left(text: &str) -> &str {
    text.trim_start()
}

#[inline]
pub fn trim_right(text: &str) -> &str {
    text.trim_end()
}

#[inline]
pub fn upper(text: &str) -> String {
    text.to_ascii_uppercase()
}

pub fn try_unpack72bits(text: &str) -> Option<Unpacked72> {
    crate::protocol::varicode::bits::try_unpack72bits(text)
}

pub fn format_snr(snr: i32) -> String {
    if !(-60..=60).contains(&snr) {
        return String::new();
    }
    // `:+03` produces "+00", "+05", "-05", "-12" — identical to C++ `%s%0*d`
    format!("{snr:+03}")
}

fn parse_stoi_prefix(input: &str) -> Option<i32> {
    let s = input.trim_start();
    let bytes = s.as_bytes();
    if bytes.is_empty() {
        return None;
    }
    let mut idx = 0;
    if matches!(bytes.first(), Some(&b'+' | &b'-')) {
        idx += 1;
    }
    let start_digits = idx;
    while idx < bytes.len() && bytes[idx].is_ascii_digit() {
        idx += 1;
    }
    if idx == start_digits {
        return None;
    }
    s[..idx].parse::<i32>().ok()
}

pub fn pack_num_qtstyle(num: &str) -> Option<u8> {
    let value = parse_stoi_prefix(num)?.clamp(-30, 31);
    Some((value + 31) as u8)
}

pub fn mwatts_to_dbm(mwatts: i32) -> i32 {
    for reference in POWER_REFERENCES {
        if reference.milliwatts >= mwatts {
            return reference.dbm;
        }
    }
    POWER_REFERENCES
        .last()
        .map_or(60, |reference| reference.dbm)
}

pub fn dbm_to_mwatts(dbm: i32) -> i32 {
    let idx = POWER_REFERENCES.partition_point(|reference| reference.dbm < dbm);
    POWER_REFERENCES
        .get(idx)
        .or_else(|| POWER_REFERENCES.last())
        .map_or(1_000_000, |reference| reference.milliwatts)
}

pub fn has_letter_digit_pair(text: &str) -> bool {
    text.as_bytes().windows(2).any(|w| {
        let &[prev, curr] = w else { return false };
        (prev.is_ascii_digit() && curr.is_ascii_uppercase())
            || (prev.is_ascii_uppercase() && curr.is_ascii_digit())
    })
}

#[inline]
fn is_upper_or_digit(b: u8) -> bool {
    b.is_ascii_digit() || b.is_ascii_uppercase()
}

pub fn has_base_callsign_shape(text: &str) -> bool {
    let core = text.strip_suffix("/P").unwrap_or(text).as_bytes();
    let suffix_letters = |begin: usize| core[begin..].iter().all(u8::is_ascii_uppercase);

    if (2..=5).contains(&core.len()) {
        if let (Some(&c0), Some(&c1)) = (core.first(), core.get(1)) {
            if is_upper_or_digit(c0) && c1.is_ascii_digit() && suffix_letters(2) {
                return true;
            }
        }
    }

    if (3..=6).contains(&core.len()) {
        if let (Some(&c0), Some(&c1), Some(&c2)) = (core.first(), core.get(1), core.get(2)) {
            return is_upper_or_digit(c0)
                && is_upper_or_digit(c1)
                && c2.is_ascii_digit()
                && suffix_letters(3);
        }
    }

    false
}

pub fn has_compound_callsign_shape(text: &str) -> bool {
    let bytes = text.as_bytes();
    let Some(&last_byte) = bytes.last() else {
        return false;
    };
    if !is_upper_or_digit(last_byte) {
        return false;
    }

    let field_valid = |first: usize, last: usize| -> bool {
        if last > bytes.len() {
            return false;
        }
        bytes[first..last]
            .iter()
            .all(|&b| is_upper_or_digit(b) || b == b'/')
    };

    for optional_at in 0..=1 {
        if optional_at == 1 && bytes.first() != Some(&b'@') {
            continue;
        }
        let start = optional_at;
        if start >= bytes.len() {
            continue;
        }
        let first_char = bytes[start];
        if !is_upper_or_digit(first_char) && first_char != b'/' && first_char != b'@' {
            continue;
        }

        let after_first = start + 1;
        for first in 0..=2 {
            if !field_valid(after_first, after_first + first) {
                continue;
            }
            let second_start = after_first + first;
            for slash1 in 0..=1 {
                if slash1 == 1 && (second_start >= bytes.len() || bytes[second_start] != b'/') {
                    continue;
                }
                let second = second_start + slash1;
                for middle in 0..=3 {
                    if !field_valid(second, second + middle) {
                        continue;
                    }
                    let third_start = second + middle;
                    for slash2 in 0..=1 {
                        if slash2 == 1 && (third_start >= bytes.len() || bytes[third_start] != b'/')
                        {
                            continue;
                        }
                        let third = third_start + slash2;
                        for tail in 0..=3 {
                            if third + tail == bytes.len() && field_valid(third, third + tail) {
                                return true;
                            }
                        }
                    }
                }
            }
        }
    }

    false
}

pub fn match_command(text: &str, pos: usize) -> Option<MatchedCommand> {
    let bytes = text.as_bytes();
    let n = bytes.len();

    let attempt = |at: usize| -> Option<usize> {
        for &candidate in &PUNCTUATION_COMMANDS {
            if equals_ci(text, at, candidate) {
                return Some(at + candidate.len());
            }
        }
        for &candidate in &WORD_COMMANDS {
            if !equals_ci(text, at, candidate) {
                continue;
            }
            let after = at + candidate.len();
            if after == n || bytes[after] == b' ' {
                return Some(after);
            }
        }
        if at < n && matches!(bytes[at], b'?' | b'>' | b' ') {
            return Some(at + 1);
        }
        None
    };

    if pos < n && bytes[pos].is_ascii_whitespace() {
        if let Some(end) = attempt(pos + 1) {
            return Some(MatchedCommand {
                command: text[pos..end].to_string(),
                end,
            });
        }
    }

    if let Some(end) = attempt(pos) {
        return Some(MatchedCommand {
            command: text[pos..end].to_string(),
            end,
        });
    }

    None
}

pub fn parse_heartbeat(text: &str) -> Option<ParsedMessage> {
    let bytes = text.as_bytes();
    let n = bytes.len();
    let mut pos = skip_space(text, 0);

    if equals_ci(text, pos, "@ALLCALL") && pos + 8 < n && bytes[pos + 8].is_ascii_whitespace() {
        pos = skip_space(text, pos + 8);
    } else if equals_ci(text, pos, "@HB") && pos + 3 < n && bytes[pos + 3].is_ascii_whitespace() {
        pos = skip_space(text, pos + 3);
    }

    const TYPES: [&str; 11] = [
        "CQ CQ CQ",
        "CQ DX",
        "CQ QRP",
        "CQ CONTEST",
        "CQ FIELD",
        "CQ FD",
        "CQ CQ",
        "CQ",
        "HB ALT",
        "HB",
        "HEARTBEAT",
    ];

    let mut out = ParsedMessage::default();
    let mut found = false;

    for &kind in &TYPES {
        if !equals_ci(text, pos, kind) {
            continue;
        }
        // Whole words only: HB9ABC and CQ8ABC are callsigns, not HB/CQ commands.
        let end = pos + kind.len();
        if end < n && (bytes[end].is_ascii_alphanumeric() || bytes[end] == b'_') {
            continue;
        }
        if kind == "HEARTBEAT" {
            let after = pos + kind.len();
            let spaced = skip_space(text, after);
            if spaced > after && equals_ci(text, spaced, "SNR") {
                continue;
            }
        }
        out.msg_type = text[pos..end].to_string();
        pos = end;
        found = true;
        break;
    }
    if !found {
        return None;
    }
    let grid = skip_space(text, pos);
    if grid > pos && grid4_at(text, grid) {
        out.grid = text[grid..grid + 4].to_string();
    }
    Some(out)
}
pub fn parse_compound(text: &str) -> Option<ParsedMessage> {
    let bytes = text.as_bytes();
    let n = bytes.len();
    let mut pos = skip_space(text, 0);
    if pos >= n || bytes[pos] != b'`' {
        return None;
    }
    pos += 1;
    let call_start = pos;
    while pos < n && is_callsign_char(bytes[pos]) {
        pos += 1;
    }
    if pos == call_start {
        return None;
    }
    let mut out = ParsedMessage {
        callsign: text[call_start..pos].to_string(),
        ..Default::default()
    };
    let grid_start = skip_space(text, pos);
    if grid_start > pos {
        let length = grid_length_at(text, grid_start);
        if length != 0 {
            out.grid = text[grid_start..grid_start + length].to_string();
            pos = grid_start + length;
        }
    }
    if let Some(matched) = match_command(text, pos) {
        out.command = matched.command;
        pos = matched.end;
    }
    let number_start = pos;
    let mut cursor = skip_space(text, pos);
    if cursor < n && (bytes[cursor] == b'+' || bytes[cursor] == b'-') {
        cursor += 1;
    }
    let digits = cursor;
    while cursor < n && bytes[cursor].is_ascii_digit() && cursor - digits < 3 {
        cursor += 1;
    }
    if cursor > digits {
        out.number = text[number_start..cursor].to_string();
        pos = cursor;
    }
    (skip_space(text, pos) == n).then_some(out)
}
pub fn parse_directed(text: &str) -> Option<ParsedMessage> {
    let bytes = text.as_bytes();
    let n = bytes.len();
    let mut pos = skip_space(text, 0);
    let call_start = pos;
    while pos < n && is_callsign_char(bytes[pos]) {
        pos += 1;
    }
    if pos == call_start {
        return None;
    }
    let mut out = ParsedMessage {
        callsign: text[call_start..pos].to_string(),
        ..Default::default()
    };
    if pos < n && bytes[pos] == b':' {
        pos += 1;
    }
    if let Some(matched) = match_command(text, pos) {
        out.command = matched.command;
        out.command_end = matched.end;
    } else {
        out.command.clear();
        out.command_end = pos;
    }
    Some(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn snr_and_power_helpers_match_cpp() {
        assert_eq!(format_snr(5), "+05");
        assert_eq!(format_snr(0), "+00");
        assert_eq!(format_snr(-12), "-12");
        assert_eq!(format_snr(61), "");
        assert_eq!(dbm_to_mwatts(0), 1);
        assert_eq!(dbm_to_mwatts(30), 1000);
        assert_eq!(mwatts_to_dbm(1000), 30);
    }
    #[test]
    fn heartbeat_parser_ignores_callsign_prefixes() {
        // HB9ABC is a Swiss callsign, not a heartbeat command
        assert!(parse_heartbeat("HB9ABC SNR?").is_none());
        let hb = parse_heartbeat("@ALLCALL HB FN20").unwrap();
        assert_eq!(hb.msg_type, "HB");
        assert_eq!(hb.grid, "FN20");
    }
    #[test]
    fn compound_and_directed_parsers_extract_fields() {
        let comp = parse_compound("`VE3/K1JT FN20 SNR -12").unwrap();
        assert_eq!(comp.callsign, "VE3/K1JT");
        assert_eq!(comp.grid, "FN20");
        assert_eq!(comp.command, " SNR");
        assert_eq!(comp.number, " -12");
        let dir = parse_directed("KN4CRD: GRID?").unwrap();
        assert_eq!(dir.callsign, "KN4CRD");
        assert_eq!(dir.command, " GRID?");
    }
}
