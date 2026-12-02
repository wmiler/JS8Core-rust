//! Port of: `src/protocol/varicode_commands.cpp`

use crate::protocol::varicode::detail::{
    dbm_to_mwatts, has_base_callsign_shape, has_compound_callsign_shape, has_letter_digit_pair,
};
use crate::protocol::varicode::policy::{
    accepts_directed_command, buffers_following_data, requests_response, trailing_checksum_bits,
};
use crate::protocol::varicode::tables::{DIRECTED_COMMANDS, is_snr_command_id, lookup_base_call};
use crate::protocol::varicode::{PackedCmd, UnpackedCmd};

fn lookup_command(command: &str) -> Option<i32> {
    DIRECTED_COMMANDS
        .iter()
        .find(|entry| entry.key == command)
        .map(|entry| entry.value)
}

fn is_valid_compound_callsign(callsign: &str) -> bool {
    let slashes = callsign.bytes().filter(|&b| b == b'/').count();
    if callsign.len().saturating_sub(slashes) > 9 {
        return false;
    }

    if let Some((base, _)) = callsign.split_once('/') {
        return lookup_base_call(base).is_none();
    }

    if callsign.starts_with('@') {
        return true;
    }

    callsign.len() > 2 && has_letter_digit_pair(callsign)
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

pub fn pack_num(num: &str) -> Option<u8> {
    let value = parse_stoi_prefix(num)?;
    if !(-31..=31).contains(&value) {
        return None;
    }
    Some(((value + 64) & 0x7F) as u8)
}

pub fn pack_pwr(pwr: &str) -> Option<u8> {
    let dbm = parse_stoi_prefix(pwr)?;
    let milliwatts = dbm_to_mwatts(dbm);
    Some(milliwatts as u8)
}

#[derive(Clone, Copy)]
struct NumberedCommandRegion {
    command_id: u8,
    first_octet: u8,
}

const REGION_WIDTH: u8 = 64;
const DIRECT_COMMAND_SPACE: u8 = 128;

const SNR_REGION: NumberedCommandRegion = NumberedCommandRegion {
    command_id: 25,
    first_octet: 0x80,
};

const HB_SNR_REGION: NumberedCommandRegion = NumberedCommandRegion {
    command_id: 29,
    first_octet: 0xC0,
};

pub const fn pack_cmd(cmd: u8, num: u8) -> PackedCmd {
    let region = if cmd == SNR_REGION.command_id {
        Some(SNR_REGION)
    } else if cmd == HB_SNR_REGION.command_id {
        Some(HB_SNR_REGION)
    } else {
        None
    };

    match region {
        None => PackedCmd {
            value: cmd % DIRECT_COMMAND_SPACE,
            packed_num: false,
        },
        Some(r) => PackedCmd {
            value: r.first_octet + (num % REGION_WIDTH),
            packed_num: true,
        },
    }
}

pub const fn unpack_cmd(value: u8) -> UnpackedCmd {
    if value >= SNR_REGION.first_octet && (value - SNR_REGION.first_octet) < REGION_WIDTH {
        return UnpackedCmd {
            cmd: SNR_REGION.command_id,
            num: value - SNR_REGION.first_octet,
        };
    }

    if value >= HB_SNR_REGION.first_octet && (value - HB_SNR_REGION.first_octet) < REGION_WIDTH {
        return UnpackedCmd {
            cmd: HB_SNR_REGION.command_id,
            num: value - HB_SNR_REGION.first_octet,
        };
    }

    UnpackedCmd { cmd: value, num: 0 }
}

pub fn is_snr_command(cmd: &str) -> bool {
    lookup_command(cmd).is_some_and(is_snr_command_id)
}

pub fn is_command_allowed(cmd: &str) -> bool {
    lookup_command(cmd).is_some_and(accepts_directed_command)
}

pub fn is_command_buffered(cmd: &str) -> bool {
    lookup_command(cmd).is_some_and(buffers_following_data)
}

pub fn is_command_checksummed(cmd: &str) -> u32 {
    lookup_command(cmd).map_or(0, trailing_checksum_bits)
}

pub fn is_command_autoreply(cmd: &str) -> bool {
    lookup_command(cmd).is_some_and(requests_response)
}

pub fn validate_callsign(callsign: &str) -> Option<bool> {
    if lookup_base_call(callsign).is_some() {
        return Some(false);
    }

    if has_base_callsign_shape(callsign) {
        return (callsign.len() > 2 && has_letter_digit_pair(callsign)).then_some(false);
    }

    if has_compound_callsign_shape(callsign) {
        return is_valid_compound_callsign(callsign).then_some(true);
    }

    None
}

pub fn is_valid_callsign(callsign: &str) -> bool {
    validate_callsign(callsign).is_some()
}

pub fn is_compound_callsign(callsign: &str) -> bool {
    validate_callsign(callsign) == Some(true)
}

pub fn is_group_allowed(group: &str) -> bool {
    lookup_base_call(group).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_and_unpack_cmd_roundtrip() {
        let snr = pack_cmd(25, 14);
        assert!(snr.packed_num);
        assert_eq!(snr.value, 0x80 + 14);
        assert_eq!(unpack_cmd(snr.value), UnpackedCmd { cmd: 25, num: 14 });

        let hb_snr = pack_cmd(29, 5);
        assert!(hb_snr.packed_num);
        assert_eq!(hb_snr.value, 0xC0 + 5);
        assert_eq!(unpack_cmd(hb_snr.value), UnpackedCmd { cmd: 29, num: 5 });

        let grid = pack_cmd(15, 99);
        assert!(!grid.packed_num);
        assert_eq!(grid.value, 15);
        assert_eq!(unpack_cmd(grid.value), UnpackedCmd { cmd: 15, num: 0 });
    }

    #[test]
    fn pack_num_validates_bounds_and_prefix() {
        assert_eq!(pack_num("-15 dB"), Some(49));
        assert_eq!(pack_num("+31"), Some(95));
        assert_eq!(pack_num("32"), None);
        assert_eq!(pack_num("-32"), None);
        assert_eq!(pack_num("abc"), None);
    }
}
