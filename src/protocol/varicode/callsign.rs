//! Port of: `src/protocol/varicode_callsign.cpp`

use crate::protocol::varicode::UnpackedAlpha22;
use crate::protocol::varicode::tables::{ALPHANUMERIC, base_call_by_code, lookup_base_call};

#[inline]
fn alphabet_index(c: u8) -> u32 {
    ALPHANUMERIC
        .as_bytes()
        .iter()
        .position(|&b| b == c)
        .map_or(u32::MAX, |i| i as u32)
}

#[inline]
fn alpha_char(idx: u32) -> char {
    ALPHANUMERIC.as_bytes()[idx as usize] as char
}

#[inline]
fn is_upper_or_space(b: u8) -> bool {
    b == b' ' || b.is_ascii_uppercase()
}

#[inline]
fn is_upper_digit_or_space(b: u8) -> bool {
    b == b' ' || b.is_ascii_uppercase() || b.is_ascii_digit()
}

fn valid_callsign_block(text: &[u8]) -> bool {
    let &[c0, c1, c2, c3, c4, c5] = text else {
        return false;
    };
    is_upper_digit_or_space(c0)
        && is_upper_digit_or_space(c1)
        && c2.is_ascii_digit()
        && is_upper_or_space(c3)
        && is_upper_or_space(c4)
        && is_upper_or_space(c5)
}

pub fn pack_alphanumeric22(value: &str, is_flag: bool) -> u32 {
    let mut padded = [b' '; 4];
    for (dst, &src) in padded.iter_mut().zip(value.as_bytes().iter().take(4)) {
        *dst = src;
    }

    let [p0, p1, p2, p3] = padded;
    let mut packed = alphabet_index(p0);
    packed = 37 * packed + alphabet_index(p1);
    packed = 27 * packed + alphabet_index(p2) - 10;
    packed = 27 * packed + alphabet_index(p3) - 10;
    if is_flag {
        packed |= 1 << 21;
    }
    packed
}

pub fn unpack_alphanumeric22(mut packed: u32) -> UnpackedAlpha22 {
    let is_flag = (packed & (1 << 21)) != 0;
    packed &= !(1 << 21);

    let c3 = alpha_char(packed % 27 + 10);
    packed /= 27;

    let c2 = alpha_char(packed % 27 + 10);
    packed /= 27;

    let c1 = alpha_char(packed % 37);
    packed /= 37;

    let c0 = alpha_char(packed);

    UnpackedAlpha22 {
        text: [c0, c1, c2, c3].iter().collect(),
        is_flag,
    }
}

const fn make_radix50() -> [u64; 11] {
    [39, 38, 38, 2, 38, 38, 38, 2, 38, 38, 38]
}

const RADIX_50: [u64; 11] = make_radix50();

pub fn pack_alphanumeric50(value: &str) -> u64 {
    let mut clean: Vec<u8> = value
        .bytes()
        .filter(|b| ALPHANUMERIC.as_bytes().contains(b))
        .collect();

    if clean.get(3).is_some_and(|&b| b != b'/') {
        clean.insert(3, b' ');
    }
    if clean.get(7).is_some_and(|&b| b != b'/') {
        clean.insert(7, b' ');
    }
    while clean.len() < 11 {
        clean.push(b' ');
    }

    let mut packed: u64 = 0;
    for (i, &radix) in RADIX_50.iter().enumerate() {
        let digit = if i == 3 || i == 7 {
            u64::from(clean[i] == b'/')
        } else {
            ALPHANUMERIC
                .as_bytes()
                .iter()
                .position(|&b| b == clean[i])
                .map_or(0, |idx| idx as u64)
        };
        packed = packed * radix + digit;
    }
    packed
}

pub fn unpack_alphanumeric50(mut packed: u64) -> String {
    let mut word = [' '; 11];
    for i in (0..11).rev() {
        let digit = packed % RADIX_50[i];
        packed /= RADIX_50[i];
        if i == 3 || i == 7 {
            word[i] = if digit != 0 { '/' } else { ' ' };
        } else {
            word[i] = alpha_char((digit % (ALPHANUMERIC.len() as u64)) as u32);
        }
    }

    word.iter().filter(|&&c| c != ' ').collect()
}

/// Packs a standard or special (`@ALLCALL`, etc.) callsign.
/// Returns `(packed_code, is_portable)`. Returns `(0, portable)` if invalid.
pub fn pack_callsign(value: &str) -> (u32, bool) {
    if let Some(code) = lookup_base_call(value) {
        return (code, false);
    }

    let mut portable = false;
    let mut callsign = if let Some(stripped) = value.strip_suffix("/P") {
        if !stripped.is_empty() {
            portable = true;
            stripped.to_string()
        } else {
            value.to_string()
        }
    } else {
        value.to_string()
    };

    // Legacy Swaziland allocations use abbreviated prefixes.
    if let Some(rest) = callsign.strip_prefix("3DA0") {
        callsign = format!("3D0{rest}");
    }
    if let Some(rest) = callsign.strip_prefix("3X") {
        if rest.as_bytes().first().is_some_and(u8::is_ascii_alphabetic) {
            callsign = format!("Q{rest}");
        }
    }

    if callsign.len() < 2 || callsign.len() > 6 {
        return (0, portable);
    }

    let mut candidates = vec![callsign.clone()];
    match callsign.len() {
        2 => candidates.push(format!(" {callsign}   ")),
        3 => {
            candidates.push(format!(" {callsign}  "));
            candidates.push(format!("{callsign}   "));
        }
        4 => {
            candidates.push(format!(" {callsign} "));
            candidates.push(format!("{callsign}  "));
        }
        5 => {
            candidates.push(format!(" {callsign}"));
            candidates.push(format!("{callsign} "));
        }
        _ => {}
    }

    let Some(block) = candidates
        .into_iter()
        .find(|cand| valid_callsign_block(cand.as_bytes()))
    else {
        return (0, portable);
    };

    let &[b0, b1, b2, b3, b4, b5] = block.as_bytes() else {
        return (0, portable);
    };
    let mut packed = alphabet_index(b0);
    packed = 36 * packed + alphabet_index(b1);
    packed = 10 * packed + alphabet_index(b2);
    packed = 27 * packed + alphabet_index(b3) - 10;
    packed = 27 * packed + alphabet_index(b4) - 10;
    packed = 27 * packed + alphabet_index(b5) - 10;

    (packed, portable)
}

pub fn unpack_callsign(mut value: u32, portable: bool) -> String {
    if let Some(special) = base_call_by_code(value) {
        return special.to_string();
    }

    let c5 = alpha_char(value % 27 + 10);
    value /= 27;

    let c4 = alpha_char(value % 27 + 10);
    value /= 27;

    let c3 = alpha_char(value % 27 + 10);
    value /= 27;

    let c2 = alpha_char(value % 10);
    value /= 10;

    let c1 = alpha_char(value % 36);
    value /= 36;

    let c0 = alpha_char(value);

    let mut callsign: String = [c0, c1, c2, c3, c4, c5].iter().collect();
    if let Some(rest) = callsign.strip_prefix("3D0") {
        callsign = format!("3DA0{rest}");
    }
    if let Some(rest) = callsign.strip_prefix('Q') {
        if rest.as_bytes().first().is_some_and(u8::is_ascii_alphabetic) {
            callsign = format!("3X{rest}");
        }
    }

    let mut trimmed = callsign.trim().to_string();
    if portable {
        trimmed.push_str("/P");
    }
    trimmed
}

pub fn deg2grid(mut dlong: f32, dlat: f32) -> String {
    if dlong < -180.0 {
        dlong += 360.0;
    }
    if dlong > 180.0 {
        dlong -= 360.0;
    }

    let nlong = (60.0_f64 * (180.0 - f64::from(dlong)) / 5.0) as i32;
    let lon1 = nlong / 240;
    let lon2 = (nlong - 240 * lon1) / 24;
    let lon3 = nlong - 240 * lon1 - 24 * lon2;

    let nlat = (60.0_f64 * (f64::from(dlat) + 90.0) / 2.5) as i32;
    let lat1 = nlat / 240;
    let lat2 = (nlat - 240 * lat1) / 24;
    let lat3 = nlat - 240 * lat1 - 24 * lat2;

    let grid = [
        (b'A' + lon1 as u8) as char,
        (b'A' + lat1 as u8) as char,
        (b'0' + lon2 as u8) as char,
        (b'0' + lat2 as u8) as char,
        (b'a' + lon3 as u8) as char,
        (b'a' + lat3 as u8) as char,
    ];

    grid.iter().collect()
}

/// Converts a 4- or 6-character Maidenhead grid locator to `(longitude, latitude)` in degrees.
pub fn grid2deg(grid: &str) -> (f32, f32) {
    let mut g = [b'm'; 6];
    let prefix_len = grid.len().min(4);
    g[..prefix_len].copy_from_slice(&grid.as_bytes()[..prefix_len]);
    if let (Some(&b4), Some(&b5)) = (grid.as_bytes().get(4), grid.as_bytes().get(5)) {
        g[4] = b4;
        g[5] = b5;
    }

    let [mut g0, mut g1, g2, g3, mut g4, mut g5] = g;
    g0 = g0.to_ascii_uppercase();
    g1 = g1.to_ascii_uppercase();
    g4 = g4.to_ascii_lowercase();
    g5 = g5.to_ascii_lowercase();

    let nlong = 180 - 20 * i32::from(g0.wrapping_sub(b'A') as i8);
    let n20d = 2 * i32::from(g2.wrapping_sub(b'0') as i8);
    let xminlong = 5.0_f32 * (f32::from(g4.wrapping_sub(b'a') as i8) + 0.5_f32);
    let dlong = (nlong - n20d) as f32 - xminlong / 60.0_f32;

    let nlat =
        -90 + 10 * i32::from(g1.wrapping_sub(b'A') as i8) + i32::from(g3.wrapping_sub(b'0') as i8);
    let xminlat = 2.5_f32 * (f32::from(g5.wrapping_sub(b'a') as i8) + 0.5_f32);
    let dlat = (nlat as f32) + xminlat / 60.0_f32;

    (dlong, dlat)
}

pub fn pack_grid(value: &str) -> u16 {
    let grid = value.trim();
    if grid.len() < 4 {
        return (1 << 15) - 1;
    }

    let (dlong, dlat) = grid2deg(&grid[..4]);
    let ilong = dlong as i32;
    let ilat = (dlat + 90.0_f32) as i32;
    (((ilong + 180) / 2) * 180 + ilat) as u16
}

pub fn unpack_grid(value: u16) -> String {
    let base_grid: u16 = 180 * 180;
    if value > base_grid {
        return String::new();
    }

    let dlat = ((value % 180) as i32 - 90) as f32;
    let dlong = ((value / 180) as i32 * 2 - 180 + 2) as f32;
    deg2grid(dlong, dlat).chars().take(4).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_pack_and_unpack_roundtrip() {
        for grid in ["FN20", "EM93", "IO91", "QF56"] {
            let packed = pack_grid(grid);
            assert_eq!(unpack_grid(packed), grid);
        }
        assert_eq!(pack_grid(""), (1 << 15) - 1);
        assert_eq!(unpack_grid(180 * 180 + 1), "");
    }

    #[test]
    fn callsign_pack_and_unpack_roundtrip() {
        for call in ["K1JT", "KN4CRD", "W1AW/P", "@ALLCALL", "3DA0XYZ"] {
            let (packed, portable) = pack_callsign(call);
            assert_ne!(packed, 0, "failed to pack {call}");
            assert_eq!(unpack_callsign(packed, portable), call);
        }
    }

    #[test]
    fn alphanumeric_roundtrips() {
        let p22 = pack_alphanumeric22("CQ  ", true);
        let u22 = unpack_alphanumeric22(p22);
        assert_eq!(u22.text, "CQ  ");
        assert!(u22.is_flag);
        let p50 = pack_alphanumeric50("VE3/K1JT/P");
        assert_eq!(unpack_alphanumeric50(p50), "VE3/K1JT/P");
    }
}
