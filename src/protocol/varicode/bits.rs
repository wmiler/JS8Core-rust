//! Port of: `src/protocol/varicode_bits.cpp`

use std::collections::HashSet;

use crc::{CRC_16_KERMIT, CRC_32_BZIP2, Crc};

use crate::protocol::varicode::{HuffEncoded, HuffTable, Unpacked72};

const CRC16: Crc<u16> = Crc::<u16>::new(&CRC_16_KERMIT);
const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_BZIP2);

// ---------------------------------------------------------------------------
// Text escaping and whitespace helpers
// ---------------------------------------------------------------------------

pub fn escape(text: &str) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(text.len() * 6);
    for &byte in text.as_bytes() {
        if byte < 0x80 {
            out.push(byte as char);
            continue;
        }
        let val = byte as u32;
        out.push_str("\\U");
        out.push(HEX[((val >> 12) & 0x0F) as usize] as char);
        out.push(HEX[((val >> 8) & 0x0F) as usize] as char);
        out.push(HEX[((val >> 4) & 0x0F) as usize] as char);
        out.push(HEX[(val & 0x0F) as usize] as char);
    }
    out
}

pub fn unescape(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = String::with_capacity(bytes.len());
    let mut pos = 0;

    while pos < bytes.len() {
        if bytes[pos] == b'\\'
            && pos + 5 < bytes.len()
            && (bytes[pos + 1] == b'u' || bytes[pos + 1] == b'U')
        {
            if let Ok(hex_str) = std::str::from_utf8(&bytes[pos + 2..pos + 6]) {
                if let Ok(code) = u16::from_str_radix(hex_str, 16) {
                    // Legacy helper consumes any 4-digit escape but only emits ASCII.
                    if code < 0x80 {
                        out.push((code as u8) as char);
                    }
                    pos += 6;
                    continue;
                }
            }
        }
        out.push(bytes[pos] as char);
        pos += 1;
    }

    out
}

// ---------------------------------------------------------------------------
// Checksums (CRC-16/KERMIT & CRC-32/BZIP2)
// ---------------------------------------------------------------------------

pub fn checksum16(input: &str) -> String {
    let crc = CRC16.checksum(input.as_bytes());
    let mut packed = pack16bits(crc);
    while packed.len() < 3 {
        packed.push(' ');
    }
    packed
}

pub fn checksum16_valid(checksum: &str, input: &str) -> bool {
    let crc = CRC16.checksum(input.as_bytes());
    pack16bits(crc) == checksum
}

pub fn checksum32(input: &str) -> String {
    let crc = CRC32.checksum(input.as_bytes());
    let mut packed = pack32bits(crc);
    while packed.len() < 6 {
        packed.push(' ');
    }
    packed
}

pub fn checksum32_valid(checksum: &str, input: &str) -> bool {
    let crc = CRC32.checksum(input.as_bytes());
    pack32bits(crc) == checksum
}

// ---------------------------------------------------------------------------
// Huffman coding
// ---------------------------------------------------------------------------

pub fn huff_encode(table: &HuffTable, text: &str) -> HuffEncoded {
    let mut keys: Vec<&String> = table.keys().collect();
    keys.sort_by(|a, b| b.len().cmp(&a.len()).then_with(|| b.cmp(a)));

    let mut encoded = Vec::new();
    let mut pos = 0;

    while pos < text.len() {
        let mut matched = false;
        let remaining = &text[pos..];

        for key in &keys {
            if remaining.starts_with(key.as_str()) {
                let code = &table[*key];
                let bits: Vec<bool> = code.bytes().map(|b| b == b'1').collect();
                encoded.push((key.len(), bits));
                pos += key.len();
                matched = true;
                break;
            }
        }

        if !matched {
            pos += 1;
        }
    }

    encoded
}

struct HuffNode {
    child: [Option<usize>; 2],
    symbol: char,
    terminal: bool,
}

fn build_huffman_tree(table: &HuffTable) -> Vec<HuffNode> {
    let mut nodes = vec![HuffNode {
        child: [None, None],
        symbol: '\0',
        terminal: false,
    }];

    for (token, code) in table {
        let mut node = 0;
        for bit in code.bytes() {
            let branch = usize::from(bit == b'1');
            let next = match nodes[node].child[branch] {
                Some(idx) => idx,
                None => {
                    let idx = nodes.len();
                    nodes.push(HuffNode {
                        child: [None, None],
                        symbol: '\0',
                        terminal: false,
                    });
                    nodes[node].child[branch] = Some(idx);
                    idx
                }
            };
            node = next;
        }
        nodes[node].symbol = token.chars().next().unwrap_or('\0');
        nodes[node].terminal = true;
    }

    nodes
}

pub fn huff_decode(table: &HuffTable, bits: &[bool]) -> String {
    let tree = build_huffman_tree(table);
    let mut text = String::new();
    let mut node = 0;

    for &bit in bits {
        let Some(next) = tree[node].child[usize::from(bit)] else {
            break;
        };
        node = next;
        if tree[node].terminal {
            text.push(tree[node].symbol);
            node = 0;
        }
    }

    text
}

pub fn huff_valid_chars(table: &HuffTable) -> HashSet<String> {
    table.keys().cloned().collect()
}

// ---------------------------------------------------------------------------
// Bit and byte conversion
// ---------------------------------------------------------------------------

pub fn bytes_to_bits(bitvec: &[u8]) -> Vec<bool> {
    bitvec.iter().map(|&b| b == 0x01).collect()
}

pub fn str_to_bits(bitvec: &str) -> Vec<bool> {
    bitvec.bytes().map(|b| b == b'1').collect()
}

pub fn bits_to_str(bitvec: &[bool]) -> String {
    bitvec.iter().map(|&b| if b { '1' } else { '0' }).collect()
}

pub fn int_to_bits(mut value: u64, expected: usize) -> Vec<bool> {
    let mut bits = Vec::new();
    while value != 0 {
        bits.push((value & 1) != 0);
        value >>= 1;
    }
    bits.reverse();
    if expected > bits.len() {
        let pad = expected - bits.len();
        let mut padded = vec![false; pad];
        padded.extend(bits);
        return padded;
    }
    bits
}

pub fn bits_to_int(bits: &[bool]) -> u64 {
    bits.iter()
        .fold(0u64, |acc, &bit| (acc << 1) | u64::from(bit))
}

pub fn bits_to_int_slice(bits: &[bool], start: usize, n: usize) -> u64 {
    bits_to_int(&bits[start..start + n])
}

// TODO: Paste the remaining ~120 lines of `varicode_bits.cpp` for:
// bits_list_to_bits, pack5bits..pack72bits, unpack5bits..unpack72bits, try_unpack72bits

use super::tables::{ALPHABET, ALPHABET_72, ALPHABET_BASE};

pub fn bits_list_to_bits(list: &[Vec<bool>]) -> Vec<bool> {
    let total = list.iter().map(Vec::len).sum();
    let mut out = Vec::with_capacity(total);
    for entry in list {
        out.extend_from_slice(entry);
    }
    out
}

// ---------------------------------------------------------------------------
// Radix packing helpers
// ---------------------------------------------------------------------------

#[inline]
fn index_in(alphabet: &str, c: u8) -> Option<usize> {
    alphabet.as_bytes().iter().position(|&b| b == c)
}

#[inline]
fn char_at(alphabet: &str, idx: usize) -> char {
    alphabet.as_bytes()[idx] as char
}

pub fn unpack5bits(value: &str) -> u8 {
    let first = value.as_bytes()[0];
    index_in(ALPHABET, first).map_or(u8::MAX, |idx| idx as u8)
}

pub fn pack5bits(packed: u8) -> String {
    let ch = char_at(ALPHABET, (packed % 32) as usize);
    ch.to_string()
}

pub fn unpack6bits(value: &str) -> u8 {
    let first = value.as_bytes()[0];
    index_in(ALPHABET, first).map_or(u8::MAX, |idx| idx as u8)
}

pub fn pack6bits(packed: u8) -> String {
    let ch = char_at(ALPHABET, (packed % 41) as usize);
    ch.to_string()
}

pub fn unpack16bits(value: &str) -> u16 {
    let bytes = value.as_bytes();
    if bytes.len() < 3 {
        return 0;
    }
    let a = index_in(ALPHABET, bytes[0]).map_or(-1, |i| i as i32);
    let b = index_in(ALPHABET, bytes[1]).map_or(-1, |i| i as i32);
    let c = index_in(ALPHABET, bytes[2]).map_or(-1, |i| i as i32);

    let base = ALPHABET_BASE as i32;
    let unpacked = base * base * a + base * b + c;
    if !(0..=0xFFFF).contains(&unpacked) {
        return 0;
    }
    unpacked as u16
}

pub fn pack16bits(packed: u16) -> String {
    let base = ALPHABET_BASE as u16;
    let mut out = String::with_capacity(3);

    let high_digit = packed / (base * base);
    out.push(char_at(ALPHABET, high_digit as usize));

    let mid_digit = (packed - high_digit * (base * base)) / base;
    out.push(char_at(ALPHABET, mid_digit as usize));

    let low_digit = packed % base;
    out.push(char_at(ALPHABET, low_digit as usize));

    out
}

pub fn unpack32bits(value: &str) -> u32 {
    if value.len() < 6 {
        return 0;
    }
    (u32::from(unpack16bits(&value[0..3])) << 16) | u32::from(unpack16bits(&value[3..6]))
}

pub fn pack32bits(packed: u32) -> String {
    let high = ((packed & 0xFFFF_0000) >> 16) as u16;
    let low = (packed & 0x0000_FFFF) as u16;
    let mut out = pack16bits(high);
    out.push_str(&pack16bits(low));
    out
}

pub fn unpack64bits(value: &str) -> u64 {
    if value.len() < 12 {
        return 0;
    }
    (u64::from(unpack32bits(&value[0..6])) << 32) | u64::from(unpack32bits(&value[6..12]))
}

pub fn pack64bits(packed: u64) -> String {
    let high = ((packed & 0xFFFF_FFFF_0000_0000) >> 32) as u32;
    let low = (packed & 0x0000_0000_FFFF_FFFF) as u32;
    let mut out = pack32bits(high);
    out.push_str(&pack32bits(low));
    out
}

/// Strict frame boundary: validates the first 12 symbols of a 72-bit wire payload.
pub(crate) fn try_unpack72bits(value: &str) -> Option<Unpacked72> {
    let bytes = value.as_bytes();
    if bytes.len() < 12 {
        return None;
    }

    let mut decoded: u64 = 0;
    for (i, &sym) in bytes[..10].iter().enumerate() {
        let index = index_in(ALPHABET_72, sym)?;
        if index >= 64 {
            return None;
        }
        decoded |= (index as u64) << (58 - 6 * i);
    }

    let high_index = index_in(ALPHABET_72, bytes[10])?;
    let low_index = index_in(ALPHABET_72, bytes[11])?;
    if high_index >= 64 || low_index >= 64 {
        return None;
    }

    let high = high_index as u8;
    let low = low_index as u8;
    decoded |= u64::from(high >> 2);
    let rem = ((high & 0x03) << 6) | low;

    Some(Unpacked72 {
        value: decoded,
        rem,
    })
}

pub fn unpack72bits(value: &str) -> Unpacked72 {
    try_unpack72bits(value).unwrap_or(Unpacked72 { value: 0, rem: 0 })
}

pub fn pack72bits(mut value: u64, rem: u8) -> String {
    let mut packed = [0u8; 12];

    let rem_high = (((value & 0x0F) as u8) << 2) | (rem >> 6);
    let rem_low = rem & 0x3F;
    value >>= 4;

    packed[11] = ALPHABET_72.as_bytes()[rem_low as usize];
    packed[10] = ALPHABET_72.as_bytes()[rem_high as usize];

    for i in 0..10 {
        packed[9 - i] = ALPHABET_72.as_bytes()[(value & 0x3F) as usize];
        value >>= 6;
    }

    // SAFETY: ALPHABET_72 consists strictly of ASCII bytes
    String::from_utf8(packed.to_vec()).expect("ALPHABET_72 must be valid ASCII")
}
