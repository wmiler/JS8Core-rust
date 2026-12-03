//! Port of: `src/decoder/ldpc.hpp` + `src/decoder/ldpc.cpp`
//! Bit-packed `(174, 87)` LDPC encoder, sum-product belief-propagation decoder, and `OSD-4` rescue solver.

use std::ops::{BitXor, BitXorAssign};
use std::sync::OnceLock;

use crate::decode_control::DecodeControl;
use crate::decoder::tables::{
    ALPHABET, BIT_CHECKS, CHECK_NODES, CODE_LENGTH, FRAME_CHARACTERS, PARITY_BITS, PARITY_ROWS,
    PAYLOAD_BITS,
};

const INVALID_WORD: u8 = 0xFF;
const MAX_CHECK_DEGREE: usize = 7;
const MAX_BIT_DEGREE: usize = 3;

const fn build_word_table() -> [u8; 256] {
    let mut table = [INVALID_WORD; 256];
    let bytes = ALPHABET.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        table[bytes[i] as usize] = i as u8;
        i += 1;
    }
    table
}

const WORD_TABLE: [u8; 256] = build_word_table();

const fn hex_digit(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        b'A'..=b'F' => c - b'A' + 10,
        _ => 0,
    }
}

const PARITY_WORDS: usize = (PAYLOAD_BITS * PAYLOAD_BITS + 63) / 64;

const fn build_parity_matrix() -> [u64; PARITY_WORDS] {
    let mut matrix = [0u64; PARITY_WORDS];
    let mut row = 0;
    while row < PAYLOAD_BITS {
        let mut column = 0;
        let hex_bytes = PARITY_ROWS[row].as_bytes();
        let mut h = 0;
        while h < hex_bytes.len() {
            let value = hex_digit(hex_bytes[h]);
            let mut shift = 4;
            while shift > 0 {
                shift -= 1;
                if column >= PAYLOAD_BITS {
                    break;
                }
                if ((value >> shift) & 1) != 0 {
                    let index = row * PAYLOAD_BITS + column;
                    matrix[index / 64] |= 1u64 << (index % 64);
                }
                column += 1;
            }
            h += 1;
        }
        row += 1;
    }
    matrix
}

const PARITY_MATRIX: [u64; PARITY_WORDS] = build_parity_matrix();

/// Maps a six-bit JS8 alphabet character to its word value (0-63), or `0xFF` when
/// the character is not part of the alphabet.
#[inline]
pub const fn word_for(c: u8) -> u8 {
    WORD_TABLE[c as usize]
}

/// True when the generator parity matrix has a one at `(row, column)`.
#[inline]
pub const fn parity_bit(row: usize, column: usize) -> bool {
    let index = row * PAYLOAD_BITS + column;
    ((PARITY_MATRIX[index / 64] >> (index % 64)) & 1) != 0
}

/// CRC-12 used by the JS8 message layer: polynomial `0xC06` over the 11-byte
/// block (which already contains the twelve trailing zero bits), final XOR `42`.
pub fn crc12(data: &[u8]) -> u16 {
    let mut remainder: u16 = 0;
    for &byte in data {
        for bit in (0..8).rev() {
            let feedback = (remainder & 0x0800) != 0;
            remainder = ((remainder << 1) | u16::from((byte >> bit) & 1)) & 0x0FFF;
            if feedback {
                remainder ^= 0x0C06;
            }
        }
    }
    remainder ^ 42
}

pub fn crc_ok(payload: &[i8; PAYLOAD_BITS]) -> bool {
    let mut bytes = [0u8; 11];
    for (i, &bit) in payload.iter().enumerate() {
        if bit != 0 {
            bytes[i / 8] |= 1u8 << (7 - (i % 8));
        }
    }

    let received = ((u16::from(bytes[9] & 0x1F)) << 7) | (u16::from(bytes[10]) >> 1);

    bytes[9] &= 0xE0;
    bytes[10] = 0;

    received == crc12(&bytes)
}

/// Reconstructs the twelve-character frame text from a CRC-valid payload.
pub fn decode_message(payload: &[i8; PAYLOAD_BITS]) -> String {
    if !crc_ok(payload) {
        return String::new();
    }

    let alphabet = ALPHABET.as_bytes();
    let mut text = String::with_capacity(FRAME_CHARACTERS);

    for word in 0..FRAME_CHARACTERS {
        let mut value: u8 = 0;
        for bit in 0..6 {
            value = (value << 1) | u8::from(payload[word * 6 + bit] != 0);
        }
        text.push(alphabet[value as usize] as char);
    }

    text
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BpNearMiss {
    pub failed_checks: i32,
    pub bits: [i8; CODE_LENGTH],
}

impl Default for BpNearMiss {
    fn default() -> Self {
        Self {
            failed_checks: 88,
            bits: [0; CODE_LENGTH],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodeResult {
    pub hard_errors: i32,
    pub payload: [i8; PAYLOAD_BITS],
    pub codeword: [i8; CODE_LENGTH],
}

/// Sum-product belief propagation over the 174/87 LDPC code.
/// Returns `Some(DecodeResult)` when decoding converges to a zero syndrome,
/// or `None` when it does not converge (or is canceled).
pub fn belief_propagation(
    llr: &[f32; CODE_LENGTH],
    max_iterations: i32,
    early_abort: bool,
    near_miss: Option<&mut BpNearMiss>,
    control: Option<&DecodeControl>,
) -> Option<DecodeResult> {
    let mut bit_to_check = [[0.0f32; MAX_BIT_DEGREE]; CODE_LENGTH];
    let mut check_to_bit = [[0.0f32; MAX_CHECK_DEGREE]; PARITY_BITS];
    let mut check_tanh = [[0.0f32; MAX_CHECK_DEGREE]; PARITY_BITS];
    let mut posterior = [0.0f32; CODE_LENGTH];
    let mut codeword = [0i8; CODE_LENGTH];

    let mut near_miss = near_miss;
    let mut best = BpNearMiss {
        failed_checks: near_miss.as_ref().map_or(88, |nm| nm.failed_checks),
        bits: [0; CODE_LENGTH],
    };

    let mut stalled = 0;
    let mut previous_failures = 0;

    for iteration in 0..=max_iterations {
        if control.is_some_and(|c| !c.allow_optional()) {
            return None;
        }

        for bit in 0..CODE_LENGTH {
            let mut value = llr[bit];
            for k in 0..MAX_BIT_DEGREE {
                value += bit_to_check[bit][k];
            }
            posterior[bit] = value;
        }

        for bit in 0..CODE_LENGTH {
            codeword[bit] = if posterior[bit] > 0.0 { 1 } else { 0 };
        }

        let mut failed_checks = 0;
        for check in 0..PARITY_BITS {
            let node = &CHECK_NODES[check];
            let mut parity = 0i8;
            for j in 0..node.count {
                parity += codeword[node.bits[j]];
            }
            if (parity & 1) != 0 {
                failed_checks += 1;
            }
        }

        if failed_checks == 0 {
            if control.is_some_and(|c| !c.allow_optional()) {
                return None;
            }
            if let Some(nm) = near_miss.as_deref_mut() {
                if best.failed_checks < nm.failed_checks {
                    *nm = best;
                }
            }

            let mut payload = [0i8; PAYLOAD_BITS];
            payload.copy_from_slice(&codeword[PARITY_BITS..CODE_LENGTH]);

            let mut errors = 0;
            for bit in 0..CODE_LENGTH {
                let sign = f32::from(2 * codeword[bit] - 1);
                if sign * llr[bit] < 0.0 {
                    errors += 1;
                }
            }

            return Some(DecodeResult {
                hard_errors: errors,
                payload,
                codeword,
            });
        }

        if near_miss.is_some() && failed_checks < best.failed_checks {
            best = BpNearMiss {
                failed_checks,
                bits: codeword,
            };
        }

        if iteration > 0 {
            let delta = failed_checks - previous_failures;
            stalled = if delta < 0 { 0 } else { stalled + 1 };
            if early_abort && stalled >= 5 && iteration >= 10 && failed_checks > 15 {
                break;
            }
        }
        previous_failures = failed_checks;

        // Bit-to-check messages: posterior minus the incoming check message.
        for check in 0..PARITY_BITS {
            let node = &CHECK_NODES[check];
            for j in 0..node.count {
                let bit = node.bits[j];
                let mut message = posterior[bit];
                for k in 0..MAX_BIT_DEGREE {
                    if BIT_CHECKS[bit][k] == check {
                        message -= bit_to_check[bit][k];
                    }
                }
                check_to_bit[check][j] = message;
            }
        }

        for check in 0..PARITY_BITS {
            let node = &CHECK_NODES[check];
            for j in 0..node.count {
                check_tanh[check][j] = (-check_to_bit[check][j] / 2.0).tanh();
            }
        }

        // Check-to-bit messages: product of the other incoming tanh terms.
        const TANH_LIMIT: f32 = 1.0 - 1.0e-6;
        for bit in 0..CODE_LENGTH {
            for k in 0..MAX_BIT_DEGREE {
                let check = BIT_CHECKS[bit][k];
                let node = &CHECK_NODES[check];
                let mut product = 1.0f32;
                for j in 0..node.count {
                    if node.bits[j] != bit {
                        product *= check_tanh[check][j];
                    }
                }
                product = product.clamp(-TANH_LIMIT, TANH_LIMIT);
                bit_to_check[bit][k] = 2.0 * (-product).atanh();
            }
        }
    }

    if control.is_none_or(|c| c.allow_optional()) {
        if let Some(nm) = near_miss.as_deref_mut() {
            if best.failed_checks < nm.failed_checks {
                *nm = best;
            }
        }
    }

    None
}

const CODEWORD_WORDS: usize = (CODE_LENGTH + 63) / 64;

/// A 174-bit codeword row stored as three 64-bit words for fast XOR and sparse
/// set-bit iteration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct CodewordBits {
    word: [u64; CODEWORD_WORDS],
}

impl CodewordBits {
    #[inline]
    fn set(&mut self, k: usize) {
        self.word[k / 64] |= 1u64 << (k % 64);
    }

    #[inline]
    fn test(&self, k: usize) -> bool {
        ((self.word[k / 64] >> (k % 64)) & 1) != 0
    }

    #[inline]
    fn for_each_set<F: FnMut(usize)>(&self, mut visit: F) {
        for (w, &word_val) in self.word.iter().enumerate() {
            let mut bits = word_val;
            while bits != 0 {
                visit(w * 64 + (bits.trailing_zeros() as usize));
                bits &= bits - 1;
            }
        }
    }
}

impl BitXorAssign for CodewordBits {
    #[inline]
    fn bitxor_assign(&mut self, other: Self) {
        for w in 0..CODEWORD_WORDS {
            self.word[w] ^= other.word[w];
        }
    }
}
impl BitXor for CodewordBits {
    type Output = Self;
    #[inline]
    fn bitxor(mut self, rhs: Self) -> Self::Output {
        self ^= rhs;
        self
    }
}
fn generator_rows() -> &'static [CodewordBits; PAYLOAD_BITS] {
    static GEN: OnceLock<[CodewordBits; PAYLOAD_BITS]> = OnceLock::new();
    GEN.get_or_init(|| {
        let mut rows = [CodewordBits::default(); PAYLOAD_BITS];
        for r in 0..PAYLOAD_BITS {
            for p in 0..PAYLOAD_BITS {
                if parity_bit(p, r) {
                    rows[r].set(p);
                }
            }
            rows[r].set(PAYLOAD_BITS + r);
        }
        rows
    })
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OsdResult {
    pub hard_errors: i32,
    pub payload: [i8; PAYLOAD_BITS],
    pub codeword: [i8; CODE_LENGTH],
    pub discrepancy: f32,
    pub runner_up: f32,
}
/// Ordered statistics decoding of the 174/87 code with up to order (0 to 2)
/// flipped reliable bits (plus Wu & Hadjicostis 3- and 4-flip search when
/// filtered && order == 2).
pub fn ordered_statistics_decode(
    llr: &[f32; CODE_LENGTH],
    order: i32,
    filtered: bool,
    order_by: Option<&[f32; CODE_LENGTH]>,
    control: Option<&DecodeControl>,
) -> Option<OsdResult> {
    let allowed = || control.is_none_or(|c| c.allow_optional());
    if !allowed() {
        return None;
    }
    let reliability = order_by.unwrap_or(llr);
    let mut by_reliability: [usize; CODE_LENGTH] = std::array::from_fn(|i| i);
    by_reliability.sort_by(|&a, &b| {
        reliability[b]
            .abs()
            .partial_cmp(&reliability[a].abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut hard = CodewordBits::default();
    let mut received = CodewordBits::default();
    for k in 0..CODE_LENGTH {
        if reliability[k] > 0.0 {
            hard.set(k);
        }
        if llr[k] > 0.0 {
            received.set(k);
        }
    }
    // Gauss-Jordan elimination, taking pivot positions in reliability order.
    let mut rows = *generator_rows();
    let mut pivot = [0usize; PAYLOAD_BITS];
    let mut rank = 0;
    for &column in &by_reliability {
        if rank == PAYLOAD_BITS {
            break;
        }
        let mut found = rank;
        while found < PAYLOAD_BITS && !rows[found].test(column) {
            found += 1;
        }
        if found == PAYLOAD_BITS {
            continue;
        }
        rows.swap(rank, found);
        let pivot_row = rows[rank];
        for r in 0..PAYLOAD_BITS {
            if r != rank && rows[r].test(column) {
                rows[r] ^= pivot_row;
            }
        }
        pivot[rank] = column;
        rank += 1;
    }
    if rank != PAYLOAD_BITS {
        return None;
    }
    // Order 0: re-encode the hard decisions on the pivot positions.
    let mut base = CodewordBits::default();
    for r in 0..PAYLOAD_BITS {
        if hard.test(pivot[r]) {
            base ^= rows[r];
        }
    }
    let cost = |candidate: CodewordBits| -> f32 {
        let mut total = 0.0f32;
        (candidate ^ received).for_each_set(|k| {
            total += llr[k].abs();
        });
        total
    };
    let mut best = base;
    let mut best_cost = cost(base);
    let mut second_cost = f32::MAX;
    let mut consider = |candidate: CodewordBits, c: f32| {
        if candidate == best {
            return;
        }
        if c < best_cost {
            second_cost = best_cost;
            best_cost = c;
            best = candidate;
        } else if c < second_cost {
            second_cost = c;
        }
    };
    if order >= 1 {
        for a in 0..PAYLOAD_BITS {
            if !allowed() {
                return None;
            }
            let one = base ^ rows[a];
            let c1 = cost(one);
            consider(one, c1);
            if order < 2 {
                continue;
            }
            for b in (a + 1)..PAYLOAD_BITS {
                let two = one ^ rows[b];
                let c2 = cost(two);
                consider(two, c2);
            }
        }
    }
    // Wu & Hadjicostis preprocessing rules for order 3 and order 4.
    if filtered && order == 2 {
        const T: usize = 43;
        const THETA: u32 = 10;
        const TAU: usize = 16;
        let mut is_pivot = CodewordBits::default();
        for &p in &pivot {
            is_pivot.set(p);
        }
        let mut reliable = [0usize; T];
        let mut found = 0;
        for &position in &by_reliability {
            if found == T {
                break;
            }
            if !is_pivot.test(position) {
                reliable[found] = position;
                found += 1;
            }
        }
        let pack = |row: CodewordBits| -> u64 {
            let mut packed = 0u64;
            for (i, &pos) in reliable.iter().enumerate() {
                if row.test(pos) {
                    packed |= 1u64 << i;
                }
            }
            packed
        };
        let mut packed_row = [0u64; PAYLOAD_BITS];
        for r in 0..PAYLOAD_BITS {
            packed_row[r] = pack(rows[r]);
        }
        let packed_mismatch = pack(base ^ hard);
        // Order 3, rule 1
        for a in 0..PAYLOAD_BITS {
            if !allowed() {
                return None;
            }
            for b in (a + 1)..PAYLOAD_BITS {
                let ab = packed_mismatch ^ packed_row[a] ^ packed_row[b];
                for c in (b + 1)..PAYLOAD_BITS {
                    if (ab ^ packed_row[c]).count_ones() > THETA - 3 {
                        continue;
                    }
                    let three = base ^ rows[a] ^ rows[b] ^ rows[c];
                    consider(three, cost(three));
                }
            }
        }
        // Order 4, rule 2 (skipped when ordered by refined reliabilities)
        if order_by.is_none() {
            const TAU_MASK: u32 = (1u32 << TAU) - 1;
            let mut bucket_start = vec![0u32; (1usize << TAU) + 1];
            let pairs = PAYLOAD_BITS * (PAYLOAD_BITS - 1) / 2;
            let mut pair_key = Vec::with_capacity(pairs);
            for c in 0..PAYLOAD_BITS {
                for e in (c + 1)..PAYLOAD_BITS {
                    let key = ((packed_row[c] ^ packed_row[e]) as u32) & TAU_MASK;
                    pair_key.push(key);
                    bucket_start[(key + 1) as usize] += 1;
                }
            }
            for k in 1..bucket_start.len() {
                bucket_start[k] += bucket_start[k - 1];
            }
            let mut pair_c = vec![0u16; pairs];
            let mut pair_e = vec![0u16; pairs];
            let mut fill = bucket_start[..bucket_start.len() - 1].to_vec();
            let mut index = 0;
            for c in 0..PAYLOAD_BITS {
                for e in (c + 1)..PAYLOAD_BITS {
                    let slot = fill[pair_key[index] as usize] as usize;
                    fill[pair_key[index] as usize] += 1;
                    index += 1;
                    pair_c[slot] = c as u16;
                    pair_e[slot] = e as u16;
                }
            }
            for a in 0..PAYLOAD_BITS {
                if !allowed() {
                    return None;
                }
                for b in (a + 1)..PAYLOAD_BITS {
                    let ab = ((packed_mismatch ^ packed_row[a] ^ packed_row[b]) as u32) & TAU_MASK;
                    for flip in -1..(TAU as i32) {
                        let key = if flip < 0 {
                            ab
                        } else {
                            ab ^ (1u32 << (flip as u32))
                        };
                        let start = bucket_start[key as usize] as usize;
                        let end = bucket_start[(key + 1) as usize] as usize;
                        for s in start..end {
                            let c_idx = pair_c[s] as usize;
                            if c_idx <= b {
                                continue;
                            }
                            let e_idx = pair_e[s] as usize;
                            let four = base ^ rows[a] ^ rows[b] ^ rows[c_idx] ^ rows[e_idx];
                            consider(four, cost(four));
                        }
                    }
                }
            }
        }
    }
    if !allowed() {
        return None;
    }
    let mut codeword = [0i8; CODE_LENGTH];
    let mut errors = 0;
    for k in 0..CODE_LENGTH {
        let bit_val = best.test(k);
        codeword[k] = i8::from(bit_val);
        if bit_val != received.test(k) {
            errors += 1;
        }
    }
    let mut payload = [0i8; PAYLOAD_BITS];
    payload.copy_from_slice(&codeword[PARITY_BITS..CODE_LENGTH]);
    Some(OsdResult {
        hard_errors: errors,
        payload,
        codeword,
        discrepancy: best_cost,
        runner_up: second_cost,
    })
}
/// Damped belief propagation rounds giving updated bit reliabilities in refined.
pub fn refine_reliabilities(
    llr: &[f32; CODE_LENGTH],
    rounds: i32,
    feedback: f32,
    refined: &mut [f32; CODE_LENGTH],
) {
    let mut incoming = [[0.0f32; MAX_BIT_DEGREE]; CODE_LENGTH];
    let mut check_tanh = [[0.0f32; MAX_CHECK_DEGREE]; PARITY_BITS];
    const TANH_LIMIT: f32 = 1.0 - 1.0e-6;
    for _round in 0..rounds {
        for check in 0..PARITY_BITS {
            let node = &CHECK_NODES[check];
            for j in 0..node.count {
                let bit = node.bits[j];
                let mut others = 0.0f32;
                for k in 0..MAX_BIT_DEGREE {
                    if BIT_CHECKS[bit][k] != check {
                        others += incoming[bit][k];
                    }
                }
                check_tanh[check][j] = (-(llr[bit] + feedback * others) / 2.0).tanh();
            }
        }
        for bit in 0..CODE_LENGTH {
            for k in 0..MAX_BIT_DEGREE {
                let check = BIT_CHECKS[bit][k];
                let node = &CHECK_NODES[check];
                let mut product = 1.0f32;
                for j in 0..node.count {
                    if node.bits[j] != bit {
                        product *= check_tanh[check][j];
                    }
                }
                product = product.clamp(-TANH_LIMIT, TANH_LIMIT);
                incoming[bit][k] = 2.0 * (-product).atanh();
            }
        }
    }
    for bit in 0..CODE_LENGTH {
        let sum: f32 = incoming[bit].iter().sum();
        refined[bit] = llr[bit] + feedback * sum;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn encode_payload(payload: &[i8; PAYLOAD_BITS]) -> [i8; CODE_LENGTH] {
        let mut codeword = [0i8; CODE_LENGTH];
        for p in 0..PARITY_BITS {
            let mut parity = 0i8;
            for r in 0..PAYLOAD_BITS {
                if parity_bit(p, r) && payload[r] != 0 {
                    parity ^= 1;
                }
            }
            codeword[p] = parity;
        }
        codeword[PARITY_BITS..CODE_LENGTH].copy_from_slice(payload);
        codeword
    }
    fn make_valid_payload(msg: &str) -> [i8; PAYLOAD_BITS] {
        let mut payload = [0i8; PAYLOAD_BITS];
        for (w, ch) in msg.bytes().take(FRAME_CHARACTERS).enumerate() {
            let val = word_for(ch);
            assert_ne!(val, INVALID_WORD);
            for b in 0..6 {
                payload[w * 6 + b] = ((val >> (5 - b)) & 1) as i8;
            }
        }
        // Compute CRC-12 over 11-byte packed block (first 75 bits + 12 zero bits)
        let mut bytes = [0u8; 11];
        for (i, &bit) in payload.iter().enumerate() {
            if bit != 0 {
                bytes[i / 8] |= 1u8 << (7 - (i % 8));
            }
        }
        let crc = crc12(&bytes);
        for b in 0..12 {
            payload[75 + b] = ((crc >> (11 - b)) & 1) as i8;
        }
        payload
    }
    #[test]
    fn encode_crc_bp_and_osd_roundtrip() {
        let payload = make_valid_payload("CQ+DX+K1JT++");
        assert!(crc_ok(&payload));
        assert_eq!(decode_message(&payload), "CQ+DX+K1JT++");
        let codeword = encode_payload(&payload);
        let mut llr: [f32; CODE_LENGTH] =
            std::array::from_fn(|i| if codeword[i] != 0 { 4.0 } else { -4.0 });
        // Inject 6 bit flips to exercise belief propagation error correction
        for flip in (0..40).step_by(10) {
            llr[flip] = if codeword[flip] != 0 { -2.0 } else { 2.0 };
        }
        let bp = belief_propagation(&llr, 60, true, None, None).expect("BP should converge");
        assert_eq!(bp.hard_errors, 4);
        assert_eq!(decode_message(&bp.payload), "CQ+DX+K1JT++");
        let osd = ordered_statistics_decode(&llr, 1, false, None, None).expect("OSD should decode");
        assert_eq!(osd.hard_errors, 4);
        assert_eq!(decode_message(&osd.payload), "CQ+DX+K1JT++");
    }
}
