//! Port of: `include/js8core/protocol/varicode.hpp` + `varicode_internal.hpp` + `varicode_support.cpp`
//! JS8 Varicode character encoding, CRC-12 checksums, callsign/grid packing, and multi-frame segmentation.

pub mod bits;
pub mod callsign;
pub mod commands;
pub(crate) mod detail;
pub use detail::{mwatts_to_dbm, trim_right, try_unpack72bits};
pub mod frames;
pub mod policy;
pub mod tables;

use std::collections::{HashMap, HashSet};

/// Extra information returned from `build_message_frames`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MessageInfo {
    pub dir_to: String,
    pub dir_cmd: String,
    pub dir_num: String,
}

/// Huffman lookup table mapping token strings to binary bitstrings (e.g. `"0110"`).
pub type HuffTable = HashMap<String, String>;

/// Encoded Huffman chunks: `(character_count, bits)`.
pub type HuffEncoded = Vec<(usize, Vec<bool>)>;

/// Unpacked 72-bit value plus remainder byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Unpacked72 {
    pub value: u64,
    pub rem: u8,
}

/// Unpacked 22-bit alphanumeric value plus flag bit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnpackedAlpha22 {
    pub text: String,
    pub is_flag: bool,
}

/// Unpacked callsign plus portable (`/P`, `/R`, etc.) indicator.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnpackedCallsign {
    pub callsign: String,
    pub portable: bool,
}

/// Packed command byte plus whether a numeric argument was packed into it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PackedCmd {
    pub value: u8,
    pub packed_num: bool,
}

/// Unpacked command byte plus extracted numeric argument.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnpackedCmd {
    pub cmd: u8,
    pub num: u8,
}

/// Packed frame string plus the number of input characters consumed (`n`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackedMessage {
    pub frame: String,
    pub consumed: usize,
}

/// Unpacked heartbeat frame fields.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnpackedHeartbeat {
    pub parts: Vec<String>,
    pub msg_type: u8,
    pub is_alt: bool,
    pub bits3: u8,
}

/// Unpacked compound message/frame fields.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnpackedCompound {
    pub parts: Vec<String>,
    pub msg_type: u8,
    pub num: u16,
    pub bits3: u8,
}

/// Packed directed message plus parsed routing metadata.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackedDirected {
    pub frame: String,
    pub to: String,
    pub to_compound: bool,
    pub cmd: String,
    pub num: String,
    pub consumed: usize,
}

/// Unpacked directed message fields.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnpackedDirected {
    pub parts: Vec<String>,
    pub msg_type: u8,
}

/// Single frame entry `(frame_text, frame_type_flags)` returned by `build_message_frames`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MessageFrame {
    pub text: String,
    pub flags: i32,
}

/// Re-exports matching the flat `js8core::protocol::varicode::*` C++ namespace
/// once you populate each submodule:
pub use bits::{
    bits_list_to_bits, bits_to_int, bits_to_int_slice, bits_to_str, bytes_to_bits, checksum16,
    checksum16_valid, checksum32, checksum32_valid, escape, huff_decode, huff_encode,
    huff_valid_chars, int_to_bits, pack5bits, pack6bits, pack16bits, pack32bits, pack64bits,
    pack72bits, str_to_bits, unescape, unpack5bits, unpack6bits, unpack16bits, unpack32bits,
    unpack64bits, unpack72bits,
};
pub use callsign::{
    deg2grid, grid2deg, pack_alphanumeric22, pack_alphanumeric50, pack_callsign, pack_grid,
    unpack_alphanumeric22, unpack_alphanumeric50, unpack_callsign, unpack_grid,
};
pub use commands::{
    is_command_allowed, is_command_autoreply, is_command_buffered, is_command_checksummed,
    is_compound_callsign, is_group_allowed, is_snr_command, is_valid_callsign, pack_cmd, pack_num,
    pack_pwr, unpack_cmd, validate_callsign,
};
pub use frames::{
    BuiltFrames, build_message_frames, pack_compound_frame, pack_compound_message,
    pack_data_message, pack_directed_message, pack_fast_data_message, pack_heartbeat_message,
    unpack_compound_frame, unpack_compound_message, unpack_data_message, unpack_directed_message,
    unpack_fast_data_message, unpack_heartbeat_message,
};
pub use tables::default_huff_table;

// Basic string utilities (implemented directly here or in support)
pub fn rstrip(text: &str) -> &str {
    text.trim_end()
}

pub fn lstrip(text: &str) -> &str {
    text.trim_start()
}

/// Returns the set of valid characters/tokens in a Huffman table.
pub fn valid_chars_from_table(table: &HuffTable) -> HashSet<String> {
    table.keys().cloned().collect()
}
