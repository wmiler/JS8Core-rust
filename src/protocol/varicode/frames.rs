//! Port of: `src/protocol/varicode_frames.cpp`

use crate::protocol::jsc;
use crate::protocol::varicode::bits::{
    bits_to_int_slice, int_to_bits, pack72bits, try_unpack72bits,
};
use crate::protocol::varicode::callsign::{pack_grid, unpack_grid};
use crate::protocol::varicode::commands::{is_command_allowed, pack_cmd};
use crate::protocol::varicode::detail::{
    pack_num_qtstyle, parse_compound, parse_heartbeat, trim_left, upper,
};
use crate::protocol::varicode::tables::{
    CQ_TYPES, DIRECTED_COMMANDS, FrameType, HEARTBEAT_TYPES, MAX_GRID, USER_GRID_START,
    default_huff_table,
};
use crate::protocol::varicode::{
    PackedMessage, UnpackedCompound, UnpackedHeartbeat, huff_encode, huff_valid_chars,
};

const FRAME_BITS: usize = 72;

pub(crate) fn pack_huffman_frame(text: &str) -> Option<PackedMessage> {
    let table = default_huff_table();
    let valid = huff_valid_chars(&table);

    for ch in text.chars() {
        let upper_ch = ch.to_ascii_uppercase().to_string();
        if !valid.contains(&upper_ch) {
            return None;
        }
    }

    let mut bits = vec![true, false];
    let mut chars_used = 0;

    for (len, entry_bits) in huff_encode(&table, text) {
        if bits.len() + entry_bits.len() >= FRAME_BITS {
            break;
        }
        bits.extend(entry_bits);
        chars_used += len;
    }

    let padding = FRAME_BITS - bits.len();
    for i in 0..padding {
        bits.push(i != 0);
    }

    let value = bits_to_int_slice(&bits, 0, 64);
    let rem = bits_to_int_slice(&bits, 64, 8) as u8;

    Some(PackedMessage {
        frame: pack72bits(value, rem),
        consumed: chars_used,
    })
}

pub(crate) fn pack_jsc_frame(text: &str) -> PackedMessage {
    let upper_text = upper(text);

    let mut bits = vec![true, true];
    let mut chars_used = 0;

    for pair in jsc::compress(&upper_text) {
        if bits.len() + pair.bits.len() < FRAME_BITS {
            bits.extend(pair.bits);
            chars_used += pair.size as usize;
        } else {
            break;
        }
    }

    let padding = FRAME_BITS - bits.len();
    for i in 0..padding {
        bits.push(i != 0);
    }

    let value = bits_to_int_slice(&bits, 0, 64);
    let rem = bits_to_int_slice(&bits, 64, 8) as u8;

    PackedMessage {
        frame: pack72bits(value, rem),
        consumed: chars_used,
    }
}

pub(crate) fn unpack_72_to_bits(text: &str) -> Option<Vec<bool>> {
    let unpacked = try_unpack72bits(text)?;
    let mut bits = int_to_bits(unpacked.value, 64);
    bits.extend(int_to_bits(u64::from(unpacked.rem), 8));
    Some(bits)
}

pub(crate) fn strip_padding(bits: &mut Vec<bool>) {
    if let Some(last_zero) = bits.iter().rposition(|&b| !b) {
        bits.truncate(last_zero);
    }
}

pub(crate) fn snr_number_end(text: &str, mut pos: usize) -> usize {
    let bytes = text.as_bytes();
    let begin = pos;

    if pos < bytes.len() && bytes[pos].is_ascii_whitespace() {
        pos += 1;
    }
    if pos < bytes.len() && (bytes[pos] == b'+' || bytes[pos] == b'-') {
        pos += 1;
    }

    if pos + 1 < bytes.len() && bytes[pos + 1].is_ascii_digit() {
        let first = bytes[pos];
        let second = bytes[pos + 1];
        if (first == b'3' && (second == b'0' || second == b'1')) || (b'0'..=b'2').contains(&first) {
            return pos + 2;
        }
    }

    if pos < bytes.len() && bytes[pos].is_ascii_digit() {
        return pos + 1;
    }

    begin
}

pub fn pack_heartbeat_message(text: &str, callsign: &str) -> Option<PackedMessage> {
    let parsed = parse_heartbeat(text)?;
    if callsign.is_empty() {
        return None;
    }

    let alt = parsed.msg_type.starts_with("CQ");
    let mut extra = if parsed.grid.is_empty() {
        MAX_GRID
    } else {
        pack_grid(&parsed.grid)
    };

    let types = if alt { &CQ_TYPES } else { &HEARTBEAT_TYPES };
    let number = types
        .iter()
        .find(|&&(_, label)| label == parsed.msg_type)
        .map_or(0, |&(num, _)| num);

    if alt {
        extra |= 1 << 15;
    }

    let frame = pack_compound_frame(callsign, FrameType::Heartbeat as u8, extra, number)?;
    Some(PackedMessage {
        frame,
        consumed: text.len(),
    })
}

pub fn unpack_heartbeat_message(text: &str) -> Option<UnpackedHeartbeat> {
    let mut unpacked = unpack_compound_frame(text)?;
    if unpacked.parts.is_empty() || unpacked.msg_type != FrameType::Heartbeat as u8 {
        return None;
    }

    let is_alt = (unpacked.num & (1 << 15)) != 0;
    let grid = unpack_grid(unpacked.num & ((1 << 15) - 1));
    unpacked.parts.push(grid);

    Some(UnpackedHeartbeat {
        parts: unpacked.parts,
        msg_type: unpacked.msg_type,
        is_alt,
        bits3: unpacked.bits3,
    })
}

pub fn pack_compound_message(text: &str) -> Option<PackedMessage> {
    let parsed = parse_compound(text)?;
    if parsed.callsign.is_empty() {
        return None;
    }

    let valid_grid = !parsed.grid.is_empty();
    let mut command_value = 0;
    let mut valid_command = false;

    for entry in DIRECTED_COMMANDS {
        if entry.key == parsed.command {
            command_value = entry.value;
            valid_command = is_command_allowed(&parsed.command);
            break;
        }
    }

    let mut msg_type = FrameType::Compound as u8;
    let mut extra = MAX_GRID;

    if valid_command {
        let number = pack_num_qtstyle(trim_left(&parsed.number)).unwrap_or(0);
        let packed_cmd = pack_cmd(command_value as u8, number);
        extra = USER_GRID_START + u16::from(packed_cmd.value);
        msg_type = FrameType::CompoundDirected as u8;
    } else if valid_grid {
        extra = pack_grid(&parsed.grid);
    }

    let frame = pack_compound_frame(&parsed.callsign, msg_type, extra, 0)?;
    Some(PackedMessage {
        frame,
        consumed: text.len(),
    })
}

use crate::protocol::varicode::bits::bits_to_int;
use crate::protocol::varicode::callsign::{
    pack_alphanumeric50, pack_callsign, unpack_alphanumeric50, unpack_callsign,
};
use crate::protocol::varicode::commands::{
    is_compound_callsign, is_snr_command, unpack_cmd, validate_callsign,
};
use crate::protocol::varicode::detail::{format_snr, parse_directed};
use crate::protocol::varicode::tables::BASE_GRID_COUNT;
use crate::protocol::varicode::{PackedDirected, UnpackedDirected};

pub fn unpack_compound_message(text: &str) -> Option<UnpackedCompound> {
    let mut unpacked = unpack_compound_frame(text)?;
    if unpacked.parts.is_empty()
        || (unpacked.msg_type != FrameType::Compound as u8
            && unpacked.msg_type != FrameType::CompoundDirected as u8)
    {
        return None;
    }

    let extra = unpacked.num;
    if extra <= BASE_GRID_COUNT {
        unpacked.parts.push(format!(" {}", unpack_grid(extra)));
    } else if (USER_GRID_START..MAX_GRID).contains(&extra) {
        let cmd_unpacked = unpack_cmd((extra - USER_GRID_START) as u8);
        for entry in DIRECTED_COMMANDS {
            if entry.value != i32::from(cmd_unpacked.cmd) {
                continue;
            }
            unpacked.parts.push(entry.key.to_string());
            if is_snr_command(entry.key) {
                unpacked
                    .parts
                    .push(format_snr(i32::from(cmd_unpacked.num) - 31));
            }
            break;
        }
    }

    Some(unpacked)
}

pub fn pack_compound_frame(callsign: &str, msg_type: u8, num: u16, bits3: u8) -> Option<String> {
    if msg_type == FrameType::Data as u8 || msg_type == FrameType::Directed as u8 {
        return None;
    }

    let packed_callsign = pack_alphanumeric50(callsign);
    if packed_callsign == 0 {
        return None;
    }

    let packed_11 = (num & (0x7FF << 5)) >> 5;
    let packed_5 = (num & 0x1F) as u8;
    let packed_8 = (packed_5 << 3) | bits3;

    let mut bits = int_to_bits(u64::from(msg_type), 3);
    bits.extend(int_to_bits(packed_callsign, 50));
    bits.extend(int_to_bits(u64::from(packed_11), 11));

    Some(pack72bits(bits_to_int(&bits), packed_8))
}

pub fn unpack_compound_frame(text: &str) -> Option<UnpackedCompound> {
    if text.len() < 12 || text.contains(' ') {
        return None;
    }

    let unpacked72 = try_unpack72bits(text)?;
    let bits = int_to_bits(unpacked72.value, 64);

    let packed_5 = unpacked72.rem >> 3;
    let packed_3 = unpacked72.rem & ((1 << 3) - 1);
    let flag = bits_to_int_slice(&bits, 0, 3) as u8;

    if flag != FrameType::Heartbeat as u8
        && flag != FrameType::Compound as u8
        && flag != FrameType::CompoundDirected as u8
    {
        return None;
    }

    let packed_callsign = bits_to_int_slice(&bits, 3, 50);
    let packed_11 = bits_to_int_slice(&bits, 53, 11) as u16;

    let callsign = unpack_alphanumeric50(packed_callsign);
    let num = (packed_11 << 5) | u16::from(packed_5);

    Some(UnpackedCompound {
        parts: vec![callsign, String::new()],
        msg_type: flag,
        num,
        bits3: packed_3,
    })
}

pub fn pack_directed_message(text: &str, mycall: &str) -> Option<PackedDirected> {
    let parsed = parse_directed(text)?;

    let from = if is_compound_callsign(mycall) {
        "<....>"
    } else {
        mycall
    };
    let (packed_from, portable_from) = pack_callsign(from);

    let to = parsed.callsign;
    let command = parsed.command;
    if command.is_empty() {
        return None;
    }

    let mut consumed = parsed.command_end;
    let mut number = String::new();
    if command.ends_with("SNR") {
        let end = snr_number_end(text, consumed);
        if end != consumed {
            number = text[consumed..end].to_string();
            consumed = end;
        }
    }

    if to == mycall {
        return None;
    }
    let to_compound = validate_callsign(&to)?;

    let packed_to_name = if to_compound { "<....>" } else { &to };

    if !is_command_allowed(&command) && !is_command_allowed(trim_left(&command)) {
        return None;
    }

    let (packed_to, portable_to) = pack_callsign(packed_to_name);
    if packed_from == 0 || packed_to == 0 {
        return None;
    }

    let mut packed_command = 0u8;
    let spaced_command = format!(" {command}");
    for entry in DIRECTED_COMMANDS {
        if entry.key == command || entry.key == spaced_command {
            packed_command = entry.value as u8;
            break;
        }
    }

    let num_opt = pack_num_qtstyle(trim_left(&number));
    let packed_number = num_opt.unwrap_or(0);
    let out_num = if num_opt.is_some() {
        number
    } else {
        String::new()
    };

    let flag = FrameType::Directed as u8;
    let extra = (u8::from(portable_from) << 7) | (u8::from(portable_to) << 6) | packed_number;

    let mut bits = int_to_bits(u64::from(flag), 3);
    bits.extend(int_to_bits(u64::from(packed_from), 28));
    bits.extend(int_to_bits(u64::from(packed_to), 28));
    bits.extend(int_to_bits(u64::from(packed_command % 32), 5));

    Some(PackedDirected {
        frame: pack72bits(bits_to_int(&bits), extra),
        to,
        to_compound,
        cmd: command,
        num: out_num,
        consumed,
    })
}
use crate::protocol::varicode::bits::{checksum16, checksum32};
use crate::protocol::varicode::commands::{
    is_command_buffered, is_command_checksummed, is_valid_callsign,
};
use crate::protocol::varicode::{MessageFrame, MessageInfo};

/// A single encoded 12-character JS8 transmission frame and its 3-bit control flag field.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct BuiltFrames {
    /// 12-character JS8 alphabet payload ready for [`crate::decoder::legacy_decoder::legacy_encode`].
    pub frames: Vec<MessageFrame>,
    /// 3-bit frame flag bitmask (`1` = first frame, `2` = last frame, `4` = raw data).
    pub info: MessageInfo,
}

/// Fragments a free-text or directed message into a sequence of [`BuiltFrames`] packets.
#[allow(clippy::too_many_arguments)]
pub fn build_message_frames(
    mycall: &str,
    mygrid: &str,
    selected_call: &str,
    text: &str,
    mut force_identify: bool,
    force_data: bool,
    submode: i32,
) -> BuiltFrames {
    let compound_caller = is_compound_callsign(mycall);
    let mut line = text.to_string();
    let mut line_frames: Vec<MessageFrame> = Vec::new();
    let mut info = MessageInfo::default();
    let mut has_directed = false;
    let mut has_data = force_data;

    // Forced data carries an exact payload; automatic identification would change it.
    if force_data {
        force_identify = false;
    }

    let own_colon = format!("{mycall}:");
    let own_space = format!("{mycall} ");
    if line.starts_with(&own_colon) || line.starts_with(&own_space) {
        line = trim_left(&line[mycall.len() + 1..]).to_string();
    }

    if !selected_call.is_empty()
        && !line.starts_with(selected_call)
        && !line.starts_with('`')
        && !force_data
    {
        let starts_base =
            line.starts_with("@ALLCALL") || line.starts_with("CQ") || line.starts_with("HB");
        let first_token = line.split([' ', ':']).next().unwrap_or("");
        let starts_callsign = is_valid_callsign(first_token) && first_token.len() > 3;

        if !starts_base && !starts_callsign {
            let joiner = if line.starts_with(' ') { "" } else { " " };
            line = format!("{selected_call}{joiner}{line}");
        }
    }

    while !line.is_empty() {
        let mut frame = String::new();
        let mut use_beacon = false;
        let mut use_compound = false;
        let mut use_directed = false;
        let mut use_data = false;

        let beacon_res = pack_heartbeat_message(&line, mycall);
        let beacon_length = beacon_res.as_ref().map_or(0, |b| b.consumed);

        let compound_res = pack_compound_message(&line);
        let compound_length = compound_res.as_ref().map_or(0, |c| c.consumed);

        let directed_res = pack_directed_message(&line, mycall);
        let directed_length = directed_res.as_ref().map_or(0, |d| d.consumed);
        let directed_to = directed_res
            .as_ref()
            .map_or_else(String::new, |d| d.to.clone());

        if force_identify
            && line_frames.is_empty()
            && selected_call.is_empty()
            && directed_to.is_empty()
            && beacon_length == 0
            && compound_length == 0
            && !line.contains(mycall)
        {
            line = format!("{mycall}: {line}");
        }

        let fast_data = submode != 0;
        let data_res = if fast_data {
            pack_fast_data_message(&line)
        } else {
            pack_data_message(&line)
        };
        let data_length = data_res.as_ref().map_or(0, |d| d.consumed);

        if !has_directed && !has_data && beacon_length > 0 {
            use_beacon = true;
            frame = beacon_res.unwrap().frame;
        } else if !has_directed && !has_data && directed_length > 0 {
            use_directed = true;
            has_directed = true;
            frame = directed_res.as_ref().unwrap().frame.clone();
        } else if !has_directed && !has_data && compound_length > 0 {
            use_compound = true;
            frame = compound_res.unwrap().frame;
        } else if data_length > 0 {
            use_data = true;
            has_data = true;
            frame = data_res.unwrap().frame;
        }

        if use_beacon {
            line_frames.push(MessageFrame {
                text: frame.clone(),
                flags: 0,
            });
            line = line[beacon_length..].to_string();
        }
        if use_compound {
            line_frames.push(MessageFrame {
                text: frame.clone(),
                flags: 0,
            });
            line = line[compound_length..].to_string();
        }
        if use_directed {
            let dir = directed_res.unwrap();
            let mut use_standard_frame = true;

            if compound_caller || dir.to_compound {
                let identity = format!("`{mycall} {mygrid}");
                if let Some(id_frame) = pack_compound_message(&identity) {
                    if !id_frame.frame.is_empty() {
                        line_frames.push(MessageFrame {
                            text: id_frame.frame,
                            flags: 0,
                        });
                    }
                }
            }

            if compound_caller || dir.to_compound {
                let compound_msg = format!("`{}{}{}", dir.to, dir.cmd, dir.num);
                if let Some(comp_dir) = pack_compound_message(&compound_msg) {
                    if !comp_dir.frame.is_empty() {
                        line_frames.push(MessageFrame {
                            text: comp_dir.frame,
                            flags: 0,
                        });
                        use_standard_frame = false;
                    }
                }
            }

            if use_standard_frame {
                line_frames.push(MessageFrame {
                    text: frame.clone(),
                    flags: 0,
                });
            }

            line = line[directed_length..].to_string();

            let buffered = is_command_buffered(&dir.cmd)
                || (dir.cmd.contains(' ') && is_command_allowed(&dir.cmd));
            if buffered && !line.is_empty() {
                line = trim_left(&line).to_string();
                let skip_aprs_checksum =
                    upper(&dir.to) == "@APRSIS" && (dir.cmd == " MSG" || dir.cmd == " MSG TO:");
                let checksum_size = if skip_aprs_checksum {
                    0
                } else {
                    is_command_checksummed(&dir.cmd)
                };

                if checksum_size == 32 {
                    let csum = checksum32(&line);
                    line = format!("{line} {csum}");
                } else if checksum_size == 16 {
                    let csum = checksum16(&line);
                    line = format!("{line} {csum}");
                }
            }

            info.dir_cmd = dir.cmd;
            info.dir_to = dir.to;
            info.dir_num = dir.num;
        }
        if use_data {
            line_frames.push(MessageFrame {
                text: frame,
                flags: if fast_data { 4 } else { 0 },
            });
            line = line[data_length..].to_string();
        }

        if !use_beacon && !use_compound && !use_directed && !use_data {
            return BuiltFrames::default();
        }
    }

    if let Some(first) = line_frames.first_mut() {
        first.flags |= 1;
    }
    if let Some(last) = line_frames.last_mut() {
        last.flags |= 2;
    }

    BuiltFrames {
        frames: line_frames,
        info,
    }
}
use crate::protocol::varicode::huff_decode;

pub fn unpack_directed_message(text: &str) -> Option<UnpackedDirected> {
    if text.len() < 12 || text.contains(' ') {
        return None;
    }

    let unpacked72 = try_unpack72bits(text)?;
    let bits = int_to_bits(unpacked72.value, 64);

    let flag = bits_to_int_slice(&bits, 0, 3) as u8;
    if flag != FrameType::Directed as u8 {
        return None;
    }

    let packed_from = bits_to_int_slice(&bits, 3, 28) as u32;
    let packed_to = bits_to_int_slice(&bits, 31, 28) as u32;
    let packed_command = bits_to_int_slice(&bits, 59, 5) as u8;

    let mut extra = unpacked72.rem;
    let portable_from = ((extra >> 7) & 1) == 1;
    let portable_to = ((extra >> 6) & 1) == 1;
    extra %= 64;

    let from = unpack_callsign(packed_from, portable_from);
    let to = unpack_callsign(packed_to, portable_to);

    let mut command = String::new();
    for entry in DIRECTED_COMMANDS {
        if entry.value == i32::from(packed_command % 32) {
            command = entry.key.to_string();
            break;
        }
    }

    let mut out = Vec::new();
    if !from.is_empty() {
        out.push(from);
    }
    if !to.is_empty() {
        out.push(to);
    }
    if !command.is_empty() {
        out.push(command.clone());
    }

    if extra != 0 {
        if !command.is_empty() && is_snr_command(&command) {
            out.push(format_snr(i32::from(extra) - 31));
        } else {
            out.push((i32::from(extra) - 31).to_string());
        }
    }

    Some(UnpackedDirected {
        parts: out,
        msg_type: flag,
    })
}

pub fn pack_data_message(text: &str) -> Option<PackedMessage> {
    let huffman_res = pack_huffman_frame(&upper(text));
    let huffman_chars = huffman_res.as_ref().map_or(0, |h| h.consumed);

    let jsc_res = pack_jsc_frame(text);
    let jsc_chars = jsc_res.consumed;

    if huffman_chars > jsc_chars {
        return huffman_res;
    }
    if jsc_chars > 0 {
        return Some(jsc_res);
    }
    None
}

pub fn unpack_data_message(text: &str) -> Option<String> {
    if text.len() < 12 || text.contains(' ') {
        return None;
    }

    let mut bits = unpack_72_to_bits(text)?;
    if bits.first() != Some(&true) {
        return None;
    }
    bits.remove(0);

    let Some(&compressed) = bits.first() else {
        return None;
    };
    bits.remove(0);
    strip_padding(&mut bits);
    if bits.is_empty() {
        return None;
    }
    strip_padding(&mut bits);
    if bits.is_empty() {
        return None;
    }

    let decoded = if compressed {
        jsc::decompress(&bits)
    } else {
        huff_decode(&default_huff_table(), &bits)
    };

    (!decoded.is_empty()).then_some(decoded)
}

pub fn pack_fast_data_message(text: &str) -> Option<PackedMessage> {
    let upper_text = upper(text);

    let mut bits = Vec::new();
    let mut chars_used = 0;

    for pair in jsc::compress(&upper_text) {
        if bits.len() + pair.bits.len() < FRAME_BITS {
            bits.extend(pair.bits);
            chars_used += pair.size as usize;
        } else {
            break;
        }
    }

    if chars_used == 0 {
        return None;
    }

    let padding = FRAME_BITS - bits.len();
    for i in 0..padding {
        bits.push(i != 0);
    }

    let value = bits_to_int_slice(&bits, 0, 64);
    let rem = bits_to_int_slice(&bits, 64, 8) as u8;

    Some(PackedMessage {
        frame: pack72bits(value, rem),
        consumed: chars_used,
    })
}

pub fn unpack_fast_data_message(text: &str) -> Option<String> {
    if text.len() < 12 || text.contains(' ') {
        return None;
    }
    let mut bits = unpack_72_to_bits(text)?;
    strip_padding(&mut bits);
    let decoded = jsc::decompress(&bits);
    (!decoded.is_empty()).then_some(decoded)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heartbeat_and_cq_roundtrip() {
        let cq = pack_heartbeat_message("CQ DX FN20", "K1JT").unwrap();
        assert_eq!(cq.frame.len(), 12);
        let unpacked = unpack_heartbeat_message(&cq.frame).unwrap();
        assert_eq!(unpacked.parts, vec!["K1JT", "", "FN20"]);
        assert!(unpacked.is_alt);
        assert_eq!(unpacked.bits3, 1); // CQ DX -> index 1
    }

    #[test]
    fn directed_snr_roundtrip() {
        let dir = pack_directed_message("KN4CRD SNR -12", "K1JT").unwrap();
        assert_eq!(dir.to, "KN4CRD");
        assert_eq!(dir.cmd, " SNR");

        let unpacked = unpack_directed_message(&dir.frame).unwrap();
        assert_eq!(unpacked.parts, vec!["K1JT", "KN4CRD", " SNR", "-12"]);
    }

    #[test]
    fn compound_grid_roundtrip() {
        let comp = pack_compound_message("`VE3/K1JT FN20").unwrap();
        let unpacked = unpack_compound_message(&comp.frame).unwrap();
        assert_eq!(unpacked.parts, vec!["VE3/K1JT", "", " FN20"]);
    }
}
