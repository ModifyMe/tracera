//! Pure-Rust byte-for-byte deterministic ZIP archive writer sharing `miniz_oxide` (§6).
//! - Lexicographically sorted entries.
//! - Fixed DOS timestamp 1980-01-01 00:00:00 (date=0x0021, time=0x0000).
//! - Standard Deflate (method 8, level 4) + IEEE CRC32.

use miniz_oxide::deflate::compress_to_vec;
use tracera_core::{expand_panel, BoardState, CoreError};

use crate::excellon::{export_excellon_npth, export_excellon_span_files, has_npth_drills};
use crate::gerber::export_gerber_set;

pub fn export_gerber_zip(state: &BoardState, base_name: &str) -> Result<Vec<u8>, CoreError> {
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let mut files = export_gerber_set(st, base_name)?;
    files.extend(export_excellon_span_files(st, base_name)?);
    if has_npth_drills(st)? {
        files.push((format!("{}-NPTH.drl", base_name), export_excellon_npth(st)?));
    }
    // Deterministic lexicographical sort!
    tracera_core::compact_sort_by(&mut files, |a, b| a.0.cmp(&b.0));

    let pairs: Vec<(&str, &[u8])> = files.iter().map(|(k, v)| (k.as_str(), v.as_bytes())).collect();
    Ok(write_deterministic_zip(&pairs))
}

pub fn write_deterministic_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut central = Vec::new();

    // Fixed DOS date/time: 1980-01-01 00:00:00
    const DOS_TIME: u16 = 0x0000;
    const DOS_DATE: u16 = 0x0021;

    for &(name, data) in entries {
        let name_bytes = name.as_bytes();
        let crc = crc32(data);
        let compressed = compress_to_vec(data, 4);
        let local_offset = out.len() as u32;

        // Local file header (30 bytes + filename)
        out.extend_from_slice(&0x0403_4b50_u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed 2.0
        out.extend_from_slice(&0u16.to_le_bytes());  // flags
        out.extend_from_slice(&8u16.to_le_bytes());  // method 8 = Deflate
        out.extend_from_slice(&DOS_TIME.to_le_bytes());
        out.extend_from_slice(&DOS_DATE.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(&compressed);

        // Central directory entry (46 bytes + filename)
        central.extend_from_slice(&0x0201_4b50_u32.to_le_bytes());
        central.extend_from_slice(&0x0314_u16.to_le_bytes()); // Unix, v2.0
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&8u16.to_le_bytes());
        central.extend_from_slice(&DOS_TIME.to_le_bytes());
        central.extend_from_slice(&DOS_DATE.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        central.extend_from_slice(&(data.len() as u32).to_le_bytes());
        central.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // extra
        central.extend_from_slice(&0u16.to_le_bytes()); // comment
        central.extend_from_slice(&0u16.to_le_bytes()); // disk
        central.extend_from_slice(&0u16.to_le_bytes()); // internal attr
        central.extend_from_slice(&((0o100644_u32) << 16).to_le_bytes()); // external attr
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_bytes);
    }

    let cd_offset = out.len() as u32;
    let cd_size = central.len() as u32;
    out.extend_from_slice(&central);

    // End of central directory record (22 bytes)
    let count = entries.len() as u16;
    out.extend_from_slice(&0x0605_4b50_u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}
