//! Compact packed byte-stream vector stroke font (`v1.4`).
//!
//! Encodes full printable ASCII `32..=126` (95 glyphs) plus `'Ω'` (index `95`)
//! in a flat byte stream (`GLYPH_DATA`) + 96-entry index table (`GLYPH_IDX`).
//!
//! Coordinate grid per glyph:
//! - `x` in `0..=4` (width = `4`)
//! - `y` in `-2..=6` (baseline = `0`, x-height = `4`, cap height = `6`, descender = `-2`)
//!
//! Byte encoding (1 byte per vertex, zero pointers/relocations in `.rodata`):
//! - bit `7` (`0x80`): `1` = MoveTo (start new polyline), `0` = LineTo (draw from previous vertex)
//! - bits `6..=4`: `x` (`0..=4`)
//! - bits `3..=0`: `(y + 2)` (`0..=8`)

use crate::geom_exact::{rotate_pt, Pt};

#[inline]
const fn mv(x: u8, y: i8) -> u8 {
    0x80 | ((x & 0x07) << 4) | (((y + 2) as u8) & 0x0F)
}

#[inline]
const fn ln(x: u8, y: i8) -> u8 {
    ((x & 0x07) << 4) | (((y + 2) as u8) & 0x0F)
}

/// Compile-time glyph definitions (consumed only during CTFE to pack `GLYPH_DATA` + `GLYPH_IDX`;
/// never emitted as fat-pointer slices in final binaries).
const RAW_GLYPHS: [&[u8]; 96] = [
    // 32 ' '
    &[],
    // 33 '!'
    &[mv(2, 6), ln(2, 2), mv(2, 1), ln(2, 0)],
    // 34 '"'
    &[mv(1, 6), ln(1, 4), mv(3, 6), ln(3, 4)],
    // 35 '#'
    &[
        mv(1, 0), ln(1, 6), mv(3, 0), ln(3, 6), mv(0, 2), ln(4, 2), mv(0, 4), ln(4, 4),
    ],
    // 36 '$'
    &[
        mv(4, 5), ln(1, 5), ln(0, 4), ln(1, 3), ln(3, 3), ln(4, 2), ln(3, 1), ln(0, 1),
        mv(2, 6), ln(2, 0),
    ],
    // 37 '%'
    &[
        mv(0, 0), ln(4, 6),
        mv(0, 6), ln(1, 6), ln(1, 5), ln(0, 5), ln(0, 6),
        mv(3, 1), ln(4, 1), ln(4, 0), ln(3, 0), ln(3, 1),
    ],
    // 38 '&'
    &[
        mv(4, 0), ln(0, 4), ln(0, 5), ln(1, 6), ln(2, 6), ln(3, 5), ln(3, 4),
        ln(0, 2), ln(0, 1), ln(1, 0), ln(2, 0), ln(4, 2),
    ],
    // 39 '\''
    &[mv(2, 6), ln(2, 4)],
    // 40 '('
    &[mv(3, 6), ln(1, 4), ln(1, 2), ln(3, 0)],
    // 41 ')'
    &[mv(1, 6), ln(3, 4), ln(3, 2), ln(1, 0)],
    // 42 '*'
    &[
        mv(2, 5), ln(2, 1), mv(0, 4), ln(4, 2), mv(0, 2), ln(4, 4),
    ],
    // 43 '+'
    &[mv(0, 3), ln(4, 3), mv(2, 1), ln(2, 5)],
    // 44 ','
    &[mv(2, 1), ln(2, 0), ln(1, -1)],
    // 45 '-'
    &[mv(0, 3), ln(4, 3)],
    // 46 '.'
    &[mv(2, 1), ln(2, 0)],
    // 47 '/'
    &[mv(0, 0), ln(4, 6)],
    // 48 '0'
    &[
        mv(1, 0), ln(3, 0), ln(4, 1), ln(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0),
        mv(0, 1), ln(4, 5),
    ],
    // 49 '1'
    &[mv(1, 5), ln(2, 6), ln(2, 0), mv(1, 0), ln(3, 0)],
    // 50 '2'
    &[mv(0, 5), ln(1, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(0, 0), ln(4, 0)],
    // 51 '3'
    &[
        mv(0, 5), ln(1, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(2, 3),
        ln(4, 2), ln(4, 1), ln(3, 0), ln(1, 0), ln(0, 1),
    ],
    // 52 '4'
    &[mv(3, 0), ln(3, 6), ln(0, 2), ln(4, 2)],
    // 53 '5'
    &[
        mv(4, 6), ln(0, 6), ln(0, 3), ln(3, 3), ln(4, 2), ln(4, 1), ln(3, 0), ln(1, 0), ln(0, 1),
    ],
    // 54 '6'
    &[
        mv(3, 6), ln(1, 6), ln(0, 4), ln(0, 1), ln(1, 0), ln(3, 0),
        ln(4, 1), ln(4, 2), ln(3, 3), ln(0, 3),
    ],
    // 55 '7'
    &[mv(0, 6), ln(4, 6), ln(1, 0)],
    // 56 '8'
    &[
        mv(1, 3), ln(0, 4), ln(0, 5), ln(1, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(3, 3),
        ln(1, 3), ln(0, 2), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1), ln(4, 2), ln(3, 3),
    ],
    // 57 '9'
    &[
        mv(4, 3), ln(1, 3), ln(0, 4), ln(0, 5), ln(1, 6), ln(3, 6),
        ln(4, 5), ln(4, 2), ln(3, 0), ln(1, 0),
    ],
    // 58 ':'
    &[mv(2, 4), ln(2, 5), mv(2, 1), ln(2, 2)],
    // 59 ';'
    &[mv(2, 4), ln(2, 5), mv(2, 1), ln(2, 0), ln(1, -1)],
    // 60 '<'
    &[mv(4, 5), ln(0, 3), ln(4, 1)],
    // 61 '='
    &[mv(0, 4), ln(4, 4), mv(0, 2), ln(4, 2)],
    // 62 '>'
    &[mv(0, 5), ln(4, 3), ln(0, 1)],
    // 63 '?'
    &[
        mv(0, 5), ln(1, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(2, 3), ln(2, 2),
        mv(2, 0), ln(2, 1),
    ],
    // 64 '@'
    &[
        mv(3, 2), ln(2, 2), ln(1, 3), ln(2, 4), ln(3, 4), ln(3, 2), ln(4, 2),
        ln(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0), ln(4, 0),
    ],
    // 65 'A'
    &[mv(0, 0), ln(0, 4), ln(2, 6), ln(4, 4), ln(4, 0), mv(0, 2), ln(4, 2)],
    // 66 'B'
    &[
        mv(0, 0), ln(0, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(3, 3), ln(0, 3),
        mv(3, 3), ln(4, 2), ln(4, 1), ln(3, 0), ln(0, 0),
    ],
    // 67 'C'
    &[mv(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1)],
    // 68 'D'
    &[mv(0, 0), ln(0, 6), ln(3, 6), ln(4, 5), ln(4, 1), ln(3, 0), ln(0, 0)],
    // 69 'E'
    &[mv(4, 6), ln(0, 6), ln(0, 0), ln(4, 0), mv(0, 3), ln(3, 3)],
    // 70 'F'
    &[mv(4, 6), ln(0, 6), ln(0, 0), mv(0, 3), ln(3, 3)],
    // 71 'G'
    &[
        mv(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0),
        ln(3, 0), ln(4, 1), ln(4, 3), ln(2, 3),
    ],
    // 72 'H'
    &[mv(0, 0), ln(0, 6), mv(4, 0), ln(4, 6), mv(0, 3), ln(4, 3)],
    // 73 'I'
    &[mv(1, 6), ln(3, 6), mv(2, 6), ln(2, 0), mv(1, 0), ln(3, 0)],
    // 74 'J'
    &[mv(1, 6), ln(4, 6), mv(3, 6), ln(3, 1), ln(2, 0), ln(1, 0), ln(0, 1)],
    // 75 'K'
    &[mv(0, 0), ln(0, 6), mv(4, 6), ln(0, 3), ln(4, 0)],
    // 76 'L'
    &[mv(0, 6), ln(0, 0), ln(4, 0)],
    // 77 'M'
    &[mv(0, 0), ln(0, 6), ln(2, 3), ln(4, 6), ln(4, 0)],
    // 78 'N'
    &[mv(0, 0), ln(0, 6), ln(4, 0), ln(4, 6)],
    // 79 'O'
    &[
        mv(1, 0), ln(3, 0), ln(4, 1), ln(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0),
    ],
    // 80 'P'
    &[mv(0, 0), ln(0, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(3, 3), ln(0, 3)],
    // 81 'Q'
    &[
        mv(1, 0), ln(3, 0), ln(4, 1), ln(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 1), ln(1, 0),
        mv(2, 2), ln(4, 0),
    ],
    // 82 'R'
    &[
        mv(0, 0), ln(0, 6), ln(3, 6), ln(4, 5), ln(4, 4), ln(3, 3), ln(0, 3),
        mv(2, 3), ln(4, 0),
    ],
    // 83 'S'
    &[
        mv(4, 5), ln(3, 6), ln(1, 6), ln(0, 5), ln(0, 4), ln(1, 3),
        ln(3, 3), ln(4, 2), ln(4, 1), ln(3, 0), ln(1, 0), ln(0, 1),
    ],
    // 84 'T'
    &[mv(0, 6), ln(4, 6), mv(2, 6), ln(2, 0)],
    // 85 'U'
    &[mv(0, 6), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1), ln(4, 6)],
    // 86 'V'
    &[mv(0, 6), ln(2, 0), ln(4, 6)],
    // 87 'W'
    &[mv(0, 6), ln(1, 0), ln(2, 3), ln(3, 0), ln(4, 6)],
    // 88 'X'
    &[mv(0, 6), ln(4, 0), mv(4, 6), ln(0, 0)],
    // 89 'Y'
    &[mv(0, 6), ln(2, 3), ln(4, 6), mv(2, 3), ln(2, 0)],
    // 90 'Z'
    &[mv(0, 6), ln(4, 6), ln(0, 0), ln(4, 0)],
    // 91 '['
    &[mv(3, 6), ln(1, 6), ln(1, 0), ln(3, 0)],
    // 92 '\\'
    &[mv(0, 6), ln(4, 0)],
    // 93 ']'
    &[mv(1, 6), ln(3, 6), ln(3, 0), ln(1, 0)],
    // 94 '^'
    &[mv(0, 4), ln(2, 6), ln(4, 4)],
    // 95 '_'
    &[mv(0, 0), ln(4, 0)],
    // 96 '`'
    &[mv(1, 6), ln(3, 5)],
    // 97 'a' (x-height = 4)
    &[
        mv(1, 4), ln(3, 4), ln(4, 3), ln(4, 0),
        mv(4, 2), ln(1, 2), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1),
    ],
    // 98 'b'
    &[
        mv(0, 6), ln(0, 0),
        mv(0, 3), ln(1, 4), ln(3, 4), ln(4, 3), ln(4, 1), ln(3, 0), ln(1, 0), ln(0, 1),
    ],
    // 99 'c'
    &[mv(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1)],
    // 100 'd'
    &[
        mv(4, 6), ln(4, 0),
        mv(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1),
    ],
    // 101 'e'
    &[
        mv(0, 2), ln(4, 2), ln(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0), ln(3, 0),
    ],
    // 102 'f'
    &[mv(4, 6), ln(3, 6), ln(2, 5), ln(2, 0), mv(0, 4), ln(4, 4)],
    // 103 'g' (descender y = -2)
    &[
        mv(4, 4), ln(4, -1), ln(3, -2), ln(1, -2), ln(0, -1),
        mv(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1),
    ],
    // 104 'h'
    &[mv(0, 6), ln(0, 0), mv(0, 3), ln(1, 4), ln(3, 4), ln(4, 3), ln(4, 0)],
    // 105 'i'
    &[mv(2, 6), ln(2, 5), mv(2, 4), ln(2, 0)],
    // 106 'j' (descender y = -2)
    &[mv(3, 6), ln(3, 5), mv(3, 4), ln(3, -1), ln(2, -2), ln(1, -2), ln(0, -1)],
    // 107 'k'
    &[mv(0, 6), ln(0, 0), mv(4, 4), ln(0, 2), ln(4, 0)],
    // 108 'l'
    &[mv(2, 6), ln(2, 1), ln(3, 0)],
    // 109 'm'
    &[mv(0, 0), ln(0, 4), ln(1, 4), ln(2, 3), ln(2, 0), mv(2, 3), ln(3, 4), ln(4, 3), ln(4, 0)],
    // 110 'n'
    &[mv(0, 0), ln(0, 4), mv(0, 3), ln(1, 4), ln(3, 4), ln(4, 3), ln(4, 0)],
    // 111 'o'
    &[
        mv(1, 0), ln(3, 0), ln(4, 1), ln(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0),
    ],
    // 112 'p' (descender y = -2)
    &[
        mv(0, 4), ln(0, -2),
        mv(0, 3), ln(1, 4), ln(3, 4), ln(4, 3), ln(4, 1), ln(3, 0), ln(1, 0), ln(0, 1),
    ],
    // 113 'q' (descender y = -2)
    &[
        mv(4, 4), ln(4, -2),
        mv(4, 3), ln(3, 4), ln(1, 4), ln(0, 3), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1),
    ],
    // 114 'r'
    &[mv(0, 0), ln(0, 4), mv(0, 3), ln(1, 4), ln(3, 4), ln(4, 3)],
    // 115 's'
    &[mv(4, 4), ln(1, 4), ln(0, 3), ln(1, 2), ln(3, 2), ln(4, 1), ln(3, 0), ln(0, 0)],
    // 116 't'
    &[mv(2, 6), ln(2, 1), ln(3, 0), ln(4, 0), mv(0, 4), ln(4, 4)],
    // 117 'u'
    &[mv(0, 4), ln(0, 1), ln(1, 0), ln(3, 0), ln(4, 1), mv(4, 4), ln(4, 0)],
    // 118 'v'
    &[mv(0, 4), ln(2, 0), ln(4, 4)],
    // 119 'w'
    &[mv(0, 4), ln(1, 0), ln(2, 2), ln(3, 0), ln(4, 4)],
    // 120 'x'
    &[mv(0, 4), ln(4, 0), mv(4, 4), ln(0, 0)],
    // 121 'y' (descender y = -2)
    &[mv(0, 4), ln(2, 0), mv(4, 4), ln(1, -2), ln(0, -2)],
    // 122 'z'
    &[mv(0, 4), ln(4, 4), ln(0, 0), ln(4, 0)],
    // 123 '{'
    &[mv(3, 6), ln(2, 5), ln(2, 4), ln(1, 3), ln(2, 2), ln(2, 1), ln(3, 0)],
    // 124 '|'
    &[mv(2, 6), ln(2, 0)],
    // 125 '}'
    &[mv(1, 6), ln(2, 5), ln(2, 4), ln(3, 3), ln(2, 2), ln(2, 1), ln(1, 0)],
    // 126 '~'
    &[mv(0, 3), ln(1, 4), ln(3, 2), ln(4, 3)],
    // 95 (127th slot): 'Ω' (Ohm)
    &[
        mv(0, 0), ln(1, 0), ln(1, 1), ln(0, 2), ln(0, 4), ln(1, 6),
        ln(3, 6), ln(4, 4), ln(4, 2), ln(3, 1), ln(3, 0), ln(4, 0),
    ],
];

const fn total_glyph_bytes() -> usize {
    let mut sum = 0usize;
    let mut i = 0usize;
    while i < RAW_GLYPHS.len() {
        sum += RAW_GLYPHS[i].len();
        i += 1;
    }
    sum
}

const TOTAL_GLYPH_BYTES: usize = total_glyph_bytes();

const fn pack_glyphs() -> ([u8; TOTAL_GLYPH_BYTES], [(u16, u8); 96]) {
    let mut data = [0u8; TOTAL_GLYPH_BYTES];
    let mut idx = [(0u16, 0u8); 96];
    let mut off = 0usize;
    let mut g = 0usize;
    while g < 96 {
        let src = RAW_GLYPHS[g];
        idx[g] = (off as u16, src.len() as u8);
        let mut j = 0usize;
        while j < src.len() {
            data[off + j] = src[j];
            j += 1;
        }
        off += src.len();
        g += 1;
    }
    (data, idx)
}

const PACKED_FONT: ([u8; TOTAL_GLYPH_BYTES], [(u16, u8); 96]) = pack_glyphs();

/// Flat packed byte stream for all 96 glyphs (ASCII `32..=126` + `'Ω'`).
pub static GLYPH_DATA: &[u8] = &PACKED_FONT.0;

/// `(offset, byte_len)` table into `GLYPH_DATA` for ASCII `32..=126` (`0..95`) and `'Ω'` (`95`).
pub static GLYPH_IDX: [(u16, u8); 96] = PACKED_FONT.1;

#[inline]
fn glyph_index(ch: char) -> usize {
    match ch {
        '\u{0020}'..='\u{007E}' => (ch as usize) - 32,
        '\u{03A9}' | '\u{2126}' => 95, // 'Ω' / OHM SIGN
        '\u{00B5}' | '\u{03BC}' => ('u' as usize) - 32, // 'µ' / 'μ' -> 'u'
        '\u{2013}' | '\u{2014}' => ('-' as usize) - 32, // en/em dash -> '-'
        _ => ('?' as usize) - 32,
    }
}

/// Iterate raw grid-space stroke segments `((x0, y0), (x1, y1))` for `ch` with zero heap allocation.
/// `x` is in `0..=4`; `y` is in `-2..=6` (baseline `0`, cap height `6`, descender `-2`).
#[inline]
pub fn for_each_glyph_stroke_raw(ch: char, mut f: impl FnMut((i8, i8), (i8, i8))) {
    if ch == '\u{00B7}' || ch == '\u{2022}' {
        // Middle dot '·' / bullet '•' (used in "0402 · C11702" and "PHASE 1 · CIRCUIT")
        f((2, 3), (2, 3));
        return;
    }
    let (off, len) = GLYPH_IDX[glyph_index(ch)];
    let start = off as usize;
    let end = start + (len as usize);
    let mut prev: Option<(i8, i8)> = None;
    for &b in &GLYPH_DATA[start..end] {
        let is_move = (b & 0x80) != 0;
        let pt = (((b >> 4) & 0x07) as i8, ((b & 0x0F) as i8) - 2);
        if !is_move {
            if let Some(p) = prev {
                f(p, pt);
            }
        }
        prev = Some(pt);
    }
}

/// Iterate normalized stroke segments `(a, b)` for `ch` with zero heap allocation:
/// `x` in `0.0..=1.0`, `y` in `-0.3333..=1.0` (baseline `0.0`, x-height `0.6667`, cap height `1.0`).
#[inline]
pub fn for_each_glyph_stroke(ch: char, mut f: impl FnMut((f64, f64), (f64, f64))) {
    for_each_glyph_stroke_raw(ch, |a, b| {
        f(
            (a.0 as f64 / 4.0, a.1 as f64 / 6.0),
            (b.0 as f64 / 4.0, b.1 as f64 / 6.0),
        );
    });
}

/// Convert a text string centered at `pos` into world-space stroke segments `(Pt, Pt)`.
#[inline(never)]
pub fn layout_text_segments(
    text: &str,
    pos: Pt,
    size_nm: i64,
    rot_mdeg: i32,
    mirror_x: bool,
) -> Vec<(Pt, Pt)> {
    let char_count = text.chars().count();
    if char_count == 0 {
        return Vec::new();
    }
    let scale = (size_nm as f64) / 6.0;
    let step = 5.5 * scale;
    let total_w = (char_count as f64) * step - 1.5 * scale;
    let x_start = -total_w / 2.0;
    let y_start = -3.0 * scale;

    let mut segs = Vec::new();
    for (ci, ch) in text.chars().enumerate() {
        let gx = x_start + (ci as f64) * step;
        for_each_glyph_stroke_raw(ch, |pa, pb| {
            let mut a = Pt::new(
                (gx + (pa.0 as f64) * scale).round() as i64,
                (y_start + (pa.1 as f64) * scale).round() as i64,
            );
            let mut b = Pt::new(
                (gx + (pb.0 as f64) * scale).round() as i64,
                (y_start + (pb.1 as f64) * scale).round() as i64,
            );
            if mirror_x {
                a.x = -a.x;
                b.x = -b.x;
            }
            let wa = pos.add(rotate_pt(a, rot_mdeg));
            let wb = pos.add(rotate_pt(b, rot_mdeg));
            segs.push((wa, wb));
        });
    }
    segs
}

#[cfg(test)]
mod tests {
    use super::*;

    fn collect_raw(ch: char) -> Vec<((i8, i8), (i8, i8))> {
        let mut out = Vec::new();
        for_each_glyph_stroke_raw(ch, |a, b| out.push((a, b)));
        out
    }

    #[test]
    fn test_packed_font_ascii_and_omega_integrity() {
        assert_eq!(GLYPH_IDX.len(), 96);
        assert!(
            GLYPH_DATA.len() < 1_100,
            "packed glyph stream should be compact (<1100 B), got {} B",
            GLYPH_DATA.len()
        );
        // Space produces zero strokes; all other printable ASCII 33..=126 produce >= 1 stroke.
        assert!(collect_raw(' ').is_empty());
        for code in 33u8..=126u8 {
            let ch = code as char;
            let segs = collect_raw(ch);
            assert!(!segs.is_empty(), "ASCII {:?} must have strokes", ch);
            for (a, b) in segs {
                assert!((0..=4).contains(&a.0) && (0..=4).contains(&b.0), "x out of bounds for {:?}", ch);
                assert!((-2..=6).contains(&a.1) && (-2..=6).contains(&b.1), "y out of bounds for {:?}", ch);
            }
        }
        // True lowercase descenders reach y = -2
        for ch in ['g', 'j', 'p', 'q', 'y'] {
            let min_y = collect_raw(ch)
                .into_iter()
                .flat_map(|(a, b)| [a.1, b.1])
                .min()
                .unwrap();
            assert_eq!(min_y, -2, "lowercase {:?} must have y=-2 descender", ch);
        }
        // True lowercase x-height vs uppercase cap height
        for ch in ['a', 'c', 'e', 'm', 'n', 'o', 'r', 's', 'u', 'v', 'w', 'x', 'z'] {
            let max_y = collect_raw(ch)
                .into_iter()
                .flat_map(|(a, b)| [a.1, b.1])
                .max()
                .unwrap();
            assert_eq!(max_y, 4, "lowercase {:?} must have x-height 4", ch);
        }
        // Normalized API range check
        let mut min_yn = 1.0_f64;
        let mut max_yn = -1.0_f64;
        for_each_glyph_stroke('g', |a, b| {
            min_yn = min_yn.min(a.1).min(b.1);
            max_yn = max_yn.max(a.1).max(b.1);
        });
        assert!((min_yn - (-2.0 / 6.0)).abs() < 1e-9);
        assert!((max_yn - (4.0 / 6.0)).abs() < 1e-9);

        // Engineering aliases & Ohm
        assert_eq!(collect_raw('µ'), collect_raw('u'));
        assert_eq!(collect_raw('μ'), collect_raw('u'));
        let omega = collect_raw('Ω');
        assert!(!omega.is_empty());
        assert_ne!(omega, collect_raw('?'));
        assert_ne!(omega, collect_raw('O'));
        assert_ne!(collect_raw('·'), collect_raw('?'));
    }
}
