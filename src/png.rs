//! Zero-dependency lossless PNG encoder with PNG Sub/Up filtering and RFC 1951 LZ77 + Fixed Huffman DEFLATE.

use std::fs::File;
use std::io::Write;
use std::path::Path;

/// Encode an RGBA8 buffer (`width * height * 4` bytes) into a standard compressed PNG byte stream.
pub fn encode_rgba_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>, String> {
    let expected = (width as usize) * (height as usize) * 4;
    if rgba.len() != expected {
        return Err(format!(
            "RGBA buffer length {} does not match {}x{}x4 ({})",
            rgba.len(),
            width,
            height,
            expected
        ));
    }

    // Apply PNG Sub filter (filter type 1) on every scanline — dramatic compression boost on flat graphics.
    let stride = (width as usize) * 4;
    let mut filtered = Vec::with_capacity((stride + 1) * height as usize);
    for y in 0..(height as usize) {
        let row = &rgba[y * stride..(y + 1) * stride];
        filtered.push(1u8); // Filter type 1: Sub
        for x in 0..stride {
            let left = if x >= 4 { row[x - 4] } else { 0 };
            filtered.push(row[x].wrapping_sub(left));
        }
    }

    let compressed = zlib_deflate_fixed(&filtered);

    let mut out = Vec::with_capacity(compressed.len() + 64);
    // PNG Signature
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    // IHDR chunk (RGBA 8-bit)
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(6); // color type: Truecolor + Alpha (RGBA)
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    write_chunk(&mut out, b"IHDR", &ihdr);

    // IDAT chunk
    write_chunk(&mut out, b"IDAT", &compressed);

    // IEND chunk
    write_chunk(&mut out, b"IEND", &[]);

    Ok(out)
}

pub fn save_rgba_png(path: &Path, width: u32, height: u32, rgba: &[u8]) -> Result<(), String> {
    let bytes = encode_rgba_png(width, height, rgba)?;
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
    }
    let mut f = File::create(path)
        .map_err(|e| format!("failed to create PNG {}: {e}", path.display()))?;
    f.write_all(&bytes)
        .map_err(|e| format!("failed to write PNG {}: {e}", path.display()))
}

fn write_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let mut crc = crc32_update(0xFFFF_FFFF, chunk_type);
    crc = crc32_update(crc, data) ^ 0xFFFF_FFFF;
    out.extend_from_slice(&crc.to_be_bytes());
}

pub(crate) fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for chunk in data.chunks(5552) {
        for &b in chunk {
            s1 += u32::from(b);
            s2 += s1;
        }
        s1 %= MOD;
        s2 %= MOD;
    }
    (s2 << 16) | s1
}

/// Bit writer for RFC 1951 DEFLATE streams (LSB-first bit order).
struct BitWriter {
    buf: Vec<u8>,
    acc: u32,
    nbits: u8,
}

impl BitWriter {
    fn new(cap: usize) -> Self {
        Self {
            buf: Vec::with_capacity(cap),
            acc: 0,
            nbits: 0,
        }
    }

    #[inline]
    fn write_bits(&mut self, bits: u32, count: u8) {
        self.acc |= bits << self.nbits;
        self.nbits += count;
        while self.nbits >= 8 {
            self.buf.push((self.acc & 0xFF) as u8);
            self.acc >>= 8;
            self.nbits -= 8;
        }
    }

    /// Write Huffman code MSB-first as required by RFC 1951 section 3.1.1.
    #[inline]
    fn write_huffman(&mut self, code: u32, len: u8) {
        let mut rev = 0u32;
        for i in 0..len {
            if ((code >> (len - 1 - i)) & 1) != 0 {
                rev |= 1 << i;
            }
        }
        self.write_bits(rev, len);
    }

    fn finish(mut self) -> Vec<u8> {
        if self.nbits > 0 {
            self.buf.push((self.acc & 0xFF) as u8);
        }
        self.buf
    }
}

#[inline]
fn write_fixed_litlen(bw: &mut BitWriter, sym: u16) {
    if sym <= 143 {
        bw.write_huffman(0x30 + u32::from(sym), 8);
    } else if sym <= 255 {
        bw.write_huffman(0x190 + u32::from(sym - 144), 9);
    } else if sym <= 279 {
        bw.write_huffman(u32::from(sym - 256), 7);
    } else {
        bw.write_huffman(0xC0 + u32::from(sym - 280), 8);
    }
}

// Length codes 257..=285
const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];

// Distance codes 0..=29
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

fn write_match(bw: &mut BitWriter, length: usize, dist: usize) {
    let len_u16 = length as u16;
    let mut l_idx = 28usize;
    for i in 0..28 {
        if len_u16 < LEN_BASE[i + 1] {
            l_idx = i;
            break;
        }
    }
    write_fixed_litlen(bw, 257 + l_idx as u16);
    if LEN_EXTRA[l_idx] > 0 {
        bw.write_bits(u32::from(len_u16 - LEN_BASE[l_idx]), LEN_EXTRA[l_idx]);
    }

    let dist_u16 = dist as u16;
    let mut d_idx = 29usize;
    for i in 0..29 {
        if dist_u16 < DIST_BASE[i + 1] {
            d_idx = i;
            break;
        }
    }
    bw.write_huffman(d_idx as u32, 5);
    if DIST_EXTRA[d_idx] > 0 {
        bw.write_bits(u32::from(dist_u16 - DIST_BASE[d_idx]), DIST_EXTRA[d_idx]);
    }
}

/// RFC 1950 zlib wrapper around fast LZ77 + RFC 1951 Fixed Huffman DEFLATE stream.
fn zlib_deflate_fixed(data: &[u8]) -> Vec<u8> {
    const HASH_BITS: usize = 15;
    const HASH_SIZE: usize = 1 << HASH_BITS;
    const MAX_DIST: usize = 32768;
    const MAX_MATCH: usize = 258;

    let mut head = vec![u32::MAX; HASH_SIZE];
    let mut prev = vec![u32::MAX; data.len()];

    let hash3 = |pos: usize| -> usize {
        let v = (u32::from(data[pos]) << 16)
            | (u32::from(data[pos + 1]) << 8)
            | u32::from(data[pos + 2]);
        ((v.wrapping_mul(2654435761)) >> (32 - HASH_BITS)) as usize
    };

    let mut bw = BitWriter::new(data.len() / 4 + 64);
    // Single final fixed-Huffman block: BFINAL = 1, BTYPE = 01 (fixed)
    bw.write_bits(1, 1);
    bw.write_bits(1, 2);

    let n = data.len();
    let mut pos = 0usize;
    while pos < n {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;

        if pos + 3 <= n {
            let h = hash3(pos);
            let mut cand = head[h];
            prev[pos] = cand;
            head[h] = pos as u32;

            // Quick RLE check for distance=1 or distance=4 (super common in filtered RGBA scanlines)
            for &quick_d in &[1usize, 4usize] {
                if pos >= quick_d && data[pos] == data[pos - quick_d] {
                    let max_l = MAX_MATCH.min(n - pos);
                    let mut l = 0;
                    while l < max_l && data[pos + l] == data[pos - quick_d + l] {
                        l += 1;
                    }
                    if l >= 3 && l > best_len {
                        best_len = l;
                        best_dist = quick_d;
                    }
                }
            }

            let mut steps = 0usize;
            while cand != u32::MAX && steps < 24 && best_len < MAX_MATCH {
                let cpos = cand as usize;
                let dist = pos - cpos;
                if dist > MAX_DIST {
                    break;
                }
                if data[cpos] == data[pos]
                    && data[cpos + 1] == data[pos + 1]
                    && data[cpos + 2] == data[pos + 2]
                {
                    let max_l = MAX_MATCH.min(n - pos);
                    let mut l = 3;
                    while l < max_l && data[cpos + l] == data[pos + l] {
                        l += 1;
                    }
                    if l > best_len {
                        best_len = l;
                        best_dist = dist;
                    }
                }
                cand = prev[cpos];
                steps += 1;
            }
        }

        if best_len >= 3 {
            write_match(&mut bw, best_len, best_dist);
            let end = (pos + best_len).min(n);
            for (p, prev_slot) in prev.iter_mut().enumerate().take(end).skip(pos + 1) {
                if p + 3 <= n {
                    let h = hash3(p);
                    *prev_slot = head[h];
                    head[h] = p as u32;
                }
            }
            pos = end;
        } else {
            write_fixed_litlen(&mut bw, u16::from(data[pos]));
            pos += 1;
        }
    }

    // End-of-block symbol 256
    write_fixed_litlen(&mut bw, 256);
    let deflated = bw.finish();

    let mut out = Vec::with_capacity(deflated.len() + 6);
    // Zlib header: CMF = 0x78 (Deflate, 32K window), FLG = 0x9C (default compression, valid check)
    out.push(0x78);
    out.push(0x9C);
    out.extend_from_slice(&deflated);
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_encode_png_valid_chunks() {
        let w = 32u32;
        let h = 24u32;
        let mut rgba = vec![0u8; (w * h * 4) as usize];
        for y in 0..h {
            for x in 0..w {
                let idx = ((y * w + x) * 4) as usize;
                rgba[idx] = (x * 8) as u8;
                rgba[idx + 1] = (y * 10) as u8;
                rgba[idx + 2] = 64;
                rgba[idx + 3] = 255;
            }
        }
        let png = encode_rgba_png(w, h, &rgba).unwrap();
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert_eq!(&png[12..16], b"IHDR");
        assert!(png.windows(4).any(|w| w == b"IDAT"));
        assert!(png.windows(4).any(|w| w == b"IEND"));
        // Verify solid compression ratio on smooth image
        assert!(png.len() < rgba.len());
    }
}
