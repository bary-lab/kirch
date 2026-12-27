//! Zero-dependency pure-Rust PKZIP archive writer & validator for 1-click JLCPCB / PCBWay
//! manufacturing bundles (`fab_gerber.zip`). Uses standard PKZIP Store (method 0) with exact IEEE CRC-32.

use std::fs;
use std::path::Path;

use crate::png::crc32_update;

#[inline]
pub fn crc32(data: &[u8]) -> u32 {
    crc32_update(0xFFFF_FFFF, data) ^ 0xFFFF_FFFF
}

/// Build an uncompressed standard PKZIP archive buffer from `(filename, bytes)` entries.
pub fn build_zip_bytes(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::with_capacity(entries.iter().map(|(_, d)| d.len() + 128).sum::<usize>() + 64);
    let mut central_dir = Vec::with_capacity(entries.len() * 96);

    for &(raw_name, data) in entries {
        let name = raw_name.replace('\\', "/");
        let name_bytes = name.as_bytes();
        let crc = crc32(data);
        let size = data.len() as u32;
        let local_offset = out.len() as u32;

        // Local file header (30 bytes + name)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes()); // signature
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed (2.0)
        out.extend_from_slice(&0u16.to_le_bytes()); // general purpose flags
        out.extend_from_slice(&0u16.to_le_bytes()); // compression method 0 = Store
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x599B_u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes()); // compressed size
        out.extend_from_slice(&size.to_le_bytes()); // uncompressed size
        out.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(data);

        // Central directory header (46 bytes + name)
        central_dir.extend_from_slice(&0x0201_4B50u32.to_le_bytes()); // signature
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // flags
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // method = Store
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // mod time
        central_dir.extend_from_slice(&0x599B_u16.to_le_bytes()); // mod date
        central_dir.extend_from_slice(&crc.to_le_bytes());
        central_dir.extend_from_slice(&size.to_le_bytes());
        central_dir.extend_from_slice(&size.to_le_bytes());
        central_dir.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central_dir.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central_dir.extend_from_slice(&local_offset.to_le_bytes());
        central_dir.extend_from_slice(name_bytes);
    }

    let cd_offset = out.len() as u32;
    let cd_size = central_dir.len() as u32;
    out.extend_from_slice(&central_dir);

    // End of central directory record (22 bytes)
    let count = entries.len() as u16;
    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // disk number
    out.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
    out.extend_from_slice(&count.to_le_bytes()); // entries on disk
    out.extend_from_slice(&count.to_le_bytes()); // total entries
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment len
    out
}

/// Write a ZIP archive containing all specified on-disk files to `zip_path`.
pub fn write_files_to_zip(files: &[&Path], zip_path: &Path) -> Result<(), String> {
    let mut loaded: Vec<(String, Vec<u8>)> = Vec::with_capacity(files.len());
    for &p in files {
        let name = p
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or_else(|| format!("invalid file name '{}'", p.display()))?
            .to_string();
        let data = fs::read(p).map_err(|e| format!("read '{}': {e}", p.display()))?;
        loaded.push((name, data));
    }
    let refs: Vec<(&str, &[u8])> = loaded.iter().map(|(n, d)| (n.as_str(), d.as_slice())).collect();
    let bytes = build_zip_bytes(&refs);
    fs::write(zip_path, bytes).map_err(|e| format!("write '{}': {e}", zip_path.display()))
}

fn read_u16_le(buf: &[u8], off: usize) -> Result<u16, String> {
    if off + 2 > buf.len() {
        return Err("ZIP truncated u16".to_string());
    }
    Ok(u16::from_le_bytes([buf[off], buf[off + 1]]))
}

fn read_u32_le(buf: &[u8], off: usize) -> Result<u32, String> {
    if off + 4 > buf.len() {
        return Err("ZIP truncated u32".to_string());
    }
    Ok(u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]))
}

/// Strict pure-Rust PKZIP verifier: validates EOCD, Central Directory, Local File headers, and every entry's CRC-32.
pub fn validate_zip_archive(buf: &[u8]) -> Result<Vec<(String, Vec<u8>)>, String> {
    if buf.len() < 22 {
        return Err("ZIP too short (< 22 bytes)".to_string());
    }
    let eocd_off = buf.len() - 22;
    if read_u32_le(buf, eocd_off)? != 0x0605_4B50 {
        return Err("ZIP missing EOCD signature".to_string());
    }
    let total_entries = read_u16_le(buf, eocd_off + 10)? as usize;
    let cd_size = read_u32_le(buf, eocd_off + 12)? as usize;
    let cd_off = read_u32_le(buf, eocd_off + 16)? as usize;
    if cd_off + cd_size > eocd_off {
        return Err("ZIP central directory out of bounds".to_string());
    }

    let mut pos = cd_off;
    let mut extracted = Vec::with_capacity(total_entries);
    for _ in 0..total_entries {
        if read_u32_le(buf, pos)? != 0x0201_4B50 {
            return Err("ZIP invalid central directory entry signature".to_string());
        }
        let method = read_u16_le(buf, pos + 10)?;
        let expected_crc = read_u32_le(buf, pos + 16)?;
        let comp_sz = read_u32_le(buf, pos + 20)? as usize;
        let uncomp_sz = read_u32_le(buf, pos + 24)? as usize;
        let name_len = read_u16_le(buf, pos + 28)? as usize;
        let extra_len = read_u16_le(buf, pos + 30)? as usize;
        let comment_len = read_u16_le(buf, pos + 32)? as usize;
        let local_off = read_u32_le(buf, pos + 42)? as usize;
        if pos + 46 + name_len > buf.len() {
            return Err("ZIP central directory entry truncated".to_string());
        }
        let cd_name = std::str::from_utf8(&buf[pos + 46..pos + 46 + name_len])
            .map_err(|e| format!("ZIP invalid UTF-8 name: {e}"))?
            .to_string();
        pos += 46 + name_len + extra_len + comment_len;

        // Verify local file header & payload CRC-32
        if read_u32_le(buf, local_off)? != 0x0403_4B50 {
            return Err(format!("ZIP invalid local header for '{cd_name}'"));
        }
        let l_name_len = read_u16_le(buf, local_off + 26)? as usize;
        let l_extra_len = read_u16_le(buf, local_off + 28)? as usize;
        let data_start = local_off + 30 + l_name_len + l_extra_len;
        if method != 0 || comp_sz != uncomp_sz || data_start + comp_sz > buf.len() {
            return Err(format!("ZIP unsupported method or truncated payload for '{cd_name}'"));
        }
        let payload = &buf[data_start..data_start + comp_sz];
        let actual_crc = crc32(payload);
        if actual_crc != expected_crc {
            return Err(format!(
                "ZIP CRC-32 mismatch for '{cd_name}': expected {expected_crc:#010x}, got {actual_crc:#010x}"
            ));
        }
        extracted.push((cd_name, payload.to_vec()));
    }

    Ok(extracted)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_zip_roundtrip_and_crc32_verification() {
        let a = b"G04 Gerber Test*\n%FSLAX46Y46*%\n%MOMM*%\nM02*\n";
        let b = b"M48\nMETRIC,TZ\n%\nM30\n";
        let archive = build_zip_bytes(&[("board-F.Cu.gtl", a), ("board-PTH.drl", b)]);
        let parsed = validate_zip_archive(&archive).unwrap();
        assert_eq!(parsed.len(), 2);
        assert_eq!(parsed[0].0, "board-F.Cu.gtl");
        assert_eq!(parsed[0].1.as_slice(), a);
        assert_eq!(parsed[1].0, "board-PTH.drl");
        assert_eq!(parsed[1].1.as_slice(), b);

        // Corrupt 1 payload byte and confirm CRC-32 verification catches it
        let mut corrupted = archive.clone();
        corrupted[50] ^= 0xFF;
        assert!(validate_zip_archive(&corrupted).is_err());
    }
}
