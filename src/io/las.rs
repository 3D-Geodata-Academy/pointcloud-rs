//! LAS reading (versions 1.2 to 1.4, point record formats 0-3 and 6-8) and
//! writing (version 1.2, point record format 2).
//!
//! Reading memory-maps the file and parses the fixed-size point records in
//! parallel. Every header field that controls a slice (point offset, record
//! length, point count) is validated against the real file length before any
//! byte is touched, so corrupt or truncated files return [`Error`] instead of
//! panicking.

use crate::{Error, PointCloud, Result};
use memmap2::Mmap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

const HEADER_LEN_12: usize = 227;

#[inline]
fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

#[inline]
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

#[inline]
fn u64_at(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().expect("8 bytes"))
}

#[inline]
fn i32_at(b: &[u8], o: usize) -> i32 {
    i32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

#[inline]
fn f64_at(b: &[u8], o: usize) -> f64 {
    f64::from_le_bytes(b[o..o + 8].try_into().expect("8 bytes"))
}

struct LasHeader {
    point_offset: usize,
    record_len: usize,
    count: usize,
    pdrf: u8,
    scale: [f64; 3],
    offset: [f64; 3],
}

/// Smallest legal record length for each supported point data record format.
fn min_record_len(pdrf: u8) -> Option<usize> {
    match pdrf {
        0 => Some(20),
        1 => Some(28),
        2 => Some(26),
        3 => Some(34),
        6 => Some(30),
        7 => Some(36),
        8 => Some(38),
        _ => None,
    }
}

/// Byte offset of the RGB triple within a point record, per format.
fn rgb_offset(pdrf: u8) -> Option<usize> {
    match pdrf {
        2 => Some(20),
        3 => Some(28),
        7 | 8 => Some(30),
        _ => None,
    }
}

fn parse_header(b: &[u8]) -> Result<LasHeader> {
    if b.len() < HEADER_LEN_12 {
        return Err(Error::Parse("LAS file too small to hold a header".into()));
    }
    if &b[0..4] != b"LASF" {
        return Err(Error::Parse(
            "not a LAS file (missing LASF signature)".into(),
        ));
    }
    if b[24] != 1 {
        return Err(Error::UnsupportedFormat(format!(
            "LAS version {}.{}",
            b[24], b[25]
        )));
    }
    let header_size = u16_at(b, 94) as usize;
    if header_size < HEADER_LEN_12 || header_size > b.len() {
        return Err(Error::Parse(format!(
            "implausible LAS header size {header_size}"
        )));
    }
    let point_offset = u32_at(b, 96) as usize;
    if point_offset < header_size {
        return Err(Error::Parse(
            "LAS point data offset lies inside the header".into(),
        ));
    }
    let pdrf_raw = b[104];
    if pdrf_raw & 0xC0 != 0 {
        return Err(Error::UnsupportedFormat(
            "LAZ-compressed point data (only uncompressed LAS is supported)".into(),
        ));
    }
    let pdrf = pdrf_raw & 0x3F;
    let record_len = u16_at(b, 105) as usize;
    let min_len = min_record_len(pdrf)
        .ok_or_else(|| Error::UnsupportedFormat(format!("LAS point data record format {pdrf}")))?;
    if record_len < min_len {
        return Err(Error::Parse(format!(
            "LAS record length {record_len} is too small for point format {pdrf} (needs {min_len})"
        )));
    }
    let legacy_count = u64::from(u32_at(b, 107));
    let count = if legacy_count != 0 {
        legacy_count
    } else if header_size >= 375 {
        u64_at(b, 247) // LAS 1.4 extended 64-bit count
    } else {
        0
    };
    let scale = [f64_at(b, 131), f64_at(b, 139), f64_at(b, 147)];
    let offset = [f64_at(b, 155), f64_at(b, 163), f64_at(b, 171)];
    for a in 0..3 {
        if !scale[a].is_finite() || scale[a] == 0.0 || !offset[a].is_finite() {
            return Err(Error::Parse(
                "LAS header has invalid scale or offset".into(),
            ));
        }
    }
    let count = usize::try_from(count)
        .map_err(|_| Error::Parse("LAS point count does not fit in memory".into()))?;
    Ok(LasHeader {
        point_offset,
        record_len,
        count,
        pdrf,
        scale,
        offset,
    })
}

/// Detect whether the RGB fields hold 16-bit (0..=65535) or 8-bit (0..=255)
/// values, by sampling the first few thousand records. Returns the right
/// shift that maps them to `u8`.
fn detect_color_shift(data: &[u8], record_len: usize, count: usize, rgb_off: usize) -> u32 {
    let sample = count.min(4096);
    let mut max_c = 0u16;
    for i in 0..sample {
        let rec = &data[i * record_len..];
        max_c = max_c
            .max(u16_at(rec, rgb_off))
            .max(u16_at(rec, rgb_off + 2))
            .max(u16_at(rec, rgb_off + 4));
    }
    if max_c > 255 {
        8
    } else {
        0
    }
}

/// Read an uncompressed LAS file.
///
/// Supports LAS 1.2 to 1.4 with point data record formats 0, 1, 2, 3, 6, 7
/// and 8. The header scale and offset are applied, so positions are real
/// world coordinates. RGB (where the format carries it), intensity and
/// classification are read into the matching [`PointCloud`] columns. 16-bit
/// LAS colors keep the high byte; files that store 8-bit values in the
/// 16-bit fields (common in practice) are detected and passed through.
///
/// Corrupt headers, unsupported formats and truncated point data return
/// [`Error`]; this function never panics on malformed input.
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::io::read_las("scan.las")?;
/// println!("{} points", cloud.len());
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn read_las<P: AsRef<Path>>(path: P) -> Result<PointCloud> {
    let file = File::open(path)?;
    let mmap = unsafe { Mmap::map(&file)? };
    read_las_bytes(&mmap)
}

fn read_las_bytes(b: &[u8]) -> Result<PointCloud> {
    let h = parse_header(b)?;
    if h.count == 0 {
        return Ok(PointCloud::new());
    }
    let bytes_needed = h
        .count
        .checked_mul(h.record_len)
        .and_then(|sz| sz.checked_add(h.point_offset))
        .ok_or_else(|| Error::Parse("LAS point count overflows the address space".into()))?;
    if bytes_needed > b.len() {
        return Err(Error::Parse(format!(
            "LAS point data truncated: header promises {} records of {} bytes but the file ends early",
            h.count, h.record_len
        )));
    }
    let data = &b[h.point_offset..bytes_needed];
    let rl = h.record_len;
    let [sx, sy, sz] = h.scale;
    let [ox, oy, oz] = h.offset;

    let positions: Vec<[f64; 3]> = crate::parallel::map_indexed(h.count, |i| {
        let rec = &data[i * rl..(i + 1) * rl];
        [
            f64::from(i32_at(rec, 0)) * sx + ox,
            f64::from(i32_at(rec, 4)) * sy + oy,
            f64::from(i32_at(rec, 8)) * sz + oz,
        ]
    });

    let colors: Option<Vec<[u8; 3]>> = rgb_offset(h.pdrf).filter(|off| rl >= off + 6).map(|off| {
        let shift = detect_color_shift(data, rl, h.count, off);
        crate::parallel::map_indexed(h.count, |i| {
            let rec = &data[i * rl..(i + 1) * rl];
            [
                (u16_at(rec, off) >> shift) as u8,
                (u16_at(rec, off + 2) >> shift) as u8,
                (u16_at(rec, off + 4) >> shift) as u8,
            ]
        })
    });

    // Intensity sits at byte 12 in every supported format.
    let intensities: Vec<u16> = crate::parallel::map_indexed(h.count, |i| {
        let rec = &data[i * rl..(i + 1) * rl];
        u16_at(rec, 12)
    });

    // Formats 0-5 pack the class into the low 5 bits of byte 15; 6+ use the
    // full byte 16.
    let (class_off, class_mask) = if h.pdrf <= 5 {
        (15usize, 0x1Fu8)
    } else {
        (16, 0xFF)
    };
    let classifications: Vec<u8> = crate::parallel::map_indexed(h.count, |i| {
        let rec = &data[i * rl..(i + 1) * rl];
        rec[class_off] & class_mask
    });

    PointCloud::from_parts(positions, colors, Some(intensities), Some(classifications))
}

/// Pick a per-axis quantization scale: millimeters unless the extent would
/// overflow the 32-bit integer coordinates, in which case the scale grows
/// just enough to fit.
fn axis_scale(extent: f64) -> f64 {
    const DEFAULT: f64 = 0.001;
    let needed = extent / (f64::from(i32::MAX) - 1.0);
    if needed > DEFAULT {
        needed
    } else {
        DEFAULT
    }
}

fn put_str(dst: &mut [u8], s: &str) {
    let bytes = s.as_bytes();
    let n = bytes.len().min(dst.len());
    dst[..n].copy_from_slice(&bytes[..n]);
}

/// Write `cloud` as LAS 1.2, point data record format 2 (XYZ + intensity +
/// classification + 16-bit RGB).
///
/// The scale and offset are derived from the cloud bounds: millimeter
/// precision by default, coarser only if the extent would overflow the
/// 32-bit integer coordinates. Missing attribute columns are written as
/// zeros. 8-bit colors are widened to the full 16-bit range (so they read
/// back identically), and classification codes are stored in the 5 bits LAS
/// 1.2 provides (values above 31 are truncated).
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::PointCloud::from_positions(vec![[1.0, 2.0, 3.0]]);
/// pointcloud_rs::io::write_las("out.las", &cloud)?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn write_las<P: AsRef<Path>>(path: P, cloud: &PointCloud) -> Result<()> {
    let n = cloud.len();
    if n > u32::MAX as usize {
        return Err(Error::InvalidData(
            "LAS 1.2 stores at most 4294967295 points".into(),
        ));
    }
    let bounds = cloud.bounds();
    let (bmin, bmax) = if cloud.is_empty() {
        ([0.0; 3], [0.0; 3])
    } else {
        (bounds.min, bounds.max)
    };
    let scale = [
        axis_scale(bmax[0] - bmin[0]),
        axis_scale(bmax[1] - bmin[1]),
        axis_scale(bmax[2] - bmin[2]),
    ];
    let offset = bmin;

    let mut header = [0u8; HEADER_LEN_12];
    header[0..4].copy_from_slice(b"LASF");
    header[24] = 1; // version major
    header[25] = 2; // version minor
    put_str(&mut header[26..58], "pointcloud-rs");
    put_str(
        &mut header[58..90],
        concat!("pointcloud-rs ", env!("CARGO_PKG_VERSION")),
    );
    header[94..96].copy_from_slice(&(HEADER_LEN_12 as u16).to_le_bytes());
    header[96..100].copy_from_slice(&(HEADER_LEN_12 as u32).to_le_bytes());
    // number of VLRs (100..104) stays 0
    header[104] = 2; // point data record format
    header[105..107].copy_from_slice(&26u16.to_le_bytes()); // record length
    header[107..111].copy_from_slice(&(n as u32).to_le_bytes());
    header[111..115].copy_from_slice(&(n as u32).to_le_bytes()); // points by return, first slot
    for a in 0..3 {
        header[131 + a * 8..139 + a * 8].copy_from_slice(&scale[a].to_le_bytes());
        header[155 + a * 8..163 + a * 8].copy_from_slice(&offset[a].to_le_bytes());
        header[179 + a * 16..187 + a * 16].copy_from_slice(&bmax[a].to_le_bytes());
        header[187 + a * 16..195 + a * 16].copy_from_slice(&bmin[a].to_le_bytes());
    }

    let file = File::create(path)?;
    let mut w = BufWriter::new(file);
    w.write_all(&header)?;

    let quantize = |v: f64, a: usize| -> i32 {
        let q = ((v - offset[a]) / scale[a]).round();
        q.clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32
    };
    let mut rec = [0u8; 26];
    for i in 0..n {
        let p = cloud.positions()[i];
        rec[0..4].copy_from_slice(&quantize(p[0], 0).to_le_bytes());
        rec[4..8].copy_from_slice(&quantize(p[1], 1).to_le_bytes());
        rec[8..12].copy_from_slice(&quantize(p[2], 2).to_le_bytes());
        let intensity = cloud.intensities().map_or(0, |v| v[i]);
        rec[12..14].copy_from_slice(&intensity.to_le_bytes());
        rec[14] = 0x09; // return 1 of 1
        rec[15] = cloud.classifications().map_or(0, |v| v[i]) & 0x1F;
        rec[16] = 0; // scan angle
        rec[17] = 0; // user data
        rec[18..20].copy_from_slice(&0u16.to_le_bytes()); // point source id
        let color = cloud.colors().map_or([0u8; 3], |c| c[i]);
        for (ch, &v) in color.iter().enumerate() {
            // Widen 8-bit to 16-bit: v * 257 == (v << 8) | v.
            rec[20 + ch * 2..22 + ch * 2].copy_from_slice(&(u16::from(v) * 257).to_le_bytes());
        }
        w.write_all(&rec)?;
    }
    w.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn garbage_bytes_are_rejected() {
        assert!(read_las_bytes(b"definitely not a las file").is_err());
        assert!(read_las_bytes(&[0u8; 500]).is_err());
    }

    #[test]
    fn header_only_file_is_rejected() {
        let mut b = vec![0u8; 200];
        b[0..4].copy_from_slice(b"LASF");
        assert!(read_las_bytes(&b).is_err());
    }
}
