//! PLY point cloud reading (binary little/big endian and ASCII) and writing
//! (binary little endian).
//!
//! Only the `vertex` element is read: `x`/`y`/`z` (float or double) plus
//! optional `red`/`green`/`blue`, `intensity` and `classification`
//! properties. `alpha`, normals and any other scalar properties are skipped
//! (their bytes still count toward the record stride). Face elements are
//! ignored.

use crate::{Error, PointCloud, Result};
use memmap2::Mmap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PlyFormat {
    Ascii,
    BinaryLe,
    BinaryBe,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PropKind {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PropKind {
    fn parse(t: &str) -> Option<Self> {
        Some(match t {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return None,
        })
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }

    fn is_float(self) -> bool {
        matches!(self, Self::F32 | Self::F64)
    }
}

struct PlyProp {
    name: String,
    kind: PropKind,
}

struct PlyHeader {
    format: PlyFormat,
    vertex_count: usize,
    props: Vec<PlyProp>,
    data_offset: usize,
    /// Total rows of elements declared before `vertex` (for skipping in
    /// ASCII files; binary files with such elements are unsupported).
    rows_before_vertex: usize,
}

fn parse_header(b: &[u8]) -> Result<PlyHeader> {
    if b.len() < 4 || &b[0..3] != b"ply" {
        return Err(Error::Parse("not a PLY file (missing ply magic)".into()));
    }
    let needle: &[u8] = b"end_header";
    let pos = b
        .windows(needle.len())
        .position(|w| w == needle)
        .ok_or_else(|| Error::Parse("PLY header has no end_header line".into()))?;
    let mut data_offset = pos + needle.len();
    while data_offset < b.len() && b[data_offset] != b'\n' {
        data_offset += 1;
    }
    data_offset += 1;

    let text = std::str::from_utf8(&b[..pos])
        .map_err(|_| Error::Parse("PLY header is not valid UTF-8".into()))?;
    let mut format = None;
    let mut vertex_count = 0usize;
    let mut props: Vec<PlyProp> = Vec::new();
    let mut in_vertex = false;
    let mut seen_vertex = false;
    let mut rows_before_vertex = 0usize;
    for line in text.lines() {
        let mut it = line.split_whitespace();
        match it.next() {
            Some("format") => {
                format = Some(match it.next() {
                    Some("ascii") => PlyFormat::Ascii,
                    Some("binary_little_endian") => PlyFormat::BinaryLe,
                    Some("binary_big_endian") => PlyFormat::BinaryBe,
                    other => {
                        return Err(Error::Parse(format!(
                            "unknown PLY format {:?}",
                            other.unwrap_or("")
                        )))
                    }
                });
            }
            Some("element") => {
                let name = it.next().unwrap_or("");
                let count: usize = it.next().and_then(|s| s.parse().ok()).unwrap_or(0);
                in_vertex = name == "vertex";
                if in_vertex {
                    if seen_vertex {
                        return Err(Error::Parse("PLY declares two vertex elements".into()));
                    }
                    seen_vertex = true;
                    vertex_count = count;
                } else if !seen_vertex {
                    rows_before_vertex += count;
                }
            }
            Some("property") if in_vertex => {
                let t = it.next().unwrap_or("");
                if t == "list" {
                    return Err(Error::UnsupportedFormat(
                        "PLY vertex element with a list property".into(),
                    ));
                }
                let kind = PropKind::parse(t)
                    .ok_or_else(|| Error::Parse(format!("unknown PLY property type {t:?}")))?;
                let name = it.next().unwrap_or("").to_string();
                props.push(PlyProp { name, kind });
            }
            _ => {} // comment, obj_info, properties of other elements
        }
    }
    let format = format.ok_or_else(|| Error::Parse("PLY header has no format line".into()))?;
    if !seen_vertex {
        return Err(Error::Parse("PLY has no vertex element".into()));
    }
    Ok(PlyHeader {
        format,
        vertex_count,
        props,
        data_offset,
        rows_before_vertex,
    })
}

/// A vertex property we extract: its index in the property list, its byte
/// offset within a binary record, and its type.
#[derive(Clone, Copy)]
struct Field {
    index: usize,
    offset: usize,
    kind: PropKind,
}

#[derive(Default)]
struct Layout {
    stride: usize,
    x: Option<Field>,
    y: Option<Field>,
    z: Option<Field>,
    r: Option<Field>,
    g: Option<Field>,
    b: Option<Field>,
    intensity: Option<Field>,
    classification: Option<Field>,
}

fn layout(props: &[PlyProp]) -> Layout {
    let mut l = Layout::default();
    let mut offset = 0usize;
    for (index, p) in props.iter().enumerate() {
        let f = Some(Field {
            index,
            offset,
            kind: p.kind,
        });
        match p.name.as_str() {
            "x" => l.x = f,
            "y" => l.y = f,
            "z" => l.z = f,
            "red" | "r" | "diffuse_red" => l.r = f,
            "green" | "g" | "diffuse_green" => l.g = f,
            "blue" | "b" | "diffuse_blue" => l.b = f,
            "intensity" => l.intensity = f,
            "classification" | "class" => l.classification = f,
            _ => {} // alpha, nx/ny/nz, arbitrary scalars: skipped
        }
        offset += p.kind.size();
    }
    l.stride = offset;
    l
}

/// Read one property value from a binary record as `f64`.
fn value(rec: &[u8], f: Field, le: bool) -> f64 {
    let o = f.offset;
    match f.kind {
        PropKind::I8 => f64::from(rec[o] as i8),
        PropKind::U8 => f64::from(rec[o]),
        PropKind::I16 => {
            let a = [rec[o], rec[o + 1]];
            f64::from(if le {
                i16::from_le_bytes(a)
            } else {
                i16::from_be_bytes(a)
            })
        }
        PropKind::U16 => {
            let a = [rec[o], rec[o + 1]];
            f64::from(if le {
                u16::from_le_bytes(a)
            } else {
                u16::from_be_bytes(a)
            })
        }
        PropKind::I32 => {
            let a = [rec[o], rec[o + 1], rec[o + 2], rec[o + 3]];
            f64::from(if le {
                i32::from_le_bytes(a)
            } else {
                i32::from_be_bytes(a)
            })
        }
        PropKind::U32 => {
            let a = [rec[o], rec[o + 1], rec[o + 2], rec[o + 3]];
            f64::from(if le {
                u32::from_le_bytes(a)
            } else {
                u32::from_be_bytes(a)
            })
        }
        PropKind::F32 => {
            let a = [rec[o], rec[o + 1], rec[o + 2], rec[o + 3]];
            f64::from(if le {
                f32::from_le_bytes(a)
            } else {
                f32::from_be_bytes(a)
            })
        }
        PropKind::F64 => {
            let a: [u8; 8] = rec[o..o + 8].try_into().expect("8 bytes");
            if le {
                f64::from_le_bytes(a)
            } else {
                f64::from_be_bytes(a)
            }
        }
    }
}

/// Convert a raw color property value to `u8`: floats are treated as
/// normalized 0..=1, integers are clamped to 0..=255.
fn to_color_u8(v: f64, kind: PropKind) -> u8 {
    if kind.is_float() {
        (v.clamp(0.0, 1.0) * 255.0).round() as u8
    } else {
        v.clamp(0.0, 255.0) as u8
    }
}

fn to_intensity_u16(v: f64) -> u16 {
    v.round().clamp(0.0, 65535.0) as u16
}

fn to_class_u8(v: f64) -> u8 {
    v.round().clamp(0.0, 255.0) as u8
}

/// Read a point cloud PLY file: binary little endian, binary big endian or
/// ASCII.
///
/// Reads `x`/`y`/`z` (float or double) and, when present, `red`/`green`/
/// `blue` colors, `intensity` and `classification`. Other properties
/// (alpha, normals, arbitrary scalars) are skipped; face elements are
/// ignored. Truncated or malformed files return [`Error`] instead of
/// panicking.
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::io::read_ply("scan.ply")?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn read_ply<P: AsRef<Path>>(path: P) -> Result<PointCloud> {
    let file = File::open(path)?;
    let mmap = unsafe { Mmap::map(&file)? };
    read_ply_bytes(&mmap)
}

fn read_ply_bytes(b: &[u8]) -> Result<PointCloud> {
    let h = parse_header(b)?;
    if h.vertex_count == 0 {
        return Ok(PointCloud::new());
    }
    let l = layout(&h.props);
    let (x, y, z) = match (l.x, l.y, l.z) {
        (Some(x), Some(y), Some(z)) => (x, y, z),
        _ => {
            return Err(Error::Parse(
                "PLY vertex element lacks x/y/z properties".into(),
            ))
        }
    };
    if h.data_offset > b.len() {
        return Err(Error::Parse("PLY data truncated inside the header".into()));
    }
    let data = &b[h.data_offset..];
    match h.format {
        PlyFormat::Ascii => read_ascii(data, &h, &l, (x, y, z)),
        PlyFormat::BinaryLe | PlyFormat::BinaryBe => {
            if h.rows_before_vertex > 0 {
                return Err(Error::UnsupportedFormat(
                    "binary PLY with non-vertex elements before the vertex element".into(),
                ));
            }
            read_binary(data, &h, &l, (x, y, z), h.format == PlyFormat::BinaryLe)
        }
    }
}

fn read_binary(
    data: &[u8],
    h: &PlyHeader,
    l: &Layout,
    (x, y, z): (Field, Field, Field),
    le: bool,
) -> Result<PointCloud> {
    let stride = l.stride;
    let needed = stride
        .checked_mul(h.vertex_count)
        .ok_or_else(|| Error::Parse("PLY vertex count overflows the address space".into()))?;
    if data.len() < needed {
        return Err(Error::Parse(format!(
            "PLY data truncated: {} vertices of {} bytes do not fit in {} bytes",
            h.vertex_count,
            stride,
            data.len()
        )));
    }
    let n = h.vertex_count;
    let rec = |i: usize| &data[i * stride..(i + 1) * stride];

    let positions: Vec<[f64; 3]> = crate::parallel::map_indexed(n, |i| {
        let r = rec(i);
        [value(r, x, le), value(r, y, le), value(r, z, le)]
    });
    let colors = match (l.r, l.g, l.b) {
        (Some(r), Some(g), Some(bl)) => Some(crate::parallel::map_indexed(n, |i| {
            let rc = rec(i);
            [
                to_color_u8(value(rc, r, le), r.kind),
                to_color_u8(value(rc, g, le), g.kind),
                to_color_u8(value(rc, bl, le), bl.kind),
            ]
        })),
        _ => None,
    };
    let intensities = l
        .intensity
        .map(|f| crate::parallel::map_indexed(n, |i| to_intensity_u16(value(rec(i), f, le))));
    let classifications = l
        .classification
        .map(|f| crate::parallel::map_indexed(n, |i| to_class_u8(value(rec(i), f, le))));
    PointCloud::from_parts(positions, colors, intensities, classifications)
}

fn read_ascii(
    data: &[u8],
    h: &PlyHeader,
    l: &Layout,
    (x, y, z): (Field, Field, Field),
) -> Result<PointCloud> {
    let text = std::str::from_utf8(data)
        .map_err(|_| Error::Parse("ASCII PLY data is not valid UTF-8".into()))?;
    let n = h.vertex_count;
    let n_props = h.props.len();
    let mut positions = Vec::with_capacity(n);
    let mut colors =
        matches!((l.r, l.g, l.b), (Some(_), Some(_), Some(_))).then(|| Vec::with_capacity(n));
    let mut intensities = l.intensity.map(|_| Vec::with_capacity(n));
    let mut classifications = l.classification.map(|_| Vec::with_capacity(n));

    let mut row = vec![0.0f64; n_props];
    let mut rows_read = 0usize;
    for line in text.lines().skip(h.rows_before_vertex) {
        if rows_read == n {
            break; // face or other trailing elements: ignored
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let mut count = 0usize;
        for tok in trimmed.split_whitespace() {
            if count >= n_props {
                break;
            }
            row[count] = tok.parse::<f64>().map_err(|_| {
                Error::Parse(format!("ASCII PLY vertex {rows_read}: bad number {tok:?}"))
            })?;
            count += 1;
        }
        if count < n_props {
            return Err(Error::Parse(format!(
                "ASCII PLY vertex {rows_read} has {count} values, expected {n_props}"
            )));
        }
        positions.push([row[x.index], row[y.index], row[z.index]]);
        if let (Some(out), (Some(r), Some(g), Some(bl))) = (colors.as_mut(), (l.r, l.g, l.b)) {
            out.push([
                to_color_u8(row[r.index], r.kind),
                to_color_u8(row[g.index], g.kind),
                to_color_u8(row[bl.index], bl.kind),
            ]);
        }
        if let (Some(out), Some(f)) = (intensities.as_mut(), l.intensity) {
            out.push(to_intensity_u16(row[f.index]));
        }
        if let (Some(out), Some(f)) = (classifications.as_mut(), l.classification) {
            out.push(to_class_u8(row[f.index]));
        }
        rows_read += 1;
    }
    if rows_read < n {
        return Err(Error::Parse(format!(
            "ASCII PLY truncated: {rows_read} of {n} vertices present"
        )));
    }
    PointCloud::from_parts(positions, colors, intensities, classifications)
}

/// Write `cloud` as a binary little endian PLY file.
///
/// Positions are stored as `double x/y/z`; color (`uchar red/green/blue`),
/// intensity (`ushort intensity`) and classification
/// (`uchar classification`) properties are written only when the cloud
/// carries them, so a round trip preserves every column exactly.
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::PointCloud::from_positions(vec![[1.0, 2.0, 3.0]]);
/// pointcloud_rs::io::write_ply("out.ply", &cloud)?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn write_ply<P: AsRef<Path>>(path: P, cloud: &PointCloud) -> Result<()> {
    let mut header = String::from("ply\nformat binary_little_endian 1.0\n");
    header.push_str(concat!(
        "comment generated by pointcloud-rs ",
        env!("CARGO_PKG_VERSION"),
        "\n"
    ));
    header.push_str(&format!("element vertex {}\n", cloud.len()));
    header.push_str("property double x\nproperty double y\nproperty double z\n");
    if cloud.colors().is_some() {
        header.push_str("property uchar red\nproperty uchar green\nproperty uchar blue\n");
    }
    if cloud.intensities().is_some() {
        header.push_str("property ushort intensity\n");
    }
    if cloud.classifications().is_some() {
        header.push_str("property uchar classification\n");
    }
    header.push_str("end_header\n");

    let file = File::create(path)?;
    let mut w = BufWriter::new(file);
    w.write_all(header.as_bytes())?;
    for i in 0..cloud.len() {
        let p = cloud.positions()[i];
        w.write_all(&p[0].to_le_bytes())?;
        w.write_all(&p[1].to_le_bytes())?;
        w.write_all(&p[2].to_le_bytes())?;
        if let Some(c) = cloud.colors() {
            w.write_all(&c[i])?;
        }
        if let Some(v) = cloud.intensities() {
            w.write_all(&v[i].to_le_bytes())?;
        }
        if let Some(v) = cloud.classifications() {
            w.write_all(&[v[i]])?;
        }
    }
    w.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn garbage_bytes_are_rejected() {
        assert!(read_ply_bytes(b"not a ply file").is_err());
        assert!(read_ply_bytes(b"ply\nformat ascii 1.0\n").is_err()); // no end_header
    }

    #[test]
    fn truncated_binary_body_is_rejected() {
        let hdr = b"ply\nformat binary_little_endian 1.0\nelement vertex 10\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
        let mut file = hdr.to_vec();
        file.extend_from_slice(&[0u8; 12]); // one vertex instead of ten
        assert!(read_ply_bytes(&file).is_err());
    }

    #[test]
    fn big_endian_binary_is_read() {
        let hdr = b"ply\nformat binary_big_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
        let mut file = hdr.to_vec();
        for v in [1.0f32, 2.0, 3.0, -4.0, 5.5, 6.25] {
            file.extend_from_slice(&v.to_be_bytes());
        }
        let cloud = read_ply_bytes(&file).unwrap();
        assert_eq!(cloud.len(), 2);
        assert_eq!(cloud.positions()[0], [1.0, 2.0, 3.0]);
        assert_eq!(cloud.positions()[1], [-4.0, 5.5, 6.25]);
    }
}
