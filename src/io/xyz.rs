//! Plain text XYZ reading and writing: `x y z [r g b]` per line, separated
//! by whitespace, commas or semicolons.

use crate::{Error, PointCloud, Result};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

/// Read a plain text point file: one `x y z` or `x y z r g b` per line.
///
/// Values may be separated by whitespace, commas or semicolons. Empty lines
/// and lines starting with `#` or `//` are skipped. Colors are 0..=255;
/// extra columns beyond the sixth are ignored. The first data line decides
/// whether the file carries colors; a mix of colored and bare lines returns
/// [`Error::Parse`].
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::io::read_xyz("scan.xyz")?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn read_xyz<P: AsRef<Path>>(path: P) -> Result<PointCloud> {
    let text = std::fs::read_to_string(path)?;
    let mut positions: Vec<[f64; 3]> = Vec::new();
    let mut colors: Vec<[u8; 3]> = Vec::new();
    let mut has_color = false;

    for (line_no, line) in text.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with("//") {
            continue;
        }
        let mut vals = [0.0f64; 6];
        let mut count = 0usize;
        for tok in trimmed
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .filter(|t| !t.is_empty())
        {
            if count == 6 {
                break; // extra columns ignored
            }
            vals[count] = tok
                .parse::<f64>()
                .map_err(|_| Error::Parse(format!("line {}: bad number {:?}", line_no + 1, tok)))?;
            count += 1;
        }
        if count < 3 {
            return Err(Error::Parse(format!(
                "line {}: expected at least x y z, found {count} values",
                line_no + 1
            )));
        }
        let line_has_color = count >= 6;
        if positions.is_empty() {
            has_color = line_has_color;
        } else if line_has_color != has_color {
            return Err(Error::Parse(format!(
                "line {}: inconsistent columns (file mixes colored and bare points)",
                line_no + 1
            )));
        }
        positions.push([vals[0], vals[1], vals[2]]);
        if has_color {
            colors.push([
                vals[3].round().clamp(0.0, 255.0) as u8,
                vals[4].round().clamp(0.0, 255.0) as u8,
                vals[5].round().clamp(0.0, 255.0) as u8,
            ]);
        }
    }
    PointCloud::from_parts(positions, has_color.then_some(colors), None, None)
}

/// Write `cloud` as plain text: one `x y z` (plus `r g b` when the cloud has
/// colors) per line, space separated. Coordinates are printed with full
/// `f64` round trip precision. Intensity and classification columns have no
/// place in this format and are dropped.
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::PointCloud::from_positions(vec![[1.0, 2.0, 3.0]]);
/// pointcloud_rs::io::write_xyz("out.xyz", &cloud)?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn write_xyz<P: AsRef<Path>>(path: P, cloud: &PointCloud) -> Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);
    for i in 0..cloud.len() {
        let p = cloud.positions()[i];
        match cloud.colors() {
            Some(c) => writeln!(
                w,
                "{} {} {} {} {} {}",
                p[0], p[1], p[2], c[i][0], c[i][1], c[i][2]
            )?,
            None => writeln!(w, "{} {} {}", p[0], p[1], p[2])?,
        }
    }
    w.flush()?;
    Ok(())
}
