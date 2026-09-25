//! Point cloud file IO: LAS, PLY and XYZ, plus extension-dispatching
//! [`read()`] and [`write()`] helpers.

mod las;
mod ply;
mod xyz;

pub use las::{read_las, write_las};
pub use ply::{read_ply, write_ply};
pub use xyz::{read_xyz, write_xyz};

use crate::{Error, PointCloud, Result};
use std::path::Path;

fn extension_of(path: &Path) -> String {
    path.extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
}

/// Read a point cloud, picking the format from the file extension.
///
/// | Extension | Reader |
/// |---|---|
/// | `.las` | [`read_las`] |
/// | `.ply` | [`read_ply`] |
/// | `.xyz`, `.txt` | [`read_xyz`] |
///
/// Unknown extensions return [`Error::UnsupportedFormat`].
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::io::read("scan.las")?;
/// println!("{} points", cloud.len());
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn read<P: AsRef<Path>>(path: P) -> Result<PointCloud> {
    let path = path.as_ref();
    match extension_of(path).as_str() {
        "las" => read_las(path),
        "ply" => read_ply(path),
        "xyz" | "txt" => read_xyz(path),
        other => Err(Error::UnsupportedFormat(format!(
            "cannot read {:?}: unknown extension {other:?}",
            path.display()
        ))),
    }
}

/// Write a point cloud, picking the format from the file extension
/// (`.las`, `.ply`, `.xyz` or `.txt`).
///
/// Unknown extensions return [`Error::UnsupportedFormat`].
///
/// # Examples
/// ```no_run
/// let cloud = pointcloud_rs::PointCloud::from_positions(vec![[1.0, 2.0, 3.0]]);
/// pointcloud_rs::io::write("out.ply", &cloud)?;
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
pub fn write<P: AsRef<Path>>(path: P, cloud: &PointCloud) -> Result<()> {
    let path = path.as_ref();
    match extension_of(path).as_str() {
        "las" => write_las(path, cloud),
        "ply" => write_ply(path, cloud),
        "xyz" | "txt" => write_xyz(path, cloud),
        other => Err(Error::UnsupportedFormat(format!(
            "cannot write {:?}: unknown extension {other:?}",
            path.display()
        ))),
    }
}
