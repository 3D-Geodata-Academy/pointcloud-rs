//! Fast, lightweight point cloud IO and processing for Rust.
//!
//! `pointcloud-rs` is the open source foundation of the [Neurones 3D](https://neurones3d.com/) engine,
//! by Florent Poux and the [3D Geodata Academy](https://learngeodata.eu):
//! a small, dependency-light crate for reading, writing and processing 3D
//! point clouds.
//!
//! # Highlights
//!
//! - [`PointCloud`]: a compact structure-of-arrays container with optional
//!   per-point color, intensity and classification columns, plus bounds,
//!   centroid, translation and point iteration.
//! - [`io`]: memory-mapped LAS (1.2 to 1.4), PLY (binary little/big endian
//!   and ASCII) and XYZ text readers and writers, with extension-dispatching
//!   [`io::read`] / [`io::write`]. Malformed and truncated files return
//!   [`Error`], never a panic.
//! - [`ops`]: voxel down-sampling, random and every-nth subsampling, and PCA
//!   normal estimation over a spatial hash grid ([`NeighborGrid`]).
//! - Two dependencies total: `memmap2`, and `rayon` behind the default-on
//!   `parallel` feature.
//!
//! # Quick start
//!
//! ```
//! use pointcloud_rs::{ops, Point, PointCloud};
//!
//! // Build a small cloud; for files use `pointcloud_rs::io::read("scan.las")`.
//! let mut cloud = PointCloud::new();
//! for i in 0..100 {
//!     let x = f64::from(i % 10) * 0.1;
//!     let y = f64::from(i / 10) * 0.1;
//!     cloud.push(Point::new([x, y, 0.0]))?;
//! }
//!
//! let bounds = cloud.bounds();
//! assert!(bounds.diagonal() > 0.0);
//!
//! // Thin the cloud on a voxel grid.
//! let sparse = ops::voxel_downsample(&cloud, 0.35);
//! assert!(sparse.len() < cloud.len());
//!
//! // Estimate normals: this flat cloud points straight up.
//! let normals = ops::estimate_normals(&cloud, 0.25);
//! assert!(normals.iter().all(|n| n[2] > 0.9));
//! # Ok::<(), pointcloud_rs::Error>(())
//! ```
//!
//! # Feature flags
//!
//! - `parallel` (default): parse files and process points on all cores with
//!   rayon. Disable with `default-features = false` for a serial build whose
//!   only dependency is `memmap2`.

#![warn(missing_docs)]

mod cloud;
mod error;
pub mod io;
pub mod ops;
mod parallel;

pub use cloud::{Aabb, Point, PointCloud, PointIter};
pub use error::{Error, Result};
pub use io::{read, write};
pub use ops::NeighborGrid;
