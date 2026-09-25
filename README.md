# pointcloud-rs

[![crates.io](https://img.shields.io/crates/v/pointcloud-rs.svg)](https://crates.io/crates/pointcloud-rs)
[![docs.rs](https://docs.rs/pointcloud-rs/badge.svg)](https://docs.rs/pointcloud-rs)
[![CI](https://github.com/neurones3d/pointcloud-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/neurones3d/pointcloud-rs/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

**The 3D point cloud library for Rust.**

Fast, lightweight point cloud IO and processing: LAS, PLY, XYZ, bounds, voxel down-sampling, normal
estimation. `pointcloud-rs` is the open-source core of **[Neurones 3D](https://neurones3d.com/)**, the
offline point cloud and Gaussian splatting software: the small, dependency-light part of its engine,
extracted so any Rust project can use it.

- **100% Rust**, no C bindings, no build scripts.
- **Two dependencies total**: `memmap2`, and `rayon` behind the default-on `parallel` feature. Disable it and the crate is serial with a single dependency.
- **Robust by construction**: corrupt, truncated or hostile files return `Err`, never a panic. Every header field that controls a slice is validated against the real file length first.
- **Fast**: LAS and binary PLY are memory-mapped and parsed in parallel across all cores.

## Measured

`cargo run --release --example info -- PCID5_Area_4.las` on the S3DIS Area 4 laser scan
(**43,470,014 points**, LAS with color, intensity and classification, 1.48 GB), AMD Ryzen 9 5900X
(12 cores), 32 GB, NVMe SSD, Rust 1.96:

| Step | Time |
|---|---|
| Read the whole file (first run, file not cached) | **1.21 s** |
| Read the whole file (file in the OS cache) | **0.57 s** |
| Voxel down-sample at 5 cm, to 1,890,639 points | **2.4 s** |

About **76 million points a second** from a cached file. Run the same example on your own data.

## Quick start

```toml
[dependencies]
pointcloud-rs = "0.1"
```

```rust
use pointcloud_rs::{io, ops};

fn main() -> pointcloud_rs::Result<()> {
    // Format picked from the extension: .las, .ply, .xyz, .txt
    let cloud = io::read("scan.las")?;
    println!("{} points, bounds {:?}", cloud.len(), cloud.bounds());

    // Thin to one point per 5 cm voxel (averages color and intensity,
    // majority-votes classification).
    let sparse = ops::voxel_downsample(&cloud, 0.05);

    // PCA normals over a spatial hash grid, oriented toward +Z.
    let normals = ops::estimate_normals(&sparse, 0.15);
    println!("first normal: {:?}", normals[0]);

    io::write("sparse.ply", &sparse)?;
    Ok(())
}
```

## What is in the box

| Capability | Details |
|---|---|
| `PointCloud` | Structure-of-arrays container: positions (`f64`) plus optional color, intensity and classification columns, with the equal-length invariant enforced |
| LAS read | Versions 1.2 to 1.4, point formats 0, 1, 2, 3, 6, 7, 8; memory-mapped, parallel; scale/offset applied; RGB, intensity, classification |
| LAS write | Version 1.2, point format 2, with auto scale/offset from bounds |
| PLY read | Binary little/big endian and ASCII; float or double coordinates; color, intensity, classification |
| PLY write | Binary little endian, round-trip exact |
| XYZ read/write | Whitespace, comma or semicolon separated `x y z [r g b]` text |
| `voxel_downsample` | One centroid per voxel; averages color and intensity, majority-votes classification; parallel and deterministic |
| `subsample_random` | Seeded, without replacement, order preserving |
| `subsample_nth` | Every k-th point |
| `estimate_normals` | PCA over radius neighborhoods (Jacobi eigensolver), oriented to +Z |
| `NeighborGrid` | Public spatial hash grid with exact radius queries |

## Feature flags

| Feature | Default | Effect |
|---|---|---|
| `parallel` | yes | Parse files and process points on all cores with rayon |

`default-features = false` gives a fully serial build whose only dependency is `memmap2`.

## Roadmap

- LAZ (compressed LAS) reading
- E57 reading
- KD-tree neighbor queries for k-nearest-neighbor normals
- Plane and primitive fitting

## Citing

If you use pointcloud-rs in research, cite it with [CITATION.cff](CITATION.cff) (GitHub's
*Cite this repository* button gives BibTeX and APA).

## Neurones 3D

For the whole job without code: AI classification, segmentation, dimensioned floor plans with
sections and elevations (DXF, PDF, SVG), DTM and contours, change detection and Gaussian splats,
see **[Neurones 3D](https://neurones3d.com/)**, free to run for Windows, by the same author.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
