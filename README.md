# pointcloud-rs

**The 3D point cloud library for Rust.**

Fast, lightweight point cloud IO and processing: LAS, PLY, XYZ, bounds, voxel down-sampling, normal estimation. `pointcloud-rs` is the open source foundation of the [Neurones 3D Engine](https://github.com/florentpoux): the small, dependency-light core that the engine builds on, extracted so any Rust project can use it.

- **100% Rust**, no C bindings, no build scripts.
- **Two dependencies total**: `memmap2`, and `rayon` behind the default-on `parallel` feature. Disable it and the crate is serial with a single dependency.
- **Robust by construction**: corrupt, truncated or hostile files return `Err`, never a panic. Every header field that controls a slice is validated against the real file length first.
- **Fast**: LAS and binary PLY are memory-mapped and parsed in parallel across all cores.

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

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
