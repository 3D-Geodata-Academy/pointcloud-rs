//! End-to-end tests: format round trips, robustness against corrupt files,
//! and correctness of the processing ops.

use pointcloud_rs::{io, ops, Point, PointCloud};
use std::fs;

/// A small cloud exercising every column: negative coords, colors,
/// intensities and (LAS 1.2 compatible, < 32) classification codes.
fn full_cloud() -> PointCloud {
    let positions = vec![
        [100.123, -50.456, 12.789],
        [101.001, -49.999, 13.5],
        [99.5, -51.25, 11.0],
        [100.0, -50.0, 12.0],
    ];
    let colors = vec![[255, 0, 0], [0, 255, 0], [0, 0, 255], [10, 20, 30]];
    let intensities = vec![0, 100, 65535, 4242];
    let classifications = vec![2, 6, 31, 0];
    PointCloud::from_parts(
        positions,
        Some(colors),
        Some(intensities),
        Some(classifications),
    )
    .unwrap()
}

fn assert_positions_close(a: &PointCloud, b: &PointCloud, tol: f64) {
    assert_eq!(a.len(), b.len());
    for (p, q) in a.positions().iter().zip(b.positions()) {
        for axis in 0..3 {
            assert!(
                (p[axis] - q[axis]).abs() <= tol,
                "positions differ beyond {tol}: {p:?} vs {q:?}"
            );
        }
    }
}

#[test]
fn las_round_trip_preserves_all_columns() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.las");
    let cloud = full_cloud();

    io::write_las(&path, &cloud).unwrap();
    let back = io::read_las(&path).unwrap();

    // LAS quantizes to millimeters.
    assert_positions_close(&cloud, &back, 1e-3);
    assert_eq!(cloud.colors(), back.colors());
    assert_eq!(cloud.intensities(), back.intensities());
    assert_eq!(cloud.classifications(), back.classifications());
}

#[test]
fn truncated_las_returns_err() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.las");
    io::write_las(&path, &full_cloud()).unwrap();

    let bytes = fs::read(&path).unwrap();
    // Cut mid-record: header (227) + 1.5 records (26 bytes each).
    let cut = &bytes[..227 + 26 + 13];
    let truncated = dir.path().join("truncated.las");
    fs::write(&truncated, cut).unwrap();

    let err = io::read_las(&truncated);
    assert!(err.is_err(), "truncated LAS must not parse: {err:?}");

    // Header cut short must also fail cleanly.
    let stub = dir.path().join("stub.las");
    fs::write(&stub, &bytes[..100]).unwrap();
    assert!(io::read_las(&stub).is_err());
}

#[test]
fn absurd_las_headers_return_err() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.las");
    io::write_las(&path, &full_cloud()).unwrap();
    let bytes = fs::read(&path).unwrap();

    // Point count far beyond what the file holds.
    let mut lying = bytes.clone();
    lying[107..111].copy_from_slice(&u32::MAX.to_le_bytes());
    let p = dir.path().join("lying.las");
    fs::write(&p, &lying).unwrap();
    assert!(io::read_las(&p).is_err());

    // Point data offset beyond the end of the file.
    let mut far = bytes.clone();
    far[96..100].copy_from_slice(&u32::MAX.to_le_bytes());
    let p = dir.path().join("far.las");
    fs::write(&p, &far).unwrap();
    assert!(io::read_las(&p).is_err());

    // Zero coordinate scale.
    let mut zero_scale = bytes;
    zero_scale[131..139].copy_from_slice(&0.0f64.to_le_bytes());
    let p = dir.path().join("zeroscale.las");
    fs::write(&p, &zero_scale).unwrap();
    assert!(io::read_las(&p).is_err());
}

#[test]
fn ply_round_trip_preserves_all_columns() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.ply");
    let cloud = full_cloud();

    io::write_ply(&path, &cloud).unwrap();
    let back = io::read_ply(&path).unwrap();

    // PLY stores double coordinates: exact round trip.
    assert_eq!(cloud.positions(), back.positions());
    assert_eq!(cloud.colors(), back.colors());
    assert_eq!(cloud.intensities(), back.intensities());
    assert_eq!(cloud.classifications(), back.classifications());
}

#[test]
fn ascii_ply_is_read() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.ply");
    fs::write(
        &path,
        "ply\nformat ascii 1.0\ncomment hand made\nelement vertex 2\n\
         property float x\nproperty float y\nproperty float z\n\
         property uchar red\nproperty uchar green\nproperty uchar blue\n\
         end_header\n\
         1.0 2.0 3.0 255 128 0\n\
         -4.5 5.5 -6.5 0 0 255\n",
    )
    .unwrap();

    let cloud = io::read_ply(&path).unwrap();
    assert_eq!(cloud.len(), 2);
    assert_eq!(cloud.positions()[1], [-4.5, 5.5, -6.5]);
    assert_eq!(cloud.colors().unwrap()[0], [255, 128, 0]);
}

#[test]
fn truncated_ply_returns_err() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.ply");
    io::write_ply(&path, &full_cloud()).unwrap();

    let bytes = fs::read(&path).unwrap();
    let cut = dir.path().join("cut.ply");
    fs::write(&cut, &bytes[..bytes.len() - 10]).unwrap();
    assert!(io::read_ply(&cut).is_err());
}

#[test]
fn xyz_round_trip_preserves_positions_and_colors() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.xyz");
    let cloud = full_cloud();

    io::write_xyz(&path, &cloud).unwrap();
    let back = io::read_xyz(&path).unwrap();

    // f64 Display prints the shortest round-trippable form: exact.
    assert_eq!(cloud.positions(), back.positions());
    assert_eq!(cloud.colors(), back.colors());
    assert!(back.intensities().is_none()); // dropped by the text format
}

#[test]
fn xyz_accepts_commas_and_comments() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cloud.xyz");
    fs::write(&path, "# a comment\n1.0,2.0,3.0\n\n4.0; 5.0; 6.0\n").unwrap();

    let cloud = io::read_xyz(&path).unwrap();
    assert_eq!(cloud.len(), 2);
    assert_eq!(cloud.positions()[1], [4.0, 5.0, 6.0]);
}

#[test]
fn xyz_rejects_bad_lines() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("bad.xyz");
    fs::write(&path, "1.0 2.0\n").unwrap();
    assert!(io::read_xyz(&path).is_err());

    fs::write(&path, "1.0 2.0 three\n").unwrap();
    assert!(io::read_xyz(&path).is_err());
}

#[test]
fn extension_dispatch_reads_and_writes() {
    let dir = tempfile::tempdir().unwrap();
    let cloud = full_cloud();

    for name in ["c.las", "c.ply", "c.xyz"] {
        let path = dir.path().join(name);
        io::write(&path, &cloud).unwrap();
        let back = io::read(&path).unwrap();
        assert_eq!(back.len(), cloud.len(), "{name}");
    }

    assert!(io::write(dir.path().join("c.obj"), &cloud).is_err());
    assert!(io::read(dir.path().join("c.obj")).is_err());
}

#[test]
fn voxel_downsample_averages_and_votes() {
    let positions = vec![
        // Voxel A: three points.
        [0.1, 0.1, 0.1],
        [0.3, 0.1, 0.1],
        [0.2, 0.3, 0.1],
        // Voxel B: one point, well away.
        [5.6, 0.1, 0.1],
    ];
    let colors = vec![[10, 20, 30], [30, 40, 50], [20, 30, 40], [200, 200, 200]];
    let intensities = vec![100, 200, 300, 1000];
    let classifications = vec![1, 1, 2, 5];
    let cloud = PointCloud::from_parts(
        positions,
        Some(colors),
        Some(intensities),
        Some(classifications),
    )
    .unwrap();

    let down = ops::voxel_downsample(&cloud, 1.0);
    assert_eq!(down.len(), 2);

    // Voxel A comes first (sorted by voxel coordinate).
    let p = down.positions()[0];
    assert!((p[0] - 0.2).abs() < 1e-12);
    assert!((p[1] - (0.5 / 3.0)).abs() < 1e-12);
    assert!((p[2] - 0.1).abs() < 1e-12);
    assert_eq!(down.colors().unwrap()[0], [20, 30, 40]); // mean color
    assert_eq!(down.intensities().unwrap()[0], 200); // mean intensity
    assert_eq!(down.classifications().unwrap()[0], 1); // majority class

    // Voxel B passes through untouched.
    assert_eq!(down.positions()[1], [5.6, 0.1, 0.1]);
    assert_eq!(down.classifications().unwrap()[1], 5);
}

#[test]
fn voxel_downsample_without_attributes() {
    let cloud = PointCloud::from_positions(vec![[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [9.0, 9.0, 9.0]]);
    let down = ops::voxel_downsample(&cloud, 1.0);
    assert_eq!(down.len(), 2);
    assert!(down.colors().is_none());
    assert!(down.intensities().is_none());
}

#[test]
fn normals_on_a_plane_point_up() {
    // A jittered-height plane: z is tiny compared to the XY spread.
    let mut positions = Vec::new();
    for i in 0..30 {
        for j in 0..30 {
            let z = if (i + j) % 2 == 0 { 0.001 } else { -0.001 };
            positions.push([f64::from(i) * 0.1, f64::from(j) * 0.1, z]);
        }
    }
    let cloud = PointCloud::from_positions(positions);

    let normals = ops::estimate_normals(&cloud, 0.25);
    assert_eq!(normals.len(), cloud.len());
    for n in &normals {
        assert!(n[2] > 0.99, "plane normal should be ~[0, 0, 1], got {n:?}");
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        assert!(
            (len - 1.0).abs() < 1e-4,
            "normal must be unit length: {n:?}"
        );
    }
}

#[test]
fn neighbor_grid_radius_query_is_exact() {
    let pts = vec![
        [0.0, 0.0, 0.0],
        [0.09, 0.0, 0.0],
        [0.0, 0.11, 0.0], // just outside r = 0.1
        [3.0, 3.0, 3.0],
    ];
    let grid = pointcloud_rs::NeighborGrid::build(&pts, 0.1);
    let mut n = grid.radius_neighbors([0.0, 0.0, 0.0], 0.1);
    n.sort_unstable();
    assert_eq!(n, vec![0, 1]);

    // Radius larger than the cell size still finds everything.
    let mut all = grid.radius_neighbors([0.0, 0.0, 0.0], 10.0);
    all.sort_unstable();
    assert_eq!(all, vec![0, 1, 2, 3]);
}

#[test]
fn random_subsample_is_deterministic_and_exact() {
    let cloud = PointCloud::from_positions((0..1000).map(|i| [f64::from(i), 0.0, 0.0]).collect());

    let a = ops::subsample_random(&cloud, 100, 7);
    let b = ops::subsample_random(&cloud, 100, 7);
    let c = ops::subsample_random(&cloud, 100, 8);
    assert_eq!(a.len(), 100);
    assert_eq!(a, b);
    assert_ne!(a, c);

    // Without replacement: all sampled points are distinct.
    let mut xs: Vec<i64> = a.positions().iter().map(|p| p[0] as i64).collect();
    xs.sort_unstable();
    xs.dedup();
    assert_eq!(xs.len(), 100);

    // Original order preserved.
    let ordered = a.positions().windows(2).all(|w| w[0][0] < w[1][0]);
    assert!(ordered);

    // Asking for more points than exist returns the cloud unchanged.
    assert_eq!(ops::subsample_random(&cloud, 5000, 1), cloud);
}

#[test]
fn nth_subsample_keeps_attributes_aligned() {
    let cloud = full_cloud();
    let thin = ops::subsample_nth(&cloud, 3);
    assert_eq!(thin.len(), 2); // points 0 and 3
    assert_eq!(thin.positions()[1], cloud.positions()[3]);
    assert_eq!(thin.colors().unwrap()[1], cloud.colors().unwrap()[3]);
    assert_eq!(
        thin.classifications().unwrap()[1],
        cloud.classifications().unwrap()[3]
    );
}

#[test]
fn point_cloud_invariants_are_enforced() {
    // Mismatched columns are rejected.
    assert!(
        PointCloud::from_parts(vec![[0.0; 3]; 2], Some(vec![[0, 0, 0]; 3]), None, None).is_err()
    );

    // Push schema is fixed by the first point.
    let mut cloud = PointCloud::new();
    cloud.push(Point::new([0.0; 3]).with_intensity(5)).unwrap();
    assert!(cloud.push(Point::new([1.0; 3])).is_err());
    assert!(cloud
        .push(Point::new([1.0; 3]).with_intensity(6).with_color([1, 2, 3]))
        .is_err());
    cloud.push(Point::new([1.0; 3]).with_intensity(6)).unwrap();
    assert_eq!(cloud.len(), 2);

    // set_* validates lengths.
    assert!(cloud.set_colors(Some(vec![[0, 0, 0]; 1])).is_err());
    assert!(cloud.set_colors(Some(vec![[0, 0, 0]; 2])).is_ok());
    assert!(cloud.set_colors(None).is_ok());
}

#[test]
fn empty_cloud_round_trips() {
    let dir = tempfile::tempdir().unwrap();
    let empty = PointCloud::new();
    for name in ["e.las", "e.ply", "e.xyz"] {
        let path = dir.path().join(name);
        io::write(&path, &empty).unwrap();
        let back = io::read(&path).unwrap();
        assert!(back.is_empty(), "{name}");
    }
}
