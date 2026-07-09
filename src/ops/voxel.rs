//! Voxel-grid down-sampling.

use crate::PointCloud;
use std::collections::HashMap;

type VoxelKey = (i64, i64, i64);

/// Running per-voxel accumulator: position sum, color sum, intensity sum and
/// a Boyer-Moore majority vote for the classification.
#[derive(Clone)]
struct VoxelAcc {
    sum: [f64; 3],
    count: u64,
    color: [u64; 3],
    intensity: u64,
    class: u8,
    class_votes: i64,
}

impl VoxelAcc {
    fn new() -> Self {
        Self {
            sum: [0.0; 3],
            count: 0,
            color: [0; 3],
            intensity: 0,
            class: 0,
            class_votes: 0,
        }
    }

    fn add(
        &mut self,
        p: [f64; 3],
        color: Option<[u8; 3]>,
        intensity: Option<u16>,
        class: Option<u8>,
    ) {
        self.sum[0] += p[0];
        self.sum[1] += p[1];
        self.sum[2] += p[2];
        self.count += 1;
        if let Some(c) = color {
            self.color[0] += u64::from(c[0]);
            self.color[1] += u64::from(c[1]);
            self.color[2] += u64::from(c[2]);
        }
        if let Some(i) = intensity {
            self.intensity += u64::from(i);
        }
        if let Some(k) = class {
            // Boyer-Moore majority vote: O(1) memory per voxel.
            if self.class_votes == 0 {
                self.class = k;
                self.class_votes = 1;
            } else if self.class == k {
                self.class_votes += 1;
            } else {
                self.class_votes -= 1;
            }
        }
    }

    fn merge(&mut self, other: &VoxelAcc) {
        self.sum[0] += other.sum[0];
        self.sum[1] += other.sum[1];
        self.sum[2] += other.sum[2];
        self.count += other.count;
        self.color[0] += other.color[0];
        self.color[1] += other.color[1];
        self.color[2] += other.color[2];
        self.intensity += other.intensity;
        // Merging two Boyer-Moore states keeps the majority property.
        if self.class == other.class {
            self.class_votes += other.class_votes;
        } else if other.class_votes > self.class_votes {
            self.class = other.class;
            self.class_votes = other.class_votes - self.class_votes;
        } else {
            self.class_votes -= other.class_votes;
        }
    }
}

/// Down-sample `cloud` on a uniform voxel grid of `voxel_size`.
///
/// Each occupied voxel contributes exactly one output point: the centroid of
/// the points inside it. Attribute columns present on the input are carried
/// over as the per-voxel average (color, intensity) or the most common value
/// (classification, by majority vote). Output points are ordered by voxel
/// coordinate, so the result is deterministic.
///
/// Runs on all cores when the `parallel` feature (default) is enabled.
///
/// # Panics
///
/// Panics if `voxel_size` is not a positive finite number.
///
/// # Examples
/// ```
/// use pointcloud_rs::{ops, PointCloud};
///
/// let cloud = PointCloud::from_positions(vec![
///     [0.1, 0.1, 0.1], // same voxel as the next point
///     [0.3, 0.1, 0.1],
///     [5.0, 0.1, 0.1], // its own voxel
/// ]);
/// let down = ops::voxel_downsample(&cloud, 1.0);
///
/// assert_eq!(down.len(), 2);
/// assert!((down.positions()[0][0] - 0.2).abs() < 1e-12); // centroid of the pair
/// ```
pub fn voxel_downsample(cloud: &PointCloud, voxel_size: f64) -> PointCloud {
    assert!(
        voxel_size > 0.0 && voxel_size.is_finite(),
        "voxel_size must be a positive finite number"
    );
    if cloud.is_empty() {
        return PointCloud::new();
    }
    let min = cloud.bounds().min;
    let inv = 1.0 / voxel_size;

    let cells = collect_cells(cloud, min, inv);

    // Sort by voxel coordinate: hash-map iteration order must never decide
    // the output.
    let mut entries: Vec<(VoxelKey, VoxelAcc)> = cells.into_iter().collect();
    entries.sort_unstable_by_key(|(k, _)| *k);

    let n = entries.len();
    let mut positions = Vec::with_capacity(n);
    let mut colors = cloud.colors().map(|_| Vec::with_capacity(n));
    let mut intensities = cloud.intensities().map(|_| Vec::with_capacity(n));
    let mut classifications = cloud.classifications().map(|_| Vec::with_capacity(n));
    for (_, acc) in &entries {
        let inv_n = 1.0 / acc.count as f64;
        positions.push([acc.sum[0] * inv_n, acc.sum[1] * inv_n, acc.sum[2] * inv_n]);
        if let Some(v) = colors.as_mut() {
            v.push([
                (acc.color[0] / acc.count) as u8,
                (acc.color[1] / acc.count) as u8,
                (acc.color[2] / acc.count) as u8,
            ]);
        }
        if let Some(v) = intensities.as_mut() {
            v.push((acc.intensity / acc.count) as u16);
        }
        if let Some(v) = classifications.as_mut() {
            v.push(acc.class);
        }
    }
    PointCloud::from_parts(positions, colors, intensities, classifications)
        .expect("voxel columns have equal lengths")
}

#[inline]
fn voxel_key(p: [f64; 3], min: [f64; 3], inv: f64) -> VoxelKey {
    (
        ((p[0] - min[0]) * inv).floor() as i64,
        ((p[1] - min[1]) * inv).floor() as i64,
        ((p[2] - min[2]) * inv).floor() as i64,
    )
}

fn add_point(
    map: &mut HashMap<VoxelKey, VoxelAcc>,
    cloud: &PointCloud,
    i: usize,
    min: [f64; 3],
    inv: f64,
) {
    let p = cloud.positions()[i];
    map.entry(voxel_key(p, min, inv))
        .or_insert_with(VoxelAcc::new)
        .add(
            p,
            cloud.colors().map(|c| c[i]),
            cloud.intensities().map(|v| v[i]),
            cloud.classifications().map(|v| v[i]),
        );
}

#[cfg(feature = "parallel")]
fn collect_cells(cloud: &PointCloud, min: [f64; 3], inv: f64) -> HashMap<VoxelKey, VoxelAcc> {
    use rayon::prelude::*;
    (0..cloud.len())
        .into_par_iter()
        .fold(HashMap::new, |mut map: HashMap<VoxelKey, VoxelAcc>, i| {
            add_point(&mut map, cloud, i, min, inv);
            map
        })
        .reduce(HashMap::new, |a, b| {
            // Merge the smaller map into the larger one.
            let (mut big, small) = if a.len() >= b.len() { (a, b) } else { (b, a) };
            for (key, acc) in small {
                match big.entry(key) {
                    std::collections::hash_map::Entry::Occupied(mut e) => e.get_mut().merge(&acc),
                    std::collections::hash_map::Entry::Vacant(e) => {
                        e.insert(acc);
                    }
                }
            }
            big
        })
}

#[cfg(not(feature = "parallel"))]
fn collect_cells(cloud: &PointCloud, min: [f64; 3], inv: f64) -> HashMap<VoxelKey, VoxelAcc> {
    let mut map = HashMap::new();
    for i in 0..cloud.len() {
        add_point(&mut map, cloud, i, min, inv);
    }
    map
}
