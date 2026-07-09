//! Random and every-nth subsampling.

use super::gather;
use crate::PointCloud;

/// Keep exactly `n` points, chosen uniformly at random without replacement.
///
/// Deterministic for a given `seed` (a tiny SplitMix64 generator, no external
/// RNG dependency). The surviving points keep their original relative order.
/// If `n >= cloud.len()` the whole cloud is returned unchanged.
///
/// # Examples
/// ```
/// use pointcloud_rs::{ops, PointCloud};
///
/// let cloud = PointCloud::from_positions((0..100).map(|i| [i as f64, 0.0, 0.0]).collect());
/// let a = ops::subsample_random(&cloud, 10, 42);
/// let b = ops::subsample_random(&cloud, 10, 42);
///
/// assert_eq!(a.len(), 10);
/// assert_eq!(a, b); // same seed, same sample
/// ```
pub fn subsample_random(cloud: &PointCloud, n: usize, seed: u64) -> PointCloud {
    let len = cloud.len();
    if n >= len {
        return cloud.clone();
    }
    // Partial Fisher-Yates: after `n` swaps the first `n` slots hold a
    // uniform sample without replacement.
    let mut rng = SplitMix64(seed);
    let mut indices: Vec<usize> = (0..len).collect();
    for i in 0..n {
        let j = i + (rng.next_u64() % (len - i) as u64) as usize;
        indices.swap(i, j);
    }
    let mut selected = indices[..n].to_vec();
    selected.sort_unstable();
    gather(cloud, &selected)
}

/// Keep every `k`-th point, starting with the first.
///
/// # Panics
///
/// Panics if `k` is zero.
///
/// # Examples
/// ```
/// use pointcloud_rs::{ops, PointCloud};
///
/// let cloud = PointCloud::from_positions((0..10).map(|i| [i as f64, 0.0, 0.0]).collect());
/// let thin = ops::subsample_nth(&cloud, 4);
///
/// assert_eq!(thin.len(), 3); // points 0, 4 and 8
/// assert_eq!(thin.positions()[1], [4.0, 0.0, 0.0]);
/// ```
pub fn subsample_nth(cloud: &PointCloud, k: usize) -> PointCloud {
    assert!(k > 0, "k must be at least 1");
    let selected: Vec<usize> = (0..cloud.len()).step_by(k).collect();
    gather(cloud, &selected)
}

/// SplitMix64: a tiny, high-quality, dependency-free PRNG.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
}
