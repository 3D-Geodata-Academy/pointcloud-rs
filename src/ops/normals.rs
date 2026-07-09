//! PCA normal estimation over a spatial hash grid.

use super::NeighborGrid;
use crate::PointCloud;

/// Hard cap on neighbors per PCA fit, so one dense blob cannot make a single
/// point's fit quadratic.
const MAX_NEIGHBORS: usize = 128;

/// Estimate one unit normal per point.
///
/// For each point, the covariance of its neighborhood (every point within
/// `radius`, capped at 128 neighbors) is decomposed with a Jacobi eigensolver;
/// the eigenvector of the smallest eigenvalue is the surface normal. Normals
/// are oriented toward the +Z hemisphere. Points with fewer than 3 points in
/// their neighborhood (including themselves) get `[0.0, 0.0, 1.0]`.
///
/// Runs on all cores when the `parallel` feature (default) is enabled.
///
/// # Panics
///
/// Panics if `radius` is not a positive finite number.
///
/// # Examples
/// ```
/// use pointcloud_rs::{ops, PointCloud};
///
/// // A flat 10 x 10 grid in the XY plane.
/// let mut pts = Vec::new();
/// for i in 0..10 {
///     for j in 0..10 {
///         pts.push([i as f64 * 0.1, j as f64 * 0.1, 0.0]);
///     }
/// }
/// let cloud = PointCloud::from_positions(pts);
///
/// let normals = ops::estimate_normals(&cloud, 0.25);
/// assert!(normals.iter().all(|n| n[2] > 0.99));
/// ```
pub fn estimate_normals(cloud: &PointCloud, radius: f64) -> Vec<[f32; 3]> {
    assert!(
        radius > 0.0 && radius.is_finite(),
        "radius must be a positive finite number"
    );
    let pts = cloud.positions();
    if pts.is_empty() {
        return Vec::new();
    }
    let grid = NeighborGrid::build(pts, radius);
    crate::parallel::map_indexed(pts.len(), |i| normal_at(pts, &grid, i, radius))
}

fn normal_at(pts: &[[f64; 3]], grid: &NeighborGrid<'_>, i: usize, radius: f64) -> [f32; 3] {
    const UP: [f32; 3] = [0.0, 0.0, 1.0];
    let p = pts[i];
    let mut nbrs: Vec<usize> = Vec::with_capacity(32);
    grid.for_each_within(p, radius, |j| {
        if nbrs.len() < MAX_NEIGHBORS {
            nbrs.push(j);
        }
    });
    if nbrs.len() < 3 {
        return UP;
    }

    let mut mean = [0.0f64; 3];
    for &j in &nbrs {
        mean[0] += pts[j][0];
        mean[1] += pts[j][1];
        mean[2] += pts[j][2];
    }
    let inv = 1.0 / nbrs.len() as f64;
    mean[0] *= inv;
    mean[1] *= inv;
    mean[2] *= inv;

    let (mut xx, mut yy, mut zz) = (0.0f64, 0.0f64, 0.0f64);
    let (mut xy, mut xz, mut yz) = (0.0f64, 0.0f64, 0.0f64);
    for &j in &nbrs {
        let dx = pts[j][0] - mean[0];
        let dy = pts[j][1] - mean[1];
        let dz = pts[j][2] - mean[2];
        xx += dx * dx;
        yy += dy * dy;
        zz += dz * dz;
        xy += dx * dy;
        xz += dx * dz;
        yz += dy * dz;
    }

    let (evals, evecs) = jacobi_eigen([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]);
    let mut s = 0usize;
    if evals[1] < evals[s] {
        s = 1;
    }
    if evals[2] < evals[s] {
        s = 2;
    }
    let mut n = [evecs[0][s], evecs[1][s], evecs[2][s]];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len < 1e-12 || !len.is_finite() {
        return UP;
    }
    if n[2] < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    [
        (n[0] / len) as f32,
        (n[1] / len) as f32,
        (n[2] / len) as f32,
    ]
}

/// Jacobi eigendecomposition of a symmetric 3x3 matrix. Returns
/// `(eigenvalues, eigenvectors)` with eigenvectors stored as columns:
/// `evecs[row][col]` is component `row` of eigenvector `col`, matching
/// `evals[col]`.
#[allow(clippy::needless_range_loop)] // index math mirrors the rotation formulas
fn jacobi_eigen(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        // Largest off-diagonal element decides the rotation plane (p, q).
        let (mut p, mut q) = (0usize, 1usize);
        let mut maxv = a[0][1].abs();
        if a[0][2].abs() > maxv {
            maxv = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > maxv {
            maxv = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if maxv < 1e-30 {
            break;
        }
        let phi = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (s, c) = phi.sin_cos();
        for i in 0..3 {
            let aip = a[i][p];
            let aiq = a[i][q];
            a[i][p] = c * aip - s * aiq;
            a[i][q] = s * aip + c * aiq;
        }
        for i in 0..3 {
            let api = a[p][i];
            let aqi = a[q][i];
            a[p][i] = c * api - s * aqi;
            a[q][i] = s * api + c * aqi;
        }
        for i in 0..3 {
            let vip = v[i][p];
            let viq = v[i][q];
            v[i][p] = c * vip - s * viq;
            v[i][q] = s * vip + c * viq;
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

#[cfg(test)]
mod tests {
    use super::jacobi_eigen;

    #[test]
    fn jacobi_diagonalizes_a_known_matrix() {
        // Eigenvalues of [[2,1,0],[1,2,0],[0,0,5]] are 1, 3, 5.
        let (evals, _) = jacobi_eigen([[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 5.0]]);
        let mut sorted = evals;
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((sorted[0] - 1.0).abs() < 1e-9);
        assert!((sorted[1] - 3.0).abs() < 1e-9);
        assert!((sorted[2] - 5.0).abs() < 1e-9);
    }
}
