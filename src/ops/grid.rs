//! Uniform spatial hash grid for radius neighbor queries.

use std::collections::HashMap;

/// A uniform spatial hash grid over a slice of positions, for fast radius
/// neighbor queries.
///
/// Space is divided into cubic cells of `cell_size`. A query visits the
/// `ceil(radius / cell_size)` rings of cells around the query point, so for
/// best performance build the grid with a cell size close to your typical
/// query radius.
///
/// The grid borrows the positions it indexes; it never copies them.
///
/// # Examples
/// ```
/// use pointcloud_rs::NeighborGrid;
///
/// let pts = [[0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [10.0, 0.0, 0.0]];
/// let grid = NeighborGrid::build(&pts, 0.1);
///
/// let mut near = grid.radius_neighbors([0.0, 0.0, 0.0], 0.1);
/// near.sort_unstable();
/// assert_eq!(near, vec![0, 1]);
/// ```
#[derive(Debug)]
pub struct NeighborGrid<'a> {
    positions: &'a [[f64; 3]],
    cell: f64,
    cells: HashMap<(i64, i64, i64), Vec<u32>>,
}

impl<'a> NeighborGrid<'a> {
    /// Index `positions` into cells of `cell_size`.
    ///
    /// # Panics
    ///
    /// Panics if `cell_size` is not a positive finite number, or if
    /// `positions` holds more than `u32::MAX` points.
    pub fn build(positions: &'a [[f64; 3]], cell_size: f64) -> Self {
        assert!(
            cell_size > 0.0 && cell_size.is_finite(),
            "cell_size must be a positive finite number"
        );
        assert!(
            positions.len() <= u32::MAX as usize,
            "NeighborGrid indexes at most u32::MAX points"
        );
        let mut cells: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for (i, p) in positions.iter().enumerate() {
            cells
                .entry(Self::key(*p, cell_size))
                .or_default()
                .push(i as u32);
        }
        Self {
            positions,
            cell: cell_size,
            cells,
        }
    }

    /// Number of indexed points.
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    /// Whether the grid indexes no points.
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    /// Indices of all points within `radius` of `query` (inclusive), in
    /// unspecified order. A point exactly at `query` is included.
    pub fn radius_neighbors(&self, query: [f64; 3], radius: f64) -> Vec<usize> {
        let mut out = Vec::new();
        self.for_each_within(query, radius, |i| out.push(i));
        out
    }

    /// Call `f(index)` for every point within `radius` of `query`, in
    /// unspecified order. Allocation-free alternative to
    /// [`radius_neighbors`](Self::radius_neighbors).
    pub fn for_each_within(&self, query: [f64; 3], radius: f64, mut f: impl FnMut(usize)) {
        if radius.is_nan() || radius <= 0.0 || self.positions.is_empty() {
            return;
        }
        let r2 = radius * radius;
        let reach = (radius / self.cell).ceil() as i64;
        let (kx, ky, kz) = Self::key(query, self.cell);
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    let Some(bucket) = self.cells.get(&(kx + dx, ky + dy, kz + dz)) else {
                        continue;
                    };
                    for &i in bucket {
                        let p = self.positions[i as usize];
                        let ex = p[0] - query[0];
                        let ey = p[1] - query[1];
                        let ez = p[2] - query[2];
                        if ex * ex + ey * ey + ez * ez <= r2 {
                            f(i as usize);
                        }
                    }
                }
            }
        }
    }

    #[inline]
    fn key(p: [f64; 3], cell: f64) -> (i64, i64, i64) {
        (
            (p[0] / cell).floor() as i64,
            (p[1] / cell).floor() as i64,
            (p[2] / cell).floor() as i64,
        )
    }
}
