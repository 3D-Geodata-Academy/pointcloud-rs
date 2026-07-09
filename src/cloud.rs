//! The core [`PointCloud`] container and [`Aabb`] bounding box.

use crate::{Error, Result};

/// An axis-aligned bounding box in 3D.
///
/// # Examples
/// ```
/// use pointcloud_rs::Aabb;
///
/// let b = Aabb { min: [0.0, 0.0, 0.0], max: [2.0, 2.0, 1.0] };
/// assert_eq!(b.center(), [1.0, 1.0, 0.5]);
/// assert_eq!(b.extent(), [2.0, 2.0, 1.0]);
/// assert!((b.diagonal() - 3.0).abs() < 1e-12);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    /// Minimum corner.
    pub min: [f64; 3],
    /// Maximum corner.
    pub max: [f64; 3],
}

impl Aabb {
    /// An empty box: `min` at positive infinity, `max` at negative infinity.
    ///
    /// Expanding it with any point yields a box containing exactly that point.
    pub const fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    /// Grow the box (in place) so it contains `p`.
    pub fn expand(&mut self, p: [f64; 3]) {
        for (a, v) in p.iter().enumerate() {
            self.min[a] = self.min[a].min(*v);
            self.max[a] = self.max[a].max(*v);
        }
    }

    /// Midpoint of the box.
    pub fn center(&self) -> [f64; 3] {
        [
            (self.min[0] + self.max[0]) * 0.5,
            (self.min[1] + self.max[1]) * 0.5,
            (self.min[2] + self.max[2]) * 0.5,
        ]
    }

    /// Size of the box along each axis.
    pub fn extent(&self) -> [f64; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    /// Length of the min-to-max diagonal.
    pub fn diagonal(&self) -> f64 {
        let e = self.extent();
        (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt()
    }
}

impl Default for Aabb {
    fn default() -> Self {
        Self::empty()
    }
}

/// A single point: a position plus optional attributes.
///
/// This is a *view* value assembled on the fly by [`PointCloud::iter`] and
/// consumed by [`PointCloud::push`]. The cloud itself stores columns
/// (structure of arrays), never `Point` values.
///
/// # Examples
/// ```
/// use pointcloud_rs::Point;
///
/// let p = Point::new([1.0, 2.0, 3.0]).with_color([255, 0, 0]).with_intensity(1000);
/// assert_eq!(p.color, Some([255, 0, 0]));
/// assert_eq!(p.classification, None);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    /// Position in world coordinates.
    pub position: [f64; 3],
    /// RGB color, if the cloud carries a color column.
    pub color: Option<[u8; 3]>,
    /// Sensor intensity, if the cloud carries an intensity column.
    pub intensity: Option<u16>,
    /// Classification code, if the cloud carries a classification column.
    pub classification: Option<u8>,
}

impl Point {
    /// A point at `position` with no attributes.
    pub fn new(position: [f64; 3]) -> Self {
        Self {
            position,
            color: None,
            intensity: None,
            classification: None,
        }
    }

    /// Attach an RGB color.
    pub fn with_color(mut self, rgb: [u8; 3]) -> Self {
        self.color = Some(rgb);
        self
    }

    /// Attach a sensor intensity.
    pub fn with_intensity(mut self, intensity: u16) -> Self {
        self.intensity = Some(intensity);
        self
    }

    /// Attach a classification code.
    pub fn with_classification(mut self, classification: u8) -> Self {
        self.classification = Some(classification);
        self
    }
}

/// A 3D point cloud stored as a structure of arrays.
///
/// Positions are required; color, intensity and classification columns are
/// optional. When present, every attribute column has exactly one entry per
/// point. That invariant is enforced by every constructor and mutator, which
/// is why fields are private and fallible methods return [`Result`].
///
/// # Examples
/// ```
/// use pointcloud_rs::{Point, PointCloud};
///
/// let mut cloud = PointCloud::new();
/// cloud.push(Point::new([0.0, 0.0, 0.0]).with_color([255, 0, 0]))?;
/// cloud.push(Point::new([1.0, 2.0, 3.0]).with_color([0, 255, 0]))?;
///
/// assert_eq!(cloud.len(), 2);
/// assert_eq!(cloud.bounds().max, [1.0, 2.0, 3.0]);
/// assert_eq!(cloud.centroid(), [0.5, 1.0, 1.5]);
///
/// // The attribute schema is fixed by the first point:
/// assert!(cloud.push(Point::new([9.0, 9.0, 9.0])).is_err()); // missing color
/// # Ok::<(), pointcloud_rs::Error>(())
/// ```
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PointCloud {
    positions: Vec<[f64; 3]>,
    colors: Option<Vec<[u8; 3]>>,
    intensities: Option<Vec<u16>>,
    classifications: Option<Vec<u8>>,
}

impl PointCloud {
    /// An empty cloud with no attribute columns.
    ///
    /// The first [`push`](Self::push) decides which attribute columns exist.
    pub fn new() -> Self {
        Self::default()
    }

    /// A cloud with positions only (no attribute columns).
    pub fn from_positions(positions: Vec<[f64; 3]>) -> Self {
        Self {
            positions,
            colors: None,
            intensities: None,
            classifications: None,
        }
    }

    /// Build a cloud from raw columns.
    ///
    /// Returns [`Error::InvalidData`] if any provided attribute column does
    /// not have exactly one entry per position.
    ///
    /// # Examples
    /// ```
    /// use pointcloud_rs::PointCloud;
    ///
    /// let ok = PointCloud::from_parts(vec![[0.0; 3]; 2], Some(vec![[255, 0, 0]; 2]), None, None);
    /// assert!(ok.is_ok());
    ///
    /// let bad = PointCloud::from_parts(vec![[0.0; 3]; 2], Some(vec![[255, 0, 0]; 3]), None, None);
    /// assert!(bad.is_err());
    /// ```
    pub fn from_parts(
        positions: Vec<[f64; 3]>,
        colors: Option<Vec<[u8; 3]>>,
        intensities: Option<Vec<u16>>,
        classifications: Option<Vec<u8>>,
    ) -> Result<Self> {
        let n = positions.len();
        let check = |len: usize, what: &str| {
            if len == n {
                Ok(())
            } else {
                Err(Error::InvalidData(format!(
                    "{what} column has {len} entries for {n} positions"
                )))
            }
        };
        if let Some(c) = &colors {
            check(c.len(), "color")?;
        }
        if let Some(i) = &intensities {
            check(i.len(), "intensity")?;
        }
        if let Some(k) = &classifications {
            check(k.len(), "classification")?;
        }
        Ok(Self {
            positions,
            colors,
            intensities,
            classifications,
        })
    }

    /// Number of points.
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    /// Whether the cloud holds no points.
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    /// Positions, one `[x, y, z]` per point.
    pub fn positions(&self) -> &[[f64; 3]] {
        &self.positions
    }

    /// RGB colors, if present.
    pub fn colors(&self) -> Option<&[[u8; 3]]> {
        self.colors.as_deref()
    }

    /// Sensor intensities, if present.
    pub fn intensities(&self) -> Option<&[u16]> {
        self.intensities.as_deref()
    }

    /// Classification codes, if present.
    pub fn classifications(&self) -> Option<&[u8]> {
        self.classifications.as_deref()
    }

    /// Replace (or remove, with `None`) the color column.
    ///
    /// Returns [`Error::InvalidData`] if the new column length differs from
    /// [`len`](Self::len).
    pub fn set_colors(&mut self, colors: Option<Vec<[u8; 3]>>) -> Result<()> {
        if let Some(c) = &colors {
            if c.len() != self.len() {
                return Err(Error::InvalidData(format!(
                    "color column has {} entries for {} positions",
                    c.len(),
                    self.len()
                )));
            }
        }
        self.colors = colors;
        Ok(())
    }

    /// Replace (or remove, with `None`) the intensity column.
    ///
    /// Returns [`Error::InvalidData`] if the new column length differs from
    /// [`len`](Self::len).
    pub fn set_intensities(&mut self, intensities: Option<Vec<u16>>) -> Result<()> {
        if let Some(i) = &intensities {
            if i.len() != self.len() {
                return Err(Error::InvalidData(format!(
                    "intensity column has {} entries for {} positions",
                    i.len(),
                    self.len()
                )));
            }
        }
        self.intensities = intensities;
        Ok(())
    }

    /// Replace (or remove, with `None`) the classification column.
    ///
    /// Returns [`Error::InvalidData`] if the new column length differs from
    /// [`len`](Self::len).
    pub fn set_classifications(&mut self, classifications: Option<Vec<u8>>) -> Result<()> {
        if let Some(k) = &classifications {
            if k.len() != self.len() {
                return Err(Error::InvalidData(format!(
                    "classification column has {} entries for {} positions",
                    k.len(),
                    self.len()
                )));
            }
        }
        self.classifications = classifications;
        Ok(())
    }

    /// Append one point.
    ///
    /// If the cloud is empty, the point's attributes decide which columns the
    /// cloud will carry. Afterwards every pushed point must provide exactly
    /// the same attributes; a mismatch returns [`Error::InvalidData`] and
    /// leaves the cloud unchanged.
    pub fn push(&mut self, point: Point) -> Result<()> {
        if self.positions.is_empty() {
            self.colors = point.color.map(|_| Vec::new());
            self.intensities = point.intensity.map(|_| Vec::new());
            self.classifications = point.classification.map(|_| Vec::new());
        }
        let mismatch = |have: bool, got: bool, what: &str| {
            if have != got {
                Err(Error::InvalidData(format!(
                    "pushed point {} {what}, but the cloud {} a {what} column",
                    if got { "has" } else { "lacks" },
                    if have { "has" } else { "lacks" },
                )))
            } else {
                Ok(())
            }
        };
        mismatch(self.colors.is_some(), point.color.is_some(), "color")?;
        mismatch(
            self.intensities.is_some(),
            point.intensity.is_some(),
            "intensity",
        )?;
        mismatch(
            self.classifications.is_some(),
            point.classification.is_some(),
            "classification",
        )?;

        self.positions.push(point.position);
        if let (Some(col), Some(v)) = (&mut self.colors, point.color) {
            col.push(v);
        }
        if let (Some(col), Some(v)) = (&mut self.intensities, point.intensity) {
            col.push(v);
        }
        if let (Some(col), Some(v)) = (&mut self.classifications, point.classification) {
            col.push(v);
        }
        Ok(())
    }

    /// Axis-aligned bounding box of all positions.
    ///
    /// An empty cloud returns [`Aabb::empty()`].
    pub fn bounds(&self) -> Aabb {
        let mut b = Aabb::empty();
        for p in &self.positions {
            b.expand(*p);
        }
        b
    }

    /// Arithmetic mean of all positions (`[0.0; 3]` for an empty cloud).
    pub fn centroid(&self) -> [f64; 3] {
        if self.positions.is_empty() {
            return [0.0; 3];
        }
        let mut sum = [0.0f64; 3];
        for p in &self.positions {
            sum[0] += p[0];
            sum[1] += p[1];
            sum[2] += p[2];
        }
        let inv = 1.0 / self.positions.len() as f64;
        [sum[0] * inv, sum[1] * inv, sum[2] * inv]
    }

    /// Move every point by `delta`.
    ///
    /// # Examples
    /// ```
    /// use pointcloud_rs::PointCloud;
    ///
    /// let mut cloud = PointCloud::from_positions(vec![[1.0, 1.0, 1.0]]);
    /// cloud.translate([-1.0, 0.0, 2.0]);
    /// assert_eq!(cloud.positions()[0], [0.0, 1.0, 3.0]);
    /// ```
    pub fn translate(&mut self, delta: [f64; 3]) {
        for p in &mut self.positions {
            p[0] += delta[0];
            p[1] += delta[1];
            p[2] += delta[2];
        }
    }

    /// Iterate over the points as [`Point`] views.
    ///
    /// # Examples
    /// ```
    /// use pointcloud_rs::{Point, PointCloud};
    ///
    /// let mut cloud = PointCloud::new();
    /// cloud.push(Point::new([0.0, 0.0, 5.0]).with_intensity(7))?;
    /// let first = cloud.iter().next().unwrap();
    /// assert_eq!(first.intensity, Some(7));
    /// # Ok::<(), pointcloud_rs::Error>(())
    /// ```
    pub fn iter(&self) -> PointIter<'_> {
        PointIter {
            cloud: self,
            index: 0,
        }
    }
}

impl<'a> IntoIterator for &'a PointCloud {
    type Item = Point;
    type IntoIter = PointIter<'a>;

    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

/// Iterator over the points of a [`PointCloud`], yielding [`Point`] views.
#[derive(Debug, Clone)]
pub struct PointIter<'a> {
    cloud: &'a PointCloud,
    index: usize,
}

impl Iterator for PointIter<'_> {
    type Item = Point;

    fn next(&mut self) -> Option<Point> {
        let i = self.index;
        if i >= self.cloud.len() {
            return None;
        }
        self.index += 1;
        Some(Point {
            position: self.cloud.positions[i],
            color: self.cloud.colors.as_ref().map(|c| c[i]),
            intensity: self.cloud.intensities.as_ref().map(|v| v[i]),
            classification: self.cloud.classifications.as_ref().map(|v| v[i]),
        })
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let left = self.cloud.len() - self.index;
        (left, Some(left))
    }
}

impl ExactSizeIterator for PointIter<'_> {}
