//! Point cloud processing: down-sampling, subsampling and normal estimation.

mod grid;
mod normals;
mod subsample;
mod voxel;

pub use grid::NeighborGrid;
pub use normals::estimate_normals;
pub use subsample::{subsample_nth, subsample_random};
pub use voxel::voxel_downsample;

use crate::PointCloud;

/// Build a new cloud from the points at `indices`, preserving whichever
/// attribute columns the source cloud has.
pub(crate) fn gather(cloud: &PointCloud, indices: &[usize]) -> PointCloud {
    let positions = indices.iter().map(|&i| cloud.positions()[i]).collect();
    let colors = cloud
        .colors()
        .map(|c| indices.iter().map(|&i| c[i]).collect());
    let intensities = cloud
        .intensities()
        .map(|v| indices.iter().map(|&i| v[i]).collect());
    let classifications = cloud
        .classifications()
        .map(|v| indices.iter().map(|&i| v[i]).collect());
    PointCloud::from_parts(positions, colors, intensities, classifications)
        .expect("gathered columns have equal lengths")
}
