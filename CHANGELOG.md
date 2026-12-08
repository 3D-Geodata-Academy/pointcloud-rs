# Changelog

All notable changes to this project will be documented in this file.

## v0.1.0 (2026-12-08)

Initial release.

- `PointCloud`: structure-of-arrays container with optional color, intensity and classification columns; bounds, centroid, translate, push and point iteration.
- `io`: memory-mapped, parallel LAS reader (1.2 to 1.4, point formats 0-3 and 6-8) and LAS 1.2 writer; PLY reader (binary LE/BE and ASCII) and binary LE writer; XYZ text reader and writer; extension-dispatching `read`/`write`.
- `ops`: voxel down-sampling with attribute averaging and classification majority vote; seeded random and every-nth subsampling; PCA normal estimation over a public `NeighborGrid` spatial hash.
- `parallel` feature (default): rayon-parallel parsing and processing; the crate builds and passes its tests without it.
