//! Print a summary of any supported point cloud file.
//!
//! ```text
//! cargo run --release --example info -- path/to/cloud.las
//! ```

use std::time::Instant;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: info <file.las|ply|xyz>");
    let t = Instant::now();
    let cloud = pointcloud_rs::read(&path).expect("read failed");
    let load = t.elapsed();

    let b = cloud.bounds();
    println!("{path}");
    println!("  points   {}", cloud.len());
    println!(
        "  size     {:.1} x {:.1} x {:.1} m",
        b.extent()[0],
        b.extent()[1],
        b.extent()[2]
    );
    println!(
        "  columns  color:{} intensity:{} class:{}",
        cloud.colors().is_some(),
        cloud.intensities().is_some(),
        cloud.classifications().is_some()
    );
    println!("  load     {load:.2?}");

    let t = Instant::now();
    let down = pointcloud_rs::ops::voxel_downsample(&cloud, 0.05);
    println!(
        "  voxel 5cm -> {} points in {:.2?}",
        down.len(),
        t.elapsed()
    );
}
