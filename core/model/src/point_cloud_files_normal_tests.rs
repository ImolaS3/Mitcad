// SPDX-License-Identifier: MIT
//! Normals kept from scanner files (Creality Scan's PLY mesh and its
//! `model.ply` cloud, ASC text with normals): tests of
//! `point_cloud_files.rs`, kept in a file of their own (FORK.md).

use super::*;

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6)
}

/// A binary little-endian PLY as Creality Scan writes a mesh: float
/// x, y, z, nx, ny, nz per vertex, then the faces.
fn creality_mesh(points: &[([f32; 3], [f32; 3])]) -> Vec<u8> {
    let mut bytes = format!(
        "ply\nformat binary_little_endian 1.0\ncomment made by a test\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n",
        points.len()
    )
    .into_bytes();
    for (p, n) in points {
        for c in p.iter().chain(n) {
            bytes.extend_from_slice(&c.to_le_bytes());
        }
    }
    bytes.push(3);
    for i in 0..3i32 {
        bytes.extend_from_slice(&i.to_le_bytes());
    }
    bytes
}

#[test]
fn a_creality_mesh_ply_keeps_its_normals() {
    let points = [
        ([1.0, 2.0, 3.0], [0.0, 0.0, 1.0]),
        ([4.0, 5.0, 6.0], [0.6, 0.8, 0.0]),
        ([7.0, 8.0, 9.0], [0.0, 0.0, 0.0]),
    ];
    let read = read_point_cloud(&creality_mesh(&points), "Mesh_scan.ply", 1.0, 100).unwrap();
    assert_eq!(read.points[1], [4.0, 5.0, 6.0]);
    assert_eq!(read.colors, None);
    let normals = read.normals.unwrap();
    assert_eq!(normals.len(), 3);
    assert!(close(normals[0], [0.0, 0.0, 1.0]));
    assert!(close(normals[1], [0.6, 0.8, 0.0]));
    // A zero normal stays zero: no direction.
    assert_eq!(normals[2], [0.0; 3]);
    // A unit for the lengths leaves the normals as they are.
    let read = read_point_cloud(&creality_mesh(&points), "a.ply", 10.0, 100).unwrap();
    assert_eq!(read.points[0], [10.0, 20.0, 30.0]);
    assert!(close(read.normals.unwrap()[0], [0.0, 0.0, 1.0]));
}

#[test]
fn a_creality_model_ply_with_intensity_keeps_its_normals() {
    // result/model.ply: x, y, z, an intensity, then the normal; no
    // faces. ASCII here, with a normal not quite of unit length.
    let text = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty float intensity\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n1 2 3 0.5 0 2 0\n4 5 6 0.7 -1 0 0\n";
    let read = read_point_cloud(text.as_bytes(), "model.ply", 1.0, 100).unwrap();
    assert_eq!(read.points, vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
    assert_eq!(read.colors, None);
    assert_eq!(read.normals, Some(vec![[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]));
    // Without normals there are none.
    let text = "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n1 2 3\n";
    let read = read_point_cloud(text.as_bytes(), "a.ply", 1.0, 100).unwrap();
    assert_eq!(read.normals, None);
}

#[test]
fn asc_with_six_columns_reads_normals_not_colours() {
    let asc = "//X Y Z Nx Ny Nz\n1 2 3 0 0 1\n4 5 6 0.707107 -0.707107 0\n";
    let read = read_point_cloud(asc.as_bytes(), "scan.asc", 1.0, 100).unwrap();
    assert_eq!(read.points, vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
    assert_eq!(read.colors, None);
    let normals = read.normals.unwrap();
    assert!(close(normals[0], [0.0, 0.0, 1.0]));
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert!(close(normals[1], [h, -h, 0.0]));
    // Six numbers that are colours stay colours.
    let xyz = "1 2 3 255 0 0\n4 5 6 0 0 1\n";
    let read = read_point_cloud(xyz.as_bytes(), "scan.asc", 1.0, 100).unwrap();
    assert_eq!(read.colors, Some(vec![[255, 0, 0], [0, 0, 1]]));
    assert_eq!(read.normals, None);
    // Three numbers: no normals.
    let read = read_point_cloud(b"1 2 3\n", "scan.asc", 1.0, 100).unwrap();
    assert_eq!(read.normals, None);
}

#[test]
fn csv_names_its_normals() {
    let csv = "x,y,z,nx,ny,nz\n1,2,3,0,1,0\n";
    let read = read_point_cloud(csv.as_bytes(), "scan.csv", 1.0, 100).unwrap();
    assert_eq!(read.normals, Some(vec![[0.0, 1.0, 0.0]]));
    assert_eq!(read.colors, None);
}

#[test]
fn normals_are_thinned_with_their_points() {
    let points: Vec<([f32; 3], [f32; 3])> = (0..10)
        .map(|i| {
            (
                [i as f32, 0.0, 0.0],
                [0.0, 0.0, if i % 2 == 0 { 1.0 } else { -1.0 }],
            )
        })
        .collect();
    let read = read_point_cloud(&creality_mesh(&points), "a.ply", 1.0, 4).unwrap();
    assert_eq!(read.step, 3);
    let xs: Vec<f64> = read.points.iter().map(|p| p[0]).collect();
    assert_eq!(xs, vec![0.0, 3.0, 6.0, 9.0]);
    let zs: Vec<f64> = read.normals.unwrap().iter().map(|n| n[2]).collect();
    assert_eq!(zs, vec![1.0, -1.0, 1.0, -1.0]);
}

#[test]
fn asc_is_a_point_cloud_path() {
    assert!(is_point_cloud_path("scan.asc"));
    assert!(is_point_cloud_path("C:/scans/Scan.ASC"));
}

/// The real Creality Scan export, when `MITCAD_CREALITY_PLY` names one
/// (the file is not in the repository): every vertex kept, with unit
/// normals.
#[test]
fn a_real_creality_export_when_given() {
    let Ok(path) = std::env::var("MITCAD_CREALITY_PLY") else {
        return;
    };
    let bytes = std::fs::read(&path).unwrap();
    let read = read_point_cloud(&bytes, &path, 1.0, DEFAULT_MAX_POINTS).unwrap();
    let normals = read.normals.expect("the file's normals");
    assert_eq!(normals.len(), read.points.len());
    assert_eq!(read.step, 1, "{:?}", read.warnings);
    let unit = normals
        .iter()
        .filter(|n| ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() - 1.0).abs() < 1e-6)
        .count();
    assert!(
        unit * 100 >= normals.len() * 99,
        "{unit} of {}",
        normals.len()
    );
    eprintln!(
        "{}: {} points, {} unit normals, warnings {:?}",
        path,
        read.points.len(),
        unit,
        read.warnings
    );
}
