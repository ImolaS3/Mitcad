// SPDX-License-Identifier: MIT
//! Point cloud slices, with the mock kernel: a cloud shown only within a
//! thin slab about a plane, parallel and radial sections, the slice listed,
//! kept in the file, undone, followed by a moved cloud, and refusals.

use serde_json::{Value, json};

use mitcad_model::Document;
use mitcad_model::testing::MockKernel;
use mitcad_model_api::DocumentApi;

fn command(doc: &mut Document<MockKernel>, command: Value) -> Value {
    let result = doc
        .command(&command.to_string())
        .unwrap_or_else(|e| panic!("{command}: {e}"));
    serde_json::from_str(&result).unwrap()
}

fn refused(doc: &mut Document<MockKernel>, command: Value) -> String {
    match doc.command(&command.to_string()) {
        Ok(result) => panic!("{command} was accepted: {result}"),
        Err(e) => e.to_string(),
    }
}

fn query(doc: &Document<MockKernel>, query: Value) -> Value {
    let answer = doc
        .query(&query.to_string())
        .unwrap_or_else(|e| panic!("{query}: {e}"));
    serde_json::from_str(&answer).unwrap()
}

fn base64(bytes: &[u8]) -> String {
    mitcad_model::internal::base64::encode(bytes)
}

/// A column of points at z = 0, 0.1, … 9.9 mm on the Z axis, and a ring of
/// 36 points of radius 10 in the XY plane.
fn scan() -> Document<MockKernel> {
    let mut text = String::new();
    for k in 0..100 {
        text.push_str(&format!("0 0 {}\n", f64::from(k) * 0.1));
    }
    for k in 0..36 {
        let a = f64::from(k * 10).to_radians();
        text.push_str(&format!("{} {} 0\n", 10.0 * a.cos(), 10.0 * a.sin()));
    }
    let mut doc = Document::new(MockKernel::default());
    command(
        &mut doc,
        json!({"cmd": "insert_point_cloud", "data": base64(text.as_bytes()),
               "file_name": "scan.xyz", "name": "Scan"}),
    );
    doc
}

fn shown(doc: &Document<MockKernel>, sliced: bool) -> Vec<[f32; 3]> {
    let drawn = query(
        doc,
        json!({"query": "point_cloud_points", "name": "Scan", "sliced": sliced}),
    );
    let translation: Vec<f64> = drawn["translation"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect();
    let bytes = mitcad_model::internal::base64::decode(drawn["points"].as_str().unwrap()).unwrap();
    let floats: Vec<f32> = bytes
        .chunks(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect();
    assert_eq!(drawn["count"].as_u64().unwrap() as usize * 3, floats.len());
    floats
        .chunks(3)
        .map(|p| std::array::from_fn(|k| (f64::from(p[k]) + translation[k]) as f32))
        .collect()
}

#[test]
fn a_slab_shows_the_points_near_its_plane() {
    let mut doc = scan();
    let answer = command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan",
               "slice": {"origin": [0, 0, 5.02], "normal": [0, 0, 1], "thickness": 0.1}}),
    );
    // z = 4.98 … 5.07 is the slab: 5.0 alone.
    assert_eq!(answer["shown"], 1, "{answer}");
    assert_eq!(answer["count"], 136);
    let undo = query(&doc, json!({"query": "document"}))["undo"].clone();
    assert_eq!(undo, "Slice Scan");
    let points = shown(&doc, true);
    assert_eq!(points.len(), 1);
    assert!((points[0][2] - 5.0).abs() < 1e-4, "{points:?}");
    // Asked without `sliced`, every point is still there.
    assert_eq!(shown(&doc, false).len(), 136);
    // Listed, and the answer says it is sliced.
    let listed = query(&doc, json!({"query": "point_clouds"}));
    assert_eq!(listed[0]["slice"]["thickness"], 0.1, "{listed}");
    let drawn = query(
        &doc,
        json!({"query": "point_cloud_points", "name": "Scan", "sliced": true}),
    );
    assert_eq!(drawn["sliced"], true);
    assert_eq!(drawn["total"], 136);
    // The ring at z = 0 and the column's point there, the normal reversed.
    command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan",
               "slice": {"origin": [0, 0, 0], "normal": [0, 0, -3], "thickness": 0.15}}),
    );
    assert_eq!(shown(&doc, true).len(), 37);
    // Undone, the first slice again; off, every point.
    command(&mut doc, json!({"cmd": "undo"}));
    assert_eq!(shown(&doc, true).len(), 1);
    command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan"}),
    );
    assert_eq!(shown(&doc, true).len(), 136);
    assert!(query(&doc, json!({"query": "point_clouds"}))[0]["slice"].is_null());
}

#[test]
fn a_slice_is_kept_in_the_file_and_follows_a_moved_cloud() {
    let mut doc = scan();
    command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan",
               "slice": {"origin": [0, 0, 2.0], "normal": [0, 0, 1], "thickness": 0.05}}),
    );
    let saved = doc.to_json();
    assert!(saved.contains("\"slice\""));
    let back = Document::from_json(&saved, MockKernel::default()).unwrap();
    assert_eq!(back.to_json(), saved);
    assert_eq!(shown(&back, true).len(), 1);
    // The slab stays in the design: the cloud moved up 1 mm shows its point
    // that was at z = 1.0.
    command(
        &mut doc,
        json!({"cmd": "move_point_cloud", "name": "Scan", "translate": [0, 0, 1]}),
    );
    let points = shown(&doc, true);
    assert_eq!(points.len(), 1);
    assert!((points[0][2] - 2.0).abs() < 1e-4, "{points:?}");
}

#[test]
fn parallel_and_radial_sections() {
    let mut doc = scan();
    // Five slabs 1 mm apart from z = 1: the column's 1, 2, 3, 4 and 5.
    let answer = command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan",
               "slice": {"origin": [0, 0, 1], "normal": [0, 0, 1], "thickness": 0.05,
                         "count": 5, "spacing": 1}}),
    );
    assert_eq!(answer["shown"], 5, "{answer}");
    // Planes through the Z axis every 30 degrees: the ring's points at
    // multiples of 30 degrees (12 of 36) and the whole column on the axis.
    let answer = command(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Scan",
               "slice": {"origin": [0, 0, 0], "normal": [0, 1, 0], "thickness": 0.1,
                         "count": 6, "axis": [0, 0, 1]}}),
    );
    assert_eq!(answer["shown"], 100 + 12, "{answer}");
}

#[test]
fn bad_slices_are_refused() {
    let mut doc = scan();
    let slice = |s: Value| json!({"cmd": "set_point_cloud_slice", "name": "Scan", "slice": s});
    let e = refused(
        &mut doc,
        slice(json!({"origin": [0, 0, 0], "normal": [0, 0, 1], "thickness": 0})),
    );
    assert!(e.contains("thickness"), "{e}");
    let e = refused(
        &mut doc,
        slice(json!({"origin": [0, 0, 0], "normal": [0, 0, 0], "thickness": 1})),
    );
    assert!(e.contains("normal"), "{e}");
    let e = refused(
        &mut doc,
        slice(json!({"origin": [0, 0, 0], "normal": [0, 0, 1], "thickness": 1, "count": 3})),
    );
    assert!(e.contains("spacing"), "{e}");
    let e = refused(
        &mut doc,
        slice(
            json!({"origin": [0, 0, 0], "normal": [0, 0, 1], "thickness": 1, "count": 3,
                     "axis": [0, 0, 2]}),
        ),
    );
    assert!(e.contains("axis"), "{e}");
    let e = refused(
        &mut doc,
        json!({"cmd": "set_point_cloud_slice", "name": "Nope"}),
    );
    assert!(e.contains("no point cloud Nope"), "{e}");
}

/// A panel's preview: a slice given to `point_cloud_points` is tested
/// instead of the cloud's own, and nothing changes in the design.
#[test]
fn a_slice_is_previewed_without_changing_the_cloud() {
    let doc = scan();
    let drawn = query(
        &doc,
        json!({"query": "point_cloud_points", "name": "Scan",
               "slice": {"origin": [0, 0, 3.0], "normal": [0, 0, 1], "thickness": 0.05}}),
    );
    assert_eq!(drawn["sliced"], true);
    assert_eq!(drawn["count"], 1, "{drawn}");
    assert_eq!(drawn["total"], 136);
    assert!(query(&doc, json!({"query": "point_clouds"}))[0]["slice"].is_null());
    let undo = query(&doc, json!({"query": "document"}))["undo"].clone();
    assert_eq!(undo, "Insert Scan");
}
