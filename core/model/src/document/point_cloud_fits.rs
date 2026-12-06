// SPDX-License-Identifier: MIT
//! A shape fitted to the points of a cloud about a picked point
//! (commands.md "Point cloud patch fits"): a plane to a flat area, or a
//! cylinder to a round one. Align Point Cloud to Origin (FORK.md) squares a
//! scan to the design's axes with them: a flat area becomes the XY plane,
//! a second flat area or a round one sets the X axis. Nothing is changed.

use serde::Deserialize;
use serde_json::{Value, json};

use super::{Document, ModelError, invalid};
use crate::kernel::Kernel;
use crate::point_cloud_tools::symmetric_eigen;

type Vec3 = [f64; 3];

/// The most points of an area a fit takes (an even spread of them).
const MAX_FIT_POINTS: usize = 20_000;
/// The most points whose normals are estimated for a cylinder.
const MAX_NORMAL_POINTS: usize = 2_000;
/// Neighbours of a point that estimate its normal.
const NORMAL_NEIGHBOURS: usize = 12;
/// The fewest points a fit takes.
const MIN_FIT_POINTS: usize = 6;

/// The shape fitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PatchShape {
    Plane,
    Cylinder,
}

/// The `point_cloud_patch_fit` query's fields.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PatchFitQuery {
    /// The cloud.
    pub name: String,
    /// The picked point, in the design's coordinates, mm.
    pub center: Vec3,
    /// The points within this distance of it are fitted, mm.
    pub radius: f64,
    pub shape: PatchShape,
    /// The way towards the viewer: a plane's normal is turned to face it
    /// (the outside of the face clicked). Without it, a plane's normal
    /// follows the scan's normals, when the cloud has them.
    #[serde(default)]
    pub toward: Option<Vec3>,
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(v: Vec3) -> Option<Vec3> {
    let length = dot(v, v).sqrt();
    (length.is_finite() && length > 1e-12).then(|| scale(v, 1.0 / length))
}

fn mean(points: &[Vec3]) -> Vec3 {
    let sum = points.iter().fold([0.0; 3], |s, &p| add(s, p));
    scale(sum, 1.0 / points.len().max(1) as f64)
}

/// The column `k` of an eigenvector matrix.
fn column(v: &[[f64; 3]; 3], k: usize) -> Vec3 {
    [v[0][k], v[1][k], v[2][k]]
}

/// The scatter of points about their middle: (middle, eigenvalues
/// ascending, eigenvectors as columns).
fn scatter(points: &[Vec3]) -> (Vec3, [f64; 3], [[f64; 3]; 3]) {
    let middle = mean(points);
    let mut m = [[0.0; 3]; 3];
    for &p in points {
        let d = sub(p, middle);
        for (i, row) in m.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += d[i] * d[j];
            }
        }
    }
    let (values, vectors) = symmetric_eigen(m);
    (middle, values, vectors)
}

/// A plane fitted to points: its point, unit normal, the points' root
/// mean square distance from it and how many it kept.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneFit {
    pub origin: Vec3,
    pub normal: Vec3,
    pub rms: f64,
    pub kept: usize,
}

/// The plane of the points, fitted again without those far from it (an
/// edge or a stray point in the area), a few times.
pub fn fit_plane(points: &[Vec3]) -> Option<PlaneFit> {
    let mut kept: Vec<Vec3> = points.to_vec();
    let mut fit = None;
    for _ in 0..4 {
        if kept.len() < 3 {
            break;
        }
        let (middle, _, vectors) = scatter(&kept);
        let normal = unit(column(&vectors, 0))?;
        let distances: Vec<f64> = points
            .iter()
            .map(|&p| dot(sub(p, middle), normal))
            .collect();
        let near: Vec<f64> = kept.iter().map(|&p| dot(sub(p, middle), normal)).collect();
        let rms = (near.iter().map(|d| d * d).sum::<f64>() / near.len() as f64).sqrt();
        fit = Some(PlaneFit {
            origin: middle,
            normal,
            rms,
            kept: kept.len(),
        });
        let limit = (2.5 * rms).max(1e-6);
        let next: Vec<Vec3> = points
            .iter()
            .zip(&distances)
            .filter(|(_, d)| d.abs() <= limit)
            .map(|(&p, _)| p)
            .collect();
        if next.len() == kept.len() || next.len() < 3 {
            break;
        }
        kept = next;
    }
    fit
}

/// A cylinder fitted to points: a point of its axis, the axis' unit
/// direction, its radius and the points' root mean square distance from
/// its surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderFit {
    pub axis_point: Vec3,
    pub axis: Vec3,
    pub radius: f64,
    pub rms: f64,
}

/// Each point's normal from its nearest neighbours (the least spread of
/// them), for clouds without the file's.
fn estimated_normals(points: &[Vec3]) -> Vec<Vec3> {
    let mut normals = Vec::with_capacity(points.len());
    let mut near: Vec<(f64, usize)> = Vec::with_capacity(points.len());
    for &p in points {
        near.clear();
        near.extend(points.iter().enumerate().map(|(j, &q)| {
            let d = sub(q, p);
            (dot(d, d), j)
        }));
        let k = NORMAL_NEIGHBOURS.min(near.len());
        if k < 3 {
            continue;
        }
        near.select_nth_unstable_by(k - 1, |a, b| a.0.total_cmp(&b.0));
        let neighbours: Vec<Vec3> = near[..k].iter().map(|&(_, j)| points[j]).collect();
        let (_, _, vectors) = scatter(&neighbours);
        if let Some(n) = unit(column(&vectors, 0)) {
            normals.push(n);
        }
    }
    normals
}

/// The cylinder through points with these normals (any of them may be left
/// out): the axis is the direction the normals are all across, the radius
/// and axis those of the circle the points make seen along it.
pub fn fit_cylinder(points: &[Vec3], normals: &[Vec3]) -> Option<CylinderFit> {
    if points.len() < MIN_FIT_POINTS || normals.len() < 3 {
        return None;
    }
    let mut m = [[0.0; 3]; 3];
    for &n in normals {
        for (i, row) in m.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += n[i] * n[j];
            }
        }
    }
    let (values, vectors) = symmetric_eigen(m);
    // Normals all in one plane (a round face) leave one value near zero
    // and two others; a flat area has two near zero.
    if values[1] <= 1e-3 * values[2] {
        return None;
    }
    let axis = unit(column(&vectors, 0))?;
    let u = unit(column(&vectors, 1))?;
    let v = cross(axis, u);
    // The circle of the points seen along the axis (least squares:
    // x² + y² + D x + E y + F = 0).
    let middle = mean(points);
    let flat: Vec<(f64, f64)> = points
        .iter()
        .map(|&p| {
            let d = sub(p, middle);
            (dot(d, u), dot(d, v))
        })
        .collect();
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for &(x, y) in &flat {
        let row = [x, y, 1.0];
        let rhs = -(x * x + y * y);
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * rhs;
        }
    }
    let [d, e, f] = solve3(a, b)?;
    let (cx, cy) = (-d / 2.0, -e / 2.0);
    let r2 = cx * cx + cy * cy - f;
    if !(r2.is_finite() && r2 > 0.0) {
        return None;
    }
    let radius = r2.sqrt();
    let rms = (flat
        .iter()
        .map(|&(x, y)| {
            let off = ((x - cx).powi(2) + (y - cy).powi(2)).sqrt() - radius;
            off * off
        })
        .sum::<f64>()
        / flat.len() as f64)
        .sqrt();
    let axis_point = add(middle, add(scale(u, cx), scale(v, cy)));
    Some(CylinderFit {
        axis_point,
        axis,
        radius,
        rms,
    })
}

/// a x = b for a 3×3 matrix (Cramer's rule); none when it is singular.
fn solve3(a: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
    let det = |m: [[f64; 3]; 3]| dot(m[0], cross(m[1], m[2]));
    let whole = det(a);
    if !whole.is_finite() || whole.abs() < 1e-300 {
        return None;
    }
    let mut x = [0.0; 3];
    for (k, value) in x.iter_mut().enumerate() {
        let mut m = a;
        for (row, &bi) in m.iter_mut().zip(&b) {
            row[k] = bi;
        }
        *value = det(m) / whole;
    }
    x.iter().all(|c| c.is_finite()).then_some(x)
}

/// Every `step`-th of the indices, so that at most `most` are left.
fn spread<T: Copy>(items: &[T], most: usize) -> Vec<T> {
    let step = items.len().div_ceil(most.max(1)).max(1);
    items.iter().step_by(step).copied().collect()
}

impl<K: Kernel> Document<K> {
    /// The `point_cloud_patch_fit` query: a plane or a cylinder fitted to
    /// the cloud's points within `radius` of `center`, in the design's
    /// coordinates. Nothing is changed.
    pub fn point_cloud_patch_fit_json(&self, query: &PatchFitQuery) -> Result<Value, ModelError> {
        let cloud = self
            .state
            .point_clouds
            .iter()
            .find(|c| c.name == query.name)
            .ok_or_else(|| invalid(format!("there is no point cloud {}", query.name)))?;
        if !query.center.iter().all(|c| c.is_finite()) {
            return Err(invalid("the picked point is not a finite point"));
        }
        if !(query.radius.is_finite() && query.radius > 0.0) {
            return Err(invalid("the radius must be greater than zero"));
        }
        let transform = self.point_cloud_transform(cloud);
        let r2 = query.radius * query.radius;
        let has_normals = cloud.normals.len() == cloud.points.len();
        let mut near: Vec<(Vec3, Option<Vec3>)> = Vec::new();
        for (i, p) in cloud.points.as_slice().iter().enumerate() {
            let local = add(
                cloud.origin,
                [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])],
            );
            let at = transform.apply_point(local);
            let d = sub(at, query.center);
            if dot(d, d) > r2 {
                continue;
            }
            let normal = if has_normals {
                let n = cloud.normals.as_slice()[i];
                unit(transform.apply_vector([f64::from(n[0]), f64::from(n[1]), f64::from(n[2])]))
            } else {
                None
            };
            near.push((at, normal));
        }
        if near.len() < MIN_FIT_POINTS {
            return Err(invalid(format!(
                "only {} points of {} lie within {:.3} mm of the pick; pick on the points or a larger area",
                near.len(),
                query.name,
                query.radius
            )));
        }
        let near = spread(&near, MAX_FIT_POINTS);
        let points: Vec<Vec3> = near.iter().map(|&(p, _)| p).collect();
        match query.shape {
            PatchShape::Plane => {
                let fit =
                    fit_plane(&points).ok_or_else(|| invalid("no plane fits these points"))?;
                let mut normal = fit.normal;
                let facing = query
                    .toward
                    .and_then(unit)
                    .or_else(|| unit(near.iter().filter_map(|&(_, n)| n).fold([0.0; 3], add)));
                if let Some(way) = facing
                    && dot(normal, way) < 0.0
                {
                    normal = scale(normal, -1.0);
                }
                Ok(json!({
                    "shape": "plane",
                    "origin": fit.origin,
                    "normal": normal,
                    "rms_mm": fit.rms,
                    "points": fit.kept,
                }))
            }
            PatchShape::Cylinder => {
                let sample = spread(&near, MAX_NORMAL_POINTS);
                let given: Vec<Vec3> = sample.iter().filter_map(|&(_, n)| n).collect();
                let normals = if given.len() * 2 >= sample.len() && given.len() >= 3 {
                    given
                } else {
                    estimated_normals(&sample.iter().map(|&(p, _)| p).collect::<Vec<_>>())
                };
                let fit = fit_cylinder(&points, &normals).ok_or_else(|| {
                    invalid("the points here are not round: pick on a round face, such as a shaft or a hole")
                })?;
                // The axis' point nearest the pick.
                let along = dot(sub(query.center, fit.axis_point), fit.axis);
                Ok(json!({
                    "shape": "cylinder",
                    "axis_point": add(fit.axis_point, scale(fit.axis, along)),
                    "axis": fit.axis,
                    "radius": fit.radius,
                    "rms_mm": fit.rms,
                    "points": points.len(),
                }))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() <= tolerance
    }

    #[test]
    fn a_tilted_plane_is_found_and_a_stray_point_left_out() {
        let normal = unit([0.2, -0.3, 1.0]).unwrap();
        let u = unit(cross(normal, [1.0, 0.0, 0.0])).unwrap();
        let v = cross(normal, u);
        let mut points = Vec::new();
        for i in 0..20 {
            for j in 0..20 {
                let (s, t) = (f64::from(i) - 10.0, f64::from(j) - 10.0);
                let wobble = 0.01 * ((i * 7 + j * 3) % 5) as f64 - 0.02;
                points.push(add(
                    [5.0, -3.0, 250.0],
                    add(add(scale(u, s), scale(v, t)), scale(normal, wobble)),
                ));
            }
        }
        points.push(add([5.0, -3.0, 250.0], scale(normal, 8.0)));
        let fit = fit_plane(&points).unwrap();
        assert!(dot(fit.normal, normal).abs() > 0.9999, "{:?}", fit.normal);
        assert_eq!(fit.kept, 400);
        assert!(fit.rms < 0.02);
    }

    fn cylinder_points(axis: Vec3, at: Vec3, radius: f64) -> (Vec<Vec3>, Vec<Vec3>) {
        let axis = unit(axis).unwrap();
        let u = unit(cross(axis, [0.3, 1.0, 0.2])).unwrap();
        let v = cross(axis, u);
        let mut points = Vec::new();
        let mut normals = Vec::new();
        for i in 0..30 {
            // A third of the way round, as a scan sees a shaft from one side.
            let angle = f64::from(i) * 2.0 / 90.0;
            // About as far apart along the axis as round it, as a scan's points.
            for j in 0..30 {
                let n = add(scale(u, angle.cos()), scale(v, angle.sin()));
                points.push(add(
                    add(at, scale(axis, 0.1 * f64::from(j))),
                    scale(n, radius),
                ));
                normals.push(n);
            }
        }
        (points, normals)
    }

    #[test]
    fn a_shaft_gives_its_axis_and_radius() {
        let axis = [1.0, 0.1, -0.2];
        let (points, normals) = cylinder_points(axis, [10.0, 20.0, -300.0], 4.0);
        let fit = fit_cylinder(&points, &normals).unwrap();
        assert!(dot(fit.axis, unit(axis).unwrap()).abs() > 0.9999);
        assert!(close(fit.radius, 4.0, 1e-6), "{}", fit.radius);
        // The axis passes through the point the shaft was made about.
        let off = sub([10.0, 20.0, -300.0], fit.axis_point);
        assert!(close(
            dot(cross(off, fit.axis), cross(off, fit.axis)).sqrt(),
            0.0,
            1e-6
        ));
    }

    #[test]
    fn a_shaft_without_normals_gives_its_axis_from_its_points() {
        let axis = [0.0, 1.0, 0.3];
        let (points, _) = cylinder_points(axis, [0.0, 0.0, 0.0], 6.0);
        let normals = estimated_normals(&points);
        let fit = fit_cylinder(&points, &normals).unwrap();
        assert!(dot(fit.axis, unit(axis).unwrap()).abs() > 0.999);
        assert!(close(fit.radius, 6.0, 0.05), "{}", fit.radius);
    }

    #[test]
    fn a_flat_area_is_no_cylinder() {
        let points: Vec<Vec3> = (0..100)
            .map(|i| [f64::from(i % 10), f64::from(i / 10), 0.0])
            .collect();
        let normals = vec![[0.0, 0.0, 1.0]; 100];
        assert!(fit_cylinder(&points, &normals).is_none());
    }
}
