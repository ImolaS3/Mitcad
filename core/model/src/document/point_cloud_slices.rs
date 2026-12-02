// SPDX-License-Identifier: MIT
//! Point cloud slices (commands.md "Point cloud slices"): a cloud shown only
//! where it lies within a thin slab about a plane, to trace a section of a
//! scan on that plane. A slice is a view setting of the cloud, kept with it:
//! the points stay as they are, and only `point_cloud_points` with
//! `sliced` leaves the others out. Several parallel slabs (`count` with
//! `spacing`) or slabs turned about an axis in the plane (`count` with
//! `axis`, spread over a half turn) show more sections at once.

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::point_clouds::{CloudColors, CloudNormals, CloudPoints, PointCloud};
use super::{Document, ModelError, invalid};
use crate::kernel::Kernel;
use crate::transform::Transform;

type Vec3 = [f64; 3];

/// The most slabs one slice shows.
pub const MAX_SLICE_COUNT: u32 = 1000;

/// A cloud's slice: the slabs about a plane in which its points are shown.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CloudSlice {
    /// A point of the first slab's middle plane, in the design's
    /// coordinates, mm.
    pub origin: Vec3,
    /// That plane's unit normal, in the design's coordinates.
    pub normal: Vec3,
    /// The slab's thickness, mm: points within half of it either side of a
    /// plane are shown.
    pub thickness: f64,
    /// How many slabs (1: the plane's alone).
    #[serde(default = "one", skip_serializing_if = "is_one")]
    pub count: u32,
    /// Parallel slabs: the distance between neighbouring planes along the
    /// normal, mm.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub spacing: f64,
    /// Radial slabs: the direction of an axis through `origin` in the
    /// plane; the planes through it are turned by a half turn divided by
    /// `count`, one from the next.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<Vec3>,
}

fn one() -> u32 {
    1
}

fn is_one(count: &u32) -> bool {
    *count == 1
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn unit(v: Vec3) -> Option<Vec3> {
    let length = dot(v, v).sqrt();
    (length.is_finite() && length > 1e-12).then(|| v.map(|c| c / length))
}

impl CloudSlice {
    /// The slice made fit to keep: the normal and axis made unit, the axis
    /// laid into the plane; refused in words when it cannot be.
    pub fn normalized(mut self) -> Result<Self, String> {
        if !self.origin.iter().all(|c| c.is_finite()) {
            return Err("the slice's plane has no finite point".to_owned());
        }
        self.normal = unit(self.normal).ok_or("the slice's plane has no normal")?;
        if !(self.thickness.is_finite() && self.thickness > 0.0) {
            return Err("the slice's thickness must be greater than zero".to_owned());
        }
        if self.count == 0 || self.count > MAX_SLICE_COUNT {
            return Err(format!(
                "the slice shows from 1 to {MAX_SLICE_COUNT} sections"
            ));
        }
        if !self.spacing.is_finite() || self.spacing < 0.0 {
            return Err("the slice's spacing must be zero or more".to_owned());
        }
        if let Some(axis) = self.axis {
            if self.spacing != 0.0 {
                return Err(
                    "a slice is either parallel (spacing) or about an axis, not both".to_owned(),
                );
            }
            let n = self.normal;
            let along = dot(axis, n);
            let in_plane = [0, 1, 2].map(|k| axis[k] - along * n[k]);
            self.axis = Some(
                unit(in_plane)
                    .filter(|_| unit(axis).is_some_and(|a| dot(a, n).abs() < 1.0 - 1e-9))
                    .ok_or("the slice's axis must not be along the plane's normal")?,
            );
        } else if self.count > 1 && self.spacing <= 0.0 {
            return Err(
                "give the spacing between the sections, or an axis to turn them about".to_owned(),
            );
        }
        Ok(self)
    }

    /// Each slab's middle plane: a point and the unit normal.
    pub fn planes(&self) -> Vec<(Vec3, Vec3)> {
        (0..self.count)
            .map(|k| {
                if let Some(axis) = self.axis {
                    let angle = std::f64::consts::PI * f64::from(k) / f64::from(self.count);
                    let turn =
                        Transform::rotation([0.0; 3], axis, angle).unwrap_or(Transform::IDENTITY);
                    (self.origin, turn.apply_vector(self.normal))
                } else {
                    let along = self.spacing * f64::from(k);
                    (
                        [0, 1, 2].map(|i| self.origin[i] + along * self.normal[i]),
                        self.normal,
                    )
                }
            })
            .collect()
    }

    /// Whether a point in the design's coordinates lies in one of the slabs.
    pub fn contains(planes: &[(Vec3, Vec3)], half: f64, p: Vec3) -> bool {
        planes
            .iter()
            .any(|(o, n)| dot([p[0] - o[0], p[1] - o[1], p[2] - o[2]], *n).abs() <= half)
    }

    pub fn json(&self) -> Value {
        json!(self)
    }
}

impl<K: Kernel> Document<K> {
    fn slice_cloud_index(&self, name: &str) -> Result<usize, ModelError> {
        self.point_clouds()
            .iter()
            .position(|c| c.name == name)
            .ok_or_else(|| invalid(format!("there is no point cloud {name}")))
    }

    /// Sets a cloud's slice, or takes it off (`None`); an undo step unless
    /// nothing changes. Answers how many points it shows.
    pub fn set_point_cloud_slice(
        &mut self,
        name: &str,
        slice: Option<CloudSlice>,
    ) -> Result<Value, ModelError> {
        let i = self.slice_cloud_index(name)?;
        let slice = slice
            .map(CloudSlice::normalized)
            .transpose()
            .map_err(invalid)?;
        let shown = match &slice {
            Some(slice) => self.sliced_indices(&self.point_clouds()[i], slice).len(),
            None => self.point_clouds()[i].points.len(),
        };
        let answer = json!({"shown": shown, "count": self.point_clouds()[i].points.len()});
        if self.point_clouds()[i].slice == slice {
            return Ok(answer);
        }
        let label = format!(
            "{} {name}",
            if slice.is_some() { "Slice" } else { "Unslice" }
        );
        self.apply_with(|state| {
            state.point_clouds[i].slice = slice;
            Ok((label, (), false))
        })?;
        Ok(answer)
    }

    /// The indices of a cloud's points within a slice, where the design
    /// places the cloud at the marker.
    pub fn sliced_indices(&self, cloud: &PointCloud, slice: &CloudSlice) -> Vec<usize> {
        let transform = self.point_cloud_transform(cloud);
        let planes = slice.planes();
        let half = slice.thickness / 2.0;
        (0..cloud.points.len())
            .filter(|&i| {
                CloudSlice::contains(&planes, half, transform.apply_point(cloud.local_point(i)))
            })
            .collect()
    }

    /// `point_cloud_points` of a sliced cloud: its points within the slice
    /// only (`sliced` true, `total` the cloud's points), with their colours
    /// and normals when it has them.
    pub(super) fn sliced_points_json(&self, cloud: &PointCloud, slice: &CloudSlice) -> Value {
        let transform = self.point_cloud_transform(cloud);
        let kept = self.sliced_indices(cloud, slice);
        let points = CloudPoints::new(kept.iter().map(|&i| cloud.points.as_slice()[i]).collect());
        let colors = if cloud.colors.is_empty() {
            Value::Null
        } else {
            json!(
                CloudColors::new(kept.iter().map(|&i| cloud.colors.as_slice()[i]).collect())
                    .base64()
            )
        };
        let normals = if cloud.normals.is_empty() {
            Value::Null
        } else {
            json!(
                CloudNormals::new(kept.iter().map(|&i| cloud.normals.as_slice()[i]).collect())
                    .base64()
            )
        };
        json!({
            "name": cloud.name,
            "count": points.len(),
            "total": cloud.points.len(),
            "sliced": true,
            "linear": transform.linear,
            "translation": transform.apply_point(cloud.origin),
            "points": points.base64(),
            "colors": colors,
            "normals": normals,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slice(normal: Vec3, thickness: f64) -> CloudSlice {
        CloudSlice {
            origin: [0.0, 0.0, 1.0],
            normal,
            thickness,
            count: 1,
            spacing: 0.0,
            axis: None,
        }
    }

    #[test]
    fn a_slab_holds_the_points_within_half_its_thickness() {
        let s = slice([0.0, 0.0, 2.0], 0.2).normalized().unwrap();
        assert_eq!(s.normal, [0.0, 0.0, 1.0]);
        let planes = s.planes();
        assert!(CloudSlice::contains(&planes, 0.1, [5.0, -3.0, 1.09]));
        assert!(CloudSlice::contains(&planes, 0.1, [5.0, -3.0, 0.91]));
        assert!(!CloudSlice::contains(&planes, 0.1, [5.0, -3.0, 1.11]));
    }

    #[test]
    fn parallel_slabs_follow_the_normal() {
        let s = CloudSlice {
            count: 3,
            spacing: 2.0,
            ..slice([0.0, 0.0, 1.0], 0.2)
        }
        .normalized()
        .unwrap();
        let planes = s.planes();
        assert!(CloudSlice::contains(&planes, 0.1, [0.0, 0.0, 5.0]));
        assert!(!CloudSlice::contains(&planes, 0.1, [0.0, 0.0, 6.0]));
        assert!(!CloudSlice::contains(&planes, 0.1, [0.0, 0.0, 7.0]));
    }

    #[test]
    fn radial_slabs_turn_about_the_axis() {
        // Planes through the Z axis at 0, 45, 90 and 135 degrees about it.
        let s = CloudSlice {
            origin: [0.0; 3],
            count: 4,
            axis: Some([0.0, 0.0, 3.0]),
            ..slice([0.0, 1.0, 0.0], 0.2)
        }
        .normalized()
        .unwrap();
        let planes = s.planes();
        assert!(CloudSlice::contains(&planes, 0.1, [10.0, 0.0, 4.0]));
        assert!(CloudSlice::contains(&planes, 0.1, [0.0, 10.0, -4.0]));
        assert!(CloudSlice::contains(&planes, 0.1, [7.0, 7.0, 0.0]));
        assert!(CloudSlice::contains(&planes, 0.1, [-7.0, 7.0, 0.0]));
        assert!(!CloudSlice::contains(&planes, 0.1, [10.0, 4.0, 0.0]));
    }

    #[test]
    fn bad_slices_are_refused() {
        assert!(slice([0.0; 3], 0.2).normalized().is_err());
        assert!(slice([0.0, 0.0, 1.0], 0.0).normalized().is_err());
        assert!(
            CloudSlice {
                count: 2,
                ..slice([0.0, 0.0, 1.0], 0.2)
            }
            .normalized()
            .is_err()
        );
        assert!(
            CloudSlice {
                count: 2,
                axis: Some([0.0, 0.0, 1.0]),
                ..slice([0.0, 0.0, 1.0], 0.2)
            }
            .normalized()
            .is_err()
        );
    }
}
