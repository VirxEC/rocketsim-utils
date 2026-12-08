use glam::Vec3A;

use crate::{bullet::linear_math::cross_unfused, shared::Aabb};

pub struct ContactInfo {
    pub result_normal: Vec3A,
    pub contact_point: Vec3A,
    pub depth: f32,
}

#[inline]
fn segment_sqr_distance(from: Vec3A, to: Vec3A, p: Vec3A, nearest: &mut Vec3A) -> f32 {
    let mut diff = p - from;
    let v = to - from;
    let mut t = v.dot(diff);

    if t > 0. {
        let dot_vv = v.dot(v);
        if t < dot_vv {
            t /= dot_vv;
            diff -= t * v;
        } else {
            t = 1.;
            diff -= v;
        }
    } else {
        t = 0.;
    }

    *nearest = from + t * v;
    diff.dot(diff)
}

/// Face normal from the vertex order `a -> b -> c`.
///
/// Normalization multiplies by `1 / length`. Division rounds differently
/// for some triangles and changes the emitted contact normal by one ULP.
#[inline]
fn triangle_normal(a: Vec3A, b: Vec3A, c: Vec3A) -> Vec3A {
    let e1 = b - a;
    let e2 = c - a;
    let n = cross_unfused(e1, e2);
    let inv_len = 1.0 / (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
    Vec3A::new(n.x * inv_len, n.y * inv_len, n.z * inv_len)
}

/// A triangle made from 3 points.
#[derive(Clone, Copy, Debug, Default)]
pub struct TriangleShape {
    pub points: [Vec3A; 3],
    pub normal: Vec3A,
}

impl TriangleShape {
    #[inline]
    pub fn edge(&self, index: usize) -> Vec3A {
        match index {
            0 => self.points[1] - self.points[0],
            1 => self.points[2] - self.points[1],
            2 => self.points[0] - self.points[2],
            _ => unreachable!(),
        }
    }

    #[inline]
    pub fn aabb(&self) -> Aabb {
        Aabb {
            min: self.points[0].min(self.points[1]).min(self.points[2]),
            max: self.points[0].max(self.points[1]).max(self.points[2]),
        }
    }

    #[inline]
    /// Create a new triangle from 3 points.
    pub fn new(points: [Vec3A; 3]) -> Self {
        let normal = triangle_normal(points[0], points[1], points[2]);

        Self { points, normal }
    }

    #[inline]
    pub fn normal_length(&self) -> f32 {
        let edge_0 = self.points[1] - self.points[0];
        let edge_2 = self.points[0] - self.points[2];
        cross_unfused(edge_0, -edge_2).length()
    }

    #[inline]
    /// Create a new triangle from an iterator that must be of 3 points
    pub fn from_points_iter(mut iter: impl Iterator<Item = Vec3A>) -> Self {
        Self::new([
            iter.next().unwrap(),
            iter.next().unwrap(),
            iter.next().unwrap(),
        ])
    }

    /// Check if a point projected onto the same place as the triangle
    /// is within the bounds of it.
    pub fn face_contains(&self, n: Vec3A, obj_to_points: &[Vec3A; 3]) -> bool {
        let c0 = cross_unfused(self.edge(0), obj_to_points[0]);
        if c0.dot(n) < 0. {
            return false;
        }

        let c1 = cross_unfused(self.edge(1), obj_to_points[1]);
        if c1.dot(n) < 0. {
            return false;
        }

        let c2 = cross_unfused(self.edge(2), obj_to_points[2]);
        c2.dot(n) >= 0.
    }

    /// Front-side-only variant used by the concave sphere callback. The
    /// caller discards back-facing contacts, so reject them before the edge
    #[inline]
    pub fn intersect_sphere_front_precomputed(
        &self,
        obj_center: Vec3A,
        radius: f32,
        radius_with_threshold: f32,
        radius_with_threshold_sqr: f32,
    ) -> Option<ContactInfo> {
        let obj_to_center = obj_center - self.points[0];
        let distance_from_plane = obj_to_center.dot(self.normal);
        if distance_from_plane < 0. {
            return None;
        }

        self.intersect_sphere_from_plane(
            obj_center,
            obj_to_center,
            self.normal,
            distance_from_plane,
            radius,
            radius_with_threshold,
            radius_with_threshold_sqr,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn intersect_sphere_from_plane(
        &self,
        obj_center: Vec3A,
        obj_to_center: Vec3A,
        triangle_normal: Vec3A,
        distance_from_plane: f32,
        radius: f32,
        radius_with_threshold: f32,
        radius_with_threshold_sqr: f32,
    ) -> Option<ContactInfo> {
        if distance_from_plane >= radius_with_threshold {
            return None;
        }

        let obj_to_points = [
            obj_to_center,
            obj_center - self.points[1],
            obj_center - self.points[2],
        ];

        let contact_point = if self.face_contains(triangle_normal, &obj_to_points) {
            obj_center - triangle_normal * distance_from_plane
        } else {
            let contact_capsule_radius_sqr = radius_with_threshold_sqr;
            let mut min_distance_sqr = contact_capsule_radius_sqr;
            let mut contact_point = Vec3A::ZERO;

            let mut nearest_on_edge = Vec3A::ZERO;
            let distance_sqr = segment_sqr_distance(
                self.points[0],
                self.points[1],
                obj_center,
                &mut nearest_on_edge,
            );
            if distance_sqr < min_distance_sqr {
                min_distance_sqr = distance_sqr;
                contact_point = nearest_on_edge;
            }

            let distance_sqr = segment_sqr_distance(
                self.points[1],
                self.points[2],
                obj_center,
                &mut nearest_on_edge,
            );
            if distance_sqr < min_distance_sqr {
                min_distance_sqr = distance_sqr;
                contact_point = nearest_on_edge;
            }

            let distance_sqr = segment_sqr_distance(
                self.points[2],
                self.points[0],
                obj_center,
                &mut nearest_on_edge,
            );
            if distance_sqr < min_distance_sqr {
                min_distance_sqr = distance_sqr;
                contact_point = nearest_on_edge;
            }

            if min_distance_sqr < contact_capsule_radius_sqr {
                contact_point
            } else {
                return None;
            }
        };

        let contact_to_center = obj_center - contact_point;
        let distance_sqr = contact_to_center.length_squared();

        if distance_sqr >= radius_with_threshold_sqr {
            return None;
        }

        let (result_normal, depth) = if distance_sqr > f32::EPSILON {
            let distance = distance_sqr.sqrt();
            let inverse_distance = 1.0 / distance;
            (contact_to_center * inverse_distance, -(radius - distance))
        } else {
            (triangle_normal, -radius)
        };

        Some(ContactInfo {
            result_normal,
            contact_point,
            depth,
        })
    }
}
