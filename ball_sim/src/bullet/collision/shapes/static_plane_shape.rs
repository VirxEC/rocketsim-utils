use glam::{Mat3A, Vec2, Vec3A};

use crate::shared::Aabb;

#[derive(Clone, Copy)]
pub struct PlaneContactFrame {
    pub basis: Mat3A,
    pub origin: Vec3A,
}

/// How a plane ray computes its hit fraction.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum PlaneRayFraction {
    /// Normalize the ray and divide the plane distance by the ray length.
    #[default]
    UnitDirection,
    /// Use origin-relative dot products and one plane fraction division.
    PlaneOffset,
}

#[derive(Clone, Copy)]
pub struct StaticPlaneShape {
    plane_normal: Vec3A,
    /// Normal reported by ray tests. It can differ from the contact normal at
    /// the last bits. The contact normal keeps the axis-aligned bounds.
    ray_normal: Vec3A,
    ray_fraction: PlaneRayFraction,
    is_single_axis: bool,
    single_axis_idx: usize,
    single_axis_backwards: bool,
    contact_frame: Option<PlaneContactFrame>,
    contact_half_extents: Option<Vec2>,
    pub aabb_ident_cache: Aabb,
    pub aabb_cache: Aabb,
    /// Exact plane bounds with no contact-threshold offset.
    ///
    /// Use these bounds to retire sweep pairs. Keep `aabb_cache` for contact
    /// detection near the plane.
    pub exact_aabb_cache: Aabb,
}

impl StaticPlaneShape {
    pub fn new(
        world_trans: Vec3A,
        plane_normal: Vec3A,
        contact_frame: Option<PlaneContactFrame>,
        contact_half_extents: Option<Vec2>,
    ) -> Self {
        debug_assert!(plane_normal.is_normalized());
        debug_assert!(contact_half_extents.is_none() || plane_normal == Vec3A::Z);

        let [x, y, z]: [bool; 3] = plane_normal.abs().cmpge(Vec3A::splat(f32::EPSILON)).into();

        let (is_single_axis, single_axis_idx, single_axis_backwards) =
            if u8::from(x) + u8::from(y) + u8::from(z) == 1 {
                let axis = plane_normal.abs().max_position();

                (true, axis, plane_normal[axis].is_sign_negative())
            } else {
                (false, 0, false)
            };

        let mut plane = Self {
            plane_normal,
            ray_normal: plane_normal,
            ray_fraction: PlaneRayFraction::UnitDirection,
            is_single_axis,
            single_axis_idx,
            single_axis_backwards,
            contact_frame,
            contact_half_extents,
            aabb_ident_cache: Aabb::ZERO,
            aabb_cache: Aabb::ZERO,
            exact_aabb_cache: Aabb::ZERO,
        };

        plane.aabb_ident_cache = plane.get_aabb(&Vec3A::ZERO);
        plane.aabb_cache = plane.get_aabb(&world_trans);
        plane.exact_aabb_cache = plane.get_aabb_with_offset(&world_trans, 0.0);

        plane
    }

    pub fn get_aabb(&self, t: &Vec3A) -> Aabb {
        self.get_aabb_with_offset(t, 0.2)
    }

    /// Axis-aligned bounds with a caller-supplied threshold offset.
    fn get_aabb_with_offset(&self, t: &Vec3A, offset: f32) -> Aabb {
        let mut min = Vec3A::MIN;
        let mut max = Vec3A::MAX;

        if self.is_single_axis {
            min[self.single_axis_idx] = t[self.single_axis_idx] - offset;
            max[self.single_axis_idx] = t[self.single_axis_idx] + offset;

            (if self.single_axis_backwards {
                &mut max
            } else {
                &mut min
            })[self.single_axis_idx] = if self.single_axis_backwards {
                f32::MAX
            } else {
                f32::MIN
            };
        }

        if let Some(half_extents) = self.contact_half_extents {
            let half = Vec3A::new(half_extents.x + offset, half_extents.y + offset, 0.0);
            min = (t - half).with_z(min.z);
            max = (t + half).with_z(max.z);
        }

        Aabb { min, max }
    }

    pub const fn get_plane_normal(&self) -> Vec3A {
        self.plane_normal
    }

    /// Use a separate normal for ray tests.
    #[must_use]
    pub const fn with_ray_normal(mut self, ray_normal: Vec3A) -> Self {
        self.ray_normal = ray_normal;
        self
    }

    /// Use origin-relative dot products for the ray hit fraction.
    #[must_use]
    pub const fn with_plane_offset_fraction(mut self) -> Self {
        self.ray_fraction = PlaneRayFraction::PlaneOffset;
        self
    }

    pub const fn contact_frame(&self) -> Option<PlaneContactFrame> {
        self.contact_frame
    }

    pub fn contains_contact(&self, point_in_plane: Vec3A, threshold: f32) -> bool {
        self.contact_half_extents.is_none_or(|half| {
            point_in_plane
                .truncate()
                .abs()
                .cmple(half + Vec2::splat(threshold))
                .all()
        })
    }
}
