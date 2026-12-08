use glam::Vec3A;

use crate::{
    shared::LinearPieceCurve,
    sim::consts::{
        car::{HITBOX_PADDING_UU, HITBOX_UNPADDED_SIZES_UU},
        curves,
    },
};

/// Full hitbox sizes in uu, including collision padding.
/// The order is Octane, Dominus, Plank, Breakout, Hybrid, Merc.
pub const HITBOX_SIZES: [Vec3A; 6] = {
    let mut sizes = HITBOX_UNPADDED_SIZES_UU;
    let mut index = 0;

    while index < sizes.len() {
        let [x, y, z] = sizes[index].to_array();
        sizes[index] = Vec3A::new(
            x + HITBOX_PADDING_UU,
            y + HITBOX_PADDING_UU,
            z + HITBOX_PADDING_UU,
        );
        index += 1;
    }

    sizes
};

/// Hitbox center offsets in uu (same preset order as [`HITBOX_SIZES`]).
pub const HITBOX_OFFSETS: [Vec3A; 6] = [
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(9.0, 0.0, 15.75),
    Vec3A::new(9.008_572, 0.0, 12.0942),
    Vec3A::new(12.5, 0.0, 11.75),
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(11.375_66, 0.0, 21.504_988),
];

pub const FRONT_WHEEL_RADS: [f32; 6] = [12.5, 12.0, 12.5, 13.5, 12.5, 15.0];
pub const BACK_WHEEL_RADS: [f32; 6] = [15.0, 13.5, 17.0, 15.0, 15.0, 15.0];

pub const FRONT_WHEEL_SUS_REST: [f32; 6] = [38.755, 33.95, 31.9242, 29.7, 38.755, 39.505];
pub const BACK_WHEEL_SUS_REST: [f32; 6] = [37.055, 33.85, 27.9242, 29.66, 37.055, 39.105];

pub const FRONT_WHEELS_OFFSET: [Vec3A; 6] = [
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(50.30, 31.10, 15.75),
    Vec3A::new(49.97, 27.799_904, 12.0942),
    Vec3A::new(51.50, 26.67, 11.75),
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(51.25, 25.90, 21.505),
];

pub const BACK_WHEELS_OFFSET: [Vec3A; 6] = [
    Vec3A::new(-33.75, 29.50, 20.755),
    Vec3A::new(-34.75, 33.00, 15.75),
    Vec3A::new(-35.43, 20.280_005, 12.0942),
    Vec3A::new(-35.75, 35.00, 11.75),
    Vec3A::new(-34.00, 29.50, 20.755),
    Vec3A::new(-33.75, 29.50, 21.505),
];

/// Geometry of a wheel pair. All lengths are in Unreal units (uu).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelPairConfig {
    /// Radius of each wheel.
    pub wheel_radius: f32,
    /// Rest length of the suspension.
    pub suspension_rest_length: f32,
    /// Local offset of the suspension connection point.
    /// Supply a positive Y offset. The simulator mirrors it for the other wheel.
    pub connection_point_offset: Vec3A,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarBodyConfig {
    /// Full size of hitbox, including collision padding (NOT the half-size/extent).
    pub hitbox_size: Vec3A,
    /// Offset of the hitbox (from it's origin)
    ///
    /// NOTE: Does not effect car's center of mass, that's always at local (0,0,0)
    pub hitbox_pos_offset: Vec3A,
    pub front_wheels: WheelPairConfig,
    pub back_wheels: WheelPairConfig,
    /// (|yaw| + |pitch| + |roll|) will need to be >= this in order to flip
    pub dodge_deadzone: f32,
    /// Steering angle curve in radians for forward speed in uu/s.
    pub steer_angle_curve: LinearPieceCurve<6>,
    /// Steering angle curve in radians during powerslide.
    pub powerslide_steer_angle_curve: LinearPieceCurve<2>,
}

impl Default for CarBodyConfig {
    fn default() -> Self {
        Self::OCTANE
    }
}

impl CarBodyConfig {
    const fn make_car_config(idx: usize) -> Self {
        let (steer_angle_curve, powerslide_steer_angle_curve) =
            curves::PRESET_STEERING[idx].radians;
        Self {
            hitbox_size: HITBOX_SIZES[idx],
            hitbox_pos_offset: HITBOX_OFFSETS[idx],
            front_wheels: WheelPairConfig {
                wheel_radius: FRONT_WHEEL_RADS[idx],
                suspension_rest_length: FRONT_WHEEL_SUS_REST[idx],
                connection_point_offset: FRONT_WHEELS_OFFSET[idx],
            },
            back_wheels: WheelPairConfig {
                wheel_radius: BACK_WHEEL_RADS[idx],
                suspension_rest_length: BACK_WHEEL_SUS_REST[idx],
                connection_point_offset: BACK_WHEELS_OFFSET[idx],
            },
            dodge_deadzone: 0.5,
            steer_angle_curve,
            powerslide_steer_angle_curve,
        }
    }

    pub const OCTANE: Self = Self::make_car_config(0);
    pub const DOMINUS: Self = Self::make_car_config(1);
    pub const PLANK: Self = Self::make_car_config(2);
    pub const BREAKOUT: Self = Self::make_car_config(3);
    pub const HYBRID: Self = Self::make_car_config(4);
    pub const MERC: Self = Self::make_car_config(5);

    /// Index of the one preset whose geometry matches this body exactly.
    pub(crate) fn preset_index(&self) -> Option<usize> {
        let mut found = None;
        let mut idx = 0;
        while idx < HITBOX_SIZES.len() {
            let candidate = Self::make_car_config(idx);
            if self.same_geometry(&candidate) {
                if found.is_some() {
                    return None;
                }
                found = Some(idx);
            }
            idx += 1;
        }
        found
    }

    /// Compare only the fields that describe the body geometry.
    fn same_geometry(&self, other: &Self) -> bool {
        self.hitbox_size == other.hitbox_size
            && self.hitbox_pos_offset == other.hitbox_pos_offset
            && self.front_wheels == other.front_wheels
            && self.back_wheels == other.back_wheels
    }
}
