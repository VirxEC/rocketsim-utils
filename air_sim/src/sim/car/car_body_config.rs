use glam::Vec3A;

use crate::consts::{BT_TO_UU, UU_TO_BT};

/// Increase in each full hitbox dimension, in uu.
const HITBOX_PADDING_UU: f32 = 2.5;

/// Full hitbox sizes before padding, in uu.
/// The order is Octane, Dominus, Plank, Breakout, Hybrid, Merc, Psyclops.
const HITBOX_UNPADDED_SIZES_UU: [Vec3A; 7] = [
    Vec3A::new(118.007_38, 84.199_41, 36.159_073),
    Vec3A::new(127.926_78, 83.279_95, 31.3),
    Vec3A::new(128.819_78, 84.670_364, 29.394_402),
    Vec3A::new(131.492_36, 80.521, 30.3),
    Vec3A::new(127.019_19, 82.187_87, 34.159_073),
    Vec3A::new(120.720_23, 76.710_31, 41.659_073),
    Vec3A::new(118.007_38, 84.199_41, 36.159_073),
];

/// Full hitbox sizes in uu, including collision padding.
pub const HITBOX_SIZES: [Vec3A; 7] = {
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

/// Half extent in Bullet units for a stock hitbox.
///
/// Apply padding after converting the half extent. Keep the unit round trip.
fn stock_box_half_extent_bt(index: usize) -> Vec3A {
    let unpadded = HITBOX_UNPADDED_SIZES_UU[index];
    let half_padding_bt = (HITBOX_PADDING_UU * 0.5) / BT_TO_UU;

    let setup_half = (unpadded * UU_TO_BT) * 0.5 + Vec3A::splat(half_padding_bt);
    (setup_half * BT_TO_UU) * UU_TO_BT
}

pub const HITBOX_OFFSETS: [Vec3A; 7] = [
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(9.0, 0.0, 15.75),
    Vec3A::new(9.008_572, 0.0, 12.0942),
    Vec3A::new(12.5, 0.0, 11.75),
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(11.375_66, 0.0, 21.504_988),
    Vec3A::new(13.875_66, 0.0, 15.004_99),
];

pub const FRONT_WHEEL_RADS: [f32; 7] = [12.5, 12.0, 12.5, 13.5, 12.5, 15.0, 12.5];
pub const BACK_WHEEL_RADS: [f32; 7] = [15.0, 13.5, 17.0, 15.0, 15.0, 15.0, 15.0];

pub const FRONT_WHEEL_SUS_REST: [f32; 7] =
    [38.755, 33.95, 31.9242, 29.7, 38.755, 39.505, 33.004_99];
pub const BACK_WHEEL_SUS_REST: [f32; 7] =
    [37.055, 33.85, 27.9242, 29.66, 37.055, 39.105, 31.304_989];

pub const FRONT_WHEELS_OFFSET: [Vec3A; 7] = [
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(50.30, 31.10, 15.75),
    Vec3A::new(49.97, 27.799_904, 12.0942),
    Vec3A::new(51.50, 26.67, 11.75),
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(51.25, 25.90, 21.505),
    Vec3A::new(51.25, 5.0, 15.004_99),
];

pub const BACK_WHEELS_OFFSET: [Vec3A; 7] = [
    Vec3A::new(-33.75, 29.50, 20.755),
    Vec3A::new(-34.75, 33.00, 15.75),
    Vec3A::new(-35.43, 20.280_005, 12.0942),
    Vec3A::new(-35.75, 35.00, 11.75),
    Vec3A::new(-34.00, 29.50, 20.755),
    Vec3A::new(-33.75, 29.50, 21.505),
    Vec3A::new(-34.25, 29.5, 15.004_99),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelPairConfig {
    /// Radius of both wheels
    pub wheel_radius: f32,
    /// How far out the suspension rests
    pub suspension_rest_length: f32,
    /// Where the wheel actually connects (suspension start position)
    ///
    /// NOTE: Y should ALWAYS be positive. It will be automatically negated when creating the second wheel.
    pub connection_point_offset: Vec3A,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarBodyConfig {
    /// Full size of hitbox (NOT the half-size/extent)
    pub hitbox_size: Vec3A,
    /// Offset of the hitbox (from it's origin)
    ///
    /// NOTE: Does not effect car's center of mass, that's always at local (0,0,0)
    pub hitbox_pos_offset: Vec3A,
    pub front_wheels: WheelPairConfig,
    pub back_wheels: WheelPairConfig,
    /// Car has three-wheel behavior (psyclops)
    ///
    /// NOTE: The psyclops actually has 4 wheels, the front two are combined
    /// No car actually has only 3 simulated wheels
    pub three_wheels: bool,
    /// (|yaw| + |pitch| + |roll|) will need to be >= this in order to flip
    pub dodge_deadzone: f32,
}

impl Default for CarBodyConfig {
    fn default() -> Self {
        Self::OCTANE
    }
}

impl CarBodyConfig {
    /// Half extents in Bullet units for the collision box.
    pub(crate) fn hitbox_half_extents_bt(&self) -> Vec3A {
        HITBOX_SIZES
            .iter()
            .position(|&size| size == self.hitbox_size)
            .map_or_else(
                || self.hitbox_size * UU_TO_BT * 0.5,
                stock_box_half_extent_bt,
            )
    }

    const fn make_car_config(idx: usize, three_wheels: bool) -> Self {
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
            three_wheels,
            dodge_deadzone: 0.5,
        }
    }

    pub const OCTANE: Self = Self::make_car_config(0, false);
    pub const DOMINUS: Self = Self::make_car_config(1, false);
    pub const PLANK: Self = Self::make_car_config(2, false);
    pub const BREAKOUT: Self = Self::make_car_config(3, false);
    pub const HYBRID: Self = Self::make_car_config(4, false);
    pub const MERC: Self = Self::make_car_config(5, false);
    pub const PSYCLOPS: Self = Self::make_car_config(6, true);
}
