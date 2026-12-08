use glam::Vec3A;

use crate::{GameMode, shared::LinearPieceCurve};

/// `BulletPhysics` Units (1m) to Unreal Units (2cm) conversion scale
pub(crate) const BT_TO_UU: f32 = 50.0;

/// Unreal Units (2cm) to `BulletPhysics` Units (1m) conversion scale
pub(crate) const UU_TO_BT: f32 = 1.0 / 50.0;

/// The amount of time each tick takes up at the maximum tick rate.
pub const TICK_TIME: f32 = 1.0 / 120.0;

/// The z-velocity added by gravity each second
pub const GRAVITY_Z: f32 = -650.0;

/// Convert an imported linear value from Unreal units to Bullet units.
///
/// The direct product can round away low bits, so that multiplying the
/// result by [`BT_TO_UU`] does not return the input. If the direct product
/// does not round-trip, this function tries the two nearest floats and
/// returns the first one that does. If none round-trips, it returns the
/// direct product.
#[inline]
#[must_use]
pub(crate) fn uu_to_bt_round_trip(value: f32) -> f32 {
    let bt = value * UU_TO_BT;
    if bt * BT_TO_UU == value {
        return bt;
    }

    let up = bt.next_up();
    if up * BT_TO_UU == value {
        return up;
    }

    let down = bt.next_down();
    if down * BT_TO_UU == value {
        return down;
    }

    bt
}

/// Apply [`uu_to_bt_round_trip`] to each component.
#[inline]
#[must_use]
pub(crate) fn uu_to_bt_round_trip_vec(value: Vec3A) -> Vec3A {
    Vec3A::new(
        uu_to_bt_round_trip(value.x),
        uu_to_bt_round_trip(value.y),
        uu_to_bt_round_trip(value.z),
    )
}

pub mod car {
    use glam::Vec3A;

    pub const MASS_BT: f32 = 180.0;

    /// Increase in each full hitbox dimension, in uu.
    pub(crate) const HITBOX_PADDING_UU: f32 = 2.5;

    /// Full hitbox sizes before padding, in uu.
    /// The order is Octane, Dominus, Plank, Breakout, Hybrid, Merc.
    pub(crate) const HITBOX_UNPADDED_SIZES_UU: [Vec3A; 6] = [
        Vec3A::new(118.007_38, 84.199_41, 36.159_073),
        Vec3A::new(127.926_78, 83.279_95, 31.3),
        Vec3A::new(128.819_78, 84.670_364, 29.394_402),
        Vec3A::new(131.492_36, 80.521, 30.3),
        Vec3A::new(127.019_19, 82.187_87, 34.159_073),
        Vec3A::new(120.720_23, 76.710_31, 41.659_073),
    ];

    pub const MAX_SPEED: f32 = 2300.0;

    pub mod boost {
        pub const MAX: f32 = 100.0;
        /// Boost is consumed at 0.333 * 100 per second - not MAX / 3.
        pub const USED_PER_SECOND: f32 = 33.3;
        /// Minimum time we can be boosting for
        pub const MIN_TIME: f32 = 0.1;
        /// uu/s for vel (on the ground, also used airborne)
        pub const ACCEL_GROUND: f32 = 2975.0 / 3.0;
        /// Spawn boost is a literal 33.3, not `MAX / 3`.
        pub const SPAWN_AMOUNT: f32 = 33.3;
        /// Amount of boost recharged per second when recharging
        pub const RECHARGE_PER_SECOND: f32 = 10.0;
        /// Delay after the car stops boosting
        pub const RECHARGE_DELAY: f32 = 0.25;
    }

    /// Car can never exceed this angular velocity (radians/s)
    pub const MAX_ANG_SPEED: f32 = 5.5;

    pub mod drive {
        use crate::shared::LinearPieceCurve;

        pub const THROTTLE_TORQUE_AMOUNT: f32 = super::MASS_BT * 400.0;
        pub const BRAKE_TORQUE_AMOUNT: f32 = super::MASS_BT * (14.25 + (1.0 / 3.));

        /// Total engine force before throttle and speed scaling.
        pub(crate) const ENGINE_FORCE_UU: f32 = 288_000.0;
        /// Total brake force at full brake input.
        pub(crate) const BRAKE_FORCE_UU: f32 = 10_500.0;

        /// Drive torque factor by signed forward speed in Unreal units per second.
        ///
        /// Keep the negative-speed segments. Using absolute speed can change
        /// the last bit of the result.
        pub(crate) const DRIVE_SPEED_TORQUE_FACTOR: LinearPieceCurve<5> = LinearPieceCurve::new([
            (-1410.0, 0.0),
            (-1400.0, 0.1),
            (0.0, 1.0),
            (1400.0, 0.1),
            (1410.0, 0.0),
        ]);
        /// If we are costing with less than this forward vel, we full-brake
        pub const STOPPING_FORWARD_VEL: f32 = 25.0;
        /// How much the brake is applied when coasting
        pub const COASTING_BRAKE_FACTOR: f32 = 0.15;
        /// If we are braking and moving faster than this, disable throttle
        pub const BRAKING_NO_THROTTLE_SPEED_THRESH: f32 = 0.01;
        /// Processed throttle input with magnitude up to this is ignored
        pub const THROTTLE_DEADZONE: f32 = 0.01;

        pub const POWERSLIDE_RISE_RATE: f32 = 5.0;
        pub const POWERSLIDE_FALL_RATE: f32 = 2.0;
    }

    pub mod spawn {
        pub const REST_Z: f32 = 17.0;
    }
}

pub mod bullet_vehicle {
    pub const SUSPENSION_STIFFNESS: f32 = 500.0;
    pub const WHEELS_DAMPING_COMPRESSION: f32 = 25.0;
    pub const WHEELS_DAMPING_RELAXATION: f32 = 40.0;
    pub const MAX_SUSPENSION_TRAVEL: f32 = 12.0;
    /// Stock axle rest height uses a hundredth-of-a-uu grid.
    pub(crate) const AXLE_REST_HEIGHT_SCALE: f32 = 100.0;
    pub const SUSPENSION_SUBTRACTION: f32 = 0.05;
    /// Precomputed `car::MASS_BT / 3.0`; chassis mass never changes after construction.
    pub const FRICTION_SCALE: f32 = super::car::MASS_BT / 3.0;
}

pub mod curves {
    use super::LinearPieceCurve;

    pub const STEER_ANGLE_FROM_SPEED: LinearPieceCurve<6> = LinearPieceCurve::new([
        (0., 0.53356),
        (500., 0.31930),
        (1000., 0.18203),
        (1500., 0.10570),
        (1750., 0.08507),
        (3000., 0.03454),
    ]);
    /// Plank steering angle in radians for forward speed in uu/s.
    ///
    /// The knots match recorded wheel steering.
    pub const PLANK_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<6> = LinearPieceCurve::new([
        (0., 0.529_582),
        (500., 0.317_619),
        (1000., 0.181_425),
        (1500., 0.105_480),
        (1750., 0.084_926),
        (3000., 0.034_519),
    ]);
    pub const POWERSLIDE_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.39235), (2500., 0.12610)]);
    /// Plank powerslide steering angle in radians for forward speed in uu/s.
    ///
    /// The knots match recorded wheel steering.
    pub const PLANK_POWERSLIDE_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.389_930), (2500., 0.125_785)]);

    pub const DRIVE_SPEED_TORQUE_FACTOR: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0., 1.0), (1400., 0.1), (1410., 0.0)]);
    pub const LAT_FRICTION: LinearPieceCurve<2> = LinearPieceCurve::new([(0., 1.0), (1., 0.2)]);
    pub const NON_STICKY_FRICTION_FACTOR: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0., 0.1), (0.707, 0.5), (1., 1.0)]);
    pub const NON_STICKY_SCALE: f32 = NON_STICKY_FRICTION_FACTOR.get_output(1.0);
    pub const HANDBRAKE_LAT_FRICTION_FACTOR: LinearPieceCurve<1> =
        LinearPieceCurve::new([(0., 0.1)]);
    pub const HANDBRAKE_LONG_FRICTION_FACTOR: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.5), (1., 0.9)]);

    type SteeringCurves = (LinearPieceCurve<6>, LinearPieceCurve<2>);

    /// Store radian curves for the public config and exact degree curves for
    /// stock steering. Converting before the steering calculation changes the
    /// result's low bits.
    pub(crate) struct SteeringProfile {
        pub(crate) radians: SteeringCurves,
        degrees: SteeringCurves,
        three_wheels_only: bool,
    }

    impl SteeringProfile {
        const fn four_wheel(steer: [f32; 6], powerslide: [f32; 2]) -> Self {
            let [a, b, c, d, e, f] = steer;
            let steer = [
                (0.0, a),
                (500.0, b),
                (1000.0, c),
                (1500.0, d),
                (1750.0, e),
                (3000.0, f),
            ];
            let powerslide = [(0.0, powerslide[0]), (2500.0, powerslide[1])];
            Self {
                radians: (radian_curve(steer), radian_curve(powerslide)),
                degrees: (
                    LinearPieceCurve::new(steer),
                    LinearPieceCurve::new(powerslide),
                ),
                three_wheels_only: false,
            }
        }
    }

    const fn radian_curve<const N: usize>(mut points: [(f32, f32); N]) -> LinearPieceCurve<N> {
        let mut index = 0;
        while index < N {
            points[index].1 = points[index].1.to_radians();
            index += 1;
        }
        LinearPieceCurve::new(points)
    }

    const DEFAULT_STEERING: SteeringProfile = SteeringProfile {
        radians: (STEER_ANGLE_FROM_SPEED, POWERSLIDE_STEER_ANGLE_FROM_SPEED),
        ..SteeringProfile::four_wheel(
            [
                30.570_51,
                18.294_262,
                10.429_57,
                6.055_888,
                4.874_049,
                1.979_178_7,
            ],
            [22.478_458, 7.224_311_4],
        )
    };
    const PLANK_STEERING: SteeringProfile = SteeringProfile {
        radians: (
            PLANK_STEER_ANGLE_FROM_SPEED,
            PLANK_POWERSLIDE_STEER_ANGLE_FROM_SPEED,
        ),
        ..SteeringProfile::four_wheel(
            [
                30.342_71,
                18.198_126,
                10.394_84,
                6.043_498_5,
                4.865_903_4,
                1.977_787_5,
            ],
            [22.341_326, 7.206_938_7],
        )
    };

    /// Stock curves in preset order: Octane, Dominus, Plank, Breakout, Hybrid,
    /// Merc.
    pub(crate) const PRESET_STEERING: [&SteeringProfile; 6] = [
        &DEFAULT_STEERING, // Octane
        &SteeringProfile::four_wheel(
            // Dominus
            [
                29.923_81,
                18.018_766,
                10.329_229,
                6.019_903,
                4.850_355,
                1.975_116_6,
            ],
            [22.086_9, 7.173_928_3],
        ),
        &PLANK_STEERING,
        &SteeringProfile::four_wheel(
            // Breakout
            [
                30.559_761,
                18.289_745,
                10.427_944,
                6.055_31,
                4.873_669,
                1.979_113_8,
            ],
            [22.472_004, 7.223_500_3],
        ),
        &SteeringProfile::four_wheel(
            // Hybrid
            [
                30.580_456,
                18.298_435,
                10.431_071,
                6.056_422,
                4.874_399,
                1.979_238_4,
            ],
            [22.484_425, 7.225_061],
        ),
        &DEFAULT_STEERING, // Merc
    ];

    /// Match the stored curve pair, not the preset name.
    pub(crate) fn stock_steering_degrees(
        steer: &LinearPieceCurve<6>,
        powerslide: &LinearPieceCurve<2>,
    ) -> Option<(&'static LinearPieceCurve<6>, &'static LinearPieceCurve<2>)> {
        PRESET_STEERING
            .iter()
            .copied()
            .find(|profile| {
                !profile.three_wheels_only
                    && profile.radians.0 == *steer
                    && profile.radians.1 == *powerslide
            })
            .map(|profile| (&profile.degrees.0, &profile.degrees.1))
    }
}

pub mod boost_pads {
    use super::{GameMode, UU_TO_BT, Vec3A};

    // TODO: Do something about repetitive small/big pairs
    pub const CYL_HEIGHT: f32 = 95.0;
    pub const CYL_RAD_BIG: f32 = 208.0;
    pub const CYL_RAD_SMALL: f32 = 176.0;
    pub const BOX_HEIGHT: f32 = 64.0;
    pub(crate) const SWEEP_HALF_HEIGHT: f32 = 96.0;
    pub(crate) const SWEEP_HALF_HEIGHT_BT: f32 = SWEEP_HALF_HEIGHT * UU_TO_BT;
    pub(crate) const SWEEP_CENTER_OFFSET_BIG: f32 = 1.0;
    pub(crate) const SWEEP_CENTER_OFFSET_SMALL: f32 = 5.92;
    pub(crate) const MAX_SWEEP_TRAVEL: f32 = 240.0;
    pub(crate) const MAX_SWEEP_TRAVEL_BT: f32 = MAX_SWEEP_TRAVEL * UU_TO_BT;
    pub(crate) const MAX_SWEEP_TRAVEL_SQ_BT: f32 = MAX_SWEEP_TRAVEL_BT * MAX_SWEEP_TRAVEL_BT;
    pub const BOX_RAD_BIG: f32 = 160.0;
    pub const BOX_RAD_SMALL: f32 = 96.0;
    pub const COOLDOWN_BIG: f32 = 10.0;
    pub const COOLDOWN_SMALL: f32 = 4.0;
    pub const BOOST_AMOUNT_BIG: f32 = 100.0;
    pub const BOOST_AMOUNT_SMALL: f32 = 12.0;

    #[must_use]
    pub const fn get_locations(game_mode: GameMode, is_big: bool) -> &'static [Vec3A] {
        const LOCS_SMALL_SOCCAR: [Vec3A; 28] = [
            Vec3A::new(0., -4240., 70.),
            Vec3A::new(-1792., -4184., 70.),
            Vec3A::new(1792., -4184., 70.),
            Vec3A::new(-940., -3308., 70.),
            Vec3A::new(940., -3308., 70.),
            Vec3A::new(0., -2816., 70.),
            Vec3A::new(-3584., -2484., 70.),
            Vec3A::new(3584., -2484., 70.),
            Vec3A::new(-1788., -2302., 70.),
            Vec3A::new(1788., -2302., 70.),
            Vec3A::new(-2048., -1036., 70.),
            Vec3A::new(0., -1024., 70.),
            Vec3A::new(2048., -1036., 70.),
            Vec3A::new(-1024., 0., 70.),
            Vec3A::new(1024., 0., 70.),
            Vec3A::new(-2048., 1036., 70.),
            Vec3A::new(0., 1024., 70.),
            Vec3A::new(2048., 1036., 70.),
            Vec3A::new(-1788., 2302., 70.),
            Vec3A::new(1788., 2302., 70.),
            Vec3A::new(-3584., 2484., 70.),
            Vec3A::new(3584., 2484., 70.),
            Vec3A::new(0., 2816., 70.),
            Vec3A::new(-940., 3308., 70.),
            Vec3A::new(940., 3308., 70.),
            Vec3A::new(-1792., 4184., 70.),
            Vec3A::new(1792., 4184., 70.),
            Vec3A::new(0., 4240., 70.),
        ];
        const LOCS_BIG_SOCCAR: [Vec3A; 6] = [
            Vec3A::new(-3584., 0., 73.),
            Vec3A::new(3584., 0., 73.),
            Vec3A::new(-3072., 4096., 73.),
            Vec3A::new(3072., 4096., 73.),
            Vec3A::new(-3072., -4096., 73.),
            Vec3A::new(3072., -4096., 73.),
        ];

        const LOCS_SMALL_HOOPS: [Vec3A; 14] = [
            Vec3A::new(1536., -1024., 64.),
            Vec3A::new(-1280., -2304., 64.),
            Vec3A::new(0., -2816., 64.),
            Vec3A::new(-1536., -1024., 64.),
            Vec3A::new(1280., -2304., 64.),
            Vec3A::new(-512., 512., 64.),
            Vec3A::new(-1536., 1024., 64.),
            Vec3A::new(1536., 1024., 64.),
            Vec3A::new(1280., 2304., 64.),
            Vec3A::new(0., 2816., 64.),
            Vec3A::new(512., 512., 64.),
            Vec3A::new(512., -512., 64.),
            Vec3A::new(-512., -512., 64.),
            Vec3A::new(-1280., 2304., 64.),
        ];
        const LOCS_BIG_HOOPS: [Vec3A; 6] = [
            Vec3A::new(-2176., 2944., 72.),
            Vec3A::new(2176., -2944., 72.),
            Vec3A::new(-2176., -2944., 72.),
            Vec3A::new(-2432., 0., 72.),
            Vec3A::new(2432., 0., 72.),
            Vec3A::new(2175.99, 2944., 72.),
        ];

        match game_mode {
            GameMode::Hoops => {
                if is_big {
                    &LOCS_BIG_HOOPS
                } else {
                    &LOCS_SMALL_HOOPS
                }
            }
            _ => {
                if is_big {
                    &LOCS_BIG_SOCCAR
                } else {
                    &LOCS_SMALL_SOCCAR
                }
            }
        }
    }
}

pub mod quantize {
    pub const POS_SCALE: f32 = 100.0;
    pub const VEL_SCALE: f32 = 100.0;
    pub const ANG_VEL_SCALE: f32 = 10000.0;
}
