use std::ops::{Deref, DerefMut};

use glam::{Mat3A, Vec3A};

use crate::{CarControls, PhysState, sim::consts::car};

#[derive(Clone, Copy, Debug)]
pub struct CarState {
    pub phys: PhysState,
    /// Controls to simulate the car with
    pub controls: CarControls,
    /// Goes from 0 to 100
    pub boost: f32,
    pub time_since_boosted: f32,
    /// True if we boosted that tick
    ///
    /// There exists a minimum boosting time, thus why we must track boosting time
    pub is_boosting: bool,
    pub boosting_time: f32,
    pub handbrake_val: f32,
    /// First two are front
    pub wheels_with_contact: [bool; 4],
    /// Internal boost amount in `0..1` units.
    ///
    /// `boost` stays the public `0..100` value. This field keeps the extra
    /// bits that a drain, recharge, or pickup needs for an exact repeat.
    /// Reconcile it with [`CarState::car_boost_amount`].
    pub(crate) boost_amount: f32,
    /// Grounded flag from the last wheel pass.
    pub(crate) is_on_ground: bool,
    /// Position at the start of the current tick, in Unreal units.
    pub(crate) tick_start_pos: Vec3A,
    /// Linear velocity at the start of the current tick, in Unreal units.
    pub(crate) tick_start_vel: Vec3A,
    /// Rotation basis at the start of the current tick.
    pub(crate) tick_start_basis: Mat3A,
}

impl Default for CarState {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl CarState {
    pub const DEFAULT: Self = Self {
        phys: PhysState {
            pos: Vec3A::new(0.0, 0.0, car::spawn::REST_Z),
            rot_mat: Mat3A::IDENTITY,
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        },
        controls: CarControls::DEFAULT,
        boost: car::boost::SPAWN_AMOUNT,
        time_since_boosted: 0.0,
        is_boosting: false,
        boosting_time: 0.0,
        handbrake_val: 0.0,
        wheels_with_contact: [false; 4],
        boost_amount: car::boost::SPAWN_AMOUNT / 100.0,
        is_on_ground: true,
        tick_start_pos: Vec3A::ZERO,
        tick_start_vel: Vec3A::ZERO,
        tick_start_basis: Mat3A::IDENTITY,
    };
}

impl CarState {
    /// Internal boost amount in `0..1` units.
    ///
    /// Returns the stored amount when it matches the public `boost` value.
    /// Otherwise it returns `boost / 100`, so a caller that wrote `boost`
    /// directly still gets the intended amount.
    pub(crate) fn car_boost_amount(&self) -> f32 {
        let amount = self.boost_amount;
        if amount * 100.0 == self.boost {
            amount
        } else {
            self.boost / 100.0
        }
    }

    /// Set the internal amount and derive the public `boost` value from it.
    ///
    /// This keeps `boost` in `0..100` for every step that uses the amount.
    pub(crate) fn set_car_boost_amount(&mut self, amount: f32) {
        self.boost_amount = amount;
        self.boost = amount * 100.0;
    }
}

impl Deref for CarState {
    type Target = PhysState;
    fn deref(&self) -> &Self::Target {
        &self.phys
    }
}

impl DerefMut for CarState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.phys
    }
}
