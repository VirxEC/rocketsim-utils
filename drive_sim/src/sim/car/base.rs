use glam::{Affine3A, Vec3A};

use crate::{
    CarBodyConfig, CarControls, CarState, MutatorConfig,
    bullet::dynamics::{rigid_body::RigidBody, vehicle::VehicleRL},
    consts::{BT_TO_UU, UU_TO_BT, car as car_consts, uu_to_bt_round_trip_vec},
    sim::car::{car_controls::quantize_axis_input, tick::CarTickConfig},
};

#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub bullet_vehicle: VehicleRL,
    pub state: CarState,
    pub(super) config: CarBodyConfig,
    pub(super) sticky_gate_prev: bool,
    pub(super) refresh_sticky_on_step: bool,
    quantized_controls: QuantizedControls,
}

/// Quantized driver axes and the raw axes that produced them.
///
/// A NaN key forces a new calculation. Both signs of zero quantize to
/// positive zero, so they can share a stored result.
#[derive(Clone, Copy, Default, Debug)]
struct QuantizedControls {
    throttle_key: f32,
    steer_key: f32,
    throttle: f32,
    steer: f32,
}

impl Car {
    pub fn new(mutator_config: &MutatorConfig, config: CarBodyConfig) -> (Self, RigidBody) {
        let child_hitbox_shape = config.collision_shape();
        let local_inertia = child_hitbox_shape.calculate_local_intertia(car_consts::MASS_BT);

        let body = RigidBody::new(Vec3A::ZERO, local_inertia, car_consts::MASS_BT);

        let strengths = Self::suspension_strengths(
            body.inv_mass,
            config.front_wheels.connection_point_offset.x * UU_TO_BT,
            config.back_wheels.connection_point_offset.x * UU_TO_BT,
        );

        let wheel_pairs = config.wheel_setup();
        let mut bullet_vehicle = VehicleRL::default();
        for (i, wheel) in bullet_vehicle.wheels.iter_mut().enumerate() {
            let pair = wheel_pairs[i / 2];
            let mut connection = pair.connection_point_offset;
            if i.is_multiple_of(2) {
                connection.y = -connection.y;
            }

            wheel.set_params(
                connection * UU_TO_BT,
                pair.suspension_rest_length * UU_TO_BT,
                pair.wheel_radius * UU_TO_BT,
                strengths[i],
            );
        }

        let boost = mutator_config
            .car_spawn_boost_amount
            .clamp(0.0, car_consts::boost::MAX);
        let mut state = CarState::DEFAULT;
        state.boost = boost;
        state.boost_amount = boost / 100.0;
        state.is_on_ground = true;

        (
            Self {
                bullet_vehicle,
                state,
                config,
                sticky_gate_prev: false,
                refresh_sticky_on_step: true,
                quantized_controls: QuantizedControls::default(),
            },
            body,
        )
    }

    pub const fn get_state(&self) -> &CarState {
        &self.state
    }

    pub const fn get_config(&self) -> &CarBodyConfig {
        &self.config
    }

    pub const fn set_controls(&mut self, new_controls: CarControls) {
        self.state.controls = new_controls;
    }

    /// Quantized throttle and steer for the current controls.
    ///
    /// The quantizers are pure functions of the raw axes. Reuse the stored
    /// bytes while an axis keeps its value.
    pub(super) fn quantized_axes(&mut self) -> (f32, f32) {
        let (throttle, steer) = (self.state.controls.throttle, self.state.controls.steer);
        let cache = &mut self.quantized_controls;

        if cache.throttle_key != throttle {
            cache.throttle_key = throttle;
            cache.throttle = quantize_axis_input(throttle);
        }

        if cache.steer_key != steer {
            cache.steer_key = steer;
            cache.steer = quantize_axis_input(steer);
        }

        (cache.throttle, cache.steer)
    }

    pub fn set_state(&mut self, rb: &mut RigidBody, state: &CarState) {
        self.state = *state;
        self.refresh_sticky_on_step = true;
        self.sync_state_to_body(rb);
    }

    pub(crate) fn sync_state_to_body(&mut self, rb: &mut RigidBody) {
        // Report the uu value that maps back to the stored BT value, as the
        // per-tick update does. This keeps an imported state stable.
        let pos_bt = uu_to_bt_round_trip_vec(self.state.phys.pos);
        let vel_bt = uu_to_bt_round_trip_vec(self.state.phys.vel);
        self.state.phys.pos = pos_bt * BT_TO_UU;
        self.state.phys.vel = vel_bt * BT_TO_UU;

        rb.set_world_trans(Affine3A {
            matrix3: self.state.phys.rot_mat,
            translation: pos_bt,
        });

        rb.lin_vel = vel_bt;
        rb.ang_vel = self.state.phys.ang_vel;
        rb.clear_accum_vels();
        rb.update_inertia_tensor();
    }

    /// Add boost force using the same acceleration in the air and on the ground.
    fn apply_boost_force(
        boost_dir: Vec3A,
        mutator_config: &MutatorConfig,
        linear_force: &mut Vec3A,
    ) {
        let mass = car_consts::MASS_BT;
        *linear_force += (boost_dir * (mutator_config.boost_accel_ground * mass)) * UU_TO_BT;
    }

    pub(super) fn update_boost(
        &mut self,
        boost_dir: Vec3A,
        config: &CarTickConfig<'_>,
        linear_force: &mut Vec3A,
    ) {
        let mutator_config = config.mutators;

        // Update the stored fraction before converting to public boost units.
        if self.state.is_boosting {
            let amount = (self.state.car_boost_amount() - config.boost_cost).max(0.0);
            self.state.set_car_boost_amount(amount);

            let depleted = self.state.boost == 0.0;
            let latch_expired = !self.state.controls.boost
                && self.state.boosting_time >= car_consts::boost::MIN_TIME;

            if depleted || latch_expired {
                self.state.is_boosting = false;
                self.state.boosting_time = 0.0;
                self.state.time_since_boosted += config.tick_time;

                if mutator_config.recharge_boost_enabled
                    && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
                {
                    let amount = self.state.car_boost_amount() + config.boost_recharge;
                    self.state.set_car_boost_amount(amount);
                }
            } else {
                self.state.is_boosting = true;
                self.state.boosting_time += config.tick_time;
                self.state.time_since_boosted = 0.0;

                Self::apply_boost_force(boost_dir, mutator_config, linear_force);
            }
        } else if self.state.controls.boost && self.state.boost > 0.0 {
            self.state.is_boosting = true;
            self.state.boosting_time += config.tick_time;
            self.state.time_since_boosted = 0.0;

            Self::apply_boost_force(boost_dir, mutator_config, linear_force);
        } else {
            self.state.is_boosting = false;
            self.state.boosting_time = 0.0;
            self.state.time_since_boosted += config.tick_time;

            if mutator_config.recharge_boost_enabled
                && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
            {
                let amount = self.state.car_boost_amount() + config.boost_recharge;
                self.state.set_car_boost_amount(amount);
            }
        }

        // Recompute the stored fraction only when the tank cap changes it.
        if self.state.boost < 0.0 || self.state.boost > mutator_config.car_max_boost_amount {
            let amount = self
                .state
                .boost
                .clamp(0.0, mutator_config.car_max_boost_amount)
                / 100.0;
            self.state.set_car_boost_amount(amount);

            // Keep the documented tank cap when `max / 100` rounds upward.
            if self.state.boost > mutator_config.car_max_boost_amount {
                self.state.boost = mutator_config.car_max_boost_amount;
            }
        }
    }

    pub fn finish_physics_tick(&mut self, rb: &mut RigidBody) {
        self.state.phys.rot_mat = rb.get_world_trans().matrix3;
        self.state.phys.pos = rb.get_world_trans().translation * BT_TO_UU;
        self.state.phys.vel = rb.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;
    }
}
