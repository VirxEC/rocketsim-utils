use glam::{Affine3A, Vec3A};

use super::tick::{CarTickConfig, FlipPhase, TickRotation};
use crate::{
    CarBodyConfig, CarControls, CarState, MutatorConfig,
    bullet::{
        box_shape::calculate_local_intertia,
        rigid_body::{Impulse, RigidBody},
    },
    consts::{BT_TO_UU, UU_TO_BT, car as car_consts, uu_to_bt_round_trip_vec},
    shared::round_ties_even_vec3a,
    sim::{
        car::{
            air_control,
            car_controls::{quantize_axis_input, quantize_axis_inputs},
        },
        ue3,
    },
};

#[derive(Clone, Copy)]
pub struct Car {
    config: CarBodyConfig,
    pub(super) state: CarState,
    pub body: RigidBody,
    pub(super) tick_time: f32,
    /// A positive imported flip clock carries a phase even without a flag.
    flip_clock_started: bool,
    /// Quantized linear velocity at the tick start, in Unreal units.
    pub(super) tick_start_vel: Vec3A,
    quantized_controls: QuantizedControls,
}

/// Quantized driver axes and the raw axes that produced them.
///
/// A NaN key forces a new calculation. Both signs of zero quantize to
/// positive zero, so they can share a stored result.
#[derive(Clone, Copy, Default)]
struct QuantizedControls {
    throttle_key: f32,
    pyr_key: Vec3A,
    throttle: f32,
    pyr: Vec3A,
}

impl Car {
    pub(crate) fn new(
        mutator_config: &MutatorConfig,
        config: CarBodyConfig,
        tick_time: f32,
    ) -> Self {
        let local_inertia =
            calculate_local_intertia(config.hitbox_half_extents_bt(), mutator_config.car_mass);
        let body = RigidBody::new(mutator_config.car_mass, local_inertia);

        let mut state = CarState {
            boost: mutator_config.car_spawn_boost_amount,
            ..Default::default()
        };
        state.boost_amount = state.boost / 100.0;

        Self {
            config,
            state,
            body,
            tick_time,
            flip_clock_started: false,
            tick_start_vel: Vec3A::ZERO,
            quantized_controls: QuantizedControls::default(),
        }
    }

    #[must_use]
    pub const fn get_state(&self) -> &CarState {
        &self.state
    }

    pub const fn set_controls(&mut self, new_controls: CarControls) {
        self.state.controls = new_controls;
    }

    pub(crate) fn set_state(&mut self, state: &CarState) {
        self.state = *state;
        self.flip_clock_started = state.flip_time > 0.0 || state.is_flipping || state.has_flipped;

        // Report the uu value that maps back to the stored BT value, as the
        // per-tick update does. This keeps an imported state stable.
        let pos_bt = uu_to_bt_round_trip_vec(self.state.phys.pos);
        let vel_bt = uu_to_bt_round_trip_vec(self.state.phys.vel);
        self.state.phys.pos = pos_bt * BT_TO_UU;
        self.state.phys.vel = vel_bt * BT_TO_UU;

        self.body.set_world_trans(Affine3A {
            matrix3: self.state.phys.rot_mat,
            translation: pos_bt,
        });
        self.state.phys.rot_quat = self.body.world_quat;

        self.body.lin_vel = vel_bt;
        self.body.ang_vel = self.state.phys.ang_vel;
        self.body.clear_accum_vels();
        self.body.update_inertia_tensor();

        self.tick_start_vel = Vec3A::ZERO;
    }

    /// Internal boost amount in `0..1` units.
    ///
    /// Returns the stored amount when it matches the public `boost` value.
    /// Otherwise it returns `boost / 100`, so a caller that wrote `boost`
    /// directly still gets the intended amount.
    fn car_boost_amount(&self) -> f32 {
        let amount = self.state.boost_amount;
        if amount * 100.0 == self.state.boost {
            amount
        } else {
            self.state.boost / 100.0
        }
    }

    /// Set the internal amount and derive the public `boost` value from it.
    fn set_car_boost_amount(&mut self, amount: f32) {
        self.state.boost_amount = amount;
        self.state.boost = amount * 100.0;
    }

    /// Quantized throttle for the current controls.
    pub(super) fn quantized_throttle(&mut self) -> f32 {
        let throttle = self.state.controls.throttle;
        let cache = &mut self.quantized_controls;
        if cache.throttle_key != throttle {
            cache.throttle_key = throttle;
            cache.throttle = quantize_axis_input(throttle);
        }
        cache.throttle
    }

    /// Quantized pitch, yaw, and roll for the current controls.
    fn quantized_pyr(&mut self) -> Vec3A {
        let pyr = self.state.controls.pyr();
        let cache = &mut self.quantized_controls;
        if cache.pyr_key != pyr {
            cache.pyr_key = pyr;
            cache.pyr = quantize_axis_inputs(pyr);
        }
        cache.pyr
    }

    /// Return the throttle force and world torques in accumulation order.
    pub(super) fn air_force_and_torques(
        &mut self,
        mutator_config: &MutatorConfig,
        rotation: &mut TickRotation,
        quant_throttle: f32,
        phase: &FlipPhase,
    ) -> (Vec3A, [Vec3A; 4]) {
        use car_consts::flip;

        let flip_world_torque = if self.state.is_flipping
            && self.state.flip_rel_torque != Vec3A::ZERO
        {
            let rel_dodge_torque = self.state.flip_rel_torque;

            let mut pitch_scale = 1.0;

            if rel_dodge_torque.y != 0.0
                && self.state.controls.pitch != 0.0
                && rel_dodge_torque.y.signum() == self.state.controls.pitch.signum()
                && phase.prev_flip_time >= flip::PITCH_CANCEL_GATE_MIN_TIME
            {
                pitch_scale = 1.0
                    - quantize_axis_input(-self.state.controls.pitch)
                        .abs()
                        .min(1.0);
            }

            // Round each torque component to whole units before the pitch-cancel scale.
            let mut dodge_torque = round_ties_even_vec3a(Vec3A::new(
                rel_dodge_torque.x * flip::TORQUE.x,
                rel_dodge_torque.y * flip::TORQUE.y,
                0.0,
            ));
            dodge_torque.y *= pitch_scale;

            let axes = rotation.axes();
            (dodge_torque.y * axes.right + dodge_torque.x * axes.forward) + dodge_torque.z * axes.up
        } else {
            Vec3A::ZERO
        };

        let inputs = self.quantized_pyr();

        let pitch_locked = phase.prev_is_flipping
            || self.state.is_flipping
            || ((self.state.has_flipped || self.flip_clock_started)
                && phase.prev_flip_time < flip::PITCHLOCK_EXTRA_TIME);
        let pitch_torque_scale = if pitch_locked { 0.0 } else { 1.0 };

        let axes = rotation.axes();
        let [control, damping] =
            air_control::torques(axes, self.state.phys.ang_vel, inputs, pitch_torque_scale);
        let throttle_scale = if self.state.is_boosting {
            1.0
        } else {
            quant_throttle
        };

        let force = if throttle_scale != 0.0 {
            // Scale the force by the input before converting units.
            let mass = mutator_config.car_mass;
            ((axes.forward * (car_consts::drive::THROTTLE_AIR_ACCEL * mass)) * throttle_scale)
                * UU_TO_BT
        } else {
            Vec3A::ZERO
        };
        (force, [Vec3A::ZERO, control, damping, flip_world_torque])
    }

    pub(super) fn update_double_jump_or_flip(
        &mut self,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        jump_pressed: bool,
        forward_speed_uu: f32,
        was_is_jumping: bool,
    ) -> bool {
        self.state.air_time += config.tick_time;

        if self.state.has_jumped && !was_is_jumping && !self.state.is_jumping {
            self.state.air_time_since_jump += config.tick_time;
        } else {
            self.state.air_time_since_jump = 0.0;
        }

        if jump_pressed && self.state.air_time_since_jump < car_consts::jump::DOUBLEJUMP_MAX_DELAY {
            const PYR_SCALE: Vec3A = Vec3A::new(-1.0, 1.0, 1.0);
            let dodge_input = quantize_axis_inputs(self.state.controls.pyr() * PYR_SCALE);
            let input_magnitude = dodge_input.x.abs() + dodge_input.y.abs() + dodge_input.z.abs();
            let is_flip_input = input_magnitude >= self.config.dodge_deadzone;

            let can_use = !self.state.is_auto_flipping
                && !self.state.has_double_jumped
                && !self.state.has_flipped
                || if is_flip_input {
                    config.mutators.unlimited_flips
                } else {
                    config.mutators.unlimited_double_jumps
                };

            if can_use {
                self.state.has_jumped = true;

                if is_flip_input {
                    self.state.flip_time = 0.0;
                    self.flip_clock_started = true;
                    self.state.has_flipped = true;
                    self.state.is_flipping = true;

                    let mut dodge_dir = dodge_input;
                    dodge_dir.y += dodge_dir.z;

                    if dodge_dir.x.abs() < 0.1 && dodge_dir.y.abs() < 0.1 {
                        dodge_dir = Vec3A::ZERO;
                    } else {
                        dodge_dir = dodge_dir.with_z(0.0).normalize_or_zero();
                    }

                    let deadzone_dodge_dir = Vec3A::select(
                        dodge_dir.abs().cmplt(Vec3A::splat(0.1)),
                        Vec3A::ZERO,
                        dodge_dir,
                    );

                    // Store the flip direction before the zero-length check. A
                    // zero dodge still writes the signed zero components.
                    self.state.flip_rel_torque = Vec3A::new(-dodge_dir.y, dodge_dir.x, 0.0);

                    if deadzone_dodge_dir.length_squared() > f32::EPSILON * f32::EPSILON {
                        let should_dodge_backwards = if forward_speed_uu.abs() < 100. {
                            deadzone_dodge_dir.x.is_sign_negative()
                        } else {
                            deadzone_dodge_dir.x.signum() != forward_speed_uu.signum()
                        };

                        let max_speed_scale_x = if should_dodge_backwards {
                            car_consts::flip::BACKWARD_IMPULSE_MAX_SPEED_SCALE
                        } else {
                            car_consts::flip::FORWARD_IMPULSE_MAX_SPEED_SCALE
                        };

                        let forward_speed_ratio = forward_speed_uu.abs() / car_consts::MAX_SPEED;

                        // Round the mass-scaled backward impulse before
                        // applying the speed ratio.
                        let dodge_imp =
                            car_consts::flip::INITIAL_VEL_SCALE * config.mutators.car_mass;
                        let dodge_imp_x = if should_dodge_backwards {
                            crate::shared::round_ties_even(
                                dodge_imp * car_consts::flip::BACKWARD_IMPULSE_SCALE_X,
                            )
                        } else {
                            dodge_imp
                        };
                        let mut initial_dodge_vel = Vec3A::new(
                            deadzone_dodge_dir.x * dodge_imp_x,
                            deadzone_dodge_dir.y * dodge_imp,
                            0.0,
                        );
                        initial_dodge_vel.x *=
                            ((max_speed_scale_x - 1.) * forward_speed_ratio) + 1.0;
                        initial_dodge_vel.y *= ((car_consts::flip::SIDE_IMPULSE_MAX_SPEED_SCALE
                            - 1.)
                            * forward_speed_ratio)
                            + 1.0;

                        let forward_dir_2d = ue3::dodge_direction(rotation.axes().forward);
                        let right_dir_2d = Vec3A::new(-forward_dir_2d.y, forward_dir_2d.x, 0.0);
                        let final_delta_vel = initial_dodge_vel.x * forward_dir_2d
                            + initial_dodge_vel.y * right_dir_2d;

                        let impulse_bt = final_delta_vel * UU_TO_BT;
                        self.body.add_impulse(
                            Impulse::Linear(impulse_bt * config.inv_mass),
                            false,
                            false,
                        );
                        self.body.limit_vels(
                            car_consts::MAX_SPEED * UU_TO_BT,
                            car_consts::MAX_ANG_SPEED,
                        );
                    }
                } else {
                    let axes = rotation.axes();
                    let mass = config.mutators.car_mass;
                    let jump_impulse =
                        (axes.up * (config.mutators.jump_immediate_force * mass)) * UU_TO_BT;
                    self.body.add_impulse(
                        Impulse::Linear(jump_impulse * config.inv_mass),
                        false,
                        false,
                    );
                    // Clamp speed after the impulse, as after a dodge impulse.
                    self.body
                        .limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
                    self.state.has_double_jumped = true;
                }
            }
        }

        if self.state.is_flipping {
            let flip_time_pre = self.state.flip_time;
            let still_flipping =
                self.state.has_flipped && flip_time_pre < car_consts::flip::TORQUE_TIME;
            self.state.is_flipping = still_flipping;
            self.state.flip_time = if still_flipping {
                flip_time_pre + config.tick_time
            } else {
                config.tick_time
            };

            return !still_flipping;
        }

        self.state.flip_time += config.tick_time;

        false
    }

    /// Add boost force using the same acceleration in the air and on the ground.
    fn apply_boost_force(
        boost_dir: Vec3A,
        mutator_config: &MutatorConfig,
        linear_force: &mut Vec3A,
    ) {
        let mass = mutator_config.car_mass;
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
            let amount = (self.car_boost_amount() - config.boost_cost).max(0.0);
            self.set_car_boost_amount(amount);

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
                    let amount = self.car_boost_amount() + config.boost_recharge;
                    self.set_car_boost_amount(amount);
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
                let amount = self.car_boost_amount() + config.boost_recharge;
                self.set_car_boost_amount(amount);
            }
        }

        // Recompute the stored fraction only when the tank cap changes it.
        if self.state.boost < 0.0 || self.state.boost > mutator_config.car_max_boost_amount {
            let amount = self
                .state
                .boost
                .clamp(0.0, mutator_config.car_max_boost_amount)
                / 100.0;
            self.set_car_boost_amount(amount);

            // Keep the documented tank cap when `max / 100` rounds upward.
            if self.state.boost > mutator_config.car_max_boost_amount {
                self.state.boost = mutator_config.car_max_boost_amount;
            }
        }
    }

    pub(crate) fn finish_physics_tick(&mut self) {
        // Use the same velocity for the supersonic flag and the car state.
        let vel_uu = self.body.lin_vel * BT_TO_UU;

        self.state.phys.rot_mat = self.body.world_trans.matrix3;
        self.state.phys.rot_quat = self.body.world_quat;
        self.state.phys.pos = self.body.world_trans.translation * BT_TO_UU;
        self.state.phys.vel = vel_uu;
        self.state.phys.ang_vel = self.body.ang_vel;
        self.state.prev_controls = self.state.controls;
    }
}
