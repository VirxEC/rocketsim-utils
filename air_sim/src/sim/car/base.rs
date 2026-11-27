use glam::{Affine3A, Mat3A, Vec3A};

use crate::{
    CarBodyConfig, CarControls, CarState, MutatorConfig,
    bullet::{
        box_shape::calculate_local_intertia,
        rigid_body::{Impulse, RigidBody},
    },
    consts::{BT_TO_UU, UU_TO_BT, car as car_consts},
    shared::{round_ties_even, round_ties_even_vec3a},
    sim::{
        car::car_controls::{quantize_axis_input, quantize_axis_inputs},
        ue3,
    },
};

#[derive(Clone, Copy)]
pub struct Car {
    config: CarBodyConfig,
    state: CarState,
    pub body: RigidBody,
    tick_time: f32,
}

impl Car {
    pub(crate) fn new(
        mutator_config: &MutatorConfig,
        gravity: Vec3A,
        config: CarBodyConfig,
        tick_time: f32,
    ) -> Self {
        let local_inertia =
            calculate_local_intertia(config.hitbox_size * UU_TO_BT * 0.5, mutator_config.car_mass);
        let body = RigidBody::new(mutator_config.car_mass, gravity, local_inertia);

        Self {
            config,
            state: CarState {
                boost: mutator_config.car_spawn_boost_amount,
                ..Default::default()
            },
            body,
            tick_time,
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
        self.body.set_center_of_mass_trans(Affine3A {
            matrix3: state.phys.rot_mat,
            translation: state.phys.pos * UU_TO_BT,
        });

        self.body.lin_vel = state.phys.vel * UU_TO_BT;
        self.body.ang_vel = state.phys.ang_vel;
        self.body.clear_accum_vels();

        self.state = *state;
    }

    fn update_air_torque(
        &mut self,
        mutator_config: &MutatorConfig,
        quant_throttle: f32,
        prev_is_flipping: bool,
        prev_flip_time: f32,
    ) {
        let (forward_dir, right_dir, up_dir) = ue3::quat_axes(self.body.world_rotation);

        if self.state.is_flipping && self.state.flip_rel_torque != Vec3A::ZERO {
            let rel_dodge_torque = self.state.flip_rel_torque;

            let mut pitch_scale = 1.0;
            if rel_dodge_torque.y != 0.0
                && self.state.controls.pitch != 0.0
                && rel_dodge_torque.y.signum() == self.state.controls.pitch.signum()
                && prev_flip_time >= car_consts::flip::PITCH_CANCEL_GATE_MIN_TIME
            {
                pitch_scale = 1.0
                    - quantize_axis_input(-self.state.controls.pitch)
                        .abs()
                        .min(1.0);
            }

            // Round each torque component to whole units before the pitch-cancel scale.
            let mut dodge_torque = round_ties_even_vec3a(Vec3A::new(
                rel_dodge_torque.x * car_consts::flip::TORQUE.x,
                rel_dodge_torque.y * car_consts::flip::TORQUE.y,
                0.0,
            ));
            dodge_torque.y *= pitch_scale;
            dodge_torque *= self.tick_time;

            let world_torque = Vec3A::new(
                (dodge_torque.y * right_dir.x + dodge_torque.x * forward_dir.x)
                    + dodge_torque.z * up_dir.x,
                (dodge_torque.y * right_dir.y + dodge_torque.x * forward_dir.y)
                    + dodge_torque.z * up_dir.y,
                (dodge_torque.y * right_dir.z + dodge_torque.x * forward_dir.z)
                    + dodge_torque.z * up_dir.z,
            );
            self.body
                .add_impulse(Impulse::Angular(world_torque), false, true);
        }

        {
            let inputs = quantize_axis_inputs(self.state.controls.pyr());

            let mut pitch_torque_scale = 1.0;
            if inputs != Vec3A::ZERO
                && (prev_is_flipping
                    || self.state.is_flipping
                    || prev_flip_time < car_consts::flip::PITCHLOCK_EXTRA_TIME)
            {
                pitch_torque_scale = 0.0;
            }

            let dirs = Mat3A::from_cols(
                -right_dir,   // pitch
                up_dir,       // yaw
                -forward_dir, // roll
            );

            let scaled_inputs = inputs * Vec3A::new(pitch_torque_scale, 1.0, 1.0);
            let torque = if inputs != Vec3A::ZERO {
                dirs * (scaled_inputs * car_consts::air_control::TORQUE)
            } else {
                Vec3A::ZERO
            };

            let retain = (Vec3A::ONE - scaled_inputs.abs()).with_z(1.0);
            let damping = dirs
                * (dirs.transpose_mul_vec3a(self.state.phys.ang_vel)
                    * car_consts::air_control::DAMPING
                    * retain);

            let rb_torque =
                (torque - damping) * car_consts::air_control::TORQUE_APPLY_SCALE * self.tick_time;

            self.body
                .add_impulse(Impulse::Angular(rb_torque), false, true);
        }

        let throttle_scale = if self.state.is_boosting {
            1.0
        } else {
            quant_throttle
        };
        if throttle_scale != 0.0 {
            // Target force grouping: ((forward * (accel * mass)) * input)
            // * UU_TO_BT, then the official force path applies
            // (force * inv_mass) * dt.
            let mass = mutator_config.car_mass;
            let inv_mass = 1.0 / mass;
            let force = ((forward_dir * (car_consts::drive::THROTTLE_AIR_ACCEL * mass))
                * throttle_scale)
                * UU_TO_BT;
            self.body.add_impulse(
                Impulse::Linear((force * inv_mass) * self.tick_time),
                false,
                true,
            );
        }
    }

    fn update_double_jump_or_flip(
        &mut self,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
        forward_speed_uu: f32,
        was_is_jumping: bool,
    ) {
        self.state.air_time += self.tick_time;

        if self.state.has_jumped && !was_is_jumping && !self.state.is_jumping {
            self.state.air_time_since_jump += self.tick_time;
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
                    mutator_config.unlimited_flips
                } else {
                    mutator_config.unlimited_double_jumps
                };

            if can_use {
                self.state.has_jumped = true;

                if is_flip_input {
                    self.state.flip_time = 0.0;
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

                    if deadzone_dodge_dir.length_squared() > f32::EPSILON * f32::EPSILON {
                        self.state.flip_rel_torque = Vec3A::new(-dodge_dir.y, dodge_dir.x, 0.0);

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

                        // Target dodge grouping. The initial velocity is
                        // mass-scaled, the backward X scale is rounded before
                        // the speed ratio, and the official impulse path
                        // divides by the same mass.
                        let mass = mutator_config.car_mass;
                        let inv_mass = 1.0 / mass;
                        let dodge_imp = car_consts::flip::INITIAL_VEL_SCALE * mass;
                        let dodge_imp_x = if should_dodge_backwards {
                            round_ties_even(dodge_imp * car_consts::flip::BACKWARD_IMPULSE_SCALE_X)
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

                        let (forward, _, _) = ue3::quat_axes(self.body.world_rotation);
                        let forward_dir_2d = ue3::dodge_direction(forward);
                        let right_dir_2d = Vec3A::new(-forward_dir_2d.y, forward_dir_2d.x, 0.0);
                        let final_delta_vel = initial_dodge_vel.x * forward_dir_2d
                            + initial_dodge_vel.y * right_dir_2d;

                        let impulse_bt = final_delta_vel * UU_TO_BT;
                        self.body
                            .add_impulse(Impulse::Linear(impulse_bt * inv_mass), false, false);
                        self.body.limit_vels(
                            car_consts::MAX_SPEED * UU_TO_BT,
                            car_consts::MAX_ANG_SPEED,
                        );
                    }
                } else {
                    let (_, _, up_dir) = ue3::quat_axes(self.body.world_rotation);
                    let mass = mutator_config.car_mass;
                    let jump_impulse =
                        (up_dir * (mutator_config.jump_immediate_force * mass)) * UU_TO_BT;
                    self.body.add_impulse(
                        Impulse::Linear(jump_impulse * (1.0 / mass)),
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
                flip_time_pre + self.tick_time
            } else {
                self.tick_time
            };
        } else {
            self.state.flip_time += self.tick_time;
        }
    }

    /// Apply one target boost force.
    ///
    /// The target rotates `(1, 0, 0)` by the tick-start quantized body
    /// quaternion and always uses the ground boost acceleration value.
    fn apply_boost_force(&mut self, mutator_config: &MutatorConfig) {
        let mass = mutator_config.car_mass;
        let inv_mass = 1.0 / mass;
        let boost_dir = ue3::quat_rotate(self.body.world_rotation, Vec3A::X);
        let force = (boost_dir * (mutator_config.boost_accel_air * mass)) * UU_TO_BT;
        self.body.add_impulse(
            Impulse::Linear((force * inv_mass) * self.tick_time),
            false,
            true,
        );
    }

    fn update_boost(&mut self, mutator_config: &MutatorConfig) {
        if self.state.is_boosting {
            let cost = mutator_config.boost_used_per_second * self.tick_time;
            self.state.boost = (self.state.boost - cost).max(0.0);
            let depleted = self.state.boost == 0.0;
            let latch_expired = !self.state.controls.boost
                && self.state.boosting_time >= car_consts::boost::MIN_TIME;
            if depleted || latch_expired {
                self.state.is_boosting = false;
                self.state.boosting_time = 0.0;
                self.state.time_since_boosted += self.tick_time;

                if mutator_config.recharge_boost_enabled
                    && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
                {
                    self.state.boost += mutator_config.recharge_boost_per_second * self.tick_time;
                }
            } else {
                self.state.is_boosting = true;
                self.state.boosting_time += self.tick_time;
                self.state.time_since_boosted = 0.0;

                self.apply_boost_force(mutator_config);
            }
        } else if self.state.controls.boost && self.state.boost > 0.0 {
            self.state.is_boosting = true;
            self.state.boosting_time += self.tick_time;
            self.state.time_since_boosted = 0.0;

            self.apply_boost_force(mutator_config);
        } else {
            self.state.is_boosting = false;
            self.state.boosting_time = 0.0;
            self.state.time_since_boosted += self.tick_time;

            if mutator_config.recharge_boost_enabled
                && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
            {
                self.state.boost += mutator_config.recharge_boost_per_second * self.tick_time;
            }
        }

        self.state.boost = self
            .state
            .boost
            .clamp(0.0, mutator_config.car_max_boost_amount);
    }

    /// Apply ongoing-flip vertical damping before wheel updates.
    /// Keep flip timers unchanged until the per-car update.
    fn apply_flip_zdamp_prepass(&mut self) {
        if !self.state.is_flipping {
            return;
        }

        if !(car_consts::flip::Z_DAMP_START..=car_consts::flip::TORQUE_TIME)
            .contains(&self.state.flip_time)
        {
            return;
        }

        if self.body.lin_vel.z < 0.0 || self.state.flip_time < car_consts::flip::Z_DAMP_END {
            self.body.lin_vel.z *= 1.0 - car_consts::flip::Z_DAMP_120;
        }
    }

    pub(crate) fn pre_tick_update(&mut self, mutator_config: &MutatorConfig) {
        self.apply_flip_zdamp_prepass();
        self.state.controls = self.state.controls.clamp();
        let forward_speed_uu = self.body.get_forward_speed() * BT_TO_UU;
        let jump_pressed = self.state.controls.jump && !self.state.prev_controls.jump;

        // Controls do not change until the next tick. The air throttle uses
        // the same quantized throttle as the other consumers.
        let quant_throttle = quantize_axis_input(self.state.controls.throttle);

        let prev_is_flipping = self.state.is_flipping;
        let prev_flip_time = self.state.flip_time;
        let was_is_jumping = self.state.is_jumping;
        self.update_double_jump_or_flip(
            mutator_config,
            jump_pressed,
            forward_speed_uu,
            was_is_jumping,
        );

        self.update_air_torque(
            mutator_config,
            quant_throttle,
            prev_is_flipping,
            prev_flip_time,
        );
        self.update_boost(mutator_config);
    }

    pub(crate) fn post_tick_update(&mut self) {
        self.state.phys.rot_mat = self.body.world_trans.matrix3;
        self.state.phys.rot_quat = self.body.world_rotation;
        self.state.phys.pos = self.body.world_trans.translation * BT_TO_UU;
        self.state.prev_controls = self.state.controls;
    }

    pub(crate) fn finish_physics_tick(&mut self) {
        self.state.phys.vel = self.body.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = self.body.ang_vel;
    }

    pub fn step_tick(&mut self, mutator_config: &MutatorConfig) {
        self.body
            .limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
        crate::sim::quantize::quantize(&mut self.body);
        // Sync the cached state after rigid-body limits.
        self.state.phys.vel = self.body.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = self.body.ang_vel;

        self.pre_tick_update(mutator_config);

        self.body.step_simulation(self.tick_time);

        self.post_tick_update();
        self.finish_physics_tick();
    }
}
