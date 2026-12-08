//! Order the car phases before and after the physics solve.

use glam::{Quat, Vec3A};

use super::{air_control::BodyAxes, base::Car, inertia::apply_world_torques};
use crate::{
    MutatorConfig,
    bullet::rigid_body::Impulse,
    consts::{BT_TO_UU, UU_TO_BT, car as car_consts},
    sim::{
        quantize::{limit_and_quantize_car, position_uu, reproject_car_velocities, velocity_uu},
        ue3::{quat_axes, quat_rotate},
    },
};

pub(crate) struct CarTickConfig<'a> {
    pub(super) mutators: &'a MutatorConfig,
    pub(super) inv_mass: f32,
    pub(super) boost_cost: f32,
    pub(super) boost_recharge: f32,
    pub(super) tick_time: f32,
    gravity_force: Vec3A,
}

impl<'a> CarTickConfig<'a> {
    pub(crate) fn new(mutators: &'a MutatorConfig, tick_time: f32) -> Self {
        Self {
            mutators,
            inv_mass: 1.0 / mutators.car_mass,
            boost_cost: (mutators.boost_used_per_second / 100.0) * tick_time,
            boost_recharge: (mutators.recharge_boost_per_second / 100.0) * tick_time,
            tick_time,
            gravity_force: (mutators.gravity * UU_TO_BT) * mutators.car_mass,
        }
    }
}

/// Orientation values stay fixed from activation until the wheel update.
/// Keep the two quaternion conversions separate. They round differently.
pub(super) struct TickRotation {
    quat: Quat,
    pub(super) forward: Vec3A,
    axes: Option<BodyAxes>,
}

impl TickRotation {
    fn new(quat: Quat) -> Self {
        Self {
            quat,
            forward: quat_rotate(quat, Vec3A::X),
            axes: None,
        }
    }

    pub(super) fn axes(&mut self) -> BodyAxes {
        *self.axes.get_or_insert_with(|| {
            let (forward, right, up) = quat_axes(self.quat);
            BodyAxes { forward, right, up }
        })
    }
}

pub(super) struct FlipPhase {
    #[allow(dead_code)]
    is_flipping_at_start: bool,
    pub(super) prev_is_flipping: bool,
    pub(super) prev_flip_time: f32,
    #[allow(dead_code)]
    ended: bool,
}

impl Car {
    fn prepare_tick_start(&mut self) {
        let snapped_pos = position_uu(self.body.world_trans.translation * BT_TO_UU);
        self.tick_start_vel = limit_and_quantize_car(&mut self.body, snapped_pos);

        // Keep the quantized motion for force calculations before correcting
        // speed overshoot in the physics body.
        self.state.phys.rot_mat = self.body.world_trans.matrix3;
        self.state.phys.vel = self.body.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = self.body.ang_vel;
    }

    /// True when the ongoing-flip vertical damping applies this tick.
    fn flip_zdamp_active(&self) -> bool {
        self.state.is_flipping
            && (car_consts::flip::Z_DAMP_START..=car_consts::flip::TORQUE_TIME)
                .contains(&self.state.flip_time)
    }

    /// Apply ongoing-flip vertical damping before wheel updates.
    /// Keep flip timers unchanged until the per-car update.
    fn apply_flip_zdamp_prepass(&mut self, car_mass: f32) {
        if !self.flip_zdamp_active() {
            return;
        }

        if self.body.lin_vel.z < 0.0 || self.state.flip_time < car_consts::flip::Z_DAMP_END {
            let vel_uu = self.quantized_drive_velocity(self.body.lin_vel);
            let dv_uu = (-vel_uu.z) * car_consts::flip::Z_DAMP_120;
            if dv_uu.abs() >= car_consts::flip::Z_DAMP_MIN_SPEED {
                let inv_mass = 1.0 / car_mass;
                let impulse = (dv_uu * UU_TO_BT) * (1.0 / inv_mass);
                self.body.lin_vel.z += impulse * inv_mass;
            }
        }

        // Native clamps after the z-damp. The tick-start quantization can put
        // the speed just above the cap. Keep that value for the damp, as the
        // reference does, then clamp the body.
        reproject_car_velocities(&mut self.body);
    }

    /// Reuse the first velocity snap while the body still has that velocity.
    /// At car speeds, the grid offset survives the unit round trip. A speed
    /// cap, flip, or another car's wheel can change the live body velocity.
    #[inline]
    fn quantized_drive_velocity(&self, vel_bt: Vec3A) -> Vec3A {
        let snapped = self.tick_start_vel;
        if vel_bt == snapped * UU_TO_BT {
            snapped
        } else {
            velocity_uu(vel_bt * BT_TO_UU)
        }
    }

    fn update_jump_and_flip(
        &mut self,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        jump_press: bool,
        forward_speed_uu: f32,
    ) -> (FlipPhase, Vec3A) {
        // The auto-flip and auto-roll gates need the state before landing
        // can clear the flip.
        let tick_start_is_flipping = self.state.is_flipping;

        let was_is_jumping = self.state.is_jumping;

        // Air_sim does not simulate the initial ground jump or auto-flip.
        let jump_force = Vec3A::ZERO;

        let prev_is_flipping = self.state.is_flipping;
        let prev_flip_time = self.state.flip_time;

        let flip_ended = self.update_double_jump_or_flip(
            config,
            rotation,
            jump_press,
            forward_speed_uu,
            was_is_jumping,
        );

        (
            FlipPhase {
                is_flipping_at_start: tick_start_is_flipping,
                prev_is_flipping,
                prev_flip_time,
                ended: flip_ended,
            },
            jump_force,
        )
    }

    fn pre_tick_begin(&mut self, config: &CarTickConfig<'_>) -> (FlipPhase, Vec3A) {
        let reproject = !self.flip_zdamp_active();

        let jump_pressed = self.state.controls.jump && !self.state.prev_controls.jump;
        let jump_press = jump_pressed;

        // An airborne jump or dodge caps the velocity after its impulse. Use
        // the snapped velocity for that impulse, not the result of a second cap.
        let defer_reproject = reproject && jump_press;
        if reproject && !defer_reproject {
            reproject_car_velocities(&mut self.body);
        }

        let mut rotation = TickRotation::new(self.body.world_quat);
        let lin_vel_before_jump = self.body.lin_vel;
        let forward_speed_uu = rotation
            .forward
            .dot(self.quantized_drive_velocity(lin_vel_before_jump));
        let (flip, jump_force) =
            self.update_jump_and_flip(config, &mut rotation, jump_press, forward_speed_uu);
        if defer_reproject && self.body.lin_vel == lin_vel_before_jump {
            // No impulse capped the body. Keep the capped sample for the wheel update.
            reproject_car_velocities(&mut self.body);
        }

        (flip, jump_force)
    }

    fn pre_tick_finish(&mut self, config: &CarTickConfig<'_>, flip: FlipPhase, jump_force: Vec3A) {
        let quant_throttle = self.quantized_throttle();
        let mut rotation = TickRotation::new(self.body.world_quat);

        let mut linear_force = Vec3A::ZERO;
        let (air_force, [lead, control, damping, flip_torque]) =
            self.air_force_and_torques(config.mutators, &mut rotation, quant_throttle, &flip);
        if air_force != Vec3A::ZERO {
            linear_force += air_force;
        }
        // Auto-roll comes first in the force and torque sums. Air_sim has no
        // ground, so the auto-roll torque is zero.
        apply_world_torques(
            &mut self.body,
            &[Vec3A::ZERO, lead, control, damping, flip_torque],
            config.tick_time,
        );

        self.update_boost(rotation.forward, config, &mut linear_force);

        // Add the sustained jump force to the other pre-tick forces first, so
        // the total uses one rounding step like the other force sources.
        let total_force = (linear_force + jump_force) + config.gravity_force;
        if total_force != Vec3A::ZERO {
            self.body.add_impulse(
                Impulse::Linear((total_force * config.inv_mass) * config.tick_time),
                false,
                true,
            );
        }
    }

    fn step_physics(&mut self) {
        self.body.lin_vel = (self.body.lin_vel + Vec3A::ZERO) + self.body.accum_lin_vel;
        self.body.ang_vel = (self.body.ang_vel + Vec3A::ZERO) + self.body.accum_ang_vel;

        let (trans, rot) = self.body.predict_integration_trans_and_rot(self.tick_time);
        self.body.set_center_of_mass_trans_and_rot(trans, rot);
    }

    pub fn step_tick(&mut self, mutator_config: &MutatorConfig) {
        self.body.clear_accum_vels();
        let config = CarTickConfig::new(mutator_config, self.tick_time);

        self.prepare_tick_start();
        self.apply_flip_zdamp_prepass(config.mutators.car_mass);

        let (flip, jump_force) = self.pre_tick_begin(&config);
        self.pre_tick_finish(&config, flip, jump_force);

        self.step_physics();
        self.finish_physics_tick();
    }
}
