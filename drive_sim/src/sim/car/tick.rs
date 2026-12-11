//! Order the car phases before and after the physics solve.

use glam::{Quat, Vec3A};

use super::base::Car;
use crate::{
    MutatorConfig,
    bullet::dynamics::{discrete_dynamics_world::DiscreteDynamicsWorld, rigid_body::Impulse},
    consts::{BT_TO_UU, UU_TO_BT, car as car_consts},
    sim::{
        quantize::{
            limit_and_quantize_car, limit_length, position_uu, reproject_car_velocities,
            tick_start_quat, velocity_uu,
        },
        ue3::quat_rotate,
    },
};

pub(crate) struct CarTickConfig<'a> {
    pub(super) mutators: &'a MutatorConfig,
    pub(super) inv_mass: f32,
    pub(super) boost_cost: f32,
    pub(super) boost_recharge: f32,
    gravity_force: Vec3A,
    pub(super) tick_time: f32,
}

impl<'a> CarTickConfig<'a> {
    pub(crate) fn new(mutators: &'a MutatorConfig, tick_time: f32) -> Self {
        let car_mass = car_consts::MASS_BT;
        Self {
            mutators,
            inv_mass: 1.0 / car_mass,
            boost_cost: (mutators.boost_used_per_second / 100.0) * tick_time,
            boost_recharge: (mutators.recharge_boost_per_second / 100.0) * tick_time,
            gravity_force: (mutators.gravity * UU_TO_BT) * car_mass,
            tick_time,
        }
    }
}

/// Orientation values stay fixed from activation until the wheel update.
/// Keep the two quaternion conversions separate. They round differently.
pub(super) struct TickRotation {
    #[allow(dead_code)]
    quat: Quat,
    forward: Vec3A,
}

impl TickRotation {
    pub(super) fn new(quat: Quat) -> Self {
        Self {
            quat,
            forward: quat_rotate(quat, Vec3A::X),
        }
    }

    pub(super) fn forward(&self) -> Vec3A {
        self.forward
    }
}

/// Pre-physics outputs carried to the vehicle phase.
pub(crate) struct CarPreTick {
    forward_speed_uu: f32,
    lin_vel_before_jump: Vec3A,
}

impl Car {
    /// Prepare an active car before any wheel can apply an impulse to it.
    pub(crate) fn prepare_tick_start(
        &mut self,
        world: &mut DiscreteDynamicsWorld,
        cached_position: impl FnOnce(Vec3A) -> Option<Vec3A>,
    ) {
        let rb = &mut world.collision_obj;
        self.state.tick_start_pos = self.state.phys.pos;
        self.state.tick_start_basis = rb.get_world_trans().matrix3;

        let body_pos = rb.get_world_pos() * BT_TO_UU;
        let snapped_pos = cached_position(body_pos).unwrap_or_else(|| position_uu(body_pos));
        self.state.tick_start_vel = limit_and_quantize_car(rb, snapped_pos);

        self.copy_tick_start_motion(rb);
    }

    fn copy_tick_start_motion(&mut self, rb: &crate::bullet::dynamics::rigid_body::RigidBody) {
        self.state.phys.rot_mat = rb.get_world_trans().matrix3;
        self.state.phys.vel = rb.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;
    }

    /// Reuse the first velocity snap while the body still has that velocity.
    #[inline]
    fn quantized_drive_velocity(&self, vel_bt: Vec3A) -> Vec3A {
        let snapped = self.state.tick_start_vel;
        if vel_bt == snapped * UU_TO_BT {
            snapped
        } else {
            velocity_uu(vel_bt * BT_TO_UU)
        }
    }

    pub(crate) fn pre_tick_begin(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        _config: &CarTickConfig<'_>,
    ) -> CarPreTick {
        let rb = &mut collision_world.collision_obj;

        // `drive_sim` has no jump or flip phase. Reproject before the wheel
        // update so quantization overshoot is corrected before any wheel
        // reads the body speed.
        reproject_car_velocities(rb);

        let rotation = TickRotation::new(rb.get_world_rot());
        let lin_vel_before_jump = rb.lin_vel;
        let forward_speed_uu = rotation
            .forward()
            .dot(self.quantized_drive_velocity(lin_vel_before_jump));

        CarPreTick {
            forward_speed_uu,
            lin_vel_before_jump,
        }
    }

    /// Finish the car after the pre-physics phase.
    pub(crate) fn pre_tick_finish(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        config: &CarTickConfig<'_>,
        pre: CarPreTick,
    ) {
        let CarPreTick {
            forward_speed_uu,
            lin_vel_before_jump,
        } = pre;
        let rb = &mut collision_world.collision_obj;
        let (quant_throttle, quant_steer) = self.quantized_axes();
        // On ground, held boost with boost left forces the throttle to 1.
        // The forced value feeds wheel drive, wheel friction, and sticky
        // force. It matches catsim set_vehicle_input.
        // `is_on_ground` still holds last tick contacts at this point.
        let wheel_throttle =
            if self.state.is_on_ground && self.state.controls.boost && self.state.boost > 0.0 {
                1.0
            } else {
                quant_throttle
            };
        let rotation = TickRotation::new(rb.get_world_rot());
        // The wheel step quantizes a quaternion from the snapped basis.
        // This can round differently from the cached quaternion.
        let wheel_quat = tick_start_quat(rb.get_world_trans().matrix3);
        let wheel_vel_uu = if rb.lin_vel == lin_vel_before_jump {
            self.quantized_drive_velocity(lin_vel_before_jump)
        } else {
            // Cap the speed sample after a wheel impulse. Keep the
            // live body velocity for suspension and friction.
            let limited_uu = limit_length(rb.lin_vel * BT_TO_UU, car_consts::MAX_SPEED);
            velocity_uu(limited_uu)
        };
        let wheel_forward_speed_uu = quat_rotate(wheel_quat, Vec3A::X).dot(wheel_vel_uu);
        self.update_wheel_controls(
            wheel_forward_speed_uu,
            wheel_throttle,
            quant_steer,
            config.tick_time,
        );

        // On a continuous tick, sticky force uses the previous wheel
        // contacts. Reuse their direction.
        let refresh_sticky = std::mem::take(&mut self.refresh_sticky_on_step);
        let prior_up = if refresh_sticky {
            None
        } else if self.sticky_gate_prev {
            Some(self.bullet_vehicle.get_upwards_dir_from_wheel_contacts(rb))
        } else {
            let hits = &self.state.wheels_with_contact;
            let has_world = self.state.is_on_ground && hits.iter().any(|&hit| hit);
            has_world.then(|| {
                let sum = hits
                    .iter()
                    .filter(|&&hit| hit)
                    .map(|_| Vec3A::Z)
                    .sum::<Vec3A>();
                sum.try_normalize().unwrap_or_else(|| rb.get_up_vector())
            })
        };
        let prior_sticky = prior_up.map(|dir| {
            let force =
                self.sticky_force(dir, wheel_forward_speed_uu, wheel_throttle, config.mutators);
            (dir, force)
        });
        let mut linear_force = Vec3A::ZERO;
        if let Some((_, force)) = prior_sticky {
            linear_force += force;
        }
        self.update_boost(rotation.forward(), config, &mut linear_force);

        // Use the same forced throttle for wheel friction and drive.
        self.bullet_vehicle.update(
            collision_world,
            config.tick_time,
            self.state.handbrake_val,
            wheel_throttle,
        );

        let rb = &mut collision_world.collision_obj;
        if refresh_sticky && self.bullet_vehicle.num_world_contacts() != 0 {
            // Imported contact flags can be placeholders. Use the wheel rays
            // from this tick instead of applying a force from stale normals.
            let upwards_dir = self.bullet_vehicle.get_upwards_dir_from_wheel_contacts(rb);
            let sticky_force = self.sticky_force(
                upwards_dir,
                forward_speed_uu,
                wheel_throttle,
                config.mutators,
            );
            linear_force = sticky_force + linear_force;
        }

        // Add the pre-tick forces, then gravity. The total uses one rounding
        // step before the impulse is accumulated. `drive_sim` has no jump
        // force, so the jump term is an explicit zero to keep the add order.
        let total_force = (linear_force + Vec3A::ZERO) + config.gravity_force;
        if total_force != Vec3A::ZERO {
            rb.add_impulse(
                Impulse::Linear((total_force * config.inv_mass) * config.tick_time),
                false,
                true,
            );
        }

        self.update_contact_state();
    }
}
