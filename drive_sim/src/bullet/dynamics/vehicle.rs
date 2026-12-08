use glam::Vec3A;

use crate::{
    bullet::{
        collision::StaticPlaneShape,
        dynamics::{
            contact_constraint::{
                resolve_single_bilateral_fake_ground_at_offset, resolve_single_collision_static,
            },
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::RigidBody,
        },
        linear_math::{basis_columns_from_quat, cross_unfused},
    },
    consts::{BT_TO_UU, UU_TO_BT, bullet_vehicle, curves},
    shared::{cosf, reduced_sin_cosf, sinf},
};

pub const NUM_WHEELS: usize = 4;

/// Apply a wheel impulse at a world point.
///
/// Apply the world inverse inertia in row order to preserve the rounding of
/// the angular impulse.
#[inline]
fn apply_wheel_impulse(cb: &mut RigidBody, impulse: Vec3A, rel_pos: Vec3A) {
    cb.lin_vel += impulse * cb.inv_mass;
    let torque = cross_unfused(rel_pos, impulse);
    cb.ang_vel += cb.apply_inverse_inertia_world_bt(torque);
}

#[derive(Clone, Copy, Debug)]
pub struct RaycastInfo {
    pub contact_normal: Vec3A,
    pub contact_point: Vec3A,
    pub suspension_length: f32,
    pub impulse: Vec3A,
    pub is_in_contact_with_world: bool,
    pub clipped_inv_contact_dot_suspension: f32,
    pub suspension_relative_vel: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct WheelInfo {
    pub raycast_info: Option<RaycastInfo>,
    pub hard_point: Vec3A,
    pub axle_dir: Vec3A,
    pub chassis_connection_point_cs: Vec3A,
    pub suspension_rest_length_1: f32,
    pub wheels_radius: f32,
    pub engine_force: f32,
    pub brake: f32,
    pub steer_angle: f32,
    pub vel_at_contact_point: Vec3A,
    pub lat_friction: f32,
    pub long_friction: f32,
    pub suspension_force_scale: f32,
    pub extra_pushback: f32,
    pub real_ray_length: f32,
}

impl WheelInfo {
    pub const DEFAULT: Self = Self {
        raycast_info: None,
        hard_point: Vec3A::ZERO,
        axle_dir: Vec3A::ZERO,
        chassis_connection_point_cs: Vec3A::ZERO,
        suspension_rest_length_1: 0.0,
        wheels_radius: 0.0,
        engine_force: 0.0,
        brake: 0.0,
        steer_angle: 0.0,
        vel_at_contact_point: Vec3A::ZERO,
        lat_friction: 1.0,
        long_friction: 1.0,
        suspension_force_scale: 1.0,
        extra_pushback: 0.0,
        real_ray_length: 0.0,
    };

    pub const fn set_params(
        &mut self,
        chassis_connection_cs: Vec3A,
        suspension_rest_length: f32,
        wheel_radius: f32,
        suspsension_force_scale: f32,
    ) {
        self.chassis_connection_point_cs = chassis_connection_cs;
        self.suspension_rest_length_1 = suspension_rest_length;
        self.wheels_radius = wheel_radius;
        self.suspension_force_scale = suspsension_force_scale;

        let suspension_travel = bullet_vehicle::MAX_SUSPENSION_TRAVEL * UU_TO_BT;
        self.real_ray_length =
            (self.suspension_rest_length_1 + self.wheels_radius) + suspension_travel;
    }

    pub fn prepare_for_raycast(&mut self, chassis_trans: &glam::Affine3A) -> (Vec3A, Vec3A) {
        self.hard_point = chassis_trans.transform_point3a(self.chassis_connection_point_cs);
        let target = self.hard_point - (chassis_trans.matrix3.z_axis * self.real_ray_length);

        (self.hard_point, target)
    }

    pub fn reset_wheel_suspension(&mut self) {
        self.extra_pushback = 0.0;
        self.raycast_info = None;
    }

    /// Apply one wheel ray result to this wheel.
    ///
    /// Returns the contact point offset from the chassis translation. Reuse it
    /// for the suspension and friction impulses in the same tick.
    #[allow(clippy::too_many_arguments)]
    pub fn apply_ray_cast(
        &mut self,
        chassis: &RigidBody,
        chassis_trans: &glam::Affine3A,
        front_axle_dir: Vec3A,
        contact_point: Vec3A,
        contact_normal: Vec3A,
        time_step: f32,
        front: bool,
    ) -> Vec3A {
        let is_in_contact_with_world = true;

        // `front_axle_dir` is the cached steered axle shared by front
        // wheels with equal steer angles; wheels with a different angle
        // get their own axle from the caller.
        self.axle_dir = if front {
            front_axle_dir
        } else {
            chassis_trans.matrix3.y_axis
        };

        let up = chassis_trans.matrix3.z_axis;
        let wheel_trace_len_sq = (self.hard_point - contact_point).dot(up);

        let suspension_travel = bullet_vehicle::MAX_SUSPENSION_TRAVEL * UU_TO_BT;
        let max_suspension_len = self.suspension_rest_length_1 + suspension_travel;

        let contact_offset = contact_point - chassis_trans.translation;
        self.vel_at_contact_point = chassis.get_vel_in_local_point(contact_offset);

        let proj_vel = contact_normal.dot(self.vel_at_contact_point);
        let denom = contact_normal.dot(up);

        let (suspension_relative_vel, clipped_inv_contact_dot_suspension) = if denom > 0.1 {
            let inv = 1.0 / denom;
            (proj_vel * inv, inv)
        } else {
            (0.0, 10.0)
        };

        let suspension_length = (wheel_trace_len_sq - self.wheels_radius).min(max_suspension_len);

        self.extra_pushback = 0.0;
        if is_in_contact_with_world {
            let ray_pushback_thresh = self.suspension_rest_length_1 + self.wheels_radius
                - bullet_vehicle::SUSPENSION_SUBTRACTION;
            if wheel_trace_len_sq < ray_pushback_thresh {
                let wheel_trace_dist_delta = wheel_trace_len_sq - ray_pushback_thresh;

                let collision_result = resolve_single_collision_static(
                    chassis,
                    contact_offset,
                    self.vel_at_contact_point,
                    contact_normal,
                    time_step,
                    wheel_trace_dist_delta,
                );

                self.extra_pushback = collision_result / NUM_WHEELS as f32;
            }
        }

        self.raycast_info = Some(RaycastInfo {
            contact_normal,
            contact_point,
            suspension_length,
            impulse: Vec3A::ZERO,
            is_in_contact_with_world,
            clipped_inv_contact_dot_suspension,
            suspension_relative_vel,
        });

        contact_offset
    }

    pub fn refresh_friction_curves(
        &mut self,
        chassis: &RigidBody,
        chassis_translation: Vec3A,
        contact_normal: Vec3A,
        handbrake_val: f32,
        real_throttle: f32,
    ) {
        let lat_dir = self.axle_dir;
        let long_dir = cross_unfused(lat_dir, contact_normal);
        let wheel_delta = self.hard_point - chassis_translation;
        let cross_vec = (cross_unfused(chassis.ang_vel, wheel_delta) + chassis.lin_vel) * BT_TO_UU;
        let base_friction = cross_vec.dot(lat_dir).abs();
        let friction_curve_input = if base_friction > 5.0 {
            base_friction / (cross_vec.dot(long_dir).abs() + base_friction)
        } else {
            0.0
        };

        let mut lat_friction = curves::LAT_FRICTION.get_output(friction_curve_input);

        let mut long_friction = 1.0;
        if handbrake_val != 0.0 {
            lat_friction *= 1.0
                + (curves::HANDBRAKE_LAT_FRICTION_FACTOR.get_output(friction_curve_input) - 1.0)
                    * handbrake_val;
            long_friction *= 1.0
                + (curves::HANDBRAKE_LONG_FRICTION_FACTOR.get_output(friction_curve_input) - 1.0)
                    * handbrake_val;
        }

        if real_throttle == 0.0 {
            let non_sticky_scale = curves::NON_STICKY_FRICTION_FACTOR.get_output(contact_normal.z);
            lat_friction *= non_sticky_scale;
            long_friction *= non_sticky_scale;
        }

        self.lat_friction = lat_friction;
        self.long_friction = long_friction;
    }

    /// Build the world-space friction impulse for one wheel.
    ///
    /// `dt_scale` is the time step multiplied by the friction scale. The result
    /// includes it. `apply_friction_impulses` adds it to the chassis.
    pub fn calc_friction_impulses(
        &mut self,
        chassis: &RigidBody,
        contact_normal: Vec3A,
        contact_offset: Vec3A,
        time_step: f32,
        dt_scale: f32,
    ) -> Vec3A {
        let axle_dir = self.axle_dir;

        let forward_dir = cross_unfused(contact_normal, axle_dir).normalize_or_zero();

        // Lateral friction resolves against a fixed ground body, not the
        // body that the wheel ray hit.
        let side_impulse =
            resolve_single_bilateral_fake_ground_at_offset(chassis, contact_offset, axle_dir);

        let rolling_friction = if self.engine_force == 0.0 {
            if self.brake == 0.0 {
                0.0
            } else {
                const ROLLING_FRICTION_SCALE: f32 = 113.73963;

                let contact_vel = self.vel_at_contact_point;
                let mut rel_vel = contact_vel.dot(forward_dir);

                if time_step > 1.0 / 80.0 {
                    let threshold = 0.8 - (1.0 / (time_step * 150.0));
                    if rel_vel.abs() < threshold {
                        rel_vel = 0.0;
                    }
                }

                (-rel_vel * ROLLING_FRICTION_SCALE).clamp(-self.brake, self.brake) * dt_scale
            }
        } else {
            -self.engine_force * time_step
        };

        let roll = rolling_friction * self.long_friction;
        let side = (side_impulse * dt_scale) * self.lat_friction;
        forward_dir * roll + axle_dir * side
    }

    pub fn update_friction_impulse(
        &mut self,
        chassis: &RigidBody,
        contact_offset: Vec3A,
        time_step: f32,
        dt_scale: f32,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let contact_normal = raycast_info.contact_normal;
        let impulse = self.calc_friction_impulses(
            chassis,
            contact_normal,
            contact_offset,
            time_step,
            dt_scale,
        );

        if let Some(raycast_info) = self.raycast_info.as_mut() {
            raycast_info.impulse = impulse;
        }
    }

    /// Add this wheel's suspension impulse to the chassis.
    ///
    /// `contact_offset` is the contact point minus the chassis translation.
    pub fn update_suspension(
        &mut self,
        cb: &mut RigidBody,
        contact_offset: Vec3A,
        delta_time: f32,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let force = (self.suspension_rest_length_1 - raycast_info.suspension_length)
            * bullet_vehicle::SUSPENSION_STIFFNESS
            * raycast_info.clipped_inv_contact_dot_suspension;

        let damping_vel_scale = if raycast_info.suspension_relative_vel < 0.0 {
            bullet_vehicle::WHEELS_DAMPING_COMPRESSION
        } else {
            bullet_vehicle::WHEELS_DAMPING_RELAXATION
        };

        let mut wheels_suspension_force =
            force - (damping_vel_scale * raycast_info.suspension_relative_vel);
        wheels_suspension_force *= self.suspension_force_scale;
        if wheels_suspension_force <= 0.0 {
            return;
        }
        let base_force_scale = wheels_suspension_force * delta_time + self.extra_pushback;

        let force = raycast_info.contact_normal * base_force_scale;
        apply_wheel_impulse(cb, force, contact_offset);
    }

    /// Apply the cached friction impulse to the chassis.
    ///
    /// The cached value already includes the time step and friction scale.
    /// This method adds it at the contact lever arm. A zero impulse is
    /// skipped because a vector add would change a signed zero in the chassis
    /// velocity.
    ///
    /// `contact_offset` is the contact point minus the chassis translation.
    pub fn apply_friction_impulses(
        &self,
        cb: &mut RigidBody,
        chassis_trans: &glam::Affine3A,
        contact_offset: Vec3A,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let impulse = raycast_info.impulse;
        if (impulse.x * impulse.x + impulse.y * impulse.y) + impulse.z * impulse.z == 0.0 {
            return;
        }

        let up = chassis_trans.matrix3.z_axis;
        let contact_up_dot = up.dot(contact_offset);
        let wheel_rel_pos = contact_offset - up * contact_up_dot;

        apply_wheel_impulse(cb, raycast_info.impulse, wheel_rel_pos);
    }
}

#[derive(Clone, Copy, Debug)]
pub struct VehicleRL {
    pub wheels: [WheelInfo; NUM_WHEELS],
}

impl Default for VehicleRL {
    fn default() -> Self {
        Self {
            wheels: [WheelInfo::DEFAULT; NUM_WHEELS],
        }
    }
}

impl VehicleRL {
    /// Reset transient wheel contacts for planning reuse. Keeps config.
    pub fn reset_transient_contacts(&mut self) {
        for wheel in &mut self.wheels {
            wheel.raycast_info = None;
            wheel.hard_point = Vec3A::ZERO;
            wheel.axle_dir = Vec3A::ZERO;
            wheel.engine_force = 0.0;
            wheel.brake = 0.0;
            wheel.steer_angle = 0.0;
            wheel.vel_at_contact_point = Vec3A::ZERO;
            wheel.lat_friction = 1.0;
            wheel.long_friction = 1.0;
            wheel.extra_pushback = 0.0;
            // Keep chassis_connection_point_cs, suspension_rest_length_1,
            // wheels_radius, suspension_force_scale, real_ray_length.
        }
    }

    pub fn get_upwards_dir_from_wheel_contacts(&self, cb: &RigidBody) -> Vec3A {
        let mut sum_contact_dir = Vec3A::ZERO;
        for wheel in &self.wheels {
            if let Some(raycast_info) = wheel.raycast_info.as_ref()
                && raycast_info.is_in_contact_with_world
            {
                sum_contact_dir += raycast_info.contact_normal;
            }
        }

        sum_contact_dir
            .try_normalize()
            .unwrap_or_else(|| cb.get_up_vector())
    }

    /// Number of wheels whose last raycast hit a world body.
    pub fn num_world_contacts(&self) -> usize {
        self.wheels
            .iter()
            .filter(|wheel| {
                wheel
                    .raycast_info
                    .as_ref()
                    .is_some_and(|info| info.is_in_contact_with_world)
            })
            .count()
    }

    pub fn update(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        time_step: f32,
        handbrake_val: f32,
        real_throttle: f32,
    ) {
        let chassis_trans = *collision_world.collision_obj.get_world_trans();
        let chassis_translation = chassis_trans.translation;
        let friction_scale = collision_world.collision_obj.mass / 3.0;

        let mut sources = [Vec3A::ZERO; NUM_WHEELS];
        let mut targets = [Vec3A::ZERO; NUM_WHEELS];

        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            (sources[i], targets[i]) = wheel.prepare_for_raycast(&chassis_trans);
        }

        // Copy hit geometry so later wheel resolves can read updated body velocities.
        let owned_hits: [Option<(Vec3A, Vec3A)>; NUM_WHEELS] = std::array::from_fn(|i| {
            StaticPlaneShape::perform_raycast(sources[i], targets[i]).map(|point| (point, Vec3A::Z))
        });

        // Front wheels normally share one steer angle, so their steered
        // axle is identical. Compute it lazily and reuse it while the
        // steer angle matches (each build needs a sin/cos pair). If a
        // front wheel ever carries a different angle, fall back to its
        // own axle with the original formula.
        let mut front_axle_cache: Option<(f32, Vec3A)> = None;
        let mut contact_offsets = [Vec3A::ZERO; NUM_WHEELS];
        let mut num_wheels_in_contact = 0;
        // Visit the wheels in array order. The side index mapping is mirrored,
        // so array order matches the physical side order. A multi-wheel push
        // then adds in that order.
        for i in 0..NUM_WHEELS {
            let Some((contact_point, contact_normal)) = owned_hits[i] else {
                self.wheels[i].reset_wheel_suspension();
                continue;
            };
            let wheel = &mut self.wheels[i];
            let chassis = &collision_world.collision_obj;
            num_wheels_in_contact += 1;
            let front = i < 2;
            let steer_angle = wheel.steer_angle;
            let axle_dir = if front {
                match front_axle_cache {
                    Some((cached_angle, cached_axle)) if cached_angle == steer_angle => cached_axle,
                    _ => {
                        let axle = steered_right_column(
                            chassis_trans.matrix3.z_axis,
                            chassis_trans.matrix3.y_axis,
                            steer_angle,
                        );
                        front_axle_cache = Some((steer_angle, axle));
                        axle
                    }
                }
            } else {
                chassis_trans.matrix3.y_axis
            };

            contact_offsets[i] = wheel.apply_ray_cast(
                chassis,
                &chassis_trans,
                axle_dir,
                contact_point,
                contact_normal,
                time_step,
                front,
            );

            wheel.refresh_friction_curves(
                chassis,
                chassis_translation,
                contact_normal,
                handbrake_val,
                real_throttle,
            );
        }

        if num_wheels_in_contact < 3 {
            for wheel in &mut self.wheels {
                wheel.engine_force /= 4.0;
            }
        }

        if num_wheels_in_contact == 0 {
            return;
        }

        let chassis = &mut collision_world.collision_obj;
        Self::apply_wheel_impulses(
            chassis,
            &mut self.wheels,
            &chassis_trans,
            &contact_offsets,
            time_step,
            friction_scale,
        );
    }

    /// Apply the wheel suspension and friction impulses to the chassis.
    ///
    /// Apply all suspension impulses first. Calculate all friction impulses
    /// from that chassis state before applying any of them. Visit the wheels
    /// in array order to preserve the floating-point sum.
    fn apply_wheel_impulses(
        chassis: &mut RigidBody,
        wheels: &mut [WheelInfo; NUM_WHEELS],
        chassis_trans: &glam::Affine3A,
        contact_offsets: &[Vec3A; NUM_WHEELS],
        time_step: f32,
        friction_scale: f32,
    ) {
        for (wheel, &contact_offset) in wheels.iter_mut().zip(contact_offsets) {
            wheel.update_suspension(chassis, contact_offset, time_step);
        }

        let dt_scale = time_step * friction_scale;
        for (wheel, &contact_offset) in wheels.iter_mut().zip(contact_offsets) {
            wheel.update_friction_impulse(chassis, contact_offset, time_step, dt_scale);
        }

        for (wheel, &contact_offset) in wheels.iter().zip(contact_offsets) {
            wheel.apply_friction_impulses(chassis, chassis_trans, contact_offset);
        }
    }
}

/// Right column of a steered wheel, in world space.
///
/// `car_up` is the rotation axis. `car_right` is the chassis right axis in
/// world space. `steer_angle` is the steer angle in radians.
///
/// The helper builds a quaternion for `steer_angle` about `car_up`, converts
/// it to a rotation matrix, and multiplies the matrix by `car_right`.
fn steered_right_column(car_up: Vec3A, car_right: Vec3A, steer_angle: f32) -> Vec3A {
    let up = car_up;
    let half_angle = steer_angle * 0.5;
    let (sin_value, cos_value) = sin_cos(half_angle);

    // Use the half angle directly when it is zero and the axis is non-zero.
    // The division then has a zero numerator and no zero divisor.
    let sin_scale = if half_angle == 0.0 && up.length_squared() > 0.0 {
        half_angle
    } else {
        sin_value / up.length()
    };

    let cos_half = if half_angle == 0.0 { 1.0 } else { cos_value };

    let q = glam::Quat::from_vec4((up * sin_scale).extend(cos_half));
    basis_columns_from_quat(q) * car_right
}

#[inline]
fn sin_cos(x: f32) -> (f32, f32) {
    #[cfg(target_arch = "x86_64")]
    if std::arch::is_x86_feature_detected!("fma") {
        // SAFETY: The runtime check reported FMA support.
        return unsafe { sin_cos_fma(x) };
    }
    sin_cos_impl(x)
}

#[inline(always)]
fn sin_cos_impl(x: f32) -> (f32, f32) {
    if x.abs() <= std::f32::consts::FRAC_PI_4 {
        reduced_sin_cosf(x)
    } else {
        sin_cos_wide(x)
    }
}

#[cold]
#[inline(never)]
fn sin_cos_wide(x: f32) -> (f32, f32) {
    (sinf(x), cosf(x))
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "fma")]
fn sin_cos_fma(x: f32) -> (f32, f32) {
    sin_cos_impl(x)
}
