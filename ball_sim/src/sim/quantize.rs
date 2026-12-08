use glam::Vec3A;

use crate::{
    bullet::dynamics::sphere_rigid_body::SphereRigidBody,
    sim::consts::{BT_TO_UU, UU_TO_BT, quantize},
};

#[derive(Clone, Copy)]
enum VecQuantizeMode {
    Position,
    Velocity,
}

/// UE3-networking-style quantization of vectors.
#[must_use]
fn quantize_vec_ue3(vec: Vec3A, scale: f32, quantize_mode: VecQuantizeMode) -> Vec3A {
    match quantize_mode {
        VecQuantizeMode::Position => (vec * scale + 0.5).floor() * (1.0 / scale),
        VecQuantizeMode::Velocity => {
            let inv_scale = 1.0 / scale;
            let scaled = vec * scale;

            let rounded = truncate_scaled_velocity(scaled, inv_scale);

            const OFFSET_CORRECT_FRAC: f32 = 0.1;
            let offset_mag = OFFSET_CORRECT_FRAC * inv_scale;
            let offset = Vec3A::splat(offset_mag).copysign(rounded);
            rounded + Vec3A::select(rounded.cmpeq(Vec3A::ZERO), Vec3A::ZERO, offset)
        }
    }
}

/// Truncates each scaled velocity component to `i32` and multiplies it by
/// `inv_scale`.
///
/// The vector path applies to values with a magnitude below `2^31`. In that
/// range, truncation and the saturating `as i32` cast give the same integer.
/// The scalar path keeps the saturating cast for extreme values, NaN, and
/// infinities.
#[inline]
#[must_use]
fn truncate_scaled_velocity(scaled: Vec3A, inv_scale: f32) -> Vec3A {
    const INT_LIMIT: Vec3A = Vec3A::splat(2_147_483_648.0);

    if scaled.abs().cmplt(INT_LIMIT).all() {
        scaled.trunc() * inv_scale
    } else {
        let values = scaled.to_array();

        Vec3A::new(
            (values[0] as i32 as f32) * inv_scale,
            (values[1] as i32 as f32) * inv_scale,
            (values[2] as i32 as f32) * inv_scale,
        )
    }
}

/// Snap a position in Unreal units to the tick-start grid.
#[inline]
pub(crate) fn position_uu(pos: Vec3A) -> Vec3A {
    quantize_vec_ue3(pos, quantize::POS_SCALE, VecQuantizeMode::Position)
}

/// Snap a velocity in Unreal units to the tick-start grid.
#[inline]
pub(crate) fn velocity_uu(vel: Vec3A) -> Vec3A {
    quantize_vec_ue3(vel, quantize::VEL_SCALE, VecQuantizeMode::Velocity)
}

/// Quantize position, linear velocity, and angular velocity.
///
/// The sphere body has no orientation to quantize.
pub fn quantize(body: &mut SphereRigidBody) {
    let new_pos = position_uu(body.get_world_trans() * BT_TO_UU) * UU_TO_BT;
    let new_vel = velocity_uu(body.lin_vel * BT_TO_UU) * UU_TO_BT;
    let new_ang_vel = quantize_vec_ue3(
        body.ang_vel,
        quantize::ANG_VEL_SCALE,
        VecQuantizeMode::Velocity,
    );

    body.set_world_trans(new_pos);
    body.set_lin_vel(new_vel);
    body.set_ang_vel(new_ang_vel);
}
