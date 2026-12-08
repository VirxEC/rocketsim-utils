use glam::Vec3A;

use crate::bullet::dynamics::rigid_body::RigidBody;

/// Wheel pushback for a hit on a static world body.
///
/// The static body has zero velocity, zero inverse mass, and zero inverse
/// inertia. Its two denominator terms are zero. Keep the adds so the
/// arithmetic matches the general solver path.
#[allow(clippy::too_many_arguments)]
pub fn resolve_single_collision_static(
    body1: &RigidBody,
    rel_pos1: Vec3A,
    vel1: Vec3A,
    contact_normal: Vec3A,
    time_step: f32,
    distance: f32,
) -> f32 {
    let vel = vel1 - Vec3A::ZERO;
    let rel_vel = contact_normal.dot(vel);

    const WHEEL_PUSHBACK_ERP: f32 = 0.1;
    let positional_error = WHEEL_PUSHBACK_ERP * -distance / time_step;
    let vel_error = -rel_vel;

    let denom0 = body1.compute_impulse_denominator_at_offset(rel_pos1, contact_normal);
    let denom1 = 0.0;
    let jac_diag_ab_inv = 1.0 / (denom0 + denom1);

    let penetration_impulse = positional_error * jac_diag_ab_inv;
    let vel_impulse = vel_error * jac_diag_ab_inv;

    let normal_impulse = penetration_impulse + vel_impulse;
    normal_impulse.max(0.0)
}

/// Lateral friction impulse for a body at a known contact offset.
///
/// `rel_pos` is the contact point minus the body translation. `normal` is the
/// axle direction.
pub fn resolve_single_bilateral_fake_ground_at_offset(
    body1: &RigidBody,
    rel_pos: Vec3A,
    normal: Vec3A,
) -> f32 {
    const CONTACT_DAMPING: f32 = -0.2;

    let lin = body1.lin_vel;
    let ang = body1.ang_vel;

    // Keep the cross products unfused even on FMA targets.
    let ang_cross_rel = Vec3A::new(
        ang.y * rel_pos.z - ang.z * rel_pos.y,
        ang.z * rel_pos.x - ang.x * rel_pos.z,
        ang.x * rel_pos.y - ang.y * rel_pos.x,
    );

    let rel_cross_normal = Vec3A::new(
        rel_pos.y * normal.z - rel_pos.z * normal.y,
        rel_pos.z * normal.x - rel_pos.x * normal.z,
        rel_pos.x * normal.y - rel_pos.y * normal.x,
    );

    let vel = lin + ang_cross_rel;

    let aj = body1
        .get_world_trans()
        .matrix3
        .transpose_mul_vec3a(rel_cross_normal);
    let weighted = (body1.inv_inertia_local * aj) * aj;
    let a_diag = body1.inv_mass + ((weighted.x + weighted.y) + weighted.z);

    let out_rel_vel = normal.dot(vel);

    (CONTACT_DAMPING * out_rel_vel) * (1.0 / a_diag)
}
