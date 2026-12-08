use glam::{Mat3A, Vec3A};

use crate::{
    ArenaContactTracker,
    bullet::{
        collision::{
            narrowphase::persistent_manifold::PersistentManifold,
            shapes::static_plane_shape::{PlaneContactFrame, StaticPlaneShape},
        },
        dynamics::{rigid_body::RigidBody, sphere_rigid_body::SphereRigidBody},
    },
};

/// Transform the sphere support point into the contact frame.
fn support_in_plane_frame(convex_obj: &SphereRigidBody, frame: PlaneContactFrame) -> Option<Vec3A> {
    // The sphere body has no orientation, so its basis is the identity.
    let basis = Mat3A::IDENTITY;
    let plane_basis = frame.basis;
    let dir_local = basis.transpose_mul_vec3a(-plane_basis.z_axis);

    let sphere = convex_obj.get_collision_shape();
    let dir_len_sq =
        (dir_local.x * dir_local.x + dir_local.y * dir_local.y) + dir_local.z * dir_local.z;
    let dir_unit = if dir_len_sq >= f32::EPSILON * f32::EPSILON {
        dir_local * (1.0 / dir_len_sq.sqrt())
    } else {
        Vec3A::splat(-1.0 / 3.0f32.sqrt())
    };

    let support = dir_unit * sphere.get_radius();

    let into_plane = Mat3A::from_cols(
        plane_basis.transpose_mul_vec3a(basis.x_axis),
        plane_basis.transpose_mul_vec3a(basis.y_axis),
        plane_basis.transpose_mul_vec3a(basis.z_axis),
    );

    // Transform the translations separately to preserve their rounding.
    let offset = plane_basis.transpose_mul_vec3a(convex_obj.get_world_trans())
        + plane_basis.transpose_mul_vec3a(-frame.origin);

    Some(into_plane * support + offset)
}

/// Process a convex-plane pair after the caller applied the AABB gate.
///
/// The caller must test `convex_obj.get_aabb()` against
/// `plane_shape.aabb_cache` first.
pub fn process_collision(
    convex_obj: &SphereRigidBody,
    plane_obj: &RigidBody,
    plane_shape: &StaticPlaneShape,
    contact_added_callback: &mut ArenaContactTracker,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());

    let plane_trans = plane_obj.get_world_trans();

    let threshold = convex_obj
        .get_contact_breaking_threshold()
        .min(plane_obj.get_contact_breaking_threshold());

    let (normal, world, distance) = if let Some(frame) = plane_shape.contact_frame()
        && let Some(in_plane) = support_in_plane_frame(convex_obj, frame)
        && in_plane.z < threshold
    {
        if !plane_shape.contains_contact(in_plane, threshold) {
            return;
        }

        let world = frame.basis * in_plane.with_z(0.0) + frame.origin;
        (frame.basis.z_axis, world, in_plane.z)
    } else {
        let plane_normal = plane_shape.get_plane_normal();

        let convex_trans = convex_obj.get_world_trans();
        let convex_in_plane_trans = convex_trans - plane_trans;

        let vtx = convex_obj.get_collision_shape().get_margin() * -plane_normal;
        let in_plane = convex_in_plane_trans + vtx;
        let distance = plane_normal.dot(in_plane);

        if distance >= threshold || !plane_shape.contains_contact(in_plane, threshold) {
            return;
        }

        let world = (in_plane - distance * plane_normal) + plane_trans;
        (plane_normal, world, distance)
    };

    let mut manifold = PersistentManifold::new(threshold);
    manifold.add_contact_point(
        convex_obj,
        plane_obj,
        normal,
        world,
        distance,
        None,
        contact_added_callback,
    );

    manifold.refresh_contact_points(convex_obj, plane_obj);
    *out = Some(manifold);
}
