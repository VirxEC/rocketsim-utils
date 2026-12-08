//! Shared inertia math for the rotation model.
//!
//! `turn_sim` has no rigid body. The Octane body constant below is derived
//! from the 0.4.1 collision setup and mass, in the same operation order:
//!
//! 1. Take the unpadded Octane hitbox `(118.007_38, 84.199_41, 36.159_073)`.
//! 2. Convert each full extent to Bullet units.
//! 3. Apply half of `HITBOX_PADDING_UU` after the half-extent conversion and
//!    keep the unit round trip.
//! 4. Build the BoxShape region: `margin = min(0.1 * min_half, 0.04)` and
//!    `implicit = half - margin`.
//! 5. Box inertia: `mass / 12 * (l.yxx^2 + l.zzy^2)` with
//!    `l = 2 * (implicit + margin)`.
//! 6. Invert each local inertia component.
//!
//! The body mass is 180 Bullet units.

use glam::{Mat3A, Vec3A};

use crate::linear_math::{cross_unfused, world_inverse_inertia};

const OCTANE_MASS: f32 = 180.0;
const HITBOX_PADDING_UU: f32 = 2.5;
const UU_TO_BT: f32 = 1.0 / 50.0;
const BT_TO_UU: f32 = 50.0;
const CONVEX_DISTANCE_MARGIN: f32 = 0.04;

const fn half_extent_bt(unpadded_uu: f32) -> f32 {
    let half_padding_bt = (HITBOX_PADDING_UU * 0.5) / BT_TO_UU;
    let setup_half = (unpadded_uu * UU_TO_BT) * 0.5 + half_padding_bt;
    (setup_half * BT_TO_UU) * UU_TO_BT
}

const fn min3(a: f32, b: f32, c: f32) -> f32 {
    let ab = if a < b { a } else { b };
    if ab < c { ab } else { c }
}

const fn axis_extent(half: f32, margin: f32) -> f32 {
    2.0 * ((half - margin) + margin)
}

const fn octane_local_inertia() -> [f32; 3] {
    let half = [
        half_extent_bt(118.007_38),
        half_extent_bt(84.199_41),
        half_extent_bt(36.159_073),
    ];

    let safe_margin = 0.1 * min3(half[0], half[1], half[2]);
    let margin = if safe_margin < CONVEX_DISTANCE_MARGIN {
        safe_margin
    } else {
        CONVEX_DISTANCE_MARGIN
    };

    // `l` is the full box size. Keep the per-axis add order.
    let lx = axis_extent(half[0], margin);
    let ly = axis_extent(half[1], margin);
    let lz = axis_extent(half[2], margin);

    let scale = OCTANE_MASS / 12.0;
    [
        scale * (ly * ly + lz * lz),
        scale * (lx * lx + lz * lz),
        scale * (lx * lx + ly * ly),
    ]
}

const OCTANE_INV_INERTIA_LOCAL: Vec3A = {
    let inertia = octane_local_inertia();
    Vec3A::new(1.0 / inertia[0], 1.0 / inertia[1], 1.0 / inertia[2])
};

/// Invert a world inverse-inertia tensor whose rows are stored as columns.
///
/// Compute the determinant from the first row. The cofactor and sum order
/// affect the low bits. A zero determinant uses a zero scale.
#[inline]
pub(crate) fn world_inertia_columns(rows: Mat3A) -> Mat3A {
    let a = rows.x_axis;
    let b = rows.y_axis;
    let c = rows.z_axis;

    let cofactors = Mat3A::from_cols(
        cross_unfused(b, c),
        cross_unfused(c, a),
        cross_unfused(a, b),
    );
    let det = a.dot(cofactors.x_axis);
    let scale = if det != 0.0 { 1.0 / det } else { 0.0 };

    cofactors * scale
}

/// Convert each world torque through the Octane world inertia, sum in order,
/// then apply the inverse tensor and the tick duration once.
///
/// Return the angular velocity delta for the tick.
pub(crate) fn apply_world_torques(basis: Mat3A, torques: &[Vec3A], time_step: f32) -> Vec3A {
    let mut torques = torques
        .iter()
        .copied()
        .filter(|&torque| torque != Vec3A::ZERO);
    let Some(first) = torques.next() else {
        return Vec3A::ZERO;
    };
    let inverse_inertia = world_inverse_inertia(basis, OCTANE_INV_INERTIA_LOCAL);
    let inertia = world_inertia_columns(inverse_inertia);
    let sum = torques.fold(inertia * first, |sum, torque| sum + inertia * torque);
    (inverse_inertia * sum) * time_step
}
