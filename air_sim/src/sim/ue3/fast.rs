//! Default UE3 helper backend.
//!
//! This backend uses `glam` and platform math. It returns geometric results.
//! The forward axis is `+X`, the right axis is `+Y`, and the up axis is `+Z`.

use glam::{Mat3A, Quat, Vec3A};

/// Return the forward, right, and up columns of a unit quaternion.
///
/// The columns are the rotated `+X`, `+Y`, and `+Z` axes, in that order.
#[inline]
#[must_use]
pub(crate) fn quat_axes(q: Quat) -> (Vec3A, Vec3A, Vec3A) {
    let m = Mat3A::from_quat(q);
    (m.x_axis, m.y_axis, m.z_axis)
}

/// Rotate `v` by the unit quaternion `q`.
#[inline]
#[must_use]
pub(crate) fn quat_rotate(q: Quat, v: Vec3A) -> Vec3A {
    q * v
}

/// Horizontal dodge direction from a forward vector.
///
/// Clear the `z` component and normalize the result. Use platform `atan2` on
/// the original components when the horizontal part is zero.
#[inline]
#[must_use]
pub(crate) fn dodge_direction(forward: Vec3A) -> Vec3A {
    let horizontal = Vec3A::new(forward.x, forward.y, 0.0).normalize_or_zero();
    if horizontal == Vec3A::ZERO {
        let (sin, cos) = forward.y.atan2(forward.x).sin_cos();
        return Vec3A::new(cos, sin, 0.0);
    }
    horizontal
}
