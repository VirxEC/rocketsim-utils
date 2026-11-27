//! Engine rotator conversions and quaternion helpers.
//!
//! This backend uses `glam` and platform math. It returns geometric results.
//! The forward axis is `+X`, the right axis is `+Y`, and the up axis is `+Z`.

use glam::{Quat, Vec3A};

/// Rotate `v` by the unit quaternion `q`.
#[inline]
#[must_use]
pub(crate) fn quat_rotate(q: Quat, v: Vec3A) -> Vec3A {
    q * v
}
