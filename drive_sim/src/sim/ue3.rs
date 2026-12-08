//! Engine quaternion helpers.
//!
//! The forward axis is `+X`, the right axis is `+Y`, and the up axis is
//! `+Z`. Directions are unitless.

use glam::{Quat, Vec3A};

/// Rotate `v` by the unit quaternion `q` without fusing arithmetic.
#[inline]
#[must_use]
pub(crate) fn quat_rotate(q: Quat, v: Vec3A) -> Vec3A {
    let qq = (q.y * q.y + q.x * q.x) + q.z * q.z;
    let d = q.w * q.w - qq;
    let w2 = q.w + q.w;
    let dot = (v.x * q.x + v.y * q.y) + v.z * q.z;
    let t = dot + dot;
    let cx = v.z * q.y - v.y * q.z;
    let cy = v.x * q.z - v.z * q.x;
    let cz = v.y * q.x - v.x * q.y;
    (Vec3A::new(cx, cy, cz) * w2 + d * v) + t * Vec3A::new(q.x, q.y, q.z)
}
