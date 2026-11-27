//! Engine rotator conversions and quaternion helpers.
//!
//! This backend uses `glam` and platform math. It returns geometric results.
//! The forward axis is `+X`, the right axis is `+Y`, and the up axis is `+Z`.

mod fast;

pub(crate) use fast::{dodge_direction, quat_axes, quat_rotate};
