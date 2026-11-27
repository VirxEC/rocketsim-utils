//! Physics quantization for the pure-rotation model.

use glam::{Quat, Vec3A};

use crate::{consts::quantize, game_rotation::game_quat_normalize_scalar, shared::round_ties_even};

/// An extension of `Vec3A::signum` that keeps zero-components as zero (regardless of sign bit).
#[must_use]
fn vec3a_sign_3(v: Vec3A) -> Vec3A {
    let signum = v.signum();
    Vec3A::select(v.cmpeq(Vec3A::ZERO), Vec3A::ZERO, signum)
}

/// UE3-networking-style quantization of angular velocity.
#[must_use]
pub(crate) fn quantize_ang_vel(vec: Vec3A) -> Vec3A {
    let scale = quantize::ANG_VEL_SCALE;
    let inv_scale = 1.0 / scale;
    let truncated = (vec * scale).trunc();
    let rounded = truncated * inv_scale + Vec3A::ZERO;

    const OFFSET_CORRECT_FRAC: f32 = 0.1;
    let offset_mag = OFFSET_CORRECT_FRAC * inv_scale;

    rounded + (vec3a_sign_3(truncated) * offset_mag)
}

fn game_quat_quantize_component(c: f32) -> f32 {
    const MAX: i32 = (1 << 18) - 1;
    let max_f = MAX as f32;
    let mut v = ((c * std::f32::consts::SQRT_2) * 0.5 + 0.5) * max_f;
    v = (v + v) + 0.5;
    let k = ((round_ties_even(v) as i32) >> 1).clamp(0, MAX);
    let r = k as f32 / max_f - 0.5;
    (r + r) * 0.707_106_77
}

#[must_use]
pub(crate) fn game_rb_state_quantize_quat(q_in: Quat) -> Quat {
    let q = game_quat_normalize_scalar(q_in, 1e-8);
    let c = [q.x, q.y, q.z, q.w];
    let a = [c[0].abs(), c[1].abs(), c[2].abs(), c[3].abs()];
    let i01 = if a[0] < a[1] { 1 } else { 0 };
    let i23 = if a[2] < a[3] { 3 } else { 2 };
    let big = if a[i01] >= a[i23] { i01 } else { i23 };
    let sign = if c[big] < 0.0 { -1.0 } else { 1.0 };
    let mut d = [0.0; 3];
    let mut n = 0;
    for (i, &value) in c.iter().enumerate() {
        if i != big {
            d[n] = game_quat_quantize_component(value * sign);
            n += 1;
        }
    }
    let rest = ((1.0 - d[0] * d[0]) - d[1] * d[1]) - d[2] * d[2];
    debug_assert!(
        rest >= 0.0,
        "largest-component decode must have non-negative rest, got {rest}"
    );
    let dropped = rest.sqrt();
    let mut o = [0.0; 4];
    n = 0;
    for (i, slot) in o.iter_mut().enumerate() {
        *slot = if i == big {
            dropped
        } else {
            let value = d[n];
            n += 1;
            value
        };
    }
    game_quat_normalize_scalar(Quat::from_xyzw(o[0], o[1], o[2], o[3]), 1e-8)
}
