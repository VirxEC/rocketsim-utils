use std::f32::consts::FRAC_PI_4;

use glam::{IVec3, Mat3A, Quat, Vec3A};

use crate::{
    car_controls::CarControls,
    consts::{car, quantize},
};

pub mod car_controls;
pub mod consts;

/// Asymmetric 8-bit input quantization: negatives scale by 128, positives by 127.
fn quantize_air_inputs(ctrls: Vec3A) -> Vec3A {
    const UPPER_BOUND: Vec3A = Vec3A::splat(128.0);
    const LOWER_BOUND: Vec3A = Vec3A::splat(127.0);

    let clamped = ctrls.clamp(Vec3A::NEG_ONE, Vec3A::ONE);
    let scale = Vec3A::select(clamped.cmplt(Vec3A::ZERO), UPPER_BOUND, LOWER_BOUND);
    let biased = clamped * scale + UPPER_BOUND;
    let w = biased + biased + Vec3A::splat(0.5);
    let byte = ((w.round().as_ivec3() >> 1i32) & IVec3::splat(0xFF)).as_vec3a();
    let s = byte - UPPER_BOUND;

    Vec3A::select(
        s.cmplt(Vec3A::ZERO),
        s * (1.0 / UPPER_BOUND),
        s / LOWER_BOUND,
    )
}

/// An extension of `Vec3A::signum` that keeps zero-components as zero (regardless of sign bit).
#[must_use]
fn vec3a_sign_3(v: Vec3A) -> Vec3A {
    let signum = v.signum();
    Vec3A::select(v.cmpeq(Vec3A::ZERO), Vec3A::ZERO, signum)
}

/// UE3-networking-style quantization of angular velocity.
#[must_use]
fn quantize_ang_vel(vec: Vec3A) -> Vec3A {
    let scale = quantize::ANG_VEL_SCALE;
    let inv_scale = 1.0 / scale;
    let truncated = (vec * scale).trunc();
    let rounded = truncated * inv_scale + Vec3A::ZERO;

    const OFFSET_CORRECT_FRAC: f32 = 0.1;
    let offset_mag = OFFSET_CORRECT_FRAC * inv_scale;

    rounded + (vec3a_sign_3(truncated) * offset_mag)
}

fn game_quat_normalize_scalar(q: Quat, min_len_sq: f32) -> Quat {
    let len_sq = ((q.x * q.x + q.y * q.y) + q.z * q.z) + q.w * q.w;
    if len_sq.partial_cmp(&min_len_sq) != Some(std::cmp::Ordering::Greater) {
        return Quat::IDENTITY;
    }
    let s = 1.0 / len_sq.sqrt();
    Quat::from_xyzw(q.x * s, q.y * s, q.z * s, q.w * s)
}

fn game_quat_quantize_component(c: f32) -> f32 {
    const MAX: i32 = (1 << 18) - 1;
    let max_f = MAX as f32;
    let mut v = ((c * std::f32::consts::SQRT_2) * 0.5 + 0.5) * max_f;
    v = (v + v) + 0.5;
    let k = ((v.round_ties_even() as i32) >> 1).clamp(0, MAX);
    let r = k as f32 / max_f - 0.5;
    (r + r) * 0.707_106_77
}

fn game_rb_state_quantize_quat(q_in: Quat) -> Quat {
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

#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub rot: Quat,
    pub ang_vel: Vec3A,
}

impl Car {
    #[inline]
    #[must_use]
    pub fn rot_mat(&self) -> Mat3A {
        Mat3A::from_quat(self.rot)
    }

    fn clamp_ang_vel(mut ang_vel: Vec3A) -> Vec3A {
        let ang_vel_len_sq = ang_vel.length_squared();
        if ang_vel_len_sq > car::MAX_ANG_SPEED * car::MAX_ANG_SPEED {
            ang_vel = ang_vel / ang_vel_len_sq.sqrt() * car::MAX_ANG_SPEED;
        }
        ang_vel
    }

    pub fn step_turn(&mut self, ctrls: CarControls, dt: f32) {
        const REMAP_BASIS: Quat = Quat::from_array([0.5, -0.5, -0.5, 0.5]);

        self.ang_vel = quantize_ang_vel(Self::clamp_ang_vel(self.ang_vel));

        let direction = self.rot * REMAP_BASIS;
        let ctrls = quantize_air_inputs(Vec3A::new(ctrls.pitch, ctrls.yaw, ctrls.roll));

        let pyr_torque_factor = ctrls * car::air_control::TORQUE;
        let torque = direction * pyr_torque_factor;

        let ctrl_damp_factor = 1.0 - ctrls.with_z(0.0).abs();
        let damp_pyr =
            direction.inverse() * self.ang_vel * car::air_control::DAMPING * ctrl_damp_factor;

        let damping = direction * damp_pyr;
        let total_torque = (torque - damping) * car::air_control::TORQUE_APPLY_SCALE;
        self.ang_vel += total_torque * dt;

        let start_rot = game_rb_state_quantize_quat(self.rot);
        self.rot = Self::integrate_transform(start_rot, self.ang_vel, dt);

        self.ang_vel = Self::clamp_ang_vel(self.ang_vel);
    }

    #[must_use]
    pub fn integrate_transform(rot: Quat, ang_vel: Vec3A, dt: f32) -> Quat {
        const ANGULAR_MOTION_THRESHOLD: f32 = FRAC_PI_4;

        let angle = ang_vel.length().min(ANGULAR_MOTION_THRESHOLD / dt);

        let half_angle_dt = 0.5 * angle * dt;
        let axis = ang_vel
            * if angle < 0.001 {
                0.5 * dt - dt * dt * dt * 0.020_833_334 * angle * angle
            } else {
                half_angle_dt.sin() / angle
            };

        let dorn = Quat::from_vec4(axis.extend(half_angle_dt.cos()));
        (dorn * rot).normalize()
    }
}

#[cfg(test)]
mod tests {
    use rand::{RngExt, SeedableRng, rngs::SmallRng};

    use super::*;

    /// RocketSim's scalar air-control quantization, per axis.
    fn quantize_air_input(x: f32) -> f32 {
        let clamped = x.clamp(-1.0, 1.0);
        let y = if clamped < 0.0 {
            (clamped * 128.0).max(-128.0)
        } else {
            (clamped * 127.0).min(127.0)
        };
        let w = ((y + 128.0) + (y + 128.0)) + 0.5;
        let eax = w.round_ties_even() as i32;
        let byte = ((eax >> 1) & 0xFF) as u8;
        let s = (byte as f32) - 128.0;
        if byte < 0x80 {
            s * (1.0 / 128.0)
        } else {
            s / 127.0
        }
    }

    #[track_caller]
    fn assert_matches_scalar(ctrls: Vec3A) {
        let want = quantize_air_inputs(ctrls).to_array();
        for (axis, (&got, &input)) in want.iter().zip(ctrls.to_array().iter()).enumerate() {
            let expected = quantize_air_input(input);
            assert_eq!(
                got.to_bits(),
                expected.to_bits(),
                "axis {axis}: input {input} gave {got}, RocketSim gives {expected}"
            );
        }
    }

    #[test]
    fn quantize_matches_rocketsim_on_the_full_input_range() {
        // Every representable output boundary, plus the out-of-range inputs the
        // clamp has to absorb.
        for step in 1..=1024 {
            for input in [-1.5, -1.0, 1.0, 1.5] {
                assert_matches_scalar(Vec3A::splat(input * step as f32 / 1024.0));
            }
        }
        assert_matches_scalar(Vec3A::ZERO);
        assert_matches_scalar(Vec3A::new(-1.0, 0.0, 1.0));
        assert_matches_scalar(Vec3A::splat(f32::MIN));
        assert_matches_scalar(Vec3A::splat(f32::MAX));
        assert_matches_scalar(Vec3A::splat(-0.0));
    }

    #[test]
    fn quantize_matches_rocketsim_on_unaligned_inputs() {
        let mut rng = SmallRng::seed_from_u64(0x51A7);
        for i in 0..100_000 {
            // Uniform over the whole f32 range hits the clamp on almost every
            // draw, so weight most of them into [-1.05, 1.05] where all 256
            // output levels and every tie live. NaN and the infinities are the
            // one case `to_bits` can't compare, and the clamp folds them into a
            // unit input anyway, so keep them out of the comparison.
            let inputs = [(); 3].map(|_| {
                if i % 16 == 0 {
                    raw_or_clamped(&mut rng)
                } else {
                    rng.random_range(-1.05..=1.05)
                }
            });
            assert_matches_scalar(Vec3A::from_array(inputs));
        }
    }

    /// A raw `f32` draw, with the non-finite cases replaced by their clamped
    /// equivalents so the results stay comparable bit for bit.
    fn raw_or_clamped(rng: &mut SmallRng) -> f32 {
        let x: f32 = rng.random();
        if x.is_finite() { x } else { x.clamp(-1.0, 1.0) }
    }
}
