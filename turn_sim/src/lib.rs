use glam::{Mat3A, Quat, Vec3A};

use crate::{
    car::{
        air_control::{self, BodyAxes},
        apply_world_torques,
    },
    car_controls::{CarControls, quantize_air_inputs},
    consts::car as car_consts,
    game_rotation::{basis_columns_from_quat, quat_from_basis_columns},
    quantize::{limit_length, quantize_ang_vel, tick_start_quat},
    ue3::quat_axes,
};

mod car;
pub mod car_controls;
pub mod consts;
mod game_rotation;
mod linear_math;
mod quantize;
mod shared;
#[allow(dead_code)]
mod ue3;

#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub rot: Quat,
    pub ang_vel: Vec3A,
}

impl Car {
    #[inline]
    #[must_use]
    pub fn rot_mat(&self) -> Mat3A {
        basis_columns_from_quat(self.rot)
    }

    fn clamp_ang_vel(ang_vel: Vec3A) -> Vec3A {
        limit_length(ang_vel, car_consts::MAX_ANG_SPEED)
    }

    pub fn step_turn(&mut self, ctrls: CarControls, dt: f32) {
        // The stored quaternion maps to the current body basis. The tick
        // start quantizes a quaternion from that basis, exactly as
        // `quantize_motion` does for a car body.
        let inertia_basis = basis_columns_from_quat(self.rot);
        let start_rot = tick_start_quat(inertia_basis);

        let quant_ang_vel = quantize_ang_vel(Self::clamp_ang_vel(self.ang_vel));
        // Reprojection after the tick-start quantization.
        let body_ang_vel = Self::clamp_ang_vel(quant_ang_vel);

        // The target uses `ue3::quat_axes` of the tick-start quaternion for
        // the air-control axes.
        let (forward_dir, right_dir, up_dir) = quat_axes(start_rot);
        let axes = BodyAxes {
            forward: forward_dir,
            right: right_dir,
            up: up_dir,
        };

        let ctrls = quantize_air_inputs(Vec3A::new(ctrls.pitch, ctrls.yaw, ctrls.roll));

        // `turn_sim` has no flip state, so the pitch lock is never active.
        let [control, damping] = air_control::torques(axes, quant_ang_vel, ctrls, 1.0);
        let angular_delta = apply_world_torques(inertia_basis, &[control, damping], dt);

        self.ang_vel = (body_ang_vel + Vec3A::ZERO) + angular_delta;

        // The body basis after quantization comes from the quantized
        // quaternion, not from the previous basis.
        let mut tick_basis = basis_columns_from_quat(start_rot);
        let source =
            quat_from_basis_columns(tick_basis.x_axis, tick_basis.y_axis, tick_basis.z_axis);
        self.rot = crate::game_rotation::integrate_orientation_from_quat(
            &mut tick_basis,
            source,
            self.ang_vel,
            dt,
        );
    }

    #[must_use]
    pub fn integrate_transform(rot: Quat, ang_vel: Vec3A, dt: f32) -> Quat {
        let mut basis = basis_columns_from_quat(rot);
        let source = quat_from_basis_columns(basis.x_axis, basis.y_axis, basis.z_axis);
        crate::game_rotation::integrate_orientation_from_quat(&mut basis, source, ang_vel, dt)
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
