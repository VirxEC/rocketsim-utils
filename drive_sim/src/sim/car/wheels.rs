//! Wheel drive inputs, sticky force, and suspension mass distribution.

use glam::{Quat, Vec3A};

use super::{
    base::Car,
    car_controls::{quantize_axis_input, quantize_axis_inputs},
};
use crate::{
    bullet::{
        dynamics::rigid_body::{Impulse, RigidBody},
        linear_math::QuatExt,
    },
    consts::{
        UU_TO_BT,
        car::{self as car_consts, drive as drive_consts},
        curves,
    },
    shared::LinearPieceCurve,
};

/// Drive-torque curve indexed by signed forward speed in Unreal units per second.
///
/// Keep the negative-speed segments. Evaluating the positive-speed segments
/// at an absolute speed can change the last output bit.
const DRIVE_SPEED_TORQUE_FACTOR: LinearPieceCurve<5> = LinearPieceCurve::new([
    (-1410.0, 0.0),
    (-1400.0, 0.1),
    (0.0, 1.0),
    (1400.0, 0.1),
    (1410.0, 0.0),
]);

impl Car {
    /// Keep the target's `f32` operation order to preserve rounding.
    /// Only negative axle distances use the equal split.
    /// Zero and NaN use the normal path.
    pub(super) fn suspension_strengths(inv_mass: f32, front_x_bt: f32, rear_x_bt: f32) -> [f32; 4] {
        let mass = 1.0 / inv_mass;
        let front_dist = front_x_bt;
        let rear_dist = -rear_x_bt;
        if front_dist < 0.0 || rear_dist < 0.0 {
            let half = mass * 0.5;
            let quarter = half * 0.5;
            [quarter, quarter, quarter, quarter]
        } else {
            let total = rear_dist + front_dist;
            let front_frac = front_dist / total;
            let front_axle = front_frac * mass;
            let rear_axle = mass - front_axle;
            let front_wheel = rear_axle * 0.5;
            let rear_wheel = front_axle * 0.5;
            [front_wheel, front_wheel, rear_wheel, rear_wheel]
        }
    }

    /// Quantize the wheel throttle and steer.
    ///
    /// The scalar form is cheaper and matches the vector form for finite
    /// inputs. NaN handling can differ between the forms and targets. Keep
    /// the original vector result for a NaN axis.
    #[inline]
    fn quantize_wheel_inputs(raw_throttle: f32, raw_steer: f32, quant_throttle: f32) -> (f32, f32) {
        if raw_throttle.is_nan() || raw_steer.is_nan() {
            let [throttle, steer, _] =
                quantize_axis_inputs(Vec3A::new(raw_throttle, raw_steer, 0.0)).to_array();
            (throttle, steer)
        } else {
            (quant_throttle, quantize_axis_input(raw_steer))
        }
    }

    pub(super) fn update_wheels(
        &mut self,
        rb: &mut RigidBody,
        gravity: Vec3A,
        forward_speed_uu: f32,
        quant_throttle: f32,
        tick_time: f32,
    ) {
        let handbrake_delta = if self.state.controls.handbrake {
            drive_consts::POWERSLIDE_RISE_RATE
        } else {
            -drive_consts::POWERSLIDE_FALL_RATE
        } * tick_time;
        self.state.handbrake_val = (self.state.handbrake_val + handbrake_delta).clamp(0.0, 1.0);

        let mut real_brake = 0.0;
        let raw_throttle = self.state.controls.throttle;
        let (proc_throttle, proc_steer) =
            Self::quantize_wheel_inputs(raw_throttle, self.state.controls.steer, quant_throttle);

        let real_throttle = proc_throttle;

        let abs_forward_speed_uu = forward_speed_uu.abs();
        let mut engine_throttle = real_throttle;
        if !self.state.controls.handbrake {
            if real_throttle.abs() > drive_consts::THROTTLE_DEADZONE {
                if abs_forward_speed_uu > drive_consts::STOPPING_FORWARD_VEL
                    && real_throttle.signum() != forward_speed_uu.signum()
                {
                    real_brake = 1.0;

                    if abs_forward_speed_uu > drive_consts::BRAKING_NO_THROTTLE_SPEED_THRESH {
                        engine_throttle = 0.0;
                    }
                }
            } else {
                engine_throttle = 0.0;
                real_brake = if abs_forward_speed_uu < drive_consts::STOPPING_FORWARD_VEL {
                    1.0
                } else {
                    drive_consts::COASTING_BRAKE_FACTOR
                };
            }
        }

        const ENGINE_FORCE_UU: f32 = 288_000.0;
        const BRAKE_FORCE_UU: f32 = 10_500.0;
        let drive_speed_scale = if engine_throttle != 0.0 {
            DRIVE_SPEED_TORQUE_FACTOR.get_output(forward_speed_uu)
        } else {
            1.0
        };

        let drive_engine_force =
            ((drive_speed_scale * (engine_throttle * ENGINE_FORCE_UU)) * 0.25) * UU_TO_BT;
        let drive_brake_force = ((real_brake * BRAKE_FORCE_UU) * 0.25) * UU_TO_BT;
        self.bullet_vehicle.engine_force = drive_engine_force;
        self.bullet_vehicle.brake = drive_brake_force;

        let mut steer_angle = curves::STEER_ANGLE_FROM_SPEED.get_output(abs_forward_speed_uu);
        if self.state.handbrake_val != 0.0 {
            steer_angle += (curves::POWERSLIDE_STEER_ANGLE_FROM_SPEED
                .get_output(abs_forward_speed_uu)
                - steer_angle)
                * self.state.handbrake_val;
        }

        steer_angle *= proc_steer;
        let steering_orn =
            Quat::from_axis_angle_simd(rb.get_world_trans().matrix3.z_axis, steer_angle);
        self.bullet_vehicle.steering_orn[0] = steering_orn;
        self.bullet_vehicle.steering_orn[1] = steering_orn;

        // fresh raycast contact must not produce sticky force within its own tick
        if self.sticky_gate_prev {
            const UPWARDS_DIR: Vec3A = Vec3A::Z;

            // Sticky keeps the quantized throttle gate. The target folds
            // the full-stick amount into one expression.
            let full_stick = proc_throttle != 0.0
                || abs_forward_speed_uu > car_consts::drive::STOPPING_FORWARD_VEL;
            let sticky_base = 0.5;
            let sticky_full = sticky_base + 1.0;
            let sticky_target = if full_stick { sticky_full } else { sticky_base };
            let sticky_force_scale =
                UPWARDS_DIR.z.abs() * (sticky_base - sticky_target) + sticky_target;

            rb.add_impulse(
                Impulse::Linear(UPWARDS_DIR * sticky_force_scale * -gravity.z.abs() * tick_time),
                false,
                true,
            );
        }
    }
}
