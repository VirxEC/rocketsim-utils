use glam::{Affine3A, Mat3A, Quat, Vec3A};

use crate::bullet::linear_math::{
    bullet_quat_from_basis_columns, cross_unfused, integrate_orientation_from_quat,
    integrate_trans_no_rot, quat_from_basis_columns, world_inverse_inertia,
};

#[derive(Debug, Copy, Clone, PartialEq)]
pub enum Impulse {
    /// (lin_impulse)
    Linear(Vec3A),
    /// (lin_impulse, rel_pos_offset)
    LinearRelPos(Vec3A, Vec3A),
    /// (ang_impulse)
    Angular(Vec3A),
}

#[derive(Clone, Copy)]
pub struct RigidBody {
    pub world_trans: Affine3A,
    pub world_quat: Quat,
    /// Input quaternion for rotation integration. The solver can reuse it
    /// while the basis stays unchanged, even if the angular velocity changes.
    rotation_source: Quat,
    rotation_source_valid: bool,
    pub inv_inertia_tensor_world: Mat3A,
    /// Body basis used to build `inv_inertia_tensor_world`.
    ///
    /// Quantizing the transform does not refresh the inertia tensor, so this
    /// keeps the pre-quantize tick-start basis for row-form reuse.
    inertia_basis: Mat3A,
    pub lin_vel: Vec3A,
    pub ang_vel: Vec3A,
    pub mass: f32,
    pub inv_mass: f32,
    pub inv_inertia_local: Vec3A,
    pub accum_lin_vel: Vec3A,
    pub accum_ang_vel: Vec3A,
}

impl RigidBody {
    pub fn new(mass: f32, local_inertia: Vec3A) -> Self {
        let inv_mass = 1.0 / mass;

        let inv_inertia_local = Vec3A::select(
            local_inertia.cmpeq(Vec3A::ZERO),
            Vec3A::ZERO,
            1.0 / local_inertia,
        );

        let start_world_trans = Affine3A::IDENTITY;
        let inv_inertia_tensor_world =
            world_inverse_inertia(start_world_trans.matrix3, inv_inertia_local);

        Self {
            world_trans: start_world_trans,
            world_quat: bullet_quat_from_basis_columns(
                start_world_trans.matrix3.x_axis,
                start_world_trans.matrix3.y_axis,
                start_world_trans.matrix3.z_axis,
            ),
            rotation_source: Quat::IDENTITY,
            rotation_source_valid: false,
            inv_inertia_tensor_world,
            inertia_basis: start_world_trans.matrix3,
            lin_vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
            mass,
            inv_mass,
            inv_inertia_local,
            accum_lin_vel: Vec3A::ZERO,
            accum_ang_vel: Vec3A::ZERO,
        }
    }

    /// Set the world transform and its quaternion from the basis columns.
    pub fn set_world_trans(&mut self, world_trans: Affine3A) {
        self.world_quat = bullet_quat_from_basis_columns(
            world_trans.matrix3.x_axis,
            world_trans.matrix3.y_axis,
            world_trans.matrix3.z_axis,
        );
        self.world_trans = world_trans;
        self.rotation_source_valid = false;
    }

    /// Set the world transform and its matching cached quaternion.
    pub fn set_world_trans_and_rot(&mut self, world_trans: Affine3A, quat: Quat) {
        self.world_trans = world_trans;
        self.world_quat = quat;
        self.rotation_source_valid = false;
    }

    pub fn update_inertia_tensor(&mut self) {
        self.inertia_basis = self.world_trans.matrix3;
        self.inv_inertia_tensor_world =
            world_inverse_inertia(self.inertia_basis, self.inv_inertia_local);
    }

    /// Add an impulse of a given type
    ///
    /// `massed`: Scale down by `self.inv_mass`
    ///
    /// `accum`: Accumulate this impulse to be applied while
    /// stepping the simulation (instead of immediately)
    #[inline(always)]
    pub fn add_impulse(&mut self, impulse: Impulse, massed: bool, accum: bool) {
        let mut lin_impulse = Vec3A::ZERO;
        let mut ang_impulse = Vec3A::ZERO;

        let massed_scaler = if massed { self.inv_mass } else { 1.0 };
        match impulse {
            Impulse::Linear(v) => {
                lin_impulse = v * massed_scaler;
            }
            Impulse::LinearRelPos(v, rel_pos) => {
                lin_impulse = v * massed_scaler;
                ang_impulse = self.inv_inertia_tensor_world * cross_unfused(rel_pos, v);
                if !massed {
                    ang_impulse *= self.mass; // Have to undo the effects of inv inertia tensor
                }
            }
            Impulse::Angular(av) => {
                ang_impulse = av * massed_scaler;
            }
        };

        if accum {
            self.accum_lin_vel += lin_impulse;
            self.accum_ang_vel += ang_impulse;
        } else {
            self.lin_vel += lin_impulse;
            self.ang_vel += ang_impulse;
        }
    }

    /// Integrate motion without replacing the current transform.
    ///
    /// `time_step` is in seconds. Keep the result matrix and quaternion
    /// together. Converting back from the matrix can discard low bits.
    #[inline]
    pub(crate) fn integrate_motion(
        &mut self,
        lin_vel: Vec3A,
        ang_vel: Vec3A,
        time_step: f32,
    ) -> (Affine3A, Quat) {
        let mut trans = self.world_trans;
        integrate_trans_no_rot(&mut trans.translation, lin_vel, time_step);
        if !self.rotation_source_valid {
            let basis = trans.matrix3;
            self.rotation_source =
                quat_from_basis_columns(basis.x_axis, basis.y_axis, basis.z_axis);
            self.rotation_source_valid = true;
        }

        let quat = integrate_orientation_from_quat(
            &mut trans.matrix3,
            self.rotation_source,
            ang_vel,
            time_step,
        );

        (trans, quat)
    }

    #[inline]
    pub(crate) fn predict_integration_trans_and_rot(&mut self, time_step: f32) -> (Affine3A, Quat) {
        self.integrate_motion(self.lin_vel, self.ang_vel, time_step)
    }

    /// Set the center-of-mass transform and its matching orientation.
    ///
    /// Use this form when the caller already has the exact integrated
    /// quaternion. It keeps the quaternion and the matrix coherent.
    pub(crate) fn set_center_of_mass_trans_and_rot(&mut self, xform: Affine3A, quat: Quat) {
        self.set_world_trans_and_rot(xform, quat);
        self.update_inertia_tensor();
    }

    pub fn get_vel_in_local_point(&self, rel_pos: Vec3A) -> Vec3A {
        self.lin_vel + cross_unfused(self.ang_vel, rel_pos)
    }

    pub const fn clear_accum_vels(&mut self) {
        self.accum_lin_vel = Vec3A::ZERO;
        self.accum_ang_vel = Vec3A::ZERO;
    }

    pub fn limit_vels(&mut self, max_lin_speed: f32, max_ang_speed: f32) {
        if self.lin_vel.length_squared() > max_lin_speed.powi(2) {
            self.lin_vel = self.lin_vel.normalize_or_zero() * max_lin_speed;
        }

        if self.ang_vel.length_squared() > max_ang_speed.powi(2) {
            self.ang_vel = self.ang_vel.normalize_or_zero() * max_ang_speed;
        }
    }
}
