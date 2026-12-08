use glam::{Affine3A, Mat3A, Quat, Vec3A};

use crate::bullet::linear_math::{
    bullet_quat_from_basis_columns, cross_unfused, integrate_orientation_from_quat,
    integrate_trans_no_rot, quat_from_basis_columns, world_inverse_inertia,
};

#[derive(Debug, Copy, Clone, PartialEq)]
pub enum Impulse {
    /// (lin_impulse)
    Linear(Vec3A),
    /// (ang_impulse)
    Angular(Vec3A),
}

#[derive(Clone, Copy, Debug)]
pub struct RigidBody {
    world_trans: Affine3A,
    quat_trans: Quat,
    pub inv_inertia_tensor_world: Mat3A,
    pub lin_vel: Vec3A,
    pub ang_vel: Vec3A,
    pub mass: f32,
    pub inv_mass: f32,
    pub inv_inertia_local: Vec3A,

    pub accum_lin_vel: Vec3A,
    pub accum_ang_vel: Vec3A,
}

impl RigidBody {
    pub fn new(translation: Vec3A, local_inertia: Vec3A, mass: f32) -> Self {
        let world_trans = Affine3A {
            matrix3: Mat3A::IDENTITY,
            translation,
        };
        let inv_inertia_local = Vec3A::select(
            local_inertia.cmpeq(Vec3A::ZERO),
            Vec3A::ZERO,
            1.0 / local_inertia,
        );

        let inv_inertia_tensor_world =
            world_inverse_inertia(world_trans.matrix3, inv_inertia_local);

        Self {
            mass,
            world_trans,
            quat_trans: bullet_quat_from_basis_columns(
                Mat3A::IDENTITY.x_axis,
                Mat3A::IDENTITY.y_axis,
                Mat3A::IDENTITY.z_axis,
            ),
            inv_mass: 1.0 / mass,
            inv_inertia_local,
            inv_inertia_tensor_world,
            lin_vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
            accum_lin_vel: Vec3A::ZERO,
            accum_ang_vel: Vec3A::ZERO,
        }
    }

    #[inline]
    pub const fn get_world_trans(&self) -> &Affine3A {
        &self.world_trans
    }

    #[inline]
    pub const fn get_world_rot(&self) -> Quat {
        self.quat_trans
    }

    pub fn update_inertia_tensor(&mut self) {
        self.inv_inertia_tensor_world =
            world_inverse_inertia(self.world_trans.matrix3, self.inv_inertia_local);
    }

    /// Add an impulse of a given type
    ///
    /// `massed`: Scale down by `self.inv_mass`
    ///
    /// `accum`: Accumulate this impulse to be applied while
    /// stepping the simulation (instead of immediately)
    pub fn add_impulse(&mut self, impulse: Impulse, massed: bool, accum: bool) {
        let mut lin_impulse = Vec3A::ZERO;
        let mut ang_impulse = Vec3A::ZERO;

        let massed_scaler = if massed { self.inv_mass } else { 1.0 };
        match impulse {
            Impulse::Linear(v) => {
                lin_impulse = v * massed_scaler;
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

    pub fn integrate_trans(&mut self, tick_time: f32) {
        integrate_trans_no_rot(&mut self.world_trans.translation, self.lin_vel, tick_time);

        let basis = self.world_trans.matrix3;
        let source = quat_from_basis_columns(basis.x_axis, basis.y_axis, basis.z_axis);
        self.quat_trans = integrate_orientation_from_quat(
            &mut self.world_trans.matrix3,
            source,
            self.ang_vel,
            tick_time,
        );

        self.update_inertia_tensor();
    }

    pub fn set_world_trans(&mut self, world_trans: Affine3A) {
        self.quat_trans = bullet_quat_from_basis_columns(
            world_trans.matrix3.x_axis,
            world_trans.matrix3.y_axis,
            world_trans.matrix3.z_axis,
        );
        self.world_trans = world_trans;
    }

    #[inline]
    pub fn set_world_pos(&mut self, pos: Vec3A) {
        self.world_trans.translation = pos;
    }

    #[inline]
    pub fn set_lin_vel(&mut self, lin_vel: Vec3A) {
        self.lin_vel = lin_vel;
    }

    #[inline]
    pub fn set_ang_vel(&mut self, ang_vel: Vec3A) {
        self.ang_vel = ang_vel;
    }

    /// Set the world transform and its matching cached quaternion.
    ///
    /// The caller must supply a quaternion that describes the matrix.
    /// This avoids a matrix conversion when the quaternion is already known.
    pub fn set_world_trans_and_rot(&mut self, world_trans: Affine3A, quat: Quat) {
        self.world_trans = world_trans;
        self.quat_trans = quat;
    }

    pub fn get_vel_in_local_point(&self, rel_pos: Vec3A) -> Vec3A {
        self.lin_vel + cross_unfused(self.ang_vel, rel_pos)
    }

    /// Effective inverse mass along `normal` at `offset`.
    pub fn compute_impulse_denominator_at_offset(&self, offset: Vec3A, normal: Vec3A) -> f32 {
        let torque_axis = cross_unfused(offset, normal);
        // The tensor stores the inverse inertia with the local scale on the
        // right-hand matrix. Use its columns without transposing them. The
        // two products need not agree in the low bits.
        let vec = cross_unfused(self.inv_inertia_tensor_world * torque_axis, offset);

        self.inv_mass + normal.dot(vec)
    }

    pub fn apply_inverse_inertia_world_bt(&self, torque_world_bt: Vec3A) -> Vec3A {
        self.inv_inertia_tensor_world
            .transpose_mul_vec3a(torque_world_bt)
    }

    #[inline]
    pub const fn clear_accum_vels(&mut self) {
        self.accum_lin_vel = Vec3A::ZERO;
        self.accum_ang_vel = Vec3A::ZERO;
    }

    #[inline]
    pub const fn get_up_vector(&self) -> Vec3A {
        self.get_world_trans().matrix3.z_axis
    }

    #[inline]
    pub const fn get_world_pos(&self) -> Vec3A {
        self.get_world_trans().translation
    }
}
