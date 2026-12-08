use glam::Vec3A;

use super::rigid_body::RigidBody;

#[derive(Clone, Copy, Debug)]
pub struct DiscreteDynamicsWorld {
    pub collision_obj: RigidBody,
}

impl DiscreteDynamicsWorld {
    /// Apply the accumulated external impulses, then integrate one tick.
    ///
    /// Cars include gravity in their central force sum, so no separate
    /// gravity term is added here.
    pub fn step_simulation(&mut self, tick_time: f32) {
        let rb = &mut self.collision_obj;
        rb.lin_vel = (rb.lin_vel + Vec3A::ZERO) + rb.accum_lin_vel;
        rb.ang_vel = (rb.ang_vel + Vec3A::ZERO) + rb.accum_ang_vel;
        rb.integrate_trans(tick_time);
    }

    pub fn clear_accum_forces(&mut self) {
        self.collision_obj.clear_accum_vels();
    }
}
