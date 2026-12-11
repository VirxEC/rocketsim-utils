use glam::{Vec2, Vec3A};

use crate::{
    BallState, GameMode, MutatorConfig,
    bullet::{
        collision::shapes::sphere_shape::SphereShape,
        dynamics::sphere_rigid_body::{Impulse, SphereRigidBody, SphereRigidBodyConstructionInfo},
        linear_math::angle::Angle,
    },
    consts::{BT_TO_UU, UU_TO_BT, dropshot, heatseeker, uu_to_bt_round_trip_vec},
    shared::math::powf,
    sim::{
        consts,
        quantize::{position_uu, velocity_uu},
    },
};

#[derive(Clone, Copy, Debug)]
pub struct Ball {
    pub state: BallState,
    pub ground_stick_applied: bool,
}

impl Ball {
    fn make_ball_collision_shape(
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
    ) -> (SphereShape, Vec3A) {
        if game_mode == GameMode::Snowday {
            todo!()
        } else {
            let shape = SphereShape::new(mutator_config.ball_radius * UU_TO_BT);
            let local_inertia = shape.calculate_local_inertia(mutator_config.ball_mass);

            (shape, local_inertia)
        }
    }

    pub fn new(game_mode: GameMode, mutator_config: &MutatorConfig) -> (Self, SphereRigidBody) {
        // This crate assumes the ball is always active. It does not model the
        // upstream ball sleeping state. A sleeping ball has zero velocity and
        // does not move. If the ball is asleep, do not step the arena.
        let (collision_shape, local_inertia) =
            Self::make_ball_collision_shape(game_mode, mutator_config);

        let mut info =
            SphereRigidBodyConstructionInfo::new(mutator_config.ball_mass, collision_shape);
        info.start_world_trans.z = consts::ball::REST_Z * UU_TO_BT;
        info.local_inertia = local_inertia;
        info.linear_damping = mutator_config.ball_drag;

        let coefs = if game_mode == GameMode::Snowday {
            consts::snowday::PUCK_COEFS
        } else {
            consts::ball::COEFS
        };
        info.friction = coefs.friction;
        info.restitution = coefs.restitution;

        (
            Self {
                state: BallState::DEFAULT,
                ground_stick_applied: false,
            },
            SphereRigidBody::new(info),
        )
    }

    pub fn set_state(&mut self, rb: &mut SphereRigidBody, state: BallState) {
        self.state = state;

        // Report the uu value that maps back to the stored BT value, as the
        // per-tick update does. This keeps an imported state stable.
        let pos_bt = uu_to_bt_round_trip_vec(self.state.phys.pos);
        let vel_bt = uu_to_bt_round_trip_vec(self.state.phys.vel);
        self.state.phys.pos = pos_bt * BT_TO_UU;
        self.state.phys.vel = vel_bt * BT_TO_UU;

        rb.set_world_trans(pos_bt);
        rb.interp_world_trans = rb.get_world_trans();

        rb.set_lin_vel(vel_bt);
        rb.set_ang_vel(self.state.phys.ang_vel);
        rb.clear_accum_vels();
    }

    pub(crate) fn pre_tick_update(&mut self, rb: &mut SphereRigidBody, game_mode: GameMode) {
        match game_mode {
            GameMode::Heatseeker => {
                if self.state.hs_info.y_target_dir == 0 {
                    return;
                }

                // A wheel can push the ball after the tick-start snap.
                // Use the pushed velocity without snapping it again.
                let body_vel = rb.lin_vel * BT_TO_UU;
                let ball_vel = if body_vel == self.state.phys.vel {
                    velocity_uu(body_vel)
                } else {
                    body_vel
                };
                let ball_pos = position_uu(self.state.phys.pos);
                let vel_angle = Angle::from(ball_vel);

                // Determine angle to goal
                let goal_target_pos = Vec3A::new(
                    0.0,
                    heatseeker::TARGET_Y * f32::from(self.state.hs_info.y_target_dir),
                    heatseeker::TARGET_Z,
                );
                let angle_to_goal = Angle::from(goal_target_pos - ball_pos);

                // Find difference between target angle and current angle
                let mut delta_angle = angle_to_goal - vel_angle;
                delta_angle.normalize_fix();

                // Determine speed ratio
                let cur_speed = ball_vel.length();
                let speed_ratio = cur_speed / heatseeker::MAX_SPEED;

                let mut new_angle = vel_angle;
                let base_interp_factor = speed_ratio * consts::TICK_TIME;
                new_angle.yaw +=
                    delta_angle.yaw * base_interp_factor * heatseeker::HORIZONTAL_BLEND;
                new_angle.pitch +=
                    delta_angle.pitch * base_interp_factor * heatseeker::VERTICAL_BLEND;
                new_angle.normalize_fix();

                // Limit pitch
                new_angle.pitch = new_angle
                    .pitch
                    .clamp(-heatseeker::MAX_TURN_PITCH, heatseeker::MAX_TURN_PITCH);

                // Apply aggressive UE3 rotator rounding
                // (This is surprisingly important for accuracy)
                new_angle = new_angle.round_ue3();

                // Determine new interpolated speed
                let new_speed = cur_speed
                    + (self.state.hs_info.cur_target_speed - cur_speed) * heatseeker::SPEED_BLEND;

                // Update velocity
                let new_dir = new_angle.get_forward_vec();
                let new_vel = new_dir * new_speed;
                rb.set_lin_vel(new_vel * UU_TO_BT);
                // Keep the steered velocity for the same-tick world bounce. The
                // next finish overwrites it with the solved velocity.
                self.state.phys.vel = new_vel;

                self.state.hs_info.time_since_hit += consts::TICK_TIME;
            }
            GameMode::Snowday => self.ground_stick_applied = false,
            GameMode::Dropshot | GameMode::Hoops => {
                // Launch ball after a short delay on kickoff
                let is_dropshot = game_mode == GameMode::Dropshot;

                let launch_delay = if is_dropshot {
                    dropshot::BALL_LAUNCH_DELAY
                } else {
                    consts::ball::HOOPS_LAUNCH_DELAY
                };

                let cur_kickoff_time =
                    self.state.tick_count_since_kickoff as f32 * consts::TICK_TIME;
                let prev_kickoff_time = cur_kickoff_time - consts::TICK_TIME;

                if prev_kickoff_time < launch_delay && cur_kickoff_time >= launch_delay {
                    // Launch triggered
                    // Make sure the ball is frozen at the kickoff X and Y.
                    // Use the quantized position. The tick-start velocities
                    // are quantized. The stored position is not. A resting
                    // Dropshot ball can sit a few 1e-18 uu from the center.
                    if self.state.phys.vel == Vec3A::ZERO
                        && self.state.phys.ang_vel == Vec3A::ZERO
                        && position_uu(self.state.phys.pos).truncate() == Vec2::ZERO
                    {
                        // Apply the force
                        let launch_vel_z = if is_dropshot {
                            dropshot::BALL_LAUNCH_Z_VEL
                        } else {
                            consts::ball::HOOPS_LAUNCH_Z_VEL
                        };

                        rb.add_impulse(
                            Impulse::Linear(Vec3A::new(0.0, 0.0, launch_vel_z) * UU_TO_BT),
                            false,
                            false,
                        );
                    }
                }
            }
            _ => {}
        }
    }

    /// Copy the solved body motion into the exported state.
    ///
    /// This crate keeps the ball active. It does not write activation state or
    /// a deactivation timer.
    pub(crate) fn finish_physics_tick(&mut self, rb: &mut SphereRigidBody) {
        self.state.phys.vel = rb.lin_vel * consts::BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;

        self.state.phys.pos = rb.get_world_trans() * consts::BT_TO_UU;

        self.state.tick_count_since_kickoff += 1;
    }

    pub fn on_world_hit(&mut self, rb: &mut SphereRigidBody, game_mode: GameMode, normal: Vec3A) {
        match game_mode {
            GameMode::Heatseeker => {
                const ARENA_EXTENT: Vec3A = consts::arena::get_aabb(GameMode::Soccar).max;
                if self.state.hs_info.y_target_dir == 0 {
                    return;
                }

                let y_target_dir = f32::from(self.state.hs_info.y_target_dir);
                let rel_normal_y = normal.y * y_target_dir;
                // The per-tick solver sees the tick-start quantized center.
                let ball_pos = position_uu(self.state.phys.pos);
                let rel_y = ball_pos.y * y_target_dir;
                if rel_normal_y <= -heatseeker::WALL_BOUNCE_CHANGE_Y_NORMAL
                    && rel_y >= ARENA_EXTENT.y - heatseeker::WALL_BOUNCE_CHANGE_Y_THRESH
                {
                    // We hit far enough to change direction
                    self.state.hs_info.y_target_dir *= -1;

                    let goal_target_pos = Vec3A::new(
                        0.0,
                        heatseeker::TARGET_Y * f32::from(self.state.hs_info.y_target_dir),
                        heatseeker::TARGET_Z,
                    );

                    // Use the damped steered velocity and the tick-start center,
                    // as the per-tick solver does at the wall contact.
                    let damping_scale = powf((1.0 - rb.linear_damping).max(0.0), consts::TICK_TIME);
                    let ball_vel = self.state.phys.vel * UU_TO_BT * damping_scale * BT_TO_UU;

                    // Add wall bounce impulse
                    let dir_to_goal = (goal_target_pos - ball_pos).normalize_or_zero();

                    let bounce_dir = dir_to_goal * (1.0 - heatseeker::WALL_BOUNCE_UP_FRAC)
                        + Vec3A::Z * heatseeker::WALL_BOUNCE_UP_FRAC;
                    let bounce_impulse =
                        bounce_dir * ball_vel.length() * heatseeker::WALL_BOUNCE_FORCE_SCALE;
                    rb.add_impulse(Impulse::Linear(bounce_impulse * UU_TO_BT), false, false);
                }
            }
            GameMode::Snowday => todo!(),
            _ => {}
        }
    }
}
