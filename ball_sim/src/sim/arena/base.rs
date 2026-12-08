use glam::Vec3A;

use super::ArenaContactTracker;
use crate::{
    ARENA_COLLISION_SHAPES, ArenaConfig, ArenaMemWeightMode, BallHitWorldEvent, GameMode,
    MutatorConfig, Team,
    bullet::{
        collision::{broadphase::GridBroadphase, shapes::collision_shape::CollisionShapes},
        dynamics::{
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::{RigidBody, RigidBodyConstructionInfo},
        },
    },
    consts::{self, BT_TO_UU, TICK_TIME, UU_TO_BT},
    sim::{
        Ball, BallState,
        arena::{
            ArenaEventList,
            planes::{arena_plane, soccar_goal_floors},
        },
    },
};

#[derive(Clone)]
pub struct Arena {
    bullet_world: DiscreteDynamicsWorld,
    ball: Ball,
    tick_count: u64,
    config: ArenaConfig,
    contact_tracker: ArenaContactTracker,
    events: ArenaEventList,
}

impl Arena {
    #[must_use]
    pub fn new(game_mode: GameMode) -> Self {
        Self::new_with_config(ArenaConfig::new(game_mode))
    }

    #[must_use]
    pub fn new_with_config(config: ArenaConfig) -> Self {
        let cell_size_multiplier = match config.mem_weight_mode {
            ArenaMemWeightMode::Light => 4.0,
            ArenaMemWeightMode::Heavy => 1.0,
        };

        let broadphase = GridBroadphase::new(
            config.min_pos * UU_TO_BT,
            config.max_pos * UU_TO_BT,
            config.max_aabb_len * UU_TO_BT * cell_size_multiplier,
        );

        let (ball, body) = Ball::new(config.game_mode, &config.mutators);
        let mut bullet_world = DiscreteDynamicsWorld::new(broadphase, body);
        bullet_world.set_gravity(config.mutators.gravity * UU_TO_BT);

        if config.game_mode != GameMode::TheVoid {
            Self::setup_arena_collision_shapes(&mut bullet_world, config.game_mode);
        }
        bullet_world.init_ball_proxy();

        Self {
            ball,
            config,
            tick_count: 0,
            bullet_world,
            contact_tracker: ArenaContactTracker::default(),
            events: ArenaEventList::default(),
        }
    }

    fn add_static_collision_shape(
        bullet_world: &mut DiscreteDynamicsWorld,
        shape: CollisionShapes,
        pos_bt: Vec3A,
    ) {
        let mut rb_info = RigidBodyConstructionInfo::new(shape);
        rb_info.restitution = consts::arena::BASE_COEFS.restitution;
        rb_info.friction = consts::arena::BASE_COEFS.friction;
        rb_info.start_world_trans = pos_bt;

        let shape_rb = RigidBody::new(rb_info);
        bullet_world.add_rigid_body(shape_rb);
    }

    fn setup_arena_collision_shapes(bullet_world: &mut DiscreteDynamicsWorld, game_mode: GameMode) {
        debug_assert!(game_mode != GameMode::TheVoid);

        let mesh_game_mode = match game_mode {
            GameMode::Heatseeker | GameMode::Snowday => GameMode::Soccar,
            _ => game_mode,
        };
        let collision_shapes = ARENA_COLLISION_SHAPES.read().unwrap();
        let collision_meshes = &collision_shapes
            .as_ref()
            .expect("Arena collision shapes are uninitialized - please call init(..) first.")
            [&mesh_game_mode];
        assert!(
            !collision_meshes.is_empty(),
            "No arena meshes found for the game mode {game_mode:?}"
        );

        for entry in collision_meshes {
            Self::add_static_collision_shape(
                bullet_world,
                CollisionShapes::TriangleMesh(entry.shape.clone()),
                entry.translation,
            );
        }

        drop(collision_shapes);

        let arena_aabb = consts::arena::get_aabb(game_mode);

        let mut add_plane = |pos_uu: Vec3A, axis_normal: Vec3A| {
            let (plane_shape, pos_bt) = arena_plane(game_mode, pos_uu, axis_normal);

            Self::add_static_collision_shape(
                bullet_world,
                CollisionShapes::StaticPlane(plane_shape),
                pos_bt,
            );
        };

        // Floor
        add_plane(Vec3A::new(0.0, 0.0, arena_aabb.min.z), Vec3A::Z);

        // Ceiling
        add_plane(Vec3A::new(0.0, 0.0, arena_aabb.max.z), Vec3A::NEG_Z);

        if game_mode != GameMode::Dropshot {
            // Side walls
            add_plane(
                Vec3A::new(arena_aabb.min.x, 0.0, arena_aabb.max.z / 2.0),
                Vec3A::X,
            );
            add_plane(
                Vec3A::new(arena_aabb.max.x, 0.0, arena_aabb.max.z / 2.0),
                Vec3A::NEG_X,
            );
        }

        match game_mode {
            GameMode::Soccar => {
                for (plane, origin) in soccar_goal_floors() {
                    Self::add_static_collision_shape(
                        bullet_world,
                        CollisionShapes::StaticPlane(plane),
                        origin,
                    );
                }
            }
            GameMode::Hoops => {
                // Y walls
                add_plane(
                    Vec3A::new(0.0, arena_aabb.min.y, arena_aabb.max.z / 2.0),
                    Vec3A::Y,
                );

                add_plane(
                    Vec3A::new(0.0, arena_aabb.max.y, arena_aabb.max.z / 2.0),
                    Vec3A::NEG_Y,
                );
            }
            GameMode::Dropshot => {
                todo!()
            }
            _ => {}
        }
    }

    fn ball_within_hoops_goal_xy_margin_eq(x: f32, y: f32) -> f32 {
        const SCALE_Y: f32 = 0.9;
        const OFFSET_Y: f32 = 2770.0;
        const RADIUS_SQ: f32 = 716.0 * 716.0;

        let dy = y.abs() * SCALE_Y - OFFSET_Y;
        let dist_sq = x * x + dy * dy;
        dist_sq - RADIUS_SQ
    }

    #[must_use]
    pub fn is_ball_scored(&self) -> bool {
        let ball_pos = self.bullet_world.ball().get_world_trans() * BT_TO_UU;

        match self.config.game_mode {
            GameMode::Soccar | GameMode::Heatseeker | GameMode::Snowday => {
                ball_pos.y.abs()
                    > self.config.mutators.goal_base_threshold_y + self.config.mutators.ball_radius
            }
            GameMode::Hoops => {
                if ball_pos.z < consts::goal::HOOPS_GOAL_SCORE_THRESHOLD_Z {
                    Self::ball_within_hoops_goal_xy_margin_eq(ball_pos.x, ball_pos.y) < 0.0
                } else {
                    false
                }
            }
            GameMode::Dropshot => ball_pos.z < -self.config.mutators.ball_radius * 1.75,
            GameMode::TheVoid => false,
        }
    }

    pub fn reset_to_kickoff(&mut self, team: Team) {
        let mut ball_state = BallState::DEFAULT;
        match self.config.game_mode {
            GameMode::Heatseeker => {
                let y_sign = f32::from(team as i8 * 2 - 1);
                let scale = Vec3A::new(-y_sign, y_sign, 1.0);
                ball_state.phys.pos = consts::heatseeker::BALL_START_POS * scale;
                ball_state.phys.vel = consts::heatseeker::BALL_START_VEL * scale;
            }
            GameMode::Snowday => {
                ball_state.phys.vel.z = f32::EPSILON;
            }
            _ => {}
        }

        self.set_ball_state(ball_state);
    }

    pub fn step_tick(&mut self) -> &[BallHitWorldEvent] {
        self.events.clear();

        // NOTE: This needs to be called manually
        // TODO: Make it not need to be called manually
        self.bullet_world.clear_accum_forces();

        // Limit velocities, then quantize physics values
        {
            let ball_rb = &mut self.bullet_world.ball_mut();
            ball_rb.limit_vels(
                self.config.mutators.ball_max_speed * UU_TO_BT,
                consts::ball::MAX_ANG_SPEED,
            );
            crate::sim::quantize::quantize(ball_rb);
            // Sync the cached state after rigid-body limits.
            self.ball.state.phys.vel = ball_rb.lin_vel * BT_TO_UU;
            self.ball.state.phys.ang_vel = ball_rb.ang_vel;

            // Quantization can put a velocity above its limit again.
            ball_rb.limit_vels(
                self.config.mutators.ball_max_speed * UU_TO_BT,
                consts::ball::MAX_ANG_SPEED,
            );

            // Apply drag before a wheel ray can push the ball. Heatseeker
            // steers the ball before applying drag in the world step.
            let ball_drag_pre_applied = self.config.game_mode != GameMode::Heatseeker;
            if ball_drag_pre_applied {
                ball_rb.apply_damping(TICK_TIME);
            }
            self.bullet_world
                .set_ball_drag_pre_applied(ball_drag_pre_applied);
        }

        self.ball
            .pre_tick_update(self.bullet_world.ball_mut(), self.config.game_mode);

        self.bullet_world
            .step_simulation(TICK_TIME, &mut self.contact_tracker);

        let contact_count = self.contact_tracker.num_records();
        for idx in 0..contact_count {
            let record = self.contact_tracker.get_record(idx);
            let contact_point = record.pos_world_on_b * BT_TO_UU;
            let contact_normal = record.normal_world_on_b;

            self.ball.on_world_hit(
                self.bullet_world.ball_mut(),
                self.config.game_mode,
                contact_normal,
            );

            self.events.push(BallHitWorldEvent {
                contact_point,
                contact_normal,
            });
        }

        self.contact_tracker.clear_records();

        self.ball.finish_physics_tick(self.bullet_world.ball_mut());

        if self.config.game_mode == GameMode::Dropshot {
            todo!("Dropshot tile state sync")
        }

        self.tick_count += 1;

        self.get_last_step_events()
    }

    #[inline]
    #[must_use]
    pub const fn tick_count(&self) -> u64 {
        self.tick_count
    }
    #[inline]
    #[must_use]
    pub const fn game_mode(&self) -> GameMode {
        self.config.game_mode
    }

    #[inline]
    #[must_use]
    pub const fn mutator_config(&self) -> &MutatorConfig {
        &self.config.mutators
    }

    /// Teleports the ball (position/velocity + mode state).
    ///
    /// Cached contacts carry over: mesh collision refreshes stale points on
    /// the next tick via the contact breaking threshold, which keeps
    /// per-tick replay corrections continuous.
    ///
    /// Planning reuse is different: a reused arena must match a fresh one,
    /// so after teleporting to a far pose call
    /// [`Arena::clear_persistent_manifolds`] (see `is_large_teleport` to tell
    /// far planning jumps from small per-tick corrections).
    pub fn set_ball_state(&mut self, ball_state: BallState) {
        self.ball
            .set_state(self.bullet_world.ball_mut(), ball_state);
    }

    /// Explicitly drop cached collision contacts.
    ///
    /// Opt-in for planning code reusing one arena across far-apart poses that
    /// needs fresh-arena matching. Normal per-tick replay corrections should
    /// NOT call this; auto-culling preserves continuity there.
    pub fn clear_persistent_manifolds(&mut self) {
        self.bullet_world.clear_persistent_manifolds();
    }

    /// Count cached contact manifolds for reuse diagnostics.
    #[inline]
    #[must_use]
    pub fn num_persistent_manifolds(&self) -> usize {
        self.bullet_world.num_persistent_manifolds()
    }

    #[must_use]
    pub const fn get_ball_state(&self) -> &BallState {
        &self.ball.state
    }

    #[must_use]
    pub fn get_last_step_events(&self) -> &[BallHitWorldEvent] {
        self.events.events()
    }
}
