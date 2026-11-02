use crate::{
    BoostPadConfig, BoostPadGrid, BoostPadState, Car, CarBodyConfig, CarControls, CarState,
    GameMode, MutatorConfig, bullet::dynamics::discrete_dynamics_world::DiscreteDynamicsWorld,
    consts, sim::BoostPad,
};

#[derive(Clone, Debug)]
pub struct Arena {
    bullet_world: DiscreteDynamicsWorld,
    car: Car,
    tick_count: u64,
    tps: f32,
    tick_time: f32,
    game_mode: GameMode,
    mutator_config: MutatorConfig,
    boost_pad_grid: Option<BoostPadGrid>,
}

impl Arena {
    #[must_use]
    pub fn new(game_mode: GameMode, tps: u8) -> Self {
        Self::new_with_config(game_mode, MutatorConfig::new(game_mode), tps)
    }

    #[must_use]
    pub fn new_with_config(game_mode: GameMode, mutator_config: MutatorConfig, tps: u8) -> Self {
        assert!(
            (30..=120).contains(&tps),
            "tps must be between 30 and 120 inclusive"
        );

        let (car, car_body) = Car::new(&mutator_config, CarBodyConfig::OCTANE);
        let bullet_world = DiscreteDynamicsWorld {
            collision_obj: car_body,
        };

        let boost_pad_grid = if game_mode == GameMode::Dropshot {
            None
        } else {
            let mut boost_pad_configs = Vec::new();

            let small_pad_locs = consts::boost_pads::get_locations(game_mode, false);
            let big_pad_locs = consts::boost_pads::get_locations(game_mode, true);
            boost_pad_configs.reserve(small_pad_locs.len() + big_pad_locs.len());

            for small_pos in small_pad_locs {
                boost_pad_configs.push(BoostPadConfig {
                    pos: *small_pos,
                    is_big: false,
                });
            }

            for big_pos in big_pad_locs {
                boost_pad_configs.push(BoostPadConfig {
                    pos: *big_pos,
                    is_big: true,
                });
            }

            Some(BoostPadGrid::new(&boost_pad_configs, &mutator_config))
        };

        let tps = f32::from(tps);

        Self {
            game_mode,
            boost_pad_grid,
            mutator_config,
            tick_count: 0,
            tps,
            tick_time: 1. / tps,
            car,
            bullet_world,
        }
    }

    pub fn step_tick(&mut self) {
        self.bullet_world.clear_accum_forces();

        self.bullet_world.collision_obj.limit_vels(
            consts::car::MAX_SPEED * consts::UU_TO_BT,
            consts::car::MAX_ANG_SPEED,
        );
        crate::bullet::dynamics::quantize::quantize(&mut self.bullet_world.collision_obj);
        self.car.state.phys.vel = self.bullet_world.collision_obj.lin_vel * consts::BT_TO_UU;
        self.car.state.phys.ang_vel = self.bullet_world.collision_obj.ang_vel;

        self.car
            .pre_tick_update(&mut self.bullet_world, &self.mutator_config, self.tick_time);

        self.bullet_world.step_simulation(
            self.mutator_config.gravity * consts::UU_TO_BT,
            self.tick_time,
        );

        self.car
            .finish_physics_tick(&mut self.bullet_world.collision_obj);

        if self.mutator_config.boost_pads_enabled
            && let Some(boost_pad_grid) = self.boost_pad_grid.as_mut()
        {
            let max_boost = self.mutator_config.car_max_boost_amount;
            boost_pad_grid.update_membership(&self.car.state, self.tick_time);

            boost_pad_grid.maybe_give_car_boost(
                &mut self.car.state,
                self.tick_count,
                self.tick_time,
                max_boost,
            );
        }

        self.tick_count += 1;
    }

    #[inline]
    #[must_use]
    pub const fn tick_count(&self) -> u64 {
        self.tick_count
    }

    #[inline]
    #[must_use]
    pub const fn game_mode(&self) -> GameMode {
        self.game_mode
    }

    #[inline]
    #[must_use]
    pub const fn mutator_config(&self) -> &MutatorConfig {
        &self.mutator_config
    }

    #[inline]
    #[must_use]
    pub const fn car(&self) -> &Car {
        &self.car
    }

    #[must_use]
    pub const fn get_car_state(&self) -> &CarState {
        self.car.get_state()
    }

    #[must_use]
    pub const fn get_car_controls(&self) -> &CarControls {
        &self.car.state.controls
    }

    pub fn set_car_state(&mut self, state: CarState) {
        // Hidden wheel contacts and the sticky gate carry over, matching live
        // replay following. Planning reuse must opt into freshness explicitly
        // via `Arena::reset_car_transient_contacts` (see `is_large_teleport`
        // to tell far planning jumps from small per-tick corrections).
        self.car
            .set_state(&mut self.bullet_world.collision_obj, &state);
    }

    /// Reset the car's transient wheel contacts for planning reuse. Keeps config.
    ///
    /// Drops cached contacts and the sticky gate so the next tick behaves
    /// like a fresh arena. Replay following must NOT call this; it would
    /// break contact continuity.
    pub fn reset_car_transient_contacts(&mut self) {
        self.car.reset_transient_contacts();
    }

    pub const fn set_car_controls(&mut self, controls: CarControls) {
        self.car.state.controls = controls;
    }

    #[must_use]
    pub fn get_boost_pad_state(&self, idx: usize) -> BoostPadState {
        let pad = &self.boost_pads()[idx];
        let cooldown = pad.gave_boost_tick_count.map_or(0.0, |gave_boost_tick| {
            let max_cooldown = pad.max_cooldown;
            let time_since = ((self.tick_count() as i64 - gave_boost_tick) as f32) * self.tick_time;
            (max_cooldown - time_since).max(0.0)
        });

        BoostPadState {
            cooldown,
            touching_car_idxs: if pad.touching { vec![0] } else { Vec::new() },
        }
    }

    pub fn set_boost_pad_state(&mut self, idx: usize, state: BoostPadState) {
        let boost_pad_grid = self.boost_pad_grid.as_mut().unwrap();
        let tick_count = self.tick_count;
        boost_pad_grid.set_touching(idx, state.touching_car_idxs.contains(&0));

        let pad = &mut boost_pad_grid.all_pads[idx];
        if state.cooldown > 0.0 {
            let time_since_pickup = (pad.max_cooldown - state.cooldown).max(0.0);
            let ticks_since_pickup = (time_since_pickup * self.tps).round() as i64;
            pad.gave_boost_tick_count = Some(tick_count as i64 - ticks_since_pickup);
        } else {
            boost_pad_grid.all_pads[idx].gave_boost_tick_count = None;
        }
    }

    #[must_use]
    pub fn get_boost_pad_config(&self, idx: usize) -> &BoostPadConfig {
        self.boost_pads()[idx].config()
    }

    pub(crate) fn boost_pads(&self) -> &[BoostPad] {
        &self.boost_pad_grid.as_ref().unwrap().all_pads
    }

    #[must_use]
    pub fn num_boost_pads(&self) -> usize {
        self.boost_pad_grid
            .as_ref()
            .map_or(0, |grid| grid.all_pads.len())
    }
}
