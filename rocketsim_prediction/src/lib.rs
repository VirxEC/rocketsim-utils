//! Ball prediction with a small C ABI for RLBot.
//!
//! `rocketsim_prediction` owns one reusable, car-free RocketSim [`Arena`]. The
//! host configures the game mode one time, then sends snapshots to
//! [`rs_prediction_step`]. The collision meshes are embedded in the library, so
//! prediction does not use the filesystem or environment variables. All
//! prediction logic is safe Rust. [`rs_prediction_step`] is the only unsafe
//! boundary.

mod meshes;

use std::{
    slice,
    sync::{Mutex, MutexGuard},
};

use glam::EulerRot;
use rocketsim::{
    ActivationState, Arena, ArenaConfig, BallState, DropshotInfo, GameMode, HeatseekerInfo, Mat3A,
    PhysState, TileDamageState, TileStates, Vec3A, consts,
};

/// The C ABI version. Increase this value when the exported structures or
/// function behavior change.
pub const ABI_VERSION: i32 = 2;

/// The maximum number of future ticks in one prediction. This is six seconds.
pub const MAX_PREDICTION_TICKS: usize = 720;

/// The number of Dropshot tiles on one team.
const TILES_PER_TEAM: usize = consts::dropshot::NUM_TILES_PER_TEAM;

/// The total number of Dropshot tiles in an RLBot packet.
const TOTAL_TILES: usize = TILES_PER_TEAM * 2;

/// A tick age that never triggers the native Hoops or Dropshot kickoff launch.
///
/// The launch occurs at about 32 ticks. This value is far beyond that point,
/// and 720 future ticks cannot reach it.
const SUPPRESSED_KICKOFF_TICKS: u64 = 1_000_000;

/// A three-component vector. The field order matches the C ABI.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// One prediction input. The field order matches the C ABI.
///
/// `rotation` uses RLBot rotator order: X is pitch, Y is yaw, Z is roll. The
/// values are radians. `target_side` and `damage_side` are -1, 0, or 1.
/// `charge_level` uses the RLBot range 0 to 2. `deactivation_time` is the time
/// that the active ball has spent below the RocketSim sleeping thresholds. It
/// is an estimate from observed packets, not an exact simulation value.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PredictionInput {
    pub position: Vec3,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub rotation: Vec3,
    pub time: f32,
    pub gravity_z: f32,
    pub ball_radius: f32,
    pub max_speed: f32,
    pub target_speed: f32,
    pub time_since_hit: f32,
    pub target_side: i32,
    pub charge_level: i32,
    pub damage_side: i32,
    pub kickoff_ticks: i32,
    pub deactivation_time: f32,
}

/// One future ball state. The field order matches the C ABI.
///
/// `rotation` uses RLBot rotator order: X is pitch, Y is yaw, Z is roll.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BallSlice {
    pub time: f32,
    pub position: Vec3,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub rotation: Vec3,
}

struct Prediction {
    arena: Arena,
    mode: GameMode,
}

static PREDICTION: Mutex<Option<Prediction>> = Mutex::new(None);

fn lock_prediction() -> MutexGuard<'static, Option<Prediction>> {
    PREDICTION
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn game_mode_from_u32(mode: u32) -> Option<GameMode> {
    match mode {
        0 => Some(GameMode::Soccar),
        1 => Some(GameMode::Heatseeker),
        2 => Some(GameMode::Dropshot),
        3 => Some(GameMode::Hoops),
        4 => Some(GameMode::Snowday),
        _ => None,
    }
}

fn configure(mode: u32) -> bool {
    let Some(mode) = game_mode_from_u32(mode) else {
        return false;
    };

    let mut prediction = lock_prediction();
    // A failed configuration must not leave an older mode active.
    *prediction = None;

    // RocketSim loads meshes only one time for the process. A failed load
    // publishes no meshes, so a later call can retry.
    if meshes::init().is_err() {
        return false;
    }

    let Ok(arena) = Arena::try_new_with_config(ArenaConfig::new(mode)) else {
        return false;
    };

    *prediction = Some(Prediction { arena, mode });
    true
}

/// Return the C ABI version.
///
/// The host must compare this value with the version it was built against
/// before it calls any other function in this library.
#[unsafe(no_mangle)]
pub extern "C" fn rs_prediction_abi_version() -> i32 {
    ABI_VERSION
}

/// Configure the game mode.
///
/// The collision meshes are embedded in the library, so this function needs no
/// path. `mode` is 0 for Soccar, 1 for Heatseeker, 2 for Dropshot, 3 for Hoops,
/// and 4 for Snowday.
///
/// Returns 1 on success and 0 on failure. A failed configuration can be
/// retried. A successful configuration replaces any older configuration.
#[unsafe(no_mangle)]
pub extern "C" fn rs_prediction_configure(mode: u32) -> i32 {
    i32::from(configure(mode))
}

/// Predict up to 720 future ball ticks.
///
/// `tiles` is the RLBot Dropshot tile list. It uses damage values 0 (start),
/// 1 (damaged), and 2 (broken). The list is ordered by y and then by x. Pass
/// `tile_count` as zero for a non-Dropshot mode.
///
/// `out` receives up to `out_len` slices. Slice zero is the first future tick.
/// The return value is the number of written slices. It is 0 on failure.
///
/// # Safety
///
/// `input` must point to one readable [`PredictionInput`]. If `tile_count` is
/// not zero, `tiles` must point to `tile_count` readable bytes. If `out_len`
/// is not zero, `out` must point to at least `min(out_len, 720)` writable
/// [`BallSlice`] values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rs_prediction_step(
    input: *const PredictionInput,
    tiles: *const u8,
    tile_count: usize,
    out: *mut BallSlice,
    out_len: usize,
) -> i32 {
    if input.is_null() {
        return 0;
    }
    if tile_count > TOTAL_TILES {
        return 0;
    }
    if tile_count != 0 && tiles.is_null() {
        return 0;
    }

    let write_len = out_len.min(MAX_PREDICTION_TICKS);
    if write_len != 0 && out.is_null() {
        return 0;
    }

    let input = unsafe { &*input };
    let tiles: &[u8] = if tile_count == 0 {
        &[]
    } else {
        unsafe { slice::from_raw_parts(tiles, tile_count) }
    };
    let out: &mut [BallSlice] = if write_len == 0 {
        &mut []
    } else {
        unsafe { slice::from_raw_parts_mut(out, write_len) }
    };

    let mut prediction = lock_prediction();
    let Some(prediction) = prediction.as_mut() else {
        return 0;
    };

    match prediction.predict(input, tiles, out) {
        Ok(written) => i32::try_from(written).unwrap_or(0),
        Err(()) => 0,
    }
}

impl Prediction {
    fn predict(
        &mut self,
        input: &PredictionInput,
        tiles: &[u8],
        out: &mut [BallSlice],
    ) -> Result<usize, ()> {
        validate_input(input)?;
        validate_tiles(tiles)?;

        if out.is_empty() {
            return Ok(0);
        }

        apply_input(&mut self.arena, self.mode, input, tiles)?;

        for (index, slice) in out.iter_mut().enumerate() {
            self.arena.step_tick();
            *slice = ball_slice(self.arena.get_ball_state(), input.time, index);
        }

        Ok(out.len())
    }
}

fn validate_input(input: &PredictionInput) -> Result<(), ()> {
    let vector_is_finite =
        |value: Vec3| value.x.is_finite() && value.y.is_finite() && value.z.is_finite();

    if !vector_is_finite(input.position)
        || !vector_is_finite(input.velocity)
        || !vector_is_finite(input.angular_velocity)
        || !vector_is_finite(input.rotation)
    {
        return Err(());
    }

    if !input.time.is_finite() || !input.gravity_z.is_finite() || !input.time_since_hit.is_finite()
    {
        return Err(());
    }

    if !input.ball_radius.is_finite() || input.ball_radius <= 0.0 {
        return Err(());
    }
    if !input.max_speed.is_finite() || input.max_speed < 0.0 {
        return Err(());
    }
    if !input.target_speed.is_finite() || input.target_speed < 0.0 {
        return Err(());
    }
    if !input.deactivation_time.is_finite() || input.deactivation_time < 0.0 {
        return Err(());
    }

    if !(-1..=1).contains(&input.target_side)
        || !(0..=2).contains(&input.charge_level)
        || !(-1..=1).contains(&input.damage_side)
    {
        return Err(());
    }

    Ok(())
}

fn validate_tiles(tiles: &[u8]) -> Result<(), ()> {
    if tiles.len() > TOTAL_TILES {
        return Err(());
    }
    if tiles.iter().any(|&level| level > 2) {
        return Err(());
    }
    Ok(())
}

fn apply_input(
    arena: &mut Arena,
    mode: GameMode,
    input: &PredictionInput,
    tiles: &[u8],
) -> Result<(), ()> {
    let mut mutators = *arena.mutator_config();
    mutators.gravity = Vec3A::new(0.0, 0.0, input.gravity_z);
    mutators.ball_radius = input.ball_radius;
    mutators.ball_max_speed = input.max_speed;
    arena.set_mutator_config(mutators);

    if mode == GameMode::Dropshot {
        arena.set_tile_states(tile_states_from_rlbot(tiles)?);
    }

    // The new snapshot can be far from the previous snapshot. Drop cached
    // contacts so the first step does not reuse stale geometry.
    arena.clear_persistent_manifolds();

    let kickoff_ticks = if input.kickoff_ticks < 0 {
        SUPPRESSED_KICKOFF_TICKS
    } else {
        input.kickoff_ticks as u64
    };

    let state = BallState {
        phys: PhysState {
            pos: vec3a_from(input.position),
            rot_mat: rotator_to_matrix(input.rotation),
            vel: vec3a_from(input.velocity),
            ang_vel: vec3a_from(input.angular_velocity),
        },
        hs_info: HeatseekerInfo {
            y_target_dir: input.target_side as i8,
            cur_target_speed: input.target_speed,
            time_since_hit: input.time_since_hit,
        },
        ds_info: DropshotInfo {
            charge_level: native_charge_level(input.charge_level),
            accumulated_hit_force: 0.0,
            y_target_dir: input.damage_side as i8,
            last_damage_tick: None,
        },
        tick_count_since_kickoff: kickoff_ticks,
        activation_state: ActivationState::Active,
        deactivation_time: input.deactivation_time,
    };

    // `set_ball_state` keeps the supplied activation state and deactivation
    // timer. Do not call `wake_ball`: it clears the timer. The exposed timer
    // is an estimate from observed packets, so it is approximate.
    arena.set_ball_state(state);
    Ok(())
}

fn tile_states_from_rlbot(tiles: &[u8]) -> Result<TileStates, ()> {
    let mut states = TileStates::DEFAULT;

    for (rlbot_index, &level) in tiles.iter().enumerate() {
        let (team, tile_index) = rlbot_tile_index(rlbot_index).ok_or(())?;
        states.states[team][tile_index] = tile_damage_state(level)?;
    }

    Ok(states)
}

fn tile_damage_state(level: u8) -> Result<TileDamageState, ()> {
    match level {
        0 => Ok(TileDamageState::Full),
        1 => Ok(TileDamageState::Damaged),
        2 => Ok(TileDamageState::Broken),
        _ => Err(()),
    }
}

fn native_charge_level(level: i32) -> u8 {
    (level as u8) + 1
}

/// Convert one RLBot tile index to a RocketSim team and tile index.
///
/// RLBot sorts all 140 tiles by ascending y and then by ascending x. Blue
/// tiles have negative y and appear first. The RocketSim blue tile order is
/// the reverse of the RLBot blue order. The RocketSim orange tile order is the
/// same as the RLBot orange order.
fn rlbot_tile_index(rlbot_index: usize) -> Option<(usize, usize)> {
    if rlbot_index < TILES_PER_TEAM {
        Some((0, TILES_PER_TEAM - 1 - rlbot_index))
    } else if rlbot_index < TOTAL_TILES {
        Some((1, rlbot_index - TILES_PER_TEAM))
    } else {
        None
    }
}

fn vec3a_from(value: Vec3) -> Vec3A {
    Vec3A::new(value.x, value.y, value.z)
}

fn vec3_from(value: Vec3A) -> Vec3 {
    Vec3 {
        x: value.x,
        y: value.y,
        z: value.z,
    }
}

/// Convert an RLBot rotator to a RocketSim rotation matrix.
///
/// RLBot stores pitch in X, yaw in Y, and roll in Z. RocketSim uses the same
/// ZYX convention as `rlbot-rocketsim`: yaw, then negated pitch, then negated
/// roll.
fn rotator_to_matrix(rotation: Vec3) -> Mat3A {
    Mat3A::from_euler(EulerRot::ZYX, rotation.y, -rotation.x, -rotation.z)
}

/// Convert a RocketSim rotation matrix to an RLBot rotator.
fn matrix_to_rotator(matrix: Mat3A) -> Vec3 {
    let (yaw, pitch, roll) = matrix.to_euler(EulerRot::ZYX);
    Vec3 {
        x: -pitch,
        y: yaw,
        z: -roll,
    }
}

fn ball_slice(state: &BallState, base_time: f32, index: usize) -> BallSlice {
    // Slice zero is the first future tick. Use an exact fixed-step time, not an
    // accumulated sum, so long predictions do not drift.
    let time = base_time + (index as f32 + 1.0) * consts::TICK_TIME;

    BallSlice {
        time,
        position: vec3_from(state.phys.pos),
        velocity: vec3_from(state.phys.vel),
        angular_velocity: vec3_from(state.phys.ang_vel),
        rotation: matrix_to_rotator(state.phys.rot_mat),
    }
}

#[cfg(test)]
mod tests;
