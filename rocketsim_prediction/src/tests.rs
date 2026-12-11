use std::time::Instant;

use rocketsim::{Arena, ArenaConfig};

use super::*;

fn valid_input() -> PredictionInput {
    PredictionInput {
        position: Vec3 {
            x: 100.0,
            y: -200.0,
            z: 300.0,
        },
        velocity: Vec3 {
            x: 10.0,
            y: -20.0,
            z: 30.0,
        },
        angular_velocity: Vec3 {
            x: 0.1,
            y: -0.2,
            z: 0.3,
        },
        rotation: Vec3 {
            x: 0.2,
            y: 0.6,
            z: -0.4,
        },
        time: 12.5,
        gravity_z: -650.0,
        ball_radius: consts::ball::get_radius(GameMode::Soccar),
        max_speed: 6000.0,
        target_speed: 2900.0,
        time_since_hit: 0.0,
        target_side: 0,
        charge_level: 0,
        damage_side: 0,
        kickoff_ticks: 1000,
        deactivation_time: 0.0,
    }
}

#[test]
fn abi_version_matches_the_header() {
    assert_eq!(rs_prediction_abi_version(), 2);
    assert_eq!(ABI_VERSION, rs_prediction_abi_version());
}

#[test]
fn abi_struct_layout_is_stable() {
    assert_eq!(std::mem::size_of::<Vec3>(), 12);
    assert_eq!(std::mem::size_of::<BallSlice>(), 52);
    assert_eq!(std::mem::size_of::<PredictionInput>(), 92);
    assert_eq!(std::mem::align_of::<Vec3>(), 4);
    assert_eq!(std::mem::align_of::<BallSlice>(), 4);
    assert_eq!(std::mem::align_of::<PredictionInput>(), 4);
}

#[test]
fn mode_ids_match_the_abi() {
    assert_eq!(game_mode_from_u32(0), Some(GameMode::Soccar));
    assert_eq!(game_mode_from_u32(1), Some(GameMode::Heatseeker));
    assert_eq!(game_mode_from_u32(2), Some(GameMode::Dropshot));
    assert_eq!(game_mode_from_u32(3), Some(GameMode::Hoops));
    assert_eq!(game_mode_from_u32(4), Some(GameMode::Snowday));
    assert_eq!(game_mode_from_u32(5), None);
    assert_eq!(game_mode_from_u32(u32::MAX), None);
}

#[test]
fn charge_level_maps_from_rlbot_to_native() {
    assert_eq!(native_charge_level(0), 1);
    assert_eq!(native_charge_level(1), 2);
    assert_eq!(native_charge_level(2), 3);
}

#[test]
fn rotation_round_trip_preserves_the_matrix() {
    let cases = [
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        Vec3 {
            x: 0.3,
            y: 0.8,
            z: -0.4,
        },
        Vec3 {
            x: -1.1,
            y: 2.7,
            z: 0.9,
        },
    ];

    for rotation in cases {
        let matrix = rotator_to_matrix(rotation);
        let round_trip = rotator_to_matrix(matrix_to_rotator(matrix));
        for (actual, expected) in round_trip
            .to_cols_array()
            .into_iter()
            .zip(matrix.to_cols_array())
        {
            assert!((actual - expected).abs() < 1e-5, "{actual} != {expected}");
        }
    }
}

#[test]
fn rlbot_tile_order_matches_rocketsim_tiles() {
    let mut tiles = Vec::new();

    for (team, sign) in [(0usize, -1.0f32), (1, 1.0)] {
        let mut y = consts::dropshot::TILE_OFFSET_Y;
        let mut index = 0usize;

        for row in 0..consts::dropshot::NUM_TILE_ROWS {
            let num_tiles = consts::dropshot::TILES_IN_FIRST_ROW - row;
            let row_size_x = consts::dropshot::TILE_WIDTH_X * f32::from(num_tiles);
            let row_start_x = -(row_size_x / 2.0) + (consts::dropshot::TILE_WIDTH_X / 2.0);

            for column in 0..num_tiles {
                let x = row_start_x + consts::dropshot::TILE_WIDTH_X * f32::from(column);
                tiles.push((team, index, x * sign, y * sign));
                index += 1;
            }

            y += consts::dropshot::ROW_OFFSET_Y;
        }
    }

    assert_eq!(tiles.len(), TOTAL_TILES);
    tiles.sort_by(|a, b| a.3.total_cmp(&b.3).then(a.2.total_cmp(&b.2)));

    for (rlbot_index, &(team, tile_index, _, _)) in tiles.iter().enumerate() {
        assert_eq!(
            rlbot_tile_index(rlbot_index),
            Some((team, tile_index)),
            "RLBot tile {rlbot_index}"
        );
    }
}

#[test]
fn tile_damage_levels_map_from_rlbot() {
    assert_eq!(tile_damage_state(0), Ok(TileDamageState::Full));
    assert_eq!(tile_damage_state(1), Ok(TileDamageState::Damaged));
    assert_eq!(tile_damage_state(2), Ok(TileDamageState::Broken));
    assert_eq!(tile_damage_state(3), Err(()));
}

#[test]
fn validation_rejects_bad_floats_and_ranges() {
    assert_eq!(validate_input(&valid_input()), Ok(()));

    let mut input = valid_input();
    input.position.x = f32::NAN;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.velocity.z = f32::INFINITY;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.rotation.y = f32::NEG_INFINITY;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.time = f32::NAN;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.gravity_z = f32::INFINITY;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.ball_radius = 0.0;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.max_speed = -1.0;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.target_speed = f32::NAN;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.target_side = 2;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.charge_level = 3;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.damage_side = -2;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.deactivation_time = -0.1;
    assert_eq!(validate_input(&input), Err(()));

    let mut input = valid_input();
    input.deactivation_time = f32::NAN;
    assert_eq!(validate_input(&input), Err(()));
}

#[test]
fn validation_rejects_bad_tile_count_and_values() {
    assert_eq!(validate_tiles(&[]), Ok(()));
    assert_eq!(validate_tiles(&[0, 1, 2]), Ok(()));
    assert_eq!(validate_tiles(&[3]), Err(()));
    assert_eq!(validate_tiles(&[0; TOTAL_TILES]), Ok(()));
    assert_eq!(validate_tiles(&[0; TOTAL_TILES + 1]), Err(()));
}

fn ensure_meshes() {
    meshes::init().unwrap_or_else(|error| {
        panic!("could not initialize the embedded collision meshes: {error}");
    });
}

fn tile_position(team: usize, tile_index: usize) -> (f32, f32) {
    let sign = if team == 0 { -1.0 } else { 1.0 };
    let mut y = consts::dropshot::TILE_OFFSET_Y;
    let mut current = 0usize;

    for row in 0..consts::dropshot::NUM_TILE_ROWS {
        let num_tiles = consts::dropshot::TILES_IN_FIRST_ROW - row;
        let row_size_x = consts::dropshot::TILE_WIDTH_X * f32::from(num_tiles);
        let row_start_x = -(row_size_x / 2.0) + (consts::dropshot::TILE_WIDTH_X / 2.0);

        for column in 0..num_tiles {
            if current == tile_index {
                let x = row_start_x + consts::dropshot::TILE_WIDTH_X * f32::from(column);
                return (x * sign, y * sign);
            }
            current += 1;
        }

        y += consts::dropshot::ROW_OFFSET_Y;
    }

    panic!("tile index {tile_index} is out of range for team {team}");
}

fn rlbot_index_for(team: usize, tile_index: usize) -> usize {
    if team == 0 {
        TILES_PER_TEAM - 1 - tile_index
    } else {
        TILES_PER_TEAM + tile_index
    }
}

fn nearest_blue_tile(x: f32, y: f32) -> usize {
    let mut best_index = 0;
    let mut best_distance = f32::INFINITY;

    for index in 0..TILES_PER_TEAM {
        let (tile_x, tile_y) = tile_position(0, index);
        let distance = (tile_x - x).powi(2) + (tile_y - y).powi(2);
        if distance < best_distance {
            best_distance = distance;
            best_index = index;
        }
    }

    best_index
}

fn assert_close(actual: f32, expected: f32, tolerance: f32, label: &str) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{label}: {actual} != {expected} (tolerance {tolerance})"
    );
}

fn assert_slice_close(actual: BallSlice, expected: BallSlice, mode: GameMode, index: usize) {
    let label = format!("{mode:?} tick {index}");
    assert_close(actual.time, expected.time, 1e-6, &format!("{label} time"));
    assert_close(
        actual.position.x,
        expected.position.x,
        1e-2,
        &format!("{label} position.x"),
    );
    assert_close(
        actual.position.y,
        expected.position.y,
        1e-2,
        &format!("{label} position.y"),
    );
    assert_close(
        actual.position.z,
        expected.position.z,
        1e-2,
        &format!("{label} position.z"),
    );
    assert_close(
        actual.velocity.x,
        expected.velocity.x,
        1e-2,
        &format!("{label} velocity.x"),
    );
    assert_close(
        actual.velocity.y,
        expected.velocity.y,
        1e-2,
        &format!("{label} velocity.y"),
    );
    assert_close(
        actual.velocity.z,
        expected.velocity.z,
        1e-2,
        &format!("{label} velocity.z"),
    );
    assert_close(
        actual.angular_velocity.x,
        expected.angular_velocity.x,
        1e-2,
        &format!("{label} angular_velocity.x"),
    );
    assert_close(
        actual.angular_velocity.y,
        expected.angular_velocity.y,
        1e-2,
        &format!("{label} angular_velocity.y"),
    );
    assert_close(
        actual.angular_velocity.z,
        expected.angular_velocity.z,
        1e-2,
        &format!("{label} angular_velocity.z"),
    );

    let actual_matrix = rotator_to_matrix(actual.rotation);
    let expected_matrix = rotator_to_matrix(expected.rotation);
    for (component, (actual, expected)) in actual_matrix
        .to_cols_array()
        .into_iter()
        .zip(expected_matrix.to_cols_array())
        .enumerate()
    {
        assert_close(
            actual,
            expected,
            1e-4,
            &format!("{label} rotation component {component}"),
        );
    }
}

fn check_case(
    prediction: &mut Prediction,
    input: &PredictionInput,
    tiles: &[u8],
    ticks: usize,
) -> Vec<BallSlice> {
    let mode = prediction.mode;
    let mut reference = Arena::try_new_with_config(ArenaConfig::new(mode)).unwrap();

    let mut actual = vec![BallSlice::default(); ticks];
    let written = prediction.predict(input, tiles, &mut actual).unwrap();
    assert_eq!(written, ticks);

    apply_input(&mut reference, mode, input, tiles).unwrap();

    for (index, actual_slice) in actual.iter().enumerate() {
        reference.step_tick();
        let expected = ball_slice(reference.get_ball_state(), input.time, index);
        assert_slice_close(*actual_slice, expected, mode, index);
    }

    actual
}

fn base_input(mode: GameMode) -> PredictionInput {
    PredictionInput {
        position: Vec3 {
            x: 0.0,
            y: 0.0,
            z: 800.0,
        },
        velocity: Vec3 {
            x: 120.0,
            y: -80.0,
            z: 0.0,
        },
        angular_velocity: Vec3 {
            x: 0.4,
            y: -0.7,
            z: 1.1,
        },
        rotation: Vec3 {
            x: 0.25,
            y: 0.9,
            z: -0.35,
        },
        time: 42.0,
        gravity_z: -650.0,
        ball_radius: consts::ball::get_radius(mode),
        max_speed: 6000.0,
        target_speed: 2900.0,
        time_since_hit: 0.0,
        target_side: 0,
        charge_level: 0,
        damage_side: 0,
        kickoff_ticks: 1000,
        deactivation_time: 0.0,
    }
}

fn new_prediction(mode: GameMode) -> Prediction {
    Prediction {
        arena: Arena::try_new_with_config(ArenaConfig::new(mode)).unwrap(),
        mode,
    }
}

#[test]
fn differential_snowday() {
    ensure_meshes();

    let mut input = base_input(GameMode::Snowday);
    input.position = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 1200.0,
    };
    input.velocity = Vec3 {
        x: 300.0,
        y: 150.0,
        z: -300.0,
    };
    input.angular_velocity = Vec3 {
        x: 1.2,
        y: -2.4,
        z: 3.1,
    };
    input.rotation = Vec3 {
        x: 0.5,
        y: 1.1,
        z: -0.8,
    };

    let mut prediction = new_prediction(GameMode::Snowday);
    check_case(&mut prediction, &input, &[], MAX_PREDICTION_TICKS);
}

#[test]
fn differential_hoops_kickoff_launch() {
    ensure_meshes();

    let mut prediction = new_prediction(GameMode::Hoops);

    let mut launch = base_input(GameMode::Hoops);
    launch.position = Vec3 {
        x: 0.0,
        y: 0.0,
        z: consts::ball::REST_Z,
    };
    launch.velocity = Vec3::default();
    launch.angular_velocity = Vec3::default();
    launch.rotation = Vec3::default();
    launch.kickoff_ticks = 0;

    let launched = check_case(&mut prediction, &launch, &[], 120);
    assert_eq!(
        launched[31].velocity.z, 0.0,
        "the Hoops ball left the floor before the launch tick"
    );
    assert!(
        launched[32].velocity.z > 500.0,
        "Hoops kickoff launch did not happen: {}",
        launched[32].velocity.z
    );

    let mut suppressed = launch;
    suppressed.kickoff_ticks = -1;
    let suppressed = check_case(&mut prediction, &suppressed, &[], 120);
    assert!(
        suppressed[40].velocity.z < 100.0,
        "negative kickoff ticks did not suppress the launch: {}",
        suppressed[40].velocity.z
    );
}

fn damaged_tile_count(prediction: &Prediction) -> usize {
    prediction
        .arena
        .get_tile_states()
        .states
        .iter()
        .flatten()
        .filter(|state| **state != TileDamageState::Full)
        .count()
}

#[test]
fn differential_dropshot_tiles_and_charge() {
    ensure_meshes();

    let tile_index = nearest_blue_tile(0.0, -1000.0);
    let (x, y) = tile_position(0, tile_index);
    let mut input = base_input(GameMode::Dropshot);
    input.position = Vec3 { x, y, z: 500.0 };
    input.velocity = Vec3 {
        x: 0.0,
        y: 0.0,
        z: -1500.0,
    };
    input.angular_velocity = Vec3 {
        x: 0.3,
        y: -0.5,
        z: 0.7,
    };
    input.damage_side = -1;

    let mut prediction = new_prediction(GameMode::Dropshot);
    let full_tiles = vec![0u8; TOTAL_TILES];

    input.charge_level = 0;
    check_case(&mut prediction, &input, &full_tiles, 120);
    let low_charge_damage = damaged_tile_count(&prediction);

    input.charge_level = 2;
    check_case(&mut prediction, &input, &full_tiles, 120);
    let high_charge_damage = damaged_tile_count(&prediction);
    assert!(
        high_charge_damage > low_charge_damage,
        "high charge did not damage more tiles: {high_charge_damage} <= {low_charge_damage}"
    );

    let mut broken_tiles = full_tiles;
    broken_tiles[rlbot_index_for(0, tile_index)] = 2;
    input.charge_level = 0;
    let broken = check_case(&mut prediction, &input, &broken_tiles, 120);
    assert!(
        broken.last().unwrap().position.z < 0.0,
        "the ball did not fall through the broken tile: {}",
        broken.last().unwrap().position.z
    );
}

#[test]
fn ffi_configure_and_step_all_modes() {
    ensure_meshes();

    let modes = [
        (0, GameMode::Soccar),
        (1, GameMode::Heatseeker),
        (2, GameMode::Dropshot),
        (3, GameMode::Hoops),
        (4, GameMode::Snowday),
    ];
    let full_tiles = vec![0u8; TOTAL_TILES];

    for (mode_id, mode) in modes {
        let mut input = base_input(mode);
        input.position = Vec3 {
            x: 80.0,
            y: -1000.0,
            z: 800.0,
        };
        input.velocity = Vec3 {
            x: 80.0,
            y: -40.0,
            z: -200.0,
        };
        input.charge_level = 1;
        input.damage_side = -1;

        let tiles: &[u8] = if mode == GameMode::Dropshot {
            &full_tiles
        } else {
            &[]
        };
        let mut actual = vec![BallSlice::default(); 120];

        assert_eq!(
            rs_prediction_configure(mode_id),
            1,
            "configure failed for {mode:?}"
        );
        let written = unsafe {
            rs_prediction_step(
                &input,
                tiles.as_ptr(),
                tiles.len(),
                actual.as_mut_ptr(),
                actual.len(),
            )
        };
        assert_eq!(written as usize, actual.len(), "step failed for {mode:?}");

        let mut reference = Arena::try_new_with_config(ArenaConfig::new(mode)).unwrap();
        apply_input(&mut reference, mode, &input, tiles).unwrap();

        for (index, actual_slice) in actual.iter().enumerate() {
            reference.step_tick();
            let expected = ball_slice(reference.get_ball_state(), input.time, index);
            assert_slice_close(*actual_slice, expected, mode, index);
        }
    }

    assert_eq!(rs_prediction_configure(5), 0, "bad mode must fail");
    assert_eq!(rs_prediction_configure(u32::MAX), 0, "bad mode must fail");

    let mut out = BallSlice::default();
    let written = unsafe { rs_prediction_step(std::ptr::null(), std::ptr::null(), 0, &mut out, 1) };
    assert_eq!(written, 0, "a null input must fail");
}

#[test]
fn deactivation_time_survives_state_import() {
    ensure_meshes();

    let mut input = base_input(GameMode::Soccar);
    input.position = Vec3 {
        x: 0.0,
        y: 0.0,
        z: consts::ball::REST_Z,
    };
    input.velocity = Vec3::default();
    input.angular_velocity = Vec3::default();
    input.deactivation_time = 1.9;

    let mut arena = Arena::try_new_with_config(ArenaConfig::new(GameMode::Soccar)).unwrap();
    apply_input(&mut arena, GameMode::Soccar, &input, &[]).unwrap();

    assert_close(
        arena.get_ball_state().deactivation_time,
        input.deactivation_time,
        1e-6,
        "imported deactivation time",
    );
}

#[test]
fn deactivation_time_puts_a_slow_ball_to_sleep() {
    ensure_meshes();

    let mut input = base_input(GameMode::Soccar);
    input.position = Vec3 {
        x: 0.0,
        y: 0.0,
        z: consts::ball::REST_Z,
    };
    input.velocity = Vec3::default();
    input.angular_velocity = Vec3::default();
    input.kickoff_ticks = 1000;

    let mut arena = Arena::try_new_with_config(ArenaConfig::new(GameMode::Soccar)).unwrap();
    input.deactivation_time = 1.9;
    apply_input(&mut arena, GameMode::Soccar, &input, &[]).unwrap();
    for _ in 0..20 {
        arena.step_tick();
    }
    assert_eq!(
        arena.get_ball_state().activation_state,
        ActivationState::Sleeping,
        "an almost-expired timer did not put the ball to sleep"
    );

    input.deactivation_time = 0.0;
    apply_input(&mut arena, GameMode::Soccar, &input, &[]).unwrap();
    for _ in 0..20 {
        arena.step_tick();
    }
    assert_ne!(
        arena.get_ball_state().activation_state,
        ActivationState::Sleeping,
        "a fresh timer put the ball to sleep too early"
    );
}

#[test]
#[ignore = "runs a benchmark; use a release build for useful numbers"]
fn benchmark_720_tick_predictions() {
    ensure_meshes();

    let mut input = base_input(GameMode::Dropshot);
    input.position = Vec3 {
        x: 0.0,
        y: -1000.0,
        z: 800.0,
    };
    input.velocity = Vec3 {
        x: 150.0,
        y: -50.0,
        z: -100.0,
    };
    input.damage_side = -1;

    let tiles = vec![0u8; TOTAL_TILES];
    let mut prediction = new_prediction(GameMode::Dropshot);
    let mut out = vec![BallSlice::default(); MAX_PREDICTION_TICKS];

    for _ in 0..10 {
        prediction.predict(&input, &tiles, &mut out).unwrap();
    }

    let iterations = 200;
    let start = Instant::now();
    for _ in 0..iterations {
        prediction.predict(&input, &tiles, &mut out).unwrap();
    }
    let elapsed = start.elapsed();

    println!(
        "{iterations} predictions of {} ticks took {:?} ({:.3} ms each)",
        MAX_PREDICTION_TICKS,
        elapsed,
        elapsed.as_secs_f64() * 1000.0 / f64::from(iterations)
    );
}
