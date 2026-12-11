---
name: update-rocketsim
description: Use when a new rocketsim crate version is published. Syncs the physics copies in air_sim, ball_sim, drive_sim, and turn_sim to match the new RocketSim release, then verifies with parity tests.
---

# Update utils after a RocketSim release

The utils (`air_sim`, `ball_sim`, `drive_sim`, `turn_sim`) are intentionally
simplified, faster re-implementations of RocketSim physics, not wrappers.
Every RocketSim release can change behavior, so each util with copied logic
must be diffed and re-synced. `ball_sim_cpp` is FFI over `ball_sim` and has no
direct `rocketsim` dependency — it never needs changes here.

## 1. Find the current pin and the new version

```sh
grep -rn 'rocketsim =' --include="Cargo.toml" . | grep -v target
```

Pins live in the `[dev-dependencies]` of `air_sim`, `ball_sim`, `drive_sim`,
and `turn_sim` (used only by parity tests), plus an exact `=x.y.z` pin in the
`[dependencies]` of `rocketsim_prediction` (it uses RocketSim directly, so its
bump is mechanical). `Cargo.lock` is gitignored.

## 2. Diff the upstream crates

Download the old and new `.crate` files from
`https://crates.io/api/v1/crates/rocketsim/<version>/download` into a scratch
dir **outside the repo** (e.g. `/tmp/opencode/rsdiff`), unpack each with
`tar xzf ... --strip-components=1`, then compare:

```sh
diff -rq <old> <new> | grep -v -e Cargo -e README -e cargo_vcs
```

Incremental diffs (`old→new` only) are what matter. Ignore `Cargo.toml`
(version bump), `README.md`, and `.cargo_vcs_info.json`.

## 3. Map changed upstream files to utils

| Upstream file | Util | Notes |
|---|---|---|
| `src/sim/car/tick.rs` | `drive_sim` + `air_sim` car tick | Tick-start quantized position/velocity/basis, `TickRotation`, `CarTickConfig`, force sum order, boost cost/recharge, gravity force, reproject timing |
| `src/sim/car/base.rs` driving (boost, force sum, tick start) | `drive_sim/src/sim/car/base.rs` | Single car, always grounded; `wheels_with_contact` is `[bool; 4]` |
| `src/sim/car/base.rs` air torque / flip / air throttle | `air_sim/src/sim/car/base.rs` | No wheels/ground; `update_double_jump_or_flip` is the dodge source |
| `src/sim/car/wheels.rs` driving (`update_wheel_controls`, `sticky_force`) | `drive_sim/src/sim/car/wheels.rs` | Single car, always grounded; stock steering degrees, quantized steer cache |
| `src/sim/car/air_control.rs`, `inertia.rs` | `air_sim` + `turn_sim` | Torque units/order, `apply_world_torques` sum, world inertia round trip |
| `src/sim/car/setup.rs` | `drive_sim` car construction | Padded hitbox, `wheel_setup` axle-height quantization, stock geometry |
| `src/sim/car/base.rs` turn torque | `turn_sim/src/lib.rs` | Pure rotation; no flip/pitch-lock state (parity fixture sets `flip_time` past `PITCHLOCK_EXTRA_TIME`). Mirrors the per-tick car `ang_vel` quantization and inertia round trip |
| `src/sim/quantize.rs`, `src/sim/car/car_controls.rs` input helpers | `sim/quantize.rs` + `car_controls.rs` in each util | Copy verbatim (see rules below) |
| `src/sim/ue3.rs` + `sim/ue3/quaternion.rs`, `src/shared/math.rs` + `shared/ucrt_math*` | helpers in each util that needs them | Engine rotator/sine-table helpers, `dodge_direction`, `quat_axes`, `quat_rotate`, engine `sinf`/`cosf`/`powf`/`atan2f` |
| `src/sim/car/car_controls.rs` | `air_sim/.../car_controls.rs` | Only `pyr()`/`with_pyr()`-style API changes apply; `drive_sim`/`turn_sim` have reduced controls without `pyr` |
| `src/sim/boost_pad/base.rs`, `boost_pad_grid.rs` | `drive_sim/src/sim/boost_pad/` | Only util with boost pads; port the swept-cylinder membership and quantized end-position reuse |
| `src/sim/ball/base.rs`, `src/sim/arena/base.rs`, `src/sim/arena/planes.rs`, `src/sim/phys_state.rs` | `ball_sim/...` | Ball round-trip import, Heatseeker tick-start motion, plane contact frames + goal floors, manifold clear/count APIs, kickoff launch checks the quantized position |
| `src/sim/consts.rs` | each util's `consts` | Utils keep intentional subsets — only port values they actually use |
| `src/bullet/.../vehicle_rl.rs` reorderings | usually N/A | `drive_sim` has a simplified floor-only SIMD vehicle with no ground-stick/pushback/dynamic bodies; `ball_sim` has its own dispatcher |
| `src/bullet/linear_math/transform_util.rs`, `game_rotation.rs`, `util.rs` | `air_sim` + `drive_sim` rigid bodies | Orientation integrates from matrix basis columns with engine trig and optional FMA; `cross_unfused`; `world_inverse_inertia` |
| `src/bullet/dynamics/simulation_island_manager.rs` | `ball_sim/.../dispatch/collision_world.rs` | One dynamic body means every island key is equal, but RocketSim still sorts `active_manifolds`; port the equal-key permutation or long runs drift |
| `src/bullet/collision/broadphase/axis_sweep.rs`, `grid_broadphase.rs`, `overlapping_pair_cache.rs` | `ball_sim/.../broadphase/` | Port pair insertion/removal order and exact plane bounds; a single ball still resolves multiple static pairs in a stable order; retain no static-static pair, and dispatch only pairs that involve the ball |
| `src/bullet/collision/shapes/static_plane_shape.rs`, `dispatch/convex_plane_collision_alg.rs` | `ball_sim/...` | Plane contact frames, ray normals/fractions, bounded goal floors, `contains_contact` |
| `src/bullet/collision/shapes/triangle_shape.rs` | `ball_sim/...` | Triangle normal uses unfused cross and `1 / length`; face containment uses unfused cross |
| `src/base.rs` Soccar mesh ordering and goal local frames | `ball_sim/src/base.rs` | Sort Soccar meshes by `GameMode::soccar_component_order`; goal meshes need the 0.4.1 local frame table or contacts shift |
| demolish/respawn, 3-wheel configs, `is_on_ground` flows | N/A | Utils have no demos, no jumping off ground (`drive_sim`), no air-to-ground transitions (`air_sim`) |
| ball sleeping / activation | N/A | `ball_sim` stays always-active. A sleeping ball has zero velocity, so a caller must not step it |

Past examples: 0.2.6 added input quantization (throttle/steer/pyr through
`quantize_axis_inputs`, `pyr(): Vec3→Vec3A`); 0.2.7 replaced suspension consts
with per-body `suspension_strengths()` and reworked dodge-dir computation;
0.2.5 fixed the boost-pad AABB to use `cyl_radius`; 0.2.12 quantized the dodge
deadzone check and pitch-cancel input, dropped `has_flipped` from the pitch
lock, made `flip_time` advance while inactive, and stopped converting
`ang_vel` through UU for quantization. 0.3.7 moved wheel logic to
`sim/car/wheels.rs`, applied target mass-scaled impulse grouping to air,
jump, dodge, auto-flip, and boost forces, used the tick-start quantized body
quaternion for force directions, made wheel friction use the quantized
throttle, rounded the backward dodge X scale before the speed ratio, and
integrated orientation from matrix basis columns. 0.4.0 split the car into
`tick.rs`, `wheels.rs`, `air_control.rs`, `inertia.rs`, `setup.rs`, and
`contacts.rs`; stored boost as an internal 0..1 amount; added stock geometry
padding/axle quantization; moved car gravity into the force sum; and replaced
the ue3 backends with engine rotator math. 0.4.1 removed the math backends
(engine scalar math is unconditional), added the ucrt math module, summed
world torques before one inertia/tick conversion, changed wheel and torque
order, added exact stock steering degree curves, tick-start quat snapping,
Soccar plane contact frames and goal floors, goal mesh local frames, and the boost-pad swept-cylinder sampler. 0.4.2 forced the effective wheel throttle to `1.0` when boost is held on ground with boost left (wheel drive, friction, sticky, auto-roll; air keeps the quantized throttle), and made the Dropshot/Hoops kickoff launch check use the quantized ball position. 0.4.3 stopped retaining static-static broadphase pairs. It also skipped pairs without the ball at dispatch. The other 0.4.3 changes were doc-only.

## 4. Port rules

- Copy upstream logic **verbatim**, including doc comments and `f32` operation
  order. Never "simplify" rounding or reorder arithmetic — utils must be
  bit-parity with RocketSim, and 1-ulp differences are real (e.g. per-body
  suspension values like 35.735 vs the old 35.75 const).
- Known invariants (re-verify against the diff, don't assume): since 0.3.7
  the sticky gate uses **quantized** throttle; since 0.4.2 held boost on
  ground with boost left forces the effective wheel throttle to `1.0` for
  wheel drive, wheel friction, sticky force, and auto-roll, while air forces
  keep the quantized throttle (`drive_sim` is always grounded, `air_sim`
  never is); boost always
  uses the ground acceleration and tick-start body quaternion; since 0.4.1
  car forces (sticky, boost, air throttle, jump, gravity) are summed before
  one `(total_force * inv_mass) * dt`; car gravity is part of that sum, not
  world gravity; tick-start quaternions come from `tick_start_quat(basis)`,
  not the stored quaternion; torque paths sum world torques before the
  inertia/tick conversion; stock steering uses degree curves and converts to
  radians after the steer scale; boost is stored as an internal 0..1 amount
  and the public value is `amount * 100`; wheel impulses use array order and
  `cross_unfused`; orientation uses basis-column integration with engine
  `sinf`/`cosf` and the FMA path; since 0.2.12 the dodge deadzone uses the
  same quantized `dodge_input` as the dodge vector (older releases checked
  raw inputs); car `ang_vel` is quantized in BT without a UU round trip;
  `quantize_axis_inputs` (`.round()`) and `quantize_axis_input`
  (`round_ties_even`) are byte-equivalent by construction (the `>> 1` folds
  the tie difference away).
- Distinguish real drift from intentional simplifications: if a util lacks the
  concept entirely (demos, dynamic-body contacts, 3 wheels), it's N/A. If it
  has the concept with copied code, it must match.
- `drive_sim`'s `Arena` hardcodes `CarBodyConfig::OCTANE`; per-body changes
  still apply via the shared formula since inputs (axle offsets, mass) match
  upstream exactly.

## 5. Bump, then verify

```sh
sed -i 's/rocketsim = "<old>"/rocketsim = "<new>"/' air_sim/Cargo.toml turn_sim/Cargo.toml ball_sim/Cargo.toml drive_sim/Cargo.toml
sed -i 's/version = "=<old>"/version = "=<new>"/' rocketsim_prediction/Cargo.toml
cargo update -p rocketsim
cargo test --workspace
cargo clippy --workspace --all-targets
cargo +nightly fmt --check
```

`rustfmt.toml` uses nightly-only options, so stable `cargo fmt` silently
skips them — always use `cargo +nightly fmt`.

A bump-only run first is diagnostic: failures pinpoint real drift
(e.g. `turning_drive_parity` caught the 0.2.6 steer quantization).

## 6. Prove parity on edge cases with a throwaway harness

Repo parity tests use round inputs that often quantize to themselves. Build a
temporary crate in the scratch dir (never in the repo) depending on the util
by path plus the new `rocketsim`, using **fractional** inputs that exercise
the change (throttle 0.37, steer 0.63, cancelling yaw/roll like `yaw=0.5,
roll=-0.5`, partial-throttle-plus-boost). Harness gotchas:

- RocketSim arenas spawn a ball and `air_sim` has none: park it away with
  `set_ball_state` (e.g. `(0, 5000, 1900)`) or the car will "collide" with it.
- `air_sim` has no ground plane either: keep checks above ground-contact
  altitude (~130 ticks max from z=500) or divergence is a harness artifact.
- `drive_sim` needs no meshes but RS init needs `collision_meshes/`; use the
  absolute repo path since the harness runs from the scratch dir.
- Prove sensitivity: `git stash` the util fix, show the harness fails
  (e.g. vel diff 1.86 at tick 0 for the 0.2.7 dodge change), `git stash pop`,
  show it passes.

Clean up the scratch dir when done. Do not commit harness code.
