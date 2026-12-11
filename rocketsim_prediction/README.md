# rocketsim_prediction

C ABI ball prediction for RLBot. The crate uses RocketSim to predict up
to 720 future ball ticks. It owns one reusable arena with no cars. The
library contains the collision meshes.

## Build

```sh
cargo build -p rocketsim_prediction --release
```

The workspace build writes a shared library and a static archive to
`target/release/`. The build compresses the meshes in `collision_meshes/`
with DEFLATE. The library decompresses them on first use and does not read
mesh files at runtime.

To match the Linux release build, install nightly Rust with `rust-src` and run:

```sh
RUSTFLAGS=-Zlocation-detail=none cargo +nightly build -Z build-std=std,panic_abort \
  -p rocketsim_prediction --profile prediction-release --target x86_64-unknown-linux-gnu
```

The release profile uses one code generation unit, LTO, symbol stripping,
and aborts on panic. The nightly flags rebuild the standard library with
that profile and remove source locations from runtime diagnostics. On
Windows the workflow builds the static archive with the dynamic C runtime
for Native AOT. It builds the DLL with the static C runtime.

## Release and update Core

Push a new `rocketsim_prediction-vX.Y.Z` tag to publish a
[GitHub Release](https://github.com/VirxEC/rocketsim-utils/releases). The
workflow builds and tests Linux x64, Windows x64, and macOS arm64. It then
publishes the six library files and `SHA256SUMS` as release assets. A branch
push or a manual run produces only temporary workflow artifacts.
[Enable release immutability](https://docs.github.com/en/code-security/how-tos/secure-your-supply-chain/establish-provenance-and-integrity/prevent-release-changes)
in the repository settings to prevent changes to published release assets.

Download the assets for the exact release tag. Verify their hashes before
renaming or copying files:

```sh
sha256sum -c SHA256SUMS
```

On macOS, use `shasum -a 256 -c SHA256SUMS`. On Windows, use
`Get-FileHash -Algorithm SHA256 <file>` and compare the result with the entry
for that file. A matching hash confirms that the file has the same bytes
as the release asset listed in the manifest.

Copy the verified libraries into `RLBotCS/lib/rocketsim_prediction/` in Core:

| Core subdirectory | Shared library | Static release file |
| --- | --- | --- |
| `linux-x64/` | `librocketsim_prediction.so` | `librocketsim_prediction-linux-x64.a` |
| `win-x64/` | `rocketsim_prediction.dll` | `rocketsim_prediction.lib` |
| `osx-arm64/` | `librocketsim_prediction.dylib` | `librocketsim_prediction-osx-arm64.a` |

Rename both Unix archives to `librocketsim_prediction.a` in their respective
Core subdirectories. Core uses the shared library for development and the
static archive for Native AOT publish.

Run Core's tests. Record the release tag when you commit the binaries to
Core. Renaming an archive does not change its hash. To verify a copy in
Core, compare its hash with the entry for the original release file. Core
does not build or download the library.

## Collision meshes

The crate embeds the `.cmf` files in these workspace directories:

```text
collision_meshes/
  soccar/
  hoops/
  dropshot/
```

Soccar, Heatseeker, and Snowday share the `soccar/` meshes. The first
configuration loads all three sets from memory.

## ABI

The declarations are in `include/rocketsim_prediction.h`. Call
`rs_prediction_abi_version` before using the other functions. This version
of the ABI returns `2`.

### Configure

```c
int32_t rs_prediction_configure(uint32_t mode);
```

- `mode` is 0 for Soccar, 1 for Heatseeker, 2 for Dropshot, 3 for Hoops, and
  4 for Snowday.
- The return value is 1 on success and 0 on failure.
- Call the function again to switch modes.

### Step

```c
int32_t rs_prediction_step(
    const RsPredictionInput *in,
    const uint8_t *tiles,
    size_t tile_count,
    RsBallSlice *out,
    size_t out_len);
```

- The return value is the number of written slices. It is 0 on failure.
- Slice 0 is the first future tick. Slice times are `in->Time + (i + 1) / 120`.
- The maximum is 720 slices.
- `tiles` is the RLBot Dropshot tile list. Values are 0 (start), 1 (damaged),
  and 2 (broken). The list is ordered by y and then by x. Pass a count of 0 for
  other modes.
- The function clears persistent collision manifolds before each prediction.

## Input notes

- `Rotation` uses X for pitch, Y for yaw, and Z for roll. The values are
  radians. The code uses the RLBot ZYX convention.
- `TargetSide` and `DamageSide` are -1 for Blue, 0 for neither team, or +1
  for Orange.
- `ChargeLevel` uses the RLBot range 0 to 2. The code maps 0 to native charge
  level 1.
- `KickoffTicks` below 0 suppresses the Hoops and Dropshot kickoff launch. A
  value of 0 or more is the ball tick age at kickoff.
- `DeactivationTime` is the estimated number of seconds below RocketSim's
  sleep thresholds. Use `0` if the prior motion is unknown.

## Tests

```sh
cargo test -p rocketsim_prediction
cargo clippy -p rocketsim_prediction --all-targets
cargo +nightly fmt -p rocketsim_prediction --check
```

The tests use the embedded meshes. Run the optional benchmark in release mode:

```sh
cargo test -p rocketsim_prediction --release -- --ignored --nocapture
```

The differential tests compare the result with a separately stepped RocketSim
arena for Snowday, Hoops, and Dropshot. They cover a broken tile, Dropshot
charge levels, the Hoops kickoff launch, and the sleep timer. The release
benchmark reports the time per 720-tick Dropshot forecast. It does not
measure Core or TCP overhead.
