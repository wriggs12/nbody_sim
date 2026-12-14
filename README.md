# nbody_sim

A gravitational n-body simulator in Rust. It integrates Newtonian gravity with a symplectic leapfrog integrator, ships with a set of classic initial conditions (from a two-body orbit up to colliding star clusters), and writes position snapshots and conservation diagnostics for analysis or replay.

> **Status:** milestones M1, M2 and M5 of [PLAN.md](PLAN.md) are done: an O(n²) direct solver, Euler and leapfrog integrators, built-in scenarios, a headless CLI, and a real-time 3D visualizer. Parallelism and Barnes–Hut are planned next.

## Quick start

Requires a Rust toolchain that supports edition 2024 (Rust 1.85+).

```sh
cargo build --release

# List the built-in scenarios and their defaults
./target/release/nbody-cli scenarios

# Run a scenario file
./target/release/nbody-cli run --config scenarios/figure_eight.toml
```

Example output:

```text
figure_eight: 3 bodies, 63259 steps of dt = 0.001 (leapfrog integrator, softening 0)
done in 0.005 s (12359097 steps/s), t_end = 63.259
relative energy error: final 1.437e-13, max 5.892e-7 (sampled every 50 steps)
wrote 1266 frames to out/figure_eight.bin
wrote diagnostics to out/figure_eight_diag.csv
```

## Visualizer

`nbody-viz` runs a simulation live in a 3D window. Physics runs on its own thread at a steady simulated-time rate, and the renderer draws the newest state every frame, so a slow step never stalls the window.

```sh
cargo run --release -p nbody-viz                          # starts with plummer_collision
cargo run --release -p nbody-viz -- -s inner_solar_system
cargo run --release -p nbody-viz -- -s plummer -n 5000 --speed 2
```

| Input | Action |
|---|---|
| Drag / arrow keys | Orbit the camera |
| Wheel / `Q` `E` | Zoom |
| `F` | Reframe the camera |
| `Space` | Pause / resume |
| `S` or `.` | Pause and advance one step |
| `-` / `=` | Playback speed ×½ / ×2 |
| `R` | Reset to the initial conditions |
| `1`–`6` | Switch scenario (in the order `nbody-cli scenarios` lists them) |
| `C` | Colour by speed or by group |
| `[` / `]` | Smaller / larger points |
| `G` | Toggle the reference grid (the sim's z = 0 plane) |
| `H` | Toggle the controls help |

The HUD shows the scenario, n, sim time, fps, achieved steps/s, playback speed and the relative energy error.

- **Colouring:** collisions are coloured by cluster, and systems of 16 or fewer bodies get one colour per body. Larger systems are coloured by speed (blue → white → orange, normalised to the 95th-percentile speed).
- **Flags:** `--n`, `--seed`, `--integrator` and `--speed` apply throughout the session. `--dt` and `--softening` apply only to the starting scenario; scenarios you switch to use their own defaults.
- **Speed:** ×1 is a per-scenario pace (for example, a quarter of a year per second for the solar system). If the direct solver can't keep up, as with n = 5000, it runs as fast as it can, and the HUD's steps/s shows the actual rate.
- **Screenshots:** `--screenshot out.png --frames 300` renders 300 frames, saves the window to a PNG and exits.

## Scenarios

| Name | Description | Units |
|---|---|---|
| `two_body` | Circular binary (`m1`, `m2`, `separation`) | G = 1 |
| `figure_eight` | Chenciner–Montgomery three-body choreography, period ≈ 6.3259 | G = 1 |
| `inner_solar_system` | Sun, Mercury, Venus, Earth–Moon, Mars from J2000 mean elements | AU, M☉, yr (G = 4π²) |
| `plummer` | Plummer sphere in equilibrium (`n`) | N-body units |
| `plummer_collision` | Two Plummer spheres on an off-centre collision course (`n`, `separation`, `impact_parameter`, `approach_speed`). Bodies `0..n/2` start on the left. | N-body units |
| `uniform_cube` | Cold collapse of bodies at rest in a cube (`n`, `side`) | N-body units |

Every scenario is recentred to its centre-of-mass frame with zero net momentum. Random scenarios use a built-in seeded xoshiro256++ generator, so a given `seed` always produces the same bodies. Ready-to-run configs for each one are in [`scenarios/`](scenarios/).

## Usage

Configure a run with a TOML file, with flags, or both. Flags override values from the file.

```sh
# Pure flags
nbody-cli run --scenario plummer --n 10000 --steps 5000 --dt 0.01 --out out/plummer.bin --log out/plummer_diag.csv

# A file plus overrides
nbody-cli run --config scenarios/plummer_collision.toml --n 4000 --seed 7

# Print the fully resolved config (all defaults filled in) without running
nbody-cli run --config scenarios/plummer.toml --print-config
```

`--print-config` output is a valid config file, so you can save it to reproduce a run exactly.

### Config file

```toml
seed = 42

[scenario]
kind = "plummer"
n = 2000

[sim]
dt = 0.005
steps = 2000
softening = 0.05
integrator = "leapfrog"   # or "euler"
# g = 1.0                 # defaults to the scenario's natural units

[output]
snapshots = "out/plummer.bin"        # .csv for CSV, anything else binary
diagnostics = "out/plummer_diag.csv"
snapshot_every = 20
diagnostics_every = 20
```

Unknown keys are rejected. Any field you leave out gets a default: `dt` and `softening` come from the scenario, `steps` is 1000, and output intervals default to `steps / 100`. If you don't set an output path, nothing is written.

### `run` flags

| Flag | Purpose |
|---|---|
| `-c, --config <FILE>` | TOML config file |
| `-s, --scenario <NAME>` | Scenario name (replaces the config's `[scenario]` with its defaults) |
| `-n, --n <N>` | Body count, for scenarios that take one |
| `--seed <SEED>` | RNG seed for generated initial conditions |
| `--steps`, `--dt`, `--softening`, `--g` | Integration parameters |
| `--integrator <leapfrog\|euler>` | Integrator (leapfrog is the default) |
| `-o, --out <FILE>` | Snapshot output file |
| `--format <binary\|csv>` | Snapshot format, overriding the file extension |
| `-l, --log <FILE>` | Diagnostics CSV output |
| `--snapshot-every`, `--diagnostics-every` | Output intervals, in steps |
| `--print-config` | Print the resolved config and exit |
| `-q, --quiet` | Suppress progress output |

## Output formats

**Diagnostics CSV:** one row per sample, with columns:

```text
step,time,kinetic,potential,total,rel_energy_error,px,py,pz,lx,ly,lz
```

`rel_energy_error` is `(E − E₀) / |E₀|`. `p` is total linear momentum and `l` is total angular momentum.

**Binary snapshots** (version 1, little-endian):

```text
header:  magic   [u8; 8] = b"NBODYSNP"
         version u32     = 1
         n       u64     number of bodies
         masses  n × f64
frames:  step    u64
         time    f64
         pos     n × [f32; 3]
```

Frames have a fixed size, so the frame count follows from the file length. Positions are stored as `f32`, which is enough for plotting and replay but not for restarting a simulation. `nbody_io::SnapshotReader` reads these files back.

**CSV snapshots:** one row per body per frame: `step,time,id,x,y,z`.

## Physics

- Acceleration with Plummer softening ε:
  `a_i = G Σ_j m_j (r_j − r_i) / (|r_j − r_i|² + ε²)^{3/2}`
- `f64` throughout the core.
- **Leapfrog (kick–drift–kick)** is the default. It is symplectic and time-reversible, so energy error oscillates instead of drifting. **Euler** is included only as a baseline for comparison.
- **Direct solver:** O(n²) pairwise summation that uses Newton's third law to visit each pair once.

## Project layout

```text
crates/
├── nbody-core/   physics: bodies (SoA), force solvers, integrators, diagnostics, RNG, scenarios. No I/O.
├── nbody-io/     snapshot writers/reader and the diagnostics log
├── nbody-cli/    headless runner and TOML config handling
└── nbody-viz/    real-time 3D visualizer (macroquad)
scenarios/        example config for each built-in scenario
PLAN.md           roadmap and milestones
DESIGN.md         architecture, dependency graphs, and the math behind each part
```

`nbody-core` doesn't depend on any rendering or I/O crate, which keeps it easy to test and benchmark (and to compile to WASM later). Serde support is behind its `serde` feature.

## Testing

```sh
cargo test --release
```

Physics validation tests are in `crates/nbody-core/tests/`. They check:

- The two-body orbital period against the analytic `T = 2π√(a³/GM)`
- That leapfrog energy error stays bounded over 1000 eccentric orbits, and that Euler visibly drifts
- That total momentum is conserved to machine precision
- That the figure-eight orbit closes after one period

Use `--release`, because the physics tests are slow in debug builds.

## Roadmap

See [PLAN.md](PLAN.md) for details. In short:

- **M3:** parallelize the force computation with `rayon`, and add criterion benchmarks
- **M4:** Barnes–Hut octree solver (O(n log n))
- **M5:** ~~real-time 3D visualizer~~ (done; snapshot replay is still open)
- **M6:** Yoshida 4th-order integrator, adaptive timesteps, WASM, and GPU compute
