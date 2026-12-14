# N-Body Simulation in Rust — Implementation Plan

## Goal

A gravitational n-body simulator in Rust that:

1. Integrates Newtonian gravity accurately and stably (energy drift stays bounded over long runs).
2. Scales from a handful of bodies (solar system) to 10⁵+ bodies (galaxy collisions).
3. Offers both a headless CLI mode (for benchmarks and data output) and a real-time visualizer.

## Non-goals (for v1)

- Relativistic effects, collisions/merging, gas dynamics (SPH).
- GPU compute. It could come later, behind the same `ForceSolver` trait.
- Distributed or multi-node runs.

---

## Architecture

```
nbody_sim/
├── Cargo.toml              # workspace
├── crates/
│   ├── nbody-core/         # physics: no I/O, no graphics
│   │   └── src/
│   │       ├── lib.rs
│   │       ├── body.rs         # SoA particle storage
│   │       ├── vec3.rs         # or re-export glam::DVec3
│   │       ├── force/
│   │       │   ├── mod.rs      # trait ForceSolver
│   │       │   ├── direct.rs   # O(n²) brute force
│   │       │   └── barnes_hut.rs # O(n log n) octree
│   │       ├── integrator/
│   │       │   ├── mod.rs      # trait Integrator
│   │       │   ├── euler.rs    # baseline, for comparison only
│   │       │   ├── leapfrog.rs # velocity Verlet (KDK), the default
│   │       │   └── yoshida4.rs # 4th-order symplectic
│   │       ├── diagnostics.rs  # energy, momentum, angular momentum
│   │       ├── rng.rs          # seeded xoshiro256++
│   │       └── scenarios/      # initial conditions
│   ├── nbody-io/           # snapshot + diagnostics file formats
│   ├── nbody-cli/          # headless runner, TOML configs
│   └── nbody-viz/          # real-time renderer
├── benches/                # criterion benchmarks
└── tests/                  # integration / physics-validation tests
```

Keep `nbody-core` free of rendering and I/O dependencies so it stays easy to test, benchmark, and later compile to WASM.

### Key types

```rust
/// Structure-of-arrays for cache/SIMD friendliness.
pub struct Bodies {
    pub pos:  Vec<DVec3>,
    pub vel:  Vec<DVec3>,
    pub acc:  Vec<DVec3>,
    pub mass: Vec<f64>,
}

pub trait ForceSolver {
    /// Fill `bodies.acc` from current positions.
    fn compute_accelerations(&mut self, bodies: &mut Bodies, params: &SimParams);
}

pub trait Integrator {
    fn step(&mut self, bodies: &mut Bodies, solver: &mut dyn ForceSolver,
            params: &SimParams, dt: f64);
}

pub struct SimParams {
    pub g: f64,          // gravitational constant (1.0 in N-body units)
    pub softening: f64,  // ε, avoids singularity at r → 0
    pub theta: f64,      // Barnes–Hut opening angle (~0.5)
}
```

### Physics

- Acceleration on body *i*: `a_i = G Σ_j m_j (r_j − r_i) / (|r_j − r_i|² + ε²)^{3/2}`
- Use `f64` throughout core. Viz can downcast to `f32` for the GPU.
- Default integrator is **leapfrog KDK**: symplectic and time-reversible, so energy oscillates rather than drifting.
  - kick: `v += a·dt/2` → drift: `x += v·dt` → recompute `a` → kick: `v += a·dt/2`
- Units: N-body units (G = 1) for galaxy scenarios. AU / solar mass / year (G = 4π²) for the solar system.

---

## Dependencies

| Crate | Purpose |
|---|---|
| `glam` | `DVec3` math (SIMD-friendly) |
| `rayon` | data-parallel force computation |
| ~~`rand`~~ | replaced by a built-in seeded RNG (reproducible across versions) |
| `anyhow` | CLI error handling |
| `clap` | CLI argument parsing |
| `serde`, `serde_json` / `toml` | scenario config files |
| `criterion` (dev) | benchmarks |
| `approx` (dev) | float assertions in tests |
| `macroquad` **or** `bevy` / `wgpu` | visualization (see open decision below) |

---

## Milestones

### M1: Skeleton and direct solver
- [x] Workspace with `nbody-core` and `nbody-cli` (`nbody-viz` comes in M5).
- [x] `Bodies` SoA struct, `SimParams`.
- [x] `DirectSolver`: O(n²) pairwise with softening. Exploit Newton's 3rd law in the serial version (half the pairs).
- [x] Euler and leapfrog integrators.
- [x] `diagnostics`: total kinetic + potential energy, linear momentum, angular momentum.
- [x] **Tests**
  - Two-body circular orbit: the period matches analytic `T = 2π√(a³/GM)` within tolerance.
  - Leapfrog energy error stays bounded over 1000 orbits (e = 0.5, 1000 steps/orbit: peak ≈ 1.05e-4, identical in the first and last 10 orbits). Euler visibly drifts, which confirms the test catches drift.
  - Total momentum is conserved to machine precision.
  - Figure-eight three-body orbit closes after one period.

### M2: Scenarios and CLI
- [x] Initial conditions (`Scenario` enum in `nbody-core`, serde behind the `serde` feature):
  - Two-body circular / figure-eight three-body (Chenciner–Montgomery choreography, a good stability test)
  - Inner solar system (Standish J2000 mean elements, AU / M☉ / yr)
  - Plummer sphere in standard N-body units (Aarseth–Hénon–Wielen sampling)
  - Two colliding Plummer spheres (first n/2 bodies are the left cluster)
  - Uniform random cube (cold collapse)
- [x] Recentre to the center-of-mass frame and zero net momentum.
- [x] `nbody-cli run --scenario plummer --n 10000 --steps 5000 --dt 0.01 --out out.bin`, plus `nbody-cli scenarios` to list them.
- [x] Output (`nbody-io` crate): snapshots as binary (`f32` positions, format documented in `snapshot.rs`, with a reader for replay) or CSV, plus a CSV diagnostics log.
- [x] Scenario files in TOML (`scenarios/*.toml`), flags override them, and `--print-config` emits the fully resolved config so any run can be reproduced.
- Built-in xoshiro256++ RNG instead of `rand`, so a seed gives the same bodies across dependency upgrades.

### M3: Parallelism and performance
- [ ] Parallelize `DirectSolver` with `rayon` (`par_iter_mut` over `acc`; drop the 3rd-law trick to avoid write races).
- [ ] Criterion benchmarks: direct solver at n = 1k, 5k, 20k, serial vs. parallel.
- [ ] Profile (`cargo flamegraph`). Consider explicit SIMD (`std::simd` or `wide`) on the inner loop if it pays off.
- [ ] `[profile.release]`: `lto = "fat"`, `codegen-units = 1`, and `target-cpu=native` via `.cargo/config.toml`.

### M4: Barnes–Hut (O(n log n))
- [ ] Octree stored as a flat `Vec<Node>` arena (indices, not `Box` pointers) for cache locality. Rebuild every step.
- [ ] Each node stores: bounding cube center/half-width, total mass, center of mass, child indices (or a leaf body index).
- [ ] Traversal with opening criterion `s / d < θ`. Parallel traversal over bodies with `rayon` (tree is read-only during force pass).
- [ ] Optional: sort bodies along a Morton (Z-order) curve before building for better locality.
- [ ] **Tests**
  - θ = 0 reproduces `DirectSolver` exactly (within float tolerance).
  - For θ = 0.5, RMS relative force error vs. direct is < ~1% on a Plummer sphere.
  - Benchmark crossover point where BH beats direct.

### M5: Visualization
- [x] Real-time 3D point rendering with orbit camera (mouse drag and zoom). `nbody-viz` crate, macroquad, camera-facing sprites in a custom additive material.
- [x] Run the simulation on a separate thread from rendering. The sim thread steps at a per-scenario simulated-time rate, drops backlog when the solver can't keep up, and publishes the newest frame to a latest-wins slot.
- [x] Color by speed or by initial group (for collisions). Additive blending gives a nice galaxy look.
- [x] HUD: n, fps, sim time, steps/sec, relative energy error.
- [x] Controls: pause, step, speed ×½/×2, reset, switch scenario (keys 1–6).
- [ ] Optional: replay snapshot files written by the CLI.

### M6: Polish and extras (pick as desired)
- [ ] Yoshida 4th-order integrator; compare energy error vs. cost against leapfrog.
- [ ] Adaptive / block timesteps for close encounters.
- [ ] Trails for small-n scenarios.
- [ ] WASM build of `nbody-viz` for the browser.
- [ ] GPU compute (wgpu compute shader) direct solver for n ≈ 10⁵–10⁶.
- [ ] Fast Multipole Method as a third `ForceSolver`.

---

## Testing strategy

- **Unit tests** in `nbody-core` for vector math, tree construction (mass/COM of root equals the system totals), and each integrator's single step against a hand-computed result.
- **Physics validation tests** (in `tests/`): conservation laws, analytic orbits, and solver equivalence. These are the real correctness signal.
- **Benchmarks** tracked over time with criterion to catch perf regressions.
- CI: `cargo fmt --check`, `cargo clippy -- -D warnings`, `cargo test --release` (physics tests are slow in debug).

## Risks and mitigations

| Risk | Mitigation |
|---|---|
| Close encounters blow up energy | Softening ε, smaller dt, later adaptive timestepping |
| Barnes–Hut bugs are subtle (wrong but plausible output) | θ = 0 equivalence test, force-error test vs. direct |
| Rendering couples to sim speed | Decouple threads; send position snapshots over a channel / double buffer |
| Float accumulation error in energy sums | Use `f64`; Kahan or pairwise summation for diagnostics |

## Open decisions

1. **Renderer:** `macroquad` is fastest to get running and simplest. `bevy` is heavier but has a rich ecosystem. Raw `wgpu` gives the most control and is needed for GPU compute later. **Recommendation:** start with `macroquad` for M5, and move to `wgpu` only if M6 GPU work happens.
2. **Vector math:** `glam` (recommended, fast, simple) vs. `nalgebra` (more general, heavier).
3. **Snapshot format:** a simple custom binary format is fine for now. Use HDF5 only if interop with analysis tools such as Python/yt is wanted.

## Suggested first session

1. `cargo new` workspace + `nbody-core`.
2. Implement `Bodies`, `DirectSolver`, `Leapfrog`, and energy diagnostics.
3. Write the two-body orbit test and the energy-conservation test, and get them green.
4. Tiny `main` that prints energy error every 100 steps for the figure-eight three-body orbit.
