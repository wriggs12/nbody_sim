# nbody_sim design

How the simulator is put together, and the physics and numerics behind each part. For usage, see [README.md](README.md). For the roadmap, see [PLAN.md](PLAN.md).

Last updated: 2026-11-27.

## Contents

1. [Overview](#1-overview)
2. [Architecture and dependency graphs](#2-architecture-and-dependency-graphs)
3. [Core data model](#3-core-data-model)
4. [Gravity and the direct solver](#4-gravity-and-the-direct-solver)
5. [Time integration](#5-time-integration)
6. [Diagnostics and conservation laws](#6-diagnostics-and-conservation-laws)
7. [Initial conditions](#7-initial-conditions)
8. [The CLI pipeline](#8-the-cli-pipeline)
9. [The visualizer](#9-the-visualizer)
10. [Testing strategy](#10-testing-strategy)
11. [Limitations and roadmap](#11-limitations-and-roadmap)

---

## 1. Overview

nbody_sim integrates Newtonian gravity for anywhere from 2 to about 10⁴ point masses. It runs either headless, writing snapshots and diagnostics to disk, or live in a 3D window. A symplectic leapfrog integrator keeps the energy error bounded: it oscillates instead of drifting. Every run is reproducible from its seed.

| Area | Status |
|---|---|
| O(n²) direct solver, Euler and leapfrog, diagnostics (M1) | Done |
| Scenarios, TOML/flag CLI, binary/CSV output (M2) | Done |
| Real-time 3D visualizer (M5) | Done, except snapshot replay |
| Parallel forces, benchmarks (M3) | Not started |
| Barnes–Hut O(n log n) solver (M4) | Not started |
| Higher-order or adaptive integrators, GPU, WASM (M6) | Not started |

**Design rules:**
- `nbody-core` does no I/O and no graphics, which keeps the physics easy to test, benchmark, and later compile to WASM.
- The core uses `f64` everywhere. Rendering and snapshots downcast to `f32` only at the edges.
- Force solvers and integrators sit behind traits, so a Barnes–Hut solver or a 4th-order integrator can drop in without touching callers.
- Randomness comes from an in-tree PRNG, so a seed means the same bodies across dependency upgrades.

---

## 2. Architecture and dependency graphs

### 2.1 Crate graph

The workspace has four crates. Arrows point from a crate to what it depends on.

```mermaid
graph TD
    cli["<b>nbody-cli</b><br/>headless runner<br/>TOML config"]
    viz["<b>nbody-viz</b><br/>real-time 3D window"]
    io["<b>nbody-io</b><br/>snapshots + diagnostics log"]
    core["<b>nbody-core</b><br/>physics: bodies, solvers,<br/>integrators, scenarios"]

    glam034["glam 0.34<br/>(DVec3 math)"]
    serde["serde"]
    toml["toml"]
    clap["clap"]
    anyhow["anyhow"]
    mq["macroquad 0.4<br/>(brings its own glam 0.27)"]

    cli --> core
    cli --> io
    cli --> clap
    cli --> anyhow
    cli --> serde
    cli --> toml
    io --> core
    viz --> core
    viz --> clap
    viz --> mq
    core --> glam034
    core -. "optional,<br/>feature = serde" .-> serde

    classDef ours fill:#e8f0fe,stroke:#4a6fd1;
    class cli,viz,io,core ours;
```

Notes:
- **`nbody-core` is the only crate the others share.** It has one required dependency, `glam`. `serde` is optional, behind the `serde` feature. `nbody-cli` turns that feature on so `Scenario` can be deserialised from TOML, while `nbody-viz` leaves it off.
- **`nbody-viz` never touches `nbody-io`.** It reads the simulation's state in memory rather than from files.
- **There are two glam versions.** Core uses glam 0.34, and macroquad pins glam 0.27. They never meet: the visualizer converts positions to plain `[f32; 3]` arrays on the simulation thread, and the renderer builds macroquad vectors from those.
- **Release profile:** `lto = "fat"` and `codegen-units = 1`, which matters for the O(n²) inner loop.

### 2.2 Module graph inside `nbody-core`

```mermaid
graph LR
    lib["lib.rs<br/>(re-exports)"]
    body["body.rs<br/>Bodies (SoA)"]
    params["params.rs<br/>SimParams"]
    force["force/<br/>ForceSolver trait<br/>DirectSolver"]
    integ["integrator/<br/>Integrator trait<br/>Euler, Leapfrog"]
    diag["diagnostics.rs<br/>energy, p, L"]
    rng["rng.rs<br/>xoshiro256++"]
    scen["scenarios/<br/>Scenario enum<br/>basic, solar, cluster"]

    lib --> body & params & force & integ & diag & rng & scen
    force --> body & params
    integ --> force & body & params
    diag --> body & params
    scen --> body & rng
```

The dependency order is strict, with no cycles: `body`/`params` → `force` → `integrator`. `scenarios` only *produces* `Bodies`. It knows nothing about solvers or integrators.

### 2.3 Runtime data flow

Both front ends drive the same core loop. They differ in what happens to each state.

```mermaid
graph LR
    subgraph inputs
        toml["scenario .toml"] --> cfg
        flags["CLI flags"] --> cfg
        cfg["ConfigFile → RunConfig"]
    end
    cfg --> build["Scenario::build(seed)"]
    vflags["viz flags / keys 1–6"] --> vsetup["Setup"] --> build2["Scenario::build(seed)"]

    build --> loop1["integrator.step()<br/>× steps"]
    loop1 --> snap["BinarySnapshotWriter /<br/>CsvSnapshotWriter"]
    loop1 --> dlog["DiagnosticsLog (CSV)"]

    build2 --> simthread["sim thread:<br/>step at real-time rate"]
    simthread -- "latest Frame<br/>(Mutex&lt;Option&gt;)" --> render["render thread:<br/>camera, sprites, HUD"]
    render -- "Command channel" --> simthread
```

---

## 3. Core data model

### 3.1 `Bodies`: structure of arrays

```rust
pub struct Bodies {
    pub pos:  Vec<DVec3>,
    pub vel:  Vec<DVec3>,
    pub acc:  Vec<DVec3>,
    pub mass: Vec<f64>,
}
```

Each field is a separate contiguous array, and all four always have the same length. This suits the hot loops, which each read only one or two fields:
- the force pass reads `pos` and `mass` and writes `acc`
- the leapfrog kick touches `vel` and `acc`
- the drift touches `pos` and `vel`

Structure-of-arrays keeps each loop streaming through memory it actually uses, and leaves the door open for SIMD.

`acc` is part of the state, not scratch space. Leapfrog reuses the accelerations from the end of one step at the start of the next (§5.2).

`recenter()` moves the system into its centre-of-mass frame:

$$
\mathbf R = \frac{\sum_i m_i \mathbf x_i}{M}, \qquad
\mathbf V = \frac{\sum_i m_i \mathbf v_i}{M}, \qquad
\mathbf x_i \leftarrow \mathbf x_i - \mathbf R,\quad \mathbf v_i \leftarrow \mathbf v_i - \mathbf V .
$$

Every scenario calls it, so total momentum starts at zero and the system stays centred on the origin. The camera and the diagnostics both rely on that.

### 3.2 `SimParams`

| Field | Meaning | Typical values |
|---|---|---|
| `g` | Gravitational constant | 1 (N-body units), 4π² (AU, M☉, yr) |
| `softening` | Plummer softening length ε | 0 for few-body runs, 0.05 for clusters |
| `theta` | Barnes–Hut opening angle | 0.5 (unused until M4) |

### 3.3 The two traits

```rust
pub trait ForceSolver {
    /// Overwrite bodies.acc with accelerations at the current positions.
    fn compute_accelerations(&mut self, bodies: &mut Bodies, params: &SimParams);
}

pub trait Integrator {
    fn step(&mut self, bodies: &mut Bodies, solver: &mut dyn ForceSolver,
            params: &SimParams, dt: f64);
}
```

The integrator owns the *time-stepping scheme* and the solver owns the *physics*, so the two can be paired freely. Both take `&mut self` so that implementations can keep state: leapfrog caches whether `acc` is valid, and a future Barnes–Hut solver will keep its tree arena between steps.

---

## 4. Gravity and the direct solver

### 4.1 The softened force law

The acceleration on body *i* is

$$
\mathbf a_i = G \sum_{j \ne i} m_j \,
\frac{\mathbf x_j - \mathbf x_i}{\left(\lvert \mathbf x_j - \mathbf x_i \rvert^2 + \varepsilon^2\right)^{3/2}} .
$$

With ε = 0 this is exact Newtonian gravity. With ε > 0 it is the force between two *Plummer spheres* of scale ε, which has two effects:

- **No singularity.** As r → 0 the pair force goes to 0 instead of ∞, so a close encounter between two particles can't produce an enormous kick that wrecks a fixed-timestep run.
- **Collisionless behaviour.** In a cluster each particle stands for many stars. Softening suppresses the spurious two-body scattering that a small n would otherwise exaggerate.

The cost is a bias at separations of about ε or less, where forces are weaker than Newton's. Few-body scenarios therefore default to ε = 0 and the clusters to ε = 0.05 (about 5% of the virial radius).

The softened force derives from the potential

$$
\Phi_{ij} = -\frac{G\, m_i m_j}{\sqrt{r_{ij}^2 + \varepsilon^2}},
$$

which the diagnostics use (§6). The force and the potential must match, or energy "conservation" would be measured against the wrong Hamiltonian.

### 4.2 `DirectSolver`

```text
acc ← 0
for i in 0..n:
    ai ← 0
    for j in i+1..n:
        d      = x_j − x_i
        r2     = |d|² + ε²
        inv_r3 = 1 / (r2 · √r2)
        ai     += m_j · inv_r3 · d        // pull on i toward j
        acc[j] −= m_i · inv_r3 · d        // equal and opposite pull on j
    acc[i] += ai
acc ← G · acc
```

- **Newton's third law** halves the work: each pair is visited once, for n(n−1)/2 interactions instead of n(n−1). The shared factor `inv_r3` is computed once per pair.
- **Exact momentum conservation.** Each pair adds equal and opposite contributions m_i·m_j·(…)d to the total force, so the net force cancels to rounding error. A test checks this (§10).
- **G is applied once at the end**, which saves a multiply per pair.
- **Cost.** At n = 2000 that's about 2×10⁶ pairs per step, and the serial loop runs about 300 steps/s in the visualizer. At n = 5000, with 12.5×10⁶ pairs, it drops to about 56 steps/s. M3 parallelises this loop with rayon by dropping the third-law trick: each `acc[i]` then has one writer, so there are no write races.
- **Edge case.** With ε = 0, two bodies at the same position give 0/0 = NaN. Only the many-body scenarios can produce coincident bodies, and they all use ε > 0.

---

## 5. Time integration

Both integrators advance the state by a fixed dt. They differ in *order* and, more importantly, in *structure*.

### 5.1 Explicit Euler (baseline only)

$$
\mathbf x_{n+1} = \mathbf x_n + \mathbf v_n\,\Delta t, \qquad
\mathbf v_{n+1} = \mathbf v_n + \mathbf a(\mathbf x_n)\,\Delta t .
$$

Euler is first order: its global error is O(Δt). It is also **not symplectic**: it doesn't preserve phase-space volume or any nearby conserved energy. For a harmonic oscillator each step multiplies the energy by exactly 1 + ω²Δt², and Kepler orbits likewise spiral outward as energy drifts steadily. It is kept only so that a test can show the energy check would catch a non-conservative scheme.

### 5.2 Leapfrog: kick–drift–kick (the default)

$$
\begin{aligned}
\mathbf v_{n+1/2} &= \mathbf v_n + \tfrac{\Delta t}{2}\,\mathbf a(\mathbf x_n) &&\text{(kick)}\\
\mathbf x_{n+1} &= \mathbf x_n + \Delta t\,\mathbf v_{n+1/2} &&\text{(drift)}\\
\mathbf v_{n+1} &= \mathbf v_{n+1/2} + \tfrac{\Delta t}{2}\,\mathbf a(\mathbf x_{n+1}) &&\text{(kick)}
\end{aligned}
$$

This is velocity Verlet.

**Why it works.** Split the Hamiltonian into kinetic and potential parts, H = T(**v**) + V(**x**). Each part alone can be integrated *exactly*:
- under V alone, positions are frozen and velocities change by **a**Δt (the kick)
- under T alone, velocities are frozen and positions change by **v**Δt (the drift)

Each exact sub-flow is a symplectic map, and a composition of symplectic maps is symplectic. The symmetric arrangement (½ kick, drift, ½ kick) also makes the scheme time-reversible and second order.

**What symplectic buys you.** Backward error analysis shows that a symplectic integrator *exactly* conserves a nearby "shadow" Hamiltonian

$$
\tilde H = H + \Delta t^2 H_2 + \mathcal O(\Delta t^4).
$$

The trajectory stays on a level set of H̃, so the true energy H can only wander within a band of width O(Δt²) around its starting value. It oscillates, peaking at periapsis passages, and does not grow over time. Euler conserves no such quantity, so its error accumulates. The 1000-orbit test (§10) shows exactly this: leapfrog's peak error is about 1.05×10⁻⁴ in both the first 10 orbits and the last 10, while Euler drifts.

**One force evaluation per step.** The closing kick needs **a**(**x**ₙ₊₁), which is also what the next step's opening kick needs. `Leapfrog` keeps the accelerations in `bodies.acc` with an `acc_valid` flag, and only the very first step computes forces twice. Anything that changes the state from outside (new bodies, new parameters) must call `Leapfrog::reset()`. The CLI and the visualizer avoid the issue by building a fresh integrator for each run.

**Timestep choice.** Scenario defaults aim at roughly 1000 steps per characteristic time:

| Scenario | Default dt | Reasoning |
|---|---|---|
| `two_body` | T_Kepler / 1000 | 1000 steps per orbit |
| `figure_eight` | 10⁻³ | period 6.326 → about 6300 steps per period |
| `inner_solar_system` | 5×10⁻⁴ yr | Mercury's 0.24 yr orbit → about 480 steps per orbit |
| `plummer`, `plummer_collision` | 5×10⁻³ | crossing time 2√2 ≈ 2.83 → about 570 steps |
| `uniform_cube` | 2×10⁻³ | free-fall time ≈ 1.53 → about 770 steps |

---

## 6. Diagnostics and conservation laws

`Diagnostics::measure` computes the four quantities an isolated gravitating system conserves:

$$
\begin{aligned}
K &= \tfrac12 \sum_i m_i \lvert \mathbf v_i\rvert^2 \\
W &= -G \sum_{i<j} \frac{m_i m_j}{\sqrt{r_{ij}^2+\varepsilon^2}} \\
E &= K + W \\
\mathbf p &= \sum_i m_i \mathbf v_i \\
\mathbf L &= \sum_i \mathbf x_i \times m_i \mathbf v_i
\end{aligned}
$$

The headline accuracy metric is the relative energy error

$$
\delta E(t) = \frac{\lvert E(t) - E_0\rvert}{\lvert E_0\rvert},
$$

which falls back to the absolute error if E₀ = 0.

| Quantity | Why it's conserved | How well the code conserves it |
|---|---|---|
| **p** | Forces are pairwise antisymmetric (§4.2) | Machine precision, by construction |
| **L** | Central pair forces exert no net torque | Exact for leapfrog in exact arithmetic (it conserves quadratic invariants of this form). Rounding only in practice. |
| E | Time-translation symmetry | Bounded O(Δt²) oscillation for leapfrog. Drifts for Euler. |

The diagnostics share the solver's softening, so with ε > 0 they report the *softened* energy, the one the integrator actually conserves.

W is another O(n²) pair sum, about as costly as one force evaluation. The CLI samples it every `diagnostics_every` steps. The visualizer adapts its sampling rate so the measurement takes at most about 10% of the time (§9.2).

---

## 7. Initial conditions

`Scenario` is a tagged enum. `Scenario::build(seed)` returns `Bodies` already recentred (§3.1). Each scenario also reports its own natural G, default dt and default ε.

### 7.1 `two_body`: circular binary

Put masses m₁ and m₂ a distance a apart, and let M = m₁ + m₂. A circular orbit needs the relative speed

$$
v_{\text{rel}} = \sqrt{\frac{GM}{a}} .
$$

Each body sits at its distance from the barycentre and moves at its share of that speed:

$$
\mathbf x_1 = \left(-a\tfrac{m_2}{M}, 0, 0\right), \quad \mathbf v_1 = \left(0, -v_{\text{rel}}\tfrac{m_2}{M}, 0\right), \qquad
\mathbf x_2 = \left(a\tfrac{m_1}{M}, 0, 0\right), \quad \mathbf v_2 = \left(0, v_{\text{rel}}\tfrac{m_1}{M}, 0\right).
$$

The period is Kepler's third law:

$$
T = 2\pi\sqrt{\frac{a^3}{GM}} .
$$

With the defaults (m₁ = m₂ = 1, a = 1), T = 2π/√2 ≈ 4.443.

### 7.2 `figure_eight`: Chenciner–Montgomery choreography

Three equal masses chase each other along a single figure-eight curve. This orbit is a demanding test of the integrator, because it is only marginally stable. The initial conditions are Simó's (2002), with G = 1 and unit masses:

$$
\mathbf x_1 = -\mathbf x_2 = (0.97000436,\,-0.24308753), \quad \mathbf x_3 = \mathbf 0, \qquad
\mathbf v_3 = (-0.93240737,\,-0.86473146), \quad \mathbf v_1 = \mathbf v_2 = -\tfrac12 \mathbf v_3 .
$$

Total momentum is zero by symmetry, and the period is T ≈ 6.325914.

### 7.3 `inner_solar_system`: Keplerian elements to state vectors

**Units.** Using AU, solar masses and years makes G = 4π²: Kepler's law for Earth, with T = 1, a = 1 and M = 1, gives 1 = 2π/√G · 1.

**Inputs.** Each planet starts from its J2000 mean elements (Standish/JPL): semi-major axis a, eccentricity e, inclination i, mean longitude L, longitude of perihelion ϖ, and longitude of the ascending node Ω. The pipeline:

1. **Derive the classical angles.**

   $$\omega = \varpi - \Omega, \qquad M = (L - \varpi) \bmod 2\pi .$$

2. **Solve Kepler's equation** M = E − e sin E for the eccentric anomaly E. Newton's method starts from E₀ = M + e sin M and iterates

   $$E_{k+1} = E_k - \frac{E_k - e\sin E_k - M}{1 - e\cos E_k}$$

   until |ΔE| < 10⁻¹⁵. For e ≤ 0.21 (Mercury) this converges in a handful of iterations.

3. **Position and velocity in the orbital plane** (perifocal frame), with μ = G(1 + mₚ), mean motion n = √(μ/a³), and b = a√(1−e²):

   $$
   \mathbf r_{pf} = \begin{pmatrix} a(\cos E - e) \\ b \sin E \\ 0 \end{pmatrix}, \qquad
   \dot E = \frac{n}{1 - e\cos E}, \qquad
   \mathbf v_{pf} = \begin{pmatrix} -a \sin E \,\dot E \\ b \cos E\, \dot E \\ 0 \end{pmatrix}.
   $$

4. **Rotate into the ecliptic frame:**

   $$R = R_z(\Omega)\, R_x(i)\, R_z(\omega), \qquad \mathbf r = R\,\mathbf r_{pf}, \quad \mathbf v = R\,\mathbf v_{pf}.$$

The Sun starts at rest at the origin. `recenter()` then moves everything to the barycentric frame, which shifts the Sun by a few thousandths of an AU. Earth stands for the Earth–Moon barycentre. Tests check Earth's J2000 position against JPL Horizons and check that it returns to its start after one year.

### 7.4 `plummer`: an equilibrium star cluster

The Plummer model is a self-consistent, spherical, isotropic equilibrium. With G = M = 1 and scale radius 1:

$$
\rho(r) = \frac{3}{4\pi}\left(1 + r^2\right)^{-5/2}, \qquad
\Phi(r) = -\frac{1}{\sqrt{1+r^2}}, \qquad
\frac{M(<r)}{M} = \frac{r^3}{(1+r^2)^{3/2}} .
$$

Bodies are sampled with the Aarseth–Hénon–Wielen (1974) method:

1. **Radius, by inverse transform.** Draw X ~ U(0, 1) and solve X = M(<r)/M for r:

   $$r = \left(X^{-2/3} - 1\right)^{-1/2}.$$

   X is restricted to below 0.999, which cuts the outermost 0.1% of the mass, an infinite tail that would otherwise occasionally place a body hundreds of radii out.

2. **Speed, by rejection sampling.** The local escape speed is v_esc = √2 (1 + r²)^(−1/4). For an isotropic Plummer distribution, the speed as a fraction q = v / v_esc has density proportional to

   $$g(q) = q^2 (1 - q^2)^{7/2}, \qquad 0 \le q \le 1 .$$

   Its maximum, about 0.092, is below 0.1. So draw q ~ U(0, 1) and y ~ U(0, 0.1), and accept q when y < g(q).

3. **Directions.** Position and velocity each get an independent isotropic unit vector (§7.7).

4. **Rescale to standard N-body units** (Hénon units: G = M = 1, E = −¼). The Plummer energy is E = −(3π/64)·GM²/a. Choosing a = 3π/16 gives E = −¼, so

   $$\mathbf x \leftarrow \tfrac{3\pi}{16}\,\mathbf x, \qquad \mathbf v \leftarrow \left(\tfrac{3\pi}{16}\right)^{-1/2} \mathbf v .$$

   In these units the virial radius R_v = GM²/(2|W|) = 1, and the crossing time is 2√2 ≈ 2.83.

The cluster starts in virial equilibrium, 2K + W ≈ 0, which a test checks. Run without softening errors, it should just sit there and breathe.

### 7.5 `plummer_collision`

Two independent standard Plummer spheres, of n/2 and n − n/2 bodies, each of total mass 1, are placed and launched as

$$
\text{cluster A: } \mathbf x \mathrel{-}= \left(\tfrac d2, \tfrac b2, 0\right),\ \mathbf v \mathrel{+}= \left(\tfrac u2,0,0\right) \qquad
\text{cluster B: } \mathbf x \mathrel{+}= \left(\tfrac d2, \tfrac b2, 0\right),\ \mathbf v \mathrel{-}= \left(\tfrac u2,0,0\right)
$$

Here d is the separation (default 6), b the impact parameter (default 1) and u the approach speed (default 0.5). Bodies 0..n/2 are cluster A, which is how the visualizer colours them by group. The total mass is 2.

### 7.6 `uniform_cube`: cold collapse

n bodies, at rest, fill a cube of side s uniformly, with total mass 1. With no kinetic support the cube falls in on itself, and the core collapses after roughly the free-fall time

$$
t_{ff} = \sqrt{\frac{3\pi}{32\, G \rho}}, \qquad \rho = \frac{1}{s^3} .
$$

For s = 2, t_ff ≈ 1.53. The bounce that follows is violent, which is why this scenario needs softening.

### 7.7 Random numbers

`rng.rs` implements **xoshiro256++**, seeded by running the user's u64 seed through **SplitMix64** to fill its 256-bit state. SplitMix64 spreads even adjacent seeds such as 0, 1 and 2 into well-mixed, uncorrelated states.

- **Uniform doubles:** take the top 53 bits and divide by 2⁵³, giving exactly representable values in [0, 1).
- **Isotropic unit vectors:** by Archimedes' hat-box theorem, z is uniform on [−1, 1] for points uniform on the sphere. So draw z ~ U(−1, 1) and φ ~ U(0, 2π), and set

  $$\mathbf u = \left(\sqrt{1-z^2}\cos\varphi,\ \sqrt{1-z^2}\sin\varphi,\ z\right).$$

The generator is in-tree rather than taken from `rand`, because `rand`'s `StdRng` explicitly doesn't promise a stable sequence across versions. Here, a seed in a checked-in `.toml` file reproduces the same run indefinitely.

---

## 8. The CLI pipeline

### 8.1 Config resolution

Settings are merged in layers, highest priority first:

```mermaid
graph TD
    flags["1 · command-line flags"] --> merged
    file["2 · --config TOML file"] --> merged
    scen["3 · scenario defaults<br/>dt, softening, natural G"] --> merged
    glob["4 · global defaults<br/>seed 0, steps 1000, leapfrog,<br/>snapshot_every = max(steps/100, 1),<br/>diagnostics_every = snapshot_every,<br/>format from file extension"] --> merged
    merged["ConfigFile::fill_defaults()"] --> resolve["ConfigFile::resolve()<br/>validation"] --> rc["RunConfig<br/>(all concrete values)"]
```

A few rules:
- **`--scenario` replaces the whole `[scenario]` table** with that scenario's defaults. `--n` then edits the body count of whichever scenario is in effect. It fails for scenarios with a fixed count, such as `figure_eight`.
- **A new `--out` path clears any inherited `format`**, so the format is re-derived from the new extension.
- **Unknown keys are rejected** (`deny_unknown_fields`). A typo like `stepz` is an error, not a silently ignored setting.
- **Validation** requires dt > 0, steps ≥ 1, ε ≥ 0, G > 0, output intervals ≥ 1, plus each scenario's own checks.
- **`--print-config`** prints the filled `ConfigFile` as TOML. A test checks that this output round-trips: re-parsing it and resolving gives the same `RunConfig`, so any printed config reproduces its run.

### 8.2 The run loop

```text
bodies     ← scenario.build(seed)
initial    ← Diagnostics::measure(bodies)
write frame 0 and diagnostics row 0
for step in 1..=steps:
    integrator.step(bodies, DirectSolver, params, dt)
    t = step · dt                          // computed, not accumulated, so no drift in t
    if step % snapshot_every == 0:     write frame
    if step % diagnostics_every == 0 or last step:
        δE = measure().relative_energy_error(initial)
        track max δE, write a CSV row, report progress at most once a second
print a summary: wall time, steps/s, final and max δE, frames written
```

### 8.3 Output formats

**Binary snapshot** (`nbody-io/src/snapshot.rs`, version 1, little-endian):

| Part | Layout | Size (bytes) |
|---|---|---|
| Header | magic `NBODYSNP`, version `u32`, n `u64`, masses n×`f64` | 20 + 8n |
| Each frame | step `u64`, time `f64`, positions n×`[f32; 3]` | 16 + 12n |

Every frame is the same size, so a reader can work out the frame count without an index and can jump straight to any frame:

$$
N_{\text{frames}} = \frac{\text{file length} - (20 + 8n)}{16 + 12n}.
$$

Positions are `f32`, which halves file size and is ample for plotting. It's too lossy to restart a run from, so these are snapshots, not checkpoints. `SnapshotReader` reads them back frame by frame.

**CSV snapshot:** one row per body per frame, `step,time,id,x,y,z`.

**Diagnostics CSV:** `step,time,kinetic,potential,total,rel_energy_error,px,py,pz,lx,ly,lz`.

---

## 9. The visualizer

### 9.1 Thread model

```mermaid
sequenceDiagram
    participant R as Render thread (macroquad)
    participant S as Sim thread
    participant Slot as Latest-frame slot (Mutex)

    R->>S: spawn(Setup, speed)
    loop every ~8 ms while running
        S->>S: step × k (within a 16 ms budget)
        S->>Slot: put newest Frame (replaces any unread one)
    end
    loop every display frame (~60 Hz)
        R->>Slot: take()
        Slot-->>R: Frame, or None (keep drawing the last one)
        R->>R: input → camera; draw grid, sprites, HUD
        R-->>S: Command (pause, step, speed, reset, load) via mpsc
    end
```

- **Latest-wins handoff.** The sim thread overwrites a single `Mutex<Option<Frame>>` and the renderer `take()`s from it. Neither side ever waits for the other beyond a brief lock. Frames the renderer misses are simply dropped, which is correct for a live view.
- **Frames are self-describing.** Each `Frame` carries an `Arc<RunInfo>` (setup, n, colour groups, extent) and a `generation` counter. When the generation changes after a reset or scenario switch, the renderer resets its colour normalisation. It also reframes the camera if the scenario itself changed.
- **Shutdown.** Closing the window drops the `SimHandle`, which closes the command channel. The sim thread sees `Disconnected` and exits.

### 9.2 Real-time pacing

Each scenario defines a base rate r₀ of simulated time per wall-clock second at ×1 speed. For example, r₀ = 0.25 yr/s for the solar system and 1.5 time units per second for the collision. With playback multiplier m, the target step rate is

$$
\dot N = \frac{r_0 \, m}{\Delta t} \quad \text{steps per wall-clock second}.
$$

The sim thread uses a **step debt** accumulator:

```text
debt += (now − last_tick) · Ṅ
while debt ≥ 1:
    step(); debt −= 1
    if 16 ms have passed this batch:
        debt = min(debt, 1)   // can't keep up: drop the backlog
        break
```

- **Keeping up:** the integer number of steps tracks wall time exactly, and the fractional remainder carries over.
- **Falling behind** (a large n): the backlog is thrown away instead of piling up. Without that, the thread would spiral, running ever-larger batches and never coming back to publish or read commands. The simulation then runs as fast as the solver allows, and the HUD reports the actual steps/s.
- **Idle:** with less than one step owed, the thread sleeps for min(2 ms, the time until the next step is due). While paused it blocks on the command channel with a 100 ms timeout, so a paused simulation uses no CPU.
- **Energy sampling.** δE is measured every max(250 ms, 10 × the last measurement's cost). Since W is O(n²) (§6), this caps diagnostic overhead at about 10% at any n.

### 9.3 Coordinates and camera

Simulation space is **z-up**, and the planar scenarios orbit in the xy plane. Macroquad is **y-up**. The renderer maps

$$
(x, y, z)_{\text{sim}} \mapsto (x, z, y)_{\text{render}},
$$

which lays orbital planes flat on the reference grid, the render-space xz plane.

The orbit camera looks at the origin, which is the centre of mass. Its position is set by yaw ψ, pitch θ (clamped to ±1.55 rad to avoid gimbal flip at the poles) and distance d:

$$
\mathbf e = d\,(\cos\theta\cos\psi,\ \sin\theta,\ \cos\theta\sin\psi).
$$

The initial distance is d = 3.2 × the system's *extent*, defined as the 90th-percentile distance of a body from the centre. The percentile ignores the few escapers that would otherwise make the camera zoom far out. Scroll-wheel zoom is multiplicative, d ← d·e^(−0.1w), so each notch changes the view by the same ratio at any scale.

### 9.4 Point sprites

Each body is a camera-facing quad (a billboard) built on the CPU each frame:

$$
\hat{\mathbf f} = -\frac{\mathbf e}{\lvert\mathbf e\rvert}, \qquad
\hat{\mathbf r} = \frac{\hat{\mathbf f} \times \hat{\mathbf y}}{\lvert\hat{\mathbf f} \times \hat{\mathbf y}\rvert}, \qquad
\hat{\mathbf u} = \hat{\mathbf r} \times \hat{\mathbf f}.
$$

**Constant on-screen size.** To keep a sprite s logical pixels wide at any distance, its world-space half-width scales with its depth along the view axis, D = (**p** − **e**)·**f̂**:

$$
h = \frac{s}{2} \cdot D \cdot \frac{2\tan(\text{fovy}/2)\cdot k_{\text{dpi}}}{H_{\text{px}}},
$$

where H_px is the framebuffer height in *physical* pixels and k_dpi is the display scale factor (2 on Retina). Leaving out k_dpi was the bug that drew sprites at half size on HiDPI screens. Bodies behind the camera (D ≤ 0) are skipped.

**Glow.** The fragment shader draws a radial profile instead of a hard disc. With **d** = 2·uv − 1 and r² = |**d**|²,

$$
\alpha(r) = \alpha_0\left(e^{-4r^2} + 0.6\, e^{-30 r^2}\right),
$$

which is a soft Gaussian halo plus a tight bright core.

**Additive blending.** Pixels are blended as

$$
C_{\text{dst}} \leftarrow \alpha\, C_{\text{src}} + C_{\text{dst}} ,
$$

so overlapping stars *add* light. Dense cores bloom toward white, which is the "galaxy look", and draw order doesn't matter, so no depth sort is needed. Large systems (n > 1000) use α₀ = 0.55 so the core doesn't saturate everywhere.

**Batching.** Mesh indices are `u16`, so a single mesh can address at most 65,536 vertices. Particles are therefore drawn in chunks of 8192 (32,768 vertices and 49,152 indices), and the window's draw-call capacity is raised to match.

### 9.5 Colour

- **Speed mode.** Each frame takes the 95th-percentile speed v₉₅, found in O(n) with `select_nth_unstable`, and smooths it with an exponential moving average, v̄ ← v̄ + 0.05(v₉₅ − v̄), so colours don't flicker. Each body's speed is then mapped as t = v / v̄ onto a piecewise-linear ramp: blue at 0, cyan at 0.45, white at 0.75, orange at 1. Speeds above 1 are clamped. Using a percentile instead of the maximum means a single fast escaper can't wash every other body out to blue.
- **Group mode.** Collisions use two cluster colours. Systems of 16 or fewer bodies get one palette colour each, with index 0 warm so the Sun reads as a star.

---

## 10. Testing strategy

There are 46 tests across the workspace. Run them with `cargo test --release`, because the physics tests are slow in debug builds. The physics tests are the real correctness signal: each compares the code against an analytic result or a conservation law, so a bug that produces *plausible-looking* motion still fails.

| Test | What it proves |
|---|---|
| `two_body_acceleration_matches_newton` | The solver gives \|a\| = Gm/r² with the right sign and G scaling |
| `softening_limits_acceleration` | Coincident bodies with ε > 0 give finite (zero) force |
| `circular_orbit_returns_after_kepler_period` | The integrated period matches T = 2π√(a³/GM) |
| `leapfrog_energy_error_is_bounded_over_1000_orbits` | An e = 0.5 orbit at 1000 steps per orbit keeps peak δE ≈ 1.05×10⁻⁴, the same in the first and last 10 orbits: the energy error is bounded, not growing |
| `euler_energy_drifts` | The previous test is sensitive enough to catch a non-symplectic scheme |
| `momentum_is_conserved_to_rounding` | Third-law pairing conserves **p** to machine precision on a random cluster |
| `figure_eight_is_periodic_and_conserves_energy` | The choreography closes after one period, which is a sensitive end-to-end check |
| `plummer_is_in_standard_units_and_virialised` | Sampling and rescaling give M = 1, E ≈ −¼ and 2K + W ≈ 0 |
| `plummer_collision_has_two_approaching_clusters` | Cluster split, offsets and approach velocity are as specified |
| `uniform_cube_is_cold_and_bounded` | Bodies start at rest and stay inside the cube after recentring |
| `inner_solar_system_earth_at_j2000` | The element pipeline reproduces Earth's position from JPL Horizons |
| `inner_solar_system_earth_orbits_in_one_year` | Earth returns to its start after 1 yr, and distances match a(1 ± e) |
| RNG tests | Same seed gives the same sequence, the uniform mean is 0.5, unit vectors are isotropic |
| Config tests | Defaults, rejection of unknown keys, validation, and the TOML round-trip |
| CLI end-to-end tests | Binary and CSV output, same seed gives identical bytes, a printed config reproduces its run, every example config runs, bad input fails with a message |
| Visualizer tests | The sim thread runs, pauses, steps and resets; scenario switching; colour groups; the camera pitch clamp; the colour ramp's endpoints |

---

## 11. Limitations and roadmap

| Limitation | Consequence | Planned fix |
|---|---|---|
| The force loop is serial and O(n²) | About 56 steps/s at n = 5000; 10⁵ bodies is out of reach | M3: rayon over i (dropping the third-law trick); M4: Barnes–Hut |
| Fixed global timestep | Close encounters need a small dt everywhere | M6: adaptive or block timesteps |
| Second-order integrator | Accuracy per unit of compute is limited | M6: Yoshida 4th order, a composition of three leapfrog steps |
| ε = 0 with coincident bodies gives NaN | Only an issue for user-built few-body setups | Validate, or require ε > 0 for random scenarios |
| Snapshots store `f32` positions only | They can't be used to restart a run | Add an `f64` checkpoint format if restarts are ever needed |
| Diagnostics are O(n²) | Costs as much as a force evaluation | Sampled sparsely; could reuse the Barnes–Hut tree later |
| Visualizer: `--dt`/`--softening` apply only to the first scenario | Switching scenarios resets them to defaults | By design for now; documented in the README |
| Visualizer: no snapshot replay | `.bin` files can only be inspected offline | The open M5 item |

**Planned Barnes–Hut design (M4).** The octree will be a flat `Vec<Node>` arena that is rebuilt every step, optionally after sorting bodies along a Morton (Z-order) curve. Each node stores its total mass and centre of mass. During the force pass, a node of width s at distance d is treated as a single point mass when s/d < θ. That cuts the cost from O(n²) to O(n log n), with a force error controlled by θ. Two tests are planned: θ = 0 must reproduce `DirectSolver` exactly, and at θ = 0.5 the RMS force error on a Plummer sphere must be under 1%.
