//! Physics validation: analytic orbits and conservation laws.

use nbody_core::scenarios::{self, FIGURE_EIGHT_PERIOD};
use nbody_core::{
    Bodies, DVec3, Diagnostics, DirectSolver, Euler, Integrator, Leapfrog, SimParams,
};

/// Two-body orbit started at apoapsis with eccentricity `e`, semi-major axis `a`.
fn two_body_eccentric(m1: f64, m2: f64, a: f64, e: f64, g: f64) -> Bodies {
    let m = m1 + m2;
    let r = a * (1.0 + e);
    let v_rel = (g * m / a * (1.0 - e) / (1.0 + e)).sqrt();
    let mut b = Bodies::new();
    b.push(
        DVec3::new(-r * m2 / m, 0.0, 0.0),
        DVec3::new(0.0, -v_rel * m2 / m, 0.0),
        m1,
    );
    b.push(
        DVec3::new(r * m1 / m, 0.0, 0.0),
        DVec3::new(0.0, v_rel * m1 / m, 0.0),
        m2,
    );
    b.recenter();
    b
}

/// Integrate `steps` steps, returning the relative energy error after each one.
fn energy_errors(
    bodies: &mut Bodies,
    integrator: &mut dyn Integrator,
    params: &SimParams,
    dt: f64,
    steps: usize,
) -> Vec<f64> {
    let initial = Diagnostics::measure(bodies, params);
    (0..steps)
        .map(|_| {
            integrator.step(bodies, &mut DirectSolver, params, dt);
            Diagnostics::measure(bodies, params).relative_energy_error(&initial)
        })
        .collect()
}

fn max(xs: &[f64]) -> f64 {
    xs.iter().copied().fold(0.0, f64::max)
}

#[test]
fn circular_orbit_returns_after_kepler_period() {
    let params = SimParams::default();
    let (m1, m2, a) = (1.0, 0.5, 1.0);
    let mut b = scenarios::two_body_circular(m1, m2, a, params.g);
    let start = b.pos.clone();

    let period = scenarios::kepler_period(m1, m2, a, params.g);
    let steps = 10_000;
    let dt = period / steps as f64;
    let mut lf = Leapfrog::new();
    for _ in 0..steps {
        lf.step(&mut b, &mut DirectSolver, &params, dt);
    }

    for (p, p0) in b.pos.iter().zip(&start) {
        let err = (*p - *p0).length() / a;
        assert!(err < 1e-5, "body did not return to start: error {err:e}");
    }
}

#[test]
fn leapfrog_energy_error_is_bounded_over_1000_orbits() {
    let params = SimParams::default();
    let (m1, m2, a, e) = (1.0, 1.0, 1.0, 0.5);
    let mut b = two_body_eccentric(m1, m2, a, e, params.g);
    let period = scenarios::kepler_period(m1, m2, a, params.g);
    let steps_per_orbit = 1000;
    let dt = period / steps_per_orbit as f64;

    let errs = energy_errors(
        &mut b,
        &mut Leapfrog::new(),
        &params,
        dt,
        1000 * steps_per_orbit,
    );

    let first = max(&errs[..10 * steps_per_orbit]);
    let last = max(&errs[errs.len() - 10 * steps_per_orbit..]);
    // Amplitude is set by periapsis passage: ~1.05e-4 for e = 0.5 at this dt.
    assert!(
        max(&errs) < 2e-4,
        "energy error too large: {:e}",
        max(&errs)
    );
    // Symplectic: the error oscillates, it does not grow with time.
    assert!(
        last < 1.5 * first,
        "energy drifted: first 10 orbits {first:e}, last 10 orbits {last:e}"
    );
}

#[test]
fn euler_energy_drifts() {
    // Sanity check that the energy test can detect a non-conservative integrator.
    let params = SimParams::default();
    let (m1, m2, a, e) = (1.0, 1.0, 1.0, 0.5);
    let mut b = two_body_eccentric(m1, m2, a, e, params.g);
    let period = scenarios::kepler_period(m1, m2, a, params.g);
    let dt = period / 1000.0;

    let errs = energy_errors(&mut b, &mut Euler, &params, dt, 10_000);
    assert!(
        errs[errs.len() - 1] > 1e-2,
        "Euler error {:e}",
        errs[errs.len() - 1]
    );
}

#[test]
fn momentum_is_conserved_to_rounding() {
    // Deterministic pseudo-random cluster (no RNG dependency needed).
    let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let mut b = Bodies::new();
    for _ in 0..64 {
        let pos = DVec3::new(rnd(), rnd(), rnd());
        let vel = DVec3::new(rnd(), rnd(), rnd()) * 0.1;
        b.push(pos, vel, 1.0 + rnd().abs());
    }
    b.recenter();

    let params = SimParams {
        softening: 0.05,
        ..Default::default()
    };
    let p0 = Diagnostics::measure(&b, &params);
    let mut lf = Leapfrog::new();
    for _ in 0..1000 {
        lf.step(&mut b, &mut DirectSolver, &params, 1e-3);
    }
    let p1 = Diagnostics::measure(&b, &params);

    let scale = b
        .mass
        .iter()
        .zip(&b.vel)
        .map(|(m, v)| m * v.length())
        .sum::<f64>();
    let dp = (p1.momentum - p0.momentum).length() / scale;
    let dl = (p1.angular_momentum - p0.angular_momentum).length() / scale;
    assert!(dp < 1e-12, "momentum changed by {dp:e}");
    assert!(dl < 1e-12, "angular momentum changed by {dl:e}");
}

#[test]
fn figure_eight_is_periodic_and_conserves_energy() {
    let params = SimParams::default();
    let mut b = scenarios::figure_eight();
    let start = b.pos.clone();
    let steps = 20_000;
    let dt = FIGURE_EIGHT_PERIOD / steps as f64;

    let errs = energy_errors(&mut b, &mut Leapfrog::new(), &params, dt, steps);
    assert!(max(&errs) < 1e-7, "energy error {:e}", max(&errs));
    for (p, p0) in b.pos.iter().zip(&start) {
        let err = (*p - *p0).length();
        assert!(err < 1e-4, "figure-eight did not close: error {err:e}");
    }
}
