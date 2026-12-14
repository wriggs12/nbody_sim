//! Few-body test problems with known solutions.

use std::f64::consts::TAU;

use glam::DVec3;

use crate::Bodies;

/// Two bodies on circular orbits around their common center of mass, in the
/// xy-plane, separated by `separation`.
pub fn two_body_circular(m1: f64, m2: f64, separation: f64, g: f64) -> Bodies {
    let m = m1 + m2;
    // Relative orbital speed for a circular orbit: v = sqrt(G M / a).
    let v_rel = (g * m / separation).sqrt();
    let mut b = Bodies::with_capacity(2);
    b.push(
        DVec3::new(-separation * m2 / m, 0.0, 0.0),
        DVec3::new(0.0, -v_rel * m2 / m, 0.0),
        m1,
    );
    b.push(
        DVec3::new(separation * m1 / m, 0.0, 0.0),
        DVec3::new(0.0, v_rel * m1 / m, 0.0),
        m2,
    );
    b.recenter();
    b
}

/// Period of a two-body orbit with semi-major axis `a`: T = 2π √(a³ / G M).
pub fn kepler_period(m1: f64, m2: f64, a: f64, g: f64) -> f64 {
    TAU * (a.powi(3) / (g * (m1 + m2))).sqrt()
}

/// Period of the figure-eight orbit in N-body units (G = 1, unit masses).
pub const FIGURE_EIGHT_PERIOD: f64 = 6.325_913_985;

/// The Chenciner–Montgomery figure-eight three-body choreography
/// (G = 1, unit masses), initial conditions from Simó (2002).
pub fn figure_eight() -> Bodies {
    let x1 = DVec3::new(0.970_004_36, -0.243_087_53, 0.0);
    let v3 = DVec3::new(-0.932_407_37, -0.864_731_46, 0.0);
    let mut b = Bodies::with_capacity(3);
    b.push(x1, -0.5 * v3, 1.0);
    b.push(-x1, -0.5 * v3, 1.0);
    b.push(DVec3::ZERO, v3, 1.0);
    b.recenter();
    b
}
