//! Many-body initial conditions in N-body units (G = 1).

use std::f64::consts::PI;

use glam::DVec3;

use crate::Bodies;
use crate::rng::Rng;

/// Plummer sphere in standard N-body units: total mass 1, G = 1, total energy
/// −1/4 (virial radius 1). Uses the Aarseth, Hénon & Wielen (1974) sampling.
///
/// The outermost 0.1% of the mass distribution is not sampled, so no body
/// lands absurdly far out.
pub fn plummer(n: usize, rng: &mut Rng) -> Bodies {
    // Sample with Plummer scale radius 1, then rescale to standard units.
    let length_scale = 3.0 * PI / 16.0;
    let velocity_scale = 1.0 / length_scale.sqrt();
    let mass = 1.0 / n as f64;

    let mut b = Bodies::with_capacity(n);
    for _ in 0..n {
        // Radius from the inverse cumulative mass profile.
        let x = loop {
            let x = rng.uniform();
            if x > 0.0 && x < 0.999 {
                break x;
            }
        };
        let r = 1.0 / (x.powf(-2.0 / 3.0) - 1.0).sqrt();

        // Speed as a fraction q of escape speed: rejection-sample
        // g(q) = q² (1 − q²)^{7/2}, whose maximum (≈ 0.092) is below 0.1.
        let q = loop {
            let q = rng.uniform();
            let y = 0.1 * rng.uniform();
            if y < q * q * (1.0 - q * q).powf(3.5) {
                break q;
            }
        };
        let v_escape = 2f64.sqrt() * (1.0 + r * r).powf(-0.25);

        b.push(
            rng.unit_vector() * (r * length_scale),
            rng.unit_vector() * (q * v_escape * velocity_scale),
            mass,
        );
    }
    b.recenter();
    b
}

/// Two standard Plummer spheres (mass 1 each) on a collision course.
///
/// Their centers start `separation` apart along x and offset by
/// `impact_parameter` along y, approaching at relative speed `approach_speed`.
/// The first `n / 2` bodies belong to the cluster starting at −x.
pub fn plummer_collision(
    n: usize,
    separation: f64,
    impact_parameter: f64,
    approach_speed: f64,
    rng: &mut Rng,
) -> Bodies {
    let n_a = n / 2;
    let n_b = n - n_a;
    let offset = DVec3::new(0.5 * separation, 0.5 * impact_parameter, 0.0);
    let drift = DVec3::new(0.5 * approach_speed, 0.0, 0.0);

    let mut b = Bodies::with_capacity(n);
    for (cluster, sign) in [(plummer(n_a, rng), -1.0), (plummer(n_b, rng), 1.0)] {
        let mass_per_body = 1.0 / cluster.len() as f64;
        for (p, v) in cluster.pos.iter().zip(&cluster.vel) {
            b.push(*p + sign * offset, *v - sign * drift, mass_per_body);
        }
    }
    b.recenter();
    b
}

/// Bodies at rest, uniformly filling a cube of side `side` centered on the
/// origin; total mass 1. Collapses violently, so it needs softening.
pub fn uniform_cube(n: usize, side: f64, rng: &mut Rng) -> Bodies {
    let h = 0.5 * side;
    let mass = 1.0 / n as f64;
    let mut b = Bodies::with_capacity(n);
    for _ in 0..n {
        let p = DVec3::new(rng.range(-h, h), rng.range(-h, h), rng.range(-h, h));
        b.push(p, DVec3::ZERO, mass);
    }
    b.recenter();
    b
}
