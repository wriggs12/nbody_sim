//! Sun plus Mercury–Mars from J2000 mean orbital elements.
//!
//! Units: AU, solar masses, years, so G = 4π².
//! Elements: Standish, "Keplerian Elements for Approximate Positions of the
//! Major Planets" (JPL), valid 1800–2050, ecliptic and equinox of J2000.

use std::f64::consts::PI;

use glam::{DMat3, DVec3};

use crate::Bodies;

/// Gravitational constant in AU³ / (M☉ · yr²).
pub const G_AU_MSUN_YR: f64 = 4.0 * PI * PI;

struct Elements {
    /// Mass in solar masses.
    mass: f64,
    /// Semi-major axis (AU).
    a: f64,
    e: f64,
    /// Inclination (deg).
    i: f64,
    /// Mean longitude (deg).
    l: f64,
    /// Longitude of perihelion ϖ (deg).
    varpi: f64,
    /// Longitude of the ascending node Ω (deg).
    node: f64,
}

#[rustfmt::skip]
const INNER_PLANETS: [Elements; 4] = [
    // Mercury
    Elements { mass: 1.0 / 6_023_600.0, a: 0.387_099_27, e: 0.205_635_93, i: 7.004_979_02,
               l: 252.250_323_50, varpi: 77.457_796_28, node: 48.330_765_93 },
    // Venus
    Elements { mass: 1.0 / 408_523.71, a: 0.723_335_66, e: 0.006_776_72, i: 3.394_676_05,
               l: 181.979_099_50, varpi: 131.602_467_18, node: 76.679_842_55 },
    // Earth–Moon barycenter
    Elements { mass: 1.0 / 328_900.56, a: 1.000_002_61, e: 0.016_711_23, i: -0.000_015_31,
               l: 100.464_571_66, varpi: 102.937_681_93, node: 0.0 },
    // Mars
    Elements { mass: 1.0 / 3_098_708.0, a: 1.523_710_34, e: 0.093_394_10, i: 1.849_691_42,
               l: -4.553_432_05, varpi: -23.943_629_59, node: 49.559_538_91 },
];

/// Heliocentric position and velocity from Keplerian elements.
fn state_vector(el: &Elements, mu: f64) -> (DVec3, DVec3) {
    let (i, varpi, node) = (
        el.i.to_radians(),
        el.varpi.to_radians(),
        el.node.to_radians(),
    );
    let arg_peri = varpi - node;
    let mean_anomaly = (el.l.to_radians() - varpi).rem_euclid(2.0 * PI);

    // Kepler's equation M = E − e sin E, by Newton's method.
    let e = el.e;
    let mut ecc_anom = mean_anomaly + e * mean_anomaly.sin();
    for _ in 0..50 {
        let delta = (ecc_anom - e * ecc_anom.sin() - mean_anomaly) / (1.0 - e * ecc_anom.cos());
        ecc_anom -= delta;
        if delta.abs() < 1e-15 {
            break;
        }
    }

    let (sin_e, cos_e) = ecc_anom.sin_cos();
    let b = (1.0 - e * e).sqrt();
    let mean_motion = (mu / el.a.powi(3)).sqrt();
    let e_dot = mean_motion / (1.0 - e * cos_e);

    let pos = DVec3::new(el.a * (cos_e - e), el.a * b * sin_e, 0.0);
    let vel = DVec3::new(-el.a * sin_e * e_dot, el.a * b * cos_e * e_dot, 0.0);

    let rot =
        DMat3::from_rotation_z(node) * DMat3::from_rotation_x(i) * DMat3::from_rotation_z(arg_peri);
    (rot * pos, rot * vel)
}

/// The Sun and the four terrestrial planets at J2000 (Earth includes the Moon).
/// Body order: Sun, Mercury, Venus, Earth, Mars. Use with `g = G_AU_MSUN_YR`.
pub fn inner_solar_system() -> Bodies {
    let mut b = Bodies::with_capacity(1 + INNER_PLANETS.len());
    b.push(DVec3::ZERO, DVec3::ZERO, 1.0);
    for el in &INNER_PLANETS {
        let (pos, vel) = state_vector(el, G_AU_MSUN_YR * (1.0 + el.mass));
        b.push(pos, vel, el.mass);
    }
    b.recenter();
    b
}
