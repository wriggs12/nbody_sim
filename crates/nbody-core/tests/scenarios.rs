//! Physical sanity checks on generated initial conditions.

use nbody_core::rng::Rng;
use nbody_core::scenarios::{self, G_AU_MSUN_YR};
use nbody_core::{Bodies, DVec3, Diagnostics, DirectSolver, Integrator, Leapfrog, SimParams};

fn assert_com_frame(b: &Bodies) {
    assert!(
        b.center_of_mass().length() < 1e-12,
        "COM {:?}",
        b.center_of_mass()
    );
    assert!(
        b.center_of_mass_velocity().length() < 1e-12,
        "COM velocity {:?}",
        b.center_of_mass_velocity()
    );
}

#[test]
fn plummer_is_in_standard_units_and_virialised() {
    let b = scenarios::plummer(4000, &mut Rng::new(1));
    assert_com_frame(&b);
    assert!((b.total_mass() - 1.0).abs() < 1e-12);

    let d = Diagnostics::measure(&b, &SimParams::default());
    let virial_ratio = d.kinetic / d.potential.abs();
    eprintln!("E = {}, K/|W| = {virial_ratio}", d.total_energy());
    assert!(
        (d.total_energy() + 0.25).abs() < 0.02,
        "E = {}",
        d.total_energy()
    );
    assert!((virial_ratio - 0.5).abs() < 0.03, "K/|W| = {virial_ratio}");
}

#[test]
fn plummer_collision_has_two_approaching_clusters() {
    let n = 2000;
    let b = scenarios::plummer_collision(n, 6.0, 1.0, 0.5, &mut Rng::new(2));
    assert_eq!(b.len(), n);
    assert_com_frame(&b);
    assert!((b.total_mass() - 2.0).abs() < 1e-12);

    let half = |range: std::ops::Range<usize>| {
        let count = range.len() as f64;
        let pos = range.clone().map(|i| b.pos[i]).sum::<DVec3>() / count;
        let vel = range.map(|i| b.vel[i]).sum::<DVec3>() / count;
        (pos, vel)
    };
    let (pa, va) = half(0..n / 2);
    let (pb, vb) = half(n / 2..n);
    assert!((pb - pa - DVec3::new(6.0, 1.0, 0.0)).length() < 1e-9);
    assert!((va - vb - DVec3::new(0.5, 0.0, 0.0)).length() < 1e-9);
}

#[test]
fn uniform_cube_is_cold_and_bounded() {
    let b = scenarios::uniform_cube(1000, 2.0, &mut Rng::new(3));
    assert_com_frame(&b);
    assert!(b.vel.iter().all(|v| *v == DVec3::ZERO));
    // Recentering shifts the cube by at most a little.
    assert!(b.pos.iter().all(|p| p.abs().max_element() < 1.1));
}

#[test]
fn inner_solar_system_earth_orbits_in_one_year() {
    let params = SimParams {
        g: G_AU_MSUN_YR,
        ..Default::default()
    };
    let mut b = scenarios::inner_solar_system();
    assert_eq!(b.len(), 5);
    assert_com_frame(&b);

    // Heliocentric distances match the semi-major axes to within eccentricity.
    let helio = |b: &Bodies, i: usize| b.pos[i] - b.pos[0];
    let expected = [(0.387, 0.206), (0.723, 0.007), (1.0, 0.017), (1.524, 0.093)];
    for (k, (a, e)) in expected.iter().enumerate() {
        let r = helio(&b, k + 1).length();
        assert!(
            r >= a * (1.0 - e) - 1e-3 && r <= a * (1.0 + e) + 1e-3,
            "planet {k}: r = {r}"
        );
    }

    // After one Earth year, Earth is back where it started.
    let earth0 = helio(&b, 3);
    let period = scenarios::kepler_period(1.0, 1.0 / 328_900.56, 1.000_002_61, params.g);
    let steps = 20_000;
    let dt = period / steps as f64;
    let initial = Diagnostics::measure(&b, &params);
    let mut lf = Leapfrog::new();
    for _ in 0..steps {
        lf.step(&mut b, &mut DirectSolver, &params, dt);
    }
    let drift = (helio(&b, 3) - earth0).length();
    let de = Diagnostics::measure(&b, &params).relative_energy_error(&initial);
    eprintln!("Earth position error after 1 yr: {drift:e} AU, dE = {de:e}");
    assert!(drift < 1e-3, "Earth drifted {drift} AU");
    assert!(de < 1e-6, "energy error {de:e}");
}

#[test]
fn inner_solar_system_earth_at_j2000() {
    // Earth–Moon barycenter at 2000-01-01.5, heliocentric ecliptic J2000 (JPL Horizons).
    let b = scenarios::inner_solar_system();
    let earth = b.pos[3] - b.pos[0];
    let expected = DVec3::new(-0.1771, 0.9672, 0.0);
    assert!(
        (earth - expected).length() < 0.01,
        "Earth at {earth:?}, expected about {expected:?}"
    );
}
