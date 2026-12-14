use glam::DVec3;

use crate::{Bodies, SimParams};

/// Conserved quantities of the system at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Diagnostics {
    pub kinetic: f64,
    /// Softened potential energy, consistent with the softened force.
    pub potential: f64,
    pub momentum: DVec3,
    pub angular_momentum: DVec3,
}

impl Diagnostics {
    /// Measure the system. The potential energy is an O(n²) pair sum.
    pub fn measure(bodies: &Bodies, params: &SimParams) -> Self {
        let n = bodies.len();
        let eps2 = params.softening * params.softening;
        let Bodies { pos, vel, mass, .. } = bodies;

        let mut kinetic = 0.0;
        let mut momentum = DVec3::ZERO;
        let mut angular_momentum = DVec3::ZERO;
        for i in 0..n {
            let p = vel[i] * mass[i];
            kinetic += 0.5 * mass[i] * vel[i].length_squared();
            momentum += p;
            angular_momentum += pos[i].cross(p);
        }

        let mut potential = 0.0;
        for i in 0..n {
            let mut row = 0.0;
            for j in (i + 1)..n {
                let r2 = (pos[j] - pos[i]).length_squared() + eps2;
                row += mass[j] / r2.sqrt();
            }
            potential -= mass[i] * row;
        }
        potential *= params.g;

        Self {
            kinetic,
            potential,
            momentum,
            angular_momentum,
        }
    }

    pub fn total_energy(&self) -> f64 {
        self.kinetic + self.potential
    }

    /// |E − E₀| / |E₀|, or the absolute error if E₀ is zero.
    pub fn relative_energy_error(&self, initial: &Diagnostics) -> f64 {
        let e0 = initial.total_energy();
        let de = (self.total_energy() - e0).abs();
        if e0 == 0.0 { de } else { de / e0.abs() }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_body_energy() {
        let mut b = Bodies::new();
        b.push(DVec3::ZERO, DVec3::new(0.0, 1.0, 0.0), 2.0);
        b.push(DVec3::new(4.0, 0.0, 0.0), DVec3::ZERO, 3.0);
        let d = Diagnostics::measure(&b, &SimParams::default());
        assert_eq!(d.kinetic, 1.0);
        assert_eq!(d.potential, -6.0 / 4.0);
        assert_eq!(d.momentum, DVec3::new(0.0, 2.0, 0.0));
    }
}
