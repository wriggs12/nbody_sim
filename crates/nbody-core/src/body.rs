use glam::DVec3;

/// Particle state stored as a structure of arrays for cache/SIMD friendliness.
///
/// All vectors always have the same length.
#[derive(Debug, Clone, Default)]
pub struct Bodies {
    pub pos: Vec<DVec3>,
    pub vel: Vec<DVec3>,
    pub acc: Vec<DVec3>,
    pub mass: Vec<f64>,
}

impl Bodies {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_capacity(n: usize) -> Self {
        Self {
            pos: Vec::with_capacity(n),
            vel: Vec::with_capacity(n),
            acc: Vec::with_capacity(n),
            mass: Vec::with_capacity(n),
        }
    }

    pub fn push(&mut self, pos: DVec3, vel: DVec3, mass: f64) {
        self.pos.push(pos);
        self.vel.push(vel);
        self.acc.push(DVec3::ZERO);
        self.mass.push(mass);
    }

    pub fn len(&self) -> usize {
        self.pos.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pos.is_empty()
    }

    pub fn total_mass(&self) -> f64 {
        self.mass.iter().sum()
    }

    pub fn center_of_mass(&self) -> DVec3 {
        let m = self.total_mass();
        if m == 0.0 {
            return DVec3::ZERO;
        }
        self.pos
            .iter()
            .zip(&self.mass)
            .map(|(&p, &mi)| p * mi)
            .sum::<DVec3>()
            / m
    }

    pub fn center_of_mass_velocity(&self) -> DVec3 {
        let m = self.total_mass();
        if m == 0.0 {
            return DVec3::ZERO;
        }
        self.vel
            .iter()
            .zip(&self.mass)
            .map(|(&v, &mi)| v * mi)
            .sum::<DVec3>()
            / m
    }

    /// Shift into the center-of-mass frame: COM at the origin, zero net momentum.
    pub fn recenter(&mut self) {
        let com = self.center_of_mass();
        let vcom = self.center_of_mass_velocity();
        self.pos.iter_mut().for_each(|p| *p -= com);
        self.vel.iter_mut().for_each(|v| *v -= vcom);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recenter_zeroes_com_and_momentum() {
        let mut b = Bodies::new();
        b.push(DVec3::new(1.0, 2.0, 3.0), DVec3::new(0.5, 0.0, 0.0), 2.0);
        b.push(DVec3::new(-4.0, 0.0, 1.0), DVec3::new(0.0, -1.0, 0.2), 1.0);
        b.recenter();
        assert!(b.center_of_mass().length() < 1e-14);
        assert!(b.center_of_mass_velocity().length() < 1e-14);
    }
}
