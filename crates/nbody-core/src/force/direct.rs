use glam::DVec3;

use super::ForceSolver;
use crate::{Bodies, SimParams};

/// O(n²) pairwise summation with Plummer softening.
///
/// Visits each pair once and applies Newton's third law, so the net force
/// (and therefore total momentum) is conserved to rounding error.
///
/// With `softening == 0`, two bodies at the same position produce non-finite
/// accelerations.
#[derive(Debug, Default, Clone, Copy)]
pub struct DirectSolver;

impl ForceSolver for DirectSolver {
    fn compute_accelerations(&mut self, bodies: &mut Bodies, params: &SimParams) {
        let n = bodies.len();
        let eps2 = params.softening * params.softening;
        let Bodies { pos, acc, mass, .. } = bodies;

        acc.fill(DVec3::ZERO);
        for i in 0..n {
            let pi = pos[i];
            let mi = mass[i];
            let mut ai = DVec3::ZERO;
            for j in (i + 1)..n {
                let d = pos[j] - pi;
                let r2 = d.length_squared() + eps2;
                let inv_r3 = 1.0 / (r2 * r2.sqrt());
                ai += d * (mass[j] * inv_r3);
                acc[j] -= d * (mi * inv_r3);
            }
            acc[i] += ai;
        }
        acc.iter_mut().for_each(|a| *a *= params.g);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_body_acceleration_matches_newton() {
        let mut b = Bodies::new();
        b.push(DVec3::ZERO, DVec3::ZERO, 3.0);
        b.push(DVec3::new(2.0, 0.0, 0.0), DVec3::ZERO, 5.0);
        let params = SimParams {
            g: 1.5,
            ..Default::default()
        };
        DirectSolver.compute_accelerations(&mut b, &params);
        // |a| = G m_other / r²
        assert!((b.acc[0] - DVec3::new(1.5 * 5.0 / 4.0, 0.0, 0.0)).length() < 1e-15);
        assert!((b.acc[1] - DVec3::new(-1.5 * 3.0 / 4.0, 0.0, 0.0)).length() < 1e-15);
    }

    #[test]
    fn softening_limits_acceleration() {
        let mut b = Bodies::new();
        b.push(DVec3::ZERO, DVec3::ZERO, 1.0);
        b.push(DVec3::ZERO, DVec3::ZERO, 1.0);
        let params = SimParams {
            softening: 0.1,
            ..Default::default()
        };
        DirectSolver.compute_accelerations(&mut b, &params);
        assert!(b.acc.iter().all(|a| a.is_finite() && *a == DVec3::ZERO));
    }
}
