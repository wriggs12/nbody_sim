use super::Integrator;
use crate::{Bodies, ForceSolver, SimParams};

/// Kick–drift–kick leapfrog (velocity Verlet).
///
/// Second order, symplectic and time-reversible, so energy error oscillates
/// instead of drifting. Costs one force evaluation per step, because the
/// accelerations from the end of one step are reused at the start of the next.
///
/// Call [`Leapfrog::reset`] after changing positions, masses or parameters
/// outside the integrator, so the cached accelerations are recomputed.
#[derive(Debug, Clone, Copy)]
pub struct Leapfrog {
    acc_valid: bool,
}

impl Leapfrog {
    pub fn new() -> Self {
        Self { acc_valid: false }
    }

    pub fn reset(&mut self) {
        self.acc_valid = false;
    }
}

impl Default for Leapfrog {
    fn default() -> Self {
        Self::new()
    }
}

impl Integrator for Leapfrog {
    fn step(
        &mut self,
        bodies: &mut Bodies,
        solver: &mut dyn ForceSolver,
        params: &SimParams,
        dt: f64,
    ) {
        if !self.acc_valid {
            solver.compute_accelerations(bodies, params);
            self.acc_valid = true;
        }
        let half = 0.5 * dt;

        // Kick + drift.
        {
            let Bodies { pos, vel, acc, .. } = &mut *bodies;
            for ((x, v), a) in pos.iter_mut().zip(vel.iter_mut()).zip(acc.iter()) {
                *v += *a * half;
                *x += *v * dt;
            }
        }

        solver.compute_accelerations(bodies, params);

        // Kick.
        let Bodies { vel, acc, .. } = bodies;
        for (v, a) in vel.iter_mut().zip(acc.iter()) {
            *v += *a * half;
        }
    }
}
