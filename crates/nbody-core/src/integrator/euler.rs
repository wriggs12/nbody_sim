use super::Integrator;
use crate::{Bodies, ForceSolver, SimParams};

/// Explicit (forward) Euler. First order and not symplectic: energy drifts.
/// Kept only as a baseline to compare against.
#[derive(Debug, Default, Clone, Copy)]
pub struct Euler;

impl Integrator for Euler {
    fn step(
        &mut self,
        bodies: &mut Bodies,
        solver: &mut dyn ForceSolver,
        params: &SimParams,
        dt: f64,
    ) {
        solver.compute_accelerations(bodies, params);
        let Bodies { pos, vel, acc, .. } = bodies;
        for ((x, v), a) in pos.iter_mut().zip(vel.iter_mut()).zip(acc.iter()) {
            *x += *v * dt;
            *v += *a * dt;
        }
    }
}
