mod euler;
mod leapfrog;

pub use euler::Euler;
pub use leapfrog::Leapfrog;

use crate::{Bodies, ForceSolver, SimParams};

/// Advances the system by one timestep.
pub trait Integrator {
    fn step(
        &mut self,
        bodies: &mut Bodies,
        solver: &mut dyn ForceSolver,
        params: &SimParams,
        dt: f64,
    );
}
