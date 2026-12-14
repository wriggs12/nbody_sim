mod direct;

pub use direct::DirectSolver;

use crate::{Bodies, SimParams};

/// Computes gravitational accelerations for every body.
pub trait ForceSolver {
    /// Overwrite `bodies.acc` with accelerations at the current positions.
    fn compute_accelerations(&mut self, bodies: &mut Bodies, params: &SimParams);
}
