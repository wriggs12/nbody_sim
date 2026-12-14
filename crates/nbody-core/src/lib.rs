//! Core physics for the n-body simulator: particle storage, force solvers,
//! integrators, diagnostics and initial conditions. No I/O or graphics.

pub mod body;
pub mod diagnostics;
pub mod force;
pub mod integrator;
pub mod params;
pub mod rng;
pub mod scenarios;

pub use body::Bodies;
pub use diagnostics::Diagnostics;
pub use force::{DirectSolver, ForceSolver};
pub use glam::DVec3;
pub use integrator::{Euler, Integrator, Leapfrog};
pub use params::SimParams;
pub use scenarios::Scenario;
