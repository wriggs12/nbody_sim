/// Physical and numerical parameters shared by solvers and integrators.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimParams {
    /// Gravitational constant (1.0 in N-body units, 4π² in AU/M☉/yr).
    pub g: f64,
    /// Plummer softening length ε; avoids the singularity as r → 0.
    pub softening: f64,
    /// Barnes–Hut opening angle (unused by the direct solver).
    pub theta: f64,
}

impl Default for SimParams {
    fn default() -> Self {
        Self {
            g: 1.0,
            softening: 0.0,
            theta: 0.5,
        }
    }
}
