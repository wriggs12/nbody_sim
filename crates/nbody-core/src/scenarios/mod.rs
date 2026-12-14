//! Initial conditions. Every scenario is returned in the center-of-mass frame
//! with zero net momentum.

mod basic;
mod cluster;
mod solar;

pub use basic::{FIGURE_EIGHT_PERIOD, figure_eight, kepler_period, two_body_circular};
pub use cluster::{plummer, plummer_collision, uniform_cube};
pub use solar::{G_AU_MSUN_YR, inner_solar_system};

use crate::Bodies;
use crate::rng::Rng;

/// A named, parameterised set of initial conditions.
///
/// With the `serde` feature this (de)serialises as a table tagged by `kind`,
/// e.g. `{ kind = "plummer", n = 2000 }`; omitted fields take the defaults
/// from [`Scenario::from_name`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(tag = "kind", rename_all = "snake_case")
)]
pub enum Scenario {
    TwoBody {
        #[cfg_attr(feature = "serde", serde(default = "defaults::one"))]
        m1: f64,
        #[cfg_attr(feature = "serde", serde(default = "defaults::one"))]
        m2: f64,
        #[cfg_attr(feature = "serde", serde(default = "defaults::one"))]
        separation: f64,
    },
    FigureEight,
    InnerSolarSystem,
    Plummer {
        #[cfg_attr(feature = "serde", serde(default = "defaults::n"))]
        n: usize,
    },
    PlummerCollision {
        #[cfg_attr(feature = "serde", serde(default = "defaults::n_collision"))]
        n: usize,
        #[cfg_attr(feature = "serde", serde(default = "defaults::separation"))]
        separation: f64,
        #[cfg_attr(feature = "serde", serde(default = "defaults::impact_parameter"))]
        impact_parameter: f64,
        #[cfg_attr(feature = "serde", serde(default = "defaults::approach_speed"))]
        approach_speed: f64,
    },
    UniformCube {
        #[cfg_attr(feature = "serde", serde(default = "defaults::n"))]
        n: usize,
        #[cfg_attr(feature = "serde", serde(default = "defaults::side"))]
        side: f64,
    },
}

mod defaults {
    pub fn one() -> f64 {
        1.0
    }
    pub fn n() -> usize {
        1000
    }
    pub fn n_collision() -> usize {
        2000
    }
    pub fn separation() -> f64 {
        6.0
    }
    pub fn impact_parameter() -> f64 {
        1.0
    }
    pub fn approach_speed() -> f64 {
        0.5
    }
    pub fn side() -> f64 {
        2.0
    }
}

impl Scenario {
    pub const NAMES: [&'static str; 6] = [
        "two_body",
        "figure_eight",
        "inner_solar_system",
        "plummer",
        "plummer_collision",
        "uniform_cube",
    ];

    /// The scenario with this name and default parameters. Dashes and
    /// underscores are interchangeable.
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name.replace('-', "_").as_str() {
            "two_body" => Self::TwoBody {
                m1: defaults::one(),
                m2: defaults::one(),
                separation: defaults::one(),
            },
            "figure_eight" => Self::FigureEight,
            "inner_solar_system" => Self::InnerSolarSystem,
            "plummer" => Self::Plummer { n: defaults::n() },
            "plummer_collision" => Self::PlummerCollision {
                n: defaults::n_collision(),
                separation: defaults::separation(),
                impact_parameter: defaults::impact_parameter(),
                approach_speed: defaults::approach_speed(),
            },
            "uniform_cube" => Self::UniformCube {
                n: defaults::n(),
                side: defaults::side(),
            },
            _ => return None,
        })
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::TwoBody { .. } => "two_body",
            Self::FigureEight => "figure_eight",
            Self::InnerSolarSystem => "inner_solar_system",
            Self::Plummer { .. } => "plummer",
            Self::PlummerCollision { .. } => "plummer_collision",
            Self::UniformCube { .. } => "uniform_cube",
        }
    }

    /// Change the body count. Fails for scenarios with a fixed number of bodies.
    pub fn set_body_count(&mut self, count: usize) -> Result<(), String> {
        match self {
            Self::Plummer { n }
            | Self::PlummerCollision { n, .. }
            | Self::UniformCube { n, .. } => {
                *n = count;
                Ok(())
            }
            _ => Err(format!(
                "scenario `{}` has a fixed number of bodies",
                self.name()
            )),
        }
    }

    /// Check parameters before building.
    pub fn validate(&self) -> Result<(), String> {
        let positive = |v: f64, what: &str| {
            if v > 0.0 && v.is_finite() {
                Ok(())
            } else {
                Err(format!("{what} must be positive, got {v}"))
            }
        };
        match *self {
            Self::TwoBody { m1, m2, separation } => {
                positive(m1, "m1")?;
                positive(m2, "m2")?;
                positive(separation, "separation")
            }
            Self::FigureEight | Self::InnerSolarSystem => Ok(()),
            Self::Plummer { n } | Self::UniformCube { n, .. } if n == 0 => {
                Err("n must be at least 1".into())
            }
            Self::PlummerCollision { n, .. } if n < 2 => Err("n must be at least 2".into()),
            Self::Plummer { .. } => Ok(()),
            Self::UniformCube { side, .. } => positive(side, "side"),
            Self::PlummerCollision {
                separation,
                approach_speed,
                impact_parameter,
                ..
            } => {
                positive(separation, "separation")?;
                if approach_speed.is_finite() && impact_parameter.is_finite() {
                    Ok(())
                } else {
                    Err("approach_speed and impact_parameter must be finite".into())
                }
            }
        }
    }

    /// Generate the bodies. `seed` only affects the randomised scenarios.
    pub fn build(&self, seed: u64) -> Bodies {
        let mut rng = Rng::new(seed);
        match *self {
            Self::TwoBody { m1, m2, separation } => {
                two_body_circular(m1, m2, separation, self.natural_g())
            }
            Self::FigureEight => figure_eight(),
            Self::InnerSolarSystem => inner_solar_system(),
            Self::Plummer { n } => plummer(n, &mut rng),
            Self::PlummerCollision {
                n,
                separation,
                impact_parameter,
                approach_speed,
            } => plummer_collision(n, separation, impact_parameter, approach_speed, &mut rng),
            Self::UniformCube { n, side } => uniform_cube(n, side, &mut rng),
        }
    }

    /// The gravitational constant of the unit system the scenario is built in.
    pub fn natural_g(&self) -> f64 {
        match self {
            Self::InnerSolarSystem => G_AU_MSUN_YR,
            _ => 1.0,
        }
    }

    /// A reasonable default timestep (in the scenario's time unit).
    pub fn default_dt(&self) -> f64 {
        match *self {
            Self::TwoBody { m1, m2, separation } => {
                kepler_period(m1, m2, separation, self.natural_g()) / 1000.0
            }
            Self::FigureEight => 1e-3,
            Self::InnerSolarSystem => 5e-4,
            Self::Plummer { .. } | Self::PlummerCollision { .. } => 5e-3,
            Self::UniformCube { .. } => 2e-3,
        }
    }

    /// A reasonable default softening length.
    pub fn default_softening(&self) -> f64 {
        match self {
            Self::TwoBody { .. } | Self::FigureEight | Self::InnerSolarSystem => 0.0,
            Self::Plummer { .. } | Self::PlummerCollision { .. } | Self::UniformCube { .. } => 0.05,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_name_round_trips() {
        for name in Scenario::NAMES {
            let s = Scenario::from_name(name).unwrap();
            assert_eq!(s.name(), name);
            s.validate().unwrap();
        }
        assert!(Scenario::from_name("plummer-collision").is_some());
        assert!(Scenario::from_name("nope").is_none());
    }

    #[test]
    fn set_body_count() {
        let mut s = Scenario::from_name("plummer").unwrap();
        s.set_body_count(42).unwrap();
        assert_eq!(s.build(0).len(), 42);
        assert!(Scenario::FigureEight.set_body_count(5).is_err());
    }

    #[test]
    fn seeds_are_reproducible() {
        let s = Scenario::from_name("plummer_collision").unwrap();
        assert_eq!(s.build(3).pos, s.build(3).pos);
        assert_ne!(s.build(3).pos, s.build(4).pos);
    }
}
