//! Run configuration: a TOML file, overridden by command-line flags, resolved
//! into concrete values.
//!
//! ```toml
//! seed = 42
//!
//! [scenario]
//! kind = "plummer"
//! n = 2000
//!
//! [sim]
//! dt = 0.005
//! steps = 2000
//! softening = 0.05
//! integrator = "leapfrog"   # or "euler"
//! # g = 1.0                 # defaults to the scenario's natural units
//!
//! [output]
//! snapshots = "out/plummer.bin"        # .csv for CSV, anything else binary
//! diagnostics = "out/plummer_diag.csv"
//! snapshot_every = 20
//! diagnostics_every = 20
//! ```

use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::ValueEnum;
use nbody_core::{Euler, Integrator, Leapfrog, Scenario};
use nbody_io::SnapshotFormat;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum IntegratorKind {
    Leapfrog,
    Euler,
}

impl IntegratorKind {
    pub fn build(self) -> Box<dyn Integrator> {
        match self {
            Self::Leapfrog => Box::new(Leapfrog::new()),
            Self::Euler => Box::new(Euler),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum FormatArg {
    Binary,
    Csv,
}

impl From<FormatArg> for SnapshotFormat {
    fn from(f: FormatArg) -> Self {
        match f {
            FormatArg::Binary => SnapshotFormat::Binary,
            FormatArg::Csv => SnapshotFormat::Csv,
        }
    }
}

/// The file layout. Every field is optional; [`ConfigFile::fill_defaults`]
/// fills in everything except the output paths.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ConfigFile {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub seed: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scenario: Option<Scenario>,
    pub sim: SimSection,
    pub output: OutputSection,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SimSection {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dt: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub steps: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub softening: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub g: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub integrator: Option<IntegratorKind>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OutputSection {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub snapshots: Option<PathBuf>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub format: Option<FormatArg>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<PathBuf>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub snapshot_every: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub diagnostics_every: Option<u64>,
}

/// Fully resolved settings for one run.
#[derive(Debug, Clone, PartialEq)]
pub struct RunConfig {
    pub seed: u64,
    pub scenario: Scenario,
    pub dt: f64,
    pub steps: u64,
    pub softening: f64,
    pub g: f64,
    pub integrator: IntegratorKind,
    pub snapshots: Option<(PathBuf, SnapshotFormat)>,
    pub diagnostics: Option<PathBuf>,
    pub snapshot_every: u64,
    pub diagnostics_every: u64,
}

impl ConfigFile {
    pub fn parse(text: &str) -> Result<Self> {
        Ok(toml::from_str(text)?)
    }

    pub fn load(path: &std::path::Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading config {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("parsing config {}", path.display()))
    }

    pub fn to_toml(&self) -> Result<String> {
        Ok(toml::to_string(self)?)
    }

    /// Fill every unset field that has a default (all but the output paths).
    pub fn fill_defaults(&mut self) -> Result<()> {
        let Some(scenario) = &self.scenario else {
            bail!(
                "no scenario given: use --scenario or a [scenario] table (one of: {})",
                Scenario::NAMES.join(", ")
            );
        };
        self.seed.get_or_insert(0);
        let sim = &mut self.sim;
        sim.dt.get_or_insert(scenario.default_dt());
        let steps = *sim.steps.get_or_insert(1000);
        sim.softening.get_or_insert(scenario.default_softening());
        sim.g.get_or_insert(scenario.natural_g());
        sim.integrator.get_or_insert(IntegratorKind::Leapfrog);

        let out = &mut self.output;
        let every = *out.snapshot_every.get_or_insert((steps / 100).max(1));
        out.diagnostics_every.get_or_insert(every);
        if let Some(path) = &out.snapshots {
            out.format
                .get_or_insert(match SnapshotFormat::from_path(path) {
                    SnapshotFormat::Csv => FormatArg::Csv,
                    SnapshotFormat::Binary => FormatArg::Binary,
                });
        }
        Ok(())
    }

    /// Validate a filled config and convert it to concrete settings.
    pub fn resolve(&self) -> Result<RunConfig> {
        let mut filled = self.clone();
        filled.fill_defaults()?;
        let ConfigFile {
            seed,
            scenario,
            sim,
            output,
        } = filled;
        let scenario = scenario.expect("filled");
        scenario.validate().map_err(anyhow::Error::msg)?;

        let cfg = RunConfig {
            seed: seed.unwrap(),
            dt: sim.dt.unwrap(),
            steps: sim.steps.unwrap(),
            softening: sim.softening.unwrap(),
            g: sim.g.unwrap(),
            integrator: sim.integrator.unwrap(),
            snapshots: output.snapshots.map(|p| (p, output.format.unwrap().into())),
            diagnostics: output.diagnostics,
            snapshot_every: output.snapshot_every.unwrap(),
            diagnostics_every: output.diagnostics_every.unwrap(),
            scenario,
        };

        if !(cfg.dt.is_finite() && cfg.dt > 0.0) {
            bail!("dt must be positive, got {}", cfg.dt);
        }
        if cfg.steps == 0 {
            bail!("steps must be at least 1");
        }
        if !(cfg.softening.is_finite() && cfg.softening >= 0.0) {
            bail!("softening must be non-negative, got {}", cfg.softening);
        }
        if !(cfg.g.is_finite() && cfg.g > 0.0) {
            bail!("g must be positive, got {}", cfg.g);
        }
        if cfg.snapshot_every == 0 || cfg.diagnostics_every == 0 {
            bail!("snapshot_every and diagnostics_every must be at least 1");
        }
        Ok(cfg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE: &str = r#"
        seed = 7

        [scenario]
        kind = "plummer"
        n = 300

        [sim]
        dt = 0.01
        steps = 50

        [output]
        snapshots = "out/x.csv"
    "#;

    #[test]
    fn parse_and_resolve() {
        let cfg = ConfigFile::parse(EXAMPLE).unwrap().resolve().unwrap();
        assert_eq!(cfg.seed, 7);
        assert_eq!(cfg.scenario, Scenario::Plummer { n: 300 });
        assert_eq!(cfg.dt, 0.01);
        assert_eq!(cfg.steps, 50);
        assert_eq!(cfg.softening, 0.05);
        assert_eq!(cfg.g, 1.0);
        assert_eq!(cfg.integrator, IntegratorKind::Leapfrog);
        assert_eq!(
            cfg.snapshots,
            Some(("out/x.csv".into(), SnapshotFormat::Csv))
        );
        assert_eq!(cfg.snapshot_every, 1);
        assert_eq!(cfg.diagnostics_every, 1);
    }

    #[test]
    fn scenario_fields_default() {
        let cfg = ConfigFile::parse("[scenario]\nkind = \"plummer_collision\"\n")
            .unwrap()
            .resolve()
            .unwrap();
        assert_eq!(
            cfg.scenario,
            Scenario::from_name("plummer_collision").unwrap()
        );
    }

    #[test]
    fn solar_system_uses_solar_units() {
        let cfg = ConfigFile::parse("[scenario]\nkind = \"inner_solar_system\"\n")
            .unwrap()
            .resolve()
            .unwrap();
        assert!((cfg.g - 4.0 * std::f64::consts::PI.powi(2)).abs() < 1e-12);
    }

    #[test]
    fn unknown_fields_are_rejected() {
        assert!(ConfigFile::parse("[sim]\nstepz = 5\n").is_err());
        assert!(ConfigFile::parse("[scenario]\nkind = \"nope\"\n").is_err());
    }

    #[test]
    fn missing_scenario_is_an_error() {
        let err = ConfigFile::default().resolve().unwrap_err().to_string();
        assert!(err.contains("no scenario"), "{err}");
    }

    #[test]
    fn invalid_values_are_rejected() {
        for bad in [
            "[scenario]\nkind = \"plummer\"\nn = 0\n",
            "[scenario]\nkind = \"figure_eight\"\n[sim]\ndt = -1.0\n",
            "[scenario]\nkind = \"figure_eight\"\n[sim]\nsteps = 0\n",
            "[scenario]\nkind = \"figure_eight\"\n[output]\nsnapshot_every = 0\n",
        ] {
            assert!(ConfigFile::parse(bad).unwrap().resolve().is_err(), "{bad}");
        }
    }

    #[test]
    fn filled_config_round_trips_through_toml() {
        let mut file = ConfigFile::parse(EXAMPLE).unwrap();
        file.fill_defaults().unwrap();
        let text = file.to_toml().unwrap();
        let reparsed = ConfigFile::parse(&text).unwrap();
        assert_eq!(reparsed, file, "{text}");
        assert_eq!(reparsed.resolve().unwrap(), file.resolve().unwrap());
    }
}
