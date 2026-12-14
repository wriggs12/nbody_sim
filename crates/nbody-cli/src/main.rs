//! Headless n-body runner.

mod config;
mod run;

use std::path::PathBuf;

use anyhow::{Result, anyhow};
use clap::{Args, Parser, Subcommand};
use nbody_core::Scenario;

use config::{ConfigFile, FormatArg, IntegratorKind};

#[derive(Parser)]
#[command(version, about = "Gravitational n-body simulator")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Run a simulation. Flags override values from --config.
    Run(Box<RunArgs>),
    /// List the built-in scenarios with their defaults.
    Scenarios,
}

#[derive(Args)]
struct RunArgs {
    /// TOML config file (see scenarios/ for examples).
    #[arg(short, long)]
    config: Option<PathBuf>,

    /// Scenario name; replaces the config's [scenario] with its defaults.
    #[arg(short, long)]
    scenario: Option<String>,
    /// Number of bodies, for scenarios that take one.
    #[arg(short, long)]
    n: Option<usize>,
    /// Random seed for generated initial conditions.
    #[arg(long)]
    seed: Option<u64>,

    #[arg(long)]
    steps: Option<u64>,
    #[arg(long)]
    dt: Option<f64>,
    #[arg(long)]
    softening: Option<f64>,
    /// Gravitational constant (defaults to the scenario's natural units).
    #[arg(long)]
    g: Option<f64>,
    #[arg(long, value_enum)]
    integrator: Option<IntegratorKind>,

    /// Snapshot output file (.csv for CSV, anything else binary).
    #[arg(short, long)]
    out: Option<PathBuf>,
    /// Snapshot format, overriding the file extension.
    #[arg(long, value_enum)]
    format: Option<FormatArg>,
    /// Diagnostics CSV output file.
    #[arg(short, long)]
    log: Option<PathBuf>,
    #[arg(long)]
    snapshot_every: Option<u64>,
    #[arg(long)]
    diagnostics_every: Option<u64>,

    /// Print the fully resolved config as TOML and exit without running.
    #[arg(long)]
    print_config: bool,
    /// No progress output.
    #[arg(short, long)]
    quiet: bool,
}

impl RunArgs {
    fn apply_to(&self, file: &mut ConfigFile) -> Result<()> {
        if let Some(name) = &self.scenario {
            let s = Scenario::from_name(name).ok_or_else(|| {
                anyhow!(
                    "unknown scenario `{name}` (expected one of: {})",
                    Scenario::NAMES.join(", ")
                )
            })?;
            file.scenario = Some(s);
        }
        if let Some(n) = self.n {
            let s = file
                .scenario
                .as_mut()
                .ok_or_else(|| anyhow!("--n needs a scenario"))?;
            s.set_body_count(n).map_err(anyhow::Error::msg)?;
        }
        fn set<T: Clone>(dst: &mut Option<T>, src: &Option<T>) {
            if src.is_some() {
                dst.clone_from(src);
            }
        }
        set(&mut file.seed, &self.seed);
        set(&mut file.sim.steps, &self.steps);
        set(&mut file.sim.dt, &self.dt);
        set(&mut file.sim.softening, &self.softening);
        set(&mut file.sim.g, &self.g);
        set(&mut file.sim.integrator, &self.integrator);
        set(&mut file.output.snapshots, &self.out);
        set(&mut file.output.format, &self.format);
        set(&mut file.output.diagnostics, &self.log);
        set(&mut file.output.snapshot_every, &self.snapshot_every);
        set(&mut file.output.diagnostics_every, &self.diagnostics_every);
        // A new snapshot path re-derives the format from its extension.
        if self.out.is_some() && self.format.is_none() {
            file.output.format = None;
        }
        Ok(())
    }
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Scenarios => {
            for name in Scenario::NAMES {
                let s = Scenario::from_name(name).unwrap();
                println!(
                    "{name:<20} dt = {:<10.6} softening = {:<5} G = {:.6}",
                    s.default_dt(),
                    s.default_softening(),
                    s.natural_g()
                );
            }
            Ok(())
        }
        Command::Run(args) => {
            let mut file = match &args.config {
                Some(path) => ConfigFile::load(path)?,
                None => ConfigFile::default(),
            };
            args.apply_to(&mut file)?;
            let cfg = file.resolve()?;
            if args.print_config {
                file.fill_defaults()?;
                print!("{}", file.to_toml()?);
                return Ok(());
            }
            run::run(&cfg, args.quiet)?;
            Ok(())
        }
    }
}
