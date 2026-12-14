//! The simulation loop: integrate, write snapshots and diagnostics, report.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use nbody_core::{Diagnostics, DirectSolver, SimParams};
use nbody_io::{
    BinarySnapshotWriter, CsvSnapshotWriter, DiagnosticsLog, FrameSink, SnapshotFormat,
};

use crate::config::RunConfig;

#[derive(Debug, Clone)]
pub struct Summary {
    pub steps: u64,
    pub frames_written: u64,
    pub final_energy_error: f64,
    pub max_energy_error: f64,
    pub wall_time: Duration,
}

fn create(path: &Path) -> Result<BufWriter<File>> {
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)
            .with_context(|| format!("creating directory {}", dir.display()))?;
    }
    let file = File::create(path).with_context(|| format!("creating {}", path.display()))?;
    Ok(BufWriter::new(file))
}

/// Run the simulation. Progress goes to stderr unless `quiet`.
pub fn run(cfg: &RunConfig, quiet: bool) -> Result<Summary> {
    let mut bodies = cfg.scenario.build(cfg.seed);
    let params = SimParams {
        g: cfg.g,
        softening: cfg.softening,
        ..Default::default()
    };
    let mut solver = DirectSolver;
    let mut integrator = cfg.integrator.build();

    let mut snapshots: Option<Box<dyn FrameSink>> = match &cfg.snapshots {
        None => None,
        Some((path, SnapshotFormat::Binary)) => Some(Box::new(BinarySnapshotWriter::new(
            create(path)?,
            &bodies.mass,
        )?)),
        Some((path, SnapshotFormat::Csv)) => Some(Box::new(CsvSnapshotWriter::new(
            create(path)?,
            bodies.len(),
        )?)),
    };
    let mut log = match &cfg.diagnostics {
        Some(path) => Some(DiagnosticsLog::new(create(path)?)?),
        None => None,
    };

    if !quiet {
        eprintln!(
            "{}: {} bodies, {} steps of dt = {} ({} integrator, softening {})",
            cfg.scenario.name(),
            bodies.len(),
            cfg.steps,
            cfg.dt,
            format!("{:?}", cfg.integrator).to_lowercase(),
            cfg.softening,
        );
    }

    let initial = Diagnostics::measure(&bodies, &params);
    let mut frames_written = 0;
    let mut max_err: f64 = 0.0;
    let mut last_err = 0.0;

    if let Some(log) = &mut log {
        log.write(0, 0.0, &initial, 0.0)?;
    }
    if let Some(s) = &mut snapshots {
        s.write_frame(0, 0.0, &bodies.pos)?;
        frames_written += 1;
    }

    let start = Instant::now();
    let mut last_report = start;
    for step in 1..=cfg.steps {
        integrator.step(&mut bodies, &mut solver, &params, cfg.dt);
        let time = step as f64 * cfg.dt;

        if step % cfg.snapshot_every == 0
            && let Some(s) = &mut snapshots
        {
            s.write_frame(step, time, &bodies.pos)?;
            frames_written += 1;
        }

        let is_last = step == cfg.steps;
        if step % cfg.diagnostics_every == 0 || is_last {
            let d = Diagnostics::measure(&bodies, &params);
            last_err = d.relative_energy_error(&initial);
            max_err = max_err.max(last_err);
            if let Some(log) = &mut log {
                log.write(step, time, &d, last_err)?;
            }
            if !quiet && last_report.elapsed() >= Duration::from_secs(1) && !is_last {
                last_report = Instant::now();
                let rate = step as f64 / start.elapsed().as_secs_f64();
                eprintln!(
                    "  step {step:>8}/{}  t = {time:<10.4}  dE/E = {last_err:.3e}  ({rate:.0} steps/s)",
                    cfg.steps
                );
            }
        }
    }
    let wall_time = start.elapsed();

    if let Some(s) = &mut snapshots {
        s.flush().context("writing snapshots")?;
    }
    if let Some(log) = &mut log {
        log.flush().context("writing diagnostics")?;
    }

    let summary = Summary {
        steps: cfg.steps,
        frames_written,
        final_energy_error: last_err,
        max_energy_error: max_err,
        wall_time,
    };
    if !quiet {
        print_summary(cfg, &summary)?;
    }
    Ok(summary)
}

fn print_summary(cfg: &RunConfig, s: &Summary) -> Result<()> {
    let mut err = std::io::stderr().lock();
    let secs = s.wall_time.as_secs_f64();
    writeln!(
        err,
        "done in {secs:.3} s ({:.0} steps/s), t_end = {}",
        s.steps as f64 / secs,
        s.steps as f64 * cfg.dt
    )?;
    writeln!(
        err,
        "relative energy error: final {:.3e}, max {:.3e} (sampled every {} steps)",
        s.final_energy_error, s.max_energy_error, cfg.diagnostics_every
    )?;
    if let Some((path, _)) = &cfg.snapshots {
        writeln!(
            err,
            "wrote {} frames to {}",
            s.frames_written,
            path.display()
        )?;
    }
    if let Some(path) = &cfg.diagnostics {
        writeln!(err, "wrote diagnostics to {}", path.display())?;
    }
    Ok(())
}
