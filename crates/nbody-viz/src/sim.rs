//! The simulation thread. It owns the bodies, steps them at a target rate in
//! real time, and publishes the latest frame for the renderer to pick up.
//!
//! Rendering never waits on physics: the renderer takes whatever frame is newest
//! and the simulation never blocks on the renderer. If the solver cannot keep
//! up with the requested rate it runs flat out and the missed time is dropped.

use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use nbody_core::{
    Bodies, Diagnostics, DirectSolver, Euler, Integrator, Leapfrog, Scenario, SimParams,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum IntegratorKind {
    Leapfrog,
    Euler,
}

impl IntegratorKind {
    fn build(self) -> Box<dyn Integrator + Send> {
        match self {
            Self::Leapfrog => Box::new(Leapfrog::new()),
            Self::Euler => Box::new(Euler),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Leapfrog => "leapfrog",
            Self::Euler => "euler",
        }
    }
}

/// Everything needed to (re)build a run.
#[derive(Debug, Clone, PartialEq)]
pub struct Setup {
    pub scenario: Scenario,
    pub seed: u64,
    pub dt: f64,
    pub softening: f64,
    pub g: f64,
    pub integrator: IntegratorKind,
}

impl Setup {
    /// A scenario with its own default timestep, softening and units.
    pub fn with_defaults(scenario: Scenario, seed: u64, integrator: IntegratorKind) -> Self {
        Self {
            dt: scenario.default_dt(),
            softening: scenario.default_softening(),
            g: scenario.natural_g(),
            scenario,
            seed,
            integrator,
        }
    }
}

/// Simulated time per wall-clock second at speed ×1, chosen per scenario so
/// that each one evolves at a watchable pace.
pub fn base_time_rate(scenario: &Scenario) -> f64 {
    match scenario {
        Scenario::TwoBody { .. } => 1.0,
        Scenario::FigureEight => 1.5,
        Scenario::InnerSolarSystem => 0.25, // years per second
        Scenario::Plummer { .. } => 1.0,
        Scenario::PlummerCollision { .. } => 1.5,
        Scenario::UniformCube { .. } => 0.4,
    }
}

/// Facts about a run that don't change while it plays.
#[derive(Debug)]
pub struct RunInfo {
    pub setup: Setup,
    pub n: usize,
    /// Colour group per body: the two clusters of a collision, or one group
    /// per body for small systems.
    pub groups: Vec<u8>,
    /// Typical size of the system (90th-percentile distance from the centre),
    /// used to frame the camera.
    pub extent: f32,
}

impl RunInfo {
    fn new(setup: Setup, bodies: &Bodies) -> Self {
        let n = bodies.len();
        let groups = match setup.scenario {
            Scenario::PlummerCollision { .. } => (0..n).map(|i| u8::from(i >= n / 2)).collect(),
            _ if n <= 16 => (0..n as u8).collect(),
            _ => vec![0; n],
        };
        let mut r: Vec<f64> = bodies.pos.iter().map(|p| p.length()).collect();
        let extent = if r.is_empty() {
            1.0
        } else {
            let k = (r.len() * 9 / 10).min(r.len() - 1);
            let (_, v, _) = r.select_nth_unstable_by(k, f64::total_cmp);
            *v
        };
        Self {
            setup,
            n,
            groups,
            extent: if extent > 0.0 { extent as f32 } else { 1.0 },
        }
    }
}

/// One published state of the simulation.
#[derive(Debug, Clone)]
pub struct Frame {
    pub info: Arc<RunInfo>,
    /// Bumped on every reset or scenario switch.
    pub generation: u64,
    pub pos: Vec<[f32; 3]>,
    pub speed: Vec<f32>,
    pub time: f64,
    pub step: u64,
    pub energy_error: f64,
    pub steps_per_sec: f64,
    pub paused: bool,
    pub speed_mult: f64,
}

#[derive(Debug, Clone)]
pub enum Command {
    TogglePause,
    /// Pause (if running) and advance exactly one step.
    StepOnce,
    /// Multiply the playback speed.
    ScaleSpeed(f64),
    /// Rebuild the current scenario from its initial conditions.
    Reset,
    /// Switch to a different run.
    Load(Setup),
}

/// Bodies plus integrator state for one run.
struct Sim {
    info: Arc<RunInfo>,
    bodies: Bodies,
    integrator: Box<dyn Integrator + Send>,
    solver: DirectSolver,
    params: SimParams,
    initial: Diagnostics,
    energy_error: f64,
    step: u64,
}

impl Sim {
    fn new(setup: Setup) -> Self {
        let bodies = setup.scenario.build(setup.seed);
        let params = SimParams {
            g: setup.g,
            softening: setup.softening,
            ..Default::default()
        };
        let initial = Diagnostics::measure(&bodies, &params);
        Self {
            integrator: setup.integrator.build(),
            info: Arc::new(RunInfo::new(setup, &bodies)),
            bodies,
            solver: DirectSolver,
            params,
            initial,
            energy_error: 0.0,
            step: 0,
        }
    }

    fn advance(&mut self) {
        let dt = self.info.setup.dt;
        self.integrator
            .step(&mut self.bodies, &mut self.solver, &self.params, dt);
        self.step += 1;
    }

    fn time(&self) -> f64 {
        self.step as f64 * self.info.setup.dt
    }

    fn measure(&mut self) {
        self.energy_error =
            Diagnostics::measure(&self.bodies, &self.params).relative_energy_error(&self.initial);
    }
}

struct Playback {
    paused: bool,
    speed_mult: f64,
    generation: u64,
    steps_per_sec: f64,
}

fn publish(slot: &Mutex<Option<Frame>>, sim: &Sim, pb: &Playback) {
    let frame = Frame {
        info: sim.info.clone(),
        generation: pb.generation,
        pos: sim
            .bodies
            .pos
            .iter()
            .map(|p| [p.x as f32, p.y as f32, p.z as f32])
            .collect(),
        speed: sim.bodies.vel.iter().map(|v| v.length() as f32).collect(),
        time: sim.time(),
        step: sim.step,
        energy_error: sim.energy_error,
        steps_per_sec: pb.steps_per_sec,
        paused: pb.paused,
        speed_mult: pb.speed_mult,
    };
    *slot.lock().unwrap() = Some(frame);
}

/// Handle to the running simulation thread. Dropping it stops the thread.
pub struct SimHandle {
    tx: Sender<Command>,
    latest: Arc<Mutex<Option<Frame>>>,
}

impl SimHandle {
    pub fn spawn(setup: Setup, speed_mult: f64) -> Self {
        let (tx, rx) = mpsc::channel();
        let latest = Arc::new(Mutex::new(None));
        let slot = latest.clone();
        thread::Builder::new()
            .name("nbody-sim".into())
            .spawn(move || run(setup, speed_mult, &rx, &slot))
            .expect("spawning simulation thread");
        Self { tx, latest }
    }

    pub fn send(&self, cmd: Command) {
        // The thread only exits once this handle is gone.
        let _ = self.tx.send(cmd);
    }

    /// The newest frame published since the last call, if any.
    pub fn take_frame(&self) -> Option<Frame> {
        self.latest.lock().unwrap().take()
    }
}

/// Longest a batch of steps may run before the thread checks for commands
/// and publishes again.
const BATCH_BUDGET: Duration = Duration::from_millis(16);
/// Minimum gap between published frames while running.
const PUBLISH_INTERVAL: Duration = Duration::from_millis(8);

fn run(setup: Setup, speed_mult: f64, rx: &Receiver<Command>, slot: &Mutex<Option<Frame>>) {
    let mut sim = Sim::new(setup);
    let mut pb = Playback {
        paused: false,
        speed_mult,
        generation: 0,
        steps_per_sec: 0.0,
    };
    publish(slot, &sim, &pb);

    let mut debt = 0.0_f64; // steps owed to keep up with real time
    let mut last_tick = Instant::now();
    let mut last_publish = Instant::now();
    let mut rate_window = (Instant::now(), 0_u64);
    let mut last_measure = Instant::now();
    let mut measure_interval = Duration::from_millis(250);

    loop {
        // Commands. Block briefly while paused so an idle thread doesn't spin.
        let mut changed = false;
        let first = if pb.paused {
            match rx.recv_timeout(Duration::from_millis(100)) {
                Ok(c) => Some(c),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => return,
            }
        } else {
            match rx.try_recv() {
                Ok(c) => Some(c),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => return,
            }
        };
        let mut next = first;
        while let Some(cmd) = next {
            changed = true;
            match cmd {
                Command::TogglePause => pb.paused = !pb.paused,
                Command::StepOnce => {
                    pb.paused = true;
                    sim.advance();
                    sim.measure();
                }
                Command::ScaleSpeed(k) => {
                    pb.speed_mult = (pb.speed_mult * k).clamp(1.0 / 64.0, 64.0)
                }
                Command::Reset => {
                    sim = Sim::new(sim.info.setup.clone());
                    pb.generation += 1;
                }
                Command::Load(setup) => {
                    sim = Sim::new(setup);
                    pb.generation += 1;
                }
            }
            next = rx.try_recv().ok();
        }

        if pb.paused {
            debt = 0.0;
            pb.steps_per_sec = 0.0;
            last_tick = Instant::now();
            rate_window = (last_tick, 0);
            if changed {
                publish(slot, &sim, &pb);
            }
            continue;
        }

        // Run the steps owed since the last tick, within a time budget.
        let now = Instant::now();
        let rate = base_time_rate(&sim.info.setup.scenario) * pb.speed_mult / sim.info.setup.dt;
        debt += now.duration_since(last_tick).as_secs_f64() * rate;
        last_tick = now;
        let deadline = now + BATCH_BUDGET;
        let mut done = 0_u64;
        while debt >= 1.0 {
            sim.advance();
            debt -= 1.0;
            done += 1;
            if Instant::now() >= deadline {
                // Can't keep up: drop the backlog instead of spiralling.
                debt = debt.min(1.0);
                break;
            }
        }
        rate_window.1 += done;

        let now = Instant::now();
        let window = now.duration_since(rate_window.0);
        if window >= Duration::from_millis(500) {
            pb.steps_per_sec = rate_window.1 as f64 / window.as_secs_f64();
            rate_window = (now, 0);
        }
        if now.duration_since(last_measure) >= measure_interval {
            let t0 = Instant::now();
            sim.measure();
            // The O(n²) energy sum must not eat much of the step budget.
            measure_interval = (t0.elapsed() * 10).max(Duration::from_millis(250));
            last_measure = Instant::now();
        }
        if changed || now.duration_since(last_publish) >= PUBLISH_INTERVAL {
            publish(slot, &sim, &pb);
            last_publish = now;
        }
        if done == 0 {
            let wait = ((1.0 - debt) / rate).clamp(0.0, 0.002);
            thread::sleep(Duration::from_secs_f64(wait));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup(name: &str) -> Setup {
        Setup::with_defaults(
            Scenario::from_name(name).unwrap(),
            1,
            IntegratorKind::Leapfrog,
        )
    }

    /// Wait for a frame that satisfies `pred`.
    fn wait_for(h: &SimHandle, pred: impl Fn(&Frame) -> bool) -> Frame {
        let start = Instant::now();
        loop {
            if let Some(f) = h.take_frame()
                && pred(&f)
            {
                return f;
            }
            assert!(start.elapsed() < Duration::from_secs(5), "timed out");
            thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn collision_groups_split_in_half() {
        let s = setup("plummer_collision");
        let info = RunInfo::new(s.clone(), &s.scenario.build(1));
        assert_eq!(info.groups.iter().filter(|&&g| g == 0).count(), info.n / 2);
        assert!(info.extent > 1.0);
    }

    #[test]
    fn small_systems_get_one_group_per_body() {
        let s = setup("inner_solar_system");
        let info = RunInfo::new(s.clone(), &s.scenario.build(1));
        assert_eq!(info.groups, vec![0, 1, 2, 3, 4]);
    }

    #[test]
    fn runs_pauses_steps_and_resets() {
        let h = SimHandle::spawn(setup("figure_eight"), 1.0);
        let f = wait_for(&h, |f| f.step > 10);
        assert_eq!(f.pos.len(), 3);
        assert!(f.energy_error < 1e-6);

        h.send(Command::TogglePause);
        let paused = wait_for(&h, |f| f.paused);
        h.send(Command::StepOnce);
        let stepped = wait_for(&h, |f| f.step == paused.step + 1);
        assert!(stepped.paused);

        h.send(Command::Reset);
        let reset = wait_for(&h, |f| f.generation == 1);
        assert_eq!(reset.step, 0);
        assert!(reset.paused, "reset keeps the playback state");
    }

    #[test]
    fn load_switches_scenario() {
        let h = SimHandle::spawn(setup("two_body"), 1.0);
        h.send(Command::ScaleSpeed(2.0));
        h.send(Command::Load(setup("inner_solar_system")));
        let f = wait_for(&h, |f| f.generation == 1);
        assert_eq!(f.info.n, 5);
        assert_eq!(f.speed_mult, 2.0);
    }
}
