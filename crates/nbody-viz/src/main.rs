//! Real-time n-body visualizer.
//!
//! The simulation runs on its own thread (see [`sim`]); this thread only
//! handles input and draws the newest published frame.

mod render;
mod sim;

use clap::Parser;
use macroquad::prelude::*;
use nbody_core::Scenario;

use render::{ColorMode, OrbitCamera, ParticleRenderer};
use sim::{Command, Frame, IntegratorKind, Setup, SimHandle};

#[derive(Parser, Debug)]
#[command(version, about = "Real-time n-body visualizer")]
struct Args {
    /// Scenario to start with (keys 1–6 switch at runtime).
    #[arg(short, long, default_value = "plummer_collision")]
    scenario: String,
    /// Number of bodies, for scenarios that take one. Also applies after switching.
    #[arg(short, long)]
    n: Option<usize>,
    #[arg(long, default_value_t = 42)]
    seed: u64,
    /// Timestep for the starting scenario (default: the scenario's own).
    #[arg(long)]
    dt: Option<f64>,
    /// Softening for the starting scenario (default: the scenario's own).
    #[arg(long)]
    softening: Option<f64>,
    #[arg(long, value_enum, default_value_t = IntegratorKind::Leapfrog)]
    integrator: IntegratorKind,
    /// Initial playback speed multiplier.
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    /// Render for --frames frames, save the window to this PNG and exit.
    #[arg(long)]
    screenshot: Option<String>,
    /// Frames to render before taking the screenshot.
    #[arg(long, default_value_t = 180)]
    frames: u32,
}

impl Args {
    fn scenario(&self, name: &str) -> Result<Scenario, String> {
        let mut s = Scenario::from_name(name).ok_or_else(|| {
            format!(
                "unknown scenario `{name}` (expected one of: {})",
                Scenario::NAMES.join(", ")
            )
        })?;
        if let Some(n) = self.n {
            // Scenarios with a fixed body count ignore --n.
            if s.set_body_count(n).is_ok() {
                s.validate()?;
            }
        }
        Ok(s)
    }

    fn initial_setup(&self) -> Result<Setup, String> {
        let mut setup =
            Setup::with_defaults(self.scenario(&self.scenario)?, self.seed, self.integrator);
        if let Some(dt) = self.dt {
            if !(dt.is_finite() && dt > 0.0) {
                return Err(format!("dt must be positive, got {dt}"));
            }
            setup.dt = dt;
        }
        if let Some(eps) = self.softening {
            if !(eps.is_finite() && eps >= 0.0) {
                return Err(format!("softening must be non-negative, got {eps}"));
            }
            setup.softening = eps;
        }
        Ok(setup)
    }
}

fn window_conf() -> macroquad::conf::Conf {
    macroquad::conf::Conf {
        miniquad_conf: macroquad::miniquad::conf::Conf {
            window_title: "nbody-viz".to_owned(),
            window_width: 1280,
            window_height: 800,
            high_dpi: true,
            sample_count: 4,
            ..Default::default()
        },
        // Room for a full particle chunk (4 vertices, 6 indices each) per draw call.
        draw_call_vertex_capacity: render::CHUNK * 4,
        draw_call_index_capacity: render::CHUNK * 6,
        ..Default::default()
    }
}

fn main() {
    let args = Args::parse();
    let setup = match args.initial_setup() {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(2);
        }
    };
    macroquad::Window::from_config(window_conf(), run(args, setup));
}

struct View {
    camera: OrbitCamera,
    color_mode: ColorMode,
    size_px: f32,
    grid: bool,
    help: bool,
}

impl View {
    fn fit(frame: &Frame) -> Self {
        let small = frame.info.n <= 16;
        let by_group =
            small || matches!(frame.info.setup.scenario, Scenario::PlummerCollision { .. });
        Self {
            camera: OrbitCamera::framing(frame.info.extent),
            color_mode: if by_group {
                ColorMode::Group
            } else {
                ColorMode::Speed
            },
            size_px: if small { 14.0 } else { 4.0 },
            grid: true,
            help: true,
        }
    }

    /// Keep the user's display toggles but re-frame for a new run.
    fn refit(&mut self, frame: &Frame) {
        let fresh = Self::fit(frame);
        self.camera = fresh.camera;
        self.color_mode = fresh.color_mode;
        self.size_px = fresh.size_px;
    }
}

async fn run(args: Args, setup: Setup) {
    let sim = SimHandle::spawn(setup, args.speed);
    let mut renderer = ParticleRenderer::new();

    // Wait for the first frame so the camera can be framed to it.
    let mut frame = loop {
        if let Some(f) = sim.take_frame() {
            break f;
        }
        clear_background(BACKGROUND);
        next_frame().await;
    };
    let mut view = View::fit(&frame);
    let mut last_mouse: Option<Vec2> = None;
    let mut frames_drawn = 0_u32;

    loop {
        if let Some(f) = sim.take_frame() {
            if f.generation != frame.generation {
                renderer.reset();
                if f.info.setup.scenario.name() != frame.info.setup.scenario.name() {
                    view.refit(&f);
                }
            }
            frame = f;
        }

        handle_input(&args, &sim, &frame, &mut view, &mut last_mouse);

        clear_background(BACKGROUND);
        set_camera(&view.camera.camera());
        if view.grid {
            render::draw_reference_grid(frame.info.extent);
        }
        renderer.draw(&frame, &view.camera, view.color_mode, view.size_px);

        set_default_camera();
        draw_hud(&frame, &view);

        frames_drawn += 1;
        if let Some(path) = &args.screenshot
            && frames_drawn >= args.frames
        {
            get_screen_data().export_png(path);
            eprintln!("saved {path}");
            return;
        }
        next_frame().await;
    }
}

const BACKGROUND: Color = Color::new(0.015, 0.018, 0.035, 1.0);

fn handle_input(
    args: &Args,
    sim: &SimHandle,
    frame: &Frame,
    view: &mut View,
    last_mouse: &mut Option<Vec2>,
) {
    // Camera: drag to orbit, wheel or Q/E to zoom, arrows to orbit.
    let mouse = Vec2::from(mouse_position());
    if is_mouse_button_down(MouseButton::Left) {
        if let Some(prev) = *last_mouse {
            let d = mouse - prev;
            view.camera.orbit(d.x * 0.006, d.y * 0.006);
        }
        *last_mouse = Some(mouse);
    } else {
        *last_mouse = None;
    }
    let (_, wheel) = mouse_wheel();
    if wheel != 0.0 {
        view.camera.zoom((-wheel.clamp(-3.0, 3.0) * 0.1).exp());
    }
    let dt = get_frame_time().min(0.1);
    if is_key_down(KeyCode::Left) {
        view.camera.orbit(-1.5 * dt, 0.0);
    }
    if is_key_down(KeyCode::Right) {
        view.camera.orbit(1.5 * dt, 0.0);
    }
    if is_key_down(KeyCode::Up) {
        view.camera.orbit(0.0, 1.0 * dt);
    }
    if is_key_down(KeyCode::Down) {
        view.camera.orbit(0.0, -dt);
    }
    if is_key_down(KeyCode::Q) {
        view.camera.zoom((-1.5 * dt).exp());
    }
    if is_key_down(KeyCode::E) {
        view.camera.zoom((1.5 * dt).exp());
    }
    if is_key_pressed(KeyCode::F) {
        view.camera = OrbitCamera::framing(frame.info.extent);
    }

    // Playback.
    if is_key_pressed(KeyCode::Space) {
        sim.send(Command::TogglePause);
    }
    if is_key_pressed(KeyCode::Period) || is_key_pressed(KeyCode::S) {
        sim.send(Command::StepOnce);
    }
    if is_key_pressed(KeyCode::Minus) {
        sim.send(Command::ScaleSpeed(0.5));
    }
    if is_key_pressed(KeyCode::Equal) {
        sim.send(Command::ScaleSpeed(2.0));
    }
    if is_key_pressed(KeyCode::R) {
        sim.send(Command::Reset);
    }

    // Scenarios.
    const KEYS: [KeyCode; 6] = [
        KeyCode::Key1,
        KeyCode::Key2,
        KeyCode::Key3,
        KeyCode::Key4,
        KeyCode::Key5,
        KeyCode::Key6,
    ];
    for (key, name) in KEYS.iter().zip(Scenario::NAMES) {
        if is_key_pressed(*key) {
            match args.scenario(name) {
                Ok(s) => sim.send(Command::Load(Setup::with_defaults(
                    s,
                    args.seed,
                    args.integrator,
                ))),
                Err(e) => eprintln!("can't switch to {name}: {e}"),
            }
        }
    }

    // Display.
    if is_key_pressed(KeyCode::C) {
        view.color_mode = match view.color_mode {
            ColorMode::Speed => ColorMode::Group,
            ColorMode::Group => ColorMode::Speed,
        };
    }
    if is_key_pressed(KeyCode::LeftBracket) {
        view.size_px = (view.size_px / 1.25).max(1.0);
    }
    if is_key_pressed(KeyCode::RightBracket) {
        view.size_px = (view.size_px * 1.25).min(64.0);
    }
    if is_key_pressed(KeyCode::G) {
        view.grid = !view.grid;
    }
    if is_key_pressed(KeyCode::H) {
        view.help = !view.help;
    }
}

const HUD_TEXT: Color = Color::new(0.85, 0.88, 0.95, 1.0);
const HUD_DIM: Color = Color::new(0.55, 0.60, 0.70, 1.0);
const HUD_WARN: Color = Color::new(1.0, 0.75, 0.3, 1.0);

const HELP: &[&str] = &[
    "drag / arrows  orbit       wheel / Q E  zoom     F  reframe",
    "space  pause    S  step    - =  speed ×½ ×2      R  reset",
    "1-6  scenario   C  colour   [ ]  point size   G  grid   H  help",
];

fn draw_hud(frame: &Frame, view: &View) {
    // Sizes are in logical pixels; macroquad draws in physical ones.
    let k = screen_dpi_scale();
    let setup = &frame.info.setup;
    let mut lines: Vec<(String, Color)> = vec![
        (
            format!(
                "{}   n = {}   {}   dt = {}",
                setup.scenario.name(),
                frame.info.n,
                setup.integrator.name(),
                setup.dt
            ),
            HUD_TEXT,
        ),
        (
            format!(
                "t = {:.3}{}   step {}",
                frame.time,
                if matches!(setup.scenario, Scenario::InnerSolarSystem) {
                    " yr"
                } else {
                    ""
                },
                frame.step
            ),
            HUD_TEXT,
        ),
        (
            format!(
                "{} fps   {:.0} steps/s   speed ×{}",
                get_fps(),
                frame.steps_per_sec,
                format_mult(frame.speed_mult)
            ),
            HUD_TEXT,
        ),
        (
            format!("dE/E = {:.2e}", frame.energy_error),
            if frame.energy_error > 1e-2 {
                HUD_WARN
            } else {
                HUD_TEXT
            },
        ),
        (format!("colour: {}", view.color_mode.name()), HUD_DIM),
    ];
    if frame.paused {
        lines.push(("PAUSED".into(), HUD_WARN));
    }
    for (i, (text, color)) in lines.iter().enumerate() {
        draw_text(
            text,
            14.0 * k,
            (24.0 + 20.0 * i as f32) * k,
            17.0 * k,
            *color,
        );
    }

    if view.help {
        let h = screen_height();
        for (i, text) in HELP.iter().enumerate() {
            let y = h - (14.0 + 18.0 * (HELP.len() - 1 - i) as f32) * k;
            draw_text(text, 14.0 * k, y, 15.0 * k, HUD_DIM);
        }
    }
}

fn format_mult(m: f64) -> String {
    if m >= 1.0 {
        format!("{m}")
    } else {
        format!("1/{}", (1.0 / m).round())
    }
}
