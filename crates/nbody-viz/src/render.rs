//! Orbit camera and additive point-sprite rendering.
//!
//! Simulation coordinates are z-up and the planar scenarios orbit in the xy
//! plane. Macroquad is y-up, so a body at sim (x, y, z) is drawn at (x, z, y):
//! orbital planes lie flat on the reference grid.

use macroquad::miniquad::{BlendFactor, BlendState, BlendValue, Equation, PipelineParams};
use macroquad::models::Vertex;
use macroquad::prelude::*;

use crate::sim::Frame;

pub fn to_render(p: [f32; 3]) -> Vec3 {
    vec3(p[0], p[2], p[1])
}

pub struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub fovy: f32,
}

impl OrbitCamera {
    pub fn framing(extent: f32) -> Self {
        Self {
            yaw: 0.7,
            pitch: 0.6,
            distance: extent * 3.2,
            fovy: 45f32.to_radians(),
        }
    }

    pub fn eye(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        vec3(cp * cy, sp, cp * sy) * self.distance
    }

    pub fn camera(&self) -> Camera3D {
        Camera3D {
            position: self.eye(),
            target: Vec3::ZERO,
            up: Vec3::Y,
            fovy: self.fovy,
            projection: Projection::Perspective,
            ..Default::default()
        }
    }

    pub fn orbit(&mut self, dyaw: f32, dpitch: f32) {
        self.yaw += dyaw;
        self.pitch = (self.pitch + dpitch).clamp(-1.55, 1.55);
    }

    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance * factor).clamp(1e-3, 1e6);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorMode {
    Speed,
    Group,
}

impl ColorMode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Speed => "speed",
            Self::Group => "group",
        }
    }
}

/// Per-body colours for small systems; index 0 is warm so a central star
/// (the Sun is body 0 of the solar system) reads as one.
const BODY_PALETTE: [[f32; 3]; 8] = [
    [1.00, 0.85, 0.35],
    [0.70, 0.72, 0.75],
    [0.95, 0.80, 0.55],
    [0.35, 0.60, 1.00],
    [1.00, 0.45, 0.30],
    [0.55, 0.95, 0.55],
    [0.85, 0.50, 1.00],
    [0.40, 0.95, 0.95],
];
const CLUSTER_PALETTE: [[f32; 3]; 2] = [[0.40, 0.62, 1.00], [1.00, 0.58, 0.30]];

/// Blue → cyan → white → orange, for speed in [0, 1].
fn speed_ramp(t: f32) -> [f32; 3] {
    const STOPS: [(f32, [f32; 3]); 4] = [
        (0.0, [0.25, 0.35, 1.00]),
        (0.45, [0.30, 0.85, 1.00]),
        (0.75, [1.00, 1.00, 1.00]),
        (1.0, [1.00, 0.62, 0.25]),
    ];
    let t = t.clamp(0.0, 1.0);
    for w in STOPS.windows(2) {
        let ((t0, a), (t1, b)) = (w[0], w[1]);
        if t <= t1 {
            let u = (t - t0) / (t1 - t0);
            return [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * u);
        }
    }
    STOPS[3].1
}

const VERTEX: &str = r#"#version 100
attribute vec3 position;
attribute vec2 texcoord;
attribute vec4 color0;

varying lowp vec2 uv;
varying lowp vec4 color;

uniform mat4 Model;
uniform mat4 Projection;

void main() {
    gl_Position = Projection * Model * vec4(position, 1);
    color = color0 / 255.0;
    uv = texcoord;
}"#;

/// A soft round sprite: Gaussian halo plus a bright core.
const FRAGMENT: &str = r#"#version 100
precision mediump float;
varying lowp vec4 color;
varying lowp vec2 uv;

uniform sampler2D Texture;

void main() {
    vec2 d = uv * 2.0 - 1.0;
    float r2 = dot(d, d);
    float a = exp(-r2 * 4.0) + 0.6 * exp(-r2 * 30.0);
    gl_FragColor = vec4(color.rgb, color.a * a) * texture2D(Texture, vec2(0.5));
}"#;

/// Particles per mesh. Four vertices each, so this must fit the draw-call
/// capacities set in the window config.
pub const CHUNK: usize = 8192;

pub struct ParticleRenderer {
    material: Material,
    mesh: Mesh,
    /// Smoothed speed that maps to the top of the colour ramp.
    speed_scale: f32,
}

impl ParticleRenderer {
    pub fn new() -> Self {
        let material = load_material(
            ShaderSource::Glsl {
                vertex: VERTEX,
                fragment: FRAGMENT,
            },
            MaterialParams {
                pipeline_params: PipelineParams {
                    // Additive: overlapping stars brighten instead of occluding.
                    color_blend: Some(BlendState::new(
                        Equation::Add,
                        BlendFactor::Value(BlendValue::SourceAlpha),
                        BlendFactor::One,
                    )),
                    ..Default::default()
                },
                ..Default::default()
            },
        )
        .expect("particle shader");
        Self {
            material,
            mesh: Mesh {
                vertices: Vec::new(),
                indices: Vec::new(),
                texture: None,
            },
            speed_scale: 0.0,
        }
    }

    /// Forget the speed normalisation (after a reset or scenario switch).
    pub fn reset(&mut self) {
        self.speed_scale = 0.0;
    }

    /// Draw every body as a camera-facing sprite `size_px` pixels across.
    /// Must be called with `cam` as the active camera.
    pub fn draw(&mut self, frame: &Frame, cam: &OrbitCamera, mode: ColorMode, size_px: f32) {
        let n = frame.pos.len();
        if n == 0 {
            return;
        }

        if mode == ColorMode::Speed {
            // 95th-percentile speed, smoothed so colours don't flicker.
            let mut s = frame.speed.clone();
            let k = (n * 95 / 100).min(n - 1);
            let (_, p95, _) = s.select_nth_unstable_by(k, f32::total_cmp);
            let target = p95.max(1e-12);
            self.speed_scale = if self.speed_scale == 0.0 {
                target
            } else {
                self.speed_scale + (target - self.speed_scale) * 0.05
            };
        }

        let alpha = if n > 1000 { 0.55 } else { 1.0 };
        let eye = cam.eye();
        let forward = (-eye).normalize();
        let right = forward.cross(Vec3::Y).normalize();
        let up = right.cross(forward);
        // World size of one logical pixel at unit depth. screen_height() is
        // in physical pixels on HiDPI displays, so scale by the DPI factor.
        let px_per_depth = 2.0 * (cam.fovy * 0.5).tan() * screen_dpi_scale() / screen_height();

        gl_use_material(&self.material);
        for start in (0..n).step_by(CHUNK) {
            let end = (start + CHUNK).min(n);
            let mesh = &mut self.mesh;
            mesh.vertices.clear();
            mesh.indices.clear();
            for i in start..end {
                let p = to_render(frame.pos[i]);
                let depth = (p - eye).dot(forward);
                if depth <= 0.0 {
                    continue;
                }
                let half = 0.5 * size_px * px_per_depth * depth;
                let (r, u) = (right * half, up * half);
                let rgb = match mode {
                    ColorMode::Speed => speed_ramp(frame.speed[i] / self.speed_scale),
                    ColorMode::Group => {
                        let g = frame.info.groups[i] as usize;
                        if frame.info.n <= 16 {
                            BODY_PALETTE[g % BODY_PALETTE.len()]
                        } else {
                            CLUSTER_PALETTE[g % CLUSTER_PALETTE.len()]
                        }
                    }
                };
                let color = [rgb[0], rgb[1], rgb[2], alpha].map(|c| (c * 255.0).round() as u8);
                let base = mesh.vertices.len() as u16;
                for (corner, uv) in [
                    (p - r - u, vec2(0.0, 0.0)),
                    (p + r - u, vec2(1.0, 0.0)),
                    (p + r + u, vec2(1.0, 1.0)),
                    (p - r + u, vec2(0.0, 1.0)),
                ] {
                    mesh.vertices.push(Vertex {
                        position: corner,
                        uv,
                        color,
                        normal: Vec4::ZERO,
                    });
                }
                mesh.indices.extend_from_slice(&[
                    base,
                    base + 1,
                    base + 2,
                    base,
                    base + 2,
                    base + 3,
                ]);
            }
            draw_mesh(mesh);
        }
        gl_use_default_material();
    }
}

/// A faint grid in the reference plane (sim z = 0), scaled to the system.
pub fn draw_reference_grid(extent: f32) {
    // A round spacing near extent / 2.
    let raw = extent * 0.5;
    let mag = 10f32.powf(raw.log10().floor());
    let spacing = [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * mag)
        .find(|&s| s >= raw)
        .unwrap_or(raw);
    draw_grid(
        16,
        spacing,
        Color::new(0.30, 0.35, 0.50, 0.30),
        Color::new(0.20, 0.23, 0.32, 0.18),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ramp_endpoints() {
        assert_eq!(speed_ramp(0.0), [0.25, 0.35, 1.00]);
        assert_eq!(speed_ramp(1.0), [1.00, 0.62, 0.25]);
        assert_eq!(speed_ramp(7.0), speed_ramp(1.0));
        assert_eq!(speed_ramp(0.75), [1.0, 1.0, 1.0]);
    }

    #[test]
    fn camera_orbit_clamps_pitch() {
        let mut c = OrbitCamera::framing(1.0);
        c.orbit(0.0, 10.0);
        assert!(c.pitch < std::f32::consts::FRAC_PI_2);
        assert!((c.eye().length() - c.distance).abs() < 1e-4);
    }
}
