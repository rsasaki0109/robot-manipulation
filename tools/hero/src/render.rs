//! Offscreen rendering with the RNE wgpu backend, supersampled.

use image::RgbaImage;
use rne_render::{Camera, RenderBackend, RenderScene};
use rne_render_wgpu::{CameraOrbit, WgpuRenderBackend};

use crate::scene::{c, FLOOR_Z};

/// Supersampling factor per axis.
const SS: u32 = 2;
const CLEAR: [f32; 4] = [0.030, 0.036, 0.048, 1.0];

pub(crate) struct Renderer {
    backend: WgpuRenderBackend,
}

/// A camera orbiting `focus` (Z-up planner coordinates).
pub(crate) fn orbit(yaw: f64, pitch: f64, distance: f64, focus: [f64; 3]) -> CameraOrbit {
    CameraOrbit {
        yaw_rad: yaw,
        pitch_rad: pitch,
        distance_m: distance,
        focus: c(focus),
    }
}

impl Renderer {
    pub(crate) fn new() -> Self {
        let mut backend = WgpuRenderBackend::new().expect("initialize wgpu");
        eprintln!("adapter: {}", backend.adapter_info().name);
        let mut sun = backend.sun();
        sun.direction = [0.45, 1.0, 0.55];
        sun.shadow_focus = Some(([0.3, FLOOR_Z, 0.0], 2.0));
        backend.set_sun(sun);
        Self { backend }
    }

    pub(crate) fn render(
        &mut self,
        scene: &RenderScene,
        w: u32,
        h: u32,
        orbit: &CameraOrbit,
    ) -> RgbaImage {
        let camera = Camera::new(w * SS, h * SS, 0.62);
        self.backend.reset_taa_history();
        let rgba = self
            .backend
            .render_scene_camera(&camera, &orbit.camera_transform(), scene, CLEAR)
            .expect("render")
            .color
            .rgba8;
        RgbaImage::from_raw(w, h, downsample(&rgba, w, h)).expect("frame size")
    }
}

fn downsample(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let (sw, ss) = ((w * SS) as usize, SS as usize);
    let (w, h) = (w as usize, h as usize);
    let mut out = vec![0u8; w * h * 4];
    for y in 0..h {
        for x in 0..w {
            for ch in 0..4 {
                let mut sum = 0u32;
                for dy in 0..ss {
                    for dx in 0..ss {
                        sum += u32::from(rgba[((y * ss + dy) * sw + x * ss + dx) * 4 + ch]);
                    }
                }
                out[(y * w + x) * 4 + ch] = (sum / (ss * ss) as u32) as u8;
            }
        }
    }
    out
}
