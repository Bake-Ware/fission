//! `fission-app render`: one still image of a design, headless, through
//! the same renderer the viewport uses (no window).

use std::path::PathBuf;

use eframe::wgpu;
use fission_model::Document;
use glam::Vec3;

use crate::viewport::{Camera, Frame, StandardView, ViewportRenderer};
use crate::worker;

/// Where the camera looks from and what it frames.
#[derive(Clone, Debug, PartialEq)]
pub struct View {
    pub standard: StandardView,
    /// Degrees round +Z from +X to where the eye sits (front is -90, right
    /// is 0, home is -60); replaces the standard view's.
    pub azimuth: Option<f32>,
    /// Degrees the eye sits above the XY plane (home is 30).
    pub elevation: Option<f32>,
    /// Frame this box (min, max) instead of the whole model.
    pub frame: Option<([f32; 3], [f32; 3])>,
    /// Look at this point instead of the middle of what's framed.
    pub target: Option<[f32; 3]>,
    /// Closer by this factor once framed (2 = twice as large).
    pub zoom: f32,
    /// Eye distance from the target, in mm, instead of fitting.
    pub distance: Option<f32>,
    /// Vertical field of view, in degrees.
    pub fov: Option<f32>,
}

impl Default for View {
    fn default() -> Self {
        View { standard: StandardView::Home, azimuth: None, elevation: None, frame: None, target: None, zoom: 1.0, distance: None, fov: None }
    }
}

impl View {
    /// The camera for an image of this aspect (width / height) showing
    /// `points` (the corners of what's in the scene).
    pub fn camera(&self, points: &[Vec3], aspect: f32) -> Camera {
        let mut camera = Camera::default();
        camera.set_view(self.standard);
        if let Some(a) = self.azimuth {
            camera.yaw = a.to_radians();
        }
        if let Some(e) = self.elevation {
            camera.pitch = e.clamp(-89.9, 89.9).to_radians();
        }
        if let Some(fov) = self.fov {
            camera.fov_y = fov.clamp(1.0, 120.0).to_radians();
        }
        match self.frame {
            Some((lo, hi)) => camera.fit_points(&corners(lo, hi), aspect, 0.06),
            None => camera.fit_points(points, aspect, 0.06),
        }
        if let Some(target) = self.target {
            camera.target = target.into();
        }
        if let Some(distance) = self.distance {
            camera.distance = distance.max(0.05);
        }
        camera.distance /= self.zoom.max(1e-3);
        camera
    }
}

pub struct Options {
    pub view: View,
    pub size: [u32; 2],
    pub dark: bool,
    pub grid: bool,
    pub out: PathBuf,
}

/// A GPU device with no window.
pub fn gpu() -> Result<(wgpu::Device, wgpu::Queue), String> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        ..Default::default()
    }))
    .map_err(|e| format!("no GPU adapter for headless rendering: {e}"))?;
    pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).map_err(|e| format!("can't open the GPU: {e}"))
}

/// Each body's appearance, in display order.
pub fn body_colors(doc: &Document, bodies: &[worker::MeshBody]) -> Vec<[f32; 4]> {
    bodies.iter().map(|b| crate::viewport::appearance(doc.features.get(b.created_by).and_then(|f| f.color))).collect()
}

/// Render the design as built; the summary line, and whether any feature failed.
pub fn run(doc: &Document, kernel: &mut worker::Kernel, opts: &Options) -> Result<(String, bool), String> {
    let mut regen = kernel.regenerate(doc, None)?;
    let failed = crate::report_problems(doc, &regen.status) || (doc.scene.is_some() && regen.scene.is_none());
    for e in &regen.errors {
        eprintln!("fission: {e}");
    }
    // A scene shows as itself, beside the bodies it doesn't take in.
    if let Some(scene) = regen.scene.take() {
        regen.bodies = crate::worker::scene_display(doc, regen.bodies, scene);
    }
    if regen.bodies.is_empty() && opts.view.frame.is_none() {
        return Err("the design has no bodies to render".into());
    }
    let points: Vec<Vec3> = regen.bodies.iter().flat_map(|b| box_corners(&b.mesh.positions)).map(Vec3::from).collect();
    let camera = opts.view.camera(&points, opts.size[0] as f32 / opts.size[1] as f32);

    crate::ui::theme::use_dark(opts.dark);
    let (device, queue) = gpu()?;
    let limit = device.limits().max_texture_dimension_2d;
    if opts.size.iter().any(|&s| s > limit) {
        return Err(format!("--size: this GPU renders at most {limit} pixels a side"));
    }
    let mut renderer = ViewportRenderer::new(&device);
    if !opts.grid {
        renderer.hide_grid();
    }
    renderer.set_meshes(&device, &queue, regen.bodies.iter().enumerate().map(|(k, b)| (k, &b.mesh)));
    let frame = Frame {
        view_proj: camera.view_proj(glam::Vec2::new(opts.size[0] as f32, opts.size[1] as f32)),
        eye: camera.eye(),
        hovered: 0,
        selected: Vec::new(),
        selected_bodies: Vec::new(),
        clip: None,
        colors: body_colors(doc, &regen.bodies),
    };
    let rgba = renderer.render_pixels(&device, &queue, opts.size, &frame);
    if rgba.is_empty() {
        return Err("the GPU returned no image".into());
    }
    if let Some(dir) = opts.out.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(&opts.out, crate::png::encode_rgba(opts.size[0], opts.size[1], &rgba)).map_err(|e| format!("{}: {e}", opts.out.display()))?;
    let summary = format!("rendered {} bodies to {} ({}x{})", regen.bodies.len(), opts.out.display(), opts.size[0], opts.size[1]);
    Ok((summary, failed))
}

/// The 8 corners of a box.
fn corners(lo: [f32; 3], hi: [f32; 3]) -> Vec<Vec3> {
    (0..8).map(|i| Vec3::from(std::array::from_fn::<f32, 3, _>(|k| if i >> k & 1 == 0 { lo[k] } else { hi[k] }))).collect()
}

/// The 8 corners of a point cloud's box.
pub fn box_corners(points: &[[f32; 3]]) -> Vec<[f32; 3]> {
    if points.is_empty() {
        return Vec::new();
    }
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    corners(lo, hi).iter().map(Vec3::to_array).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec2;

    fn model() -> Vec<Vec3> {
        corners([-20.0, -10.0, 0.0], [20.0, 10.0, 60.0])
    }

    /// How much of the image the points span, as (width, height) fractions.
    fn span(camera: &Camera, points: &[Vec3], size: Vec2) -> Vec2 {
        let px: Vec<Vec2> = points.iter().map(|&p| camera.project(p, size).unwrap()).collect();
        let lo = px.iter().fold(Vec2::splat(f32::INFINITY), |a, &b| a.min(b));
        let hi = px.iter().fold(Vec2::splat(f32::NEG_INFINITY), |a, &b| a.max(b));
        assert!(lo.min_element() >= -0.5 && hi.x <= size.x + 0.5 && hi.y <= size.y + 0.5, "inside the image: {lo} {hi}");
        (hi - lo) / size
    }

    #[test]
    fn the_whole_model_is_framed_by_default() {
        let size = Vec2::new(800.0, 600.0);
        let camera = View::default().camera(&model(), size.x / size.y);
        let s = span(&camera, &model(), size);
        assert!(s.max_element() > 0.85, "fills the image: {s}");
        // The home view: from the front right, above.
        assert!((camera.yaw.to_degrees() + 60.0).abs() < 1e-3 && (camera.pitch.to_degrees() - 30.0).abs() < 1e-3);
    }

    #[test]
    fn standard_views_and_angles_place_the_eye() {
        let eye_dir = |view: View| {
            let c = view.camera(&model(), 1.5);
            (c.eye() - c.target).normalize()
        };
        assert!(eye_dir(View { standard: StandardView::Front, ..Default::default() }).distance(-Vec3::Y) < 1e-4);
        assert!(eye_dir(View { standard: StandardView::Right, ..Default::default() }).distance(Vec3::X) < 1e-4);
        // Azimuth turns round Z from +X; elevation lifts the eye.
        assert!(eye_dir(View { azimuth: Some(90.0), elevation: Some(0.0), ..Default::default() }).distance(Vec3::Y) < 1e-4);
        let up = eye_dir(View { standard: StandardView::Front, elevation: Some(45.0), ..Default::default() });
        assert!(up.distance(Vec3::new(0.0, -1.0, 1.0).normalize()) < 1e-4, "{up}");
        // Straight down is held just short of the pole.
        assert!(eye_dir(View { elevation: Some(120.0), ..Default::default() }).z > 0.999);
    }

    #[test]
    fn zoom_distance_target_and_box() {
        let size = Vec2::new(900.0, 600.0);
        let fitted = View::default().camera(&model(), 1.5);
        let closer = View { zoom: 2.0, ..Default::default() }.camera(&model(), 1.5);
        assert!((closer.distance * 2.0 - fitted.distance).abs() < 1e-3);
        assert_eq!(closer.target, fitted.target);
        let set = View { distance: Some(500.0), target: Some([1.0, 2.0, 3.0]), zoom: 2.0, ..Default::default() }.camera(&model(), 1.5);
        assert_eq!((set.distance, set.target), (250.0, Vec3::new(1.0, 2.0, 3.0)));
        // A box frames just that part of the model, wherever the model is.
        let (lo, hi) = ([10.0, 0.0, 40.0], [20.0, 10.0, 60.0]);
        let boxed = View { standard: StandardView::Front, frame: Some((lo, hi)), ..Default::default() }.camera(&model(), 1.5);
        let s = span(&boxed, &corners(lo, hi), size);
        assert!(s.y > 0.85, "{s}");
        assert!(boxed.distance < fitted.distance / 2.0);
    }
}
