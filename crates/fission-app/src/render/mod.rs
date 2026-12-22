//! Pictures of designs, headless, through the renderer the viewport uses.
//!
//! A [`Shot`] says what a picture shows: camera, size, style, section,
//! materials. A [`Model`] is a design as built. A [`Stage`] puts one in
//! front of the other and takes frames, each in a [`Pose`]: where the
//! section plane is and where a joint has moved its bodies. A still is one
//! frame; an animation is many. The command line (see [`cli`]) is one way in.

pub mod cli;
mod encode;
mod lines;
pub mod look;
mod section;
mod sheet;
mod view;

use std::borrow::Cow;
use std::path::Path;

use eframe::wgpu;
use fission_kernel::Mesh;
use fission_model::{Document, Material, Rigid};
use glam::{Vec2, Vec3};

pub use section::Section;
pub use view::View;

use crate::motion::moved_mesh;
use crate::viewport::{Camera, Frame, Hatch, Style, Surface, ViewportRenderer};
use crate::worker::{self, SCENE_BODY};
use look::Appearance;

/// What a picture shows, for stills and animations alike.
#[derive(Clone, Debug)]
pub struct Shot {
    pub view: View,
    pub size: [u32; 2],
    pub dark: bool,
    pub grid: bool,
    /// One color behind everything instead of a gradient (smaller GIFs).
    pub flat: bool,
    pub style: Style,
    /// Draw the mesh's triangles instead of the edges.
    pub triangles: bool,
    pub section: Option<section::Spec>,
    /// Cut away the other side.
    pub flip: bool,
    /// Bodies the section leaves whole, and bodies left out, by name.
    pub uncut: Vec<String>,
    pub hide: Vec<String>,
    /// Materials over the design's own: for one body, or for all.
    pub materials: Vec<(Option<String>, Material)>,
    /// Draw a key of names and colors in the corner.
    pub legend: bool,
}

impl Default for Shot {
    fn default() -> Self {
        Shot {
            view: View::default(),
            size: [1280, 800],
            dark: false,
            grid: true,
            flat: false,
            style: Style::Shaded,
            triangles: false,
            section: None,
            flip: false,
            uncut: Vec::new(),
            hide: Vec::new(),
            materials: Vec::new(),
            legend: false,
        }
    }
}

/// One body of a built design.
pub struct Part {
    pub name: String,
    pub created_by: usize,
    pub mesh: Mesh,
    pub color: Option<[f32; 3]>,
    pub material: Option<Material>,
    /// Set for a library part: how far its geometry can be trusted.
    pub library: Option<fission_parts::Trust>,
}

/// A design as built.
pub struct Model {
    pub doc: Document,
    pub parts: Vec<Part>,
    /// Some feature failed (the messages went to stderr).
    pub failed: bool,
    pub status: Vec<fission_model::FeatureStatus>,
}

impl Model {
    /// Build `doc`. Pictures its materials name are found from `folder`.
    pub fn build(doc: Document, kernel: &mut worker::Kernel, folder: Option<&Path>) -> Result<Model, String> {
        let mut regen = kernel.regenerate(&doc, None)?;
        let failed = crate::report_problems(&doc, &regen.status);
        for e in &regen.errors {
            eprintln!("fission: {e}");
        }
        // A scene shows as itself, beside the bodies it doesn't take in.
        if let Some(scene) = regen.scene.take() {
            regen.bodies = worker::scene_display(&doc, regen.bodies, scene);
        }
        let parts = regen
            .bodies
            .into_iter()
            .map(|b| {
                let (color, mut material) = match (&doc.scene, doc.features.get(b.created_by)) {
                    (Some(s), _) if b.created_by == SCENE_BODY => (s.color, s.material.clone()),
                    (_, Some(f)) => (f.color, f.material.clone()),
                    _ => (None, None),
                };
                if let (Some(Material::Image { path, .. }), Some(folder)) = (&mut material, folder) {
                    *path = folder.join(&*path).to_string_lossy().into_owned();
                }
                Part { name: b.name, created_by: b.created_by, mesh: b.mesh, color, material, library: b.part }
            })
            .collect();
        Ok(Model { doc, parts, failed, status: regen.status })
    }

    /// The part `name` names: its body, else the feature that made it.
    fn find(&self, name: &str) -> Result<usize, String> {
        let feature = |p: &Part| self.doc.features.get(p.created_by).map_or("", |f| f.name.as_str());
        let named = |same: &dyn Fn(&str) -> bool| self.parts.iter().position(|p| same(&p.name)).or_else(|| self.parts.iter().position(|p| same(feature(p))));
        named(&|n| n == name).or_else(|| named(&|n| n.eq_ignore_ascii_case(name))).ok_or_else(|| {
            let names: Vec<&str> = self.parts.iter().map(|p| p.name.as_str()).collect();
            format!("no body named '{name}' (bodies: {})", names.join(", "))
        })
    }
}

/// One picture of `doc`, written to `out`.
pub fn picture(doc: Document, kernel: &mut worker::Kernel, shot: &Shot, out: &Path) -> Result<(), String> {
    let model = Model::build(doc, kernel, None)?;
    let mut studio = Studio::open()?;
    let taken = Stage::set(&mut studio, &model, shot, &[])?.take(&Pose::default())?;
    encode::write_png(out, shot.size, &taken.rgba).map(|_| ())
}

/// A GPU with no window, and the renderer on it.
pub struct Studio {
    device: wgpu::Device,
    queue: wgpu::Queue,
    renderer: ViewportRenderer,
}

impl Studio {
    pub fn open() -> Result<Studio, String> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..Default::default()
        }))
        .map_err(|e| format!("no GPU adapter for headless rendering: {e}"))?;
        // Big designs need big vertex buffers: take what the GPU offers.
        let limits = adapter.limits();
        let descriptor = wgpu::DeviceDescriptor { required_limits: limits, ..Default::default() };
        let (device, queue) = pollster::block_on(adapter.request_device(&descriptor)).map_err(|e| format!("can't open the GPU: {e}"))?;
        let renderer = ViewportRenderer::new(&device);
        Ok(Studio { device, queue, renderer })
    }
}

/// Where things are in one frame.
#[derive(Clone, Copy, Default)]
pub struct Pose<'a> {
    pub section: Option<Section>,
    /// A joint's motion, and the bodies it moves (by creating feature).
    pub joint: Option<(Rigid, &'a [usize])>,
}

/// A model set up in front of the camera for a shot.
pub struct Stage<'a> {
    studio: &'a mut Studio,
    pub shot: Shot,
    pub camera: Camera,
    /// The shown bodies, with what each looks like and whether the section
    /// leaves it whole.
    pub cast: Vec<Actor<'a>>,
    /// Drawn over every frame, in the lower left corner.
    key: Option<sheet::Picture>,
}

pub struct Actor<'a> {
    pub part: &'a Part,
    pub appearance: Appearance,
    pub material: Option<Material>,
    pub uncut: bool,
}

/// A frame, and which of the cast the section cut in it.
pub struct Taken {
    pub rgba: Vec<u8>,
    pub cut: Vec<bool>,
}

impl<'a> Stage<'a> {
    /// `poses` are the ones frames will be taken in: the camera takes in
    /// everything they pass through.
    pub fn set(studio: &'a mut Studio, model: &'a Model, shot: &Shot, poses: &[Pose]) -> Result<Stage<'a>, String> {
        let limit = studio.device.limits().max_texture_dimension_2d;
        if shot.size.iter().any(|&s| s > limit) {
            return Err(format!("--size: this GPU renders at most {limit} pixels a side"));
        }
        let hidden = shot.hide.iter().map(|n| model.find(n)).collect::<Result<Vec<_>, _>>()?;
        let uncut = shot.uncut.iter().map(|n| model.find(n)).collect::<Result<Vec<_>, _>>()?;
        let mut materials: Vec<Option<Material>> = model.parts.iter().map(|p| p.material.clone()).collect();
        for (name, material) in &shot.materials {
            match name {
                Some(name) => materials[model.find(name)?] = Some(material.clone()),
                // What the design makes. A board isn't printed plastic, so a
                // library part changes only by name.
                None => materials.iter_mut().zip(&model.parts).filter(|(_, p)| p.library.is_none()).for_each(|(m, _)| *m = Some(material.clone())),
            }
        }
        // Looks are given out over the whole model, so hiding a body doesn't
        // recolor the others.
        let bodies: Vec<_> = model.parts.iter().zip(&materials).map(|(p, m)| (p.color, m.as_ref(), &p.mesh)).collect();
        let (appearances, pictures) = look::appearances(&bodies)?;
        let cast: Vec<Actor> = model
            .parts
            .iter()
            .zip(appearances.into_iter().zip(materials))
            .enumerate()
            .filter(|(i, _)| !hidden.contains(i))
            .map(|(i, (part, (appearance, material)))| Actor { part, appearance, material, uncut: uncut.contains(&i) })
            .collect();
        if cast.is_empty() && shot.view.frame.is_none() {
            return Err("the design has no bodies to render".into());
        }

        let still = [Pose::default()];
        let mut points: Vec<Vec3> = Vec::new();
        for actor in &cast {
            let corners = view::box_corners(&actor.part.mesh.positions);
            for pose in if poses.is_empty() { &still } else { poses } {
                match pose.joint.filter(|(_, moves)| moves.contains(&actor.part.created_by)) {
                    Some((t, _)) => points.extend(corners.iter().map(|&c| Vec3::from(t.point(c.map(f64::from)).map(|x| x as f32)))),
                    None => {
                        points.extend(corners.iter().map(|&c| Vec3::from(c)));
                        break;
                    }
                }
            }
        }
        let camera = shot.view.camera(&points, shot.size[0] as f32 / shot.size[1] as f32);

        crate::ui::theme::use_dark(shot.dark);
        studio.renderer.set_pictures(&studio.device, &studio.queue, &pictures);
        if shot.grid {
            studio.renderer.set_grid(&studio.device, &fission_kernel::Plane::XY, 10.0, 25);
        } else {
            studio.renderer.hide_grid();
        }
        let mut stage = Stage { studio, shot: shot.clone(), camera, cast, key: None };
        if shot.legend {
            let rows = stage.legend();
            stage.key = Some(sheet::legend(&stage.studio.device, &stage.studio.queue, &rows, shot.size[0] as f32 / 1280.0));
        }
        Ok(stage)
    }

    pub fn legend(&self) -> Vec<(String, [f32; 3], [f32; 3])> {
        self.cast.iter().map(|a| (a.part.name.clone(), a.appearance.color, a.appearance.cap)).collect()
    }

    /// The bodies a section goes through.
    pub fn cut_meshes(&self) -> Vec<&'a Mesh> {
        self.cast.iter().filter(|a| !a.uncut).map(|a| &a.part.mesh).collect()
    }

    /// Where a section goes in this shot.
    pub fn section(&self, spec: &section::Spec) -> Result<Section, String> {
        spec.resolve(&self.cut_meshes(), -self.camera.forward().as_dvec3(), self.shot.flip)
    }

    pub fn take(&mut self, pose: &Pose) -> Result<Taken, String> {
        let eye = self.camera.eye();
        // Drawn at twice the size and averaged down: thin lines, hatches and
        // layer lines come out smooth and still from frame to frame.
        let limit = self.studio.device.limits().max_texture_dimension_2d;
        let finer = if self.shot.size.iter().all(|s| s * 2 <= limit) { 2 } else { 1 };
        let drawn = self.shot.size.map(|s| s * finer);
        let [w, h] = drawn.map(|s| s as f32);
        // Sizes on screen follow the image's: a thumbnail isn't all lines.
        let scale = (w.min(h * 1.6) / 1280.0).max(0.6 * finer as f32);
        let pixel = 2.0 * (self.camera.fov_y / 2.0).tan() / h;

        let mut looks: Vec<_> = self.cast.iter().map(|a| a.appearance.look).collect();
        let mut meshes: Vec<Cow<Mesh>> = Vec::with_capacity(self.cast.len());
        let mut cut_loops: Vec<Vec<Vec<[f32; 3]>>> = vec![Vec::new(); self.cast.len()];
        let mut cuts: Vec<(usize, section::Cut)> = Vec::new();
        for (i, actor) in self.cast.iter().enumerate() {
            let mut mesh = Cow::Borrowed(&actor.part.mesh);
            if let Some((t, _)) = pose.joint.filter(|(_, moves)| moves.contains(&actor.part.created_by)) {
                looks[i].rest = look::undo(&t);
                mesh = Cow::Owned(moved_mesh(&mesh, &t));
            }
            if let Some(section) = pose.section.filter(|_| !actor.uncut) {
                cuts.push((i, section::cut(&mesh, &section)));
                mesh = Cow::Owned(Mesh::default());
            }
            meshes.push(mesh);
        }
        // Where bodies overlap, the smaller one's cut face shows.
        let was_cut: Vec<bool> = (0..self.cast.len()).map(|i| cuts.iter().any(|(k, c)| *k == i && c.area > 0.0)).collect();
        cuts.sort_by(|a, b| b.1.area.total_cmp(&a.1.area));
        let lift = pose.section.map_or(glam::DVec3::ZERO, |s| s.normal()) * (self.camera.distance as f64 * 2e-5);
        for (rank, (i, mut cut)) in cuts.into_iter().enumerate() {
            cut.lift(lift * rank as f64);
            cut_loops[i] = cut.outlines;
            meshes[i] = Cow::Owned(cut.mesh);
        }

        let mut strokes = Vec::new();
        for ((actor, mesh), loops) in self.cast.iter().zip(&meshes).zip(&cut_loops) {
            let ink = self.ink(actor);
            match self.shot.style {
                _ if self.shot.triangles => lines::triangles(mesh, ink, &mut strokes),
                Style::Shaded => lines::polylines(&mesh.edges, ink, &mut strokes),
                Style::Wireframe | Style::Xray => {
                    lines::polylines(&mesh.edges, ink, &mut strokes);
                    lines::silhouettes(mesh, eye, ink, &mut strokes);
                }
            }
            lines::outlines(loops, if self.shot.dark { [0.0, 0.0, 0.0, 1.0] } else { [0.05, 0.06, 0.08, 1.0] }, &mut strokes);
        }

        let Studio { device, queue, renderer } = &mut *self.studio;
        renderer.set_meshes(device, queue, meshes.iter().enumerate().map(|(k, m)| (k, m.as_ref())));
        renderer.set_strokes(device, queue, &strokes);
        let palette = crate::ui::theme::palette();
        let frame = Frame {
            view_proj: self.camera.view_proj(Vec2::new(w, h)),
            eye,
            looks,
            style: self.shot.style,
            stroke: [1.5 * scale, pixel],
            hatch: pose.section.map(|s| {
                let (u, v) = s.basis();
                Hatch { u: u.as_vec3(), v: v.as_vec3(), spacing: 11.0 * scale * pixel * self.camera.distance }
            }),
            background: self.shot.flat.then(|| if self.shot.dark { palette.bg_bottom.map(|c| c * 0.6) } else { [0.90, 0.91, 0.93] }),
            ..Default::default()
        };
        let mut rgba = renderer.render_pixels(device, queue, drawn, &frame);
        if rgba.is_empty() {
            return Err("the GPU returned no image".into());
        }
        if finer == 2 {
            rgba = halve(&rgba, drawn[0] as usize);
        }
        if let Some(key) = &self.key {
            let margin = (12.0 * scale) as u32 / finer;
            let y = self.shot.size[1].saturating_sub(key.size[1] + margin);
            key.paste(&mut rgba, self.shot.size, [margin, y]);
        }
        Ok(Taken { rgba, cut: was_cut })
    }

    /// The color of a body's lines.
    fn ink(&self, actor: &Actor) -> [f32; 4] {
        let filed = actor.part.mesh.face_colors.iter().any(Option::is_some);
        let own = match actor.appearance.look.color {
            // Its faces' colors come from its file.
            [.., 0.0] if filed => crate::viewport::appearance(Some(actor.appearance.color)),
            own => own,
        };
        let (c, colored) = (Vec3::from_slice(&own[..3]), own[3] > 0.0);
        let bright = |c: Vec3| c.dot(Vec3::new(0.2126, 0.7152, 0.0722)).max(1e-3);
        let dark = self.shot.dark;
        if self.shot.style == Style::Shaded {
            let clear = matches!(actor.appearance.look.surface, Surface::Clear { .. });
            // Dark bodies get lighter lines, or they'd have none.
            return if colored && !clear && bright(c) < 0.03 { [0.16, 0.17, 0.19, 1.0] } else { [0.12, 0.14, 0.17, 1.0] };
        }
        let c = match (colored, dark) {
            (false, false) => Vec3::new(0.10, 0.14, 0.20),
            (false, true) => Vec3::new(0.60, 0.70, 0.80),
            // The body's color, dark or light enough to read on the ground.
            (true, false) => c * (0.13 / bright(c)).min(1.0),
            (true, true) => (c * (0.45 / bright(c)).max(1.0)).min(Vec3::ONE).lerp(Vec3::ONE, 0.15),
        };
        c.extend(if self.shot.style == Style::Xray { 0.75 } else { 1.0 }).to_array()
    }
}

/// Each pixel the average of four (`width` is even, and so is the height).
fn halve(rgba: &[u8], width: usize) -> Vec<u8> {
    let row = width * 4;
    let mut out = Vec::with_capacity(rgba.len() / 4);
    for rows in rgba.chunks_exact(row * 2) {
        let (a, b) = rows.split_at(row);
        for (a, b) in a.chunks_exact(8).zip(b.chunks_exact(8)) {
            out.extend((0..4).map(|k| ((a[k] as u16 + a[k + 4] as u16 + b[k] as u16 + b[k + 4] as u16 + 2) / 4) as u8));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halving_averages_blocks_of_four() {
        // 4x2 pixels: a block of 0, 0, 100, 101 and a block of 8s.
        let px = |v: u8| [v, v, v, 255];
        let image: Vec<u8> = [px(0), px(0), px(8), px(8), px(100), px(101), px(8), px(8)].concat();
        assert_eq!(halve(&image, 4), [px(50), px(8)].concat());
    }
}
