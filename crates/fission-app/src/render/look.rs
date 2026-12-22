//! What each body looks like in a picture: its color, its material, and the
//! hatch on its cut faces. Every body gets a hatch of its own and, where
//! several share a color, a shade of its own, so parts that touch read apart.

use std::path::Path;

use fission_kernel::Mesh;
use fission_model::{Material, Rigid};

use crate::viewport::{appearance, BodyLook, CanvasImage, Surface};

/// For bodies the design gives no color, when there are several (sRGB).
const PART_COLORS: [[f32; 3]; 10] = [
    [0.36, 0.55, 0.78],
    [0.91, 0.56, 0.26],
    [0.42, 0.66, 0.40],
    [0.80, 0.38, 0.36],
    [0.58, 0.47, 0.76],
    [0.28, 0.66, 0.65],
    [0.86, 0.72, 0.30],
    [0.83, 0.50, 0.67],
    [0.62, 0.48, 0.37],
    [0.52, 0.58, 0.66],
];

/// The default gray, as sRGB (the shader's own, for the legend).
const GRAY: [f32; 3] = [0.854, 0.871, 0.892];

/// Slants of the hatch, in degrees, and how far apart its lines are.
const HATCHES: [(f32, f32); 8] = [(45.0, 1.0), (-45.0, 1.0), (15.0, 1.15), (75.0, 0.85), (-15.0, 0.85), (-75.0, 1.15), (45.0, 1.8), (-45.0, 1.8)];

/// Shades for the cut faces of bodies that share a color.
const SHADES: [f32; 4] = [0.0, -0.30, 0.35, -0.55];

/// A body as the pictures show it.
#[derive(Clone, Debug, PartialEq)]
pub struct Appearance {
    /// sRGB, for captions and legends.
    pub color: [f32; 3],
    pub cap: [f32; 3],
    pub look: BodyLook,
}

/// Toward white (above 0) or black.
fn shade(c: [f32; 3], by: f32) -> [f32; 3] {
    c.map(|v| if by >= 0.0 { v + (1.0 - v) * by } else { v * (1.0 + by) })
}

fn alike(a: [f32; 3], b: [f32; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() < 0.08)
}

/// Appearances for bodies with these colors and materials, in order, and the
/// pictures their materials show.
pub fn appearances(bodies: &[(Option<[f32; 3]>, Option<&Material>, &Mesh)]) -> Result<(Vec<Appearance>, Vec<CanvasImage>), String> {
    let mut pictures: Vec<CanvasImage> = Vec::new();
    let mut paths: Vec<&str> = Vec::new();
    // A library part's file may color its faces: with nothing said over them,
    // they show, and their mean stands for the part.
    let filed = |b: &(Option<[f32; 3]>, Option<&Material>, &Mesh)| {
        b.0.or(b.1.and_then(Material::default_color)).is_none().then(|| mean_face_color(b.2)).flatten()
    };
    let bare = |b: &(Option<[f32; 3]>, Option<&Material>, &Mesh)| b.0.or(b.1.and_then(Material::default_color)).or(filed(b)).is_none();
    let several = bodies.iter().filter(|b| bare(b)).count() > 1;
    let mut next = 0;
    let mut out: Vec<Appearance> = Vec::new();
    for (i, body) in bodies.iter().enumerate() {
        let (own, material, mesh) = *body;
        let mut color = own.or(material.and_then(Material::default_color));
        let faces = filed(body);
        if color.is_none() && faces.is_none() && several {
            color = Some(PART_COLORS[next % PART_COLORS.len()]);
            next += 1;
        }
        let mut shown = color.or(faces).unwrap_or(GRAY);
        let surface = match material {
            None => Surface::Plain,
            Some(Material::Printed { layer, up }) => Surface::Printed { layer: *layer as f32, up: unit(*up) },
            Some(Material::Clear { opacity }) => Surface::Clear { opacity: *opacity as f32 },
            Some(Material::Metal { brushed }) => Surface::Metal { brushed: *brushed },
            Some(Material::Rubber) => Surface::Rubber,
            Some(Material::Circuit) => Surface::Circuit { up: thinnest(mesh) },
            Some(Material::Image { path, size }) => {
                let layer = match paths.iter().position(|p| *p == path) {
                    Some(k) => k,
                    None => {
                        pictures.push(crate::ui::canvas::load(Path::new(path))?);
                        paths.push(path);
                        paths.len() - 1
                    }
                };
                let mean = average(&pictures[layer]);
                shown = std::array::from_fn(|k| shown[k] * mean[k]);
                Surface::Picture { layer: layer as u32, size: size.map(|s| s as f32), origin: low_corner(mesh) }
            }
        };
        let twins = out.iter().filter(|a| alike(a.color, shown)).count();
        // One shade further each time round the hatches, or they'd pair up again.
        let cap = shade(shown, SHADES[(twins + twins / HATCHES.len()) % SHADES.len()]);
        let (slant, pitch) = HATCHES[i % HATCHES.len()];
        let [r, g, b, _] = appearance(Some(cap));
        let look = BodyLook { color: appearance(color), surface, cap: [r, g, b], slant: slant.to_radians(), pitch, ..Default::default() };
        out.push(Appearance { color: shown, cap, look });
    }
    Ok((out, pictures))
}

/// One body's look, for the editor's viewport (which has no pictures to lay
/// on bodies yet: those show in their color).
pub fn plain_look(color: Option<[f32; 3]>, material: Option<&Material>, mesh: &Mesh) -> BodyLook {
    let material = material.filter(|m| !matches!(m, Material::Image { .. }));
    match appearances(&[(color, material, mesh)]) {
        Ok((looks, _)) => looks[0].look,
        Err(_) => BodyLook { color: appearance(color), ..Default::default() },
    }
}

/// The colors a mesh's faces have of their own, averaged over their area.
fn mean_face_color(mesh: &Mesh) -> Option<[f32; 3]> {
    let (mut sum, mut all) = ([0.0f64; 3], 0.0);
    for (i, color) in mesh.face_colors.iter().enumerate() {
        let Some(c) = color else { continue };
        let area = mesh.face_areas.get(i).copied().unwrap_or(1.0).max(1e-9);
        sum = std::array::from_fn(|k| sum[k] + f64::from(c[k]) * area);
        all += area;
    }
    (all > 0.0).then(|| sum.map(|s| (s / all) as f32))
}

fn unit(v: [f64; 3]) -> [f32; 3] {
    glam::DVec3::from(v).normalize_or(glam::DVec3::Z).as_vec3().to_array()
}

/// The axis a body reaches least along: a board's thickness.
fn thinnest(mesh: &Mesh) -> [f32; 3] {
    let reach = |k: usize| {
        let (lo, hi) = mesh.positions.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| (lo.min(p[k]), hi.max(p[k])));
        hi - lo
    };
    let k = (0..3).rev().min_by(|&a, &b| reach(a).total_cmp(&reach(b))).unwrap();
    std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 })
}

fn low_corner(mesh: &Mesh) -> [f32; 3] {
    let low = mesh.positions.iter().fold([f32::INFINITY; 3], |lo, p| std::array::from_fn(|k| lo[k].min(p[k])));
    if low[0].is_finite() { low } else { [0.0; 3] }
}

fn average(image: &CanvasImage) -> [f32; 3] {
    let n = (image.rgba.len() / 4).max(1) as f64;
    let sum = image.rgba.chunks_exact(4).fold([0u64; 3], |s, p| std::array::from_fn(|k| s[k] + p[k] as u64));
    sum.map(|s| (s as f64 / n / 255.0) as f32)
}

/// The motion that undoes `t`, as rows of a 3x4 matrix.
pub fn undo(t: &Rigid) -> [[f32; 4]; 3] {
    let back = Rigid { degrees: -t.degrees, by: [0.0; 3], ..*t };
    let columns = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| back.turn(e));
    let origin = back.point(t.by.map(|b| -b));
    std::array::from_fn(|r| [columns[0][r] as f32, columns[1][r] as f32, columns[2][r] as f32, origin[r] as f32])
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_model::JointMotion;

    fn mesh() -> Mesh {
        Mesh { positions: vec![[0.0, 0.0, 0.0], [30.0, 1.6, 20.0]], ..Default::default() }
    }

    #[test]
    fn a_lone_gray_body_stays_gray_and_several_get_colors() {
        let m = mesh();
        let one = appearances(&[(None, None, &m), (Some([1.0, 0.0, 0.0]), None, &m)]).unwrap().0;
        assert_eq!(one[0].look.color[3], 0.0);
        assert_eq!(one[1].color, [1.0, 0.0, 0.0]);
        let two = appearances(&[(None, None, &m), (None, None, &m)]).unwrap().0;
        assert!(!alike(two[0].color, two[1].color));
    }

    #[test]
    fn cut_faces_that_share_a_color_are_told_apart() {
        let m = mesh();
        let green = Some([0.2, 0.6, 0.3]);
        let same = appearances(&vec![(green, None, &m); 32]).unwrap().0;
        assert_eq!(same[0].cap, same[0].color, "the first keeps the body's color");
        for i in 0..same.len() {
            for j in 0..i {
                let (a, b) = (&same[i], &same[j]);
                assert!(a.cap != b.cap || (a.look.slant, a.look.pitch) != (b.look.slant, b.look.pitch), "{i} {j}");
            }
        }
    }

    #[test]
    fn a_board_faces_across_its_thickness_and_a_missing_picture_is_an_error() {
        let m = mesh();
        let board = appearances(&[(None, Some(&Material::Circuit), &m)]).unwrap().0;
        assert_eq!(board[0].look.surface, Surface::Circuit { up: [0.0, 1.0, 0.0] });
        let picture = Material::Image { path: "/nowhere/at-all.png".into(), size: [1.0, 1.0] };
        assert!(appearances(&[(None, Some(&picture), &m)]).err().unwrap().contains("at-all.png"));
    }

    #[test]
    fn undo_takes_a_moved_point_back() {
        let s = 0.5f64.sqrt();
        for t in [
            Rigid::joint(JointMotion::Revolute, [3.0, -2.0, 5.0], [s, 0.0, s], 73.0),
            Rigid::joint(JointMotion::Slider, [0.0; 3], [0.0, 1.0, 0.0], 12.0),
        ] {
            let p = [7.0, 8.0, -9.0];
            let q = t.point(p).map(|x| x as f32);
            let m = undo(&t);
            for k in 0..3 {
                let back = m[k][0] * q[0] + m[k][1] * q[1] + m[k][2] * q[2] + m[k][3];
                assert!((back - p[k] as f32).abs() < 1e-4, "{back} {}", p[k]);
            }
        }
    }
}
