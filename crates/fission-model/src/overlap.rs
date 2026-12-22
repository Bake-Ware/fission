//! Which bodies run into each other as built.
//!
//! Printed bodies are intersected as solids. Library parts are checked on
//! their meshes, one of their solids at a time: makers' files hold hundreds
//! of solids, loose faces, and geometry OpenCascade's booleans get wrong
//! without saying so. Whatever can't be decided is reported, never passed
//! off as clear.

use fission_kernel::{mesh_bounds, BooleanOp, Kernel, Mesh};
use fission_parts::Placement;

use crate::Body;

/// How finely printed bodies are meshed against library parts.
const TOLERANCE: f64 = 0.02;

/// One solid of a body as a mesh (positions and triangles only).
struct Piece {
    mesh: Mesh,
    /// Faces that aren't part of any solid: nothing is inside them.
    loose: bool,
    min: [f64; 3],
    max: [f64; 3],
}

impl Piece {
    fn new(mesh: Mesh, loose: bool) -> Option<Piece> {
        let (min, max) = mesh_bounds(&mesh.positions)?;
        Some(Piece { mesh, loose, min, max })
    }
}

/// A body as separate meshes.
#[derive(Default)]
pub(crate) struct Pieces {
    pieces: Vec<Piece>,
    /// Why there is no mesh, if there isn't.
    trouble: Option<String>,
}

impl Pieces {
    pub fn of<K: Kernel>(kernel: &K, body: &Body<K::Solid>) -> Pieces {
        match &body.part {
            Some(part) => Pieces { pieces: part.pieces().into_iter().filter_map(|(mesh, loose)| Piece::new(mesh, loose)).collect(), trouble: None },
            None => match kernel.tessellate(&body.solid, TOLERANCE) {
                Ok(mesh) => Pieces::of_mesh(mesh),
                Err(e) => Pieces { pieces: Vec::new(), trouble: Some(e.to_string()) },
            },
        }
    }

    pub fn of_mesh(mesh: Mesh) -> Pieces {
        Pieces { pieces: Piece::new(mesh, false).into_iter().collect(), trouble: None }
    }

    pub fn moved(&self, way: &Placement) -> Pieces {
        let moved = |p: &Piece| {
            let positions = p.mesh.positions.iter().map(|v| way.point(v.map(f64::from)).map(|c| c as f32)).collect();
            Piece::new(Mesh { positions, indices: p.mesh.indices.clone(), ..Default::default() }, p.loose)
        };
        Pieces { pieces: self.pieces.iter().filter_map(moved).collect(), trouble: self.trouble.clone() }
    }
}

/// The volume two bodies share, and what couldn't be decided about it.
/// Solids of a part that share space (a pin in its solder) count twice.
pub(crate) fn shared<K: Kernel>(kernel: &K, a: &Pieces, b: &Pieces) -> (f64, Option<String>) {
    let mut volume = 0.0;
    let mut trouble = a.trouble.clone().or_else(|| b.trouble.clone());
    for p in &a.pieces {
        for q in &b.pieces {
            if (0..3).any(|k| p.min[k] > q.max[k] || q.min[k] > p.max[k]) {
                continue;
            }
            if p.loose || q.loose {
                let (sheet, other) = if p.loose { (p, q) } else { (q, p) };
                if sheet_meets(&sheet.mesh, &other.mesh) {
                    trouble = Some("faces that belong to no solid reach into it".into());
                }
            } else if box_meets(&p.mesh, q.min, q.max) && box_meets(&q.mesh, p.min, p.max) {
                match kernel.mesh_overlap(&p.mesh, &q.mesh) {
                    Ok(v) => volume += v,
                    Err(e) => trouble = Some(e.to_string()),
                }
            }
        }
    }
    (volume, trouble)
}

/// Whether cutting `parts` out of `before` left `after`: OpenCascade can
/// fail on a maker's file without saying so, and the board wouldn't fit.
pub(crate) fn really_cut<K: Kernel>(kernel: &K, before: &Body<K::Solid>, after: &Body<K::Solid>, parts: &[Body<K::Solid>]) -> Result<(), String> {
    let (before, after) = (Pieces::of(kernel, before), Pieces::of(kernel, after));
    for part in parts {
        let pieces = Pieces::of(kernel, part);
        let was = shared(kernel, &before, &pieces).0;
        let (left, trouble) = shared(kernel, &after, &pieces);
        // Meshes of curved faces that touch share slivers.
        if trouble.is_some() || left > (0.05 * was).max(0.01) {
            return Err(format!("{}'s own shape is too intricate to cut with cleanly; make room for it with a Pocket instead", part.name));
        }
    }
    Ok(())
}

/// Whether a triangle of `sheet` might reach into the closed mesh.
fn sheet_meets(sheet: &Mesh, mesh: &Mesh) -> bool {
    sheet.indices.chunks_exact(3).any(|t| {
        let corners = [0, 1, 2].map(|i| sheet.positions[t[i] as usize]);
        mesh_bounds(&corners).is_some_and(|(lo, hi)| box_meets(mesh, lo, hi))
    })
}

/// Whether anything in the box could be inside or touching the closed mesh:
/// one of its triangles reaches into the box, or the box is all inside.
fn box_meets(mesh: &Mesh, lo: [f64; 3], hi: [f64; 3]) -> bool {
    let mid: [f64; 3] = std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0);
    let half: [f64; 3] = std::array::from_fn(|k| (hi[k] - lo[k]) / 2.0);
    // The solid angle the mesh covers seen from the middle: all of it from
    // inside. Unlike counting crossings, no edge can be hit unluckily.
    let mut angle = 0.0;
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c]: [[f64; 3]; 3] = [0, 1, 2].map(|i| std::array::from_fn(|k| f64::from(mesh.positions[t[i] as usize][k]) - mid[k]));
        let (u, v): ([f64; 3], [f64; 3]) = (std::array::from_fn(|k| b[k] - a[k]), std::array::from_fn(|k| c[k] - a[k]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let dot = |p: [f64; 3], q: [f64; 3]| p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
        let apart = (0..3).any(|k| a[k].min(b[k]).min(c[k]) > half[k] || a[k].max(b[k]).max(c[k]) < -half[k])
            || dot(n, a).abs() > (0..3).map(|k| n[k].abs() * half[k]).sum::<f64>();
        if !apart {
            return true;
        }
        let len = |p: [f64; 3]| dot(p, p).sqrt();
        let (la, lb, lc) = (len(a), len(b), len(c));
        let triple = dot(a, [b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]]);
        angle += 2.0 * triple.atan2(la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb);
    }
    angle.abs() > 2.0 * std::f64::consts::PI
}

/// Which bodies run into each other as built.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Overlaps {
    /// Overlapping pairs: (body, body, mm³).
    pub pairs: Vec<(String, String, f64)>,
    /// Pairs that couldn't be decided, and why.
    pub unchecked: Vec<String>,
}

/// Every pair of `bodies`, checked for an overlap over `tolerance` mm³.
/// With `printed` (the pieces a scene comes out as), those stand in for the
/// printed bodies, which overlap each other by design.
pub fn overlaps<K: Kernel>(kernel: &K, bodies: &[Body<K::Solid>], printed: Option<&[(String, Mesh)]>, tolerance: f64) -> Overlaps {
    let scene = printed.is_some();
    let bodies: Vec<&Body<K::Solid>> = bodies.iter().filter(|b| !scene || b.part.is_some()).collect();
    let any_part = bodies.iter().any(|b| b.part.is_some());
    // Name, solid when it is a printed body's, and pieces when needed.
    let mut all: Vec<(&str, Option<&K::Solid>, Pieces)> = printed.into_iter().flatten().map(|(name, mesh)| (name.as_str(), None, Pieces::of_mesh(mesh.clone()))).collect();
    for b in bodies {
        let pieces = if any_part { Pieces::of(kernel, b) } else { Pieces::default() };
        all.push((&b.name, b.part.is_none().then_some(&b.solid), pieces));
    }
    let mut out = Overlaps::default();
    for (i, a) in all.iter().enumerate() {
        for b in &all[i + 1..] {
            let (volume, trouble) = match (a.1, b.1) {
                (Some(x), Some(y)) => match kernel.boolean(x, y, BooleanOp::Intersect) {
                    Ok(common) => (kernel.volume(&common).abs(), None),
                    Err(e) => (0.0, Some(e.to_string())),
                },
                _ => shared(kernel, &a.2, &b.2),
            };
            if volume > tolerance {
                out.pairs.push((a.0.into(), b.0.into(), volume));
            } else if let Some(e) = trouble {
                out.unchecked.push(format!("{} against {}: {e}", a.0, b.0));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed 10 mm cube.
    fn cube() -> Mesh {
        let corner = |i: u32| std::array::from_fn(|k| if i >> k & 1 == 0 { 0.0 } else { 10.0 });
        let faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        Mesh {
            positions: (0..8).map(corner).collect(),
            indices: faces.iter().flat_map(|f| [f[0], f[1], f[2], f[0], f[2], f[3]]).collect(),
            ..Default::default()
        }
    }

    #[test]
    fn a_box_meets_a_mesh_when_it_touches_it_or_is_inside() {
        let mesh = cube();
        let at = |c: f64, half: f64| box_meets(&mesh, [c - half; 3], [c + half; 3]);
        assert!(at(5.0, 1.0), "all inside");
        assert!(at(0.0, 1.0) && at(-0.5, 1.0), "across the corner");
        assert!(at(5.0, 50.0), "all round it");
        assert!(!at(-2.0, 1.0) && !at(12.0, 1.0), "outside");
        assert!(!box_meets(&mesh, [4.0, 4.0, 10.1], [6.0, 6.0, 12.0]), "just over it");
    }

    #[test]
    fn a_loose_sheet_meets_a_mesh_it_crosses_or_lies_in() {
        let sheet = |z: f32| Mesh { positions: vec![[4.0, 4.0, z], [6.0, 4.0, z], [4.0, 6.0, z]], indices: vec![0, 1, 2], ..Default::default() };
        assert!(sheet_meets(&sheet(5.0), &cube()));
        assert!(!sheet_meets(&sheet(11.0), &cube()));
    }
}
