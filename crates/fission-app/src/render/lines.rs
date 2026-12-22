//! The lines a picture draws: edges, triangles, and the outlines round
//! bodies have where they curve away from the eye.

use fission_kernel::Mesh;
use glam::Vec3;

use crate::viewport::WideLine;

pub fn polylines(lines: &[Vec<[f32; 3]>], color: [f32; 4], out: &mut Vec<WideLine>) {
    out.extend(lines.iter().flat_map(|l| l.windows(2)).map(|p| WideLine { a: p[0], b: p[1], color }));
}

pub fn outlines(loops: &[Vec<[f32; 3]>], color: [f32; 4], out: &mut Vec<WideLine>) {
    for l in loops {
        out.extend((0..l.len()).map(|i| WideLine { a: l[i], b: l[(i + 1) % l.len()], color }));
    }
}

/// Every triangle's sides, each drawn once. Cut faces are left out: their
/// triangles are only how the fill was made.
pub fn triangles(mesh: &Mesh, color: [f32; 4], out: &mut Vec<WideLine>) {
    let mut seen = std::collections::HashSet::new();
    for (t, tri) in mesh.indices.chunks_exact(3).enumerate() {
        if mesh.face_ids.get(t) == Some(&super::section::CAP_FACE) {
            continue;
        }
        for k in 0..3 {
            let (a, b) = (mesh.positions[tri[k] as usize], mesh.positions[tri[(k + 1) % 3] as usize]);
            let key = |p: [f32; 3]| p.map(|x| (x + 0.0).to_bits());
            let (ka, kb) = (key(a), key(b));
            if seen.insert((ka.min(kb), ka.max(kb))) {
                out.push(WideLine { a, b, color });
            }
        }
    }
}

/// Where a curved surface turns away from the eye. Follows the shading
/// normals across each triangle, so a cylinder's side is one straight line
/// and flat faces have none.
pub fn silhouettes(mesh: &Mesh, eye: Vec3, color: [f32; 4], out: &mut Vec<WideLine>) {
    let facing: Vec<f32> = mesh.positions.iter().zip(&mesh.normals).map(|(&p, &n)| Vec3::from(n).dot((eye - Vec3::from(p)).normalize_or_zero())).collect();
    if facing.len() < mesh.positions.len() {
        return;
    }
    for tri in mesh.indices.chunks_exact(3) {
        let at = |k: usize| (facing[tri[k] as usize], Vec3::from(mesh.positions[tri[k] as usize]));
        let mut ends = [Vec3::ZERO; 2];
        let mut found = 0;
        for k in 0..3 {
            let ((fa, a), (fb, b)) = (at(k), at((k + 1) % 3));
            if (fa > 0.0) != (fb > 0.0) && found < 2 {
                ends[found] = a.lerp(b, fa / (fa - fb));
                found += 1;
            }
        }
        if found == 2 {
            out.push(WideLine { a: ends[0].to_array(), b: ends[1].to_array(), color });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const INK: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

    /// An open tube round Z.
    fn tube(sides: usize) -> Mesh {
        let mut m = Mesh::default();
        for i in 0..sides {
            let a = i as f32 / sides as f32 * std::f32::consts::TAU;
            for z in [0.0, 10.0] {
                m.positions.push([5.0 * a.cos(), 5.0 * a.sin(), z]);
                m.normals.push([a.cos(), a.sin(), 0.0]);
            }
        }
        for i in 0..sides as u32 {
            let (a, b) = (2 * i, 2 * ((i + 1) % sides as u32));
            m.indices.extend([a, b, a + 1, b, b + 1, a + 1]);
        }
        m
    }

    #[test]
    fn a_tube_shows_two_straight_sides() {
        let mut out = Vec::new();
        silhouettes(&tube(48), Vec3::new(0.0, -1000.0, 5.0), INK, &mut out);
        assert!(!out.is_empty());
        for l in &out {
            for p in [l.a, l.b] {
                assert!((p[0].abs() - 5.0).abs() < 0.05 && p[1].abs() < 0.3, "{p:?}");
            }
        }
        let length: f32 = out.iter().map(|l| Vec3::from(l.a).distance(l.b.into())).sum();
        assert!((length - 20.0).abs() < 0.1, "both sides, once each: {length}");
    }

    #[test]
    fn triangle_sides_are_drawn_once() {
        let mut out = Vec::new();
        triangles(&tube(12), INK, &mut out);
        assert_eq!(out.len(), 12 * 4);
    }
}
