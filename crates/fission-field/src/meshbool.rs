//! Booleans on closed triangle meshes, decided by exact predicates (a pure
//! Rust port of Manifold). A scene's sharp cuts with a B-rep tool are done
//! here, after the field skin is meshed, so the cut is the tool's own
//! tessellation: a bore stays a cylinder to the tessellation's tolerance
//! instead of the field mesher's guess at it.

use std::collections::HashMap;

use fission_kernel::{BooleanOp, Mesh, Vec3};
use manifold_rust::manifold::Manifold;
use manifold_rust::types::{BooleanEngine, Error, MeshGL64, OpType};

/// A closed, consistently oriented solid as a triangle mesh.
#[derive(Clone)]
pub struct MeshSolid(Manifold);

impl MeshSolid {
    /// Import a closed mesh. Vertices at the same position are one vertex
    /// (meshers split them where normals crease). A mesh that is closed but
    /// not cleanly manifold (an edge shared by four triangles) is taken
    /// through the slower engine that accepts it.
    pub fn new(mesh: &Mesh) -> Result<MeshSolid, String> {
        let (positions, triangles) = welded(mesh);
        if triangles.is_empty() {
            return Ok(MeshSolid(Manifold::empty()));
        }
        let gl = MeshGL64 {
            num_prop: 3,
            vert_properties: positions.iter().flatten().copied().collect(),
            tri_verts: triangles.iter().flatten().map(|&i| i as u64).collect(),
            ..Default::default()
        };
        let strict = Manifold::from_mesh_gl64(&gl);
        if strict.status() == Error::NoError {
            return Ok(MeshSolid(strict));
        }
        let loose = Manifold::from_mesh_gl64_robust(&gl);
        match loose.status() {
            Error::NoError => Ok(MeshSolid(loose)),
            e => Err(format!("the mesh isn't a closed solid ({e:?})")),
        }
    }

    pub fn boolean(&self, other: &MeshSolid, op: BooleanOp) -> Result<MeshSolid, String> {
        let op = match op {
            BooleanOp::Union => OpType::Add,
            BooleanOp::Subtract => OpType::Subtract,
            BooleanOp::Intersect => OpType::Intersect,
        };
        let out = self.0.boolean_with_engine(&other.0, op, BooleanEngine::Auto);
        match out.status() {
            Error::NoError => Ok(MeshSolid(out)),
            e => Err(format!("mesh boolean failed ({e:?})")),
        }
    }

    pub fn volume(&self) -> f64 {
        self.0.volume()
    }

    pub fn genus(&self) -> i32 {
        self.0.genus()
    }

    /// How many separate pieces it is in.
    pub fn pieces(&self) -> usize {
        if self.0.is_empty() {
            0
        } else {
            self.0.decompose().len()
        }
    }

    /// Shared vertices and triangles, counter-clockwise from outside.
    /// Where the solid pinches (two sheets meeting along an edge or at a
    /// point), it keeps a vertex for each sheet; those are moved a micron
    /// apart, so a file that joins vertices by position (STL, or 3MF as
    /// written here) doesn't pinch them back into one.
    pub fn triangles(&self) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let gl = self.0.get_mesh_gl64(0);
        let n = gl.num_prop as usize;
        let mut positions: Vec<Vec3> = gl.vert_properties.chunks_exact(n).map(|p| [p[0], p[1], p[2]]).collect();
        let triangles: Vec<[u32; 3]> = gl.tri_verts.chunks_exact(3).map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect();
        separate_pinches(&mut positions, &triangles);
        (positions, triangles)
    }
}

/// How far apart pinched vertices are set, in mm: far below anything a
/// printer resolves, far above f32 rounding at a few hundred mm.
const PINCH_GAP: f64 = 1e-3;

/// Move vertices that sit where another one does (as an f32 file would
/// store them) a little toward the middle of their own triangles.
fn separate_pinches(positions: &mut [Vec3], triangles: &[[u32; 3]]) {
    let mut at: HashMap<[u32; 3], Vec<u32>> = HashMap::with_capacity(positions.len());
    for (i, p) in positions.iter().enumerate() {
        at.entry(p.map(|x| (x as f32).to_bits())).or_default().push(i as u32);
    }
    let pinched: Vec<u32> = at.into_values().filter(|v| v.len() > 1).flatten().collect();
    if pinched.is_empty() {
        return;
    }
    let mut toward: HashMap<u32, Vec3> = pinched.iter().map(|&i| (i, [0.0; 3])).collect();
    for t in triangles {
        let mid: Vec3 = std::array::from_fn(|k| t.iter().map(|&i| positions[i as usize][k]).sum::<f64>() / 3.0);
        for &i in t {
            if let Some(sum) = toward.get_mut(&i) {
                let p = positions[i as usize];
                for k in 0..3 {
                    sum[k] += mid[k] - p[k];
                }
            }
        }
    }
    for (i, d) in toward {
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 0.0 {
            let p = &mut positions[i as usize];
            for k in 0..3 {
                p[k] += d[k] / len * PINCH_GAP;
            }
        }
    }
}

/// A mesh's triangles over one vertex per distinct position.
pub fn welded(mesh: &Mesh) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let mut index: HashMap<[u32; 3], u32> = HashMap::with_capacity(mesh.positions.len());
    let mut positions = Vec::new();
    let remap: Vec<u32> = mesh
        .positions
        .iter()
        .map(|p| {
            *index.entry(p.map(f32::to_bits)).or_insert_with(|| {
                positions.push(p.map(f64::from));
                positions.len() as u32 - 1
            })
        })
        .collect();
    let triangles = mesh
        .indices
        .chunks_exact(3)
        .map(|t| [remap[t[0] as usize], remap[t[1] as usize], remap[t[2] as usize]])
        .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
        .collect();
    (positions, triangles)
}

/// Triangles filling flat outlines: outer ones counter-clockwise, holes
/// clockwise, nested as deep as they like. The indices count the outlines'
/// points in order.
pub fn fill_outlines(outlines: &[Vec<[f64; 2]>]) -> Vec<[u32; 3]> {
    use manifold_rust::linalg::Vec2;
    let polygons = outlines.iter().map(|o| o.iter().map(|&[x, y]| Vec2 { x, y }).collect()).collect();
    // -1: it picks a tolerance to suit the outlines' size.
    let filled = manifold_rust::polygon::triangulate(&polygons, -1.0, true);
    filled.iter().map(|t| [t.x as u32, t.y as u32, t.z as u32]).collect()
}

/// Edges that aren't shared by exactly two triangles running opposite
/// ways: (open or flipped, shared by more than two).
pub fn edge_problems(triangles: &[[u32; 3]]) -> (usize, usize) {
    // Per edge: uses, and the balance of its two directions.
    let mut edges: HashMap<(u32, u32), (u32, i32)> = HashMap::with_capacity(triangles.len() * 3 / 2);
    for t in triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            let e = edges.entry((a.min(b), a.max(b))).or_default();
            e.0 += 1;
            e.1 += if a < b { 1 } else { -1 };
        }
    }
    let open = edges.values().filter(|&&(n, d)| d != 0 || n < 2).count();
    let shared = edges.values().filter(|&&(n, d)| d == 0 && n > 2).count();
    (open, shared)
}

/// Whether every edge is shared by exactly two triangles, one each way.
pub fn is_closed(triangles: &[[u32; 3]]) -> bool {
    edge_problems(triangles) == (0, 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Field;

    fn ball(center: Vec3, r: f64) -> Mesh {
        crate::mesh::build(&Field::sphere(center, r), 0.5)
    }

    #[test]
    fn a_cut_between_meshes_is_closed_and_takes_what_it_should() {
        let a = MeshSolid::new(&ball([0.0; 3], 10.0)).unwrap();
        let b = MeshSolid::new(&ball([10.0, 0.0, 0.0], 6.0)).unwrap();
        let cut = a.boolean(&b, BooleanOp::Subtract).unwrap();
        let (_, t) = cut.triangles();
        assert!(is_closed(&t));
        assert_eq!(cut.pieces(), 1);
        // Ball minus a lens: compare with the exact lens volume.
        let (r1, r2, d) = (10.0f64, 6.0f64, 10.0f64);
        let lens = std::f64::consts::PI * (r1 + r2 - d).powi(2) * (d * d + 2.0 * d * r2 - 3.0 * r2 * r2 + 2.0 * d * r1 + 6.0 * r1 * r2 - 3.0 * r1 * r1) / (12.0 * d);
        let want = 4.0 / 3.0 * std::f64::consts::PI * r1.powi(3) - lens;
        assert!((cut.volume() / want - 1.0).abs() < 0.01, "{} vs {want}", cut.volume());
        // Apart: a union is two pieces.
        let far = MeshSolid::new(&ball([40.0, 0.0, 0.0], 3.0)).unwrap();
        assert_eq!(a.boolean(&far, BooleanOp::Union).unwrap().pieces(), 2);
    }

    #[test]
    fn solids_meeting_along_an_edge_come_apart_when_welded() {
        // Two cubes sharing only an edge: four triangles on it, unless its
        // two copies are kept apart.
        let cube = |x: f64, z: f64| MeshSolid::new(&crate::mesh::build(&Field::cuboid([x, 0.0, z], [10.0, 10.0, 10.0], 0.0), 1.0)).unwrap();
        let pair = cube(0.0, 0.0).boolean(&cube(10.0, 10.0), BooleanOp::Union).unwrap();
        let (positions, triangles) = pair.triangles();
        assert!(is_closed(&triangles));
        let mesh = Mesh {
            positions: positions.iter().map(|p| p.map(|x| x as f32)).collect(),
            indices: triangles.into_iter().flatten().collect(),
            ..Default::default()
        };
        assert_eq!(edge_problems(&welded(&mesh).1), (0, 0));
    }
}
