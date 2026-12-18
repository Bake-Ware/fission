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
    pub fn triangles(&self) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let gl = self.0.get_mesh_gl64(0);
        let n = gl.num_prop as usize;
        let positions = gl.vert_properties.chunks_exact(n).map(|p| [p[0], p[1], p[2]]).collect();
        let triangles = gl.tri_verts.chunks_exact(3).map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect();
        (positions, triangles)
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

/// Whether every edge is shared by exactly two triangles, one each way.
pub fn is_closed(positions: &[Vec3], triangles: &[[u32; 3]]) -> bool {
    let _ = positions;
    let mut edges: HashMap<(u32, u32), i32> = HashMap::with_capacity(triangles.len() * 3 / 2);
    for t in triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
    }
    // Each edge once each way; four triangles on one edge also cancel, so
    // count uses too.
    let mut uses: HashMap<(u32, u32), u32> = HashMap::with_capacity(edges.len());
    for t in triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    edges.values().all(|&n| n == 0) && uses.values().all(|&n| n == 2)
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
        let (p, t) = cut.triangles();
        assert!(is_closed(&p, &t));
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
}
