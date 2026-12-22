//! Booleans on closed triangle meshes, decided by exact predicates (a pure
//! Rust port of Manifold). A scene's sharp cuts with a B-rep tool are done
//! here, after the field skin is meshed, so the cut is the tool's own
//! tessellation: a bore stays a cylinder to the tessellation's tolerance
//! instead of the field mesher's guess at it.

use std::rc::Rc;

use fission_kernel::{BooleanOp, Isometry, Mesh, Vec3};
use manifold_rust::linalg::{Mat3x4, Vec3 as V3};
use manifold_rust::manifold::Manifold;
use manifold_rust::types::{BooleanEngine, Error, MeshGL64, OpType, WindingRule};

use crate::hash::IntMap;

/// A closed, consistently oriented solid as a triangle mesh. Cheap to clone.
#[derive(Clone)]
pub struct MeshSolid(Rc<Manifold>);

impl MeshSolid {
    /// Import a closed mesh. Vertices at the same position are one vertex
    /// (meshers split them where normals crease). A mesh that is closed but
    /// not cleanly manifold (an edge shared by four triangles) is taken
    /// through the slower engine that accepts it.
    pub fn new(mesh: &Mesh) -> Result<MeshSolid, String> {
        let (positions, triangles) = welded(mesh);
        MeshSolid::import(&positions, &triangles, Vec::new())
    }

    /// [`MeshSolid::new`] over a field's surface, vertices already shared.
    /// Its flat faces keep their triangles: naming each a face of its own
    /// stops booleans from gathering thousands of them into a few huge fans,
    /// which takes longer than the boolean.
    pub fn from_surface(positions: &[Vec3], triangles: &[[u32; 3]]) -> Result<MeshSolid, String> {
        MeshSolid::import(positions, triangles, (0..triangles.len() as u64).collect())
    }

    fn import(positions: &[Vec3], triangles: &[[u32; 3]], face_id: Vec<u64>) -> Result<MeshSolid, String> {
        if triangles.is_empty() {
            return Ok(MeshSolid(Rc::new(Manifold::empty())));
        }
        let gl = MeshGL64 {
            num_prop: 3,
            vert_properties: positions.iter().flatten().copied().collect(),
            tri_verts: triangles.iter().flatten().map(|&i| i as u64).collect(),
            face_id,
            ..Default::default()
        };
        let strict = Manifold::from_mesh_gl64(&gl);
        if strict.status() == Error::NoError {
            return Ok(MeshSolid(Rc::new(strict)));
        }
        let loose = Manifold::from_mesh_gl64_robust(&gl);
        match loose.status() {
            Error::NoError => Ok(MeshSolid(Rc::new(loose))),
            e => Err(format!("the mesh isn't a closed solid ({e:?})")),
        }
    }

    /// A closed mesh that may run through itself, or have pieces inside each
    /// other: what crosses is joined, and walls with material on both sides
    /// go. Also whether there was any of that; without, every triangle
    /// stays as it is.
    pub fn sorted_out(positions: &[Vec3], triangles: &[[u32; 3]], buried: bool) -> Result<(MeshSolid, bool), String> {
        let made = MeshSolid::from_surface(positions, triangles)?;
        let crossing = buried || made.0.has_self_intersections();
        if !crossing && !made.0.as_impl().is_soup {
            return Ok((made, false));
        }
        let rebuilt = made.0.rebuild_solid(WindingRule::Positive);
        match rebuilt.status() {
            Error::NoError => Ok((MeshSolid(Rc::new(rebuilt)), crossing)),
            e => Err(format!("the mesh's crossing shells couldn't be joined ({e:?})")),
        }
    }

    /// `careful` first looks for places where either mesh passes through
    /// itself (a field's mesh can, where a wall is thinner than a cell), and
    /// if there are any takes the slower engine that sorts them out. That
    /// costs more than the boolean on a big mesh, so a display does without.
    pub fn boolean(&self, other: &MeshSolid, op: BooleanOp, careful: bool) -> Result<MeshSolid, String> {
        let op = match op {
            BooleanOp::Union => OpType::Add,
            BooleanOp::Subtract => OpType::Subtract,
            BooleanOp::Intersect => OpType::Intersect,
        };
        let unclean = self.0.as_impl().is_soup || other.0.as_impl().is_soup;
        let engine = if careful || unclean { BooleanEngine::Auto } else { BooleanEngine::Exact };
        let out = self.0.boolean_with_engine(&other.0, op, engine);
        match out.status() {
            Error::NoError => Ok(MeshSolid(Rc::new(out))),
            e => Err(format!("mesh boolean failed ({e:?})")),
        }
    }

    pub fn placed(&self, by: &Isometry) -> MeshSolid {
        self.scaled(1.0, by)
    }

    /// Grown `scale` times about the origin, then moved.
    pub fn scaled(&self, scale: f64, by: &Isometry) -> MeshSolid {
        if scale == 1.0 && *by == Isometry::NONE {
            return self.clone();
        }
        // Columns: where x, y and z go, then the shift.
        let column = |k: usize| V3::new(scale * by.turn[0][k], scale * by.turn[1][k], scale * by.turn[2][k]);
        let m = Mat3x4::from_cols(column(0), column(1), column(2), V3::new(by.shift[0], by.shift[1], by.shift[2]));
        MeshSolid(Rc::new(self.0.transform(&m)))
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

    /// With fewer triangles, none of it moved by more than about `tolerance`.
    pub fn simpler(&self, tolerance: f64) -> MeshSolid {
        let out = self.0.simplify(tolerance);
        if out.status() == Error::NoError && !out.is_empty() { MeshSolid(Rc::new(out)) } else { self.clone() }
    }

    /// How many separate solids it is: closed surfaces less those that go
    /// round a hollow in one.
    pub fn bodies(&self) -> usize {
        if self.0.is_empty() { 0 } else { self.0.decompose().iter().filter(|p| outward(p)).count() }
    }

    /// The solid without the loose bits no printer can make, and how many
    /// there were: where a sharp cut just grazes a surface it leaves some.
    /// A bit is under a fifth of a cubic millimetre, and next to nothing of
    /// the whole.
    pub fn without_specks(self) -> (MeshSolid, usize) {
        if self.0.is_empty() {
            return (self, 0);
        }
        let parts = self.0.decompose();
        let least = 0.2f64.min(1e-4 * self.volume());
        let count = parts.len();
        let kept: Vec<Manifold> = parts.into_iter().filter(|p| p.volume().abs() >= least).collect();
        match count - kept.len() {
            0 => (self, 0),
            specks => (MeshSolid(Rc::new(Manifold::compose(&kept))), specks),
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
        let mut triangles: Vec<[u32; 3]> = gl.tri_verts.chunks_exact(3).map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect();
        join_neighbours(&positions, &mut triangles);
        separate_pinches(&mut positions, &triangles);
        (positions, triangles)
    }
}

/// Whether a closed surface has its solid inside it, not round it.
fn outward(piece: &Manifold) -> bool {
    let gl = piece.get_mesh_gl64(0);
    let n = gl.num_prop as usize;
    let p = |i: u64| -> Vec3 { std::array::from_fn(|k| gl.vert_properties[i as usize * n + k]) };
    let from = gl.tri_verts.first().map_or([0.0; 3], |&i| p(i));
    let six = |t: &[u64]| {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| crate::vector::sub(p(i), from));
        crate::vector::dot(a, crate::vector::cross(b, c))
    };
    gl.tri_verts.chunks_exact(3).map(six).sum::<f64>() > 0.0
}

/// A position as an f32 file would store it.
fn stored(p: &Vec3) -> [u32; 3] {
    p.map(|x| (x as f32).to_bits())
}

/// Make one of vertices that sit in the same place and have an edge between
/// them. They aren't a pinch but what is left of an edge too short to
/// matter, and moving them apart would fold the triangles there.
fn join_neighbours(positions: &[Vec3], triangles: &mut Vec<[u32; 3]>) {
    let mut into: IntMap<u32, u32> = IntMap::default();
    let root = |into: &IntMap<u32, u32>, mut i: u32| {
        while let Some(&next) = into.get(&i) {
            i = next;
        }
        i
    };
    for t in triangles.iter() {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            if a < b && stored(&positions[a as usize]) == stored(&positions[b as usize]) {
                let (a, b) = (root(&into, a), root(&into, b));
                if a != b {
                    into.insert(a.max(b), a.min(b));
                }
            }
        }
    }
    if into.is_empty() {
        return;
    }
    for t in triangles.iter_mut() {
        *t = t.map(|i| root(&into, i));
    }
    triangles.retain(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]);
    // Two triangles now back to back on the same corners enclose nothing.
    let sorted = |t: &[u32; 3]| {
        let mut s = *t;
        s.sort_unstable();
        let even = (0..3).any(|k| [t[k], t[(k + 1) % 3], t[(k + 2) % 3]] == s);
        (s, if even { 1 } else { -1 })
    };
    // How many more of a face look one way than the other.
    let mut faces: IntMap<[u32; 3], i32> = IntMap::with_capacity_and_hasher(triangles.len(), Default::default());
    for t in triangles.iter() {
        let (face, way) = sorted(t);
        *faces.entry(face).or_default() += way;
    }
    triangles.retain(|t| {
        let (face, way) = sorted(t);
        let left = faces.get_mut(&face).expect("every face was counted");
        let keep = *left * way > 0;
        if keep {
            *left -= way;
        }
        keep
    });
}

/// How far apart pinched vertices are set, in mm: far below anything a
/// printer resolves, far above f32 rounding at a few hundred mm.
const PINCH_GAP: f64 = 1e-3;

/// Move vertices that sit where another one does (as an f32 file would
/// store them) a little toward the middle of their own triangles.
fn separate_pinches(positions: &mut [Vec3], triangles: &[[u32; 3]]) {
    let mut at: IntMap<[u32; 3], u32> = IntMap::with_capacity_and_hasher(positions.len(), Default::default());
    let mut toward: IntMap<u32, Vec3> = IntMap::default();
    let mut used = vec![false; positions.len()];
    triangles.iter().flatten().for_each(|&i| used[i as usize] = true);
    for (i, p) in positions.iter().enumerate().filter(|(i, _)| used[*i]) {
        let first = *at.entry(stored(p)).or_insert(i as u32);
        if first != i as u32 {
            toward.extend([(first, [0.0; 3]), (i as u32, [0.0; 3])]);
        }
    }
    if toward.is_empty() {
        return;
    }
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
    let mut index: IntMap<[u32; 3], u32> = IntMap::with_capacity_and_hasher(mesh.positions.len(), Default::default());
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
    let mut edges: IntMap<(u32, u32), (u32, i32)> = IntMap::with_capacity_and_hasher(triangles.len() * 3 / 2, Default::default());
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
        let cut = a.boolean(&b, BooleanOp::Subtract, true).unwrap();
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
        assert_eq!(a.boolean(&far, BooleanOp::Union, true).unwrap().pieces(), 2);
    }

    #[test]
    fn an_edge_too_short_to_store_is_joined_not_pulled_apart() {
        // A pyramid whose tip is two corners closer than an f32 can tell,
        // with a flap of two triangles back to back once they are one.
        let mut p: Vec<Vec3> = vec![[100.0, 0.0, 0.0], [101.0, 0.0, 0.0], [100.0, 1.0, 0.0], [100.3, 0.3, 1.0], [100.3 + 1e-9, 0.3, 1.0]];
        let mut t = vec![[0, 2, 1], [0, 1, 3], [1, 2, 4], [1, 4, 3], [2, 0, 3], [2, 3, 4]];
        assert!(is_closed(&t));
        join_neighbours(&p, &mut t);
        separate_pinches(&mut p, &t);
        assert_eq!(t.len(), 4);
        assert!(is_closed(&t) && p[3] == [100.3, 0.3, 1.0]);
        let mut flap = vec![[0, 1, 3], [1, 0, 4], [3, 4, 2], [0, 3, 4], [1, 4, 3]];
        join_neighbours(&p, &mut flap);
        assert!(flap.is_empty(), "{flap:?}");
    }

    #[test]
    fn solids_meeting_along_an_edge_come_apart_when_welded() {
        // Two cubes sharing only an edge: four triangles on it, unless its
        // two copies are kept apart.
        let cube = |x: f64, z: f64| MeshSolid::new(&crate::mesh::build(&Field::cuboid([x, 0.0, z], [10.0, 10.0, 10.0], 0.0), 1.0)).unwrap();
        let pair = cube(0.0, 0.0).boolean(&cube(10.0, 10.0), BooleanOp::Union, true).unwrap();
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
