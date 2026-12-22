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
    /// Merging flat faces can go wrong on a finely curved surface: if the
    /// solid isn't in as many pieces or as big after it, it stays as it was.
    pub fn simpler(&self, tolerance: f64) -> MeshSolid {
        let out = self.0.simplify(tolerance);
        let same = |out: &Manifold| {
            let moved = 2.0 * tolerance * self.0.surface_area();
            (out.volume() - self.volume()).abs() <= moved && out.decompose().len() == self.pieces()
        };
        if out.status() == Error::NoError && !out.is_empty() && same(&out) { MeshSolid(Rc::new(out)) } else { self.clone() }
    }

    /// Without edges shorter than `least`: the two ends become one, wherever
    /// that doesn't join what isn't joined. Nothing else changes.
    pub fn without_short_edges(&self, least: f64) -> MeshSolid {
        let (mut positions, mut triangles) = self.shared();
        if !collapse_short(&mut positions, &mut triangles, least) {
            return self.clone();
        }
        MeshSolid::from_surface(&positions, &triangles).unwrap_or_else(|_| self.clone())
    }

    /// Its vertices and triangles as they are.
    fn shared(&self) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let gl = self.0.get_mesh_gl64(0);
        let positions = gl.vert_properties.chunks_exact(gl.num_prop as usize).map(|p| [p[0], p[1], p[2]]).collect();
        (positions, gl.tri_verts.chunks_exact(3).map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect())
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
        let (mut positions, mut triangles) = self.shared();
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

/// Make one of the ends of each edge shorter than `least`, cutting through
/// any neck that narrow, and open out what is folded flat onto itself.
/// Corners that are still that near each other (the two sides of a crease
/// with a longer edge at its end) are moved apart. Whether there was any of
/// that.
fn collapse_short(positions: &mut Vec<Vec3>, triangles: &mut Vec<[u32; 3]>, least: f64) -> bool {
    let mut mesh = Collapse { round: vec![Vec::new(); positions.len()], positions, triangles };
    for (i, t) in mesh.triangles.iter().enumerate() {
        t.iter().for_each(|&v| mesh.round[v as usize].push(i as u32));
    }
    let mut any = false;
    let mut left = Vec::new();
    // What was in the way of one may be gone after the others, and what is
    // left after a few rounds stays.
    for _ in 0..8 {
        let short: Vec<(u32, u32)> =
            mesh.triangles.iter().filter(|t| **t != GONE).flat_map(sides).filter(|&(a, b)| a < b && mesh.apart(a, b) < least).collect();
        let mut changed = mesh.collapse(short, least);
        if !changed {
            left = mesh.touching(least);
            for &(a, b) in &left {
                changed |= mesh.unfold(a, b, least);
            }
        }
        any |= changed;
        if !changed {
            break;
        }
    }
    triangles.retain(|t| *t != GONE);
    let mut toward: IntMap<u32, Vec3> = IntMap::default();
    left.iter().for_each(|&(a, b)| toward.extend([(a, [0.0; 3]), (b, [0.0; 3])]));
    draw_in(positions, triangles, toward, 2.5 * least);
    any || !left.is_empty()
}

const GONE: [u32; 3] = [u32::MAX; 3];

fn sides(t: &[u32; 3]) -> [(u32, u32); 3] {
    [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]
}

/// A mesh having its shortest edges taken out.
struct Collapse<'a> {
    positions: &'a mut Vec<Vec3>,
    triangles: &'a mut Vec<[u32; 3]>,
    /// Which triangles are round each corner.
    round: Vec<Vec<u32>>,
}

impl Collapse<'_> {
    fn apart(&self, a: u32, b: u32) -> f64 {
        let d = crate::vector::sub(self.positions[a as usize], self.positions[b as usize]);
        crate::vector::dot(d, d).sqrt()
    }

    /// The corners that share an edge with this one, in order of their number.
    fn neighbours(&self, v: u32) -> Vec<u32> {
        let mut all: Vec<u32> = self.round[v as usize].iter().flat_map(|&t| self.triangles[t as usize]).filter(|&w| w != v).collect();
        all.sort_unstable();
        all.dedup();
        all
    }

    /// The first end of each edge goes into the second, and so do edges that
    /// get shorter than `least` by it.
    fn collapse(&mut self, mut todo: Vec<(u32, u32)>, least: f64) -> bool {
        let mut any = false;
        while let Some((a, b)) = todo.pop() {
            let (of_a, of_b) = (self.neighbours(a), self.neighbours(b));
            let shared: Vec<u32> = of_a.iter().copied().filter(|v| of_b.binary_search(v).is_ok()).collect();
            // Gone meanwhile, or all there is of a piece.
            if of_a.binary_search(&b).is_err() || of_a.len() + of_b.len() < 7 {
                continue;
            }
            if shared.len() != 2 {
                // Only a corner in the middle of a sliver of three, or a neck.
                if let Some(&middle) = shared.iter().find(|&&v| self.round[v as usize].len() == 3) {
                    let end = if of_a.len() > 3 { a } else { b };
                    if of_a.len().max(of_b.len()) > 3 {
                        todo.extend([(a, b), (middle, end)]);
                    }
                } else if let Some(copies) = shared.iter().find_map(|&c| self.cut_neck([a, b, c])) {
                    any = true;
                    todo.extend([(a, b), copies]);
                }
                continue;
            }
            any = true;
            for i in std::mem::take(&mut self.round[a as usize]) {
                let t = self.triangles[i as usize];
                if t.contains(&b) {
                    for v in t.iter().filter(|&&v| v != a) {
                        self.round[*v as usize].retain(|&k| k != i);
                    }
                    self.triangles[i as usize] = GONE;
                } else {
                    let t = t.map(|v| if v == a { b } else { v });
                    self.triangles[i as usize] = t;
                    self.round[b as usize].push(i);
                    todo.extend(t.iter().filter(|&&v| v != b && self.apart(v, b) < least).map(|&v| (v, b)));
                }
            }
        }
        any
    }

    /// Cut the surface along three edges in a ring that aren't a triangle of
    /// it, and close both ends. The first two corners' copies on the far side.
    fn cut_neck(&mut self, ring: [u32; 3]) -> Option<(u32, u32)> {
        let [a, b, c] = ring;
        // The triangle on the left of an edge, and its third corner.
        let left = |from: u32, to: u32| {
            self.round[from as usize].iter().find_map(|&i| {
                let t = self.triangles[i as usize];
                (0..3).find(|&k| t[k] == from && t[(k + 1) % 3] == to).map(|k| (i, t[(k + 2) % 3]))
            })
        };
        if left(a, b)?.1 == c || left(b, a)?.1 == c {
            return None;
        }
        // Round each corner, from the way on to the way back.
        let mut fans: [Vec<u32>; 3] = Default::default();
        for (k, fan) in fans.iter_mut().enumerate() {
            let (at, back) = (ring[k], ring[(k + 2) % 3]);
            let mut to = ring[(k + 1) % 3];
            while to != back {
                if fan.len() > self.round[at as usize].len() {
                    return None;
                }
                let (i, next) = left(at, to)?;
                fan.push(i);
                to = next;
            }
        }
        let first = self.positions.len() as u32;
        for (k, fan) in fans.into_iter().enumerate() {
            let (old, new) = (ring[k], first + k as u32);
            self.positions.push(self.positions[old as usize]);
            self.round[old as usize].retain(|i| !fan.contains(i));
            for &i in &fan {
                self.triangles[i as usize] = self.triangles[i as usize].map(|v| if v == old { new } else { v });
            }
            self.round.push(fan);
        }
        for cap in [[a, b, c], [first, first + 2, first + 1]] {
            let i = self.triangles.len() as u32;
            self.triangles.push(cap);
            cap.iter().for_each(|&v| self.round[v as usize].push(i));
        }
        Some((first, first + 1))
    }

    /// Corners nearer each other than `least` that no edge joins.
    fn touching(&self, least: f64) -> Vec<(u32, u32)> {
        // Looked through along a direction no face is likely to lie across.
        const ALONG: Vec3 = [0.6113, 0.5231, 0.5939];
        let mut order: Vec<(f64, u32)> =
            (0..self.positions.len()).filter(|&i| !self.round[i].is_empty()).map(|i| (crate::vector::dot(self.positions[i], ALONG), i as u32)).collect();
        order.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut out = Vec::new();
        for (k, &(at, a)) in order.iter().enumerate() {
            for &(_, b) in order[k + 1..].iter().take_while(|(to, _)| to - at < least) {
                if self.apart(a, b) < least && self.neighbours(a).binary_search(&b).is_err() {
                    out.push((a, b));
                }
            }
        }
        out
    }

    /// Two corners in the same place: opposite each other across an edge whose
    /// triangles are folded together, the edge is turned to join them; at the
    /// end of a crease, the crease is made shorter.
    fn unfold(&mut self, a: u32, b: u32, least: f64) -> bool {
        /// Edges at a crease's end may be this many times longer.
        const CREASE: f64 = 10.0;
        let (of_a, of_b) = (self.neighbours(a), self.neighbours(b));
        if of_a.is_empty() || of_b.is_empty() || of_a.binary_search(&b).is_ok() {
            return false;
        }
        for &i in &self.round[a as usize] {
            let t = self.triangles[i as usize];
            let k = t.iter().position(|&v| v == a).expect("it is round that corner");
            let (c, d) = (t[(k + 1) % 3], t[(k + 2) % 3]);
            let across = self.round[b as usize].iter().copied().find(|&j| sides(&self.triangles[j as usize]).contains(&(d, c)));
            if let Some(j) = across {
                self.triangles[i as usize] = [a, c, b];
                self.triangles[j as usize] = [b, d, a];
                self.round[d as usize].retain(|&k| k != i);
                self.round[c as usize].retain(|&k| k != j);
                self.round[b as usize].push(i);
                self.round[a as usize].push(j);
                self.collapse(vec![(a, b)], least);
                return true;
            }
        }
        let ends = of_a.iter().map(|&v| (a, v)).chain(of_b.iter().map(|&v| (b, v)));
        let Some((v, to)) = ends.min_by(|x, y| self.apart(x.0, x.1).total_cmp(&self.apart(y.0, y.1))) else { return false };
        self.apart(v, to) < CREASE * least && self.collapse(vec![(v, to)], least)
    }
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
    draw_in(positions, triangles, toward, PINCH_GAP);
}

/// Move these vertices `by` that much toward the middle of their own
/// triangles.
fn draw_in(positions: &mut [Vec3], triangles: &[[u32; 3]], mut toward: IntMap<u32, Vec3>, by: f64) {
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
                p[k] += d[k] / len * by;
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
    fn short_edges_go_and_nothing_else_does() {
        // A ball, with a corner put in on some edges a hair from their end.
        let ball = MeshSolid::new(&ball([0.0; 3], 10.0)).unwrap();
        let (mut p, mut t) = ball.shared();
        let count = (p.len(), t.len());
        for k in 0..200 {
            let [a, b, c] = t[k * 7];
            let other = t.iter().position(|t| (0..3).any(|i| [t[i], t[(i + 1) % 3]] == [b, a])).unwrap();
            let d = *t[other].iter().find(|v| **v != a && **v != b).unwrap();
            let (new, at, end) = (p.len() as u32, p[a as usize], p[b as usize]);
            p.push(std::array::from_fn(|i| at[i] + 1e-4 * (end[i] - at[i])));
            t[k * 7] = [new, b, c];
            t[other] = [new, a, d];
            t.extend([[a, new, c], [b, new, d]]);
        }
        let split = MeshSolid::from_surface(&p, &t).unwrap();
        let clean = split.without_short_edges(2e-4);
        let (points, triangles) = clean.shared();
        assert_eq!((points.len(), triangles.len()), count);
        assert!(is_closed(&triangles) && split.shared().1.len() == count.1 + 400);
        assert!((clean.volume() - ball.volume()).abs() < 0.05, "{} {}", clean.volume(), ball.volume());
        assert_eq!((clean.pieces(), clean.genus()), (1, 0));
        // A corner in the middle of a sliver goes with it.
        let mut p: Vec<Vec3> = vec![[0.0; 3], [1e-5, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 1.0, 1e-5], [4.0, 1.0, 0.0], [-4.0, 1.0, 0.0], [0.0, 1.0, -5.0]];
        p[3][0] = 5e-6;
        let mut t = vec![[0, 1, 3], [1, 2, 3], [2, 0, 3], [1, 4, 2], [0, 2, 5], [1, 0, 6], [4, 1, 6], [0, 5, 6], [2, 4, 6], [5, 2, 6]];
        assert!(is_closed(&t));
        assert!(collapse_short(&mut p, &mut t, 1e-4) && is_closed(&t));
        assert_eq!(t.len(), 6);
        // Two triangles folded together, their far corners in one place, on
        // top of a box: they go, and the box is as it was.
        let mut p: Vec<Vec3> = vec![[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.5, 0.5, -1.0], [0.5, 0.5, 0.0]];
        p.push([0.5, 0.5, 1e-5]);
        let mut t = vec![[0, 1, 5], [1, 2, 5], [2, 6, 5], [2, 3, 6], [3, 0, 6], [0, 5, 6], [1, 0, 4], [2, 1, 4], [3, 2, 4], [0, 3, 4]];
        // Turn the short edge, so that only the fold is left.
        t[2] = [2, 0, 5];
        t[5] = [0, 2, 6];
        assert!(is_closed(&t));
        assert!(collapse_short(&mut p, &mut t, 1e-4) && is_closed(&t));
        assert_eq!(t.len(), 8);
        // Two tents standing on one edge, a hair apart at its end: they are
        // set further apart.
        let mut p: Vec<Vec3> = vec![[0.0; 3], [5.0, 0.0, 0.0], [5.0, 3.0, 0.0], [5.0, 0.0, 3.0], [0.0; 3], [5.0, -1e-5, 0.0], [5.0, -3.0, 0.0], [5.0, -1.0, 3.0]];
        let mut t = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3], [4, 5, 6], [4, 7, 5], [4, 6, 7], [5, 7, 6]];
        p[4] = [0.0, -1.0, 0.0];
        assert!(is_closed(&t) && collapse_short(&mut p, &mut t, 1e-4) && t.len() == 8);
        assert!(p[1][1] - p[5][1] > 2e-4, "{:?} {:?}", p[1], p[5]);
        // An hourglass with a waist too narrow to store comes in two.
        let mut p: Vec<Vec3> = vec![[0.0; 3], [1e-5, 0.0, 0.0], [0.0, 1.0, 0.0]];
        for z in [2.0, -2.0] {
            p.extend([[-2.0, -2.0, z], [2.0, -2.0, z], [0.0, 3.0, z]]);
        }
        let mut t = vec![[3, 4, 5], [8, 7, 6]];
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            t.extend([[i, j, 3 + j], [i, 3 + j, 3 + i], [j, i, 6 + j], [i, 6 + i, 6 + j]]);
        }
        assert!(is_closed(&t));
        assert!(collapse_short(&mut p, &mut t, 1e-4) && is_closed(&t));
        assert_eq!(t.len(), 12);
        let mut used: Vec<u32> = t.iter().flatten().copied().collect();
        used.sort_unstable();
        used.dedup();
        assert_eq!(used.len(), 10, "five corners each: {used:?}");
        // Too short an edge that is all there is of a piece stays.
        let mut tiny = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        collapse_short(&mut vec![[0.0; 3], [1e-5, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], &mut tiny, 1e-4);
        assert_eq!(tiny.len(), 4);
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
