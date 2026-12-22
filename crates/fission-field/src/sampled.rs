//! Signed distance to a triangle mesh.
//!
//! This is how a B-rep body with no field recipe (it was filleted, imported,
//! threaded...) joins a field: its display mesh, measured exactly. The sign
//! comes from the normal of the nearest face, edge or vertex, each edge's and
//! vertex's being the blend of the faces round it, which is right for any
//! closed mesh without needing rays.
//!
//! An imported STEP file is often several solids, some touching or running
//! into each other, with loose surfaces among them. So the mesh is taken
//! apart into its connected pieces, and each closed one judged by itself: a
//! point is inside if any solid holds it, less that solid's own cavities.
//! Where solids overlap, the depth inside is to the nearest surface even if
//! that is buried in another solid: it reads short, never long.

use std::collections::HashMap;

use fission_kernel::{Mesh, Vec3};

pub struct MeshSdf {
    pieces: Vec<Piece>,
    lo: Vec3,
    hi: Vec3,
}

/// One connected piece of the mesh.
struct Piece {
    triangles: Vec<Triangle>,
    nodes: Vec<Node>,
    kind: Kind,
}

enum Kind {
    /// Closed round a solid, with these other pieces as its cavities.
    Solid { cavities: Vec<usize> },
    /// Closed round a cavity in a solid.
    Cavity,
    /// Open: it has two sides but no inside.
    Sheet,
}

struct Triangle {
    p: [Vec3; 3],
    normal: Vec3,
    /// Normal to judge by when the nearest point is on edge `i` (from `p[i]`
    /// to the next corner), and at corner `i`.
    edge_normals: [Vec3; 3],
    corner_normals: [Vec3; 3],
}

/// A box of triangles: two child boxes, or a few triangles.
struct Node {
    lo: Vec3,
    hi: Vec3,
    /// Children at `a` and `a + 1` when `count` is 0, else triangles `a..a + count`.
    a: u32,
    count: u32,
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn add_to(a: &mut Vec3, b: Vec3, scale: f64) {
    for k in 0..3 {
        a[k] += b[k] * scale;
    }
}

impl MeshSdf {
    pub fn new(mesh: &Mesh) -> Result<MeshSdf, String> {
        // Faces repeat the vertices they share, so match them up by position.
        let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
        let mut points: Vec<Vec3> = Vec::new();
        let welded: Vec<u32> = mesh
            .positions
            .iter()
            .map(|p| {
                let p = p.map(|x| x as f64);
                *ids.entry(p.map(|x| (x * 1e4).round() as i64)).or_insert_with(|| {
                    points.push(p);
                    points.len() as u32 - 1
                })
            })
            .collect();
        let mut corners: Vec<[u32; 3]> = Vec::new();
        let mut normals: Vec<Vec3> = Vec::new();
        for t in mesh.indices.chunks_exact(3) {
            let t = [welded[t[0] as usize], welded[t[1] as usize], welded[t[2] as usize]];
            let [a, b, c] = t.map(|i| points[i as usize]);
            let n = cross(sub(b, a), sub(c, a));
            let len = dot(n, n).sqrt();
            if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
                continue;
            }
            // One with its corners in a line still joins those on its sides:
            // without it there would be a slit between them.
            corners.push(t);
            normals.push(if len < 1e-14 { [0.0; 3] } else { n.map(|x| x / len) });
        }
        straighten(&points, &corners, &mut normals);
        MeshSdf::from_corners(points, corners, normals, false)
    }

    /// One face of a mesh, as a sheet.
    pub fn face(mesh: &Mesh, face: u32) -> Result<MeshSdf, String> {
        let (mut points, mut corners, mut normals) = (Vec::new(), Vec::new(), Vec::new());
        for (t, _) in mesh.indices.chunks_exact(3).zip(&mesh.face_ids).filter(|(_, f)| **f == face) {
            let [a, b, c]: [Vec3; 3] = std::array::from_fn(|i| mesh.positions[t[i] as usize].map(|x| x as f64));
            let n = cross(sub(b, a), sub(c, a));
            let len = dot(n, n).sqrt();
            if len >= 1e-14 {
                let at = points.len() as u32;
                points.extend([a, b, c]);
                corners.push([at, at + 1, at + 2]);
                normals.push(n.map(|x| x / len));
            }
        }
        MeshSdf::from_corners(points, corners, normals, true)
    }

    fn from_corners(points: Vec<Vec3>, corners: Vec<[u32; 3]>, normals: Vec<Vec3>, sheet: bool) -> Result<MeshSdf, String> {
        if corners.is_empty() {
            return Err("the body has no surface to measure from".into());
        }
        let mut pieces = Vec::new();
        let mut volumes = Vec::new();
        if sheet {
            let all: Vec<usize> = (0..corners.len()).collect();
            pieces.push(Piece::new(&points, &corners, &normals, &all, Kind::Sheet));
        } else {
            for members in connected(&points, &corners) {
                let (closed, volume) = enclosed(&points, &corners, &members);
                let kind = match (closed, volume < 0.0) {
                    (false, _) => Kind::Sheet,
                    (true, true) => Kind::Cavity,
                    (true, false) => Kind::Solid { cavities: vec![] },
                };
                pieces.push(Piece::new(&points, &corners, &normals, &members, kind));
                volumes.push(volume);
            }
            // Each cavity belongs to the smallest solid round it. One with no
            // solid round it is a solid facing the wrong way.
            for i in 0..pieces.len() {
                if !matches!(pieces[i].kind, Kind::Cavity) {
                    continue;
                }
                let at = pieces[i].triangles[0].p[0];
                let holder = (0..pieces.len())
                    .filter(|&j| matches!(pieces[j].kind, Kind::Solid { .. }) && volumes[j] > -volumes[i] && pieces[j].holds(at))
                    .min_by(|&a, &b| volumes[a].total_cmp(&volumes[b]));
                match holder.map(|j| &mut pieces[j].kind) {
                    Some(Kind::Solid { cavities }) => cavities.push(i),
                    _ => pieces[i].flip(),
                }
            }
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for piece in &pieces {
            for k in 0..3 {
                lo[k] = lo[k].min(piece.nodes[0].lo[k]);
                hi[k] = hi[k].max(piece.nodes[0].hi[k]);
            }
        }
        Ok(MeshSdf { pieces, lo, hi })
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        (self.lo, self.hi)
    }

    /// Distance to the surface, negative inside, and which way it rises.
    pub fn distance(&self, p: Vec3) -> (f64, Vec3) {
        let mut best = Hit { d2: f64::INFINITY, ..Default::default() };
        let mut inside = false;
        for piece in &self.pieces {
            let far = box_distance2(p, &piece.nodes[0]);
            match &piece.kind {
                // Only a solid whose box holds the point can hold the point.
                Kind::Solid { cavities } if far == 0.0 && !inside => {
                    let hit = piece.nearest(p, f64::INFINITY);
                    inside = !hit.outside && !cavities.iter().any(|&c| box_distance2(p, &self.pieces[c].nodes[0]) == 0.0 && self.pieces[c].nearest(p, f64::INFINITY).outside);
                    if hit.d2 < best.d2 {
                        best = hit;
                    }
                }
                _ if far < best.d2 => {
                    let hit = piece.nearest(p, best.d2);
                    if hit.d2 < best.d2 {
                        best = hit;
                    }
                }
                _ => {}
            }
        }
        let d = best.d2.sqrt();
        let sign = if inside { -1.0 } else { 1.0 };
        // Too near to tell the way from the nearest point: the normal there.
        let way = if d > 1e-6 { best.away.map(|x| sign * x / d) } else { best.normal.map(|x| x / dot(best.normal, best.normal).sqrt().max(1e-12)) };
        (sign * d, way)
    }
}

/// The nearest point of a piece to somewhere.
#[derive(Clone, Copy, Default)]
struct Hit {
    /// How far, squared.
    d2: f64,
    /// Whether that somewhere is on the side the normals point to.
    outside: bool,
    /// From the nearest point to there, and the normal there.
    away: Vec3,
    normal: Vec3,
}

/// Triangles so thin that their corners' rounding decides which way they
/// face, which an exact cut leaves here and there, take the way of those
/// beside them. Their own could be any, and would turn the sign round of
/// what is nearest their edges.
fn straighten(points: &[Vec3], corners: &[[u32; 3]], normals: &mut [Vec3]) {
    const THIN: f64 = 1e-3;
    let high = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| points[i as usize]);
        let n = cross(sub(b, a), sub(c, a));
        let longest = [sub(b, a), sub(c, b), sub(a, c)].map(|e| dot(e, e)).into_iter().fold(0.0, f64::max);
        (dot(n, n) / longest).sqrt()
    };
    let mut thin: Vec<usize> = (0..corners.len()).filter(|&t| high(&corners[t]) < THIN).collect();
    if thin.is_empty() {
        return;
    }
    let mut known = vec![true; corners.len()];
    let mut at: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    let edges = |t: usize| (0..3).map(move |i| (corners[t][i], corners[t][(i + 1) % 3])).map(|(a, b)| (a.min(b), a.max(b)));
    for &t in &thin {
        known[t] = false;
        edges(t).for_each(|e| {
            at.entry(e).or_default();
        });
    }
    for t in 0..corners.len() {
        for e in edges(t) {
            if let Some(on) = at.get_mut(&e) {
                on.push(t);
            }
        }
    }
    // From the sound ones inwards, a row at a time.
    while !thin.is_empty() {
        let beside = |t: usize| {
            let mut sum = [0.0; 3];
            for e in edges(t) {
                at[&e].iter().filter(|o| known[**o]).for_each(|o| add_to(&mut sum, normals[*o], 1.0));
            }
            let len = dot(sum, sum).sqrt();
            (len > 1e-6).then(|| sum.map(|x| x / len))
        };
        let found: Vec<(usize, Vec3)> = thin.iter().filter_map(|&t| Some((t, beside(t)?))).collect();
        if found.is_empty() {
            break;
        }
        for (t, n) in found {
            (normals[t], known[t]) = (n, true);
        }
        thin.retain(|t| !known[*t]);
    }
}

/// Triangles in groups joined along their edges. Where solids touch, more
/// than two share an edge: there each joins the next one round that has the
/// same material between them.
fn connected(points: &[Vec3], corners: &[[u32; 3]]) -> Vec<Vec<usize>> {
    // Per edge, each triangle on it: whether it runs the edge low to high,
    // and its third corner.
    let mut at: HashMap<(u32, u32), Vec<(usize, bool, u32)>> = HashMap::new();
    for (t, c) in corners.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (c[i], c[(i + 1) % 3]);
            at.entry((a.min(b), a.max(b))).or_default().push((t, a < b, c[(i + 2) % 3]));
        }
    }
    let mut parent: Vec<usize> = (0..corners.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut join = |a: usize, b: usize| {
        let (a, b) = (root(&mut parent, a), root(&mut parent, b));
        parent[a.max(b)] = a.min(b);
    };
    for (&(a, b), on) in &at {
        if let [(s, ..), (t, ..)] = on[..] {
            join(s, t);
            continue;
        }
        let from = points[a as usize];
        let along = sub(points[b as usize], from);
        let len2 = dot(along, along);
        // Angles round the edge, from the first triangle.
        let out = |c: u32| {
            let v = sub(points[c as usize], from);
            let h = dot(v, along) / len2;
            sub(v, along.map(|x| x * h))
        };
        let zero = out(on[0].2);
        let side = cross(along, zero);
        let angle = |c: u32| (dot(out(c), side) / len2.sqrt()).atan2(dot(out(c), zero));
        // A triangle running low to high has its material just behind it.
        let mut backs: Vec<(usize, f64)> = on.iter().filter(|o| !o.1).map(|o| (o.0, angle(o.2))).collect();
        for &(t, _, c) in on.iter().filter(|o| o.1) {
            let here = angle(c);
            let turn = |to: f64| {
                let d = (here - to).rem_euclid(std::f64::consts::TAU);
                if d < 1e-6 { d + std::f64::consts::TAU } else { d }
            };
            if let Some(i) = (0..backs.len()).min_by(|&i, &j| turn(backs[i].1).total_cmp(&turn(backs[j].1))) {
                join(t, backs.swap_remove(i).0);
            }
        }
    }
    let mut group = HashMap::new();
    let mut out: Vec<Vec<usize>> = Vec::new();
    for t in 0..corners.len() {
        let r = root(&mut parent, t);
        let g = *group.entry(r).or_insert_with(|| {
            out.push(Vec::new());
            out.len() - 1
        });
        out[g].push(t);
    }
    out
}

/// Whether a piece closes (but for cracks too small to matter) and the
/// volume it goes round: negative when it faces inward.
fn enclosed(points: &[Vec3], corners: &[[u32; 3]], members: &[usize]) -> (bool, f64) {
    let mut open: HashMap<(u32, u32), i32> = HashMap::new();
    let (mut volume, mut area) = (0.0, 0.0);
    let from = points[corners[members[0]][0] as usize];
    for &t in members {
        let c = corners[t];
        for i in 0..3 {
            let (a, b) = (c[i], c[(i + 1) % 3]);
            *open.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
        let [a, b, c] = c.map(|i| sub(points[i as usize], from));
        let n = cross(sub(b, a), sub(c, a));
        volume += dot(a, cross(b, c)) / 6.0;
        area += dot(n, n).sqrt() / 2.0;
    }
    let rim: f64 = open.iter().filter(|(_, n)| **n != 0).map(|((a, b), _)| fission_kernel::dist(points[*a as usize], points[*b as usize])).sum();
    // The largest hole a rim that long can go round.
    (rim * rim / (4.0 * std::f64::consts::PI) < 0.01 * area, volume)
}

impl Piece {
    fn new(points: &[Vec3], corners: &[[u32; 3]], normals: &[Vec3], members: &[usize], kind: Kind) -> Piece {
        // Corner normals weigh each face by its angle there; edge normals add the two faces.
        let mut at_corner: HashMap<u32, Vec3> = HashMap::new();
        let mut at_edge: HashMap<(u32, u32), Vec3> = HashMap::new();
        for (t, n) in members.iter().map(|&m| (corners[m], normals[m])) {
            for i in 0..3 {
                let (here, next, prev) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
                let (u, v) = (sub(points[next as usize], points[here as usize]), sub(points[prev as usize], points[here as usize]));
                let angle = dot(cross(u, v), cross(u, v)).sqrt().atan2(dot(u, v));
                add_to(at_corner.entry(here).or_insert([0.0; 3]), n, angle);
                add_to(at_edge.entry((here.min(next), here.max(next))).or_insert([0.0; 3]), n, 1.0);
            }
        }
        let mut triangles: Vec<Triangle> = members
            .iter()
            .map(|&m| (corners[m], normals[m]))
            .map(|(t, normal)| Triangle {
                p: t.map(|i| points[i as usize]),
                normal,
                edge_normals: std::array::from_fn(|i| at_edge[&(t[i].min(t[(i + 1) % 3]), t[i].max(t[(i + 1) % 3]))]),
                corner_normals: t.map(|i| at_corner[&i]),
            })
            .collect();
        let mut nodes = vec![Node { lo: [0.0; 3], hi: [0.0; 3], a: 0, count: 0 }];
        build(&mut triangles, 0, &mut nodes, 0);
        Piece { triangles, nodes, kind }
    }

    /// Turned outside in, as a solid.
    fn flip(&mut self) {
        for t in &mut self.triangles {
            t.normal = t.normal.map(|x| -x);
            t.edge_normals = t.edge_normals.map(|n| n.map(|x| -x));
            t.corner_normals = t.corner_normals.map(|n| n.map(|x| -x));
        }
        self.kind = Kind::Solid { cavities: vec![] };
    }

    fn holds(&self, p: Vec3) -> bool {
        box_distance2(p, &self.nodes[0]) == 0.0 && !self.nearest(p, f64::INFINITY).outside
    }

    /// The nearest point of the piece, if its squared distance is less than
    /// `best`.
    fn nearest(&self, p: Vec3, best: f64) -> Hit {
        let mut best = Hit { d2: best, outside: true, ..Default::default() };
        let mut stack = [0u32; 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let node = &self.nodes[stack[top] as usize];
            if box_distance2(p, node) >= best.d2 {
                continue;
            }
            if node.count > 0 {
                for t in &self.triangles[node.a as usize..(node.a + node.count) as usize] {
                    let (q, normal) = nearest(t, p);
                    let away = sub(p, q);
                    let d2 = dot(away, away);
                    if d2 < best.d2 {
                        best = Hit { d2, outside: dot(away, normal) >= 0.0, away, normal };
                    }
                }
            } else if top + 2 <= stack.len() {
                // The nearer child last, so it is looked at first.
                let (a, b) = (node.a, node.a + 1);
                let near_a = box_distance2(p, &self.nodes[a as usize]) <= box_distance2(p, &self.nodes[b as usize]);
                (stack[top], stack[top + 1]) = if near_a { (b, a) } else { (a, b) };
                top += 2;
            }
        }
        best
    }
}

fn box_distance2(p: Vec3, node: &Node) -> f64 {
    (0..3).map(|k| (node.lo[k] - p[k]).max(p[k] - node.hi[k]).max(0.0).powi(2)).sum()
}

/// Box up `triangles` (which start at `first` in the whole list) as
/// `nodes[slot]`, splitting them in two until a box holds only a few.
fn build(triangles: &mut [Triangle], first: u32, nodes: &mut Vec<Node>, slot: usize) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for t in triangles.iter() {
        for p in &t.p {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    if triangles.len() <= 4 {
        nodes[slot] = Node { lo, hi, a: first, count: triangles.len() as u32 };
        return;
    }
    let axis = (0..3).max_by(|&a, &b| (hi[a] - lo[a]).total_cmp(&(hi[b] - lo[b]))).unwrap();
    let middle = |t: &Triangle| t.p[0][axis] + t.p[1][axis] + t.p[2][axis];
    let half = triangles.len() / 2;
    triangles.select_nth_unstable_by(half, |a, b| middle(a).total_cmp(&middle(b)));
    let (left, right) = triangles.split_at_mut(half);
    let children = nodes.len();
    nodes.push(Node { lo, hi, a: 0, count: 0 });
    nodes.push(Node { lo, hi, a: 0, count: 0 });
    nodes[slot] = Node { lo, hi, a: children as u32, count: 0 };
    build(left, first, nodes, children);
    build(right, first + half as u32, nodes, children + 1);
}

/// The point of `t` nearest `p`, and the normal to judge sides by there.
fn nearest(t: &Triangle, p: Vec3) -> (Vec3, Vec3) {
    let [a, b, c] = t.p;
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, t.corner_normals[0]);
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (b, t.corner_normals[1]);
    }
    let lerp = |from: Vec3, by: Vec3, s: f64| -> Vec3 { std::array::from_fn(|k| from[k] + by[k] * s) };
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (lerp(a, ab, d1 / (d1 - d3)), t.edge_normals[0]);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (c, t.corner_normals[2]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (lerp(a, ac, d2 / (d2 - d6)), t.edge_normals[2]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return (lerp(b, sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))), t.edge_normals[1]);
    }
    let denom = 1.0 / (va + vb + vc);
    (lerp(lerp(a, ab, vb * denom), ac, vc * denom), t.normal)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit-ish box as 12 triangles, each face with its own vertices.
    fn box_mesh(size: [f32; 3]) -> Mesh {
        let mut mesh = Mesh::default();
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            for side in [0.0, 1.0] {
                let base = mesh.positions.len() as u32;
                for (cu, cv) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
                    let mut p = [0.0; 3];
                    p[axis] = side * size[axis];
                    p[u] = cu * size[u];
                    p[v] = cv * size[v];
                    mesh.positions.push(p);
                }
                // Outward: counter-clockwise seen from outside.
                let quad = if side == 1.0 { [0, 1, 2, 0, 2, 3] } else { [0, 2, 1, 0, 3, 2] };
                mesh.indices.extend(quad.map(|i| base + i));
            }
        }
        mesh
    }

    #[test]
    fn a_box_measures_right_inside_outside_and_past_its_corners() {
        let sdf = MeshSdf::new(&box_mesh([4.0, 6.0, 2.0])).unwrap();
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} vs {b}");
        close(sdf.distance([2.0, 3.0, 1.0]).0, -1.0);
        close(sdf.distance([2.0, 3.0, 5.0]).0, 3.0);
        close(sdf.distance([-3.0, -4.0, 1.0]).0, 5.0);
        close(sdf.distance([7.0, 10.0, 1.0]).0, 5.0);
        close(sdf.distance([0.5, 3.0, 1.0]).0, -0.5);
        assert_eq!(sdf.bounds(), ([0.0, 0.0, 0.0], [4.0, 6.0, 2.0]));
    }

    /// `mesh` moved by `by`, turned inside out if `flip`, added to `to`.
    fn add(to: &mut Mesh, mesh: &Mesh, by: [f32; 3], flip: bool) {
        let base = to.positions.len() as u32;
        to.positions.extend(mesh.positions.iter().map(|p| [p[0] + by[0], p[1] + by[1], p[2] + by[2]]));
        to.indices.extend(mesh.indices.chunks_exact(3).flat_map(|t| if flip { [t[0], t[2], t[1]] } else { [t[0], t[1], t[2]] }).map(|i| base + i));
    }

    #[test]
    fn several_solids_cavities_and_sheets_are_told_apart() {
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} vs {b}");
        let mut mesh = Mesh::default();
        // A 20 cube with a 10 cube of air in it, a 4 cube loose in that, a
        // cube running into the first one's side, and one that touches it.
        add(&mut mesh, &box_mesh([20.0; 3]), [0.0; 3], false);
        add(&mut mesh, &box_mesh([10.0; 3]), [5.0; 3], true);
        add(&mut mesh, &box_mesh([4.0; 3]), [8.0; 3], false);
        add(&mut mesh, &box_mesh([10.0; 3]), [15.5, 5.0, 5.0], false);
        add(&mut mesh, &box_mesh([20.0; 3]), [0.0, 0.0, -20.0], false);
        let sdf = MeshSdf::new(&mesh).unwrap();
        close(sdf.distance([10.0, 10.0, 10.0]).0, -2.0);
        close(sdf.distance([6.0, 10.0, 10.0]).0, 1.0);
        close(sdf.distance([2.0, 10.0, 10.0]).0, -2.0);
        close(sdf.distance([23.0, 10.0, 10.0]).0, -2.5);
        assert!(sdf.distance([18.0, 10.0, 10.0]).0 < 0.0, "in both");
        close(sdf.distance([30.5, 10.0, 10.0]).0, 5.0);
        close(sdf.distance([10.0, 10.0, -10.0]).0, -10.0);
        close(sdf.distance([-3.0, 10.0, 10.0]).0, 3.0);
        // Inside out, alone, is still a solid.
        let mut inverted = Mesh::default();
        add(&mut inverted, &box_mesh([4.0; 3]), [0.0; 3], true);
        close(MeshSdf::new(&inverted).unwrap().distance([2.0, 2.0, 1.0]).0, -1.0);
        // One side of a box is a sheet: the same distance either way.
        let mut sheet = box_mesh([10.0; 3]);
        sheet.indices.truncate(6);
        let sdf = MeshSdf::new(&sheet).unwrap();
        close(sdf.distance([3.0, 5.0, 5.0]).0, 3.0);
        close(sdf.distance([-3.0, 5.0, 5.0]).0, 3.0);
    }
}
