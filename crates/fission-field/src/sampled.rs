//! Signed distance to a closed triangle mesh.
//!
//! This is how a B-rep body with no field recipe (it was filleted, imported,
//! threaded...) joins a field: its display mesh, measured exactly. The sign
//! comes from the normal of the nearest face, edge or vertex, each edge's and
//! vertex's being the blend of the faces round it, which is right for any
//! closed mesh without needing rays.

use std::collections::HashMap;

use fission_kernel::{Mesh, Vec3};

pub struct MeshSdf {
    triangles: Vec<Triangle>,
    nodes: Vec<Node>,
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
            if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] || len < 1e-14 {
                continue;
            }
            corners.push(t);
            normals.push(n.map(|x| x / len));
        }
        if corners.is_empty() {
            return Err("the body has no surface to measure from".into());
        }
        // Corner normals weigh each face by its angle there; edge normals add the two faces.
        let mut at_corner = vec![[0.0; 3]; points.len()];
        let mut at_edge: HashMap<(u32, u32), Vec3> = HashMap::new();
        for (t, n) in corners.iter().zip(&normals) {
            for i in 0..3 {
                let (here, next, prev) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
                let (u, v) = (sub(points[next as usize], points[here as usize]), sub(points[prev as usize], points[here as usize]));
                let angle = dot(cross(u, v), cross(u, v)).sqrt().atan2(dot(u, v));
                add_to(&mut at_corner[here as usize], *n, angle);
                add_to(at_edge.entry((here.min(next), here.max(next))).or_insert([0.0; 3]), *n, 1.0);
            }
        }
        let mut triangles: Vec<Triangle> = corners
            .iter()
            .zip(&normals)
            .map(|(t, n)| Triangle {
                p: t.map(|i| points[i as usize]),
                normal: *n,
                edge_normals: std::array::from_fn(|i| at_edge[&(t[i].min(t[(i + 1) % 3]), t[i].max(t[(i + 1) % 3]))]),
                corner_normals: t.map(|i| at_corner[i as usize]),
            })
            .collect();
        let mut nodes = vec![Node { lo: [0.0; 3], hi: [0.0; 3], a: 0, count: 0 }];
        build(&mut triangles, 0, &mut nodes, 0);
        Ok(MeshSdf { triangles, nodes })
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        (self.nodes[0].lo, self.nodes[0].hi)
    }

    /// Distance to the surface: negative inside.
    pub fn distance(&self, p: Vec3) -> f64 {
        let mut best = f64::INFINITY;
        let mut outside = true;
        let mut stack = [0u32; 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let node = &self.nodes[stack[top] as usize];
            if box_distance2(p, node) >= best {
                continue;
            }
            if node.count > 0 {
                for t in &self.triangles[node.a as usize..(node.a + node.count) as usize] {
                    let (q, normal) = nearest(t, p);
                    let away = sub(p, q);
                    let d2 = dot(away, away);
                    if d2 < best {
                        best = d2;
                        outside = dot(away, normal) >= 0.0;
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
        if outside { best.sqrt() } else { -best.sqrt() }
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
        close(sdf.distance([2.0, 3.0, 1.0]), -1.0);
        close(sdf.distance([2.0, 3.0, 5.0]), 3.0);
        close(sdf.distance([-3.0, -4.0, 1.0]), 5.0);
        close(sdf.distance([7.0, 10.0, 1.0]), 5.0);
        close(sdf.distance([0.5, 3.0, 1.0]), -0.5);
        assert_eq!(sdf.bounds(), ([0.0, 0.0, 0.0], [4.0, 6.0, 2.0]));
    }
}
