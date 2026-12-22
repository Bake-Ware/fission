//! Signed distance to a mesh from a file, with an inside that can be relied
//! on whatever state the mesh is in.
//!
//! How far a point is from the surface comes from a search of the triangles.
//! Which side it is on comes from the mesh's winding number there: how many
//! times the surface goes round the point, summed over every triangle. That
//! doesn't care about a hole, a few flipped faces, or shells run through each
//! other, where asking the nearest triangle which way it faces does. Far
//! triangles are summed in bunches (after Barill et al., "Fast Winding
//! Numbers for Soups and Clouds", 2018), and a coarse grid of distances
//! remembers what is already known, so neither is slow.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

use fission_kernel::{Isometry, Mesh, MeshReport, Soup, Vec3};

use crate::mend::mend;
use crate::meshbool::MeshSolid;
use crate::vector::{add_scaled, cross, dot, sub};

/// Triangles a box may hold before it is split.
const LEAF: usize = 4;
/// A bunch is far off when it is this many times its own size away.
const FAR: f64 = 2.5;
/// Steps of the grid along the mesh's longest side.
const STEPS: f64 = 96.0;
/// Fewer triangles than this in a branch aren't worth a thread.
const SPLIT: usize = 1 << 15;

/// A mesh from a file, ready to be built on: its triangles as a closed
/// solid, and its distance.
pub struct Sculpt {
    pub report: MeshReport,
    pub solid: MeshSolid,
    pub sdf: Arc<SculptSdf>,
    /// With fewer triangles, by tolerance.
    simpler: RefCell<Vec<(f64, MeshSolid)>>,
}

/// Cells along the longest side when a mesh has to be given a new skin.
const RESKIN: f64 = 320.0;

impl Sculpt {
    pub fn new(soup: &Soup) -> Result<Sculpt, String> {
        let mended = mend(soup)?;
        match mended.solid {
            Some(solid) => {
                let (points, triangles) = solid.triangles();
                let sdf = SculptSdf::new(&points, &triangles, true)?;
                Ok(Sculpt { report: mended.report, solid, sdf: Arc::new(sdf), simpler: Default::default() })
            }
            // Its shells can't be sorted out as they are.
            None => Sculpt::reskinned(&mended.points, &mended.triangles, mended.report),
        }
    }

    /// A new skin round what the triangles (closed, but perhaps running
    /// through themselves) go round.
    fn reskinned(points: &[Vec3], triangles: &[[u32; 3]], mut report: MeshReport) -> Result<Sculpt, String> {
        let rough = Arc::new(SculptSdf::new(points, triangles, false)?);
        let cell = (0..3).map(|k| report.max[k] - report.min[k]).fold(0.0, f64::max) / RESKIN;
        let (points, triangles) = crate::mesh::surface(&crate::Field::sculpt(rough.clone()), cell, &|| false).map_err(|_| "stopped")?;
        if triangles.is_empty() {
            return Err("the mesh encloses nothing".into());
        }
        let solid = MeshSolid::from_surface(&points, &triangles).map_err(|e| format!("the mesh can't be made into a solid: {e}"))?;
        report.reskinned = Some(points.iter().map(|p| rough.distance(*p).0.abs()).fold(0.0, f64::max));
        report.volume = solid.volume();
        report.solids = solid.bodies();
        let sdf = SculptSdf::new(&points, &triangles, true)?;
        Ok(Sculpt { report, solid, sdf: Arc::new(sdf), simpler: Default::default() })
    }

    /// The solid within `tolerance`, for looking at: a sculpt can have many
    /// more triangles than a screen has dots.
    fn within(&self, tolerance: f64) -> MeshSolid {
        if !(tolerance > 0.0) {
            return self.solid.clone();
        }
        let mut kept = self.simpler.borrow_mut();
        if let Some((_, solid)) = kept.iter().find(|(t, _)| *t == tolerance) {
            return solid.clone();
        }
        let solid = self.solid.simpler(tolerance);
        kept.push((tolerance, solid.clone()));
        solid
    }
}

/// A sculpt somewhere: grown `scale` times about its own origin, then moved.
#[derive(Clone)]
pub struct PlacedSculpt {
    pub sculpt: Rc<Sculpt>,
    pub scale: f64,
    pub by: Isometry,
}

/// Meshes coarser than this (in mm) are for looking at, and needn't have
/// every triangle of a sculpt.
const LOOKING: f64 = 0.03;

impl PlacedSculpt {
    pub fn field(&self) -> crate::Field {
        crate::Field::sculpt(self.sculpt.sdf.clone()).scaled([0.0; 3], self.scale).placed(&self.by)
    }

    /// Its own triangles, or for a rough `tolerance` fewer, within half that.
    pub fn solid(&self, tolerance: f64) -> MeshSolid {
        let solid = if tolerance > LOOKING { self.sculpt.within(tolerance / 2.0 / self.scale) } else { self.sculpt.solid.clone() };
        solid.scaled(self.scale, &self.by)
    }

    /// To show it: one face, unless it has real edges.
    pub fn mesh(&self, tolerance: f64) -> Mesh {
        let (points, triangles) = self.solid(tolerance).triangles();
        let mut mesh = crate::mesh::finish(&points, &triangles, self.crease());
        mesh.volume = self.volume();
        mesh
    }

    /// How small a face or an edge of it has to be not to count as one.
    pub fn crease(&self) -> f64 {
        let (lo, hi) = self.sculpt.sdf.bounds();
        self.scale * fission_kernel::dist(lo, hi) / 200.0
    }

    pub fn moved(&self, by: &Isometry) -> PlacedSculpt {
        PlacedSculpt { by: self.by.then(by), ..self.clone() }
    }

    pub fn scaled(&self, center: Vec3, factor: f64) -> PlacedSculpt {
        let shift = std::array::from_fn(|k| factor * self.by.shift[k] + (1.0 - factor) * center[k]);
        PlacedSculpt { scale: factor * self.scale, by: Isometry { shift, ..self.by }, sculpt: self.sculpt.clone() }
    }

    /// The box round it as it lies.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in self.sculpt.sdf.tris.iter().flatten() {
            let p = self.by.apply(p.map(|c| c * self.scale));
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }

    /// The same mesh in the same place.
    pub fn same(&self, other: &PlacedSculpt) -> bool {
        Rc::ptr_eq(&self.sculpt, &other.sculpt) && self.scale == other.scale && self.by == other.by
    }

    /// Up to `count` places on its surface and the way out there: the
    /// middles of triangles and their corners, spread over all of them.
    pub fn places(&self, count: usize) -> Vec<(Vec3, Vec3)> {
        let sdf = &self.sculpt.sdf;
        let step = (2 * sdf.tris.len()).div_ceil(count).max(1);
        let turn = Isometry { shift: [0.0; 3], ..self.by };
        let every = (0..sdf.tris.len()).step_by(step).flat_map(|i| {
            let t = &sdf.tris[i];
            let out = crate::vector::unit(sdf.normal(i as u32)).map(|n| turn.apply(n));
            [t[0], std::array::from_fn(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.0)].map(|p| out.map(|n| (self.by.apply(p.map(|c| c * self.scale)), n)))
        });
        every.flatten().collect()
    }

    pub fn volume(&self) -> f64 {
        self.sculpt.report.volume * self.scale.powi(3)
    }
}

thread_local! {
    /// The sculpts used last, by name: reading and mending one takes seconds.
    static KEPT: RefCell<Vec<(String, Rc<Sculpt>)>> = const { RefCell::new(Vec::new()) };
}

/// The sculpt called `name`, read and mended only if it isn't at hand.
pub fn kept(name: &str, read: &mut dyn FnMut() -> Result<Soup, String>) -> Result<Rc<Sculpt>, String> {
    let known = KEPT.with_borrow(|kept| kept.iter().find(|(n, _)| n == name).map(|(_, s)| s.clone()));
    if let Some(sculpt) = known {
        return Ok(sculpt);
    }
    let sculpt = Rc::new(Sculpt::new(&read()?)?);
    KEPT.with_borrow_mut(|kept| {
        kept.insert(0, (name.into(), sculpt.clone()));
        // Large as they are, a few are enough.
        kept.truncate(4);
    });
    Ok(sculpt)
}

pub struct SculptSdf {
    tris: Vec<[Vec3; 3]>,
    nodes: Vec<Node>,
    grid: Grid,
    /// Closed, and through itself nowhere: then the nearest triangle, met on
    /// its face, does tell the side.
    clean: bool,
}

#[derive(Clone, Copy, Default)]
struct Node {
    lo: Vec3,
    hi: Vec3,
    /// The first triangle, and how many: a leaf holds at most [`LEAF`].
    first: u32,
    count: u32,
    /// How much further on its second half's box is; the first's is next.
    second: u32,
    /// All its triangles' areas with their directions, summed, the middle
    /// of them, and how far from there they reach.
    facing: Vec3,
    middle: Vec3,
    reach: f64,
}

/// Distances at the corners of a coarse grid, and the triangle nearest each.
#[derive(Default)]
struct Grid {
    lo: Vec3,
    step: f64,
    n: [usize; 3],
    at: Vec<(f32, u32)>,
}

/// Boxes in the tree over `n` triangles, halved until they fit a leaf.
fn boxes(n: usize) -> usize {
    // Halving leaves groups of only two sizes, `more` of them one larger.
    let (mut out, mut groups, mut size) = (0, 1, n);
    loop {
        let more = n - size * groups;
        if size + (more > 0) as usize <= LEAF {
            return out + groups;
        }
        if size <= LEAF {
            // The larger groups split once more, the rest are done.
            return out + groups + 2 * more;
        }
        out += groups;
        groups *= 2;
        size = n / groups;
    }
}

fn box_distance2(p: Vec3, node: &Node) -> f64 {
    (0..3).map(|k| (node.lo[k] - p[k]).max(p[k] - node.hi[k]).max(0.0).powi(2)).sum()
}

/// The solid angle a triangle fills, seen from the origin, with its sign.
pub(crate) fn angle([a, b, c]: [Vec3; 3]) -> f64 {
    let (la, lb, lc) = (dot(a, a).sqrt(), dot(b, b).sqrt(), dot(c, c).sqrt());
    let below = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    2.0 * dot(a, cross(b, c)).atan2(below)
}

/// The point of a triangle nearest `p`, and whether it is off its edges.
fn nearest([a, b, c]: &[Vec3; 3], p: Vec3) -> (Vec3, bool) {
    let (ab, ac, ap) = (sub(*b, *a), sub(*c, *a), sub(p, *a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (*a, false);
    }
    let bp = sub(p, *b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (*b, false);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (add_scaled(*a, ab, d1 / (d1 - d3)), false);
    }
    let cp = sub(p, *c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (*c, false);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (add_scaled(*a, ac, d2 / (d2 - d6)), false);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return (add_scaled(*b, sub(*c, *b), (d4 - d3) / ((d4 - d3) + (d5 - d6))), false);
    }
    let all = va + vb + vc;
    if !(all > 0.0) {
        // No area at all: its corners are as good as anything on it.
        return (*a, false);
    }
    (add_scaled(add_scaled(*a, ab, vb / all), ac, vc / all), true)
}

impl SculptSdf {
    /// `clean` promises a closed mesh, faced outward, that nowhere runs
    /// through itself.
    pub fn new(points: &[Vec3], triangles: &[[u32; 3]], clean: bool) -> Result<SculptSdf, String> {
        if triangles.is_empty() {
            return Err("the mesh has no surface to measure from".into());
        }
        let mut tris: Vec<[Vec3; 3]> = triangles.iter().map(|t| t.map(|i| points[i as usize])).collect();
        let mut nodes = vec![Node::default(); boxes(tris.len())];
        build(&mut tris, 0, &mut nodes);
        let mut out = SculptSdf { tris, nodes, grid: Grid::default(), clean };
        out.grid = out.sampled();
        Ok(out)
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        (self.nodes[0].lo, self.nodes[0].hi)
    }

    /// The distance at the corners of a grid a little larger than the mesh.
    fn sampled(&self) -> Grid {
        let (lo, hi) = self.bounds();
        let step = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max) / STEPS;
        if !(step > 0.0) {
            return Grid::default();
        }
        let lo = lo.map(|c| c - 1.5 * step);
        let n: [usize; 3] = std::array::from_fn(|k| ((hi[k] - lo[k]) / step + 1.5).ceil() as usize + 1);
        let rows: Vec<usize> = (0..n[1] * n[2]).collect();
        let row = |&r: &usize| -> Vec<(f32, u32)> {
            let mut near = 0;
            (0..n[0])
                .map(|x| {
                    let p = [lo[0] + x as f64 * step, lo[1] + (r % n[1]) as f64 * step, lo[2] + (r / n[1]) as f64 * step];
                    let hit = self.search(p, near);
                    near = hit.triangle;
                    let d = hit.away2.sqrt();
                    ((if self.outside(p, &hit) { d } else { -d }) as f32, near)
                })
                .collect()
        };
        let at = crate::mesh::par_map(&rows, &|| false, row).unwrap_or_default().concat();
        Grid { lo, step, n, at }
    }

    /// Distance to the surface, negative inside, and which way it rises.
    pub fn distance(&self, p: Vec3) -> (f64, Vec3) {
        // The grid's corner nearest here knows a triangle to start from,
        // and, if it is further from the surface than from here, the side.
        let g = &self.grid;
        let i = std::array::from_fn::<usize, 3, _>(|k| ((p[k] - g.lo[k]) / g.step).round().clamp(0.0, g.n[k].max(1) as f64 - 1.0) as usize);
        let known = g.at.get(i[0] + g.n[0] * (i[1] + g.n[1] * i[2])).copied();
        let hit = self.search(p, known.map_or(0, |k| k.1));
        let corner: Vec3 = std::array::from_fn(|k| g.lo[k] + i[k] as f64 * g.step);
        let outside = match known {
            Some((d, _)) if d.abs() as f64 > 1.001 * fission_kernel::dist(p, corner) => d > 0.0,
            _ => self.outside(p, &hit),
        };
        let (d, sign) = (hit.away2.sqrt(), if outside { 1.0 } else { -1.0 });
        let away = sub(p, hit.at);
        let way = if d > 1e-6 {
            away.map(|x| sign * x / d)
        } else {
            // Too near to tell the way from: the way the triangle faces.
            let n = self.normal(hit.triangle);
            n.map(|x| x / dot(n, n).sqrt().max(1e-300))
        };
        (sign * d, way)
    }

    fn normal(&self, triangle: u32) -> Vec3 {
        let [a, b, c] = self.tris[triangle as usize];
        cross(sub(b, a), sub(c, a))
    }

    fn outside(&self, p: Vec3, hit: &Hit) -> bool {
        if self.clean && hit.face && hit.away2 > 1e-12 {
            let t = &self.tris[hit.triangle as usize];
            let n = self.normal(hit.triangle);
            let longest = (0..3).map(|i| sub(t[(i + 1) % 3], t[i])).map(|e| dot(e, e)).fold(0.0, f64::max);
            // One so thin that rounding turns it says nothing.
            if dot(n, n) > 1e-6 * longest * longest {
                return dot(sub(p, hit.at), n) > 0.0;
            }
        }
        self.winding(p) < 0.5
    }

    /// The nearest point of the surface, beginning with a triangle that may
    /// be near.
    fn search(&self, p: Vec3, guess: u32) -> Hit {
        let look = |i: u32| {
            let (at, face) = nearest(&self.tris[i as usize], p);
            let away = sub(p, at);
            Hit { away2: dot(away, away), at, face, triangle: i }
        };
        let mut best = look(guess);
        let mut stack = [(0u32, 0.0f64); 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let (slot, off) = stack[top];
            if off >= best.away2 {
                continue;
            }
            let node = &self.nodes[slot as usize];
            let n = node.count as usize;
            if n <= LEAF {
                for i in node.first..node.first + node.count {
                    let hit = look(i);
                    if hit.away2 < best.away2 {
                        best = hit;
                    }
                }
                continue;
            }
            let (a, b) = (slot + 1, slot + node.second);
            let (da, db) = (box_distance2(p, &self.nodes[a as usize]), box_distance2(p, &self.nodes[b as usize]));
            // The nearer one last, so it is looked at first.
            (stack[top], stack[top + 1]) = if da <= db { ((b, db), (a, da)) } else { ((a, da), (b, db)) };
            top += 2;
        }
        best
    }

    /// How many times the surface goes round `p`: 1 inside, 0 outside, and
    /// something between near a hole.
    pub fn winding(&self, p: Vec3) -> f64 {
        let mut sum = 0.0;
        let mut stack = [0u32; 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let slot = stack[top];
            let node = &self.nodes[slot as usize];
            let to = sub(node.middle, p);
            let d2 = dot(to, to);
            if d2 > (FAR * node.reach).powi(2) {
                sum += dot(node.facing, to) / (d2 * d2.sqrt());
                continue;
            }
            let n = node.count as usize;
            if n <= LEAF {
                sum += self.tris[node.first as usize..][..n].iter().map(|t| angle(t.map(|c| sub(c, p)))).sum::<f64>();
                continue;
            }
            stack[top] = slot + 1;
            stack[top + 1] = slot + node.second;
            top += 2;
        }
        sum / (4.0 * std::f64::consts::PI)
    }
}

struct Hit {
    away2: f64,
    at: Vec3,
    /// Met on its face, not on an edge or a corner.
    face: bool,
    triangle: u32,
}

/// Box up `tris`, which start at `first`, splitting them in two until a box
/// holds only a few. The first half's boxes come right after their parent's.
fn build(tris: &mut [[Vec3; 3]], first: u32, nodes: &mut [Node]) {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let (mut facing, mut middle, mut area) = ([0.0; 3], [0.0; 3], 0.0);
    for t in tris.iter() {
        for p in t {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let n = cross(sub(t[1], t[0]), sub(t[2], t[0])).map(|x| x / 2.0);
        let a = dot(n, n).sqrt();
        facing = add_scaled(facing, n, 1.0);
        area += a;
        t.iter().for_each(|p| middle = add_scaled(middle, *p, a / 3.0));
    }
    let middle = if area > 0.0 { middle.map(|x| x / area) } else { tris[0][0] };
    let reach = tris.iter().flatten().map(|p| fission_kernel::dist(*p, middle)).fold(0.0, f64::max);
    let n = tris.len();
    let (own, rest) = nodes.split_first_mut().expect("a box for every group");
    *own = Node { lo, hi, first, count: n as u32, second: 1 + boxes(n / 2) as u32, facing, middle, reach };
    if n <= LEAF {
        return;
    }
    let axis = (0..3).max_by(|&a, &b| (hi[a] - lo[a]).total_cmp(&(hi[b] - lo[b]))).unwrap();
    let along = |t: &[Vec3; 3]| t[0][axis] + t[1][axis] + t[2][axis];
    let half = n / 2;
    tris.select_nth_unstable_by(half, |a, b| along(a).total_cmp(&along(b)));
    let (left, right) = tris.split_at_mut(half);
    let (mine, others) = rest.split_at_mut(own.second as usize - 1);
    if n > SPLIT {
        std::thread::scope(|s| {
            s.spawn(|| build(left, first, mine));
            build(right, first + half as u32, others);
        });
    } else {
        build(left, first, mine);
        build(right, first + half as u32, others);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mend::tests::{slab, soup};
    use crate::Field;

    /// Points all over a box a little larger than the ball of radius 10.
    fn spread(n: usize) -> impl Iterator<Item = Vec3> {
        // Steps that never line up with a grid.
        (1..=n).map(|i| [0.754_877_666, 0.569_840_291, 0.430_159_709].map(|s| 26.0 * (i as f64 * s).fract() - 13.0))
    }

    #[test]
    fn boxes_are_counted_as_they_are_made() {
        fn one_by_one(n: usize) -> usize {
            if n <= LEAF { 1 } else { 1 + one_by_one(n / 2) + one_by_one(n - n / 2) }
        }
        assert!((1..3000).all(|n| boxes(n) == one_by_one(n)));
    }

    #[test]
    fn distances_and_sides_agree_with_every_triangle_asked() {
        let ball = soup(&Field::sphere([0.0; 3], 10.0), 1.1);
        for clean in [true, false] {
            let sdf = SculptSdf::new(&ball.points, &ball.triangles, clean).unwrap();
            for p in spread(2000) {
                let all = ball.triangles.iter().map(|t| nearest(&t.map(|i| ball.points[i as usize]), p).0).map(|q| fission_kernel::dist(p, q));
                let want = all.fold(f64::INFINITY, f64::min);
                let whole: f64 = ball.triangles.iter().map(|t| angle(t.map(|i| sub(ball.points[i as usize], p)))).sum::<f64>() / (4.0 * std::f64::consts::PI);
                let (d, way) = sdf.distance(p);
                assert!((d.abs() - want).abs() < 1e-9, "{p:?}: {d} isn't {want}");
                assert_eq!(d < 0.0, whole > 0.5, "{p:?}");
                assert!((sdf.winding(p) - whole).abs() < 0.05, "{p:?}: {} isn't {whole}", sdf.winding(p));
                // It rises the way it says.
                let further = sdf.distance(add_scaled(p, way, 1e-4)).0;
                assert!((further - d - 1e-4).abs() < 2e-5, "{p:?}");
            }
        }
    }

    #[test]
    fn a_broken_mesh_has_the_inside_of_the_whole_one() {
        // A ball with a hole, faces flipped at random, and a second ball
        // pushed through it.
        let mut broken = soup(&Field::sphere([0.0; 3], 10.0), 0.8);
        let gone = broken.triangles[900][0];
        broken.triangles.retain(|t| !t.contains(&gone));
        broken.append(&soup(&Field::sphere([9.0, 0.0, 0.0], 5.0), 0.8));
        for (i, t) in broken.triangles.iter_mut().enumerate() {
            if i % 7 == 0 {
                t.swap(0, 1);
            }
        }
        let s = Sculpt::new(&broken).unwrap();
        assert!(s.report.trusted() && s.report.flipped > 100 && s.report.hole_count == 1 && s.report.crossing, "{:?}", s.report);
        for p in spread(4000) {
            let (a, b) = (dot(p, p).sqrt() - 10.0, fission_kernel::dist(p, [9.0, 0.0, 0.0]) - 5.0);
            let want = a.min(b);
            // Right about the side wherever the balls' facets don't matter...
            if want.abs() > 0.3 {
                assert_eq!(s.sdf.distance(p).0 < 0.0, want < 0.0, "{p:?}");
            }
            // ...and as deep as the two together are, not as one of them is:
            // the wall between them is gone.
            if want < -0.3 {
                let rim = 4.0f64.hypot(3.0);
                assert!(s.sdf.distance(p).0 <= want + 0.3 && rim == 5.0);
            }
        }
        // In the middle of what was the second ball's buried side.
        assert!(s.sdf.distance([5.0, 0.0, 0.0]).0 < -4.0);
    }

    #[test]
    fn what_cant_be_sorted_out_is_given_a_new_skin() {
        // Two boxes through each other, taken as they are.
        let mut s = slab([0.0; 3], [20.0; 3], 3);
        s.append(&slab([15.0, 5.0, 5.0], [30.0, 15.0, 15.0], 3));
        let report = crate::mend::mend(&s).unwrap().report;
        let s = Sculpt::reskinned(&s.points, &s.triangles, report).unwrap();
        assert!(s.report.reskinned.unwrap() < 0.01, "{:?}", s.report);
        assert!((s.report.volume - 9000.0).abs() < 5.0 && s.report.solids == 1, "{:?}", s.report);
        // The wall between them is gone from the depth as well.
        assert!((s.sdf.distance([17.5, 10.0, 10.0]).0 + 5.6).abs() < 0.1, "{}", s.sdf.distance([17.5, 10.0, 10.0]).0);
        // A strip with a twist has no inside and mustn't upset anything.
        let mut s = Soup::default();
        let n = 40;
        for i in 0..n {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            for side in [-2.0, 2.0] {
                let out = 12.0 + side * (a / 2.0).cos();
                s.points.push([out * a.cos(), out * a.sin(), side * (a / 2.0).sin()]);
            }
        }
        for i in 0..n {
            let (a, b) = (2 * i, 2 * i + 1);
            let (c, d) = if i + 1 < n { (a + 2, b + 2) } else { (1, 0) };
            s.triangles.extend([[a, b, c], [b, d, c]]);
        }
        assert!(Sculpt::new(&s).map_or(true, |s| !s.report.trusted()));
    }
}

#[cfg(test)]
mod timing {
    use super::*;
    use crate::Field;

    #[test]
    #[ignore = "a stopwatch, not a check"]
    fn a_million_triangles() {
        let t = std::time::Instant::now();
        let ball = crate::mend::tests::soup(&Field::sphere([0.0; 3], 50.0), 0.2);
        let mut bumpy = ball.clone();
        for p in &mut bumpy.points {
            let s = 1.0 + 0.01 * ((p[0] * 1.3).sin() * (p[1] * 1.7).cos() + (p[2] * 2.1).sin());
            *p = p.map(|c| c * s);
        }
        eprintln!("{} triangles, made in {:?}", ball.triangles.len(), t.elapsed());
        let t = std::time::Instant::now();
        let m = crate::mend::mend(&bumpy).unwrap();
        eprintln!("mended in {:?}: {}", t.elapsed(), m.report.line());
        let t = std::time::Instant::now();
        let (points, triangles) = m.solid.unwrap().triangles();
        eprintln!("taken out in {:?}", t.elapsed());
        let t = std::time::Instant::now();
        let sdf = Arc::new(SculptSdf::new(&points, &triangles, true).unwrap());
        eprintln!("measured in {:?}", t.elapsed());
        for clean in [true, false] {
            let t = std::time::Instant::now();
            let n = 200_000;
            let mut sum = 0.0;
            for i in 0..n {
                let p = points[i * 7 % points.len()].map(|c| c * (1.0 + 0.0001 * (i % 100) as f64 - 0.005));
                sum += sdf.distance(p).0 + if clean { 0.0 } else { sdf.winding(p) };
            }
            eprintln!("{:?} a point near it (with winding: {}) {sum}", t.elapsed() / n as u32, !clean);
        }
        let t = std::time::Instant::now();
        let hollow = Field::sculpt(sdf).grown(-2.0);
        let (p, _) = crate::mesh::surface(&hollow, 0.5, &|| false).unwrap();
        eprintln!("inside meshed in {:?}: {}", t.elapsed(), p.len());
    }
}
