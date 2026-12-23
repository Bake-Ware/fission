//! Blends in blends, of everything a scene can hold: random trees from fixed
//! seeds, and by name the ones that once came out wrong.
//!
//! What must hold of every tree, whatever its radii:
//!
//! - its mesh is closed, and no corner of it lies off in the open;
//! - [`Field::guard`], by which the mesher passes over space, never claims
//!   more room than there is;
//! - the value changes smoothly from inside to outside, wherever the ball
//!   that rounds an edge fits. Where it doesn't (a wall, a gap or a lens
//!   thinner than the ball) there is no fillet to make and the surface has a
//!   step. How many trees may have one is counted, so more would show.
//!
//! `cargo test --release -p fission-field --test blends`

use std::collections::HashMap;

use fission_field::{mesh::surface, Field};
use fission_kernel::{dist, BooleanOp, BooleanOp::*, Isometry, Shape, Vec3};

const CELL: f64 = 1.0;

/// A small random number generator, so that a seed always is the same tree.
struct Random(u64);

impl Random {
    fn new(seed: u64) -> Random {
        Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03)
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn within(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn pick(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn point(&mut self, r: f64) -> Vec3 {
        std::array::from_fn(|_| self.within(-r, r))
    }
}

/// What a tree is made of.
#[derive(Clone, Copy)]
struct Family {
    /// How many blends deep.
    deep: usize,
    /// The largest radius. Parts are 4 mm across and up, so with 1.2 the
    /// ball fits in every one, and with 9 in hardly any.
    radius: f64,
    /// Round parts only, not boxes with sharp edges too.
    round: bool,
    /// Parts and blends also moved, mirrored, patterned, shelled, grown,
    /// shrunk and swollen.
    changed: bool,
}

impl Family {
    fn part(&self, r: &mut Random) -> Field {
        let at = r.point(8.0);
        match r.pick(if self.round { 3 } else { 5 }) {
            0 => ellipsoid(at, std::array::from_fn(|_| r.within(4.0, 13.0))),
            1 => Field::sphere(at, r.within(4.0, 10.0)),
            2 => {
                let along = r.point(12.0);
                Field::capsule(at, std::array::from_fn(|k| at[k] + along[k]), r.within(2.0, 6.0), r.within(2.0, 6.0))
            }
            n => Field::cuboid(at, std::array::from_fn(|_| r.within(6.0, 22.0)), if n == 3 { 0.0 } else { r.within(0.5, 2.5) }),
        }
    }

    fn tree(&self, r: &mut Random, deep: usize) -> Field {
        if deep == 0 {
            return self.part(r);
        }
        let op = [Union, Subtract, Intersect][r.pick(3)];
        let count = if r.pick(4) == 0 { 3 } else { 2 };
        // Of two one inside the other, either can be the larger.
        let radius = [0.8f64, 1.2, 2.5, 3.5, 3.5, 5.0, 9.0][r.pick(7)].min(self.radius);
        let parts = (0..count)
            .map(|i| {
                let deep = if i == 0 || r.pick(2) == 0 { deep - 1 } else { 0 };
                self.node(r, deep)
            })
            .collect();
        Field::blended(parts, op, radius)
    }

    fn node(&self, r: &mut Random, deep: usize) -> Field {
        let kind = r.pick(14);
        if !self.changed || deep == 0 && kind > 1 || kind > 7 {
            return self.tree(r, deep);
        }
        match kind {
            0 | 1 => {
                let (axis, degrees, by) = (r.point(1.0), r.within(0.0, 180.0), r.point(5.0));
                self.tree(r, deep).placed(&Isometry::rotation([0.0; 3], axis, degrees).unwrap().then(&Isometry::shift(by)))
            }
            2 => {
                let normal = r.point(1.0);
                self.tree(r, deep).mirrored([1.0, 0.0, 2.0], normal)
            }
            3 => {
                let (radius, step) = ([0.0, 1.5, 4.0][r.pick(3)], r.point(9.0));
                let one = self.tree(r, deep).shared();
                Field::blended((0..3).map(|i| one.translated(step.map(|x| x * i as f64))).collect(), Union, radius)
            }
            4 => {
                let wall = r.within(1.2, 2.5);
                self.tree(r, deep).shell(wall, &[])
            }
            5 | 6 => {
                let by = if r.pick(3) == 0 { r.within(-1.5, 0.0) } else { r.within(0.0, 2.5) };
                self.tree(r, deep).grown(by)
            }
            _ => {
                let (by, reach) = (r.within(0.5, 2.0), r.within(5.0, 12.0));
                let solid = self.tree(r, deep);
                solid.swollen(&Field::sphere(r.point(10.0), 4.0), by, reach)
            }
        }
    }
}

/// What came of a tree.
#[derive(Debug, Default)]
struct Verdict {
    triangles: usize,
    /// Edges not gone along as often one way as the other.
    open: usize,
    /// Pieces of a few cells at most, where there is nothing and no step
    /// that could make one.
    stray: usize,
    /// How far a corner is off the surface at least, at most.
    astray: f64,
    /// By how much a guard was more than the distance to the nearest corner.
    long: f64,
    /// Places looked at where the value jumps from inside to outside, and
    /// the largest such jump.
    steps: usize,
    step: f64,
}

fn check(f: &Field, r: &mut Random) -> Verdict {
    let (points, triangles) = surface(f, CELL, &|| false).unwrap();
    let mut v = Verdict { triangles: triangles.len(), ..Default::default() };
    if triangles.is_empty() {
        return v;
    }
    let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
    let mut up: Vec<u32> = (0..points.len() as u32).collect();
    fn root(up: &mut [u32], mut i: u32) -> u32 {
        while up[i as usize] != i {
            up[i as usize] = up[up[i as usize] as usize];
            i = up[i as usize];
        }
        i
    }
    for t in &triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            let (a, b) = (root(&mut up, a), root(&mut up, b));
            up[a as usize] = b;
        }
    }
    v.open = edges.values().filter(|n| **n != 0).count();
    let mut pieces: HashMap<u32, (f64, Vec3, f64, bool)> = HashMap::new();
    for t in &triangles {
        let [a, b, c] = t.map(|i| points[i as usize]);
        let six = a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
        let (volume, middle, count, stepped) = pieces.entry(root(&mut up, t[0])).or_default();
        *volume += six / 6.0;
        *middle = std::array::from_fn(|k| middle[k] + a[k] + b[k] + c[k]);
        *count += 3.0;
        *stepped |= f.eval(a).abs() > 0.5 * CELL;
    }
    v.stray = pieces.values().filter(|(volume, middle, count, stepped)| !stepped && volume.abs() < 4.0 * CELL.powi(3) && (f.eval(middle.map(|x| x / count)) < 0.0) != (*volume > 0.0)).count();
    v.astray = points.iter().map(|p| f.guard(*p).abs()).fold(0.0, f64::max);
    for _ in 0..3000 {
        let corner = points[r.pick(points.len())];
        let p: Vec3 = std::array::from_fn(|k| corner[k] + r.within(-5.0, 5.0));
        // A flat of a triangle is a bit nearer than its corners.
        v.long = v.long.max(f.guard(p).abs() - dist(p, corner) - 0.35 * CELL);
        let way = r.point(1.0);
        let far = 0.2 / dist(way, [0.0; 3]);
        let step = step_between(f, p, std::array::from_fn(|k| p[k] + way[k] * far));
        if step > 0.02 {
            v.steps += 1;
            v.step = v.step.max(step);
        }
    }
    v
}

/// How far the value jumps where it changes sign between `a` and `b` (0: it
/// doesn't).
fn step_between(f: &Field, mut a: Vec3, mut b: Vec3) -> f64 {
    let (mut x, mut y) = (f.eval(a), f.eval(b));
    if (x < 0.0) == (y < 0.0) {
        return 0.0;
    }
    for _ in 0..12 {
        let middle: Vec3 = std::array::from_fn(|k| (a[k] + b[k]) / 2.0);
        let z = f.eval(middle);
        if (z < 0.0) == (x < 0.0) {
            (a, x) = (middle, z);
        } else {
            (b, y) = (middle, z);
        }
    }
    (x - y).abs()
}

/// Every tree of a family from `seeds`, held to what must hold; the number
/// of trees that are something, and of those with steps.
fn hold(family: Family, seeds: std::ops::Range<u64>) -> (usize, usize) {
    let next = std::sync::atomic::AtomicU64::new(seeds.start);
    let all: Vec<(u64, Verdict)> = std::thread::scope(|s| {
        let workers: Vec<_> = (0..4)
            .map(|_| {
                s.spawn(|| {
                    let mut out = Vec::new();
                    loop {
                        let seed = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if seed >= seeds.end {
                            return out;
                        }
                        let mut r = Random::new(seed);
                        let f = family.tree(&mut r, family.deep);
                        out.push((seed, check(&f, &mut r)));
                    }
                })
            })
            .collect();
        workers.into_iter().flat_map(|w| w.join().unwrap()).collect()
    });
    for (seed, v) in &all {
        assert!(v.open == 0, "seed {seed} is open: {v:?}");
        assert!(v.astray < 2.0 * CELL, "seed {seed} has corners off its surface: {v:?}");
        assert!(v.long <= 0.0, "seed {seed} promises too much room: {v:?}");
        assert!(v.stray == 0 || v.steps > 0, "seed {seed} has stray pieces: {v:?}");
    }
    (all.iter().filter(|x| x.1.triangles > 0).count(), all.iter().filter(|x| x.1.steps > 0).count())
}

/// (trees that are something, those with steps), for a message that shows both.
fn count(deep: usize, radius: f64, round: bool, changed: bool, trees: u64) -> (usize, usize) {
    hold(Family { deep, radius, round, changed }, 0..trees)
}

#[test]
fn round_parts_the_ball_fits_in_blend_without_steps() {
    // The few with steps have parts that meet in a lens or leave a wall
    // thinner than the ball.
    let (some, steps) = count(1, 1.2, true, false, 200);
    assert!(some > 150 && steps <= 2, "{steps} of {some}");
    let (some, steps) = count(2, 1.2, true, false, 200);
    assert!(some > 120 && steps <= 2, "{steps} of {some}");
    let (some, steps) = count(3, 1.2, true, false, 100);
    assert!(some > 60 && steps <= 3, "{steps} of {some}");
}

#[test]
fn blends_of_anything_close() {
    let (some, steps) = count(1, 9.0, false, false, 200);
    assert!(some > 120 && steps <= 16, "{steps} of {some}");
    let (some, steps) = count(2, 1.2, false, true, 120);
    assert!(some > 80 && steps <= 9, "{steps} of {some}");
}

#[test]
fn blends_wider_than_what_they_blend_close() {
    let (some, steps) = count(2, 3.5, false, true, 80);
    assert!(some > 45 && steps <= 16, "{steps} of {some}");
    let (some, steps) = count(2, 9.0, false, true, 60);
    assert!(some > 30 && steps <= 8, "{steps} of {some}");
}

#[test]
fn blends_three_deep_close() {
    let (some, steps) = count(3, 1.2, false, true, 24);
    assert!(some > 12 && steps <= 3, "{steps} of {some}");
    for radius in [3.5, 9.0] {
        let (some, steps) = count(3, radius, false, true, 6);
        assert!(some > 2 && steps <= 2, "{steps} of {some}");
    }
}

/// The ear of a design that wouldn't mesh: a blended cut from a blended
/// intersection, blended onto a head.
fn ear() -> Field {
    let whole = Field::blended(vec![ellipsoid([8.0, 0.0, 0.0], [18.0, 8.0, 25.0]), ellipsoid([-8.0, 0.0, 0.0], [18.0, 8.0, 25.0])], Intersect, 2.5);
    let cut = Field::blended(vec![whole, ellipsoid([0.0, -8.0, 3.0], [5.5, 4.5, 15.0])], Subtract, 1.2);
    cut.rotated([0.0; 3], [0.0, 1.0, 0.0], 20.0).translated([18.0, 0.0, 99.0])
}

#[test]
fn outside_a_blend_the_value_is_the_distance_to_it() {
    // Another blend's ball rests out there. It used to be the distance to
    // the sharp solid, up to 3.6 mm short, and dropped to that at once.
    let ear = ear();
    let (points, _) = surface(&ear, 0.25, &|| false).unwrap();
    let mut r = Random::new(1);
    let mut looked = 0;
    for _ in 0..4000 {
        let p: Vec3 = {
            let near = points[r.pick(points.len())];
            std::array::from_fn(|k| near[k] + r.within(-6.0, 6.0))
        };
        let value = ear.eval(p);
        // Nearer by, how far apart the corners are shows.
        if !(1.0..10.0).contains(&value) {
            continue;
        }
        looked += 1;
        let off = points.iter().map(|q| dist(p, *q)).fold(f64::INFINITY, f64::min);
        assert!((value - off).abs() < 0.05f64.max(0.03 * value), "{value} is {off} at {p:?}");
    }
    assert!(looked > 200, "{looked}");
}

#[test]
fn a_blend_over_a_blended_cut_closes() {
    let head = ellipsoid([0.0, 0.0, 84.0], [31.0, 22.0, 24.5]);
    let both = Field::blended(vec![head, ear()], Union, 3.5);
    let v = check(&both, &mut Random::new(1));
    assert!(v.open == 0 && v.stray == 0 && v.steps == 0 && v.long <= 0.0, "{v:?}");
}

fn ellipsoid(center: Vec3, radii: Vec3) -> Field {
    Field::shape(&Shape::Ellipsoid { center, radii }).unwrap()
}

/// One of the shortest trees among those that came out open.
#[track_caller]
fn closes(op: BooleanOp, radius: f64, parts: Vec<Field>) {
    let v = check(&Field::blended(parts, op, radius), &mut Random::new(1));
    assert!(v.triangles > 0 && v.open == 0 && v.long <= 0.0 && v.astray < 2.0 * CELL, "{v:?}");
}

#[test]
fn a_block_cut_by_a_ball_with_a_blend_wider_than_the_ball_closes() {
    closes(Subtract, 9.0, vec![Field::cuboid([6.7, 5.8, 6.4], [20.6, 14.5, 16.6], 0.8), Field::sphere([-2.6, 2.6, 3.6], 5.1)]);
}

#[test]
fn a_blended_cut_from_a_blended_cut_closes() {
    let cut = Field::blended(vec![Field::sphere([-5.9, -1.3, -1.3], 8.1), Field::cuboid([2.2, -7.2, -4.5], [19.3, 15.4, 7.3], 0.0)], Subtract, 3.5);
    closes(Subtract, 2.5, vec![cut, Field::capsule([-7.1, -5.1, -0.3], [-5.0, -5.5, -7.8], 5.3, 4.9)]);
}

#[test]
fn a_union_over_a_cut_with_a_wider_blend_closes() {
    let cut = Field::blended(vec![Field::cuboid([-3.0, 5.7, -0.3], [21.7, 20.7, 21.3], 0.6), ellipsoid([-6.1, 0.5, -1.9], [8.7, 8.4, 8.7])], Subtract, 3.5);
    closes(Union, 1.2, vec![cut, Field::cuboid([5.2, 0.4, 2.7], [6.5, 15.1, 12.8], 2.3)]);
}

#[test]
fn a_cut_from_a_union_with_blends_wider_than_both_closes() {
    let both = Field::blended(vec![Field::sphere([3.8, -1.2, 6.9], 7.7), Field::capsule([3.9, 1.6, -4.9], [14.6, -2.1, -9.9], 3.7, 3.9)], Union, 9.0);
    closes(Subtract, 9.0, vec![both, ellipsoid([-0.2, -7.9, 1.3], [11.9, 8.1, 4.6])]);
}

#[test]
fn a_union_over_a_shrunk_cut_closes() {
    let cut = Field::blended(vec![Field::cuboid([0.0, -5.6, -6.0], [16.3, 19.4, 14.7], 1.3), Field::cuboid([-5.7, 6.4, 7.3], [21.9, 12.1, 19.8], 0.0)], Subtract, 9.0);
    closes(Union, 9.0, vec![cut.grown(-1.1), Field::capsule([-2.9, -3.2, 0.3], [3.0, -10.9, -7.0], 5.6, 5.8)]);
}

#[test]
fn a_union_fills_nothing_in_outside_the_box_round_it() {
    // The ball is wider than the lens and fits by it only from outside,
    // where the search for it once gave up: the fill ran out of the grid.
    let lens = Field::blended(vec![ellipsoid([-1.3, -2.8, -4.6], [11.3, 4.3, 6.5]), ellipsoid([-5.3, 2.2, 0.5], [4.5, 12.9, 7.8])], Intersect, 1.2);
    let both = Field::blended(vec![lens, ellipsoid([-4.5, -6.9, -3.3], [7.3, 11.8, 5.3])], Union, 9.0);
    let (lo, hi) = both.bounds().unwrap();
    let mut r = Random::new(1);
    for _ in 0..4000 {
        let p: Vec3 = std::array::from_fn(|k| r.within(lo[k] - 6.0, hi[k] + 6.0));
        let off = dist(p, std::array::from_fn(|k| p[k].clamp(lo[k], hi[k])));
        let (value, looked) = (both.eval(p), both.look(p).0);
        assert!(off == 0.0 || value >= off - 1e-5, "{value}, {off} off the box, at {p:?}");
        assert!((value - looked).abs() < 1e-9, "{value} and {looked} at {p:?}");
    }
    let v = check(&both, &mut r);
    assert!(v.triangles > 0 && v.open == 0, "{v:?}");
}
