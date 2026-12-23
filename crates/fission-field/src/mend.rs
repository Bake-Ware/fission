//! A mesh from a file, looked over and made into a closed solid.
//!
//! Sculpts are drawn for the eye, so their meshes have holes, faces turned
//! the wrong way and shells pushed through each other. Here corners are
//! joined, faces are turned to agree with their neighbours, each piece is
//! faced outward (or inward, round a cavity), holes are closed with a patch,
//! and what crosses is joined by winding number. What was sound stays as it
//! was, triangle for triangle.
//!
//! A patch over a small hole, or over a flat cut such as a figure's open
//! base, is a safe guess. Over half a missing head it is not: then the mesh
//! is called too open, and nothing is built on it unless asked for.

use fission_kernel::{MeshHole, MeshReport, Soup, Vec3};

use crate::hash::IntMap;
use crate::meshbool::{fill_outlines, MeshSolid};
use crate::sculpt::angle;
use crate::vector::{add_scaled, cross, dot, sub, unit};

/// A patch taking more than this of a piece's surface is a guess at its shape.
const OPEN_SHARE: f64 = 0.45;
/// The same for patches whose rims don't lie flat.
const ROUGH_SHARE: f64 = 0.05;
/// Open pieces with less than this of the whole surface are left out.
const SCRAP_SHARE: f64 = 0.01;
/// A rim is flat if it keeps this close to a plane, over its width.
const FLAT: f64 = 0.05;
/// Patches over rims with up to this many corners are made as small as can be.
const SMALL_RIM: usize = 40;

/// A mesh looked over, and mended as far as it can be.
pub struct Mended {
    pub report: MeshReport,
    /// Closed, faced outward, crossing itself nowhere. None if that couldn't
    /// be had: then there is only `points` and `triangles`.
    pub solid: Option<MeshSolid>,
    /// Closed (every hole patched) and turned the right way, but perhaps
    /// still running through itself.
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

/// Whose triangle, and which of its edges.
#[derive(Clone, Copy)]
struct Side(u32);

impl Side {
    fn triangle(self) -> usize {
        self.0 as usize / 3
    }
    fn edge(self) -> usize {
        self.0 as usize % 3
    }
}

/// Every triangle's edges, those between the same two corners together.
struct Edges(Vec<(u64, Side)>);

impl Edges {
    fn new(triangles: &[[u32; 3]]) -> Edges {
        let mut all: Vec<(u64, Side)> = Vec::with_capacity(3 * triangles.len());
        for (t, c) in triangles.iter().enumerate() {
            for i in 0..3 {
                let (a, b) = (c[i], c[(i + 1) % 3]);
                all.push(((a.min(b) as u64) << 32 | a.max(b) as u64, Side(3 * t as u32 + i as u32)));
            }
        }
        all.sort_unstable_by_key(|(e, s)| (*e, s.0));
        Edges(all)
    }

    fn iter(&self) -> impl Iterator<Item = &[(u64, Side)]> {
        self.0.chunk_by(|a, b| a.0 == b.0)
    }

    /// Edges only one triangle has.
    fn lone(&self) -> usize {
        self.iter().filter(|e| e.len() == 1).count()
    }
}

/// Groups of triangles, and whether each is turned against its group's first.
struct Groups {
    parent: Vec<u32>,
    turned: Vec<bool>,
}

impl Groups {
    fn new(n: usize) -> Groups {
        Groups { parent: (0..n as u32).collect(), turned: vec![false; n] }
    }

    fn root(&mut self, i: usize) -> (usize, bool) {
        let (mut at, mut turned) = (i, false);
        while self.parent[at] as usize != at {
            turned ^= self.turned[at];
            at = self.parent[at] as usize;
        }
        // Point everything on the way straight at it.
        let (root, mut here, mut left) = (at, i, turned);
        while self.parent[here] as usize != root && here != root {
            let next = self.parent[here] as usize;
            let own = std::mem::replace(&mut self.turned[here], left);
            self.parent[here] = root as u32;
            left ^= own;
            here = next;
        }
        (root, turned)
    }

    /// Put two together, `against` each other or not. False if they were
    /// together already the other way round.
    fn join(&mut self, a: usize, b: usize, against: bool) -> bool {
        let ((ra, ta), (rb, tb)) = (self.root(a), self.root(b));
        if ra == rb {
            return ta ^ tb == against;
        }
        let (low, high) = (ra.min(rb), ra.max(rb));
        self.parent[high] = low as u32;
        self.turned[high] = ta ^ tb ^ against;
        true
    }
}

/// One corner for all those in the same place, or within `reach`.
fn weld(points: &[Vec3], reach: f64) -> (Vec<Vec3>, Vec<u32>) {
    let mut kept: Vec<Vec3> = Vec::with_capacity(points.len());
    if reach <= 0.0 {
        let mut at: IntMap<[u64; 3], u32> = IntMap::with_capacity_and_hasher(points.len(), Default::default());
        let to = points.iter().map(|p| {
            *at.entry(p.map(|c| (c + 0.0).to_bits())).or_insert_with(|| {
                kept.push(*p);
                kept.len() as u32 - 1
            })
        });
        let to = to.collect();
        return (kept, to);
    }
    // Boxes twice as wide, so a near one is in this box or next to it.
    let mut at: IntMap<[i64; 3], Vec<u32>> = IntMap::with_capacity_and_hasher(points.len(), Default::default());
    let side = 4.0 * reach;
    let to = points.iter().map(|p| {
        let (lo, hi) = (p.map(|c| ((c - reach) / side).floor() as i64), p.map(|c| ((c + reach) / side).floor() as i64));
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    let near = at.get(&[x, y, z]).into_iter().flatten().find(|&&i| fission_kernel::dist(kept[i as usize], *p) <= reach);
                    if let Some(&i) = near {
                        return i;
                    }
                }
            }
        }
        kept.push(*p);
        at.entry(p.map(|c| (c / side).floor() as i64)).or_default().push(kept.len() as u32 - 1);
        kept.len() as u32 - 1
    });
    let to = to.collect();
    (kept, to)
}

/// The triangles over welded corners, without those that enclose nothing:
/// with two corners in one place, or there twice.
fn sound(triangles: &[[u32; 3]], to: &[u32]) -> (Vec<[u32; 3]>, usize) {
    let mut out: Vec<[u32; 3]> = triangles.iter().map(|t| t.map(|i| to[i as usize])).filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();
    // By their corners in order: twins lie together.
    let key = |t: &[u32; 3]| {
        let mut k = *t;
        k.sort_unstable();
        k
    };
    let mut order: Vec<([u32; 3], u32)> = out.iter().enumerate().map(|(i, t)| (key(t), i as u32)).collect();
    order.sort_unstable();
    let mut drop = vec![false; out.len()];
    let mut twins = false;
    let ways = |t: &[u32; 3]| (0..3).any(|k| [t[k], t[(k + 1) % 3], t[(k + 2) % 3]] == key(t));
    let mut facing = 0;
    for same in order.chunk_by(|a, b| a.0 == b.0).filter(|s| s.len() > 1) {
        twins = true;
        let (forward, back): (Vec<u32>, Vec<u32>) = same.iter().map(|s| s.1).partition(|&i| ways(&out[i as usize]));
        facing += forward.len().min(back.len());
        // As many as are left when those back to back cancel, but one at most.
        let (more, fewer) = if forward.len() >= back.len() { (forward, back) } else { (back, forward) };
        let keep = (more.len() > fewer.len()) as usize;
        more.iter().skip(keep).chain(&fewer).for_each(|&i| drop[i as usize] = true);
    }
    // A mesh with every face there twice, once each way, shows both its
    // sides: it isn't nothing, so one of each is kept.
    if 2 * facing > out.len() / 2 {
        drop.fill(false);
        for same in order.chunk_by(|a, b| a.0 == b.0) {
            same[1..].iter().for_each(|s| drop[s.1 as usize] = true);
        }
    }
    if twins {
        let mut i = 0;
        out.retain(|_| {
            i += 1;
            !drop[i - 1]
        });
    }
    let useless = triangles.len() - out.len();
    (out, useless)
}

/// Which triangles go together round an edge more than two share: each with
/// the next one round that has the same material between them. The rest are
/// left on their own.
fn pair_round(points: &[Vec3], triangles: &[[u32; 3]], on: &[(u64, Side)]) -> (Vec<(usize, usize)>, Vec<Side>) {
    let (a, b) = ((on[0].0 >> 32) as usize, on[0].0 as u32 as usize);
    let from = points[a];
    let along = sub(points[b], from);
    let len2 = dot(along, along);
    let out = |s: &Side| {
        let v = sub(points[triangles[s.triangle()][(s.edge() + 2) % 3] as usize], from);
        add_scaled(v, along, -dot(v, along) / len2)
    };
    let zero = out(&on[0].1);
    let side = cross(along, zero);
    let angle = |s: &Side| (dot(out(s), side) / len2.sqrt()).atan2(dot(out(s), zero));
    let up = |s: &Side| triangles[s.triangle()][s.edge()] as usize == a;
    let mut backs: Vec<(Side, f64)> = on.iter().filter(|(_, s)| !up(s)).map(|(_, s)| (*s, angle(s))).collect();
    let (mut pairs, mut alone) = (Vec::new(), Vec::new());
    for (_, s) in on.iter().filter(|(_, s)| up(s)) {
        let here = angle(s);
        // A triangle running low to high has its material just behind it.
        let turn = |to: f64| match (here - to).rem_euclid(std::f64::consts::TAU) {
            d if d < 1e-9 => d + std::f64::consts::TAU,
            d => d,
        };
        match (0..backs.len()).min_by(|&i, &j| turn(backs[i].1).total_cmp(&turn(backs[j].1))) {
            Some(i) => pairs.push((s.triangle(), backs.swap_remove(i).0.triangle())),
            None => alone.push(*s),
        }
    }
    alone.extend(backs.into_iter().map(|(s, _)| s));
    (pairs, alone)
}

/// The rims of a piece's holes: each a loop of corners, in the order its
/// triangles run along it.
fn loops(sides: &[(u32, u32)]) -> Vec<Vec<u32>> {
    let mut from: IntMap<u32, Vec<u32>> = IntMap::default();
    sides.iter().for_each(|&(a, b)| from.entry(a).or_default().push(b));
    let mut out = Vec::new();
    for &(start, _) in sides {
        let mut path: Vec<u32> = vec![start];
        let mut at: IntMap<u32, usize> = IntMap::default();
        at.insert(start, 0);
        while let Some(next) = from.get_mut(path.last().unwrap()).and_then(Vec::pop) {
            match at.get(&next) {
                // Back where it was: what lies between is a loop of its own.
                Some(&i) => {
                    let ring: Vec<u32> = path.drain(i + 1..).collect();
                    ring.iter().for_each(|c| {
                        at.remove(c);
                    });
                    out.push(std::iter::once(next).chain(ring).collect());
                }
                None => {
                    at.insert(next, path.len());
                    path.push(next);
                }
            }
        }
    }
    out.retain(|l: &Vec<u32>| l.len() > 1);
    out
}

/// Twice the area a loop goes round, as a vector square to it.
fn turning(ring: &[Vec3]) -> Vec3 {
    let o = ring[0];
    ring.windows(2).fold([0.0; 3], |sum, w| add_scaled(sum, cross(sub(w[0], o), sub(w[1], o)), 1.0))
}

fn area(p: [Vec3; 3]) -> f64 {
    let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
    dot(n, n).sqrt() / 2.0
}

/// Triangles closing a rim, running against it, and what the hole is like.
fn patch(points: &[Vec3], rim: &[u32]) -> (Vec<[u32; 3]>, MeshHole) {
    let rim: Vec<u32> = rim.iter().rev().copied().collect();
    let ring: Vec<Vec3> = rim.iter().map(|&i| points[i as usize]).collect();
    let n = ring.len();
    let middle: Vec3 = std::array::from_fn(|k| ring.iter().map(|p| p[k]).sum::<f64>() / n as f64);
    // The longest way across, near enough: the furthest from the furthest.
    let furthest = |from: Vec3| ring.iter().copied().max_by(|a, b| fission_kernel::dist(*a, from).total_cmp(&fission_kernel::dist(*b, from))).unwrap();
    let far = furthest(middle);
    let width = fission_kernel::dist(far, furthest(far));
    let normal = unit(turning(&ring));
    let off = normal.map_or(f64::INFINITY, |n| ring.iter().map(|p| dot(sub(*p, middle), n).abs()).fold(0.0, f64::max));
    let flat = off <= FLAT * width;
    let made = if n < 3 {
        Vec::new()
    } else if n == 3 {
        vec![[0, 1, 2]]
    } else if n <= SMALL_RIM && off > 1e-3 * width {
        smallest(&ring)
    } else {
        flattened(&ring, middle, normal).unwrap_or_else(|| smallest_fan(&ring))
    };
    let triangles: Vec<[u32; 3]> = made.iter().map(|t| t.map(|i| rim[i as usize])).collect();
    let (mut whole, mut at) = (0.0, [0.0; 3]);
    for p in triangles.iter().map(|t| t.map(|i| points[i as usize])) {
        let a = area(p);
        whole += a;
        p.iter().for_each(|q| at = add_scaled(at, *q, a / 3.0));
    }
    let at = if whole > 0.0 { at.map(|c| c / whole) } else { middle };
    (triangles, MeshHole { at, width, area: whole, flat })
}

/// Filled in the plane it lies in, or nearest to.
fn flattened(ring: &[Vec3], middle: Vec3, normal: Option<Vec3>) -> Option<Vec<[u32; 3]>> {
    let n = normal?;
    let x = unit(cross(n, if n[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] }))?;
    let y = cross(n, x);
    let seen: Vec<[f64; 2]> = ring.iter().map(|p| sub(*p, middle)).map(|p| [dot(p, x), dot(p, y)]).collect();
    let made = fill_outlines(&[seen]);
    (made.len() + 2 == ring.len()).then_some(made)
}

/// The least area that closes a small rim.
#[allow(clippy::needless_range_loop)]
fn smallest(ring: &[Vec3]) -> Vec<[u32; 3]> {
    let n = ring.len();
    let mut best = vec![vec![(0.0, 0usize); n]; n];
    for gap in 2..n {
        for i in 0..n - gap {
            let j = i + gap;
            let by = |k: usize| best[i][k].0 + best[k][j].0 + area([ring[i], ring[k], ring[j]]);
            let k = (i + 1..j).min_by(|&a, &b| by(a).total_cmp(&by(b))).unwrap();
            best[i][j] = (by(k), k);
        }
    }
    let (mut out, mut left) = (Vec::with_capacity(n - 2), vec![(0, n - 1)]);
    while let Some((i, j)) = left.pop() {
        if j > i + 1 {
            let k = best[i][j].1;
            out.push([i as u32, k as u32, j as u32]);
            left.extend([(i, k), (k, j)]);
        }
    }
    out
}

/// A fan from the corner nearest the middle.
fn smallest_fan(ring: &[Vec3]) -> Vec<[u32; 3]> {
    let n = ring.len() as u32;
    (1..n - 1).map(|k| [0, k, k + 1]).collect()
}

/// A connected piece of the mesh.
struct Piece {
    triangles: Vec<u32>,
    patches: Vec<[u32; 3]>,
    holes: Vec<MeshHole>,
    area: f64,
    volume: f64,
    lo: Vec3,
    hi: Vec3,
}

/// Look a mesh over and mend what can be mended.
pub fn mend(soup: &Soup) -> Result<Mended, String> {
    let (lo, hi) = soup.bounds().ok_or("the mesh has no triangles")?;
    let across = fission_kernel::dist(lo, hi);
    let mut report = MeshReport { triangles: soup.triangles.len(), min: lo, max: hi, ..Default::default() };

    let (mut points, to) = weld(&soup.points, 0.0);
    let (mut triangles, mut useless) = sound(&soup.triangles, &to);
    let mut edges = Edges::new(&triangles);
    if edges.lone() > 0 {
        // Corners that ought to meet can be a rounding apart.
        let (near, to) = weld(&points, 1e-5 * across);
        if near.len() < points.len() {
            let (fewer, more) = sound(&triangles, &to);
            let joined = Edges::new(&fewer);
            if joined.lone() < edges.lone() {
                (points, triangles, edges, useless) = (near, fewer, joined, useless + more);
            }
        }
    }
    report.useless = useless;
    if triangles.is_empty() {
        return Err("no triangle in the mesh has an area".into());
    }

    // Turn faces to agree with their neighbours: most of a piece decides.
    let mut groups = Groups::new(triangles.len());
    for e in edges.iter().filter(|e| e.len() == 2) {
        let ((_, s), (_, t)) = (e[0], e[1]);
        let from = |s: Side| triangles[s.triangle()][s.edge()];
        groups.join(s.triangle(), t.triangle(), from(s) == from(t));
    }
    let mut against: IntMap<u32, (usize, usize)> = IntMap::default();
    let roots: Vec<(usize, bool)> = (0..triangles.len()).map(|t| groups.root(t)).collect();
    for (root, turned) in &roots {
        let n = against.entry(*root as u32).or_default();
        if *turned { n.1 += 1 } else { n.0 += 1 }
    }
    let mut flipped = vec![false; triangles.len()];
    for (t, (root, turned)) in roots.iter().enumerate() {
        let (with, not) = against[&(*root as u32)];
        if turned ^ (not > with) {
            flipped[t] = true;
            triangles[t].swap(1, 2);
        }
    }
    if flipped.contains(&true) {
        edges = Edges::new(&triangles);
    }

    // Pieces, and the edges nothing goes on beyond.
    let mut groups = Groups::new(triangles.len());
    let mut open: Vec<Side> = Vec::new();
    for e in edges.iter() {
        match e {
            [(_, s)] => open.push(*s),
            [(_, s), (_, t)] => {
                groups.join(s.triangle(), t.triangle(), false);
                // A strip with a twist in it can't be turned to agree.
                if triangles[s.triangle()][s.edge()] == triangles[t.triangle()][t.edge()] {
                    open.extend([*s, *t]);
                }
            }
            many => {
                let (pairs, alone) = pair_round(&points, &triangles, many);
                pairs.into_iter().for_each(|(s, t)| {
                    groups.join(s, t, false);
                });
                open.extend(alone);
            }
        }
    }
    drop(edges);
    let mut pieces = gather(&points, &triangles, &mut groups, &open);

    // Leave out open scraps that are next to nothing.
    let whole: f64 = pieces.iter().map(|p| p.area).sum();
    let sheet = |p: &Piece| {
        let (all, rough) = p.holes.iter().fold((0.0, 0.0), |(a, r), h| (a + h.area, if h.flat { r } else { r + h.area }));
        !p.holes.is_empty() && (all > OPEN_SHARE * (p.area + all) || rough > ROUGH_SHARE * p.area)
    };
    let scrap = |p: &Piece| p.area < SCRAP_SHARE * whole && sheet(p);
    let scraps: f64 = pieces.iter().filter(|p| scrap(p)).map(|p| p.area).sum();
    if scraps < 5.0 * SCRAP_SHARE * whole {
        report.scraps = pieces.iter().filter(|p| scrap(p)).count();
        pieces.retain(|p| !scrap(p));
    }
    let mut holes: Vec<MeshHole> = pieces.iter().flat_map(|p| p.holes.iter().copied()).collect();
    holes.sort_by(|a, b| b.area.total_cmp(&a.area));
    report.hole_count = holes.len();
    let worst = pieces.iter().filter(|p| sheet(p)).max_by(|a, b| a.area.total_cmp(&b.area));
    if let Some(worst) = worst {
        let hole = worst.holes.iter().max_by(|a, b| a.area.total_cmp(&b.area)).expect("a sheet has a rim");
        let missing: f64 = worst.holes.iter().map(|h| h.area).sum();
        let [x, y, z] = hole.at.map(|c| (c * 10.0).round() / 10.0 + 0.0);
        let loose = pieces.iter().filter(|p| sheet(p)).count();
        report.too_open = Some(if loose > 20 && 2 * loose > pieces.len() {
            format!("its triangles don't join up: it is in {loose} open pieces")
        } else {
            format!("the {} hole is {:.1} mm wide, round ({x}, {y}, {z}), and closing it would mean making up {:.0}% of that piece's surface", if worst.holes.len() > 1 { "largest" } else { "only" }, hole.width, 100.0 * missing / (worst.area + missing))
        });
    }
    holes.truncate(MeshReport::HOLES_KEPT);
    report.holes = holes;

    // Face each piece outward, but one round a hollow in another inward.
    let deep = nesting(&points, &triangles, &pieces);
    let mut kept: Vec<[u32; 3]> = Vec::with_capacity(triangles.len());
    let mut buried = false;
    // A file turned inside out as a whole still means its cavities.
    let inverted = pieces.iter().map(|p| p.volume).sum::<f64>() < 0.0;
    for (piece, deep) in pieces.iter().zip(deep) {
        let inward = (piece.volume < 0.0) != inverted;
        let cavity = inward && deep;
        if cavity {
            report.cavities += 1;
        } else {
            report.pieces += 1;
            buried |= deep;
        }
        let turn = (piece.volume < 0.0) != cavity;
        for &t in &piece.triangles {
            let [a, b, c] = triangles[t as usize];
            kept.push(if turn { [a, c, b] } else { [a, b, c] });
            report.flipped += (flipped[t as usize] != turn) as usize;
        }
        kept.extend(piece.patches.iter().map(|&[a, b, c]| if turn { [a, c, b] } else { [a, b, c] }));
    }
    let triangles = kept;
    report.area = triangles.iter().map(|t| area(t.map(|i| points[i as usize]))).sum();
    report.volume = pieces.iter().map(|p| p.volume.abs()).sum();

    // Join what crosses or lies inside something else.
    let solid = MeshSolid::sorted_out(&points, &triangles, buried);
    if let Ok((solid, crossing)) = &solid {
        // What only touches is no fault to look for in the design.
        report.grazing = Some(0.0).filter(|_| *crossing && !buried).map(|_| deepest_crossing(&points, &triangles)).filter(|deep| *deep <= MeshReport::GRAZE);
        report.crossing = *crossing && report.grazing.is_none();
        report.volume = solid.volume();
    }
    report.solids = report.pieces;
    let solid = solid.ok().map(|s| s.0).filter(|s| s.volume() > 0.0);
    if let Some(solid) = solid.as_ref().filter(|_| report.crossing) {
        report.solids = solid.bodies();
    }
    Ok(Mended { report, solid, points, triangles })
}

/// How far triangles that aren't neighbours reach through each other at most.
fn deepest_crossing(points: &[Vec3], triangles: &[[u32; 3]]) -> f64 {
    let all: Vec<([Vec3; 3], [u32; 3], (Vec3, Vec3))> = triangles
        .iter()
        .map(|t| {
            let c = t.map(|i| points[i as usize]);
            (c, *t, (std::array::from_fn(|k| c[0][k].min(c[1][k]).min(c[2][k])), std::array::from_fn(|k| c[0][k].max(c[1][k]).max(c[2][k]))))
        })
        .collect();
    let through = |i: u32, j: u32| -> f64 {
        let ((a, ta, (la, ha)), (b, tb, (lb, hb))) = (&all[i as usize], &all[j as usize]);
        // Neighbours across an edge meet there and nowhere else.
        if (0..3).any(|k| la[k] > hb[k] || lb[k] > ha[k]) || ta.iter().filter(|v| tb.contains(v)).count() > 1 {
            return 0.0;
        }
        if goes_through(a, b) || goes_through(b, a) { reach_past(a, b).min(reach_past(b, a)) } else { 0.0 }
    };
    // Halve the triangles by where they are until few are left to compare;
    // one across the middle goes in both halves.
    let mut deepest = 0.0f64;
    let mut waiting: Vec<(Vec<u32>, usize)> = vec![((0..all.len() as u32).collect(), 0)];
    while let Some((some, depth)) = waiting.pop() {
        let middle = |i: u32, k: usize| (all[i as usize].2 .0[k] + all[i as usize].2 .1[k]) / 2.0;
        if some.len() > 24 && depth < 60 {
            let wide = |k: usize| {
                let (lo, hi) = some.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &i| (lo.min(middle(i, k)), hi.max(middle(i, k))));
                hi - lo
            };
            let k = (0..3).max_by(|&a, &b| wide(a).total_cmp(&wide(b))).unwrap();
            let at = some.iter().map(|&i| middle(i, k)).sum::<f64>() / some.len() as f64;
            let low: Vec<u32> = some.iter().copied().filter(|&i| all[i as usize].2 .0[k] <= at).collect();
            let high: Vec<u32> = some.iter().copied().filter(|&i| all[i as usize].2 .1[k] >= at).collect();
            if low.len().max(high.len()) < some.len() * 9 / 10 {
                waiting.extend([(low, depth + 1), (high, depth + 1)]);
                continue;
            }
        }
        for (n, &i) in some.iter().enumerate() {
            for &j in &some[n + 1..] {
                deepest = deepest.max(through(i, j));
            }
        }
    }
    deepest
}

/// How far `a`'s corners are off `b`'s plane, on each side of it at most: the
/// lesser of the two.
fn reach_past(a: &[Vec3; 3], b: &[Vec3; 3]) -> f64 {
    let Some(n) = unit(cross(sub(b[1], b[0]), sub(b[2], b[0]))) else { return 0.0 };
    let (lo, hi) = a.iter().map(|p| dot(sub(*p, b[0]), n)).fold((0.0f64, 0.0f64), |(lo, hi), x| (lo.min(x), hi.max(x)));
    hi.min(-lo)
}

/// Whether an edge of `a` goes through the inside of `b`.
fn goes_through(a: &[Vec3; 3], b: &[Vec3; 3]) -> bool {
    let n = cross(sub(b[1], b[0]), sub(b[2], b[0]));
    let off = a.map(|p| dot(sub(p, b[0]), n));
    (0..3).any(|i| {
        let (x, y, p, q) = (off[i], off[(i + 1) % 3], a[i], a[(i + 1) % 3]);
        let at = add_scaled(p, sub(q, p), x / (x - y));
        x * y < 0.0 && (0..3).all(|e| dot(cross(sub(b[(e + 1) % 3], b[e]), sub(at, b[e])), n) > 0.0)
    })
}

/// The pieces, each with its holes patched.
fn gather(points: &[Vec3], triangles: &[[u32; 3]], groups: &mut Groups, open: &[Side]) -> Vec<Piece> {
    let mut of: IntMap<u32, u32> = IntMap::default();
    let mut pieces: Vec<Piece> = Vec::new();
    let mut which = Vec::with_capacity(triangles.len());
    for t in 0..triangles.len() {
        let root = groups.root(t).0 as u32;
        let i = *of.entry(root).or_insert_with(|| {
            pieces.push(Piece { triangles: Vec::new(), patches: Vec::new(), holes: Vec::new(), area: 0.0, volume: 0.0, lo: [f64::INFINITY; 3], hi: [f64::NEG_INFINITY; 3] });
            pieces.len() as u32 - 1
        });
        pieces[i as usize].triangles.push(t as u32);
        which.push(i);
    }
    let mut rims: IntMap<u32, Vec<(u32, u32)>> = IntMap::default();
    for s in open {
        let t = triangles[s.triangle()];
        rims.entry(which[s.triangle()]).or_default().push((t[s.edge()], t[(s.edge() + 1) % 3]));
    }
    for (i, piece) in pieces.iter_mut().enumerate() {
        for rim in rims.get(&(i as u32)).map(|r| loops(r)).unwrap_or_default() {
            let (patch, hole) = patch(points, &rim);
            piece.patches.extend(patch);
            // A slit has nothing to see.
            if hole.area > 1e-6 * hole.width * hole.width {
                piece.holes.push(hole);
            }
        }
        let from = points[triangles[piece.triangles[0] as usize][0] as usize];
        for t in piece.triangles.iter().map(|&t| triangles[t as usize]).chain(piece.patches.iter().copied()) {
            let p = t.map(|i| points[i as usize]);
            for q in &p {
                for k in 0..3 {
                    piece.lo[k] = piece.lo[k].min(q[k]);
                    piece.hi[k] = piece.hi[k].max(q[k]);
                }
            }
            let [a, b, c] = p.map(|q| sub(q, from));
            piece.volume += dot(a, cross(b, c)) / 6.0;
        }
        piece.area = piece.triangles.iter().map(|&t| area(triangles[t as usize].map(|i| points[i as usize]))).sum();
    }
    pieces
}

/// For each piece, whether it lies inside a larger one.
fn nesting(points: &[Vec3], triangles: &[[u32; 3]], pieces: &[Piece]) -> Vec<bool> {
    let inside = |i: usize| {
        let (inner, at) = (&pieces[i], points[triangles[pieces[i].triangles[0] as usize][0] as usize]);
        let around = |p: &Piece| (0..3).all(|k| p.lo[k] <= inner.lo[k] && inner.hi[k] <= p.hi[k]) && p.volume.abs() > inner.volume.abs();
        // Even or odd, so a cavity's own wall counts as leaving the piece.
        let holders = pieces.iter().enumerate().filter(|(j, p)| *j != i && around(p));
        let depth: f64 = holders.map(|(_, p)| p.triangles.iter().map(|&t| triangles[t as usize]).chain(p.patches.iter().copied()).map(|t| angle(t.map(|i| sub(points[i as usize], at)))).sum::<f64>().abs() / (4.0 * std::f64::consts::PI)).map(|w| w.round()).sum();
        depth as i64 % 2 == 1
    };
    let all: Vec<usize> = (0..pieces.len()).collect();
    crate::mesh::par_map(&all, &|| false, |&i| inside(i)).unwrap_or_default()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::Field;

    /// A box from `lo` to `hi`, each face split into `n` x `n` squares.
    pub(crate) fn slab(lo: Vec3, hi: Vec3, n: usize) -> Soup {
        let mut out = Soup::default();
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            for (side, far) in [(lo[axis], false), (hi[axis], true)] {
                let base = out.points.len() as u32;
                for i in 0..=n {
                    for j in 0..=n {
                        let mut p = [side; 3];
                        p[u] = lo[u] + (hi[u] - lo[u]) * i as f64 / n as f64;
                        p[v] = lo[v] + (hi[v] - lo[v]) * j as f64 / n as f64;
                        out.points.push(p);
                    }
                }
                let at = |i: usize, j: usize| base + (i * (n + 1) + j) as u32;
                for i in 0..n {
                    for j in 0..n {
                        let q = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                        let two = [[q[0], q[1], q[2]], [q[0], q[2], q[3]]];
                        out.triangles.extend(two.map(|[a, b, c]| if far { [a, b, c] } else { [a, c, b] }));
                    }
                }
            }
        }
        out
    }

    pub(crate) fn soup(field: &Field, cell: f64) -> Soup {
        let (points, triangles) = crate::mesh::surface(field, cell, &|| false).unwrap();
        Soup { points, triangles }
    }

    fn turned(s: &Soup) -> Soup {
        Soup { points: s.points.clone(), triangles: s.triangles.iter().map(|&[a, b, c]| [a, c, b]).collect() }
    }

    fn close(a: f64, b: f64, within: f64) {
        assert!((a - b).abs() < within, "{a} isn't {b}");
    }

    #[test]
    fn a_clean_mesh_is_left_alone() {
        let ball = soup(&Field::sphere([5.0, 0.0, 0.0], 10.0), 0.7);
        let m = mend(&ball).unwrap();
        assert!(m.report.clean() && m.report.pieces == 1, "{:?}", m.report);
        assert!(m.report.line().ends_with("a clean solid"), "{}", m.report.line());
        let (points, triangles) = m.solid.unwrap().triangles();
        assert_eq!((points.len(), triangles.len()), (ball.points.len(), ball.triangles.len()));
        // The very same corners.
        let mut a: Vec<_> = points.iter().map(|p| p.map(f64::to_bits)).collect();
        let mut b: Vec<_> = ball.points.iter().map(|p| p.map(f64::to_bits)).collect();
        a.sort_unstable();
        b.sort_unstable();
        assert!(a == b);
    }

    #[test]
    fn flipped_faces_and_pieces_inside_out_are_turned() {
        let mut s = slab([0.0; 3], [10.0; 3], 4);
        for t in [3, 50, 51, 100] {
            s.triangles[t].swap(0, 1);
        }
        let m = mend(&s).unwrap();
        assert_eq!((m.report.flipped, m.report.hole_count, m.report.pieces), (4, 0, 1));
        close(m.report.volume, 1000.0, 1e-9);
        // All of it, with a cavity in it that is the right way round for a
        // mesh turned inside out.
        let mut s = turned(&slab([0.0; 3], [10.0; 3], 2));
        s.append(&slab([2.0; 3], [8.0; 3], 2));
        let m = mend(&s).unwrap();
        assert_eq!((m.report.pieces, m.report.cavities, m.report.flipped), (1, 1, 96));
        close(m.report.volume, 784.0, 1e-9);
        // Both facing outward, the inner one is only a second skin.
        let mut s = slab([0.0; 3], [10.0; 3], 2);
        s.append(&slab([2.0; 3], [8.0; 3], 2));
        let m = mend(&s).unwrap();
        assert!(m.report.crossing && m.report.cavities == 0);
        close(m.report.volume, 1000.0, 1e-9);
        // Facing the hollow it is a cavity, and a block loose in that is solid.
        let mut s = slab([0.0; 3], [10.0; 3], 2);
        s.append(&turned(&slab([2.0; 3], [8.0; 3], 2)));
        s.append(&slab([4.0; 3], [6.0; 3], 1));
        let m = mend(&s).unwrap();
        assert_eq!((m.report.pieces, m.report.cavities, m.report.flipped), (2, 1, 0));
        assert!(!m.report.crossing);
        close(m.report.volume, 1000.0 - 216.0 + 8.0, 1e-9);
    }

    #[test]
    fn small_holes_and_flat_cuts_are_closed() {
        // Six triangles round a corner gone from a ball: a hole that isn't flat.
        let mut ball = soup(&Field::sphere([0.0; 3], 10.0), 0.7);
        let whole = mend(&ball).unwrap().report.volume;
        let gone = ball.triangles[200][0];
        ball.triangles.retain(|t| !t.contains(&gone));
        let m = mend(&ball).unwrap();
        assert_eq!(m.report.hole_count, 1);
        assert!(m.report.trusted() && m.report.holes[0].width < 2.5, "{:?}", m.report);
        close(m.report.volume, whole, 0.5);
        // The bottom of a box: flat, a sixth of it.
        let mut open = slab([0.0; 3], [10.0; 3], 5);
        open.triangles.retain(|t| t.iter().any(|&i| open.points[i as usize][2] > 0.0));
        let m = mend(&open).unwrap();
        assert!(m.report.trusted() && m.report.hole_count == 1 && m.report.holes[0].flat, "{:?}", m.report);
        close(m.report.holes[0].area, 100.0, 1e-9);
        close(m.report.volume, 1000.0, 1e-9);
        assert!(m.report.line().contains("1 hole (widest 14.1 mm); can be mended"), "{}", m.report.line());
        // Corners a rounding apart are one.
        let mut apart = slab([0.0; 3], [10.0; 3], 3);
        let n = apart.points.len();
        apart.points.iter_mut().skip(n / 2).for_each(|p| p[0] += 3e-6);
        let m = mend(&apart).unwrap();
        assert_eq!((m.report.hole_count, m.report.pieces), (0, 1));
    }

    #[test]
    fn a_mesh_with_most_of_it_missing_is_not_trusted() {
        // The cap of a ball: what would close it is as much as there is.
        let mut ball = soup(&Field::sphere([0.0; 3], 10.0), 0.7);
        ball.triangles.retain(|t| ball.points[t[0] as usize][0] < -8.0);
        let m = mend(&ball).unwrap();
        let why = m.report.too_open.clone().unwrap();
        assert!(why.contains("hole is 12") && why.contains("round ("), "{why}");
        assert!(m.report.holes[0].at.iter().zip([-8.0, 0.0, 0.0]).all(|(c, at)| (c - at).abs() < 0.6_f64), "{:?}", m.report);
        assert!(m.report.line().contains("not to be trusted as a solid"));
        // Triangles that share nothing at all.
        let mut loose = Soup::default();
        for i in 0..200 {
            let x = i as f64;
            loose.append(&Soup { points: vec![[x, 0.0, 0.0], [x + 0.5, 0.0, 1.0], [x, 1.0, x % 7.0]], triangles: vec![[0, 1, 2]] });
        }
        assert!(mend(&loose).unwrap().report.too_open.unwrap().contains("200 open pieces"));
    }

    #[test]
    fn shells_that_only_touch_are_not_called_crossing() {
        // A micron into each other, as two sheets a hair apart come out of
        // a file; and as far as a fault goes.
        for (into, touches) in [(0.001, true), (0.5, false)] {
            let mut s = slab([0.0; 3], [10.0; 3], 4);
            s.append(&slab([10.0 - into, 3.1, 3.2], [15.0, 7.3, 7.4], 3));
            let m = mend(&s).unwrap();
            assert_eq!((m.report.grazing.is_some(), m.report.crossing), (touches, !touches), "{:?}", m.report);
            assert_eq!(m.report.line().contains("shells that touch (by 0.0010 mm at most)"), touches, "{}", m.report.line());
            assert_eq!(m.report.line().contains("shells that cross"), !touches);
            assert!(!m.report.clean() && m.solid.unwrap().volume() > 1000.0);
        }
    }

    #[test]
    fn shells_that_cross_become_one_solid() {
        let mut s = slab([0.0; 3], [10.0; 3], 4);
        s.append(&slab([5.0, 3.0, 3.0], [15.0, 7.0, 7.0], 3));
        let m = mend(&s).unwrap();
        assert!(m.report.crossing && m.report.pieces == 2 && m.report.solids == 1, "{:?}", m.report);
        close(m.report.volume, 1000.0 + 5.0 * 16.0, 1e-6);
        // Every triangle there twice, once each way, is still a box; a flap
        // of two back to back is nothing.
        let one = slab([0.0; 3], [10.0; 3], 2);
        let mut two = one.clone();
        two.append(&turned(&one));
        close(mend(&two).unwrap().report.volume, 1000.0, 1e-9);
        let mut flap = one.clone();
        flap.append(&Soup { points: vec![[0.0, 0.0, 10.0], [0.0, 5.0, 10.0], [0.0, 0.0, 15.0]], triangles: vec![[0, 1, 2], [0, 2, 1]] });
        let m = mend(&flap).unwrap();
        assert_eq!((m.report.useless, m.report.pieces, m.report.hole_count), (2, 1, 0));
    }
}
