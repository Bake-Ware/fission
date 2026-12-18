//! A field as a triangle mesh, by dual contouring.
//!
//! The field is sampled on a grid of cubic cells. Each cell the surface
//! passes through gets one vertex, put where the surface's tangent planes at
//! the cell's edge crossings meet. So a flat face comes out flat and a sharp
//! edge comes out sharp at any cell size; the cell size only limits how small
//! a feature can be and how finely curves are faceted.
//!
//! Space far from the surface is skipped in whole blocks: no surface passes
//! through a block whose middle is further from any than the block reaches
//! (see [`Field::guard`]).

use std::collections::HashMap;

use fission_kernel::{FaceHint, Mesh, Vec3};

use crate::Field;

/// Cells along the side of a block that is sampled whole.
const LEAF: usize = 4;
const SIDE: usize = LEAF + 1;

/// Faces meeting at more than this angle are separate faces, with an edge between.
const CREASE_DEGREES: f64 = 40.0;

struct Grid {
    origin: Vec3,
    cell: f64,
    /// Cells along each axis.
    n: [usize; 3],
}

impl Grid {
    fn point(&self, at: [usize; 3]) -> Vec3 {
        std::array::from_fn(|k| self.origin[k] + at[k] as f64 * self.cell)
    }

    fn corner_key(&self, at: [usize; 3]) -> u64 {
        at[0] as u64 + (self.n[0] as u64 + 1) * (at[1] as u64 + (self.n[1] as u64 + 1) * at[2] as u64)
    }
}

/// A block of cells with the field's value at every corner.
struct Leaf {
    /// Its first cell.
    at: [usize; 3],
    values: Box<[f64]>,
}

impl Leaf {
    fn value(&self, local: [usize; 3]) -> f64 {
        self.values[local[0] + SIDE * (local[1] + SIDE * local[2])]
    }
}

/// Where the surface crosses a grid edge, and its normal there.
struct Crossing {
    /// The edge's lower corner and its axis.
    at: [usize; 3],
    axis: usize,
    point: Vec3,
    normal: Vec3,
    /// The lower corner is inside the solid.
    leaving: bool,
}

/// Run `f` over `items` on every core, keeping their order.
fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    if threads < 2 || items.len() < 64 {
        return items.iter().map(f).collect();
    }
    let chunk = items.len().div_ceil(threads);
    std::thread::scope(|scope| {
        let f = &f;
        let workers: Vec<_> = items.chunks(chunk).map(|part| scope.spawn(move || part.iter().map(f).collect::<Vec<R>>())).collect();
        workers.into_iter().flat_map(|w| w.join().expect("mesher thread panicked")).collect()
    })
}

/// Mesh `field` with cells `cell` mm across.
pub fn build(field: &Field, cell: f64) -> Mesh {
    let Some((lo, hi)) = field.bounds() else { return Mesh::default() };
    if !(cell > 0.0) || (0..3).any(|k| !(hi[k] - lo[k]).is_finite()) {
        return Mesh::default();
    }
    // Two cells of margin, on a grid that doesn't move when the box does, set
    // off from round numbers so faces at round dimensions fall between corners.
    const SHIFT: [f64; 3] = [0.371, 0.293, 0.433];
    let origin: Vec3 = std::array::from_fn(|k| (((lo[k] / cell).floor() - 2.0) + SHIFT[k] - 1.0) * cell);
    let n: [usize; 3] = std::array::from_fn(|k| ((hi[k] - origin[k]) / cell).ceil() as usize + 2);
    let grid = Grid { origin, cell, n };

    // Blocks the surface might pass through.
    let mut blocks = Vec::new();
    let leaves_along = n.map(|n| n.div_ceil(LEAF));
    let root = leaves_along.iter().max().unwrap().next_power_of_two();
    descend(field, &grid, [0; 3], root, &mut blocks);

    let leaves: Vec<Leaf> = par_map(&blocks, |&at| sample(field, &grid, at)).into_iter().flatten().collect();
    let crossings: Vec<Crossing> = par_map(&leaves, |leaf| leaf_crossings(field, &grid, leaf)).into_iter().flatten().collect();
    let crossing_at: HashMap<u64, u32> =
        crossings.iter().enumerate().map(|(i, c)| (grid.corner_key(c.at) * 3 + c.axis as u64, i as u32)).collect();

    // One vertex per cell the surface passes through.
    let mut positions: Vec<Vec3> = Vec::new();
    let mut sharp: Vec<bool> = Vec::new();
    let mut vertex_at: HashMap<u64, u32> = HashMap::new();
    let mut hits = Vec::with_capacity(12);
    for leaf in &leaves {
        for local in cells() {
            let at: [usize; 3] = std::array::from_fn(|k| leaf.at[k] + local[k]);
            if (0..3).any(|k| at[k] >= n[k]) {
                continue;
            }
            hits.clear();
            for axis in 0..3 {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                for (du, dv) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let mut corner = local;
                    corner[u] += du;
                    corner[v] += dv;
                    let mut far = corner;
                    far[axis] += 1;
                    if (leaf.value(corner) < 0.0) != (leaf.value(far) < 0.0) {
                        let global: [usize; 3] = std::array::from_fn(|k| leaf.at[k] + corner[k]);
                        if let Some(&i) = crossing_at.get(&(grid.corner_key(global) * 3 + axis as u64)) {
                            let c = &crossings[i as usize];
                            hits.push((c.point, c.normal));
                        }
                    }
                }
            }
            if hits.is_empty() {
                continue;
            }
            // An edge between two slanted faces can cross a cell's faces
            // without passing through it; the vertex belongs on the edge all
            // the same, so it may sit up to a cell outside its own.
            let lo = grid.point(at).map(|x| x - cell);
            let hi = lo.map(|x| x + 3.0 * cell);
            let (p, rank) = solve_vertex(&hits, lo, hi);
            vertex_at.insert(grid.corner_key(at), positions.len() as u32);
            positions.push(p);
            sharp.push(rank >= 2);
        }
    }

    // One quad per crossed edge, joining the four cells round it.
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(crossings.len() * 2);
    for c in &crossings {
        let (u, v) = ((c.axis + 1) % 3, (c.axis + 2) % 3);
        if c.at[u] == 0 || c.at[v] == 0 {
            continue;
        }
        // Counter-clockwise seen from the axis's far end.
        let mut quad = [0u32; 4];
        let mut whole = true;
        for (slot, (du, dv)) in [(1, 1), (0, 1), (0, 0), (1, 0)].into_iter().enumerate() {
            let mut cell_at = c.at;
            cell_at[u] -= du;
            cell_at[v] -= dv;
            match vertex_at.get(&grid.corner_key(cell_at)) {
                Some(&i) => quad[slot] = i,
                None => whole = false,
            }
        }
        if !whole {
            continue;
        }
        if !c.leaving {
            quad.reverse();
        }
        // Split along a sharp edge if one runs corner to corner, else the short way.
        let len2 = |a: u32, b: u32| dist2(positions[a as usize], positions[b as usize]);
        let on_edge = |a: u32, b: u32| sharp[a as usize] && sharp[b as usize];
        let first = match (on_edge(quad[0], quad[2]), on_edge(quad[1], quad[3])) {
            (true, false) => true,
            (false, true) => false,
            _ => len2(quad[0], quad[2]) <= len2(quad[1], quad[3]),
        };
        let pair = if first { [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] } else { [[quad[0], quad[1], quad[3]], [quad[1], quad[2], quad[3]]] };
        for t in pair {
            if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                triangles.push(t);
            }
        }
    }
    let (positions, triangles) = weld(positions, triangles, 0.02 * cell);
    finish(&positions, &triangles, cell)
}

/// Merge vertices within `reach` of each other (several cells' vertices can
/// meet at a corner or along a sharp edge), and drop what that flattens:
/// triangles with two corners now the same, and pairs of triangles left back
/// to back on the same three corners.
fn weld(positions: Vec<Vec3>, triangles: Vec<[u32; 3]>, reach: f64) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    // Earlier vertices by the reach-sized box they are in; a near one can be
    // in any box next door.
    let mut boxes: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(positions.len());
    let merged: Vec<u32> = (0..positions.len() as u32)
        .map(|i| {
            let p = positions[i as usize];
            let home = p.map(|x| (x / reach).floor() as i64);
            for near in 0..27 {
                let spot = [home[0] + near % 3 - 1, home[1] + near / 3 % 3 - 1, home[2] + near / 9 - 1];
                let twin = boxes.get(&spot).and_then(|there| there.iter().copied().find(|&j| dist2(positions[j as usize], p) < reach * reach));
                if let Some(j) = twin {
                    return j;
                }
            }
            boxes.entry(home).or_default().push(i);
            i
        })
        .collect();
    let mut seen: HashMap<[u32; 3], Vec<(usize, bool)>> = HashMap::with_capacity(triangles.len());
    let mut kept: Vec<Option<[u32; 3]>> = Vec::with_capacity(triangles.len());
    for t in triangles {
        let t = t.map(|v| merged[v as usize]);
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            continue;
        }
        // The same corners in the same turning order, whichever comes first.
        let low = (0..3).min_by_key(|&i| t[i]).unwrap();
        let turned = [t[low], t[(low + 1) % 3], t[(low + 2) % 3]];
        let forward = turned[1] < turned[2];
        let key = if forward { turned } else { [turned[0], turned[2], turned[1]] };
        let twins = seen.entry(key).or_default();
        match twins.iter().position(|&(_, way)| way != forward) {
            // Back to back with an earlier one: both go.
            Some(at) => {
                let (other, _) = twins.swap_remove(at);
                kept[other] = None;
            }
            None if twins.is_empty() => {
                twins.push((kept.len(), forward));
                kept.push(Some(t));
            }
            // A second copy facing the same way.
            None => {}
        }
    }
    (positions, kept.into_iter().flatten().collect())
}

fn cells() -> impl Iterator<Item = [usize; 3]> {
    (0..LEAF * LEAF * LEAF).map(|i| [i % LEAF, i / LEAF % LEAF, i / (LEAF * LEAF)])
}

/// Collect the leaf blocks under the block at `at` (in leaves), `size` leaves
/// across, that the surface might reach.
fn descend(field: &Field, grid: &Grid, at: [usize; 3], size: usize, out: &mut Vec<[usize; 3]>) {
    if (0..3).any(|k| at[k] * LEAF >= grid.n[k]) {
        return;
    }
    let across = (size * LEAF) as f64 * grid.cell;
    let middle: Vec3 = std::array::from_fn(|k| grid.origin[k] + (at[k] * LEAF) as f64 * grid.cell + across / 2.0);
    let reach = across * 0.5 * 3f64.sqrt();
    if field.guard(middle).abs() > reach * 1.001 {
        return;
    }
    if size == 1 {
        out.push(at.map(|a| a * LEAF));
        return;
    }
    let half = size / 2;
    for i in 0..8 {
        descend(field, grid, std::array::from_fn(|k| at[k] + half * (i >> k & 1)), half, out);
    }
}

/// The field at every corner of a leaf; nothing if the surface misses it.
fn sample(field: &Field, grid: &Grid, at: [usize; 3]) -> Option<Leaf> {
    let mut values = vec![0.0; SIDE * SIDE * SIDE].into_boxed_slice();
    let (mut inside, mut outside) = (false, false);
    for (i, value) in values.iter_mut().enumerate() {
        let local = [i % SIDE, i / SIDE % SIDE, i / (SIDE * SIDE)];
        *value = field.eval(grid.point(std::array::from_fn(|k| at[k] + local[k])));
        if *value < 0.0 { inside = true } else { outside = true }
    }
    (inside && outside).then_some(Leaf { at, values })
}

/// The crossed grid edges that start at this leaf's own corners.
fn leaf_crossings(field: &Field, grid: &Grid, leaf: &Leaf) -> Vec<Crossing> {
    let mut out = Vec::new();
    for local in cells() {
        let f0 = leaf.value(local);
        for axis in 0..3 {
            let mut far = local;
            far[axis] += 1;
            let f1 = leaf.value(far);
            if (f0 < 0.0) == (f1 < 0.0) {
                continue;
            }
            let at: [usize; 3] = std::array::from_fn(|k| leaf.at[k] + local[k]);
            let p0 = grid.point(at);
            let t = root(|t| field.eval(along(p0, axis, t * grid.cell)), f0, f1);
            let point = along(p0, axis, t * grid.cell);
            let h = grid.cell * 1e-3;
            let slope: Vec3 = std::array::from_fn(|k| field.eval(along(point, k, h)) - field.eval(along(point, k, -h)));
            let len = slope.iter().map(|x| x * x).sum::<f64>().sqrt();
            // No slope to speak of: fall back on the edge's own direction.
            let normal = if len > 1e-12 && len.is_finite() {
                slope.map(|x| x / len)
            } else {
                std::array::from_fn(|k| if k == axis { if f0 < 0.0 { 1.0 } else { -1.0 } } else { 0.0 })
            };
            out.push(Crossing { at, axis, point, normal, leaving: f0 < 0.0 });
        }
    }
    out
}

fn along(p: Vec3, axis: usize, by: f64) -> Vec3 {
    let mut q = p;
    q[axis] += by;
    q
}

/// Where `f` crosses zero between 0 (value `f0`) and 1 (value `f1`).
fn root(f: impl Fn(f64) -> f64, f0: f64, f1: f64) -> f64 {
    let (mut a, mut fa, mut b, mut fb) = (0.0, f0, 1.0, f1);
    let inside = f0 < 0.0;
    let straight = |a: f64, fa: f64, b: f64, fb: f64| if fa.is_finite() && fb.is_finite() && fa != fb { (a - fa * (b - a) / (fb - fa)).clamp(a, b) } else { (a + b) / 2.0 };
    for step in 0..6 {
        // Halve first, in case the field bends; then close in along the chord.
        let t = if step < 3 { (a + b) / 2.0 } else { straight(a, fa, b, fb) };
        let ft = f(t);
        if (ft < 0.0) == inside {
            (a, fa) = (t, ft);
        } else {
            (b, fb) = (t, ft);
        }
    }
    straight(a, fa, b, fb)
}

fn dist2(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum()
}

/// The point that best lies on every crossing's tangent plane, kept inside
/// the cell, and how many directions the planes pin it in (1 on a face, 2 on
/// an edge, 3 at a corner).
fn solve_vertex(hits: &[(Vec3, Vec3)], lo: Vec3, hi: Vec3) -> (Vec3, u8) {
    let count = hits.len() as f64;
    let mean: Vec3 = std::array::from_fn(|k| hits.iter().map(|h| h.0[k]).sum::<f64>() / count);
    // Least squares on n·(x - p) = 0, solved about the mean so that
    // directions the planes don't pin stay at the mean.
    let mut ata = [[0.0; 3]; 3];
    let mut atb = [0.0; 3];
    for (p, n) in hits {
        let d: f64 = (0..3).map(|k| n[k] * (p[k] - mean[k])).sum();
        for i in 0..3 {
            atb[i] += n[i] * d;
            for j in 0..3 {
                ata[i][j] += n[i] * n[j];
            }
        }
    }
    let (values, vectors) = eigen_sym3(ata);
    let largest = values.iter().cloned().fold(0.0, f64::max);
    let mut x = mean;
    let mut rank = 0;
    for i in 0..3 {
        if values[i] > 0.05 * largest && values[i] > 1e-12 {
            rank += 1;
            let v: Vec3 = std::array::from_fn(|k| vectors[k][i]);
            let step = (0..3).map(|k| v[k] * atb[k]).sum::<f64>() / values[i];
            for k in 0..3 {
                x[k] += v[k] * step;
            }
        }
    }
    (std::array::from_fn(|k| x[k].clamp(lo[k], hi[k])), rank)
}

/// Eigenvalues and eigenvectors (as columns) of a symmetric matrix, by Jacobi rotations.
fn eigen_sym3(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..16 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off < 1e-26 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut().chain(v.iter_mut()) {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
            let (x, y) = (a[p], a[q]);
            a[p] = std::array::from_fn(|k| c * x[k] - s * y[k]);
            a[q] = std::array::from_fn(|k| s * x[k] + c * y[k]);
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

struct Groups(Vec<u32>);

impl Groups {
    fn find(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            self.0[i as usize] = self.0[self.0[i as usize] as usize];
            i = self.0[i as usize];
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b) as usize] = a.min(b);
        }
    }
}

/// Turn shared-vertex triangles into a display mesh: split into faces where
/// the surface creases, with smooth normals inside each face, the creases as
/// edges, and each face's area, middle and the body's volume.
pub(crate) fn finish(positions: &[Vec3], triangles: &[[u32; 3]], cell: f64) -> Mesh {
    let corner = |t: &[u32; 3], i: usize| positions[t[i] as usize];
    // Twice each triangle's area, along its normal.
    let weights: Vec<Vec3> = triangles
        .iter()
        .map(|t| {
            let (a, b, c) = (corner(t, 0), corner(t, 1), corner(t, 2));
            let (u, v): (Vec3, Vec3) = (std::array::from_fn(|k| b[k] - a[k]), std::array::from_fn(|k| c[k] - a[k]));
            [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
        })
        .collect();
    let length = |v: Vec3| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let cos_crease = CREASE_DEGREES.to_radians().cos();

    // Triangles sharing an edge without a crease are one face.
    let mut by_edge: HashMap<(u32, u32), Vec<u32>> = HashMap::with_capacity(triangles.len() * 3 / 2);
    for (ti, t) in triangles.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(ti as u32);
        }
    }
    // Vertices from several cells can land along one sharp edge, leaving
    // triangles squashed flat on it. A sliver's own normal means nothing, so
    // it neither joins nor splits faces: it goes with whichever face is
    // across its longest side.
    let sides = |t: &[u32; 3]| -> [f64; 3] { std::array::from_fn(|i| dist2(corner(t, i), corner(t, (i + 1) % 3)).sqrt()) };
    let sliver: Vec<bool> = triangles
        .iter()
        .zip(&weights)
        .map(|(t, w)| {
            let longest = sides(t).into_iter().fold(0.0, f64::max);
            longest == 0.0 || length(*w) / longest < 0.05 * cell
        })
        .collect();
    let mut groups = Groups((0..triangles.len() as u32).collect());
    let smooth = |a: u32, b: u32| {
        let (wa, wb) = (weights[a as usize], weights[b as usize]);
        (wa[0] * wb[0] + wa[1] * wb[1] + wa[2] * wb[2]) / (length(wa) * length(wb)) >= cos_crease
    };
    for sharing in by_edge.values() {
        if let [a, b] = sharing[..] {
            if !sliver[a as usize] && !sliver[b as usize] && smooth(a, b) {
                groups.join(a, b);
            }
        }
    }
    // Slivers can sit in a row; keep handing them over until all have a face.
    let mut waiting: Vec<u32> = (0..triangles.len() as u32).filter(|&t| sliver[t as usize]).collect();
    let mut placed = vec![false; triangles.len()];
    loop {
        let mut still = Vec::new();
        let mut moved = Vec::new();
        for &ti in &waiting {
            let t = &triangles[ti as usize];
            let lengths = sides(t);
            let mut order = [0, 1, 2];
            order.sort_by(|&a, &b| lengths[b].total_cmp(&lengths[a]));
            let across = order.iter().find_map(|&i| {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                by_edge[&(a.min(b), a.max(b))].iter().copied().find(|&other| other != ti && (!sliver[other as usize] || placed[other as usize]))
            });
            match across {
                Some(other) => moved.push((ti, other)),
                None => still.push(ti),
            }
        }
        if moved.is_empty() {
            break;
        }
        for (ti, other) in moved {
            groups.join(ti, other);
            placed[ti as usize] = true;
        }
        waiting = still;
    }
    // A few triangles at a corner or along a rim can still stand alone
    // between faces. A patch smaller than a couple of cells isn't a face:
    // it joins the neighbour it shares the most boundary with.
    for _ in 0..2 {
        let mut area: HashMap<u32, f64> = HashMap::new();
        for ti in 0..triangles.len() as u32 {
            *area.entry(groups.find(ti)).or_default() += length(weights[ti as usize]) / 2.0;
        }
        let specks: Vec<u32> = area.iter().filter(|(_, &a)| a < 2.0 * cell * cell).map(|(&g, _)| g).collect();
        if specks.is_empty() {
            break;
        }
        let mut shared: HashMap<(u32, u32), f64> = HashMap::new();
        for (&(a, b), sharing) in &by_edge {
            if let [s, t] = sharing[..] {
                let (gs, gt) = (groups.find(s), groups.find(t));
                if gs != gt {
                    let len = dist2(positions[a as usize], positions[b as usize]).sqrt();
                    *shared.entry((gs, gt)).or_default() += len;
                    *shared.entry((gt, gs)).or_default() += len;
                }
            }
        }
        let mut merges: Vec<(u32, u32)> = specks
            .iter()
            .filter_map(|&g| {
                // The most boundary; ties go to the bigger face, then the lower number.
                let key = |other: u32, len: f64| (len, area[&other], std::cmp::Reverse(other));
                let best = shared.iter().filter(|((from, _), _)| *from == g).map(|((_, to), &len)| key(*to, len)).max_by(|a, b| a.partial_cmp(b).unwrap())?;
                Some((g, best.2 .0))
            })
            .collect();
        merges.sort_unstable();
        for (g, into) in merges {
            groups.join(g, into);
        }
    }

    // Number the faces in triangle order.
    let mut face_of_root: HashMap<u32, u32> = HashMap::new();
    let face_ids: Vec<u32> = (0..triangles.len() as u32)
        .map(|t| {
            let root = groups.find(t);
            let next = face_of_root.len() as u32;
            *face_of_root.entry(root).or_insert(next)
        })
        .collect();
    let faces = face_of_root.len();

    // A vertex is repeated per face it's on, so shading breaks at creases.
    let mut mesh = Mesh::default();
    let mut slot: HashMap<(u32, u32), u32> = HashMap::with_capacity(positions.len());
    let mut normal_sums: Vec<Vec3> = Vec::with_capacity(positions.len());
    for (ti, t) in triangles.iter().enumerate() {
        for &v in t {
            let next = mesh.positions.len() as u32;
            let index = *slot.entry((v, face_ids[ti])).or_insert_with(|| {
                mesh.positions.push(positions[v as usize].map(|x| x as f32));
                normal_sums.push([0.0; 3]);
                next
            });
            for k in 0..3 {
                normal_sums[index as usize][k] += weights[ti][k];
            }
            mesh.indices.push(index);
        }
    }
    mesh.normals = normal_sums
        .iter()
        .map(|&n| {
            let len = length(n);
            if len == 0.0 { [0.0, 0.0, 1.0] } else { n.map(|x| (x / len) as f32) }
        })
        .collect();

    // Per face: area, middle and mean normal. And the volume inside.
    let mut areas = vec![0.0f64; faces];
    let mut middles = vec![[0.0f64; 3]; faces];
    let mut normals = vec![[0.0f64; 3]; faces];
    let mut volume = 0.0;
    for (ti, t) in triangles.iter().enumerate() {
        let face = face_ids[ti] as usize;
        let w = weights[ti];
        let area = length(w) / 2.0;
        let (a, b, c) = (corner(t, 0), corner(t, 1), corner(t, 2));
        areas[face] += area;
        for k in 0..3 {
            middles[face][k] += area * (a[k] + b[k] + c[k]) / 3.0;
            normals[face][k] += w[k];
        }
        volume += (a[0] * w[0] + a[1] * w[1] + a[2] * w[2]) / 6.0;
    }
    mesh.face_hints = (0..faces)
        .map(|f| {
            let len = length(normals[f]);
            FaceHint {
                center: if areas[f] > 0.0 { middles[f].map(|x| x / areas[f]) } else { [0.0; 3] },
                normal: if len > 0.0 { normals[f].map(|x| x / len) } else { [0.0, 0.0, 1.0] },
            }
        })
        .collect();
    mesh.face_areas = areas;
    mesh.volume = volume;
    mesh.face_ids = face_ids;

    // Creases, chained into polylines between each pair of faces.
    let mut between: HashMap<(u32, u32), Vec<(u32, u32)>> = HashMap::new();
    let mut edge_keys: Vec<(&(u32, u32), &Vec<u32>)> = by_edge.iter().filter(|(_, sharing)| sharing.len() == 2).collect();
    edge_keys.sort_unstable_by_key(|(key, _)| **key);
    for (&(a, b), sharing) in edge_keys {
        let (fa, fb) = (mesh.face_ids[sharing[0] as usize], mesh.face_ids[sharing[1] as usize]);
        if fa != fb {
            between.entry((fa.min(fb), fa.max(fb))).or_default().push((a, b));
        }
    }
    let mut pairs: Vec<_> = between.into_iter().collect();
    pairs.sort_unstable_by_key(|(key, _)| *key);
    for (_, segments) in pairs {
        for line in chain(&segments) {
            mesh.edges.push(line.into_iter().map(|v| positions[v as usize].map(|x| x as f32)).collect());
        }
    }
    mesh
}

/// Join loose segments end to end into polylines.
fn chain(segments: &[(u32, u32)]) -> Vec<Vec<u32>> {
    let mut at: HashMap<u32, Vec<usize>> = HashMap::new();
    for (i, &(a, b)) in segments.iter().enumerate() {
        at.entry(a).or_default().push(i);
        at.entry(b).or_default().push(i);
    }
    let mut used = vec![false; segments.len()];
    let mut lines = Vec::new();
    // Start at loose ends and junctions; whatever is left after that is closed loops.
    let mut starts: Vec<u32> = at.iter().filter(|(_, s)| s.len() != 2).map(|(&v, _)| v).collect();
    starts.sort_unstable();
    starts.extend(segments.iter().map(|s| s.0));
    for start in starts {
        loop {
            let Some(&first) = at[&start].iter().find(|&&s| !used[s]) else { break };
            let mut line = vec![start];
            let mut here = start;
            let mut next = Some(first);
            while let Some(s) = next {
                used[s] = true;
                here = if segments[s].0 == here { segments[s].1 } else { segments[s].0 };
                line.push(here);
                // Stop at a junction or a loose end.
                next = if at[&here].len() == 2 { at[&here].iter().copied().find(|&s| !used[s]) } else { None };
            }
            lines.push(line);
        }
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Edge;
    use fission_kernel::{BooleanOp, Plane, Profile};

    /// Every edge is shared by exactly two triangles, facing opposite ways.
    fn assert_closed(mesh: &Mesh) {
        // Vertices repeat per face, so match edges by position.
        let key = |i: u32| mesh.positions[i as usize].map(f32::to_bits);
        let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
        for t in mesh.indices.chunks_exact(3) {
            for i in 0..3 {
                let (a, b) = (key(t[i]), key(t[(i + 1) % 3]));
                if a < b {
                    *edges.entry((a, b)).or_default() += 1;
                } else {
                    *edges.entry((b, a)).or_default() -= 1;
                }
            }
        }
        let open = edges.values().filter(|&&n| n != 0).count();
        assert_eq!(open, 0, "{open} of {} edges aren't matched", edges.len());
    }

    fn extent(mesh: &Mesh) -> ([f32; 3], [f32; 3]) {
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for p in &mesh.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }

    #[test]
    fn eigenvectors_rebuild_the_matrix() {
        let a = [[4.0, 1.0, -2.0], [1.0, 3.0, 0.5], [-2.0, 0.5, 5.0]];
        let (values, v) = eigen_sym3(a);
        for i in 0..3 {
            for j in 0..3 {
                let rebuilt: f64 = (0..3).map(|k| v[i][k] * values[k] * v[j][k]).sum();
                assert!((rebuilt - a[i][j]).abs() < 1e-9, "{rebuilt} vs {}", a[i][j]);
            }
        }
    }

    #[test]
    fn a_block_keeps_its_size_corners_and_six_faces() {
        let block = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [20.0, 10.0]), 5.0).unwrap();
        // A cell size that divides nothing evenly.
        let mesh = build(&block, 0.7);
        assert_closed(&mesh);
        assert!((mesh.volume - 1000.0).abs() < 0.01, "volume {}", mesh.volume);
        let (lo, hi) = extent(&mesh);
        for k in 0..3 {
            assert!(lo[k].abs() < 1e-4 && (hi[k] - [20.0, 10.0, 5.0][k]).abs() < 1e-4, "{lo:?} {hi:?}");
        }
        // The corners are there to the micron, not shaved off.
        let nearest = |p: [f32; 3]| mesh.positions.iter().map(|q| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>()).fold(f32::INFINITY, f32::min).sqrt();
        assert!(nearest([20.0, 10.0, 5.0]) < 1e-3, "corner is {} away", nearest([20.0, 10.0, 5.0]));
        assert!(nearest([0.0, 0.0, 0.0]) < 1e-3);
        assert_eq!(mesh.face_hints.len(), 6);
        assert_eq!(mesh.edges.len(), 12);
        let top = mesh.face_hints.iter().position(|h| h.normal[2] > 0.99).unwrap();
        assert!((mesh.face_areas[top] - 200.0).abs() < 0.01);
        assert!((mesh.face_hints[top].center[2] - 5.0).abs() < 1e-6);
    }

    #[test]
    fn a_sphere_has_its_volume_and_one_face() {
        let r = 10.0;
        let half = Profile::Region {
            plane: Plane::XZ,
            outer: vec![
                fission_kernel::Seg2::Arc { start: [0.0, -r], mid: [r, 0.0], end: [0.0, r] },
                fission_kernel::Seg2::Line([0.0, r], [0.0, -r]),
            ],
            holes: vec![],
        };
        let ball = Field::revolve(&half, [0.0; 3], [0.0, 0.0, 1.0], 360.0).unwrap();
        let mesh = build(&ball, 0.5);
        assert_closed(&mesh);
        let exact = 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
        assert!((mesh.volume / exact - 1.0).abs() < 2e-3, "volume {} vs {exact}", mesh.volume);
        assert_eq!(mesh.face_hints.len(), 1);
        assert!(mesh.edges.is_empty());
        // Every vertex is on the sphere.
        let worst = mesh.positions.iter().map(|p| ((p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() - r as f32).abs()).fold(0.0, f32::max);
        assert!(worst < 0.02, "a vertex is {worst} off the sphere");
    }

    #[test]
    fn a_blend_bridges_bodies_that_stop_short_of_each_other() {
        // A ball hanging 3 mm over a disc, blended with a radius that spans the gap.
        let disc = Field::extrude(&Profile::Circle { plane: Plane::XY, center: [0.0, 0.0], radius: 12.0 }, 6.0).unwrap();
        let r = 15.0;
        let half = Profile::Region {
            plane: Plane { origin: [0.0, 0.0, 24.0], normal: [0.0, -1.0, 0.0], x_dir: [1.0, 0.0, 0.0] },
            outer: vec![
                fission_kernel::Seg2::Arc { start: [0.0, -r], mid: [r, 0.0], end: [0.0, r] },
                fission_kernel::Seg2::Line([0.0, r], [0.0, -r]),
            ],
            holes: vec![],
        };
        let ball = Field::revolve(&half, [0.0, 0.0, 24.0], [0.0, 0.0, 1.0], 360.0).unwrap();
        let apart = build(&Field::boolean(&disc, &ball, BooleanOp::Union, Edge::Sharp), 0.6);
        let bridged = Field::boolean(&disc, &ball, BooleanOp::Union, Edge::Round(8.0));
        let mesh = build(&bridged, 0.6);
        assert_closed(&mesh);
        // One piece now: the gap on the axis is filled.
        assert!(bridged.eval([0.0, 0.0, 7.5]) < 0.0);
        assert!(mesh.volume > apart.volume + 500.0, "{} vs {}", mesh.volume, apart.volume);
        // Neither body grew anywhere else.
        let (lo, hi) = extent(&mesh);
        assert!(lo[2].abs() < 1e-4 && (hi[2] - 39.0).abs() < 0.01 && (hi[0] - 15.0).abs() < 0.01, "{lo:?} {hi:?}");
    }

    #[test]
    fn a_blended_join_is_closed_and_gains_the_fillet() {
        let plate = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [40.0, 40.0]), 5.0).unwrap();
        let post = Field::extrude(&Profile::Circle { plane: Plane::XY, center: [20.0, 20.0], radius: 6.0 }, 25.0).unwrap();
        let sharp = build(&Field::boolean(&plate, &post, BooleanOp::Union, Edge::Sharp), 0.5);
        let exact = 40.0 * 40.0 * 5.0 + std::f64::consts::PI * 36.0 * 20.0;
        assert_closed(&sharp);
        assert!((sharp.volume / exact - 1.0).abs() < 1e-3, "volume {} vs {exact}", sharp.volume);
        let r = 4.0;
        let blended = build(&Field::boolean(&plate, &post, BooleanOp::Union, Edge::Round(r)), 0.5);
        assert_closed(&blended);
        // A fillet round a post: the corner square less its quarter disc,
        // turned about the axis (Pappus).
        let area = r * r * (1.0 - std::f64::consts::FRAC_PI_4);
        let centroid = 6.0 + (r * r * r / 2.0 - std::f64::consts::FRAC_PI_4 * r * r * (r - 4.0 * r / (3.0 * std::f64::consts::PI))) / area;
        let fillet = std::f64::consts::TAU * centroid * area;
        assert!((blended.volume - sharp.volume - fillet).abs() < 0.02 * fillet, "fillet volume {} vs {fillet}", blended.volume - sharp.volume);
        // The top of the post and the plate's far corners didn't move.
        let (lo, hi) = extent(&blended);
        assert!((hi[2] - 25.0).abs() < 1e-4 && lo[0].abs() < 1e-4 && (hi[0] - 40.0).abs() < 1e-4);
    }
}
