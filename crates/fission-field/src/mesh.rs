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

use crate::hash::IntMap;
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
    step: Option<Step>,
}

/// Run `f` over `items` on every core, keeping their order, until `stop`.
pub(crate) fn par_map<T: Sync, R: Send>(items: &[T], stop: Stop, f: impl Fn(&T) -> R + Sync) -> Result<Vec<R>, Stopped> {
    /// Items a core takes at a time: few enough to share uneven work out.
    const CHUNK: usize = 4;
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32).min(items.len().div_ceil(CHUNK));
    let next = std::sync::atomic::AtomicUsize::new(0);
    let work = || {
        let mut done: Vec<(usize, Vec<R>)> = Vec::new();
        while !stop() {
            let from = next.fetch_add(CHUNK, std::sync::atomic::Ordering::Relaxed);
            if from >= items.len() {
                break;
            }
            done.push((from, items[from..items.len().min(from + CHUNK)].iter().map(&f).collect()));
        }
        done
    };
    let mut parts = if threads < 2 {
        work()
    } else {
        std::thread::scope(|scope| {
            let workers: Vec<_> = (0..threads).map(|_| scope.spawn(work)).collect();
            workers.into_iter().flat_map(|w| w.join().expect("mesher thread panicked")).collect()
        })
    };
    parts.sort_unstable_by_key(|(from, _)| *from);
    let out: Vec<R> = parts.into_iter().flat_map(|(_, r)| r).collect();
    // Stopping leaves gaps.
    if out.len() == items.len() { Ok(out) } else { Err(Stopped) }
}

/// A surface as shared vertices and triangles, counter-clockwise from outside.
pub type Surface = (Vec<Vec3>, Vec<[u32; 3]>);

/// Asked now and then while meshing: true to give up (nobody wants the
/// result any more).
pub type Stop<'a> = &'a (dyn Fn() -> bool + Sync);

/// Given up, because the caller's [`Stop`] said so.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stopped;

/// Mesh `field` with cells `cell` mm across.
pub fn build(field: &Field, cell: f64) -> Mesh {
    let (positions, triangles) = surface(field, cell, &|| false).unwrap_or_default();
    finish(&positions, &triangles, cell)
}

/// No vertex or crossing.
const NONE: u32 = u32::MAX;

/// Per leaf cell or edge, an index; found by the leaf's place in the grid.
struct Lookup<'a> {
    leaf_at: &'a IntMap<u64, u32>,
    leaves_along: [usize; 3],
}

impl Lookup<'_> {
    /// The leaf that cell `at` is in, and which of its cells it is.
    fn find(&self, at: [usize; 3]) -> Option<(usize, usize)> {
        let leaf = at.map(|a| a / LEAF);
        let i = *self.leaf_at.get(&leaf_key(leaf, self.leaves_along))?;
        Some((i as usize, at[0] % LEAF + LEAF * (at[1] % LEAF + LEAF * (at[2] % LEAF))))
    }
}

fn leaf_key(leaf: [usize; 3], along: [usize; 3]) -> u64 {
    // One more than there are, for look-ups just past the grid.
    leaf[0] as u64 + (along[0] as u64 + 1) * (leaf[1] as u64 + (along[1] as u64 + 1) * leaf[2] as u64)
}

const CELLS: usize = LEAF * LEAF * LEAF;

/// `field`'s surface, with cells `cell` mm across.
///
/// Corners are passed over by the value near them. By a blend with a ball
/// that fits nowhere (its parts are thinner than that) the value can change at
/// once, and so say too much. A corner then gets the wrong sign, which shows:
/// two blocks differ about it, and leave the surface open there, or there is
/// surface next to it and none in the field. If so it is made again, passing
/// over no more than the field vouches for, which takes longer.
pub fn surface(field: &Field, cell: f64, stop: Stop) -> Result<Surface, Stopped> {
    Ok(surface_and_steps(field, cell, stop)?.0)
}

/// Two points right by each other, one inside and one outside, where the
/// value doesn't go through zero but jumps across it: the surface has a step
/// there that isn't meant.
pub(crate) type Step = [Vec3; 2];

/// [`surface`], and where it has such steps.
pub(crate) fn surface_and_steps(field: &Field, cell: f64, stop: Stop) -> Result<(Surface, Vec<Step>), Stopped> {
    if field.eased_inside() {
        let found = sampled_surface(field, cell, false, stop)?;
        if let Some(found) = found.filter(|((vertices, triangles), _)| closed(vertices.len(), triangles)) {
            return Ok(found);
        }
    }
    Ok(sampled_surface(field, cell, true, stop)?.unwrap_or_default())
}

/// Whether every edge is gone along as often one way as the other.
fn closed(vertices: usize, triangles: &[[u32; 3]]) -> bool {
    // For each vertex, the sum over its edges of what is at their far ends:
    // those that come in cancel those that go out.
    let mixed = |v: u32| crate::hash::mix(v as u64 + 1);
    let mut sums = vec![0u64; vertices];
    for t in triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            sums[a as usize] = sums[a as usize].wrapping_add(mixed(b));
            sums[b as usize] = sums[b as usize].wrapping_sub(mixed(a));
        }
    }
    sums.iter().all(|s| *s == 0)
}

/// [`surface`], passing over corners by what the field vouches for if
/// `careful`, else by its value; nothing if that gave one the wrong sign.
fn sampled_surface(field: &Field, cell: f64, careful: bool, stop: Stop) -> Result<Option<(Surface, Vec<Step>)>, Stopped> {
    let Some((lo, hi)) = field.bounds() else { return Ok(None) };
    if !(cell > 0.0) || (0..3).any(|k| !(hi[k] - lo[k]).is_finite()) {
        return Ok(None);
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

    // What a plain solid vouches for is its value.
    let careful = careful && field.eased_inside();
    let leaves: Vec<Leaf> = par_map(&blocks, stop, |&at| sample(field, &grid, at, careful))?.into_iter().flatten().collect();
    let found: Option<Vec<Vec<Crossing>>> = par_map(&leaves, stop, |leaf| leaf_crossings(field, &grid, leaf))?.into_iter().collect();
    let Some(found) = found else { return Ok(None) };
    let steps = found.iter().flatten().filter_map(|c| c.step).collect();

    let leaf_at: IntMap<u64, u32> = leaves.iter().enumerate().map(|(i, leaf)| (leaf_key(leaf.at.map(|a| a / LEAF), leaves_along), i as u32)).collect();
    let lookup = Lookup { leaf_at: &leaf_at, leaves_along };
    // Each leaf's crossings, by the cell and axis they start at.
    let mut crossing_at = vec![[NONE; CELLS * 3]; leaves.len()];
    let mut crossings: Vec<Crossing> = Vec::with_capacity(found.iter().map(Vec::len).sum());
    for (slots, found) in crossing_at.iter_mut().zip(found) {
        for c in found {
            let [x, y, z] = c.at.map(|a| a % LEAF);
            slots[(x + LEAF * (y + LEAF * z)) * 3 + c.axis] = crossings.len() as u32;
            crossings.push(c);
        }
    }

    // One vertex per cell the surface passes through.
    let found: Vec<Vec<(usize, Vec3, bool)>> = par_map(&leaves, stop, |leaf| {
        let mut out = Vec::new();
        let mut hits = Vec::with_capacity(12);
        for (index, local) in cells().enumerate() {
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
                        if let Some((l, c)) = lookup.find(global) {
                            if let Some(c) = crossings.get(crossing_at[l][c * 3 + axis] as usize) {
                                hits.push((c.point, c.normal));
                            }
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
            let (mut p, rank) = solve_vertex(&hits, lo, hi);
            if rank >= 2 {
                p = settle(field, p, cell);
            }
            out.push((index, p, rank >= 2));
        }
        out
    })?;
    let mut positions: Vec<Vec3> = Vec::with_capacity(found.iter().map(Vec::len).sum());
    let mut sharp: Vec<bool> = Vec::with_capacity(positions.capacity());
    let mut vertex_at = vec![[NONE; CELLS]; leaves.len()];
    for (slots, found) in vertex_at.iter_mut().zip(found) {
        for (index, p, s) in found {
            slots[index] = positions.len() as u32;
            positions.push(p);
            sharp.push(s);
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
            quad[slot] = lookup.find(cell_at).map_or(NONE, |(l, i)| vertex_at[l][i]);
            whole &= quad[slot] != NONE;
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
    if stop() {
        return Err(Stopped);
    }
    Ok(Some((weld(positions, triangles, 0.06 * cell, cell), steps)))
}

/// Merge vertices within `reach` of each other (several cells' vertices can
/// meet at a corner or along a sharp edge), and drop what that flattens:
/// triangles with two corners now the same, and pairs of triangles left back
/// to back on the same three corners. Vertices lie about `apart` apart.
fn weld(positions: Vec<Vec3>, triangles: Vec<[u32; 3]>, reach: f64, apart: f64) -> Surface {
    // Earlier vertices by the box they are in, chained; a near one is next
    // door only for a vertex within reach of its box's side.
    let mut boxes: IntMap<[i64; 3], u32> = IntMap::with_capacity_and_hasher(positions.len(), Default::default());
    let mut next = vec![NONE; positions.len()];
    let merged: Vec<u32> = (0..positions.len() as u32)
        .map(|i| {
            let p = positions[i as usize];
            let low = p.map(|x| ((x - reach) / apart).floor() as i64);
            let high = p.map(|x| ((x + reach) / apart).floor() as i64);
            for x in low[0]..=high[0] {
                for y in low[1]..=high[1] {
                    for z in low[2]..=high[2] {
                        let mut j = boxes.get(&[x, y, z]).copied().unwrap_or(NONE);
                        while j != NONE {
                            if dist2(positions[j as usize], p) < reach * reach {
                                return j;
                            }
                            j = next[j as usize];
                        }
                    }
                }
            }
            let first = boxes.entry(p.map(|x| (x / apart).floor() as i64)).or_insert(NONE);
            next[i as usize] = *first;
            *first = i;
            i
        })
        .collect();
    // The triangle last kept on three corners, and which way it faces; and
    // for each kept, the one kept there before it. Those left all face the
    // same way: a surface that folds over itself can lay several there, and
    // every one of them is what closes its neighbours.
    let mut seen: IntMap<[u32; 3], (u32, bool)> = IntMap::with_capacity_and_hasher(triangles.len(), Default::default());
    let mut before: Vec<u32> = Vec::with_capacity(triangles.len());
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
        let last = seen.get(&key).copied();
        match last {
            // Back to back with an earlier one: both go.
            Some((other, way)) if way != forward => {
                kept[other as usize] = None;
                match before[other as usize] {
                    NONE => seen.remove(&key),
                    under => seen.insert(key, (under, way)),
                };
            }
            _ => {
                seen.insert(key, (kept.len() as u32, forward));
                before.push(last.map_or(NONE, |(other, _)| other));
                kept.push(Some(t));
            }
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

/// How much further off than the value says a surface is taken to be possible
/// when passing over cells by it: the value of a rounded edge is found by a
/// search, so it gets some room.
const DOUBT: f64 = 1.5;

/// The field at every corner of a leaf; nothing if the surface misses it.
/// Corners the surface is nowhere near get only the right sign, and a value
/// no larger than their own. That goes by the values, or if `careful` by the
/// room the field is sure of.
fn sample(field: &Field, grid: &Grid, at: [usize; 3], careful: bool) -> Option<Leaf> {
    let skin = |p: Vec3| {
        let v = field.skin(p);
        (v, if careful { field.guard(p).abs() } else { v.abs() })
    };
    let mut values = vec![f64::NAN; SIDE * SIDE * SIDE].into_boxed_slice();
    let index = |local: [usize; 3]| local[0] + SIDE * (local[1] + SIDE * local[2]);
    let (mut inside, mut outside) = (false, false);
    // Eighths of the block, by the value in the middle of each.
    const HALF: usize = LEAF / 2;
    let drop = |local: [usize; 3], middle: [f64; 3]| DOUBT * grid.cell * (0..3).map(|k| (local[k] as f64 - middle[k]).powi(2)).sum::<f64>().sqrt();
    let corner = |eighth: usize| -> [usize; 3] { std::array::from_fn(|k| HALF * (eighth >> k & 1)) };
    let mut near = [false; 8];
    // How far off the surface is at least, where that is known.
    let mut rooms = [0.0; SIDE * SIDE * SIDE];
    for eighth in 0..8 {
        let from = corner(eighth);
        let (v, room) = skin(grid.point(std::array::from_fn(|k| at[k] + from[k] + HALF / 2)));
        let middle = from.map(|x| (x + HALF / 2) as f64);
        near[eighth] = room <= drop(from, middle) * 1.0001;
        if !near[eighth] {
            if v < 0.0 { inside = true } else { outside = true }
            for local in block(from, HALF) {
                // What the value might have dropped to by there.
                values[index(local)] = v - drop(local, middle) * v.signum();
                rooms[index(local)] = room - drop(local, middle);
            }
        }
    }
    // In the rest every other corner first, then those that these leave open.
    let mut done = [false; SIDE * SIDE * SIDE];
    for even in [true, false] {
        for eighth in (0..8).filter(|&e| near[e]) {
            for local in block(corner(eighth), HALF) {
                let i = index(local);
                if done[i] || local.iter().all(|x| x % 2 == 0) != even {
                    continue;
                }
                done[i] = true;
                let told = (!even).then(|| told(&values, &rooms, local, grid.cell)).flatten();
                values[i] = told.unwrap_or_else(|| {
                    let (v, room) = skin(grid.point(std::array::from_fn(|k| at[k] + local[k])));
                    rooms[i] = room;
                    v
                });
                if values[i] < 0.0 { inside = true } else { outside = true }
            }
        }
    }
    (inside && outside).then_some(Leaf { at, values })
}

/// A value of the right sign for a corner in the middle of an edge, face or
/// cell two cells across, if one of the corners round it is far enough off
/// the surface to say.
fn told(values: &[f64], rooms: &[f64], local: [usize; 3], cell: f64) -> Option<f64> {
    let odd: [usize; 3] = local.map(|x| x % 2);
    let drop = DOUBT * cell * ((odd[0] + odd[1] + odd[2]) as f64).sqrt();
    (0..8).filter(|i| (0..3).all(|k| odd[k] == 1 || i >> k & 1 == 0)).find_map(|i: usize| {
        let [x, y, z]: [usize; 3] = std::array::from_fn(|k| local[k] - odd[k] + 2 * (i >> k & 1));
        let i = x + SIDE * (y + SIDE * z);
        let v = values[i];
        (rooms[i] > drop).then(|| v - drop * v.signum())
    })
}

/// Every corner of the block of `size` cells a side from corner `from`.
fn block(from: [usize; 3], size: usize) -> impl Iterator<Item = [usize; 3]> {
    let n = size + 1;
    (0..n * n * n).map(move |i| [from[0] + i % n, from[1] + i / n % n, from[2] + i / (n * n)])
}

/// The crossed grid edges that start at this leaf's own corners. Nothing if
/// one isn't crossed after all: the sign an end was given isn't its own.
fn leaf_crossings(field: &Field, grid: &Grid, leaf: &Leaf) -> Option<Vec<Crossing>> {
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
            let (t, value, slope) = root(|t| field.skin_look(along(p0, axis, t * grid.cell)), (axis, grid.cell), f0, f1);
            let point = along(p0, axis, t * grid.cell);
            let mut step = None;
            if value.abs() > 0.5 * grid.cell {
                let inside = |t: f64| field.skin(along(p0, axis, t * grid.cell)) < 0.0;
                if inside(0.0) != (f0 < 0.0) || inside(1.0) != (f1 < 0.0) {
                    return None;
                }
                let (mut a, mut b) = (0.0, 1.0);
                for _ in 0..12 {
                    let middle = (a + b) / 2.0;
                    *if inside(middle) == (f0 < 0.0) { &mut a } else { &mut b } = middle;
                }
                step = Some([a, b].map(|t| along(p0, axis, t * grid.cell)));
            }
            let len = slope.iter().map(|x| x * x).sum::<f64>().sqrt();
            // No slope to speak of: fall back on the edge's own direction.
            let normal = if len > 1e-12 && len.is_finite() {
                slope.map(|x| x / len)
            } else {
                std::array::from_fn(|k| if k == axis { if f0 < 0.0 { 1.0 } else { -1.0 } } else { 0.0 })
            };
            out.push(Crossing { at, axis, point, normal, leaving: f0 < 0.0, step });
        }
    }
    Some(out)
}

fn along(p: Vec3, axis: usize, by: f64) -> Vec3 {
    let mut q = p;
    q[axis] += by;
    q
}

/// Where a field crosses zero along a grid edge (from 0, where it is `f0`, to
/// 1, where it is `f1`), its value where last looked at, right by there, and
/// its slope. `look` gives both at a point.
fn root(look: impl Fn(f64) -> (f64, Vec3), (axis, cell): (usize, f64), f0: f64, f1: f64) -> (f64, f64, Vec3) {
    let (mut a, mut fa, mut b, mut fb) = (0.0, f0, 1.0, f1);
    let chord = |a: f64, fa: f64, b: f64, fb: f64| if fa.is_finite() && fb.is_finite() && fa != fb { (a - fa * (b - a) / (fb - fa)).clamp(a, b) } else { (a + b) / 2.0 };
    let mut t = chord(a, fa, b, fb);
    let mut halve = false;
    for _ in 0..8 {
        let (ft, slope) = look(t);
        let was = b - a;
        if (ft < 0.0) == (f0 < 0.0) {
            (a, fa) = (t, ft);
        } else {
            (b, fb) = (t, ft);
        }
        // On along the slope, which from this near lands on the surface.
        let on = t - ft / (slope[axis] * cell);
        let on = if on >= a && on <= b { on } else { chord(a, fa, b, fb) };
        if ft.abs() <= 0.01 * cell || b - a < 1e-3 {
            return (on, ft, slope);
        }
        // Where that doesn't at least halve the stretch the field bends:
        // halve it.
        halve = !halve && b - a > 0.5 * was;
        t = if halve { (a + b) / 2.0 } else { on };
    }
    let (value, slope) = look(t);
    (t, value, slope)
}

/// A corner's or an edge's vertex, brought nearer to the surface if the
/// planes that put it there missed badly: where an edge curves within its
/// cell they can. A little off is as it should be: round a small radius the
/// triangles then run half outside the surface and half inside it, not all
/// inside.
fn settle(field: &Field, p: Vec3, cell: f64) -> Vec3 {
    let most = 0.1 * cell;
    let (mut best, mut value) = (p, field.skin(p));
    for _ in 0..4 {
        if value.abs() < 1.05 * most {
            break;
        }
        let (_, way) = field.skin_look(best);
        // An eased edge's value can be steeper than a distance.
        let by = (value - most.copysign(value)) / way.iter().map(|x| x * x).sum::<f64>().max(1.0);
        let next: Vec3 = std::array::from_fn(|k| best[k] - by * way[k]);
        // Where the value changes at once it says nothing of how far to go.
        if dist2(next, p) > 4.0 * cell * cell {
            break;
        }
        let then = field.skin(next);
        if then.abs() >= value.abs() {
            break;
        }
        (best, value) = (next, then);
    }
    best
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
    fn of(n: usize) -> Groups {
        Groups((0..n as u32).collect())
    }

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

/// An edge of a triangle mesh, from the lower vertex `a` to `b`.
struct MeshEdge {
    a: u32,
    b: u32,
    /// The first two triangles on it, each with which of its sides this is.
    sides: [(u32, u8); 2],
    /// How many triangles are on it: two, unless the mesh is open or pinched.
    count: u32,
}

/// Every edge once, in order of its vertices, and each triangle's three.
fn mesh_edges(vertices: usize, triangles: &[[u32; 3]]) -> (Vec<MeshEdge>, Vec<[u32; 3]>) {
    // Triangle sides sorted by lower vertex, by counting.
    let low = |t: &[u32; 3], i: usize| t[i].min(t[(i + 1) % 3]) as usize;
    let mut start = vec![0u32; vertices + 1];
    for t in triangles {
        for i in 0..3 {
            start[low(t, i) + 1] += 1;
        }
    }
    for v in 0..vertices {
        start[v + 1] += start[v];
    }
    let mut fill = start.clone();
    let mut sides = vec![(0u32, 0u32, 0u8); triangles.len() * 3];
    for (ti, t) in triangles.iter().enumerate() {
        for i in 0..3 {
            let at = &mut fill[low(t, i)];
            sides[*at as usize] = (t[i].max(t[(i + 1) % 3]), ti as u32, i as u8);
            *at += 1;
        }
    }
    let mut edges: Vec<MeshEdge> = Vec::with_capacity(triangles.len() * 3 / 2 + 1);
    let mut of = vec![[0u32; 3]; triangles.len()];
    for a in 0..vertices {
        let here = &mut sides[start[a] as usize..start[a + 1] as usize];
        here.sort_unstable();
        for &(b, t, i) in here.iter() {
            match edges.last_mut() {
                Some(e) if e.a == a as u32 && e.b == b => {
                    if e.count == 1 {
                        e.sides[1] = (t, i);
                    }
                    e.count += 1;
                }
                _ => edges.push(MeshEdge { a: a as u32, b, sides: [(t, i); 2], count: 1 }),
            }
            of[t as usize][i as usize] = edges.len() as u32 - 1;
        }
    }
    (edges, of)
}

/// Turn shared-vertex triangles into a display mesh: split into faces where
/// the surface creases, with smooth normals between creases, the creases as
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
    let (edges, edges_of) = mesh_edges(positions.len(), triangles);

    // Vertices from several cells can land along one sharp edge, and a mesh
    // boolean cuts flat faces into long thin triangles: slivers, whose own
    // normals mean nothing. Each is judged as if it were part of whichever
    // face is across its longest side.
    let sides = |t: &[u32; 3]| -> [f64; 3] { std::array::from_fn(|i| dist2(corner(t, i), corner(t, (i + 1) % 3)).sqrt()) };
    let mut like: Vec<u32> = (0..triangles.len() as u32).collect();
    let mut waiting: Vec<u32> = Vec::new();
    for (ti, (t, w)) in triangles.iter().zip(&weights).enumerate() {
        let longest = sides(t).into_iter().fold(0.0, f64::max);
        if longest == 0.0 || length(*w) / longest < 0.05 * cell {
            like[ti] = NONE;
            waiting.push(ti as u32);
        }
    }
    // Slivers can sit in a row; keep handing them over until all have a face.
    loop {
        let mut still = Vec::new();
        let mut moved = Vec::new();
        for &ti in &waiting {
            let lengths = sides(&triangles[ti as usize]);
            let mut order = [0, 1, 2];
            order.sort_by(|&a, &b| lengths[b].total_cmp(&lengths[a]));
            let across = order.iter().find_map(|&i| {
                let e = &edges[edges_of[ti as usize][i] as usize];
                e.sides.iter().map(|s| like[s.0 as usize]).find(|&l| l != NONE)
            });
            match across {
                Some(face) => moved.push((ti, face)),
                None => still.push(ti),
            }
        }
        if moved.is_empty() {
            still.iter().for_each(|&ti| like[ti as usize] = ti);
            break;
        }
        for (ti, face) in moved {
            like[ti as usize] = face;
        }
        waiting = still;
    }

    // Triangles sharing an edge without a crease are one face.
    let smooth = |a: u32, b: u32| {
        let (a, b) = (like[a as usize], like[b as usize]);
        let (wa, wb) = (weights[a as usize], weights[b as usize]);
        a == b || wa[0] * wb[0] + wa[1] * wb[1] + wa[2] * wb[2] >= cos_crease * (length(wa) * length(wb))
    };
    let mut hard: Vec<bool> = edges.iter().map(|e| e.count != 2 || !smooth(e.sides[0].0, e.sides[1].0)).collect();
    let mut groups = Groups::of(triangles.len());
    for (e, _) in edges.iter().zip(&hard).filter(|(_, &hard)| !hard) {
        groups.join(e.sides[0].0, e.sides[1].0);
    }
    // A few triangles at a corner or along a rim can still stand alone
    // between faces. A patch smaller than a couple of cells isn't a face:
    // it joins the neighbour it shares the most boundary with.
    for _ in 0..2 {
        let mut area: IntMap<u32, f64> = IntMap::default();
        for ti in 0..triangles.len() as u32 {
            *area.entry(groups.find(ti)).or_default() += length(weights[ti as usize]) / 2.0;
        }
        if area.values().all(|&a| a >= 2.0 * cell * cell) {
            break;
        }
        let speck = |g: u32| area[&g] < 2.0 * cell * cell;
        let mut shared: IntMap<(u32, u32), f64> = IntMap::default();
        for e in edges.iter().zip(&hard).filter(|(e, &hard)| hard && e.count == 2).map(|(e, _)| e) {
            let (gs, gt) = (groups.find(e.sides[0].0), groups.find(e.sides[1].0));
            if gs != gt {
                let len = dist2(positions[e.a as usize], positions[e.b as usize]).sqrt();
                for (from, to) in [(gs, gt), (gt, gs)] {
                    if speck(from) {
                        *shared.entry((from, to)).or_default() += len;
                    }
                }
            }
        }
        // The most boundary; ties go to the bigger face, then the lower number.
        let mut best: IntMap<u32, (f64, f64, std::cmp::Reverse<u32>)> = IntMap::default();
        for (&(from, to), &len) in &shared {
            let key = (len, area[&to], std::cmp::Reverse(to));
            best.entry(from).and_modify(|b| if key > *b { *b = key }).or_insert(key);
        }
        let mut merges: Vec<(u32, u32)> = best.into_iter().map(|(g, b)| (g, b.2 .0)).collect();
        merges.sort_unstable();
        for (g, into) in merges {
            groups.join(g, into);
        }
    }

    // Number the faces in triangle order.
    let mut face_of_root: IntMap<u32, u32> = IntMap::default();
    let face_ids: Vec<u32> = (0..triangles.len() as u32)
        .map(|t| {
            let next = face_of_root.len() as u32;
            *face_of_root.entry(groups.find(t)).or_insert(next)
        })
        .collect();
    let faces = face_of_root.len();

    // An edge that fades out leaves the same face on both sides of it. It
    // counts as far as it goes, if that's further than a few cells: shorter
    // ones are where the cells are too coarse for a curve.
    let mut fading = Groups::of(positions.len());
    let inside = |e: &MeshEdge| e.count == 2 && face_ids[e.sides[0].0 as usize] == face_ids[e.sides[1].0 as usize];
    for (e, _) in edges.iter().zip(&hard).filter(|(e, &hard)| hard && inside(e)) {
        fading.join(e.a, e.b);
    }
    let mut run: IntMap<u32, f64> = IntMap::default();
    for (e, _) in edges.iter().zip(&hard).filter(|(e, &hard)| hard && inside(e)) {
        *run.entry(fading.find(e.a)).or_default() += dist2(positions[e.a as usize], positions[e.b as usize]).sqrt();
    }
    for (e, hard) in edges.iter().zip(&mut hard) {
        if *hard && inside(e) && run[&fading.find(e.a)] < 8.0 * cell {
            *hard = false;
        }
    }

    // A vertex is repeated for each side of a crease through it, so shading
    // breaks there.
    let mut corners = Groups::of(triangles.len() * 3);
    for (e, _) in edges.iter().zip(&hard).filter(|(_, &hard)| !hard) {
        let [(s, i), (t, j)] = e.sides.map(|(t, i)| (t * 3, i as u32));
        // The two run the edge opposite ways.
        let turn = (triangles[(s / 3) as usize][i as usize] == triangles[(t / 3) as usize][j as usize]) as u32;
        corners.join(s + i, t + (j + 1 - turn) % 3);
        corners.join(s + (i + 1) % 3, t + (j + turn) % 3);
    }
    let mut mesh = Mesh::default();
    let mut slot = vec![NONE; triangles.len() * 3];
    let mut normal_sums: Vec<Vec3> = Vec::with_capacity(positions.len());
    mesh.positions.reserve(positions.len());
    mesh.indices.reserve(triangles.len() * 3);
    for (ti, t) in triangles.iter().enumerate() {
        for (i, &v) in t.iter().enumerate() {
            let slot = &mut slot[corners.find((ti * 3 + i) as u32) as usize];
            if *slot == NONE {
                *slot = mesh.positions.len() as u32;
                mesh.positions.push(positions[v as usize].map(|x| x as f32));
                normal_sums.push([0.0; 3]);
            }
            for k in 0..3 {
                normal_sums[*slot as usize][k] += weights[ti][k];
            }
            mesh.indices.push(*slot);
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

    // Creases, chained into polylines between each pair of faces (or within
    // one, where they fade out).
    let mut between: HashMap<(u32, u32), Vec<(u32, u32)>> = HashMap::new();
    for (e, _) in edges.iter().zip(&hard).filter(|(e, &hard)| hard && e.count == 2) {
        let (fa, fb) = (mesh.face_ids[e.sides[0].0 as usize], mesh.face_ids[e.sides[1].0 as usize]);
        between.entry((fa.min(fb), fa.max(fb))).or_default().push((e.a, e.b));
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

    #[test]
    fn a_crease_that_fades_into_a_blend_stays_sharp_where_it_is_one() {
        // A block half sunk in a rod, blended: the block's top edges run on
        // until the blend rounds them off, so its top and sides are one face.
        let rod = Field::capsule([-40.0, 0.0, 0.0], [40.0, 0.0, 0.0], 12.0, 12.0);
        let block = Field::cuboid([0.0, 0.0, 8.0], [30.0, 19.0, 12.0], 0.0);
        let mesh = build(&Field::boolean(&rod, &block, BooleanOp::Union, Edge::Round(4.0)), 0.7);
        assert_closed(&mesh);
        // Nowhere does a vertex average the top's normal with a side's.
        for (p, n) in mesh.positions.iter().zip(&mesh.normals) {
            if (p[2] - 14.0).abs() < 1e-3 && p[0].abs() < 14.0 {
                let best = n[2].max(n[1].abs());
                assert!(best > 0.99, "a smeared normal {n:?} at {p:?}");
            }
        }
        // And its long top edges are drawn.
        let drawn = |y: f32| mesh.edges.iter().flatten().filter(|p| (p[1] - y).abs() < 1e-3 && (p[2] - 14.0).abs() < 1e-3).count();
        assert!(drawn(9.5) > 10 && drawn(-9.5) > 10);
    }

    #[test]
    fn a_flat_face_cut_into_slivers_is_one_face() {
        // A box whose top was split by a sliver far thinner than the cells,
        // as a mesh boolean leaves flat walls.
        let (l, h, y) = (20.0, 5.0, 0.004);
        let p = vec![
            [0.0, 0.0, 0.0], [l, 0.0, 0.0], [l, 10.0, 0.0], [0.0, 10.0, 0.0],
            [0.0, 0.0, h], [l, 0.0, h], [l, 10.0, h], [0.0, 10.0, h],
            [0.0, 5.0, h], [l, 5.0 + y, h], [l, 5.0, h],
        ];
        let t = vec![
            [0, 2, 1], [0, 3, 2], [0, 1, 5], [0, 5, 4], [2, 3, 7], [2, 7, 6],
            // x = l and x = 0, with the top's extra corners on their rims.
            [1, 2, 10], [1, 10, 5], [2, 9, 10], [2, 6, 9], [3, 0, 8], [0, 4, 8], [3, 8, 7],
            // The top: two halves and the sliver between.
            [4, 5, 10], [4, 10, 8], [8, 10, 9], [8, 9, 6], [8, 6, 7],
        ];
        let mesh = finish(&p, &t, 0.5);
        assert_closed(&mesh);
        assert_eq!((mesh.face_hints.len(), mesh.edges.len()), (6, 12));
    }

    #[test]
    fn meshing_stops_when_told() {
        let ball = Field::sphere([0.0; 3], 10.0);
        assert_eq!(surface(&ball, 0.5, &|| true), Err(Stopped));
        let asked = std::sync::atomic::AtomicUsize::new(0);
        let later = || asked.fetch_add(1, std::sync::atomic::Ordering::Relaxed) > 20;
        assert_eq!(surface(&ball, 0.5, &later), Err(Stopped));
        assert!(surface(&ball, 0.5, &|| false).is_ok());
    }

    #[test]
    fn a_wall_folded_onto_itself_stays_closed_when_corners_are_joined() {
        // Two blocks whose tops come to the same place, facing the same way:
        // each needs its own to be closed.
        let block = |low: f64| [[0.0, 0.0, low], [1.0, 0.0, low], [0.0, 1.0, low], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [0.0, 1.0, 1.0]];
        let faces = [[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4], [2, 0, 3], [2, 3, 5]];
        let positions: Vec<Vec3> = [block(0.0), block(0.5)].concat();
        let triangles: Vec<[u32; 3]> = faces.iter().copied().chain(faces.iter().map(|t| t.map(|i| i + 6))).collect();
        assert!(closed(positions.len(), &triangles));
        let (positions, welded) = weld(positions, triangles, 0.01, 1.0);
        assert!(closed(positions.len(), &welded) && welded.len() == 16, "{welded:?}");
        // One turned over takes the other away: what is between them stays.
        let turned: Vec<[u32; 3]> = faces.iter().copied().chain(faces.iter().map(|t| [t[0] + 6, t[2] + 6, t[1] + 6])).collect();
        let (positions, welded) = weld([block(0.0), block(0.5)].concat(), turned, 0.01, 1.0);
        assert!(closed(positions.len(), &welded) && welded.len() == 14, "{welded:?}");
    }
}
