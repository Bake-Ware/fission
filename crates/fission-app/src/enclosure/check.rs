//! Can the case be printed and put together? Measured on what would be
//! printed, not on what it was meant to be: every piece closed and in one
//! piece, no wall thinner than asked, every part inside with its clearance,
//! and a way in for each part and for the lid, straight down.

use fission_field::Field;
use fission_kernel::{Isometry, Mesh};
use fission_model::scene::Node;
use fission_model::{Body, Document};
use serde::{Deserialize, Serialize};

use super::raster::{flipped, Heights};
use super::{along, dot, mesh_of, say, tidy, union, uses, Vec3, ABOVE, BASE, BASE_HOLES, BELOW, CLEARANCE, HOOKS, INSIDE, LID, LID_HOLES, OPENINGS, PARTS, SKIN, WALL};
use crate::app::{Geometry, Solid};
use crate::worker::Printed;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Check {
    /// Nothing is wrong with it.
    pub fits: bool,
    pub problems: Vec<String>,
    /// What isn't wrong, but good to know.
    #[serde(default)]
    pub notes: Vec<String>,
    pub pieces: Vec<PieceCheck>,
    pub parts: Vec<PartCheck>,
    /// The order the parts go in.
    pub order: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PieceCheck {
    pub name: String,
    /// Every edge between exactly two triangles, and all in one piece.
    pub closed: bool,
    /// How many pieces it is in.
    pub loose: usize,
    /// As it stands to be printed, in mm.
    pub size: Vec3,
    /// In mm³.
    pub volume: f64,
    /// The thinnest its outer wall is anywhere, straight through, and where.
    pub wall: Option<f64>,
    pub thinnest_at: Option<Vec3>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PartCheck {
    pub name: String,
    /// The least room between it and the wall. Negative: how far it goes
    /// into it.
    pub room: f64,
    /// Where that is.
    pub at: Vec3,
    /// How much further out the skin would have to be for the room asked
    /// for (0: it fits).
    pub short: f64,
}

/// How far off a mesh may be from what it stands for, in mm.
const SLACK: f64 = 0.06;
/// Height maps' cells.
const CELL: f64 = 0.2;
/// A hole that leaves the skin at 60 degrees from square to it has a thin
/// edge, and at 75 degrees one worth a note; past that it is a thin wall.
const RIM: f64 = 0.75;
const ASLANT: f64 = 0.93;
/// Fewer cells than this in the way are a mesh's rounding, on a wall seen
/// edge on.
const FEW: usize = 6;

/// The points of a mesh, and the middles of its larger triangles; at most
/// about `most`.
pub(crate) fn sample(mesh: &Mesh, most: usize) -> Vec<Vec3> {
    let corner = |i: u32| mesh.positions[i as usize].map(f64::from);
    let middles = mesh.indices.chunks_exact(3).map(|t| {
        let [a, b, c] = [corner(t[0]), corner(t[1]), corner(t[2])];
        std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0)
    });
    let all: Vec<Vec3> = mesh.positions.iter().map(|p| p.map(f64::from)).chain(middles).collect();
    let step = all.len().div_ceil(most).max(1);
    // The furthest corners always count, whatever is left out between them.
    let mut out: Vec<Vec3> = all.iter().step_by(step).copied().collect();
    for k in 0..3 {
        out.extend(all.iter().copied().min_by(|a, b| a[k].total_cmp(&b[k])));
        out.extend(all.iter().copied().max_by(|a, b| a[k].total_cmp(&b[k])));
    }
    out
}

/// `f` at every point, on all cores.
pub(crate) fn everywhere<T: Send>(points: &[Vec3], f: impl Fn(Vec3) -> T + Sync) -> Vec<T> {
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
    let share = points.len().div_ceil(threads).max(1);
    std::thread::scope(|s| {
        let work: Vec<_> = points.chunks(share).map(|part| s.spawn(|| part.iter().map(|p| f(*p)).collect::<Vec<_>>())).collect();
        work.into_iter().flat_map(|w| w.join().expect("measuring doesn't fail")).collect()
    })
}

/// How thick what is under `from` is, straight along `way`: to where that
/// comes out of the solid again.
pub(crate) fn thickness(solid: &Field, from: Vec3, way: Vec3, most: f64) -> f64 {
    const STEP: f64 = 0.02;
    let mut t = STEP;
    while t < most {
        let d = solid.eval(along(from, way, t));
        // Coming out, it is hardly out yet: each step goes no further than
        // the surface was. More than that is an edge so sharp that the mesh
        // doesn't say which side of it this is.
        if d > 0.0 && d < 2.0 * STEP {
            // Back to the surface it passed.
            return t - d.min(STEP);
        }
        // Nothing of the surface is nearer than that.
        t += d.abs().max(STEP);
    }
    most
}

pub fn check(kernel: &Geometry, doc: &Document, bodies: &[Body<Solid>], printed: &[Printed]) -> Result<Check, String> {
    let scene = doc.scene.as_ref().filter(|_| super::is_case(doc)).ok_or("the design has no case to check: make one with fission-app enclosure")?;
    let knob = |name: &str| doc.knob(name).ok().and_then(|k| k.value).ok_or_else(|| format!("the case's knob {name} is gone"));
    let (wall, clearance) = (knob(WALL)?, knob(CLEARANCE)?);
    let mut out = Check::default();
    // The skin, the inside, and each piece's cutters.
    let cutters = [BASE, LID].map(|piece| {
        let own = if piece == LID { [OPENINGS, BELOW, LID_HOLES] } else { [OPENINGS, ABOVE, BASE_HOLES] };
        let own: Vec<Node> = own.into_iter().filter(|n| scene.define.iter().any(|d| d.name == *n)).map(uses).collect();
        if own.is_empty() { None } else { Some(union(own)) }
    });
    let hooks = scene.define.iter().any(|d| d.name == HOOKS).then(|| uses(HOOKS));
    let nodes = [Some(uses(SKIN)), Some(uses(INSIDE)), hooks].into_iter().chain(cutters.iter().cloned());
    let nodes: Vec<Option<Node>> = nodes.collect();
    let mut trees = doc.measured_trees(bodies, &nodes.iter().flatten().collect::<Vec<_>>())?.into_iter();
    let mut trees = nodes.iter().map(|n| n.as_ref().and_then(|_| trees.next())).collect::<Vec<_>>().into_iter();
    let (skin, inside) = (trees.next().flatten().expect("a case has a skin"), trees.next().flatten().expect("and an inside"));
    let hooks = trees.next().flatten();
    let cutters: Vec<_> = trees.collect();
    let measure = |tree: &_, points: &[Vec3]| fission_kernel::Kernel::scene_distance(kernel, tree, points).map_err(|e| e.to_string());

    // Under every bump of a sculpt the hollow is as round as its cells are small.
    let slack = if kernel.keeps(&skin) { SLACK.max(0.2 * doc.scene_cell().unwrap_or(Ok(0.0))?) } else { SLACK };

    // Which way it opens: the lid is printed the other way up.
    // The way in is drawn along it; a piece may be printed another way up.
    let way = scene.define.iter().find(|d| d.name == super::WAY_IN).and_then(|d| match &d.node {
        Node::Union { nodes, .. } => nodes.iter().find_map(|n| if let Node::Column { along, .. } = n { Some(along.clone()) } else { None }),
        _ => None,
    });
    let way = way.and_then(|w| w.iter().map(|n| if let fission_model::Num::Value(v) = n { Some(*v) } else { None }).collect::<Option<Vec<f64>>>()).and_then(|w| w.try_into().ok());
    let up = way.or_else(|| printed.iter().find(|p| p.name != LID).and_then(|p| p.up)).unwrap_or([0.0, 0.0, 1.0]);
    let frame = Isometry::frame([0.0; 3], up, None).ok_or("the case has no up")?;

    for p in printed {
        let (lo, hi) = own_bounds(&p.mesh, &frame).ok_or_else(|| format!("{} is empty", p.name))?;
        let mut piece = PieceCheck { name: p.name.clone(), closed: p.report.closed, loose: if printed.len() > 1 { p.report.pieces - p.report.hollows.min(p.report.pieces) } else { p.report.pieces }, size: std::array::from_fn(|k| tidy(hi[k] - lo[k])), volume: p.mesh.volume, wall: None, thinnest_at: None };
        if !p.report.closed {
            out.problems.push(format!("{} isn't closed ({} open edges, {} shared by more than two triangles)", p.name, p.report.open_edges, p.report.shared_edges));
        }
        let hollow = printed.len() == 1 && p.report.genus < 0;
        if printed.len() > 1 && p.report.hollows > 0 {
            out.notes.push(format!("{} has {} closed inside it, with no way in: solid enough, but powder or resin would stay in there", p.name, if p.report.hollows == 1 { "a pocket".into() } else { format!("{} pockets", p.report.hollows) }));
        }
        if p.report.pieces - p.report.hollows.min(p.report.pieces - 1) != 1 && !hollow {
            let loose: Vec<String> = loose(&p.mesh, &frame).iter().skip(1).take(3).map(|(size, at)| format!("{} x {} x {} mm at {}", say(size[0]), say(size[1]), say(size[2]), spot(*at))).collect();
            out.problems.push(format!("{} is in {} pieces, not one; apart from the largest: {}", p.name, p.report.pieces, loose.join(", ")));
        }
        // Straight in from its outside, wherever that is the skin's.
        let solid = Field::sampled(&p.mesh, 0.0).map_err(|e| format!("{}: {e}", p.name))?;
        let faces: Vec<(Vec3, Vec3)> = p.mesh.indices.chunks_exact(3).filter_map(|t| face(&p.mesh, t)).collect();
        let middles: Vec<Vec3> = faces.iter().map(|f| f.0).collect();
        let on_skin = measure(&skin, &middles)?;
        // Not on an edge, where straight in runs along the other side of it.
        let under = |(p, n): &(Vec3, Vec3)| solid.eval(along(*p, *n, -0.02)) < -0.01;
        let mut outside: Vec<(Vec3, Vec3)> = faces.into_iter().zip(on_skin).filter(|(f, d)| d.abs() < 0.03 && under(f)).map(|(f, _)| f).collect();
        let step = outside.len().div_ceil(20_000).max(1);
        outside = outside.into_iter().step_by(step).collect();
        let at: Vec<Vec3> = outside.iter().map(|f| f.0).collect();
        // The way in goes with the point: found again by its place.
        let ways: std::collections::HashMap<[u64; 3], Vec3> = outside.iter().map(|(p, n)| (p.map(f64::to_bits), n.map(|x| -x))).collect();
        let thick = everywhere(&at, |p| thickness(&solid, p, ways[&p.map(f64::to_bits)], 4.0 * wall));
        // What is thin only as the rim of a hole is no thin wall.
        let cutters = &cutters[usize::from(p.name == LID)];
        let thin: Vec<usize> = (0..at.len()).filter(|i| thick[*i] < wall - slack).collect();
        let rims = if let (false, Some(cutters)) = (thin.is_empty(), cutters) {
            let samples: Vec<Sample> = thin.iter().map(|&i| Sample { at: at[i], out: outside[i].1, thick: thick[i] }).collect();
            rims(&samples, |points| measure(cutters, points), |points| measure(&skin, points))?
        } else {
            vec![1.0; thin.len()]
        };
        // Nor is an outer corner, where straight in comes out of the skin again.
        let ends: Vec<Vec3> = thin.iter().map(|&i| along(at[i], outside[i].1, -thick[i])).collect();
        let corner: Vec<bool> = measure(&skin, &ends)?.iter().zip(&thin).map(|(d, &i)| -d < 0.3 * thick[i]).collect();
        let edge = thin.iter().zip(&rims).zip(&corner).filter(|((_, rim), corner)| (RIM..ASLANT).contains(*rim) && !**corner).map(|((i, _), _)| *i).min_by(|a, b| thick[*a].total_cmp(&thick[*b]));
        let rims: std::collections::HashSet<usize> = thin.into_iter().zip(rims.into_iter().zip(corner)).filter(|(_, (rim, corner))| *rim < ASLANT || *corner).map(|(i, _)| i).collect();
        if let Some(i) = edge {
            out.notes.push(format!("a hole comes out of {} aslant, which leaves a sharp edge at {}", p.name, spot(at[i])));
        }
        if let Some((i, least)) = thick.iter().copied().enumerate().filter(|(i, _)| !rims.contains(i)).min_by(|a, b| a.1.total_cmp(&b.1)) {
            (piece.wall, piece.thinnest_at) = (Some(tidy(least)), Some(at[i].map(tidy)));
            if least < wall - slack {
                out.problems.push(format!("{}'s wall is only {} mm thick at {}, not {}", p.name, say(least), spot(at[i]), say(wall)));
            }
        }
        out.pieces.push(piece);
    }

    // Each part against the inside of the wall.
    let names: Vec<&str> = match scene.define.iter().find(|d| d.name == PARTS).map(|d| &d.node) {
        Some(Node::Union { nodes, .. }) => nodes.iter().filter_map(|n| if let Node::Body(name) = n { Some(name.as_str()) } else { None }).collect(),
        _ => vec![],
    };
    let part = |n: &&str| super::body_named(doc, bodies, n).and_then(|b| Ok((super::title(b, n), mesh_of(kernel, b)?)));
    let parts: Vec<(String, Mesh)> = names.iter().map(part).collect::<Result<_, _>>()?;
    if !parts.is_empty() {
        let cell = doc.scene_cell().unwrap_or(Ok(0.0))?;
        let (mesh, _) = fission_kernel::Kernel::mesh_scene(kernel, &inside, crate::app::EXPORT_TOLERANCE, cell).map_err(|e| format!("the case has no inside: {e}"))?;
        let hollow = Field::sampled(&mesh, 0.0)?;
        for (name, mesh) in &parts {
            let points = sample(mesh, 40_000);
            let d = everywhere(&points, |p| hollow.eval(p));
            let (i, deepest) = d.iter().copied().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).expect("a mesh has points");
            let short = if -deepest < clearance - SLACK { clearance + deepest } else { 0.0 };
            out.parts.push(PartCheck { name: name.to_string(), room: tidy(-deepest), at: points[i].map(tidy), short: tidy(short) });
            if deepest > wall + SLACK {
                out.problems.push(format!("{name} doesn't fit inside this skin: it sticks out of it by {} mm at {}, and needs {} mm more room there", say(deepest - wall), spot(points[i]), say(short)));
            } else if deepest > 0.0 {
                out.problems.push(format!("{name} doesn't fit inside this skin: it goes {} mm into the wall at {}, and needs {} mm more room there", say(deepest), spot(points[i]), say(short)));
            } else if short > 0.0 {
                out.problems.push(format!("{name} has only {} mm of room at {}, not {}", say(-deepest), spot(points[i]), say(clearance)));
            }
        }
    }

    let hooks = match hooks {
        Some(tree) => Some(fission_kernel::Kernel::mesh_scene(kernel, &tree, crate::app::EXPORT_TOLERANCE, 0.0).map_err(|e| format!("the hooks: {e}"))?.0),
        None => None,
    };
    assembly(kernel, &frame, &parts, printed, hooks.as_ref(), &mut out);
    out.fits = out.problems.is_empty();
    Ok(out)
}

/// Somewhere on a piece's outside: the way out there, and how thick it is.
struct Sample {
    at: Vec3,
    out: Vec3,
    thick: f64,
}

/// Which of these thin places are the rim of a hole: where the side of a
/// cut comes out through the skin, on a wall it isn't square to, there is
/// always a thin edge. A cut that runs along under the skin is not that. To
/// tell, go to the nearest place on the cut and from there straight out to
/// the skin: by a rim that ends much nearer the cut than it started. Says how
/// near for each, of how near it was: the square of the sine of how far from
/// square to the skin the hole comes out; 1 where no cut made it thin.
fn rims(samples: &[Sample], cut: impl Fn(&[Vec3]) -> Result<Vec<f64>, String>, skin: impl Fn(&[Vec3]) -> Result<Vec<f64>, String>) -> Result<Vec<f64>, String> {
    const H: f64 = 1e-3;
    let near: Vec<Vec3> = samples.iter().flat_map(|s| (0..4).map(|k| std::array::from_fn(|i| s.at[i] + if k == i + 1 { H } else { 0.0 }))).collect();
    let d = cut(&near)?;
    let nearest: Vec<Vec3> = samples.iter().zip(d.chunks_exact(4)).map(|(s, d)| std::array::from_fn(|k| s.at[k] - d[0] * (d[k + 1] - d[0]) / H)).collect();
    let deep = skin(&nearest)?;
    let over: Vec<Vec3> = samples.iter().zip(&nearest).zip(deep).map(|((s, p), deep)| along(*p, s.out, -deep)).collect();
    let left = cut(&over)?;
    Ok(samples.iter().zip(d.chunks_exact(4)).zip(left).map(|((s, d), left)| if d[0] <= s.thick + SLACK { left / d[0].max(0.02) } else { 1.0 }).collect())
}

/// A triangle's middle and its normal, unless it is a sliver.
pub(crate) fn face(mesh: &Mesh, t: &[u32]) -> Option<(Vec3, Vec3)> {
    let [a, b, c] = [0, 1, 2].map(|i| mesh.positions[t[i] as usize].map(f64::from));
    let (u, v): (Vec3, Vec3) = (std::array::from_fn(|k| b[k] - a[k]), std::array::from_fn(|k| c[k] - a[k]));
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let len = dot(n, n).sqrt();
    (len > 1e-3).then(|| (std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0), n.map(|x| x / len)))
}

/// Which of a mesh's surfaces each corner is on, by one of its corners.
pub(crate) fn joined(mesh: &Mesh) -> Vec<u32> {
    fn root(of: &mut [u32], mut i: u32) -> u32 {
        while of[i as usize] != i {
            of[i as usize] = of[of[i as usize] as usize];
            i = of[i as usize];
        }
        i
    }
    let mut first = std::collections::HashMap::new();
    let mut of: Vec<u32> = mesh.positions.iter().enumerate().map(|(i, p)| *first.entry(p.map(f32::to_bits)).or_insert(i as u32)).collect();
    for t in mesh.indices.chunks_exact(3) {
        for i in 1..3 {
            let (a, b) = (root(&mut of, t[0]), root(&mut of, t[i]));
            of[a as usize] = b;
        }
    }
    (0..of.len() as u32).map(|i| root(&mut of, i)).collect()
}

/// The pieces a mesh is in, the largest first: how big each is along the
/// case's own axes, and where its middle is.
fn loose(mesh: &Mesh, frame: &Isometry) -> Vec<(Vec3, Vec3)> {
    let of = joined(mesh);
    let back = frame.inverse();
    let mut boxes: std::collections::HashMap<u32, (Vec3, Vec3)> = Default::default();
    for (i, p) in mesh.positions.iter().enumerate() {
        let p = back.apply(p.map(f64::from));
        let (lo, hi) = boxes.entry(of[i]).or_insert((p, p));
        for k in 0..3 {
            (lo[k], hi[k]) = (lo[k].min(p[k]), hi[k].max(p[k]));
        }
    }
    let mut out: Vec<(Vec3, Vec3)> = boxes.into_values().map(|(lo, hi)| (std::array::from_fn(|k| hi[k] - lo[k]), frame.apply(std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0)))).collect();
    let big = |s: &Vec3| s[0] * s[1] * s[2];
    out.sort_by(|a, b| big(&b.0).total_cmp(&big(&a.0)));
    out
}

fn spot(p: Vec3) -> String {
    format!("({}, {}, {})", say(p[0]), say(p[1]), say(p[2]))
}

fn own_bounds(mesh: &Mesh, frame: &Isometry) -> Option<(Vec3, Vec3)> {
    let back = frame.inverse();
    let mut out: Option<(Vec3, Vec3)> = None;
    for p in &mesh.positions {
        let p = back.apply(p.map(f64::from));
        let (lo, hi) = out.get_or_insert((p, p));
        for k in 0..3 {
            (lo[k], hi[k]) = (lo[k].min(p[k]), hi[k].max(p[k]));
        }
    }
    out
}

/// How far one thing would run into another that is already there, coming
/// down to its place from above: the most any of `there` stands over
/// `bottom`, and where.
fn in_the_way(bottom: &Heights, there: &Heights) -> Option<(f64, [f64; 2])> {
    let mut cells = 0;
    let mut worst: Option<(f64, [f64; 2])> = None;
    // `bottom` is a map of the thing turned over, so its y runs backwards.
    let rows = there.size[1];
    for j in 0..rows {
        for i in 0..there.size[0] {
            let (top, low) = (there.top[j * there.size[0] + i], -bottom.top[(rows - 1 - j) * there.size[0] + i]);
            // Nothing at either is infinitely far off.
            if top - low > SLACK {
                cells += 1;
                if worst.is_none_or(|(d, _)| top - low > d) {
                    worst = Some((top - low, there.point(i, j)));
                }
            }
        }
    }
    worst.filter(|_| cells >= FEW)
}

/// Whether everything can be lowered into its place: the parts into the
/// base, in some order, and the lid over them.
fn assembly(kernel: &Geometry, frame: &Isometry, parts: &[(String, Mesh)], printed: &[Printed], hooks: Option<&Mesh>, out: &mut Check) {
    let Some(base) = printed.iter().find(|p| p.name == BASE) else {
        if !parts.is_empty() {
            out.problems.push("the case is one closed piece, so nothing can be put in it: give it a lid".into());
        }
        return;
    };
    let lid = printed.iter().find(|p| p.name == LID);
    let all: Vec<&Mesh> = parts.iter().map(|p| &p.1).chain(printed.iter().map(|p| &p.mesh)).collect();
    let bounds: Vec<(Vec3, Vec3)> = all.iter().filter_map(|m| own_bounds(m, frame)).collect();
    let center = |k: usize| (bounds.iter().map(|b| b.0[k]).fold(f64::INFINITY, f64::min) + bounds.iter().map(|b| b.1[k]).fold(f64::NEG_INFINITY, f64::max)) / 2.0;
    // Off the round numbers that walls tend to lie on, and even round the
    // middle, so a map of the same things turned over has the same points.
    let middle = [center(0) + 0.037, center(1) + 0.043];
    let over = Isometry { turn: frame.turn, shift: frame.apply([middle[0], middle[1], 0.0]) };
    let steps: [f64; 2] = std::array::from_fn(|k| {
        let most = bounds.iter().map(|b| (b.0[k] - middle[k]).abs().max((b.1[k] - middle[k]).abs())).fold(0.0, f64::max);
        (most / CELL).ceil()
    });
    // Half a cell over, so rounding can't add a row to one and not the other.
    let (low, high) = (steps.map(|n| -n * CELL), steps.map(|n| (n - 0.5) * CELL));
    let top = |mesh: &Mesh| Heights::of(&[mesh], &over, low, high, CELL);
    let bottom = |mesh: &Mesh| Heights::of(&[mesh], &flipped(&over), low, high, CELL);
    let world = |p: [f64; 2]| {
        let w = over.apply([p[0], p[1], 0.0]);
        format!("near ({}, {}, {})", say(w[0]), say(w[1]), say(w[2]))
    };

    let base_top = top(&base.mesh);
    let maps: Vec<(Heights, Heights)> = parts.iter().map(|p| (top(&p.1), bottom(&p.1))).collect();
    for ((name, _), (_, low)) in parts.iter().zip(&maps) {
        if let Some((by, at)) = in_the_way(low, &base_top) {
            out.problems.push(format!("{name} can't be lowered into the base: {} mm of it is over the part, {}", say(by), world(at)));
        }
    }
    // One part goes in after another unless that one would be in its way.
    let after = |i: usize, j: usize| in_the_way(&maps[i].1, &maps[j].0).is_none();
    let n = parts.len();
    let free: Vec<Vec<bool>> = (0..n).map(|i| (0..n).map(|j| i == j || after(i, j)).collect()).collect();
    let mut left: Vec<usize> = (0..n).collect();
    while !left.is_empty() {
        // First, one that no other needs to be before.
        let next = left.iter().position(|&i| left.iter().all(|&j| i == j || free[j][i]));
        let i = match next {
            Some(at) => left.remove(at),
            None => {
                // Either they are in the same place, or each is hooked under
                // the other.
                let mut same = Vec::new();
                for (n, &i) in left.iter().enumerate() {
                    for &j in &left[n + 1..] {
                        let shared = fission_kernel::Kernel::mesh_overlap(kernel, &parts[i].1, &parts[j].1).unwrap_or(0.0);
                        if !(free[i][j] || free[j][i]) && shared > 0.05 {
                            same.push(format!("{} and {} are in the same place ({} mm³ of them): move one", parts[i].0, parts[j].0, say(shared)));
                        }
                    }
                }
                if same.is_empty() {
                    let names: Vec<&str> = left.iter().map(|&i| parts[i].0.as_str()).collect();
                    same.push(format!("{} hold each other, so they can't be lowered in one after another", names.join(" and ")));
                }
                out.problems.extend(same);
                break;
            }
        };
        out.order.push(parts[i].0.clone());
    }
    if let Some(lid) = lid {
        let low = bottom(&lid.mesh);
        for ((name, _), (high, _)) in parts.iter().zip(&maps) {
            if let Some((by, at)) = in_the_way(&low, high) {
                out.problems.push(format!("the lid can't be put on: it is {} mm lower than the top of {name}, {}", say(by), world(at)));
            }
        }
        let mut base_top = base_top;
        if let Some(hooks) = hooks {
            // A hook bends to pass what it catches under, which is less than
            // half of it.
            let own = top(hooks);
            let at: Vec<usize> = (0..own.top.len()).filter(|i| own.top[*i].is_finite()).collect();
            let rows = own.size[1];
            let under = |i: usize| -low.top[(rows - 1 - i / own.size[0]) * own.size[0] + i % own.size[0]];
            let caught = at.iter().filter(|i| base_top.top[**i] - under(**i) > SLACK).count();
            if 2 * caught < at.len() {
                at.iter().for_each(|i| base_top.top[*i] = f64::NEG_INFINITY);
            }
        }
        if let Some((by, at)) = in_the_way(&low, &base_top) {
            out.problems.push(format!("the lid can't be put on: {} mm of the base is in its way, {}", say(by), world(at)));
        }
    }
}
