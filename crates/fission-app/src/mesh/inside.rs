//! The inside of a mesh from a file: hollowed to a wall, and whether parts
//! fit in it, at which scale and turned which way. Worked out in the
//! kernel's process, on the design's own bodies.

use fission_field::Field;
use fission_kernel::{Kernel as _, Mesh, SceneReport};
use fission_model::scene::Node;
use fission_model::{Body, Document, FeatureKind, Knob, Num, Parameter, Quantity, Scene};
use fission_parts::Placement;
use serde::{Deserialize, Serialize};

use super::lattice::Lattice;
use crate::app::{Geometry, Solid};
use crate::enclosure::check::{everywhere, sample, thickness};
use crate::enclosure::{along, body_named, dot, mesh_of, say, tidy, title, Vec3};
use crate::worker::Printed;

/// What the kernel's process is asked for.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Task {
    Hollow(Hollow),
    Fit(Fit),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Answer {
    Hollow { doc: String, found: Hollowed },
    Fit { doc: Option<String>, found: Fitted },
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Hollow {
    /// A body of the design; none: its only mesh.
    pub body: Option<String>,
    pub wall: Option<f64>,
    pub cell: Option<f64>,
    pub replace: bool,
}

/// How the parts may be turned to make them fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Turns {
    None,
    Yaw,
    Square,
    Any,
}

impl Turns {
    pub fn parse(text: &str) -> Result<Turns, String> {
        match text.to_ascii_lowercase().as_str() {
            "none" => Ok(Turns::None),
            "yaw" => Ok(Turns::Yaw),
            "square" => Ok(Turns::Square),
            "any" => Ok(Turns::Any),
            _ => Err(format!("--turns is none, yaw, square or any, not '{text}'")),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Fit {
    pub body: Option<String>,
    /// None: every library part.
    pub parts: Vec<String>,
    /// Not given: what a case's knobs say, else 2 and 0.5.
    pub wall: Option<f64>,
    pub clearance: Option<f64>,
    pub turns: Turns,
    pub apply: bool,
}

const WALL: f64 = 2.0;
const CLEARANCE: f64 = 0.5;
/// A wall thinner than this hardly prints: two lines of a common nozzle.
const PRINTABLE: f64 = 0.8;

/// The body the work is on: the one named, or the only mesh from a file.
fn the_body<'a>(doc: &Document, bodies: &'a [Body<Solid>], name: Option<&str>) -> Result<(&'a Body<Solid>, String), String> {
    let body = match name {
        Some(name) => body_named(doc, bodies, name)?,
        None => {
            let from_file = |b: &&Body<Solid>| matches!(doc.features.get(b.created_by).map(|f| &f.kind), Some(FeatureKind::ImportMesh { .. }));
            let mut all = bodies.iter().filter(from_file);
            match (all.next(), all.next()) {
                (Some(one), None) => one,
                (None, _) => return Err("the design has no mesh in it: put one there with fission-app mesh add, or name a body with --body".into()),
                _ => return Err(format!("the design has more than one mesh: say which with --body ({})", bodies.iter().filter(from_file).map(|b| b.name.as_str()).collect::<Vec<_>>().join(", "))),
            }
        }
    };
    if body.part.is_some() {
        return Err(format!("{} is a library part, not something to hollow", body.name));
    }
    Ok((body, crate::enclosure::lasting_name(doc, bodies, body)))
}

/// A body's distance.
fn distance_of(kernel: &Geometry, body: &Body<Solid>) -> Result<Field, String> {
    match body.solid.field() {
        Some(field) => Ok(field.clone()),
        None => Field::sampled(&mesh_of(kernel, body)?, 0.0),
    }
}

fn spot(p: Vec3) -> String {
    format!("({}, {}, {})", say(p[0]), say(p[1]), say(p[2]))
}

// ---- hollowing ----

/// A room of a hollow with no way to the others.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pocket {
    /// In mm³.
    pub volume: f64,
    pub at: Vec3,
    pub size: Vec3,
}

/// Somewhere the mesh is thinner than can be printed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thin {
    pub at: Vec3,
    pub thick: f64,
}

/// A hollow mesh, measured.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Hollowed {
    pub body: String,
    pub wall: f64,
    pub closed: bool,
    /// The least from the hollow's surface to the outside, as meshed, and
    /// where.
    pub thinnest: Option<Thin>,
    /// How much of its inside is hollow now, 0 to 1.
    pub hollow: f64,
    /// The largest first, and how many more there are under a cubic mm.
    pub pockets: Vec<Pocket>,
    pub specks: usize,
    /// Where the mesh itself is too thin to print, one for each place, the
    /// thinnest first; `thin_share`: how much of its surface that is.
    pub thin: Vec<Thin>,
    pub thin_share: f64,
    /// How much of its surface is over solid material, being less than two
    /// walls thick.
    pub solid_share: f64,
    /// What became of the outside, and the meshed result.
    pub outside: String,
    pub summary: String,
    pub knob: String,
    /// What the design's own steps had to say.
    pub notes: Vec<String>,
}

impl Hollowed {
    pub fn describe(&self) -> String {
        let mut out = vec![format!("{} hollowed to a {} mm wall: {}% of its inside is air", self.body, say(self.wall), (self.hollow * 100.0).round())];
        if let Some(t) = &self.thinnest {
            out.push(format!("  wall: at least {} mm, measured (thinnest at {})", say(t.thick), spot(t.at)));
        }
        if self.solid_share > 0.005 {
            out.push(format!("  stays solid under {}% of its surface, where it is thinner than two walls", (self.solid_share * 100.0).round().max(1.0)));
        }
        if let Some(first) = self.thin.first() {
            let share = if self.thin_share < 0.001 { "under 0.1".into() } else { say((self.thin_share * 1000.0).round() / 10.0) };
            out.push(format!("  TOO THIN to print in {} (under {PRINTABLE} mm, {share}% of its surface): thinnest {} mm at {}", places(self.thin.len()), say(first.thick), spot(first.at)));
            out.extend(self.thin.iter().skip(1).take(4).map(|t| format!("    {} mm at {}", say(t.thick), spot(t.at))));
        }
        match &self.pockets[..] {
            [] => out.push("  nothing is hollow: it is nowhere thicker than two walls".into()),
            [_] => out.push("  the hollow is all one space".into()),
            all => {
                out.push(format!("  the hollow is in {} separate pockets:", all.len()));
                out.extend(all.iter().take(6).map(|p| format!("    {} cm³ round {}, {} x {} x {} mm", say(p.volume / 1000.0), spot(p.at), say(p.size[0]), say(p.size[1]), say(p.size[2]))));
                if all.len() > 6 {
                    out.push(format!("    and {} smaller", all.len() - 6));
                }
            }
        }
        if self.specks > 0 {
            out.push(format!("  and in {} too small to matter, under a cubic mm", places(self.specks)));
        }
        if !self.pockets.is_empty() {
            out.push("  the hollow has no way out: cut one if it is to be reached, or for resin or powder to drain".into());
        }
        out.extend(self.notes.iter().map(|n| format!("  note: {n}")));
        out.extend([format!("  {}", self.outside), format!("  {}", self.summary), format!("  the wall is the knob {}", self.knob)].into_iter().filter(|l| l.len() > 2));
        out.join("\n")
    }
}

fn places(n: usize) -> String {
    if n == 1 { "1 place".into() } else { format!("{n} places") }
}

const HOLLOW_WALL: &str = "hollow_wall";

/// The design with the hollow body for its scene, before it is meshed.
pub fn hollow(doc: &Document, bodies: &[Body<Solid>], task: &Hollow) -> Result<Document, String> {
    let (_, name) = the_body(doc, bodies, task.body.as_deref())?;
    let shell = |wall: Num| Node::Shell { node: Box::new(Node::Body(name.clone())), thickness: wall };
    let mut doc = doc.clone();
    let own = |s: &Scene| s.pieces.is_empty() && (s.root == Scene::default().root || matches!(&s.root, Node::Shell { thickness: Num::Expr(e), .. } if e == HOLLOW_WALL));
    if doc.scene.as_ref().is_some_and(|s| !own(s)) && !task.replace {
        return Err("the design already has a scene, which this would replace: --replace does that".into());
    }
    let wall = task.wall;
    if wall.is_some_and(|w| w < 0.4) {
        return Err(format!("a {} mm wall can't be printed", say(wall.unwrap())));
    }
    let knob = |wall: f64| Knob { label: "Wall".into(), min: 0.8f64.min(wall), max: 10f64.max(wall), step: 0.1, group: "Hollow".into() };
    match doc.parameters.iter_mut().find(|p| p.name == HOLLOW_WALL) {
        Some(p) => {
            if let Some(wall) = wall {
                (p.expression, p.knob) = (format!("{} mm", tidy(wall)), Some(knob(wall)));
            }
        }
        None => {
            let wall = wall.unwrap_or(WALL);
            doc.parameters.push(Parameter { name: HOLLOW_WALL.into(), expression: format!("{} mm", tidy(wall)), quantity: Quantity::Length, comment: String::new(), knob: Some(knob(wall)) });
        }
    }
    let was = doc.scene.take().unwrap_or_default();
    let cell = task.cell.map(|c| Num::Value(tidy(c.clamp(0.05, 5.0)))).unwrap_or_else(|| if was.cell == Num::ZERO { Num::Value(0.5) } else { was.cell.clone() });
    doc.scene = Some(Scene { cell, root: shell(Num::Expr(HOLLOW_WALL.into())), pieces: vec![], ..was });
    Ok(doc)
}

/// What came of [`hollow`], measured on the meshed result.
pub fn hollowed(kernel: &Geometry, doc: &Document, bodies: &[Body<Solid>], task: &Hollow, printed: &[Printed]) -> Result<Hollowed, String> {
    let (body, name) = the_body(doc, bodies, task.body.as_deref())?;
    let wall = doc.knob(HOLLOW_WALL)?.value.ok_or("the wall's knob has no value")?;
    let [whole] = printed else { return Err("a hollow body is one piece".into()) };
    let outside = distance_of(kernel, body)?;
    let mut out = Hollowed { body: name, wall: tidy(wall), closed: whole.report.closed, summary: crate::worker::scene_summary(&whole.mesh, &SceneReport { sculpt: None, ..whole.report.clone() }), knob: HOLLOW_WALL.into(), ..Default::default() };
    out.outside = outside_line(&whole.report);

    // The hollow's own surface: what of the result is well inside the body.
    let shells = shells(&whole.mesh);
    let points: Vec<Vec3> = whole.mesh.positions.iter().map(|p| p.map(f64::from)).collect();
    let mut rooms = Vec::new();
    for shell in shells.iter().filter(|s| s.volume < 0.0) {
        let step = shell.corners.len().div_ceil(60_000).max(1);
        let at: Vec<Vec3> = shell.corners.iter().step_by(step).map(|&i| points[i as usize]).collect();
        let depth = everywhere(&at, |p| -outside.eval(p));
        // One of the body's own cavities is on its surface, not under it.
        let Some((i, least)) = depth.iter().copied().enumerate().min_by(|a, b| a.1.total_cmp(&b.1)).filter(|(_, d)| *d > 0.25 * wall) else { continue };
        if out.thinnest.as_ref().is_none_or(|t| least < t.thick) {
            out.thinnest = Some(Thin { at: at[i].map(tidy), thick: tidy(least) });
        }
        rooms.push(Pocket { volume: tidy(-shell.volume), at: std::array::from_fn(|k| tidy((shell.lo[k] + shell.hi[k]) / 2.0)), size: std::array::from_fn(|k| tidy(shell.hi[k] - shell.lo[k])) });
    }
    rooms.sort_by(|a, b| b.volume.total_cmp(&a.volume));
    let air: f64 = rooms.iter().map(|r| r.volume).sum();
    out.hollow = air / (air + whole.mesh.volume).max(1e-9);
    // Under a cubic millimetre there is no room to speak of.
    let all = rooms.len();
    rooms.retain(|r| r.volume >= 1.0);
    out.specks = all - rooms.len();
    out.pockets = rooms;

    // How thick the body itself is, straight in from its surface.
    let (at, ways) = inward(&mesh_of(kernel, body)?, 40_000);
    let thick = everywhere(&at, |p| thickness(&outside, p, ways[&p.map(f64::to_bits)], 2.0 * wall + 1.0));
    out.solid_share = thick.iter().filter(|t| **t < 2.0 * wall).count() as f64 / thick.len().max(1) as f64;
    // Straight in near a crease comes out at once, thick as it is there: what
    // is thin has nothing deep near it either.
    let thin: Vec<usize> = (0..at.len()).filter(|&i| thick[i] < PRINTABLE).collect();
    let middles: Vec<Vec3> = thin.iter().map(|&i| along(at[i], ways[&at[i].map(f64::to_bits)], thick[i] / 2.0)).collect();
    let deepest = everywhere(&middles, |p| deep_near(&outside, p));
    let mut thin: Vec<(usize, f64)> = thin.into_iter().zip(deepest).filter(|(_, d)| 2.0 * d < PRINTABLE).map(|(i, d)| (i, thick[i].max(2.0 * d))).collect();
    out.thin_share = thin.len() as f64 / at.len().max(1) as f64;
    thin.sort_by(|a, b| a.1.total_cmp(&b.1));
    // One for each place, not for each triangle of it.
    const APART: f64 = 5.0;
    for (i, thick) in thin {
        if out.thin.iter().all(|t| fission_kernel::dist(t.at, at[i]) > APART) {
            out.thin.push(Thin { at: at[i].map(tidy), thick: tidy(thick) });
        }
    }
    Ok(out)
}

/// The deepest place reached from `p` by going the way that leads deeper,
/// no further than a wall that prints is thick.
fn deep_near(solid: &Field, mut p: Vec3) -> f64 {
    let mut best: f64 = 0.0;
    for _ in 0..8 {
        let (d, way) = solid.look(p);
        best = best.max(-d);
        p = along(p, way, -0.1);
    }
    best
}

fn outside_line(report: &SceneReport) -> String {
    report.sculpt.as_ref().map_or(String::new(), |s| s.line())
}

/// Places on a mesh's surface, and the way in from each.
#[allow(clippy::type_complexity)]
fn inward(mesh: &Mesh, most: usize) -> (Vec<Vec3>, std::collections::HashMap<[u64; 3], Vec3>) {
    let faces: Vec<(Vec3, Vec3)> = mesh.indices.chunks_exact(3).filter_map(|t| crate::enclosure::check::face(mesh, t)).collect();
    let step = faces.len().div_ceil(most).max(1);
    let faces: Vec<_> = faces.into_iter().step_by(step).collect();
    (faces.iter().map(|f| f.0).collect(), faces.iter().map(|(p, n)| (p.map(f64::to_bits), n.map(|x| -x))).collect())
}

/// A closed surface of a mesh.
struct Shell {
    corners: Vec<u32>,
    /// Negative round a hollow.
    volume: f64,
    lo: Vec3,
    hi: Vec3,
}

fn shells(mesh: &Mesh) -> Vec<Shell> {
    let (of, points) = (crate::enclosure::check::joined(mesh), &mesh.positions);
    let mut out: std::collections::BTreeMap<u32, Shell> = Default::default();
    for (i, p) in points.iter().enumerate() {
        let p = p.map(f64::from);
        let shell = out.entry(of[i]).or_insert(Shell { corners: vec![], volume: 0.0, lo: p, hi: p });
        shell.corners.push(i as u32);
        for k in 0..3 {
            (shell.lo[k], shell.hi[k]) = (shell.lo[k].min(p[k]), shell.hi[k].max(p[k]));
        }
    }
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|i| points[t[i] as usize].map(f64::from));
        let cross = [b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]];
        out.get_mut(&of[t[0] as usize]).unwrap().volume += dot(a, cross) / 6.0;
    }
    out.into_values().collect()
}

// ---- fitting parts in ----

/// A part against the inside of the wall.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartFit {
    pub name: String,
    /// The least from it to the outside of the mesh. Negative: how far it
    /// pokes out.
    pub depth: f64,
    /// Where that is.
    pub at: Vec3,
    /// How much more there would have to be (0: it fits).
    pub short: f64,
}

/// A way to make the parts fit: the mesh grown, and the parts moved.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Way {
    /// "moved", "turned about Z", ...
    pub how: String,
    /// Times the size it is now.
    pub scale: f64,
    /// How large the mesh is then.
    pub size: Vec3,
    /// The parts' turn, as degrees about X, then Y, then Z, about the middle
    /// of them, and their shift.
    pub turn: Vec3,
    pub shift: Vec3,
    /// The least from any part to the outside then, measured.
    pub depth: f64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Fitted {
    pub body: String,
    pub size: Vec3,
    pub wall: f64,
    pub clearance: f64,
    /// Everything fits as it is.
    pub fits: bool,
    pub parts: Vec<PartFit>,
    /// Ways to make them fit, each allowing more than the one before.
    pub ways: Vec<Way>,
    pub notes: Vec<String>,
}

impl Fitted {
    /// The smallest scale; of two as good as each other the simpler.
    pub fn best(&self) -> Option<&Way> {
        let least = self.ways.iter().map(|w| w.scale).fold(f64::INFINITY, f64::min);
        self.ways.iter().find(|w| w.scale <= least * 1.02)
    }

    pub fn describe(&self) -> String {
        let need = self.wall + self.clearance;
        let [x, y, z] = self.size.map(say);
        let mut out = vec![format!("{} ({x} x {y} x {z} mm), with a {} mm wall and {} mm of clearance:", self.body, say(self.wall), say(self.clearance))];
        for p in &self.parts {
            out.push(if p.short <= 0.0 {
                format!("  {} fits: at least {} mm from the outside", p.name, say(p.depth))
            } else if p.depth < 0.0 {
                format!("  {} POKES OUT by {} mm at {}, and needs {} mm more there", p.name, say(-p.depth), spot(p.at), say(p.short))
            } else if p.depth < self.wall {
                format!("  {} goes {} mm into the wall at {}, and needs {} mm more there", p.name, say(self.wall - p.depth), spot(p.at), say(p.short))
            } else {
                format!("  {} has {} mm of clearance at {}, not {}", p.name, say(p.depth - self.wall), spot(p.at), say(self.clearance))
            });
        }
        out.extend(self.notes.iter().map(|n| format!("  note: {n}")));
        if self.fits {
            out.push("everything fits".into());
            return out.join("\n");
        }
        if self.ways.is_empty() {
            out.push(format!("no way was found to put them {} mm inside it, even at {LARGEST} times the size", say(need)));
            return out.join("\n");
        }
        out.push("the smallest it can be for them to fit:".into());
        for w in &self.ways {
            let [x, y, z] = w.size.map(say);
            let turn = if w.turn.iter().any(|t| t.abs() > 0.05) { format!(", turned {}", spot(w.turn)) } else { String::new() };
            let shift = if w.shift.iter().any(|t| t.abs() > 0.005) { format!(", shifted {}", spot(w.shift)) } else { String::new() };
            let best = if self.best().is_some_and(|b| std::ptr::eq(b, w)) { "  <- best" } else { "" };
            let grown = if w.scale == 1.0 { "at this size".to_string() } else { format!("{} times this size ({x} x {y} x {z} mm)", say(w.scale)) };
            out.push(format!("  {}: {grown}{turn}{shift}{best}", w.how));
        }
        out.join("\n")
    }
}

/// The largest scale tried.
const LARGEST: f64 = 20.0;
/// And the smallest: for parts that lie outside a mesh with room to spare,
/// moving them is enough, and there is no telling how small it was meant.
const SMALLEST: f64 = 1.0;

/// Parts as points about their middle, and the mesh as distances about the
/// place it grows from.
struct Search {
    /// Which way out and how far, at a scale of 1.
    outside: Field,
    rough: Lattice,
    /// The place that stays where it is when the mesh is scaled.
    base: Vec3,
    /// The middle of the parts, and their points from there: a few, some
    /// and many, each spread well.
    middle: Vec3,
    few: Vec<Vec3>,
    some: Vec<Vec3>,
    many: Vec<Vec3>,
    /// How deep each has to be.
    need: f64,
}

/// A turn of the parts about their middle, and where that is.
#[derive(Clone, Copy, Debug)]
struct Pose {
    turn: [Vec3; 3],
    at: Vec3,
}

/// What a pose is tried on: a few points on the lattice, or on the mesh
/// itself some of them, or many.
#[derive(Clone, Copy, PartialEq)]
enum On {
    Lattice,
    Some,
    Many,
}

impl Search {
    /// How far a point is from the outside at this scale, and the way there.
    fn look(&self, p: Vec3, scale: f64, rough: bool) -> (f64, Vec3) {
        let own = std::array::from_fn(|k| (p[k] - self.base[k]) / scale + self.base[k]);
        let (d, way) = if rough { self.rough.look(own) } else { self.outside.look(own) };
        (d * scale, way)
    }

    /// Shift the pose until every point is deep enough: each step takes it
    /// the way the points that aren't have to go. None if it doesn't get
    /// there. `spare`: how much deeper than needed it has to be.
    fn settle(&self, mut pose: Pose, scale: f64, on: On, spare: f64) -> Option<Pose> {
        let rough = on == On::Lattice;
        let points = match on {
            On::Lattice => &self.few,
            On::Some => &self.some,
            On::Many => &self.many,
        };
        let place = Placement { turn: pose.turn, by: [0.0; 3] };
        let turned: Vec<Vec3> = points.iter().map(|p| place.dir(*p)).collect();
        let mut best = f64::INFINITY;
        let mut stuck = 0;
        for _ in 0..70 {
            let look = |p: Vec3| self.look(std::array::from_fn(|k| p[k] + pose.at[k]), scale, rough);
            let seen: Vec<(f64, Vec3)> = if rough { turned.iter().map(|p| look(*p)).collect() } else { everywhere(&turned, look) };
            let worst = seen.iter().map(|s| s.0).fold(f64::NEG_INFINITY, f64::max) + self.need + spare;
            if worst <= 0.0 {
                return Some(pose);
            }
            stuck = if worst < best - 0.01 * best.abs().min(1.0) { 0 } else { stuck + 1 };
            best = best.min(worst);
            if stuck > 20 {
                return None;
            }
            // Those worst off count most, so opposite sides end up even.
            let (mut push, mut weight) = ([0.0; 3], 0.0);
            for (d, way) in &seen {
                let short = d + self.need + spare;
                if short > 0.0 {
                    let w = (short / worst).powi(4);
                    weight += w;
                    for k in 0..3 {
                        push[k] -= w * short * way[k];
                    }
                }
            }
            for k in 0..3 {
                pose.at[k] += 1.4 * push[k] / weight;
            }
        }
        None
    }

    /// Somewhere to put parts turned so, at this scale.
    fn place(&self, turn: [Vec3; 3], scale: f64, spare: f64) -> Option<Pose> {
        let here = std::iter::once(self.middle).chain(self.rough.deepest().iter().map(|p| std::array::from_fn(|k| (p[k] - self.base[k]) * scale + self.base[k])));
        let mut starts = here;
        starts.find_map(|at| self.settle(Pose { turn, at }, scale, On::Lattice, spare))
    }

    /// The smallest scale up to `most` at which there is room for one of
    /// these turns, found on the lattice.
    fn smallest(&self, turns: &[[Vec3; 3]], most: f64) -> Option<(f64, Pose)> {
        // Each thread shrinks its own best, and turns that don't fit at the
        // best so far aren't looked at any closer.
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
        let next = std::sync::atomic::AtomicUsize::new(0);
        let best = std::sync::Mutex::new((most, None::<Pose>));
        std::thread::scope(|s| {
            for _ in 0..threads.min(turns.len()) {
                s.spawn(|| loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(turn) = turns.get(i) else { break };
                    let (limit, found) = *best.lock().unwrap();
                    // It has to be worth something to be taken instead.
                    let high = if found.is_some() { limit * 0.995 } else { limit };
                    if high < SMALLEST && found.is_some() {
                        continue;
                    }
                    let Some(mut pose) = self.place(*turn, high.max(SMALLEST), 0.0) else { continue };
                    let (mut low, mut high) = (SMALLEST, high.max(SMALLEST));
                    if let Some(p) = self.place(*turn, low, 0.0) {
                        (pose, high) = (p, low);
                    }
                    while high / low > 1.002 {
                        let mid = (low * high).sqrt();
                        // From where it fitted before, as well as afresh.
                        let near = Pose { at: std::array::from_fn(|k| (pose.at[k] - self.base[k]) * mid / high + self.base[k]), ..pose };
                        match self.settle(near, mid, On::Lattice, 0.0).or_else(|| self.place(*turn, mid, 0.0)) {
                            Some(p) => (pose, high) = (p, mid),
                            None => low = mid,
                        }
                    }
                    let mut best = best.lock().unwrap();
                    if best.1.is_none() || high < best.0 {
                        *best = (high, Some(pose));
                    }
                });
            }
        });
        let (scale, pose) = best.into_inner().unwrap();
        pose.map(|p| (scale, p))
    }

    /// The same, closer: on the mesh itself, with all the points.
    fn closer(&self, scale: f64, pose: Pose) -> Option<(f64, Pose)> {
        // A little over what is needed, as the design keeps few decimals.
        const SPARE: f64 = 0.01;
        let to = |pose: Pose, from: f64, scale: f64| Pose { at: std::array::from_fn(|k| (pose.at[k] - self.base[k]) * scale / from + self.base[k]), ..pose };
        let (mut high, mut at) = (scale, None);
        for _ in 0..12 {
            at = self.settle(to(pose, scale, high), high, On::Some, SPARE);
            if at.is_some() {
                break;
            }
            high *= 1.01;
        }
        let mut at = at?;
        let mut low = (high * 0.97).max(SMALLEST);
        if let Some(p) = self.settle(to(at, high, low), low, On::Some, SPARE) {
            (at, high) = (p, low);
        }
        while high / low > 1.001 {
            let mid = (low * high).sqrt();
            match self.settle(to(at, high, mid), mid, On::Some, SPARE) {
                Some(p) => (at, high) = (p, mid),
                None => low = mid,
            }
        }
        // Rounded up, to be read and typed.
        let round = (high * 100.0 - 1e-6).ceil() / 100.0;
        // With every point, which some may have left out.
        (0..10).map(|i| round + 0.01 * i as f64).find_map(|s| Some((s, self.settle(to(at, high, s), s, On::Many, SPARE)?)))
    }
}

/// Every `step` degrees about Z, after each of `stands`.
fn yaws(stands: &[[Vec3; 3]], step: usize) -> Vec<[Vec3; 3]> {
    let one = |stand: &[Vec3; 3], yaw: usize| Placement { turn: *stand, by: [0.0; 3] }.then(&Placement::new([0.0; 3], [0.0, 0.0, yaw as f64])).turn;
    stands.iter().flat_map(|s| (0..360).step_by(step).map(move |yaw| one(s, yaw))).collect()
}

/// The six sides something can stand on.
fn sides() -> Vec<[Vec3; 3]> {
    [[0.0, 0.0, 0.0], [90.0, 0.0, 0.0], [-90.0, 0.0, 0.0], [180.0, 0.0, 0.0], [0.0, 90.0, 0.0], [0.0, -90.0, 0.0]].map(|t| Placement::new([0.0; 3], t).turn).to_vec()
}

/// Turns spread evenly over all there are: a spiral of ways up, each turned
/// round.
fn all_ways() -> Vec<[Vec3; 3]> {
    const UPS: usize = 90;
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    let stands: Vec<[Vec3; 3]> = (0..UPS)
        .map(|i| {
            let z = 1.0 - (2 * i + 1) as f64 / UPS as f64;
            let (r, a) = ((1.0 - z * z).sqrt(), golden * i as f64);
            Placement::new([0.0; 3], Placement::stand([r * a.cos(), r * a.sin(), z])).turn
        })
        .collect();
    yaws(&stands, 20)
}

/// Points far apart from each other, at most `count`, the furthest out first.
fn spread(points: &[Vec3], count: usize) -> Vec<Vec3> {
    let Some(first) = points.iter().copied().max_by(|a, b| dot(*a, *a).total_cmp(&dot(*b, *b))) else { return vec![] };
    let away = |p: Vec3, q: Vec3| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f64>();
    let mut out = vec![first];
    let mut near: Vec<f64> = points.iter().map(|p| away(*p, first)).collect();
    while out.len() < count.min(points.len()) {
        let (i, far) = near.iter().copied().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        if far <= 0.0 {
            break;
        }
        out.push(points[i]);
        near.iter_mut().zip(points).for_each(|(n, p)| *n = n.min(away(*p, points[i])));
    }
    out
}

/// The design with the mesh scaled and the parts moved, if asked for and if
/// need be, and how they fit.
pub fn fit(kernel: &Geometry, doc: &Document, bodies: &[Body<Solid>], task: &Fit) -> Result<(Option<Document>, Fitted), String> {
    let (body, name) = the_body(doc, bodies, task.body.as_deref())?;
    let parts: Vec<&Body<Solid>> = match &task.parts[..] {
        [] => bodies.iter().filter(|b| b.part.is_some()).collect(),
        names => names.iter().map(|n| body_named(doc, bodies, n)).collect::<Result<_, _>>()?,
    };
    if parts.is_empty() {
        return Err("the design has no library parts to fit in: place them first (fission-app parts place), or name bodies with --parts".into());
    }
    if parts.iter().any(|p| std::ptr::eq(*p, body)) {
        return Err(format!("{} can't be fitted into itself", body.name));
    }
    // What a case already there was made with.
    let known = |knob: &str| doc.knob(knob).ok().and_then(|k| k.value);
    let wall = task.wall.or_else(|| known(crate::enclosure::WALL)).or_else(|| known(HOLLOW_WALL)).unwrap_or(WALL);
    let clearance = task.clearance.or_else(|| known(crate::enclosure::CLEARANCE)).unwrap_or(CLEARANCE);
    let need = wall + clearance;
    let outside = distance_of(kernel, body)?;
    let (lo, hi) = kernel.bounds(&body.solid).map_err(|e| e.to_string())?.ok_or("the mesh is empty")?;
    let size: Vec3 = std::array::from_fn(|k| hi[k] - lo[k]);
    let mut out = Fitted { body: title(body, &name), size: size.map(tidy), wall: tidy(wall), clearance: tidy(clearance), ..Default::default() };

    let mut points = Vec::new();
    for part in &parts {
        let own = sample(&mesh_of(kernel, part)?, 20_000);
        let d = everywhere(&own, |p| outside.eval(p));
        let (i, d) = d.iter().copied().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).ok_or_else(|| format!("{} is empty", part.name))?;
        let lasting = crate::enclosure::lasting_name(doc, bodies, part);
        out.parts.push(PartFit { name: title(part, &lasting), depth: tidy(-d), at: own[i].map(tidy), short: if d + need > 1e-3 { tidy(d + need) } else { 0.0 } });
        points.extend(own);
    }
    out.fits = out.parts.iter().all(|p| p.short <= 0.0);
    if out.fits {
        return Ok((None, out));
    }

    let (mut plo, mut phi) = (points[0], points[0]);
    for p in &points {
        for k in 0..3 {
            (plo[k], phi[k]) = (plo[k].min(p[k]), phi[k].max(p[k]));
        }
    }
    let middle: Vec3 = std::array::from_fn(|k| (plo[k] + phi[k]) / 2.0);
    // Scaling keeps in place what the feature puts at `at`.
    let feature = &doc.features[body.created_by].kind;
    let base = if let FeatureKind::ImportMesh { at, .. } = feature { *at } else { std::array::from_fn(|k| if k < 2 { (lo[k] + hi[k]) / 2.0 } else { lo[k] }) };
    let own: Vec<Vec3> = points.iter().map(|p| std::array::from_fn(|k| p[k] - middle[k])).collect();
    let many = spread(&own, 4000);
    let search = Search { rough: Lattice::of(&outside, lo, hi), outside, base, middle, few: many[..many.len().min(400)].to_vec(), some: many[..many.len().min(800)].to_vec(), many, need };

    let still = Placement::IDENTITY.turn;
    // As they lie, and each kind of turn, up to what is allowed.
    let mut classes: Vec<(&str, Vec<[Vec3; 3]>)> = vec![("moved, not turned", vec![still])];
    if task.turns != Turns::None {
        classes.push(("turned about Z", yaws(&[still], 5)));
    }
    if matches!(task.turns, Turns::Square | Turns::Any) {
        classes.push(("turned onto another side", yaws(&sides(), 15)));
    }
    if task.turns == Turns::Any {
        classes.push(("turned any way at all", all_ways()));
    }
    // Where they are, with the mesh only scaled.
    if let Some(way) = in_place(&search, &size) {
        out.ways.push(way);
    }
    for (how, turns) in classes {
        let most = out.ways.iter().map(|w| w.scale).fold(LARGEST, f64::min);
        let Some((scale, pose)) = search.smallest(&turns, most).and_then(|(s, p)| search.closer(s, p)) else { continue };
        // Not worth a line if it is no better than something simpler.
        if out.ways.iter().any(|w| w.scale <= scale) {
            continue;
        }
        out.ways.push(search.way(how, scale, pose, &size));
    }
    let applied = match out.best().filter(|_| task.apply) {
        Some(way) => Some(apply(doc, body, &parts, way, middle)?),
        None => None,
    };
    Ok((applied, out))
}

impl Search {
    fn way(&self, how: &str, scale: f64, pose: Pose, size: &Vec3) -> Way {
        let place = Placement { turn: pose.turn, by: pose.at };
        let worst = everywhere(&self.many, |p| self.look(place.point(p), scale, false).0).into_iter().fold(f64::NEG_INFINITY, f64::max);
        Way {
            how: how.into(),
            scale,
            size: size.map(|c| tidy(c * scale)),
            turn: place.angles().map(tidy),
            shift: std::array::from_fn(|k| tidy(pose.at[k] - self.middle[k])),
            depth: tidy(-worst),
        }
    }
}

/// The smallest scale at which the parts fit where they are, if any does.
fn in_place(search: &Search, size: &Vec3) -> Option<Way> {
    let pose = Pose { turn: Placement::IDENTITY.turn, at: search.middle };
    let fits = |scale: f64| {
        let d = everywhere(&search.many, |p| search.look(along(search.middle, p, 1.0), scale, false).0);
        d.into_iter().all(|d| d + search.need <= 0.0)
    };
    // Growing it can carry a hollow past them, so it is tried step by step.
    let mut scale = 1.0;
    while !fits(scale) {
        scale *= 1.02;
        if scale > LARGEST {
            return None;
        }
    }
    let (mut low, mut high) = (scale / 1.02, scale);
    while high / low > 1.001 {
        let mid = (low * high).sqrt();
        if fits(mid) { high = mid } else { low = mid }
    }
    let round = (high * 100.0 - 1e-6).ceil() / 100.0;
    Some(search.way("where they are", if fits(round) { round } else { high }, pose, size))
}

/// The design with the mesh scaled and the parts moved.
fn apply(doc: &Document, body: &Body<Solid>, parts: &[&Body<Solid>], way: &Way, middle: Vec3) -> Result<Document, String> {
    let mut doc = doc.clone();
    let index = body.created_by;
    if way.scale != 1.0 {
        let FeatureKind::ImportMesh { scale, .. } = &doc.features[index].kind else {
            return Err(format!("{} isn't a mesh from a file, so it can't be scaled here: change it where it is made, or put it in as a mesh", body.name));
        };
        let new = scale * way.scale;
        // Whatever the scale is worked out from is what has to change.
        let expr = doc.features[index].exprs.get("scale").cloned();
        match expr {
            None => doc.set_value(index, "scale", &format!("{new}"))?,
            Some(name) => match doc.parameters.iter_mut().find(|p| p.name == name && p.expression.trim().parse::<f64>().is_ok()) {
                Some(p) => {
                    p.expression = format!("{new}");
                    if let Some(knob) = &mut p.knob {
                        (knob.min, knob.max) = (knob.min.min(new), knob.max.max(new));
                    }
                }
                None => return Err(format!("the scale of {} is worked out from {name}: change that to come to {new}", doc.features[index].name)),
            },
        }
    }
    // About their middle, then shifted.
    let about = Placement::shift(middle.map(|c| -c)).then(&Placement::new([0.0; 3], way.turn)).then(&Placement::shift(std::array::from_fn(|k| middle[k] + way.shift[k])));
    let mut moved = std::collections::HashSet::new();
    for part in parts {
        if !moved.insert(part.created_by) || (way.turn == [0.0; 3] && way.shift == [0.0; 3]) {
            continue;
        }
        let name = doc.features[part.created_by].name.clone();
        let plain = part.part.as_ref().is_some_and(|p| p.places.len() == 1) && doc.features[part.created_by].exprs.is_empty();
        let FeatureKind::Part { at, turn, .. } = &mut doc.features[part.created_by].kind else {
            return Err(format!("{name} isn't a library part, so it isn't moved here: turn it by {} about {}, then shift it by {}", spot(way.turn), spot(middle), spot(way.shift)));
        };
        let was = Placement::new(*at, *turn);
        // A later Move would be done again on top of this.
        let same = part.part.as_ref().is_some_and(|p| p.places.first().is_some_and(|q| fission_kernel::dist(q.by, was.by) < 1e-6));
        if !(plain && same) {
            return Err(format!("{name} is moved or copied by a later step, or follows a parameter, so it isn't moved here: move the parts together by hand, turned {} about {}, then shifted {}", spot(way.turn), spot(middle), spot(way.shift)));
        }
        let new = was.then(&about);
        (*at, *turn) = (new.by.map(|c| (c * 1e6).round() / 1e6 + 0.0), new.angles().map(|c| (c * 1e6).round() / 1e6 + 0.0));
    }
    let problems = doc.apply_expressions();
    if let Some(p) = problems.first() {
        return Err(p.clone());
    }
    Ok(doc)
}
