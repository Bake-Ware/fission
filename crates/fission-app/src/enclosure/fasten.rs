//! Splitting the case in two, the lip that lines the halves up, and what
//! holds them shut: screws from the lid into captive nuts, or snap hooks.

use fission_model::scene::{Node, On, Profile, Shape};
use fission_model::{Num, OriginPlane};
use serde::{Deserialize, Serialize};

use super::openings::Corridor;
use super::{
    along, cut, dot, field, grow, intersect, mm, mm3, place, rod, say, tidy, union, uses, Maker, Options, Vec3, ABOVE, BELOW, CLEARANCE, IN_BASE, PARTS, SKIN, SPLIT, WALL, WAY_IN, WAY_UP,
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Fasten {
    /// Screws of this size ("M2.5") into nuts of it.
    Screws(String),
    Snaps,
    None,
}

impl Fasten {
    pub fn parse(text: &str) -> Result<Fasten, String> {
        match text {
            "none" => Ok(Fasten::None),
            "snap" | "snaps" => Ok(Fasten::Snaps),
            "screws" => Ok(Options::default().fasten),
            size => match Screw::named(size) {
                Some(s) => Ok(Fasten::Screws(s.name.into())),
                None => Err(format!("--fasten is screws, a size of screw ({}), snap or none, not '{text}'", SCREWS.map(|s| s.name).join(", "))),
            },
        }
    }
}

/// A machine screw and its nut (ISO 4762 heads, ISO 4032 nuts), in mm.
#[derive(Clone, Copy, Debug)]
pub struct Screw {
    pub name: &'static str,
    pub across: f64,
    /// A hole it passes through.
    pub clear: f64,
    pub head: f64,
    pub head_height: f64,
    pub nut: f64,
    pub nut_height: f64,
}

const SCREWS: [Screw; 4] = [
    Screw { name: "M2", across: 2.0, clear: 2.4, head: 3.8, head_height: 2.0, nut: 4.0, nut_height: 1.6 },
    Screw { name: "M2.5", across: 2.5, clear: 2.9, head: 4.5, head_height: 2.5, nut: 5.0, nut_height: 2.0 },
    Screw { name: "M3", across: 3.0, clear: 3.4, head: 5.5, head_height: 3.0, nut: 5.5, nut_height: 2.4 },
    Screw { name: "M4", across: 4.0, clear: 4.5, head: 7.0, head_height: 4.0, nut: 7.0, nut_height: 3.2 },
];

/// Lengths machine screws are sold in.
const LENGTHS: [f64; 13] = [4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0];

/// Round a printed hole, the play a head or a nut gets across.
const HEAD_PLAY: f64 = 0.6;
const NUT_PLAY: f64 = 0.3;
/// The least plastic round a hole, and what a screw sticks out of its nut.
const ROUND_HOLE: f64 = 1.2;
const PAST_NUT: f64 = 0.5;

impl Screw {
    pub fn named(name: &str) -> Option<Screw> {
        SCREWS.into_iter().find(|s| s.name.eq_ignore_ascii_case(name.trim()))
    }

    /// The largest that goes through a hole.
    pub fn through(diameter: f64) -> Option<Screw> {
        SCREWS.into_iter().rev().find(|s| s.across + 0.15 <= diameter + 1e-9)
    }

    /// The shortest sold that is at least `length`.
    pub fn at_least(length: f64) -> f64 {
        LENGTHS.into_iter().find(|l| *l >= length - 1e-9).unwrap_or(length.ceil())
    }

    /// The least radius of a post its head or its nut goes into.
    pub fn post(&self) -> f64 {
        ((self.nut + NUT_PLAY) / 3f64.sqrt()).max((self.head + HEAD_PLAY) / 2.0) + ROUND_HOLE
    }

    /// Exact cutters along z: the hole from `from` to `to`, the room for its
    /// head from there up, or for its nut.
    pub fn hole(&self, from: f64, to: f64) -> Node {
        Node::Exact(rod(mm(self.clear / 2.0), from, to - from))
    }

    pub fn head_room(&self, from: f64, to: f64) -> Node {
        Node::Exact(rod(mm((self.head + HEAD_PLAY) / 2.0), from, to - from))
    }

    pub fn nut_room(&self, from: f64, to: f64) -> Node {
        let profile = Profile::Hexagon { plane: OriginPlane::XY, offset: mm(from), center: [Num::ZERO, Num::ZERO], across: mm(self.nut + NUT_PLAY) };
        Node::Exact(Shape::Extrude { profile, distance: mm(to - from), symmetric: false, round: Num::ZERO })
    }
}

/// How the screws that hold the lid sit: what is clamped above the split
/// and below it, down to the nut.
struct Stack {
    screw: Screw,
    length: f64,
    lid: f64,
    base: f64,
}

impl Stack {
    fn of(screw: Screw) -> Stack {
        let lid = screw.across.max(2.4);
        let length = Screw::at_least(lid + 2.0 + screw.nut_height + PAST_NUT);
        Stack { screw, length, lid, base: length - lid - screw.nut_height - PAST_NUT }
    }
}

/// A hook of the lid's that catches in the base: what of its post is round
/// it, and how deep it goes.
mod snap {
    /// The hook's width, the thickness of its arm, how far it catches.
    pub const WIDE: f64 = 5.0;
    pub const THICK: f64 = 1.4;
    pub const CATCH: f64 = 0.9;
    pub const PLAY: f64 = 0.3;
    pub const ROUND: f64 = 1.2;
    /// Below where it catches.
    pub const TIP: f64 = 2.4;
    pub const DEEPEST: f64 = 8.0;
    pub const SHALLOWEST: f64 = 5.0;
    /// Its post's sides, and the reach of its corners.
    pub const POST: [f64; 2] = [WIDE + 2.0 * (PLAY + ROUND), 3.4 + 2.0 * ROUND];
}

fn radius(options: &Options) -> Option<f64> {
    match &options.fasten {
        Fasten::Screws(size) => Screw::named(size).map(|s| s.post()),
        Fasten::Snaps => Some(snap::POST[0].hypot(snap::POST[1]) / 2.0),
        Fasten::None => None,
    }
}

/// How far over the split the posts of a hugging case go.
pub fn over_split(options: &Options) -> f64 {
    match &options.fasten {
        Fasten::Screws(size) => Screw::named(size).map_or(4.0, |s| Stack::of(s).lid + s.head_height),
        _ => 4.0,
    }
}

// ---- posts ----

/// Somewhere the two halves are held together.
#[derive(Clone, Debug)]
pub struct Post {
    /// Its axis goes through here (world), `up` along it.
    pub foot: Vec3,
    on: On,
    at: [Num; 3],
    up: Vec3,
    /// Its x axis: which way a snap's hook is wide.
    across: Vec3,
    /// How much of it the case makes room for as if it were a part.
    stub: f64,
}

impl Post {
    /// `node`, drawn round the z axis, where the post is. z = 0 is as high
    /// as `foot`, or `height` over it.
    fn node(&self, node: Node, height: Option<&str>) -> Node {
        let mut at = self.at.clone();
        if let Some(h) = height {
            // The post's own z comes last in the box's coordinates; on the
            // world's axes there is nothing to add an expression to.
            at[2] = match &at[2] {
                Num::Value(0.0) => h.into(),
                other => format!("{other} + {h}").as_str().into(),
            };
        }
        place(node, self.on.clone(), at, self.up, Some(self.across))
    }

    /// What the skin is grown round: a stub low down, narrower than the
    /// post, so that the wall runs into the post's side.
    pub fn stub(&self) -> Node {
        self.node(Node::Exact(rod(mm(self.stub), 0.0, 1.0)), None)
    }
}

/// How wide a slit between a post, or a cradle, and the wall is filled.
const SLIT: f64 = 1.0;

/// A post as it stands in the case: where it comes this near the wall, the
/// slit left between them is filled, clear of the way the parts take.
fn standing(m: &Maker, post: &Post, wider: impl Fn(f64) -> Node) -> Node {
    by_the_wall(m, |by| post.node(wider(by), None))
}

/// The same for anything that can be made wider all round.
pub fn by_the_wall(m: &Maker, wider: impl Fn(f64) -> Node) -> Node {
    let mut tools = vec![grow(uses(SKIN), format!("-({WALL} + {SLIT})").as_str())];
    for way in [WAY_IN, WAY_UP] {
        if m.defines(way) {
            tools.push(uses(way));
        }
    }
    union(vec![wider(0.0), cut(wider(SLIT), tools)])
}

/// How deep the wall runs into a post.
const INTO_WALL: f64 = 0.5;

/// How many posts a case this long gets.
fn how_many(options: &Options, longest: f64) -> usize {
    match (options.count, &options.fasten) {
        (0, Fasten::Snaps) => if longest < 70.0 { 2 } else { 4 },
        (0, _) => if longest < 45.0 { 2 } else { 4 },
        (n, _) => n.min(8),
    }
}

/// Where posts go round the parts of a grown case. In a box they go to its
/// corners, wherever that makes it least larger; otherwise close to the
/// parts, as far from each other as can be. Never where a plug goes.
pub fn posts_round_parts(m: &mut Maker) -> Result<Vec<Post>, String> {
    let Some(r) = radius(m.options).filter(|_| !m.options.whole) else { return Ok(vec![]) };
    let (lo, hi) = m.bounds(m.things.iter().map(|t| &t.mesh)).ok_or("the parts have no shape to go round")?;
    let gap = m.value(CLEARANCE) + super::skin::lip_room(m);
    let stub = (r - gap - INTO_WALL).max(0.1);
    let clear = r + m.value(CLEARANCE);
    let corridors = super::openings::corridors(m);
    let wanted = how_many(m.options, (hi[0] - lo[0]).max(hi[1] - lo[1]));
    let free = |m: &Maker, points: &[[f64; 2]]| -> Result<Vec<bool>, String> { free_of_parts(m, points, clear, r, &corridors) };

    let boxed = m.options.style == super::Style::Box;
    let mut centers: Vec<[f64; 2]> = Vec::new();
    if boxed && wanted <= 4 {
        centers = at_corners(m, [lo[0], lo[1]], [hi[0], hi[1]], stub, r, wanted, &free)?;
    }
    if centers.is_empty() {
        // Near the parts, but not nearer than they may be.
        const CELL: f64 = 1.0;
        let reach = clear + 2.0;
        let n = |k: usize| ((hi[k] - lo[k] + 2.0 * reach) / CELL) as usize + 1;
        let points: Vec<[f64; 2]> = (0..n(0) * n(1)).map(|i| [lo[0] - reach + (i % n(0)) as f64 * CELL, lo[1] - reach + (i / n(0)) as f64 * CELL]).collect();
        let ok = free(m, &points)?;
        let far = parts_distance(m, &points)?;
        let near: Vec<[f64; 2]> = points.iter().zip(ok).zip(far).filter(|((_, ok), d)| *ok && *d < clear + 1.5).map(|((p, _), _)| *p).collect();
        centers = spread(&near, wanted);
    }
    if centers.len() < wanted {
        m.report.warnings.push(format!("there is only room for {} of {wanted} fasteners clear of the parts and their plugs", centers.len()));
    }
    let middle = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let c0 = m.value(CLEARANCE);
    Ok(centers
        .into_iter()
        .map(|c| {
            // Counted from the corner of the parts' box it is nearest, and
            // going out with the clearance.
            let side: [f64; 2] = std::array::from_fn(|k| if c[k] < middle[k] { -1.0 } else { 1.0 });
            let at = |k: usize| {
                let off = c[k] - if side[k] < 0.0 { lo[k] } else { hi[k] };
                Num::from(format!("{} {} {CLEARANCE}", say(tidy(off - side[k] * c0)), if side[k] < 0.0 { "-" } else { "+" }).as_str())
            };
            Post {
                foot: m.world([c[0], c[1], lo[2]]),
                on: On::Box { of: Box::new(uses(PARTS)), side: [side[0].into(), side[1].into(), Num::Value(-1.0)] },
                at: [at(0), at(1), Num::ZERO],
                up: m.up(),
                across: m.across(),
                stub,
            }
        })
        .collect())
}

/// Distance from each point (in the case's own x and y) to the parts'
/// outlines.
fn parts_distance(m: &Maker, points: &[[f64; 2]]) -> Result<Vec<f64>, String> {
    if m.things.is_empty() {
        return Ok(vec![f64::INFINITY; points.len()]);
    }
    let through = super::column(uses(PARTS), m.up(), m.across(), fission_model::scene::End::Past, fission_model::scene::End::Past, Num::ZERO);
    let at: Vec<Vec3> = points.iter().map(|p| m.world([p[0], p[1], 0.0])).collect();
    m.distance(&through, &at)
}

fn free_of_parts(m: &Maker, points: &[[f64; 2]], clear: f64, r: f64, corridors: &[Corridor]) -> Result<Vec<bool>, String> {
    let d = parts_distance(m, points)?;
    Ok(points.iter().zip(d).map(|(p, d)| d >= clear && corridors.iter().all(|c| c.distance(*p) >= r)).collect())
}

/// Whether posts (their middles, in the case's own x and y) are in nobody's way.
type Free<'a> = &'a dyn Fn(&Maker, &[[f64; 2]]) -> Result<Vec<bool>, String>;

/// Posts in the corners of the parts' box, pushed out on whichever sides
/// make it least larger.
fn at_corners(m: &Maker, lo: [f64; 2], hi: [f64; 2], stub: f64, r: f64, wanted: usize, free: Free) -> Result<Vec<[f64; 2]>, String> {
    const STEP: f64 = 0.5;
    // Out by this much, a post is past the box whatever is in it.
    let steps = ((2.0 * r + m.value(CLEARANCE)) / STEP).ceil() as usize + 1;
    let center = |corner: usize, out: [usize; 2]| -> [f64; 2] {
        std::array::from_fn(|k| if corner >> k & 1 == 0 { lo[k] - out[k] as f64 * STEP + stub } else { hi[k] + out[k] as f64 * STEP - stub })
    };
    let mut points = Vec::with_capacity(4 * steps * steps);
    for corner in 0..4 {
        for i in 0..steps * steps {
            points.push(center(corner, [i % steps, i / steps]));
        }
    }
    let ok = free(m, &points)?;
    let fits = |corner: usize, out: [usize; 2]| ok[corner * steps * steps + out[1] * steps + out[0]];
    let choices: Vec<Vec<usize>> = match wanted {
        0 => vec![],
        1 => (0..4).map(|c| vec![c]).collect(),
        2 => vec![vec![0, 3], vec![1, 2]],
        3 => (0..4).map(|left| (0..4).filter(|c| *c != left).collect()).collect(),
        _ => vec![vec![0, 1, 2, 3]],
    };
    let size = [hi[0] - lo[0], hi[1] - lo[1]];
    let mut best: Option<(f64, Vec<[f64; 2]>)> = None;
    // How far each of the four sides goes out: left, right, front, back.
    for i in 0..steps.pow(4) {
        let out = [i % steps, i / steps % steps, i / steps.pow(2) % steps, i / steps.pow(3)];
        let wide: [f64; 2] = std::array::from_fn(|k| size[k] + (out[2 * k] + out[2 * k + 1]) as f64 * STEP);
        // The area it covers; of equals, the squarer.
        let cost = wide[0] * wide[1] + 0.01 * (wide[0] + wide[1]);
        if best.as_ref().is_some_and(|(c, _)| *c <= cost) {
            continue;
        }
        let outs = |corner: usize| [out[corner & 1], out[2 + (corner >> 1 & 1)]];
        if let Some(chosen) = choices.iter().find(|c| c.iter().all(|&corner| fits(corner, outs(corner)))) {
            best = Some((cost, chosen.iter().map(|&corner| center(corner, outs(corner))).collect()));
        }
    }
    Ok(best.map(|b| b.1).unwrap_or_default())
}

/// `n` of the points, far from each other.
fn spread(points: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    let dist = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    if n == 0 || points.is_empty() {
        return vec![];
    }
    let middle = points.iter().fold([0.0; 2], |s, p| [s[0] + p[0] / points.len() as f64, s[1] + p[1] / points.len() as f64]);
    let furthest = |from: &[[f64; 2]]| {
        let least = |p: &[f64; 2]| from.iter().map(|q| dist(*p, *q)).fold(f64::INFINITY, f64::min);
        points.iter().copied().max_by(|a, b| least(a).total_cmp(&least(b))).unwrap()
    };
    let mut out = vec![furthest(&[middle])];
    while out.len() < n {
        let next = furthest(&out);
        // Two in one place hold no better than one.
        if out.iter().any(|p| dist(*p, next) < 12.0) {
            break;
        }
        out.push(next);
    }
    out
}

// ---- the split ----

/// The plane between base and lid, and what is made for its fasteners.
pub struct Split {
    /// It goes through here, and faces this way (towards the lid).
    pub at: Vec3,
    pub normal: Vec3,
    pub base_cuts: Vec<Node>,
    pub lid_cuts: Vec<Node>,
    /// What of the lid goes down into the base.
    pub reaching: Vec<Node>,
    pub hooks: Vec<Node>,
    /// Round each post, where the lip leaves off.
    pub round_posts: Vec<Node>,
}

/// What the split's height counts from.
fn anchor(m: &Maker) -> Node {
    if m.options.skin.is_some() || m.options.size.is_some() { uses(SKIN) } else { uses(PARTS) }
}

/// Something drawn round z = 0 being the split, upright on it.
fn on_split(m: &Maker, normal: Vec3, node: Node) -> Node {
    let on = On::Box { of: Box::new(anchor(m)), side: [Num::ZERO, Num::ZERO, Num::Value(-1.0)] };
    place(node, on, [Num::ZERO, Num::ZERO, SPLIT.into()], normal, Some(m.across()))
}

/// Everything within `from` to `to` over the split, as an endless slab.
fn slab(from: f64, to: f64) -> Shape {
    const WIDE: f64 = 800.0;
    Shape::Box { center: [Num::ZERO, Num::ZERO, mm((from + to) / 2.0)], size: [mm(WIDE), mm(WIDE), mm(to - from)], round: Num::ZERO }
}

/// How high a base must be at least, from the split down to where the case
/// stands, and a lid from there up.
fn least_heights(options: &Options, wall: f64) -> (f64, f64) {
    let lip = options.lip.max(0.0) + 1.0;
    match &options.fasten {
        Fasten::Screws(size) => {
            let s = Stack::of(Screw::named(size).expect("the size was checked"));
            ((s.base + s.screw.nut_height + 0.8).max(lip), s.lid + s.screw.head_height)
        }
        Fasten::Snaps => ((snap::SHALLOWEST + snap::TIP + PAST_NUT + wall).max(lip), 3.0),
        Fasten::None => (lip, 1.0),
    }
}

/// Plan where the case comes apart: through the middle of the ports in its
/// sides, so neither half has to bridge over one, or halfway up.
pub fn plan(m: &mut Maker) -> Result<Vec3, String> {
    let normal = match m.options.split_normal {
        Some(n) => {
            let n = fission_kernel::Isometry::frame([0.0; 3], n, None).ok_or("--split-normal has no direction")?;
            std::array::from_fn(|r| n.turn[r][2])
        }
        None => m.up(),
    };
    if dot(normal, m.up()) < 0.5 {
        return Err("--split-normal leans over so far that the lid couldn't come off upwards (60 degrees from --up at most)".into());
    }
    let grown = m.options.skin.is_none() && m.options.size.is_none();
    let up = m.up();
    let (ground, height) = reach(m, &anchor(m), up)?;
    let wall = m.value(WALL);
    // Outside the anchor, a grown case still has its clearance and wall.
    let beyond = if grown { wall + m.value(CLEARANCE) } else { 0.0 };
    let (base, lid) = least_heights(m.options, wall);
    let (low, high) = (base - beyond, height + beyond - lid);
    // All of that is how high it is over the middle, along `up`: a split
    // that leans is higher on one side and lower on the other.
    let middle = middle(m, &anchor(m))?;
    let middle = along(middle, up, ground - dot(middle, up));
    let slope = dot(up, normal);
    let mut ports: Vec<f64> = super::openings::side_ports(m).iter().map(|p| dot(std::array::from_fn(|k| p[k] - middle[k]), normal) / slope).collect();
    ports.sort_by(f64::total_cmp);
    let from = if ports.is_empty() { height / 2.0 } else { ports[ports.len() / 2] };
    let lowest = dot(middle, normal) - reach(m, &anchor(m), normal)?.0;
    let knob = |h: f64| tidy(((lowest + h * slope) * 20.0).round() / 20.0);
    m.knob(SPLIT, m.options.split, knob(from.min(high).max(low)), "Split height", (knob(low.min(high).max(-beyond + wall)), knob(high.max(low)), 0.1));
    if low > high {
        m.report.warnings.push(format!("the case is {} mm high, which is too low for what holds it shut: that needs {} mm under the split and {} over it", say(height + 2.0 * beyond), say(base), say(lid)));
    }
    Ok(normal)
}

/// The middle of the box round a node.
fn middle(m: &Maker, node: &Node) -> Result<Vec3, String> {
    let axes = [m.across(), std::array::from_fn(|r| m.frame.turn[r][1]), m.up()];
    let mut out = [0.0; 3];
    for axis in axes {
        let (lo, size) = reach(m, node, axis)?;
        out = along(out, axis, lo + size / 2.0);
    }
    Ok(out)
}

/// A node's lowest point along `dir`, and how far it goes on from there.
fn reach(m: &Maker, node: &Node, dir: Vec3) -> Result<(f64, f64), String> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut take = |mesh: &fission_kernel::Mesh| {
        for p in &mesh.positions {
            let h = dot(p.map(f64::from), dir);
            (lo, hi) = (lo.min(h), hi.max(h));
        }
    };
    if *node == uses(PARTS) {
        m.things.iter().for_each(|t| take(&t.mesh));
    } else {
        let tree = m.tree(node)?;
        let (mesh, _) = fission_kernel::Kernel::mesh_scene(m.kernel, &tree, crate::worker::DISPLAY_TOLERANCE, 0.0).map_err(|e| format!("the skin: {e}"))?;
        take(&mesh);
    }
    Ok((lo, hi - lo))
}

/// Define the two halves of space the case is cut by.
pub fn split(m: &mut Maker, normal: Vec3) -> Result<Split, String> {
    const FAR: f64 = 400.0;
    let (above, below) = (on_split(m, normal, Node::Exact(slab(0.0, FAR))), on_split(m, normal, Node::Exact(slab(-FAR, 0.0))));
    m.define(ABOVE, above);
    m.define(BELOW, below);
    let (bottom, height) = reach(m, &anchor(m), normal)?;
    let at = m.value(SPLIT);
    if !(at > 0.0 - m.value(WALL) && at < height + m.value(WALL)) {
        return Err(format!("--split: {} mm is not between the bottom and the top ({} mm)", say(at), say(height)));
    }
    m.report.made.push(format!("split into a base and a lid {} mm up", say(at)));
    Ok(Split { at: normal.map(|n| n * (bottom + at)), normal, base_cuts: vec![], lid_cuts: vec![], reaching: vec![], hooks: vec![], round_posts: vec![] })
}

impl Split {
    /// How far up a line from `foot` along `up` the split is.
    fn height(&self, foot: Vec3, up: Vec3) -> f64 {
        dot(std::array::from_fn(|k| self.at[k] - foot[k]), self.normal) / dot(up, self.normal)
    }

    /// The same as an expression that follows the knob.
    fn height_text(&self, m: &Maker, foot: Vec3, up: Vec3) -> String {
        let slope = 1.0 / dot(up, self.normal);
        let rest = tidy(self.height(foot, up) - slope * m.value(SPLIT));
        match (rest.abs() < 1e-3, (slope - 1.0).abs() < 1e-6) {
            (true, true) => SPLIT.into(),
            (_, true) => format!("{rest} + {SPLIT}"),
            _ => format!("{rest} + {} * {SPLIT}", (slope * 1e6).round() / 1e6),
        }
    }
}

// ---- the lip ----

pub const LIP_GAP: f64 = 0.2;
pub const LIP_THICK: f64 = 1.2;
/// How far up inside the lid the lip is joined to its wall.
const LIP_ROOT: f64 = 2.0;

fn lip(m: &mut Maker, split: &mut Split) {
    let deep = m.options.lip;
    let inside = |by: f64| grow(uses(SKIN), format!("-({WALL} + {})", say(by)).as_str());
    let hollow = || {
        let mut out = vec![inside(LIP_GAP + LIP_THICK)];
        if m.defines(WAY_UP) {
            out.push(uses(WAY_UP));
        }
        out
    };
    // The hollow at the split, straight on.
    let straight = |by: f64| {
        let on = On::Box { of: Box::new(anchor(m)), side: [Num::ZERO, Num::ZERO, Num::Value(-1.0)] };
        Node::Section { node: Box::new(inside(by)), on, at: [Num::ZERO, Num::ZERO, SPLIT.into()], z: super::dir3(split.normal), along: super::dir3(m.up()) }
    };
    // Above the split it is part of the wall; its top steps back to the
    // wall at 45 degrees, so it prints upside down without support.
    let steps = 3;
    let part = |i: usize| {
        let back = (LIP_GAP + LIP_THICK) * i as f64 / steps as f64;
        let mut tools = hollow();
        tools[0] = inside(LIP_GAP + LIP_THICK - back);
        // Under a low ceiling it would close the hollow off.
        tools.push(straight(LIP_GAP + LIP_THICK - back));
        let band = field(slab(if i == 0 { -0.5 } else { LIP_ROOT - 0.5 }, LIP_ROOT + back));
        cut(intersect(vec![on_split(m, split.normal, band), grow(uses(SKIN), format!("-{WALL} / 2").as_str())]), tools)
    };
    let root: Vec<Node> = (0..steps).map(part).collect();
    let mut tools = hollow();
    if !m.base.is_empty() {
        // Round the posts and ribs it passes on its way down.
        tools.push(grow(uses(IN_BASE), mm(LIP_GAP)));
    }
    tools.extend(split.round_posts.iter().cloned());
    let mut within = vec![on_split(m, split.normal, field(slab(-deep, 1.0))), inside(LIP_GAP)];
    // It comes straight down, so where the wall leans it is no wider than
    // the hollow is at the split.
    if m.options.skin.is_some() || m.options.style == super::Style::Hug {
        within.push(straight(LIP_GAP));
    }
    split.reaching.push(cut(intersect(within), tools));
    m.lid.extend(root);
    m.report.made.push(format!("a lip on the lid that goes {} mm into the base, {} mm clear of its wall", say(deep), say(LIP_GAP)));
}

// ---- holding it shut ----

/// The lip and the fasteners. `posts` are those the skin has made room for;
/// without any, they are looked for inside it.
pub fn make(m: &mut Maker, split: &mut Split, posts: Vec<Post>) -> Result<(), String> {
    let given = m.options.skin.is_some() || m.options.size.is_some();
    let posts = match (&m.options.fasten, given) {
        (Fasten::None, _) => vec![],
        (_, false) => posts,
        (_, true) => posts_inside(m, split)?,
    };
    match &m.options.fasten {
        Fasten::None => m.report.skip("fasteners", "none were asked for"),
        Fasten::Screws(size) => screws(m, split, &posts, Screw::named(size).expect("the size was checked"))?,
        Fasten::Snaps => snaps(m, split, &posts)?,
    }
    if m.options.lip > 0.0 {
        lip(m, split);
    } else {
        m.report.skip("lip", "none was asked for");
    }
    Ok(())
}

/// Places for posts in a skin that is already there: where one is in it all
/// the way it needs to be, clear of parts and plugs.
fn posts_inside(m: &mut Maker, split: &Split) -> Result<Vec<Post>, String> {
    let r = radius(m.options).expect("something is to hold it shut");
    let up = m.up();
    let (base, lid) = least_heights(m.options, m.value(WALL));
    let tree = m.tree(&uses(SKIN))?;
    let (mesh, _) = fission_kernel::Kernel::mesh_scene(m.kernel, &tree, crate::worker::DISPLAY_TOLERANCE, 0.0).map_err(|e| format!("the skin: {e}"))?;
    let (lo, hi) = m.bounds([&mesh]).ok_or("the skin is empty")?;
    const CELL: f64 = 1.0;
    let n = |k: usize| ((hi[k] - lo[k]) / CELL) as usize + 1;
    let points: Vec<[f64; 2]> = (0..n(0) * n(1)).map(|i| [lo[0] + (i % n(0)) as f64 * CELL, lo[1] + (i / n(0)) as f64 * CELL]).collect();
    let corridors = super::openings::corridors(m);
    let ok = free_of_parts(m, &points, r + m.value(CLEARANCE), r, &corridors)?;
    let points: Vec<[f64; 2]> = points.iter().zip(ok).filter(|(_, ok)| *ok).map(|(p, _)| *p).collect();
    // The holes in it need a whole wall round them, from the nut to the head.
    let need = r - ROUND_HOLE + m.value(WALL);
    let levels = [-(base - 1.0), -(base - 1.0) / 2.0, 0.0, (lid - 1.0) / 2.0, lid - 1.0];
    let foot = |p: &[f64; 2]| {
        let ground = m.world([p[0], p[1], lo[2]]);
        along(ground, up, split.height(ground, up))
    };
    let probes: Vec<Vec3> = points.iter().flat_map(|p| levels.map(|h| along(foot(p), up, h))).collect();
    let d = m.distance(&uses(SKIN), &probes)?;
    let inside: Vec<[f64; 2]> = points.iter().zip(d.chunks_exact(levels.len())).filter(|(_, d)| d.iter().all(|d| *d <= -need)).map(|(p, _)| *p).collect();
    let inside = if matches!(m.options.fasten, Fasten::Screws(_)) { come_out_square(m, &inside, r - ROUND_HOLE, foot, (lo[2], hi[2]))? } else { inside };
    let wanted = how_many(m.options, (hi[0] - lo[0]).max(hi[1] - lo[1]));
    let chosen = spread(&inside, wanted);
    if chosen.len() < wanted {
        let why = format!("there is room in it for {} of {wanted} fasteners, clear of the parts, their plugs and the walls", chosen.len());
        if chosen.is_empty() { m.report.skip("fasteners", why) } else { m.report.warnings.push(why) }
    }
    Ok(chosen
        .iter()
        .map(|p| {
            let foot = m.world([p[0], p[1], lo[2]]);
            // Fixed where it is: the skin doesn't move with the parts.
            Post { foot, on: On::World, at: mm3(foot), up, across: m.across(), stub: 0.1 }
        })
        .collect())
}

/// Those where the holes for a nut and a head come out of the skin about
/// square to it: through a wall that is steep there, they would leave an
/// edge as thin as a knife's. `wide` is the holes' radius.
fn come_out_square(m: &Maker, points: &[[f64; 2]], wide: f64, foot: impl Fn(&[f64; 2]) -> Vec3, (low, high): (f64, f64)) -> Result<Vec<[f64; 2]>, String> {
    const STEP: f64 = 0.5;
    const SQUARE: f64 = 0.6;
    const ROUND: usize = 6;
    let up = m.up();
    let steps = ((high - low) / STEP) as usize + 2;
    let around = |p: &[f64; 2]| -> Vec<[f64; 2]> {
        let at = |i: usize| (i as f64 * std::f64::consts::TAU / ROUND as f64).sin_cos();
        (0..ROUND).map(|i| [p[0] + wide * at(i).1, p[1] + wide * at(i).0]).collect()
    };
    let whole = points;
    let points: Vec<[f64; 2]> = whole.iter().flat_map(around).collect();
    let mut good = vec![true; points.len()];
    for way in [1.0, -1.0] {
        let probes: Vec<Vec3> = points.iter().flat_map(|p| (0..steps).map(|i| along(foot(p), up, way * i as f64 * STEP)).collect::<Vec<_>>()).collect();
        let d = m.distance(&uses(SKIN), &probes)?;
        // The last place still inside, and how fast the way out leaves there.
        for (good, d) in good.iter_mut().zip(d.chunks_exact(steps)) {
            let out = d.iter().position(|d| *d >= 0.0);
            *good &= out.is_some_and(|i| i > 0 && d[i] - d[i - 1] >= SQUARE * STEP);
        }
    }
    Ok(whole.iter().zip(good.chunks_exact(ROUND)).filter(|(_, good)| good.iter().all(|g| *g)).map(|(p, _)| *p).collect())
}

impl Post {
    /// `node`, drawn round the split being z = 0, on the post's axis.
    fn on_split(&self, m: &Maker, split: &Split, node: Node) -> Node {
        let text = split.height_text(m, self.foot, self.up);
        match self.on {
            // The split may be anywhere on it: draw it that much higher.
            On::World => place(Node::Move { node: Box::new(node), by: [Num::ZERO, Num::ZERO, text.as_str().into()], axis: mm3([0.0, 0.0, 1.0]), degrees: Num::ZERO, about: mm3([0.0; 3]) }, On::World, self.at.clone(), self.up, Some(self.across)),
            _ => self.node(node, Some(&text)),
        }
    }
}

/// How far down and up from the split the case goes round a post's axis.
fn room(m: &Maker, split: &Split, post: &Post) -> Result<(f64, f64), String> {
    const FAR: f64 = 200.0;
    let at = along(post.foot, post.up, split.height(post.foot, post.up));
    let way = |dir: Vec3| m.crossing(&uses(SKIN), at, dir, FAR).map(|c| c.map_or(0.0, |c| c.1));
    Ok((way(post.up.map(|x| -x))?, way(post.up)?))
}

fn screws(m: &mut Maker, split: &mut Split, posts: &[Post], screw: Screw) -> Result<(), String> {
    const OUT: f64 = 150.0;
    let stack = Stack::of(screw);
    let mut put = 0;
    for (i, post) in posts.iter().enumerate() {
        let (down, up) = room(m, split, post)?;
        let nut = stack.base + screw.nut_height;
        if down < nut - 0.05 || up < 1.5 {
            m.report.skip(format!("screw {}", i + 1), format!("the case is {} mm deep there under the split and {} over it, and an {} x {} screw needs {} and 1.5", say(down), say(up), screw.name, say(stack.length), say(nut)));
            continue;
        }
        // Where the lid is too low to sink the head, it is sunk less.
        let seat = stack.lid.min(up - screw.head_height).max(1.5);
        if up - seat < screw.head_height - 0.05 {
            m.report.warnings.push(format!("the head of screw {} stands {} mm out of the lid", i + 1, say(screw.head_height - (up - seat))));
        }
        let wider = |by| field(rod(mm(screw.post() + by), -OUT, 2.0 * OUT));
        let body = standing(m, post, wider);
        split.round_posts.push(post.node(wider(SLIT + 2.0 * LIP_GAP), None));
        m.base.push(body.clone());
        m.lid.push(body);
        // A lower seat for the head sends the nut as much lower.
        let nut_at = stack.length - seat - screw.nut_height - PAST_NUT;
        let nut_at = if down >= nut_at + screw.nut_height { nut_at } else { stack.base };
        split.base_cuts.push(post.on_split(m, split, union(vec![screw.hole(-nut_at - 1.0, 1.0), screw.nut_room(-OUT, -nut_at)])));
        split.lid_cuts.push(post.on_split(m, split, union(vec![screw.hole(-1.0, seat + 1.0), screw.head_room(seat, OUT)])));
        put += 1;
    }
    if put > 0 {
        m.report.made.push(format!("{put} {} screws from the lid into nuts held in the base", screw.name));
        m.report.need(put, &format!("{} x {} mm cap screw, to close the case", screw.name, say(stack.length)));
        m.report.need(put, &format!("{} nut, to close the case", screw.name));
    }
    Ok(())
}

fn snaps(m: &mut Maker, split: &mut Split, posts: &[Post]) -> Result<(), String> {
    const OUT: f64 = 150.0;
    let mut put = 0;
    let mut bend = 0f64;
    for (i, post) in posts.iter().enumerate() {
        let (down, up) = room(m, split, post)?;
        // Longer bends easier; the floor under it stays whole.
        let deep = (down - snap::TIP - PAST_NUT - m.value(WALL)).min(snap::DEEPEST);
        if deep < snap::SHALLOWEST - 0.05 || up < 1.5 {
            m.report.skip(format!("snap {}", i + 1), format!("the case is {} mm deep there under the split, and a hook that bends without breaking needs {}", say(down), say(snap::SHALLOWEST + snap::TIP + PAST_NUT + m.value(WALL))));
            continue;
        }
        let block = |by: f64| {
            let profile = Profile::Rect { plane: OriginPlane::XY, offset: mm(-OUT), center: [Num::ZERO, Num::ZERO], size: snap::POST.map(|s| mm(s + 2.0 * by)), round: mm(1.0 + by) };
            field(Shape::Extrude { profile, distance: mm(2.0 * OUT), symmetric: false, round: Num::ZERO })
        };
        let body = standing(m, post, block);
        split.round_posts.push(post.node(block(SLIT + 2.0 * LIP_GAP), None));
        m.base.push(body.clone());
        m.lid.push(body);
        let (hook, slot) = snap_shapes(deep);
        split.base_cuts.push(post.on_split(m, split, slot));
        split.hooks.push(post.on_split(m, split, hook));
        bend = bend.max(1.5 * snap::THICK * (snap::CATCH - 0.2) / (deep + 1.0).powi(2));
        put += 1;
    }
    if put > 0 {
        m.report.made.push(format!("{put} snap hooks on the lid, which catch {} mm in the base; pull the lid straight off to open it", say(snap::CATCH - 0.2)));
        if bend > 0.02 {
            m.report.warnings.push(format!("the snap hooks bend {:.1}% as they go in: print the lid in PETG, or make the base deeper; PLA breaks at about 2%", 100.0 * bend));
        }
    }
    Ok(())
}

/// A hook that reaches `deep` under the split before it catches, and the
/// slot it goes into, as profiles in y and z drawn out along x. Both sides
/// of the catch slope at 45 degrees: it prints without support, and lets go
/// when the lid is pulled.
fn snap_shapes(deep: f64) -> (Node, Node) {
    use snap::*;
    // Measured from the middle of the post, which is 3.4 deep inside.
    let y0 = -1.7;
    let drawn = |points: &[[f64; 2]], wide: f64| {
        let points = points.iter().map(|p| [mm(p[0] + y0), mm(p[1])]).collect();
        let profile = Profile::Polygon { plane: OriginPlane::YZ, offset: Num::ZERO, points };
        Node::Exact(Shape::Extrude { profile, distance: mm(wide), symmetric: true, round: Num::ZERO })
    };
    let (back, front) = (0.9, 0.9 + THICK);
    let hook = drawn(&[[back, 1.0], [back, -deep - TIP], [front, -deep - TIP], [front + CATCH, -deep - TIP + 1.2], [front + CATCH, -deep - CATCH], [front, -deep], [front, 1.0]], WIDE);
    let neck = front + 0.2;
    let end = -deep - TIP - PAST_NUT;
    let slot = drawn(&[[0.0, 1.0], [0.0, end], [3.4, end], [3.4, -deep - 0.95], [neck, -deep - 0.05], [neck, 1.0]], WIDE + 2.0 * PLAY);
    (hook, slot)
}

/// A snap hook between any two pieces, drawn round z = 0 being where they
/// meet.
pub struct SnapAlone {
    /// Joined to the lower piece, then the slot is cut out of that.
    pub base: Node,
    pub slot: Node,
    /// Joined to the upper piece.
    pub lid: Node,
    pub hook: Node,
}

pub fn snap_alone(deep: f64) -> Result<SnapAlone, String> {
    if !(snap::SHALLOWEST..=20.0).contains(&deep) {
        return Err(format!("--deep: a hook is from {} to 20 mm deep, not {}: shorter ones break", say(snap::SHALLOWEST), say(deep)));
    }
    let block = |from: f64, to: f64| {
        let profile = Profile::Rect { plane: OriginPlane::XY, offset: mm(from), center: [Num::ZERO, Num::ZERO], size: snap::POST.map(mm), round: mm(1.0) };
        field(Shape::Extrude { profile, distance: mm(to - from), symmetric: false, round: Num::ZERO })
    };
    let (hook, slot) = snap_shapes(deep);
    Ok(SnapAlone { base: block(-deep - snap::TIP - PAST_NUT - snap::ROUND, 0.0), slot, lid: block(0.0, 3.0), hook })
}
