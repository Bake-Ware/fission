//! A case round the parts of a design, in one call: a shell with room for
//! each part, standoffs under its holes, openings for its ports, a lid, and
//! something to hold it shut.
//!
//! What it makes is an ordinary scene: named nodes that measure the parts
//! where they are, and knobs for the wall, the clearance and so on. So it
//! can be edited like any other, and it follows when a part is moved.
//!
//! The case is built from the outside in. First its outer *skin*: grown
//! round the parts, a box of a given size, or any body already in the
//! design. That is one node, and the rest is made from it and the placed
//! parts alone: the hollow, what holds the parts, the openings, the split
//! and the fasteners. None of it takes the skin to be a box, its walls to be
//! flat or its top level.
//!
//! Two directions matter. `up` is the way the lid comes off and the parts go
//! in. The split is a plane, square to `up` unless told otherwise.

use std::cell::RefCell;
use std::collections::HashMap;

use fission_kernel::{Isometry, Kernel as _, Mesh, Tree};
use fission_model::scene::{End, Named, Node, On, Outline, Piece, Profile, Shape};
use fission_model::{Body, Document, Knob, Num, Parameter, Quantity, Scene};
use fission_parts::{Library, Placement, Points};
use serde::{Deserialize, Serialize};

use crate::app::{Geometry, Solid};

pub mod alone;
pub mod check;
pub mod cli;
mod fasten;
mod hold;
mod openings;
mod raster;
mod skin;
#[cfg(test)]
mod tests;

pub use fasten::Fasten;
pub use skin::Style;

pub type Vec3 = [f64; 3];

/// What to make. Everything has a default but the design.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Options {
    /// The bodies to go in it, by name; none: every library part.
    pub parts: Vec<String>,
    /// The openings to make, by kind or name (`usb-c`, `power`); none given:
    /// all of them.
    pub ports: Option<Vec<String>>,
    /// A given outer skin: a body or a defined node of the design.
    pub skin: Option<String>,
    /// Or the outside of a box of this size, round nothing in particular.
    pub size: Option<Vec3>,
    pub style: Style,
    /// These four become knobs. Not given: a default, or when a case is made
    /// again, what its knob says.
    pub wall: Option<f64>,
    pub clearance: Option<f64>,
    /// The radius of its upright outer corners.
    pub corner: Option<f64>,
    /// The radius parts of a hugging case flow into each other with.
    pub blend: Option<f64>,
    /// Which way the lid comes off.
    pub up: Vec3,
    /// How far up the split is, from the bottom of the parts (of the skin,
    /// when that is given).
    pub split: Option<f64>,
    /// The way the split faces, when that isn't `up`.
    pub split_normal: Option<Vec3>,
    /// No lid: one closed piece.
    pub whole: bool,
    /// And its top taken off, for a `size` in one piece.
    pub open: bool,
    pub fasten: Fasten,
    /// How many screws or snaps (0: as many as the size asks for).
    pub count: usize,
    /// How far the lid's lip goes into the base (0: none).
    pub lip: f64,
    /// Cells of the field parts, in mm.
    pub cell: f64,
    /// Make it even if the design has a scene that isn't a case.
    pub replace: bool,
}

impl Default for Options {
    fn default() -> Options {
        Options {
            parts: vec![],
            ports: None,
            skin: None,
            size: None,
            style: Style::Box,
            wall: None,
            clearance: None,
            corner: None,
            blend: None,
            up: [0.0, 0.0, 1.0],
            split: None,
            split_normal: None,
            whole: false,
            open: false,
            fasten: Fasten::Screws("M2.5".into()),
            count: 0,
            lip: 2.5,
            cell: 0.4,
            replace: false,
        }
    }
}

/// What came of it.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Report {
    /// What was made, a line each.
    pub made: Vec<String>,
    /// What was left out, and why.
    pub skipped: Vec<Skipped>,
    /// What to know before printing it.
    pub warnings: Vec<String>,
    /// Screws and nuts to have at hand.
    pub hardware: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Skipped {
    pub what: String,
    pub why: String,
}

impl Report {
    /// One more of something to have at hand.
    fn need(&mut self, count: usize, what: &str) {
        for line in &mut self.hardware {
            if let Some((n, _)) = line.split_once(" x ").filter(|(_, rest)| *rest == what) {
                *line = format!("{} x {what}", n.parse::<usize>().unwrap_or(0) + count);
                return;
            }
        }
        self.hardware.push(format!("{count} x {what}"));
    }

    fn skip(&mut self, what: impl Into<String>, why: impl Into<String>) {
        self.skipped.push(Skipped { what: what.into(), why: why.into() });
    }
}

/// The names of the case's own nodes and pieces. One is known by them.
pub const PARTS: &str = "Case parts";
pub const CONTENTS: &str = "Case contents";
pub const SKIN: &str = "Case skin";
const INSIDE: &str = "Case inside";
/// The way each part passes as the case is put together: down into the base,
/// and up into the lid.
const WAY_IN: &str = "Case way in";
const WAY_UP: &str = "Case way up";
const OPENINGS: &str = "Case openings";
const ABOVE: &str = "Case above the split";
const BELOW: &str = "Case below the split";
const IN_BASE: &str = "Case base inside";
const IN_LID: &str = "Case lid inside";
const BASE_HOLES: &str = "Case base holes";
const LID_HOLES: &str = "Case lid holes";
/// What catches in the base, and has to bend to get there.
const HOOKS: &str = "Case hooks";
pub const BASE: &str = "Base";
pub const LID: &str = "Lid";

/// The knobs' parameters.
pub const WALL: &str = "case_wall";
pub const CLEARANCE: &str = "case_clearance";
const SPLIT: &str = "case_split";
const CORNER: &str = "case_corner";
const BLEND: &str = "case_blend";

/// Is the design's scene a case made here?
pub fn is_case(doc: &Document) -> bool {
    doc.scene.as_ref().is_some_and(|s| s.define.iter().any(|d| d.name == SKIN))
}

// ---- nodes in short ----

pub(crate) fn uses(name: &str) -> Node {
    Node::Use(name.into())
}

pub(crate) fn union(nodes: Vec<Node>) -> Node {
    Node::Union { nodes, blend: Num::ZERO }
}

pub(crate) fn intersect(nodes: Vec<Node>) -> Node {
    Node::Intersect { nodes, blend: Num::ZERO }
}

/// `from` less `tools`; `from` itself if there are none.
pub(crate) fn cut(from: Node, tools: Vec<Node>) -> Node {
    if tools.is_empty() { from } else { Node::Cut { from: Box::new(from), tools, blend: Num::ZERO } }
}

pub(crate) fn grow(node: Node, by: impl Into<Num>) -> Node {
    Node::Grow { node: Box::new(node), by: by.into(), blend: Num::ZERO }
}

pub(crate) fn field(shape: Shape) -> Node {
    Node::Field { shape, blend: Num::ZERO }
}

/// A length to a thousandth, as it is written in a design.
pub(crate) fn mm(v: f64) -> Num {
    Num::Value(tidy(v))
}

pub(crate) fn tidy(v: f64) -> f64 {
    (v * 1e4).round() / 1e4 + 0.0
}

pub(crate) fn mm3(v: Vec3) -> [Num; 3] {
    v.map(mm)
}

/// A direction, to more places than a length.
pub(crate) fn dir3(v: Vec3) -> [Num; 3] {
    v.map(|x| Num::Value((x * 1e7).round() / 1e7 + 0.0))
}

/// Turned `degrees` about the z axis.
pub(crate) fn spun(node: Node, degrees: f64) -> Node {
    Node::Move { node: Box::new(node), by: [Num::ZERO, Num::ZERO, Num::ZERO], axis: mm3([0.0, 0.0, 1.0]), degrees: mm(degrees), about: mm3([0.0; 3]) }
}

/// An upright column from z = 0 up to `height` (down, when negative), as a
/// shape to Place.
pub(crate) fn rod(radius: impl Into<Num>, from: f64, height: f64) -> Shape {
    let profile = Profile::Circle { plane: fission_model::OriginPlane::XY, offset: mm(from), center: [Num::ZERO, Num::ZERO], radius: radius.into() };
    Shape::Extrude { profile, distance: mm(height), symmetric: false, round: Num::ZERO }
}

/// A Column round `node` along `up`, from end to end, `gap` wider.
pub(crate) fn column(node: Node, up: Vec3, across: Vec3, from: End, to: End, gap: impl Into<Num>) -> Node {
    Node::Column {
        node: Box::new(node),
        along: dir3(up),
        across: Some(dir3(across)),
        from,
        to,
        through: None,
        grow: gap.into(),
        outline: Outline::default(),
        round: Num::ZERO,
        blend: Num::ZERO,
    }
}

pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn along(p: Vec3, d: Vec3, t: f64) -> Vec3 {
    std::array::from_fn(|k| p[k] + d[k] * t)
}

/// `12.5`: a length for people.
pub(crate) fn say(v: f64) -> String {
    let text = format!("{v:.2}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

// ---- making one ----

/// Something that goes in the case.
pub(crate) struct Thing {
    /// Its body's name.
    pub name: String,
    /// The same with what it is, for people.
    pub title: String,
    pub mesh: Mesh,
    /// A library part's named points, and where its copies are.
    pub library: Option<(Points, Vec<Placement>)>,
    /// Whether the case holds it by its holes. Else it is held all round.
    pub screwed: bool,
}

/// The design as it is while the case is made: everything is measured on
/// the real nodes and bodies, not on what they are taken to be.
pub(crate) struct Maker<'a> {
    pub kernel: &'a Geometry,
    pub bodies: &'a [Body<Solid>],
    pub doc: Document,
    pub options: &'a Options,
    pub things: Vec<Thing>,
    /// Takes the case's own coordinates (z along `up`) to the world's.
    pub frame: Isometry,
    /// How low and how high what a grown case holds goes, along its up.
    pub ends: (f64, f64),
    pub report: Report,
    /// The skin is a mesh from a file, or has one in it: its outside is to
    /// stay as it is wherever that can be.
    pub sculpt: bool,
    /// And it has nothing flat to stand on at the base's end, so the base is
    /// printed standing on the split.
    pub on_split: bool,
    /// The funnels of openings deep behind the skin, with their walls: the
    /// lip leaves off round them.
    pub funnels: Vec<Node>,
    /// Fixed nodes to go into the base and the lid, and exact cutters.
    pub base: Vec<Node>,
    pub lid: Vec<Node>,
    pub cuts: Vec<Node>,
    /// The trees of the defined nodes that have been measured, while those
    /// are as they were.
    trees: RefCell<HashMap<String, Tree<Solid>>>,
}

impl Maker<'_> {
    /// The tree of a node, to measure.
    pub fn tree(&self, node: &Node) -> Result<Tree<Solid>, String> {
        let Node::Use(name) = node else { return self.doc.measured_tree(self.bodies, node) };
        if let Some(tree) = self.trees.borrow().get(name) {
            return Ok(tree.clone());
        }
        let tree = self.doc.measured_tree(self.bodies, node)?;
        self.trees.borrow_mut().insert(name.clone(), tree.clone());
        Ok(tree)
    }

    pub fn up(&self) -> Vec3 {
        std::array::from_fn(|r| self.frame.turn[r][2])
    }

    pub fn across(&self) -> Vec3 {
        std::array::from_fn(|r| self.frame.turn[r][0])
    }

    pub fn world(&self, p: Vec3) -> Vec3 {
        self.frame.apply(p)
    }

    pub fn own(&self, p: Vec3) -> Vec3 {
        self.frame.inverse().apply(p)
    }

    /// The signed distance of a node at each point: negative inside.
    pub fn distance(&self, node: &Node, points: &[Vec3]) -> Result<Vec<f64>, String> {
        self.kernel.scene_distance(&self.tree(node)?, points).map_err(|e| e.to_string())
    }

    pub fn value(&self, name: &str) -> f64 {
        self.doc.knob(name).ok().and_then(|k| k.value).unwrap_or(0.0)
    }

    pub fn define(&mut self, name: &str, node: Node) {
        let define = &mut self.doc.scene.as_mut().expect("the case's scene is there from the start").define;
        match define.iter_mut().find(|d| d.name == name) {
            Some(d) => {
                d.node = node;
                self.trees.take();
            }
            // Nothing that was measured can have used it.
            None => define.push(Named { name: name.into(), node }),
        }
    }

    pub fn defines(&self, name: &str) -> bool {
        self.doc.scene.as_ref().is_some_and(|s| s.define.iter().any(|d| d.name == name))
    }

    /// Where a ray from `from` along `way` first goes into the node, and
    /// where it comes out of it again, within `reach`.
    pub fn crossing(&self, node: &Node, from: Vec3, way: Vec3, reach: f64) -> Result<Option<(f64, f64)>, String> {
        const STEP: f64 = 0.1;
        let steps = (reach / STEP) as usize;
        let points: Vec<Vec3> = (0..=steps).map(|i| along(from, way, i as f64 * STEP)).collect();
        let d = self.distance(node, &points)?;
        let inside = |i: &usize| d[*i] < 0.0;
        // Between two samples the surface is where the distances say.
        let at = |i: usize, j: usize| (i as f64 + d[i] / (d[i] - d[j])) * STEP;
        let Some(first) = (0..=steps).find(inside) else { return Ok(None) };
        let last = (first..=steps).find(|i| !inside(i)).map_or(steps, |i| i - 1);
        Ok(Some((if first == 0 { 0.0 } else { at(first - 1, first) }, if last == steps { reach } else { at(last, last + 1) })))
    }

    /// Which way out of a post, seen along `frame`'s z axis, there is most
    /// room to put something in from the side: in degrees about it, `from`
    /// its axis. None if there is none.
    pub fn way_out(&self, frame: &Isometry, from: f64) -> Result<Option<f64>, String> {
        const WAYS: usize = 24;
        let at = |i: usize, r: f64| {
            let (s, c) = (i as f64 * std::f64::consts::TAU / WAYS as f64).sin_cos();
            frame.apply([r * c, r * s, 0.0])
        };
        let points: Vec<Vec3> = (0..WAYS).flat_map(|i| [at(i, from), at(i, from + 6.0)]).collect();
        let d = self.distance(&uses(SKIN), &points)?;
        let room: Vec<f64> = d.chunks_exact(2).map(|d| -d[0].max(d[1]) - self.value(WALL)).collect();
        let best = (0..WAYS).max_by(|a, b| room[*a].total_cmp(&room[*b])).expect("there are ways");
        Ok((room[best] > 0.5).then(|| best as f64 * 360.0 / WAYS as f64))
    }

    /// The box round some nodes' meshes in the case's own coordinates.
    pub fn bounds<'m>(&self, meshes: impl IntoIterator<Item = &'m Mesh>) -> Option<(Vec3, Vec3)> {
        let back = self.frame.inverse();
        let mut out: Option<(Vec3, Vec3)> = None;
        for p in meshes.into_iter().flat_map(|m| &m.positions) {
            let p = back.apply(p.map(f64::from));
            let (lo, hi) = out.get_or_insert((p, p));
            for k in 0..3 {
                (lo[k], hi[k]) = (lo[k].min(p[k]), hi[k].max(p[k]));
            }
        }
        out
    }

    /// Set a knob, or take over what it is at.
    fn knob(&mut self, name: &str, value: Option<f64>, default: f64, label: &str, (min, max, step): (f64, f64, f64)) {
        self.trees.take();
        let place = self.doc.parameters.iter_mut().find(|p| p.name == name);
        let expression = |v: f64| format!("{} mm", tidy(v));
        // What was planned is noted, to tell it from what somebody chose.
        let planned = |text: &str| format!("as planned: {text}");
        // A value past the range makes the range wider: it was asked for.
        let now = value.unwrap_or(default);
        let knob = |now: f64| Knob { label: label.into(), min: tidy(min.min(now)), max: tidy(max.max(now)), step, group: "Case".into() };
        match place {
            Some(p) => {
                if let Some(v) = value {
                    (p.expression, p.comment) = (expression(v), String::new());
                } else if p.comment == planned(&p.expression) {
                    p.expression = expression(default);
                    p.comment = planned(&p.expression);
                }
                let kept = p.expression.trim_end_matches("mm").trim().parse().unwrap_or(now);
                p.knob = Some(knob(kept));
            }
            None => {
                let comment = if value.is_none() { planned(&expression(now)) } else { String::new() };
                self.doc.parameters.push(Parameter { name: name.into(), expression: expression(now), quantity: Quantity::Length, comment, knob: Some(knob(now)) })
            }
        }
    }

    fn forget_knob(&mut self, name: &str) {
        self.doc.parameters.retain(|p| p.name != name);
    }
}

/// A body's mesh, for measuring.
pub(crate) fn mesh_of(kernel: &Geometry, body: &Body<Solid>) -> Result<Mesh, String> {
    match &body.part {
        Some(part) => Ok(part.mesh()),
        None => kernel.tessellate(&body.solid, crate::worker::DISPLAY_TOLERANCE).map_err(|e| format!("{}: {e}", body.name)),
    }
}

/// The body `name` means, with a message that lists what there is.
pub(crate) fn body_named<'a>(doc: &Document, bodies: &'a [Body<Solid>], name: &str) -> Result<&'a Body<Solid>, String> {
    let near = || bodies.iter().position(|b| b.name.eq_ignore_ascii_case(name) || doc.features.get(b.created_by).is_some_and(|f| f.name.eq_ignore_ascii_case(name)));
    // A library part's id, if only one body is of it.
    let by_id = || {
        let mut of = bodies.iter().enumerate().filter(|(_, b)| b.part.as_ref().is_some_and(|p| p.id == name));
        of.next().filter(|_| of.next().is_none()).map(|(i, _)| i)
    };
    doc.find_body(bodies, name).or_else(near).or_else(by_id).map(|i| &bodies[i]).ok_or_else(|| {
        let names: Vec<&str> = bodies.iter().map(|b| b.name.as_str()).collect();
        format!("the design has no body \"{name}\" (bodies: {})", names.join(", "))
    })
}

/// What a body is called in a scene that is to follow it: its feature's
/// name, unless that made more than one.
pub(crate) fn lasting_name(doc: &Document, bodies: &[Body<Solid>], body: &Body<Solid>) -> String {
    let alone = bodies.iter().filter(|b| b.created_by == body.created_by).count() == 1;
    match doc.features.get(body.created_by) {
        Some(f) if alone && doc.find_body(bodies, &f.name).is_some_and(|i| std::ptr::eq(&bodies[i], body)) => f.name.clone(),
        _ => body.name.clone(),
    }
}

/// `Part2 (Seeed Studio XIAO)`: a body's name, and what it is when that
/// doesn't say.
pub(crate) fn title(body: &Body<Solid>, name: &str) -> String {
    match &body.part {
        Some(part) if !name.contains(&part.name) => format!("{name} ({})", part.name),
        _ => name.to_string(),
    }
}

/// The things that go in, by the names given (all library parts without).
fn gather(kernel: &Geometry, doc: &Document, bodies: &[Body<Solid>], options: &Options, report: &mut Report) -> Result<Vec<Thing>, String> {
    let chosen: Vec<&Body<Solid>> = match &options.parts[..] {
        // A box of a given size, or a skin, needs nothing in it.
        [none] if none == "none" => vec![],
        [] => {
            let parts: Vec<_> = bodies.iter().filter(|b| b.part.is_some()).collect();
            if parts.is_empty() && options.skin.is_none() && options.size.is_none() {
                let names: Vec<&str> = bodies.iter().map(|b| b.name.as_str()).collect();
                return Err(match names.len() {
                    0 => "the design has nothing to put a case round: place parts in it first (fission-app parts place), or give a --size".into(),
                    _ => format!("the design has no library parts, so say which bodies go in the case: --parts NAME,NAME (bodies: {})", names.join(", ")),
                });
            }
            parts
        }
        names => names.iter().map(|n| body_named(doc, bodies, n)).collect::<Result<_, _>>()?,
    };
    let library = Library::open();
    let mut out: Vec<Thing> = Vec::new();
    for body in chosen {
        let name = lasting_name(doc, bodies, body);
        if out.iter().any(|t| t.name == name) {
            continue;
        }
        let points = body.part.as_ref().map(|p| {
            // The points of the file the design was made with.
            let sha = match doc.features.get(body.created_by).map(|f| &f.kind) {
                Some(fission_model::FeatureKind::Part { sha256, .. }) => sha256.as_str(),
                _ => "",
            };
            let points = library.find(&p.id, sha).ok().flatten().map(|m| m.manifest.points).unwrap_or_default();
            (points, p.places.clone())
        });
        if let Some(part) = body.part.as_ref().filter(|p| !p.trust.verified()) {
            report.warnings.push(format!("{} is {}: it can be off by a millimetre, so measure the real one before printing round it", title(body, &name), part.trust.label()));
        }
        out.push(Thing { mesh: mesh_of(kernel, body)?, title: title(body, &name), name, library: points, screwed: false });
    }
    Ok(out)
}

/// Make the case and put it in the design as its scene.
pub fn make(kernel: &Geometry, doc: &Document, bodies: &[Body<Solid>], options: &Options) -> Result<(Document, Report), String> {
    // One that only defines nodes prints nothing yet, and they are kept.
    let prints = |s: &Scene| !s.pieces.is_empty() || s.root != Scene::default().root;
    if doc.scene.as_ref().is_some_and(prints) && !is_case(doc) && !options.replace {
        return Err("the design already has a scene, which the case would replace: --replace does that, or save the case to another file with --out".into());
    }
    for (what, v) in [("wall", options.wall), ("clearance", options.clearance), ("corner", options.corner), ("blend", options.blend)] {
        if v.is_some_and(|v| !(v >= 0.0 && v.is_finite())) || (what == "wall" && v.is_some_and(|v| v < 0.4)) {
            return Err(format!("--{what}: {} mm can't be printed", v.unwrap()));
        }
    }
    let frame = Isometry::frame([0.0; 3], options.up, None).ok_or("--up has no direction")?;
    let mut report = Report::default();
    let things = gather(kernel, doc, bodies, options, &mut report)?;
    let was = doc.scene.as_ref().filter(|_| is_case(doc));
    let mut doc = doc.clone();
    // What else the old scene defined stays, and so do its looks.
    let kept = |s: &Scene| Scene {
        define: s.define.iter().filter(|d| !d.name.starts_with("Case ")).cloned().collect(),
        color: s.color,
        material: s.material.clone(),
        cell: s.cell.clone(),
        ..Scene::default()
    };
    let looks: Vec<Piece> = was.map(|s| s.pieces.clone()).unwrap_or_default();
    doc.scene = Some(was.or(doc.scene.as_ref().filter(|s| !s.define.is_empty())).map_or_else(Scene::default, kept));
    doc.scene.as_mut().unwrap().cell = mm(options.cell);

    let mut m = Maker { kernel, bodies, doc, options, things, frame, ends: (0.0, 0.0), report, sculpt: false, on_split: false, funnels: vec![], base: vec![], lid: vec![], cuts: vec![], trees: Default::default() };
    m.knob(WALL, options.wall, 2.0, "Wall", (0.8, 5.0, 0.1));
    m.knob(CLEARANCE, options.clearance, 0.5, "Clearance", (0.1, 2.0, 0.05));
    if !m.things.is_empty() {
        let parts = m.things.iter().map(|t| Node::Body(t.name.clone())).collect();
        m.define(PARTS, union(parts));
        let names: Vec<&str> = m.things.iter().map(|t| t.title.as_str()).collect();
        let line = format!("room for {}, {} mm clear all round", names.join(", "), say(m.value(CLEARANCE)));
        m.report.made.push(line);
        m.ways();
    }
    // Round parts, the split is planned first: it says how high a hugging
    // case's posts are. In a given skin it is measured on the skin.
    let grown = options.skin.is_none() && options.size.is_none();
    if options.whole {
        m.forget_knob(SPLIT);
    }
    let mut normal = if grown && !options.whole { Some(fasten::plan(&mut m)?) } else { None };
    let posts = skin::make(&mut m)?;
    if !grown && !options.whole {
        normal = Some(fasten::plan(&mut m)?);
    }
    m.define(INSIDE, grow(uses(SKIN), format!("-{WALL}").as_str()));
    let mut split = normal.map(|n| fasten::split(&mut m, n)).transpose()?;
    openings::make(&mut m)?;
    hold::make(&mut m)?;
    if let Some(split) = &mut split {
        fasten::make(&mut m, split, posts)?;
    }
    let mut doc = finish(m, split.as_ref(), &looks);
    doc.0.apply_expressions();
    Ok(doc)
}

impl Maker<'_> {
    /// The ways the parts pass as the case goes together. Whatever holds
    /// them keeps out of these.
    fn ways(&mut self) {
        let (up, across) = (self.up(), self.across());
        let less = Num::from(format!("-{CLEARANCE}").as_str());
        let each = |f: &dyn Fn(Node) -> Node| union(self.things.iter().map(|t| f(Node::Body(t.name.clone()))).collect());
        let way_in = each(&|n| column(n, up, across, End::Bottom(less.clone()), End::Past, CLEARANCE));
        let way_up = each(&|n| column(n, up, across, End::Past, End::Top(CLEARANCE.into()), CLEARANCE));
        self.define(WAY_IN, way_in);
        self.define(WAY_UP, way_up);
    }
}

/// The scene's pieces, from everything that was made for them.
fn finish(mut m: Maker, split: Option<&fasten::Split>, looks: &[Piece]) -> (Document, Report) {
    let sculpt = m.sculpt;
    let shell = |m: &mut Maker, name: &str, inside: Vec<Node>| {
        if sculpt {
            // All that is made is the hollow, and that is cut out of the
            // sculpt once: nothing is joined on to its surface.
            if inside.is_empty() {
                return cut(uses(SKIN), vec![uses(INSIDE)]);
            }
            m.define(name, union(inside));
            return cut(uses(SKIN), vec![cut(uses(INSIDE), vec![uses(name)])]);
        }
        let shell = Node::Shell { node: Box::new(uses(SKIN)), thickness: WALL.into() };
        if inside.is_empty() {
            return shell;
        }
        m.define(name, union(inside));
        union(vec![shell, intersect(vec![uses(name), uses(SKIN)])])
    };
    if let (true, Some(size)) = (m.options.open && split.is_none(), m.options.size) {
        // All that is over the inside's ceiling.
        const FAR: f64 = 400.0;
        let over = Node::Exact(Shape::Box { center: mm3([0.0, 0.0, FAR / 2.0]), size: mm3([2.0 * FAR, 2.0 * FAR, FAR]), round: Num::ZERO });
        let by = [Num::ZERO, Num::ZERO, format!("{} - {WALL}", say(size[2])).as_str().into()];
        let over = Node::Move { node: Box::new(over), by, axis: mm3([0.0, 0.0, 1.0]), degrees: Num::ZERO, about: mm3([0.0; 3]) };
        let up = m.up();
        m.cuts.push(place(over, On::World, mm3([0.0; 3]), up, None));
        m.report.made.push("open at the top".into());
    }
    let cuts = std::mem::take(&mut m.cuts);
    let mut cutters = Vec::new();
    if !cuts.is_empty() {
        m.define(OPENINGS, union(cuts));
        cutters.push(uses(OPENINGS));
    }
    let (in_base, in_lid) = (std::mem::take(&mut m.base), std::mem::take(&mut m.lid));
    let (down, up) = (m.up().map(|x| -x), m.up());
    // A box stands on its floor, open side up. A head would stand on its
    // crown: it goes on the split, unless it has something to stand on.
    let stands = split.is_none() || !m.on_split;
    let base_up = if stands { up } else { down };
    let lid_up = if !sculpt || contact(&m, up) { down } else { up };
    if !stands || lid_up == up {
        let which = match (stands, lid_up == up) {
            (false, true) => "the base and the lid are",
            (false, false) => "the base is",
            _ => "the lid is",
        };
        m.report.made.push(format!("{which} printed standing on the split, as nothing else of the sculpt is flat{}", if lid_up == up && !split.is_some_and(|s| s.reaching.is_empty()) { "; the lid's lip then needs support, or --lip 0" } else { "" }));
    }
    let mut pieces = Vec::new();
    let mut piece = |name: &str, node: Node, up: Vec3| {
        let look = looks.iter().find(|p| p.name == name);
        pieces.push(Piece { name: name.into(), node, up: Some(dir3(up)), color: look.and_then(|l| l.color), material: look.and_then(|l| l.material.clone()) });
    };
    match split {
        None => {
            let inside = in_base.into_iter().chain(in_lid).collect();
            let node = cut(shell(&mut m, IN_BASE, inside), cutters);
            piece("Case", node, up);
        }
        Some(split) => {
            let holes = |m: &mut Maker, name: &str, cuts: &[Node]| {
                if cuts.is_empty() {
                    return vec![];
                }
                m.define(name, union(cuts.to_vec()));
                vec![uses(name)]
            };
            let (base_holes, lid_holes) = (holes(&mut m, BASE_HOLES, &split.base_cuts), holes(&mut m, LID_HOLES, &split.lid_cuts));
            let node = cut(shell(&mut m, IN_BASE, in_base), [vec![uses(ABOVE)], base_holes, cutters.clone()].concat());
            piece(BASE, node, base_up);
            let lid = cut(shell(&mut m, IN_LID, in_lid), vec![uses(BELOW)]);
            // What goes down into the base is joined on after the cut.
            let mut reaching = split.reaching.clone();
            if !split.hooks.is_empty() {
                m.define(HOOKS, union(split.hooks.clone()));
                reaching.push(uses(HOOKS));
            }
            let whole = if reaching.is_empty() { lid } else { union([vec![lid], reaching].concat()) };
            piece(LID, cut(whole, [lid_holes, cutters].concat()), lid_up);
        }
    }
    m.doc.scene.as_mut().unwrap().pieces = pieces;
    (m.doc, m.report)
}

/// Whether the skin has something flat to stand on, with `way` down.
fn contact(m: &Maker, way: Vec3) -> bool {
    /// Less than this, in mm², is standing on a point.
    const LEAST: f64 = 100.0;
    const NEAR: f64 = 0.3;
    let Ok((mesh, _)) = m.tree(&uses(SKIN)).and_then(|t| m.kernel.mesh_scene(&t, crate::worker::DISPLAY_TOLERANCE, 0.0).map_err(|e| e.to_string())) else { return true };
    let at = |i: u32| mesh.positions[i as usize].map(f64::from);
    let far = mesh.positions.iter().map(|p| dot(p.map(f64::from), way)).fold(f64::NEG_INFINITY, f64::max);
    let low = |t: &&[u32]| t.iter().all(|&i| dot(at(i), way) > far - NEAR);
    let area = |t: &[u32]| {
        let [a, b, c] = [at(t[0]), at(t[1]), at(t[2])];
        let (u, v): (Vec3, Vec3) = (std::array::from_fn(|k| b[k] - a[k]), std::array::from_fn(|k| c[k] - a[k]));
        dot([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]], way) / 2.0
    };
    mesh.indices.chunks_exact(3).filter(low).map(area).sum::<f64>() > LEAST
}

/// A Place, in short.
pub(crate) fn place(node: Node, on: On, at: [Num; 3], z: Vec3, x: Option<Vec3>) -> Node {
    Node::Place { node: Box::new(node), on, at, z: dir3(z), x: x.map(dir3) }
}
