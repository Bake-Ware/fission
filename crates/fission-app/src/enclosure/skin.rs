//! The case's outer skin: one node, with an inside and an outside, that
//! everything else is made from. Grown round the parts, a box of a given
//! size, or a body somebody else drew.

use fission_model::scene::{End, Node, On, Outline, Profile, Shape};
use fission_model::{Num, OriginPlane};
use serde::{Deserialize, Serialize};

use super::fasten::{self, Post};
use super::{column, field, grow, intersect, mm, place, say, union, uses, Maker, BLEND, CLEARANCE, CONTENTS, CORNER, PARTS, SKIN, SPLIT, WALL};

/// How closely a grown case follows its parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Style {
    /// A plain box with round corners.
    Box,
    /// One outline round all of them, as a cloth pulled round would lie.
    Soft,
    /// Each part's own outline and height, flowing into the next.
    Hug,
}

impl Style {
    pub fn parse(text: &str) -> Result<Style, String> {
        match text {
            "box" => Ok(Style::Box),
            "soft" => Ok(Style::Soft),
            "hug" => Ok(Style::Hug),
            other => Err(format!("--style is box, soft or hug, not '{other}'")),
        }
    }
}

/// A Soft case fills notches narrower than twice this.
const FILL: f64 = 15.0;

/// Between the wall and the parts there is room for the lid's lip.
pub fn lip_room(m: &Maker) -> f64 {
    if m.options.whole || m.options.lip <= 0.0 { 0.0 } else { fasten::LIP_GAP + fasten::LIP_THICK }
}

/// Define the skin. Posts are only planned here for a case grown round its
/// parts, which makes room for them; in a given skin they go where there is
/// room (see [`fasten::make`]).
pub fn make(m: &mut Maker) -> Result<Vec<Post>, String> {
    if let Some(name) = &m.options.skin {
        return given(m, name.clone()).map(|()| vec![]);
    }
    let corner: f64 = if m.options.style == Style::Hug { 6.0 } else { 5.0 };
    let corner = corner.max(m.value(WALL));
    m.knob(CORNER, m.options.corner, corner, "Corner rounding", (0.0, 20.0, 0.5));
    match m.options.size {
        Some(size) => sized(m, size).map(|()| vec![]),
        None => grown(m),
    }
}

/// So that hollowing it follows its outside, whatever it is made of.
fn whole(m: &Maker, node: Node) -> Node {
    Node::Measured { node: Box::new(node), cell: mm(m.options.cell) }
}

fn given(m: &mut Maker, name: String) -> Result<(), String> {
    for unused in [CORNER, BLEND] {
        m.forget_knob(unused);
    }
    let node = if m.defines(&name) {
        uses(&name)
    } else {
        let body = super::body_named(&m.doc, m.bodies, &name)?;
        if body.part.is_some() {
            return Err(format!("--skin: {} is a library part, which isn't printed", body.name));
        }
        Node::Body(super::lasting_name(&m.doc, m.bodies, body))
    };
    m.sculpt = m.kernel.keeps(&m.tree(&node)?);
    let node = whole(m, node);
    m.define(SKIN, node);
    m.on_split = m.sculpt && !m.options.whole && !super::contact(m, m.up().map(|x| -x));
    let kept = if m.sculpt { ", with its own surface kept" } else { "" };
    m.report.made.push(format!("the outside is {name}{kept}, {} mm thick", say(m.value(WALL))));
    credit(m, &name);
    Ok(())
}

/// Whose the mesh in the skin is, for whoever prints it.
fn credit(m: &mut Maker, name: &str) {
    let mesh = |f: &fission_model::Feature| match &f.kind {
        fission_model::FeatureKind::ImportMesh { title, author, license, .. } if f.name == name || title == name => {
            let title = if title.is_empty() { &f.name } else { title };
            let by = if author.is_empty() { String::new() } else { format!(" by {author}") };
            Some(format!("{title}{by}: {}", if license.is_empty() { "its licence isn't recorded in the design, so see that it may be changed and shared" } else { license }))
        }
        _ => None,
    };
    let lines: Vec<String> = m.doc.features.iter().filter_map(mesh).collect();
    m.report.made.extend(lines);
}

/// Grown by the wall all round, so its top edges are round, and cut flat
/// where it stands: `room` starts a wall lower than what is in it, and
/// `floor` is everything from there up.
fn standing(room: Node, floor: Node) -> Node {
    intersect(vec![grow(room, WALL), floor])
}

fn sized(m: &mut Maker, size: [f64; 3]) -> Result<(), String> {
    let wall = m.value(WALL);
    if size.iter().any(|s| !(*s > 2.0 * wall + 1.0 && s.is_finite())) {
        return Err(format!("--size: {} x {} x {} mm leaves nothing inside {} mm walls", say(size[0]), say(size[1]), say(size[2]), say(wall)));
    }
    // An upright box from z = 0, all of it a wall smaller but the bottom.
    let rect = |by: f64, round: Num, height: Num| {
        let side = |s: f64| Num::from(format!("{} - ({by}) * {WALL}", say(s)).as_str());
        let profile = Profile::Rect { plane: OriginPlane::XY, offset: Num::ZERO, center: [Num::ZERO, Num::ZERO], size: [side(size[0]), side(size[1])], round };
        field(Shape::Extrude { profile, distance: height, symmetric: false, round: Num::ZERO })
    };
    let node = standing(rect(2.0, inner_round(), format!("{} - {WALL}", say(size[2])).as_str().into()), rect(-2.0, Num::ZERO, mm(size[2] + 10.0)));
    let (up, across) = (m.up(), m.across());
    let node = if m.things.is_empty() {
        place(node, On::World, [Num::ZERO, Num::ZERO, Num::ZERO], up, Some(across))
    } else {
        // Round the middle of the parts, which stand on its floor.
        // With room for their plugs, which can be lower than they are.
        let contents = [vec![uses(PARTS)], (0..m.things.len()).flat_map(|i| super::openings::stubs(m, i)).collect()].concat();
        m.define(CONTENTS, union(contents));
        let on = On::Box { of: Box::new(uses(CONTENTS)), side: [Num::ZERO, Num::ZERO, Num::Value(-1.0)] };
        place(node, on, [Num::ZERO, Num::ZERO, format!("-({WALL} + {CLEARANCE})").as_str().into()], up, Some(across))
    };
    m.define(SKIN, node);
    m.report.made.push(format!("a box {} x {} x {} mm outside, {} mm thick", say(size[0]), say(size[1]), say(size[2]), say(wall)));
    Ok(())
}

/// The corner radius before the wall is grown on.
fn inner_round() -> Num {
    format!("max({CORNER} - {WALL}; 0)").as_str().into()
}

fn grown(m: &mut Maker) -> Result<Vec<Post>, String> {
    let posts = fasten::posts_round_parts(m)?;
    let mut contents = vec![uses(PARTS)];
    let plugs: Vec<Vec<Node>> = (0..m.things.len()).map(|i| super::openings::stubs(m, i)).collect();
    contents.extend(plugs.iter().flatten().cloned());
    contents.extend(posts.iter().map(|p| p.stub()));
    m.define(CONTENTS, union(contents));
    let tree = m.tree(&uses(CONTENTS))?;
    m.ends = fission_kernel::Kernel::scene_reach(m.kernel, &tree, m.up()).map_err(|e| e.to_string())?;

    let (up, across) = (m.up(), m.across());
    let gap = Num::from(format!("{CLEARANCE} + {}", say(lip_room(m))).as_str());
    let floor = || End::BottomOf(Box::new(uses(CONTENTS)), format!("-({CLEARANCE} + {WALL})").as_str().into());
    let round = |node: Node, to: End, outline: Outline| {
        let mut c = column(node, up, across, floor(), to, gap.clone());
        if let Node::Column { outline: o, round, .. } = &mut c {
            (*o, *round) = (outline, inner_round());
        }
        c
    };
    let top = End::TopOf(Box::new(uses(CONTENTS)), CLEARANCE.into());
    if m.options.style != Style::Hug {
        m.forget_knob(BLEND);
    }
    let room = match m.options.style {
        Style::Box => round(uses(CONTENTS), top, Outline::Box),
        Style::Soft => round(uses(CONTENTS), top, Outline::Close(FILL)),
        Style::Hug => {
            m.knob(BLEND, m.options.blend, 6.0, "Blend", (0.0, 20.0, 0.5));
            let body = |name: &str| Box::new(Node::Body(name.into()));
            let height = |t: &super::Thing| m.bounds([&t.mesh]).map_or(0.0, |b| b.1[2]);
            let lowest = m.things.iter().min_by(|a, b| height(a).total_cmp(&height(b))).expect("a grown case has parts");
            // As high as the lowest of them it is one, so it stays in one
            // piece; above that, each part has its own.
            let mut one = round(uses(CONTENTS), End::TopOf(body(&lowest.name), CLEARANCE.into()), Outline::Close(FILL));
            if let (Node::Column { through, .. }, false) = (&mut one, m.options.whole) {
                // And over the split, or the base would have a roof over the
                // low ones, and they couldn't be put in.
                *through = Some(End::BottomOf(Box::new(uses(PARTS)), format!("{SPLIT} + 0.5").as_str().into()));
            }
            let mut nodes = vec![one];
            for (t, plugs) in m.things.iter().zip(plugs) {
                let node = union([vec![*body(&t.name)], plugs].concat());
                nodes.push(round(node, End::Top(CLEARANCE.into()), Outline::default()));
            }
            // And the posts reach over the split.
            let over = End::BottomOf(Box::new(uses(PARTS)), format!("{SPLIT} + {}", say(fasten::over_split(m.options))).as_str().into());
            nodes.extend(posts.iter().map(|p| round(p.stub(), over.clone(), Outline::default())));
            Node::Union { nodes, blend: BLEND.into() }
        }
    };
    let ground = Node::Column {
        node: Box::new(uses(CONTENTS)),
        along: super::dir3(up),
        across: Some(super::dir3(across)),
        from: floor(),
        to: End::Past,
        through: None,
        grow: mm(100.0),
        outline: Outline::Box,
        round: Num::ZERO,
        blend: Num::ZERO,
    };
    let node = standing(room, ground);
    // One extrusion knows how deep it is; what several make is measured.
    let node = if m.options.style == Style::Hug { whole(m, node) } else { node };
    m.define(SKIN, node);
    let how = match m.options.style {
        Style::Box => "a box with round corners",
        Style::Soft => "one soft outline round everything",
        Style::Hug => "a skin that hugs the parts",
    };
    m.report.made.push(format!("{how}, {} mm thick, flat underneath", say(m.value(WALL))));
    Ok(posts)
}
