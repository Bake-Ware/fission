//! The enclosure's steps on their own, for a design that wants one of them
//! and not a whole case: standoffs from a board's holes, cutting a body in
//! two, and a snap hook between two pieces. (A hollow box of a given size is
//! a case round nothing: see [`super::Options::size`].)

use fission_kernel::Isometry;
use fission_model::scene::{Named, Node, On, Piece, Shape};
use fission_model::{Body, Document, Num, Scene};
use serde::{Deserialize, Serialize};

use super::fasten::Screw;
use super::{column, cut, dir3, field, mm, mm3, place, rod, say, union, uses, Report, Vec3, BASE, HOOKS, LID};
use crate::app::Solid;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Alone {
    /// Standoffs under every mounting hole of a part, `height` long, on a
    /// plate `plate` thick (0: none).
    Standoffs { part: String, height: f64, plate: f64 },
    /// The scene (or a body) in two pieces, cut by the plane through `at`
    /// facing `normal`.
    Split { body: Option<String>, at: Vec3, normal: Vec3 },
    /// A snap hook on the second of two pieces that catches in the first,
    /// at a point where they meet; `wide` is the way it is wide.
    Snap { at: Vec3, wide: Option<Vec3>, deep: f64 },
}

pub fn make(doc: &Document, bodies: &[Body<Solid>], what: &Alone) -> Result<(Document, Report), String> {
    let mut doc = doc.clone();
    let mut report = Report::default();
    match what {
        Alone::Standoffs { part, height, plate } => {
            let node = standoffs(&doc, bodies, part, *height, *plate, &mut report)?;
            add(&mut doc, node);
        }
        Alone::Split { body, at, normal } => {
            let node = match (body, &doc.scene) {
                (Some(name), _) => {
                    let body = super::body_named(&doc, bodies, name)?;
                    if body.part.is_some() {
                        return Err(format!("{} is a library part, which isn't printed", body.name));
                    }
                    Node::Body(super::lasting_name(&doc, bodies, body))
                }
                (None, Some(s)) if s.pieces.is_empty() => s.root.clone(),
                (None, Some(s)) if s.pieces.len() == 1 => s.pieces[0].node.clone(),
                (None, Some(_)) => return Err("the scene is in several pieces already".into()),
                (None, None) => return Err("the design has no scene, so say which body to split: --body NAME".into()),
            };
            split(&mut doc, node, *at, *normal)?;
            report.made.push(format!("two pieces, {BASE} and {LID}, cut exactly at ({}, {}, {})", say(at[0]), say(at[1]), say(at[2])));
        }
        Alone::Snap { at, wide, deep } => snap(&mut doc, *at, *wide, *deep, &mut report)?,
    }
    doc.apply_expressions();
    Ok((doc, report))
}

/// Join a node to what the scene prints: to its first piece, if it has
/// several.
fn add(doc: &mut Document, node: Node) {
    let scene = doc.scene.get_or_insert_with(|| Scene { cell: mm(0.4), ..Scene::default() });
    let old = match scene.pieces.first_mut() {
        Some(piece) => &mut piece.node,
        None => &mut scene.root,
    };
    let empty = matches!(old, Node::Union { nodes, .. } if nodes.is_empty());
    *old = if empty { node } else { union(vec![old.clone(), node]) };
}

fn standoffs(doc: &Document, bodies: &[Body<Solid>], part: &str, height: f64, plate: f64, report: &mut Report) -> Result<Node, String> {
    let body = super::body_named(doc, bodies, part)?;
    let placed = body.part.as_ref().ok_or_else(|| format!("{} isn't a library part, so its holes have no names here", body.name))?;
    let library = fission_parts::Library::open();
    let points = library.find(&placed.id, "")?.ok_or_else(|| format!("the part '{}' isn't in the library", placed.id))?.manifest.points;
    if points.holes.is_empty() {
        return Err(format!("the library names no mounting holes for {}: add them with fission-app parts points {} FILE.ron", placed.name, placed.id));
    }
    let name = super::lasting_name(doc, bodies, body);
    let on = |node: Node, hole: &fission_parts::Hole| place(node, On::Part(name.clone()), mm3(hole.at), hole.axis, None);
    let (mut solid, mut cuts) = (Vec::new(), Vec::new());
    let mut used: Option<&fission_parts::Hole> = None;
    for (i, hole) in points.holes.iter().enumerate() {
        let threaded = !hole.thread.is_empty();
        let screw = if threaded { Screw::named(&hole.thread) } else { Screw::through(hole.diameter) };
        let Some(screw) = screw else {
            report.skip(format!("{name}: hole {}", i + 1), format!("no screw is known for it ({} mm {})", say(hole.diameter), hole.thread));
            continue;
        };
        let need = if threaded { screw.head_height } else { screw.nut_height };
        if height + plate < need + 1.5 {
            return Err(format!("standoffs {} mm long on {} mm have no room for the screws' {}: they need {} together", say(height), say(plate), if threaded { "heads" } else { "nuts" }, say(need + 1.5)));
        }
        let end = height + plate;
        solid.push(on(field(rod(mm(screw.post()), 0.0, end)), hole));
        let sink = if threaded { screw.head_room(end - need, end + 5.0) } else { screw.nut_room(end - need, end + 5.0) };
        cuts.push(on(union(vec![screw.hole(-1.0, end + 1.0), sink]), hole));
        used.get_or_insert(hole);
    }
    let Some(hole) = used else { return Err("none of its holes takes a screw that is known here".into()) };
    let count = solid.len();
    if plate > 0.0 {
        // As wide as the part, at the far ends of the standoffs.
        let place = placed.places[0];
        let (at, out) = (place.point(hole.at), place.dir(hole.axis));
        let level = super::dot(at, out) + height;
        use fission_model::scene::End;
        solid.push(column(Node::Body(name.clone()), out, across(out), End::At(mm(level)), End::At(mm(level + plate)), mm(1.0)));
    }
    report.made.push(format!("{count} standoffs for {name}, {} mm long{}", say(height), if plate > 0.0 { format!(", on a plate {} mm thick", say(plate)) } else { String::new() }));
    Ok(cut(union(solid), cuts))
}

fn across(z: Vec3) -> Vec3 {
    Isometry::frame([0.0; 3], z, None).map_or([1.0, 0.0, 0.0], |f| std::array::from_fn(|r| f.turn[r][0]))
}

/// Half of space over (or under) z = 0, to Place.
fn half(up: bool) -> Node {
    const FAR: f64 = 400.0;
    let z = if up { FAR / 2.0 } else { -FAR / 2.0 };
    Node::Exact(Shape::Box { center: mm3([0.0, 0.0, z]), size: mm3([2.0 * FAR, 2.0 * FAR, FAR]), round: Num::ZERO })
}

fn split(doc: &mut Document, node: Node, at: Vec3, normal: Vec3) -> Result<(), String> {
    Isometry::frame([0.0; 3], normal, None).ok_or("--normal has no direction")?;
    let tool = |up: bool| place(half(up), On::World, mm3(at), normal, None);
    let down = normal.map(|x| -x);
    let piece = |name: &str, tool: Node, up: Vec3| Piece { name: name.into(), node: cut(node.clone(), vec![tool]), up: Some(dir3(up)), color: None, material: None };
    let pieces = vec![piece(BASE, tool(true), normal), piece(LID, tool(false), down)];
    let scene = doc.scene.get_or_insert_with(|| Scene { cell: mm(0.4), ..Scene::default() });
    scene.root = Scene::default().root;
    scene.pieces = pieces;
    Ok(())
}

fn snap(doc: &mut Document, at: Vec3, wide: Option<Vec3>, deep: f64, report: &mut Report) -> Result<(), String> {
    let scene = doc.scene.as_mut().filter(|s| s.pieces.len() == 2).ok_or("a snap hook goes between two pieces: split the design first (fission-app enclosure split)")?;
    let up = scene.pieces[0].up.clone().ok_or_else(|| format!("{} doesn't say which way is up", scene.pieces[0].name))?;
    let up: Vec<f64> = up.iter().filter_map(|n| if let Num::Value(v) = n { Some(*v) } else { None }).collect();
    let up: Vec3 = up.try_into().map_err(|_| "the first piece's up isn't plain numbers".to_string())?;
    let parts = super::fasten::snap_alone(deep)?;
    let on = |node: Node| place(node, On::World, mm3(at), up, wide);
    // Under one name with those there are, so a check knows that they bend.
    let hook = on(parts.hook);
    let known = match scene.define.iter_mut().find(|d| d.name == HOOKS) {
        Some(Named { node: Node::Union { nodes, .. }, .. }) => {
            nodes.push(hook);
            true
        }
        Some(_) => return Err(format!("the scene's \"{HOOKS}\" isn't a Union, so this one can't join it")),
        None => {
            scene.define.push(Named { name: HOOKS.into(), node: union(vec![hook]) });
            false
        }
    };
    let [base, lid] = &mut scene.pieces[..] else { unreachable!("there are two") };
    base.node = cut(union(vec![base.node.clone(), on(parts.base)]), vec![on(parts.slot)]);
    lid.node = union([vec![lid.node.clone(), on(parts.lid)], if known { vec![] } else { vec![uses(HOOKS)] }].concat());
    report.made.push(format!("a snap hook from {} into {} at ({}, {}, {}), {} mm deep", lid.name, base.name, say(at[0]), say(at[1]), say(at[2]), say(deep)));
    Ok(())
}
