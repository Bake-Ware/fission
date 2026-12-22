//! Meshes from files in designs, on OpenCascade: found again, hollowed, and
//! tried round parts. Every mesh is made here, and then only read.

use std::path::{Path, PathBuf};

use fission_field::Field;
use fission_kernel::{Kernel as _, Mesh};
use fission_model::scene::Node;
use fission_model::{Body, FeatureStatus, Operation, Scene, Sketch};
use fission_parts::Trust;

use super::*;
use crate::app::{Geometry, Solid};
use crate::parts_tests::{block, placed, Shelf};

fn kernel() -> Geometry {
    fission_field::Hybrid(fission_occt::Occt)
}

/// A folder of its own for one test, with a store for meshes in it.
struct Desk(PathBuf);

impl Desk {
    fn new(name: &str) -> Desk {
        let dir = std::env::temp_dir().join(format!("fission-mesh-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Desk(dir)
    }

    fn path(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }

    fn keep(&self, name: &str, field: &Field, cell: f64) -> PathBuf {
        let path = self.path(name);
        crate::app::write_meshes(&[("it".into(), fission_field::mesh::build(field, cell))], &path).unwrap();
        path
    }

    /// `fission-app mesh` with these words, for the steps that need no
    /// kernel: what it says, and whether all is well.
    fn say(&self, words: &str) -> Result<(String, bool), String> {
        let word = |w: &str| if [".stl", ".obj", ".3mf", ".fission"].iter().any(|e| w.ends_with(e)) { self.path(w).display().to_string() } else { w.to_string() };
        let words: Vec<String> = words.split_whitespace().map(word).collect();
        self.run(|| work(&words))
    }

    fn run<T>(&self, f: impl FnOnce() -> T) -> T {
        meshes::with_store(&self.path("store"), f)
    }

    fn design(&self, name: &str) -> Document {
        let path = self.path(name);
        let mut doc = Document::read_from(&path, &std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(doc.apply_expressions(), Vec::<String>::new());
        doc
    }

    fn built(&self, k: &Geometry, doc: &Document) -> (Vec<Body<Solid>>, Vec<FeatureStatus>) {
        let regen = self.run(|| doc.regenerate(k));
        (regen.bodies, regen.status)
    }
}

impl Drop for Desk {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn ball(radius: f64) -> Field {
    Field::sphere([3.0, 4.0, 5.0], radius)
}

fn size(k: &Geometry, body: &Body<Solid>) -> (Vec3, Vec3) {
    k.bounds(&body.solid).unwrap().unwrap()
}

fn warning(status: &FeatureStatus) -> &str {
    if let FeatureStatus::Warning(w) = status { w } else { panic!("{status:?}") }
}

#[test]
fn a_mesh_goes_in_a_design_at_the_height_asked_for() {
    let (desk, k) = (Desk::new("add"), kernel());
    // Twice as tall lying on its side.
    desk.keep("egg.stl", &Field::capsule([0.0; 3], [20.0, 0.0, 0.0], 10.0, 10.0), 1.0);
    let (text, ok) = desk.say("add d.fission egg.stl --height 80 --turn 0,90,0 --at 5,6,7 --license CC0 --author Somebody --source https://sculpts.example/egg").unwrap();
    assert!(ok && text.contains("clean solid") && text.contains(" x 80 mm, 1.99") && text.contains("mesh1_scale"), "{text}");
    let doc = desk.design("d.fission");
    let (bodies, status) = desk.built(&k, &doc);
    assert_eq!(status, [FeatureStatus::Ok]);
    let (lo, hi) = size(&k, &bodies[0]);
    for (got, want) in lo.into_iter().chain(hi).zip([-15.0, -14.0, 7.0, 25.0, 26.0, 87.0]) {
        assert!((got - want).abs() < 0.2, "{lo:?} {hi:?}");
    }
    let volume = std::f64::consts::PI * 400.0 * 40.0 + 4.0 / 3.0 * std::f64::consts::PI * 8000.0;
    assert!((k.volume(&bodies[0].solid) / volume - 1.0).abs() < 0.01);
    // What it is stays with the design, and its size is a knob.
    let text = std::fs::read_to_string(desk.path("d.fission")).unwrap();
    for part in ["path: \"egg.stl\"", "license: \"CC0\"", "author: \"Somebody\"", "https://sculpts.example/egg"] {
        assert!(text.contains(part), "{text}");
    }
    let mut half = doc.clone();
    half.set_knob("mesh1_scale", "1").unwrap();
    half.apply_expressions();
    let (lo, hi) = size(&k, &desk.built(&k, &half).0[0]);
    assert!((hi[2] - lo[2] - 40.0).abs() < 0.2 && (lo[2] - 7.0).abs() < 1e-6, "{lo:?} {hi:?}");
    // Units a file doesn't name can be, and an odd size is remarked on.
    let (text, _) = desk.say("add e.fission egg.stl --unit m").unwrap();
    assert!(text.contains("m at its longest") && text.contains("--license"), "{text}");
    assert!(desk.say("add e.fission egg.stl --hieght 3").unwrap_err().contains("no --hieght"));
    assert!(desk.say("add e.fission egg.stl --height 3 --scale 2").unwrap_err().contains("give one"));
}

#[test]
fn a_design_finds_its_mesh_again_or_says_what_is_wrong() {
    let (desk, k) = (Desk::new("find"), kernel());
    desk.keep("head.stl", &ball(10.0), 1.0);
    desk.say("add d.fission head.stl --source https://sculpts.example/head").unwrap();
    let volume = |doc: &Document| {
        let (bodies, status) = desk.built(&k, doc);
        (bodies.first().map(|b| k.volume(&b.solid)), status[0].clone())
    };
    let (Some(first), FeatureStatus::Ok) = volume(&desk.design("d.fission")) else { panic!() };

    // The design and its mesh go somewhere else together.
    std::fs::create_dir(desk.path("other")).unwrap();
    for file in ["d.fission", "head.stl"] {
        std::fs::copy(desk.path(file), desk.path("other").join(file)).unwrap();
    }
    let moved = desk.path("other/d.fission");
    let doc = Document::read_from(&moved, &std::fs::read_to_string(&moved).unwrap()).unwrap();
    let FeatureKind::ImportMesh { path, .. } = &doc.features[0].kind else { panic!() };
    assert_eq!(Path::new(path), desk.path("other/head.stl"));
    assert_eq!(volume(&doc), (Some(first), FeatureStatus::Ok));

    // Saved over: the kept copy is used, and it says so.
    desk.keep("head.stl", &ball(12.0), 1.0);
    let (v, status) = volume(&desk.design("d.fission"));
    assert_eq!(v, Some(first));
    assert!(warning(&status).contains("has changed since it was put in this design"), "{status:?}");
    // Taken as the new version, on purpose.
    let (text, _) = desk.say("find d.fission head.stl").unwrap();
    assert!(text.contains("a different file"), "{text}");
    let (Some(second), FeatureStatus::Ok) = volume(&desk.design("d.fission")) else { panic!() };
    assert!((second / first - 1.728).abs() < 0.02);

    // Gone: the copy again.
    std::fs::rename(desk.path("head.stl"), desk.path("elsewhere.stl")).unwrap();
    let (v, status) = volume(&desk.design("d.fission"));
    assert_eq!(v, Some(second));
    assert!(warning(&status).contains("is missing, so the copy"), "{status:?}");
    // No copy either, as on another machine.
    std::fs::remove_dir_all(desk.path("store")).unwrap();
    let (v, status) = volume(&desk.design("d.fission"));
    let FeatureStatus::Error(why) = &status else { panic!("{status:?}") };
    assert!(v.is_none() && why.contains("is missing") && why.contains("https://sculpts.example/head") && why.contains("mesh find"), "{why}");
    let (text, _) = desk.say("find d.fission elsewhere.stl").unwrap();
    assert!(text.contains("the same file, somewhere else"), "{text}");
    assert_eq!(volume(&desk.design("d.fission")), (Some(second), FeatureStatus::Ok));
    // A different file in its place, and no copy to go by.
    std::fs::remove_dir_all(desk.path("store")).unwrap();
    desk.keep("elsewhere.stl", &ball(10.0), 1.0);
    let (_, status) = volume(&desk.design("d.fission"));
    assert!(warning(&status).contains("isn't the file this design was made with"), "{status:?}");
}

#[test]
fn a_mesh_too_open_to_trust_is_refused_unless_told_otherwise() {
    let (desk, k) = (Desk::new("open"), kernel());
    // Its top half only, with nothing under it: a shell with an open rim.
    let whole = fission_field::mesh::build(&Field::sphere([0.0; 3], 10.0), 1.0);
    let low = |t: &&[u32]| t.iter().all(|&i| whole.positions[i as usize][2] > -2.0);
    let open = Mesh { positions: whole.positions.clone(), indices: whole.indices.chunks_exact(3).filter(low).flatten().copied().collect(), ..Mesh::default() };
    crate::app::write_meshes(&[("open".into(), open.clone())], &desk.path("flat.stl")).unwrap();
    // Bitten open all over, it can't be told in from out.
    let bitten = |t: &(usize, &[u32])| t.0 % 3 != 0;
    let bitten = Mesh { indices: whole.indices.chunks_exact(3).enumerate().filter(bitten).flat_map(|t| t.1).copied().collect(), ..open.clone() };
    crate::app::write_meshes(&[("bitten".into(), bitten)], &desk.path("bitten.stl")).unwrap();

    let (text, ok) = desk.say("report flat.stl").unwrap();
    assert!(ok && text.contains("1 hole") && text.contains("flat, as where it was cut off"), "{text}");
    let (text, ok) = desk.say("report bitten.stl").unwrap();
    assert!(!ok && text.contains("not to be trusted as a solid"), "{text}");
    let (json, _) = desk.say("report bitten.stl --json").unwrap();
    let json: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(json["trusted"], false);
    assert!(json["report"]["hole_count"].as_u64().unwrap() > 10);

    assert!(desk.say("add d.fission bitten.stl").unwrap_err().contains("--anyway"));
    assert!(!desk.path("d.fission").exists());
    let (_, ok) = desk.say("add d.fission bitten.stl --anyway").unwrap();
    assert!(!ok);
    let (_, status) = desk.built(&k, &desk.design("d.fission"));
    assert!(warning(&status[0]).contains("too open to trust"), "{status:?}");
    // Asked for without that, the design says why not.
    let mut doc = desk.design("d.fission");
    if let FeatureKind::ImportMesh { anyway, .. } = &mut doc.features[0].kind {
        *anyway = false;
    }
    let (_, status) = desk.built(&k, &doc);
    assert!(matches!(&status[0], FeatureStatus::Error(e) if e.contains("too open")), "{status:?}");
}

/// The hollow of a design's mesh, measured.
fn hollowed(desk: &Desk, k: &Geometry, doc: &Document, task: &Hollow) -> (inside::Hollowed, Mesh) {
    let (bodies, _) = desk.built(k, doc);
    let doc = inside::hollow(doc, &bodies, task).unwrap();
    let doc = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    let tree = doc.scene_pieces(&bodies).unwrap().unwrap().remove(0);
    let (mesh, report) = k.mesh_scene(&tree.tree, crate::app::EXPORT_TOLERANCE, doc.scene_cell().unwrap().unwrap()).unwrap();
    let printed = [crate::worker::Printed { name: tree.name, mesh: mesh.clone(), report, up: None }];
    (inside::hollowed(k, &doc, &bodies, task, &printed).unwrap(), mesh)
}

#[test]
fn hollowing_measures_the_wall_and_finds_pockets_and_thin_places() {
    let (desk, k) = (Desk::new("hollow"), kernel());
    // Two balls with a neck between them too narrow to be hollow, and a
    // blade 0.5 mm thick on one of them.
    let join = |a: &Field, b: &Field| Field::boolean(a, b, fission_kernel::BooleanOp::Union, fission_field::Edge::Sharp);
    let shape = join(&join(&Field::sphere([0.0; 3], 14.0), &Field::sphere([32.0, 0.0, 0.0], 12.0)), &Field::capsule([0.0; 3], [32.0, 0.0, 0.0], 1.9, 1.9));
    let shape = join(&shape, &Field::cuboid([0.0, 0.0, 15.0], [10.0, 0.5, 10.0], 0.0));
    desk.keep("twins.stl", &shape, 0.4);
    desk.say("add d.fission twins.stl --no-bed").unwrap();
    let task = Hollow { wall: Some(2.0), ..Hollow::default() };
    let (found, mesh) = hollowed(&desk, &k, &desk.design("d.fission"), &task);
    assert!(found.closed, "{found:?}");
    assert_eq!(found.pockets.len(), 2, "{found:?}");
    let room = |r: f64| 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
    for (pocket, (r, x)) in found.pockets.iter().zip([(12.0, 0.0), (10.0, 32.0)]) {
        assert!((pocket.volume / room(r) - 1.0).abs() < 0.02 && (pocket.at[0] - x).abs() < 1.0, "{pocket:?}");
    }
    let wall = found.thinnest.as_ref().unwrap().thick;
    assert!((1.93..2.02).contains(&wall), "{wall}");
    // The blade, and nothing else, is too thin.
    assert!(!found.thin.is_empty() && found.thin.iter().all(|t| t.at[2] > 13.0 && (t.thick - 0.5).abs() < 0.1), "{:?}", found.thin);
    let text = found.describe();
    assert!(text.contains("2 separate pockets") && text.contains("TOO THIN") && text.contains("no way out"), "{text}");
    // The outside is the file's own.
    assert!(found.outside.contains("kept, with the file's own triangles"), "{}", found.outside);
    let own = Field::sampled(&mesh, 0.0).unwrap();
    let file = fission_model::meshfile::read(&desk.path("twins.stl")).unwrap();
    let mut off: Vec<f64> = file.soup.points.iter().step_by(7).map(|p| own.eval(*p).abs()).collect();
    off.sort_by(f64::total_cmp);
    // But for where the file's surface ran through itself along the seams.
    assert!(off[off.len() * 98 / 100] < 1e-5 && off[off.len() - 1] < 0.01, "{:?}", &off[off.len() - 5..]);

    // One ball: one room, all of it reached, and the knob moves the wall.
    desk.keep("ball.stl", &ball(15.0), 0.6);
    desk.say("add one.fission ball.stl").unwrap();
    let (found, _) = hollowed(&desk, &k, &desk.design("one.fission"), &Hollow { wall: Some(3.0), ..Hollow::default() });
    assert!(found.pockets.len() == 1 && found.thin.is_empty() && found.solid_share == 0.0, "{found:?}");
    assert!((found.pockets[0].volume / room(12.0) - 1.0).abs() < 0.02);
    // Never over a scene that is something else.
    let mut doc = desk.design("one.fission");
    doc.scene = Some(Scene { root: Node::Body("Mesh1".into()), ..Scene::default() });
    let (bodies, _) = desk.built(&k, &doc);
    assert!(inside::hollow(&doc, &bodies, &Hollow::default()).unwrap_err().contains("--replace"));
}

/// A shelf with a cell of 30 x 20 x 5 mm on it.
fn shelf(name: &str) -> Shelf {
    let shelf = Shelf::new(name);
    let step = shelf.dir.join("cell.step");
    kernel().export_step(&[block(&kernel(), [-15.0, -10.0, 0.0], [30.0, 20.0, 5.0])], &step).unwrap();
    shelf.add("cell", Trust::Maker, &step);
    shelf
}

fn fits(desk: &Desk, shelf: &Shelf, k: &Geometry, doc: &Document, turns: Turns) -> (Option<Document>, inside::Fitted) {
    shelf.run(|_| {
        let (bodies, status) = desk.built(k, doc);
        assert!(status.iter().all(|s| *s == FeatureStatus::Ok), "{status:?}");
        inside::fit(k, doc, &bodies, &Fit { body: None, parts: vec![], wall: Some(2.0), clearance: Some(0.5), turns, apply: true }).unwrap()
    })
}

/// How deep the corners of the cell are in the mesh, from the bodies alone.
fn depth(desk: &Desk, shelf: &Shelf, k: &Geometry, doc: &Document) -> f64 {
    shelf.run(|_| {
        let (bodies, _) = desk.built(k, doc);
        let part = bodies.iter().find(|b| b.part.is_some()).unwrap().part.as_ref().unwrap().mesh();
        let mesh = k.tessellate(&bodies[0].solid, 0.001).unwrap();
        let outside = Field::sampled(&mesh, 0.0).unwrap();
        -part.positions.iter().map(|p| outside.eval(p.map(f64::from))).fold(f64::NEG_INFINITY, f64::max)
    })
}

#[test]
fn a_part_that_pokes_out_is_named_and_the_mesh_grown_until_it_fits() {
    let (desk, shelf, k) = (Desk::new("fit"), shelf("fit"), kernel());
    // The least a ball can be round it: half the cell's diagonal, a wall and
    // the clearance.
    desk.keep("ball.stl", &ball(15.0), 0.5);
    desk.say("add d.fission ball.stl --at 1,2,3").unwrap();
    let mut doc = desk.design("d.fission");
    shelf.run(|l| doc.push(placed(&l.need("cell").unwrap(), [4.0, 0.0, 8.0], [0.0; 3])));
    let (made, found) = fits(&desk, &shelf, &k, &doc, Turns::Square);
    assert!(!found.fits && found.parts[0].depth < 0.0, "{found:?}");
    assert!(found.describe().contains("POKES OUT by"), "{}", found.describe());
    let least = ((15f64.powi(2) + 10f64.powi(2) + 2.5f64.powi(2)).sqrt() + 2.5) / 15.0;
    let best = found.best().unwrap();
    assert!((least - 0.002..least + 0.02).contains(&best.scale), "{} is needed: {best:?}", least);
    // Moving it is all that takes: turning a thing in a ball is no help.
    assert_eq!((best.how.as_str(), best.turn), ("moved, not turned", [0.0; 3]));
    let made = made.unwrap();
    assert!(depth(&desk, &shelf, &k, &made) >= 2.499);
    let (none, again) = fits(&desk, &shelf, &k, &made, Turns::Square);
    assert!(none.is_none() && again.fits && again.ways.is_empty(), "{again:?}");
    // It grew where it stands.
    let (lo, _) = size(&k, &desk.built(&k, &made).0[0]);
    assert!((lo[2] - 3.0).abs() < 1e-6, "{lo:?}");
}

#[test]
fn a_part_is_turned_when_that_makes_the_mesh_smaller() {
    let (desk, shelf, k) = (Desk::new("turn"), shelf("turn"), kernel());
    // A box 26 wide, 60 long and 11 high takes the cell only the long way,
    // and one stood on its narrow side only on edge as well.
    for (name, box_size, how) in [("long.stl", [26.0, 60.0, 11.0], "turned about Z"), ("slab.stl", [11.0, 60.0, 26.0], "turned onto another side")] {
        let design = name.replace("stl", "fission");
        desk.keep(name, &Field::cuboid([0.0; 3], box_size, 0.5), 0.5);
        desk.say(&format!("add {design} {name}")).unwrap();
        let mut doc = desk.design(&design);
        shelf.run(|l| doc.push(placed(&l.need("cell").unwrap(), [0.0, 0.0, 3.0], [0.0; 3])));
        let (_, still) = fits(&desk, &shelf, &k, &doc, Turns::None);
        assert!(still.ways.iter().all(|w| w.scale > 1.2 && w.turn == [0.0; 3]), "{still:?}");
        let (made, found) = fits(&desk, &shelf, &k, &doc, Turns::Square);
        let best = found.best().unwrap();
        assert!(best.scale == 1.0 && best.how == how && best.turn.iter().any(|t| (t.abs() - 90.0).abs() < 0.01), "{found:?}");
        assert!(best.depth >= 2.5, "{best:?}");
        assert!(depth(&desk, &shelf, &k, &made.unwrap()) >= 2.499);
    }
}

#[test]
fn a_mesh_is_a_body_like_any_other() {
    let (desk, k) = (Desk::new("body"), kernel());
    desk.keep("ball.stl", &ball(15.0), 0.6);
    desk.say("add d.fission ball.stl").unwrap();
    let mut doc = desk.design("d.fission");
    // A B-rep post blended into it, and an exact bore down through both.
    let post = |radius, distance| FeatureKind::Extrude { sketch: Sketch::Circle { plane: fission_model::OriginPlane::XY, offset: 20.0, center: [0.0; 2], radius }, distance, symmetric: false, operation: Operation::NewBody };
    let post = doc.push(post(5.0, 20.0));
    let bore = doc.push(FeatureKind::Extrude { sketch: Sketch::Circle { plane: fission_model::OriginPlane::XY, offset: -1.0, center: [0.0; 2], radius: 2.0 }, distance: 60.0, symmetric: false, operation: Operation::NewBody });
    let named = |i: usize| Node::Body(doc.features[i].name.clone());
    let blend = Node::Union { nodes: vec![named(0), named(post)], blend: fission_model::Num::Value(3.0) };
    doc.scene = Some(Scene { cell: fission_model::Num::Value(0.5), root: crate::enclosure::cut(blend, vec![named(bore)]), ..Scene::default() });
    let (bodies, status) = desk.built(&k, &doc);
    assert!(status.iter().all(|s| *s == FeatureStatus::Ok), "{status:?}");
    let tree = doc.scene_tree(&bodies).unwrap().unwrap();
    let (mesh, report) = k.mesh_scene(&tree, crate::app::EXPORT_TOLERANCE, 0.5).unwrap();
    assert!(report.closed && report.pieces == 1 && report.genus == 1, "{report:?}");
    let fate = report.sculpt.as_ref().unwrap();
    // The ball's underside is the file's own; the top went under the post.
    assert!(fate.own > 0.8 && fate.remade < 0.02 && fate.changed > 0.02, "{}", fate.line());
    // The bore is OpenCascade's: its wall is where it should be, to a hair.
    let solid = Field::sampled(&mesh, 0.0).unwrap();
    assert!((solid.eval([0.0, 0.0, 15.0]) - 2.0).abs() < 0.01);
}
