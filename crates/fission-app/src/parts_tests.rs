//! Library parts, end to end on OpenCascade, with STEP files made here and
//! a network that isn't there.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use fission_kernel::{BooleanOp, Kernel, Plane, Profile};
use fission_model::scene::Shape;
use fission_model::{
    Axis, Body, Document, EdgeRef, FeatureKind, FeatureStatus, JointMotion, Node, Operation, OriginPlane, PatternKind, Material, Num, Parameter, PocketShape, RegenCache, Scene, Sketch,
};
use fission_parts::{with_root, Http, Library, Manifest, Measured, Part, Response, Trust};

use crate::app::{Geometry, Solid};
use crate::render::look::appearances;
use crate::parts::{command, Args, Outcome, World};
use crate::worker::{measure, Worker};

fn kernel() -> Geometry {
    fission_field::Hybrid(fission_occt::Occt)
}

/// A library of its own for one test.
pub(crate) struct Shelf {
    pub dir: PathBuf,
}

impl Shelf {
    pub fn new(name: &str) -> Shelf {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!("fission-shelf-{}-{}-{name}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Shelf { dir }
    }

    fn root(&self) -> PathBuf {
        self.dir.join("library")
    }

    pub fn run<T>(&self, f: impl FnOnce(&Library) -> T) -> T {
        with_root(&self.root(), || f(&Library::open()))
    }

    /// Put a board in the library: 20 x 10 x 1 with a 4 x 4 x 2 chip on it,
    /// two solids, its corner at the origin.
    fn board(&self, id: &str, trust: Trust) -> Part {
        let step = self.dir.join(format!("{id}.step"));
        write_board(&step, 20.0);
        self.add(id, trust, &step)
    }

    pub fn add(&self, id: &str, trust: Trust, step: &Path) -> Part {
        let measured = measure(&kernel(), step).unwrap();
        let m = Manifest {
            id: id.into(),
            name: format!("Board {id}"),
            file: "board.step".into(),
            source: format!("https://parts.example/{id}.step"),
            fetched: "2026-01-01".into(),
            license: "unknown".into(),
            trust,
            measured,
            ..Default::default()
        };
        Library::at(self.root()).add(m, &std::fs::read(step).unwrap()).unwrap().part().clone()
    }
}

impl Drop for Shelf {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

pub(crate) fn block(k: &Geometry, at: [f64; 3], size: [f64; 3]) -> Solid {
    k.translate(&k.extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [size[0], size[1]]), size[2]).unwrap(), at)
}

fn write_board(path: &Path, length: f64) {
    let k = kernel();
    k.export_step(&[block(&k, [0.0; 3], [length, 10.0, 1.0]), block(&k, [8.0, 3.0, 1.0], [4.0, 4.0, 2.0])], path).unwrap();
}

pub(crate) fn placed(part: &Part, at: [f64; 3], turn: [f64; 3]) -> FeatureKind {
    FeatureKind::Part { id: part.manifest.id.clone(), sha256: part.manifest.sha256.clone(), source: part.manifest.source.clone(), at, turn }
}

/// A block from z = 0, centred on the origin.
fn slab(size: [f64; 2], height: f64) -> FeatureKind {
    FeatureKind::Extrude {
        sketch: Sketch::Rect { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], size },
        distance: height,
        symmetric: false,
        operation: Operation::NewBody,
    }
}

fn pocket(part: usize, clearance: f64, shape: PocketShape) -> FeatureKind {
    FeatureKind::Pocket { part, clearance, shape, up: [0.0, 0.0, 1.0], open: true, operation: Operation::Cut }
}

/// A tray with the board sunk in it.
fn tray(board: &Part) -> Document {
    let mut doc = Document { name: "Tray".into(), ..Default::default() };
    doc.push(slab([30.0, 20.0], 6.0));
    let part = doc.push(placed(board, [-10.0, -5.0, 2.0], [0.0; 3]));
    doc.push(pocket(part, 0.3, PocketShape::Outline));
    doc
}

fn bounds(k: &Geometry, body: &Body<Solid>) -> ([f64; 3], [f64; 3]) {
    k.bounds(&body.solid).unwrap().unwrap()
}

fn close(a: [f64; 3], b: [f64; 3], within: f64) {
    assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < within), "{a:?} isn't {b:?}");
}

fn error(status: &FeatureStatus) -> &str {
    match status {
        FeatureStatus::Error(e) => e,
        other => panic!("expected an error, got {other:?}"),
    }
}

fn warning(status: &FeatureStatus) -> &str {
    match status {
        FeatureStatus::Warning(w) => w,
        other => panic!("expected a warning, got {other:?}"),
    }
}

// ---- in a design ----

#[test]
fn a_part_stands_where_it_is_put_and_follows_moves() {
    let shelf = Shelf::new("place");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let mut doc = Document::default();
        // Stood on its edge, then moved.
        let part = doc.push(placed(&board, [5.0, 0.0, 0.0], [90.0, 0.0, 0.0]));
        doc.push(FeatureKind::Move { bodies: vec![part], translate: [0.0, 0.0, 7.0], axis: Axis::Z, degrees: 90.0, copy: false });
        doc.push(FeatureKind::Joint { bodies: vec![part], motion: JointMotion::Slider, axis: Axis::X, value: 2.0, min: 0.0, max: 5.0 });
        doc.push(FeatureKind::Pattern { bodies: vec![part], pattern: PatternKind::Rectangular { dir: Axis::X, count: 3, spacing: 50.0, second: None }, join: false });
        let regen = doc.regenerate(&k);
        assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
        assert_eq!(regen.bodies.len(), 2);
        for body in &regen.bodies {
            // The mesh shown is where the solid is.
            let mesh = body.part.as_ref().unwrap().mesh();
            let (lo, hi) = bounds(&k, body);
            let (mlo, mhi) = fission_kernel::mesh_bounds(&mesh.positions).unwrap();
            close(lo, mlo, 1e-4);
            close(hi, mhi, 1e-4);
        }
        // x, y, z of the board went to y, z, x: 20 along Y from 5, 3 thick.
        let (lo, hi) = bounds(&k, &regen.bodies[0]);
        close(lo, [2.0, 5.0, 7.0], 1e-6);
        close(hi, [5.0, 25.0, 17.0], 1e-6);
        let copies = &regen.bodies[1];
        assert_eq!(copies.part.as_ref().unwrap().places.len(), 2);
        assert_eq!(k.solid_count(&copies.solid), 4);
    });
}

#[test]
fn a_pocket_makes_room_and_interference_comes_back_clear() {
    let shelf = Shelf::new("pocket");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let mut worker = Worker::new(Default::default());
        let mut doc = tray(&board);
        let regen = doc.regenerate(&k);
        assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
        // 20.6 x 10.6 from 1.7 up to the top.
        let left = k.volume(&regen.bodies[0].solid);
        assert!((left - (30.0 * 20.0 * 6.0 - 20.6 * 10.6 * 4.3)).abs() < 3.0, "{left}");
        let found = worker.overlaps(&doc, 0.01).unwrap();
        assert!(found.pairs.is_empty() && found.unchecked.is_empty(), "{found:?}");
        // Pushed 0.5 into the floor it hits: 0.2 deep over the board.
        doc.push(FeatureKind::Move { bodies: vec![1], translate: [0.0, 0.0, -0.5], axis: Axis::Z, degrees: 0.0, copy: false });
        let found = worker.overlaps(&doc, 0.01).unwrap();
        assert_eq!(found.pairs.len(), 1, "{found:?}");
        assert!((found.pairs[0].2 - 40.0).abs() < 0.1, "{found:?}");
        assert_eq!((found.pairs[0].0.as_str(), found.pairs[0].1.as_str()), ("Body1", "Board b"));
    });
}

#[test]
fn a_sweep_sees_the_parts_too() {
    let shelf = Shelf::new("sweep");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let mut doc = Document::default();
        doc.push(slab([4.0, 4.0], 4.0));
        // Slides along X into the block, which reaches x = 2.
        let part = doc.push(placed(&board, [5.0, -5.0, 0.0], [0.0; 3]));
        doc.push(FeatureKind::Joint { bodies: vec![part], motion: JointMotion::Slider, axis: Axis::X, value: 0.0, min: -4.0, max: 0.0 });
        let sweep = doc.sweep_joint(&k, &doc.joint("").unwrap(), &[-4.0, -2.0, 0.0], 0.01).unwrap();
        let overlaps: Vec<f64> = sweep.samples.iter().map(|s| (s.overlap * 100.0).round() / 100.0).collect();
        assert_eq!(overlaps, [4.0, 0.0, 0.0], "{sweep:?}");
    });
}

#[test]
fn a_box_pocket_and_a_closed_one() {
    let shelf = Shelf::new("box");
    // An L: the outline leaves the corner standing, the box doesn't.
    let step = shelf.dir.join("l.step");
    let k = kernel();
    k.export_step(&[k.boolean(&block(&k, [0.0; 3], [20.0, 20.0, 2.0]), &block(&k, [10.0, 10.0, -1.0], [20.0, 20.0, 9.0]), BooleanOp::Subtract).unwrap()], &step).unwrap();
    let l = shelf.add("l", Trust::Maker, &step);
    shelf.run(|_| {
        let volume = |shape, open| {
            let mut doc = Document::default();
            let part = doc.push(placed(&l, [0.0; 3], [0.0; 3]));
            doc.push(FeatureKind::Pocket { part, clearance: 0.5, shape, up: [0.0, 0.0, 1.0], open, operation: Operation::NewBody });
            let regen = doc.regenerate(&k);
            assert_eq!(regen.status[1], FeatureStatus::Ok);
            k.volume(&regen.bodies[1].solid)
        };
        assert!((volume(PocketShape::Box, false) - 21.0 * 21.0 * 3.0).abs() < 1e-6);
        let outline = volume(PocketShape::Outline, false);
        assert!((outline - (21.0 * 21.0 - 10.0 * 10.0) * 3.0).abs() < 5.0, "{outline}");
        assert!(volume(PocketShape::Box, true) > 1e5, "open, it runs out past everything");
        // Only parts have pockets.
        let mut doc = Document::default();
        doc.push(slab([5.0, 5.0], 5.0));
        doc.push(pocket(0, 0.3, PocketShape::Box));
        assert!(error(&doc.regenerate(&k).status[1]).contains("library part"));
    });
}

#[test]
fn a_part_is_never_reshaped_or_joined_to_a_print() {
    let shelf = Shelf::new("whole");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let mut doc = Document::default();
        let made = doc.push(slab([40.0, 40.0], 3.0));
        let part = doc.push(placed(&board, [0.0; 3], [0.0; 3]));
        let base = doc.clone();
        let refused = |kind: FeatureKind, target: Option<usize>| {
            let mut doc = base.clone();
            let i = doc.push(kind);
            doc.features[i].target = target;
            let regen = doc.regenerate(&k);
            let e = error(&regen.status[i]).to_string();
            assert!(e.contains("Board b is a library part"), "{e}");
        };
        let edge = EdgeRef { body: part, mid: [10.0, 0.0, 0.0], dir: [1.0, 0.0, 0.0] };
        refused(FeatureKind::Fillet { radius: 0.2, edges: vec![edge] }, None);
        refused(FeatureKind::Combine { target: made, tools: vec![part], operation: Operation::Join, keep_tools: false }, None);
        refused(FeatureKind::Combine { target: part, tools: vec![made], operation: Operation::Cut, keep_tools: false }, None);
        refused(FeatureKind::Mirror { bodies: vec![part], plane: OriginPlane::YZ, offset: 0.0, join: false }, None);
        refused(FeatureKind::Scale { bodies: vec![part], center: [0.0; 3], factor: 2.0 }, None);
        let bore = FeatureKind::Extrude {
            sketch: Sketch::Circle { plane: OriginPlane::XY, offset: 0.0, center: [2.0, 2.0], radius: 1.0 },
            distance: 9.0,
            symmetric: false,
            operation: Operation::Cut,
        };
        refused(bore.clone(), Some(part));
        // Left to itself, a feature means the last body that is printed.
        let mut doc = base.clone();
        doc.push(bore);
        doc.push(FeatureKind::Fillet { radius: 0.2, edges: Vec::new() });
        let regen = doc.regenerate(&k);
        assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
        assert!((k.volume(&regen.bodies[1].solid) - 232.0).abs() < 1e-6, "the board is whole");
    });
}

#[test]
fn a_part_cuts_its_own_shape_and_stays() {
    let shelf = Shelf::new("cut");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let mut doc = Document::default();
        let made = doc.push(slab([60.0, 60.0], 10.0));
        let part = doc.push(placed(&board, [0.0, 0.0, 4.0], [0.0; 3]));
        doc.push(FeatureKind::Combine { target: made, tools: vec![part], operation: Operation::Cut, keep_tools: false });
        let regen = doc.regenerate(&k);
        assert_eq!(regen.status[2], FeatureStatus::Ok);
        assert_eq!(regen.bodies.len(), 2, "the board isn't used up");
        assert!((k.volume(&regen.bodies[0].solid) - (36_000.0 - 232.0)).abs() < 1e-3);
    });
}

// ---- printing ----

/// The objects in a 3MF, by name.
fn objects(path: &Path) -> Vec<String> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut model = String::new();
    std::io::Read::read_to_string(&mut zip.by_name("3D/3dmodel.model").unwrap(), &mut model).unwrap();
    model.split("<object ").skip(1).map(|o| o.split("name=\"").nth(1).unwrap().split('"').next().unwrap().to_string()).collect()
}

/// The top of an STL, which the board's chip would raise.
fn stl_top(path: &Path) -> f32 {
    let bytes = std::fs::read(path).unwrap();
    let z = |v: &[u8]| f32::from_le_bytes(v[8..12].try_into().unwrap());
    bytes[84..].chunks_exact(50).flat_map(|t| [z(&t[12..24]), z(&t[24..36]), z(&t[36..48])]).fold(f32::MIN, f32::max)
}

#[test]
fn exports_leave_parts_out_unless_asked() {
    let shelf = Shelf::new("export");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let mut worker = Worker::new(Default::default());
        // A shallow tray, so the board stands out of the top.
        let mut doc = Document { name: "Tray".into(), ..Default::default() };
        doc.push(slab([30.0, 20.0], 3.0));
        let part = doc.push(placed(&board, [-10.0, -5.0, 2.0], [0.0; 3]));
        doc.push(pocket(part, 0.3, PocketShape::Outline));
        let ron = doc.to_ron().unwrap();
        let file = |name: &str| shelf.dir.join(name);
        for ext in ["stl", "3mf", "obj", "step"] {
            let said = worker.export(&ron, &[], &file(&format!("t.{ext}")), false, &Default::default()).unwrap();
            assert!(said.contains("exported 1 bodies") && said.contains("left out 1 library part(s): Board b"), "{said}");
            assert!(!said.contains("WARNING"), "{said}");
            let said = worker.export(&ron, &[], &file(&format!("p.{ext}")), true, &Default::default()).unwrap();
            assert!(said.contains("exported 2 bodies") && said.contains("aren't for printing: Board b"), "{said}");
        }
        assert_eq!(objects(&file("t.3mf")), ["Body1"]);
        assert_eq!(objects(&file("p.3mf")), ["Body1", "Board b"]);
        assert_eq!((stl_top(&file("t.stl")), stl_top(&file("p.stl"))), (3.0, 5.0));
        let text = |name: &str| std::fs::read_to_string(file(name)).unwrap();
        assert_eq!((text("t.obj").matches("\no ").count(), text("p.obj").matches("\no ").count()), (1, 2));
        let k = kernel();
        let solids = |name: &str| k.solid_count(&k.import_step(&file(name)).unwrap());
        assert_eq!((solids("t.step"), solids("p.step")), (1, 3));

        // Nothing but parts is nothing to print.
        let mut only = Document::default();
        only.push(placed(&board, [0.0; 3], [0.0; 3]));
        let e = worker.export(&only.to_ron().unwrap(), &[], &file("none.stl"), false, &Default::default()).unwrap_err();
        assert!(e.contains("only library parts") && !file("none.stl").exists(), "{e}");
    });
}

#[test]
fn a_scene_never_prints_a_part() {
    let shelf = Shelf::new("scene");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let mut worker = Worker::new(Default::default());
        let body = |n: &str| Node::Body(n.into());
        let skin = || Node::Field { shape: Shape::Sphere { center: [0.0, 0.0, 30.0].map(Num::from), radius: 5.0.into() }, blend: 0.0.into() };
        let mut doc = Document { name: "Scene test".into(), ..Default::default() };
        doc.push(slab([30.0, 20.0], 3.0));
        // Under the slab, so it would show in the lowest point.
        doc.push(placed(&board, [-10.0, -5.0, -8.0], [0.0; 3]));
        let mut out = |root: Node, include: bool| {
            let doc = Document { scene: Some(Scene { cell: 0.5.into(), root, ..Scene::default() }), ..doc.clone() };
            let path = shelf.dir.join("s.3mf");
            worker.export(&doc.to_ron().unwrap(), &[], &path, include, &Default::default()).map(|said| (objects(&path), said))
        };
        let volume = |said: &str| said.split("volume ").nth(1).unwrap().split(' ').next().unwrap().parse::<f64>().unwrap();
        // Beside the scene, and named in its Union: gone either way.
        let (names, said) = out(Node::Union { nodes: vec![body("Body1"), skin()], blend: 0.0.into() }, false).unwrap();
        assert_eq!(names, ["Scene test"]);
        let without = volume(&said);
        assert!(said.contains("left out 1 library part(s)"), "{said}");
        let (names, said) = out(Node::Union { nodes: vec![body("Body1"), body("Board b"), skin()], blend: 0.0.into() }, false).unwrap();
        assert_eq!((names.len(), volume(&said)), (1, without));
        // Asked for, it is an object of its own, still not in the print.
        let (names, said) = out(Node::Union { nodes: vec![body("Body1"), body("Board b"), skin()], blend: 0.0.into() }, true).unwrap();
        assert_eq!((names, volume(&said)), (vec!["Scene test".to_string(), "Board b".to_string()], without));
        // Where its shape would be the print, that is an error.
        for root in [
            body("Board b"),
            Node::Union { nodes: vec![body("Board b")], blend: 0.0.into() },
            Node::Cut { from: Box::new(body("Board b")), tools: vec![skin()], blend: 0.0.into() },
            Node::Intersect { nodes: vec![skin(), body("Board b")], blend: 0.0.into() },
            Node::Shell { node: Box::new(body("Board b")), thickness: 0.2.into() },
        ] {
            let e = out(root, false).unwrap_err();
            assert!(e.contains("library part"), "{e}");
        }
        // Taken out of a cut's tool, it would come back as print: left out.
        let hollow = Node::Cut {
            from: Box::new(body("Body1")),
            tools: vec![Node::Cut { from: Box::new(Node::Field { shape: Shape::Sphere { center: [0.0, 0.0, 3.0].map(Num::from), radius: 2.0.into() }, blend: 0.0.into() }), tools: vec![body("Board b")], blend: 0.0.into() }],
            blend: 0.0.into(),
        };
        assert_eq!(out(hollow, false).unwrap().0.len(), 1);
    });
}

#[test]
fn a_part_cuts_a_scene_and_is_checked_against_it() {
    let shelf = Shelf::new("scene-cut");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let mut worker = Worker::new(Default::default());
        let mut doc = Document { name: "Cut".into(), ..Default::default() };
        doc.push(slab([30.0, 20.0], 8.0));
        let part = doc.push(placed(&board, [-10.0, -5.0, 3.0], [0.0; 3]));
        doc.push(FeatureKind::Pocket { part, clearance: 0.3, shape: PocketShape::Outline, up: [0.0, 0.0, 1.0], open: true, operation: Operation::NewBody });
        let body = |n: &str| Node::Body(n.into());
        doc.scene = Some(Scene { cell: 0.0.into(), root: Node::Cut { from: Box::new(body("Body1")), tools: vec![body("Pocket1")], blend: 0.0.into() }, ..Scene::default() });
        let found = worker.overlaps(&doc, 0.01).unwrap();
        assert!(found.pairs.is_empty() && found.unchecked.is_empty(), "{found:?}");
        // With nothing cut for it, the whole board is in the way.
        let solid = Document { scene: Some(Scene { cell: 0.0.into(), root: body("Body1"), ..Scene::default() }), ..doc.clone() };
        let found = worker.overlaps(&solid, 0.01).unwrap();
        assert!((found.pairs[0].2 - 232.0).abs() < 0.1 && found.pairs[0].0 == "Scene", "{found:?}");
    });
}

#[test]
fn a_scene_may_measure_a_part_anywhere() {
    let shelf = Shelf::new("scene-grow");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let mut worker = Worker::new(Default::default());
        let mut doc = Document { name: "Skin".into(), ..Default::default() };
        doc.push(placed(&board, [-10.0, -5.0, 0.0], [0.0; 3]));
        doc.parameters.push(Parameter { name: "gap".into(), expression: "0.5 mm".into(), quantity: fission_model::Quantity::Length, comment: String::new(), knob: None });
        let part = || Box::new(Node::Body("Board b".into()));
        let grown = |by: &str| Node::Grow { node: part(), by: by.into(), blend: 0.0.into() };
        // A skin round the part, printed: the part is only measured.
        doc.scene = Some(Scene { cell: 0.3.into(), root: Node::Shell { node: Box::new(grown("gap + 1")), thickness: 1.0.into() }, ..Scene::default() });
        let path = shelf.dir.join("skin.3mf");
        let said = worker.export(&doc.to_ron().unwrap(), &[], &path, false, &Default::default()).unwrap();
        assert!(said.contains("closed") && said.contains("left out 1 library part(s)"), "{said}");
        assert_eq!(objects(&path), ["Skin"]);
        assert_eq!(worker.overlaps(&doc, 0.01).unwrap(), Default::default());
        // A skin that reaches into the part is caught, whatever the cell is typed as.
        doc.parameters[0].expression = "-0.5 mm".into();
        doc.scene.as_mut().unwrap().cell = "0.6 / 2".into();
        assert!(!worker.overlaps(&doc, 0.01).unwrap().pairs.is_empty());
        // Grown by nothing, it would be the part itself.
        doc.scene.as_mut().unwrap().root = grown("0");
        let e = worker.export(&doc.to_ron().unwrap(), &[], &path, false, &Default::default()).unwrap_err();
        assert!(e.contains("only library parts"), "{e}");
    });
}

#[test]
fn a_part_shows_its_files_colors_until_told_otherwise() {
    let shelf = Shelf::new("looks");
    let board = shelf.board("b", Trust::Community);
    shelf.run(|_| {
        let mut doc = Document { name: "Looks".into(), ..Default::default() };
        doc.push(placed(&board, [0.0; 3], [0.0; 3]));
        doc.push(slab([30.0, 20.0], 3.0));
        let regen = doc.regenerate_cached(&kernel(), &mut RegenCache::default());
        let mut mesh = regen.bodies[0].part.as_ref().unwrap().mesh();
        let filed = [[0.9, 0.1, 0.1], [0.1, 0.8, 0.2]];
        mesh.face_colors = (0..mesh.face_hints.len()).map(|i| Some(filed[i % 2])).collect();
        let slab = fission_kernel::Mesh::default();
        let look = |color, material: Option<&Material>| appearances(&[(color, material, &mesh), (None, None, &slab)]).unwrap().0;
        // Alpha 0 leaves the faces their colors; the key gets their mean, not
        // one of the colors handed out to bodies that have none.
        let own = look(None, None);
        assert_eq!(own[0].look.color[3], 0.0);
        let faces: Vec<[f32; 3]> = mesh.face_colors.iter().flatten().copied().collect();
        for k in 0..3 {
            let (lo, hi) = faces.iter().fold((1.0f32, 0.0f32), |(lo, hi), c| (lo.min(c[k]), hi.max(c[k])));
            assert!((lo - 1e-4..=hi + 1e-4).contains(&own[0].color[k]), "{:?}", own[0].color);
        }
        // The slab is then the only bare body, and stays gray.
        assert_eq!(own[1].look.color[3], 0.0);
        // Layer lines have no color of their own: the file's stay.
        assert_eq!(look(None, Some(&Material::parse("printed").unwrap()))[0].look.color[3], 0.0);
        // The feature's color, or a material that has one, goes over them.
        assert_eq!(look(Some([1.0, 0.0, 0.0]), None)[0].color, [1.0, 0.0, 0.0]);
        assert_eq!(look(None, Some(&Material::Circuit))[0].look.color[3], 1.0);
    });
}

// ---- when the library isn't as the design knew it ----

#[test]
fn a_missing_part_says_how_to_get_it_and_the_rest_still_builds() {
    let shelf = Shelf::new("missing");
    let board = shelf.board("b", Trust::Maker);
    let elsewhere = Shelf::new("elsewhere");
    let doc = tray(&board);
    let k = kernel();
    let mut cache = RegenCache::default();
    elsewhere.run(|_| {
        let reopened = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
        let regen = reopened.regenerate_cached(&k, &mut cache);
        assert_eq!((regen.bodies.len(), &regen.status[0]), (1, &FeatureStatus::Ok));
        let command = format!("fission-app parts add https://parts.example/b.step --id b --sha256 {}", board.manifest.sha256);
        assert!(error(&regen.status[1]).ends_with(&command), "{:?}", regen.status[1]);
        assert!(error(&regen.status[2]).contains("the part this pocket is for"));
        // Interference can't be called clear without it.
        assert!(Worker::new(Default::default()).overlaps(&doc, 0.01).is_err());
        // Once it is there, the same session picks it up.
        elsewhere.add("b", Trust::Maker, &board.file());
        let regen = reopened.regenerate_cached(&k, &mut cache);
        assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
    });
}

#[test]
fn a_file_that_is_not_the_one_the_design_used_is_noticed() {
    let shelf = Shelf::new("changed");
    let board = shelf.board("b", Trust::Maker);
    shelf.run(|_| {
        let k = kernel();
        let doc = tray(&board);
        assert_eq!(doc.regenerate(&k).status[1], FeatureStatus::Ok);
        // The library's file is replaced by a longer board.
        write_board(&board.file(), 24.0);
        let regen = doc.regenerate(&k);
        let said = warning(&regen.status[1]);
        assert!(said.contains("has changed since it was added") && said.contains("isn't the file this design was made with"), "{said}");
        let (lo, hi) = bounds(&k, &regen.bodies[1]);
        assert!((hi[0] - lo[0] - 24.0).abs() < 1e-6, "what is there is shown, not what was cached");
    });
}

#[test]
fn an_unverified_part_is_flagged_where_it_is_placed_and_exported() {
    let shelf = Shelf::new("trust");
    let board = shelf.board("b", Trust::Community);
    shelf.run(|library| {
        let doc = tray(&board);
        let regen = doc.regenerate(&kernel());
        assert!(warning(&regen.status[1]).contains("community upload, unverified"), "{:?}", regen.status);
        let said = Worker::new(Default::default()).export(&doc.to_ron().unwrap(), &[], &shelf.dir.join("t.stl"), false, &Default::default()).unwrap();
        assert!(said.contains("WARNING: built around unverified geometry (Board b)"), "{said}");
        // Said to be the maker's own, it no longer is.
        library.save(&Manifest { trust: Trust::Maker, ..board.manifest.clone() }).unwrap();
        assert_eq!(doc.regenerate(&kernel()).status[1], FeatureStatus::Ok);
    });
}

#[test]
fn designs_without_parts_are_written_as_before() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/examples");
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let doc = Document::from_ron(&std::fs::read_to_string(&path).unwrap()).unwrap();
        let text = doc.to_ron().unwrap();
        assert_eq!(Document::from_ron(&text).unwrap(), doc, "{}", path.display());
        let has = doc.features.iter().any(|f| matches!(f.kind, FeatureKind::Part { .. }));
        assert_eq!(text.contains("Part("), has, "{}", path.display());
    }
}

#[test]
fn the_tray_example_names_a_part_the_makers_index_has() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/examples/parts-tray.fission");
    let doc = Document::from_ron(&std::fs::read_to_string(path).unwrap()).unwrap();
    let FeatureKind::Part { id, sha256, source, .. } = &doc.features[2].kind else { panic!("the board is the third feature") };
    let known = fission_parts::sources::Makers::known().into_iter().find(|k| k.id == *id).unwrap();
    assert_eq!((&known.sha256, source), (sha256, &format!("maker:{id}")));
}

// ---- STEP files ----

#[test]
fn colours_and_hollow_solids_come_through_step() {
    let shelf = Shelf::new("step");
    let k = kernel();
    // A closed hollow box: one solid of two shells.
    let hollow = k.boolean(&block(&k, [0.0; 3], [10.0; 3]), &block(&k, [2.0; 3], [6.0; 3]), BooleanOp::Subtract).unwrap();
    let path = shelf.dir.join("hollow.step");
    k.export_step(&[hollow], &path).unwrap();
    let (solid, colors) = k.import_colored(&path).unwrap();
    assert!((k.volume(&solid) - (1000.0 - 216.0)).abs() < 1e-6, "{}", k.volume(&solid));
    assert!(colors.iter().all(Option::is_none));

    // Now with the whole solid red and one face green, as CAD writes it.
    let text = std::fs::read_to_string(&path).unwrap();
    let entity = |kind: &str| {
        let at = text.find(&format!("={kind}(")).or_else(|| text.find(&format!("= {kind}("))).unwrap_or_else(|| panic!("no {kind}"));
        text[..at].rsplit('#').next().unwrap().trim().to_string()
    };
    let context = {
        let at = text.find("GEOMETRIC_REPRESENTATION_CONTEXT(3)").unwrap();
        text[..at].rsplit('#').next().unwrap().split(['=', ' ']).next().unwrap().to_string()
    };
    let style = |n: usize, target: &str, rgb: &str| {
        format!(
            "#{a}=COLOUR_RGB('',{rgb});#{b}=FILL_AREA_STYLE_COLOUR('',#{a});#{c}=FILL_AREA_STYLE('',(#{b}));#{d}=SURFACE_STYLE_FILL_AREA(#{c});\
             #{e}=SURFACE_SIDE_STYLE('',(#{d}));#{f}=SURFACE_STYLE_USAGE(.BOTH.,#{e});#{g}=PRESENTATION_STYLE_ASSIGNMENT((#{f}));#{h}=STYLED_ITEM('color',(#{g}),#{target});\n",
            a = n, b = n + 1, c = n + 2, d = n + 3, e = n + 4, f = n + 5, g = n + 6, h = n + 7
        )
    };
    let solid_id = if text.contains("BREP_WITH_VOIDS") { entity("BREP_WITH_VOIDS") } else { entity("MANIFOLD_SOLID_BREP") };
    let styles = style(90_000, &solid_id, "1.,0.,0.") + &style(90_010, &entity("ADVANCED_FACE"), "0.,1.,0.")
        + &format!("#90020=MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(#90007,#90017),#{context});\n");
    let end = text.rfind("ENDSEC;").unwrap();
    std::fs::write(&path, format!("{}{styles}{}", &text[..end], &text[end..])).unwrap();
    let (_, colors) = k.import_colored(&path).unwrap();
    let count = |want: [f32; 3]| colors.iter().flatten().filter(|c| c.iter().zip(want).all(|(a, b)| (a - b).abs() < 0.01)).count();
    assert_eq!((colors.len(), count([1.0, 0.0, 0.0]), count([0.0, 1.0, 0.0])), (12, 11, 1), "{colors:?}");

    // And they reach what is drawn.
    let part = shelf.add("red", Trust::Maker, &path);
    shelf.run(|_| {
        let mut doc = Document::default();
        doc.push(placed(&part, [0.0; 3], [0.0; 3]));
        // Twice: read from the file, then from the cache.
        for _ in 0..2 {
            let mesh = doc.regenerate(&k).bodies[0].part.as_ref().unwrap().mesh();
            assert_eq!((mesh.face_colors.len(), mesh.face_colors.iter().flatten().count()), (12, 12));
        }
        assert!(std::fs::read_dir(shelf.root().join(".cache/shapes")).unwrap().count() >= 2, "kept for next time");
    });
}

// ---- the commands ----

/// No network, OpenCascade in this process, and no pictures.
struct Bench {
    kernel: Geometry,
    file: Option<(String, Vec<u8>)>,
}

impl Http for Bench {
    fn get(&self, url: &str) -> Result<Response, String> {
        match &self.file {
            Some((at, body)) if at == url => Ok(Response { status: 200, body: body.clone(), headers: Vec::new() }),
            _ => Err("this machine is offline".into()),
        }
    }
}

// The kernel's handles aren't for sharing; the fake network never touches them.
unsafe impl Sync for Bench {}

impl World for Bench {
    fn http(&self) -> &dyn Http {
        self
    }
    fn measure(&mut self, step: &Path) -> Result<Measured, String> {
        measure(&self.kernel, step)
    }
    fn thumbnail(&mut self, _: &Part) -> Result<(), String> {
        Ok(())
    }
}

fn parts(bench: &mut Bench, args: &[&str]) -> Result<Outcome, String> {
    let args: Vec<String> = args.iter().map(|a| a.to_string()).collect();
    command(&Args::parse(&args)?, &Library::open(), bench)
}

#[test]
fn adding_measures_compares_and_never_doubles() {
    let shelf = Shelf::new("add");
    let step = shelf.dir.join("My board.step");
    write_board(&step, 20.0);
    let step = step.to_str().unwrap();
    shelf.run(|library| {
        let mut b = Bench { kernel: kernel(), file: None };
        let out = parts(&mut b, &["add", step, "--maker", "Acme", "--alias", "tiny", "--stated", "21.5x10x3", "--stated-from", "acme.example"]).unwrap();
        let part = &out.json["part"];
        assert_eq!((part["id"].as_str(), part["trust"].as_str(), part["verified"].as_bool()), (Some("my-board"), Some("community"), Some(false)));
        assert_eq!(part["license"], "unknown");
        let size: Vec<f64> = part["size"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        close([size[0], size[1], size[2]], [20.0, 10.0, 3.0], 1e-6);
        assert!(out.problems.iter().any(|p| p.contains("MISMATCH, 1.5 mm smaller")), "{:?}", out.problems);
        assert!(out.problems.iter().any(|p| p.contains("unverified")), "{:?}", out.problems);
        // The original is kept to the byte.
        let kept = library.need("my-board").unwrap();
        assert_eq!(std::fs::read(kept.file()).unwrap(), std::fs::read(step).unwrap());

        let out = parts(&mut b, &["add", step, "--name", "Something else"]).unwrap();
        assert_eq!((out.json["added"].as_bool(), out.json["part"]["id"].as_str()), (Some(false), Some("my-board")));
        assert_eq!(library.list().0.len(), 1);

        assert!(parts(&mut b, &["add", step, "--sha256", "abc"]).unwrap_err().contains("isn't the file that was asked for"));
        assert!(parts(&mut b, &["add", step, "--trust", "calipers"]).unwrap_err().contains("parts check"));
        let junk = shelf.dir.join("junk.step");
        std::fs::write(&junk, "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n").unwrap();
        assert!(parts(&mut b, &["add", junk.to_str().unwrap()]).unwrap_err().contains("Nothing was added"));
        assert_eq!(library.list().0.len(), 1);
    });
}

#[test]
fn trust_only_changes_when_told_to() {
    let shelf = Shelf::new("check");
    shelf.board("b", Trust::Community);
    shelf.run(|library| {
        let mut b = Bench { kernel: kernel(), file: None };
        let trust = || library.need("b").unwrap().manifest.trust;
        assert!(parts(&mut b, &["trust", "b", "calipers"]).unwrap_err().contains("parts check b"));
        let out = parts(&mut b, &["check", "b", "length", "19.96"]).unwrap();
        assert!(out.text.contains("nearest side of its box is 20 mm (0.04 mm off)"), "{}", out.text);
        assert_eq!(trust(), Trust::Community, "a measurement alone changes nothing");
        // Measured again, it replaces the first.
        parts(&mut b, &["check", "b", "length", "19.98"]).unwrap();
        let dims = library.need("b").unwrap().manifest.points.dimensions;
        assert!(dims.len() == 1 && dims[0].calipers && dims[0].mm == 19.98 && dims[0].from.contains("calipers"), "{dims:?}");
        parts(&mut b, &["trust", "b", "calipers"]).unwrap();
        assert_eq!(trust(), Trust::Calipers);
    });
}

#[test]
fn a_search_puts_the_library_first_and_survives_being_offline() {
    let shelf = Shelf::new("search");
    shelf.board("xiao-of-mine", Trust::Community);
    shelf.run(|_| {
        let mut b = Bench { kernel: kernel(), file: None };
        let out = parts(&mut b, &["search", "xiao"]).unwrap();
        let hits = out.json["hits"].as_array().unwrap();
        assert_eq!((hits[0]["place"].as_str(), hits[0]["verified"].as_bool()), (Some("library"), Some(false)));
        assert_eq!((hits[1]["hit"].as_str(), hits[1]["trust"].as_str()), (Some("maker:xiao-esp32s3"), Some("Maker")));
        assert_eq!(out.problems.len(), 2, "both sites are out of reach: {:?}", out.problems);
        assert!(out.text.contains("community upload, unverified") && out.text.contains("from the maker"), "{}", out.text);
        let local = parts(&mut b, &["search", "xiao", "--local"]).unwrap();
        assert!(local.json["hits"].as_array().unwrap().len() == 1 && local.problems.is_empty());
    });
}

#[test]
fn a_part_starts_a_design_that_is_not_there_yet() {
    let shelf = Shelf::new("start");
    shelf.board("bd", Trust::Maker);
    let design = shelf.dir.join("Desk clock.fission");
    shelf.run(|_| {
        let mut b = Bench { kernel: kernel(), file: None };
        for at in ["0,0,2", "30,0,0"] {
            parts(&mut b, &["place", design.to_str().unwrap(), "bd", "--at", at]).unwrap();
        }
        let doc = Document::from_ron(&std::fs::read_to_string(&design).unwrap()).unwrap();
        assert_eq!((doc.name.as_str(), doc.features.len()), ("Desk clock", 2));
        // Only as a design of its own kind, and never over what is there.
        assert!(parts(&mut b, &["place", shelf.dir.join("clock.txt").to_str().unwrap(), "bd"]).is_err());
        std::fs::write(&design, "not a design").unwrap();
        assert!(parts(&mut b, &["place", design.to_str().unwrap(), "bd"]).is_err());
        assert_eq!(std::fs::read_to_string(&design).unwrap(), "not a design");
    });
}

#[test]
fn a_fetched_part_goes_into_a_design_and_comes_back_by_its_command() {
    let shelf = Shelf::new("design");
    let step = shelf.dir.join("board.step");
    write_board(&step, 20.0);
    let url = "https://parts.example/board.step";
    let design = shelf.dir.join("d.fission");
    let mut doc = Document { name: "D".into(), ..Default::default() };
    doc.push(slab([40.0, 40.0], 10.0));
    std::fs::write(&design, doc.to_ron().unwrap()).unwrap();
    shelf.run(|library| {
        let mut b = Bench { kernel: kernel(), file: Some((url.into(), std::fs::read(&step).unwrap())) };
        assert!(parts(&mut b, &["get", "maker:xiao-esp32s3"]).unwrap_err().contains("offline"));
        parts(&mut b, &["add", url, "--id", "bd"]).unwrap();
        let points = shelf.dir.join("p.ron");
        std::fs::write(&points, "(up: Some((dir: (0, 0, -1), from: \"seen\")))").unwrap();
        parts(&mut b, &["points", "bd", points.to_str().unwrap()]).unwrap();

        let out = parts(&mut b, &["place", design.to_str().unwrap(), "bd", "--at", "1,2,6", "--pocket", "0.3"]).unwrap();
        assert!(out.problems[0].contains("unverified"));
        let doc = Document::from_ron(&std::fs::read_to_string(&design).unwrap()).unwrap();
        let k = kernel();
        let regen = doc.regenerate(&k);
        assert!(!regen.status.iter().any(|s| matches!(s, FeatureStatus::Error(_))), "{:?}", regen.status);
        // Turned over, with the middle of its underside where it was put.
        let (lo, hi) = bounds(&k, regen.bodies.iter().find(|b| b.part.is_some()).unwrap());
        close(lo, [-9.0, -3.0, 6.0], 1e-5);
        close(hi, [11.0, 7.0, 9.0], 1e-5);
        assert_eq!(Worker::new(Default::default()).overlaps(&doc, 0.01).unwrap(), Default::default());

        // Lost, it comes back by the very command the design gives.
        parts(&mut b, &["remove", "bd"]).unwrap();
        assert!(library.list().0.is_empty());
        let regen = doc.regenerate(&k);
        let said = error(&regen.status[1]).split("fission-app parts ").nth(1).unwrap().to_string();
        parts(&mut b, &said.split(' ').collect::<Vec<_>>()).unwrap();
        assert!(!doc.regenerate(&k).status.iter().any(|s| matches!(s, FeatureStatus::Error(_))));
    });
}
