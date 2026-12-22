//! Cases round made-up parts, on OpenCascade, and what came out measured:
//! the wall, the clearance, the holes and the way in, on the meshes that
//! would be printed.

use fission_field::Field;
use fission_kernel::{BooleanOp, Kernel, Plane, Profile as Flat};
use fission_model::scene::{Named, Node, Shape};
use fission_model::{Body, Document, FeatureKind, Scene};
use fission_parts::{Hole, Library, Opening, Points, Trust};

use super::alone::Alone;
use super::check::{check, Check};
use super::*;
use crate::parts_tests::{block, placed, Shelf};
use crate::worker::Printed;

fn kernel() -> Geometry {
    fission_field::Hybrid(fission_occt::Occt)
}

/// Where the test board's holes are, from its middle.
const HOLES: [[f64; 2]; 4] = [[-17.0, -9.0], [17.0, -9.0], [-17.0, 9.0], [17.0, 9.0]];

/// A shelf with a board (40 x 24 x 1.6 mm, a screen and a USB-C socket on
/// it, 2.7 mm holes) and a plain cell (30 x 20 x 5 mm) that says nothing of
/// itself.
fn shelf(name: &str) -> Shelf {
    let shelf = Shelf::new(name);
    let k = kernel();
    let mut plate = block(&k, [-20.0, -12.0, 0.0], [40.0, 24.0, 1.6]);
    for at in HOLES {
        let hole = k.extrude(&Flat::Circle { plane: Plane::XY, center: at, radius: 1.35 }, 1.6).unwrap();
        plate = k.boolean(&plate, &hole, BooleanOp::Subtract).unwrap();
    }
    let step = shelf.dir.join("board.step");
    k.export_step(&[plate, block(&k, [-12.0, -8.0, 1.6], [20.0, 16.0, 2.0]), block(&k, [13.7, -4.47, 1.6], [7.3, 8.94, 3.2])], &step).unwrap();
    let mut board = shelf.add("board", Trust::Maker, &step);
    let from = || "made up for the test".to_string();
    let opening = |kind: &str, at, out, size, across, round| Opening { name: String::new(), kind: kind.into(), at, out, size, across, round, from: from() };
    board.manifest.points = Points {
        holes: HOLES.map(|[x, y]| Hole { name: String::new(), at: [x, y, 0.0], axis: [0.0, 0.0, -1.0], diameter: 2.7, thread: String::new(), from: from() }).to_vec(),
        openings: vec![
            opening("usb-c", [21.0, 0.0, 3.2], [1.0, 0.0, 0.0], [8.94, 3.2], [0.0, 1.0, 0.0], 1.6),
            opening("screen", [-2.0, 0.0, 3.6], [0.0, 0.0, 1.0], [18.0, 14.0], [1.0, 0.0, 0.0], 0.0),
            opening("jst", [-20.0, 0.0, 1.6], [-1.0, 0.0, 0.0], [6.0, 3.0], [0.0, 1.0, 0.0], 0.0),
        ],
        ..Points::default()
    };
    shelf.run(|l| l.save(&board.manifest)).unwrap();
    let step = shelf.dir.join("cell.step");
    k.export_step(&[block(&k, [-15.0, -10.0, 0.0], [30.0, 20.0, 5.0])], &step).unwrap();
    shelf.add("cell", Trust::Community, &step);
    shelf
}

/// The board, with the cell beside it.
fn design(l: &Library) -> Document {
    let mut doc = Document { name: "Case".into(), ..Document::default() };
    doc.push(placed(&l.need("board").unwrap(), [0.0, 0.0, 4.0], [0.0; 3]));
    doc.push(placed(&l.need("cell").unwrap(), [0.0, 25.0, 0.0], [0.0; 3]));
    doc
}

/// What came of a case.
struct Made {
    doc: Document,
    report: Report,
    check: Check,
    printed: Vec<Printed>,
}

fn bodies(k: &Geometry, doc: &Document) -> Vec<Body<Solid>> {
    let regen = doc.regenerate(k);
    assert!(!regen.status.iter().any(|s| matches!(s, fission_model::FeatureStatus::Error(_))), "{:?}", regen.status);
    regen.bodies
}

fn printed(k: &Geometry, doc: &Document, bodies: &[Body<Solid>]) -> Vec<Printed> {
    let cell = doc.scene_cell().unwrap().unwrap();
    let pieces = doc.scene_pieces(bodies).unwrap().unwrap();
    let one = |p: fission_model::scene::PieceTree<Solid>| {
        let (mesh, report) = k.mesh_scene(&p.tree, crate::app::EXPORT_TOLERANCE, cell).unwrap_or_else(|e| panic!("{}: {e}", p.name));
        Printed { name: p.name, mesh, report, up: p.up }
    };
    pieces.into_iter().map(one).collect()
}

fn build(k: &Geometry, doc: &Document, options: Options) -> Made {
    // Coarser than it would be printed, to be quick.
    let options = Options { cell: 0.6, ..options };
    let bodies = bodies(k, doc);
    let (doc, report) = make(k, doc, &bodies, &options).unwrap();
    // It is all in the file: what is read back is what is meshed.
    let doc = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    let printed = printed(k, &doc, &bodies);
    let check = check(k, &doc, &bodies, &printed).unwrap();
    Made { doc, report, check, printed }
}

impl Made {
    fn solid(&self, name: &str) -> Field {
        Field::sampled(&self.printed.iter().find(|p| p.name == name).unwrap().mesh, 0.0).unwrap()
    }

    fn fits(&self) {
        assert!(self.check.fits, "{:?}\n{:?}", self.check, self.report);
        for p in &self.check.pieces {
            assert!(p.closed && p.loose == 1, "{p:?}");
        }
    }

    fn said(&self, text: &str) -> bool {
        self.report.made.iter().any(|m| m.contains(text))
    }
}

/// How much of a line from `from` along `way` is in the solid, up to `to`.
fn inside(solid: &Field, from: Vec3, way: Vec3, to: f64) -> f64 {
    const STEP: f64 = 0.02;
    (0..(to / STEP) as usize).filter(|i| solid.eval(along(from, way, (*i as f64 + 0.5) * STEP)) < 0.0).count() as f64 * STEP
}

#[track_caller]
fn near(a: f64, b: f64, by: f64) {
    assert!((a - b).abs() < by, "{a} isn't {b}");
}

const X: Vec3 = [1.0, 0.0, 0.0];
const Z: Vec3 = [0.0, 0.0, 1.0];

#[test]
fn the_wall_and_the_clearance_are_what_was_asked() {
    shelf("case-wall").run(|l| {
        let k = kernel();
        let made = build(&k, &design(l), Options { wall: Some(2.4), clearance: Some(0.8), fasten: Fasten::None, ..Options::default() });
        made.fits();
        let base = made.solid(BASE);
        // The floor, under the cell between its ribs: the cell stands lowest.
        near(inside(&base, [3.0, 25.0, -20.0], Z, 19.9), 2.4, 0.03);
        near(base.eval([3.0, 25.0, 0.0]), 0.8, 0.03);
        // Its long wall, straight through.
        let wall = |z: f64| inside(&base, [0.0, 60.0, z], [0.0, -1.0, 0.0], 22.9);
        // Over the cradle's rim, and beside it, where it is one with the rim.
        near(wall(4.0), 2.4, 0.03);
        near(wall(0.5), 2.6, 0.03);
        for p in &made.check.pieces {
            assert!(p.wall.unwrap() > 2.4 - 0.06, "{p:?}");
        }
        for p in &made.check.parts {
            assert!(p.room > 0.8 - 0.06, "{p:?}");
        }
        // The one that is the lowest has just that.
        near(made.check.parts.iter().find(|p| p.name.contains("cell")).unwrap().room, 0.8, 0.03);
    });
}

#[test]
fn every_style_goes_together_and_stands_flat() {
    shelf("case-style").run(|l| {
        let k = kernel();
        let mut volumes = Vec::new();
        for style in [Style::Box, Style::Soft, Style::Hug] {
            let made = build(&k, &design(l), Options { style, ..Options::default() });
            made.fits();
            let base = &made.printed[0].mesh;
            let low = base.positions.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
            let corner = |i: u32| base.positions[i as usize];
            let flat: f64 = base
                .indices
                .chunks_exact(3)
                .map(|t| [corner(t[0]), corner(t[1]), corner(t[2])])
                .filter(|t| t.iter().all(|p| p[2] - low < 0.01))
                .map(|[a, b, c]| f64::from((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() / 2.0)
                .sum();
            // The two parts alone cover 1560.
            assert!(flat > 1500.0, "{style:?} stands on {flat} mm²");
            let tree = made.doc.measured_tree(&bodies(&k, &made.doc), &uses(SKIN)).unwrap();
            volumes.push(k.mesh_scene(&tree, 0.05, 0.6).unwrap().0.volume);
        }
        assert!(volumes[2] < 0.9 * volumes[0], "hugging takes {volumes:?}");
    });
}

#[test]
fn standoffs_are_under_the_holes_with_a_nut_in_each() {
    shelf("case-standoffs").run(|l| {
        let k = kernel();
        // Turned and off the grid: they go by the board, not by the case.
        let mut doc = Document::default();
        doc.push(placed(&l.need("board").unwrap(), [3.0, 1.0, 5.0], [0.0, 0.0, 30.0]));
        doc.push(placed(&l.need("cell").unwrap(), [-14.0, 30.0, -3.0], [0.0, 0.0, 30.0]));
        let made = build(&k, &doc, Options::default());
        made.fits();
        let base = made.solid(BASE);
        let (sin, cos) = 30f64.to_radians().sin_cos();
        for [x, y] in HOLES {
            let at = [3.0 + x * cos - y * sin, 1.0 + x * sin + y * cos, 5.0];
            // Nothing on the axis from the board down, and a hole exactly
            // as wide as an M2.5 screw needs.
            assert_eq!(inside(&base, at, [0.0, 0.0, -1.0], 20.0), 0.0);
            near(base.eval([at[0], at[1], 4.0]), 1.45, 0.02);
            // It carries the board: solid right under it, all round the hole.
            for i in 0..8 {
                let (s, c) = (f64::from(i) * 0.7854).sin_cos();
                assert!(base.eval([at[0] + 2.1 * c, at[1] + 2.1 * s, 4.9]) < 0.0);
            }
            // And a six-sided pocket below: 5.3 across the flats.
            let floor = made.printed[0].mesh.positions.iter().map(|p| f64::from(p[2])).fold(f64::INFINITY, f64::min);
            let low = [at[0], at[1], floor + 3.0];
            near(base.eval(low), 2.65, 0.03);
        }
        assert!(made.report.hardware.iter().any(|h| h.starts_with("4 x M2.5 nut, for")), "{:?}", made.report.hardware);
        assert_eq!(made.report.made.iter().filter(|m| m.contains("a standoff")).count(), 4);
    });
}

#[test]
fn ports_are_open_wide_enough_for_a_plug_and_the_rest_stays_shut() {
    shelf("case-openings").run(|l| {
        let k = kernel();
        let made = build(&k, &design(l), Options::default());
        made.fits();
        let both = [made.solid(BASE), made.solid(LID)];
        let shut = |from: Vec3, way: Vec3| both.iter().map(|s| inside(s, from, way, 60.0)).sum::<f64>();
        // The largest plug the standard allows, corner to corner.
        for (y, z) in [(0.0, 0.0), (6.1, 0.0), (-6.1, 0.0), (0.0, 3.2), (0.0, -3.2), (5.4, 2.4), (-5.4, -2.4)] {
            assert_eq!(shut([21.1, y, 7.2 + z], X), 0.0, "{y}, {z}");
        }
        // The screen's lit area, and the wall beside it.
        for (x, y) in [(-2.0, 0.0), (6.9, 6.9), (-10.9, -6.9)] {
            assert_eq!(shut([x, y, 7.7], Z), 0.0, "{x}, {y}");
        }
        near(shut([12.0, 0.0, 9.5], Z), 2.0, 0.05);
        // Nobody said the cell needs anything, so it is told, not guessed.
        let why = |what: &str| made.report.skipped.iter().find(|s| s.what.contains(what)).map(|s| s.why.clone()).unwrap_or_default();
        assert!(why("cell): openings").contains("names no ports"), "{:?}", made.report.skipped);
        assert!(why("jst").contains("inside the case"));
        assert!(why("cell): standoffs").contains("no mounting holes"));
        assert!(made.report.warnings.iter().any(|w| w.contains("cell") && w.contains("unverified")), "{:?}", made.report.warnings);
    });
}

#[test]
fn the_lid_locates_and_is_held_by_screws_or_snaps() {
    shelf("case-lid").run(|l| {
        let k = kernel();
        for (fasten, said) in [(Fasten::Screws("M3".into()), "M3 screws from the lid"), (Fasten::Snaps, "snap hooks on the lid")] {
            let made = build(&k, &design(l), Options { fasten, ..Options::default() });
            made.fits();
            assert!(made.said(said), "{:?}", made.report);
            let split = made.doc.knob("case_split").unwrap().value.unwrap();
            // The lip goes 2.5 into the base, and is clear of its wall.
            let lid = &made.printed[1].mesh;
            let deepest = |z: f64| lid.positions.iter().any(|p| f64::from(p[2]) < z);
            assert!(deepest(split - 2.4));
            let (base, lid) = (made.solid(BASE), made.solid(LID));
            let y = made.printed[0].mesh.positions.iter().map(|p| f64::from(p[1])).fold(f64::NEG_INFINITY, f64::max);
            let at = |s: &Field, z: f64| inside(s, [0.0, y + 1.0, z], [0.0, -1.0, 0.0], 5.0);
            near(at(&base, split - 1.0), 2.0, 0.05);
            near(at(&lid, split - 1.0), 1.2, 0.1);
            // Between them there is the play it needs.
            let gap = |d: f64| base.eval([0.0, y - d, split - 1.0]) > 0.0 && lid.eval([0.0, y - d, split - 1.0]) > 0.0;
            assert!(gap(2.1));
        }
    });
}

#[test]
fn holes_and_the_split_are_exact_and_come_last() {
    shelf("case-exact").run(|l| {
        let k = kernel();
        let doc = design(l);
        let (made, _) = make(&k, &doc, &bodies(&k, &doc), &Options::default()).unwrap();
        let scene = made.scene.unwrap();
        /// Every leaf of a tool is an exact shape.
        fn exact(scene: &Scene, node: &Node) -> bool {
            match node {
                Node::Exact(_) => true,
                Node::Union { nodes, .. } => nodes.iter().all(|n| exact(scene, n)),
                Node::Place { node, .. } | Node::Move { node, .. } => exact(scene, node),
                Node::Use(name) => exact(scene, &scene.define.iter().find(|d| d.name == *name).unwrap().node),
                _ => false,
            }
        }
        assert_eq!(scene.pieces.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), [BASE, LID]);
        for piece in &scene.pieces {
            let Node::Cut { from, tools, .. } = &piece.node else { panic!("{} doesn't end in a cut", piece.name) };
            assert!(tools.len() >= 2 && tools.iter().all(|t| exact(&scene, t)), "{}: {tools:?}", piece.name);
            assert!(!exact(&scene, from));
        }
    });
}

#[test]
fn it_says_by_how_much_a_part_does_not_fit() {
    shelf("case-short").run(|l| {
        let k = kernel();
        let mut doc = Document::default();
        doc.push(placed(&l.need("cell").unwrap(), [0.0, 0.0, 0.0], [0.0; 3]));
        // A ball its corners stick out of: sqrt(15² + 10² + 2.5²) from its middle.
        let ball = Shape::Sphere { center: mm3([0.0, 0.0, 2.5]), radius: 17.0.into() };
        doc.scene = Some(Scene { define: vec![Named { name: "Ball".into(), node: field(ball) }], ..Scene::default() });
        let made = build(&k, &doc, Options { skin: Some("Ball".into()), fasten: Fasten::None, ..Options::default() });
        assert!(!made.check.fits);
        let far = (15f64 * 15.0 + 100.0 + 6.25).sqrt();
        let part = &made.check.parts[0];
        // The inside is a ball of 15: this far through it, and 0.5 to be clear.
        near(-part.room, far - 15.0, 0.05);
        near(part.short, far - 15.0 + 0.5, 0.05);
        assert!(made.check.problems.iter().any(|p| p.contains("doesn't fit inside this skin") && p.contains("needs 3.7 mm more") || p.contains("needs 3.69 mm more") || p.contains("needs 3.68 mm more")), "{:?}", made.check.problems);
    });
}

#[test]
fn any_field_body_can_be_the_skin_and_any_plane_the_split() {
    shelf("case-skin").run(|l| {
        let k = kernel();
        let mut doc = Document::default();
        doc.push(placed(&l.need("board").unwrap(), [0.0, 0.0, 12.0], [0.0; 3]));
        // Two blobs run together: no flat wall, no level top, and two shapes
        // inside each other whose seam mustn't be left in the hollow.
        let blob = |x: f64, r: [f64; 3]| field(Shape::Ellipsoid { center: mm3([x, 0.0, 12.0]), radii: mm3(r) });
        let node = Node::Union { nodes: vec![blob(-12.0, [30.0, 36.0, 22.0]), blob(14.0, [34.0, 32.0, 20.0])].into_iter().map(|n| match n { Node::Field { shape, .. } => Node::Field { shape, blend: 8.0.into() }, n => n }).collect(), blend: 0.0.into() };
        doc.scene = Some(Scene { define: vec![Named { name: "Blob".into(), node }], ..Scene::default() });
        let made = build(&k, &doc, Options { skin: Some("Blob".into()), split_normal: Some([0.1, 0.05, 1.0]), ..Options::default() });
        made.fits();
        // What it was made from is still there, as it was.
        let scene = made.doc.scene.as_ref().unwrap();
        assert!(scene.define.iter().any(|d| d.name == "Blob"));
        assert!(made.said("the outside is Blob") && made.said("screws from the lid"), "{:?}", made.report);
        // The edge of the base lies on the plane that was asked for.
        let split = made.doc.scene.as_ref().unwrap().define.iter().find(|d| d.name == ABOVE).unwrap();
        let above = made.doc.measured_tree(&bodies(&k, &made.doc), &split.node).unwrap();
        let points: Vec<Vec3> = made.printed[0].mesh.positions.iter().map(|p| p.map(f64::from)).collect();
        let d = k.scene_distance(&above, &points).unwrap();
        near(d.iter().copied().fold(f64::INFINITY, f64::min), 0.0, 0.01);
        let on: Vec<&Vec3> = points.iter().zip(&d).filter(|(_, d)| d.abs() < 0.01).map(|(p, _)| p).collect();
        let (low, high) = on.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[2]), h.max(p[2])));
        assert!(high - low > 4.0, "the split is level: {low} to {high}");
        // One hollow, with nothing left standing where the blobs meet.
        // (From x = 28 on there is the funnel of its USB socket.)
        let base = made.solid(BASE);
        assert_eq!(inside(&base, [-30.0, 0.0, 6.0], X, 55.0), 0.0);
    });
}

#[test]
fn the_case_follows_its_knobs_and_its_parts() {
    shelf("case-follow").run(|l| {
        let k = kernel();
        let made = build(&k, &design(l), Options::default());
        made.fits();
        // Nothing is planned again: the same nodes, with a knob turned and a
        // part moved and turned about.
        let mut doc = made.doc.clone();
        doc.set_knob("case_wall", "3").unwrap();
        doc.apply_expressions();
        let mut put = |at: Vec3, turn: Vec3| {
            let FeatureKind::Part { at: a, turn: t, .. } = &mut doc.features[1].kind else { panic!() };
            (*a, *t) = (at, turn);
            let bodies = bodies(&k, &doc);
            check(&k, &doc, &bodies, &printed(&k, &doc, &bodies)).unwrap()
        };
        let after = put([0.0, 31.0, 1.0], [0.0; 3]);
        assert!(after.fits, "{after:?}");
        assert!(after.pieces.iter().all(|p| p.wall.unwrap() > 2.94), "{after:?}");
        assert!(after.pieces[0].size[1] > made.check.pieces[0].size[1] + 5.0);
        // Turned into a post, which only planning it again moves, it says so.
        let after = put([4.0, 31.0, 0.0], [0.0, 0.0, 15.0]);
        assert!(after.problems.iter().any(|p| p.contains("cell") && p.contains("can't be lowered into the base")), "{after:?}");
        build(&k, &doc, Options::default()).fits();
    });
}

#[test]
fn planning_again_keeps_what_somebody_chose() {
    shelf("case-again").run(|l| {
        let k = kernel();
        let doc = design(l);
        let bodies = bodies(&k, &doc);
        let (once, _) = make(&k, &doc, &bodies, &Options::default()).unwrap();
        let knob = |doc: &Document, name: &str| doc.knob(name).unwrap().value.unwrap();
        // The split was only planned, so snaps, which need more depth, move it.
        let (snaps, _) = make(&k, &once, &bodies, &Options { fasten: Fasten::Snaps, ..Options::default() }).unwrap();
        assert!(knob(&snaps, "case_split") > knob(&once, "case_split"));
        // Turned by hand, it stays. So does what else the scene defines.
        let mut turned = once.clone();
        turned.set_knob("case_wall", "2.6").unwrap();
        turned.scene.as_mut().unwrap().define.push(Named { name: "Mine".into(), node: field(Shape::Sphere { center: mm3([0.0; 3]), radius: 1.0.into() }) });
        let (again, _) = make(&k, &turned, &bodies, &Options::default()).unwrap();
        near(knob(&again, "case_wall"), 2.6, 1e-9);
        assert!(again.scene.as_ref().unwrap().define.iter().any(|d| d.name == "Mine"));
        // A scene that is something else isn't replaced unasked.
        let mut other = doc.clone();
        other.scene = Some(Scene { root: field(Shape::Sphere { center: mm3([0.0; 3]), radius: 5.0.into() }), ..Scene::default() });
        let refused = make(&k, &other, &bodies, &Options::default()).unwrap_err();
        assert!(refused.contains("--replace"), "{refused}");
        assert!(make(&k, &other, &bodies, &Options { replace: true, ..Options::default() }).is_ok());
    });
}

#[test]
fn a_part_that_cannot_be_put_in_is_found() {
    shelf("case-stuck").run(|l| {
        let k = kernel();
        let made = build(&k, &design(l), Options { fasten: Fasten::None, ..Options::default() });
        made.fits();
        assert_eq!(made.check.order.len(), 2);
        // A bar across the base, over the cell.
        let mut doc = made.doc.clone();
        let bar = field(Shape::Box { center: mm3([0.0, 25.0, 5.9]), size: mm3([80.0, 4.0, 1.0]), round: 0.0.into() });
        let scene = doc.scene.as_mut().unwrap();
        scene.pieces[0].node = union(vec![scene.pieces[0].node.clone(), bar]);
        let bodies = bodies(&k, &doc);
        let after = check(&k, &doc, &bodies, &printed(&k, &doc, &bodies)).unwrap();
        assert!(after.problems.iter().any(|p| p.contains("cell") && p.contains("can't be lowered into the base")), "{after:?}");
    });
}

#[test]
fn the_steps_work_on_their_own() {
    shelf("case-steps").run(|l| {
        let k = kernel();
        // An open box, 2 thick, round nothing.
        let options = Options { parts: vec!["none".into()], size: Some([60.0, 40.0, 20.0]), whole: true, open: true, ..Options::default() };
        let made = build(&k, &Document::default(), options);
        made.fits();
        let round = |x: f64, y: f64, r: f64| x * y - (4.0 - std::f64::consts::PI) * r * r;
        near(made.printed[0].mesh.volume, 18.0 * round(60.0, 40.0, 5.0) - 16.0 * round(56.0, 36.0, 3.0), 60.0);
        // In two, with a hook at each end that catches.
        let step = |doc: &Document, what: Alone| alone::make(doc, &[], &what).unwrap().0;
        let mut doc = step(&made.doc, Alone::Split { body: None, at: [0.0, 0.0, 12.0], normal: Z });
        for x in [26.0, -26.0] {
            doc = step(&doc, Alone::Snap { at: [x, 0.0, 12.0], wide: Some([0.0, x.signum(), 0.0]), deep: 6.0 });
        }
        let pieces = printed(&k, &doc, &[]);
        let found = check(&k, &doc, &[], &pieces).unwrap();
        assert!(found.fits, "{found:?}");
        // Standoffs under the board alone, on a plate.
        let mut doc = Document::default();
        doc.push(placed(&l.need("board").unwrap(), [0.0; 3], [0.0; 3]));
        let bodies = bodies(&k, &doc);
        let (doc, report) = alone::make(&doc, &bodies, &Alone::Standoffs { part: "board".into(), height: 6.0, plate: 2.0 }).unwrap();
        assert!(report.made[0].starts_with("4 standoffs"), "{report:?}");
        let pieces = printed(&k, &doc, &bodies);
        assert!(pieces[0].report.closed && pieces[0].report.pieces == 1);
        let solid = Field::sampled(&pieces[0].mesh, 0.0).unwrap();
        for [x, y] in HOLES {
            near(solid.eval([x, y, -3.0]), 1.45, 0.02);
        }
        near(inside(&solid, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 20.0), 2.0, 0.03);
    });
}

#[test]
fn only_the_case_is_exported_a_file_to_a_piece() {
    let shelf = shelf("case-export");
    shelf.run(|l| {
        let mut worker = crate::worker::Worker::new(Default::default());
        let task = cli::Task::Case(Box::new(Options { cell: 0.8, fasten: Fasten::None, ..Options::default() }));
        let answer = worker.enclosure(&design(l), &task, true).unwrap();
        let found = answer.check.unwrap();
        assert!(found.fits, "{found:?}");
        let path = shelf.dir.join("case.stl");
        let said = worker.export(&answer.doc, &[], &path, false, &Default::default()).unwrap();
        assert!(said.contains("exported 2 piece(s)") && said.contains("each the way up it prints"), "{said}");
        for name in ["case-base.stl", "case-lid.stl"] {
            let bytes = std::fs::read(shelf.dir.join(name)).unwrap();
            let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
            let point = |at: usize| -> [f32; 3] { std::array::from_fn(|k| f32::from_le_bytes(bytes[at + 4 * k..at + 4 * k + 4].try_into().unwrap())) };
            // Every edge between two triangles, once each way.
            let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
            let mut low = f32::INFINITY;
            for t in 0..count {
                let c: [[f32; 3]; 3] = std::array::from_fn(|i| point(84 + 50 * t + 12 + 12 * i));
                for i in 0..3 {
                    low = low.min(c[i][2]);
                    let (a, b) = (c[i].map(f32::to_bits), c[(i + 1) % 3].map(f32::to_bits));
                    *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
                }
            }
            assert!(edges.values().all(|n| *n == 0), "{name} isn't closed");
            // Lying on the bed.
            assert!(low.abs() < 1e-3, "{name} starts at {low}");
        }
    });
}

/// A bust for a sculpt: a block to stand on, shoulders, a head with a nose,
/// all bumps. Written to a file, and read back as a stranger's mesh.
fn bust(folder: &std::path::Path) -> FeatureKind {
    let join = |a: &Field, b: &Field, r: f64| Field::boolean(a, b, BooleanOp::Union, fission_field::Edge::Round(r));
    let block = Field::cuboid([0.0, 0.0, 13.0], [64.0, 50.0, 26.0], 2.0);
    let mut shape = join(&join(&block, &Field::sphere([0.0, 0.0, 30.0], 20.0), 6.0), &Field::sphere([0.0, 0.0, 58.0], 18.0), 4.0);
    for i in 0..9 {
        let (s, c) = (f64::from(i) * 0.7).sin_cos();
        shape = join(&shape, &Field::sphere([17.0 * c, 17.0 * s, 60.0 + f64::from(i % 3) * 3.0], 3.0), 1.0);
    }
    let path = folder.join("bust.stl");
    crate::app::write_meshes(&[("bust".into(), fission_field::mesh::build(&shape, 0.6))], &path).unwrap();
    crate::mesh::feature(&path).unwrap()
}

#[test]
fn a_sculpt_becomes_the_outside_and_keeps_its_surface() {
    let shelf = shelf("case-sculpt");
    let store = shelf.dir.join("meshes");
    fission_model::meshes::with_store(&store, || {
        shelf.run(|l| {
            let k = kernel();
            let mut doc = Document::default();
            doc.push(bust(&shelf.dir));
            // Its socket 7 mm behind the block's side, its underside down.
            doc.push(placed(&l.need("board").unwrap(), [2.0, 0.0, 8.0], [0.0; 3]));
            // The lid underneath, so that all the screws are.
            let options = Options { skin: Some("Mesh1".into()), up: [0.0, 0.0, -1.0], ports: Some(vec!["usb-c".into()]), fasten: Fasten::Screws("M2".into()), count: 2, ..Options::default() };
            let made = build(&k, &doc, options);
            made.fits();
            assert!(made.said("with its own surface kept") && made.said("slide into slots in the posts"), "{:?}", made.report);
            assert!(made.said("in the lid, so the part goes on the lid first"), "{:?}", made.report);
            assert!(made.said("the base is printed standing on the split") && made.report.skipped.iter().any(|s| s.what.contains("screen") && s.why.contains("--ports")), "{:?}", made.report);
            // The triangles of the file are still there, but where the split
            // and the socket's opening go, and under it, where the screws are.
            let file = fission_model::meshfile::read(&shelf.dir.join("bust.stl")).unwrap().soup;
            let sunk = file.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
            let (base, lid) = (made.solid(BASE), made.solid(LID));
            let split = -made.printed[0].mesh.positions.iter().map(|p| -f64::from(p[2])).fold(f64::NEG_INFINITY, f64::max);
            let away = |p: &Vec3| p[2] > 0.5 && (p[2] - split).abs() > 0.5 && !(p[0] > 25.0 && p[1].abs() < 8.0 && p[2] < 20.0);
            let points: Vec<Vec3> = file.points.iter().map(|p| [p[0], p[1], p[2] - sunk]).filter(away).collect();
            let off = |p: &Vec3| base.eval(*p).abs().min(lid.eval(*p).abs());
            let mut off: Vec<f64> = points.iter().step_by(5).map(off).collect();
            off.sort_by(f64::total_cmp);
            assert!(off.len() > 1000 && off[off.len() - 1] < 0.002, "{:?}", &off[off.len() - 5..]);
            // As a file, with corners that round to the same tenth of a micron
            // taken as one, every edge still has just two triangles.
            for piece in &made.printed {
                let mut at = std::collections::HashMap::new();
                let corners: Vec<usize> = piece.mesh.indices.iter().map(|&i| {
                    let place = piece.mesh.positions[i as usize].map(|x| (f64::from(x) * 1e4).round() as i64);
                    let n = at.len();
                    *at.entry(place).or_insert(n)
                }).collect();
                let mut edges = std::collections::HashSet::new();
                for t in corners.chunks_exact(3) {
                    for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                        assert!(a != b && edges.insert((a, b)), "a triangle folds over");
                    }
                }
                assert!(edges.iter().all(|&(a, b)| edges.contains(&(b, a))));
            }
            // And said so.
            let fate = made.printed[0].report.sculpt.as_ref().unwrap();
            assert!(fate.remade < 0.001 && fate.own > 0.7, "{}", fate.line());
            // Its wall is as thick as was asked, over the crown and in the side.
            near(inside(&base, [0.0, 0.0, 85.0], [0.0, 0.0, -1.0], 20.0), 2.0, 0.15);
            near(inside(&base, [0.0, 40.0, 18.0], [0.0, -1.0, 0.0], 18.0), 2.0, 0.15);
            // It stands on its split, and the lid on its underside.
            assert!(made.printed[0].up.unwrap()[2] > 0.99 && made.printed[1].up.unwrap()[2] > 0.99, "{:?} {:?}", made.printed[0].up, made.printed[1].up);
        })
    });
}

#[test]
fn a_part_without_holes_lies_on_the_near_side_of_a_tall_sculpt() {
    let shelf = shelf("case-cradle");
    fission_model::meshes::with_store(&shelf.dir.join("meshes"), || {
        let k = kernel();
        let mut doc = Document::default();
        doc.push(bust(&shelf.dir));
        let sketch = fission_model::Sketch::Rect { plane: fission_model::OriginPlane::XY, offset: 7.0, center: [0.0; 2], size: [30.0, 20.0] };
        doc.push(FeatureKind::Extrude { sketch, distance: 5.0, symmetric: false, operation: fission_model::Operation::NewBody });
        let name = doc.features[1].name.clone();
        let options = Options { skin: Some("Mesh1".into()), parts: vec![name], up: [0.0, 0.0, -1.0], split: Some(70.0), fasten: Fasten::None, ..Options::default() };
        let made = build(&k, &doc, options);
        made.fits();
        assert!(made.said("in the lid") && made.report.skipped.iter().any(|s| s.why.contains("they would be poles")), "{:?}", made.report);
        // The lid has ribs under it, and the base nothing over it.
        let (base, lid) = (made.solid(BASE), made.solid(LID));
        let ribs = (0..60).filter(|i| lid.eval([-15.0 + f64::from(*i) * 0.5, 2.0, 5.0]) < 0.0).count();
        assert!((4..40).contains(&ribs), "{ribs}");
        assert!((0..36).all(|i| base.eval([-9.0 + f64::from(i) * 0.5, 2.0, 50.0]) > 0.0));
    });
}

#[test]
fn a_port_deep_in_a_sculpt_gets_a_funnel() {
    let shelf = shelf("case-funnel");
    fission_model::meshes::with_store(&shelf.dir.join("meshes"), || {
        shelf.run(|l| {
            let k = kernel();
            let mut doc = Document::default();
            let mut mesh = bust(&shelf.dir);
            if let FeatureKind::ImportMesh { scale, .. } = &mut mesh {
                *scale = 1.3;
            }
            doc.push(mesh);
            doc.push(placed(&l.need("board").unwrap(), [2.0, 0.0, 10.0], [0.0; 3]));
            let options = Options { skin: Some("Mesh1".into()), up: [0.0, 0.0, -1.0], ports: Some(vec!["usb-c".into()]), fasten: Fasten::None, ..Options::default() };
            let made = build(&k, &doc, options);
            made.fits();
            assert!(made.said("widens to a funnel"), "{:?}", made.report);
            // The skin is at x = 41.6 and the socket at 23: from 10 mm out it
            // widens by 0.6 a side. The funnel is open, and has a wall.
            let base = made.solid(BASE);
            let r = 12.95f64.hypot(7.1) / 2.0;
            for x in [36.0, 40.0] {
                let wide = r + 0.6 * (x - 23.0 - 10.0);
                let across = |y: f64| base.eval([x, y, 14.6]);
                assert!(across(wide - 0.3) > 0.0 && across(wide + 1.0) < 0.0, "at {x}: {} {}", across(wide - 0.3), across(wide + 1.0));
            }
            // Nothing asked for that isn't there.
            let bodies = bodies(&k, &doc);
            let odd = Options { skin: Some("Mesh1".into()), ports: Some(vec!["scart".into()]), ..Options::default() };
            assert!(make(&k, &doc, &bodies, &odd).unwrap_err().contains("they have: jst, screen, usb-c"));
        })
    });
}
