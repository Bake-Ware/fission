use super::*;
use fission_kernel::Tree;
use fission_kernel::{KernelError, Mesh, Result, Vec3};
use std::path::Path;

/// Kernel that records the ops applied to each solid as a string.
struct Fake;

impl Kernel for Fake {
    type Solid = String;

    fn extrude(&self, profile: &Profile, distance: f64) -> Result<String> {
        let z = profile.plane().origin[2];
        Ok(format!("extrude({distance}@{z})"))
    }
    fn revolve(&self, _: &Profile, origin: Vec3, dir: Vec3, degrees: f64) -> Result<String> {
        Ok(format!("revolve({degrees}@{origin:?}/{dir:?})"))
    }
    fn loft(&self, sections: &[Profile]) -> Result<String> {
        let zs: Vec<String> = sections.iter().map(|p| format!("{}", p.plane().origin[2])).collect();
        Ok(format!("loft({})", zs.join(",")))
    }
    fn sweep(&self, _: &Profile, path: &[fission_kernel::Seg3], frame: fission_kernel::SweepFrame) -> Result<String> {
        Ok(match frame {
            fission_kernel::SweepFrame::Square => format!("sweep({})", path.len()),
            fission_kernel::SweepFrame::About(axis) => format!("sweep({} about {axis:?})", path.len()),
        })
    }
    fn edge_points(&self, s: &String, e: &fission_kernel::EdgeHint) -> Result<Vec<Vec3>> {
        // An edge of length 2 along its direction, on the body it was asked of.
        assert!(!s.is_empty());
        Ok(vec![std::array::from_fn(|k| e.mid[k] - e.dir[k]), std::array::from_fn(|k| e.mid[k] + e.dir[k])])
    }
    fn boolean(&self, a: &String, b: &String, op: BooleanOp) -> Result<String> {
        Ok(format!("{op:?}({a},{b})"))
    }
    fn fillet(&self, s: &String, sel: EdgeSelection, radius: f64) -> Result<String> {
        if radius > 10.0 {
            return Err(KernelError::Operation { op: "fillet", reason: "too big".into() });
        }
        match sel {
            EdgeSelection::All => Ok(format!("fillet({s})")),
            EdgeSelection::Near(h) => Ok(format!("fillet{}({s})", h.len())),
        }
    }
    fn chamfer(&self, s: &String, _: EdgeSelection, _: f64) -> Result<String> {
        Ok(format!("chamfer({s})"))
    }
    fn shell(&self, s: &String, t: f64, open: &[fission_kernel::FaceHint]) -> Result<String> {
        Ok(format!("shell{t}/{}({s})", open.len()))
    }
    fn draft(&self, s: &String, faces: &[fission_kernel::FaceHint], _: Vec3, _: Vec3, degrees: f64) -> Result<String> {
        Ok(format!("draft{degrees}/{}({s})", faces.len()))
    }
    fn offset_faces(&self, s: &String, faces: &[fission_kernel::FaceHint], distance: f64) -> Result<String> {
        Ok(format!("offset{distance}/{}({s})", faces.len()))
    }
    fn thread(&self, s: &String, _: &fission_kernel::FaceHint, pitch: f64, left: bool) -> Result<String> {
        Ok(format!("thread{pitch}{}({s})", if left { "L" } else { "" }))
    }
    fn coil(&self, _: Vec3, _: Vec3, _: Vec3, radius: f64, end_radius: f64, pitch: f64, turns: f64, _: bool, section: f64) -> Result<String> {
        if end_radius != radius {
            return Ok(format!("coil{radius}-{end_radius}/{pitch}/{turns}/{section}"));
        }
        Ok(format!("coil{radius}/{pitch}/{turns}/{section}"))
    }
    fn delete_faces(&self, s: &String, faces: &[fission_kernel::FaceHint]) -> Result<String> {
        Ok(format!("delete{}({s})", faces.len()))
    }
    fn scale(&self, s: &String, _: Vec3, factor: f64) -> String {
        format!("S{factor}({s})")
    }
    fn translate(&self, s: &String, by: Vec3) -> String {
        format!("T{by:?}({s})")
    }
    fn rotate(&self, s: &String, _: Vec3, _: Vec3, degrees: f64) -> String {
        format!("R{degrees}({s})")
    }
    fn mirror(&self, s: &String, _: Vec3, n: Vec3) -> String {
        format!("M{n:?}({s})")
    }
    fn compound(&self, solids: &[String]) -> String {
        format!("C({})", solids.join(","))
    }
    fn blend(&self, a: &String, b: &String, op: BooleanOp, radius: f64) -> Result<String> {
        Ok(format!("blend{radius}/{op:?}({a},{b})"))
    }
    fn to_field(&self, s: &String, cell: f64) -> Result<String> {
        Ok(format!("field{cell}({s})"))
    }
    fn volume(&self, _: &String) -> f64 {
        1.0
    }
    fn tessellate(&self, _: &String, _: f64) -> Result<Mesh> {
        Ok(Mesh::default())
    }
    fn face_count(&self, _: &String) -> usize {
        0
    }
    fn export_step(&self, _: &[String], _: &Path) -> Result<()> {
        Ok(())
    }
    fn import_step(&self, _: &Path) -> Result<String> {
        Ok("step".into())
    }
}

#[test]
fn sample_regenerates_in_order() {
    let regen = Document::sample().regenerate(&Fake);
    assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok));
    assert_eq!(regen.bodies.len(), 1);
    assert_eq!(
        regen.bodies[0].solid,
        "fillet(Subtract(Union(extrude(12@0),extrude(25@12)),extrude(12@0)))"
    );
}

#[test]
fn marker_rolls_back_later_features() {
    let mut doc = Document::sample();
    doc.marker = 1;
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "extrude(12@0)");
    assert_eq!(regen.status[1..], [FeatureStatus::RolledBack, FeatureStatus::RolledBack, FeatureStatus::RolledBack]);
}

#[test]
fn failing_feature_is_reported_and_skipped() {
    let mut doc = Document::sample();
    doc.features[3].kind = FeatureKind::Fillet { radius: 50.0, edges: vec![] };
    doc.push(FeatureKind::Chamfer { distance: 1.0, edges: vec![] });
    let regen = doc.regenerate(&Fake);
    assert!(matches!(regen.status[3], FeatureStatus::Error(_)));
    assert_eq!(regen.status[4], FeatureStatus::Ok);
    assert!(regen.bodies[0].solid.starts_with("chamfer(Subtract("));
}

#[test]
fn suppressed_feature_is_skipped() {
    let mut doc = Document::sample();
    doc.features[2].suppressed = true;
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[2], FeatureStatus::Suppressed);
    assert!(!regen.bodies[0].solid.contains("Subtract"));
}

#[test]
fn join_without_body_errors() {
    let mut doc = Document::default();
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Circle { plane: OriginPlane::XY, offset: 0.0, center: [0.0; 2], radius: 1.0 },
        distance: 1.0,
        symmetric: false,
        operation: Operation::Cut,
    });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[0], FeatureStatus::Error("Cut needs an existing body".into()));
}

#[test]
fn symmetric_extrude_starts_below_plane() {
    let mut doc = Document::default();
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Rect { plane: OriginPlane::XY, offset: 0.0, center: [0.0; 2], size: [1.0, 1.0] },
        distance: 5.0,
        symmetric: true,
        operation: Operation::NewBody,
    });
    assert_eq!(doc.regenerate(&Fake).bodies[0].solid, "extrude(10@-5)");
}

#[test]
fn push_inserts_at_marker_and_names_by_type() {
    let mut doc = Document::sample();
    doc.marker = 2;
    let at = doc.push(FeatureKind::Chamfer { distance: 1.0, edges: vec![] });
    assert_eq!(at, 2);
    assert_eq!(doc.marker, 3);
    assert_eq!(doc.features[2].name, "Chamfer1");
    assert_eq!(doc.features[0].name, "Extrude1");
    assert_eq!(doc.features[1].name, "Extrude2");
}

#[test]
fn remove_keeps_marker_consistent() {
    let mut doc = Document::sample();
    doc.marker = 2;
    doc.remove(0);
    assert_eq!(doc.marker, 1);
    doc.remove(3);
    assert_eq!(doc.features.len(), 3);
}

#[test]
fn ron_round_trip() {
    let doc = Document::sample();
    let text = doc.to_ron().unwrap();
    assert_eq!(Document::from_ron(&text).unwrap(), doc);
}

#[test]
fn undo_redo() {
    let mut history = History::default();
    let mut doc = Document::sample();
    let before = doc.clone();
    doc.remove(0);
    history.record(before.clone());
    assert!(history.undo(&mut doc));
    assert_eq!(doc, before);
    assert!(history.redo(&mut doc));
    assert_eq!(doc.features.len(), 3);
    assert!(!history.redo(&mut doc));
}

#[test]
fn offset_planes_follow_normals() {
    assert_eq!(OriginPlane::XY.plane(5.0).origin, [0.0, 0.0, 5.0]);
    assert_eq!(OriginPlane::XZ.plane(5.0).origin, [0.0, -5.0, 0.0]);
    assert_eq!(OriginPlane::YZ.plane(5.0).origin, [5.0, 0.0, 0.0]);
}

#[test]
fn import_step_creates_a_body() {
    let mut doc = Document::default();
    doc.push(FeatureKind::ImportStep { path: "part.step".into(), operation: Operation::NewBody, hidden_parts: vec![] });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "step");
    assert_eq!(doc.features[0].name, "Import1");
}

#[test]
fn fillet_edges_go_to_their_own_bodies() {
    let mut doc = Document::default();
    let rect = |offset| Sketch::Rect { plane: OriginPlane::XY, offset, center: [0.0; 2], size: [1.0, 1.0] };
    for z in [0.0, 5.0] {
        doc.push(FeatureKind::Extrude { sketch: rect(z), distance: 1.0, symmetric: false, operation: Operation::NewBody });
    }
    let edge = |body| EdgeRef { body, mid: [0.0; 3], dir: [1.0, 0.0, 0.0] };
    doc.push(FeatureKind::Fillet { radius: 0.1, edges: vec![edge(0), edge(0)] });
    let regen = doc.regenerate(&Fake);
    // Two edges on the first body; the second body is untouched.
    assert_eq!(regen.bodies[0].solid, "fillet2(extrude(1@0))");
    assert_eq!(regen.bodies[1].solid, "extrude(1@5)");
}

#[test]
fn target_picks_the_body_to_cut() {
    let mut doc = Document::default();
    let rect = |offset| Sketch::Rect { plane: OriginPlane::XY, offset, center: [0.0; 2], size: [1.0, 1.0] };
    for z in [0.0, 5.0] {
        doc.push(FeatureKind::Extrude { sketch: rect(z), distance: 1.0, symmetric: false, operation: Operation::NewBody });
    }
    let cut = doc.push(FeatureKind::Extrude { sketch: rect(0.0), distance: 2.0, symmetric: false, operation: Operation::Cut });
    doc.features[cut].target = Some(0);
    let regen = doc.regenerate(&Fake);
    assert!(regen.bodies[0].solid.starts_with("Subtract("));
    assert_eq!(regen.bodies[1].solid, "extrude(1@5)");

    doc.features[cut].target = Some(7);
    assert_eq!(doc.regenerate(&Fake).status[cut], FeatureStatus::Error("the target body no longer exists".into()));
}

#[test]
fn old_files_without_new_fields_still_load() {
    let text = r#"(name: "Old", features: [(name: "Fillet1", kind: Fillet(radius: 1.0))], marker: 1)"#;
    let doc = Document::from_ron(text).unwrap();
    assert_eq!(doc.features[0].kind, FeatureKind::Fillet { radius: 1.0, edges: vec![] });
    assert_eq!(doc.features[0].target, None);
}

fn sketch_with_ring() -> sketch2d::Sketch {
    let mut s = sketch2d::Sketch::default();
    s.add_rectangle([0.0, 0.0], [40.0, 20.0]);
    s.add_circle([20.0, 10.0], 5.0);
    s
}

#[test]
fn extrude_sketch_profiles() {
    let mut doc = Document::default();
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 3.0, sketch: sketch_with_ring() });
    // The plate (point near a corner), not the disk.
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[2.0, 2.0]] },
        distance: 5.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status, vec![FeatureStatus::Ok, FeatureStatus::Ok]);
    assert_eq!(regen.bodies.len(), 1);
    assert_eq!(regen.bodies[0].solid, "extrude(5@3)", "on the sketch plane, 3 mm up");
    let out = regen.sketches[sk].as_ref().unwrap();
    assert_eq!(out.regions.len(), 2);
    assert_eq!(out.dof, 4 + 3, "free rectangle + free circle");
}

#[test]
fn two_profiles_extrude_as_one_tool() {
    let mut doc = Document::default();
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: sketch_with_ring() });
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[2.0, 2.0], [20.0, 10.0]] },
        distance: 1.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    assert_eq!(doc.regenerate(&Fake).bodies[0].solid, "Union(extrude(1@0),extrude(1@0))");
}

#[test]
fn lost_profile_is_an_error() {
    let mut doc = Document::default();
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: sketch_with_ring() });
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[100.0, 100.0]] },
        distance: 1.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    assert!(matches!(&doc.regenerate(&Fake).status[1], FeatureStatus::Error(m) if m.contains("no longer exists")));
}

#[test]
fn references_follow_deletes_reorders_and_inserts() {
    let mut doc = Document::default();
    doc.push(FeatureKind::Chamfer { distance: 1.0, edges: vec![] }); // 0: filler
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: sketch_with_ring() }); // 1
    let ex = doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[2.0, 2.0]] },
        distance: 1.0,
        symmetric: false,
        operation: Operation::NewBody,
    }); // 2
    let profile_sketch = |doc: &Document, i: usize| match &doc.features[i].kind {
        FeatureKind::Extrude { sketch: Sketch::Profiles { sketch, .. }, .. } => *sketch,
        _ => panic!(),
    };
    assert_eq!(profile_sketch(&doc, ex), 1);

    doc.remove(0);
    assert_eq!(profile_sketch(&doc, 1), 0, "delete before shifts the reference down");

    doc.marker = 0;
    doc.push(FeatureKind::Chamfer { distance: 1.0, edges: vec![] });
    assert_eq!(profile_sketch(&doc, 2), 1, "insert before shifts it up");

    doc.reorder(1, 0);
    assert_eq!(profile_sketch(&doc, 2), 0, "reorder moves it with the sketch");

    doc.remove(0);
    assert_eq!(profile_sketch(&doc, 1), usize::MAX, "deleting the sketch leaves a dangling reference");
    doc.marker = doc.features.len();
    assert!(matches!(doc.regenerate(&Fake).status[1], FeatureStatus::Error(_)));
}

fn two_boxes() -> Document {
    let mut doc = Document::default();
    for z in [0.0, 5.0] {
        doc.push(FeatureKind::Extrude {
            sketch: Sketch::Rect { plane: OriginPlane::XY, offset: z, center: [0.0; 2], size: [1.0, 1.0] },
            distance: 1.0,
            symmetric: false,
            operation: Operation::NewBody,
        });
    }
    doc
}

#[test]
fn combine_cuts_and_consumes_tools() {
    let mut doc = two_boxes();
    doc.push(FeatureKind::Combine { target: 0, tools: vec![1], operation: Operation::Cut, keep_tools: false });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies.len(), 1);
    assert_eq!(regen.bodies[0].solid, "Subtract(extrude(1@0),extrude(1@5))");

    doc.features[2].kind = FeatureKind::Combine { target: 0, tools: vec![0], operation: Operation::Join, keep_tools: true };
    assert!(matches!(doc.regenerate(&Fake).status[2], FeatureStatus::Error(_)));
}

#[test]
fn blend_rounds_the_seam_and_consumes_tools() {
    let mut doc = two_boxes();
    doc.push(FeatureKind::Blend { target: 0, tools: vec![1], operation: Operation::Join, radius: 3.0, keep_tools: false });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies.len(), 1);
    assert_eq!(regen.bodies[0].solid, "blend3/Union(extrude(1@0),extrude(1@5))");
    // The radius is a value like any other: typed, or an expression.
    assert_eq!(doc.features[2].kind.values_mut().iter().map(|v| v.0).collect::<Vec<_>>(), ["radius"]);

    // Like Combine: it needs an operation, tools, and a tool that isn't the target.
    let blend = |target, tools, operation, radius| FeatureKind::Blend { target, tools, operation, radius, keep_tools: true };
    for bad in [blend(0, vec![1], Operation::NewBody, 1.0), blend(0, vec![], Operation::Join, 1.0), blend(0, vec![0], Operation::Join, 1.0), blend(0, vec![1], Operation::Cut, -1.0)] {
        doc.features[2].kind = bad;
        assert!(matches!(doc.regenerate(&Fake).status[2], FeatureStatus::Error(_)));
    }
    doc.features[2].kind = blend(0, vec![1], Operation::Cut, 0.5);
    let kept = doc.regenerate(&Fake);
    assert_eq!(kept.bodies.len(), 2, "keep_tools leaves the tool");
    assert_eq!(kept.bodies[0].solid, "blend0.5/Subtract(extrude(1@0),extrude(1@5))");

    // Deleting the tool's feature leaves the blend pointing at nothing.
    doc.remove(1);
    assert!(matches!(doc.regenerate(&Fake).status[1], FeatureStatus::Error(_)));
}

#[test]
fn field_converts_the_last_body_or_the_listed_ones() {
    let mut doc = two_boxes();
    doc.push(FeatureKind::Field { bodies: vec![], cell: 0.0 });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "extrude(1@0)");
    assert_eq!(regen.bodies[1].solid, "field0(extrude(1@5))");
    doc.features[2].kind = FeatureKind::Field { bodies: vec![0, 1], cell: 0.25 };
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "field0.25(extrude(1@0))");
    assert_eq!(regen.bodies[1].solid, "field0.25(extrude(1@5))");
    // Both read back from text with their defaults.
    let text = "(name: \"t\", marker: 2, features: [
        (name: \"Field1\", kind: Field()),
        (name: \"Blend1\", kind: Blend(target: 0, tools: [1], operation: Join, radius: 2.0)),
    ])";
    let read = Document::from_ron(text).unwrap();
    assert_eq!(read.features[0].kind, FeatureKind::Field { bodies: vec![], cell: 0.0 });
    assert_eq!(read.features[1].kind, FeatureKind::Blend { target: 0, tools: vec![1], operation: Operation::Join, radius: 2.0, keep_tools: false });
}

#[test]
fn shell_mirror_move_pattern() {
    let mut doc = two_boxes();
    doc.push(FeatureKind::Shell { thickness: 0.2, faces: vec![] });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies[1].solid, "shell0.2/0(extrude(1@5))", "shells the last body");

    let mut doc = two_boxes();
    doc.push(FeatureKind::Mirror { bodies: vec![0], plane: OriginPlane::YZ, offset: 0.0, join: false });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies.len(), 3, "mirror makes a new body");
    assert_eq!(r.bodies[2].solid, "M[1.0, 0.0, 0.0](extrude(1@0))");

    let mut doc = two_boxes();
    doc.push(FeatureKind::Move { bodies: vec![1], translate: [0.0, 0.0, 2.0], axis: Axis::Z, degrees: 90.0, copy: false });
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid, "T[0.0, 0.0, 2.0](R90(extrude(1@5)))");

    let mut doc = two_boxes();
    doc.push(FeatureKind::Pattern {
        bodies: vec![0],
        pattern: PatternKind::Circular { axis: Axis::Z, count: 4, degrees: 360.0 },
        join: true,
    });
    let s = doc.regenerate(&Fake).bodies[0].solid.clone();
    for angle in ["R90(", "R180(", "R270("] {
        assert!(s.contains(angle), "{s}");
    }
    assert!(!s.contains("R360("), "a full circle doesn't duplicate the original");
}

#[test]
fn rectangular_pattern_in_two_directions_makes_count_minus_one_copies() {
    let ts = pattern_transforms(&PatternKind::Rectangular { dir: Axis::X, count: 3, spacing: 10.0, second: Some((Axis::Y, 2, 5.0)) }, &[]).unwrap();
    assert_eq!(ts.len(), 3 * 2 - 1);
}

#[test]
fn deleting_a_body_used_by_combine_leaves_an_error() {
    let mut doc = two_boxes();
    doc.push(FeatureKind::Combine { target: 0, tools: vec![1], operation: Operation::Join, keep_tools: false });
    doc.remove(1);
    assert!(matches!(doc.regenerate(&Fake).status[1], FeatureStatus::Error(_)));
}

#[test]
fn revolve_about_a_sketch_line() {
    // A rectangle beside a construction line at x = 5 on a sketch 2 mm up.
    let mut sketch = sketch2d::Sketch::default();
    sketch.add_rectangle([10.0, 0.0], [20.0, 10.0]);
    let a = sketch.add_point([5.0, 0.0]);
    let b = sketch.add_point([5.0, 10.0]);
    sketch.curves.push(sketch2d::Curve::Line { a, b, construction: true });
    let axis_curve = sketch.curves.len() - 1;
    let mut doc = Document::default();
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 2.0, sketch });
    doc.push(FeatureKind::Revolve {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[15.0, 5.0]] },
        axis: Axis::SketchLine { sketch: sk, curve: axis_curve },
        degrees: 180.0,
        operation: Operation::NewBody,
    });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status, vec![FeatureStatus::Ok, FeatureStatus::Ok]);
    // The construction line doesn't make a region of its own.
    assert_eq!(regen.sketches[sk].as_ref().unwrap().regions.len(), 1);
    assert_eq!(regen.bodies[0].solid, "revolve(180@[5.0, 0.0, 2.0]/[0.0, 1.0, 0.0])");

    // Moving the sketch later in the timeline keeps the axis pointing at it.
    doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: sketch2d::Sketch::default() });
    doc.reorder(2, 0);
    let FeatureKind::Revolve { axis: Axis::SketchLine { sketch, .. }, .. } = doc.features[2].kind else { panic!() };
    assert_eq!(sketch, sk + 1);
}

#[test]
fn construction_planes_follow_the_marker_and_suppression() {
    let mut doc = Document::default();
    let p = doc.push(FeatureKind::Plane { base: OriginPlane::XY, offset: 20.0, angle: 0.0 });
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 20.0, sketch: sketch_with_ring() });
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[2.0, 2.0]] },
        distance: 5.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status, vec![FeatureStatus::Ok; 3]);
    assert_eq!(regen.bodies[0].solid, "extrude(5@20)");
    assert_eq!(doc.construction_planes(), vec![(p, OriginPlane::XY, 20.0)]);
    assert_eq!(doc.features[p].name, "Plane1");
    doc.features[p].suppressed = true;
    assert!(doc.construction_planes().is_empty());
}

fn param(name: &str, expression: &str) -> Parameter {
    Parameter { name: name.into(), expression: expression.into(), quantity: crate::Quantity::Length, comment: String::new(), knob: None }
}

#[test]
fn parameters_drive_feature_values_and_sketch_dimensions() {
    // Out of order on purpose: wall depends on width.
    let mut doc = Document { parameters: vec![param("wall", "width / 20"), param("width", "40 mm")], ..Default::default() };
    let mut sketch = sketch2d::Sketch::default();
    let [bottom, ..] = sketch.add_rectangle([0.0, 0.0], [10.0, 10.0]);
    sketch.constraints.push(sketch2d::Constraint::Length(bottom, 10.0));
    let dim = sketch.constraints.len() - 1;
    let sk = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch });
    doc.features[sk].exprs.insert(dim_key(dim), "width".into());
    let ex = doc.push(FeatureKind::Extrude {
        sketch: Sketch::Profiles { sketch: sk, points: vec![[1.0, 1.0]] },
        distance: 1.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    doc.features[ex].exprs.insert("distance".into(), "wall * 3".into());

    assert!(doc.apply_expressions().is_empty());
    let FeatureKind::Extrude { distance, .. } = doc.features[ex].kind else { panic!() };
    assert_eq!(distance, 6.0);
    let FeatureKind::Sketch { sketch, .. } = &doc.features[sk].kind else { panic!() };
    assert!((sketch.line_length(bottom) - 40.0).abs() < 1e-6, "the sketch re-solved to the new width");

    // Change a parameter: everything follows.
    doc.parameters[1].expression = "50".into();
    assert!(doc.apply_expressions().is_empty());
    let FeatureKind::Extrude { distance, .. } = doc.features[ex].kind else { panic!() };
    assert_eq!(distance, 7.5);

    // Survives save and load.
    let back = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    assert_eq!(back.parameters, doc.parameters);
    assert_eq!(back.features[ex].exprs, doc.features[ex].exprs);
}

#[test]
fn parameter_cycles_are_reported() {
    let doc = Document { parameters: vec![param("a", "b + 1"), param("b", "a * 2")], ..Default::default() };
    let err = doc.parameter_values().unwrap_err();
    assert!(err.contains("a") && err.contains("b"), "{err}");
}

#[test]
fn loft_joins_regions_of_two_sketches() {
    let mut doc = Document::default();
    let rect = |s: f64| {
        let mut sk = sketch2d::Sketch::default();
        sk.add_rectangle([-s, -s], [s, s]);
        sk
    };
    let a = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: rect(10.0) });
    let p = doc.push(FeatureKind::Plane { base: OriginPlane::XY, offset: 30.0, angle: 0.0 });
    let b = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 30.0, sketch: rect(4.0) });
    doc.push(FeatureKind::Loft {
        sections: vec![Section { sketch: a, point: [0.0, 0.0] }, Section { sketch: b, point: [0.0, 0.0] }],
        operation: Operation::NewBody,
    });
    let regen = doc.regenerate(&Fake);
    assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
    assert_eq!(regen.bodies[0].solid, "loft(0,30)");
    // Inserting a feature before the sketches keeps the loft pointing at them.
    doc.marker = 0;
    doc.push(FeatureKind::Plane { base: OriginPlane::XZ, offset: 5.0, angle: 0.0 });
    doc.marker = doc.features.len();
    let FeatureKind::Loft { sections, .. } = &doc.features[4].kind else { panic!() };
    assert_eq!((sections[0].sketch, sections[1].sketch), (a + 1, b + 1));
    let _ = p;
}

#[test]
fn sweep_follows_the_chain_through_a_curve() {
    let mut doc = Document::default();
    let profile = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: {
        let mut s = sketch2d::Sketch::default();
        s.add_circle([0.0, 0.0], 2.0);
        s
    } });
    // An L of two lines sharing a point, on XZ: up Z, then along X.
    let mut path = sketch2d::Sketch::default();
    let o = path.add_point([0.0, 0.0]);
    let up = path.add_point([0.0, 20.0]);
    let side = path.add_point([15.0, 20.0]);
    path.curves.push(sketch2d::Curve::Line { a: o, b: up, construction: false });
    path.curves.push(sketch2d::Curve::Line { a: up, b: side, construction: false });
    let ps = doc.push(FeatureKind::Sketch { plane: OriginPlane::XZ, offset: 0.0, sketch: path });
    doc.push(FeatureKind::Sweep {
        profile: Sketch::Profiles { sketch: profile, points: vec![[0.0, 0.0]] },
        path: Some(PathRef { sketch: ps, curve: 1 }),
        path3d: None,
        operation: Operation::NewBody,
    });
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[2], FeatureStatus::Ok);
    assert_eq!(regen.bodies[0].solid, "sweep(2)", "both lines of the chain");
    let segs = regen.sketches[ps].as_ref().unwrap().path(1).unwrap();
    assert_eq!(segs[0], fission_kernel::Seg3::Line([0.0, 0.0, 0.0], [0.0, 0.0, 20.0]));
}

#[test]
fn tilted_planes_turn_about_their_x_direction() {
    let p = OriginPlane::XY.tilted(90.0).plane(5.0);
    assert!((p.normal[1] + 1.0).abs() < 1e-9 && p.normal[2].abs() < 1e-9, "{:?}", p.normal);
    assert_eq!(p.x_dir, [1.0, 0.0, 0.0]);
    assert!((p.origin[1] + 5.0).abs() < 1e-9);
    assert_eq!(OriginPlane::XZ.tilted(0.0), OriginPlane::XZ);
    let mut doc = Document::default();
    let i = doc.push(FeatureKind::Plane { base: OriginPlane::XY, offset: 0.0, angle: 30.0 });
    let (_, base, _) = doc.construction_planes()[0];
    let n = base.plane(0.0).normal;
    assert!((n[2] - 30f64.to_radians().cos()).abs() < 1e-9, "{n:?}");
    // Typing while the dialog is open sets the angle.
    assert_eq!(doc.features[i].kind.primary_value().map(|v| v.0), Some("angle"));
}

#[test]
fn construction_axis_references_follow_deletes() {
    let mut doc = Document::default();
    doc.push(FeatureKind::Plane { base: OriginPlane::XY, offset: 5.0, angle: 0.0 });
    let a = doc.push(FeatureKind::Axis { origin: [1.0, 2.0, 3.0], dir: [0.0, 0.0, 1.0] });
    let m = doc.push(FeatureKind::Move {
        bodies: vec![],
        translate: [0.0; 3],
        axis: Axis::Line { feature: a, origin: [1.0, 2.0, 3.0], dir: [0.0, 0.0, 1.0] },
        degrees: 90.0,
        copy: false,
    });
    doc.remove(0);
    let FeatureKind::Move { axis: Axis::Line { feature, .. }, .. } = doc.features[m - 1].kind else { panic!() };
    assert_eq!(feature, a - 1);
    assert_eq!(Axis::Line { feature, origin: [1.0, 2.0, 3.0], dir: [0.0, 0.0, 1.0] }.resolve(&[]).unwrap(), ([1.0, 2.0, 3.0], [0.0, 0.0, 1.0]));
}

#[test]
fn draft_goes_to_the_faces_body() {
    let mut doc = two_boxes();
    let face = |body| FaceRef { body, center: [0.5, 0.0, 0.5], normal: [1.0, 0.0, 0.0] };
    let d = doc.push(FeatureKind::Draft { faces: vec![face(0), face(0)], plane: OriginPlane::XY, offset: 0.0, degrees: 3.0, flip: false });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies[0].solid, "draft3/2(extrude(1@0))", "the first body, not the last");
    // Nothing picked is an error, not a silent no-op.
    doc.features[d].kind = FeatureKind::Draft { faces: vec![], plane: OriginPlane::XY, offset: 0.0, degrees: 3.0, flip: false };
    assert!(matches!(doc.regenerate(&Fake).status[d], FeatureStatus::Error(_)));
}

#[test]
fn scale_defaults_to_the_last_body_and_rejects_zero() {
    let mut doc = two_boxes();
    let s = doc.push(FeatureKind::Scale { bodies: vec![], center: [0.0; 3], factor: 0.5 });
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid, "S0.5(extrude(1@5))");
    doc.features[s].kind = FeatureKind::Scale { bodies: vec![0], center: [0.0; 3], factor: 0.0 };
    assert!(matches!(doc.regenerate(&Fake).status[s], FeatureStatus::Error(_)));
}

#[test]
fn face_edits_go_to_the_faces_body() {
    let mut doc = two_boxes();
    let face = |body| FaceRef { body, center: [0.5, 0.0, 0.5], normal: [1.0, 0.0, 0.0] };
    doc.push(FeatureKind::OffsetFace { faces: vec![face(0)], distance: 2.0 });
    doc.push(FeatureKind::DeleteFace { faces: vec![face(1), face(1)] });
    let r = doc.regenerate(&Fake);
    assert!(r.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", r.status);
    assert_eq!(r.bodies[0].solid, "offset2/1(extrude(1@0))");
    assert_eq!(r.bodies[1].solid, "delete2(extrude(1@5))");
    // Deleting the first box leaves the offset dangling, and re-points the delete.
    doc.remove(0);
    let FeatureKind::DeleteFace { faces } = &doc.features[2].kind else { panic!() };
    assert_eq!(faces[0].body, 0);
    assert!(matches!(doc.regenerate(&Fake).status[1], FeatureStatus::Error(_)));
}

#[test]
fn split_keeps_one_side_and_adds_the_other() {
    let mut doc = two_boxes();
    let s = doc.push(FeatureKind::Split { body: Some(0), plane: OriginPlane::YZ, offset: 0.0 });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies.len(), 3);
    assert!(r.bodies[0].solid.starts_with("Subtract(extrude(1@0)"), "{}", r.bodies[0].solid);
    assert!(r.bodies[2].solid.starts_with("Intersect(extrude(1@0)"));
    assert_eq!(r.bodies[2].created_by, s);
    // Its body reference follows a reorder.
    doc.remove(1);
    assert!(matches!(doc.features[1].kind, FeatureKind::Split { body: Some(0), .. }));
}

#[test]
fn construction_points_make_no_bodies() {
    let mut doc = two_boxes();
    let p = doc.push(FeatureKind::Point { pos: [1.0, 2.0, 3.0] });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies.len(), 2);
    assert_eq!(r.status[p], FeatureStatus::Ok);
    assert_eq!(doc.construction_points(), vec![(p, [1.0, 2.0, 3.0])]);
    doc.features[p].suppressed = true;
    assert!(doc.construction_points().is_empty());
}

fn hinge(doc: &mut Document, value: f64) -> usize {
    doc.push(FeatureKind::Joint {
        bodies: vec![1],
        motion: JointMotion::Revolute,
        axis: Axis::X,
        value,
        min: -180.0,
        max: 10.0,
    })
}

#[test]
fn joint_turns_its_bodies_within_limits() {
    let mut doc = two_boxes();
    hinge(&mut doc, -90.0);
    let r = doc.regenerate(&Fake);
    assert_eq!(r.bodies[0].solid, "extrude(1@0)", "the other body stays put");
    assert_eq!(r.bodies[1].solid, "R-90(extrude(1@5))");

    let mut doc = two_boxes();
    let j = hinge(&mut doc, 12.0);
    let r = doc.regenerate(&Fake);
    assert!(matches!(&r.status[j], FeatureStatus::Error(e) if e.contains("outside its limits")), "{:?}", r.status[j]);

    let mut doc = two_boxes();
    doc.push(FeatureKind::Joint { bodies: vec![], motion: JointMotion::Slider, axis: Axis::Z, value: 3.0, min: 0.0, max: 5.0 });
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid, "T[0.0, 0.0, 3.0](extrude(1@5))", "a slider with no bodies moves the last one");
    assert_eq!(doc.joints()[0].bodies, vec![1]);
}

#[test]
fn joint_value_set_through_its_parameter() {
    let mut doc = two_boxes();
    let j = hinge(&mut doc, 0.0);
    doc.parameters.push(Parameter { name: "fold".into(), expression: "-30 deg".into(), quantity: Quantity::Angle, comment: String::new(), knob: None });
    doc.features[j].exprs.insert("value".into(), "fold".into());
    assert!(doc.apply_expressions().is_empty());
    assert_eq!(doc.joint("").unwrap().value, -30.0);

    doc.set_joint_value(j, -500.0);
    assert_eq!(doc.parameters[0].expression, "-180 deg", "clamped, and written to the parameter");
    assert!(doc.apply_expressions().is_empty());
    assert_eq!(doc.joint("joint1").unwrap().value, -180.0);
}

#[test]
fn joint_survives_ron_and_reorders() {
    let mut doc = two_boxes();
    hinge(&mut doc, 5.0);
    doc.reorder(0, 1);
    let FeatureKind::Joint { bodies, .. } = &doc.features[2].kind else { panic!() };
    assert_eq!(bodies, &vec![0], "body references follow the reorder");
    let back = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    assert_eq!(back, doc);
}

#[test]
fn rigid_rotation_about_an_offset_axis() {
    let r = Rigid::joint(JointMotion::Revolute, [0.0, -33.0, 18.9], [1.0, 0.0, 0.0], 90.0);
    let p = r.point([5.0, -33.0, 28.9]); // 10 above the axis
    let want = [5.0, -43.0, 18.9]; // turned +90 about +X: +Z goes to -Y
    for k in 0..3 {
        assert!((p[k] - want[k]).abs() < 1e-9, "{p:?}");
    }
    let s = Rigid::joint(JointMotion::Slider, [0.0; 3], [0.0, 1.0, 0.0], 4.0);
    assert_eq!(s.point([1.0, 1.0, 1.0]), [1.0, 5.0, 1.0]);
}

#[test]
fn canvas_places_its_cropped_corners_on_the_plane() {
    let mut doc = Document::default();
    doc.push(FeatureKind::Canvas {
        path: "ref.png".into(),
        plane: OriginPlane::XZ,
        offset: 0.0,
        center: [10.0, 5.0],
        size: [40.0, 20.0],
        rotation: 0.0,
        crop: [0.25, 0.0, 0.75, 0.5],
        opacity: 0.5,
    });
    let r = doc.regenerate(&Fake);
    assert_eq!(r.status, vec![FeatureStatus::Ok]);
    assert!(r.bodies.is_empty(), "a canvas makes no body");
    let c = &doc.canvases()[0];
    let xz = OriginPlane::XZ.plane(0.0);
    assert_eq!(c.corners[0], xz.to_world([-10.0, -5.0]));
    assert_eq!(c.corners[2], xz.to_world([30.0, 15.0]));
    assert_eq!(c.uv[0], [0.25, 0.5], "bottom-left shows the crop's left edge, bottom edge");
    assert_eq!(c.uv[2], [0.75, 0.0]);

    let back = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    assert_eq!(back, doc);
    let minimal = r#"(name: "c", features: [(name: "Canvas1", kind: Canvas(path: "a.jpg", plane: XY, size: (10.0, 10.0)))], marker: 1)"#;
    let FeatureKind::Canvas { crop, opacity, .. } = Document::from_ron(minimal).unwrap().features[0].kind.clone() else { panic!() };
    assert_eq!((crop, opacity), ([0.0, 0.0, 1.0, 1.0], 0.5), "defaults: whole image, half opacity");
}

#[test]
fn recropping_a_canvas_trims_without_moving_or_stretching() {
    let mut kind = FeatureKind::Canvas {
        path: "a.png".into(),
        plane: OriginPlane::XY,
        offset: 0.0,
        center: [0.0, 0.0],
        size: [100.0, 50.0],
        rotation: 0.0,
        crop: [0.0, 0.0, 1.0, 1.0],
        opacity: 0.5,
    };
    // Keep the right half and the top half.
    recrop_canvas(&mut kind, [0.5, 0.0, 1.0, 0.5]);
    let FeatureKind::Canvas { center, size, crop, .. } = &kind else { panic!() };
    assert_eq!(*size, [50.0, 25.0]);
    assert_eq!(*center, [25.0, 12.5], "the right/top quarter stays where it was");
    assert_eq!(*crop, [0.5, 0.0, 1.0, 0.5]);
    // Crop edges can't cross.
    recrop_canvas(&mut kind, [0.9, 0.4, 0.2, 0.1]);
    let FeatureKind::Canvas { crop, .. } = &kind else { panic!() };
    assert!(crop[2] > crop[0] && crop[3] > crop[1], "{crop:?}");
}

#[test]
fn appearance_alone_is_not_a_geometry_change() {
    let doc = Document::sample();
    let mut colored = doc.clone();
    colored.features[1].color = Some([0.8, 0.2, 0.2]);
    assert!(colored.same_except_appearance(&doc));
    let mut moved = colored.clone();
    moved.marker -= 1;
    assert!(!moved.same_except_appearance(&doc));
    let mut renamed = colored.clone();
    renamed.features[0].name = "Other".into();
    assert!(!renamed.same_except_appearance(&doc));
}

#[test]
fn a_last_joint_moves_without_regenerating() {
    let mut doc = two_boxes();
    let j = hinge(&mut doc, -90.0);
    doc.push(FeatureKind::Axis { origin: [0.0; 3], dir: [1.0, 0.0, 0.0] });
    let mut moved = doc.clone();
    moved.set_joint_value(j, -30.0);
    assert!(moved.only_joint_moved(&doc, j));

    let mut other = moved.clone();
    other.features[0].suppressed = true;
    assert!(!other.only_joint_moved(&doc, j), "anything else changing needs a rebuild");

    // A later joint on the same body: rotations don't commute.
    let mut two = doc.clone();
    hinge(&mut two, 0.0);
    let mut two_moved = two.clone();
    two_moved.set_joint_value(j, -30.0);
    assert!(!two_moved.only_joint_moved(&two, j));

    // A later feature building on the moved body.
    let mut cut = doc.clone();
    cut.push(FeatureKind::Extrude {
        sketch: Sketch::Rect { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], size: [1.0, 1.0] },
        distance: 1.0,
        symmetric: false,
        operation: Operation::Cut,
    });
    let mut cut_moved = cut.clone();
    cut_moved.set_joint_value(j, -30.0);
    assert!(!cut_moved.only_joint_moved(&cut, j));
}

#[test]
fn cached_regeneration_matches_a_fresh_one() {
    let summary = |r: &Regen<String>| {
        let bodies: Vec<_> = r.bodies.iter().map(|b| (b.name.clone(), b.solid.clone(), b.created_by)).collect();
        (bodies, r.status.clone())
    };
    let mut cache = RegenCache::default();
    let mut doc = Document::sample();
    let check = |doc: &Document, cache: &mut RegenCache<String>| {
        assert_eq!(summary(&doc.regenerate_cached(&Fake, cache)), summary(&doc.regenerate(&Fake)));
    };
    check(&doc, &mut cache);
    assert_eq!(cache.len(), 4);
    check(&doc, &mut cache);

    // An edit in the middle, a failing feature, and back.
    let FeatureKind::Extrude { distance, .. } = &mut doc.features[1].kind else { panic!() };
    *distance = 30.0;
    check(&doc, &mut cache);
    let before_edit = cache.len();
    let FeatureKind::Fillet { radius, .. } = &mut doc.features[3].kind else { panic!() };
    *radius = 40.0;
    check(&doc, &mut cache);
    let FeatureKind::Fillet { radius, .. } = &mut doc.features[3].kind else { panic!() };
    *radius = 2.0;
    check(&doc, &mut cache);
    assert_eq!(cache.len(), before_edit + 1, "undoing an edit finds the old model");

    // Rolling back keeps the later steps for rolling forward again.
    let kept = cache.len();
    doc.marker = 2;
    check(&doc, &mut cache);
    doc.marker = 4;
    check(&doc, &mut cache);
    assert_eq!(cache.len(), kept, "nothing new was built");

    // Suppressing, and renaming (which doesn't rebuild anything).
    doc.features[2].suppressed = true;
    check(&doc, &mut cache);
    doc.features[0].body_name = Some("Base".into());
    check(&doc, &mut cache);
    assert_eq!(doc.regenerate_cached(&Fake, &mut cache).bodies[0].name, "Base");
}


fn helix_curve(end_diameter: Option<f64>) -> FeatureKind {
    FeatureKind::Curve {
        curve: Curve3::Helix { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], diameter: 20.0, end_diameter, pitch: 5.0, turns: 2.0, left_hand: false },
    }
}

fn circle_sweep(path3d: Option<Path3d>) -> FeatureKind {
    FeatureKind::Sweep {
        profile: Sketch::Circle { plane: OriginPlane::XZ, offset: 0.0, center: [10.0, 0.0], radius: 1.0 },
        path: None,
        path3d,
        operation: Operation::NewBody,
    }
}

#[test]
fn coil_tapers_to_its_end_diameter() {
    let coil = |end_diameter| FeatureKind::Coil {
        plane: OriginPlane::XY,
        offset: 0.0,
        center: [0.0, 0.0],
        diameter: 20.0,
        end_diameter,
        pitch: 5.0,
        turns: 3.0,
        section: 2.0,
        left_hand: false,
        operation: Operation::NewBody,
    };
    let mut doc = Document::default();
    doc.push(coil(None));
    doc.push(coil(Some(30.0)));
    doc.push(coil(Some(0.0)));
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "coil10/5/3/2");
    assert_eq!(regen.bodies[1].solid, "coil10-15/5/3/2");
    assert!(matches!(regen.status[2], FeatureStatus::Error(_)));
    // The end diameter follows a parameter like any other value.
    doc.parameters.push(param("mouth", "44 mm"));
    doc.features[1].exprs.insert("end_diameter".into(), "mouth".into());
    assert!(doc.apply_expressions().is_empty());
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid, "coil10-22/5/3/2");
    // Coils saved before tapers existed are cylinders.
    doc.features[1].exprs.clear();
    let text = doc.to_ron().unwrap();
    let old: String = text.lines().filter(|l| !l.contains("end_diameter")).collect::<Vec<_>>().join("\n");
    assert_eq!(text.lines().count() - old.lines().count(), 2, "only tapered coils write the field");
    let old = Document::from_ron(&old).unwrap();
    assert_eq!(old.regenerate(&Fake).bodies[1].solid, "coil10/5/3/2");
}

#[test]
fn sweep_follows_curves_in_space() {
    let mut doc = Document::default();
    let helix = doc.push(helix_curve(Some(30.0)));
    let spline = doc.push(FeatureKind::Curve {
        curve: Curve3::Spline { points: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 5.0], [10.0, 10.0, 10.0], [0.0, 10.0, 20.0]], closed: false },
    });
    doc.push(circle_sweep(Some(Path3d::Curve(helix))));
    doc.push(circle_sweep(Some(Path3d::Curve(spline))));
    let regen = doc.regenerate(&Fake);
    assert!(regen.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", regen.status);
    // Round a helix the profile keeps facing its axis; along a spline it
    // stays square to the path.
    assert_eq!(regen.bodies[0].solid, "sweep(1 about [0.0, 0.0, 1.0])");
    assert_eq!(regen.bodies[1].solid, "sweep(1)");
    assert_eq!(doc.construction_curves().len(), 2);

    // A curve that's suppressed, or made after the sweep, is an error.
    doc.features[helix].suppressed = true;
    assert!(matches!(doc.regenerate(&Fake).status[2], FeatureStatus::Error(_)));
    doc.features[helix].suppressed = false;
    doc.reorder(helix, 3);
    let regen = doc.regenerate(&Fake);
    assert!(matches!(&doc.features[1].kind, FeatureKind::Sweep { path3d: Some(Path3d::Curve(3)), .. }), "the reference follows the move");
    assert!(matches!(regen.status[1], FeatureStatus::Error(_)));

    // A spline needs two different points.
    let mut bad = Document::default();
    bad.push(FeatureKind::Curve { curve: Curve3::Spline { points: vec![[1.0; 3], [1.0; 3]], closed: false } });
    assert!(matches!(bad.regenerate(&Fake).status[0], FeatureStatus::Error(_)));
}

#[test]
fn sweep_follows_body_edges_joined_end_to_end() {
    let mut doc = two_boxes();
    let body = doc.features.len() - 1;
    // Two edges meeting at (2, 0, 0), picked out of order and one backwards.
    let edges = vec![
        EdgeRef { body, mid: [3.0, 0.0, 0.0], dir: [-1.0, 0.0, 0.0] },
        EdgeRef { body, mid: [1.0, 0.0, 0.0], dir: [1.0, 0.0, 0.0] },
    ];
    let sweep = doc.push(circle_sweep(Some(Path3d::Edges(edges))));
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[sweep], FeatureStatus::Ok);
    assert_eq!(regen.bodies.last().unwrap().solid, "sweep(2)");
    // Edges that don't meet aren't a path.
    let FeatureKind::Sweep { path3d: Some(Path3d::Edges(edges)), .. } = &mut doc.features[sweep].kind else { unreachable!() };
    edges[1].mid = [9.0, 0.0, 0.0];
    assert!(matches!(doc.regenerate(&Fake).status[sweep], FeatureStatus::Error(_)));
}

#[test]
fn helix_and_spline_geometry() {
    use crate::curve::{spline_points, Helix};
    let helix = Helix { origin: [1.0, 2.0, 3.0], axis: [0.0, 0.0, 1.0], x_dir: [1.0, 0.0, 0.0], radius: 10.0, end_radius: 20.0, pitch: 4.0, turns: 2.0, left_hand: false };
    let near = |a: [f64; 3], b: [f64; 3]| fission_kernel::dist(a, b) < 1e-9;
    assert!(near(helix.point(0.0), [11.0, 2.0, 3.0]));
    // A quarter turn on: toward +Y, an eighth of the way out and up.
    assert!(near(helix.point(0.25), [1.0, 2.0 + 11.25, 4.0]), "{:?}", helix.point(0.25));
    assert!(near(helix.point(2.0), [21.0, 2.0, 11.0]));
    let left = Helix { left_hand: true, ..helix };
    assert!(near(left.point(0.25), [1.0, 2.0 - 11.25, 4.0]));

    // A spline goes through its points, and stays close to a circle it samples.
    let ring: Vec<[f64; 3]> = (0..12).map(|i| {
        let a = std::f64::consts::TAU * i as f64 / 12.0;
        [10.0 * a.cos(), 10.0 * a.sin(), 0.0]
    }).collect();
    let fine = spline_points(&ring, true, 8).unwrap();
    assert_eq!(fine.len(), 12 * 8 + 1);
    assert!(near(fine[8], ring[1]) && near(fine[0], fine[96]));
    let worst = fine.iter().map(|p| (p[0].hypot(p[1]) - 10.0).abs()).fold(0.0, f64::max);
    assert!(worst < 3e-3, "{worst}");
    let open = spline_points(&[[0.0; 3], [1.0, 1.0, 0.0], [2.0, 0.0, 0.0]], false, 4).unwrap();
    assert!(near(open[4], [1.0, 1.0, 0.0]) && near(open[8], [2.0, 0.0, 0.0]));
    assert!(spline_points(&[[0.0; 3]], false, 4).is_err());

    // A path's samples measure it: a half circle of radius 5.
    let path = curve::Path { segs: vec![fission_kernel::Seg3::Arc { start: [5.0, 0.0, 0.0], mid: [0.0, 5.0, 0.0], end: [-5.0, 0.0, 0.0] }], about: None, center: [0.0; 3] };
    let samples = path.samples();
    assert!((samples.length() - std::f64::consts::PI * 5.0).abs() < 1e-3, "{}", samples.length());
    let (mid, tangent) = samples.at(samples.length() / 2.0);
    assert!(fission_kernel::dist(mid, [0.0, 5.0, 0.0]) < 1e-3 && fission_kernel::dist(tangent, [-1.0, 0.0, 0.0]) < 1e-3, "{mid:?} {tangent:?}");
}

fn count_param(name: &str, expression: &str) -> Parameter {
    Parameter { quantity: crate::Quantity::Count, ..param(name, expression) }
}

#[test]
fn parameters_drive_pattern_counts() {
    let mut doc = two_boxes();
    doc.parameters = vec![count_param("strands", "24"), param("pitch", "6 mm")];
    let ring = doc.push(FeatureKind::Pattern { bodies: vec![], pattern: PatternKind::Circular { axis: Axis::Z, count: 2, degrees: 360.0 }, join: false });
    let grid = doc.push(FeatureKind::Pattern {
        bodies: vec![],
        pattern: PatternKind::Rectangular { dir: Axis::X, count: 2, spacing: 1.0, second: Some((Axis::Y, 2, 1.0)) },
        join: false,
    });
    doc.set_value(ring, "count", "strands * 2").unwrap();
    doc.set_value(grid, "count", "strands / 8").unwrap();
    doc.set_value(grid, "count2", "4").unwrap();
    doc.set_value(grid, "spacing", "pitch").unwrap();
    let counts = |doc: &Document| match (&doc.features[ring].kind, &doc.features[grid].kind) {
        (
            FeatureKind::Pattern { pattern: PatternKind::Circular { count, .. }, .. },
            FeatureKind::Pattern { pattern: PatternKind::Rectangular { count: a, second: Some((_, b, _)), spacing, .. }, .. },
        ) => (*count, *a, *b, *spacing),
        _ => unreachable!(),
    };
    assert_eq!(counts(&doc), (48, 3, 4, 6.0));
    assert_eq!(doc.features[grid].exprs.len(), 2, "a plain number isn't kept as an expression");
    // The copies follow: 47 round the ring.
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[regen.bodies.len() - 2].solid.matches("R").count(), 47);

    // Change the parameter and everything follows; a count rounds to a whole number.
    doc.parameters[0].expression = "30".into();
    assert!(doc.apply_expressions().is_empty());
    assert_eq!(counts(&doc), (60, 4, 4, 6.0));
    // A count can't go negative, and unknown values are refused.
    assert!(doc.set_value(ring, "count", "strands - 40").is_err());
    assert!(doc.set_value(ring, "width", "3").is_err());
    doc.parameters[0].expression = "-30".into();
    assert_eq!(doc.apply_expressions().len(), 2, "both patterns report the bad count");

    // Typing still goes to a pattern's spacing or angle.
    assert_eq!(doc.features[ring].kind.primary_value().unwrap().0, "degrees");
    assert_eq!(doc.features[grid].kind.primary_value().unwrap().0, "spacing");
}

#[test]
fn parameters_drive_placements_and_drawn_profiles() {
    let mut doc = Document { parameters: vec![param("r", "30 mm"), param("z", "12 mm")], ..Default::default() };
    let ball = doc.push(FeatureKind::Sphere { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], diameter: 2.0, operation: Operation::NewBody });
    let post = doc.push(FeatureKind::Extrude {
        sketch: Sketch::Circle { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], radius: 1.0 },
        distance: 5.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    let point = doc.push(FeatureKind::Point { pos: [0.0; 3] });
    doc.set_value(ball, "center_x", "r * cos(60)").unwrap();
    doc.set_value(ball, "center_y", "r * sin(60)").unwrap();
    doc.set_value(ball, "offset", "z").unwrap();
    doc.set_value(post, "profile_radius", "r / 10").unwrap();
    doc.set_value(post, "profile_offset", "z * 2").unwrap();
    doc.set_value(point, "z", "z + 1").unwrap();
    let FeatureKind::Sphere { center, offset, .. } = doc.features[ball].kind else { unreachable!() };
    assert!((center[0] - 15.0).abs() < 1e-9 && (center[1] - 30.0 * 0.75f64.sqrt()).abs() < 1e-9 && offset == 12.0);
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid, "extrude(5@24)");
    assert_eq!(doc.construction_points(), vec![(point, [0.0, 0.0, 13.0])]);
    // What a dialog lists: each value with the expression it follows.
    let listed = doc.driven_values(post);
    let radius = listed.iter().find(|d| d.key == "profile_radius").unwrap();
    assert_eq!((radius.value, radius.expr.as_deref()), (3.0, Some("r / 10")));
    assert!(listed.iter().any(|d| d.key == "distance" && d.expr.is_none()));
}

#[test]
fn parameters_drive_loft_sections() {
    // Two circles, each with a diameter dimension and its center placed by
    // a distance from the origin; the upper sketch's height is a value too.
    let circle = |d: f64, x: f64| {
        let mut sk = sketch2d::Sketch::default();
        let origin = sk.add_point([0.0, 0.0]);
        sk.constraints.push(sketch2d::Constraint::Fixed(origin));
        let c = sk.add_circle([x, 0.0], d / 2.0);
        let sketch2d::Curve::Circle { center, .. } = sk.curves[c] else { unreachable!() };
        sk.constraints.push(sketch2d::Constraint::Radius(c, d / 2.0));
        sk.constraints.push(sketch2d::Constraint::HorizontalDistance(origin, center, x));
        sk.constraints.push(sketch2d::Constraint::VerticalDistance(origin, center, 0.0));
        sk
    };
    let mut doc = Document { parameters: vec![param("wrist", "60 mm"), param("elbow", "95 mm"), param("length", "250 mm")], ..Default::default() };
    let a = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: circle(10.0, 0.0) });
    let b = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 20.0, sketch: circle(10.0, 0.0) });
    let loft = doc.push(FeatureKind::Loft {
        sections: vec![Section { sketch: a, point: [0.0, 0.0] }, Section { sketch: b, point: [0.0, 0.0] }],
        operation: Operation::NewBody,
    });
    // The sections' dimensions, as the loft's dialog lists them.
    let dims = doc.driven_values(b);
    let diameter = dims.iter().find(|d| d.label.starts_with("Diameter")).unwrap().key.clone();
    let across = dims.iter().find(|d| d.label.starts_with("Horizontal distance")).unwrap().key.clone();
    assert_eq!(dims.iter().find(|d| d.key == diameter).unwrap().value, 10.0, "shown as a diameter");
    doc.set_value(a, &diameter, "wrist").unwrap();
    doc.set_value(b, &diameter, "elbow").unwrap();
    doc.set_value(b, "offset", "length").unwrap();
    // Slide the upper section well off the point it was picked at.
    doc.set_value(b, &across, "elbow * 2").unwrap();

    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[loft], FeatureStatus::Ok, "the lone region is still the section");
    assert_eq!(regen.bodies[0].solid, "loft(0,250)");
    let radius = |sk: usize| match &regen.sketches[sk].as_ref().unwrap().regions[0].outer.segments[0] {
        sketch2d::Segment::Circle { center, radius } => (center[0], *radius),
        other => panic!("{other:?}"),
    };
    let ((ax, ar), (bx, br)) = (radius(a), radius(b));
    assert!((ar - 30.0).abs() < 1e-6 && (br - 47.5).abs() < 1e-6 && ax.abs() < 1e-6 && (bx - 190.0).abs() < 1e-6, "{ar} {br} {ax} {bx}");

    // The parameters now drive the loft.
    doc.parameters[1].expression = "120 mm".into();
    doc.parameters[2].expression = "300 mm".into();
    assert!(doc.apply_expressions().is_empty());
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.bodies[0].solid, "loft(0,300)");
    let sketch2d::Segment::Circle { radius: r, .. } = regen.sketches[b].as_ref().unwrap().regions[0].outer.segments[0] else { unreachable!() };
    assert!((r - 60.0).abs() < 1e-6, "{r}");
    // A dimension can't be set to nothing.
    assert!(doc.set_value(b, &diameter, "0").is_err());
}

#[test]
fn path_placements_are_evenly_spaced_and_turn_with_the_path() {
    use fission_kernel::Seg3;
    let line = curve::Path { segs: vec![Seg3::Line([0.0; 3], [40.0, 0.0, 0.0])], about: None, center: [0.0; 3] };
    // Five along the whole path: the first stays, the last reaches the end.
    let along = line.placements(5, 0.0, true).unwrap();
    assert_eq!(along.len(), 4);
    for (k, r) in along.iter().enumerate() {
        assert!(fission_kernel::dist(r.by, [10.0 * (k + 1) as f64, 0.0, 0.0]) < 1e-9 && r.degrees.abs() < 1e-9, "{r:?}");
    }
    // Over part of it.
    let part = line.placements(3, 10.0, false).unwrap();
    assert!(fission_kernel::dist(part[1].by, [10.0, 0.0, 0.0]) < 1e-9);
    assert!(line.placements(1, 0.0, false).is_err(), "needs two instances");
    assert!(line.placements(3, 41.0, false).unwrap_err().contains("40.000 mm long"));
    assert!(line.placements(3, -1.0, false).is_err());

    // Round a quarter circle the copies turn with it: the last by 90 degrees
    // about +Z, each one about its own starting point.
    let s = 0.5f64.sqrt() * 10.0;
    let arc = curve::Path { segs: vec![Seg3::Arc { start: [10.0, 0.0, 0.0], mid: [s, s, 0.0], end: [0.0, 10.0, 0.0] }], about: None, center: [0.0; 3] };
    let turned = arc.placements(3, 0.0, true).unwrap();
    let last = turned[1];
    assert!(fission_kernel::dist(last.by, [-10.0, 10.0, 0.0]) < 1e-3, "{last:?}");
    assert!((last.degrees * last.dir[2] - 90.0).abs() < 0.05 && last.origin == [10.0, 0.0, 0.0], "{last:?}");
    assert!((turned[0].degrees * turned[0].dir[2] - 45.0).abs() < 0.05);
    // A point carried along lands on the path, turned: one 1 mm outside the
    // start ends 1 mm outside the end.
    assert!(fission_kernel::dist(last.point([11.0, 0.0, 0.0]), [0.0, 11.0, 0.0]) < 2e-3);
    // Without orient they only shift.
    assert!(arc.placements(3, 0.0, false).unwrap().iter().all(|r| r.degrees == 0.0));

    // Once round a closed path doesn't double the first.
    let ring: Vec<[f64; 3]> = (0..=12).map(|i| {
        let a = std::f64::consts::TAU * (i % 12) as f64 / 12.0;
        [10.0 * a.cos(), 10.0 * a.sin(), 0.0]
    }).collect();
    let ring = curve::Path { segs: vec![Seg3::Spline(ring)], about: None, center: [0.0; 3] };
    let round = ring.placements(4, 0.0, false).unwrap();
    assert_eq!(round.len(), 3);
    assert!(fission_kernel::dist(round[1].by, [-20.0, 0.0, 0.0]) < 0.02, "{:?}", round[1]);

    // Round a helix the copies turn about its axis only, by as far as it has wound.
    let FeatureKind::Curve { curve } = helix_curve(None) else { unreachable!() };
    let wound = curve.path().unwrap().placements(5, 0.0, true).unwrap();
    for (k, r) in wound.iter().enumerate() {
        // Two turns in four steps: half a turn each, 2.5 mm up.
        assert!((r.degrees - 180.0 * (k + 1) as f64).abs() < 0.5 && r.dir == [0.0, 0.0, 1.0], "{r:?}");
        assert!((r.by[2] - 2.5 * (k + 1) as f64).abs() < 1e-3, "{r:?}");
    }
}

#[test]
fn pattern_follows_a_path() {
    let mut doc = Document::default();
    let helix = doc.push(helix_curve(None));
    let ball = doc.push(FeatureKind::Sphere { plane: OriginPlane::XY, offset: 0.0, center: [10.0, 0.0], diameter: 2.0, operation: Operation::NewBody });
    let along = |path3d, count, distance, orient| FeatureKind::Pattern {
        bodies: vec![ball],
        pattern: PatternKind::Path { path: None, path3d, count, distance, orient },
        join: false,
    };
    let pattern = doc.push(along(Some(Path3d::Curve(helix)), 5, 0.0, false));
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[pattern], FeatureStatus::Ok);
    // Four copies in one new body, each only shifted.
    let copies = &regen.bodies[1].solid;
    assert_eq!((copies.matches("T[").count(), copies.matches("R").count()), (4, 0), "{copies}");
    // Turning with the path: each is rotated, then shifted.
    doc.features[pattern].kind = along(Some(Path3d::Curve(helix)), 5, 0.0, true);
    let copies = doc.regenerate(&Fake).bodies[1].solid.clone();
    assert_eq!((copies.matches("T[").count(), copies.matches("(R").count()), (4, 4), "{copies}");

    // The count and the distance are values an expression can drive.
    doc.parameters = vec![count_param("dots", "9"), param("run", "30 mm")];
    doc.set_value(pattern, "count", "dots").unwrap();
    doc.set_value(pattern, "distance", "run").unwrap();
    assert_eq!(doc.regenerate(&Fake).bodies[1].solid.matches("T[").count(), 8);
    assert_eq!(doc.features[pattern].kind.primary_value().unwrap().0, "distance");

    // Problems are reported on the feature.
    let fails = |doc: &mut Document, kind| {
        doc.features[pattern].kind = kind;
        doc.features[pattern].exprs.clear();
        match &doc.regenerate(&Fake).status[pattern] {
            FeatureStatus::Error(e) => e.clone(),
            other => panic!("{other:?}"),
        }
    };
    assert!(fails(&mut doc, along(None, 5, 0.0, false)).contains("pick a path"));
    assert!(fails(&mut doc, along(Some(Path3d::Curve(helix)), 1, 0.0, false)).contains("at least 2"));
    assert!(fails(&mut doc, along(Some(Path3d::Curve(helix)), 3, 1e4, false)).contains("mm long"));

    // A sketch chain works as a path too, and references follow reorders.
    let mut sk = sketch2d::Sketch::default();
    sk.add_line([0.0, 0.0], [30.0, 0.0]);
    let path = doc.push(FeatureKind::Sketch { plane: OriginPlane::XY, offset: 0.0, sketch: sk });
    doc.features[pattern].kind = FeatureKind::Pattern {
        bodies: vec![ball],
        pattern: PatternKind::Path { path: Some(PathRef { sketch: path, curve: 0 }), path3d: None, count: 4, distance: 0.0, orient: false },
        join: true,
    };
    doc.reorder(path, 0);
    let (pattern, ball) = (pattern + 1, ball + 1);
    let regen = doc.regenerate(&Fake);
    assert_eq!(regen.status[pattern], FeatureStatus::Ok, "{:?}", doc.features[pattern].kind);
    assert!(matches!(&doc.features[pattern].kind, FeatureKind::Pattern { bodies, pattern: PatternKind::Path { path: Some(PathRef { sketch: 0, .. }), .. }, .. } if bodies == &[ball]));
    assert_eq!(regen.bodies.len(), 1, "joined into the ball");
    assert!(regen.bodies[0].solid.contains("T[30.0, 0.0, 0.0]"), "{}", regen.bodies[0].solid);
}

/// A design with two bodies, one named by its feature and one by `body_name`.
fn scene_doc(root: Node) -> Document {
    let mut doc = Document::default();
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Rect { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], size: [10.0, 10.0] },
        distance: 4.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    doc.push(FeatureKind::Extrude {
        sketch: Sketch::Circle { plane: OriginPlane::XY, offset: 0.0, center: [0.0, 0.0], radius: 1.0 },
        distance: 9.0,
        symmetric: false,
        operation: Operation::NewBody,
    });
    doc.features[0].name = "Plate".into();
    doc.features[1].body_name = Some("Bore".into());
    doc.scene = Some(Scene { root, ..Scene::default() });
    doc
}

#[test]
fn a_scene_names_bodies_and_carries_blends() {
    let ball = |blend| Node::Field { shape: scene::Shape::Sphere { center: [Num::ZERO; 3], radius: 3.0.into() }, blend: Num::Value(blend) };
    let root = Node::Cut {
        from: Box::new(Node::Union { nodes: vec![Node::Body("Plate".into()), ball(2.0), ball(0.0)], blend: 0.5.into() }),
        tools: vec![Node::Body("Bore".into())],
        blend: Num::ZERO,
    };
    let doc = scene_doc(root.clone());
    // The file format carries it.
    let back = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    assert_eq!(back.scene, doc.scene);
    let regen = doc.regenerate(&Fake);
    let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
    let Tree::Combine { op: BooleanOp::Subtract, nodes } = &tree else { panic!("{tree:?}") };
    assert!(matches!(&nodes[1], (Tree::Solid(s), r) if s == "extrude(9@0)" && *r == 0.0));
    let Tree::Combine { op: BooleanOp::Union, nodes: joined } = &nodes[0].0 else { panic!() };
    // The plate by its feature's name; each node meets the rest with the
    // larger of the group's blend and its own.
    assert!(matches!(&joined[0].0, Tree::Solid(s) if s == "extrude(4@0)"));
    assert_eq!(joined.iter().map(|n| n.1).collect::<Vec<_>>(), [0.5, 2.0, 0.5]);
    assert_eq!(doc.scene.as_ref().unwrap().bodies(), ["Plate", "Bore"]);
}

#[test]
fn a_scene_explains_what_it_cannot_build() {
    let doc = scene_doc(Node::Union { nodes: vec![Node::Body("Plate".into()), Node::Body("Lid".into())], blend: Num::ZERO });
    let regen = doc.regenerate(&Fake);
    let e = doc.scene_tree(&regen.bodies).unwrap().unwrap_err();
    assert!(e.contains("\"Lid\"") && e.contains("Body1") && e.contains("Bore"), "{e}");
    let doc = scene_doc(Node::Field { shape: scene::Shape::Sphere { center: [Num::ZERO; 3], radius: (-1.0).into() }, blend: Num::ZERO });
    assert!(doc.scene_tree(&regen.bodies).unwrap().is_err());
    let doc = scene_doc(Node::Intersect { nodes: vec![], blend: Num::ZERO });
    assert!(doc.scene_tree(&regen.bodies).unwrap().unwrap_err().contains("Intersect: there is nothing in it"));
    // No scene, no tree; old files load without one.
    assert!(Document::default().scene_tree::<String>(&[]).is_none());
}

#[test]
fn scene_values_follow_parameters() {
    let sphere = |x: Num, r: Num| Node::Field { shape: scene::Shape::Sphere { center: [x, Num::ZERO, Num::ZERO], radius: r }, blend: "fillet / 2".into() };
    let mut doc = scene_doc(Node::Shell {
        node: Box::new(Node::Union { nodes: vec![sphere(Num::ZERO, "wrist / 2".into()), sphere("wrist + 1 in".into(), 4.0.into())], blend: Num::ZERO }),
        thickness: "wall".into(),
    });
    doc.scene.as_mut().unwrap().cell = "wall / 4".into();
    doc.parameters = vec![param("wrist", "60 mm"), param("wall", "2"), param("fillet", "wall * 3")];
    // Through the file and back, then built.
    let doc = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    let build = |doc: &Document| doc.scene_tree::<String>(&[]).unwrap().unwrap();
    let Tree::Shell { node, thickness } = build(&doc) else { panic!() };
    assert_eq!((thickness, doc.scene_cell()), (2.0, Some(Ok(0.5))));
    let Tree::Combine { nodes, .. } = *node else { panic!() };
    use fission_kernel::Shape::Sphere;
    assert!(matches!(nodes[0], (Tree::Shape(Sphere { radius: 30.0, .. }), 3.0)), "{nodes:?}");
    assert!(matches!(nodes[1], (Tree::Shape(Sphere { center: [85.4, 0.0, 0.0], radius: 4.0 }), 3.0)), "{nodes:?}");
    // It follows the parameter.
    let mut wider = doc.clone();
    wider.parameters[0].expression = "70".into();
    let Tree::Shell { node, .. } = build(&wider) else { panic!() };
    let Tree::Combine { nodes, .. } = *node else { panic!() };
    assert!(matches!(nodes[0].0, Tree::Shape(Sphere { radius: 35.0, .. })), "{nodes:?}");
}

#[test]
fn a_bad_scene_expression_names_its_node_and_value() {
    let bad = |edit: fn(&mut Document)| {
        let text = r#"(name: "T", features: [], marker: 0, parameters: [(name: "wrist", expression: "60")], scene: Some((
            cell: 1,
            root: Cut(from: Union(nodes: [
                Field(shape: Sphere(center: (0, 0, 0), radius: "wrist / 2")),
                Field(shape: Box(center: (0, "wrist", 0), size: (10, 10, 10.5)), blend: "wrist / 20"),
            ]), tools: [Shell(node: Field(shape: Sphere(center: (0, 0, 0), radius: 5)), thickness: 1)]),
        )))"#;
        let mut doc = Document::from_ron(text).unwrap();
        assert!(doc.scene_tree::<String>(&[]).unwrap().is_ok());
        edit(&mut doc);
        doc.scene_tree::<String>(&[]).unwrap().unwrap_err()
    };
    fn swap(doc: &mut Document, from: &str, to: &str) {
        let text = doc.to_ron().unwrap();
        assert!(text.contains(from), "{from} in {text}");
        // The last one: a parameter's own name comes earlier.
        let at = text.rfind(from).unwrap();
        *doc = Document::from_ron(&format!("{}{to}{}", &text[..at], &text[at + from.len()..])).unwrap();
    }
    let e = bad(|d| swap(d, "\"wrist / 2\"", "\"wrst / 2\""));
    assert_eq!(e, "scene: Cut > from: Union > node 1: Field Sphere: radius \"wrst / 2\": no parameter named 'wrst'");
    let e = bad(|d| swap(d, ", \"wrist\"", ", \"wrist *\""));
    assert!(e.starts_with("scene: Cut > from: Union > node 2: Field Box: center y \"wrist *\": "), "{e}");
    let e = bad(|d| swap(d, "\"wrist / 20\"", "\"-wrist\""));
    assert!(e.contains("node 2: Field Box: a blend radius can't be negative (-60)"), "{e}");
    let e = bad(|d| swap(d, "thickness: 1.0", "thickness: \"wrist - 60\""));
    assert!(e.starts_with("scene: Cut > tool 1: Shell: thickness must be more than zero"), "{e}");
    // Parameters that go round in circles are only the scene's problem where it uses them.
    let e = bad(|d| d.parameters[0].expression = "wrist + 1".into());
    assert!(e.contains("radius \"wrist / 2\"") && e.contains("refer to each other"), "{e}");
}

#[test]
fn a_scene_moves_patterns_grows_and_swells() {
    let text = r#"(name: "T", marker: 3, parameters: [(name: "n", expression: "4", quantity: Count), (name: "gap", expression: "1.5")],
        features: [
            (name: "Board", kind: Extrude(sketch: Rect(plane: XY, offset: 0, center: (0, 0), size: (10, 10)), distance: 4, symmetric: false, operation: NewBody)),
            (name: "Bore", kind: Extrude(sketch: Circle(plane: XY, offset: 0, center: (0, 0), radius: 1), distance: 9, symmetric: false, operation: NewBody)),
            (name: "Outline", kind: Sketch(plane: XY, offset: 5, sketch: (points: [(0, 0), (4, 0), (4, 3)], curves: [Line(a: 0, b: 1), Line(a: 1, b: 2), Line(a: 2, b: 0)], constraints: []))),
        ],
        scene: Some((cell: 1, root: Cut(
            from: Union(blend: 1, nodes: [
                Pattern(copies: Circular(count: "n"), blend: 2, node: Field(blend: 3, shape: Tube(points: [(9, 0, 0), (9, 0, 5)], radius: 2, end_radius: 1))),
                Pattern(copies: Mirror(normal: (1, 0, 0)), node: Field(shape: Ellipsoid(center: (5, 0, 0), radii: (3, 2, 1)))),
                Move(by: (0, 0, "gap"), node: Field(shape: Extrude(profile: Sketch(name: "Outline"), distance: 2, symmetric: true))),
                Swell(near: Face(body: "Board", normal: (0, 0, 1)), by: 1, reach: 5, node: Field(shape: Revolve(profile: Rect(center: (5, 0), size: (2, 2)), axis: (0, 1, 0)))),
            ]),
            tools: [Body("Bore"), Grow(node: Body("Board"), by: "gap", blend: 0.5)],
        ))))"#;
    let doc = Document::from_ron(text).unwrap();
    let doc = Document::from_ron(&doc.to_ron().unwrap()).unwrap();
    let regen = doc.regenerate(&Fake);
    let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
    let Tree::Combine { nodes, .. } = tree else { panic!() };
    // The board is only measured, so it stays a body of its own.
    let root = doc.scene.as_ref().unwrap();
    assert_eq!(root.bodies(), ["Bore"]);
    assert_eq!(root.all_bodies(), ["Board", "Bore"]);
    let (Tree::Grow { node, by }, blend) = &nodes[2] else { panic!() };
    assert!(matches!(&**node, Tree::Solid(s) if s == "extrude(4@0)") && *by == 1.5 && *blend == 0.5);
    let Tree::Combine { nodes, .. } = &nodes[0].0 else { panic!() };
    // The pattern meets the rest with its node's own blend, 3.
    assert_eq!(nodes.iter().map(|n| n.1).collect::<Vec<_>>(), [3.0, 1.0, 1.0, 1.0]);
    let Tree::Combine { nodes: copies, .. } = &nodes[0].0 else { panic!() };
    assert_eq!(copies.iter().map(|n| n.1).collect::<Vec<_>>(), [2.0; 4]);
    let Tree::Moved { by, .. } = &copies[1].0 else { panic!() };
    assert!(fission_kernel::dist(by.apply([9.0, 0.0, 0.0]), [0.0, 9.0, 0.0]) < 1e-12);
    let Tree::Combine { nodes: halves, .. } = &nodes[1].0 else { panic!() };
    let Tree::Moved { by, .. } = &halves[1].0 else { panic!() };
    assert_eq!(by.apply([5.0, 1.0, 0.0]), [-5.0, 1.0, 0.0]);
    // Half the extrusion each side of the sketch's plane, then moved.
    let Tree::Moved { node, by } = &nodes[2].0 else { panic!() };
    let Tree::Shape(fission_kernel::Shape::Extrude { profile, .. }) = &**node else { panic!() };
    assert_eq!((profile.plane().origin, by.shift), ([0.0, 0.0, 4.0], [0.0, 0.0, 1.5]));

    let fails = |from: &str, to: &str| {
        assert!(text.contains(from));
        let doc = Document::from_ron(&text.replace(from, to)).unwrap();
        doc.scene_tree(&doc.regenerate(&Fake).bodies).unwrap().unwrap_err()
    };
    assert!(fails("name: \"Outline\")", "name: \"Outlnie\")").contains("no sketch \"Outlnie\" (sketches: Outline)"));
    assert!(fails("expression: \"4\"", "expression: \"4.5\"").contains("Pattern: count must be a whole number from 1 to 1000, not 4.5"));
    assert!(fails("body: \"Board\"", "body: \"Bord\"").contains("Swell: near: it names a body \"Bord\""));
    assert!(fails("normal: (1, 0, 0)", "normal: (0, 0, 0)").contains("Pattern: normal has no direction"));
    assert!(fails("reach: 5", "reach: 0").contains("reach must be more than zero"));
    assert!(fails("radius: 2, end_radius: 1", "radii: [2, 1, 1]").contains("goes through 2 points but has 3 radii"));
}

#[test]
fn a_scene_can_define_nodes_and_print_several_pieces() {
    let text = |define: &str, rest: &str| format!(r#"(name: "T", features: [], marker: 0, parameters: [(name: "split", expression: "4")], scene: Some((define: [{define}], {rest})))"#);
    let box_ = r#"(name: "Skin", node: Field(shape: Box(center: (0, 0, 5), size: (20, 10, 10))))"#;
    let half = |up: &str| format!(r#"Cut(from: Shell(node: Use("Skin"), thickness: 2), tools: [
        Place(node: Exact(Extrude(profile: Rect(center: (0, 0), size: (99, 99)), distance: 99)), on: Box(of: Use("Skin"), side: (0, 0, "{up}")), at: (0, 0, "split * 1"), z: (0, 0, "{up} * -1"))])"#);
    let doc = Document::from_ron(&text(box_, &format!(r#"pieces: [(name: "Base", node: {}), (name: "Lid", node: {}, up: Some((0, 0, -1)), color: Some((1, 0, 0)))]"#, half("-1"), half("1")))).unwrap();
    let pieces = doc.scene_pieces::<String>(&[]).unwrap().unwrap();
    assert_eq!(pieces.iter().map(|p| (p.name.as_str(), p.up)).collect::<Vec<_>>(), [("Base", None), ("Lid", Some([0.0, 0.0, -1.0]))]);
    let Tree::Combine { nodes, .. } = &pieces[0].tree else { panic!() };
    let Tree::Beside { side, frame, .. } = &nodes[1].0 else { panic!("{:?}", nodes[1].0) };
    assert_eq!((side[2], frame.shift[2], frame.turn[2][2]), (-1.0, 4.0, 1.0));
    // It survives saving, and one that isn't several pieces says so.
    assert_eq!(Document::from_ron(&doc.to_ron().unwrap()).unwrap().scene, doc.scene);
    assert!(doc.scene_tree::<String>(&[]).unwrap().unwrap_err().contains("2 pieces"));
    let scene = doc.scene.as_ref().unwrap();
    assert_eq!((scene.piece_names(), scene.look(1).0, scene.look(0).0), (vec!["Base", "Lid"], Some([1.0, 0.0, 0.0]), None));

    let error = |define: &str, rest: &str| Document::from_ron(&text(define, rest)).unwrap().scene_pieces::<String>(&[]).unwrap().map(|_| ()).unwrap_err();
    assert_eq!(error(box_, r#"root: Use("Skim")"#), "scene: Use \"Skim\" > the scene doesn't define \"Skim\" (it defines: Skin)");
    assert!(error(r#"(name: "A", node: Grow(node: Use("B"), by: 1)), (name: "B", node: Use("A"))"#, r#"root: Use("A")"#).contains("\"A\" is made from itself"));
    assert!(error(box_, r#"root: Use("Skin"), pieces: [(name: "A", node: Use("Skin"))]"#).contains("both a root and pieces"));
    assert!(error(box_, r#"pieces: [(name: "A", node: Use("Skin")), (name: "A", node: Use("Skin"))]"#).contains("piece 2 needs a name of its own"));
    assert!(error("", "root: Exact(Sphere(center: (0, 0, 0), radius: 1))").contains("Exact Sphere: only a Box"));
    assert!(error("", "root: Exact(Box(center: (0, 0, 0), size: (3, 3, 3), round: 1))").contains("Exact Box: only a Box"));
}

#[test]
fn columns_only_measure_what_they_go_round() {
    let text = r#"(name: "T", features: [], marker: 0, scene: Some((
        define: [(name: "Things", node: Union(nodes: [Body("Board"), Body("Cell")]))],
        root: Cut(
            from: Column(node: Use("Things"), from: Bottom(-2), to: TopOf(Body("Lamp"), 1), through: Some(At(9)), grow: 2, outline: Box, round: 3),
            tools: [Body("Bore"), Place(node: Exact(Extrude(profile: Hexagon(center: (0, 0), across: 5), distance: 3)), on: Part("Board"), at: (1, 2, 3))],
        ))))"#;
    let doc = Document::from_ron(text).unwrap();
    let scene = doc.scene.as_ref().unwrap();
    assert_eq!(scene.bodies(), ["Bore"]);
    assert_eq!(scene.all_bodies(), ["Board", "Cell", "Lamp", "Bore"]);
    assert_eq!(Document::from_ron(&doc.to_ron().unwrap()).unwrap().scene, doc.scene);
    let bodies: Vec<Body<String>> = ["Board", "Cell", "Lamp", "Bore"].iter().enumerate().map(|(i, n)| Body { solid: n.to_string(), created_by: i, name: n.to_string(), part: None }).collect();
    let e = doc.scene_tree(&bodies).unwrap().unwrap_err();
    assert_eq!(e, "scene: Cut > tool 2: Place: \"Board\" isn't a library part, so it has no coordinates of its own");
}
