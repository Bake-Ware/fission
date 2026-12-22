//! The example designs in `docs/examples`, replayed through the timeline with
//! field bodies standing in for the B-rep kernel too, and measured.

use std::collections::HashMap;

use fission_field::{Fields, Hybrid};
use fission_kernel::{Kernel, Mesh};
use fission_model::{Body, Document, FeatureStatus};

type Solid = fission_field::Solid<fission_field::FieldSolid>;

/// Replay an example; every feature must build, into one field body.
fn replay(name: &str) -> (Hybrid<Fields>, Body<Solid>) {
    let path = format!("{}/../../docs/examples/{name}.fission", env!("CARGO_MANIFEST_DIR"));
    let doc = Document::from_ron(&std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"))).unwrap();
    let kernel = Hybrid(Fields);
    let mut regen = doc.regenerate(&kernel);
    for (feature, status) in doc.features.iter().zip(&regen.status) {
        assert_eq!(*status, FeatureStatus::Ok, "{name}: {}", feature.name);
    }
    assert_eq!(regen.bodies.len(), 1, "{name}");
    let body = regen.bodies.remove(0);
    assert!(body.solid.is_field(), "{name}");
    (kernel, body)
}

/// Every edge shared by exactly two triangles, facing opposite ways.
fn assert_closed(mesh: &Mesh) {
    let key = |i: u32| mesh.positions[i as usize].map(f32::to_bits);
    let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
    for t in mesh.indices.chunks_exact(3) {
        for i in 0..3 {
            let (a, b) = (key(t[i]), key(t[(i + 1) % 3]));
            if a < b {
                *edges.entry((a, b)).or_default() += 1;
            } else {
                *edges.entry((b, a)).or_default() -= 1;
            }
        }
    }
    assert_eq!(edges.values().filter(|&&n| n != 0).count(), 0, "open edges");
}

fn extent(mesh: &Mesh) -> ([f32; 3], [f32; 3]) {
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for p in &mesh.positions {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (lo, hi)
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} vs {b}");
}

#[test]
fn bracket_blends_its_post_and_keeps_its_holes_exact() {
    let (kernel, body) = replay("field-bracket");
    let field = body.solid.field().unwrap();
    // The 10 mm bore and a 4.4 mm mounting hole, on their walls.
    close(field.eval([5.0, 0.0, 15.0]), 0.0);
    close(field.eval([0.0, -5.0, 3.0]), 0.0);
    close(field.eval([24.0 + 2.2, 14.0, 3.0]), 0.0);
    close(field.eval([-24.0, -14.0 - 2.2, 3.0]), 0.0);
    // The blend is a 6 mm fillet: it leaves the post 6 up and the plate 6 out.
    close(field.eval([9.0, 0.0, 12.0]), 0.0);
    close(field.eval([15.0, 0.0, 6.0]), 0.0);
    assert!(field.eval([10.0, 0.0, 7.0]) < 0.0);
    let on_fillet = 15.0 - 6.0 * 0.5f64.sqrt();
    close(field.eval([on_fillet, 0.0, 12.0 - 6.0 * 0.5f64.sqrt()]), 0.0);

    let mesh = kernel.tessellate(&body.solid, 0.05).unwrap();
    assert_closed(&mesh);
    let (lo, hi) = extent(&mesh);
    for (got, want) in lo.iter().chain(&hi).zip([-30.0, -20.0, 0.0, 30.0, 20.0, 30.0]) {
        assert!((got - want).abs() < 1e-3, "{lo:?} {hi:?}");
    }
    // Plate sides and bottom, the blended top, the post's end, and five bores.
    assert_eq!(mesh.face_hints.len(), 12);
    // No faces to write to STEP, and a reason given.
    let refused = kernel.export_step(&[body.solid.clone()], std::path::Path::new("bracket.step")).unwrap_err();
    assert!(refused.to_string().contains(".stl"), "{refused}");
}

#[test]
fn enclosure_shells_a_rounded_field_and_cuts_a_square_opening() {
    let (kernel, body) = replay("field-enclosure");
    let field = body.solid.field().unwrap();
    // The wall is 1.6 thick on the straight side, and the floor too.
    close(field.eval([0.0, 12.0, 8.0]), 0.0);
    close(field.eval([0.0, 12.0 - 1.6, 8.0]), 0.0);
    close(field.eval([0.0, 12.0 - 0.8, 8.0]), -0.8);
    close(field.eval([0.0, 0.0, 1.6]), 0.0);
    // Open on top: the middle is empty right through the lid.
    assert!(field.eval([0.0, 0.0, 15.5]) > 0.0);
    // The connector opening is 12 x 6 about z = 9, clean through the -Y wall.
    assert!(field.eval([0.0, -11.2, 9.0]) > 0.0);
    close(field.eval([6.0, -11.2, 9.0]), 0.0);
    close(field.eval([0.0, -11.2, 12.0]), 0.0);
    assert!(field.eval([7.0, -11.2, 9.0]) < 0.0);
    // The far wall has no such opening.
    assert!(field.eval([0.0, 11.2, 9.0]) < 0.0);

    let mesh = kernel.tessellate(&body.solid, 0.05).unwrap();
    assert_closed(&mesh);
    let (lo, hi) = extent(&mesh);
    // Rounded all over, so the mesh is within its chord error of 64 x 24 x 16.
    for (got, want) in lo.iter().chain(&hi).zip([-32.0, -12.0, 0.0, 32.0, 12.0, 16.0]) {
        assert!((got - want).abs() < 0.01, "{lo:?} {hi:?}");
    }
}

#[test]
fn knob_bridges_a_gap_and_grooves_the_ball() {
    let (kernel, body) = replay("field-knob");
    let field = body.solid.field().unwrap();
    // The ball hangs 3 mm clear of the base; the blend fills the neck.
    assert!(field.eval([4.0, 0.0, 7.5]) < 0.0);
    // The 5 mm bore runs the whole height.
    for z in [1.0, 7.5, 20.0, 38.0] {
        close(field.eval([2.5, 0.0, z]), 0.0);
    }
    // The base's side and the top of the ball are untouched.
    close(field.eval([12.0, 0.0, 2.0]), 0.0);
    close(field.eval([0.0, 9.0, 24.0 + 12.0]), 0.0);
    // The groove is there, at the ball's widest.
    assert!(field.eval([14.0, 0.0, 24.0]) > 0.0);

    let mesh = kernel.tessellate(&body.solid, 0.05).unwrap();
    assert_closed(&mesh);
}
