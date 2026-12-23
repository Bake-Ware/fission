//! The scene, end to end on OpenCascade: the examples meshed, measured and
//! written the way `fission-app export` writes them.

use std::collections::HashMap;

use fission_field::meshbool::{is_closed, welded};
use fission_kernel::{Kernel, Mesh, SceneReport};
use fission_model::{Document, FeatureStatus};

use crate::app::{Geometry, EXPORT_TOLERANCE};

/// Where the example's four standoffs stand, and their bores' radius.
const POSTS: [[f64; 2]; 4] = [[-15.0, 40.0], [15.0, 40.0], [-15.0, 70.0], [15.0, 70.0]];
const BORE: f64 = 1.6;

fn example(name: &str) -> Document {
    let path = format!("{}/../../docs/examples/{name}.fission", env!("CARGO_MANIFEST_DIR"));
    Document::from_ron(&std::fs::read_to_string(&path).unwrap()).unwrap()
}

/// The gauntlet's scene, its field parts meshed with `cell` mm cells.
fn gauntlet(cell: f64) -> (Mesh, SceneReport) {
    let doc = example("claybox-gauntlet");
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    let regen = doc.regenerate(&kernel);
    for (feature, status) in doc.features.iter().zip(&regen.status) {
        assert_eq!(*status, FeatureStatus::Ok, "{}", feature.name);
    }
    let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
    kernel.mesh_scene(&tree, EXPORT_TOLERANCE, cell).unwrap()
}

/// Radius and angle about a bore's axis of each corner of the triangles
/// lining it: those near its axis, facing in toward it.
fn bore_wall(positions: &[[f64; 3]], triangles: &[[u32; 3]], [x, y]: [f64; 2]) -> Vec<(f64, f64)> {
    let mut corners = Vec::new();
    for t in triangles {
        let [a, b, c] = t.map(|i| positions[i as usize]);
        let (u, v): ([f64; 3], [f64; 3]) = (std::array::from_fn(|k| b[k] - a[k]), std::array::from_fn(|k| c[k] - a[k]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let mid: [f64; 3] = std::array::from_fn(|k| (a[k] + b[k] + c[k]) / 3.0);
        let out = [mid[0] - x, mid[1] - y];
        let (len, reach) = ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt(), out[0].hypot(out[1]));
        if reach < BORE + 0.2 && mid[2] > 30.0 && len > 0.0 && (n[0] * out[0] + n[1] * out[1]) / (len * reach) < -0.95 {
            corners.extend([a, b, c].map(|p| ((p[0] - x).hypot(p[1] - y), (p[1] - y).atan2(p[0] - x))));
        }
    }
    corners
}

#[test]
fn the_gauntlet_is_one_closed_piece_with_exact_bores() {
    // Coarse cells, to show the bores don't depend on them.
    let (mesh, report) = gauntlet(1.0);
    // The bores and the two strap slots were cut on the mesh; the arm's
    // keep-out stayed a field cut.
    assert_eq!(report.mesh_booleans, 3, "{report:?}");
    // Each slot runs through both side walls: four holes through.
    assert!(report.closed && report.pieces == 1 && report.genus == 4, "{report:?}");
    let (positions, triangles) = welded(&mesh);
    assert!(is_closed(&triangles));

    for post in POSTS {
        let wall = bore_wall(&positions, &triangles, post);
        assert!(wall.len() >= 100, "{post:?}: {} vertices", wall.len());
        // On the cylinder, to the export tolerance (vertices where the bore
        // meets the post's top lie on the tessellation's chords).
        let worst = wall.iter().map(|(r, _)| (r - BORE).abs()).fold(0.0, f64::max);
        assert!(worst <= EXPORT_TOLERANCE + 1e-4, "{post:?}: off the bore by {worst}");
        // And faceted finely enough to stay within it all round.
        let mut angles: Vec<f64> = wall.iter().map(|&(_, a)| a).collect();
        angles.sort_by(f64::total_cmp);
        let gap = angles.windows(2).map(|w| w[1] - w[0]).chain([angles[0] + std::f64::consts::TAU - angles[angles.len() - 1]]).fold(0.0, f64::max);
        let sag = BORE * (1.0 - (gap / 2.0).cos());
        assert!(sag <= EXPORT_TOLERANCE * 1.01, "{post:?}: facets {gap} rad apart sag {sag}");
    }
}

/// The deck example, its knobs at both ends and in between: always one closed
/// piece with nothing open but its four strap slots and four screw holes,
/// and the room round the board that was asked for.
#[test]
fn the_deck_is_one_closed_piece_at_every_setting() {
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    // wrist, wall, deck, clearance, rib
    let settings = [
        [62.0, 2.4, 8.0, 0.6, 2.4],
        [52.0, 1.6, 5.0, 0.5, 1.6],
        [78.0, 4.0, 16.0, 1.5, 3.6],
        [52.0, 4.0, 5.0, 1.5, 3.6],
        [78.0, 1.6, 16.0, 0.5, 1.6],
        // These two once came out with a hole in them.
        [71.0, 2.2, 6.5, 0.8, 3.0],
        [56.0, 3.4, 14.5, 1.2, 2.0],
    ];
    for set in settings {
        let mut doc = example("claybox-deck");
        for (name, value) in ["wrist", "wall", "deck", "clearance", "rib"].into_iter().zip(set) {
            let knob = doc.knob(name).unwrap();
            assert!(knob.min <= value && value <= knob.max, "{name}");
            doc.set_knob(name, &value.to_string()).unwrap();
        }
        doc.apply_expressions();
        let regen = doc.regenerate(&kernel);
        for (feature, status) in doc.features.iter().zip(&regen.status) {
            assert_eq!(*status, FeatureStatus::Ok, "{set:?}: {}", feature.name);
        }
        let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
        let (mesh, report) = kernel.mesh_scene(&tree, EXPORT_TOLERANCE, 0.8).unwrap();
        assert!(report.closed && report.pieces == 1 && report.genus == 8, "{set:?}: {report:?}");

        // Level with the board, how near its edge anything comes.
        let [wrist, wall, deck, clearance, _] = set;
        let under = wrist / 2.0 + 3.0 + wall + deck;
        let near = mesh.positions.iter().map(|p| p.map(|x| x as f64)).filter(|p| (under + 0.1..under + 1.6).contains(&p[2]));
        let least = near.map(|p| (p[0].abs() - 15.0).max(0.0).hypot(((p[1] - 55.0).abs() - 25.0).max(0.0))).fold(f64::INFINITY, f64::min);
        assert!((least - clearance).abs() < 0.03, "{set:?}: {least} round the board");
    }
}

#[test]
fn a_scene_exports_watertight_stl_and_3mf() {
    let (mesh, _) = gauntlet(1.5);
    let dir = std::env::temp_dir().join(format!("fission-scene-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();

    // STL: closed once corners at the same place are one.
    let stl = dir.join("g.stl");
    crate::app::write_meshes(&[("Gauntlet".into(), mesh.clone())], &stl).unwrap();
    let bytes = std::fs::read(&stl).unwrap();
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(count, mesh.triangle_count());
    let mut index: HashMap<[u32; 3], u32> = HashMap::new();
    let mut triangles = Vec::new();
    for t in 0..count {
        let at = 84 + 50 * t + 12;
        triangles.push(std::array::from_fn(|c| {
            let v: [u32; 3] = std::array::from_fn(|k| u32::from_le_bytes(bytes[at + 12 * c + 4 * k..][..4].try_into().unwrap()));
            let n = index.len() as u32;
            *index.entry(v).or_insert(n)
        }));
    }
    assert!(is_closed(&triangles));

    // 3MF: closed by its own indices.
    let three_mf = dir.join("g.3mf");
    crate::app::write_meshes(&[("Gauntlet".into(), mesh)], &three_mf).unwrap();
    let mut zip = zip::ZipArchive::new(std::fs::File::open(&three_mf).unwrap()).unwrap();
    let mut model = String::new();
    std::io::Read::read_to_string(&mut zip.by_name("3D/3dmodel.model").unwrap(), &mut model).unwrap();
    let attr = |line: &str, name: &str| -> u32 {
        let start = line.find(&format!("{name}=\"")).unwrap() + name.len() + 2;
        line[start..].split('"').next().unwrap().parse().unwrap()
    };
    let triangles: Vec<[u32; 3]> =
        model.lines().filter(|l| l.starts_with("<triangle ")).map(|l| [attr(l, "v1"), attr(l, "v2"), attr(l, "v3")]).collect();
    assert_eq!(triangles.len(), count);
    assert!(is_closed(&triangles));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn step_is_refused_for_a_scene() {
    let e = crate::app::write_meshes(&[("x".into(), Mesh::default())], std::path::Path::new("x.step")).unwrap_err();
    assert!(e.contains(".stl"), "{e}");
}

/// How long the example's scene takes to mesh, at its own cells and coarser:
/// `cargo test --release -p fission-app scene_timing -- --ignored --nocapture`
#[test]
#[ignore = "a measurement, not a check"]
fn scene_timing() {
    let name = std::env::var("SCENE").unwrap_or("claybox-gauntlet".into());
    let doc = example(&name);
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    let regen = doc.regenerate(&kernel);
    let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
    for (tolerance, cell) in [(crate::worker::DISPLAY_TOLERANCE, 0.5), (crate::worker::DISPLAY_TOLERANCE, 1.0), (0.1, 1.5), (0.1, 2.0)] {
        let mut times: Vec<f64> = Vec::new();
        let mut triangles = 0;
        for _ in 0..3 {
            let t = std::time::Instant::now();
            let how = fission_kernel::Meshing { tolerance, cell, coarser: 1.0, careful: false, stop: &|| false };
            let (mesh, _) = kernel.mesh_scene_with(&tree, how).unwrap();
            times.push(t.elapsed().as_secs_f64() * 1e3);
            triangles = mesh.triangle_count();
        }
        times.sort_by(f64::total_cmp);
        println!("{name}: {cell} mm cells, {triangles} triangles: median {:.0} ms (best {:.0})", times[1], times[0]);
    }
}

/// A design of just these features and this scene, its scene meshed as an
/// export would. `features` and `root` are RON.
fn built(features: &str, root: &str, cell: f64) -> Result<(Mesh, SceneReport), String> {
    let count = features.matches("(name:").count();
    let text = format!("(name: \"T\", marker: {count}, features: [{features}], scene: Some((cell: {cell}, root: {root})))");
    let doc = Document::from_ron(&text).map_err(|e| format!("{e} in {text}"))?;
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    let regen = doc.regenerate(&kernel);
    for (feature, status) in doc.features.iter().zip(&regen.status) {
        assert_eq!(*status, FeatureStatus::Ok, "{}", feature.name);
    }
    kernel.mesh_scene(&doc.scene_tree(&regen.bodies).unwrap()?, EXPORT_TOLERANCE, cell).map_err(|e| e.to_string())
}

/// The scene meshed: closed as a file sees it, in `pieces`, `genus` holes
/// through it, and its volume within `off` (a fraction) of `volume`.
#[track_caller]
fn check(features: &str, root: &str, cell: f64, (pieces, genus): (usize, i32), volume: f64, off: f64) -> Mesh {
    let (mesh, report) = built(features, root, cell).unwrap();
    assert!(report.closed && is_closed(&welded(&mesh).1), "{report:?}");
    assert_eq!((report.pieces, report.genus), (pieces, genus), "{report:?}");
    assert!((mesh.volume / volume - 1.0).abs() < off, "volume {} for {volume}", mesh.volume);
    mesh
}

const PI: f64 = std::f64::consts::PI;

/// A box as a timeline body, its low corner's height at `z`.
fn block(name: &str, [x, y, z]: [f64; 3], [w, d, h]: [f64; 3]) -> String {
    format!("(name: \"{name}\", kind: Extrude(sketch: Rect(plane: XY, offset: {z}, center: ({x}, {y}), size: ({w}, {d})), distance: {h}, symmetric: false, operation: NewBody)),")
}

#[test]
fn every_new_shape_is_a_closed_solid_of_the_right_volume() {
    let field = |shape: &str| format!("Field(shape: {shape})");
    check("", &field("Ellipsoid(center: (1, 2, 3), radii: (20, 12, 7))"), 1.0, (1, 0), 4.0 / 3.0 * PI * 20.0 * 12.0 * 7.0, 0.01);
    // A straight tube is a capsule; one round a circle is a torus.
    check("", &field("Tube(points: [(0, 0, 0), (10, 0, 0), (30, 0, 0)], radius: 5)"), 0.8, (1, 0), PI * 25.0 * 30.0 + 4.0 / 3.0 * PI * 125.0, 0.01);
    let ring: Vec<String> = (0..12).map(|i| PI * i as f64 / 6.0).map(|a| format!("({}, {}, 0)", 20.0 * a.cos(), 20.0 * a.sin())).collect();
    check("", &field(&format!("Tube(points: [{}], radius: 4, closed: true)", ring.join(", "))), 0.8, (1, 1), 2.0 * PI * PI * 20.0 * 16.0, 0.01);
    // An L pushed both ways; the same with its edges eased is a little less.
    let ell = |round: f64| field(&format!("Extrude(profile: Polygon(points: [(0, 0), (30, 0), (30, 10), (10, 10), (10, 25), (0, 25)]), distance: 8, symmetric: true, round: {round})"));
    let mesh = check("", &ell(0.0), 0.8, (1, 0), 450.0 * 8.0, 1e-4);
    let (lo, hi) = mesh.positions.iter().fold((f32::MAX, f32::MIN), |(lo, hi), p| (lo.min(p[2]), hi.max(p[2])));
    assert!((lo + 4.0).abs() < 1e-4 && (hi - 4.0).abs() < 1e-4, "{lo} to {hi}");
    check("", &ell(1.5), 0.5, (1, 0), 450.0 * 8.0 * 0.97, 0.02);
    // A square ring turned all the way, and a half of one.
    let turned = |degrees: f64| field(&format!("Revolve(profile: Rect(center: (15, 0), size: (6, 8)), axis: (0, 1, 0), degrees: {degrees})"));
    check("", &turned(360.0), 0.8, (1, 1), 2.0 * PI * 15.0 * 48.0, 0.01);
    check("", &turned(180.0), 0.8, (1, 0), PI * 15.0 * 48.0, 0.01);
}

#[test]
fn a_timeline_sketch_makes_a_field_shape() {
    // A plate with a round hole, sketched: the hole stays one.
    let sketch = "(name: \"Outline\", kind: Sketch(plane: XY, offset: 2, sketch: (points: [(0, 0), (30, 0), (30, 20), (0, 20), (15, 10)], constraints: [],
        curves: [Line(a: 0, b: 1), Line(a: 1, b: 2), Line(a: 2, b: 3), Line(a: 3, b: 0), Circle(center: 4, radius: 5)]))),";
    let area = 600.0 - PI * 25.0;
    let mesh = check(sketch, "Field(shape: Extrude(profile: Sketch(name: \"Outline\"), distance: 6))", 0.7, (1, 1), area * 6.0, 0.003);
    assert!(mesh.positions.iter().all(|p| (2.0 - 1e-4..=8.0 + 1e-4).contains(&p[2])));
    // The disc in the hole, picked by a point in it.
    check(sketch, "Field(shape: Extrude(profile: Sketch(name: \"Outline\", at: [(15, 10)]), distance: 6))", 0.7, (1, 0), PI * 25.0 * 6.0, 0.01);
}

#[test]
fn moves_and_patterns_copy_fields_and_bodies() {
    // Three balls in a row that just miss each other, and with a blend, don't.
    let row = |step: f64, blend: f64| format!("Pattern(copies: Linear(count: 3, step: ({step}, 0, 0)), blend: {blend}, node: Field(shape: Sphere(center: (0, 0, 0), radius: 6)))");
    let ball = 4.0 / 3.0 * PI * 216.0;
    check("", &row(13.5, 0.0), 0.7, (3, -2), 3.0 * ball, 0.01);
    check("", &row(13.5, 4.0), 0.7, (1, 0), 3.0 * ball, 0.1);
    // Six ribs round a ring, joined to it.
    let ribs = "Union(blend: 2, nodes: [
        Field(shape: Revolve(profile: Rect(center: (20, 0), size: (4, 6)), axis: (0, 1, 0))),
        Pattern(copies: Circular(count: 6, axis: (0, 1, 0)), blend: 2, node: Field(shape: Tube(points: [(0, 0, 0), (10, 0, 2), (19, 0, 0)], radius: 2.5, end_radius: 1.5))),
    ])";
    let (_, report) = built("", ribs, 0.8).unwrap();
    assert!(report.closed && report.pieces == 1 && report.genus == 6, "{report:?}");
    // A B-rep body patterned, turned and mirrored stays exact: a mesh boolean each.
    let peg = block("Peg", [10.0, 0.0, 0.0], [4.0, 4.0, 20.0]);
    check(&peg, "Pattern(copies: Circular(count: 4), node: Body(\"Peg\"))", 1.0, (4, -3), 4.0 * 320.0, 1e-5);
    check(&peg, "Pattern(copies: Mirror(normal: (1, 0, 0)), node: Move(node: Body(\"Peg\"), axis: (0, 0, 1), degrees: 30, by: (5, 0, 0)))", 1.0, (2, -1), 2.0 * 320.0, 1e-5);
    // And blended, as a field: a bar through it, moved up.
    let cross = "Union(blend: 1.5, nodes: [Body(\"Peg\"), Move(by: (10, 0, 10), node: Field(shape: Box(center: (0, 0, 0), size: (20, 3, 3))))])";
    check(&peg, cross, 0.5, (1, 0), 320.0 + 180.0 - 36.0, 0.05);
}

#[test]
fn shells_and_blends_behave_on_the_new_shapes() {
    // A wall stays as thick as asked, wherever it is: each point of the
    // inner skin is the thickness from the outer one.
    for shape in [
        "Ellipsoid(center: (0, 0, 0), radii: (25, 14, 9))",
        "Tube(points: [(0, 0, 0), (15, 8, 0), (30, 0, 10)], radius: 9, end_radius: 6)",
        "Extrude(profile: Polygon(points: [(0, 0), (30, 0), (24, 25), (0, 20)]), distance: 18, round: 4)",
    ] {
        let (mesh, report) = built("", &format!("Shell(thickness: 2, node: Field(shape: {shape}))"), 0.7).unwrap();
        assert!(report.closed && report.pieces == 2, "{shape}: {report:?}");
        let (inner, outer) = skins(&mesh);
        let walls: Vec<f64> = inner.iter().step_by(7).map(|p| outer.iter().map(|q| fission_kernel::dist(*p, *q)).fold(f64::INFINITY, f64::min)).collect();
        let (lo, hi) = walls.iter().fold((f64::MAX, f64::MIN), |(lo, hi), w| (lo.min(*w), hi.max(*w)));
        // To the outer skin's nearest vertex, so up to half a cell round.
        assert!(lo > 1.94 && hi < 2.12, "{shape}: walls {lo} to {hi}");
    }
}

#[test]
fn a_shell_of_a_swollen_skin_is_never_thinner_than_asked() {
    let peg = |x: f64| block("Peg", [x, 0.0, -6.0], [6.0, 6.0, 12.0]);
    // Beside the skin, in it, and reaching through it.
    for (x, most) in [(24.0, 3.2), (0.0, 3.2), (16.0, 3.2)] {
        let root = "Shell(thickness: 2, node: Swell(near: Body(\"Peg\"), by: 1.5, reach: 10, node: Field(shape: Box(center: (0, 0, 0), size: (32, 40, 24), round: 6))))";
        let (mesh, report) = built(&peg(x), root, 0.6).unwrap();
        assert!(report.closed && report.pieces == 2, "{x}: {report:?}");
        let (inner, outer) = skins(&mesh);
        let walls: Vec<f64> = inner.iter().step_by(11).map(|p| outer.iter().map(|q| fission_kernel::dist(*p, *q)).fold(f64::INFINITY, f64::min)).collect();
        let (lo, hi) = walls.iter().fold((f64::MAX, f64::MIN), |(lo, hi), w| (lo.min(*w), hi.max(*w)));
        println!("peg at {x}: walls {lo:.3} to {hi:.3}");
        assert!(lo > 1.95 && hi < most, "{x}: walls {lo} to {hi}");
    }
}

/// A hollow mesh's vertices: those of its inner skin and its outer.
fn skins(mesh: &Mesh) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let (positions, triangles) = welded(mesh);
    let mut skin: Vec<usize> = (0..positions.len()).collect();
    fn root(skin: &mut [usize], mut i: usize) -> usize {
        while skin[i] != i {
            skin[i] = skin[skin[i]];
            i = skin[i];
        }
        i
    }
    for t in &triangles {
        for (a, b) in [(t[0], t[1]), (t[1], t[2])] {
            let (a, b) = (root(&mut skin, a as usize), root(&mut skin, b as usize));
            skin[a] = b;
        }
    }
    let furthest = (0..positions.len()).max_by(|&a, &b| positions[a][0].total_cmp(&positions[b][0])).unwrap();
    let out = root(&mut skin, furthest);
    let (mut inner, mut outer) = (Vec::new(), Vec::new());
    for (i, p) in positions.iter().enumerate() {
        if root(&mut skin, i) == out { outer.push(*p) } else { inner.push(*p) }
    }
    (inner, outer)
}

/// How near a scene's surface comes to `solid` (measured finely) over all
/// its triangles' corners and middles that `within` takes: least and most.
fn clearance(mesh: &Mesh, kernel: &Geometry, solids: &[&crate::app::Solid], within: impl Fn([f64; 3]) -> bool) -> (f64, f64) {
    let bodies: Vec<fission_field::Field> = solids.iter().map(|s| fission_field::Field::sampled(&kernel.tessellate(s, 0.001).unwrap(), 0.0).unwrap()).collect();
    let (positions, triangles) = welded(mesh);
    let middles = triangles.iter().map(|t| std::array::from_fn(|k| t.iter().map(|&i| positions[i as usize][k]).sum::<f64>() / 3.0));
    let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in positions.iter().copied().chain(middles).filter(|p| within(*p)) {
        let d = bodies.iter().map(|b| b.eval(p)).fold(f64::INFINITY, f64::min);
        (least, most) = (least.min(d), most.max(d));
    }
    (least, most)
}

#[test]
fn a_keep_out_holds_its_clearance_round_imported_parts() {
    // A rounded board and a round plug beside it, by way of a STEP file, so
    // nothing is left of how they were made.
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    let doc = Document::from_ron(&format!(
        "(name: \"B\", marker: 4, features: [{}(name: \"Round\", kind: Fillet(radius: 1.2)),
         (name: \"Plug\", kind: Extrude(sketch: Circle(plane: XY, offset: 1, center: (0, 14), radius: 4), distance: 9, symmetric: false, operation: NewBody)),
         (name: \"Slab\", kind: Extrude(sketch: Rect(plane: XY, offset: 0, center: (20, 0), size: (4, 20)), distance: 3, symmetric: false, operation: NewBody))])",
        block("Board", [0.0; 3], [36.0, 22.0, 5.0])
    ))
    .unwrap();
    let made = doc.regenerate(&kernel);
    assert!(made.status.iter().all(|s| *s == FeatureStatus::Ok), "{:?}", made.status);
    let step = std::env::temp_dir().join(format!("fission-keep-out-{}.step", std::process::id()));
    kernel.export_step(&made.bodies.iter().map(|b| b.solid.clone()).collect::<Vec<_>>(), &step).unwrap();

    // The distance itself is never short. The pocket is a mesh with 0.5 mm
    // cells, though, whose facets cut across the tight curve round an edge:
    // by hundredths, or more when the clearance is smaller than a cell.
    for (by, short) in [(3.0, 0.015), (1.5, 0.015), (0.8, 0.04), (0.4, 0.08)] {
        let text = format!(
            "(name: \"T\", marker: 1, features: [(name: \"Parts\", kind: ImportStep(path: {step:?}, operation: NewBody))], scene: Some((cell: 0.5, root: Cut(
                from: Field(shape: Box(center: (2, 2, 4), size: (60, 50, 40), round: 5)),
                tools: [Grow(node: Body(\"Parts\"), by: {by})]))))"
        );
        let doc = Document::from_ron(&text).unwrap();
        let regen = doc.regenerate(&kernel);
        assert_eq!(regen.status, [FeatureStatus::Ok]);
        assert!(regen.bodies.iter().all(|b| b.solid.field().is_none()), "an import has no recipe");
        let tree = doc.scene_tree(&regen.bodies).unwrap().unwrap();
        let (mesh, report) = kernel.mesh_scene(&tree, EXPORT_TOLERANCE, 0.5).unwrap();
        assert!(report.closed && report.pieces == 2, "a block with a hollow in it: {report:?}");
        let solids: Vec<_> = regen.bodies.iter().map(|b| &b.solid).collect();
        let hollow = |p: [f64; 3]| (p[0] - 2.0).abs() < 28.0 && (p[1] - 2.0).abs() < 23.0 && (p[2] - 4.0).abs() < 15.0;
        let (least, most) = clearance(&mesh, &kernel, &solids, hollow);
        println!("asked {by}, got {least:.4} to {most:.4}");
        assert!(least >= by - short && most < by + 0.2, "asked {by}, got {least} to {most}");
    }
    std::fs::remove_file(&step).unwrap();
}

/// A board and a tall part on it, as timeline bodies.
fn board(height: f64) -> String {
    block("Board", [0.0; 3], [30.0, 20.0, 2.0]) + &block("Part", [8.0, 4.0, 2.0], [8.0, 8.0, height])
}

#[test]
fn a_grown_group_blends_shells_and_cuts_like_any_node() {
    let kernel: Geometry = fission_field::Hybrid(fission_occt::Occt);
    let grown = "Grow(by: 3, node: Union(nodes: [Body(\"Board\"), Body(\"Part\")]))";
    // A case round both, opened below, with a lug blended on.
    let root = format!("Cut(from: Shell(thickness: 1.6, node: Union(blend: 2, nodes: [{grown}, Field(shape: Sphere(center: (-18, 0, 1), radius: 4))])), tools: [Field(shape: Box(center: (0, 0, -8), size: (80, 80, 16)))])");
    for height in [6.0, 11.0] {
        let doc = Document::from_ron(&format!("(name: \"T\", marker: 2, features: [{}], scene: Some((cell: 0.5, root: {root})))", board(height))).unwrap();
        let regen = doc.regenerate(&kernel);
        let (mesh, report) = kernel.mesh_scene(&doc.scene_tree(&regen.bodies).unwrap().unwrap(), EXPORT_TOLERANCE, 0.5).unwrap();
        assert!(report.closed && report.pieces == 1 && report.genus == 0, "{report:?}");
        // The case follows the part's height: 3 of room less the wall.
        let top = mesh.positions.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
        assert!((top as f64 - (2.0 + height + 3.0)).abs() < 0.015, "{top}");
        let solids: Vec<_> = regen.bodies.iter().map(|b| &b.solid).collect();
        let (least, _) = clearance(&mesh, &kernel, &solids, |p| p[2] > 0.1);
        assert!((least - 1.4).abs() < 0.03, "{least}");
        // Both stay bodies beside it.
        assert!(doc.scene.as_ref().unwrap().bodies().is_empty());
    }
}

#[test]
fn a_skin_swells_near_a_body_and_near_a_face() {
    // A 4 mm plate over the board: it thickens above the part only.
    let plate = "Field(shape: Box(center: (0, 0, 20), size: (60, 50, 4)))";
    let swollen = |near: &str, height: f64| {
        let root = format!("Swell(node: {plate}, near: {near}, by: 2, reach: 12)");
        let (mesh, report) = built(&board(height), &root, 0.6).unwrap();
        assert!(report.closed && report.pieces == 1 && report.genus == 0, "{near}: {report:?}");
        mesh
    };
    // How far the underside is below where it was, over a spot.
    let drop = |mesh: &Mesh, [x, y]: [f32; 2]| {
        let near: Vec<f32> = mesh.positions.iter().filter(|p| (p[0] - x).hypot(p[1] - y) < 0.8 && p[2] < 20.0).map(|p| p[2]).collect();
        18.0 - near.iter().sum::<f32>() / near.len() as f32
    };
    for near in ["Body(\"Part\")", "Face(body: \"Part\", normal: (0, 0, 1))"] {
        let mesh = swollen(near, 10.0);
        // The part's top is at 12. The underside settles where the swelling
        // there, 2 (1 - 3t² + 2t³) for t = its distance over 12, is its drop.
        let at = drop(&mesh, [8.0, 4.0]) as f64;
        let t = (18.0 - at - 12.0) / 12.0;
        assert!((at - 2.0 * (1.0 - t * t * (3.0 - 2.0 * t))).abs() < 0.02 && at > 0.9, "{near}: {at}");
        // Out of reach, the plate is as it was.
        assert!(drop(&mesh, [-20.0, -15.0]).abs() < 1e-3);
        // A taller part, nearer the plate: more.
        assert!(drop(&swollen(near, 13.0), [8.0, 4.0]) as f64 > at + 0.3);
    }
    // The board's own top face, not the part's.
    let mesh = swollen("Face(body: \"Board\", normal: (0, 0, 1))", 10.0);
    assert!(drop(&mesh, [8.0, 4.0]).abs() < 1e-3);
    assert!(built(&board(5.0), &format!("Swell(node: {plate}, near: Face(body: \"Board\", normal: (1, 1, 1)), by: 2, reach: 9)"), 1.0).unwrap_err().contains("no face of the body points along"));
}

#[test]
fn a_measured_join_hollows_as_the_one_solid_it_looks_like() {
    // Two boxes, one running 2 mm into the other: 38 x 20 x 20.
    let half = |x: i32| format!("Field(shape: Box(center: ({x}, 0, 0), size: (20, 20, 20)))");
    let both = format!("Union(nodes: [{}, {}])", half(0), half(18));
    // As a join, neither is deeper than itself, so a wall stands between.
    let inside = |node: &str| format!("Grow(node: {node}, by: -2)");
    check("", &inside(&both), 0.5, (2, -1), 2.0 * 16f64.powi(3), 0.01);
    check("", &inside(&format!("Measured(cell: 0.5, node: {both})")), 0.5, (1, 0), 34.0 * 16.0 * 16.0, 0.01);
}

#[test]
fn a_section_goes_straight_on_from_its_plane() {
    // A ball is 16 wide at 6 over its middle.
    let slab = "Field(shape: Box(center: (0, 0, 0), size: (80, 80, 10)))";
    for along in ["(0, 0, 1)", "(1, 0, 2)"] {
        let section = format!("Section(node: Field(shape: Sphere(center: (0, 0, 0), radius: 10)), at: (0, 0, 6), z: (0, 0, 1), along: {along})");
        let mesh = check("", &format!("Intersect(nodes: [{slab}, {section}])"), 0.5, (1, 0), 640.0 * std::f64::consts::PI, 0.01);
        // From the plane, 6 mm up, down to the slab's underside at -5.
        let left = mesh.positions.iter().filter(|p| p[2] < -4.9).map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let lean = if along == "(1, 0, 2)" { 5.5 } else { 0.0 };
        assert!((left + 8.0 + lean).abs() < 0.05, "{along}: {left}");
    }
}

/// A head with an ear that is hollowed in front, the hollow's edges rounded:
/// cut from the ear before it is joined to the head, or from both after.
fn eared(after: bool) -> String {
    let on = |node: &str| format!("Move(by: (18, 0, 99), axis: (0, 1, 0), degrees: 20, node: {node})");
    let head = "Field(shape: Ellipsoid(center: (0, 0, 84), radii: (31, 22, 24.5)))";
    let half = |x: i32| format!("Field(shape: Ellipsoid(center: ({x}, 0, 0), radii: (18, 8, 25)))");
    let ear = format!("Intersect(blend: 2.5, nodes: [{}, {}])", half(8), half(-8));
    let tool = "Field(shape: Ellipsoid(center: (0, -8, 3), radii: (5.5, 4.5, 15)))";
    if after {
        format!("Cut(blend: 1.2, from: Union(blend: 3.5, nodes: [{head}, {}]), tools: [{}])", on(&ear), on(tool))
    } else {
        format!("Union(blend: 3.5, nodes: [{head}, {}])", on(&format!("Cut(blend: 1.2, from: {ear}, tools: [{tool}])")))
    }
}

#[test]
fn a_blend_over_a_blended_cut_is_what_cutting_afterwards_gives() {
    // It wasn't closed with cells of 0.8 or 0.5 mm.
    for cell in [1.2, 0.8, 0.5] {
        let before = check("", &eared(false), cell, (1, 0), 72040.0, 1e-3);
        let after = check("", &eared(true), cell, (1, 0), 71290.0, 1e-3);
        // They are the same but for where the tool goes into the head or the
        // seam to it, and the rounding round that.
        let solid = |mesh: &Mesh| mesh.positions.iter().map(|p| p.map(|x| (x as f64 / 0.01).round() as i64)).collect::<std::collections::HashSet<_>>();
        let there = solid(&after);
        let (sin, cos) = 20f64.to_radians().sin_cos();
        let mut same = 0;
        for p in &before.positions {
            let near = p.map(|x| (x as f64 / 0.01).round() as i64);
            if (0..27).any(|i| there.contains(&[near[0] + i % 3 - 1, near[1] + i / 3 % 3 - 1, near[2] + i / 9 - 1])) {
                same += 1;
                continue;
            }
            // In the tool's own coordinates, how far out of it.
            let q = [p[0] as f64 - 18.0, p[1] as f64, p[2] as f64 - 99.0];
            let q = [(cos * q[0] - sin * q[2]) / 5.5, (q[1] + 8.0) / 4.5, (sin * q[0] + cos * q[2] - 3.0) / 15.0];
            let out = (q.iter().map(|x| x * x).sum::<f64>().sqrt() - 1.0) * 5.5;
            assert!(out < 4.0, "{p:?} moved, {out} mm off the tool, with cells of {cell} mm");
        }
        assert!(same as f64 > 0.9 * before.positions.len() as f64, "{same} of {}", before.positions.len());
    }
}

#[test]
fn a_blend_with_no_room_for_its_ball_is_named() {
    let plate = "Field(shape: Box(center: (0, 0, -20), size: (50, 50, 10)))";
    let disc = |blend: i32| format!("Intersect(blend: {blend}, nodes: [Field(shape: Sphere(center: (0, 0, 0), radius: 20)), Field(shape: Box(center: (0, 0, 0), size: (60, 7, 60)))])");
    let spike = |blend: i32| format!("Intersect(blend: {blend}, nodes: [Field(shape: Capsule(a: (0, 0, -15), b: (0, 0, 30), radius: 9, end_radius: 1)), Field(shape: Box(center: (0, 3, 0), size: (60, 7, 60)))])");
    let said = |define: &str, node: &str| {
        let ron = format!("(name: \"T\", marker: 0, features: [], scene: Some((cell: 0.5, define: [{define}], root: Union(blend: 1, nodes: [{plate}, {node}]))))");
        let file = std::env::temp_dir().join(format!("fission-tight-{}.stl", std::process::id()));
        let said = crate::worker::Worker::new(Default::default()).export(&ron, &[], &file, false, &Default::default()).unwrap();
        std::fs::remove_file(&file).unwrap();
        assert!(said.contains(", closed, 1 piece, genus 0"), "{said}");
        said
    };
    // 7 mm thick, for a ball of 8: the blend at fault, not the one round it.
    let line = said("", &spike(4));
    assert!(line.contains("no room for the 4 mm blend of Union > node 2: Intersect near (") && line.contains("a smaller blend would fit"), "{line}");
    let line = said(&format!("(name: \"Disc\", node: {})", disc(4)), "Use(\"Disc\")");
    assert!(line.contains("no room for the 4 mm blend of Use \"Disc\" > Intersect near ("), "{line}");
    assert!(!line.contains("the 1 mm blend"), "{line}");
    // With a ball that fits there is nothing to say.
    let line = said("", &disc(3));
    assert!(!line.contains("no room"), "{line}");
}
