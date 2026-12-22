//! The scene, end to end on OpenCascade: the gauntlet example meshed,
//! measured and written the way `fission-app export` writes it.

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
