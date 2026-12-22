//! Library parts in a design: real modules placed for reference.
//!
//! A part keeps the shape its maker gave it, never joins a printed body, and
//! is left out of exports and out of whatever a scene prints. Cut a
//! [`Pocket`](crate::FeatureKind::Pocket) to make room for one.

use std::path::Path;
use std::rc::Rc;

use fission_kernel::{Kernel, Mesh, Plane, Profile};
use fission_parts::{Library, Placement, Trust};
use serde::{Deserialize, Serialize};

use crate::{Body, Feature, FeatureKind, Operation, Rigid};

/// A library part as a design has it.
#[derive(Clone, Debug)]
pub struct PlacedPart {
    pub id: String,
    pub name: String,
    pub trust: Trust,
    /// The mesh in the file's coordinates, with the file's colours, and
    /// which of the file's solids each face is of.
    shape: Rc<Shape>,
    /// From there to the model: one per copy (a pattern makes several).
    pub places: Vec<Placement>,
}

impl PlacedPart {
    pub fn moved(&self, way: &Placement) -> PlacedPart {
        PlacedPart { places: self.places.iter().map(|p| p.then(way)).collect(), ..self.clone() }
    }

    /// The display mesh where the part sits.
    pub fn mesh(&self) -> Mesh {
        let mut out = Mesh::default();
        for place in &self.places {
            let m = &self.shape.0;
            let (vertices, faces) = (out.positions.len() as u32, out.face_hints.len() as u32);
            let point = |p: &[f32; 3]| place.point(p.map(f64::from)).map(|c| c as f32);
            out.positions.extend(m.positions.iter().map(point));
            out.normals.extend(m.normals.iter().map(|n| place.dir(n.map(f64::from)).map(|c| c as f32)));
            out.indices.extend(m.indices.iter().map(|i| i + vertices));
            out.face_ids.extend(m.face_ids.iter().map(|f| f + faces));
            out.edges.extend(m.edges.iter().map(|e| e.iter().map(point).collect()));
            out.face_hints.extend(m.face_hints.iter().map(|h| fission_kernel::FaceHint { center: place.point(h.center), normal: place.dir(h.normal) }));
            out.face_areas.extend(&m.face_areas);
            out.face_colors.extend(&m.face_colors);
            out.skipped_faces += m.skipped_faces;
            out.volume += m.volume;
        }
        out
    }

    /// The solids it is made of where the part sits, as bare meshes, and
    /// whether each is only loose faces.
    pub(crate) fn pieces(&self) -> Vec<(Mesh, bool)> {
        let (mesh, solids) = &*self.shape;
        let mut by_solid: std::collections::BTreeMap<Option<u32>, Vec<u32>> = Default::default();
        for (t, face) in mesh.indices.chunks_exact(3).zip(&mesh.face_ids) {
            by_solid.entry(solids.get(*face as usize).copied().flatten()).or_default().extend(t);
        }
        let mut out = Vec::new();
        for place in &self.places {
            for (solid, triangles) in &by_solid {
                let mut kept = std::collections::HashMap::new();
                let mut piece = Mesh::default();
                for &i in triangles {
                    let at = *kept.entry(i).or_insert_with(|| {
                        piece.positions.push(place.point(mesh.positions[i as usize].map(f64::from)).map(|c| c as f32));
                        piece.positions.len() as u32 - 1
                    });
                    piece.indices.push(at);
                }
                out.push((piece, solid.is_none()));
            }
        }
        out
    }
}

/// What the outline of a [`Pocket`](FeatureKind::Pocket) is taken from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum PocketShape {
    /// The part's outline seen along `up`, grown by the clearance.
    #[default]
    Outline,
    /// The rectangle round it, grown by the clearance.
    Box,
}

/// How finely parts are meshed for display, in mm (as other bodies are).
const MESH_TOLERANCE: f64 = 0.05;

/// Part of a cached shape's name: change it when what is cached changes.
const CACHE_VERSION: &str = "v2";

/// What of the library's part `id` a build depends on, for telling whether
/// an earlier build is still good.
pub(crate) fn library_state(id: &str, sha256: &str) -> Vec<Option<(u64, Option<std::time::SystemTime>)>> {
    let library = Library::open();
    let stat = |path: std::path::PathBuf| std::fs::metadata(path).ok().map(|m| (m.len(), m.modified().ok()));
    match library.find(id, sha256) {
        Ok(Some(part)) => vec![stat(part.file()), stat(part.dir.join("part.ron"))],
        // An unreadable manifest is its own state: it may be mended.
        _ => vec![stat(library.root().join(id).join("part.ron")), None, None],
    }
}

/// A part's solid and its mesh in the file's coordinates, from the library.
/// Reading a detailed board takes many seconds, so both are kept in the
/// library's cache under the file's hash.
pub(crate) fn load<K: Kernel>(kernel: &K, id: &str, sha256: &str, source: &str, warning: &mut Option<String>) -> Result<(K::Solid, PlacedPart), String> {
    let library = Library::open();
    let missing = |what: &str| format!("the part '{id}' {what} ({}). Fetch it with: {}", library.root().display(), fission_parts::fetch_command(id, source, sha256));
    let Some(part) = library.find(id, sha256)? else { return Err(missing("isn't in the parts library on this machine")) };
    if !part.file().is_file() {
        return Err(missing("has lost its STEP file in the parts library"));
    }
    let now = part.hash_now()?;
    let m = &part.manifest;
    let mut notes = Vec::new();
    if now != m.sha256 {
        notes.push(format!("{} has changed since it was added to the library; remove it and add it again if that was meant", part.file().display()));
    }
    if sha256.is_empty() {
        notes.push(format!("this design doesn't record which file it was made with (it is {now})"));
    } else if now != sha256 {
        notes.push(format!("the library's '{id}' isn't the file this design was made with; check that it still fits, then set this part's sha256 to {now}"));
    }
    if !m.trust.verified() {
        notes.push(format!("{} is {}: it can be off by a millimetre, so measure the real one before printing around it", m.title(), m.trust.label()));
    }
    if !notes.is_empty() {
        *warning = Some(notes.join(". "));
    }

    let kept = library.cache().join("shapes").join(format!("{now}-{CACHE_VERSION}"));
    let (solid, shape) = match from_cache(kernel, &kept) {
        Some(found) => found,
        None => {
            let (solid, colors) = kernel.import_colored(&part.file()).map_err(|e| e.to_string())?;
            let mut mesh = kernel.tessellate(&solid, MESH_TOLERANCE).map_err(|e| e.to_string())?;
            mesh.face_colors = if colors.len() == mesh.face_hints.len() { colors } else { Vec::new() };
            let shape = (mesh, kernel.face_solids(&solid));
            to_cache(kernel, &kept, &solid, &shape);
            (solid, shape)
        }
    };
    let placed = PlacedPart { id: id.into(), name: m.title(), trust: m.trust, shape: shape.into(), places: vec![Placement::IDENTITY] };
    Ok((solid, placed))
}

type Shape = (Mesh, Vec<Option<u32>>);

fn from_cache<K: Kernel>(kernel: &K, base: &Path) -> Option<(K::Solid, Shape)> {
    // The mesh is written last, so with it there the solid is whole.
    let shape = postcard::from_bytes(&std::fs::read(base.with_extension("mesh")).ok()?).ok()?;
    Some((kernel.load_solid(&base.with_extension("brep")).ok()?, shape))
}

/// Failing to keep it only costs the next build time.
fn to_cache<K: Kernel>(kernel: &K, base: &Path, solid: &K::Solid, shape: &Shape) {
    let keep = || -> Option<()> {
        std::fs::create_dir_all(base.parent()?).ok()?;
        let own = std::process::id();
        let brep = base.with_extension(format!("brep.{own}"));
        kernel.save_solid(solid, &brep).ok()?;
        std::fs::rename(&brep, base.with_extension("brep")).ok()?;
        let making = base.with_extension(format!("mesh.{own}"));
        std::fs::write(&making, postcard::to_stdvec(shape).ok()?).ok()?;
        std::fs::rename(&making, base.with_extension("mesh")).ok()
    };
    let _ = keep();
}

/// Forget what is cached for the file with this hash.
pub fn forget(library: &Library, sha256: &str) {
    let base = library.cache().join("shapes").join(format!("{sha256}-{CACHE_VERSION}"));
    for kind in ["brep", "mesh"] {
        let _ = std::fs::remove_file(base.with_extension(kind));
    }
}

/// Refuse a feature that would reshape a library part or make it part of a
/// printed body.
pub(crate) fn keep_whole<S>(feature: &Feature, bodies: &[Body<S>]) -> Result<(), String> {
    let mut changed: Vec<usize> = match &feature.kind {
        FeatureKind::Fillet { edges, .. } | FeatureKind::Chamfer { edges, .. } => edges.iter().map(|e| e.body).collect(),
        FeatureKind::Shell { faces, .. } | FeatureKind::Draft { faces, .. } | FeatureKind::OffsetFace { faces, .. } | FeatureKind::DeleteFace { faces } => {
            faces.iter().map(|f| f.body).collect()
        }
        FeatureKind::Thread { face, .. } => vec![face.body],
        FeatureKind::Split { body: Some(b), .. } => vec![*b],
        // A mirrored board is a board nobody makes.
        FeatureKind::Scale { bodies, .. } | FeatureKind::Field { bodies, .. } | FeatureKind::Mirror { bodies, .. } => bodies.clone(),
        FeatureKind::Pattern { bodies, join: true, .. } => bodies.clone(),
        FeatureKind::Combine { target, tools, operation, .. } | FeatureKind::Blend { target, tools, operation, .. } => {
            let tools = if *operation == Operation::Cut { &[][..] } else { tools };
            std::iter::once(target).chain(tools).copied().collect()
        }
        _ => Vec::new(),
    };
    changed.extend(feature.target);
    match changed.iter().find_map(|&owner| bodies.iter().find(|b| b.created_by == owner)?.part.as_ref()) {
        Some(part) => Err(format!(
            "{} is a library part: it stays as its maker made it and never joins a printed body. Cut with it, or make room for it with a Pocket",
            part.name
        )),
        None => Ok(()),
    }
}

/// What a pattern's copies of `owners` are: one part in several places, or
/// None for printed bodies.
pub(crate) fn pattern<S>(bodies: &[Body<S>], owners: &[usize], ways: &[Rigid]) -> Result<Option<PlacedPart>, String> {
    let chosen: Vec<&Body<S>> = bodies.iter().filter(|b| owners.contains(&b.created_by)).collect();
    match chosen.iter().filter_map(|b| b.part.as_ref()).collect::<Vec<_>>().as_slice() {
        [] => Ok(None),
        [part] if chosen.len() == 1 => Ok(Some(PlacedPart {
            places: ways.iter().flat_map(|w| part.moved(&w.placement()).places).collect(),
            ..PlacedPart::clone(part)
        })),
        _ => Err("pattern a library part in a feature of its own".into()),
    }
}

/// Room for `part`: its outline (or box) seen along `up`, `clearance`
/// bigger, from just under it to just over it, or out past everything.
pub(crate) fn pocket<K: Kernel>(
    kernel: &K,
    part: &PlacedPart,
    clearance: f64,
    shape: PocketShape,
    up: [f64; 3],
    open: bool,
    warning: &mut Option<String>,
) -> Result<K::Solid, String> {
    if !(clearance >= 0.0 && clearance.is_finite()) {
        return Err("the clearance can't be negative".into());
    }
    let len = up.iter().map(|c| c * c).sum::<f64>().sqrt();
    if !(len > 1e-9 && len.is_finite()) {
        return Err("the pocket's way up has no direction".into());
    }
    let up = up.map(|c| c / len);
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    // Along one of the part's own axes, so a box sits square to the part
    // however it is turned.
    let place = part.places.first().copied().unwrap_or(Placement::IDENTITY);
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|a| place.dir(a));
    let side = axes.into_iter().min_by(|a, b| dot(*a, up).abs().total_cmp(&dot(*b, up).abs())).unwrap();
    let flat: [f64; 3] = std::array::from_fn(|k| side[k] - up[k] * dot(side, up));
    let flat_len = dot(flat, flat).sqrt();
    let plane = Plane { origin: [0.0; 3], normal: up, x_dir: flat.map(|c| c / flat_len) };

    let mesh = part.mesh();
    let points: Vec<[f64; 3]> = mesh.positions.iter().map(|p| p.map(f64::from)).collect();
    let span = |along: [f64; 3]| {
        points.iter().map(|p| dot(*p, along)).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)))
    };
    let (low, high) = span(up);
    if !low.is_finite() {
        return Err(format!("{} has no geometry to make room for", part.name));
    }
    let boxed = || {
        let ((x0, x1), (y0, y1)) = (span(plane.x_dir), span(plane.y_dir()));
        let c = clearance;
        vec![vec![[x0 - c, y0 - c], [x1 + c, y0 - c], [x1 + c, y1 + c], [x0 - c, y1 + c]]]
    };
    let loops = match shape {
        PocketShape::Box => boxed(),
        PocketShape::Outline => kernel.outline(&mesh, &plane, clearance).ok().filter(|l| !l.is_empty()).unwrap_or_else(|| {
            *warning = Some(format!("no clean outline of {}, so this pocket is cut to its box instead", part.name));
            boxed()
        }),
    };
    let bottom = low - clearance;
    let height = if open { crate::THROUGH_DEPTH } else { high + clearance - bottom };
    let floor = Plane { origin: up.map(|c| c * bottom), ..plane };
    let tools = loops
        .into_iter()
        .map(|points| kernel.extrude(&Profile::Polygon { plane: floor, points }, height).map_err(|e| e.to_string()))
        .collect::<Result<Vec<_>, _>>()?;
    crate::union_all(kernel, tools)
}
