//! The geometry kernel runs in a child process (`fission-app kernel-worker`).
//!
//! OCCT has crash bugs (segfaults, not exceptions) on some valid inputs. In a
//! worker, a crash costs a restart instead of the user's session: the client
//! notices the dead connection, bisects the timeline to find the feature that
//! takes the kernel down, marks it failed, and rebuilds without it.
//!
//! Transport is loopback TCP with length-prefixed postcard frames. Not stdio,
//! because OCCT prints to stdout.

use std::collections::HashMap;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;
use std::process::{Child, Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

use fission_kernel::{Kernel as _, KernelError, Mesh, Meshing};
use fission_model::overlap::{overlaps, Overlaps};
use fission_model::{Document, FeatureStatus, RegenCache};
use fission_occt::Occt;

use crate::app::{Geometry, Solid};
use serde::{Deserialize, Serialize};

/// Linear deflection for display meshes, in mm.
pub const DISPLAY_TOLERANCE: f64 = 0.05;

/// The same for a quick look at a scene while a value is being dragged.
const QUICK_TOLERANCE: f64 = 0.1;

/// How long a quick look may take before its cells are made larger, in ms:
/// with the drawing on top, about ten a second.
const QUICK_MS: f64 = 70.0;

/// `created_by` of the scene's display body: no feature makes it. A scene
/// in several pieces counts down from here.
pub const SCENE_BODY: usize = usize::MAX;

/// Which of the scene's pieces a body made by `created_by` is.
pub fn scene_piece(created_by: usize) -> Option<usize> {
    Some(SCENE_BODY - created_by).filter(|i| *i < 10_000)
}

#[derive(Serialize, Deserialize)]
enum Request {
    /// Regenerate `doc`; with `base_marker`, also the model up to that
    /// feature. `quick`: its scene in coarse cells. `id` is for [`Request::Stop`].
    Regen { doc: String, base_marker: Option<usize>, quick: bool, id: u64 },
    /// Nobody wants regenerations numbered up to this any more. Read while
    /// one is running; it has no reply.
    Stop(u64),
    /// Regenerate and export bodies whose creating feature isn't in
    /// `hidden`; library parts only with `include_parts`.
    Export { doc: String, hidden: Vec<usize>, path: String, include_parts: bool, how: PrintAs },
    /// Sweep a joint (by name; empty: the only one) through `values`.
    Sweep { doc: String, joint: String, values: Vec<f64>, tolerance: f64 },
    /// Check the design as built for bodies that run into each other.
    Overlaps { doc: String, tolerance: f64 },
    /// The box round a STEP file's geometry.
    Measure { path: String },
    /// Make a case, or one step of one, and check it if asked to.
    Enclosure { doc: String, task: crate::enclosure::cli::Task, check: bool },
    /// Hollow a mesh, or see whether parts fit in it.
    Mesh { doc: String, task: crate::mesh::Task },
}

/// How a scene in several pieces is exported.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PrintAs {
    /// As they go together, instead of each on the bed the way it's printed.
    pub assembled: bool,
    /// Only the piece with this name.
    pub piece: Option<String>,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct MeshBody {
    pub name: String,
    pub created_by: usize,
    pub mesh: Mesh,
    /// Set for a library part: how far its geometry can be trusted.
    pub part: Option<fission_parts::Trust>,
}

#[derive(Serialize, Deserialize)]
enum Reply {
    Regen {
        status: Vec<FeatureStatus>,
        parts: Vec<usize>,
        part_faces: Vec<Vec<(usize, usize)>>,
        bodies: Vec<MeshBody>,
        base: Option<Vec<MeshBody>>,
        scene: Vec<MeshBody>,
        coarse: bool,
        stopped: bool,
        errors: Vec<String>,
    },
    /// What was written, in a line.
    Export(Result<String, String>),
    Sweep(Result<fission_model::motion::Sweep, String>),
    Overlaps(Result<fission_model::overlap::Overlaps, String>),
    Measure(Result<fission_parts::Measured, String>),
    Enclosure(Result<Box<crate::enclosure::cli::Answer>, String>),
    Mesh(Result<Box<crate::mesh::Answer>, String>),
}

pub struct RegenResult {
    pub status: Vec<FeatureStatus>,
    /// Per feature: parts an import brought in.
    pub parts: Vec<usize>,
    pub part_faces: Vec<Vec<(usize, usize)>>,
    pub bodies: Vec<MeshBody>,
    pub base: Option<Vec<MeshBody>>,
    /// The design's scene, a mesh for each piece (`created_by` counts down
    /// from [`SCENE_BODY`]). Empty without a scene, or if it doesn't build.
    pub scene: Vec<MeshBody>,
    /// The scene is a quick look: its cells are larger than asked for.
    pub coarse: bool,
    /// Given up on the way, by [`Stopper::stop`]: nothing here is worth showing.
    pub stopped: bool,
    pub errors: Vec<String>,
}

/// What to regenerate for.
#[derive(Clone, Copy, Debug, Default)]
pub struct Want {
    /// Also the model up to this feature.
    pub base_marker: Option<usize>,
    /// The scene fast rather than fine.
    pub quick: bool,
    /// The number to stop it by (0: it can't be).
    pub id: u64,
}

fn write_frame(w: &mut impl Write, value: &impl Serialize) -> io::Result<()> {
    let bytes = postcard::to_stdvec(value).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    w.write_all(&(bytes.len() as u32).to_le_bytes())?;
    w.write_all(&bytes)?;
    w.flush()
}

fn read_frame<T: for<'de> Deserialize<'de>>(r: &mut impl Read) -> io::Result<T> {
    let mut len = [0u8; 4];
    r.read_exact(&mut len)?;
    let mut buf = vec![0u8; u32::from_le_bytes(len) as usize];
    r.read_exact(&mut buf)?;
    postcard::from_bytes(&buf).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

// ---- worker side ----

/// `fission-app kernel-worker <port>`: serve kernel requests until the app hangs up.
pub fn run_worker(port: &str) -> ExitCode {
    let Ok(stream) = TcpStream::connect(("127.0.0.1", port.parse::<u16>().unwrap_or(0))) else {
        return ExitCode::FAILURE;
    };
    let _ = stream.set_nodelay(true);
    let mut reader = BufReader::new(stream.try_clone().expect("clone socket"));
    let mut writer = BufWriter::new(stream);
    // Requests are read on a thread of their own, so a Stop is heard while
    // the regeneration it's about is running.
    let stopped = Arc::new(AtomicU64::new(0));
    let (send, requests) = mpsc::channel();
    let heard = stopped.clone();
    std::thread::spawn(move || {
        while let Ok(request) = read_frame::<Request>(&mut reader) {
            if let Request::Stop(id) = request {
                heard.fetch_max(id, Ordering::Relaxed);
            } else if send.send(request).is_err() {
                break;
            }
        }
    });
    let mut state = Worker::new(stopped);
    for request in requests {
        let reply = match request {
            Request::Regen { doc, base_marker, quick, id } => state.regen(&doc, Want { base_marker, quick, id }),
            Request::Stop(_) => continue,
            Request::Export { doc, hidden, path, include_parts, how } => Reply::Export(state.export(&doc, &hidden, Path::new(&path), include_parts, &how)),
            Request::Overlaps { doc, tolerance } => Reply::Overlaps(parse(&doc).and_then(|doc| state.overlaps(&doc, tolerance))),
            Request::Measure { path } => Reply::Measure(measure(&state.kernel, Path::new(&path))),
            Request::Enclosure { doc, task, check } => Reply::Enclosure(parse(&doc).and_then(|doc| state.enclosure(&doc, &task, check)).map(Box::new)),
            Request::Mesh { doc, task } => Reply::Mesh(parse(&doc).and_then(|doc| state.mesh(&doc, &task)).map(Box::new)),
            Request::Sweep { doc, joint, values, tolerance } => Reply::Sweep(parse(&doc).and_then(|doc| {
                let joint = doc.joint(&joint)?;
                let regen = doc.regenerate_cached(&state.kernel, &mut state.cache);
                doc.sweep_joint_in(&state.kernel, &regen, &joint, &values, tolerance)
            })),
        };
        if write_frame(&mut writer, &reply).is_err() {
            break;
        }
    }
    ExitCode::SUCCESS
}

pub(crate) fn measure(kernel: &Geometry, path: &Path) -> Result<fission_parts::Measured, String> {
    let solid = kernel.import_step(path).map_err(|e| e.to_string())?;
    let (min, max) = kernel.bounds(&solid).map_err(|e| e.to_string())?.ok_or("the file holds no geometry")?;
    Ok(fission_parts::Measured { min, max })
}

fn parse(doc: &str) -> Result<Document, String> {
    Document::from_ron(doc).map_err(|e| e.to_string())
}

/// The worker's memory between requests: the model after each feature of
/// recent regenerations, and display meshes by solid, so an edit rebuilds
/// and re-tessellates only what it changed.
pub(crate) struct Worker {
    kernel: Geometry,
    cache: RegenCache<Solid>,
    /// By solid identity; holding the solid keeps its address from being reused.
    meshes: MeshCache,
    /// The last scene's display meshes, by its key (see [`scene_key`]), with
    /// the solids it was made from (holding them keeps their addresses).
    scene: Option<(u64, Vec<Solid>, Vec<Mesh>)>,
    /// The last pieces meshed for printing, by the scene and how finely, with
    /// the solids they were made from: a case is checked, then exported.
    print: Option<(u64, Vec<Solid>, Vec<Printed>)>,
    /// The highest regeneration number nobody wants any more.
    stopped: Arc<AtomicU64>,
    /// How many times larger a quick look's cells are; follows how long
    /// the last one took.
    coarser: f64,
    /// The most they can be without the picture tearing: see [`Self::quick_scene`].
    roomiest: f64,
    /// Loose parts and holes of the last scene meshed with its own cells,
    /// for each of its pieces.
    topology: Vec<(usize, i32)>,
}

/// A scene to show, and whether it's only a quick look.
type SceneMesh = Result<(Vec<MeshBody>, bool), KernelError>;

/// A scene's display mesh is the same while the scene and the solids of the
/// bodies it names are.
fn scene_key(doc: &Document, solids: &[Solid]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    // Its expressions' values too: the parameters behind them. Not its
    // appearance, which doesn't change the mesh.
    let scene = doc.scene.as_ref().map(|s| (&s.cell, &s.define, &s.root, s.pieces.iter().map(|p| (&p.name, &p.node, &p.up)).collect::<Vec<_>>()));
    ron::to_string(&(scene, &doc.parameters)).unwrap_or_default().hash(&mut h);
    for s in solids {
        (std::rc::Rc::as_ptr(s) as usize).hash(&mut h);
    }
    h.finish()
}

/// What to show for a design with a scene: the scene, then the bodies it
/// doesn't name, and every library part (never in the scene itself).
pub fn scene_display(doc: &Document, bodies: Vec<MeshBody>, scene: Vec<MeshBody>) -> Vec<MeshBody> {
    let named = doc.scene.as_ref().map(|s| s.bodies()).unwrap_or_default();
    let taken: Vec<usize> = named.iter().filter_map(|n| doc.find_named(bodies.iter().map(|b| (b.name.as_str(), b.created_by)), n)).collect();
    scene.into_iter().chain(bodies.into_iter().enumerate().filter(|(i, b)| b.part.is_some() || !taken.contains(i)).map(|(_, b)| b)).collect()
}

/// One line on what a scene came out as.
pub fn scene_summary(mesh: &Mesh, report: &fission_kernel::SceneReport) -> String {
    let closed = match (report.open_edges, report.shared_edges) {
        (0, 0) => "closed".to_string(),
        (0, shared) => format!("NOT manifold ({shared} edges shared by more than two triangles)"),
        (open, _) => format!("NOT closed ({open} open edges)"),
    };
    let pieces = if report.pieces == 1 { "1 piece".to_string() } else { format!("{} pieces", report.pieces) };
    let cells = if report.fields_meshed > 0 { format!(", field cells {:.3} mm", report.cell) } else { String::new() };
    let specks = if report.specks > 0 { format!("; {} speck(s) left out", report.specks) } else { String::new() };
    let sculpt = report.sculpt.as_ref().map_or(String::new(), |s| format!("; {}", s.line()));
    let tight: String = report.tight.iter().map(|t| format!("; {}", t.line())).collect();
    format!(
        "{} triangles, {closed}, {pieces}, genus {}, volume {:.1} mm³; {} mesh boolean(s){cells}{specks}{sculpt}{tight}",
        mesh.triangle_count(),
        report.genus,
        mesh.volume,
        report.mesh_booleans
    )
}

/// Display meshes by the address of their solid.
type MeshCache = HashMap<usize, (Solid, Mesh)>;

impl Worker {
    pub(crate) fn new(stopped: Arc<AtomicU64>) -> Worker {
        Worker { kernel: fission_field::Hybrid(Occt), cache: RegenCache::default(), meshes: HashMap::new(), scene: None, print: None, stopped, coarser: 3.0, roomiest: COARSEST, topology: Vec::new() }
    }

    fn mesh_bodies(&self, bodies: Vec<fission_model::Body<Solid>>, fresh: &mut MeshCache, errors: &mut Vec<String>) -> Vec<MeshBody> {
        bodies
            .into_iter()
            .map(|b| {
                let key = std::rc::Rc::as_ptr(&b.solid) as usize;
                let cached = fresh.get(&key).or_else(|| self.meshes.get(&key)).map(|(_, m)| m.clone());
                let mesh = match cached {
                    Some(mesh) => mesh,
                    None if b.part.is_some() => b.part.as_ref().unwrap().mesh(),
                    None => match self.kernel.tessellate(&b.solid, DISPLAY_TOLERANCE) {
                        Ok(mesh) => mesh,
                        Err(e) => {
                            errors.push(format!("{}: {e}", b.name));
                            Mesh::default()
                        }
                    },
                };
                if mesh.skipped_faces > 0 {
                    errors.push(format!("{}: {} face(s) couldn't be displayed", b.name, mesh.skipped_faces));
                }
                fresh.insert(key, (b.solid.clone(), mesh.clone()));
                MeshBody { name: b.name, created_by: b.created_by, mesh, part: b.part.map(|p| p.trust) }
            })
            .collect()
    }

    /// The scene's display meshes, made again only when it changed.
    fn scene_mesh(&mut self, doc: &Document, bodies: &[fission_model::Body<Solid>], want: Want) -> Option<SceneMesh> {
        let failed = |reason: String| Some(Err(KernelError::Io(io::Error::other(reason))));
        let scene = doc.scene.as_ref()?;
        let solids: Vec<Solid> = scene.all_bodies().iter().filter_map(|n| doc.find_body(bodies, n)).map(|i| bodies[i].solid.clone()).collect();
        let key = scene_key(doc, &solids);
        let named = |meshes: Vec<Mesh>| -> Vec<MeshBody> {
            let names = scene.piece_names();
            names.iter().zip(meshes).enumerate().map(|(i, (name, mesh))| MeshBody { name: name.to_string(), created_by: SCENE_BODY - i, mesh, part: None }).collect()
        };
        if let Some((_, _, meshes)) = self.scene.as_ref().filter(|(k, ..)| *k == key) {
            return Some(Ok((named(meshes.clone()), false)));
        }
        let (trees, cell) = match (doc.scene_pieces(bodies)?, doc.scene_cell()?) {
            (Ok(pieces), Ok(cell)) => (pieces.into_iter().map(|p| p.tree).collect::<Vec<_>>(), cell),
            (Err(e), _) | (_, Err(e)) => return failed(e),
        };
        let stopped = self.stopped.clone();
        let stop = move || want.id != 0 && stopped.load(Ordering::Relaxed) >= want.id;
        let meshes = if want.quick {
            self.quick_scene(&trees, cell, &stop)
        } else {
            let how = Meshing { tolerance: DISPLAY_TOLERANCE, cell, coarser: 1.0, careful: false, stop: &stop };
            self.mesh_all(&trees, how).map(|(meshes, topology)| {
                if self.topology != topology {
                    (self.topology, self.roomiest) = (topology, COARSEST);
                }
                self.scene = Some((key, solids, meshes.clone()));
                meshes
            })
        };
        match meshes {
            Ok(meshes) => Some(Ok((named(meshes), want.quick))),
            Err(KernelError::Stopped) => Some(Err(KernelError::Stopped)),
            Err(e) => failed(format!("scene: {e}")),
        }
    }

    /// Every piece's mesh, and its loose parts and holes.
    fn mesh_all(&self, trees: &[fission_kernel::Tree<Solid>], how: Meshing) -> Result<(Vec<Mesh>, Vec<(usize, i32)>), KernelError> {
        let made = trees.iter().map(|t| self.kernel.mesh_scene_with(t, how)).collect::<Result<Vec<_>, _>>()?;
        Ok(made.into_iter().map(|(mesh, report)| (mesh, (report.pieces, report.genus))).unzip())
    }

    /// The scene with larger cells. Cells too large for a thin wall tear it
    /// open, which shows as pieces or holes the scene didn't have with its
    /// own cells: then it's made again with smaller ones, and later looks
    /// stay below what tore. If even the smallest come out different, the
    /// change is taken to be the design's own.
    fn quick_scene(&mut self, trees: &[fission_kernel::Tree<Solid>], cell: f64, stop: &(dyn Fn() -> bool + Sync)) -> Result<Vec<Mesh>, KernelError> {
        let before = self.roomiest;
        loop {
            let started = Instant::now();
            let coarser = self.coarser.min(self.roomiest);
            let how = Meshing { tolerance: QUICK_TOLERANCE, cell, coarser, careful: false, stop };
            let (meshes, topology) = self.mesh_all(trees, how)?;
            if !self.topology.is_empty() && self.topology != topology {
                if coarser > FINEST_QUICK {
                    self.roomiest = (0.7 * coarser).max(FINEST_QUICK);
                    continue;
                }
                (self.topology, self.roomiest) = (topology, before);
            }
            self.coarser = next_coarser(coarser, started.elapsed().as_secs_f64() * 1e3);
            return Ok(meshes);
        }
    }

    fn regen(&mut self, doc: &str, want: Want) -> Reply {
        let doc = match parse(doc) {
            Ok(doc) => doc,
            Err(e) => return Reply::Regen { status: vec![], parts: vec![], part_faces: vec![], bodies: vec![], base: None, scene: vec![], coarse: false, stopped: false, errors: vec![e] },
        };
        let mut errors = Vec::new();
        let full = doc.regenerate_cached(&self.kernel, &mut self.cache);
        let (scene, coarse) = match self.scene_mesh(&doc, &full.bodies, want) {
            Some(Ok((scene, coarse))) => (scene, coarse),
            Some(Err(KernelError::Stopped)) => {
                // What the timeline built stays cached for the next one.
                return Reply::Regen { status: vec![], parts: vec![], part_faces: vec![], bodies: vec![], base: None, scene: vec![], coarse: false, stopped: true, errors };
            }
            Some(Err(e)) => {
                errors.push(e.to_string());
                (vec![], false)
            }
            None => (vec![], false),
        };
        // The model just before a feature being edited comes from the cache.
        let base = want.base_marker.map(|m| {
            let mut d = doc.clone();
            d.marker = m.min(d.features.len());
            d.regenerate_cached(&self.kernel, &mut self.cache).bodies
        });
        let mut fresh = HashMap::new();
        let bodies = self.mesh_bodies(full.bodies, &mut fresh, &mut errors);
        let base = base.map(|b| self.mesh_bodies(b, &mut fresh, &mut errors));
        // Also keep meshes of solids the cache still holds (the model from
        // before an edit, for Cancel); the rest are gone for good.
        for (key, entry) in self.meshes.drain() {
            if std::rc::Rc::strong_count(&entry.0) > 1 {
                fresh.entry(key).or_insert(entry);
            }
        }
        self.meshes = fresh;
        Reply::Regen { status: full.status, parts: full.parts, part_faces: full.part_faces, bodies, base, scene, coarse, stopped: false, errors }
    }

    /// The scene's pieces, meshed to `tolerance`, with what each came out as.
    pub(crate) fn printed(&mut self, doc: &Document, bodies: &[fission_model::Body<Solid>], tolerance: f64) -> Option<Result<Vec<Printed>, String>> {
        use std::hash::{Hash, Hasher};
        let scene = doc.scene.as_ref()?;
        let solids: Vec<Solid> = scene.all_bodies().iter().filter_map(|n| doc.find_body(bodies, n)).map(|i| bodies[i].solid.clone()).collect();
        let mut key = std::collections::hash_map::DefaultHasher::new();
        (scene_key(doc, &solids), tolerance.to_bits()).hash(&mut key);
        let key = key.finish();
        if let Some((_, _, pieces)) = self.print.as_ref().filter(|(k, ..)| *k == key) {
            return Some(Ok(pieces.clone()));
        }
        let mut made = || -> Result<Vec<Printed>, String> {
            let cell = doc.scene_cell().unwrap_or(Ok(0.0))?;
            let one = |p: fission_model::scene::PieceTree<Solid>| {
                let (mesh, mut report) = self.kernel.mesh_scene(&p.tree, tolerance, cell).map_err(|e| if p.name == fission_model::scene::WHOLE { format!("scene: {e}") } else { format!("scene: {}: {e}", p.name) })?;
                for seam in &mut report.tight {
                    let nodes: Vec<&str> = p.blends.iter().filter(|b| b.op == seam.op && (b.radius - seam.radius).abs() < 1e-9).map(|b| b.node.as_str()).collect();
                    seam.node = nodes.join(", or ");
                }
                Ok(Printed { name: p.name, mesh, report, up: p.up })
            };
            let pieces: Vec<Printed> = doc.scene_pieces(bodies).expect("there is a scene")?.into_iter().map(one).collect::<Result<_, String>>()?;
            self.print = Some((key, solids.clone(), pieces.clone()));
            Ok(pieces)
        };
        Some(made())
    }

    /// Export the scene if the design has one, else its bodies (those whose
    /// creating feature isn't in `hidden`). Library parts are there for
    /// reference and stay out unless asked for. A scene in several pieces
    /// goes on the bed as each is printed, unless `how` says otherwise.
    pub(crate) fn export(&mut self, doc: &str, hidden: &[usize], path: &Path, include_parts: bool, how: &PrintAs) -> Result<String, String> {
        let doc = parse(doc)?;
        let regen = doc.regenerate_cached(&self.kernel, &mut self.cache);
        let shown = regen.bodies.iter().filter(|b| !hidden.contains(&b.created_by));
        let (parts, made): (Vec<_>, Vec<_>) = shown.partition(|b| b.part.is_some());
        let note = parts_note(&parts, include_parts);
        let extra = if include_parts { parts } else { Vec::new() };
        if let Some(pieces) = self.printed(&doc, &regen.bodies, crate::app::EXPORT_TOLERANCE) {
            let mut pieces = pieces?;
            if let [whole] = &pieces[..] {
                if how.piece.is_none() && whole.name == fission_model::scene::WHOLE {
                    let summary = scene_summary(&whole.mesh, &whole.report);
                    let mut meshes = vec![(doc.name.clone(), whole.mesh.clone())];
                    meshes.extend(extra.iter().filter_map(|b| Some((b.name.clone(), b.part.as_ref()?.mesh()))));
                    crate::app::write_meshes(&meshes, path)?;
                    return Ok(format!("exported the scene to {}: {summary}{note}", path.display()));
                }
            }
            if let Some(name) = &how.piece {
                let names = pieces.iter().map(|p| p.name.clone()).collect::<Vec<_>>().join(", ");
                pieces.retain(|p| p.name.eq_ignore_ascii_case(name));
                if pieces.is_empty() {
                    return Err(format!("the scene has no piece \"{name}\" (pieces: {names})"));
                }
            }
            // Parts only make sense where they are.
            let assembled = how.assembled || include_parts;
            let lines: Vec<String> = pieces.iter().map(|p| format!("  {}: {}", p.name, scene_summary(&p.mesh, &p.report))).collect();
            if !assembled {
                crate::export::lay_out(&mut pieces);
            }
            let mut meshes: Vec<(String, Mesh)> = pieces.into_iter().map(|p| (p.name, p.mesh)).collect();
            meshes.extend(extra.iter().filter_map(|b| Some((b.name.clone(), b.part.as_ref()?.mesh()))));
            let files = crate::export::write_pieces(&meshes, path)?;
            let way = if assembled { "as they go together" } else { "each the way up it prints" };
            return Ok(format!("exported {} piece(s), {way}, to {}\n{}{note}", lines.len(), files.join(", "), lines.join("\n")));
        }
        if let Some(name) = &how.piece {
            return Err(format!("the design has no scene with pieces, so there is no piece \"{name}\""));
        }
        if made.is_empty() && extra.is_empty() && !note.is_empty() {
            return Err(format!("nothing to export: the design has only library parts, which aren't printed{note}"));
        }
        let bodies: Vec<_> = made.into_iter().chain(extra).map(|b| (b.name.clone(), b.solid.clone())).collect();
        crate::app::export(&self.kernel, &bodies, path)?;
        Ok(format!("exported {} bodies to {}{note}", bodies.len(), path.display()))
    }

    /// Make a case round the design's parts, or a step of one, and check it.
    pub(crate) fn enclosure(&mut self, doc: &Document, task: &crate::enclosure::cli::Task, check: bool) -> Result<crate::enclosure::cli::Answer, String> {
        use crate::enclosure::{self, cli::Task};
        let regen = doc.regenerate_cached(&self.kernel, &mut self.cache);
        let notes = notes(doc, &regen.status)?;
        let (made, mut report) = match task {
            Task::Case(options) => enclosure::make(&self.kernel, doc, &regen.bodies, options)?,
            Task::Alone(what) => enclosure::alone::make(doc, &regen.bodies, what)?,
            Task::Check => (doc.clone(), Default::default()),
        };
        report.warnings.splice(0..0, notes);
        let printed = match self.printed(&made, &regen.bodies, crate::app::EXPORT_TOLERANCE) {
            Some(printed) if check => printed?,
            _ => vec![],
        };
        let check = if check && enclosure::is_case(&made) || *task == Task::Check { Some(enclosure::check::check(&self.kernel, &made, &regen.bodies, &printed)?) } else { None };
        let pieces = printed.iter().map(|p| format!("{}: {}", p.name, scene_summary(&p.mesh, &p.report))).collect();
        Ok(enclosure::cli::Answer { doc: made.to_ron().map_err(|e| e.to_string())?, report, check, pieces })
    }

    pub(crate) fn mesh(&mut self, doc: &Document, task: &crate::mesh::Task) -> Result<crate::mesh::Answer, String> {
        use crate::mesh::{inside, Answer, Task};
        let regen = doc.regenerate_cached(&self.kernel, &mut self.cache);
        let notes = notes(doc, &regen.status)?;
        Ok(match task {
            Task::Hollow(what) => {
                let made = inside::hollow(doc, &regen.bodies, what)?;
                let printed = self.printed(&made, &regen.bodies, crate::app::EXPORT_TOLERANCE).ok_or("there is no scene")??;
                let mut found = inside::hollowed(&self.kernel, &made, &regen.bodies, what, &printed)?;
                found.notes = notes;
                Answer::Hollow { doc: made.to_ron().map_err(|e| e.to_string())?, found }
            }
            Task::Fit(what) => {
                let (made, mut found) = inside::fit(&self.kernel, doc, &regen.bodies, what)?;
                found.notes = notes;
                Answer::Fit { doc: made.map(|d| d.to_ron()).transpose().map_err(|e| e.to_string())?, found }
            }
        })
    }

    /// Bodies that run into each other as built. With a scene, what it
    /// prints is checked against the library parts, since the bodies it is
    /// made of overlap by design.
    pub(crate) fn overlaps(&mut self, doc: &Document, tolerance: f64) -> Result<Overlaps, String> {
        let regen = doc.regenerate_cached(&self.kernel, &mut self.cache);
        // Without a body the answer would be about another design.
        for (feature, status) in doc.features.iter().zip(&regen.status) {
            if let FeatureStatus::Error(e) = status {
                return Err(format!("{}: {e}", feature.name));
            }
        }
        let printed = self.printed(doc, &regen.bodies, DISPLAY_TOLERANCE).transpose()?;
        let printed: Option<Vec<(String, Mesh)>> = printed.map(|p| p.into_iter().map(|p| (p.name, p.mesh)).collect());
        Ok(overlaps(&self.kernel, &regen.bodies, printed.as_deref(), tolerance))
    }
}

/// What the design's steps had to say, or the first that failed.
fn notes(doc: &Document, status: &[FeatureStatus]) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    for (feature, status) in doc.features.iter().zip(status) {
        match status {
            FeatureStatus::Error(e) => return Err(format!("{}: {e}", feature.name)),
            FeatureStatus::Warning(w) => out.push(format!("{}: {w}", feature.name)),
            _ => {}
        }
    }
    Ok(out)
}

/// One of a scene's pieces, meshed.
#[derive(Clone)]
pub(crate) struct Printed {
    pub name: String,
    pub mesh: Mesh,
    pub report: fission_kernel::SceneReport,
    /// Which way is up when it is printed.
    pub up: Option<[f64; 3]>,
}

/// What an export says about the design's library parts: whether they are in
/// the file, and which of them nobody has checked.
fn parts_note(parts: &[&fission_model::Body<Solid>], included: bool) -> String {
    if parts.is_empty() {
        return String::new();
    }
    let names = |of: &[&&fission_model::Body<Solid>]| of.iter().map(|b| b.name.as_str()).collect::<Vec<_>>().join(", ");
    let all: Vec<_> = parts.iter().collect();
    let mut note = if included {
        format!("; with {} library part(s) that aren't for printing: {}", all.len(), names(&all))
    } else {
        format!("; left out {} library part(s): {}", all.len(), names(&all))
    };
    let unsure: Vec<_> = parts.iter().filter(|b| b.part.as_ref().is_some_and(|p| !p.trust.verified())).collect();
    if !unsure.is_empty() {
        note += &format!(". WARNING: built around unverified geometry ({}); measure the real part before printing", names(&unsure));
    }
    note
}

/// The most and the least a quick look's cells are larger by.
const COARSEST: f64 = 8.0;
const FINEST_QUICK: f64 = 1.5;

/// How much larger to make the next quick look's cells, after one that took
/// `ms`: its triangles, and about its time, go by the square of them. Whole
/// halves, and with some give, so the picture doesn't shimmer from one to the
/// next.
fn next_coarser(coarser: f64, ms: f64) -> f64 {
    let want = coarser * (ms / QUICK_MS).sqrt();
    if ms < 1.3 * QUICK_MS && want > 0.6 * coarser {
        return coarser;
    }
    ((want * 2.0).ceil() / 2.0).clamp(2.0, COARSEST)
}

// ---- app side ----

/// Tells the worker, from any thread, to give up on regenerations nobody
/// wants any more. Outlives the worker it talks to.
#[derive(Clone, Default)]
pub struct Stopper(Arc<Mutex<Option<BufWriter<TcpStream>>>>);

impl Stopper {
    /// Give up on the regeneration numbered `id` and any before it.
    pub fn stop(&self, id: u64) {
        // A worker that's gone has nothing to stop.
        let _ = self.send(&Request::Stop(id));
    }

    fn send(&self, request: &Request) -> io::Result<()> {
        let mut writer = self.0.lock().unwrap_or_else(|e| e.into_inner());
        write_frame(writer.as_mut().ok_or(io::ErrorKind::NotConnected)?, request)
    }
}

/// The worker died mid-request (most likely an OCCT crash).
#[derive(Debug)]
pub struct Crashed;

pub struct KernelClient {
    child: Child,
    reader: BufReader<TcpStream>,
    /// Requests go out through this, between any stops.
    writer: Stopper,
}

impl KernelClient {
    fn spawn(writer: &Stopper) -> io::Result<KernelClient> {
        let listener = TcpListener::bind(("127.0.0.1", 0))?;
        let port = listener.local_addr()?.port();
        let mut child = Command::new(std::env::current_exe()?)
            .arg("kernel-worker")
            .arg(port.to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()?;
        // Wait for the worker to connect, but not forever.
        listener.set_nonblocking(true)?;
        let deadline = Instant::now() + Duration::from_secs(10);
        let stream = loop {
            match listener.accept() {
                Ok((stream, _)) => break stream,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    if Instant::now() > deadline || child.try_wait()?.is_some() {
                        let _ = child.kill();
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "kernel worker didn't start"));
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(e) => return Err(e),
            }
        };
        stream.set_nonblocking(false)?;
        let _ = stream.set_nodelay(true);
        *writer.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(BufWriter::new(stream.try_clone()?));
        Ok(KernelClient { child, reader: BufReader::new(stream), writer: writer.clone() })
    }

    fn call(&mut self, request: &Request) -> Result<Reply, Crashed> {
        if self.writer.send(request).is_err() {
            return Err(Crashed);
        }
        read_frame(&mut self.reader).map_err(|_| Crashed)
    }

    fn regen_once(&mut self, doc: &Document, want: Want) -> Result<RegenResult, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        let Want { base_marker, quick, id } = want;
        match self.call(&Request::Regen { doc: text, base_marker, quick, id })? {
            Reply::Regen { status, parts, part_faces, bodies, base, scene, coarse, stopped, errors } => {
                Ok(RegenResult { status, parts, part_faces, bodies, base, scene, coarse, stopped, errors })
            }
            _ => Err(Crashed),
        }
    }

    fn export(&mut self, doc: &Document, hidden: &[usize], path: &Path, include_parts: bool, how: &PrintAs) -> Result<Result<String, String>, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        match self.call(&Request::Export { doc: text, hidden: hidden.to_vec(), path: path.display().to_string(), include_parts, how: how.clone() })? {
            Reply::Export(result) => Ok(result),
            _ => Err(Crashed),
        }
    }

    fn overlaps(&mut self, doc: &Document, tolerance: f64) -> Result<Result<Overlaps, String>, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        match self.call(&Request::Overlaps { doc: text, tolerance })? {
            Reply::Overlaps(result) => Ok(result),
            _ => Err(Crashed),
        }
    }

    fn enclosure(&mut self, doc: &Document, task: &crate::enclosure::cli::Task, check: bool) -> Result<Result<Box<crate::enclosure::cli::Answer>, String>, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        match self.call(&Request::Enclosure { doc: text, task: task.clone(), check })? {
            Reply::Enclosure(result) => Ok(result),
            _ => Err(Crashed),
        }
    }

    fn mesh(&mut self, doc: &Document, task: &crate::mesh::Task) -> Result<Result<Box<crate::mesh::Answer>, String>, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        match self.call(&Request::Mesh { doc: text, task: task.clone() })? {
            Reply::Mesh(result) => Ok(result),
            _ => Err(Crashed),
        }
    }

    fn measure(&mut self, path: &Path) -> Result<Result<fission_parts::Measured, String>, Crashed> {
        match self.call(&Request::Measure { path: path.display().to_string() })? {
            Reply::Measure(result) => Ok(result),
            _ => Err(Crashed),
        }
    }
}

impl KernelClient {
    pub fn sweep(&mut self, doc: &Document, joint: &str, values: &[f64], tolerance: f64) -> Result<Result<fission_model::motion::Sweep, String>, Crashed> {
        let text = doc.to_ron().map_err(|_| Crashed)?;
        match self.call(&Request::Sweep { doc: text, joint: joint.into(), values: values.to_vec(), tolerance })? {
            Reply::Sweep(result) => Ok(result),
            _ => Err(Crashed),
        }
    }
}

impl Drop for KernelClient {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Owns the worker and survives its crashes.
pub struct Kernel {
    client: Option<KernelClient>,
    stopper: Stopper,
    /// Features found to crash the kernel: index plus a hash of the timeline
    /// up to and including it. Kernel results are deterministic, so a crasher
    /// stays skipped until something at or before it changes.
    crashers: Vec<(usize, u64)>,
}

fn prefix_hash(doc: &Document, index: usize) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let end = (index + 1).min(doc.features.len());
    ron::to_string(&doc.features[..end]).unwrap_or_default().hash(&mut h);
    h.finish()
}

const CRASH_MESSAGE: &str = "the geometry kernel crashed on this feature (an OpenCascade bug); it's skipped";

impl Kernel {
    pub fn new() -> Kernel {
        Kernel { client: None, stopper: Stopper::default(), crashers: Vec::new() }
    }

    /// A handle to stop regenerations by, usable while one is running.
    pub fn stopper(&self) -> Stopper {
        self.stopper.clone()
    }

    fn client(&mut self) -> Result<&mut KernelClient, String> {
        if self.client.is_none() {
            self.client = Some(KernelClient::spawn(&self.stopper).map_err(|e| format!("can't start the kernel worker: {e}"))?);
        }
        Ok(self.client.as_mut().unwrap())
    }

    /// Crashers that still apply to `doc`.
    fn active_crashers(&self, doc: &Document) -> Vec<usize> {
        self.crashers.iter().filter(|&&(i, h)| i < doc.features.len() && prefix_hash(doc, i) == h).map(|&(i, _)| i).collect()
    }

    /// `doc` with known crashers suppressed.
    fn safe_doc(&self, doc: &Document) -> Document {
        let mut d = doc.clone();
        for i in self.active_crashers(doc) {
            d.features[i].suppressed = true;
        }
        d
    }

    fn try_regen(&mut self, doc: &Document, want: Want) -> Result<RegenResult, Crashed> {
        let result = self.client().map_err(|_| Crashed)?.regen_once(doc, want);
        if result.is_err() {
            self.client = None; // dead; respawn next time
        }
        result
    }

    /// Regenerate in the worker. If it crashes, find the feature responsible
    /// (the shortest crashing timeline prefix), skip it, and try again.
    pub fn regenerate(&mut self, doc: &Document, base_marker: Option<usize>) -> Result<RegenResult, String> {
        self.regenerate_for(doc, Want { base_marker, ..Default::default() })
    }

    /// [`Kernel::regenerate`], perhaps quick, and by a number to stop it by.
    pub fn regenerate_for(&mut self, doc: &Document, want: Want) -> Result<RegenResult, String> {
        for _ in 0..8 {
            let safe = self.safe_doc(doc);
            match self.try_regen(&safe, want) {
                Ok(mut result) => {
                    for i in self.active_crashers(doc) {
                        if let Some(s) = result.status.get_mut(i) {
                            *s = FeatureStatus::Error(CRASH_MESSAGE.into());
                        }
                    }
                    return Ok(result);
                }
                Err(Crashed) => {
                    let culprit = self.find_crasher(&safe, want.base_marker)?;
                    log::warn!("kernel crashed on feature {culprit}; skipping it");
                    self.crashers.push((culprit, prefix_hash(doc, culprit)));
                }
            }
        }
        Err("the geometry kernel keeps crashing".into())
    }

    /// Binary search for the shortest prefix that crashes; its last feature is the culprit.
    fn find_crasher(&mut self, doc: &Document, base_marker: Option<usize>) -> Result<usize, String> {
        let end = doc.marker.min(doc.features.len());
        let crashes = |k: &mut Kernel, m: usize| {
            let mut d = doc.clone();
            d.marker = m;
            k.try_regen(&d, Want { base_marker: base_marker.map(|b| b.min(m)), ..Default::default() }).is_err()
        };
        if !crashes(self, end) {
            // Only the base model crashed; search over it instead.
            let base = base_marker.ok_or("the kernel crashed but no feature reproduces it")?;
            let mut d = doc.clone();
            d.marker = base;
            return self.find_crasher(&d, None);
        }
        let (mut ok, mut bad) = (0usize, end); // prefix `ok` works, prefix `bad` crashes
        while bad - ok > 1 {
            let mid = (ok + bad) / 2;
            if crashes(self, mid) {
                bad = mid;
            } else {
                ok = mid;
            }
        }
        Ok(bad - 1)
    }

    /// Sweep a joint for interference (see `Document::sweep_joint`).
    pub fn sweep(&mut self, doc: &Document, joint: &str, values: &[f64], tolerance: f64) -> Result<fission_model::motion::Sweep, String> {
        let safe = self.safe_doc(doc);
        match self.client()?.sweep(&safe, joint, values, tolerance) {
            Ok(result) => result,
            Err(Crashed) => {
                self.client = None;
                Err("the geometry kernel crashed while checking interference".into())
            }
        }
    }

    /// Which bodies of the design run into each other as built.
    pub fn overlaps(&mut self, doc: &Document, tolerance: f64) -> Result<Overlaps, String> {
        let safe = self.safe_doc(doc);
        match self.client()?.overlaps(&safe, tolerance) {
            Ok(result) => result,
            Err(Crashed) => {
                self.client = None;
                Err("the geometry kernel crashed while checking interference".into())
            }
        }
    }

    /// Make a case round the design's parts, or one step of one.
    pub fn enclosure(&mut self, doc: &Document, task: &crate::enclosure::cli::Task, check: bool) -> Result<crate::enclosure::cli::Answer, String> {
        match self.client()?.enclosure(doc, task, check) {
            Ok(result) => result.map(|a| *a),
            Err(Crashed) => {
                self.client = None;
                Err("the geometry kernel crashed while making the case".into())
            }
        }
    }

    /// Hollow a mesh, or see whether parts fit in it.
    pub fn mesh(&mut self, doc: &Document, task: &crate::mesh::Task) -> Result<crate::mesh::Answer, String> {
        match self.client()?.mesh(doc, task) {
            Ok(result) => result.map(|a| *a),
            Err(Crashed) => {
                self.client = None;
                Err("the geometry kernel crashed while working on the mesh".into())
            }
        }
    }

    /// The box round a STEP file's geometry.
    pub fn measure(&mut self, path: &Path) -> Result<fission_parts::Measured, String> {
        match self.client()?.measure(path) {
            Ok(result) => result,
            Err(Crashed) => {
                self.client = None;
                Err("this file crashes the geometry kernel (an OpenCascade bug)".into())
            }
        }
    }

    /// Export the design's scene, or without one its bodies not in
    /// `hidden`; a line on what was written. Library parts are left out
    /// unless `include_parts`.
    pub fn export(&mut self, doc: &Document, hidden: &[usize], path: &Path, include_parts: bool, how: &PrintAs) -> Result<String, String> {
        let safe = self.safe_doc(doc);
        match self.client()?.export(&safe, hidden, path, include_parts, how) {
            Ok(result) => result,
            Err(Crashed) => {
                self.client = None;
                Err("the geometry kernel crashed while exporting".into())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball with a bore, its field cells `cell` mm.
    fn scene(radius: f64, cell: f64) -> String {
        format!(
            r#"(name: "B", marker: 1, features: [(name: "Bore", kind: Extrude(
                sketch: Circle(plane: XY, offset: -50, center: (0, 0), radius: 3), distance: 100, symmetric: false, operation: NewBody))],
            scene: Some((cell: {cell}, root: Cut(from: Field(shape: Sphere(center: (0, 0, 0), radius: {radius})), tools: [Body("Bore")]))))"#
        )
    }

    fn regen(worker: &mut Worker, doc: &str, quick: bool, id: u64) -> (Vec<MeshBody>, bool, bool) {
        match worker.regen(doc, Want { base_marker: None, quick, id }) {
            Reply::Regen { scene, coarse, stopped, errors, .. } => {
                assert!(errors.is_empty(), "{errors:?}");
                (scene, coarse, stopped)
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn a_quick_look_is_coarse_and_a_fine_scene_is_kept() {
        let mut worker = Worker::new(Default::default());
        let triangles = |s: &Vec<MeshBody>| s[0].mesh.triangle_count();
        let (quick, coarse, _) = regen(&mut worker, &scene(20.0, 0.5), true, 1);
        assert!(coarse);
        let (fine, coarse, _) = regen(&mut worker, &scene(20.0, 0.5), false, 2);
        assert!(!coarse && triangles(&fine) > 4 * triangles(&quick), "{} vs {}", triangles(&fine), triangles(&quick));
        // Back at a design whose fine scene is still there, that's shown at once.
        let (again, coarse, _) = regen(&mut worker, &scene(20.0, 0.5), true, 3);
        assert!(!coarse && triangles(&again) == triangles(&fine));
        // The quick one is the same shape to within its cells.
        let volume = |s: &Vec<MeshBody>| s[0].mesh.volume;
        assert!((volume(&quick) / volume(&fine) - 1.0).abs() < 0.02);
    }

    #[test]
    fn a_quick_look_does_not_tear_a_thin_wall() {
        // A 1.6 mm wall no shell says is one: a ball less a smaller ball.
        let doc = |r: f64| {
            let hollow = format!("Cut(from: Field(shape: Sphere(center: (0, 0, 0), radius: {r})), tools: [Field(shape: Sphere(center: (0, 0, 0), radius: {}))])", r - 1.6);
            scene(r, 0.4).replace(&format!("Field(shape: Sphere(center: (0, 0, 0), radius: {r}))"), &hollow)
        };
        let mut worker = Worker::new(Default::default());
        regen(&mut worker, &doc(20.0), false, 1);
        let whole = worker.topology.clone();
        worker.coarser = 8.0;
        let (quick, coarse, _) = regen(&mut worker, &doc(21.0), true, 2);
        assert!(coarse && worker.topology == whole && worker.roomiest < 8.0);
        let wall = 4.0 / 3.0 * std::f64::consts::PI * (21f64.powi(3) - 19.4f64.powi(3));
        let volume = quick[0].mesh.volume;
        assert!((volume / wall - 1.0).abs() < 0.06, "{volume} vs {wall}");
    }

    #[test]
    fn a_body_that_is_only_measured_still_refreshes_the_scene() {
        // The bore isn't cut out: the ball keeps 2 mm away from it.
        let doc = |radius: f64| scene(20.0, 1.0).replace("tools: [Body(\"Bore\")]", "tools: [Grow(node: Body(\"Bore\"), by: 2)]").replace("radius: 3)", &format!("radius: {radius})"));
        let mut worker = Worker::new(Default::default());
        let volume = |s: Vec<MeshBody>| s[0].mesh.volume;
        let first = volume(regen(&mut worker, &doc(3.0), false, 1).0);
        let wider = volume(regen(&mut worker, &doc(6.0), false, 2).0);
        assert!(wider < 0.9 * first, "{first} then {wider}");
        // And it stays on show beside the scene.
        let design = Document::from_ron(&doc(3.0)).unwrap();
        let body = |name: &str, created_by| MeshBody { name: name.into(), created_by, mesh: Mesh::default(), part: None };
        let shown = scene_display(&design, vec![body("Body1", 0)], vec![body("Scene", SCENE_BODY)]);
        assert_eq!(shown.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(), ["Scene", "Body1"]);
    }

    #[test]
    fn a_stale_regeneration_is_dropped_while_it_runs() {
        let stopped = Arc::new(AtomicU64::new(0));
        let theirs = stopped.clone();
        // Cells fine enough that it would run for many seconds.
        let (send, started) = mpsc::channel();
        let job = std::thread::spawn(move || {
            let mut worker = Worker::new(theirs);
            regen(&mut worker, &scene(20.0, 2.0), false, 6);
            send.send(()).unwrap();
            let t = Instant::now();
            let (shown, _, stopped) = regen(&mut worker, &scene(60.0, 0.05), false, 7);
            assert!(stopped && shown.is_empty());
            let took = t.elapsed();
            // The next one isn't affected.
            let (next, _, stopped) = regen(&mut worker, &scene(20.0, 1.0), true, 8);
            assert!(!next.is_empty() && !stopped);
            took
        });
        started.recv().unwrap();
        std::thread::sleep(Duration::from_millis(150));
        stopped.fetch_max(7, Ordering::Relaxed);
        let took = job.join().unwrap();
        assert!(took < Duration::from_secs(3), "took {took:?} to stop");
    }

    #[test]
    fn quick_cells_follow_the_time_they_take() {
        assert_eq!(next_coarser(3.0, 60.0), 3.0, "near enough is left alone");
        assert_eq!(next_coarser(3.0, 280.0), 6.0);
        assert_eq!(next_coarser(3.0, 5000.0), 8.0);
        assert_eq!(next_coarser(6.0, 7.0), 2.0);
    }

    /// What dragging a knob feels like: `KNOB=wrist SCENE=... cargo test
    /// --release -p fission-app drag_timing -- --ignored --nocapture`
    #[test]
    #[ignore = "a measurement, not a check"]
    fn drag_timing() {
        let file = std::env::var("SCENE").unwrap_or(format!("{}/../../docs/examples/claybox-deck.fission", env!("CARGO_MANIFEST_DIR")));
        let name = std::env::var("KNOB").unwrap_or("wrist".into());
        let mut doc = Document::from_ron(&std::fs::read_to_string(file).unwrap()).unwrap();
        doc.apply_expressions();
        let knob = doc.knob(&name).unwrap();
        let mut worker = Worker::new(Default::default());
        let mut run = |quick: bool| {
            let mut times = Vec::new();
            for i in 0..=8 {
                doc.set_knob(&name, &format!("{}", knob.min + (knob.max - knob.min) * (i as f64 + quick as u8 as f64 / 2.0) / 9.0)).unwrap();
                let text = doc.to_ron().unwrap();
                let t = Instant::now();
                let reply = worker.regen(&text, Want { quick, ..Default::default() });
                let mut wire = Vec::new();
                write_frame(&mut wire, &reply).unwrap();
                let _: Reply = read_frame(&mut wire.as_slice()).unwrap();
                times.push(t.elapsed().as_secs_f64() * 1e3);
            }
            times.remove(0);
            times.sort_by(f64::total_cmp);
            (times[times.len() / 2], times[times.len() - 1])
        };
        let ((fine, fine_worst), (quick, worst)) = (run(false), run(true));
        println!("{name}: quick look {quick:.0} ms (worst {worst:.0}), fine {fine:.0} ms (worst {fine_worst:.0}), cells x{}", worker.coarser);
    }
}
