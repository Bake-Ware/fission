//! Meshes from files in a design ([`FeatureKind::ImportMesh`]): finding the
//! file again, and putting it where it goes.
//!
//! A design names the file and records its SHA-256. A copy goes in this
//! machine's own store under that hash as well, so a design still opens when
//! the file is moved, renamed or saved over. Whichever is used, the hash says
//! whether it is the mesh the design was made with, and if not, the design
//! says so.
//!
//! [`FeatureKind::ImportMesh`]: crate::FeatureKind::ImportMesh

use std::cell::RefCell;
use std::path::{Path, PathBuf};

use fission_kernel::{Kernel, MeshReport, Vec3};
use fission_parts::Placement;

use crate::meshfile::{self, extension};
use crate::{Document, FeatureKind};

thread_local! {
    static STORE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
    /// Hashes of files by path, size and time: a large one takes a while.
    static HASHED: RefCell<Vec<(PathBuf, Stamp, String)>> = const { RefCell::new(Vec::new()) };
}

type Stamp = (u64, Option<std::time::SystemTime>);

/// Run `f` with the store in `root` on this thread (for tests).
pub fn with_store<T>(root: &Path, f: impl FnOnce() -> T) -> T {
    let before = STORE.with(|r| r.replace(Some(root.into())));
    let out = f();
    STORE.with(|r| r.replace(before));
    out
}

/// Where copies of the meshes in designs are kept: `$FISSION_MESHES`, else
/// `$XDG_DATA_HOME/fission/meshes`, else `~/.local/share/fission/meshes`.
pub fn store() -> PathBuf {
    let set = |var: &str| std::env::var_os(var).map(PathBuf::from).filter(|p| p.is_absolute());
    STORE
        .with(|r| r.borrow().clone())
        .or_else(|| set("FISSION_MESHES"))
        .or_else(|| set("XDG_DATA_HOME").or_else(|| set("HOME").map(|h| h.join(".local/share"))).map(|d| d.join("fission/meshes")))
        .unwrap_or_else(|| "fission-meshes".into())
}

fn stamp(path: &Path) -> Option<Stamp> {
    std::fs::metadata(path).ok().filter(|m| m.is_file()).map(|m| (m.len(), m.modified().ok()))
}

/// A file's SHA-256.
pub fn hash(path: &Path) -> Result<String, String> {
    let stamp = stamp(path);
    let known = HASHED.with_borrow(|h| h.iter().find(|(p, s, _)| p == path && Some(*s) == stamp).map(|(.., sha)| sha.clone()));
    if let Some(sha) = known {
        return Ok(sha);
    }
    let sha = fission_parts::hash(&meshfile::load(path)?);
    if let Some(stamp) = stamp {
        HASHED.with_borrow_mut(|h| {
            h.retain(|(p, ..)| p != path);
            h.push((path.into(), stamp, sha.clone()));
        });
    }
    Ok(sha)
}

/// Whether text can be a hash, and so a file's name in the store.
fn is_hash(sha256: &str) -> bool {
    sha256.len() == 64 && sha256.bytes().all(|b| b.is_ascii_hexdigit())
}

/// Where the store keeps the file `path` with this hash.
fn copy_of(path: &str, sha256: &str) -> Option<PathBuf> {
    is_hash(sha256).then(|| store().join(format!("{}.{}", sha256.to_ascii_lowercase(), extension(Path::new(path)))))
}

/// Put a copy of a mesh file in the store, and say what its hash is.
pub fn keep(path: &Path) -> Result<String, String> {
    let sha = hash(path)?;
    let copy = copy_of(&path.to_string_lossy(), &sha).ok_or("no hash")?;
    if stamp(&copy).map(|s| s.0) == stamp(path).map(|s| s.0) {
        return Ok(sha);
    }
    let no = |e: std::io::Error| format!("can't keep a copy in {}: {e}", store().display());
    std::fs::create_dir_all(store()).map_err(no)?;
    // Whole or not at all.
    let making = store().join(format!(".new-{}-{sha}", std::process::id()));
    std::fs::copy(path, &making).and_then(|_| std::fs::rename(&making, &copy)).map_err(|e| {
        let _ = std::fs::remove_file(&making);
        no(e)
    })?;
    Ok(sha)
}

/// What a design's mesh depends on that isn't in the design, for telling
/// whether an earlier build is still good.
pub(crate) fn state(path: &str, sha256: &str) -> [Option<Stamp>; 2] {
    [stamp(Path::new(path)), copy_of(path, sha256).and_then(|c| stamp(&c))]
}

/// The file a design means by `path` and `sha256`, its hash, and what there
/// is to say about it. `from` says where it can be had again.
pub fn find(path: &str, sha256: &str, from: &str) -> Result<(PathBuf, String, Option<String>), String> {
    let named = PathBuf::from(path);
    let there = if stamp(&named).is_some() { Some(hash(&named)) } else { None };
    if let Some(Ok(sha)) = &there {
        if sha256.is_empty() {
            return Ok((named, sha.clone(), Some(format!("this design doesn't record which file it was made with ({sha} now)"))));
        }
        if sha.eq_ignore_ascii_case(sha256) {
            return Ok((named, sha.clone(), None));
        }
    }
    let copy = copy_of(path, sha256).filter(|c| hash(c).is_ok_and(|h| h.eq_ignore_ascii_case(sha256)));
    match (there, copy) {
        (Some(Ok(_)), Some(copy)) => Ok((copy, sha256.into(), Some(format!("{path} has changed since it was put in this design, so the copy kept from then is used. To take the new one: fission-app mesh find <design> {}", fission_parts::quoted(path))))),
        (None, Some(copy)) => Ok((copy, sha256.into(), Some(format!("{path} is missing, so the copy of it kept on this machine is used")))),
        (Some(Ok(sha)), None) => Ok((named, sha, Some(format!("{path} isn't the file this design was made with (its hash is different), and there is no copy of that one; check that it is what you want, then accept it with: fission-app mesh find <design> {}", fission_parts::quoted(path))))),
        (Some(Err(e)), _) => Err(e),
        (None, None) => {
            let from = if from.is_empty() { "wherever it came from".into() } else { from.to_string() };
            Err(format!("the mesh file {path} is missing, and there is no copy of it on this machine. Get it again from {from}, then: fission-app mesh find <design> <file>{}", if sha256.is_empty() { String::new() } else { format!(" (its SHA-256 is {sha256})") }))
        }
    }
}

/// A mesh from a file as a body: read, mended, grown `scale` times, turned
/// about X, then Y, then Z, and put with its file's origin at `at`, or if it
/// is to `stand`, with the middle of its underside there.
#[allow(clippy::too_many_arguments)]
pub(crate) fn body<K: Kernel>(kernel: &K, path: &str, sha256: &str, from: &str, scale: f64, turn: Vec3, at: Vec3, stand: bool, anyway: bool, warning: &mut Option<String>) -> Result<K::Solid, String> {
    if !(scale > 0.0 && scale.is_finite()) {
        return Err("a mesh's scale must be more than 0".into());
    }
    let (file, sha, note) = find(path, sha256, from)?;
    let (solid, report) = mesh(kernel, &file, &sha, anyway)?;
    let mut notes: Vec<String> = note.into_iter().collect();
    if let Some(why) = &report.too_open {
        notes.push(format!("this mesh is too open to trust: {why}. It is used all the same, as asked; check a section"));
    }
    if let Some(off) = report.reskinned {
        notes.push(format!("its crossing shells couldn't be joined as they are, so it was given a new skin, up to {:.2} mm off", off * scale));
    }
    if !notes.is_empty() {
        *warning = Some(notes.join(". "));
    }
    let solid = if scale == 1.0 { solid } else { kernel.scale(&solid, [0.0; 3], scale) };
    let way = Placement::new([0.0; 3], turn);
    let solid = kernel.place(&solid, way.turn, way.by);
    let by = if stand {
        let (lo, hi) = kernel.bounds(&solid).map_err(|e| e.to_string())?.ok_or("the mesh is empty")?;
        [at[0] - (lo[0] + hi[0]) / 2.0, at[1] - (lo[1] + hi[1]) / 2.0, at[2] - lo[2]]
    } else {
        at
    };
    Ok(if by == [0.0; 3] { solid } else { kernel.translate(&solid, by) })
}

/// A mesh file as the kernel has it, in its own place and size.
pub fn mesh<K: Kernel>(kernel: &K, file: &Path, sha256: &str, anyway: bool) -> Result<(K::Solid, MeshReport), String> {
    // The kind is part of what a file means, and so of its name.
    let name = format!("{sha256}.{}", extension(file));
    kernel.mesh_body(&name, anyway, &mut || Ok(meshfile::read(file)?.soup)).map_err(|e| match e {
        fission_kernel::KernelError::Operation { reason, .. } if reason.starts_with("it is too open") => format!("{reason}. Mend it in a mesh editor, or take it as it is with this mesh's 'anyway'"),
        e => e.to_string(),
    })
}

impl Document {
    /// A design as its file `at` has it, with the mesh files that names from
    /// its folder named in full, so it can be built from anywhere.
    pub fn read_from(at: &Path, text: &str) -> Result<Document, crate::DocError> {
        let folder = std::path::absolute(at).ok().and_then(|p| p.parent().map(PathBuf::from)).unwrap_or_default();
        let mut doc = Document::from_ron(text)?;
        doc.each_mesh(|path| {
            if Path::new(path.as_str()).is_relative() {
                *path = folder.join(path.as_str()).to_string_lossy().into_owned();
            }
        });
        Ok(doc)
    }

    /// The text of the design for the file `at`: mesh files in that folder,
    /// or below it, are named from there, so it can be moved or sent whole.
    pub fn written_to(&self, at: &Path) -> Result<String, crate::DocError> {
        let mut doc = self.clone();
        let folder = at.parent().unwrap_or(Path::new("")).to_path_buf();
        doc.each_mesh(|path| *path = named_from(&folder, Path::new(path.as_str())));
        doc.to_ron()
    }

    pub fn has_meshes(&self) -> bool {
        self.features.iter().any(|f| matches!(f.kind, FeatureKind::ImportMesh { .. }))
    }

    fn each_mesh(&mut self, mut f: impl FnMut(&mut String)) {
        for feature in &mut self.features {
            if let FeatureKind::ImportMesh { path, .. } = &mut feature.kind {
                f(path);
            }
        }
    }
}

/// How a design in `folder` names `file`: from there if it is under it.
fn named_from(folder: &Path, file: &Path) -> String {
    let full = |p: &Path| p.canonicalize().unwrap_or_else(|_| p.into());
    let folder = if folder.as_os_str().is_empty() { Path::new(".") } else { folder };
    let name = file.strip_prefix(folder).map(PathBuf::from).or_else(|_| full(file).strip_prefix(full(folder)).map(PathBuf::from));
    name.unwrap_or_else(|_| if file.is_absolute() { file.into() } else { full(file) }).to_string_lossy().into_owned()
}
