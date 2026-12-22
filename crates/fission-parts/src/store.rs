//! The library's folder: one folder per part, holding the file as fetched,
//! its manifest (`part.ron`) and a thumbnail (`thumbnail.png`).

use std::cell::RefCell;
use std::path::{Path, PathBuf};

use crate::{hash, Manifest};

thread_local! {
    static ROOT: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
}

/// Run `f` with the library in `root` on this thread, wherever the
/// environment says it is (for tests, which share a process).
pub fn with_root<T>(root: &Path, f: impl FnOnce() -> T) -> T {
    let before = ROOT.with(|r| r.replace(Some(root.into())));
    let out = f();
    ROOT.with(|r| r.replace(before));
    out
}

fn dir_from(var: &str, home: &str) -> Option<PathBuf> {
    // The XDG spec: relative paths there are to be ignored.
    let set = std::env::var_os(var).map(PathBuf::from).filter(|p| p.is_absolute());
    set.or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(home)))
}

/// The parts on this machine.
#[derive(Clone, Debug)]
pub struct Library {
    root: PathBuf,
}

/// A part in the library.
#[derive(Clone, Debug)]
pub struct Part {
    pub dir: PathBuf,
    pub manifest: Manifest,
}

impl Part {
    pub fn file(&self) -> PathBuf {
        self.dir.join(&self.manifest.file)
    }

    pub fn thumbnail(&self) -> PathBuf {
        self.dir.join("thumbnail.png")
    }

    /// The hash of the file as it is on disk now.
    pub fn hash_now(&self) -> Result<String, String> {
        let file = self.file();
        std::fs::read(&file).map(|b| hash(&b)).map_err(|e| format!("can't read {}: {e}", file.display()))
    }
}

/// What adding a file came to.
#[derive(Clone, Debug)]
pub enum Added {
    New(Part),
    /// The same file is there already, perhaps under another id.
    Already(Part),
}

impl Added {
    pub fn part(&self) -> &Part {
        match self {
            Added::New(p) | Added::Already(p) => p,
        }
    }
}

impl Library {
    pub fn at(root: impl Into<PathBuf>) -> Library {
        Library { root: root.into() }
    }

    /// `$FISSION_PARTS`, else `$XDG_DATA_HOME/fission/parts`, else
    /// `~/.local/share/fission/parts`.
    pub fn open() -> Library {
        let root = ROOT
            .with(|r| r.borrow().clone())
            .or_else(|| std::env::var_os("FISSION_PARTS").filter(|v| !v.is_empty()).map(PathBuf::from))
            .or_else(|| dir_from("XDG_DATA_HOME", ".local/share").map(|d| d.join("fission/parts")));
        Library { root: root.unwrap_or_else(|| "fission-parts".into()) }
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    /// Where things that can be made again go (source listings, meshes):
    /// `.cache` in a library named by hand, else `$XDG_CACHE_HOME/fission/parts`.
    pub fn cache(&self) -> PathBuf {
        let own = ROOT.with(|r| r.borrow().is_some()) || std::env::var_os("FISSION_PARTS").is_some_and(|v| !v.is_empty());
        match dir_from("XDG_CACHE_HOME", ".cache").filter(|_| !own) {
            Some(d) => d.join("fission/parts"),
            None => self.root.join(".cache"),
        }
    }

    fn dir(&self, id: &str) -> Result<PathBuf, String> {
        // An id is a folder name, and may come from a design somebody sent.
        if id.is_empty() || crate::slug(id) != id {
            return Err(format!("'{id}' isn't a part id (lower-case letters, digits and dashes)"));
        }
        Ok(self.root.join(id))
    }

    /// The part `id`; None if it isn't here.
    pub fn get(&self, id: &str) -> Result<Option<Part>, String> {
        let dir = self.dir(id)?;
        let path = dir.join("part.ron");
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(format!("can't read {}: {e}", path.display())),
        };
        let manifest = Manifest::from_ron(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        if manifest.id != id {
            return Err(format!("{}: its id is '{}', not its folder's name", path.display(), manifest.id));
        }
        if !plain_name(&manifest.file) {
            return Err(format!("{}: '{}' isn't a file name", path.display(), manifest.file));
        }
        Ok(Some(Part { dir, manifest }))
    }

    /// The part a design means: `id`, unless the file it was made with
    /// (by hash) is here under another name.
    pub fn find(&self, id: &str, sha256: &str) -> Result<Option<Part>, String> {
        let named = self.get(id)?;
        if sha256.is_empty() || named.as_ref().is_some_and(|p| p.manifest.sha256 == sha256) {
            return Ok(named);
        }
        Ok(self.with_hash(sha256).or(named))
    }

    /// [`Library::get`], with a message saying what to do when it isn't here.
    pub fn need(&self, id: &str) -> Result<Part, String> {
        self.get(id)?.ok_or_else(|| {
            format!("no part '{id}' in the library ({}); find it with: fission-app parts search {}", self.root.display(), crate::quoted(id))
        })
    }

    /// Every part, by id, and what is wrong with the ones that can't be read.
    pub fn list(&self) -> (Vec<Part>, Vec<String>) {
        let (mut parts, mut problems) = (Vec::new(), Vec::new());
        let entries = match std::fs::read_dir(&self.root) {
            Ok(entries) => entries,
            // Nothing added yet.
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return (parts, problems),
            Err(e) => return (parts, vec![format!("can't read {}: {e}", self.root.display())]),
        };
        let mut ids: Vec<String> = entries.flatten().filter(|e| e.path().is_dir()).filter_map(|e| e.file_name().into_string().ok()).collect();
        ids.sort();
        for id in ids.into_iter().filter(|id| !id.starts_with('.')) {
            match self.get(&id) {
                Ok(Some(part)) => parts.push(part),
                Ok(None) => {}
                Err(e) => problems.push(e),
            }
        }
        (parts, problems)
    }

    /// The part made from the file with this hash.
    pub fn with_hash(&self, sha256: &str) -> Option<Part> {
        self.list().0.into_iter().find(|p| p.manifest.sha256 == sha256)
    }

    /// Save `step` as a new part. The same file twice stays one part, but
    /// takes on the new names it was given. A different file under an id
    /// that is taken is refused.
    pub fn add(&self, manifest: Manifest, step: &[u8]) -> Result<Added, String> {
        let mut manifest = Manifest { sha256: hash(step), ..manifest };
        manifest.points.check()?;
        if let Some(mut part) = self.with_hash(&manifest.sha256) {
            let known = |m: &Manifest, name: &str| {
                m.name.eq_ignore_ascii_case(name) || m.id == name || m.aliases.iter().any(|a| a.eq_ignore_ascii_case(name))
            };
            let fresh: Vec<String> = manifest.aliases.drain(..).filter(|a| !known(&part.manifest, a)).collect();
            if !fresh.is_empty() {
                part.manifest.aliases.extend(fresh);
                self.save(&part.manifest)?;
            }
            return Ok(Added::Already(part));
        }
        let dir = self.dir(&manifest.id)?;
        if dir.exists() {
            return Err(format!("the library already has a different '{0}'; give this one another --id, or remove that one first: fission-app parts remove {0}", manifest.id));
        }
        if !plain_name(&manifest.file) {
            return Err(format!("'{}' isn't a file name", manifest.file));
        }
        // Written beside it and moved into place, so a part is there whole
        // or not at all.
        let io = |e: std::io::Error| format!("can't save {}: {e}", dir.display());
        let making = self.root.join(format!(".new-{}-{}", manifest.id, std::process::id()));
        let _ = std::fs::remove_dir_all(&making);
        std::fs::create_dir_all(&making).map_err(io)?;
        let saved = std::fs::write(making.join(&manifest.file), step)
            .and_then(|()| std::fs::write(making.join("part.ron"), manifest.to_ron()))
            .and_then(|()| std::fs::rename(&making, &dir));
        if let Err(e) = saved {
            let _ = std::fs::remove_dir_all(&making);
            return Err(io(e));
        }
        Ok(Added::New(Part { dir, manifest }))
    }

    /// Write a part's manifest over the one it has.
    pub fn save(&self, manifest: &Manifest) -> Result<(), String> {
        manifest.points.check()?;
        let dir = self.dir(&manifest.id)?;
        let (path, making) = (dir.join("part.ron"), dir.join(".part.ron.new"));
        std::fs::write(&making, manifest.to_ron()).and_then(|()| std::fs::rename(&making, &path)).map_err(|e| format!("can't write {}: {e}", path.display()))
    }

    /// Delete a part's folder.
    pub fn remove(&self, id: &str) -> Result<Part, String> {
        let part = self.need(id)?;
        std::fs::remove_dir_all(&part.dir).map_err(|e| format!("can't remove {}: {e}", part.dir.display()))?;
        Ok(part)
    }
}

/// A file name and nothing more: no folders, not hidden.
fn plain_name(name: &str) -> bool {
    !name.is_empty() && !name.starts_with('.') && !name.contains(['/', '\\', '\0'])
}
