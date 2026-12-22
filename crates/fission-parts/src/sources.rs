//! Places parts can be listed and fetched from, one file at a time.
//!
//! - `maker`: files on makers' own sites that Fission knows of
//!   (`makers.ron`): only their addresses and facts about them.
//! - `kicad`: KiCad's 3D models, a public GitLab repository.
//! - `adafruit`: Adafruit's CAD parts, a public GitHub repository.

use std::path::Path;
use std::sync::Mutex;
use std::time::{Duration, SystemTime};

use serde::{Deserialize, Serialize};

use crate::fetch::{download, url_path, Step};
use crate::search::{rank, score, Hit};
use crate::{Http, Points, Trust};

/// A listed file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Item {
    /// What names it in its source (a path, or an id).
    pub key: String,
    pub name: String,
    pub category: String,
}

/// A fetched file and what its source says of it.
#[derive(Clone, Debug)]
pub struct Fetched {
    pub step: Step,
    /// The id it asks for, or empty.
    pub id: String,
    pub name: String,
    pub aliases: Vec<String>,
    pub maker: String,
    pub category: String,
    pub license: String,
    pub trust: Trust,
    pub notes: String,
    pub points: Points,
}

pub trait Source: Sync {
    /// Its name, as hits start with it: `kicad`.
    fn name(&self) -> &'static str;
    fn trust(&self) -> Trust;
    /// Everything it has. None: it needs no fetching, see [`Source::own`].
    fn list(&self, http: &dyn Http) -> Result<Vec<Item>, String>;
    /// Fetch the file `key` names.
    fn fetch(&self, http: &dyn Http, key: &str) -> Result<Fetched, String>;
    /// Whether the listing is worth keeping on disk.
    fn remote(&self) -> bool {
        true
    }
    /// Hits of its own in `items`; by default ranked by name and category.
    fn find(&self, items: &[Item], query: &str) -> Vec<Hit> {
        items
            .iter()
            .filter_map(|item| {
                let score = score(query, &[&item.name], &[&item.category, self.name()]);
                (score > 0).then(|| self.hit(item, String::new(), score))
            })
            .collect()
    }
    fn hit(&self, item: &Item, maker: String, score: u32) -> Hit {
        Hit {
            hit: format!("{}:{}", self.name(), item.key),
            name: item.name.clone(),
            maker,
            category: item.category.clone(),
            place: self.name().into(),
            trust: self.trust(),
            verified: self.trust().verified(),
            score,
        }
    }
}

pub fn all() -> Vec<Box<dyn Source>> {
    vec![Box::new(Makers), Box::new(Kicad), Box::new(Adafruit)]
}

/// Whether `text` is a hit a source can fetch, by how it starts.
pub fn is_hit(text: &str) -> bool {
    all().iter().any(|s| text.strip_prefix(s.name()).is_some_and(|rest| rest.starts_with(':')))
}

/// Fetch a hit (`kicad:Module.3dshapes/RaspberryPi_Pico.step`).
pub fn fetch(sources: &[Box<dyn Source>], http: &dyn Http, hit: &str) -> Result<Fetched, String> {
    let (name, key) = hit.split_once(':').unwrap_or((hit, ""));
    let source = sources.iter().find(|s| s.name() == name && !key.is_empty()).ok_or_else(|| {
        let names: Vec<String> = sources.iter().map(|s| format!("{}:...", s.name())).collect();
        format!("'{hit}' isn't something to get (it is one of {}); a file or a URL goes in with: fission-app parts add", names.join(", "))
    })?;
    source.fetch(http, key)
}

/// How long a listing is used before it is fetched again.
const FRESH: Duration = Duration::from_secs(30 * 24 * 3600);

/// The source's listing: from the cache while that is fresh, else fetched
/// and kept. When it can't be fetched an old one is used, and the second
/// value says so.
fn listing(source: &dyn Source, http: &dyn Http, cache: &Path, refresh: bool) -> Result<(Vec<Item>, Option<String>), String> {
    if !source.remote() {
        return Ok((source.list(http)?, None));
    }
    let path = cache.join(format!("listing-{}.json", source.name()));
    let kept = || std::fs::read(&path).ok().and_then(|b| serde_json::from_slice::<Vec<Item>>(&b).ok());
    let age = std::fs::metadata(&path).and_then(|m| m.modified()).ok().map(|t| SystemTime::now().duration_since(t).unwrap_or_default());
    if !refresh && age.is_some_and(|a| a < FRESH) {
        if let Some(items) = kept() {
            return Ok((items, None));
        }
    }
    match source.list(http) {
        Ok(items) => {
            // Only a convenience: without it the next search fetches again.
            let text = serde_json::to_vec(&items).map_err(|e| e.to_string())?;
            let _ = std::fs::create_dir_all(cache).and_then(|()| std::fs::write(&path, text));
            Ok((items, None))
        }
        Err(e) => match kept() {
            Some(items) => {
                let days = age.unwrap_or_default().as_secs() / 86_400;
                Ok((items, Some(format!("{}: {e}; searched its listing from {days} day(s) ago", source.name()))))
            }
            None => Err(format!("{}: {e}", source.name())),
        },
    }
}

/// What every source has for `query`, best first, and what went wrong with
/// the ones that couldn't be searched.
pub fn search(sources: &[Box<dyn Source>], http: &dyn Http, cache: &Path, query: &str, refresh: bool) -> (Vec<Hit>, Vec<String>) {
    let found = Mutex::new((Vec::new(), Vec::new()));
    std::thread::scope(|s| {
        for source in sources {
            let found = &found;
            s.spawn(move || {
                let got = listing(source.as_ref(), http, cache, refresh).map(|(items, note)| (source.find(&items, query), note));
                let mut found = found.lock().unwrap();
                match got {
                    Ok((hits, note)) => {
                        found.0.extend(hits);
                        found.1.extend(note);
                    }
                    Err(e) => found.1.push(e),
                }
            });
        }
    });
    let (mut hits, mut problems) = found.into_inner().unwrap();
    // The maker's own file before a copy of it.
    for hit in &mut hits {
        hit.score += if hit.verified { 1000 } else { 0 };
    }
    rank(&mut hits);
    problems.sort();
    (hits, problems)
}

fn is_step(path: &str) -> bool {
    let p = path.to_ascii_lowercase();
    p.ends_with(".step") || p.ends_with(".stp")
}

/// "a/b/Some_Part.step" as "Some Part".
fn title(path: &str) -> String {
    let file = path.rsplit('/').next().unwrap_or(path);
    let stem = file.rsplit_once('.').map_or(file, |(s, _)| s);
    stem.replace('_', " ")
}

/// Refuse a key that would leave the source's own folder.
fn inside(key: &str) -> Result<(), String> {
    if key.split('/').any(|p| p.is_empty() || p == "." || p == "..") || !is_step(key) {
        return Err(format!("'{key}' isn't a STEP file in this source"));
    }
    Ok(())
}

// ---- KiCad ----

pub struct Kicad;

const KICAD_API: &str = "https://gitlab.com/api/v4/projects/kicad%2Flibraries%2Fkicad-packages3D";

/// An entry of a GitLab or GitHub file tree.
#[derive(Deserialize)]
struct TreeEntry {
    path: String,
    #[serde(rename = "type")]
    kind: String,
}

impl Kicad {
    fn item(path: String) -> Item {
        let category = path.split('/').next().unwrap_or("").trim_end_matches(".3dshapes").replace('_', " ");
        Item { name: title(&path), category, key: path }
    }

    fn page(http: &dyn Http, page: u32) -> Result<crate::Response, String> {
        let url = format!("{KICAD_API}/repository/tree?recursive=true&per_page=100&page={page}");
        // One slow page of many shouldn't lose the listing: ask once more.
        http.get(&url)
            .or_else(|_| http.get(&url))
            .map_err(|e| format!("can't reach gitlab.com: {e}"))?
            .ok("gitlab.com")
    }
}

impl Source for Kicad {
    fn name(&self) -> &'static str {
        "kicad"
    }

    fn trust(&self) -> Trust {
        Trust::Curated
    }

    fn list(&self, http: &dyn Http) -> Result<Vec<Item>, String> {
        let first = Self::page(http, 1)?;
        let pages: u32 = first.header("x-total-pages").and_then(|n| n.parse().ok()).unwrap_or(1);
        // Pages come in any order; a few at a time, to go easy on the server.
        let next = std::sync::atomic::AtomicU32::new(2);
        let got = Mutex::new(vec![Ok(first)]);
        std::thread::scope(|s| {
            for _ in 0..4 {
                s.spawn(|| loop {
                    let page = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if page > pages.min(1000) || got.lock().unwrap().iter().any(Result::is_err) {
                        break;
                    }
                    let answer = Self::page(http, page);
                    got.lock().unwrap().push(answer);
                });
            }
        });
        let mut items = Vec::new();
        for answer in got.into_inner().unwrap() {
            let entries: Vec<TreeEntry> = serde_json::from_slice(&answer?.body).map_err(|e| format!("gitlab.com sent a listing that can't be read: {e}"))?;
            items.extend(entries.into_iter().filter(|e| e.kind == "blob" && is_step(&e.path)).map(|e| Self::item(e.path)));
        }
        items.sort_by(|a, b| a.key.cmp(&b.key));
        Ok(items)
    }

    fn fetch(&self, http: &dyn Http, key: &str) -> Result<Fetched, String> {
        inside(key)?;
        let url = format!("{KICAD_API}/repository/files/{}/raw?ref=master", url_path(key).replace('/', "%2F"));
        let body = http.get(&url).map_err(|e| format!("can't reach gitlab.com: {e}"))?.ok("KiCad's repository")?.body;
        let item = Self::item(key.into());
        Ok(Fetched {
            step: crate::fetch::step_in(key, body, None)?,
            id: String::new(),
            name: item.name,
            aliases: Vec::new(),
            maker: String::new(),
            category: item.category,
            license: "CC-BY-SA 4.0 with the KiCad libraries exception (designs made with it are free of it)".into(),
            trust: self.trust(),
            notes: String::new(),
            points: Points::default(),
        })
    }
}

// ---- Adafruit ----

pub struct Adafruit;

impl Source for Adafruit {
    fn name(&self) -> &'static str {
        "adafruit"
    }

    /// Its parts are drawn by Adafruit, but not all are Adafruit's own.
    fn trust(&self) -> Trust {
        Trust::Curated
    }

    fn list(&self, http: &dyn Http) -> Result<Vec<Item>, String> {
        #[derive(Deserialize)]
        struct Tree {
            tree: Vec<TreeEntry>,
            #[serde(default)]
            truncated: bool,
        }
        let answer = http
            .get("https://api.github.com/repos/adafruit/Adafruit_CAD_Parts/git/trees/HEAD?recursive=1")
            .map_err(|e| format!("can't reach api.github.com: {e}"))?
            .ok("api.github.com")?;
        let tree: Tree = serde_json::from_slice(&answer.body).map_err(|e| format!("api.github.com sent a listing that can't be read: {e}"))?;
        if tree.truncated {
            return Err("api.github.com sent only part of the listing".into());
        }
        Ok(tree
            .tree
            .into_iter()
            .filter(|e| e.kind == "blob" && is_step(&e.path))
            .map(|e| {
                // Folders are "PRODUCT-ID Name"; the folder names the product.
                let category = e.path.split('/').next().filter(|f| *f != e.path).unwrap_or("").to_string();
                Item { name: title(&e.path), category, key: e.path }
            })
            .collect())
    }

    fn fetch(&self, http: &dyn Http, key: &str) -> Result<Fetched, String> {
        inside(key)?;
        let url = format!("https://raw.githubusercontent.com/adafruit/Adafruit_CAD_Parts/HEAD/{}", url_path(key));
        let body = http.get(&url).map_err(|e| format!("can't reach raw.githubusercontent.com: {e}"))?.ok("Adafruit's repository")?.body;
        Ok(Fetched {
            step: crate::fetch::step_in(key, body, None)?,
            id: String::new(),
            name: title(key),
            aliases: Vec::new(),
            maker: String::new(),
            category: "Adafruit CAD parts".into(),
            license: "MIT".into(),
            trust: self.trust(),
            notes: String::new(),
            points: Points::default(),
        })
    }
}

// ---- makers ----

/// Files makers publish on their own sites.
pub struct Makers;

/// A maker's file: where it is, and what its maker says about it.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Known {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub aliases: Vec<String>,
    pub maker: String,
    pub category: String,
    /// On the maker's own site (`#member` for a file inside an archive).
    pub url: String,
    /// The file the points below were read from.
    pub sha256: String,
    pub license: String,
    #[serde(default)]
    pub notes: String,
    #[serde(default)]
    pub points: Points,
}

impl Makers {
    pub fn known() -> Vec<Known> {
        ron::from_str(include_str!("makers.ron")).expect("makers.ron is checked by a test")
    }
}

impl Source for Makers {
    fn name(&self) -> &'static str {
        "maker"
    }

    fn trust(&self) -> Trust {
        Trust::Maker
    }

    fn remote(&self) -> bool {
        false
    }

    fn list(&self, _: &dyn Http) -> Result<Vec<Item>, String> {
        Ok(Self::known().into_iter().map(|k| Item { key: k.id, name: k.name, category: k.category }).collect())
    }

    fn find(&self, items: &[Item], query: &str) -> Vec<Hit> {
        let known = Self::known();
        items
            .iter()
            .filter_map(|item| {
                let k = known.iter().find(|k| k.id == item.key)?;
                let names: Vec<&str> = [k.name.as_str(), k.id.as_str()].into_iter().chain(k.aliases.iter().map(String::as_str)).collect();
                let score = score(query, &names, &[&k.maker, &k.category]);
                (score > 0).then(|| self.hit(item, k.maker.clone(), score))
            })
            .collect()
    }

    fn fetch(&self, http: &dyn Http, key: &str) -> Result<Fetched, String> {
        let k = Self::known().into_iter().find(|k| k.id == key).ok_or_else(|| format!("no maker's file is known as '{key}'"))?;
        let step = download(http, &k.url, None)?;
        // The points belong to the file they were read from.
        let same = crate::hash(&step.bytes) == k.sha256;
        let mut notes = k.notes;
        if !same {
            notes = format!("{} has changed this file since its holes and openings were recorded, so they are left out. {notes}", k.maker).trim().into();
        }
        Ok(Fetched {
            step,
            id: k.id,
            name: k.name,
            aliases: k.aliases,
            maker: k.maker,
            category: k.category,
            license: k.license,
            trust: Trust::Maker,
            notes,
            points: if same { k.points } else { Points::default() },
        })
    }
}
