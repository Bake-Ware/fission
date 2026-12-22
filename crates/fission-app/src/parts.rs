//! `fission-app parts`: the library of real parts from the command line.
//! The library itself is the `fission-parts` crate; here it gets a network,
//! a kernel to measure with and a renderer for thumbnails.

use std::collections::HashMap;
use std::path::Path;
use std::process::ExitCode;
use std::time::Duration;

use fission_model::{Document, FeatureKind, Operation, PocketShape};
use fission_parts::sources::{self, Fetched};
use fission_parts::{fetch, search, Added, Dimension, Http, Library, Manifest, Measured, Part, Placement, Points, Response, Source, Stated, Trust};
use serde_json::{json, Value};

use crate::{render, worker};

const USAGE: &str = "\
usage: fission-app parts <command> [--library DIR] [--json]
The library of real parts to design around, in ~/.local/share/fission/parts
(or $XDG_DATA_HOME/fission/parts, $FISSION_PARTS, or --library DIR).

  search <words> [--local] [--refresh] [--limit N]
                          the library first, then the makers' files Fission knows
                          of, KiCad's 3D models and Adafruit's CAD parts
                          (--local: only the library; --refresh: list them again)
  list                    every part in the library
  show <id>               all that is known about one, and whether its file is intact
  get <hit>               fetch something a search found into the library
  add <file|https://...>  add a STEP file, or one inside a .zip or .rar
      --name NAME  --id ID  --alias NAME (again for more)  --maker NAME
      --category NAME  --source URL  --license TEXT  --trust maker|curated|community
      --stated LxWxH      the size its maker states, to compare with the geometry
      --stated-from TEXT  where that is stated
      --member FILE       which file in an archive
      --sha256 HASH       refuse any other file (get takes this and --id too)
      Without --trust a part is a community upload: unverified.
  remove <id>             delete a part from the library
  check <id> <dimension> <mm>
                          record a length measured with calipers on the real part
  trust <id> maker|curated|community|calipers
                          say how far to trust it (calipers: after a check)
  points <id> [FILE.ron]  print its up, stated sizes, dimensions, mounting holes and
                          openings, or replace them from a file in the same form
  place <design> <id> [--at X,Y,Z] [--rotate X,Y,Z] [--pocket MM]
                          put a part in a design (a new one, if NAME.fission isn't
                          there yet): standing on its underside with
                          that side's middle at --at, unless --rotate turns it
                          (degrees about X, then Y, then Z); --pocket cuts room
                          for it from the body before it, MM bigger all round";

/// What a command came to: for people, and as JSON.
#[derive(Debug)]
pub(crate) struct Outcome {
    pub text: String,
    pub json: Value,
    /// Said on stderr; also in the JSON, as `problems`.
    pub problems: Vec<String>,
}

impl Outcome {
    fn new(text: impl Into<String>, json: Value) -> Outcome {
        Outcome { text: text.into(), json, problems: Vec::new() }
    }
}

/// The world outside the library: faked in tests.
pub(crate) trait World {
    fn http(&self) -> &dyn Http;
    fn measure(&mut self, step: &Path) -> Result<Measured, String>;
    fn thumbnail(&mut self, part: &Part) -> Result<(), String>;
    fn sources(&self) -> Vec<Box<dyn Source>> {
        sources::all()
    }
}

pub(crate) struct Args {
    words: Vec<String>,
    values: HashMap<String, Vec<String>>,
    switches: Vec<String>,
}

impl Args {
    pub fn parse(args: &[String]) -> Result<Args, String> {
        const SWITCHES: [&str; 3] = ["json", "local", "refresh"];
        const VALUES: [&str; 17] = [
            "library", "limit", "name", "id", "alias", "maker", "category", "source", "license", "trust", "stated", "stated-from", "member",
            "sha256", "at", "rotate", "pocket",
        ];
        let mut out = Args { words: Vec::new(), values: HashMap::new(), switches: Vec::new() };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            match a.strip_prefix("--") {
                Some(name) if SWITCHES.contains(&name) => out.switches.push(name.into()),
                Some(name) if VALUES.contains(&name) => {
                    let value = it.next().ok_or(format!("--{name} needs a value"))?;
                    out.values.entry(name.into()).or_default().push(value.clone());
                }
                Some(name) => return Err(format!("unknown option --{name}")),
                None => out.words.push(a.clone()),
            }
        }
        Ok(out)
    }

    fn on(&self, name: &str) -> bool {
        self.switches.iter().any(|s| s == name)
    }

    fn get(&self, name: &str) -> Option<&str> {
        self.values.get(name).and_then(|v| v.last()).map(String::as_str)
    }

    fn text(&self, name: &str) -> String {
        self.get(name).unwrap_or("").trim().to_string()
    }

    fn numbers(&self, name: &str, separators: &[char]) -> Result<Option<Vec<f64>>, String> {
        let Some(text) = self.get(name) else { return Ok(None) };
        let one = |n: &str| n.trim().parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| format!("--{name}: '{n}' isn't a number"));
        text.split(separators).map(one).collect::<Result<_, _>>().map(Some)
    }

    fn triple(&self, name: &str) -> Result<Option<[f64; 3]>, String> {
        self.numbers(name, &[','])?.map(|v| v.try_into().map_err(|_| format!("--{name} takes X,Y,Z"))).transpose()
    }
}

/// `fission-app parts ...`
pub fn run(args: &[String]) -> ExitCode {
    if args.is_empty() || args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return if args.is_empty() { ExitCode::from(2) } else { ExitCode::SUCCESS };
    }
    let done = Args::parse(args).and_then(|args| {
        if let Some(dir) = args.get("library") {
            // For the kernel's process too, which reads parts itself.
            let dir = std::path::absolute(dir).map_err(|e| format!("--library {dir}: {e}"))?;
            std::env::set_var("FISSION_PARTS", dir);
        }
        let mut world = Real { net: Net::new(), kernel: worker::Kernel::new() };
        command(&args, &Library::open(), &mut world).map(|out| (out, args.on("json")))
    });
    match done {
        Ok((out, as_json)) => {
            for p in &out.problems {
                eprintln!("fission: {p}");
            }
            if as_json {
                let mut json = out.json;
                if let Some(map) = json.as_object_mut() {
                    map.insert("problems".into(), json!(out.problems));
                }
                println!("{json:#}");
            } else {
                println!("{}", out.text);
            }
            ExitCode::SUCCESS
        }
        Err(e) => crate::fail(e),
    }
}

pub(crate) fn command(args: &Args, library: &Library, world: &mut dyn World) -> Result<Outcome, String> {
    let words: Vec<&str> = args.words.iter().map(String::as_str).collect();
    match words.as_slice() {
        ["search", query @ ..] if !query.is_empty() => find(args, library, world, &query.join(" ")),
        ["list"] => Ok(list(library)),
        ["show", id] => show(library, id),
        ["get", hit] => get(args, library, world, hit),
        ["add", from] if sources::is_hit(from) => get(args, library, world, from),
        ["add", from] => add(args, library, world, from),
        ["remove", id] => remove(library, id),
        ["check", id, name, mm] => check(library, id, name, mm),
        ["trust", id, word] => trust(library, id, word),
        ["points", id] => points(library, id, None),
        ["points", id, file] => points(library, id, Some(Path::new(file))),
        ["place", design, id] => place(args, library, Path::new(design), id),
        _ => Err(format!("'parts {}' isn't a command, or lacks something\n{USAGE}", words.join(" "))),
    }
}

// ---- finding ----

fn find(args: &Args, library: &Library, world: &dyn World, query: &str) -> Result<Outcome, String> {
    let limit = args.numbers("limit", &[','])?.map_or(20, |v| v[0].max(1.0) as usize);
    let (have, mut problems) = library.list();
    let mut hits = search::library(library, query);
    let mut remote = 0;
    if !args.on("local") {
        let (found, trouble) = sources::search(&world.sources(), world.http(), &library.cache(), query, args.on("refresh"));
        problems.extend(trouble);
        // What was fetched already is in the library's own hits.
        let found: Vec<_> = found.into_iter().filter(|h| !have.iter().any(|p| p.manifest.source == h.hit)).collect();
        remote = found.len();
        hits.extend(found.into_iter().take(limit));
    }
    let mut rows = Vec::new();
    for h in &hits {
        let name = if h.category.is_empty() { h.name.clone() } else { format!("{} ({})", h.name, h.category) };
        rows.push([h.place.clone(), h.trust.label().into(), name, h.hit.clone()]);
    }
    let mut text = if hits.is_empty() {
        format!("nothing found for '{query}'. A STEP file from anywhere goes in with: fission-app parts add <file or URL>")
    } else {
        table(["WHERE", "TRUST", "NAME", "HIT"], &rows)
    };
    if remote > limit {
        text += &format!("\n{} more in the sources: narrow the words, or --limit {remote}", remote - limit);
    }
    if hits.iter().any(|h| h.place != "library") {
        text += "\nfetch one into the library with: fission-app parts get <hit>";
    }
    Ok(Outcome { text, json: json!({ "query": query, "hits": hits, "more": remote.saturating_sub(limit) }), problems })
}

fn list(library: &Library) -> Outcome {
    let (parts, problems) = library.list();
    let rows: Vec<_> = parts
        .iter()
        .map(|p| {
            let m = &p.manifest;
            let checks = m.size_checks();
            let fit = match () {
                _ if checks.is_empty() => "no stated size",
                _ if checks.iter().all(|c| c.matches) => "size matches",
                _ => "SIZE MISMATCH",
            };
            [m.id.clone(), m.trust.label().into(), format!("{} mm, {fit}", size_text(m.measured.size())), m.title()]
        })
        .collect();
    let text = if parts.is_empty() {
        format!("the library is empty ({}); look for something with: fission-app parts search <words>", library.root().display())
    } else {
        table(["ID", "TRUST", "MEASURED", "NAME"], &rows)
    };
    let json = json!({ "library": library.root(), "parts": parts.iter().map(part_json).collect::<Vec<_>>() });
    Outcome { text, json, problems }
}

fn show(library: &Library, id: &str) -> Result<Outcome, String> {
    let part = library.need(id)?;
    let mut out = Outcome::new(describe(&part), part_json(&part));
    match part.hash_now() {
        Ok(now) if now == part.manifest.sha256 => out.json["intact"] = json!(true),
        now => {
            out.json["intact"] = json!(false);
            out.problems.push(now.map_or_else(|e| e, |_| format!("{} has changed since it was added", part.file().display())));
        }
    }
    Ok(out)
}

fn describe(part: &Part) -> String {
    let m = &part.manifest;
    let or = |text: &str, none: &str| if text.is_empty() { none.to_string() } else { text.to_string() };
    let mut out = format!(
        "{} ({})\n  trust     {}\n  maker     {}\n  category  {}\n  aliases   {}\n  source    {}\n  fetched   {}\n  licence   {}\n  file      {}\n  sha256    {}\n  measured  {} mm\n",
        m.title(),
        m.id,
        m.trust.label(),
        or(&m.maker, "not recorded"),
        or(&m.category, "none"),
        or(&m.aliases.join(", "), "none"),
        or(&m.source, "not recorded"),
        m.fetched,
        m.license,
        part.file().display(),
        m.sha256,
        size_text(m.measured.size())
    );
    for c in m.size_checks() {
        out += &format!("  size      {} [{}]\n", c.describe(), c.from);
    }
    if m.points.stated.is_empty() {
        out += "  size      nobody's stated size recorded to compare with\n";
    }
    if let Some(up) = &m.points.up {
        out += &format!("  up        {} [{}]\n", vector(up.dir), up.from);
    }
    for d in &m.points.dimensions {
        out += &format!("  {} {} = {} mm [{}]\n", if d.calipers { "calipers " } else { "dimension" }, d.name, d.mm, d.from);
    }
    for h in &m.points.holes {
        let thread = if h.thread.is_empty() { String::new() } else { format!(" {}", h.thread) };
        out += &format!("  hole      {}ø{}{thread} at {} along {} [{}]\n", spaced(&h.name), h.diameter, vector(h.at), vector(h.axis), h.from);
    }
    for o in &m.points.openings {
        out += &format!("  opening   {} {}{} x {} at {} out {} [{}]\n", o.kind, spaced(&o.name), o.size[0], o.size[1], vector(o.at), vector(o.out), o.from);
    }
    if !m.notes.is_empty() {
        out += &format!("  notes     {}\n", m.notes);
    }
    out.trim_end().into()
}

/// A part as JSON: its manifest, and what follows from it.
fn part_json(part: &Part) -> Value {
    let m = &part.manifest;
    let mut v = serde_json::to_value(m).unwrap_or_default();
    v["trust"] = json!(m.trust.word());
    v["verified"] = json!(m.trust.verified());
    v["size"] = json!(m.measured.size());
    v["size_checks"] = json!(m.size_checks());
    v["path"] = json!(part.file());
    v["thumbnail"] = json!(Some(part.thumbnail()).filter(|t| t.is_file()));
    v
}

/// A name and a space, or nothing.
fn spaced(name: &str) -> String {
    if name.is_empty() { String::new() } else { format!("{name} ") }
}

fn vector(v: [f64; 3]) -> String {
    format!("({})", v.map(number).join(", "))
}

fn size_text(size: [f64; 3]) -> String {
    size.map(number).join(" x ")
}

/// Two decimals, no trailing zeros.
fn number(v: f64) -> String {
    let text = format!("{:.2}", if v.abs() < 0.005 { 0.0 } else { v });
    text.trim_end_matches('0').trim_end_matches('.').into()
}

/// Columns lined up under their heads.
fn table<const N: usize>(heads: [&str; N], rows: &[[String; N]]) -> String {
    let width = |k: usize| rows.iter().map(|r| r[k].chars().count()).chain([heads[k].len()]).max().unwrap_or(0);
    let widths: [usize; N] = std::array::from_fn(width);
    let line = |cells: [&str; N]| {
        let text: Vec<String> = cells.iter().zip(widths).map(|(c, w)| format!("{c:<w$}")).collect();
        text.join("  ").trim_end().to_string()
    };
    std::iter::once(line(heads)).chain(rows.iter().map(|r| line(std::array::from_fn(|k| r[k].as_str())))).collect::<Vec<_>>().join("\n")
}

// ---- adding ----

fn get(args: &Args, library: &Library, world: &mut dyn World, hit: &str) -> Result<Outcome, String> {
    // Nothing to fetch when it came from there before, unless a design
    // needs a file that isn't that one.
    let wanted = args.text("sha256");
    if let Some(part) = library.list().0.into_iter().find(|p| p.manifest.source == hit && (wanted.is_empty() || p.manifest.sha256 == wanted)) {
        return Ok(already(&part));
    }
    let fetched = sources::fetch(&world.sources(), world.http(), hit)?;
    store(args, library, world, fetched, hit)
}

fn add(args: &Args, library: &Library, world: &mut dyn World, from: &str) -> Result<Outcome, String> {
    let member = args.get("member");
    let (step, source) = if from.contains("://") {
        // The address says which file it was, so it can be fetched again.
        let source = match member {
            Some(m) if !from.contains('#') => format!("{from}#{m}"),
            _ => from.to_string(),
        };
        (fetch::download(world.http(), from, member)?, source)
    } else {
        let path = Path::new(from);
        let size = std::fs::metadata(path).map_err(|e| format!("can't read {from}: {e}"))?.len();
        if size > fetch::LARGEST {
            return Err(format!("{from} is over {} MB", fetch::LARGEST >> 20));
        }
        let bytes = std::fs::read(path).map_err(|e| format!("can't read {from}: {e}"))?;
        let name = path.file_name().map_or_else(|| "part.step".into(), |n| n.to_string_lossy().into_owned());
        (fetch::step_in(&name, bytes, member)?, String::new())
    };
    let stem = step.name.rsplit_once('.').map_or(step.name.as_str(), |(s, _)| s).replace('_', " ");
    let fetched = Fetched {
        step,
        id: String::new(),
        name: stem,
        aliases: Vec::new(),
        maker: String::new(),
        category: String::new(),
        license: "unknown".into(),
        trust: Trust::Community,
        notes: String::new(),
        points: Points::default(),
    };
    store(args, library, world, fetched, &source)
}

/// Put a fetched file in the library, with what the command line says over
/// what its source does.
fn store(args: &Args, library: &Library, world: &mut dyn World, fetched: Fetched, source: &str) -> Result<Outcome, String> {
    let or = |name: &str, given: String| args.get(name).map_or(given, |v| v.trim().to_string());
    let sha256 = fission_parts::hash(&fetched.step.bytes);
    let wanted = args.text("sha256").to_lowercase();
    if !wanted.is_empty() && wanted != sha256 {
        return Err(format!(
            "this isn't the file that was asked for: its SHA-256 is {sha256}, not {wanted}. It may be a newer version; leave --sha256 off to add it, then check that designs made with the old one still fit. Nothing was added"
        ));
    }
    let trust = match args.get("trust") {
        Some("calipers") => return Err("a part is checked with calipers once it is in the library: fission-app parts check, then parts trust".into()),
        Some(word) => Trust::parse(word)?,
        None => fetched.trust,
    };
    let name = or("name", fetched.name);
    let id = match args.get("id") {
        Some(id) => id.trim().to_string(),
        None if !fetched.id.is_empty() => fetched.id,
        None => fission_parts::slug(&name),
    };
    let mut points = fetched.points;
    if let Some(size) = args.numbers("stated", &['x', 'X', ','])? {
        let from = or("stated-from", source.to_string());
        points.stated.push(Stated { size, of: String::new(), measured: Vec::new(), from: if from.is_empty() { "given when it was added".into() } else { from } });
    }
    let mut aliases = fetched.aliases;
    aliases.extend(args.values.get("alias").into_iter().flatten().map(|a| a.trim().to_string()));
    let mut manifest = Manifest {
        id,
        name,
        aliases,
        maker: or("maker", fetched.maker),
        category: or("category", fetched.category),
        file: fetched.step.name,
        sha256: sha256.clone(),
        source: or("source", source.to_string()),
        fetched: fission_parts::today(),
        license: or("license", fetched.license),
        trust,
        measured: Measured::default(),
        notes: fetched.notes,
        points,
    };
    if library.with_hash(&sha256).is_none() {
        // Measured before it goes in: a file with no geometry isn't a part.
        let trying = library.cache().join(format!("measuring-{}.step", std::process::id()));
        let io = |e: std::io::Error| format!("can't write {}: {e}", trying.display());
        std::fs::create_dir_all(library.cache()).map_err(io)?;
        std::fs::write(&trying, &fetched.step.bytes).map_err(io)?;
        let measured = world.measure(&trying);
        let _ = std::fs::remove_file(&trying);
        manifest.measured = measured.map_err(|e| format!("{}: {e}. Nothing was added", manifest.file))?;
    }
    let part = match library.add(manifest, &fetched.step.bytes)? {
        Added::Already(part) => return Ok(already(&part)),
        Added::New(part) => part,
    };
    let mut out = Outcome::new(format!("added {}", describe(&part)), json!({}));
    if let Err(e) = world.thumbnail(&part) {
        out.problems.push(format!("no thumbnail: {e}"));
    }
    let m = &part.manifest;
    for c in m.size_checks().iter().filter(|c| !c.matches) {
        out.problems.push(format!("{}: {}", m.title(), c.describe()));
    }
    if !m.trust.verified() {
        out.problems.push(unverified(m));
    }
    out.json = json!({ "added": true, "part": part_json(&part) });
    Ok(out)
}

fn already(part: &Part) -> Outcome {
    let text = format!("already in the library as '{}': {}, {}", part.manifest.id, part.manifest.title(), part.manifest.trust.label());
    Outcome::new(text, json!({ "added": false, "part": part_json(part) }))
}

fn unverified(m: &Manifest) -> String {
    format!("warning: {} is {}: measure the real one before printing around it", m.title(), m.trust.label())
}

fn remove(library: &Library, id: &str) -> Result<Outcome, String> {
    let part = library.remove(id)?;
    fission_model::parts::forget(library, &part.manifest.sha256);
    let m = &part.manifest;
    let again = fission_parts::fetch_command(&m.id, &m.source, &m.sha256);
    Ok(Outcome::new(format!("removed {} ({id}). Get it again with: {again}", m.title()), json!({ "removed": id, "again": again })))
}

// ---- knowing it better ----

fn check(library: &Library, id: &str, name: &str, mm: &str) -> Result<Outcome, String> {
    let mm: f64 = mm.trim_end_matches("mm").trim().parse().map_err(|_| format!("'{mm}' isn't a length in mm"))?;
    let mut part = library.need(id)?;
    let m = &mut part.manifest;
    m.points.dimensions.retain(|d| !(d.calipers && d.name == name));
    m.points.dimensions.push(Dimension { name: name.into(), mm, from: format!("measured with calipers, {}", fission_parts::today()), calipers: true });
    library.save(m)?;
    let nearest = m.measured.size().into_iter().min_by(|a, b| (a - mm).abs().total_cmp(&(b - mm).abs())).unwrap_or(0.0);
    let mut text = format!("recorded {name} = {} mm for {}. The nearest side of its box is {} mm ({} mm off)", number(mm), m.title(), number(nearest), number((nearest - mm).abs()));
    if m.trust != Trust::Calipers {
        text += &format!(".\nIt still counts as: {}. When enough is checked, say so with: fission-app parts trust {id} calipers", m.trust.label());
    }
    Ok(Outcome::new(text, json!({ "part": part_json(&part), "nearest_side": nearest })))
}

fn trust(library: &Library, id: &str, word: &str) -> Result<Outcome, String> {
    let trust = Trust::parse(word)?;
    let mut part = library.need(id)?;
    if trust == Trust::Calipers && !part.manifest.points.dimensions.iter().any(|d| d.calipers) {
        return Err(format!("nothing about '{id}' is recorded as measured yet; do that first: fission-app parts check {id} <dimension> <mm>"));
    }
    let before = std::mem::replace(&mut part.manifest.trust, trust);
    library.save(&part.manifest)?;
    Ok(Outcome::new(format!("{} was: {}; now: {}", part.manifest.title(), before.label(), trust.label()), json!({ "part": part_json(&part) })))
}

fn points(library: &Library, id: &str, file: Option<&Path>) -> Result<Outcome, String> {
    let mut part = library.need(id)?;
    let Some(file) = file else {
        let text = ron::ser::to_string_pretty(&part.manifest.points, ron::ser::PrettyConfig::default()).map_err(|e| e.to_string())?;
        return Ok(Outcome::new(text, json!({ "id": id, "points": part.manifest.points })));
    };
    let text = std::fs::read_to_string(file).map_err(|e| format!("can't read {}: {e}", file.display()))?;
    let points: Points = ron::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))?;
    part.manifest.points = points;
    library.save(&part.manifest)?;
    Ok(Outcome::new(describe(&part), json!({ "part": part_json(&part) })))
}

// ---- in a design ----

fn place(args: &Args, library: &Library, design: &Path, id: &str) -> Result<Outcome, String> {
    if design.extension().is_some_and(|e| e.eq_ignore_ascii_case("f3d")) {
        return Err("a part goes in a .fission design; open the .f3d and save it as one first".into());
    }
    let part = library.need(id)?;
    // A design that isn't there yet starts with this part.
    let mut doc = if !design.exists() && design.extension().is_some_and(|e| e.eq_ignore_ascii_case("fission")) {
        Document { name: design.file_stem().and_then(|s| s.to_str()).unwrap_or("Design").into(), ..Document::default() }
    } else {
        let text = std::fs::read_to_string(design).map_err(|e| format!("can't read {}: {e}", design.display()))?;
        Document::from_ron(&text).map_err(|e| format!("{}: {e}", design.display()))?
    };
    let m = &part.manifest;
    let turn = match args.triple("rotate")? {
        Some(turn) => turn,
        None => m.points.up.as_ref().map_or([0.0; 3], |up| Placement::stand(up.dir)),
    };
    let wanted = args.triple("at")?.unwrap_or([0.0; 3]);
    let (lo, hi) = Placement::new([0.0; 3], turn).bounds(m.measured.min, m.measured.max);
    let at = [wanted[0] - (lo[0] + hi[0]) / 2.0, wanted[1] - (lo[1] + hi[1]) / 2.0, wanted[2] - lo[2]].map(|c| (c * 1e6).round() / 1e6 + 0.0);
    let feature = doc.push(FeatureKind::Part { id: m.id.clone(), sha256: m.sha256.clone(), source: m.source.clone(), at, turn });
    if let Some(gap) = args.numbers("pocket", &[','])? {
        let clearance = gap[0];
        if !(clearance >= 0.0) {
            return Err("--pocket: the clearance can't be negative".into());
        }
        doc.push(FeatureKind::Pocket { part: feature, clearance, shape: PocketShape::Outline, up: [0.0, 0.0, 1.0], open: true, operation: Operation::Cut });
    }
    let saved = doc.to_ron().map_err(|e| e.to_string())?;
    std::fs::write(design, saved).map_err(|e| format!("can't write {}: {e}", design.display()))?;
    let box_at: [[f64; 3]; 2] = [lo, hi].map(|c| std::array::from_fn(|k| c[k] + at[k]));
    let name = doc.features[feature].name.clone();
    let text = format!("placed {} in {} as {name}, from {} to {}", m.title(), design.display(), vector(box_at[0]), vector(box_at[1]));
    let mut out = Outcome::new(text, json!({ "feature": name, "id": m.id, "at": at, "turn": turn, "box": box_at, "trust": m.trust.word(), "verified": m.trust.verified() }));
    if !m.trust.verified() {
        out.problems.push(unverified(m));
    }
    Ok(out)
}

/// `fission-app interfere` for a design as built: every body against every
/// other, library parts included.
pub fn interfere_still(doc: &Document, kernel: &mut worker::Kernel, tolerance: f64, as_json: bool) -> Result<ExitCode, String> {
    let found = kernel.overlaps(doc, tolerance)?;
    let collides = !found.pairs.is_empty();
    if as_json {
        let pairs: Vec<Value> = found.pairs.iter().map(|(a, b, v)| json!({ "a": a, "b": b, "overlap": v })).collect();
        println!("{:#}", json!({ "collides": collides, "pairs": pairs, "unchecked": found.unchecked }));
    } else {
        for (a, b, volume) in &found.pairs {
            println!("HIT   {a} x {b}  {volume:.2} mm3");
        }
        if !collides && found.unchecked.is_empty() {
            println!("no interference");
        }
    }
    for u in &found.unchecked {
        eprintln!("fission: couldn't check {u}");
    }
    Ok(match () {
        _ if collides => ExitCode::from(3),
        _ if !found.unchecked.is_empty() => ExitCode::FAILURE,
        _ => ExitCode::SUCCESS,
    })
}

// ---- the real world ----

struct Real {
    net: Net,
    kernel: worker::Kernel,
}

impl World for Real {
    fn http(&self) -> &dyn Http {
        &self.net
    }

    fn measure(&mut self, step: &Path) -> Result<Measured, String> {
        self.kernel.measure(step)
    }

    fn thumbnail(&mut self, part: &Part) -> Result<(), String> {
        let m = &part.manifest;
        let turn = m.points.up.as_ref().map_or([0.0; 3], |up| Placement::stand(up.dir));
        let mut doc = Document { name: m.title(), ..Default::default() };
        doc.push(FeatureKind::Part { id: m.id.clone(), sha256: m.sha256.clone(), source: m.source.clone(), at: [0.0; 3], turn });
        let shot = render::Shot { size: [640, 480], grid: false, ..Default::default() };
        render::picture(doc, &mut self.kernel, &shot, &part.thumbnail())
    }
}

/// HTTPS, and nothing about whose machine this is.
struct Net(ureq::Agent);

impl Net {
    fn new() -> Net {
        let config = ureq::Agent::config_builder()
            .https_only(true)
            .http_status_as_error(false)
            .user_agent("fission-parts")
            .timeout_connect(Some(Duration::from_secs(15)))
            .timeout_per_read(Some(Duration::from_secs(60)))
            .build();
        Net(config.into())
    }
}

impl Http for Net {
    fn get(&self, url: &str) -> Result<Response, String> {
        let mut answer = self.0.get(url).call().map_err(trouble)?;
        let headers = answer.headers().iter().filter_map(|(n, v)| Some((n.as_str().to_lowercase(), v.to_str().ok()?.to_string()))).collect();
        let body = answer.body_mut().with_config().limit(fetch::LARGEST).read_to_vec().map_err(trouble)?;
        Ok(Response { status: answer.status().as_u16(), body, headers })
    }
}

fn trouble(e: ureq::Error) -> String {
    match e {
        ureq::Error::HostNotFound => "no such address, or this machine is offline".into(),
        ureq::Error::Timeout(_) => "it took too long to answer".into(),
        ureq::Error::BodyExceedsLimit(_) => format!("the file is over {} MB", fetch::LARGEST >> 20),
        ureq::Error::Io(e) => format!("{e} (offline?)"),
        e => e.to_string(),
    }
}
