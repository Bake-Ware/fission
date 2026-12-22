//! `fission-app mesh`: a sculpt or a scan from a file, looked over, put in a
//! design, hollowed, and tried round the parts that are to go in it.

use std::path::Path;
use std::process::ExitCode;

use fission_kernel::{MeshReport, Soup};
use fission_model::meshfile::{self, MeshFile};
use fission_model::{meshes, Document, FeatureKind, Knob, Parameter, Quantity};
use fission_parts::{quoted, Placement};
use serde_json::json;

use crate::enclosure::{say, Vec3};
use crate::{worker, Flags};

pub mod inside;
mod lattice;
#[cfg(test)]
mod tests;

pub use inside::{Answer, Fit, Hollow, Task, Turns};

const HELP: &str = "\
usage: fission-app mesh <step> ...
Work with a mesh somebody else made (.stl, .3mf, .obj): a sculpt, a scan. It
becomes a body like any other: blend into it, cut it, shell it, or make a case of
it. Its own triangles stay its surface wherever nothing changes it.

  report <file> [--unit mm|cm|inch|m] [--json]
        look it over: size, pieces, holes, crossing shells, flipped faces, and
        whether its inside can be told from its outside. Exit 3 if it can't
  add <design.fission> <file>
        put it in a design (a new one if it isn't there), standing on the ground
        plane. The design names the file and records its hash; a copy is kept on
        this machine, so the design still opens if the file goes or changes
    --height MM | --scale N    how tall it is to be, or how many times its size
    --unit mm|cm|inch|m        what the file's numbers are (STL and OBJ don't say:
                               mm; 3MF does)
    --turn X,Y,Z               degrees about X, then Y, then Z
    --at X,Y,Z                 where the middle of its underside goes (0,0,0)
    --no-bed                   --at is where the file's own origin goes instead
    --name TEXT  --source URL  --author TEXT  --license TEXT
                               what it is, where it came from, whose it is, and
                               what its licence allows; kept in the design
    --anyway                   take it even if it is too open to trust
    --json
  find <design.fission> <file> [--name FEATURE]
        the file is somewhere else now, or is a new version: use this one
  hollow <design.fission> [--body NAME] [--wall 2] [--cell MM] [--replace] [--json]
        make the design's scene that mesh with its inside taken out, wall MM thick,
        with a knob for the wall. Says how thick it measures, where the mesh itself
        is thinner than can be printed, and where the hollow is in separate pockets
  fit <design.fission> [--parts NAME,NAME] [--body NAME] [--wall 2] [--clearance 0.5]
        do the placed parts fit inside it, a wall and the clearance from its
        surface? Says by how much each does or doesn't, and the smallest scale at
        which they do: as they lie, moved, and turned. Exit 3 if they don't fit
    --turns none|yaw|square|any
                               how the parts may be turned: not; about Z; that and
                               onto their sides (default); any way at all
    --apply                    scale the mesh and move the parts to the best of them
    --json

From a file to a case to print:
  fission-app mesh add case.fission head.stl --height 160 --license CC0
  fission-app parts place case.fission <part>
  fission-app mesh fit case.fission --apply
  fission-app enclosure case.fission --skin Mesh1 --export case.3mf";

const SWITCHES: [&str; 5] = ["json", "no-bed", "anyway", "replace", "apply"];

pub fn run(args: &[String]) -> ExitCode {
    if args.is_empty() || args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return if args.is_empty() { ExitCode::FAILURE } else { ExitCode::SUCCESS };
    }
    match work(args) {
        Ok((text, ok)) => {
            println!("{text}");
            if ok { ExitCode::SUCCESS } else { ExitCode::from(3) }
        }
        Err(e) => crate::fail(e),
    }
}

fn work(args: &[String]) -> Result<(String, bool), String> {
    let f = crate::flags_and_rest(args, &SWITCHES)?;
    let step = f.design.clone().unwrap_or_default();
    let (files, options): (usize, &[&str]) = match step.as_str() {
        "report" => (1, &["unit", "json"]),
        "add" => (2, &["height", "scale", "unit", "turn", "at", "no-bed", "name", "source", "author", "license", "anyway", "json"]),
        "find" => (2, &["name", "json"]),
        "hollow" => (1, &["body", "wall", "cell", "replace", "json"]),
        "fit" => (1, &["body", "parts", "wall", "clearance", "turns", "apply", "json"]),
        other => return Err(format!("mesh does report, add, find, hollow and fit, not '{other}' (see fission-app mesh --help)")),
    };
    if let Some(unknown) = f.values.keys().chain(&f.switches).find(|k| !options.contains(&k.as_str())) {
        return Err(format!("mesh {step} has no --{unknown} (see fission-app mesh --help)"));
    }
    if f.rest.len() != files {
        let wanted = match step.as_str() {
            "report" => "a mesh file",
            "add" | "find" => "a design and a mesh file",
            _ => "a design",
        };
        return Err(format!("mesh {step} takes {wanted} (see fission-app mesh --help)"));
    }
    match step.as_str() {
        "report" => report(&f),
        "add" => add(&f),
        "find" => find(&f),
        "hollow" => hollow(&f),
        _ => fit(&f),
    }
}

// ---- a file ----

/// A mesh file's triangles in mm, with the unit it is said to be in if the
/// file itself doesn't say.
fn read(path: &Path, unit: Option<&str>) -> Result<(MeshFile, f64), String> {
    let file = meshfile::read(path)?;
    let times = match unit.map(|u| u.to_ascii_lowercase()) {
        None => 1.0,
        Some(_) if file.unit.is_some() => return Err(format!("this file says its unit itself ({}): leave --unit out, and use --scale if that is wrong", file.unit.unwrap())),
        Some(u) => match u.as_str() {
            "mm" => 1.0,
            "cm" => 10.0,
            "m" => 1000.0,
            "in" | "inch" => 25.4,
            _ => return Err(format!("--unit is mm, cm, inch or m, not '{u}'")),
        },
    };
    Ok((file, times))
}

/// Something to say about a size that is hardly what was meant.
fn odd_size(size: Vec3, unit_known: bool) -> Option<String> {
    let longest = size.into_iter().fold(0.0, f64::max);
    let guess = if unit_known { "use --height or --scale" } else { "the file's numbers may not be mm: try --unit, --height or --scale" };
    if longest < 5.0 {
        Some(format!("it is only {} mm at its longest; {guess}", say(longest)))
    } else if longest > 2000.0 {
        Some(format!("it is {} m at its longest; {guess}", say(longest / 1000.0)))
    } else {
        None
    }
}

/// Where a mesh's faults are, a line each.
fn faults(report: &MeshReport) -> Vec<String> {
    const SHOWN: usize = 5;
    let mut out: Vec<String> = report
        .holes
        .iter()
        .take(SHOWN)
        .map(|h| format!("hole {} mm wide at ({}, {}, {}){}", say(h.width), say(h.at[0]), say(h.at[1]), say(h.at[2]), if h.flat { ", flat, as where it was cut off" } else { "" }))
        .collect();
    if report.hole_count > SHOWN {
        out.push(format!("and {} smaller holes", report.hole_count - SHOWN));
    }
    if report.crossing {
        let what = if report.solids == 1 { "one solid".into() } else { format!("{} solids", report.solids) };
        out.push(format!("where its shells cross they are joined, into {what}"));
    }
    if let Some(off) = report.reskinned {
        out.push(format!("they couldn't be joined as they are, so it gets a new skin, up to {} mm off", say(off)));
    }
    out
}

fn report(f: &Flags) -> Result<(String, bool), String> {
    let path = Path::new(&f.rest[0]);
    let (mut file, times) = read(path, f.values.get("unit").map(String::as_str))?;
    file.soup.points.iter_mut().flatten().for_each(|c| *c *= times);
    let mended = fission_field::mend::mend(&file.soup)?;
    let report = mended.report;
    let odd = odd_size(report.size(), file.unit.is_some());
    let text = if f.on("json") {
        format!("{:#}", json!({
            "file": path.display().to_string(), "format": file.format, "unit": file.unit, "sha256": meshes::hash(path)?,
            "title": file.title, "author": file.author, "license": file.license, "notes": file.notes, "hint": odd,
            "size": report.size(), "trusted": report.trusted(), "clean": report.clean(), "summary": report.line(), "report": report,
        }))
    } else {
        let mut lines = vec![format!("{}: {}: {}", path.display(), file.format, report.line())];
        lines.extend(faults(&report).into_iter().map(|l| format!("  {l}")));
        lines.extend(file.notes.iter().chain(&odd).map(|n| format!("  {n}")));
        lines.join("\n")
    };
    Ok((text, report.trusted()))
}

// ---- into a design ----

/// A mesh file as a feature: its own size, standing on the ground plane, with
/// what a 3MF says about itself.
pub fn feature(path: &Path) -> Result<FeatureKind, String> {
    let file = meshfile::read(path)?;
    let sha256 = meshes::keep(path)?;
    let full = std::path::absolute(path).unwrap_or_else(|_| path.into());
    Ok(FeatureKind::ImportMesh {
        path: full.to_string_lossy().into_owned(),
        sha256,
        title: file.title,
        source: String::new(),
        author: file.author,
        license: file.license,
        scale: 1.0,
        turn: [0.0; 3],
        at: [0.0; 3],
        stand: true,
        anyway: false,
    })
}

/// The box round a mesh once turned.
fn turned(soup: &Soup, turn: Vec3) -> Vec3 {
    let way = Placement::new([0.0; 3], turn);
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in soup.triangles.iter().flatten().map(|&i| way.point(soup.points[i as usize])) {
        for k in 0..3 {
            (lo[k], hi[k]) = (lo[k].min(p[k]), hi[k].max(p[k]));
        }
    }
    std::array::from_fn(|k| hi[k] - lo[k])
}

/// A name for a parameter, from what a feature is called.
fn slug(name: &str) -> String {
    let word: String = name.chars().map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' }).collect();
    if word.starts_with(|c: char| c.is_ascii_digit()) { format!("m{word}") } else { word }
}

fn load(design: &Path) -> Result<Document, String> {
    if !design.extension().is_some_and(|e| e.eq_ignore_ascii_case("fission")) {
        return Err(format!("a mesh goes in a .fission design, not {}", design.display()));
    }
    let text = std::fs::read_to_string(design).map_err(|e| format!("can't read {}: {e}", design.display()))?;
    Document::read_from(design, &text).map_err(|e| format!("{}: {e}", design.display()))
}

/// Whole or not at all: a full disk mustn't cost the design.
fn save(doc: &Document, design: &Path) -> Result<(), String> {
    let text = doc.written_to(design).map_err(|e| e.to_string())?;
    let part = design.with_extension("fission.part");
    std::fs::write(&part, text).and_then(|()| std::fs::rename(&part, design)).map_err(|e| format!("can't write {}: {e}", design.display()))
}

fn add(f: &Flags) -> Result<(String, bool), String> {
    let (design, path) = (Path::new(&f.rest[0]), Path::new(&f.rest[1]));
    let mut doc = if !design.exists() && design.extension().is_some_and(|e| e.eq_ignore_ascii_case("fission")) {
        Document { name: design.file_stem().and_then(|s| s.to_str()).unwrap_or("Design").into(), ..Document::default() }
    } else {
        load(design)?
    };
    let (height, scale) = (positive(f, "height")?, positive(f, "scale")?);
    if height.is_some() && scale.is_some() {
        return Err("--height and --scale are two ways to say how large it is: give one".into());
    }
    let turn = crate::enclosure::cli::triple(f, "turn")?.unwrap_or([0.0; 3]);
    let at = crate::enclosure::cli::triple(f, "at")?.unwrap_or([0.0; 3]);
    let (file, times) = read(path, f.values.get("unit").map(String::as_str))?;
    let mended = fission_field::mend::mend(&file.soup)?;
    let report = &mended.report;
    if let (Some(why), false) = (&report.too_open, f.on("anyway")) {
        return Err(format!("{} is too open to be used as a solid: {why}. Mend it in a mesh editor, or take it as it is with --anyway", path.display()));
    }
    let own = turned(&Soup { points: mended.points, triangles: mended.triangles }, turn);
    let scale = match height {
        Some(h) => h / own[2],
        None => scale.unwrap_or(1.0) * times,
    };
    let given = |name: &str, own: &str| f.values.get(name).cloned().unwrap_or_else(|| own.to_string());
    let kind = FeatureKind::ImportMesh {
        path: std::path::absolute(path).unwrap_or_else(|_| path.into()).to_string_lossy().into_owned(),
        sha256: meshes::keep(path)?,
        title: given("name", &file.title),
        source: given("source", ""),
        author: given("author", &file.author),
        license: given("license", &file.license),
        scale,
        turn,
        at,
        stand: !f.on("no-bed"),
        anyway: f.on("anyway"),
    };
    let FeatureKind::ImportMesh { title, author, license, sha256, .. } = &kind else { unreachable!() };
    let (title, author, license, sha256) = (title.clone(), author.clone(), license.clone(), sha256.clone());
    let index = doc.push(kind);
    let name = doc.features[index].name.clone();
    let knob = scale_knob(&mut doc, index, scale)?;
    save(&doc, design)?;

    let size = own.map(|c| c * scale);
    let mut notes: Vec<String> = file.notes.clone();
    notes.extend(odd_size(size, file.unit.is_some() || times != 1.0 || height.is_some()));
    if license.is_empty() {
        notes.push("nothing says what its licence is: --license records it. Not every model may be changed or shared".into());
    }
    let text = if f.on("json") {
        format!("{:#}", json!({
            "design": f.rest[0], "feature": name, "knob": knob, "size": size, "scale": scale, "sha256": sha256,
            "title": title, "author": author, "license": license, "notes": notes, "summary": report.line(), "report": report,
        }))
    } else {
        let mut lines = vec![format!("{}: {}", path.display(), report.line())];
        lines.extend(faults(report).into_iter().map(|l| format!("  {l}")));
        let [x, y, z] = size.map(say);
        let times = if (scale - 1.0).abs() < 1e-9 { String::new() } else { format!(", {} times its own size", round(scale)) };
        lines.push(format!("put in {} as {name}: {x} x {y} x {z} mm{times}; its size is the knob {knob}", design.display()));
        lines.extend(notes.iter().map(|n| format!("  {n}")));
        lines.join("\n")
    };
    Ok((text, report.trusted()))
}

/// To four places: a scale for people.
fn round(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

/// A knob for how large the mesh is.
fn scale_knob(doc: &mut Document, index: usize, scale: f64) -> Result<String, String> {
    let feature = doc.features[index].name.clone();
    let wanted = format!("{}_scale", slug(&feature));
    let name = (1..).map(|n| if n == 1 { wanted.clone() } else { format!("{wanted}{n}") }).find(|n| doc.parameters.iter().all(|p| p.name != *n)).unwrap();
    doc.parameters.push(Parameter {
        name: name.clone(),
        expression: format!("{scale}"),
        quantity: Quantity::Count,
        comment: String::new(),
        knob: Some(Knob { label: format!("{feature} size"), min: round(scale / 4.0), max: round(scale * 4.0), step: 0.0, group: "Mesh".into() }),
    });
    doc.set_value(index, "scale", &name)?;
    Ok(name)
}

fn positive(f: &Flags, name: &str) -> Result<Option<f64>, String> {
    match f.num::<f64>(name)? {
        Some(v) if !(v > 0.0 && v.is_finite()) => Err(format!("--{name} must be more than 0")),
        v => Ok(v),
    }
}

/// The mesh feature called `name`, or the only one there is.
fn the_mesh(doc: &Document, name: Option<&String>) -> Result<usize, String> {
    let all: Vec<usize> = (0..doc.features.len()).filter(|&i| matches!(doc.features[i].kind, FeatureKind::ImportMesh { .. })).collect();
    let title = |i: usize| if let FeatureKind::ImportMesh { title, .. } = &doc.features[i].kind { title.as_str() } else { "" };
    let listed = || all.iter().map(|&i| doc.features[i].name.as_str()).collect::<Vec<_>>().join(", ");
    match (name, &all[..]) {
        (_, []) => Err("the design has no mesh in it: put one there with fission-app mesh add".into()),
        (None, [one]) => Ok(*one),
        (None, _) => Err(format!("the design has more than one mesh: say which with --name ({})", listed())),
        (Some(n), _) => all.iter().copied().find(|&i| doc.features[i].name == *n || title(i) == *n).ok_or_else(|| format!("the design has no mesh \"{n}\" ({})", listed())),
    }
}

fn find(f: &Flags) -> Result<(String, bool), String> {
    let (design, file) = (Path::new(&f.rest[0]), Path::new(&f.rest[1]));
    let mut doc = load(design)?;
    let index = the_mesh(&doc, f.values.get("name"))?;
    // Read first: what can't be read mustn't take a good one's place.
    let size = meshfile::read(file)?.soup.bounds().map(|(lo, hi)| std::array::from_fn::<f64, 3, _>(|k| hi[k] - lo[k])).ok_or("the mesh is empty")?;
    let new = meshes::keep(file)?;
    let name = doc.features[index].name.clone();
    let FeatureKind::ImportMesh { path, sha256, .. } = &mut doc.features[index].kind else { unreachable!() };
    let same = sha256.eq_ignore_ascii_case(&new);
    *path = std::path::absolute(file).unwrap_or_else(|_| file.into()).to_string_lossy().into_owned();
    *sha256 = new.clone();
    save(&doc, design)?;
    let text = if f.on("json") {
        format!("{:#}", json!({ "design": f.rest[0], "feature": name, "same": same, "sha256": new, "size": size }))
    } else if same {
        format!("{name} is now read from {}: the same file, somewhere else", file.display())
    } else {
        let [x, y, z] = size.map(say);
        format!("{name} is now read from {}: a different file ({x} x {y} x {z} mm before it is scaled), so look over what is built on it", file.display())
    };
    Ok((text, true))
}

// ---- its inside ----

fn hollow(f: &Flags) -> Result<(String, bool), String> {
    let design = Path::new(&f.rest[0]);
    let task = Task::Hollow(Hollow { body: f.values.get("body").cloned(), wall: positive(f, "wall")?, cell: positive(f, "cell")?, replace: f.on("replace") });
    let answer = ask(design, task)?;
    let Answer::Hollow { doc, found } = answer else { return Err("no answer".into()) };
    save(&Document::from_ron(&doc).map_err(|e| e.to_string())?, design)?;
    let text = if f.on("json") {
        format!("{:#}", json!({ "design": f.rest[0], "hollow": found }))
    } else {
        format!("{}\nsaved to {}; to print it: fission-app export {} OUT.3mf", found.describe(), design.display(), quoted(&f.rest[0]))
    };
    Ok((text, found.closed))
}

fn fit(f: &Flags) -> Result<(String, bool), String> {
    let design = Path::new(&f.rest[0]);
    let clearance = match f.num::<f64>("clearance")? {
        Some(v) if !(v >= 0.0 && v.is_finite()) => return Err("--clearance can't be negative".into()),
        v => v,
    };
    let task = Task::Fit(Fit {
        body: f.values.get("body").cloned(),
        parts: f.str("parts").split(',').map(|n| n.trim().to_string()).filter(|n| !n.is_empty()).collect(),
        wall: positive(f, "wall")?,
        clearance,
        turns: f.values.get("turns").map_or(Ok(Turns::Square), |t| Turns::parse(t))?,
        apply: f.on("apply"),
    });
    let Answer::Fit { doc, found } = ask(design, task)? else { return Err("no answer".into()) };
    if let Some(doc) = &doc {
        save(&Document::from_ron(doc).map_err(|e| e.to_string())?, design)?;
    }
    let ok = found.fits || doc.is_some();
    let text = if f.on("json") {
        format!("{:#}", json!({ "design": f.rest[0], "applied": doc.is_some(), "fit": found }))
    } else {
        let mut text = found.describe();
        text += &match (&doc, found.fits, found.best().is_some()) {
            (Some(_), ..) => format!("\nscaled and moved so; saved to {}", design.display()),
            (None, false, true) => "\nto do that: the same again with --apply".into(),
            _ => String::new(),
        };
        text
    };
    Ok((text, ok))
}

fn ask(design: &Path, task: Task) -> Result<Answer, String> {
    let mut kernel = worker::Kernel::new();
    if !design.extension().is_some_and(|e| e.eq_ignore_ascii_case("fission")) {
        return Err(format!("this works on a .fission design, not {}", design.display()));
    }
    let doc = crate::load_design(&design.to_string_lossy(), &mut kernel)?;
    kernel.mesh(&doc, &task)
}
