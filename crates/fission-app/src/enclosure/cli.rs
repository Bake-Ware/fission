//! `fission-app enclosure`: a case from placed parts in one call, or any of
//! its steps alone.

use std::path::Path;
use std::process::ExitCode;

use fission_model::Document;
use serde::{Deserialize, Serialize};
use serde_json::json;

use super::alone::Alone;
use super::check::Check;
use super::{say, Fasten, Options, Report, Style, Vec3};
use crate::worker;

const HELP: &str = "\
usage: fission-app enclosure <design> [options]
A case round the library parts placed in a design: a shell with room for each,
standoffs under their own mounting holes, openings for the ports, buttons and
screens the library names, a lid with a lip, and screws into captive nuts. Then
it is checked: every piece closed, no wall too thin, every part and the lid can
go straight in. Exit 3 if something doesn't fit.

The case is the design's scene: ordinary nodes, with knobs for the wall, the
clearance, the split and the corners (fission-app knobs). It follows the parts
when they are moved. Run it again to plan it afresh; the knobs stay as they are.

  --parts NAME,NAME     what goes in it (default: every library part in the design)
  --style box|soft|hug  a round-cornered box; one soft outline round everything; or
                        each part's own shape flowing into the next (default: box)
  --wall MM  --clearance MM  --corner MM  --blend MM
                        the wall (2), the room round each part (0.5), the radius of
                        the upright corners (5), and of a hugging case's seams (6)
  --size X,Y,Z          instead of growing one: a box this big outside
  --skin NAME           instead of growing one: a body of the design, or a node its
                        scene defines, as the outside. Any shape will do; the check
                        says by how much a part doesn't fit in it
  --up X,Y,Z            which way the lid comes off and the parts go in (0,0,1)
  --split MM            how far up the case comes apart, from the bottom of the parts
                        (of the skin, if that is given). Default: through the middle
                        of the ports in its sides, or halfway up
  --split-normal X,Y,Z  the way that plane faces, when it isn't level
  --no-lid              all one closed piece, for a shell to cut open yourself
  --fasten M2|M2.5|M3|M4|snap|none
                        what holds it shut (M2.5 screws into captive nuts)
  --count N             how many screws or hooks (default: by size, 2 or 4)
  --lip MM              how far the lid's lip goes into the base (2.5; 0: none)
  --cell MM             the mesh cells of its curved parts (0.4)
  --replace             the design has a scene that isn't a case: put one in its place
  --no-check            don't mesh and check it (quicker)
  --out FILE.fission    save the design there (default: where it came from)
  --export FILE         and write the pieces, laid out to print (.3mf, .stl, .obj)
  --json                what was made, skipped and measured, as JSON

Steps on their own:
  enclosure check <design> [--json]     check the case a design has, as it is now
  enclosure box <out.fission> --size X,Y,Z [--wall MM] [--corner MM] [--open]
                        a hollow box; --open: without its top
  enclosure standoffs <design> --part NAME --height MM [--plate MM]
                        standoffs under a part's mounting holes, joined to the scene
  enclosure split <design> [--body NAME] --at X,Y,Z [--normal X,Y,Z]
                        the scene, or a body, in two pieces (--normal: 0,0,1)
  enclosure snap <design> --at X,Y,Z [--wide X,Y,Z] [--deep MM]
                        a snap hook between the scene's two pieces, where they meet";

/// What the kernel's process is asked for.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Task {
    Case(Box<Options>),
    Alone(Alone),
    Check,
}

/// Only [`Task::Check`] is ever compared.
impl PartialEq for Task {
    fn eq(&self, other: &Task) -> bool {
        matches!((self, other), (Task::Check, Task::Check))
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Answer {
    /// The design with the case in it.
    pub doc: String,
    pub report: Report,
    pub check: Option<Check>,
    /// A line on each piece as it is printed.
    pub pieces: Vec<String>,
}

const SWITCHES: [&str; 6] = ["json", "no-lid", "replace", "no-check", "open", "help"];
const VALUES: [&str; 25] = [
    "parts", "style", "wall", "clearance", "corner", "blend", "size", "skin", "up", "split", "split-normal", "fasten", "count", "lip", "cell", "out", "export", "part", "height", "plate", "body", "at", "normal",
    "wide", "deep",
];

pub fn run(args: &[String]) -> ExitCode {
    if args.is_empty() || args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    match work(args) {
        Ok((text, ok)) => {
            println!("{text}");
            if ok { ExitCode::SUCCESS } else { ExitCode::from(3) }
        }
        Err(e) => crate::fail(e),
    }
}

fn triple(f: &crate::Flags, name: &str) -> Result<Option<Vec3>, String> {
    let Some(text) = f.values.get(name) else { return Ok(None) };
    let parts: Vec<f64> = text.split([',', 'x']).map(|n| n.trim().parse().ok().filter(|v: &f64| v.is_finite()).ok_or_else(|| format!("--{name}: '{n}' isn't a number"))).collect::<Result<_, _>>()?;
    parts.try_into().map(Some).map_err(|_| format!("--{name} takes X,Y,Z"))
}

fn length(f: &crate::Flags, name: &str) -> Result<Option<f64>, String> {
    let v: Option<f64> = f.num(name)?;
    if v.is_some_and(|v| !v.is_finite()) { Err(format!("--{name}: that isn't a length")) } else { Ok(v) }
}

pub(super) fn options(f: &crate::Flags) -> Result<Options, String> {
    let d = Options::default();
    let names = f.str("parts").split(',').map(|n| n.trim().to_string()).filter(|n| !n.is_empty()).collect();
    let options = Options {
        parts: names,
        skin: f.values.get("skin").cloned(),
        size: triple(f, "size")?,
        style: f.values.get("style").map_or(Ok(d.style), |s| Style::parse(s))?,
        wall: length(f, "wall")?,
        clearance: length(f, "clearance")?,
        corner: length(f, "corner")?,
        blend: length(f, "blend")?,
        up: triple(f, "up")?.unwrap_or(d.up),
        split: length(f, "split")?,
        split_normal: triple(f, "split-normal")?,
        whole: f.on("no-lid"),
        fasten: f.values.get("fasten").map_or(Ok(d.fasten), |s| Fasten::parse(s))?,
        count: f.num("count")?.unwrap_or(0),
        lip: length(f, "lip")?.unwrap_or(d.lip).max(0.0),
        cell: length(f, "cell")?.unwrap_or(d.cell).clamp(0.05, 5.0),
        replace: f.on("replace"),
    };
    if options.skin.is_some() && options.size.is_some() {
        return Err("--skin and --size are two ways to say what the outside is: give one".into());
    }
    Ok(options)
}

fn work(args: &[String]) -> Result<(String, bool), String> {
    let f = crate::flags_and_rest(args, &SWITCHES)?;
    if let Some(unknown) = f.values.keys().find(|k| !VALUES.contains(&k.as_str())) {
        return Err(format!("enclosure has no --{unknown} (see fission-app enclosure --help)"));
    }
    // A step's name, unless a design is called that.
    let first = f.design.clone().ok_or("enclosure needs a design")?;
    let step = ["check", "box", "standoffs", "split", "snap"].into_iter().find(|s| *s == first && !f.rest.is_empty());
    let design = match (step, &f.rest[..]) {
        (None, []) => first,
        (Some(_), [design]) => design.clone(),
        (_, rest) => return Err(format!("unexpected argument '{}'", rest.last().unwrap())),
    };
    let need = |name: &str| format!("enclosure {} needs --{name}", step.unwrap_or(""));
    let task = match step {
        Some("check") => Task::Check,
        Some("box") => {
            let size = triple(&f, "size")?.ok_or_else(|| need("size"))?;
            Task::Case(Box::new(Options { parts: vec!["none".into()], size: Some(size), whole: true, ..options(&f)? }))
        }
        Some("standoffs") => Task::Alone(Alone::Standoffs {
            part: f.values.get("part").cloned().ok_or_else(|| need("part"))?,
            height: length(&f, "height")?.filter(|h| *h > 0.0).ok_or_else(|| need("height"))?,
            plate: length(&f, "plate")?.unwrap_or(0.0).max(0.0),
        }),
        Some("split") => Task::Alone(Alone::Split {
            body: f.values.get("body").cloned(),
            at: triple(&f, "at")?.ok_or_else(|| need("at"))?,
            normal: triple(&f, "normal")?.unwrap_or([0.0, 0.0, 1.0]),
        }),
        Some("snap") => Task::Alone(Alone::Snap { at: triple(&f, "at")?.ok_or_else(|| need("at"))?, wide: triple(&f, "wide")?, deep: length(&f, "deep")?.unwrap_or(8.0) }),
        _ => Task::Case(Box::new(options(&f)?)),
    };

    let mut kernel = worker::Kernel::new();
    let new = step == Some("box") && !Path::new(&design).exists();
    let doc = if new {
        Document { name: Path::new(&design).file_stem().and_then(|s| s.to_str()).unwrap_or("Box").into(), ..Document::default() }
    } else {
        crate::load_design(&design, &mut kernel)?
    };
    let output = f.values.get("out").cloned().unwrap_or_else(|| design.clone());
    let checking = task == Task::Check;
    if !checking && !output.to_ascii_lowercase().ends_with(".fission") {
        return Err(format!("the case is saved in a .fission file: add --out NAME.fission (not '{output}')"));
    }
    let answer = kernel.enclosure(&doc, &task, checking || !f.on("no-check"))?;
    let mut doc = Document::from_ron(&answer.doc).map_err(|e| e.to_string())?;
    if step == Some("box") && f.on("open") {
        open_top(&mut doc, triple(&f, "size")?.expect("a box has a size"))?;
    }
    let mut saved = String::new();
    if !checking {
        let text = doc.to_ron().map_err(|e| e.to_string())?;
        // Whole or not at all: a full disk mustn't cost the design.
        let part = Path::new(&output).with_extension("fission.part");
        std::fs::write(&part, text).and_then(|()| std::fs::rename(&part, &output)).map_err(|e| format!("can't write {output}: {e}"))?;
        saved = format!("saved to {output}");
    }
    let exported = match f.values.get("export") {
        Some(path) => Some(kernel.export(&doc, &[], Path::new(path), false, &Default::default())?),
        None => None,
    };
    let ok = answer.check.as_ref().is_none_or(|c| c.fits);
    let text = if f.on("json") {
        let r = &answer.report;
        let knobs: Vec<_> = doc.knobs().iter().map(|k| json!({ "name": k.name, "label": k.label, "value": k.value, "min": k.min, "max": k.max })).collect();
        format!("{:#}", json!({
            "design": if checking { &design } else { &output }, "fits": ok, "made": r.made, "skipped": r.skipped, "warnings": r.warnings, "hardware": r.hardware,
            "knobs": knobs, "check": answer.check, "exported": exported,
        }))
    } else {
        describe(&answer, &saved, exported.as_deref())
    };
    Ok((text, ok))
}

/// Take the top off a box made round nothing: everything over its walls'
/// upper wall.
fn open_top(doc: &mut Document, size: Vec3) -> Result<(), String> {
    use fission_model::scene::{Node, On, Shape};
    let scene = doc.scene.as_mut().ok_or("there is no box")?;
    let piece = scene.pieces.first_mut().ok_or("there is no box")?;
    let far = 400.0;
    let over = Node::Exact(Shape::Box { center: super::mm3([0.0, 0.0, far / 2.0]), size: super::mm3([2.0 * far, 2.0 * far, far]), round: 0.0.into() });
    let at = [0.0.into(), 0.0.into(), format!("{} - {}", say(size[2]), super::WALL).as_str().into()];
    piece.node = super::cut(piece.node.clone(), vec![super::place(over, On::World, at, [0.0, 0.0, 1.0], None)]);
    Ok(())
}

fn describe(a: &Answer, saved: &str, exported: Option<&str>) -> String {
    let mut out = Vec::new();
    let mut list = |title: &str, lines: Vec<String>| {
        if !lines.is_empty() {
            out.push(title.to_string());
            out.extend(lines.into_iter().map(|l| format!("  {l}")));
        }
    };
    list("made:", a.report.made.clone());
    list("skipped:", a.report.skipped.iter().map(|s| format!("{}: {}", s.what, s.why)).collect());
    list("have at hand:", a.report.hardware.clone());
    list("warnings:", a.report.warnings.clone());
    list("pieces:", a.pieces.clone());
    if let Some(c) = &a.check {
        let mut lines: Vec<String> = c
            .pieces
            .iter()
            .map(|p| {
                let wall = p.wall.map_or(String::new(), |w| format!(", wall at least {} mm", say(w)));
                format!("{}: {} x {} x {} mm{wall}", p.name, say(p.size[0]), say(p.size[1]), say(p.size[2]))
            })
            .collect();
        lines.extend(c.parts.iter().map(|p| format!("{}: {} mm of room at the tightest", p.name, say(p.room))));
        if !c.order.is_empty() {
            lines.push(format!("goes together: {}, then the lid", c.order.join(", ")));
        }
        list("measured:", lines);
        list("PROBLEMS:", c.problems.clone());
        if c.fits {
            out.push("it fits".into());
        }
    }
    out.extend([saved.to_string(), exported.unwrap_or("").to_string()].into_iter().filter(|l| !l.is_empty()));
    out.join("\n")
}
