//! `fission-app knobs`: list a design's knobs, and turn them, into the file
//! or (`--set` on the other commands) for one export or render.

use std::path::Path;
use std::process::ExitCode;

use fission_model::knobs::{edit_expressions, with_unit};
use fission_model::{Document, KnobState};

use crate::worker;

/// `--set name=value` pairs, in the order given.
pub type Sets = Vec<(String, String)>;

/// Take every `--set name=value` out of `args`.
pub fn take_sets(args: &[String]) -> Result<(Vec<String>, Sets), String> {
    let (mut rest, mut sets) = (Vec::new(), Sets::new());
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let pair = match a.strip_prefix("--set=") {
            Some(pair) => pair,
            None if a == "--set" => it.next().ok_or("--set needs a knob and a value: --set wrist=62")?,
            None => {
                rest.push(a.clone());
                continue;
            }
        };
        let (name, value) = pair.split_once('=').ok_or(format!("--set {pair}: write it as knob=value"))?;
        sets.push((name.trim().into(), value.trim().into()));
    }
    Ok((rest, sets))
}

/// Turn the knobs in `sets`, all or none.
pub fn apply(doc: &mut Document, sets: &Sets) -> Result<(), String> {
    let mut next = doc.clone();
    // One at a time, whatever the order: two may only make sense together.
    let mut left: Vec<&(String, String)> = sets.iter().collect();
    while !left.is_empty() {
        let mut first_error = None;
        let before = left.len();
        left.retain(|(name, value)| match next.set_knob(name, value) {
            Ok(_) => false,
            Err(e) => {
                first_error.get_or_insert(e);
                true
            }
        });
        if left.len() == before {
            return Err(first_error.unwrap_or_default());
        }
    }
    *doc = next;
    Ok(())
}

/// What stops `doc` from building: failed features, and its scene.
fn build_problems(doc: &Document, kernel: &mut worker::Kernel) -> Result<Vec<String>, String> {
    let regen = kernel.regenerate(doc, None)?;
    Ok(problems(doc, &regen))
}

/// What in a rebuilt design didn't build.
pub fn problems(doc: &Document, regen: &worker::RegenResult) -> Vec<String> {
    let features = doc.features.iter().zip(&regen.status).filter_map(|(f, s)| match s {
        fission_model::FeatureStatus::Error(e) => Some(format!("{}: {e}", f.name)),
        _ => None,
    });
    let scene = regen.errors.iter().filter(|_| doc.scene.is_some() && regen.scene.is_empty()).cloned();
    features.chain(scene).collect()
}

/// `fission-app knobs <design> [--json] [--set knob=value]... [--out FILE]`
pub fn cli(args: &[String]) -> ExitCode {
    match run(args) {
        Ok(text) => {
            println!("{text}");
            ExitCode::SUCCESS
        }
        Err(e) => crate::fail(e),
    }
}

fn run(args: &[String]) -> Result<String, String> {
    let (args, sets) = take_sets(args)?;
    let f = crate::flags(&args, &["json"])?;
    if let Some(unknown) = f.values.keys().find(|k| *k != "out") {
        return Err(format!("knobs has no --{unknown}"));
    }
    let input = f.design.clone().ok_or("knobs needs a design")?;
    let mut kernel = worker::Kernel::new();
    let mut doc = crate::load_design(&input, &mut kernel)?;
    let mut notes = String::new();
    if !sets.is_empty() {
        let was = doc.clone();
        apply(&mut doc, &sets)?;
        // In range isn't always buildable: try it before touching the file.
        let new = build_problems(&doc, &mut kernel)?;
        if !new.is_empty() {
            let old = build_problems(&was, &mut kernel)?;
            if let Some(p) = new.iter().find(|p| !old.contains(p)) {
                return Err(format!("the design doesn't build with {}, so nothing was saved: {p}", describe(&sets)));
            }
        }
        let output = f.values.get("out").cloned().unwrap_or_else(|| input.clone());
        save(&input, &output, &doc)?;
        notes = format!("saved {} to {output}", describe(&sets));
    } else if f.values.contains_key("out") {
        return Err("--out goes with --set".into());
    }
    let knobs = doc.knobs();
    Ok(if f.on("json") {
        json(&doc.name, &knobs)
    } else {
        let list = table(&knobs);
        if notes.is_empty() { list } else { format!("{notes}\n{list}") }
    })
}

/// `wrist=62, ribs=3`.
pub fn describe(sets: &Sets) -> String {
    sets.iter().map(|(n, v)| format!("{n}={v}")).collect::<Vec<_>>().join(", ")
}

/// Write `doc`, which came from `input`, to `output`; the text of a design
/// file keeps its comments and layout.
fn save(input: &str, output: &str, doc: &Document) -> Result<(), String> {
    if !output.to_ascii_lowercase().ends_with(".fission") {
        return Err(format!("knobs are saved in a .fission file: add --out NAME.fission (not '{output}')"));
    }
    // Mesh files are named from the design's folder, so in another folder
    // its text can't stay as it is.
    let moved = doc.has_meshes() && Path::new(input).parent() != Path::new(output).parent();
    let edited = std::fs::read_to_string(input).ok().filter(|_| !moved).and_then(|text| edit_expressions(&text, doc));
    let text = match edited {
        Some(text) => text,
        None => doc.written_to(Path::new(output)).map_err(|e| e.to_string())?,
    };
    // Whole or not at all: a full disk mustn't cost the design.
    let path = Path::new(output);
    let part = path.with_extension("fission.part");
    std::fs::write(&part, text).and_then(|()| std::fs::rename(&part, path)).map_err(|e| {
        let _ = std::fs::remove_file(&part);
        format!("can't write {output}: {e}")
    })
}

fn table(knobs: &[KnobState]) -> String {
    if knobs.is_empty() {
        return "this design has no knobs (see docs/scenes.md on making them)".into();
    }
    let mut groups: Vec<&str> = Vec::new();
    for k in knobs {
        if !groups.contains(&k.group.as_str()) {
            groups.push(&k.group);
        }
    }
    let wide = |f: fn(&KnobState) -> usize| knobs.iter().map(f).max().unwrap_or(0);
    let (name, label) = (wide(|k| k.name.chars().count()), wide(|k| k.label.chars().count()));
    let mut lines = Vec::new();
    for group in groups {
        if !group.is_empty() {
            lines.push(group.to_string());
        }
        for k in knobs.iter().filter(|k| k.group == group) {
            let value = k.value.map_or("?".into(), |v| with_unit(v, k.quantity));
            let step = if k.step > 0.0 { format!(" by {}", k.step) } else { String::new() };
            let problem = k.problem.as_ref().map_or(String::new(), |p| format!("  PROBLEM: {p}"));
            lines.push(format!("  {:<name$}  {:<label$}  {value:>10}   {} to {}{step}{problem}", k.name, k.label, k.min, k.max));
        }
    }
    lines.join("\n")
}

fn json(design: &str, knobs: &[KnobState]) -> String {
    let list: Vec<String> = knobs
        .iter()
        .map(|k| {
            format!(
                "{{\"name\":{},\"label\":{},\"group\":{},\"value\":{},\"unit\":{},\"min\":{},\"max\":{},\"step\":{},\"problem\":{}}}",
                quote(&k.name),
                quote(&k.label),
                quote(&k.group),
                k.value.map_or("null".into(), |v| v.to_string()),
                quote(k.unit()),
                number(k.min),
                number(k.max),
                number(k.step),
                k.problem.as_deref().map_or("null".into(), quote)
            )
        })
        .collect();
    format!("{{\"design\":{},\"knobs\":[{}]}}", quote(design), list.join(","))
}

fn number(v: f64) -> String {
    if v.is_finite() { v.to_string() } else { "null".into() }
}

fn quote(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split(' ').map(String::from).collect()
    }

    #[test]
    fn sets_come_out_of_the_arguments_wherever_they_are() {
        let (rest, sets) = take_sets(&args("a.fission --set wrist=62 --size 10x10 --set=ribs=3")).unwrap();
        assert_eq!(rest, args("a.fission --size 10x10"));
        assert_eq!(sets, [("wrist".into(), "62".into()), ("ribs".into(), "3".into())]);
        assert!(take_sets(&args("a --set")).is_err() && take_sets(&args("a --set wrist")).is_err());
    }

    /// Two walls that must stay apart: `inner` under `outer`.
    fn pair() -> Document {
        Document::from_ron(
            r#"(name: "P", marker: 1, features: [(name: "Ring", kind: Extrude(
                sketch: Circle(plane: XY, offset: 0, center: (0, 0), radius: 5), distance: 1, symmetric: false, operation: NewBody),
                exprs: { "distance": "sqrt(outer - inner)" })],
            parameters: [
                (name: "inner", expression: "10", knob: Some((min: 0, max: 100, group: "Size"))),
                (name: "outer", expression: "20", knob: Some((label: "Outer \"rim\"", min: 0, max: 100, step: 0.5, group: "Size"))),
            ])"#,
        )
        .unwrap()
    }

    #[test]
    fn knobs_that_only_work_together_are_set_together() {
        let mut doc = pair();
        // 30 alone is past the outer wall; with 40 it's fine, in either order.
        assert!(apply(&mut doc, &vec![("inner".into(), "30".into())]).is_err());
        apply(&mut doc, &vec![("inner".into(), "30".into()), ("outer".into(), "40".into())]).unwrap();
        assert_eq!(doc.parameters[0].expression, "30 mm");
        // All or none.
        let was = doc.clone();
        assert!(apply(&mut doc, &vec![("outer".into(), "50".into()), ("inner".into(), "101".into())]).unwrap_err().contains("goes from 0 mm to 100 mm"));
        assert_eq!(doc, was);
    }

    #[test]
    fn lists_read_well_and_parse() {
        let doc = pair();
        let text = table(&doc.knobs());
        assert_eq!(text, "Size\n  inner  inner             10 mm   0 to 100\n  outer  Outer \"rim\"       20 mm   0 to 100 by 0.5");
        assert_eq!(
            json("P", &doc.knobs()[1..]),
            r#"{"design":"P","knobs":[{"name":"outer","label":"Outer \"rim\"","group":"Size","value":20,"unit":"mm","min":0,"max":100,"step":0.5,"problem":null}]}"#
        );
    }
}
