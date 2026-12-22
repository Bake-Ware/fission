mod app;
mod enclosure;
mod export;
mod gizmo;
mod knobs;
mod mesh;
mod motion;
mod parts;
mod png;
mod render;
#[cfg(test)]
mod parts_tests;
#[cfg(test)]
mod scene_tests;
mod ui;
mod viewport;
mod worker;

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use fission_model::Document;

const USAGE: &str = "\
usage:
  fission-app [design.fission]          open the editor
  fission-app export <design|design.f3d|--sample> <out.stl|out.3mf|out.obj|out.step> [--bodies]
                     [--include-parts] [--assembled] [--piece NAME]
                                        regenerate a design and export it headless: its
                                        scene as one watertight mesh if it has one, else
                                        its bodies (--bodies: the bodies even so).
                                        Library parts stay out unless --include-parts.
                                        A scene in pieces (a case's base and lid) goes on
                                        the bed the way each prints, an .stl for each;
                                        --assembled: where they go together; --piece: one
  fission-app interfere <design> [--joint NAME] [--from A] [--to B] [--steps N]
                        [--tolerance MM3] [--still] [--json]
                                        sweep a joint (default: its limits) and report
                                        where its bodies hit the rest; without a joint,
                                        or with --still, check every body against the
                                        others as built; exit 3 if any collide
  fission-app parts search|list|show|get|add|remove|check|trust|points|place ...
                                        the library of real parts (boards, screens,
                                        switches) to design around: see
                                        fission-app parts --help
  fission-app mesh report|add|find|hollow|fit ...
                                        a sculpt or scan (.stl, .3mf, .obj) to work with: look
                                        it over, put it in a design, hollow it, fit parts
                                        inside; then enclosure --skin makes a case of it: see
                                        fission-app mesh --help
  fission-app enclosure <design> [--parts NAME,NAME] [--style box|soft|hug] ...
                                        a case round the parts placed in a design: a base and
                                        a lid with standoffs, openings and screws or snaps,
                                        checked and ready to print: see
                                        fission-app enclosure --help
  fission-app render <design> <out.png> [--view front] [--mode wireframe|xray] [--section x]
                                        one picture, headless
  fission-app animate <design> --out <out.gif|out.mp4|folder> [--joint NAME | --sweep x]
                                        a joint moving, or a section going through the model
  fission-app review <design> --out <folder>
                                        a set of pictures (views, a section, an x-ray) and
                                        a contact sheet of them
                                        (all options: fission-app render --help)
  fission-app knobs <design> [--json]   list the design's knobs: the values it offers to turn
  fission-app knobs <design> --set KNOB=VALUE... [--out FILE.fission]
                                        turn knobs and save the design, once it's known to
                                        build. export, render, animate, review and interfere
                                        take --set too, for that one run; the file stays as
                                        it is
  fission-app install-desktop           add a launcher + icon to ~/.local/share";

fn main() -> ExitCode {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info,wgpu_core=warn,wgpu_hal=warn,naga=warn"))
        .init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("export") => {
            let (args, sets) = match knobs::take_sets(&args[1..]) {
                Ok(taken) => taken,
                Err(e) => return fail(e),
            };
            let f = match flags_and_rest(&args, &["bodies", "include-parts", "assembled"]) {
                Ok(f) => f,
                Err(e) => return fail(e),
            };
            let how = worker::PrintAs { assembled: f.on("assembled"), piece: f.values.get("piece").cloned() };
            match (f.design.as_deref(), f.rest.as_slice()) {
                (Some(input), [output]) if f.values.keys().all(|k| k == "piece") => export_cli(input, Path::new(output), f.on("bodies"), f.on("include-parts"), &how, &sets),
                _ => usage_error(),
            }
        }
        Some("interfere") => interfere_cli(&args[1..]),
        Some("animate") => render::cli::animate(&args[1..]),
        Some("render") => render::cli::render(&args[1..]),
        Some("review") => render::cli::review(&args[1..]),
        Some("enclosure") => enclosure::cli::run(&args[1..]),
        Some("knobs") => knobs::cli(&args[1..]),
        Some("parts") => parts::run(&args[1..]),
        Some("mesh") => mesh::run(&args[1..]),
        Some("install-desktop") => install_desktop(),
        Some("kernel-worker") => worker::run_worker(args.get(1).map_or("", String::as_str)),
        Some("-h" | "--help") => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        Some(path) if !path.starts_with('-') => run_gui(Some(PathBuf::from(path))),
        Some(_) => usage_error(),
        // Reopen the last design, unless a demo script sets the scene.
        None => run_gui(std::env::var_os("FISSION_DEMO").is_none().then(app::last_file).flatten()),
    }
}

fn usage_error() -> ExitCode {
    eprintln!("{USAGE}");
    ExitCode::from(2)
}

fn run_gui(path: Option<PathBuf>) -> ExitCode {
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("Fission")
            .with_app_id("fission")
            .with_inner_size([1400.0, 900.0])
            .with_min_inner_size([800.0, 500.0])
            .with_icon(app_icon()),
        ..Default::default()
    };
    let result = eframe::run_native("Fission", options, Box::new(|cc| Ok(Box::new(app::FissionApp::new(cc, path)))));
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("fission: {e}");
            ExitCode::FAILURE
        }
    }
}

/// A cube split in two along a glowing cut, on a dark rounded tile
/// (`assets/icon.svg`, rasterized to raw RGBA).
fn app_icon() -> eframe::egui::IconData {
    const N: u32 = 256;
    let rgba = include_bytes!("../assets/icon-256.rgba").to_vec();
    debug_assert_eq!(rgba.len(), (N * N * 4) as usize);
    eframe::egui::IconData { rgba, width: N, height: N }
}

/// Wayland compositors take the window icon from a .desktop file matching the
/// app id ("fission"), so write one plus the icon as a PNG.
fn install_desktop() -> ExitCode {
    let Some(home) = std::env::var_os("HOME").map(PathBuf::from) else {
        eprintln!("fission: HOME is not set");
        return ExitCode::FAILURE;
    };
    let exe = match std::env::current_exe() {
        Ok(exe) => exe,
        Err(e) => {
            eprintln!("fission: can't find own path: {e}");
            return ExitCode::FAILURE;
        }
    };
    let icon = app_icon();
    let icon_path = home.join(".local/share/icons/hicolor/256x256/apps/fission.png");
    let desktop_path = home.join(".local/share/applications/fission.desktop");
    let desktop = format!(
        "[Desktop Entry]\nType=Application\nName=Fission\nComment=Parametric CAD\nExec={} %f\nIcon={}\n\
         Terminal=false\nCategories=Graphics;Engineering;3DGraphics;\nMimeType=application/x-fission;\n\
         StartupWMClass=fission\n",
        exe.display(),
        // A path, not a theme name: desktops cache name lookups until
        // re-login, so a new icon under the old name wouldn't show.
        icon_path.display()
    );
    let result = (|| -> std::io::Result<()> {
        // Earlier versions wrote a 64 px icon that would shadow this one.
        let _ = std::fs::remove_file(home.join(".local/share/icons/hicolor/64x64/apps/fission.png"));
        std::fs::create_dir_all(icon_path.parent().unwrap())?;
        std::fs::write(&icon_path, png::encode_rgba(icon.width, icon.height, &icon.rgba))?;
        std::fs::create_dir_all(desktop_path.parent().unwrap())?;
        std::fs::write(&desktop_path, desktop)
    })();
    match result {
        Ok(()) => {
            println!("wrote {}\nwrote {}", desktop_path.display(), icon_path.display());
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("fission: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Read a design (.fission, a Fusion .f3d, or `--sample`) with its
/// parameters applied.
fn load_design(input: &str, kernel: &mut worker::Kernel) -> Result<Document, String> {
    let mut doc = if input == "--sample" {
        Document::sample()
    } else if input.to_ascii_lowercase().ends_with(".f3d") {
        // A Fusion design: replay its timeline.
        let timeline = fission_f3d::read_timeline(Path::new(input)).map_err(|e| format!("{input}: {e}"))?;
        let name = Path::new(input).file_stem().and_then(|s| s.to_str()).unwrap_or("Imported");
        let mut rebuild = |doc: &Document| match kernel.regenerate(doc, None) {
            Ok(r) => r.bodies.into_iter().map(|b| (b.created_by, b.mesh)).collect(),
            Err(_) => Vec::new(),
        };
        fission_model::f3d::document_with(&timeline, name, &mut rebuild).doc
    } else {
        let text = std::fs::read_to_string(input).map_err(|e| format!("can't read {input}: {e}"))?;
        Document::read_from(Path::new(input), &text).map_err(|e| format!("{input}: {e}"))?
    };
    for problem in doc.apply_expressions() {
        eprintln!("fission: {problem}");
    }
    Ok(doc)
}

/// `--name value` options after a positional design argument.
struct Flags {
    design: Option<String>,
    values: std::collections::HashMap<String, String>,
    switches: Vec<String>,
    /// What comes after the design.
    rest: Vec<String>,
}

fn flags(args: &[String], switches: &[&str]) -> Result<Flags, String> {
    let f = flags_and_rest(args, switches)?;
    match f.rest.first() {
        Some(a) => Err(format!("unexpected argument '{a}'")),
        None => Ok(f),
    }
}

fn flags_and_rest(args: &[String], switches: &[&str]) -> Result<Flags, String> {
    let mut out = Flags { design: None, values: Default::default(), switches: Vec::new(), rest: Vec::new() };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if let Some(name) = a.strip_prefix("--").filter(|&n| n != "sample") {
            if switches.contains(&name) {
                out.switches.push(name.into());
            } else {
                let v = it.next().ok_or(format!("--{name} needs a value"))?;
                out.values.insert(name.into(), v.clone());
            }
        } else if out.design.is_none() {
            out.design = Some(a.clone());
        } else {
            out.rest.push(a.clone());
        }
    }
    Ok(out)
}

impl Flags {
    fn num<T: std::str::FromStr>(&self, name: &str) -> Result<Option<T>, String> {
        self.values.get(name).map(|v| v.parse().map_err(|_| format!("--{name}: '{v}' isn't a number"))).transpose()
    }
    fn str(&self, name: &str) -> &str {
        self.values.get(name).map_or("", String::as_str)
    }
    fn on(&self, name: &str) -> bool {
        self.switches.iter().any(|s| s == name)
    }
}

fn fail(message: impl std::fmt::Display) -> ExitCode {
    eprintln!("fission: {message}");
    ExitCode::FAILURE
}

fn interfere_cli(args: &[String]) -> ExitCode {
    let run = || -> Result<ExitCode, String> {
        let (args, sets) = knobs::take_sets(args)?;
        let f = flags(&args, &["json", "still"])?;
        let design = f.design.clone().ok_or("interfere needs a design")?;
        let mut kernel = worker::Kernel::new();
        let mut doc = load_design(&design, &mut kernel)?;
        knobs::apply(&mut doc, &sets)?;
        if f.on("still") || (doc.joints().is_empty() && f.str("joint").is_empty()) {
            return parts::interfere_still(&doc, &mut kernel, f.num("tolerance")?.unwrap_or(motion::INTERFERENCE_TOLERANCE), f.on("json"));
        }
        let joint = doc.joint(f.str("joint"))?;
        let from = f.num("from")?.unwrap_or(joint.min);
        let to = f.num("to")?.unwrap_or(joint.max);
        let steps = f.num("steps")?.unwrap_or(25usize);
        let tolerance = f.num("tolerance")?.unwrap_or(motion::INTERFERENCE_TOLERANCE);
        let values = fission_model::motion::steps(from, to, steps);
        let sweep = kernel.sweep(&doc, &joint.name, &values, tolerance)?;
        let collides = sweep.collides(tolerance);
        if f.on("json") {
            println!("{}", serde_json_like(&sweep, collides));
        } else {
            let unit = if joint.motion == fission_model::JointMotion::Revolute { "deg" } else { "mm" };
            println!("{} ({}, limits {} to {} {unit}, built at {}): {} steps from {from} to {to}", joint.name, joint.motion.label().to_lowercase(), joint.min, joint.max, joint.value, values.len());
            for s in &sweep.samples {
                let pairs: Vec<String> = s.pairs.iter().map(|(a, b, v)| format!("{a} x {b} {v:.2}")).collect();
                let mark = if s.overlap > tolerance { "HIT  " } else { "clear" };
                println!("  {:>9.3} {unit}  {mark} {:>10.2} mm3  {}", s.value, s.overlap, pairs.join("; "));
            }
            match sweep.clear {
                Some((lo, hi)) => println!("clear from {lo} to {hi} {unit}"),
                None => println!("collides at its built value"),
            }
            if collides {
                let worst = sweep.samples.iter().max_by(|a, b| a.overlap.total_cmp(&b.overlap)).unwrap();
                println!("worst overlap {:.2} mm3 at {} {unit}", worst.overlap, worst.value);
            } else {
                println!("no interference");
            }
        }
        Ok(if collides { ExitCode::from(3) } else { ExitCode::SUCCESS })
    };
    run().unwrap_or_else(fail)
}

/// The sweep as JSON.
fn serde_json_like(sweep: &fission_model::motion::Sweep, collides: bool) -> String {
    let q = |s: &str| format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""));
    let samples: Vec<String> = sweep
        .samples
        .iter()
        .map(|s| {
            let pairs: Vec<String> = s.pairs.iter().map(|(a, b, v)| format!("{{\"moving\":{},\"fixed\":{},\"overlap\":{v}}}", q(a), q(b))).collect();
            format!("{{\"value\":{},\"overlap\":{},\"pairs\":[{}]}}", s.value, s.overlap, pairs.join(","))
        })
        .collect();
    let clear = sweep.clear.map_or("null".into(), |(lo, hi)| format!("[{lo},{hi}]"));
    format!("{{\"joint\":{},\"collides\":{collides},\"clear\":{clear},\"samples\":[{}]}}", q(&sweep.joint), samples.join(","))
}

/// Print each feature's error or warning; true if any feature failed.
pub(crate) fn report_problems(doc: &fission_model::Document, status: &[fission_model::FeatureStatus]) -> bool {
    let mut failed = false;
    for (feature, status) in doc.features.iter().zip(status) {
        match status {
            fission_model::FeatureStatus::Error(message) => {
                eprintln!("fission: {}: {message}", feature.name);
                failed = true;
            }
            fission_model::FeatureStatus::Warning(message) => eprintln!("fission: warning: {}: {message}", feature.name),
            _ => {}
        }
    }
    failed
}

fn export_cli(input: &str, output: &Path, bodies_only: bool, include_parts: bool, how: &worker::PrintAs, sets: &knobs::Sets) -> ExitCode {
    // All kernel work goes through the worker process, so a design that
    // crashes OpenCascade loses only the crashing feature, as in the editor.
    let mut kernel = worker::Kernel::new();
    let mut doc = match load_design(input, &mut kernel) {
        Ok(doc) => doc,
        Err(e) => return fail(e),
    };
    if let Err(e) = knobs::apply(&mut doc, sets) {
        return fail(e);
    }
    if bodies_only {
        doc.scene = None;
    }
    // The timeline's state, for its problems; the export makes the scene.
    let timeline = Document { scene: None, ..doc.clone() };
    let regen = match kernel.regenerate(&timeline, None) {
        Ok(regen) => regen,
        Err(e) => {
            eprintln!("fission: {e}");
            return ExitCode::FAILURE;
        }
    };
    let failed = report_problems(&doc, &regen.status);
    if failed && !sets.is_empty() {
        return fail(format!("the design doesn't build with {}, so nothing was exported", knobs::describe(sets)));
    }
    match kernel.export(&doc, &[], output, include_parts, how) {
        Ok(summary) => {
            println!("{summary}");
            if failed { ExitCode::from(3) } else { ExitCode::SUCCESS }
        }
        Err(e) => {
            eprintln!("fission: {e}");
            ExitCode::FAILURE
        }
    }
}
