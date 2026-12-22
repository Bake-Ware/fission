mod animate;
mod app;
mod export;
mod gizmo;
mod knobs;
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
                     [--include-parts]
                                        regenerate a design and export it headless: its
                                        scene as one watertight mesh if it has one, else
                                        its bodies (--bodies: the bodies even so).
                                        Library parts stay out unless --include-parts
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
  fission-app animate <design> --out <dir|out.gif|out.mp4> [--joint NAME] [--from A]
                      [--to B] [--frames N] [--pingpong] [--view home|front|top|right|...]
                      [--size WxH] [--fps N] [--dark]
                                        render a joint sweep headless (gif/mp4 need ffmpeg)
  fission-app render <design> <out.png> [--size WxH] [--view home|front|back|top|bottom|
                     right|left] [--azimuth DEG] [--elevation DEG] [--zoom F]
                     [--box x0,y0,z0,x1,y1,z1] [--target x,y,z] [--distance MM]
                     [--fov DEG] [--dark] [--no-grid]
                                        render one still headless; frames the whole
                                        model unless a box is given
  fission-app knobs <design> [--json]   list the design's knobs: the values it offers to turn
  fission-app knobs <design> --set KNOB=VALUE... [--out FILE.fission]
                                        turn knobs and save the design, once it's known to
                                        build. export, render, interfere and animate take
                                        --set too, for that one run; the file stays as it is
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
            let (bodies, parts) = (args.iter().any(|a| a == "--bodies"), args.iter().any(|a| a == "--include-parts"));
            let rest: Vec<&String> = args.iter().filter(|a| *a != "--bodies" && *a != "--include-parts").collect();
            match rest.as_slice() {
                [input, output] => export_cli(input, Path::new(output), bodies, parts, &sets),
                _ => usage_error(),
            }
        }
        Some("interfere") => interfere_cli(&args[1..]),
        Some("animate") => animate_cli(&args[1..]),
        Some("render") => render_cli(&args[1..]),
        Some("knobs") => knobs::cli(&args[1..]),
        Some("parts") => parts::run(&args[1..]),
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
        Document::from_ron(&text).map_err(|e| format!("{input}: {e}"))?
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
}

fn flags(args: &[String], switches: &[&str]) -> Result<Flags, String> {
    let mut out = Flags { design: None, values: Default::default(), switches: Vec::new() };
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
            return Err(format!("unexpected argument '{a}'"));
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

impl Flags {
    /// `--size WxH`, in pixels.
    fn size(&self, default: [u32; 2]) -> Result<[u32; 2], String> {
        let Some(s) = self.values.get("size") else { return Ok(default) };
        let (w, h) = s.split_once(['x', 'X']).ok_or("--size is WxH, e.g. 960x640")?;
        let size: [u32; 2] = [w.parse().map_err(|_| "--size width")?, h.parse().map_err(|_| "--size height")?];
        if size.contains(&0) {
            return Err("--size can't be zero".into());
        }
        Ok(size)
    }
    /// `--view NAME`, home when not given.
    fn view(&self) -> Result<viewport::StandardView, String> {
        match self.values.get("view") {
            Some(v) => viewport::StandardView::parse(v).ok_or(format!("unknown view '{v}'")),
            None => Ok(viewport::StandardView::Home),
        }
    }
    /// `--name a,b,c`: exactly N numbers.
    fn list<const N: usize>(&self, name: &str) -> Result<Option<[f32; N]>, String> {
        let Some(text) = self.values.get(name) else { return Ok(None) };
        let numbers: Vec<f32> = text
            .split(',')
            .map(|n| n.trim().parse().map_err(|_| format!("--{name}: '{n}' isn't a number")))
            .collect::<Result<_, _>>()?;
        numbers.try_into().map(Some).map_err(|_| format!("--{name} takes {N} numbers separated by commas"))
    }
}

fn render_cli(args: &[String]) -> ExitCode {
    let run = || -> Result<ExitCode, String> {
        // The image may follow the design, as in `export`, or come as --out.
        let (mut args, sets) = knobs::take_sets(args)?;
        let positional = (args.len() > 1 && !args[0].starts_with("--") && !args[1].starts_with("--")).then(|| args.remove(1));
        let f = flags(&args, &["dark", "no-grid"])?;
        let design = f.design.clone().ok_or("render needs a design")?;
        let out = positional.or_else(|| f.values.get("out").cloned()).ok_or("render needs an image to write, e.g. out.png")?;
        if !out.to_ascii_lowercase().ends_with(".png") {
            return Err(format!("'{out}': render writes PNG images"));
        }
        let frame = f.list::<6>("box")?.map(|b| {
            let (a, b) = ([b[0], b[1], b[2]], [b[3], b[4], b[5]]);
            (std::array::from_fn(|k| a[k].min(b[k])), std::array::from_fn(|k| a[k].max(b[k])))
        });
        let zoom: f32 = f.num("zoom")?.unwrap_or(1.0);
        if zoom <= 0.0 {
            return Err("--zoom must be more than zero".into());
        }
        let opts = render::Options {
            view: render::View {
                standard: f.view()?,
                azimuth: f.num("azimuth")?,
                elevation: f.num("elevation")?,
                frame,
                target: f.list::<3>("target")?,
                zoom,
                distance: f.num("distance")?,
                fov: f.num("fov")?,
            },
            size: f.size([1280, 800])?,
            dark: f.on("dark"),
            grid: !f.on("no-grid"),
            out: PathBuf::from(out),
        };
        let mut kernel = worker::Kernel::new();
        let mut doc = load_design(&design, &mut kernel)?;
        knobs::apply(&mut doc, &sets)?;
        let (summary, failed) = render::run(&doc, &mut kernel, &opts)?;
        println!("{summary}");
        Ok(if failed { ExitCode::from(3) } else { ExitCode::SUCCESS })
    };
    run().unwrap_or_else(fail)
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

fn animate_cli(args: &[String]) -> ExitCode {
    let run = || -> Result<ExitCode, String> {
        let (args, sets) = knobs::take_sets(args)?;
        let f = flags(&args, &["pingpong", "dark"])?;
        let design = f.design.clone().ok_or("animate needs a design")?;
        let out = f.values.get("out").ok_or("animate needs --out <dir|file.gif|file.mp4>")?;
        let (size, view) = (f.size([960, 640])?, f.view()?);
        let opts = animate::Options {
            joint: f.str("joint").into(),
            from: f.num("from")?,
            to: f.num("to")?,
            frames: f.num("frames")?.unwrap_or(30),
            pingpong: f.on("pingpong"),
            view,
            size,
            fps: f.num("fps")?.unwrap_or(15),
            dark: f.on("dark"),
            out: PathBuf::from(out),
        };
        let mut kernel = worker::Kernel::new();
        let mut doc = load_design(&design, &mut kernel)?;
        knobs::apply(&mut doc, &sets)?;
        println!("{}", animate::run(&doc, &mut kernel, &opts)?);
        Ok(ExitCode::SUCCESS)
    };
    run().unwrap_or_else(fail)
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

fn export_cli(input: &str, output: &Path, bodies_only: bool, include_parts: bool, sets: &knobs::Sets) -> ExitCode {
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
    match kernel.export(&doc, &[], output, include_parts) {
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
