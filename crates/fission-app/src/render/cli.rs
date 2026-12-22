//! `fission-app render`, `animate` and `review`: one set of options for all
//! three, and one report (`--json`) of what was written and what it shows.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use fission_model::{motion, FeatureStatus, Material, Rigid};
use serde::Serialize;

use super::encode::{file_size, write_png, Film, Kind, Written};
use super::section::Spec;
use super::sheet::{self, Picture};
use super::{Model, Pose, Section, Shot, Stage, Studio, View};
use crate::viewport::{Camera, StandardView, Style};
use crate::worker;

pub const HELP: &str = "\
fission-app render  <design> <out.png>             one picture
fission-app animate <design> --out <out.gif|...>   a joint moving, or a section going through
fission-app review  <design> --out <folder>        a set of pictures and a contact sheet

what is shown (all three)
  --mode shaded|wireframe|xray   wireframe: edges, those behind drawn faint; xray:
                                 see-through bodies with all their edges
  --mesh                         draw the mesh's triangles instead of the edges
  --section PLANE                cut the model open; cut faces are filled in, each body
                                 in its color with its own hatch. PLANE is
                                   x, y, z (or yz, xz, xy)  through the model's middle,
                                                 cutting away the side facing the camera
                                   z:12  z:25%   at 12 mm; a quarter of the way up
                                   -y  +y        cutting away that side
                                   0,0,10:1,0,1  through a point, across a direction,
                                                 cutting away the side it points to
                                   auto          the axis that cuts the most bodies
  --flip                         cut away the other side
  --uncut NAME[,NAME]            leave these bodies whole (a board in a cut shell)
  --hide NAME[,NAME]             leave these bodies out
  --material [NAME=]MATERIAL     over the design's own, for one body or all it makes
                                 (a library part only by name); several may be given. printed[:LAYER], clear[:OPACITY], metal,
                                 brushed, rubber, circuit, image:FILE[:WxH] (mm)
  --legend                       draw a key of names and colors in the corner
  --size WxH  --dark  --no-grid  --flat (one background color; GIFs always)

  --set KNOB=VALUE               turn a knob for this run; the file stays as it is

camera (all three)
  --view home|front|back|top|bottom|right|left
  --azimuth DEG  --elevation DEG  --zoom F  --distance MM  --fov DEG
  --box x0,y0,z0,x1,y1,z1        frame this box instead of the whole model
  --target x,y,z                 look at this point

animate
  --out out.gif|out.mp4|out.webm|folder    gif, mp4 and webm need ffmpeg
  --joint NAME                   sweep this joint (the default, if there is only one)
  --sweep PLANE                  sweep a section instead: x, y, z, -y, auto or PX,PY,PZ:NX,NY,NZ
  --from A  --to B               joint: its limits; section: mm along the axis (as in
                                 --section), by default the whole model
  --frames N (30, section 40)  --fps N (15)  --pingpong (there and back)

review
  --views home,front,...         the plain views (default home,front,right,top)
                                 --section picks the cut (default auto)

  --json    print what was written, the camera, the section and each body's color
exit codes: 0 fine, 1 couldn't, 3 written but some features failed";

const SWITCHES: [&str; 8] = ["dark", "no-grid", "flat", "mesh", "flip", "legend", "json", "pingpong"];
const SHOT_VALUES: [&str; 15] = [
    "out", "mode", "section", "uncut", "hide", "material", "size", "view", "azimuth", "elevation", "zoom", "distance", "fov", "box", "target",
];

/// The command line, taken apart.
#[derive(Debug, Default)]
struct Args {
    design: String,
    /// Knobs to turn for this run.
    sets: crate::knobs::Sets,
    out: Option<String>,
    values: Vec<(String, String)>,
    switches: Vec<String>,
}

impl Args {
    /// `extra`: options of this command beyond the shared ones.
    fn parse(args: &[String], extra: &[&str]) -> Result<Args, String> {
        let (args, sets) = crate::knobs::take_sets(args)?;
        let mut out = Args { sets, ..Default::default() };
        let mut plain = Vec::new();
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let Some(name) = a.strip_prefix("--").filter(|n| *n != "sample") else {
                plain.push(a.clone());
                continue;
            };
            let known = |list: &[&str]| list.contains(&name);
            if name == "pingpong" && !extra.contains(&name) {
                return Err("--pingpong is for animate".into());
            } else if known(&SWITCHES) {
                out.switches.push(name.into());
            } else if known(&SHOT_VALUES) || known(extra) {
                let v = it.next().ok_or(format!("--{name} needs a value"))?;
                out.values.push((name.into(), v.clone()));
            } else {
                return Err(format!("unknown option --{name} (see fission-app render --help)"));
            }
        }
        let mut plain = plain.into_iter();
        out.design = plain.next().ok_or("which design?")?;
        let named = out.str("out").map(String::from);
        out.out = plain.next().or(named);
        match plain.next() {
            Some(a) => Err(format!("unexpected argument '{a}'")),
            None => Ok(out),
        }
    }

    fn str(&self, name: &str) -> Option<&str> {
        self.values.iter().rev().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    fn on(&self, name: &str) -> bool {
        self.switches.iter().any(|s| s == name)
    }

    /// Every value given for `name`, split at commas.
    fn names(&self, name: &str) -> Vec<String> {
        let given = self.values.iter().filter(|(n, _)| n == name).flat_map(|(_, v)| v.split(','));
        given.map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect()
    }

    fn num<T: std::str::FromStr>(&self, name: &str) -> Result<Option<T>, String> {
        self.str(name).map(|v| v.parse().map_err(|_| format!("--{name}: '{v}' isn't a number"))).transpose()
    }

    /// A number that means something as a length, angle or factor.
    fn real(&self, name: &str) -> Result<Option<f64>, String> {
        match self.num::<f64>(name)? {
            Some(v) if !v.is_finite() => Err(format!("--{name}: '{v}' isn't a number")),
            v => Ok(v),
        }
    }

    fn list<const N: usize>(&self, name: &str) -> Result<Option<[f32; N]>, String> {
        let Some(text) = self.str(name) else { return Ok(None) };
        let numbers: Vec<f32> =
            text.split(',').map(|n| n.trim().parse().map_err(|_| format!("--{name}: '{n}' isn't a number"))).collect::<Result<_, _>>()?;
        numbers.try_into().map(Some).map_err(|_| format!("--{name} takes {N} numbers separated by commas"))
    }

    fn size(&self, default: [u32; 2]) -> Result<[u32; 2], String> {
        let Some(s) = self.str("size") else { return Ok(default) };
        let parsed = s.split_once(['x', 'X']).and_then(|(w, h)| Some([w.trim().parse().ok()?, h.trim().parse().ok()?]));
        parsed.filter(|s: &[u32; 2]| !s.contains(&0)).ok_or(format!("--size: '{s}' isn't WxH, e.g. 960x640"))
    }

    fn shot(&self, default_size: [u32; 2]) -> Result<Shot, String> {
        let real = |name: &str| Ok::<_, String>(self.real(name)?.map(|v| v as f32));
        let zoom = real("zoom")?.unwrap_or(1.0);
        if zoom <= 0.0 {
            return Err("--zoom must be more than zero".into());
        }
        let view = View {
            standard: self.str("view").map_or(Ok(StandardView::Home), parse_view)?,
            azimuth: real("azimuth")?,
            elevation: real("elevation")?,
            frame: self.list::<6>("box")?.map(|b| {
                let (a, b) = ([b[0], b[1], b[2]], [b[3], b[4], b[5]]);
                (std::array::from_fn(|k| a[k].min(b[k])), std::array::from_fn(|k| a[k].max(b[k])))
            }),
            target: self.list::<3>("target")?,
            zoom,
            distance: real("distance")?,
            fov: real("fov")?,
        };
        let style = match self.str("mode").unwrap_or("shaded").to_ascii_lowercase().as_str() {
            "shaded" => Style::Shaded,
            "wireframe" | "wire" => Style::Wireframe,
            "xray" | "x-ray" => Style::Xray,
            other => return Err(format!("--mode: '{other}' isn't shaded, wireframe or xray")),
        };
        let given = self.names("material");
        let materials = given.iter().map(|m| {
            // A picture's path may hold a '=', a body's name before it a ':'.
            let (name, material) = match m.split_once('=') {
                Some((n, v)) if !n.starts_with("image:") => (Some(n.trim().to_string()), v),
                _ => (None, m.as_str()),
            };
            Ok((name, Material::parse(material.trim())?))
        });
        Ok(Shot {
            view,
            size: self.size(default_size)?,
            dark: self.on("dark"),
            grid: !self.on("no-grid"),
            flat: self.on("flat"),
            style,
            triangles: self.on("mesh"),
            section: self.str("section").map(Spec::parse).transpose()?,
            flip: self.on("flip"),
            uncut: self.names("uncut"),
            hide: self.names("hide"),
            materials: materials.collect::<Result<_, String>>()?,
            legend: self.on("legend"),
        })
    }

    fn model(&self) -> Result<Model, String> {
        let mut kernel = worker::Kernel::new();
        let mut doc = crate::load_design(&self.design, &mut kernel)?;
        crate::knobs::apply(&mut doc, &self.sets)?;
        Model::build(doc, &mut kernel, Path::new(&self.design).parent())
    }
}

fn parse_view(name: &str) -> Result<StandardView, String> {
    StandardView::parse(name.trim()).ok_or(format!("unknown view '{name}' (home, front, back, top, bottom, right, left)"))
}

// ---- the report ----

#[derive(Serialize)]
struct Report {
    design: String,
    pictures: Vec<Shown>,
    #[serde(skip_serializing_if = "Option::is_none")]
    contact_sheet: Option<Written>,
    /// The model's box, in mm, without hidden bodies.
    bounds: Option<Bounds>,
    bodies: Vec<BodyInfo>,
    /// Some features failed; the messages are on stderr.
    failed: bool,
}

#[derive(Serialize)]
struct Bounds {
    min: [f32; 3],
    max: [f32; 3],
}

#[derive(Serialize)]
struct Shown {
    shows: String,
    file: Written,
    mode: &'static str,
    camera: CameraInfo,
    #[serde(skip_serializing_if = "Option::is_none")]
    section: Option<SectionInfo>,
    #[serde(skip_serializing_if = "Option::is_none")]
    sweep: Option<SweepInfo>,
}

#[derive(Serialize)]
struct CameraInfo {
    azimuth: f32,
    elevation: f32,
    target: [f32; 3],
    distance: f32,
    fov: f32,
}

#[derive(Serialize)]
struct SectionInfo {
    /// The plane is where `normal`·p = `offset`; what's past it, the way
    /// `cut_away` points, is gone.
    normal: [f64; 3],
    offset: f64,
    cut_away: [f64; 3],
    /// Bodies it goes through (in a sweep: at any point of it).
    cuts: Vec<String>,
}

#[derive(Serialize)]
struct SweepInfo {
    of: String,
    from: f64,
    to: f64,
    unit: &'static str,
    pingpong: bool,
    fps: u32,
}

#[derive(Serialize)]
struct BodyInfo {
    name: String,
    color: String,
    /// Its cut faces' color, where a section shows one.
    cut_color: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    material: Option<&'static str>,
    /// A library part, never printed: how far its geometry can be trusted.
    #[serde(skip_serializing_if = "Option::is_none")]
    library_part: Option<&'static str>,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    uncut: bool,
}

fn hex(c: [f32; 3]) -> String {
    let [r, g, b] = c.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
    format!("#{r:02x}{g:02x}{b:02x}")
}

/// Short enough to read, and no -0.
fn tidy(v: f32) -> f32 {
    (v * 1000.0).round() / 1000.0 + 0.0
}

fn mode(style: Style) -> &'static str {
    match style {
        Style::Shaded => "shaded",
        Style::Wireframe => "wireframe",
        Style::Xray => "xray",
    }
}

fn camera(c: &Camera) -> CameraInfo {
    CameraInfo {
        azimuth: tidy(c.yaw.to_degrees()),
        elevation: tidy(c.pitch.to_degrees()),
        target: c.target.to_array().map(tidy),
        distance: tidy(c.distance),
        fov: tidy(c.fov_y.to_degrees()),
    }
}

impl Report {
    fn new(model: &Model, stage: &Stage) -> Report {
        let corners: Vec<[f32; 3]> = stage.cast.iter().flat_map(|a| super::view::box_corners(&a.part.mesh.positions)).collect();
        let all = super::view::box_corners(&corners);
        Report {
            design: model.doc.name.clone(),
            pictures: Vec::new(),
            contact_sheet: None,
            bounds: Some(all).filter(|c| c.len() == 8).map(|c| Bounds { min: c[0].map(tidy), max: c[7].map(tidy) }),
            bodies: stage
                .cast
                .iter()
                .map(|a| BodyInfo {
                    name: a.part.name.clone(),
                    color: hex(a.appearance.color),
                    cut_color: hex(a.appearance.cap),
                    material: a.material.as_ref().map(Material::name),
                    library_part: a.part.library.map(|t| t.label()),
                    uncut: a.uncut,
                })
                .collect(),
            failed: model.failed,
        }
    }

    fn add(&mut self, shows: String, file: Written, stage: &Stage, section: Option<(Section, &[bool])>, sweep: Option<SweepInfo>) {
        let section = section.map(|(s, cut)| SectionInfo {
            normal: s.axis.to_array(),
            offset: s.at,
            cut_away: s.normal().to_array().map(|v| v + 0.0),
            cuts: stage.cast.iter().zip(cut).filter(|(_, c)| **c).map(|(a, _)| a.part.name.clone()).collect(),
        });
        self.pictures.push(Shown { shows, file, mode: mode(stage.shot.style), camera: camera(&stage.camera), section, sweep });
    }

    fn print(&self, json: bool) -> ExitCode {
        if json {
            println!("{}", serde_json::to_string_pretty(self).expect("plain data"));
        } else {
            for p in &self.pictures {
                println!("{}: {}", p.shows, p.file.describe());
                if let Some(s) = &p.section {
                    let cuts = if s.cuts.is_empty() { "nothing: the plane misses every body".to_string() } else { s.cuts.join(", ") };
                    println!("  cuts {cuts}");
                }
            }
            if let Some(sheet) = &self.contact_sheet {
                println!("contact sheet: {}", sheet.describe());
            }
        }
        if self.failed { ExitCode::from(3) } else { ExitCode::SUCCESS }
    }
}

// ---- the commands ----

fn run(args: &[String], command: impl Fn(&[String]) -> Result<ExitCode, String>) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{HELP}");
        return ExitCode::SUCCESS;
    }
    command(args).unwrap_or_else(crate::fail)
}

pub fn render(args: &[String]) -> ExitCode {
    run(args, |args| {
        let args = Args::parse(args, &[])?;
        let shot = args.shot([1280, 800])?;
        let out = args.out.as_deref().ok_or("render needs a picture to write, e.g. out.png")?;
        if Kind::of(Path::new(out))? != Kind::Png {
            return Err(format!("'{out}': render writes PNG pictures (animate writes gif, mp4 and folders of frames)"));
        }
        let model = args.model()?;
        let mut studio = Studio::open()?;
        let mut stage = Stage::set(&mut studio, &model, &shot, &[])?;
        let mut report = Report::new(&model, &stage);
        still(&mut stage, &mut report, Path::new(out))?;
        Ok(report.print(args.on("json")))
    })
}

/// Take the shot, write it, and put it in the report.
fn still(stage: &mut Stage, report: &mut Report, out: &Path) -> Result<Picture, String> {
    let section = stage.shot.section.clone().map(|s| stage.section(&s)).transpose()?;
    let taken = stage.take(&Pose { section, joint: None })?;
    let size = stage.shot.size;
    let file = write_png(out, size, &taken.rgba)?;
    let bodies = match stage.cast.len() {
        1 => "1 body".to_string(),
        n => format!("{n} bodies"),
    };
    let shows = match &section {
        Some(s) => format!("{bodies}, section {}", s.label()),
        None => bodies,
    };
    report.add(shows, file, stage, section.map(|s| (s, taken.cut.as_slice())), None);
    Ok(Picture { size, rgba: taken.rgba })
}

/// `values`, and back again without repeating either end.
fn there_and_back(mut values: Vec<f64>) -> Vec<f64> {
    if values.len() > 2 {
        let back: Vec<f64> = values[1..values.len() - 1].iter().rev().copied().collect();
        values.extend(back);
    }
    values
}

pub fn animate(args: &[String]) -> ExitCode {
    run(args, |args| {
        let args = Args::parse(args, &["joint", "sweep", "from", "to", "frames", "fps", "pingpong"])?;
        let out = PathBuf::from(args.out.as_deref().ok_or("animate needs --out <file.gif|file.mp4|folder>")?);
        let kind = Kind::of(&out)?;
        if kind == Kind::Png {
            return Err(format!("'{}': an animation is a gif, mp4 or webm, or a folder of frames", out.display()));
        }
        // A GIF is for sending: small, on one flat color (a gradient costs
        // it a third of its size and shows bands anyway).
        let gif = kind == Kind::Gif;
        let mut shot = args.shot(if gif { [720, 480] } else { [960, 640] })?;
        shot.flat |= gif;
        let sweep = args.str("sweep").map(Spec::parse).transpose()?;
        if sweep.is_some() && (args.str("joint").is_some() || shot.section.is_some()) {
            return Err("--sweep moves the section through a still model: it doesn't go with --joint or --section (a joint can move with a fixed --section)".into());
        }
        if sweep.as_ref().is_some_and(|s| s.at.is_some()) {
            return Err("--sweep takes a plane without an offset; --from and --to say where it goes".into());
        }
        let count = args.num::<usize>("frames")?.unwrap_or(if sweep.is_some() { 40 } else { 30 });
        let fps = args.num::<u32>("fps")?.unwrap_or(15);
        if !(1..=2000).contains(&count) || !(1..=120).contains(&fps) {
            return Err("--frames is 1 to 2000 and --fps 1 to 120".into());
        }
        let (from, to) = (args.real("from")?, args.real("to")?);
        let pingpong = args.on("pingpong");
        let frames = |from: f64, to: f64| {
            let values = motion::steps(from, to, count);
            if pingpong { there_and_back(values) } else { values }
        };

        let model = args.model()?;
        let mut studio = Studio::open()?;
        // Opened only once there is a frame to write: a mistake in the
        // options leaves an earlier file alone.
        let record = |stage: &mut Stage, poses: &[Pose]| -> Result<(Written, Vec<bool>), String> {
            let mut film = Film::start(&out, stage.shot.size, fps)?;
            let mut cut = vec![false; stage.cast.len()];
            for pose in poses {
                let taken = stage.take(pose)?;
                film.add(&taken.rgba)?;
                cut.iter_mut().zip(taken.cut).for_each(|(c, now)| *c |= now);
            }
            Ok((film.finish()?, cut))
        };

        let report = if let Some(spec) = sweep {
            let mut stage = Stage::set(&mut studio, &model, &shot, &[])?;
            let start = stage.section(&spec)?;
            let (a, b) = start.sweep_range(&stage.cut_meshes()).ok_or("nothing to cut")?;
            let (from, to) = (from.unwrap_or(a), to.unwrap_or(b));
            let poses: Vec<Pose> = frames(from, to).into_iter().map(|at| Pose { section: Some(Section { at, ..start }), joint: None }).collect();
            let (file, cut) = record(&mut stage, &poses)?;
            let first = Section { at: from, ..start };
            let shows = format!("section {} to {} mm{}", first.label(), super::section::short(to), if pingpong { " and back" } else { "" });
            let info = SweepInfo { of: "section".into(), from, to, unit: "mm", pingpong, fps };
            let mut report = Report::new(&model, &stage);
            report.add(shows, file, &stage, Some((first, &cut)), Some(info));
            report
        } else {
            let joint = match model.doc.joint(args.str("joint").unwrap_or("")) {
                Err(e) if model.doc.joints().is_empty() => return Err(format!("{e}: --sweep x|y|z moves a section through it instead")),
                joint => joint?,
            };
            if let Some(FeatureStatus::Error(e)) = model.status.get(joint.feature) {
                return Err(format!("{}: {e}", joint.name));
            }
            let (origin, dir) = joint.axis.resolve(&model.doc.sketch_outputs())?;
            let (from, to) = (from.unwrap_or(joint.min), to.unwrap_or(joint.max));
            let mut poses: Vec<Pose> = frames(from, to)
                .into_iter()
                .map(|v| Pose { section: None, joint: Some((Rigid::joint(joint.motion, origin, dir, v - joint.value), &joint.bodies)) })
                .collect();
            let mut stage = Stage::set(&mut studio, &model, &shot, &poses)?;
            // The section stays where it is on the model as built.
            let section = shot.section.as_ref().map(|s| stage.section(s)).transpose()?;
            poses.iter_mut().for_each(|p| p.section = section);
            let (file, cut) = record(&mut stage, &poses)?;
            let unit = if joint.motion == fission_model::JointMotion::Revolute { "degrees" } else { "mm" };
            let mut shows = format!("{} from {from} to {to} {unit}{}", joint.name, if pingpong { " and back" } else { "" });
            if let Some(s) = &section {
                shows += &format!(", section {}", s.label());
            }
            let info = SweepInfo { of: joint.name.clone(), from, to, unit, pingpong, fps };
            let mut report = Report::new(&model, &stage);
            report.add(shows, file, &stage, section.map(|s| (s, cut.as_slice())), Some(info));
            report
        };
        let bytes = report.pictures[0].file.bytes;
        if gif && bytes > 8_000_000 {
            eprintln!("fission: {} is a lot to send in a chat: fewer --frames, a smaller --size, or an mp4 would help", file_size(bytes));
        }
        Ok(report.print(args.on("json")))
    })
}

/// A shot of the review set.
struct Planned {
    name: String,
    file: String,
    shot: Shot,
}

fn plan(base: &Shot, views: &[StandardView]) -> Vec<Planned> {
    let plain = Shot { section: None, ..base.clone() };
    let named = |v: StandardView| format!("{v:?}");
    let mut out: Vec<Planned> = views
        .iter()
        .map(|&v| Planned {
            name: named(v),
            file: named(v).to_ascii_lowercase(),
            shot: Shot { view: View { standard: v, azimuth: None, elevation: None, ..base.view.clone() }, ..plain.clone() },
        })
        .collect();
    let cut = base.section.clone().unwrap_or(Spec { along: super::section::Along::Auto, at: None });
    out.push(Planned { name: "Section".into(), file: "section".into(), shot: Shot { section: Some(cut), ..base.clone() } });
    out.push(Planned { name: "X-ray".into(), file: "xray".into(), shot: Shot { style: Style::Xray, ..plain } });
    out
}

pub fn review(args: &[String]) -> ExitCode {
    run(args, |args| {
        let args = Args::parse(args, &["views"])?;
        let folder = PathBuf::from(args.out.as_deref().ok_or("review needs a folder to write to: --out <folder>")?);
        if Kind::of(&folder)? != Kind::Folder {
            return Err(format!("'{}': review writes several files, so --out is a folder", folder.display()));
        }
        // Pictures small enough to sit together on a sheet a phone can show.
        let mut shot = args.shot([800, 600])?;
        shot.grid = false;
        let views = match args.names("views") {
            v if v.is_empty() => vec![StandardView::Home, StandardView::Front, StandardView::Right, StandardView::Top],
            v => v.iter().map(|v| parse_view(v)).collect::<Result<_, _>>()?,
        };
        let model = args.model()?;
        let mut studio = Studio::open()?;
        let mut report: Option<Report> = None;
        let mut pictures = Vec::new();
        let mut legend = Vec::new();
        for Planned { mut name, file, shot } in plan(&shot, &views) {
            let mut stage = Stage::set(&mut studio, &model, &shot, &[])?;
            let report = report.get_or_insert_with(|| Report::new(&model, &stage));
            let picture = still(&mut stage, report, &folder.join(format!("{file}.png")))?;
            if let (Some(shown), Some(spec)) = (report.pictures.last_mut(), &shot.section) {
                name = format!("Section {}", stage.section(spec)?.label());
                shown.shows = name.clone();
            } else if let Some(shown) = report.pictures.last_mut() {
                shown.shows = name.clone();
            }
            legend = stage.legend();
            pictures.push((name, picture));
        }
        let mut report = report.expect("a review has shots");
        let sheet = sheet::contact(&studio.device, &studio.queue, &model.doc.name, &pictures, &legend, 3);
        report.contact_sheet = Some(write_png(&folder.join("sheet.png"), sheet.size, &sheet.rgba)?);
        Ok(report.print(args.on("json")))
    })
}

#[cfg(test)]
mod tests {
    use super::super::section::{Along, At};
    use super::*;

    fn args(line: &str) -> Vec<String> {
        line.split_whitespace().map(String::from).collect()
    }

    fn shot(line: &str) -> Result<Shot, String> {
        Args::parse(&args(line), &["joint", "pingpong"])?.shot([1280, 800])
    }

    #[test]
    fn a_bare_render_is_what_it_always_was() {
        let a = Args::parse(&args("part.fission out/part.png"), &[]).unwrap();
        assert_eq!((a.design.as_str(), a.out.as_deref()), ("part.fission", Some("out/part.png")));
        let s = a.shot([1280, 800]).unwrap();
        assert_eq!((s.size, s.style, s.grid, s.dark), ([1280, 800], Style::Shaded, true, false));
        assert!(s.section.is_none() && s.materials.is_empty() && !s.legend);
        assert_eq!(s.view, View::default());
        assert_eq!(Args::parse(&args("--sample --out a.png"), &[]).unwrap().design, "--sample");
    }

    #[test]
    fn options_describe_the_shot() {
        let s = shot("d --section -y:40% --flip --uncut Board,Screen --uncut Screw --hide Lid --mode xray --mesh --size 640X480 --legend").unwrap();
        assert_eq!(s.section.unwrap(), Spec { along: Along::Axis { axis: 1, side: Some(-1.0) }, at: Some(At::Percent(40.0)) });
        assert_eq!(s.uncut, ["Board", "Screen", "Screw"]);
        assert_eq!((s.hide, s.style, s.triangles, s.flip, s.size, s.legend), (vec!["Lid".to_string()], Style::Xray, true, true, [640, 480], true));
        let s = shot("d --view front --elevation 20 --box 5,5,5,0,0,0 --zoom 2").unwrap();
        assert_eq!(s.view.standard, StandardView::Front);
        assert_eq!((s.view.elevation, s.view.zoom, s.view.frame), (Some(20.0), 2.0, Some(([0.0; 3], [5.0; 3]))));
    }

    #[test]
    fn materials_are_for_one_body_or_all() {
        let s = shot("d --material printed:0.3,Shell=clear --material Board=circuit").unwrap();
        assert_eq!(s.materials.len(), 3);
        assert_eq!(s.materials[0], (None, Material::Printed { layer: 0.3, up: [0.0, 0.0, 1.0] }));
        assert_eq!(s.materials[1], (Some("Shell".into()), Material::Clear { opacity: 0.25 }));
        assert_eq!(s.materials[2], (Some("Board".into()), Material::Circuit));
        let s = shot("d --material image:a=b.png:8").unwrap();
        assert_eq!(s.materials[0], (None, Material::Image { path: "a=b.png".into(), size: [8.0, 8.0] }));
    }

    #[test]
    fn mistakes_are_said_and_not_skipped() {
        for (line, says) in [
            ("d --sektion x", "--sektion"),
            ("d --section", "needs a value"),
            ("d --section w", "no such plane"),
            ("d --mode sketch", "sketch"),
            ("d --size 100", "WxH"),
            ("d --size 0x5", "WxH"),
            ("d --zoom 0", "more than zero"),
            ("d --zoom nan", "isn't a number"),
            ("d --view up", "unknown view"),
            ("d --material wood", "unknown material"),
            ("d a.png b.png", "b.png"),
            ("", "which design"),
        ] {
            let e = shot(line).unwrap_err();
            assert!(e.contains(says), "{line}: {e}");
        }
        assert!(Args::parse(&args("d --pingpong"), &[]).is_err());
        assert!(Args::parse(&args("d --joint Hinge"), &[]).is_err(), "render takes no joint");
    }

    #[test]
    fn knobs_turn_for_one_run() {
        let a = Args::parse(&args("d out.png --set wrist=68 --section x --set=wall=3"), &[]).unwrap();
        assert_eq!(a.sets, [("wrist".to_string(), "68".to_string()), ("wall".into(), "3".into())]);
        assert_eq!((a.design.as_str(), a.out.as_deref(), a.str("section")), ("d", Some("out.png"), Some("x")));
        assert!(HELP.contains("--set KNOB=VALUE"));
    }

    #[test]
    fn there_and_back_repeats_no_frame() {
        assert_eq!(there_and_back(vec![0.0, 1.0, 2.0, 3.0]), vec![0.0, 1.0, 2.0, 3.0, 2.0, 1.0]);
        assert_eq!(there_and_back(vec![0.0, 1.0]), vec![0.0, 1.0]);
    }

    #[test]
    fn a_review_has_views_a_section_and_an_xray() {
        let base = shot("d --azimuth 20 --material printed").unwrap();
        let shots = plan(&base, &[StandardView::Home, StandardView::Top]);
        let files: Vec<&str> = shots.iter().map(|p| p.file.as_str()).collect();
        assert_eq!(files, ["home", "top", "section", "xray"]);
        assert_eq!(shots[0].shot.view.azimuth, None, "a named view is that view");
        assert_eq!(shots[2].shot.view.azimuth, Some(20.0));
        assert!(shots[2].shot.section.is_some() && shots[0].shot.section.is_none() && shots[3].shot.section.is_none());
        assert_eq!(shots[3].shot.style, Style::Xray);
        assert!(shots.iter().all(|p| p.shot.materials.len() == 1));
    }

    #[test]
    fn colors_print_as_hex() {
        assert_eq!(hex([1.0, 0.5, 0.0]), "#ff8000");
        assert_eq!(tidy(-0.00001).to_string(), "0");
    }

    #[test]
    fn help_names_every_option() {
        for name in SWITCHES.iter().chain(&SHOT_VALUES).chain(&["joint", "sweep", "from", "to", "frames", "fps", "views"]) {
            assert!(HELP.contains(&format!("--{name}")), "{name}");
        }
    }
}
