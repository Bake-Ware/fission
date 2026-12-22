use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;

use crate::fetch::{download, step_in, url_path};
use crate::sources::{self, Adafruit, Kicad, Makers};
use crate::*;

const STEP: &[u8] = b"ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;\n";

/// An empty folder of its own for each test.
pub(crate) fn scratch(name: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!("fission-parts-{}-{}-{name}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// A network of canned answers; anything else is a machine that is offline.
#[derive(Default)]
struct Fake {
    answers: HashMap<String, Response>,
    asked: Mutex<Vec<String>>,
}

impl Fake {
    fn with(mut self, url: &str, body: impl Into<Vec<u8>>) -> Fake {
        self.answers.insert(url.into(), Response { status: 200, body: body.into(), headers: Vec::new() });
        self
    }

    fn status(mut self, url: &str, status: u16, headers: &[(&str, &str)]) -> Fake {
        let headers = headers.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect();
        self.answers.insert(url.into(), Response { status, body: Vec::new(), headers });
        self
    }
}

impl Http for Fake {
    fn get(&self, url: &str) -> Result<Response, String> {
        self.asked.lock().unwrap().push(url.into());
        self.answers.get(url).cloned().ok_or_else(|| "this machine is offline".into())
    }
}

fn manifest(id: &str, name: &str) -> Manifest {
    Manifest { id: id.into(), name: name.into(), file: "a.step".into(), fetched: today(), license: "unknown".into(), ..Default::default() }
}

const KICAD: &str = "https://gitlab.com/api/v4/projects/kicad%2Flibraries%2Fkicad-packages3D/repository";
const ADAFRUIT: &str = "https://api.github.com/repos/adafruit/Adafruit_CAD_Parts/git/trees/HEAD?recursive=1";

fn page(n: u32) -> String {
    format!("{KICAD}/tree?recursive=true&per_page=100&page={n}")
}

/// KiCad's listing in two pages, and Adafruit's.
fn online() -> Fake {
    let mut fake = Fake::default()
        .with(&page(1), r#"[{"path":"Button_Switch_Keyboard.3dshapes","type":"tree"},{"path":"Button_Switch_Keyboard.3dshapes/SW_MX_1U.step","type":"blob"},{"path":"Button_Switch_Keyboard.3dshapes/SW_MX_1U.wrl","type":"blob"}]"#)
        .with(&page(2), r#"[{"path":"Module.3dshapes/RaspberryPi_Pico.step","type":"blob"}]"#)
        .with(ADAFRUIT, r#"{"tree":[{"path":"4900 QT Py/4900 QT Py.step","type":"blob"},{"path":"README.md","type":"blob"}],"truncated":false}"#);
    fake.answers.get_mut(&page(1)).unwrap().headers.push(("x-total-pages".into(), "2".into()));
    fake
}

// ---- searching ----

fn stocked() -> Library {
    let library = Library::at(scratch("stocked"));
    let add = |id: &str, name: &str, aliases: &[&str], maker: &str, category: &str| {
        let m = Manifest { aliases: aliases.iter().map(|a| a.to_string()).collect(), maker: maker.into(), category: category.into(), ..manifest(id, name) };
        library.add(m, id.as_bytes()).unwrap();
    };
    add("xiao-esp32s3", "XIAO ESP32-S3", &["xiao", "seeed xiao s3"], "Seeed Studio", "microcontroller board");
    add("xiao-esp32c3", "XIAO ESP32-C3", &["xiao c3"], "Seeed Studio", "microcontroller board");
    add("cherry-mx", "Cherry MX switch, plate mount", &["mx switch", "keyboard key"], "Cherry", "key switch");
    add("esp32-s3-lcd", "ESP32-S3-LCD-1.47B", &[], "Waveshare", "display board");
    library
}

fn found(library: &Library, query: &str) -> Vec<String> {
    search::library(library, query).into_iter().map(|h| h.hit).collect()
}

#[test]
fn a_part_is_found_by_what_people_call_it() {
    let library = stocked();
    assert_eq!(found(&library, "mx switch"), ["cherry-mx"]);
    assert_eq!(found(&library, "keyboard key"), ["cherry-mx"], "by an alias alone");
    // Called exactly that beats having the word in its name.
    assert_eq!(found(&library, "xiao"), ["xiao-esp32s3", "xiao-esp32c3"]);
    assert_eq!(found(&library, "xiao c3")[0], "xiao-esp32c3");
}

#[test]
fn spelling_of_part_numbers_does_not_matter() {
    let library = stocked();
    for query in ["esp32s3", "ESP32-S3", "esp32 s3"] {
        let hits = found(&library, query);
        assert!(hits.contains(&"xiao-esp32s3".to_string()) && hits.contains(&"esp32-s3-lcd".to_string()), "{query}: {hits:?}");
    }
}

#[test]
fn every_word_has_to_fit_and_the_maker_counts_least() {
    let library = stocked();
    assert!(found(&library, "xiao banana").is_empty());
    assert!(found(&library, "").is_empty() && found(&library, "--").is_empty());
    assert_eq!(found(&library, "seeed").len(), 2);
    assert_eq!(found(&library, "waveshare display"), ["esp32-s3-lcd"]);
    // In the name before in the category.
    let score = |name: &str, category: &str| search::score("switch", &[name], &[category]);
    assert!(score("Toggle switch", "part") > score("Toggle", "switch") && score("Toggle", "switch") > 0);
}

#[test]
fn sources_are_searched_together_and_the_listing_is_kept() {
    let cache = scratch("cache");
    let fake = online();
    let (hits, problems) = sources::search(&sources::all(), &fake, &cache, "pico", false);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(hits.len(), 1);
    assert_eq!((hits[0].hit.as_str(), hits[0].place.as_str()), ("kicad:Module.3dshapes/RaspberryPi_Pico.step", "kicad"));
    assert!(!hits[0].verified && hits[0].trust == Trust::Curated);
    // Again, with the network gone: the kept listing answers, unasked.
    let offline = Fake::default();
    let (hits, problems) = sources::search(&sources::all(), &offline, &cache, "qt py", false);
    assert_eq!(hits[0].hit, "adafruit:4900 QT Py/4900 QT Py.step");
    assert!(problems.is_empty() && offline.asked.lock().unwrap().is_empty());
}

#[test]
fn offline_a_search_says_so_and_gives_what_it_can() {
    let cache = scratch("offline");
    let (hits, problems) = sources::search(&sources::all(), &Fake::default(), &cache, "xiao", false);
    // The makers' index needs no network.
    assert_eq!(hits[0].hit, "maker:xiao-esp32s3");
    assert!(hits[0].verified);
    assert_eq!(problems.len(), 2, "{problems:?}");
    assert!(problems.iter().any(|p| p.contains("can't reach gitlab.com")) && problems.iter().all(|p| p.contains("offline")));
    // Asked to list again while offline, an old listing still serves.
    sources::search(&sources::all(), &online(), &cache, "pico", false);
    let (hits, problems) = sources::search(&sources::all(), &Fake::default(), &cache, "pico", true);
    assert_eq!(hits.len(), 1);
    assert!(problems.iter().any(|p| p.contains("searched its listing from 0 day(s) ago")), "{problems:?}");
}

#[test]
fn a_rate_limit_is_said_with_how_long_to_wait() {
    let limited = Fake::default()
        .status(&page(1), 429, &[("retry-after", "150")])
        .status(ADAFRUIT, 403, &[("x-ratelimit-remaining", "0")]);
    let (_, problems) = sources::search(&sources::all(), &limited, &scratch("limited"), "pico", false);
    assert!(problems.iter().any(|p| p.contains("gitlab.com is limiting requests; try again in 3 min")), "{problems:?}");
    assert!(problems.iter().any(|p| p.contains("api.github.com is limiting requests; try again later")), "{problems:?}");
}

#[test]
fn a_hit_is_fetched_as_one_file() {
    let url = format!("{KICAD}/files/Module.3dshapes%2FRaspberryPi_Pico.step/raw?ref=master");
    let fake = Fake::default().with(&url, STEP);
    let got = sources::fetch(&sources::all(), &fake, "kicad:Module.3dshapes/RaspberryPi_Pico.step").unwrap();
    assert_eq!((got.name.as_str(), got.step.name.as_str(), got.trust), ("RaspberryPi Pico", "RaspberryPi_Pico.step", Trust::Curated));
    assert!(got.license.contains("CC-BY-SA"));
    assert_eq!(*fake.asked.lock().unwrap(), [url]);
    // Nothing outside the source's own folder, and nothing it doesn't know.
    for bad in ["kicad:../../secrets.step", "kicad:readme.md", "kicad:", "elsewhere:x.step", "x.step"] {
        assert!(sources::fetch(&sources::all(), &fake, bad).is_err(), "{bad}");
    }
}

#[test]
fn the_makers_index_is_sound() {
    let known = Makers::known();
    assert!(!known.is_empty());
    for k in &known {
        assert_eq!(slug(&k.id), k.id);
        assert!(k.url.starts_with("https://") && k.sha256.len() == 64 && !k.license.is_empty() && !k.maker.is_empty(), "{}", k.id);
        k.points.check().unwrap_or_else(|e| panic!("{}: {e}", k.id));
        assert!(k.points.up.is_some() && !k.points.stated.is_empty(), "{}", k.id);
    }
    let mut ids: Vec<_> = known.iter().map(|k| &k.id).collect();
    ids.dedup();
    assert_eq!(ids.len(), known.len());
}

#[test]
fn a_makers_changed_file_comes_without_the_old_ones_points() {
    // Served something other than the file the points were read from.
    let k = &Makers::known()[0];
    let address = k.url.split('#').next().unwrap();
    let fake = Fake::default().with(address, zipped(&[(k.url.split_once('#').unwrap().1, STEP)]));
    let got = Makers.fetch(&fake, &k.id).unwrap();
    assert_eq!(got.points, Points::default());
    assert!(got.notes.contains("has changed this file"), "{}", got.notes);
    assert_eq!((Kicad.trust().verified(), Adafruit.trust().verified(), got.trust.verified()), (false, false, true));
}

// ---- files ----

fn zipped(files: &[(&str, &[u8])]) -> Vec<u8> {
    use std::io::Write;
    let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    for (name, bytes) in files {
        zip.start_file(*name, zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(bytes).unwrap();
    }
    zip.finish().unwrap().into_inner()
}

#[test]
fn a_step_file_comes_out_of_its_archive() {
    let one = zipped(&[("docs/readme.txt", b"hi"), ("model/Board v2.STEP", STEP), ("__MACOSX/model/._Board v2.STEP", b"x")]);
    let step = step_in("board.zip", one, None).unwrap();
    assert_eq!((step.name.as_str(), step.bytes.as_slice()), ("Board v2.STEP", STEP));
    let two = zipped(&[("a.step", STEP), ("b.stp", STEP)]);
    let e = step_in("two.zip", two.clone(), None).unwrap_err();
    assert!(e.contains("--member a.step") && e.contains("--member b.stp"), "{e}");
    assert_eq!(step_in("two.zip", two.clone(), Some("b.stp")).unwrap().name, "b.stp");
    assert!(step_in("two.zip", two, Some("c.stp")).unwrap_err().contains("no STEP file 'c.stp'"));
    assert!(step_in("none.zip", zipped(&[("a.txt", b"x")]), None).unwrap_err().contains("holds no STEP file"));
    // A name in an archive can't choose where it lands.
    assert_eq!(step_in("evil.zip", zipped(&[("../../.ssh/keys.step", STEP)]), None).unwrap().name, "keys.step");
}

#[test]
fn what_is_not_step_is_refused_by_name() {
    let refused = |body: &[u8]| step_in("x.step", body.to_vec(), None).unwrap_err();
    assert!(refused(b"version https://git-lfs.github.com/spec/v1\n").contains("Git LFS pointer"));
    assert!(refused(b"<!DOCTYPE html><html>").contains("web page"));
    assert!(refused(b"solid stl").contains("isn't a STEP file"));
}

#[test]
fn downloads_are_https_only_and_errors_name_the_host() {
    let fake = Fake::default().with("https://example.com/a%20b.step?x=1", STEP).status("https://example.com/gone.step", 404, &[]);
    assert_eq!(download(&fake, "https://example.com/a%20b.step?x=1", None).unwrap().name, "a b.step");
    assert!(download(&fake, "http://example.com/a.step", None).unwrap_err().contains("only https://"));
    assert!(download(&fake, "file:///etc/passwd", None).unwrap_err().contains("only https://"));
    assert!(download(&fake, "https://example.com/gone.step", None).unwrap_err().contains("example.com doesn't have it any more"));
    assert!(download(&fake, "https://nowhere.example/a.step", None).unwrap_err().contains("can't reach nowhere.example"));
    assert_eq!(url_path("a b/ü.step"), "a%20b/%C3%BC.step");
}

// ---- the library ----

#[test]
fn the_same_file_twice_is_one_part() {
    let library = Library::at(scratch("twice"));
    let Added::New(first) = library.add(manifest("one", "One"), STEP).unwrap() else { panic!("should be new") };
    assert_eq!(first.manifest.sha256, hash(STEP));
    // Under another name, it stays the first but can be found by both.
    let again = Manifest { aliases: vec!["uno".into(), "ONE".into()], ..manifest("another", "Another") };
    let Added::Already(same) = library.add(again, STEP).unwrap() else { panic!("should be there") };
    assert_eq!((same.manifest.id.as_str(), same.manifest.aliases.as_slice()), ("one", &["uno".to_string()][..]));
    assert_eq!(library.list().0.len(), 1);
    // A different file can't take its place unasked.
    let e = library.add(manifest("one", "Other"), b"other").unwrap_err();
    assert!(e.contains("already has a different 'one'"), "{e}");
    assert_eq!(library.get("one").unwrap().unwrap().hash_now().unwrap(), hash(STEP));
    library.remove("one").unwrap();
    assert!(library.list().0.is_empty() && library.need("one").unwrap_err().contains("parts search one"));
}

#[test]
fn an_id_can_not_leave_the_library() {
    let library = Library::at(scratch("ids").join("parts"));
    for id in ["../x", "a/b", "", ".cache", "UPPER", "/etc"] {
        assert!(library.get(id).is_err(), "{id:?}");
        assert!(library.add(manifest(id, "x"), STEP).is_err(), "{id:?}");
        assert!(library.remove(id).is_err(), "{id:?}");
    }
    let odd = Manifest { file: "../../out.step".into(), ..manifest("fine", "x") };
    assert!(library.add(odd, STEP).is_err());
}

#[test]
fn a_design_finds_its_file_under_another_id() {
    let library = Library::at(scratch("find"));
    library.add(manifest("mine", "Mine"), STEP).unwrap();
    library.add(manifest("named", "Named"), b"other").unwrap();
    let id = |id: &str, sha: &str| library.find(id, sha).unwrap().map(|p| p.manifest.id);
    assert_eq!(id("theirs", &hash(STEP)).as_deref(), Some("mine"));
    assert_eq!(id("named", &hash(STEP)).as_deref(), Some("mine"), "the right file before the right name");
    assert_eq!(id("named", "changed").as_deref(), Some("named"));
    assert_eq!(id("theirs", ""), None);
}

#[test]
fn a_manifest_survives_the_disk_and_a_broken_one_is_reported() {
    let library = Library::at(scratch("broken"));
    let points = Makers::known().remove(0).points;
    let m = Manifest { points, notes: "n".into(), ..manifest("ok", "Ok") };
    library.add(m.clone(), STEP).unwrap();
    assert_eq!(library.get("ok").unwrap().unwrap().manifest, Manifest { sha256: hash(STEP), ..m });
    std::fs::create_dir(library.root().join("bad")).unwrap();
    std::fs::write(library.root().join("bad/part.ron"), "(id:").unwrap();
    let (parts, problems) = library.list();
    assert_eq!((parts.len(), problems.len()), (1, 1));
    assert!(problems[0].contains("bad"), "{problems:?}");
}

// ---- trust and sizes ----

#[test]
fn only_the_maker_and_calipers_count_as_verified() {
    let verified: Vec<_> = Trust::ALL.into_iter().filter(|t| t.verified()).collect();
    assert_eq!(verified, [Trust::Maker, Trust::Calipers]);
    assert_eq!(Trust::default(), Trust::Community);
    assert!(Trust::Community.label().contains("unverified") && Trust::Curated.label().contains("unverified"));
    assert_eq!(Trust::parse("maker").unwrap(), Trust::Maker);
    assert!(Trust::parse("sure").unwrap_err().contains("community"));
}

#[test]
fn a_stated_size_is_compared_whichever_way_the_part_lies() {
    let sized = |stated: Stated| {
        let mut m = manifest("x", "X");
        m.measured = Measured { min: [0.0, -1.0, 0.0], max: [22.48, 3.46, 17.78] };
        m.points.stated.push(stated);
        m.size_checks().remove(0)
    };
    let from = || "a drawing".to_string();
    let fits = sized(Stated { size: vec![17.8, 22.5], from: from(), ..Default::default() });
    assert!(fits.matches && fits.pairs == [(17.8, 17.78), (22.5, 22.48)], "{fits:?}");
    let off = sized(Stated { size: vec![21.0, 17.8], from: from(), ..Default::default() });
    assert!(!off.matches && off.describe().contains("MISMATCH, 1.48 mm larger"), "{}", off.describe());
    // A size stated for the board alone is held against the board alone.
    let board = sized(Stated { size: vec![21.0, 17.8], of: "the board".into(), measured: vec![20.955, 17.78], from: from() });
    assert!(board.matches && board.describe().contains("of the board"), "{}", board.describe());
}

#[test]
fn points_without_a_source_or_a_direction_are_refused() {
    let hole = Hole { name: String::new(), at: [0.0; 3], axis: [0.0, 0.0, 1.0], diameter: 2.2, thread: String::new(), from: "the drawing".into() };
    let check = |h: Hole| Points { holes: vec![h], ..Default::default() }.check();
    assert_eq!(check(hole.clone()), Ok(()));
    assert!(check(Hole { from: " ".into(), ..hole.clone() }).unwrap_err().contains("where it came from"));
    assert!(check(Hole { axis: [0.0, 0.0, 2.0], ..hole.clone() }).unwrap_err().contains("length 1"));
    assert!(check(Hole { diameter: 0.0, ..hole }).unwrap_err().contains("more than zero"));
    let port = Opening { name: String::new(), kind: "usb-c".into(), at: [0.0; 3], out: [1.0, 0.0, 0.0], size: [9.0, 3.2], across: [1.0, 0.0, 0.0], round: 1.6, from: "x".into() };
    assert!(Points { openings: vec![port], ..Default::default() }.check().unwrap_err().contains("square"));
}

// ---- small things ----

#[test]
fn placing_turns_then_moves() {
    let close = |a: [f64; 3], b: [f64; 3]| assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9), "{a:?} {b:?}");
    let p = Placement::new([10.0, 0.0, 0.0], [90.0, 0.0, 0.0]);
    close(p.point([0.0, 1.0, 0.0]), [10.0, 0.0, 1.0]);
    close(p.dir([0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
    // One after the other is the same as both at once.
    let q = Placement::rotation([1.0, 2.0, 3.0], [0.0, 0.0, 1.0], 30.0);
    close(p.then(&q).point([4.0, 5.0, 6.0]), q.point(p.point([4.0, 5.0, 6.0])));
    for up in [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [0.6, 0.0, 0.8]] {
        close(Placement::new([0.0; 3], Placement::stand(up)).dir(up), [0.0, 0.0, 1.0]);
    }
    assert_eq!(Placement::stand([0.0, 1.0, 0.0]), [90.0, 0.0, 0.0]);
}

#[test]
fn the_fetch_command_can_be_pasted_into_a_shell() {
    assert_eq!(fetch_command("a", "maker:a", "12"), "fission-app parts get maker:a --id a --sha256 12");
    assert_eq!(
        fetch_command("b", "https://x.example/It's here.zip#b.step", ""),
        "fission-app parts add 'https://x.example/It'\\''s here.zip#b.step' --id b"
    );
    assert_eq!(fetch_command("c", "", "34"), "fission-app parts add THE-FILE.step --id c --sha256 34");
}

#[test]
fn ids_and_dates() {
    assert_eq!(slug("ESP32-S3-LCD-1.47B (v2)"), "esp32-s3-lcd-1-47b-v2");
    assert_eq!(slug("…"), "");
    assert_eq!(manifest::civil(0), (1970, 1, 1));
    assert_eq!(manifest::civil(19_782), (2024, 2, 29));
    assert_eq!(hash(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}
