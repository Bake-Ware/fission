//! Mesh files somebody else made: STL (text or binary), 3MF and OBJ, read
//! into bare triangles in mm.
//!
//! Nothing in a file is taken on trust. Counts are checked against the
//! length of the file before anything is made that large, a 3MF is unpacked
//! only so far, and what can't be read is said in words with the place.

use std::collections::HashMap;
use std::io::Read;
use std::path::Path;

use fission_kernel::{Soup, Vec3};

/// The largest file read, and the most a 3MF may unpack to.
pub const LARGEST_FILE: u64 = 1 << 30;
/// The most triangles taken in: enough for any sculpt, little enough to fit
/// in memory along with everything made from them.
pub const MOST_TRIANGLES: usize = 20_000_000;
/// The furthest a corner may be from the origin, in mm (10 km).
const FURTHEST: f64 = 1e7;

/// What came out of a file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshFile {
    pub soup: Soup,
    /// "text STL", "binary STL", "3MF", "OBJ".
    pub format: &'static str,
    /// The unit the file names, if it can and does. The triangles are in mm
    /// whatever it is; without one, a unit in the file is taken as 1 mm.
    pub unit: Option<String>,
    /// What a 3MF says about itself.
    pub title: String,
    pub author: String,
    pub license: String,
    /// Oddities that didn't stop it from being read.
    pub notes: Vec<String>,
}

/// Whether a file is of a kind [`read`] takes, by its name.
pub fn is_mesh(path: &Path) -> bool {
    matches!(extension(path).as_str(), "stl" | "3mf" | "obj")
}

pub(crate) fn extension(path: &Path) -> String {
    path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase()
}

/// Read a mesh file.
pub fn read(path: &Path) -> Result<MeshFile, String> {
    let bytes = load(path)?;
    parse(&bytes, &extension(path)).map_err(|e| format!("{}: {e}", path.display()))
}

/// A file's bytes, if it isn't too large to be a mesh.
pub fn load(path: &Path) -> Result<Vec<u8>, String> {
    let no = |e: std::io::Error| format!("can't read {}: {e}", path.display());
    let file = std::fs::File::open(path).map_err(no)?;
    let meta = file.metadata().map_err(no)?;
    if !meta.is_file() {
        return Err(format!("{} isn't a file", path.display()));
    }
    let too_large = || format!("{} is over {} MB: too large to work with; reduce its triangles first", path.display(), LARGEST_FILE >> 20);
    if meta.len() > LARGEST_FILE {
        return Err(too_large());
    }
    let mut bytes = Vec::with_capacity(meta.len() as usize);
    // It may be growing.
    file.take(LARGEST_FILE + 1).read_to_end(&mut bytes).map_err(no)?;
    if bytes.len() as u64 > LARGEST_FILE {
        return Err(too_large());
    }
    Ok(bytes)
}

/// Read the bytes of a file whose name ends in `extension`.
pub fn parse(bytes: &[u8], extension: &str) -> Result<MeshFile, String> {
    if bytes.is_empty() {
        return Err("the file is empty".into());
    }
    let out = match extension {
        "stl" => stl(bytes),
        "3mf" => three_mf(bytes),
        "obj" => obj(bytes),
        _ => return Err(format!("'.{extension}' isn't a mesh this can read (use .stl, .3mf or .obj)")),
    }?;
    if out.soup.triangles.is_empty() {
        return Err("there are no triangles in it".into());
    }
    if let Some(p) = out.soup.points.iter().find(|p| !p.iter().all(|c| c.abs() < FURTHEST)) {
        return Err(format!("it has a corner at {:?}, which can't be right", p));
    }
    Ok(out)
}

fn too_many() -> String {
    format!("it has more than {} million triangles: too many to work with; reduce them first", MOST_TRIANGLES / 1_000_000)
}

// ---- STL ----

const STL_HEAD: usize = 84;
const STL_FACET: usize = 50;

fn stl(bytes: &[u8]) -> Result<MeshFile, String> {
    let says = bytes.get(80..STL_HEAD).map(|n| u32::from_le_bytes(n.try_into().unwrap()) as usize);
    let fits = says.is_some_and(|n| bytes.len() == STL_HEAD + n * STL_FACET);
    // "solid" starts a text file, and by mistake many a binary one.
    let start = &bytes[..bytes.len().min(1 << 16)];
    let worded = bytes.trim_ascii_start().get(..5).is_some_and(|w| w.eq_ignore_ascii_case(b"solid"));
    let text = worded && !fits && !start.contains(&0) && (start.len() < bytes.len() || contains(start, b"facet") || contains(start, b"endsolid"));
    if text {
        return text_stl(bytes);
    }
    let Some(says) = says else { return Err("it's too short to be an STL file; it may be cut off".into()) };
    if says > MOST_TRIANGLES {
        // Nonsense where the count should be is as likely as so many.
        let holds = (bytes.len() - STL_HEAD) / STL_FACET;
        return Err(if holds < says { format!("it isn't an STL file, or a broken one: it says it has {says} triangles, and holds {holds} at most") } else { too_many() });
    }
    let body = &bytes[STL_HEAD..];
    if body.len() < says * STL_FACET {
        return Err(format!("the file is cut off: it says it has {says} triangles, but holds only {}", body.len() / STL_FACET));
    }
    let mut out = MeshFile { format: "binary STL", ..Default::default() };
    if body.len() > says * STL_FACET {
        out.notes.push(format!("{} bytes after the last triangle were ignored", body.len() - says * STL_FACET));
    }
    let mut corners = Corners::with_capacity(says / 2);
    for facet in body.chunks_exact(STL_FACET).take(says) {
        let c = |i: usize| f32::from_le_bytes(facet[12 + 4 * i..16 + 4 * i].try_into().unwrap()) as f64;
        let t = std::array::from_fn(|i| corners.at([c(3 * i), c(3 * i + 1), c(3 * i + 2)]));
        out.soup.triangles.push(t);
    }
    out.soup.points = corners.points;
    finite(&out.soup)?;
    Ok(out)
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w.eq_ignore_ascii_case(needle))
}

fn finite(soup: &Soup) -> Result<(), String> {
    match soup.points.iter().position(|p| !p.iter().all(|c| c.is_finite())) {
        Some(_) => Err("a corner in it isn't a number; the file is damaged".into()),
        None => Ok(()),
    }
}

/// Corners that sit in exactly the same place, made one.
struct Corners {
    points: Vec<Vec3>,
    at: HashMap<[u64; 3], u32, std::hash::BuildHasherDefault<Mix>>,
}

impl Corners {
    fn with_capacity(n: usize) -> Corners {
        Corners { points: Vec::with_capacity(n), at: HashMap::with_capacity_and_hasher(n, Default::default()) }
    }

    fn at(&mut self, p: Vec3) -> u32 {
        // Adding 0 makes one of the two zeros.
        *self.at.entry(p.map(|c| (c + 0.0).to_bits())).or_insert_with(|| {
            self.points.push(p);
            self.points.len() as u32 - 1
        })
    }
}

/// A quick hash for coordinates: the standard one takes longer than reading
/// the file.
#[derive(Default)]
struct Mix(u64);

impl std::hash::Hasher for Mix {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.write_u64(*b as u64);
        }
    }
    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(23) ^ x).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 ^= self.0 >> 29;
    }
    fn write_usize(&mut self, x: usize) {
        self.write_u64(x as u64);
    }
}

fn text_stl(bytes: &[u8]) -> Result<MeshFile, String> {
    let mut out = MeshFile { format: "text STL", ..Default::default() };
    let mut corners = Corners::with_capacity(bytes.len() / 500);
    // The corners of the facet being read.
    let mut facet: Vec<u32> = Vec::new();
    let (mut open, mut ended) = (false, false);
    // A file cut off in the middle of a line reads as nonsense there.
    let last = bytes.trim_ascii_end().iter().filter(|b| **b == b'\n').count();
    for (i, line) in bytes.split(|b| *b == b'\n').enumerate() {
        let mut words = line.split(u8::is_ascii_whitespace).filter(|w| !w.is_empty());
        let Some(word) = words.next() else { continue };
        let done = out.soup.triangles.len();
        let bad = |what: &str| if i == last && bytes.last() != Some(&b'\n') { format!("line {}: the file is cut off here, after {done} triangles", i + 1) } else { format!("line {}: {what}", i + 1) };
        if word.eq_ignore_ascii_case(b"vertex") {
            let mut p = [0.0; 3];
            for c in &mut p {
                *c = words.next().and_then(number).ok_or_else(|| bad("a corner needs three numbers"))?;
            }
            facet.push(corners.at(p));
        } else if word.eq_ignore_ascii_case(b"facet") {
            if open {
                return Err(bad("a facet starts inside another"));
            }
            open = true;
            facet.clear();
        } else if word.eq_ignore_ascii_case(b"endfacet") {
            // Some writers put more than three corners in a facet.
            if !open || facet.len() < 3 {
                return Err(bad("a facet ends without three corners"));
            }
            out.soup.triangles.extend((1..facet.len() - 1).map(|k| [facet[0], facet[k], facet[k + 1]]));
            if out.soup.triangles.len() > MOST_TRIANGLES {
                return Err(too_many());
            }
            open = false;
        } else if word.eq_ignore_ascii_case(b"solid") {
            ended = false;
        } else if word.eq_ignore_ascii_case(b"endsolid") {
            ended = true;
        } else if !word.eq_ignore_ascii_case(b"outer") && !word.eq_ignore_ascii_case(b"endloop") {
            return Err(bad(&format!("'{}' isn't part of an STL file", show(word))));
        }
    }
    if open {
        return Err(format!("the file is cut off in the middle of a facet, after {} triangles", out.soup.triangles.len()));
    }
    if !ended {
        out.notes.push("it doesn't end with 'endsolid', so some of it may be missing".into());
    }
    out.soup.points = corners.points;
    finite(&out.soup)?;
    Ok(out)
}

fn number(word: &[u8]) -> Option<f64> {
    std::str::from_utf8(word).ok()?.parse().ok().filter(|x: &f64| x.is_finite())
}

/// A word out of a file, short and safe to print.
fn show(word: &[u8]) -> String {
    String::from_utf8_lossy(&word[..word.len().min(24)]).chars().map(|c| if c.is_control() { '?' } else { c }).collect()
}

// ---- OBJ ----

fn obj(bytes: &[u8]) -> Result<MeshFile, String> {
    if bytes[..bytes.len().min(4096)].contains(&0) {
        return Err("it isn't an OBJ file (OBJ is text)".into());
    }
    let mut out = MeshFile { format: "OBJ", ..Default::default() };
    let mut corners: Vec<u32> = Vec::new();
    // Faces may name corners that come later, so they are checked at the end:
    // the highest one named, and where.
    let mut highest = (0usize, 0usize);
    let mut joined: Vec<u8> = Vec::new();
    for (i, line) in bytes.split(|b| *b == b'\n').enumerate() {
        let line = line.trim_ascii_end();
        // A line can go on in the next.
        if let Some(part) = line.strip_suffix(b"\\") {
            joined.extend(part);
            joined.push(b' ');
            continue;
        }
        let whole;
        let line = if joined.is_empty() {
            line
        } else {
            joined.extend(line);
            whole = std::mem::take(&mut joined);
            &whole[..]
        };
        let bad = |what: &str| format!("line {}: {what}", i + 1);
        let mut words = line.split(u8::is_ascii_whitespace).filter(|w| !w.is_empty());
        match words.next() {
            Some(b"v") => {
                let mut p = [0.0; 3];
                for c in &mut p {
                    *c = words.next().and_then(number).ok_or_else(|| bad("a corner needs three numbers"))?;
                }
                if out.soup.points.len() >= 3 * MOST_TRIANGLES {
                    return Err(too_many());
                }
                out.soup.points.push(p);
            }
            Some(b"f") => {
                corners.clear();
                for word in words {
                    if word.starts_with(b"#") {
                        break;
                    }
                    let first = word.split(|b| *b == b'/').next().unwrap_or(word);
                    let n: i64 = std::str::from_utf8(first).ok().and_then(|w| w.parse().ok()).ok_or_else(|| bad(&format!("'{}' isn't a corner's number", show(word))))?;
                    let have = out.soup.points.len() as i64;
                    let at = if n > 0 { n - 1 } else { have + n };
                    if n == 0 || at < 0 || at > u32::MAX as i64 - 1 {
                        return Err(bad(&format!("there is no corner {n}")));
                    }
                    if at as usize >= highest.0 {
                        highest = (at as usize + 1, i + 1);
                    }
                    corners.push(at as u32);
                }
                if corners.len() < 3 {
                    return Err(bad("a face needs three corners"));
                }
                out.soup.triangles.extend((1..corners.len() - 1).map(|k| [corners[0], corners[k], corners[k + 1]]));
                if out.soup.triangles.len() > MOST_TRIANGLES {
                    return Err(too_many());
                }
            }
            // Normals, textures, groups, materials, curves: not wanted.
            _ => {}
        }
    }
    if highest.0 > out.soup.points.len() {
        return Err(format!("line {}: there is no corner {} (the file has {}); it may be cut off", highest.1, highest.0, out.soup.points.len()));
    }
    Ok(out)
}

// ---- 3MF ----

/// A start tag's attributes, by name without its prefix.
struct Attributes<'a>(&'a [u8]);

impl<'a> Attributes<'a> {
    fn get(&self, name: &str) -> Option<&'a [u8]> {
        let mut rest = self.0;
        loop {
            rest = rest.trim_ascii_start();
            let eq = rest.iter().position(|b| *b == b'=')?;
            let key = rest[..eq].trim_ascii();
            rest = rest[eq + 1..].trim_ascii_start();
            let quote = *rest.first().filter(|q| matches!(q, b'"' | b'\''))?;
            let end = rest[1..].iter().position(|b| *b == quote)?;
            let value = &rest[1..1 + end];
            rest = &rest[end + 2..];
            if key.rsplit(|b| *b == b':').next() == Some(name.as_bytes()) {
                return Some(value);
            }
        }
    }
}

enum Token<'a> {
    /// `<name attributes>`, and whether it closes itself.
    Start(&'a [u8], Attributes<'a>, bool),
    End(&'a [u8]),
    Text(&'a [u8]),
}

/// The next piece of an XML document, taken off its front.
fn token<'a>(rest: &mut &'a [u8]) -> Result<Option<Token<'a>>, String> {
    const CUT: &str = "the model inside it is cut off";
    loop {
        if rest.is_empty() {
            return Ok(None);
        }
        if rest[0] != b'<' {
            let end = rest.iter().position(|b| *b == b'<').unwrap_or(rest.len());
            let text = &rest[..end];
            *rest = &rest[end..];
            return Ok(Some(Token::Text(text)));
        }
        let skip_to = |rest: &mut &'a [u8], end: &[u8]| -> Result<(), String> {
            let at = rest.windows(end.len()).position(|w| w == end).ok_or(CUT)?;
            *rest = &rest[at + end.len()..];
            Ok(())
        };
        if rest.starts_with(b"<!--") {
            skip_to(rest, b"-->")?;
            continue;
        }
        if rest.starts_with(b"<?") {
            skip_to(rest, b"?>")?;
            continue;
        }
        // To the end of the tag, past any '>' in quotes.
        let (mut quote, mut end) = (0u8, None);
        for (i, &b) in rest.iter().enumerate().skip(1) {
            match b {
                b'"' | b'\'' if quote == 0 => quote = b,
                _ if quote != 0 => {
                    if b == quote {
                        quote = 0;
                    }
                }
                b'>' => {
                    end = Some(i);
                    break;
                }
                _ => {}
            }
        }
        let end = end.ok_or(CUT)?;
        let tag = &rest[1..end];
        *rest = &rest[end + 1..];
        if tag.starts_with(b"!") {
            continue;
        }
        let local = |name: &'a [u8]| name.rsplit(|b| *b == b':').next().unwrap_or(name);
        if let Some(name) = tag.strip_prefix(b"/") {
            return Ok(Some(Token::End(local(name.trim_ascii()))));
        }
        let (tag, closed) = tag.strip_suffix(b"/").map_or((tag, false), |t| (t, true));
        let name = tag.split(|b| b.is_ascii_whitespace()).next().unwrap_or(tag);
        return Ok(Some(Token::Start(local(name), Attributes(&tag[name.len()..]), closed)));
    }
}

/// Columns of a 3MF transform: where x, y and z go, then the shift.
type Affine = [[f64; 3]; 4];
const STAY: Affine = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0; 3]];

fn carried(m: &Affine, p: Vec3) -> Vec3 {
    std::array::from_fn(|k| m[0][k] * p[0] + m[1][k] * p[1] + m[2][k] * p[2] + m[3][k])
}

fn transform(text: Option<&[u8]>) -> Result<Affine, String> {
    let Some(text) = text else { return Ok(STAY) };
    let numbers: Vec<f64> = text.split(u8::is_ascii_whitespace).filter(|w| !w.is_empty()).filter_map(number).collect();
    if numbers.len() != 12 {
        return Err(format!("'{}' isn't a 3MF transform", show(text)));
    }
    Ok(std::array::from_fn(|c| std::array::from_fn(|k| numbers[3 * c + k])))
}

/// One used in another, or in the build: which file it is in and its number
/// there, and where it goes.
struct Use {
    file: String,
    id: u32,
    to: Affine,
}

#[derive(Default)]
struct Object {
    soup: Soup,
    parts: Vec<Use>,
    /// Not something to print (support, or a slicer's modifier).
    aside: bool,
}

#[derive(Default)]
struct Model {
    objects: HashMap<u32, Object>,
    build: Vec<Use>,
    unit: Option<String>,
    says: Vec<(String, String)>,
}

fn unescaped(text: &[u8]) -> String {
    let text = String::from_utf8_lossy(text);
    text.trim().replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&")
}

/// One `.model` document of a 3MF, `file` being its place in the archive.
fn model(text: &[u8], file: &str, triangles: &mut usize) -> Result<Model, String> {
    let mut out = Model::default();
    let mut rest = text;
    let mut object: Option<(u32, Object)> = None;
    let mut says: Option<(String, Vec<u8>)> = None;
    let mut whole = false;
    let place = |a: &Attributes| -> String { a.get("path").map_or(file.into(), |p| String::from_utf8_lossy(p).trim_start_matches('/').to_string()) };
    let id = |a: &Attributes, name: &str| -> Result<u32, String> {
        a.get(name).and_then(|w| std::str::from_utf8(w).ok()?.parse().ok()).ok_or_else(|| format!("a 3MF object without a proper {name}"))
    };
    while let Some(next) = token(&mut rest)? {
        match next {
            Token::Start(name, a, closed) => match name {
                b"vertex" => {
                    let Some((_, o)) = &mut object else { continue };
                    let c = |k: &str| a.get(k).and_then(number).ok_or_else(|| format!("corner {} has no proper {k}", o.soup.points.len()));
                    let p = [c("x")?, c("y")?, c("z")?];
                    o.soup.points.push(p);
                }
                b"triangle" => {
                    let Some((_, o)) = &mut object else { continue };
                    let have = o.soup.points.len();
                    let v = |k: &str| {
                        let i: Option<usize> = a.get(k).and_then(|w| std::str::from_utf8(w).ok()?.parse().ok());
                        i.filter(|i| *i < have).map(|i| i as u32).ok_or_else(|| format!("triangle {} has no proper {k}", o.soup.triangles.len()))
                    };
                    let t = [v("v1")?, v("v2")?, v("v3")?];
                    o.soup.triangles.push(t);
                    *triangles += 1;
                    if *triangles > MOST_TRIANGLES {
                        return Err(too_many());
                    }
                }
                b"object" if !closed => {
                    let aside = a.get("type").is_some_and(|t| t == b"support" || t == b"solidsupport" || t == b"other");
                    object = Some((id(&a, "id")?, Object { aside, ..Default::default() }));
                }
                b"component" => {
                    let to = transform(a.get("transform"))?;
                    let part = Use { file: place(&a), id: id(&a, "objectid")?, to };
                    if let Some((_, o)) = &mut object {
                        o.parts.push(part);
                    }
                }
                b"item" => {
                    let printed = a.get("printable").is_none_or(|p| p != b"0");
                    if printed {
                        out.build.push(Use { file: place(&a), id: id(&a, "objectid")?, to: transform(a.get("transform"))? });
                    }
                }
                b"model" => out.unit = a.get("unit").map(unescaped),
                b"metadata" if !closed => says = a.get("name").map(|n| (unescaped(n), Vec::new())),
                _ => {}
            },
            Token::Text(text) => {
                if let Some((_, said)) = &mut says {
                    said.extend(&text[..text.len().min(4096)]);
                }
            }
            Token::End(b"metadata") => {
                if let Some((name, said)) = says.take() {
                    out.says.push((name, unescaped(&said)));
                }
            }
            Token::End(b"object") => out.objects.extend(object.take()),
            Token::End(b"model") => whole = true,
            Token::End(_) => {}
        }
    }
    if !whole {
        return Err("the model inside it is cut off".into());
    }
    Ok(out)
}

fn three_mf(bytes: &[u8]) -> Result<MeshFile, String> {
    let bad = |e: zip::result::ZipError| format!("it isn't a 3MF file, or a cut-off one ({e})");
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(bad)?;
    let mut left = LARGEST_FILE;
    let mut unpack = |zip: &mut zip::ZipArchive<std::io::Cursor<&[u8]>>, name: &str| -> Result<Vec<u8>, String> {
        let entry = zip.by_name(name).map_err(bad)?;
        let mut out = Vec::new();
        entry.take(left + 1).read_to_end(&mut out).map_err(|e| format!("it can't be unpacked: {e}"))?;
        left = left.checked_sub(out.len() as u64).ok_or_else(|| format!("it unpacks to over {} MB: too large to work with", LARGEST_FILE >> 20))?;
        Ok(out)
    };
    let names: Vec<String> = zip.file_names().flatten().filter(|n| n.to_ascii_lowercase().ends_with(".model")).map(|n| n.into_owned()).collect();
    // The archive names its main document; if it doesn't, it is this one.
    let mut main = "3D/3dmodel.model".to_string();
    if zip.index_for_name("_rels/.rels").is_some() {
        let rels = unpack(&mut zip, "_rels/.rels")?;
        let mut rest = &rels[..];
        while let Some(next) = token(&mut rest)? {
            if let Token::Start(b"Relationship", a, _) = next {
                if a.get("Type").is_some_and(|t| t.ends_with(b"/3dmodel")) {
                    main = a.get("Target").map_or(main, |t| String::from_utf8_lossy(t).trim_start_matches('/').to_string());
                }
            }
        }
    }
    let same = |a: &str, b: &str| a.trim_start_matches('/').eq_ignore_ascii_case(b.trim_start_matches('/'));
    if !names.iter().any(|n| same(n, &main)) {
        main = names.first().cloned().ok_or("there is no model in it")?;
    }
    let mut triangles = 0;
    let mut models: HashMap<String, Model> = HashMap::new();
    for name in &names {
        let text = unpack(&mut zip, name)?;
        models.insert(name.trim_start_matches('/').to_ascii_lowercase(), model(&text, name, &mut triangles)?);
    }
    let main = main.trim_start_matches('/').to_ascii_lowercase();
    let root = models.get(&main).ok_or("there is no model in it")?;
    let mut out = MeshFile { format: "3MF", unit: root.unit.clone(), ..Default::default() };
    let scale = match root.unit.as_deref().unwrap_or("millimeter") {
        "micron" => 0.001,
        "millimeter" => 1.0,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        other => return Err(format!("it is in '{other}', which isn't a 3MF unit")),
    };
    for (name, said) in &root.says {
        match name.to_ascii_lowercase().as_str() {
            "title" => out.title = said.clone(),
            "designer" => out.author = said.clone(),
            "licenseterms" | "license" => out.license = said.clone(),
            _ => {}
        }
    }
    let to: Affine = STAY.map(|c| c.map(|x| x * scale));
    let mut aside = 0;
    for item in &root.build {
        put(&models, item, &to, 0, &mut out.soup, &mut aside)?;
    }
    if root.build.is_empty() {
        // Nothing is set out to be printed: take what there is.
        let mut ids: Vec<&u32> = root.objects.iter().filter(|(_, o)| !o.soup.triangles.is_empty()).map(|(id, _)| id).collect();
        ids.sort();
        for id in ids {
            put(&models, &Use { file: main.clone(), id: *id, to: STAY }, &to, 0, &mut out.soup, &mut aside)?;
        }
    }
    if aside > 0 {
        out.notes.push(format!("{aside} support or modifier objects in it were left out"));
    }
    Ok(out)
}

/// Add an object, and what it is made of, to `out`, carried by `by`.
fn put(models: &HashMap<String, Model>, what: &Use, by: &Affine, depth: usize, out: &mut Soup, aside: &mut usize) -> Result<(), String> {
    if depth > 32 {
        return Err("an object in it is made of itself".into());
    }
    let object = models.get(&what.file.trim_start_matches('/').to_ascii_lowercase()).and_then(|m| m.objects.get(&what.id));
    let object = object.ok_or_else(|| format!("it uses an object ({}) that isn't in it", what.id))?;
    if object.aside {
        *aside += 1;
        return Ok(());
    }
    let turn = |c: Vec3| -> Vec3 { std::array::from_fn(|k| by[0][k] * c[0] + by[1][k] * c[1] + by[2][k] * c[2]) };
    let to: Affine = [turn(what.to[0]), turn(what.to[1]), turn(what.to[2]), carried(by, what.to[3])];
    if out.triangles.len() + object.soup.triangles.len() > MOST_TRIANGLES || out.points.len() + object.soup.points.len() > 3 * MOST_TRIANGLES {
        return Err(too_many());
    }
    // A mirroring transform turns the triangles inside out.
    let cross = [to[0][1] * to[1][2] - to[0][2] * to[1][1], to[0][2] * to[1][0] - to[0][0] * to[1][2], to[0][0] * to[1][1] - to[0][1] * to[1][0]];
    let mirrored = (0..3).map(|k| cross[k] * to[2][k]).sum::<f64>() < 0.0;
    let base = out.points.len() as u32;
    out.points.extend(object.soup.points.iter().map(|p| carried(&to, *p)));
    out.triangles.extend(object.soup.triangles.iter().map(|&[a, b, c]| if mirrored { [a + base, c + base, b + base] } else { [a + base, b + base, c + base] }));
    for part in &object.parts {
        put(models, part, &to, depth + 1, out, aside)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    /// A 10 mm cube's corners and triangles.
    fn cube() -> Soup {
        let points = (0..8).map(|i| [0, 1, 2].map(|k| if i >> k & 1 == 1 { 10.0 } else { 0.0 })).collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        Soup { points, triangles: quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect() }
    }

    fn volume(s: &Soup) -> f64 {
        s.triangles.iter().map(|t| t.map(|i| s.points[i as usize])).map(|[a, b, c]| (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0).sum()
    }

    fn binary(s: &Soup, head: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; 80];
        out[..head.len()].copy_from_slice(head);
        out.extend((s.triangles.len() as u32).to_le_bytes());
        for t in &s.triangles {
            out.extend([0u8; 12]);
            t.iter().flat_map(|&i| s.points[i as usize]).for_each(|c| out.extend((c as f32).to_le_bytes()));
            out.extend([0u8; 2]);
        }
        out
    }

    fn text(s: &Soup) -> String {
        let mut out = String::from("solid a cube\n");
        for t in &s.triangles {
            out += "facet normal 0 0 0\n outer loop\n";
            t.iter().map(|&i| s.points[i as usize]).for_each(|p| out += &format!("  vertex {:e} {} {}\n", p[0], p[1], p[2]));
            out += " endloop\nendfacet\n";
        }
        out + "endsolid a cube\n"
    }

    fn zipped(files: &[(&str, &str)]) -> Vec<u8> {
        let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
        for (name, body) in files {
            zip.start_file(*name, zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated)).unwrap();
            zip.write_all(body.as_bytes()).unwrap();
        }
        zip.finish().unwrap().into_inner()
    }

    fn mesh_xml(s: &Soup) -> String {
        let v: String = s.points.iter().map(|p| format!("<vertex x=\"{}\" y='{}' z=\"{}\" />", p[0], p[1], p[2])).collect();
        let t: String = s.triangles.iter().map(|t| format!("<triangle v1=\"{}\" v2=\"{}\" v3=\"{}\" p1=\"0\"/>", t[0], t[1], t[2])).collect();
        format!("<mesh><vertices>{v}</vertices><triangles>{t}</triangles></mesh>")
    }

    #[test]
    fn both_kinds_of_stl_read_the_same() {
        let cube = cube();
        let b = parse(&binary(&cube, b"made by a test"), "stl").unwrap();
        assert_eq!((b.format, b.soup.triangles.len(), b.soup.points.len()), ("binary STL", 12, 8));
        assert!((volume(&b.soup) - 1000.0).abs() < 1e-6 && b.notes.is_empty());
        let t = parse(text(&cube).as_bytes(), "stl").unwrap();
        assert_eq!(t.format, "text STL");
        assert_eq!(t.soup, b.soup);
        // A binary file may start with "solid" as well, and end in rubbish.
        let mut odd = binary(&cube, b"solid facet or not");
        assert_eq!(parse(&odd, "stl").unwrap().soup, b.soup);
        odd.extend(b"more");
        let odd = parse(&odd, "stl").unwrap();
        assert!(odd.soup == b.soup && odd.notes[0].contains("4 bytes"), "{:?}", odd.notes);
        // Windows line ends, capitals and no last line.
        let shouted = text(&cube).to_uppercase().replace('\n', "\r\n").replace("ENDSOLID A CUBE", "");
        let shouted = parse(shouted.as_bytes(), "stl").unwrap();
        assert!(shouted.soup == b.soup && shouted.notes[0].contains("endsolid"));
    }

    #[test]
    fn broken_files_say_what_is_wrong() {
        let says = |bytes: &[u8], ext: &str| parse(bytes, ext).unwrap_err();
        let whole = binary(&cube(), b"");
        assert!(says(&whole[..whole.len() - 70], "stl").contains("cut off: it says it has 12 triangles, but holds only 10"));
        assert!(says(&whole[..40], "stl").contains("too short"));
        assert!(says(b"", "stl").contains("empty"));
        // A count no file could hold isn't believed, let alone made room for.
        let mut liar = whole.clone();
        liar[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(says(&liar, "stl").contains("4294967295 triangles, and holds 12 at most"));
        let mut nan = whole.clone();
        nan[96..100].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(says(&nan, "stl").contains("isn't a number"));
        let mut far = whole.clone();
        far[96..100].copy_from_slice(&1e20f32.to_le_bytes());
        assert!(says(&far, "stl").contains("can't be right"));
        let words = text(&cube());
        for part in 2..9 {
            assert!(says(&words.as_bytes()[..words.len() * part / 10 + 1], "stl").contains("cut off"));
        }
        assert!(says(words.replacen("0e0", "zero", 1).as_bytes(), "stl").contains("line 4: a corner needs three numbers"));
        assert!(says(b"solid nothing\nendsolid\n", "stl").contains("no triangles"));
        assert!(says(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9\n", "obj").contains("line 4: there is no corner 9"));
        assert!(says(b"v 0 0 0\nf 1 2\n", "obj").contains("line 2: a face needs three corners"));
        assert!(says(b"v 0 0\n", "obj").contains("line 1: a corner needs three numbers"));
        assert!(says(b"PK\x03\x04 not really", "3mf").contains("isn't a 3MF file"));
        assert!(says(b"x", "ply").contains("use .stl, .3mf or .obj"));
        let gone = read(Path::new("/nowhere/at-all.stl")).unwrap_err();
        assert!(gone.contains("can't read /nowhere/at-all.stl"));
    }

    #[test]
    fn an_obj_takes_polygons_and_every_way_of_numbering() {
        let text = b"# a box\nmtllib x.mtl\nv 0 0 0\nv 10 0 0\nv 10 10 0\nv 0 10 0\nv 0 0 5\nv 10 0 5\nv 10 10 5\nv 0 10 5\nvn 0 0 1\n\
            f 4 3 2 1\nf 5//1 6//1 7//1 8//1\nf 1/1/1 2/2/1 6/3/1 5/4/1\nf -7 -6 \\\n -2 -3\nf 3 4 8 7\nf 4 1 5 8\n";
        let m = parse(text, "obj").unwrap();
        assert_eq!((m.format, m.soup.triangles.len()), ("OBJ", 12));
        assert!((volume(&m.soup) - 500.0).abs() < 1e-9, "{}", volume(&m.soup));
        assert_eq!(m.soup.bounds(), Some(([0.0; 3], [10.0, 10.0, 5.0])));
    }

    #[test]
    fn a_3mf_puts_its_parts_where_they_go_in_its_own_unit() {
        let rels = r#"<Relationships><Relationship Target="/3D/main.model" Id="r" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>"#;
        let main = r#"<?xml version="1.0"?><!-- > --><model unit="centimeter" xmlns:p="x">
            <metadata name="Title">Two &amp; a bit</metadata><metadata name="Designer">Somebody</metadata><metadata name="LicenseTerms">CC0</metadata>
            <resources><object id="5" type="model"><components>
              <component objectid="1" p:path="/3D/parts.model"/>
              <component objectid="1" p:path="/3D/parts.model" transform="-1 0 0 0 1 0 0 0 1 0 0 20"/>
            </components></object></resources>
            <build><item objectid="5" transform="1 0 0 0 1 0 0 0 1 3 0 0"/></build></model>"#;
        let parts = format!(r#"<model unit="millimeter"><resources><object id="1">{}</object><object id="2" type="support">{}</object></resources><build/></model>"#, mesh_xml(&cube()), mesh_xml(&cube()));
        let m = parse(&zipped(&[("_rels/.rels", rels), ("3D/main.model", main), ("3D/parts.model", &parts)]), "3mf").unwrap();
        assert_eq!((m.title.as_str(), m.author.as_str(), m.license.as_str()), ("Two & a bit", "Somebody", "CC0"));
        // 10 units is 100 mm here; the second one is mirrored, and still
        // faces outward.
        assert_eq!(m.soup.bounds(), Some(([-70.0, 0.0, 0.0], [130.0, 100.0, 300.0])));
        assert!((volume(&m.soup) - 2e6).abs() < 1.0, "{}", volume(&m.soup));

        let looped = r#"<model><resources><object id="1"><components><component objectid="1"/></components></object></resources><build><item objectid="1"/></build></model>"#;
        assert!(parse(&zipped(&[("3D/3dmodel.model", looped)]), "3mf").unwrap_err().contains("made of itself"));
        let cut = &parts[..parts.len() / 2];
        assert!(parse(&zipped(&[("3D/3dmodel.model", cut)]), "3mf").unwrap_err().contains("cut off"));
        // Objects that aren't set out to be printed are taken all the same.
        let bare = format!(r#"<model><resources><object id="1">{}</object></resources></model>"#, mesh_xml(&cube()));
        assert_eq!(parse(&zipped(&[("3D/3dmodel.model", &bare)]), "3mf").unwrap().soup.triangles.len(), 12);
    }
}
