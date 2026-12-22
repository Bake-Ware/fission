//! Getting files from the network, or out of the archive they came in.
//! What comes back is untrusted: sizes are capped, archives are read in
//! memory without writing anything out, and a file must be STEP.

use std::io::Read;

/// The largest file fetched or unpacked.
pub const LARGEST: u64 = 300 * 1024 * 1024;

/// An answer from a server.
#[derive(Clone, Debug, Default)]
pub struct Response {
    pub status: u16,
    pub body: Vec<u8>,
    /// Header names in lower case.
    pub headers: Vec<(String, String)>,
}

impl Response {
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    /// The body of a good answer, or what went wrong in plain words.
    pub fn ok(self, what: &str) -> Result<Response, String> {
        match self.status {
            200..=299 => Ok(self),
            429 => Err(self.limited(what)),
            403 if self.header("x-ratelimit-remaining") == Some("0") => Err(self.limited(what)),
            401 | 403 => Err(format!("{what} refused to give it (HTTP {})", self.status)),
            404 | 410 => Err(format!("{what} doesn't have it any more (HTTP {})", self.status)),
            s => Err(format!("{what} answered with HTTP {s}")),
        }
    }

    fn limited(&self, what: &str) -> String {
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
        let number = |name: &str| self.header(name).and_then(|v| v.parse::<u64>().ok());
        let wait = number("retry-after").or_else(|| number("x-ratelimit-reset").or(number("ratelimit-reset")).map(|at| at.saturating_sub(now)));
        match wait {
            Some(s) => format!("{what} is limiting requests; try again in {} min", s.div_ceil(60).max(1)),
            None => format!("{what} is limiting requests; try again later"),
        }
    }
}

/// How the library reaches the network. An error is a request that got no
/// answer (offline, timed out), said in a few words.
pub trait Http: Sync {
    fn get(&self, url: &str) -> Result<Response, String>;
}

/// `text` with everything a URL's path can't hold escaped, slashes kept.
pub fn url_path(text: &str) -> String {
    text.bytes()
        .map(|b| match b {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' | b'/' => (b as char).to_string(),
            _ => format!("%{b:02X}"),
        })
        .collect()
}

/// A STEP file, and its name.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    pub name: String,
    pub bytes: Vec<u8>,
}

fn is_step_name(name: &str) -> bool {
    let name = name.to_ascii_lowercase();
    name.ends_with(".step") || name.ends_with(".stp")
}

/// The last part of a path, kept to characters a file name can always have.
fn file_name(path: &str) -> String {
    let last = path.rsplit(['/', '\\']).next().unwrap_or("");
    let clean: String = last.chars().map(|c| if c.is_alphanumeric() || " ._-()+".contains(c) { c } else { '_' }).collect();
    let clean = clean.trim_start_matches(['.', ' ']).to_string();
    if is_step_name(&clean) { clean } else { format!("{}.step", if clean.is_empty() { "part" } else { &clean }) }
}

/// The STEP file in `bytes`, which is either that or an archive holding it.
/// `member` picks one when an archive has several.
pub fn step_in(name: &str, bytes: Vec<u8>, member: Option<&str>) -> Result<Step, String> {
    let is_zip = bytes.starts_with(b"PK\x03\x04");
    let is_rar = bytes.starts_with(b"Rar!\x1a\x07");
    if !is_zip && !is_rar {
        if member.is_some() {
            return Err(format!("{name} isn't an archive, so there is nothing to pick from it"));
        }
        check_step(name, &bytes)?;
        return Ok(Step { name: file_name(name), bytes });
    }
    let files = if is_zip { zip_names(name, &bytes)? } else { rar_names(name, &bytes)? };
    // macOS puts a "._" twin beside each file.
    let steps: Vec<&String> = files.iter().filter(|f| is_step_name(f) && !f.starts_with("__MACOSX/")).collect();
    let list = || steps.iter().map(|f| format!("\n  --member {}", crate::quoted(f))).collect::<String>();
    let chosen = match (member, steps.as_slice()) {
        (_, []) => return Err(format!("{name} holds no STEP file")),
        (Some(m), _) => steps.iter().find(|f| f.as_str() == m).ok_or_else(|| format!("{name} has no STEP file '{m}'; it has:{}", list()))?,
        (None, [only]) => only,
        (None, _) => return Err(format!("{name} holds several STEP files; pick one with:{}", list())),
    };
    let inside = if is_zip { zip_read(name, &bytes, chosen)? } else { rar_read(name, &bytes, chosen)? };
    check_step(chosen, &inside)?;
    Ok(Step { name: file_name(chosen), bytes: inside })
}

fn check_step(name: &str, bytes: &[u8]) -> Result<(), String> {
    let head = &bytes[..bytes.len().min(400)];
    let text = String::from_utf8_lossy(head);
    if text.trim_start_matches('\u{feff}').trim_start().starts_with("ISO-10303-21") {
        return Ok(());
    }
    Err(match () {
        _ if text.starts_with("version https://git-lfs") => format!("{name} is a Git LFS pointer, not the file itself"),
        _ if text.trim_start().to_ascii_lowercase().starts_with("<!doctype") || text.trim_start().starts_with("<html") => {
            format!("{name} is a web page, not a STEP file (the site may want a login or a click)")
        }
        _ => format!("{name} isn't a STEP file"),
    })
}

fn zip_names(name: &str, bytes: &[u8]) -> Result<Vec<String>, String> {
    let zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| format!("can't open {name}: {e}"))?;
    Ok(zip.file_names().filter_map(Result::ok).map(|n| n.into_owned()).collect())
}

fn zip_read(name: &str, bytes: &[u8], member: &str) -> Result<Vec<u8>, String> {
    let bad = |e: &dyn std::fmt::Display| format!("can't unpack {member} from {name}: {e}");
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| bad(&e))?;
    let mut out = Vec::new();
    // Counted as it unpacks: the size an archive claims can be a lie.
    zip.by_name(member).map_err(|e| bad(&e))?.take(LARGEST + 1).read_to_end(&mut out).map_err(|e| bad(&e))?;
    if out.len() as u64 > LARGEST {
        return Err(bad(&format!("it is over {} MB", LARGEST >> 20)));
    }
    Ok(out)
}

/// RAR is closed, so `bsdtar` (libarchive) reads it when it is there. It is
/// given the archive on stdin and asked for one file on stdout.
fn bsdtar(name: &str, bytes: &[u8], args: &[&str]) -> Result<Vec<u8>, String> {
    use std::io::Write;
    use std::process::{Command, Stdio};
    let mut child = Command::new("bsdtar")
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|_| format!("{name} is a RAR archive and bsdtar isn't installed; unpack it by hand and add the STEP file inside with --source"))?;
    let mut stdin = child.stdin.take().expect("piped");
    let stdout = child.stdout.take().expect("piped");
    std::thread::scope(|s| {
        s.spawn(move || {
            // It may stop reading once it has what it wants.
            let _ = stdin.write_all(bytes);
        });
        let mut out = Vec::new();
        let read = stdout.take(LARGEST + 1).read_to_end(&mut out);
        if out.len() as u64 > LARGEST {
            let _ = child.kill();
        }
        let done = child.wait();
        match (read, done) {
            (Ok(_), Ok(status)) if status.success() && out.len() as u64 <= LARGEST => Ok(out),
            _ => Err(format!("can't unpack {name}")),
        }
    })
}

fn rar_names(name: &str, bytes: &[u8]) -> Result<Vec<String>, String> {
    let list = bsdtar(name, bytes, &["-tf", "-"])?;
    Ok(String::from_utf8_lossy(&list).lines().map(String::from).collect())
}

fn rar_read(name: &str, bytes: &[u8], member: &str) -> Result<Vec<u8>, String> {
    // A member is a pattern to bsdtar; escaped, it means just itself.
    let exact: String = member.chars().flat_map(|c| "*?[]\\".contains(c).then_some('\\').into_iter().chain([c])).collect();
    bsdtar(name, bytes, &["-xOf", "-", "--", &exact])
}

/// Fetch `url` (its part after `#` names a file inside an archive).
pub fn download(http: &dyn Http, url: &str, member: Option<&str>) -> Result<Step, String> {
    let (address, inside) = match url.split_once('#') {
        Some((a, m)) => (a, Some(unescape(m))),
        None => (url, None),
    };
    if !address.starts_with("https://") {
        return Err(format!("{address}: only https:// addresses are fetched"));
    }
    let host = address[8..].split('/').next().unwrap_or("").to_string();
    let answer = http.get(address).map_err(|e| format!("can't reach {host}: {e}"))?.ok(&host)?;
    let name = unescape(address.split('?').next().unwrap_or("").rsplit('/').next().unwrap_or("part"));
    step_in(&name, answer.body, member.or(inside.as_deref()))
}

/// `%20` and the like, back to characters.
pub fn unescape(text: &str) -> String {
    let mut out = Vec::new();
    let mut rest = text.as_bytes();
    while let [b, tail @ ..] = rest {
        let hex = (*b == b'%').then(|| tail.get(..2)).flatten().and_then(|h| std::str::from_utf8(h).ok()).and_then(|h| u8::from_str_radix(h, 16).ok());
        rest = if hex.is_some() { &tail[2..] } else { tail };
        out.push(hex.unwrap_or(*b));
    }
    String::from_utf8_lossy(&out).into_owned()
}
