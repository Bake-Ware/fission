//! What is known about a part, and how sure it is.

use serde::{Deserialize, Serialize};

/// How far a part's geometry can be trusted. Only ever changed by asking for
/// it: nothing here raises it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Trust {
    /// The maker's own file.
    Maker,
    /// From a library somebody looks after (KiCad, Adafruit).
    Curated,
    /// Anybody's upload, or not known.
    #[default]
    Community,
    /// Checked with calipers against the real thing.
    Calipers,
}

impl Trust {
    pub const ALL: [Trust; 4] = [Trust::Maker, Trust::Curated, Trust::Community, Trust::Calipers];

    /// The word the command line takes.
    pub fn word(self) -> &'static str {
        match self {
            Trust::Maker => "maker",
            Trust::Curated => "curated",
            Trust::Community => "community",
            Trust::Calipers => "calipers",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Trust::Maker => "from the maker",
            Trust::Curated => "curated library, unverified",
            Trust::Community => "community upload, unverified",
            Trust::Calipers => "checked with calipers",
        }
    }

    pub fn verified(self) -> bool {
        matches!(self, Trust::Maker | Trust::Calipers)
    }

    pub fn parse(word: &str) -> Result<Trust, String> {
        Trust::ALL.into_iter().find(|t| t.word() == word).ok_or_else(|| {
            format!("unknown trust '{word}' (use {})", Trust::ALL.map(Trust::word).join(", "))
        })
    }
}

/// The part's box, measured from its geometry, in the file's coordinates (mm).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Measured {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Measured {
    pub fn size(&self) -> [f64; 3] {
        std::array::from_fn(|k| self.max[k] - self.min[k])
    }
}

/// A size the maker or a datasheet gives: two or three lengths in any order.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Stated {
    pub size: Vec<f64>,
    /// What it is the size of, when not everything ("the board, without its
    /// USB connector").
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub of: String,
    /// What the same thing measures in the file, length for length, when it
    /// isn't the whole box; empty: the box.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub measured: Vec<f64>,
    pub from: String,
}

/// How a stated size compares with the measured box.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SizeCheck {
    /// Every stated length is within [`SIZE_TOLERANCE`] of a measured one.
    pub matches: bool,
    /// (stated, measured) for each stated length, best paired.
    pub pairs: Vec<(f64, f64)>,
    pub of: String,
    pub from: String,
}

/// How far a measured length may be from the stated one, in mm: under the
/// millimetre a bad upload is off by, over what a drawing rounds away.
pub const SIZE_TOLERANCE: f64 = 0.25;

impl SizeCheck {
    pub fn describe(&self) -> String {
        let list = |of: fn(&(f64, f64)) -> f64| self.pairs.iter().map(|p| length(of(p))).collect::<Vec<_>>().join(" x ");
        let mut text = format!("stated {}, measured {} mm", list(|p| p.0), list(|p| p.1));
        if !self.matches {
            let worst = self.pairs.iter().map(|(s, m)| m - s).max_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap_or(0.0);
            text += &format!(": MISMATCH, {} mm {} at worst", length(worst.abs()), if worst > 0.0 { "larger" } else { "smaller" });
        }
        if !self.of.is_empty() {
            text += &format!(" (of {})", self.of);
        }
        text
    }
}

/// A length as people write it: two decimals, no trailing zeros.
pub(crate) fn length(v: f64) -> String {
    let text = format!("{v:.2}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// A named length, and who says so.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Dimension {
    pub name: String,
    pub mm: f64,
    pub from: String,
    /// Measured on the real part.
    #[serde(default, skip_serializing_if = "is_false")]
    pub calipers: bool,
}

fn is_false(b: &bool) -> bool {
    !b
}

/// Which way is up when the part lies as it is normally mounted.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Up {
    pub dir: [f64; 3],
    pub from: String,
}

/// A mounting hole.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Hole {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// On the hole's axis, where a screw head or standoff would sit.
    pub at: [f64; 3],
    /// Along the hole, pointing away from the part at `at`.
    pub axis: [f64; 3],
    pub diameter: f64,
    /// Its thread, if it has one ("M2").
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub thread: String,
    pub from: String,
}

/// Somewhere a case must be open: a port, a button, a screen, a lens.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Opening {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// What it is, in lower case: `usb-c`, `micro-usb`, `mini-hdmi`,
    /// `microsd`, `button`, `screen`, `lens`, `antenna`, `connector`...
    pub kind: String,
    /// The middle of its outermost face.
    pub at: [f64; 3],
    /// The way out of the part: where a plug or a finger comes from.
    pub out: [f64; 3],
    /// Its width along `across` and its height square to that and `out`, mm.
    pub size: [f64; 2],
    pub across: [f64; 3],
    /// Corner radius (half the height for a USB-C shell).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub round: f64,
    pub from: String,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// The points and sizes of a part, on their own: what `parts points` reads.
/// Everything is optional, in the file's own coordinates (mm), and says
/// where it came from.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Points {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub up: Option<Up>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub stated: Vec<Stated>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub dimensions: Vec<Dimension>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<Hole>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub openings: Vec<Opening>,
}

impl Points {
    /// Why the data can't be used, if it can't: every entry needs a source,
    /// real numbers and unit directions.
    pub fn check(&self) -> Result<(), String> {
        let unit = |what: &str, d: [f64; 3]| {
            let len = d.iter().map(|x| x * x).sum::<f64>().sqrt();
            if (len - 1.0).abs() < 1e-3 { Ok(()) } else { Err(format!("{what} isn't a direction of length 1")) }
        };
        let finite = |what: &str, v: &[f64]| if v.iter().all(|x| x.is_finite()) { Ok(()) } else { Err(format!("{what} isn't a number")) };
        let positive = |what: &str, v: &[f64]| if v.iter().all(|x| *x > 0.0 && x.is_finite()) { Ok(()) } else { Err(format!("{what} must be more than zero")) };
        let sourced = |what: &str, from: &str| if from.trim().is_empty() { Err(format!("{what} doesn't say where it came from")) } else { Ok(()) };
        if let Some(up) = &self.up {
            unit("up", up.dir)?;
            sourced("up", &up.from)?;
        }
        for s in &self.stated {
            if !(1..=3).contains(&s.size.len()) {
                return Err("a stated size has one to three lengths".into());
            }
            positive("a stated size", &s.size)?;
            if !s.measured.is_empty() && s.measured.len() != s.size.len() {
                return Err("a stated size has as many measured lengths as stated ones, or none".into());
            }
            positive("a measured size", &s.measured)?;
            sourced("a stated size", &s.from)?;
        }
        for d in &self.dimensions {
            let what = format!("dimension '{}'", d.name);
            positive(&what, &[d.mm])?;
            sourced(&what, &d.from)?;
        }
        for (i, h) in self.holes.iter().enumerate() {
            let what = format!("hole {} {}", i + 1, h.name);
            finite(&what, &h.at)?;
            unit(&format!("{what}'s axis"), h.axis)?;
            positive(&format!("{what}'s diameter"), &[h.diameter])?;
            sourced(&what, &h.from)?;
        }
        for (i, o) in self.openings.iter().enumerate() {
            let what = format!("opening {} {}", i + 1, o.name);
            finite(&what, &o.at)?;
            unit(&format!("{what}'s way out"), o.out)?;
            unit(&format!("{what}'s across"), o.across)?;
            if o.out.iter().zip(o.across).map(|(a, b)| a * b).sum::<f64>().abs() > 1e-3 {
                return Err(format!("{what}'s across isn't square to its way out"));
            }
            positive(&format!("{what}'s size"), &o.size)?;
            if !(o.round >= 0.0) {
                return Err(format!("{what}'s corner radius can't be negative"));
            }
            if o.kind.trim().is_empty() {
                return Err(format!("{what} has no kind"));
            }
            sourced(&what, &o.from)?;
        }
        Ok(())
    }
}

/// Everything known about one part: `part.ron` in its folder.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Manifest {
    /// Stable: what designs call it. Also its folder's name.
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub aliases: Vec<String>,
    #[serde(default)]
    pub maker: String,
    #[serde(default)]
    pub category: String,
    /// The STEP file beside this one, exactly as fetched.
    pub file: String,
    /// The file's SHA-256, in hex.
    pub sha256: String,
    /// Where it came from: a hit (`kicad:...`), a URL (with `#member` for a
    /// file inside an archive), or empty for a file added by hand.
    #[serde(default)]
    pub source: String,
    /// The day it was fetched, `YYYY-MM-DD`.
    pub fetched: String,
    /// The licence as the source states it, or "unknown".
    pub license: String,
    pub trust: Trust,
    pub measured: Measured,
    /// Anything else worth knowing.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub notes: String,
    /// Up, stated sizes, dimensions, holes and openings.
    #[serde(default)]
    pub points: Points,
}

impl Manifest {
    pub fn from_ron(text: &str) -> Result<Manifest, String> {
        let m: Manifest = ron::from_str(text).map_err(|e| e.to_string())?;
        m.points.check()?;
        Ok(m)
    }

    pub fn to_ron(&self) -> String {
        ron::ser::to_string_pretty(self, ron::ser::PrettyConfig::default()).expect("a manifest is always writable")
    }

    /// Each stated size against the measured box.
    pub fn size_checks(&self) -> Vec<SizeCheck> {
        self.points.stated.iter().map(|s| check_size(s, self.measured.size())).collect()
    }

    /// The name with its maker, once.
    pub fn title(&self) -> String {
        if self.maker.is_empty() || self.name.to_lowercase().contains(&self.maker.to_lowercase()) {
            self.name.clone()
        } else {
            format!("{} {}", self.maker, self.name)
        }
    }
}

/// Pair each stated length with a measured one, the way that fits best.
fn check_size(stated: &Stated, measured: [f64; 3]) -> SizeCheck {
    if !stated.measured.is_empty() {
        return compared(stated, stated.size.iter().copied().zip(stated.measured.iter().copied()).collect());
    }
    let orders = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
    let off = |order: &[usize; 3]| stated.size.iter().zip(order).map(|(s, &k)| (s - measured[k]).abs()).sum::<f64>();
    let best = orders.iter().min_by(|a, b| off(a).total_cmp(&off(b))).unwrap();
    compared(stated, stated.size.iter().zip(best).map(|(&s, &k)| (s, measured[k])).collect())
}

fn compared(stated: &Stated, pairs: Vec<(f64, f64)>) -> SizeCheck {
    SizeCheck {
        matches: pairs.iter().all(|(s, m)| (s - m).abs() <= SIZE_TOLERANCE),
        pairs,
        of: stated.of.clone(),
        from: stated.from.clone(),
    }
}

/// SHA-256 in lower-case hex.
pub fn hash(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

/// A name as an id: lower-case letters and digits with single dashes.
pub fn slug(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_lowercase());
        } else if !out.is_empty() && !out.ends_with('-') {
            out.push('-');
        }
    }
    out.truncate(80);
    out.trim_end_matches('-').to_string()
}

/// Today as `YYYY-MM-DD` (UTC).
pub fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (y, m, d) = civil((secs / 86_400) as i64);
    format!("{y:04}-{m:02}-{d:02}")
}

/// Days since 1970 as (year, month, day): Howard Hinnant's `civil_from_days`.
pub(crate) fn civil(days: i64) -> (i64, i64, i64) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, doy - (153 * mp + 2) / 5 + 1)
}
