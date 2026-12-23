//! A mesh somebody else made: bare triangles, and what is said about them.

use serde::{Deserialize, Serialize};

use crate::Vec3;

/// Triangles as a file has them, in mm, with nothing promised about them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Soup {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl Soup {
    /// The box round every corner a triangle uses.
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in self.triangles.iter().flatten().map(|&i| self.points[i as usize]) {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo[0] <= hi[0]).then_some((lo, hi))
    }

    pub fn append(&mut self, other: &Soup) {
        let base = self.points.len() as u32;
        self.points.extend(&other.points);
        self.triangles.extend(other.triangles.iter().map(|t| t.map(|i| i + base)));
    }
}

/// An opening in a mesh, and what was done about it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MeshHole {
    /// The middle of its rim, in mm.
    pub at: Vec3,
    /// How wide it is: the longest way across.
    pub width: f64,
    /// The area of the patch that closes it, in mm².
    pub area: f64,
    /// Its rim lies in a plane, as where a figure was cut off its base.
    pub flat: bool,
}

/// What a mesh is like, looked at before it is used.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MeshReport {
    pub triangles: usize,
    /// Lowest and highest corner, in mm.
    pub min: Vec3,
    pub max: Vec3,
    /// Separate pieces, not counting cavities.
    pub pieces: usize,
    /// Closed surfaces round a hollow inside a piece.
    pub cavities: usize,
    /// Openings, the largest first (at most [`MeshReport::HOLES_KEPT`]), and
    /// how many there are.
    pub holes: Vec<MeshHole>,
    pub hole_count: usize,
    /// Triangles that faced the wrong way.
    pub flipped: usize,
    /// Triangles without an area, or there twice.
    pub useless: usize,
    /// Open scraps next to nothing in size, left out.
    pub scraps: usize,
    /// Its surface runs through itself, or pieces run into each other.
    pub crossing: bool,
    /// It only touches itself, or goes this far through itself, in mm: no
    /// more than rounding a file's numbers can do ([`MeshReport::GRAZE`]).
    #[serde(default)]
    pub grazing: Option<f64>,
    /// Pieces after what crosses was joined.
    pub solids: usize,
    /// In mm³ and mm², once mended.
    pub volume: f64,
    pub area: f64,
    /// The mended surface isn't the file's own triangles but a new skin over
    /// them, which nowhere is further off than this, in mm.
    pub reskinned: Option<f64>,
    /// Why its inside can't be told from its outside, if it can't.
    pub too_open: Option<String>,
}

impl MeshReport {
    pub const HOLES_KEPT: usize = 20;
    /// Shells that go no further than this through each other, in mm, only
    /// touch. A corner in an STL a metre from the origin is off by up to
    /// 0.00003, and two sheets a hair apart may be made to touch.
    pub const GRAZE: f64 = 0.01;

    pub fn size(&self) -> Vec3 {
        std::array::from_fn(|k| self.max[k] - self.min[k])
    }

    /// Whether its inside is certain enough to build on.
    pub fn trusted(&self) -> bool {
        self.too_open.is_none()
    }

    /// Nothing about it needed mending.
    pub fn clean(&self) -> bool {
        self.trusted() && self.hole_count == 0 && self.flipped == 0 && self.useless == 0 && self.scraps == 0 && !self.crossing && self.grazing.is_none() && self.reskinned.is_none()
    }

    /// Size, pieces, what is wrong, and whether to trust it, in a line.
    pub fn line(&self) -> String {
        let count = |n: usize, one: &str, many: &str| format!("{n} {}", if n == 1 { one } else { many });
        let [x, y, z] = self.size();
        let mut out = vec![format!("{x:.1} x {y:.1} x {z:.1} mm"), count(self.triangles, "triangle", "triangles"), count(self.pieces, "piece", "pieces")];
        if self.cavities > 0 {
            out.push(count(self.cavities, "cavity", "cavities"));
        }
        if self.hole_count > 0 {
            let widest = self.holes.iter().map(|h| h.width).fold(0.0, f64::max);
            out.push(format!("{} (widest {widest:.1} mm)", count(self.hole_count, "hole", "holes")));
        }
        if self.flipped > 0 {
            out.push(count(self.flipped, "flipped face", "flipped faces"));
        }
        if self.crossing {
            out.push("shells that cross".into());
        }
        if let Some(deep) = self.grazing {
            out.push(if deep < 1e-4 { "shells that touch".into() } else { format!("shells that touch (by {deep:.4} mm at most)") });
        }
        if self.useless > 0 {
            out.push(count(self.useless, "useless triangle", "useless triangles"));
        }
        if self.scraps > 0 {
            out.push(count(self.scraps, "loose scrap", "loose scraps"));
        }
        let verdict = match (&self.too_open, self.clean()) {
            (Some(why), _) => format!("not to be trusted as a solid: {why}"),
            (None, true) => "a clean solid".into(),
            (None, false) => "can be mended and used".into(),
        };
        format!("{}; {verdict}", out.join(", "))
    }
}
