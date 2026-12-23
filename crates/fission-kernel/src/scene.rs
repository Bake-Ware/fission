//! A scene: one boolean tree over B-rep solids and field shapes, meshed as one
//! watertight body for printing.
//!
//! A B-rep solid keeps its own history (the timeline that built it); a field
//! shape is a distance function. Joins, cuts and intersections can round
//! their seams by a blend radius, which only a field can do, so a blended
//! B-rep solid takes part as its field. A sharp boolean with a B-rep solid on
//! either side is done on meshes instead, after the field side is meshed, so
//! a bore cut from a field skin is the B-rep bore, not the field mesher's
//! guess at it.

use std::any::Any;
use std::sync::{Arc, OnceLock};

use serde::{Deserialize, Serialize};

use crate::{BooleanOp, Profile, Vec3};

/// A field primitive, placed in world coordinates (mm).
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Sphere { center: Vec3, radius: f64 },
    /// A rod from `a` to `b` with round ends, `radius` thick at `a` and
    /// `end_radius` at `b` (0 or not given: the same): a tapered capsule.
    Capsule {
        a: Vec3,
        b: Vec3,
        radius: f64,
        end_radius: f64,
    },
    /// An axis-aligned box, its edges and corners rounded by `round`.
    Box {
        center: Vec3,
        size: Vec3,
        round: f64,
    },
    /// A ball stretched along the axes: `radii` along x, y and z.
    Ellipsoid { center: Vec3, radii: Vec3 },
    /// A rod along a curve given as points close together, each with the
    /// radius there; between two points it is a [`Shape::Capsule`]. A closed
    /// curve ends on its first point.
    Tube { points: Vec<(Vec3, f64)> },
    /// A flat profile pushed along its plane's normal, its ends' rims and the
    /// corners between its straight lines rounded by `round`. Its loops
    /// are taken as even-odd, so the holes may hold islands.
    Extrude { profile: Profile, distance: f64, round: f64 },
    /// A flat profile turned about an axis in its plane, its straight
    /// corners rounded by `round`.
    Revolve { profile: Profile, origin: Vec3, axis: Vec3, degrees: f64, round: f64 },
}

/// A move that keeps every distance: turns, shifts and mirrors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Isometry {
    /// Rows of the turning (or mirroring) part, applied first.
    pub turn: [Vec3; 3],
    pub shift: Vec3,
}

impl Isometry {
    pub const NONE: Isometry = Isometry { turn: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], shift: [0.0; 3] };

    pub fn shift(by: Vec3) -> Isometry {
        Isometry { shift: by, ..Isometry::NONE }
    }

    /// Turned `degrees` about the line through `origin` along `axis` (right-
    /// handed). None if the axis has no direction.
    pub fn rotation(origin: Vec3, axis: Vec3, degrees: f64) -> Option<Isometry> {
        let k = unit(axis)?;
        let (s, c) = degrees.to_radians().sin_cos();
        // Rodrigues' rotation, as a matrix.
        let turn = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                let skew = [[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]][i][j];
                (if i == j { c } else { 0.0 }) + s * skew + (1.0 - c) * k[i] * k[j]
            })
        });
        Some(Isometry::about(origin, turn))
    }

    /// Reflected across the plane through `origin` with `normal`.
    pub fn mirror(origin: Vec3, normal: Vec3) -> Option<Isometry> {
        let n = unit(normal)?;
        let turn = std::array::from_fn(|i| std::array::from_fn(|j| (if i == j { 1.0 } else { 0.0 }) - 2.0 * n[i] * n[j]));
        Some(Isometry::about(origin, turn))
    }

    /// `turn`, keeping `origin` where it is.
    fn about(origin: Vec3, turn: [Vec3; 3]) -> Isometry {
        let moved = Isometry { turn, shift: [0.0; 3] }.apply(origin);
        Isometry { turn, shift: std::array::from_fn(|k| origin[k] - moved[k]) }
    }

    /// This, then `next`.
    pub fn then(&self, next: &Isometry) -> Isometry {
        Isometry {
            turn: std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| next.turn[i][k] * self.turn[k][j]).sum())),
            shift: next.apply(self.shift),
        }
    }

    /// Turns the z axis to point along `z` and the x axis as near `x` as
    /// square to that allows (without one, level: along the world's X for an
    /// upright z), then goes to `at`. None if `z` has no direction.
    pub fn frame(at: Vec3, z: Vec3, x: Option<Vec3>) -> Option<Isometry> {
        let z = unit(z)?;
        let square = |v: Vec3| {
            let along: f64 = (0..3).map(|k| v[k] * z[k]).sum();
            unit(std::array::from_fn(|k| v[k] - z[k] * along)).filter(|_| along.abs() < 0.9999 * (0..3).map(|k| v[k] * v[k]).sum::<f64>().sqrt())
        };
        let level = [-z[1], z[0], 0.0];
        let x = x.and_then(square).or_else(|| if z[2].abs() > 0.9999 { square([1.0, 0.0, 0.0]) } else { unit(level) })?;
        let y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
        Some(Isometry { turn: std::array::from_fn(|r| [x[r], y[r], z[r]]), shift: at })
    }

    pub fn inverse(&self) -> Isometry {
        let turn: [Vec3; 3] = std::array::from_fn(|i| std::array::from_fn(|j| self.turn[j][i]));
        let back = Isometry { turn, shift: [0.0; 3] }.apply(self.shift);
        Isometry { turn, shift: back.map(|x| -x) }
    }

    pub fn apply(&self, p: Vec3) -> Vec3 {
        std::array::from_fn(|i| self.turn[i][0] * p[0] + self.turn[i][1] * p[1] + self.turn[i][2] * p[2] + self.shift[i])
    }
}

fn unit(v: Vec3) -> Option<Vec3> {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    (len > 1e-12 && len.is_finite()).then(|| v.map(|x| x / len))
}

impl Shape {
    /// A capsule's radius at `b` (anything else: 0).
    pub fn end_radius(&self) -> f64 {
        match *self {
            Shape::Capsule { radius, end_radius, .. } => if end_radius > 0.0 { end_radius } else { radius },
            _ => 0.0,
        }
    }

    /// Why the shape can't be built, if it can't.
    pub fn check(&self) -> Result<(), String> {
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        match *self {
            Shape::Sphere { center, radius } if finite(&center) && radius > 0.0 && radius.is_finite() => Ok(()),
            Shape::Sphere { .. } => Err("a sphere needs a positive radius".into()),
            Shape::Capsule { a, b, radius, .. } => {
                let end = self.end_radius();
                if !(finite(&a) && finite(&b) && radius > 0.0 && end > 0.0 && radius.is_finite() && end.is_finite()) {
                    return Err("a capsule needs positive radii".into());
                }
                Ok(())
            }
            Shape::Box { center, size, round } => {
                if !(finite(&center) && size.iter().all(|s| *s > 0.0 && s.is_finite())) {
                    return Err("a box needs a positive size".into());
                }
                if !(round >= 0.0 && 2.0 * round <= size.iter().copied().fold(f64::INFINITY, f64::min)) {
                    return Err("a box's rounding can't be negative or more than half its smallest side".into());
                }
                Ok(())
            }
            Shape::Ellipsoid { center, radii } => {
                if !(finite(&center) && radii.iter().all(|r| *r > 0.0 && r.is_finite())) {
                    return Err("an ellipsoid needs three positive radii".into());
                }
                Ok(())
            }
            Shape::Tube { ref points } => {
                if points.is_empty() {
                    return Err("a tube needs a curve to follow".into());
                }
                if !points.iter().all(|(p, r)| finite(p) && *r > 0.0 && r.is_finite()) {
                    return Err("a tube needs a positive radius all along".into());
                }
                Ok(())
            }
            Shape::Extrude { distance, round, .. } => {
                if !(distance != 0.0 && distance.is_finite()) {
                    return Err("an extrusion needs a distance".into());
                }
                if !(round >= 0.0 && 2.0 * round <= distance.abs()) {
                    return Err("an extrusion's rounding can't be negative or more than half its distance".into());
                }
                Ok(())
            }
            Shape::Revolve { origin, axis, degrees, round, .. } => {
                if !(finite(&origin) && unit(axis).is_some()) {
                    return Err("a revolve needs an axis with a direction".into());
                }
                if !(degrees != 0.0 && degrees.is_finite()) {
                    return Err("a revolve needs an angle".into());
                }
                if !(round >= 0.0 && round.is_finite()) {
                    return Err("a revolve's rounding can't be negative".into());
                }
                Ok(())
            }
        }
    }
}

/// A node of the scene's boolean tree, over a kernel's solids.
#[derive(Clone, Debug)]
pub enum Tree<S> {
    /// A solid the kernel built (a B-rep body, or already a field body).
    Solid(S),
    /// A field primitive.
    Shape(Shape),
    /// The first node, then each later one joined to, cut from or
    /// intersected with what came before, its seam rounded by its blend
    /// radius (0: sharp). The first node's radius means nothing.
    Combine { op: BooleanOp, nodes: Vec<(Tree<S>, f64)> },
    /// Hollowed inward to a closed wall `thickness` thick.
    Shell { node: Box<Tree<S>>, thickness: f64 },
    /// Turned, shifted or mirrored.
    Moved { node: Box<Tree<S>>, by: Isometry },
    /// Everything within `by` mm of the node (shrunk, when negative).
    /// Always a field: a B-rep solid is taken as its recipe, or measured
    /// from its mesh.
    Grow { node: Box<Tree<S>>, by: f64 },
    /// The node as the one solid it looks like from outside: its surface is
    /// meshed, with cells this size, and depths in it are measured from
    /// that. Without it, a join is only as deep as the deepest of its
    /// pieces, so hollowing one leaves walls where they meet.
    Measured { node: Box<Tree<S>>, cell: f64 },
    /// A shape built as a B-rep solid, so its sharp seams are cut exactly:
    /// an extrusion, a full or partial revolve, or a box, none of them rounded.
    Exact(Shape),
    /// A node's outline, straight up and down.
    Column(Box<Column<S>>),
    /// The node, turned as `frame` says, at a point of the box round `of`:
    /// the box lies square to `frame`'s axes, and `side` picks the point,
    /// from -1 to 1 along each (0: the middle). `frame`'s shift counts from
    /// there, along those axes too.
    Beside { node: Box<Tree<S>>, of: Box<Tree<S>>, side: Vec3, frame: Isometry },
    /// What of the node lies on a plane, carried along `along` both ways
    /// without end. The plane is z = 0 of `frame`, which with an `on` counts
    /// from a point of the box round that, as for [`Tree::Beside`].
    Section { node: Box<Tree<S>>, on: Option<Box<(Tree<S>, Vec3)>>, frame: Isometry, along: Vec3 },
    /// Grown by `by` where it touches `near`, easing off to nothing `reach`
    /// mm away from it.
    Swell { node: Box<Tree<S>>, near: Box<Near<S>>, by: f64, reach: f64 },
    /// A node used in several places, so what it is made into is made once.
    Shared(Arc<Shared<S>>),
}

/// See [`Tree::Shared`].
#[derive(Debug)]
pub struct Shared<S> {
    pub node: Tree<S>,
    /// What a kernel made of it, for the kernel to keep.
    pub made: OnceLock<Box<dyn Any + Send + Sync>>,
}

impl<S> Tree<S> {
    /// To use in several places, by cloning it.
    pub fn shared(self) -> Tree<S> {
        match self {
            // There is nothing to save on these.
            Tree::Shared(_) | Tree::Solid(_) | Tree::Shape(_) | Tree::Exact(_) => self,
            node => Tree::Shared(Arc::new(Shared { node, made: OnceLock::new() })),
        }
    }
}

/// A node's outline as seen along a direction, made into a solid with
/// straight sides along it. A field, but its numbers are the outline's.
#[derive(Clone, Debug)]
pub struct Column<S> {
    pub node: Tree<S>,
    pub along: Vec3,
    /// Which way a [`Outline::Box`] lies: one side runs along this.
    pub across: Option<Vec3>,
    pub from: End<S>,
    pub to: End<S>,
    /// Stretched, where it doesn't, to reach here too.
    pub through: Option<End<S>>,
    /// How much wider it is than the outline, all round.
    pub grow: f64,
    pub outline: Outline,
    /// The radius of its upright corners. It is made wider rather than cut
    /// into the node (and its `grow`).
    pub round: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outline {
    /// The node's own, with notches narrower than twice this filled in.
    Close(f64),
    /// The rectangle round it.
    Box,
}

/// Where a [`Column`] ends.
#[derive(Clone, Debug)]
pub enum End<S> {
    /// This far past the node's lowest or highest point along the column.
    Bottom(f64),
    Top(f64),
    /// The same of another node.
    BottomOf(Tree<S>, f64),
    TopOf(Tree<S>, f64),
    /// At this distance along the direction, from the origin.
    At(f64),
    /// Out past everything.
    Past,
}

/// What a [`Tree::Swell`] keeps its distance by.
#[derive(Clone, Debug)]
pub enum Near<S> {
    Node(Tree<S>),
    /// The face of a solid that points along `normal`: of several, the one
    /// nearest `at`, or furthest out along `normal` if that isn't given.
    Face { solid: S, normal: Vec3, at: Option<Vec3> },
}

/// How finely to mesh a scene, and whether to go on with it.
#[derive(Clone, Copy)]
pub struct Meshing<'a> {
    /// Chord error of B-rep parts, in mm.
    pub tolerance: f64,
    /// Cell size of field parts, in mm (0: chosen from their size).
    pub cell: f64,
    /// Cells this many times larger than that: more than 1 for a quick look.
    pub coarser: f64,
    /// Check field meshes for places they pass through themselves before
    /// cutting them, as a file for printing deserves; a display needn't.
    pub careful: bool,
    /// Asked now and then: true to give up, with [`crate::KernelError::Stopped`].
    pub stop: &'a (dyn Fn() -> bool + Sync),
}

/// What a scene came out as, besides its mesh.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SceneReport {
    /// Booleans done on meshes (sharp ones with a B-rep solid on a side).
    pub mesh_booleans: usize,
    /// Field parts meshed, and the cell size they were meshed with (mm).
    pub fields_meshed: usize,
    pub cell: f64,
    /// Whether every edge is shared by exactly two triangles, facing
    /// opposite ways, with corners at the same place taken as one (as STL
    /// and 3MF readers take them).
    pub closed: bool,
    /// Edges that are open (or flipped), and edges shared by more than two
    /// triangles.
    pub open_edges: usize,
    pub shared_edges: usize,
    /// Separate pieces, and the genus (holes through) of the whole.
    pub pieces: usize,
    pub genus: i32,
    /// Loose bits too small to print, left out.
    #[serde(default)]
    pub specks: usize,
    /// Closed surfaces round a hollow, which `pieces` counts as well.
    #[serde(default)]
    pub hollows: usize,
    /// What became of the outside of the meshes from files in it, measured.
    #[serde(default)]
    pub sculpt: Option<SculptFate>,
    /// Rounded seams whose ball doesn't fit everywhere.
    #[serde(default)]
    pub tight: Vec<TightSeam>,
}

/// A rounded seam at places where a ball of its radius fits nowhere near,
/// because what meets there (or the gap between) is thinner than the ball:
/// there is no fillet to make, and the surface has a step.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TightSeam {
    pub op: crate::BooleanOp,
    pub radius: f64,
    /// One of the places.
    pub at: Vec3,
    /// The scene's node, as its messages name one. Empty: not known.
    pub node: String,
}

impl TightSeam {
    /// What to say about it.
    pub fn line(&self) -> String {
        let of = match self.op {
            BooleanOp::Union => "a Union",
            BooleanOp::Subtract => "a Cut",
            BooleanOp::Intersect => "an Intersect",
        };
        let node = if self.node.is_empty() { of } else { &self.node };
        let [x, y, z] = self.at;
        format!("no room for the {} mm blend of {node} near ({x:.1}, {y:.1}, {z:.1}): a part or a gap there is thinner than a ball of that radius, so the surface has a step; a smaller blend would fit", (self.radius * 1000.0).round() / 1000.0)
    }
}

/// How a mesh from a file came through a scene. Its surface is looked at in
/// many places; the shares are of those, from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SculptFate {
    /// Still the file's own triangles.
    pub own: f64,
    /// Meant to be where it was, but meshed again.
    pub remade: f64,
    /// Cut away, covered or moved, as the scene says.
    pub changed: f64,
    /// Where it was to stay (`own` and `remade`): the furthest it is off, and
    /// the furthest of all but the worst hundredth, in mm.
    pub off: f64,
    pub mostly_off: f64,
}

impl SculptFate {
    /// In a line.
    pub fn line(&self) -> String {
        let percent = |x: f64| if x > 0.0 && x < 0.01 { "under 1%".to_string() } else { format!("{:.0}%", 100.0 * x) };
        let left = self.own + self.remade;
        if left == 0.0 {
            return "nothing is left of the sculpt's own outside".into();
        }
        let how = match (self.remade > 0.002 * left, self.own > 0.0) {
            (false, _) => "kept, with the file's own triangles".to_string(),
            (true, true) => format!("kept but for {} of it, which was meshed again", percent(self.remade / left)),
            (true, false) => "meshed again".into(),
        };
        let off = if self.off < 1e-3 { "nowhere off by a thousandth of a mm".into() } else { format!("at most {:.3} mm off ({:.3} mm but for a hundredth of it)", self.off, self.mostly_off) };
        let cut = if self.changed > 0.0 { format!("; {} of the sculpt's surface was cut or covered", percent(self.changed)) } else { String::new() };
        format!("the sculpt's outside was {how}, {off}{cut}")
    }
}
