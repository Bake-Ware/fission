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

use serde::{Deserialize, Serialize};

use crate::{BooleanOp, Vec3};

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
}
