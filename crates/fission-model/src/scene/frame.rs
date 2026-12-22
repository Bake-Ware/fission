//! Nodes set on something else (a library part's own coordinates, or a side
//! of the box round other nodes) and columns drawn round other nodes: what
//! keeps a case lined up with its parts wherever they are moved.

use fission_kernel::{Isometry, Tree};
use serde::{Deserialize, Serialize};

use super::{Build, Node, Role};
use crate::num::{point, Num, Num3};

/// What a Place's `at` and directions count from.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum On {
    #[default]
    World,
    /// A library part, by its body's name: in the coordinates of its file,
    /// which are what its holes and openings are given in. A part placed in
    /// several copies gets the node on each.
    Part(String),
    /// A point of the box round `of` (only measured), which lies square to
    /// the node's axes: `side` goes from -1 to 1 along each of them (0: the
    /// middle). `at` counts from there, along the same axes.
    Box { of: Box<Node>, side: Num3 },
}

/// The outline a Column takes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Outline {
    /// The node's own, with notches narrower than twice this (mm) filled in.
    Close(f64),
    /// The rectangle round it, one side along the column's `across`.
    Box,
}

impl Default for Outline {
    fn default() -> Outline {
        Outline::Close(1.0)
    }
}

/// Where a Column ends, along its direction.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum End {
    /// This far past the node's own lowest or highest point.
    Bottom(Num),
    Top(Num),
    /// This far past another node's, which is only measured.
    BottomOf(Box<Node>, Num),
    TopOf(Box<Node>, Num),
    /// This far from the origin.
    At(Num),
    /// Past everything.
    Past,
}

impl End {
    pub(super) fn node(&self) -> Option<&Node> {
        match self {
            End::BottomOf(node, _) | End::TopOf(node, _) => Some(node),
            _ => None,
        }
    }
}

impl<S: Clone> Build<'_, S> {
    /// `inner`'s tree, put where a Place puts it.
    pub(super) fn placed(&self, outer: &Node, inner: Tree<S>, on: &On, at: &Num3, z: &Num3, x: &Option<Num3>) -> Result<Tree<S>, String> {
        let v = &self.values;
        let frame = || -> Result<Isometry, String> {
            let x = x.as_ref().map(|x| point(x, v, "x")).transpose()?;
            Isometry::frame(point(at, v, "at")?, point(z, v, "z")?, x).ok_or_else(|| "z has no direction".into())
        };
        let here = |e: String| format!("{}: {e}", outer.label());
        let frame = frame().map_err(here)?;
        match on {
            On::World => Ok(Tree::Moved { node: Box::new(inner), by: frame }),
            On::Part(name) => {
                let body = self.body(name).map_err(here)?;
                let part = body.part.as_ref().ok_or_else(|| here(format!("\"{name}\" isn't a library part, so it has no coordinates of its own")))?;
                let on = |p: &fission_parts::Placement| Tree::Moved { node: Box::new(inner.clone()), by: frame.then(&Isometry { turn: p.turn, shift: p.by }) };
                match &part.places[..] {
                    [one] => Ok(on(one)),
                    many => Ok(Tree::Combine { op: fission_kernel::BooleanOp::Union, nodes: many.iter().map(|p| (on(p), 0.0)).collect() }),
                }
            }
            On::Box { of, side } => {
                let of = self.measured(outer, "on", of)?;
                Ok(Tree::Beside { node: Box::new(inner), of: Box::new(of), side: point(side, v, "side").map_err(here)?, frame })
            }
        }
    }

    /// `inner`'s section on the plane a Section names.
    pub(super) fn section(&self, outer: &Node, inner: Tree<S>, on: &On, at: &Num3, z: &Num3, along: &Num3) -> Result<Tree<S>, String> {
        let here = |e: String| format!("{}: {e}", outer.label());
        let along = point(along, &self.values, "along").map_err(here)?;
        let made = |frame: Isometry, on| Ok(Tree::Section { node: Box::new(inner.clone()), on, frame, along });
        match self.placed(outer, inner.clone(), on, at, z, &None)? {
            Tree::Moved { by, .. } => made(by, None),
            Tree::Beside { of, side, frame, .. } => made(frame, Some(Box::new((*of, side)))),
            _ => Err(here("a part placed in several copies has no one plane to go by".into())),
        }
    }

    /// The tree of something that is only measured.
    fn measured(&self, outer: &Node, place: &str, inner: &Node) -> Result<Tree<S>, String> {
        self.within(outer, place, inner, Role::Measured)?.ok_or_else(|| format!("{} > {place}: there is nothing in it", outer.label()))
    }

    fn end(&self, outer: &Node, place: &str, end: &End) -> Result<fission_kernel::End<S>, String> {
        use fission_kernel::End as Built;
        let mm = |by: &Num| by.length(&self.values, place).map_err(|e| format!("{}: {e}", outer.label()));
        Ok(match end {
            End::Bottom(by) => Built::Bottom(mm(by)?),
            End::Top(by) => Built::Top(mm(by)?),
            End::BottomOf(node, by) => Built::BottomOf(self.measured(outer, place, node)?, mm(by)?),
            End::TopOf(node, by) => Built::TopOf(self.measured(outer, place, node)?, mm(by)?),
            End::At(at) => Built::At(mm(at)?),
            End::Past => Built::Past,
        })
    }

    pub(super) fn column(&self, node: &Node) -> Result<Tree<S>, String> {
        let Node::Column { node: inner, along, across, from, to, through, grow, outline, round, .. } = node else { unreachable!("only asked of a Column") };
        let v = &self.values;
        let here = |e: String| format!("{}: {e}", node.label());
        let round = round.length(v, "round").map_err(here)?;
        if round < 0.0 {
            return Err(here(format!("round can't be negative ({round})")));
        }
        Ok(Tree::Column(Box::new(fission_kernel::Column {
            node: self.measured(node, "node", inner)?,
            along: point(along, v, "along").map_err(here)?,
            across: across.as_ref().map(|x| point(x, v, "across")).transpose().map_err(here)?,
            from: self.end(node, "from", from)?,
            to: self.end(node, "to", to)?,
            through: through.as_ref().map(|t| self.end(node, "through", t)).transpose()?,
            grow: grow.length(v, "grow").map_err(here)?,
            outline: match *outline {
                Outline::Close(mm) => fission_kernel::Outline::Close(mm),
                Outline::Box => fission_kernel::Outline::Box,
            },
            round,
        })))
    }
}
