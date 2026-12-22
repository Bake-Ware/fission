//! The scene: one boolean tree over the timeline's B-rep bodies and field
//! shapes, exported as one watertight mesh.
//!
//! A B-rep body keeps its own history in the timeline and is named here by
//! its body name or the name of the feature that made it. A field node is a
//! shape plus the radius it blends into its neighbours with. A group joins,
//! cuts or intersects its nodes, its seams rounded by the larger of its own
//! blend and each node's. Any node can be moved, patterned, shelled, or
//! grown by a clearance. Sharp seams with a B-rep body on either side are
//! cut on meshes after the field is meshed, so B-rep holes stay exact
//! (see [`fission_kernel::Kernel::mesh_scene`]).
//!
//! Every number can be an expression over the user parameters, in quotes.
//!
//! ```ron
//! scene: Some((
//!     cell: 0.5,
//!     root: Cut(
//!         from: Union(blend: 3.0, nodes: [
//!             Shell(thickness: 2.0, node: Field(shape: Capsule(a: (0, 0, 0), b: (0, 0, 120), radius: "wrist / 2 + 4"))),
//!             Body("Standoffs"),
//!         ]),
//!         tools: [Body("Bores")],
//!     ),
//! )),
//! ```

use std::cell::OnceCell;

use fission_kernel::{BooleanOp, Isometry, Tree};
use serde::{Deserialize, Serialize};

use crate::expr::Quantity;
use crate::num::{point, Num, Num3, Values};
use crate::{Body, Document, SketchOutput};

mod shapes;
pub use shapes::{Profile, Shape};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    /// Mesh cell size for field parts, in mm (0: their longest side over 256).
    #[serde(default)]
    pub cell: Num,
    pub root: Node,
}

/// A node of the scene's tree.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Node {
    /// A body the timeline built: by its body name, or the name of the
    /// feature that created it.
    Body(String),
    /// A field shape, and the radius it blends into the nodes before it with.
    Field {
        shape: Shape,
        #[serde(default)]
        blend: Num,
    },
    Union {
        nodes: Vec<Node>,
        #[serde(default)]
        blend: Num,
    },
    /// `from`, with each of `tools` taken away.
    Cut {
        from: Box<Node>,
        tools: Vec<Node>,
        #[serde(default)]
        blend: Num,
    },
    Intersect {
        nodes: Vec<Node>,
        #[serde(default)]
        blend: Num,
    },
    /// Hollowed inward to a closed wall `thickness` thick (cut it open with
    /// an Intersect or a Cut).
    Shell { node: Box<Node>, thickness: Num },
    /// Turned `degrees` about the line through `about` along `axis`, then
    /// shifted `by`.
    Move {
        node: Box<Node>,
        #[serde(default)]
        by: Num3,
        #[serde(default = "z_axis")]
        axis: Num3,
        #[serde(default)]
        degrees: Num,
        #[serde(default)]
        about: Num3,
    },
    /// Copies of a node joined, their seams rounded by `blend`.
    Pattern {
        node: Box<Node>,
        copies: Copies,
        #[serde(default)]
        blend: Num,
    },
    /// Everything within `by` of a node (or, when negative, what is that
    /// deep in it). The node may be a body, or a Union of several: they are
    /// only measured, so they stay bodies beside the scene.
    Grow {
        node: Box<Node>,
        by: Num,
        #[serde(default)]
        blend: Num,
    },
    /// Grown by `by` where it touches `near`, less and less further from it,
    /// and not at all `reach` away.
    Swell {
        node: Box<Node>,
        near: Near,
        by: Num,
        reach: Num,
        #[serde(default)]
        blend: Num,
    },
}

fn z_axis() -> Num3 {
    [Num::ZERO, Num::ZERO, Num::Value(1.0)]
}

/// Where a Pattern's copies go. The node itself is the first.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Copies {
    /// `count` in a row, each `step` on from the last.
    Linear { count: Num, step: Num3 },
    /// `count` spread round an axis: evenly all the way round, or from the
    /// first to the last over `degrees`.
    Circular {
        count: Num,
        #[serde(default = "z_axis")]
        axis: Num3,
        #[serde(default)]
        about: Num3,
        #[serde(default = "full_turn")]
        degrees: Num,
    },
    /// The node and its reflection in the plane through `origin`.
    Mirror {
        #[serde(default)]
        origin: Num3,
        normal: Num3,
    },
}

fn full_turn() -> Num {
    Num::Value(360.0)
}

/// What a Swell keeps its distance by. It is only measured.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Near {
    Body(String),
    /// The face of a body that points along `normal` (within 10 degrees): of
    /// several, the one centered nearest `at`, or without that the furthest
    /// out. Looked for afresh each time, so it follows the timeline.
    Face {
        body: String,
        normal: Num3,
        #[serde(default)]
        at: Option<Num3>,
    },
    Node(Box<Node>),
}

impl Node {
    /// The radius this node asks to meet its neighbours with.
    fn own_blend(&self, v: &Values) -> Result<f64, String> {
        match self {
            Node::Field { blend, .. } | Node::Grow { blend, .. } | Node::Swell { blend, .. } => blend_radius(blend, v),
            Node::Move { node, .. } | Node::Pattern { node, .. } => node.own_blend(v),
            _ => Ok(0.0),
        }
    }

    /// What messages call this node.
    fn label(&self) -> String {
        match self {
            Node::Body(name) => format!("Body \"{name}\""),
            Node::Field { shape, .. } => format!("Field {}", shape.label()),
            Node::Union { .. } => "Union".into(),
            Node::Cut { .. } => "Cut".into(),
            Node::Intersect { .. } => "Intersect".into(),
            Node::Shell { .. } => "Shell".into(),
            Node::Move { .. } => "Move".into(),
            Node::Pattern { .. } => "Pattern".into(),
            Node::Grow { .. } => "Grow".into(),
            Node::Swell { .. } => "Swell".into(),
        }
    }

    /// Every body that is part of this node: joined into it or cut from it.
    /// One that is only measured (grown, or swollen near) isn't.
    pub fn bodies(&self) -> Vec<&str> {
        self.names(false)
    }

    /// Every body this node looks at, measured ones too.
    pub fn all_bodies(&self) -> Vec<&str> {
        self.names(true)
    }

    fn names(&self, measured: bool) -> Vec<&str> {
        let mut out = Vec::new();
        self.visit(false, &mut |name, only_measured| {
            if measured || !only_measured {
                out.push(name);
            }
        });
        out
    }

    /// Every body named, and whether it is only measured there.
    fn visit<'a>(&'a self, measured: bool, f: &mut impl FnMut(&'a str, bool)) {
        match self {
            Node::Body(name) => f(name, measured),
            Node::Field { .. } => {}
            Node::Union { nodes, .. } | Node::Intersect { nodes, .. } => nodes.iter().for_each(|n| n.visit(measured, f)),
            Node::Cut { from, tools, .. } => {
                from.visit(measured, f);
                tools.iter().for_each(|n| n.visit(measured, f));
            }
            Node::Shell { node, .. } | Node::Move { node, .. } | Node::Pattern { node, .. } => node.visit(measured, f),
            Node::Grow { node, .. } => node.visit(true, f),
            Node::Swell { node, near, .. } => {
                node.visit(measured, f);
                match near {
                    Near::Body(name) | Near::Face { body: name, .. } => f(name, true),
                    Near::Node(node) => node.visit(true, f),
                }
            }
        }
    }
}

impl Document {
    /// The index into `bodies` of the body `name` names: its body name, else
    /// the name of the feature that created it.
    pub fn find_body<S>(&self, bodies: &[Body<S>], name: &str) -> Option<usize> {
        self.find_named(bodies.iter().map(|b| (b.name.as_str(), b.created_by)), name)
    }

    /// [`Document::find_body`] over (body name, creating feature) pairs.
    pub fn find_named<'a>(&self, bodies: impl Iterator<Item = (&'a str, usize)> + Clone, name: &str) -> Option<usize> {
        bodies
            .clone()
            .position(|(n, _)| n == name)
            .or_else(|| bodies.clone().position(|(_, by)| self.features.get(by).is_some_and(|f| f.name == name)))
    }

    /// The scene's mesh cell size for field parts, in mm (0: from their
    /// size). None without a scene.
    pub fn scene_cell(&self) -> Option<Result<f64, String>> {
        let cell = self.scene.as_ref()?.cell.length(&self.scene_values(), "cell");
        Some(cell.and_then(|c| if c >= 0.0 { Ok(c) } else { Err(format!("cell can't be {c}")) }).map_err(|e| format!("scene: {e}")))
    }

    fn scene_values(&self) -> Values {
        Values(self.parameter_values())
    }

    /// The scene's tree over regenerated `bodies`, for
    /// [`fission_kernel::Kernel::mesh_scene`], with every expression
    /// worked out. None without a scene. An error says where in the tree
    /// it is: `scene: Cut > from: Union > node 2: Field Sphere: radius ...`.
    pub fn scene_tree<S: Clone>(&self, bodies: &[Body<S>]) -> Option<Result<Tree<S>, String>> {
        let build = Build { doc: self, bodies, values: self.scene_values(), sketches: OnceCell::new() };
        Some(build.tree(&self.scene.as_ref()?.root).map_err(|e| format!("scene: {e}")))
    }
}

fn blend_radius(blend: &Num, v: &Values) -> Result<f64, String> {
    let r = blend.length(v, "blend")?;
    if r >= 0.0 { Ok(r) } else { Err(format!("a blend radius can't be negative ({r})")) }
}

/// A scene being turned into the kernel's tree.
struct Build<'a, S> {
    doc: &'a Document,
    bodies: &'a [Body<S>],
    values: Values,
    /// The timeline's sketches, solved if a node asks for one.
    sketches: OnceCell<Vec<Option<SketchOutput>>>,
}

/// The most copies a pattern makes: past this, a mistyped count.
const MOST_COPIES: f64 = 1000.0;

impl<S: Clone> Build<'_, S> {
    /// `node`'s tree. An error starts with the node's name, or the way down
    /// to the node at fault.
    fn tree(&self, node: &Node) -> Result<Tree<S>, String> {
        let v = &self.values;
        let here = |e: String| format!("{}: {e}", node.label());
        match node {
            Node::Body(name) => self.body(name).map(Tree::Solid),
            Node::Field { shape, .. } => shape.resolve(v, &|name| self.sketch(name)).map(Tree::Shape).map_err(here),
            Node::Union { nodes, blend } => self.group(node, BooleanOp::Union, numbered("node", nodes), blend),
            Node::Intersect { nodes, blend } => self.group(node, BooleanOp::Intersect, numbered("node", nodes), blend),
            Node::Cut { from, tools, blend } => {
                let nodes = std::iter::once(("from".to_string(), &**from)).chain(numbered("tool", tools)).collect();
                self.group(node, BooleanOp::Subtract, nodes, blend)
            }
            Node::Shell { node: inner, thickness } => {
                let thickness = thickness.length(v, "thickness").map_err(here)?;
                if !(thickness > 0.0) {
                    return Err(here(format!("thickness must be more than zero, not {thickness}")));
                }
                Ok(Tree::Shell { node: Box::new(self.within(node, "node", inner)?), thickness })
            }
            Node::Move { node: inner, by, axis, degrees, about } => {
                let by = self.placement(by, axis, degrees, about).map_err(here)?;
                Ok(Tree::Moved { node: Box::new(self.within(node, "node", inner)?), by })
            }
            Node::Pattern { node: inner, copies, blend } => {
                let blend = blend_radius(blend, v).map_err(here)?;
                let places = self.places(copies).map_err(here)?;
                let one = self.within(node, "node", inner)?;
                let copy = |by: &Isometry| (if *by == Isometry::NONE { one.clone() } else { Tree::Moved { node: Box::new(one.clone()), by: *by } }, blend);
                Ok(Tree::Combine { op: BooleanOp::Union, nodes: places.iter().map(copy).collect() })
            }
            Node::Grow { node: inner, by, .. } => {
                let by = by.length(v, "by").map_err(here)?;
                Ok(Tree::Grow { node: Box::new(self.within(node, "node", inner)?), by })
            }
            Node::Swell { node: inner, near, by, reach, .. } => {
                let (by, reach) = (by.length(v, "by").map_err(here)?, reach.length(v, "reach").map_err(here)?);
                if !(reach > 0.0) {
                    return Err(here(format!("reach must be more than zero, not {reach}")));
                }
                let near = match near {
                    Near::Body(name) => fission_kernel::Near::Node(Tree::Solid(self.body(name).map_err(|e| here(format!("near: {e}")))?)),
                    Near::Node(near) => fission_kernel::Near::Node(self.within(node, "near", near)?),
                    Near::Face { body, normal, at } => {
                        let face = || -> Result<_, String> {
                            let at = at.as_ref().map(|at| point(at, v, "at")).transpose()?;
                            Ok(fission_kernel::Near::Face { solid: self.body(body)?, normal: point(normal, v, "normal")?, at })
                        };
                        face().map_err(|e| here(format!("near: {e}")))?
                    }
                };
                Ok(Tree::Swell { node: Box::new(self.within(node, "node", inner)?), near: Box::new(near), by, reach })
            }
        }
    }

    fn placement(&self, by: &Num3, axis: &Num3, degrees: &Num, about: &Num3) -> Result<Isometry, String> {
        let v = &self.values;
        let turn = Isometry::rotation(point(about, v, "about")?, point(axis, v, "axis")?, degrees.get(v, "degrees", Quantity::Angle)?);
        Ok(turn.ok_or("axis has no direction")?.then(&Isometry::shift(point(by, v, "by")?)))
    }

    /// Where a pattern's copies go, the first being where the node is.
    fn places(&self, copies: &Copies) -> Result<Vec<Isometry>, String> {
        let v = &self.values;
        let whole = |count: &Num| match count.get(v, "count", Quantity::Count)? {
            n if (1.0..=MOST_COPIES).contains(&n) && n.fract() == 0.0 => Ok(n as usize),
            n => Err(format!("count must be a whole number from 1 to {MOST_COPIES}, not {n}")),
        };
        match copies {
            Copies::Linear { count, step } => {
                let step = point(step, v, "step")?;
                Ok((0..whole(count)?).map(|i| Isometry::shift(step.map(|s| s * i as f64))).collect())
            }
            Copies::Circular { count, axis, about, degrees } => {
                let (count, axis, about) = (whole(count)?, point(axis, v, "axis")?, point(about, v, "about")?);
                let degrees = degrees.get(v, "degrees", Quantity::Angle)?;
                // All the way round, the last copy would land on the first.
                let gaps = if degrees.abs() >= 360.0 - 1e-9 { count } else { (count - 1).max(1) };
                (0..count)
                    .map(|i| if i == 0 { Ok(Isometry::NONE) } else { Isometry::rotation(about, axis, degrees * i as f64 / gaps as f64).ok_or_else(|| "axis has no direction".to_string()) })
                    .collect()
            }
            Copies::Mirror { origin, normal } => {
                let across = Isometry::mirror(point(origin, v, "origin")?, point(normal, v, "normal")?).ok_or("normal has no direction")?;
                Ok(vec![Isometry::NONE, across])
            }
        }
    }

    /// A timeline sketch, by its feature's name.
    fn sketch(&self, name: &str) -> Result<SketchOutput, String> {
        let sketches = self.sketches.get_or_init(|| self.doc.sketch_outputs());
        let named = self.doc.features.iter().zip(sketches).filter_map(|(f, s)| Some((f.name.as_str(), s.as_ref()?)));
        named.clone().find(|(n, _)| *n == name).map(|(_, s)| s.clone()).ok_or_else(|| {
            let names: Vec<&str> = named.map(|(n, _)| n).collect();
            format!("the timeline has no sketch \"{name}\" (sketches: {})", names.join(", "))
        })
    }

    fn body(&self, name: &str) -> Result<S, String> {
        match self.doc.find_body(self.bodies, name) {
            Some(i) => Ok(self.bodies[i].solid.clone()),
            None => {
                let names: Vec<&str> = self.bodies.iter().map(|b| b.name.as_str()).collect();
                Err(format!("it names a body \"{name}\" the timeline doesn't make (bodies: {})", names.join(", ")))
            }
        }
    }

    /// The tree of `inner`, which `outer` holds as `place`.
    fn within(&self, outer: &Node, place: &str, inner: &Node) -> Result<Tree<S>, String> {
        self.tree(inner).map_err(|e| format!("{} > {place}: {e}", outer.label()))
    }

    fn group(&self, outer: &Node, op: BooleanOp, nodes: Vec<(String, &Node)>, blend: &Num) -> Result<Tree<S>, String> {
        let here = |e: String| format!("{}: {e}", outer.label());
        if nodes.is_empty() {
            return Err(here("there is nothing in it".into()));
        }
        let blend = blend_radius(blend, &self.values).map_err(here)?;
        let build = |(place, n): (String, &Node)| {
            let own = n.own_blend(&self.values).map_err(|e| format!("{} > {place}: {}: {e}", outer.label(), n.label()))?;
            Ok((self.within(outer, &place, n)?, blend.max(own)))
        };
        Ok(Tree::Combine { op, nodes: nodes.into_iter().map(build).collect::<Result<_, String>>()? })
    }
}

/// Nodes with what to call each in a message: `node 1`, `node 2`...
fn numbered<'a>(what: &str, nodes: &'a [Node]) -> Vec<(String, &'a Node)> {
    nodes.iter().enumerate().map(|(i, n)| (format!("{what} {}", i + 1), n)).collect()
}
