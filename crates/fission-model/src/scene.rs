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
//! (see [`fission_kernel::Kernel::mesh_scene`]). A library part it names is
//! left out unless it is a cut's tool or only measured: parts are for
//! reference, not printed.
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

use std::cell::{OnceCell, RefCell};

use fission_kernel::{BooleanOp, Isometry, Tree};
use serde::{Deserialize, Serialize};

use crate::expr::Quantity;
use crate::num::{point, Num, Num3, Values};
use crate::{Body, Document, SketchOutput};

mod frame;
mod shapes;
pub use frame::{End, On, Outline};
pub use shapes::{Profile, Shape};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    /// Mesh cell size for field parts, in mm (0: their longest side over 256).
    #[serde(default)]
    pub cell: Num,
    /// Nodes with names, to be used in more than one place (`Use("Skin")`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub define: Vec<Named>,
    /// What is printed, when that is one piece.
    #[serde(default = "nothing", skip_serializing_if = "is_nothing")]
    pub root: Node,
    /// What is printed, when that is several, each a file or an object of
    /// its own: a case's base and its lid. Instead of `root`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pieces: Vec<Piece>,
    /// Appearance, like a feature's: an sRGB color and a material. A piece's
    /// own come first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<crate::Material>,
}

impl Default for Scene {
    fn default() -> Scene {
        Scene { cell: Num::ZERO, define: vec![], root: nothing(), pieces: vec![], color: None, material: None }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Named {
    pub name: String,
    pub node: Node,
}

/// One of several things a scene prints.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Piece {
    pub name: String,
    pub node: Node,
    /// Which of its sides is up when it is printed (not given: as it lies).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub up: Option<Num3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<crate::Material>,
}

fn nothing() -> Node {
    Node::Union { nodes: vec![], blend: Num::ZERO }
}

fn is_nothing(node: &Node) -> bool {
    matches!(node, Node::Union { nodes, .. } if nodes.is_empty())
}

/// What a scene without pieces of its own calls the one it is.
pub const WHOLE: &str = "Scene";

impl Scene {
    /// Every body that is part of what is printed: joined into it or cut
    /// from it. One that is only measured (grown, or swollen near) isn't.
    pub fn bodies(&self) -> Vec<&str> {
        self.names(false)
    }

    /// Every body the scene looks at, measured ones too.
    pub fn all_bodies(&self) -> Vec<&str> {
        self.names(true)
    }

    fn names(&self, measured: bool) -> Vec<&str> {
        let mut out: Vec<&str> = Vec::new();
        for node in std::iter::once(&self.root).chain(self.pieces.iter().map(|p| &p.node)) {
            node.visit(&self.define, self.define.len(), false, &mut |name, only_measured| {
                if (measured || !only_measured) && !out.contains(&name) {
                    out.push(name);
                }
            });
        }
        out
    }

    /// Its pieces' names, in order.
    pub fn piece_names(&self) -> Vec<&str> {
        if self.pieces.is_empty() { vec![WHOLE] } else { self.pieces.iter().map(|p| p.name.as_str()).collect() }
    }

    /// The color and material piece `i` is shown in.
    pub fn look(&self, i: usize) -> (Option<[f32; 3]>, Option<crate::Material>) {
        let piece = self.pieces.get(i);
        (piece.and_then(|p| p.color).or(self.color), piece.and_then(|p| p.material.clone()).or(self.material.clone()))
    }
}

/// A piece ready to be meshed.
pub struct PieceTree<S> {
    pub name: String,
    pub tree: Tree<S>,
    /// Which way is up when it is printed.
    pub up: Option<[f64; 3]>,
    /// The rounded seams in it, and where in the scene's tree each is.
    pub blends: Vec<Blend>,
}

/// A rounded seam of a scene: what is done there, the ball's radius, and the
/// way down to its node.
#[derive(Clone, Debug, PartialEq)]
pub struct Blend {
    pub op: BooleanOp,
    pub radius: f64,
    pub node: String,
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
    /// What of a node lies on a plane, carried straight along `along` both
    /// ways without end: a wall that is as wide all the way as it is there.
    /// The plane goes through `at`, square to `z`, counted as in a Place (on
    /// the world or a Box). To cut or intersect with.
    Section {
        node: Box<Node>,
        #[serde(default)]
        on: On,
        at: Num3,
        z: Num3,
        along: Num3,
    },
    /// A node as the one solid it looks like from outside, whatever it is
    /// made of: its surface is meshed, with cells of this size, and how deep
    /// a point is in it is measured from that. For hollowing or shrinking
    /// joined pieces: on its own, a join is no deeper than the deepest piece
    /// at each point, which leaves walls where pieces meet.
    Measured {
        node: Box<Node>,
        cell: Num,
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
    /// One of the scene's `define`d nodes, by its name.
    Use(String),
    /// A shape cut (or joined) exactly, as a B-rep body is, instead of as a
    /// field: a Box, an Extrude or a Revolve with nothing rounded by its own
    /// `round` (its profile may have round corners).
    Exact(Shape),
    /// A node drawn at the origin, put somewhere: its z axis along `z`, its
    /// x axis as near `x` as that allows (not given: level), its origin at
    /// `at`, all counted from what it is `on`.
    Place {
        node: Box<Node>,
        #[serde(default)]
        on: On,
        #[serde(default)]
        at: Num3,
        #[serde(default = "z_axis")]
        z: Num3,
        #[serde(default)]
        x: Option<Num3>,
    },
    /// The outline a node has when seen along `along`, as a solid with
    /// straight sides from one end to the other: room for something that is
    /// put in from that side. The node is only measured, as Grow's is.
    Column {
        node: Box<Node>,
        #[serde(default = "z_axis")]
        along: Num3,
        /// Which way a Box outline lies.
        #[serde(default)]
        across: Option<Num3>,
        #[serde(default = "own_bottom")]
        from: End,
        #[serde(default = "own_top")]
        to: End,
        /// Longer, where it doesn't, to reach here too.
        #[serde(default)]
        through: Option<End>,
        /// Wider than the outline by this all round.
        #[serde(default)]
        grow: Num,
        #[serde(default)]
        outline: Outline,
        /// The radius of its upright corners. It gets wider for them where
        /// they would cut into the node (and `grow` round it).
        #[serde(default)]
        round: Num,
        #[serde(default)]
        blend: Num,
    },
}

fn own_bottom() -> End {
    End::Bottom(Num::ZERO)
}

fn own_top() -> End {
    End::Top(Num::ZERO)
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
            Node::Field { blend, .. } | Node::Column { blend, .. } | Node::Grow { blend, .. } | Node::Swell { blend, .. } => blend_radius(blend, v),
            Node::Move { node, .. } | Node::Pattern { node, .. } | Node::Place { node, .. } => node.own_blend(v),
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
            Node::Measured { .. } => "Measured".into(),
            Node::Grow { .. } => "Grow".into(),
            Node::Swell { .. } => "Swell".into(),
            Node::Use(name) => format!("Use \"{name}\""),
            Node::Exact(shape) => format!("Exact {}", shape.label()),
            Node::Place { .. } => "Place".into(),
            Node::Section { .. } => "Section".into(),
            Node::Column { .. } => "Column".into(),
        }
    }

    /// Every body named, and whether it is only measured there. `deep`:
    /// how many more `defined` nodes to look into (more than there are would
    /// be going round in circles).
    fn visit<'a>(&'a self, defined: &'a [Named], deep: usize, measured: bool, f: &mut dyn FnMut(&'a str, bool)) {
        match self {
            Node::Use(name) => {
                if let Some(d) = defined.iter().find(|d| d.name == *name).filter(|_| deep > 0) {
                    d.node.visit(defined, deep - 1, measured, f);
                }
            }
            Node::Exact(_) => {}
            Node::Place { node, on, .. } | Node::Section { node, on, .. } => {
                node.visit(defined, deep, measured, f);
                match on {
                    On::World => {}
                    On::Part(name) => f(name, true),
                    On::Box { of, .. } => of.visit(defined, deep, true, f),
                }
            }
            Node::Column { node, from, to, through, .. } => {
                node.visit(defined, deep, true, f);
                for end in [Some(from), Some(to), through.as_ref()].into_iter().flatten().filter_map(End::node) {
                    end.visit(defined, deep, true, f);
                }
            }
            Node::Body(name) => f(name, measured),
            Node::Field { .. } => {}
            Node::Union { nodes, .. } | Node::Intersect { nodes, .. } => nodes.iter().for_each(|n| n.visit(defined, deep, measured, f)),
            Node::Cut { from, tools, .. } => {
                from.visit(defined, deep, measured, f);
                tools.iter().for_each(|n| n.visit(defined, deep, measured, f));
            }
            Node::Shell { node, .. } | Node::Measured { node, .. } | Node::Move { node, .. } | Node::Pattern { node, .. } => node.visit(defined, deep, measured, f),
            Node::Grow { node, .. } => node.visit(defined, deep, true, f),
            Node::Swell { node, near, .. } => {
                node.visit(defined, deep, measured, f);
                match near {
                    Near::Body(name) | Near::Face { body: name, .. } => f(name, true),
                    Near::Node(node) => node.visit(defined, deep, true, f),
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
    ///
    /// Library parts are never printed: wherever one would add to the
    /// result it is left out. It counts where it cuts, and where it is only
    /// measured (grown by a clearance, or swollen near).
    pub fn scene_tree<S: Clone>(&self, bodies: &[Body<S>]) -> Option<Result<Tree<S>, String>> {
        Some(self.scene_pieces(bodies)?.and_then(|mut pieces| match pieces.len() {
            1 => Ok(pieces.remove(0).tree),
            n => Err(format!("scene: it is {n} pieces, not one")),
        }))
    }

    /// [`Document::scene_tree`] for each piece the scene prints, in order.
    pub fn scene_pieces<S: Clone>(&self, bodies: &[Body<S>]) -> Option<Result<Vec<PieceTree<S>>, String>> {
        let scene = self.scene.as_ref()?;
        let build = Build { doc: self, bodies, values: self.scene_values(), sketches: OnceCell::new(), inside: Default::default(), used: Default::default(), path: Default::default(), blends: Default::default() };
        let one = |name: &str, node: &Node, up: &Option<Num3>| -> Result<PieceTree<S>, String> {
            // What a defined node has in it counts wherever it is used.
            build.blends.borrow_mut().retain(|b| b.node.starts_with("Use "));
            let tree = build.tree(node, Role::Printed)?.ok_or("the scene holds only library parts, which aren't printed")?;
            let up = up.as_ref().map(|up| point(up, &build.values, "up")).transpose()?;
            Ok(PieceTree { name: name.into(), tree, up, blends: build.blends.borrow().clone() })
        };
        let all = || -> Result<Vec<PieceTree<S>>, String> {
            if scene.pieces.is_empty() {
                return Ok(vec![one(WHOLE, &scene.root, &None)?]);
            }
            if !is_nothing(&scene.root) {
                return Err("it has both a root and pieces: make the root one of the pieces".into());
            }
            for (i, p) in scene.pieces.iter().enumerate() {
                if p.name.trim().is_empty() || scene.pieces[..i].iter().any(|q| q.name == p.name) {
                    return Err(format!("piece {} needs a name of its own", i + 1));
                }
            }
            scene.pieces.iter().map(|p| one(&p.name, &p.node, &p.up).map_err(|e| format!("{}: {e}", p.name))).collect()
        };
        Some(all().map_err(|e| format!("scene: {e}")))
    }

    /// The tree of `node` on its own, only to be measured: it may be one of
    /// the scene's own definitions, and library parts count in it.
    pub fn measured_tree<S: Clone>(&self, bodies: &[Body<S>], node: &Node) -> Result<Tree<S>, String> {
        Ok(self.measured_trees(bodies, &[node])?.remove(0))
    }

    /// The same for several, which share what they both use.
    pub fn measured_trees<S: Clone>(&self, bodies: &[Body<S>], nodes: &[&Node]) -> Result<Vec<Tree<S>>, String> {
        let build = Build { doc: self, bodies, values: self.scene_values(), sketches: OnceCell::new(), inside: Default::default(), used: Default::default(), path: Default::default(), blends: Default::default() };
        nodes.iter().map(|node| build.tree(node, Role::Measured)?.ok_or_else(|| "there is nothing in it".into())).collect()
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
    /// The defined nodes being worked out, so one can't go into itself.
    inside: RefCell<Vec<String>>,
    /// Those that have been, by name and role.
    used: RefCell<Vec<(String, Role, Option<Tree<S>>)>>,
    /// The way down to the node being worked out, and the rounded seams so
    /// far.
    path: RefCell<String>,
    blends: RefCell<Vec<Blend>>,
}

/// What the space a node covers is for, which decides whether a library part
/// may be there.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Role {
    /// It ends up in the print.
    Printed,
    /// It is taken away.
    Cut,
    /// It is only measured: the print keeps its distance from it.
    Measured,
}

impl Role {
    /// The role of what is taken away from this.
    fn taken_away(self) -> Role {
        match self {
            Role::Printed => Role::Cut,
            Role::Cut => Role::Printed,
            Role::Measured => Role::Measured,
        }
    }
}

/// The most copies a pattern makes: past this, a mistyped count.
const MOST_COPIES: f64 = 1000.0;

impl<S: Clone> Build<'_, S> {
    /// `node`'s tree. An error starts with the node's name, or the way down
    /// to the node at fault. None for a library part that would be printed.
    fn tree(&self, node: &Node, role: Role) -> Result<Option<Tree<S>>, String> {
        let v = &self.values;
        let here = |e: String| format!("{}: {e}", node.label());
        match node {
            Node::Body(name) => {
                let body = self.body(name)?;
                Ok((role != Role::Printed || body.part.is_none()).then(|| Tree::Solid(body.solid.clone())))
            }
            Node::Use(name) => self.defined(name, role).map_err(|e| format!("{} > {e}", node.label())),
            Node::Exact(shape) => {
                let built = shape.resolve(v, &|name| self.sketch(name)).map_err(here)?;
                use fission_kernel::Shape as Built;
                match built {
                    Built::Box { round: 0.0, .. } | Built::Extrude { round: 0.0, .. } | Built::Revolve { round: 0.0, .. } => Ok(Some(Tree::Exact(built))),
                    _ => Err(here("only a Box, an Extrude or a Revolve can be exact, and not with a `round`".into())),
                }
            }
            Node::Section { node: inner, on, at, z, along } => match self.within(node, "node", inner, role)? {
                Some(tree) => self.section(node, tree, on, at, z, along).map(Some),
                None => Ok(None),
            },
            Node::Place { node: inner, on, at, z, x } => match self.within(node, "node", inner, role)? {
                Some(tree) => self.placed(node, tree, on, at, z, x).map(Some),
                None => Ok(None),
            },
            Node::Column { .. } => self.column(node).map(Some),
            Node::Field { shape, .. } => shape.resolve(v, &|name| self.sketch(name)).map(|s| Some(Tree::Shape(s))).map_err(here),
            Node::Union { nodes, blend } => self.group(node, BooleanOp::Union, numbered("node", nodes, role), blend),
            Node::Intersect { nodes, blend } => self.group(node, BooleanOp::Intersect, numbered("node", nodes, role), blend),
            Node::Cut { from, tools, blend } => {
                let nodes = std::iter::once(("from".to_string(), &**from, role)).chain(numbered("tool", tools, role.taken_away())).collect();
                self.group(node, BooleanOp::Subtract, nodes, blend)
            }
            Node::Shell { node: inner, thickness } => {
                let thickness = thickness.length(v, "thickness").map_err(here)?;
                if !(thickness > 0.0) {
                    return Err(here(format!("thickness must be more than zero, not {thickness}")));
                }
                Ok(self.within(node, "node", inner, role)?.map(|t| Tree::Shell { node: Box::new(t), thickness }))
            }
            Node::Move { node: inner, by, axis, degrees, about } => {
                let by = self.placement(by, axis, degrees, about).map_err(here)?;
                Ok(self.within(node, "node", inner, role)?.map(|t| Tree::Moved { node: Box::new(t), by }))
            }
            Node::Pattern { node: inner, copies, blend } => {
                let blend = blend_radius(blend, v).map_err(here)?;
                let places = self.places(copies).map_err(here)?;
                let Some(one) = self.within(node, "node", inner, role)? else { return Ok(None) };
                let copy = |by: &Isometry| (if *by == Isometry::NONE { one.clone() } else { Tree::Moved { node: Box::new(one.clone()), by: *by } }, blend);
                self.rounds(node, BooleanOp::Union, blend);
                Ok(Some(Tree::Combine { op: BooleanOp::Union, nodes: places.iter().map(copy).collect() }))
            }
            Node::Measured { node: inner, cell } => {
                let cell = cell.length(v, "cell").map_err(|e| format!("{}: {e}", node.label()))?;
                if !(cell >= 0.02) {
                    return Err(format!("{}: its cells need a size, 0.02 mm at least (got {cell})", node.label()));
                }
                Ok(self.within(node, "node", inner, role)?.map(|t| Tree::Measured { node: Box::new(t), cell }))
            }
            Node::Grow { node: inner, by, .. } => {
                let by = by.length(v, "by").map_err(here)?;
                // Not grown, a part would be printed after all.
                let role = if by > 0.0 { Role::Measured } else { role };
                Ok(self.within(node, "node", inner, role)?.map(|t| Tree::Grow { node: Box::new(t), by }))
            }
            Node::Swell { node: inner, near, by, reach, .. } => {
                let (by, reach) = (by.length(v, "by").map_err(here)?, reach.length(v, "reach").map_err(here)?);
                if !(reach > 0.0) {
                    return Err(here(format!("reach must be more than zero, not {reach}")));
                }
                let near = match near {
                    Near::Body(name) => fission_kernel::Near::Node(Tree::Solid(self.body(name).map_err(|e| here(format!("near: {e}")))?.solid.clone())),
                    Near::Node(near) => match self.within(node, "near", near, Role::Measured)? {
                        Some(near) => fission_kernel::Near::Node(near),
                        None => return Err(here("near: there is nothing in it".into())),
                    },
                    Near::Face { body, normal, at } => {
                        let face = || -> Result<_, String> {
                            let at = at.as_ref().map(|at| point(at, v, "at")).transpose()?;
                            Ok(fission_kernel::Near::Face { solid: self.body(body)?.solid.clone(), normal: point(normal, v, "normal")?, at })
                        };
                        face().map_err(|e| here(format!("near: {e}")))?
                    }
                };
                Ok(self.within(node, "node", inner, role)?.map(|t| Tree::Swell { node: Box::new(t), near: Box::new(near), by, reach }))
            }
        }
    }

    /// The bodies `node` is made of.
    fn named_in<'a>(&'a self, node: &'a Node) -> Vec<&'a str> {
        let define = self.doc.scene.as_ref().map_or(&[][..], |s| &s.define[..]);
        let mut out = Vec::new();
        node.visit(define, define.len(), false, &mut |name, measured| {
            if !measured {
                out.push(name);
            }
        });
        out
    }

    /// The tree of the scene's defined node `name`.
    fn defined(&self, name: &str, role: Role) -> Result<Option<Tree<S>>, String> {
        if let Some((_, _, tree)) = self.used.borrow().iter().find(|(n, r, _)| n == name && *r == role) {
            return Ok(tree.clone());
        }
        let define = self.doc.scene.as_ref().map_or(&[][..], |s| &s.define[..]);
        let Some(found) = define.iter().find(|d| d.name == name) else {
            let names: Vec<&str> = define.iter().map(|d| d.name.as_str()).collect();
            return Err(format!("the scene doesn't define \"{name}\" (it defines: {})", names.join(", ")));
        };
        if self.inside.borrow().iter().any(|n| n == name) {
            return Err(format!("\"{name}\" is made from itself"));
        }
        self.inside.borrow_mut().push(name.into());
        let way = self.path.replace(format!("Use \"{name}\" > "));
        let tree = self.tree(&found.node, role);
        self.path.replace(way);
        self.inside.borrow_mut().pop();
        let tree = tree?.map(Tree::shared);
        self.used.borrow_mut().push((name.into(), role, tree.clone()));
        Ok(tree)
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

    fn body(&self, name: &str) -> Result<&Body<S>, String> {
        match self.doc.find_body(self.bodies, name) {
            Some(i) => Ok(&self.bodies[i]),
            None => {
                let names: Vec<&str> = self.bodies.iter().map(|b| b.name.as_str()).collect();
                Err(format!("it names a body \"{name}\" the timeline doesn't make (bodies: {})", names.join(", ")))
            }
        }
    }

    /// The tree of `inner`, which `outer` holds as `place`.
    fn within(&self, outer: &Node, place: &str, inner: &Node, role: Role) -> Result<Option<Tree<S>>, String> {
        let to = format!("{} > {place}: ", outer.label());
        let was = self.path.borrow().len();
        self.path.borrow_mut().push_str(&to);
        let tree = self.tree(inner, role);
        self.path.borrow_mut().truncate(was);
        tree.map_err(|e| format!("{to}{e}"))
    }

    /// Keeps where `node`'s seams of `radius` are, for a message.
    fn rounds(&self, node: &Node, op: BooleanOp, radius: f64) {
        let blend = Blend { op, radius, node: format!("{}{}", self.path.borrow(), node.label()) };
        if radius > 0.0 && !self.blends.borrow().contains(&blend) {
            self.blends.borrow_mut().push(blend);
        }
    }

    fn group(&self, outer: &Node, op: BooleanOp, nodes: Vec<(String, &Node, Role)>, blend: &Num) -> Result<Option<Tree<S>>, String> {
        let here = |e: String| format!("{}: {e}", outer.label());
        if nodes.is_empty() {
            return Err(here("there is nothing in it".into()));
        }
        let blend = blend_radius(blend, &self.values).map_err(here)?;
        let mut kept = Vec::new();
        for (i, (place, n, role)) in nodes.into_iter().enumerate() {
            let own = n.own_blend(&self.values).map_err(|e| format!("{} > {place}: {}: {e}", outer.label(), n.label()))?;
            match self.within(outer, &place, n, role)? {
                Some(tree) => {
                    // A group's first seam is with its second node.
                    if !kept.is_empty() {
                        self.rounds(outer, op, blend.max(own));
                    }
                    kept.push((tree, blend.max(own)));
                }
                // What it is cut from, or shared with, can't be left out.
                None if op == BooleanOp::Intersect || (op == BooleanOp::Subtract && i == 0) => {
                    return Err(here(format!("{place} would print the shape of a library part ({}); parts are only for cutting with, growing by a clearance, or a Union", self.named_in(n).join(", "))));
                }
                None => {}
            }
        }
        Ok((!kept.is_empty()).then_some(Tree::Combine { op, nodes: kept }))
    }
}

/// Nodes with what to call each in a message (`node 1`, `node 2`...) and
/// their role.
fn numbered<'a>(what: &str, nodes: &'a [Node], role: Role) -> Vec<(String, &'a Node, Role)> {
    nodes.iter().enumerate().map(|(i, n)| (format!("{what} {}", i + 1), n, role)).collect()
}
