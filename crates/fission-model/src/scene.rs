//! The scene: one boolean tree over the timeline's B-rep bodies and field
//! shapes, exported as one watertight mesh.
//!
//! A B-rep body keeps its own history in the timeline and is named here by
//! its body name or the name of the feature that made it. A field node is a
//! shape plus the radius it blends into its neighbours with. A group joins,
//! cuts or intersects its nodes, its seams rounded by the larger of its own
//! blend and each node's. Sharp seams with a B-rep body on either side are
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

use fission_kernel::{BooleanOp, Tree};
use serde::{Deserialize, Serialize};

use crate::num::{point, Num, Num3, Values};
use crate::{Body, Document};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    /// Mesh cell size for field parts, in mm (0: their longest side over 256).
    #[serde(default)]
    pub cell: Num,
    pub root: Node,
}

/// A field shape, placed in world coordinates (mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Sphere { center: Num3, radius: Num },
    /// A rod from `a` to `b` with round ends, `radius` thick at `a` and
    /// `end_radius` at `b` (0 or not given: the same): a tapered capsule.
    Capsule {
        a: Num3,
        b: Num3,
        radius: Num,
        #[serde(default)]
        end_radius: Num,
    },
    /// An axis-aligned box, its edges and corners rounded by `round`.
    Box {
        center: Num3,
        size: Num3,
        #[serde(default)]
        round: Num,
    },
}

impl Shape {
    fn label(&self) -> &'static str {
        match self {
            Shape::Sphere { .. } => "Sphere",
            Shape::Capsule { .. } => "Capsule",
            Shape::Box { .. } => "Box",
        }
    }

    fn resolve(&self, v: &Values) -> Result<fission_kernel::Shape, String> {
        use fission_kernel::Shape as Built;
        let built = match self {
            Shape::Sphere { center, radius } => Built::Sphere { center: point(center, v, "center")?, radius: radius.length(v, "radius")? },
            Shape::Capsule { a, b, radius, end_radius } => Built::Capsule {
                a: point(a, v, "a")?,
                b: point(b, v, "b")?,
                radius: radius.length(v, "radius")?,
                end_radius: end_radius.length(v, "end_radius")?,
            },
            Shape::Box { center, size, round } => {
                Built::Box { center: point(center, v, "center")?, size: point(size, v, "size")?, round: round.length(v, "round")? }
            }
        };
        built.check()?;
        Ok(built)
    }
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
}

impl Node {
    /// The radius this node asks to meet its neighbours with.
    fn own_blend(&self, v: &Values) -> Result<f64, String> {
        match self {
            Node::Field { blend, .. } => blend_radius(blend, v),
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
        }
    }

    /// Every body this node names.
    pub fn bodies(&self) -> Vec<&str> {
        let mut out = Vec::new();
        self.visit(&mut |n| {
            if let Node::Body(name) = n {
                out.push(name.as_str());
            }
        });
        out
    }

    fn visit<'a>(&'a self, f: &mut impl FnMut(&'a Node)) {
        f(self);
        match self {
            Node::Body(_) | Node::Field { .. } => {}
            Node::Union { nodes, .. } | Node::Intersect { nodes, .. } => nodes.iter().for_each(|n| n.visit(f)),
            Node::Cut { from, tools, .. } => {
                from.visit(f);
                tools.iter().for_each(|n| n.visit(f));
            }
            Node::Shell { node, .. } => node.visit(f),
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
        let build = Build { doc: self, bodies, values: self.scene_values() };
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
}

impl<S: Clone> Build<'_, S> {
    /// `node`'s tree. An error starts with the node's name, or the way down
    /// to the node at fault.
    fn tree(&self, node: &Node) -> Result<Tree<S>, String> {
        let v = &self.values;
        let here = |e: String| format!("{}: {e}", node.label());
        match node {
            Node::Body(name) => self.body(name).map(Tree::Solid),
            Node::Field { shape, .. } => shape.resolve(v).map(Tree::Shape).map_err(here),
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
        }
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
