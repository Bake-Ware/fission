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
//! ```ron
//! scene: Some((
//!     cell: 0.5,
//!     root: Cut(
//!         from: Union(blend: 3.0, nodes: [
//!             Shell(thickness: 2.0, node: Field(shape: Capsule(a: (0, 0, 0), b: (0, 0, 120), radius: 35))),
//!             Body("Standoffs"),
//!         ]),
//!         tools: [Body("Bores")],
//!     ),
//! )),
//! ```

use fission_kernel::{BooleanOp, Shape, Tree};
use serde::{Deserialize, Serialize};

use crate::{Body, Document};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    /// Mesh cell size for field parts, in mm (0: their longest side over 256).
    #[serde(default)]
    pub cell: f64,
    pub root: Node,
    /// Appearance, like a feature's: an sRGB color and a material.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<crate::Material>,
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
        blend: f64,
    },
    Union {
        nodes: Vec<Node>,
        #[serde(default)]
        blend: f64,
    },
    /// `from`, with each of `tools` taken away.
    Cut {
        from: Box<Node>,
        tools: Vec<Node>,
        #[serde(default)]
        blend: f64,
    },
    Intersect {
        nodes: Vec<Node>,
        #[serde(default)]
        blend: f64,
    },
    /// Hollowed inward to a closed wall `thickness` thick (cut it open with
    /// an Intersect or a Cut).
    Shell { node: Box<Node>, thickness: f64 },
}

impl Node {
    /// The radius this node asks to meet its neighbours with.
    fn own_blend(&self) -> f64 {
        match self {
            Node::Field { blend, .. } => *blend,
            _ => 0.0,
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

    /// The scene's tree over regenerated `bodies`, for
    /// [`fission_kernel::Kernel::mesh_scene`]. None without a scene.
    pub fn scene_tree<S: Clone>(&self, bodies: &[Body<S>]) -> Option<Result<Tree<S>, String>> {
        Some(self.tree(&self.scene.as_ref()?.root, bodies))
    }

    fn tree<S: Clone>(&self, node: &Node, bodies: &[Body<S>]) -> Result<Tree<S>, String> {
        let group = |op: BooleanOp, nodes: Vec<&Node>, blend: f64| -> Result<Tree<S>, String> {
            if nodes.is_empty() {
                return Err(format!("an empty {} in the scene", label(op)));
            }
            let nodes = nodes.into_iter().map(|n| Ok((self.tree(n, bodies)?, blend.max(n.own_blend())))).collect::<Result<_, String>>()?;
            Ok(Tree::Combine { op, nodes })
        };
        match node {
            Node::Body(name) => match self.find_body(bodies, name) {
                Some(i) => Ok(Tree::Solid(bodies[i].solid.clone())),
                None => {
                    let names: Vec<&str> = bodies.iter().map(|b| b.name.as_str()).collect();
                    Err(format!("the scene names a body \"{name}\" the timeline doesn't make (bodies: {})", names.join(", ")))
                }
            },
            Node::Field { shape, .. } => {
                shape.check()?;
                Ok(Tree::Shape(shape.clone()))
            }
            Node::Union { nodes, blend } => group(BooleanOp::Union, nodes.iter().collect(), *blend),
            Node::Intersect { nodes, blend } => group(BooleanOp::Intersect, nodes.iter().collect(), *blend),
            Node::Cut { from, tools, blend } => group(BooleanOp::Subtract, std::iter::once(&**from).chain(tools).collect(), *blend),
            Node::Shell { node, thickness } => {
                if !(*thickness > 0.0) {
                    return Err("a scene shell needs a positive thickness".into());
                }
                Ok(Tree::Shell { node: Box::new(self.tree(node, bodies)?), thickness: *thickness })
            }
        }
    }
}

fn label(op: BooleanOp) -> &'static str {
    match op {
        BooleanOp::Union => "Union",
        BooleanOp::Subtract => "Cut",
        BooleanOp::Intersect => "Intersect",
    }
}
