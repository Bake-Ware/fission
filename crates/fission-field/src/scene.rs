//! A scene's boolean tree, meshed as one watertight body.
//!
//! Each part of the tree stays what it is for as long as it can: a field
//! (distance function) or an exact mesh of a B-rep solid. A blended seam
//! needs fields on both sides, so a B-rep part is taken as its field there
//! (its recipe, exactly, while it has one). A sharp boolean between two
//! fields stays a field. A sharp boolean with a B-rep part on either side is
//! done on meshes: the field side is meshed first, then the B-rep part's own
//! tessellation cuts, joins or trims it exactly, so holes keep the B-rep's
//! precision whatever the field's cell size.

use fission_kernel::{BooleanOp, FaceHint, Isometry, Kernel, KernelError, Mesh, Meshing, Near, Result, SceneReport, Tree, Vec3};

use crate::fields::{finer, FieldSolid, Fields};
use crate::hybrid::{Hybrid, Solid};
use crate::mesh::Stopped;
use crate::meshbool::{edge_problems, welded, MeshSolid};
use crate::{Edge, Field};

enum Part {
    Field(FieldSolid),
    /// A closed mesh of a B-rep solid, or of what a sharp boolean made.
    Exact(MeshSolid),
}

struct Scene<'a, K: Kernel> {
    kernel: &'a Hybrid<K>,
    how: Meshing<'a>,
    /// A quick look's cells stay this small, so walls don't tear open.
    widest: f64,
    report: SceneReport,
}

fn failed(reason: String) -> KernelError {
    KernelError::Operation { op: "scene", reason }
}

impl From<Stopped> for KernelError {
    fn from(_: Stopped) -> KernelError {
        KernelError::Stopped
    }
}

const NOTHING: &str = "a join, cut or intersect needs something in it";

/// The face of `mesh` pointing along `normal` (to 10 degrees): the nearest
/// to `at`, else the furthest out.
fn pick_face(mesh: &Mesh, normal: Vec3, at: Option<Vec3>) -> Result<u32> {
    let dot = |a: Vec3, b: Vec3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let len = dot(normal, normal).sqrt();
    if !(len > 1e-12 && len.is_finite()) {
        return Err(failed("the face's normal has no direction".into()));
    }
    let along = |f: &FaceHint| dot(f.normal, normal) / len;
    let cost = |f: &FaceHint| at.map_or(-dot(f.center, normal) / len, |at| fission_kernel::dist(f.center, at));
    let facing = mesh.face_hints.iter().enumerate().filter(|(_, f)| along(f) > 0.985);
    facing.min_by(|(_, a), (_, b)| cost(a).total_cmp(&cost(b))).map(|(i, _)| i as u32).ok_or_else(|| failed(format!("no face of the body points along {normal:?}")))
}

impl Part {
    fn placed(self, by: &Isometry) -> Part {
        match self {
            Part::Field(f) => Part::Field(FieldSolid::new(f.field().placed(by), f.cell())),
            Part::Exact(solid) => Part::Exact(solid.placed(by)),
        }
    }
}

impl<K: Kernel> Hybrid<K> {
    /// `tree` as one field, B-rep bodies and all: each body's recipe, or
    /// failing that its measure.
    pub(crate) fn node_field(&self, tree: &Tree<Solid<K::Solid>>) -> Result<Field> {
        Ok(match tree {
            Tree::Solid(body) => self.as_field(body, "scene")?.field().clone(),
            Tree::Shape(shape) | Tree::Exact(shape) => Field::shape(shape).map_err(failed)?,
            Tree::Moved { node, by } => self.node_field(node)?.placed(by),
            Tree::Beside { node, of, side, frame } => self.node_field(node)?.placed(&self.beside(of, *side, frame)?),
            Tree::Column(column) => self.column(column)?,
            Tree::Shared(shared) => {
                if let Some(field) = shared.made.get().and_then(|made| made.downcast_ref::<Field>()) {
                    return Ok(field.clone());
                }
                let field = self.node_field(&shared.node)?.shared();
                // Somebody else's may be there first; both are the same.
                let _ = shared.made.set(Box::new(field.clone()));
                field
            }
            Tree::Combine { op, nodes } => self.node_group(*op, nodes)?,
            Tree::Shell { node, thickness } => {
                if !(*thickness > 0.0 && thickness.is_finite()) {
                    return Err(failed("a shell needs a positive thickness".into()));
                }
                self.node_field(node)?.shell(*thickness, &[])
            }
            Tree::Section { node, on, frame, along } => {
                let by = match on {
                    Some(on) => self.beside(&on.0, on.1, frame)?,
                    None => *frame,
                };
                let normal = std::array::from_fn(|r| by.turn[r][2]);
                self.node_field(node)?.section(by.shift, normal, *along).map_err(failed)?
            }
            Tree::Measured { node, cell } => {
                if !(*cell > 0.0 && cell.is_finite()) {
                    return Err(failed("measuring a node takes cells of some size".into()));
                }
                self.node_field(node)?.measured(*cell).map_err(failed)?
            }
            Tree::Grow { node, by } => {
                if !by.is_finite() {
                    return Err(failed(format!("nothing can grow by {by}")));
                }
                self.node_field(node)?.grown(*by)
            }
            Tree::Swell { node, near, by, reach } => {
                if !(by.is_finite() && *reach > 0.0 && reach.is_finite()) {
                    return Err(failed("a swelling needs a positive reach".into()));
                }
                let near = match &**near {
                    Near::Node(node) => self.node_field(node)?,
                    Near::Face { solid, normal, at } => {
                        let mesh = self.fine_mesh(solid)?;
                        Field::face(&mesh, pick_face(&mesh, *normal, *at)?).map_err(failed)?
                    }
                };
                self.node_field(node)?.swollen(&near, *by, *reach)
            }
        })
    }

    /// Whether nothing in a node has to be meshed before it is put together.
    fn only_fields(&self, tree: &Tree<Solid<K::Solid>>) -> bool {
        match tree {
            Tree::Solid(body) => body.brep.is_none(),
            Tree::Exact(_) => false,
            Tree::Moved { node, .. } | Tree::Beside { node, .. } => self.only_fields(node),
            Tree::Shared(shared) => self.only_fields(&shared.node),
            Tree::Combine { nodes, .. } => {
                let blended = nodes.iter().skip(1).rposition(|(_, blend)| *blend != 0.0).map_or(0, |i| i + 2);
                nodes[blended..].iter().all(|(n, _)| self.only_fields(n))
            }
            Tree::Shape(_) | Tree::Column(_) | Tree::Section { .. } | Tree::Measured { .. } | Tree::Shell { .. } | Tree::Grow { .. } | Tree::Swell { .. } => true,
        }
    }

    fn node_group(&self, op: BooleanOp, nodes: &[(Tree<Solid<K::Solid>>, f64)]) -> Result<Field> {
        // Neighbours with the same radius are rounded together, so it doesn't
        // matter which order they come in.
        let mut acc: Vec<Field> = Vec::new();
        let mut radius = 0.0;
        for (i, (node, blend)) in nodes.iter().enumerate() {
            if !(*blend >= 0.0 && blend.is_finite()) {
                return Err(failed("a blend radius can't be negative".into()));
            }
            if i > 1 && *blend != radius {
                acc = vec![Field::blended(acc, op, radius)];
            }
            if i > 0 {
                radius = *blend;
            }
            acc.push(self.node_field(node)?);
        }
        if acc.is_empty() {
            return Err(failed(NOTHING.into()));
        }
        Ok(Field::blended(acc, op, radius))
    }
}

impl<K: Kernel> Scene<'_, K> {
    fn eval(&mut self, tree: &Tree<Solid<K::Solid>>) -> Result<Part> {
        let cell = self.how.cell;
        Ok(match tree {
            Tree::Solid(body) => match self.kernel.exact_mesh(body, self.how.tolerance)? {
                Some(solid) => Part::Exact(solid),
                None => Part::Field(FieldSolid::new(body.field().expect("a body is B-rep or field").clone(), cell)),
            },
            Tree::Moved { node, by } => self.eval(node)?.placed(by),
            Tree::Beside { node, of, side, frame } => {
                let by = self.kernel.beside(of, *side, frame)?;
                self.eval(node)?.placed(&by)
            }
            Tree::Exact(shape) => match self.kernel.exact_shape(shape, self.how.tolerance)? {
                Some(mesh) => Part::Exact(MeshSolid::new(&mesh).map_err(failed)?),
                None => return Err(failed("only an extrusion, a revolve or a box, with nothing rounded, can be cut exactly".into())),
            },
            Tree::Shared(shared) if !self.kernel.only_fields(&shared.node) => self.eval(&shared.node)?,
            Tree::Shared(_) => Part::Field(FieldSolid::new(self.kernel.node_field(tree)?, cell)),
            // Only a field can be these, so everything under them is one.
            Tree::Shape(_) | Tree::Column(_) | Tree::Section { .. } | Tree::Measured { .. } | Tree::Shell { .. } | Tree::Grow { .. } | Tree::Swell { .. } => Part::Field(FieldSolid::new(self.kernel.node_field(tree)?, cell)),
            Tree::Combine { op, nodes } => {
                // Up to the last blended seam it can only be a field.
                let blended = nodes.iter().skip(1).rposition(|(_, blend)| *blend != 0.0).map_or(0, |i| i + 2);
                let (first, rest) = if blended > 0 {
                    (Part::Field(FieldSolid::new(self.kernel.node_group(*op, &nodes[..blended])?, cell)), &nodes[blended..])
                } else {
                    let Some(((first, _), rest)) = nodes.split_first() else { return Err(failed(NOTHING.into())) };
                    (self.eval(first)?, rest)
                };
                let rest = rest.iter().map(|(n, _)| self.eval(n)).collect::<Result<Vec<_>>>()?;
                self.combine_sharp(first, rest, *op)?
            }
        })
    }

    /// `first` joined to, less, or intersected with each of `parts`. Fields
    /// go in first, while that needs no meshing. Then the B-rep parts, put
    /// together before they meet the rest, so the big mesh is cut once.
    fn combine_sharp(&mut self, first: Part, parts: Vec<Part>, op: BooleanOp) -> Result<Part> {
        let among = if op == BooleanOp::Intersect { BooleanOp::Intersect } else { BooleanOp::Union };
        let (fields, exact): (Vec<Part>, Vec<Part>) = parts.into_iter().partition(|p| matches!(p, Part::Field(_)));
        let mut acc = first;
        for (group, op) in [(fields, op), (exact, op)] {
            let mut all: Option<Part> = None;
            for part in group {
                all = Some(match all {
                    Some(sofar) => self.combine(sofar, part, among)?,
                    None => part,
                });
            }
            if let Some(all) = all {
                acc = self.combine(acc, all, op)?;
            }
        }
        Ok(acc)
    }

    /// A sharp boolean: between fields if both are, else on meshes.
    fn combine(&mut self, a: Part, b: Part, op: BooleanOp) -> Result<Part> {
        match (a, b) {
            (Part::Field(a), Part::Field(b)) => Ok(Part::Field(Fields.join(&a, &b, op, Edge::Sharp))),
            (a, b) => {
                let (a, b) = (self.as_exact(a)?, self.as_exact(b)?);
                if (self.how.stop)() {
                    return Err(KernelError::Stopped);
                }
                self.report.mesh_booleans += 1;
                Ok(Part::Exact(a.boolean(&b, op, self.how.careful).map_err(failed)?))
            }
        }
    }

    fn as_exact(&mut self, part: Part) -> Result<MeshSolid> {
        match part {
            Part::Exact(solid) => Ok(solid),
            Part::Field(f) => {
                let ((positions, triangles), cell) = f.surface(self.how.tolerance, (self.how.coarser, self.widest), self.how.stop)?;
                self.report.fields_meshed += 1;
                self.report.cell = if self.report.cell > 0.0 { self.report.cell.min(cell) } else { cell };
                MeshSolid::from_surface(&positions, &triangles).map_err(|e| failed(format!("the field's mesh: {e}")))
            }
        }
    }
}

/// The thinnest wall any shell in the scene leaves. While a cell's diagonal
/// is shorter than that, no cell reaches from one side of the wall to the
/// other, so it can't come out with holes.
fn thinnest<S>(tree: &Tree<S>) -> f64 {
    match tree {
        Tree::Solid(_) | Tree::Shape(_) | Tree::Exact(_) | Tree::Column(_) => f64::INFINITY,
        Tree::Combine { nodes, .. } => nodes.iter().map(|(n, _)| thinnest(n)).fold(f64::INFINITY, f64::min),
        Tree::Shell { node, thickness } => thinnest(node).min(*thickness),
        Tree::Moved { node, .. } | Tree::Beside { node, .. } | Tree::Measured { node, .. } | Tree::Section { node, .. } => thinnest(node),
        Tree::Shared(shared) => thinnest(&shared.node),
        // Shrinking a wall takes from both its sides.
        Tree::Grow { node, by } | Tree::Swell { node, by, .. } => match thinnest(node) + 2.0 * by.min(0.0) {
            left if left > 0.0 => left,
            _ => f64::INFINITY,
        },
    }
}

/// See [`Kernel::mesh_scene_with`].
pub(crate) fn mesh_scene<K: Kernel>(kernel: &Hybrid<K>, tree: &Tree<Solid<K::Solid>>, how: Meshing) -> Result<(Mesh, SceneReport)> {
    let cell = if how.cell > 0.0 && how.cell.is_finite() { how.cell } else { 0.0 };
    let mut scene = Scene { kernel, how: Meshing { cell, ..how }, widest: thinnest(tree) / 3f64.sqrt(), report: SceneReport::default() };
    let whole = scene.eval(tree)?;
    let (solid, specks) = scene.as_exact(whole)?.without_specks();
    if (how.stop)() {
        return Err(KernelError::Stopped);
    }
    let (positions, triangles) = solid.triangles();
    if triangles.is_empty() {
        return Err(failed("the scene came out empty".into()));
    }
    let mut report = scene.report;
    report.specks = specks;
    report.pieces = solid.pieces();
    report.genus = solid.genus();
    // Creases split faces for display; the mesher's own cell size if one
    // was meshed, else something small next to the tessellation.
    let crease_cell = if report.cell > 0.0 { report.cell } else { finer(cell, 20.0 * how.tolerance.max(1e-3)) };
    let mut mesh = crate::mesh::finish(&positions, &triangles, crease_cell);
    mesh.volume = solid.volume();
    // Checked as a file stores it: corners at the same place are one.
    let (open, shared) = edge_problems(&welded(&mesh).1);
    (report.open_edges, report.shared_edges, report.closed) = (open, shared, open == 0 && shared == 0);
    Ok((mesh, report))
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_kernel::{Plane, Profile, Shape};

    /// Field bodies stand in for the B-rep kernel: its "tessellation" is the
    /// mesher's, but the scene still treats its solids as B-rep.
    type K = Hybrid<Fields>;

    fn bore(k: &K, x: f64, r: f64) -> Solid<FieldSolid> {
        k.extrude(&Profile::Circle { plane: Plane { origin: [0.0, 0.0, -30.0], ..Plane::XY }, center: [x, 0.0], radius: r }, 60.0).unwrap()
    }

    fn ball(radius: f64) -> Tree<Solid<FieldSolid>> {
        Tree::Shape(Shape::Sphere { center: [0.0; 3], radius })
    }

    #[test]
    fn sharp_cuts_with_brep_tools_are_done_on_meshes_after_the_field() {
        let k = Hybrid(Fields);
        // A hollow ball, its top half, with a bore down through it.
        let dome = Tree::Combine {
            op: BooleanOp::Intersect,
            nodes: vec![(Tree::Shell { node: Box::new(ball(20.0)), thickness: 2.0 }, 0.0), (Tree::Shape(Shape::Box { center: [0.0, 0.0, 15.0], size: [50.0, 50.0, 30.0], round: 0.0 }), 0.0)],
        };
        let tree = Tree::Combine { op: BooleanOp::Subtract, nodes: vec![(dome, 0.0), (Tree::Solid(bore(&k, 0.0, 3.0)), 0.0)] };
        let (mesh, report) = k.mesh_scene(&tree, 0.01, 0.5).unwrap();
        // The shell and the trim stayed fields; only the bore was a mesh boolean.
        assert_eq!((report.mesh_booleans, report.fields_meshed), (1, 1));
        assert_eq!(report.cell, 0.5);
        assert!(report.closed && report.pieces == 1 && report.genus == 1, "{report:?}");
        // A hemispherical cap 2 thick, less the bore through its top.
        let shell = 2.0 / 3.0 * std::f64::consts::PI * (20f64.powi(3) - 18f64.powi(3));
        assert!(mesh.volume < shell && mesh.volume > 0.97 * shell - std::f64::consts::PI * 9.0 * 2.2, "{} vs {shell}", mesh.volume);
    }

    #[test]
    fn a_quick_look_at_a_thin_wall_has_no_holes() {
        let k = Hybrid(Fields);
        let shell = Tree::Shell { node: Box::new(ball(20.0)), thickness: 1.5 };
        for coarser in [2.0, 4.0, 8.0] {
            let how = Meshing { tolerance: 0.1, cell: 0.5, coarser, careful: false, stop: &|| false };
            let (_, report) = k.mesh_scene_with(&shell, how).unwrap();
            // Two spheres, one inside the other, and nothing joining them
            // (Euler counts that as genus -1).
            assert!(report.closed && report.pieces == 2 && report.genus == -1, "{coarser}: {report:?}");
            assert!(report.cell > 0.8 && report.cell < 0.87);
        }
    }

    #[test]
    fn blends_take_brep_bodies_as_their_recipes() {
        let k = Hybrid(Fields);
        // A post blended into a ball: all field, no mesh booleans.
        let tree = Tree::Combine { op: BooleanOp::Union, nodes: vec![(ball(10.0), 0.0), (Tree::Solid(bore(&k, 0.0, 2.0)), 3.0)] };
        let (_, report) = k.mesh_scene(&tree, 0.01, 1.0).unwrap();
        assert_eq!(report.mesh_booleans, 0);
        assert!(report.closed);
        // A cut that takes everything is an error, not an empty file.
        let all = Tree::Combine { op: BooleanOp::Subtract, nodes: vec![(ball(5.0), 0.0), (Tree::Solid(bore(&k, 0.0, 9.0)), 0.0)] };
        assert!(k.mesh_scene(&all, 0.01, 1.0).unwrap_err().to_string().contains("empty"));
        let bad = Tree::Combine { op: BooleanOp::Union, nodes: vec![(ball(5.0), 0.0), (ball(3.0), -1.0)] };
        assert!(k.mesh_scene(&bad, 0.01, 1.0).is_err());
    }
}
