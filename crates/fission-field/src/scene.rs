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

use fission_kernel::{BooleanOp, Kernel, KernelError, Mesh, Result, SceneReport, Tree};

use crate::fields::{finer, FieldSolid, Fields};
use crate::hybrid::{Hybrid, Solid};
use crate::meshbool::{edge_problems, welded, MeshSolid};
use crate::{Edge, Field};

enum Part {
    Field(FieldSolid),
    /// A closed mesh, and the same solid as a field when that is known.
    Exact { solid: MeshSolid, recipe: Option<Field> },
}

struct Scene<'a, K: Kernel> {
    kernel: &'a Hybrid<K>,
    tolerance: f64,
    cell: f64,
    report: SceneReport,
}

fn failed(reason: String) -> KernelError {
    KernelError::Operation { op: "scene", reason }
}

impl<K: Kernel> Scene<'_, K> {
    fn eval(&mut self, tree: &Tree<Solid<K::Solid>>) -> Result<Part> {
        Ok(match tree {
            Tree::Solid(body) => match &body.brep {
                Some(brep) => {
                    let mesh = self.kernel.0.tessellate(brep, self.tolerance)?;
                    Part::Exact { solid: MeshSolid::new(&mesh).map_err(failed)?, recipe: body.field().cloned() }
                }
                None => Part::Field(FieldSolid::new(body.field().expect("a body is B-rep or field").clone(), self.cell)),
            },
            Tree::Shape(shape) => Part::Field(FieldSolid::new(Field::shape(shape).map_err(failed)?, self.cell)),
            Tree::Shell { node, thickness } => {
                if !(*thickness > 0.0 && thickness.is_finite()) {
                    return Err(failed("a shell needs a positive thickness".into()));
                }
                let inner = self.eval(node)?;
                let field = self.as_field(inner)?;
                Part::Field(FieldSolid::new(field.field().shell(*thickness, &[]), field.cell()))
            }
            Tree::Combine { op, nodes } => {
                let mut nodes = nodes.iter();
                let Some((first, _)) = nodes.next() else { return Err(failed("a join, cut or intersect needs something in it".into())) };
                let mut acc = self.eval(first)?;
                for (node, blend) in nodes {
                    if !(*blend >= 0.0 && blend.is_finite()) {
                        return Err(failed("a blend radius can't be negative".into()));
                    }
                    let next = self.eval(node)?;
                    acc = self.combine(acc, next, *op, *blend)?;
                }
                acc
            }
        })
    }

    fn combine(&mut self, a: Part, b: Part, op: BooleanOp, blend: f64) -> Result<Part> {
        if blend > 0.0 {
            let (a, b) = (self.as_field(a)?, self.as_field(b)?);
            return Ok(Part::Field(Fields.join(&a, &b, op, Edge::Round(blend))));
        }
        match (a, b) {
            (Part::Field(a), Part::Field(b)) => Ok(Part::Field(Fields.join(&a, &b, op, Edge::Sharp))),
            (a, b) => {
                let recipe = match (self.recipe(&a), self.recipe(&b)) {
                    (Some(x), Some(y)) => Some(Field::boolean(&x, &y, op, Edge::Sharp)),
                    _ => None,
                };
                let (a, b) = (self.as_exact(a)?, self.as_exact(b)?);
                self.report.mesh_booleans += 1;
                Ok(Part::Exact { solid: a.boolean(&b, op).map_err(failed)?, recipe })
            }
        }
    }

    fn recipe(&self, part: &Part) -> Option<Field> {
        match part {
            Part::Field(f) => Some(f.field().clone()),
            Part::Exact { recipe, .. } => recipe.clone(),
        }
    }

    /// The part as a field: a mesh with no recipe is measured as it stands.
    fn as_field(&self, part: Part) -> Result<FieldSolid> {
        Ok(match part {
            Part::Field(f) => f,
            Part::Exact { recipe: Some(field), .. } => FieldSolid::new(field, self.cell),
            Part::Exact { solid, recipe: None } => {
                let (positions, triangles) = solid.triangles();
                let mesh = Mesh {
                    positions: positions.iter().map(|p| p.map(|x| x as f32)).collect(),
                    indices: triangles.into_iter().flatten().collect(),
                    ..Default::default()
                };
                FieldSolid::new(Field::sampled(&mesh).map_err(failed)?, self.cell)
            }
        })
    }

    fn as_exact(&mut self, part: Part) -> Result<MeshSolid> {
        match part {
            Part::Exact { solid, .. } => Ok(solid),
            Part::Field(f) => {
                let (mesh, cell) = f.mesh_with_cell(self.tolerance);
                self.report.fields_meshed += 1;
                self.report.cell = if self.report.cell > 0.0 { self.report.cell.min(cell) } else { cell };
                MeshSolid::new(&mesh).map_err(|e| failed(format!("the field's mesh: {e}")))
            }
        }
    }
}

/// See [`Kernel::mesh_scene`].
pub(crate) fn mesh_scene<K: Kernel>(kernel: &Hybrid<K>, tree: &Tree<Solid<K::Solid>>, tolerance: f64, cell: f64) -> Result<(Mesh, SceneReport)> {
    let cell = if cell > 0.0 && cell.is_finite() { cell } else { 0.0 };
    let mut scene = Scene { kernel, tolerance, cell, report: SceneReport::default() };
    let whole = scene.eval(tree)?;
    let solid = scene.as_exact(whole)?;
    let (positions, triangles) = solid.triangles();
    if triangles.is_empty() {
        return Err(failed("the scene came out empty".into()));
    }
    let mut report = scene.report;
    report.pieces = solid.pieces();
    report.genus = solid.genus();
    // Creases split faces for display; the mesher's own cell size if one
    // was meshed, else something small next to the tessellation.
    let crease_cell = if report.cell > 0.0 { report.cell } else { finer(cell, 20.0 * tolerance.max(1e-3)) };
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
