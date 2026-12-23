//! A kernel of field bodies alone: no B-rep underneath.

use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;

use fission_kernel::{BooleanOp, EdgeSelection, FaceHint, Kernel, KernelError, Mesh, Profile, Result, Vec3};

use crate::mesh::{Stop, Stopped, Step, Surface};
use crate::{Edge, Field};

/// A field with how finely to mesh it, and the meshes made of it so far.
#[derive(Clone)]
pub struct FieldSolid(Rc<Inner>);

struct Inner {
    field: Field,
    /// Mesh cell size asked for, in mm; 0 picks one from the body's size.
    cell: f64,
    meshes: RefCell<Vec<(f64, Rc<Mesh>)>>,
}

impl FieldSolid {
    pub fn new(field: Field, cell: f64) -> FieldSolid {
        FieldSolid(Rc::new(Inner { field, cell: if cell > 0.0 { cell } else { 0.0 }, meshes: RefCell::new(Vec::new()) }))
    }

    pub fn field(&self) -> &Field {
        &self.0.field
    }

    pub fn cell(&self) -> f64 {
        self.0.cell
    }

    fn with(&self, field: Field) -> FieldSolid {
        FieldSolid::new(field, self.0.cell)
    }

    /// The cell size to mesh with for a chord `tolerance`: the body's own if
    /// it has one, else its longest side split into a few hundred.
    fn cell_for(&self, tolerance: f64) -> Option<f64> {
        let (lo, hi) = self.0.field.bounds()?;
        let longest = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max);
        if !(longest > 0.0 && longest.is_finite()) {
            return None;
        }
        // Rough boxes (0.5), display (0.05), export (0.01).
        let (coarse, across) = if tolerance >= 0.2 { (true, 48.0) } else if tolerance >= 0.03 { (false, 160.0) } else { (false, 256.0) };
        let auto = (longest / across).max(0.02);
        Some(match self.0.cell {
            c if c > 0.0 && coarse => c.max(auto),
            c if c > 0.0 => c,
            _ => auto,
        })
    }

    /// The body's mesh at `tolerance`, made once.
    pub fn mesh(&self, tolerance: f64) -> Rc<Mesh> {
        let Some(cell) = self.cell_for(tolerance) else { return Rc::new(Mesh::default()) };
        if let Some((_, mesh)) = self.0.meshes.borrow().iter().find(|(c, _)| *c == cell) {
            return mesh.clone();
        }
        let mesh = Rc::new(crate::mesh::build(&self.0.field, cell));
        self.0.meshes.borrow_mut().push((cell, mesh.clone()));
        mesh
    }

    /// The body's bare surface, with cells `coarser` times the size (up to `widest`)
    /// `tolerance` asks for, where it has steps, and the cell size used.
    pub(crate) fn surface(&self, tolerance: f64, (coarser, widest): (f64, f64), stop: Stop) -> std::result::Result<(Surface, Vec<Step>, f64), Stopped> {
        let Some(cell) = self.cell_for(tolerance) else { return Ok((Surface::default(), Vec::new(), 0.0)) };
        let cell = (cell * coarser).min(widest).max(cell);
        let (surface, steps) = crate::mesh::surface_and_steps(&self.0.field, cell, stop)?;
        Ok((surface, steps, cell))
    }
}

/// The finer of two bodies' cell sizes (0 means no preference).
pub(crate) fn finer(a: f64, b: f64) -> f64 {
    match (a > 0.0, b > 0.0) {
        (true, true) => a.min(b),
        (true, false) => a,
        _ => b,
    }
}

fn unsupported<T>(op: &'static str, why: &str) -> Result<T> {
    Err(KernelError::Operation { op, reason: why.into() })
}

fn failed(op: &'static str) -> impl Fn(String) -> KernelError {
    move |reason| KernelError::Operation { op, reason }
}

const NO_FACES: &str = "a field body has no faces to pick";
const NO_EDGES: &str = "a field body has no edges to pick: clear the selection to ease every edge";

/// The kernel of field bodies. What it can't do says so; nothing crashes.
pub struct Fields;

impl Fields {
    /// A boolean with an eased seam.
    pub fn join(&self, a: &FieldSolid, b: &FieldSolid, op: BooleanOp, edge: Edge) -> FieldSolid {
        FieldSolid::new(Field::boolean(a.field(), b.field(), op, edge), finer(a.cell(), b.cell()))
    }
}

impl Kernel for Fields {
    type Solid = FieldSolid;

    fn extrude(&self, profile: &Profile, distance: f64) -> Result<FieldSolid> {
        Ok(FieldSolid::new(Field::extrude(profile, distance).map_err(failed("extrude"))?, 0.0))
    }

    fn revolve(&self, profile: &Profile, axis_origin: Vec3, axis_dir: Vec3, degrees: f64) -> Result<FieldSolid> {
        Ok(FieldSolid::new(Field::revolve(profile, axis_origin, axis_dir, degrees).map_err(failed("revolve"))?, 0.0))
    }

    fn boolean(&self, a: &FieldSolid, b: &FieldSolid, op: BooleanOp) -> Result<FieldSolid> {
        Ok(self.join(a, b, op, Edge::Sharp))
    }

    fn blend(&self, a: &FieldSolid, b: &FieldSolid, op: BooleanOp, radius: f64) -> Result<FieldSolid> {
        if !(radius >= 0.0 && radius.is_finite()) {
            return unsupported("blend", "the radius can't be negative");
        }
        Ok(self.join(a, b, op, Edge::Round(radius)))
    }

    fn to_field(&self, solid: &FieldSolid, cell: f64) -> Result<FieldSolid> {
        Ok(FieldSolid::new(solid.field().clone(), cell))
    }

    fn fillet(&self, solid: &FieldSolid, edges: EdgeSelection, radius: f64) -> Result<FieldSolid> {
        match edges {
            EdgeSelection::All => Ok(solid.with(solid.field().eased(Edge::Round(radius)))),
            EdgeSelection::Near(_) => unsupported("fillet", NO_EDGES),
        }
    }

    fn chamfer(&self, solid: &FieldSolid, edges: EdgeSelection, distance: f64) -> Result<FieldSolid> {
        match edges {
            EdgeSelection::All => Ok(solid.with(solid.field().eased(Edge::Chamfer(distance)))),
            EdgeSelection::Near(_) => unsupported("chamfer", NO_EDGES),
        }
    }

    fn shell(&self, solid: &FieldSolid, thickness: f64, open: &[FaceHint]) -> Result<FieldSolid> {
        if !(thickness > 0.0) {
            return unsupported("shell", "the wall needs a thickness");
        }
        Ok(solid.with(solid.field().shell(thickness, open)))
    }

    fn draft(&self, _: &FieldSolid, _: &[FaceHint], _: Vec3, _: Vec3, _: f64) -> Result<FieldSolid> {
        unsupported("draft", NO_FACES)
    }

    fn offset_faces(&self, _: &FieldSolid, _: &[FaceHint], _: f64) -> Result<FieldSolid> {
        unsupported("offset", NO_FACES)
    }

    fn delete_faces(&self, _: &FieldSolid, _: &[FaceHint]) -> Result<FieldSolid> {
        unsupported("delete", NO_FACES)
    }

    fn thread(&self, _: &FieldSolid, _: &FaceHint, _: f64, _: bool) -> Result<FieldSolid> {
        unsupported("thread", "threads aren't cut into field bodies yet: thread the part before it becomes one")
    }

    fn coil(&self, _: Vec3, _: Vec3, _: Vec3, _: f64, _: f64, _: f64, _: f64, _: bool, _: f64) -> Result<FieldSolid> {
        unsupported("coil", "not supported by the field kernel")
    }

    fn translate(&self, solid: &FieldSolid, by: Vec3) -> FieldSolid {
        solid.with(solid.field().translated(by))
    }

    fn scale(&self, solid: &FieldSolid, center: Vec3, factor: f64) -> FieldSolid {
        solid.with(solid.field().scaled(center, factor))
    }

    fn rotate(&self, solid: &FieldSolid, origin: Vec3, axis: Vec3, degrees: f64) -> FieldSolid {
        solid.with(solid.field().rotated(origin, axis, degrees))
    }

    fn compound(&self, solids: &[FieldSolid]) -> FieldSolid {
        let mut all = solids.iter();
        let Some(first) = all.next() else { return FieldSolid::new(Field::empty(), 0.0) };
        all.fold(first.clone(), |acc, s| self.join(&acc, s, BooleanOp::Union, Edge::Sharp))
    }

    fn mirror(&self, solid: &FieldSolid, origin: Vec3, normal: Vec3) -> FieldSolid {
        solid.with(solid.field().mirrored(origin, normal))
    }

    fn tessellate(&self, solid: &FieldSolid, tolerance: f64) -> Result<Mesh> {
        Ok((*solid.mesh(tolerance)).clone())
    }

    fn face_count(&self, solid: &FieldSolid) -> usize {
        solid.mesh(0.05).face_hints.len()
    }

    fn volume(&self, solid: &FieldSolid) -> f64 {
        solid.mesh(0.05).volume
    }

    fn export_step(&self, _: &[FieldSolid], _: &Path) -> Result<()> {
        unsupported("export", "a field body has no faces for STEP: export it as .stl, .3mf or .obj")
    }

    fn import_step(&self, _: &Path) -> Result<FieldSolid> {
        unsupported("import", "not supported by the field kernel")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_kernel::Plane;

    #[test]
    fn meshes_are_made_once_and_cell_sizes_carry() {
        let k = Fields;
        let a = k.extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [20.0, 10.0]), 5.0).unwrap();
        assert!(Rc::ptr_eq(&a.mesh(0.05), &a.mesh(0.05)));
        assert!((k.volume(&a) - 1000.0).abs() < 0.01);
        assert_eq!(k.face_count(&a), 6);
        let fine = k.to_field(&a, 0.25).unwrap();
        let b = k.extrude(&Profile::Circle { plane: Plane::XY, center: [10.0, 5.0], radius: 3.0 }, 12.0).unwrap();
        let joined = k.blend(&fine, &b, BooleanOp::Union, 2.0).unwrap();
        assert_eq!(joined.cell(), 0.25);
        assert_eq!(k.translate(&joined, [1.0, 0.0, 0.0]).cell(), 0.25);
        // Picked edges mean nothing to a field; all of them do.
        assert!(k.fillet(&a, EdgeSelection::Near(vec![]), 1.0).is_err());
        // A box with every edge rounded 1: its core, six slabs, twelve
        // quarter rods and a ball's worth of corners.
        let eased = k.fillet(&a, EdgeSelection::All, 1.0).unwrap();
        let exact = 18.0 * 8.0 * 3.0 + 2.0 * (18.0 * 8.0 + 18.0 * 3.0 + 8.0 * 3.0) + std::f64::consts::PI * (18.0 + 8.0 + 3.0) + 4.0 / 3.0 * std::f64::consts::PI;
        assert!((k.volume(&eased) - exact).abs() < 0.5, "{} vs {exact}", k.volume(&eased));
    }
}
