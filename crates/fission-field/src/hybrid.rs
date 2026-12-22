//! Any kernel, plus field bodies, behind the one `Kernel` trait.
//!
//! A body starts as a B-rep solid in the wrapped kernel. Alongside it rides
//! its field recipe, for as long as every step that built it has one
//! (extrudes, revolves, booleans, moves). A blend, or an explicit conversion,
//! turns the body into a field body: from the recipe, so exactly, or if a
//! step had none (a fillet, an import) from its mesh. From then on its
//! operations are the field's, and B-rep bodies that meet it are converted
//! the same way.

use std::cell::{OnceCell, RefCell};
use std::path::Path;
use std::rc::Rc;

use fission_kernel::{BooleanOp, EdgeHint, EdgeSelection, FaceHint, Isometry, Kernel, KernelError, Mesh, Meshing, Plane, Profile, Result, SceneReport, Seg3, SweepFrame, Tree, Vec3};

use crate::fields::{Fields, FieldSolid};
use crate::meshbool::MeshSolid;
use crate::sculpt::PlacedSculpt;
use crate::Field;

/// A wrapped kernel `K` with field bodies added.
pub struct Hybrid<K>(pub K);

pub struct Body<S> {
    /// The wrapped kernel's solid; a field body has none.
    pub(crate) brep: Option<S>,
    /// The body as a field: all a field body is, and a B-rep body's recipe
    /// while it has one.
    field: Option<FieldSolid>,
    /// A body that is still a mesh from a file, and nothing but moved and
    /// scaled since: that mesh. Such a body has a field and no B-rep.
    sculpt: Option<PlacedSculpt>,
    /// The B-rep solid's own mesh for scenes, by tolerance, made once.
    exact: RefCell<Vec<(f64, MeshSolid)>>,
    /// Its mesh to [`SAMPLED_TOLERANCE`], and as a field measured from that,
    /// made once if a scene or a blend asks.
    mesh: OnceCell<Rc<Mesh>>,
    measured: OnceCell<Field>,
    /// Its outlines on the planes through the origin along these two axes.
    pub(crate) outlines: RefCell<Vec<([Vec3; 2], crate::outline::Loops)>>,
}

/// A B-rep solid of the wrapped kernel, or a field body.
pub type Solid<S> = Rc<Body<S>>;

impl<S> Body<S> {
    fn new(brep: Option<S>, field: Option<FieldSolid>) -> Rc<Body<S>> {
        Rc::new(Body { brep, field, sculpt: None, exact: Default::default(), mesh: OnceCell::new(), measured: OnceCell::new(), outlines: Default::default() })
    }

    fn of_sculpt(sculpt: PlacedSculpt) -> Rc<Body<S>> {
        let field = Some(FieldSolid::new(sculpt.field(), 0.0));
        Rc::new(Body { brep: None, field, sculpt: Some(sculpt), exact: Default::default(), mesh: OnceCell::new(), measured: OnceCell::new(), outlines: Default::default() })
    }

    pub(crate) fn sculpt(&self) -> Option<&PlacedSculpt> {
        self.sculpt.as_ref()
    }

    /// Whether this is still a mesh from a file, whole.
    pub fn is_sculpt(&self) -> bool {
        self.sculpt.is_some()
    }

    /// Whether this is a field body (no B-rep faces or edges).
    pub fn is_field(&self) -> bool {
        self.brep.is_none()
    }

    /// The body as a field: a field body's own, or the recipe a B-rep body
    /// has while every step that built it can be told as one.
    pub fn field(&self) -> Option<&Field> {
        self.field.as_ref().map(FieldSolid::field)
    }
}

fn brep<S>(solid: S, recipe: Option<Field>) -> Solid<S> {
    Body::new(Some(solid), recipe.map(|f| FieldSolid::new(f, 0.0)))
}

fn field<S>(solid: FieldSolid) -> Solid<S> {
    Body::new(None, Some(solid))
}

/// Chord error of the mesh a B-rep body with no recipe is measured from: how
/// far off a clearance grown from an imported part can be.
pub const SAMPLED_TOLERANCE: f64 = 0.02;

impl<K: Kernel> Hybrid<K> {
    /// `solid` as a field: its recipe, else its mesh's distance.
    pub(crate) fn as_field(&self, solid: &Solid<K::Solid>, op: &'static str) -> Result<FieldSolid> {
        if let Some(field) = &solid.field {
            return Ok(field.clone());
        }
        if solid.measured.get().is_none() {
            let field = Field::sampled(&*self.fine_mesh(solid)?, SAMPLED_TOLERANCE).map_err(|reason| KernelError::Operation { op, reason })?;
            let _ = solid.measured.set(field);
        }
        Ok(FieldSolid::new(solid.measured.get().unwrap().clone(), 0.0))
    }

    /// A body's mesh, fine enough to measure from.
    pub(crate) fn fine_mesh(&self, solid: &Solid<K::Solid>) -> Result<Rc<Mesh>> {
        if solid.mesh.get().is_none() {
            let _ = solid.mesh.set(Rc::new(self.tessellate(solid, SAMPLED_TOLERANCE)?));
        }
        Ok(solid.mesh.get().unwrap().clone())
    }

    /// A body's B-rep solid as a closed mesh to `tolerance`, for scenes, or
    /// the mesh from a file that it is. None for a field body.
    pub(crate) fn exact_mesh(&self, solid: &Solid<K::Solid>, tolerance: f64) -> Result<Option<MeshSolid>> {
        if solid.brep.is_none() && solid.sculpt.is_none() {
            return Ok(None);
        }
        if let Some((_, mesh)) = solid.exact.borrow().iter().find(|(t, _)| *t == tolerance) {
            return Ok(Some(mesh.clone()));
        }
        let mesh = match (&solid.sculpt, &solid.brep) {
            (Some(sculpt), _) => sculpt.solid(tolerance),
            (_, Some(brep)) => MeshSolid::new(&self.0.tessellate(brep, tolerance)?).map_err(|reason| KernelError::Operation { op: "scene", reason })?,
            _ => return Ok(None),
        };
        solid.exact.borrow_mut().push((tolerance, mesh.clone()));
        Ok(Some(mesh))
    }

    /// Whether a mesh from a file still lies along the axes as it did.
    fn is_level(&self, solid: &Solid<K::Solid>) -> bool {
        solid.sculpt.as_ref().is_some_and(|s| s.by.turn.iter().flatten().all(|x| *x == 0.0 || x.abs() == 1.0))
    }

    /// A B-rep-only operation: refused on a field body, and the result has no recipe.
    fn brep_only(&self, solid: &Solid<K::Solid>, op: &'static str, why: &str, run: impl FnOnce(&K::Solid) -> Result<K::Solid>) -> Result<Solid<K::Solid>> {
        match &solid.brep {
            Some(b) => Ok(brep(run(b)?, None)),
            None => Err(KernelError::Operation { op, reason: why.into() }),
        }
    }

    /// A move that keeps the solid's shape: its mesh goes along, if it has
    /// one, since making another can take seconds.
    fn carried(&self, from: &Solid<K::Solid>, to: Solid<K::Solid>, by: Option<Isometry>) -> Solid<K::Solid> {
        if let (Some(mesh), Some(by)) = (from.mesh.get(), by) {
            let _ = to.mesh.set(Rc::new((**mesh).clone().placed(&by)));
        }
        to
    }

    /// A move: applied to the solid and to its recipe alike.
    fn moved(&self, solid: &Solid<K::Solid>, brep_move: impl FnOnce(&K::Solid) -> K::Solid, field_move: impl FnOnce(&FieldSolid) -> FieldSolid, sculpt_move: impl FnOnce(&PlacedSculpt) -> Option<PlacedSculpt>) -> Solid<K::Solid> {
        if let Some(sculpt) = solid.sculpt.as_ref().and_then(sculpt_move) {
            return Body::of_sculpt(sculpt);
        }
        Body::new(solid.brep.as_ref().map(brep_move), solid.field.as_ref().map(field_move))
    }
}

const NO_FACES: &str = "a field body has no faces to pick";

impl<K: Kernel> Kernel for Hybrid<K> {
    type Solid = Solid<K::Solid>;

    fn extrude(&self, profile: &Profile, distance: f64) -> Result<Self::Solid> {
        Ok(brep(self.0.extrude(profile, distance)?, Field::extrude(profile, distance).ok()))
    }

    fn loft(&self, sections: &[Profile]) -> Result<Self::Solid> {
        Ok(brep(self.0.loft(sections)?, None))
    }

    fn sweep(&self, profile: &Profile, path: &[Seg3], frame: SweepFrame) -> Result<Self::Solid> {
        Ok(brep(self.0.sweep(profile, path, frame)?, None))
    }

    fn revolve(&self, profile: &Profile, axis_origin: Vec3, axis_dir: Vec3, degrees: f64) -> Result<Self::Solid> {
        Ok(brep(self.0.revolve(profile, axis_origin, axis_dir, degrees)?, Field::revolve(profile, axis_origin, axis_dir, degrees).ok()))
    }

    fn boolean(&self, a: &Self::Solid, b: &Self::Solid, op: BooleanOp) -> Result<Self::Solid> {
        match (&a.brep, &b.brep) {
            (Some(sa), Some(sb)) => {
                let both = a.field().zip(b.field()).map(|(fa, fb)| Field::boolean(fa, fb, op, crate::Edge::Sharp));
                Ok(brep(self.0.boolean(sa, sb, op)?, both))
            }
            // A field body on either side makes a field body.
            _ => Ok(field(Fields.boolean(&self.as_field(a, "boolean")?, &self.as_field(b, "boolean")?, op)?)),
        }
    }

    fn blend(&self, a: &Self::Solid, b: &Self::Solid, op: BooleanOp, radius: f64) -> Result<Self::Solid> {
        Ok(field(Fields.blend(&self.as_field(a, "blend")?, &self.as_field(b, "blend")?, op, radius)?))
    }

    fn to_field(&self, solid: &Self::Solid, cell: f64) -> Result<Self::Solid> {
        Ok(field(Fields.to_field(&self.as_field(solid, "field")?, cell)?))
    }

    fn mesh_scene_with(&self, tree: &Tree<Self::Solid>, how: Meshing) -> Result<(Mesh, SceneReport)> {
        crate::scene::mesh_scene(self, tree, how)
    }

    fn scene_reach(&self, tree: &Tree<Self::Solid>, dir: Vec3) -> Result<(f64, f64)> {
        self.reach(tree, dir)
    }

    fn scene_distance(&self, tree: &Tree<Self::Solid>, points: &[Vec3]) -> Result<Vec<f64>> {
        let field = self.node_field(tree)?;
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
        let share = points.len().div_ceil(threads).max(1);
        Ok(std::thread::scope(|s| {
            let work: Vec<_> = points.chunks(share).map(|part| s.spawn(|| part.iter().map(|p| field.eval(*p)).collect::<Vec<_>>())).collect();
            work.into_iter().flat_map(|w| w.join().expect("measuring a distance doesn't fail")).collect()
        }))
    }

    fn fillet(&self, solid: &Self::Solid, edges: EdgeSelection, radius: f64) -> Result<Self::Solid> {
        match (&solid.brep, &solid.field) {
            (Some(b), _) => Ok(brep(self.0.fillet(b, edges, radius)?, None)),
            (None, Some(f)) => Ok(field(Fields.fillet(f, edges, radius)?)),
            (None, None) => unreachable!("a body is B-rep or field"),
        }
    }

    fn chamfer(&self, solid: &Self::Solid, edges: EdgeSelection, distance: f64) -> Result<Self::Solid> {
        match (&solid.brep, &solid.field) {
            (Some(b), _) => Ok(brep(self.0.chamfer(b, edges, distance)?, None)),
            (None, Some(f)) => Ok(field(Fields.chamfer(f, edges, distance)?)),
            (None, None) => unreachable!("a body is B-rep or field"),
        }
    }

    fn shell(&self, solid: &Self::Solid, thickness: f64, open: &[FaceHint]) -> Result<Self::Solid> {
        match (&solid.brep, &solid.field) {
            (Some(b), _) => Ok(brep(self.0.shell(b, thickness, open)?, None)),
            (None, Some(f)) => Ok(field(Fields.shell(f, thickness, open)?)),
            (None, None) => unreachable!("a body is B-rep or field"),
        }
    }

    fn draft(&self, solid: &Self::Solid, faces: &[FaceHint], origin: Vec3, pull: Vec3, degrees: f64) -> Result<Self::Solid> {
        self.brep_only(solid, "draft", NO_FACES, |b| self.0.draft(b, faces, origin, pull, degrees))
    }

    fn offset_faces(&self, solid: &Self::Solid, faces: &[FaceHint], distance: f64) -> Result<Self::Solid> {
        self.brep_only(solid, "offset", NO_FACES, |b| self.0.offset_faces(b, faces, distance))
    }

    fn delete_faces(&self, solid: &Self::Solid, faces: &[FaceHint]) -> Result<Self::Solid> {
        self.brep_only(solid, "delete", NO_FACES, |b| self.0.delete_faces(b, faces))
    }

    fn thread(&self, solid: &Self::Solid, face: &FaceHint, pitch: f64, left_hand: bool) -> Result<Self::Solid> {
        let why = "threads aren't cut into field bodies yet: thread the part before it becomes one";
        self.brep_only(solid, "thread", why, |b| self.0.thread(b, face, pitch, left_hand))
    }

    fn coil(&self, origin: Vec3, axis: Vec3, x_dir: Vec3, radius: f64, end_radius: f64, pitch: f64, turns: f64, left_hand: bool, section: f64) -> Result<Self::Solid> {
        Ok(brep(self.0.coil(origin, axis, x_dir, radius, end_radius, pitch, turns, left_hand, section)?, None))
    }

    fn edge_points(&self, solid: &Self::Solid, edge: &EdgeHint) -> Result<Vec<Vec3>> {
        match &solid.brep {
            Some(b) => self.0.edge_points(b, edge),
            None => Err(KernelError::Operation { op: "edge", reason: "a field body has no edges to follow".into() }),
        }
    }

    fn translate(&self, solid: &Self::Solid, by: Vec3) -> Self::Solid {
        self.carried(solid, self.moved(solid, |b| self.0.translate(b, by), |f| Fields.translate(f, by), |s| Some(s.moved(&Isometry::shift(by)))), Some(Isometry::shift(by)))
    }

    fn scale(&self, solid: &Self::Solid, center: Vec3, factor: f64) -> Self::Solid {
        self.moved(solid, |b| self.0.scale(b, center, factor), |f| Fields.scale(f, center, factor), |s| (factor > 0.0).then(|| s.scaled(center, factor)))
    }

    fn rotate(&self, solid: &Self::Solid, origin: Vec3, axis: Vec3, degrees: f64) -> Self::Solid {
        self.carried(solid, self.moved(solid, |b| self.0.rotate(b, origin, axis, degrees), |f| Fields.rotate(f, origin, axis, degrees), |s| Isometry::rotation(origin, axis, degrees).map(|by| s.moved(&by))), Isometry::rotation(origin, axis, degrees))
    }

    fn mirror(&self, solid: &Self::Solid, origin: Vec3, normal: Vec3) -> Self::Solid {
        self.moved(solid, |b| self.0.mirror(b, origin, normal), |f| Fields.mirror(f, origin, normal), |s| Isometry::mirror(origin, normal).map(|by| s.moved(&by)))
    }

    fn compound(&self, solids: &[Self::Solid]) -> Self::Solid {
        let breps: Option<Vec<K::Solid>> = solids.iter().map(|s| s.brep.clone()).collect();
        match breps {
            Some(breps) => {
                let recipes: Option<Vec<FieldSolid>> = solids.iter().map(|s| s.field.clone()).collect();
                let whole = Body::new(Some(self.0.compound(&breps)), recipes.map(|r| Fields.compound(&r)));
                if let Some(meshes) = solids.iter().map(|s| s.mesh.get()).collect::<Option<Vec<_>>>() {
                    let mut all = Mesh::default();
                    meshes.into_iter().for_each(|m| all.append((**m).clone()));
                    let _ = whole.mesh.set(Rc::new(all));
                }
                whole
            }
            // With a field body among them, they group as fields. One that
            // can't be measured is left out; grouping can't report it.
            None => field(Fields.compound(&solids.iter().filter_map(|s| self.as_field(s, "group").ok()).collect::<Vec<_>>())),
        }
    }

    fn tessellate(&self, solid: &Self::Solid, tolerance: f64) -> Result<Mesh> {
        if let Some(sculpt) = &solid.sculpt {
            return Ok(sculpt.mesh(tolerance));
        }
        match (&solid.brep, &solid.field) {
            (Some(b), _) => self.0.tessellate(b, tolerance),
            (None, Some(f)) => Fields.tessellate(f, tolerance),
            (None, None) => unreachable!("a body is B-rep or field"),
        }
    }

    fn face_count(&self, solid: &Self::Solid) -> usize {
        if solid.sculpt.is_some() {
            return 1;
        }
        match (&solid.brep, &solid.field) {
            (Some(b), _) => self.0.face_count(b),
            (None, Some(f)) => Fields.face_count(f),
            (None, None) => 0,
        }
    }

    fn solid_count(&self, solid: &Self::Solid) -> usize {
        solid.brep.as_ref().map_or(1, |b| self.0.solid_count(b))
    }

    fn volume(&self, solid: &Self::Solid) -> f64 {
        if let Some(sculpt) = &solid.sculpt {
            return sculpt.volume();
        }
        match (&solid.brep, &solid.field) {
            (Some(b), _) => self.0.volume(b),
            (None, Some(f)) => Fields.volume(f),
            (None, None) => 0.0,
        }
    }

    fn export_step(&self, solids: &[Self::Solid], path: &Path) -> Result<()> {
        let breps: Option<Vec<K::Solid>> = solids.iter().map(|s| s.brep.clone()).collect();
        match breps {
            Some(breps) => self.0.export_step(&breps, path),
            None => Fields.export_step(&[], path),
        }
    }

    fn import_step(&self, path: &Path) -> Result<Self::Solid> {
        Ok(brep(self.0.import_step(path)?, None))
    }

    fn import_colored(&self, path: &Path) -> Result<(Self::Solid, Vec<Option<[f32; 3]>>)> {
        let (solid, colors) = self.0.import_colored(path)?;
        Ok((brep(solid, None), colors))
    }

    fn save_solid(&self, solid: &Self::Solid, path: &Path) -> Result<()> {
        match &solid.brep {
            Some(b) => self.0.save_solid(b, path),
            None => Err(KernelError::Operation { op: "save", reason: "a field body isn't kept as a B-rep".into() }),
        }
    }

    fn load_solid(&self, path: &Path) -> Result<Self::Solid> {
        Ok(brep(self.0.load_solid(path)?, None))
    }

    fn keep_mesh(&self, solid: &Self::Solid, mesh: &Mesh) {
        let _ = solid.mesh.set(Rc::new(mesh.clone()));
    }

    fn place(&self, solid: &Self::Solid, turn: [[f64; 3]; 3], by: Vec3) -> Self::Solid {
        self.carried(solid, self.moved(solid, |b| self.0.place(b, turn, by), |f| Fields.place(f, turn, by), |s| Some(s.moved(&Isometry { turn, shift: by }))), Some(Isometry { turn, shift: by }))
    }

    fn face_solids(&self, solid: &Self::Solid) -> Vec<Option<u32>> {
        match &solid.brep {
            Some(b) => self.0.face_solids(b),
            None => vec![Some(0); self.face_count(solid)],
        }
    }

    fn mesh_overlap(&self, a: &Mesh, b: &Mesh) -> Result<f64> {
        let shared = || Ok(MeshSolid::new(a)?.boolean(&MeshSolid::new(b)?, BooleanOp::Intersect, true)?.volume().abs());
        shared().map_err(|reason: String| KernelError::Operation { op: "overlap", reason })
    }

    fn bounds(&self, solid: &Self::Solid) -> Result<Option<(Vec3, Vec3)>> {
        if let (Some(_), Some(field)) = (&solid.sculpt, solid.field()) {
            // Turned, its box is only one it lies inside; its mesh knows.
            return Ok(if self.is_level(solid) { field.bounds() } else { fission_kernel::mesh_bounds(&self.fine_mesh(solid)?.positions) });
        }
        match &solid.brep {
            Some(b) => self.0.bounds(b),
            None => Ok(fission_kernel::mesh_bounds(&self.tessellate(solid, SAMPLED_TOLERANCE)?.positions)),
        }
    }

    fn mesh_body(&self, name: &str, anyway: bool, read: &mut dyn FnMut() -> std::result::Result<fission_kernel::Soup, String>) -> Result<(Self::Solid, fission_kernel::MeshReport)> {
        let failed = |reason: String| KernelError::Operation { op: "mesh", reason };
        let sculpt = crate::sculpt::kept(name, read).map_err(failed)?;
        let report = sculpt.report.clone();
        if let Some(why) = report.too_open.as_ref().filter(|_| !anyway) {
            return Err(failed(format!("it is too open to tell inside from outside: {why}")));
        }
        Ok((Body::of_sculpt(PlacedSculpt { sculpt, scale: 1.0, by: Isometry::NONE }), report))
    }

    fn outline(&self, mesh: &Mesh, plane: &Plane, grow: f64) -> Result<Vec<Vec<[f64; 2]>>> {
        crate::outline::outline(mesh, plane, grow).map_err(|reason| KernelError::Operation { op: "outline", reason })
    }

    fn import_parts(&self, path: &Path) -> Result<Vec<Self::Solid>> {
        Ok(self.0.import_parts(path)?.into_iter().map(|part| brep(part, None)).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stand-in B-rep kernel: it only names what was done, and "meshes" a
    /// solid as a 10 mm cube, so a body with no recipe can still be measured.
    struct Named;

    impl Kernel for Named {
        type Solid = String;

        fn extrude(&self, _: &Profile, distance: f64) -> Result<String> {
            Ok(format!("extrude({distance})"))
        }
        fn revolve(&self, _: &Profile, _: Vec3, _: Vec3, degrees: f64) -> Result<String> {
            Ok(format!("revolve({degrees})"))
        }
        fn boolean(&self, a: &String, b: &String, op: BooleanOp) -> Result<String> {
            Ok(format!("{op:?}({a},{b})"))
        }
        fn fillet(&self, s: &String, _: EdgeSelection, _: f64) -> Result<String> {
            Ok(format!("fillet({s})"))
        }
        fn chamfer(&self, s: &String, _: EdgeSelection, _: f64) -> Result<String> {
            Ok(format!("chamfer({s})"))
        }
        fn shell(&self, s: &String, _: f64, _: &[FaceHint]) -> Result<String> {
            Ok(format!("shell({s})"))
        }
        fn draft(&self, s: &String, _: &[FaceHint], _: Vec3, _: Vec3, _: f64) -> Result<String> {
            Ok(format!("draft({s})"))
        }
        fn offset_faces(&self, s: &String, _: &[FaceHint], _: f64) -> Result<String> {
            Ok(format!("offset({s})"))
        }
        fn delete_faces(&self, s: &String, _: &[FaceHint]) -> Result<String> {
            Ok(format!("delete({s})"))
        }
        fn thread(&self, s: &String, _: &FaceHint, _: f64, _: bool) -> Result<String> {
            Ok(format!("thread({s})"))
        }
        fn coil(&self, _: Vec3, _: Vec3, _: Vec3, _: f64, _: f64, _: f64, _: f64, _: bool, _: f64) -> Result<String> {
            Ok("coil".into())
        }
        fn translate(&self, s: &String, _: Vec3) -> String {
            format!("T({s})")
        }
        fn scale(&self, s: &String, _: Vec3, _: f64) -> String {
            format!("S({s})")
        }
        fn rotate(&self, s: &String, _: Vec3, _: Vec3, _: f64) -> String {
            format!("R({s})")
        }
        fn compound(&self, solids: &[String]) -> String {
            format!("[{}]", solids.join(","))
        }
        fn mirror(&self, s: &String, _: Vec3, _: Vec3) -> String {
            format!("M({s})")
        }
        fn tessellate(&self, _: &String, tolerance: f64) -> Result<Mesh> {
            let cube = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [10.0, 10.0]), 10.0).unwrap();
            Ok(crate::mesh::build(&cube, tolerance.max(0.5)))
        }
        fn face_count(&self, _: &String) -> usize {
            6
        }
        fn volume(&self, _: &String) -> f64 {
            -1.0
        }
        fn export_step(&self, solids: &[String], _: &Path) -> Result<()> {
            assert!(!solids.is_empty());
            Ok(())
        }
        fn import_step(&self, _: &Path) -> Result<String> {
            Ok("import".into())
        }
    }

    fn plate() -> Profile {
        Profile::rect(Plane::XY, [0.0, 0.0], [40.0, 30.0])
    }

    fn post() -> Profile {
        Profile::Circle { plane: Plane::XY, center: [20.0, 15.0], radius: 5.0 }
    }

    #[test]
    fn brep_bodies_stay_brep_and_carry_a_recipe() {
        let k = Hybrid(Named);
        let a = k.extrude(&plate(), 4.0).unwrap();
        let b = k.extrude(&post(), 20.0).unwrap();
        let joined = k.boolean(&a, &b, BooleanOp::Union).unwrap();
        assert_eq!(joined.brep.as_deref(), Some("Union(extrude(4),extrude(20))"));
        assert!(!joined.is_field());
        // The wrapped kernel answers for B-rep bodies.
        assert_eq!(k.volume(&joined), -1.0);
        assert!(k.export_step(&[joined.clone()], Path::new("x.step")).is_ok());
        // The recipe is the same solid.
        let exact = 40.0 * 30.0 * 4.0 + std::f64::consts::PI * 25.0 * 16.0;
        let as_field = k.to_field(&joined, 0.0).unwrap();
        assert!(as_field.is_field());
        assert!((k.volume(&as_field) / exact - 1.0).abs() < 2e-3, "{} vs {exact}", k.volume(&as_field));
    }

    #[test]
    fn a_blend_makes_a_field_body_and_fields_spread() {
        let k = Hybrid(Named);
        let a = k.extrude(&plate(), 4.0).unwrap();
        let b = k.extrude(&post(), 20.0).unwrap();
        let sharp = k.to_field(&k.boolean(&a, &b, BooleanOp::Union).unwrap(), 0.0).unwrap();
        let blended = k.blend(&a, &b, BooleanOp::Union, 3.0).unwrap();
        assert!(blended.is_field());
        assert!(k.volume(&blended) > k.volume(&sharp) + 10.0);
        // A B-rep tool cut from a field body: still a field body, exactly cut.
        let hole = k.extrude(&Profile::Circle { plane: Plane::XY, center: [5.0, 5.0], radius: 2.0 }, 4.0).unwrap();
        let cut = k.boolean(&blended, &hole, BooleanOp::Subtract).unwrap();
        assert!(cut.is_field());
        let bored = std::f64::consts::PI * 4.0 * 4.0;
        assert!((k.volume(&blended) - k.volume(&cut) - bored).abs() < 0.02 * bored, "{}", k.volume(&blended) - k.volume(&cut));
        // Moves keep it a field; faces and STEP are refused with a reason.
        assert!(k.translate(&cut, [1.0, 2.0, 3.0]).is_field());
        assert!(k.export_step(&[cut.clone()], Path::new("x.step")).unwrap_err().to_string().contains(".stl"));
        let face = FaceHint { center: [0.0; 3], normal: [0.0, 0.0, 1.0] };
        assert!(k.thread(&cut, &face, 1.0, false).is_err());
        assert!(k.fillet(&cut, EdgeSelection::All, 1.0).unwrap().is_field());
    }

    #[test]
    fn a_body_with_no_recipe_is_measured_from_its_mesh() {
        let k = Hybrid(Named);
        let filleted = k.fillet(&k.extrude(&plate(), 4.0).unwrap(), EdgeSelection::All, 1.0).unwrap();
        assert!(filleted.field.is_none());
        // `Named` meshes everything as a 10 mm cube.
        let f = k.to_field(&filleted, 0.0).unwrap();
        assert!((k.volume(&f) - 1000.0).abs() < 1.0, "{}", k.volume(&f));
        let (lo, hi) = f.field().unwrap().bounds().unwrap();
        assert!(lo.iter().chain(&hi).zip([0.0, 0.0, 0.0, 10.0, 10.0, 10.0]).all(|(a, b)| (a - b).abs() < 1e-4));
    }
}
