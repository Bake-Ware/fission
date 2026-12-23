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

use fission_kernel::{BooleanOp, FaceHint, Isometry, Kernel, KernelError, Mesh, Meshing, Near, Result, SceneReport, SculptFate, Soup, TightSeam, Tree, Vec3};

use crate::fields::{finer, FieldSolid, Fields};
use crate::hybrid::{Hybrid, Solid};
use crate::mesh::Stopped;
use crate::meshbool::{edge_problems, welded, MeshSolid};
use crate::sculpt::{PlacedSculpt, SculptSdf};
use crate::{Edge, Field};

enum Part {
    Field(FieldSolid),
    /// A closed mesh of a B-rep solid, or of what a sharp boolean made.
    Exact(MeshSolid),
}

struct Scene<'a, K: Kernel> {
    kernel: &'a Hybrid<K>,
    how: Meshing<'a>,
    /// What shared nodes were made into, by where they are kept.
    made: Vec<(usize, MeshSolid)>,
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
            // A sculpt's depth is its surface's already.
            Tree::Measured { node, .. } if self.is_sculpt(node) => self.node_field(node)?,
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

    /// Whether a node is a mesh from a file and nothing else.
    fn is_sculpt(&self, tree: &Tree<Solid<K::Solid>>) -> bool {
        match tree {
            Tree::Solid(body) => body.is_sculpt(),
            Tree::Moved { node, .. } | Tree::Beside { node, .. } | Tree::Measured { node, .. } => self.is_sculpt(node),
            Tree::Shared(shared) => self.is_sculpt(&shared.node),
            _ => false,
        }
    }

    /// Whether nothing in a node has to be meshed before it is put together.
    fn only_fields(&self, tree: &Tree<Solid<K::Solid>>) -> bool {
        match tree {
            Tree::Solid(body) => body.brep.is_none() && !body.is_sculpt(),
            Tree::Exact(_) => false,
            Tree::Moved { node, .. } | Tree::Beside { node, .. } => self.only_fields(node),
            Tree::Shared(shared) => self.only_fields(&shared.node),
            Tree::Measured { node, .. } | Tree::Shell { node, .. } => !self.keeps(node),
            Tree::Combine { op, nodes } => {
                let blended = blended(nodes);
                !self.group_keeps(*op, &nodes[..blended]) && nodes[blended..].iter().all(|(n, _)| self.only_fields(n))
            }
            Tree::Shape(_) | Tree::Column(_) | Tree::Section { .. } | Tree::Grow { .. } | Tree::Swell { .. } => true,
        }
    }

    /// Whether a mesh from a file is part of a node's surface and can stay
    /// the mesh it is there, instead of being meshed again from a field.
    pub fn keeps(&self, tree: &Tree<Solid<K::Solid>>) -> bool {
        match tree {
            Tree::Solid(body) => body.is_sculpt(),
            Tree::Moved { node, .. } | Tree::Beside { node, .. } | Tree::Measured { node, .. } | Tree::Shell { node, .. } => self.keeps(node),
            Tree::Shared(shared) => self.keeps(&shared.node),
            Tree::Combine { op, nodes } => {
                let blended = blended(nodes);
                self.group_keeps(*op, &nodes[..blended]) || nodes[blended..].iter().any(|(n, _)| self.keeps(n))
            }
            Tree::Shape(_) | Tree::Exact(_) | Tree::Column(_) | Tree::Section { .. } | Tree::Grow { .. } | Tree::Swell { .. } => false,
        }
    }

    /// The same of nodes put together with blended seams: a cut or an
    /// intersection is made to its first node.
    fn group_keeps(&self, op: BooleanOp, nodes: &[(Tree<Solid<K::Solid>>, f64)]) -> bool {
        let count = if op == BooleanOp::Union { nodes.len() } else { nodes.len().min(1) };
        nodes[..count].iter().any(|(n, _)| self.keeps(n))
    }

    /// The meshes from files that are part of the node's surface, each where
    /// it is.
    fn sculpts(&self, tree: &Tree<Solid<K::Solid>>, by: &Isometry, out: &mut Vec<PlacedSculpt>) -> Result<()> {
        match tree {
            Tree::Solid(body) => {
                if let Some(sculpt) = body.sculpt() {
                    let sculpt = sculpt.moved(by);
                    if !out.iter().any(|s| s.same(&sculpt)) {
                        out.push(sculpt);
                    }
                }
            }
            Tree::Moved { node, by: own } => self.sculpts(node, &own.then(by), out)?,
            Tree::Beside { node, of, side, frame } => self.sculpts(node, &self.beside(of, *side, frame)?.then(by), out)?,
            Tree::Measured { node, .. } | Tree::Shell { node, .. } => self.sculpts(node, by, out)?,
            Tree::Shared(shared) => self.sculpts(&shared.node, by, out)?,
            Tree::Combine { op, nodes } => {
                let count = if *op == BooleanOp::Subtract { 1 } else { nodes.len() };
                for (n, _) in nodes.iter().take(count) {
                    self.sculpts(n, by, out)?;
                }
            }
            _ => {}
        }
        Ok(())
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
            Tree::Shared(shared) if !self.kernel.only_fields(&shared.node) => {
                let at = std::sync::Arc::as_ptr(shared) as usize;
                if let Some((_, solid)) = self.made.iter().find(|(k, _)| *k == at) {
                    return Ok(Part::Exact(solid.clone()));
                }
                let part = self.eval(&shared.node)?;
                if let Part::Exact(solid) = &part {
                    self.made.push((at, solid.clone()));
                }
                part
            }
            Tree::Shared(_) => Part::Field(FieldSolid::new(self.kernel.node_field(tree)?, cell)),
            Tree::Measured { node, .. } if self.kernel.keeps(node) => self.eval(node)?,
            // The outside stays what it is; only the hollow is meshed.
            Tree::Shell { node, thickness } if self.kernel.keeps(node) => {
                if !(*thickness > 0.0 && thickness.is_finite()) {
                    return Err(failed("a shell needs a positive thickness".into()));
                }
                let outside = self.eval(node)?;
                let hollow = self.kernel.node_field(node)?.grown(-thickness);
                self.combine(outside, Part::Field(FieldSolid::new(hollow, cell)), BooleanOp::Subtract)?
            }
            // Only a field can be these, so everything under them is one.
            Tree::Shape(_) | Tree::Column(_) | Tree::Section { .. } | Tree::Measured { .. } | Tree::Shell { .. } | Tree::Grow { .. } | Tree::Swell { .. } => Part::Field(FieldSolid::new(self.kernel.node_field(tree)?, cell)),
            Tree::Combine { op, nodes } => {
                // Up to the last blended seam it can only be a field.
                let blended = blended(nodes);
                let (first, rest) = if blended > 0 && self.kernel.group_keeps(*op, &nodes[..blended]) {
                    (self.blend_kept(*op, &nodes[..blended])?, &nodes[blended..])
                } else if blended > 0 {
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

    /// Nodes put together with blended seams, where a mesh from a file is
    /// among them: that stays as it is, and only what the others add to it,
    /// or take from it, is made as a field and meshed.
    fn blend_kept(&mut self, op: BooleanOp, nodes: &[(Tree<Solid<K::Solid>>, f64)]) -> Result<Part> {
        let whole = self.kernel.node_group(op, nodes)?;
        let (mut kept, mut others) = (Vec::new(), Vec::new());
        for (i, (node, _)) in nodes.iter().enumerate() {
            let stays = if op == BooleanOp::Union { self.kernel.keeps(node) } else { i == 0 };
            if stays { kept.push(node) } else { others.push(self.kernel.node_field(node)?) }
        }
        let fields = kept.iter().map(|n| self.kernel.node_field(n)).collect::<Result<Vec<_>>>()?;
        let base = Field::blended(fields, BooleanOp::Union, 0.0);
        let radius = nodes.iter().skip(1).map(|(_, r)| *r).fold(0.0, f64::max);
        // Two sculpts blended into each other can change anywhere, and an
        // intersection reaches as far as the first node does.
        let near = (kept.len() == 1 && op != BooleanOp::Intersect).then(|| (Field::blended(others, BooleanOp::Union, 0.0), crate::field::ROUND_REACH * radius));
        let first = self.eval(kept[0])?;
        let rest = kept[1..].iter().map(|n| self.eval(n)).collect::<Result<Vec<_>>>()?;
        let first = self.combine_sharp(first, rest, BooleanOp::Union)?;
        let (change, op) = if op == BooleanOp::Union { (whole.added(&base, near), BooleanOp::Union) } else { (whole.taken(&base, near), BooleanOp::Subtract) };
        self.combine(first, Part::Field(FieldSolid::new(change, self.how.cell)), op)
    }

    /// Where the meshes from files in `tree` ended up on its surface.
    fn fate(&self, tree: &Tree<Solid<K::Solid>>, positions: &[Vec3], triangles: &[[u32; 3]]) -> Result<Option<SculptFate>> {
        /// Places looked at on each.
        const PLACES: usize = 20_000;
        /// Nearer than this to where it was, it is still the same triangles.
        const SAME: f64 = 1.5 * LEAST_EDGE;
        /// The scene means the surface to be here if it is solid this far in
        /// and air this far out.
        const HAIR: f64 = 0.02;
        let mut sculpts = Vec::new();
        self.kernel.sculpts(tree, &Isometry::NONE, &mut sculpts)?;
        if sculpts.is_empty() {
            return Ok(None);
        }
        let points: Vec<(Vec3, Vec3)> = sculpts.iter().flat_map(|s| s.places(PLACES)).collect();
        let beside = |by: f64| self.kernel.scene_distance(tree, &points.iter().map(|(p, n)| crate::vector::add_scaled(*p, *n, by)).collect::<Vec<_>>());
        let (inner, outer) = (beside(-HAIR)?, beside(HAIR)?);
        let now = SculptSdf::new(positions, triangles, true).map_err(failed)?;
        let there: Vec<Vec3> = points.iter().zip(inner.iter().zip(&outer)).filter(|(_, (i, o))| **i < 0.0 && **o > 0.0).map(|((p, _), _)| *p).collect();
        let mut off = crate::mesh::par_map(&there, self.how.stop, |p| now.distance(*p).0.abs())?;
        off.sort_unstable_by(f64::total_cmp);
        let share = |n: usize| n as f64 / points.len().max(1) as f64;
        let same = off.partition_point(|d| *d < SAME);
        Ok(Some(SculptFate {
            own: share(same),
            remade: share(off.len() - same),
            changed: share(points.len() - off.len()),
            off: off.last().copied().unwrap_or(0.0),
            mostly_off: off.get(off.len() * 99 / 100).copied().unwrap_or(0.0),
        }))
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
                let ((positions, triangles), steps, cell) = f.surface(self.how.tolerance, (self.how.coarser, self.widest), self.how.stop)?;
                for [p, q] in steps {
                    if let Some((op, radius)) = f.field().jumps_at(p, q) {
                        if !self.report.tight.iter().any(|t| t.op == op && (t.radius - radius).abs() < 1e-9) {
                            self.report.tight.push(TightSeam { op, radius, at: p, node: String::new() });
                        }
                    }
                }
                self.report.fields_meshed += 1;
                self.report.cell = if self.report.cell > 0.0 { self.report.cell.min(cell) } else { cell };
                MeshSolid::from_surface(&positions, &triangles).or_else(|e| {
                    // Where a rough surface is eased its value can jump, and
                    // the mesher leave out a cell.
                    let mended = crate::mend::mend(&Soup { points: positions, triangles }).ok().filter(|m| m.report.holes.iter().all(|h| h.width < 6.0 * cell));
                    mended.and_then(|m| m.solid).ok_or_else(|| failed(format!("the field's mesh: {e}")))
                })
            }
        }
    }
}

/// Edges shorter than this, in mm, are dropped from a scene that keeps a
/// mesh from a file.
const LEAST_EDGE: f64 = 2e-4;

/// How many of a group's nodes, from the first, are put together with a
/// blended seam among them: up to the last of those it can only be a field.
fn blended<S>(nodes: &[(Tree<S>, f64)]) -> usize {
    nodes.iter().skip(1).rposition(|(_, blend)| *blend != 0.0).map_or(0, |i| i + 2)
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
    let mut scene = Scene { kernel, how: Meshing { cell, ..how }, widest: thinnest(tree) / 3f64.sqrt(), made: Vec::new(), report: SceneReport::default() };
    let whole = scene.eval(tree)?;
    let mut solid = scene.as_exact(whole)?;
    // Cutting a fine mesh leaves edges so short that a file's rounding would
    // fold their triangles over.
    if how.careful && kernel.keeps(tree) {
        solid = solid.without_short_edges(LEAST_EDGE);
    }
    let (solid, specks) = solid.without_specks();
    if (how.stop)() {
        return Err(KernelError::Stopped);
    }
    let (positions, triangles) = solid.triangles();
    if triangles.is_empty() {
        return Err(failed("the scene came out empty".into()));
    }
    let fate = if how.careful { scene.fate(tree, &positions, &triangles)? } else { None };
    let mut report = scene.report;
    report.sculpt = fate;
    report.specks = specks;
    report.pieces = solid.pieces();
    report.hollows = report.pieces - solid.bodies().min(report.pieces);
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

    /// A ball with lumps finer than any cell here, as from a file.
    fn lumpy(k: &K, name: &str) -> Solid<FieldSolid> {
        let mut soup = crate::mend::tests::soup(&Field::sphere([0.0; 3], 20.0), 0.5);
        for p in &mut soup.points {
            let s = 1.0 + 0.008 * ((p[0] * 2.3).sin() * (p[1] * 2.7).cos() + (p[2] * 3.1).sin());
            *p = p.map(|c| c * s);
        }
        k.mesh_body(name, false, &mut || Ok(soup.clone())).unwrap().0
    }

    fn box_at(center: Vec3, size: Vec3) -> Tree<Solid<FieldSolid>> {
        Tree::Shape(Shape::Box { center, size, round: 0.0 })
    }

    /// How far the mesh's corners are off the surface the scene means: the
    /// worst, and all but the worst two hundredths.
    fn worst(k: &K, tree: &Tree<Solid<FieldSolid>>, mesh: &Mesh) -> (f64, f64) {
        let points: Vec<Vec3> = mesh.positions.iter().map(|p| p.map(f64::from)).collect();
        let mut off: Vec<f64> = k.scene_distance(tree, &points).unwrap().into_iter().map(f64::abs).collect();
        off.sort_by(f64::total_cmp);
        (off[off.len() - 1], off[off.len() * 98 / 100])
    }

    #[test]
    fn a_hollowed_sculpt_keeps_its_own_outside_and_a_true_wall() {
        let k = Hybrid(Fields);
        let sculpt = lumpy(&k, "hollow");
        let placed = k.rotate(&k.scale(&k.translate(&sculpt, [3.0, 0.0, 0.0]), [0.0; 3], 1.5), [0.0; 3], [1.0, 0.0, 0.0], 30.0);
        for node in [Tree::Solid(placed.clone()), Tree::Measured { node: Box::new(Tree::Solid(placed.clone())), cell: 0.8 }.shared()] {
            let tree = Tree::Shell { node: Box::new(node), thickness: 2.0 };
            let (mesh, report) = k.mesh_scene(&tree, 0.01, 0.6).unwrap();
            assert!(report.closed && (report.pieces, report.hollows) == (2, 1), "{report:?}");
            let fate = report.sculpt.unwrap();
            assert!(fate.own == 1.0 && fate.off < 5e-5, "{fate:?}");
            assert!(fate.line().contains("kept, with the file's own triangles, nowhere off"), "{}", fate.line());
            // The hollow's wall is 2 mm from the outside, everywhere.
            let points: Vec<Vec3> = mesh.positions.iter().map(|p| p.map(f64::from)).collect();
            let deep: Vec<f64> = k.scene_distance(&Tree::Solid(placed.clone()), &points).unwrap().into_iter().filter(|d| *d < -0.1).collect();
            assert!(deep.len() > 5000 && deep.iter().all(|d| (d + 2.0).abs() < 0.1), "{:?}", deep.iter().map(|d| (d + 2.0).abs()).fold(0.0, f64::max));
        }
    }

    #[test]
    fn only_what_a_blend_changes_is_meshed_again() {
        let k = Hybrid(Fields);
        let sculpt = Tree::Solid(lumpy(&k, "blend"));
        let post = |r: f64| (Tree::Shape(Shape::Capsule { a: [0.0; 3], b: [0.0, 0.0, 35.0], radius: 4.0, end_radius: 0.0 }), r);
        for (op, share) in [(BooleanOp::Union, 0.1), (BooleanOp::Subtract, 0.1)] {
            let tree = Tree::Combine { op, nodes: vec![(sculpt.clone(), 0.0), post(2.0)] };
            let (mesh, report) = k.mesh_scene(&tree, 0.01, 0.4).unwrap();
            let fate = report.sculpt.unwrap();
            assert!(report.closed && report.pieces == 1, "{op:?}: {report:?}");
            assert!(fate.own > 1.0 - share && fate.off < 0.05, "{op:?}: {fate:?}");
            let off = worst(&k, &tree, &mesh);
            assert!(off.0 < 0.2 && off.1 < 0.03, "{op:?}: {off:?}");
            // The same thing made as a field from end to end encloses as much.
            let field = Tree::Combine { op, nodes: vec![(Tree::Grow { node: Box::new(sculpt.clone()), by: 0.0 }, 0.0), post(2.0)] };
            let whole = k.mesh_scene(&field, 0.01, 0.6).unwrap().0;
            assert!((whole.volume / mesh.volume - 1.0).abs() < 2e-3, "{op:?}: {} {}", whole.volume, mesh.volume);
        }
        // Rounded where it is cut flat.
        let tree = Tree::Combine { op: BooleanOp::Intersect, nodes: vec![(sculpt.clone(), 0.0), (box_at([0.0, 0.0, 20.0], [60.0, 60.0, 40.0]), 1.5)] };
        let (mesh, report) = k.mesh_scene(&tree, 0.01, 0.5).unwrap();
        let fate = report.sculpt.unwrap();
        assert!(report.closed && report.pieces == 1 && fate.own > 0.4 && fate.changed > 0.4 && fate.off < 0.05, "{report:?}");
        let off = worst(&k, &tree, &mesh);
        assert!(off.0 < 0.25 && off.1 < 0.04, "{off:?}");
    }

    #[test]
    fn a_sharp_cut_leaves_the_rest_and_growing_leaves_nothing() {
        let k = Hybrid(Fields);
        let sculpt = Tree::Solid(lumpy(&k, "cut"));
        let half = Tree::Combine { op: BooleanOp::Subtract, nodes: vec![(sculpt.clone(), 0.0), (box_at([20.0, 0.0, 0.0], [40.0, 60.0, 60.0]), 0.0)] };
        let (_, report) = k.mesh_scene(&half, 0.01, 0.5).unwrap();
        let fate = report.sculpt.unwrap();
        assert!(report.closed && fate.remade == 0.0 && (fate.own - 0.5).abs() < 0.02, "{fate:?}");
        assert!(fate.line().ends_with("50% of the sculpt's surface was cut or covered"), "{}", fate.line());
        // Hollowed after that, the cut face gets a wall too.
        let (_, report) = k.mesh_scene(&Tree::Shell { node: Box::new(half), thickness: 2.0 }, 0.01, 0.5).unwrap();
        assert!(report.closed && report.hollows == 1 && report.sculpt.unwrap().remade == 0.0);
        let grown = Tree::Grow { node: Box::new(sculpt.clone()), by: 1.0 };
        assert!(k.mesh_scene(&grown, 0.01, 0.5).unwrap().1.sculpt.is_none());
        // Kept out of a block: a clearance round it, true to the sculpt.
        let block = Tree::Combine { op: BooleanOp::Subtract, nodes: vec![(box_at([0.0, 0.0, -15.0], [50.0, 50.0, 30.0]), 0.0), (grown.clone(), 0.0)] };
        let (mesh, _) = k.mesh_scene(&block, 0.01, 0.5).unwrap();
        let points: Vec<Vec3> = mesh.positions.iter().map(|p| p.map(f64::from)).collect();
        let nearest = k.scene_distance(&sculpt, &points).unwrap().into_iter().fold(f64::INFINITY, f64::min);
        assert!((nearest - 1.0).abs() < 0.1, "{nearest}");
    }

    #[test]
    fn a_mesh_too_open_makes_no_body_unless_asked_for() {
        let k = Hybrid(Fields);
        let mut half = crate::mend::tests::soup(&Field::sphere([0.0; 3], 10.0), 1.0);
        half.triangles.retain(|t| half.points[t[0] as usize][2] < -8.0);
        let Err(e) = k.mesh_body("open", false, &mut || Ok(half.clone())) else { panic!("the cap of a ball was taken for a solid") };
        assert!(e.to_string().contains("too open to tell inside from outside") && e.to_string().contains("mm wide"), "{e}");
        // It is kept, so it isn't read again.
        let (body, report) = k.mesh_body("open", true, &mut || panic!("read twice")).unwrap();
        assert!(!report.trusted() && (k.volume(&body) / 117.3 - 1.0).abs() < 0.3, "{}", k.volume(&body));
        let (lo, hi) = k.bounds(&k.scale(&body, [0.0; 3], 2.0)).unwrap().unwrap();
        assert!((lo[2] + 20.0).abs() < 0.1 && (hi[2] + 16.0).abs() < 2.1, "{lo:?} {hi:?}");
    }
}
