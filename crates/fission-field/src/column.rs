//! Outlines of a scene's nodes, seen along a direction, as straight-sided
//! solids: what makes room for a part that is put in from that side. And how
//! far a node reaches along a direction, which such a solid ends by.
//!
//! Both are measured on meshes fine enough to measure from
//! ([`crate::SAMPLED_TOLERANCE`]), one body at a time, and a body keeps its
//! outlines, so moving bodies about costs little.

use fission_kernel::{rounded_rect, BooleanOp, Column, End, Isometry, Kernel, KernelError, Mesh, Outline, Plane, Profile, Result, Seg2, Shape, Tree, Vec3};

use crate::fields::FieldSolid;
use crate::hybrid::{Hybrid, Solid};
use crate::outline::{self, Loops};
use crate::{Field, SAMPLED_TOLERANCE};

/// Past everything, in mm: beyond any scene that can be printed.
const FAR: f64 = 1000.0;

fn failed(reason: String) -> KernelError {
    KernelError::Operation { op: "scene", reason }
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// How far a mesh reaches along `dir`.
fn reach_of(mesh: &Mesh, dir: Vec3) -> (f64, f64) {
    let along = |p: &[f32; 3]| dot(p.map(f64::from), dir);
    mesh.positions.iter().map(along).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)))
}

/// `dir` as it was before `by`.
fn back(by: &Isometry, dir: Vec3) -> Vec3 {
    std::array::from_fn(|k| (0..3).map(|r| by.turn[r][k] * dir[r]).sum())
}

impl<K: Kernel> Hybrid<K> {
    /// A shape as a B-rep solid's mesh. None for one that has no such solid
    /// here (rounded, or a ball).
    pub(crate) fn exact_shape(&self, shape: &Shape, tolerance: f64) -> Result<Option<Mesh>> {
        shape.check().map_err(failed)?;
        let solid = match shape {
            Shape::Extrude { profile, distance, round: 0.0 } => self.0.extrude(profile, *distance)?,
            Shape::Revolve { profile, origin, axis, degrees, round: 0.0 } => self.0.revolve(profile, *origin, *axis, *degrees)?,
            Shape::Box { center, size, round: 0.0 } => {
                let low = |k: usize| center[k] - size[k] / 2.0;
                let plane = Plane { origin: [0.0, 0.0, low(2)], ..Plane::XY };
                self.0.extrude(&Profile::rect(plane, [low(0), low(1)], [low(0) + size[0], low(1) + size[1]]), size[2])?
            }
            _ => return Ok(None),
        };
        self.0.tessellate(&solid, tolerance).map(Some)
    }

    /// Anything that isn't a body, or bodies put together, as a mesh to
    /// measure.
    fn measured_mesh(&self, tree: &Tree<Solid<K::Solid>>) -> Result<Mesh> {
        if let Tree::Shape(shape) | Tree::Exact(shape) = tree {
            if let Some(mesh) = self.exact_shape(shape, SAMPLED_TOLERANCE)? {
                return Ok(mesh);
            }
        }
        Ok((*FieldSolid::new(self.node_field(tree)?, 0.0).mesh(0.1)).clone())
    }

    /// How far a node reaches along `dir` (a unit vector), from the origin.
    pub(crate) fn reach(&self, tree: &Tree<Solid<K::Solid>>, dir: Vec3) -> Result<(f64, f64)> {
        let (lo, hi) = match tree {
            Tree::Solid(body) => reach_of(&*self.fine_mesh(body)?, dir),
            Tree::Moved { node, by } => {
                let shift = dot(by.shift, dir);
                let (lo, hi) = self.reach(node, back(by, dir))?;
                (lo + shift, hi + shift)
            }
            Tree::Beside { node, of, side, frame } => {
                let by = self.beside(of, *side, frame)?;
                let shift = dot(by.shift, dir);
                let (lo, hi) = self.reach(node, back(&by, dir))?;
                (lo + shift, hi + shift)
            }
            Tree::Combine { op: BooleanOp::Union, nodes } if nodes.iter().skip(1).all(|(_, blend)| *blend == 0.0) => {
                let mut all = (f64::INFINITY, f64::NEG_INFINITY);
                for (node, _) in nodes {
                    let (lo, hi) = self.reach(node, dir)?;
                    all = (all.0.min(lo), all.1.max(hi));
                }
                all
            }
            Tree::Shared(shared) => self.reach(&shared.node, dir)?,
            Tree::Measured { node, .. } => self.reach(node, dir)?,
            Tree::Grow { node, by } if *by >= 0.0 => {
                let (lo, hi) = self.reach(node, dir)?;
                (lo - by, hi + by)
            }
            other => reach_of(&self.measured_mesh(other)?, dir),
        };
        if lo > hi {
            return Err(failed("there is nothing in it to measure".into()));
        }
        Ok((lo, hi))
    }

    /// Where a [`Tree::Beside`] puts its node.
    pub(crate) fn beside(&self, of: &Tree<Solid<K::Solid>>, side: Vec3, frame: &Isometry) -> Result<Isometry> {
        let mut at = [0.0; 3];
        for k in 0..3 {
            let axis: Vec3 = std::array::from_fn(|r| frame.turn[r][k]);
            let (lo, hi) = self.reach(of, axis)?;
            let on = (lo + hi) / 2.0 + side[k] * (hi - lo) / 2.0 + frame.shift[k];
            at = std::array::from_fn(|r| at[r] + axis[r] * on);
        }
        Ok(Isometry { turn: frame.turn, shift: at })
    }

    /// A node's outlines on the plane through the origin that `x` and `y`
    /// span, one or more to a body; they may overlap.
    fn outlines(&self, tree: &Tree<Solid<K::Solid>>, x: Vec3, y: Vec3, out: &mut Loops) -> Result<()> {
        let flat = |mesh: &Mesh, x: Vec3, y: Vec3| -> Result<Loops> {
            let normal = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
            outline::silhouette(mesh, &Plane { origin: [0.0; 3], normal, x_dir: x }).map_err(failed)
        };
        match tree {
            Tree::Solid(body) => {
                let same = |a: &[Vec3; 2]| (0..3).all(|k| (a[0][k] - x[k]).abs() < 1e-9 && (a[1][k] - y[k]).abs() < 1e-9);
                if let Some((_, loops)) = body.outlines.borrow().iter().find(|(axes, _)| same(axes)) {
                    out.extend(loops.iter().cloned());
                    return Ok(());
                }
                let loops = flat(&*self.fine_mesh(body)?, x, y)?;
                let mut kept = body.outlines.borrow_mut();
                // A part turned about on screen leaves one for each angle.
                if kept.len() >= 8 {
                    kept.remove(0);
                }
                kept.push(([x, y], loops.clone()));
                out.extend(loops);
            }
            Tree::Shared(shared) => self.outlines(&shared.node, x, y, out)?,
            Tree::Measured { node, .. } => self.outlines(node, x, y, out)?,
            Tree::Moved { node, by } => self.outlines_moved(node, by, x, y, out)?,
            Tree::Beside { node, of, side, frame } => self.outlines_moved(node, &self.beside(of, *side, frame)?, x, y, out)?,
            Tree::Combine { op: BooleanOp::Union, nodes } if nodes.iter().skip(1).all(|(_, blend)| *blend == 0.0) => {
                for (node, _) in nodes {
                    self.outlines(node, x, y, out)?;
                }
            }
            other => out.extend(flat(&self.measured_mesh(other)?, x, y)?),
        }
        Ok(())
    }

    fn outlines_moved(&self, node: &Tree<Solid<K::Solid>>, by: &Isometry, x: Vec3, y: Vec3, out: &mut Loops) -> Result<()> {
        let mut own = Loops::new();
        self.outlines(node, back(by, x), back(by, y), &mut own)?;
        let shift = [dot(by.shift, x), dot(by.shift, y)];
        out.extend(own.into_iter().map(|l| l.into_iter().map(|p| [p[0] + shift[0], p[1] + shift[1]]).collect::<Vec<_>>()));
        Ok(())
    }

    fn end(&self, end: &End<Solid<K::Solid>>, along: Vec3, (lo, hi): (f64, f64), past: f64) -> Result<f64> {
        Ok(match end {
            End::Bottom(by) => lo + by,
            End::Top(by) => hi + by,
            End::BottomOf(node, by) => self.reach(node, along)?.0 + by,
            End::TopOf(node, by) => self.reach(node, along)?.1 + by,
            End::At(at) => *at,
            End::Past => past,
        })
    }

    /// See [`Column`].
    pub(crate) fn column(&self, c: &Column<Solid<K::Solid>>) -> Result<Field> {
        let frame = Isometry::frame([0.0; 3], c.along, c.across).ok_or_else(|| failed("a column needs a direction to run in".into()))?;
        let [x, y, z]: [Vec3; 3] = std::array::from_fn(|k| std::array::from_fn(|r| frame.turn[r][k]));
        if !(c.grow.is_finite() && c.round >= 0.0 && c.round.is_finite()) {
            return Err(failed("a column's corners can't be rounded by a negative radius".into()));
        }
        // Its own reach is only needed for ends that count from it.
        let own = |e: &End<_>| matches!(e, End::Bottom(_) | End::Top(_));
        let reach = if own(&c.from) || own(&c.to) || c.through.as_ref().is_some_and(own) { self.reach(&c.node, z)? } else { (0.0, 0.0) };
        let (mut lo, mut hi) = (self.end(&c.from, z, reach, -FAR)?, self.end(&c.to, z, reach, FAR)?);
        if let Some(at) = &c.through {
            let at = self.end(at, z, reach, lo)?;
            (lo, hi) = (lo.min(at), hi.max(at));
        }
        if !(hi - lo > 1e-6) {
            return Ok(Field::empty());
        }
        let mut loops = Loops::new();
        self.outlines(&c.node, x, y, &mut loops)?;
        let plane = Plane { origin: z.map(|n| n * lo), normal: z, x_dir: x };
        let mut rings: Vec<Vec<Seg2>> = match c.outline {
            Outline::Close(close) => outline::shaped(&loops, close.max(0.0), c.grow, c.round)
                .map_err(failed)?
                .iter()
                .map(|l| (0..l.len()).map(|i| Seg2::Line(l[i], l[(i + 1) % l.len()])).collect())
                .collect(),
            Outline::Box => vec![rounded_rect(outline::boxed(&loops, c.grow, c.round).map_err(failed)?, c.round)],
        };
        let outer = rings.remove(0);
        Field::extrude(&Profile::Region { plane, outer, holes: rings }, hi - lo).map_err(failed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Fields;

    type K = Hybrid<Fields>;
    type T = Tree<Solid<FieldSolid>>;

    fn block(center: Vec3, size: Vec3) -> T {
        Tree::Shape(Shape::Box { center, size, round: 0.0 })
    }

    fn column(node: T, outline: Outline, grow: f64, round: f64) -> Column<Solid<FieldSolid>> {
        Column { node, along: [0.0, 0.0, 1.0], across: None, from: End::Bottom(-1.0), to: End::Top(1.0), through: None, grow, outline, round }
    }

    /// The nearest a point gets to the surface from inside, over the corners
    /// of the box between `lo` and `hi`.
    fn room(k: &K, tree: &T, lo: Vec3, hi: Vec3) -> f64 {
        let corners: Vec<Vec3> = (0..8).map(|i| std::array::from_fn(|k| if i >> k & 1 == 0 { lo[k] } else { hi[k] })).collect();
        k.scene_distance(tree, &corners).unwrap().into_iter().map(|d| -d).fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_column_clears_what_it_is_drawn_round() {
        let k = Hybrid(Fields);
        // Two blocks, one hanging over the other's side.
        let two = || Tree::Combine { op: BooleanOp::Union, nodes: vec![(block([0.0, 0.0, 5.0], [20.0, 10.0, 10.0]), 0.0), (block([10.0, 8.0, 20.0], [10.0, 20.0, 2.0]), 0.0)] };
        for outline in [Outline::Box, Outline::Close(0.0), Outline::Close(4.0)] {
            for (grow, round) in [(0.5, 0.0), (0.5, 4.0), (3.0, 1.0)] {
                let c = Tree::Column(Box::new(column(two(), outline, grow, round)));
                // All corners get what the worst of them needs.
                let slack = if outline == Outline::Box || round <= grow { 0.05 } else { 0.5 };
                let least = room(&k, &c, [-10.0, -5.0, 0.0], [10.0, 5.0, 21.0]).min(room(&k, &c, [5.0, -2.0, 0.0], [15.0, 18.0, 21.0]));
                assert!(least > grow.min(1.0) - 1e-3 && least < grow.min(1.0) + slack, "{outline:?} {grow} {round}: {least}");
            }
        }
        // Its ends, stretched to a height, and turned about.
        let mut c = column(two(), Outline::Close(0.0), 0.0, 0.0);
        c.through = Some(End::At(40.0));
        let c = Tree::Column(Box::new(c));
        let (lo, hi) = k.reach(&c, [0.0, 0.0, 1.0]).unwrap();
        assert!((lo + 1.0).abs() < 0.02 && (hi - 40.0).abs() < 0.02, "{lo} {hi}");
        let turn = Isometry::rotation([0.0; 3], [1.0, 0.0, 0.0], 90.0).unwrap();
        let mut side = column(Tree::Moved { node: Box::new(two()), by: turn }, Outline::Box, 0.0, 0.0);
        side.along = [0.0, -1.0, 0.0];
        let (lo, hi) = k.reach(&Tree::Column(Box::new(side)), [0.0, 0.0, 1.0]).unwrap();
        assert!((lo + 5.0).abs() < 0.02 && (hi - 18.0).abs() < 0.02, "{lo} {hi}");
    }

    #[test]
    fn a_box_only_grows_for_corners_that_are_in_the_way() {
        // A disc never reaches its rectangle's corners; a square fills them.
        let disc: Vec<[f64; 2]> = (0..64).map(|i| (f64::from(i) * std::f64::consts::TAU / 64.0).sin_cos()).map(|(s, c)| [10.0 * c, 10.0 * s]).collect();
        let square = vec![[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]];
        let wide = |l: &Vec<[f64; 2]>| outline::boxed(std::slice::from_ref(l), 0.5, 5.0).unwrap()[1][0];
        assert!((wide(&disc) - 10.5).abs() < 1e-3);
        assert!((wide(&square) - (15.0 - 4.5 * std::f64::consts::FRAC_1_SQRT_2)).abs() < 1e-3, "{}", wide(&square));
    }

    #[test]
    fn a_node_can_stand_at_the_corner_of_the_box_round_another() {
        let k = Hybrid(Fields);
        let frame = Isometry::shift([-2.0, 1.0, 0.0]);
        let peg = Tree::Beside { node: Box::new(block([0.0; 3], [1.0; 3])), of: Box::new(block([5.0, 5.0, 5.0], [10.0, 20.0, 4.0])), side: [1.0, -1.0, 0.0], frame };
        let d = k.scene_distance(&peg, &[[8.0, -4.0, 5.0]]).unwrap()[0];
        assert!((d + 0.5).abs() < 0.02, "{d}");
        let (mesh, _) = k.mesh_scene(&peg, 0.01, 0.2).unwrap();
        assert!((mesh.volume - 1.0).abs() < 0.02);
    }

    #[test]
    fn an_exact_shape_cuts_on_meshes() {
        let k = Hybrid(Fields);
        let ball = Tree::Shape(Shape::Sphere { center: [0.0; 3], radius: 10.0 });
        let slab = Tree::Exact(Shape::Box { center: [0.0, 0.0, 10.0], size: [40.0, 40.0, 20.0], round: 0.0 });
        let (mesh, report) = k.mesh_scene(&Tree::Combine { op: BooleanOp::Subtract, nodes: vec![(ball, 0.0), (slab, 0.0)] }, 0.01, 0.5).unwrap();
        assert!(report.mesh_booleans == 1 && report.closed);
        assert!(mesh.positions.iter().all(|p| p[2] <= 1e-6));
        let round = Tree::Exact(Shape::Sphere { center: [0.0; 3], radius: 1.0 });
        assert!(k.mesh_scene(&round, 0.01, 0.5).unwrap_err().to_string().contains("exactly"));
    }
}
