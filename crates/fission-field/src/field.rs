//! The field tree: solids and operations as one distance function.

use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};
use std::sync::Arc;

use fission_kernel::{BooleanOp, FaceHint, Isometry, Mesh, Profile, Vec3};

use crate::organic::{ellipsoid, Tube};
use crate::profile::Shape2;
use crate::sampled::MeshSdf;

/// How two surfaces meet where an operation joins them.
///
/// `Round(r)` is a true fillet of radius `r` where the surfaces are square to
/// each other, and leaves both untouched further than `r` from where they
/// meet. `Chamfer(c)` cuts straight across, `c` back along each surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Edge {
    Sharp,
    Round(f64),
    Chamfer(f64),
}

impl Edge {
    fn scaled(self, by: f64) -> Edge {
        match self {
            Edge::Sharp => Edge::Sharp,
            Edge::Round(r) => Edge::Round(r * by),
            Edge::Chamfer(c) => Edge::Chamfer(c * by),
        }
    }

    fn size(self) -> f64 {
        match self {
            Edge::Sharp => 0.0,
            Edge::Round(r) | Edge::Chamfer(r) => r,
        }
    }

    fn or_sharp(self) -> Edge {
        match self {
            Edge::Round(r) | Edge::Chamfer(r) if r <= 0.0 => Edge::Sharp,
            other => other,
        }
    }
}

/// A solid as a signed distance function: negative inside, zero on the
/// surface, positive outside, in mm. Cheap to clone.
#[derive(Clone)]
pub struct Field(Arc<Built>);

struct Built {
    node: Node,
    /// See [`Field::bounds`].
    bounds: Box3,
    /// A box no nearer than which the value ever reads, for passing over
    /// what is far off (none: no such promise).
    reach: Box3,
    /// See [`Field::steepness`].
    steepness: f64,
}

enum Node {
    Empty,
    /// A profile pushed from `lo` to `hi` along its plane's normal.
    Extrude { frame: Frame, shape: Shape2, lo: f64, hi: f64, rim: Edge },
    /// A profile turned about an axis lying in its plane.
    Revolve { turn: Turn, shape: Shape2 },
    Bool { a: Field, b: Field, op: BooleanOp, edge: Edge },
    /// `a` hollowed to a wall `thickness` thick, open through the planes of `open`.
    Shell { a: Field, thickness: f64, open: Vec<(Vec3, Vec3)> },
    /// `a` moved: a point here is `a`'s point `back`, and distances scale by `scale`.
    Moved { a: Field, back: Affine, there: Affine, scale: f64 },
    /// A triangle mesh's distance: what a B-rep body with no recipe becomes.
    /// The mesh is within `off` of the surface it stands for.
    Sampled { mesh: Arc<MeshSdf>, off: f64 },
    /// `a` grown by `by` (shrunk, when negative).
    Grow { a: Field, by: f64 },
    /// `a` grown by `by` where it touches `near`, less further off, and by
    /// nothing from `reach` away.
    Swell { a: Field, near: Field, by: f64, reach: f64 },
    Sphere { center: Vec3, radius: f64 },
    /// A rod from `a` to `b` with ball ends, radius `ra` at `a` and `rb` at
    /// `b`, the two balls' common tangent cone between them.
    RoundCone { a: Vec3, b: Vec3, ra: f64, rb: f64 },
    /// An axis-aligned box, `half` its half-size, edges rounded by `round`.
    Cuboid { center: Vec3, half: Vec3, round: f64 },
    Ellipsoid { center: Vec3, radii: Vec3 },
    Tube(Arc<Tube>),
}

/// A sketch plane's axes.
#[derive(Clone, Copy)]
struct Frame {
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    n: Vec3,
}

/// A revolve's axis and where its profile's plane sits round it.
#[derive(Clone, Copy)]
struct Turn {
    origin: Vec3,
    axis: Vec3,
    /// Out from the axis, in the profile's plane, on the profile's side.
    out: Vec3,
    /// The way a positive angle carries `out`.
    along: Vec3,
    frame: Frame,
    /// How far round, in radians (signed); a full turn has no end caps.
    sweep: f64,
}

#[derive(Clone, Copy)]
struct Affine {
    m: [[f64; 3]; 3],
    b: Vec3,
}

impl Affine {
    fn apply(&self, p: Vec3) -> Vec3 {
        std::array::from_fn(|i| self.m[i][0] * p[0] + self.m[i][1] * p[1] + self.m[i][2] * p[2] + self.b[i])
    }
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(v: Vec3) -> Option<Vec3> {
    let len = dot(v, v).sqrt();
    (len > 1e-12).then(|| v.map(|x| x / len))
}

fn add_scaled(a: Vec3, b: Vec3, s: f64) -> Vec3 {
    [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s]
}

impl Frame {
    fn of(profile: &Profile) -> Result<Frame, String> {
        let plane = profile.plane();
        let n = unit(plane.normal).ok_or("the profile's plane has no normal")?;
        let x = unit(plane.x_dir).ok_or("the profile's plane has no x direction")?;
        Ok(Frame { origin: plane.origin, x, y: cross(n, x), n })
    }

    fn local(&self, p: Vec3) -> Vec3 {
        let v = sub(p, self.origin);
        [dot(v, self.x), dot(v, self.y), dot(v, self.n)]
    }

    fn world(&self, p: Vec3) -> Vec3 {
        std::array::from_fn(|k| self.origin[k] + self.x[k] * p[0] + self.y[k] * p[1] + self.n[k] * p[2])
    }
}

/// Two distances met as an intersection (both must be negative to be
/// inside), where their surfaces are known to be square to each other: an
/// extrusion's side and its end.
fn meet(a: f64, b: f64, edge: Edge) -> f64 {
    match edge {
        Edge::Sharp => a.max(b),
        Edge::Round(r) => (-r).min(a.max(b)) + (a + r).max(0.0).hypot((b + r).max(0.0)),
        Edge::Chamfer(c) => a.max(b).max((a + b + c) * FRAC_1_SQRT_2),
    }
}

/// The intersection of two solids at `p`, each given as its field, the sign
/// that makes it the solid wanted (-1: its complement) and its signed value
/// at `p`, with the edge between them eased.
///
/// Rounding an edge by `r` keeps what a ball of radius `r` can reach from
/// inside: the result is every point within `r` of somewhere `r` deep under
/// both surfaces. So take the ball that touches the nearer surface behind
/// `p`. If it is clear of the other surface, there is no edge between the two
/// here (faces level with each other, or one solid's edge lying on the
/// other's face) and nothing changes. If not, the ball has to back off along
/// the first surface until it touches both, and `p` is measured from there.
fn ease(p: Vec3, a: (&Field, f64, f64), b: (&Field, f64, f64), edge: Edge) -> f64 {
    let sharp = a.2.max(b.2);
    let size = match edge {
        Edge::Sharp => return sharp,
        Edge::Round(r) | Edge::Chamfer(r) => r,
    };
    // Easing only takes away from the sharp result, within `size` of both
    // surfaces: outside it already, or deeper than that under either, the
    // sharp value says all that is needed.
    if sharp > 0.0 || a.2 <= -size || b.2 <= -size {
        return sharp;
    }
    let (near, far) = if a.2 >= b.2 { (a, b) } else { (b, a) };
    let Some(out) = unit(near.0.slope(p, near.1 * near.2)).map(|g| g.map(|x| x * near.1)) else { return sharp };
    let behind = add_scaled(p, out, -(near.2 + size));
    let other = far.1 * far.0.eval(behind);
    if other <= -size {
        return sharp;
    }
    sharp.max(match edge {
        Edge::Round(r) => match touching_both(p, behind, near, far, r) {
            Some(center) => fission_kernel::dist(p, center) - r,
            // No such place found: as if the two were square to each other.
            None => (near.2 + r).hypot(other + r) - r,
        },
        _ => near.2.max((near.2 + other + size) * FRAC_1_SQRT_2),
    })
}

/// The point nearest `p` that is `r` deep under both surfaces at once (where
/// a ball rounding the edge between them sits), starting the search from
/// `from`. Each step treats both surfaces as flat where it stands, which
/// lands exactly for flat ones and closes in fast on curved ones.
fn touching_both(p: Vec3, from: Vec3, a: (&Field, f64, f64), b: (&Field, f64, f64), r: f64) -> Option<Vec3> {
    let mut c = from;
    for _ in 0..6 {
        let (xa, xb) = (a.1 * a.0.eval(c), b.1 * b.0.eval(c));
        let (ga, gb) = (a.0.slope(c, a.1 * xa).map(|g| g * a.1), b.0.slope(c, b.1 * xb).map(|g| g * b.1));
        // The nearest point lies straight out from `p` along the two slopes:
        // c' = p + s·ga + t·gb, with both depths -r at c'.
        let (aa, ab, bb) = (dot(ga, ga), dot(ga, gb), dot(gb, gb));
        let det = aa * bb - ab * ab;
        if !(det > 1e-6 * aa * bb) {
            return None;
        }
        let to_p = sub(p, c);
        let (ra, rb) = (-r - xa - dot(ga, to_p), -r - xb - dot(gb, to_p));
        let (s, t) = ((ra * bb - rb * ab) / det, (rb * aa - ra * ab) / det);
        let next = add_scaled(add_scaled(p, ga, s), gb, t);
        let moved = fission_kernel::dist(next, c);
        c = next;
        if moved < 1e-5 * r {
            return Some(c);
        }
        if !moved.is_finite() || moved > 1e3 * r {
            return None;
        }
    }
    // Close enough to both depths, or not a place at all.
    let off = (a.1 * a.0.eval(c) + r).abs().max((b.1 * b.0.eval(c) + r).abs());
    (off < 0.02 * r).then_some(c)
}

/// [`ease`] for [`Field::guard`]: from guards of the two solids, a guard of
/// their eased intersection. Easing only takes away what is inside both and
/// within `reach` of both surfaces, so anywhere else the sharp guard stands;
/// in there, nothing is promised.
fn eased_guard(x: f64, y: f64, reach: f64) -> f64 {
    let sharp = x.max(y);
    if sharp > 0.0 {
        return sharp;
    }
    -(-sharp).min(-x.min(y) - reach).max(0.0)
}

/// Exact distance to a rod from `a` to `b` with ball ends of radius `ra` and
/// `rb`, whose sides are the cone tangent to both balls (neither ball inside
/// the other). After Inigo Quilez's round cone.
pub(crate) fn round_cone(p: Vec3, a: Vec3, b: Vec3, ra: f64, rb: f64) -> f64 {
    let ba = sub(b, a);
    let l2 = dot(ba, ba);
    let rr = ra - rb;
    let a2 = l2 - rr * rr;
    let pa = sub(p, a);
    let y = dot(pa, ba);
    let z = y - l2;
    let off = sub(pa.map(|x| x * l2), ba.map(|x| x * y));
    let x2 = dot(off, off);
    let (y2, z2) = (y * y * l2, z * z * l2);
    let k = rr.signum() * rr * rr * x2;
    if z.signum() * a2 * z2 > k {
        return (x2 + z2).sqrt() / l2 - rb;
    }
    if y.signum() * a2 * y2 < k {
        return (x2 + y2).sqrt() / l2 - ra;
    }
    ((x2 * a2 / l2).sqrt() + y * rr) / l2 - ra
}

type Box3 = Option<(Vec3, Vec3)>;

fn box_of(points: impl IntoIterator<Item = Vec3>) -> Box3 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    lo[0].is_finite().then_some((lo, hi))
}

fn corners((lo, hi): (Vec3, Vec3)) -> impl Iterator<Item = Vec3> {
    (0..8).map(move |i| std::array::from_fn(|k| if i >> k & 1 == 0 { lo[k] } else { hi[k] }))
}

/// See [`Field::bounds`].
fn bounds_of(node: &Node) -> Box3 {
    match node {
        Node::Empty => None,
        Node::Extrude { frame, shape, lo, hi, .. } => {
            let (a, b) = shape.bounds();
            box_of(corners(([a[0], a[1], *lo], [b[0], b[1], *hi])).map(|c| frame.world(c)))
        }
        Node::Revolve { turn, shape } => {
            let (a, b) = shape.bounds();
            // The profile's corners as (out, up) from the axis, then the
            // can they sweep.
            let mut reach = 0.0f64;
            let (mut bottom, mut top) = (f64::INFINITY, f64::NEG_INFINITY);
            for c in [[a[0], a[1]], [b[0], a[1]], [b[0], b[1]], [a[0], b[1]]] {
                let v = sub(turn.frame.world([c[0], c[1], 0.0]), turn.origin);
                reach = reach.max(dot(v, turn.out).abs());
                bottom = bottom.min(dot(v, turn.axis));
                top = top.max(dot(v, turn.axis));
            }
            let can = Frame { origin: turn.origin, x: turn.out, y: turn.along, n: turn.axis };
            box_of(corners(([-reach, -reach, bottom], [reach, reach, top])).map(|c| can.world(c)))
        }
        Node::Bool { a, b, op, .. } => match (op, a.bounds(), b.bounds()) {
            (BooleanOp::Union, a, None) => a,
            (BooleanOp::Union, None, b) => b,
            (BooleanOp::Union, Some(a), Some(b)) => box_of([a.0, a.1, b.0, b.1]),
            (BooleanOp::Subtract, a, _) => a,
            (BooleanOp::Intersect, Some(a), Some(b)) => {
                let lo: Vec3 = std::array::from_fn(|k| a.0[k].max(b.0[k]));
                let hi: Vec3 = std::array::from_fn(|k| a.1[k].min(b.1[k]));
                (0..3).all(|k| lo[k] <= hi[k]).then_some((lo, hi))
            }
            (BooleanOp::Intersect, _, _) => None,
        },
        Node::Shell { a, .. } => a.bounds(),
        Node::Moved { a, there, .. } => box_of(corners(a.bounds()?).map(|c| there.apply(c))),
        Node::Sampled { mesh, .. } => Some(mesh.bounds()),
        Node::Grow { a, by } => a.bounds().map(|b| widened(b, *by)),
        Node::Swell { a, by, .. } => a.bounds().map(|b| widened(b, by.max(0.0))),
        Node::Ellipsoid { center, radii } => box_of([std::array::from_fn(|k| center[k] - radii[k]), std::array::from_fn(|k| center[k] + radii[k])]),
        Node::Tube(tube) => box_of(tube.extremes()),
        Node::Sphere { center, radius } => Some((center.map(|c| c - radius), center.map(|c| c + radius))),
        Node::RoundCone { a, b, ra, rb } => box_of([a.map(|c| c - ra), a.map(|c| c + ra), b.map(|c| c - rb), b.map(|c| c + rb)]),
        Node::Cuboid { center, half, .. } => Some((std::array::from_fn(|k| center[k] - half[k]), std::array::from_fn(|k| center[k] + half[k]))),
    }
}

/// `b` with every side `by` further out (or in; none if nothing is left).
fn widened((lo, hi): (Vec3, Vec3), by: f64) -> (Vec3, Vec3) {
    let middle = |k: usize| (lo[k] + hi[k]) / 2.0;
    (std::array::from_fn(|k| (lo[k] - by).min(middle(k))), std::array::from_fn(|k| (hi[k] + by).max(middle(k))))
}

/// A swelling's value before scaling, and how much steeper than a distance
/// it can be there. The swelling is a smooth step from `by` at `near` to 0 at
/// `reach`; dividing by the slope keeps the value from reading long.
fn swell(value: f64, near: f64, by: f64, reach: f64) -> (f64, f64) {
    let t = (near / reach).clamp(0.0, 1.0);
    (value - by * (1.0 - t * t * (3.0 - 2.0 * t)), 1.0 + by.abs() / reach * 6.0 * t * (1.0 - t))
}

/// The steepest a swelling's value gets before scaling.
fn swell_slope(a: &Field, near: &Field, by: f64, reach: f64) -> f64 {
    a.steepness() + 1.5 * by.abs() / reach * near.steepness()
}

impl Field {
    fn new(node: Node) -> Field {
        let bounds = bounds_of(&node);
        let reach = match &node {
            Node::Bool { a, b, op: BooleanOp::Union, .. } => a.0.reach.zip(b.0.reach).and_then(|(a, b)| box_of([a.0, a.1, b.0, b.1])),
            Node::Bool { a, .. } | Node::Shell { a, .. } => a.0.reach,
            Node::Moved { a, there, .. } => a.0.reach.and_then(|r| box_of(corners(r).map(|c| there.apply(c)))),
            Node::Grow { a, by } => a.0.reach.map(|r| widened(r, by.max(0.0))),
            // Its value is scaled down where it swells.
            Node::Swell { .. } => None,
            _ => bounds,
        };
        let steepness = match &node {
            Node::Bool { a, b, edge, .. } => if *edge == Edge::Sharp { 1.0f64 } else { 3.0 }.max(a.0.steepness).max(b.0.steepness),
            Node::Shell { a, .. } | Node::Moved { a, .. } | Node::Grow { a, .. } => a.0.steepness,
            Node::Swell { a, near, by, reach } => 2.0 * swell_slope(a, near, *by, *reach),
            _ => 1.0,
        };
        Field(Arc::new(Built { node, bounds, reach, steepness }))
    }

    /// The most the value can change per mm: 1 for a true distance.
    fn steepness(&self) -> f64 {
        self.0.steepness
    }

    /// No surface nearer than this, without looking (0: it may be right here).
    fn at_least(&self, p: Vec3) -> f64 {
        let Some((lo, hi)) = self.0.reach else { return 0.0 };
        let off = |k: usize| (lo[k] - p[k]).max(p[k] - hi[k]).max(0.0);
        let (x, y, z) = (off(0), off(1), off(2));
        (x * x + y * y + z * z).sqrt()
    }

    /// A union's two values at `p` by `value`; a part so far off that it
    /// can't matter, nor meet the other within `size`, isn't looked at and
    /// reads as endlessly far.
    fn either(a: &Field, b: &Field, p: Vec3, size: f64, value: impl Fn(&Field) -> f64) -> (f64, f64) {
        let (far_a, far_b) = (a.at_least(p), b.at_least(p));
        if far_a <= far_b {
            let x = value(a);
            (x, if far_b > x.max(0.0) + size { f64::INFINITY } else { value(b) })
        } else {
            let y = value(b);
            (if far_a > y.max(0.0) + size { f64::INFINITY } else { value(a) }, y)
        }
    }

    /// No solid at all.
    pub fn empty() -> Field {
        Field::new(Node::Empty)
    }

    /// `profile` pushed `distance` along its plane's normal (against it when negative).
    pub fn extrude(profile: &Profile, distance: f64) -> Result<Field, String> {
        let frame = Frame::of(profile)?;
        let shape = Shape2::new(profile)?;
        Ok(Field::new(Node::Extrude { frame, shape, lo: distance.min(0.0), hi: distance.max(0.0), rim: Edge::Sharp }))
    }

    /// `profile` turned `degrees` about the line through `origin` along
    /// `axis`, which must lie in the profile's plane.
    pub fn revolve(profile: &Profile, origin: Vec3, axis: Vec3, degrees: f64) -> Result<Field, String> {
        let frame = Frame::of(profile)?;
        let axis = unit(axis).ok_or("the revolve axis has no direction")?;
        // A profile edge on the axis closes the profile but isn't surface.
        let [ox, oy, _] = frame.local(origin);
        let shape = Shape2::new(profile)?.seamed([ox, oy], [dot(axis, frame.x), dot(axis, frame.y)]);
        let reach = {
            let (lo, hi) = shape.bounds();
            1.0 + (hi[0] - lo[0]).abs() + (hi[1] - lo[1]).abs()
        };
        if dot(axis, frame.n).abs() > 1e-9 || dot(sub(origin, frame.origin), frame.n).abs() > 1e-9 * reach {
            return Err("a field revolve needs its axis in the profile's plane".into());
        }
        let mut out = cross(axis, frame.n);
        // Face the side the profile is on.
        let (lo, hi) = shape.bounds();
        let middle = frame.world([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, 0.0]);
        if dot(sub(middle, origin), out) < 0.0 {
            out = out.map(|x| -x);
        }
        let sweep = if degrees.abs() >= 360.0 - 1e-9 { TAU } else { degrees.to_radians() };
        let turn = Turn { origin, axis, out, along: cross(axis, out), frame, sweep };
        Ok(Field::new(Node::Revolve { turn, shape }))
    }

    /// `a` and `b` combined, meeting with `edge` where their surfaces cross.
    pub fn boolean(a: &Field, b: &Field, op: BooleanOp, edge: Edge) -> Field {
        Field::new(Node::Bool { a: a.clone(), b: b.clone(), op, edge: edge.or_sharp() })
    }

    /// Hollowed to a wall `thickness` thick. Each of `open` is a flat face
    /// (a point on it and its outward normal) the hollow runs out through.
    pub fn shell(&self, thickness: f64, open: &[FaceHint]) -> Field {
        let open = open.iter().filter_map(|f| Some((f.center, unit(f.normal)?))).collect();
        Field::new(Node::Shell { a: self.clone(), thickness, open })
    }

    /// A ball.
    pub fn sphere(center: Vec3, radius: f64) -> Field {
        Field::new(Node::Sphere { center, radius })
    }

    /// A rod from `a` to `b` with round ends, radius `ra` at `a` and `rb` at
    /// `b`. When one ball holds the other, that ball alone.
    pub fn capsule(a: Vec3, b: Vec3, ra: f64, rb: f64) -> Field {
        let length = fission_kernel::dist(a, b);
        if length <= (ra - rb).abs() {
            return if ra >= rb { Field::sphere(a, ra) } else { Field::sphere(b, rb) };
        }
        Field::new(Node::RoundCone { a, b, ra, rb })
    }

    /// An axis-aligned box `size` across, centered on `center`, its edges
    /// and corners rounded by `round`.
    pub fn cuboid(center: Vec3, size: Vec3, round: f64) -> Field {
        let half = size.map(|s| s / 2.0);
        let round = round.clamp(0.0, half.iter().copied().fold(f64::INFINITY, f64::min));
        Field::new(Node::Cuboid { center, half, round })
    }

    /// A scene's field primitive.
    pub fn shape(shape: &fission_kernel::Shape) -> Result<Field, String> {
        use fission_kernel::Shape;
        shape.check()?;
        Ok(match *shape {
            Shape::Sphere { center, radius } => Field::sphere(center, radius),
            Shape::Capsule { a, b, radius, .. } => Field::capsule(a, b, radius, shape.end_radius()),
            Shape::Box { center, size, round } => Field::cuboid(center, size, round),
            Shape::Ellipsoid { center, radii } => Field::new(Node::Ellipsoid { center, radii }),
            Shape::Tube { ref points } => Field::new(Node::Tube(Arc::new(Tube::new(points)))),
            Shape::Extrude { ref profile, distance, round } => Field::extrude(profile, distance)?.eased(Edge::Round(round)),
            Shape::Revolve { ref profile, origin, axis, degrees, round } => Field::revolve(profile, origin, axis, degrees)?.eased(Edge::Round(round)),
        })
    }

    /// The distance to a triangle mesh (outward-facing), which stands for a
    /// surface no further than `off` from it. Each closed part is a solid,
    /// or a cavity in one; open sheets have distance but no inside.
    pub fn sampled(mesh: &Mesh, off: f64) -> Result<Field, String> {
        Ok(Field::new(Node::Sampled { mesh: Arc::new(MeshSdf::new(mesh)?), off }))
    }

    /// The distance to one face of a mesh, with no inside.
    pub fn face(mesh: &Mesh, face: u32) -> Result<Field, String> {
        Ok(Field::new(Node::Sampled { mesh: Arc::new(MeshSdf::face(mesh, face)?), off: 0.0 }))
    }

    /// Everything within `by` of the solid; shrunk to what is `-by` deep in
    /// it when negative. A solid measured from a mesh grows by as much more
    /// as the mesh can be off, so a clearance is never less than asked.
    pub fn grown(&self, by: f64) -> Field {
        Field::new(Node::Grow { a: self.clone(), by: by + if by > 0.0 { self.off() } else { 0.0 } })
    }

    /// Grown by `by` where it touches `near`, easing off smoothly to nothing
    /// at `reach` away from it.
    pub fn swollen(&self, near: &Field, by: f64, reach: f64) -> Field {
        Field::new(Node::Swell { a: self.clone(), near: near.clone(), by, reach })
    }

    /// How far the meshes in it can be off the surfaces they stand for.
    fn off(&self) -> f64 {
        match &self.0.node {
            Node::Sampled { off, .. } => *off,
            Node::Bool { a, b, .. } | Node::Swell { a, near: b, .. } => a.off().max(b.off()),
            Node::Shell { a, .. } | Node::Grow { a, .. } => a.off(),
            Node::Moved { a, scale, .. } => scale * a.off(),
            _ => 0.0,
        }
    }

    pub fn placed(&self, by: &Isometry) -> Field {
        let affine = |i: &Isometry| Affine { m: i.turn, b: i.shift };
        self.moved(affine(&by.inverse()), affine(by), 1.0)
    }

    fn moved(&self, back: Affine, there: Affine, scale: f64) -> Field {
        Field::new(Node::Moved { a: self.clone(), back, there, scale })
    }

    pub fn translated(&self, by: Vec3) -> Field {
        self.placed(&Isometry::shift(by))
    }

    /// Turned `degrees` about the line through `origin` along `axis`.
    pub fn rotated(&self, origin: Vec3, axis: Vec3, degrees: f64) -> Field {
        Isometry::rotation(origin, axis, degrees).map_or_else(|| self.clone(), |by| self.placed(&by))
    }

    /// Grown or shrunk evenly about `center`.
    pub fn scaled(&self, center: Vec3, factor: f64) -> Field {
        let about = |f: f64| Affine { m: [[f, 0.0, 0.0], [0.0, f, 0.0], [0.0, 0.0, f]], b: center.map(|c| c * (1.0 - f)) };
        self.moved(about(1.0 / factor), about(factor), factor)
    }

    /// Reflected across the plane through `origin` with `normal`.
    pub fn mirrored(&self, origin: Vec3, normal: Vec3) -> Field {
        Isometry::mirror(origin, normal).map_or_else(|| self.clone(), |by| self.placed(&by))
    }

    /// Every sharp edge this tree makes, eased: where operations meet, round
    /// an extrusion's two ends, and at corners between a profile's straight
    /// lines. Edges already eased keep their own size; a sampled mesh's
    /// edges stay as they are.
    pub fn eased(&self, edge: Edge) -> Field {
        let edge = edge.or_sharp();
        let (size, chamfer) = match edge {
            Edge::Sharp => return self.clone(),
            Edge::Round(r) => (r, false),
            Edge::Chamfer(c) => (c, true),
        };
        let pick = |own: Edge| if own == Edge::Sharp { edge } else { own };
        match &self.0.node {
            // Smooth all over already.
            Node::Empty | Node::Sampled { .. } | Node::Sphere { .. } | Node::RoundCone { .. } | Node::Ellipsoid { .. } | Node::Tube(_) => self.clone(),
            Node::Cuboid { center, half, round } => match edge {
                Edge::Round(r) => Field::new(Node::Cuboid { center: *center, half: *half, round: round.max(r.min(half.iter().copied().fold(f64::INFINITY, f64::min))) }),
                _ => self.clone(),
            },
            Node::Extrude { frame, shape, lo, hi, rim } => {
                Field::new(Node::Extrude { frame: *frame, shape: shape.eased(size, chamfer), lo: *lo, hi: *hi, rim: pick(*rim) })
            }
            Node::Revolve { turn, shape } => Field::new(Node::Revolve { turn: *turn, shape: shape.eased(size, chamfer) }),
            Node::Bool { a, b, op, edge: own } => Field::new(Node::Bool { a: a.eased(edge), b: b.eased(edge), op: *op, edge: pick(*own) }),
            Node::Shell { a, thickness, open } => Field::new(Node::Shell { a: a.eased(edge), thickness: *thickness, open: open.clone() }),
            Node::Moved { a, back, there, scale } => a.eased(edge.scaled(1.0 / scale)).moved(*back, *there, *scale),
            Node::Grow { a, by } => Field::new(Node::Grow { a: a.eased(edge), by: *by }),
            Node::Swell { a, near, by, reach } => a.eased(edge).swollen(near, *by, *reach),
        }
    }

    /// Signed distance at `p`: negative inside. Exact on flat and round
    /// faces; near where operations meet it can read short (never long).
    pub fn eval(&self, p: Vec3) -> f64 {
        match &self.0.node {
            Node::Empty => f64::INFINITY,
            Node::Extrude { frame, shape, lo, hi, rim } => {
                let [u, v, w] = frame.local(p);
                let side = shape.distance([u, v]);
                let cap = (w - (lo + hi) / 2.0).abs() - (hi - lo) / 2.0;
                match rim {
                    // The true distance past the rim too, not just the larger of the two.
                    Edge::Sharp => side.max(cap).min(0.0) + side.max(0.0).hypot(cap.max(0.0)),
                    _ => meet(side, cap, *rim),
                }
            }
            Node::Revolve { turn, shape } => {
                let v = sub(p, turn.origin);
                let h = dot(v, turn.axis);
                let radial = add_scaled(v, turn.axis, -h);
                let r = dot(radial, radial).sqrt();
                let at = |s: f64| {
                    let [x, y, _] = turn.frame.local(add_scaled(add_scaled(turn.origin, turn.out, s), turn.axis, h));
                    shape.distance([x, y])
                };
                if turn.sweep.abs() >= TAU {
                    return at(r).min(at(-r));
                }
                let mut angle = dot(radial, turn.along).atan2(dot(radial, turn.out));
                if turn.sweep < 0.0 {
                    angle = -angle;
                }
                let angle = angle.rem_euclid(TAU);
                let sweep = turn.sweep.abs();
                // Depth past the start face and the end face.
                let (start, end) = (r * angle.sin(), r * (sweep - angle).sin());
                let wedge = if sweep <= PI { -start.min(end) } else { -start.max(end) };
                at(r).max(wedge)
            }
            Node::Bool { a, b, op: BooleanOp::Union, edge } => {
                // As an intersection of what isn't in either.
                let (x, y) = Field::either(a, b, p, edge.size(), |f| f.eval(p));
                -ease(p, (a, -1.0, -x), (b, -1.0, -y), *edge)
            }
            Node::Bool { a, b, op, edge } => {
                // A cut is an intersection with what isn't in `b`.
                let sb = if *op == BooleanOp::Subtract { -1.0 } else { 1.0 };
                let x = a.eval(p);
                if sb < 0.0 && b.at_least(p) > (-x).max(edge.size()) {
                    return x;
                }
                ease(p, (a, 1.0, x), (b, sb, sb * b.eval(p)), *edge)
            }
            Node::Shell { a, thickness, open } => {
                let d = a.eval(p);
                let mut hollow = d + thickness;
                for (center, normal) in open {
                    // The hollow's outline just under its ceiling (which is
                    // the face's own outline, a wall in), carried up and out
                    // through the face.
                    let under = 1.02 * thickness;
                    let h = dot(sub(p, *center), *normal);
                    if h > -under {
                        hollow = hollow.min(a.eval(add_scaled(p, *normal, -(h + under))) + thickness);
                    }
                }
                d.max(-hollow)
            }
            Node::Moved { a, back, scale, .. } => scale * a.eval(back.apply(p)),
            Node::Sampled { mesh, .. } => mesh.distance(p),
            Node::Grow { a, by } => a.eval(p) - by,
            Node::Swell { a, near, by, reach } => {
                let (value, steeper) = swell(a.eval(p), near.eval(p), *by, *reach);
                value / steeper
            }
            Node::Ellipsoid { center, radii } => ellipsoid(sub(p, *center), *radii),
            Node::Tube(tube) => tube.distance(p),
            Node::Sphere { center, radius } => fission_kernel::dist(p, *center) - radius,
            Node::RoundCone { a, b, ra, rb } => round_cone(p, *a, *b, *ra, *rb),
            Node::Cuboid { center, half, round } => {
                let q: Vec3 = std::array::from_fn(|k| (p[k] - center[k]).abs() - half[k] + round);
                let out = q.map(|x| x.max(0.0));
                dot(out, out).sqrt() + q[0].max(q[1]).max(q[2]).min(0.0) - round
            }
        }
    }

    /// How the distance changes per mm along each axis at `p`, where its
    /// value is `here`.
    fn slope(&self, p: Vec3, here: f64) -> Vec3 {
        const H: f64 = 1e-5;
        std::array::from_fn(|k| {
            let mut ahead = p;
            ahead[k] += H;
            (self.eval(ahead) - here) / H
        })
    }

    /// A box the solid lies inside (none: there is no solid).
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        self.0.bounds
    }

    /// A value to skip empty space by: no surface lies nearer `p` than its
    /// size, and its sign says which side `p` is on (zero promises nothing).
    /// [`Field::eval`] itself is such a value until an eased join comes into
    /// it; an eased join can change faster than a distance does, so there
    /// this falls back on what its two solids promise.
    pub fn guard(&self, p: Vec3) -> f64 {
        match &self.0.node {
            Node::Bool { a, b, op, edge } => {
                let (sa, sb, flip) = match op {
                    BooleanOp::Union => (-1.0, -1.0, -1.0),
                    BooleanOp::Subtract => (1.0, -1.0, 1.0),
                    BooleanOp::Intersect => (1.0, 1.0, 1.0),
                };
                let (x, y) = match op {
                    BooleanOp::Union => Field::either(a, b, p, edge.size(), |f| f.guard(p)),
                    _ => (a.guard(p), b.guard(p)),
                };
                let (x, y) = (sa * x, sb * y);
                flip * match edge {
                    Edge::Sharp => x.max(y),
                    Edge::Round(r) | Edge::Chamfer(r) => eased_guard(x, y, *r),
                }
            }
            Node::Moved { a, back, scale, .. } => scale * a.guard(back.apply(p)),
            // These set their surface by the value itself, away from where
            // it is zero, so how fast it changes counts, eased or not.
            Node::Shell { a, .. } | Node::Grow { a, .. } => self.eval(p) / a.steepness(),
            Node::Swell { a, near, by, reach } => swell(a.eval(p), near.eval(p), *by, *reach).0 / swell_slope(a, near, *by, *reach),
            _ => self.eval(p),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_kernel::Plane;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} vs {b}");
    }

    fn block() -> Field {
        // 20 x 10 x 5, corner at the origin.
        Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [20.0, 10.0]), 5.0).unwrap()
    }

    #[test]
    fn an_extrusion_is_exact_on_its_faces_and_past_its_edges() {
        let b = block();
        close(b.eval([10.0, 5.0, 5.0]), 0.0);
        close(b.eval([10.0, 5.0, 2.5]), -2.5);
        close(b.eval([10.0, 5.0, 9.0]), 4.0);
        close(b.eval([23.0, 5.0, 9.0]), 5.0);
        assert_eq!(b.bounds(), Some(([0.0, 0.0, 0.0], [20.0, 10.0, 5.0])));
        // Against the normal, and on another plane.
        let down = Field::extrude(&Profile::rect(Plane::XZ, [0.0, 0.0], [4.0, 6.0]), -3.0).unwrap();
        // XZ's normal is -Y, so -3 along it runs to y = +3.
        close(down.eval([2.0, 3.0, 3.0]), 0.0);
        close(down.eval([2.0, 1.5, 3.0]), -1.5);
    }

    #[test]
    fn a_revolved_half_disc_is_a_sphere() {
        let r = 6.0;
        let half = Profile::Region {
            plane: Plane { origin: [1.0, 2.0, 3.0], normal: [0.0, -1.0, 0.0], x_dir: [1.0, 0.0, 0.0] },
            outer: vec![
                fission_kernel::Seg2::Arc { start: [0.0, -r], mid: [r, 0.0], end: [0.0, r] },
                fission_kernel::Seg2::Line([0.0, r], [0.0, -r]),
            ],
            holes: vec![],
        };
        let ball = Field::revolve(&half, [1.0, 2.0, 3.0], [0.0, 0.0, 1.0], 360.0).unwrap();
        for p in [[1.0, 2.0, 3.0], [4.0, 2.0, 3.0], [1.0, -6.0, 3.0], [1.0, 2.0, 12.0], [-3.0, 6.0, 5.0]] {
            let want = fission_kernel::dist(p, [1.0, 2.0, 3.0]) - r;
            // Inside, the flat side on the axis is nearer than the sphere.
            if want >= 0.0 {
                close(ball.eval(p), want);
            } else {
                assert!(ball.eval(p) < 0.0);
            }
        }
    }

    #[test]
    fn a_quarter_revolve_stops_at_flat_ends() {
        // A 2 x 2 square, 4 out from the Z axis, turned 90 degrees from +X toward +Y.
        let square = Profile::rect(Plane::XZ, [4.0, 0.0], [6.0, 2.0]);
        let q = Field::revolve(&square, [0.0; 3], [0.0, 0.0, 1.0], 90.0).unwrap();
        close(q.eval([5.0, 0.0, 1.0]), 0.0);
        close(q.eval([0.0, 5.0, 1.0]), 0.0);
        let mid = 5.0 * FRAC_1_SQRT_2;
        close(q.eval([mid, mid, 1.0]), -1.0);
        assert!(q.eval([5.0, -1.0, 1.0]) > 0.0);
        assert!(q.eval([-5.0, 0.0, 1.0]) > 0.0);
        // The other way round.
        let back = Field::revolve(&square, [0.0; 3], [0.0, 0.0, 1.0], -90.0).unwrap();
        assert!(back.eval([mid, -mid, 1.0]) < 0.0);
        assert!(back.eval([mid, mid, 1.0]) > 0.0);
    }

    #[test]
    fn a_round_join_is_a_true_fillet_and_leaves_the_rest_alone() {
        // A post standing on a plate: the join is a concave corner along x = 8.
        let plate = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [40.0, 40.0]), 5.0).unwrap();
        let post = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [8.0, 40.0]), 30.0).unwrap();
        let joined = Field::boolean(&plate, &post, BooleanOp::Union, Edge::Round(3.0));
        // The fillet's arc is about (11, y, 8), radius 3.
        let on_arc = [11.0 - 3.0 * FRAC_1_SQRT_2, 20.0, 8.0 - 3.0 * FRAC_1_SQRT_2];
        close(joined.eval(on_arc), 0.0);
        // Further than the radius from the corner, both faces are where they were.
        close(joined.eval([20.0, 20.0, 5.0]), 0.0);
        close(joined.eval([8.0, 20.0, 20.0]), 0.0);
        close(joined.eval([11.0, 20.0, 5.0]), 0.0);
        close(joined.eval([8.0, 20.0, 8.0]), 0.0);
        // The sharp corner itself is now inside the fillet.
        assert!(joined.eval([8.5, 20.0, 5.5]) < 0.0);
    }

    #[test]
    fn a_round_join_keeps_its_radius_at_any_angle() {
        // A wall leaning 30 degrees over a floor: they meet along the Y axis.
        let floor = Field::extrude(&Profile::rect(Plane::XY, [-30.0, -20.0], [30.0, 20.0]), -5.0).unwrap();
        let wall = Field::extrude(&Profile::rect(Plane::XY, [-10.0, -20.0], [0.0, 20.0]), 30.0).unwrap().translated([0.0, 0.0, -5.0]);
        let wall = wall.rotated([0.0; 3], [0.0, 1.0, 0.0], 30.0);
        let r = 2.0;
        let joined = Field::boolean(&floor, &wall, BooleanOp::Union, Edge::Round(r));
        // The ball in the corner sits r above the floor and r off the wall;
        // its nearest point to the corner is on the result.
        let center = [r * 1.5 / 30f64.to_radians().cos(), 0.0, r];
        let reach = (center[0] * center[0] + r * r).sqrt();
        let on_arc = [center[0] * (1.0 - r / reach), 0.0, r * (1.0 - r / reach)];
        assert!(joined.eval(on_arc).abs() < 1e-6, "{}", joined.eval(on_arc));
        // Where the ball touches the floor, and beyond, the floor is as it was.
        close(joined.eval([center[0], 0.0, 0.0]), 0.0);
        close(joined.eval([center[0] + 3.0, 0.0, 0.0]), 0.0);
    }

    #[test]
    fn level_faces_and_edges_on_faces_do_not_bulge() {
        // A post through a plate, their undersides level.
        let plate = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [40.0, 40.0]), 5.0).unwrap();
        let post = Field::extrude(&Profile::Circle { plane: Plane::XY, center: [20.0, 20.0], radius: 6.0 }, 30.0).unwrap();
        let joined = Field::boolean(&plate, &post, BooleanOp::Union, Edge::Round(4.0));
        // Under the post, beside its rim, and out under the plate: still flat.
        for (x, depth) in [(20.0, 0.5), (20.0, 2.0), (26.5, 0.05), (27.0, 1.0), (33.0, 0.5)] {
            close(joined.eval([x, 20.0, -depth]), depth);
        }
        // And it is still filleted on top.
        assert!(joined.eval([26.5, 20.0, 5.5]) < 0.0);
        // The same the other way up: a rounded cut level with the top takes nothing extra.
        let pocket = Field::extrude(&Profile::Circle { plane: Plane::XY, center: [20.0, 20.0], radius: 6.0 }, 30.0).unwrap().translated([0.0, 0.0, 2.0]);
        let cut = Field::boolean(&plate, &pocket, BooleanOp::Subtract, Edge::Round(1.0));
        close(cut.eval([20.0, 20.0, 1.5]), -0.5);
        close(cut.eval([35.0, 20.0, 4.8]), -0.2);
    }

    #[test]
    fn a_round_cut_rounds_the_rim() {
        let b = block();
        let hole = Field::extrude(&Profile::Circle { plane: Plane::XY, center: [10.0, 5.0], radius: 2.0 }, 5.0).unwrap();
        let cut = Field::boolean(&b, &hole, BooleanOp::Subtract, Edge::Round(1.0));
        // The bore is still 2 below the rim's radius, and the top is flat further out.
        close(cut.eval([12.0, 5.0, 2.0]), 0.0);
        close(cut.eval([13.5, 5.0, 5.0]), 0.0);
        // The rim's arc is about a circle of radius 3 at z = 4.
        close(cut.eval([13.0 - FRAC_1_SQRT_2, 5.0, 4.0 + FRAC_1_SQRT_2]), 0.0);
    }

    #[test]
    fn moves_carry_the_solid_and_its_box() {
        let b = block();
        let t = b.translated([100.0, 0.0, 0.0]);
        close(t.eval([110.0, 5.0, 2.5]), -2.5);
        let r = b.rotated([0.0; 3], [0.0, 0.0, 1.0], 90.0);
        // (20, 10) lands on (-10, 20).
        close(r.eval([-5.0, 10.0, 2.5]), -2.5);
        let (lo, hi) = r.bounds().unwrap();
        close(lo[0], -10.0);
        close(hi[1], 20.0);
        let s = b.scaled([0.0; 3], 2.0);
        close(s.eval([20.0, 10.0, 5.0]), -5.0);
        close(s.eval([20.0, 10.0, 12.0]), 2.0);
        let m = b.mirrored([0.0; 3], [1.0, 0.0, 0.0]);
        close(m.eval([-10.0, 5.0, 2.5]), -2.5);
        assert!(m.eval([10.0, 5.0, 2.5]) > 0.0);
    }

    #[test]
    fn easing_rounds_rims_and_profile_corners() {
        let b = block().eased(Edge::Round(1.0));
        // Flats hold.
        close(b.eval([10.0, 5.0, 5.0]), 0.0);
        close(b.eval([20.0, 5.0, 2.5]), 0.0);
        // The top rim along x = 20 is an arc about (19, y, 4).
        close(b.eval([19.0 + FRAC_1_SQRT_2, 5.0, 4.0 + FRAC_1_SQRT_2]), 0.0);
        // The upright edge at (20, 10) is an arc about (19, 9).
        close(b.eval([19.0 + FRAC_1_SQRT_2, 9.0 + FRAC_1_SQRT_2, 2.5]), 0.0);
        assert!(b.eval([19.95, 9.95, 2.5]) > 0.0);
        // A chamfer cuts straight across.
        let c = block().eased(Edge::Chamfer(1.0));
        close(c.eval([19.5, 5.0, 4.5]), 0.0);
    }

    #[test]
    fn primitives_are_exact_distances() {
        let ball = Field::sphere([1.0, 2.0, 3.0], 4.0);
        close(ball.eval([1.0, 2.0, 10.0]), 3.0);
        close(ball.eval([1.0, 2.0, 3.0]), -4.0);
        // A straight capsule: a cylinder with ball ends.
        let rod = Field::capsule([0.0; 3], [0.0, 0.0, 10.0], 2.0, 2.0);
        close(rod.eval([5.0, 0.0, 4.0]), 3.0);
        close(rod.eval([0.0, 0.0, 15.0]), 3.0);
        close(rod.eval([0.0, 0.0, 5.0]), -2.0);
        // Tapered: the side is the cone tangent to both balls.
        let (ra, rb, len) = (6.0, 3.0, 20.0);
        let taper = Field::capsule([0.0; 3], [len, 0.0, 0.0], ra, rb);
        let s = (ra - rb) / len; // sine of the half angle
        let c = (1.0 - s * s).sqrt();
        // The tangent point on the big ball, and a point 1 mm out along its normal.
        let touch = [ra * s, ra * c, 0.0];
        close(taper.eval(touch), 0.0);
        close(taper.eval([touch[0] + s, touch[1] + c, 0.0]), 1.0);
        close(taper.eval([-ra - 1.0, 0.0, 0.0]), 1.0);
        close(taper.eval([len + rb + 2.0, 0.0, 0.0]), 2.0);
        let (lo, hi) = taper.bounds().unwrap();
        assert_eq!((lo, hi), ([-6.0, -6.0, -6.0], [23.0, 6.0, 6.0]));
        // One ball inside the other: the big one.
        close(Field::capsule([0.0; 3], [1.0, 0.0, 0.0], 5.0, 1.0).eval([0.0, 0.0, 7.0]), 2.0);
        // A rounded box: flat faces where they were, corners rounded.
        let b = Field::cuboid([0.0; 3], [20.0, 10.0, 6.0], 1.0);
        close(b.eval([10.0, 0.0, 0.0]), 0.0);
        close(b.eval([0.0, 0.0, 4.0]), 1.0);
        close(b.eval([0.0, 0.0, 0.0]), -3.0);
        close(b.eval([9.0 + FRAC_1_SQRT_2, 4.0 + FRAC_1_SQRT_2, 0.0]), 0.0);
        assert!(b.eval([9.95, 4.95, 0.0]) > 0.0);
    }

    #[test]
    fn a_shell_keeps_its_wall_and_opens_through_a_face() {
        let b = block();
        let closed = b.shell(1.0, &[]);
        close(closed.eval([10.0, 5.0, 4.5]), -0.5);
        close(closed.eval([10.0, 5.0, 4.0]), 0.0);
        assert!(closed.eval([10.0, 5.0, 2.5]) > 0.0);
        let top = FaceHint { center: [10.0, 5.0, 5.0], normal: [0.0, 0.0, 1.0] };
        let open = b.shell(1.0, &[top]);
        // No lid; the walls and floor remain.
        assert!(open.eval([10.0, 5.0, 4.5]) > 0.0);
        close(open.eval([0.5, 5.0, 4.5]), -0.5);
        close(open.eval([10.0, 5.0, 0.5]), -0.5);
        close(open.eval([1.0, 5.0, 4.9]), 0.0);
    }
}
