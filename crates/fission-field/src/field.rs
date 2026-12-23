//! The field tree: solids and operations as one distance function.

use std::cell::RefCell;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use fission_kernel::{BooleanOp, FaceHint, Isometry, Mesh, Profile, Vec3};

use crate::organic::{ellipsoid, Tube};
use crate::profile::Shape2;
use crate::sampled::MeshSdf;
use crate::sculpt::SculptSdf;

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

    /// How far off a second surface can matter to this edge.
    fn reach(self) -> f64 {
        match self {
            Edge::Round(r) => ROUND_REACH * r,
            _ => self.size(),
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
    /// How far the value may be from what it is with every edge in it sharp
    /// (endless: no promise), and the most that one changes per mm.
    eased_by: f64,
    core_steepness: f64,
    /// Joins are somewhere in it, whose values take work.
    joined: bool,
}

enum Node {
    Empty,
    /// A profile pushed from `lo` to `hi` along its plane's normal.
    Extrude { frame: Frame, shape: Shape2, lo: f64, hi: f64, rim: Edge },
    /// A profile turned about an axis lying in its plane.
    Revolve { turn: Turn, shape: Shape2 },
    Bool { a: Field, b: Field, op: BooleanOp, edge: Edge },
    /// Several parts joined, cut or intersected as one, a ball of radius
    /// `radius` rounding every seam between any of them.
    Blend { parts: Vec<Field>, op: BooleanOp, radius: f64 },
    /// `a` hollowed to a wall `thickness` thick, open through the planes of `open`.
    Shell { a: Field, thickness: f64, open: Vec<(Vec3, Vec3)> },
    /// `a` moved: a point here is `a`'s point `back`, and distances scale by `scale`.
    Moved { a: Field, back: Affine, there: Affine, scale: f64 },
    /// A triangle mesh's distance: what a B-rep body with no recipe becomes.
    /// The mesh is within `off` of the surface it stands for.
    Sampled { mesh: Arc<MeshSdf>, off: f64 },
    /// A mesh from a file, measured by winding number.
    Sculpt(Arc<SculptSdf>),
    /// See [`Field::added`] (`sign` 1) and [`Field::taken`] (-1).
    Change { whole: Field, base: Field, near: Option<(Field, f64)>, sign: f64 },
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
    /// What of `a` lies on the plane `flat . p = level`, carried along
    /// `along`, whose length is such that `flat . along` is 1.
    Section { a: Field, flat: Vec3, level: f64, along: Vec3 },
    /// `a`, but how deep a point is in it is measured from a mesh of its
    /// surface.
    Measured { a: Field, mesh: Arc<MeshSdf> },
    /// One used in several places of a tree, which looks at the same point
    /// again and again: it is worked out once.
    Shared { a: Field, id: usize },
}

/// What the shared fields last said, and where, on this thread.
struct Seen {
    id: usize,
    p: Vec3,
    /// By [`Exact::index`].
    value: [Option<f64>; 4],
    look: [Option<(f64, Vec3)>; 4],
    guard: Option<f64>,
}

const SEEN: usize = 64;

thread_local! {
    static LAST: RefCell<Vec<Seen>> = RefCell::new((0..SEEN).map(|_| Seen { id: 0, p: [f64::NAN; 3], value: [None; 4], look: [None; 4], guard: None }).collect());
}

/// What `of` keeps for the shared field `id` at `p`, else what `make` says.
fn once<T: Copy>(id: usize, p: Vec3, of: impl Fn(&mut Seen) -> &mut Option<T>, make: impl FnOnce() -> T) -> T {
    let known = LAST.with_borrow_mut(|seen| {
        let seen = &mut seen[id % SEEN];
        if seen.id != id || seen.p != p {
            *seen = Seen { id, p, value: [None; 4], look: [None; 4], guard: None };
        }
        *of(seen)
    });
    known.unwrap_or_else(|| {
        let value = make();
        // Something else may have taken the place meanwhile.
        LAST.with_borrow_mut(|seen| {
            let seen = &mut seen[id % SEEN];
            if seen.id != id || seen.p != p {
                *seen = Seen { id, p, value: [None; 4], look: [None; 4], guard: None };
            }
            *of(seen) = Some(value);
        });
        value
    })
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

/// One of the solids an eased intersection is of: its field, the sign that
/// makes it the solid wanted (-1: its complement), its signed value, and the
/// field's own slope if that is known already.
type Side<'a> = (&'a Field, f64, f64, Option<Vec3>);

/// On which side of its surface a field's value has to be the distance to the
/// surface that is really there. On the other it may read short, and by an
/// eased join does: past the sharp faces the rounded ones take a search.
#[derive(Clone, Copy, PartialEq)]
struct Exact {
    outside: bool,
    inside: bool,
}

impl Exact {
    const BOTH: Exact = Exact { outside: true, inside: true };
    /// What a surface takes: only the sign counts, and what is near zero.
    const NEITHER: Exact = Exact { outside: false, inside: false };

    /// Where a side of an intersection, of this sign, is negative: a ball
    /// that rounds the edge rests in there.
    fn under(sign: f64) -> Exact {
        Exact { outside: sign < 0.0, inside: sign > 0.0 }
    }

    /// The same of what isn't in the solid.
    fn flipped(self) -> Exact {
        Exact { outside: self.inside, inside: self.outside }
    }

    fn index(self) -> usize {
        self.outside as usize + 2 * self.inside as usize
    }
}

/// A side's value at `q`, exact where that is negative.
fn side_at(side: &Side, q: Vec3) -> f64 {
    side.1 * side.0.read(q, Exact::under(side.1))
}

/// The same, and which way it rises.
fn side_look(side: &Side, q: Vec3) -> (f64, Vec3) {
    let (x, g) = side.0.gaze(q, Exact::under(side.1));
    (side.1 * x, g.map(|g| g * side.1))
}

/// Which way a side rises at `p`, where its value was taken.
fn side_slope(side: &Side, p: Vec3) -> Vec3 {
    let exact = if side.2 > 0.0 { Exact::BOTH } else { Exact::under(side.1) };
    side.0.gaze(p, exact).1.map(|g| g * side.1)
}

/// The intersection of solids at `p`, with the edges between them eased.
///
/// Rounding an edge by `r` keeps what a ball of radius `r` can reach from
/// inside: the result is every point within `r` of somewhere `r` deep under
/// all the surfaces. So take the ball that touches the nearest surface behind
/// `p`. If it is clear of the others, there is no edge between them here
/// (faces level with each other, or one solid's edge lying on the other's
/// face) and nothing changes. If not, the ball has to back off until it only
/// touches, and `p` is measured from there.
///
/// The same goes outside, past the sharp faces: the surface there is the
/// rounded one, further off, and a ball that rounds a seam with this solid
/// rests out there. `outside` asks for that; a mesher needn't, and without it
/// the value there is the sharp one. Where no ball fits the value steps.
///
/// With `slope`, also which way the value rises, else that is left zero.
fn ease(p: Vec3, sides: &[Side], edge: Edge, slope: bool, outside: bool) -> (f64, Vec3) {
    let (mut near, mut sharp, mut second) = (0, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (i, side) in sides.iter().enumerate() {
        if side.2 > sharp {
            (near, sharp, second) = (i, side.2, sharp);
        } else {
            second = second.max(side.2);
        }
    }
    let size = edge.size();
    let (_, sign, _, known) = sides[near];
    let out = || known.map_or_else(|| side_slope(&sides[near], p), |g| g.map(|x| x * sign));
    let plain = || (sharp, if slope { out() } else { [0.0; 3] });
    // Easing only takes away from the sharp result, where a ball of radius
    // `size` against the nearest surface gets in the way of another (two such
    // radii off at most: a narrow corner's fillet starts far from its edge)
    // or, where another is (nearly) in its way, of an inner corner of the
    // same solid.
    let round = matches!(edge, Edge::Round(_));
    if edge == Edge::Sharp || sharp > 0.0 && !outside || round && sharp >= FADES.1 * size || sharp < -size && round || second + sharp <= -edge.reach() {
        return plain();
    }
    let rise = out();
    let Some(out) = unit(rise) else { return (sharp, rise) };
    let behind = add_scaled(p, out, -(sharp + size));
    let mut other = (near, f64::NEG_INFINITY);
    for (i, side) in sides.iter().enumerate() {
        // One further off than the ball is wide can't be in its way.
        if i != near && side.2 + sharp > -edge.reach() {
            let x = side_at(side, behind);
            if x > other.1 {
                other = (i, x);
            }
        }
    }
    let mut share = 1.0;
    if other.1 <= -size {
        share = 1.0 + (other.1 / size + 1.0) / (ROUND_REACH - 2.0);
        if !round || share <= 0.0 {
            return (sharp, rise);
        }
        let own = side_at(&sides[near], behind);
        if own <= -size * (1.0 - 1e-3) {
            return (sharp, rise);
        }
        other = (near, own);
    }
    let (second, other) = other;
    let (eased, way) = match edge {
        Edge::Round(r) => match resting(p, behind, sides, (near, out), second, r) {
            Some((center, more)) => {
                let from = sub(p, center);
                let off = dot(from, from).sqrt();
                (off - r + more, from.map(|x| x / off))
            }
            // Nowhere near does the ball fit.
            None => (sharp + MOST_EASED * r, out),
        },
        _ => {
            let across = if slope { side_look(&sides[second], behind).1 } else { [0.0; 3] };
            ((sharp + other + size) * FRAC_1_SQRT_2, add_scaled(out, across, 1.0).map(|x| x * FRAC_1_SQRT_2))
        }
    };
    // However far off the ball has to go, or if it fits nowhere, that counts
    // for no more than this: little where only its own solid is in its way,
    // and hardly (a facet of a mesh can be).
    let most = sharp + size * if share < 1.0 { MOST_EASED.min(STEEPEST * (other / size + 1.0)) } else { MOST_EASED };
    let (eased, way) = if round && eased > most { (most, out) } else { (eased, way) };
    let left = (FADES.1 - sharp / size) / (FADES.1 - FADES.0);
    // Fading out, it is that much less for each mm further off.
    let fading = if round && left < 1.0 { share * (eased - sharp).max(0.0) / (size * (FADES.1 - FADES.0)) } else { 0.0 };
    let share = if round { share * left.min(1.0) } else { share };
    if eased <= sharp {
        (sharp, rise)
    } else if share < 1.0 {
        (sharp + share * (eased - sharp), add_scaled(add_scaled(rise, sub(way, rise), share), rise, -fading))
    } else {
        (eased, way)
    }
}

/// How many radii off a second surface can matter to a rounded edge: two for
/// the ball against the first, and a bit for fading in what it then does.
pub(crate) const ROUND_REACH: f64 = 2.25;

/// The most radii that rounding adds to a value. It is what a point reads that
/// no ball of that radius comes near: where the solids are all thinner than
/// the ball, or meet in a corner too narrow for it.
const MOST_EASED: f64 = 3.0;

/// From how many radii outside to how many rounding fades out of a value:
/// what is left of it there is little next to the distance.
const FADES: (f64, f64) = (4.0, 8.0);

/// The most that rounding adds to a value for each mm by which the near
/// solid itself is in the ball's way.
const STEEPEST: f64 = 6.0;

/// For [`Field::added`] and [`Field::taken`]: how thick a change has to be to
/// count, in mm (about a tenth of a printed layer); how far outside the base
/// what lies under its surface is judged; and how far under that it reaches.
const STEP: f64 = 0.02;
const OUT: f64 = 0.01;
const INTO: f64 = 1.0;

/// Where the ball that rounds an edge at `p` sits, see [`touching_all`]. Where
/// it rests on more than two places there can be several that hold it, and
/// which one the search ends in is down to where it starts. The same goes for
/// one far off: that may lie through a wall. So start off the other surfaces
/// near `p` too then, and take the one nearest `p`.
fn resting(p: Vec3, from: Vec3, sides: &[Side], near: (usize, Vec3), second: usize, r: f64) -> Option<(Vec3, f64)> {
    let off = |(c, more): (Vec3, f64)| fission_kernel::dist(p, c) + more;
    // Outside all of it, everything is as much further off.
    let past = sides[near.0].2.max(0.0);
    let mut best = match touching_all(p, from, sides, near, second, r) {
        Some((c, true, more)) if off((c, more)) < past + 1.5 * r => return Some((c, more)),
        found => found.map(|(c, _, more)| (c, more)),
    };
    for (i, side) in sides.iter().enumerate().filter(|(i, s)| *i != near.0 && s.2 > -r - past) {
        let Some(out) = unit(side_slope(side, p)) else { continue };
        let from = add_scaled(p, out, -(side.2 + r));
        let depths = sides.iter().enumerate().filter(|(_, s)| s.2 > -ROUND_REACH * r - past).map(|(j, s)| (j, side_at(s, from)));
        let Some((worst, depth)) = depths.max_by(|a, b| a.1.total_cmp(&b.1)) else { continue };
        let found = if depth <= -r * (1.0 - 1e-3) { Some((from, 0.0)) } else { touching_all(p, from, sides, (i, out), worst, r).map(|(c, _, more)| (c, more)) };
        best = [best, found].into_iter().flatten().min_by(|a, b| off(*a).total_cmp(&off(*b)));
    }
    // No further than the corner of a block would push it: that is it.
    if past == 0.0 || best.is_some_and(|c| off(c) < past + 1.75 * r) {
        return best;
    }
    // Deep in several solids only the nearest face of each shows, and the
    // ball may rest nearer by on another. Look round for where it fits.
    let depth = |q: Vec3| sides.iter().enumerate().map(|(j, s)| (j, side_at(s, q))).max_by(|a, b| a.1.total_cmp(&b.1));
    let mut around: Vec<(f64, Vec3, usize)> = Vec::with_capacity(LOOK_ROUND.len());
    for way in LOOK_ROUND {
        let from = add_scaled(p, way, (past + 1.1 * r) / dot(way, way).sqrt());
        if let Some((worst, x)) = depth(from).filter(|(_, x)| *x < -0.5 * r) {
            around.push((x, from, worst));
        }
    }
    around.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, from, worst) in around.into_iter().take(3) {
        let Some(way) = unit(side_look(&sides[worst], from).1) else { continue };
        let found = touching_all(p, from, sides, (worst, way), worst, r).map(|(c, _, more)| (c, more));
        best = [best, found].into_iter().flatten().min_by(|a, b| off(*a).total_cmp(&off(*b)));
    }
    best
}

/// Ways to look for room round a point: to the faces and corners of a cube.
const LOOK_ROUND: [Vec3; 14] = [
    [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0],
    [1.0, 1.0, 1.0], [1.0, 1.0, -1.0], [1.0, -1.0, 1.0], [1.0, -1.0, -1.0], [-1.0, 1.0, 1.0], [-1.0, 1.0, -1.0], [-1.0, -1.0, 1.0], [-1.0, -1.0, -1.0],
];

/// On a rough surface the ball never quite comes to rest. How much of its
/// radius may stick out of what holds it, and how much makes a place useless;
/// in between it counts as further off.
const NEARLY: (f64, f64) = (0.05, 0.1);

/// How much more of its radius may stick out where the search for it ended
/// than at the best place on the way, for the end to count as good as that.
const AS_GOOD: f64 = 0.003;

/// The most surfaces the ball that rounds an edge is taken to rest on.
const MOST_CONTACTS: usize = 6;

/// Where such a ball rests on a surface.
#[derive(Clone, Copy)]
struct Contact {
    /// Which side it is, and the way to it from the ball.
    side: usize,
    way: Vec3,
    /// The surface there as a flat: how far the ball's middle may go from
    /// the point it is looked for from. None until it is measured.
    flat: Option<(Vec3, f64)>,
}

/// Faces of one solid that lean no more than this (its cosine) to each other
/// are taken for one that curves.
const SAME_FACE: f64 = 0.9;

/// The point nearest `p` that is `r` deep under every surface at once (where
/// a ball rounding the edge between them sits), starting the search from
/// `from`, which touches the side `near.0` along `near.1` and is in the way
/// of `second`. Each step treats the surfaces as flat where the ball is
/// nearest them, which lands exactly for flat ones and closes in fast on
/// curved ones. One solid can touch the ball in several places (two ribs
/// side by side), so every place met is kept, not only the nearest. Also
/// says whether it is plain: two solids, each touched once.
fn touching_all(p: Vec3, from: Vec3, sides: &[Side], near: (usize, Vec3), second: usize, r: f64) -> Option<(Vec3, bool, f64)> {
    let depth = |i: usize, q: Vec3| side_at(&sides[i], q);
    let look = |i: usize, q: Vec3| side_look(&sides[i], q);
    let mut c = from;
    // Each side's depth when last measured, and where that was.
    let mut seen: [(f64, Vec3); 6] = std::array::from_fn(|i| (sides.get(i).map_or(0.0, |s| s.2), p));
    let (mut last, mut stride) = ([0.0; 3], 1.0);
    // Further off than this it is of no use, see [`MOST_EASED`].
    let within = sides[near.0].2 + (MOST_EASED + 1.0) * r;
    let mut strayed = 0;
    // Where it was least in the way of anything, and by how much.
    let mut best: Option<(Vec3, f64)> = None;
    // How far each of the last three steps went.
    let mut strides = [f64::INFINITY; 3];
    let mut contacts: Vec<Contact> = Vec::with_capacity(MOST_CONTACTS);
    contacts.push(Contact { side: near.0, way: near.1, flat: None });
    contacts.push(Contact { side: second, way: unit(look(second, c).1)?, flat: None });
    for round in 0..20 {
        // Contacts with one solid can run together: once is enough.
        let mut i = 1;
        while i < contacts.len() {
            if contacts[..i].iter().any(|a| a.side == contacts[i].side && dot(a.way, contacts[i].way) > 0.999) {
                contacts.remove(i);
            } else {
                i += 1;
            }
        }
        // Each contact as a flat, measured half way to it, where it is surely
        // the nearest, unless that is inside already: past the middle of a
        // thin rib the way out is the far side.
        for i in 0..contacts.len() {
            let Contact { side, way, flat: was } = contacts[i];
            let mut q = add_scaled(c, way, 0.5 * r);
            let (mut x, mut g) = look(side, q);
            if x > 0.0 {
                q = c;
                (x, g) = look(side, q);
            }
            let now = unit(g).unwrap_or(way);
            // Only a solid's nearest face shows, and by a corner of it that
            // is now one, now the other as the ball moves. The one that was
            // there still is, so it stays as it was last seen.
            // On a hollow surface it would show here as less than it says.
            let still = was.is_some_and(|(g, k)| dot(now, way) < SAME_FACE && x >= dot(g, sub(q, p)) - k - r - 0.01 * r);
            if still {
                if contacts.iter().enumerate().any(|(j, a)| j != i && a.side == side && dot(a.way, now) > SAME_FACE) {
                    continue;
                }
                if contacts.len() < MOST_CONTACTS {
                    contacts.push(Contact { side, way, flat: was });
                }
            }
            contacts[i] = Contact { side, way: now, flat: Some((g, -r - x + dot(g, sub(q, p)))) };
        }
        let to = loop {
            let mut flats = [([0.0; 3], 0.0); MOST_CONTACTS];
            for (flat, contact) in flats.iter_mut().zip(&contacts) {
                *flat = contact.flat.unwrap_or_default();
            }
            let flats = &flats[..contacts.len()];
            if let Some(d) = nearest_within(flats) {
                break add_scaled(p, d, 1.0);
            }
            // They rule each other out: one was met on the way and is no
            // longer what is near. That is the one asking for the most.
            let worst = (1..contacts.len()).min_by(|&i, &j| flats[i].1.total_cmp(&flats[j].1))?;
            contacts.remove(worst);
        };
        let gone = fission_kernel::dist(p, to);
        let to = if gone <= within { to } else {
            strayed += 1;
            if !(gone < 1e6 * r) || strayed > 1 {
                return None;
            }
            add_scaled(p, sub(to, p), within / gone)
        };
        let step = sub(to, c);
        // On a thin round thing steps swing from side to side, each a bit
        // smaller than the last: go only as far as where that ends.
        let mut still = 1.0;
        if dot(last, last) > 0.0 {
            let ratio = dot(step, last) / dot(last, last);
            stride = (stride / (1.0 - ratio.clamp(-1.0, 0.5))).clamp(0.3, 1.0);
            // Steps that hardly get smaller have that much further to go,
            // which shows in the value well outside.
            if sides[near.0].2 > 0.0 {
                still = 1.0 / (1.0 - ratio.clamp(0.0, 0.95));
            }
        }
        c = add_scaled(c, step, stride);
        last = step;
        let moved = dot(step, step).sqrt();
        // Anything not met yet may be in the way: another solid, or once the
        // ball is about in place, or keeps going back and forth, another part
        // of one it touches.
        let settled = moved * still < 1e-3 * r;
        // Steps that don't get smaller lead nowhere.
        if round >= 8 && moved > 0.7 * strides[round % 3] {
            break;
        }
        strides[round % 3] = moved;
        let mut clear = settled;
        // The most that is in its way, if every solid was looked at.
        let (mut short, mut all) = (f64::NEG_INFINITY, true);
        for i in 0..sides.len() {
            if moved > 0.05 * r && round < 4 && contacts.iter().any(|a| a.side == i) {
                all = false;
                continue;
            }
            // No nearer than it was, less how far the ball has gone since.
            if let Some((x, at)) = seen.get(i) {
                if x + fission_kernel::dist(*at, c) <= -r * (1.0 - 1e-3) {
                    continue;
                }
            }
            // The slope of joins comes with the value; that of a plain solid
            // can take more than the value does.
            let (x, g) = if sides[i].0 .0.joined { look(i, c) } else { (depth(i, c), [0.0; 3]) };
            short = short.max(x + r);
            if let Some(seen) = seen.get_mut(i) {
                *seen = (x, c);
            }
            if x > -r * (1.0 - 1e-3) {
                clear = false;
                let way = unit(if sides[i].0 .0.joined { g } else { look(i, c).1 })?;
                if contacts.len() < MOST_CONTACTS && !contacts.iter().any(|a| a.side == i && dot(a.way, way) > 0.98) {
                    contacts.push(Contact { side: i, way, flat: None });
                }
            }
        }
        if clear {
            return Some((c, contacts.len() == 2 && near.0 != second, 0.0));
        }
        if all && short > f64::NEG_INFINITY && best.is_none_or(|(_, least)| short < least) {
            best = Some((c, short));
        }
    }
    let short = (0..sides.len()).map(|i| depth(i, c) + r).fold(f64::NEG_INFINITY, f64::max);
    // Where the search ended, if that is about as good: steps end there from
    // all round, so the value is as smooth as the surfaces are.
    let best = if short < NEARLY.0 * r && best.is_none_or(|(_, least)| short < least + AS_GOOD * r) { Some((c, short)) } else { best.into_iter().chain([(c, short)]).min_by(|a, b| a.1.total_cmp(&b.1)) };
    best.filter(|(_, short)| *short < NEARLY.1 * r).map(|(c, short)| (c, false, STEEPEST * (short - NEARLY.0 * r).max(0.0)))
}

/// The shortest `d` with `g . d <= k` for every flat `(g, k)`. It leans on up
/// to three of them, so try each set of that many. None: there is no such
/// `d`.
fn nearest_within(flats: &[(Vec3, f64)]) -> Option<Vec3> {
    let fits = |d: Vec3| flats.iter().all(|(g, k)| dot(*g, d) <= k + 1e-9 * (1.0 + k.abs()));
    if fits([0.0; 3]) {
        return Some([0.0; 3]);
    }
    let n = flats.len();
    let mut best: Option<(f64, Vec3)> = None;
    let mut offer = |d: Vec3| {
        if fits(d) && best.is_none_or(|(l, _)| dot(d, d) < l) {
            best = Some((dot(d, d), d));
        }
    };
    for i in 0..n {
        let (g, k) = flats[i];
        let gg = dot(g, g);
        if gg > 1e-12 {
            offer(g.map(|x| x * k / gg));
        }
        for j in i + 1..n {
            let (h, l) = flats[j];
            let (gh, hh) = (dot(g, h), dot(h, h));
            let det = gg * hh - gh * gh;
            if det > 1e-6 * gg * hh {
                let (s, t) = ((k * hh - l * gh) / det, (l * gg - k * gh) / det);
                offer(std::array::from_fn(|m| g[m] * s + h[m] * t));
            }
            for (e, m) in &flats[j + 1..] {
                // Where three flats meet.
                let (gxh, hxe, exg) = (cross(g, h), cross(h, *e), cross(*e, g));
                let det = dot(g, hxe);
                if det.abs() > 1e-6 {
                    offer(std::array::from_fn(|i| (hxe[i] * k + exg[i] * l + gxh[i] * m) / det));
                }
            }
        }
    }
    best.map(|(_, d)| d)
}

/// [`ease`] for [`Field::guard`]: from guards of the solids, a guard of their
/// eased intersection. Easing only takes away what is inside all, within its
/// size of one surface and its reach of another, so anywhere else the sharp
/// guard stands; in there, nothing is promised.
fn eased_guard(sides: impl Iterator<Item = f64>, edge: Edge) -> f64 {
    let (sharp, second) = sides.fold((f64::NEG_INFINITY, f64::NEG_INFINITY), |(a, b), x| if x > a { (x, a) } else { (a, b.max(x)) });
    if sharp > 0.0 {
        return sharp;
    }
    -(-sharp).min((-second - edge.reach()).max(-sharp - edge.size())).max(0.0)
}

/// How far round a point no surface lies, signed: its value with every edge
/// sharp is `x`, which changes by `steepness` per mm at most and is the value
/// itself up to `free` off, and anywhere no more than `eased_by` from it.
fn room_of(x: f64, free: f64, eased_by: f64, steepness: f64) -> f64 {
    (x.abs() / steepness).min(free.max((x.abs() - eased_by) / steepness)).copysign(x)
}

/// What a shell reads at `p`, where the solid it is made of reads `d`, and
/// elsewhere as `at` says.
fn hollowed(d: f64, p: Vec3, thickness: f64, open: &[(Vec3, Vec3)], mut at: impl FnMut(Vec3) -> f64) -> f64 {
    let mut hollow = d + thickness;
    for (center, normal) in open {
        // The hollow's outline just under its ceiling (which is the face's
        // own outline, a wall in), carried up and out through the face.
        let under = 1.02 * thickness;
        let h = dot(sub(p, *center), *normal);
        if h > -under {
            hollow = hollow.min(at(add_scaled(p, *normal, -(h + under))) + thickness);
        }
    }
    d.max(-hollow)
}

/// Exact distance to a rod from `a` to `b` with ball ends of radius `ra` and
/// `rb`, whose sides are the cone tangent to both balls (neither ball inside
/// the other), and which way it rises. After Inigo Quilez's round cone.
pub(crate) fn round_cone(p: Vec3, a: Vec3, b: Vec3, ra: f64, rb: f64) -> (f64, Vec3) {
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
        return ((x2 + z2).sqrt() / l2 - rb, away(p, b));
    }
    if y.signum() * a2 * y2 < k {
        return ((x2 + y2).sqrt() / l2 - ra, away(p, a));
    }
    let out = away(off, [0.0; 3]);
    (((x2 * a2 / l2).sqrt() + y * rr) / l2 - ra, add_scaled(out.map(|x| x * (a2 / l2).sqrt()), ba, rr / l2))
}

/// The direction from `q` to `p` (anything, if they're the same).
pub(crate) fn away(p: Vec3, q: Vec3) -> Vec3 {
    unit(sub(p, q)).unwrap_or([0.0, 0.0, 1.0])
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
            (BooleanOp::Intersect, Some(a), Some(b)) => meeting(a, b),
            (BooleanOp::Intersect, _, _) => None,
        },
        Node::Blend { parts, op, .. } => {
            let mut rest = parts.iter().map(Field::bounds);
            let first = rest.next().flatten();
            match op {
                BooleanOp::Subtract => first,
                BooleanOp::Union => box_of(rest.chain([first]).flatten().flat_map(|(lo, hi)| [lo, hi])),
                BooleanOp::Intersect => rest.fold(first, |a, b| meeting(a?, b?)),
            }
        }
        Node::Shell { a, .. } => a.bounds(),
        Node::Moved { a, there, .. } => box_of(corners(a.bounds()?).map(|c| there.apply(c))),
        Node::Sampled { mesh, .. } => Some(mesh.bounds()),
        Node::Sculpt(mesh) => Some(mesh.bounds()),
        Node::Change { whole, base, near, .. } => match near {
            Some((near, reach)) => Some(widened(near.bounds()?, *reach)),
            None => box_of([whole, base].iter().filter_map(|f| f.bounds()).flat_map(|(lo, hi)| [lo, hi])).map(|b| widened(b, INTO)),
        },
        Node::Grow { a, by } => a.bounds().map(|b| widened(b, *by)),
        Node::Swell { a, by, .. } => a.bounds().map(|b| widened(b, by.max(0.0))),
        Node::Ellipsoid { center, radii } => box_of([std::array::from_fn(|k| center[k] - radii[k]), std::array::from_fn(|k| center[k] + radii[k])]),
        Node::Tube(tube) => box_of(tube.extremes()),
        Node::Sphere { center, radius } => Some((center.map(|c| c - radius), center.map(|c| c + radius))),
        Node::RoundCone { a, b, ra, rb } => box_of([a.map(|c| c - ra), a.map(|c| c + ra), b.map(|c| c - rb), b.map(|c| c + rb)]),
        Node::Cuboid { center, half, .. } => Some((std::array::from_fn(|k| center[k] - half[k]), std::array::from_fn(|k| center[k] + half[k]))),
        Node::Shared { a, .. } | Node::Measured { a, .. } => a.bounds(),
        // Without end, as far as anything here goes.
        Node::Section { a, along, .. } => a.bounds().and_then(|(lo, hi)| {
            const FAR: f64 = 1000.0;
            let past = |c: Vec3| [add_scaled(c, *along, FAR), add_scaled(c, *along, -FAR)];
            box_of(corners((lo, hi)).flat_map(past))
        }),
    }
}

/// What two boxes share.
fn meeting(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> Box3 {
    let lo: Vec3 = std::array::from_fn(|k| a.0[k].max(b.0[k]));
    let hi: Vec3 = std::array::from_fn(|k| a.1[k].min(b.1[k]));
    (0..3).all(|k| lo[k] <= hi[k]).then_some((lo, hi))
}

/// `b` with every side `by` further out (or in; none if nothing is left).
fn widened((lo, hi): (Vec3, Vec3), by: f64) -> (Vec3, Vec3) {
    let middle = |k: usize| (lo[k] + hi[k]) / 2.0;
    (std::array::from_fn(|k| (lo[k] - by).min(middle(k))), std::array::from_fn(|k| (hi[k] + by).max(middle(k))))
}

/// How much a [`Node::Measured`] goes by its mesh, so deep: not at all by
/// the surface, which stays as smooth as it was, and wholly from there down.
fn under(deep: f64) -> f64 {
    const FROM: f64 = 0.05;
    const TO: f64 = 0.35;
    ((-deep - FROM) / (TO - FROM)).clamp(0.0, 1.0)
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

/// The same with every edge in it sharp.
fn swell_steepness(a: &Field, near: &Field, by: f64, reach: f64) -> f64 {
    a.0.core_steepness + 1.5 * by.abs() / reach * near.0.core_steepness
}

impl Field {
    fn new(node: Node) -> Field {
        let bounds = bounds_of(&node);
        let reach = match &node {
            Node::Bool { a, b, op: BooleanOp::Union, .. } => a.0.reach.zip(b.0.reach).and_then(|(a, b)| box_of([a.0, a.1, b.0, b.1])),
            Node::Blend { parts, op: BooleanOp::Union, .. } => {
                let all: Option<Vec<(Vec3, Vec3)>> = parts.iter().map(|f| f.0.reach).collect();
                all.and_then(|all| box_of(all.into_iter().flat_map(|(lo, hi)| [lo, hi])))
            }
            Node::Blend { parts, .. } => parts[0].0.reach,
            Node::Bool { a, .. } | Node::Shell { a, .. } | Node::Shared { a, .. } | Node::Measured { a, .. } => a.0.reach,
            Node::Moved { a, there, .. } => a.0.reach.and_then(|r| box_of(corners(r).map(|c| there.apply(c)))),
            Node::Grow { a, by } => a.0.reach.map(|r| widened(r, by.max(0.0))),
            // Its value is scaled down where it swells.
            Node::Swell { .. } => None,
            _ => bounds,
        };
        let steepness = match &node {
            Node::Bool { a, b, edge, .. } => if *edge == Edge::Sharp { 1.0f64 } else { 3.0 }.max(a.0.steepness).max(b.0.steepness),
            Node::Blend { parts, .. } => parts.iter().map(|f| f.0.steepness).fold(3.0, f64::max),
            Node::Shell { a, .. } | Node::Moved { a, .. } | Node::Grow { a, .. } | Node::Shared { a, .. } | Node::Measured { a, .. } | Node::Section { a, .. } => a.0.steepness,
            Node::Swell { a, near, by, reach } => 2.0 * swell_slope(a, near, *by, *reach),
            Node::Change { whole, base, .. } => whole.0.steepness + base.0.steepness,
            _ => 1.0,
        };
        let joined = match &node {
            Node::Bool { .. } | Node::Blend { .. } | Node::Measured { .. } | Node::Change { .. } => true,
            Node::Section { a, .. } => a.0.joined,
            Node::Shell { a, .. } | Node::Moved { a, .. } | Node::Grow { a, .. } | Node::Swell { a, .. } | Node::Shared { a, .. } => a.0.joined,
            _ => false,
        };
        let core_steepness = match &node {
            Node::Bool { a, b, .. } => a.0.core_steepness.max(b.0.core_steepness),
            Node::Blend { parts, .. } => parts.iter().map(|f| f.0.core_steepness).fold(1.0, f64::max),
            Node::Shell { a, .. } | Node::Moved { a, .. } | Node::Grow { a, .. } | Node::Shared { a, .. } | Node::Section { a, .. } => a.0.core_steepness,
            Node::Swell { a, near, by, reach } => 2.0 * swell_steepness(a, near, *by, *reach),
            _ => 1.0,
        };
        let eased_by = match &node {
            Node::Bool { a, b, edge, .. } => a.0.eased_by.max(b.0.eased_by) + match edge {
                Edge::Sharp => 0.0,
                Edge::Round(r) => MOST_EASED * r,
                Edge::Chamfer(_) => f64::INFINITY,
            },
            Node::Blend { parts, radius, .. } => parts.iter().map(|f| f.0.eased_by).fold(0.0, f64::max) + MOST_EASED * radius,
            Node::Shell { a, .. } | Node::Grow { a, .. } | Node::Shared { a, .. } | Node::Section { a, .. } => a.0.eased_by,
            Node::Swell { a, near, .. } => if near.0.eased_by == 0.0 { a.0.eased_by } else { f64::INFINITY },
            Node::Moved { a, scale, .. } => scale * a.0.eased_by,
            Node::Measured { .. } | Node::Change { .. } => f64::INFINITY,
            _ => 0.0,
        };
        Field(Arc::new(Built { node, bounds, reach, steepness, joined, eased_by, core_steepness }))
    }

    /// Whether joins are anywhere in it.
    pub(crate) fn eased_inside(&self) -> bool {
        self.0.joined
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

    /// How far off the box round it `p` is, and which way that rises, if it
    /// is more than `x`, what a join reads there: a ball fits anywhere out
    /// there, so nothing is ever filled in outside the box.
    fn past_box(&self, p: Vec3, x: f64) -> Option<(f64, Vec3)> {
        let (lo, hi) = self.0.bounds?;
        let to: Vec3 = std::array::from_fn(|k| p[k] - p[k].clamp(lo[k], hi[k]));
        let off = dot(to, to).sqrt();
        (off > 0.0 && off > x + 1e-6).then(|| (off, to.map(|x| x / off)))
    }

    /// The first part joined with, less, or intersected with all the others at once,
    /// a ball of radius `radius` rounding every seam between any two.
    pub fn blended(parts: Vec<Field>, op: BooleanOp, radius: f64) -> Field {
        match &parts[..] {
            [] => Field::empty(),
            [one] => one.clone(),
            [a, b] => Field::boolean(a, b, op, Edge::Round(radius)),
            [first, rest @ ..] if !(radius > 0.0) => rest.iter().fold(first.clone(), |a, b| Field::boolean(&a, b, op, Edge::Sharp)),
            _ => Field::new(Node::Blend { parts, op, radius }),
        }
    }

    /// The parts of a [`Node::Blend`] as the solids it is the intersection of
    /// (a union is its complement's), with their values at `p` by `value`.
    /// Parts too far off to matter are left out; with `outside`, to a value
    /// that is exact outside the intersection as well.
    fn sides(parts: &[Field], op: BooleanOp, p: Vec3, size: f64, outside: bool, mut value: impl FnMut(&Field, f64) -> (f64, Option<Vec3>)) -> Vec<Side<'_>> {
        let sign = |i: usize| if op == BooleanOp::Union || (op == BooleanOp::Subtract && i > 0) { -1.0 } else { 1.0 };
        let mut out = Vec::with_capacity(parts.len());
        // The largest so far, and the parts passed over with no more than
        // what they can come to. One can matter after all once the largest
        // is known.
        let mut sharp = f64::NEG_INFINITY;
        let matters = |most: f64, sharp: f64| most >= sharp || most + if outside { sharp } else { sharp.min(0.0) } > -ROUND_REACH * size;
        let mut passed: Vec<(usize, f64)> = Vec::new();
        for (i, f) in parts.iter().enumerate() {
            let s = sign(i);
            let most = if s < 0.0 { -f.at_least(p) } else { f64::INFINITY };
            if !matters(most, sharp) {
                passed.push((i, most));
                continue;
            }
            let (x, slope) = value(f, s);
            sharp = sharp.max(s * x);
            out.push((f, s, s * x, slope));
        }
        for (i, most) in passed {
            if matters(most, sharp) {
                let (x, slope) = value(&parts[i], sign(i));
                sharp = sharp.max(sign(i) * x);
                out.push((&parts[i], sign(i), sign(i) * x, slope));
            }
        }
        out
    }

    /// A union's two values at `p` by `value`; a part so far off that it
    /// can't matter, nor meet the other within `reach`, isn't looked at and
    /// reads as endlessly far. With `inside`, nor to a value that is exact
    /// inside the union.
    fn either<T>(a: &Field, b: &Field, p: Vec3, reach: f64, inside: bool, value: impl Fn(&Field) -> (f64, T), none: T) -> ((f64, T), (f64, T)) {
        let (far_a, far_b) = (a.at_least(p), b.at_least(p));
        let size = |x: &(f64, T)| if inside { x.0.abs() } else { x.0.max(0.0) };
        if far_a <= far_b {
            let x = value(a);
            let y = if far_b > size(&x) + reach { (f64::INFINITY, none) } else { value(b) };
            (x, y)
        } else {
            let y = value(b);
            let x = if far_a > size(&y) + reach { (f64::INFINITY, none) } else { value(a) };
            (x, y)
        }
    }

    /// The value at `p`, and the slope too where asking for that later would
    /// go through the same joins all over again.
    fn measure(&self, p: Vec3, exact: Exact) -> (f64, Option<Vec3>) {
        if self.0.joined {
            let (x, g) = self.gaze(p, exact);
            return (x, Some(g));
        }
        (self.read(p, exact), None)
    }

    /// To use in several places of a tree, by cloning it.
    pub fn shared(self) -> Field {
        static NEXT: AtomicUsize = AtomicUsize::new(1);
        match &self.0.node {
            Node::Shared { .. } | Node::Empty | Node::Sphere { .. } | Node::Cuboid { .. } => self,
            _ => Field::new(Node::Shared { a: self, id: NEXT.fetch_add(1, Ordering::Relaxed) }),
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

    /// A mesh from a file, looked over and mended.
    pub fn sculpt(mesh: Arc<SculptSdf>) -> Field {
        Field::new(Node::Sculpt(mesh))
    }

    /// What this, made from `base` by joining things to it with eased seams,
    /// has more than `base`: the things and the seams' filling, a little of
    /// it sunk into `base`. It leaves out where that is less than
    /// [`STEP`] thick, so joined to `base`'s own mesh it gives the eased
    /// solid and leaves all the rest of that mesh as it is. What was joined
    /// is `near.0`, and no seam reaches further from it than `near.1`.
    pub(crate) fn added(&self, base: &Field, near: Option<(Field, f64)>) -> Field {
        Field::new(Node::Change { whole: self.clone(), base: base.clone(), near: near.map(|(f, r)| (f, r + INTO)), sign: 1.0 })
    }

    /// The same for this made from `base` by cutting: what is gone, and a
    /// little of the air round it.
    pub(crate) fn taken(&self, base: &Field, near: Option<(Field, f64)>) -> Field {
        Field::new(Node::Change { whole: self.clone(), base: base.clone(), near: near.map(|(f, r)| (f, r + INTO)), sign: -1.0 })
    }

    /// What of it lies on the plane through `at` square to `normal`, carried
    /// along `along` both ways without end.
    pub fn section(&self, at: Vec3, normal: Vec3, along: Vec3) -> Result<Field, String> {
        let flat = unit(normal).ok_or("a section's plane has no direction")?;
        let along = unit(along).ok_or("a section needs a direction to go on in")?;
        let lean = dot(flat, along);
        if lean.abs() < 0.05 {
            return Err("a section can't go on along its own plane".into());
        }
        Ok(Field::new(Node::Section { a: self.clone(), flat, level: dot(flat, at), along: along.map(|x| x / lean) }))
    }

    /// The same solid, but how deep a point is in it is measured from a mesh
    /// of its surface with cells of this size, not from its pieces: a join
    /// reads no deeper than the deepest of them, and steps where an eased
    /// seam begins.
    pub fn measured(&self, cell: f64) -> Result<Field, String> {
        let mesh = crate::mesh::build(self, cell);
        if mesh.indices.is_empty() {
            return Err("there is nothing in it to measure".into());
        }
        Ok(Field::new(Node::Measured { a: self.clone(), mesh: Arc::new(MeshSdf::new(&mesh)?) }))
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
            Node::Bool { a, b, .. } | Node::Swell { a, near: b, .. } | Node::Change { whole: a, base: b, .. } => a.off().max(b.off()),
            Node::Blend { parts, .. } => parts.iter().map(Field::off).fold(0.0, f64::max),
            Node::Shell { a, .. } | Node::Grow { a, .. } | Node::Shared { a, .. } | Node::Measured { a, .. } | Node::Section { a, .. } => a.off(),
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
            Node::Empty | Node::Sampled { .. } | Node::Sculpt(_) | Node::Sphere { .. } | Node::RoundCone { .. } | Node::Ellipsoid { .. } | Node::Tube(_) => self.clone(),
            Node::Cuboid { center, half, round } => match edge {
                Edge::Round(r) => Field::new(Node::Cuboid { center: *center, half: *half, round: round.max(r.min(half.iter().copied().fold(f64::INFINITY, f64::min))) }),
                _ => self.clone(),
            },
            Node::Extrude { frame, shape, lo, hi, rim } => {
                Field::new(Node::Extrude { frame: *frame, shape: shape.eased(size, chamfer), lo: *lo, hi: *hi, rim: pick(*rim) })
            }
            Node::Revolve { turn, shape } => Field::new(Node::Revolve { turn: *turn, shape: shape.eased(size, chamfer) }),
            Node::Bool { a, b, op, edge: own } => Field::new(Node::Bool { a: a.eased(edge), b: b.eased(edge), op: *op, edge: pick(*own) }),
            Node::Blend { parts, op, radius } => Field::new(Node::Blend { parts: parts.iter().map(|f| f.eased(edge)).collect(), op: *op, radius: *radius }),
            Node::Shell { a, thickness, open } => Field::new(Node::Shell { a: a.eased(edge), thickness: *thickness, open: open.clone() }),
            Node::Moved { a, back, there, scale } => a.eased(edge.scaled(1.0 / scale)).moved(*back, *there, *scale),
            Node::Grow { a, by } => Field::new(Node::Grow { a: a.eased(edge), by: *by }),
            Node::Swell { a, near, by, reach } => a.eased(edge).swollen(near, *by, *reach),
            Node::Shared { a, .. } => a.eased(edge).shared(),
            Node::Section { a, flat, level, along } => Field::new(Node::Section { a: a.eased(edge), flat: *flat, level: *level, along: *along }),
            // Its edges are its surface's, which is made already.
            Node::Measured { .. } | Node::Change { .. } => self.clone(),
        }
    }

    /// Signed distance at `p`: negative inside. Exact on flat and round
    /// faces; near where operations meet it can read short (never long).
    pub fn eval(&self, p: Vec3) -> f64 {
        self.read(p, Exact::BOTH)
    }

    /// What a mesher needs of [`Field::eval`]: the same surface and the same
    /// inside, but outside an eased join no more than a value that is no
    /// longer than the distance, which takes no search.
    pub(crate) fn skin(&self, p: Vec3) -> f64 {
        self.read(p, Exact::NEITHER)
    }

    /// The values two or more parts have at `p`, as sides of an intersection,
    /// made exact where that matters to the edge.
    fn sharpen(sides: &mut [Side], p: Vec3, edge: Edge) {
        let (sharp, second) = sides.iter().fold((f64::NEG_INFINITY, f64::NEG_INFINITY), |(a, b), s| if s.2 > a { (s.2, a) } else { (a, b.max(s.2)) });
        if edge != Edge::Sharp && sharp <= 0.0 && sharp >= -edge.size() && second + sharp > -edge.reach() {
            for (f, sign, x, slope) in sides.iter_mut().filter(|s| s.0 .0.joined && s.2 < 0.0) {
                *x = *sign * match slope {
                    Some(slope) => {
                        let (x, g) = f.gaze(p, Exact::under(*sign));
                        *slope = g;
                        x
                    }
                    None => f.read(p, Exact::under(*sign)),
                };
            }
        }
    }

    /// The value at `p`, `exact` on the sides that says.
    fn read(&self, p: Vec3, exact: Exact) -> f64 {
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
                let ((x, _), (y, _)) = Field::either(a, b, p, edge.reach(), exact.inside, |f| (f.read(p, exact), ()), ());
                let mut sides = [(a, -1.0, -x, None), (b, -1.0, -y, None)];
                if !exact.outside {
                    Field::sharpen(&mut sides, p, *edge);
                }
                let x = -ease(p, &sides, *edge, false, exact.inside).0;
                self.past_box(p, x).map_or(x, |off| off.0)
            }
            Node::Bool { a, b, op, edge } => {
                // A cut is an intersection with what isn't in `b`.
                let sb = if *op == BooleanOp::Subtract { -1.0 } else { 1.0 };
                let x = a.read(p, exact);
                if sb < 0.0 && b.at_least(p) > (-x).max(edge.reach() + x) {
                    return x;
                }
                let y = b.read(p, if sb < 0.0 { exact.flipped() } else { exact });
                let mut sides = [(a, 1.0, x, None), (b, sb, sb * y, None)];
                if !exact.inside {
                    Field::sharpen(&mut sides, p, *edge);
                }
                ease(p, &sides, *edge, false, exact.outside).0
            }
            Node::Blend { parts, op, radius } => {
                let (flip, past, under) = if *op == BooleanOp::Union { (-1.0, exact.inside, exact.outside) } else { (1.0, exact.outside, exact.inside) };
                let mut sides = Field::sides(parts, *op, p, *radius, past, |f, sign| (f.read(p, if sign * flip < 0.0 { exact.flipped() } else { exact }), None));
                if !under {
                    Field::sharpen(&mut sides, p, Edge::Round(*radius));
                }
                let x = flip * ease(p, &sides, Edge::Round(*radius), false, past).0;
                if flip < 0.0 { self.past_box(p, x).map_or(x, |off| off.0) } else { x }
            }
            Node::Shell { a, thickness, open } => hollowed(a.eval(p), p, *thickness, open, |q| a.eval(q)),
            Node::Moved { a, back, scale, .. } => scale * a.read(back.apply(p), exact),
            Node::Sampled { mesh, .. } => mesh.distance(p).0,
            Node::Sculpt(mesh) => mesh.distance(p).0,
            Node::Change { whole, base, sign, .. } => {
                let own = sign * base.eval(p);
                if own >= OUT {
                    let x = sign * whole.eval(p);
                    return x.max(x - own + STEP);
                }
                // Under the base's surface it is as it is just outside.
                let Some(up) = unit(base.look(p).1.map(|g| sign * g)) else { return -own };
                let q = add_scaled(p, up, OUT - own);
                // Along the surface it changes as fast as both do together.
                ((sign * (whole.eval(q) - base.eval(q)) + STEP) / 3.0).max(-own - INTO)
            }
            Node::Grow { a, by } => a.eval(p) - by,
            Node::Swell { a, near, by, reach } => {
                let (value, steeper) = swell(a.eval(p), near.eval(p), *by, *reach);
                value / steeper
            }
            Node::Ellipsoid { center, radii } => ellipsoid(sub(p, *center), *radii).0,
            Node::Tube(tube) => tube.distance(p).0,
            Node::Shared { a, id } => once(*id, p, |s| &mut s.value[exact.index()], || a.read(p, exact)),
            // Seen aslant the plane, everything on it is nearer together.
            Node::Section { a, flat, level, along } => a.read(add_scaled(p, *along, level - dot(*flat, p)), exact) / dot(*along, *along).sqrt(),
            Node::Measured { a, mesh } => {
                let deep = mesh.distance(p).0;
                let t = under(deep);
                // Inside, what the mesh says takes over anyway.
                let mut x = a.read(p, Exact::NEITHER);
                if exact.outside && x >= 0.0 {
                    x = a.eval(p);
                }
                // Which side of its surface a point is on, it knows better.
                if t == 0.0 || x >= 0.0 { x } else { (1.0 - t) * x + t * deep }
            }
            Node::Sphere { center, radius } => fission_kernel::dist(p, *center) - radius,
            Node::RoundCone { a, b, ra, rb } => round_cone(p, *a, *b, *ra, *rb).0,
            Node::Cuboid { center, half, round } => {
                let q: Vec3 = std::array::from_fn(|k| (p[k] - center[k]).abs() - half[k] + round);
                let out = q.map(|x| x.max(0.0));
                dot(out, out).sqrt() + q[0].max(q[1]).max(q[2]).min(0.0) - round
            }
        }
    }

    /// [`Field::eval`], and how it changes per mm along each axis at `p`. On
    /// an edge, where that depends on the side, it is one side's.
    pub fn look(&self, p: Vec3) -> (f64, Vec3) {
        self.gaze(p, Exact::BOTH)
    }

    /// The same of [`Field::skin`].
    pub(crate) fn skin_look(&self, p: Vec3) -> (f64, Vec3) {
        self.gaze(p, Exact::NEITHER)
    }

    fn gaze(&self, p: Vec3, exact: Exact) -> (f64, Vec3) {
        let neg = |(x, g): (f64, Vec3)| (-x, g.map(|g| -g));
        let eased = |sides: &mut [Side], edge: Edge, exact: Exact| {
            if !exact.inside {
                Field::sharpen(sides, p, edge);
            }
            ease(p, sides, edge, true, exact.outside)
        };
        // A chamfer's slope is that of flat faces, which will do by the
        // surface. Off a curved one the value itself says better.
        let measured = |out: f64, edge: Edge, wanted: bool| wanted && out > 0.0 && matches!(edge, Edge::Chamfer(_));
        match &self.0.node {
            Node::Bool { a, b, op: BooleanOp::Union, edge } => {
                let ((x, gx), (y, gy)) = Field::either(a, b, p, edge.reach(), exact.inside, |f| f.measure(p, exact), None);
                let (x, g) = neg(eased(&mut [(a, -1.0, -x, gx), (b, -1.0, -y, gy)], *edge, exact.flipped()));
                if let Some(off) = self.past_box(p, x) {
                    return off;
                }
                (x, if measured(-x, *edge, exact.inside) { self.slope(p, x) } else { g })
            }
            Node::Bool { a, b, op, edge } => {
                let sb = if *op == BooleanOp::Subtract { -1.0 } else { 1.0 };
                let (x, gx) = a.measure(p, exact);
                if sb < 0.0 && b.at_least(p) > (-x).max(edge.reach() + x) {
                    return (x, gx.unwrap_or_else(|| a.gaze(p, exact).1));
                }
                let (y, gy) = b.measure(p, if sb < 0.0 { exact.flipped() } else { exact });
                let (x, g) = eased(&mut [(a, 1.0, x, gx), (b, sb, sb * y, gy)], *edge, exact);
                (x, if measured(x, *edge, exact.outside) { self.slope(p, x) } else { g })
            }
            Node::Blend { parts, op, radius } => {
                let flip = if *op == BooleanOp::Union { -1.0 } else { 1.0 };
                let own = if flip < 0.0 { exact.flipped() } else { exact };
                let mut sides = Field::sides(parts, *op, p, *radius, own.outside, |f, sign| f.measure(p, if sign < 0.0 { own.flipped() } else { own }));
                let out = eased(&mut sides, Edge::Round(*radius), own);
                if *op != BooleanOp::Union {
                    return out;
                }
                let out = neg(out);
                self.past_box(p, out.0).unwrap_or(out)
            }
            Node::Shell { a, thickness, open } if open.is_empty() => {
                let (d, g) = a.look(p);
                if d >= -(d + thickness) { (d, g) } else { neg((d + thickness, g)) }
            }
            Node::Moved { a, back, scale, .. } => {
                let (x, g) = a.gaze(back.apply(p), exact);
                (scale * x, std::array::from_fn(|k| scale * (0..3).map(|i| back.m[i][k] * g[i]).sum::<f64>()))
            }
            Node::Grow { a, by } => {
                let (x, g) = a.look(p);
                (x - by, g)
            }
            Node::Swell { a, near, by, reach } => {
                let ((x, g), (d, toward)) = (a.look(p), near.look(p));
                let (value, steeper) = swell(x, d, *by, *reach);
                let t = (d / reach).clamp(0.0, 1.0);
                // From the swelling, then from the scale it is divided by.
                let bend = if d > 0.0 { 6.0 * by.abs() / (reach * reach) * (1.0 - 2.0 * t) * f64::from(t < 1.0) } else { 0.0 };
                let along = (by / reach * 6.0 * t * (1.0 - t) - value / steeper * bend) / steeper;
                (value / steeper, add_scaled(g.map(|x| x / steeper), toward, along))
            }
            Node::Sampled { mesh, .. } => mesh.distance(p),
            Node::Sculpt(mesh) => mesh.distance(p),
            Node::Ellipsoid { center, radii } => ellipsoid(sub(p, *center), *radii),
            Node::Tube(tube) => tube.distance(p),
            Node::Shared { a, id } => once(*id, p, |s| &mut s.look[exact.index()], || a.gaze(p, exact)),
            Node::Measured { a, mesh } => {
                let (deep, down) = mesh.distance(p);
                let t = under(deep);
                if t == 1.0 {
                    return if a.read(p, Exact::NEITHER) >= 0.0 { a.gaze(p, exact) } else { (deep, down) };
                }
                let (mut x, mut g) = a.gaze(p, Exact::NEITHER);
                if exact.outside && x >= 0.0 {
                    (x, g) = a.gaze(p, Exact::BOTH);
                }
                if t == 0.0 || x >= 0.0 { (x, g) } else { ((1.0 - t) * x + t * deep, add_scaled(g, sub(down, g), t)) }
            }
            Node::Sphere { center, .. } => (self.eval(p), away(p, *center)),
            Node::RoundCone { a, b, ra, rb } => round_cone(p, *a, *b, *ra, *rb),
            Node::Cuboid { center, half, round } => {
                let v = sub(p, *center);
                let q: Vec3 = std::array::from_fn(|k| v[k].abs() - half[k] + round);
                let out = q.map(|x| x.max(0.0));
                let most = q[0].max(q[1]).max(q[2]);
                let way = unit(out).unwrap_or_else(|| q.map(|x| f64::from(x == most)));
                (self.eval(p), std::array::from_fn(|k| way[k] * v[k].signum()))
            }
            _ => {
                let x = self.eval(p);
                (x, self.slope(p, x))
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

    /// Which rounded seam makes the value jump between `p` and `q`, two
    /// points right by each other: its operation and radius. That is where
    /// its ball fits nowhere near.
    pub(crate) fn jumps_at(&self, p: Vec3, q: Vec3) -> Option<(BooleanOp, f64)> {
        let (x, y) = (self.eval(p), self.eval(q));
        // Far more than any slope makes of it.
        if (x - y).abs() < 0.05 + 100.0 * fission_kernel::dist(p, q) {
            return None;
        }
        let both = |a: &Field, b: &Field| a.jumps_at(p, q).or_else(|| b.jumps_at(p, q));
        // Its ball may have run into a jump in one of its own parts.
        let within = |parts: &[&Field], op: BooleanOp, radius: f64| {
            let round = || parts.iter().find_map(|f| f.jumps_near(p, 2.0 * radius));
            parts.iter().find_map(|f| f.jumps_at(p, q)).or_else(round).or((radius > 0.0).then_some((op, radius)))
        };
        match &self.0.node {
            Node::Bool { a, b, op, edge } => within(&[a, b], *op, if let Edge::Round(r) = edge { *r } else { 0.0 }),
            Node::Blend { parts, op, radius } => within(&parts.iter().collect::<Vec<_>>(), *op, *radius),
            Node::Moved { a, back, scale, .. } => a.jumps_at(back.apply(p), back.apply(q)).map(|(op, r)| (op, r * scale)),
            Node::Shell { a, .. } | Node::Grow { a, .. } | Node::Shared { a, .. } | Node::Measured { a, .. } => a.jumps_at(p, q),
            Node::Swell { a, near, .. } => both(a, near),
            Node::Section { a, flat, level, along } => {
                let [p, q] = [p, q].map(|p| add_scaled(p, *along, level - dot(*flat, p)));
                a.jumps_at(p, q)
            }
            _ => None,
        }
    }

    /// [`Field::jumps_at`] somewhere up to `far` from `p`.
    fn jumps_near(&self, p: Vec3, far: f64) -> Option<(BooleanOp, f64)> {
        const STEPS: usize = 32;
        if !self.0.joined {
            return None;
        }
        LOOK_ROUND.iter().find_map(|way| {
            let at = |t: f64| add_scaled(p, *way, t * far / dot(*way, *way).sqrt());
            let step = 1.0 / STEPS as f64;
            let mut was = self.eval(p);
            (0..STEPS).find_map(|i| {
                let now = self.eval(at((i + 1) as f64 * step));
                let from = std::mem::replace(&mut was, now);
                if (now - from).abs() < 0.05 + 2.0 * step * far {
                    return None;
                }
                let (mut a, mut b, mut x, mut y) = (i as f64 * step, (i + 1) as f64 * step, from, now);
                for _ in 0..12 {
                    let middle = (a + b) / 2.0;
                    let z = self.eval(at(middle));
                    if (z - x).abs() > (y - z).abs() { (b, y) = (middle, z) } else { (a, x) = (middle, z) }
                }
                self.jumps_at(at(a), at(b))
            })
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
                    BooleanOp::Union => {
                        let ((x, _), (y, _)) = Field::either(a, b, p, edge.reach(), false, |f| (f.guard(p), ()), ());
                        (x, y)
                    }
                    _ => (a.guard(p), b.guard(p)),
                };
                let (x, y) = (sa * x, sb * y);
                flip * match edge {
                    Edge::Sharp => x.max(y),
                    edge => eased_guard([x, y].into_iter(), *edge),
                }
            }
            Node::Blend { parts, op, radius } => {
                let flip = if *op == BooleanOp::Union { -1.0 } else { 1.0 };
                flip * eased_guard(Field::sides(parts, *op, p, *radius, false, |f, _| (f.guard(p), None)).iter().map(|s| s.2), Edge::Round(*radius))
            }
            Node::Moved { a, back, scale, .. } => scale * a.guard(back.apply(p)),
            Node::Shared { a, id } => once(*id, p, |s| &mut s.guard, || a.guard(p)),
            // These set their surface by the value itself, away from where
            // it is zero, so how fast it changes counts, eased or not. And
            // where a ball fits nowhere an eased one changes at once.
            Node::Shell { a, .. } | Node::Grow { a, .. } if a.0.eased_by == f64::INFINITY => self.eval(p) / a.steepness(),
            Node::Shell { a, .. } | Node::Grow { a, .. } => {
                let (x, free) = self.core(p);
                room_of(x, free, self.0.eased_by, a.0.core_steepness)
            }
            Node::Swell { a, near, by, reach } if self.0.eased_by == f64::INFINITY => swell(a.eval(p), near.eval(p), *by, *reach).0 / swell_slope(a, near, *by, *reach),
            Node::Swell { a, near, by, reach } => {
                let (x, free) = a.core(p);
                room_of(swell(x, near.eval(p), *by, *reach).0, free, self.0.eased_by, swell_steepness(a, near, *by, *reach))
            }
            // It is inside the whole, and by what made it.
            Node::Change { whole, near, sign, .. } => {
                let off = near.as_ref().map_or(0.0, |(near, reach)| near.guard(p) - reach);
                if off > 0.0 { off } else { (sign * whole.guard(p)).max(0.0) }
            }
            _ => self.eval(p),
        }
    }

    /// The value at `p` with every edge in it sharp, and how far round `p`
    /// no edge being eased makes a difference to it.
    fn core(&self, p: Vec3) -> (f64, f64) {
        if self.0.eased_by == 0.0 {
            return (self.eval(p), f64::INFINITY);
        }
        let of_sides = |sides: &[(f64, f64, f64)], edge: Edge| {
            let (sharp, second) = sides.iter().fold((f64::NEG_INFINITY, f64::NEG_INFINITY), |(a, b), s| if s.0 > a { (s.0, a) } else { (a, b.max(s.0)) });
            let apart = -edge.reach() - sharp;
            let mut free = match edge {
                Edge::Round(r) => ((apart - second) / 2.0).max(-sharp - r).max(sharp - FADES.1 * r),
                _ => f64::INFINITY,
            };
            // A part too far off to be the nearest, or to meet it, may do as
            // it likes.
            for (x, own, eased_by) in sides {
                free = free.min(own.max((sharp.min(apart) - x - eased_by) / 2.0));
            }
            (sharp, free.max(0.0) / self.0.core_steepness)
        };
        let side = |f: &Field, sign: f64| {
            let (x, free) = f.core(p);
            (sign * x, free, f.0.eased_by)
        };
        match &self.0.node {
            Node::Bool { a, b, op, edge } => {
                let (sa, sb) = (if *op == BooleanOp::Union { -1.0 } else { 1.0 }, if *op == BooleanOp::Intersect { 1.0 } else { -1.0 });
                let (x, free) = of_sides(&[side(a, sa), side(b, sb)], *edge);
                (sa * x, free)
            }
            Node::Blend { parts, op, radius } => {
                let flip = if *op == BooleanOp::Union { -1.0 } else { 1.0 };
                let sides: Vec<_> = parts.iter().enumerate().map(|(i, f)| side(f, if i > 0 && *op == BooleanOp::Subtract { -1.0 } else { flip })).collect();
                let (x, free) = of_sides(&sides, Edge::Round(*radius));
                (flip * x, free)
            }
            Node::Shell { a, thickness, open } => {
                let (d, mut free) = a.core(p);
                let x = hollowed(d, p, *thickness, open, |q| {
                    let (d, too) = a.core(q);
                    free = free.min(too);
                    d
                });
                (x, free)
            }
            Node::Moved { a, back, scale, .. } => {
                let (x, free) = a.core(back.apply(p));
                (scale * x, scale * free)
            }
            Node::Grow { a, by } => {
                let (x, free) = a.core(p);
                (x - by, free)
            }
            Node::Swell { a, near, by, reach } => {
                let (x, free) = a.core(p);
                let (value, steeper) = swell(x, near.eval(p), *by, *reach);
                (value / steeper, free)
            }
            Node::Shared { a, .. } => a.core(p),
            Node::Section { a, flat, level, along } => {
                let (x, free) = a.core(add_scaled(p, *along, level - dot(*flat, p)));
                let slant = dot(*along, *along).sqrt();
                (x / slant, free / slant)
            }
            _ => (self.eval(p), 0.0),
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
        // All along the arc, up to near where the ball touches the floor.
        for x in [2.4, 2.7, 3.0, 3.3, 3.4] {
            let z = r - (r * r - (center[0] - x) * (center[0] - x)).sqrt();
            assert!(joined.eval([x, 0.0, z]).abs() < 1e-6, "{x}: {}", joined.eval([x, 0.0, z]));
        }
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

    /// The steepest change of `f` across its surface, between points `h` apart, with
    /// where and how many are steep: a value that jumps there tears the surface.
    fn steepest(f: &Field, lo: Vec3, hi: Vec3, h: f64) -> (f64, Vec3, usize) {
        let n: [usize; 3] = std::array::from_fn(|k| ((hi[k] - lo[k]) / h) as usize + 1);
        let (mut worst, mut at, mut count) = (0.0, lo, 0);
        for i in 0..n[0] {
            for j in 0..n[1] {
                let mut last = f64::NAN;
                for k in 0..n[2] {
                    let p = [lo[0] + i as f64 * h, lo[1] + j as f64 * h, lo[2] + k as f64 * h];
                    let v = f.eval(p);
                    if (v < 0.0) != (last < 0.0) && !last.is_nan() {
                        let s = (v - last).abs() / h;
                        count += (s > 1.2) as usize;
                        if s > worst {
                            (worst, at) = (s, p);
                        }
                    }
                    last = v;
                }
            }
        }
        (worst, at, count)
    }

    #[test]
    fn blends_do_not_tear_where_the_ball_rests_on_more_than_two_places() {
        let skin = Field::capsule([0.0, -5.0, 0.0], [0.0, 115.0, 0.0], 39.4, 33.4);
        let rib = |deg: f64, r: f64| {
            let at = |y: f64, deg: f64| { let q = 36.4 + (55.0 - y) / 20.0 + 0.7; ([q * deg.to_radians().sin(), y, q * deg.to_radians().cos()], r) };
            Field::shape(&fission_kernel::Shape::Tube { points: (0..30).map(|i| at(i as f64 * 4.0 - 3.0, deg + 10.0 * (i as f64 / 5.0).sin())).collect() }).unwrap()
        };
        let mound = Field::shape(&fission_kernel::Shape::Ellipsoid { center: [0.0, 55.0, 31.0], radii: [27.0, 46.0, 11.4] }).unwrap();
        let join = |a: &Field, b: &Field, r: f64| Field::boolean(a, b, BooleanOp::Union, Edge::Round(r));
        let two = join(&rib(24.0, 2.4), &rib(50.0, 2.4), 3.0);
        let all = Field::boolean(&two, &two.mirrored([0.0; 3], [1.0, 0.0, 0.0]), BooleanOp::Union, Edge::Sharp);
        // Ribs closer together than the blend between them and the skin, by
        // themselves, blended to each other, and over a skin blended already.
        for (name, f) in [
            ("one rib", join(&skin, &rib(35.0, 2.4), 9.0)),
            ("two ribs", join(&skin, &two, 9.0)),
            ("all at once", Field::blended(vec![skin.clone(), mound.clone(), all.clone()], BooleanOp::Union, 9.0)),
            ("thick ribs", Field::blended(vec![skin.clone(), mound.clone(), {
                let two = join(&rib(24.0, 3.6), &rib(50.0, 3.6), 3.0);
                Field::boolean(&two, &two.mirrored([0.0; 3], [1.0, 0.0, 0.0]), BooleanOp::Union, Edge::Sharp)
            }], BooleanOp::Union, 9.0)),
            ("ribs and a mound", join(&join(&skin, &mound, 9.0), &all, 9.0)),
        ] {
            let (worst, at, count) = steepest(&f, [10.0, 20.0, 20.0], [34.0, 45.0, 42.0], 0.5);
            assert!(count == 0, "{name}: {count} jumps, {worst} at {at:?}");
        }
    }

    #[test]
    fn slopes_are_those_of_the_value() {
        use fission_kernel::Shape;
        let rod = Field::capsule([-10.0, 0.0, 0.0], [12.0, 3.0, 4.0], 5.0, 2.0);
        let ball = Field::sphere([3.0, 4.0, 5.0], 6.0);
        let egg = Field::shape(&Shape::Ellipsoid { center: [1.0, 0.0, -2.0], radii: [9.0, 6.0, 4.0] }).unwrap();
        let tube = Field::shape(&Shape::Tube { points: vec![([-8.0, 4.0, 0.0], 2.0), ([0.0, 6.0, 1.0], 3.0), ([9.0, 2.0, 3.0], 1.5)] }).unwrap();
        let cube = Field::cuboid([0.0, -3.0, 2.0], [14.0, 9.0, 6.0], 1.5);
        let mesh = Field::sampled(&crate::mesh::build(&egg, 1.5), 0.0).unwrap();
        let join = Field::blended(vec![rod.clone(), ball.clone(), cube.clone()], BooleanOp::Union, 3.0);
        for (name, f) in [
            ("rod", rod.clone()),
            ("egg", egg.clone()),
            ("tube", tube.clone()),
            ("cube", cube.clone()),
            ("mesh", mesh),
            ("blend", join.clone()),
            ("nested", Field::blended(vec![join.clone(), tube.clone(), egg.clone()], BooleanOp::Union, 2.0)),
            ("cut", Field::boolean(&ball, &rod, BooleanOp::Subtract, Edge::Round(1.5))),
            ("chamfer", Field::boolean(&ball, &rod, BooleanOp::Subtract, Edge::Chamfer(1.5))),
            ("shell", egg.shell(1.0, &[])),
            ("grown", join.grown(1.2)),
            ("swollen", rod.swollen(&ball, 2.0, 8.0)),
            ("moved", egg.rotated([1.0; 3], [1.0, 2.0, 0.5], 40.0).mirrored([0.0; 3], [1.0, 1.0, 0.0]).scaled([2.0; 3], 1.7)),
        ] {
            let (mut off, mut count) = (0, 0);
            for i in 0..2000 {
                let t = i as f64;
                let p = [14.0 * (t * 0.71).sin(), 11.0 * (t * 1.37).sin(), 9.0 * (t * 2.11).sin()];
                let (x, g) = f.look(p);
                assert_eq!(x, f.eval(p), "{name} at {p:?}");
                count += 1;
                // Both ways, to leave out the creases between regions.
                let h = 1e-4;
                let step = |k: usize, h: f64| { let mut q = p; q[k] += h; f.eval(q) };
                let wrong = (0..3).any(|k| {
                    let (ahead, behind) = ((step(k, h) - x) / h, (x - step(k, -h)) / h);
                    (ahead - behind).abs() < 1e-3 && (ahead - g[k]).abs() > 0.02
                });
                off += wrong as usize;
            }
            assert!(off * 100 <= count, "{name}: {off} of {count} slopes are off");
        }
    }

    #[test]
    fn a_measured_join_is_as_deep_as_it_looks() {
        let block = |lo: [f64; 2], hi: [f64; 2], high: f64| Field::extrude(&Profile::rect(Plane::XY, lo, hi), high).unwrap();
        let parts = vec![block([-20.0, -20.0], [20.0, 20.0], 13.0), block([5.0, -10.0], [40.0, 10.0], 30.0), block([-20.0, -20.0], [0.0, 0.0], 14.0)];
        let sharp = Field::blended(parts.clone(), BooleanOp::Union, 0.0);
        let join = Field::blended(parts, BooleanOp::Union, 6.0);
        let whole = join.measured(0.5).unwrap();
        // Half way down where two of them meet, a sharp join says less. An
        // eased one looks further, and says as much.
        let p = [12.0, 3.37, 7.0];
        assert!((whole.eval(p) + 7.0).abs() < 0.05, "{}", whole.eval(p));
        assert!(sharp.eval(p) > -6.7, "{}", sharp.eval(p));
        assert!((join.eval(p) + 7.0).abs() < 0.05, "{}", join.eval(p));
        // The surface is the join's own, and so is the outside.
        for p in [[12.0, 3.37, 31.0], [-25.0, 3.0, 5.0], [1.0, 1.0, 16.5], [6.0, 14.0, 17.0]] {
            assert_eq!(whole.eval(p), join.eval(p), "{p:?}");
        }
        // It changes no faster than a distance all the way in.
        let mut last = f64::NAN;
        for i in 0..400 {
            let d = whole.eval([6.0, 12.0, 20.0 - 0.05 * i as f64]);
            assert!(last.is_nan() || (d - last).abs() < 0.1 || d > 0.0, "{i}: {last} to {d}");
            last = d;
        }
        // And what is left of it, hollowed, is one shell round one hollow.
        let mesh = crate::mesh::build(&whole.shell(2.0, &[]), 0.5);
        let solid = crate::meshbool::MeshSolid::new(&mesh).unwrap();
        assert_eq!((solid.pieces(), solid.genus()), (2, -1));
    }

    #[test]
    fn a_section_goes_straight_on() {
        // A ball, cut half way up: a rod as wide as it is there.
        let rod = Field::sphere([0.0; 3], 10.0).section([0.0, 0.0, 6.0], [0.0, 0.0, 2.0], [0.0, 0.0, -1.0]).unwrap();
        for z in [-50.0, 0.0, 6.0, 80.0] {
            close(rod.eval([8.0, 0.0, z]), 0.0);
            assert!(rod.eval([7.0, 0.0, z]) < 0.0 && rod.eval([0.0, 9.0, z]) > 0.0);
        }
        // On a plane that leans it is still carried along the axis.
        let rod = Field::sphere([0.0; 3], 10.0).section([0.0; 3], [1.0, 0.0, 1.0], [0.0, 0.0, 1.0]).unwrap();
        close(rod.eval([10.0 / 2f64.sqrt(), 0.0, 33.0]), 0.0);
        close(rod.eval([0.0, 10.0, -7.0]), 0.0);
        assert!(Field::sphere([0.0; 3], 1.0).section([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).is_err());
    }
}
