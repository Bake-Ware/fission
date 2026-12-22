//! Exact signed distance to a sketch profile, in its plane.
//!
//! A profile is loops of lines, arcs and circles. Its distance is the nearest
//! boundary curve's, negative inside. Nothing is flattened to polylines, so a
//! 10 mm circle is 10 mm at any mesh resolution.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use fission_kernel::{Profile, Seg2};

type P2 = [f64; 2];

#[derive(Clone, Debug)]
enum Curve {
    Line { a: P2, b: P2 },
    /// From `start` round `c` to `end`, turning `sweep` radians (counter-
    /// clockwise when positive) from angle `a0`.
    Arc { c: P2, r: f64, a0: f64, sweep: f64, start: P2, end: P2 },
    Circle { c: P2, r: f64 },
    /// A line that closes the loop but isn't surface: the part of a revolved
    /// profile that lies on its axis. It bounds the region and has no distance.
    Seam { a: P2, b: P2 },
}

/// A closed region of a plane: one outer loop, any number of holes, and
/// islands in the holes (or beside the first loop): what an odd number of
/// loops go round is in.
#[derive(Clone, Debug)]
pub struct Shape2 {
    outer: Vec<Curve>,
    holes: Vec<Vec<Curve>>,
    lo: P2,
    hi: P2,
    /// Runs of neighbouring curves, to pass over those that are far off.
    runs: Vec<Run>,
}

/// How many curves a run has: few enough to look at, many enough to be
/// worth passing over.
const RUN: usize = 8;

/// Curves `from` to `to` of all, the outer loop's first, and the box
/// they are in.
#[derive(Clone, Copy, Debug)]
struct Run {
    from: usize,
    to: usize,
    lo: P2,
    hi: P2,
}

impl Run {
    /// No curve of it is nearer than the root of this.
    fn at_least2(&self, p: P2) -> f64 {
        let off = |k: usize| (self.lo[k] - p[k]).max(p[k] - self.hi[k]).max(0.0);
        off(0).powi(2) + off(1).powi(2)
    }
}

impl Shape2 {
    pub fn new(profile: &Profile) -> Result<Shape2, String> {
        let (outer, holes) = match profile {
            Profile::Polygon { points, .. } => {
                if points.len() < 3 {
                    return Err("a profile needs at least three points".into());
                }
                let n = points.len();
                ((0..n).map(|i| Curve::Line { a: points[i], b: points[(i + 1) % n] }).collect(), Vec::new())
            }
            Profile::Circle { center, radius, .. } => (vec![Curve::Circle { c: *center, r: *radius }], Vec::new()),
            Profile::Region { outer, holes, .. } => (curves(outer), holes.iter().map(|h| curves(h)).collect()),
        };
        if outer.is_empty() {
            return Err("the profile has no boundary".into());
        }
        Ok(Shape2::from_loops(outer, holes))
    }

    fn from_loops(outer: Vec<Curve>, holes: Vec<Vec<Curve>>) -> Shape2 {
        let all: Vec<&Curve> = outer.iter().chain(holes.iter().flatten()).collect();
        let runs: Vec<Run> = (0..all.len())
            .step_by(RUN)
            .map(|from| {
                let to = (from + RUN).min(all.len());
                let (lo, hi) = Shape2::box_of(&all[from..to]);
                Run { from, to, lo, hi }
            })
            .collect();
        let (lo, hi) = Shape2::box_of(&all);
        Shape2 { outer, holes, lo, hi, runs }
    }

    fn box_of(curves: &[&Curve]) -> (P2, P2) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut grow = |p: P2| {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        };
        for curve in curves {
            match **curve {
                Curve::Line { a, b } | Curve::Seam { a, b } => {
                    grow(a);
                    grow(b);
                }
                Curve::Circle { c, r } => {
                    grow([c[0] - r, c[1] - r]);
                    grow([c[0] + r, c[1] + r]);
                }
                Curve::Arc { c, r, start, end, .. } => {
                    grow(start);
                    grow(end);
                    // And wherever it reaches furthest along an axis.
                    for quarter in 0..4 {
                        let angle = quarter as f64 * FRAC_PI_2;
                        if curve.covers(angle) {
                            grow([c[0] + r * angle.cos(), c[1] + r * angle.sin()]);
                        }
                    }
                }
            }
        }
        (lo, hi)
    }

    /// One of all its curves, the outer loop's first.
    fn curve(&self, i: usize) -> &Curve {
        match self.outer.get(i) {
            Some(curve) => curve,
            None => self.holes.iter().flatten().nth(i - self.outer.len()).expect("a run is of curves there are"),
        }
    }

    /// The box around it.
    pub fn bounds(&self) -> (P2, P2) {
        (self.lo, self.hi)
    }

    /// Distance from `p` to the boundary: negative inside, positive outside.
    pub fn distance(&self, p: P2) -> f64 {
        let mut d2 = f64::INFINITY;
        let mut crossings = 0;
        if self.runs.len() < 3 {
            for curve in self.outer.iter().chain(self.holes.iter().flatten()) {
                d2 = d2.min(curve.distance2(p));
                crossings += curve.crossings(p);
            }
        } else {
            // The likeliest run first, so the others can be passed over.
            let near = |run: &Run| (0..2).map(|k| ((run.lo[k] + run.hi[k]) / 2.0 - p[k]).powi(2)).sum::<f64>();
            let first = (0..self.runs.len()).min_by(|a, b| near(&self.runs[*a]).total_cmp(&near(&self.runs[*b]))).unwrap_or(0);
            let nearest = |run: &Run| (run.from..run.to).map(|i| self.curve(i).distance2(p)).fold(f64::INFINITY, f64::min);
            d2 = nearest(&self.runs[first]);
            for (i, run) in self.runs.iter().enumerate() {
                if i != first && run.at_least2(p) < d2 {
                    d2 = d2.min(nearest(run));
                }
                // The ray towards +x only meets what is level with it and
                // not all behind it.
                if run.lo[1] <= p[1] && p[1] <= run.hi[1] && p[0] <= run.hi[0] {
                    crossings += (run.from..run.to).map(|i| self.curve(i).crossings(p)).sum::<u32>();
                }
            }
        }
        let inside = crossings % 2 == 1;
        let d = d2.sqrt();
        if inside { -d } else { d }
    }

    /// The same region with its lines along the line through `origin` in
    /// direction `dir` turned into seams: a revolve's axis, where the profile
    /// closes but the solid has no surface.
    pub fn seamed(&self, origin: P2, dir: P2) -> Shape2 {
        let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
        let off = |p: P2| ((p[0] - origin[0]) * dir[1] - (p[1] - origin[1]) * dir[0]).abs() / len;
        let seam = |lp: &Vec<Curve>| -> Vec<Curve> {
            lp.iter()
                .map(|curve| match *curve {
                    Curve::Line { a, b } if off(a) < 1e-9 && off(b) < 1e-9 => Curve::Seam { a, b },
                    ref other => other.clone(),
                })
                .collect()
        };
        Shape2::from_loops(seam(&self.outer), self.holes.iter().map(seam).collect())
    }

    /// The same region with every corner between two straight lines rounded
    /// to `radius` (or cut straight across, `radius` back along each line,
    /// with `chamfer`). A corner on a short line gets as much as fits; a
    /// corner at an arc stays sharp.
    pub fn eased(&self, radius: f64, chamfer: bool) -> Shape2 {
        let ease = |lp: &Vec<Curve>| ease_loop(lp, radius, chamfer);
        Shape2::from_loops(ease(&self.outer), self.holes.iter().map(ease).collect())
    }
}

fn curves(segs: &[Seg2]) -> Vec<Curve> {
    segs.iter()
        .map(|seg| match *seg {
            Seg2::Line(a, b) => Curve::Line { a, b },
            Seg2::Circle { center, radius } => Curve::Circle { c: center, r: radius },
            Seg2::Arc { start, mid, end } => arc_through(start, mid, end),
        })
        .collect()
}

/// The arc from `start` through `mid` to `end` (a line if they're in a row).
fn arc_through(start: P2, mid: P2, end: P2) -> Curve {
    let [a, b, c] = [start, mid, end];
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    let scale = dist2(a, b).max(dist2(b, c)).max(1e-300);
    if d.abs() < 1e-12 * scale {
        return Curve::Line { a: start, b: end };
    }
    let sq = |p: P2| p[0] * p[0] + p[1] * p[1];
    let center = [
        (sq(a) * (b[1] - c[1]) + sq(b) * (c[1] - a[1]) + sq(c) * (a[1] - b[1])) / d,
        (sq(a) * (c[0] - b[0]) + sq(b) * (a[0] - c[0]) + sq(c) * (b[0] - a[0])) / d,
    ];
    let r = dist2(center, a).sqrt();
    let a0 = (a[1] - center[1]).atan2(a[0] - center[0]);
    let a1 = (c[1] - center[1]).atan2(c[0] - center[0]);
    // `d` is twice the signed area of start, mid, end: positive when the arc
    // turns counter-clockwise.
    let mut sweep = if d > 0.0 { (a1 - a0).rem_euclid(TAU) } else { -(a0 - a1).rem_euclid(TAU) };
    if sweep == 0.0 {
        sweep = TAU.copysign(d);
    }
    Curve::Arc { c: center, r, a0, sweep, start, end }
}

fn dist2(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

impl Curve {
    /// Whether an arc passes the point at `angle` round its center.
    fn covers(&self, angle: f64) -> bool {
        match *self {
            Curve::Arc { a0, sweep, .. } => {
                let along = if sweep >= 0.0 { (angle - a0).rem_euclid(TAU) } else { (a0 - angle).rem_euclid(TAU) };
                along <= sweep.abs()
            }
            _ => true,
        }
    }

    /// Squared distance from `p` to the curve.
    fn distance2(&self, p: P2) -> f64 {
        match *self {
            Curve::Seam { .. } => f64::INFINITY,
            Curve::Line { a, b } => {
                let ab = [b[0] - a[0], b[1] - a[1]];
                let len2 = ab[0] * ab[0] + ab[1] * ab[1];
                let t = if len2 == 0.0 { 0.0 } else { (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len2).clamp(0.0, 1.0) };
                dist2(p, [a[0] + ab[0] * t, a[1] + ab[1] * t])
            }
            Curve::Circle { c, r } => (dist2(p, c).sqrt() - r).powi(2),
            Curve::Arc { c, r, start, end, .. } => {
                if self.covers((p[1] - c[1]).atan2(p[0] - c[0])) {
                    (dist2(p, c).sqrt() - r).powi(2)
                } else {
                    dist2(p, start).min(dist2(p, end))
                }
            }
        }
    }

    /// How many times the ray from `p` toward +x crosses the curve. A curve
    /// is counted in pieces that only rise or only fall, each owning its
    /// lower end and not its upper, so a ray through a shared vertex counts
    /// once.
    fn crossings(&self, p: P2) -> u32 {
        // One rising-or-falling piece from height `ya` to `yb`, at `x` on the ray's line.
        let piece = |ya: f64, yb: f64, x: &dyn Fn() -> f64| -> u32 {
            let (lo, hi) = if ya < yb { (ya, yb) } else { (yb, ya) };
            (lo <= p[1] && p[1] < hi && x() > p[0]) as u32
        };
        match *self {
            Curve::Line { a, b } | Curve::Seam { a, b } => piece(a[1], b[1], &|| a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])),
            Curve::Circle { c, r } => {
                let half = || (r * r - (p[1] - c[1]).powi(2)).max(0.0).sqrt();
                piece(c[1] - r, c[1] + r, &|| c[0] + half()) + piece(c[1] - r, c[1] + r, &|| c[0] - half())
            }
            Curve::Arc { c, r, a0, sweep, start, end } => {
                let dir = sweep.signum();
                let total = sweep.abs();
                // Split where the arc is level: at the top and bottom of its circle.
                let mut t = (dir * (FRAC_PI_2 - a0)).rem_euclid(PI);
                let mut from = (0.0, start[1]);
                let mut count = 0;
                loop {
                    let last = t >= total;
                    let angle_at = |t: f64| a0 + dir * t;
                    // The exact end points, so neighbours agree on shared vertices.
                    let to = if last { (total, end[1]) } else { (t, c[1] + r * angle_at(t).sin().signum()) };
                    let right = angle_at((from.0 + to.0) / 2.0).cos() > 0.0;
                    let half = || (r * r - (p[1] - c[1]).powi(2)).max(0.0).sqrt();
                    count += piece(from.1, to.1, &|| if right { c[0] + half() } else { c[0] - half() });
                    if last {
                        return count;
                    }
                    from = to;
                    t += PI;
                }
            }
        }
    }
}

/// Round or cut the corners between consecutive straight lines of a loop.
fn ease_loop(lp: &[Curve], radius: f64, chamfer: bool) -> Vec<Curve> {
    let n = lp.len();
    if n < 2 || radius <= 0.0 {
        return lp.to_vec();
    }
    // Per corner (between curve i and the next): how far it eats back along both lines.
    let mut trim = vec![0.0f64; n];
    let line = |i: usize| match lp[i] {
        Curve::Line { a, b } => Some((a, b, dist2(a, b).sqrt())),
        _ => None,
    };
    let corner = |i: usize| -> Option<(P2, P2, P2, f64, f64)> {
        let (a, p, len_in) = line(i)?;
        let (p2, b, len_out) = line((i + 1) % n)?;
        if len_in == 0.0 || len_out == 0.0 || dist2(p, p2) > 1e-18 * (1.0 + dist2(a, b)) {
            return None;
        }
        let d1 = [(p[0] - a[0]) / len_in, (p[1] - a[1]) / len_in];
        let d2 = [(b[0] - p[0]) / len_out, (b[1] - p[1]) / len_out];
        let cross = d1[0] * d2[1] - d1[1] * d2[0];
        let dot = d1[0] * d2[0] + d1[1] * d2[1];
        if cross.abs() < 1e-9 {
            return None;
        }
        // Each line gives a corner at most half its length.
        Some((p, d1, d2, cross.abs().atan2(dot), 0.5 * len_in.min(len_out)))
    };
    for (i, t) in trim.iter_mut().enumerate() {
        if let Some((_, _, _, turn, room)) = corner(i) {
            let want = if chamfer { radius } else { radius * (turn / 2.0).tan() };
            *t = want.min(room * 0.999);
        }
    }
    let mut out = Vec::with_capacity(2 * n);
    for i in 0..n {
        let before = trim[(i + n - 1) % n];
        match lp[i] {
            Curve::Line { a, b } => {
                let len = dist2(a, b).sqrt();
                let d = if len == 0.0 { [0.0; 2] } else { [(b[0] - a[0]) / len, (b[1] - a[1]) / len] };
                out.push(Curve::Line { a: [a[0] + d[0] * before, a[1] + d[1] * before], b: [b[0] - d[0] * trim[i], b[1] - d[1] * trim[i]] });
            }
            ref other => out.push(other.clone()),
        }
        if trim[i] > 0.0 {
            let (p, d1, d2, turn, _) = corner(i).unwrap();
            let t = trim[i];
            let start = [p[0] - d1[0] * t, p[1] - d1[1] * t];
            let end = [p[0] + d2[0] * t, p[1] + d2[1] * t];
            if chamfer {
                out.push(Curve::Line { a: start, b: end });
            } else {
                let r = t / (turn / 2.0).tan();
                let left = (d1[0] * d2[1] - d1[1] * d2[0]).signum();
                let c = [start[0] - d1[1] * r * left, start[1] + d1[0] * r * left];
                let a0 = (start[1] - c[1]).atan2(start[0] - c[0]);
                out.push(Curve::Arc { c, r, a0, sweep: turn * left, start, end });
            }
        }
    }
    // A trimmed line's ends must be the fillets' ends exactly, for the crossing count.
    let m = out.len();
    for i in 0..m {
        let next_start = match out[(i + 1) % m] {
            Curve::Line { a, .. } | Curve::Seam { a, .. } => Some(a),
            Curve::Arc { start, .. } => Some(start),
            Curve::Circle { .. } => None,
        };
        if let (Some(s), Curve::Line { b, .. }) = (next_start, &mut out[i]) {
            *b = s;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_kernel::Plane;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} vs {b}");
    }

    #[test]
    fn rectangle_distance_is_exact_inside_and_out() {
        let s = Shape2::new(&Profile::rect(Plane::XY, [0.0, 0.0], [10.0, 4.0])).unwrap();
        close(s.distance([5.0, 2.0]), -2.0);
        close(s.distance([5.0, 4.0]), 0.0);
        close(s.distance([13.0, 8.0]), 5.0);
        close(s.distance([-1.0, 2.0]), 1.0);
        // On a vertex's height: the ray passes through corners.
        close(s.distance([5.0, 0.0]), 0.0);
        close(s.distance([-3.0, 0.0]), 3.0);
        close(s.distance([-3.0, 4.0]), 3.0);
    }

    #[test]
    fn circle_and_hole() {
        let ring = Profile::Region {
            plane: Plane::XY,
            outer: vec![Seg2::Circle { center: [0.0, 0.0], radius: 10.0 }],
            holes: vec![vec![Seg2::Circle { center: [0.0, 0.0], radius: 4.0 }]],
        };
        let s = Shape2::new(&ring).unwrap();
        close(s.distance([7.0, 0.0]), -3.0);
        close(s.distance([0.0, 0.0]), 4.0);
        close(s.distance([0.0, 12.0]), 2.0);
        close(s.distance([0.0, -10.0]), 0.0);
    }

    /// A slot: two half circles joined by lines, 30 long and 10 wide.
    fn slot() -> Shape2 {
        let outer = vec![
            Seg2::Line([-10.0, -5.0], [10.0, -5.0]),
            Seg2::Arc { start: [10.0, -5.0], mid: [15.0, 0.0], end: [10.0, 5.0] },
            Seg2::Line([10.0, 5.0], [-10.0, 5.0]),
            Seg2::Arc { start: [-10.0, 5.0], mid: [-15.0, 0.0], end: [-10.0, -5.0] },
        ];
        Shape2::new(&Profile::Region { plane: Plane::XY, outer, holes: vec![] }).unwrap()
    }

    #[test]
    fn arcs_are_exact_and_signs_hold_at_vertex_heights() {
        let s = slot();
        close(s.distance([0.0, 0.0]), -5.0);
        close(s.distance([12.0, 0.0]), -3.0);
        close(s.distance([15.0, 0.0]), 0.0);
        close(s.distance([10.0 + 3.0, 4.0]), 0.0);
        close(s.distance([20.0, 0.0]), 5.0);
        // Rays along the lines' own heights and through the arcs' ends.
        for y in [-5.0, 5.0, 0.0] {
            assert!(s.distance([-30.0, y]) > 0.0, "left of the slot at y={y}");
            assert!(s.distance([30.0, y]) > 0.0, "right of the slot at y={y}");
        }
        assert!(s.distance([0.0, 4.999]) < 0.0);
        assert!(s.distance([0.0, -4.999]) < 0.0);
    }

    #[test]
    fn a_clockwise_loop_reads_the_same() {
        let mut pts = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [0.0, 4.0]];
        pts.reverse();
        let s = Shape2::new(&Profile::Polygon { plane: Plane::XY, points: pts }).unwrap();
        close(s.distance([5.0, 2.0]), -2.0);
        close(s.distance([5.0, 6.0]), 2.0);
    }

    #[test]
    fn eased_corners_round_or_cut_and_flats_stay_put() {
        let square = Shape2::new(&Profile::rect(Plane::XY, [0.0, 0.0], [10.0, 10.0])).unwrap();
        let round = square.eased(2.0, false);
        // Flats are where they were.
        close(round.distance([5.0, 0.0]), 0.0);
        close(round.distance([10.0, 5.0]), 0.0);
        // The corner is an arc of radius 2 about (8, 8).
        let on_arc = [8.0 + 2.0 * 0.5f64.sqrt(), 8.0 + 2.0 * 0.5f64.sqrt()];
        close(round.distance(on_arc), 0.0);
        assert!(round.distance([9.9, 9.9]) > 0.0);
        close(round.distance([8.0, 8.0]), -2.0);
        let cut = square.eased(2.0, true);
        close(cut.distance([9.0, 9.0]), 0.0);
        assert!(cut.distance([9.5, 9.5]) > 0.0);
        // A hole's corners ease too (an L shape's inside corner).
        let ell = Shape2::new(&Profile::Polygon {
            plane: Plane::XY,
            points: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [4.0, 4.0], [4.0, 10.0], [0.0, 10.0]],
        })
        .unwrap()
        .eased(1.0, false);
        // The inside corner at (4, 4) fills in: its arc is about (5, 5).
        close(ell.distance([5.0 - 0.5f64.sqrt(), 5.0 - 0.5f64.sqrt()]), 0.0);
        assert!(ell.distance([4.1, 4.1]) < 0.0);
    }
}
