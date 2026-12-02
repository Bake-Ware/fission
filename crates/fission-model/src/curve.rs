//! Curves in space: construction helices and splines, and the paths that
//! sweeps and path patterns follow.
//!
//! A path is worked out here rather than in the kernel, so a pattern can
//! place bodies along exactly the curve a sweep follows: the kernel is handed
//! points close enough together that its curve through them is the same one.

use fission_kernel::{Seg3, SweepFrame, Vec3};
use serde::{Deserialize, Serialize};

use crate::{EdgeRef, OriginPlane, Rigid};

/// A construction curve (CONSTRUCT ▸ Helix, Spline Through Points).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Curve3 {
    /// A smooth curve through `points`, in order; `closed` joins the last
    /// back to the first.
    Spline {
        points: Vec<[f64; 3]>,
        #[serde(default)]
        closed: bool,
    },
    /// A coil's centerline without the wire: round the normal through
    /// `center` of a plane, `diameter` across at the start and
    /// `end_diameter` at the far end (None: the same, a cylinder).
    Helix {
        plane: OriginPlane,
        offset: f64,
        center: [f64; 2],
        diameter: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        end_diameter: Option<f64>,
        pitch: f64,
        turns: f64,
        #[serde(default)]
        left_hand: bool,
    },
}

/// A path in space that isn't a sketch chain.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Path3d {
    /// A construction curve, by the feature that made it.
    Curve(usize),
    /// Edges of bodies that join end to end (a coil's edge, a fillet's rim).
    Edges(Vec<EdgeRef>),
}

/// A helix in model space: `turns` round the line through `origin` along
/// unit `axis`, starting toward unit `x_dir`, rising `pitch` per turn, its
/// radius going evenly from `radius` to `end_radius`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Helix {
    pub origin: Vec3,
    pub axis: Vec3,
    pub x_dir: Vec3,
    pub radius: f64,
    pub end_radius: f64,
    pub pitch: f64,
    pub turns: f64,
    pub left_hand: bool,
}

/// Points the kernel gets per turn of a helix: its curve through them is
/// within a few millionths of the radius of the true one.
const HELIX_POINTS_PER_TURN: f64 = 24.0;
/// Points per span of a spline handed to the kernel.
const SPLINE_POINTS_PER_SPAN: usize = 8;

impl Helix {
    /// Where the helix is after `turn` turns (0 at its start).
    pub fn point(&self, turn: f64) -> Vec3 {
        let y = cross(self.axis, self.x_dir);
        let angle = std::f64::consts::TAU * turn * if self.left_hand { -1.0 } else { 1.0 };
        let r = self.radius + (self.end_radius - self.radius) * if self.turns > 0.0 { turn / self.turns } else { 0.0 };
        let (s, c) = angle.sin_cos();
        std::array::from_fn(|k| self.origin[k] + r * (c * self.x_dir[k] + s * y[k]) + self.pitch * turn * self.axis[k])
    }

    pub fn check(&self) -> Result<(), String> {
        if !(self.radius > 0.0 && self.end_radius > 0.0) {
            return Err("the helix needs a positive diameter".into());
        }
        if !(self.pitch > 0.0 && self.turns > 0.0) {
            return Err("the helix needs a positive pitch and number of turns".into());
        }
        Ok(())
    }

    /// Evenly spaced points from start to end, `per_turn` to a turn.
    pub fn points(&self, per_turn: f64) -> Vec<Vec3> {
        let n = ((self.turns * per_turn).ceil() as usize).max(4);
        (0..=n).map(|i| self.point(self.turns * i as f64 / n as f64)).collect()
    }
}

impl Curve3 {
    pub fn label(&self) -> &'static str {
        match self {
            Curve3::Spline { .. } => "Spline",
            Curve3::Helix { .. } => "Helix",
        }
    }

    /// A helix curve's geometry in model space.
    pub fn helix(&self) -> Option<Helix> {
        let Curve3::Helix { plane, offset, center, diameter, end_diameter, pitch, turns, left_hand } = *self else { return None };
        let p = plane.plane(offset);
        Some(Helix {
            origin: p.to_world(center),
            axis: p.normal,
            x_dir: p.x_dir,
            radius: diameter / 2.0,
            end_radius: end_diameter.unwrap_or(diameter) / 2.0,
            pitch,
            turns,
            left_hand,
        })
    }

    /// The curve as a path.
    pub fn path(&self) -> Result<Path, String> {
        match self {
            Curve3::Spline { points, closed } => {
                let points = spline_points(points, *closed, SPLINE_POINTS_PER_SPAN)?;
                Ok(Path { segs: vec![Seg3::Spline(points)], about: None, center: [0.0; 3] })
            }
            Curve3::Helix { .. } => {
                let helix = self.helix().unwrap();
                helix.check()?;
                Ok(Path { segs: vec![Seg3::Spline(helix.points(HELIX_POINTS_PER_TURN))], about: Some(helix.axis), center: helix.origin })
            }
        }
    }

    /// The curve as a polyline, for drawing.
    pub fn polyline(&self) -> Vec<Vec3> {
        self.path().map(|p| p.samples().points).unwrap_or_default()
    }
}

/// A path resolved to geometry: connected pieces in order, and the axis it
/// winds round when it is a helix.
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    pub segs: Vec<Seg3>,
    pub about: Option<Vec3>,
    /// A point on that axis (unused without one).
    pub center: Vec3,
}

impl Path {
    /// How a profile should turn along this path.
    pub fn frame(&self) -> SweepFrame {
        self.about.map_or(SweepFrame::Square, SweepFrame::About)
    }

    /// Points along the whole path, close together, with the distance to each.
    pub fn samples(&self) -> Samples {
        let mut points: Vec<Vec3> = Vec::new();
        let mut add = |p: Vec3| {
            if points.last().is_none_or(|q| dist(*q, p) > 1e-9) {
                points.push(p);
            }
        };
        for seg in &self.segs {
            match seg {
                Seg3::Line(a, b) => {
                    add(*a);
                    add(*b);
                }
                Seg3::Arc { start, mid, end } => arc_points(*start, *mid, *end).into_iter().for_each(&mut add),
                // The kernel's curve through these bulges between them; a
                // spline of our own through them follows it closely.
                Seg3::Spline(sparse) => match spline_points(sparse, false, 8) {
                    Ok(fine) => fine.into_iter().for_each(&mut add),
                    Err(_) => sparse.iter().copied().for_each(&mut add),
                },
            }
        }
        let mut lengths = Vec::with_capacity(points.len());
        let mut total = 0.0;
        for (i, p) in points.iter().enumerate() {
            if i > 0 {
                total += dist(points[i - 1], *p);
            }
            lengths.push(total);
        }
        let closed = self.segs.len() > 0 && dist(self.segs[0].start(), self.segs[self.segs.len() - 1].end()) < 1e-6 && total > 1e-6;
        Samples { points, lengths, closed }
    }

    /// Where `count` instances go, the first staying where it is at the
    /// path's start: spread over `extent` mm of the path (0: all of it).
    /// With `orient` they turn with the path, else they only shift.
    /// Returns the moves for every instance but the first.
    pub fn placements(&self, count: u32, extent: f64, orient: bool) -> Result<Vec<Rigid>, String> {
        if count < 2 {
            return Err("a path pattern needs at least 2 instances".into());
        }
        let samples = self.samples();
        let total = samples.length();
        if samples.points.len() < 2 || total < 1e-9 {
            return Err("the path has no length".into());
        }
        if extent < 0.0 || extent > total + 1e-6 {
            return Err(format!("the path is {total:.3} mm long; the pattern's distance must be between 0 and that"));
        }
        let whole = extent == 0.0 || (extent - total).abs() < 1e-6;
        // Once round a closed path spaces instances evenly without doubling the first.
        let step = if whole && samples.closed { total / count as f64 } else { (if whole { total } else { extent }) / (count - 1) as f64 };
        let (start, _) = samples.at(0.0);
        let mut out = Vec::with_capacity(count as usize - 1);
        // Parallel transport of the starting orientation along the path.
        let mut turn = Quat::IDENTITY;
        let mut walked = 0usize; // the sample `turn` is at
        let tangents = samples.tangents();
        for k in 1..count {
            let s = (step * k as f64).min(total);
            let (p, tangent) = samples.at(s);
            let by: Vec3 = std::array::from_fn(|i| p[i] - start[i]);
            let mut rigid = Rigid { origin: start, by, ..Rigid::IDENTITY };
            if orient {
                match self.about {
                    // Round a helix: turn about its axis only, by as far
                    // as the path has gone round it.
                    Some(axis) => {
                        rigid.dir = axis;
                        rigid.degrees = samples.winding(self.center, axis, s);
                    }
                    None => {
                        while walked + 1 < samples.points.len() && samples.lengths[walked + 1] <= s {
                            turn = Quat::between(tangents[walked], tangents[walked + 1]).mul(turn);
                            walked += 1;
                        }
                        let here = Quat::between(tangents[walked], tangent).mul(turn);
                        (rigid.dir, rigid.degrees) = here.axis_angle();
                    }
                }
            }
            out.push(rigid);
        }
        Ok(out)
    }
}

/// A path as close-set points with the distance along it to each.
#[derive(Clone, Debug)]
pub struct Samples {
    pub points: Vec<Vec3>,
    pub lengths: Vec<f64>,
    pub closed: bool,
}

impl Samples {
    pub fn length(&self) -> f64 {
        self.lengths.last().copied().unwrap_or(0.0)
    }

    /// The point `s` mm along the path and the unit tangent there.
    pub fn at(&self, s: f64) -> (Vec3, Vec3) {
        let n = self.points.len();
        if n < 2 {
            return (self.points.first().copied().unwrap_or([0.0; 3]), [0.0, 0.0, 1.0]);
        }
        let s = s.clamp(0.0, self.length());
        let i = self.lengths.partition_point(|&l| l <= s).clamp(1, n - 1);
        let (a, b) = (self.points[i - 1], self.points[i]);
        let span = self.lengths[i] - self.lengths[i - 1];
        let t = if span > 0.0 { (s - self.lengths[i - 1]) / span } else { 0.0 };
        let tangents = (self.vertex_tangent(i - 1), self.vertex_tangent(i));
        let point = std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t);
        let tangent = unit(std::array::from_fn(|k| tangents.0[k] + (tangents.1[k] - tangents.0[k]) * t));
        (point, tangent)
    }

    /// Unit tangent at sample `i`: along its neighbours.
    fn vertex_tangent(&self, i: usize) -> Vec3 {
        let n = self.points.len();
        let (before, after) = if self.closed && n > 2 {
            (self.points[if i == 0 { n - 2 } else { i - 1 }], self.points[if i == n - 1 { 1 } else { i + 1 }])
        } else if (i == 0 || i == n - 1) && n > 2 {
            return self.end_tangent(i == 0);
        } else {
            (self.points[i.saturating_sub(1)], self.points[(i + 1).min(n - 1)])
        };
        unit(std::array::from_fn(|k| after[k] - before[k]))
    }

    /// Unit tangent at an open end. The chord to the next sample is half a
    /// step off on a curve, so where the samples are evenly spaced (inside
    /// an arc or spline) the bend of the next chord is taken off it. A
    /// line's end keeps its chord, which is exact.
    fn end_tangent(&self, first: bool) -> Vec3 {
        let n = self.points.len();
        let [a, b, c] = if first { [0, 1, 2] } else { [n - 1, n - 2, n - 3] }.map(|i| self.points[i]);
        let (h1, h2) = (dist(a, b), dist(b, c));
        let (near, next): (Vec3, Vec3) = (std::array::from_fn(|k| (b[k] - a[k]) / h1), std::array::from_fn(|k| (c[k] - b[k]) / h2));
        let even = h1 < 2.0 * h2 && h2 < 2.0 * h1;
        let out = if even { std::array::from_fn(|k| near[k] + (near[k] - next[k]) * h1 / (h1 + h2)) } else { near };
        // Walking back from the far end, the path's direction is the reverse.
        unit(if first { out } else { out.map(|x| -x) })
    }

    fn tangents(&self) -> Vec<Vec3> {
        (0..self.points.len()).map(|i| self.vertex_tangent(i)).collect()
    }

    /// Degrees the path has gone round the axis through `center` along
    /// `axis` over its first `s` mm (whole turns included).
    fn winding(&self, center: Vec3, axis: Vec3, s: f64) -> f64 {
        let flat = |p: Vec3| {
            let out: Vec3 = std::array::from_fn(|i| p[i] - center[i]);
            let along = dot(out, axis);
            std::array::from_fn::<f64, 3, _>(|i| out[i] - along * axis[i])
        };
        let mut total = 0.0;
        let mut last = flat(self.points[0]);
        for i in 1..self.points.len() {
            if self.lengths[i] > s {
                break;
            }
            let p = flat(self.points[i]);
            total += dot(cross(last, p), axis).atan2(dot(last, p));
            last = p;
        }
        let p = flat(self.at(s).0);
        (total + dot(cross(last, p), axis).atan2(dot(last, p))).to_degrees()
    }
}

/// Points on the smooth curve through `points`: a cubic spline with
/// continuous curvature, `per_span` points to each gap (ends included).
pub fn spline_points(points: &[Vec3], closed: bool, per_span: usize) -> Result<Vec<Vec3>, String> {
    let mut knots: Vec<Vec3> = points.to_vec();
    // A last point on the first closes the curve.
    let closed = closed || (knots.len() > 3 && dist(knots[0], knots[knots.len() - 1]) < 1e-9);
    if knots.len() > 1 && dist(knots[0], knots[knots.len() - 1]) < 1e-9 {
        knots.pop();
    }
    if knots.len() < 2 || (closed && knots.len() < 3) {
        return Err(if closed { "a closed curve needs at least three points" } else { "a curve needs at least two points" }.into());
    }
    if closed {
        knots.push(knots[0]);
    }
    let n = knots.len();
    // Spans are as long as their chords, so the curve doesn't overshoot
    // where points bunch up.
    let h: Vec<f64> = knots.windows(2).map(|w| dist(w[0], w[1])).collect();
    if h.iter().any(|&d| d < 1e-9) {
        return Err("two points of the curve coincide".into());
    }
    // Second derivatives at the knots, per coordinate.
    let mut m = vec![[0.0f64; 3]; n];
    let slope = |i: usize, k: usize| (knots[i + 1][k] - knots[i][k]) / h[i];
    if closed {
        // Periodic: knot n-1 is knot 0 again.
        let u = n - 1;
        for k in 0..3 {
            let mut a = vec![vec![0.0f64; u + 1]; u];
            for i in 0..u {
                let (prev, next) = ((i + u - 1) % u, (i + 1) % u);
                a[i][prev] += h[prev];
                a[i][i] += 2.0 * (h[prev] + h[i]);
                a[i][next] += h[i];
                a[i][u] = 6.0 * (slope(i, k) - slope(prev, k));
            }
            let solved = solve(a).ok_or("no smooth curve goes through these points")?;
            for i in 0..u {
                m[i][k] = solved[i];
            }
            m[u][k] = solved[0];
        }
    } else if n > 2 {
        // Natural ends (no curvature there): a tridiagonal system.
        for k in 0..3 {
            let inner = n - 2;
            let (mut diag, mut rhs) = (vec![0.0; inner], vec![0.0; inner]);
            for i in 0..inner {
                diag[i] = 2.0 * (h[i] + h[i + 1]);
                rhs[i] = 6.0 * (slope(i + 1, k) - slope(i, k));
            }
            for i in 1..inner {
                let w = h[i] / diag[i - 1];
                diag[i] -= w * h[i];
                rhs[i] -= w * rhs[i - 1];
            }
            for i in (0..inner).rev() {
                let next = if i + 1 < inner { m[i + 2][k] } else { 0.0 };
                m[i + 1][k] = (rhs[i] - h[i + 1] * next) / diag[i];
            }
        }
    }
    let per_span = per_span.max(1);
    let mut out = Vec::with_capacity((n - 1) * per_span + 1);
    for i in 0..n - 1 {
        for j in 0..per_span {
            let t = h[i] * j as f64 / per_span as f64;
            let rest = h[i] - t;
            out.push(std::array::from_fn(|k| {
                m[i][k] * rest.powi(3) / (6.0 * h[i])
                    + m[i + 1][k] * t.powi(3) / (6.0 * h[i])
                    + (knots[i][k] / h[i] - m[i][k] * h[i] / 6.0) * rest
                    + (knots[i + 1][k] / h[i] - m[i + 1][k] * h[i] / 6.0) * t
            }));
        }
    }
    out.push(knots[n - 1]);
    Ok(out)
}

/// Solve the augmented system `a` (n rows, n + 1 columns) by elimination.
fn solve(mut a: Vec<Vec<f64>>) -> Option<Vec<f64>> {
    let n = a.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, pivot);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            for c in col..=n {
                a[row][c] -= f * a[col][c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let sum: f64 = (row + 1..n).map(|c| a[row][c] * x[c]).sum();
        x[row] = (a[row][n] - sum) / a[row][row];
    }
    Some(x)
}

/// Points along the arc from `start` through `mid` to `end`.
fn arc_points(start: Vec3, mid: Vec3, end: Vec3) -> Vec<Vec3> {
    let (a, b) = (sub(mid, start), sub(end, start));
    let n = cross(a, b);
    let n2 = dot(n, n);
    if n2 < 1e-18 {
        return vec![start, mid, end];
    }
    // Circumcenter of the three points.
    let to_center = add(scale(cross(n, a), dot(b, b)), scale(cross(b, n), dot(a, a)));
    let center = add(start, scale(to_center, 1.0 / (2.0 * n2)));
    let axis = unit(n);
    let u = sub(start, center);
    let v = cross(axis, u);
    let angle_of = |p: Vec3| {
        let d = sub(p, center);
        dot(d, v).atan2(dot(d, u)).rem_euclid(std::f64::consts::TAU)
    };
    // `axis` is the turn from start to mid to end, so the arc runs
    // counter-clockwise about it; a closed circle comes round to start.
    let mut sweep = angle_of(end);
    if sweep < 1e-9 {
        sweep = std::f64::consts::TAU;
    }
    let steps = ((sweep / 0.02).ceil() as usize).max(2);
    (0..=steps)
        .map(|i| {
            let (s, c) = (sweep * i as f64 / steps as f64).sin_cos();
            std::array::from_fn(|k| center[k] + u[k] * c + v[k] * s)
        })
        .collect()
}

/// Join edges (each a run of points) end to end into one path, turning them
/// round as needed.
pub fn chain_edges(mut edges: Vec<Vec<Vec3>>) -> Result<Vec<Seg3>, String> {
    edges.retain(|e| e.len() >= 2);
    if edges.is_empty() {
        return Err("pick edges for the path to follow".into());
    }
    const JOIN: f64 = 1e-4;
    let mut chain = vec![edges.remove(0)];
    while !edges.is_empty() {
        let (head, tail) = (chain[0][0], *chain.last().unwrap().last().unwrap());
        let found = edges.iter().enumerate().find_map(|(i, e)| {
            let (a, b) = (e[0], e[e.len() - 1]);
            if dist(a, tail) < JOIN {
                Some((i, false, false))
            } else if dist(b, tail) < JOIN {
                Some((i, true, false))
            } else if dist(b, head) < JOIN {
                Some((i, false, true))
            } else if dist(a, head) < JOIN {
                Some((i, true, true))
            } else {
                None
            }
        });
        let Some((i, reverse, front)) = found else {
            return Err("the picked edges don't join end to end into one path".into());
        };
        let mut edge = edges.remove(i);
        if reverse {
            edge.reverse();
        }
        if front {
            chain.insert(0, edge);
        } else {
            chain.push(edge);
        }
    }
    Ok(chain.into_iter().map(|e| if e.len() == 2 { Seg3::Line(e[0], e[1]) } else { Seg3::Spline(e) }).collect())
}

/// A rotation, as a unit quaternion.
#[derive(Clone, Copy, Debug)]
struct Quat {
    w: f64,
    v: Vec3,
}

impl Quat {
    const IDENTITY: Quat = Quat { w: 1.0, v: [0.0; 3] };

    /// The smallest turn taking unit `a` to unit `b`.
    fn between(a: Vec3, b: Vec3) -> Quat {
        let w = 1.0 + dot(a, b);
        if w < 1e-9 {
            // Opposite: half a turn about anything square to `a`.
            let other = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
            return Quat { w: 0.0, v: unit(cross(a, other)) };
        }
        let v = cross(a, b);
        let len = (w * w + dot(v, v)).sqrt();
        Quat { w: w / len, v: scale(v, 1.0 / len) }
    }

    /// `self` after `first`.
    fn mul(self, first: Quat) -> Quat {
        let (a, b) = (self, first);
        let c = cross(a.v, b.v);
        Quat { w: a.w * b.w - dot(a.v, b.v), v: std::array::from_fn(|k| a.w * b.v[k] + b.w * a.v[k] + c[k]) }
    }

    /// Unit axis and degrees.
    fn axis_angle(self) -> (Vec3, f64) {
        let len = dot(self.v, self.v).sqrt();
        if len < 1e-12 {
            return ([0.0, 0.0, 1.0], 0.0);
        }
        (scale(self.v, 1.0 / len), (2.0 * len.atan2(self.w)).to_degrees())
    }
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: Vec3, f: f64) -> Vec3 {
    a.map(|x| x * f)
}

fn dist(a: Vec3, b: Vec3) -> f64 {
    fission_kernel::dist(a, b)
}

fn unit(a: Vec3) -> Vec3 {
    let len = dot(a, a).sqrt();
    if len < 1e-12 { a } else { scale(a, 1.0 / len) }
}
