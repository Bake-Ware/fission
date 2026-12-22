//! The scene's field shapes as the design file has them, and their numbers
//! worked out for the kernel.

use fission_kernel::{dist, rounded_rect, Plane, Profile as Flat, Seg2, Vec3};
use serde::{Deserialize, Serialize};

use crate::curve::spline_points;
use crate::expr::Quantity;
use crate::num::{point, Num, Num3, Values};
use crate::{interior_point, region_profile, sketch2d, OriginPlane, SketchOutput};

/// A field shape, placed in world coordinates (mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Sphere { center: Num3, radius: Num },
    /// A rod from `a` to `b` with round ends, `radius` thick at `a` and
    /// `end_radius` at `b` (0 or not given: the same): a tapered capsule.
    Capsule {
        a: Num3,
        b: Num3,
        radius: Num,
        #[serde(default)]
        end_radius: Num,
    },
    /// An axis-aligned box, its edges and corners rounded by `round`.
    Box {
        center: Num3,
        size: Num3,
        #[serde(default)]
        round: Num,
    },
    /// A ball stretched along the axes, `radii` along x, y and z.
    Ellipsoid { center: Num3, radii: Num3 },
    /// A rod with round ends along the smooth curve through `points`:
    /// `radius` thick at its start and `end_radius` at its end (0 or not
    /// given: the same), or with `radii`, one for each point.
    Tube {
        points: Vec<Num3>,
        #[serde(default)]
        radius: Num,
        #[serde(default)]
        end_radius: Num,
        #[serde(default)]
        radii: Vec<Num>,
        /// Run on from the last point back to the first.
        #[serde(default)]
        closed: bool,
    },
    /// A flat profile pushed `distance` along its plane's normal (against it
    /// when negative), or half that each way when `symmetric`. `round` eases
    /// both ends' rims and the corners between straight lines.
    Extrude {
        profile: Profile,
        distance: Num,
        #[serde(default)]
        symmetric: bool,
        #[serde(default)]
        round: Num,
    },
    /// A flat profile turned about a line in its plane: all the way round
    /// unless `degrees` says less.
    Revolve {
        profile: Profile,
        #[serde(default)]
        origin: Num3,
        axis: Num3,
        #[serde(default = "full_turn")]
        degrees: Num,
        #[serde(default)]
        round: Num,
    },
}

fn full_turn() -> Num {
    Num::Value(360.0)
}

fn xy() -> OriginPlane {
    OriginPlane::XY
}

/// What an Extrude or a Revolve starts from. `offset` moves the plane along
/// its normal.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Profile {
    /// A sketch in the timeline, by its feature's name: the regions round
    /// the points `at`, or without any, all of it but its holes.
    Sketch {
        name: String,
        #[serde(default)]
        at: Vec<[Num; 2]>,
    },
    Rect {
        #[serde(default = "xy")]
        plane: OriginPlane,
        #[serde(default)]
        offset: Num,
        center: [Num; 2],
        size: [Num; 2],
        /// The radius of its corners.
        #[serde(default)]
        round: Num,
    },
    /// Six equal sides, `across` from one to the one opposite (a nut's
    /// size), a corner on the x axis.
    Hexagon {
        #[serde(default = "xy")]
        plane: OriginPlane,
        #[serde(default)]
        offset: Num,
        center: [Num; 2],
        across: Num,
    },
    Circle {
        #[serde(default = "xy")]
        plane: OriginPlane,
        #[serde(default)]
        offset: Num,
        center: [Num; 2],
        radius: Num,
    },
    /// Straight lines from each point to the next, and back to the first.
    Polygon {
        #[serde(default = "xy")]
        plane: OriginPlane,
        #[serde(default)]
        offset: Num,
        points: Vec<[Num; 2]>,
    },
}

/// Finds a timeline sketch by its feature's name.
pub(super) type FindSketch<'a> = &'a dyn Fn(&str) -> Result<SketchOutput, String>;

/// How far a tube's chain of straight links may stray from its curve, and
/// its radius from the one asked for, in mm.
const TUBE_SAG: f64 = 0.005;

impl Shape {
    pub(super) fn label(&self) -> &'static str {
        match self {
            Shape::Sphere { .. } => "Sphere",
            Shape::Capsule { .. } => "Capsule",
            Shape::Box { .. } => "Box",
            Shape::Ellipsoid { .. } => "Ellipsoid",
            Shape::Tube { .. } => "Tube",
            Shape::Extrude { .. } => "Extrude",
            Shape::Revolve { .. } => "Revolve",
        }
    }

    pub(super) fn resolve(&self, v: &Values, sketch: FindSketch) -> Result<fission_kernel::Shape, String> {
        use fission_kernel::Shape as Built;
        let built = match self {
            Shape::Sphere { center, radius } => Built::Sphere { center: point(center, v, "center")?, radius: radius.length(v, "radius")? },
            Shape::Capsule { a, b, radius, end_radius } => Built::Capsule {
                a: point(a, v, "a")?,
                b: point(b, v, "b")?,
                radius: radius.length(v, "radius")?,
                end_radius: end_radius.length(v, "end_radius")?,
            },
            Shape::Box { center, size, round } => {
                Built::Box { center: point(center, v, "center")?, size: point(size, v, "size")?, round: round.length(v, "round")? }
            }
            Shape::Ellipsoid { center, radii } => Built::Ellipsoid { center: point(center, v, "center")?, radii: point(radii, v, "radii")? },
            Shape::Tube { points, radius, end_radius, radii, closed } => {
                let through = points.iter().enumerate().map(|(i, p)| point(p, v, &format!("point {}", i + 1))).collect::<Result<Vec<_>, _>>()?;
                let radii = if radii.is_empty() {
                    let start = radius.length(v, "radius")?;
                    let end = end_radius.length(v, "end_radius")?;
                    if *closed && end != 0.0 && end != start {
                        return Err("a closed tube ends where it starts: give it radii instead of an end_radius".into());
                    }
                    Thickness::Taper(start, if end > 0.0 { end } else { start })
                } else if radii.len() == points.len() {
                    if *radius != Num::ZERO || *end_radius != Num::ZERO {
                        return Err("give either radii, or a radius and end_radius".into());
                    }
                    Thickness::Each(radii.iter().enumerate().map(|(i, r)| r.length(v, &format!("radius {}", i + 1))).collect::<Result<_, _>>()?)
                } else {
                    return Err(format!("it goes through {} points but has {} radii", points.len(), radii.len()));
                };
                Built::Tube { points: tube(&through, &radii, *closed)? }
            }
            Shape::Extrude { profile, distance, symmetric, round } => {
                let distance = distance.length(v, "distance")?;
                let mut profile = profile.resolve(v, sketch)?;
                if *symmetric {
                    let plane = profile.plane_mut();
                    for k in 0..3 {
                        plane.origin[k] -= plane.normal[k] * distance / 2.0;
                    }
                }
                Built::Extrude { profile, distance, round: round.length(v, "round")? }
            }
            Shape::Revolve { profile, origin, axis, degrees, round } => Built::Revolve {
                profile: profile.resolve(v, sketch)?,
                origin: point(origin, v, "origin")?,
                axis: point(axis, v, "axis")?,
                degrees: degrees.get(v, "degrees", Quantity::Angle)?,
                round: round.length(v, "round")?,
            },
        };
        built.check()?;
        Ok(built)
    }
}

impl Profile {
    fn resolve(&self, v: &Values, sketch: FindSketch) -> Result<Flat, String> {
        let pair = |p: &[Num; 2], what: &str| -> Result<[f64; 2], String> { Ok([p[0].length(v, &format!("{what} x"))?, p[1].length(v, &format!("{what} y"))?]) };
        let on = |plane: &OriginPlane, offset: &Num| -> Result<Plane, String> { Ok(plane.plane(offset.length(v, "offset")?)) };
        match self {
            Profile::Sketch { name, at } => {
                let at = at.iter().enumerate().map(|(i, p)| pair(p, &format!("point {}", i + 1))).collect::<Result<Vec<_>, _>>()?;
                from_sketch(&sketch(name)?, &at).map_err(|e| format!("sketch \"{name}\": {e}"))
            }
            Profile::Rect { plane, offset, center, size, round } => {
                let (c, s) = (pair(center, "center")?, pair(size, "size")?);
                if !(s[0] > 0.0 && s[1] > 0.0) {
                    return Err("a rectangle needs a positive size".into());
                }
                let round = round.length(v, "round")?;
                if round < 0.0 {
                    return Err("a rectangle's corners can't be rounded by a negative radius".into());
                }
                let (lo, hi) = ([c[0] - s[0] / 2.0, c[1] - s[1] / 2.0], [c[0] + s[0] / 2.0, c[1] + s[1] / 2.0]);
                let plane = on(plane, offset)?;
                Ok(if round > 0.0 { Flat::Region { plane, outer: rounded_rect([lo, hi], round), holes: vec![] } } else { Flat::rect(plane, lo, hi) })
            }
            Profile::Hexagon { plane, offset, center, across } => {
                let (c, across) = (pair(center, "center")?, across.length(v, "across")?);
                if !(across > 0.0) {
                    return Err("a hexagon needs a positive size".into());
                }
                let r = across / 3f64.sqrt();
                let points = (0..6).map(|i| (f64::from(i) * std::f64::consts::FRAC_PI_3).sin_cos()).map(|(s, co)| [c[0] + r * co, c[1] + r * s]).collect();
                Ok(Flat::Polygon { plane: on(plane, offset)?, points })
            }
            Profile::Circle { plane, offset, center, radius } => {
                let radius = radius.length(v, "radius")?;
                if !(radius > 0.0) {
                    return Err("a circle needs a positive radius".into());
                }
                Ok(Flat::Circle { plane: on(plane, offset)?, center: pair(center, "center")?, radius })
            }
            Profile::Polygon { plane, offset, points } => {
                let points = points.iter().enumerate().map(|(i, p)| pair(p, &format!("point {}", i + 1))).collect::<Result<Vec<_>, _>>()?;
                if points.len() < 3 {
                    return Err("a polygon needs at least three points".into());
                }
                Ok(Flat::Polygon { plane: on(plane, offset)?, points })
            }
        }
    }
}

/// The regions of `sketch` round the points `at`, or all but its holes, as
/// one profile.
fn from_sketch(sketch: &SketchOutput, at: &[[f64; 2]]) -> Result<Flat, String> {
    let regions = &sketch.regions;
    let picked: Vec<usize> = if at.is_empty() {
        // A region inside an even number of others' holes is solid.
        let inside: Vec<[f64; 2]> = regions.iter().map(interior_point).collect();
        let depth = |i: usize| {
            let filled = |r: &sketch2d::Region| sketch2d::Region { holes: vec![], ..r.clone() }.contains(inside[i]);
            regions.iter().enumerate().filter(|(j, r)| *j != i && filled(r) && !r.contains(inside[i])).count()
        };
        (0..regions.len()).filter(|&i| depth(i) % 2 == 0).collect()
    } else {
        let mut picked = Vec::new();
        for p in at {
            let r = sketch.region_at(*p).ok_or_else(|| format!("no closed region round ({}, {})", p[0], p[1]))?;
            let i = regions.iter().position(|q| std::ptr::eq(q, r)).unwrap();
            if !picked.contains(&i) {
                picked.push(i);
            }
        }
        picked
    };
    let mut profiles: Vec<Flat> = picked.iter().map(|&i| region_profile(sketch.plane, &regions[i])).collect();
    match profiles.len() {
        0 => Err("it has no closed region".into()),
        1 => Ok(profiles.remove(0)),
        _ => merged(profiles, sketch.plane),
    }
}

/// Regions of one sketch as one: a line two of them share isn't an edge of
/// the whole.
fn merged(profiles: Vec<Flat>, plane: Plane) -> Result<Flat, String> {
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() < 1e-7 && (a[1] - b[1]).abs() < 1e-7;
    let same = |a: &Seg2, b: &Seg2| match (a, b.reversed()) {
        (Seg2::Line(a, b), Seg2::Line(c, d)) => near(*a, c) && near(*b, d),
        (Seg2::Arc { start: a, mid: m, end: b }, Seg2::Arc { start: c, mid: n, end: d }) => near(*a, c) && near(*m, n) && near(*b, d),
        (Seg2::Circle { center: a, radius: r }, Seg2::Circle { center: b, radius: s }) => near(*a, b) && (r - s).abs() < 1e-7,
        _ => false,
    };
    let mut left: Vec<Seg2> = Vec::new();
    for profile in profiles {
        let Flat::Region { outer, holes, .. } = profile else { continue };
        for seg in outer.into_iter().chain(holes.into_iter().flatten()) {
            let either_way = seg.reversed();
            match left.iter().position(|s| same(s, &seg) || same(s, &either_way)) {
                Some(i) => {
                    left.swap_remove(i);
                }
                None => left.push(seg),
            }
        }
    }
    // String what is left together into loops.
    let ends = |s: &Seg2| match s {
        Seg2::Line(a, b) => Some((*a, *b)),
        Seg2::Arc { start, end, .. } => Some((*start, *end)),
        Seg2::Circle { .. } => None,
    };
    let mut loops: Vec<Vec<Seg2>> = Vec::new();
    while let Some(first) = left.pop() {
        let Some((start, mut end)) = ends(&first) else {
            loops.push(vec![first]);
            continue;
        };
        let mut chain = vec![first];
        while !near(start, end) {
            let next = left.iter().position(|s| ends(s).is_some_and(|(a, b)| near(a, end) || near(b, end)));
            let mut seg = left.swap_remove(next.ok_or("its regions don't join up; pick them one at a time")?);
            if !near(ends(&seg).unwrap().0, end) {
                seg = seg.reversed();
            }
            end = ends(&seg).unwrap().1;
            chain.push(seg);
        }
        loops.push(chain);
    }
    if loops.is_empty() {
        return Err("it has no closed region".into());
    }
    Ok(Flat::Region { plane, outer: loops.remove(0), holes: loops })
}

/// A tube's radius along its way.
enum Thickness {
    /// From one end to the other, evenly by length.
    Taper(f64, f64),
    /// At each point, flowing smoothly between them without bulging past
    /// either.
    Each(Vec<f64>),
}

/// The curve through `points` as straight links within [`TUBE_SAG`] of it,
/// with the radius at each joint.
fn tube(points: &[Vec3], thickness: &Thickness, closed: bool) -> Result<Vec<(Vec3, f64)>, String> {
    const PER_SPAN: usize = 64;
    let mut line = spline_points(points, closed, PER_SPAN)?;
    if closed {
        line.pop();
        line.push(line[0]);
    }
    let mut along = vec![0.0; line.len()];
    for i in 1..line.len() {
        along[i] = along[i - 1] + dist(line[i - 1], line[i]);
    }
    let total = along[line.len() - 1];
    let knots: Vec<f64> = along.iter().step_by(PER_SPAN).copied().collect();
    let radii: Vec<f64> = match thickness {
        Thickness::Taper(a, b) => along.iter().map(|s| a + (b - a) * s / total).collect(),
        Thickness::Each(at) => {
            let mut at = at.clone();
            if at.len() < knots.len() {
                at.push(at[0]);
            }
            let bend = eased_slopes(&knots, &at, closed);
            along
                .iter()
                .enumerate()
                .map(|(i, s)| {
                    let k = (i / PER_SPAN).min(knots.len() - 2);
                    let h = knots[k + 1] - knots[k];
                    let t = (s - knots[k]) / h;
                    let (t2, t3) = (t * t, t * t * t);
                    (2.0 * t3 - 3.0 * t2 + 1.0) * at[k] + (t3 - 2.0 * t2 + t) * h * bend[k] + (3.0 * t2 - 2.0 * t3) * at[k + 1] + (t3 - t2) * h * bend[k + 1]
                })
                .collect()
        }
    };
    let all: Vec<(Vec3, f64)> = line.into_iter().zip(radii).collect();
    let mut keep = vec![false; all.len()];
    (keep[0], keep[all.len() - 1]) = (true, true);
    // A closed curve's ends meet, so start from its far side too.
    let middle = all.len() / 2;
    keep[middle] = true;
    let mut spans = vec![(0, middle), (middle, all.len() - 1)];
    while let Some((a, b)) = spans.pop() {
        let off = |i: usize| {
            let ((p, r), (q, s), (x, t)) = (all[a], all[b], all[i]);
            let d: Vec3 = std::array::from_fn(|k| q[k] - p[k]);
            let e: Vec3 = std::array::from_fn(|k| x[k] - p[k]);
            let len2 = d.iter().map(|x| x * x).sum::<f64>().max(1e-300);
            let f = (d.iter().zip(e).map(|(x, y)| x * y).sum::<f64>() / len2).clamp(0.0, 1.0);
            dist(x, std::array::from_fn(|k| p[k] + d[k] * f)) + (t - r - (s - r) * f).abs()
        };
        if let Some((i, worst)) = (a + 1..b).map(|i| (i, off(i))).max_by(|x, y| x.1.total_cmp(&y.1)) {
            if worst > TUBE_SAG {
                keep[i] = true;
                spans.extend([(a, i), (i, b)]);
            }
        }
    }
    Ok(all.into_iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| p).collect())
}

/// Slopes at the knots of a smooth curve that rises only where its values
/// do (Fritsch and Carlson's).
fn eased_slopes(x: &[f64], y: &[f64], closed: bool) -> Vec<f64> {
    let n = x.len();
    let rise: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / (x[i + 1] - x[i])).collect();
    let between = |a: f64, b: f64| if a * b <= 0.0 { 0.0 } else { 2.0 * a * b / (a + b) };
    (0..n)
        .map(|i| match i {
            0 | _ if closed && (i == 0 || i == n - 1) => between(rise[n - 2], rise[0]),
            0 => rise[0],
            _ if i == n - 1 => rise[n - 2],
            _ => between(rise[i - 1], rise[i]),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tube_keeps_to_its_curve_and_its_radii() {
        // Round a circle of radius 30, thick then thin then thick.
        let points: Vec<Vec3> = (0..8).map(|i| std::f64::consts::TAU * i as f64 / 8.0).map(|a| [30.0 * a.cos(), 30.0 * a.sin(), 0.0]).collect();
        let radii = [3.0, 3.0, 2.0, 1.0, 1.0, 1.0, 2.0, 3.0];
        let out = tube(&points, &Thickness::Each(radii.to_vec()), true).unwrap();
        assert_eq!(out[0], out[out.len() - 1]);
        assert!(out.len() < 300, "{} links", out.len());
        for (p, r) in points.iter().zip(radii) {
            // Within the sag of every point asked for, and as thick.
            let (q, s) = out.iter().min_by(|a, b| dist(a.0, *p).total_cmp(&dist(b.0, *p))).unwrap();
            assert!(dist(*q, *p) < 1.5 && (s - r).abs() < 0.1, "{q:?} {s} for {p:?} {r}");
        }
        assert!(out.iter().all(|(p, r)| (dist(*p, [0.0; 3]) - 30.0).abs() < 0.12 && (1.0..=3.0).contains(r)));
        // A straight taper needs no joints but the one it always has.
        let rod = tube(&[[0.0; 3], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]], &Thickness::Taper(4.0, 2.0), false).unwrap();
        assert_eq!(rod, [([0.0; 3], 4.0), ([10.0, 0.0, 0.0], 3.0), ([20.0, 0.0, 0.0], 2.0)]);
    }

    #[test]
    fn neighbouring_regions_make_one_profile() {
        // A plate split in two by a line, with a hole that has an island.
        let mut sk = sketch2d::Sketch::default();
        let corners = [[0.0, 0.0], [20.0, 0.0], [40.0, 0.0], [40.0, 20.0], [20.0, 20.0], [0.0, 20.0]];
        for i in 0..6 {
            sk.add_line(corners[i], corners[(i + 1) % 6]);
        }
        sk.add_line([20.0, 0.0], [20.0, 20.0]);
        sk.add_circle([10.0, 10.0], 5.0);
        sk.add_circle([10.0, 10.0], 2.0);
        let regions = sk.regions();
        let out = SketchOutput { plane: Plane::XY, regions, lines: vec![], dof: 0, sketch: sk };
        assert_eq!(out.regions.len(), 4);
        let Flat::Region { outer, holes, .. } = from_sketch(&out, &[]).unwrap() else { panic!() };
        // The outline without the line across, the hole, and its island.
        let mut sizes: Vec<usize> = holes.iter().map(Vec::len).chain([outer.len()]).collect();
        sizes.sort();
        assert_eq!(sizes, [1, 1, 6]);
        // Or just the piece picked.
        let Flat::Region { outer, holes, .. } = from_sketch(&out, &[[30.0, 5.0]]).unwrap() else { panic!() };
        assert_eq!((outer.len(), holes.len()), (4, 0));
        assert!(from_sketch(&out, &[[50.0, 5.0]]).unwrap_err().contains("(50, 5)"));
    }
}
