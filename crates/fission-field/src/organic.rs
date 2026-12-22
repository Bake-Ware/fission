//! Distances to the two organic primitives with some work to them: an
//! ellipsoid, and a tube along a curve.

use fission_kernel::{dist, Vec3};

use crate::field::{away, round_cone};

/// Exact distance from `p` to the ellipsoid `radii` about the origin,
/// negative inside,
/// and which way it rises.
///
/// The nearest point `x` has `p - x` along the surface's normal there, so
/// `x[k] = r[k]² p[k] / (t + r[k]²)` for one `t`, the largest root of
/// `Σ (r[k] p[k] / (t + r[k]²))² = 1`. That sum only falls, and is convex, to
/// the right of its last pole, so Newton's steps from the left of the root
/// walk up to it without passing it.
pub fn ellipsoid(p: Vec3, radii: Vec3) -> (f64, Vec3) {
    let widest = radii[0].max(radii[1]).max(radii[2]);
    // A hair off the planes of symmetry, where a root can sit on a pole.
    let y = p.map(|x| x.abs().max(1e-9 * widest));
    // `t` measured from the last pole, where precision matters.
    let narrowest = radii[0].min(radii[1]).min(radii[2]);
    let past = radii.map(|r| (r - narrowest) * (r + narrowest));
    let mut s = (0..3).map(|k| radii[k] * y[k] - past[k]).fold(f64::NEG_INFINITY, f64::max);
    for _ in 0..100 {
        let (mut f, mut df) = (-1.0, 0.0);
        for k in 0..3 {
            let d = 1.0 / (s + past[k]);
            let q = radii[k] * y[k] * d;
            f += q * q;
            df -= 2.0 * q * q * d;
        }
        let step = -f / df;
        s += step;
        if !(step > 1e-13 * s) {
            break;
        }
    }
    let t = s - narrowest * narrowest;
    let off = |k: usize| y[k] * t / (s + past[k]);
    let distance = (off(0).powi(2) + off(1).powi(2) + off(2).powi(2)).sqrt().copysign(t);
    // The surface's normal at the nearest point.
    let out = away(std::array::from_fn(|k| (y[k] / (s + past[k])).copysign(p[k])), [0.0; 3]);
    (distance, out)
}

/// A chain of round cones along a curve: each point is a ball, and
/// neighbouring balls are joined by the cone touching both.
pub struct Tube {
    links: Vec<Link>,
    /// Balls round every few links, to pass over the far ones.
    groups: Vec<(Vec3, f64)>,
}

struct Link {
    a: Vec3,
    b: Vec3,
    ra: f64,
    rb: f64,
    /// A ball round the link.
    middle: Vec3,
    reach: f64,
}

const GROUP: usize = 8;

impl Link {
    fn new((a, ra): (Vec3, f64), (b, rb): (Vec3, f64)) -> Link {
        let length = dist(a, b);
        if length <= (ra - rb).abs() * (1.0 + 1e-9) {
            // One ball holds the other: just that ball.
            let (c, r) = if ra >= rb { (a, ra) } else { (b, rb) };
            return Link { a: c, b: c, ra: r, rb: r, middle: c, reach: r };
        }
        let middle = std::array::from_fn(|k| (a[k] + b[k]) / 2.0);
        Link { a, b, ra, rb, middle, reach: length / 2.0 + ra.max(rb) }
    }

    fn distance(&self, p: Vec3) -> (f64, Vec3) {
        if self.a == self.b { (dist(p, self.a) - self.ra, away(p, self.a)) } else { round_cone(p, self.a, self.b, self.ra, self.rb) }
    }
}

impl Tube {
    pub fn new(points: &[(Vec3, f64)]) -> Tube {
        let links: Vec<Link> = if let [one] = points { vec![Link::new(*one, *one)] } else { points.windows(2).map(|w| Link::new(w[0], w[1])).collect() };
        let groups = links
            .chunks(GROUP)
            .map(|g| {
                let c: Vec3 = std::array::from_fn(|k| g.iter().map(|l| l.middle[k]).sum::<f64>() / g.len() as f64);
                (c, g.iter().map(|l| dist(c, l.middle) + l.reach).fold(0.0, f64::max))
            })
            .collect();
        Tube { links, groups }
    }

    /// Exact outside the chain; inside it reads short near where links meet.
    /// And which way it rises.
    pub fn distance(&self, p: Vec3) -> (f64, Vec3) {
        let near = |g: usize| dist(p, self.groups[g].0) - self.groups[g].1;
        let first = (0..self.groups.len()).min_by(|&a, &b| near(a).total_cmp(&near(b))).unwrap_or(0);
        let mut best = (f64::INFINITY, [0.0; 3]);
        for g in std::iter::once(first).chain((0..self.groups.len()).filter(|g| *g != first)) {
            if near(g) >= best.0 {
                continue;
            }
            for link in &self.links[g * GROUP..((g + 1) * GROUP).min(self.links.len())] {
                if dist(p, link.middle) - link.reach < best.0 {
                    let here = link.distance(p);
                    if here.0 < best.0 {
                        best = here;
                    }
                }
            }
        }
        best
    }

    /// Corners of the boxes round its balls.
    pub fn extremes(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.links.iter().flat_map(|l| [l.a.map(|c| c - l.ra), l.a.map(|c| c + l.ra), l.b.map(|c| c - l.rb), l.b.map(|c| c + l.rb)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The nearest of many points on the ellipsoid, for comparison.
    fn searched(p: Vec3, r: Vec3) -> f64 {
        let at = |u: f64, v: f64| [r[0] * u.cos() * v.sin(), r[1] * u.sin() * v.sin(), r[2] * v.cos()];
        let (mut best, mut here) = (f64::INFINITY, (0.0, 0.0));
        let mut width = (std::f64::consts::PI, std::f64::consts::FRAC_PI_2);
        here = (here.0, std::f64::consts::FRAC_PI_2);
        for _ in 0..12 {
            let from = here;
            for i in -40..=40 {
                for j in -40..=40 {
                    let (u, v) = (from.0 + width.0 * i as f64 / 40.0, from.1 + width.1 * j as f64 / 40.0);
                    let d = dist(p, at(u, v));
                    if d < best {
                        (best, here) = (d, (u, v));
                    }
                }
            }
            width = (width.0 / 8.0, width.1 / 8.0);
        }
        let inside = (0..3).map(|k| (p[k] / r[k]).powi(2)).sum::<f64>() < 1.0;
        if inside { -best } else { best }
    }

    #[test]
    fn an_ellipsoid_is_exact_everywhere() {
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} vs {b}");
        for r in [[20.0, 12.0, 5.0], [3.0, 3.0, 30.0], [7.0, 7.0, 7.0]] {
            for p in [[0.0, 0.0, 0.0], [25.0, 0.0, 0.0], [1.0, 2.0, 0.5], [0.0, 0.0, 9.0], [10.0, 0.0, 0.0], [14.0, 9.0, -6.0], [0.0, -11.9, 0.0], [2.0, 2.0, 0.0]] {
                close(ellipsoid(p, r).0, searched(p, r));
            }
        }
        // On the surface.
        close(ellipsoid([20.0, 0.0, 0.0], [20.0, 12.0, 5.0]).0, 0.0);
        close(ellipsoid([20.0 * 0.6, 12.0 * 0.8, 0.0], [20.0, 12.0, 5.0]).0, 0.0);
    }

    #[test]
    fn a_tube_is_its_links_whatever_is_skipped() {
        let points: Vec<(Vec3, f64)> = (0..60).map(|i| i as f64 * 0.12).map(|t| ([20.0 * t.cos(), 20.0 * t.sin(), 5.0 * t], 3.0 - 0.3 * t)).collect();
        let tube = Tube::new(&points);
        for i in 0..200 {
            let t = i as f64;
            let p = [30.0 * (t * 0.7).sin(), 30.0 * (t * 1.3).cos(), 40.0 * (t * 0.31).sin()];
            let all = points.windows(2).map(|w| round_cone(p, w[0].0, w[1].0, w[0].1, w[1].1).0).fold(f64::INFINITY, f64::min);
            assert_eq!(tube.distance(p).0, all);
        }
        // A ball that swallows the next is just the ball.
        assert_eq!(Tube::new(&[([0.0; 3], 5.0), ([1.0, 0.0, 0.0], 1.0)]).distance([10.0, 0.0, 0.0]).0, 5.0);
        assert_eq!(Tube::new(&[([0.0; 3], 5.0)]).distance([10.0, 0.0, 0.0]).0, 5.0);
    }
}
