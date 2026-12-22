//! A body's distance at the corners of a lattice, for looking up a great
//! many times: quick, and near enough to find out where to look closer.

use fission_field::Field;

use crate::enclosure::check::everywhere;
use crate::enclosure::{dot, Vec3};

/// Steps along the longest side.
const STEPS: f64 = 80.0;
/// Deep places kept to start from.
const STARTS: usize = 6;

pub struct Lattice {
    lo: Vec3,
    step: f64,
    n: [usize; 3],
    at: Vec<f32>,
    deepest: Vec<Vec3>,
}

impl Lattice {
    pub fn of(field: &Field, lo: Vec3, hi: Vec3) -> Lattice {
        let step = ((0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max) / STEPS).max(1e-6);
        let lo = lo.map(|c| c - 1.5 * step);
        let n: [usize; 3] = std::array::from_fn(|k| ((hi[k] - lo[k]) / step + 1.5).ceil() as usize + 1);
        let corner = |i: usize| -> Vec3 { [lo[0] + (i % n[0]) as f64 * step, lo[1] + (i / n[0] % n[1]) as f64 * step, lo[2] + (i / n[0] / n[1]) as f64 * step] };
        let corners: Vec<Vec3> = (0..n[0] * n[1] * n[2]).map(corner).collect();
        let at: Vec<f32> = everywhere(&corners, |p| field.eval(p) as f32);
        // The deepest places, each out of the last ones' reach.
        let mut order: Vec<u32> = (0..at.len() as u32).filter(|&i| at[i as usize] < 0.0).collect();
        order.sort_unstable_by(|a, b| at[*a as usize].total_cmp(&at[*b as usize]));
        let mut deepest: Vec<Vec3> = Vec::new();
        for i in order {
            let p = corners[i as usize];
            if deepest.iter().all(|q| fission_kernel::dist(*q, p) > 12.0 * step) {
                deepest.push(p);
                if deepest.len() == STARTS {
                    break;
                }
            }
        }
        Lattice { lo, step, n, at, deepest }
    }

    /// Deep places that are apart from each other, the deepest first.
    pub fn deepest(&self) -> &[Vec3] {
        &self.deepest
    }

    /// The distance, and the way it rises.
    pub fn look(&self, p: Vec3) -> (f64, Vec3) {
        let mut cell = [0usize; 3];
        let (mut t, mut past) = ([0.0; 3], [0.0; 3]);
        for k in 0..3 {
            let x = (p[k] - self.lo[k]) / self.step;
            let inside = x.clamp(0.0, self.n[k] as f64 - 1.0);
            cell[k] = (inside as usize).min(self.n[k] - 2);
            t[k] = inside - cell[k] as f64;
            // Past its edge it goes on rising, away from there.
            past[k] = (x - inside) * self.step;
        }
        let base = cell[0] + self.n[0] * (cell[1] + self.n[1] * cell[2]);
        let (row, layer) = (self.n[0], self.n[0] * self.n[1]);
        let c = |x: usize, y: usize, z: usize| self.at[base + x + y * row + z * layer] as f64;
        let mix = |a: f64, b: f64, t: f64| a + (b - a) * t;
        let along_x = |y, z| mix(c(0, y, z), c(1, y, z), t[0]);
        let (low, high) = (mix(along_x(0, 0), along_x(1, 0), t[1]), mix(along_x(0, 1), along_x(1, 1), t[1]));
        let d = mix(low, high, t[2]);
        let off = dot(past, past).sqrt();
        if off > 0.0 {
            return (d + off, past.map(|x| x / off));
        }
        let x = mix(mix(c(1, 0, 0) - c(0, 0, 0), c(1, 1, 0) - c(0, 1, 0), t[1]), mix(c(1, 0, 1) - c(0, 0, 1), c(1, 1, 1) - c(0, 1, 1), t[1]), t[2]);
        let y = mix(along_x(1, 0) - along_x(0, 0), along_x(1, 1) - along_x(0, 1), t[2]);
        let way = [x, y, high - low];
        let len = dot(way, way).sqrt().max(1e-9);
        (d, way.map(|w| w / len))
    }
}
