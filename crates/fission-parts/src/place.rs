//! Where a part sits: a turn, then a shift.

/// Takes a part from its file's coordinates to the model's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    /// Rows of the rotation matrix.
    pub turn: [[f64; 3]; 3],
    pub by: [f64; 3],
}

impl Placement {
    pub const IDENTITY: Placement = Placement { turn: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], by: [0.0; 3] };

    /// `degrees` about the line through `origin` along unit `axis`.
    pub fn rotation(origin: [f64; 3], axis: [f64; 3], degrees: f64) -> Placement {
        let (s, c) = degrees.to_radians().sin_cos();
        let [x, y, z] = axis;
        let t = 1.0 - c;
        let turn = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        let p = Placement { turn, by: [0.0; 3] };
        let moved = p.point(origin);
        Placement { turn, by: std::array::from_fn(|k| origin[k] - moved[k]) }
    }

    pub fn shift(by: [f64; 3]) -> Placement {
        Placement { by, ..Placement::IDENTITY }
    }

    /// Turned about X, then Y, then Z (degrees), then moved by `at`.
    pub fn new(at: [f64; 3], turn: [f64; 3]) -> Placement {
        let mut p = Placement::IDENTITY;
        for k in 0..3 {
            let axis = std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 });
            p = p.then(&Placement::rotation([0.0; 3], axis, turn[k]));
        }
        p.then(&Placement::shift(at))
    }

    /// The turn as [`Placement::new`] takes it: degrees about X, then Y, then Z.
    pub fn angles(&self) -> [f64; 3] {
        let t = &self.turn;
        let y = (-t[2][0]).clamp(-1.0, 1.0).asin();
        // Straight up or down, X and Z turn about the same line.
        let (x, z) = if t[2][0].abs() < 1.0 - 1e-12 { (t[2][1].atan2(t[2][2]), t[1][0].atan2(t[0][0])) } else { ((-t[1][2]).atan2(t[1][1]), 0.0) };
        [x, y, z].map(|a| a.to_degrees()).map(|a| if (a - a.round()).abs() < 1e-9 { a.round() + 0.0 } else { a })
    }

    /// This, then `next`.
    pub fn then(&self, next: &Placement) -> Placement {
        let turn = std::array::from_fn(|r| std::array::from_fn(|c| (0..3).map(|k| next.turn[r][k] * self.turn[k][c]).sum()));
        Placement { turn, by: next.point(self.by) }
    }

    pub fn point(&self, p: [f64; 3]) -> [f64; 3] {
        let d = self.dir(p);
        std::array::from_fn(|k| d[k] + self.by[k])
    }

    pub fn dir(&self, d: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|r| (0..3).map(|k| self.turn[r][k] * d[k]).sum())
    }

    /// The box around a box's corners once placed (min, max).
    pub fn bounds(&self, min: [f64; 3], max: [f64; 3]) -> ([f64; 3], [f64; 3]) {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for i in 0..8 {
            let p = self.point(std::array::from_fn(|k| if i >> k & 1 == 0 { min[k] } else { max[k] }));
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }

    /// Turns about X, Y and Z (as [`Placement::new`] takes them) that bring
    /// `up` to +Z: exact quarter turns when `up` is along an axis.
    pub fn stand(up: [f64; 3]) -> [f64; 3] {
        // About X first until `up` has no Y, then about Y.
        let x = up[1].atan2(up[2]).to_degrees();
        let left = Placement::new([0.0; 3], [x, 0.0, 0.0]).dir(up);
        let y = (-left[0]).atan2(left[2]).to_degrees();
        // An axis rounds to whole degrees; -0 reads badly in a file.
        [x, y, 0.0].map(|a| if (a - a.round()).abs() < 1e-9 { a.round() + 0.0 } else { a })
    }
}
