//! Height maps of meshes: how far a mesh reaches along a direction, at each
//! point of a grid square to it. What can be put into what is told by
//! comparing two of them.

use fission_kernel::{Isometry, Mesh};

/// The highest points of a mesh along the z axis of a frame, over a grid in
/// its x and y.
pub struct Heights {
    pub low: [f64; 2],
    pub cell: f64,
    pub size: [usize; 2],
    /// Row by row; minus infinity where there is nothing.
    pub top: Vec<f64>,
}

impl Heights {
    /// `frame` takes the grid's coordinates to the mesh's.
    pub fn of(meshes: &[&Mesh], frame: &Isometry, low: [f64; 2], high: [f64; 2], cell: f64) -> Heights {
        let size: [usize; 2] = std::array::from_fn(|k| ((high[k] - low[k]) / cell).ceil().max(0.0) as usize + 1);
        let mut out = Heights { low, cell, size, top: vec![f64::NEG_INFINITY; size[0] * size[1]] };
        let back = frame.inverse();
        for mesh in meshes {
            let at: Vec<[f64; 3]> = mesh.positions.iter().map(|p| back.apply(p.map(f64::from))).collect();
            for t in mesh.indices.chunks_exact(3) {
                out.triangle([at[t[0] as usize], at[t[1] as usize], at[t[2] as usize]]);
            }
        }
        out
    }

    fn triangle(&mut self, t: [[f64; 3]; 3]) {
        let area = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
        if area.abs() < 1e-12 {
            return;
        }
        let range = |k: usize| {
            let lo = t.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
            let hi = t.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
            let cells = |v: f64| (v - self.low[k]) / self.cell;
            let last = self.size[k] as f64 - 1.0;
            (cells(lo).ceil().max(0.0), cells(hi).floor().min(last))
        };
        let (x, y) = (range(0), range(1));
        if x.0 > x.1 || y.0 > y.1 {
            return;
        }
        for j in y.0 as usize..=y.1 as usize {
            for i in x.0 as usize..=x.1 as usize {
                let p = self.point(i, j);
                let side = |a: usize, b: usize| ((t[b][0] - t[a][0]) * (p[1] - t[a][1]) - (t[b][1] - t[a][1]) * (p[0] - t[a][0])) / area;
                let (w2, w0) = (side(0, 1), side(1, 2));
                let w1 = 1.0 - w0 - w2;
                if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
                    let z = w0 * t[0][2] + w1 * t[1][2] + w2 * t[2][2];
                    let top = &mut self.top[j * self.size[0] + i];
                    *top = top.max(z);
                }
            }
        }
    }

    pub fn point(&self, i: usize, j: usize) -> [f64; 2] {
        [self.low[0] + i as f64 * self.cell, self.low[1] + j as f64 * self.cell]
    }

    /// Every point of the grid that has something, with its height.
    pub fn filled(&self) -> impl Iterator<Item = ([f64; 2], f64)> + '_ {
        self.top.iter().enumerate().filter(|(_, z)| z.is_finite()).map(|(i, z)| (self.point(i % self.size[0], i / self.size[0]), *z))
    }
}

/// Seen from below: the frame turned over about its x axis.
pub fn flipped(frame: &Isometry) -> Isometry {
    Isometry { turn: [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], shift: [0.0; 3] }.then(frame)
}
