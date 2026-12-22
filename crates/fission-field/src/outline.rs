//! A body's outline seen from one side: what a pocket for it is drawn from.

use fission_kernel::{Mesh, Plane};
use manifold_rust::cross_section::CrossSection;
use manifold_rust::linalg::Vec2;
use manifold_rust::types::OpType;

/// Notches narrower than twice this are filled: the half holes down a
/// board's edge, the gap between a socket and its board.
const CLOSE: f64 = 1.0;

/// How far the outline may stray from the mesh's, to save points; always
/// outward, so the clearance is never less than asked for.
const COARSE: f64 = 0.01;

/// Sharp corners stay sharp up to this many times the offset.
const MITER: f64 = 2.0;

/// See [`fission_kernel::Kernel::outline`].
pub fn outline(mesh: &Mesh, plane: &Plane, grow: f64) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let (x, y) = (plane.x_dir, plane.y_dir());
    let flat: Vec<Vec2> = mesh
        .positions
        .iter()
        .map(|p| {
            let d: [f64; 3] = std::array::from_fn(|k| f64::from(p[k]) - plane.origin[k]);
            Vec2::new(d[0] * x[0] + d[1] * x[1] + d[2] * x[2], d[0] * y[0] + d[1] * y[1] + d[2] * y[2])
        })
        .collect();
    let mut triangles: Vec<Vec<Vec2>> = mesh
        .indices
        .chunks_exact(3)
        .filter_map(|t| {
            let [a, b, c] = [flat[t[0] as usize], flat[t[1] as usize], flat[t[2] as usize]];
            let area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
            // Walls seen edge on have none.
            (area.abs() > 1e-9).then(|| if area > 0.0 { vec![a, b, c] } else { vec![a, c, b] })
        })
        .collect();
    if triangles.is_empty() {
        return Err("nothing to see from that side".into());
    }
    // Neighbours first, so each batch melts into few outlines.
    let row = |t: &[Vec2]| ((t[0].y / 4.0).floor() as i64, (t[0].x / 4.0).floor() as i64);
    triangles.sort_by_key(|t| row(t));
    let batches: Vec<Vec<Vec<Vec2>>> = triangles.chunks(500).map(<[_]>::to_vec).collect();
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
    let share = batches.len().div_ceil(threads);
    let pieces: Vec<CrossSection> = std::thread::scope(|s| {
        let work: Vec<_> = batches
            .chunks(share)
            .map(|b| s.spawn(move || CrossSection::batch_boolean(&b.iter().map(|b| CrossSection::new(b.clone())).collect::<Vec<_>>(), OpType::Add)))
            .collect();
        work.into_iter().map(|w| w.join()).collect::<Result<_, _>>()
    })
    .map_err(|_| "the outline couldn't be joined up")?;
    let whole = CrossSection::batch_boolean(&pieces, OpType::Add);
    let grown = whole.offset_with_params(grow + CLOSE + COARSE, 2, MITER, 0);
    let filled = CrossSection::new(grown.to_polygons().into_iter().filter(|p| area(p) > 0.0).collect());
    let closed = filled.offset_with_params(-CLOSE, 2, MITER, 0).simplify(COARSE);
    let loops: Vec<Vec<[f64; 2]>> =
        closed.to_polygons().into_iter().filter(|p| p.len() >= 3 && area(p) > 0.0).map(|p| p.iter().map(|v| [v.x, v.y]).collect()).collect();
    if loops.is_empty() { Err("the outline came out empty".into()) } else { Ok(loops) }
}

fn area(p: &[Vec2]) -> f64 {
    (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).map(|(a, b)| a.x * b.y - b.x * a.y).sum::<f64>() / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Field;
    use fission_kernel::Profile;

    /// A box as `Field` meshes it, from the corner at the origin.
    fn block(size: [f64; 3]) -> Mesh {
        let field = Field::extrude(&Profile::rect(Plane::XY, [0.0, 0.0], [size[0], size[1]]), size[2]).unwrap();
        crate::mesh::build(&field, 0.5)
    }

    fn extent(loops: &[Vec<[f64; 2]>]) -> [f64; 4] {
        let all = || loops.iter().flatten();
        [
            all().map(|p| p[0]).fold(f64::MAX, f64::min),
            all().map(|p| p[1]).fold(f64::MAX, f64::min),
            all().map(|p| p[0]).fold(f64::MIN, f64::max),
            all().map(|p| p[1]).fold(f64::MIN, f64::max),
        ]
    }

    #[test]
    fn a_block_grows_by_the_clearance_and_keeps_its_corners() {
        let loops = outline(&block([20.0, 10.0, 5.0]), &Plane::XY, 0.3).unwrap();
        assert_eq!(loops.len(), 1);
        for (got, want) in extent(&loops).iter().zip([-0.3, -0.3, 20.3, 10.3_f64]) {
            // Never less than asked for, and hardly more.
            assert!((got.abs() - want.abs()) > -1e-6 && (got - want).abs() < 0.05, "{loops:?}");
        }
        let v: Vec<Vec2> = loops[0].iter().map(|p| Vec2::new(p[0], p[1])).collect();
        assert!((area(&v) - 20.6 * 10.6).abs() < 1.5, "square corners: {}", area(&v));
    }

    #[test]
    fn it_is_seen_along_the_planes_normal() {
        // From the side: x runs along Y, y along Z.
        let side = Plane { origin: [0.0; 3], normal: [1.0, 0.0, 0.0], x_dir: [0.0, 1.0, 0.0] };
        let e = extent(&outline(&block([20.0, 10.0, 5.0]), &side, 0.0).unwrap());
        assert!((e[2] - 10.0).abs() < 0.05 && (e[3] - 5.0).abs() < 0.05, "{e:?}");
    }

    #[test]
    fn narrow_gaps_close_and_wide_ones_stay() {
        let apart = |gap: f64| {
            let mut mesh = block([10.0, 10.0, 2.0]);
            let n = mesh.positions.len() as u32;
            let other = block([10.0, 10.0, 2.0]);
            mesh.positions.extend(other.positions.iter().map(|p| [p[0] + 10.0 + gap as f32, p[1], p[2]]));
            mesh.indices.extend(other.indices.iter().map(|i| i + n));
            outline(&mesh, &Plane::XY, 0.2).unwrap().len()
        };
        assert_eq!(apart(1.5), 1);
        assert_eq!(apart(4.0), 2);
    }

    #[test]
    fn nothing_has_no_outline() {
        assert!(outline(&Mesh::default(), &Plane::XY, 0.3).is_err());
    }
}
