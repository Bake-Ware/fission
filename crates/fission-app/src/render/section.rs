//! Cutting a picture open: where the plane is, and the meshes on this side
//! of it with their cut faces filled in.
//!
//! The cut is made in the triangles, not in the shader as the editor's
//! Section Analysis does. So a cut face is a real, flat face at the plane:
//! it hides what's behind it, takes a hatch, and shows in every mode; and a
//! body can be left whole inside a cut one.

use std::collections::HashMap;

use fission_kernel::Mesh;
use glam::{DVec2, DVec3};

/// Face id of the triangles that fill a cut.
pub const CAP_FACE: u32 = 0xffff;

/// Points this close to the plane (mm) lie on it.
const ON_PLANE: f64 = 1e-4;

/// Which plane, as asked for: `x`, `-xz`, `z:12`, `y:25%`, or
/// `0,0,10:1,0,1` (a point, then the normal), or `auto`.
#[derive(Clone, Debug, PartialEq)]
pub struct Spec {
    pub along: Along,
    /// Where along the axis; the middle of the model when not given.
    pub at: Option<At>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Along {
    /// The axis that cuts through the most bodies.
    Auto,
    /// Across X, Y or Z. `side`: cut away the +axis (1) or -axis (-1) side;
    /// not given, the side nearer the camera.
    Axis { axis: usize, side: Option<f64> },
    /// Across `normal`, which points at what's cut away.
    Free { point: DVec3, normal: DVec3 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum At {
    Mm(f64),
    /// Of the model's extent along the axis.
    Percent(f64),
}

impl Spec {
    pub fn parse(text: &str) -> Result<Spec, String> {
        let bad = |why: &str| format!("section '{text}': {why} (x, y, z, xy, xz, yz or auto, with :OFFSET in mm or %; or PX,PY,PZ:NX,NY,NZ)");
        if text.contains(',') {
            let vector = |s: &str| -> Option<DVec3> {
                let v: Vec<f64> = s.split(',').map(|n| n.trim().parse().ok().filter(|v: &f64| v.is_finite())).collect::<Option<_>>()?;
                <[f64; 3]>::try_from(v).ok().map(DVec3::from)
            };
            let (point, normal) = text.split_once(':').ok_or_else(|| bad("a freeform plane needs a point and a normal"))?;
            let point = vector(point).ok_or_else(|| bad("the point is three numbers"))?;
            let normal = vector(normal).ok_or_else(|| bad("the normal is three numbers"))?;
            let normal = normal.try_normalize().ok_or_else(|| bad("the normal can't be zero"))?;
            return Ok(Spec { along: Along::Free { point, normal }, at: None });
        }
        let (name, at) = match text.split_once(':') {
            Some((name, at)) => {
                let (number, percent) = at.strip_suffix('%').map_or((at, false), |n| (n, true));
                let v: f64 = number.trim().parse().ok().filter(|v: &f64| v.is_finite()).ok_or_else(|| bad("the offset isn't a number"))?;
                (name, Some(if percent { At::Percent(v) } else { At::Mm(v) }))
            }
            None => (text, None),
        };
        let name = name.to_ascii_lowercase();
        if name == "auto" {
            return Ok(Spec { along: Along::Auto, at });
        }
        let (side, axis) = match name.strip_prefix(['+', '-']) {
            Some(rest) => (Some(if name.starts_with('-') { -1.0 } else { 1.0 }), rest),
            None => (None, name.as_str()),
        };
        let axis = match axis {
            "x" | "yz" | "zy" => 0,
            "y" | "xz" | "zx" => 1,
            "z" | "xy" | "yx" => 2,
            _ => return Err(bad("no such plane")),
        };
        Ok(Spec { along: Along::Axis { axis, side }, at })
    }

    /// The plane through these meshes, seen by an eye in direction `to_eye`.
    pub fn resolve(&self, meshes: &[&Mesh], to_eye: DVec3, flip: bool) -> Result<Section, String> {
        let turn = if flip { -1.0 } else { 1.0 };
        let section = match self.along {
            Along::Free { point, normal } => Section { axis: normal, at: normal.dot(point), side: turn },
            Along::Auto => {
                // Most bodies cut; then the most of them laid open.
                let candidates = (0..3).map(|axis| Spec { along: Along::Axis { axis, side: None }, at: self.at });
                let mut best: Option<((usize, f64), Section)> = None;
                for spec in candidates {
                    let section = spec.resolve(meshes, to_eye, flip)?;
                    let areas: Vec<f64> = meshes.iter().map(|m| cut(m, &section).area).filter(|a| *a > 0.0).collect();
                    let score = (areas.len(), areas.iter().sum::<f64>());
                    if best.is_none_or(|(b, _)| score.0 > b.0 || (score.0 == b.0 && score.1 > b.1 * 1.001)) {
                        best = Some((score, section));
                    }
                }
                best.expect("three axes tried").1
            }
            Along::Axis { axis, side } => {
                let dir = DVec3::AXES[axis];
                let (lo, hi) = extent(meshes, dir).ok_or("nothing to cut")?;
                let at = match self.at {
                    Some(At::Mm(v)) => v,
                    Some(At::Percent(p)) => lo + (hi - lo) * p / 100.0,
                    None => (lo + hi) / 2.0,
                };
                let side = side.unwrap_or(if dir.dot(to_eye) < -0.05 { -1.0 } else { 1.0 });
                Section { axis: dir, at, side: side * turn }
            }
        };
        Ok(section)
    }
}

/// A plane across `axis`, `at` mm along it. The side `side` points to (+1:
/// where the axis points, -1: the other way) is cut away.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub axis: DVec3,
    pub at: f64,
    pub side: f64,
}

impl Section {
    /// Points at what's cut away.
    pub fn normal(&self) -> DVec3 {
        self.axis * self.side
    }

    /// Distance past the plane, into what's cut away.
    fn past(&self, p: DVec3) -> f64 {
        (self.axis.dot(p) - self.at) * self.side
    }

    /// Two directions in the plane; with the normal, right-handed.
    pub fn basis(&self) -> (DVec3, DVec3) {
        let n = self.normal();
        // Level where it can be, so hatches keep their slant between planes.
        let u = DVec3::Z.cross(n).try_normalize().filter(|_| n.z.abs() < 0.999).unwrap_or(DVec3::X);
        let u = (u - n * u.dot(n)).normalize();
        (u, n.cross(u))
    }

    /// How it's written on the command line, and in captions: `x at 12.5 mm`.
    pub fn label(&self) -> String {
        let n = short;
        match (0..3).find(|&k| self.axis == DVec3::AXES[k]) {
            Some(k) => format!("{} at {} mm", ["x", "y", "z"][k], n(self.at)),
            None => format!("across ({}, {}, {}) at {} mm", n(self.axis.x), n(self.axis.y), n(self.axis.z), n(self.at)),
        }
    }

    /// Where the plane goes, frame by frame, from cutting nothing to having
    /// passed through (short of the very end, where nothing is left to see).
    pub fn sweep_range(&self, meshes: &[&Mesh]) -> Option<(f64, f64)> {
        let (lo, hi) = extent(meshes, self.axis)?;
        let span = (hi - lo).max(1e-3);
        let (outside, last) = (span * 1e-3 + 2.0 * ON_PLANE, span * 0.01);
        Some(if self.side > 0.0 { (hi + outside, lo + last) } else { (lo - outside, hi - last) })
    }
}

/// Two decimals at most: `12.5`, `0`.
pub fn short(v: f64) -> String {
    let s = format!("{v:.2}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

/// How far the meshes reach along `dir`.
pub fn extent(meshes: &[&Mesh], dir: DVec3) -> Option<(f64, f64)> {
    let along = meshes.iter().flat_map(|m| &m.positions).map(|&p| dir.dot(point(p)));
    let (lo, hi) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| (lo.min(d), hi.max(d)));
    lo.is_finite().then_some((lo, hi))
}

fn point(p: [f32; 3]) -> DVec3 {
    glam::Vec3::from(p).as_dvec3()
}

/// What's left of a mesh.
#[derive(Default)]
pub struct Cut {
    /// The part kept, its cut faces filled with triangles of [`CAP_FACE`].
    pub mesh: Mesh,
    /// The cut faces' outlines, closed (the first point isn't repeated).
    pub outlines: Vec<Vec<[f32; 3]>>,
    /// Area of the cut faces, mm².
    pub area: f64,
    /// The mesh's first vertex that belongs to a cut face.
    first_cap: usize,
}

impl Cut {
    /// Move the cut faces a little toward where the plane faces, so that of
    /// two bodies overlapping there, one shows cleanly.
    pub fn lift(&mut self, by: DVec3) {
        let moved = |p: [f32; 3]| (point(p) + by).as_vec3().to_array();
        self.mesh.positions[self.first_cap..].iter_mut().for_each(|p| *p = moved(*p));
        self.outlines.iter_mut().flatten().for_each(|p| *p = moved(*p));
    }
}

/// Cut `mesh` open. Points on the plane count as cut away, so a body that
/// only touches it from the far side is gone, and one that reaches just up
/// to it shows a cut face there.
pub fn cut(mesh: &Mesh, section: &Section) -> Cut {
    let past: Vec<f64> = mesh.positions.iter().map(|&p| section.past(point(p))).collect();
    let gone = |i: u32| past[i as usize] >= -ON_PLANE;
    // Same place, same vertex: meshers split vertices where faces meet, and
    // outlines are followed from triangle to triangle across those edges.
    let mut places: HashMap<[u32; 3], u32> = HashMap::new();
    let mut place = vec![u32::MAX; mesh.positions.len()];

    let mut out = Mesh { face_hints: mesh.face_hints.clone(), face_colors: mesh.face_colors.clone(), ..Default::default() };
    let mut kept: Vec<u32> = vec![u32::MAX; mesh.positions.len()];
    // Points where mesh edges cross the plane; each edge gives the same point
    // to both its triangles.
    let mut segments: Vec<(Crossing, Crossing)> = Vec::new();

    for (t, tri) in mesh.indices.chunks_exact(3).enumerate() {
        let tri = [tri[0], tri[1], tri[2]];
        let out_of = tri.map(gone);
        if out_of == [true; 3] {
            continue;
        }
        let mut corners: Vec<u32> = Vec::with_capacity(4);
        let (mut leaves, mut enters) = (None, None);
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            if !out_of[k] {
                let slot = &mut kept[a as usize];
                if *slot == u32::MAX {
                    *slot = push(&mut out, mesh.positions[a as usize], mesh.normals.get(a as usize).copied());
                }
                corners.push(*slot);
            }
            if out_of[k] != out_of[(k + 1) % 3] {
                for i in [a, b] {
                    if place[i as usize] == u32::MAX {
                        let key = mesh.positions[i as usize].map(|x| (x + 0.0).to_bits());
                        let next = places.len() as u32;
                        place[i as usize] = *places.entry(key).or_insert(next);
                    }
                }
                let (inside, outside) = if out_of[k] { (b, a) } else { (a, b) };
                let (di, d_o) = (past[inside as usize], past[outside as usize]);
                let s = (di / (di - d_o)).clamp(0.0, 1.0);
                let (pi, po) = (point(mesh.positions[inside as usize]), point(mesh.positions[outside as usize]));
                let at = pi + (po - pi) * s;
                let normal = |i: u32| mesh.normals.get(i as usize).map_or(DVec3::Z, |&n| point(n));
                let n = normal(inside).lerp(normal(outside), s).normalize_or(DVec3::Z);
                corners.push(push(&mut out, at.as_vec3().to_array(), Some(n.as_vec3().to_array())));
                let crossing = Crossing { edge: (place[inside as usize], place[outside as usize]), at };
                if out_of[k] {
                    enters = Some(crossing);
                } else {
                    leaves = Some(crossing);
                }
            }
        }
        for k in 1..corners.len().saturating_sub(1) {
            out.indices.extend([corners[0], corners[k], corners[k + 1]]);
            out.face_ids.push(mesh.face_ids.get(t).copied().unwrap_or(0));
        }
        // The cut face runs along here the other way round.
        if let (Some(from), Some(to)) = (enters, leaves) {
            if from.edge != to.edge {
                segments.push((from, to));
            }
        }
    }

    for line in &mesh.edges {
        clip_line(line, section, &mut out.edges);
    }

    let (u, v) = section.basis();
    let mut loops: Vec<Vec<DVec3>> = follow(segments);
    let flat = |l: &Vec<DVec3>| -> Vec<[f64; 2]> { l.iter().map(|p| [p.dot(u), p.dot(v)]).collect() };
    let mut outlines: Vec<Vec<[f64; 2]>> = loops.iter().map(flat).collect();
    let mut area: f64 = outlines.iter().map(|o| signed_area(o)).sum();
    if area < 0.0 {
        // An inside-out mesh: its holes read as solid.
        loops.iter_mut().for_each(|l| l.reverse());
        outlines.iter_mut().for_each(|o| o.reverse());
        area = -area;
    }
    let first_cap = out.positions.len();
    let normal = section.normal().as_vec3().to_array();
    for p in loops.iter().flatten() {
        push(&mut out, p.as_vec3().to_array(), Some(normal));
    }
    for t in fission_field::meshbool::fill_outlines(&outlines) {
        out.indices.extend(t.map(|i| i + first_cap as u32));
        out.face_ids.push(CAP_FACE);
    }
    let outlines = loops.iter().map(|l| l.iter().map(|p| p.as_vec3().to_array()).collect()).collect();
    Cut { mesh: out, outlines, area, first_cap }
}

/// Where a mesh edge (from its kept end to its cut one) crosses the plane.
#[derive(Clone, Copy)]
struct Crossing {
    edge: (u32, u32),
    at: DVec3,
}

fn push(mesh: &mut Mesh, p: [f32; 3], n: Option<[f32; 3]>) -> u32 {
    mesh.positions.push(p);
    mesh.normals.push(n.unwrap_or([0.0, 0.0, 1.0]));
    mesh.positions.len() as u32 - 1
}

/// Join segments into closed outlines. In a closed mesh each crossing ends
/// one segment and starts one. Where the mesh has gaps, a line jumps to the
/// nearest loose start, so a cut face still closes.
fn follow(segments: Vec<(Crossing, Crossing)>) -> Vec<Vec<DVec3>> {
    let mut starts: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(segments.len());
    for (i, (from, _)) in segments.iter().enumerate() {
        starts.entry(from.edge).or_default().push(i);
    }
    let mut ends: HashMap<(u32, u32), i32> = HashMap::with_capacity(segments.len());
    for (_, to) in &segments {
        *ends.entry(to.edge).or_default() += 1;
    }
    let mut used = vec![false; segments.len()];
    // Lines with a loose start first, so they aren't begun in their middle.
    let loose: Vec<usize> = (0..segments.len()).filter(|&i| !ends.contains_key(&segments[i].0.edge)).collect();
    let mut chain = |first: usize, used: &mut Vec<bool>| -> Option<(Vec<DVec3>, bool)> {
        if used[first] {
            return None;
        }
        let mut line = vec![segments[first].0.at];
        let mut i = first;
        loop {
            used[i] = true;
            if let Some(list) = starts.get_mut(&segments[i].0.edge) {
                list.retain(|&s| s != i);
            }
            let to = segments[i].1;
            if to.edge == segments[first].0.edge {
                return Some((line, true));
            }
            line.push(to.at);
            match starts.get(&to.edge).and_then(|l| l.last()) {
                Some(&next) => i = next,
                None => return Some((line, false)),
            }
        }
    };
    let mut loops = Vec::new();
    let mut open: Vec<Vec<DVec3>> = Vec::new();
    for i in loose.into_iter().chain(0..segments.len()) {
        match chain(i, &mut used) {
            Some((line, true)) => loops.push(line),
            Some((line, false)) => open.push(line),
            None => {}
        }
    }
    while let Some(mut line) = open.pop() {
        loop {
            let end = *line.last().unwrap();
            let home = end.distance(line[0]);
            let near = (0..open.len()).min_by(|&a, &b| end.distance(open[a][0]).total_cmp(&end.distance(open[b][0])));
            match near.filter(|&k| end.distance(open[k][0]) < home) {
                Some(k) => line.extend(open.swap_remove(k)),
                None => break,
            }
        }
        loops.push(line);
    }
    // Points on top of each other, where the plane runs through vertices.
    for l in &mut loops {
        l.dedup_by(|a, b| a.distance_squared(*b) < 1e-12);
        while l.len() > 1 && l[0].distance_squared(*l.last().unwrap()) < 1e-12 {
            l.pop();
        }
    }
    loops.retain(|l| l.len() >= 3);
    loops
}

fn signed_area(outline: &[[f64; 2]]) -> f64 {
    let Some(&first) = outline.first() else { return 0.0 };
    let o = DVec2::from(first);
    (0..outline.len()).map(|i| (DVec2::from(outline[i]) - o).perp_dot(DVec2::from(outline[(i + 1) % outline.len()]) - o)).sum::<f64>() / 2.0
}

/// The parts of a line on the kept side.
fn clip_line(line: &[[f32; 3]], section: &Section, out: &mut Vec<Vec<[f32; 3]>>) {
    let mut run: Vec<[f32; 3]> = Vec::new();
    for pair in line.windows(2) {
        let (a, b) = (point(pair[0]), point(pair[1]));
        let (da, db) = (section.past(a), section.past(b));
        let (ka, kb) = (da < -ON_PLANE, db < -ON_PLANE);
        let middle = || (a + (b - a) * (da / (da - db)).clamp(0.0, 1.0)).as_vec3().to_array();
        if ka && run.is_empty() {
            run.push(pair[0]);
        }
        match (ka, kb) {
            (true, true) => run.push(pair[1]),
            (true, false) => {
                run.push(middle());
                out.push(std::mem::take(&mut run));
            }
            (false, true) => run.extend([middle(), pair[1]]),
            (false, false) => {}
        }
    }
    if run.len() > 1 {
        out.push(run);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fission_field::meshbool::{edge_problems, welded};

    /// A box mesh, wound outward, with split vertices as a mesher makes them.
    fn cuboid(lo: [f32; 3], hi: [f32; 3]) -> Mesh {
        let mut m = Mesh::default();
        for axis in 0..3 {
            for (side, at) in [(-1.0f32, lo[axis]), (1.0, hi[axis])] {
                let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
                let first = m.positions.len() as u32;
                for (p, q) in [(lo[b], lo[c]), (hi[b], lo[c]), (hi[b], hi[c]), (lo[b], hi[c])] {
                    let mut v = [0.0; 3];
                    (v[axis], v[b], v[c]) = (at, p, q);
                    let mut n = [0.0; 3];
                    n[axis] = side;
                    m.positions.push(v);
                    m.normals.push(n);
                }
                let quad: [u32; 6] = if side > 0.0 { [0, 1, 2, 0, 2, 3] } else { [0, 2, 1, 0, 3, 2] };
                m.indices.extend(quad.map(|i| i + first));
                m.face_ids.extend([axis as u32 * 2; 2]);
            }
        }
        m
    }

    /// A box with a box-shaped cavity: the inner one wound inward.
    fn hollow() -> Mesh {
        let mut m = cuboid([-10.0; 3], [10.0; 3]);
        let inner = cuboid([-6.0; 3], [6.0; 3]);
        let first = m.positions.len() as u32;
        m.positions.extend(&inner.positions);
        m.normals.extend(inner.normals.iter().map(|n| n.map(|x| -x)));
        m.indices.extend(inner.indices.chunks_exact(3).flat_map(|t| [t[0] + first, t[2] + first, t[1] + first]));
        m.face_ids.extend(&inner.face_ids);
        m
    }

    fn volume(m: &Mesh) -> f64 {
        m.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| point(m.positions[t[k] as usize]));
            a.dot(b.cross(c)) / 6.0
        }).sum()
    }

    fn closed(m: &Mesh) -> bool {
        edge_problems(&welded(m).1) == (0, 0)
    }

    fn axis(axis: usize, at: f64, side: f64) -> Section {
        Section { axis: DVec3::AXES[axis], at, side }
    }

    #[test]
    fn sections_parse() {
        let along = |t: &str| Spec::parse(t).unwrap();
        assert_eq!(along("x"), Spec { along: Along::Axis { axis: 0, side: None }, at: None });
        assert_eq!(along("YZ"), along("x"));
        assert_eq!(along("xz:3.5"), Spec { along: Along::Axis { axis: 1, side: None }, at: Some(At::Mm(3.5)) });
        assert_eq!(along("-z:-2"), Spec { along: Along::Axis { axis: 2, side: Some(-1.0) }, at: Some(At::Mm(-2.0)) });
        assert_eq!(along("+xy:25%"), Spec { along: Along::Axis { axis: 2, side: Some(1.0) }, at: Some(At::Percent(25.0)) });
        assert_eq!(along("auto"), Spec { along: Along::Auto, at: None });
        let free = along("1,2,3:0,0,-4");
        assert_eq!(free.along, Along::Free { point: DVec3::new(1.0, 2.0, 3.0), normal: -DVec3::Z });
        for bad in ["", "w", "x:", "x:ten", "x:nan", "1,2:0,0,1", "1,2,3", "1,2,3:0,0,0", "1,2,3:0,0"] {
            assert!(Spec::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn planes_land_where_asked_and_cut_the_side_that_faces_the_camera() {
        let m = cuboid([0.0, 0.0, 0.0], [10.0, 20.0, 40.0]);
        let eye = DVec3::new(0.5, -0.8, 0.5);
        let at = |t: &str, flip| Spec::parse(t).unwrap().resolve(&[&m], eye, flip).unwrap();
        assert_eq!(at("x", false), axis(0, 5.0, 1.0));
        assert_eq!(at("y", false), axis(1, 10.0, -1.0), "the eye is on the -Y side");
        assert_eq!(at("y", true), axis(1, 10.0, 1.0));
        assert_eq!(at("+y:3", false), axis(1, 3.0, 1.0));
        assert_eq!(at("z:25%", false), axis(2, 10.0, 1.0));
        let free = at("0,0,7:0,3,3", false);
        assert!((free.at - 7.0 / 2f64.sqrt()).abs() < 1e-12);
        assert!(free.normal().distance(DVec3::new(0.0, 1.0, 1.0).normalize()) < 1e-12);
        assert_eq!(at("0,0,7:0,3,3", true).normal(), -free.normal());
        // Across the least of a long box lies the biggest cut.
        assert_eq!(at("auto", false).axis, DVec3::X);
    }

    #[test]
    fn labels_read_as_they_are_typed() {
        assert_eq!(axis(0, 12.5, 1.0).label(), "x at 12.5 mm");
        assert_eq!([short(-0.001), short(100.0), short(-3.456)], ["0", "100", "-3.46"]);
    }

    #[test]
    fn a_cut_box_is_closed_at_the_plane() {
        let m = cuboid([0.0; 3], [10.0, 20.0, 30.0]);
        for side in [1.0, -1.0] {
            let c = cut(&m, &axis(2, 12.0, side));
            assert!(closed(&c.mesh));
            let kept = if side > 0.0 { 12.0 } else { 18.0 };
            assert!((volume(&c.mesh) - 200.0 * kept).abs() < 1e-2, "{}", volume(&c.mesh));
            assert!((c.area - 200.0).abs() < 1e-6);
            // The cut face lies on the plane, facing what was cut away.
            for (t, &face) in c.mesh.face_ids.iter().enumerate().filter(|(_, f)| **f == CAP_FACE) {
                assert_eq!(face, CAP_FACE);
                let p = [0, 1, 2].map(|k| point(c.mesh.positions[c.mesh.indices[3 * t + k] as usize]));
                assert!(p.iter().all(|p| (p.z - 12.0).abs() < 1e-6));
                assert!((p[1] - p[0]).cross(p[2] - p[0]).z * side > 0.0);
            }
        }
    }

    #[test]
    fn a_cavity_stays_open_and_a_freeform_cut_closes() {
        let m = hollow();
        let c = cut(&m, &axis(0, 1.0, 1.0));
        assert!((c.area - (400.0 - 144.0)).abs() < 1e-6, "{}", c.area);
        assert_eq!(c.outlines.len(), 2);
        assert!(closed(&c.mesh));
        let tilted = Spec::parse("1,0.5,-1:1,2,3").unwrap().resolve(&[&m], DVec3::X, false).unwrap();
        let (near, far) = (cut(&m, &tilted), cut(&m, &Section { side: -1.0, ..tilted }));
        assert!(closed(&near.mesh) && closed(&far.mesh));
        assert!((volume(&near.mesh) + volume(&far.mesh) - volume(&m)).abs() < 0.02);
        assert!((near.area - far.area).abs() < 1e-6);
        for l in near.outlines.iter().flatten() {
            assert!(tilted.past(point(*l)).abs() < 1e-5);
        }
    }

    #[test]
    fn planes_on_a_face_leave_the_body_whole_or_nothing_of_it() {
        let m = cuboid([0.0; 3], [10.0; 3]);
        // Reaching just up to the plane: whole, with a cut face for a top.
        let up_to = cut(&m, &axis(2, 10.0, 1.0));
        assert!(closed(&up_to.mesh) && (volume(&up_to.mesh) - 1000.0).abs() < 1e-3);
        assert!((up_to.area - 100.0).abs() < 1e-6);
        // Touching it from the far side: gone, no stray face.
        let beyond = cut(&m, &axis(2, 0.0, 1.0));
        assert!(beyond.mesh.indices.is_empty() && beyond.outlines.is_empty());
        // Clear of it: untouched.
        let clear = cut(&m, &axis(2, 11.0, 1.0));
        assert_eq!((clear.mesh.triangle_count(), clear.area), (12, 0.0));
    }

    #[test]
    fn a_mesh_with_a_gap_still_gets_a_cut_face() {
        let mut m = cuboid([0.0; 3], [10.0; 3]);
        // Lose one triangle of a wall the plane crosses.
        m.indices.drain(0..3);
        m.face_ids.remove(0);
        let c = cut(&m, &axis(2, 5.0, 1.0));
        assert!(c.area > 40.0, "{}", c.area);
        assert!(c.mesh.face_ids.contains(&CAP_FACE));
    }

    #[test]
    fn lines_stop_at_the_plane() {
        let mut out = Vec::new();
        clip_line(&[[0.0, 0.0, 0.0], [0.0, 0.0, 10.0], [0.0, 5.0, 10.0], [0.0, 5.0, 0.0]], &axis(2, 4.0, 1.0), &mut out);
        assert_eq!(out, vec![vec![[0.0, 0.0, 0.0], [0.0, 0.0, 4.0]], vec![[0.0, 5.0, 4.0], [0.0, 5.0, 0.0]]]);
    }

    #[test]
    fn a_sweep_starts_whole_and_ends_nearly_through() {
        let m = cuboid([0.0; 3], [10.0, 20.0, 30.0]);
        for side in [1.0, -1.0] {
            let s = axis(2, 0.0, side);
            let (from, to) = s.sweep_range(&[&m]).unwrap();
            let left = |at: f64| volume(&cut(&m, &Section { at, ..s }).mesh);
            assert!((left(from) - 6000.0).abs() < 0.1 && cut(&m, &Section { at: from, ..s }).area == 0.0);
            assert!(left(to) > 1.0 && left(to) < 120.0, "{}", left(to));
        }
    }

    #[test]
    fn overlapping_cut_faces_are_set_apart() {
        let mut c = cut(&cuboid([0.0; 3], [10.0; 3]), &axis(2, 5.0, 1.0));
        c.lift(DVec3::Z * 0.01);
        let (lo, hi) = extent(&[&c.mesh], DVec3::Z).unwrap();
        assert!(lo == 0.0 && (hi - 5.01).abs() < 1e-5);
        assert!(c.mesh.positions.iter().any(|p| p[2] == 5.0), "the walls stay");
    }
}
