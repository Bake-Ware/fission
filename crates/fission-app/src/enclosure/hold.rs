//! What holds each part in the case: standoffs under its own mounting holes,
//! with a screw through each; or, for a part without holes it can use, a
//! cradle of ribs that it drops into, and ribs in the lid that keep it down.

use fission_kernel::Isometry;
use fission_model::scene::{Copies, End, Node, On, Shape};
use fission_model::Num;
use fission_parts::Hole;

use super::fasten::{Screw, NUT_FLOOR, NUT_SLIDE};
use super::raster::{flipped, Heights};
use super::{along, column, cut, dir3, dot, field, intersect, mm, mm3, place, rod, say, union, uses, Maker, Thing, Vec3, CLEARANCE, SKIN, WAY_IN, WAY_UP};

/// The least plastic between a screw's head, or its nut, and the board.
const GRIP: f64 = 2.0;
/// Round a standoff's hole at its tip, where the board's own parts are near.
const LEAST_RIM: f64 = 0.6;
const RIM: f64 = 1.4;
/// Round the head or the nut in its foot.
const FOOT_RIM: f64 = 1.2;
/// Further than this, a standoff would be a pole.
const LONGEST: f64 = 45.0;

pub fn make(m: &mut Maker) -> Result<(), String> {
    for i in 0..m.things.len() {
        let holes = m.things[i].library.as_ref().map(|(p, _)| p.holes.clone()).unwrap_or_default();
        let mut used = 0;
        for (n, hole) in holes.iter().enumerate() {
            let title = format!("{}: hole {}", m.things[i].title, n + 1);
            match standoff(m, i, hole)? {
                Ok(said) => {
                    used += 1;
                    m.report.made.push(format!("{title}: {said}"));
                }
                Err(why) => m.report.skip(title, why),
            }
        }
        m.things[i].screwed = used >= 2;
        if !m.things[i].screwed {
            cradle(m, i, holes.is_empty())?;
        }
    }
    Ok(())
}

/// The parts besides `i`, as they pass on their way in or out.
fn others(m: &Maker, i: usize, down: bool) -> Vec<Node> {
    let less = Num::from(format!("-{CLEARANCE}").as_str());
    let way = |t: &Thing| {
        let body = Node::Body(t.name.clone());
        let (from, to) = if down { (End::Bottom(less.clone()), End::Past) } else { (End::Past, End::Top(CLEARANCE.into())) };
        column(body, m.up(), m.across(), from, to, CLEARANCE)
    };
    m.things.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, t)| way(t)).collect()
}

/// A standoff under a hole, with its screw. What was made, or why not.
fn standoff(m: &mut Maker, i: usize, hole: &Hole) -> Result<Result<String, String>, String> {
    let thing = &m.things[i];
    let (_, places) = thing.library.as_ref().expect("only library parts have holes");
    let Some(first) = places.first() else { return Ok(Err("the part isn't anywhere".into())) };
    let threaded = !hole.thread.is_empty();
    let axis = first.dir(hole.axis);
    let lean = dot(axis, m.up());
    if lean.abs() < 0.5 {
        return Ok(Err("it faces sideways, where neither half of the case can carry a standoff".into()));
    }
    // A screw goes into a thread from the side it opens to. A plain hole can
    // be used from either side: from the base's.
    let mut turned = !threaded && lean > 0.0;
    if !threaded && m.sculpt {
        // A sculpt can be far deeper on one side: then from the other.
        let at = first.point(hole.at);
        let far = |way: Vec3| m.crossing(&uses(SKIN), at, way, 200.0).map(|c| c.map_or(f64::INFINITY, |c| c.1));
        let down = if turned { axis.map(|x| -x) } else { axis };
        if 1.5 * far(down.map(|x| -x))? < far(down)? {
            turned = !turned;
        }
    }
    let own = if turned { hole.axis.map(|x| -x) } else { hole.axis };
    let to_base = dot(first.dir(own), m.up()) < 0.0;
    let dir = first.dir(own);
    let screw = if threaded { Screw::named(&hole.thread) } else { Screw::through(hole.diameter) };
    let Some(screw) = screw else {
        return Ok(Err(if threaded { format!("no {} screws are known here", hole.thread) } else { format!("{} mm is too narrow for an M2 screw", say(hole.diameter)) }));
    };

    // The board round the hole, as high as it is along the way out.
    const LOOK: f64 = 6.0;
    let at = first.point(hole.at);
    let frame = Isometry::frame(at, dir, None).ok_or("a hole's axis has no direction")?;
    let near = Heights::of(&[&thing.mesh], &frame, [-LOOK; 2], [LOOK; 2], 0.1);
    let ring = |from: f64, to: f64| near.filled().filter(move |(p, _)| (from..to).contains(&p[0].hypot(p[1]))).map(|(_, z)| z).collect::<Vec<_>>();
    let edge = hole.diameter / 2.0;
    let mut rim = ring(edge + 0.1, edge + 0.6);
    if rim.is_empty() {
        return Ok(Err("the part's shape has nothing round it to stand on".into()));
    }
    rim.sort_by(f64::total_cmp);
    let tip = rim[rim.len() / 2];
    // How wide it may be there, before it meets something on the board.
    let obstacle = near.filled().filter(|(_, z)| *z > tip + 0.05).map(|(p, _)| p[0].hypot(p[1])).fold(f64::INFINITY, f64::min);
    let radius = (screw.clear / 2.0 + RIM).min(obstacle - 0.2);
    if radius < screw.clear / 2.0 + LEAST_RIM {
        return Ok(Err(format!("something on the board is {} mm from its middle, too near for a standoff", say(obstacle))));
    }
    // Its foot is wide enough for the head or the nut, from where it is
    // clear of everything on the board.
    let foot = if threaded { (screw.head + 0.6) / 2.0 } else { (screw.nut + 0.3) / 3f64.sqrt() } + FOOT_RIM;
    let highest = ring(0.0, foot + 0.2).into_iter().fold(tip, f64::max);
    let foot_at = if highest > tip + 0.05 && foot > radius { highest + m.value(CLEARANCE) } else { tip };

    let start = along(at, dir, tip);
    let Some((_, out)) = m.crossing(&uses(SKIN), along(start, dir, 0.05), dir, LONGEST + 20.0)? else {
        return Ok(Err("it isn't inside the case".into()));
    };
    if out > LONGEST {
        return Ok(Err(format!("the wall is {} mm away, too far for a standoff", say(out))));
    }
    // Everything from here on counts from the tip, outwards.
    let foot_from = foot_at - tip;
    let mut seat = GRIP.max(foot_from + FOOT_RIM);
    let hardware = if threaded {
        seat = seat.min(out);
        let into = 1.5 * screw.across;
        let length = Screw::at_least(seat + into);
        vec![format!("{} x {} mm cap screw", screw.name, say(length))]
    } else {
        seat = seat.min((out - screw.nut_height).max(1.2));
        let below = Heights::of(&[&thing.mesh], &flipped(&frame), [-LOOK; 2], [LOOK; 2], 0.1);
        let mut back: Vec<f64> = below.filled().filter(|(p, _)| (edge + 0.1..edge + 0.6).contains(&p[0].hypot(p[1]))).map(|(_, z)| -z).collect();
        back.sort_by(f64::total_cmp);
        let board = back.get(back.len() / 2).map_or(1.6, |b| (tip - b).max(0.0));
        let length = Screw::at_least(board + seat + screw.nut_height + 0.5);
        vec![format!("{} x {} mm cap screw", screw.name, say(length)), format!("{} nut", screw.name)]
    };
    // In a sculpt the nut goes in from the hollow, if it can.
    let slot = if threaded || !m.sculpt || out < seat + screw.nut_height + NUT_SLIDE + NUT_FLOOR {
        None
    } else {
        let own_frame = Isometry::frame(hole.at, own, None).ok_or("a hole's axis has no direction")?;
        let turn = Isometry { turn: first.turn, shift: first.by };
        m.way_out(&Isometry { turn: own_frame.then(&turn).turn, shift: along(start, dir, seat) }, foot)?
    };
    let sunk = out - seat;
    let (need, what) = if threaded { (screw.head_height, "screw's head") } else { (screw.nut_height, "nut") };

    // Drawn from the part's own hole, so it stays under it.
    let rest = tip + out + 10.0;
    let mut body = vec![field(rod(mm(radius), tip, rest - tip))];
    if foot > radius {
        body.push(field(rod(mm(foot), foot_at, rest - foot_at)));
    }
    let on = |node: Node| place(node, On::Part(thing.name.clone()), mm3(hole.at), own, None);
    let node = cut(on(union(body)), others(m, i, to_base));
    let sink = if threaded { screw.head_room(tip + seat, rest) } else { screw.nut_room(tip + seat, rest) };
    let cutter = on(match slot {
        Some(degrees) => union(vec![screw.hole(tip - 1.0, tip + seat + screw.nut_height + NUT_SLIDE + 0.8), super::spun(screw.nut_slot(tip + seat, foot + 0.5), degrees)]),
        None => union(vec![screw.hole(tip - 1.0, rest), sink]),
    });
    let title = thing.title.clone();
    if sunk < need - 0.05 {
        m.report.warnings.push(format!("{title}: the {what} under a standoff stands {} mm out of the case", say(need - sunk)));
    }
    if to_base { m.base.push(node) } else { m.lid.push(node) }
    m.cuts.push(cutter);
    let copies = m.things[i].library.as_ref().map_or(1, |l| l.1.len());
    for one in hardware {
        m.report.need(copies, &format!("{one}, for {title}"));
    }
    let how = if threaded { "a screw from outside goes into its thread" } else if slot.is_some() { "a screw from the board goes into a nut that slides into it from the side" } else { "a screw from the board goes into a nut held in it" };
    Ok(Ok(format!("a standoff {} mm long in the {}; {how}", say(out - m.value(super::WALL)), if to_base { "base" } else if threaded { "lid" } else { "lid, so the part goes on the lid first" })))
}

/// Ribs under and over a part, and a low rim round it.
fn cradle(m: &mut Maker, i: usize, no_holes: bool) -> Result<(), String> {
    /// The ribs, and how far apart they are.
    const THICK: f64 = 1.2;
    const APART: f64 = 7.0;
    const RIM_HIGH: f64 = 3.0;
    /// Less room than this under a part needs no rib.
    const LEAST: f64 = 0.15;
    let thing = &m.things[i];
    let (name, title) = (thing.name.clone(), thing.title.clone());
    let body = || Node::Body(name.clone());
    let (lo, hi) = m.bounds([&thing.mesh]).ok_or_else(|| format!("{name} has no shape"))?;
    let across = m.across();
    let grown = m.options.skin.is_none() && m.options.size.is_none();
    // Ribs from the far side of a tall skin would be poles: it lies on the
    // side that is near, which can be the lid, and nothing is over it.
    let middle = m.world(std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0));
    let far = |way: Vec3| -> Result<f64, String> {
        let out = m.crossing(&uses(SKIN), middle, way, 400.0)?.map_or(0.0, |(_, out)| out);
        Ok(out - (hi[2] - lo[2]) / 2.0 - m.value(super::WALL))
    };
    let (down, over) = if grown { (0.0, 0.0) } else { (far(m.up().map(|x| -x))?, far(m.up())?) };
    let in_lid = down > LONGEST && over < down;
    let away = if in_lid { down } else { over };
    let up = if in_lid { m.up().map(|x| -x) } else { m.up() };
    let (way_in, way_up) = if in_lid { (WAY_UP, WAY_IN) } else { (WAY_IN, WAY_UP) };

    // Two rows of ribs, crossing, in the middle of the part.
    let crate_ = || {
        let row = |k: usize| {
            let count = ((hi[k] - lo[k]) / APART).floor().max(1.0);
            let mut size = [hi[0] - lo[0] + 10.0, hi[1] - lo[1] + 10.0, 400.0];
            size[k] = THICK;
            let mut step = [0.0; 3];
            step[k] = APART;
            let mut center = [0.0; 3];
            center[k] = -APART * (count - 1.0) / 2.0;
            let one = field(Shape::Box { center: mm3(center), size: mm3(size), round: Num::ZERO });
            Node::Pattern { node: Box::new(one), copies: Copies::Linear { count: count.into(), step: mm3(step) }, blend: Num::ZERO }
        };
        let middle = On::Box { of: Box::new(body()), side: mm3([0.0; 3]) };
        Node::Place { node: Box::new(union(vec![row(0), row(1)])), on: middle, at: mm3([0.0; 3]), z: dir3(up), x: Some(dir3(across)) }
    };
    let less = |more: f64| Num::from(format!("-{CLEARANCE} - {}", say(more)).as_str());
    let mut base = Vec::new();
    if lo[2] - m.ends.0 > LEAST || !grown {
        // Out to the rim, and a little into it.
        base.push(intersect(vec![column(body(), up, across, End::Past, End::Bottom(less(0.0)), format!("{CLEARANCE} + 0.3").as_str()), crate_()]));
    }
    let high = ((hi[2] - lo[2]) / 2.0).min(RIM_HIGH);
    let rim = super::fasten::by_the_wall(m, |by| column(body(), up, across, End::Past, End::Bottom(mm(high)), format!("{CLEARANCE} + {}", say(THICK + by)).as_str()));
    // Hollow down to the floor, where only the ribs are.
    base.push(cut(rim, vec![column(body(), up, across, End::Past, End::Past, CLEARANCE)]));
    let base = cut(union(base), vec![uses(way_in)]);
    if in_lid { &mut m.lid } else { &mut m.base }.push(base);

    // Over it, unless another part is there and holds it down.
    let over = intersect(vec![column(body(), up, across, End::Top(CLEARANCE.into()), End::Past, Num::ZERO), crate_()]);
    let ribs = m.ends.1 - hi[2] > LEAST || !grown || m.options.style == super::Style::Hug;
    let (near, other) = if in_lid { ("lid", "base") } else { ("base", "lid") };
    if away > LONGEST {
        m.report.made.push(format!("a cradle for {title} in the {near}"));
        m.report.skip(format!("{title}: ribs to keep it down"), format!("the {other} is {} mm away from it, so they would be poles: stick it down, or put something in between", say(away.round())));
        return Ok(());
    }
    if ribs {
        if in_lid { &mut m.base } else { &mut m.lid }.push(cut(over, vec![uses(way_up)]));
    }
    let how = if ribs { format!(", and ribs in the {other} to keep it down") } else { "; the lid itself keeps it down".into() };
    m.report.made.push(format!("a cradle for {title}{how}"));
    if no_holes && m.things[i].library.is_some() {
        m.report.skip(format!("{title}: standoffs"), "its library entry names no mounting holes, so it lies in a cradle instead");
    }
    Ok(())
}
