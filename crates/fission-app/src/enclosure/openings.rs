//! Openings in the case for each part's ports, buttons, screen and lens, cut
//! exactly from the points its library entry names. Where those say nothing
//! the wall stays closed, and the report says which part and what is missing.

use fission_model::scene::{Node, On, Profile, Shape};
use fission_model::{Num, OriginPlane};
use fission_parts::Opening;

use super::{along, dot, mm, mm3, place, say, uses, Maker, Vec3, SKIN};

/// What a plug of a kind needs: the largest body its connector's standard
/// lets it have, width by height.
const PLUGS: [(&str, [f64; 2], &str); 4] = [
    ("usb-c", [12.35, 6.5], "the largest plug the USB-C standard allows"),
    ("micro-usb", [10.6, 8.5], "the largest plug the micro-USB standard allows"),
    ("usb-a", [16.0, 8.0], "the largest plug the USB-A standard allows"),
    // The plug goes into the socket, latch and all.
    ("ethernet", [11.7, 8.3], "an RJ45 plug, which is smaller than its socket"),
];

/// Kinds that are inside a case: a cable or an antenna goes on them before
/// it is shut.
const INTERNAL: [&str; 6] = ["u.fl", "ipex", "antenna", "jst", "battery", "header"];

/// Room round a plug, a screen's lit area, a card or a button.
const PLUG_PLAY: f64 = 0.6;
const EDGE: f64 = 0.5;
/// Round a connector whose plug isn't known.
const UNKNOWN_PLUG: f64 = 3.0;
/// The least hole a button can be pressed through, with something thin.
const POKE: f64 = 3.0;
/// How far a cutter goes on past the wall, so a thicker wall is still cut.
const PAST_WALL: f64 = 8.0;
/// Further from the wall than this, a plug would hardly reach.
const DEEP: f64 = 12.0;
/// Where a funnel for a plug starts, and how much it widens as it goes out:
/// about 30 degrees to a side. A deeper one would take too much of a sculpt.
const FUNNEL: f64 = 10.0;
const WIDENS: f64 = 0.6;
const DEEPEST: f64 = 45.0;
/// Further back than this, nothing thin enough for the hole presses a button.
const TOO_DEEP: f64 = 30.0;

/// What is cut for an opening, and why it is that size.
struct Cutter {
    size: [f64; 2],
    round: f64,
    /// It widens by as much as it goes out, as a lens sees.
    cone: bool,
    /// More about it, for the report.
    note: Option<String>,
}

fn cutter(o: &Opening) -> Option<Cutter> {
    let kind = o.kind.to_lowercase();
    if INTERNAL.contains(&kind.as_str()) {
        return None;
    }
    let round_to = |size: [f64; 2], r: f64| r.min(size[0].min(size[1]) / 2.0);
    let wider = |by: f64| {
        let size = o.size.map(|s| s + by);
        Cutter { size, round: round_to(size, o.round + if o.round > 0.0 { by / 2.0 } else { 0.0 }), cone: false, note: None }
    };
    if let Some((_, plug, why)) = PLUGS.iter().find(|(k, ..)| *k == kind) {
        // Never smaller than the socket itself.
        let size: [f64; 2] = std::array::from_fn(|k| plug[k].max(o.size[k]) + PLUG_PLAY);
        return Some(Cutter { size, round: round_to(size, 2.5), cone: false, note: Some(format!("for {why}")) });
    }
    Some(match kind.as_str() {
        "screen" | "display" | "led" | "light" | "sensor" => wider(2.0 * EDGE),
        "microsd" | "sd" => wider(2.0 * EDGE + 1.0),
        "button" | "switch" => {
            let across = POKE.max(o.size[0].max(o.size[1]) + 2.0 * EDGE);
            Cutter { size: [across; 2], round: across / 2.0, cone: false, note: Some("to press it through".into()) }
        }
        "lens" | "camera" => Cutter { cone: true, note: Some("widening at 45 degrees, for what it sees".into()), ..wider(2.0 * EDGE) },
        _ => Cutter { note: Some(format!("the size of the plug isn't known: {} mm wider than the socket", say(UNKNOWN_PLUG))), ..wider(UNKNOWN_PLUG) },
    })
}

/// An opening of a placed part, in the world.
struct Placed<'a> {
    thing: usize,
    name: String,
    opening: &'a Opening,
    at: Vec3,
    out: Vec3,
    across: Vec3,
}

impl Placed<'_> {
    /// Square to the way out and to `across`.
    fn high(&self) -> Vec3 {
        let (o, a) = (self.out, self.across);
        [o[1] * a[2] - o[2] * a[1], o[2] * a[0] - o[0] * a[2], o[0] * a[1] - o[1] * a[0]]
    }
}

/// Every opening of every copy of the parts that go in.
fn placed<'a>(m: &'a Maker) -> Vec<Placed<'a>> {
    every(m).into_iter().filter(|p| wanted(m, p.opening)).collect()
}

fn wanted(m: &Maker, o: &Opening) -> bool {
    m.options.ports.as_ref().is_none_or(|ports| ports.iter().any(|p| p.eq_ignore_ascii_case(&o.kind) || (!o.name.is_empty() && p.eq_ignore_ascii_case(&o.name))))
}

/// The same, whether asked for or not.
fn every<'a>(m: &'a Maker) -> Vec<Placed<'a>> {
    let mut out = Vec::new();
    for (i, thing) in m.things.iter().enumerate() {
        let Some((points, places)) = &thing.library else { continue };
        let same = |o: &Opening| points.openings.iter().filter(|p| p.kind == o.kind).count() > 1;
        for (n, o) in points.openings.iter().enumerate() {
            for p in places {
                let nth = 1 + points.openings[..n].iter().filter(|q| q.kind == o.kind).count();
                let title = match (o.name.is_empty(), same(o)) {
                    (false, _) => format!("{} \"{}\"", o.kind, o.name),
                    (true, true) => format!("{} {nth}", o.kind),
                    (true, false) => o.kind.clone(),
                };
                out.push(Placed { thing: i, name: format!("{}: {title}", thing.title), opening: o, at: p.point(o.at), out: p.dir(o.out), across: p.dir(o.across) });
            }
        }
    }
    out
}

/// Where the ports in the sides are: a split through them leaves neither
/// half with a bridge to print over one.
pub fn side_ports(m: &Maker) -> Vec<Vec3> {
    let side = |p: &&Placed| dot(p.out, m.up()).abs() < 0.5 && !matches!(p.opening.kind.as_str(), "button" | "switch") && cutter(p.opening).is_some();
    placed(m).iter().filter(side).map(|p| p.at).collect()
}

/// The way of a plug to its port, seen from above: nothing may stand in it.
pub struct Corridor {
    from: [f64; 2],
    way: [f64; 2],
    half: f64,
}

impl Corridor {
    /// How far a point is from it.
    pub fn distance(&self, p: [f64; 2]) -> f64 {
        let d = [p[0] - self.from[0], p[1] - self.from[1]];
        let on = d[0] * self.way[0] + d[1] * self.way[1];
        let off = (d[0] * self.way[1] - d[1] * self.way[0]).abs() - self.half;
        (-on).max(0.0).hypot(off.max(0.0))
    }
}

pub fn corridors(m: &Maker) -> Vec<Corridor> {
    let back = m.frame.inverse();
    let own = |d: Vec3| fission_kernel::Isometry { turn: back.turn, shift: [0.0; 3] }.apply(d);
    let one = |p: &Placed| {
        let c = cutter(p.opening)?;
        let (out, across, at) = (own(p.out), own(p.across), m.own(p.at));
        let len = out[0].hypot(out[1]);
        // One that opens up or down is over its own part.
        (len > 0.5).then(|| {
            let flat = across[0].hypot(across[1]) * c.size[0] + across[2].abs() * c.size[1];
            Corridor { from: [at[0], at[1]], way: [out[0] / len, out[1] / len], half: flat / 2.0 + 0.5 }
        })
    };
    placed(m).iter().filter_map(one).collect()
}

/// How square to the skin a cutter comes out of it, at worst: 1 is square,
/// 0 along it.
fn square(m: &Maker, p: &Placed, c: &Cutter, reach: f64) -> Result<f64, String> {
    const H: f64 = 0.1;
    let mut worst = 1.0f64;
    for (u, v) in RIM {
        let from = along(along(along(p.at, p.across, 0.9 * u * c.size[0] / 2.0), p.high(), 0.9 * v * c.size[1] / 2.0), p.out, 0.05);
        // One that starts outside is past the edge of the case.
        let Some((_, exit)) = m.crossing(&uses(SKIN), from, p.out, reach)? else { return Ok(0.0) };
        let d = m.distance(&uses(SKIN), &[exit - H, exit + H].map(|t| along(from, p.out, t)))?;
        worst = worst.min((d[1] - d[0]) / (2.0 * H));
    }
    Ok(worst)
}

/// The middle of a cutter and its four sides, in half sizes.
const RIM: [(f64, f64); 5] = [(0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];

/// The part whose body is in the way of a cutter, if one is.
fn blocked(m: &Maker, p: &Placed, c: &Cutter, reach: f64) -> Result<Option<String>, String> {
    let mut points = Vec::new();
    for (u, v) in RIM {
        let from = along(along(p.at, p.across, 0.8 * u * c.size[0] / 2.0), p.high(), 0.8 * v * c.size[1] / 2.0);
        points.extend((1..=(reach / 0.5) as usize).map(|i| along(from, p.out, i as f64 * 0.5)));
    }
    if points.is_empty() {
        return Ok(None);
    }
    for (i, thing) in m.things.iter().enumerate() {
        // The plug's own part may stand out beside its socket.
        if i != p.thing && m.distance(&Node::Body(thing.name.clone()), &points)?.iter().any(|d| *d < 0.0) {
            return Ok(Some(thing.title.clone()));
        }
    }
    Ok(None)
}

/// The room a part's plugs need at its sockets, for a case that is grown
/// round it: without it, a plug wider than the board would cut into the
/// floor, or along a wall beside it.
pub fn stubs(m: &Maker, thing: usize) -> Vec<Node> {
    let clearance = m.value(super::CLEARANCE);
    let mut done: Vec<*const Opening> = Vec::new();
    let mut out = Vec::new();
    for p in placed(m).into_iter().filter(|p| p.thing == thing && dot(p.out, m.up()).abs() < 0.5) {
        let Some(c) = cutter(p.opening).filter(|c| !c.cone && !done.contains(&(p.opening as *const _))) else { continue };
        done.push(p.opening);
        // The case keeps its clearance from this as from the part.
        let size = c.size.map(|s| (s - 2.0 * clearance).max(0.2));
        let profile = Profile::Rect { plane: OriginPlane::XY, offset: mm(-1.0), center: [Num::ZERO, Num::ZERO], size: size.map(mm), round: Num::ZERO };
        let shape = Shape::Extrude { profile, distance: mm(1.0), symmetric: false, round: Num::ZERO };
        out.push(place(Node::Exact(shape), On::Part(m.things[thing].name.clone()), mm3(p.opening.at), p.opening.out, Some(p.opening.across)));
    }
    out
}

pub fn make(m: &mut Maker) -> Result<(), String> {
    const REACH: f64 = 120.0;
    let mut cuts = Vec::new();
    let mut made = Vec::new();
    let mut skipped: Vec<(String, String)> = Vec::new();
    let mut warnings = Vec::new();
    let (mut liners, mut funnels): (Vec<Node>, Vec<Node>) = Default::default();
    for thing in &m.things {
        match &thing.library {
            None => skipped.push((format!("{}: openings", thing.title), "it is a body of the design, which names no ports; cut any it needs into the case by hand".into())),
            Some((points, _)) if points.openings.is_empty() => skipped.push((
                format!("{}: openings", thing.title),
                "its library entry names no ports, buttons or screen, so the case is closed there: add them with fission-app parts points".into(),
            )),
            _ => {}
        }
    }
    let mut done: Vec<(usize, *const Opening)> = Vec::new();
    let every = every(m);
    if let Some(ports) = &m.options.ports {
        let known = |port: &String| port == "none" || every.iter().any(|p| port.eq_ignore_ascii_case(&p.opening.kind) || port.eq_ignore_ascii_case(&p.opening.name));
        if let Some(odd) = ports.iter().find(|p| !known(p)) {
            let mut kinds: Vec<&str> = every.iter().map(|p| p.opening.kind.as_str()).collect();
            kinds.sort_unstable();
            kinds.dedup();
            return Err(format!("--ports: none of the parts has an opening called {odd} (they have: {})", kinds.join(", ")));
        }
    }
    for p in every {
        if !wanted(m, p.opening) {
            skipped.push((p.name.clone(), "left closed, as it isn't in --ports".into()));
            continue;
        }
        let Some(c) = cutter(p.opening) else {
            skipped.push((p.name.clone(), "it is used inside the case, so it has no opening".into()));
            continue;
        };
        let Some((_, exit)) = m.crossing(&uses(SKIN), along(p.at, p.out, 0.05), p.out, REACH)? else {
            skipped.push((p.name.clone(), "it isn't inside the case".into()));
            continue;
        };
        if let Some(other) = blocked(m, &p, &c, exit)? {
            skipped.push((p.name.clone(), format!("{other} is in front of it")));
            continue;
        }
        // Through a wall that runs along with it, a hole is a long slit.
        let square = square(m, &p, &c, REACH)?;
        if square < 0.4 && matches!(p.opening.kind.as_str(), "button" | "switch") {
            skipped.push((p.name.clone(), "the wall in front of it runs nearly along the way to it, so a hole would come out as a slit: turn the part, or cut one by hand".into()));
            continue;
        }
        if square < 0.4 {
            warnings.push(format!("the opening for {} comes out of the wall aslant, which leaves thin edges: turn the part so that it faces the wall", p.name));
        }
        let deep = exit - m.value(super::WALL);
        if deep > TOO_DEEP && matches!(p.opening.kind.as_str(), "button" | "switch") {
            skipped.push((p.name.clone(), format!("it is {} mm behind the wall, too far to press it through a hole: turn the part so it is nearer", say(deep))));
            continue;
        }
        let light = matches!(p.opening.kind.as_str(), "screen" | "display" | "led" | "light");
        let funnel = m.options.skin.is_some() && !c.cone && !light && deep > DEEP && deep <= DEEPEST;
        if funnel {
            let across = c.size[0].hypot(c.size[1]) + 2.0 * WIDENS * (exit - FUNNEL);
            made.push(format!("{} is {} mm behind the skin, so its opening widens to a funnel about {} mm wide outside, for the plug to reach it", p.name, say(deep), say(across.round())));
        } else if deep > DEEP && !matches!(p.opening.kind.as_str(), "screen" | "display" | "led" | "light") {
            warnings.push(format!("{} is {} mm behind the wall: check that what goes in reaches it, or turn the part so it is nearer", p.name, say(deep)));
        }
        let (w, h) = (say(c.size[0]), say(c.size[1]));
        let size = if c.round * 2.0 >= c.size[0].max(c.size[1]) - 1e-6 { format!("{w} mm round") } else { format!("{w} x {h} mm") };
        made.push(format!("an opening for {}: {size}{}", p.name, c.note.as_ref().map_or(String::new(), |n| format!(" ({n})"))));
        // On a part with copies the node goes on each of them already.
        if done.contains(&(p.thing, p.opening as *const _)) {
            continue;
        }
        done.push((p.thing, p.opening as *const _));
        let length = exit + PAST_WALL;
        let start = mm(0.05);
        let origin = [Num::ZERO, Num::ZERO];
        let shape = if c.cone {
            // A disc that widens: its section, turned about the way out.
            let r = c.size[0].max(c.size[1]) / 2.0;
            let points = [[0.0, 0.05], [r, 0.05], [r + length, length], [0.0, length]].map(|p| p.map(mm)).to_vec();
            Shape::Revolve { profile: Profile::Polygon { plane: OriginPlane::XZ, offset: Num::ZERO, points }, origin: mm3([0.0; 3]), axis: mm3([0.0, 0.0, 1.0]), degrees: 360.0.into(), round: Num::ZERO }
        } else {
            let profile = if c.round * 2.0 >= c.size[0].max(c.size[1]) - 1e-6 {
                Profile::Circle { plane: OriginPlane::XY, offset: start, center: origin, radius: mm(c.round) }
            } else {
                Profile::Rect { plane: OriginPlane::XY, offset: start, center: origin, size: c.size.map(mm), round: mm(c.round) }
            };
            Shape::Extrude { profile, distance: mm(length), symmetric: false, round: Num::ZERO }
        };
        let on = |node: Node| place(node, On::Part(m.things[p.thing].name.clone()), mm3(p.opening.at), p.opening.out, Some(p.opening.across));
        if funnel {
            // A cone from where the plug's end is, and a wall round it.
            let far = exit + PAST_WALL;
            let cone = |from: f64, more: f64| {
                let r = c.size[0].hypot(c.size[1]) / 2.0 + more;
                let at = |t: f64| r + WIDENS * (t - FUNNEL).max(0.0);
                let points = if from < FUNNEL { vec![[0.0, from], [r, from], [r, FUNNEL], [at(far), far], [0.0, far]] } else { vec![[0.0, from], [r, from], [at(far), far], [0.0, far]] };
                let points = points.into_iter().map(|p| p.map(mm)).collect();
                Shape::Revolve { profile: Profile::Polygon { plane: OriginPlane::XZ, offset: Num::ZERO, points }, origin: mm3([0.0; 3]), axis: mm3([0.0, 0.0, 1.0]), degrees: 360.0.into(), round: Num::ZERO }
            };
            let wall = m.value(super::WALL);
            let lined = |by: f64| on(super::field(cone(FUNNEL - wall - by, (wall + by) * 1.0f64.hypot(WIDENS))));
            liners.push(super::fasten::by_the_wall(m, lined));
            funnels.push(lined(3.0));
            cuts.push(on(Node::Exact(cone(FUNNEL, 0.0))));
        }
        cuts.push(on(Node::Exact(shape)));
    }
    if !liners.is_empty() {
        let clear = |way: &str| super::cut(super::union(liners.clone()), if m.defines(way) { vec![uses(way)] } else { vec![] });
        let (low, high) = (clear(super::WAY_IN), clear(super::WAY_UP));
        m.base.push(low);
        m.lid.push(high);
        m.funnels = funnels;
    }
    m.cuts.extend(cuts);
    m.report.made.extend(made);
    m.report.warnings.extend(warnings);
    for (what, why) in skipped {
        m.report.skip(what, why);
    }
    Ok(())
}
