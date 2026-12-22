# Enclosures: a case round the parts, in one call

Place the parts, then ask for the case:

```sh
fission-app parts place clock.fission my-board --at 0,0,6      # starts the design
fission-app parts place clock.fission my-battery --at 38,-10,0
fission-app enclosure clock.fission --export clock.3mf
```

That makes a base and a lid with room for each part, standoffs under the
board's own mounting holes, openings for the ports the library names, and
screws into captive nuts. It checks that all of it goes together, says what it
made and what it left out and why, saves the case in the design, and writes
the pieces the way up they print. The parts themselves are never printed.

![A hugging case round three things that don't line up, and a section through it](img/enclosure.png)

*[enclosure-parts.fission](examples/enclosure-parts.fission), made-up things
standing in for parts, with `--style hug`.*

## What it does

1. **Room.** The parts are grown by the clearance and joined: that is the
   inside. Grown by the wall as well, it is the outside. This is field
   geometry, so it can't fail on an awkward shape.
2. **Style.** `box` (the default) is a round-cornered box, `soft` one smooth
   outline round everything, `hug` each part's own shape flowing into the next.
   All three are flat underneath.
3. **Standoffs** under each mounting hole. A plain hole gets a screw from the
   board into a nut held in the standoff's foot; a threaded one a screw from
   outside. There are no heat-set inserts. A part without holes lies in a
   cradle of ribs, and ribs in the lid keep it down.
4. **Openings** for ports, screens, lenses and buttons, from the library's
   named points: round a USB-C port, the largest plug the standard allows with
   0.3 mm to spare all round. Where the library names nothing, the wall stays
   closed and the report says which part and what is missing. Nothing is guessed.
5. **Base and lid**, split through the middle of the side ports, with a lip
   that locates them. Screws into captive nuts hold it shut, or snap hooks, or
   nothing.
6. **Exact cuts last.** Holes, nut pockets, openings and the split are exact
   shapes cut from the finished mesh, so a 2.9 mm hole is 2.9 mm whatever the
   mesh of the curved skin.
7. **The check**: every piece closed and in one piece, no wall thinner than
   asked, each part with its clearance, every part able to go straight into
   the base in some order, and the lid on over them.

Exit code 3 means the case was made and saved, but something doesn't fit. The
report says what, where, and by how much.

## Options

| Option | Default | |
|---|---|---|
| `--parts NAME,NAME` | every library part | Bodies of the design can go in too. They name no ports or holes. |
| `--ports KIND,KIND` | all the library names | Openings for these only, by kind or name; `none` for none. |
| `--style box\|soft\|hug` | `box` | |
| `--wall`, `--clearance` | 2, 0.5 mm | |
| `--corner`, `--blend` | 5, 6 mm | The upright corners; a hugging case's seams. |
| `--size X,Y,Z` | as small as fits | A box this big outside. |
| `--skin NAME` | | Your own outside: see below. |
| `--up X,Y,Z` | `0,0,1` | The way the lid comes off. |
| `--split MM`, `--split-normal X,Y,Z` | through the side ports, level | The split can lean. |
| `--fasten M2\|M2.5\|M3\|M4\|snap\|none`, `--count N` | M2.5, 2 or 4 by size | |
| `--lip MM` | 2.5 | |
| `--cell MM` | 0.4 | Mesh cells of the curved parts. |
| `--out`, `--export`, `--json`, `--replace`, `--no-check`, `--no-lid` | | `fission-app enclosure --help` |

**Snap hooks** bend as they go in, and the report says how much. In a shallow
base that is more than PLA stands: print the lid in PETG, or use screws.

## It stays editable

The case is the design's [scene](scenes.md): ordinary nodes with names (`Case
skin`, `Case openings`, ...) and four or five [knobs](scenes.md#knobs).

```sh
fission-app knobs clock.fission --set case_wall=2.4 --set case_clearance=0.8
fission-app enclosure check clock.fission       # does it still fit?
fission-app export clock.fission clock.3mf
```

Move a part and the case moves with it: the skin grows round it, and its
standoffs and openings go along, because they are drawn in the part's own
coordinates. The screws that hold the case shut keep their distance from the
corners of the parts' box, so a part pushed sideways can end up in a screw
post; the check says so. Run `enclosure` again to plan it afresh. That keeps
the knobs you turned, and whatever else the scene defines. A scene that isn't
a case is only replaced with `--replace`.

The app shows the same thing: base, lid and parts as bodies, the knobs as
sliders.

## Your own outside

`--skin` takes a body of the design, or a node its scene defines, as the
outside. It can be any shape with an inside: the hollow, the standoffs, the
openings, the split and the fasteners are all worked out from it and the
parts, and none of them expects a box, a flat wall or a level top.

```ron
scene: Some((define: [(name: "Pebble", node: Union(blend: 8, nodes: [
    Field(shape: Ellipsoid(center: (-12, 0, 12), radii: (30, 36, 22))),
    Field(shape: Ellipsoid(center: (14, 0, 12), radii: (34, 32, 20)), blend: 8),
]))])),
```

```sh
fission-app enclosure remote.fission --skin Pebble --split-normal 0.1,0,1
```

A skin that is too small is not made larger. The report says so:
`Board doesn't fit inside this skin: it goes 0.8 mm into the wall at (21, 4, 9),
and needs 1.3 mm more room there`.

### A sculpt as the outside

A mesh from an STL, 3MF or OBJ file can be the skin as well
([meshes.md](meshes.md) has how to get one into a design and large enough):

```sh
fission-app enclosure case.fission --skin Mesh1 --up 0,0,-1 --export case.3mf
```

Here `--up 0,0,-1` puts the lid underneath, where it doesn't show. It is the same
case as any other, with these differences:

- **The surface is the file's own.** Only the openings and the split cut it. The
  report says how far the finished outside is from the original.
- **Standoffs** go on whichever of the base and the lid is nearer, as a sculpt can
  be many times taller than the board.
- **A part without mounting holes** lies in a cradle on the nearer side. Ribs to
  keep it down are left out where the other side is more than 45 mm away, and the
  report says so.
- **Screw posts** stand along the wall, near the split, joined to it. Their nuts
  slide in from inside, so no nut shows on the outside.
- **A port deep behind the surface** gets a funnel: from 10 mm in front of the
  socket the opening widens outwards, with a wall of its own, so a plug and the
  fingers on it reach. That works to 45 mm deep. Further in, the opening is made
  and the report warns.
- **What a case can't have is left out and said**: an opening the wall runs
  alongside, a screw with no room for its post.
- **Each piece prints the way up it has something flat to stand on.** A sculpt with
  none stands on the split.

`--ports ethernet,usb-c` makes only those openings; `--ports none` leaves the
surface whole.

## The steps on their own

```sh
fission-app enclosure box tray.fission --size 60,40,20 --open
fission-app enclosure standoffs tray.fission --part my-board --height 6 --plate 2
fission-app enclosure split box.fission --at 0,0,12
fission-app enclosure snap box.fission --at 26,0,12 --wide 0,1,0 --deep 6
```

A hollow box, standoffs under one board, a scene or a body in two pieces, and
a snap hook where two pieces meet. Each adds to the design's scene.

## Good to know

- The case is as good as the parts' files. A part nobody has verified keeps
  its warning in the report and on export: measure the real one first.
- Standoffs and openings need the library to know where the holes and ports
  are: [add them](parts.md#what-a-manifest-knows) with `fission-app parts
  points`.
- A wall is measured straight in from each place outside, on the meshes that
  are printed, and counts as thin when it is more than 0.06 mm short. Where a
  hole comes out of a slanting wall there is always a sharp edge; the report
  notes the bad ones.
- A port far behind the wall of a case that was grown round the parts gets its
  opening and a warning; in a skin of your own it gets a funnel. A button more
  than 30 mm behind it, or behind a wall that runs along with the way to it,
  gets none.
- Parts go straight down into the base. One that has to be tilted in is
  reported as not fitting.
