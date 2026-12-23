# Scenes: organic skins with exact holes (experimental)

A part for home 3D printing often wants two things at once: a free-form
skin (a wrist gauntlet, a grip, an enclosure that hugs a board) and precise
features in it (screw bores, standoffs, pockets). A field body does the
first well: blends and shells can't fail. A B-rep body does the second
well: a 3.2 mm bore is a 3.2 mm cylinder. A **scene** puts them together.

- The **timeline** builds B-rep bodies as it always has, each with its own
  feature history.
- The **scene** is one boolean tree over those bodies and field shapes,
  saved in the design file. It is what gets printed.
- On export the scene comes out as **one watertight mesh**: the field
  skin is meshed first, then sharp B-rep cuts and joins are applied to it
  as exact mesh booleans, so holes keep the B-rep's precision whatever the
  field's mesh cell size.

## In a design file

```ron
scene: Some((
    cell: 0.5,
    root: Cut(
        from: Union(blend: 5.0, nodes: [
            Field(shape: Capsule(a: (0, -5, 0), b: (0, 115, 0), radius: 32, end_radius: 27)),
            Body("Pad"),
        ]),
        tools: [
            Field(shape: Capsule(a: (0, -5, 0), b: (0, 115, 0), radius: 29.6, end_radius: 24.6)),
            Body("Bores"),
        ],
    ),
)),
```

| Node | What it is |
|---|---|
| `Body("name")` | A body the timeline built, by its body name or the name of the feature that created it. |
| `Field(shape: ..., blend: r)` | A field shape. `blend` is the radius it meets the nodes before it with. |
| `Union(nodes: [...], blend: r)` | Everything in `nodes` joined. |
| `Cut(from: ..., tools: [...], blend: r)` | `from` with each tool taken away. |
| `Intersect(nodes: [...], blend: r)` | What all of `nodes` share. |
| `Shell(node: ..., thickness: t)` | Hollowed inward to a closed wall `t` thick. Open it with a Cut or an Intersect. |
| `Move(node: ..., by: (x, y, z), axis: (0, 0, 1), degrees: d, about: (0, 0, 0))` | The node turned, then shifted. Leave out what you don't need. |
| `Pattern(node: ..., copies: ..., blend: r)` | Copies of the node, joined with their seams rounded by `blend`. |
| `Grow(node: ..., by: c, blend: r)` | Everything within `c` of the node: a body, a Union of bodies, or anything else. See [Following bodies](#following-bodies). |
| `Swell(node: ..., near: ..., by: h, reach: d, blend: r)` | The node grown by `h` where it touches `near`, easing off to nothing `d` away. |
| `Use("name")` | A node the scene `define`s, by its name. See [Names and pieces](#names-and-pieces). |
| `Exact(shape)` | A `Box`, `Extrude` or `Revolve` without a `round` of its own, cut or joined exactly, as a B-rep body is. |
| `Place(node: ..., on: ..., at: (x, y, z), z: (0, 0, 1), x: ...)` | A node drawn at the origin, put somewhere: on a library part, or on the box round other nodes. See [Lining up with parts](#lining-up-with-parts). |
| `Column(node: ..., along: (0, 0, 1), from: ..., to: ..., grow: c, outline: ..., round: r)` | The outline a node has seen along `along`, with straight sides: room for something that goes in from there. |
| `Section(node: ..., on: ..., at: ..., z: ..., along: ...)` | What of the node lies on one plane, going straight on both ways. To cut or intersect with. |
| `Measured(node: ..., cell: c)` | The node as the one solid it looks like from outside. For hollowing or shrinking joined pieces: on its own a join is only as deep as the deepest piece, which leaves walls standing where pieces meet. |

`copies` is one of

- `Linear(count: n, step: (x, y, z))`
- `Circular(count: n, axis: (0, 0, 1), about: (0, 0, 0), degrees: 360)`: spread
  evenly all the way round, or from first to last over fewer degrees
- `Mirror(normal: (1, 0, 0), origin: (0, 0, 0))`: the node and its reflection

A moved or patterned body stays a B-rep part: its sharp seams are still cut
exactly, once for each copy.

Shapes, in world mm:

| Shape | Fields |
|---|---|
| `Sphere` | `center`, `radius` |
| `Capsule` | `a`, `b`, `radius` (at `a`), `end_radius` (at `b`; 0 or left out: the same). A tapered rod with round ends. |
| `Box` | `center`, `size`, `round` (edge and corner radius) |
| `Ellipsoid` | `center`, `radii: (x, y, z)` |
| `Tube` | `points: [(x, y, z), ...]`, `radius`, `end_radius`, or `radii: [...]` with one for each point; `closed`. A round rod along the smooth curve through the points: ribs, tendons, struts, handles. |
| `Extrude` | `profile`, `distance`, `symmetric`, `round` (both ends' rims and straight corners) |
| `Revolve` | `profile`, `axis`, `origin`, `degrees` (left out: all the way round), `round` (straight corners). The axis lies in the profile's plane. |

A `profile` is

- `Sketch(name: "Outline")`: a sketch in the timeline, by its feature's name.
  All of it but its holes; or `at: [(x, y), ...]` for just the regions round
  those points
- `Rect(center: (x, y), size: (w, h))`, `Circle(center: (x, y), radius: r)` or
  `Polygon(points: [(x, y), ...])`, each with `plane: XY` (or `XZ`, `YZ`) and
  `offset` along the plane's normal if need be

Every number can be an **expression** over the document's user parameters,
in quotes: `radius: "wrist / 2 + clearance"`, `center: (0, "deck_y", 0)`,
`cell: "wall / 5"`. The rules are the ones of every other value box: units
(`1 in`), arithmetic, `sin cos tan sqrt min max round`..., and parameters
that build on each other. A value that can't be worked out is reported with
where it is:

```
scene: Cut > from: Union > node 1: Field Sphere: radius "wrst / 2": no parameter named 'wrst'
```

A group's seams are rounded by the larger of its own `blend` and each
node's. `cell` is the mesh cell size for field parts in mm; 0 picks their
longest side over 256.

## Names and pieces

A node used in several places gets a name, and a scene that prints as several
things says which:

```ron
scene: Some((
    define: [
        (name: "Skin", node: Field(shape: Box(center: (0, 0, 10), size: (60, 40, 20), round: 5))),
        (name: "Over", node: Exact(Box(center: (0, 0, 62), size: (200, 200, 100)))),
    ],
    pieces: [
        (name: "Base", node: Cut(from: Shell(node: Use("Skin"), thickness: 2), tools: [Use("Over")])),
        (name: "Lid", node: Intersect(nodes: [Shell(node: Use("Skin"), thickness: 2), Use("Over")]), up: Some((0, 0, -1))),
    ],
))
```

`pieces` takes the place of `root`. Each is shown, checked and exported by
itself (3MF, OBJ: an object each; STL: a file each), turned so its `up` is up.
A named node is only worked out once, however often it is used.

## Lining up with parts

`Place` counts from what it is `on`:

- `World`, if nothing is given
- `Part("Board")`: a [library part's](parts.md) own coordinates, in which its
  manifest gives its holes and ports. The node goes wherever the part goes,
  onto every copy of it
- `Box(of: node, side: (x, y, z))`: a point of the box round a node. `side`
  goes from -1 to 1 along each axis; `(0, 0, 1)` is the middle of its top

A `Column` runs from one end to another: `Bottom(d)` and `Top(d)` are `d` past
the node's own lowest and highest points, `BottomOf(node, d)` and `TopOf(node,
d)` past another's, `At(d)` that far from the origin, and `Past` has no end.
Its `outline` is `Close(w)`, the node's own with notches narrower than `2 w`
filled in, or `Box`. Like `Grow`, both only measure the nodes they look at.

`fission-app enclosure` makes [whole cases](enclosures.md) out of these.

## What happens to each seam

| Seam | Done as | So |
|---|---|---|
| Blended (`blend` > 0) | A field blend. A B-rep body is taken as its field recipe, exact while every feature that built it has one (extrude, revolve, booleans, moves); otherwise measured from its mesh. | What a ball of that radius would leave: a true fillet, at any angle between the faces and in corners where several parts meet. |
| Sharp, fields on both sides | A field boolean. | Exact distances, meshed once at the end. |
| Sharp, a B-rep body on either side | An exact boolean on meshes, after the field side is meshed. | The B-rep part is its own tessellation (0.01 mm on export): bores, slots and pockets stay crisp. |

Neighbours in one list that blend by the same radius are rounded by one ball
against all of them, so their order doesn't matter, and a narrow gap (between
two ribs, say) fills to where the ball rests. A part's own inner corners stay
as they are, except where another part's fillet runs into them.

Blends go inside blends, as deep as you like and with any radii: each one
rounds its seams with the surface the one inside it really leaves. So a groove
with rounded edges can be cut from an ear before the ear is blended onto a
head, or from both afterwards.

What a blend can't do is round something its ball doesn't fit in. Where a wall,
a gap, or the lens two parts share is thinner than twice the radius, no fillet
exists. The mesh is still closed there, but the surface has a step, and the
export says which node it is:

```
no room for the 4 mm blend of Union > node 2: Intersect near (-3.3, 3.0, -14.3):
a part or a gap there is thinner than a ball of that radius, so the surface has
a step; a smaller blend would fit
```

Put the precise cuts last, sharp, as B-rep bodies. In the gauntlet example
the bores are vertices exactly on their 1.6 mm cylinder with facets within
0.01 mm; cut in the field instead, at 1 mm cells, the same bores come out
up to 0.14 mm off and with about ten facets round.

## Following bodies

`Grow` and `Swell` read the geometry of timeline bodies as it is each time the
design is built, so the skin follows when a body changes. A body used only
this way is measured, not taken in: it stays a body of its own beside the
scene, and isn't exported with it.

**A keep-out**: whatever is cut with a grown body stays that far from it.

```ron
tools: [Grow(node: Body("Board"), by: "clearance")]
```

**A case**: grow the parts together, round it off with a blend, hollow it.

```ron
Shell(thickness: "wall", node: Union(blend: 3, nodes: [
    Grow(node: Union(nodes: [Body("Board"), Body("Battery")]), by: "clearance + wall"),
    Field(shape: ...),
]))
```

**A skin that swells** near a body, or near one of its faces:

```ron
Swell(node: ..., near: Body("Standoffs"), by: 1.5, reach: 10)
Swell(node: ..., near: Face(body: "Board", normal: (0, 0, 1)), by: 1.5, reach: 10)
```

The face is looked for afresh each time: the one pointing along `normal`
(within 10 degrees), the furthest out if there are several, or the one centered
nearest `at: (x, y, z)` if that is given. `near: Node(...)` takes any node.

## How exact it is

| | Distance |
|---|---|
| `Sphere`, `Capsule`, `Box`, `Ellipsoid`, `Extrude`, `Revolve`, and a body made only of extrudes, revolves, booleans and moves | Exact, outside and on the surface. |
| `Tube` | Within 0.005 mm of the smooth curve and of the radius asked for. |
| A body with a fillet, chamfer, thread..., or from a STEP file | Measured from its mesh, which is within 0.02 mm of it. Each solid in a file counts by itself, so solids that touch or run into each other are fine, a cavity stays one, and a loose surface has a clearance but no inside. |
| A mesh from a file ([meshes.md](meshes.md)) | Exact to the mesh, inside and out, however many triangles it has; inside is told by winding number. Its surface keeps its own triangles in the result wherever the scene leaves it alone. |
| Inside a join, or outside a cut or an intersection | Can read short near a seam, never long. So a `Shell` wall can come out thicker near an inside corner, not thinner; and growing a *cut* gives sharp corners where a true offset is round. |
| `Swell` | Its surface is where the numbers put it. Away from that, exact where the swelling is flat (at `near`, and out of `reach`) and short on the slope between. So a `Shell` *of* a swelling is never thinner than asked, but on the slope up to about half as thick again (2 mm asked, 1.97 to 3.03 measured, swelling 1.5 over 10). For an even wall, shell first and swell that. |

`Grow` adds that 0.02 mm for a body measured from a mesh, so the distance is
never short. What is left is the scene's own mesh: flat faces are exact, and
round an edge its facets cut across the curve. Measured round a STEP file of
three touching solids, one with rounded edges, with 0.5 mm cells:

| Clearance asked | Least | Most |
|---|---|---|
| 3 mm | 2.990 | 3.051 |
| 1.5 mm | 1.503 | 1.572 |
| 0.8 mm | 0.769 | 0.871 |
| 0.4 mm | 0.388 | 0.474 |

Keep `cell` no larger than the clearance, and smaller if hundredths matter.

## Using it

```sh
fission-app export docs/examples/claybox-gauntlet.fission out/gauntlet.3mf
# exported the scene to out/gauntlet.3mf: 235704 triangles, closed, 1 piece,
#   genus 4, volume 41737.6 mm³; 3 mesh boolean(s), field cells 0.500 mm
fission-app render docs/examples/claybox-gauntlet.fission out/gauntlet.png --azimuth 35 --elevation 30
fission-app export docs/examples/claybox-gauntlet.fission out/parts.3mf --bodies   # the timeline's bodies instead
```

The export line says whether the mesh is closed, how many pieces it is in,
and its genus (holes through it), so an agent can check a print without
opening it. Closed is checked the way STL and 3MF readers see the file,
with corners at the same place taken as one. Where the solid pinches (two
parts meeting along a single edge, or the field mesher's rare four-triangle
edges on a shallow sharp rim), the two sheets' vertices are set a micron
apart, so the file stays manifold. `render` and the viewport show the scene in place of the
bodies it takes in; hide **Scene** in the browser to see and pick those
bodies. STEP is refused for a scene: it is a mesh.

## Knobs

A **knob** is a user parameter meant to be turned: it has a label in its
user's terms, a range, a step and a group. Whoever makes the design picks
the few that matter; the rest stay parameters.

```ron
parameters: [
    (name: "wrist", expression: "64 mm", knob: Some((
        label: "Wrist width", min: 56, max: 76, step: 1, group: "Fit"))),
    (name: "wall", expression: "2.4 mm", knob: Some((
        label: "Shell thickness", min: 1.6, max: 4, step: 0.2, group: "Fit"))),
    (name: "inner", expression: "wrist / 2 - wall"),   // follows them, no knob
],
```

`label` and `group` may be left out, and `step: 0` slides smoothly. `min` and
`max` are in mm, degrees, or plain numbers for a parameter whose `quantity`
is `Count`; a count only takes values on its steps. A knob's own expression
has to be a plain value: a parameter that follows others can't be one.

```sh
fission-app knobs arm.fission                                  # list them, by group
fission-app knobs arm.fission --json
fission-app knobs arm.fission --set wrist=68 --set wall=3      # save into the file
fission-app knobs arm.fission --set wrist=68 --out big.fission # or into a copy
fission-app export arm.fission big.3mf --set wrist=68          # for this export only
fission-app render arm.fission big.png --set "Wrist width=68"  # labels work too
```

Saving changes only the values in the file's text: comments and layout
stay. A value out of range is refused with the range. So is one the design
can't be built at, with what failed; nothing is saved or written then, and
several `--set`s go in together or not at all.

In the app, a design with knobs shows them as a panel of sliders. A turn the
model can't follow says why there, and the knob goes back to the last value
that built. One turn is one undo step.

### While you drag

A change to a design with a scene is shown twice: at once as a quick look with
larger field cells, then with the design's own cells when nothing has changed
for 0.2 s. The quick look's cells adapt to the machine and the scene, aiming at
about 70 ms a picture (on a busy 12-thread desktop: 80 ms for the gauntlet example, 160 ms for
the deck example, whose thin tray won't hold with cells that large). If they tear a thin wall open (the picture has holes or
loose pieces the finished scene didn't), smaller ones are used instead. Work
on a value you have already moved past is stopped, and the window never waits
for any of it.

The quick look is only ever for the window. Exports and command-line renders
always use the design's cells, and an export also checks its meshes for places
they pass through themselves.

## An example with all of it

[claybox-deck.fission](examples/claybox-deck.fission) is a wrist-worn board
carrier with five knobs: wrist width, shell thickness, deck height, room round
the board and rib thickness. Its deck is the board itself, grown, blended with
a mound and four ribs into the skin; its pocket is the board, its underside
parts and its plug grown by the clearance. Captive M2.5 nuts drop into hex
shafts from the arm side; there are no heat-set inserts. It comes out closed
and in one piece at both ends of every knob, which a test checks.

```sh
fission-app export docs/examples/claybox-deck.fission deck.3mf --set wrist=70 --set deck=12
```

## Library parts

[Library parts](parts.md) never become print. Named in a `Union`, a part is
left out; as a tool of a `Cut` it cuts, but with no clearance. Two ways to give
it room: `Grow(node: Body("Board"), by: "clearance")`, which follows its shape
all round, or a `Pocket` body, whose straight sides let it be lifted out. A
`Grow` or a `Swell` only measures a part, so it may be used there anywhere, in
the print too: that is a skin round the part, not the part.

Where nothing but a part would be left, as in `Cut(from: Body("Board"), ...)`,
in an `Intersect`, or grown by nothing, export says so and stops.

## Not yet

- Handles in the viewport for knobs (they are sliders in a panel).
- A sculpting brush whose strokes land in the tree as field nodes.
- Editing the scene in the UI: today it is edited in the design file.
- Picking a Swell's face in the viewport.
