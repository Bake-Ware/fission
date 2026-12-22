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

Shapes, in world mm:

| Shape | Fields |
|---|---|
| `Sphere` | `center`, `radius` |
| `Capsule` | `a`, `b`, `radius` (at `a`), `end_radius` (at `b`; 0 or left out: the same). A tapered rod with round ends. |
| `Box` | `center`, `size`, `round` (edge and corner radius) |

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

## What happens to each seam

| Seam | Done as | So |
|---|---|---|
| Blended (`blend` > 0) | A field blend. A B-rep body is taken as its field recipe, exact while every feature that built it has one (extrude, revolve, booleans, moves); otherwise measured from its mesh. | A true fillet between flat faces, close to one between curved faces. |
| Sharp, fields on both sides | A field boolean. | Exact distances, meshed once at the end. |
| Sharp, a B-rep body on either side | An exact boolean on meshes, after the field side is meshed. | The B-rep part is its own tessellation (0.01 mm on export): bores, slots and pockets stay crisp. |

Put the precise cuts last, sharp, as B-rep bodies. In the gauntlet example
the bores are vertices exactly on their 1.6 mm cylinder with facets within
0.01 mm; cut in the field instead, at 1 mm cells, the same bores come out
up to 0.14 mm off and with about ten facets round.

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
for 0.2 s. The quick look's cells adapt
to the machine and the scene, aiming at about 70 ms a picture. If they tear a
thin wall open (the picture has holes or loose pieces the finished scene
didn't), smaller ones are used instead. Work on a value you have already moved past is stopped, and the
window never waits for any of it.

The quick look is only ever for the window. Exports and command-line renders
always use the design's cells, and an export also checks its meshes for places
they pass through themselves.

## Not yet

- Fields that read B-rep geometry live: distance from a body's face, keep-out
  zones taken from a body instead of a shape.
- Handles in the viewport for knobs (they are sliders in a panel).
- A sculpting brush whose strokes land in the tree as field nodes.
- Editing the scene in the UI: today it is edited in the design file.
- Moving and patterning field nodes; more shapes (ellipsoids, sketch
  profiles as field nodes without a timeline body).
