# Field bodies (experimental)

A B-rep kernel keeps a solid as faces and edges. That is exact and easy to
reference, and brittle on free-form shapes: a blend between two curved bodies
is exactly where OpenCascade fails or crashes.

A **field body** keeps the solid as a signed distance function instead: for any
point, how far it is from the surface, negative inside. Booleans are `min` and
`max` of two distances, so they can't fail. Blends, shells and all-edge fillets
are arithmetic on the distance, so they can't fail either.

The usual price of this ("SDF modeling") is precision: primitives placed by
eye, everything a little soft. Fission's field bodies are built from the same
sketch profiles the B-rep kernel extrudes and revolves, with the exact distance
to their lines, arcs and circles. A 10 mm bore is 10 mm, at any mesh size.

## Using it

Nothing changes until a body becomes a field body. Two features make one:

| Feature | In the app | What it does |
|---|---|---|
| **Blend** | MODIFY ▸ Blend | A Combine (Join, Cut or Intersect) whose seam is rounded to a radius. The target becomes a field body. |
| **Field** | MODIFY ▸ Convert to Field | Turns bodies into field bodies as they are. |

From then on, features applied to that body are the field's:

- **Extrude / Revolve / Hole / Sphere / Torus** with Join, Cut or Intersect: exact, sharp-edged.
- **Combine** and **Blend** with other bodies. A B-rep body that meets a field body is converted on the way in.
- **Fillet** and **Chamfer** with no edges picked: every edge at once.
- **Shell**, closed or open through a flat face.
- **Move, Mirror, Scale, Pattern, Joint**.

In a design file:

```ron
(name: "Blend1", kind: Blend(target: 0, tools: [1], operation: Join, radius: 6.0)),
(name: "Field1", kind: Field(bodies: [], cell: 0.0)),
```

`cell` is the size of the mesh cells the body is shown and exported with, in
mm. 0 picks one from the body's size: its longest side over 160 for display,
over 256 for export.

Three designs to open and take apart are in [`docs/examples`](examples):

```sh
fission-app docs/examples/field-bracket.fission      # a post blended into a plate, five exact bores
fission-app docs/examples/field-enclosure.fission    # a sketched slot: field, fillet all, shell, square opening
fission-app docs/examples/field-knob.fission         # a ball bridged to a base it doesn't touch, a blended groove
fission-app export docs/examples/field-bracket.fission out/bracket.stl
```

## What is exact

- **Dimensions.** Flat and round faces sit exactly where their sketch and
  distance put them. Features cut after a blend are as exact as before it.
- **Blend radius.** A blend is a true fillet of that radius between flat faces
  at any angle, and close to one between curved faces. Neither surface moves
  further than the radius from where they meet.
- **Level faces.** A blend only acts where an edge really is. A post flush with
  the underside of the plate it joins leaves that underside flat.
- **Sharp edges.** The mesh puts a vertex on every sharp edge and corner, so a
  box comes out with its corners, at any cell size.

A blend also bridges bodies that stop short of each other, if its radius spans
the gap: the knob example's ball hangs 3 mm clear of its base.

## What it costs

- **No faces or edges to pick.** Edge fillets, drafts, face offsets and threads
  are refused on a field body, with a message. Do them before the body becomes
  a field. The viewport still shows faces and edges, found from creases in the
  mesh, so a flat face can still be picked to open a Shell.
- **Mesh out, not STEP.** STL, 3MF and OBJ export; STEP is refused.
- **Cell size limits detail.** A wall or gap thinner than a cell can be lost.
  Set `cell` on a Field feature if the default is too coarse.
- **Rebuild time.** A field body is re-meshed when it changes: a fraction of a
  second for the bracket and the enclosure, a few seconds for the knob, whose
  whole surface is blend. Blends are the slow part.

## Known limits

- A blend needs room for its ball. Beside a seam, a wall or a gap thinner than
  twice the radius is removed or filled where the ball should have gone, with a
  step at the end of it. Keep the radius under half the thinnest wall it
  passes. A [scene](scenes.md) names the blend and the place when it exports.
- Where a sharp edge of one body runs out into a blended seam on something
  round (a ball cut from a block's edge), the fillet can end there in a small
  step, up to a quarter of the radius high.
- An all-edge Fillet rounds an extrusion's rims, seams between bodies, and
  corners between a profile's straight lines. A corner where a profile's line
  meets an arc stays sharp: fillet it in the sketch.
- A Shell follows the body's distance, which reads short near sharp joins inside
  the body, so walls there come out thicker, never thinner.
- A body with a step no field can express (an edge fillet, a thread, a loft,
  a STEP import) is converted from its mesh instead of from its recipe: exact to
  the mesh's 0.02 mm, with that mesh's facets.
- Where a shallow sharp rim passes through a cell, the mesher can leave a few
  edges shared by four triangles (the knob's bore has four at export size).
  Slicers repair these; `tools/stl/check_stl.py` reports them. Exported
  through a [scene](scenes.md), they come out manifold.

## Field bodies and B-rep bodies in one print

A field body cut by a B-rep tool in the timeline becomes the field's own
cut, meshed at the field's cell size. When a hole has to be exact, put the
parts together in a **scene** instead: there, sharp B-rep cuts are applied
to the meshed field as exact mesh booleans. See [scenes.md](scenes.md).

## How it works

Everything is in `crates/fission-field`, pure Rust:

- `profile.rs`: exact signed distance to a profile of lines, arcs and circles.
- `field.rs`: the tree of solids and operations, as one distance function.
- `mesh.rs`: dual contouring. One vertex per grid cell the surface crosses, put
  where the surface's tangent planes meet, so edges stay sharp. Empty space is
  skipped in blocks, and cells are sampled on every core.
- `sampled.rs`: distance to a triangle mesh, for bodies with no recipe.
- `mend.rs`: what is wrong with a mesh from a file, and putting it right.
- `sculpt.rs`: distance to that mesh and which side of it a point is on: a tree
  over its triangles, winding number for the side, a grid of distances near the
  surface. See [meshes.md](meshes.md).
- `fields.rs`: `Fields`, a `Kernel` of field bodies alone.
- `hybrid.rs`: `Hybrid<K>`, any `Kernel` with field bodies beside its own. The
  app runs `Hybrid<Occt>`.
- `meshbool.rs` and `scene.rs`: exact booleans on closed meshes, and a
  scene's tree of fields and B-rep bodies meshed as one watertight body.

A B-rep body carries its field recipe for as long as every step that built it
has one (extrudes, revolves, booleans, moves), so converting it is exact, not
a resampling.
