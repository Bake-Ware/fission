# Meshes from elsewhere: a sculpt as a body, and as a case

Fission reads **STL** (binary and text), **3MF** and **OBJ**. A sculpt or a scan
becomes a body like any other: blend into it, cut it, shell it, measure from it,
or make a printable case of it.

```sh
fission-app mesh report head.stl                               # is it any good?
fission-app mesh add case.fission head.stl --height 160 --license CC0
fission-app parts place case.fission <part>
fission-app mesh fit case.fission --apply                      # large enough for the part?
fission-app enclosure case.fission --skin Mesh1 --export case.3mf
```

![A carved head, whole and as a case, cut open](img/mesh.png)

*[carved-head.fission](examples/carved-head.fission), a head made of fields and
exported as an STL to stand in for somebody's sculpt.*

## Its surface stays its own

A mesh isn't turned into something else to be worked on. Where nothing changes
its surface, the result has **the file's own triangles**, cut exactly where a
hole or a split goes through. Only the inside of the wall, and what is added, is
new. A blended seam or a `Grow` does change the surface; then that body is meshed
again from its field.

Every export, and every case, says which of the two happened and how far the
outside moved:

```text
the sculpt's outside was kept, with the file's own triangles, nowhere off by a thousandth of a mm
the sculpt's outside was kept but for 12% of it, which was meshed again, at most 0.081 mm off
```

That is measured from the finished mesh to the original, not worked out from the
settings. Edges shorter than 0.0002 mm, which cutting leaves behind, are closed
up, because an STL can't hold them.

## Looking it over

`mesh report` says the size, the triangles and the pieces, and what is wrong:

| Fault | What is done about it |
|---|---|
| A hole | Closed with a patch. One small beside the piece it is in is no trouble. |
| Faces turned the wrong way | Turned back, by what is next to them and by which side is the inside. |
| Shells that cross, or lie inside each other | Joined into one solid. |
| Shells that touch | No fault to look for: they go no further than 0.01 mm through each other, which rounding or a gap closed to nothing does. Joined too, and the report says by how much. |
| Loose scraps that don't close | Left out, and counted. |
| Edges shared by three or more faces | A new skin is meshed round the whole of it. The report says how far that is off. |
| Too open to tell inside from outside | **Refused**, with the places. `mesh add --anyway` takes it as it is. |

What is inside is told by **winding number**: how much of the view from a point
the surface fills. It bridges a gap sensibly where counting crossings would
answer at random. A mesh is too open when a patch would be nearly half of a
piece's surface, or when the rim of a larger hole doesn't lie flat: any patch
would then be a guess at the shape. The exit code is 3, and `--json` gives all of
it to a script.

A file that is cut off, isn't what its name says, or is made to unpack to
something enormous gets a plain message. The limits are 1 GB and 20 million
triangles.

## In a design

`mesh add` makes an ordinary feature, `Mesh1`, with a knob for its size. STL and
OBJ don't say what their numbers are; they are taken as millimetres unless
`--unit` says otherwise, and the size is printed so a mistake shows. The mesh
stands on the ground plane, `--turn` turns it first, and `--no-bed` keeps the
file's own place.

The design holds the file's path, its SHA-256, and what `--name`, `--source`,
`--author` and `--license` say. It doesn't hold the triangles. A copy of the
file goes into `~/.local/share/fission/meshes`, under its hash, so:

- The file moved or was deleted: the design still opens, from the copy, and says so.
- The file changed: the design uses the one it was made with, and says so.
- Neither is there (another machine): the feature fails with the file's name and
  hash. `fission-app mesh find design.fission new/place.stl` points it at the file,
  and at a new version if that is what you want.

In a [scene](scenes.md) the mesh is a `Body`, so everything there works on it:

```ron
root: Cut(
    from: Union(blend: 6.0, nodes: [Body("Mesh1"), Field(shape: Cylinder(a: (0, 0, 0), b: (0, 0, 8), radius: 40))]),
    tools: [Grow(node: Body("Part1"), by: 0.5)],
)
```

Distances from it are kept on a grid near its surface as they are needed, and
worked out exactly elsewhere.

## Hollowing it

```sh
fission-app mesh hollow case.fission --wall 2.4
```

The inside is what is more than a wall away from the surface, so the wall is as
thick everywhere as the shape allows. The report measures it and says where fine
detail (a lip, a fold, the rim of an ear) is itself thinner than can be printed,
and where the inside comes apart into pockets that nothing can get in or out of.

## Will the parts fit?

`mesh fit` takes the parts [placed in the design](parts.md) and asks whether each
is at least the wall and the clearance inside the surface. If one isn't, it says
by how much, and gives the smallest scale at which they all are: as they lie,
moved, and turned. Parts keep their places relative to each other. `--apply` does
the best of those: it sets the size knob and moves the parts.

That is room for the bare parts. Standoffs, screw posts and plugs want some more;
a tenth larger is a fair start. `enclosure` checks the lot.

## A case of it

`enclosure --skin Mesh1` is [the same call](enclosures.md#a-sculpt-as-the-outside)
as for any other case. What it does differently for a sculpt is described there.

## What it costs

On a desktop with 12 threads, for two scanned statues:

| | 1,000,002 triangles, crossing shells | 2,087,412 triangles, clean |
|---|---|---|
| `mesh report` | 9 s, 1.1 GB | 9 s, 0.9 GB |
| `mesh add` | 9 s, 1.1 GB | 9 s, 0.9 GB |
| `mesh hollow`, measured | 35 s, 2.5 GB | 55 s, 3.9 GB |
| `mesh fit` of a Raspberry Pi 5 | 11 s, 1.1 GB | |
| `enclosure` round it, checked and exported | 125 s, 3.8 GB | |

The memory is the most that all its processes held at once.

## Not yet

- **Brushing over the surface**: smoothing a scan, or working a bracket into a
  cheek by hand. That goes with the sculpting brush.
- **Splitting along a seam**, such as a jaw or a hairline. The split is a plane.
  It can lean.
- Colours and textures are not read. A 3MF's build items and components are; its
  slicer settings aren't.
- A mesh has no faces or edges to pick, and can't go out as STEP.
