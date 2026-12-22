# Pictures of a design

Fission draws a design without a window, so an agent can build a model and
send pictures of it. Three commands share one set of options:

| Command | Makes |
|---|---|
| `fission-app review <design> --out <folder>` | A set of pictures (four views, a section, an X-ray) and one contact sheet of them |
| `fission-app render <design> <out.png>` | One picture |
| `fission-app animate <design> --out <out.gif>` | A joint moving, or a section going through the model |

`fission-app render --help` lists every option. The pictures here come from
[`docs/examples/pocket-sensor.fission`](examples/pocket-sensor.fission) with
the commands shown. A GPU is needed; no display is.

## The usual set

```sh
fission-app review docs/examples/pocket-sensor.fission --out out/review
```

![Contact sheet: home, front, right, top, a section and an X-ray, with a key](img/render-sheet.png)

The folder gets `home.png`, `front.png`, `right.png`, `top.png`,
`section.png`, `xray.png` and `sheet.png`. `--views home,back,bottom` picks
other views. `--section` picks the cut; left out, it goes through the middle
along whichever axis cuts the most bodies.

## Sections

```sh
fission-app render docs/examples/pocket-sensor.fission out/cut.png --section x:-4 --uncut Board --legend --no-grid
```

![The case cut open at x = -4 with the board left whole](img/render-section.png)

| `--section` | Cuts |
|---|---|
| `x`, `y`, `z` (or `yz`, `xz`, `xy`) | Through the middle of the model, across that axis |
| `z:12`, `z:25%` | At 12 mm; a quarter of the way up the model |
| `-y`, `+y`, `-y:3` | The same, saying which side goes |
| `0,0,10:1,0,1` | Freeform: through the point 0,0,10, across the direction 1,0,1 |
| `auto` | Through the middle, along the axis that cuts the most bodies |

- Without a sign, the side **facing the camera** is cut away, so the cut face
  shows. A freeform plane cuts away the side its direction points to.
  `--flip` swaps either.
- `--uncut Board,Battery` leaves bodies whole. `--hide Lid` leaves them out.
  Names are body names, or the names of the features that made them.
- Cut faces are filled in with the body's color and a hatch. Each body has
  its own slant, and bodies that share a color get their own shade of it.
  `--legend` draws a key; a swatch in two halves is body color, then
  cut-face color.
- Where two bodies overlap, the smaller cut face is drawn on top.

## Wireframe and X-ray

```sh
fission-app render docs/examples/pocket-sensor.fission out/wire.png --mode wireframe
fission-app render docs/examples/pocket-sensor.fission out/xray.png --mode xray
```

**Wireframe** draws each body's edges in its color, and the outline of curved
surfaces. Edges with something in front of them are faint. `--mesh` draws
the triangles instead (in any mode).

**X-ray** draws see-through bodies with all their edges. Bodies inside bodies
come out right whatever their order. It is easier to read with `--dark` when
many bodies overlap. Both modes take a section, whose cut faces stay solid.

## Animations

```sh
fission-app animate docs/examples/pocket-sensor.fission --sweep x --pingpong --out sweep.gif
fission-app animate docs/examples/pocket-sensor.fission --joint Hinge --mode xray --pingpong --out hinge.gif
fission-app animate docs/examples/pocket-sensor.fission --section x:-4 --uncut Board --out cut-hinge.gif
```

![A section going through the case](img/render-sweep.gif)
![The lid opening, in X-ray](img/render-hinge-xray.gif)

- `--sweep PLANE` moves a section through the model: `x`, `-y`, `auto`, or a
  freeform plane. It starts just before the first body and stops just short
  of the last bit. `--from` and `--to` are mm along the axis, the same
  numbers `--section` takes. For a freeform plane they are distances along
  its direction from the origin.
- Without `--sweep`, a joint moves through its limits (`--joint` names it
  when there are several). A fixed `--section` stays put while the bodies
  move through it.
- `--frames` is 30 for a joint and 40 for a section, `--fps` is 15, and
  `--pingpong` goes there and back.
- The ending of `--out` picks the format: `.gif`, `.mp4`, `.webm` (these need
  `ffmpeg`), or a folder for a PNG per frame.
- GIFs are made for sending in a chat: 720x480 on one flat color, with a
  palette made for the whole film. The two above are under 1 MB. The size
  is printed, with a warning past 8 MB.

## Materials

A body can have a material next to its color. It changes pictures only,
never geometry, and files without one load as before.

```ron
(name: "Lid", kind: Extrude(...), color: Some((0.24, 0.27, 0.32)), material: Some(Printed(layer: 0.2))),
```

![Printed, clear, brushed metal, rubber, circuit board and image on one bracket](img/render-materials.png)

| In the design | On the command line | Looks like |
|---|---|---|
| `Printed(layer: 0.2, up: (0, 0, 1))` | `printed:0.2` | Printed plastic with layer lines across `up`, and strands on top faces |
| `Clear(opacity: 0.25)` | `clear:0.25` | Clear plastic; what's inside shows |
| `Metal()` | `metal` | Smooth metal |
| `Metal(brushed: true)` | `brushed` | Brushed metal |
| `Rubber` | `rubber` | Matt, slightly grainy |
| `Circuit` | `circuit` | A circuit board: traces and pads on its faces, bare glass fibre at its edge |
| `Image(path: "label.png", size: (40, 20))` | `image:label.png:40x20` | A PNG or JPEG, one copy covering 40 x 20 mm, repeated from the body's lowest corner |

Values left out take the ones shown (an image covers 20 x 20 mm). The body's
`color` tints the material; without one, the material's own color shows. An
image's path is relative to the design file. A `scene` takes `color` and
`material` too.

`--material` tries a look without touching the file, for one body or for all:

```sh
fission-app render docs/examples/claybox-gauntlet.fission out/g.png --material printed
fission-app render docs/examples/pocket-sensor.fission out/c.png --material Shell=clear,Lid=clear:0.1
```

A [library part](parts.md) shows the colors in its own file. A `color` on its
feature, or a material with a color of its own (all but `Printed`), replaces
them. `--material` for all bodies leaves library parts as they are, because a
board isn't printed plastic: name one to change it.

Layer lines too fine for the picture are drawn coarser rather than left out.
Zoom in (`--zoom`, `--box`) to see them at their true height.

## Knobs

`--set KNOB=VALUE` turns a [knob](scenes.md#knobs) for that one picture, set of
pictures or animation. The file stays as it is.

```sh
fission-app review docs/examples/claybox-deck.fission --set wrist=70 --out out/wide
```

## For agents: `--json`

All three commands print one JSON object instead of text:

```json
{
  "design": "Pocket sensor",
  "pictures": [{
    "shows": "12 bodies, section x at -4 mm",
    "file": {"path": "out/cut.png", "bytes": 255168, "size": [1280, 800]},
    "mode": "shaded",
    "camera": {"azimuth": -60.0, "elevation": 30.0, "target": [...], "distance": 107.777, "fov": 30.0},
    "section": {"normal": [1.0, 0.0, 0.0], "offset": -4.0, "cut_away": [1.0, 0.0, 0.0], "cuts": ["Shell", "Lid", ...]}
  }],
  "bounds": {"min": [-32.0, -22.0, 0.0], "max": [32.0, 27.092, 19.8]},
  "bodies": [{"name": "Shell", "color": "#ed8026", "cut_color": "#ed8026", "material": "printed"}, ...],
  "failed": false
}
```

`bodies` is the key to the colors, so a caption needn't guess. `cuts` says
which bodies the section really went through. A library part also has
`library_part`: how far its geometry can be trusted. Exit codes are those of
`export`: 0 fine, 1 couldn't, 3 written but some features failed (listed on
stderr).

## Good to know

- A design with several uncolored bodies gets a color for each, so they can
  be told apart. One uncolored body stays gray.
- Pictures are drawn at twice their size and averaged down.
- The code is in `crates/fission-app/src/render/`: a `Shot` says what a
  picture shows, a `Stage` takes frames of a model in it. The editor's
  viewport uses the same renderer and shows materials, but not image ones
  yet.
