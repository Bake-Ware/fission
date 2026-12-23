<p align="center">
  <img src="docs/img/banner.svg" alt="Fission: parametric CAD, reimagined for the agentic age" width="100%">
</p>

<p align="center">
  <img src="docs/img/icon.png" alt="Fission icon" width="96">
</p>

<p align="center">
  <img alt="Rust" src="https://img.shields.io/badge/100%25-Rust-f74c00?style=for-the-badge&logo=rust&logoColor=white">
  <img alt="Kernel" src="https://img.shields.io/badge/kernel-OpenCascade%207.8-1d6cff?style=for-the-badge">
  <img alt="GPU" src="https://img.shields.io/badge/render-wgpu-7c8cff?style=for-the-badge">
  <img alt="Tests" src="https://img.shields.io/badge/tests-398%20passing-2ea043?style=for-the-badge">
  <img alt="f3d" src="https://img.shields.io/badge/opens-.f3d%20timelines-ff5ecd?style=for-the-badge">
</p>

<p align="center">
  <b>Fission</b> is a clean-room reimplementation of the Fusion 360 workflow, written from scratch in Rust.<br>
  Same muscle memory: toolbar tabs, browser tree, a timeline with a history marker, live-preview dialogs.<br>
  New idea: <b>every part of it is built to be driven by an AI agent as easily as by a human.</b>
</p>

<p align="center">
  <img src="docs/img/hero.png" alt="A camera housing imported from a Fusion .f3d, rebuilt feature by feature from its timeline" width="92%">
  <br><sub><i>A real Fusion design (.f3d) opened in Fission. All 147 timeline features were read, and 133 of them replay as native parametric features.</i></sub>
</p>

---

## ⚡ Why Fission

Desktop CAD was designed for a person with a mouse. Agents now write code, run tests and ship software, but they still can't use a CAD program in any real way. The model is locked inside a GUI, in a binary file, behind a cloud login. Fission is built the other way around:

| | Traditional CAD | **Fission** |
|---|---|---|
| **Design file** | Opaque binary blob | **Readable [RON](https://github.com/ron-rs/ron) text**: a list of features and parameters that an agent can diff, write and review in a PR |
| **Automation** | A scripting API bolted onto the GUI | **Headless CLI**: `fission-app export design.f3d out.stl` replays the whole timeline without a window, and `fission-app review design.fission --out pics/` takes a set of pictures of it, a section and an X-ray included |
| **UI state** | Click to get there | **Scriptable states**: `FISSION_DEMO="edit:3,preview"` boots the app into any dialog for screenshot tests |
| **Motion checks** | Drag it in the GUI and look | **`fission-app interfere`** sweeps a joint and gives the exact overlap in mm³ at every step (exit 3 on a collision). **`fission-app animate`** renders the sweep to a GIF or MP4 without a window |
| **Kernel crashes** | Take the app down | **Crash-isolated worker**: the geometry kernel runs in its own process. If it dies, Fission bisects the timeline and marks the one bad feature red |
| **Your data** | Cloud account, subscription | **Local files**. Opens your Fusion `.f3d` designs and exports STL / 3MF / OBJ / STEP |
| **Geometry kernel** | Fixed | **Swappable**. The app only calls a `Kernel` trait. OpenCascade today, pure-Rust (Truck) later |

> **Built with agents, for agents.** Fission was developed largely by an AI coding agent. The agent wrote the code, decoded the `.f3d` file format from sample files, tested the app by driving its real UI over remote HID input, sliced the exported STLs in a slicer, and checked volumes against Fusion's own saved bodies. Every design decision above came out of what that loop needed.

---

## 🌗 Light or dark

<table>
<tr>
<td width="50%"><img src="docs/img/hero.png" alt="Light mode"></td>
<td width="50%"><img src="docs/img/dark-hero.png" alt="Dark mode"></td>
</tr>
<tr>
<td><img src="docs/img/dark-sketch.png" alt="Dark mode sketch"></td>
<td><img src="docs/img/dark-fillet.png" alt="Dark mode fillet dialog"></td>
</tr>
</table>

Switch with **View ▸ Dark Mode**. The choice is saved in `~/.config/fission/theme`. Without a saved choice, Fission follows the system theme when the platform reports one. `FISSION_THEME=dark` or `light` overrides both for one run, which is handy for screenshots.

## 🖼️ Tour

<table>
<tr>
<td width="50%"><img src="docs/img/showcase.png" alt="Threads, a coil, sphere, torus and split body"><br><b>Real geometry, not toys.</b> Modeled ISO threads, coils, spheres, tori, split bodies, offset and deleted faces, and a sketch drawn with 3-point rectangles, arcs and Mirror.</td>
<td width="50%"><img src="docs/img/fillet.png" alt="Fillet dialog with live preview"><br><b>Live-preview dialogs.</b> Edit any timeline feature and watch the model rebuild as you type. A typical rebuild takes about 50 ms.</td>
</tr>
<tr>
<td><img src="docs/img/sketch.png" alt="Sketch mode with constraints"><br><b>Constraint sketching.</b> A Levenberg–Marquardt solver, snapping, dimensions, and trim / extend / offset / fillet / project / mirror. Closed regions become profiles automatically.</td>
<td><img src="docs/img/section.png" alt="Section analysis with hatched caps"><br><b>Section analysis.</b> Cut the view on any plane. Cut solids get hatched caps, and picking ignores the part that's cut away.</td>
</tr>
<tr>
<td><img src="docs/img/menu.png" alt="CREATE dropdown"><br><b>Familiar layout.</b> SOLID / SKETCH tabs and CREATE · MODIFY · CONSTRUCT · INSPECT · EXPORT panels, with Fusion's hotkeys (<code>E</code>, <code>Q</code>, <code>F</code>, <code>H</code>, <code>L</code>, <code>R</code>, <code>C</code>, <code>D</code>, <code>T</code>, <code>O</code>, <code>P</code>…).</td>
<td><img src="docs/img/clouds.png" alt="Another imported .f3d design"><br><b>Your Fusion library, freed.</b> <code>.f3d</code> files open with their sketches, extrudes, fillets, combines, splits and user parameters, as editable features.</td>
</tr>
<tr>
<td colspan="2" align="center"><img src="docs/img/slicer.png" alt="Fission's STL export sliced in OrcaSlicer" width="70%"><br><b>Straight to the printer.</b> The camera housing exported from Fission with the CLI, sliced in OrcaSlicer for a Bambu X1C: 228 layers, 29 g of PLA, about 1 h 11 min. Exported meshes are watertight, threads included.</td>
</tr>
</table>

---

## 🚀 Quick start

```sh
git clone <this repo> fission && cd fission
cargo run --release -p fission-app                    # reopens your last design (the first time: the sample "Bracket")
cargo run --release -p fission-app -- part.fission    # open a saved design
cargo run --release -p fission-app -- design.f3d      # open a Fusion design
```

> The first build compiles a bundled OpenCascade 7.8.1, which takes about 30 minutes. Builds after that take seconds. Always use `--release`, or OCCT gets compiled a second time for debug. You need CMake and a C++ toolchain.

### 🤖 Headless, for agents and CI

```sh
fission-app export --sample           out/bracket.stl
fission-app export part.fission       out/part.step
fission-app export design.f3d         out/design.3mf    # replays the .f3d timeline, no window
```

Exit codes are `0` for OK, `1` for failure, and `3` when the file exported but some features had errors. The errors are listed on stderr, so an agent can tell which feature broke. Warnings (a Join that touched nothing and so made a new body) are listed there too, as `fission: warning: …`, without changing the exit code.

A still image comes out the same way, with no window, through the renderer the viewport uses:

```sh
fission-app render part.fission out/part.png --size 1600x1000                 # home view, whole model framed
fission-app render part.fission out/front.png --view front --dark --no-grid
fission-app render part.fission out/detail.png --azimuth -35 --elevation 20 --zoom 1.5
fission-app render part.fission out/corner.png --box 0,0,40,30,30,60          # frame just this box (mm)
```

- `--view` takes `home`, `front`, `back`, `top`, `bottom`, `left`, `right`. `--azimuth` and `--elevation` replace its angles: azimuth is degrees round +Z from +X to where the eye sits (front is -90, right is 0, home is -60), elevation is degrees above the XY plane.
- The camera frames every body. `--box x0,y0,z0,x1,y1,z1` frames that box instead, `--zoom 2` moves in to twice the size, `--target x,y,z` looks at a point, and `--distance` (mm) and `--fov` (degrees) set the eye directly.
- Bodies keep their appearance colours, however many there are. Exit codes and the error and warning lists are the same as `export`.

The same options cut a model open, see through it and give it materials, in stills and in animations:

<table>
<tr>
<td width="50%"><img src="docs/img/render-section.png" alt="A case cut open with its board left whole and a key of colours"></td>
<td width="50%"><img src="docs/img/render-sweep.gif" alt="A section plane going through the case and back"></td>
</tr>
</table>

```sh
fission-app review  part.fission --out out/review                             # views, a section, an X-ray, a contact sheet
fission-app render  part.fission out/cut.png --section x --uncut Board --legend
fission-app render  part.fission out/xray.png --mode xray                     # or wireframe
fission-app render  part.fission out/look.png --material Shell=printed,Lid=clear
fission-app animate part.fission --sweep x --pingpong --out sweep.gif         # the section goes through the model
```

- `--section` takes an axis (`x`, `y:12`, `z:25%`) or a freeform plane (`PX,PY,PZ:NX,NY,NZ`). Cut faces are filled in, each body in its colour with its own hatch.
- A `material` next to a feature's `color` in the design file (printed plastic, clear plastic, metal, rubber, circuit board, or an image) shows in every picture.
- `--json` reports the files, the camera, and which body has which colour.

Everything they do, with pictures: [docs/rendering.md](docs/rendering.md).

Joints can be swept without a window, too:

```sh
fission-app interfere case.fission --joint Hinge --from -180 --to 12 --steps 33   # exit 3 on a collision
fission-app interfere case.fission --json                                         # machine-readable
fission-app animate   case.fission --joint Hinge --frames 30 --pingpong --out hinge.gif
fission-app animate   case.fission --view front --size 1280x720 --dark --out frames/  # PNG sequence
```

See [Joints, motion and animation](#-joints-motion-and-animation) for what they print.

A design file is plain text that an agent can write directly:

```ron
(
    name: "Bracket",
    features: [
        (name: "Extrude1", suppressed: false, target: None, kind: Extrude(
            sketch: Rect(plane: XY, offset: 0.0, center: (0.0, 0.0), size: (60.0, 40.0)),
            distance: 12.0, symmetric: false, operation: NewBody)),
        (name: "Fillet1", suppressed: false, target: None, kind: Fillet(radius: 2.0, edges: [])),
    ],
    marker: 2,
)
```

Screenshot any UI state without touching the mouse:

```sh
tools/snap.sh out/fillet.png "edit:3,preview"          # open a feature dialog with its preview
tools/snap.sh out/menu.png   "menu:create"             # open a dropdown
tools/snap.sh out/sec.png    "cmd:section analysis" design.f3d
tools/snap.sh out/hinge.png  "joint:Hinge=-100"       case.fission   # a joint previewed at a value
```

The step grammar is documented on `FissionApp::run_demo`.

---

## 🦾 Joints, motion and animation

<p align="center">
  <img src="docs/img/hinge.gif" width="800" alt="A two-part handheld case folding on its barrel hinge from the +10° droop stop to closed and back, rendered headless by fission-app animate">
</p>
<p align="center"><sub>A handheld case's keyboard flap on a revolute joint, -180° to +10°. Rendered by <code>fission-app animate</code> in about 8 s, with no window.</sub></p>

**ASSEMBLE ▸ Joint** (`J`) lets the selected bodies hinge about an axis (an origin axis, a sketch line or a construction axis) or slide along it, between a minimum and a maximum. Each joint gets a slider in the browser:

- **Scrub.** Dragging the slider swings the bodies live. Their display meshes move rigidly, with no rebuild, so it stays smooth on big designs, and the camera stays put. Releasing keeps the value, as one undoable step.
- **Play.** Swings the joint back and forth between its limits.
- **Parametric.** When the value is tied to a user parameter, scrubbing changes the parameter, so the design stays parametric.

### 🎬 Animation, headless

`fission-app animate` renders a joint sweep through the same wgpu renderer the viewport uses, but offscreen. It makes no window and takes no screenshots, so it runs in CI or over SSH on any machine with a GPU:

```sh
fission-app animate case.fission --joint Hinge --from 10 --to -180 --frames 30 --pingpong --out hinge.gif
fission-app animate case.fission --view front --size 1280x720 --fps 24 --out hinge.mp4
fission-app animate case.fission --dark --out frames/          # a PNG per frame
```

- One camera frames the bodies over the **whole** sweep, so the zoom never jumps between frames.
- Views: `home`, `front`, `back`, `top`, `bottom`, `left`, `right`. Add `--dark` for the dark theme.
- `--pingpong` adds the return leg. GIF (720x480 unless you say otherwise, with a per-file palette) and MP4 are encoded with `ffmpeg`. Give a directory instead to get the raw frames.
- A joint can move with a fixed `--section`, in `--mode xray`, or both. `--sweep x` moves the section instead of a joint. See [docs/rendering.md](docs/rendering.md).

### 💥 Interference

**INSPECT ▸ Interference** sweeps every joint through its limits and reports the first collision. The same check runs headless, so an agent can tune a hinge stop and know right away whether the lid still closes:

```console
$ fission-app interfere case.fission --joint Hinge --from 8 --to 12 --steps 5
Hinge (revolute, limits -180 to 10 deg, built at 0): 5 steps from 8 to 12
      8.000 deg  clear       0.00 mm3
      9.000 deg  clear       0.00 mm3
     10.000 deg  clear       0.00 mm3
     11.000 deg  HIT       245.26 mm3  Keyboard flap x Body shell 245.26
     12.000 deg  HIT       512.64 mm3  Keyboard flap x Body shell 512.64
clear from 8 to 10 deg
```

It regenerates once, then moves the joint's bodies rigidly and intersects them with every other body in the kernel (with a bounding-box prefilter). The result is exact B-rep volumes, not mesh estimates, and a 25-step sweep of a 150-feature design takes about 6 s. Add `--json` for machine-readable output. The exit code is `3` when anything collides.

A joint in the design file:

```ron
(name: "Hinge", suppressed: false, target: None, kind: Joint(
    bodies: [51, 101], motion: Revolute,
    axis: Line(feature: 156, origin: (0.0, -33.0, 18.9), dir: (1.0, 0.0, 0.0)),
    value: 0.0, min: -180.0, max: 10.0)),
```

---

## 🫧 Field bodies (experimental)

Blends between curved bodies are where a B-rep kernel fails. A **field body** keeps the solid as a signed distance function instead of faces, so joins, cuts, blends, shells and all-edge fillets can't fail. It is built from the same sketch profiles as everything else, with their exact distance, so a 10 mm bore stays 10 mm.

- **MODIFY ▸ Blend** is a Combine with the seam rounded to a radius: a true fillet between flat faces at any angle, and a bridge between bodies that stop short of each other.
- **MODIFY ▸ Convert to Field** turns a body into a field body as it is. Features applied afterwards (extrude cuts, holes, combines, shell, fillet with no edges picked, moves, patterns) stay exact.
- The price: no faces or edges to pick, and STL / 3MF / OBJ out, not STEP.

```ron
(name: "Blend1", kind: Blend(target: 0, tools: [1], operation: Join, radius: 6.0)),
```

```sh
fission-app docs/examples/field-bracket.fission
fission-app export docs/examples/field-enclosure.fission out/enclosure.stl
```

What is exact, what it costs and how it works: [docs/field-bodies.md](docs/field-bodies.md).

**Scenes** put field shapes and B-rep bodies in one boolean tree that exports as one watertight mesh for printing. The organic skin is meshed first, then sharp B-rep cuts (screw bores, slots, pockets) are applied as exact mesh booleans, so holes stay true to 0.01 mm whatever the skin's mesh size:

```ron
scene: Some((cell: 0.5, root: Cut(
    from: Union(blend: 5.0, nodes: [Field(shape: Capsule(a: (0, -5, 0), b: (0, 115, 0), radius: 32, end_radius: 27)), Body("Pad")]),
    tools: [Body("Bores")],
))),
```

```sh
fission-app export docs/examples/claybox-gauntlet.fission out/gauntlet.3mf
```

Scene values take expressions over the design's parameters, and any parameter can be a **knob**: a name, a range and a step, turned with a slider in the app (the scene follows the drag) or from the command line. Shapes can **follow a body**: grow a board by a clearance and cut with it, and the pocket stays right when the board moves.

```sh
fission-app knobs docs/examples/claybox-deck.fission            # wrist width, shell, deck height...
fission-app export docs/examples/claybox-deck.fission out/deck.3mf --set wrist=70 --set deck=12
```

How the tree works and what each seam is done as: [docs/scenes.md](docs/scenes.md).

---

## 🔩 Real parts to design around

A housing needs the actual board in the model. `fission-app parts` keeps a library of real modules, saved from STEP files found anywhere: fetch one once and it is there for every design.

```sh
fission-app parts search xiao                    # the library, makers' files, KiCad and Adafruit in one go
fission-app parts get maker:xiao-esp32s3
fission-app parts add ~/Downloads/switch.step --name "Cherry MX switch" --alias "mx switch"
fission-app parts place tray.fission xiao-esp32s3 --at 0,0,2 --pocket 0.3   # with 0.3 mm to spare
```

- **Never printed.** Parts show in the viewport, renders, measurements and interference checks, and stay out of every export unless you pass `--include-parts`.
- **Honest about trust.** Only files from the maker, or parts checked with calipers, count as verified. Anything else warns when it is placed or exported, and stated sizes are compared with the geometry.
- **Reproducible.** A design names a part by id and file hash. On a machine without it, the design still opens and the error gives the exact command that fetches it.
- **Not in this repo.** Part files keep their own licences and live in `~/.local/share/fission/parts`.

Sources, trust, pockets and the manifest: [docs/parts.md](docs/parts.md).

---

## 📦 A case in one call

With the parts placed, one call makes the case: a base and a lid with room for each part, standoffs under the boards' own mounting holes, openings for the ports the library names, a locating lip, and screws into captive nuts (or snap hooks).

```sh
fission-app parts place clock.fission my-board --at 0,0,6       # starts the design
fission-app parts place clock.fission my-battery --at 38,-10,0
fission-app enclosure clock.fission --style hug --export clock.3mf
```

<p align="center"><img src="docs/img/enclosure.png" alt="A hugging case round three things that don't line up, and a section through it" width="92%"></p>

- **Checked before it is printed.** Every piece closed, walls and clearances measured on the meshes themselves, and every part able to go straight in. If something doesn't fit, it says what, where and by how much, and exits with 3.
- **Never guesses.** Where the library doesn't name a part's ports or holes, the wall stays closed and the report says what is missing.
- **Still a design.** The case is ordinary scene nodes with knobs for the wall, the clearance, the split and the corners. Move a part and it follows.
- **Any outside.** `--skin` takes a shape of your own in place of the box, and the split can lean.

How it works, the options, and the steps on their own: [docs/enclosures.md](docs/enclosures.md).

---

## 🗿 Remix an STL

A sculpt or a scan becomes a body to work on, and the outside of a case:

```sh
fission-app mesh report head.stl                                 # size, holes, crossing shells, can it be trusted?
fission-app mesh add case.fission head.stl --height 160 --license CC0
fission-app parts place case.fission <part>
fission-app mesh fit case.fission --apply                        # as large as the part needs
fission-app enclosure case.fission --skin Mesh1 --up 0,0,-1 --export case.3mf
```

<p align="center"><img src="docs/img/mesh.png" alt="A carved head, whole and as a case, cut open" width="92%"></p>

- **The detail stays.** The outside is the file's own triangles, not a new skin over them. Every export says how far it moved.
- **Broken files work.** Holes are closed, flipped faces turned and crossing shells joined; inside is told by winding number. A mesh too open to trust is refused, and it says where.
- **Everything else applies.** Blend into it, hollow it, cut it, keep parts clear of it, with knobs.
- **Sculpted ports.** A socket deep behind the surface gets a funnel, so a real plug reaches.

STL, 3MF and OBJ, what is mended and what it costs: [docs/meshes.md](docs/meshes.md).

---

## 🔬 Opening Fusion `.f3d` files

Fission reads `.f3d` archives on two levels:

1. **Exact B-rep.** The `Breps.BlobParts/*.smb` blobs are ShapeManager binary B-reps, a typed tag stream related to ACIS SAB. `fission-f3d` decodes the full topology (body → lump → shell → face → loop → coedge → edge → vertex) and the geometry: analytic surfaces, NURBS `intcurve`s, and extruded spline surfaces. The OCCT shim then builds faces with shared edges, sews them and heals them into solids.
2. **The parametric timeline.** `Design1/MetaStream.dat` and `BulkStream.dat` hold the feature graph. Fission decodes its sketches (points, lines, arcs, circles, constraints), extrudes (new body / join / cut / intersect), revolves, fillets and chamfers (resolved to edges by geometry), combines, split bodies, construction planes and user parameters. It then **replays them as native Fission features**, so the result is editable and not a dead mesh.

Each replay is checked against the B-rep Fusion saved in the same file (`cargo run --release -p fission-occt --example f3d_check -- file.f3d`):

| Design | Features | Replayed | Fission volume | Fusion volume |
|---|---:|---:|---:|---:|
| Camera housing | 147 | 133 | 25,416 mm³ | 24,981 mm³ |

Features that can't be replayed yet are skipped and marked red in the timeline, with the reason. The model still builds from everything else.

---

## 🧱 Architecture

```mermaid
flowchart LR
    UI["fission-app<br/>egui + wgpu UI"] -->|edits| M["fission-model<br/>timeline · regen · undo · .fission I/O"]
    M --> S["fission-sketch<br/>constraints · LM solver · regions"]
    M -->|Kernel trait| W(["kernel worker process<br/>crash-isolated"])
    W --> H["fission-field<br/>field bodies · mesher"]
    H --> O["fission-occt<br/>OpenCascade + C++ shim"]
    F["fission-f3d<br/>.f3d zip · B-rep · timeline"] --> M
    F --> O
    CLI["fission-app export<br/>headless"] --> M
    P["fission-parts<br/>library · search · sources"] --> M
```

| Crate | What it does |
|---|---|
| `fission-kernel` | The `Kernel` trait, planes, profiles, meshes, edge and face references, STL writer (pure Rust) |
| `fission-occt` | OpenCascade backend plus a C++ shim for healing, validity checks, safe booleans and f3d B-rep building |
| `fission-field` | Field bodies: exact distance to sketch profiles, booleans and blends as one distance function, a sharp-edge mesher, `Hybrid<K>`, which adds them to any kernel, and scenes: field shapes and B-rep bodies as one watertight mesh, with exact mesh booleans (pure Rust) |
| `fission-sketch` | 2D sketches: constraints, Levenberg–Marquardt solver, profile detection, trim / offset / fillet (pure Rust) |
| `fission-model` | Document, feature timeline, regeneration, typed expressions and parameters, undo, `.fission` I/O, f3d replay |
| `fission-parts` | The library of real parts: manifests, trust, search, and the sources they are fetched from (pure Rust) |
| `fission-f3d` | Fusion `.f3d` reader: zip (including zstd), ShapeManager B-rep decoding, timeline decoding (pure Rust) |
| `fission-app` | egui + wgpu app, kernel worker process, headless CLI export |
| `kernel-lab` | Scratch experiments against the real kernel |

**Design notes**

- **Exact picking.** Every tessellated triangle carries its B-rep face id. The viewport ray-casts those triangles, so hovering highlights the exact face, with no guessing from the depth buffer.
- **Failures never crash.** OCCT's C++ exceptions are caught in the shim, inputs are validated, and results are checked with `BRepCheck` and healed with `ShapeFix`. OCCT also *segfaults* on some valid input, so the kernel runs out-of-process: the app restarts it and isolates the culprit feature.
- **Stable references.** Picked edges and faces are stored as geometry (a point plus a direction), and they re-resolve after every rebuild. They follow upstream edits and report "lost" instead of picking the wrong thing. Inserting, deleting and reordering features remaps every reference.
- **Booleans merge coplanar faces**, as Fusion's do. Otherwise fillets fail on seam edges.
- **Rebuilds replay only what changed.** The kernel worker keeps the model after each feature, keyed by a hash of the timeline up to it, and reuses the meshes of bodies that didn't change. An edit replays from the first feature it touches, and Cancel or Undo finds the old model still there. Rebuilds run on a background thread, so the window never freezes: a long one shows *Rebuilding…* over the viewport. On a 247-feature design, a cold rebuild takes 8 s; an edit near the end of the timeline takes 0.1–0.2 s.

---

## 🧼 Clean room

Fission contains **no Autodesk code, icons, assets or text**. The UI was rebuilt from scratch with its own labels, icons and tooltips, and it follows the familiar Fusion layout and hotkeys so your muscle memory still works. The `.f3d` support is an interoperability reader. It was written by studying the structure of `.f3d` files as data, so you can open designs you made, and it ships no Autodesk software or libraries. The class identifiers it matches on are format identifiers stored in the files themselves.

*Fusion 360 and Autodesk are trademarks of Autodesk, Inc. Fission is an independent project and is not affiliated with or endorsed by Autodesk.*

---

## ✅ Tests

```sh
cargo test --release --workspace --exclude opencascade
```

There are 398 tests. They cover the sketch solver and every sketch tool, typed-value expressions, timeline semantics on a fake kernel (rollback, suppress, errors, undo, save/load, reference remapping), construction geometry, paths in space and patterns along them, the render camera, sections (closed cut faces in the right place, sweep ranges), materials, command-line options, field bodies (exact distances, fillet radii, closed meshes, blends in blends of random parts, and the example designs replayed and measured), scenes (exact mesh booleans, a gauntlet whose bores are measured against their cylinders, a board carrier built at both ends of its knobs, measured clearances round an imported STEP file, watertight STL and 3MF), the parts library (search, trust, offline and rate-limited sources on a fake network, prints that never contain a part), enclosures round made-up parts (wall, clearance, holes and plug openings measured on the printed meshes, skins of any shape, parts that don't fit), meshes from files (STL, 3MF and OBJ that are cut off, mislabelled or huge; holes, flipped faces and crossing shells put right; hollowed walls measured; a sculpt as the outside of a case with its own triangles still there), and real OCCT geometry: fillets, shells, drafts, holes, threads (checked watertight), coils, splits, exact areas and volumes, STEP round trips. Tests that decode and replay real `.f3d` files run when samples are present. Put them in `$FISSION_SAMPLES` (`flathex.f3d`, `clouds.f3d`, `camera.f3d`), or `out/f3d`.

`tools/stl/check_stl.py` checks that an exported mesh is printable: closed, consistently oriented, with its volume and bounding box. `tools/stl/flatten_orca.py` resolves OrcaSlicer preset inheritance so the slicer CLI can run in CI.

---

## 🗺️ Status and roadmap

Fission is young and moving fast. What's next:

- **f3d:** extrudes from model faces and Shell (these need face naming), feature patterns, threads, drafts, chamfers, and component transforms and body visibility.
- **Sketch:** splines; projected edges that follow the model.
- **Modeling:** loft and sweep rails and twist, flat spiral coils (a tapered coil needs some pitch), dragging a spline's points in the viewport, pattern on a surface, a woven (over and under) braid, rib / web, thicken, split face, cosmetic threads, materials, components and joint chains (joints that move other joints), contact sets, drawings.
- **Kernel:** a pure-Rust backend behind the same `Kernel` trait.
- **Field bodies:** loft and sweep as fields, thinning the mesh on flat faces, a per-edge fillet by picking the crease.
- **Scenes:** knobs as handles in the viewport, a sculpting brush whose strokes land in the tree, editing the tree in the UI.
- **Agents:** an MCP / JSON-RPC surface over the timeline, so an agent can add features, query faces and measure without the UI at all.

Known limits: OCCT 7.8.1 still crashes on some inputs. The app survives, but that feature is skipped (put threads last). System OCCT 7.9 doesn't work with these bindings, so the bundled 7.8.1 is used.

---

## 📖 Manual

<details>
<summary><b>Full command reference</b> (click to expand)</summary>

| | |
|---|---|
| Orbit | Shift + middle-drag, or right-drag |
| Pan | Middle-drag |
| Zoom | Wheel, toward the cursor |
| Fit | Middle double-click, F6, or View ▸ Fit All |
| Standard views | Click a view cube face; the house icon is Home |
| Select a face | Left-click (Esc clears it). The status bar shows the face, point and normal |

Commands (hotkeys follow Fusion):

- **CREATE**: Create Sketch, Extrude `E`, Revolve, Hole `H`; the dropdown adds
  Sweep, Loft, Box, Cylinder, Sphere, Torus, Mirror, and Pattern ▸
  Rectangular/Circular/on Path, Coil, and Thread. Sphere, Torus and Coil sit at the
  origin, or on the selected face where you clicked it (joining that body).
  Coil winds a round wire (kept round: its section is square to the helix);
  tick **Taper** to wind it round a cone, from Diameter to an End diameter.
  Thread cuts a modeled ISO metric thread into a cylindrical face: outside a
  shaft, inside a hole. The size (M10x1.5) is picked from the face's diameter
  (a hole's is taken as the tap drill); change the size, pitch or hand in the
  dialog, or click another round face.
  Pattern on Path copies bodies along a sketch curve (click it), body
  edges that join end to end (click them), or a construction Helix or
  Spline (**Follow curve**). The original counts as the first and belongs
  at the path's start; the copies are spaced evenly by distance along the
  whole path, or over a Distance you give. Once round a closed path doesn't
  double the first. Tick **Turn with the path** to rotate each copy as the
  path bends (round a helix, about its axis).
  Hole drills where you clicked the selected face (click another face while
  its dialog is open to move it): simple, counterbore or countersink, to a
  depth with an optional 118° drill point, or through all.
  Loft starts with every unused single-profile sketch, in timeline order
  (click profiles to add/remove). Sweep takes the newest profile and a path
  sketch's chain (click any sketch line/arc to change it); the profile stays
  square to the path and is mitred at sharp corners. The path needn't lie in
  a plane: pick a construction Helix or Spline under **Follow curve**, or
  click edges of existing bodies that join end to end. Along a spline or
  edges the profile stays square to the path with as little twist as
  possible; round a helix it is carried as drawn and keeps facing the axis
  (draw it in a plane through the axis, like a thread's section). Extrude and
  Revolve use the newest unused sketch's profiles (click regions to pick), or
  otherwise a rectangle on the selected planar face. Revolve turns about a
  sketch line (a construction line by default) or an origin axis.
- **Type values while a command is active**, as in Fusion: start typing a
  number (`25`, `1 in`, `10+5`, `(20-4)/2`) and a value box appears at the
  cursor; Enter applies it and accepts the feature. Lengths take mm/cm/m/in/ft,
  angles deg/rad.
- **MODIFY**: Press Pull `Q` (faces move, edges get a fillet, otherwise it
  extrudes), Fillet `F`, Chamfer, Shell, Draft (lean the picked faces in
  from a pull plane by an angle), Scale, Combine, Offset Face (move faces
  along their normals; the faces around them stretch, so a hole's wall
  shrinks the hole. A flat face whose neighbours aren't straight walls, e.g.
  ringed by fillets, may come out as an extrusion on the face instead, when
  OCCT's offset gives a wrong result), Split Body (cut a body in two along an origin plane or
  a clicked planar face: the first click picks the body, later ones the
  face), Move/Copy `M`, and Delete (remove faces and heal: holes fill in,
  fillets go sharp; a round that can't go alone takes its whole tangent
  chain with it; also under Simplify ▸ Remove Faces). Select edges,
  faces or bodies first, or click them while the dialog is open. The dialog
  then shows the model *before* the feature so you can pick on it; tick
  **Preview result** to see the outcome. As in Fusion, the timeline rolls
  back to the feature while its dialog is open, so changes rebuild only
  that feature; the rest rebuilds on OK. Move/Copy and Joint dialogs open
  instantly and show the bodies moving live without rebuilding (OK and
  Cancel don't rebuild either when nothing later in the timeline builds on
  the moved bodies), with a gizmo: drag the X/Y/Z arrows to slide and the
  rings to turn in place (a joint gets one ring or arrow for its axis).
  Drags snap: lengths to a round step that suits the zoom (0.1, 0.25, 0.5,
  1, 2, 5, 10 … mm), angles to 5°. Hold Shift for coarser steps (10× the
  length step, 15°), Ctrl to move freely.
- **CONSTRUCT**: Offset Plane (from the selected face, or XY), Plane at
  Angle (hinged on the selected straight edge, or XY's X axis; type the
  angle), Midplane (between two selected parallel faces). Sketches can
  start on any of them from the plane picker. Also Tangent Plane (at the
  click on a round face), Plane Through Two Edges, and Plane Through Three
  Points. Axes: Through Cylinder (a round face or circular edge), Through
  Edge, Through Two Planes, Through Two Points, Perpendicular at Point (square
  to a face at the click); Revolve, Move and Circular Pattern can turn about
  them. Points: at Vertex, Through Two Edges, Through Three Planes, at Center
  of a circular edge, at Edge and Plane. A "point" pick is an edge selected
  near the end you mean, since vertices aren't picked on their own.
  Curves in space, for Sweep to follow: Helix (a coil's centerline, straight
  or tapered, at the origin or on the selected face) and Spline Through
  Points (through the selected corners and face clicks in order, or type
  coordinates in its dialog; Add point, Closed loop).
- **INSPECT**: Measure. Click one edge for its length, one face for its exact
  area plus the body's volume and surface area, or two faces/edges for
  distance, ΔX/ΔY/ΔZ, angle and (parallel faces) face-to-face distance.
  Section Analysis cuts the view on an origin plane at a distance (flip to
  keep the other side) and fills the cut solids with a hatched cap; picking
  ignores what's cut away.
- **INSERT**: Canvas. Puts a PNG or JPEG on the selected planar face (or XY)
  as a see-through reference to model over. Set its plane, offset, center,
  rotation and opacity; Width and Height scale separately once "Keep
  proportions" is off. Drag a box on the image in the dialog to crop it: the
  part you keep stays the same size and in the same place. Canvases are
  listed in the browser with their own visibility, and never export.
- **ASSEMBLE**: Joint `J`. Pick the moving bodies (none means the last body),
  Revolute or Slider, the axis, and Minimum / Maximum / Value. Drag a joint's
  browser slider to try the motion, or press Play. Interference (also under
  INSPECT) sweeps every joint through its limits and names the first pair
  that collides.
- **View ▸ Dark Mode** switches the whole UI and viewport between light and dark (remembered between runs).
- **Appearance** (`A`, MODIFY ▸ Appearance, or right-click a body in the
  browser): finish swatches or a custom color for the selected bodies.
- **Parameters** (MODIFY ▸ Change Parameters): named values like
  `width = 40 mm`, `wall = width / 20` (any order, cycles reported). Use a
  name in any value box (`width / 4` while extruding) or sketch dimension;
  the value then follows the parameter. Typing a plain number or dragging
  the field unlinks it. Every feature dialog ends with **fx Expressions**:
  one box for each value an expression can drive, showing the expression it
  follows. That covers sizes, distances and angles, Pattern counts
  (`strands`, `strands * 2`; a count rounds to a whole number), where a
  Sphere, Torus, Coil, Helix or construction Point sits, the size and place
  of a rectangle or circle drawn by Extrude/Revolve/Sweep, and the
  dimensions and plane offsets of the sketches a feature is built from, so a
  Loft's sections are sized from its own dialog. Expressions take `+ - * /
  ^`, `pi`, and `sin cos tan asin acos atan sqrt abs floor ceil round min
  max` (angles in degrees; separate arguments with `;`, as in
  `max(wall; 2 mm)`).
- **EXPORT**: STL (visible bodies merged into one mesh), 3MF (for slicers:
  millimetres, one object per body), OBJ, STEP (exact B-rep).
- **File ▸ Import STEP / F3D / mesh…** adds a STEP file, a mesh (`.stl`, `.3mf`,
  `.obj`) or a Fusion 360 `.f3d` as a timeline feature; **Open** (or `fission-app design.f3d`) starts a new design
  from one. The import's parts (the `.f3d`'s bodies, a STEP assembly's solids)
  are listed under the body with eye toggles; select a face and press `V` to
  hide its part.
- The view cube orbits when dragged and snaps to a view when clicked.
- Click a panel caption (`CREATE ▾`) to open the full dropdown. It follows
  Fusion's order; greyed-out entries are planned.

**Sketching** (the SKETCH tab appears while editing a sketch):

- Create Sketch on a selected planar face (slanted faces too), or click one
  of the origin planes it offers. The view turns to face the sketch plane, and
  the grid moves onto it.
- Line `L` (click points, chains; click the start point to close), Rectangle
  `R` (also 3-Point, at any angle, and Center), Circle `C` (also 2-Point
  across a diameter and 3-Point), Arc (3-Point: start, end, a point on it;
  or Center Point: center, start, end), Polygon (center, then a
  vertex; the side count is in the toolbar while it's active), Slot (two centers, then the
  width), Dimension `D` (click a line for
  its length, a circle for its diameter, or two points for their distance;
  type the value and press Enter). Typing while drawing sets the size: a
  line's length, a circle's diameter, a rectangle's `W,H`, a polygon's radius, a slot's width.
- Snapping: endpoints, the origin, midpoints and curves snap (and get the
  matching constraint), lines snap horizontal/vertical to their start, and
  the grid snaps when **Grid snap** is on. A glyph shows what the click will
  hit.
- MODIFY: Trim `T` (the red piece goes), Extend (click near a free end of a
  line or arc: it grows to the next curve in the way, shown dashed), Fillet (click a corner where two
  lines meet, then type the radius), Offset `O` (click a curve: its whole
  chain is copied at the typed distance; negative goes inside), Project `P`
  (click model edges: lines, circles and arcs are copied in fixed, other
  curves as short lines; projected edges that meet share their points, so
  they make profiles), Mirror (click curves, Enter, then click the mirror
  line; the copies are tied to the originals with Symmetric constraints, so
  they follow edits). The CREATE caption opens the full list. The status
  line says what the active tool wants next.
- CONSTRAINTS: horizontal/vertical, coincident (point–point, or point on a
  line or circle), tangent, equal, parallel, perpendicular, fix, midpoint,
  concentric (and symmetric, from Mirror). These act on the current selection (Select tool; Shift adds).
  Drag points in Select to move them under the constraints.
- Ctrl+Z / Ctrl+Y undo and redo inside the sketch, one curve at a time.
- `X` toggles construction geometry, `Del` deletes, Esc backs out one step,
  and Finish Sketch (the green check, or Ctrl+Enter) returns to SOLID. The
  status line shows remaining degrees of freedom; "Fully constrained" turns
  the curves black, as in Fusion.
- Closed regions become profiles automatically. Nested loops become holes,
  so a circle inside a rectangle gives the plate-with-hole and the disk.

Timeline: double-click a chip to edit it, or right-click for Edit, Suppress,
Roll History Marker Here, Move Earlier/Later and Delete. Drag the dark marker
to roll the model back. A chip turns red when its feature fails; the model
keeps everything before it, and the dialog says why. A chip outlined in
amber built, but probably not as meant: a Join that touched nothing makes
a new body, as in Fusion, and says so instead of doing it silently.

Other keys: Ctrl+Z / Ctrl+Y (or Ctrl+Shift+Z), Ctrl+S / Ctrl+Shift+S, Ctrl+O,
Ctrl+N, Enter = OK, Esc = Cancel, Del = delete the selected feature.

Designs save as `.fission` files: readable RON listing the features and their
parameters.

</details>

---

<p align="center"><sub>Made with Rust, OpenCascade and a lot of agent hours. Built so that agents and humans can design together.</sub></p>
