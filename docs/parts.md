# The parts library: real modules to design around

A case for a board needs the board in the model. The parts library keeps
real modules (dev boards, camera modules, screens, key switches,
connectors) as **parts**: STEP files saved once from wherever an honest one
exists, each with its source, its size, and how far it can be trusted.
After that the part is there for every design, offline too.

A part in a design is for reference. It shows in the viewport and renders,
is measured and checked for interference, and can cut a pocket for itself.
It is **not printed**: exports leave it out unless you ask.

```sh
fission-app parts search xiao                    # library first, then the web
fission-app parts get maker:xiao-esp32s3         # keep one
fission-app parts place tray.fission xiao-esp32s3 --at 0,0,2 --pocket 0.3
fission-app interfere tray.fission               # exit 3 if anything collides
fission-app export tray.fission out/tray.3mf     # the tray alone
```

Every `parts` command takes `--json`. `fission-app parts --help` lists all
the options. Exit codes: 0 done, 1 not done. What went wrong or needs
attention is on stderr, and in the JSON as `problems`.

## Where it lives

`~/.local/share/fission/parts` (`$XDG_DATA_HOME/fission/parts`), or wherever
`$FISSION_PARTS` or `--library DIR` says. One folder per part:

```
xiao-esp32s3/
  part.ron               what is known about it; plain text, yours to edit
  XIAO-ESP32S3 v2.step   the file as it was fetched, to the byte
  thumbnail.png
```

Part files are never put in this repository. They have their own licences,
which `part.ron` records as the source states them, or as `unknown`.

## Trust

| Trust | Means | Verified |
|---|---|---|
| `maker` | The file is from whoever makes the part | yes |
| `curated` | From a looked-after library (KiCad, Adafruit) | no |
| `community` | Someone uploaded it. The default for `add`. | no |
| `calipers` | Measured on the real part | yes |

Random uploads can be off by a millimetre, so trust shows everywhere a part
is listed, and an unverified one gives a warning when it is placed and when
a design using it is exported. Nothing raises it but you:

```sh
fission-app parts check xiao-esp32c3 "board length" 20.96   # calipers on the real one
fission-app parts trust xiao-esp32c3 calipers               # your call, after a check
```

`calipers` is refused until a length has been checked.

**Sizes.** A part's box is measured from its geometry when it is added. If
its maker states a size (`--stated 21x17.8 --stated-from "the datasheet"`),
the two are compared, in any order of sides, and a difference over 0.25 mm
is reported as a mismatch. A mismatch isn't always a wrong file: makers
often state the board without its USB socket's overhang. Say what the size
is `of`, and the length `measured` for the same thing, and it is held
against that instead.

## Searching

`parts search` looks through the library first, then through these, and
marks each hit with where it is and its trust:

| Source | What it has | Licence |
|---|---|---|
| `maker:` | A short index in Fission of files makers publish, with hash, stated size, holes and openings already read off | as the maker states |
| `kicad:` | [KiCad's 3D models](https://gitlab.com/kicad/libraries/kicad-packages3D): connectors, switches, packages | CC-BY-SA 4.0 with KiCad's library exception |
| `adafruit:` | [Adafruit's CAD parts](https://github.com/adafruit/Adafruit_CAD_Parts): boards, displays, components | MIT |

Every word has to fit somewhere in a part's name, aliases, maker or
category. Punctuation doesn't matter: `esp32s3` finds `ESP32-S3`. Give a
part the names you use with `--alias`.

The two repositories are not cloned. Their listing is fetched once and kept
for 30 days (`--refresh` fetches it again), and `get` fetches one file.
Offline or rate limited, search says so and answers from the library and
the last listing.

Anything else goes in by its address, or as a file you downloaded:

```sh
fission-app parts add https://example.com/board.zip --member board.step \
    --name "Some board" --maker Someone --trust maker --license "CC-BY 4.0"
fission-app parts add ~/Downloads/switch.step --name "Cherry MX switch" --alias "mx switch"
```

`.zip` archives are read directly; `.rar` needs `bsdtar` installed. Adding
a file the library already has, under any name, leaves the one part and
gives it the new names as aliases.

Downloads are treated as untrusted: only `https`, with a size limit, and a
file has to be STEP and hold a shape before it is kept. The kernel that
reads it runs in its own process.

## In a design

```ron
(name: "Board", suppressed: false, target: None, kind: Part(
    id: "xiao-esp32s3",
    sha256: "870ad45c7af5d92324cec4c6ae65fbf86e3b049d5a97ab9ffd9039ebd73455dd",
    source: "maker:xiao-esp32s3",
    at: (-2.57, -6.11, 2.25),      // where the file's origin goes
    turn: (90.0, 0.0, 0.0),        // degrees about X, then Y, then Z
)),
(name: "Room for the board", suppressed: false, target: None, kind: Pocket(
    part: 2,                       // the feature above
    clearance: 0.3,                // all round, and below
    shape: Outline,                // or Box
    up: (0.0, 0.0, 1.0),           // the way it goes in
    open: true,                    // cut on upwards, out of the body
    operation: Cut,
)),
```

`parts place` writes these for you. `--at` is where the middle of the
part's underside goes, with the part standing the way it is normally
mounted, if its manifest says which way is up. A design that isn't there yet
starts with the part. With the parts in place, `fission-app enclosure` makes
[a case round them](enclosures.md).

- **Moving it.** Move, joints and patterns carry a part along, and joint
  sweeps check it for collisions. Nothing may reshape it: fillets, joins,
  mirrors and scaling are refused.
- **Colours** are the file's own. A colour set on the feature replaces them.
- **Pocket** cuts room for a part. `Outline` is the part's silhouette seen
  along `up`, grown by the clearance; gaps narrower than 2 mm are closed, and
  so are holes through it. `Box` is its bounding box, grown the same way. If
  an outline can't be made, the box is used and the feature says so. Neither
  is an exact offset of the shape. OpenCascade isn't reliable at that on a
  whole circuit board.
- **Combine ▸ Cut** with a part as the tool cuts its exact shape, with no
  clearance. The result is checked, because OpenCascade can fail on a
  maker's file without saying so.
- **Interference** with a part is worked out on meshes (0.05 mm at worst on
  curved faces), and lists as *unchecked* anything it can't decide. It never
  calls that clear.

**Exports.** STL, 3MF, OBJ and STEP leave parts out and say which.
`--include-parts` puts them in, each as its own object. In a
[scene](scenes.md) a part is dropped wherever it would become print, and
still cuts where it is a tool.

**When the library has changed.** The design keeps the file's hash.

- *Missing part:* the design opens and the rest builds. The feature shows an
  error with the command that fetches that very file:
  `fission-app parts get maker:xiao-esp32s3 --id xiao-esp32s3 --sha256 870a…`
- *Same file, other id:* found by its hash.
- *Different file:* it is used, with a warning to check that it still fits.

`docs/examples/parts-tray.fission` is a tray for a XIAO ESP32-S3:

```sh
fission-app parts get maker:xiao-esp32s3
fission-app interfere docs/examples/parts-tray.fission
fission-app export docs/examples/parts-tray.fission out/tray.stl
```

## What a manifest knows

Besides the names and source, `part.ron` has `points`: what a case needs to
know. All of it is optional, in the file's own coordinates and mm, and each
entry says where it came `from`. What isn't known is left out, not guessed.

| Entry | Fields |
|---|---|
| `up` | `dir`: the side that faces up as it is normally mounted |
| `stated` | `size` (2 or 3 lengths), what it is `of`, what the same thing `measured` |
| `dimensions` | `name`, `mm`, and `calipers: true` if measured on the real part |
| `holes` | `at`, `axis` (pointing away from the part), `diameter`, `thread` |
| `openings` | `kind` (`usb-c`, `button`, `screen`, `lens`, `microsd`…), `at`, `out` (where a plug or finger comes from), `size` (width, height), `across` (the way the width runs), `round` |

```sh
fission-app parts points my-board             # print them
fission-app parts points my-board points.ron  # replace them
```

## Not here, and why

- **PartCAD's index** is a tree of Git repositories described in YAML, and
  its electronics are a few single-board computers. It has none of the hobby
  modules this is for, so there is nothing yet to earn the extra code.
- **SnapEDA** needs an API key.
- **GrabCAD** needs an account and **McMaster-Carr** doesn't want scraping.
  Download by hand and use `add`.
- Making a whole case from a part's holes and openings. The manifest is laid
  out for it.
