# One file of OpenCascade, compiled by Fission

`BRepClass3d_SClassifier.cxx` is copied unchanged from OCCT 7.8.1 (LGPL-2.1
with the OCCT exception; both texts are here).

GCC 16.1.1 at `-O3` miscompiles it. The file searches one tree with two
selectors, one for a point and one for a line. The compiler wires the point's
search to the line selector's code. A boolean then crashes when it asks whether
a point lying near an edge is inside a solid.

`crates/fission-occt/build.rs` builds this copy with `-fno-devirtualize`.
`src/classifier.cpp` makes sure it is the one that gets linked. The test
`a_point_near_an_edge_is_classified_without_crashing` in
`crates/fission-occt/tests/ops.rs` crashes without it.

Remove this once the bundled OCCT is built with those flags, or the compiler
is fixed.
