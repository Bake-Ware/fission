// OCCT's own solid classifier, compiled here because GCC 16 miscompiles it at
// the settings OCCT is built with; see vendor/occt/FISSION.md.
#include "../../../vendor/occt/BRepClass3d_SClassifier.cxx"

// Referred to by shim.cpp, so the linker takes this copy before it gets to
// OCCT's.
namespace fission {
void fission_classifier() {}
}
