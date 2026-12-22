// Reading STEP files: geometry as the plain reader gives it, plus the colour
// the file gives each face, and without the healing step that crashes. And
// what goes with that: the box round a shape, which solid each face is in,
// and shapes kept on disk.
#include <BRepBndLib.hxx>
#include <BinTools.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <Interface_Static.hxx>
#include <NCollection_DataMap.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeFix_Solid.hxx>
#include <Standard_Failure.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "fission-occt/src/shim.hxx"
#include "fission-occt/src/shim.rs.h"

namespace fission {
namespace {

using Color = std::optional<Quantity_Color>;

/// OCCT heals what it reads (ShapeFix). Its last step sorts a solid's shells
/// into outsides and voids, and segfaults on some valid solids with several
/// shells (seen in files from Creo). Ask for everything but that step; the
/// orientation of single shells is checked in `orient_solids`.
void heal_without_sorting_shells() {
  // With no resource file named, OCCT takes these from its static settings.
  Interface_Static::SetCVal("read.step.resource.name", "");
  if (!Interface_Static::SetCVal("FromSTEP.FixShape.FixShellOrientationMode", "0"))
    throw std::runtime_error("STEP: can't set up the reader");
}

/// Turn inside-out solids the right way round: those with one shell, which
/// the healing above left alone. A void's shell has its orientation from
/// the file.
TopoDS_Shape orient_solids(const TopoDS_Shape &shape) {
  Handle(ShapeBuild_ReShape) context = new ShapeBuild_ReShape;
  TopTools_MapOfShape done;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    TopoDS_Shape solid = ex.Current().Located(TopLoc_Location());
    if (!done.Add(solid)) continue;
    int shells = 0;
    for (TopExp_Explorer s(solid, TopAbs_SHELL); s.More(); s.Next()) shells++;
    if (shells != 1) continue;
    Handle(ShapeFix_Solid) fix = new ShapeFix_Solid(TopoDS::Solid(solid));
    fix->SetContext(context);
    fix->FixShellMode() = 0;
    fix->CreateOpenSolidMode() = Standard_False;
    fix->Perform();
  }
  return context->Apply(shape);
}

Color color_of(const Handle(XCAFDoc_ColorTool) & tool, const TDF_Label &label) {
  Quantity_Color c;
  for (XCAFDoc_ColorType type : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen})
    if (tool->GetColor(label, type, c)) return c;
  return {};
}

struct Walk {
  Handle(XCAFDoc_ShapeTool) shapes;
  Handle(XCAFDoc_ColorTool) colors;
  std::vector<TopoDS_Shape> leaves;
  /// One entry per face, in the order an explorer visits the leaves.
  std::vector<Color> faces;

  void visit(const TDF_Label &label, const TopLoc_Location &at, const Color &from_above, int depth) {
    if (depth > 200) throw std::runtime_error("STEP: the assembly nests too deeply");
    TDF_Label part = label;
    TopLoc_Location place = at;
    Color above = from_above;
    if (XCAFDoc_ShapeTool::IsReference(label)) {
      if (Color own = color_of(colors, label)) above = own;
      place = at * XCAFDoc_ShapeTool::GetLocation(label);
      XCAFDoc_ShapeTool::GetReferredShape(label, part);
    }
    if (Color own = color_of(colors, part); own && !above) above = own;
    if (XCAFDoc_ShapeTool::IsAssembly(part)) {
      TDF_LabelSequence children;
      XCAFDoc_ShapeTool::GetComponents(part, children);
      for (int i = 1; i <= children.Length(); i++) visit(children.Value(i), place, above, depth + 1);
      return;
    }
    TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(part);
    if (shape.IsNull()) return;
    // Colours given to parts of it: a face's own beats its solid's.
    NCollection_DataMap<TopoDS_Shape, Quantity_Color, TopTools_ShapeMapHasher> by_face;
    TDF_LabelSequence subs;
    XCAFDoc_ShapeTool::GetSubShapes(part, subs);
    for (bool faces_now : {false, true}) {
      for (int i = 1; i <= subs.Length(); i++) {
        TopoDS_Shape sub = XCAFDoc_ShapeTool::GetShape(subs.Value(i));
        if (sub.IsNull() || (sub.ShapeType() == TopAbs_FACE) != faces_now) continue;
        if (Color own = color_of(colors, subs.Value(i)))
          for (TopExp_Explorer f(sub, TopAbs_FACE); f.More(); f.Next()) by_face.Bind(f.Current(), *own);
      }
    }
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
      Quantity_Color own;
      faces.push_back(by_face.Find(f.Current(), own) ? Color(own) : above);
    }
    leaves.push_back(shape.Moved(place));
  }
};

} // namespace

std::unique_ptr<TopoDS_Shape> read_step(rust::Str path, rust::Vec<float> &colors) {
  try {
    STEPCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(false);
    reader.SetLayerMode(false);
    reader.SetPropsMode(false);
    reader.SetGDTMode(false);
    reader.SetMatMode(false);
    reader.SetViewMode(false);
    if (reader.ReadFile(std::string(path).c_str()) != IFSelect_RetDone) throw std::runtime_error("not a STEP file OpenCascade can read");
    heal_without_sorting_shells();
    Handle(TDocStd_Document) doc = new TDocStd_Document("MDTV-XCAF");
    XCAFDoc_DocumentTool::Set(doc->Main());
    XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);
    if (!reader.Transfer(doc)) throw std::runtime_error("the STEP file's shapes couldn't be built");

    Walk walk{XCAFDoc_DocumentTool::ShapeTool(doc->Main()), XCAFDoc_DocumentTool::ColorTool(doc->Main()), {}, {}};
    TDF_LabelSequence roots;
    walk.shapes->GetFreeShapes(roots);
    for (int i = 1; i <= roots.Length(); i++) walk.visit(roots.Value(i), TopLoc_Location(), {}, 0);
    if (walk.leaves.empty()) throw std::runtime_error("the STEP file holds no shapes");

    TopoDS_Shape whole = walk.leaves.front();
    if (walk.leaves.size() > 1) {
      BRep_Builder builder;
      TopoDS_Compound compound;
      builder.MakeCompound(compound);
      for (const TopoDS_Shape &leaf : walk.leaves) builder.Add(compound, leaf);
      whole = compound;
    }
    whole = orient_solids(whole);
    if (whole.IsNull()) throw std::runtime_error("the STEP file holds no shapes");

    size_t faces = 0;
    bool any = false;
    for (TopExp_Explorer f(whole, TopAbs_FACE); f.More(); f.Next()) faces++;
    for (const Color &c : walk.faces) any |= c.has_value();
    if (any && faces == walk.faces.size()) {
      for (const Color &c : walk.faces) {
        double r = -1, g = -1, b = -1;
        if (c) c->Values(r, g, b, Quantity_TOC_sRGB);
        for (double v : {r, g, b}) colors.push_back(float(v));
      }
    }
    return std::make_unique<TopoDS_Shape>(whole);
  } catch (const Standard_Failure &e) {
    std::string why = e.GetMessageString() ? e.GetMessageString() : "";
    throw std::runtime_error(std::string("STEP: ") + e.DynamicType()->Name() + (why.empty() ? "" : " (" + why + ")"));
  }
}

std::unique_ptr<TopoDS_Shape> place_shape(const TopoDS_Shape &shape, const std::array<double, 12> &r) {
  gp_Trsf t;
  t.SetValues(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11]);
  return std::make_unique<TopoDS_Shape>(shape.Moved(TopLoc_Location(t)));
}

rust::Vec<int32_t> face_solids(const TopoDS_Shape &shape) {
  // With their locations: an assembly's parts can be one shape many times.
  NCollection_DataMap<TopoDS_Shape, int32_t, TopTools_ShapeMapHasher> owner;
  int32_t solid = 0;
  for (TopExp_Explorer s(shape, TopAbs_SOLID); s.More(); s.Next(), solid++)
    for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next()) owner.Bind(f.Current(), solid);
  rust::Vec<int32_t> out;
  for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
    int32_t which = -1;
    owner.Find(f.Current(), which);
    out.push_back(which);
  }
  return out;
}

rust::Vec<double> bounds(const TopoDS_Shape &shape) {
  try {
    // From the surfaces, not a mesh: a mesh cuts across curves.
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box, Standard_False, Standard_False);
    rust::Vec<double> out;
    if (box.IsVoid()) return out;
    double v[6];
    box.SetGap(0.0);
    box.Get(v[0], v[1], v[2], v[3], v[4], v[5]);
    for (double x : v) out.push_back(x);
    return out;
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("bounds: ") + e.DynamicType()->Name());
  }
}

void save_shape(const TopoDS_Shape &shape, rust::Str path) {
  try {
    // Without the triangles: those are made again, or kept as a mesh.
    if (!BinTools::Write(shape, std::string(path).c_str(), Standard_False, Standard_False, BinTools_FormatVersion_CURRENT))
      throw std::runtime_error("the file can't be written");
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("save: ") + e.DynamicType()->Name());
  }
}

std::unique_ptr<TopoDS_Shape> load_shape(rust::Str path) {
  try {
    TopoDS_Shape shape;
    if (!BinTools::Read(shape, std::string(path).c_str()) || shape.IsNull()) throw std::runtime_error("not a saved shape");
    return std::make_unique<TopoDS_Shape>(shape);
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("load: ") + e.DynamicType()->Name());
  }
}

} // namespace fission
