// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// STEP export (docs/interchange/README.md#exporting-step): what another CAD
// system finds when it opens our file. Every case here writes a real file
// and reads it back through XCAF — the same reader another OCC-based system
// uses — so what is asserted is the FILE, not the model we meant to write.

#include "cad/CADKernel.h"
#include "cad/XcafDocument.h"
#include "core/BodyMode.h" // OverlapWorkOnThisThread
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/ImportFeature.h"
#include "core/io/ImportAssembly.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // BuildVisualExportItems
#include "ui/BodyAppearance.h"
#include "ui/DocumentSlots.h"
#include "ui/FileDialogs.h" // ExportActiveDocument
#include "ui/StepExport.h"
#include "ui/StlExport.h" // ExportPartBrep, ExportPartStl

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <Interface_Static.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <TDF_Label.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <XCAFDimTolObjects_DatumObject.hxx>
#include <XCAFDimTolObjects_DimensionObject.hxx>
#include <XCAFDimTolObjects_GeomToleranceObject.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_Datum.hxx>
#include <XCAFDoc_DimTolTool.hxx>
#include <XCAFDoc_Dimension.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_GeomTolerance.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <glm/gtc/quaternion.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

ui::AppState MakeHeadlessState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  return state;
}

// A fresh part tab called `name`, holding one box per entry of `boxes`
// (min corner, size), each a body named after its feature.
struct BoxSpec {
  std::string name;
  glm::vec3 at;
  glm::vec3 size;
};
uint64_t AddBoxPart(ui::AppState& state, const std::string& name,
                    const std::vector<BoxSpec>& boxes) {
  ui::AddPart(state, name);
  Document& doc = *state.document;
  for (const BoxSpec& b : boxes)
    doc.AddFeature(std::make_unique<BoxFeature>(b.name, b.at, b.size.x,
                                                b.size.y, b.size.z));
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == boxes.size());
  return state.parts[state.activePart].id;
}

Occurrence Place(const std::string& name, uint64_t refId, OccurrenceRef kind,
                 glm::vec3 at, glm::quat turn = glm::quat(1, 0, 0, 0)) {
  Occurrence o;
  o.name = name;
  o.partId = refId;
  o.refKind = kind;
  o.position = at;
  o.orientation = turn;
  return o;
}

std::string LabelName(const TDF_Label& label) {
  Handle(TDataStd_Name) n;
  if (!label.FindAttribute(TDataStd_Name::GetID(), n))
    return {};
  TCollection_AsciiString s(n->Get());
  return s.ToCString();
}

std::string Entry(const TDF_Label& label) {
  TCollection_AsciiString e;
  TDF_Tool::Entry(label, e);
  return e.ToCString();
}

// The file as a tree: what a receiving system's structure browser shows.
struct Node {
  std::string name;       // the definition's (product's) name
  std::string definition; // its label entry: equal entries = one product
  bool isAssembly = false;
  bool hasColor = false;
  glm::vec3 color{0.0f};
  struct Child {
    std::string name; // the instance's name
    gp_Trsf local;
    std::shared_ptr<Node> node;
  };
  std::vector<Child> children;
  // A product of several solids: each body, named and coloured on its
  // sub-shape (a several-body part is ONE product).
  struct Body {
    std::string name;
    bool hasColor = false;
    glm::vec3 color{0.0f};
  };
  std::vector<Body> bodies;
};

std::shared_ptr<Node> ReadNode(const Handle(XCAFDoc_ColorTool) & colors,
                               const TDF_Label& def) {
  auto node = std::make_shared<Node>();
  node->name = LabelName(def);
  node->definition = Entry(def);
  Quantity_Color qc;
  if (colors->GetColor(def, XCAFDoc_ColorSurf, qc) ||
      colors->GetColor(def, XCAFDoc_ColorGen, qc)) {
    node->hasColor = true;
    node->color = glm::vec3(qc.Red(), qc.Green(), qc.Blue());
  }
  node->isAssembly = XCAFDoc_ShapeTool::IsAssembly(def);
  const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(def);
  if (!node->isAssembly && shape.ShapeType() == TopAbs_COMPOUND) {
    Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(def);
    for (TopoDS_Iterator it(shape); it.More(); it.Next()) {
      Node::Body body;
      TDF_Label sub;
      if (shapes->FindSubShape(def, it.Value(), sub))
        body.name = LabelName(sub);
      if (colors->GetColor(it.Value(), XCAFDoc_ColorSurf, qc)) {
        body.hasColor = true;
        body.color = glm::vec3(qc.Red(), qc.Green(), qc.Blue());
      }
      node->bodies.push_back(body);
    }
  }
  if (node->isAssembly) {
    TDF_LabelSequence comps;
    XCAFDoc_ShapeTool::GetComponents(def, comps);
    for (Standard_Integer i = 1; i <= comps.Length(); i++) {
      TDF_Label childDef;
      XCAFDoc_ShapeTool::GetReferredShape(comps.Value(i), childDef);
      node->children.push_back(
          {LabelName(comps.Value(i)),
           XCAFDoc_ShapeTool::GetLocation(comps.Value(i)).Transformation(),
           ReadNode(colors, childDef)});
    }
  }
  return node;
}

// The single root of a file we wrote.
std::shared_ptr<Node> ReadStepTree(const std::string& path) {
  std::scoped_lock exchange(DataExchangeMutex());
  XcafDocument doc;
  STEPCAFControl_Reader reader;
  reader.SetNameMode(Standard_True);
  reader.SetColorMode(Standard_True);
  Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
  REQUIRE(reader.ReadFile(path.c_str()) == IFSelect_RetDone);
  REQUIRE(reader.Transfer(doc));
  Handle(XCAFDoc_ShapeTool) shapes =
      XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  TDF_LabelSequence roots;
  shapes->GetFreeShapes(roots);
  REQUIRE(roots.Length() == 1);
  return ReadNode(XCAFDoc_DocumentTool::ColorTool(doc->Main()), roots.Value(1));
}

const Node::Child& ChildNamed(const Node& n, const std::string& name) {
  for (const Node::Child& c : n.children)
    if (c.name == name)
      return c;
  FAIL("no child named " << name << " in " << n.name);
  return n.children.front(); // unreachable
}

std::string Slurp(const std::string& path) {
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void CheckColor(const Node& n, glm::vec3 want) {
  REQUIRE(n.hasColor);
  // The file stores colour as text; within 1/255 is the colour on screen.
  CHECK_THAT(n.color.r, WithinAbs(want.r, 1.0 / 255));
  CHECK_THAT(n.color.g, WithinAbs(want.g, 1.0 / 255));
  CHECK_THAT(n.color.b, WithinAbs(want.b, 1.0 / 255));
}

// The rig the cases share:
//   Bolt   — one body, painted red by an appearance override
//   Plate  — two bodies, one steel, one unpainted
//   Bracket (assembly) — B1, B2 (Bolts), P (Plate)
//   Rig    (assembly, active) — Left, Right (Brackets; Right turned 90° about
//          Z), Loose (a Bolt), Ghost (a Bolt, hidden)
struct Rig {
  ui::AppState state = MakeHeadlessState();
  uint64_t bolt = 0, plate = 0, bracket = 0;
  glm::vec3 red{0.9f, 0.1f, 0.1f};

  Rig() {
    bolt = AddBoxPart(state, "Bolt", {{"Shank", {0, 0, 0}, {2, 2, 10}}});
    Appearance paint;
    paint.color = red;
    state.document->GetFeature(0)->SetAppearance(paint);
    state.document->Regenerate();

    plate = AddBoxPart(
        state, "Plate",
        {{"Top", {0, 0, 0}, {20, 10, 1}}, {"Bottom", {0, 0, -5}, {20, 10, 1}}});
    state.document->GetFeature(0)->SetMaterial("steel");
    state.document->Regenerate();

    ui::AddAssembly(state, "Bracket");
    bracket = state.parts[state.activePart].id;
    state.assembly->AddOccurrence(
        Place("B1", bolt, OccurrenceRef::Part, {0, 0, 0}));
    state.assembly->AddOccurrence(
        Place("B2", bolt, OccurrenceRef::Part, {5, 0, 0}));
    state.assembly->AddOccurrence(
        Place("P", plate, OccurrenceRef::Part, {0, 0, 20}));

    ui::AddAssembly(state, "Rig");
    const glm::quat quarter =
        glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 0, 1));
    state.assembly->AddOccurrence(
        Place("Left", bracket, OccurrenceRef::Assembly, {100, 0, 0}));
    state.assembly->AddOccurrence(Place(
        "Right", bracket, OccurrenceRef::Assembly, {-100, 0, 0}, quarter));
    state.assembly->AddOccurrence(
        Place("Loose", bolt, OccurrenceRef::Part, {0, 50, 0}));
    Occurrence ghost = Place("Ghost", bolt, OccurrenceRef::Part, {0, -50, 0});
    ghost.visible = false;
    state.assembly->AddOccurrence(ghost);
  }
};

std::string TempPath(const std::string& name) {
  return (std::filesystem::temp_directory_path() / name).string();
}

} // namespace

TEST_CASE("an assembly exports as its tree: each part once, placed by "
          "reference",
          "[step][export][assembly]") {
  Rig rig;
  const std::string path = TempPath("designer_step_rig.step");
  const auto counts = ui::ExportStep(rig.state, nullptr, -1, path);
  REQUIRE(counts);
  // Two parts; Left and Right place three parts each, plus Loose; the hidden
  // Ghost is not written. Bodies: (1 + 1 + 2) per bracket, twice, plus 1.
  CHECK(counts->products == 2);
  CHECK(counts->instances == 7);
  CHECK(counts->bodies == 9);

  const std::shared_ptr<Node> root = ReadStepTree(path);
  CHECK(root->name == "Rig");
  REQUIRE(root->isAssembly);
  REQUIRE(root->children.size() == 3);
  const Node::Child& left = ChildNamed(*root, "Left");
  const Node::Child& right = ChildNamed(*root, "Right");
  ChildNamed(*root, "Loose");

  // ONE Bracket definition, referenced twice — not two copies.
  CHECK(left.node->definition == right.node->definition);
  CHECK(left.node->name == "Bracket");
  REQUIRE(left.node->children.size() == 3);
  const Node::Child& b1 = ChildNamed(*left.node, "B1");
  const Node::Child& b2 = ChildNamed(*left.node, "B2");
  const Node::Child& p = ChildNamed(*left.node, "P");
  // ...and ONE Bolt, shared by B1, B2 and Loose.
  CHECK(b1.node->definition == b2.node->definition);
  CHECK(ChildNamed(*root, "Loose").node->definition == b1.node->definition);
  CHECK(b1.node->name == "Bolt");

  // Placements are local to their parent, and compose to the solved world.
  CHECK_THAT(left.local.TranslationPart().X(), WithinAbs(100.0, 1e-6));
  CHECK_THAT(b2.local.TranslationPart().X(), WithinAbs(5.0, 1e-6));
  const gp_Pnt b2InRight = gp_Pnt(0, 0, 0).Transformed(right.local * b2.local);
  CHECK_THAT(b2InRight.X(), WithinAbs(-100.0, 1e-4)); // (5,0,0) turned 90°
  CHECK_THAT(b2InRight.Y(), WithinAbs(5.0, 1e-4));

  // A multi-body part is ONE product: its bodies are its solids, each named
  // and coloured as the viewport draws it -- not products of their own,
  // which a receiving system's BOM counted as parts.
  CHECK(p.node->name == "Plate");
  CHECK_FALSE(p.node->isAssembly);
  REQUIRE(p.node->bodies.size() == 2);
  CHECK(p.node->bodies[0].name == "Top");
  CHECK(p.node->bodies[1].name == "Bottom");

  // Colours are what the screen shows: resolved by the one resolver the
  // renderers use, the palette seeded from the part as the assembly tab
  // seeds it.
  CheckColor(*b1.node, rig.red);
  size_t palette = static_cast<size_t>(rig.plate);
  const Document* plateDoc = ui::PartDocById(rig.state, rig.plate);
  REQUIRE(plateDoc != nullptr);
  const glm::vec3 steel =
      ui::ResolveBodyLook(plateDoc->GetBodies()[0], palette).Color();
  REQUIRE(p.node->bodies[0].hasColor);
  CHECK_THAT(p.node->bodies[0].color.g, WithinAbs(steel.g, 1.0 / 255));

  // Millimetres, said explicitly.
  CHECK_THAT(Slurp(path), ContainsSubstring("SI_UNIT(.MILLI.,.METRE.)"));

  // Our own leaf reader: one shape per placed body, at its placement.
  std::vector<CADShape> leaves;
  REQUIRE(CADKernel::Instance().LoadSTEP(path, leaves));
  CHECK(leaves.size() == 9);
  double volume = 0;
  for (const CADShape& s : leaves)
    volume += s.Volume();
  // Per bracket two bolts (40 each) and two plate bodies (200 each); twice,
  // plus Loose.
  CHECK_THAT(volume, WithinAbs(2 * (2 * 40.0 + 2 * 200.0) + 40.0, 1e-3));
  std::filesystem::remove(path);
}

// An assembly import makes one part per PRODUCT, placed once per instance
// (docs/interchange/README.md#importing-an-assembly): the car's STEP came
// back as 2488 parts for its 557, because a several-body part was written as
// an assembly of body products and each body read back as a part.
TEST_CASE("an assembly read back is one part per product, placed per "
          "instance",
          "[step][export][import][assembly]") {
  Rig rig;
  const std::string path = TempPath("designer_step_rig_back.step");
  REQUIRE(ui::ExportStep(rig.state, nullptr, -1, path));
  const auto dir = std::filesystem::temp_directory_path() / "lobole_rig_back";
  std::filesystem::remove_all(dir);

  const auto plan = interchange::BuildAssemblyImportPlan(
      path, dir.string(), interchange::UpAxis::None);
  REQUIRE(plan.error.empty());
  std::map<std::string, const interchange::PlannedPart*> parts;
  for (const auto& p : plan.parts)
    parts[p.name] = &p;
  REQUIRE(parts.size() == 2);
  REQUIRE(parts.count("Bolt"));
  REQUIRE(parts.count("Plate"));
  // The plate is one part of its two bodies, each named and coloured.
  const interchange::PlannedPart& plate = *parts["Plate"];
  REQUIRE(plate.bodies.size() == 2);
  CHECK(plate.bodies[0].name == "Top");
  CHECK(plate.bodies[1].name == "Bottom");
  size_t palette = static_cast<size_t>(rig.plate);
  const glm::vec3 steel =
      ui::ResolveBodyLook(ui::PartDocById(rig.state, rig.plate)->GetBodies()[0],
                          palette)
          .Color();
  REQUIRE(plate.bodies[0].hasColor);
  CHECK_THAT(plate.bodies[0].color.g, WithinAbs(steel.g, 1.0 / 255));
  REQUIRE(parts["Bolt"]->bodies.size() == 1);
  CHECK(parts["Bolt"]->bodies[0].hasColor);
  // Two bolts per bracket, twice, and Loose; a plate per bracket.
  std::map<std::string, int> placed;
  for (const auto& o : plan.occurrences)
    placed[plan.parts[o.part].name]++;
  CHECK(placed["Bolt"] == 5);
  CHECK(placed["Plate"] == 2);
  CHECK(plan.occurrences.size() == 7);

  // Materialized: one tab per part, the plate's bodies where the plate
  // has them, and the BOM counts what the rig's does.
  rig.state.projectPath = dir.string(); // the sidecars stay out of ~/.local
  const size_t tabsBefore = rig.state.parts.size();
  std::string error;
  REQUIRE(ui::ImportStepAsAssembly(rig.state, path, &error,
                                   interchange::UpAxis::None));
  CHECK(rig.state.parts.size() == tabsBefore + 3); // two parts, an assembly
  std::map<std::string, int> counted;
  for (const ui::BomRow& row : ui::ComputeBom(rig.state).rows)
    counted[row.partName] += row.quantity;
  CHECK(counted == std::map<std::string, int>{{"Bolt", 5}, {"Plate", 2}});
  const Document* back = nullptr;
  for (const auto& slot : rig.state.parts)
    if (slot.name == "Plate" && slot.id != rig.plate)
      back = ui::PartDocById(rig.state, slot.id);
  REQUIRE(back != nullptr);
  REQUIRE(back->GetBodies().size() == 2);
  glm::dvec3 tmin, tmax, bmin, bmax;
  back->GetBodies()[0].shape.GetBoundingBox(tmin, tmax);
  back->GetBodies()[1].shape.GetBoundingBox(bmin, bmax);
  CHECK(back->GetBodies()[0].name == "Top");
  CHECK_THAT(tmin.z - bmin.z, WithinAbs(5.0, 1e-4)); // still 5 mm apart
  CHECK_THAT(back->GetBodies()[0].shape.Volume(), WithinAbs(200.0, 1e-3));
  std::filesystem::remove(path);
  std::filesystem::remove_all(dir);
}

TEST_CASE("a part exports as one named product of its bodies",
          "[step][export]") {
  ui::AppState state = MakeHeadlessState();
  AddBoxPart(
      state, "Plate",
      {{"Top", {0, 0, 0}, {20, 10, 1}}, {"Bottom", {0, 0, -5}, {20, 10, 1}}});
  const std::string path = TempPath("designer_step_plate.step");

  SECTION("every body") {
    const auto counts = ui::ExportStep(state, state.document.get(), -1, path);
    REQUIRE(counts);
    CHECK(counts->bodies == 2);
    const std::shared_ptr<Node> root = ReadStepTree(path);
    CHECK(root->name == "Plate");
    CHECK_FALSE(root->isAssembly);
    REQUIRE(root->bodies.size() == 2);
    CHECK(root->bodies[0].name == "Top");
    CHECK(root->bodies[1].name == "Bottom");
    std::vector<CADShape> leaves;
    REQUIRE(CADKernel::Instance().LoadSTEP(path, leaves));
    CHECK(leaves.size() == 2); // a flat reader saw ONE compound here
  }
  SECTION("one body, by index") {
    const auto counts = ui::ExportStep(state, state.document.get(), 1, path);
    REQUIRE(counts);
    CHECK(counts->bodies == 1);
    const std::shared_ptr<Node> root = ReadStepTree(path);
    CHECK(root->name == "Plate");
    CHECK_FALSE(root->isAssembly);
  }
  SECTION("an index past the bodies is refused") {
    const auto counts = ui::ExportStep(state, state.document.get(), 2, path);
    REQUIRE_FALSE(counts);
    CHECK_THAT(counts.error(), ContainsSubstring("out of range"));
  }
  std::filesystem::remove(path);
}

TEST_CASE("Export on an assembly tab writes STEP and STL, refuses BREP by "
          "name",
          "[step][export][assembly]") {
  Rig rig;
  const std::string step = TempPath("designer_step_export_active.step");
  std::string error;
  const bool exported = ui::ExportActiveDocument(rig.state, step, &error);
  INFO("export error: " << error);
  REQUIRE(exported);
  CHECK(ReadStepTree(step)->name == "Rig");
  std::filesystem::remove(step);

  // STL: every placed body, in the assembly's frame
  // (docs/interchange/README.md#exporting-stl-and-brep).
  const std::string stl = TempPath("designer_step_export_active.stl");
  INFO("stl error: " << error);
  CHECK(ui::ExportActiveDocument(rig.state, stl, &error));
  CHECK(std::filesystem::file_size(stl) > 84);
  std::filesystem::remove(stl);
  CHECK_FALSE(ui::ExportActiveDocument(
      rig.state, TempPath("designer_step_export_active.brep"), &error));
  CHECK_THAT(error, ContainsSubstring("part tab"));
  CHECK_FALSE(ui::ExportActiveDocument(
      rig.state, TempPath("designer_step_export_active.iges"), &error));
  CHECK_THAT(error, ContainsSubstring(".step"));
}

TEST_CASE("visual export colours every occurrence of a part as the screen "
          "does",
          "[step][export][gltf]") {
  Rig rig;
  const std::vector<MeshExport::Item> items =
      ui::BuildVisualExportItems(rig.state);
  std::vector<glm::vec3> bolts, bottoms;
  for (const MeshExport::Item& item : items) {
    if (item.name.ends_with("B1") || item.name.ends_with("B2") ||
        item.name == "Loose")
      bolts.push_back(item.baseColor);
    if (item.name.ends_with("-Bottom"))
      bottoms.push_back(item.baseColor);
  }
  // The appearance override survives (glTF used to drop it)...
  REQUIRE(bolts.size() == 5);
  for (const glm::vec3& c : bolts)
    CHECK(c == rig.red);
  // ...and an unpainted body is one colour in both brackets.
  REQUIRE(bottoms.size() == 2);
  CHECK(bottoms[0] == bottoms[1]);
}

TEST_CASE("a body that is a compound of one solid keeps its name and colour",
          "[step][export]") {
  // Booleans often hand back a compound around a single solid. Pinned
  // because a LOCATED shape does arrive a level down, unnamed and uncoloured
  // (XCAF wraps it in a product of one placed component), and a compound is
  // the next thing a writer might treat the same way.
  auto& k = CADKernel::Instance();
  const CADShape box =
      k.CreateBox(glm::vec3(0.0f), glm::vec3(1.0f, 2.0f, 3.0f));
  CADKernel::StepExportModel model;
  model.parts.push_back(
      {"Lug",
       {{CADShape::CompoundOf({box}), "Lug", glm::vec3(0.2f, 0.4f, 0.6f)}}});
  const std::string path = TempPath("designer_step_compound.step");
  REQUIRE(k.SaveSTEPModel(path, model));
  const std::shared_ptr<Node> root = ReadStepTree(path);
  CHECK(root->name == "Lug");
  CHECK_FALSE(root->isAssembly);
  CheckColor(*root, glm::vec3(0.2f, 0.4f, 0.6f));
  std::filesystem::remove(path);
}

namespace {
// The element name and index of the face of `body` centred at `at`.
std::pair<std::string, int> FaceCentredAt(const Body& body, glm::dvec3 at) {
  int i = 0;
  for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
       ex.Next(), ++i) {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(TopoDS::Face(ex.Current()), props);
    const gp_Pnt c = props.CentreOfMass();
    if (glm::length(glm::dvec3(c.X(), c.Y(), c.Z()) - at) < 1e-6) {
      const std::string* name = body.elementMap.NameOf(i);
      REQUIRE(name != nullptr);
      return {*name, i};
    }
  }
  FAIL("no face centred there");
  return {};
}
} // namespace

TEST_CASE("a face painted apart exports as a colour on that face",
          "[step][export][gltf][appearance]") {
  ui::AppState state = MakeHeadlessState();
  AddBoxPart(state, "Wall", {{"Wall", {0, 0, 0}, {4, 4, 2}}});
  Document& doc = *state.document;
  const auto [top, topIndex] = FaceCentredAt(doc.GetBodies()[0], {2, 2, 2});
  const glm::vec3 red(0.8f, 0.02f, 0.02f);
  Appearance paint;
  paint.color = red;
  doc.GetFeature(0)->SetFaceAppearance(top, paint);
  doc.Regenerate();

  SECTION("STEP: an XCAF colour on the face's sub-shape") {
    const auto model = ui::BuildPartStepModel(doc, "Wall", -1);
    REQUIRE(model.has_value());
    REQUIRE(model->parts.at(0).bodies.at(0).faceColors.size() == 1);
    const std::string path = TempPath("designer_step_face_colour.step");
    REQUIRE(CADKernel::Instance().SaveSTEPModel(path, *model));

    // Read back the way another OCC-based system would: the face that
    // carries a colour of its own is the top, and it is red. The body keeps
    // its own colour, which is not.
    std::scoped_lock exchange(DataExchangeMutex());
    XcafDocument xdoc;
    STEPCAFControl_Reader reader;
    reader.SetColorMode(Standard_True);
    REQUIRE(reader.ReadFile(path.c_str()) == IFSelect_RetDone);
    REQUIRE(reader.Transfer(xdoc));
    Handle(XCAFDoc_ShapeTool) shapes =
        XCAFDoc_DocumentTool::ShapeTool(xdoc->Main());
    Handle(XCAFDoc_ColorTool) colors =
        XCAFDoc_DocumentTool::ColorTool(xdoc->Main());
    TDF_LabelSequence roots;
    shapes->GetFreeShapes(roots);
    REQUIRE(roots.Length() == 1);
    Quantity_Color bodyColour;
    REQUIRE(colors->GetColor(roots.Value(1), XCAFDoc_ColorSurf, bodyColour));
    CHECK(std::abs(bodyColour.Green() - red.g) > 0.1); // the palette's
    int coloured = 0;
    for (TopExp_Explorer ex(shapes->GetShape(roots.Value(1)), TopAbs_FACE);
         ex.More(); ex.Next()) {
      Quantity_Color qc;
      if (!colors->GetColor(ex.Current(), XCAFDoc_ColorSurf, qc))
        continue;
      coloured++;
      GProp_GProps props;
      BRepGProp::SurfaceProperties(TopoDS::Face(ex.Current()), props);
      CHECK_THAT(props.CentreOfMass().Z(), WithinAbs(2.0, 1e-6));
      CHECK_THAT(qc.Red(), WithinAbs(red.r, 1.0 / 255));
      CHECK_THAT(qc.Green(), WithinAbs(red.g, 1.0 / 255));
      CHECK_THAT(qc.Blue(), WithinAbs(red.b, 1.0 / 255));
    }
    CHECK(coloured == 1);
    std::filesystem::remove(path);
  }

  SECTION("glTF: the face is its own primitive, in its own material") {
    const std::vector<MeshExport::Item> items =
        ui::BuildVisualExportItems(state);
    REQUIRE(items.size() == 1);
    REQUIRE(items[0].faces.size() == 1);
    CHECK(items[0].faces[0].face == topIndex);
    const std::string path = TempPath("designer_face_colour.gltf");
    std::string error;
    REQUIRE(MeshExport::SaveVisual(path, items, 0.1, &error));
    const nlohmann::json gltf = nlohmann::json::parse(Slurp(path));
    // Which material is red, and how many primitives draw with it.
    std::set<size_t> redMaterials;
    const auto& mats = gltf.at("materials");
    for (size_t i = 0; i < mats.size(); i++) {
      const auto& f = mats[i].at("pbrMetallicRoughness").at("baseColorFactor");
      if (std::abs(f[0].get<double>() - red.r) < 1e-3 &&
          std::abs(f[1].get<double>() - red.g) < 1e-3)
        redMaterials.insert(i);
    }
    REQUIRE(redMaterials.size() == 1);
    size_t redPrims = 0, otherPrims = 0;
    for (const auto& mesh : gltf.at("meshes"))
      for (const auto& prim : mesh.at("primitives"))
        (redMaterials.count(prim.value("material", size_t(-1))) ? redPrims
                                                                : otherPrims)++;
    CHECK(redPrims == 1);
    CHECK(otherPrims >= 1);
    std::filesystem::remove(path);
    std::filesystem::remove(TempPath("designer_face_colour.bin"));
  }
}

// --- BREP and STL of several bodies -----------------------------------------

namespace {

// The volume a binary STL's triangles enclose, each walled solid counted on
// its own: overlapping closed shells add up.
double StlVolume(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  in.seekg(80);
  uint32_t n = 0;
  in.read(reinterpret_cast<char*>(&n), 4);
  double six = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    float f[12];
    in.read(reinterpret_cast<char*>(f), sizeof f);
    in.ignore(2);
    const glm::dvec3 a(f[3], f[4], f[5]), b(f[6], f[7], f[8]),
        c(f[9], f[10], f[11]);
    six += glm::dot(a, glm::cross(b, c));
  }
  REQUIRE(in.good());
  return six / 6.0;
}

// A ball of radius 5 standing on a 20 x 20 x 10 block at one point, as one
// body of two solids: OpenCASCADE fuses two of these to 5047 mm3, the ball
// counted twice.
void AddBallOnBlock(Document& doc, const std::string& name) {
  const auto add = [&](std::unique_ptr<Feature> f) {
    doc.AddFeature(std::move(f));
    return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  };
  const uint64_t ball = add(
      std::make_unique<SphereFeature>("Ball of " + name, glm::dvec3(0.0), 5.0));
  const uint64_t block = add(std::make_unique<BoxFeature>(
      "Block of " + name, glm::dvec3(-10, -10, -15), 20, 20, 10));
  add(std::make_unique<BooleanFeature>(name, ball, block, BooleanOp::Union));
}

} // namespace

// export_brep of a whole part fused its bodies, unchecked: one file came out
// invalid and one with an 84 mm vertex tolerance, without a word. The file
// holds what the part does, body for body.
TEST_CASE("A BREP export holds every body as it is", "[export][brep]") {
  ui::AppState state = MakeHeadlessState();
  AddBoxPart(state, "Boxes",
             {{"A", {0, 0, 0}, {10, 10, 10}},
              {"Overlaps A", {5, 0, 0}, {10, 10, 12}},
              {"Touches A", {-10, 0, 0}, {10, 10, 14}},
              {"Apart", {100, 0, 0}, {10, 10, 16}}});
  const auto path =
      std::filesystem::temp_directory_path() / "brep-export-bodies.brep";
  const auto r = ui::ExportPartBrep(*state.document, path.string(), -1);
  REQUIRE(r);
  CHECK(r->bodies == 4);
  CHECK(r->valid);
  CHECK(r->warning.empty());
  CADShape back;
  REQUIRE(CADKernel::Instance().LoadBREP(path.string(), back));
  CHECK(Measure::CheckGeometry(back).valid);
  const std::vector<CADShape> solids = back.SplitSolids();
  REQUIRE(solids.size() == 4);
  const double want[] = {1000.0, 1200.0, 1400.0, 1600.0};
  for (size_t i = 0; i < 4; i++)
    CHECK_THAT(solids[i].Volume(), WithinAbs(want[i], 1e-6));
  // File > Export writes the same file.
  std::string error;
  REQUIRE(ui::ExportActiveDocument(state, path.string(), &error));
  REQUIRE(CADKernel::Instance().LoadBREP(path.string(), back));
  CHECK(back.SplitSolids().size() == 4);
  // One body alone is itself.
  REQUIRE(ui::ExportPartBrep(*state.document, path.string(), 1));
  REQUIRE(CADKernel::Instance().LoadBREP(path.string(), back));
  CHECK_THAT(back.Volume(), WithinAbs(1200.0, 1e-6));
  std::filesystem::remove(path);
}

TEST_CASE("A BREP export names a body that is not valid", "[export][brep]") {
  // A box with one face left out, as an import can bring one in.
  ui::AppState state = MakeHeadlessState();
  AddBoxPart(
      state, "Boxes",
      {{"Whole", {0, 0, 0}, {10, 10, 10}}, {"Open", {20, 0, 0}, {10, 10, 10}}});
  const CADShape whole = state.document->GetBodies()[1].shape;
  TopoDS_Shell shell;
  BRep_Builder builder;
  builder.MakeShell(shell);
  int skip = 0;
  for (TopExp_Explorer f(whole.GetShape(), TopAbs_FACE); f.More(); f.Next())
    if (skip++ > 0)
      builder.Add(shell, f.Current());
  TopoDS_Solid open;
  builder.MakeSolid(open);
  builder.Add(open, shell);
  Document doc;
  const auto in =
      std::filesystem::temp_directory_path() / "brep-export-open.brep";
  REQUIRE(CADKernel::Instance().SaveBREP(in.string(), CADShape(open)));
  doc.AddFeature(std::make_unique<ImportFeature>("Open", in.string()));
  REQUIRE(doc.GetBodies().size() == 1);
  const auto path =
      std::filesystem::temp_directory_path() / "brep-export-open-out.brep";
  const auto r = ui::ExportPartBrep(doc, path.string(), -1);
  REQUIRE(r);
  CHECK_FALSE(r->valid);
  CHECK_THAT(r->warning,
             ContainsSubstring("body '" + doc.GetBodies()[0].name + "'"));
  CHECK_THAT(r->warning, ContainsSubstring("free edge"));
  std::filesystem::remove(in);
  std::filesystem::remove(path);
}

// An STL is one solid's skin, so bodies that meet are fused -- and a fuse
// the kernel got wrong was written as if it were right.
TEST_CASE("An STL export writes no fuse the kernel got wrong",
          "[export][stl]") {
  const auto path =
      std::filesystem::temp_directory_path() / "stl-export-fuse.stl";
  {
    ui::AppState state = MakeHeadlessState();
    AddBoxPart(
        state, "Boxes",
        {{"A", {0, 0, 0}, {10, 10, 10}}, {"B", {5, 0, 0}, {10, 10, 10}}});
    const auto r = ui::ExportPartStl(*state.document, path.string(), -1, {});
    REQUIRE(r);
    CHECK(r->warning.empty());
    CHECK(r->shells.watertight);
    CHECK_THAT(StlVolume(path), WithinAbs(1500.0, 1e-3)); // one skin
  }
  {
    // A ball and the same ball less a cylinder beside its middle: the
    // kernel's fuse keeps both or neither (docs/known-bugs.md).
    Document doc;
    const auto add = [&](std::unique_ptr<Feature> f) {
      doc.AddFeature(std::move(f));
      return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    };
    add(std::make_unique<SphereFeature>("Ball", glm::dvec3(10, 0, 15), 10.0));
    const uint64_t other = add(
        std::make_unique<SphereFeature>("Bored", glm::dvec3(10, 0, 15), 10.0));
    const uint64_t bore = add(std::make_unique<CylinderFeature>(
        "Bore", glm::dvec3(10, 5, 0), glm::dvec3(0, 0, 1), 5.0, 10.0));
    add(std::make_unique<BooleanFeature>("Bored", other, bore,
                                         BooleanOp::Subtract));
    REQUIRE(doc.GetBodies().size() == 2);
    double both = 0.0;
    for (const Body& b : doc.GetBodies())
      both += b.shape.Volume();
    const auto r = ui::ExportPartStl(doc, path.string(), -1, 0.01);
    REQUIRE(r);
    // Each body whole, and the reply says which were not fused and why.
    CHECK_THAT(r->warning, ContainsSubstring("bodies 'Ball', 'Bored'"));
    CHECK(r->shells.watertight);
    CHECK_THAT(StlVolume(path), WithinRel(both, 1e-2));
  }
  {
    // A ball standing on a block, and a copy of the pair: their fuse is
    // the pair once, since a union leaves no point of touch in the block's
    // face
    // (docs/modeling/README.md#two-shells-that-touch-keep-nothing-of-each-other).
    Document doc;
    AddBallOnBlock(doc, "Pair");
    AddBallOnBlock(doc, "Copy");
    REQUIRE(doc.GetBodies().size() == 2);
    const double ball = 4.0 / 3.0 * M_PI * 125.0;
    for (const Body& b : doc.GetBodies())
      CHECK_THAT(b.shape.Volume(), WithinAbs(4000.0 + ball, 1e-6));
    const auto r = ui::ExportPartStl(doc, path.string(), -1, 0.01);
    REQUIRE(r);
    CHECK(r->warning.empty());
    CHECK(r->shells.watertight);
    CHECK_THAT(StlVolume(path), WithinAbs(4000.0 + ball, 4.0));
  }
  std::filesystem::remove(path);
}

// Bodies whose boxes overlap and which do not touch -- gears meshing 0.1 mm
// apart -- are not fused: a planetary's five pieces spent 10 s in the
// kernel's intersection of every face against every other, to write five
// shells. Told apart on their triangles at the export's chord.
TEST_CASE("An STL export fuses no bodies that do not meet", "[export][stl]") {
  const auto path =
      std::filesystem::temp_directory_path() / "stl-export-apart.stl";
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 10, 10, 10));
  // its box overlaps the block's; the ball is 0.7 mm off its corner
  doc.AddFeature(
      std::make_unique<SphereFeature>("Ball", glm::dvec3(13.0), 4.5));
  REQUIRE(doc.GetBodies().size() == 2);
  const OverlapWork before = OverlapWorkOnThisThread();
  const auto r = ui::ExportPartStl(doc, path.string(), -1, 0.01);
  REQUIRE(r);
  CHECK(r->warning.empty());
  CHECK(r->shells.watertight);
  CHECK(r->shells.shells == 2);
  CHECK(OverlapWorkOnThisThread().pairs == before.pairs); // no fuse checked
  const double ball = 4.0 / 3.0 * M_PI * 4.5 * 4.5 * 4.5;
  CHECK_THAT(StlVolume(path), WithinAbs(1000.0 + ball, 4.0));

  // Moved onto the corner, they meet and are fused: one skin.
  Document touching;
  touching.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 10, 10, 10));
  touching.AddFeature(
      std::make_unique<SphereFeature>("Ball", glm::dvec3(12.0), 4.5));
  const auto fused = ui::ExportPartStl(touching, path.string(), -1, 0.01);
  REQUIRE(fused);
  CHECK(fused->warning.empty());
  CHECK(fused->shells.shells == 1);
  std::filesystem::remove(path);
}

// ---- Semantic PMI (docs/interchange/README.md#pmi) -------------------------
namespace {

// A 60 x 40 x 20 block with a Ø20 bore down Z through its middle: the
// fixture the PMI cases write and read back.
struct PmiBlock {
  uint64_t slot = 0;
  ElementRef bore, left, right, bottom, top;
};

ElementRef FaceRefCentredAt(const Document& doc, glm::dvec3 at) {
  const Body& body = doc.GetBodies().at(0);
  const auto [name, index] = FaceCentredAt(body, at);
  (void)index;
  return ElementRef{body.createdBy, name};
}

PmiBlock AddPmiBlock(ui::AppState& state, const std::string& name) {
  PmiBlock out;
  ui::AddPart(state, name);
  Document& doc = *state.document;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0, 0, 0), 60, 40, 20));
  const uint64_t block = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::dvec3(30, 20, -5), glm::dvec3(0, 0, 1), 10.0, 30.0));
  const uint64_t bore = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<BooleanFeature>("Drilled", block, bore,
                                                  BooleanOp::Subtract));
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);
  out.slot = state.parts[state.activePart].id;
  out.bore = FaceRefCentredAt(doc, {30, 20, 10});
  out.left = FaceRefCentredAt(doc, {0, 20, 10});
  out.right = FaceRefCentredAt(doc, {60, 20, 10});
  out.bottom = FaceRefCentredAt(doc, {30, 20, 0});
  out.top = FaceRefCentredAt(doc, {30, 20, 20});
  return out;
}

// The GD&T the plan names: a Ø20 H7 bore, the 60 mm length +0.05/-0.02,
// datum features A (bottom) and B (left), flatness 0.05 on A's face and a
// Ø0.1 (M) position on the bore to A|B.
void AddPmi(Document& doc, const PmiBlock& b) {
  Tolerance h7;
  h7.ref = b.bore;
  h7.isoClass = "H7";
  doc.SetTolerance(h7);
  Tolerance length;
  length.ref = b.left;
  length.ref2 = b.right;
  length.lower = -0.02;
  length.upper = 0.05;
  doc.SetTolerance(length);
  DatumFeature a{0, "A", b.bottom};
  REQUIRE(doc.CheckDatumFeature(a).empty());
  doc.SetDatumFeature(a);
  DatumFeature bb{0, "B", b.left};
  doc.SetDatumFeature(bb);
  GeometricTolerance flat;
  flat.refs = {b.bottom};
  flat.fcf.symbol = GeoSymbol::Flatness;
  flat.fcf.tolerance = 0.05;
  REQUIRE(doc.CheckGeometricTolerance(flat).empty());
  doc.SetGeometricTolerance(flat);
  GeometricTolerance pos;
  pos.refs = {b.bore};
  pos.fcf.symbol = GeoSymbol::Position;
  pos.fcf.tolerance = 0.1;
  pos.fcf.diameterZone = true;
  pos.fcf.modifier = MaterialModifier::Mmc;
  pos.fcf.datums = {"A", "B"};
  REQUIRE(doc.CheckGeometricTolerance(pos).empty());
  doc.SetGeometricTolerance(pos);
}

// A face read back, by its centre and area.
struct FaceSeen {
  glm::dvec3 centre{0.0};
  double area = 0.0;
};
FaceSeen Seen(const TopoDS_Shape& s) {
  GProp_GProps props;
  BRepGProp::SurfaceProperties(s, props);
  const gp_Pnt c = props.CentreOfMass();
  return {{c.X(), c.Y(), c.Z()}, props.Mass()};
}

// XCAFDoc_DimTolTool's queries read their label alone; they are asked of an
// object because only OpenCASCADE 7.9 has them static.
std::vector<FaceSeen> RefFaces(const TDF_Label& object, bool second = false) {
  TDF_LabelSequence first, other;
  std::vector<FaceSeen> out;
  if (!XCAFDoc_DimTolTool().GetRefShapeLabel(object, first, other))
    return out;
  for (const TDF_Label& l : second ? other : first)
    out.push_back(Seen(XCAFDoc_ShapeTool::GetShape(l)));
  return out;
}

bool IsFace(const std::vector<FaceSeen>& faces, glm::dvec3 centre,
            double area) {
  return faces.size() == 1 && glm::length(faces[0].centre - centre) < 1e-6 &&
         std::abs(faces[0].area - area) < 1e-6 * area;
}

// The header's FILE_SCHEMA entry, which runs over several lines.
std::string HeaderSchema(const std::string& path) {
  std::ifstream in(path);
  const std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  const size_t at = text.find("FILE_SCHEMA");
  if (at == std::string::npos)
    return {};
  return text.substr(at, text.find(';', at) - at);
}

} // namespace

TEST_CASE("a part's GD&T exports as semantic PMI on its faces",
          "[step][export][pmi]") {
  ui::AppState state = MakeHeadlessState();
  const PmiBlock b = AddPmiBlock(state, "Block");
  Document& doc = *state.document;
  AddPmi(doc, b);
  const uint64_t version = doc.Version();

  const std::string path = TempPath("designer_step_pmi.step");
  const auto counts = ui::ExportStep(state, &doc, -1, path);
  REQUIRE(counts);
  CHECK(counts->schema == "AP242");
  CHECK(counts->datums == 2);
  CHECK(counts->dimensions == 2);
  CHECK(counts->tolerances == 2);
  CHECK(counts->notWritten.empty());
  CHECK_THAT(HeaderSchema(path), ContainsSubstring("AP242"));
  CHECK(doc.Version() == version);
  // The class as the file states it: H, a hole, grade 7 -- not the "9"
  // OpenCASCADE's writer puts there for XCAF's IT7 (CADKernel.cpp,
  // XcafGrade).
  CHECK_THAT(Slurp(path), ContainsSubstring("LIMITS_AND_FITS('H','hole','7'"));

  // Read back the way another OCC-based system would, with GD&T on.
  std::scoped_lock exchange(DataExchangeMutex());
  XcafDocument xdoc;
  STEPCAFControl_Reader reader;
  reader.SetGDTMode(Standard_True);
  REQUIRE(reader.ReadFile(path.c_str()) == IFSelect_RetDone);
  REQUIRE(reader.Transfer(xdoc));
  Handle(XCAFDoc_DimTolTool) dimTol =
      XCAFDoc_DocumentTool::DimTolTool(xdoc->Main());

  // Faces by centre and area: the bore Ø20 x 20 deep, the bottom 60 x 40
  // less the bore, the two ends 40 x 20.
  const double boreArea = std::numbers::pi * 20.0 * 20.0;
  const double bottomArea = 60.0 * 40.0 - std::numbers::pi * 100.0;
  const double endArea = 40.0 * 20.0;
  const glm::dvec3 boreCentre{30, 20, 10};

  TDF_LabelSequence dims;
  dimTol->GetDimensionLabels(dims);
  REQUIRE(dims.Length() == 2);
  int diameters = 0, distances = 0;
  for (const TDF_Label& l : dims) {
    Handle(XCAFDoc_Dimension) attr;
    REQUIRE(l.FindAttribute(XCAFDoc_Dimension::GetID(), attr));
    const Handle(XCAFDimTolObjects_DimensionObject) obj = attr->GetObject();
    REQUIRE_FALSE(obj.IsNull());
    if (obj->GetType() == XCAFDimTolObjects_DimensionType_Size_Diameter) {
      diameters++;
      CHECK_THAT(obj->GetValue(), WithinAbs(20.0, 1e-9));
      Standard_Boolean hole = Standard_False;
      XCAFDimTolObjects_DimensionFormVariance variance;
      XCAFDimTolObjects_DimensionGrade grade;
      REQUIRE(obj->GetClassOfTolerance(hole, variance, grade));
      CHECK(hole);
      CHECK(variance == XCAFDimTolObjects_DimensionFormVariance_H);
      CHECK(grade == XCAFDimTolObjects_DimensionGrade_IT7);
      CHECK(IsFace(RefFaces(l), boreCentre, boreArea));
    } else {
      distances++;
      CHECK(obj->GetType() ==
            XCAFDimTolObjects_DimensionType_Location_LinearDistance);
      CHECK_THAT(obj->GetValue(), WithinAbs(60.0, 1e-9));
      REQUIRE(obj->IsDimWithPlusMinusTolerance());
      CHECK_THAT(obj->GetUpperTolValue(), WithinAbs(0.05, 1e-9));
      CHECK_THAT(obj->GetLowerTolValue(), WithinAbs(0.02, 1e-9));
      CHECK(IsFace(RefFaces(l), {0, 20, 10}, endArea));
      CHECK(IsFace(RefFaces(l, true), {60, 20, 10}, endArea));
    }
  }
  CHECK(diameters == 1);
  CHECK(distances == 1);

  // Datums A and B, each on its face.
  TDF_LabelSequence datums;
  dimTol->GetDatumLabels(datums);
  std::map<std::string, std::vector<FaceSeen>> datumFaces;
  for (const TDF_Label& l : datums) {
    Handle(XCAFDoc_Datum) attr;
    REQUIRE(l.FindAttribute(XCAFDoc_Datum::GetID(), attr));
    const std::string name = attr->GetObject()->GetName()->ToCString();
    const auto faces = RefFaces(l);
    if (!faces.empty())
      datumFaces[name] = faces;
  }
  REQUIRE(datumFaces.size() == 2);
  CHECK(IsFace(datumFaces["A"], {30, 20, 0}, bottomArea));
  CHECK(IsFace(datumFaces["B"], {0, 20, 10}, endArea));

  // Flatness 0.05 on A's face; a Ø0.1 (M) position on the bore to A|B.
  TDF_LabelSequence tols;
  dimTol->GetGeomToleranceLabels(tols);
  REQUIRE(tols.Length() == 2);
  int flat = 0, pos = 0;
  for (const TDF_Label& l : tols) {
    Handle(XCAFDoc_GeomTolerance) attr;
    REQUIRE(l.FindAttribute(XCAFDoc_GeomTolerance::GetID(), attr));
    const Handle(XCAFDimTolObjects_GeomToleranceObject) obj = attr->GetObject();
    if (obj->GetType() == XCAFDimTolObjects_GeomToleranceType_Flatness) {
      flat++;
      CHECK_THAT(obj->GetValue(), WithinAbs(0.05, 1e-9));
      CHECK(IsFace(RefFaces(l), {30, 20, 0}, bottomArea));
      TDF_LabelSequence on;
      XCAFDoc_DimTolTool().GetDatumWithObjectOfTolerLabels(l, on);
      CHECK(on.IsEmpty());
    } else {
      pos++;
      CHECK(obj->GetType() == XCAFDimTolObjects_GeomToleranceType_Position);
      CHECK_THAT(obj->GetValue(), WithinAbs(0.1, 1e-9));
      CHECK(obj->GetTypeOfValue() ==
            XCAFDimTolObjects_GeomToleranceTypeValue_Diameter);
      CHECK(obj->GetMaterialRequirementModifier() ==
            XCAFDimTolObjects_GeomToleranceMatReqModif_M);
      CHECK(IsFace(RefFaces(l), boreCentre, boreArea));
      // Its datums in order, primary first.
      TDF_LabelSequence on;
      XCAFDoc_DimTolTool().GetDatumWithObjectOfTolerLabels(l, on);
      std::map<int, std::string> byPosition;
      for (const TDF_Label& d : on) {
        Handle(XCAFDoc_Datum) da;
        REQUIRE(d.FindAttribute(XCAFDoc_Datum::GetID(), da));
        byPosition[da->GetObject()->GetPosition()] =
            da->GetObject()->GetName()->ToCString();
      }
      CHECK(byPosition == std::map<int, std::string>{{1, "A"}, {2, "B"}});
    }
  }
  CHECK(flat == 1);
  CHECK(pos == 1);
  std::filesystem::remove(path);
}

TEST_CASE("a STEP export with no PMI, or pmi off, is the file it was",
          "[step][export][pmi]") {
  ui::AppState state = MakeHeadlessState();
  const PmiBlock b = AddPmiBlock(state, "Block");
  Document& doc = *state.document;

  const std::string plain = TempPath("designer_step_pmi_none.step");
  auto counts = ui::ExportStep(state, &doc, -1, plain);
  REQUIRE(counts);
  CHECK(counts->schema == "AP214");
  CHECK(counts->datums + counts->dimensions + counts->tolerances == 0);
  CHECK_THAT(HeaderSchema(plain), !ContainsSubstring("AP242"));

  AddPmi(doc, b);
  const std::string off = TempPath("designer_step_pmi_off.step");
  counts = ui::ExportStep(state, &doc, -1, off, /*pmi=*/false);
  REQUIRE(counts);
  CHECK(counts->schema == "AP214");
  CHECK(counts->datums + counts->dimensions + counts->tolerances == 0);
  CHECK(counts->notWritten.empty());
  CHECK(HeaderSchema(off) == HeaderSchema(plain));
  {
    std::scoped_lock exchange(DataExchangeMutex());
    XcafDocument xdoc;
    STEPCAFControl_Reader reader;
    reader.SetGDTMode(Standard_True);
    REQUIRE(reader.ReadFile(off.c_str()) == IFSelect_RetDone);
    REQUIRE(reader.Transfer(xdoc));
    TDF_LabelSequence any;
    XCAFDoc_DocumentTool::DimTolTool(xdoc->Main())->GetDimensionLabels(any);
    CHECK(any.IsEmpty());
  }
  std::filesystem::remove(plain);
  std::filesystem::remove(off);
}

TEST_CASE("an assembly writes PMI once per part product, and says what it "
          "left out",
          "[step][export][pmi][assembly]") {
  ui::AppState state = MakeHeadlessState();
  const PmiBlock b = AddPmiBlock(state, "Block");
  Document& doc = *state.document;
  AddPmi(doc, b);
  // A printed press, and a tolerance whose face is gone.
  Tolerance press;
  press.ref = b.top;
  press.printedPress = true;
  const uint64_t pressId = doc.SetTolerance(press).id;
  Tolerance dangling;
  dangling.ref = ElementRef{b.bore.featureId, "no-such-face"};
  dangling.lower = -0.1;
  dangling.upper = 0.1;
  const uint64_t danglingId = doc.SetTolerance(dangling).id;

  ui::AddAssembly(state, "Pair");
  state.assembly->AddOccurrence(
      Place("One", b.slot, OccurrenceRef::Part, {0, 0, 0}));
  state.assembly->AddOccurrence(
      Place("Two", b.slot, OccurrenceRef::Part, {100, 0, 0}));

  const std::string path = TempPath("designer_step_pmi_pair.step");
  auto counts = ui::ExportStep(state, nullptr, -1, path);
  REQUIRE(counts);
  CHECK(counts->products == 1);
  CHECK(counts->instances == 2);
  // One set of objects, on the part product, placed twice.
  CHECK(counts->datums == 2);
  CHECK(counts->dimensions == 2);
  CHECK(counts->tolerances == 2);
  std::map<uint64_t, std::string> why;
  for (const auto& nw : counts->notWritten)
    why[nw.id] = nw.why;
  REQUIRE(why.size() == 2);
  CHECK_THAT(why[pressId], ContainsSubstring("printed press"));
  CHECK_THAT(why[danglingId], ContainsSubstring("no longer resolves"));
  {
    std::scoped_lock exchange(DataExchangeMutex());
    XcafDocument xdoc;
    STEPCAFControl_Reader reader;
    reader.SetGDTMode(Standard_True);
    REQUIRE(reader.ReadFile(path.c_str()) == IFSelect_RetDone);
    REQUIRE(reader.Transfer(xdoc));
    Handle(XCAFDoc_DimTolTool) dimTol =
        XCAFDoc_DocumentTool::DimTolTool(xdoc->Main());
    TDF_LabelSequence dims, tols;
    dimTol->GetDimensionLabels(dims);
    dimTol->GetGeomToleranceLabels(tols);
    CHECK(dims.Length() == 2);
    CHECK(tols.Length() == 2);
  }

  // A mirrored placement is a product of its own whose faces were remade:
  // its PMI is listed, not written; the as-modelled product keeps its own.
  Occurrence mirrored =
      Place("Three", b.slot, OccurrenceRef::Part, {0, 100, 0});
  mirrored.mirror = true;
  state.assembly->AddOccurrence(mirrored);
  counts = ui::ExportStep(state, nullptr, -1, path);
  REQUIRE(counts);
  CHECK(counts->products == 2);
  CHECK(counts->datums == 2);
  CHECK(counts->tolerances == 2);
  size_t mirroredRows = 0;
  for (const auto& nw : counts->notWritten)
    if (nw.why.find("a mirrored placement") != std::string::npos)
      mirroredRows++;
  CHECK(mirroredRows == 6); // its two datums, two dimensions, two frames
  std::filesystem::remove(path);
}
