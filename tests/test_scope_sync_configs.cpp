// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A project variable read only where nothing on the part's ACTIVE result
// reads it -- a configuration's override, a study's load -- still reaches
// everything that evaluates the part that way
// (docs/variables/README.md#editing-a-project-variable): an occurrence
// placed in the configuration, a Derived copy of it, a drawing view of it,
// a study on it, and the reference frames an assembly draws from it.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Configuration.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/DerivedFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"
#include "core/fem/FemSolver.h" // StudyRuntime
#include "core/fem/SimDocument.h"
#include "core/fem/SimStudy.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/RendererSync.h"
#include "ui/SceneOverlays.h"
#include "ui/SimRunActions.h"
#include "ui/VariableActions.h"

#include <memory>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

ui::AppState MakeState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Block");
  return state;
}

void Wire(ui::AppState& state, Document& doc) {
  doc.SetProjectSymbols(&state.projectSymbols);
  doc.SetProjectParameters(&state.projectParameters);
}

// A 4 x 2 rectangle extruded `distanceExpr` deep: 8 * depth mm^3.
void AddBlock(Document& doc, const std::string& distanceExpr) {
  auto sk =
      std::make_unique<SketchFeature>("Sketch", SketchPlane(PlaneType::XY));
  const glm::vec2 a{0, 0}, b{4, 0}, c{4, 2}, d{0, 2};
  sk->AddEntity(sketch::Line{a, b});
  sk->AddEntity(sketch::Line{b, c});
  sk->AddEntity(sketch::Line{c, d});
  sk->AddEntity(sketch::Line{d, a});
  doc.AddFeature(std::move(sk));
  const uint64_t sketchId = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  auto ext = std::make_unique<ExtrudeFeature>("Extrude", sketchId, 1.0,
                                              ExtrudeMode::NewBody);
  ext->distance.expr = distanceExpr;
  doc.AddFeature(std::move(ext));
  REQUIRE(doc.Regenerate());
}

double Matter(const Document& doc) {
  double v = 0.0;
  for (const Body& b : doc.GetBodies())
    if (!b.reference)
      v += b.shape.Volume();
  return v;
}

// Adds configuration `name` overriding `param` with `expr`; returns its id.
uint64_t AddOverride(Document& doc, const std::string& name,
                     const std::string& param, const std::string& expr) {
  Configuration cfg = doc.AddConfiguration(name);
  cfg.parameterOverrides = {{param, expr}};
  REQUIRE(doc.ReplaceConfiguration(cfg));
  return cfg.id;
}

} // namespace

TEST_CASE("A variable only a configuration's override reads reaches what "
          "places, copies and draws that configuration",
          "[variables][configurations][assembly][derived][drawing]") {
  ui::AppState state = MakeState();
  REQUIRE(ui::SetProjectVariable(state, "h", "10", ""));
  REQUIRE(ui::SetProjectVariable(state, "k", "20", ""));
  const uint64_t blockId = state.parts[0].id;
  Document& block = *ui::SlotDoc(state, 0);
  Wire(state, block);
  AddBlock(block, "h");
  // Base reads h (10 deep); "Tall" reads k through its override of h.
  const uint64_t tall = AddOverride(block, "Tall", "h", "k");
  REQUIRE(block.ActiveConfiguration() == 0);
  REQUIRE_THAT(Matter(block), WithinRel(80.0, 1e-9));

  // A Derived copy of the tall block in another part.
  const size_t copyIdx = ui::AddPart(state, "Copy");
  ui::SetActivePart(state, copyIdx);
  {
    auto d = std::make_unique<DerivedFeature>("Tall copy", 0);
    d->sourceConfiguration = tall;
    d->reference = false; // a body of this part: it has matter
    ui::DerivedSource from;
    from.slotId = blockId;
    REQUIRE(ui::PointDerivedAt(state, *d, from).empty());
    REQUIRE(state.commands->Execute(
        std::make_unique<AddFeatureCommand>(std::move(d)), *state.document));
  }
  const auto copyMatter = [&] { return Matter(*ui::SlotDoc(state, copyIdx)); };
  REQUIRE_THAT(copyMatter(), WithinRel(160.0, 1e-9));

  // An assembly placing it tall.
  const size_t asmIdx = ui::AddAssembly(state, "Asm");
  {
    Occurrence occ;
    occ.name = "Tall";
    occ.partId = blockId;
    occ.configurationId = tall;
    occ.fixed = true;
    ui::SlotAssembly(state, asmIdx)->AddOccurrence(occ);
  }
  const auto placedMatter = [&] {
    ui::SetActivePart(state, asmIdx);
    double v = 0.0;
    for (const assembly::FlatInstance& inst : ui::FlattenActiveAssembly(state))
      if (inst.part != nullptr)
        v += Matter(*inst.part);
    return v;
  };
  REQUIRE_THAT(placedMatter(), WithinRel(160.0, 1e-9));

  // A drawing with a view of it tall.
  const size_t dwgIdx = ui::AddDrawing(state, "Sheet");
  uint64_t viewId = 0;
  {
    DrawingView v;
    v.name = "Front";
    v.sourceDocId = blockId;
    v.configuration = tall;
    viewId = ui::SlotDrawing(state, dwgIdx)->AddView(v);
  }
  const auto viewSize = [&] {
    ui::SetActivePart(state, dwgIdx);
    ui::UpdateDrawingRendersNow(state);
    const drawing::SheetView& sv = state.drawingRenders.at(viewId);
    REQUIRE(sv.hasGeometry);
    return sv.bboxMax - sv.bboxMin;
  };
  const glm::dvec2 before = viewSize();

  const uint64_t version = block.Version();
  REQUIRE(ui::SetProjectVariable(state, "k", "30", ""));
  // The active result did not move; what "Tall" builds did.
  CHECK_THAT(Matter(block), WithinRel(80.0, 1e-9));
  CHECK(block.Version() != version);
  CHECK_THAT(placedMatter(), WithinRel(240.0, 1e-9));
  CHECK_THAT(copyMatter(), WithinRel(240.0, 1e-9));
  const glm::dvec2 after = viewSize();
  // 20 deep and then 30: the view grows by the half of it.
  CHECK(std::max(after.x, after.y) > std::max(before.x, before.y) + 1.0);

  // A variable nothing reads moves none of it.
  const uint64_t settled = block.Version();
  REQUIRE(ui::SetProjectVariable(state, "unread", "1", ""));
  CHECK(block.Version() == settled);
  // ...nor does one the override reads through max() without changing.
  REQUIRE(ui::SetProjectVariable(state, "low", "1", ""));
  Configuration c = *block.FindConfiguration(tall);
  c.parameterOverrides = {{"h", "max(k, low)"}};
  REQUIRE(block.ReplaceConfiguration(c));
  ui::SyncProjectScope(state);
  const uint64_t steady = block.Version();
  REQUIRE(ui::SetProjectVariable(state, "low", "2", ""));
  CHECK(block.Version() == steady);
}

TEST_CASE("A variable only a study reads makes its stored result stale on a "
          "configured subject and behind a geometry step",
          "[variables][configurations][fem]") {
  for (const bool configured : {true, false}) {
    DYNAMIC_SECTION((configured ? "in a configuration" : "a geometry step")) {
      ui::AppState state = MakeState();
      REQUIRE(ui::SetProjectVariable(state, "F", "500", ""));
      const uint64_t partId = state.parts[0].id;
      Document& part = *ui::SlotDoc(state, 0);
      Wire(state, part);
      part.AddFeature(std::make_unique<BoxFeature>("Bar", glm::vec3(0), 80.0f,
                                                   10.0f, 10.0f));
      part.AddFeature(std::make_unique<BoxFeature>("Lug", glm::vec3(0, 0, 10),
                                                   5.0f, 5.0f, 5.0f));
      REQUIRE(part.Regenerate());
      const uint64_t lug = part.GetFeature(1)->GetId();
      uint64_t cfg = 0;
      if (configured) {
        // A configuration that is not active, its own number untouched by F.
        Configuration c = part.AddConfiguration("Variant");
        cfg = c.id;
      }
      const uint64_t cb = part.GetBodies()[0].createdBy;
      const auto face = [cb](int i) {
        return ElementRef{cb, std::to_string(cb) + "/face" + std::to_string(i)};
      };
      fem::SimDocument made;
      made.SetSubject({fem::SubjectKind::Part, partId, cfg, "Block"});
      if (!configured) {
        fem::SimGeometry g;
        g.suppressed.push_back({0, lug});
        made.SetGeometry(g);
      }
      fem::Study s;
      s.name = "Bend";
      fem::Load fixed;
      fixed.type = fem::LoadType::Fixed;
      fixed.face = face(0);
      s.loads.push_back(fixed);
      fem::Load force;
      force.type = fem::LoadType::Force;
      force.face = face(1);
      force.magnitude.expr = "F";
      force.direction = glm::dvec3(0, 0, -1);
      s.loads.push_back(force);
      const uint64_t studyId = made.AddStudy(s.name).id;
      s.id = studyId;
      REQUIRE(made.ReplaceStudy(s));
      const size_t simIdx = ui::AddSimulation(state, "Sim", std::move(made));
      const uint64_t simSlot = state.parts[simIdx].id;
      ui::SetActivePart(state, 0);

      // A result as a run stores one: the inputs' hash and the subject's
      // stamps now.
      fem::SimDocument* sim = ui::SimBySlotId(state, simSlot);
      REQUIRE(sim != nullptr);
      {
        const fem::SimContext ctx = ui::SimContextFor(state, *sim);
        fem::StudyRuntime rt;
        rt.inputHash = fem::SimStudyInputKey(ctx, studyId);
        REQUIRE(rt.inputHash != 0);
        rt.solvedPartVersions = ctx.subjectStamps;
        sim->StoreStudyResults(studyId, std::move(rt));
      }
      REQUIRE_FALSE(ui::SimStudyStale(state, *sim, studyId));

      const uint64_t version = part.Version();
      REQUIRE(ui::SetProjectVariable(state, "F", "800", ""));
      CHECK(part.Version() == version); // the part reads nothing of it
      sim = ui::SimBySlotId(state, simSlot);
      CHECK(ui::SimStudyStale(state, *sim, studyId));
      // Set back, the stored result is the answer again.
      REQUIRE(ui::SetProjectVariable(state, "F", "500", ""));
      sim = ui::SimBySlotId(state, simSlot);
      CHECK_FALSE(ui::SimStudyStale(state, *sim, studyId));
    }
  }
}

TEST_CASE("Reference frames drawn from a configured placement follow an edit "
          "to that configuration",
          "[variables][configurations][assembly]") {
  ui::AppState state = MakeState();
  const uint64_t partId = state.parts[0].id;
  Document& part = *ui::SlotDoc(state, 0);
  Wire(state, part);
  REQUIRE(part.SetParameter("fx", "5"));
  {
    auto fr = std::make_unique<FrameFeature>("Mount", FrameKind::Explicit);
    fr->originExpr[0] = "fx";
    part.AddFeature(std::move(fr));
  }
  REQUIRE(part.Regenerate());
  part.SetReference(true);
  const uint64_t shifted = AddOverride(part, "Shifted", "fx", "50");

  const size_t asmIdx = ui::AddAssembly(state, "Asm");
  {
    Occurrence occ;
    occ.name = "Shifted";
    occ.partId = partId;
    occ.configurationId = shifted;
    occ.fixed = true;
    ui::SlotAssembly(state, asmIdx)->AddOccurrence(occ);
  }
  ui::SetActivePart(state, asmIdx);
  state.showReferenceGeometry = true;
  state.suppressReferenceGeometry = false;
  const auto originX = [&] {
    const std::vector<ui::FrameTriadInfo> triads =
        ui::VisibleFrameTriads(state);
    REQUIRE(triads.size() == 1);
    return triads[0].worldFrame[3].x;
  };
  CHECK_THAT(originX(), WithinAbs(50.0, 1e-9));

  // The configuration edited behind the assembly: its copy is replaced, and
  // no version the triads' memo read moved.
  Configuration c = *part.FindConfiguration(shifted);
  c.parameterOverrides = {{"fx", "70"}};
  REQUIRE(part.ReplaceConfiguration(c));
  CHECK_THAT(originX(), WithinAbs(70.0, 1e-9));
}
