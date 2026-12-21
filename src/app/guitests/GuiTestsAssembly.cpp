// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "IconsFontAwesome6.h"
#include "app/guitests/GuiTestsCommon.h"
#include "common/ChildProcess.h" // proc::CurrentPid (a temp dir of its own)
#include "core/Angles.h"
#include "core/Command.h"
#include "core/Measure.h"
#include "core/PatternMate.h"
#include "core/PrintAllowance.h"
#include "core/Spring.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "ui/AppActionsInternal.h" // PartRenderCacheStore (the resync cache)
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"
#include "ui/AssemblyCutTool.h"
#include "ui/AttachTool.h"
#include "ui/BackgroundJobs.h"
#include "ui/CreateActions.h"
#include "ui/DerivedActions.h" // PointPatternAt
#include "ui/DocumentSlots.h"
#include "ui/FeatureBuildJob.h" // AnyFeatureBuildPending
#include "ui/FlexibleActions.h"
#include "ui/JointTool.h"
#include "ui/MotionActions.h"
#include "ui/PatternMateActions.h"
#include "ui/ProjectActions.h" // SaveProject, OpenProject
#include "ui/ReactionActions.h"
#include "ui/RendererSync.h" // ProjectionPending, SyncRenderersToDocument
#include "ui/SelectionPipeline.h"
#include "ui/SequencePlayback.h"
#include "ui/SpringActions.h"
#include "ui/ViewActions.h"

#include "core/Literals.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteSprings.h"
#include "render/MeshRenderer.h"   // InstanceHighlightRanges (the step's)
#include "render/SketchRenderer.h" // PrimVertex (the reaction arrows)
#include "render/StockRenderer.h"  // Viewport(): what the last frame drew into
#include "thirdparty/stb_image.h"
#include "ui/ImportJob.h"
#include "ui/VariableActions.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>

// Assembly GUI tests, carved out of the single 8,036-line RegisterGuiTests.
//
// Test names and categories are UNCHANGED: tools/gui-tests-xvfb.sh builds its
// shard partition from the binary's own --gui-test-list and asserts every
// listed test ran, so a case renamed or lost in the split fails the runner
// loudly instead of silently disappearing.
namespace {
// The active assembly's joint mates
// (docs/assemblies/README.md#joints-and-attachment).
std::vector<const Mate*> JointMates() {
  std::vector<const Mate*> out;
  for (const Mate& m : s_App->assembly->GetMates())
    if (m.joint)
      out.push_back(&m);
  return out;
}

// An assembly with a fixed housing and `n` occurrences each on a revolute
// to it, plus (when `planet`) one more on a revolute to the third — the
// carrier. Returns the mate ids, in order (the planet's last).
std::vector<uint64_t> RelationRig(ImGuiTestContext* ctx, int n, bool planet) {
  ctx->SetRef("//##MainMenuBar");
  AddFixtureBox(ctx);
  ctx->Yield();
  const size_t asmIdx = ui::AddAssembly(*s_App, "Geared");
  ui::SetActivePart(*s_App, asmIdx);
  const auto place = [](const char* name, bool fixed) {
    Occurrence o;
    o.name = name;
    o.partId = s_App->parts[0].id;
    o.fixed = fixed;
    return s_App->assembly->AddOccurrence(o);
  };
  const auto revolute = [](uint64_t a, uint64_t b) {
    Mate m;
    m.type = MateType::Revolute;
    m.a.occurrenceId = a;
    m.a.anchor.origin = true;
    m.b.occurrenceId = b;
    m.b.anchor.origin = true;
    m.flipped = false;
    return s_App->assembly->AddMate(m);
  };
  const uint64_t housing = place("Housing", true);
  std::vector<uint64_t> occs, mates;
  for (int i = 0; i < n; i++) {
    occs.push_back(place(("Wheel " + std::to_string(i + 1)).c_str(), false));
    mates.push_back(revolute(housing, occs.back()));
  }
  if (planet && occs.size() >= 3)
    mates.push_back(revolute(occs[2], place("Planet", false)));
  ui::SolveActiveAssembly(*s_App);
  ctx->Yield(3);
  return mates;
}

// The combo item a mate is in a relation combo of id `id`.
std::string RelCombo(const char* id, uint64_t mate) {
  return std::string("###") + id + "/###" + id + "_" + std::to_string(mate);
}

// The Attach command's rig (docs/assemblies/README.md#attaching-in-the-gui):
// a fixed 60 x 40 x 10 plate with two 8 mm bores through it, at (20, 20)
// and (45, 20); Pin A (8 mm, 20 long) standing on its top away from both,
// Pin B standing over bore B. The camera looks down on it from the front,
// so bore A's far wall shows through its opening.
struct AttachRig {
  uint64_t plate = 0, pinA = 0, pinB = 0;
};
AttachRig BuildAttachRig(ImGuiTestContext* ctx) {
  ctx->SetRef("//##MainMenuBar");
  ctx->MenuClick("File/New");
  ctx->Yield();
  Document& plate = *Doc();
  const auto add = [](Document& d, std::unique_ptr<Feature> f) {
    d.AddFeature(std::move(f));
    return d.GetFeature(d.FeatureCount() - 1)->GetId();
  };
  const uint64_t block =
      add(plate, std::make_unique<BoxFeature>("Plate", glm::dvec3(0.0), 60.0,
                                              40.0, 10.0));
  const uint64_t boreA =
      add(plate, std::make_unique<CylinderFeature>(
                     "Bore A", glm::vec3(20.0f, 20.0f, -1.0f), conv::kWorldUpF,
                     4.0, 12.0));
  const uint64_t cutA =
      add(plate, std::make_unique<BooleanFeature>("Cut A", block, boreA,
                                                  BooleanOp::Subtract));
  const uint64_t boreB =
      add(plate, std::make_unique<CylinderFeature>(
                     "Bore B", glm::vec3(45.0f, 20.0f, -1.0f), conv::kWorldUpF,
                     4.0, 12.0));
  add(plate, std::make_unique<BooleanFeature>("Cut B", cutA, boreB,
                                              BooleanOp::Subtract));
  plate.Regenerate();
  ctx->Yield(2);
  const uint64_t platePart = s_App->parts[0].id;
  const size_t pinIdx = ui::AddPart(*s_App, "Pin");
  const uint64_t pinPart = s_App->parts[pinIdx].id;
  add(*Doc(), std::make_unique<CylinderFeature>("Pin", glm::vec3(0.0f),
                                                conv::kWorldUpF, 4.0, 20.0));
  Doc()->Regenerate();
  ctx->Yield(2);
  ui::AddAssembly(*s_App, "Rig");
  const auto place = [](const char* name, uint64_t partId, glm::dvec3 at,
                        bool fixed) {
    Occurrence o;
    o.name = name;
    o.partId = partId;
    o.position = at;
    o.fixed = fixed;
    return s_App->assembly->AddOccurrence(o);
  };
  AttachRig r;
  r.plate = place("Plate", platePart, glm::dvec3(0.0), true);
  r.pinA = place("Pin A", pinPart, {8.0, 32.0, 10.0}, false);
  r.pinB = place("Pin B", pinPart, {45.0, 20.0, 10.0}, false);
  ctx->Yield(4);
  s_App->camera->StopAnimation();
  // Aimed right of the plate: the tool window stands over the viewport's
  // top right, and a click there is the window's.
  s_App->camera->SetTarget(glm::vec3(55.0f, 20.0f, 10.0f));
  s_App->camera->SetUp(glm::vec3(0.0f, 0.0f, 1.0f));
  s_App->camera->SetPosition(glm::vec3(55.0f, -100.0f, 125.0f));
  ctx->Yield(3);
  ui::SelectOccurrence(*s_App, 0);
  ctx->Yield();
  return r;
}

// Every occurrence's world position and what it rides on: what attaching
// must not move, and what a refusal must leave as it was.
std::vector<std::pair<glm::dvec3, uint64_t>> AttachState() {
  std::vector<std::pair<glm::dvec3, uint64_t>> out;
  for (const Occurrence& o : s_App->assembly->GetOccurrences())
    out.emplace_back(o.position, o.attachedTo);
  return out;
}
bool SameAttachState(const std::vector<std::pair<glm::dvec3, uint64_t>>& a,
                     const std::vector<std::pair<glm::dvec3, uint64_t>>& b) {
  if (a.size() != b.size())
    return false;
  for (size_t i = 0; i < a.size(); i++)
    if (glm::distance(a[i].first, b[i].first) > 1e-6 ||
        a[i].second != b[i].second)
      return false;
  return true;
}

// The Attach button as drawn: offered or not.
bool AttachOffered(ImGuiTestContext* ctx) {
  const ImGuiTestItemInfo info =
      ctx->ItemInfo("//###ToolWindow/###attach_apply");
  return info.ID != 0 && (info.ItemFlags & ImGuiItemFlags_Disabled) == 0;
}

// Opens `occ`'s row menu in the Model panel and clicks Attach to... there.
void AttachFromRowMenu(ImGuiTestContext* ctx, uint64_t occ) {
  ctx->ItemClick(("//###Model/###occ_" + std::to_string(occ)).c_str(),
                 ImGuiMouseButton_Right);
  ctx->Yield();
  ctx->ItemClick("//$FOCUSED/###occ_attach");
  ctx->Yield(2);
}

void ClickWorld(ImGuiTestContext* ctx, const glm::vec3& p) {
  ctx->MouseMoveToPos(WorldToWindow(p));
  ctx->Yield(2);
  ctx->MouseClick(ImGuiMouseButton_Left);
  ctx->Yield(3);
}
} // namespace

void RegisterAssemblyGuiTests(ImGuiTestEngine* engine) {
  ImGuiTest* t = nullptr;
  (void)t;
  t = IM_REGISTER_TEST(engine, "assembly", "bom_counts_through_a_sub_assembly");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    Doc()->GetFeature(0)->SetMaterial("steel");
    Doc()->Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    const size_t unitIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, unitIdx);
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Inner " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      s_App->assembly->AddOccurrence(o);
    }
    const size_t topIdx = ui::AddAssembly(*s_App, "Top");
    ui::SetActivePart(*s_App, topIdx);
    {
      Occurrence sub;
      sub.name = "Unit 1";
      sub.partId = s_App->parts[unitIdx].id;
      sub.refKind = OccurrenceRef::Assembly;
      sub.fixed = true;
      s_App->assembly->AddOccurrence(sub);
      Occurrence direct;
      direct.name = "Loose box";
      direct.partId = partId;
      direct.fixed = true;
      s_App->assembly->AddOccurrence(direct);
    }
    ctx->Yield(3);

    // The section is collapsed by default and had no id until this round.
    // ItemOpen rather than ItemClick for the same reason as the fastener
    // test below: a click toggles, an ImGui collapsing header remembers, and
    // whichever of the two runs second used to close what the first opened.
    // The BOM is a floating window from the toolbar
    // (docs/ui/panels.md#assembly-tab-the-model-panel). Opened only if it is
    // not: the button toggles, and a predecessor may have left it up.
    if (!s_App->bomWindowOpen)
      ToolbarClick(ctx, "###tb_asm_bom");
    ctx->Yield(2);
    IM_CHECK(s_App->bomWindowOpen);
    // The export button only draws inside the open section, so its presence
    // is the proof the header actually expanded. (The table itself is an ID
    // SCOPE, not an item — ItemExists never finds one.)
    IM_CHECK(ctx->ItemExists("//###BomWindow/###bom_export"));

    // One row for the one part, counting through the sub-assembly.
    const ui::BomTable bom = ui::ComputeBom(*s_App);
    IM_CHECK_EQ(bom.rows.size(), (size_t)1);
    IM_CHECK_EQ(bom.rows[0].quantity, 3);
    IM_CHECK_EQ(bom.rows[0].material, std::string("steel"));
    IM_CHECK(bom.rows[0].massKnown);
    IM_CHECK(bom.massKnown);
    IM_CHECK(std::abs(bom.totalMassG - 3.0 * bom.rows[0].unitMassG) < 1e-6);
    IM_CHECK(bom.warnings.empty());
    s_App->bomWindowOpen = false; // a floating window must not outlive its test
  };

  // A part placement's configuration and material, picked in its own
  // controls (docs/assemblies/README.md#configurations-per-placement): one
  // part placed twice becomes two BOM lines, and each pick is an undo step.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "part_placement_takes_a_configuration_and_material");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    Doc()->GetFeature(0)->SetMaterial("wood_maple");
    const uint64_t alt = Doc()->AddConfiguration("alt").id;
    Doc()->Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Board");
    ui::SetActivePart(*s_App, asmIdx);
    uint64_t second = 0;
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Piece " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      o.position = glm::vec3(40.0f * i, 0.0f, 0.0f);
      second = s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(3);
    IM_CHECK_EQ(ui::ComputeBom(*s_App).rows.size(), (size_t)1);
    const size_t undo0 = s_App->assemblyHistory.undo.size();

    ctx->ItemDoubleClick(
        ("//###Model/###occ_" + std::to_string(second)).c_str());
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick(
        ("###occ_part_config/###occ_part_config_" + std::to_string(alt))
            .c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->FindById(second)->configurationId, alt);
    ctx->ComboClick("###occ_material/###occ_material_wood_walnut");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->FindById(second)->material,
                std::string("wood_walnut"));
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 2);
    ctx->ItemClick("###occ_edit_done");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);

    // Two lines now, the second in walnut and named for its configuration.
    const ui::BomTable bom = ui::ComputeBom(*s_App);
    IM_CHECK_EQ(bom.rows.size(), (size_t)2);
    bool walnut = false;
    for (const ui::BomRow& r : bom.rows)
      if (r.configuration == "alt")
        walnut = r.material == "wood_walnut" && r.quantity == 1;
    IM_CHECK(walnut);
  };

  // An exploded view is pure display state: it must move what is drawn and
  // leave the occurrence transforms alone (that invariant is what makes a
  // saved exploded view unable to corrupt a placement).
  // Instancing reaches the OUTLINES too: three placements of one part are
  // three instances of ONE outline asset, not three uploads of the same
  // vertex and index buffers plus three identical adjacency builds. That was
  // 3.2 ms per placement and most of an assembly resync — 394 ms of 670 on
  // the 98-instance dock. Counting assets is the honest check: a picture can
  // look right while the work behind it is done N times.
  t = IM_REGISTER_TEST(engine, "assembly", "outlines_are_instanced_per_part");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Repeats");
    ui::SetActivePart(*s_App, asmIdx);
    IM_CHECK(s_App->outlineRenderer != nullptr);
    for (int i = 0; i < 3; ++i) {
      Occurrence o;
      o.name = "Copy " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      o.position = glm::vec3(60.0f * static_cast<float>(i), 0.0f, 0.0f);
      s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->gpu.documentMeshes.size(), (size_t)3);
    IM_CHECK_EQ(s_App->outlineRenderer->MeshCount(), (size_t)3);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)1);

    // Hiding one drops its instance and keeps the shared asset alive for the
    // two that remain.
    s_App->assembly->GetOccurrences()[0].visible = false;
    s_App->assembly->BumpVersion();
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->outlineRenderer->MeshCount(), (size_t)2);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)1);

    // Hiding the LAST one drops every instance — and deliberately KEEPS the
    // asset, held by AppState::partRenderCache so unhiding is instant rather
    // than a re-tessellation. That retention is the whole point of the cache;
    // it used to be released here, which is why hiding one occurrence of a
    // 299-part import cost 5.9 s.
    for (Occurrence& o : s_App->assembly->GetOccurrences())
      o.visible = false;
    s_App->assembly->BumpVersion();
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->outlineRenderer->MeshCount(), (size_t)0);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)1);

    // The refcount still has to balance, or "retained" would just be a leak
    // with a nicer name: dropping the cache frees it.
    ui::ReleasePartRenderCache(*s_App);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)0);
  };

  // The tessellation cache's budget counts what keeping an entry keeps
  // (docs/rendering/README.md#the-tessellation-cache): its renderer assets
  // as the renderers hold them -- the device buffers and the outline's edge
  // adjacency, which leaves the entry for the outline asset on first use and
  // used to leave the count with it -- and the running total is what a
  // recount of every entry gives, after the outline asset changed one.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "tessellation_budget_counts_what_it_holds");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Counted");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence o;
    o.name = "Box";
    o.partId = partId;
    o.fixed = true;
    s_App->assembly->AddOccurrence(o);
    ctx->Yield(3);
    IM_CHECK(s_App->tessellationCache != nullptr);
    size_t recount = 0, outlined = 0;
    for (const auto& [key, bucket] : s_App->tessellationCache->byShape)
      for (const auto& e : bucket) {
        recount += ui::TessellationBytes(*s_App, *e);
        IM_CHECK_EQ(e->bytes, ui::TessellationBytes(*s_App, *e));
        if (e->meshAsset == 0)
          continue;
        const size_t device = e->vertices.size() * sizeof(Vertex3D) +
                              e->indices.size() * sizeof(uint32_t);
        IM_CHECK_GE(s_App->meshRenderer->AssetBytes(e->meshAsset), device);
        IM_CHECK_GE(e->bytes, ui::TessellationHostBytes(*e) + device);
        if (e->outlineAsset == 0)
          continue;
        outlined++;
        // the outline's own buffers and the adjacency a box's twelve
        // feature edges fill
        IM_CHECK_GT(s_App->outlineRenderer->AssetBytes(e->outlineAsset),
                    device + 24 * sizeof(uint32_t));
        IM_CHECK_GE(e->bytes, ui::TessellationHostBytes(*e) + 2 * device);
      }
    IM_CHECK_GT(outlined, (size_t)0);
    IM_CHECK_EQ(s_App->tessellationCache->bytes, recount);
  };

  // A big assembly's missing parts are meshed as a JOB and placed as they
  // finish (docs/assemblies/README.md#opening-a-big-assembly): the frame
  // that starts it draws what is cached -- here nothing -- and later frames
  // place the parts, the same instances a whole sync makes. A reader's sync
  // (SyncRenderersToDocument) finishes the job there and then. The
  // threshold is set to one body so a fixture box takes the job's path.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_big_assemblys_parts_land_as_they_mesh");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Lands");
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield();
    // Put back however the test ends: a failed check returns early, and the
    // tests after it in the shard must not take the job's path.
    struct Restore {
      size_t was = s_App->tessellationJobMinBodies;
      ~Restore() { s_App->tessellationJobMinBodies = was; }
    } restore;
    s_App->tessellationJobMinBodies = 1;
    const auto place = [](const char* name, int n) {
      for (int i = 0; i < n; ++i) {
        Occurrence o;
        o.name = std::string(name) + " " + std::to_string(i + 1);
        o.partId = s_App->parts[0].id;
        o.fixed = true;
        o.position = glm::vec3(60.0f * static_cast<float>(i), 0.0f, 0.0f);
        s_App->assembly->AddOccurrence(o);
      }
    };

    // The frame: the job starts, nothing is drawn yet, and a screenshot
    // would wait for it.
    place("Copy", 3);
    ctx->Yield();
    IM_CHECK(ui::ProjectionPending(*s_App));
    IM_CHECK(!ui::RenderMeshesCurrent(*s_App));
    IM_CHECK_EQ(s_App->gpu.documentMeshes.size(), (size_t)0);
    // ... and the frames after it place the parts as they land.
    for (int f = 0; f < 600 && ui::ProjectionPending(*s_App); ++f)
      ctx->Yield();
    IM_CHECK(!ui::ProjectionPending(*s_App));
    IM_CHECK(ui::RenderMeshesCurrent(*s_App));
    IM_CHECK_EQ(s_App->gpu.documentMeshes.size(), (size_t)3);
    IM_CHECK_EQ(s_App->outlineRenderer->MeshCount(), (size_t)3);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)1);
    // ...and one pick geometry, built with the mesh: a placement registers
    // a transform, not a copy of the part's triangles to walk again
    // (docs/rendering/README.md#picking).
    {
      const PickGeometry* geo =
          s_App->faceSelector->GeometryOf(s_App->gpu.documentMeshes[0].meshId);
      IM_CHECK(geo != nullptr);
      for (const auto& row : s_App->gpu.documentMeshes)
        IM_CHECK(s_App->faceSelector->GeometryOf(row.meshId) == geo);
    }

    // A reader's sync does not leave it half drawn: it finishes the job.
    ui::ReleasePartRenderCache(*s_App);
    s_App->assembly->BumpVersion();
    ctx->Yield();
    IM_CHECK(ui::ProjectionPending(*s_App));
    ui::SyncRenderersToDocument(*s_App);
    IM_CHECK(!ui::ProjectionPending(*s_App));
    IM_CHECK_EQ(s_App->gpu.documentMeshes.size(), (size_t)3);

    // Leaving the assembly lets a job in flight go.
    ui::ReleasePartRenderCache(*s_App);
    s_App->assembly->BumpVersion();
    ctx->Yield();
    IM_CHECK(!s_App->tessellationJobs.empty());
    ui::SetActivePart(*s_App, 0);
    ctx->Yield(2);
    IM_CHECK(s_App->tessellationJobs.empty());
  };

  // A landing is an upload batch a frame, and each batch allocated, mapped
  // and freed its own staging: on the FS car that was most of the landing's
  // main-thread time. The staging is kept from one batch to the next
  // (vkutil::StagingArena, docs/rendering/README.md#buffer-memory), so a
  // batch like the one before it allocates nothing.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "an_upload_batch_reuses_the_last_ones_staging");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    MeshRenderer& renderer = *s_App->meshRenderer;
    std::vector<Vertex3D> vertices(300);
    std::vector<uint32_t> indices;
    for (uint32_t i = 0; i < 300; i++) {
      vertices[i].position = glm::vec3(float(i % 10), float(i / 10), 0.0f);
      vertices[i].normal = glm::vec3(0.0f, 0.0f, 1.0f);
      indices.push_back(i);
    }
    const auto batch = [&] {
      renderer.BeginAssetBatch();
      const uint32_t id = renderer.CreateAsset(vertices, indices);
      renderer.EndAssetBatch();
      renderer.RetainAsset(id);
      return id;
    };
    const uint32_t first = batch();
    const uint64_t before = vkutil::TotalDeviceAllocations();
    const uint32_t second = batch();
    IM_CHECK(first != 0 && second != 0);
    IM_CHECK_EQ(vkutil::TotalDeviceAllocations() - before, (uint64_t)0);
    renderer.ReleaseAsset(first);
    renderer.ReleaseAsset(second);
    ctx->Yield();
  };

  // Opening a big assembly frames it on the boxes that cost nothing and
  // bounds the exact ones off the frame (docs/assemblies/README.md
  // #opening-a-big-assembly): the open's own frame was ~1 s of them on the FS
  // car. When the job lands the camera is framed again on the exact boxes --
  // the framing FitCameraToDocument gives -- unless it was moved meanwhile.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_big_assembly_is_framed_off_the_open");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    // 60 bodies (past the job's 48), each its own box.
    for (int i = 0; i < 60; ++i)
      Doc()->AddFeature(std::make_unique<BoxFeature>(
          "B" + std::to_string(i),
          glm::vec3(30.0f * static_cast<float>(i % 10),
                    30.0f * static_cast<float>(i / 10), 0.0f),
          10.0, 12.0, 14.0 + i));
    IM_CHECK(Doc()->Regenerate());
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rack");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence o;
    o.name = "Rack 1";
    o.partId = partId;
    o.fixed = true;
    s_App->assembly->AddOccurrence(o);
    ctx->Yield(2);
    const std::string dir =
        (std::filesystem::temp_directory_path() /
         ("lobole_test_open_fit_" + std::to_string(proc::CurrentPid())))
            .string();
    std::filesystem::remove_all(dir);
    std::string err;
    IM_CHECK(ui::SaveProject(*s_App, dir, &err));
    const auto fitJobs = [] {
      size_t n = 0;
      for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(*s_App))
        n += j.kind == "fit-warm";
      return n;
    };
    const auto waitFit = [&] {
      for (int f = 0; f < 1200 && fitJobs() > 0; ++f)
        ctx->Yield();
      IM_CHECK_EQ(fitJobs(), (size_t)0);
    };
    // The shared memo holds fewer boxes than the assembly has bodies, as
    // the FS car's 2137 outnumber its 1024: the boxes reach the document's
    // own shapes, and the finish on the frame bounds none of them again.
    CADShape::SetSharedTightBoxCapacityForTest(8);
    for (const bool move : {false, true}) {
      ctx->MenuClick("File/New");
      ctx->Yield();
      IM_CHECK(ui::OpenProject(*s_App, dir, &err));
      IM_CHECK(s_App->assembly != nullptr);
      // The open bounded nothing exactly: a job does.
      IM_CHECK_EQ(fitJobs(), (size_t)1);
      const Document* part = ui::PartDocById(*s_App, partId);
      IM_CHECK(part != nullptr);
      size_t exact = 0;
      for (const Body& b : part->GetBodies())
        exact += b.shape.HasTightBox();
      IM_CHECK_EQ(exact, (size_t)0);
      glm::vec3 moved(0.0f);
      if (move) {
        moved = s_App->camera->GetTarget() + glm::vec3(5.0f, 0.0f, 0.0f);
        s_App->camera->SetPivot(moved);
      }
      // A COST check: no exact box is computed on this (the main) thread
      // while the job runs and lands.
      const size_t computed = CADShape::TightBoxesComputedOnThisThread();
      waitFit();
      IM_CHECK_EQ(CADShape::TightBoxesComputedOnThisThread(), computed);
      const glm::vec3 eye = s_App->camera->GetPosition();
      const glm::vec3 target = s_App->camera->GetTarget();
      if (move) {
        // The user's framing is kept.
        IM_CHECK_LT(glm::length(target - moved), 1e-4f);
        continue;
      }
      // Every body's own shape holds its exact box...
      for (const Body& b : ui::PartDocById(*s_App, partId)->GetBodies())
        IM_CHECK(b.shape.HasTightBox());
      // ...so fitting again changes nothing, and asks no box of the kernel.
      ui::FitCameraToDocument(*s_App);
      IM_CHECK_EQ(CADShape::TightBoxesComputedOnThisThread(), computed);
      IM_CHECK_LT(glm::length(s_App->camera->GetPosition() - eye),
                  1e-3f * (1.0f + glm::length(eye)));
      IM_CHECK_LT(glm::length(s_App->camera->GetTarget() - target),
                  1e-3f * (1.0f + glm::length(target)));
    }
    CADShape::SetSharedTightBoxCapacityForTest(0);
    std::filesystem::remove_all(dir);
  };

  // The first visit to a tab is framed as an open is: set_active_part to an
  // assembly of three cars held the main thread 5 s bounding them.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_big_assembly_is_framed_off_its_first_visit");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rack");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence o;
    o.name = "Rack 1";
    o.partId = partId;
    o.fixed = true;
    s_App->assembly->AddOccurrence(o);
    ui::SetActivePart(*s_App, 0);
    // 60 bodies (past the job's 48), new since, so none has an exact box.
    for (int i = 0; i < 60; ++i)
      Doc()->AddFeature(std::make_unique<BoxFeature>(
          "V" + std::to_string(i),
          glm::vec3(30.0f * static_cast<float>(i % 10),
                    30.0f * static_cast<float>(i / 10), 0.0f),
          11.0, 13.0, 15.0 + i));
    IM_CHECK(Doc()->Regenerate());
    s_App->parts[asmIdx].everFramed = false;
    const auto fitJobs = [] {
      size_t n = 0;
      for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(*s_App))
        n += j.kind == "fit-warm";
      return n;
    };
    // A COST check: the visit, the job and its landing bound nothing on this
    // (the main) thread.
    const size_t computed = CADShape::TightBoxesComputedOnThisThread();
    ui::SetActivePart(*s_App, asmIdx);
    IM_CHECK_EQ(fitJobs(), (size_t)1);
    for (int f = 0; f < 1200 && fitJobs() > 0; ++f)
      ctx->Yield();
    IM_CHECK_EQ(fitJobs(), (size_t)0);
    IM_CHECK_EQ(CADShape::TightBoxesComputedOnThisThread(), computed);
    const glm::vec3 eye = s_App->camera->GetPosition();
    ui::FitCameraToDocument(*s_App); // the exact framing already
    IM_CHECK_EQ(CADShape::TightBoxesComputedOnThisThread(), computed);
    IM_CHECK_LT(glm::length(s_App->camera->GetPosition() - eye),
                1e-3f * (1.0f + glm::length(eye)));
  };

  // Switching away from an assembly tab and back must NOT rebuild it.
  //
  // A resync removes every instance before re-adding them, and an asset used
  // to die with its last instance — so every return to the tab re-tessellated
  // and re-uploaded every part. On a 299-part STEP import that was 5.9 s of
  // frozen window, every single time, and the same 5.9 s for hiding one
  // occurrence. AppState::partRenderCache holds the tessellation and RETAINS
  // both renderer assets across the teardown.
  //
  // Asset ids are the honest witness: they are never reused (a released slot
  // is left null and CreateAsset appends), so an id that survives the round
  // trip proves the upload was not redone. Counting assets would not — a
  // destroy-then-recreate lands back on the same count.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "switching_back_to_an_assembly_reuses_its_meshes");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Reuse");
    ui::SetActivePart(*s_App, asmIdx);
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Copy " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      o.position = glm::vec3(60.0f * static_cast<float>(i), 0.0f, 0.0f);
      s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(3);
    IM_CHECK(s_App->partRenderCache != nullptr);
    auto entry =
        s_App->partRenderCache->parts.find(ui::PartRenderKey{partId, 0});
    IM_CHECK(entry != s_App->partRenderCache->parts.end());
    IM_CHECK(!entry->second.bodies.empty());
    const uint32_t meshAsset = entry->second.bodies[0].tess->meshAsset;
    const uint32_t outlineAsset = entry->second.bodies[0].tess->outlineAsset;
    IM_CHECK(meshAsset != 0);
    IM_CHECK(outlineAsset != 0);

    // Away to the part tab and back — the full teardown/rebuild path.
    ui::SetActivePart(*s_App, 0);
    ctx->Yield(3);
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(3);
    entry = s_App->partRenderCache->parts.find(ui::PartRenderKey{partId, 0});
    IM_CHECK(entry != s_App->partRenderCache->parts.end());
    IM_CHECK(!entry->second.bodies.empty());
    IM_CHECK_EQ(entry->second.bodies[0].tess->meshAsset, meshAsset);
    IM_CHECK_EQ(entry->second.bodies[0].tess->outlineAsset, outlineAsset);
    IM_CHECK_EQ(s_App->gpu.documentMeshes.size(), (size_t)2);
    IM_CHECK_EQ(s_App->outlineRenderer->AssetCount(), (size_t)1);

    // Adding an unrelated body does NOT re-tessellate this one: the shape
    // cache is keyed on the body's geometry, so an edit elsewhere in the
    // part costs only the body it changed. (The part-level entry is rebuilt
    // — it is keyed on the document version — but it comes back pointing at
    // the same tessellation.)
    ui::SetActivePart(*s_App, 0);
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield();
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(3);
    entry = s_App->partRenderCache->parts.find(ui::PartRenderKey{partId, 0});
    IM_CHECK(entry != s_App->partRenderCache->parts.end());
    IM_CHECK(!entry->second.bodies.empty());
    IM_CHECK_EQ(entry->second.bodies[0].tess->meshAsset, meshAsset);

    // Editing THIS body does invalidate it: a changed shape is a different
    // shape, so stale geometry can never survive a regen.
    ui::SetActivePart(*s_App, 0);
    ctx->Yield();
    auto* box = dynamic_cast<BoxFeature*>(Doc()->GetFeature(0));
    IM_CHECK_SILENT(box != nullptr);
    const nlohmann::json before = DocumentIO::FeatureToJson(*box);
    box->width = 37.0;
    const nlohmann::json after = DocumentIO::FeatureToJson(*box);
    s_App->commands->Execute(
        std::make_unique<ModifyFeatureCommand>(0, before, after), *Doc());
    ctx->Yield(2);
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(3);
    entry = s_App->partRenderCache->parts.find(ui::PartRenderKey{partId, 0});
    IM_CHECK(entry != s_App->partRenderCache->parts.end());
    IM_CHECK(!entry->second.bodies.empty());
    IM_CHECK(entry->second.bodies[0].tess->meshAsset != meshAsset);
  };

  // A STEP import runs on a worker thread behind a progress modal.
  //
  // The whole read used to happen inline: a 48 MB / 299-product file froze
  // the window for ~38 s with nothing on screen to say why. The parse is also
  // what DECIDES part-vs-assembly, so that decision had to move onto the
  // worker with it — which is the part worth a test, because a wrong answer
  // here silently imports an assembly as one dumb solid.
  t = IM_REGISTER_TEST(engine, "assembly", "a_step_import_runs_in_background");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // Author a 2-product, 3-instance STEP with our own writer — no binary
    // fixture, and it exercises both directions (the I2 round-trip rule).
    CADKernel& k = CADKernel::Instance();
    CADKernel::ImportedModel model;
    // Enough products that the read spans many frames. A 2-product file
    // finishes inside one, which would make the modal assertion below a race
    // — and a test that sometimes catches the bug is not a gate.
    constexpr int kProducts = 40;
    for (int i = 0; i < kProducts; i++) {
      const bool box = (i % 2) == 0;
      model.products.push_back(
          {box ? k.CreateBox(2.0, 2.0, 2.0)
               : k.CreateCylinder(glm::vec3(0), glm::vec3(0, 0, 1), 0.5, 3.0),
           (box ? "Widget " : "Pin ") + std::to_string(i), false,
           glm::vec3(0.0f)});
      model.instances.push_back(
          {static_cast<size_t>(i),
           glm::translate(glm::mat4(1.0f),
                          glm::vec3(10.0f * static_cast<float>(i), 0, 0)),
           "I" + std::to_string(i)});
    }
    // One product placed twice, so the import is a real assembly rather than
    // a flat list — and the occurrence count differs from the part count.
    model.instances.push_back(
        {0, glm::translate(glm::mat4(1.0f), glm::vec3(0, 10, 0)), "W0 again"});
    const auto stepPath =
        std::filesystem::temp_directory_path() / "designer_gui_import.step";
    IM_CHECK(k.SaveSTEPStructured(stepPath.string(), model, "Rig"));

    const size_t tabsBefore = s_App->parts.size();
    std::string error;
    // The worker is HELD before it reads, so the modal's Cancel button (drawn
    // only until the worker finishes) is a state this test reaches rather
    // than a race it can lose: this small file imports in a frame or two, and
    // under load the worker beat the first frame that drew the modal.
    ui::HoldImportWorkerForTesting(true);
    struct Release {
      ~Release() { ui::HoldImportWorkerForTesting(false); }
    } release;
    IM_CHECK(ui::StartImport(*s_App, stepPath.string(), &error));
    // It is a JOB, not a call: nothing has been created yet and the modal is
    // up. (If this ever fails because the import already finished, the import
    // stopped being asynchronous — which is the regression.)
    IM_CHECK(ui::ImportRunning(*s_App));
    IM_CHECK_EQ(s_App->parts.size(), tabsBefore);

    IM_CHECK(WaitFor(ctx, "the import modal", [&] {
      return ctx->ItemExists("//###import_modal/Cancel###import_cancel");
    }));
    IM_CHECK(ui::ImportRunning(*s_App));
    ui::HoldImportWorkerForTesting(false);

    // The registry reaps it from the frame loop; yield until it lands.
    // Bounded so a hang fails the test rather than wedging the suite. The
    // modal is drawn by DockLayout rather than a toolbar precisely so it
    // survives the part->assembly tab switch that materialization performs
    // halfway through.
    IM_CHECK(WaitFor(ctx, "the import to land",
                     [] { return !ui::ImportRunning(*s_App); }));
    IM_CHECK(s_App->importError.empty());

    // A part tab per product plus the assembly, and one more occurrence than
    // parts — i.e. the worker decided "assembly", not "one dumb solid".
    IM_CHECK_EQ(s_App->parts.size(), tabsBefore + kProducts + 1);
    IM_CHECK(s_App->assembly != nullptr);
    IM_CHECK_EQ(s_App->assembly->OccurrenceCount(), (size_t)(kProducts + 1));
    std::filesystem::remove(stepPath);
  };

  t = IM_REGISTER_TEST(engine, "assembly",
                       "an_exploded_view_moves_what_is_drawn");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Exploding");
    ui::SetActivePart(*s_App, asmIdx);
    for (int i = 0; i < 3; ++i) {
      Occurrence o;
      o.name = "Part " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      o.position = glm::vec3(60.0f * static_cast<float>(i), 0.0f, 0.0f);
      s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(3);
    std::vector<glm::dvec3> before;
    for (const Occurrence& o : s_App->assembly->GetOccurrences())
      before.push_back(o.position);

    // The explode controls are a floating tool window now, opened from the
    // assembly toolbar (docs/ui/panels.md#assembly-tab-the-model-panel).
    ToolbarClick(ctx, "###tb_asm_explode");
    ctx->Yield(2);
    IM_CHECK(s_App->explodeToolOpen);
    // One slot, two modes: both place the occurrences, so opening Motion
    // TAKES the window rather than stacking a second set of controls over
    // the model.
    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    IM_CHECK(!s_App->explodeToolOpen);
    IM_CHECK(!ctx->ItemExists("//Exploded view###ToolWindow/###explode_add"));
    ToolbarClick(ctx, "###tb_asm_explode");
    ctx->Yield(2);
    IM_CHECK(!s_App->motionToolOpen);
    ctx->ItemClick("//Exploded view###ToolWindow/###explode_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetExplodedViews().size(), (size_t)1);
    const uint64_t viewId = s_App->assembly->GetExplodedViews()[0].id;
    IM_CHECK_EQ(s_App->activeExplodedView, viewId);

    // "Auto-explode" and "Delete view" shared a SameLine that ran past the
    // panel edge, so the second of them could not be clicked at all.
    IM_CHECK(ctx->ItemExists("//Exploded view###ToolWindow/###explode_auto"));
    IM_CHECK(ctx->ItemExists("//Exploded view###ToolWindow/###explode_delete"));
    ctx->ItemClick("//Exploded view###ToolWindow/###explode_auto");
    ctx->Yield(3);

    const ExplodedView* view = s_App->assembly->FindExplodedViewById(viewId);
    IM_CHECK(view != nullptr);
    IM_CHECK_EQ(view->steps.size(), (size_t)3);
    double moved = 0.0;
    for (const ExplodeStep& s : view->steps)
      moved += glm::length(s.offset);
    IM_CHECK(moved > 0.0); // it actually pushed them apart

    // ...and the placements themselves did not move.
    for (size_t i = 0; i < before.size(); ++i)
      IM_CHECK(s_App->assembly->GetOccurrences()[i].position == before[i]);

    // A view selectable used to sit in a PushID(int) scope, so no test could
    // pick one; naming it is what makes this reachable.
    ctx->ItemClick(("//Exploded view###ToolWindow/###explode_view_" +
                    std::to_string(viewId))
                       .c_str());
    ctx->Yield();
    IM_CHECK_EQ(s_App->activeExplodedView, viewId);

    // Closing the window is not undoing the explode: the view outlives it,
    // the way the Section tool's cuts do. Re-select it, close, and check it
    // is still what the viewport is drawing.
    ctx->ItemClick(("//Exploded view###ToolWindow/###explode_view_" +
                    std::to_string(viewId))
                       .c_str());
    ctx->ItemClick("//Exploded view###ToolWindow/###explode_close");
    ctx->Yield(2);
    IM_CHECK(!s_App->explodeToolOpen);
    IM_CHECK_EQ(s_App->activeExplodedView, viewId);

    ToolbarClick(ctx, "###tb_asm_explode");
    ctx->Yield(2);
    ctx->ItemClick("//Exploded view###ToolWindow/###explode_delete");
    ctx->Yield(2);
    IM_CHECK(s_App->assembly->GetExplodedViews().empty());
    IM_CHECK_EQ(s_App->activeExplodedView, (uint64_t)0);
    ctx->ItemClick("//Exploded view###ToolWindow/###explode_close");
    ctx->Yield(2);
  };

  // G2: a motion study from the panel — Add picks the first mate with a
  // degree of freedom, the scrub slider drives that mate (no undo step,
  // the explode rule), Run is a background job whose result lands, and
  // Delete takes it away. Then, on a study slow enough to catch mid-run,
  // that the button row becomes a progress bar and a Cancel, and that
  // cancelling keeps the samples it had already checked.
  t = IM_REGISTER_TEST(engine, "configs",
                       "an_assembly_configuration_by_clicking");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // An assembly configuration suppresses a relation and a mate and HOLDS
    // a mate's turn (v101), all from the Configurations tab — the same one a
    // part's configurations use — and the solve follows each click, and the
    // base comes back untouched.
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Held");
    ui::SetActivePart(*s_App, asmIdx);
    AssemblyDocument& a = *s_App->assembly;
    Occurrence base;
    base.name = "Base";
    base.partId = partId;
    base.fixed = true;
    const uint64_t baseOcc = a.AddOccurrence(base);
    float height = 0.0f;
    {
      glm::dvec3 lo, hi;
      ui::PartDocById(*s_App, partId)
          ->GetBodies()[0]
          .shape.GetBoundingBox(lo, hi);
      height = hi.z - lo.z;
    }
    const auto armOn = [&](const char* name, float seat) {
      Occurrence o;
      o.name = name;
      o.partId = partId;
      const uint64_t occ = a.AddOccurrence(o);
      Mate m;
      m.type = MateType::Revolute;
      m.name = name;
      m.a.occurrenceId = baseOcc;
      m.a.anchor.origin = true;
      m.b.occurrenceId = occ;
      m.b.anchor.origin = true;
      m.flipped = false;
      m.offset = seat; // stacked, so no two arms coincide
      return std::make_pair(occ, a.AddMate(m));
    };
    const auto [armA, axleA] = armOn("ArmA", height + 1.0f);
    const auto [armB, axleB] = armOn("ArmB", 2.0f * height + 2.0f);
    Relation r;
    r.kind = RelationKind::Gear;
    r.mateA = axleA;
    r.mateB = axleB;
    r.dofA = r.dofB = MateDof::Rotation;
    r.ratio = -2.0;
    const uint64_t rel = a.AddRelation(r);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    const auto zTurn = [&](uint64_t occ) {
      const Occurrence* o = s_App->assembly->FindById(occ);
      return glm::angle(o->orientation) * (o->orientation.z < 0 ? -1.0f : 1.0f);
    };

    // Assembly configurations share the Configurations tab with a part's,
    // rather than being a section of the occurrence panel
    // (docs/ui/panels.md#assembly-tab-the-model-panel).
    {
      ImGuiWindow* w = ImGui::FindWindowByName(ui::kPanelConfigurations);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    }
    ctx->ItemClick("//###Configurations/+ Add configuration");
    ctx->Yield(2);
    IM_CHECK_EQ(a.GetConfigurations().size(), (size_t)1);
    const uint64_t cfg = a.GetConfigurations()[0].id;
    IM_CHECK_EQ(a.ActiveConfiguration(), cfg);

    // Suppress the relation, then hold ArmA's turn at 90 degrees.
    ctx->ItemClick(
        ("//###Configurations/###cfg_rel_sup_" + std::to_string(rel)).c_str());
    ctx->Yield(2);
    IM_CHECK(a.FindConfiguration(cfg)->SuppressesRelation(rel));
    const std::string scope =
        "//###Configurations/cfg_mate_" + std::to_string(axleA) + "/";
    ctx->ItemClick((scope + "###cfg_hold_r_" + std::to_string(axleA)).c_str());
    ctx->Yield(2);
    IM_CHECK(a.FindConfiguration(cfg)->OverrideForMate(axleA) != nullptr);
    ctx->ItemInputValue(
        (scope + "###cfg_hold_vr_" + std::to_string(axleA)).c_str(), "90");
    ctx->Yield(3);
    const MateOverride* hold = a.FindConfiguration(cfg)->OverrideForMate(axleA);
    IM_CHECK(hold != nullptr && hold->rotation.has_value());
    IM_CHECK(std::abs(*hold->rotation - 1.5707963f) < 1e-3f);
    // The solve placed ArmA at the hold; the mate itself is as authored,
    // and the suppressed relation left ArmB alone.
    IM_CHECK(std::abs(zTurn(armA) - 1.5707963f) < 1e-3f);
    IM_CHECK(std::abs(a.FindMateById(axleA)->rotation) < 1e-6f);
    IM_CHECK(std::abs(zTurn(armB)) < 1e-3f);

    // Take ArmB's mate out of the solve.
    const std::string scopeB =
        "//###Configurations/cfg_mate_" + std::to_string(axleB) + "/";
    ctx->ItemClick(
        (scopeB + "###cfg_mate_sup_" + std::to_string(axleB)).c_str());
    ctx->Yield(2);
    IM_CHECK(a.MateSuppressed(axleB));

    // Back to base: every authored value, nothing held.
    ctx->ItemClick("//###Configurations/Base (all shown)");
    ctx->Yield(3);
    IM_CHECK_EQ(a.ActiveConfiguration(), (uint64_t)0);
    IM_CHECK(std::abs(zTurn(armA)) < 1e-3f);
    IM_CHECK(!a.MateSuppressed(axleB));
    // Leave the dock as the next test expects to find it.
    {
      ImGuiWindow* w = ImGui::FindWindowByName(ui::kPanelModel);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    }
  };

  t = IM_REGISTER_TEST(engine, "assembly", "a_motion_study_scrubs_and_runs");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Turning");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence base;
    base.name = "Base";
    base.partId = partId;
    base.fixed = true;
    const uint64_t baseOcc = s_App->assembly->AddOccurrence(base);
    Occurrence arm;
    arm.name = "Arm";
    arm.partId = partId;
    arm.position = glm::vec3(30.0f, 0.0f, 0.0f);
    const uint64_t armOcc = s_App->assembly->AddOccurrence(arm);
    Mate m;
    m.type = MateType::Revolute;
    m.name = "axle";
    m.a.occurrenceId = baseOcc;
    m.a.anchor.origin = true;
    m.b.occurrenceId = armOcc;
    m.b.anchor.origin = true;
    m.flipped = false;
    // Seated ABOVE the base by the base's own height: the two are the same
    // box, and origin-on-origin would make them coincide and clash at every
    // angle — which is what the first version of this test found.
    {
      glm::dvec3 lo, hi;
      ui::PartDocById(*s_App, partId)
          ->GetBodies()[0]
          .shape.GetBoundingBox(lo, hi);
      m.offset = (hi.z - lo.z) + 1.0f;
    }
    const uint64_t axle = s_App->assembly->AddMate(m);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    // Motion is a floating tool window now, opened from the assembly toolbar
    // (docs/ui/panels.md#assembly-tab-the-model-panel).
    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    IM_CHECK(s_App->motionToolOpen);
    ctx->ItemClick("//Motion###ToolWindow/###motion_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetMotionStudies().size(), (size_t)1);
    const MotionStudy& study = s_App->assembly->GetMotionStudies()[0];
    IM_CHECK_EQ(study.driverMate, axle);
    IM_CHECK(study.driverDof == MateDof::Rotation);
    IM_CHECK(std::abs(study.to - 2.0 * 3.14159265358979) < 1e-6);
    IM_CHECK_EQ(s_App->activeMotionStudy, study.id);

    // The scrub drives the mate to the middle of its range.
    ctx->ItemInputValue("//Motion###ToolWindow/###motion_t", 0.5f);
    ctx->Yield(2);
    IM_CHECK(std::abs(s_App->assembly->FindMateById(axle)->rotation -
                      3.14159265f) < 1e-3f);

    // The buttons RUN the study; they do not rewrite it. It keeps the
    // defaults it was made with (clash on, mesh) through both.
    const std::string modeBefore =
        s_App->assembly->FindMotionStudyById(study.id)->clashMode;
    ctx->ItemClick("//Motion###ToolWindow/###motion_preview");
    // The run landed: no job left, not merely some result present.
    IM_CHECK(WaitFor(ctx, "the preview's run", [&] {
      return !ui::BackgroundJobRunning(*s_App, "motion") &&
             ui::MotionResultFor(*s_App, study.id) != nullptr;
    }));
    IM_CHECK(!ui::MotionResultFor(*s_App, study.id)->checkedClashes);
    IM_CHECK(s_App->assembly->FindMotionStudyById(study.id)->checkClash);
    // A preview of an unchanged study is a fresh result, not a stale one.
    IM_CHECK(!ui::MotionResultStale(*s_App, study.id));

    // Run: a job; wait for it to land (a two-body turn is milliseconds).
    ctx->ItemClick("//Motion###ToolWindow/###motion_run");
    WaitFor(ctx, "the validated run", [&] {
      const motion::Result* got = ui::MotionResultFor(*s_App, study.id);
      return got != nullptr && got->checkedClashes &&
             !ui::MotionResultStale(*s_App, study.id);
    });
    const motion::Result* r = ui::MotionResultFor(*s_App, study.id);
    IM_CHECK(r != nullptr);
    IM_CHECK(r->checkedClashes);
    IM_CHECK(!ui::MotionResultStale(*s_App, study.id));
    IM_CHECK_EQ(r->samples.size(), (size_t)48);
    IM_CHECK(r->clean); // nothing is in the arm's way
    IM_CHECK(s_App->assembly->FindMotionStudyById(study.id)->clashMode ==
             modeBefore); // Validate ran exact; the study still says mesh

    // Playback: the viewport walks the run's poses; the DOCUMENT stays put.
    const Occurrence* armNow = s_App->assembly->FindById(armOcc);
    const glm::dmat4 docBefore = ui::OccurrenceMatrix(*armNow);
    ctx->ItemClick("//Motion###ToolWindow/###motion_play");
    IM_CHECK(s_App->motionPlaybackStudy == study.id && s_App->motionPlaying);
    WaitFor(ctx, "playback to advance",
            [] { return s_App->motionPlaybackPos >= 5.0; });
    IM_CHECK(s_App->motionPlaybackPos >= 5.0); // it advances on its own
    const glm::mat4 shown = ui::DisplayMatrixOf(*s_App, *armNow);
    const glm::dmat4 docNow = ui::OccurrenceMatrix(*armNow);
    IM_CHECK(docNow == docBefore); // nothing solved, nothing edited
    double moved = 0.0;
    for (int c = 0; c < 4; c++)
      for (int k = 0; k < 4; k++)
        moved = std::max(moved, std::abs(shown[c][k] - docNow[c][k]));
    IM_CHECK(moved > 1e-3f); // ...but the arm is DRAWN elsewhere
    ctx->ItemClick("//Motion###ToolWindow/###motion_play"); // pause
    IM_CHECK(!s_App->motionPlaying && s_App->motionPlaybackStudy == study.id);
    ctx->ItemClick("//Motion###ToolWindow/###motion_stop");
    IM_CHECK(s_App->motionPlaybackStudy == 0);
    IM_CHECK(ui::DisplayMatrixOf(*s_App, *armNow) == docNow); // back home
    // Export is a dialog, so only its presence is asserted: a portal dialog
    // opens on the real desktop even under Xvfb.
    IM_CHECK(ctx->ItemExists("//Motion###ToolWindow/###motion_export"));

    // While a run is in flight the panel says so. Driven by a SYNTHETIC
    // registry entry, not by a real run: this two-body turn finishes 20000
    // samples inside a couple of frames, so there is no study slow enough to
    // catch mid-flight and any timing-based version of this would be a race
    // that passes by accident. What the panel owes is a mapping from "a job
    // of kind motion exists" to the widgets, and that is exactly what a
    // registry entry with no thread exercises. motion::Run's own half — that
    // cancelling keeps the samples it finished — is a unit test
    // (test_motion.cpp).
    {
      auto fake = std::make_unique<ui::BackgroundJob>();
      fake->kind = "motion";
      fake->label = "Motion study (test)";
      fake->cancellable = true;
      fake->fraction.store(0.4);
      ui::BackgroundJob& job = ui::StartBackgroundJob(*s_App, std::move(fake));
      ctx->Yield(2);

      // The three buttons are REPLACED, not disabled: a disabled item is
      // invisible to this engine (the F8 round's main-menu trap), so "gone"
      // is the only state a test can tell apart from "there".
      IM_CHECK(ctx->ItemExists("//Motion###ToolWindow/###motion_cancel"));
      IM_CHECK(!ctx->ItemExists("//Motion###ToolWindow/###motion_run"));
      IM_CHECK(!ctx->ItemExists("//Motion###ToolWindow/###motion_preview"));
      IM_CHECK(!ctx->ItemExists("//Motion###ToolWindow/###motion_delete"));
      // The previous verdict stays up underneath — an early return here once
      // hid the result StartMotionRun deliberately keeps.
      IM_CHECK(ui::MotionResultFor(*s_App, study.id) != nullptr);

      // Cancel is a request: the button sets the flag the worker reads.
      IM_CHECK(!job.cancel.load());
      ctx->ItemClick("//Motion###ToolWindow/###motion_cancel");
      ctx->Yield();
      IM_CHECK(job.cancel.load());
      // ...and having asked, it stops offering: the button stays in place
      // (so the row does not jump) but goes disabled, because a second
      // request means nothing and a button that keeps accepting clicks
      // reads as one that did not work.
      IM_CHECK(
          (ctx->ItemInfo("//Motion###ToolWindow/###motion_cancel").ItemFlags &
           ImGuiItemFlags_Disabled) != 0);

      job.done.store(true); // no thread to join; let the registry reap it
      IM_CHECK(WaitForJobs(ctx, "motion"));
      IM_CHECK(ctx->ItemExists(
          "//Motion###ToolWindow/###motion_run")); // buttons back
    }

    // The result is THIS assembly's. A study id is unique within its
    // assembly only, and the session's results were keyed by it alone: the
    // next assembly's study of the same id read this one's verdict (stale)
    // until a run of its own landed -- which a quiet machine did within the
    // frames of the click, and a loaded one did not.
    {
      const uint64_t sid = study.id;
      const uint64_t asmSlot = s_App->parts[asmIdx].id;
      ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Other"));
      ctx->Yield(2);
      IM_CHECK(ui::MotionResultFor(*s_App, sid) == nullptr);
      for (size_t i = 0; i < s_App->parts.size(); i++)
        if (s_App->parts[i].id == asmSlot)
          ui::SetActivePart(*s_App, i);
      ctx->Yield(2);
      IM_CHECK(ui::MotionResultFor(*s_App, sid) != nullptr);
      IM_CHECK(!ui::MotionResultStale(*s_App, sid));
      if (!s_App->motionToolOpen)
        ToolbarClick(ctx, "###tb_asm_motion");
      ctx->Yield(2);
      IM_CHECK(s_App->motionToolOpen);
    }

    ctx->ItemClick("//Motion###ToolWindow/###motion_delete");
    ctx->Yield(2);
    IM_CHECK(s_App->assembly->GetMotionStudies().empty());
    IM_CHECK_EQ(s_App->activeMotionStudy, (uint64_t)0);
    ctx->ItemClick("//Motion###ToolWindow/###motion_close");
    ctx->Yield(2);
    IM_CHECK(!s_App->motionToolOpen);
  };

  // Holds in the Motion window (docs/assemblies/README.md
  // #holding-a-second-mate): a study driving a crank holds a slide at a
  // value -- added from the combo where it stands, edited in its row,
  // refused visibly when it names the driver, removed -- and its Nearest
  // approach runs as a job and lands its pairs.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_motion_study_holds_a_second_mate");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Held");
    ui::SetActivePart(*s_App, asmIdx);
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const double h = hi.z - lo.z;
    Occurrence base;
    base.name = "Base";
    base.partId = partId;
    base.fixed = true;
    const uint64_t baseOcc = s_App->assembly->AddOccurrence(base);
    Occurrence arm;
    arm.name = "Arm";
    arm.partId = partId;
    const uint64_t armOcc = s_App->assembly->AddOccurrence(arm);
    Occurrence block;
    block.name = "Block";
    block.partId = partId;
    const uint64_t blockOcc = s_App->assembly->AddOccurrence(block);
    const auto mate = [&](MateType type, const char* name, uint64_t b,
                          double offset) {
      Mate m;
      m.type = type;
      m.name = name;
      m.a.occurrenceId = baseOcc;
      m.a.anchor.origin = true;
      m.b.occurrenceId = b;
      m.b.anchor.origin = true;
      m.flipped = false;
      m.offset = offset;
      return s_App->assembly->AddMate(m);
    };
    // The arm turns above the base (by the base's own height), the block
    // slides along the base's axis.
    const uint64_t axle = mate(MateType::Revolute, "axle", armOcc, h + 1.0);
    const uint64_t slide = mate(MateType::Slider, "slide", blockOcc, 0.0);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    ctx->ItemClick("//Motion###ToolWindow/###motion_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetMotionStudies().size(), (size_t)1);
    const uint64_t sid = s_App->assembly->GetMotionStudies()[0].id;
    const auto study = [&] {
      return s_App->assembly->FindMotionStudyById(sid);
    };
    IM_CHECK_EQ(study()->driverMate, axle);
    IM_CHECK(study()->holds.empty());

    // Add: the slide, held where it stands (its offset now), one undo step.
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    const double stands = s_App->assembly->FindMateById(slide)->offset;
    ctx->SetRef("//Motion###ToolWindow");
    ctx->ComboClick(("###motion_hold_add/###motion_hold_add_" +
                     std::to_string(slide) + "_o")
                        .c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(study()->holds.size(), (size_t)1);
    IM_CHECK_EQ(study()->holds[0].mate, slide);
    IM_CHECK(study()->holds[0].dof == MateDof::Offset);
    IM_CHECK(std::abs(study()->holds[0].value - stands) < 1e-9);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    IM_CHECK(s_App->motionHoldRefusal.empty());

    // Edit its value in its row, mm.
    ctx->ItemInputValue("###motion_hold_value_0", "7.5");
    ctx->Yield(2);
    IM_CHECK(std::abs(study()->holds[0].value - 7.5) < 1e-9);

    // The driver cannot be held: refused in the RPC's words, shown under
    // the rows, and nothing changes.
    ctx->ComboClick(
        ("###motion_hold_add/###motion_hold_add_" + std::to_string(axle) + "_r")
            .c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(study()->holds.size(), (size_t)1);
    ctx->LogInfo("refusal: %s", s_App->motionHoldRefusal.c_str());
    IM_CHECK(s_App->motionHoldRefusal.find("driver") != std::string::npos);
    // ...and the same DOF twice.
    ctx->ComboClick(("###motion_hold_add/###motion_hold_add_" +
                     std::to_string(slide) + "_o")
                        .c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(study()->holds.size(), (size_t)1);
    IM_CHECK(!s_App->motionHoldRefusal.empty());

    // The run holds it: the block stands at 7.5 at every sample.
    ctx->ItemClick("###motion_preview");
    IM_CHECK(WaitFor(ctx, "the held run", [&] {
      return !ui::BackgroundJobRunning(*s_App, "motion") &&
             ui::MotionResultFor(*s_App, sid) != nullptr &&
             !ui::MotionResultStale(*s_App, sid);
    }));
    {
      const motion::Result* r = ui::MotionResultFor(*s_App, sid);
      IM_CHECK(r != nullptr && r->error.empty());
      for (const motion::Sample& smp : r->samples)
        for (const motion::Sample::MateValue& mv : smp.mates)
          if (mv.mate == slide)
            IM_CHECK(std::abs(mv.offset - 7.5) < 1e-6);
    }

    // Nearest approach: a job, its bar while it runs, its pairs once it
    // lands.
    ctx->ItemClick("###motion_nearest");
    IM_CHECK(WaitFor(ctx, "the nearest approach", [&] {
      return !ui::BackgroundJobRunning(*s_App, "motion_clearance") &&
             s_App->motionClearanceLast != nullptr;
    }));
    IM_CHECK(s_App->motionClearanceStudy == sid);
    ctx->LogInfo("nearest: %s", s_App->motionClearanceLast->error.c_str());
    IM_CHECK(s_App->motionClearanceLast->error.empty());

    // Remove: no holds, the refusal gone with the next change -- and the
    // nearest approach measured over the held run with it: it is for the
    // study as it was.
    ctx->ItemClick("###motion_hold_remove_0");
    ctx->Yield(2);
    IM_CHECK(study()->holds.empty());
    IM_CHECK(s_App->motionHoldRefusal.empty());
    IM_CHECK(s_App->motionClearanceLast == nullptr);
    ctx->SetRef("//##MainMenuBar");
    ctx->ItemClick("//Motion###ToolWindow/###motion_close");
    ctx->Yield(2);
  };

  // Nearest approach's controls (docs/assemblies/README.md
  // #nearest-approach-over-a-motion): the window asks what it says -- the
  // pair (Of, Against), the distance, how many pairs, exact -- and the
  // study's sample count is what it measures at. The distance starts as a
  // tenth of the assembly's size, and Auto goes back to it.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "nearest_approach_asks_what_the_window_says");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Near");
    ui::SetActivePart(*s_App, asmIdx);
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const double h = hi.z - lo.z;
    const auto place = [&](const char* name, bool fixed, double z) {
      Occurrence o;
      o.name = name;
      o.partId = partId;
      o.fixed = fixed;
      o.position = glm::dvec3(0.0, 0.0, z);
      return s_App->assembly->AddOccurrence(o);
    };
    const uint64_t baseOcc = place("Base", true, 0.0);
    const uint64_t armOcc = place("Arm", false, 0.0);
    (void)place("Lid", true, 4.0 * h); // well above both
    const auto mate = [&](MateType type, const char* name, uint64_t b,
                          double offset) {
      Mate m;
      m.type = type;
      m.name = name;
      m.a.occurrenceId = baseOcc;
      m.a.anchor.origin = true;
      m.b.occurrenceId = b;
      m.b.anchor.origin = true;
      m.flipped = false;
      m.offset = offset;
      return s_App->assembly->AddMate(m);
    };
    // The arm turns just above the base.
    const uint64_t axle = mate(MateType::Revolute, "axle", armOcc, h + 1.0);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    s_App->motionNearest = {};

    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    ctx->ItemClick("//Motion###ToolWindow/###motion_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetMotionStudies().size(), (size_t)1);
    const uint64_t sid = s_App->assembly->GetMotionStudies()[0].id;
    IM_CHECK_EQ(s_App->assembly->FindMotionStudyById(sid)->driverMate, axle);
    ctx->SetRef("//Motion###ToolWindow");

    // The distance starts derived: a tenth of what is visible.
    glm::vec3 vlo, vhi;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, vlo, vhi));
    const double tenth = 0.1 * glm::length(glm::dvec3(vhi - vlo));
    IM_CHECK(std::abs(ui::MotionNearestWithinMm(*s_App) - tenth) < 1e-6);

    // The samples are the study's: one undo step, the run dropped.
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemInputValue("###motion_samples", 12);
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->FindMotionStudyById(sid)->samples.value, 12);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);

    // The pair, the distance, how many, exact.
    ctx->ComboClick(
        ("###motion_nearest_of/###motion_nearest_of_" + std::to_string(armOcc))
            .c_str());
    ctx->ComboClick(("###motion_nearest_against/###motion_nearest_against_" +
                     std::to_string(baseOcc))
                        .c_str());
    ctx->ItemInputValue("###motion_nearest_within", "7.5");
    ctx->ItemInputValue("###motion_nearest_limit", 2);
    ctx->ItemCheck("###motion_nearest_exact");
    ctx->Yield(2);
    const ui::AppState::MotionNearestAsk& ask = s_App->motionNearest;
    IM_CHECK_EQ(ask.of, armOcc);
    IM_CHECK_EQ(ask.against, baseOcc);
    IM_CHECK(std::abs(ask.withinMm - 7.5) < 1e-9);
    IM_CHECK_EQ(ask.limit, 2);
    IM_CHECK(ask.exact);

    ctx->ItemClick("###motion_nearest");
    IM_CHECK(WaitFor(ctx, "the nearest approach", [&] {
      return !ui::BackgroundJobRunning(*s_App, "motion_clearance") &&
             s_App->motionClearanceLast != nullptr;
    }));
    const auto& last = s_App->motionClearanceLast;
    ctx->LogInfo("nearest: %s", last->error.c_str());
    IM_CHECK(last->error.empty());
    const motion::NearestIn& in = *last->in;
    IM_CHECK(std::abs(in.withinMm - 7.5) < 1e-9);
    IM_CHECK_EQ(in.limit, (size_t)2);
    IM_CHECK(in.exact);
    IM_CHECK_EQ(in.samples.size(), (size_t)12);
    IM_CHECK_EQ(in.of.size(), (size_t)1);
    IM_CHECK_EQ(in.against.size(), (size_t)1);
    IM_CHECK(in.leaves[in.of[0]].name.find("Arm") != std::string::npos);
    IM_CHECK(in.leaves[in.against[0]].name.find("Base") != std::string::npos);
    // The lid is in neither, so no pair names it.
    for (const motion::NearestPair& p : last->out.pairs) {
      IM_CHECK(in.leaves[p.a].name.find("Lid") == std::string::npos);
      IM_CHECK(in.leaves[p.b].name.find("Lid") == std::string::npos);
    }
    IM_CHECK(last->out.pairs.size() <= 2);

    // Auto: derived again. A part that is gone is the default again.
    ctx->ItemClick("###motion_nearest_within_auto");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->motionNearest.withinMm, 0.0);
    IM_CHECK(std::abs(ui::MotionNearestWithinMm(*s_App) - tenth) < 1e-6);
    s_App->motionNearest.of = 999999;
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->motionNearest.of, (uint64_t)0);
    s_App->motionNearest = {};
    ctx->ItemClick("###motion_close");
    ctx->Yield(2);
  };

  // The Motion window's Settle under springs (docs/assemblies/README.md
  // #the-rest-pose-in-the-gui): an arm on a slide over a fixed base, a spring
  // between them squeezed to two thirds of its free length. Without the
  // weight, it rests where the spring is free -- the slide out to the free
  // length -- left there as one undo step, and the window says so.
  t = IM_REGISTER_TEST(engine, "assembly", "settle_under_springs");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Sprung");
    ui::SetActivePart(*s_App, asmIdx);
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const double gap = 2.0 * (hi.z - lo.z); // where the arm stands
    const auto place = [&](const char* name, bool fixed) {
      Occurrence o;
      o.name = name;
      o.partId = partId;
      o.fixed = fixed;
      return s_App->assembly->AddOccurrence(o);
    };
    const uint64_t baseOcc = place("Base", true);
    const uint64_t armOcc = place("Arm", false);
    Mate m;
    m.type = MateType::Slider;
    m.name = "rail";
    m.a.occurrenceId = baseOcc;
    m.a.anchor.origin = true;
    m.b.occurrenceId = armOcc;
    m.b.anchor.origin = true;
    m.flipped = false;
    m.offset = gap;
    const uint64_t rail = s_App->assembly->AddMate(m);
    ui::SolveActiveAssembly(*s_App);
    Spring sp;
    sp.name = "Return";
    sp.a.at.occurrenceId = baseOcc;
    sp.a.pointMm = glm::dvec3(0.0);
    sp.b.at.occurrenceId = armOcc;
    sp.b.pointMm = glm::dvec3(0.0);
    sp.freeLengthMm = 1.5 * gap;
    sp.rateNPerMm = 1.0;
    sp.wireDMm = gap / 40.0;
    sp.coilDMm = gap / 4.0;
    sp.coils = 10.0; // solid at a quarter of the gap
    std::string why;
    IM_CHECK(ui::AddSpring(*s_App, sp, &why) != 0);
    ctx->LogInfo("add spring: %s", why.c_str());
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    ctx->SetRef("//Motion###ToolWindow");
    ctx->ItemUncheck("###motion_settle_weight");
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemClick("###motion_settle");
    ctx->Yield(3);
    const Mate* after = s_App->assembly->FindMateById(rail);
    IM_CHECK(after != nullptr);
    ctx->LogInfo("rail at %.6f mm (free length %.6f)",
                 static_cast<double>(after->offset), 1.5 * gap);
    IM_CHECK(std::abs(after->offset - 1.5 * gap) < 1e-6 * gap);
    IM_CHECK(std::abs(s_App->assembly->FindById(armOcc)->position.z -
                      1.5 * gap) < 1e-6 * gap);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    const Spring& settled = s_App->assembly->GetSprings()[0];
    IM_CHECK(std::abs(settled.lengthMm - 1.5 * gap) < 1e-6 * gap);
    GuiShot(ctx, "settle_under_springs");
    ctx->SetRef("//##MainMenuBar");
    ctx->ItemClick("//Motion###ToolWindow/###motion_close");
    ctx->Yield(2);
  };

  // A torsion spring from the GUI (docs/assemblies/README.md
  // #springs-in-the-gui): a mate row's menu adds one at the mate, sized
  // from the parts and free where the mate stands, one undo step; a slider
  // refuses it under its row; the Springs section sets its rate, free angle
  // and preload, one undo step each; and spring_report over a run reads its
  // moment, preload + k (free - angle), at every pose.
  t = IM_REGISTER_TEST(engine, "assembly", "torsion_spring_from_a_mate");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const glm::dvec3 ext = hi - lo;
    const double thin = std::min({ext.x, ext.y, ext.z});
    const size_t asmIdx = ui::AddAssembly(*s_App, "Hinged");
    ui::SetActivePart(*s_App, asmIdx);
    const auto place = [&](const char* name, bool fixed) {
      Occurrence o;
      o.name = name;
      o.partId = partId;
      o.fixed = fixed;
      return s_App->assembly->AddOccurrence(o);
    };
    const uint64_t baseOcc = place("Base", true);
    const uint64_t armOcc = place("Arm", false);
    const uint64_t slideOcc = place("Slide", false);
    const auto join = [&](const char* name, MateType type, uint64_t b) {
      Mate m;
      m.type = type;
      m.name = name;
      m.a.occurrenceId = baseOcc;
      m.a.anchor.origin = true;
      m.b.occurrenceId = b;
      m.b.anchor.origin = true;
      m.flipped = false;
      m.offset = ext.z + 1.0; // seated above the base, clear of it
      return s_App->assembly->AddMate(m);
    };
    const uint64_t hinge = join("hinge", MateType::Revolute, armOcc);
    const uint64_t rail = join("rail", MateType::Slider, slideOcc);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    const size_t slots = s_App->parts.size();
    const auto addOn = [&](uint64_t mate) {
      const std::string row = "//###Model/###mate_row_" + std::to_string(mate);
      if (!ctx->ItemExists(row.c_str()))
        ctx->ItemClick("//###Model/###mate_section");
      ctx->Yield(2);
      IM_CHECK_SILENT(ctx->ItemExists(row.c_str()));
      ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
      ctx->Yield();
      ctx->ItemClick("//$FOCUSED/###mate_add_torsion");
      ctx->Yield(3);
    };

    // A slider does not turn: refused under its row, nothing changed.
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    addOn(rail);
    IM_CHECK(s_App->assembly->GetSprings().empty());
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0);
    IM_CHECK_EQ(s_App->parts.size(), slots);
    const std::string& refused = s_App->springsPanel.torsionWhy;
    ctx->LogInfo("refused: %s", refused.c_str());
    IM_CHECK_EQ(s_App->springsPanel.torsionMate, rail);
    IM_CHECK(refused.find("'rail' is a slider") != std::string::npos);
    IM_CHECK(refused.find("revolute or a cylindrical") != std::string::npos);
    GuiShot(ctx, "torsion_spring_refused_on_a_slider");

    // On the hinge: one undo step, the refusal gone, sized from the box.
    addOn(hinge);
    IM_CHECK_EQ(s_App->assembly->GetSprings().size(), size_t{1});
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    IM_CHECK(s_App->springsPanel.torsionWhy.empty());
    {
      const Spring& sp = s_App->assembly->GetSprings()[0];
      IM_CHECK(sp.kind == SpringKind::Torsion);
      IM_CHECK_EQ(sp.mateId, hinge);
      IM_CHECK(sp.error.empty());
      IM_CHECK(std::abs(sp.freeAngleDeg) < 1e-9); // free where it stands
      IM_CHECK(std::abs(sp.coilDMm - thin / 2.0) < 1e-9);
      IM_CHECK(std::abs(sp.wireDMm - thin / 16.0) < 1e-9);
      IM_CHECK(sp.rateNmmPerRad &&
               std::abs(*sp.rateNmmPerRad -
                        spring::TorsionRateNmmPerRad(sp.wireDMm, sp.coilDMm,
                                                     sp.coils)) < 1e-9);
      IM_CHECK(ui::IsSpringPart(*s_App, sp.partId));
    }
    IM_CHECK_EQ(s_App->parts.size(), slots + 1);
    // One Ctrl+Z takes it back, spring and part; the menu adds it again.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->GetSprings().empty());
    IM_CHECK_EQ(s_App->parts.size(), slots);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0);
    addOn(hinge);
    IM_CHECK_EQ(s_App->assembly->GetSprings().size(), size_t{1});
    const uint64_t sid = s_App->assembly->GetSprings()[0].id;

    // Its rate, free angle and preload, in the Springs section the add
    // opened on it: one undo step each.
    const std::string id = std::to_string(sid);
    const std::string rateField = "//###Model/###spring_edit_rate_" + id;
    IM_CHECK(ctx->ItemExists(rateField.c_str()));
    const size_t undo1 = s_App->assemblyHistory.undo.size();
    ctx->ItemInputValue(rateField.c_str(), "250");
    ctx->Yield(2);
    ctx->ItemInputValue(("//###Model/###spring_edit_free_" + id).c_str(),
                        "-10");
    ctx->Yield(2);
    ctx->ItemInputValue(("//###Model/###spring_edit_preload_" + id).c_str(),
                        "5");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo1 + 3);
    const auto spring = [&]() -> const Spring& {
      return *s_App->assembly->FindSpringById(sid);
    };
    IM_CHECK(spring().rateNmmPerRad && *spring().rateNmmPerRad == 250.0);
    IM_CHECK_EQ(spring().freeAngleDeg, -10.0);
    IM_CHECK_EQ(spring().preloadNmm, 5.0);
    IM_CHECK(spring().error.empty());
    // Where it stands (0 deg): 5 + 250 (-10 deg - 0).
    const double deg = std::numbers::pi / 180.0;
    IM_CHECK(std::abs(spring::MomentNmm(spring(), 0.0) -
                      (5.0 - 250.0 * 10.0 * deg)) < 1e-9);
    GuiShot(ctx, "torsion_spring_in_the_springs_section");
    // One Ctrl+Z: the preload only.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(spring().preloadNmm, 0.0);
    IM_CHECK_EQ(spring().freeAngleDeg, -10.0);
    IM_CHECK(*spring().rateNmmPerRad == 250.0);

    // A run turns the hinge; spring_report reads the moment at each pose.
    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    ctx->ItemClick("//Motion###ToolWindow/###motion_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetMotionStudies().size(), size_t{1});
    const MotionStudy& study = s_App->assembly->GetMotionStudies()[0];
    IM_CHECK_EQ(study.driverMate, hinge);
    const uint64_t studyId = study.id;
    ctx->ItemClick("//Motion###ToolWindow/###motion_preview");
    IM_CHECK(WaitFor(ctx, "the preview's run", [&] {
      return !ui::BackgroundJobRunning(*s_App, "motion") &&
             ui::MotionResultFor(*s_App, studyId) != nullptr;
    }));
    const auto report = remote::HandleSpringsRpc(
        *s_App, "spring_report",
        remote::RpcParams{nlohmann::json{{"study", studyId}}});
    IM_CHECK_SILENT(report.has_value());
    const nlohmann::json& rows = report->at("springs").at(0).at("samples");
    IM_CHECK(rows.size() > 2);
    double lowest = 1e300, highest = -1e300;
    for (const nlohmann::json& row : rows) {
      const double a = row.at("angle_deg").get<double>();
      // The pose's angle is the driver's: the hinge turned to it.
      IM_CHECK(std::abs(a - row.at("driver").get<double>()) < 1e-6);
      const double want = 250.0 * (-10.0 - a) * deg;
      IM_CHECK(std::abs(row.at("moment_n_mm").get<double>() - want) < 1e-6);
      lowest = std::min(lowest, a);
      highest = std::max(highest, a);
    }
    IM_CHECK(highest - lowest > 90.0); // the poses turned it
    ctx->ItemClick("//Motion###ToolWindow/###motion_close");
    ctx->Yield(2);
  };

  // Export animation (docs/assemblies/README.md#motion-video): the button
  // films the study, and each frame is the 3D VIEW — the model at the
  // viewport's size and aim — not the window with its panels. Only a
  // windowed run can tell: offscreen there are no panels, so the viewport IS
  // the framebuffer and a capture of the whole window would look right
  // (cam/simulation_plays_and_gives_it_back is the same trap). PNG frames,
  // so the test needs no ffmpeg; the save dialog is answered by
  // `saveDialogAnswer`, since a portal dialog opens on the real desktop.
  // An assembly sequence plays on the Motion window's playback
  // (docs/assemblies/README.md#playing-and-filming-a-sequence): Play checks
  // it and shows each part coming home along the path the check took, a
  // part not yet put in hidden; Stop puts the display back; the solved
  // placements never move.
  t = IM_REGISTER_TEST(engine, "assembly", "a_sequence_plays_and_stops");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const size_t asmIdx = ui::AddAssembly(*s_App, "Stack");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence base;
    base.name = "Base";
    base.partId = partId;
    base.fixed = true;
    const uint64_t baseOcc = s_App->assembly->AddOccurrence(base);
    Occurrence top;
    top.name = "Top";
    top.partId = partId;
    top.fixed = true;
    top.position = glm::vec3(0.0f, 0.0f, float(hi.z - lo.z) + 1.0f);
    const uint64_t topOcc = s_App->assembly->AddOccurrence(top);
    AssemblySequence seq;
    SequenceStep s0;
    s0.occurrences = {baseOcc};
    SequenceStep s1;
    s1.occurrences = {topOcc};
    s1.direction = glm::dvec3(0.0, 0.0, -1.0); // lowered onto it
    s1.distanceMm = 20.0;
    seq.steps = {s0, s1};
    s_App->assembly->SetSequence(seq);
    s_App->assembly->BumpVersion();
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    const Occurrence* topNow = s_App->assembly->FindById(topOcc);
    const glm::dmat4 seat = ui::OccurrenceMatrix(*topNow);

    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    IM_CHECK(s_App->motionToolOpen);
    ctx->ItemClick("//Motion###ToolWindow/###sequence_play");
    IM_CHECK(WaitFor(ctx, "the sequence checked and playing",
                     [] { return ui::ShownSequence(*s_App) != nullptr; }));
    const sequence::Timeline& tl = *ui::ShownSequence(*s_App);
    IM_CHECK_EQ(tl.steps.size(), (size_t)2);
    const sequence::TimelineStep& step = tl.steps[1];
    // The path the check took: the step's own direction and distance.
    IM_CHECK(std::abs(step.moves.z + 1.0) < 1e-9);
    IM_CHECK(std::abs(step.travelMm - 20.0) < 1e-9);
    IM_CHECK(WaitFor(ctx, "playback to advance",
                     [] { return s_App->sequenceShow->t > 0.1; }));

    // Scrubbed back before its step: not drawn. Half way through its
    // move: drawn 10 mm above its seat, while the document has it home.
    ctx->ItemInputValue("//Motion###ToolWindow/###sequence_t", 0.0f);
    ctx->Yield(2);
    IM_CHECK(!s_App->sequenceShow->playing);
    IM_CHECK(ui::SequencePlaybackHides(*s_App, topOcc));
    IM_CHECK(!ui::SequencePlaybackHides(*s_App, baseOcc));
    const float mid = float(0.5 * (step.start + step.end));
    ctx->ItemInputValue("//Motion###ToolWindow/###sequence_t", mid);
    ctx->Yield(2);
    IM_CHECK(!ui::SequencePlaybackHides(*s_App, topOcc));
    const glm::dmat4 shown = ui::DisplayMatrixOf(*s_App, *topNow);
    // The slider holds a float of seconds: within its step of the middle.
    IM_CHECK(std::abs(shown[3][2] - seat[3][2] - 10.0) < 0.05);
    IM_CHECK(ui::OccurrenceMatrix(*topNow) == seat); // nothing solved
    // On its way it is lit, every mesh of it, and the base is not.
    IM_CHECK(ui::SequenceHighlighted(*s_App) == std::vector<uint64_t>{topOcc});
    const auto lit = [](uint64_t occ) {
      bool any = false, all = true;
      for (const ui::DocumentRenderMesh& m : s_App->gpu.documentMeshes)
        if (m.occurrenceId == occ) {
          const bool on =
              !s_App->meshRenderer->InstanceHighlightRanges(m.meshId).empty();
          any |= on;
          all &= on;
        }
      return any && all;
    };
    IM_CHECK(lit(topOcc));
    IM_CHECK(!lit(baseOcc));

    // Played on from near its end at the panel's speed, it stops there,
    // put together, and nothing is lit.
    ctx->ItemInputValue("//Motion###ToolWindow/###sequence_speed", 4.0f);
    ctx->ItemInputValue("//Motion###ToolWindow/###sequence_t",
                        float(tl.seconds - 0.5));
    ctx->ItemClick("//Motion###ToolWindow/###sequence_play");
    IM_CHECK(WaitFor(ctx, "played to its end",
                     [] { return !s_App->sequenceShow->playing; }));
    IM_CHECK_EQ(s_App->sequenceShow->speed, 4.0);
    IM_CHECK_EQ(s_App->sequenceShow->t, tl.seconds);
    IM_CHECK(ui::ShownSequence(*s_App) != nullptr); // held, not looped
    ctx->Yield(2);
    IM_CHECK(ui::DisplayMatrixOf(*s_App, *topNow) == seat);
    IM_CHECK(!lit(topOcc));

    ctx->ItemClick("//Motion###ToolWindow/###sequence_stop");
    ctx->Yield(2);
    IM_CHECK(ui::ShownSequence(*s_App) == nullptr);
    IM_CHECK(!ui::SequencePlaybackHides(*s_App, topOcc));
    IM_CHECK(ui::DisplayMatrixOf(*s_App, *topNow) == seat); // back home
    IM_CHECK(ui::OccurrenceMatrix(*topNow) == seat);
    s_App->motionToolOpen = false;
  };

  t = IM_REGISTER_TEST(engine, "assembly", "motion_video_frames_are_the_view");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Filmed");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence base;
    base.name = "Base";
    base.partId = partId;
    base.fixed = true;
    const uint64_t baseOcc = s_App->assembly->AddOccurrence(base);
    Occurrence arm;
    arm.name = "Arm";
    arm.partId = partId;
    arm.position = glm::vec3(30.0f, 0.0f, 0.0f);
    const uint64_t armOcc = s_App->assembly->AddOccurrence(arm);
    Mate m;
    m.type = MateType::Revolute;
    m.name = "axle";
    m.a.occurrenceId = baseOcc;
    m.a.anchor.origin = true;
    m.b.occurrenceId = armOcc;
    m.b.anchor.origin = true;
    {
      glm::dvec3 lo, hi;
      ui::PartDocById(*s_App, partId)
          ->GetBodies()[0]
          .shape.GetBoundingBox(lo, hi);
      m.offset = (hi.z - lo.z) + 1.0f;
    }
    s_App->assembly->AddMate(m);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_asm_motion");
    ctx->Yield(2);
    ctx->ItemClick("//Motion###ToolWindow/###motion_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetMotionStudies().size(), (size_t)1);
    MotionStudy& study = s_App->assembly->GetMotionStudies()[0];
    study.samples = 6; // a short film: the frames, not the count, are tested
    ui::FitCameraToDocument(*s_App);
    ctx->Yield(3);
    // Somewhere mid-turn, so "put back" is not also "at the start".
    std::string err;
    IM_CHECK(ui::ApplyMotionPose(*s_App, study.id, 0.3, &err));
    ctx->Yield(2);
    const glm::dmat4 armBefore =
        ui::OccurrenceMatrix(*s_App->assembly->FindById(armOcc));

    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() / "designer_motion_video_gui";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    // A .png pick is frames in a folder named after the file.
    s_App->saveDialogAnswer = (dir / "clip.png").string();
    ctx->ItemClick("//Motion###ToolWindow/###motion_video");
    for (int i = 0;
         i < 1200 && (ui::BackgroundJobRunning(*s_App, "motion-video") ||
                      !s_App->motionVideoLast);
         i++)
      ctx->Yield();
    IM_CHECK(!s_App->saveDialogAnswer); // consumed by the dialog it answered
    IM_CHECK(s_App->motionVideoLast != nullptr);
    const ui::MotionVideoResult& video = *s_App->motionVideoLast;
    IM_CHECK_STR_EQ(video.error.c_str(), "");
    IM_CHECK(video.ok);
    IM_CHECK_EQ(video.plan.format, std::string("png"));
    // Played as Play plays it: 6 samples at 24 a second, at 60 fps.
    const int frames = int(std::lround(5 / ui::kPlaybackSamplesPerSecond *
                                       ui::kMotionVideoFps)) +
                       1;
    IM_CHECK_EQ(video.plan.frames, frames);
    IM_CHECK_EQ(video.framesWritten, frames);

    // The frame is the VIEWPORT's size — and the window is not, so a capture
    // of the whole framebuffer could not pass this.
    const ImGuiIO& io = ImGui::GetIO();
    IM_CHECK(s_App->viewportSize.x < io.DisplaySize.x - 1.0f);
    IM_CHECK_EQ(video.plan.width, (uint32_t)(s_App->viewportSize.x *
                                             io.DisplayFramebufferScale.x));
    IM_CHECK_EQ(video.plan.height, (uint32_t)(s_App->viewportSize.y *
                                              io.DisplayFramebufferScale.y));
    const auto load = [&](int k, int& w, int& h) {
      char name[32];
      std::snprintf(name, sizeof name, "frame_%04d.png", k);
      int n = 0;
      stbi_uc* px =
          stbi_load((dir / "clip" / name).string().c_str(), &w, &h, &n, 3);
      std::vector<uint8_t> out;
      if (px != nullptr) {
        out.assign(px, px + size_t(w) * h * 3);
        stbi_image_free(px);
      }
      return out;
    };
    int w = 0, h = 0;
    const std::vector<uint8_t> first = load(0, w, h);
    IM_CHECK(!first.empty());
    IM_CHECK_EQ(w, (int)video.plan.width);
    IM_CHECK_EQ(h, (int)video.plan.height);
    // ...and its CONTENT is the view: a border of nothing but background —
    // no panel, no toolbar, no tool window drawn into it — around the model,
    // centred where the fit put it.
    const auto at = [&](const std::vector<uint8_t>& img, int x, int y) {
      const size_t i = (size_t(y) * w + x) * 3;
      return glm::ivec3(img[i], img[i + 1], img[i + 2]);
    };
    const glm::ivec3 bg = at(first, 0, 0);
    const auto isBg = [&](glm::ivec3 c) {
      const glm::ivec3 d = glm::abs(c - bg);
      return d.x <= 3 && d.y <= 3 && d.z <= 3;
    };
    bool borderClean = true;
    for (int x = 0; x < w; x++)
      borderClean =
          borderClean && isBg(at(first, x, 0)) && isBg(at(first, x, h - 1));
    for (int y = 0; y < h; y++)
      borderClean =
          borderClean && isBg(at(first, 0, y)) && isBg(at(first, w - 1, y));
    IM_CHECK(borderClean);
    double sx = 0.0, sy = 0.0;
    size_t model = 0;
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++)
        if (!isBg(at(first, x, y))) {
          sx += x;
          sy += y;
          model++;
        }
    IM_CHECK(model > size_t(w) * h / 100); // the model is in it
    IM_CHECK(std::abs(sx / model - w * 0.5) < w * 0.2);
    IM_CHECK(std::abs(sy / model - h * 0.5) < h * 0.2);
    // It is a film: the arm turns between frames.
    int w2 = 0, h2 = 0;
    IM_CHECK(load(3, w2, h2) != first);

    // The capture's size stayed with the capture: the frames since have drawn
    // at the dock between the panels again, in framebuffer pixels.
    const glm::vec2 scale(io.DisplayFramebufferScale.x,
                          io.DisplayFramebufferScale.y);
    const glm::ivec4 vp = s_App->stockRenderer->Viewport();
    IM_CHECK_EQ(vp.x, (int)(s_App->viewportPos.x * scale.x));
    IM_CHECK_EQ(vp.y, (int)(s_App->viewportPos.y * scale.y));
    IM_CHECK_EQ(vp.z, (int)(s_App->viewportSize.x * scale.x));
    IM_CHECK_EQ(vp.w, (int)(s_App->viewportSize.y * scale.y));
    // And the assembly is where it was before the film.
    IM_CHECK(ui::OccurrenceMatrix(*s_App->assembly->FindById(armOcc)) ==
             armBefore);

    // The frame IS the viewport's picture: frame 0 is the study's first
    // sample, so with the assembly posed there the viewport — re-rendered
    // as the frame loop draws it, panels aside — is the same picture. What
    // may differ is noise: the frame's ambient-occlusion target is the
    // frame's size, the viewport's the window's, so its noise tiles from
    // another origin.
    IM_CHECK(ui::ApplyMotionPose(*s_App, study.id, 0.0, &err));
    ctx->Yield(3);
    std::vector<uint8_t> view;
    uint32_t vw = 0, vh = 0;
    IM_CHECK(s_App->captureViewport(&view, &vw, &vh));
    IM_CHECK_EQ(vw, (uint32_t)w);
    IM_CHECK_EQ(vh, (uint32_t)h);
    size_t off = 0;
    double sum = 0.0;
    for (size_t i = 0; i < view.size(); i += 3) {
      int worst = 0;
      for (int c = 0; c < 3; c++) {
        const int d = std::abs(int(view[i + c]) - int(first[i + c]));
        worst = std::max(worst, d);
        sum += d;
      }
      off += worst > 24;
    }
    const double offShare = double(off) / double(view.size() / 3);
    const double meanDiff = sum / double(view.size());
    ctx->LogInfo("video frame vs viewport: %.4f%% of pixels off by > 24, mean "
                 "|d| %.3f",
                 100.0 * offShare, meanDiff);
    IM_CHECK(offShare < 0.005);
    IM_CHECK(meanDiff < 1.0);
    std::filesystem::remove_all(dir);
    ctx->ItemClick("//Motion###ToolWindow/###motion_close");
    ctx->Yield(2);
  };

  // U13d: a row too long for the dock elides and can still be READ. ImGui
  // clips rather than elides, so the left panel used to cut names mid-word
  // with nothing to say it had happened — `Gangway  [assembly]  (fixed` is
  // the real one, off the Marsliden dock at the default 218 px split.
  //
  // The name has to survive the elision as an ID, too: SelectableEllipsis
  // splits the "###occ_N" off and re-appends it, so the row a script or a
  // test addresses is the same row at every panel width.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_long_row_elides_and_names_itself");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    const size_t asmIdx = ui::AddAssembly(*s_App, "Wide");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence o;
    o.name = "A gangway hinge bracket nobody could fit in a dock panel";
    o.partId = partId;
    o.fixed = true;
    const uint64_t occId = s_App->assembly->AddOccurrence(o);
    ctx->Yield(4);

    // Addressable by id, elision or not.
    const std::string ref = "//###Model/###occ_" + std::to_string(occId);
    ImGuiTestItemInfo row = ctx->ItemInfo(ref.c_str());
    IM_CHECK(row.ID != 0);

    // It fits the panel: the whole point. A clipped Selectable would report
    // the same rect, so measure the TEXT that would be drawn instead.
    ImGuiWindow* panel = ImGui::FindWindowByName(ui::kPanelModel);
    IM_CHECK(panel != nullptr);
    const float full = ImGui::CalcTextSize(o.name.c_str()).x;
    ctx->LogInfo("name wants %.0f px, panel inner is %.0f px", full,
                 panel->InnerRect.GetWidth());
    IM_CHECK(full > panel->InnerRect.GetWidth()); // the case is real

    // Hovering it gives the whole name back.
    ctx->MouseMove(ref.c_str());
    ctx->Yield(3);
    ImGuiWindow* tip = ImGui::FindWindowByName("##Tooltip_00");
    IM_CHECK(tip != nullptr);
    IM_CHECK(tip->Active);
  };

  t = IM_REGISTER_TEST(engine, "assembly", "insert_places_a_sub_assembly");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    // A unit holding that part, then a top assembly to place it in.
    const size_t unitIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, unitIdx);
    Occurrence inner;
    inner.name = "Inner";
    inner.partId = s_App->parts[0].id;
    inner.fixed = true;
    s_App->assembly->AddOccurrence(inner);
    const size_t topIdx = ui::AddAssembly(*s_App, "Top");
    ui::SetActivePart(*s_App, topIdx);
    ctx->Yield(2);

    ToolbarClick(ctx, "###tb_insert");
    ctx->Yield();
    IM_CHECK_SILENT(ctx->UiContext->OpenPopupStack.Size > 0);
    ImGuiWindow* popup = ctx->UiContext->OpenPopupStack.back().Window;
    IM_CHECK_SILENT(popup != nullptr);
    // The assembly is offered with its part count, in its own section.
    ctx->ItemClick(
        (std::string("//") + popup->Name + "/**/Unit  (1 parts)").c_str());
    ctx->Yield(3);

    IM_CHECK_EQ(s_App->assembly->OccurrenceCount(), (size_t)1);
    const Occurrence& placed = s_App->assembly->GetOccurrences()[0];
    IM_CHECK(placed.refKind == OccurrenceRef::Assembly);
    IM_CHECK(placed.partId == s_App->parts[unitIdx].id);
    // ...and it renders: the leaf inside it reaches the scene.
    ctx->Yield(2);
    IM_CHECK_GT(s_App->gpu.documentMeshes.size(), (size_t)0);

    // The assembly being edited is never offered — it cannot contain itself.
    ToolbarClick(ctx, "###tb_insert");
    ctx->Yield();
    IM_CHECK_SILENT(ctx->UiContext->OpenPopupStack.Size > 0);
    popup = ctx->UiContext->OpenPopupStack.back().Window;
    IM_CHECK(!ctx->ItemExists(
        (std::string("//") + popup->Name + "/**/Top  (1 parts)").c_str()));
    ctx->KeyPress(ImGuiKey_Escape);
  };

  // Right-clicking a row goes to what it references. The "Open"/"Edit"
  // button only exists for the SELECTED occurrence and lives below the list,
  // so reaching a part meant select-then-scroll; the row itself is where the
  // hand already is. The menu names the KIND it will open, since a
  // sub-assembly row and a part row take you to different sorts of tab.
  t = IM_REGISTER_TEST(engine, "assembly", "right_click_a_row_opens_its_doc");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;

    const size_t unitIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, unitIdx);
    Occurrence inner;
    inner.name = "Inner";
    inner.partId = partId;
    inner.fixed = true;
    const uint64_t innerId = s_App->assembly->AddOccurrence(inner);

    const size_t topIdx = ui::AddAssembly(*s_App, "Top");
    ui::SetActivePart(*s_App, topIdx);
    Occurrence sub;
    sub.name = "Unit 1";
    sub.partId = s_App->parts[unitIdx].id;
    sub.refKind = OccurrenceRef::Assembly;
    sub.fixed = true;
    const uint64_t subId = s_App->assembly->AddOccurrence(sub);
    ctx->Yield(4);

    // A sub-assembly row: the item says "assembly", and lands on its tab.
    const std::string subRef = "//###Model/###occ_" + std::to_string(subId);
    ctx->ItemClick(subRef.c_str(), ImGuiMouseButton_Right);
    ctx->Yield();
    IM_CHECK(ctx->ItemExists("//$FOCUSED/Open assembly###occ_open"));
    ctx->ItemClick("//$FOCUSED/###occ_open");
    ctx->Yield(3);
    IM_CHECK_EQ((size_t)s_App->activePart, unitIdx);

    // ...and inside it, a PART row lands on the part tab.
    const std::string innerRef = "//###Model/###occ_" + std::to_string(innerId);
    ctx->ItemClick(innerRef.c_str(), ImGuiMouseButton_Right);
    ctx->Yield();
    IM_CHECK(ctx->ItemExists("//$FOCUSED/Open part###occ_open"));
    ctx->ItemClick("//$FOCUSED/###occ_open");
    ctx->Yield(3);
    IM_CHECK_EQ((size_t)s_App->activePart, (size_t)0);
    IM_CHECK(s_App->parts[s_App->activePart].id == partId);
    IM_CHECK(s_App->assembly == nullptr); // a part tab, not the assembly
  };

  // Dragging a SUB-ASSEMBLY: its parts must move WITH it, keeping their
  // places inside the unit. PushOccurrenceLive used to set every mesh of the
  // dragged occurrence to the occurrence's own matrix — true when a mesh IS
  // the part, but for a unit's leaves it collapsed them all onto its origin
  // for the length of the drag; they snapped back only because releasing
  // triggers a resync that recomposes them.
  t = IM_REGISTER_TEST(engine, "assembly", "dragging_a_unit_keeps_its_shape");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    // A unit with two parts 500 mm apart, so a collapse is unmistakable.
    const size_t unitIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, unitIdx);
    for (int i = 0; i < 2; i++) {
      Occurrence inner;
      inner.name = i ? "Far" : "Near";
      inner.partId = s_App->parts[0].id;
      inner.fixed = true;
      inner.position = glm::vec3(i * 500.0f, 0.0f, 0.0f);
      s_App->assembly->AddOccurrence(inner);
    }
    const size_t topIdx = ui::AddAssembly(*s_App, "Top");
    ui::SetActivePart(*s_App, topIdx);
    Occurrence unit;
    unit.name = "Unit1";
    unit.partId = s_App->parts[unitIdx].id;
    unit.refKind = OccurrenceRef::Assembly;
    s_App->assembly->AddOccurrence(unit);
    ctx->Yield(3);

    // Each leaf knows where it sits inside the unit — 0 and 500 apart.
    std::vector<float> localX;
    for (const ui::DocumentRenderMesh& m : s_App->gpu.documentMeshes)
      localX.push_back(m.localXf[3].x);
    IM_CHECK_EQ(localX.size(), (size_t)2);
    IM_CHECK(std::abs(std::abs(localX[0] - localX[1]) - 500.0f) < 1e-3f);

    // Move the unit the way a drag does, and the composed transforms must
    // stay 500 apart rather than both landing on the new origin.
    Occurrence* placed =
        s_App->assembly->FindById(s_App->assembly->GetOccurrences()[0].id);
    placed->position = glm::vec3(1000.0f, 0.0f, 0.0f);
    ui::PushOccurrenceLive(*s_App, placed->id);
    ctx->Yield();
    // Ask the RENDERER what it is drawing, not the arithmetic this test
    // could do itself — the first version of this check recomputed
    // base * localXf and passed with the fix reverted.
    std::vector<float> worldX;
    for (const ui::DocumentRenderMesh& m : s_App->gpu.documentMeshes) {
      const auto xf = s_App->meshRenderer->GetInstanceTransform(m.meshId);
      IM_CHECK_SILENT(xf.has_value());
      worldX.push_back((*xf)[3].x);
    }
    IM_CHECK_EQ(worldX.size(), (size_t)2);
    IM_CHECK(std::abs(std::abs(worldX[0] - worldX[1]) - 500.0f) < 1e-3f);
    IM_CHECK(std::abs(std::min(worldX[0], worldX[1]) - 1000.0f) < 1e-3f);
  };

  // Mating onto a face INSIDE a placed unit, through the viewport. The core
  // could express it (Connector::innerPath, v57) but nothing could produce
  // one: both pickers resolved the hit occurrence through PartDocById, which
  // is null for a sub-assembly, so a click inside a placed unit returned no
  // candidate at all and the mate tool simply ignored it.
  t = IM_REGISTER_TEST(engine, "assembly", "mate_picks_a_face_inside_a_unit");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t unitIdx = ui::AddAssembly(*s_App, "Unit");
    ui::SetActivePart(*s_App, unitIdx);
    Occurrence inner;
    inner.name = "Inner";
    inner.partId = s_App->parts[0].id;
    inner.fixed = true;
    const uint64_t innerId = s_App->assembly->AddOccurrence(inner);
    const size_t topIdx = ui::AddAssembly(*s_App, "Top");
    ui::SetActivePart(*s_App, topIdx);
    Occurrence unit;
    unit.name = "Unit1";
    unit.partId = s_App->parts[unitIdx].id;
    unit.refKind = OccurrenceRef::Assembly;
    unit.fixed = true;
    s_App->assembly->AddOccurrence(unit);
    ctx->Yield(3);

    // Aim at the unit's geometry and ask the mate picker what is there.
    glm::vec3 bmin, bmax;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, bmin, bmax));
    const glm::vec2 screen =
        ui::WorldToScreen(*s_App,
                          glm::vec3(bmax.x, bmax.y, (bmin.z + bmax.z) * 0.5f) -
                              glm::vec3(0.1f, 0.1f, 0.0f)) -
        s_App->viewportPos;
    const Ray ray = s_App->faceSelector->ScreenToWorldRay(
        screen.x, screen.y, static_cast<int>(s_App->viewportSize.x),
        static_cast<int>(s_App->viewportSize.y), *s_App->camera);
    ui::AssemblyFacePick pick;
    IM_CHECK(ui::PickAssemblyFace(*s_App, ray, pick)); // was false: no pick
    IM_CHECK(pick.occurrenceId == s_App->assembly->GetOccurrences()[0].id);
    IM_CHECK(!pick.face.name.empty());
    // ...and it says WHICH leaf, which is what the connector needs.
    IM_CHECK_EQ(pick.innerPath.size(), (size_t)1);
    IM_CHECK(pick.innerPath[0] == innerId);
  };

  // A mirrored occurrence (docs/assemblies/README.md#mirrored-occurrences)
  // is drawn and picked as its part's opposite hand: the box the renderer
  // drew is the part's reflected about its XZ plane, a pick on it names its
  // occurrence and a face, and a connector on that face stands on the
  // mirror image.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_mirrored_occurrence_draws_and_picks_its_mirror");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // Off its XZ plane, so its mirror image is somewhere else.
    s_App->commands->Execute(
        std::make_unique<AddFeatureCommand>(std::make_unique<BoxFeature>(
            "Box", glm::dvec3(0.0, 3.0, 0.0), 2.0, 2.0, 2.0)),
        *Doc());
    ctx->Yield(2);
    glm::dvec3 plo, phi;
    IM_CHECK(
        Measure::WorldBounds(Doc()->GetBodies(), glm::dmat4(1.0), plo, phi));
    IM_CHECK(plo.y > 1.0); // wholly on the +y side of its XZ plane
    const size_t asmIdx = ui::AddAssembly(*s_App, "Mirror");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence box;
    box.name = "Box RH";
    box.partId = s_App->parts[0].id;
    box.fixed = true;
    box.mirror = true;
    const uint64_t occId = s_App->assembly->AddOccurrence(box);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    glm::vec3 lo, hi;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, lo, hi));
    IM_CHECK(std::abs(lo.y + phi.y) < 1e-3); // drawn reflected
    IM_CHECK(std::abs(hi.y + plo.y) < 1e-3);
    ui::FitCameraToDocument(*s_App);
    s_App->camera->StopAnimation();
    ctx->Yield(3);
    const glm::vec2 screen =
        ui::WorldToScreen(*s_App, (lo + hi) * 0.5f) - s_App->viewportPos;
    const Ray ray = s_App->faceSelector->ScreenToWorldRay(
        screen.x, screen.y, static_cast<int>(s_App->viewportSize.x),
        static_cast<int>(s_App->viewportSize.y), *s_App->camera);
    ui::AssemblyFacePick pick;
    IM_CHECK(ui::PickAssemblyFace(*s_App, ray, pick));
    IM_CHECK(pick.occurrenceId == occId);
    IM_CHECK(!pick.face.name.empty());
    Connector c;
    c.occurrenceId = occId;
    c.anchor.face = pick.face;
    const auto frame = ui::ConnectorWorldFrame(*s_App, c);
    IM_CHECK(frame.has_value());
    const glm::dvec3 at((*frame)[3]);
    IM_CHECK(at.y < -plo.y + 1e-6 && at.y > -phi.y - 1e-6); // on the mirror
  };

  // Hovering an occurrence lights the WHOLE of it. It lit only the face
  // under the cursor before — a patch on a part, and nothing at all on a
  // glass pane, whose highlight tint the blend throws away at its own alpha.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "hovering_an_occurrence_lights_all_of_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Hover");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence box;
    box.name = "Box";
    box.partId = s_App->parts[0].id;
    box.fixed = true;
    const uint64_t occId = s_App->assembly->AddOccurrence(box);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    glm::vec3 lo, hi;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, lo, hi));
    const glm::vec3 mid = (lo + hi) * 0.5f;
    // FIT, not a camera placed by hand: a 2 mm box 400 mm away is six
    // pixels, and a hover that misses proves nothing.
    ui::FitCameraToDocument(*s_App);
    s_App->camera->StopAnimation();
    ctx->Yield(3);
    const ImVec2 at = WorldToWindow(mid);
    ctx->LogDebug("meshes %d, bounds (%.1f %.1f %.1f)-(%.1f %.1f %.1f), "
                  "viewport (%.0f %.0f)+(%.0f %.0f), at (%.0f %.0f)",
                  (int)s_App->gpu.documentMeshes.size(), lo.x, lo.y, lo.z, hi.x,
                  hi.y, hi.z, s_App->viewportPos.x, s_App->viewportPos.y,
                  s_App->viewportSize.x, s_App->viewportSize.y, at.x, at.y);
    ctx->MouseMoveToPos(at);
    ctx->Yield(2);
    size_t lit = 0;
    for (const ui::DocumentRenderMesh& m : s_App->gpu.documentMeshes) {
      if (m.occurrenceId != occId)
        continue;
      const glm::uvec2 range =
          s_App->meshRenderer->InstanceHoverRange(m.meshId);
      IM_CHECK_EQ(range.x, 0u);
      IM_CHECK(range.y > 12u); // a box FACE is 6 vertices; the box is 36
      lit++;
    }
    IM_CHECK(lit > 0); // the cursor found it at all
  };

  // Right-clicking a part IN THE VIEWPORT opens the menu its row has: the
  // part is under the cursor, and reaching its verbs meant finding its row.
  // The right button also orbits, so only a click opens it: a drag turns the
  // view and opens nothing, and empty space opens nothing either.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "right_click_a_part_in_the_viewport");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Menu");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence box;
    box.name = "Box";
    box.partId = s_App->parts[0].id;
    box.fixed = true;
    const uint64_t occId = s_App->assembly->AddOccurrence(box);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    ui::FitCameraToDocument(*s_App);
    s_App->camera->StopAnimation();
    ctx->Yield(3);
    glm::vec3 lo, hi;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, lo, hi));
    const ImVec2 at = WorldToWindow((lo + hi) * 0.5f);
    const auto menuOpen = [&] {
      return ctx->UiContext->OpenPopupStack.Size > 0;
    };

    // A drag from the part orbits and opens nothing.
    const glm::vec3 eye = s_App->camera->GetPosition();
    ctx->MouseMoveToPos(at);
    ctx->MouseDown(ImGuiMouseButton_Right);
    ctx->MouseMoveToPos(ImVec2(at.x + 80.0f, at.y + 40.0f));
    ctx->MouseUp(ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(glm::length(s_App->camera->GetPosition() - eye) > 0.1f);
    IM_CHECK(!menuOpen());
    ui::FitCameraToDocument(*s_App);
    s_App->camera->StopAnimation();
    ctx->Yield(3);
    const ImVec2 back = WorldToWindow((lo + hi) * 0.5f);

    // Empty space: nothing to name, so no menu (and nothing selected).
    // (Off to the left, clear of the controls overlay in the bottom corner.)
    ctx->MouseMoveToPos(
        ImVec2(s_App->viewportPos.x + s_App->viewportSize.x * 0.1f,
               s_App->viewportPos.y + s_App->viewportSize.y * 0.3f));
    IM_CHECK(!ImGui::GetIO().WantCaptureMouse); // really over the viewport
    ctx->MouseClick(ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(!menuOpen());

    // A click on the part: it becomes the selection, the menu names it, and
    // the camera did not move under the click.
    ctx->MouseMoveToPos(back);
    const glm::vec3 still = s_App->camera->GetPosition();
    ctx->MouseClick(ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(menuOpen());
    IM_CHECK(glm::length(s_App->camera->GetPosition() - still) < 1e-4f);
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, occId));
    ImGuiWindow* popup = ctx->UiContext->OpenPopupStack.back().Window;
    IM_CHECK_SILENT(popup != nullptr);
    const std::string menu = std::string("//") + popup->Name;
    IM_CHECK(ctx->ItemExists((menu + "/Hide occurrence###occ_hide").c_str()));
    IM_CHECK(ctx->ItemExists((menu + "/###occ_delete").c_str()));

    // ...and its verbs are the row's: Hide hides it.
    ctx->ItemClick((menu + "/###occ_hide").c_str());
    ctx->Yield(2);
    IM_CHECK(!s_App->assembly->FindById(occId)->visible);
    IM_CHECK(!menuOpen());
  };

  // Under a preset whose ROTATE is the right button (Onshape's, with no
  // middle-button orbit to fall back on), a right CLICK on a part is still
  // its menu and moves nothing, and a right drag still turns the view.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "right_click_menu_under_a_right_orbit_preset");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    std::string error;
    IM_CHECK(settings::ApplyJson(s_App->settings, {{"nav_preset", "onshape"}},
                                 &error));
    IM_CHECK(s_App->settings.navOrbit[0] == "right");
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Menu");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence box;
    box.name = "Box";
    box.partId = s_App->parts[0].id;
    box.fixed = true;
    const uint64_t occId = s_App->assembly->AddOccurrence(box);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    ui::FitCameraToDocument(*s_App);
    s_App->camera->StopAnimation();
    ctx->Yield(3);
    glm::vec3 lo, hi;
    IM_CHECK(ui::VisibleSceneBounds(*s_App, lo, hi));
    const ImVec2 at = WorldToWindow((lo + hi) * 0.5f);
    const auto menuOpen = [&] {
      return ctx->UiContext->OpenPopupStack.Size > 0;
    };

    ctx->MouseMoveToPos(at);
    const glm::vec3 still = s_App->camera->GetPosition();
    ctx->MouseClick(ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(menuOpen());
    IM_CHECK(glm::length(s_App->camera->GetPosition() - still) < 1e-4f);
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, occId));
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield(2);
    IM_CHECK(!menuOpen());

    ctx->MouseMoveToPos(at);
    ctx->MouseDown(ImGuiMouseButton_Right);
    ctx->MouseMoveToPos(ImVec2(at.x + 80.0f, at.y + 40.0f));
    ctx->MouseUp(ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(glm::length(s_App->camera->GetPosition() - still) > 0.1f);
    IM_CHECK(!menuOpen());
  };

  // A part picked in the VIEWPORT is highlighted in a row that may be far
  // off the end of the list, where nobody sees it. The panel scrolls to it.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "the_list_scrolls_to_a_part_picked_elsewhere");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Long");
    ui::SetActivePart(*s_App, asmIdx);
    uint64_t last = 0;
    for (int i = 0; i < 60; i++) {
      Occurrence o;
      o.name = "Box " + std::to_string(i);
      o.partId = s_App->parts[0].id;
      o.fixed = true;
      last = s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(3);
    ImGuiWindow* panel = ctx->WindowInfo("//###Model").Window;
    IM_CHECK(panel != nullptr);
    IM_CHECK(panel->Scroll.y < 1.0f); // nothing picked: at the top

    // As a viewport pick does it — the row is far below the fold.
    ui::SelectOccurrence(*s_App, last);
    ctx->Yield(3);
    IM_CHECK(panel->Scroll.y > 1.0f);

    // ONCE, though: scrolled away with the same part still selected, the
    // list stays where it was put rather than dragging itself back.
    panel->Scroll.y = 0.0f;
    ctx->Yield(3);
    IM_CHECK(panel->Scroll.y < 1.0f);
  };

  // Add relation (docs/assemblies/relations.md#in-the-app): a gear pair
  // made in the window from its teeth, the ratio derived and shown, and
  // one undo step.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_gear_from_teeth");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 2, false);
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    IM_CHECK(s_App->asmNewRelation);
    // Teeth have no default: the window refuses until they are given.
    IM_CHECK(!s_App->asmEditRefusal.empty());
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick(RelCombo("rel_new_a", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_new_b", m[1]).c_str());
    ctx->ItemInputValue("###rel_teeth_a", "14");
    ctx->ItemInputValue("###rel_teeth_b", "28");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK(!s_App->asmNewRelation);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Gear);
    IM_CHECK_EQ(r.teethA, 14);
    IM_CHECK_EQ(r.teethB, 28);
    IM_CHECK(std::abs(r.ratio + 0.5) < 1e-12);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    // Turning the driver turns the driven gear the other way, at half.
    s_App->assembly->FindMateById(m[0])->rotation = 0.4;
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    IM_CHECK(std::abs(s_App->assembly->FindMateById(m[1])->rotation + 0.2) <
             1e-9);
    // The row says what it was made from, and the editor edits the teeth.
    const std::string row = "//###Model/###rel_row_" + std::to_string(r.id);
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_teeth_a"));
    IM_CHECK(!ctx->ItemExists("//###ToolWindow/###rel_ratio"));
    ctx->ItemInputValue("//###ToolWindow/###rel_teeth_b", "42");
    ctx->Yield(2);
    IM_CHECK(std::abs(s_App->assembly->GetRelations()[0].ratio + 14.0 / 42.0) <
             1e-12);
    ctx->ItemClick("//###ToolWindow/###rel_edit_done");
    ctx->Yield();
  };

  // An internal gear turns the same way round.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_internal_gear");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 2, false);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_internal");
    ctx->ComboClick(RelCombo("rel_new_a", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_new_b", m[1]).c_str());
    ctx->ItemInputValue("###rel_teeth_a", "13");
    ctx->ItemInputValue("###rel_teeth_b", "40");
    ctx->Yield(2);
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.internal);
    IM_CHECK(std::abs(r.ratio - 13.0 / 40.0) < 1e-12);
  };

  // A cam contact (docs/assemblies/relations.md#contact): picked from the
  // mates, refused while gravity cannot say which way the follower is held
  // (its slide is horizontal), and made once the sense is stated; the
  // follower then stands on the eccentric.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_cam_contact");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    // An eccentric disc: radius 5, its centre 2 off the part's Z axis.
    Doc()->AddFeature(std::make_unique<CylinderFeature>(
        "Eccentric", glm::vec3(2, 0, 0), glm::vec3(0, 0, 1), 5.0, 4.0));
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Cam rig");
    ui::SetActivePart(*s_App, asmIdx);
    const auto place = [](const char* name, bool fixed, glm::dquat q) {
      Occurrence o;
      o.name = name;
      o.partId = s_App->parts[0].id;
      o.fixed = fixed;
      o.orientation = q;
      return s_App->assembly->AddOccurrence(o);
    };
    const auto mate = [](MateType type, uint64_t a, uint64_t b) {
      Mate m;
      m.type = type;
      m.a.occurrenceId = a;
      m.a.anchor.origin = true;
      m.b.occurrenceId = b;
      m.b.anchor.origin = true;
      m.flipped = false;
      return s_App->assembly->AddMate(m);
    };
    const glm::dquat none(1, 0, 0, 0);
    const uint64_t housing = place("Housing", true, none);
    // The guide's Z along world +X: the follower slides across the axle.
    const uint64_t guide =
        place("Guide", true, glm::angleAxis(M_PI / 2, glm::dvec3(0, 1, 0)));
    const uint64_t cam = place("Cam", false, none);
    const uint64_t fol = place("Follower", false, none);
    const uint64_t axle = mate(MateType::Revolute, housing, cam);
    const uint64_t slide = mate(MateType::Slider, guide, fol);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_contact");
    ctx->ComboClick(RelCombo("rel_new_a", axle).c_str());
    ctx->ComboClick(RelCombo("rel_new_b", slide).c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("toward") != std::string::npos);
    ctx->ComboClick("###rel_toward/Negative");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Contact);
    IM_CHECK_EQ(r.toward, -1);
    IM_CHECK_STR_EQ(r.error.c_str(), "");
    // At a quarter turn the eccentric's rightmost point is 5 out.
    s_App->assembly->FindMateById(axle)->rotation = M_PI / 2;
    ui::SolveActiveAssemblyDriven(*s_App, axle, MateDof::Rotation);
    IM_CHECK(std::abs(s_App->assembly->FindMateById(slide)->offset - 5.0) <
             1e-3);
    // Its editor has no ratio and no phase: the shapes decide.
    const std::string row = "//###Model/###rel_row_" + std::to_string(r.id);
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(!ctx->ItemExists("//###ToolWindow/###rel_ratio"));
    IM_CHECK(!ctx->ItemExists("//###ToolWindow/###rel_phase"));
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_toward_edit"));
  };

  // A Geneva carry (docs/assemblies/relations.md#intermittent): refused
  // until its slots are given, made where the parts stand, and stepping
  // the wheel once a turn of the driver.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_geneva_carry");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 2, false);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_geneva");
    ctx->ComboClick(RelCombo("rel_new_a", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_new_b", m[1]).c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("slot") != std::string::npos);
    ctx->ItemInputValue("###rel_slots", "3");
    ctx->ItemInputValue("###rel_start", "-12");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Intermittent);
    IM_CHECK_EQ(r.intermittent.slots, 3);
    IM_CHECK(std::abs(r.intermittent.step + 120.0) < 1e-12);
    IM_CHECK(std::abs(r.intermittent.startDeg + 12.0) < 1e-12);
    IM_CHECK(r.error.empty());
    // Made where it stands: nothing moved. Then a turn back of the driver,
    // clear of the window, is one step on.
    s_App->assembly->FindMateById(m[0])->rotation = angles::ToRadians(-180.0);
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    const double b1 = s_App->assembly->FindMateById(m[1])->rotation;
    s_App->assembly->FindMateById(m[0])->rotation = angles::ToRadians(-540.0);
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    const double b2 = s_App->assembly->FindMateById(m[1])->rotation;
    IM_CHECK(std::abs(angles::ToDegrees(b2 - b1) - 120.0) < 1e-6);
    // The editor edits its timing, and has no ratio.
    const std::string row = "//###Model/###rel_row_" + std::to_string(r.id);
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(!ctx->ItemExists("//###ToolWindow/###rel_ratio"));
    ctx->ItemInputValue("//###ToolWindow/###rel_start", "-10");
    ctx->Yield(2);
    IM_CHECK(std::abs(s_App->assembly->GetRelations()[0].intermittent.startDeg +
                      10.0) < 1e-12);
    ctx->ItemClick("//###ToolWindow/###rel_edit_done");
    ctx->Yield();
  };

  // An epicyclic train with two planets, made in the window: turning the
  // sun turns the carrier at zs/(zs+zr) with the ring held, and the planet
  // on it.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_epicyclic_planets");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // sun, ring, carrier on the housing; a planet on the carrier.
    const std::vector<uint64_t> m = RelationRig(ctx, 3, true);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_epicyclic");
    ctx->ComboClick(RelCombo("rel_sun", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_ring", m[1]).c_str());
    ctx->ComboClick(RelCombo("rel_carrier", m[2]).c_str());
    ctx->ItemInputValue("###rel_teeth_sun", "14");
    ctx->ItemInputValue("###rel_teeth_ring", "40");
    ctx->ItemClick("###rel_planet_add");
    ctx->Yield(2);
    ctx->ComboClick(RelCombo("rel_planet_mate", m[3]).c_str());
    ctx->ItemInputValue("###rel_planet_teeth", "13");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)2);
    IM_CHECK(s_App->assembly->GetRelations()[0].kind ==
             RelationKind::Epicyclic);
    IM_CHECK(s_App->assembly->GetRelations()[1].kind == RelationKind::Planet);
    s_App->assembly->FindMateById(m[0])->rotation = 0.9;
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    ctx->Yield(2);
    const double carrier = 0.9 * 14.0 / 54.0;
    const auto rot = [](uint64_t id) {
      return s_App->assembly->FindMateById(id)->rotation;
    };
    IM_CHECK(std::abs(rot(m[1])) < 1e-12); // the ring, held
    IM_CHECK(std::abs(rot(m[2]) - carrier) < 1e-9);
    IM_CHECK(std::abs(rot(m[3]) + 14.0 / 13.0 * (0.9 - carrier)) < 1e-9);
    for (const Relation& r : s_App->assembly->GetRelations())
      IM_CHECK_STR_EQ(r.error.c_str(), "");
    // The row's tail says what was written, and the editor shows members.
    ctx->ItemDoubleClick(("//###Model/###rel_row_" +
                          std::to_string(s_App->assembly->GetRelations()[0].id))
                             .c_str());
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_term_0"));
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_teeth_ring"));
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_constant"));
    ctx->ItemClick("//###ToolWindow/###rel_edit_done");
    ctx->Yield();
  };

  // Stepped planets, made in the window
  // (docs/assemblies/relations.md#stepped-planets): the planet's two gears
  // are given as they are cut, and the carrier turns at
  // 1 + zr*zp1/(zs*zp2) with the ring held.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_stepped_planets");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 3, true);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_epicyclic");
    ctx->ComboClick(RelCombo("rel_sun", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_ring", m[1]).c_str());
    ctx->ComboClick(RelCombo("rel_carrier", m[2]).c_str());
    ctx->ItemInputValue("###rel_teeth_sun", "18");
    ctx->ItemInputValue("###rel_teeth_ring", "72");
    ctx->ItemClick("###rel_stepped");
    ctx->Yield(2);
    ctx->ItemInputValue("###rel_teeth_planet_sun", "30");
    ctx->Yield(2);
    // One count alone is not a stepped planet: said, and not accepted.
    IM_CHECK(s_App->asmEditRefusal.find("ring's") != std::string::npos);
    ctx->ItemInputValue("###rel_teeth_planet_ring", "18");
    ctx->ItemClick("###rel_planet_add");
    ctx->Yield(2);
    // A stepped planet's row has no teeth of its own: they are the sun's.
    IM_CHECK(!ctx->ItemExists("###rel_planet_teeth"));
    ctx->ComboClick(RelCombo("rel_planet_mate", m[3]).c_str());
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)2);
    const Relation willis = s_App->assembly->GetRelations()[0];
    IM_CHECK_EQ(willis.planetTeethSun, 30);
    IM_CHECK_EQ(willis.planetTeethRing, 18);
    IM_CHECK_EQ(s_App->assembly->GetRelations()[1].terms[2].teeth, 30);
    s_App->assembly->FindMateById(m[0])->rotation = 1.2;
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    ctx->Yield(2);
    const auto rot = [](uint64_t id) {
      return s_App->assembly->FindMateById(id)->rotation;
    };
    const double design = 1.0 + 72.0 * 30.0 / (18.0 * 18.0);
    IM_CHECK(std::abs(rot(m[1])) < 1e-12);
    IM_CHECK(std::abs(rot(m[2]) * design - 1.2) < 1e-9);
    IM_CHECK(std::abs(rot(m[3]) + 18.0 / 30.0 * (1.2 - rot(m[2]))) < 1e-9);
    // The editor shows the two counts and edits them.
    ctx->ItemDoubleClick(
        ("//###Model/###rel_row_" + std::to_string(willis.id)).c_str());
    ctx->Yield(2);
    ctx->ItemInputValue("//###ToolWindow/###rel_teeth_planet_ring", "20");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetRelations()[0].planetTeethRing, 20);
    IM_CHECK(std::abs(s_App->assembly->GetRelations()[0].terms[1].coefficient -
                      72.0 * 30.0 / 20.0) < 1e-9);
    ctx->ItemClick("//###ToolWindow/###rel_edit_done");
    ctx->Yield();
  };

  // A linear between two TURNS, made in the window: two arms' pivots, -1:1,
  // as a roll coupling (docs/assemblies/relations.md#linear).
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_linear_turns");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 2, false);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_linear");
    ctx->ComboClick("###rel_linear_moves/Turns");
    ctx->Yield(2);
    ctx->ComboClick(RelCombo("rel_new_a", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_new_b", m[1]).c_str());
    ctx->ItemInputValue("###rel_new_ratio", "-1");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Linear);
    IM_CHECK(r.dofA == MateDof::Rotation && r.dofB == MateDof::Rotation);
    s_App->assembly->FindMateById(m[0])->rotation = 0.25;
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    ctx->Yield(2);
    IM_CHECK(std::abs(s_App->assembly->FindMateById(m[1])->rotation + 0.25) <
             1e-9);
    IM_CHECK_STR_EQ(s_App->assembly->GetRelations()[0].error.c_str(), "");
  };

  // A sum of two inputs, made in the window
  // (docs/assemblies/relations.md#sum): the third arm turns at half the
  // first's and half the second's, forward only, one undo step.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_sum_of_two");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 3, false);
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_sum");
    ctx->Yield(2);
    // Nothing typed: refused until its members are picked.
    IM_CHECK(s_App->asmEditRefusal.find("pick the") != std::string::npos);
    ctx->ComboClick(RelCombo("rel_sum_x", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_y", m[1]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_b", m[0]).c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("is both") != std::string::npos);
    ctx->ComboClick(RelCombo("rel_sum_b", m[2]).c_str());
    ctx->ItemInputValue("###rel_sum_ratio_x", "0.5");
    ctx->ItemInputValue("###rel_sum_ratio_y", "0.5");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Sum);
    IM_CHECK_EQ(r.terms.size(), (size_t)3);
    s_App->assembly->FindMateById(m[0])->rotation = 0.4;
    s_App->assembly->FindMateById(m[1])->rotation = 0.2;
    ui::SolveActiveAssemblyDriven(*s_App, m[0], MateDof::Rotation);
    ctx->Yield(2);
    IM_CHECK(std::abs(s_App->assembly->FindMateById(m[2])->rotation - 0.3) <
             1e-9);
    IM_CHECK_STR_EQ(s_App->assembly->GetRelations()[0].error.c_str(), "");
    // The editor shows its ratios and phase, not a constant.
    const std::string row = "//###Model/###rel_row_" + std::to_string(r.id);
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###rel_phase"));
    ctx->ItemClick("//###ToolWindow/###rel_edit_done");
    ctx->Yield();
  };

  // A sum made in the window with its defaults moves nothing, wherever the
  // mates stand: its phase starts where the three are, as add_relation's
  // does (docs/assemblies/relations.md#sum), and is the same number.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_sum_keeps_the_pose");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 3, false);
    const double at[3] = {0.3, -0.2, 0.7};
    for (int k = 0; k < 3; k++)
      s_App->assembly->FindMateById(m[k])->rotation = at[k];
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(2);
    // What add_relation makes of the same inputs, given no phase.
    const nlohmann::json params = {
        {"type", "sum"},
        {"inputs",
         {{{"mate", m[0]}, {"ratio", 0.5}}, {{"mate", m[1]}, {"ratio", 0.5}}}},
        {"b", m[2]}};
    remote::RpcParams rp(params);
    IM_CHECK(remote::HandleAssemblyRpc(*s_App, "add_relation", rp).has_value());
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const double rpcPhase = s_App->assembly->GetRelations()[0].phase.value;
    IM_CHECK(
        s_App->assembly->RemoveRelation(s_App->assembly->GetRelations()[0].id));
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(2);
    std::vector<std::pair<uint64_t, glm::dmat4>> before;
    for (const Occurrence& o : s_App->assembly->GetOccurrences())
      before.emplace_back(o.id, o.Rigid());

    ctx->SetRef("//##MainMenuBar");
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_sum");
    ctx->ComboClick(RelCombo("rel_sum_x", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_y", m[1]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_b", m[2]).c_str());
    ctx->ItemInputValue("###rel_sum_ratio_x", "0.5");
    ctx->ItemInputValue("###rel_sum_ratio_y", "0.5");
    ctx->Yield(2);
    // The field shows where they stand, in degrees: 0.7 - 0.15 + 0.1 rad.
    IM_CHECK(std::abs(s_App->relationDraft.phase - glm::degrees(0.65)) < 1e-9);
    IM_CHECK_STR_EQ(s_App->asmEditRefusal.c_str(), "");
    ctx->ItemClick("###rel_new_accept");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)1);
    const Relation& r = s_App->assembly->GetRelations()[0];
    IM_CHECK(r.kind == RelationKind::Sum);
    IM_CHECK(std::abs(r.phase.value - rpcPhase) < 1e-12);
    IM_CHECK_STR_EQ(r.error.c_str(), "");
    for (int k = 0; k < 3; k++)
      IM_CHECK(std::abs(s_App->assembly->FindMateById(m[k])->rotation - at[k]) <
               1e-9);
    for (const auto& [id, rigid] : before) {
      const Occurrence* o = s_App->assembly->FindById(id);
      IM_CHECK(o != nullptr);
      for (int c = 0; c < 4; c++)
        for (int row = 0; row < 4; row++)
          IM_CHECK(std::abs(o->Rigid()[c][row] - rigid[c][row]) < 1e-9);
    }
    // A phase typed is the phase made, wherever the members stand.
    IM_CHECK(s_App->assembly->RemoveRelation(r.id));
    ui::SolveActiveAssembly(*s_App);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_sum");
    ctx->ComboClick(RelCombo("rel_sum_x", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_y", m[1]).c_str());
    ctx->ComboClick(RelCombo("rel_sum_b", m[2]).c_str());
    ctx->ItemInputValue("###rel_new_phase", "10");
    ctx->ItemInputValue("###rel_sum_ratio_x", "0.5");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->relationDraft.phase, 10.0);
    ctx->ItemClick("###rel_new_cancel");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield();
  };

  // What the window refuses, it says on its red line, and Accept makes
  // nothing: a member not picked, one mate used twice.
  t = IM_REGISTER_TEST(engine, "assembly", "add_relation_refusals");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> m = RelationRig(ctx, 3, false);
    ctx->ItemClick("//###Model/###rel_add");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###rel_kind/###rel_kind_epicyclic");
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("sun") != std::string::npos);
    ctx->ComboClick(RelCombo("rel_sun", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_ring", m[0]).c_str());
    ctx->ComboClick(RelCombo("rel_carrier", m[2]).c_str());
    ctx->ItemInputValue("###rel_teeth_sun", "14");
    ctx->ItemInputValue("###rel_teeth_ring", "40");
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("both the sun and the ring") !=
             std::string::npos);
    ctx->ItemClick("###rel_new_accept"); // disabled: nothing happens
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)0);
    IM_CHECK(s_App->asmNewRelation);
    // A gear's teeth that are not whole.
    ctx->ComboClick("###rel_kind/###rel_kind_gear");
    ctx->ItemInputValue("###rel_teeth_a", "13.5");
    ctx->ItemInputValue("###rel_teeth_b", "40");
    ctx->Yield(2);
    IM_CHECK(s_App->asmEditRefusal.find("whole number") != std::string::npos);
    ctx->ItemClick("###rel_new_cancel");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    IM_CHECK(!s_App->asmNewRelation);
    IM_CHECK_EQ(s_App->assembly->RelationCount(), (size_t)0);
  };

  // A relation row can be PICKED, like an occurrence or a mate. It was the
  // one row in this panel that could not be, so nothing could point at the
  // relation it was talking about.
  t = IM_REGISTER_TEST(engine, "assembly", "a_relation_row_is_selectable");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Related");
    ui::SetActivePart(*s_App, asmIdx);
    uint64_t occs[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
      Occurrence o;
      o.name = i == 0 ? "A" : "B";
      o.partId = s_App->parts[0].id;
      o.fixed = i == 0;
      occs[i] = s_App->assembly->AddOccurrence(o);
    }
    Mate axle;
    axle.type = MateType::Revolute;
    axle.a.occurrenceId = occs[0];
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = occs[1];
    axle.b.anchor.origin = true;
    axle.flipped = false;
    const uint64_t mateId = s_App->assembly->AddMate(axle);
    Relation gear;
    gear.kind = RelationKind::Gear;
    gear.name = "the pair";
    gear.mateA = mateId;
    gear.mateB = mateId;
    gear.dofA = gear.dofB = MateDof::Rotation;
    gear.ratio = -2.0;
    const uint64_t relId = s_App->assembly->AddRelation(gear);
    ui::SelectOccurrence(*s_App, occs[1]);
    ctx->Yield(3);

    ctx->ItemClick(("//###Model/###rel_row_" + std::to_string(relId)).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(ui::SelectedRelationId(*s_App), relId);
    // Kind-scoped, as a mate's selection is: picking a relation does not
    // drop the part you had selected with it.
    IM_CHECK_EQ(ui::SelectedOccurrenceId(*s_App), occs[1]);
  };

  // A mate row is a LIST row like any other now: clicking the selected one
  // clears it (which is how the editor underneath goes away), and Delete
  // removes what is picked. Both were missing — a mate could only be put
  // away by selecting a different one, and only deleted from its own button.
  t = IM_REGISTER_TEST(engine, "assembly", "a_mate_row_closes_and_deletes");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    ctx->Yield();
    const size_t asmIdx = ui::AddAssembly(*s_App, "Mated");
    ui::SetActivePart(*s_App, asmIdx);
    uint64_t occs[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
      Occurrence o;
      o.name = i == 0 ? "A" : "B";
      o.partId = s_App->parts[0].id;
      o.fixed = i == 0;
      occs[i] = s_App->assembly->AddOccurrence(o);
    }
    Mate axle;
    axle.type = MateType::Revolute;
    axle.a.occurrenceId = occs[0];
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = occs[1];
    axle.b.anchor.origin = true;
    axle.flipped = false;
    const uint64_t mateId = s_App->assembly->AddMate(axle);
    ctx->Yield(3);
    const std::string row = "//###Model/###mate_row_" + std::to_string(mateId);

    // Click: selected. The editor is no longer inline under the list
    // (docs/ui/panels.md#assembly-tab-the-model-panel) -- a click selects and
    // nothing grows under the cursor.
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(ui::SelectedMateId(*s_App), mateId);
    IM_CHECK(!s_App->mateTool.active);

    // Click the same row again: cleared.
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(ui::SelectedMateId(*s_App), (uint64_t)0);

    // Double-click: the mate's editor, floating -- Edit Mate, with its name.
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->mateTool.active);
    IM_CHECK_EQ(s_App->mateTool.editMateId, mateId);
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###mate_name"));
    ctx->ItemClick("//###ToolWindow/###mate_close");
    ctx->Yield(2);
    IM_CHECK(!s_App->mateTool.active);
    s_App->selection.items.clear(); // the double-click left it selected
    ctx->Yield();

    // Delete takes the selected mate — it used to reach occurrences only, so
    // this key did nothing at all with a mate picked.
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)1);
    ctx->KeyPress(ImGuiKey_Delete);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)0);
    IM_CHECK_EQ(ui::SelectedMateId(*s_App), (uint64_t)0);
    // The parts it held are still there: deleting a mate frees them, it does
    // not take them with it.
    IM_CHECK_EQ(s_App->assembly->OccurrenceCount(), (size_t)2);
  };

  // Refine's whole point is the seam a boolean leaves behind: count the
  // B-Rep faces through the render mesh, which needs no naming.
  t = IM_REGISTER_TEST(engine, "isolation", "a_messy_test_leaks_nothing");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Mess", glm::vec3(0, 0, 0), 5, 5, 5));
    ctx->Yield(2);

    s_App->sectionToolOpen = true;
    s_App->camToolOpen = true;
    s_App->measure.active = true;
    s_App->showCog = true;
    s_App->perfHudOpen = true;
    s_App->settings.terminalPanel = true; // also forks a shell
    ui::AddSection(*s_App, 0);
    ctx->Yield(6);

    // And take the shared dock tab away from the model tree, which is the
    // specific leak that broke three unrelated tests.
    if (ImGuiWindow* cam = ImGui::FindWindowByName(ui::kPanelCam))
      if (cam->DockNode != nullptr) {
        ctx->ItemClick(cam->TabId);
        ctx->Yield(2);
      }
    IM_CHECK(s_App->camToolOpen); // the mess is real, not a no-op
    // Deliberately no cleanup.
  };

  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_ring_drag_unwraps_past_half_a_turn");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // A drag-within-mate on a revolute ring measured its angle from the grab
    // with atan2, which wraps at +-pi: the DOF jumped a full turn when the
    // cursor crossed that line. Invisible on a gear (every tooth is
    // periodic), a 226 mm leap on the rack it drives — reported from the
    // gear train as "if I keep turning it jumps back". One drag through 300
    // degrees must land at 300 degrees, not -60.
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t partSlotId = s_App->parts[0].id;
    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence base;
    base.partId = partSlotId;
    base.fixed = true;
    const uint64_t baseId = s_App->assembly->AddOccurrence(base);
    Occurrence spinner;
    spinner.partId = partSlotId;
    const uint64_t spinId = s_App->assembly->AddOccurrence(spinner);
    Mate axle;
    axle.type = MateType::Revolute;
    axle.a.occurrenceId = baseId;
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = spinId;
    axle.b.anchor.origin = true;
    axle.flipped = false;
    axle.offset = 6.0f; // seated up the axis: the ring must follow the part
    const uint64_t axleId = s_App->assembly->AddMate(axle);
    ui::SolveActiveAssembly(*s_App);
    ui::SelectOccurrence(*s_App, spinId);
    ctx->Yield(3);

    // The grab point comes off the PUBLISHED ring, which is what is drawn.
    // Its radius follows the camera distance (GizmoScale), so the camera is
    // framed FIRST and the ring read after — read before, the radius is the
    // old view's and the click lands beside the ring.
    const auto ring = [&]() -> ui::ViewportHandle {
      for (const ui::ViewportHandle& h : s_App->viewportHandles)
        if (h.kind == ui::HandleKind::Rotate)
          return h;
      return {};
    };
    IM_CHECK(ring().length > 0.0f);
    const glm::vec3 centre = ring().origin;
    const glm::vec3 axis = ring().dir;
    // Drawn where the DRIVEN part sits (the mate's axial offset), not at the
    // A frame: a gear seated on a plate had its ring 6.5 mm below it.
    IM_CHECK(std::abs(centre.z - 6.0f) < 1e-3f);
    const glm::vec3 b1 = ui::PerpTo(axis);
    const glm::vec3 b2 = glm::cross(axis, b1);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(centre);
    s_App->camera->SetUp(b2);
    s_App->camera->SetPosition(centre + axis * 40.0f + b1 * 3.0f);
    ctx->Yield(3);
    const float radius = ring().length;
    IM_CHECK(radius > 0.1f);
    const auto at = [&](float deg) {
      const float a = glm::radians(deg);
      return centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    };
    const float rot0 = s_App->assembly->FindMateById(axleId)->rotation;
    const ImVec2 grab = WorldToWindow(at(0.0f));
    ctx->MouseMoveToPos(grab);
    ctx->Yield();
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int step = 1; step <= 10; step++) {
      ctx->MouseMoveToPos(WorldToWindow(at(30.0f * step)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active && s_App->gizmoDrag.rotate);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    const float turned = s_App->assembly->FindMateById(axleId)->rotation - rot0;
    ctx->LogInfo("ring drag through 300 degrees turned the mate %.1f degrees",
                 glm::degrees(turned));
    IM_CHECK(std::abs(std::abs(turned) - glm::radians(300.0f)) <
             glm::radians(12.0f));
  };

  t = IM_REGISTER_TEST(engine, "assembly",
                       "dragging_a_limited_revolute_stops_at_its_limit");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // Mate limits (docs/assemblies/README.md#mate-limits): a revolute that
    // may turn 90 degrees either way, dragged round its ring through 300,
    // stops AT 90 -- not past it, and not snapping back to where the drag
    // began -- and says what holds it while it does.
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t partSlotId = s_App->parts[0].id;
    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence base;
    base.partId = partSlotId;
    base.fixed = true;
    const uint64_t baseId = s_App->assembly->AddOccurrence(base);
    Occurrence spinner;
    spinner.partId = partSlotId;
    const uint64_t spinId = s_App->assembly->AddOccurrence(spinner);
    Mate axle;
    axle.type = MateType::Revolute;
    axle.name = "hinge";
    axle.a.occurrenceId = baseId;
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = spinId;
    axle.b.anchor.origin = true;
    axle.flipped = false;
    axle.offset = 6.0;
    axle.rotationRange = MateRange{glm::radians(-90.0), glm::radians(90.0)};
    const uint64_t axleId = s_App->assembly->AddMate(axle);
    ui::SolveActiveAssembly(*s_App);
    ui::SelectOccurrence(*s_App, spinId);
    ctx->Yield(3);
    const auto ring = [&]() -> ui::ViewportHandle {
      for (const ui::ViewportHandle& h : s_App->viewportHandles)
        if (h.kind == ui::HandleKind::Rotate)
          return h;
      return {};
    };
    IM_CHECK(ring().length > 0.0f);
    const glm::vec3 centre = ring().origin;
    const glm::vec3 axis = ring().dir;
    const glm::vec3 b1 = ui::PerpTo(axis);
    const glm::vec3 b2 = glm::cross(axis, b1);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(centre);
    s_App->camera->SetUp(b2);
    s_App->camera->SetPosition(centre + axis * 40.0f + b1 * 3.0f);
    ctx->Yield(3);
    const float radius = ring().length;
    IM_CHECK(radius > 0.1f);
    const auto at = [&](float deg) {
      const float a = glm::radians(deg);
      return centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    };
    const auto rotation = [&]() {
      return s_App->assembly->FindMateById(axleId)->rotation;
    };
    ctx->MouseMoveToPos(WorldToWindow(at(0.0f)));
    ctx->Yield();
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    // Inside the range the drag follows the cursor freely.
    for (int step = 1; step <= 2; step++) {
      ctx->MouseMoveToPos(WorldToWindow(at(30.0f * step)));
      ctx->Yield();
    }
    const double inside = rotation();
    IM_CHECK(std::abs(std::abs(inside) - glm::radians(60.0)) <
             glm::radians(12.0));
    IM_CHECK(s_App->gizmoDrag.heldBy.empty());
    // On past the stop: held there, and saying so.
    for (int step = 3; step <= 10; step++) {
      ctx->MouseMoveToPos(WorldToWindow(at(30.0f * step)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active && s_App->gizmoDrag.rotate);
    IM_CHECK(s_App->gizmoDrag.heldBy.find("hinge") != std::string::npos);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield();
    const double held = rotation();
    ctx->LogInfo("a drag through 300 degrees held the hinge at %.3f degrees",
                 glm::degrees(held));
    // Exactly at the limit, on the side the drag went.
    IM_CHECK(std::abs(std::abs(held) - glm::radians(90.0)) < 1e-9);
    IM_CHECK((held > 0.0) == (inside > 0.0));
    IM_CHECK(s_App->assembly->FindMateById(axleId)->error.empty());
  };

  // A mate limit is an expression of the variables
  // (docs/assemblies/README.md#numbers-that-are-expressions): typed into the
  // Edit Mate window's Limits row it KEEPS its text, and a change to the
  // variable in the Variables panel moves the limit and the arc drawn for
  // it -- where Ctrl+click `swing / 2` used to store 30 and forget `swing`.
  t = IM_REGISTER_TEST(engine, "assembly", "a_mate_limit_takes_an_expression");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    const uint64_t partSlotId = s_App->parts[0].id;
    IM_CHECK(ui::SetProjectVariable(*s_App, "swing", "60", ""));
    const size_t asmIdx = ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence base;
    base.partId = partSlotId;
    base.fixed = true;
    const uint64_t baseId = s_App->assembly->AddOccurrence(base);
    Occurrence lid;
    lid.partId = partSlotId;
    const uint64_t lidId = s_App->assembly->AddOccurrence(lid);
    Mate axle;
    axle.type = MateType::Revolute;
    axle.name = "hinge";
    axle.a.occurrenceId = baseId;
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = lidId;
    axle.b.anchor.origin = true;
    axle.flipped = false;
    axle.rotationRange = MateRange{glm::radians(-90.0), glm::radians(90.0)};
    const uint64_t axleId = s_App->assembly->AddMate(axle);
    ui::SolveActiveAssembly(*s_App);
    ui::StartMateEdit(*s_App, axleId);
    ctx->Yield(3);

    // Where the drawn range ends: the widest angle of its arc about the
    // hinge (A's frame is the world's here).
    const auto drawnMaxDeg = [&]() {
      std::vector<LineVertex3D> lines;
      ui::AppendMateLimitOverlay(*s_App, lines);
      double best = -1e9;
      for (const LineVertex3D& v : lines)
        if (v.color.x > 0.9f && v.color.z < 0.3f && // the range's colour
            glm::length(glm::vec2(v.position.x, v.position.y)) > 1e-3f)
          best = std::max(best, glm::degrees(std::atan2(double(v.position.y),
                                                        double(v.position.x))));
      return best;
    };
    IM_CHECK(std::abs(drawnMaxDeg() - 90.0) < 0.5);

    ctx->ItemInputValue("//Edit Mate###ToolWindow/Angle/###limit_max",
                        "swing / 2");
    ctx->Yield(3);
    const Mate* m = s_App->assembly->FindMateById(axleId);
    IM_CHECK(m != nullptr && m->rotationRange.has_value());
    IM_CHECK_STR_EQ(m->rotationRange->max.expr.c_str(), "swing / 2");
    IM_CHECK(std::abs(m->rotationRange->max.value - glm::radians(30.0)) < 1e-9);
    IM_CHECK(std::abs(drawnMaxDeg() - 30.0) < 0.5);

    // The variable changed where a person changes it: the limit follows,
    // and so does what is drawn.
    ImGuiWindow* vars = ImGui::FindWindowByName(ui::kPanelVariables);
    IM_CHECK_SILENT(vars != nullptr && vars->DockNode != nullptr);
    ctx->ItemClick(vars->TabId);
    ctx->Yield(2);
    ctx->ItemInputValue(
        "//###Variables/###vars_table/###var_expr_project_swing", "100");
    ctx->Yield(3);
    m = s_App->assembly->FindMateById(axleId);
    IM_CHECK(std::abs(m->rotationRange->max.value - glm::radians(50.0)) < 1e-9);
    IM_CHECK_STR_EQ(m->rotationRange->max.expr.c_str(), "swing / 2");
    IM_CHECK(std::abs(drawnMaxDeg() - 50.0) < 0.5);
    IM_CHECK(m->exprError.empty());

    // A plain number typed over it unbinds it.
    ctx->ItemInputValue(
        "//Edit Mate###ToolWindow/Angle/Max###limit_max/##bound", "45");
    ctx->Yield(3);
    m = s_App->assembly->FindMateById(axleId);
    IM_CHECK(m->rotationRange->max.expr.empty());
    IM_CHECK(std::abs(m->rotationRange->max.value - glm::radians(45.0)) < 1e-9);

    ImGuiWindow* model = ImGui::FindWindowByName(ui::kPanelModel);
    if (model != nullptr && model->DockNode != nullptr)
      ctx->ItemClick(model->TabId); // the next test starts on its own tab
    ctx->ItemClick("//Edit Mate###ToolWindow/###mate_close");
    ctx->Yield();
    (void)asmIdx;
  };

  // Find range (docs/assemblies/README.md#finding-a-mates-range): the Edit
  // Mate window's button runs the search as a job, its bar standing in for
  // the button; the ends land under it, and Set as limits writes them as
  // the mate's range in one undo step. What it found is for the assembly
  // as it was searched: after an edit or an undo it is gone, and another
  // assembly's mate of the same id shows none of it.
  t = IM_REGISTER_TEST(engine, "assembly", "mate_find_range_sets_limits");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx);
    const uint64_t partId = s_App->parts[0].id;
    glm::dvec3 lo, hi;
    ui::PartDocById(*s_App, partId)
        ->GetBodies()[0]
        .shape.GetBoundingBox(lo, hi);
    const double h = hi.z - lo.z;
    // The rig, in the assembly in front: the arm on an axle above the base.
    struct Rig {
      uint64_t axle = 0, stop = 0, slot = 0;
    };
    const auto build = [&](const char* name) {
      (void)ui::AddAssembly(*s_App, name);
      ctx->Yield();
      Rig rig;
      rig.slot = s_App->parts[static_cast<size_t>(s_App->activePart)].id;
      Occurrence base;
      base.name = "Base";
      base.partId = partId;
      base.fixed = true;
      const uint64_t baseId = s_App->assembly->AddOccurrence(base);
      Occurrence arm;
      arm.name = "Arm";
      arm.partId = partId;
      const uint64_t armId = s_App->assembly->AddOccurrence(arm);
      // The stop stands where the arm would be a quarter turn round, at the
      // arm's level: the arm meets it turning either way.
      Occurrence stop;
      stop.name = "Stop";
      stop.partId = partId;
      stop.fixed = true;
      stop.position = glm::dvec3(0.0, 0.0, h + 1.0);
      stop.orientation =
          glm::angleAxis(glm::radians(90.0), glm::dvec3(0.0, 0.0, 1.0));
      rig.stop = s_App->assembly->AddOccurrence(stop);
      Mate axle;
      axle.type = MateType::Revolute;
      axle.name = "axle";
      axle.a.occurrenceId = baseId;
      axle.a.anchor.origin = true;
      axle.b.occurrenceId = armId;
      axle.b.anchor.origin = true;
      axle.flipped = false;
      axle.offset = h + 1.0; // just above the base
      rig.axle = s_App->assembly->AddMate(axle);
      ui::SolveActiveAssembly(*s_App);
      return rig;
    };
    // Another assembly whose mate has the same id, built first: what is
    // found in one is not shown in the other.
    const Rig other = build("Range2");
    const Rig rig = build("Range");
    const uint64_t axleId = rig.axle;
    IM_CHECK_EQ(other.axle, axleId);
    const auto bringForward = [&](const Rig& r) {
      const auto idx = ui::SlotIndexById(*s_App, r.slot);
      IM_CHECK_SILENT(idx.has_value());
      ui::SetActivePart(*s_App, *idx);
      ctx->Yield(2);
      ui::StartMateEdit(*s_App, r.axle);
      ctx->Yield(3);
    };
    s_App->mateRangeLast.reset();
    ui::StartMateEdit(*s_App, axleId);
    ctx->Yield(3);

    ctx->SetRef("//Edit Mate###ToolWindow");
    const auto findRange = [&] {
      ctx->ItemClick("###mate_find_range");
      // The job runs off the frame; its bar is drawn in the button's place.
      IM_CHECK(WaitFor(ctx, "the range search", [&] {
        return !ui::BackgroundJobRunning(*s_App, "mate_range") &&
               s_App->mateRangeLast != nullptr;
      }));
      ctx->Yield(2);
    };
    findRange();
    const auto last = s_App->mateRangeLast;
    ctx->LogInfo("range: %s / %s (%s)",
                 motion::RangeEndText(last->result, last->result.up).c_str(),
                 motion::RangeEndText(last->result, last->result.down).c_str(),
                 last->error.c_str());
    IM_CHECK(last->error.empty());
    IM_CHECK(last->result.up.state == motion::RangeEnd::State::Collides);
    IM_CHECK(last->result.down.state == motion::RangeEnd::State::Collides);
    IM_CHECK(last->result.up.value > 0.0 &&
             last->result.up.value < glm::radians(90.0));
    // The search changed nothing.
    const Mate* m = s_App->assembly->FindMateById(axleId);
    IM_CHECK(!m->rotationRange.has_value());
    IM_CHECK(ctx->ItemExists("###mate_range_apply"));

    // The other assembly's mate of the same id shows none of it; back in
    // this one, nothing having changed, it is there again.
    bringForward(other);
    IM_CHECK(!ctx->ItemExists("###mate_range_apply"));
    bringForward(rig);
    IM_CHECK(ctx->ItemExists("###mate_range_apply"));

    // The stop moved: what was found is for the assembly as it was, so it
    // goes, and Set as limits with it; an undo does not bring it back.
    ui::SnapshotAssembly(*s_App);
    s_App->assembly->FindById(rig.stop)->position.x += 0.5;
    s_App->assembly->BumpVersion();
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    IM_CHECK(!ctx->ItemExists("###mate_range_apply"));
    IM_CHECK(s_App->mateRangeLast == nullptr);
    IM_CHECK(ui::UndoAssembly(*s_App));
    ctx->Yield(3);
    IM_CHECK(!ctx->ItemExists("###mate_range_apply"));
    findRange();
    IM_CHECK(s_App->mateRangeLast != nullptr &&
             s_App->mateRangeLast->error.empty());

    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->Yield(2);
    ctx->ItemClick("###mate_range_apply");
    ctx->Yield(2);
    m = s_App->assembly->FindMateById(axleId);
    IM_CHECK(m->rotationRange.has_value());
    IM_CHECK(std::abs(m->rotationRange->max.value - last->result.up.value) <
             1e-12);
    IM_CHECK(std::abs(m->rotationRange->min.value - last->result.down.value) <
             1e-12);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    IM_CHECK(s_App->mateRangeRefusal.empty());

    ctx->ItemClick("//Edit Mate###ToolWindow/###mate_close");
    ctx->Yield();
  };

  t = IM_REGISTER_TEST(engine, "assembly", "mate_hover_marker");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const uint64_t partSlotId = s_App->parts[0].id;

    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence first;
    first.partId = partSlotId;
    first.fixed = true;
    const uint64_t firstId = s_App->assembly->AddOccurrence(first);
    Occurrence second;
    second.partId = partSlotId;
    second.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t secondId = s_App->assembly->AddOccurrence(second);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);

    const glm::vec3 center = (min + max) * 0.5;
    const glm::vec3 mid = center + glm::vec3(5.0f, 0.0f, 0.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(mid +
                               glm::normalize(glm::vec3(0.3f, 1.0f, 0.4f)) *
                                   float(glm::length(max - min)) * 6.0f);
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield();

    // The ray through the empty gap between occurrences clears any candidate.
    ctx->MouseMoveToPos(WorldToWindow(mid));
    ctx->Yield();
    IM_CHECK(!s_App->mateTool.hasHover);

    const glm::vec3 topFirst(center.x, max.y, center.z);
    const glm::vec3 topSecond = topFirst + glm::vec3(10.0f, 0.0f, 0.0f);
    const glm::vec3 edgeMidpoint(center.x, max.y, max.z);
    ctx->MouseMoveToPos(WorldToWindow(edgeMidpoint));
    ctx->Yield();
    IM_CHECK(s_App->mateTool.hasHover);
    IM_CHECK(s_App->mateTool.hover.anchor.snapEdge.IsSet());
    IM_CHECK(s_App->mateTool.hoverSnapIsMidpoint);
    IM_CHECK(!s_App->mateTool.hover.anchor.snapEdge2.IsSet()); // not a corner

    // A CORNER of the top face (phase 4c). It outranks the midpoints and the
    // centroid because it is nearer, and it is named by BOTH edges meeting
    // there — a vertex has no name of its own in the ElementMap, so a single
    // edge could not say which end of itself was meant.
    const glm::vec3 corner(max.x, max.y, max.z);
    ctx->MouseMoveToPos(WorldToWindow(corner));
    ctx->Yield();
    IM_CHECK(s_App->mateTool.hasHover);
    IM_CHECK(s_App->mateTool.hoverSnapIsCorner);
    IM_CHECK(s_App->mateTool.hover.anchor.snapEdge.IsSet());
    IM_CHECK(s_App->mateTool.hover.anchor.snapEdge2.IsSet());
    IM_CHECK(s_App->mateTool.hover.anchor.snapEdge.name !=
             s_App->mateTool.hover.anchor.snapEdge2.name);
    // The frame really lands ON the corner, which is the point of all this.
    {
      const auto f = ui::ConnectorWorldFrame(*s_App, s_App->mateTool.hover);
      IM_CHECK(f.has_value());
      IM_CHECK_LE(glm::distance(glm::vec3((*f)[3]), corner), 1e-3f);
    }

    // Moving to the middle of the face prefers its centroid over all edges.
    ctx->MouseMoveToPos(WorldToWindow(topFirst));
    ctx->Yield();
    IM_CHECK(s_App->mateTool.hasHover);
    IM_CHECK_EQ(s_App->mateTool.hover.occurrenceId, firstId);
    IM_CHECK(!s_App->mateTool.hover.anchor.snapEdge.IsSet());

    // Click the midpoint candidate and verify the connector persists the same
    // stable edge reference that hover advertised.
    ctx->MouseMoveToPos(WorldToWindow(edgeMidpoint));
    ctx->Yield();
    const ElementRef hoveredMidpoint = s_App->mateTool.hover.anchor.snapEdge;
    IM_CHECK(hoveredMidpoint.IsSet());
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK(s_App->mateTool.haveFirst);
    IM_CHECK_EQ(s_App->mateTool.first.occurrenceId, firstId);
    IM_CHECK_EQ(s_App->mateTool.first.anchor.snapEdge.name,
                hoveredMidpoint.name);

    ctx->MouseMoveToPos(WorldToWindow(topSecond));
    ctx->Yield();
    IM_CHECK(s_App->mateTool.hasHover);
    IM_CHECK_EQ(s_App->mateTool.hover.occurrenceId, secondId);
    IM_CHECK(!s_App->mateTool.hover.anchor.snapEdge.IsSet());
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_NE(s_App->mateTool.previewMateId, uint64_t{0});
    IM_CHECK(!s_App->mateTool.hasHover);

    ui::CancelMateTool(*s_App);
    IM_CHECK(!s_App->mateTool.active);
  };

  // U7c: an existing mate's connector can be re-picked — StartMateEdit opens
  // the session, clicking the B row arms it, and a viewport pick rewrites
  // that side (one undo step) and re-solves.
  t = IM_REGISTER_TEST(engine, "assembly", "mate_edit_repick_connector");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const uint64_t partSlotId = s_App->parts[0].id;

    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence first;
    first.partId = partSlotId;
    first.fixed = true;
    s_App->assembly->AddOccurrence(first);
    Occurrence second;
    second.partId = partSlotId;
    second.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t secondId = s_App->assembly->AddOccurrence(second);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);

    const glm::vec3 center = (min + max) * 0.5;
    const glm::vec3 mid = center + glm::vec3(5.0f, 0.0f, 0.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(mid +
                               glm::normalize(glm::vec3(0.3f, 1.0f, 0.4f)) *
                                   float(glm::length(max - min)) * 6.0f);
    ctx->Yield();

    // Create a fastened mate via the session (top faces of both boxes).
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield();
    IM_CHECK(s_App->slotPick.Active()); // connector A armed itself
    const glm::vec3 topFirst(center.x, max.y, center.z);
    const glm::vec3 topSecond = topFirst + glm::vec3(10.0f, 0.0f, 0.0f);
    ctx->MouseMoveToPos(WorldToWindow(topFirst));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK(s_App->mateTool.haveFirst);
    IM_CHECK(s_App->slotPick.Active()); // auto-advanced to connector B
    ctx->MouseMoveToPos(WorldToWindow(topSecond));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    IM_CHECK_NE(s_App->mateTool.previewMateId, uint64_t{0});
    ui::AcceptMateTool(*s_App);
    ctx->Yield();
    const uint64_t mateId = ui::SelectedMateId(*s_App);
    IM_CHECK_NE(mateId, uint64_t{0});
    const std::string oldFaceA =
        s_App->assembly->FindMateById(mateId)->a.anchor.face.name;

    // Re-pick connector A onto the FIXED box's front face (occurrence 2
    // moved when the fastened mate solved; occurrence 1 stays at the
    // origin, so its face positions are known). Frame it center-screen —
    // the session window floats at the viewport's top right, and a pick
    // under it would hit the window instead.
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(center);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(center +
                               glm::normalize(glm::vec3(0.15f, 0.35f, 1.0f)) *
                                   float(glm::length(max - min)) * 5.0f);
    ctx->Yield();
    ui::StartMateEdit(*s_App, mateId);
    ctx->Yield();
    IM_CHECK(!s_App->slotPick.Active()); // rows filled: nothing self-arms
    ctx->ItemClick("//Edit Mate###ToolWindow/###slot12");
    IM_CHECK(s_App->slotPick.Active());
    const glm::vec3 frontFirst(center.x, center.y, max.z);
    ctx->MouseMoveToPos(WorldToWindow(frontFirst));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    Mate* m = s_App->assembly->FindMateById(mateId);
    IM_CHECK(m != nullptr);
    IM_CHECK(m->a.anchor.face.name != oldFaceA);
    IM_CHECK(!s_App->slotPick.Active()); // one re-pick per row click

    ctx->ItemClick("//Edit Mate###ToolWindow/###mate_close");
    ctx->Yield();
    IM_CHECK(!s_App->mateTool.active);
  };

  // U16: Flip answers "which side", Rotate answers "which way up". A
  // fastened mate has no DOF, so it gets no gizmo and its inspector row used
  // to be `break; // no DOF` — which left the twist about the connector axis
  // unreachable from the GUI entirely. Reported from use as a wall that
  // mated to the right faces and still stood a quarter turn out of its seat,
  // in BOTH flip states. The button must move GEOMETRY, not just a number.
  t = IM_REGISTER_TEST(engine, "assembly", "mate_tool_rotates_the_part");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    glm::dvec3 min, max;
    Doc()->GetBodies()[0].shape.GetBoundingBox(min, max);
    const uint64_t partSlotId = s_App->parts[0].id;

    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence first;
    first.partId = partSlotId;
    first.fixed = true;
    s_App->assembly->AddOccurrence(first);
    Occurrence second;
    second.partId = partSlotId;
    second.position = glm::vec3(10.0f, 0.0f, 0.0f);
    const uint64_t secondId = s_App->assembly->AddOccurrence(second);
    s_App->assembly->BumpVersion();
    ctx->Yield(3);

    const glm::vec3 center = (min + max) * 0.5;
    const glm::vec3 mid = center + glm::vec3(5.0f, 0.0f, 0.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(mid);
    s_App->camera->SetUp(glm::vec3(0.0f, 1.0f, 0.0f));
    s_App->camera->SetPosition(mid +
                               glm::normalize(glm::vec3(0.3f, 1.0f, 0.4f)) *
                                   float(glm::length(max - min)) * 6.0f);
    ctx->Yield();

    // Fasten the two top faces through the session, as a human does.
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield();
    const glm::vec3 topFirst(center.x, max.y, center.z);
    const glm::vec3 topSecond = topFirst + glm::vec3(10.0f, 0.0f, 0.0f);
    ctx->MouseMoveToPos(WorldToWindow(topFirst));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    ctx->MouseMoveToPos(WorldToWindow(topSecond));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    const uint64_t mateId = s_App->mateTool.previewMateId;
    IM_CHECK_NE(mateId, uint64_t{0});
    // The prompt offers what the panel actually draws.
    IM_CHECK(s_App->mateTool.message.find("Rotate") != std::string::npos);

    const glm::quat before = s_App->assembly->FindById(secondId)->orientation;
    ctx->ItemClick("//fastened###ToolWindow/###mate_rotate90");
    ctx->Yield(2);
    const Mate* m = s_App->assembly->FindMateById(mateId);
    IM_CHECK(m != nullptr);
    IM_CHECK(std::abs(glm::degrees(m->rotation.value) - 90.0f) < 1e-3f);
    // ...and the driven part turned a quarter turn with it. The angle
    // between two quats, without pulling in gtx: 2*acos|dot|.
    const glm::quat after = s_App->assembly->FindById(secondId)->orientation;
    const float dot = std::abs(glm::dot(before, after));
    const float turn = 2.0f * std::acos(std::min(1.0f, dot));
    ctx->LogInfo("Rotate 90 turned the driven part %.2f degrees",
                 glm::degrees(turn));
    IM_CHECK(std::abs(glm::degrees(turn) - 90.0f) < 1.0f);

    // Four clicks come back to where they started: the angle wraps rather
    // than winding the number up.
    for (int i = 0; i < 3; i++) {
      ctx->ItemClick("//fastened###ToolWindow/###mate_rotate90");
      ctx->Yield(2);
    }
    IM_CHECK(std::abs(s_App->assembly->FindMateById(mateId)->rotation) < 1e-4f);

    ui::CancelMateTool(*s_App);
    ctx->Yield();
    IM_CHECK(!s_App->mateTool.active);
  };

  // U16: a rotate drag in an assembly snaps to the common angles (multiples
  // of 45), unless Ctrl says free. Assemblies are right angles far more
  // often than not and the mouse cannot hit one exactly — the CAM placement
  // spin has snapped for a while, this is the same ui::SnapAngleDeg.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_mate_rotate_snaps_to_the_common_angles");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureBox(ctx); // 2x2x2 at the origin
    const uint64_t partSlotId = s_App->parts[0].id;
    ui::AddAssembly(*s_App, "Asm");
    ctx->Yield();
    Occurrence base;
    base.partId = partSlotId;
    base.fixed = true;
    const uint64_t baseId = s_App->assembly->AddOccurrence(base);
    Occurrence spinner;
    spinner.partId = partSlotId;
    const uint64_t spinId = s_App->assembly->AddOccurrence(spinner);
    Mate axle;
    axle.type = MateType::Revolute;
    axle.a.occurrenceId = baseId;
    axle.a.anchor.origin = true;
    axle.b.occurrenceId = spinId;
    axle.b.anchor.origin = true;
    axle.flipped = false;
    const uint64_t axleId = s_App->assembly->AddMate(axle);
    ui::SolveActiveAssembly(*s_App);
    ui::SelectOccurrence(*s_App, spinId);
    ctx->Yield(3);

    // The ring as PUBLISHED — its radius follows the camera distance, so it
    // is read after the view is settled, and the rays are built in the same
    // basis RotateAngle measures in (PerpTo(axis), axis x that).
    const auto ring = [&]() -> ui::ViewportHandle {
      s_App->viewportHandles.clear();
      ui::PublishGizmoHandles(*s_App);
      for (const ui::ViewportHandle& h : s_App->viewportHandles)
        if (h.kind == ui::HandleKind::Rotate)
          return h;
      return {};
    };
    IM_CHECK(ring().length > 0.0f);
    const glm::vec3 centre = ring().origin;
    const glm::vec3 axis = ring().dir;
    const float radius = ring().length;
    const glm::vec3 b1 = ui::PerpTo(axis), b2 = glm::cross(axis, b1);
    const auto rayAt = [&](float deg) {
      const float a = glm::radians(deg);
      Ray r;
      r.origin = centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius +
                 axis * 100.0f;
      r.direction = -axis;
      return r;
    };
    const auto rotationDeg = [&]() {
      return glm::degrees(
          s_App->assembly->FindMateById(axleId)->rotation.value);
    };

    // 88 degrees of drag lands on exactly 90.
    IM_CHECK(ui::HandleGizmoInput(*s_App, rayAt(0.0f), true, true, false));
    IM_CHECK(s_App->gizmoDrag.active && s_App->gizmoDrag.rotate);
    IM_CHECK(ui::HandleGizmoInput(*s_App, rayAt(88.0f), false, true, false));
    ctx->LogInfo("88 degrees of drag read %.4f", rotationDeg());
    IM_CHECK(std::abs(rotationDeg() - 90.0f) < 1e-3f);
    ui::HandleGizmoInput(*s_App, rayAt(88.0f), false, false, true);
    ctx->Yield(2);

    // ...and with Ctrl held it does not: another 88 from 90 would be
    // captured by 180 (2 degrees away), and instead reads 178.
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK(ui::HandleGizmoInput(*s_App, rayAt(0.0f), true, true, false));
    IM_CHECK(ui::HandleGizmoInput(*s_App, rayAt(88.0f), false, true, false));
    const float freeDeg = rotationDeg();
    ui::HandleGizmoInput(*s_App, rayAt(88.0f), false, false, true);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield(2);
    ctx->LogInfo("Ctrl-held, the same drag read %.4f", freeDeg);
    IM_CHECK(std::abs(freeDeg - 178.0f) < 1.0f);

    s_App->selection.Clear();
  };

  // Assembly measure: two occurrences of a 2mm box, 10mm apart — measuring
  // a top face on each reads the 8mm gap in world space; re-clicking one
  // deselects it (occurrence is part of the element's identity).
  // Removing an occurrence, by right-clicking the thing you want gone.
  //
  // Reported from use 2026-09-01: "there is no option to delete something in
  // an assembly that I can see". There was one — a button in the "Selected
  // occurrence" editor, below the list, reachable only after selecting a row
  // and off the bottom of the panel on any real assembly. Clicked here on the
  // ROW, which is where a person looks, and clicked rather than called
  // because the complaint was that it could not be found.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "an_occurrence_is_deleted_from_its_"
                       "own_row");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Block " + std::to_string(i + 1);
      o.partId = partId;
      o.position = glm::vec3(static_cast<float>(i) * 40.0f, 0.0f, 0.0f);
      s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(4);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)2);
    const uint64_t doomed = s_App->assembly->GetOccurrences().front().id;

    const std::string row = "//###Model/###occ_" + std::to_string(doomed);
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield(2);
    ctx->ItemClick("//$FOCUSED/Delete occurrence###occ_delete");
    ctx->Yield(3);

    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)1);
    IM_CHECK(s_App->assembly->FindById(doomed) == nullptr);
  };

  // Hide is on the ROW's own menu, next to Open and Delete, and a hidden row
  // reads as hidden without opening anything: it dims. The pair matters more
  // than either half — the checkbox alone shipped for a year and the answer
  // to "how do I hide this" was still a three-pixel box with no label.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "the_panel_lists_and_the_editors_float");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // docs/ui/panels.md#assembly-tab-the-model-panel: sections open and close
    // on a header that says it can, a double-click edits in the tool window,
    // and the bill of materials is a window of its own.
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    Occurrence o;
    o.name = "Block";
    o.partId = partId;
    const uint64_t id = s_App->assembly->AddOccurrence(o);
    ctx->Yield(4);
    const std::string row = "//###Model/###occ_" + std::to_string(id);

    // The section header: closed, the rows go; open, they come back.
    ctx->ItemClose("//###Model/###occ_section");
    ctx->Yield(2);
    IM_CHECK(!ctx->ItemExists(row.c_str()));
    ctx->ItemOpen("//###Model/###occ_section");
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists(row.c_str()));

    // Double-click: the occurrence's editor, floating; an edit there lands.
    ctx->ItemDoubleClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->asmEditOccurrence, id);
    IM_CHECK(!s_App->assembly->FindById(id)->fixed);
    ctx->ItemClick("//###ToolWindow/###occ_fixed");
    ctx->Yield(2);
    IM_CHECK(s_App->assembly->FindById(id)->fixed);
    ctx->ItemClick("//###ToolWindow/###occ_edit_done");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->asmEditOccurrence, (uint64_t)0);

    // The BOM: a window from the toolbar, with the total in its title.
    if (!s_App->bomWindowOpen)
      ToolbarClick(ctx, "###tb_asm_bom");
    ctx->Yield(3);
    IM_CHECK(s_App->bomWindowOpen);
    ImGuiWindow* bom = ImGui::FindWindowByName("###BomWindow");
    IM_CHECK(bom != nullptr && bom->Active);
    ctx->LogInfo("BOM window: %s", bom != nullptr ? bom->Name : "?");
    ToolbarClick(ctx, "###tb_asm_bom"); // the button toggles it shut
    ctx->Yield(2);
    IM_CHECK(!s_App->bomWindowOpen);
  };

  t = IM_REGISTER_TEST(engine, "assembly", "a_part_is_hidden_from_its_own_row");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    std::vector<uint64_t> ids;
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Block " + std::to_string(i + 1);
      o.partId = partId;
      o.position = glm::vec3(static_cast<float>(i) * 40.0f, 0.0f, 0.0f);
      ids.push_back(s_App->assembly->AddOccurrence(o));
    }
    ctx->Yield(4);

    const std::string row = "//###Model/###occ_" + std::to_string(ids[0]);
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield(2);
    // The label names the direction, so the menu can never offer "Hide" on a
    // part that is already hidden.
    IM_CHECK(ctx->ItemExists("//$FOCUSED/Hide occurrence###occ_hide"));
    ctx->ItemClick("//$FOCUSED/###occ_hide");
    ctx->Yield(3);
    IM_CHECK(!s_App->assembly->FindById(ids[0])->visible);
    IM_CHECK(s_App->assembly->FindById(ids[1])->visible); // only the one
    // The row's own eye agrees with the flag: struck through, and shown
    // without hovering, as in other CAD programs. One state, two affordances.
    const std::string eye = "//###Model/###occ_eye_" + std::to_string(ids[0]);
    IM_CHECK(std::string(ctx->ItemInfo(eye.c_str()).DebugLabel)
                 .rfind(ICON_FA_EYE_SLASH, 0) == 0);
    // ...and it is a button: clicking it shows the part again, and clicking
    // it once more hides it -- the hover eye's whole job.
    ctx->ItemClick(eye.c_str());
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->FindById(ids[0])->visible);
    ctx->ItemClick(eye.c_str());
    ctx->Yield(3);
    IM_CHECK(!s_App->assembly->FindById(ids[0])->visible);

    // The one verb undoes itself: the same item now reads Show.
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists("//$FOCUSED/Show occurrence###occ_hide"));
    ctx->ItemClick("//$FOCUSED/###occ_hide");
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->FindById(ids[0])->visible);

    // And it is one undo step, not a flag edit nobody can take back.
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield(2);
    ctx->ItemClick("//$FOCUSED/###occ_hide");
    ctx->Yield(3);
    IM_CHECK(!s_App->assembly->FindById(ids[0])->visible);
    IM_CHECK(ui::UndoAssembly(*s_App));
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->FindById(ids[0])->visible);
  };

  // H hides everything selected — from the list or from the viewport, which
  // are the same selection — as ONE step, and Shift+H brings back what is
  // hidden without hunting for the rows. Hiding is DISPLAY: the occurrences
  // stay in the assembly, keep their mates, and nothing moves.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "h_hides_the_selection_and_shift_h_shows_it_again");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    std::vector<uint64_t> ids;
    for (int i = 0; i < 3; ++i) {
      Occurrence o;
      o.name = "Block " + std::to_string(i + 1);
      o.partId = partId;
      o.position = glm::vec3(static_cast<float>(i) * 40.0f, 0.0f, 0.0f);
      ids.push_back(s_App->assembly->AddOccurrence(o));
    }
    ctx->Yield(4);
    const auto row = [&](size_t i) {
      return "//###Model/###occ_" + std::to_string(ids[i]);
    };
    const auto visible = [&](size_t i) {
      return s_App->assembly->FindById(ids[i])->visible;
    };

    ctx->ItemClick(row(0).c_str());
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->ItemClick(row(1).c_str());
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedOccurrenceIds(*s_App).size(), (size_t)2);

    ctx->KeyPress(ImGuiKey_H);
    ctx->Yield(3);
    IM_CHECK(!visible(0));
    IM_CHECK(!visible(1));
    IM_CHECK(visible(2));
    // Every one of them is still placed and still solvable — a hidden part is
    // not a suppressed one.
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)3);

    // The key undoes itself too: pressed again on the same (now wholly
    // hidden) selection, it shows.
    ctx->KeyPress(ImGuiKey_H);
    ctx->Yield(3);
    IM_CHECK(visible(0));
    IM_CHECK(visible(1));

    // One snapshot for the batch: two hidden rows come back on one Ctrl+Z.
    ctx->KeyPress(ImGuiKey_H);
    ctx->Yield(3);
    IM_CHECK(!visible(0));
    IM_CHECK(ui::UndoAssembly(*s_App));
    ctx->Yield(3);
    IM_CHECK(visible(0));
    IM_CHECK(visible(1));

    // Shift+H needs no selection at all — the way back when the row you hid
    // is off the bottom of a 200-part list.
    ctx->KeyPress(ImGuiKey_H);
    ctx->Yield(3);
    IM_CHECK(!visible(0));
    ui::SelectOccurrence(*s_App, 0);
    ctx->Yield();
    ctx->KeyPress(ImGuiMod_Shift | ImGuiKey_H);
    ctx->Yield(3);
    IM_CHECK(visible(0));
    IM_CHECK(visible(1));
    IM_CHECK(visible(2));
  };

  // Ctrl-click several rows, press Delete, and they all go.
  //
  // The selection has been a SET since U1d and the viewport has ctrl-clicked
  // into it all along; the LIST was the half that still forced one at a time,
  // so removing four parts was four right-clicks. Delete is wired in the
  // modal-key chain rather than the keymap on purpose (Keymap.h: Escape,
  // Enter, Delete and the arrows resolve against armed tools and text fields
  // across ~15 sites), which is why it is PRESSED here against a real
  // assembly tab rather than dispatched as a command.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "ctrl_click_selects_several_and_"
                       "delete_removes_them");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    std::vector<uint64_t> ids;
    for (int i = 0; i < 4; ++i) {
      Occurrence o;
      o.name = "Block " + std::to_string(i + 1);
      o.partId = partId;
      o.position = glm::vec3(static_cast<float>(i) * 40.0f, 0.0f, 0.0f);
      ids.push_back(s_App->assembly->AddOccurrence(o));
    }
    ctx->Yield(4);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)4);

    const auto row = [&](size_t i) {
      return "//###Model/###occ_" + std::to_string(ids[i]);
    };
    ctx->ItemClick(row(0).c_str());
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedOccurrenceIds(*s_App).size(), (size_t)1);

    // Ctrl-click ADDS rather than replacing.
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->ItemClick(row(1).c_str());
    ctx->Yield();
    ctx->ItemClick(row(2).c_str());
    ctx->Yield();
    IM_CHECK_EQ(ui::SelectedOccurrenceIds(*s_App).size(), (size_t)3);
    // And removes: ctrl-clicking a selected row takes it back out.
    ctx->ItemClick(row(2).c_str());
    ctx->Yield();
    ctx->KeyUp(ImGuiMod_Ctrl);
    IM_CHECK_EQ(ui::SelectedOccurrenceIds(*s_App).size(), (size_t)2);

    ctx->KeyPress(ImGuiKey_Delete);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)2);
    IM_CHECK(s_App->assembly->FindById(ids[0]) == nullptr);
    IM_CHECK(s_App->assembly->FindById(ids[1]) == nullptr);
    IM_CHECK(s_App->assembly->FindById(ids[2]) != nullptr);

    // One snapshot for the batch: undoing a two-part deletion is one Ctrl+Z.
    IM_CHECK(ui::UndoAssembly(*s_App));
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)4);
  };

  // Shift-click selects the rows between the last plain click and this one
  // (ListSelection.h — the same gesture the feature tree and the job's
  // operations take).
  t = IM_REGISTER_TEST(engine, "assembly",
                       "shift_click_selects_the_rows_between");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
    std::vector<uint64_t> ids;
    for (int i = 0; i < 5; ++i) {
      Occurrence o;
      o.name = "Block " + std::to_string(i + 1);
      o.partId = partId;
      o.position = glm::vec3(static_cast<float>(i) * 40.0f, 0.0f, 0.0f);
      ids.push_back(s_App->assembly->AddOccurrence(o));
    }
    ctx->Yield(4);
    const auto row = [&](size_t i) {
      return "//###Model/###occ_" + std::to_string(ids[i]);
    };
    const auto picked = [&]() { return ui::SelectedOccurrenceIds(*s_App); };

    ctx->ItemClick(row(1).c_str());
    ctx->Yield();
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->ItemClick(row(3).c_str());
    ctx->KeyUp(ImGuiMod_Shift);
    ctx->Yield();
    IM_CHECK_EQ(picked().size(), (size_t)3);
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, ids[1]));
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, ids[2]));
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, ids[3]));
    // The anchor stays on the plain click: a second Shift-click re-spans
    // from there, upward this time, and replaces the first range.
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->ItemClick(row(0).c_str());
    ctx->KeyUp(ImGuiMod_Shift);
    ctx->Yield();
    IM_CHECK_EQ(picked().size(), (size_t)2);
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, ids[0]));
    IM_CHECK(ui::IsOccurrenceSelected(*s_App, ids[1]));
    IM_CHECK(!ui::IsOccurrenceSelected(*s_App, ids[3]));
    // Ctrl+Shift ADDS a range to what is already picked.
    ctx->KeyDown(ImGuiMod_Ctrl);
    ctx->ItemClick(row(4).c_str());
    ctx->KeyDown(ImGuiMod_Shift);
    ctx->ItemClick(row(3).c_str());
    ctx->KeyUp(ImGuiMod_Shift);
    ctx->KeyUp(ImGuiMod_Ctrl);
    ctx->Yield();
    IM_CHECK_EQ(picked().size(), (size_t)4);
    IM_CHECK(!ui::IsOccurrenceSelected(*s_App, ids[2]));

    ctx->KeyPress(ImGuiKey_Delete);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), (size_t)1);
    IM_CHECK(s_App->assembly->FindById(ids[2]) != nullptr);
  };

  // A bearing is placed by clicking the shaft it goes on
  // (docs/parts/README.md#bearings): arm from the toolbar, click the journal
  // in the viewport, choose among the bearings its diameter takes, place.
  t = IM_REGISTER_TEST(engine, "parts",
                       "a_bearing_is_placed_on_a_picked_shaft");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();

    // A Ø20 collar with a Ø10 journal on it: a 6200's seat, and four more
    // deep-groove series' and three angular-contact ones'. Built through the
    // document API; the fixture is not under test.
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Collar", glm::vec3(0.0f), glm::vec3(0, 0, 1), 10.0, 10.0));
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Journal", glm::vec3(0, 0, 10), glm::vec3(0, 0, 1), 5.0, 40.0));
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Join", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
        BooleanOp::Union));
    doc.GetFeature(2)->SetMaterial("steel");
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Spindle"));
    Occurrence o;
    o.name = "Shaft";
    o.partId = partId;
    o.fixed = true;
    s_App->assembly->AddOccurrence(o);
    ctx->Yield(4);

    // A point on the journal 45 degrees round from its seam, seen from that
    // side: a FACE pick, not the seam edge.
    const glm::vec3 onJournal(3.5355f, -3.5355f, 30.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(onJournal);
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(onJournal + glm::vec3(30.0f, -30.0f, 12.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_bearing");
    ctx->Yield(2);
    IM_CHECK(s_App->bearingTool.open);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kBearingToolSlot);
    {
      // Nothing picked: Place is refused, not absent (U10).
      const ImGuiTestItemInfo place =
          ctx->ItemInfo("//Bearing###ToolWindow/###bearing_place");
      IM_CHECK((place.ItemFlags & ImGuiItemFlags_Disabled) != 0);
    }

    ctx->MouseMoveToPos(WorldToWindow(onJournal));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(s_App->bearingTool.seatElement.IsSet());
    // Fourteen bearings fit a Ø10 journal — one per deep-groove series, and
    // three angles of each angular-contact one (parts::BearingsForBore) —
    // and none is chosen for you.
    IM_CHECK_EQ(s_App->bearingTool.candidates.size(), (size_t)(5 + 3 * 3));
    IM_CHECK(!s_App->bearingTool.ok);
    IM_CHECK(s_App->bearingTool.why.find("Say which") != std::string::npos);

    // An angular-contact button names its angle: a designation with a space
    // in it is still the one the button chooses, not the bare 7200 the table
    // refuses.
    ctx->ItemClick("//Bearing###ToolWindow/###bearing_des_7200 B");
    ctx->Yield(3);
    IM_CHECK(s_App->bearingTool.ok);
    IM_CHECK_STR_EQ(s_App->bearingTool.designation.c_str(), "7200 B");

    ctx->ItemClick("//Bearing###ToolWindow/###bearing_des_6200");
    ctx->Yield(3);
    IM_CHECK(s_App->bearingTool.ok);
    IM_CHECK_STR_EQ(s_App->bearingTool.designation.c_str(), "6200");
    IM_CHECK(s_App->bearingTool.summary.find("shoulder") != std::string::npos);
    // The ghost stands where Place would put it.
    IM_CHECK(s_App->gpu.bearingGhostInstance != 0);

    const size_t before = s_App->assembly->GetOccurrences().size();
    ctx->ItemClick("//Bearing###ToolWindow/###bearing_place");
    ctx->Yield(4);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 1);
    IM_CHECK_EQ(s_App->assembly->GetMates().size(), (size_t)1);
    IM_CHECK_EQ(s_App->bearingTool.placed, 1);
    // Re-armed for the next seat, and the ghost went with the pick.
    IM_CHECK(s_App->bearingTool.open);
    IM_CHECK(!s_App->bearingTool.seatElement.IsSet());
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kBearingToolSlot);
    IM_CHECK_EQ(s_App->gpu.bearingGhostInstance, (uint32_t)0);
    const Occurrence& placed = s_App->assembly->GetOccurrences().back();
    IM_CHECK_STR_EQ(placed.name.c_str(), "ISO 15 6200");
    IM_CHECK(std::abs(placed.position.z - 10.0f) < 1e-4f);

    ctx->ItemClick("//Bearing###ToolWindow/###bearing_done");
    ctx->Yield(2);
    IM_CHECK(!s_App->bearingTool.open);
    IM_CHECK_EQ(s_App->slotPick.featureId, (uint64_t)0);
  };

  // An assembly cut through a stack (docs/assemblies/README.md
  // #assembly-cuts-in-the-gui): Cut on the toolbar, a click on the top
  // plate's face puts a hole there with its size derived from the plate,
  // drawn before Add; Add cuts both plates in the assembly and leaves the
  // part as designed; the Model panel lists it, and its menu removes it.
  t = IM_REGISTER_TEST(engine, "assembly", "cut_through_a_stack");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 40.0,
                                                40.0, 10.0));
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Stack"));
    Occurrence lower;
    lower.name = "Lower";
    lower.partId = partId;
    lower.fixed = true;
    const uint64_t a = s_App->assembly->AddOccurrence(lower);
    Occurrence upper = lower;
    upper.name = "Upper";
    upper.position = glm::dvec3(0.0, 0.0, 10.0);
    const uint64_t b = s_App->assembly->AddOccurrence(upper);
    ctx->Yield(4);
    const auto volumeOf = [&](uint64_t occ) {
      double v = 0.0;
      for (const assembly::FlatInstance& inst :
           ui::FlattenActiveAssembly(*s_App))
        if (inst.rootOccurrenceId == occ && inst.part != nullptr)
          for (const Body& body : inst.part->GetBodies())
            v += body.shape.Volume();
      return v;
    };
    const double plate = 40.0 * 40.0 * 10.0;
    IM_CHECK(std::abs(volumeOf(a) - plate) < 1e-6);

    const glm::vec3 top(20.0f, 20.0f, 20.0f); // the upper plate's top
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(top);
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(top + glm::vec3(-60.0f, -50.0f, 70.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_asm_cut");
    ctx->Yield(2);
    IM_CHECK(ui::AssemblyCutToolOpen(*s_App));
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kAssemblyCutToolSlot);
    ctx->MouseMoveToPos(WorldToWindow(top));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    const ui::AssemblyCutSession& session = *s_App->assemblyCutSession;
    IM_CHECK(session.placed);
    IM_CHECK_EQ(session.on, b);
    IM_CHECK(std::abs(session.plane.normal.z - 1.0) < 1e-6);
    IM_CHECK(std::abs(session.plane.origin.z - 20.0) < 1e-3);
    // A tenth of the plate's smallest extent (10 mm): derived, not typed.
    IM_CHECK(std::abs(session.diameterMm - 1.0) < 1e-6);
    // A bigger hole, typed: what Add makes.
    s_App->assemblyCutSession->diameterMm = 8.0;
    s_App->assemblyCutSession->sizeTyped = true;
    IM_CHECK(WaitFor(ctx, "the outline before Add",
                     [&] { return !session.loops.empty(); }));
    IM_CHECK(session.previewError.empty());
    GuiShot(ctx, "assembly_cut_preview");
    ctx->ItemClick("//Cut###ToolWindow/###asmcut_add");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetCuts().size(), size_t{1});
    const uint64_t id = s_App->assembly->GetCuts().front().id;
    const double hole = std::numbers::pi * 0.25 * 64.0 * 10.0;
    IM_CHECK(std::abs(volumeOf(a) - (plate - hole)) < 1e-3);
    IM_CHECK(std::abs(volumeOf(b) - (plate - hole)) < 1e-3);
    // The part as designed.
    const Document* part = ui::PartDocById(*s_App, partId);
    IM_CHECK_SILENT(part != nullptr);
    IM_CHECK(std::abs(part->GetBodies()[0].shape.Volume() - plate) < 1e-6);
    ctx->ItemClick("//Cut###ToolWindow/###asmcut_done");
    ctx->Yield(2);
    IM_CHECK(!ui::AssemblyCutToolOpen(*s_App));
    GuiShot(ctx, "assembly_cut_added");

    // The Model panel lists it; its menu removes it.
    const std::string row = "//###Model/###asm_cut_" + std::to_string(id);
    if (!ctx->ItemExists(row.c_str()))
      ctx->ItemClick("//###Model/###asm_cuts_section");
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists(row.c_str()));
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield();
    ctx->ItemClick("//$FOCUSED/###asm_cut_rm");
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->GetCuts().empty());
    IM_CHECK(std::abs(volumeOf(a) - plate) < 1e-6);
  };

  // Pushing a cut into the parts from the Model panel
  // (docs/assemblies/README.md#pushing-a-cut-into-the-parts): a hole
  // through a stack of two plates of one part, a third placed aside. The
  // row's menu pushes it; refused because the plate aside would be drilled
  // too, the row says so and offers every placement; that pushes it -- one
  // Hole in the part, every plate drilled (and still through once the plate
  // is made thicker), the cut gone -- and one Ctrl+Z
  // takes the cut and the part back together.
  t = IM_REGISTER_TEST(engine, "assembly", "push_cut_from_the_model_panel");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 40.0,
                                                40.0, 10.0));
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Stack"));
    Occurrence lower;
    lower.name = "Lower";
    lower.partId = partId;
    lower.fixed = true;
    s_App->assembly->AddOccurrence(lower);
    Occurrence upper = lower;
    upper.name = "Upper";
    upper.position = glm::dvec3(0.0, 0.0, 10.0);
    s_App->assembly->AddOccurrence(upper);
    Occurrence aside = lower;
    aside.name = "Aside";
    aside.position = glm::dvec3(200.0, 0.0, 0.0);
    s_App->assembly->AddOccurrence(aside);
    AssemblyCut hole;
    hole.kind = AssemblyCutKind::Hole;
    hole.holeDiameterMm = 8.0;
    hole.points = {glm::dvec2(0.0)};
    hole.plane.origin = glm::dvec3(20.0, 20.0, 20.0);
    std::string why;
    const uint64_t id = ui::AddAssemblyCut(*s_App, hole, &why);
    IM_CHECK_SILENT(id != 0);
    ctx->Yield(4);
    const auto volumes = [&] {
      std::vector<double> out;
      for (const assembly::FlatInstance& inst :
           ui::FlattenActiveAssembly(*s_App)) {
        double v = 0.0;
        for (const Body& body : inst.part->GetBodies())
          v += body.shape.Volume();
        out.push_back(v);
      }
      return out;
    };
    const double plate = 40.0 * 40.0 * 10.0;
    const double drilled = plate - std::numbers::pi * 16.0 * 10.0;
    const size_t features = ui::PartDocById(*s_App, partId)->FeatureCount();

    const std::string row = "//###Model/###asm_cut_" + std::to_string(id);
    if (!ctx->ItemExists(row.c_str()))
      ctx->ItemClick("//###Model/###asm_cuts_section");
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists(row.c_str()));
    ctx->ItemClick(row.c_str(), ImGuiMouseButton_Right);
    ctx->Yield();
    ctx->ItemClick("//$FOCUSED/###asm_cut_push");
    ctx->Yield(3);
    // Refused, nothing changed, and said under the row.
    IM_CHECK_EQ(s_App->assembly->GetCuts().size(), size_t{1});
    IM_CHECK_EQ(ui::PartDocById(*s_App, partId)->FeatureCount(), features);
    const ui::AssemblyCutSession& session = *s_App->assemblyCutSession;
    IM_CHECK_EQ(session.pushRefused, id);
    IM_CHECK(session.pushPlacements);
    IM_CHECK(session.pushWhy.find("'Aside'") != std::string::npos);
    // Said in the GUI's terms: the button beside it, no RPC name.
    ctx->LogInfo("push refused: %s", session.pushWhy.c_str());
    IM_CHECK(session.pushWhy.find("Push into every placement") !=
             std::string::npos);
    for (const char* rpcName :
         {"all_placements", "push_assembly_cut", "targets", "true"})
      IM_CHECK(session.pushWhy.find(rpcName) == std::string::npos);
    GuiShot(ctx, "assembly_cut_push_refused");
    const std::string all =
        "//###Model/###asm_cut_push_all_" + std::to_string(id);
    IM_CHECK(ctx->ItemExists(all.c_str()));
    ctx->ItemClick(all.c_str());
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->GetCuts().empty());
    IM_CHECK_EQ(ui::PartDocById(*s_App, partId)->FeatureCount(), features + 2);
    for (const double v : volumes())
      IM_CHECK(std::abs(v - drilled) < 1e-3);
    IM_CHECK(!ctx->ItemExists(all.c_str()));

    // The hole is the part's own through Hole, from the cut's plane: the
    // plate made thicker afterwards is still drilled through, every
    // placement of it.
    {
      Document* part = ui::PartDocById(*s_App, partId);
      auto* block = dynamic_cast<BoxFeature*>(part->GetFeature(0));
      IM_CHECK_SILENT(block != nullptr);
      block->depth = 15.0;
      part->Regenerate();
      ctx->Yield(2);
      const double thick = 40.0 * 40.0 * 15.0 - std::numbers::pi * 16.0 * 15.0;
      for (const double v : volumes())
        IM_CHECK(std::abs(v - thick) < 1e-3);
      block->depth = 10.0;
      part->Regenerate();
      ctx->Yield(2);
    }

    // One Ctrl+Z: the cut is back and the part as designed.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetCuts().size(), size_t{1});
    IM_CHECK_EQ(ui::PartDocById(*s_App, partId)->FeatureCount(), features);
    const std::vector<double> back = volumes();
    IM_CHECK_EQ(back.size(), size_t{3});
    IM_CHECK(std::abs(back[0] - drilled) < 1e-3);
    IM_CHECK(std::abs(back[1] - drilled) < 1e-3);
    IM_CHECK(std::abs(back[2] - plate) < 1e-6);
  };

  // A weld is added by picking two faces that touch
  // (docs/assemblies/README.md#joints-and-attachment): a tab standing on a
  // tube, placed and held by nothing, is marked floating by Check
  // attachment; the Joint tool refuses its top (in the air above the tube)
  // and takes its side (on the tube), and the mark goes.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_weld_is_added_by_picking_two_faces");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0,
                                                20.0, 20.0));
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Weldment"));
    Occurrence tubeOcc;
    tubeOcc.name = "Tube";
    tubeOcc.partId = partId;
    tubeOcc.fixed = true;
    const uint64_t tube = s_App->assembly->AddOccurrence(tubeOcc);
    Occurrence tabOcc;
    tabOcc.name = "Tab";
    tabOcc.partId = partId;
    tabOcc.position = glm::dvec3(10.0, 0.0, 20.0); // on the tube, overhanging
    const uint64_t tab = s_App->assembly->AddOccurrence(tabOcc);
    ctx->Yield(4);

    // Placed, touching, held by nothing: Check attachment marks it.
    if (!s_App->bomWindowOpen)
      ToolbarClick(ctx, "###tb_asm_bom");
    ctx->Yield(2);
    ctx->ItemClick("//###BomWindow/###bom_check_attachment");
    IM_CHECK(WaitForJobs(ctx, "attachment")); // a job, off the frame
    ctx->Yield(2);
    IM_CHECK(ui::AttachmentMarksCurrent(*s_App));
    IM_CHECK(s_App->floatingOccurrences.contains(tab));
    IM_CHECK(!s_App->floatingOccurrences.contains(tube));
    s_App->bomWindowOpen = false;
    ctx->Yield(2);

    // The tube's top where the tab does not cover it, the tab's top, and
    // the tab's side standing on the tube, all seen from -x, -y, above.
    const glm::vec3 tubeTop(5.0f, 10.0f, 20.0f);
    const glm::vec3 tabTop(20.0f, 10.0f, 40.0f);
    const glm::vec3 tabSide(10.0f, 10.0f, 30.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(10.0f, 10.0f, 25.0f));
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(glm::vec3(10.0f, 10.0f, 25.0f) +
                               glm::vec3(-70.0f, -45.0f, 55.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_joint");
    ctx->Yield(2);
    IM_CHECK(s_App->jointTool.open);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kJointToolSlot);
    ctx->ItemClick("//Joint###ToolWindow/###joint_kind_weld");
    const auto pick = [&](const glm::vec3& at) {
      ctx->MouseMoveToPos(WorldToWindow(at));
      ctx->Yield();
      ctx->MouseClick(ImGuiMouseButton_Left);
      ctx->Yield(3);
    };
    pick(tubeTop);
    IM_CHECK(s_App->jointTool.haveA);
    IM_CHECK_EQ(s_App->jointTool.a.occurrenceId, tube);
    pick(tabTop);
    IM_CHECK(s_App->jointTool.haveB);
    IM_CHECK_EQ(s_App->jointTool.b.occurrenceId, tab);
    // Twenty millimetres of air: refused, saying so, and Add disabled.
    IM_CHECK(s_App->jointTool.why.find("apart") != std::string::npos);
    {
      const ImGuiTestItemInfo add =
          ctx->ItemInfo("//Joint###ToolWindow/###joint_add");
      IM_CHECK((add.ItemFlags & ImGuiItemFlags_Disabled) != 0);
    }
    ctx->ItemClick("//Joint###ToolWindow/###joint_pick_b");
    ctx->Yield();
    pick(tabSide);
    IM_CHECK(s_App->jointTool.why.empty());
    IM_CHECK(s_App->jointTool.gapMm.has_value());
    ctx->ItemClick("//Joint###ToolWindow/###joint_add");
    ctx->Yield(2);
    // A joint MATE (docs/assemblies/README.md#joints-and-attachment): the
    // tab, which nothing else places, is placed by it where it stands.
    IM_CHECK_EQ(JointMates().size(), (size_t)1);
    const Mate weld = *JointMates()[0];
    IM_CHECK(weld.joint->kind == JointKind::Weld);
    IM_CHECK(weld.hold == HoldState::Placed);
    IM_CHECK(weld.error.empty());
    IM_CHECK(glm::length(s_App->assembly->FindById(tab)->position -
                         glm::dvec3(10.0, 0.0, 20.0)) < 1e-9);
    IM_CHECK_EQ(s_App->jointTool.added, 1);
    // The Model panel lists it among the mates, with its kind.
    IM_CHECK(ctx->ItemExists(
        ("//###Model/###mate_row_" + std::to_string(weld.id)).c_str()));
    // The marks were for the assembly before the weld.
    IM_CHECK(!ui::AttachmentMarksCurrent(*s_App));
    ctx->ItemClick("//Joint###ToolWindow/###joint_done");
    ctx->Yield(2);
    IM_CHECK(!s_App->jointTool.open);

    if (!s_App->bomWindowOpen)
      ToolbarClick(ctx, "###tb_asm_bom");
    ctx->Yield(2);
    ctx->ItemClick("//###BomWindow/###bom_check_attachment");
    IM_CHECK(WaitForJobs(ctx, "attachment")); // a job, off the frame
    ctx->Yield(2);
    IM_CHECK(ui::AttachmentMarksCurrent(*s_App));
    IM_CHECK(s_App->floatingOccurrences.empty());
    s_App->bomWindowOpen = false;

    // Fixed where it stands, the weld is a check: holding; the tab lifted
    // off the tube, held apart -- not an error.
    s_App->assembly->FindById(tab)->fixed = true;
    ui::SolveActiveAssembly(*s_App);
    IM_CHECK(JointMates()[0]->hold == HoldState::Holding);
    s_App->assembly->FindById(tab)->position.z += 1.0;
    IM_CHECK_EQ(ui::SolveActiveAssembly(*s_App), 0);
    IM_CHECK(JointMates()[0]->hold == HoldState::HeldApart);
    s_App->assembly->FindById(tab)->position.z -= 1.0;
    s_App->assembly->FindById(tab)->fixed = false;
    ui::SolveActiveAssembly(*s_App);

    // One undo step takes the weld back.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(JointMates().empty());
  };

  // Out of the BOM (docs/assemblies/README.md#not-in-the-bom): the
  // occurrence editor's In BOM checkbox, the action set_occurrence_in_bom
  // is -- one undo step, the row's quantity down, and nothing else moved.
  // Reaction cases in the Model panel (docs/assemblies/README.md
  // #reaction-cases-in-the-gui): opening one draws its mates' forces, and
  // it is deleted as one undo step.
  t = IM_REGISTER_TEST(engine, "assembly", "reaction_cases_panel");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const std::vector<uint64_t> mates = RelationRig(ctx, 1, false);
    AssemblyDocument& a = *s_App->assembly;
    uint64_t wheel = 0;
    for (const Occurrence& o : a.GetOccurrences())
      if (!o.fixed)
        wheel = o.id;
    ReactionCase c;
    c.name = "Push";
    reactions::LoadSpec load;
    load.occurrence = wheel;
    load.pointMm = glm::dvec3(0.0);
    load.forceN = glm::dvec3(10.0, 0.0, 0.0);
    c.request.loads.push_back(load);
    const uint64_t id = a.AddReactionCase(c);
    ctx->Yield(2);
    ctx->ItemOpen("//###Model/###reaction_cases_section");
    ctx->Yield(2);
    std::vector<PrimVertex> arrows;
    IM_CHECK_EQ(ui::AppendReactionCaseArrows(*s_App, arrows), size_t{0});
    ctx->ItemClick(
        ("//###Model/###reaction_case_" + std::to_string(id)).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(ui::ShownReactionCase(*s_App), id);
    // One mate, one arrow: the revolute carries the push.
    IM_CHECK_EQ(ui::AppendReactionCaseArrows(*s_App, arrows), mates.size());
    IM_CHECK(!arrows.empty());

    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemClick(
        ("//###Model/###reaction_case_delete_" + std::to_string(id)).c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->assembly->FindReactionCaseById(id) == nullptr);
    IM_CHECK_EQ(ui::ShownReactionCase(*s_App), uint64_t{0});
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->FindReactionCaseById(id) != nullptr);
  };

  t = IM_REGISTER_TEST(engine, "assembly",
                       "in_bom_unticked_keeps_a_stand_in_out");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0,
                                                20.0, 20.0));
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Car"));
    Occurrence frame;
    frame.name = "Frame";
    frame.partId = partId;
    frame.fixed = true;
    s_App->assembly->AddOccurrence(frame);
    Occurrence dummy;
    dummy.name = "Driver";
    dummy.partId = partId;
    dummy.position = glm::dvec3(0.0, 40.0, 0.0);
    dummy.fixed = true;
    const uint64_t driver = s_App->assembly->AddOccurrence(dummy);
    ctx->Yield(4);
    const auto quantity = [] {
      const ui::BomTable bom = ui::ComputeBom(*s_App);
      return bom.rows.empty() ? 0 : bom.rows[0].quantity;
    };
    IM_CHECK_EQ(quantity(), 2);
    const size_t undo0 = s_App->assemblyHistory.undo.size();

    ctx->ItemDoubleClick(
        ("//###Model/###occ_" + std::to_string(driver)).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->asmEditOccurrence, driver);
    ctx->ItemClick("//###ToolWindow/###occ_in_bom");
    ctx->Yield(2);
    IM_CHECK(!s_App->assembly->FindById(driver)->inBom);
    IM_CHECK(s_App->assembly->FindById(driver)->visible); // still drawn
    IM_CHECK_EQ(quantity(), 1);
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    ctx->ItemClick("//###ToolWindow/###occ_edit_done");
    ctx->Yield();

    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(s_App->assembly->FindById(driver)->inBom);
    IM_CHECK_EQ(quantity(), 2);
  };

  // Where they touch (docs/assemblies/README.md#joints-and-attachment):
  // the Joint tool's second mode takes a PART on each side, wherever it is
  // clicked, and finds the faces -- add_mate {joint} without a face, in the
  // GUI.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_weld_is_added_where_two_parts_touch");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0,
                                                20.0, 20.0));
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;
    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Weldment"));
    Occurrence tubeOcc;
    tubeOcc.name = "Tube";
    tubeOcc.partId = partId;
    tubeOcc.fixed = true;
    const uint64_t tube = s_App->assembly->AddOccurrence(tubeOcc);
    Occurrence tabOcc;
    tabOcc.name = "Tab";
    tabOcc.partId = partId;
    tabOcc.position = glm::dvec3(10.0, 0.0, 20.0); // on the tube, overhanging
    const uint64_t tab = s_App->assembly->AddOccurrence(tabOcc);
    Occurrence loose;
    loose.name = "Loose";
    loose.partId = partId;
    loose.position = glm::dvec3(-60.0, 0.0, 0.0); // 40 mm of air away
    const uint64_t looseId = s_App->assembly->AddOccurrence(loose);
    ctx->Yield(4);

    const glm::vec3 tubeTop(5.0f, 10.0f, 20.0f);
    const glm::vec3 tabTop(20.0f, 10.0f, 40.0f); // NOT the touching face
    const glm::vec3 looseTop(-50.0f, 10.0f, 20.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(-10.0f, 10.0f, 25.0f));
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(glm::vec3(-10.0f, 10.0f, 25.0f) +
                               glm::vec3(-90.0f, -110.0f, 90.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_joint");
    ctx->Yield(2);
    IM_CHECK(s_App->jointTool.open);
    ctx->ItemClick("//Joint###ToolWindow/###joint_kind_weld");
    ctx->ItemClick("//Joint###ToolWindow/###joint_mode_touch");
    ctx->Yield();
    IM_CHECK(s_App->jointTool.touching);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kJointToolSlot);
    const auto pick = [&](const glm::vec3& at) {
      ctx->MouseMoveToPos(WorldToWindow(at));
      ctx->Yield();
      ctx->MouseClick(ImGuiMouseButton_Left);
      ctx->Yield(3);
    };
    // A part 40 mm away: refused with the gap, Add disabled.
    pick(tubeTop);
    IM_CHECK(s_App->jointTool.haveA);
    IM_CHECK_EQ(s_App->jointTool.a.occurrenceId, tube);
    IM_CHECK(!s_App->jointTool.a.anchor.face.IsSet()); // a part, not a face
    pick(looseTop);
    IM_CHECK(s_App->jointTool.haveB);
    IM_CHECK_EQ(s_App->jointTool.b.occurrenceId, looseId);
    IM_CHECK(s_App->jointTool.why.find("apart") != std::string::npos);
    {
      const ImGuiTestItemInfo add =
          ctx->ItemInfo("//Joint###ToolWindow/###joint_add");
      IM_CHECK((add.ItemFlags & ImGuiItemFlags_Disabled) != 0);
    }
    // The tab, clicked on its top -- a face that touches nothing: the
    // faces it stands on the tube by are found.
    ctx->ItemClick("//Joint###ToolWindow/###joint_pick_b");
    ctx->Yield();
    pick(tabTop);
    IM_CHECK_EQ(s_App->jointTool.b.occurrenceId, tab);
    IM_CHECK_STR_EQ(s_App->jointTool.why.c_str(), "");
    IM_CHECK(!s_App->jointTool.found.empty());
    ctx->ItemClick("//Joint###ToolWindow/###joint_add");
    ctx->Yield(2);
    IM_CHECK_EQ(JointMates().size(), (size_t)1);
    const Mate j = *JointMates()[0];
    IM_CHECK(j.joint->kind == JointKind::Weld);
    IM_CHECK(j.a.anchor.face.IsSet() && j.b.anchor.face.IsSet());
    // What it joined touches: the same gap the face mode checks.
    const attach::FaceGap g =
        attach::JointGap(j, ui::FlattenActiveAssembly(*s_App));
    IM_CHECK(g.mm.has_value() && *g.mm <= attach::kJointTouchMm);
    IM_CHECK(s_App->jointTool.touching); // the mode stays for the next
    ctx->ItemClick("//Joint###ToolWindow/###joint_done");
    ctx->Yield(2);

    // One undo step takes it back.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(JointMates().empty());
    s_App->jointTool.touching = false; // the next test opens in face mode
  };

  // Multi-selection in Where they touch mode: Side A holds three tabs (two on
  // the tube, one 10 mm off) and Side B holds the tube. The plan lists both
  // pairs to join and the apart tab with its gap, and Add creates both mates in
  // one undo step.
  t = IM_REGISTER_TEST(engine, "joint", "where_they_touch_joins_a_selection");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    Doc()->AddFeature(std::make_unique<BoxFeature>("Tube", glm::dvec3(0.0),
                                                   80.0, 20.0, 20.0));
    Doc()->Regenerate();
    ctx->Yield(2);
    const uint64_t tubePart = s_App->parts[0].id;
    const size_t tabIdx = ui::AddPart(*s_App, "Tab");
    const uint64_t tabPart = s_App->parts[tabIdx].id;
    Doc()->AddFeature(
        std::make_unique<BoxFeature>("Tab", glm::dvec3(0.0), 20.0, 20.0, 5.0));
    Doc()->Regenerate();
    ctx->Yield(2);

    ui::AddAssembly(*s_App, "Rig");
    const auto place = [&](const char* name, uint64_t partId, glm::dvec3 at,
                           bool fixed = false) {
      Occurrence o;
      o.name = name;
      o.partId = partId;
      o.position = at;
      o.fixed = fixed;
      return s_App->assembly->AddOccurrence(o);
    };
    const uint64_t tube = place("Tube", tubePart, {0.0, 0.0, 0.0}, true);
    const uint64_t tab1 = place("Tab1", tabPart, {5.0, 0.0, 20.0});
    const uint64_t tab2 = place("Tab2", tabPart, {55.0, 0.0, 20.0});
    const uint64_t loose = place("Loose", tabPart, {-35.0, 0.0, 20.0});
    ctx->Yield(4);

    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(95.0f, 10.0f, 15.0f));
    s_App->camera->SetUp(glm::vec3(0.0f, 0.0f, 1.0f));
    s_App->camera->SetPosition(glm::vec3(95.0f, -250.0f, 210.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_joint");
    ctx->Yield(2);
    IM_CHECK(s_App->jointTool.open);
    ctx->ItemClick("//Joint###ToolWindow/###joint_kind_weld");
    ctx->ItemClick("//Joint###ToolWindow/###joint_mode_touch");
    ctx->Yield();
    const auto pick = [&](const glm::vec3& at) {
      ctx->MouseMoveToPos(WorldToWindow(at));
      ctx->Yield();
      ctx->MouseClick(ImGuiMouseButton_Left);
      ctx->Yield(3);
    };

    // Side A: pick Tab1, then + Add Tab2 and Loose.
    pick({15.0f, 10.0f, 25.0f});
    IM_CHECK_EQ(s_App->jointTool.setA.size(), (size_t)1);
    ctx->ItemClick("//Joint###ToolWindow/###joint_add_a");
    ctx->Yield();
    pick({65.0f, 10.0f, 25.0f});
    IM_CHECK_EQ(s_App->jointTool.setA.size(), (size_t)2);
    pick({-25.0f, 10.0f, 25.0f});
    IM_CHECK_EQ(s_App->jointTool.setA.size(), (size_t)3);
    IM_CHECK_EQ(s_App->jointTool.setA[0].occurrenceId, tab1);
    IM_CHECK_EQ(s_App->jointTool.setA[1].occurrenceId, tab2);
    IM_CHECK_EQ(s_App->jointTool.setA[2].occurrenceId, loose);

    // Side B: pick Tube.
    ctx->ItemClick("//Joint###ToolWindow/###joint_pick_b");
    ctx->Yield();
    pick({40.0f, 10.0f, 20.0f});
    IM_CHECK_EQ(s_App->jointTool.setB.size(), (size_t)1);
    IM_CHECK_EQ(s_App->jointTool.setB[0].occurrenceId, tube);
    IM_CHECK(s_App->jointTool.setPlan != nullptr);
    IM_CHECK_EQ(s_App->jointTool.setPlan->plan.mates.size(), (size_t)2);
    IM_CHECK_EQ(s_App->jointTool.setPlan->plan.apart.size(), (size_t)1);
    IM_CHECK_STR_EQ(s_App->jointTool.setPlan->plan.apart[0].path.c_str(),
                    "Loose");
    {
      const ImGuiTestItemInfo add =
          ctx->ItemInfo("//Joint###ToolWindow/###joint_add");
      IM_CHECK((add.ItemFlags & ImGuiItemFlags_Disabled) == 0);
    }

    ctx->ItemClick("//Joint###ToolWindow/###joint_add");
    ctx->Yield(2);
    IM_CHECK_EQ(JointMates().size(), (size_t)2);
    ctx->ItemClick("//Joint###ToolWindow/###joint_done");
    ctx->Yield(2);

    // One undo step removes both added joint mates together.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK(JointMates().empty());
    s_App->jointTool.touching = false;
  };

  // A part placed by its holes (docs/assemblies/README.md#pattern-mates): a
  // tab with a two-hole pattern, a panel carrying a copy of it, standing
  // 200 mm away. Fasten by pattern: a click on each part names its pattern,
  // and Add places the panel with every hole of it on its hole of the tab.
  t = IM_REGISTER_TEST(engine, "assembly", "fasten_by_pattern_places_the_part");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    const auto faceFacing = [](const Document& d, const glm::dvec3& n) {
      for (const auto& [idx, name] : d.GetBodies()[0].elementMap.names) {
        glm::dvec3 c, nrm, u;
        if (d.GetBodies()[0].shape.FacePlane(idx, c, nrm, u) &&
            glm::dot(nrm, n) > 1 - 1e-9)
          return name;
      }
      return std::string();
    };
    Document& tabDoc = *Doc();
    tabDoc.AddFeature(std::make_unique<BoxFeature>(
        "Tab", glm::dvec3(-30.0, -20.0, 0.0), 60.0, 40.0, 6.0));
    tabDoc.Regenerate();
    const uint64_t box = tabDoc.GetFeature(0)->GetId();
    auto hp = std::make_unique<HolePatternFeature>("Tab holes");
    hp->face = {box, faceFacing(tabDoc, {0, 0, 1})};
    hp->points = {{-12.0, 4.0}, {12.0, 4.0}};
    hp->pointExprs.assign(2, Vec2Exprs{});
    hp->thread = "M5";
    tabDoc.AddFeature(std::move(hp));
    tabDoc.Regenerate();
    const uint64_t pat = tabDoc.GetFeature(1)->GetId();
    const uint64_t tabPart = s_App->parts[0].id;

    ui::AddPart(*s_App, "Panel");
    Document& panelDoc = *Doc();
    panelDoc.AddFeature(std::make_unique<BoxFeature>(
        "Panel", glm::dvec3(-40.0, -30.0, 0.0), 80.0, 60.0, 2.0));
    panelDoc.Regenerate();
    auto cp = std::make_unique<HolePatternFeature>("Panel holes");
    cp->face = {panelDoc.GetFeature(0)->GetId(),
                faceFacing(panelDoc, {0, 0, -1})};
    cp->origin[0] = 3.0;
    cp->rotationDeg = ExprValue(40.0);
    cp->facing = HolePatternFeature::Facing::Opposed;
    IM_CHECK(ui::PointPatternAt(*s_App, *cp, tabPart, pat).empty());
    panelDoc.AddFeature(std::move(cp));
    panelDoc.Regenerate();
    const uint64_t copy = panelDoc.GetFeature(1)->GetId();
    const uint64_t panelPart = s_App->parts[1].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Joint"));
    Occurrence ot;
    ot.name = "Tab";
    ot.partId = tabPart;
    ot.fixed = true;
    const uint64_t tab = s_App->assembly->AddOccurrence(ot);
    Occurrence op;
    op.name = "Panel";
    op.partId = panelPart;
    op.position = glm::dvec3(200.0, 0.0, 0.0);
    const uint64_t panel = s_App->assembly->AddOccurrence(op);
    ctx->Yield(4);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(glm::vec3(100.0f, 0.0f, 0.0f));
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(glm::vec3(100.0f, -260.0f, 260.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_mate_pattern");
    ctx->Yield(2);
    IM_CHECK(ui::PatternMateToolOpen(*s_App));
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kPatternMateToolSlot);
    {
      const ImGuiTestItemInfo add =
          ctx->ItemInfo("//Fasten by pattern###ToolWindow/###pmate_add");
      IM_CHECK((add.ItemFlags & ImGuiItemFlags_Disabled) != 0);
    }
    const auto pick = [&](const glm::vec3& at) {
      ctx->MouseMoveToPos(WorldToWindow(at));
      ctx->Yield();
      ctx->MouseClick(ImGuiMouseButton_Left);
      ctx->Yield(3);
    };
    // The panel first (the part to place), then the tab it goes on.
    pick(glm::vec3(200.0f, 0.0f, 2.0f));
    const ui::PatternMateTool& tool = ui::PatternMateToolOf(*s_App);
    IM_CHECK(tool.haveA);
    IM_CHECK_EQ(tool.pending.a.occurrenceId, panel);
    IM_CHECK_EQ(tool.pending.a.anchor.patternId, copy);
    pick(glm::vec3(0.0f, 0.0f, 6.0f));
    IM_CHECK(tool.haveB);
    IM_CHECK_EQ(tool.pending.b.occurrenceId, tab);
    IM_CHECK_EQ(tool.pending.b.anchor.patternId, pat);
    IM_CHECK(tool.why.empty());
    ctx->ItemClick("//Fasten by pattern###ToolWindow/###pmate_add");
    ctx->Yield(3);

    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)1);
    const Mate m = s_App->assembly->GetMates().front();
    IM_CHECK(assembly::IsPatternMate(m));
    IM_CHECK(m.error.empty());
    IM_CHECK_EQ(tool.added, 1);
    // Every hole of the panel on its hole of the tab, as the two stand.
    const auto worldHoles = [&](uint64_t occ, uint64_t feature) {
      Connector c;
      c.occurrenceId = occ;
      c.anchor.patternId = feature;
      const auto side = assembly::ResolveConnectorPattern(
          c, *s_App->assembly, ui::PartResolverFor(*s_App),
          ui::AssemblyResolverFor(*s_App));
      std::map<uint32_t, glm::dvec3> out;
      if (!side)
        return out;
      const glm::dmat4 at = s_App->assembly->FindById(occ)->Rigid();
      for (const PatternHole& h : side->pattern->Holes())
        out[h.id] = glm::dvec3(at * glm::dvec4(h.position, 1.0));
      return out;
    };
    const auto a = worldHoles(tab, pat);
    const auto b = worldHoles(panel, copy);
    IM_CHECK_EQ(a.size(), (size_t)2);
    IM_CHECK_EQ(b.size(), (size_t)2);
    for (const auto& [id, p] : a)
      IM_CHECK(b.contains(id) && glm::length(b.at(id) - p) < 1e-6);
    // The Model panel lists it, with its hole count.
    IM_CHECK(ctx->ItemExists(
        ("//###Model/###mate_row_" + std::to_string(m.id)).c_str()));
    ctx->ItemClick("//Fasten by pattern###ToolWindow/###pmate_done");
    ctx->Yield(2);
    IM_CHECK(!ui::PatternMateToolOpen(*s_App));

    // One undo step takes it back.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)0);
  };

  // A copied pattern's editor retakes the copy: "Update from source" replaces
  // the feature object, and the editor drew the rest of the pattern's rows
  // from the one it had freed (a use-after-free ASan names; the same shape
  // as the Model panel's Derived verbs, which crashed the GUI suite).
  t = IM_REGISTER_TEST(engine, "pattern", "copy_editor_updates_from_source");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    const auto topFace = [](const Document& d) {
      for (const auto& [idx, name] : d.GetBodies()[0].elementMap.names) {
        glm::dvec3 c, nrm, u;
        if (d.GetBodies()[0].shape.FacePlane(idx, c, nrm, u) &&
            nrm.z > 1 - 1e-9)
          return name;
      }
      return std::string();
    };
    Document& tabDoc = *Doc();
    tabDoc.AddFeature(std::make_unique<BoxFeature>(
        "Tab", glm::dvec3(-30.0, -20.0, 0.0), 60.0, 40.0, 6.0));
    tabDoc.Regenerate();
    auto hp = std::make_unique<HolePatternFeature>("Tab holes");
    hp->face = {tabDoc.GetFeature(0)->GetId(), topFace(tabDoc)};
    hp->points = {{-12.0, 4.0}, {12.0, 4.0}};
    hp->pointExprs.assign(2, Vec2Exprs{});
    tabDoc.AddFeature(std::move(hp));
    tabDoc.Regenerate();
    const uint64_t pat = tabDoc.GetFeature(1)->GetId();
    const uint64_t tabPart = s_App->parts[0].id;

    // The panel's copy does not follow, so the source's next change waits
    // for the verb.
    ui::AddPart(*s_App, "Panel");
    Document& panelDoc = *Doc();
    panelDoc.AddFeature(std::make_unique<BoxFeature>(
        "Panel", glm::dvec3(-40.0, -30.0, 0.0), 80.0, 60.0, 2.0));
    panelDoc.Regenerate();
    auto cp = std::make_unique<HolePatternFeature>("Panel holes");
    cp->face = {panelDoc.GetFeature(0)->GetId(), topFace(panelDoc)};
    IM_CHECK(ui::PointPatternAt(*s_App, *cp, tabPart, pat).empty());
    cp->follow = false;
    panelDoc.AddFeature(std::move(cp));
    panelDoc.Regenerate();
    const uint64_t copy = panelDoc.GetFeature(1)->GetId();
    const auto copyHoles = [&] {
      return dynamic_cast<const HolePatternFeature*>(
                 Doc()->FindFeatureById(copy))
          ->Holes()
          .size();
    };
    IM_CHECK_EQ(copyHoles(), (size_t)2);

    // The source grows a third hole.
    ui::SetActivePart(*s_App, 0);
    ctx->Yield(2);
    auto* src = dynamic_cast<HolePatternFeature*>(Doc()->FindFeatureById(pat));
    IM_CHECK(src != nullptr);
    src->points.push_back({0.0, -8.0});
    src->pointExprs.push_back(Vec2Exprs{});
    Doc()->Regenerate();
    IM_CHECK_EQ(src->Holes().size(), (size_t)3);
    ui::SetActivePart(*s_App, 1);
    ctx->Yield(2);
    IM_CHECK_EQ(copyHoles(), (size_t)2);

    ui::OpenFeatureEditor(*s_App, copy);
    ctx->Yield(2);
    ctx->ItemClick("//###ToolWindow/###pattern_update");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->sketchEdit.actionMsg.c_str(), "");
    IM_CHECK_EQ(copyHoles(), (size_t)3);
    // The editor is still on the copy, drawn from the new object.
    IM_CHECK_EQ(s_App->editFeatureId, copy);
    IM_CHECK(ctx->ItemExists("//###ToolWindow/###pattern_update"));
  };

  // A fastener is placed by clicking a hole's rim (docs/parts/README.md).
  //
  // The whole verb: arm from the toolbar, click the rim in the viewport, and
  // the size and the length derive from what was clicked. Clicked all the way
  // through — including the rim, at a point computed from the fixture's own
  // geometry — because the thing being tested is that a person can reach it.
  t = IM_REGISTER_TEST(engine, "parts",
                       "a_fastener_is_placed_by_picking_a_rim");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();

    // A 60 x 60 x 10 plate with a 6.6 bore — an M6 normal clearance, which is
    // what makes the size derivable. Built through the document API: the
    // fixture is not what is under test.
    Document& doc = *Doc();
    doc.AddFeature(std::make_unique<BoxFeature>(
        "Plate", glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 10.0));
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Bore", glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(0, 0, 1), 3.3, 12.0));
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Drill", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
        BooleanOp::Subtract));
    doc.GetFeature(2)->SetMaterial("steel");
    doc.Regenerate();
    ctx->Yield(2);
    const uint64_t partId = s_App->parts[0].id;

    const size_t asmIdx = ui::AddAssembly(*s_App, "Joint");
    ui::SetActivePart(*s_App, asmIdx);
    for (int i = 0; i < 2; ++i) {
      Occurrence o;
      o.name = "Plate " + std::to_string(i + 1);
      o.partId = partId;
      o.fixed = true;
      o.position = glm::vec3(0.0f, 0.0f, i == 0 ? 0.0f : -10.0f);
      s_App->assembly->AddOccurrence(o);
    }
    ctx->Yield(4);
    const size_t before = s_App->assembly->GetOccurrences().size();
    IM_CHECK_EQ(before, (size_t)2);

    // Look at the top rim from an ANGLE, not down the bore. Head-on, all four
    // rims in the stack project onto the same circle and only
    // FaceSelector::PickEdge's nearest-wins tie-break picks the top one —
    // that is not what this test is about.
    const glm::vec3 rim(3.3f, 0.0f, 10.0f); // a point ON the top rim circle
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(rim);
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(rim + glm::vec3(26.0f, -26.0f, 26.0f));
    ctx->Yield(3);

    // Arm it from the toolbar, and with nothing picked Place must be REFUSED
    // rather than absent or silently inert (U10) — the same rule that caught
    // File > Save doing nothing on this very tab.
    ToolbarClick(ctx, "###tb_fastener");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerTool.open);
    {
      const ImGuiTestItemInfo place =
          ctx->ItemInfo("//Fastener###ToolWindow/###fastener_place");
      IM_CHECK((place.ItemFlags & ImGuiItemFlags_Disabled) != 0);
    }

    // The rim, in the viewport.
    ctx->MouseMoveToPos(WorldToWindow(rim));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(s_App->fastenerTool.rimElement.IsSet());
    IM_CHECK(s_App->fastenerTool.rimOccurrence != 0);
    IM_CHECK(s_App->fastenerTool.ok);
    // 20 mm of plate, and 20 is a length an M6 is made in.
    IM_CHECK_STR_EQ(s_App->fastenerTool.summary.substr(0, 6).c_str(), "M6x20 ");

    // The OPTIONAL second pick, which had no GUI at all until it was asked
    // for: "did you add a GUI path for the override far end?". It appears
    // only once a rim gives it an axis to mean something on, and clicking it
    // arms the tool's OTHER slot rather than re-arming the rim.
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_far");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kFastenerToolSlot);
    IM_CHECK_EQ(s_App->slotPick.slot, (int)ui::PickSlot::FastenerFarEnd);
    // Answering it with the rim the joint STARTS at is refused with a reason,
    // in the window, rather than silently accepted as a zero-length joint.
    ctx->MouseMoveToPos(WorldToWindow(rim));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(s_App->fastenerTool.farElement.IsSet());
    IM_CHECK(!s_App->fastenerTool.ok);
    IM_CHECK(s_App->fastenerTool.why.find("head's side") != std::string::npos);
    // And Clear puts it back, which is the whole reason the row has one: a
    // second pick you cannot take back is a tool you have to close and reopen.
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_far_clear");
    ctx->Yield(3);
    IM_CHECK(!s_App->fastenerTool.farElement.IsSet());
    IM_CHECK(s_App->fastenerTool.ok);

    // The joint options are addressable — buttons and checkboxes, never a
    // bare combo, which gathers with an empty label and cannot be reached.
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_nut");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerTool.ok);
    IM_CHECK(s_App->fastenerTool.summary.find("nut") != std::string::npos);
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_std_iso7380");
    ctx->Yield(2);
    IM_CHECK_STR_EQ(s_App->fastenerTool.standard.c_str(), "iso7380");

    // The GHOST: a translucent joint in the hole BEFORE anything is placed,
    // because "ISO 7380" says nothing about what you are getting. Its count
    // tracks what is TICKED, which is the assertion that catches a preview
    // showing a bare screw while the checkboxes promise washers and a nut.
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->fastenerTool.plan.size(), (size_t)2); // screw + nut
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(),
                s_App->fastenerTool.plan.size());
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_washer_head");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->fastenerTool.plan.size(), (size_t)3);
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(), (size_t)3);
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_washer_head");
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(), (size_t)2);

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_place");
    ctx->Yield(4);
    // Placing clears the pick and re-arms, so the preview goes with it —
    // a ghost still hanging in the hole next to the real screw would read
    // as a double-placement.
    IM_CHECK(s_App->gpu.fastenerGhostInstances.empty());
    // The screw and its nut, and the session is STILL OPEN with the rim
    // cleared and the pick re-armed: holes come in patterns.
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 2);
    IM_CHECK(s_App->fastenerTool.open);
    IM_CHECK(!s_App->fastenerTool.rimElement.IsSet());
    IM_CHECK_EQ(s_App->fastenerTool.placed, 1);
    // And the JOINT, which is what a bolt is for: the two plates are now
    // mated to each other, so dragging one carries the other instead of
    // tearing the joint in half. Reported twice from use on 2026-09-01 —
    // "did we not build the mate for the fasteners?", then "I also don't see
    // the mates in the mate list" — so the tally says it in the tool's own
    // window as well as putting it where a person looks for it.
    IM_CHECK_EQ(s_App->fastenerTool.joined, 1);
    IM_CHECK_EQ(s_App->assembly->GetMates().size(), (size_t)1);

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_done");
    ctx->Yield(2);
    IM_CHECK(!s_App->fastenerTool.open);
    // And it goes when the session does — a ghost that outlives its tool
    // haunts whatever document you switch to next.
    ctx->Yield(2);
    IM_CHECK(s_App->gpu.fastenerGhostInstances.empty());

    // Ctrl+Z takes the whole joint back in ONE step — the screw, its nut and
    // the mate — and Ctrl+Y puts it back. It used to skip the placement
    // and undo whatever came before it
    // (docs/parts/README.md#placing-is-one-undo-step).
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before);
    IM_CHECK(s_App->assembly->GetMates().empty());
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Y);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 2);
    IM_CHECK_EQ(s_App->assembly->GetMates().size(), (size_t)1);

    // And the other half: a stack that moved under a placed screw has to be
    // ASKED about, because deriving a length from other documents' geometry
    // cannot be a live binding (A2). Until this button existed the question
    // could only be put over the script API, which means in practice nobody
    // put it.
    const auto showPanel = [&](const char* title) {
      ImGuiWindow* w = ImGui::FindWindowByName(title);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    };
    showPanel(ui::kPanelModel);
    // ItemOpen, not ItemClick: a click TOGGLES, and an ImGui collapsing
    // header keeps its state for the life of the process. Whenever a
    // predecessor left the BOM section open — bom_counts_through_a_sub_
    // assembly does, and a shuffled run puts it immediately before this one
    // often enough — the click closed it instead, and everything inside went
    // out of reach ("Unable to locate item ###bom_check_fasteners").
    // The BOM is a floating window from the toolbar
    // (docs/ui/panels.md#assembly-tab-the-model-panel). Opened only if it is
    // not: the button toggles, and a predecessor may have left it up.
    if (!s_App->bomWindowOpen)
      ToolbarClick(ctx, "###tb_asm_bom");
    ctx->Yield(2);
    IM_CHECK(s_App->bomWindowOpen);
    ctx->ItemClick("//###BomWindow/###bom_check_fasteners");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerChecked);
    IM_CHECK(s_App->fastenerChecks.empty()); // nothing has moved yet

    for (Occurrence& o : s_App->assembly->GetOccurrences())
      if (o.name == "Plate 2")
        o.position.z -= 15.0f;
    s_App->assembly->BumpVersion();
    ctx->Yield(3);
    ctx->ItemClick("//###BomWindow/###bom_check_fasteners");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->fastenerChecks.size(), (size_t)1);
    // What it complains ABOUT changed with the alternator round and is worth
    // reading rather than pattern-matching: a joint now ends at its NUT, so
    // this screw still reaches its own nut and "too short" is no longer true.
    // The plate slid over the hardware, which leaves the nut inside it.
    IM_CHECK(s_App->fastenerChecks[0].find("nut buried in") !=
             std::string::npos);
    s_App->bomWindowOpen = false; // a floating window must not outlive its test
  };

  // Fill the pattern (docs/assemblies/README.md#fasteners-in-a-pattern): a
  // panel placed on a tab by a pattern mate, both drilled. A click on one of
  // the panel's holes in the Fastener tool offers every hole of its pattern,
  // the ghost joint in each, and one click places them all -- hardware only,
  // the pattern mate locating the joint -- as one undo step.
  t = IM_REGISTER_TEST(engine, "parts", "fill_the_pattern_places_every_screw");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    const auto faceFacing = [](const Document& d, const glm::dvec3& n) {
      for (const auto& [idx, name] : d.GetBodies()[0].elementMap.names) {
        glm::dvec3 c, nrm, u;
        if (d.GetBodies()[0].shape.FacePlane(idx, c, nrm, u) &&
            glm::dot(nrm, n) > 1 - 1e-9)
          return name;
      }
      return std::string();
    };
    const auto drill = [](uint64_t pattern) {
      auto ho =
          std::make_unique<HoleFeature>("Holes", 0, HoleKind::Simple, 1, 1);
      ho->patternId = pattern;
      ho->fitKind = "normal";
      ho->through = true;
      return ho;
    };
    Document& tabDoc = *Doc();
    tabDoc.AddFeature(std::make_unique<BoxFeature>(
        "Tab", glm::dvec3(-30.0, -20.0, 0.0), 60.0, 40.0, 6.0));
    tabDoc.Regenerate();
    auto hp = std::make_unique<HolePatternFeature>("Tab holes");
    hp->face = {tabDoc.GetFeature(0)->GetId(), faceFacing(tabDoc, {0, 0, 1})};
    hp->points = {{-12.0, 4.0}, {12.0, 4.0}, {0.0, -9.0}};
    hp->pointExprs.assign(3, Vec2Exprs{});
    hp->thread = "M5";
    tabDoc.AddFeature(std::move(hp));
    const uint64_t pat = tabDoc.GetFeature(1)->GetId();
    tabDoc.AddFeature(drill(pat));
    tabDoc.Regenerate();
    const uint64_t tabPart = s_App->parts[0].id;

    ui::AddPart(*s_App, "Panel");
    Document& panelDoc = *Doc();
    panelDoc.AddFeature(std::make_unique<BoxFeature>(
        "Panel", glm::dvec3(-40.0, -30.0, 0.0), 80.0, 60.0, 2.0));
    panelDoc.Regenerate();
    auto cp = std::make_unique<HolePatternFeature>("Panel holes");
    cp->face = {panelDoc.GetFeature(0)->GetId(),
                faceFacing(panelDoc, {0, 0, -1})};
    cp->facing = HolePatternFeature::Facing::Opposed;
    IM_CHECK(ui::PointPatternAt(*s_App, *cp, tabPart, pat).empty());
    panelDoc.AddFeature(std::move(cp));
    const uint64_t copy = panelDoc.GetFeature(1)->GetId();
    panelDoc.AddFeature(drill(copy));
    panelDoc.Regenerate();
    const uint64_t panelPart = s_App->parts[1].id;

    ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Joint"));
    Occurrence ot;
    ot.name = "Tab";
    ot.partId = tabPart;
    ot.fixed = true;
    const uint64_t tab = s_App->assembly->AddOccurrence(ot);
    Occurrence op;
    op.name = "Panel";
    op.partId = panelPart;
    op.position = glm::dvec3(200.0, 0.0, 0.0);
    const uint64_t panel = s_App->assembly->AddOccurrence(op);
    Connector ca, cb;
    ca.occurrenceId = tab;
    ca.anchor.patternId = pat;
    cb.occurrenceId = panel;
    cb.anchor.patternId = copy;
    const std::vector<ui::PatternPair> pairs = {{ca, cb}};
    const ui::PatternMatePlan plan = ui::PlanPatternMates(*s_App, pairs, false);
    IM_CHECK(plan.ok);
    IM_CHECK_EQ(
        ui::AddPatternMates(*s_App, pairs, plan, "", 0.0, "", false).size(),
        (size_t)1);
    ctx->Yield(4);

    // A point on the rim of the panel's hole 0, where the head goes: the
    // panel's top, 8 mm up.
    std::string why;
    const std::optional<ElementRef> rimRef = ui::RimOfPatternHole(
        *ui::PartDocById(*s_App, panelPart),
        *dynamic_cast<const HolePatternFeature*>(
            ui::PartDocById(*s_App, panelPart)->FindFeatureById(copy)),
        0, &why);
    IM_CHECK(rimRef.has_value());
    const std::optional<Measure::RimCircle> circle = Measure::RimCircleOf(
        ui::PartDocById(*s_App, panelPart)->GetBodies(), *rimRef);
    IM_CHECK(circle.has_value());
    const glm::dmat4 pw =
        ui::OccurrenceMatrix(*s_App->assembly->FindById(panel));
    const glm::dvec3 centre(pw * glm::dvec4(circle->centre, 1.0));
    IM_CHECK(std::abs(centre.z - 8.0) < 1e-6);
    const glm::vec3 rim(centre + glm::dvec3(circle->radius, 0.0, 0.0));
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(rim);
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(rim + glm::vec3(26.0f, -26.0f, 26.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_fastener");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerTool.open);
    ctx->MouseMoveToPos(WorldToWindow(rim));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    const auto& tool = s_App->fastenerTool;
    IM_CHECK(tool.rimElement.IsSet());
    IM_CHECK_EQ(tool.rimOccurrence, panel);
    IM_CHECK(tool.ok);
    // The hole is one of a pattern: offered, every hole's joint planned and
    // ghosted -- a screw in each of three.
    IM_CHECK_EQ(tool.patternFeature, copy);
    IM_CHECK(tool.patternOk);
    IM_CHECK_EQ(tool.patternHoles, 3);
    IM_CHECK_EQ(tool.patternPlan.size(), (size_t)3);
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(), (size_t)3);
    // A nut on each: the plan grows with what is ticked.
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_nut");
    ctx->Yield(3);
    IM_CHECK(tool.patternOk);
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(), (size_t)6);

    const size_t before = s_App->assembly->GetOccurrences().size();
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_fill_pattern");
    ctx->Yield(4);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 6);
    // Hardware only: the pattern mate is still the only mate.
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)1);
    IM_CHECK_EQ(tool.placed, 3);
    IM_CHECK_EQ(tool.joined, 0);
    IM_CHECK(!tool.rimElement.IsSet());
    IM_CHECK_EQ(tool.patternFeature, (uint64_t)0);
    ctx->Yield(2);
    IM_CHECK(s_App->gpu.fastenerGhostInstances.empty());
    IM_CHECK(ui::CheckFasteners(*s_App).findings.empty());

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_done");
    ctx->Yield(2);
    // One undo takes every joint back.
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before);
  };

  // Stage 3 ("Through a point"): pick a point on two un-drilled stacked
  // plates, see the drill ghost + stack breakdown, toggle nut, place, and
  // verify holes are drilled + hardware + Bolted mate pass CheckFasteners.
  t = IM_REGISTER_TEST(engine, "parts",
                       "a_bolt_through_a_point_drills_its_stack");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();

    Document& loDoc = *Doc();
    loDoc.AddFeature(std::make_unique<BoxFeature>(
        "Lower", glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 10.0));
    loDoc.GetFeature(0)->SetMaterial("steel");
    loDoc.Regenerate();
    const uint64_t lowerId = s_App->parts[0].id;

    const size_t upIdx = ui::AddPart(*s_App, "Upper");
    ui::SetActivePart(*s_App, upIdx);
    Document& upDoc = *Doc();
    upDoc.AddFeature(std::make_unique<BoxFeature>(
        "Upper", glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 10.0));
    upDoc.GetFeature(0)->SetMaterial("steel");
    upDoc.Regenerate();
    const uint64_t upperId = s_App->parts[upIdx].id;

    const size_t asmIdx = ui::AddAssembly(*s_App, "Stack");
    ui::SetActivePart(*s_App, asmIdx);
    const auto addPlate = [&](const char* name, uint64_t pid, float z) {
      Occurrence o;
      o.name = name;
      o.partId = pid;
      o.fixed = true;
      o.position = glm::vec3(0.0f, 0.0f, z);
      return s_App->assembly->AddOccurrence(o);
    };
    addPlate("Lower", lowerId, 0.0f);
    addPlate("Upper", upperId, 10.0f);
    ctx->Yield(4);
    const size_t before = s_App->assembly->GetOccurrences().size();
    IM_CHECK_EQ(before, (size_t)2);

    const glm::vec3 target(0.0f, 0.0f, 20.0f);
    s_App->camera->StopAnimation();
    s_App->camera->SetTarget(target);
    s_App->camera->SetUp(glm::vec3(0, 0, 1));
    s_App->camera->SetPosition(target + glm::vec3(28.0f, -28.0f, 28.0f));
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_fastener");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerTool.open);

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_mode_through");
    ctx->Yield(2);
    IM_CHECK(s_App->fastenerTool.throughMode);

    ctx->MouseMoveToPos(WorldToWindow(target));
    ctx->Yield();
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(s_App->fastenerTool.hasThroughPoint);
    IM_CHECK(s_App->fastenerTool.ok);
    IM_CHECK_EQ(s_App->fastenerTool.throughLayers.size(), (size_t)2);
    IM_CHECK(s_App->fastenerTool.throughLayers[0].status == "drill");
    IM_CHECK(s_App->fastenerTool.throughLayers[1].status == "drill");
    // The size starts from the stack, not a literal: two 10 mm plates take
    // an M10 until a size is chosen.
    IM_CHECK_STR_EQ(s_App->fastenerTool.size.c_str(), "M10");

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_size_M6");
    ctx->Yield(2);
    ctx->ItemClick("//Fastener###ToolWindow/###fastener_nut");
    ctx->Yield(2);
    // Ghost shows screw + nut (2) plus 2 planned drill cylinders (2) = 4.
    IM_CHECK_EQ(s_App->gpu.fastenerGhostInstances.size(), (size_t)4);

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_place");
    ctx->Yield(4);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 2);
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)1);
    IM_CHECK(s_App->gpu.fastenerGhostInstances.empty());

    const auto countHoles = [](const Document* doc) {
      int n = 0;
      for (const auto& f : doc->GetFeatures()) {
        if (f && f->TypeName() == "Hole")
          ++n;
      }
      return n;
    };
    IM_CHECK_EQ(countHoles(s_App->parts[0].doc.get()), 1);
    IM_CHECK_EQ(countHoles(s_App->parts[upIdx].doc.get()), 1);
    IM_CHECK(ui::CheckFasteners(*s_App).findings.empty());

    ctx->ItemClick("//Fastener###ToolWindow/###fastener_done");
    ctx->Yield(2);
    IM_CHECK(s_App->gpu.fastenerGhostInstances.empty());

    // The holes and the hardware are ONE step: Ctrl+Z takes both back,
    // Ctrl+Y brings both again (docs/parts/README.md#placing-is-one-undo-step).
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before);
    IM_CHECK_EQ(s_App->assembly->MateCount(), (size_t)0);
    IM_CHECK_EQ(countHoles(s_App->parts[0].doc.get()), 0);
    IM_CHECK_EQ(countHoles(s_App->parts[upIdx].doc.get()), 0);
    ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Y);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetOccurrences().size(), before + 2);
    IM_CHECK_EQ(countHoles(s_App->parts[0].doc.get()), 1);
    IM_CHECK_EQ(countHoles(s_App->parts[upIdx].doc.get()), 1);
    IM_CHECK(ui::CheckFasteners(*s_App).findings.empty());
  };

  // A project variable is edited from an assembly tab, by clicking.
  //
  // Reported 2026-09-01: File > Save did nothing on an assembly tab because
  // it guarded on `state.document`, which is NULL there. The Variables panel
  // had the same guard and the same shape of bug — project variables live on
  // the AppState, are undoable across tabs and drive every part, and the
  // panel went blank on two of the three kinds of tab with no reason given.
  // Clicked rather than called, because the whole defect was that the widget
  // was not drawn.
  t = IM_REGISTER_TEST(engine, "variables",
                       "project_scope_is_editable_on_an_"
                       "assembly_tab");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();

    const auto showPanel = [&](const char* title) {
      ImGuiWindow* w = ImGui::FindWindowByName(title);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    };

    // Onto an assembly tab, where state.document is null by construction.
    const size_t asmIdx = ui::AddAssembly(*s_App, "Rig");
    ui::SetActivePart(*s_App, asmIdx);
    ctx->Yield(2);
    IM_CHECK(s_App->document == nullptr);

    // The panel is not blank: its one button works and the row it creates is
    // addressable and editable, from here.
    showPanel(ui::kPanelVariables);
    ctx->ItemClick("//###Variables/+ Add variable");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectParameters.size(), (size_t)1);
    ctx->ItemInputValue("//###Variables/###vars_table/###var_name_project_var1",
                        "span");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###vars_table/###var_expr_project_span",
                        "42");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectParameters.size(), (size_t)1);
    IM_CHECK_STR_EQ(s_App->projectParameters[0].name.c_str(), "span");
    IM_CHECK_STR_EQ(s_App->projectParameters[0].expression.c_str(), "42");

    showPanel(ui::kPanelModel); // or the next test starts on the wrong tab
  };

  // A project table built by clicking, and read by a variable
  // (docs/variables/README.md#tables): every cell of the section is
  // addressable by a stable name, and each edit goes through the same
  // SetProjectTable the RPC uses.
  t = IM_REGISTER_TEST(engine, "variables", "a_table_by_clicking");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    const auto showPanel = [&](const char* title) {
      ImGuiWindow* w = ImGui::FindWindowByName(title);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    };
    showPanel(ui::kPanelVariables);
    ctx->ItemOpen("//###Variables/###tables_header");
    ctx->Yield(2);
    ctx->ItemClick("//###Variables/###tables_add");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectTables.size(), (size_t)1);
    IM_CHECK_STR_EQ(s_App->projectTables[0].name.c_str(), "table1");
    ctx->ItemClick("//###Variables/###trow_add_table1");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectTables[0].rows.size(), (size_t)1);
    ctx->ItemInputValue("//###Variables/###table_table1/###tkey_table1_0",
                        "6002");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###table_table1/###tcell_table1_0_0",
                        "32");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###table_table1/###tcol_table1_0", "D");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###table_name_table1", "bearings");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectTables.size(), (size_t)1);
    const lookuptable::Table& table = s_App->projectTables[0];
    IM_CHECK_STR_EQ(table.name.c_str(), "bearings");
    IM_CHECK_STR_EQ(table.columns.at(0).c_str(), "D");
    IM_CHECK_STR_EQ(table.rows.at(0).key.c_str(), "6002");
    IM_CHECK_EQ(table.rows.at(0).values.at(0), 32.0);

    // A variable reads it.
    ctx->ItemClick("//###Variables/+ Add variable");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###vars_table/###var_expr_project_var1",
                        "lookup(\"bearings\", 6002, \"D\")");
    ctx->Yield(2);
    const Parameter* od = ui::FindProjectParameter(*s_App, "var1");
    IM_CHECK(od != nullptr);
    IM_CHECK_STR_EQ(od->error.c_str(), "");
    IM_CHECK_EQ(od->value, 32.0);
    // And the table cannot be deleted from under it; the panel says why.
    ctx->ItemClick("//###Variables/###table_del_bearings");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectTables.size(), (size_t)1);

    showPanel(ui::kPanelModel); // or the next test starts on the wrong tab
  };

  // The Literals section
  // (docs/variables/README.md#literals-that-should-be-expressions): Check
  // finds the extrude whose distance equals a variable, Use binds it, Extract +
  // Apply names the rest as ONE undo step, and the geometry never moves.
  t = IM_REGISTER_TEST(engine, "variables", "literals_by_clicking");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddRectSketch(ctx, 1, 2.0f);
    ToolbarCreateAccept(ctx, "###tb_extrude");
    ctx->Yield(2);
    Feature* extrude = Doc()->GetFeature(Doc()->FeatureCount() - 1);
    IM_CHECK_SILENT(extrude != nullptr);
    // By id: the undo below rebuilds the document, and `extrude` with it.
    const uint64_t extrudeId = extrude->GetId();
    double distance = 0.0;
    extrude->VisitExprs([&](const ExprSlot& slot) {
      if (distance == 0.0)
        distance = slot.Value(); // an extrude's first field is its distance
    });
    IM_CHECK(distance > 0.0);
    const double volume = Doc()->GetBodies().at(0).shape.Volume();
    // A variable equal to it, as a generator leaves one beside a literal.
    IM_CHECK(ui::SetProjectVariable(
        *s_App, "plate_t", literals::ExactNumber(distance), "mm, the plate"));
    const size_t vars = s_App->projectParameters.size();

    const auto showPanel = [&](const char* title) {
      ImGuiWindow* w = ImGui::FindWindowByName(title);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    };
    showPanel(ui::kPanelVariables);
    ctx->ItemOpen("//###Variables/###literals_header");
    ctx->Yield(2);
    // Extract: a dry run to read, then Apply -- one undo step, the
    // geometry where it was.
    ctx->ItemClick("//###Variables/###literals_extract");
    ctx->Yield(2);
    ctx->ItemClick("//###Variables/###literals_extract_apply");
    ctx->Yield(2);
    IM_CHECK_GT(s_App->projectParameters.size(), vars);
    IM_CHECK(std::abs(Doc()->GetBodies().at(0).shape.Volume() - volume) < 1e-6);
    ui::GlobalUndo(*s_App);
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectParameters.size(), vars);
    IM_CHECK(std::abs(Doc()->GetBodies().at(0).shape.Volume() - volume) < 1e-6);

    // Check finds the literal equal to plate_t, and Use binds it.
    ctx->ItemClick("//###Variables/###literals_check");
    ctx->Yield(2);
    const std::string use = "//###Variables/###literal_use_" +
                            std::to_string(extrudeId) + "_distance";
    ctx->ItemClick(use.c_str());
    ctx->Yield(2);
    const auto* bound =
        dynamic_cast<const ExtrudeFeature*>(Doc()->FindFeatureById(extrudeId));
    IM_CHECK(bound != nullptr);
    IM_CHECK_STR_EQ(bound->distance.expr.c_str(), "plate_t");
    IM_CHECK_EQ(s_App->projectParameters.size(), vars); // no new variable
    IM_CHECK(std::abs(Doc()->GetBodies().at(0).shape.Volume() - volume) < 1e-6);

    showPanel(ui::kPanelModel); // or the next test starts on the wrong tab
  };

  t = IM_REGISTER_TEST(engine, "configs", "a_parametric_family_by_clicking");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    // A 4 x 4 profile extruded 10: something a variable can actually drive.
    // (Box/Sphere/Cylinder cannot — the primitives carry no expression
    // fields at all, so a part built from them can never be configured.)
    AddRectSketch(ctx, 1, 2.0f);
    ToolbarCreateAccept(ctx, "###tb_extrude");
    ctx->Yield(2);
    // A 4 x 4 profile: every volume below is that area times the length.
    constexpr double kArea = 4.0 * 4.0;
    const double base = Doc()->GetBodies().at(0).shape.Volume();
    IM_CHECK(base > 0.0);

    // These panels share a dock node with Model, so bring each to the front
    // before clicking in it — and put Model back at the end, or the next
    // test starts on the wrong tab
    // (docs/ui/testing.md#independence-any-partition-is-valid).
    const auto showPanel = [&](const char* title) {
      ImGuiWindow* w = ImGui::FindWindowByName(title);
      IM_CHECK_SILENT(w != nullptr && w->DockNode != nullptr);
      ctx->ItemClick(w->TabId);
      ctx->Yield(2);
    };

    // A variable, by clicking. It lands in PROJECT scope — that is what the
    // panel's only button does.
    showPanel(ui::kPanelVariables);
    ctx->ItemClick("//###Variables/+ Add variable");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###vars_table/###var_name_project_var1",
                        "len");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Variables/###vars_table/###var_expr_project_len",
                        "30");
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->projectParameters.size(), (size_t)1);
    IM_CHECK_STR_EQ(s_App->projectParameters[0].name.c_str(), "len");

    // Drive the extrude from it: fx turns the dimension into an expression.
    // Fully qualified, never "**": a wildcard crawl through this many items
    // runs for minutes and trips the engine watchdog.
    showPanel(ui::kPanelModel);
    ctx->ItemDoubleClick("//###Model/Extrude 2##1");
    ctx->Yield(2);
    ctx->ItemClick("//###ToolWindow/Distance/fx");
    ctx->Yield(2);
    ctx->ItemInputValue("//###ToolWindow/Distance/##expr", "len");
    ctx->Yield(3);
    ctx->ItemClick("//###ToolWindow/Close");
    ctx->Yield(2);
    const double driven = Doc()->GetBodies().at(0).shape.Volume();
    ctx->LogInfo("base %.1f -> driven by len=30: %.1f", base, driven);
    IM_CHECK(std::abs(driven - kArea * 30.0) < 1e-3);

    // A configuration that overrides it. This is the row that used to read
    // "No variables to override".
    showPanel(ui::kPanelConfigurations);
    ctx->ItemClick("//###Configurations/+ Add configuration");
    ctx->Yield(2);
    IM_CHECK_EQ(Doc()->GetConfigurations().size(), (size_t)1);
    const uint64_t cfgId = Doc()->GetConfigurations()[0].id;
    ctx->ItemInputValue("//###Configurations/###cfg_name", "Short");
    ctx->Yield(2);
    ctx->ItemInputValue("//###Configurations/cfg_overrides/###cfg_override_len",
                        "10");
    ctx->Yield(3);
    const double shortVol = Doc()->GetBodies().at(0).shape.Volume();
    ctx->LogInfo("Short (len=10): %.1f", shortVol);
    IM_CHECK(std::abs(shortVol - kArea * 10.0) < 1e-3);

    // ...and back. A configuration that cannot be left is not a
    // configuration, it is an edit.
    ctx->ItemClick("//###Configurations/Base (as authored)");
    ctx->Yield(3);
    IM_CHECK(std::abs(Doc()->GetBodies().at(0).shape.Volume() - driven) < 1e-3);
    const std::string row =
        "//###Configurations/Short###cfg_row_" + std::to_string(cfgId);
    ctx->ItemClick(row.c_str());
    ctx->Yield(3);
    IM_CHECK(std::abs(Doc()->GetBodies().at(0).shape.Volume() - shortVol) <
             1e-3);
    showPanel(ui::kPanelModel); // leave the dock as the next test expects it
  };

  // Two ways to do one thing, and nothing checking they agree. add_drawing_view
  // dropped every view at the sheet centre at 1:1 while the Add view button
  // fitted a standard scale and placed it clear of the others — so a scripted
  // sheet came out as a pile and a clicked one came out as a drawing. Nobody
  // noticed because each path had its own test.
  //
  // The bar is the document state, not the code path: do it by clicking, do
  // it by RPC, and the two documents have to match. Add a pair here whenever
  // an action grows a second way to reach it.

  // The assembly's own round mates ARE the pairing, so "Check fits" needs no
  // setup beyond tolerancing the two faces. What is under test is the button
  // and the summary — the walk itself is covered by tolerances_smoke.
  t = IM_REGISTER_TEST(engine, "tolerance", "check_fits_from_the_panel");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    AddFixtureCylinder(ctx);
    ctx->Yield();
    const uint64_t partId = s_App->parts[0].id;
    Document* part = ui::PartDocById(*s_App, partId);
    IM_CHECK(part != nullptr);

    // The cylindrical face, off the element map rather than a hard-coded name.
    const Body& body = part->GetBodies()[0];
    std::string round;
    for (const auto& [index, name] : body.elementMap.names) {
      const auto face = Measure::DescribeFaceAt(body, index);
      if (face && face->kind == "cylinder") {
        round = name;
        break;
      }
    }
    IM_CHECK(!round.empty());
    const ElementRef ref{body.createdBy, round};

    const size_t asmIdx = ui::AddAssembly(*s_App, "Rig");
    ui::SetActivePart(*s_App, asmIdx);
    Occurrence bore;
    bore.name = "Housing";
    bore.partId = partId;
    bore.fixed = true;
    const uint64_t boreOcc = s_App->assembly->AddOccurrence(bore);
    Occurrence shaft;
    shaft.name = "Shaft";
    shaft.partId = partId;
    const uint64_t shaftOcc = s_App->assembly->AddOccurrence(shaft);
    Mate m;
    m.type = MateType::Revolute;
    m.name = "journal";
    m.a.occurrenceId = boreOcc;
    m.a.anchor.face = ref;
    m.b.occurrenceId = shaftOcc;
    m.b.anchor.face = ref;
    s_App->assembly->AddMate(m);
    ctx->Yield(2);

    const auto press = [&]() {
      if (!s_App->bomWindowOpen)
        ToolbarClick(ctx, "###tb_asm_bom"); // the BOM window, from the bar
      ctx->Yield();
      ctx->ItemClick("//###BomWindow/###bom_check_fits");
      ctx->Yield(2);
    };

    // Untoleranced, the joint is UNVERIFIED and says so — never a pass.
    press();
    IM_CHECK(s_App->fitsChecked);
    IM_CHECK_EQ(s_App->fitChecks.size(), (size_t)1);
    IM_CHECK(s_App->fitSummary.find("0 passed") != std::string::npos);
    IM_CHECK(s_App->fitSummary.find("1 unverified") != std::string::npos);

    // Both sides are the SAME part here, so one tolerance would make both
    // sides a bore. H7 against g6 needs two parts; what this asserts is that
    // the check moves off "unverified" once the faces carry intent, and that
    // two hole classes are refused by name rather than guessed apart.
    Tolerance tol;
    tol.ref = ref;
    tol.isoClass = "H7";
    part->SetTolerance(tol);
    ctx->Yield();
    press();
    IM_CHECK_EQ(s_App->fitChecks.size(), (size_t)1);
    IM_CHECK(s_App->fitSummary.find("1 unverified") != std::string::npos);
    IM_CHECK(s_App->fitChecks[0].find("has to be the bore") !=
             std::string::npos);
    s_App->bomWindowOpen = false; // a floating window must not outlive its test
  };

  // The Swept volume tool (docs/assemblies/README.md#reading-an-envelope):
  // with no assembly it opens refusing, saying so; with one it takes the
  // study and what it turns, its clearance the part's print gap a side,
  // and the window's frame picker takes the sweep again in that frame.
  t = IM_REGISTER_TEST(engine, "assembly", "swept_volume_tool_defaults");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("File/New");
    ctx->Yield();
    AddFixtureBox(ctx);
    ToolbarClick(ctx, "###tb_swept_volume");
    ctx->Yield(2);
    IM_CHECK(ui::HasPendingFeature(*s_App));
    IM_CHECK((ctx->ItemInfo("//###ToolWindow/###tw_accept").ItemFlags &
              ImGuiItemFlags_Disabled) != 0);
    ui::CancelPendingFeature(*s_App);
    ctx->Yield();

    ctx->MenuClick("File/New");
    ctx->Yield();
    SetupFor(ctx, Needs::MovingAssembly);
    Doc()->SetPrintProcess(printfit::Process{"fdm", "petg", std::nullopt});
    ToolbarClick(ctx, "###tb_swept_volume");
    ctx->Yield(2);
    auto* sv = dynamic_cast<SweptVolumeFeature*>(
        Doc()->FindFeatureById(s_App->pendingFeatureId));
    IM_CHECK_SILENT(sv != nullptr);
    const AssemblyDocument* rig = ui::AssemblyDocById(*s_App, sv->assembly);
    IM_CHECK_SILENT(rig != nullptr);
    IM_CHECK_EQ(sv->studies.size(), (size_t)1);
    IM_CHECK_EQ(sv->of.size(), (size_t)1);
    const Occurrence* moved = rig->FindById(sv->of[0][0]);
    IM_CHECK(moved != nullptr && moved->name == "Arm");
    IM_CHECK(sv->frame.empty());
    IM_CHECK(sv->hasClearance);
    IM_CHECK(sv->clearanceMm.value > 0.0);
    IM_CHECK(!sv->asset.empty());
    const std::string inAssembly = sv->asset;
    // The frame: the Base, held fixed, under the arm turning about it -- a
    // different snapshot.
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###Frame/Base");
    ctx->SetRef("//##MainMenuBar");
    ctx->Yield(2);
    sv = dynamic_cast<SweptVolumeFeature*>(
        Doc()->FindFeatureById(s_App->pendingFeatureId));
    IM_CHECK_SILENT(sv != nullptr);
    IM_CHECK_EQ(sv->frame.size(), (size_t)1);
    IM_CHECK(rig->FindById(sv->frame[0])->name == "Base");
    IM_CHECK(!sv->asset.empty() && sv->asset != inAssembly);
    GuiShot(ctx, "swept_volume_tool");
    IM_CHECK(WaitFor(
        ctx, "the preview to build",
        [] { return !ui::AnyFeatureBuildPending(*s_App); }, 60.0));
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield(2);
    IM_CHECK(WaitFor(
        ctx, "the envelope to build",
        [] { return !ui::AnyFeatureBuildPending(*s_App); }, 60.0));
    const Feature* made = Doc()->GetFeature(Doc()->FeatureCount() - 1);
    IM_CHECK_STR_EQ(made->GetError().c_str(), "");
    bool envelope = false;
    for (const Body& b : Doc()->GetBodies())
      envelope = envelope || (b.IsMesh() && b.reference);
    IM_CHECK(envelope);
  };

  // Attach by the menu and picks (docs/assemblies/README.md
  // #attaching-in-the-gui), with each seat. Pin A from its row's menu,
  // where it stands: a click on the plate (lit on hover), Attach -- it rides
  // on the plate at its offset in the plate's frame, nothing moved, and one
  // Ctrl+Z takes it back. Pin B selected first, then the toolbar, on the
  // hole under it, its parent picked on the plate's ROW: seated in bore B,
  // no offset. Pin A again, on two faces, by two clicks in the viewport (the
  // round one first: the face says which it is): seated on the top and bore
  // A, its offset in that seat's frame.
  t = IM_REGISTER_TEST(engine, "assembly", "attach_by_menu_and_picks");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const AttachRig r = BuildAttachRig(ctx);
    const auto start = AttachState();
    const glm::vec3 plateTop(10.0f, 8.0f, 10.0f);

    // Where it stands.
    AttachFromRowMenu(ctx, r.pinA);
    IM_CHECK(ui::AttachToolOpen(*s_App));
    IM_CHECK_EQ(s_App->attachSession->rider, r.pinA);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kAttachToolSlot);
    IM_CHECK_EQ(s_App->slotPick.slot,
                static_cast<int>(ui::PickSlot::AttachParent));
    IM_CHECK(!AttachOffered(ctx)); // nothing to attach to yet
    ctx->MouseMoveToPos(WorldToWindow(plateTop));
    ctx->Yield(3);
    GuiShot(ctx, "attach_hovering_the_parent");
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->attachSession->parent, r.plate);
    IM_CHECK(AttachOffered(ctx));
    GuiShot(ctx, "attach_ready");
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ctx->ItemClick("//###ToolWindow/###attach_apply");
    ctx->Yield(3);
    IM_CHECK(!ui::AttachToolOpen(*s_App));
    {
      const Occurrence* a = s_App->assembly->FindById(r.pinA);
      IM_CHECK_EQ(a->attachedTo, r.plate);
      IM_CHECK(!a->attachSeat.IsSet());
      IM_CHECK(glm::distance(a->attachOffset, glm::dvec3(8.0, 32.0, 10.0)) <
               1e-9);
    }
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0 + 1);
    IM_CHECK(glm::distance(s_App->assembly->FindById(r.pinA)->position,
                           start[1].first) < 1e-9);
    GuiShot(ctx, "attach_attached_where_it_stands");
    ctx->SetRef("//##MainMenuBar");
    ctx->MenuClick("Edit/Undo");
    ctx->Yield(3);
    IM_CHECK(SameAttachState(AttachState(), start));

    // On the hole under it: selected first, then the toolbar, the parent
    // picked on its row in the Model panel.
    ctx->ItemClick(("//###Model/###occ_" + std::to_string(r.pinB)).c_str());
    ctx->Yield();
    ToolbarClick(ctx, "###tb_asm_attach");
    ctx->Yield(2);
    IM_CHECK(ui::AttachToolOpen(*s_App));
    IM_CHECK_EQ(s_App->attachSession->rider, r.pinB);
    ctx->ItemClick("//###ToolWindow/###attach_mode_hole");
    ctx->Yield();
    IM_CHECK(s_App->attachSession->mode == ui::AttachSeatMode::Hole);
    ctx->ItemClick(("//###Model/###occ_" + std::to_string(r.plate)).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->attachSession->parent, r.plate);
    IM_CHECK(AttachOffered(ctx));
    ctx->ItemClick("//###ToolWindow/###attach_apply");
    ctx->Yield(3);
    {
      const Occurrence* b = s_App->assembly->FindById(r.pinB);
      IM_CHECK_EQ(b->attachedTo, r.plate);
      IM_CHECK(b->attachSeat.IsSet());
      IM_CHECK(b->attachError.empty());
      IM_CHECK(glm::length(b->attachOffset) < 1e-6); // on the bore's axis
      IM_CHECK(glm::distance(b->position, start[2].first) < 1e-9);
    }

    // On two faces: Pin A, the bore's wall clicked first, then the top.
    AttachFromRowMenu(ctx, r.pinA);
    ctx->ItemClick("//###ToolWindow/###attach_mode_faces");
    ctx->Yield();
    IM_CHECK_EQ(s_App->slotPick.slot,
                static_cast<int>(ui::PickSlot::AttachSeatFace));
    ClickWorld(ctx, glm::vec3(20.0f, 24.0f, 6.0f)); // bore A's far wall
    IM_CHECK_STR_EQ(s_App->slotPick.miss.c_str(), "");
    IM_CHECK(s_App->attachSession->axis.IsSet());
    IM_CHECK_EQ(s_App->attachSession->parent, r.plate);
    IM_CHECK(!AttachOffered(ctx)); // one face is no seat
    ClickWorld(ctx, plateTop);
    IM_CHECK(s_App->attachSession->face.IsSet());
    IM_CHECK(AttachOffered(ctx));
    // Named in words, and lit on the plate while the tool is open.
    IM_CHECK_STR_EQ(s_App->attachSession->faceWords.c_str(),
                    "flat face of 'Plate'");
    IM_CHECK_STR_EQ(s_App->attachSession->axisWords.c_str(),
                    "round face of 'Plate'");
    const auto plateRanges = [&] {
      size_t n = 0;
      for (const ui::DocumentRenderMesh& m : s_App->gpu.documentMeshes)
        if (m.occurrenceId == r.plate)
          n += s_App->meshRenderer->InstanceHighlightRanges(m.meshId).size();
      return n;
    };
    ctx->Yield(2);
    IM_CHECK_EQ(plateRanges(), (size_t)2);
    GuiShot(ctx, "attach_on_two_faces");
    const ElementRef face = s_App->attachSession->face;
    const ElementRef axis = s_App->attachSession->axis;
    ctx->KeyPress(ImGuiKey_Enter); // Enter attaches too
    ctx->Yield(3);
    IM_CHECK(!ui::AttachToolOpen(*s_App));
    IM_CHECK_EQ(plateRanges(), (size_t)0); // the seat goes out with the tool
    {
      const Occurrence* a = s_App->assembly->FindById(r.pinA);
      IM_CHECK_EQ(a->attachedTo, r.plate);
      IM_CHECK(a->attachSeat.face.featureId == face.featureId &&
               a->attachSeat.face.name == face.name);
      IM_CHECK(a->attachSeat.axis.featureId == axis.featureId &&
               a->attachSeat.axis.name == axis.name);
      IM_CHECK(a->attachError.empty());
      // The seat's origin is where bore A's axis meets the top, (20, 20,
      // 10), its X the plate's.
      IM_CHECK(glm::distance(a->attachOffset, glm::dvec3(-12.0, 12.0, 0.0)) <
               1e-6);
      IM_CHECK(glm::distance(a->position, start[1].first) < 1e-9);
    }
    // The row says what it rides on.
    ctx->ItemClick(("//###Model/###occ_" + std::to_string(r.pinA)).c_str());
    ctx->Yield(2);
    GuiShot(ctx, "attach_row_names_its_parent");
    // It follows its plate.
    ui::SnapshotAssembly(*s_App);
    s_App->assembly->FindById(r.plate)->position = glm::dvec3(10.0, 0.0, 0.0);
    s_App->assembly->BumpVersion();
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(2);
    IM_CHECK(glm::distance(s_App->assembly->FindById(r.pinA)->position,
                           start[1].first + glm::dvec3(10.0, 0.0, 0.0)) < 1e-6);
  };

  // Refused visibly, changing nothing: the plate is fixed, so it cannot
  // ride on a pin; a pin cannot ride on a pin that rides (one level); two
  // faces that are no seat (the bore's axis lies in the front face) say
  // why. Each with Attach disabled and the reason in the window. Esc
  // cancels.
  t = IM_REGISTER_TEST(engine, "assembly", "attach_refusals_show_their_reason");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const AttachRig r = BuildAttachRig(ctx);
    auto start = AttachState();
    size_t undo0 = s_App->assemblyHistory.undo.size();
    const auto refusedWith = [&](const char* needle) {
      IM_CHECK(ui::AttachToolOpen(*s_App));
      IM_CHECK(!AttachOffered(ctx));
      const std::string& w = s_App->attachSession->why;
      ctx->LogInfo("refused: %s", w.c_str());
      IM_CHECK(w.find(needle) != std::string::npos);
      ctx->KeyPress(ImGuiKey_Enter); // a refused Attach is not taken
      ctx->Yield(2);
      IM_CHECK(SameAttachState(AttachState(), start));
      IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0);
    };

    // A fixed rider.
    AttachFromRowMenu(ctx, r.plate);
    ClickWorld(ctx, glm::vec3(45.0f, 20.0f, 30.0f)); // Pin B's top
    IM_CHECK_EQ(s_App->attachSession->parent, r.pinB);
    refusedWith("is fixed for the solver");
    // In the window's terms, not the RPC's.
    IM_CHECK(s_App->attachSession->why.find("untick Fixed (grounded)") !=
             std::string::npos);
    IM_CHECK(s_App->attachSession->why.find("set_occurrence_fixed") ==
             std::string::npos);
    GuiShot(ctx, "attach_refused_fixed");
    ctx->ItemClick("//###ToolWindow/###attach_cancel");
    ctx->Yield(2);
    IM_CHECK(!ui::AttachToolOpen(*s_App));

    std::string why;
    IM_CHECK(
        ui::AttachOccurrence(*s_App, r.pinA, r.plate, nullptr, false, &why));
    ctx->Yield(2);
    start = AttachState();
    undo0 = s_App->assemblyHistory.undo.size();

    // One level: Pin B onto Pin A, which rides on the plate.
    AttachFromRowMenu(ctx, r.pinB);
    ctx->ItemClick(("//###Model/###occ_" + std::to_string(r.pinA)).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->attachSession->parent, r.pinA);
    refusedWith("one level");
    // Picking the rider as its own parent is a miss, still armed.
    ctx->ItemClick("//###ToolWindow/###attach_pick_parent");
    ctx->Yield();
    ctx->ItemClick(("//###Model/###occ_" + std::to_string(r.pinB)).c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->slotPick.miss.find("the part being attached") !=
             std::string::npos);
    IM_CHECK_EQ(s_App->attachSession->parent, (uint64_t)0);
    ctx->KeyPress(ImGuiKey_Escape); // Esc cancels the session
    ctx->Yield(2);
    IM_CHECK(!ui::AttachToolOpen(*s_App));
    IM_CHECK_EQ(s_App->slotPick.featureId, (uint64_t)0);

    // Two faces that are no seat: bore A's wall and the plate's front.
    AttachFromRowMenu(ctx, r.pinB);
    ctx->ItemClick("//###ToolWindow/###attach_mode_faces");
    ctx->Yield();
    ClickWorld(ctx, glm::vec3(20.0f, 24.0f, 6.0f));
    ClickWorld(ctx, glm::vec3(35.0f, 0.0f, 5.0f)); // the front face
    IM_CHECK(s_App->attachSession->face.IsSet());
    IM_CHECK(s_App->attachSession->axis.IsSet());
    refusedWith("the seat does not resolve");
    GuiShot(ctx, "attach_refused_seat");
    // Every pick in, nothing armed: Esc still cancels.
    IM_CHECK_EQ(s_App->slotPick.featureId, (uint64_t)0);
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield(2);
    IM_CHECK(!ui::AttachToolOpen(*s_App));
    IM_CHECK(SameAttachState(AttachState(), start));
  };

  // The Attach command on its defaults
  // (docs/ui/tool-sessions.md#defaults-and-refusals): nothing selected, so
  // it opens asking for the part to attach, Attach disabled and the window
  // saying what to pick; Esc leaves the assembly as it was.
  t = IM_REGISTER_TEST(engine, "defaults", "attach");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    BuildAttachRig(ctx);
    const auto start = AttachState();
    const size_t undo0 = s_App->assemblyHistory.undo.size();
    ToolbarClick(ctx, "###tb_asm_attach");
    ctx->Yield(2);
    IM_CHECK(ui::AttachToolOpen(*s_App));
    IM_CHECK_EQ(s_App->attachSession->rider, (uint64_t)0);
    IM_CHECK_EQ(s_App->slotPick.featureId, ui::kAttachToolSlot);
    IM_CHECK_EQ(s_App->slotPick.slot,
                static_cast<int>(ui::PickSlot::AttachRider));
    IM_CHECK(!s_App->slotPick.prompt.empty());
    IM_CHECK(!AttachOffered(ctx));
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield(2);
    IM_CHECK(!ui::AttachToolOpen(*s_App));
    IM_CHECK(SameAttachState(AttachState(), start));
    IM_CHECK_EQ(s_App->assemblyHistory.undo.size(), undo0);
  };
}
