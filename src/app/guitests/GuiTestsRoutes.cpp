// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "app/guitests/GuiTestsCommon.h"
#include "core/DatumFrame.h"
#include "core/RouteSolve.h"
#include "core/Template.h"
#include "core/features/FrameFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/io/Serialization.h"
#include "render/Camera.h"
#include "ui/AssemblyActions.h"
#include "ui/Commands.h" // RunCommand
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/FeatureEditor.h"    // LastFrameComboRefusal
#include "ui/FeatureTreePanel.h" // LastPublishedFrameRefusal
#include "ui/OpeningActions.h"
#include "ui/OpeningTool.h"
#include "ui/RouteActions.h"
#include "ui/RouteLive.h"
#include "ui/RouteTool.h"
#include "ui/SceneOverlays.h" // VisibleFrameTriads, FrameTriadLabel
#include "ui/SelectionPipeline.h"
#include "ui/SpringActions.h"
#include "ui/ViewportHandle.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <string>
#include <thread>

// Routes in the GUI (docs/assemblies/routing.md#in-the-gui): a run made by
// dragging from one port to another, a clip dropped onto a run, the run
// following a dragged clip live, a via handle, and the panel's edits, each
// undone with Ctrl+Z.

namespace {

// A pump and a radiator, each a 40 mm block with a port on its face, and a
// 30 mm clip block, placed in an assembly. The pump's outlet points +X with
// a 30 mm bore; the radiator, 300 mm along and 120 mm aside, has its inlet
// pointing back at it (-X) with a 20 mm bore. The pump also has a drain
// with no route block and a sensor port of 4 mm; the clip's frame runs
// along X through it with a 20 mm bore.
struct Rig {
  uint64_t pumpOcc = 0, radOcc = 0, clipOcc = 0;
  uint64_t outlet = 0, drain = 0, sensor = 0, inlet = 0, clipFrame = 0;
};

uint64_t AddFrame(Document& d, const std::string& name, glm::dvec3 origin,
                  glm::dvec3 z, double bore) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  if (bore > 0.0)
    f->route = FrameRoute{ExprValue{bore}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
  d.Regenerate();
  return d.GetFeature(d.FeatureCount() - 1)->GetId();
}

// A block `size` on a side; returns its centre.
glm::dvec3 AddBlock(Document& d, double size) {
  d.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), size, size, size));
  d.Regenerate();
  glm::dvec3 lo(0.0), hi(0.0);
  d.GetBodies()[0].shape.GetBoundingBox(lo, hi);
  return 0.5 * (lo + hi);
}

Rig BuildRig(ImGuiTestContext* ctx, glm::dvec3 clipAt) {
  Rig r;
  ctx->SetRef("//##MainMenuBar");
  ctx->MenuClick("File/New");
  ctx->Yield();
  s_App->parts[0].name = "Pump";
  {
    Document& d = *Doc();
    const glm::dvec3 c = AddBlock(d, 40.0);
    r.outlet = AddFrame(d, "outlet", c + glm::dvec3(20, 0, 0), {1, 0, 0}, 30);
    r.drain = AddFrame(d, "drain", c + glm::dvec3(0, -20, 0), {0, -1, 0}, 0);
    r.sensor = AddFrame(d, "sensor", c + glm::dvec3(0, 0, 20), {0, 0, 1}, 4);
  }
  const uint64_t pump = s_App->parts[0].id;
  ui::AddPart(*s_App, "Radiator");
  const glm::dvec3 rc = AddBlock(*Doc(), 40.0);
  r.inlet =
      AddFrame(*Doc(), "inlet", rc - glm::dvec3(20, 0, 0), {-1, 0, 0}, 20);
  const uint64_t rad = s_App->parts[1].id;
  ui::AddPart(*s_App, "Clip");
  const glm::dvec3 cc = AddBlock(*Doc(), 30.0);
  r.clipFrame = AddFrame(*Doc(), "bore", cc, {1, 0, 0}, 20);
  const uint64_t clip = s_App->parts[2].id;

  ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Car"));
  Occurrence p;
  p.name = "Pump";
  p.partId = pump;
  p.fixed = true;
  r.pumpOcc = s_App->assembly->AddOccurrence(p);
  Occurrence q;
  q.name = "Radiator";
  q.partId = rad;
  q.fixed = true;
  q.position = glm::dvec3(300.0, 120.0, 0.0);
  r.radOcc = s_App->assembly->AddOccurrence(q);
  Occurrence c;
  c.name = "Clip";
  c.partId = clip;
  c.position = clipAt - cc; // its frame at `clipAt`
  r.clipOcc = s_App->assembly->AddOccurrence(c);
  ui::SolveActiveAssembly(*s_App);
  ctx->Yield(3);

  // From above, the whole rig in view.
  const glm::vec3 mid(170.0f, 60.0f, 20.0f);
  s_App->camera->StopAnimation();
  s_App->camera->SetTarget(mid);
  s_App->camera->SetUp(glm::vec3(0, 1, 0));
  s_App->camera->SetPosition(mid + glm::vec3(0.0f, 0.0f, 700.0f));
  ctx->Yield(3);
  return r;
}

ui::RoutePort PortOf(uint64_t occ, uint64_t frame) {
  for (const ui::RoutePort& p : ui::ActiveRoutePorts(*s_App))
    if (p.at.occurrenceId == occ && p.at.anchor.frameId == frame)
      return p;
  return {};
}

// Where the glyph of the port {occ, frame} is grabbed: along its arrow,
// which is what is drawn and what the hit test measures once the cursor is
// near. Read off the port, since a port is a dot (or nothing) until then.
std::optional<glm::vec3> PortGrab(uint64_t occ, uint64_t frame) {
  const ui::RoutePort port = PortOf(occ, frame);
  if (port.at.occurrenceId == 0)
    return std::nullopt;
  return glm::vec3(port.origin +
                   port.z * (0.6 * ui::RoutePortArrowLength(*s_App, port)));
}

// How the port is drawn now (docs/assemblies/routing.md#in-the-gui).
ui::PortGlyph GlyphOf(uint64_t occ, uint64_t frame) {
  const ui::RouteSession& s = *s_App->routeSession;
  if (s.glyphs.size() != s.ports.size())
    return ui::PortGlyph::Hidden;
  for (size_t i = 0; i < s.ports.size(); i++)
    if (s.ports[i].at.occurrenceId == occ &&
        s.ports[i].at.anchor.frameId == frame)
      return s.glyphs[i];
  return ui::PortGlyph::Hidden;
}

// Whether the port's arrow is published (drawn as a handle and grabbable).
bool PortShown(uint64_t occ, uint64_t frame) {
  const ui::RoutePort port = PortOf(occ, frame);
  for (const ui::ViewportHandle& h : s_App->viewportHandles)
    if (ui::OwnerOf(h.id) == ui::HandleOwner::Route &&
        h.kind == ui::HandleKind::Linear &&
        glm::length(h.origin - glm::vec3(port.origin)) < 1e-3f)
      return true;
  return false;
}

// How long the port's arrow is on screen, in pixels.
float ArrowPixels(uint64_t occ, uint64_t frame) {
  const ui::RoutePort port = PortOf(occ, frame);
  const ImVec2 a = WorldToWindow(glm::vec3(port.origin));
  const ImVec2 b = WorldToWindow(glm::vec3(
      port.origin + port.z * double(ui::RoutePortArrowLength(*s_App, port))));
  return std::hypot(b.x - a.x, b.y - a.y);
}

// Holds every live solve on its worker until it is opened or the solver
// stops (ui::RouteLiveSolver::SetBeforeSolve): how a test keeps a solve in
// flight across the thing it does.
struct SolveGate {
  std::atomic<int> entered{0};
  std::atomic<bool> open{false};
  std::atomic<int> stopped{0};
  void Reset() {
    entered = 0;
    open = false;
    stopped = 0;
  }
};
SolveGate g_gate;

void GateLiveSolves() {
  g_gate.Reset();
  ui::RouteSession& s = ui::RouteSessionOf(*s_App);
  s.solver = std::make_shared<ui::RouteLiveSolver>();
  s.solver->SetBeforeSolve([](std::stop_token stop) {
    g_gate.entered.fetch_add(1);
    while (!g_gate.open.load() && !stop.stop_requested())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (stop.stop_requested())
      g_gate.stopped.fetch_add(1);
  });
}

// Presses on one port's glyph and lets go on another's, moving in steps as
// a hand does.
bool DragPortToPort(ImGuiTestContext* ctx, uint64_t occA, uint64_t frameA,
                    uint64_t occB, uint64_t frameB) {
  const auto a = PortGrab(occA, frameA), b = PortGrab(occB, frameB);
  if (!a || !b)
    return false;
  ctx->MouseMoveToPos(WorldToWindow(*a));
  ctx->Yield(2);
  ctx->MouseDown(ImGuiMouseButton_Left);
  ctx->Yield();
  for (int i = 1; i <= 6; i++) {
    ctx->MouseMoveToPos(WorldToWindow(glm::mix(*a, *b, i / 6.0f)));
    ctx->Yield();
  }
  const bool dragging = ui::RouteDragActive(*s_App);
  ctx->MouseUp(ImGuiMouseButton_Left);
  ctx->Yield(3);
  return dragging;
}

uint64_t UndoDepth() { return s_App->assemblyHistory.undo.size(); }

void Undo(ImGuiTestContext* ctx) {
  ctx->KeyPress(ImGuiMod_Ctrl | ImGuiKey_Z);
  ctx->Yield(3);
}

// A hose from the pump's outlet to the radiator's inlet, through `extra`
// (a clip or a via) when given.
uint64_t AddHose(const Rig& r, std::vector<RouteNode> extra = {}) {
  Route h;
  h.kind = RouteKind::Hose;
  h.type = "silicone_hose_9_5mm";
  h.slackPct = 5.0;
  RouteNode a;
  a.id = 1;
  a.at.occurrenceId = r.pumpOcc;
  a.at.anchor.frameId = r.outlet;
  h.nodes.push_back(a);
  uint64_t next = 2;
  for (RouteNode n : extra) {
    n.id = next++;
    h.nodes.push_back(n);
  }
  RouteNode b;
  b.id = next;
  b.at.occurrenceId = r.radOcc;
  b.at.anchor.frameId = r.inlet;
  h.nodes.push_back(b);
  std::string why;
  return ui::AddRoute(*s_App, h, &why);
}

const ui::ViewportHandle* GizmoArrow(int axis) {
  for (const ui::ViewportHandle& h : s_App->viewportHandles)
    if (h.id == ui::HandleId(ui::HandleOwner::Gizmo, ui::GizmoSub(axis, false)))
      return &h;
  return nullptr;
}

double DistanceToLine(const std::vector<glm::dvec3>& line, glm::dvec3 p) {
  double best = 1e300;
  for (size_t i = 1; i < line.size(); i++) {
    const glm::dvec3 a = line[i - 1], ab = line[i] - a;
    const double t = std::clamp(
        glm::dot(p - a, ab) / std::max(glm::dot(ab, ab), 1e-12), 0.0, 1.0);
    best = std::min(best, glm::length(a + ab * t - p));
  }
  return best;
}

// A run 600 mm along X between two ports, a plate whose top is 20 mm under
// it, and a clip part: a 10 mm wide block round a 12 mm bore along X, its
// seat 20 mm under the bore. The hose may go 250 mm unsupported, so its
// clip_spacing fails until it is clipped.
struct ClipRig {
  uint64_t route = 0, clipPart = 0, plateOcc = 0;
};

ClipRig BuildClipRig(ImGuiTestContext* ctx) {
  ClipRig r;
  ctx->SetRef("//##MainMenuBar");
  ctx->MenuClick("File/New");
  ctx->Yield();
  s_App->parts[0].name = "Fitting";
  const uint64_t outlet = AddFrame(*Doc(), "outlet", {0, 0, 0}, {1, 0, 0}, 12);
  const uint64_t fitting = s_App->parts[0].id;
  ui::AddPart(*s_App, "Block");
  const uint64_t inlet = AddFrame(*Doc(), "inlet", {0, 0, 0}, {-1, 0, 0}, 12);
  const uint64_t block = s_App->parts.back().id;
  ui::AddPart(*s_App, "Plate");
  Doc()->AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::dvec3(-50, -30, -50), 700.0, 10.0, 100.0));
  Doc()->Regenerate();
  const uint64_t plate = s_App->parts.back().id;
  ui::AddPart(*s_App, "P-clip");
  AddFrame(*Doc(), "bore", {0, 0, 0}, {1, 0, 0}, 12);
  AddFrame(*Doc(), "seat", {0, -20, 0}, {0, -1, 0}, 0);
  Doc()->AddFeature(std::make_unique<BoxFeature>(
      "Clip", glm::dvec3(-5, -20, -8), 10.0, 28.0, 16.0));
  Doc()->Regenerate();
  r.clipPart = s_App->parts.back().id;

  ui::SetActivePart(*s_App, ui::AddAssembly(*s_App, "Rig"));
  const auto place = [](const char* name, uint64_t part, glm::dvec3 at) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = true;
    o.position = at;
    return s_App->assembly->AddOccurrence(o);
  };
  const uint64_t a = place("Fitting", fitting, {0, 0, 0});
  const uint64_t b = place("Block", block, {600, 0, 0});
  r.plateOcc = place("Plate", plate, {0, 0, 0});
  ui::SolveActiveAssembly(*s_App);
  Route h;
  h.name = "Hose";
  h.kind = RouteKind::Hose;
  h.section.odMm = 10.0;
  h.section.wallMm = 2.0;
  h.section.minBendRadiusMm = 40.0;
  h.maxUnsupportedMm = 250.0;
  RouteNode n1;
  n1.id = 1;
  n1.at.occurrenceId = a;
  n1.at.anchor.frameId = outlet;
  RouteNode n2;
  n2.id = 2;
  n2.at.occurrenceId = b;
  n2.at.anchor.frameId = inlet;
  h.nodes = {n1, n2};
  std::string why;
  r.route = ui::AddRoute(*s_App, h, &why);
  ctx->Yield(3);
  // From above the plate's edge, the whole run in view.
  const glm::vec3 mid(300.0f, -10.0f, 0.0f);
  s_App->camera->StopAnimation();
  s_App->camera->SetTarget(mid);
  s_App->camera->SetUp(glm::vec3(0, 1, 0));
  s_App->camera->SetPosition(mid + glm::vec3(0.0f, 0.0f, 900.0f));
  ctx->Yield(3);
  return r;
}

// A barb drawn as a feature template (docs/modeling/templates.md
// #published-frames): an "Engine" part, a 40 x 20 x 10 block on the Top
// plane, carries one instance "Barb" -- a boss D 8, L 12 on the block's top
// and a Frame `seat` on its end, Z up, with a 20 mm route bore -- and a
// "Radiator" part, a 40 mm block with an inlet pointing -X (20 mm bore),
// stands 200 mm along X and 100 up, so a hose from it turns down onto the
// seat in one bend. Seen from the side (-Y), so both ports' arrows lie
// across the screen.
struct BarbRig {
  uint64_t engineOcc = 0, radOcc = 0;
  uint64_t instance = 0, seat = 0, inlet = 0;
  size_t engineSlot = 0, asmSlot = 0;
};

nlohmann::json BarbPlane() {
  return {{"origin", {0.0, 0.0, 0.0}},
          {"normal", {0.0, 0.0, 1.0}},
          {"uAxis", {1.0, 0.0, 0.0}}};
}

uint64_t AddJson(Document& d, const nlohmann::json& j) {
  d.AddFeature(DocumentIO::FeatureFromJson(j));
  return d.GetFeature(d.FeatureCount() - 1)->GetId();
}

// A 40 x 20 block, 10 high, on Top: the extrude's id.
uint64_t BarbBlock(Document& d) {
  const auto line = [](double ax, double ay, double bx, double by) {
    return nlohmann::json{{"type", "line"}, {"a", {ax, ay}}, {"b", {bx, by}}};
  };
  const uint64_t sk =
      AddJson(d, {{"type", "Sketch"},
                  {"name", "Block"},
                  {"plane", BarbPlane()},
                  {"entities",
                   {line(-20, -10, 20, -10), line(20, -10, 20, 10),
                    line(20, 10, -20, 10), line(-20, 10, -20, -10)}}});
  return AddJson(d, {{"type", "Extrude"},
                     {"name", "Block"},
                     {"sketch_id", sk},
                     {"distance", 10.0},
                     {"mode", "new_body"}});
}

std::string TopOf(uint64_t extrude) {
  return std::to_string(extrude) + "/cap1";
}

tmpl::Template BarbTemplate() {
  Document src;
  (void)src.SetParameter("D", "8");
  (void)src.SetParameter("L", "12");
  const uint64_t block = BarbBlock(src);
  const uint64_t sk = AddJson(
      src, {{"type", "Sketch"},
            {"name", "Barb"},
            {"plane", BarbPlane()},
            {"face_ref", {{"feature_id", block}, {"element", TopOf(block)}}},
            {"entities",
             {{{"type", "circle"},
               {"center", {0.0, 0.0}},
               {"radius", 1.0},
               {"r_expr", "D / 2"}}}}});
  const uint64_t boss = AddJson(src, {{"type", "Extrude"},
                                      {"name", "Barb"},
                                      {"sketch_id", sk},
                                      {"distance", 1.0},
                                      {"distance_expr", "L"},
                                      {"mode", "add"}});
  const uint64_t seat = AddJson(
      src, {{"type", "Frame"},
            {"name", "seat"},
            {"kind", "from_element"},
            {"elements", {{{"feature_id", block}, {"element", TopOf(boss)}}}},
            {"route", {{"bore_mm", 20.0}}}});
  src.Regenerate();
  tmpl::SaveSpec spec;
  spec.name = "barb";
  spec.featureIds = {sk, boss, seat};
  return tmpl::FromFeatures(src, spec);
}

// From the side (-Y), the engine and the radiator's inlet in view.
void BarbSideView(ImGuiTestContext* ctx) {
  const glm::vec3 mid(100.0f, 0.0f, 50.0f);
  s_App->camera->StopAnimation();
  s_App->camera->SetTarget(mid);
  s_App->camera->SetUp(glm::vec3(0, 0, 1));
  s_App->camera->SetPosition(mid + glm::vec3(0.0f, -450.0f, 0.0f));
  ctx->Yield(3);
}

BarbRig BuildBarbRig(ImGuiTestContext* ctx) {
  BarbRig r;
  ctx->SetRef("//##MainMenuBar");
  ctx->MenuClick("File/New");
  ctx->Yield();
  s_App->parts[0].name = "Engine";
  {
    Document& d = *Doc();
    const uint64_t block = BarbBlock(d);
    const tmpl::Template t = BarbTemplate();
    const nlohmann::json on = {{"feature_id", block},
                               {"element", TopOf(block)}};
    auto tf = std::make_unique<TemplateFeature>("Barb");
    tf->templateName = t.name;
    tf->definition = t;
    tf->values = tmpl::ValuesFromRequest(t, {{"D", 8.0}, {"L", 12.0}}, &on);
    tf->AssignIds([&] { return d.AllocateId(); });
    d.AddFeature(std::move(tf));
    d.Regenerate();
    r.instance = d.GetFeature(d.FeatureCount() - 1)->GetId();
    std::string listing;
    const Feature* seat = datumframe::Find(
        d, {{"instance", r.instance}, {"name", "seat"}}, listing, true);
    r.seat = seat != nullptr ? seat->GetId() : 0;
  }
  const uint64_t engine = s_App->parts[0].id;
  ui::AddPart(*s_App, "Radiator");
  const glm::dvec3 rc = AddBlock(*Doc(), 40.0);
  r.inlet =
      AddFrame(*Doc(), "inlet", rc - glm::dvec3(20, 0, 0), {-1, 0, 0}, 20);
  const uint64_t rad = s_App->parts[1].id;
  r.asmSlot = static_cast<size_t>(ui::AddAssembly(*s_App, "Car"));
  ui::SetActivePart(*s_App, static_cast<int>(r.asmSlot));
  Occurrence e;
  e.name = "Engine";
  e.partId = engine;
  e.fixed = true;
  r.engineOcc = s_App->assembly->AddOccurrence(e);
  Occurrence q;
  q.name = "Radiator";
  q.partId = rad;
  q.position = glm::dvec3(200.0, -20.0, 80.0); // the inlet at (200, 0, 100)
  r.radOcc = s_App->assembly->AddOccurrence(q);
  ui::SolveActiveAssembly(*s_App);
  ctx->Yield(3);
  BarbSideView(ctx);
  return r;
}

// A clip drawn as a feature template (docs/modeling/templates.md
// #published-frames): a "T-clip" part whose foot, 10 x 16 and 4 high on
// Top, carries one instance "Clip" -- a post 24 up from the foot's top,
// its Frame `seat` on the foot's underside, Z out of it, and `bore` 20
// above, square to it, with a 12 mm route bore. The ids are the Frames
// the instance publishes. The active tab is left on the new part.
struct TemplateClip {
  uint64_t part = 0, instance = 0, bore = 0, seat = 0;
  size_t slot = 0;
};

uint64_t ClipFoot(Document& d) {
  const auto line = [](double ax, double ay, double bx, double by) {
    return nlohmann::json{{"type", "line"}, {"a", {ax, ay}}, {"b", {bx, by}}};
  };
  const uint64_t sk = AddJson(d, {{"type", "Sketch"},
                                  {"name", "Foot"},
                                  {"plane", BarbPlane()},
                                  {"entities",
                                   {line(-5, -8, 5, -8), line(5, -8, 5, 8),
                                    line(5, 8, -5, 8), line(-5, 8, -5, -8)}}});
  return AddJson(d, {{"type", "Extrude"},
                     {"name", "Foot"},
                     {"sketch_id", sk},
                     {"distance", 4.0},
                     {"mode", "new_body"}});
}

tmpl::Template ClipTemplate() {
  Document src;
  (void)src.SetParameter("H", "24");
  const uint64_t foot = ClipFoot(src);
  const auto line = [](double ax, double ay, double bx, double by) {
    return nlohmann::json{{"type", "line"}, {"a", {ax, ay}}, {"b", {bx, by}}};
  };
  const uint64_t sk = AddJson(
      src, {{"type", "Sketch"},
            {"name", "Post"},
            {"plane", BarbPlane()},
            {"face_ref", {{"feature_id", foot}, {"element", TopOf(foot)}}},
            {"entities",
             {line(-5, -8, 5, -8), line(5, -8, 5, 8), line(5, 8, -5, 8),
              line(-5, 8, -5, -8)}}});
  const uint64_t post = AddJson(src, {{"type", "Extrude"},
                                      {"name", "Post"},
                                      {"sketch_id", sk},
                                      {"distance", 1.0},
                                      {"distance_expr", "H"},
                                      {"mode", "add"}});
  const uint64_t seat =
      AddJson(src, {{"type", "Frame"},
                    {"name", "seat"},
                    {"kind", "from_element"},
                    {"elements",
                     {{{"feature_id", foot},
                       {"element", std::to_string(foot) + "/cap0"}}}}});
  const uint64_t bore = AddJson(src, {{"type", "Frame"},
                                      {"name", "bore"},
                                      {"kind", "offset"},
                                      {"parent_id", seat},
                                      {"offset", {0.0, 0.0, -20.0}},
                                      {"rotation_deg", {0.0, 90.0, 0.0}},
                                      {"route", {{"bore_mm", 12.0}}}});
  src.Regenerate();
  tmpl::SaveSpec spec;
  spec.name = "clip";
  spec.featureIds = {sk, post, seat, bore};
  return tmpl::FromFeatures(src, spec);
}

TemplateClip AddTemplateClip() {
  TemplateClip c;
  c.slot = static_cast<size_t>(ui::AddPart(*s_App, "T-clip"));
  Document& d = *Doc();
  const uint64_t foot = ClipFoot(d);
  const tmpl::Template t = ClipTemplate();
  const nlohmann::json on = {{"feature_id", foot}, {"element", TopOf(foot)}};
  auto tf = std::make_unique<TemplateFeature>("Clip");
  tf->templateName = t.name;
  tf->definition = t;
  tf->values = tmpl::ValuesFromRequest(
      t,
      {{"H", 24.0},
       {"ref",
        {{"feature_id", foot}, {"element", std::to_string(foot) + "/cap0"}}}},
      &on);
  tf->AssignIds([&] { return d.AllocateId(); });
  d.AddFeature(std::move(tf));
  d.Regenerate();
  c.part = s_App->parts[c.slot].id;
  c.instance = d.GetFeature(d.FeatureCount() - 1)->GetId();
  std::string listing;
  for (const char* name : {"bore", "seat"}) {
    const Feature* f = datumframe::Find(
        d, {{"instance", c.instance}, {"name", name}}, listing, true);
    (std::string(name) == "bore" ? c.bore : c.seat) =
        f != nullptr ? f->GetId() : 0;
  }
  return c;
}

// Picks the item of the open combo `combo` whose label starts with
// `label`: a published Frame's "Barb / seat" holds the path separator, which
// ComboClick's wildcard lookup does not unescape.
bool ComboPick(ImGuiTestContext* ctx, const char* combo,
               const std::string& label) {
  ctx->ItemClick(combo);
  ImGuiTestItemList items;
  ctx->GatherItems(&items, "//$FOCUSED");
  for (const ImGuiTestItemInfo& it : items)
    if (label.compare(0, std::min(label.size(), sizeof(it.DebugLabel) - 1),
                      it.DebugLabel) == 0 &&
        std::strlen(it.DebugLabel) ==
            std::min(label.size(), sizeof(it.DebugLabel) - 1)) {
      ctx->ItemClick(it.ID);
      return true;
    }
  return false;
}

int ChosenSites() {
  int n = 0;
  for (const auto& site : s_App->routeSession->clipSites.sites)
    n += site.chosen ? 1 : 0;
  return n;
}

} // namespace

void RegisterRouteGuiTests(ImGuiTestEngine* engine) {
  ImGuiTest* t = nullptr;

  // The gesture the plan promised: press on a port, let go on another, and
  // a hose runs between them, sized from the bore -- one undo step.
  t = IM_REGISTER_TEST(engine, "routes", "drag_port_to_port_makes_a_hose");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    IM_CHECK(ui::RouteToolOpen(*s_App));
    // A port with a bore is a dot wherever the cursor is; one without shows
    // only near it, as its arrow.
    IM_CHECK(GlyphOf(r.pumpOcc, r.outlet) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.pumpOcc, r.drain) == ui::PortGlyph::Hidden);
    IM_CHECK(!PortShown(r.pumpOcc, r.drain));
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.pumpOcc, r.drain)));
    ctx->Yield(2);
    IM_CHECK(GlyphOf(r.pumpOcc, r.drain) == ui::PortGlyph::Arrow);
    IM_CHECK(PortShown(r.pumpOcc, r.drain));
    const size_t undo0 = UndoDepth();
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.outlet, r.radOcc, r.inlet));
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    const Route& h = s_App->assembly->GetRoutes()[0];
    IM_CHECK(h.kind == RouteKind::Hose);
    IM_CHECK(h.error.empty());
    IM_CHECK(h.solved != nullptr);
    IM_CHECK_EQ(h.nodes.size(), size_t{2});
    IM_CHECK_EQ(h.nodes[0].at.anchor.frameId, r.outlet);
    IM_CHECK_EQ(h.nodes[1].at.anchor.frameId, r.inlet);
    IM_CHECK(h.slackPct && std::abs(*h.slackPct - 5.0) < 1e-9);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    IM_CHECK(!ui::RouteDragActive(*s_App));
    GuiShot(ctx, "routes_port_to_port");
    // Ctrl+Z takes the run and its part back.
    ui::CloseRouteTool(*s_App);
    ctx->Yield();
    Undo(ctx);
    IM_CHECK(s_App->assembly->GetRoutes().empty());

    // A drag released on a part passes a via point there and goes on: the
    // run lands on the next port.
    ui::OpenRouteTool(*s_App);
    ctx->Yield(2);
    const auto a = PortGrab(r.pumpOcc, r.outlet);
    const auto b = PortGrab(r.radOcc, r.inlet);
    IM_CHECK_SILENT(a && b);
    // The clip block's top, clear of its own port's glyph.
    const glm::vec3 onClip(140.0f, 288.0f, 35.0f);
    ctx->MouseMoveToPos(WorldToWindow(*a));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    ctx->MouseMoveToPos(WorldToWindow(onClip));
    ctx->Yield(2);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(2);
    IM_CHECK(ui::RouteDragActive(*s_App)); // it goes on from the via
    IM_CHECK_EQ(s_App->routeSession->drag.vias.size(), size_t{1});
    ctx->MouseMoveToPos(WorldToWindow(glm::mix(onClip, *b, 0.6f)));
    ctx->Yield(2);
    GuiShot(ctx, "routes_drag_from_a_via");
    ctx->MouseMoveToPos(WorldToWindow(*b));
    ctx->Yield(2);
    ctx->MouseClick(ImGuiMouseButton_Left);
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    ctx->LogInfo("Route window: %s", s_App->routeSession->message.c_str());
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    const Route& v = s_App->assembly->GetRoutes()[0];
    IM_CHECK_EQ(v.nodes.size(), size_t{3});
    IM_CHECK(v.nodes[1].kind == RouteNodeKind::Via);
    IM_CHECK_EQ(v.nodes[1].at.occurrenceId, r.clipOcc);
  };

  // The Route tool's Spring kind (docs/assemblies/README.md
  // #springs-in-the-gui): a drag from a Frame to another makes a spring
  // free at the length it spans, its sizes derived from that length; one
  // released on a part ends at a point there. Each is one undo step.
  t = IM_REGISTER_TEST(engine, "assembly", "spring_from_ports");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    IM_CHECK(ui::RouteToolOpen(*s_App));
    ctx->ItemClick("//Route###ToolWindow/###route_kind_spring");
    ctx->Yield();
    IM_CHECK(s_App->routeSession->spring);
    const size_t undo0 = UndoDepth();
    const glm::dvec3 from = PortOf(r.pumpOcc, r.drain).origin;
    const glm::dvec3 to = PortOf(r.radOcc, r.inlet).origin;
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.drain, r.radOcc, r.inlet));
    ctx->Yield(2);
    ctx->LogInfo("Route window: %s", s_App->routeSession->message.c_str());
    IM_CHECK_EQ(s_App->assembly->GetSprings().size(), size_t{1});
    IM_CHECK(s_App->assembly->GetRoutes().empty());
    {
      const Spring& sp = s_App->assembly->GetSprings()[0];
      IM_CHECK(sp.kind == SpringKind::Spring);
      IM_CHECK(sp.error.empty());
      IM_CHECK_EQ(sp.a.at.anchor.frameId, r.drain);
      IM_CHECK_EQ(sp.b.at.anchor.frameId, r.inlet);
      // Free where it stands: no force until something moves.
      const double span = glm::length(to - from);
      IM_CHECK(std::abs(sp.freeLengthMm - span) < 1e-6);
      IM_CHECK(std::abs(sp.lengthMm - span) < 1e-6);
      IM_CHECK(std::abs(sp.coilDMm - span / 4.0) < 1e-6);
      IM_CHECK(sp.rateNPerMm && *sp.rateNPerMm > 0.0);
      IM_CHECK(s_App->assembly->FindById(sp.occurrenceId) != nullptr);
      IM_CHECK(ui::IsSpringPart(*s_App, sp.partId));
    }
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "spring_from_ports");

    // Released on the clip block: its end b a point on the clip.
    const auto a = PortGrab(r.radOcc, r.inlet);
    IM_CHECK_SILENT(a.has_value());
    const glm::vec3 onClip(140.0f, 288.0f, 35.0f);
    ctx->MouseMoveToPos(WorldToWindow(*a));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 6; i++) {
      ctx->MouseMoveToPos(WorldToWindow(glm::mix(*a, onClip, i / 6.0f)));
      ctx->Yield();
    }
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    ctx->LogInfo("Route window: %s", s_App->routeSession->message.c_str());
    IM_CHECK_EQ(s_App->assembly->GetSprings().size(), size_t{2});
    {
      const Spring& sp = s_App->assembly->GetSprings()[1];
      IM_CHECK_EQ(sp.b.at.occurrenceId, r.clipOcc);
      IM_CHECK(sp.b.pointMm.has_value());
    }
    IM_CHECK(!ui::RouteDragActive(*s_App));

    // Ctrl+Z takes the second back, spring and part.
    ui::CloseRouteTool(*s_App);
    ctx->Yield();
    Undo(ctx);
    IM_CHECK_EQ(s_App->assembly->GetSprings().size(), size_t{1});
  };

  // The defaults gate for the Route command (docs/ui/tool-sessions.md
  // #defaults-and-refusals): the type comes from the bore it starts from --
  // the closest hose that passes it -- and a port that gives no size refuses
  // visibly, changing nothing.
  t = IM_REGISTER_TEST(engine, "defaults", "route");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    // From the 30 mm outlet: the largest hose whose OD passes 30 mm.
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.outlet, r.radOcc, r.inlet));
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    IM_CHECK_EQ(s_App->assembly->GetRoutes()[0].type,
                std::string("silicone_hose_19mm"));
    // From the 20 mm inlet the 19 mm hose (27 mm outside) does not pass:
    // the 9.5 mm one does.
    std::string why;
    const auto t20 = ui::RouteTypeForBore(
        s_App->projectRouteTypes, RouteKind::Hose, 20.0,
        s_App->routeSession->lastType[RouteKind::Hose], &why);
    IM_CHECK(t20 && *t20 == "silicone_hose_9_5mm");
    // A drag from the 4 mm sensor: no hose passes it.
    const size_t undo0 = UndoDepth();
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.sensor, r.radOcc, r.inlet));
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    IM_CHECK(s_App->routeSession->refused);
    IM_CHECK(s_App->routeSession->message.find("no hose type fits a 4.0 mm") !=
             std::string::npos);
    IM_CHECK_EQ(UndoDepth(), undo0);
    // From a frame with no bore to another with none: nothing to size it by.
    ui::AddPart(*s_App, "Bare");
    (void)AddBlock(*Doc(), 10.0);
    const uint64_t bareFrame =
        AddFrame(*Doc(), "flange", glm::dvec3(5, 5, 10), {0, 0, 1}, 0);
    const uint64_t barePart = s_App->parts.back().id;
    ui::SetActivePart(*s_App, 3); // the assembly
    ctx->Yield(2);
    Occurrence o;
    o.name = "Bare";
    o.partId = barePart;
    o.fixed = true;
    o.position = glm::dvec3(150.0, -150.0, 0.0);
    const uint64_t bareOcc = s_App->assembly->AddOccurrence(o);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.drain, bareOcc, bareFrame));
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    IM_CHECK(s_App->routeSession->refused);
    IM_CHECK(s_App->routeSession->message.find("has no route bore") !=
             std::string::npos);
    // The refusal is in the Route window, where the gesture was made.
    IM_CHECK(ctx->ItemExists("//Route###ToolWindow/###route_done"));
  };

  // A clip let go on a hose joins it where it falls, and the one undo step
  // takes both the move and the clip back.
  t = IM_REGISTER_TEST(engine, "routes",
                       "dropping_a_clip_on_a_hose_inserts_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_SILENT(h != nullptr && h->solved != nullptr);
    // Where the hose passes half way, and the clip 80 mm off it along +Y.
    const auto& sm = h->solved->samples;
    const glm::dvec3 on = sm[sm.size() / 2];
    Occurrence* clip = s_App->assembly->FindById(r.clipOcc);
    const ui::RoutePort port0 = PortOf(r.clipOcc, r.clipFrame);
    clip->position += on + glm::dvec3(0, 80, 0) - port0.origin;
    s_App->assembly->BumpVersion();
    ui::SolveActiveAssembly(*s_App);
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    const glm::dvec3 before = clip->position;
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    const size_t undo0 = UndoDepth();
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 8; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab - glm::vec3(0.0f, 80.0f * i / 8.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_EQ(h->nodes.size(), size_t{3});
    IM_CHECK(h->nodes[1].kind == RouteNodeKind::Stop);
    IM_CHECK_EQ(h->nodes[1].at.occurrenceId, r.clipOcc);
    IM_CHECK(h->error.empty());
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "routes_clip_dropped");
    Undo(ctx);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_EQ(h->nodes.size(), size_t{2});
    IM_CHECK(glm::length(s_App->assembly->FindById(r.clipOcc)->position -
                         before) < 1e-6);
  };

  // While a clip is dragged the hose follows it as a line, solved off the
  // frame; nothing is swept until the drag is let go.
  t = IM_REGISTER_TEST(engine, "routes", "dragging_a_clip_reroutes_live");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {160.0, 60.0, 20.0});
    RouteNode clipStop;
    clipStop.kind = RouteNodeKind::Stop;
    clipStop.at.occurrenceId = r.clipOcc;
    clipStop.at.anchor.frameId = r.clipFrame;
    const uint64_t hose = AddHose(r, {clipStop});
    IM_CHECK_NE(hose, uint64_t{0});
    const Route* h = s_App->assembly->FindRouteById(hose);
    // the live part: the route writes the document itself
    const Document* part = ui::PartDocById(*s_App, h->partId);
    IM_CHECK_SILENT(part != nullptr);
    const uint64_t partVersion = part->Version();
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 6; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 40.0f * i / 6.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    // The live line passes through the clip where it is now.
    const auto clipNow = [&] { return PortOf(r.clipOcc, r.clipFrame).origin; };
    IM_CHECK(WaitFor(ctx, "the live re-route", [&] {
      const auto it = s_App->routeSession->live.find(hose);
      return it != s_App->routeSession->live.end() &&
             s_App->routeSession->solver->InFlight(hose) == 0 &&
             !it->second.lines.empty() &&
             DistanceToLine(it->second.lines[0], clipNow()) < 0.5;
    }));
    GuiShot(ctx, "routes_live_reroute");
    // ...and the part is as it was: a drag does not sweep.
    // the live part, as above
    IM_CHECK_EQ(ui::PartDocById(*s_App, h->partId)->Version(), partVersion);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK(h->error.empty());
    // the live part, rewritten at release
    IM_CHECK(ui::PartDocById(*s_App, h->partId)->Version() != partVersion);
    IM_CHECK(DistanceToLine(h->solved->samples, clipNow()) < 0.5);
    IM_CHECK(s_App->routeSession->live.empty());

    // A run being drawn out of a port does not follow to another tab
    // either: the command stays on, the drag is the other document's.
    ui::OpenRouteTool(*s_App);
    ctx->Yield(2);
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.pumpOcc, r.outlet)));
    ctx->Yield(2);
    ctx->MouseClick(ImGuiMouseButton_Left); // it follows the cursor
    ctx->Yield(2);
    IM_CHECK(ui::RouteDragActive(*s_App));
    ui::SetActivePart(*s_App, 0);
    IM_CHECK(!ui::RouteDragActive(*s_App));
    IM_CHECK(ui::RouteToolOpen(*s_App));
  };

  // A via handle drags the via; the route is set once, on release.
  // The Opening tool (docs/assemblies/routing.md#openings-in-the-gui): a
  // panel and the hose through it chosen in the tool, the outline drawn
  // before Add; then the clip the hose runs through dragged up, and the
  // opening drawn where the live run crosses the panel, the cut written
  // only on release.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "an_opening_follows_a_dragged_route");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {160.0, 60.0, 20.0});
    RouteNode clipStop;
    clipStop.kind = RouteNodeKind::Stop;
    clipStop.at.occurrenceId = r.clipOcc;
    clipStop.at.anchor.frameId = r.clipFrame;
    const uint64_t hose = AddHose(r, {clipStop});
    IM_CHECK_NE(hose, uint64_t{0});
    // A 3 mm panel across the run at x = 100.
    const size_t asmIndex = static_cast<size_t>(s_App->activePart);
    ui::AddPart(*s_App, "Panel");
    Doc()->AddFeature(std::make_unique<BoxFeature>("Sheet", glm::dvec3(0.0),
                                                   3.0, 300.0, 250.0));
    Doc()->Regenerate();
    const uint64_t panelPart = s_App->parts.back().id;
    ui::SetActivePart(*s_App, asmIndex);
    Occurrence po;
    po.name = "Panel";
    po.partId = panelPart;
    po.fixed = true;
    po.position = {100.0, -60.0, -80.0};
    const uint64_t panelOcc = s_App->assembly->AddOccurrence(po);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);

    ToolbarClick(ctx, "###tb_opening");
    ctx->Yield(2);
    IM_CHECK(ui::OpeningToolOpen(*s_App));
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick(
        ("###open_panel/###open_panel_" + std::to_string(panelOcc)).c_str());
    ctx->ComboClick(
        ("###open_add_through/###open_through_r" + std::to_string(hose))
            .c_str());
    ctx->SetRef("//##MainMenuBar");
    IM_CHECK(WaitFor(ctx, "the outline before Add", [&] {
      return !s_App->openingSession->candidate.loops.empty();
    }));
    IM_CHECK(s_App->openingSession->candidate.error.empty());
    // a tenth of the hose's diameter, derived: none was typed
    IM_CHECK(s_App->openingSession->clearanceMm > 0.0);
    GuiShot(ctx, "opening_tool_preview");
    ctx->ItemClick("//###ToolWindow/###open_add");
    // solved off the frame
    // (docs/assemblies/routing.md#route-edits-off-the-frame)
    IM_CHECK(WaitFor(ctx, "the opening added", [] {
      return s_App->assembly->GetOpenings().size() == 1;
    }));
    IM_CHECK_STR_EQ(s_App->openingSession->why.c_str(), "");
    const uint64_t id = s_App->assembly->GetOpenings().front().id;
    {
      const Opening& o = *s_App->assembly->FindOpeningById(id);
      IM_CHECK(o.error.empty());
    }
    ui::CloseOpeningTool(*s_App);
    ctx->Yield(2);
    const Document* panel = ui::PartDocById(*s_App, panelPart);
    IM_CHECK_SILENT(panel != nullptr);
    const uint64_t panelVersion = panel->Version();
    // Where a run's centreline crosses the plane x = const.
    const auto YAtX = [](const std::vector<std::vector<glm::dvec3>>& lines,
                         double x) -> std::optional<double> {
      for (const auto& line : lines)
        for (size_t i = 1; i < line.size(); i++) {
          const glm::dvec3 a = line[i - 1], b = line[i];
          if ((a.x - x) * (b.x - x) <= 0.0 && a.x != b.x)
            return a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x);
        }
      return std::nullopt;
    };
    // The middle of a loop's span in Y.
    const auto centreY = [](const std::vector<glm::dvec3>& loop) {
      double lo = 1e300, hi = -1e300;
      for (const glm::dvec3& p : loop) {
        lo = std::min(lo, p.y);
        hi = std::max(hi, p.y);
      }
      return 0.5 * (lo + hi);
    };
    double y0 = 0.0;
    {
      std::vector<std::vector<glm::dvec3>> loops;
      IM_CHECK(ui::PreviewOpening(*s_App, *s_App->assembly->FindOpeningById(id),
                                  {}, loops)
                   .empty());
      IM_CHECK_EQ(loops.size(), size_t{1});
      y0 = centreY(loops.front());
    }

    // The clip dragged 40 up: the run, and the opening with it.
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 6; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 40.0f * i / 6.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    double yLive = 0.0;
    const bool crossed =
        WaitFor(ctx, "the opening where the live run crosses", [&] {
          const auto it = s_App->routeSession->live.find(hose);
          if (it == s_App->routeSession->live.end() ||
              s_App->routeSession->solver->InFlight(hose) != 0 ||
              it->second.lines.empty() || !s_App->openingSession)
            return false;
          const auto m = s_App->openingSession->moving.find(id);
          if (m == s_App->openingSession->moving.end() ||
              m->second.loops.empty())
            return false;
          // the loop round where the live run crosses the panel, half
          // way through its 3 mm (a slanted run leaves the hull of its
          // entry and exit sections)
          const auto& loop = m->second.loops.front();
          const std::optional<double> runY =
              YAtX(it->second.lines, loop.front().x + 1.5);
          yLive = centreY(loop);
          return runY && std::abs(yLive - *runY) < 0.5 && yLive > y0 + 1.0;
        });
    IM_CHECK(crossed);
    GuiShot(ctx, "opening_follows_live_run");
    // the panel as it was: a drag writes no cut
    IM_CHECK_EQ(ui::PartDocById(*s_App, panelPart)->Version(), panelVersion);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK(ui::PartDocById(*s_App, panelPart)->Version() != panelVersion);
    {
      const Opening& o = *s_App->assembly->FindOpeningById(id);
      IM_CHECK(o.error.empty());
      std::vector<std::vector<glm::dvec3>> loops;
      IM_CHECK(ui::PreviewOpening(*s_App, o, {}, loops).empty());
      IM_CHECK_EQ(loops.size(), size_t{1});
      IM_CHECK(std::abs(centreY(loops.front()) - yLive) < 2.0);
    }
    IM_CHECK(s_App->openingSession->moving.empty());
    // the panel lists it under its row
    ctx->Yield(2);
    IM_CHECK(ctx->ItemExists(
        ("//###Model/###occ_opening_" + std::to_string(id)).c_str()));
  };

  t = IM_REGISTER_TEST(engine, "routes", "a_via_handle_moves_the_via");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    RouteNode via;
    via.kind = RouteNodeKind::Via;
    via.at.occurrenceId = r.pumpOcc;
    via.pointMm = glm::dvec3(150.0, -60.0, 20.0);
    const uint64_t hose = AddHose(r, {via});
    IM_CHECK_NE(hose, uint64_t{0});
    s_App->routeSession = nullptr;
    ui::RouteSessionOf(*s_App).selectedRoute = hose; // the panel's pick
    ctx->Yield(3);
    const ui::ViewportHandle* vh = nullptr;
    for (const ui::ViewportHandle& h : s_App->viewportHandles)
      if (ui::OwnerOf(h.id) == ui::HandleOwner::Route &&
          h.kind == ui::HandleKind::Rotate)
        vh = &h;
    IM_CHECK_SILENT(vh != nullptr);
    const glm::vec3 at = vh->origin;
    const size_t undo0 = UndoDepth();
    ctx->MouseMoveToPos(WorldToWindow(at));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 5; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(at + glm::vec3(0.0f, -30.0f * i / 5.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(ui::RouteDragActive(*s_App));
    ctx->MouseUp(ImGuiMouseButton_Left);
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK(h->nodes[1].pointMm.y < -80.0);
    IM_CHECK(std::abs(h->nodes[1].pointMm.x - 150.0) < 2.0);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    Undo(ctx);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK(std::abs(h->nodes[1].pointMm.y + 60.0) < 1e-9);
  };

  // The panel: a row opens its details; the type, the length mode and a
  // soft via are each one undo step, and Ctrl+Z takes each back.
  t = IM_REGISTER_TEST(engine, "routes", "panel_edits_are_undone");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    RouteNode via;
    via.kind = RouteNodeKind::Via;
    via.at.occurrenceId = r.pumpOcc;
    via.pointMm = glm::dvec3(150.0, -60.0, 20.0);
    const uint64_t hose = AddHose(r, {via});
    IM_CHECK_NE(hose, uint64_t{0});
    ctx->Yield(2);
    const std::string id = std::to_string(hose);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->routeSession->selectedRoute, hose);

    // The type.
    size_t undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_type_" + id).c_str());
    ctx->Yield();
    ctx->ItemClick("//$FOCUSED/###route_type_item_silicone_hose_12_7mm");
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(hose)->type,
                std::string("silicone_hose_12_7mm"));
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);

    // A soft via: its ball derived from the run's size.
    undo0 = UndoDepth();
    const std::string nid = id + "_2";
    ctx->ItemClick(("//###Model/###route_soft_" + nid).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    const double radius =
        s_App->assembly->FindRouteById(hose)->nodes[1].radiusMm;
    IM_CHECK(radius > 0.0);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    ctx->ItemInputValue(("//###Model/###route_radius_" + nid).c_str(), "40");
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK(std::abs(s_App->assembly->FindRouteById(hose)->nodes[1].radiusMm -
                      40.0) < 1e-9);
    GuiShot(ctx, "routes_panel");

    // Each comes back.
    Undo(ctx);
    IM_CHECK(std::abs(s_App->assembly->FindRouteById(hose)->nodes[1].radiusMm -
                      radius) < 1e-9);
    Undo(ctx);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(hose)->nodes[1].radiusMm, 0.0);
    Undo(ctx);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(hose)->type,
                std::string("silicone_hose_9_5mm"));
  };

  // A loom's wire table: a cell typed in is one set_route, undone by Ctrl+Z.
  t = IM_REGISTER_TEST(engine, "routes", "wire_table_cells_edit_and_undo");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    Route loom;
    loom.kind = RouteKind::Cable;
    loom.slackPct = 5.0;
    loom.sleeve = "dr25_tw_sleeve";
    RouteNode a;
    a.id = 1;
    a.at.occurrenceId = r.pumpOcc;
    a.at.anchor.frameId = r.outlet;
    RouteNode b;
    b.id = 2;
    b.at.occurrenceId = r.radOcc;
    b.at.anchor.frameId = r.inlet;
    loom.nodes = {a, b};
    RouteWire w;
    w.name = "FAN+";
    w.from = 1;
    w.to = 2;
    w.type = "flry_b_0_5";
    loom.wires = {w};
    std::string why;
    const uint64_t id = ui::AddRoute(*s_App, loom, &why);
    IM_CHECK_NE(id, uint64_t{0});
    ctx->Yield(2);
    ctx->ItemClick(("//###Model/###route_row_" + std::to_string(id)).c_str());
    ctx->Yield(2);
    const size_t undo0 = UndoDepth();
    const std::string cell =
        "//###Model/**/###wire_colour_" + std::to_string(id) + "_0";
    ctx->ItemInputValue(cell.c_str(), "red/black");
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(id)->wires[0].colour,
                std::string("red/black"));
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "routes_wire_table");
    Undo(ctx);
    IM_CHECK(s_App->assembly->FindRouteById(id)->wires[0].colour.empty());
  };

  // The glyphs read on a car as on a clip (docs/assemblies/routing.md
  // #in-the-gui): a bored port is a dot until the cursor aims at it, its
  // arrow is a fixed number of pixels wherever the camera stands, and a run
  // being dragged out rings the ports it would fit.
  t = IM_REGISTER_TEST(engine, "routes", "ports_are_dots_until_aimed_at");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 160.0, 20.0});
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    // The cursor away from every port.
    const glm::vec3 away(170.0f, -70.0f, 20.0f);
    ctx->MouseMoveToPos(WorldToWindow(away));
    ctx->Yield(2);
    IM_CHECK(GlyphOf(r.pumpOcc, r.outlet) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.pumpOcc, r.sensor) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.radOcc, r.inlet) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.clipOcc, r.clipFrame) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.pumpOcc, r.drain) == ui::PortGlyph::Hidden);
    // A dot is not a handle: nothing of the Route command's is published.
    for (const ui::ViewportHandle& h : s_App->viewportHandles)
      IM_CHECK(ui::OwnerOf(h.id) != ui::HandleOwner::Route);
    GuiShot(ctx, "routes_ports_as_dots");

    // Aimed at, the inlet is its arrow; the outlet across the rig stays a
    // dot.
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.radOcc, r.inlet)));
    ctx->Yield(2);
    IM_CHECK(GlyphOf(r.radOcc, r.inlet) == ui::PortGlyph::Arrow);
    IM_CHECK(PortShown(r.radOcc, r.inlet));
    IM_CHECK(GlyphOf(r.pumpOcc, r.outlet) == ui::PortGlyph::Dot);
    GuiShot(ctx, "routes_port_aimed_at");

    // The arrow is the same pixels from three times as far: its size is
    // the view's, not the model's. (Both ports lie across the view, so
    // nothing is foreshortened.)
    const float closeUp = ArrowPixels(r.radOcc, r.inlet);
    IM_CHECK(std::abs(closeUp - 2.4f * ImGui::GetFontSize()) < 1.5f);
    const glm::vec3 mid(170.0f, 60.0f, 20.0f);
    s_App->camera->SetPosition(mid + glm::vec3(0.0f, 0.0f, 2100.0f));
    ctx->Yield(2);
    IM_CHECK(std::abs(ArrowPixels(r.radOcc, r.inlet) - closeUp) < 1.0f);
    IM_CHECK(std::abs(ArrowPixels(r.pumpOcc, r.outlet) - closeUp) < 1.0f);
    // ...and it is still grabbed there: the cursor on it finds it.
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.radOcc, r.inlet)));
    ctx->Yield(2);
    IM_CHECK(ui::OwnerOf(s_App->hoveredHandle) == ui::HandleOwner::Route);
    s_App->camera->SetPosition(mid + glm::vec3(0.0f, 0.0f, 700.0f));
    ctx->Yield(2);

    // A run dragged out of the 20 mm inlet is the 9.5 mm hose: the outlet
    // (30 mm) and the clip (20 mm) would take it and are ringed; the 4 mm
    // sensor would not, and stays a dot.
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.radOcc, r.inlet)));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    ctx->MouseMoveToPos(WorldToWindow(away));
    ctx->Yield(2);
    IM_CHECK(ui::RouteDragActive(*s_App));
    IM_CHECK(GlyphOf(r.pumpOcc, r.outlet) == ui::PortGlyph::Target);
    IM_CHECK(GlyphOf(r.clipOcc, r.clipFrame) == ui::PortGlyph::Target);
    IM_CHECK(GlyphOf(r.pumpOcc, r.sensor) == ui::PortGlyph::Dot);
    IM_CHECK(GlyphOf(r.radOcc, r.inlet) == ui::PortGlyph::Arrow); // its start
    GuiShot(ctx, "routes_drag_targets");
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.pumpOcc, r.outlet)));
    ctx->Yield(2);
    IM_CHECK(GlyphOf(r.pumpOcc, r.outlet) == ui::PortGlyph::Arrow);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    IM_CHECK_EQ(s_App->assembly->GetRoutes()[0].type,
                std::string("silicone_hose_9_5mm"));
  };

  // The panel's node list: a via is removed from its row and a node is
  // moved by dragging its row onto another -- each one undo step, and a
  // move that leaves no run is refused where it was asked, changing nothing.
  t = IM_REGISTER_TEST(engine, "routes", "panel_removes_and_moves_nodes");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    // Two via points a hose passes gently in either order.
    RouteNode via;
    via.kind = RouteNodeKind::Via;
    via.at.occurrenceId = r.pumpOcc;
    via.pointMm = glm::dvec3(150.0, -40.0, 20.0);
    RouteNode second = via;
    second.pointMm = glm::dvec3(150.0, 100.0, 20.0);
    const uint64_t hose = AddHose(r, {via, second}); // nodes 1 2 3 4
    IM_CHECK_NE(hose, uint64_t{0});
    ctx->Yield(2);
    const std::string id = std::to_string(hose);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    const auto order = [&] {
      std::vector<uint64_t> ids;
      for (const RouteNode& n : s_App->assembly->FindRouteById(hose)->nodes)
        ids.push_back(n.id);
      return ids;
    };
    const auto row = [&](uint64_t node) {
      return "//###Model/**/###route_node_" + id + "_" + std::to_string(node);
    };
    IM_CHECK(order() == (std::vector<uint64_t>{1, 2, 3, 4}));

    // The second via dragged onto the first takes its place: one step.
    size_t undo0 = UndoDepth();
    ctx->ItemDragAndDrop(row(3).c_str(), row(2).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK(order() == (std::vector<uint64_t>{1, 3, 2, 4}));
    IM_CHECK(s_App->assembly->FindRouteById(hose)->error.empty());
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    ctx->MouseMoveToPos(WorldToWindow(glm::vec3(170.0f, -70.0f, 20.0f)));
    ctx->Yield(3);
    GuiShot(ctx, "routes_panel_nodes");
    Undo(ctx);
    IM_CHECK(order() == (std::vector<uint64_t>{1, 2, 3, 4}));

    // The first via dragged onto the last stop leaves a run that does not
    // build: said under the route, and nothing changed.
    undo0 = UndoDepth();
    ctx->ItemDragAndDrop(row(2).c_str(), row(4).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit"));
    ctx->Yield(3);
    IM_CHECK(order() == (std::vector<uint64_t>{1, 2, 3, 4}));
    IM_CHECK_EQ(UndoDepth(), undo0);
    ctx->LogInfo("panel: %s", s_App->routeSession->panelMessage.c_str());
    IM_CHECK(s_App->routeSession->panelMessage.find("Not moved") !=
             std::string::npos);

    // The via removed from its row: one step, and Ctrl+Z brings it back.
    ctx->ItemClick(("//###Model/**/###route_node_remove_" + id + "_2").c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit"));
    ctx->Yield(3);
    IM_CHECK(order() == (std::vector<uint64_t>{1, 3, 4}));
    IM_CHECK(s_App->routeSession->panelMessage.empty());
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    Undo(ctx);
    IM_CHECK(order() == (std::vector<uint64_t>{1, 2, 3, 4}));
    IM_CHECK(s_App->assembly->FindRouteById(hose)->nodes[1].kind ==
             RouteNodeKind::Via);
  };

  // A live solve still on its worker when the tab is switched
  // (docs/assemblies/routing.md#in-the-gui): the session goes, and its
  // worker with it -- stopped and joined, not left running into a document
  // that is not its own.
  t = IM_REGISTER_TEST(engine, "routes", "a_tab_switch_mid_solve_ends_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {160.0, 60.0, 20.0});
    RouteNode clipStop;
    clipStop.kind = RouteNodeKind::Stop;
    clipStop.at.occurrenceId = r.clipOcc;
    clipStop.at.anchor.frameId = r.clipFrame;
    const uint64_t hose = AddHose(r, {clipStop});
    IM_CHECK_NE(hose, uint64_t{0});
    const int assemblyTab = s_App->activePart;
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    GateLiveSolves();
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 4; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 40.0f * i / 4.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    IM_CHECK(WaitFor(ctx, "a live solve on its worker",
                     [] { return g_gate.entered.load() >= 1; }));
    IM_CHECK(s_App->routeSession->solver->Busy() >= 1);
    IM_CHECK(ui::RouteLiveSolver::WorkersAlive() >= 1);

    // Another tab, as set_active_part does it while the mouse is down.
    ui::SetActivePart(*s_App, 0);
    IM_CHECK(s_App->routeSession->solver == nullptr);
    IM_CHECK(s_App->routeSession->live.empty());
    IM_CHECK_EQ(ui::RouteLiveSolver::WorkersAlive(), 0);
    IM_CHECK(g_gate.stopped.load() >= 1); // let go by the stop, not the gate
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);

    // Back on the assembly the hose is whole, and nothing is drawn live.
    ui::SetActivePart(*s_App, static_cast<size_t>(assemblyTab));
    ctx->Yield(3);
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_SILENT(h != nullptr);
    IM_CHECK(h->error.empty());
    IM_CHECK(h->solved != nullptr);
    IM_CHECK(s_App->routeSession->live.empty());

    // A run being drawn out of a port does not follow to another tab
    // either: the command stays on, the drag is the other document's.
    ui::OpenRouteTool(*s_App);
    ctx->Yield(2);
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.pumpOcc, r.outlet)));
    ctx->Yield(2);
    ctx->MouseClick(ImGuiMouseButton_Left); // it follows the cursor
    ctx->Yield(2);
    IM_CHECK(ui::RouteDragActive(*s_App));
    ui::SetActivePart(*s_App, 0);
    IM_CHECK(!ui::RouteDragActive(*s_App));
    IM_CHECK(ui::RouteToolOpen(*s_App));
  };

  // The same with the project replaced under the drag (File > New, or
  // new_project from a script).
  t = IM_REGISTER_TEST(engine, "routes", "a_new_project_mid_solve_ends_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {160.0, 60.0, 20.0});
    RouteNode clipStop;
    clipStop.kind = RouteNodeKind::Stop;
    clipStop.at.occurrenceId = r.clipOcc;
    clipStop.at.anchor.frameId = r.clipFrame;
    IM_CHECK_NE(AddHose(r, {clipStop}), uint64_t{0});
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    GateLiveSolves();
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 4; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 40.0f * i / 4.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(WaitFor(ctx, "a live solve on its worker",
                     [] { return g_gate.entered.load() >= 1; }));
    IM_CHECK(ui::RunCommand(*s_App, "file.new"));
    IM_CHECK(s_App->routeSession == nullptr);
    // The gizmo drag went with the document: one left active switched
    // handle hover off for the rest of the session.
    IM_CHECK(!s_App->gizmoDrag.active);
    IM_CHECK_EQ(ui::RouteLiveSolver::WorkersAlive(), 0);
    IM_CHECK(g_gate.stopped.load() >= 1);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(5);
    IM_CHECK(s_App->assembly == nullptr);
    IM_CHECK_EQ(s_App->parts.size(), size_t{1});
  };

  // An undo landing under a via drag (Ctrl+Z, or `undo` from a script):
  // the drag holds a copy of the route as it was, so it is dropped rather
  // than set over what the undo restored, and the solve in flight for that
  // copy is never drawn.
  t = IM_REGISTER_TEST(engine, "routes", "an_undo_under_a_via_drag_drops_it");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    RouteNode via;
    via.kind = RouteNodeKind::Via;
    via.at.occurrenceId = r.pumpOcc;
    via.pointMm = glm::dvec3(150.0, -60.0, 20.0);
    const uint64_t hose = AddHose(r, {via});
    IM_CHECK_NE(hose, uint64_t{0});
    // An edit for the undo to take back: the 12.7 mm hose.
    {
      Route next = *s_App->assembly->FindRouteById(hose);
      next.type = "silicone_hose_12_7mm";
      std::string why;
      IM_CHECK(ui::SetRoute(*s_App, hose, next, &why));
    }
    s_App->routeSession = nullptr;
    ui::RouteSessionOf(*s_App).selectedRoute = hose;
    GateLiveSolves();
    ctx->Yield(3);
    const ui::ViewportHandle* vh = nullptr;
    for (const ui::ViewportHandle& h : s_App->viewportHandles)
      if (ui::OwnerOf(h.id) == ui::HandleOwner::Route &&
          h.kind == ui::HandleKind::Rotate)
        vh = &h;
    IM_CHECK_SILENT(vh != nullptr);
    const glm::vec3 at = vh->origin;
    ctx->MouseMoveToPos(WorldToWindow(at));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 4; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(at + glm::vec3(0.0f, -30.0f * i / 4.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(ui::RouteDragActive(*s_App));
    IM_CHECK(WaitFor(ctx, "a live solve of the dragged copy",
                     [] { return g_gate.entered.load() >= 1; }));
    const uint64_t solves0 = s_App->routeSession->liveSolves;

    IM_CHECK(ui::UndoAssembly(*s_App));
    const size_t undo0 = UndoDepth();
    ctx->Yield(2);
    IM_CHECK(!ui::RouteDragActive(*s_App));
    IM_CHECK(s_App->routeSession->refused);
    IM_CHECK(s_App->routeSession->message.find("assembly changed") !=
             std::string::npos);
    // The solve it was in is let finish, and its run is for a route that
    // is no longer the document's: dropped.
    g_gate.open = true;
    IM_CHECK(WaitFor(ctx, "the worker to finish",
                     [] { return s_App->routeSession->solver->Busy() == 0; }));
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->routeSession->liveSolves, solves0);
    IM_CHECK(s_App->routeSession->live.empty());
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_EQ(h->type, std::string("silicone_hose_9_5mm")); // the undo's
    IM_CHECK(std::abs(h->nodes[1].pointMm.y + 60.0) < 1e-9);
    IM_CHECK_EQ(UndoDepth(), undo0); // and the drag made no step
  };

  // A body dragged across a hose that keeps a clearance: mid-drag the live
  // line goes round it, solved on a worker against the bodies' meshes
  // fetched on the main thread; nothing is written until release, and the
  // run written then is clear too.
  t = IM_REGISTER_TEST(engine, "routes", "a_block_dragged_across_a_kept_run");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    // the clip block well below the run, a body the hose does not pass
    const Rig r = BuildRig(ctx, {170.0, -60.0, 20.0});
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    {
      Route h = *s_App->assembly->FindRouteById(hose);
      h.clearanceMm = 5.0;
      std::string why;
      IM_CHECK(ui::SetRoute(*s_App, hose, h, &why));
    }
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK(h->solved != nullptr);
    IM_CHECK(h->solved->steered.empty()); // clear where it stands
    // the live part: the route writes the document itself
    const Document* part = ui::PartDocById(*s_App, h->partId);
    IM_CHECK_SILENT(part != nullptr);
    const uint64_t partVersion = part->Version();
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 6; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 105.0f * i / 6.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    // the block now stands across the hose's blind run
    IM_CHECK(s_App->assembly->FindById(r.clipOcc)->position.y > -20.0);
    IM_CHECK(WaitFor(ctx, "the live run round the block", [&] {
      const auto it = s_App->routeSession->live.find(hose);
      return it != s_App->routeSession->live.end() &&
             s_App->routeSession->solver->InFlight(hose) == 0 &&
             !it->second.lines.empty() && !it->second.clearance.empty();
    }));
    {
      const ui::RouteSession::Live& L = s_App->routeSession->live.at(hose);
      IM_CHECK(L.error.empty());
      IM_CHECK_EQ(L.clearance, std::string("pass"));
      IM_CHECK(L.tooNear.empty());
      IM_CHECK(!L.steered.empty());
    }
    GuiShot(ctx, "routes_live_clearance");
    // the live part, as it was: a drag does not sweep
    IM_CHECK_EQ(ui::PartDocById(*s_App, h->partId)->Version(), partVersion);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK(h->error.empty());
    // the live part, rewritten at release
    IM_CHECK(ui::PartDocById(*s_App, h->partId)->Version() != partVersion);
    IM_CHECK(!h->solved->steered.empty());
    bool pass = false;
    for (const route::Check& c : h->solved->checks)
      pass = pass || (c.name == "clearance" && c.status == "pass");
    IM_CHECK(pass);
    IM_CHECK(s_App->routeSession->live.empty());
    // the live solves were timed on their workers
    IM_CHECK(!s_App->routeSession->liveSolveMs.empty());
  };

  // The same drag where no clear run is within reach: the live line shows
  // the stretch nearer the block than the clearance, in the error colour.
  t = IM_REGISTER_TEST(engine, "routes", "a_run_too_near_shows_where");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {170.0, 20.0, 20.0});
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    {
      Route h = *s_App->assembly->FindRouteById(hose);
      h.clearanceMm = 300.0; // more than any run here can keep
      std::string why;
      IM_CHECK(ui::SetRoute(*s_App, hose, h, &why));
    }
    ui::SelectOccurrence(*s_App, r.clipOcc);
    ctx->Yield(3);
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 4; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab + glm::vec3(0.0f, 30.0f * i / 4.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(WaitFor(ctx, "the live run", [&] {
      const auto it = s_App->routeSession->live.find(hose);
      return it != s_App->routeSession->live.end() &&
             s_App->routeSession->solver->InFlight(hose) == 0 &&
             !it->second.clearance.empty();
    }));
    {
      const ui::RouteSession::Live& L = s_App->routeSession->live.at(hose);
      IM_CHECK_EQ(L.clearance, std::string("fail"));
      IM_CHECK(!L.tooNear.empty());
    }
    GuiShot(ctx, "routes_live_too_near");
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
  };

  // The panel's clearance: switched on at the tube's radius, typed, each
  // one undo step; refused, changing nothing, where a stop already sits
  // nearer a third body than that.
  t = IM_REGISTER_TEST(engine, "routes", "panel_clearance_field");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {170.0, 20.0, 20.0});
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    ctx->Yield(2);
    const std::string id = std::to_string(hose);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    const double od =
        s_App->assembly->FindRouteById(hose)->solved->section.odMm;
    size_t undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_clear_on_" + id).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    {
      const Route* h = s_App->assembly->FindRouteById(hose);
      IM_CHECK(h->clearanceMm.has_value());
      IM_CHECK(std::abs(*h->clearanceMm - 0.5 * od) < 1e-9); // its radius
      IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    }
    undo0 = UndoDepth();
    ctx->ItemInputValue(("//###Model/###route_clearance_" + id).c_str(), "12");
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK(std::abs(*s_App->assembly->FindRouteById(hose)->clearanceMm -
                      12.0) < 1e-9);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "routes_panel_clearance");
    Undo(ctx);
    IM_CHECK(std::abs(*s_App->assembly->FindRouteById(hose)->clearanceMm -
                      0.5 * od) < 1e-9);
    Undo(ctx);
    IM_CHECK(!s_App->assembly->FindRouteById(hose)->clearanceMm.has_value());

    // The clip block moved against the pump's outlet: a clearance of the
    // tube's radius cannot be kept where the run leaves it.
    const glm::dvec3 out = PortOf(r.pumpOcc, r.outlet).origin;
    Occurrence* clip = s_App->assembly->FindById(r.clipOcc);
    clip->position +=
        out + glm::dvec3(40.0, 0.0, 0.0) - (clip->position + glm::dvec3(15.0));
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(3);
    undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_clear_on_" + id).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    IM_CHECK(!s_App->assembly->FindRouteById(hose)->clearanceMm.has_value());
    IM_CHECK_EQ(UndoDepth(), undo0);
    IM_CHECK(s_App->routeSession->panelMessage.find("Not changed") !=
             std::string::npos);
  };

  // The slack and cut-length fields: each a set_route solved off the
  // frame, whose trial puts the assembly back under the panel still
  // drawing the route it read. The trial moved the assembly back, freeing
  // the routes' storage, and the panel read the route after the edit from
  // memory that was freed; the assembly is now put back in place, so a
  // route held across an edit stays where it was.
  t = IM_REGISTER_TEST(engine, "routes", "panel_length_fields");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {170.0, 20.0, 20.0});
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    {
      Route h = *s_App->assembly->FindRouteById(hose);
      h.slackPct = 5.0;
      std::string why;
      IM_CHECK(ui::SetRoute(*s_App, hose, h, &why));
    }
    ctx->Yield(2);
    const std::string id = std::to_string(hose);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    // where the panel holds the route: an edit puts it back in place
    const Route* held = s_App->assembly->FindRouteById(hose);
    size_t undo0 = UndoDepth();
    ctx->ItemInputValue(("//###Model/###route_slack_" + id).c_str(), "8");
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    {
      const Route* h = s_App->assembly->FindRouteById(hose);
      IM_CHECK(h->slackPct.has_value());
      IM_CHECK(std::abs(*h->slackPct - 8.0) < 1e-9);
      IM_CHECK_EQ(UndoDepth(), undo0 + 1);
      IM_CHECK(h == held);
    }
    double taut = 0.0;
    {
      Route h = *s_App->assembly->FindRouteById(hose);
      IM_CHECK(h.solved != nullptr);
      taut = h.solved->tautMm;
      h.slackPct.reset();
      h.fixedLengthMm = std::round(taut + 10.0);
      std::string why;
      IM_CHECK(ui::SetRoute(*s_App, hose, h, &why));
    }
    ctx->Yield(3);
    undo0 = UndoDepth();
    const double cut = std::round(taut + 20.0);
    ctx->ItemInputValue(("//###Model/###route_fixed_" + id).c_str(),
                        std::format("{:.0f}", cut).c_str());
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    {
      const Route* h = s_App->assembly->FindRouteById(hose);
      IM_CHECK(h->fixedLengthMm.has_value());
      IM_CHECK(std::abs(*h->fixedLengthMm - cut) < 1e-9);
      IM_CHECK_EQ(UndoDepth(), undo0 + 1);
      IM_CHECK(h == held);
    }
  };

  // The flattened harness drawing (docs/drawings/README.md#harness-views),
  // placed from the Add view window: the assembly as the source, its loom
  // and the end to lay it out from, then Add harness -- the view and the
  // loom's two tables in one undo step, drawn without projecting.
  t = IM_REGISTER_TEST(engine, "routes", "harness_drawing_from_add_view");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    Route loom;
    loom.name = "Fan loom";
    loom.kind = RouteKind::Cable;
    loom.slackPct = 5.0;
    loom.sleeve = "dr25_tw_sleeve";
    RouteNode a;
    a.id = 1;
    a.name = "Pump";
    a.at.occurrenceId = r.pumpOcc;
    a.at.anchor.frameId = r.outlet;
    RouteNode b;
    b.id = 2;
    b.name = "Radiator";
    b.at.occurrenceId = r.radOcc;
    b.at.anchor.frameId = r.inlet;
    loom.nodes = {a, b};
    for (const char* name : {"FAN+", "FAN-"}) {
      RouteWire w;
      w.name = name;
      w.from = 1;
      w.to = 2;
      w.type = "flry_b_0_5";
      loom.wires.push_back(w);
    }
    std::string why;
    const uint64_t id = ui::AddRoute(*s_App, loom, &why);
    IM_CHECK_NE(id, uint64_t{0});
    ctx->Yield(2);

    ctx->ItemClick("//##PartTabs/+##addmenu");
    ctx->ItemClick("//$FOCUSED/New Drawing##adddwg");
    ctx->Yield(3);
    IM_CHECK(s_App->drawing != nullptr);
    const size_t undo0 = s_App->drawingHistory.undo.size();
    ToolbarClick(ctx, "###tb_dwg_add_view");
    ctx->Yield(2);
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###dwg_source/Car");
    ctx->Yield(2);
    ctx->ComboClick("###dwg_harness_root/Radiator##end2");
    ctx->Yield();
    ctx->ItemClick("###dwg_add_harness");
    ctx->Yield(3);
    ctx->ItemClick("###dwg_add_view_close");
    ctx->Yield();

    IM_CHECK_EQ(s_App->drawing->ViewCount(), size_t{1});
    const DrawingView& v = s_App->drawing->GetViews()[0];
    IM_CHECK(v.harness.on);
    IM_CHECK_EQ(v.harness.route, id);
    IM_CHECK_EQ(v.harness.root, uint64_t{2});
    IM_CHECK(v.scale.value > 0.0);
    IM_CHECK_EQ(s_App->drawing->NoteCount(), size_t{2});
    IM_CHECK_EQ(s_App->drawingHistory.undo.size(), undo0 + 1);
    const auto it = s_App->drawingRenders.find(v.id);
    IM_CHECK(it != s_App->drawingRenders.end());
    IM_CHECK(it->second.hasGeometry);
    IM_CHECK(it->second.error.empty());
    // Inside the sheet's border, at the scale that fits it.
    const SheetChrome chrome = ChromeOf(s_App->drawing->ActiveSheet());
    IM_CHECK(it->second.bboxMin.x >= chrome.borderMin.x);
    IM_CHECK(it->second.bboxMax.x <= chrome.borderMax.x);
    IM_CHECK(it->second.bboxMin.y >= chrome.borderMin.y);
    IM_CHECK(it->second.bboxMax.y <= chrome.borderMax.y);
    for (const DrawingNote& n : s_App->drawing->GetNotes())
      IM_CHECK(ui::ResolveDrawingNote(*s_App, n).resolved);
    GuiShot(ctx, "routes_harness_drawing");

    // One Ctrl+Z takes the view and its tables away together.
    ctx->SetRef("");
    Undo(ctx);
    IM_CHECK_EQ(s_App->drawing->ViewCount(), size_t{0});
    IM_CHECK_EQ(s_App->drawing->NoteCount(), size_t{0});
  };

  // Clip sites found are for the documents as they were searched: a part
  // edited since (not the assembly) takes them away, and Place clips
  // refuses them, as a route edit's landing is refused.
  t = IM_REGISTER_TEST(engine, "routes", "clip_sites_go_when_a_part_changes");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const ClipRig r = BuildClipRig(ctx);
    IM_CHECK_NE(r.route, uint64_t{0});
    const std::string id = std::to_string(r.route);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    ctx->ItemClick(("//###Model/###route_find_clips_" + id).c_str());
    IM_CHECK(WaitFor(ctx, "the clip sites",
                     [] { return s_App->routeSession->clipSearch == 0; }));
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->routeSession->clipSites.route, r.route);
    IM_CHECK(ChosenSites() > 0);
    const uint64_t version = s_App->assembly->Version();
    Document* clip = ui::PartDocById(*s_App, r.clipPart);
    IM_CHECK_SILENT(clip != nullptr);
    clip->Regenerate(); // the part moved on; the assembly did not
    IM_CHECK_EQ(s_App->assembly->Version(), version);
    std::string why;
    IM_CHECK(!ui::PlaceChosenClips(*s_App, &why));
    ctx->LogInfo("refused: %s", why.c_str());
    IM_CHECK(why.find("changed") != std::string::npos);
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->routeSession->clipSites.route, uint64_t{0});
  };

  // Find clip sites (docs/assemblies/routing.md#in-the-gui): a failing
  // clip_spacing row offers it; the sites are drawn on the run, a click
  // lets one go and takes it again, and Place clips the run in one undo
  // step.
  t = IM_REGISTER_TEST(engine, "routes", "clip_sites_are_found_and_placed");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const ClipRig r = BuildClipRig(ctx);
    IM_CHECK_NE(r.route, uint64_t{0});
    const std::string id = std::to_string(r.route);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    const auto spacing = [&]() -> std::string {
      for (const route::Check& c :
           s_App->assembly->FindRouteById(r.route)->solved->checks)
        if (c.name == "clip_spacing")
          return c.status;
      return {};
    };
    IM_CHECK_EQ(spacing(), std::string("fail"));
    const uint64_t version = s_App->assembly->Version();
    const size_t undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_find_clips_" + id).c_str());
    // searched off the frame
    IM_CHECK(WaitFor(ctx, "the clip sites",
                     [] { return s_App->routeSession->clipSearch == 0; }));
    ctx->Yield(3);
    const ui::RouteSession::ClipSites& cs = s_App->routeSession->clipSites;
    IM_CHECK_EQ(cs.route, r.route);
    IM_CHECK_EQ(cs.supports, size_t{2}); // 600 mm at 250
    IM_CHECK_EQ(ChosenSites(), 2);
    IM_CHECK(cs.sites.size() > 2);
    // The search changed nothing.
    IM_CHECK_EQ(s_App->assembly->Version(), version);
    IM_CHECK_EQ(UndoDepth(), undo0);
    GuiShot(ctx, "routes_clip_sites");

    // A click on a chosen site lets it go; again, takes it back.
    size_t first = 0;
    while (!cs.sites[first].chosen)
      first++;
    const glm::vec3 at(cs.sites[first].at);
    ctx->MouseMoveToPos(WorldToWindow(at));
    ctx->Yield(2);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(2);
    IM_CHECK_EQ(ChosenSites(), 1);
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(2);
    IM_CHECK_EQ(ChosenSites(), 2);

    ctx->ItemClick(("//###Model/###route_place_clips_" + id).c_str());
    // judged off the frame, then placed
    IM_CHECK(WaitFor(ctx, "the clips placed",
                     [] { return s_App->routeSession->clipSearch == 0; }));
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    const Route* h = s_App->assembly->FindRouteById(r.route);
    IM_CHECK_EQ(h->nodes.size(), size_t{4});
    IM_CHECK(h->error.empty());
    IM_CHECK_EQ(spacing(), std::string("pass"));
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    IM_CHECK_EQ(s_App->routeSession->clipSites.route, uint64_t{0});
    int clips = 0;
    for (const Occurrence& o : s_App->assembly->GetOccurrences())
      clips += o.partId == r.clipPart ? 1 : 0;
    IM_CHECK_EQ(clips, 2);
    int joints = 0;
    for (const Mate& m : s_App->assembly->GetMates())
      joints += m.joint ? 1 : 0;
    IM_CHECK_EQ(joints, 2);

    // One Ctrl+Z takes clips, stops and joints back together.
    Undo(ctx);
    h = s_App->assembly->FindRouteById(r.route);
    IM_CHECK_EQ(h->nodes.size(), size_t{2});
    clips = 0;
    for (const Occurrence& o : s_App->assembly->GetOccurrences())
      clips += o.partId == r.clipPart ? 1 : 0;
    IM_CHECK_EQ(clips, 0);
    IM_CHECK(s_App->assembly->GetMates().empty());
  };

  // A span row: a hose through a clip has two spans; one given its own
  // slack (10 %) takes it -- its length over its taut -- while the other
  // keeps the route's 5 %; each edit one set_route, undone.
  t = IM_REGISTER_TEST(engine, "routes", "a_span_takes_its_own_slack");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const Rig r = BuildRig(ctx, {160.0, 60.0, 20.0});
    RouteNode clipStop;
    clipStop.kind = RouteNodeKind::Stop;
    clipStop.at.occurrenceId = r.clipOcc;
    clipStop.at.anchor.frameId = r.clipFrame;
    const uint64_t hose = AddHose(r, {clipStop});
    IM_CHECK_NE(hose, uint64_t{0});
    const std::string id = std::to_string(hose);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    const auto span = [&](uint64_t from) {
      double len = 0.0, taut = 0.0;
      for (const route::Solved::Segment& g :
           s_App->assembly->FindRouteById(hose)->solved->segments)
        if (g.span && g.span->first == from) {
          len += g.lengthMm;
          taut += g.tautMm;
        }
      return len / taut;
    };
    const std::string sid = id + "_1_2";
    const size_t undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_span_slack_" + sid).c_str());
    ctx->Yield(3);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_EQ(h->spans.size(), size_t{1});
    IM_CHECK(h->spans[0].slackPct.has_value());
    ctx->ItemInputValue(("//###Model/###route_span_value_" + sid).c_str(),
                        "10");
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_STR_EQ(s_App->routeSession->panelMessage.c_str(), "");
    IM_CHECK(h->error.empty());
    IM_CHECK(std::abs(*h->spans[0].slackPct - 10.0) < 1e-9);
    IM_CHECK(std::abs(span(1) - 1.10) < 0.01);
    IM_CHECK(std::abs(span(2) - 1.05) <
             0.01); // the other keeps the route's 5 %
    IM_CHECK_EQ(UndoDepth(), undo0 + 2);
    GuiShot(ctx, "routes_span_rows");
    Undo(ctx);
    Undo(ctx);
    IM_CHECK(s_App->assembly->FindRouteById(hose)->spans.empty());
  };

  // A Frame a Template instance publishes is a port as a Frame added by
  // hand is (docs/modeling/templates.md#in-the-gui): the barb's seat names
  // itself "Engine: Barb / seat" and a run dragged onto it ends there.
  t = IM_REGISTER_TEST(engine, "routes", "a_run_ends_on_a_barbs_seat");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    IM_CHECK(r.seat != 0);
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    const ui::RoutePort seat = PortOf(r.engineOcc, r.seat);
    IM_CHECK_EQ(seat.at.occurrenceId, r.engineOcc);
    IM_CHECK_STR_EQ(seat.label.c_str(), "Engine: Barb / seat");
    IM_CHECK(seat.boreMm && std::abs(*seat.boreMm - 20.0) < 1e-9);
    // Where the instance put it: on the boss's end, 10 + 12 up, Z up.
    IM_CHECK(glm::length(seat.origin - glm::dvec3(0, 0, 22)) < 1e-6);
    IM_CHECK(seat.z.z > 0.999);
    // Aimed at, it is its arrow, and the one named.
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.engineOcc, r.seat)));
    ctx->Yield(2);
    IM_CHECK(GlyphOf(r.engineOcc, r.seat) == ui::PortGlyph::Arrow);
    IM_CHECK(PortShown(r.engineOcc, r.seat));
    GuiShot(ctx, "routes_published_seat_hover");
    const size_t undo0 = UndoDepth();
    IM_CHECK(DragPortToPort(ctx, r.radOcc, r.inlet, r.engineOcc, r.seat));
    ctx->LogInfo("Route window: %s", s_App->routeSession->message.c_str());
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    const Route& h = s_App->assembly->GetRoutes()[0];
    IM_CHECK_STR_EQ(h.error.c_str(), "");
    IM_CHECK(h.solved != nullptr);
    IM_CHECK_EQ(h.nodes.size(), size_t{2});
    IM_CHECK_EQ(h.nodes.back().at.occurrenceId, r.engineOcc);
    IM_CHECK_EQ(h.nodes.back().at.anchor.frameId, r.seat);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    // The run ends at the seat, along its Z.
    if (h.solved != nullptr && !h.solved->nodes.empty()) {
      const auto& end = h.solved->nodes.back();
      IM_CHECK(glm::length(end.at - glm::dvec3(0, 0, 22)) < 1e-3);
      IM_CHECK(end.z && std::abs(end.z->z) > 0.999);
    }
    GuiShot(ctx, "routes_published_seat_run");
  };

  // The mate tool takes the same Frame as a connector: near the cursor it
  // is drawn, named, and a click on it is connector A.
  t = IM_REGISTER_TEST(engine, "assembly", "a_mate_takes_a_published_frame");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield(2);
    const auto seatTriad = [&]() -> std::optional<ui::FrameTriadInfo> {
      for (const ui::FrameTriadInfo& tr : ui::VisibleFrameTriads(*s_App))
        if (tr.occurrenceId == r.engineOcc && tr.frameId == r.seat)
          return tr;
      return std::nullopt;
    };
    // Far from the cursor it is not drawn: a car has a hundred.
    ctx->MouseMoveToPos(WorldToWindow(glm::vec3(150.0f, 0.0f, 30.0f)));
    ctx->Yield(2);
    IM_CHECK(!seatTriad().has_value());
    // On it: drawn, hovered, named.
    const glm::vec3 onZ(0.0f, 0.0f,
                        22.0f + 0.6f * ui::FrameTriadLength(*s_App));
    ctx->MouseMoveToPos(WorldToWindow(onZ));
    ctx->Yield(2);
    const auto tr = seatTriad();
    IM_CHECK(tr.has_value());
    IM_CHECK_EQ(s_App->pick.hoverFrameId, r.seat);
    IM_CHECK_EQ(s_App->pick.hoverFrameOcc, r.engineOcc);
    if (tr)
      IM_CHECK_STR_EQ(ui::FrameTriadLabel(*s_App, *tr).c_str(),
                      "Engine: Barb / seat");
    GuiShot(ctx, "assembly_mate_published_frame_hover");
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(2);
    IM_CHECK(s_App->mateTool.haveFirst);
    IM_CHECK_EQ(s_App->mateTool.first.occurrenceId, r.engineOcc);
    IM_CHECK_EQ(s_App->mateTool.first.anchor.frameId, r.seat);
    ui::CancelMateTool(*s_App);
    ctx->Yield();
  };

  // The tree lists the Frames an instance publishes under its row; a click
  // on one picks it as a click on its triad does, and the triad under the
  // cursor names itself "Barb / seat".
  t = IM_REGISTER_TEST(engine, "templates", "the_tree_lists_published_frames");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(3);
    const std::string row =
        "//###Model/**/###pubframe_" + std::to_string(r.seat);
    IM_CHECK(ctx->ItemExists(row.c_str()));
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    const ui::SelectionItem* sel =
        s_App->selection.First(ui::SelectionItem::Kind::Feature);
    IM_CHECK(sel != nullptr && sel->id == r.seat);
    IM_CHECK_STR_EQ(ui::LastPublishedFrameRefusal().why.c_str(), "");
    bool drawn = false;
    for (const ui::FrameTriadInfo& tr : ui::VisibleFrameTriads(*s_App))
      if (tr.frameId == r.seat) {
        drawn = true;
        IM_CHECK(tr.emphasized); // picked
        IM_CHECK_STR_EQ(ui::FrameTriadLabel(*s_App, tr).c_str(), "Barb / seat");
      }
    IM_CHECK(drawn);
    // A frame later the selection still holds it: the pick is not pruned.
    ctx->Yield(2);
    sel = s_App->selection.First(ui::SelectionItem::Kind::Feature);
    IM_CHECK(sel != nullptr && sel->id == r.seat);
    // In the viewport: hovered and picked like the part's own Frames.
    {
      const glm::vec3 mid(0.0f, 0.0f, 15.0f);
      s_App->camera->StopAnimation();
      s_App->camera->SetTarget(mid);
      s_App->camera->SetUp(glm::vec3(0, 0, 1));
      s_App->camera->SetPosition(mid + glm::vec3(40.0f, -120.0f, 30.0f));
      ctx->Yield(3);
    }
    s_App->selection.Clear();
    const glm::vec3 onZ(0.0f, 0.0f,
                        22.0f + 0.6f * ui::FrameTriadLength(*s_App));
    ctx->MouseMoveToPos(WorldToWindow(onZ));
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->pick.hoverFrameId, r.seat);
    GuiShot(ctx, "templates_published_frame_hover");
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield(2);
    sel = s_App->selection.First(ui::SelectionItem::Kind::Feature);
    IM_CHECK(sel != nullptr && sel->id == r.seat);
    GuiShot(ctx, "templates_published_frame_picked");
  };

  // An instance that did not build, or is suppressed, publishes nothing:
  // its Frame's row is still listed, and a click on it is refused saying
  // why; the Route window says why its Frames are not ports.
  t = IM_REGISTER_TEST(engine, "templates",
                       "a_failed_instances_frame_is_refused");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(2);
    auto* inst =
        dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    IM_CHECK_SILENT(inst != nullptr);
    // Standing on a face the part does not have: the instance fails.
    inst->values.at("on").ref = {{"feature_id", 999999},
                                 {"element", "999999/cap1"}};
    Doc()->Regenerate();
    ctx->Yield(2);
    inst = dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    IM_CHECK(!inst->GetError().empty());
    const std::string row =
        "//###Model/**/###pubframe_" + std::to_string(r.seat);
    IM_CHECK(ctx->ItemExists(row.c_str()));
    s_App->selection.Clear();
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->selection.First(ui::SelectionItem::Kind::Feature) ==
             nullptr);
    IM_CHECK_EQ(ui::LastPublishedFrameRefusal().frameId, r.seat);
    IM_CHECK(ui::LastPublishedFrameRefusal().why.find(
                 "Template instance 'Barb' did not build") !=
             std::string::npos);
    GuiShot(ctx, "templates_failed_instance_frame_refused");
    for (const ui::FrameTriadInfo& tr : ui::VisibleFrameTriads(*s_App))
      IM_CHECK(tr.frameId != r.seat);
    // On the assembly: no port, and the Route window says why.
    ui::SetActivePart(*s_App, static_cast<int>(r.asmSlot));
    ctx->Yield(3);
    ToolbarClick(ctx, "###tb_route");
    ctx->Yield(2);
    IM_CHECK_EQ(PortOf(r.engineOcc, r.seat).at.occurrenceId, uint64_t{0});
    const auto& notes = s_App->routeSession->unoffered;
    IM_CHECK_EQ(notes.size(), size_t{1});
    if (!notes.empty()) {
      IM_CHECK(notes[0].find("Engine: Template instance 'Barb' did not "
                             "build") != std::string::npos);
      IM_CHECK(notes[0].find("'seat' not ports") != std::string::npos);
    }
    GuiShot(ctx, "routes_failed_instance_not_ports");
    ui::CloseRouteTool(*s_App);
    // Suppressed: the same refusal, saying so.
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(2);
    inst = dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    inst->SetSuppressed(true);
    Doc()->Regenerate();
    ctx->Yield(2);
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(ui::LastPublishedFrameRefusal().why.find(
                 "Template instance 'Barb' is suppressed") !=
             std::string::npos);
    IM_CHECK(s_App->selection.First(ui::SelectionItem::Kind::Feature) ==
             nullptr);
  };

  // A clip drawn as a template offers its published bore and seat
  // (docs/modeling/templates.md#published-frames): the Route panel lists
  // it, named "T-clip: Clip / bore", Find clip sites and Place clip the run
  // on its published bore, one undo step.
  t = IM_REGISTER_TEST(engine, "routes", "a_template_clip_is_offered");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const ClipRig r = BuildClipRig(ctx);
    IM_CHECK_NE(r.route, uint64_t{0});
    const int rigSlot = s_App->activePart;
    const TemplateClip c = AddTemplateClip();
    IM_CHECK(c.bore != 0 && c.seat != 0);
    ui::SetActivePart(*s_App, rigSlot);
    ctx->Yield(3);
    const Route* h = s_App->assembly->FindRouteById(r.route);
    IM_CHECK_SILENT(h != nullptr);
    bool offered = false;
    for (const ui::ClipChoice& ch : ui::ClipPartsFor(*s_App, *h))
      if (ch.part == c.part) {
        offered = true;
        IM_CHECK_EQ(ch.frame, c.bore);
        IM_CHECK_EQ(ch.seat, c.seat);
        IM_CHECK_STR_EQ(ch.name.c_str(), "T-clip: Clip / bore");
        IM_CHECK(std::abs(ch.boreMm - 12.0) < 1e-9);
      }
    IM_CHECK(offered);
    const std::string id = std::to_string(r.route);
    ctx->ItemClick(("//###Model/###route_row_" + id).c_str());
    ctx->Yield(2);
    ctx->ItemClick(("//###Model/###route_clip_part_" + id).c_str());
    ctx->Yield(2);
    ctx->ItemClick(
        ("//$FOCUSED/###route_clip_part_item_" + std::to_string(c.part))
            .c_str());
    ctx->Yield(2);
    IM_CHECK_EQ(s_App->routeSession->clipPartFor[r.route], c.part);
    const size_t undo0 = UndoDepth();
    ctx->ItemClick(("//###Model/###route_find_clips_" + id).c_str());
    // searched off the frame
    IM_CHECK(WaitFor(ctx, "the clip sites",
                     [] { return s_App->routeSession->clipSearch == 0; }));
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->routeSession->clipSites.route, r.route);
    IM_CHECK_EQ(s_App->routeSession->clipSites.clipFrame, c.bore);
    IM_CHECK_EQ(ChosenSites(), 2);
    ctx->ItemClick(("//###Model/###route_place_clips_" + id).c_str());
    IM_CHECK(WaitFor(ctx, "the clips placed",
                     [] { return s_App->routeSession->clipSearch == 0; }));
    IM_CHECK(WaitForJobs(ctx, "route_edit")); // solved off the frame
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(r.route);
    IM_CHECK_EQ(h->nodes.size(), size_t{4});
    IM_CHECK_STR_EQ(h->error.c_str(), "");
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    // The two clips' stops stand on the published bore.
    for (size_t k = 1; k + 1 < h->nodes.size(); k++)
      IM_CHECK_EQ(h->nodes[k].at.anchor.frameId, c.bore);
    GuiShot(ctx, "routes_template_clip_placed");
  };

  // A clip whose bore is a published Frame, let go on a hose, joins it on
  // that Frame where it falls, in the drag's one undo step.
  t = IM_REGISTER_TEST(engine, "routes",
                       "a_dropped_template_clip_joins_the_hose");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    Rig r = BuildRig(ctx, {150.0, 300.0, 20.0});
    const int rigSlot = s_App->activePart;
    const TemplateClip c = AddTemplateClip();
    ui::SetActivePart(*s_App, rigSlot);
    ctx->Yield(2);
    Occurrence o;
    o.name = "T-clip";
    o.partId = c.part;
    const uint64_t clipOcc = s_App->assembly->AddOccurrence(o);
    ui::SolveActiveAssembly(*s_App);
    ctx->Yield(2);
    const uint64_t hose = AddHose(r);
    IM_CHECK_NE(hose, uint64_t{0});
    const Route* h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_SILENT(h != nullptr && h->solved != nullptr);
    const auto& sm = h->solved->samples;
    const glm::dvec3 on = sm[sm.size() / 2];
    // Its bore 80 mm off the hose's middle along +Y.
    Occurrence* clip = s_App->assembly->FindById(clipOcc);
    const ui::RoutePort port0 = PortOf(clipOcc, c.bore);
    IM_CHECK_STR_EQ(port0.label.c_str(), "T-clip: Clip / bore");
    clip->position += on + glm::dvec3(0, 80, 0) - port0.origin;
    s_App->assembly->BumpVersion();
    ui::SolveActiveAssembly(*s_App);
    ui::SelectOccurrence(*s_App, clipOcc);
    ctx->Yield(3);
    const ui::ViewportHandle* y = GizmoArrow(1);
    IM_CHECK_SILENT(y != nullptr);
    const glm::vec3 grab = y->origin + y->dir * (0.6f * y->length);
    const size_t undo0 = UndoDepth();
    ctx->MouseMoveToPos(WorldToWindow(grab));
    ctx->Yield(2);
    ctx->MouseDown(ImGuiMouseButton_Left);
    ctx->Yield();
    for (int i = 1; i <= 8; i++) {
      ctx->MouseMoveToPos(
          WorldToWindow(grab - glm::vec3(0.0f, 80.0f * i / 8.0f, 0.0f)));
      ctx->Yield();
    }
    IM_CHECK(s_App->gizmoDrag.active);
    ctx->MouseUp(ImGuiMouseButton_Left);
    ctx->Yield(3);
    h = s_App->assembly->FindRouteById(hose);
    IM_CHECK_EQ(h->nodes.size(), size_t{3});
    IM_CHECK_EQ(h->nodes[1].at.occurrenceId, clipOcc);
    IM_CHECK_EQ(h->nodes[1].at.anchor.frameId, c.bore);
    IM_CHECK_STR_EQ(h->error.c_str(), "");
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "routes_template_clip_dropped");
  };

  // The Hole pattern tool stands on a published Frame picked in the tree
  // (docs/modeling/templates.md#in-the-gui): the centres are clicked on
  // the seat's XY plane and the pattern names the seat. On an instance
  // that did not build the pick is refused, the tool saying why.
  t = IM_REGISTER_TEST(engine, "templates",
                       "a_hole_pattern_stands_on_a_published_frame");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(3);
    const std::string row =
        "//###Model/**/###pubframe_" + std::to_string(r.seat);
    s_App->selection.Clear();
    ToolbarClick(ctx, "###tb_hole_pattern");
    ctx->Yield();
    IM_CHECK(s_App->sketchEdit.pickingPlane);
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->sketchEdit.IsEditing());
    IM_CHECK(s_App->sketchEdit.purpose == ui::SketchPurpose::HolePattern);
    const auto* sk = dynamic_cast<const SketchFeature*>(
        Doc()->FindFeatureById(s_App->sketchEdit.activeSketchId));
    IM_CHECK_SILENT(sk != nullptr);
    IM_CHECK_EQ(sk->planeRef, r.seat);
    IM_CHECK(std::abs(sk->plane.GetOrigin().z - 22.0) < 1e-9);
    s_App->camera->FinishAnimation();
    ctx->Yield(2);
    const glm::vec3 a(-2.5f, 1.5f, 22.0f), b(2.5f, -1.5f, 22.0f);
    ctx->MouseMoveToPos(WorldToWindow(a));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    ctx->MouseMoveToPos(WorldToWindow(b));
    ctx->MouseClick(ImGuiMouseButton_Left);
    ctx->Yield();
    ctx->KeyPress(ImGuiKey_Enter);
    ctx->Yield(3);
    IM_CHECK(ui::HasPendingFeature(*s_App));
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield();
    const HolePatternFeature* pat = nullptr;
    for (const auto& f : Doc()->GetFeatures())
      if (const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get()))
        pat = hp;
    IM_CHECK_SILENT(pat != nullptr);
    IM_CHECK_STR_EQ(pat->GetError().c_str(), "");
    IM_CHECK_EQ(pat->Holes().size(), size_t{2});
    for (const PatternHole& h : pat->Holes())
      IM_CHECK(std::abs(h.position.z - 22.0) < 1e-6);
    GuiShot(ctx, "templates_hole_pattern_on_published_frame");

    // The instance standing on a face the part does not have: refused.
    auto* inst =
        dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    IM_CHECK_SILENT(inst != nullptr);
    inst->values.at("on").ref = {{"feature_id", 999999},
                                 {"element", "999999/cap1"}};
    Doc()->Regenerate();
    ctx->Yield(2);
    ToolbarClick(ctx, "###tb_hole_pattern");
    ctx->Yield();
    IM_CHECK(s_App->sketchEdit.pickingPlane);
    ctx->ItemClick(row.c_str());
    ctx->Yield(2);
    IM_CHECK(s_App->sketchEdit.pickingPlane); // still armed
    IM_CHECK(s_App->sketchEdit.actionMsg.find(
                 "Hole pattern: Template instance 'Barb' did not build") !=
             std::string::npos);
    GuiShot(ctx, "templates_hole_pattern_refused");
    ctx->KeyPress(ImGuiKey_Escape);
    ctx->Yield();
  };

  // A Frame offset from a published Frame, chosen in the editor's Parent
  // combo as "Frame Barb / seat"; with the instance suppressed the same
  // choice is refused in red, in the words {instance, name} refuses with.
  t = IM_REGISTER_TEST(engine, "templates",
                       "a_frame_offsets_from_a_published_frame");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(3);
    s_App->selection.Clear();
    ToolbarClick(ctx, "###tb_frame");
    ctx->Yield();
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###Type/Offset");
    ctx->Yield(2);
    IM_CHECK(ComboPick(ctx, "###Parent", "Frame Barb / seat"));
    ctx->Yield(2);
    ctx->SetRef("//##MainMenuBar");
    auto* fr = dynamic_cast<FrameFeature*>(
        Doc()->FindFeatureById(s_App->pendingFeatureId));
    IM_CHECK_SILENT(fr != nullptr);
    IM_CHECK_EQ(fr->parentId, r.seat);
    IM_CHECK_STR_EQ(fr->GetError().c_str(), "");
    IM_CHECK(glm::length(fr->Origin() - glm::dvec3(0, 0, 22)) < 1e-9);
    IM_CHECK(fr->ZAxis().z > 0.999);
    const uint64_t onSeat = fr->GetId();
    ui::AcceptPendingFeature(*s_App);
    ctx->Yield();
    GuiShot(ctx, "templates_frame_on_published_frame");

    // Suppressed: the Frame on it says why, and a new one cannot choose it.
    auto* inst =
        dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    IM_CHECK_SILENT(inst != nullptr);
    inst->SetSuppressed(true);
    Doc()->Regenerate();
    ctx->Yield(2);
    IM_CHECK(Doc()->FindFeatureById(onSeat)->GetError().find(
                 "Template instance 'Barb', which publishes it, is "
                 "suppressed") != std::string::npos);
    // Nothing picked: the Frame just made, still selected, would be the new
    // one's parent (docs/modeling/README.md#frames-in-the-editor).
    s_App->selection.Clear();
    ToolbarClick(ctx, "###tb_frame");
    ctx->Yield();
    ctx->SetRef("//###ToolWindow");
    ctx->ComboClick("###Type/Offset");
    ctx->Yield(2);
    IM_CHECK(ComboPick(ctx, "###Parent", "Frame Barb / seat (not published)"));
    ctx->Yield(2);
    ctx->SetRef("//##MainMenuBar");
    fr = dynamic_cast<FrameFeature*>(
        Doc()->FindFeatureById(s_App->pendingFeatureId));
    IM_CHECK_SILENT(fr != nullptr);
    IM_CHECK_EQ(fr->parentId, uint64_t{0});
    IM_CHECK_EQ(ui::LastFrameComboRefusal().featureId, fr->GetId());
    IM_CHECK(ui::LastFrameComboRefusal().why.find(
                 "Template instance 'Barb' is suppressed, and publishes "
                 "nothing") != std::string::npos);
    GuiShot(ctx, "templates_frame_parent_refused");
    ui::CancelPendingFeature(*s_App);
    ctx->Yield();
  };

  // The mate tool names the Frames an instance that did not build would
  // publish and does not, as the Route window does, rather than leave
  // their triads missing without a word.
  t = IM_REGISTER_TEST(engine, "assembly",
                       "a_failed_instances_frames_are_not_connectors");
  t->TestFunc = [](ImGuiTestContext* ctx) {
    const BarbRig r = BuildBarbRig(ctx);
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield(2);
    IM_CHECK(ui::UnofferedConnectorNotes(*s_App).empty());
    ui::CancelMateTool(*s_App);
    ui::SetActivePart(*s_App, static_cast<int>(r.engineSlot));
    ctx->Yield(2);
    auto* inst =
        dynamic_cast<TemplateFeature*>(Doc()->FindFeatureById(r.instance));
    IM_CHECK_SILENT(inst != nullptr);
    inst->values.at("on").ref = {{"feature_id", 999999},
                                 {"element", "999999/cap1"}};
    Doc()->Regenerate();
    ui::SetActivePart(*s_App, static_cast<int>(r.asmSlot));
    ctx->Yield(3);
    ui::StartMateTool(*s_App, MateType::Fastened);
    ctx->Yield(2);
    const std::vector<std::string>& notes = ui::UnofferedConnectorNotes(*s_App);
    IM_CHECK_EQ(notes.size(), size_t{1});
    if (!notes.empty()) {
      IM_CHECK(notes[0].find("Engine: Template instance 'Barb' did not "
                             "build") != std::string::npos);
      IM_CHECK(notes[0].find("'seat' not connectors") != std::string::npos);
    }
    // Near where the seat would be, nothing is drawn to pick.
    const glm::vec3 onZ(0.0f, 0.0f,
                        22.0f + 0.6f * ui::FrameTriadLength(*s_App));
    ctx->MouseMoveToPos(WorldToWindow(onZ));
    ctx->Yield(2);
    for (const ui::FrameTriadInfo& tr : ui::VisibleFrameTriads(*s_App))
      IM_CHECK(tr.frameId != r.seat);
    GuiShot(ctx, "assembly_mate_failed_instance_frames");
    ui::CancelMateTool(*s_App);
    ctx->Yield();
  };
}
