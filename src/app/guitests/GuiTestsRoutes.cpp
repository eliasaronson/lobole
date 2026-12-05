// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "app/guitests/GuiTestsCommon.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "render/Camera.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/DragMath.h" // GizmoScale
#include "ui/RouteActions.h"
#include "ui/RouteTool.h"
#include "ui/SelectionPipeline.h"
#include "ui/ViewportHandle.h"

#include <cmath>
#include <string>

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
// which is what is drawn and what the hit test measures. A port without a
// bore is drawn only near the cursor, so this is read off the port.
std::optional<glm::vec3> PortGrab(uint64_t occ, uint64_t frame) {
  const ui::RoutePort port = PortOf(occ, frame);
  if (port.at.occurrenceId == 0)
    return std::nullopt;
  return glm::vec3(port.origin + port.z * (0.3 * ui::GizmoScale(*s_App)));
}

// Whether the port's glyph is published (drawn and grabbable) now.
bool PortShown(uint64_t occ, uint64_t frame) {
  const ui::RoutePort port = PortOf(occ, frame);
  for (const ui::ViewportHandle& h : s_App->viewportHandles)
    if (ui::OwnerOf(h.id) == ui::HandleOwner::Route &&
        h.kind == ui::HandleKind::Linear &&
        glm::length(h.origin - glm::vec3(port.origin)) < 1e-3f)
      return true;
  return false;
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
    // A port with a bore shows wherever the cursor is; one without shows
    // only near it.
    IM_CHECK(PortShown(r.pumpOcc, r.outlet));
    IM_CHECK(!PortShown(r.pumpOcc, r.drain));
    ctx->MouseMoveToPos(WorldToWindow(*PortGrab(r.pumpOcc, r.drain)));
    ctx->Yield(2);
    IM_CHECK(PortShown(r.pumpOcc, r.drain));
    const size_t undo0 = UndoDepth();
    IM_CHECK(DragPortToPort(ctx, r.pumpOcc, r.outlet, r.radOcc, r.inlet));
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
    ctx->Yield(3);
    ctx->LogInfo("Route window: %s", s_App->routeSession->message.c_str());
    IM_CHECK_EQ(s_App->assembly->GetRoutes().size(), size_t{1});
    const Route& v = s_App->assembly->GetRoutes()[0];
    IM_CHECK_EQ(v.nodes.size(), size_t{3});
    IM_CHECK(v.nodes[1].kind == RouteNodeKind::Via);
    IM_CHECK_EQ(v.nodes[1].at.occurrenceId, r.clipOcc);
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
      return it != s_App->routeSession->live.end() && !it->second.job &&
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
  };

  // A via handle drags the via; the route is set once, on release.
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
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(hose)->type,
                std::string("silicone_hose_12_7mm"));
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);

    // A soft via: its ball derived from the run's size.
    undo0 = UndoDepth();
    const std::string nid = id + "_2";
    ctx->ItemClick(("//###Model/###route_soft_" + nid).c_str());
    ctx->Yield(3);
    const double radius =
        s_App->assembly->FindRouteById(hose)->nodes[1].radiusMm;
    IM_CHECK(radius > 0.0);
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    ctx->ItemInputValue(("//###Model/###route_radius_" + nid).c_str(), "40");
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
    ctx->Yield(3);
    IM_CHECK_EQ(s_App->assembly->FindRouteById(id)->wires[0].colour,
                std::string("red/black"));
    IM_CHECK_EQ(UndoDepth(), undo0 + 1);
    GuiShot(ctx, "routes_wire_table");
    Undo(ctx);
    IM_CHECK(s_App->assembly->FindRouteById(id)->wires[0].colour.empty());
  };
}
