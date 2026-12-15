// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The flattened harness drawing (docs/drawings/README.md#harness-views): a
// route's tree laid out flat at true length from one of its ends, every
// branch straight and none crossing another, its wire table and spools
// beside it, placed on a sheet and exported.

#include "TestIO.h"
#include "TestPaths.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingDocument.h"
#include "core/drawing/HarnessLayout.h"
#include "core/features/FrameFeature.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/HarnessDrawing.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace hz = drawing::harness;

namespace {

constexpr double kPi = 3.14159265358979323846;

// A tree from its segments {a, b, length}; node ids 1..n, named "N<id>".
hz::Input
Tree(const std::vector<std::tuple<uint64_t, uint64_t, double>>& segs) {
  hz::Input in;
  std::set<uint64_t> ids;
  for (const auto& [a, b, l] : segs)
    ids.insert({a, b});
  for (const uint64_t i : ids)
    in.nodes.push_back({i, "N" + std::to_string(i), false});
  for (const auto& [a, b, l] : segs)
    in.segments.push_back({a, b, l, 5.0});
  in.title = "Loom";
  return in;
}

// Whether segments p0-p1 and q0-q1 cross or touch anywhere but at a point
// they share.
bool Meet(glm::dvec2 p0, glm::dvec2 p1, glm::dvec2 q0, glm::dvec2 q1) {
  const auto shared = [](glm::dvec2 a, glm::dvec2 b) {
    return glm::length(a - b) < 1e-9;
  };
  if (shared(p0, q0) || shared(p0, q1) || shared(p1, q0) || shared(p1, q1))
    return false; // joined at a node: a breakout, a run's next segment
  const auto cross = [](glm::dvec2 a, glm::dvec2 b) {
    return a.x * b.y - a.y * b.x;
  };
  const glm::dvec2 r = p1 - p0, s = q1 - q0;
  const double d = cross(r, s);
  if (std::abs(d) < 1e-9 * glm::length(r) * glm::length(s))
    return false; // parallel: collinear overlap checked by the cone test
  const double t = cross(q0 - p0, s) / d, u = cross(q0 - p0, r) / d;
  return t >= -1e-9 && t <= 1 + 1e-9 && u >= -1e-9 && u <= 1 + 1e-9;
}

// Every check a layout must pass: true lengths, nothing crossing, every
// branch inside its wedge and its wedge inside its parent's.
void CheckLayout(const hz::Input& in, const hz::Layout& L) {
  REQUIRE(L.segments.size() == in.segments.size());
  for (const hz::Layout::Segment& s : L.segments)
    CHECK_THAT(glm::length(s.b - s.a), WithinAbs(s.lengthMm, 1e-9));
  for (size_t i = 0; i < L.segments.size(); i++)
    for (size_t j = i + 1; j < L.segments.size(); j++) {
      const auto& a = L.segments[i];
      const auto& b = L.segments[j];
      INFO("segments " << a.from << "-" << a.to << " and " << b.from << "-"
                       << b.to);
      CHECK_FALSE(Meet(a.a, a.b, b.a, b.b));
    }
  for (const hz::Layout::Branch& b : L.branches) {
    CHECK(b.angleRad > b.coneLoRad);
    CHECK(b.angleRad < b.coneHiRad);
    if (b.parent >= 0) {
      const hz::Layout::Branch& p = L.branches[b.parent];
      CHECK(b.coneLoRad >= p.coneLoRad - 1e-12);
      CHECK(b.coneHiRad <= p.coneHiRad + 1e-12);
    }
  }
  // Siblings' wedges do not overlap.
  for (size_t i = 0; i < L.branches.size(); i++)
    for (size_t j = i + 1; j < L.branches.size(); j++)
      if (L.branches[i].parent == L.branches[j].parent &&
          L.branches[i].parent >= 0)
        CHECK((L.branches[i].coneHiRad <= L.branches[j].coneLoRad + 1e-12 ||
               L.branches[j].coneHiRad <= L.branches[i].coneLoRad + 1e-12));
}

} // namespace

TEST_CASE("A harness lays every segment out straight at its true length "
          "from its root",
          "[route][drawing][harness]") {
  // A trunk 1-2-3-4 with a clip at 2, a breakout at 3 to 5 and on to 4.
  const hz::Input in =
      Tree({{1, 2, 120.0}, {2, 3, 80.0}, {3, 4, 300.0}, {3, 5, 150.0}});
  std::string why;
  const auto L = hz::Lay(in, 1, &why);
  INFO(why);
  REQUIRE(L);
  CheckLayout(in, *L);
  // The root at the origin, its branch along +X through the clip.
  CHECK(L->Find(1)->at == glm::dvec2(0.0));
  CHECK_THAT(L->Find(2)->at.x, WithinAbs(120.0, 1e-9));
  CHECK_THAT(L->Find(3)->at.x, WithinAbs(200.0, 1e-9));
  CHECK_THAT(L->Find(3)->at.y, WithinAbs(0.0, 1e-9));
  // Two branches beyond the breakout: the trunk (its first two segments,
  // 2-3 and 3-4) goes on straight, and the other leaves 45 degrees off it.
  REQUIRE(L->branches.size() == 3);
  const hz::Layout::Branch& on = L->branches[1];
  const hz::Layout::Branch& off = L->branches[2];
  CHECK(on.nodes.back() == 4);
  CHECK(on.straight);
  CHECK_THAT(on.angleRad, WithinAbs(0.0, 1e-9));
  CHECK(off.nodes.back() == 5);
  CHECK_THAT(std::abs(off.angleRad), WithinAbs(kPi / 4.0, 1e-9));
  // The same input lays out the same, bit for bit.
  const auto again = hz::Lay(in, 1, &why);
  for (size_t i = 0; i < L->nodes.size(); i++)
    CHECK(again->nodes[i].at == L->nodes[i].at);
  // From the other end, the run turns round: 4 at the origin, 1 along +X.
  const auto back = hz::Lay(in, 4, &why);
  REQUIRE(back);
  CheckLayout(in, *back);
  CHECK_THAT(back->Find(1)->at.x, WithinAbs(500.0, 1e-9));
}

TEST_CASE("A harness's branches fan out at their breakouts and never cross",
          "[route][drawing][harness]") {
  SECTION("a star of eight from one breakout, one far longer than the rest") {
    std::vector<std::tuple<uint64_t, uint64_t, double>> segs{{1, 2, 100.0}};
    for (uint64_t k = 3; k <= 10; k++)
      segs.emplace_back(2, k, k == 6 ? 2000.0 : 40.0 + 10.0 * k);
    const hz::Input in = Tree(segs);
    std::string why;
    const auto L = hz::Lay(in, 1, &why);
    REQUIRE(L);
    CheckLayout(in, *L);
    // Eight directions, all different, all inside the root's wedge.
    std::vector<double> dirs;
    for (const auto& b : L->branches)
      if (b.parent == 0)
        dirs.push_back(b.angleRad);
    REQUIRE(dirs.size() == 8);
    std::sort(dirs.begin(), dirs.end());
    for (size_t i = 1; i < dirs.size(); i++)
      CHECK(dirs[i] - dirs[i - 1] > 1e-3);
    CHECK(dirs.front() > -hz::kRootHalfConeDeg * kPi / 180.0);
    CHECK(dirs.back() < hz::kRootHalfConeDeg * kPi / 180.0);
  }
  SECTION("a long trunk with a side branch at every breakout, the side "
          "branches long enough to reach each other's") {
    // Trunk 1-2-3-...-9, a 600 mm branch off each of 2..8 (nodes 12..18),
    // and each of those branching again.
    std::vector<std::tuple<uint64_t, uint64_t, double>> segs;
    for (uint64_t k = 1; k < 9; k++)
      segs.emplace_back(k, k + 1, 50.0);
    uint64_t next = 20;
    for (uint64_t k = 2; k <= 8; k++) {
      const uint64_t side = 10 + k;
      segs.emplace_back(k, side, 600.0);
      segs.emplace_back(side, next++, 250.0);
      segs.emplace_back(side, next++, 400.0);
    }
    const hz::Input in = Tree(segs);
    std::string why;
    const auto L = hz::Lay(in, 1, &why);
    INFO(why);
    REQUIRE(L);
    CheckLayout(in, *L);
    // The trunk stays straight along +X: each breakout's first two
    // segments are its trunk.
    CHECK_THAT(L->Find(9)->at.x, WithinAbs(400.0, 1e-9));
    CHECK_THAT(L->Find(9)->at.y, WithinAbs(0.0, 1e-9));
  }
  SECTION("a deep binary tree of uneven lengths") {
    std::vector<std::tuple<uint64_t, uint64_t, double>> segs{{1, 2, 70.0}};
    // Node j (3..63) hangs off (j + 1) / 2: every node from 2 to 31 a
    // breakout of two, five deep.
    for (uint64_t j = 3; j <= 63; j++)
      segs.emplace_back((j + 1) / 2, j, 30.0 + 37.0 * double((j * 7) % 11));
    const hz::Input in = Tree(segs);
    std::string why;
    const auto L = hz::Lay(in, 1, &why);
    REQUIRE(L);
    CheckLayout(in, *L);
  }
}

TEST_CASE("A harness is laid out from one of its ends, and says which they "
          "are",
          "[route][drawing][harness]") {
  const hz::Input in =
      Tree({{1, 2, 120.0}, {2, 3, 80.0}, {3, 4, 300.0}, {3, 5, 150.0}});
  std::string why;
  CHECK_FALSE(hz::Lay(in, 3, &why));
  CHECK_THAT(why, ContainsSubstring("'N3' (node 3) is not an end"));
  CHECK_THAT(why, ContainsSubstring("'N1' (node 1), 'N4' (node 4), 'N5'"));
  CHECK_FALSE(hz::Lay(in, 99, &why));
  CHECK_THAT(why, ContainsSubstring("no node 99"));
  CHECK(hz::Ends(in) == std::vector<uint64_t>{1, 4, 5});
  CHECK(hz::FindNode(in, "N4") == 4u);
  CHECK(hz::FindNode(in, "5") == 5u);
  CHECK_FALSE(hz::FindNode(in, "N9"));
}

// --- On a loom of the app -----------------------------------------------

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
             glm::dvec3 z, double bore, double internal = 0.0) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  f->route = FrameRoute{ExprValue{bore}, std::nullopt, std::nullopt};
  if (internal > 0.0)
    f->route->internalMm = ExprValue{internal};
  d.AddFeature(std::move(f));
}

RouteNode Stop(uint64_t id, uint64_t occ, uint64_t frame,
               const std::string& name) {
  RouteNode n;
  n.id = id;
  n.name = name;
  n.kind = RouteNodeKind::Stop;
  n.at.occurrenceId = occ;
  n.at.anchor.frameId = frame;
  return n;
}

RouteWire Wire(const std::string& name, uint64_t from, uint64_t to,
               const std::string& type, const std::string& colour) {
  RouteWire w;
  w.name = name;
  w.from = from;
  w.to = to;
  w.type = type;
  w.colour = colour;
  return w;
}

// The loom of test_route.cpp: ECU at the origin (15 mm inside its
// connector), Pedals at (500, 0), Dash at (200, 200), a breakout at
// (200, 0); every segment straight, 200, 300 and 200 mm.
struct Loom {
  ui::AppState state;
  uint64_t asmSlot = 0, route = 0;
};

void MakeLoom(Loom& l) {
  l.state.document = std::make_unique<Document>();
  l.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(l.state);
  l.state.parts.at(0).name = "Plate";
  AddPort(*l.state.document, "ECU", {0, 0, 0}, {1, 0, 0}, 20.0, 15.0);
  AddPort(*l.state.document, "Pedals", {500, 0, 0}, {-1, 0, 0}, 20.0);
  AddPort(*l.state.document, "Dash", {200, 200, 0}, {0, -1, 0}, 20.0);
  const uint64_t part = l.state.parts.at(0).id;
  ui::AddAssembly(l.state, "Car");
  l.asmSlot = l.state.parts.back().id;
  Occurrence o;
  o.name = "Plate";
  o.partId = part;
  o.fixed = true;
  const uint64_t plate = l.state.assembly->AddOccurrence(o);
  ui::SolveActiveAssembly(l.state);
  Route r;
  r.name = "Loom";
  r.kind = RouteKind::Cable;
  RouteNode breakout;
  breakout.id = 4;
  breakout.name = "Breakout";
  breakout.kind = RouteNodeKind::Via;
  breakout.at.occurrenceId = plate;
  breakout.pointMm = {200, 0, 0};
  r.nodes = {Stop(1, plate, 1, "ECU"), Stop(2, plate, 2, "Pedals"),
             Stop(3, plate, 3, "Dash"), breakout};
  r.segments = {{1, 4}, {4, 2}, {4, 3}};
  r.wires = {Wire("PWR", 1, 2, "flry_b_1_5", "rt"),
             Wire("CAN_H", 1, 3, "flry_b_0_5", "ye/gn"),
             Wire("CAN_L", 1, 3, "flry_b_0_5", "ye/gn")};
  r.sleeve = "dr25_tw_sleeve";
  std::string why;
  l.route = ui::AddRoute(l.state, r, &why);
  INFO(why);
  REQUIRE(l.route != 0);
}

std::string Slurp(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

} // namespace

TEST_CASE("A loom's wire table and spools are its solve's",
          "[route][drawing][harness]") {
  Loom l;
  MakeLoom(l);
  const Route& r = *l.state.assembly->FindRouteById(l.route);
  std::string why;
  const auto in = hz::InputOf(r, &why);
  INFO(why);
  REQUIRE(in);
  REQUIRE(in->segments.size() == 3);
  for (const hz::Input::Segment& s : in->segments) {
    const double want =
        (s.a == 4 && s.b == 2) || (s.a == 2 && s.b == 4) ? 300.0 : 200.0;
    CHECK_THAT(s.lengthMm, WithinAbs(want, 0.05));
  }
  // Each laid-out branch named as the route part names its body.
  const auto L = hz::Lay(*in, 2, &why);
  REQUIRE(L);
  CheckLayout(*in, *L);
  std::vector<std::string> names;
  for (const auto& b : L->branches)
    names.push_back(b.name);
  CHECK(std::find(names.begin(), names.end(), "to Dash") != names.end());

  const std::string wires = hz::WireTableText(r, "WIRES", &why);
  CHECK_THAT(wires, ContainsSubstring("WIRES\nWIRE\tFROM\tTO\t"));
  // PWR: ECU -> Pedals, 200 + 300 + the ECU's 15 inside its connector.
  CHECK_THAT(wires,
             ContainsSubstring("\nPWR\tECU\tPedals\t1.5\trt\t515\tflry_b_1_5"));
  CHECK_THAT(wires, ContainsSubstring("\nCAN_L\tECU\tDash\t0.5\tye/gn\t415\t"));
  const std::string spools = hz::SpoolTableText(r, "", &why);
  // Two 0.5 pieces of 415, one spool; and the sleeve over all 700 mm.
  CHECK_THAT(spools, ContainsSubstring("\nflry_b_0_5\t0.5\tye/gn\tflry_b_0_5\t"
                                       "2\t830\t"));
  CHECK_THAT(spools, ContainsSubstring("\nSLEEVE dr25_tw_sleeve\t\t\t"
                                       "dr25_tw_sleeve\t3\t700\t"));
  CHECK_THAT(spools, ContainsSubstring("\nBUNDLE "));

  // A hard line is not laid out as a harness.
  Route rigid = r;
  rigid.kind = RouteKind::Rigid;
  CHECK_FALSE(hz::InputOf(rigid, &why));
  CHECK_THAT(why, ContainsSubstring("rigid line"));
  // Nor are tables made of a route with no wires.
  Route bare = r;
  bare.wires.clear();
  CHECK(hz::WireTableText(bare, "", &why).empty());
  CHECK_THAT(why, ContainsSubstring("has no wires"));
}

TEST_CASE("A harness view is placed on its sheet with its tables, drawn at "
          "true length, undone in one step and exported",
          "[route][drawing][harness]") {
  Loom l;
  MakeLoom(l);
  ui::AddDrawing(l.state, "Harness");
  l.state.drawing->ActiveSheet().size = SheetSize::A3;
  REQUIRE(l.state.drawing->ViewCount() == 0);

  // Refusals change nothing: a root that is not an end, a rigid route.
  ui::HarnessRequest req;
  req.assemblySlot = l.asmSlot;
  req.route = l.route;
  req.root = "Breakout";
  ui::HarnessPlaced placed;
  std::string why;
  const size_t undoBefore = l.state.drawingHistory.undo.size();
  CHECK(ui::AddHarnessView(l.state, req, placed, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("'Breakout' (node 4) is not an end"));
  CHECK_THAT(why, ContainsSubstring("'ECU' (node 1), 'Pedals' (node 2), "
                                    "'Dash' (node 3)"));
  req.root = "Glovebox";
  CHECK(ui::AddHarnessView(l.state, req, placed, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("has no node 'Glovebox'"));
  CHECK(l.state.drawing->ViewCount() == 0);
  CHECK(l.state.drawing->NoteCount() == 0);
  CHECK(l.state.drawingHistory.undo.size() == undoBefore);

  req.root = "Pedals";
  const uint64_t id = ui::AddHarnessView(l.state, req, placed, &why);
  INFO(why);
  REQUIRE(id != 0);
  CHECK(l.state.drawingHistory.undo.size() == undoBefore + 1);
  const DrawingView& v = *l.state.drawing->FindView(id);
  CHECK(v.harness.on);
  CHECK(v.harness.root == 2);
  CHECK(v.sourceDocId == l.asmSlot);
  // A standard scale, chosen from the drawing and the sheet: the largest at
  // which it fits beside its tables, so the next one up does not.
  const double scale = v.scale.value;
  const std::vector<double> standard{10, 5, 2, 1, 0.5, 0.2, 0.1, 0.05};
  REQUIRE(std::find(standard.begin(), standard.end(), scale) != standard.end());
  REQUIRE(l.state.drawing->NoteCount() == 2);
  const auto it = l.state.drawingRenders.find(id);
  REQUIRE(it != l.state.drawingRenders.end());
  const drawing::SheetView& sv = it->second;
  CHECK(sv.error.empty());
  REQUIRE(sv.hasGeometry);
  // The drawing, its tables and the title block stand clear of each other
  // and inside the border.
  const SheetChrome chrome = ChromeOf(l.state.drawing->ActiveSheet());
  CHECK(sv.bboxMin.x >= chrome.borderMin.x);
  CHECK(sv.bboxMin.y >= chrome.borderMin.y);
  CHECK(sv.bboxMax.x <= chrome.borderMax.x);
  CHECK(sv.bboxMax.y <= chrome.borderMax.y);
  const auto clear = [&](glm::dvec2 mn, glm::dvec2 mx) {
    return mx.x <= sv.bboxMin.x || mn.x >= sv.bboxMax.x ||
           mx.y <= sv.bboxMin.y || mn.y >= sv.bboxMax.y;
  };
  CHECK(clear(chrome.titleBlockMin, chrome.titleBlockMax));
  for (const DrawingNote& n : l.state.drawing->GetNotes()) {
    const drawing::ResolvedNote rn = ui::ResolveDrawingNote(l.state, n);
    INFO(rn.error);
    REQUIRE(rn.resolved);
    glm::dvec2 mn, mx;
    drawing::NoteBox(rn, mn, mx);
    CHECK(clear(mn, mx));
    CHECK(mx.x <= chrome.borderMax.x + 1e-9);
    CHECK(mx.y <= chrome.borderMax.y + 1e-9);
  }
  // Each branch drawn at its true length times the scale: the lines are
  // the runs, from the root at the view's position.
  const Route& r =
      *ui::AssemblyDocById(l.state, l.asmSlot)->FindRouteById(l.route);
  const auto L = hz::Lay(*hz::InputOf(r, &why), 2, &why);
  REQUIRE(L);
  size_t runs = 0;
  for (const hz::Layout::Branch& b : L->branches)
    for (const drawing::SheetGraphics::Line& line : sv.extras.lines)
      if (glm::length(line.a - (v.position + scale * b.a)) < 1e-9 &&
          glm::length(line.b - (v.position + scale * b.b)) < 1e-9) {
        CHECK_THAT(glm::length(line.b - line.a),
                   WithinAbs(scale * b.lengthMm, 1e-9));
        runs++;
      }
  CHECK(runs == 3);
  // The next standard scale up would not have fitted where it stands.
  const size_t k =
      std::find(standard.begin(), standard.end(), scale) - standard.begin();
  if (k > 0) {
    const hz::Drawn bigger = hz::Draw(*L, v.position, standard[k - 1]);
    const glm::dvec2 size = bigger.hi - bigger.lo;
    double tablesLeft = chrome.borderMax.x;
    for (const DrawingNote& n : l.state.drawing->GetNotes()) {
      glm::dvec2 mn, mx;
      drawing::NoteBox(ui::ResolveDrawingNote(l.state, n), mn, mx);
      tablesLeft = std::min(tablesLeft, mn.x);
    }
    const double room =
        std::min(tablesLeft, chrome.titleBlockMin.x) - chrome.borderMin.x;
    CHECK((size.x > room - 16.0 ||
           size.y > chrome.borderMax.y - chrome.borderMin.y - 16.0));
  }

  // Exported as the sheet is drawn: the lengths, the names, the tables.
  const auto dir = std::filesystem::temp_directory_path();
  const std::string svg = (dir / "harness_view_test.svg").string();
  const std::string pdf = (dir / "harness_view_test.pdf").string();
  REQUIRE(ui::ExportActiveDrawing(l.state, svg, &why));
  REQUIRE(ui::ExportActiveDrawing(l.state, pdf, &why));
  const std::string s = Slurp(svg);
  for (const char* want :
       {">300<", ">200<", ">Pedals<", ">ECU<", ">Breakout<", ">PWR<", ">515<",
        ">WIRES: Loom<", ">SLEEVE dr25_tw_sleeve<",
        ">HARNESS Loom, FLAT FROM Pedals<"}) {
    INFO(want);
    CHECK_THAT(s, ContainsSubstring(want));
  }
  const std::string p = Slurp(pdf);
  CHECK_THAT(p, ContainsSubstring("(PWR)"));
  CHECK_THAT(p, ContainsSubstring("(HARNESS Loom, FLAT FROM Pedals)"));
  std::filesystem::remove(svg);
  std::filesystem::remove(pdf);

  // One undo takes the view and its tables away together.
  ui::UndoDrawing(l.state);
  CHECK(l.state.drawing->ViewCount() == 0);
  CHECK(l.state.drawing->NoteCount() == 0);
}

TEST_CASE("Drawing golden loads and round-trips (v264 harness view)",
          "[drawing][serialization][golden][harness]") {
  const std::filesystem::path golden = std::filesystem::path(TestSourceDir()) /
                                       "tests" / "golden" / "drawing" /
                                       "v264-harness-view.json";
  auto dwg = testio::LoadDrawing(golden.string());
  REQUIRE(dwg != nullptr);
  REQUIRE(dwg->GetViews().size() == 1);
  const DrawingView& v = dwg->GetViews()[0];
  CHECK(v.harness.on);
  CHECK(v.harness.route == 7);
  CHECK(v.harness.root == 2);
  REQUIRE(dwg->GetNotes().size() == 2);
  CHECK(dwg->GetNotes()[0].table == NoteTable::Wires);
  CHECK(dwg->GetNotes()[1].table == NoteTable::Spools);
  const std::filesystem::path tmp =
      std::filesystem::temp_directory_path() / "dwg_harness_rt.json";
  REQUIRE(testio::SaveDrawing(*dwg, tmp.string()));
  auto back = testio::LoadDrawing(tmp.string());
  REQUIRE(back != nullptr);
  CHECK(back->GetViews()[0].harness.route == 7);
  CHECK(back->GetViews()[0].harness.root == 2);
  CHECK(back->GetNotes()[1].table == NoteTable::Spools);
  std::filesystem::remove(tmp);

  const std::string text = Slurp(golden.string());
  for (const auto& [from, to] :
       {std::pair{"\"root\": 2", "\"root\": 0"},
        std::pair{"\"route\": 7", "\"route\": \"Loom\""},
        std::pair{"\"root\": 2", "\"root\": 2, \"from\": 1"},
        std::pair{"\"table\": \"wires\"", "\"table\": \"wire\""}}) {
    INFO(to);
    std::string t = text;
    t.replace(t.find(from), std::string(from).size(), to);
    const std::filesystem::path p =
        std::filesystem::temp_directory_path() / "dwg_harness_bad.json";
    std::ofstream(p) << t;
    CHECK(testio::LoadDrawing(p.string()) == nullptr);
    std::filesystem::remove(p);
  }
}
