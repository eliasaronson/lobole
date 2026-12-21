// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A drawing's sheets (docs/drawings/README.md#sheets) and a sheet as DXF
// (docs/drawings/README.md#dxf): the sheet operations and what they refuse,
// a one-sheet file read into the first sheet, the multi-page PDF, and a DXF
// read back by the sketch importer against the view it was written from.
#include "TestPaths.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "TestIO.h"
#include "core/drawing/DrawingDocument.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/drawing/DrawingValidate.h"
#include "core/io/ImportDxf.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>
#include <variant>

namespace fs = std::filesystem;
using Catch::Approx;

namespace {

std::string ReadFile(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

size_t Count(const std::string& hay, const std::string& needle) {
  size_t n = 0;
  for (size_t at = hay.find(needle); at != std::string::npos;
       at = hay.find(needle, at + 1))
    ++n;
  return n;
}

// Two sheets: "Sheet 1" with a base view, a view folded from it, a dim on
// the base and a free note; "Details" (A3) with a view and a free note.
DrawingDocument TwoSheets(uint64_t& base, uint64_t& child, uint64_t& other,
                          uint64_t& details) {
  DrawingDocument dwg;
  dwg.ActiveSheet().titleBlock.project = "Gearbox";
  DrawingView v;
  v.name = "front";
  v.sourceDocId = 7;
  base = dwg.AddView(v);
  v.name = "top";
  v.baseViewId = base;
  v.orientation = ViewOrientation::Top;
  child = dwg.AddView(v);
  DrawingDim dim;
  dim.viewId = base;
  dwg.AddDim(dim);
  DrawingNote free;
  free.text = "DEBURR";
  dwg.AddNote(free);
  Sheet a3;
  a3.name = "Details";
  a3.size = SheetSize::A3;
  REQUIRE(dwg.AddSheet(a3, -1, &details).empty());
  REQUIRE(dwg.SetActiveSheet(details));
  DrawingView d;
  d.name = "iso";
  d.sourceDocId = 7;
  d.orientation = ViewOrientation::Iso;
  other = dwg.AddView(d);
  free.text = "SEE SHEET 1";
  dwg.AddNote(free);
  return dwg;
}

} // namespace

TEST_CASE("A drawing starts with one sheet and adds them in order",
          "[drawing][sheets]") {
  DrawingDocument dwg;
  REQUIRE(dwg.GetSheets().size() == 1);
  CHECK(dwg.GetSheets()[0].name == "Sheet 1");
  CHECK(dwg.ActiveSheetId() == dwg.GetSheets()[0].id);
  // A view or a free note added names no sheet: it goes on the active one.
  const uint64_t v = dwg.AddView({});
  CHECK(dwg.FindView(v)->sheetId == dwg.ActiveSheetId());

  uint64_t second = 0, third = 0, first = dwg.ActiveSheetId();
  REQUIRE(dwg.AddSheet({}, -1, &second).empty());
  CHECK(dwg.FindSheet(second)->name == "Sheet 2");
  // After the ACTIVE one, not at the end.
  REQUIRE(dwg.AddSheet({}, -1, &third).empty());
  CHECK(dwg.SheetIndex(third) == 1);
  CHECK(dwg.SheetIndex(second) == 2);
  CHECK(dwg.FindSheet(third)->name == "Sheet 3");
  // Ids are never reused: remove one and the next is fresh.
  REQUIRE(dwg.RemoveSheet(third).empty());
  uint64_t fourth = 0;
  REQUIRE(dwg.AddSheet({}, 0, &fourth).empty());
  CHECK(fourth > third);
  CHECK(dwg.SheetIndex(fourth) == 0);
  CHECK(dwg.SheetIndex(first) == 1);

  // Named by name or by id; anything else is nothing.
  CHECK(dwg.SheetNamed("Sheet 2") == dwg.FindSheet(second));
  CHECK(dwg.SheetNamed(std::to_string(second)) == dwg.FindSheet(second));
  CHECK(dwg.SheetNamed("Sheet 9") == nullptr);
  CHECK(dwg.SheetNamed("99999999999999999999999") == nullptr);
}

TEST_CASE("Sheets are reordered, renamed and refused by name",
          "[drawing][sheets]") {
  uint64_t base = 0, child = 0, other = 0, details = 0;
  DrawingDocument dwg = TwoSheets(base, child, other, details);
  const uint64_t first = dwg.GetSheets()[0].id;

  REQUIRE(dwg.MoveSheet(details, 0).empty());
  CHECK(dwg.GetSheets()[0].id == details);
  CHECK(dwg.GetSheets()[1].id == first);
  REQUIRE(dwg.MoveSheet(details, 99).empty()); // clamped to the end
  CHECK(dwg.GetSheets()[1].id == details);

  REQUIRE(dwg.RenameSheet(details, "Sections").empty());
  CHECK(dwg.FindSheet(details)->name == "Sections");
  // A taken name is refused, naming the sheets there are.
  const std::string taken = dwg.RenameSheet(details, "Sheet 1");
  CHECK(taken.find("already has a sheet named 'Sheet 1'") != std::string::npos);
  CHECK(taken.find("'Sections'") != std::string::npos);
  CHECK(dwg.RenameSheet(details, "  ").find("blank") != std::string::npos);
  CHECK(dwg.FindSheet(details)->name == "Sections");
  // Renaming a sheet to its own name is no clash.
  CHECK(dwg.RenameSheet(details, "Sections").empty());
  CHECK_FALSE(dwg.RenameSheet(12345, "x").empty());
  CHECK_FALSE(dwg.MoveSheet(12345, 0).empty());
}

TEST_CASE("A view moves to another sheet with what folds from it",
          "[drawing][sheets]") {
  uint64_t base = 0, child = 0, other = 0, details = 0;
  DrawingDocument dwg = TwoSheets(base, child, other, details);
  const uint64_t first = dwg.GetSheets()[0].id;

  // A folded view is aligned to its base: it does not move alone.
  const std::string alone = dwg.MoveViewToSheet(child, details);
  CHECK(alone.find("folded from 'front'") != std::string::npos);
  CHECK(dwg.FindView(child)->sheetId == first);

  REQUIRE(dwg.MoveViewToSheet(base, details).empty());
  CHECK(dwg.FindView(base)->sheetId == details);
  CHECK(dwg.FindView(child)->sheetId == details);
  // Its dimension is on its view, so it went too; the free note stayed.
  CHECK(dwg.SheetOf(dwg.GetDims()[0]) == details);
  CHECK(dwg.SheetOf(dwg.GetNotes()[0]) == first);
  CHECK_FALSE(dwg.MoveViewToSheet(base, 4242).empty());
}

TEST_CASE("Removing a sheet takes what is on it, and never the last",
          "[drawing][sheets]") {
  uint64_t base = 0, child = 0, other = 0, details = 0;
  DrawingDocument dwg = TwoSheets(base, child, other, details);
  const uint64_t first = dwg.GetSheets()[0].id;

  REQUIRE(dwg.RemoveSheet(first).empty());
  CHECK(dwg.GetSheets().size() == 1);
  CHECK(dwg.FindView(base) == nullptr);
  CHECK(dwg.FindView(child) == nullptr);
  CHECK(dwg.DimCount() == 0);
  REQUIRE(dwg.NoteCount() == 1);
  CHECK(dwg.GetNotes()[0].text == "SEE SHEET 1");
  CHECK(dwg.FindView(other) != nullptr);
  CHECK(dwg.ActiveSheetId() == details);

  const std::string last = dwg.RemoveSheet(details);
  CHECK(last.find("at least one sheet") != std::string::npos);
  CHECK(dwg.GetSheets().size() == 1);
}

TEST_CASE("Sheets round-trip in both forms, each view on its own",
          "[drawing][sheets][serialization]") {
  uint64_t base = 0, child = 0, other = 0, details = 0;
  const DrawingDocument dwg = TwoSheets(base, child, other, details);
  const auto check = [&](const DrawingDocument& r) {
    REQUIRE(r.GetSheets().size() == 2);
    CHECK(r.GetSheets()[0].name == "Sheet 1");
    CHECK(r.GetSheets()[0].titleBlock.project == "Gearbox");
    CHECK(r.GetSheets()[1].name == "Details");
    CHECK(r.GetSheets()[1].size == SheetSize::A3);
    CHECK(r.FindView(base)->sheetId == r.GetSheets()[0].id);
    CHECK(r.FindView(other)->sheetId == details);
    CHECK(r.SheetOf(r.GetNotes()[1]) == details);
    // The sheet counter is past the ids read: the next is fresh.
    DrawingDocument copy = r;
    uint64_t next = 0;
    REQUIRE(copy.AddSheet({}, -1, &next).empty());
    CHECK(next > details);
  };
  for (const char* name : {"dwg_sheets.json", "dwg_sheets.lob"}) {
    const fs::path p = fs::temp_directory_path() / name;
    fs::remove_all(p);
    REQUIRE(testio::SaveDrawing(dwg, p.string()));
    auto back = testio::LoadDrawing(p.string());
    REQUIRE(back != nullptr);
    check(*back);
    fs::remove_all(p);
  }
}

TEST_CASE("A drawing written with one sheet reads into its first",
          "[drawing][sheets][serialization]") {
  // The v30 golden: a `sheet` object, views with no `sheet`.
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "drawing" / "v30-drawing.json";
  auto dwg = testio::LoadDrawing(golden.string());
  REQUIRE(dwg != nullptr);
  REQUIRE(dwg->GetSheets().size() == 1);
  const Sheet& only = dwg->GetSheets()[0];
  CHECK(only.name == "Sheet 1");
  CHECK(only.size == SheetSize::A3);
  CHECK(only.titleBlock.project == "Gearbox");
  for (const DrawingView& v : dwg->GetViews())
    CHECK(v.sheetId == only.id);
  // A free note of a one-sheet file is on that sheet too.
  const std::string legacy = R"({"format": "designer-document",
    "version": 30, "kind": "drawing",
    "sheet": {"size": "a2", "landscape": false},
    "views": [], "dims": [],
    "notes": [{"id": 4, "text": "NOTE", "pos": [10, 10]}]})";
  const fs::path p = fs::temp_directory_path() / "dwg_legacy_note.json";
  std::ofstream(p) << legacy;
  auto withNote = testio::LoadDrawing(p.string());
  REQUIRE(withNote != nullptr);
  CHECK(withNote->ActiveSheet().size == SheetSize::A2);
  CHECK_FALSE(withNote->ActiveSheet().landscape);
  CHECK(withNote->SheetOf(withNote->GetNotes()[0]) ==
        withNote->GetSheets()[0].id);
  fs::remove(p);
}

TEST_CASE("A drawing file naming a sheet it lacks is refused",
          "[drawing][sheets][serialization]") {
  const auto load = [](const std::string& text) {
    const fs::path p = fs::temp_directory_path() / "dwg_bad_sheets.json";
    std::ofstream(p) << text;
    std::string err;
    auto r = DocumentIO::LoadDrawing(p.string());
    fs::remove(p);
    return r ? std::string() : r.error();
  };
  const std::string head =
      R"({"format": "designer-document", "version": 294, "kind": "drawing", )";
  CHECK(load(head + R"("sheets": [{"id": 1, "name": "A", "size": "a4",
    "landscape": true}], "views": [{"id": 2, "name": "f", "sheet": 5,
    "source": 1}], "dims": [], "notes": []})")
            .find("on sheet 5, which the drawing does not have") !=
        std::string::npos);
  CHECK(load(head + R"("sheets": [{"id": 1, "name": "A", "size": "a4",
    "landscape": true}], "views": [{"id": 2, "name": "f", "source": 1}],
    "dims": [], "notes": []})")
            .find("names no `sheet`") != std::string::npos);
  CHECK(load(head + R"("sheets": [{"id": 1, "name": "A", "size": "a4"},
    {"id": 2, "name": "A", "size": "a3"}], "views": [], "dims": [],
    "notes": []})")
            .find("already has a sheet named 'A'") != std::string::npos);
  CHECK(load(head + R"("sheets": [{"id": 1, "name": "A", "size": "b5"}],
    "views": [], "dims": [], "notes": []})")
            .find("unknown sheet size 'b5'") != std::string::npos);
  CHECK(load(head + R"("sheet": {"size": "a4"}, "sheets": [{"id": 1,
    "name": "A", "size": "a4"}], "views": [], "dims": [], "notes": []})")
            .find("has both") != std::string::npos);
  CHECK(load(head + R"("sheets": [], "views": [], "dims": [], "notes": []})")
            .find("at least one sheet") != std::string::npos);
}

TEST_CASE("Drawing golden loads and round-trips (v297 sheets)",
          "[drawing][sheets][serialization][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "drawing" / "v297-sheets.json";
  REQUIRE(fs::exists(golden));
  const auto check = [](const DrawingDocument& dwg) {
    REQUIRE(dwg.GetSheets().size() == 2);
    CHECK(dwg.GetSheets()[0].id == 2);
    CHECK(dwg.GetSheets()[0].name == "Assembly");
    CHECK(dwg.GetSheets()[1].id == 1);
    CHECK(dwg.GetSheets()[1].name == "Details");
    CHECK(dwg.GetSheets()[1].size == SheetSize::A2);
    CHECK(dwg.GetSheets()[1].titleBlock.document == "D-102");
    REQUIRE(dwg.ViewCount() == 2);
    CHECK(dwg.GetViews()[0].sheetId == 2);
    CHECK(dwg.GetViews()[1].sheetId == 1);
    REQUIRE(dwg.NoteCount() == 2);
    CHECK(dwg.SheetOf(dwg.GetNotes()[0]) == 1); // free, on Details
    CHECK(dwg.SheetOf(dwg.GetNotes()[1]) == 2); // on view 3's sheet
  };
  auto dwg = testio::LoadDrawing(golden.string());
  REQUIRE(dwg != nullptr);
  check(*dwg);
  const fs::path tmp = fs::temp_directory_path() / "dwg_sheets_golden.lob";
  fs::remove_all(tmp);
  REQUIRE(testio::SaveDrawing(*dwg, tmp.string()));
  auto back = testio::LoadDrawing(tmp.string());
  REQUIRE(back != nullptr);
  check(*back);
  fs::remove_all(tmp);
}

// vNEXT: a datum and an fcf note drawing the part's own datum feature and
// frame (docs/drawings/README.md#a-note-on-a-model-frame) keep the id they
// draw through a save; a `gdt` on any other note is refused.
TEST_CASE("Drawing golden loads and round-trips (vNEXT gdt notes)",
          "[drawing][serialization][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "drawing" / "vNEXT-gdt-note.json";
  REQUIRE(fs::exists(golden));
  const auto check = [](const DrawingDocument& dwg) {
    REQUIRE(dwg.NoteCount() == 2);
    CHECK(dwg.GetNotes()[0].style == NoteStyle::Datum);
    CHECK(dwg.GetNotes()[0].gdt == 4);
    CHECK(dwg.GetNotes()[1].style == NoteStyle::Fcf);
    CHECK(dwg.GetNotes()[1].gdt == 7);
    CHECK(dwg.GetNotes()[1].fcf.symbol == GeoSymbol::Position);
  };
  auto dwg = testio::LoadDrawing(golden.string());
  REQUIRE(dwg != nullptr);
  check(*dwg);
  const fs::path tmp = fs::temp_directory_path() / "dwg_gdt_golden.lob";
  fs::remove_all(tmp);
  REQUIRE(testio::SaveDrawing(*dwg, tmp.string()));
  auto back = testio::LoadDrawing(tmp.string());
  REQUIRE(back != nullptr);
  check(*back);
  fs::remove_all(tmp);

  std::ifstream in(golden);
  nlohmann::json j;
  in >> j;
  j["notes"].push_back({{"id", 9},
                        {"text", "NOTE"},
                        {"pos", {10.0, 10.0}},
                        {"sheet", 1},
                        {"gdt", 4}});
  const fs::path bad = fs::temp_directory_path() / "dwg_gdt_bad.json";
  std::ofstream(bad) << j.dump();
  const auto refused = DocumentIO::LoadDrawing(bad.string());
  REQUIRE_FALSE(refused.has_value());
  CHECK(refused.error().find("`gdt` names the part's") != std::string::npos);
  fs::remove(bad);
}

TEST_CASE("Each sheet is checked against its own paper",
          "[drawing][sheets][validate]") {
  uint64_t base = 0, child = 0, other = 0, details = 0;
  DrawingDocument dwg = TwoSheets(base, child, other, details);
  // Two views at the same place: on one sheet an overlap, on two sheets
  // two pieces of paper.
  std::map<uint64_t, drawing::SheetView> renders;
  for (uint64_t id : {base, other}) {
    drawing::SheetView sv;
    sv.viewId = id;
    sv.hasGeometry = true;
    sv.solvedSourceVersion = 1;
    sv.bboxMin = {100, 100};
    sv.bboxMax = {150, 140};
    renders[id] = sv;
  }
  const auto overlaps = [&] {
    int n = 0;
    for (const auto& i : drawing::ValidateDrawing(dwg, renders, {}, {}, {}))
      n += i.kind == "view_overlap" ? 1 : 0;
    return n;
  };
  CHECK(overlaps() == 0);
  REQUIRE(dwg.MoveViewToSheet(other, dwg.GetSheets()[0].id).empty());
  CHECK(overlaps() == 1);
}

TEST_CASE("The title block numbers its sheet", "[drawing][sheets][export]") {
  Sheet s;
  const auto rows = DrawingExport::TitleBlockRows(s, {}, 2, 3);
  bool found = false;
  for (const auto& r : rows)
    if (r.label2 && std::string(r.label2) == "SHEET") {
      CHECK(r.value2 == "2 / 3");
      CHECK(std::string(r.label) == "UNITS");
      found = true;
    }
  CHECK(found);
}

TEST_CASE("A PDF of three sheets is three pages, each its own paper",
          "[drawing][sheets][export]") {
  std::vector<DrawingExport::SheetOut> sheets(3);
  const SheetSize sizes[] = {SheetSize::A4, SheetSize::A3, SheetSize::A2};
  for (int i = 0; i < 3; ++i) {
    sheets[i].sheet.name = "S" + std::to_string(i + 1);
    sheets[i].sheet.size = sizes[i];
    sheets[i].number = i + 1;
    sheets[i].count = 3;
    drawing::SheetView v;
    drawing::SheetCurve c;
    c.points = {{20, 20}, {60, 20 + 10.0 * i}};
    v.curves.push_back(c);
    sheets[i].views.push_back(v);
  }
  const fs::path out = fs::temp_directory_path() / "dwg_three_pages.pdf";
  std::string err;
  REQUIRE(DrawingExport::WritePDF(sheets, out.string(), &err, {}));
  const std::string pdf = ReadFile(out);
  CHECK(Count(pdf, "/Type /Page ") == 3);
  CHECK(pdf.find("/Count 3") != std::string::npos);
  // A4, A3 and A2 landscape: 841.89, 1190.55 and 1683.78 points wide.
  CHECK(pdf.find("/MediaBox [0 0 841.89") != std::string::npos);
  CHECK(pdf.find("/MediaBox [0 0 1190.55") != std::string::npos);
  CHECK(pdf.find("/MediaBox [0 0 1683.78") != std::string::npos);
  CHECK(pdf.find("(3 / 3)") != std::string::npos);
  // The xref counts every object: catalog, pages, font, a page and its
  // content per sheet.
  CHECK(pdf.find("xref\n0 10\n") != std::string::npos);
  fs::remove(out);
}

namespace {

// A 60 x 40 x 8 plate, its four vertical edges rounded R6, a Ø10 bore
// through it at (30, 20): seen from above, four lines, four arcs and a
// circle.
TopoDS_Shape RoundedPlate() {
  TopoDS_Shape box = BRepPrimAPI_MakeBox(60.0, 40.0, 8.0).Shape();
  BRepFilletAPI_MakeFillet fillet(box);
  for (TopExp_Explorer ex(box, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ex.Current());
    TopoDS_Vertex a, b;
    TopExp::Vertices(e, a, b);
    const gp_Pnt pa = BRep_Tool::Pnt(a), pb = BRep_Tool::Pnt(b);
    if (std::abs(pa.X() - pb.X()) < 1e-9 && std::abs(pa.Y() - pb.Y()) < 1e-9)
      fillet.Add(6.0, e);
  }
  const TopoDS_Shape rounded = fillet.Shape();
  const TopoDS_Shape bore =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, -1), gp_Dir(0, 0, 1)), 5.0,
                               10.0)
          .Shape();
  return BRepAlgoAPI_Cut(rounded, bore).Shape();
}

} // namespace

TEST_CASE("A sheet's DXF reads back as the view's edges",
          "[drawing][sheets][export][dxf]") {
  drawing::InputBody body;
  body.shape = RoundedPlate();
  body.sourceId = 1;
  std::string err;
  const auto projected = drawing::ProjectView({body}, glm::dvec3(0, 0, -1),
                                              glm::dvec3(0, 1, 0), {}, &err);
  INFO(err);
  REQUIRE(projected.has_value());

  // Placed on the sheet as a view is: at 2:1, its origin at (80, 60).
  const double scale = 2.0;
  const glm::dvec2 at(80.0, 60.0);
  drawing::SheetView view;
  view.viewId = 1;
  view.hasGeometry = true;
  int lines = 0, circles = 0, arcs = 0;
  for (const drawing::ProjectedCurve& pc : projected->curves) {
    drawing::SheetCurve c;
    c.kind = pc.kind;
    c.visible = pc.visible;
    c.curveType = pc.curveType;
    c.closed = pc.closed;
    for (const glm::dvec2& p : pc.points)
      c.points.push_back(at + scale * p);
    if (pc.conicRadius > 0.0) {
      c.conicCenter = at + scale * pc.conicCenter;
      c.conicRadius = scale * pc.conicRadius;
    }
    if (!c.visible)
      continue; // the top view hides nothing worth counting
    (pc.curveType == 0 ? lines : pc.closed ? circles : arcs) += 1;
    view.curves.push_back(c);
  }
  REQUIRE(lines == 4);
  REQUIRE(arcs == 4);
  REQUIRE(circles == 1);

  DrawingExport::SheetOut so;
  so.sheet.name = "Sheet 1";
  so.sheet.titleBlock.project = "Platta Ø10 Å"; // a sign, a letter
  so.views.push_back(view);
  const fs::path out = fs::temp_directory_path() / "dwg_sheet.dxf";
  REQUIRE(DrawingExport::WriteDXF(so, out.string(), &err, {}));
  const std::string text = ReadFile(out);
  CHECK(text.find("$ACADVER\n1\nAC1015") != std::string::npos);
  CHECK(text.find("$INSUNITS\n70\n4") != std::string::npos);
  CHECK(text.find("Platta %%c10 \\U+00C5") != std::string::npos);
  for (const char* layer :
       {"VISIBLE", "HIDDEN", "CENTER", "DIMENSIONS", "TEXT", "TITLE", "FRAME"})
    CHECK(text.find(std::string("2\n") + layer + "\n") != std::string::npos);

  // Read back by the sketch importer, only the view's layer.
  dxfimport::Options opt;
  opt.layers = {"VISIBLE"};
  const sketchimport::Drawing back = dxfimport::Read(out.string(), opt);
  CHECK(back.unit == "mm");
  int gotLines = 0, gotCircles = 0, gotArcs = 0;
  for (const sketch::Entity& e : back.entities) {
    if (const auto* l = std::get_if<sketch::Line>(&e)) {
      ++gotLines;
      // Each line is one of the view's lines, end to end.
      bool matched = false;
      for (const drawing::SheetCurve& c : view.curves)
        if (c.curveType == 0) {
          const glm::dvec2 a = c.points.front(), b = c.points.back();
          if ((glm::length(l->a - a) < 1e-5 && glm::length(l->b - b) < 1e-5) ||
              (glm::length(l->a - b) < 1e-5 && glm::length(l->b - a) < 1e-5))
            matched = true;
        }
      CHECK(matched);
    } else if (const auto* c = std::get_if<sketch::Circle>(&e)) {
      ++gotCircles;
      CHECK(c->center.x == Approx(at.x + scale * 30.0).margin(1e-5));
      CHECK(c->center.y == Approx(at.y + scale * 20.0).margin(1e-5));
      CHECK(c->radius == Approx(scale * 5.0).margin(1e-5));
    } else if (const auto* a = std::get_if<sketch::Arc>(&e)) {
      ++gotArcs;
      CHECK(a->radius == Approx(scale * 6.0).margin(1e-5));
      // A corner fillet sweeps a quarter turn, counter-clockwise.
      double sweep = a->endAngle - a->startAngle;
      while (sweep < 0)
        sweep += 2.0 * std::numbers::pi;
      CHECK(sweep == Approx(std::numbers::pi / 2).margin(1e-6));
      // Its ends are the view's arc's ends.
      const glm::dvec2 s =
          a->center + a->radius * glm::dvec2(std::cos(a->startAngle),
                                             std::sin(a->startAngle));
      bool onArc = false;
      for (const drawing::SheetCurve& sc : view.curves)
        if (sc.curveType != 0 && !sc.closed)
          onArc = onArc || glm::length(sc.points.front() - s) < 1e-4 ||
                  glm::length(sc.points.back() - s) < 1e-4;
      CHECK(onArc);
    }
  }
  CHECK(gotLines == lines);
  CHECK(gotCircles == circles);
  CHECK(gotArcs == arcs);
  fs::remove(out);
}

TEST_CASE("A curve that is no circle goes to DXF as its points",
          "[drawing][sheets][export][dxf]") {
  DrawingExport::SheetOut so;
  drawing::SheetView v;
  drawing::SheetCurve ellipse; // a circle seen at an angle
  ellipse.curveType = 2;
  for (int i = 0; i <= 16; ++i) {
    const double t = std::numbers::pi * i / 16.0;
    ellipse.points.push_back({100 + 30 * std::cos(t), 80 + 10 * std::sin(t)});
  }
  ellipse.conicCenter = {100, 80};
  ellipse.conicRadius = 30; // its major radius: not every point is on it
  v.curves.push_back(ellipse);
  drawing::SheetCurve hidden;
  hidden.visible = false;
  hidden.curveType = 0;
  hidden.points = {{20, 20}, {50, 20}};
  v.curves.push_back(hidden);
  so.views.push_back(v);
  const fs::path out = fs::temp_directory_path() / "dwg_poly.dxf";
  std::string err;
  REQUIRE(DrawingExport::WriteDXF(so, out.string(), &err, {}));

  dxfimport::Options opt;
  opt.layers = {"VISIBLE"};
  const auto visible = dxfimport::Read(out.string(), opt);
  // The polyline's 16 segments, every vertex the curve's.
  REQUIRE(visible.entities.size() == 16);
  for (const sketch::Entity& e : visible.entities) {
    const auto* l = std::get_if<sketch::Line>(&e);
    REQUIRE(l != nullptr);
    CHECK(std::abs(std::pow((l->a.x - 100) / 30, 2) +
                   std::pow((l->a.y - 80) / 10, 2) - 1.0) < 1e-5);
  }
  opt.layers = {"HIDDEN"};
  const auto hiddenBack = dxfimport::Read(out.string(), opt);
  REQUIRE(hiddenBack.entities.size() == 1);
  CHECK(std::get<sketch::Line>(hiddenBack.entities[0]).b.x ==
        Approx(50.0).margin(1e-6));
  fs::remove(out);
}
