// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A drawing sheet as DXF (docs/drawings/README.md#dxf): AC1015 (R2000), the
// oldest version with LWPOLYLINE, handles and $INSUNITS that every reader
// still takes. Written by hand like ExportDxf.cpp's R12 flat patterns, with
// the full table, block-record and layout boilerplate a strict reader
// (AutoCAD, ezdxf's audit) wants, so it opens clean rather than "recovered".
//
// What a projected curve IS decides what it becomes: a line a LINE, a circle
// seen whole a CIRCLE, an arc whose every point lies on its circle an ARC,
// and anything else (an ellipse, a spline, a circle seen at an angle) the
// LWPOLYLINE of the points the sheet already draws it with. Dimensions are
// exploded into lines, SOLID arrowheads and TEXT: a DIMENSION entity would
// measure SHEET mm (a 1:2 view's 100 mm edge reads 50), and readers draw its
// anonymous block anyway, which we would have to write as the same geometry.

#include "core/drawing/DrawingExport.h"

#include "core/Angles.h"

#include <cmath>
#include <cstdint>
#include <fstream>
#include <numbers>
#include <sstream>

namespace DrawingExport {

namespace {

// The layers, by kind. Linetype and lineweight (1/100 mm) per layer, so a
// reader that knows nothing of ours still draws hidden lines dashed.
struct Layer {
  const char* name;
  int color; // ACI
  const char* ltype;
  int weight;
};
constexpr Layer kLayers[] = {
    {"VISIBLE", 7, "Continuous", 35},    {"HIDDEN", 8, "DASHED", 25},
    {"CENTER", 1, "CENTER", 18},         {"PHANTOM", 6, "PHANTOM", 25},
    {"DIMENSIONS", 3, "Continuous", 25}, {"TEXT", 7, "Continuous", 25},
    {"ANNOTATION", 4, "Continuous", 25}, {"TITLE", 7, "Continuous", 25},
    {"FRAME", 7, "Continuous", 50}};

// The linetypes: the dash tables the SVG and the PDF draw with
// (DrawingRender.h), as DXF patterns (a dash positive, a gap negative).
struct Ltype {
  const char* name;
  const char* description;
  std::vector<double> pattern;
};
std::vector<Ltype> Ltypes() {
  const auto pattern = [](std::span<const double> dash) {
    std::vector<double> p;
    for (size_t i = 0; i < dash.size(); ++i)
      p.push_back((i % 2) ? -dash[i] : dash[i]);
    return p;
  };
  return {
      {"DASHED", "Hidden __ __ __", pattern(drawing::kHiddenDashMM)},
      {"CENTER", "Center ____ _ ____ _", pattern(drawing::kBendDashMM)},
      {"PHANTOM", "Phantom ____ _ _ ____", pattern(drawing::kPhantomDashMM)}};
}

// Group code/value pairs into a buffer, handles counted out as they are
// given.
struct Out {
  std::ostringstream s;
  uint64_t next = 0x20; // below this: the fixed handles named below
  void C(int code, const std::string& v) { s << code << '\n' << v << '\n'; }
  void C(int code, const char* v) { s << code << '\n' << v << '\n'; }
  void I(int code, long long v) { s << code << '\n' << v << '\n'; }
  void D(int code, double v) {
    if (std::abs(v) < 1e-12)
      v = 0.0;
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.6f", v);
    s << code << '\n' << buf << '\n';
  }
  std::string H(uint64_t h) {
    char buf[20];
    std::snprintf(buf, sizeof buf, "%llX", static_cast<unsigned long long>(h));
    return buf;
  }
  std::string New() { return H(next++); }
  void Ref(int code, uint64_t h) { C(code, H(h)); }
};

// Fixed handles: the tables, the block records, the root dictionary.
enum : uint64_t {
  hVportTable = 1,
  hLtypeTable,
  hLayerTable,
  hStyleTable,
  hViewTable,
  hUcsTable,
  hAppidTable,
  hDimstyleTable,
  hBlockRecordTable,
  hModelSpace, // *Model_Space's block record
  hPaperSpace, // *Paper_Space's
  hRootDict,
  hGroupDict,
  hLayoutDict,
  hModelLayout,
  hPaperLayout,
  hModelBlock,
  hModelEndblk,
  hPaperBlock,
  hPaperEndblk,
};

// Text for a DXF string: ASCII as it is, Ø ° ± as TEXT's control codes,
// anything else as \U+XXXX, which an R2000 reader decodes whatever its code
// page.
std::string DxfText(const std::string& s) {
  std::string out;
  for (size_t i = 0; i < s.size();) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    if (c < 0x80) {
      out += (c == '\n' || c == '\r') ? ' ' : static_cast<char>(c);
      ++i;
      continue;
    }
    uint32_t cp = 0;
    size_t n = 0;
    if ((c & 0xE0) == 0xC0) {
      cp = c & 0x1F;
      n = 1;
    } else if ((c & 0xF0) == 0xE0) {
      cp = c & 0x0F;
      n = 2;
    } else if ((c & 0xF8) == 0xF0) {
      cp = c & 0x07;
      n = 3;
    }
    if (n == 0 || i + n >= s.size()) { // not a lead byte, or truncated
      out += '?';
      ++i;
      continue;
    }
    for (size_t k = 1; k <= n; ++k)
      cp = (cp << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3F);
    i += n + 1;
    // The three every reader draws from its own font: the control codes
    // TEXT has had since R12. The rest by code point.
    if (cp == 0x00D8 || cp == 0x2300) { // Ø, ⌀
      out += "%%c";
      continue;
    }
    if (cp == 0x00B0) { // °
      out += "%%d";
      continue;
    }
    if (cp == 0x00B1) { // ±
      out += "%%p";
      continue;
    }
    char buf[16];
    std::snprintf(buf, sizeof buf, "\\U+%04X", cp);
    out += buf;
  }
  return out;
}

// The entities of one sheet, in model space.
class Entities {
public:
  explicit Entities(Out& o) : m_o(o) {}

  void Line(const char* layer, glm::dvec2 a, glm::dvec2 b) {
    if (glm::length(b - a) < 1e-9)
      return;
    Head("LINE", layer);
    m_o.C(100, "AcDbLine");
    Point(10, a);
    Point(11, b);
    ++lines;
  }
  void Circle(const char* layer, glm::dvec2 c, double r) {
    Head("CIRCLE", layer);
    m_o.C(100, "AcDbCircle");
    Point(10, c);
    m_o.D(40, r);
    ++circles;
  }
  // Counter-clockwise from `startDeg` to `endDeg`.
  void Arc(const char* layer, glm::dvec2 c, double r, double startDeg,
           double endDeg) {
    Head("ARC", layer);
    m_o.C(100, "AcDbCircle");
    Point(10, c);
    m_o.D(40, r);
    m_o.C(100, "AcDbArc");
    m_o.D(50, startDeg);
    m_o.D(51, endDeg);
    ++arcs;
  }
  void Polyline(const char* layer, const std::vector<glm::dvec2>& pts) {
    if (pts.size() < 2)
      return;
    Head("LWPOLYLINE", layer);
    m_o.C(100, "AcDbPolyline");
    m_o.I(90, static_cast<long long>(pts.size()));
    m_o.I(70, 0);
    for (const glm::dvec2& p : pts) {
      m_o.D(10, p.x);
      m_o.D(20, p.y);
    }
    ++polylines;
  }
  // A filled triangle or quad (an arrowhead, a datum triangle). A larger
  // convex polygon is a fan of them.
  void Fill(const char* layer, const std::vector<glm::dvec2>& f) {
    for (size_t i = 1; i + 1 < f.size(); i += 2) {
      // SOLID's corners go 1, 2, 4, 3: a quad is written zig-zag.
      const glm::dvec2 a = f[0], b = f[i], c = f[i + 1];
      const glm::dvec2 d = i + 2 < f.size() ? f[i + 2] : c;
      Head("SOLID", layer);
      m_o.C(100, "AcDbTrace");
      Point(10, a);
      Point(11, b);
      Point(12, d);
      Point(13, c);
      ++solids;
    }
  }
  // One line of text; `heightMM` is the font size the SVG sets, whose
  // capitals are about 0.7 of it -- DXF's height is the capitals'.
  void Text(const char* layer, glm::dvec2 at, const std::string& text,
            double heightMM, bool center, double angleRad) {
    if (text.empty())
      return;
    Head("TEXT", layer);
    m_o.C(100, "AcDbText");
    Point(10, at);
    m_o.D(40, heightMM * 0.7);
    m_o.C(1, DxfText(text));
    if (angleRad != 0.0)
      m_o.D(50, angles::ToDegrees(angleRad));
    m_o.C(7, "Standard");
    if (center) {
      m_o.I(72, 1); // centred on its alignment point
      Point(11, at);
    }
    m_o.C(100, "AcDbText");
    ++texts;
  }

  void Graphics(const char* lineLayer, const char* textLayer,
                const drawing::SheetGraphics& g) {
    for (const auto& l : g.lines)
      Line(l.chain ? "CENTER" : l.dashed ? "HIDDEN" : lineLayer, l.a, l.b);
    for (const auto& f : g.fills)
      Fill(lineLayer, f);
    // Knockouts are paper showing through; a DXF has no paper.
    for (const auto& t : g.texts)
      Text(textLayer, t.pos, t.text, t.heightMM, t.center, t.angleRad);
  }

  int lines = 0, circles = 0, arcs = 0, polylines = 0, solids = 0, texts = 0;

private:
  void Head(const char* type, const char* layer) {
    m_o.C(0, type);
    m_o.C(5, m_o.New());
    m_o.Ref(330, hModelSpace);
    m_o.C(100, "AcDbEntity");
    m_o.C(8, layer);
  }
  void Point(int code, glm::dvec2 p) {
    m_o.D(code, p.x);
    m_o.D(code + 10, p.y);
    m_o.D(code + 20, 0.0);
  }
  Out& m_o;
};

// Whether every point of `c` lies on its circle, to well under a plotter's
// step: only then is it written as the circle rather than its points.
bool OnItsCircle(const drawing::SheetCurve& c) {
  if (c.conicRadius <= 0.0 || c.points.size() < 2)
    return false;
  const double tol = std::max(1e-4, c.conicRadius * 1e-5);
  for (const glm::dvec2& p : c.points)
    if (std::abs(glm::length(p - c.conicCenter) - c.conicRadius) > tol)
      return false;
  return true;
}

constexpr int kGeomLine = 0; // GeomAbs_Line

void Curve(Entities& e, const drawing::SheetCurve& c) {
  const char* layer = c.kind == drawing::CurveKind::Bend      ? "CENTER"
                      : c.kind == drawing::CurveKind::Phantom ? "PHANTOM"
                      : !c.visible                            ? "HIDDEN"
                                                              : "VISIBLE";
  if (c.points.size() < 2)
    return;
  if (c.curveType == kGeomLine) {
    e.Line(layer, c.points.front(), c.points.back());
    return;
  }
  if (OnItsCircle(c)) {
    if (c.closed) {
      e.Circle(layer, c.conicCenter, c.conicRadius);
      return;
    }
    // The way it turns: the sum of the steps' angles, signed.
    const auto angle = [&](glm::dvec2 p) {
      return std::atan2(p.y - c.conicCenter.y, p.x - c.conicCenter.x);
    };
    double sweep = 0.0;
    for (size_t i = 1; i < c.points.size(); ++i) {
      double d = angle(c.points[i]) - angle(c.points[i - 1]);
      while (d > std::numbers::pi)
        d -= 2.0 * std::numbers::pi;
      while (d < -std::numbers::pi)
        d += 2.0 * std::numbers::pi;
      sweep += d;
    }
    double a0 = angles::ToDegrees(angle(c.points.front()));
    double a1 = angles::ToDegrees(angle(c.points.back()));
    if (sweep < 0.0)
      std::swap(a0, a1); // DXF arcs turn counter-clockwise
    e.Arc(layer, c.conicCenter, c.conicRadius, a0, a1);
    return;
  }
  e.Polyline(layer, c.points);
}

void Header(Out& o, const SheetChrome& chrome) {
  o.C(0, "SECTION");
  o.C(2, "HEADER");
  o.C(9, "$ACADVER");
  o.C(1, "AC1015");
  o.C(9, "$DWGCODEPAGE");
  o.C(3, "ANSI_1252");
  o.C(9, "$INSBASE");
  o.D(10, 0.0);
  o.D(20, 0.0);
  o.D(30, 0.0);
  o.C(9, "$EXTMIN");
  o.D(10, 0.0);
  o.D(20, 0.0);
  o.D(30, 0.0);
  o.C(9, "$EXTMAX");
  o.D(10, chrome.extent.x);
  o.D(20, chrome.extent.y);
  o.D(30, 0.0);
  o.C(9, "$LIMMIN");
  o.D(10, 0.0);
  o.D(20, 0.0);
  o.C(9, "$LIMMAX");
  o.D(10, chrome.extent.x);
  o.D(20, chrome.extent.y);
  o.C(9, "$LTSCALE");
  o.D(40, 1.0);
  o.C(9, "$MEASUREMENT"); // metric
  o.I(70, 1);
  o.C(9, "$INSUNITS"); // millimetres
  o.I(70, 4);
  o.C(9, "$LUNITS"); // decimal
  o.I(70, 2);
  o.C(9, "$HANDSEED");
  o.C(5, "FFFFF"); // rewritten once the entities have counted out theirs
  o.C(0, "ENDSEC");
}

void TableHead(Out& o, const char* name, uint64_t handle, int count) {
  o.C(0, "TABLE");
  o.C(2, name);
  o.Ref(5, handle);
  o.C(330, "0");
  o.C(100, "AcDbSymbolTable");
  o.I(70, count);
}

void Record(Out& o, const char* type, uint64_t owner, const char* subclass,
            uint64_t handle = 0) {
  o.C(0, type);
  o.C(5, handle ? o.H(handle) : o.New());
  o.Ref(330, owner);
  o.C(100, "AcDbSymbolTableRecord");
  o.C(100, subclass);
}

void Tables(Out& o, const SheetChrome& chrome) {
  o.C(0, "SECTION");
  o.C(2, "TABLES");

  TableHead(o, "VPORT", hVportTable, 1);
  Record(o, "VPORT", hVportTable, "AcDbViewportTableRecord");
  o.C(2, "*Active");
  o.I(70, 0);
  o.D(10, 0.0);
  o.D(20, 0.0);
  o.D(11, 1.0);
  o.D(21, 1.0);
  o.D(12, chrome.extent.x * 0.5); // the view centre: the sheet's
  o.D(22, chrome.extent.y * 0.5);
  o.D(13, 0.0);
  o.D(23, 0.0);
  o.D(14, 10.0);
  o.D(24, 10.0);
  o.D(15, 10.0);
  o.D(25, 10.0);
  o.D(16, 0.0);
  o.D(26, 0.0);
  o.D(36, 1.0);
  o.D(17, 0.0);
  o.D(27, 0.0);
  o.D(37, 0.0);
  o.D(40, chrome.extent.y * 1.05); // the view height: the whole sheet
  o.D(41, chrome.extent.x / chrome.extent.y);
  o.D(42, 50.0);
  o.D(43, 0.0);
  o.D(44, 0.0);
  o.D(50, 0.0);
  o.D(51, 0.0);
  o.I(71, 0);
  o.I(72, 100);
  o.I(73, 1);
  o.I(74, 3);
  o.I(75, 0);
  o.I(76, 0);
  o.I(77, 0);
  o.I(78, 0);
  o.C(0, "ENDTAB");

  const std::vector<Ltype> ltypes = Ltypes();
  TableHead(o, "LTYPE", hLtypeTable, static_cast<int>(3 + ltypes.size()));
  for (const char* name : {"ByBlock", "ByLayer", "Continuous"}) {
    Record(o, "LTYPE", hLtypeTable, "AcDbLinetypeTableRecord");
    o.C(2, name);
    o.I(70, 0);
    o.C(3, std::string(name) == "Continuous" ? "Solid line" : "");
    o.I(72, 65);
    o.I(73, 0);
    o.D(40, 0.0);
  }
  for (const Ltype& lt : ltypes) {
    Record(o, "LTYPE", hLtypeTable, "AcDbLinetypeTableRecord");
    o.C(2, lt.name);
    o.I(70, 0);
    o.C(3, lt.description);
    o.I(72, 65);
    o.I(73, static_cast<long long>(lt.pattern.size()));
    double total = 0.0;
    for (double d : lt.pattern)
      total += std::abs(d);
    o.D(40, total);
    for (double d : lt.pattern) {
      o.D(49, d);
      o.I(74, 0);
    }
  }
  o.C(0, "ENDTAB");

  TableHead(o, "LAYER", hLayerTable, static_cast<int>(1 + std::size(kLayers)));
  Record(o, "LAYER", hLayerTable, "AcDbLayerTableRecord");
  o.C(2, "0");
  o.I(70, 0);
  o.I(62, 7);
  o.C(6, "Continuous");
  o.I(370, -3);
  o.C(390, "0");
  for (const Layer& l : kLayers) {
    Record(o, "LAYER", hLayerTable, "AcDbLayerTableRecord");
    o.C(2, l.name);
    o.I(70, 0);
    o.I(62, l.color);
    o.C(6, l.ltype);
    o.I(370, l.weight);
    o.C(390, "0");
  }
  o.C(0, "ENDTAB");

  TableHead(o, "STYLE", hStyleTable, 1);
  Record(o, "STYLE", hStyleTable, "AcDbTextStyleTableRecord");
  o.C(2, "Standard");
  o.I(70, 0);
  o.D(40, 0.0);
  o.D(41, 1.0);
  o.D(50, 0.0);
  o.I(71, 0);
  o.D(42, 2.5);
  o.C(3, "arial.ttf");
  o.C(4, "");
  o.C(0, "ENDTAB");

  TableHead(o, "VIEW", hViewTable, 0);
  o.C(0, "ENDTAB");
  TableHead(o, "UCS", hUcsTable, 0);
  o.C(0, "ENDTAB");

  TableHead(o, "APPID", hAppidTable, 1);
  Record(o, "APPID", hAppidTable, "AcDbRegAppTableRecord");
  o.C(2, "ACAD");
  o.I(70, 0);
  o.C(0, "ENDTAB");

  TableHead(o, "DIMSTYLE", hDimstyleTable, 1);
  o.C(100, "AcDbDimStyleTable");
  o.I(71, 0);
  o.C(0, "DIMSTYLE");
  o.C(105, o.New()); // a dimension style's handle is code 105
  o.Ref(330, hDimstyleTable);
  o.C(100, "AcDbSymbolTableRecord");
  o.C(100, "AcDbDimStyleTableRecord");
  o.C(2, "Standard");
  o.I(70, 0);
  o.C(0, "ENDTAB");

  TableHead(o, "BLOCK_RECORD", hBlockRecordTable, 2);
  Record(o, "BLOCK_RECORD", hBlockRecordTable, "AcDbBlockTableRecord",
         hModelSpace);
  o.C(2, "*Model_Space");
  o.Ref(340, hModelLayout);
  Record(o, "BLOCK_RECORD", hBlockRecordTable, "AcDbBlockTableRecord",
         hPaperSpace);
  o.C(2, "*Paper_Space");
  o.Ref(340, hPaperLayout);
  o.C(0, "ENDTAB");

  o.C(0, "ENDSEC");
}

void Blocks(Out& o) {
  o.C(0, "SECTION");
  o.C(2, "BLOCKS");
  const auto block = [&](const char* name, uint64_t record, uint64_t begin,
                         uint64_t end, bool paper) {
    o.C(0, "BLOCK");
    o.Ref(5, begin);
    o.Ref(330, record);
    o.C(100, "AcDbEntity");
    if (paper)
      o.I(67, 1);
    o.C(8, "0");
    o.C(100, "AcDbBlockBegin");
    o.C(2, name);
    o.I(70, 0);
    o.D(10, 0.0);
    o.D(20, 0.0);
    o.D(30, 0.0);
    o.C(3, name);
    o.C(1, "");
    o.C(0, "ENDBLK");
    o.Ref(5, end);
    o.Ref(330, record);
    o.C(100, "AcDbEntity");
    if (paper)
      o.I(67, 1);
    o.C(8, "0");
    o.C(100, "AcDbBlockEnd");
  };
  block("*Model_Space", hModelSpace, hModelBlock, hModelEndblk, false);
  block("*Paper_Space", hPaperSpace, hPaperBlock, hPaperEndblk, true);
  o.C(0, "ENDSEC");
}

void Layout(Out& o, uint64_t handle, const char* name, int order,
            uint64_t record, const SheetChrome& chrome) {
  o.C(0, "LAYOUT");
  o.Ref(5, handle);
  o.Ref(330, hLayoutDict);
  o.C(100, "AcDbPlotSettings");
  o.C(1, "");
  o.C(2, "none_device");
  o.C(4, "");
  o.C(6, "");
  for (int code : {40, 41, 42, 43, 44, 45, 46, 47, 48, 49})
    o.D(code, 0.0);
  o.D(140, 0.0);
  o.D(141, 0.0);
  o.D(142, 1.0);
  o.D(143, 1.0);
  o.I(70, 688);
  o.I(72, 1); // millimetres
  o.I(73, 0);
  o.I(74, 5);
  o.C(7, "");
  o.I(75, 16);
  o.D(147, 1.0);
  o.D(148, 0.0);
  o.D(149, 0.0);
  o.C(100, "AcDbLayout");
  o.C(1, name);
  o.I(70, 1);
  o.I(71, order);
  o.D(10, 0.0);
  o.D(20, 0.0);
  o.D(11, chrome.extent.x);
  o.D(21, chrome.extent.y);
  o.D(12, 0.0);
  o.D(22, 0.0);
  o.D(32, 0.0);
  o.D(14, 0.0);
  o.D(24, 0.0);
  o.D(34, 0.0);
  o.D(15, chrome.extent.x);
  o.D(25, chrome.extent.y);
  o.D(35, 0.0);
  o.D(146, 0.0);
  o.D(13, 0.0);
  o.D(23, 0.0);
  o.D(33, 0.0);
  o.D(16, 1.0);
  o.D(26, 0.0);
  o.D(36, 0.0);
  o.D(17, 0.0);
  o.D(27, 1.0);
  o.D(37, 0.0);
  o.I(76, 0);
  o.Ref(330, record);
}

void Objects(Out& o, const SheetChrome& chrome) {
  o.C(0, "SECTION");
  o.C(2, "OBJECTS");
  o.C(0, "DICTIONARY");
  o.Ref(5, hRootDict);
  o.C(330, "0");
  o.C(100, "AcDbDictionary");
  o.I(281, 1);
  o.C(3, "ACAD_GROUP");
  o.Ref(350, hGroupDict);
  o.C(3, "ACAD_LAYOUT");
  o.Ref(350, hLayoutDict);

  o.C(0, "DICTIONARY");
  o.Ref(5, hGroupDict);
  o.Ref(330, hRootDict);
  o.C(100, "AcDbDictionary");
  o.I(281, 1);

  o.C(0, "DICTIONARY");
  o.Ref(5, hLayoutDict);
  o.Ref(330, hRootDict);
  o.C(100, "AcDbDictionary");
  o.I(281, 1);
  o.C(3, "Model");
  o.Ref(350, hModelLayout);
  o.C(3, "Layout1");
  o.Ref(350, hPaperLayout);

  Layout(o, hModelLayout, "Model", 0, hModelSpace, chrome);
  Layout(o, hPaperLayout, "Layout1", 1, hPaperSpace, chrome);
  o.C(0, "ENDSEC");
}

} // namespace

bool WriteDXF(const SheetOut& so, const std::string& path, std::string* error,
              const units::System& units) {
  try {
    const SheetChrome chrome = ChromeOf(so.sheet);
    Out body; // the entities, counted out first so $HANDSEED is known
    Entities e(body);

    // The frame: the paper's edge and the border.
    const glm::dvec2 W = chrome.extent;
    e.Polyline("FRAME", {{0, 0}, {W.x, 0}, W, {0, W.y}, {0, 0}});
    const glm::dvec2 b0 = chrome.borderMin, b1 = chrome.borderMax;
    e.Polyline("FRAME", {b0, {b1.x, b0.y}, b1, {b0.x, b1.y}, b0});

    for (const drawing::SheetView& v : so.views) {
      // Hidden line work first: a reader draws in file order, and a back
      // edge lies under the front edge that hides it.
      for (const bool hidden : {true, false})
        for (const drawing::SheetCurve& c : v.curves)
          if (c.visible != hidden)
            Curve(e, c);
      for (const drawing::SheetCurve& c : v.curves) {
        if (!drawing::HasCentreMark(c))
          continue;
        const double leg = std::min(2.5, std::max(1.0, c.conicRadius * 0.35));
        e.Line("CENTER", c.conicCenter - glm::dvec2{leg, 0},
               c.conicCenter + glm::dvec2{leg, 0});
        e.Line("CENTER", c.conicCenter - glm::dvec2{0, leg},
               c.conicCenter + glm::dvec2{0, leg});
      }
      e.Graphics("ANNOTATION", "TEXT", v.extras); // hatching, captions
    }
    for (const drawing::ResolvedDim& d : so.dims)
      e.Graphics("DIMENSIONS", "DIMENSIONS", DimGraphics(d));
    for (const drawing::ResolvedNote& n : so.notes)
      e.Graphics("ANNOTATION", "TEXT", NoteGraphicsOf(n));

    // The title block, as the SVG draws it.
    const glm::dvec2 t0 = chrome.titleBlockMin, t1 = chrome.titleBlockMax;
    e.Polyline("TITLE", {t0, {t1.x, t0.y}, t1, {t0.x, t1.y}, t0});
    const std::vector<TitleRow> rows =
        TitleBlockRows(so.sheet, units, so.number, so.count);
    const double rowH = (t1.y - t0.y) / static_cast<double>(rows.size());
    for (size_t i = 0; i < rows.size(); ++i) {
      const double ry = t1.y - static_cast<double>(i + 1) * rowH;
      if (i > 0)
        e.Line("TITLE", {t0.x, ry + rowH}, {t1.x, ry + rowH});
      e.Text("TITLE", {t0.x + 2.0, ry + 1.0}, rows[i].label, 3.5, false, 0.0);
      e.Text("TITLE", {t0.x + 34.0, ry + 1.0}, rows[i].value, 3.5, false, 0.0);
      if (rows[i].label2) {
        e.Text("TITLE", {t0.x + kTitleCell2LabelMM, ry + 1.0}, rows[i].label2,
               3.5, false, 0.0);
        e.Text("TITLE", {t0.x + kTitleCell2ValueMM, ry + 1.0}, rows[i].value2,
               3.5, false, 0.0);
      }
    }

    Out file;
    file.next = body.next;
    Header(file, chrome);
    file.C(0, "SECTION");
    file.C(2, "CLASSES");
    file.C(0, "ENDSEC");
    Tables(file, chrome);
    Blocks(file);
    file.C(0, "SECTION");
    file.C(2, "ENTITIES");
    file.s << body.s.str();
    file.C(0, "ENDSEC");
    Objects(file, chrome);
    file.C(0, "EOF");

    std::string text = file.s.str();
    const std::string seed = "$HANDSEED\n5\nFFFFF\n";
    if (const size_t at = text.find(seed); at != std::string::npos)
      text.replace(at, seed.size(),
                   "$HANDSEED\n5\n" + file.H(file.next) + "\n");
    std::ofstream f(path, std::ios::binary);
    if (!f) {
      if (error)
        *error = "cannot open file for writing: " + path;
      return false;
    }
    f << text;
    return true;
  } catch (const std::exception& ex) {
    if (error)
      *error = ex.what();
    return false;
  }
}

} // namespace DrawingExport
