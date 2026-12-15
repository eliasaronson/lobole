// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/drawing/DrawingDocument.h"

#include "core/Angles.h"
#include "core/Conventions.h"

#include <algorithm>
#include <cctype>
#include <cstdio>

DrawingDocument::DrawingDocument() {
  Sheet first;
  first.id = m_nextSheetId++;
  first.name = "Sheet 1";
  m_sheets.push_back(std::move(first));
}

Sheet* DrawingDocument::FindSheet(uint64_t id) {
  for (Sheet& s : m_sheets)
    if (s.id == id)
      return &s;
  return nullptr;
}

const Sheet* DrawingDocument::FindSheet(uint64_t id) const {
  for (const Sheet& s : m_sheets)
    if (s.id == id)
      return &s;
  return nullptr;
}

int DrawingDocument::SheetIndex(uint64_t id) const {
  for (size_t i = 0; i < m_sheets.size(); ++i)
    if (m_sheets[i].id == id)
      return static_cast<int>(i);
  return -1;
}

const Sheet* DrawingDocument::SheetNamed(const std::string& nameOrId) const {
  for (const Sheet& s : m_sheets)
    if (s.name == nameOrId)
      return &s;
  if (!nameOrId.empty() &&
      std::all_of(nameOrId.begin(), nameOrId.end(),
                  [](unsigned char c) { return std::isdigit(c); })) {
    try {
      return FindSheet(std::stoull(nameOrId));
    } catch (const std::exception&) {
      return nullptr; // out of range: no sheet has that id
    }
  }
  return nullptr;
}

std::string DrawingDocument::SheetList() const {
  std::string out;
  for (const Sheet& s : m_sheets) {
    if (!out.empty())
      out += ", ";
    out += "'" + s.name + "' (" + std::to_string(s.id) + ")";
  }
  return out;
}

uint64_t DrawingDocument::ActiveSheetId() const {
  if (FindSheet(m_activeSheet))
    return m_activeSheet;
  return m_sheets.front().id; // a drawing always has a sheet
}

bool DrawingDocument::SetActiveSheet(uint64_t id) {
  if (!FindSheet(id))
    return false;
  m_activeSheet = id;
  return true;
}

std::string
DrawingDocument::WhySheetNameRefused(uint64_t id,
                                     const std::string& name) const {
  if (name.find_first_not_of(" \t") == std::string::npos)
    return "a sheet's name cannot be blank";
  for (const Sheet& s : m_sheets)
    if (s.id != id && s.name == name)
      return "this drawing already has a sheet named '" + name +
             "' (its sheets: " + SheetList() + ")";
  return {};
}

std::string DrawingDocument::AddSheet(Sheet sheet, int index, uint64_t* idOut) {
  if (sheet.name.empty())
    for (size_t n = m_sheets.size() + 1;; ++n) {
      const std::string name = "Sheet " + std::to_string(n);
      if (WhySheetNameRefused(0, name).empty()) {
        sheet.name = name;
        break;
      }
    }
  if (std::string why = WhySheetNameRefused(0, sheet.name); !why.empty())
    return why;
  if (index < 0)
    index = SheetIndex(ActiveSheetId()) + 1;
  index = std::clamp(index, 0, static_cast<int>(m_sheets.size()));
  sheet.id = m_nextSheetId++;
  m_sheets.insert(m_sheets.begin() + index, std::move(sheet));
  if (idOut)
    *idOut = m_sheets[index].id;
  BumpVersion();
  return {};
}

std::string DrawingDocument::RemoveSheet(uint64_t id) {
  const int index = SheetIndex(id);
  if (index < 0)
    return "no sheet " + std::to_string(id) + " (its sheets: " + SheetList() +
           ")";
  if (m_sheets.size() == 1)
    return "a drawing keeps at least one sheet; '" + m_sheets[0].name +
           "' is its last";
  std::vector<uint64_t> gone;
  for (const DrawingView& v : m_views)
    if (v.sheetId == id)
      gone.push_back(v.id);
  std::erase_if(m_notes, [&](const DrawingNote& n) {
    return SheetOf(n) == id ||
           (n.viewId != 0 &&
            std::find(gone.begin(), gone.end(), n.viewId) != gone.end());
  });
  for (uint64_t v : gone)
    RemoveView(v);
  m_sheets.erase(m_sheets.begin() + index);
  BumpVersion();
  return {};
}

std::string DrawingDocument::MoveSheet(uint64_t id, int index) {
  const int from = SheetIndex(id);
  if (from < 0)
    return "no sheet " + std::to_string(id) + " (its sheets: " + SheetList() +
           ")";
  index = std::clamp(index, 0, static_cast<int>(m_sheets.size()) - 1);
  if (index == from)
    return {};
  Sheet s = std::move(m_sheets[from]);
  m_sheets.erase(m_sheets.begin() + from);
  m_sheets.insert(m_sheets.begin() + index, std::move(s));
  BumpVersion();
  return {};
}

std::string DrawingDocument::RenameSheet(uint64_t id, const std::string& name) {
  Sheet* s = FindSheet(id);
  if (!s)
    return "no sheet " + std::to_string(id) + " (its sheets: " + SheetList() +
           ")";
  if (std::string why = WhySheetNameRefused(id, name); !why.empty())
    return why;
  if (s->name != name) {
    s->name = name;
    BumpVersion();
  }
  return {};
}

std::string DrawingDocument::MoveViewToSheet(uint64_t viewId,
                                             uint64_t sheetId) {
  DrawingView* view = FindView(viewId);
  if (!view)
    return "no view " + std::to_string(viewId);
  if (!FindSheet(sheetId))
    return "no sheet " + std::to_string(sheetId) +
           " (its sheets: " + SheetList() + ")";
  if (view->baseViewId != 0) {
    const DrawingView* base = FindView(view->baseViewId);
    return "view '" + view->name + "' is folded from '" +
           (base ? base->name : std::to_string(view->baseViewId)) +
           "' and stays aligned to it: move '" +
           (base ? base->name : std::string("its base")) + "' instead";
  }
  // The view and everything folded from it, transitively.
  std::vector<uint64_t> family{viewId};
  for (size_t i = 0; i < family.size(); ++i)
    for (const DrawingView& v : m_views)
      if (v.baseViewId == family[i])
        family.push_back(v.id);
  bool moved = false;
  for (DrawingView& v : m_views)
    if (std::find(family.begin(), family.end(), v.id) != family.end() &&
        v.sheetId != sheetId) {
      v.sheetId = sheetId;
      moved = true;
    }
  if (moved)
    BumpVersion();
  return {};
}

uint64_t DrawingDocument::SheetOf(const DrawingNote& note) const {
  if (note.viewId == 0)
    return note.sheetId;
  const DrawingView* v = FindView(note.viewId);
  return v ? v->sheetId : 0;
}

uint64_t DrawingDocument::SheetOf(const DrawingDim& dim) const {
  const DrawingView* v = FindView(dim.viewId);
  return v ? v->sheetId : 0;
}

uint64_t DrawingDocument::AddView(DrawingView view) {
  view.id = m_nextId++;
  if (view.sheetId == 0)
    view.sheetId = ActiveSheetId();
  m_views.push_back(std::move(view));
  BumpVersion();
  return m_views.back().id;
}

bool DrawingDocument::RemoveView(uint64_t id) {
  const auto it =
      std::find_if(m_views.begin(), m_views.end(),
                   [id](const DrawingView& v) { return v.id == id; });
  if (it == m_views.end())
    return false;
  m_views.erase(it);
  m_projections.erase(id);
  // A dimension whose view is gone has nothing to measure — drop it too.
  m_dims.erase(
      std::remove_if(m_dims.begin(), m_dims.end(),
                     [id](const DrawingDim& d) { return d.viewId == id; }),
      m_dims.end());
  BumpVersion();
  return true;
}

DrawingView* DrawingDocument::FindView(uint64_t id) {
  const auto it =
      std::find_if(m_views.begin(), m_views.end(),
                   [id](const DrawingView& v) { return v.id == id; });
  return it == m_views.end() ? nullptr : &*it;
}

const DrawingView* DrawingDocument::FindView(uint64_t id) const {
  const auto it =
      std::find_if(m_views.begin(), m_views.end(),
                   [id](const DrawingView& v) { return v.id == id; });
  return it == m_views.end() ? nullptr : &*it;
}

uint64_t DrawingDocument::AddDim(DrawingDim dim) {
  dim.id = m_nextId++;
  m_dims.push_back(std::move(dim));
  BumpVersion();
  return m_dims.back().id;
}

bool DrawingDocument::RemoveDim(uint64_t id) {
  const auto it =
      std::find_if(m_dims.begin(), m_dims.end(),
                   [id](const DrawingDim& d) { return d.id == id; });
  if (it == m_dims.end())
    return false;
  m_dims.erase(it);
  BumpVersion();
  return true;
}

uint64_t DrawingDocument::AddNote(DrawingNote note) {
  note.id = m_nextId++;
  if (note.viewId == 0 && note.sheetId == 0)
    note.sheetId = ActiveSheetId();
  m_notes.push_back(std::move(note));
  BumpVersion();
  return m_notes.back().id;
}

bool DrawingDocument::RemoveNote(uint64_t id) {
  const auto it =
      std::find_if(m_notes.begin(), m_notes.end(),
                   [id](const DrawingNote& n) { return n.id == id; });
  if (it == m_notes.end())
    return false;
  m_notes.erase(it);
  BumpVersion();
  return true;
}

DrawingDim* DrawingDocument::FindDim(uint64_t id) {
  const auto it =
      std::find_if(m_dims.begin(), m_dims.end(),
                   [id](const DrawingDim& d) { return d.id == id; });
  return it == m_dims.end() ? nullptr : &*it;
}

const DrawingDim* DrawingDocument::FindDim(uint64_t id) const {
  const auto it =
      std::find_if(m_dims.begin(), m_dims.end(),
                   [id](const DrawingDim& d) { return d.id == id; });
  return it == m_dims.end() ? nullptr : &*it;
}

glm::dvec2 SheetExtentMM(SheetSize size) {
  switch (size) {
  case SheetSize::A4:
    return {210.0, 297.0};
  case SheetSize::A3:
    return {297.0, 420.0};
  case SheetSize::A2:
    return {420.0, 594.0};
  case SheetSize::A1:
    return {594.0, 841.0};
  case SheetSize::A0:
    return {841.0, 1189.0};
  case SheetSize::Letter:
    return {215.9, 279.4};
  }
  return {210.0, 297.0};
}

SheetChrome ChromeOf(const Sheet& sheet) {
  SheetChrome c;
  const glm::dvec2 portrait = SheetExtentMM(sheet.size);
  c.extent = sheet.landscape ? glm::dvec2{portrait.y, portrait.x} : portrait;
  c.borderMin = {c.margin, c.margin};
  c.borderMax = c.extent - glm::dvec2{c.margin, c.margin};
  const double tbW = std::min(kTitleBlockWidthMM, c.extent.x - 2.0 * c.margin);
  c.titleBlockMin = {c.extent.x - c.margin - tbW, c.margin};
  c.titleBlockMax = c.titleBlockMin + glm::dvec2{tbW, kTitleBlockHeightMM};
  return c;
}

// Which way each NAMED view looks. Routed through conv::kNamedViews — the
// same table as the view.* commands, the `view` RPC and the view cube — so
// a drawing's "front" IS the front the rest of the app shows.
//
// History: this function used to be its own hand-written Z-up table, which
// was the usual CAD convention and wrong for this app: every "front" view
// was really the top. The HLR tests missed it because they pass direction/up
// vectors in by hand and never go through a named orientation. Found by
// making a drawing of a plate and noticing the front view was 80x60 when
// the plate is 80 wide and 8 thick. Deriving from the one table is the fix
// for the CLASS of bug, not just the instance.
void OrientationAxes(ViewOrientation o, glm::dvec3& viewDir, glm::dvec3& up) {
  const conv::NamedView* v = conv::FindView(ViewOrientationToString(o));
  // Every ViewOrientation spelling is a named view; the gate in
  // tests/test_world_up.cpp checks the enum round-trips through the table.
  viewDir = -v->toCamera;
  up = v->up;
}

bool IsProjRefExtreme(const std::string& s) {
  return s.empty() || s == "left" || s == "right" || s == "top" ||
         s == "bottom";
}

void ViewAxes(const DrawingView& view, glm::dvec3& viewDir, glm::dvec3& up) {
  OrientationAxes(view.orientation, viewDir, up);
  if (view.rotationDeg == 0.0)
    return;
  // The picture turns counter-clockwise by t, so the world vector drawn
  // upward turns clockwise: up' = up cos t + right sin t (sheet x is right).
  const double t = angles::ToRadians(view.rotationDeg);
  const glm::dvec3 right = glm::normalize(glm::cross(viewDir, up));
  up = glm::normalize(up * std::cos(t) + right * std::sin(t));
}

const char* SheetSizeToString(SheetSize size) {
  switch (size) {
  case SheetSize::A4:
    return "a4";
  case SheetSize::A3:
    return "a3";
  case SheetSize::A2:
    return "a2";
  case SheetSize::A1:
    return "a1";
  case SheetSize::A0:
    return "a0";
  case SheetSize::Letter:
    return "letter";
  }
  return "a4";
}

bool SheetSizeFromString(const std::string& sIn, SheetSize& out) {
  std::string s = sIn; // case-insensitive: "A3" and "a3" both mean A3
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  if (s == "a4")
    out = SheetSize::A4;
  else if (s == "a3")
    out = SheetSize::A3;
  else if (s == "a2")
    out = SheetSize::A2;
  else if (s == "a1")
    out = SheetSize::A1;
  else if (s == "a0")
    out = SheetSize::A0;
  else if (s == "letter")
    out = SheetSize::Letter;
  else
    return false;
  return true;
}

const char* ViewOrientationToString(ViewOrientation o) {
  switch (o) {
  case ViewOrientation::Front:
    return "front";
  case ViewOrientation::Back:
    return "back";
  case ViewOrientation::Left:
    return "left";
  case ViewOrientation::Right:
    return "right";
  case ViewOrientation::Top:
    return "top";
  case ViewOrientation::Bottom:
    return "bottom";
  case ViewOrientation::Iso:
    return "iso";
  }
  return "front";
}

bool ViewOrientationFromString(const std::string& s, ViewOrientation& out) {
  if (s == "front")
    out = ViewOrientation::Front;
  else if (s == "back")
    out = ViewOrientation::Back;
  else if (s == "left")
    out = ViewOrientation::Left;
  else if (s == "right")
    out = ViewOrientation::Right;
  else if (s == "top")
    out = ViewOrientation::Top;
  else if (s == "bottom")
    out = ViewOrientation::Bottom;
  else if (s == "iso")
    out = ViewOrientation::Iso;
  else
    return false;
  return true;
}

const char* NoteTableToString(NoteTable t) {
  switch (t) {
  case NoteTable::None:
    return "none";
  case NoteTable::Bends:
    return "bends";
  case NoteTable::Bom:
    return "bom";
  case NoteTable::Wires:
    return "wires";
  case NoteTable::Spools:
    return "spools";
  }
  return "none";
}

bool NoteTableFromString(const std::string& s, NoteTable& out) {
  if (s == "none")
    out = NoteTable::None;
  else if (s == "bends")
    out = NoteTable::Bends;
  else if (s == "bom")
    out = NoteTable::Bom;
  else if (s == "wires")
    out = NoteTable::Wires;
  else if (s == "spools")
    out = NoteTable::Spools;
  else
    return false;
  return true;
}

std::string UnknownNoteTable(const std::string& given) {
  return "unknown note table '" + given +
         "' (expected one of: none, bends, bom, wires, spools)";
}

const char* NoteStyleToString(NoteStyle s) {
  switch (s) {
  case NoteStyle::Text:
    return "text";
  case NoteStyle::Balloon:
    return "balloon";
  case NoteStyle::Datum:
    return "datum";
  case NoteStyle::Fcf:
    return "fcf";
  case NoteStyle::Weld:
    return "weld";
  }
  return "text";
}

bool NoteStyleFromString(const std::string& s, NoteStyle& out) {
  if (s == "text")
    out = NoteStyle::Text;
  else if (s == "balloon")
    out = NoteStyle::Balloon;
  else if (s == "datum")
    out = NoteStyle::Datum;
  else if (s == "fcf")
    out = NoteStyle::Fcf;
  else if (s == "weld")
    out = NoteStyle::Weld;
  else
    return false;
  return true;
}

std::string UnknownNoteStyle(const std::string& given) {
  return "unknown note style '" + given +
         "' (expected one of: text, balloon, datum, fcf, weld)";
}

namespace {

// One table: the name on the wire, the symbol, and what it may carry
// (ISO 1101 Table 2 and its clauses on datums and zones). Form tolerances
// take no datum; orientation, coaxiality, symmetry and runout need one;
// position and profile may stand alone. A Ø zone is meaningful where the
// toleranced feature can be an axis; a material modifier where it can be a
// feature of size.
struct SymbolRow {
  const char* name;
  GeoSymbol symbol;
  GeoSymbolRule rule;
};
using D = GeoSymbolRule::Datums;
constexpr SymbolRow kSymbols[] = {
    {"straightness", GeoSymbol::Straightness, {D::None, true, true}},
    {"flatness", GeoSymbol::Flatness, {D::None, false, false}},
    {"circularity", GeoSymbol::Circularity, {D::None, false, false}},
    {"cylindricity", GeoSymbol::Cylindricity, {D::None, false, false}},
    {"profile_line", GeoSymbol::ProfileLine, {D::Optional, false, false}},
    {"profile_surface", GeoSymbol::ProfileSurface, {D::Optional, false, false}},
    {"parallelism", GeoSymbol::Parallelism, {D::Required, true, true}},
    {"perpendicularity",
     GeoSymbol::Perpendicularity,
     {D::Required, true, true}},
    {"angularity", GeoSymbol::Angularity, {D::Required, true, true}},
    {"position", GeoSymbol::Position, {D::Optional, true, true}},
    {"coaxiality", GeoSymbol::Coaxiality, {D::Required, true, true}},
    {"symmetry", GeoSymbol::Symmetry, {D::Required, false, true}},
    {"circular_runout", GeoSymbol::CircularRunout, {D::Required, false, false}},
    {"total_runout", GeoSymbol::TotalRunout, {D::Required, false, false}},
};

std::string SymbolNames() {
  std::string out;
  for (const SymbolRow& r : kSymbols)
    out += (out.empty() ? "" : ", ") + std::string(r.name);
  return out;
}

} // namespace

const char* GeoSymbolToString(GeoSymbol s) {
  for (const SymbolRow& r : kSymbols)
    if (r.symbol == s)
      return r.name;
  return "position";
}

bool GeoSymbolFromString(const std::string& s, GeoSymbol& out) {
  for (const SymbolRow& r : kSymbols)
    if (s == r.name) {
      out = r.symbol;
      return true;
    }
  return false;
}

std::string UnknownGeoSymbol(const std::string& given) {
  return "unknown tolerance symbol '" + given +
         "' (expected one of: " + SymbolNames() + ")";
}

GeoSymbolRule GeoSymbolRules(GeoSymbol s) {
  for (const SymbolRow& r : kSymbols)
    if (r.symbol == s)
      return r.rule;
  return {};
}

const char* MaterialModifierToString(MaterialModifier m) {
  switch (m) {
  case MaterialModifier::None:
    return "none";
  case MaterialModifier::Mmc:
    return "mmc";
  case MaterialModifier::Lmc:
    return "lmc";
  }
  return "none";
}

bool MaterialModifierFromString(const std::string& s, MaterialModifier& out) {
  if (s == "none" || s.empty())
    out = MaterialModifier::None;
  else if (s == "mmc" || s == "M")
    out = MaterialModifier::Mmc;
  else if (s == "lmc" || s == "L")
    out = MaterialModifier::Lmc;
  else
    return false;
  return true;
}

std::string UnknownMaterialModifier(const std::string& given) {
  return "unknown material modifier '" + given +
         "' (expected one of: none, mmc (M), lmc (L))";
}

std::string ValidateDatumLetter(const std::string& letter) {
  if (letter.size() != 1 || letter[0] < 'A' || letter[0] > 'Z')
    return "a datum is named by one capital letter, A to Z; got '" + letter +
           "'";
  if (letter == "I" || letter == "O" || letter == "Q")
    return "datum letters leave out I, O and Q (ISO 5459: they read as 1, 0 "
           "and 0); got '" +
           letter + "'";
  return {};
}

std::string ValidateFcf(const FeatureControlFrame& f) {
  const GeoSymbolRule rule = GeoSymbolRules(f.symbol);
  const std::string name = GeoSymbolToString(f.symbol);
  if (!(f.tolerance > 0.0))
    return "a " + name + " tolerance is a zone wider than zero";
  if (f.datums.size() > 3)
    return "a frame names at most three datums (primary, secondary, "
           "tertiary); got " +
           std::to_string(f.datums.size());
  if (rule.datums == GeoSymbolRule::Datums::None && !f.datums.empty())
    return name +
           " is a form tolerance: it is measured against its own feature "
           "and takes no datum";
  if (rule.datums == GeoSymbolRule::Datums::Required && f.datums.empty())
    return name + " is measured from a datum: name one in `datums`";
  for (size_t i = 0; i < f.datums.size(); ++i) {
    if (const std::string why = ValidateDatumLetter(f.datums[i]); !why.empty())
      return why;
    for (size_t j = 0; j < i; ++j)
      if (f.datums[j] == f.datums[i])
        return "datum " + f.datums[i] + " is named twice in one frame";
  }
  if (f.diameterZone && !rule.diameterZone)
    return name + " has no cylindrical zone, so no Ø";
  if (f.modifier != MaterialModifier::None && !rule.modifier)
    return name + " takes no material modifier (M or L): its feature is not "
                  "a size";
  return {};
}

const char* DrawingDimKindToString(DrawingDimKind k) {
  switch (k) {
  case DrawingDimKind::Distance:
    return "distance";
  case DrawingDimKind::DistanceX:
    return "distance_x";
  case DrawingDimKind::DistanceY:
    return "distance_y";
  case DrawingDimKind::Radius:
    return "radius";
  case DrawingDimKind::Diameter:
    return "diameter";
  case DrawingDimKind::Angle:
    return "angle";
  case DrawingDimKind::HoleCallout:
    return "hole_callout";
  case DrawingDimKind::PatternCallout:
    return "pattern_callout";
  case DrawingDimKind::FastenerCallout:
    return "fastener_callout";
  }
  return "distance";
}

bool DrawingDimKindFromString(const std::string& s, DrawingDimKind& out) {
  if (s == "distance")
    out = DrawingDimKind::Distance;
  else if (s == "distance_x")
    out = DrawingDimKind::DistanceX;
  else if (s == "distance_y")
    out = DrawingDimKind::DistanceY;
  else if (s == "radius")
    out = DrawingDimKind::Radius;
  else if (s == "diameter")
    out = DrawingDimKind::Diameter;
  else if (s == "angle")
    out = DrawingDimKind::Angle;
  else if (s == "hole_callout") // v53
    out = DrawingDimKind::HoleCallout;
  else if (s == "pattern_callout") // v53
    out = DrawingDimKind::PatternCallout;
  else if (s == "fastener_callout") // v70
    out = DrawingDimKind::FastenerCallout;
  else
    return false;
  return true;
}

std::vector<const char*> DrawingDimKindNames() {
  return {"distance",     "distance_x",      "distance_y",
          "radius",       "diameter",        "angle",
          "hole_callout", "pattern_callout", "fastener_callout"};
}

// ---- Numbers that are expressions -----------------------------------------
// (docs/drawings/README.md#numbers-that-are-expressions)

namespace drawing {

void VisitViewExprs(DrawingView& v, const ExprVisitor& visit) {
  visit(ExprSlot(v.scale, ExprQuantity::Other, "scale"));
  for (int k = 0; k < 2; k++)
    visit(ExprSlot(v.positionExpr[static_cast<size_t>(k)], v.position[k],
                   ExprQuantity::Length, "position/" + std::to_string(k)));
  visit(ExprSlot(v.rotationDeg, ExprQuantity::Angle, "rotation_deg"));
  if (v.section.on)
    VisitVec3Exprs(visit, v.section.point, v.section.pointExpr,
                   ExprQuantity::Length, "section/point");
  if (v.detail.on) {
    VisitVec3Exprs(visit, v.detail.center, v.detail.centerExpr,
                   ExprQuantity::Length, "detail/center");
    visit(ExprSlot(v.detail.radius, ExprQuantity::Length, "detail/radius_mm"));
  }
}

void VisitNoteExprs(DrawingNote& n, const ExprVisitor& visit) {
  if (n.style == NoteStyle::Fcf)
    visit(ExprSlot(n.fcf.tolerance, ExprQuantity::Length, "fcf/tolerance_mm"));
}

} // namespace drawing

void DrawingDocument::VisitExprs(
    const std::function<void(const std::string& owner, const ExprSlot&)>&
        visit) {
  for (size_t i = 0; i < m_views.size(); i++) {
    DrawingView& v = m_views[i];
    const std::string owner =
        "view " + (v.name.empty() ? std::to_string(v.id) : "'" + v.name + "'");
    const std::string at = "views/" + std::to_string(i) + "/";
    drawing::VisitViewExprs(v, [&](const ExprSlot& slot) {
      visit(owner, slot.WithPath(at + slot.Path()));
    });
  }
  for (size_t i = 0; i < m_notes.size(); i++) {
    DrawingNote& n = m_notes[i];
    const std::string owner = "note " + std::to_string(n.id);
    const std::string at = "notes/" + std::to_string(i) + "/";
    drawing::VisitNoteExprs(n, [&](const ExprSlot& slot) {
      visit(owner, slot.WithPath(at + slot.Path()));
    });
  }
}

namespace drawing {

namespace {

std::string Num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%g", v);
  return b;
}

// What a number must be once evaluated; empty when it stands. The RPC
// refuses the same where it takes them.
std::string Refusal(const ExprSlot& slot) {
  const std::string& path = slot.Path();
  const double v = slot.Value();
  if (path.ends_with("/scale") && !(v > 0.0))
    return "a view's scale must be above 0";
  if (path.ends_with("detail/radius_mm") && !(v > 0.0))
    return "a detail's radius must be above 0";
  if (path.ends_with("fcf/tolerance_mm") && v < 0.0)
    return "a tolerance zone is not below 0";
  return {};
}

uint64_t IdOf(DrawingDocument& doc, const std::string& owner) {
  for (const DrawingView& v : doc.GetViews())
    if (owner ==
        "view " + (v.name.empty() ? std::to_string(v.id) : "'" + v.name + "'"))
      return v.id;
  for (const DrawingNote& n : doc.GetNotes())
    if (owner == "note " + std::to_string(n.id))
      return n.id;
  return 0;
}

} // namespace

bool EvaluateExprs(DrawingDocument& doc, const SymbolTable& symbols) {
  std::vector<double> before;
  doc.VisitExprs([&](const std::string&, const ExprSlot& s) {
    before.push_back(s.Value());
  });
  std::vector<DrawingExprProblem> problems;
  const auto note = [&](const std::string& owner, std::string why) {
    for (const DrawingExprProblem& p : problems)
      if (p.owner == owner)
        return;
    problems.push_back({owner, IdOf(doc, owner), std::move(why)});
  };
  doc.VisitExprs([&](const std::string& owner, const ExprSlot& slot) {
    if (!slot.Bound())
      return;
    std::string why;
    if (!EvaluateSlot(slot, symbols, &why))
      note(owner, slot.Path() + "_expr '" + slot.Expr() + "': " + why);
    else if (std::string r = Refusal(slot); !r.empty())
      note(owner, slot.Path() + "_expr '" + slot.Expr() + "' comes out " +
                      Num(slot.Value()) + ": " + r);
  });
  size_t i = 0;
  bool moved = false;
  doc.VisitExprs([&](const std::string& owner, const ExprSlot& slot) {
    const double was = before[i++];
    for (const DrawingExprProblem& p : problems)
      if (p.owner == owner) {
        (void)slot.Set(was);
        return;
      }
    moved = moved || slot.Value() != was;
  });
  const bool problemsChanged = [&] {
    const auto& old = doc.ExprProblems();
    if (old.size() != problems.size())
      return true;
    for (size_t k = 0; k < old.size(); k++)
      if (old[k].owner != problems[k].owner ||
          old[k].error != problems[k].error)
        return true;
    return false;
  }();
  doc.SetExprProblems(std::move(problems));
  if (moved)
    doc.BumpVersion();
  return moved || problemsChanged;
}

} // namespace drawing
