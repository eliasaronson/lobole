// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteSheetMetal.h"
#include "remote/AnswerReadBack.h"
#include "remote/results/SheetMetalResults.h"

#include "core/Angles.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/SheetMetal.h"
#include "core/io/ExportDxf.h"
#include "core/sheet/Check.h"
#include "core/sheet/Unfold.h"
#include "ui/AppState.h"

#include <memory>
#include <optional>
#include <vector>

using nlohmann::json;

namespace remote {

// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc SheetMetalMethods[] = {
    {"set_sheet_metal_rules",
     "Declare the stock this part is cut from: the sheet-metal rules every "
     "flange reads. `material` + `gauge` fix the thickness (a gauge is a "
     "stocked designation - '16ga' or '1.5mm' - and differs BY MATERIAL: "
     "16ga steel is 1.519 mm and 16ga aluminum 1.291 mm). Everything else is "
     "derived from those two unless given: bend radius = what the "
     "material is recommended (6061-T6 1 t to 4 t, growing with the "
     "thickness; aluminum_5052_h32, the alloy for bent sheet, 1 t to "
     "1.5 t), K = the R/t band of the bend chart, relief = 1.5t wide by "
     "R+t deep. Omit them and a correction to the tables reaches this part; "
     "set them and they stay put. Each of those four takes `<key>_expr`, an "
     "expression of the part's variables (evaluated now, refused naming the "
     "key when it does not; a number alone unbinds), and a variable change "
     "rebuilds every bend. The thickness is the gauge's and takes none. "
     "`clear: true` makes it not a sheet part "
     "again. Rebuilds every sheet feature. get_sheet_metal_rules with no "
     "rules set lists the materials and gauges carried.",
     "bend_radius_mm?:number|string, bend_radius_mm_expr?:string, "
     "clear?:bool, gauge?:string, k_factor?:number|string, "
     "k_factor_expr?:string, material?:string, relief?:string, "
     "relief_depth_mm?:number|string, relief_depth_mm_expr?:string, "
     "relief_width_mm?:number|string, relief_width_mm_expr?:string",
     NeedsPart, remote::Returns<SetSheetRulesAnswer>()},
    {"get_sheet_metal_rules",
     "The part's sheet-metal rules, each derived field RESOLVED to the number "
     "a flange will use and labelled with where it came from, plus the "
     "materials and gauges this build carries. `rules` is null when the part "
     "is not sheet metal.",
     "part?:int|string", Deferrable | ReadOnly | BuildAware,
     remote::Returns<SheetRulesAnswer>()},
    {"check_sheet_metal",
     "Can a brake actually make this? Every finding names the element and the "
     "required-versus-actual number: a bend tighter than the material takes "
     "(re-checked here, because changing the gauge afterwards leaves every "
     "existing bend where it was), a wall too short to sit on the die, a bend "
     "line stopping inside a panel with nothing to relieve it, a hole near "
     "enough to a bend to draw into an oval. `not_checked` says what this "
     "build cannot answer, so a clean verdict is never mistaken for one.",
     "body?:int, part?:int|string", Deferrable | ReadOnly,
     remote::Returns<SheetCheckAnswer>()},
    {"list_bends",
     "Every bend of a sheet body, as DATA: its inside radius against the "
     "material's minimum (`below_minimum` is the DFM verdict, and a HEM is "
     "exempt because it is crushed flat rather than bent round a die), the "
     "angle, the K and where that K came from, the bend allowance once the "
     "part has been flattened, how far the bend runs along its axis, and the "
     "axis itself. `side` [x,y,z] adds `folds`: UP or DOWN as seen from that "
     "side, which is the only sense a bend has (sheet::FoldsToward) — omit it "
     "and no direction is claimed. The rules the part was built under come "
     "back beside them, so a bend audit is ONE call instead of three plus a "
     "drawing note's text.",
     "body?:int, part?:int|string, side?:number[3]", Deferrable | ReadOnly,
     remote::Returns<SheetBendsAnswer>()},
    {"export_dxf",
     "Write a sheet body's FLAT PATTERN to a DXF a shop can cut: R12 ASCII, "
     "millimetres ($INSUNITS 4), outline and holes on CUT, bend lines on "
     "BEND_UP / BEND_DOWN, dashed and red/blue the way nesting software "
     "expects — UP as seen from the side the first flange was picked on. "
     "Arcs stay arcs. The body must BE flat - activate the "
     "configuration that unsuppresses its FlatPattern first - because a "
     "folded part's silhouette is a picture of a part that cuts to nothing. "
     "`mark` is a string the machine ETCHES rather than cuts, written as a "
     "TEXT entity on a MARK layer and placed inside the blank: thirty flat "
     "blanks arrive at a welding table looking alike, and the one thing that "
     "tells them apart is the name the laser wrote while cutting them.",
     "body?:int, mark?:string, part?:int|string, path:string", NotInBatch,
     remote::Returns<DxfExportAnswer>()},
};

std::span<const MethodDoc> SheetMetalMethodDocs() { return SheetMetalMethods; }

namespace {

// The rules as an agent reads them back: what was stored, and next to it the
// number a flange will actually use. A caller that sees only `bend_radius: 0`
// cannot tell "unset" from "zero", and the resolved column is what makes the
// derivation inspectable rather than a surprise at the brake.
SheetRules RulesOf(const sheet::SheetMetalRules& r) {
  const double radius = r.EffectiveBendRadius();
  SheetRules out;
  out.material = r.material;
  out.gauge = r.gauge;
  out.thickness_mm = r.thickness;
  out.bend_radius_mm = radius;
  out.min_bend_radius_mm = sheet::MinBendRadius(r.material, r.thickness);
  out.bend_radius_source = r.bendRadius > 0.0 ? "set"
                           : radius > out.min_bend_radius_mm
                               ? "table:recommended"
                               : "table:minimum";
  out.k_factor = r.EffectiveKFactor(radius);
  out.k_factor_source = r.KSource(radius);
  out.relief = sheet::ReliefStyleName(r.reliefStyle);
  out.relief_width_mm = r.EffectiveReliefWidth();
  out.relief_depth_mm = r.EffectiveReliefDepth(radius);
  return out;
}

std::optional<std::string> ExprTextOf(const std::string& expr) {
  if (expr.empty())
    return std::nullopt;
  return expr;
}

// The same, with each text beside the number it drives
// (docs/sheetmetal/README.md#rules-that-are-expressions).
SheetRulesWithExprs RulesWithExprsOf(const sheet::SheetMetalRules& r) {
  const SheetRules b = RulesOf(r);
  SheetRulesWithExprs out;
  out.bend_radius_mm = b.bend_radius_mm;
  out.bend_radius_mm_expr = ExprTextOf(r.bendRadius.expr);
  out.k_factor_expr = ExprTextOf(r.kFactor.expr);
  out.relief_width_mm_expr = ExprTextOf(r.reliefWidth.expr);
  out.relief_depth_mm_expr = ExprTextOf(r.reliefDepth.expr);
  out.bend_radius_source = b.bend_radius_source;
  out.gauge = b.gauge;
  out.k_factor = b.k_factor;
  out.k_factor_source = b.k_factor_source;
  out.material = b.material;
  out.min_bend_radius_mm = b.min_bend_radius_mm;
  out.relief = b.relief;
  out.relief_depth_mm = b.relief_depth_mm;
  out.relief_width_mm = b.relief_width_mm;
  out.thickness_mm = b.thickness_mm;
  return out;
}

// Every material and its stocked designations — the list IS the scope, so a
// picker built from it cannot offer a row set_sheet_metal_rules would refuse.
// A material with no member in SheetStock is refused, not left out.
SheetStock StockOf() {
  SheetStock out;
  for (const sheet::Gauge& g : sheet::GaugeTable()) {
    std::vector<SheetGauge>* rows =
        g.material == "aluminum_6061_t6"    ? &out.aluminum_6061_t6
        : g.material == "aluminum_5052_h32" ? &out.aluminum_5052_h32
        : g.material == "steel"             ? &out.steel
        : g.material == "stainless_steel"   ? &out.stainless_steel
        : g.material == "brass"             ? &out.brass
        : g.material == "copper"            ? &out.copper
                                            : nullptr;
    if (rows == nullptr)
      throw std::logic_error("sheet material '" + g.material +
                             "' has no member in SheetStock "
                             "(src/remote/results/SheetMetalResults.h)");
    rows->push_back({g.designation, g.thickness});
  }
  return out;
}

// From the enum, not a literal list: a style added to one and not the other
// is a picker offering what the parser refuses, or the reverse.
std::vector<std::string> ReliefStyles() {
  std::vector<std::string> out;
  for (const sheet::ReliefStyle s :
       {sheet::ReliefStyle::None, sheet::ReliefStyle::Rectangular,
        sheet::ReliefStyle::Obround, sheet::ReliefStyle::Tear})
    out.push_back(sheet::ReliefStyleName(s));
  return out;
}

SheetCheckAnswer CheckOf(const sheet::CheckResult& r) {
  SheetCheckAnswer out;
  for (const sheet::Violation& v : r.violations) {
    SheetViolation& row = out.violations.emplace_back();
    row.kind = v.kind;
    row.message = v.message;
    row.actual_mm = v.actual;
    row.required_mm = v.required;
    if (v.bend != 0)
      row.bend = v.bend;
    if (!v.element.name.empty())
      row.element = SheetElement{v.element.featureId, v.element.name};
  }
  out.ok = r.violations.empty();
  out.bends_checked = r.bendsChecked;
  out.holes_checked = r.holesChecked;
  out.not_checked = r.notChecked;
  return out;
}

} // namespace

nlohmann::json readback::SheetStock() { return Answer(StockOf()); }

bool HandleSheetMetalRpc(ui::AppState& state, Document* doc,
                         const std::string& m, const RpcParams& p, json& out) {
  if (m == "set_sheet_metal_rules") {
    // The only one here that WRITES, and it writes to the tab you are on.
    Document& active = *doc;
    if (p.value("clear", false)) {
      const auto preDigest = BodyDigestJson(active);
      state.commands->Execute(
          std::make_unique<SetSheetMetalRulesCommand>(std::nullopt), active);
      SetSheetRulesAnswer answer; // rules null: not a sheet part any more
      SetRegen(answer, active, preDigest);
      out = remote::Answer(answer);
      return true;
    }
    // Start from what is already set, so changing only the relief style does
    // not silently clear the gauge.
    sheet::SheetMetalRules r;
    if (active.SheetMetal())
      r = *active.SheetMetal();
    if (p.contains("material"))
      r.material = p.at("material").get<std::string>();
    if (p.contains("gauge"))
      r.gauge = p.at("gauge").get<std::string>();
    if (r.material.empty() || r.gauge.empty()) {
      throw std::runtime_error(
          "set_sheet_metal_rules needs a material and a gauge - a flange "
          "cannot guess its own thickness. get_sheet_metal_rules lists what "
          "is stocked.");
    }
    // The gauge IS the thickness: resolving here (rather than storing a
    // number the caller supplies) is what stops a document claiming 16ga at
    // 1.2 mm.
    std::string why;
    const std::optional<double> t =
        sheet::LookupGauge(r.material, r.gauge, &why);
    if (!t)
      throw std::runtime_error(why);
    r.thickness = *t;
    // Each may be an expression of the part's variables, evaluated now and
    // refused naming the key when it does not; a number alone unbinds.
    const SymbolTable& symbols = active.Symbols();
    ExprParam(p, "bend_radius_mm", r.bendRadius, symbols);
    ExprParam(p, "k_factor", r.kFactor, symbols);
    if (p.contains("relief")) {
      const std::string v = p.at("relief").get<std::string>();
      if (!sheet::ReliefStyleFromString(v, r.reliefStyle)) {
        throw std::runtime_error(
            "unknown relief style '" + v +
            "' (expected one of: " + sheet::ReliefStyleList() + ")");
      }
    }
    ExprParam(p, "relief_width_mm", r.reliefWidth, symbols);
    ExprParam(p, "relief_depth_mm", r.reliefDepth, symbols);
    if (const std::string bad = sheet::Validate(r); !bad.empty())
      throw std::runtime_error(bad);

    const auto preDigest = BodyDigestJson(active);
    state.commands->Execute(std::make_unique<SetSheetMetalRulesCommand>(r),
                            active);
    SetSheetRulesAnswer answer;
    answer.rules = RulesWithExprsOf(*active.SheetMetal());
    SetRegen(answer, active, preDigest);
    out = remote::Answer(answer);
    return true;
  }

  if (m == "check_sheet_metal" || m == "export_dxf") {
    const Document& src = SubjectPart(state, doc, p);
    const std::vector<Body>& bodies = src.GetBodies();
    if (bodies.empty())
      throw std::runtime_error("this part has no bodies");
    const size_t idx = p.value("body", size_t{0});
    if (idx >= bodies.size())
      throw std::runtime_error("no body " + std::to_string(idx) +
                               " - this "
                               "part has " +
                               std::to_string(bodies.size()));
    const Body& target = bodies[idx];
    if (!src.SheetMetal())
      throw std::runtime_error(
          "this part has no sheet-metal rules, so there is nothing to check "
          "it against (set_sheet_metal_rules)");

    if (m == "export_dxf") {
      dxf::FlatDrawing drawing{target.shape, target.bends,
                               p.value("mark", std::string{})};
      const std::string why =
          dxf::WriteFlatPattern(drawing, p.at("path").get<std::string>());
      if (!why.empty())
        throw std::runtime_error(why);
      out = remote::Answer(DxfExportAnswer{p.at("path").get<std::string>(),
                                           target.bends.size(), drawing.mark});
      return true;
    }

    out = remote::Answer(CheckOf(sheet::Check(target, *src.SheetMetal())));
    return true;
  }

  if (m == "list_bends") {
    const Document& src = SubjectPart(state, doc, p);
    if (!src.SheetMetal())
      throw std::runtime_error(
          "this part has no sheet-metal rules, so it has no bends to list "
          "(set_sheet_metal_rules)");
    const std::vector<Body>& bodies = src.GetBodies();
    std::optional<size_t> only;
    if (p.contains("body")) {
      only = p.at("body").get<size_t>();
      if (*only >= bodies.size())
        throw std::runtime_error("no body " + std::to_string(*only) +
                                 " - this part has " +
                                 std::to_string(bodies.size()));
    }
    std::optional<glm::dvec3> side;
    if (p.contains("side")) {
      const auto& v = p.at("side");
      if (!v.is_array() || v.size() != 3)
        throw std::runtime_error("side is a direction [x, y, z]");
      side = glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    }
    const sheet::SheetMetalRules& rules = *src.SheetMetal();
    const double minimum =
        sheet::MinBendRadius(rules.material, rules.thickness);
    SheetBendsAnswer answer;
    int index = 0;
    for (size_t b = 0; b < bodies.size(); b++) {
      if (only && b != *only)
        continue;
      if (bodies[b].reference)
        continue;
      for (const BendRegion& bend : bodies[b].bends) {
        SheetBend& row = answer.bends.emplace_back();
        row.index = ++index;
        row.body = static_cast<int>(b);
        row.feature_id = bend.featureId;
        row.angle_deg = angles::ToDegrees(bend.angle);
        row.radius_mm = bend.radius;
        row.min_radius_mm = minimum;
        // A hem is crushed flat, not bent round a die: its radius is the gap
        // its return leaves and is MEANT to be under what the material takes.
        row.crushed = bend.crushed;
        row.below_minimum = !bend.crushed && bend.radius < minimum - 1e-9;
        row.width_mm = bend.width;
        row.k_factor = bend.kFactor;
        row.k_source = bend.kSource;
        row.flat = bend.flat;
        row.axis = Xyz(bend.axisDir);
        row.axis_origin = Xyz(bend.axisOrigin);
        // Only once the part has been laid flat: the allowance is what the
        // unfolder worked out, not something the fold recorded.
        if (bend.allowance > 0.0)
          row.allowance_mm = bend.allowance;
        if (side) {
          remote::Nullable<std::string>& folds = row.folds.emplace();
          if (sheet::SquareTo(bend, *side))
            folds =
                std::string(sheet::FoldsToward(bend, *side) ? "up" : "down");
          // else null: not square to that side, no answer to give
        }
      }
    }
    answer.count = index;
    answer.rules = RulesOf(rules);
    out = remote::Answer(answer);
    return true;
  }

  if (m == "get_sheet_metal_rules") {
    // Read-only, so it answers about any part rather than only the active tab
    // (docs/scripting/rpc.md#reads-name-their-part).
    const Document& src = SubjectPart(state, doc, p);
    SheetRulesAnswer answer;
    if (src.SheetMetal())
      answer.rules = RulesWithExprsOf(*src.SheetMetal());
    answer.stock = StockOf();
    answer.relief_styles = ReliefStyles();
    out = remote::Answer(answer);
    return true;
  }

  return false;
}

} // namespace remote
