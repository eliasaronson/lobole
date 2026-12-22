// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/Serialization.h"
#include "core/PartSource.h"
#include "core/PatternMate.h" // IsPatternMate (BoltedFromNames)
#include "core/drawing/ViewProjection.h"
#include "core/features/ImportFeature.h"
#include "core/io/DrawingFingerprint.h"
#include "core/io/SerializePrintSettings.h"

#include "core/MotionStudy.h"
#include "core/Requirements.h"
#include "core/io/GeometryCache.h"
#include "core/io/SerializationInternal.h"

#include "common/Logger.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SweepFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/fem/FemSolver.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <set>

using nlohmann::json;

namespace DocumentIO {

namespace {

// A route bundled with a route the assembly does not have is refused
// (v293, docs/assemblies/routing.md#routes-keep-clear-of-each-other):
// remove_route takes its id out of the others' lists. `files` are the
// routes' own files by id, in a directory: the refusal names the route's, and
// the index whose list the named one is missing from. In a single file the
// caller's FileContext names it.
void CheckRouteBundles(const std::vector<Route>& routes,
                       const std::map<uint64_t, std::string>* files = nullptr) {
  for (const Route& r : routes)
    for (const uint64_t b : r.bundledWith)
      if (std::none_of(routes.begin(), routes.end(),
                       [b](const Route& x) { return x.id == b; })) {
        const std::string why =
            "route " + std::to_string(r.id) + ": `bundled_with` names route " +
            std::to_string(b) + ", which the assembly does not have";
        if (files != nullptr)
          readctx::Refuse(why + " (index.json `routes` does not list it)",
                          files->at(r.id));
        throw std::runtime_error(why);
      }
}

// Path classification (F3): a project folder name (`.lob`, or the old
// `.dsgn`) or an existing directory is the directory format; picking the
// index.json inside one opens the project.
bool IsDirFormatPath(const std::string& path) {
  if (IsProjectFolderName(path))
    return true;
  std::error_code ec;
  return std::filesystem::is_directory(path, ec);
}

std::string NormalizeProjectPath(const std::string& path) {
  const std::filesystem::path p(path);
  if (p.filename() == "index.json" &&
      IsProjectFolderName(p.parent_path().string()))
    return p.parent_path().string();
  return path;
}

// "DatumPlane" -> "datum-plane": readable feature filenames. The stable id
// prefix is the identity; this suffix is cosmetic.
std::string KebabType(const std::string& type) {
  std::string out;
  for (char c : type) {
    if (std::isupper(static_cast<unsigned char>(c))) {
      if (!out.empty())
        out += '-';
      out += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    } else {
      out += c;
    }
  }
  return out;
}

// Display units off an envelope (v64). Absent = the default, which is what
// every document written before v64 means. An unknown STRING is refused, not
// substituted: a file that says "inch" and loads as millimetres is wrong in
// every dimension it shows and looks perfectly fine (CLAUDE.md).
units::System UnitsFromEnvelope(const json& j) {
  units::System sys;
  if (!j.contains("units"))
    return sys;
  const json u = j.at("units");
  readctx::RefuseUnknownKeys(u, {"length", "mass", "angle"}, "units");
  const auto refuse = [](const std::string& what, const std::string& got,
                         const std::vector<const char*>& accepted) {
    std::string list;
    for (const char* a : accepted)
      list += (list.empty() ? "" : ", ") + std::string(a);
    throw std::runtime_error("unknown " + what + " unit '" + got +
                             "' (expected one of: " + list + ")");
  };
  if (u.contains("length")) {
    const std::string v = u.at("length").get<std::string>();
    if (!units::LengthFromString(v, sys.length))
      refuse("length", v, units::LengthNames());
  }
  if (u.contains("mass")) {
    const std::string v = u.at("mass").get<std::string>();
    if (!units::MassFromString(v, sys.mass))
      refuse("mass", v, units::MassNames());
  }
  if (u.contains("angle")) {
    const std::string v = u.at("angle").get<std::string>();
    if (!units::AngleFromString(v, sys.angle))
      refuse("angle", v, units::AngleNames());
  }
  return sys;
}

// The sheet-metal rules off an envelope (v108). Absent = not a sheet part,
// which is what every document written before v108 means. An unknown relief
// style is REFUSED rather than read as rectangular: a relief that is quietly
// the wrong shape is a corner that cracks at the brake, and the document
// loads looking perfect.
std::optional<sheet::SheetMetalRules> SheetMetalFromEnvelope(const json& j) {
  if (!j.contains("sheet_metal"))
    return std::nullopt;
  const json m = j.at("sheet_metal");
  readctx::RefuseUnknownKeys(m,
                             {"material", "gauge", "thickness", "bend_radius",
                              "bend_radius_expr", "k_factor", "k_factor_expr",
                              "relief", "relief_width", "relief_width_expr",
                              "relief_depth", "relief_depth_expr"},
                             "sheet_metal");
  sheet::SheetMetalRules r;
  r.material = m.value("material", std::string{});
  r.gauge = m.value("gauge", std::string{});
  r.thickness = m.value("thickness", 0.0);
  // v222: each may carry its text; the number is its last good value.
  ReadExpr(m, "bend_radius", r.bendRadius);
  ReadExpr(m, "k_factor", r.kFactor);
  if (m.contains("relief")) {
    const std::string v = m.at("relief").get<std::string>();
    if (!sheet::ReliefStyleFromString(v, r.reliefStyle))
      throw std::runtime_error(
          "unknown sheet-metal relief style '" + v +
          "' (expected one of: " + sheet::ReliefStyleList() + ")");
  }
  ReadExpr(m, "relief_width", r.reliefWidth);
  ReadExpr(m, "relief_depth", r.reliefDepth);
  if (const std::string why = sheet::Validate(r); !why.empty())
    throw std::runtime_error("sheet-metal rules: " + why);
  return r;
}

// Written only when the part IS sheet metal, so every document that is not
// re-saves byte-identically and the goldens stay valid. The derived fields
// (bend radius, K, relief size) are written only when overridden, for the
// same reason: a stored 1.5 that came from the table would silently stop
// tracking the table.
void SheetMetalToEnvelope(const std::optional<sheet::SheetMetalRules>& rules,
                          json& j) {
  if (!rules)
    return;
  json m = {{"material", rules->material},
            {"gauge", rules->gauge},
            {"thickness", rules->thickness}};
  // A bound one is written whatever it is, beside its text (v222).
  const auto put = [&](const char* key, const ExprValue& v) {
    if (v > 0.0 || v.Bound())
      WriteExpr(m, key, v);
  };
  put("bend_radius", rules->bendRadius);
  put("k_factor", rules->kFactor);
  if (rules->reliefStyle != sheet::ReliefStyle::Rectangular)
    m["relief"] = sheet::ReliefStyleName(rules->reliefStyle);
  put("relief_width", rules->reliefWidth);
  put("relief_depth", rules->reliefDepth);
  j["sheet_metal"] = std::move(m);
}

// The tube shop, v119. Absent means the part is not bent from tube, which is
// what every document written before v119 means.
//
// It carries the MATERIAL and the BENDER, and deliberately no size: unlike a
// sheet part, which is cut from one blank, a tube frame is several sizes at
// once and each member's Pipe carries its own. That is the one place this
// parts company with `sheet_metal`.
std::optional<tube::TubeRules> TubeFromEnvelope(const json& j) {
  if (!j.contains("tube"))
    return std::nullopt;
  const json m = j.at("tube");
  readctx::RefuseUnknownKeys(m,
                             {"material", "former_radii", "former_radii_expr",
                              "min_straight", "min_straight_expr",
                              "tail_length", "tail_length_expr", "max_thinning",
                              "max_thinning_expr"},
                             "tube");
  tube::TubeRules r;
  r.material = m.value("material", std::string{});
  if (m.contains("former_radii")) {
    for (const auto& v : m.at("former_radii"))
      r.formerRadii.push_back(v.get<double>());
  }
  r.formerRadiiExpr =
      ReadExprTexts(m, "former_radii", r.formerRadii.size()); // v222
  ReadExpr(m, "min_straight", r.minStraight);
  ReadExpr(m, "tail_length", r.tailLength);
  ReadExpr(m, "max_thinning", r.maxThinning);
  if (const std::string why = tube::Validate(r); !why.empty())
    throw std::runtime_error("tube rules: " + why);
  return r;
}

// Written only when the part IS bent tube, so every document that is not
// re-saves byte-identically and the goldens stay valid. The derived fields
// are written only when overridden, for the same reason the sheet's are: a
// stored value that came from the stock would silently stop tracking it.
void TubeToEnvelope(const std::optional<tube::TubeRules>& rules, json& j) {
  if (!rules)
    return;
  json m = {{"material", rules->material}};
  if (!rules->formerRadii.empty()) {
    m["former_radii"] = rules->formerRadii;
    WriteExprTexts(m, "former_radii", rules->formerRadiiExpr);
  }
  const auto put = [&](const char* key, const ExprValue& v) {
    if (v > 0.0 || v.Bound())
      WriteExpr(m, key, v);
  };
  put("min_straight", rules->minStraight);
  put("tail_length", rules->tailLength);
  put("max_thinning", rules->maxThinning);
  j["tube"] = std::move(m);
}

// How the part is printed (v143). Refused on load when the table does not
// carry the pair, naming what it does: a document that says "sla" or "abs"
// was written by a build that had data this one lacks, and reading it as
// unprinted — or as PETG — would report the wrong thing to model.
//
// v169: a part printed with one of the user's print profiles carries the
// profile's name and an EMBEDDED copy of it -- `conditions`,
// `stl_deflection_mm` and `rows` -- the way a CAM setup embeds its machine
// (docs/tolerances/README.md#print-profiles). The copy is what the part
// reads, whichever store opens it; a copy the profile rules refuse is
// refused here too. v175: and the profile's `layer_height_mm` and
// `z_gap_mm` when it states them. v185: and its `slender_ratio` with its
// `slender_ratio_source`. v237: and its `snap_strain_in_layer_pct` and
// `snap_strain_across_layers_pct` with their `snap_strain_source`.
// v179: a tolerance's `printed`
// (docs/tolerances/README.md#printed-press-fits). Only "press" is a printed
// tolerance; anything else is refused, never read as an unprinted one.
bool TolerancePrintedFromJson(const json& tj) {
  if (!tj.contains("printed"))
    return false;
  const json& v = tj.at("printed");
  if (!v.is_string() || v.get<std::string>() != "press")
    throw std::runtime_error(
        "tolerance " + tj.value("ref", json::object()).dump() + ": printed " +
        v.dump() + " is not a printed tolerance; accepted: press");
  if (tj.contains("class") || tj.contains("lower") || tj.contains("upper") ||
      tj.contains("lower_expr") || tj.contains("upper_expr"))
    throw std::runtime_error("a printed press tolerance carries no class and "
                             "no lower/upper: its band is the print "
                             "profile's");
  return true;
}

std::optional<printfit::Process> PrintFromEnvelope(const json& j) {
  if (!j.contains("print"))
    return std::nullopt;
  const json& m = j.at("print");
  // Without a profile the process is two keys; with one, the embedded
  // profile's own (PrintProfileFromJson refuses the rest).
  if (!m.contains("profile"))
    readctx::RefuseUnknownKeys(m, {"process", "material"}, "print");
  printfit::Process p{m.value("process", std::string{}),
                      m.value("material", std::string{}), std::nullopt};
  if (m.contains("profile")) {
    if (!m.contains("rows"))
      throw std::runtime_error("print process: profile '" +
                               m.value("profile", std::string{}) +
                               "' carries no rows");
    // The embedded profile's name is `profile`; a `name` beside it would be
    // written over by it, with no word.
    if (m.contains("name"))
      throw std::runtime_error("print process: `name` is not a key of the "
                               "print envelope; the profile's name is "
                               "`profile`");
    json pj = m;
    pj["name"] = m.at("profile");
    pj.erase("profile");
    try {
      p.profile = DocumentIO::PrintProfileFromJson(pj);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("print process: ") + e.what());
    }
  } else if (m.contains("rows")) {
    throw std::runtime_error(
        "print process: `rows` without a `profile` name — the built-in table "
        "is not embedded, and rows nobody named cannot be told apart from it");
  }
  if (const std::string why = printfit::Validate(p); !why.empty())
    throw std::runtime_error("print process: " + why);
  return p;
}

// Written only when the part IS printed, so every other document re-saves
// byte-identically and the goldens stay valid.
void PrintToEnvelope(const std::optional<printfit::Process>& p, json& j) {
  if (!p)
    return;
  json m{{"process", p->process}, {"material", p->material}};
  if (p->profile) {
    json pj = DocumentIO::PrintProfileToJson(*p->profile);
    m["profile"] = p->profile->name;
    for (const char* key :
         {"conditions", "stl_deflection_mm", "layer_height_mm", "z_gap_mm",
          "bed_mm", "bed_exclude_mm", "line_width_mm", "slender_ratio",
          "slender_ratio_source", "snap_strain_in_layer_pct",
          "snap_strain_across_layers_pct", "snap_strain_source", "rows"})
      if (pj.contains(key))
        m[key] = pj.at(key);
  }
  j["print"] = std::move(m);
}

// The same three keys, written only when they differ from the default.
void UnitsToEnvelope(const units::System& u, json& j) {
  if (u.IsDefault())
    return;
  j["units"] = {{"length", units::ToString(u.length)},
                {"mass", units::ToString(u.mass)},
                {"angle", units::ToString(u.angle)}};
}

json DocumentEnvelope(const Document& doc) {
  json j;
  j["format"] = kFormat;
  if (!doc.Generator().is_null())
    j["generator"] = doc.Generator();
  if (!doc.GetCatalogs().empty())
    j["catalogs"] = catalog::Serialize(doc.GetCatalogs());
  // v150: project tables a single-part file carries (the project's, folded
  // in for the write like its variables).
  if (!doc.GetTables().empty())
    j["tables"] = lookuptable::ToJson(doc.GetTables());
  // v160: the project's requirements a single-part file carries
  // (docs/requirements/README.md#saved-form), folded in like the tables.
  if (doc.GetRequirementsRaw().is_array() && !doc.GetRequirementsRaw().empty())
    j["requirements"] = doc.GetRequirementsRaw();
  // v161: the template library a single-part file carries, the same way
  // (docs/modeling/templates.md#the-library).
  if (!doc.GetTemplates().empty())
    j["templates"] = tmpl::LibraryToJson(doc.GetTemplates());
  j["version"] = kVersion;
  // A bar left past the last feature (one removed after it was parked) is
  // the end, which is no `rollback` at all.
  if (doc.Rollback() >= 0 &&
      doc.Rollback() < static_cast<int>(doc.FeatureCount())) {
    j["rollback"] = doc.Rollback();
  }
  // Omitted at the default (true) so existing projects re-save byte-identically
  // and the goldens stay valid — the recipe format is untouched by baking.
  if (!doc.CommitGeometry()) {
    j["commit_geometry"] = false;
  }
  if (!doc.GetParameters().empty()) {
    j["parameters"] = json::array();
    for (const Parameter& p : doc.GetParameters()) {
      json pj = {{"name", p.name}, {"expression", p.expression}};
      if (!p.comment.empty()) {
        pj["comment"] = p.comment;
      }
      j["parameters"].push_back(std::move(pj));
    }
  }
  // Tolerances (v98). Omitted when empty so every existing document re-saves
  // byte-identically and the goldens stay valid.
  if (!doc.GetTolerances().empty()) {
    j["tolerances"] = json::array();
    for (const Tolerance& t : doc.GetTolerances()) {
      json tj = {{"id", t.id}, {"ref", ElementRefJson(t.ref)}};
      // Present only for a distance tolerance, so a size one is written
      // exactly as v98 wrote it.
      if (t.IsDistance())
        tj["ref2"] = ElementRefJson(t.ref2);
      // The class is what is stored; a deviation pair is the fallback for a
      // drawing that states limits no class expresses. Writing both would
      // invite them to disagree.
      if (t.printedPress) {
        tj["printed"] = "press"; // v179: the band is the print profile's
      } else if (!t.isoClass.empty()) {
        tj["class"] = t.isoClass;
      } else {
        WriteExpr(tj, "lower", t.lower);
        WriteExpr(tj, "upper", t.upper);
      }
      if (!t.comment.empty()) {
        tj["comment"] = t.comment;
      }
      j["tolerances"].push_back(std::move(tj));
    }
  }
  // Datum features and geometric tolerances (v308), each omitted when
  // empty, so a part without GD&T re-saves byte-identically.
  if (!doc.GetDatumFeatures().empty()) {
    j["datum_features"] = json::array();
    for (const DatumFeature& d : doc.GetDatumFeatures())
      j["datum_features"].push_back(
          {{"id", d.id}, {"letter", d.letter}, {"ref", ElementRefJson(d.ref)}});
  }
  if (!doc.GetGeometricTolerances().empty()) {
    j["geometric_tolerances"] = json::array();
    for (const GeometricTolerance& g : doc.GetGeometricTolerances()) {
      json refs = json::array();
      for (const ElementRef& r : g.refs)
        refs.push_back(ElementRefJson(r));
      json gj = {{"id", g.id},
                 {"refs", std::move(refs)},
                 {"symbol", GeoSymbolToString(g.fcf.symbol)},
                 {"tolerance_mm", g.fcf.tolerance.value}};
      if (g.fcf.diameterZone)
        gj["diameter"] = true;
      if (g.fcf.modifier != MaterialModifier::None)
        gj["modifier"] = MaterialModifierToString(g.fcf.modifier);
      if (!g.fcf.datums.empty())
        gj["datums"] = g.fcf.datums;
      j["geometric_tolerances"].push_back(std::move(gj));
    }
  }
  // The active configuration (v31), omitted at base (0) so pre-v31 documents
  // re-save byte-identically. The configurations themselves are written per
  // save path (inline / configurations/ dir), like studies.
  if (doc.ActiveConfiguration() != 0) {
    j["active_configuration"] = doc.ActiveConfiguration();
  }
  // Display units (v64), omitted at the default (mm/kg/deg) for the same
  // reason: every document written before this re-saves byte-identically.
  // Presentation only — storage is mm/g/deg whatever this says.
  UnitsToEnvelope(doc.Units(), j);
  // Sheet-metal rules (v108), omitted when the part is not sheet metal.
  SheetMetalToEnvelope(doc.SheetMetal(), j);
  TubeToEnvelope(doc.Tube(), j);
  PrintToEnvelope(doc.PrintProcess(), j); // v143
  // v181: the slicer settings, only when a part states some.
  if (!doc.PrintSettings().Empty())
    j["print_settings"] =
        DocumentIO::PartPrintSettingsToJson(doc.PrintSettings());
  // v246: what the two hands are called, only when a part names them.
  if (doc.GetHandNames() != Document::HandNames{})
    j["hand_names"] = {{"as_modelled", doc.GetHandNames().asModelled},
                       {"mirrored", doc.GetHandNames().mirrored}};
  // v249: where the part comes from, only when somebody said
  // (docs/assemblies/README.md#part-sources).
  if (doc.PartSource().IsSet())
    j["source"] = partsource::ToJson(doc.PartSource());
  if (const PartMass& pm = doc.GetPartMass(); pm.Any()) { // v280
    json m = json::object();
    if (pm.massG)
      m["mass_g"] = *pm.massG;
    if (pm.fromSource)
      m["from_source"] = true;
    if (pm.basis != MassBasis::Unset)
      m["basis"] = MassBasisName(pm.basis);
    if (!pm.note.empty())
      m["note"] = pm.note;
    j["part_mass"] = m;
  }
  if (doc.RouteOwnerOf().IsSet()) // v260
    j["route"] = {{"assembly", doc.RouteOwnerOf().assembly},
                  {"route", doc.RouteOwnerOf().route}};
  if (doc.SpringOwnerOf().IsSet()) // v294
    j["spring"] = {{"assembly", doc.SpringOwnerOf().assembly},
                   {"spring", doc.SpringOwnerOf().spring}};
  if (doc.IsReference()) // v275: Skeleton Modelling stage 3
    j["reference"] = true;
  return j;
}

// ---- Assemblies (A2) ------------------------------------------------------
// An assembly shares the document format string + version, discriminated by
// `kind: "assembly"`. OccurrenceToJson/FromJson are public (defined near
// FeatureToJson); these are the internal file-layout helpers. See
// docs/assemblies/README.md#the-assembly-document.

json AssemblyEnvelope(const AssemblyDocument& asmDoc) {
  json j;
  j["format"] = kFormat;
  j["version"] = kVersion;
  j["kind"] = "assembly";
  UnitsToEnvelope(asmDoc.Units(), j); // v64
  return j;
}

// A filesystem-safe, lowercase [a-z0-9-] slug for an occurrence's or mate's
// cosmetic label (user-set, unlike a feature's PascalCase TypeName). The
// stable id is the real identity — files load by the numeric prefix — so a
// lossy slug is fine; this only keeps the filename readable and safe.
std::string LabelSlug(const std::string& label) {
  std::string out;
  for (char c : label) {
    const unsigned char uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc))
      out += static_cast<char>(std::tolower(uc));
    else if (!out.empty() && out.back() != '-')
      out += '-';
  }
  while (!out.empty() && out.back() == '-')
    out.pop_back();
  return out;
}

// Binary sibling of WriteTextAtomic for reference-image pixel files (v49):
// same temp+rename + identical-content skip, but byte-exact (no text-mode
// translation).
bool WriteBytesAtomic(const std::filesystem::path& target,
                      const std::vector<unsigned char>& bytes,
                      std::string* error) {
  if (!AtomicTargetOk(target, error))
    return false;
  {
    // Read the file only when its size could make it the same bytes.
    std::error_code sizeEc;
    const auto size = std::filesystem::file_size(target, sizeEc);
    // (Compared as bytes: a char and an unsigned char above 0x7f never
    // compare equal, which rewrote every unchanged binary file.)
    std::ifstream existing;
    if (!sizeEc && size == bytes.size())
      existing.open(target, std::ios::binary);
    if (existing.is_open()) {
      std::string current((std::istreambuf_iterator<char>(existing)),
                          std::istreambuf_iterator<char>());
      if (current.size() == bytes.size() &&
          (bytes.empty() ||
           std::memcmp(current.data(), bytes.data(), bytes.size()) == 0))
        return true;
    }
  }
  const std::filesystem::path tmp = target.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary);
    if (!out) {
      if (error)
        *error = "Cannot open file for writing: " + tmp.string();
      return false;
    }
    out.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
  }
  std::error_code ec;
  std::filesystem::rename(tmp, target, ec);
  if (ec) {
    if (error)
      *error = "rename failed: " + ec.message();
    std::filesystem::remove(tmp, ec); // never leave the half behind
    return false;
  }
  return true;
}

// ---- Reference-image (v49) asset transport --------------------------------
// Pixel bytes live outside the feature JSON so it stays small and diffable: an
// assets/<name> file in the directory format, a base64 blob under a document-
// root "assets" map in the single-file form. FeatureToJson/FromJson carry only
// the metadata + `asset` name; these helpers move the bytes.

std::string Base64Encode(const std::vector<unsigned char>& in) {
  static constexpr char kTab[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((in.size() + 2) / 3 * 4);
  size_t i = 0;
  for (; i + 3 <= in.size(); i += 3) {
    const uint32_t n = (uint32_t(in[i]) << 16) | (uint32_t(in[i + 1]) << 8) |
                       uint32_t(in[i + 2]);
    out.push_back(kTab[(n >> 18) & 63]);
    out.push_back(kTab[(n >> 12) & 63]);
    out.push_back(kTab[(n >> 6) & 63]);
    out.push_back(kTab[n & 63]);
  }
  if (i + 1 == in.size()) {
    const uint32_t n = uint32_t(in[i]) << 16;
    out.push_back(kTab[(n >> 18) & 63]);
    out.push_back(kTab[(n >> 12) & 63]);
    out.push_back('=');
    out.push_back('=');
  } else if (i + 2 == in.size()) {
    const uint32_t n = (uint32_t(in[i]) << 16) | (uint32_t(in[i + 1]) << 8);
    out.push_back(kTab[(n >> 18) & 63]);
    out.push_back(kTab[(n >> 12) & 63]);
    out.push_back(kTab[(n >> 6) & 63]);
    out.push_back('=');
  }
  return out;
}

std::vector<unsigned char> Base64Decode(const std::string& in) {
  auto val = [](char c) -> int {
    if (c >= 'A' && c <= 'Z')
      return c - 'A';
    if (c >= 'a' && c <= 'z')
      return c - 'a' + 26;
    if (c >= '0' && c <= '9')
      return c - '0' + 52;
    if (c == '+')
      return 62;
    if (c == '/')
      return 63;
    return -1; // '=' padding and any whitespace are skipped
  };
  std::vector<unsigned char> out;
  out.reserve(in.size() / 4 * 3);
  int buf = 0, bits = 0;
  for (char c : in) {
    const int v = val(c);
    if (v < 0)
      continue;
    buf = (buf << 6) | v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<unsigned char>((buf >> bits) & 0xFF));
    }
  }
  return out;
}

// The asset names one feature holds.
std::set<std::string> ReferencedAssets(const Feature& f) {
  std::set<std::string> names;
  if (auto* sk = dynamic_cast<const SketchFeature*>(&f))
    for (const auto& img : sk->images)
      if (!img.asset.empty())
        names.insert(img.asset);
  // A Derived feature's snapshot B-Reps (v84) live in the same store.
  if (auto* d = dynamic_cast<const DerivedFeature*>(&f))
    for (const DerivedBody& b : d->snapshot)
      names.insert(b.asset);
  // A SweptVolume's snapshot of the motion it sweeps (v287).
  if (auto* sv = dynamic_cast<const SweptVolumeFeature*>(&f);
      sv != nullptr && !sv->asset.empty())
    names.insert(sv->asset);
  // An Import's copy of its file (v267).
  if (auto* imp = dynamic_cast<const ImportFeature*>(&f);
      imp != nullptr && !imp->stored.empty())
    names.insert(imp->stored);
  return names;
}

// Asset names actually referenced by a reference image somewhere in the doc —
// so serialization persists only live assets and prunes orphans.
std::set<std::string> ReferencedAssets(const Document& doc) {
  std::set<std::string> names;
  for (const auto& f : doc.GetFeatures())
    names.merge(ReferencedAssets(*f));
  return names;
}

// Directory format (docs/versioning/format.md#the-directory-form): one file
// per feature named by stable id, an ordered index written LAST (a torn
// save leaves a stale-but-loadable index), document-level parameters file.
namespace {

// The id IS the filename and the index entry, so an item with id 0 writes
// "0-box.json" and lists 0 — which the loader then reads back as "no id", and
// which every reference naming the item's real id fails to resolve. Every id
// space starts at 1, so 0 means something upstream lost it.
//
// A tripwire, not an expected failure: ids are assigned at every entry point
// (Document::InsertFeature assigns one, ReplaceFeature inherits the old one).
// It exists because that second guarantee was MISSING until F7 found it — the
// modify_feature RPC sends parameters with no "id", and the replacement
// landed with 0 and wrote exactly that file. Refusing is consistent with how
// this loader already treats an inconsistent project: say what is wrong
// rather than write something that reads back differently.
uint64_t IdForFile(uint64_t id, const char* what, const std::string& name) {
  if (id == 0) {
    throw std::runtime_error(
        std::string("cannot save: ") + what + " \"" + name +
        "\" has no id, so it would be written as \"0-…\" and read back as a "
        "different thing — this is a bug, please report it");
  }
  return id;
}

// A study or motion result beside its study (v154): `<base>.result.bin`
// holds the arrays the json carries as a binary value (kResultData), and
// `<base>.result.json` the rest. The bin goes first, so a save torn between
// the two leaves a json whose `bin_bytes` disagrees with its bin, which the
// load drops (ReadResultFiles). Either file whose bytes are the ones on disk
// is not written: an unchanged result keeps its mtime.
bool WriteResultFiles(const std::filesystem::path& dir, const std::string& base,
                      json j, std::set<std::string>& wanted, std::string* error,
                      const char* suffix = ".result") {
  std::vector<unsigned char> bytes;
  if (j.contains(kResultData)) {
    bytes = std::move(j.at(kResultData).get_binary());
    j.erase(kResultData);
  }
  const std::string bin = base + suffix + ".bin";
  const std::string text = base + suffix + ".json";
  if (!WriteBytesAtomic(dir / bin, bytes, error) ||
      !WriteTextAtomic(dir / text, j.dump() + "\n", error))
    return false;
  wanted.insert(bin);
  wanted.insert(text);
  return true;
}

// Removes what a save no longer writes from a collection directory: the
// study (.json) and result (.json, .bin) files not in `wanted`.
void PruneCollection(const std::filesystem::path& dir,
                     const std::set<std::string>& wanted) {
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
    const auto ext = entry.path().extension();
    if ((ext == ".json" || ext == ".bin") &&
        !wanted.contains(entry.path().filename().string()))
      std::filesystem::remove(entry.path(), ec);
  }
}

} // namespace

bool SaveDir(const Document& doc, const std::string& dirPath,
             std::string* error) {
  namespace fs = std::filesystem;
  try {
    const fs::path dir(dirPath);
    const fs::path featuresDir = dir / "features";
    fs::create_directories(featuresDir);

    json index = DocumentEnvelope(doc);
    index["features"] = json::array();
    std::set<std::string> wanted;
    for (const auto& feature : doc.GetFeatures()) {
      const std::string file =
          std::to_string(
              IdForFile(feature->GetId(), "feature", feature->GetName())) +
          "-" + KebabType(feature->TypeName()) + ".json";
      if (!WriteTextAtomic(featuresDir / file,
                           FeatureToJson(*feature).dump(2) + "\n", error))
        return false;
      index["features"].push_back(feature->GetId());
      wanted.insert(file);
    }
    // Deleted features leave no stale files behind.
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(featuresDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wanted.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }
    // Baked geometry (docs/versioning/README.md#baked-geometry): the built
    // bodies beside the recipe, so the next open is a load. Best-effort — a
    // project that cannot bake is still a valid project, just a slower one to
    // open.
    if (doc.CommitGeometry()) {
      std::string bakeError;
      if (!SaveGeometry(doc, dirPath, &bakeError))
        LOG_WARN("Could not bake geometry: {}", bakeError);
    } else {
      RemoveGeometry(dirPath);
    }
    // The app creates and commits the project's repo itself (GitVault), so it
    // is the app's job to say how the blob should be treated there.
    WriteRepositoryHints(dirPath, doc.CommitGeometry());
    // A part keeps no studies (v226): they live in simulation documents.
    // The studies/ of a part saved before is emptied on the next save, its
    // studies having moved into a simulation on open.
    const fs::path studyDir = dir / "studies";
    std::set<std::string> wantedStudies;
    PruneCollection(studyDir, wantedStudies);
    // Configurations (v31): file-per-config under configurations/, id list in
    // the index (the active id is in the envelope). Absent when none, so a
    // pre-v31 document re-saves byte-identically.
    const fs::path cfgDir = dir / "configurations";
    std::set<std::string> wantedConfigs;
    if (!doc.GetConfigurations().empty()) {
      fs::create_directories(cfgDir);
      index["configurations"] = json::array();
      for (const Configuration& c : doc.GetConfigurations()) {
        const std::string file =
            std::to_string(IdForFile(c.id, "configuration", c.name)) + "-" +
            LabelSlug(c.name) + ".json";
        if (!WriteTextAtomic(cfgDir / file,
                             ConfigurationToJson(c).dump(2) + "\n", error))
          return false;
        index["configurations"].push_back(c.id);
        wantedConfigs.insert(file);
      }
    }
    PruneCollection(cfgDir, wantedConfigs);
    // Reference-image pixel files (v49) under assets/, pruned like features/.
    // The dir stays absent when there are no images, so a pre-v49 document
    // re-saves byte-identically.
    {
      const std::set<std::string> wantedAssets = ReferencedAssets(doc);
      if (!wantedAssets.empty()) {
        const fs::path assetDir = dir / "assets";
        fs::create_directories(assetDir);
        for (const std::string& name : wantedAssets) {
          // An EMPTY asset is written too: the load refuses a document whose
          // named asset is missing, so skipping it made a save that would
          // not open.
          const std::vector<unsigned char>* bytes = doc.GetAsset(name);
          if (bytes == nullptr)
            continue;
          if (!WriteBytesAtomic(assetDir / CheckedAssetName(name), *bytes,
                                error))
            return false;
        }
        for (const auto& entry : fs::directory_iterator(assetDir, ec))
          if (!wantedAssets.contains(entry.path().filename().string()))
            fs::remove(entry.path(), ec);
      }
    }
    // Parameters live in the index envelope (small, diff-friendly there).
    if (!WriteTextAtomic(dir / "index.json", index.dump(2) + "\n", error))
      return false;
    LOG_INFO("Saved document ({} features) to {}", doc.FeatureCount(), dirPath);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return false;
  }
}

namespace {

namespace fs = std::filesystem;

// Reads and parses one project file. The caller names it
// (readctx::InFile), so every refusal below arrives as
// "features/3-sketch.json: <why>".
//
// nlohmann reports a line and column and no filename, and in a project that
// is a git repository the usual cause is not a typo: a merge left conflict
// markers in the file. The directory format merges well precisely so people
// WILL merge these projects (one file per feature, one key per line), which
// makes "unresolved markers" a first-class failure worth naming. A key
// written twice -- which a merge also makes, and of which nlohmann would
// silently keep the last -- is refused (readctx::ParseStrict).
// A file of a document that resolves outside the document's directory -- a
// symlink in a shared project pointing at the reader's own files -- is
// refused, as a name that leaves the project is
// (docs/versioning/format.md#paths-in-a-project).
void RequireInside(const fs::path& root, const fs::path& path) {
  std::error_code ec;
  const fs::path base = fs::weakly_canonical(root, ec);
  const fs::path full = fs::weakly_canonical(path, ec);
  if (ec)
    return; // nothing there: the read says so
  const auto [b, f] =
      std::mismatch(base.begin(), base.end(), full.begin(), full.end());
  if (b != base.end())
    throw std::runtime_error("is a link to " + full.string() +
                             ", outside the project");
}

json ParseFileText(const fs::path& path, const fs::path* root = nullptr) {
  if (root != nullptr)
    RequireInside(*root, path);
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("cannot be read");
  const std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  if (text.starts_with("<<<<<<<") ||
      text.find("\n<<<<<<<") != std::string::npos) {
    throw std::runtime_error(
        "still has merge conflict markers — finish the merge (git status "
        "shows what is unresolved), then open the project again");
  }
  return readctx::ParseStrict(text);
}

// `rel` (relative to the document directory `dir`), read and parsed, named.
json ParseProjectFile(const fs::path& dir, const std::string& rel) {
  return readctx::InFile(rel, [&] { return ParseFileText(dir / rel, &dir); });
}

// The rollback bar a document names, set: one past its features (or not a
// whole number) is refused -- it used to be dropped, and the document
// opened with every feature built that the file had rolled back. A bar AT
// the end (as many as it has) is the end: an older writer wrote one left
// there after the feature past it was deleted.
void SetRollbackOf(Document& doc, const json& j) {
  if (!j.contains("rollback"))
    return;
  const json& r = j.at("rollback");
  if (!r.is_number_integer() || r.get<int64_t>() < -1 ||
      r.get<int64_t>() > static_cast<int64_t>(doc.FeatureCount()))
    throw std::runtime_error("rollback " + r.dump() +
                             " is not a feature index (it has " +
                             std::to_string(doc.FeatureCount()) + " features)");
  doc.SetRollback(r.get<int>());
}

// The active configuration a document names, set: one it does not have is
// refused -- it used to be skipped, and the save then wrote no active
// configuration at all.
template <class Doc> void SetActive(Doc& doc, const json& j) {
  // Whole: 2^64 parses as a float, which read as 0, "none active".
  if (j.contains("active_configuration") &&
      !readctx::IsWhole(j.at("active_configuration")))
    throw std::runtime_error("active_configuration " +
                             j.at("active_configuration").dump() +
                             " is not a configuration's id");
  const uint64_t id = j.value("active_configuration", uint64_t{0});
  if (!doc.SetActiveConfiguration(id) && id != 0)
    throw std::runtime_error("active_configuration is " + std::to_string(id) +
                             ", which is none of its configurations");
}

// The format, version and kind of a document's envelope, checked: each
// refusal names the file it is in (the caller's context).
void CheckEnvelope(const json& j, const char* kind) {
  if (!j.is_object())
    throw std::runtime_error(std::string("not a Lobole document: expected an "
                                         "object, got ") +
                             j.type_name());
  if (!j.contains("format") || !j.at("format").is_string() ||
      j.at("format").get<std::string>() != kFormat)
    throw std::runtime_error(std::string("not a Lobole document (its "
                                         "`format` is not \"") +
                             kFormat + "\")");
  if (j.contains("version") &&
      (!j.at("version").is_number_integer() ||
       j.at("version").get<int64_t>() > kVersion ||
       (j.at("version").is_number_unsigned() &&
        j.at("version").get<uint64_t>() > static_cast<uint64_t>(kVersion))))
    throw std::runtime_error("format version " + j.at("version").dump() +
                             (j.at("version").is_number_integer()
                                  ? " is newer than this build reads (" +
                                        std::to_string(kVersion) + ")"
                                  : std::string(" is not a whole number")));
  const int version = static_cast<int>(
      std::max<int64_t>(j.value("version", int64_t{0}), int64_t{-1}));
  if (version > kVersion)
    throw std::runtime_error("format version " + std::to_string(version) +
                             " is newer than this build reads (" +
                             std::to_string(kVersion) + ")");
  if (version < 1)
    throw std::runtime_error("format version " + std::to_string(version) +
                             " is not a version (the first is 1)");
  const std::string got = j.value("kind", std::string("part"));
  if (got != kind)
    throw std::runtime_error("this is a " + got + ", not a " + kind);
  // A version older than its kind of document: no build wrote one, and a
  // load would run every migration since on a file that never needed them.
  const int since = got == "assembly"     ? 23
                    : got == "drawing"    ? 30
                    : got == "job"        ? 73
                    : got == "simulation" ? 223
                                          : 1;
  if (version < since)
    throw std::runtime_error(
        "format version " + std::to_string(version) + " predates " + got +
        " documents, which arrived in version " + std::to_string(since));
}

// Every feature a part holds arrived by the version its file claims: a
// file saying it is older than a feature it holds is lying about its
// version, and the migrations for that older version would rewrite
// content that never needed them (a pre-v4 sketch's renumbering, a
// pre-v19 rollback).
void RequireFeaturesKnownAt(const Document& doc, int version) {
  for (const auto& f : doc.GetFeatures())
    for (const FeatureTypeInfo& info : FeatureTypes())
      if (f->TypeName() == info.type && info.sinceVersion > version)
        throw std::runtime_error(
            "it holds a " + f->TypeName() + " (" + f->GetName() +
            "), which arrived in format version " +
            std::to_string(info.sinceVersion) + ", but it says it is version " +
            std::to_string(version));
}

// The lists a writer writes whatever they hold, each from the version it
// arrived in: absent from a file that version wrote, the list was deleted,
// and reading it as empty would load the document without it.
void RequireLists(const json& j,
                  std::initializer_list<std::pair<const char*, int>> lists) {
  const int version = j.value("version", 0);
  for (const auto& [key, since] : lists)
    if (version >= since && !j.contains(key))
      throw std::runtime_error(std::string("has no `") + key +
                               "` list, which every version since " +
                               std::to_string(since) + " writes");
}

// A result beside its study (v154): the json, with its .result.bin read
// back in as the binary value it was written from (WriteResultFiles). A v153
// result holds its arrays inline and has no bin. A result is DERIVED: one
// that does not read, or whose halves disagree (a torn save, a copy of one
// file), is dropped and reported -- never a reason to refuse the document --
// and the study runs again. nullopt then.
std::optional<json> ReadResultFiles(const fs::path& dir,
                                    const std::string& rel) {
  try {
    return readctx::InFile(rel, [&]() -> std::optional<json> {
      json j = ParseFileText(dir / rel, &dir);
      if (!j.is_object())
        throw std::runtime_error(std::string("expected an object, got ") +
                                 j.type_name());
      if (!j.contains("bin_bytes"))
        return j;
      const size_t want = j.at("bin_bytes").get<size_t>();
      fs::path bin = dir / rel;
      bin.replace_extension(".bin");
      RequireInside(dir, bin);
      std::ifstream in(bin, std::ios::binary);
      std::vector<unsigned char> bytes;
      if (in)
        bytes.assign(std::istreambuf_iterator<char>(in),
                     std::istreambuf_iterator<char>());
      if (!in.is_open() || bytes.size() != want)
        throw std::runtime_error(
            "its " + bin.filename().string() + " is " +
            (in.is_open() ? std::to_string(bytes.size()) + " bytes"
                          : std::string("missing")) +
            " (expected " + std::to_string(want) + " bytes)");
      j[kResultData] = json::binary(std::move(bytes));
      return j;
    });
  } catch (const std::exception& e) {
    const auto* named = dynamic_cast<const readctx::Error*>(&e);
    readctx::Dropped("", named ? named->Reason() : e.what(), true, rel);
    return std::nullopt;
  }
}

// Reads a derived file's json into a value; a failure is dropped and
// reported like an unreadable result (ReadResultFiles).
template <class T, class F>
std::optional<T> ReadDerived(const std::string& rel, F&& fn) {
  try {
    return readctx::InFile(rel, [&] { return std::optional<T>(fn()); });
  } catch (const std::exception& e) {
    const auto* named = dynamic_cast<const readctx::Error*>(&e);
    readctx::Dropped("", named ? named->Reason() : e.what(), true, rel);
    return std::nullopt;
  }
}

// One collection directory of a document (features/, studies/, views/...):
// its item files and the derived files beside them, by the id their name
// starts with.
struct Collection {
  std::string sub;                         // "features"
  std::map<uint64_t, std::string> items;   // id -> "features/3-sketch.json"
  std::map<uint64_t, std::string> derived; // id -> "studies/2-s.result.json"
};

// `<id>-<slug><suffix>.json`, the suffix (".result", ".projection") marking
// a derived file beside its item.
bool HasSuffix(const fs::path& path, const char* suffix) {
  const std::string stem = path.stem().string(); // strips ".json"
  const size_t n = std::strlen(suffix);
  return stem.size() > n && stem.compare(stem.size() - n, n, suffix) == 0;
}

// Scans <dir>/<sub>/. Two files claiming one id are REFUSED: this used to be
// `byId[std::stoull(name)] = path`, which silently kept the last one. Two
// files never share an id when the app writes them -- but a merge makes it
// easily: git takes both "15-box.json" and "15-hole.json" without a word
// when two people each added a feature offline and the id counter handed
// them both 15. The overwrite then dropped one person's work. A .json whose
// name starts with no id is nothing an index can list: a save would delete
// it, so it is reported as dropped.
Collection ScanCollection(const fs::path& dir, const std::string& sub,
                          const char* what,
                          const char* derivedSuffix = nullptr) {
  Collection c;
  c.sub = sub;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(dir / sub, ec)) {
    if (entry.path().extension() != ".json")
      continue;
    const std::string name = entry.path().filename().string();
    const std::string rel = sub + "/" + name;
    size_t digits = 0;
    while (digits < name.size() &&
           std::isdigit(static_cast<unsigned char>(name[digits])))
      digits++;
    uint64_t id = 0;
    if (digits == 0 || digits > 19 ||
        (digits < name.size() && name[digits] != '-' && name[digits] != '.') ||
        (id = std::stoull(name.substr(0, digits))) == 0) {
      readctx::Dropped("",
                       "its name does not start with an id, so no index "
                       "can list it; it was not loaded",
                       false, rel);
      continue;
    }
    const bool isDerived =
        derivedSuffix != nullptr && HasSuffix(entry.path(), derivedSuffix);
    auto& into = isDerived ? c.derived : c.items;
    const auto [it, inserted] = into.emplace(id, rel);
    if (!inserted)
      readctx::Refuse(
          "two " + std::string(what) + (isDerived ? " result" : "") +
          " files claim id " + std::to_string(id) + " (" + it->second +
          " and " + rel +
          ") — a merge, or a copy over the project, kept both; renumber one of "
          "them (its \"id\" field "
          "and its filename) and reopen");
  }
  return c;
}

// The files the index lists under `key`, in its order. An id listed twice
// means the same file loads twice -- two items, one id -- which is the
// other half of the merge hazard above; an id with no file is a file lost.
// Both are refused. A file the index does not list is dropped and reported:
// it is not loaded, and a save would delete it.
std::vector<std::pair<uint64_t, std::string>> ListedFiles(const json& index,
                                                          const char* key,
                                                          Collection& c,
                                                          const char* what) {
  std::vector<std::pair<uint64_t, std::string>> out;
  readctx::InFile("index.json", [&] {
    const json ids = index.value(key, json::array());
    if (!ids.is_array())
      throw std::runtime_error(std::string("`") + key +
                               "` is a list of ids, not " + ids.type_name());
    std::set<uint64_t> seen;
    for (const json& idJson : ids) {
      const uint64_t id = idJson.get<uint64_t>();
      if (!seen.insert(id).second)
        throw std::runtime_error(std::string("`") + key + "` lists " + what +
                                 " id " + std::to_string(id) +
                                 " twice — a merge kept both sides; keep one "
                                 "and reopen");
      const auto it = c.items.find(id);
      if (it == c.items.end())
        throw std::runtime_error(std::string("`") + key + "` lists " + what +
                                 " " + std::to_string(id) + ", but " + c.sub +
                                 "/ has no " + std::to_string(id) + "-*.json");
      out.emplace_back(id, it->second);
    }
  });
  for (const auto& [id, rel] : c.items)
    if (std::none_of(out.begin(), out.end(),
                     [id](const auto& p) { return p.first == id; }))
      readctx::Dropped("",
                       std::string("index.json `") + key +
                           "` does not list it, so it was not loaded",
                       false, rel);
  // A derived file whose item is not listed is not loaded either.
  for (const auto& [id, rel] : c.derived)
    if (std::none_of(out.begin(), out.end(),
                     [id](const auto& p) { return p.first == id; }))
      readctx::Dropped("",
                       std::string("no listed ") + what + " has id " +
                           std::to_string(id) + ", so it was not loaded",
                       true, rel);
  return out;
}

// One item file, read and converted, named. Its "id", when it carries one,
// must be the id its name starts with: the two disagree only when a hand or
// a merge changed one, and every reference then resolves to the wrong one.
template <class F>
decltype(auto) ReadItem(const fs::path& dir, uint64_t id,
                        const std::string& rel, F&& convert) {
  return readctx::InFile(rel, [&]() -> decltype(auto) {
    json j = ParseFileText(dir / rel, &dir);
    // An item without its id would be given another, and saved under a
    // name that is not this file's.
    if (j.is_object() && !j.contains("id"))
      throw std::runtime_error("it has no id (its file name says " +
                               std::to_string(id) + ")");
    if (j.is_object() && j.contains("id") &&
        (!readctx::IsWhole(j.at("id")) || j.at("id").get<uint64_t>() != id))
      throw std::runtime_error("its id is " + j.at("id").dump() +
                               ", but its file name says " +
                               std::to_string(id));
    return convert(j);
  });
}

} // namespace

namespace {

// A part or an assembly keeps no studies from v226 on: they live in
// simulation documents
// (docs/simulation/README.md#moving-studies-into-a-simulation). One written
// since that carries `studies` was not written by this format, so it is
// refused rather than moved.
void RefuseStudiesAt(const json& j, const char* rel) {
  const int version = j.value("version", 0);
  if (j.contains("studies") && version >= 226)
    readctx::Refuse("`studies`: a part or an assembly written at v" +
                        std::to_string(version) +
                        " keeps none; its studies live in a simulation "
                        "document (simulations/)",
                    rel != nullptr ? rel : "");
}

// An old file's studies kept on its document for the open to move
// (TakeOldStudies), when it had any; their ids stay the document's, so
// nothing made after takes one a requirement names.
template <class D>
void KeepOldStudies(D& doc, std::shared_ptr<fem::OldStudies> old) {
  if (old == nullptr || old->studies.empty())
    return;
  for (const fem::Study& st : old->studies) {
    doc.EnsureNextIdAtLeast(st.id + 1);
    for (const fem::Load& l : st.loads)
      doc.EnsureNextIdAtLeast(l.id + 1);
  }
  doc.SetOldStudies(std::move(old));
}

// What a part's envelope may hold, in either form; the single file adds its
// inline collections and `assets`. Anything else is refused, naming the
// key: a key this build does not know was written by something that meant
// it, and loading the rest would save the document back without it.
constexpr std::initializer_list<std::string_view> kPartEnvelopeKeys = {
    "format",
    "version",
    "kind",
    "generator",
    "catalogs",
    "tables",
    "requirements",
    "templates",
    "rollback",
    "commit_geometry",
    "parameters",
    "tolerances",
    "datum_features",
    "geometric_tolerances",
    "active_configuration",
    "units",
    "sheet_metal",
    "tube",
    "print",
    "print_settings",
    "hand_names",
    "source",
    "part_mass",
    "route",
    "spring",
    "reference",
    "features",
    "studies",
    "configurations"};

std::vector<std::string_view>
WithKeys(std::initializer_list<std::string_view> base,
         std::initializer_list<std::string_view> more) {
  std::vector<std::string_view> out(base);
  out.insert(out.end(), more);
  return out;
}

// The part's envelope, read into `doc` BEFORE its features: the
// parameters their expressions evaluate against, the sheet-metal rules a
// flange reads during Execute.
void ReadPartEnvelope(const json& j, Document& doc) {
  doc.SetCommitGeometry(j.value("commit_geometry", true));
  doc.SetCatalogsRaw(j.value("catalogs", json::array()));
  doc.SetTablesRaw(lookuptable::ListFromJson(j.value("tables", json())));
  // Refused, not dropped, when one names a measure this build does not
  // know: the requirement would load as something it is not.
  doc.SetRequirementsRaw(
      req::ListToJson(req::ListFromJson(j.value("requirements", json()))));
  doc.SetTemplatesRaw(tmpl::LibraryFromJson(j.value("templates", json())));
  doc.SetGeneratorRaw(j.value("generator", json(nullptr)));
  // A name twice is two definitions of one variable: the second would
  // silently replace the first.
  std::set<std::string> parameterNames;
  for (const auto& pj : j.value("parameters", json::array())) {
    readctx::RefuseUnknownKeys(pj, {"name", "expression", "comment"},
                               "parameter");
    if (!parameterNames.insert(pj.at("name").get<std::string>()).second)
      throw std::runtime_error("parameters: '" +
                               pj.at("name").get<std::string>() +
                               "' is defined twice");
    doc.SetParameter(pj.at("name").get<std::string>(),
                     pj.at("expression").get<std::string>(),
                     pj.value("comment", std::string{}));
  }
  // Tolerances (v98). They reference elements of features, but nothing
  // about them is evaluated at load: a tolerance is design intent about a
  // face, so a ref that no longer resolves stays recorded and is reported
  // as unresolved when something LOOKS, rather than being dropped here.
  for (const auto& tj : j.value("tolerances", json::array())) {
    readctx::RefuseUnknownKeys(tj,
                               {"id", "ref", "ref2", "class", "lower",
                                "lower_expr", "upper", "upper_expr", "printed",
                                "comment"},
                               "tolerance");
    Tolerance t;
    t.id = tj.value("id", uint64_t{0});
    t.ref = ElementRefFromJson(tj.value("ref", nlohmann::json::object()));
    t.ref2 = ElementRefFromJson(tj.value("ref2", nlohmann::json::object()));
    // A distance tolerance's second face, written only when set: one of no
    // feature would be dropped by the save, and the tolerance would become
    // a size one.
    if (tj.contains("ref2") && !t.ref2.IsSet())
      throw std::runtime_error("tolerance " + std::to_string(t.id) + ": ref2 " +
                               tj.at("ref2").dump() + " names no feature");
    t.isoClass = tj.value("class", std::string{});
    ReadExpr(tj, "lower", t.lower);
    ReadExpr(tj, "upper", t.upper);
    t.printedPress = TolerancePrintedFromJson(tj);
    t.comment = tj.value("comment", std::string{});
    doc.RestoreTolerance(std::move(t));
  }
  // Datum features and geometric tolerances (v308): what the RPC refuses,
  // the file refuses too, naming the entry -- a frame naming a letter the
  // part does not have would otherwise be written to STEP against nothing.
  for (const auto& dj : j.value("datum_features", json::array())) {
    readctx::RefuseUnknownKeys(dj, {"id", "letter", "ref"}, "datum feature");
    DatumFeature d;
    d.id = dj.at("id").get<uint64_t>();
    d.letter = dj.at("letter").get<std::string>();
    d.ref = ElementRefFromJson(dj.at("ref"));
    if (const std::string why = doc.CheckDatumFeature(d); !why.empty())
      throw std::runtime_error("datum feature " + std::to_string(d.id) + ": " +
                               why);
    doc.SetDatumFeature(std::move(d));
  }
  for (const auto& gj : j.value("geometric_tolerances", json::array())) {
    readctx::RefuseUnknownKeys(gj,
                               {"id", "refs", "symbol", "tolerance_mm",
                                "diameter", "modifier", "datums"},
                               "geometric tolerance");
    GeometricTolerance g;
    g.id = gj.at("id").get<uint64_t>();
    const std::string where = "geometric tolerance " + std::to_string(g.id);
    if (!gj.at("refs").is_array())
      throw std::runtime_error(where + ": refs is a list of faces");
    for (const json& r : gj.at("refs"))
      g.refs.push_back(ElementRefFromJson(r));
    const std::string symbol = gj.at("symbol").get<std::string>();
    if (!GeoSymbolFromString(symbol, g.fcf.symbol))
      throw std::runtime_error(where + ": " + UnknownGeoSymbol(symbol));
    g.fcf.tolerance = gj.at("tolerance_mm").get<double>();
    g.fcf.diameterZone = gj.value("diameter", false);
    const std::string modifier = gj.value("modifier", std::string("none"));
    if (!MaterialModifierFromString(modifier, g.fcf.modifier))
      throw std::runtime_error(where + ": " +
                               UnknownMaterialModifier(modifier));
    g.fcf.datums = gj.value("datums", std::vector<std::string>{});
    if (const std::string why = doc.CheckGeometricTolerance(g); !why.empty())
      throw std::runtime_error(where + ": " + why);
    doc.SetGeometricTolerance(std::move(g));
  }
  // Sheet-metal rules (v108) BEFORE the features: a flange reads the
  // gauge during Execute, and AddFeature regenerates.
  doc.SetSheetMetal(SheetMetalFromEnvelope(j));
  doc.SetTube(TubeFromEnvelope(j));
  doc.SetPrintProcess(PrintFromEnvelope(j));
  if (j.contains("print_settings")) // v181
    doc.SetPrintSettings(
        DocumentIO::PartPrintSettingsFromJson(j.at("print_settings")));
  if (j.contains("hand_names")) { // v246
    const json& h = j.at("hand_names");
    if (!h.is_object())
      throw std::runtime_error("hand_names must be an object {as_modelled, "
                               "mirrored}");
    readctx::RefuseUnknownKeys(h, {"as_modelled", "mirrored"}, "hand_names");
    Document::HandNames names;
    for (const auto& [key, out] : {std::pair<const char*, std::string*>{
                                       "as_modelled", &names.asModelled},
                                   {"mirrored", &names.mirrored}}) {
      if (!h.contains(key))
        continue;
      if (!h.at(key).is_string())
        throw std::runtime_error(std::string("hand_names.") + key +
                                 " must be a string");
      *out = h.at(key).get<std::string>();
    }
    doc.SetHandNames(std::move(names));
  }
  if (j.contains("source")) // v249
    doc.SetPartSource(partsource::FromJson(j.at("source")));
  if (j.contains("part_mass")) { // v280: what the whole part weighs
    const json& mj = j.at("part_mass");
    readctx::RefuseUnknownKeys(mj, {"mass_g", "from_source", "basis", "note"},
                               "part_mass");
    PartMass pm;
    if (mj.contains("mass_g"))
      pm.massG = mj.at("mass_g").get<double>();
    if (mj.contains("from_source")) {
      if (!mj.at("from_source").is_boolean() ||
          !mj.at("from_source").get<bool>())
        throw std::runtime_error("part_mass.from_source is true or absent");
      pm.fromSource = true;
    }
    if (mj.contains("basis")) {
      const std::string b = mj.at("basis").get<std::string>();
      if (!MassBasisFromString(b, pm.basis))
        throw std::runtime_error("part_mass: basis '" + b +
                                 "' is not one of: " + MassBasisList());
    }
    if (mj.contains("note"))
      pm.note = mj.at("note").get<std::string>();
    if (!pm.Any())
      throw std::runtime_error("part_mass sets neither mass_g nor "
                               "from_source");
    if (const std::string why = PartMassRefusal(pm); !why.empty())
      throw std::runtime_error("part_mass: " + why);
    doc.SetPartMass(std::move(pm));
  }
  if (j.contains("route")) { // v260: the route this part is the output of
    const json& rj = j.at("route");
    readctx::RefuseUnknownKeys(rj, {"assembly", "route"}, "route owner");
    doc.SetRouteOwner(
        {rj.at("assembly").get<uint64_t>(), rj.at("route").get<uint64_t>()});
  }
  if (j.contains("spring")) { // v294: the spring this part is the output of
    const json& sj = j.at("spring");
    readctx::RefuseUnknownKeys(sj, {"assembly", "spring"}, "spring owner");
    doc.SetSpringOwner(
        {sj.at("assembly").get<uint64_t>(), sj.at("spring").get<uint64_t>()});
    if (doc.RouteOwnerOf().IsSet())
      throw std::runtime_error("a part is the output of a route or of a "
                               "spring, not both");
  }
  if (j.contains("reference")) { // v275: whole-part reference flag
    const json& r = j.at("reference");
    if (!r.is_boolean())
      throw std::runtime_error("reference: expected boolean (true or false)");
    doc.SetReference(r.get<bool>());
  }
}

// Every asset an image or a Derived snapshot names must be in the store:
// one that is not is REFUSED, naming it. It used to be skipped, and the
// document loaded with an underlay or a snapshot body missing -- which the
// next save then wrote without it.
void RequireReferencedAssets(const Document& doc, const char* where) {
  for (const std::string& name : ReferencedAssets(doc))
    if (doc.GetAsset(name) == nullptr)
      throw std::runtime_error(std::string(where) + " has no '" + name +
                               "', which the document names");
}

} // namespace

std::unique_ptr<Document> LoadDir(const std::string& dirPath,
                                  std::string* error,
                                  const ProjectScope& scope) {
  namespace fs = std::filesystem;
  const fs::path dir(dirPath);
  try {
    std::error_code ec;
    if (!fs::is_regular_file(dir / "index.json", ec))
      readctx::Refuse("missing: this is not a Lobole document directory",
                      "index.json");
    const json index = ParseProjectFile(dir, "index.json");
    auto doc = std::make_unique<Document>();
    doc->SetProjectSymbols(scope.symbols);
    doc->SetProjectParameters(scope.parameters);
    readctx::InFile("index.json", [&] {
      CheckEnvelope(index, "part");
      readctx::RefuseUnknownKeys(index, kPartEnvelopeKeys, "part");
      ReadPartEnvelope(index, *doc);
    });
    // Feature files are found by their id prefix — the type suffix is
    // cosmetic and may lag a (hypothetical) rename.
    if (!index.contains("features"))
      readctx::Refuse("has no `features` list", "index.json");
    // Before the directory is scanned or one feature built: a part past the
    // limit would rebuild for hours, or past the machine's memory.
    if (index.at("features").is_array())
      readctx::RequirePartFeatureCount(index.at("features").size(),
                                       "index.json");
    Collection features = ScanCollection(dir, "features", "feature");
    const auto featureFiles =
        ListedFiles(index, "features", features, "feature");
    // One regeneration for the whole file, not one per feature (Document::
    // BulkEdit). The guard is released explicitly below — BEFORE the topology
    // results are stamped, since they must carry the settled version.
    auto bulk = std::make_optional<Document::BulkEdit>(*doc);
    for (const auto& [id, rel] : featureFiles)
      doc->AddFeature(ReadItem(dir, id, rel, [&](const json& j) {
        // Refs saved before pick counts carry none (v305).
        const PickCountsUnrecorded uncounted(index.value("version", 0) < 305);
        return FeatureFromJson(
            MigratedFeatureJson(j, index.value("version", 0)));
      }));
    readctx::InFile("index.json", [&] {
      RequireFeaturesKnownAt(*doc, index.value("version", 0));
    });
    // Reference-image bytes (v49) from assets/ into the doc store. Only
    // assets an image references are loaded, and every one must be there.
    // A missing one names the feature file that names it too: the damage
    // may be in that name, not in assets/.
    std::map<std::string, std::string> namedBy;
    for (size_t i = 0; i < featureFiles.size() && i < doc->FeatureCount(); i++)
      if (const Feature* f = doc->GetFeature(i))
        for (const std::string& name : ReferencedAssets(*f))
          namedBy.emplace(name, featureFiles[i].second);
    std::set<std::string> assetsOnDisk;
    std::error_code assetScanError;
    for (const auto& entry :
         fs::directory_iterator(dir / "assets", assetScanError))
      assetsOnDisk.insert(entry.path().filename().string());
    for (const std::string& name : ReferencedAssets(*doc)) {
      readctx::InFile("assets/" + name, [&] {
        RequireInside(dir, dir / "assets" / CheckedAssetName(name));
        std::ifstream ain(dir / "assets" / CheckedAssetName(name),
                          std::ios::binary);
        if (!ain || !assetsOnDisk.contains(name)) {
          const auto by = namedBy.find(name);
          throw std::runtime_error(
              "missing — " +
              (by != namedBy.end() ? by->second : std::string("the document")) +
              " names this asset, and a load without it would save the "
              "document back without it");
        }
        std::string data((std::istreambuf_iterator<char>(ain)),
                         std::istreambuf_iterator<char>());
        doc->SetAsset(name,
                      std::vector<unsigned char>(data.begin(), data.end()));
      });
    }
    // FEM studies (v29 to before v226): id-prefix files under studies/,
    // index order, each result (v33, v153) beside its study. Kept as read
    // for the open to move into a simulation (Document::TakeOldStudies).
    auto old = std::make_shared<fem::OldStudies>();
    {
      RefuseStudiesAt(index, "index.json");
      Collection studies = ScanCollection(dir, "studies", "study", ".result");
      for (const auto& [id, rel] :
           ListedFiles(index, "studies", studies, "study")) {
        old->studies.push_back(ReadItem(
            dir, id, rel, [](const json& j) { return StudyFromJson(j); }));
        const auto rit = studies.derived.find(id);
        if (rit == studies.derived.end())
          continue;
        if (auto rj = ReadResultFiles(dir, rit->second))
          if (auto rt = ReadDerived<fem::StudyRuntime>(
                  rit->second, [&] { return StudyResultFromJson(*rj); }))
            old->results.emplace(id, std::move(*rt));
      }
    }
    KeepOldStudies(*doc, std::move(old));
    // Configurations (v31): id-prefix files under configurations/, index order.
    {
      Collection configs =
          ScanCollection(dir, "configurations", "configuration");
      for (const auto& [id, rel] :
           ListedFiles(index, "configurations", configs, "configuration"))
        doc->RestoreConfiguration(ReadItem(dir, id, rel, [](const json& j) {
          return ConfigurationFromJson(j);
        }));
    }
    readctx::InFile("index.json", [&] {
      SetRollbackOf(*doc, index);
      // Apply the active configuration last so the final regeneration
      // reflects it.
      SetActive(*doc, index);
      doc->SetUnits(UnitsFromEnvelope(index)); // v64
    });
    // Adopt the baked bodies BEFORE the regeneration below: it is that
    // regeneration which decides whether they still describe the recipe.
    LoadGeometry(*doc, dirPath);
    bulk.reset(); // the one regeneration for everything loaded above
    LOG_INFO("Loaded document ({} features) from {}", doc->FeatureCount(),
             dirPath);
    return doc;
  } catch (const std::exception& e) {
    if (error)
      *error = dynamic_cast<const readctx::Error*>(&e) != nullptr
                   ? std::string(e.what())
                   : readctx::Named(e.what());
    LOG_ERROR("Failed to load project directory {}: {}", dirPath, e.what());
    return nullptr;
  }
}

// Assembly directory format (mirrors SaveDir): one file per occurrence named
// by its stable id, an ordered index written LAST, `kind: "assembly"`.
bool SaveAssemblyDir(const AssemblyDocument& asmDoc, const std::string& dirPath,
                     std::string* error) {
  namespace fs = std::filesystem;
  try {
    const fs::path dir(dirPath);
    const fs::path occDir = dir / "occurrences";
    fs::create_directories(occDir);

    json index = AssemblyEnvelope(asmDoc);
    index["occurrences"] = json::array();
    std::set<std::string> wantedOcc;
    for (const Occurrence& o : asmDoc.GetOccurrences()) {
      const std::string file =
          std::to_string(IdForFile(o.id, "occurrence", o.name)) + "-" +
          LabelSlug(o.name) + ".json";
      if (!WriteTextAtomic(occDir / file, OccurrenceToJson(o).dump(2) + "\n",
                           error))
        return false;
      index["occurrences"].push_back(o.id);
      wantedOcc.insert(file);
    }
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(occDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedOcc.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    // Mates mirror the occurrence block: one file per mate under mates/, the
    // ordered id list in the same index.json (written last). A v23 assembly
    // has none — the mates/ dir simply stays empty.
    const fs::path mateDir = dir / "mates";
    index["mates"] = json::array();
    if (!asmDoc.GetMates().empty())
      fs::create_directories(mateDir);
    std::set<std::string> wantedMate;
    for (const Mate& m : asmDoc.GetMates()) {
      const std::string file = std::to_string(IdForFile(m.id, "mate", m.name)) +
                               "-" + LabelSlug(m.name) + ".json";
      if (!WriteTextAtomic(mateDir / file, MateToJson(m).dump(2) + "\n", error))
        return false;
      index["mates"].push_back(m.id);
      wantedMate.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(mateDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedMate.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    // Exploded views (v27) mirror mates: file-per-view under exploded/, the
    // id list in the index. Both the key and the dir are absent when there
    // are none, so a v26 assembly stays byte-identical.
    const fs::path viewDir = dir / "exploded";
    if (!asmDoc.GetExplodedViews().empty()) {
      index["exploded"] = json::array();
      fs::create_directories(viewDir);
    }
    std::set<std::string> wantedView;
    for (const ExplodedView& v : asmDoc.GetExplodedViews()) {
      const std::string file = std::to_string(IdForFile(v.id, "view", v.name)) +
                               "-" + LabelSlug(v.name) + ".json";
      if (!WriteTextAtomic(viewDir / file, ExplodedViewToJson(v).dump(2) + "\n",
                           error))
        return false;
      index["exploded"].push_back(v.id);
      wantedView.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(viewDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedView.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    // Relations (v83) mirror exploded views: file-per-relation under
    // relations/, the id list in the index; both absent when there are none.
    const fs::path relDir = dir / "relations";
    if (!asmDoc.GetRelations().empty()) {
      index["relations"] = json::array();
      fs::create_directories(relDir);
    }
    std::set<std::string> wantedRel;
    for (const Relation& r : asmDoc.GetRelations()) {
      const std::string file =
          std::to_string(IdForFile(r.id, "relation", r.name)) + "-" +
          LabelSlug(r.name) + ".json";
      if (!WriteTextAtomic(relDir / file, RelationToJson(r).dump(2) + "\n",
                           error))
        return false;
      index["relations"].push_back(r.id);
      wantedRel.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(relDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedRel.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    // Clearance assertions (v97) mirror relations: file-per-assertion under
    // assertions/, the id list in the index; both absent when there are none.
    const fs::path assertDir = dir / "assertions";
    if (!asmDoc.GetAssertions().empty()) {
      index["assertions"] = json::array();
      fs::create_directories(assertDir);
    }
    std::set<std::string> wantedAssert;
    for (const ClearanceAssertion& a : asmDoc.GetAssertions()) {
      const std::string file =
          std::to_string(IdForFile(a.id, "assertion", a.name)) + "-" +
          LabelSlug(a.name) + ".json";
      if (!WriteTextAtomic(assertDir / file,
                           ClearanceAssertionToJson(a).dump(2) + "\n", error))
        return false;
      index["assertions"].push_back(a.id);
      wantedAssert.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(assertDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedAssert.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    // Joints (v250 to before v269) were files under joints/; they are
    // joint mates now, written with the mates, and the directory goes.
    fs::remove_all(dir / "joints", ec);

    // Routes (v260): file-per-route under routes/.
    const fs::path routeDir = dir / "routes";
    if (!asmDoc.GetRoutes().empty()) {
      index["routes"] = json::array();
      fs::create_directories(routeDir);
    }
    std::set<std::string> wantedRoute;
    for (const Route& rt : asmDoc.GetRoutes()) {
      const std::string base =
          std::to_string(IdForFile(rt.id, "route", rt.name)) + "-" +
          LabelSlug(rt.name);
      const std::string file = base + ".json";
      if (!WriteTextAtomic(routeDir / file, RouteToJson(rt).dump(2) + "\n",
                           error))
        return false;
      index["routes"].push_back(rt.id);
      wantedRoute.insert(file);
      // Its last solution beside it (v268), keyed, as a view keeps its
      // projection: an unchanged one is not rewritten
      // (docs/assemblies/routing.md#a-saved-solution).
      if (rt.solved && rt.solvedKey != 0 &&
          !WriteResultFiles(
              routeDir, base,
              RouteSolutionToJson(*rt.solved, rt.solvedKey, rt.solvedFieldKey),
              wantedRoute, error, ".solution"))
        return false;
    }
    PruneCollection(routeDir, wantedRoute);

    // Openings (v283): file-per-opening under openings/.
    const fs::path openingDir = dir / "openings";
    if (!asmDoc.GetOpenings().empty()) {
      index["openings"] = json::array();
      fs::create_directories(openingDir);
    }
    std::set<std::string> wantedOpening;
    for (const Opening& o : asmDoc.GetOpenings()) {
      const std::string file =
          std::to_string(IdForFile(o.id, "opening", o.name)) + "-" +
          LabelSlug(o.name) + ".json";
      if (!WriteTextAtomic(openingDir / file, OpeningToJson(o).dump(2) + "\n",
                           error))
        return false;
      index["openings"].push_back(o.id);
      wantedOpening.insert(file);
    }
    PruneCollection(openingDir, wantedOpening);

    // Assembly cuts (v296): file-per-cut under cuts/.
    const fs::path cutDir = dir / "cuts";
    if (!asmDoc.GetCuts().empty()) {
      index["cuts"] = json::array();
      fs::create_directories(cutDir);
    }
    std::set<std::string> wantedCut;
    for (const AssemblyCut& c : asmDoc.GetCuts()) {
      const std::string file =
          std::to_string(IdForFile(c.id, "assembly cut", c.name)) + "-" +
          LabelSlug(c.name) + ".json";
      if (!WriteTextAtomic(cutDir / file, AssemblyCutToJson(c).dump(2) + "\n",
                           error))
        return false;
      index["cuts"].push_back(c.id);
      wantedCut.insert(file);
    }
    PruneCollection(cutDir, wantedCut);

    // Motion studies (v87) mirror relations: file-per-study under motion/.
    const fs::path motionDir = dir / "motion";
    if (!asmDoc.GetMotionStudies().empty()) {
      index["motion"] = json::array();
      fs::create_directories(motionDir);
    }
    std::set<std::string> wantedMotion;
    for (const MotionStudy& s : asmDoc.GetMotionStudies()) {
      const std::string file =
          std::to_string(IdForFile(s.id, "motion", s.name)) + "-" +
          LabelSlug(s.name) + ".json";
      if (!WriteTextAtomic(motionDir / file,
                           MotionStudyToJson(s).dump(2) + "\n", error))
        return false;
      index["motion"].push_back(s.id);
      wantedMotion.insert(file);
      // Its result (v153), with the input hash that produced it.
      if (const auto result = asmDoc.MotionResult(s.id);
          result &&
          !WriteResultFiles(motionDir, file.substr(0, file.size() - 5),
                            MotionResultToJson(*result), wantedMotion, error))
        return false;
    }
    PruneCollection(motionDir, wantedMotion);

    // An assembly keeps no studies (v226); the studies/ of one saved
    // before is emptied, as a part's is.
    const fs::path asmStudyDir = dir / "studies";
    std::set<std::string> wantedStudies;
    PruneCollection(asmStudyDir, wantedStudies);

    // The sequence (v187): in the index, absent when it has no steps.
    if (!asmDoc.GetSequence().Empty())
      index["sequence"] = AssemblySequenceToJson(asmDoc.GetSequence());
    // Mass items (v280): in the index, absent when there are none.
    if (!asmDoc.GetMassItems().empty()) {
      index["mass_items"] = json::array();
      for (const MassItem& item : asmDoc.GetMassItems())
        index["mass_items"].push_back(MassItemToJson(item));
    }
    if (!asmDoc.GetMassGroups().empty()) // v280
      index["mass_groups"] = MassGroupsToJson(asmDoc.GetMassGroups());
    if (!asmDoc.GetReactionCases().empty()) { // v285
      index["reaction_cases"] = json::array();
      for (const ReactionCase& c : asmDoc.GetReactionCases())
        index["reaction_cases"].push_back(ReactionCaseToJson(c));
    }
    if (!asmDoc.GetSprings().empty()) { // v294
      index["springs"] = json::array();
      for (const Spring& sp : asmDoc.GetSprings())
        index["springs"].push_back(SpringToJson(sp));
    }

    // Configurations (v31): file-per-config + active id in the index; absent
    // when none so older assemblies stay byte-identical.
    if (asmDoc.ActiveConfiguration() != 0)
      index["active_configuration"] = asmDoc.ActiveConfiguration();
    const fs::path cfgDir = dir / "configurations";
    if (!asmDoc.GetConfigurations().empty()) {
      index["configurations"] = json::array();
      fs::create_directories(cfgDir);
    }
    std::set<std::string> wantedCfg;
    for (const Configuration& c : asmDoc.GetConfigurations()) {
      const std::string file =
          std::to_string(IdForFile(c.id, "configuration", c.name)) + "-" +
          LabelSlug(c.name) + ".json";
      if (!WriteTextAtomic(cfgDir / file, ConfigurationToJson(c).dump(2) + "\n",
                           error))
        return false;
      index["configurations"].push_back(c.id);
      wantedCfg.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(cfgDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedCfg.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    if (!WriteTextAtomic(dir / "index.json", index.dump(2) + "\n", error))
      return false;
    LOG_INFO("Saved assembly ({} occurrences, {} mates) to {}",
             asmDoc.OccurrenceCount(), asmDoc.MateCount(), dirPath);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return false;
  }
}

// What an assembly's envelope may hold, in either form (the single file
// carries its collections inline). `exploded_views` is a key some v55-v57
// files carry, always empty, that no build ever read.
constexpr std::initializer_list<std::string_view> kAssemblyEnvelopeKeys = {
    "format",
    "version",
    "kind",
    "units",
    "occurrences",
    "mates",
    "exploded",
    "relations",
    "motion",
    "studies",
    "assertions",
    "joints",
    "routes",
    "configurations",
    "active_configuration",
    "sequence",
    "exploded_views",
    "mass_items",
    "mass_groups",
    "openings",
    "reaction_cases",
    "springs",
    "cuts"};

// A mate's connectors read from a file older than prints (v201) take none:
// the face under a name may already be another than the one picked, and
// printing it now would bless that. A newer file's connector without one is
// on a face that needs none, or was never solved; it takes one when it is
// (docs/assemblies/README.md#a-mate-on-an-imported-face).
void PrintsFrom(AssemblyDocument& asmDoc, int version) {
  if (version >= 201)
    return;
  for (Mate& m : asmDoc.GetMates()) {
    m.a.anchor.takePrints = false;
    m.b.anchor.takePrints = false;
  }
}

// A file older than the fastener-mate mark (v274) said which mates
// fit_fastener made only by their name, "Bolted": read once here, as the
// mark (docs/assemblies/README.md#fasteners). A newer file's name is a
// label, and a renamed fastener mate keeps its mark.
void BoltedFromNames(AssemblyDocument& asmDoc, int version) {
  if (version >= 274)
    return;
  for (Mate& m : asmDoc.GetMates())
    if (m.type == MateType::Fastened && !m.joint &&
        !assembly::IsPatternMate(m) && m.name.starts_with("Bolted"))
      m.bolted = true;
}

void CheckAssemblyEnvelope(const json& j) {
  CheckEnvelope(j, "assembly");
  readctx::RefuseUnknownKeys(j, kAssemblyEnvelopeKeys, "assembly");
  RequireLists(j, {{"occurrences", 23}});
  if (j.contains("exploded_views") &&
      !(j.at("exploded_views").is_array() && j.at("exploded_views").empty()))
    throw std::runtime_error("`exploded_views` is not read by any build "
                             "(the exploded views are `exploded`), and this "
                             "one is not empty");
}

std::unique_ptr<AssemblyDocument> LoadAssemblyDir(const std::string& dirPath,
                                                  std::string* error) {
  namespace fs = std::filesystem;
  const fs::path dir(dirPath);
  try {
    std::error_code ec;
    if (!fs::is_regular_file(dir / "index.json", ec))
      readctx::Refuse("missing: this is not a Lobole document directory",
                      "index.json");
    const json index = ParseProjectFile(dir, "index.json");
    readctx::InFile("index.json", [&] { CheckAssemblyEnvelope(index); });

    // Each collection's files are found by their id prefix — the label
    // suffix is cosmetic and may lag a rename — and loaded in index order.
    // A collection a version predates has no key, so its loop is empty.
    // Each item converts inside its own file's context, so a refusal names
    // the file: the json goes in with the name it came from.
    const auto convertAll = [&](const char* sub, const char* key,
                                const char* what, auto&& convert) {
      Collection c = ScanCollection(dir, sub, what);
      for (const auto& [id, rel] : ListedFiles(index, key, c, what))
        ReadItem(dir, id, rel, [&](const json& j) {
          convert(j);
          return 0;
        });
    };
    auto asmDoc = std::make_unique<AssemblyDocument>();
    uint64_t maxId = 0;
    convertAll("occurrences", "occurrences", "occurrence", [&](const json& j) {
      Occurrence o = OccurrenceFromJson(j);
      maxId = std::max(maxId, o.id);
      asmDoc->GetOccurrences().push_back(std::move(o));
    });
    // Mates (v24) share the id space with occurrences, as every collection
    // below does: the counter is pinned past the highest of them all.
    convertAll("mates", "mates", "mate", [&](const json& j) {
      Mate m = MateFromJson(j);
      maxId = std::max(maxId, m.id);
      asmDoc->GetMates().push_back(std::move(m));
    });
    convertAll("exploded", "exploded", "exploded view", [&](const json& j) {
      ExplodedView v = ExplodedViewFromJson(j);
      maxId = std::max(maxId, v.id);
      asmDoc->GetExplodedViews().push_back(std::move(v));
    });
    convertAll("relations", "relations", "relation", [&](const json& j) {
      Relation r = RelationFromJson(j);
      maxId = std::max(maxId, r.id);
      asmDoc->GetRelations().push_back(std::move(r));
    });
    convertAll("assertions", "assertions", "assertion", [&](const json& j) {
      ClearanceAssertion a = ClearanceAssertionFromJson(j);
      maxId = std::max(maxId, a.id);
      asmDoc->GetAssertions().push_back(std::move(a));
    });
    // Joints (v250 to before v269): joint mates now, read as such
    // (docs/assemblies/README.md#joints-and-attachment).
    if (index.contains("joints") && index.value("version", 0) >= 269)
      readctx::Refuse("a joint is a mate carrying `joint` since this "
                      "version; `joints` is not read",
                      "index.json");
    convertAll("joints", "joints", "joint", [&](const json& j) { // v250
      Mate m = JointMateFromOldJson(j);
      maxId = std::max(maxId, m.id);
      asmDoc->GetMates().push_back(std::move(m));
    });
    // Routes (v260); a saved solution (v268) beside its route, read back
    // with its keys for the next solve to compare
    // (docs/assemblies/routing.md#a-saved-solution). One that does not
    // read is dropped and reported, and the route builds.
    {
      Collection c = ScanCollection(dir, "routes", "route", ".solution");
      for (const auto& [id, rel] : ListedFiles(index, "routes", c, "route")) {
        Route rt = ReadItem(dir, id, rel,
                            [](const json& j) { return RouteFromJson(j); });
        maxId = std::max(maxId, rt.id);
        if (const auto sit = c.derived.find(rt.id); sit != c.derived.end())
          if (const auto sj = ReadResultFiles(dir, sit->second)) {
            uint64_t key = 0, fieldKey = 0;
            if (auto solved = ReadDerived<std::shared_ptr<const route::Solved>>(
                    sit->second,
                    [&] {
                      return RouteSolutionFromJson(*sj, sit->second, &key,
                                                   &fieldKey);
                    });
                solved && *solved) {
              rt.solved = std::move(*solved);
              rt.solvedKey = key;
              rt.solvedFieldKey = fieldKey;
            }
          }
        asmDoc->GetRoutes().push_back(std::move(rt));
      }
      CheckRouteBundles(asmDoc->GetRoutes(), &c.items);
    }
    // Openings (v283).
    convertAll("openings", "openings", "opening", [&](const json& j) {
      Opening o = OpeningFromJson(j);
      maxId = std::max(maxId, o.id);
      asmDoc->GetOpenings().push_back(std::move(o));
    });
    // Assembly cuts (v296).
    convertAll("cuts", "cuts", "assembly cut", [&](const json& j) {
      AssemblyCut c = AssemblyCutFromJson(j);
      maxId = std::max(maxId, c.id);
      asmDoc->RestoreCut(std::move(c));
    });
    // Motion studies (v87); a result (v153) beside its study, read current
    // or stale by the app, which can resolve the parts its input hash reads
    // (ui::AdoptSavedMotionResults).
    {
      Collection c = ScanCollection(dir, "motion", "motion study", ".result");
      for (const auto& [id, rel] :
           ListedFiles(index, "motion", c, "motion study")) {
        ReadItem(dir, id, rel, [&](const json& j) {
          MotionStudy s = MotionStudyFromJson(j);
          maxId = std::max(maxId, s.id);
          asmDoc->GetMotionStudies().push_back(std::move(s));
          return 0;
        });
        const auto rit = c.derived.find(id);
        if (rit == c.derived.end())
          continue;
        if (auto rj = ReadResultFiles(dir, rit->second))
          if (auto r = ReadDerived<motion::Result>(
                  rit->second, [&] { return MotionResultFromJson(*rj); }))
            asmDoc->StoreMotionResult(
                id, std::make_shared<const motion::Result>(std::move(*r)));
      }
    }
    asmDoc->EnsureNextIdAtLeast(maxId + 1);
    // FEM studies (v106 to before v226), a result (v153) beside each: kept
    // as read for the open to move into simulations.
    {
      RefuseStudiesAt(index, "index.json");
      auto old = std::make_shared<fem::OldStudies>();
      Collection c = ScanCollection(dir, "studies", "study", ".result");
      for (const auto& [id, rel] : ListedFiles(index, "studies", c, "study")) {
        old->studies.push_back(ReadItem(
            dir, id, rel, [](const json& j) { return StudyFromJson(j); }));
        const auto rit = c.derived.find(id);
        if (rit == c.derived.end())
          continue;
        if (auto rj = ReadResultFiles(dir, rit->second))
          if (auto rt = ReadDerived<fem::StudyRuntime>(
                  rit->second, [&] { return StudyResultFromJson(*rj); }))
            old->results.emplace(id, std::move(*rt));
      }
      KeepOldStudies(*asmDoc, std::move(old));
    }
    // Configurations (v31).
    convertAll("configurations", "configurations", "configuration",
               [&](const json& j) {
                 asmDoc->RestoreConfiguration(ConfigurationFromJson(j));
               });
    readctx::InFile("index.json", [&] {
      SetActive(*asmDoc, index);
      if (index.contains("sequence")) // v187
        asmDoc->SetSequence(AssemblySequenceFromJson(index.at("sequence")));
      for (const json& x : index.value("mass_items", json::array())) // v280
        asmDoc->RestoreMassItem(MassItemFromJson(x));
      if (index.contains("mass_groups")) // v280
        asmDoc->SetMassGroups(MassGroupsFromJson(index.at("mass_groups")));
      for (const json& x : index.value("reaction_cases", json::array()))
        asmDoc->RestoreReactionCase(ReactionCaseFromJson(x)); // v285
      for (const json& x : index.value("springs", json::array()))
        asmDoc->RestoreSpring(SpringFromJson(x)); // v294
      asmDoc->SetUnits(UnitsFromEnvelope(index)); // v64
    });
    PrintsFrom(*asmDoc, index.value("version", 0));
    BoltedFromNames(*asmDoc, index.value("version", 0));

    LOG_INFO("Loaded assembly ({} occurrences, {} mates) from {}",
             asmDoc->OccurrenceCount(), asmDoc->MateCount(), dirPath);
    return asmDoc;
  } catch (const std::exception& e) {
    if (error)
      *error = dynamic_cast<const readctx::Error*>(&e) != nullptr
                   ? std::string(e.what())
                   : readctx::Named(e.what());
    LOG_ERROR("Failed to load assembly directory {}: {}", dirPath, e.what());
    return nullptr;
  }
}

} // namespace

// The single-file form of a part: its envelope, features, configurations
// and (with `assetBytes`) its reference images base64. Without, each image
// is its size and a hash of its bytes: what DocumentFingerprint compares.
static json SingleFileJson(const Document& doc, bool assetBytes) {
  json j = DocumentEnvelope(doc);
  j["features"] = json::array();
  for (const auto& feature : doc.GetFeatures()) {
    j["features"].push_back(FeatureToJson(*feature));
  }
  // Configurations (v31), inline (the active id is in the envelope above).
  if (!doc.GetConfigurations().empty()) {
    j["configurations"] = json::array();
    for (const Configuration& c : doc.GetConfigurations())
      j["configurations"].push_back(ConfigurationToJson(c));
  }
  // Reference-image bytes (v49) base64 under a document-root "assets" map so
  // the single-file form stays self-contained. Absent when there are none.
  json assets = json::object();
  for (const std::string& name : ReferencedAssets(doc)) {
    const std::vector<unsigned char>* bytes = doc.GetAsset(name);
    if (bytes == nullptr) // an empty one is written too (see SaveDir)
      continue;
    if (assetBytes)
      assets[name] = Base64Encode(*bytes);
    else
      assets[name] = {
          bytes->size(),
          std::hash<std::string_view>{}(std::string_view(
              reinterpret_cast<const char*>(bytes->data()), bytes->size()))};
  }
  if (!assets.empty())
    j["assets"] = std::move(assets);
  return j;
}

static bool SaveImpl(const Document& doc, const std::string& path,
                     std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return SaveDir(doc, normalized, error);
  }
  try {
    json j = SingleFileJson(doc, /*assetBytes=*/true);
    std::ofstream out(path);
    if (!out) {
      if (error)
        *error = "Cannot open file for writing: " + path;
      return false;
    }
    out << j.dump(2) << "\n";
    LOG_INFO("Saved document ({} features) to {}", doc.FeatureCount(), path);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    LOG_ERROR("Failed to save document to {}: {}", path, e.what());
    return false;
  }
}

namespace {

// Converts one item of a single-file document's inline list, naming it in a
// refusal: "features[3]: Fillet: radius: ...". The file is the caller's.
template <class F> decltype(auto) AtItem(const char* key, size_t i, F&& fn) {
  try {
    return fn();
  } catch (const readctx::Error&) {
    throw;
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string(key) + "[" + std::to_string(i) +
                             "]: " + e.what());
  }
}

// An inline list of a single-file document: absent is empty, anything but
// an array is refused, and so is an id two of its items carry -- the
// single-file half of the merge hazard the directory form refuses as two
// files claiming one id (ScanCollection). Checked before any item is
// built, so a list grown to a million copies of one item is refused at its
// second.
json InlineList(const json& j, const char* key) {
  const json list = j.value(key, json::array());
  if (!list.is_array())
    throw std::runtime_error(std::string("`") + key + "` is a list, not " +
                             list.type_name());
  std::map<uint64_t, size_t> seen;
  const bool v1Items = std::string_view(key) == "features";
  for (size_t i = 0; i < list.size(); i++) {
    const json& item = list[i];
    // Only a v1 feature comes without an id (the document gives it one);
    // any other item without one would be saved as id 0, which nothing
    // can read back.
    if (item.is_object() && !item.contains("id") && !v1Items)
      throw std::runtime_error(std::string(key) + "[" + std::to_string(i) +
                               "] has no id");
    if (!item.is_object() || !item.contains("id"))
      continue;
    // A fraction or a negative id would read as another whole one (1.5 as
    // 1), and two items could then share it.
    if (!readctx::IsWhole(item.at("id")))
      throw std::runtime_error(std::string(key) + "[" + std::to_string(i) +
                               "]: its id " + item.at("id").dump() +
                               " is not a whole number");
    const uint64_t id = item.at("id").get<uint64_t>();
    // A v1 feature has none, which reads as 0 and gets one; anything else
    // with 0 lost its id, and every reference to it resolves to nothing.
    if (id == 0) {
      if (std::string_view(key) == "features")
        continue;
      throw std::runtime_error(std::string(key) + "[" + std::to_string(i) +
                               "] has id 0, which no item has");
    }
    const auto [it, inserted] = seen.emplace(id, i);
    if (!inserted)
      throw std::runtime_error(
          std::string(key) + "[" + std::to_string(i) + "] has id " +
          std::to_string(id) + ", which " + key + "[" +
          std::to_string(it->second) +
          "] has too — a merge kept both; renumber one of them");
  }
  return list;
}

// The error a load returns: already named, or named here.
std::string LoadError(const std::exception& e) {
  return dynamic_cast<const readctx::Error*>(&e) != nullptr
             ? std::string(e.what())
             : readctx::Named(e.what());
}

} // namespace

static std::unique_ptr<Document> LoadImpl(const std::string& path,
                                          std::string* error,
                                          const ProjectScope& scope) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return LoadDir(normalized, error, scope);
  }
  try {
    return readctx::InFile(
        std::filesystem::path(path).filename().string(), [&] {
          const json j = ParseFileText(path);
          CheckEnvelope(j, "part");
          readctx::RefuseUnknownKeys(j, WithKeys(kPartEnvelopeKeys, {"assets"}),
                                     "part");
          // Before one feature is built (kMaxPartFeatures).
          if (j.contains("features") && j.at("features").is_array())
            readctx::RequirePartFeatureCount(j.at("features").size());
          auto doc = std::make_unique<Document>();
          doc->SetProjectSymbols(scope.symbols);
          doc->SetProjectParameters(scope.parameters);
          // Parameters first: features' expressions evaluate against them
          // on the regeneration each AddFeature triggers.
          ReadPartEnvelope(j, *doc);
          // Assets (v49 image bytes, v84 derived snapshots): decode the
          // base64 "assets" map into the doc store BEFORE the features
          // regenerate — a Derived feature reads its B-Reps from it during
          // Execute.
          if (j.contains("assets")) {
            if (!j.at("assets").is_object())
              throw std::runtime_error("`assets` maps a name to its bytes");
            for (const auto& [name, b64] : j.at("assets").items())
              doc->SetAsset(CheckedAssetName(name),
                            Base64Decode(b64.get<std::string>()));
          }
          if (!j.contains("features"))
            throw std::runtime_error("has no `features` list");
          {
            Document::BulkEdit bulk(*doc); // one regeneration, not one each
            const json features = InlineList(j, "features");
            // A feature without an id (a v1 part's, a hand-written file's,
            // or one whose id was lost) takes the next the document has
            // that no feature of the file holds: the next alone was one a
            // later feature held, and the save did not load.
            std::set<uint64_t> held;
            for (const json& f : features)
              if (f.is_object() && f.contains("id") &&
                  f.at("id").is_number_unsigned())
                held.insert(f.at("id").get<uint64_t>());
            for (size_t i = 0; i < features.size(); i++)
              doc->AddFeature(AtItem("features", i, [&] {
                const PickCountsUnrecorded uncounted(j.value("version", 0) <
                                                     305);
                json fj =
                    MigratedFeatureJson(features[i], j.value("version", 0));
                if (fj.is_object() && (!fj.contains("id") ||
                                       (fj.at("id").is_number_unsigned() &&
                                        fj.at("id").get<uint64_t>() == 0))) {
                  uint64_t id = doc->AllocateId();
                  while (held.contains(id))
                    id = doc->AllocateId();
                  fj["id"] = id;
                }
                return FeatureFromJson(fj);
              }));
            RequireFeaturesKnownAt(*doc, j.value("version", 0));
          }
          RequireReferencedAssets(*doc, "`assets`");
          // An asset nothing names is not written back: the save keeps
          // only what an image or a snapshot names.
          if (j.contains("assets")) {
            const std::set<std::string> named = ReferencedAssets(*doc);
            for (const auto& [name, b64] : j.at("assets").items())
              if (!named.contains(name))
                readctx::Dropped("/assets/" + name,
                                 "no image or snapshot names this asset, so "
                                 "a save does not keep it",
                                 false);
          }
          // FEM studies (v29 to before v226), kept for the open to move.
          RefuseStudiesAt(j, nullptr);
          const json studies = InlineList(j, "studies");
          auto old = std::make_shared<fem::OldStudies>();
          for (size_t i = 0; i < studies.size(); i++)
            old->studies.push_back(AtItem(
                "studies", i, [&] { return StudyFromJson(studies[i]); }));
          KeepOldStudies(*doc, std::move(old));
          const json configs = InlineList(j, "configurations"); // v31
          for (size_t i = 0; i < configs.size(); i++)
            doc->RestoreConfiguration(AtItem("configurations", i, [&] {
              return ConfigurationFromJson(configs[i]);
            }));
          SetRollbackOf(*doc, j); // v19; absent = end
          SetActive(*doc, j);
          doc->SetUnits(UnitsFromEnvelope(j)); // v64
          LOG_INFO("Loaded document ({} features) from {}", doc->FeatureCount(),
                   path);
          return doc;
        });
  } catch (const std::exception& e) {
    if (error)
      *error = LoadError(e);
    LOG_ERROR("Failed to load document from {}: {}", path, e.what());
    return nullptr;
  }
}

static json SingleFileAssemblyJson(const AssemblyDocument& asmDoc) {
  json j = AssemblyEnvelope(asmDoc);
  j["occurrences"] = json::array();
  for (const Occurrence& o : asmDoc.GetOccurrences()) {
    j["occurrences"].push_back(OccurrenceToJson(o));
  }
  j["mates"] = json::array();
  for (const Mate& m : asmDoc.GetMates()) {
    j["mates"].push_back(MateToJson(m));
  }
  if (!asmDoc.GetExplodedViews().empty()) { // absent when none (v27)
    j["exploded"] = json::array();
    for (const ExplodedView& v : asmDoc.GetExplodedViews())
      j["exploded"].push_back(ExplodedViewToJson(v));
  }
  if (!asmDoc.GetRelations().empty()) { // absent when none (v83)
    j["relations"] = json::array();
    for (const Relation& r : asmDoc.GetRelations())
      j["relations"].push_back(RelationToJson(r));
  }
  if (!asmDoc.GetMotionStudies().empty()) { // absent when none (v87)
    j["motion"] = json::array();
    for (const MotionStudy& s : asmDoc.GetMotionStudies())
      j["motion"].push_back(MotionStudyToJson(s));
  }
  if (!asmDoc.GetAssertions().empty()) { // absent when none (v97)
    j["assertions"] = json::array();
    for (const ClearanceAssertion& a : asmDoc.GetAssertions())
      j["assertions"].push_back(ClearanceAssertionToJson(a));
  }
  if (!asmDoc.GetRoutes().empty()) { // absent when none (v260)
    j["routes"] = json::array();
    for (const Route& rt : asmDoc.GetRoutes())
      j["routes"].push_back(RouteToJson(rt));
  }
  if (!asmDoc.GetOpenings().empty()) { // absent when none (v283)
    j["openings"] = json::array();
    for (const Opening& o : asmDoc.GetOpenings())
      j["openings"].push_back(OpeningToJson(o));
  }
  if (!asmDoc.GetCuts().empty()) { // absent when none (v296)
    j["cuts"] = json::array();
    for (const AssemblyCut& c : asmDoc.GetCuts())
      j["cuts"].push_back(AssemblyCutToJson(c));
  }
  if (!asmDoc.GetSequence().Empty()) // v187
    j["sequence"] = AssemblySequenceToJson(asmDoc.GetSequence());
  if (!asmDoc.GetMassItems().empty()) { // v280
    j["mass_items"] = json::array();
    for (const MassItem& item : asmDoc.GetMassItems())
      j["mass_items"].push_back(MassItemToJson(item));
  }
  if (!asmDoc.GetMassGroups().empty()) // v280
    j["mass_groups"] = MassGroupsToJson(asmDoc.GetMassGroups());
  if (!asmDoc.GetReactionCases().empty()) { // v285
    j["reaction_cases"] = json::array();
    for (const ReactionCase& c : asmDoc.GetReactionCases())
      j["reaction_cases"].push_back(ReactionCaseToJson(c));
  }
  if (!asmDoc.GetSprings().empty()) { // v294
    j["springs"] = json::array();
    for (const Spring& sp : asmDoc.GetSprings())
      j["springs"].push_back(SpringToJson(sp));
  }
  if (asmDoc.ActiveConfiguration() != 0) // v31
    j["active_configuration"] = asmDoc.ActiveConfiguration();
  if (!asmDoc.GetConfigurations().empty()) {
    j["configurations"] = json::array();
    for (const Configuration& c : asmDoc.GetConfigurations())
      j["configurations"].push_back(ConfigurationToJson(c));
  }
  return j;
}

static bool SaveAssemblyImpl(const AssemblyDocument& asmDoc,
                             const std::string& path, std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return SaveAssemblyDir(asmDoc, normalized, error);
  }
  try {
    const json j = SingleFileAssemblyJson(asmDoc);
    std::ofstream out(path);
    if (!out) {
      if (error)
        *error = "Cannot open file for writing: " + path;
      return false;
    }
    out << j.dump(2) << "\n";
    LOG_INFO("Saved assembly ({} occurrences) to {}", asmDoc.OccurrenceCount(),
             path);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    LOG_ERROR("Failed to save assembly to {}: {}", path, e.what());
    return false;
  }
}

static std::unique_ptr<AssemblyDocument>
LoadAssemblyImpl(const std::string& path, std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return LoadAssemblyDir(normalized, error);
  }
  try {
    return readctx::InFile(
        std::filesystem::path(path).filename().string(), [&] {
          const json j = ParseFileText(path);
          CheckAssemblyEnvelope(j);
          auto asmDoc = std::make_unique<AssemblyDocument>();
          uint64_t maxId = 0;
          // Each list in the order the directory form loads them; every
          // id shares one counter, pinned past the highest of them all.
          const auto each = [&](const char* key, auto&& convert) {
            const json list = InlineList(j, key);
            for (size_t i = 0; i < list.size(); i++)
              AtItem(key, i, [&] {
                convert(list[i]);
                return 0;
              });
          };
          each("occurrences", [&](const json& x) {
            Occurrence o = OccurrenceFromJson(x);
            maxId = std::max(maxId, o.id);
            asmDoc->GetOccurrences().push_back(std::move(o));
          });
          each("mates", [&](const json& x) {
            Mate m = MateFromJson(x);
            maxId = std::max(maxId, m.id);
            asmDoc->GetMates().push_back(std::move(m));
          });
          each("exploded", [&](const json& x) {
            ExplodedView v = ExplodedViewFromJson(x);
            maxId = std::max(maxId, v.id);
            asmDoc->GetExplodedViews().push_back(std::move(v));
          });
          each("relations", [&](const json& x) {
            Relation r = RelationFromJson(x);
            maxId = std::max(maxId, r.id);
            asmDoc->GetRelations().push_back(std::move(r));
          });
          each("motion", [&](const json& x) {
            MotionStudy s = MotionStudyFromJson(x);
            maxId = std::max(maxId, s.id);
            asmDoc->GetMotionStudies().push_back(std::move(s));
          });
          // FEM studies (v106 to before v226), kept for the open to move.
          RefuseStudiesAt(j, nullptr);
          auto old = std::make_shared<fem::OldStudies>();
          each("studies", [&](const json& x) {
            old->studies.push_back(StudyFromJson(x));
          });
          KeepOldStudies(*asmDoc, std::move(old));
          each("assertions", [&](const json& x) {
            ClearanceAssertion a = ClearanceAssertionFromJson(x);
            maxId = std::max(maxId, a.id);
            asmDoc->GetAssertions().push_back(std::move(a));
          });
          // Joints (v250 to before v269): joint mates now.
          if (j.contains("joints") && j.value("version", 0) >= 269)
            throw std::runtime_error("a joint is a mate carrying `joint` "
                                     "since this version; `joints` is not "
                                     "read");
          each("joints", [&](const json& x) { // v250
            Mate m = JointMateFromOldJson(x);
            maxId = std::max(maxId, m.id);
            asmDoc->GetMates().push_back(std::move(m));
          });
          each("routes", [&](const json& x) { // v260
            Route rt = RouteFromJson(x);
            maxId = std::max(maxId, rt.id);
            asmDoc->GetRoutes().push_back(std::move(rt));
          });
          CheckRouteBundles(asmDoc->GetRoutes());
          each("openings", [&](const json& x) { // v283
            Opening o = OpeningFromJson(x);
            maxId = std::max(maxId, o.id);
            asmDoc->GetOpenings().push_back(std::move(o));
          });
          each("cuts", [&](const json& x) { // v296
            AssemblyCut c = AssemblyCutFromJson(x);
            maxId = std::max(maxId, c.id);
            asmDoc->RestoreCut(std::move(c));
          });
          asmDoc->EnsureNextIdAtLeast(maxId + 1);
          each("configurations", [&](const json& x) { // v31
            asmDoc->RestoreConfiguration(ConfigurationFromJson(x));
          });
          SetActive(*asmDoc, j);
          if (j.contains("sequence")) // v187
            asmDoc->SetSequence(AssemblySequenceFromJson(j.at("sequence")));
          each("mass_items", [&](const json& x) { // v280
            asmDoc->RestoreMassItem(MassItemFromJson(x));
          });
          if (j.contains("mass_groups")) // v280
            asmDoc->SetMassGroups(MassGroupsFromJson(j.at("mass_groups")));
          each("reaction_cases", [&](const json& x) { // v285
            asmDoc->RestoreReactionCase(ReactionCaseFromJson(x));
          });
          each("springs", [&](const json& x) { // v294
            asmDoc->RestoreSpring(SpringFromJson(x));
          });
          asmDoc->SetUnits(UnitsFromEnvelope(j)); // v64
          PrintsFrom(*asmDoc, j.value("version", 0));
          BoltedFromNames(*asmDoc, j.value("version", 0));
          LOG_INFO("Loaded assembly ({} occurrences, {} mates) from {}",
                   asmDoc->OccurrenceCount(), asmDoc->MateCount(), path);
          return asmDoc;
        });
  } catch (const std::exception& e) {
    if (error)
      *error = LoadError(e);
    LOG_ERROR("Failed to load assembly from {}: {}", path, e.what());
    return nullptr;
  }
}

// ---- Drawings (v30) --------------------------------------------------------
// A drawing serializes like a part/assembly: kind:"drawing", the sheet inline,
// one file per view and per dim in the dir format. Projected geometry and
// measured dimension values are derived, never stored (design doc §2).

namespace {

json SheetJson(const Sheet& s) {
  json tb = json::object();
  const TitleBlock& t = s.titleBlock;
  if (!t.project.empty())
    tb["project"] = t.project;
  if (!t.document.empty())
    tb["document"] = t.document;
  if (!t.author.empty())
    tb["author"] = t.author;
  if (!t.date.empty())
    tb["date"] = t.date;
  if (!t.notes.empty())
    tb["notes"] = t.notes;
  if (!t.material.empty()) // v147
    tb["material"] = t.material;
  if (!t.scale.empty()) // v147
    tb["scale"] = t.scale;
  json j = {{"id", s.id},
            {"name", s.name},
            {"size", SheetSizeToString(s.size)},
            {"landscape", s.landscape}};
  if (!tb.empty())
    j["title_block"] = std::move(tb);
  return j;
}

// One sheet of `sheets` (v297), or the lone `sheet` object of a drawing
// written before it (`legacy`: no id or name, which the loader gives).
Sheet SheetFromJson(const json& j, bool legacy) {
  if (!j.is_object())
    throw std::runtime_error("a sheet is an object {id, name, size, "
                             "landscape, title_block}");
  if (legacy)
    readctx::RefuseUnknownKeys(j, {"size", "landscape", "title_block"},
                               "sheet");
  else
    readctx::RefuseUnknownKeys(
        j, {"id", "name", "size", "landscape", "title_block"}, "sheet");
  Sheet s;
  if (!legacy) {
    if (!j.contains("id") || !readctx::IsWhole(j.at("id")) ||
        j.at("id").get<uint64_t>() == 0)
      throw std::runtime_error("a sheet's `id` is a whole number above 0");
    s.id = j.at("id").get<uint64_t>();
    s.name = j.value("name", std::string{});
  }
  // Unknown here used to leave `s.size` at its default: an A2 sheet loaded
  // as A4 with no complaint, and every view's placement and scale was then
  // relative to different paper. The dimension-kind loader below and
  // ParseSheetSizeOrThrow on the RPC side already refuse; this is the same
  // rule, finally applied to the whole loader.
  const std::string sizeStr = j.value("size", std::string("a4"));
  if (!SheetSizeFromString(sizeStr, s.size))
    throw std::runtime_error("unknown sheet size '" + sizeStr +
                             "' (expected one of: a4, a3, a2, a1, a0, letter)");
  s.landscape = j.value("landscape", true);
  const json tb = j.value("title_block", json::object());
  readctx::RefuseUnknownKeys(
      tb,
      {"project", "document", "author", "date", "notes", "material", "scale"},
      "title_block");
  s.titleBlock.project = tb.value("project", std::string{});
  s.titleBlock.document = tb.value("document", std::string{});
  s.titleBlock.author = tb.value("author", std::string{});
  s.titleBlock.date = tb.value("date", std::string{});
  s.titleBlock.notes = tb.value("notes", std::string{});
  s.titleBlock.material = tb.value("material", std::string{});
  s.titleBlock.scale = tb.value("scale", std::string{});
  return s;
}

json ProjRefJson(const ProjRef& r) {
  json j = {{"view", r.viewId}, {"end", r.end}};
  if (r.occurrenceId)
    j["occurrence"] = r.occurrenceId;
  if (r.edge.IsSet())
    j["edge"] = ElementRefJson(r.edge);
  if (r.silFace.IsSet())
    j["sil_face"] = ElementRefJson(r.silFace);
  if (!r.extreme.empty()) // v134
    j["extreme"] = r.extreme;
  return j;
}

ProjRef ProjRefFromJson(const json& j) {
  readctx::RefuseUnknownKeys(
      j, {"view", "end", "occurrence", "edge", "sil_face", "extreme"},
      "dimension ref");
  ProjRef r;
  r.viewId = j.value("view", uint64_t{0});
  r.occurrenceId = j.value("occurrence", uint64_t{0});
  r.end = j.value("end", 0);
  r.extreme = j.value("extreme", std::string{});
  if (!IsProjRefExtreme(r.extreme))
    throw std::runtime_error("unknown dimension ref extreme '" + r.extreme +
                             "' (expected left, right, top or bottom)");
  if (j.contains("edge"))
    r.edge = ElementRefFromJson(j.at("edge"));
  RequireSetOrEmpty(r.edge, "dimension ref edge");
  if (j.contains("sil_face"))
    r.silFace = ElementRefFromJson(j.at("sil_face"));
  RequireSetOrEmpty(r.silFace, "dimension ref sil_face");
  return r;
}

// What a drawing's envelope may hold, in either form.
void CheckDrawingEnvelope(const json& j) {
  CheckEnvelope(j, "drawing");
  readctx::RefuseUnknownKeys(j,
                             {"format", "version", "kind", "sheet", "sheets",
                              "views", "dims", "notes"},
                             "drawing");
  RequireLists(j, {{"views", 30}, {"dims", 30}});
}

json SheetsJson(const DrawingDocument& dwg) {
  json a = json::array();
  for (const Sheet& s : dwg.GetSheets())
    a.push_back(SheetJson(s));
  return a;
}

// The sheets of an envelope into `dwg` (v297): `sheets`, or a drawing
// written before them, whose one `sheet` becomes "Sheet 1" (`*legacy` is
// set, and every view and note is then put on it).
void SheetsFromJson(const json& j, DrawingDocument& dwg, bool* legacy) {
  if (j.contains("sheet") && j.contains("sheets"))
    throw std::runtime_error("a drawing has `sheets` or, written before "
                             "them, one `sheet`; this one has both");
  *legacy = !j.contains("sheets");
  std::vector<Sheet>& sheets = dwg.GetSheets();
  if (*legacy) {
    Sheet s = SheetFromJson(j.value("sheet", json::object()), true);
    s.id = sheets.front().id;
    s.name = sheets.front().name;
    sheets.front() = std::move(s);
    return;
  }
  const json& a = j.at("sheets");
  if (!a.is_array() || a.empty())
    throw std::runtime_error("`sheets` is a list of at least one sheet");
  sheets.clear();
  uint64_t maxId = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    Sheet s = AtItem("sheets", i, [&] { return SheetFromJson(a[i], false); });
    if (dwg.FindSheet(s.id))
      throw std::runtime_error("two sheets have the id " +
                               std::to_string(s.id));
    if (const std::string why = dwg.WhySheetNameRefused(s.id, s.name);
        !why.empty())
      throw std::runtime_error("sheet " + std::to_string(s.id) + ": " + why);
    maxId = std::max(maxId, s.id);
    sheets.push_back(std::move(s));
  }
  dwg.EnsureNextSheetIdAtLeast(maxId + 1);
}

// After the views and notes are read: a legacy drawing's all go on its one
// sheet; otherwise each must name a sheet the drawing has.
void PlaceOnSheets(DrawingDocument& dwg, bool legacy) {
  const uint64_t first = dwg.GetSheets().front().id;
  const auto check = [&](uint64_t& sheet, const std::string& what) {
    if (legacy) {
      sheet = first;
      return;
    }
    if (!dwg.FindSheet(sheet))
      throw std::runtime_error(what +
                               (sheet == 0
                                    ? " names no `sheet`"
                                    : " is on sheet " + std::to_string(sheet) +
                                          ", which the drawing does not have") +
                               " (its sheets: " + dwg.SheetList() + ")");
  };
  for (DrawingView& v : dwg.GetViews())
    check(v.sheetId, "view " + std::to_string(v.id));
  for (DrawingNote& n : dwg.GetNotes())
    if (n.viewId == 0)
      check(n.sheetId, "note " + std::to_string(n.id));
}

json DrawingEnvelope() {
  json j;
  j["format"] = kFormat;
  j["version"] = kVersion;
  j["kind"] = "drawing";
  return j;
}

} // namespace

namespace {
// A joint mate's path (v269): the placement ids down to the document that
// holds it, then the mate's id. A bare id (v254 to before v269) is a joint
// of the assembly itself, and the mate kept its id.
std::vector<uint64_t> JointPathFromJson(const json& x, const char* what) {
  const auto whole = [](const json& v) {
    return readctx::IsWhole(v) && v.get<uint64_t>() != 0;
  };
  if (whole(x))
    return {x.get<uint64_t>()};
  if (x.is_array() && !x.empty() && std::all_of(x.begin(), x.end(), whole))
    return x.get<std::vector<uint64_t>>();
  throw std::runtime_error(std::string(what) + " " + x.dump() +
                           " is not a joint's path (placement ids, then the "
                           "joint mate's id)");
}
} // namespace

json DrawingViewToJson(const DrawingView& v) {
  json j = {{"id", v.id},
            {"name", v.name},
            {"sheet", v.sheetId}, // v297
            {"source", v.sourceDocId},
            {"orientation", ViewOrientationToString(v.orientation)},
            {"scale", v.scale},
            {"position", {v.position.x, v.position.y}},
            {"show_hidden", v.showHidden},
            {"quality", v.quality},
            {"hidden", v.hidden}};
  if (v.baseViewId)
    j["base_view"] = v.baseViewId;
  if (v.configuration != 0) // v115
    j["configuration"] = v.configuration;
  if (v.rotationDeg != 0.0 || v.rotationDeg.Bound()) // v134
    j["rotation_deg"] = v.rotationDeg;
  if (v.section.on) { // v147
    const glm::dvec3& p = v.section.point;
    j["section"] = {{"point", {p.x, p.y, p.z}}, {"label", v.section.label}};
  }
  if (v.detail.on) { // v151
    const glm::dvec3& c = v.detail.center;
    j["detail"] = {{"view", v.detail.parentViewId},
                   {"center", {c.x, c.y, c.z}},
                   {"radius_mm", v.detail.radius},
                   {"label", v.detail.label}};
  }
  if (v.explodedView != 0) // v203
    j["exploded_view"] = v.explodedView;
  if (!v.hiddenWelds.empty()) // v254
    j["hidden_welds"] = v.hiddenWelds;
  if (v.harness.on) // v264
    j["harness"] = {{"route", v.harness.route}, {"root", v.harness.root}};
  // Each number's text beside it (`scale_expr`, `position_expr` [x, y]):
  // v224, docs/drawings/README.md#numbers-that-are-expressions.
  drawing::VisitViewExprs(
      const_cast<DrawingView&>(v),
      [&](const ExprSlot& slot) { WriteSlotText(j, slot); });
  return j;
}

DrawingView DrawingViewFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j,
                             {"id",
                              "name",
                              "sheet",
                              "source",
                              "orientation",
                              "scale",
                              "position",
                              "show_hidden",
                              "quality",
                              "hidden",
                              "base_view",
                              "scale_expr",
                              "configuration",
                              "rotation_deg",
                              "section",
                              "detail",
                              "exploded_view",
                              "position_expr",
                              "rotation_deg_expr",
                              "hidden_welds",
                              "harness"},
                             "drawing view");
  DrawingView v;
  v.id = j.value("id", uint64_t{0});
  v.name = j.value("name", std::string{});
  if (j.contains("sheet") && !readctx::IsWhole(j.at("sheet")))
    throw std::runtime_error("a view's sheet " + j.at("sheet").dump() +
                             " is not a sheet's id");
  v.sheetId = j.value("sheet", uint64_t{0}); // v297
  v.sourceDocId = j.value("source", uint64_t{0});
  const std::string orientStr = j.value("orientation", std::string("front"));
  if (!ViewOrientationFromString(orientStr, v.orientation))
    throw std::runtime_error(
        "unknown view orientation '" + orientStr +
        "' (expected one of: front, back, left, right, top, bottom, iso)");
  // A view's id, whole: 2^64 parses as a float, which read as none.
  if (j.contains("base_view") && !readctx::IsWhole(j.at("base_view")))
    throw std::runtime_error("base_view " + j.at("base_view").dump() +
                             " is not a view's id");
  v.baseViewId = j.value("base_view", uint64_t{0});
  v.scale = j.value("scale", 1.0);
  if (HasArrayOf(j, "position", 2))
    v.position = Vec2FromJson(j.at("position"));
  v.showHidden = j.value("show_hidden", true);
  v.quality = j.value("quality", std::string("exact"));
  v.hidden = j.value("hidden", std::vector<uint64_t>{});
  v.configuration = j.value("configuration", uint64_t{0});
  v.rotationDeg = j.value("rotation_deg", 0.0);
  // An exploded view's id, whole, like base_view's (v203).
  if (j.contains("exploded_view") &&
      (!readctx::IsWhole(j.at("exploded_view")) ||
       j.at("exploded_view").get<uint64_t>() == 0))
    throw std::runtime_error("exploded_view " + j.at("exploded_view").dump() +
                             " is not an exploded view's id");
  v.explodedView = j.value("exploded_view", uint64_t{0});
  if (j.contains("hidden_welds")) { // v254: joint ids; v269: their paths
    const json& hw = j.at("hidden_welds");
    if (!hw.is_array())
      throw std::runtime_error("hidden_welds is a list of joint paths");
    for (const json& x : hw)
      v.hiddenWelds.push_back(JointPathFromJson(x, "hidden_welds"));
  }
  if (j.contains("harness")) { // v264: a route of the source assembly
    const json& hj = j.at("harness");
    if (!hj.is_object())
      throw std::runtime_error("a harness view's `harness` is {route, root}");
    readctx::RefuseUnknownKeys(hj, {"route", "root"}, "harness");
    for (const auto& [key, what] :
         {std::pair<const char*, const char*>{"route",
                                              "its route in the source "
                                              "assembly"},
          {"root", "the node it is laid out from, one of the route's ends"}})
      if (!hj.contains(key) || !readctx::IsWhole(hj.at(key)) ||
          hj.at(key).get<uint64_t>() == 0)
        throw std::runtime_error(std::string("a harness view's `") + key +
                                 "` is the id of " + what);
    v.harness.on = true;
    v.harness.route = hj.at("route").get<uint64_t>();
    v.harness.root = hj.at("root").get<uint64_t>();
  }
  if (j.contains("section")) {
    const json& sj = j.at("section");
    readctx::RefuseUnknownKeys(sj, {"point", "label", "point_expr"}, "section");
    const json p = sj.value("point", json::array());
    if (!p.is_array() || p.size() != 3)
      throw std::runtime_error("a section view's point is [x, y, z]");
    v.section.on = true;
    v.section.point = {p[0].get<double>(), p[1].get<double>(),
                       p[2].get<double>()};
    v.section.label = sj.value("label", std::string{});
  }
  if (j.contains("detail")) { // v151
    const json& dj = j.at("detail");
    readctx::RefuseUnknownKeys(dj,
                               {"view", "center", "radius_mm", "label",
                                "center_expr", "radius_mm_expr"},
                               "detail");
    const json c = dj.value("center", json::array());
    if (!c.is_array() || c.size() != 3)
      throw std::runtime_error("a detail view's center is [x, y, z]");
    v.detail.on = true;
    v.detail.parentViewId = dj.value("view", uint64_t{0});
    v.detail.center = {c[0].get<double>(), c[1].get<double>(),
                       c[2].get<double>()};
    v.detail.radius = dj.value("radius_mm", 0.0);
    v.detail.label = dj.value("label", std::string{});
    if (v.detail.parentViewId == 0 || !(v.detail.radius > 0.0))
      throw std::runtime_error(
          "a detail view names its parent `view` and a `radius_mm` above 0");
  }
  drawing::VisitViewExprs(v,
                          [&](const ExprSlot& slot) { ReadSlotText(j, slot); });
  return v;
}

// Notes (v66) live inline in the drawing's index.json — a few short strings
// don't earn per-file diffs the way dims and views do.
json DrawingNoteToJson(const DrawingNote& n) {
  json j{{"id", n.id}, {"text", n.text}, {"pos", {n.pos.x, n.pos.y}}};
  if (n.viewId != 0)
    j["view"] = n.viewId;
  else
    j["sheet"] = n.sheetId; // v297: a free note's sheet
  if (n.leader.edge.IsSet() || n.leader.silFace.IsSet())
    j["leader"] = ProjRefJson(n.leader);
  if (n.table != NoteTable::None) // v115
    j["table"] = NoteTableToString(n.table);
  if (n.style != NoteStyle::Text) // v147
    j["style"] = NoteStyleToString(n.style);
  if (n.style == NoteStyle::Fcf) { // v151
    json f = {{"symbol", GeoSymbolToString(n.fcf.symbol)},
              {"tolerance_mm", n.fcf.tolerance},
              {"datums", n.fcf.datums}};
    if (n.fcf.diameterZone)
      f["diameter"] = true;
    if (n.fcf.modifier != MaterialModifier::None)
      f["modifier"] = MaterialModifierToString(n.fcf.modifier);
    j["fcf"] = std::move(f);
  }
  if (n.attachDim != 0) // v151
    j["dim"] = n.attachDim;
  if (n.style == NoteStyle::Weld) // v254
    j["joint"] = n.joint;
  if (n.gdt != 0) // v308: the part's datum feature or frame it draws
    j["gdt"] = n.gdt;
  drawing::VisitNoteExprs(
      const_cast<DrawingNote&>(n),
      [&](const ExprSlot& slot) { WriteSlotText(j, slot); });
  return j;
}

DrawingNote DrawingNoteFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j,
                             {"id", "text", "pos", "view", "sheet", "leader",
                              "table", "style", "fcf", "dim", "joint", "gdt"},
                             "drawing note");
  DrawingNote n;
  n.id = j.value("id", uint64_t{0});
  n.text = j.value("text", std::string{});
  if (HasArrayOf(j, "pos", 2))
    n.pos = Vec2FromJson(j.at("pos"));
  n.viewId = j.value("view", uint64_t{0});
  if (j.contains("sheet")) { // v297
    if (n.viewId != 0)
      throw std::runtime_error("a note on a view is on the view's sheet; it "
                               "names no `sheet` of its own");
    if (!readctx::IsWhole(j.at("sheet")))
      throw std::runtime_error("a note's sheet " + j.at("sheet").dump() +
                               " is not a sheet's id");
    n.sheetId = j.at("sheet").get<uint64_t>();
  }
  if (j.contains("leader")) {
    n.leader = ProjRefFromJson(j.at("leader"));
    // A leader points at an edge or a silhouette; one that names neither
    // is not written back.
    if (!n.leader.edge.IsSet() && !n.leader.silFace.IsSet())
      throw std::runtime_error("a note's leader names neither an edge nor a "
                               "sil_face");
  }
  const std::string table = j.value("table", std::string("none"));
  if (!NoteTableFromString(table, n.table))
    throw std::runtime_error(UnknownNoteTable(table));
  const std::string style = j.value("style", std::string("text"));
  if (!NoteStyleFromString(style, n.style))
    throw std::runtime_error(UnknownNoteStyle(style));
  if (j.contains("fcf") && n.style != NoteStyle::Fcf)
    throw std::runtime_error("`fcf` is an fcf note's frame; this note's "
                             "style is " +
                             std::string(NoteStyleToString(n.style)));
  if (n.style == NoteStyle::Fcf) { // v151
    if (!j.contains("fcf") || !j.at("fcf").is_object())
      throw std::runtime_error("an fcf note carries its frame in `fcf`");
    const json& f = j.at("fcf");
    readctx::RefuseUnknownKeys(f,
                               {"symbol", "tolerance_mm", "datums", "diameter",
                                "modifier", "tolerance_mm_expr"},
                               "fcf");
    const std::string symbol = f.value("symbol", std::string{});
    if (!GeoSymbolFromString(symbol, n.fcf.symbol))
      throw std::runtime_error(UnknownGeoSymbol(symbol));
    n.fcf.tolerance = f.value("tolerance_mm", 0.0);
    n.fcf.diameterZone = f.value("diameter", false);
    const std::string modifier = f.value("modifier", std::string("none"));
    if (!MaterialModifierFromString(modifier, n.fcf.modifier))
      throw std::runtime_error(UnknownMaterialModifier(modifier));
    n.fcf.datums = f.value("datums", std::vector<std::string>{});
    if (const std::string why = ValidateFcf(n.fcf); !why.empty())
      throw std::runtime_error(why);
  }
  n.attachDim = j.value("dim", uint64_t{0});
  // v254: a weld note names its joint, and only a weld note does.
  if (j.contains("joint") != (n.style == NoteStyle::Weld))
    throw std::runtime_error(
        n.style == NoteStyle::Weld
            ? std::string("a weld note names its joint in `joint`")
            : "`joint` is a weld note's; this note's style is " +
                  std::string(NoteStyleToString(n.style)));
  if (n.style == NoteStyle::Weld) {
    if (n.viewId == 0)
      throw std::runtime_error("a weld note stands on a view (`view`)");
    n.joint = JointPathFromJson(j.at("joint"), "a weld note's joint");
  }
  if (j.contains("gdt")) {
    if (n.style != NoteStyle::Datum && n.style != NoteStyle::Fcf)
      throw std::runtime_error("`gdt` names the part's datum feature or "
                               "geometric tolerance a datum or fcf note "
                               "draws; this note's style is " +
                               std::string(NoteStyleToString(n.style)));
    if (!j.at("gdt").is_number_unsigned() || j.at("gdt").get<uint64_t>() == 0)
      throw std::runtime_error("a note's `gdt` is a datum feature's or a "
                               "geometric tolerance's id, not " +
                               j.at("gdt").dump());
    n.gdt = j.at("gdt").get<uint64_t>();
  }
  drawing::VisitNoteExprs(n,
                          [&](const ExprSlot& slot) { ReadSlotText(j, slot); });
  return n;
}

json DrawingDimToJson(const DrawingDim& d) {
  json refs = json::array();
  for (const ProjRef& r : d.refs)
    refs.push_back(ProjRefJson(r));
  return json{{"id", d.id},
              {"kind", DrawingDimKindToString(d.kind)},
              {"view", d.viewId},
              {"refs", std::move(refs)},
              {"label_offset", {d.labelOffset.x, d.labelOffset.y}}};
}

DrawingDim DrawingDimFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j, {"id", "kind", "view", "refs", "label_offset"},
                             "drawing dimension");
  DrawingDim d;
  d.id = j.value("id", uint64_t{0});
  // An unknown kind string used to silently default to Distance — surface it
  // instead (the version gate is the real forward-compat guard, so this only
  // fires on corrupt/hand-edited files).
  const std::string kind = j.value("kind", std::string("distance"));
  if (!DrawingDimKindFromString(kind, d.kind))
    throw std::runtime_error("unknown drawing dimension kind '" + kind + "'");
  d.viewId = j.value("view", uint64_t{0});
  for (const json& rj : j.value("refs", json::array()))
    d.refs.push_back(ProjRefFromJson(rj));
  if (HasArrayOf(j, "label_offset", 2))
    d.labelOffset = Vec2FromJson(j.at("label_offset"));
  return d;
}

namespace {

bool SaveDrawingDir(const DrawingDocument& dwg, const std::string& dirPath,
                    std::string* error) {
  namespace fs = std::filesystem;
  try {
    const fs::path dir(dirPath);
    fs::create_directories(dir);

    json index = DrawingEnvelope();
    index["sheets"] = SheetsJson(dwg);

    const fs::path viewDir = dir / "views";
    index["views"] = json::array();
    if (!dwg.GetViews().empty())
      fs::create_directories(viewDir);
    std::set<std::string> wantedView;
    for (const DrawingView& v : dwg.GetViews()) {
      const std::string base = std::to_string(IdForFile(v.id, "view", v.name)) +
                               "-" + LabelSlug(v.name);
      const std::string file = base + ".json";
      if (!WriteTextAtomic(viewDir / file, DrawingViewToJson(v).dump(2) + "\n",
                           error))
        return false;
      index["views"].push_back(v.id);
      wantedView.insert(file);
      // Its last projection beside it (v162), as a study's result is: an
      // unchanged one is not rewritten, and one whose inputs nobody hashed
      // is not written at all.
      const auto projection = dwg.SavedProjection(v.id);
      if (projection && projection->inputHash != 0 &&
          !WriteResultFiles(viewDir, base, ViewProjectionToJson(*projection),
                            wantedView, error, ".projection"))
        return false;
    }
    std::error_code ec;
    PruneCollection(viewDir, wantedView);

    const fs::path dimDir = dir / "dims";
    index["dims"] = json::array();
    if (!dwg.GetDims().empty())
      fs::create_directories(dimDir);
    std::set<std::string> wantedDim;
    for (const DrawingDim& d : dwg.GetDims()) {
      const std::string file =
          std::to_string(
              IdForFile(d.id, "dimension", DrawingDimKindToString(d.kind))) +
          "-" + DrawingDimKindToString(d.kind) + ".json";
      if (!WriteTextAtomic(dimDir / file, DrawingDimToJson(d).dump(2) + "\n",
                           error))
        return false;
      index["dims"].push_back(d.id);
      wantedDim.insert(file);
    }
    for (const auto& entry : fs::directory_iterator(dimDir, ec)) {
      if (entry.path().extension() == ".json" &&
          !wantedDim.contains(entry.path().filename().string()))
        fs::remove(entry.path(), ec);
    }

    index["notes"] = json::array();
    for (const DrawingNote& n : dwg.GetNotes())
      index["notes"].push_back(DrawingNoteToJson(n));

    if (!WriteTextAtomic(dir / "index.json", index.dump(2) + "\n", error))
      return false;
    LOG_INFO("Saved drawing ({} views, {} dims, {} notes) to {}",
             dwg.ViewCount(), dwg.DimCount(), dwg.NoteCount(), dirPath);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    return false;
  }
}

std::unique_ptr<DrawingDocument> LoadDrawingDir(const std::string& dirPath,
                                                std::string* error) {
  namespace fs = std::filesystem;
  const fs::path dir(dirPath);
  try {
    std::error_code ec;
    if (!fs::is_regular_file(dir / "index.json", ec))
      readctx::Refuse("missing: this is not a Lobole document directory",
                      "index.json");
    const json index = ParseProjectFile(dir, "index.json");
    auto dwg = std::make_unique<DrawingDocument>();
    uint64_t maxId = 0;
    bool legacy = false;
    readctx::InFile("index.json", [&] {
      CheckDrawingEnvelope(index);
      SheetsFromJson(index, *dwg, &legacy);
    });

    // A view or a dimension the index lists and the directory lacks is
    // REFUSED (ListedFiles): it used to be skipped, and the drawing loaded
    // without it, to be saved back the same way.
    Collection views = ScanCollection(dir, "views", "view", ".projection");
    for (const auto& [id, rel] : ListedFiles(index, "views", views, "view")) {
      DrawingView v = ReadItem(
          dir, id, rel, [](const json& j) { return DrawingViewFromJson(j); });
      maxId = std::max(maxId, v.id);
      // Its saved projection (v162), a candidate until the projecting job
      // hashes its inputs. One that does not read is dropped and reported,
      // and the view projects: it is derived, and never a reason to refuse
      // the drawing.
      if (const auto pit = views.derived.find(v.id); pit != views.derived.end())
        if (const auto pj = ReadResultFiles(dir, pit->second))
          if (auto p = ReadDerived<drawing::ViewProjection>(pit->second, [&] {
                return ViewProjectionFromJson(*pj, pit->second);
              }))
            dwg->SetSavedProjection(
                v.id,
                std::make_shared<const drawing::ViewProjection>(std::move(*p)));
      dwg->GetViews().push_back(std::move(v));
    }
    Collection dims = ScanCollection(dir, "dims", "dimension");
    for (const auto& [id, rel] :
         ListedFiles(index, "dims", dims, "dimension")) {
      DrawingDim d = ReadItem(
          dir, id, rel, [](const json& j) { return DrawingDimFromJson(j); });
      maxId = std::max(maxId, d.id);
      dwg->GetDims().push_back(std::move(d));
    }
    readctx::InFile("index.json", [&] {
      const json notes = InlineList(index, "notes");
      for (size_t i = 0; i < notes.size(); i++) {
        DrawingNote n =
            AtItem("notes", i, [&] { return DrawingNoteFromJson(notes[i]); });
        maxId = std::max(maxId, n.id);
        dwg->GetNotes().push_back(std::move(n));
      }
      PlaceOnSheets(*dwg, legacy);
    });
    dwg->EnsureNextIdAtLeast(maxId + 1);
    LOG_INFO("Loaded drawing ({} views, {} dims, {} notes) from {}",
             dwg->ViewCount(), dwg->DimCount(), dwg->NoteCount(), dirPath);
    return dwg;
  } catch (const std::exception& e) {
    if (error)
      *error = LoadError(e);
    return nullptr;
  }
}

} // namespace

static bool SaveDrawingImpl(const DrawingDocument& dwg, const std::string& path,
                            std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return SaveDrawingDir(dwg, normalized, error);
  }
  try {
    json j = DrawingEnvelope();
    j["sheets"] = SheetsJson(dwg);
    j["views"] = json::array();
    for (const DrawingView& v : dwg.GetViews())
      j["views"].push_back(DrawingViewToJson(v));
    j["dims"] = json::array();
    for (const DrawingDim& d : dwg.GetDims())
      j["dims"].push_back(DrawingDimToJson(d));
    j["notes"] = json::array();
    for (const DrawingNote& n : dwg.GetNotes())
      j["notes"].push_back(DrawingNoteToJson(n));
    std::ofstream out(path);
    if (!out) {
      if (error)
        *error = "Cannot open file for writing: " + path;
      return false;
    }
    out << j.dump(2) << "\n";
    LOG_INFO("Saved drawing ({} views) to {}", dwg.ViewCount(), path);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    LOG_ERROR("Failed to save drawing to {}: {}", path, e.what());
    return false;
  }
}

static std::unique_ptr<DrawingDocument> LoadDrawingImpl(const std::string& path,
                                                        std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  if (IsDirFormatPath(normalized)) {
    return LoadDrawingDir(normalized, error);
  }
  try {
    return readctx::InFile(
        std::filesystem::path(path).filename().string(), [&] {
          const json j = ParseFileText(path);
          CheckDrawingEnvelope(j);
          auto dwg = std::make_unique<DrawingDocument>();
          bool legacy = false;
          SheetsFromJson(j, *dwg, &legacy);
          uint64_t maxId = 0;
          const json views = InlineList(j, "views");
          for (size_t i = 0; i < views.size(); i++) {
            DrawingView v = AtItem(
                "views", i, [&] { return DrawingViewFromJson(views[i]); });
            maxId = std::max(maxId, v.id);
            dwg->GetViews().push_back(std::move(v));
          }
          const json dims = InlineList(j, "dims");
          for (size_t i = 0; i < dims.size(); i++) {
            DrawingDim d =
                AtItem("dims", i, [&] { return DrawingDimFromJson(dims[i]); });
            maxId = std::max(maxId, d.id);
            dwg->GetDims().push_back(std::move(d));
          }
          const json notes = InlineList(j, "notes");
          for (size_t i = 0; i < notes.size(); i++) {
            DrawingNote n = AtItem(
                "notes", i, [&] { return DrawingNoteFromJson(notes[i]); });
            maxId = std::max(maxId, n.id);
            dwg->GetNotes().push_back(std::move(n));
          }
          PlaceOnSheets(*dwg, legacy);
          dwg->EnsureNextIdAtLeast(maxId + 1);
          LOG_INFO("Loaded drawing ({} views, {} dims) from {}",
                   dwg->ViewCount(), dwg->DimCount(), path);
          return dwg;
        });
  } catch (const std::exception& e) {
    if (error)
      *error = LoadError(e);
    LOG_ERROR("Failed to load drawing from {}: {}", path, e.what());
    return nullptr;
  }
}

// Public boundary: adapt the internal *Impl helpers (which keep the string
// out-param idiom) to std::expected so the error can't be discarded and a
// caller can't read a document off the failure path.
std::expected<void, std::string> Save(const Document& doc,
                                      const std::string& path) {
  std::string error;
  if (SaveImpl(doc, path, &error))
    return {};
  return std::unexpected(error);
}

std::expected<std::unique_ptr<Document>, std::string>
Load(const std::string& path, const ProjectScope& scope) {
  std::string error;
  if (auto doc = LoadImpl(path, &error, scope))
    return doc;
  return std::unexpected(error);
}

bool IsProjectFolderName(const std::string& path) {
  std::string p = path;
  while (p.size() > 1 && (p.back() == '/' || p.back() == '\\'))
    p.pop_back();
  return p.ends_with(kProjectExtension) || p.ends_with(kLegacyProjectExtension);
}

std::string ProjectSaveTarget(const std::string& picked) {
  if (picked.empty())
    return picked;
  const std::filesystem::path p(picked);
  const std::string ext = p.extension().string();
  if (ext == kProjectExtension)
    return picked;
  // ".json" is REPLACED (it is the flat form we are steering away from), and
  // so is ".dsgn" (the old name, read but never written); anything else is
  // APPENDED to, so "hinge v2" keeps its dot and becomes "hinge v2.lob"
  // rather than losing the ".2".
  if (ext == ".json" || ext == kLegacyProjectExtension)
    return std::filesystem::path(picked)
        .replace_extension(kProjectExtension)
        .string();
  return picked + kProjectExtension;
}

std::expected<void, std::string> SaveAssembly(const AssemblyDocument& asmDoc,
                                              const std::string& path) {
  std::string error;
  if (SaveAssemblyImpl(asmDoc, path, &error))
    return {};
  return std::unexpected(error);
}

std::expected<std::unique_ptr<AssemblyDocument>, std::string>
LoadAssembly(const std::string& path) {
  std::string error;
  if (auto doc = LoadAssemblyImpl(path, &error))
    return doc;
  return std::unexpected(error);
}

std::expected<void, std::string> SaveDrawing(const DrawingDocument& drawing,
                                             const std::string& path) {
  std::string error;
  if (SaveDrawingImpl(drawing, path, &error))
    return {};
  return std::unexpected(error);
}

std::expected<std::unique_ptr<DrawingDocument>, std::string>
LoadDrawing(const std::string& path) {
  std::string error;
  if (auto doc = LoadDrawingImpl(path, &error))
    return doc;
  return std::unexpected(error);
}

// ---- Jobs (docs/cam/README.md#the-model) ------------------------------

namespace {

json JobEnvelope() {
  json j;
  j["format"] = kFormat;
  j["version"] = kVersion;
  j["kind"] = "job";
  return j;
}

// The whole document, in one object. A job is a parts list and a few setups:
// nothing here carries a mesh, so nothing earns a file of its own and the
// directory and single-file forms differ only in where this lands.
json JobBodyJson(const cam::JobDocument& job) {
  json j = JobEnvelope();
  j["parts"] = json::array();
  for (const cam::JobPart& p : job.GetParts()) {
    json pj{{"id", p.id}, {"source", p.sourceDocId}, {"name", p.name}};
    if (p.configuration != 0) // v135
      pj["configuration"] = p.configuration;
    j["parts"].push_back(std::move(pj));
  }
  j["cam"] = json::array();
  for (const cam::Setup& setup : job.GetSetups())
    j["cam"].push_back(CamSetupToJson(setup));
  return j;
}

// The id counter is restored from the highest id actually present rather
// than from a stored `next_id`: a counter written to disk and an id written
// to disk can disagree, and only one of them is checkable.
std::unique_ptr<cam::JobDocument> JobFromBodyJson(const json& j) {
  auto job = std::make_unique<cam::JobDocument>();
  uint64_t maxId = 0;
  const json parts = InlineList(j, "parts");
  for (size_t i = 0; i < parts.size(); i++) {
    const json& pj = parts[i];
    AtItem("parts", i, [&] {
      readctx::RefuseUnknownKeys(pj, {"id", "source", "name", "configuration"},
                                 "job part");
      return 0;
    });
    cam::JobPart part;
    part.id = pj.value("id", uint64_t{0});
    part.sourceDocId = pj.value("source", uint64_t{0});
    part.name = pj.value("name", std::string{});
    part.configuration = pj.value("configuration", uint64_t{0});
    maxId = std::max(maxId, part.id);
    job->GetParts().push_back(std::move(part));
  }
  const int version = j.value("version", kVersion);
  const json setups = InlineList(j, "cam");
  for (size_t i = 0; i < setups.size(); i++) {
    cam::Setup setup =
        AtItem("cam", i, [&] { return CamSetupFromJson(setups[i]); });
    // A rotary op reads its stepdown from v123, as the depth between layers.
    // Before that the derivation stored one on every op and a rotary op
    // ignored it -- so reading it now would re-cut every v122 rotary job in
    // layers nobody asked for. It was never the cut, so it is dropped.
    if (version < 123)
      for (cam::Operation& op : setup.operations)
        if (op.type == cam::OpType::SurfaceRotary)
          op.stepdown = 0.0;
    // The same move for the raster at v125, and for the same reason: it
    // reads `stepdown` as roughing layers now, the derivation stored one on
    // every raster before, and honouring it would turn every saved finish
    // into a rough (docs/cam/operations.md#rough-a-surface-and-rest-machining).
    if (version < 125)
      for (cam::Operation& op : setup.operations)
        if (op.type == cam::OpType::SurfaceParallel)
          op.stepdown = 0.0;
    maxId = std::max(maxId, setup.id);
    for (const cam::Operation& op : setup.operations)
      maxId = std::max(maxId, op.id);
    // Placements and fixtures draw from the same counter. Placements were
    // left out of this rebuild until v126, so a placement made after a
    // reload could be handed an id an existing one already had.
    for (const cam::Placement& pl : setup.placements)
      maxId = std::max(maxId, pl.id);
    for (const cam::Fixture& f : setup.fixtures)
      maxId = std::max(maxId, f.id);
    job->GetSetups().push_back(std::move(setup));
  }
  job->EnsureNextIdAtLeast(maxId + 1);
  return job;
}

void CheckJobEnvelope(const json& j) {
  CheckEnvelope(j, "job");
  readctx::RefuseUnknownKeys(j, {"format", "version", "kind", "parts", "cam"},
                             "job");
  RequireLists(j, {{"parts", 73}, {"cam", 73}});
}

bool SaveJobImpl(const cam::JobDocument& job, const std::string& path,
                 std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  const bool dirForm = IsDirFormatPath(normalized);
  try {
    std::filesystem::path target(normalized);
    if (dirForm) {
      std::filesystem::create_directories(target);
      target /= "index.json";
    }
    if (!WriteTextAtomic(target, JobBodyJson(job).dump(2) + "\n", error))
      return false;
    LOG_INFO("Saved job ({} parts, {} setups) to {}", job.PartCount(),
             job.SetupCount(), path);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = e.what();
    LOG_ERROR("Failed to save job to {}: {}", path, e.what());
    return false;
  }
}

std::unique_ptr<cam::JobDocument> LoadJobImpl(const std::string& path,
                                              std::string* error) {
  const std::string normalized = NormalizeProjectPath(path);
  const bool dirForm = IsDirFormatPath(normalized);
  const std::filesystem::path file =
      dirForm ? std::filesystem::path(normalized) / "index.json"
              : std::filesystem::path(path);
  try {
    return readctx::InFile(
        dirForm ? std::string("index.json") : file.filename().string(), [&] {
          std::error_code ec;
          if (!std::filesystem::is_regular_file(file, ec))
            throw std::runtime_error(
                dirForm ? "missing: this is not a Lobole document directory"
                        : "cannot be read");
          const std::filesystem::path root(normalized);
          const json j = ParseFileText(file, dirForm ? &root : nullptr);
          CheckJobEnvelope(j);
          return JobFromBodyJson(j);
        });
  } catch (const std::exception& e) {
    if (error)
      *error = LoadError(e);
    LOG_ERROR("Failed to load job from {}: {}", file.string(), e.what());
    return nullptr;
  }
}

} // namespace

namespace shared {
bool IsDirFormatPath(const std::string& path) {
  return DocumentIO::IsDirFormatPath(path);
}
std::string NormalizeProjectPath(const std::string& path) {
  return DocumentIO::NormalizeProjectPath(path);
}
bool WriteBytesAtomic(const std::filesystem::path& target,
                      const std::vector<unsigned char>& bytes,
                      std::string* error) {
  return DocumentIO::WriteBytesAtomic(target, bytes, error);
}
std::string Base64Encode(const std::vector<unsigned char>& in) {
  return DocumentIO::Base64Encode(in);
}
std::vector<unsigned char> Base64Decode(const std::string& in) {
  return DocumentIO::Base64Decode(in);
}
bool WriteResultFiles(const std::filesystem::path& dir, const std::string& base,
                      json j, std::set<std::string>& wanted, std::string* error,
                      const char* suffix) {
  return DocumentIO::WriteResultFiles(dir, base, std::move(j), wanted, error,
                                      suffix);
}
void PruneCollection(const std::filesystem::path& dir,
                     const std::set<std::string>& wanted) {
  DocumentIO::PruneCollection(dir, wanted);
}
json ParseFileText(const std::filesystem::path& path,
                   const std::filesystem::path* root) {
  return DocumentIO::ParseFileText(path, root);
}
std::optional<json> ReadResultFiles(const std::filesystem::path& dir,
                                    const std::string& rel) {
  return DocumentIO::ReadResultFiles(dir, rel);
}
json InlineList(const json& j, const char* key) {
  return DocumentIO::InlineList(j, key);
}
std::string LoadError(const std::exception& e) {
  return DocumentIO::LoadError(e);
}
void CheckEnvelope(const json& j, const char* kind) {
  DocumentIO::CheckEnvelope(j, kind);
}
void RequireLists(const json& j,
                  std::initializer_list<std::pair<const char*, int>> lists) {
  DocumentIO::RequireLists(j, lists);
}
} // namespace shared

std::string JobFingerprint(const cam::JobDocument& job) {
  return JobBodyJson(job).dump();
}

std::string DocumentFingerprint(const Document& doc) {
  return SingleFileJson(doc, /*assetBytes=*/false).dump();
}

std::string AssemblyFingerprint(const AssemblyDocument& asmDoc) {
  return SingleFileAssemblyJson(asmDoc).dump();
}

std::string DrawingFingerprint(const DrawingDocument& dwg) {
  json j;
  j["sheets"] = SheetsJson(dwg);
  j["views"] = json::array();
  for (const DrawingView& v : dwg.GetViews())
    j["views"].push_back(DrawingViewToJson(v));
  j["dims"] = json::array();
  for (const DrawingDim& d : dwg.GetDims())
    j["dims"].push_back(DrawingDimToJson(d));
  j["notes"] = json::array();
  for (const DrawingNote& n : dwg.GetNotes())
    j["notes"].push_back(DrawingNoteToJson(n));
  return j.dump();
}

std::expected<void, std::string> SaveJob(const cam::JobDocument& job,
                                         const std::string& path) {
  std::string error;
  if (SaveJobImpl(job, path, &error))
    return {};
  return std::unexpected(error);
}

std::expected<std::unique_ptr<cam::JobDocument>, std::string>
LoadJob(const std::string& path) {
  std::string error;
  if (auto job = LoadJobImpl(path, &error))
    return job;
  return std::unexpected(error);
}

} // namespace DocumentIO
