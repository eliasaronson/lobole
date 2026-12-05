// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Route.h"

#include "core/io/ReadContext.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using nlohmann::json;

namespace route {

const char* KindName(RouteKind k) {
  switch (k) {
  case RouteKind::Hose:
    return "hose";
  case RouteKind::Cable:
    return "cable";
  case RouteKind::Rigid:
    return "rigid";
  }
  return "rigid";
}

std::string KindNames() { return "hose, cable, rigid"; }

std::optional<RouteKind> KindFromName(const std::string& name) {
  for (RouteKind k : {RouteKind::Hose, RouteKind::Cable, RouteKind::Rigid})
    if (name == KindName(k))
      return k;
  return std::nullopt;
}

namespace {

// A Samco SHL (standard) silicone coolant hose of `bore` mm: the sheet gives
// the minimum INSIDE radius, so the centreline's is that plus half the
// outside diameter. The 4 mm wall is the class's, not read off a datasheet.
RouteType Silicone(const char* name, double bore, double insideRadius) {
  RouteType t;
  t.name = name;
  t.kind = RouteKind::Hose;
  t.wallMm = 4.0;
  t.odMm = bore + 2.0 * t.wallMm;
  t.minBendRadiusMm = insideRadius + t.odMm / 2.0;
  t.material = "rubber";
  t.colour = "#2a4f9e";
  char buf[320];
  std::snprintf(buf, sizeof buf,
                "Samco Sport, 'Minimum Inside Bend Radius Measurements (mm)', "
                "SHL standard hose, %.4g mm bore: %.4g mm inside, so %.4g mm "
                "to the centreline. The 4 mm wall is the hose class's, not "
                "read from that sheet.",
                bore, insideRadius, *t.minBendRadiusMm);
  t.source = buf;
  t.verified = true;
  t.builtIn = true;
  return t;
}

// An FLRY-B wire (ISO 6722 class B thin wall, PVC, -40 to 105 C) of
// `gauge` mm2: its outside diameter and its mass as Caledonian Cables'
// FLRY-B table gives them. That table states no bend radius, so the wire
// carries none: the bundle's (its sleeve's ratio) governs.
RouteType Flry(const char* name, double gauge, double od, double kgPerKm) {
  RouteType t;
  t.name = name;
  t.role = TypeRole::Wire;
  t.kind = RouteKind::Cable;
  t.odMm = od;
  t.gaugeMm2 = gauge;
  t.kgPerM = kgPerKm / 1000.0;
  t.material = "copper";
  char buf[320];
  std::snprintf(buf, sizeof buf,
                "Caledonian Cables, FLRY-B (ISO 6722 class B, LV112) table, "
                "1x%.4g mm2: overall diameter %.4g mm, approx. weight %.4g "
                "kg/km. The table states no bend radius.",
                gauge, od, kgPerKm);
  t.source = buf;
  t.verified = true;
  t.builtIn = true;
  return t;
}

std::vector<RouteType> MakeBuiltIns() {
  std::vector<RouteType> out;
  {
    // ISO 4038 brake pipe, 4.75 x 0.7, in 90/10 copper-nickel (the 3/16 in
    // line a car is plumbed with). Its mass is the section's at 8.9 g/cm3.
    RouteType t;
    t.name = "brake_tube_4_75_cunifer";
    t.kind = RouteKind::Rigid;
    t.odMm = 4.75;
    t.wallMm = 0.7;
    t.minBendRadiusMm = 3.0 * t.odMm;
    t.formerRadiusMm = 3.0 * t.odMm;
    const double ri = t.odMm / 2.0 - t.wallMm;
    t.kgPerM = M_PI * (t.odMm * t.odMm / 4.0 - ri * ri) * 8.9e-3; // mm2 * g/cm3
    t.material = "copper";
    t.colour = "#b87333";
    t.source = "ISO 4038 brake pipe, 4.75 x 0.7 mm; copper-nickel brake "
               "tube data (Copper Development Association, A8001): bend no "
               "tighter than 3 x the tube's diameter. kg/m is the section's "
               "at 8.9 g/cm3. The radius rule is quoted, not read off the "
               "sheet here.";
    t.verified = false;
    t.builtIn = true;
    out.push_back(t);
  }
  {
    // A -3 PTFE stainless-braided brake hose (Goodridge 600 series).
    RouteType t;
    t.name = "brake_hose_3_ptfe";
    t.kind = RouteKind::Hose;
    t.odMm = 7.2;
    t.wallMm = (7.2 - 3.2) / 2.0;
    t.minBendRadiusMm = 50.8;
    t.kgPerM = 0.06;
    t.material = "rubber";
    t.colour = "#9a9a9a";
    t.source = "Goodridge 600 series -3 PTFE stainless-braided brake hose: "
               "7.2 mm outside, 2 in minimum bend radius, about 0.06 kg/m. "
               "The bore (3.2 mm) and the mass are the size's nominal "
               "values, not read off the current catalogue.";
    t.verified = false;
    t.builtIn = true;
    out.push_back(t);
  }
  out.push_back(Silicone("silicone_hose_9_5mm", 9.5, 25.0));
  out.push_back(Silicone("silicone_hose_12_7mm", 12.7, 35.0));
  out.push_back(Silicone("silicone_hose_19mm", 19.0, 63.5));
  out.push_back(Silicone("silicone_hose_25mm", 25.0, 140.0));
  out.push_back(Flry("flry_b_0_35", 0.35, 1.40, 5.0));
  out.push_back(Flry("flry_b_0_5", 0.5, 1.60, 7.0));
  out.push_back(Flry("flry_b_0_75", 0.75, 1.90, 9.0));
  out.push_back(Flry("flry_b_1_0", 1.0, 2.10, 11.0));
  out.push_back(Flry("flry_b_1_5", 1.5, 2.40, 16.0));
  out.push_back(Flry("flry_b_2_5", 2.5, 3.00, 26.0));
  out.push_back(Flry("flry_b_4_0", 4.0, 3.70, 42.0));
  {
    // Raychem DR-25 thin wall, the heat-shrink a motorsport loom is
    // sleeved in.
    RouteType t;
    t.name = "dr25_tw_sleeve";
    t.role = TypeRole::Sleeve;
    t.kind = RouteKind::Cable;
    t.odMm = 15.0;
    t.wallMm = 1.09;
    t.minBendRatio = 6.0;
    // the wall's ring at about 1.3 g/cm3: pi (15 + 1.09) 1.09 1.3e-3
    t.kgPerM = M_PI * (15.0 + 1.09) * 1.09 * 1.3e-3;
    t.material = "rubber";
    t.colour = "#151515";
    t.source = "TE Connectivity (Raychem) DR-25-TW-1-1/4-0 datasheet: "
               "recovers to 15 mm inside at a 1.09 mm nominal wall (used "
               "here for every branch; smaller sizes have thinner walls). "
               "kg/m is that ring at an ESTIMATED 1.3 g/cm3, scaled with "
               "the bundle's circumference; the 6 x bundle diameter bend "
               "is harness practice, not read off a TE sheet.";
    t.verified = false;
    t.builtIn = true;
    out.push_back(t);
  }
  return out;
}

bool Positive(const std::optional<double>& v) {
  return v && std::isfinite(*v) && *v > 0.0;
}

// The edit distance between two names, for the near ones.
size_t Distance(const std::string& a, const std::string& b) {
  std::vector<size_t> row(b.size() + 1);
  for (size_t j = 0; j <= b.size(); j++)
    row[j] = j;
  for (size_t i = 1; i <= a.size(); i++) {
    size_t prev = row[0];
    row[0] = i;
    for (size_t j = 1; j <= b.size(); j++) {
      const size_t cur = row[j];
      row[j] = std::min({row[j] + 1, row[j - 1] + 1,
                         prev + (a[i - 1] == b[j - 1] ? 0u : 1u)});
      prev = cur;
    }
  }
  return row[b.size()];
}

} // namespace

const std::vector<RouteType>& BuiltInTypes() {
  static const std::vector<RouteType> types = MakeBuiltIns();
  return types;
}

std::string TypeRefusal(const RouteType& t,
                        bool (*materialKnown)(const std::string&)) {
  if (t.name.empty())
    return "a route type needs a `name`";
  if (!(std::isfinite(t.odMm) && t.odMm > 0.0))
    return "route type '" + t.name + "': `od_mm` must be a diameter above 0";
  if (t.gaugeMm2 && t.role != TypeRole::Wire)
    return "route type '" + t.name + "': only a wire has a `gauge_mm2`";
  if (t.verified && t.source.empty())
    return "route type '" + t.name +
           "': `verified` says its numbers were read off the datasheet its "
           "`source` names, and it names none";
  if (t.role == TypeRole::Wire) {
    if (!Positive(t.gaugeMm2))
      return "wire type '" + t.name + "' needs its `gauge_mm2`, above 0";
    if (!Positive(t.kgPerM))
      return "wire type '" + t.name +
             "' needs its `kg_per_m`: a loom weighs what its wires do";
    if (t.wallMm != 0.0 || t.formerRadiusMm)
      return "wire type '" + t.name +
             "': a wire takes no `wall_mm` or `former_radius_mm`";
    if (t.minBendRadiusMm && t.minBendRatio)
      return "wire type '" + t.name +
             "' states its own bend as ONE of `min_bend_radius_mm` or "
             "`min_bend_ratio`, or neither (the bundle's governs)";
    if ((t.minBendRadiusMm && !Positive(t.minBendRadiusMm)) ||
        (t.minBendRatio && !Positive(t.minBendRatio)))
      return "wire type '" + t.name + "': its minimum bend must be above 0";
  } else if (t.role == TypeRole::Sleeve) {
    if (!(std::isfinite(t.wallMm) && t.wallMm > 0.0))
      return "sleeve type '" + t.name + "' needs its `wall_mm`, above 0";
    if (!Positive(t.minBendRatio) || t.minBendRadiusMm)
      return "sleeve type '" + t.name +
             "' states `min_bend_ratio`: how tight the bundle it covers "
             "bends, times that bundle's diameter (a radius would not "
             "follow the bundle's size)";
    if (!Positive(t.kgPerM))
      return "sleeve type '" + t.name +
             "' needs its `kg_per_m` at the size `od_mm` it was weighed at";
    if (t.formerRadiusMm)
      return "sleeve type '" + t.name + "' takes no `former_radius_mm`";
  }
  if (t.role != TypeRole::Run) {
    if (t.kgPerM && !Positive(t.kgPerM))
      return "route type '" + t.name + "': `kg_per_m` must be above 0";
    if (!t.material.empty() && materialKnown && !materialKnown(t.material))
      return "route type '" + t.name + "': no material '" + t.material +
             "' in the library";
    return {};
  }
  if (t.kind == RouteKind::Cable) {
    if (t.wallMm != 0.0)
      return "route type '" + t.name +
             "': a cable is solid, so it takes no `wall_mm`";
  } else if (!(std::isfinite(t.wallMm) && t.wallMm > 0.0 &&
               t.wallMm < t.odMm / 2.0)) {
    return "route type '" + t.name + "': a " + KindName(t.kind) +
           " needs `wall_mm`, above 0 and under half its diameter";
  }
  if (t.minBendRadiusMm.has_value() == t.minBendRatio.has_value())
    return "route type '" + t.name +
           "' states its minimum bend as ONE of `min_bend_radius_mm` (to the "
           "centreline) or `min_bend_ratio` (times the diameter): nothing "
           "assumes one for it";
  if ((t.minBendRadiusMm && !Positive(t.minBendRadiusMm)) ||
      (t.minBendRatio && !Positive(t.minBendRatio)))
    return "route type '" + t.name + "': its minimum bend must be above 0";
  if (t.formerRadiusMm) {
    if (t.kind != RouteKind::Rigid)
      return "route type '" + t.name +
             "': only a rigid line is bent on a former (`former_radius_mm`)";
    if (!Positive(t.formerRadiusMm))
      return "route type '" + t.name + "': `former_radius_mm` must be above 0";
  }
  if (t.kgPerM && !Positive(t.kgPerM))
    return "route type '" + t.name + "': `kg_per_m` must be above 0";
  if (!t.material.empty() && materialKnown && !materialKnown(t.material))
    return "route type '" + t.name + "': no material '" + t.material +
           "' in the library";
  return {};
}

const RouteType* FindType(const std::vector<RouteType>& project,
                          const std::string& name) {
  for (const RouteType& t : BuiltInTypes())
    if (t.name == name)
      return &t;
  for (const RouteType& t : project)
    if (t.name == name)
      return &t;
  return nullptr;
}

std::string NearTypeNames(const std::vector<RouteType>& project,
                          const std::string& name) {
  std::vector<std::pair<size_t, std::string>> all;
  for (const auto* list : {&BuiltInTypes(), &project})
    for (const RouteType& t : *list)
      all.push_back({Distance(name, t.name), t.name});
  std::sort(all.begin(), all.end());
  std::string out;
  for (size_t i = 0; i < all.size() && i < 4; i++)
    out += (i ? ", " : "") + all[i].second;
  return out;
}

std::string TypeKindName(const RouteType& t) {
  switch (t.role) {
  case TypeRole::Wire:
    return "wire";
  case TypeRole::Sleeve:
    return "sleeve";
  case TypeRole::Run:
    break;
  }
  return KindName(t.kind);
}

std::string TypeKindNames() { return KindNames() + ", wire, sleeve"; }

bool SetTypeKind(RouteType& t, const std::string& name) {
  if (name == "wire" || name == "sleeve") {
    t.role = name == "wire" ? TypeRole::Wire : TypeRole::Sleeve;
    t.kind = RouteKind::Cable;
    return true;
  }
  const auto k = KindFromName(name);
  if (!k)
    return false;
  t.role = TypeRole::Run;
  t.kind = *k;
  return true;
}

double Section::BundleMm(const std::vector<size_t>& wireIdx) const {
  double sum = 0.0;
  for (const size_t i : wireIdx)
    sum += wires[i].odMm * wires[i].odMm;
  return std::sqrt(sum / fill) + 2.0 * sleeveWallMm;
}

double Section::BundleBendMm(const std::vector<size_t>& wireIdx) const {
  double r = sleeveBendRatio * BundleMm(wireIdx);
  for (const size_t i : wireIdx)
    r = std::max(r, wires[i].minBendRadiusMm);
  return r;
}

json TypeToJson(const RouteType& t) {
  json j{{"name", t.name}, {"kind", TypeKindName(t)}, {"od_mm", t.odMm}};
  if (t.role == TypeRole::Sleeve ||
      (t.role == TypeRole::Run && t.kind != RouteKind::Cable))
    j["wall_mm"] = t.wallMm;
  if (t.gaugeMm2)
    j["gauge_mm2"] = *t.gaugeMm2;
  if (t.minBendRadiusMm)
    j["min_bend_radius_mm"] = *t.minBendRadiusMm;
  if (t.minBendRatio)
    j["min_bend_ratio"] = *t.minBendRatio;
  if (t.kgPerM)
    j["kg_per_m"] = *t.kgPerM;
  if (t.formerRadiusMm)
    j["former_radius_mm"] = *t.formerRadiusMm;
  if (!t.material.empty())
    j["material"] = t.material;
  if (!t.colour.empty())
    j["colour"] = t.colour;
  if (!t.source.empty())
    j["source"] = t.source;
  // vNEXT: a project's entry read off its datasheet says so
  if (t.verified)
    j["verified"] = true;
  return j;
}

RouteType TypeFromJson(const json& j) {
  if (!j.is_object())
    throw std::runtime_error("a route type is an object {name, kind, od_mm, "
                             "...}");
  readctx::RefuseUnknownKeys(j,
                             {"name", "kind", "od_mm", "wall_mm",
                              "min_bend_radius_mm", "min_bend_ratio",
                              "kg_per_m", "former_radius_mm", "material",
                              "colour", "source", "gauge_mm2", "verified"},
                             "route type");
  RouteType t;
  t.name = j.at("name").get<std::string>();
  const std::string kind = j.at("kind").get<std::string>();
  if (!SetTypeKind(t, kind))
    throw std::runtime_error("route type '" + t.name + "': kind '" + kind +
                             "' is not one of " + TypeKindNames());
  if (j.contains("gauge_mm2"))
    t.gaugeMm2 = j.at("gauge_mm2").get<double>();
  t.odMm = j.at("od_mm").get<double>();
  t.wallMm = j.value("wall_mm", 0.0);
  if (j.contains("min_bend_radius_mm"))
    t.minBendRadiusMm = j.at("min_bend_radius_mm").get<double>();
  if (j.contains("min_bend_ratio"))
    t.minBendRatio = j.at("min_bend_ratio").get<double>();
  if (j.contains("kg_per_m"))
    t.kgPerM = j.at("kg_per_m").get<double>();
  if (j.contains("former_radius_mm"))
    t.formerRadiusMm = j.at("former_radius_mm").get<double>();
  t.material = j.value("material", std::string{});
  t.colour = j.value("colour", std::string{});
  t.source = j.value("source", std::string{});
  if (j.contains("verified"))
    t.verified = j.at("verified").get<bool>();
  if (std::string why = TypeRefusal(t, nullptr); !why.empty())
    throw std::runtime_error(why);
  return t;
}

json TypesToJson(const std::vector<RouteType>& types) {
  json out = json::array();
  for (const RouteType& t : types)
    out.push_back(TypeToJson(t));
  return out;
}

std::vector<RouteType> TypesFromJson(const json& j) {
  std::vector<RouteType> out;
  if (j.is_null())
    return out;
  if (!j.is_array())
    throw std::runtime_error("`route_types` is a list of route types");
  for (const json& e : j) {
    RouteType t = TypeFromJson(e);
    for (const RouteType& b : BuiltInTypes())
      if (b.name == t.name)
        throw std::runtime_error("route type '" + t.name +
                                 "' is a built-in name; a project's own "
                                 "takes another");
    for (const RouteType& o : out)
      if (o.name == t.name)
        throw std::runtime_error("route type '" + t.name +
                                 "' is defined twice");
    out.push_back(std::move(t));
  }
  return out;
}

} // namespace route
