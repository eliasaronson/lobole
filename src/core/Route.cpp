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

json TypeToJson(const RouteType& t) {
  json j{{"name", t.name}, {"kind", KindName(t.kind)}, {"od_mm", t.odMm}};
  if (t.kind != RouteKind::Cable)
    j["wall_mm"] = t.wallMm;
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
                              "colour", "source"},
                             "route type");
  RouteType t;
  t.name = j.at("name").get<std::string>();
  const std::string kind = j.at("kind").get<std::string>();
  const auto k = KindFromName(kind);
  if (!k)
    throw std::runtime_error("route type '" + t.name + "': kind '" + kind +
                             "' is not one of " + KindNames());
  t.kind = *k;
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
