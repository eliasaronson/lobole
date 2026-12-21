// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Requirements.h"
#include "core/io/ReadContext.h"

#include "core/InputHash.h"
#include "core/MateReactions.h"
#include "core/MotionValue.h"
#include "core/PartMeasures.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <stdexcept>

namespace req {

using json = nlohmann::json;

namespace {

struct KindSpec {
  const char* kind;
  bool numeric;
  const char* document; // the document kind it measures
  std::vector<std::string> keys;
  std::vector<std::string> required;
};

const std::vector<KindSpec>& Specs() {
  static const std::vector<KindSpec> specs = {
      {"study_probe",
       true,
       "part",
       {"document", "study", "case", "face", "at", "quantity", "layer_normal",
        "readings", "expression", "unit"},
       {"document", "study"}},
      {"flexure",
       false,
       "part",
       {"document", "study", "case", "face", "direction", "deflection_mm",
        "fold_deg", "root", "permissible_strain_pct", "flex_plane",
        "design_factor"},
       {"document", "study", "face", "root"}},
      {"study_result",
       true,
       "part",
       {"document", "study", "case", "quantity", "member", "rotation", "at"},
       {"document", "study", "quantity"}},
      {"clearance",
       true,
       "assembly",
       {"document", "a", "b", "mode", "motion_study", "studies"},
       {"document", "a", "b"}},
      {"contact",
       false,
       "assembly",
       {"document", "a", "b", "expect", "a_body", "b_body"},
       {"document", "a", "b", "expect"}},
      {"seal",
       true,
       "assembly",
       {"document", "a", "b", "motion_study", "studies"},
       {"document", "a", "b"}},
      {"insertion",
       false,
       "assembly",
       {"document", "a", "b", "entry", "mate", "axis", "allowance_mm",
        "samples", "rotations", "lead_in_mm"},
       {"document", "a", "b", "entry"}},
      {"assembly_sequence", false, "assembly", {"document"}, {"document"}},
      // A share of an assembly's mass: a mass group, or the leaves under
      // `occurrences` but none of `excluding`
      // (docs/requirements/README.md#mass-budgets).
      {"mass",
       true,
       "part|assembly",
       {"document", "group", "occurrences", "excluding"},
       {"document"}},
      {"centre_of_mass",
       true,
       "part|assembly",
       {"document", "axis", "group", "occurrences", "excluding"},
       {"document", "axis"}},
      {"moment_of_inertia",
       true,
       "part|assembly",
       {"document", "axis", "group", "occurrences", "excluding"},
       {"document", "axis"}},
      {"volume", true, "part|assembly", {"document"}, {"document"}},
      {"body_count", true, "part", {"document"}, {"document"}},
      {"bbox", true, "part", {"document", "axis"}, {"document", "axis"}},
      // A stated stack of the part's tolerances: one method's min or max,
      // or Monte Carlo's samples outside limits_mm in ppm
      // (docs/requirements/README.md#tolerance-stacks).
      {"stack_up",
       true,
       "part",
       {"document", "terms", "method", "quantity", "trials", "seed",
        "limits_mm"},
       {"document", "terms", "method", "quantity"}},
      {"fit_class",
       false,
       "assembly",
       {"document", "mate", "class"},
       {"document", "mate", "class"}},
      {"check_fits",
       false,
       "assembly",
       {"document", "allow_unverified"},
       {"document"}},
      {"check_seat",
       false,
       "assembly",
       {"document", "occurrences", "allow_unverified"},
       {"document", "occurrences"}},
      {"bearing_bore",
       true,
       "assembly",
       {"document", "occurrences"},
       {"document", "occurrences"}},
      {"section_area",
       true,
       "part",
       {"document", "of", "base_plane", "offset", "origin", "normal", "bodies"},
       {"document", "of"}},
      {"check_fasteners",
       false,
       "assembly",
       {"document", "allow", "allow_skipped"},
       {"document"}},
      // Every BOM row bought or made, with what makes it (v249,
      // docs/assemblies/README.md#part-sources).
      {"sourced", false, "assembly", {"document"}, {"document"}},
      // Every part (or the listed ones) held to the ground by a joint, a
      // fastener or a seat (docs/requirements/README.md#attached).
      {"attached",
       false,
       "assembly",
       {"document", "ground", "occurrences"},
       {"document"}},
      // Every loaded bolt holds: check_fasteners {loads} with no row failing
      // or unchecked (docs/requirements/README.md#fasteners).
      {"fasteners",
       false,
       "assembly",
       {"document", "loads", "slip_friction", "allow_unchecked"},
       {"document", "loads"}},
      {"check_literals", false, "part", {"document", "documents"}, {}},
      // whole_range (docs/requirements/README.md#a-mates-whole-range): the
      // study must also drive its driver over the driver's whole limit.
      {"motion_clean",
       false,
       "assembly",
       {"document", "study", "whole_range"},
       {"document", "study"}},
      // A contact relation's follower over a motion study's run
      // (docs/requirements/README.md#follower).
      {"follower",
       true,
       "assembly",
       {"document", "relation", "study", "quantity", "speed_rpm",
        "max_pressure_angle_deg"},
       {"document", "relation", "study", "quantity"}},
      // A route's checks, where it stands or over a motion study
      // (docs/requirements/README.md#route).
      {"route",
       false,
       "assembly",
       {"document", "route", "study", "studies", "checks", "clearance_to"},
       {"document", "route"}},
      // A reading over a motion study's samples, and one number of its
      // curve (docs/requirements/README.md#motion-values).
      {"motion_value",
       true,
       "assembly",
       {"document", "study", "reading", "readings", "expression", "unit",
        "against", "take", "at"},
       {"document", "study", "take"}},
      // The sharpest convex turn of a part's surface, mm
      // (docs/requirements/README.md#edge-radius).
      {"min_radius",
       true,
       "part",
       {"document", "bodies", "facing", "away_from", "within_deg"},
       {"document"}},
      // How far a lies outside the volume b, mm
      // (docs/requirements/README.md#inside-a-volume).
      {"contained_in",
       true,
       "assembly",
       {"document", "a", "b", "motion_study", "studies"},
       {"document", "a", "b"}},
      // The least gap between what moves and what is around it over one or
      // several motion studies (docs/requirements/README.md
      // #nearest-approach-over-a-motion).
      {"motion_clearance",
       true,
       "assembly",
       {"document", "study", "studies", "of", "against", "except", "within_mm",
        "mode", "limit"},
       {"document"}},
      // Straight-line visibility / shielding across a placed assembly
      // (docs/inspect/README.md#line-of-sight).
      {"line_of_sight",
       true,
       "assembly",
       {"document", "from", "to", "expect", "by", "ignore", "spacing_mm",
        "motion_study"},
       {"document", "from", "to", "expect"}},
      // What a mate carries in an assembly's reaction cases, the largest
      // over them (docs/requirements/README.md#mate-reactions).
      {"mate_reaction",
       true,
       "assembly",
       {"document", "case", "cases", "mate", "quantity"},
       {"document", "mate", "quantity"}},
      {"cam_verify",
       false,
       "job",
       {"document", "setup", "resolution", "allow_uncut"},
       {"document", "setup"}},
      // No document: the project's variables and tables. A part's: its
      // variables as its features see them (docs/requirements/README.md#
      // expression).
      {"expression",
       true,
       "part",
       {"expression", "unit", "document", "configuration"},
       {"expression"}},
      // Computed outside the app and recorded by `report_evidence`, keyed on
      // its declared inputs (`by` shown, never executed). A number carries
      // `unit`; a verdict omits it and is bounded `pass`.
      {"reported", false, "", {"by", "inputs", "unit"}, {"by"}},
  };
  return specs;
}

const KindSpec* SpecFor(const std::string& kind) {
  for (const KindSpec& s : Specs())
    if (kind == s.kind)
      return &s;
  return nullptr;
}

std::string Join(const std::vector<std::string>& v) {
  std::string out;
  for (const std::string& s : v)
    out += (out.empty() ? "" : ", ") + s;
  return out;
}

// A bound side: a number, or an expression string over the project's
// variables. Anything else is refused by name.
void ReadSide(const json& j, const char* key, double& value,
              std::string& expr) {
  const json& v = j.at(key);
  if (v.is_number()) {
    value = v.get<double>();
    expr.clear();
  } else if (v.is_string() && !v.get<std::string>().empty()) {
    expr = v.get<std::string>();
    value = 0.0;
  } else {
    throw std::runtime_error(std::string("bound.") + key +
                             " is a number or an expression over the "
                             "project's variables, not " +
                             v.dump());
  }
}

void WriteSide(json& j, const char* key, double value,
               const std::string& expr) {
  if (expr.empty())
    j[key] = value;
  else
    j[key] = expr;
}

// The type of every key that is read as an id, a flag, a number or text,
// refused by the key's own name before anything reads it. Reading one
// directly let nlohmann answer: `document: "Garden shed"` came back as "a
// parameter has the wrong type -- type must be number, but is string", which
// names neither the field nor what goes in it.
void ValidateTypes(const std::string& kind, const char* document,
                   const json& m) {
  const auto refuse = [&](const std::string& key, const std::string& takes) {
    throw std::runtime_error("measure " + kind + ": `measure." + key + "` is " +
                             takes + ", not " + m.at(key).dump());
  };
  const auto id = [](const json& v) {
    return v.is_number_integer() && v.get<int64_t>() >= 0;
  };
  struct IdKey {
    const char* key;
    const char* what;
  };
  const std::string doc = std::string("the id of the ") + document +
                          " it measures (list_parts), not its name: a name "
                          "repoints silently on a rename";
  const IdKey ids[] = {
      {"study", "a study id (list_studies)"},
      {"mate", "a mate id (list_mates)"},
      {"relation", "a relation id (list_relations)"},
      {"motion_study", "a motion study id (list_motion_studies)"},
      {"setup", "a CAM setup id (list_cam_setups)"},
      {"configuration", "a configuration id of the part (list_configurations "
                        "{part}), 0 for the base"},
      {"group", "a mass group id (get_mass_groups)"}};
  if (m.contains("document") && !id(m.at("document")))
    refuse("document", doc);
  for (const IdKey& k : ids)
    if (m.contains(k.key) && !id(m.at(k.key)))
      refuse(k.key, k.what);
  if (m.contains("documents") && m.at("documents").is_array())
    for (const json& e : m.at("documents"))
      if (!id(e))
        throw std::runtime_error("measure " + kind +
                                 ": `measure.documents` lists part ids "
                                 "(list_parts), not " +
                                 e.dump());
  for (const char* k : {"allow_unverified", "allow_skipped", "whole_range"})
    if (m.contains(k) && !m.at(k).is_boolean())
      refuse(k, "true or false");
  for (const char* k :
       {"offset", "resolution", "allowance_mm", "lead_in_mm", "speed_rpm",
        "max_pressure_angle_deg", "within_deg", "deflection_mm", "fold_deg",
        "permissible_strain_pct", "design_factor", "spacing_mm", "within_mm"})
    if (m.contains(k) && !m.at(k).is_number())
      refuse(k, "a number");
  for (const char* k : {"samples", "rotations", "limit"})
    if (m.contains(k) &&
        !(m.at(k).is_number_integer() && m.at(k).get<int64_t>() >= 1))
      refuse(k, "a whole number");
  if (kind != "line_of_sight" && m.contains("by") && !m.at("by").is_string())
    refuse("by", "text");
  for (const char* k : {"expression", "unit"})
    if (m.contains(k) && !m.at(k).is_string())
      refuse(k, "text");
}

// An insertion's stated axis (docs/inspect/README.md#insertion): the path
// out of a seat no mate joins, as check_insertion takes it. Checked here as
// well as where it is measured, so a requirement that could never run is
// refused when it is written, not on its first check.
void ValidateInsertionAxis(const json& m) {
  if (m.contains("mate"))
    throw std::runtime_error("insertion takes its axis from ONE of `mate` and "
                             "`axis`, not both");
  const json& ax = m.at("axis");
  if (!ax.is_object())
    throw std::runtime_error("insertion axis is {origin_mm: [x, y, z], "
                             "direction: [x, y, z]} in the assembly's frame, "
                             "not " +
                             ax.dump());
  for (auto it = ax.begin(); it != ax.end(); ++it)
    if (it.key() != "origin_mm" && it.key() != "direction")
      throw std::runtime_error("insertion axis: unknown key '" + it.key() +
                               "' (accepted: origin_mm, direction)");
  for (const char* key : {"origin_mm", "direction"}) {
    const json* v = ax.contains(key) ? &ax.at(key) : nullptr;
    if (v == nullptr || !v->is_array() || v->size() != 3 ||
        !std::all_of(v->begin(), v->end(),
                     [](const json& c) { return c.is_number(); }))
      throw std::runtime_error(std::string("insertion axis `") + key +
                               "` is three numbers [x, y, z]" +
                               (v ? ", not " + v->dump() : ": it is missing"));
  }
  const json& d = ax.at("direction");
  if (!(std::hypot(d[0].get<double>(), d[1].get<double>(), d[2].get<double>()) >
        1e-9))
    throw std::runtime_error("insertion axis `direction` has no length: it "
                             "is the way the part slides");
}

// Each kind's own refusals for values the vocabulary fixes.
void ValidateValues(const std::string& kind, const json& m) {
  const auto oneOf = [&](const char* key,
                         std::initializer_list<const char*> ok) {
    if (!m.contains(key))
      return;
    const std::string v =
        m.at(key).is_string() ? m.at(key).get<std::string>() : m.at(key).dump();
    for (const char* o : ok)
      if (v == o)
        return;
    std::string list;
    for (const char* o : ok)
      list += (list.empty() ? "" : ", ") + std::string(o);
    throw std::runtime_error(kind + ": unknown " + key + " '" + v +
                             "' (accepted: " + list + ")");
  };
  // Over one motion study or several (docs/requirements/README.md
  // #over-several-studies): one key or the other, never both.
  if (m.contains("studies")) {
    if (m.contains("motion_study") || m.contains("study"))
      throw std::runtime_error(
          kind + ": one study (`" +
          (kind == "motion_clearance" ? "study" : "motion_study") +
          "`) or several (`studies`), not both");
    const json& st = m.at("studies");
    if (!st.is_array() || st.empty())
      throw std::runtime_error(kind + ": `studies` is a list of motion study "
                                      "ids (list_motion_studies), one or more");
    for (const json& v : st)
      if (!v.is_number_unsigned())
        throw std::runtime_error(kind +
                                 ": `studies` lists motion study ids "
                                 "(list_motion_studies), not " +
                                 v.dump());
  }
  if (kind == "motion_clearance") {
    if (!m.contains("study") && !m.contains("studies"))
      throw std::runtime_error("motion_clearance reads over a motion study "
                               "(`study`) or several (`studies`)");
    if (!m.contains("within_mm") || !(m.at("within_mm").get<double>() > 0.0))
      throw std::runtime_error("motion_clearance needs `within_mm` (mm, more "
                               "than 0): how near a pair must come to be "
                               "measured");
    oneOf("mode", {"mesh", "exact"});
    for (const char* key : {"of", "against"})
      if (m.contains(key)) {
        if (!m.at(key).is_array() || m.at(key).empty())
          throw std::runtime_error(std::string("motion_clearance: `") + key +
                                   "` is a list of occurrence ids or id "
                                   "chains (\"2/17\")");
        for (const json& v : m.at(key))
          (void)OccurrenceChain(v, key);
      }
    if (m.contains("except")) {
      if (!m.at("except").is_array())
        throw std::runtime_error("motion_clearance: `except` is a list of "
                                 "pairs [a, b] of occurrence ids or chains");
      for (const json& pr : m.at("except")) {
        if (!pr.is_array() || pr.size() != 2)
          throw std::runtime_error("motion_clearance: `except` is a list of "
                                   "pairs [a, b] of occurrence ids or "
                                   "chains, not " +
                                   pr.dump());
        (void)OccurrenceChain(pr[0], "except");
        (void)OccurrenceChain(pr[1], "except");
      }
    }
  }
  if (kind == "stack_up") {
    oneOf("method", {"worst_case", "rss", "monte_carlo"});
    oneOf("quantity", {"min", "max", "outside_ppm"});
    const json& terms = m.at("terms");
    if (!terms.is_array() || terms.size() < 2)
      throw std::runtime_error("stack_up terms is a list of two or more "
                               "terms, as the stack_up RPC takes them");
    if (m.at("quantity") == "outside_ppm") {
      if (m.at("method") != "monte_carlo")
        throw std::runtime_error("stack_up quantity outside_ppm is Monte "
                                 "Carlo's; worst case and RSS say min and "
                                 "max");
      if (!m.contains("limits_mm"))
        throw std::runtime_error("stack_up quantity outside_ppm needs "
                                 "limits_mm {min?, max?}: outside of what");
    }
    for (const char* key : {"trials", "seed"})
      if (m.contains(key) && !m.at(key).is_number_unsigned())
        throw std::runtime_error(std::string("stack_up ") + key +
                                 " is a whole number, not " + m.at(key).dump());
    if (m.contains("limits_mm") && !m.at("limits_mm").is_object())
      throw std::runtime_error("stack_up limits_mm is {min?, max?} in mm");
  }
  if (kind == "bbox" || kind == "centre_of_mass")
    oneOf("axis", {"x", "y", "z"});
  if (kind == "moment_of_inertia")
    oneOf("axis", {"xx", "yy", "zz"});
  if (kind == "mass" || kind == "centre_of_mass" ||
      kind == "moment_of_inertia") {
    if (m.contains("group") &&
        (m.contains("occurrences") || m.contains("excluding")))
      throw std::runtime_error(kind +
                               ": a mass group OR occurrences/excluding, "
                               "not both");
    for (const char* key : {"occurrences", "excluding"})
      if (m.contains(key)) {
        if (!m.at(key).is_array() || m.at(key).empty())
          throw std::runtime_error(kind + ": `" + key +
                                   "` is a list of occurrence ids or id "
                                   "chains (\"2/17\")");
        for (const json& v : m.at(key))
          (void)OccurrenceChain(v, key);
      }
  }
  if (kind == "study_probe") {
    oneOf("quantity", {"translation", "rotation", "displacement_at",
                       "von_mises_max", "von_mises_mean", "principal_max",
                       "across_layers_max", "principal_strain_max"});
    {
      const bool across =
          m.value("quantity", std::string()) == "across_layers_max";
      if (across != m.contains("layer_normal"))
        throw std::runtime_error(
            "study_probe takes `layer_normal` (the printed part's build "
            "direction [x, y, z], unitless) with quantity across_layers_max, "
            "and only with it");
    }
    const bool face = m.contains("face");
    const bool formula = m.contains("readings") || m.contains("expression");
    if (face == formula)
      throw std::runtime_error(
          "study_probe measures ONE face ({face, at?, quantity?}) or a "
          "formula over several ({readings: {name: {face, at?}}, "
          "expression}); pass exactly one of the two");
    if (formula && !(m.contains("readings") && m.contains("expression")))
      throw std::runtime_error(
          "study_probe's formula needs both `readings` (name -> {face, at?}) "
          "and `expression` (over <name>_tx/_ty/_tz, _rx/_ry/_rz, "
          "_dx/_dy/_dz, _cx/_cy/_cz, _vmmax/_vmmean and the project's "
          "variables)");
    if (formula) {
      if (!m.at("readings").is_object() || m.at("readings").empty())
        throw std::runtime_error(
            "study_probe readings is an object: name -> {face, at?}");
      for (auto it = m.at("readings").begin(); it != m.at("readings").end();
           ++it) {
        if (!it.value().is_object() || !it.value().contains("face"))
          throw std::runtime_error("study_probe reading '" + it.key() +
                                   "' is {face, at?}");
        for (auto k = it.value().begin(); k != it.value().end(); ++k)
          if (k.key() != "face" && k.key() != "at")
            throw std::runtime_error("study_probe reading '" + it.key() +
                                     "': unknown key '" + k.key() +
                                     "' (accepted: face, at)");
      }
    }
    if (m.value("quantity", std::string()) == "displacement_at" &&
        !m.contains("at"))
      throw std::runtime_error(
          "study_probe quantity displacement_at needs `at`, the point "
          "[x, y, z] mm the face's motion is carried to");
  } else if (kind == "route") {
    if (!m.at("route").is_number_unsigned())
      throw std::runtime_error("route's `route` is the route's id "
                               "(list_routes)");
    if (m.contains("study") && !m.at("study").is_number_unsigned())
      throw std::runtime_error("route's `study` is a motion study's id");
    if (m.contains("checks")) {
      static const std::vector<std::string> known = {
          "bend_radius",    "fit",       "clip_off_straight", "clip_spacing",
          "does_not_reach", "clearance", "length_change",     "builds",
          "moves",          "clamp"};
      if (!m.at("checks").is_array() || m.at("checks").empty())
        throw std::runtime_error("route's `checks` is a list of check names: " +
                                 Join(known));
      for (const json& c : m.at("checks"))
        if (!c.is_string() || std::find(known.begin(), known.end(),
                                        c.get<std::string>()) == known.end())
          throw std::runtime_error("route check " + c.dump() +
                                   " is not one of " + Join(known));
    }
    if (m.contains("clearance_to") && !m.at("clearance_to").is_array())
      throw std::runtime_error("route's `clearance_to` is a list of "
                               "occurrence paths");
  } else if (kind == "mate_reaction") {
    // The words a worst reaction case takes too: one parser.
    if (m.contains("quantity")) {
      const json& q = m.at("quantity");
      try {
        (void)reactions::ParseQuantity(q.is_string() ? q.get<std::string>()
                                                     : q.dump());
      } catch (const std::exception& e) {
        throw std::runtime_error(kind + ": " + e.what());
      }
    }
    if (m.contains("case") == m.contains("cases"))
      throw std::runtime_error(
          "mate_reaction reads one reaction case (`case`, its id) or the "
          "largest over several (`cases`, their ids): exactly one of the "
          "two");
    if (m.contains("case") && !m.at("case").is_number_unsigned())
      throw std::runtime_error("mate_reaction's `case` is a reaction case's "
                               "id (list_reaction_cases)");
    if (m.contains("cases")) {
      const json& cs = m.at("cases");
      if (!cs.is_array() || cs.empty())
        throw std::runtime_error("mate_reaction's `cases` is a list of "
                                 "reaction case ids, one or more");
      for (const json& c : cs)
        if (!c.is_number_unsigned())
          throw std::runtime_error("mate_reaction's `cases` is a list of "
                                   "reaction case ids, not " +
                                   c.dump());
    }
    if (!m.at("mate").is_number_unsigned())
      throw std::runtime_error("mate_reaction's `mate` is the mate's id");
  } else if (kind == "follower") {
    oneOf("quantity", {"liftoff_rpm", "drop_rpm", "pressure_angle_deg",
                       "deviation_mm", "deviation_deg", "gap_mm", "gap_deg"});
  } else if (kind == "flexure") {
    // A member meant to bend, held to the strain its root takes at the
    // deflection it is designed for (docs/requirements/README.md#flexure).
    oneOf("flex_plane", {"in_layer", "across_layers"});
    if (m.contains("deflection_mm") == m.contains("fold_deg"))
      throw std::runtime_error(
          "flexure needs how far the member bends: `deflection_mm` (how far "
          "its `face` moves) or `fold_deg` (how far it turns, a hinge); "
          "exactly one of the two");
    for (const char* k :
         {"deflection_mm", "fold_deg", "permissible_strain_pct"})
      if (m.contains(k) && !(m.at(k).get<double>() > 0.0))
        throw std::runtime_error(std::string("flexure ") + k +
                                 " is more than 0, not " + m.at(k).dump());
    if (m.contains("design_factor") &&
        !(m.at("design_factor").get<double>() >= 1.0))
      throw std::runtime_error("flexure design_factor divides the "
                               "permissible strain: it is 1 or more, not " +
                               m.at("design_factor").dump());
    if (m.contains("direction")) {
      const json& d = m.at("direction");
      if (!d.is_array() || d.size() != 3 || !d[0].is_number() ||
          !d[1].is_number() || !d[2].is_number() ||
          (d[0].get<double>() == 0.0 && d[1].get<double>() == 0.0 &&
           d[2].get<double>() == 0.0))
        throw std::runtime_error(
            "flexure direction is the way the deflection is measured, a "
            "non-zero [x, y, z] in the part's frame, not " +
            d.dump());
      if (m.contains("fold_deg"))
        throw std::runtime_error("flexure takes `direction` with "
                                 "deflection_mm: a fold is a turn, which has "
                                 "none");
    }
    const json& root = m.at("root");
    if (!root.is_array() || root.empty())
      throw std::runtime_error(
          "flexure root is a non-empty list of the faces the bend strains, "
          "each as add_load takes a face ({feature_id, element}), not " +
          root.dump());
  } else if (kind == "study_result") {
    oneOf("quantity",
          {"max_displacement", "max_von_mises", "factor_of_safety",
           "buckling_factor", "max_plastic_strain", "max_temperature",
           "temperature_margin", "member_stress", "member_fos",
           "torsional_stiffness", "displacement_at", "member_axial_max",
           "member_axial_min", "member_stress_ratio", "member_buckling_ratio",
           "member_strain_energy", "stress_ratio", "buckling_ratio"});
    // A beam study's (docs/simulation/README.md#beam-studies): a member by
    // name, the twist probe, a point's motion; each key with its quantity
    // only.
    const std::string q = m.value("quantity", std::string());
    const bool member = q.starts_with("member_");
    if (member != m.contains("member"))
      throw std::runtime_error("study_result takes `member` (a beam study's "
                               "member, by its body's name) with a member_ "
                               "quantity (member_stress, member_fos, "
                               "member_axial_max, member_axial_min, "
                               "member_stress_ratio, member_buckling_ratio, "
                               "member_strain_energy), and only with one");
    if ((q == "torsional_stiffness") != m.contains("rotation"))
      throw std::runtime_error(
          "study_result takes `rotation` {points_mm, axis_origin_mm, "
          "axis_dir} with quantity torsional_stiffness, and only with it");
    if ((q == "displacement_at") != m.contains("at"))
      throw std::runtime_error("study_result takes `at` ([x, y, z] mm, or a "
                               "named point) with quantity displacement_at, "
                               "and only with it");
    if (member && !m.at("member").is_string())
      throw std::runtime_error("study_result member is a name");
    if (m.contains("rotation")) {
      const json& r = m.at("rotation");
      if (!r.is_object() || !r.contains("points_mm") ||
          !r.contains("axis_origin_mm") || !r.contains("axis_dir"))
        throw std::runtime_error("study_result rotation is {points_mm, "
                                 "axis_origin_mm, axis_dir}");
    }
  } else if (kind == "motion_value") {
    (void)motionvalue::ParseSpec(m, true);
  } else if (kind == "min_radius") {
    (void)partmeasure::RadiusQueryFrom(m);
  } else if (kind == "clearance" || kind == "contact" || kind == "seal" ||
             kind == "insertion" || kind == "contained_in") {
    if (kind == "clearance")
      oneOf("mode", {"mesh", "exact"});
    else if (kind == "insertion") {
      oneOf("entry", {"positive", "negative", "either"});
      if (m.contains("axis"))
        ValidateInsertionAxis(m);
    } else if (kind == "contact") {
      oneOf("expect", {"clear", "touching", "not_clashing"});
      // One body of a side's part (docs/inspect/README.md#one-body-of-a-part)
      for (const char* key : {"a_body", "b_body"})
        if (m.contains(key) &&
            !(m.at(key).is_string() && !m.at(key).get<std::string>().empty()) &&
            !(m.at(key).is_number_integer() && m.at(key).get<int64_t>() > 0))
          throw std::runtime_error(std::string("contact ") + key +
                                   " is a body's name or the id of the "
                                   "feature that created it, not " +
                                   m.at(key).dump());
    }
    const std::vector<uint64_t> a = OccurrenceChain(m.at("a"), kind + " a"),
                                b = OccurrenceChain(m.at("b"), kind + " b");
    if (a == b)
      throw std::runtime_error(kind +
                               (kind == "contained_in"
                                    ? ": an occurrence is not a volume "
                                      "round itself"
                                    : ": an occurrence cannot clear "
                                      "itself") +
                               " -- `a` and `b` are the same");
    const auto& shorter = a.size() < b.size() ? a : b;
    const auto& longer = a.size() < b.size() ? b : a;
    if (std::equal(shorter.begin(), shorter.end(), longer.begin()))
      throw std::runtime_error(kind + ": `a` and `b` overlap -- one names an "
                                      "occurrence inside the other");
  } else if (kind == "fit_class") {
    oneOf("class", {"clearance", "transition", "interference"});
  } else if (kind == "check_seat" || kind == "bearing_bore") {
    const json& o = m.at("occurrences");
    if (!o.is_array() || o.empty())
      throw std::runtime_error(
          kind + " occurrences is a non-empty list of bearing occurrence ids");
    for (const json& id : o)
      if (!id.is_number_integer() || id.get<int64_t>() < 0)
        throw std::runtime_error(kind +
                                 " occurrences are occurrence ids "
                                 "(list_occurrences), not " +
                                 id.dump());
  } else if (kind == "section_area") {
    oneOf("of", {"material", "enclosed"});
    oneOf("base_plane", {"xy", "xz", "yz"});
    const bool byBase = m.contains("base_plane");
    const bool byPoint = m.contains("origin") || m.contains("normal");
    if (byBase == byPoint)
      throw std::runtime_error(
          "section_area cuts on ONE plane: {base_plane: xy|xz|yz, offset} or "
          "{origin: [x, y, z], normal: [x, y, z]}; pass exactly one of the "
          "two");
    // A requirement's plane is stated, never "the middle of what is shown":
    // that moves with the model, and the area with it.
    if (byBase && !(m.contains("offset") && m.at("offset").is_number()))
      throw std::runtime_error("section_area base_plane needs `offset`, mm "
                               "along the plane's normal");
    const auto vec3 = [&](const char* key) {
      if (!m.contains(key))
        throw std::runtime_error(std::string("section_area needs both "
                                             "`origin` and `normal`; `") +
                                 key + "` is missing");
      const json& v = m.at(key);
      if (!v.is_array() || v.size() != 3 ||
          !std::all_of(v.begin(), v.end(),
                       [](const json& c) { return c.is_number(); }))
        throw std::runtime_error(std::string("section_area ") + key +
                                 " is [x, y, z], not " + v.dump());
    };
    if (byPoint) {
      vec3("origin");
      vec3("normal");
      const json& n = m.at("normal");
      if (std::hypot(n[0].get<double>(), n[1].get<double>(),
                     n[2].get<double>()) < 1e-12)
        throw std::runtime_error("section_area normal is a direction, not "
                                 "zero");
    }
    if (m.contains("bodies")) {
      const json& b = m.at("bodies");
      if (!b.is_array() || b.empty())
        throw std::runtime_error("section_area bodies is a non-empty list of "
                                 "body names or the feature ids that created "
                                 "them");
      for (const json& e : b)
        if (!e.is_string() && !(e.is_number_integer() && e.get<int64_t>() > 0))
          throw std::runtime_error("section_area bodies are body names or "
                                   "feature ids, not " +
                                   e.dump());
    }
  } else if (kind == "check_fasteners") {
    if (m.contains("allow")) {
      const json& a = m.at("allow");
      if (!a.is_array())
        throw std::runtime_error(
            "check_fasteners allow is a list of {part?, why?}: a finding is "
            "allowed when its part starts with `part` and its reason "
            "contains `why`");
      for (const json& e : a) {
        if (!e.is_object() || e.empty())
          throw std::runtime_error(
              "check_fasteners allow entry is {part?, why?, max?}, not " +
              e.dump());
        for (auto k = e.begin(); k != e.end(); ++k)
          if (k.key() != "part" && k.key() != "why" && k.key() != "max")
            throw std::runtime_error("check_fasteners allow: unknown key '" +
                                     k.key() + "' (accepted: part, why, max)");
        if (e.contains("max") && !(e.at("max").is_number_integer() &&
                                   e.at("max").get<int64_t>() >= 0))
          throw std::runtime_error("check_fasteners allow: `max` is how many "
                                   "findings the entry may match, a count");
      }
    }
  } else if (kind == "fasteners") {
    const json& l = m.at("loads");
    if (l.is_object()) {
      if (!l.contains("study") || !l.at("study").is_number_unsigned())
        throw std::runtime_error(
            "fasteners loads from a study are {study: its id, case?}");
    } else if (!l.is_array() || l.empty()) {
      throw std::runtime_error(
          "fasteners loads is a list of {screws | group, axial_n?, shear_n?} "
          "or {study, case?}, as check_fasteners takes them");
    }
    if (m.contains("slip_friction") &&
        !(m.at("slip_friction").is_number() &&
          m.at("slip_friction").get<double>() > 0.0 &&
          m.at("slip_friction").get<double>() < 1.0))
      throw std::runtime_error(
          "fasteners slip_friction is a coefficient between 0 and 1");
    if (m.contains("allow_unchecked") && !m.at("allow_unchecked").is_boolean())
      throw std::runtime_error("fasteners allow_unchecked is true or false");
  } else if (kind == "attached") {
    for (const char* key : {"ground", "occurrences"}) {
      if (!m.contains(key))
        continue;
      const json& v = m.at(key);
      if (!v.is_array() || v.empty())
        throw std::runtime_error(
            std::string("attached ") + key +
            " is a non-empty list of occurrence ids or paths of names "
            "(\"Frame/Main hoop\")");
      for (const json& e : v)
        if (!(e.is_number_integer() && e.get<int64_t>() > 0) &&
            !(e.is_string() && !e.get<std::string>().empty()))
          throw std::runtime_error(std::string("attached ") + key +
                                   ": an occurrence id or a path of names, "
                                   "not " +
                                   e.dump());
    }
  } else if (kind == "check_literals") {
    if (m.contains("document") && m.contains("documents"))
      throw std::runtime_error("check_literals reads one part (`document`), "
                               "several (`documents`), or every part "
                               "(neither); not both");
    if (m.contains("documents") &&
        (!m.at("documents").is_array() || m.at("documents").empty()))
      throw std::runtime_error(
          "check_literals documents is a non-empty list of part ids");
  } else if (kind == "cam_verify") {
    if (m.contains("allow_uncut") && !m.at("allow_uncut").is_array())
      throw std::runtime_error(
          "cam_verify allow_uncut is a list of what-prefixes ('M4') the job "
          "may leave uncut");
  } else if (kind == "line_of_sight") {
    oneOf("expect", {"clear", "blocked"});
    const std::string exp = m.at("expect").get<std::string>();
    if (exp == "clear" && m.contains("by"))
      throw std::runtime_error(
          "line_of_sight: `by` is only accepted when `expect` is 'blocked'");
    if (exp == "blocked" &&
        (!m.contains("by") || !m.at("by").is_array() || m.at("by").empty()))
      throw std::runtime_error(
          "line_of_sight: `expect: \"blocked\"` requires non-empty `by`");
    if (m.contains("spacing_mm")) {
      const double sp = m.at("spacing_mm").get<double>();
      if (!std::isfinite(sp) || sp <= 0.0)
        throw std::runtime_error("line_of_sight: `spacing_mm` must be > 0");
    }
    const auto vec3 = [](const json& v, const std::string& what) {
      if (!v.is_array() || v.size() != 3 ||
          !std::all_of(v.begin(), v.end(), [](const json& c) {
            return c.is_number() && std::isfinite(c.get<double>());
          }))
        throw std::runtime_error(what + " is [x, y, z], not " + v.dump());
    };
    const auto checkBodies = [](const json& b, const std::string& what) {
      if (!b.is_array() || b.empty())
        throw std::runtime_error(
            what + ".bodies is a non-empty list of body names or indices");
      for (size_t i = 0; i < b.size(); i++) {
        const json& e = b[i];
        if (!((e.is_string() && !e.get<std::string>().empty()) ||
              (e.is_number_integer() && e.get<int64_t>() >= 0)))
          throw std::runtime_error(what + ".bodies[" + std::to_string(i) +
                                   "] is a body name or non-negative index");
      }
    };
    const auto checkPlane = [&](const json& cl, const std::string& what) {
      if (!cl.is_object())
        throw std::runtime_error(what + " is {origin_mm, normal}");
      readctx::RefuseUnknownKeys(cl, {"origin_mm", "normal"}, what);
      if (!cl.contains("origin_mm") || !cl.contains("normal"))
        throw std::runtime_error(what + " requires `origin_mm` and `normal`");
      vec3(cl.at("origin_mm"), what + ".origin_mm");
      vec3(cl.at("normal"), what + ".normal");
      const json& n = cl.at("normal");
      if (std::hypot(n[0].get<double>(), n[1].get<double>(),
                     n[2].get<double>()) <= 1e-12)
        throw std::runtime_error(what + ".normal must be non-zero");
    };
    const auto checkTargets = [&](const json& arr, bool allowEmpty,
                                  const std::string& what,
                                  bool allowClip = false) {
      if (!arr.is_array() || (!allowEmpty && arr.empty()))
        throw std::runtime_error(what + " is a " +
                                 (allowEmpty ? "" : "non-empty ") +
                                 "list of occurrence targets");
      for (size_t i = 0; i < arr.size(); i++) {
        const json& e = arr[i];
        const std::string label = what + "[" + std::to_string(i) + "]";
        if (e.is_object()) {
          if (allowClip)
            readctx::RefuseUnknownKeys(e, {"occurrence", "bodies", "clip"},
                                       label);
          else
            readctx::RefuseUnknownKeys(e, {"occurrence", "bodies"}, label);
          if (!e.contains("occurrence"))
            throw std::runtime_error(label + " requires `occurrence`");
          (void)OccurrenceChain(e.at("occurrence"), label + ".occurrence");
          if (e.contains("bodies"))
            checkBodies(e.at("bodies"), label);
          if (e.contains("clip")) {
            const json& cl = e.at("clip");
            if (cl.is_array()) {
              if (cl.empty())
                throw std::runtime_error(label + ".clip must not be empty");
              for (size_t k = 0; k < cl.size(); k++)
                checkPlane(cl[k], label + ".clip[" + std::to_string(k) + "]");
            } else {
              checkPlane(cl, label + ".clip");
            }
          }
        } else {
          (void)OccurrenceChain(e, label);
        }
      }
    };
    const auto checkRegion = [&](const json& obj, const std::string& label) {
      if (!obj.is_object())
        throw std::runtime_error(label + " must be a region object");
      readctx::RefuseUnknownKeys(
          obj, {"points_mm", "occurrence", "bodies", "faces", "clip"}, label);
      const bool hasPts = obj.contains("points_mm");
      const bool hasOcc = obj.contains("occurrence");
      if (hasPts == hasOcc)
        throw std::runtime_error(
            label + " must specify either `points_mm` or `occurrence`");
      if (obj.contains("clip")) {
        const json& cl = obj.at("clip");
        if (!cl.is_object())
          throw std::runtime_error(label + ".clip is {origin_mm, normal}");
        readctx::RefuseUnknownKeys(cl, {"origin_mm", "normal"},
                                   label + ".clip");
        if (!cl.contains("origin_mm") || !cl.contains("normal"))
          throw std::runtime_error(label +
                                   ".clip requires `origin_mm` and `normal`");
        vec3(cl.at("origin_mm"), label + ".clip.origin_mm");
        vec3(cl.at("normal"), label + ".clip.normal");
        const json& n = cl.at("normal");
        if (std::hypot(n[0].get<double>(), n[1].get<double>(),
                       n[2].get<double>()) <= 1e-12)
          throw std::runtime_error(label + ".clip.normal must be non-zero");
      }
      if (hasPts) {
        if (obj.contains("bodies") || obj.contains("faces"))
          throw std::runtime_error(
              label + ": `bodies`/`faces` cannot be combined with `points_mm`");
        const json& pts = obj.at("points_mm");
        if (!pts.is_array() || pts.empty())
          throw std::runtime_error(label +
                                   ".points_mm must be a non-empty list");
        for (size_t k = 0; k < pts.size(); k++)
          vec3(pts[k], label + ".points_mm[" + std::to_string(k) + "]");
        return;
      }
      (void)OccurrenceChain(obj.at("occurrence"), label + ".occurrence");
      if (obj.contains("bodies") && obj.contains("faces"))
        throw std::runtime_error(label +
                                 ": specify `bodies` or `faces`, not both");
      if (obj.contains("bodies"))
        checkBodies(obj.at("bodies"), label);
      if (obj.contains("faces")) {
        const json& fs = obj.at("faces");
        if (!fs.is_array() || fs.empty())
          throw std::runtime_error(label + ".faces must be a non-empty list");
        for (size_t k = 0; k < fs.size(); k++) {
          const json& fj = fs[k];
          const std::string fl = label + ".faces[" + std::to_string(k) + "]";
          if (!fj.is_object())
            throw std::runtime_error(fl + " must be {feature_id, element}");
          readctx::RefuseUnknownKeys(fj, {"feature_id", "element"}, fl);
          if (!fj.contains("feature_id") || !fj.contains("element"))
            throw std::runtime_error(fl +
                                     " requires `feature_id` and `element`");
          if (!fj.at("feature_id").is_number_integer() ||
              fj.at("feature_id").get<int64_t>() <= 0)
            throw std::runtime_error(fl +
                                     ".feature_id must be a positive integer");
          if (!fj.at("element").is_string() ||
              fj.at("element").get<std::string>().empty())
            throw std::runtime_error(fl +
                                     ".element must be a non-empty string");
        }
      }
    };
    const auto checkRegions = [&](const json& val, const std::string& what) {
      if (val.is_object()) {
        checkRegion(val, what);
      } else if (val.is_array() && !val.empty()) {
        for (size_t i = 0; i < val.size(); i++)
          checkRegion(val[i], what + "[" + std::to_string(i) + "]");
      } else {
        throw std::runtime_error(
            what + " must be a region object or non-empty list of them");
      }
    };
    if (m.contains("ignore"))
      checkTargets(m.at("ignore"), true, "line_of_sight.ignore");
    if (m.contains("by"))
      checkTargets(m.at("by"), false, "line_of_sight.by", true);
    checkRegions(m.at("to"), "line_of_sight.to");
    const json& fromVal = m.at("from");
    if (fromVal.is_object() && fromVal.contains("groups")) {
      readctx::RefuseUnknownKeys(fromVal, {"groups"}, "line_of_sight.from");
      const json& groups = fromVal.at("groups");
      if (!groups.is_array() || groups.empty())
        throw std::runtime_error(
            "line_of_sight: `from.groups` must be a non-empty list");
      for (size_t gi = 0; gi < groups.size(); gi++) {
        const json& g = groups[gi];
        const std::string gl =
            "line_of_sight.from.groups[" + std::to_string(gi) + "]";
        if (!g.is_object())
          throw std::runtime_error(gl + " must be an object");
        readctx::RefuseUnknownKeys(g, {"name", "points_mm", "ignore"}, gl);
        if (g.contains("name") && !g.at("name").is_string())
          throw std::runtime_error(gl + ".name must be a string");
        if (!g.contains("points_mm") || !g.at("points_mm").is_array() ||
            g.at("points_mm").empty())
          throw std::runtime_error(gl + ".points_mm must be a non-empty list");
        for (size_t k = 0; k < g.at("points_mm").size(); k++)
          vec3(g.at("points_mm")[k],
               gl + ".points_mm[" + std::to_string(k) + "]");
        if (g.contains("ignore"))
          checkTargets(g.at("ignore"), true, gl + ".ignore");
      }
    } else {
      checkRegions(fromVal, "line_of_sight.from");
    }
  } else if (kind == "reported") {
    if (m.at("by").get<std::string>().empty())
      throw std::runtime_error(
          "measure reported: `by` cannot be empty (name who computes it)");
    if (m.contains("unit") && m.at("unit").get<std::string>().empty())
      throw std::runtime_error("measure reported: `unit` cannot be empty");
    if (m.contains("inputs")) {
      const json& in = m.at("inputs");
      if (!in.is_object())
        throw std::runtime_error(
            "measure reported: `inputs` is {documents?, studies?, "
            "motion_studies?, variables?}, not " +
            in.dump());
      readctx::RefuseUnknownKeys(
          in, {"documents", "studies", "motion_studies", "variables"},
          "measure reported.inputs");
      if (in.contains("documents")) {
        const json& docs = in.at("documents");
        if (!docs.is_array())
          throw std::runtime_error(
              "measure reported: `inputs.documents` is a list of document ids");
        for (const json& d : docs)
          if (!readctx::IsWhole(d))
            throw std::runtime_error(
                "measure reported: `inputs.documents` takes document ids "
                "(whole numbers), not " +
                d.dump());
      }
      for (const char* k : {"studies", "motion_studies"}) {
        if (!in.contains(k))
          continue;
        const json& arr = in.at(k);
        if (!arr.is_array())
          throw std::runtime_error(std::string("measure reported: `inputs.") +
                                   k +
                                   "` is a list of {document, study} objects");
        for (const json& s : arr) {
          readctx::RefuseUnknownKeys(s, {"document", "study"},
                                     std::string("measure reported.inputs.") +
                                         k);
          if (!s.contains("document") || !readctx::IsWhole(s.at("document")))
            throw std::runtime_error(std::string("measure reported.inputs.") +
                                     k + ": `document` is a document id, not " +
                                     s.dump());
          if (!s.contains("study") ||
              !(readctx::IsWhole(s.at("study")) ||
                (s.at("study").is_string() &&
                 !s.at("study").get<std::string>().empty())))
            throw std::runtime_error(
                std::string("measure reported.inputs.") + k +
                ": `study` is a study id or non-empty name, not " + s.dump());
        }
      }
      if (in.contains("variables")) {
        const json& vars = in.at("variables");
        if (!vars.is_array())
          throw std::runtime_error(
              "measure reported: `inputs.variables` is a list of variable "
              "names");
        for (const json& v : vars)
          if (!v.is_string() || v.get<std::string>().empty())
            throw std::runtime_error(
                "measure reported: `inputs.variables` takes variable names "
                "(non-empty text), not " +
                v.dump());
      }
    }
  }
}

} // namespace

std::string MeasureKindList() {
  std::vector<std::string> v;
  for (const char* k : kMeasureKinds)
    v.push_back(k);
  return Join(v);
}

std::string BoundKindList() {
  std::vector<std::string> v;
  for (const char* k : kBoundKinds)
    v.push_back(k);
  return Join(v);
}

bool IsNumericKind(const std::string& kind) {
  const KindSpec* s = SpecFor(kind);
  return s != nullptr && s->numeric;
}

std::vector<std::string> MeasureKeys(const std::string& kind) {
  const KindSpec* s = SpecFor(kind);
  return s ? s->keys : std::vector<std::string>{};
}

std::vector<std::string> RequiredMeasureKeys(const std::string& kind) {
  const KindSpec* s = SpecFor(kind);
  return s ? s->required : std::vector<std::string>{};
}

std::string DocumentKindFor(const std::string& kind) {
  const KindSpec* s = SpecFor(kind);
  return s ? s->document : "";
}

std::string OccurrenceChainText(const std::vector<uint64_t>& chain) {
  std::string out;
  for (uint64_t id : chain)
    out += (out.empty() ? "" : "/") + std::to_string(id);
  return out;
}

std::vector<uint64_t> OccurrenceChain(const json& v, const std::string& what) {
  const std::string refusal =
      what +
      " is an occurrence id (list_occurrences) or an id chain into a "
      "sub-assembly (\"2/17\"), not " +
      v.dump() + " -- ids, not names: a name repoints silently on a rename";
  if (v.is_number_integer()) {
    if (v.get<int64_t>() < 0)
      throw std::runtime_error(refusal);
    return {v.get<uint64_t>()};
  }
  if (!v.is_string())
    throw std::runtime_error(refusal);
  const std::string s = v.get<std::string>();
  std::vector<uint64_t> chain;
  size_t at = 0;
  while (true) {
    const size_t slash = s.find('/', at);
    const std::string step = s.substr(
        at, slash == std::string::npos ? std::string::npos : slash - at);
    if (step.empty() || step.size() > 19 ||
        !std::all_of(step.begin(), step.end(),
                     [](unsigned char c) { return std::isdigit(c) != 0; }))
      throw std::runtime_error(refusal);
    chain.push_back(std::stoull(step));
    if (slash == std::string::npos)
      break;
    at = slash + 1;
  }
  return chain;
}

void Validate(const json& measure, const Bound& bound) {
  if (!measure.is_object() || !measure.contains("kind") ||
      !measure.at("kind").is_string())
    throw std::runtime_error("a requirement's measure is {kind, ...}; kinds: " +
                             MeasureKindList());
  const std::string kind = measure.at("kind").get<std::string>();
  const KindSpec* spec = SpecFor(kind);
  if (spec == nullptr)
    throw std::runtime_error("unknown measure kind '" + kind +
                             "' (accepted: " + MeasureKindList() + ")");
  for (auto it = measure.begin(); it != measure.end(); ++it) {
    if (it.key() == "kind")
      continue;
    if (std::find(spec->keys.begin(), spec->keys.end(), it.key()) ==
        spec->keys.end())
      throw std::runtime_error("measure " + kind + ": unknown key '" +
                               it.key() + "' (accepted: " + Join(spec->keys) +
                               ")");
  }
  for (const std::string& k : spec->required)
    if (!measure.contains(k))
      throw std::runtime_error("measure " + kind + " needs `" + k +
                               "` (it takes: " + Join(spec->keys) + ")");
  ValidateTypes(kind, spec->document, measure);
  ValidateValues(kind, measure);
  if (kind == "expression") {
    if (measure.at("expression").get<std::string>().empty())
      throw std::runtime_error("measure expression: `measure.expression` is a "
                               "formula over the variables (\"od - bore\"), "
                               "not empty");
    // A configuration belongs to a part: without one there is nothing to
    // read it on.
    if (measure.contains("configuration") && !measure.contains("document"))
      throw std::runtime_error(
          "measure expression: `configuration` names one of a PART's "
          "configurations, so it needs `document` (the part's id)");
  }

  bool knownBound = false;
  for (const char* b : kBoundKinds)
    knownBound |= bound.kind == b;
  if (!knownBound)
    throw std::runtime_error("unknown bound kind '" + bound.kind +
                             "' (accepted: " + BoundKindList() + ")");
  if (kind == "reported") {
    if (bound.kind == "pass" && measure.contains("unit"))
      throw std::runtime_error(
          "measure reported with bound `pass` is a verdict: omit `unit`");
    if (bound.kind != "pass" && (!measure.contains("unit") ||
                                 measure.at("unit").get<std::string>().empty()))
      throw std::runtime_error(
          "measure reported is a number when bound is `" + bound.kind +
          "`: set a non-empty `unit` (or bound `pass` for a verdict)");
    // What it was computed from: a row with no input never goes stale, so
    // its pass would outlive every edit to the design it judges.
    bool anyInput = false;
    if (measure.contains("inputs") && measure.at("inputs").is_object())
      for (const char* k :
           {"documents", "studies", "motion_studies", "variables"})
        anyInput = anyInput || (measure.at("inputs").contains(k) &&
                                measure.at("inputs").at(k).is_array() &&
                                !measure.at("inputs").at(k).empty());
    if (!anyInput)
      throw std::runtime_error(
          "measure reported: `inputs` must name at least one document, "
          "study, motion study or variable it was computed from (a row "
          "with none never goes stale)");
  } else {
    if (spec->numeric && bound.kind == "pass")
      throw std::runtime_error(
          "measure " + kind +
          " is a number: bound it at_most, at_least or within, not pass");
    if (!spec->numeric && bound.kind != "pass")
      throw std::runtime_error("measure " + kind +
                               " is a verdict: its bound is pass, not " +
                               bound.kind);
  }
  if (bound.kind == "within" && bound.min.expr.empty() &&
      bound.max.expr.empty() && bound.min > bound.max)
    throw std::runtime_error("bound within: min is above max");
}

Bound BoundFromJson(const json& j) {
  if (!j.is_object() || !j.contains("kind") || !j.at("kind").is_string())
    throw std::runtime_error("a bound is {kind, value?, min?, max?}; kinds: " +
                             BoundKindList());
  Bound b;
  b.kind = j.at("kind").get<std::string>();
  const auto only = [&](std::initializer_list<const char*> keys) {
    for (auto it = j.begin(); it != j.end(); ++it) {
      if (it.key() == "kind")
        continue;
      bool ok = false;
      for (const char* k : keys)
        ok |= it.key() == k;
      if (!ok) {
        std::string list;
        for (const char* k : keys)
          list += (list.empty() ? "" : ", ") + std::string(k);
        throw std::runtime_error(
            "bound " + b.kind + ": unknown key '" + it.key() +
            "' (accepted: " + (list.empty() ? "none" : list) + ")");
      }
    }
  };
  if (b.kind == "at_most" || b.kind == "at_least") {
    only({"value"});
    if (!j.contains("value"))
      throw std::runtime_error("bound " + b.kind + " needs `value`");
    ReadSide(j, "value", b.value.value, b.value.expr);
  } else if (b.kind == "within") {
    only({"min", "max"});
    if (!j.contains("min") || !j.contains("max"))
      throw std::runtime_error("bound within needs `min` and `max`");
    ReadSide(j, "min", b.min.value, b.min.expr);
    ReadSide(j, "max", b.max.value, b.max.expr);
  } else if (b.kind == "pass") {
    only({});
  } else {
    throw std::runtime_error("unknown bound kind '" + b.kind +
                             "' (accepted: " + BoundKindList() + ")");
  }
  return b;
}

json BoundToJson(const Bound& b) {
  json j{{"kind", b.kind}};
  if (b.kind == "at_most" || b.kind == "at_least")
    WriteSide(j, "value", b.value, b.value.expr);
  else if (b.kind == "within") {
    WriteSide(j, "min", b.min, b.min.expr);
    WriteSide(j, "max", b.max, b.max.expr);
  }
  return j;
}

json EvidenceToJson(const Evidence& e) {
  json j{{"pass", e.pass},
         {"input_hash", inputhash::Hex(e.inputHash)},
         {"revision", e.revision}};
  if (e.value)
    j["value"] = *e.value;
  if (!e.unit.empty())
    j["unit"] = e.unit;
  if (!e.error.empty())
    j["error"] = e.error;
  if (e.limit)
    j["limit"] = *e.limit;
  if (e.limitMin)
    j["limit_min"] = *e.limitMin;
  if (e.limitMax)
    j["limit_max"] = *e.limitMax;
  if (!e.detail.is_null() && !e.detail.empty())
    j["detail"] = e.detail;
  if (!e.checkedAt.empty())
    j["checked_at"] = e.checkedAt;
  if (e.reported) {
    json rep{{"by", e.reported->by}};
    if (!e.reported->version.empty())
      rep["version"] = e.reported->version;
    j["reported"] = std::move(rep);
  }
  return j;
}

Evidence EvidenceFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j,
                             {"pass", "input_hash", "revision", "value", "unit",
                              "error", "limit", "limit_min", "limit_max",
                              "detail", "checked_at", "reported"},
                             "requirement evidence");
  Evidence e;
  e.taken = true;
  e.pass = j.value("pass", false);
  const std::string hex = j.value("input_hash", std::string());
  if (!inputhash::FromHex(hex, e.inputHash))
    throw std::runtime_error("requirement evidence: input_hash '" + hex +
                             "' is not 0x + 16 hex digits");
  e.revision = j.value("revision", 0);
  if (j.contains("value")) {
    if (!j.at("value").is_number())
      throw std::runtime_error("requirement evidence: value " +
                               j.at("value").dump().substr(0, 40) +
                               " is not a number");
    e.value = j.at("value").get<double>();
  }
  e.unit = j.value("unit", std::string());
  e.error = j.value("error", std::string());
  if (j.contains("limit"))
    e.limit = j.at("limit").get<double>();
  if (j.contains("limit_min"))
    e.limitMin = j.at("limit_min").get<double>();
  if (j.contains("limit_max"))
    e.limitMax = j.at("limit_max").get<double>();
  if (j.contains("detail"))
    e.detail = j.at("detail");
  e.checkedAt = j.value("checked_at", std::string());
  if (j.contains("reported")) {
    const json& rep = j.at("reported");
    readctx::RefuseUnknownKeys(rep, {"by", "version"},
                               "requirement evidence.reported");
    if (!rep.contains("by") || !rep.at("by").is_string() ||
        rep.at("by").get<std::string>().empty())
      throw std::runtime_error(
          "requirement evidence.reported: `by` is a non-empty string");
    Evidence::Reported r;
    r.by = rep.at("by").get<std::string>();
    if (rep.contains("version")) {
      if (!rep.at("version").is_string())
        throw std::runtime_error(
            "requirement evidence.reported: `version` is a string");
      r.version = rep.at("version").get<std::string>();
    }
    e.reported = std::move(r);
  }
  return e;
}

json ToJson(const Requirement& r) {
  json j{{"id", r.id},
         {"name", r.name},
         {"revision", r.revision},
         {"measure", r.measure},
         {"bound", BoundToJson(r.bound)}};
  if (!r.rule.empty())
    j["rule"] = r.rule;
  if (!r.source.empty())
    j["source"] = r.source;
  if (r.evidence.taken)
    j["evidence"] = EvidenceToJson(r.evidence);
  return j;
}

namespace {
constinit DetailCheck s_detailCheck = nullptr;
} // namespace

void InstallDetailCheck(DetailCheck check) { s_detailCheck = check; }

Requirement FromJson(const json& j) {
  Requirement r;
  try {
    readctx::RefuseUnknownKeys(j,
                               {"id", "name", "rule", "source", "revision",
                                "measure", "bound", "evidence"},
                               "requirement");
    if (!readctx::IsWhole(j.at("id")) || j.at("id").get<uint64_t>() == 0)
      throw std::runtime_error("its id " + j.at("id").dump() +
                               " is not a whole number above 0");
    r.id = j.at("id").get<uint64_t>();
    r.name = j.at("name").get<std::string>();
    if (j.contains("rule")) {
      if (!j.at("rule").is_string())
        throw std::runtime_error("`rule` is a string");
      r.rule = j.at("rule").get<std::string>();
    }
    r.source = j.value("source", std::string());
    r.revision = j.value("revision", 1);
    r.measure = j.at("measure");
    r.bound = BoundFromJson(j.at("bound"));
    Validate(r.measure, r.bound);
    if (j.contains("evidence"))
      r.evidence = EvidenceFromJson(j.at("evidence"));
    // Evidence whose detail this build cannot read is the record of a
    // check made by an older measure: dropped and reported, so the row
    // reads as never checked until it is measured again -- not kept to
    // throw when the row is answered. A `reported` row's evidence came
    // from the caller's script, which nothing here can measure again, so
    // its drop is not derived (it blocks a save over the file).
    if (s_detailCheck != nullptr && r.evidence.taken &&
        !r.evidence.detail.is_null()) {
      try {
        s_detailCheck(r.Kind(), r.evidence.detail);
      } catch (const std::exception& e) {
        readctx::Dropped("",
                         "requirement " + std::to_string(r.id) + " '" + r.name +
                             "': its evidence, whose detail " + e.what() +
                             (r.Kind() == "reported"
                                  ? "; report it again (report_evidence)"
                                  : "; check_requirements measures it again"),
                         r.Kind() != "reported");
        r.evidence = Evidence{};
      }
    }
  } catch (const std::exception& e) {
    throw std::runtime_error("requirement " +
                             (j.is_object() && j.contains("id")
                                  ? j.at("id").dump()
                                  : std::string("?")) +
                             ": " + e.what());
  }
  return r;
}

std::vector<Requirement> ListFromJson(const json& j) {
  std::vector<Requirement> out;
  if (j.is_null())
    return out;
  if (!j.is_array())
    throw std::runtime_error("`requirements` is a list");
  std::set<uint64_t> ids;
  for (const json& e : j) {
    out.push_back(FromJson(e));
    if (!ids.insert(out.back().id).second)
      throw std::runtime_error("two requirements share id " +
                               std::to_string(out.back().id));
  }
  return out;
}

json ListToJson(const std::vector<Requirement>& list) {
  json a = json::array();
  for (const Requirement& r : list)
    a.push_back(ToJson(r));
  return a;
}

bool Holds(const Bound& b, double value, double limit, double limitMin,
           double limitMax) {
  if (!std::isfinite(value))
    return false;
  if (b.kind == "at_most")
    return value <= limit;
  if (b.kind == "at_least")
    return value >= limit;
  if (b.kind == "within")
    return value >= limitMin && value <= limitMax;
  return false; // `pass` is a verdict, not a comparison
}

std::string StateOf(const Requirement& r, const std::string& unresolvedWhy,
                    uint64_t currentHash) {
  if (!unresolvedWhy.empty())
    return "unresolved";
  if (!r.evidence.taken || r.evidence.revision != r.revision)
    return "unchecked";
  if (r.evidence.inputHash != currentHash)
    return "stale";
  if (!r.evidence.error.empty())
    return "unresolved";
  return r.evidence.pass ? "pass" : "fail";
}

std::string Slug(const std::string& name) {
  std::string s;
  for (char c : name) {
    const unsigned char u = static_cast<unsigned char>(c);
    if (std::isalnum(u))
      s += static_cast<char>(std::tolower(u));
    else if (!s.empty() && s.back() != '-')
      s += '-';
  }
  while (!s.empty() && s.back() == '-')
    s.pop_back();
  if (s.size() > 40)
    s.resize(40);
  return s.empty() ? "requirement" : s;
}

namespace {

std::string Num(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

// One finding as a line: a string as it is, an object as its fields
// ("mate: shaft fit, status: fail, reason: ..."), names first.
std::string FindingText(const json& f) {
  if (f.is_string())
    return f.get<std::string>();
  if (!f.is_object())
    return f.dump();
  std::string out;
  const auto add = [&](const std::string& k, const json& v) {
    if (v.is_array() && v.empty())
      return;
    out += (out.empty() ? "" : ", ") + k + ": " +
           (v.is_string()         ? v.get<std::string>()
            : v.is_number_float() ? Num(v.get<double>())
                                  : v.dump());
  };
  for (const char* k : {"part", "mate", "name", "designation"})
    if (f.contains(k))
      add(k, f.at(k));
  for (const auto& [k, v] : f.items())
    if (k != "part" && k != "mate" && k != "name" && k != "designation")
      add(k, v);
  return out;
}

} // namespace

std::string BoundText(const json& row) {
  const json& b = row.at("bound");
  const std::string kind = b.value("kind", std::string());
  const std::string unit = row.value("unit", std::string());
  const auto side = [&](const char* key, const char* evaluated) {
    if (row.contains(evaluated))
      return Num(row.at(evaluated).get<double>());
    const json& v = b.at(key);
    return v.is_number() ? Num(v.get<double>()) : v.get<std::string>();
  };
  const std::string u = unit.empty() ? "" : " " + unit;
  if (kind == "at_most")
    return "<= " + side("value", "limit") + u;
  if (kind == "at_least")
    return ">= " + side("value", "limit") + u;
  if (kind == "within")
    return side("min", "limit_min") + " .. " + side("max", "limit_max") + u;
  return "passes";
}

std::string NotConvergedText(const json& row) {
  const std::string st = row.value("state", std::string());
  if (st != "pass" && st != "fail")
    return {};
  const json detail = row.value("detail", json::object());
  if (!detail.is_object() || !detail.contains("not_converged") ||
      !detail.at("not_converged").is_string())
    return {};
  return "judged on a peak that has not converged (" +
         detail.at("not_converged").get<std::string>() + ")";
}

std::vector<std::string> FindingLines(const json& row) {
  std::vector<std::string> lines;
  const std::string st = row.value("state", std::string());
  if (st == "unresolved") {
    lines.push_back(row.value("note", std::string("could not be measured")));
    return lines;
  }
  const json measure = row.value("measure", json::object());
  const std::string kind = measure.value("kind", std::string());
  if (kind == "reported" && (st == "stale" || st == "unchecked")) {
    const std::string note = row.value("note", std::string());
    if (!note.empty())
      lines.push_back(note);
    return lines;
  }
  const std::string unsettled = NotConvergedText(row);
  if (st == "pass" && !unsettled.empty())
    lines.push_back(unsettled);
  if (st != "fail")
    return lines;
  if (!unsettled.empty())
    lines.push_back(unsettled);
  const std::string unit = row.value("unit", std::string());
  if (kind == "expression" && row.contains("value")) {
    // "od - bore = 3 mm (od 18, bore 15), must be >= 4 mm": the formula,
    // what it read, and the bound, so the failure needs no second look.
    std::string inputs;
    const json detail = row.value("detail", json::object());
    const json read = detail.is_object()
                          ? detail.value("inputs", json::object())
                          : json::object();
    for (const auto& [name, v] : read.items())
      if (v.is_number())
        inputs +=
            (inputs.empty() ? "" : ", ") + name + " " + Num(v.get<double>());
    lines.push_back(measure.value("expression", std::string()) + " = " +
                    Num(row.at("value").get<double>()) +
                    (unit.empty() ? "" : " " + unit) +
                    (inputs.empty() ? "" : " (" + inputs + ")") + ", must be " +
                    BoundText(row));
    return lines;
  }
  const auto formatReportedValues = [&](const json& detail) {
    std::string vals;
    if (!detail.is_object() || !detail.contains("values") ||
        !detail.at("values").is_object())
      return vals;
    for (const auto& [name, v] : detail.at("values").items()) {
      std::string text;
      if (v.is_number())
        text = Num(v.get<double>());
      else if (v.is_string())
        text = v.get<std::string>();
      else
        text = v.dump();
      vals += (vals.empty() ? "" : ", ") + name + " " + text;
    }
    return vals;
  };
  const json detail = row.value("detail", json::object());
  const std::string reportedVals =
      kind == "reported" ? formatReportedValues(detail) : std::string();
  if (row.contains("value"))
    lines.push_back("measured " + Num(row.at("value").get<double>()) +
                    (unit.empty() ? "" : " " + unit) +
                    (reportedVals.empty() ? "" : " (" + reportedVals + ")") +
                    ", must be " + BoundText(row));
  if (!detail.is_object())
    return lines;
  for (const json& f : detail.value("findings", json::array()))
    lines.push_back(FindingText(f));
  // check_seat: per bearing.
  for (const json& b : detail.value("bearings", json::array()))
    for (const json& f : b.value("findings", json::array()))
      lines.push_back(b.value("designation", std::string("bearing")) + ": " +
                      FindingText(f));
  for (const json& b : detail.value("blocked_by", json::array()))
    lines.push_back("blocked by " + b.value("occurrence", std::string()) + "/" +
                    b.value("body", std::string()) + " (" +
                    std::to_string(b.value("lines", size_t{0})) + " lines)");
  for (const char* k : {"reason", "note"})
    if (detail.contains(k) && detail.at(k).is_string())
      lines.push_back(detail.at(k).get<std::string>());
  // fit_class: the kind it came out as.
  if (detail.contains("kind") && detail.contains("status") &&
      !row.contains("value"))
    lines.push_back("the fit is " + FindingText(detail.at("kind")) + ", " +
                    FindingText(detail.at("status")));
  if (lines.empty() && !reportedVals.empty())
    lines.push_back("the verdict failed (" + reportedVals + ")");
  if (lines.empty())
    lines.push_back("the verdict failed: " + detail.dump());
  return lines;
}

std::vector<std::string> ExpressionTexts(const Requirement& r) {
  std::vector<std::string> out;
  Bound bound = r.bound; // VisitExprs is non-const: a copy to read
  bound.VisitExprs([&](const ExprSlot& slot) {
    if (slot.Bound())
      out.push_back(slot.Expr());
  });
  if (r.measure.contains("expression") &&
      r.measure.at("expression").is_string())
    out.push_back(r.measure.at("expression").get<std::string>());
  return out;
}

std::set<std::string> IdentifiersOf(const std::string& text) {
  const auto c = ExpressionEngine::Default().Compile(text);
  return c ? (*c)->Dependencies() : std::set<std::string>{};
}

std::set<std::string> LookupTablesOf(const std::string& text) {
  // The parser's own rule for a table: a quoted name right after lookup(.
  std::set<std::string> out;
  for (size_t at = text.find("lookup"); at != std::string::npos;
       at = text.find("lookup", at + 1)) {
    size_t i = at + 6;
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i])))
      i++;
    if (i >= text.size() || text[i] != '(')
      continue;
    i++;
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i])))
      i++;
    if (i >= text.size() || (text[i] != '"' && text[i] != '\''))
      continue;
    const size_t end = text.find(text[i], i + 1);
    if (end != std::string::npos)
      out.insert(text.substr(i + 1, end - i - 1));
  }
  return out;
}

bool ReadsName(const Requirement& r, const std::string& name) {
  const bool shadowedInMeasure = r.Kind() == "motion_value" &&
                                 r.measure.contains("readings") &&
                                 r.measure.at("readings").is_object() &&
                                 r.measure.at("readings").contains(name);
  if (shadowedInMeasure) {
    Bound bound = r.bound;
    bool hit = false;
    bound.VisitExprs([&](const ExprSlot& slot) {
      if (slot.Bound() && IdentifiersOf(slot.Expr()).contains(name))
        hit = true;
    });
    return hit;
  }
  for (const std::string& t : ExpressionTexts(r))
    if (IdentifiersOf(t).contains(name))
      return true;
  if (r.Kind() == "reported" && r.measure.contains("inputs") &&
      r.measure.at("inputs").is_object() &&
      r.measure.at("inputs").contains("variables") &&
      r.measure.at("inputs").at("variables").is_array()) {
    for (const json& v : r.measure.at("inputs").at("variables"))
      if (v.is_string() && v.get<std::string>() == name)
        return true;
  }
  return false;
}

bool ReadsTable(const Requirement& r, const std::string& table) {
  for (const std::string& t : ExpressionTexts(r))
    if (LookupTablesOf(t).contains(table))
      return true;
  return false;
}

bool RenameIn(Requirement& r, const std::string& from, const std::string& to) {
  const auto& engine = ExpressionEngine::Default();
  bool changed = false;
  const auto rename = [&](std::string& text) {
    if (text.empty())
      return;
    std::string next = engine.RenameIdentifier(text, from, to);
    if (next != text) {
      text = std::move(next);
      changed = true;
    }
  };
  r.bound.VisitExprs([&](const ExprSlot& slot) { rename(slot.Expr()); });
  const bool shadowedInMeasure = r.Kind() == "motion_value" &&
                                 r.measure.contains("readings") &&
                                 r.measure.at("readings").is_object() &&
                                 r.measure.at("readings").contains(from);
  if (!shadowedInMeasure && r.measure.contains("expression") &&
      r.measure.at("expression").is_string()) {
    std::string text = r.measure.at("expression").get<std::string>();
    rename(text);
    r.measure["expression"] = text;
  }
  if (r.Kind() == "reported" && r.measure.contains("inputs") &&
      r.measure.at("inputs").is_object() &&
      r.measure.at("inputs").contains("variables") &&
      r.measure.at("inputs").at("variables").is_array()) {
    for (json& v : r.measure["inputs"]["variables"])
      if (v.is_string() && v.get<std::string>() == from) {
        v = to;
        changed = true;
      }
  }
  return changed;
}

std::string ScopeRefusal(const std::string& text, const SymbolTable& scope,
                         const std::string& what,
                         const std::string& scopeName) {
  const auto compiled = ExpressionEngine::Default().Compile(text);
  if (!compiled)
    return what + " '" + text + "' does not read: " + compiled.error().message +
           " (at " + std::to_string(compiled.error().offset) + ")";
  std::vector<std::string> unknown;
  for (const std::string& name : (*compiled)->Dependencies())
    if (!scope.contains(name))
      unknown.push_back(name);
  if (!unknown.empty()) {
    std::vector<std::string> have;
    for (const auto& [name, v] : scope)
      if (!lookuptable::IsCellSymbol(name))
        have.push_back(name);
    std::sort(have.begin(), have.end());
    return what + " '" + text + "' reads " +
           (unknown.size() == 1 ? "'" + unknown[0] + "', which is"
                                : "'" + Join(unknown) + "', which are") +
           " not a variable of " + scopeName + " (its variables: " +
           (have.empty() ? std::string("none") : Join(have)) + ")";
  }
  std::set<std::string> tables;
  for (const auto& [name, v] : scope) {
    std::string t, k, c;
    if (lookuptable::SplitCellSymbol(name, t, k, c))
      tables.insert(t);
  }
  for (const std::string& t : LookupTablesOf(text))
    if (!tables.contains(t))
      return what + " '" + text + "' looks up table '" + t + "', which " +
             scopeName + " does not have (its tables: " +
             (tables.empty() ? std::string("none")
                             : Join(std::vector<std::string>(tables.begin(),
                                                             tables.end()))) +
             ")";
  return {};
}

ExpressionReading EvaluateIn(const std::string& text,
                             const SymbolTable& scope) {
  ExpressionReading out;
  for (const std::string& name : IdentifiersOf(text)) {
    const auto it = scope.find(name);
    if (it != scope.end())
      out.inputs[name] = it->second;
  }
  const auto v = ExpressionEngine::Default().EvaluateText(text, scope);
  if (v)
    out.value = *v;
  else
    out.error = v.error().message;
  return out;
}

} // namespace req
