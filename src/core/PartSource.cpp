// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/PartSource.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <set>
#include <stdexcept>

namespace partsource {

const char* ProcessName(Process p) {
  return kProcessNames[static_cast<size_t>(p)];
}

bool ProcessFromString(std::string_view s, Process& out) {
  for (size_t i = 0; i < std::size(kProcessNames); i++)
    if (s == kProcessNames[i]) {
      out = static_cast<Process>(i);
      return true;
    }
  return false;
}

std::string ProcessList() {
  std::string out;
  for (const char* n : kProcessNames)
    out += (out.empty() ? "" : ", ") + std::string(n);
  return out;
}

const char* KindName(Kind k) {
  switch (k) {
  case Kind::Bought:
    return "bought";
  case Kind::Made:
    return "made";
  case Kind::Unsourced:
    break;
  }
  return "unsourced";
}

bool KindFromString(std::string_view s, Kind& out) {
  for (Kind k : {Kind::Unsourced, Kind::Bought, Kind::Made})
    if (s == KindName(k)) {
      out = k;
      return true;
    }
  return false;
}

std::string Refusal(const Source& s) {
  if (s.kind != Kind::Bought)
    return {};
  if (s.vendor.empty() || s.partNumber.empty())
    return "a bought part names its `vendor` and its `part_number`, both: "
           "what a purchase order is written from (a standard part is "
           "bought with its designation without being told)";
  if (s.catalogueMassG &&
      !(std::isfinite(*s.catalogueMassG) && *s.catalogueMassG > 0.0))
    return "`catalogue_mass_g` is what one weighs, grams, over 0";
  return {};
}

nlohmann::json ToJson(const Source& s) {
  switch (s.kind) {
  case Kind::Bought: {
    nlohmann::json j = {{"kind", "bought"},
                        {"vendor", s.vendor},
                        {"part_number", s.partNumber}};
    if (!s.url.empty())
      j["url"] = s.url;
    if (s.catalogueMassG)
      j["catalogue_mass_g"] = *s.catalogueMassG;
    return j;
  }
  case Kind::Made:
    return {{"kind", "made"}, {"process", ProcessName(s.process)}};
  case Kind::Unsourced:
    break;
  }
  return nullptr;
}

Source FromJson(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("kind") || !j.at("kind").is_string())
    throw std::runtime_error("source is {kind: bought|made, ...}, not " +
                             j.dump());
  Source s;
  const std::string kind = j.at("kind").get<std::string>();
  // Written only when set: an "unsourced" in a file is not something this
  // build writes, so it is not something it reads.
  if (!KindFromString(kind, s.kind) || s.kind == Kind::Unsourced)
    throw std::runtime_error("source.kind '" + kind +
                             "' is not one of: bought, made");
  const std::set<std::string> allowed =
      s.kind == Kind::Bought
          ? std::set<std::string>{"kind", "vendor", "part_number", "url",
                                  "catalogue_mass_g"}
          : std::set<std::string>{"kind", "process"};
  for (const auto& [key, value] : j.items())
    if (!allowed.contains(key))
      throw std::runtime_error("source: '" + key + "' is not a key of a " +
                               kind + " part's source");
  const auto text = [&](const char* key, std::string& out) {
    if (!j.contains(key))
      return;
    if (!j.at(key).is_string())
      throw std::runtime_error(std::string("source.") + key +
                               " must be a string");
    out = j.at(key).get<std::string>();
  };
  if (s.kind == Kind::Bought) {
    text("vendor", s.vendor);
    text("part_number", s.partNumber);
    text("url", s.url);
    if (j.contains("catalogue_mass_g")) {
      if (!j.at("catalogue_mass_g").is_number())
        throw std::runtime_error("source.catalogue_mass_g must be a number");
      s.catalogueMassG = j.at("catalogue_mass_g").get<double>();
    }
  } else {
    std::string process;
    text("process", process);
    if (!ProcessFromString(process, s.process))
      throw std::runtime_error("source.process '" + process +
                               "' is not one of: " + ProcessList());
  }
  if (const std::string why = Refusal(s); !why.empty())
    throw std::runtime_error("source: " + why);
  return s;
}

} // namespace partsource
