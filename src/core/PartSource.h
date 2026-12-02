// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <nlohmann/json_fwd.hpp>

#include <optional>
#include <string>
#include <string_view>

// Where a part comes from (docs/assemblies/README.md#part-sources): BOUGHT
// from a vendor under a part number, or MADE by one process. Unset is
// "unsourced" and stays so until somebody says otherwise -- never defaulted
// from a print process, sheet rules or an import, because the substitute is
// always plausible and a part nobody can buy or make would then pass.
//
// Held by the part document (Document::PartSource), saved as its `source`.
// What MAKES a made part (a CAM job, a flat pattern, a cut list, a print
// profile, a drawing) is found in the project when it is checked
// (ui::CheckSources), not stored here: a stored reference dangles the day
// the job is deleted.
namespace partsource {

// The processes a made part can name. A fixed list, so the check knows what
// each one's output is.
enum class Process {
  Tube,     // cut and welded or bent: a tube frame's members
  Sheet,    // laser-cut and bent: a flat pattern
  Machined, // milled: a CAM job or a drawing
  Turned,   // on a lathe: a CAM job or a drawing
  Printed,  // a print process (profile)
  Layup,    // composite: a drawing
  Cast,     // a drawing
  Weldment, // a drawing
};

inline constexpr const char* kProcessNames[] = {"tube",   "sheet",   "machined",
                                                "turned", "printed", "layup",
                                                "cast",   "weldment"};

[[nodiscard]] const char* ProcessName(Process p);
// False for a word that is not one of kProcessNames: the caller refuses it,
// naming ProcessList().
[[nodiscard]] bool ProcessFromString(std::string_view s, Process& out);
std::string ProcessList(); // "tube, sheet, ..."

enum class Kind { Unsourced, Bought, Made };
[[nodiscard]] const char* KindName(Kind k); // "unsourced" | "bought" | "made"
[[nodiscard]] bool KindFromString(std::string_view s, Kind& out);

struct Source {
  Kind kind = Kind::Unsourced;
  // Bought: who sells it and what they call it, both required; where it is
  // listed; what their catalogue says one weighs, grams.
  std::string vendor;
  std::string partNumber;
  std::string url;
  std::optional<double> catalogueMassG;
  // Made: how.
  Process process = Process::Machined;

  bool operator==(const Source&) const = default;
  [[nodiscard]] bool IsSet() const { return kind != Kind::Unsourced; }
};

// What is wrong with `s` as declared, or "" when it stands: a bought part
// without a vendor or a part number, a catalogue mass that is not over 0.
[[nodiscard]] std::string Refusal(const Source& s);

// {kind: bought, vendor, part_number, url?, catalogue_mass_g?} or {kind:
// made, process}; null when unsourced.
nlohmann::json ToJson(const Source& s);
// The inverse. Throws naming the key on an unknown kind or process, a key
// that is not the kind's, or anything Refusal refuses.
Source FromJson(const nlohmann::json& j);

// How close a bought part's modelled mass must come to its catalogue mass
// to pass, as a fraction of the catalogue's. A model that weighs what the
// catalogue says to within two percent is the part; an envelope that does
// not is fixed with a mass override (set_mass_override), which makes it
// exact.
inline constexpr double kCatalogueMassTolerance = 0.02;

} // namespace partsource
