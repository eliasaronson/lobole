// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/HoseClampActions.h"

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/RouteSolve.h"
#include "core/features/HoseClampFeature.h"
#include "core/parts/HoseClampTable.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // kStandardPartsFolder
#include "ui/DocumentSlots.h"

#include <glm/gtc/quaternion.hpp>

#include <cmath>
#include <cstdio>

namespace ui {

namespace {

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%g", v);
  return buf;
}

// The part a clamp of `row` closed on `d` is: its designation, and the
// diameter when it is not the only one.
std::string PartName(const parts::HoseClampRow& row, double d) {
  return parts::HoseClampDesignation(row) + " on " + Mm(d);
}

uint64_t Place(AppState& state, const parts::HoseClampRow& row, double d,
               const glm::dvec3& position, const glm::dquat& orientation,
               const std::string& name, std::string* error) {
  const std::string partName = PartName(row, d);
  uint64_t partId = PartIdByName(state, partName);
  if (partId == 0) {
    const int assemblyTab = state.activePart;
    AddPart(state, partName);
    PartSlot& slot = state.parts[static_cast<size_t>(state.activePart)];
    slot.folder = kStandardPartsFolder;
    CreateFolder(state, kStandardPartsFolder);
    partId = slot.id;
    state.document->AddFeature(
        std::make_unique<HoseClampFeature>(partName, row.size, d));
    if (assemblyTab >= 0 && assemblyTab < static_cast<int>(state.parts.size()))
      SetActivePart(state, static_cast<size_t>(assemblyTab));
  }
  if (state.assembly == nullptr) {
    if (error)
      *error = "could not return to the assembly after creating " + partName;
    return 0;
  }
  SnapshotAssembly(state);
  Occurrence occ;
  occ.partId = partId;
  occ.name = name.empty() ? parts::HoseClampDesignation(row) : name;
  occ.position = position;
  occ.orientation = orientation;
  return state.assembly->AddOccurrence(occ);
}

// The rotation taking +Z to `z`.
glm::dquat Aim(const glm::dvec3& z) {
  return glm::dquat(glm::dvec3(0.0, 0.0, 1.0), glm::normalize(z));
}

// A hose route's end stops, where its parts stand: each with the run's
// axis there and how far in from the port a clamp may sit.
struct End {
  uint64_t node = 0;
  std::string label;
  glm::dvec3 at{0.0}, z{0.0, 0.0, 1.0};
  double reachMm = 0.0; // the straight past the port: the stub
};

struct Ends {
  std::vector<End> ends;
  double odMm = 0.0;
  std::string why;
};

Ends EndsOf(AppState& state, const AssemblyDocument& asmDoc, const Route& r) {
  Ends out;
  std::string why;
  const auto section = route::ResolveSection(r, state.projectRouteTypes, &why);
  if (!section) {
    out.why = why;
    return out;
  }
  out.odMm = section->odMm;
  const route::Resolution res = route::Resolve(
      asmDoc, r, *section, PartResolverFor(state), AssemblyResolverFor(state));
  if (!res.error.empty()) {
    out.why = res.error;
    return out;
  }
  const auto tree = route::MakeTree(r, &why);
  if (!tree) {
    out.why = why;
    return out;
  }
  for (size_t i = 0; i < res.nodes.size(); i++) {
    const route::ResolvedNode& n = res.nodes[i];
    if (!n.stop || tree->Degree(i) != 1)
      continue;
    // A port's run leaves along +Z; its stub, unset, is 1.5 diameters
    // (docs/assemblies/routing.md#route-points).
    out.ends.push_back({n.id, n.label, n.at, glm::normalize(n.z),
                        n.stubMm.value_or(1.5 * section->odMm)});
  }
  return out;
}

// A placed clamp: its part's feature and where it stands.
struct Placed {
  std::string name;
  const HoseClampFeature* clamp = nullptr;
  glm::dvec3 centre{0.0}, axis{0.0};
};

std::vector<Placed> PlacedClamps(AppState& state) {
  std::vector<Placed> out;
  for (const assembly::FlatInstance& f : FlattenActiveAssembly(state)) {
    if (!f.visible)
      continue;
    if (const HoseClampFeature* c = SoleHoseClampOf(f.part))
      out.push_back({f.path, c, glm::dvec3(f.world[3]),
                     glm::normalize(glm::dvec3(f.world[2]))});
  }
  return out;
}

// The clamps on an end: on its axis (to a hundredth of the hose's
// diameter), square to it, within the straight past the port.
std::vector<const Placed*> On(const std::vector<Placed>& clamps, const End& e,
                              double odMm) {
  std::vector<const Placed*> out;
  for (const Placed& p : clamps) {
    if (std::abs(glm::dot(p.axis, e.z)) < 1.0 - 1e-6)
      continue;
    const glm::dvec3 d = p.centre - e.at;
    const double t = glm::dot(d, e.z);
    const double off = glm::length(d - t * e.z);
    if (off <= 0.01 * odMm && t >= -1e-6 && t <= e.reachMm + 1e-6)
      out.push_back(&p);
  }
  return out;
}

} // namespace

uint64_t AddHoseClamp(AppState& state, const std::string& size, double clampDMm,
                      const glm::dvec3& position, const glm::dquat& orientation,
                      const std::string& name, std::string* error) {
  const auto fail = [&](const std::string& why) -> uint64_t {
    if (error)
      *error = why;
    return 0;
  };
  if (state.assembly == nullptr)
    return fail("a hose clamp is a bought part placed in an ASSEMBLY: switch "
                "to an assembly tab (set_active_part)");
  std::string why;
  const parts::HoseClampRow* row = parts::FindHoseClamp(size, &why);
  if (row == nullptr)
    return fail(why);
  if (!(clampDMm >= row->dMin - 1e-9 && clampDMm <= row->dMax + 1e-9))
    return fail("a DIN 3017 A " + row->size + " clamps " + Mm(row->dMin) +
                " to " + Mm(row->dMax) + " mm, not " + Mm(clampDMm) +
                " (clamp_d_mm: the diameter it is closed on)");
  return Place(state, *row, clampDMm, position, orientation, name, error);
}

HoseClampFit FitHoseClamp(AppState& state, uint64_t routeId, uint64_t node,
                          std::optional<double> bandMm, bool dryRun,
                          const std::string& name) {
  HoseClampFit fit;
  const auto fail = [&](const std::string& why) {
    fit.ok = false;
    fit.why = why;
    return fit;
  };
  if (state.assembly == nullptr)
    return fail("a hose clamp goes in an ASSEMBLY: switch to the assembly "
                "the hose is routed in");
  const Route* r = state.assembly->FindRouteById(routeId);
  if (r == nullptr)
    return fail("no route " + std::to_string(routeId) + " here (list_routes)");
  if (r->kind != RouteKind::Hose)
    return fail("route '" + r->name + "' is a " + route::KindName(r->kind) +
                ": a worm-drive clamp holds a hose on its barb");
  const Ends ends = EndsOf(state, *state.assembly, *r);
  if (!ends.why.empty())
    return fail("route '" + r->name + "' does not resolve: " + ends.why);
  const End* end = nullptr;
  std::string names;
  for (const End& e : ends.ends) {
    names += (names.empty() ? "" : ", ") + e.label;
    if (e.node == node)
      end = &e;
  }
  if (end == nullptr)
    return fail("node " + std::to_string(node) + " of '" + r->name +
                "' is not an end stop of the hose: a clamp holds an end "
                "(its ends are " +
                names + ")");
  std::string why;
  const parts::HoseClampRow* row = parts::HoseClampFor(ends.odMm, bandMm, &why);
  if (row == nullptr)
    return fail("route '" + r->name + "': " + why);
  const std::vector<Placed> placed = PlacedClamps(state);
  if (const auto on = On(placed, *end, ends.odMm); !on.empty())
    return fail("the end " + end->label + " of '" + r->name +
                "' is already clamped by '" + on.front()->name +
                "': one clamp to an end");
  // Centred one band width in from the port: the band clear of the end of
  // the hose by half its width.
  if (row->b1 > end->reachMm + 1e-9)
    return fail("the straight past " + end->label + " is " + Mm(end->reachMm) +
                " mm, under the " + Mm(row->b1) + " mm a " +
                parts::HoseClampDesignation(*row) +
                " needs (the Frame's route stub_mm)");
  fit.size = row->size;
  fit.designation = parts::HoseClampDesignation(*row);
  fit.odMm = ends.odMm;
  fit.node = node;
  fit.axis = end->z;
  fit.position = end->at + end->z * row->b1;
  fit.orientation = Aim(end->z);
  fit.ok = true;
  if (dryRun)
    return fit;
  std::string err;
  fit.occurrence =
      Place(state, *row, ends.odMm, fit.position, fit.orientation, name, &err);
  if (fit.occurrence == 0)
    return fail(err);
  return fit;
}

std::vector<route::Check> HoseClampChecks(AppState& state,
                                          const AssemblyDocument& asmDoc,
                                          const Route& r) {
  std::vector<route::Check> out;
  if (r.kind != RouteKind::Hose)
    return out;
  const Ends ends = EndsOf(state, asmDoc, r);
  if (!ends.why.empty())
    return out;
  const std::vector<Placed> placed = PlacedClamps(state);
  for (const End& e : ends.ends) {
    route::Check c;
    c.name = "clamp";
    c.node = e.node;
    c.where = e.at;
    c.value = ends.odMm;
    const auto on = On(placed, e, ends.odMm);
    if (on.empty()) {
      c.status = "unchecked";
      c.note = "no clamp on the end " + e.label + " (fit_hose_clamp)";
      out.push_back(std::move(c));
      continue;
    }
    for (const Placed* p : on) {
      route::Check row = c;
      std::string why;
      const parts::HoseClampRow* t = parts::FindHoseClamp(p->clamp->size, &why);
      const double d = p->clamp->clampDMm;
      if (t == nullptr) {
        row.status = "fail";
        row.note = "the clamp '" + p->name + "' on " + e.label + ": " + why;
      } else if (ends.odMm < t->dMin - 1e-9 || ends.odMm > t->dMax + 1e-9) {
        row.status = "fail";
        row.limit = ends.odMm < t->dMin ? t->dMin : t->dMax;
        row.note = "the clamp '" + p->name + "' on " + e.label + " (" +
                   parts::HoseClampDesignation(*t) + ") clamps " + Mm(t->dMin) +
                   " to " + Mm(t->dMax) + " mm; the hose is " + Mm(ends.odMm) +
                   " mm: re-fit it (fit_hose_clamp)";
      } else if (std::abs(d - ends.odMm) > 1e-6) {
        row.status = "fail";
        row.limit = d;
        row.note = "the clamp '" + p->name + "' on " + e.label +
                   " is closed on " + Mm(d) + " mm; the hose is " +
                   Mm(ends.odMm) + " mm: re-fit it (fit_hose_clamp)";
      } else {
        row.status = "pass";
        row.limit = d;
        row.note = "the clamp '" + p->name + "' (" +
                   parts::HoseClampDesignation(*t) + ") holds the hose's " +
                   Mm(ends.odMm) + " mm at " + e.label;
      }
      out.push_back(std::move(row));
    }
  }
  return out;
}

} // namespace ui
