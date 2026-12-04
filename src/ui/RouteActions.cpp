// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RouteActions.h"

#include "common/Logger.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/RouteSolve.h"
#include "core/features/CurveFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ui {

namespace {

uint64_t ActiveSlotId(const AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[static_cast<size_t>(state.activePart)].id
             : 0;
}

// A tab name no other tab answers to, from `base`.
std::string FreeTabName(const AppState& state, const std::string& base) {
  if (PartIdByName(state, base) == 0)
    return base;
  for (int i = 2;; i++) {
    const std::string name = base + " " + std::to_string(i);
    if (PartIdByName(state, name) == 0)
      return name;
  }
}

// A part slot for route `routeId` of assembly `asmSlotId`, filed in the
// Routes folder and NOT activated: making a route's part is a side effect of
// routing, and a tab switch nobody asked for reads as a bug.
uint64_t MakeRoutePart(AppState& state, const std::string& name,
                       uint64_t asmSlotId, uint64_t routeId) {
  EnsureParts(state);
  PartSlot slot;
  slot.id = state.nextPartId++;
  slot.name = FreeTabName(state, name);
  slot.kind = DocKind::Part;
  slot.folder = kRoutesFolder;
  slot.doc = std::make_unique<Document>();
  slot.doc->SetProjectSymbols(&state.projectSymbols);
  slot.doc->SetProjectParameters(&state.projectParameters);
  slot.doc->SetRouteOwner({asmSlotId, routeId});
  slot.commands = std::make_unique<CommandStack>();
  const uint64_t id = slot.id;
  state.parts.push_back(std::move(slot));
  CreateFolder(state, kRoutesFolder);
  state.projectMetaDirty = true;
  return id;
}

// "#rrggbb" (sRGB) as the linear colour an appearance holds.
std::optional<glm::vec3> LinearColour(const std::string& hex) {
  unsigned r = 0, g = 0, b = 0;
  if (hex.size() != 7 || hex[0] != '#' ||
      std::sscanf(hex.c_str() + 1, "%2x%2x%2x", &r, &g, &b) != 3)
    return std::nullopt;
  const auto lin = [](unsigned c) {
    return static_cast<float>(std::pow(c / 255.0, 2.2));
  };
  return glm::vec3(lin(r), lin(g), lin(b));
}

// Writes the solved run into its part: one Curve3D (the bent path through
// the corners of a rigid line, the hermite centreline of a hose or cable, in
// the assembly's frame, which is the part's: its occurrence
// stands fixed at the origin) and one Pipe of the section. Nothing is
// written when the part already holds exactly that -- a project opened and
// solved again reads clean. Returns whether it wrote.
bool WriteRoutePart(Document& part, const Route& r, const route::Solved& s) {
  const std::string pathName = r.name + " path";
  const bool flexible = r.kind != RouteKind::Rigid;
  MassOverride mass;
  if (s.section.kgPerM)
    mass.massG = *s.section.kgPerM * s.lengthMm; // kg/m * mm = g
  Appearance look;
  if (const auto c = LinearColour(s.section.colour))
    look.color = *c;
  if (part.FeatureCount() == 2) {
    const auto* cv = dynamic_cast<const CurveFeature*>(part.GetFeature(0));
    const auto* pipe = dynamic_cast<const PipeFeature*>(part.GetFeature(1));
    const bool samePath =
        cv != nullptr && (flexible ? cv->kind == Curve3DKind::Hermite &&
                                         cv->points == s.hermitePoints &&
                                         cv->tangents == s.hermiteTangents
                                   : cv->kind == Curve3DKind::BentPath &&
                                         cv->points == s.corners &&
                                         cv->radius.value == s.formerRadiusMm);
    if (samePath && pipe != nullptr && cv->GetName() == pathName &&
        pipe->GetName() == r.name && pipe->pathId == cv->GetId() &&
        pipe->outerDiameter.value == s.section.odMm &&
        pipe->wallThickness.value == s.section.wallMm &&
        pipe->GetMaterial() == s.section.material &&
        pipe->GetMassOverride() == mass &&
        pipe->GetAppearance().color == look.color)
      return false;
  }
  Document::BulkEdit bulk(part);
  while (part.FeatureCount() > 0)
    (void)part.RemoveFeature(part.FeatureCount() - 1);
  auto cv = std::make_unique<CurveFeature>(
      pathName, flexible ? Curve3DKind::Hermite : Curve3DKind::BentPath);
  if (flexible) {
    cv->points = s.hermitePoints;
    cv->tangents = s.hermiteTangents;
  } else {
    cv->points = s.corners;
    cv->radius = s.formerRadiusMm;
  }
  part.AddFeature(std::move(cv));
  const uint64_t pathId = part.GetFeature(0)->GetId();
  auto pipe = std::make_unique<PipeFeature>(r.name, pathId, s.section.odMm,
                                            s.section.wallMm);
  if (!s.section.material.empty())
    pipe->SetMaterial(s.section.material);
  if (mass.Any())
    pipe->SetMassOverride(mass);
  if (look.color)
    pipe->SetAppearance(look);
  part.AddFeature(std::move(pipe));
  return true;
}

} // namespace

void SweepRouteOrphans(AppState& state, const AssemblyDocument& asmDoc,
                       uint64_t asmSlotId) {
  for (size_t i = state.parts.size(); i-- > 0;) {
    if (static_cast<int>(i) == state.activePart)
      continue;
    const Document* d = SlotDoc(state, i);
    if (d == nullptr || d->RouteOwnerOf().assembly != asmSlotId ||
        asmDoc.FindRouteById(d->RouteOwnerOf().route) != nullptr)
      continue;
    std::string why;
    if (!DeletePart(state, i, &why))
      LOG_INFO("route part '{}' kept: {}", state.parts[i].name, why);
  }
}

void RestoreRouteParts(AppState& state, AssemblyDocument& asmDoc,
                       uint64_t asmSlotId) {
  for (Route& r : asmDoc.GetRoutes()) {
    // the live part: whether the route's own document is there at all
    const Document* part = PartDocById(state, r.partId);
    if (part != nullptr && part->RouteOwnerOf().route == r.id &&
        part->RouteOwnerOf().assembly == asmSlotId)
      continue;
    r.partId = MakeRoutePart(state, r.name, asmSlotId, r.id);
    r.solvedKey = 0; // written again by the solve that follows
    if (Occurrence* occ = asmDoc.FindById(r.occurrenceId)) {
      occ->partId = r.partId;
    } else {
      Occurrence o;
      o.name = r.name;
      o.partId = r.partId;
      o.fixed = true;
      r.occurrenceId = asmDoc.AddOccurrence(o);
    }
  }
  SweepRouteOrphans(state, asmDoc, asmSlotId);
}

RouteSyncReport SyncRoutes(AppState& state, AssemblyDocument& asmDoc,
                           uint64_t asmSlotId) {
  RouteSyncReport report;
  if (asmDoc.GetRoutes().empty())
    return report;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  for (Route& r : asmDoc.GetRoutes()) {
    std::string why;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section) {
      r.error = why;
      report.errored++;
      continue;
    }
    const route::Resolution res =
        route::Resolve(asmDoc, r, *section, parts, assemblies);
    if (!res.error.empty()) {
      r.error = res.error;
      report.errored++;
      continue;
    }
    // The route writes the document itself, which no configuration copies:
    // the live part
    Document* part = PartDocById(state, r.partId);
    if (part == nullptr || part->RouteOwnerOf().route != r.id ||
        part->RouteOwnerOf().assembly != asmSlotId) {
      r.error = "its part (slot " + std::to_string(r.partId) +
                ") is gone: remove the route and add it again";
      report.errored++;
      continue;
    }
    if (r.solved && res.key == r.solvedKey &&
        part->SaveStamp() == r.writtenStamp) {
      r.error.clear(); // nothing it reads moved: no solve, no write
      continue;
    }
    const auto solved = route::Build(r, *section, res, &why);
    if (!solved) {
      r.error = why;
      report.errored++;
      continue;
    }
    r.error.clear();
    r.solved = solved;
    r.solvedKey = res.key;
    if (WriteRoutePart(*part, r, *solved))
      report.written++;
    r.writtenStamp = part->SaveStamp();
  }
  if (report.written > 0)
    asmDoc.BumpVersion(); // what it places changed shape: resync
  return report;
}

std::string RouteBuildRefusal(AppState& state, const Route& r) {
  if (!state.assembly)
    return "the active document is not an assembly: a route runs between "
           "parts of one (set_active_part)";
  if (std::string why = route::ShapeRefusal(r); !why.empty())
    return why;
  std::string why;
  const auto section = route::ResolveSection(r, state.projectRouteTypes, &why);
  if (!section)
    return why;
  for (const RouteNode& n : r.nodes) {
    const Occurrence* o = state.assembly->FindById(n.at.occurrenceId);
    if (o == nullptr)
      return "node " + std::to_string(n.id) + ": no occurrence " +
             std::to_string(n.at.occurrenceId) + " (list_occurrences)";
    if (IsRoutePart(state, o->partId))
      return "node " + std::to_string(n.id) + " is on '" + o->name +
             "', which is a route's own part: a run is placed by the parts "
             "it passes, not by another run";
  }
  const route::Resolution res =
      route::Resolve(*state.assembly, r, *section, PartResolverFor(state),
                     AssemblyResolverFor(state));
  if (!res.error.empty())
    return res.error;
  if (!route::Build(r, *section, res, &why))
    return why;
  return {};
}

uint64_t AddRoute(AppState& state, Route r, std::string* error) {
  if (std::string why = RouteBuildRefusal(state, r); !why.empty()) {
    if (error)
      *error = why;
    return 0;
  }
  const uint64_t asmSlotId = ActiveSlotId(state);
  SnapshotAssembly(state);
  const bool unnamed = r.name.empty();
  const uint64_t id = state.assembly->AddRoute(std::move(r));
  Route* added = state.assembly->FindRouteById(id);
  if (unnamed)
    added->name = "Route " + std::to_string(id);
  added->partId = MakeRoutePart(state, added->name, asmSlotId, id);
  Occurrence o;
  o.name = added->name;
  o.partId = added->partId;
  o.fixed = true;
  const uint64_t occ = state.assembly->AddOccurrence(o);
  state.assembly->FindRouteById(id)->occurrenceId = occ;
  (void)SyncRoutes(state, *state.assembly, asmSlotId);
  return id;
}

bool SetRoute(AppState& state, uint64_t id, Route r, std::string* error) {
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr) {
    if (error)
      *error = "no route " + std::to_string(id) + " here (list_routes)";
    return false;
  }
  r.id = id;
  r.partId = old->partId;
  r.occurrenceId = old->occurrenceId;
  if (std::string why = RouteBuildRefusal(state, r); !why.empty()) {
    if (error)
      *error = why;
    return false;
  }
  SnapshotAssembly(state);
  *state.assembly->FindRouteById(id) = std::move(r); // transient cleared
  state.assembly->BumpVersion();
  (void)SyncRoutes(state, *state.assembly, ActiveSlotId(state));
  return true;
}

uint64_t InsertRouteNode(AppState& state, uint64_t id, RouteNode node,
                         std::optional<uint64_t> after, std::string* error) {
  const auto fail = [&](const std::string& why) {
    if (error)
      *error = why;
    return uint64_t{0};
  };
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr)
    return fail("no route " + std::to_string(id) + " here (list_routes)");
  Route r = *old;
  uint64_t next = 1;
  for (const RouteNode& n : r.nodes)
    next = std::max(next, n.id + 1);
  node.id = next;
  size_t at = 0; // insert before this index
  if (after) {
    const auto it =
        std::find_if(r.nodes.begin(), r.nodes.end(),
                     [&](const RouteNode& n) { return n.id == *after; });
    if (it == r.nodes.end())
      return fail("route '" + r.name + "' has no node " +
                  std::to_string(*after));
    if (it + 1 == r.nodes.end())
      return fail("node " + std::to_string(*after) +
                  " is the route's last: a node goes between its ends "
                  "(set_route `nodes` to extend it)");
    at = static_cast<size_t>(it - r.nodes.begin()) + 1;
  } else {
    if (!old->solved)
      return fail("route '" + r.name +
                  "' has no solved run to place the node along" +
                  (old->error.empty() ? std::string() : ": " + old->error) +
                  "; name the node it follows (`after`)");
    std::string why;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section)
      return fail(why);
    Route probe = r;
    probe.nodes = {node};
    const route::Resolution res =
        route::Resolve(*state.assembly, probe, *section, PartResolverFor(state),
                       AssemblyResolverFor(state));
    if (!res.error.empty())
      return fail(res.error);
    const double s = route::NearestArcLength(*old->solved, res.nodes[0].at);
    at = 1;
    const auto& ns = old->solved->nodeS;
    for (size_t i = 1; i + 1 < ns.size() && i + 1 < r.nodes.size(); i++)
      if (ns[i] <= s)
        at = i + 1;
  }
  r.nodes.insert(r.nodes.begin() + static_cast<std::ptrdiff_t>(at), node);
  if (!SetRoute(state, id, std::move(r), error))
    return 0;
  return next;
}

bool RemoveRoute(AppState& state, uint64_t id, std::string* error) {
  const Route* r = state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (r == nullptr) {
    if (error)
      *error = "no route " + std::to_string(id) + " here (list_routes)";
    return false;
  }
  SnapshotAssembly(state);
  (void)state.assembly->RemoveOccurrence(r->occurrenceId);
  (void)state.assembly->RemoveRoute(id);
  SweepRouteOrphans(state, *state.assembly, ActiveSlotId(state));
  return true;
}

std::string RouteOwnerLabel(const AppState& state, const Document& part) {
  const Document::RouteOwner& o = part.RouteOwnerOf();
  if (!o.IsSet())
    return {};
  std::string label = "route " + std::to_string(o.route);
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].id != o.assembly)
      continue;
    const AssemblyDocument* a = static_cast<int>(i) == state.activePart
                                    ? state.assembly.get()
                                    : state.parts[i].assembly.get();
    if (a != nullptr)
      if (const Route* r = a->FindRouteById(o.route))
        label = "route '" + r->name + "' (id " + std::to_string(o.route) + ")";
    return label + " in assembly '" + state.parts[i].name + "'";
  }
  return label;
}

bool IsRoutePart(AppState& state, uint64_t partId) {
  const Document* d = PartDocById(state, partId);
  return d != nullptr && d->RouteOwnerOf().IsSet();
}

std::vector<BrokenRoute> RoutesBrokenBy(AppState& state, const Document& part) {
  std::vector<BrokenRoute> out;
  uint64_t partSlot = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (SlotDoc(state, i) == &part)
      partSlot = state.parts[i].id;
  if (partSlot == 0)
    return out;
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  for (size_t i = 0; i < state.parts.size(); i++) {
    const AssemblyDocument* a = SlotAssembly(state, i);
    if (a == nullptr)
      continue;
    for (const Route& r : a->GetRoutes())
      for (const RouteNode& n : r.nodes) {
        if (n.kind != RouteNodeKind::Stop)
          continue;
        // The part the stop's frame is on.
        const Occurrence* o = a->FindById(n.at.occurrenceId);
        for (const uint64_t inner : n.at.innerPath) {
          const AssemblyDocument* sub =
              o != nullptr && o->refKind == OccurrenceRef::Assembly
                  ? assemblies(o->partId)
                  : nullptr;
          o = sub != nullptr ? sub->FindById(inner) : nullptr;
        }
        if (o == nullptr || o->refKind != OccurrenceRef::Part ||
            o->partId != partSlot)
          continue;
        const Feature* f = part.FindFeatureById(n.at.anchor.frameId);
        std::string why;
        if (f == nullptr)
          why = "its frame " + std::to_string(n.at.anchor.frameId) +
                " is gone from '" + o->name + "'";
        else if (dynamic_cast<const FrameFeature*>(f) == nullptr)
          why = "feature " + std::to_string(f->GetId()) + " of '" + o->name +
                "' is not a Frame";
        else if (!f->GetError().empty())
          why = "its frame '" + f->GetName() +
                "' does not build: " + f->GetError();
        if (why.empty())
          continue;
        const std::string label =
            n.name.empty()
                ? "node " + std::to_string(n.id)
                : "'" + n.name + "' (node " + std::to_string(n.id) + ")";
        out.push_back(
            {state.parts[i].name, r.id, r.name, "stop " + label + ": " + why});
      }
  }
  return out;
}

} // namespace ui
