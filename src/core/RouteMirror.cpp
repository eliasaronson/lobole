// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A route's other hand (docs/assemblies/routing.md#a-routes-other-hand):
// the source route's definition reflected about a plane, every stop
// re-resolved on the Frame that stands where its reflection does.

#include "core/RouteSolve.h"

#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/features/FrameFeature.h"

#include <glm/glm.hpp>

#include <cmath>
#include <string>
#include <vector>

namespace route {

namespace {

// Where two frames count as one: the reflection of a frame placed by an
// assembly's mirror copy lands on it to rounding, and a millimetre
// hundredth is far inside any part's own features.
constexpr double kSameOriginMm = 0.01;
constexpr double kSameAxisCos = 0.99999;

glm::dvec3 ReflectPoint(const glm::dvec3& p, const Route::Mirror& m) {
  const glm::dvec3 n = glm::normalize(m.normal);
  return p - 2.0 * glm::dot(p - m.originMm, n) * n;
}

glm::dvec3 ReflectDir(const glm::dvec3& d, const Route::Mirror& m) {
  const glm::dvec3 n = glm::normalize(m.normal);
  return d - 2.0 * glm::dot(d, n) * n;
}

// Every Frame of every visible leaf, in world, with the connector that
// names it.
struct PlacedFrame {
  Connector at;
  std::string name;  // the Frame's (datumframe::DisplayName)
  std::string where; // "<path>/<frame>", for a message
  glm::dvec3 origin{0.0}, z{0.0};
};

std::vector<PlacedFrame> AllFrames(const AssemblyDocument& asmDoc,
                                   const assembly::PartResolver& parts,
                                   const assembly::AssemblyResolver& subs) {
  std::vector<PlacedFrame> out;
  const auto flat = assembly::Flatten(asmDoc, parts, subs);
  if (!flat)
    return out;
  for (const assembly::FlatInstance& leaf : *flat) {
    if (!leaf.visible || leaf.part == nullptr)
      continue;
    const Occurrence* root = asmDoc.FindById(leaf.rootOccurrenceId);
    if (root == nullptr || asmDoc.OccurrenceSuppressed(root->id))
      continue;
    // Its own Frames and the ones its Template instances publish.
    for (const Feature* fr : datumframe::Frames(*leaf.part)) {
      Connector c;
      c.occurrenceId = root->id;
      c.innerPath = leaf.innerIds;
      c.anchor.frameId = fr->GetId();
      const auto local =
          assembly::ConnectorLocalFrame(c, asmDoc, parts, nullptr, subs);
      if (!local)
        continue;
      const glm::dmat4 world = root->Rigid() * *local;
      // A published Frame by "<instance> / <name>": two instances' seats
      // share the template's name.
      const std::string name = datumframe::DisplayName(*leaf.part, fr->GetId());
      out.push_back({c, name, leaf.path + "/" + name, glm::dvec3(world[3]),
                     glm::normalize(glm::dvec3(world[2]))});
    }
  }
  return out;
}

// A stop's world frame, as Resolve reads it.
std::optional<glm::dmat4> StopWorld(const AssemblyDocument& asmDoc,
                                    const Connector& at,
                                    const assembly::PartResolver& parts,
                                    const assembly::AssemblyResolver& subs,
                                    std::string* why) {
  const Occurrence* occ = asmDoc.FindById(at.occurrenceId);
  if (occ == nullptr) {
    *why = "occurrence " + std::to_string(at.occurrenceId) + " is gone";
    return std::nullopt;
  }
  const auto local =
      assembly::ConnectorLocalFrame(at, asmDoc, parts, why, subs);
  if (!local)
    return std::nullopt;
  return occ->Rigid() * *local;
}

} // namespace

bool DeriveMirror(const AssemblyDocument& asmDoc, Route& r,
                  const assembly::PartResolver& parts,
                  const assembly::AssemblyResolver& subs, std::string* why) {
  if (!r.mirrorOf)
    return true;
  const Route::Mirror m = *r.mirrorOf;
  if (!(glm::length(m.normal) > 1e-12)) {
    *why = "its mirror plane has no normal";
    return false;
  }
  const Route* src = nullptr;
  for (const Route& x : asmDoc.GetRoutes())
    if (x.id == m.route)
      src = &x;
  if (src == nullptr) {
    *why = "the route it mirrors (" + std::to_string(m.route) +
           ") is gone: remove it, or give it nodes of its own";
    return false;
  }
  if (src->mirrorOf) {
    *why = "the route it mirrors, '" + src->name +
           "', is itself a mirror: mirror its source";
    return false;
  }
  const std::vector<PlacedFrame> frames = AllFrames(asmDoc, parts, subs);
  const auto flat = assembly::Flatten(asmDoc, parts, subs);
  std::vector<RouteNode> nodes;
  for (const RouteNode& n : src->nodes) {
    RouteNode out = n;
    const std::string label =
        n.name.empty() ? "node " + std::to_string(n.id) : "'" + n.name + "'";
    if (n.kind == RouteNodeKind::Stop) {
      std::string w;
      const auto world = StopWorld(asmDoc, n.at, parts, subs, &w);
      if (!world) {
        *why = "the source's stop " + label + " does not resolve: " + w;
        return false;
      }
      const glm::dvec3 o = ReflectPoint(glm::dvec3((*world)[3]), m);
      const glm::dvec3 z =
          glm::normalize(ReflectDir(glm::dvec3((*world)[2]), m));
      // The frame standing where the reflection stands, pointing where it
      // points: the mirror copy's own Frame, or a Frame of a part that
      // spans the plane. Of several, the one with the source's name.
      std::string srcName;
      for (const PlacedFrame& f : frames)
        if (f.at.occurrenceId == n.at.occurrenceId &&
            f.at.innerPath == n.at.innerPath &&
            f.at.anchor.frameId == n.at.anchor.frameId)
          srcName = f.name;
      std::vector<const PlacedFrame*> there, named;
      for (const PlacedFrame& f : frames)
        if (glm::length(f.origin - o) <= kSameOriginMm &&
            glm::dot(f.z, z) >= kSameAxisCos) {
          there.push_back(&f);
          if (f.name == srcName)
            named.push_back(&f);
        }
      const std::vector<const PlacedFrame*>& pick =
          named.empty() ? there : named;
      const PlacedFrame* hit = pick.empty() ? nullptr : pick.front();
      const size_t hits = pick.size();
      if (hit == nullptr) {
        *why = "the source's stop " + label + " has no Frame on the other " +
               "side: nothing stands at its reflection (" +
               std::to_string(o.x) + ", " + std::to_string(o.y) + ", " +
               std::to_string(o.z) +
               ") pointing its way -- place the other hand of what it is "
               "on (add_occurrence {mirror_of}) or add the Frame";
        return false;
      }
      if (hits > 1) {
        *why = "the source's stop " + label + " reflects onto " +
               std::to_string(hits) + " Frames at one place ('" +
               pick[0]->where + "' and '" + pick[1]->where +
               "'): the mirror cannot tell which it ends on";
        return false;
      }
      out.at = hit->at;
    } else {
      // A via rides with the other hand of its part where one is placed
      // (the same point in the part's coordinates: the mirrored hand
      // reflects it), else with its own part, at the reflected point.
      if (!flat) {
        *why = flat.error();
        return false;
      }
      const assembly::FlatInstance* own = nullptr;
      for (const assembly::FlatInstance& f : *flat)
        if (f.rootOccurrenceId == n.at.occurrenceId &&
            (n.at.innerPath.empty() ? f.innerIds.empty()
                                    : f.innerIds == n.at.innerPath))
          own = &f;
      if (own == nullptr) {
        *why = "the source's via point " + label + " is on nothing placed";
        return false;
      }
      glm::dvec3 p = n.pointMm;
      if (own->mirrored)
        p.y = -p.y;
      const glm::dvec3 target =
          ReflectPoint(glm::dvec3(own->world * glm::dvec4(p, 1.0)), m);
      const assembly::FlatInstance* other = nullptr;
      for (const assembly::FlatInstance& f : *flat) {
        if (&f == own || f.partId != own->partId || f.mirrored == own->mirrored)
          continue;
        glm::dvec3 q = n.pointMm;
        if (f.mirrored)
          q.y = -q.y;
        if (glm::length(glm::dvec3(f.world * glm::dvec4(q, 1.0)) - target) <=
            kSameOriginMm)
          other = &f;
      }
      if (other != nullptr) {
        out.at.occurrenceId = other->rootOccurrenceId;
        out.at.innerPath = other->innerIds;
      } else {
        glm::dvec3 local =
            glm::dvec3(glm::inverse(own->world) * glm::dvec4(target, 1.0));
        if (own->mirrored)
          local.y = -local.y;
        out.pointMm = local;
      }
    }
    nodes.push_back(std::move(out));
  }
  // Everything but what makes it this route: the source's definition.
  r.kind = src->kind;
  r.nodes = std::move(nodes);
  r.type = src->type;
  r.section = src->section;
  r.slackPct = src->slackPct;
  r.fixedLengthMm = src->fixedLengthMm;
  r.maxUnsupportedMm = src->maxUnsupportedMm;
  r.clearanceMm = src->clearanceMm;
  r.segments = src->segments;
  r.spans = src->spans;
  r.wires = src->wires;
  r.sleeve = src->sleeve;
  r.fill = src->fill;
  // It yields as its source does, and is bundled with the other hands of
  // the routes its source is bundled with (a route with no other hand
  // stands on the source's side only).
  r.priority = src->priority;
  r.bundledWith.clear();
  for (const uint64_t b : src->bundledWith)
    for (const Route& x : asmDoc.GetRoutes())
      if (x.mirrorOf && x.mirrorOf->route == b && x.id != r.id)
        r.bundledWith.push_back(x.id);
  return true;
}

} // namespace route
