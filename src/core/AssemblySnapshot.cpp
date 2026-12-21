// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblySnapshot.h"

#include "core/Route.h"

#include <set>
#include <utility>

namespace {

// Two lists of the same objects in the same order but for those added and
// removed: each of `now`, shared with the one of its id in `before` when it
// is equal to it.
template <class T>
std::vector<std::shared_ptr<const T>>
Share(const std::vector<T>& now,
      const std::vector<std::shared_ptr<const T>>* before) {
  std::vector<std::shared_ptr<const T>> out;
  out.reserve(now.size());
  size_t at = 0;
  for (const T& x : now) {
    const std::shared_ptr<const T>* same = nullptr;
    if (before != nullptr)
      for (size_t k = at; k < before->size(); k++)
        if ((*before)[k]->id == x.id) {
          same = &(*before)[k];
          at = k + 1;
          break;
        }
    out.push_back(
        same != nullptr && **same == x ? *same : std::make_shared<const T>(x));
  }
  return out;
}

// The two lists of a document, out of it while this lives.
struct Aside {
  explicit Aside(AssemblyDocument& d)
      : doc(d), occurrences(std::exchange(d.GetOccurrences(), {})),
        mates(std::exchange(d.GetMates(), {})) {}
  ~Aside() {
    doc.GetOccurrences() = std::move(occurrences);
    doc.GetMates() = std::move(mates);
  }
  Aside(const Aside&) = delete;
  Aside& operator=(const Aside&) = delete;
  AssemblyDocument& doc;
  std::vector<Occurrence> occurrences;
  std::vector<Mate> mates;
};

size_t Bytes(const std::string& s) {
  return s.capacity() > 15 ? s.capacity() + 1 : 0;
}
size_t Bytes(const Connector& c) {
  return Bytes(c.anchor.face.name) + Bytes(c.anchor.snapEdge.name) +
         Bytes(c.anchor.snapEdge2.name) + c.innerPath.size() * sizeof(uint64_t);
}
size_t Bytes(const Occurrence& o) {
  return sizeof(Occurrence) + Bytes(o.name) + Bytes(o.material) +
         Bytes(o.attachError) + Bytes(o.attachWarning) +
         Bytes(o.attachSeat.face.name) + Bytes(o.attachSeat.axis.name) +
         o.innerPoses.size() * sizeof(InnerPose) +
         o.innerMateDofs.size() * sizeof(InnerMateDof) +
         o.innerErrors.size() * sizeof(InnerError);
}
size_t Bytes(const Mate& m) {
  return sizeof(Mate) + Bytes(m.name) + Bytes(m.error) + Bytes(m.a) +
         Bytes(m.b);
}
size_t Bytes(const route::Solved& s) {
  size_t n =
      sizeof(s) + s.nodes.size() * sizeof(route::SolvedNode) +
      s.checks.size() * sizeof(route::Check) +
      s.segments.size() * sizeof(route::Solved::Segment) +
      (s.hermitePoints.size() + s.hermiteTangents.size() + s.samples.size()) *
          sizeof(glm::dvec3) +
      s.sampleS.size() * sizeof(double) +
      s.nodeFrames.size() * sizeof(glm::dmat4);
  for (const auto& b : s.branches)
    n +=
        sizeof(b) +
        (b.hermitePoints.size() + b.hermiteTangents.size() + b.samples.size()) *
            sizeof(glm::dvec3) +
        b.sampleS.size() * sizeof(double);
  return n;
}

} // namespace

AssemblySnapshot::AssemblySnapshot(AssemblyDocument& doc,
                                   const AssemblySnapshot* previous)
    : m_occurrences(Share(std::as_const(doc).GetOccurrences(),
                          previous ? &previous->m_occurrences : nullptr)),
      m_mates(Share(std::as_const(doc).GetMates(),
                    previous ? &previous->m_mates : nullptr)) {
  const Aside aside(doc);
  m_rest = std::make_shared<const AssemblyDocument>(doc);
}

AssemblyDocument AssemblySnapshot::Restore() const {
  if (!m_rest)
    return {};
  AssemblyDocument doc = *m_rest;
  doc.GetOccurrences().reserve(m_occurrences.size());
  for (const auto& o : m_occurrences)
    doc.GetOccurrences().push_back(*o);
  doc.GetMates().reserve(m_mates.size());
  for (const auto& m : m_mates)
    doc.GetMates().push_back(*m);
  return doc;
}

size_t AssemblySnapshot::BytesBeside(const AssemblySnapshot* next) const {
  size_t n = sizeof(*this) + (m_occurrences.size() + m_mates.size()) *
                                 sizeof(std::shared_ptr<void>);
  const auto own = [&n](const auto& mine, const auto* theirs) {
    std::set<const void*> kept;
    if (theirs != nullptr)
      for (const auto& p : *theirs)
        kept.insert(p.get());
    for (const auto& p : mine)
      if (kept.count(p.get()) == 0)
        n += Bytes(*p);
  };
  own(m_occurrences, next ? &next->m_occurrences : nullptr);
  own(m_mates, next ? &next->m_mates : nullptr);
  if (!m_rest || (next && next->m_rest == m_rest))
    return n;
  // The rest is a copy; of it only a route's run is large, and that is
  // shared until the route solves again.
  n += sizeof(AssemblyDocument) +
       m_rest->GetRelations().size() * sizeof(Relation) +
       m_rest->GetExplodedViews().size() * sizeof(ExplodedView) +
       m_rest->GetMotionStudies().size() * sizeof(MotionStudy) +
       m_rest->GetAssertions().size() * sizeof(ClearanceAssertion) +
       m_rest->GetSprings().size() * sizeof(Spring) +
       m_rest->GetOpenings().size() * sizeof(Opening) +
       m_rest->GetMassItems().size() * sizeof(MassItem) +
       m_rest->GetRoutes().size() * sizeof(Route);
  std::set<const void*> runs;
  if (next && next->m_rest)
    for (const Route& r : next->m_rest->GetRoutes())
      runs.insert(r.solved.get());
  for (const Route& r : m_rest->GetRoutes()) {
    n +=
        r.nodes.size() * sizeof(RouteNode) + r.wires.size() * sizeof(RouteWire);
    if (r.solved && runs.count(r.solved.get()) == 0)
      n += Bytes(*r.solved);
  }
  return n;
}
