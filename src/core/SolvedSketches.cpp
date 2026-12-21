// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/SolvedSketches.h"

#include "core/Document.h"

#include <algorithm>

namespace {

// The same entities, wherever they stand.
bool SameEntities(const std::vector<sketch::Entity>& a,
                  const std::vector<sketch::Entity>& b) {
  return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                    [](const sketch::Entity& x, const sketch::Entity& y) {
                      return x.index() == y.index() &&
                             sketch::EntityId(x) == sketch::EntityId(y);
                    });
}

size_t HeapOf(const std::vector<sketch::Entity>& entities) {
  size_t n = entities.size() * sizeof(sketch::Entity);
  for (const sketch::Entity& e : entities)
    if (const auto* s = std::get_if<sketch::BSpline>(&e))
      n += s->poles.size() * sizeof(glm::dvec2) +
           s->knots.size() * sizeof(double);
  return n;
}

} // namespace

SolvedSketches SolvedSketches::Before(const Document& doc) {
  SolvedSketches out;
  for (const auto& f : doc.GetFeatures())
    if (const auto* sk = dynamic_cast<const SketchFeature*>(f.get()))
      out.sketches.push_back({sk->GetId(), sk->entities, {}});
  return out;
}

void SolvedSketches::Settle(const Document& doc) {
  std::vector<Sketch> moved;
  for (Sketch& s : sketches) {
    const auto* sk =
        dynamic_cast<const SketchFeature*>(doc.FindFeatureById(s.id));
    if (sk == nullptr || sk->entities == s.before)
      continue;
    s.after = sk->entities;
    moved.push_back(std::move(s));
  }
  sketches = std::move(moved);
  settled = true;
}

SolvedSketches SolvedSketches::Reversed() const {
  SolvedSketches out;
  if (!settled)
    return out;
  out = *this;
  for (Sketch& s : out.sketches)
    std::swap(s.before, s.after);
  return out;
}

void SolvedSketches::PutBack(Document& doc, bool lastEdit) const {
  if (!settled && !lastEdit)
    return;
  for (const Sketch& s : sketches) {
    auto* sk = dynamic_cast<SketchFeature*>(doc.FindFeatureById(s.id));
    if (sk != nullptr && (settled ? sk->entities == s.after
                                  : SameEntities(sk->entities, s.before)))
      sk->entities = s.before;
  }
}

size_t SolvedSketches::HeldBytes() const {
  size_t n = 0;
  for (const Sketch& s : sketches)
    n += sizeof(s) + HeapOf(s.before) + HeapOf(s.after);
  return n;
}
