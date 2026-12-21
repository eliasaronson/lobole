// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/DocumentRefs.h"

#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/features/DerivedFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/features/SweptVolumeFeature.h"

namespace docrefs {

namespace {
std::string Named(const char* kind, uint64_t id, const std::string& name) {
  return std::string(kind) + " " +
         (name.empty() ? std::to_string(id) : "'" + name + "'");
}
} // namespace

void Visit(Document& doc, const Visitor& visit) {
  const auto at = [&](const std::string& what, uint64_t& id) {
    if (id != 0)
      visit(what, id);
  };
  if (Document::RouteOwner owner = doc.RouteOwnerOf(); owner.assembly != 0) {
    const uint64_t was = owner.assembly;
    visit("the route that writes this part", owner.assembly);
    if (owner.assembly != was)
      doc.SetRouteOwner(owner);
  }
  if (Document::SpringOwner owner = doc.SpringOwnerOf(); owner.assembly != 0) {
    const uint64_t was = owner.assembly;
    visit("the spring that writes this part", owner.assembly);
    if (owner.assembly != was)
      doc.SetSpringOwner(owner);
  }
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    Feature* f = doc.GetFeature(i);
    const std::string what = "feature '" + f->GetName() + "'";
    if (auto* derived = dynamic_cast<DerivedFeature*>(f))
      at(what, derived->sourcePart);
    else if (auto* pattern = dynamic_cast<HolePatternFeature*>(f))
      at(what, pattern->sourcePart);
    else if (auto* opening = dynamic_cast<OpeningFeature*>(f))
      at(what, opening->assembly);
    else if (auto* swept = dynamic_cast<SweptVolumeFeature*>(f))
      at(what, swept->assembly);
  }
}

void Visit(AssemblyDocument& doc, const Visitor& visit) {
  const auto at = [&](const std::string& what, uint64_t& id) {
    if (id != 0)
      visit(what, id);
  };
  for (Occurrence& o : doc.GetOccurrences())
    at(Named("occurrence", o.id, o.name), o.partId);
  for (Route& r : doc.GetRoutes())
    at(Named("route", r.id, r.name), r.partId);
  for (Spring& s : doc.GetSprings())
    at(Named("spring", s.id, s.name), s.partId);
  for (Relation& r : doc.GetRelations()) {
    at(Named("relation", r.id, r.name), r.threadPart);
    at(Named("relation", r.id, r.name), r.profilePart);
  }
}

} // namespace docrefs
