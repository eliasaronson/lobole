// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"
#include "core/OpeningCut.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// The openings an assembly cuts through one body of this part
// (docs/assemblies/routing.md#openings): where a hose, a loom or a bracket
// passes through a panel. Its content is the ASSEMBLY's -- it is written by
// the assembly's solve (ui::SyncOpenings) and an edit of it is refused,
// naming the opening -- but it is a snapshot in this part's own frame, so
// the part opens, exports and flattens without the assembly.
//
// Execute reads only the snapshot: per face, the outlines drawn on its plane
// cut straight through the body along the plane's normal, from outside the
// face to past the far one. One feature holds every opening of one assembly
// through one body, so outlines merged into one are one loop.
class OpeningFeature : public Feature {
public:
  explicit OpeningFeature(const std::string& name);

  std::string TypeName() const override { return "Opening"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<OpeningFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<OpeningFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  void VisitFeatureRefs(const RefVisitor& visit) const override {
    visit(bodyId);
  }

  [[nodiscard]] std::string WhyIncomplete() const override { return {}; }

  // The assembly that writes it (its slot id in the project).
  uint64_t assembly = 0;
  // The body cut, by the stable id of the feature that created it.
  uint64_t bodyId = 0;
  // Per face of the body, what is cut through it.
  std::vector<opening::Cut> cuts;
  // The key of the solve that wrote it: an open whose solve would read
  // exactly the same writes nothing and solves nothing
  // (docs/assemblies/routing.md#how-an-opening-is-solved).
  uint64_t key = 0;
};

class Document;

// What `doc`'s bodies were before its feature `index` (all of them when
// `index` is past its last): the panel an Opening feature at `index` cuts,
// as an opening's solve cuts it and a route is measured against it
// (docs/assemblies/routing.md#a-route-through-its-opening). From the
// regeneration cache when it holds them; a part whose bodies an open
// installed from its saved geometry does not, and its history up to there is
// rebuilt on a copy, once: the result is kept by the chain hash of that
// history (the regeneration cache's own key, so identical inputs, identical
// bodies), the last few histories. Any thread, on a document no other
// thread touches meanwhile (the frame, or an open's read warming its
// parts: ui::ReadProject). The pointer keeps a rebuilt
// list alive; one from the cache or the document lives as long as they do.
std::shared_ptr<const std::vector<Body>> BodiesBefore(const Document& doc,
                                                      size_t index);
// How many times BodiesBefore rebuilt a history on a copy in this process:
// what a test counts.
size_t BodiesBeforeRebuilds();
// ...and how many features those rebuilds executed.
size_t BodiesBeforeExecuted();
