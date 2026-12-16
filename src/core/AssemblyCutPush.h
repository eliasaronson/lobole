// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Pushing an assembly cut into a part
// (docs/assemblies/README.md#pushing-a-cut-into-the-parts): the cut, placed
// in the part's frame as Flatten places it (assemblycut::ToolIn), written as
// the part's own features -- a sketch on the tool's start plane and a Hole or
// an Extrude cut -- so the part cuts itself as the assembly cut it. The
// transaction across the documents is ui::PushAssemblyCut.

#include "core/AssemblyCut.h"

#include <memory>
#include <string>
#include <vector>

class Feature;
class SketchFeature;
struct Body;

namespace assemblycut {

// `tool` placed on a mirrored placement -- in the opposite hand's frame
// (Document::Mirrored) -- in the part's own frame: reflected by
// hand::Reflection, its outlines' v negated (the plane's v axis turns over
// with it) and each polygon's order reversed, so it stays counter-clockwise.
[[nodiscard]] Tool Reflected(const Tool& tool);

// The tool with only the outlines that take material from `bodies`: a hole's
// points that drill air are dropped (the part's Hole would warn of them,
// and they are not this part's holes). An extrude's outlines go together,
// since one may lie inside another. No loops: it takes nothing.
[[nodiscard]] Tool Reaching(const std::vector<Body>& bodies, const Tool& tool,
                            AssemblyCutKind kind);

// Why `cut` cannot be pushed as a part's own features ("it is ..."), or "":
// a hole cut
// both sides of its plane, since a part's Hole drills one way from its
// sketch. `gui` words the way out in the GUI's terms.
[[nodiscard]] std::string PushRefusal(const AssemblyCut& cut, bool gui);

// The part's own features for `tool` (the cut placed in its frame), which
// keep the cut's meaning when the part changes later: a sketch on the cut's
// own plane (a hair out of it, as the tool starts) -- a Point at each hole
// centre, or the outlines as lines and circles -- and a Hole (the cut's
// diameter or fit, through, or the tool's length deep with a flat floor) or
// an Extrude cut into -normal (through all, through all both ways for a
// `bothSides` cut, or the tool's length). A blind cut so keeps its depth
// from where the assembly cut starts, and a through one reaches through
// whatever the part grows into. Both named after the cut. The cut feature's
// sketch id is the caller's to set, once the sketch has one. A cut
// PushRefusal refuses is not one to call this with.
struct PartFeatures {
  std::unique_ptr<SketchFeature> sketch;
  std::unique_ptr<Feature> cut;
};
[[nodiscard]] PartFeatures FeaturesFor(const AssemblyCut& cut,
                                       const Tool& tool);
// Points the cut feature `f` (from FeaturesFor) at sketch `sketchId`.
void SetSketchOf(Feature& f, uint64_t sketchId);

} // namespace assemblycut
