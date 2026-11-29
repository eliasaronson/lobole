// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What a MappedName says about the element it names: which feature made it,
// in what role, and what happened to it since (docs/modeling/toponaming.md).
// The one reader of the grammar -- drawing provenance, tapping and the
// `list_elements` filters all go through it.

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace topo {

enum class ElementRole {
  StartCap,         // an extrude's or revolve's first end (cap0)
  EndCap,           // its far end (cap1) -- a cut's floor
  Side,             // swept from a sketch entity (g<entity>)
  Generated,        // made from another element by a G step: a fillet's or
                    // chamfer's face, or one a boolean made along a seam
  Pole,             // a revolve's degenerate edge at the axis
  Seam,             // a boolean section edge history did not name
  Positional,       // named by index by a feature that rebuilds wholesale
  Boundary,         // the L fallback: named from its edges, role unknown
  Bore,             // a hole's
  Bottom,           // a hole's
  Counterbore,      // a hole's
  CounterboreFloor, // a hole's
  Countersink,      // a hole's
  DrillPoint,       // a hole's: the cone a drill leaves at a blind floor
  Roof,             // a hole's: a printed teardrop's flanks and flat
  // A generated bearing's (docs/parts/README.md#bearings); its bore is Bore.
  Outside,   // the outer ring's outside diameter
  InnerSide, // an inner-ring side face (a shaft shoulder bears on it)
  OuterSide, // an outer-ring side face (a housing shoulder bears on it)
  Shield,    // a recessed shield face
  // A generated retaining ring's flat side (its bore and outside are Bore
  // and Outside), and the groove one sits in
  // (docs/parts/README.md#retaining-rings).
  RingSide,
  GrooveFloor,
  GrooveFlank,
  // A spherical plain bearing's or rod end's
  // (docs/parts/README.md#spherical-plain-bearings-and-rod-ends): the ball
  // or its seat, a piece's flat side (side_a, side_b), a rod end's thread and
  // its shank's end face. Their bore and outside are Bore and Outside.
  Sphere,
  SwivelSide,
  ThreadFace,
  ShankEnd,
  // A snap hook's (docs/modeling/README.md#snap-hook): its two root
  // fillets, its nose's catch face, flat and ramp, its tip and its four
  // sides.
  HookRootFillet,
  HookCatch,
  HookLand,
  HookRamp,
  HookTip,
  HookFlank,
  // A mesh body's one element, the whole body
  // (docs/interchange/README.md#mesh-bodies): "<id>/b<k>/mesh" from an
  // import, "<id>/mesh" from a Cradle or a mesh Boolean.
  Mesh,
  Unknown, // a seed this decoder does not know
};

// "start_cap", "end_cap", "side", ... -- the spelling the RPC uses.
const char* ElementRoleName(ElementRole role);
// Parses a spelling ElementRoleName produces. Unknown is not a spelling.
[[nodiscard]] bool ElementRoleFromString(const std::string& s,
                                         ElementRole& out);
// Every spelling, for a refusal to name.
std::string ElementRoleList();

struct DerivedStep {
  uint64_t derivedId = 0;       // the Derived feature in this document
  uint64_t sourceCreatedBy = 0; // the source body's created_by
};

// A split piece's last qualifier (docs/modeling/toponaming.md#split-pieces):
// "<stem>[a|b]" and "<stem>[a|b].<i>", or a positional "<stem>.<i>" (a step
// ";M<tag>.<i>"/";G<tag>.<i>"). `of` is the name with that qualifier taken
// out, `boundedBy` the bracket's names, `index` the ordinal or -1.
struct PieceName {
  bool piece = false;     // the name carries a piece qualifier or an ordinal
  bool qualified = false; // ...a bracketed qualifier, "[a|b]"
  std::string of;         // the name it is a piece of
  std::vector<std::string> boundedBy; // the neighbours that tell it apart
  bool ordinal = false;               // told apart (also) by position: ".<i>"
  int index = -1;                     // that position
  uint64_t splitBy = 0;               // the M or G step's feature that split it
};

struct ElementOrigin {
  bool ok = false; // the name parsed
  PieceName piece; // set when the name is a piece of a split
  // Derived copies the element came in through, outermost first; `madeBy`
  // and every id below are then ids in the innermost SOURCE document.
  std::vector<DerivedStep> derived;
  uint64_t seedTag = 0; // the feature whose seed the name starts from
  // The feature that made the element: the seed's, or the last G step's (a
  // fillet's face is the fillet's, not the edge's). 0 for a Boundary face.
  uint64_t madeBy = 0;
  ElementRole role = ElementRole::Unknown;
  uint32_t entity = 0;                // the sketch entity (Side, hole roles)
  std::vector<std::string> instances; // pattern copies ('#2', '#m')
  std::vector<uint64_t> modifiedBy;   // the M (and S) steps, in order
};

ElementOrigin DecodeElementName(const std::string& name);

// The one tokenizer of the grammar: `name` split into its ';' steps, a
// bracketed piece qualifier kept whole inside its step (its neighbours'
// names carry ';', ',', '/' and '#' of their own, and are opaque).
std::vector<std::string> NameSteps(const std::string& name);

// `name` with every bracketed qualifier removed, the brackets included.
std::string WithoutQualifiers(const std::string& name);

// `name` with every piece qualifier AND piece ordinal removed: what a
// neighbour enters a qualifier as, so names nest one level at most.
std::string PieceStem(const std::string& name);

// The last piece qualifier of `name` (PieceName); `piece` false when none.
PieceName ParsePiece(const std::string& name);

// How a current name `later` descends from a stored `name` through history:
// not at all; by whole ";M<tag>" steps, unsplit -- the same face, modified by
// later features; by such steps where one input became several
// (";M<tag>[...]" or ";M<tag>.<i>"), `splitBy` the first feature that split
// it; or through some other step.
enum class Descent { None, Modified, Split, Other };
Descent DescentOf(const std::string& name, const std::string& later,
                  uint64_t* splitBy = nullptr);

// Every feature id the name mentions, in this document: each comma part's
// leading id (the outermost Derived feature or the seed) and every M and G
// step. What drawing provenance matches a hole or a tolerance by.
std::vector<uint64_t> FeatureIdsMentioned(const std::string& name);

// `name` with every feature id it mentions -- each comma part's leading id
// (as FeatureIdsMentioned reads it) and every M, G and S step's -- replaced
// by `map(id)`, every other byte kept. What a template uses to carry the
// names its features reference among themselves from one set of ids to
// another (docs/modeling/templates.md#names).
std::string RewriteIds(const std::string& name,
                       const std::function<uint64_t(uint64_t)>& map);

} // namespace topo
