// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once
// Flexible sub-assemblies in the GUI (v129,
// docs/assemblies/README.md#flexible-sub-assemblies): the panel and the RPC
// make a placement flexible, choose its configuration, name its inner mates
// and select its moving parts through these, so the two cannot drift apart.
#include "core/AssemblySolve.h"
#include "ui/AppState.h"

#include <glm/glm.hpp>

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ui {

// Why `occ` cannot be made FLEXIBLE in the active assembly, or empty: the
// unit's own refusals (assembly::FlexibleRefusal), and one more only the
// project can see -- the active assembly is itself placed flexibly somewhere,
// and only one level moves.
std::string FlexibleRefusalHere(AppState& state, const Occurrence& occ);

// Make a placed sub-assembly flexible or rigid: one undo step, then a solve.
// Refused (false, `why` filled, nothing changed and no undo step) when it
// cannot move. Rigid again drops the poses it kept. `report` receives the
// solve's report when given.
[[nodiscard]] bool
SetOccurrenceFlexible(AppState& state, uint64_t occId, bool flexible,
                      std::string* why,
                      assembly::SolveReport* report = nullptr);

// Which configuration of what it places a placement uses (0 = that
// document's active one): one undo step, re-solved when it places a part
// (its faces, which its mates anchor on, change) or is flexible (its
// mechanism runs under it). Refused for an id that document does not have,
// and for a part configuration the part does not build in, saying what
// fails. `solved` says whether it solved.
[[nodiscard]] bool SetOccurrenceConfiguration(
    AppState& state, uint64_t occId, uint64_t configurationId, std::string* why,
    assembly::SolveReport* report = nullptr, bool* solved = nullptr);

// What a placement of a part is made of: a material slug, or "" for its
// part's own (v135). One undo step. Refused for a sub-assembly placement
// and for a slug this build does not know, naming the known ones.
[[nodiscard]] bool SetOccurrenceMaterial(AppState& state, uint64_t occId,
                                         const std::string& material,
                                         std::string* why);

// Mirrored occurrences (docs/assemblies/README.md#mirrored-occurrences).
// Why `occ` cannot be placed as its part's opposite hand, "" when it can: a
// placed sub-assembly, or a standard part (bought in one hand).
std::string MirrorRefusal(AppState& state, const Occurrence& occ);
// Places an occurrence mirrored, or back as modelled, where it stands: one
// undo step, then a solve (its connectors' frames are the mirror images
// now). Refused per MirrorRefusal.
[[nodiscard]] bool SetOccurrenceMirror(AppState& state, uint64_t occId,
                                       bool mirror, std::string* why,
                                       assembly::SolveReport* report = nullptr);
// Keeps an occurrence in or out of the bill of materials
// (Occurrence::inBom, docs/assemblies/README.md#not-in-the-bom): one undo
// step, no solve -- nothing moves. The RPC's set_occurrence_in_bom and the
// panel's checkbox are this.
[[nodiscard]] bool SetOccurrenceInBom(AppState& state, uint64_t occId,
                                      bool inBom, std::string* why);
// Attaches `riderId` to `parentId` where it stands
// (docs/parts/README.md#attached-and-mated): its offset and rotation are
// taken in the parent's frame, or in the seat's when one is named -- two
// faces of the parent (`seat`), or the hole under it (`findHole`, as a
// placed fastener is seated). `parentId` 0 detaches it. One undo step, no
// solve: nothing moves. Refused (false, `why` naming what is accepted,
// nothing changed) for an occurrence that is not there, itself, a parent
// that rides on something or a rider something rides on (one level), a
// fixed rider, a route's or spring's part, and a seat that does not resolve.
// The RPC's attach_occurrence and the context menu's Detach are this.
// `wording` says the refusal to whoever reads it: the RPC names the call
// that fixes it, the GUI the control (docs/assemblies/README.md
// #attaching-in-the-gui).
enum class AttachWording { Rpc, Gui };
[[nodiscard]] bool AttachOccurrence(AppState& state, uint64_t riderId,
                                    uint64_t parentId, const AttachSeat* seat,
                                    bool findHole, std::string* why,
                                    AttachWording wording = AttachWording::Rpc);
// Why AttachOccurrence would refuse attaching `riderId` to `parentId` (not
// 0) with this seat, or "" when it would attach: the same checks, worked
// out on a copy, so nothing changes either way. The Attach tool asks it
// while its picks change (docs/assemblies/README.md#attaching-in-the-gui).
std::string AttachRefusal(AppState& state, uint64_t riderId, uint64_t parentId,
                          const AttachSeat* seat, bool findHole,
                          AttachWording wording = AttachWording::Rpc);
// A new occurrence of `sourceOcc`'s part, configuration and material, of the
// other hand, standing where the source's reflection about the plane through
// `origin` with `normal` (world) stands. It places once and does not follow
// the source afterwards; its mates place it from then on. One undo step.
// Returns its id, or 0 with `why`.
uint64_t AddMirrorCopy(AppState& state, uint64_t sourceOcc,
                       const glm::dvec3& origin, const glm::dvec3& normal,
                       const std::string& name, std::string* why);

// A mate that turns or slides, as a study driver or a relation side names it:
// {path, mate} -- this document's own (empty path) or one inside a flexible
// placement (path = [placement], mate = the sub-assembly's id).
struct DofMateChoice {
  std::vector<uint64_t> path;
  uint64_t mate = 0;
  std::string label; // "crank" or "Pump / camshaft"
  bool rotation = false;
  bool offset = false;
};
// Every such mate in the active assembly: its own first, then each flexible
// placement's, in document order.
std::vector<DofMateChoice> DofMateChoices(AppState& state);
// The label a {path, mate} reads as ("Pump / camshaft"), "(missing)" when it
// names nothing.
std::string MateLabelAt(AppState& state, const std::vector<uint64_t>& path,
                        uint64_t mate);

// A connector's world frame for a mate named by path: an inner mate's
// connector is in its sub-assembly's space, placed by the flexible
// placement's own pose of the occurrence it is on.
std::optional<glm::dmat4>
MateConnectorWorldAt(AppState& state, const std::vector<uint64_t>& path,
                     const Connector& c);

// The sub-assembly a FLEXIBLE placement runs, or null (rigid, a part, not
// loaded).
const AssemblyDocument* FlexibleSub(AppState& state,
                                    const Occurrence& placement);
// Its occurrences that MOVE (the ones the placement keeps a pose for), in the
// sub-assembly's order.
std::vector<const Occurrence*>
MovingInnerOccurrences(AppState& state, const Occurrence& placement);
// Whether `inner` is one of them.
[[nodiscard]] bool IsMovingInner(AppState& state, const Occurrence& placement,
                                 uint64_t inner);
// Its mates that turn or slide (the ones the tree lists).
std::vector<const Mate*> InnerDofMates(AppState& state,
                                       const Occurrence& placement);
// The sub-assembly mate whose placed (b) side is `inner`: the one a drag of
// that part moves. null when none, or it has no degree of freedom.
const Mate* InnerMateDriving(AppState& state, const Occurrence& placement,
                             uint64_t inner);

// Selecting a MOVING PART of a flexible placement: an Occurrence item whose
// id is the placement and whose innerPath is {inner}. It replaces the
// occurrence selection as SelectOccurrence does. SelectedOccurrenceId(s)
// skip it, so Delete, Hide and the unit's gizmo never act on the whole
// placement for a click on one of its parts.
void SelectInnerOccurrence(AppState& state, uint64_t placement, uint64_t inner);
// {placement, inner} of the selected moving part, or {0, 0}.
std::pair<uint64_t, uint64_t> SelectedInnerOccurrence(const AppState& state);
[[nodiscard]] bool IsInnerOccurrenceSelected(const AppState& state,
                                             uint64_t placement,
                                             uint64_t inner);

// Where a moving inner occurrence is DRAWN: the placement's display matrix
// (explode, playback) times its pose in the placement, displaced by its own
// explode step.
glm::dmat4 InnerDisplayMatrix(AppState& state, const Occurrence& placement,
                              const Occurrence& inner);

} // namespace ui
