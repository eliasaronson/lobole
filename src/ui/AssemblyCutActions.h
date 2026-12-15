// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The edits on an assembly's cuts (docs/assemblies/README.md#assembly-cuts),
// shared by the RPCs (src/remote/RemoteAssemblyCuts.cpp) and the Cut tool
// (ui/AssemblyCutTool.h): each checked whole before anything changes, one
// assembly undo step.

#include "core/AssemblySolve.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace ui {

struct AppState;

// The names of the cuts that cut a flattened leaf, the top's and any
// sub-assembly's on its path.
std::vector<std::string> CutNamesOf(AppState& state,
                                    const assembly::FlatInstance& leaf);

// The active assembly's cuts as they stand (assembly::CutsOf). Empty without
// an active assembly.
std::map<uint64_t, assembly::CutStatus> AssemblyCutStatus(AppState& state);

// Why `cut` cannot be the active assembly's cut `replacing` (0: a new one),
// or "": what assemblycut::Refusal refuses, an `on` or a target that is not
// an occurrence of the assembly, and a cut that would remove nothing where
// the parts stand (tried on a copy of the assembly).
std::string AssemblyCutProblem(AppState& state, const AssemblyCut& cut,
                               uint64_t replacing = 0);

// Adds it (named "Cut N" when unnamed): its id, or 0 with `why` set and
// nothing changed.
uint64_t AddAssemblyCut(AppState& state, AssemblyCut cut, std::string* why);
// Replaces cut `id` by `cut` (its id kept). False with `why` when refused.
bool SetAssemblyCut(AppState& state, uint64_t id, AssemblyCut cut,
                    std::string* why);
// Removes it. False with `why` when it is not a cut of the active assembly.
bool DeleteAssemblyCut(AppState& state, uint64_t id, std::string* why);

// Pushing cut `id` of the active assembly into its parts
// (docs/assemblies/README.md#pushing-a-cut-into-the-parts): each target
// part gets the cut as its own features (a sketch and a Hole or an Extrude
// cut, in its frame, at the end of its history), and the targets leave the
// cut -- the cut goes when none is left. `targets`: top-level part
// placements the cut cuts; empty, every one it cuts. One undo step across
// the assembly and the parts.
struct PushedCutPart {
  uint64_t partId = 0;
  std::string part;                 // its name
  std::vector<uint64_t> placements; // the top-level occurrences pushed
  std::vector<uint64_t> features;   // the ids it added, sketch first
};
struct PushCutResult {
  bool ok = false;
  std::string why; // the refusal; nothing changed
  // The refusal is the placements one: `all_placements` would push anyway.
  bool placementsRefusal = false;
  std::vector<PushedCutPart> parts;
  bool cutRemoved = false;
  std::vector<uint64_t> targetsLeft; // the cut's targets after, when kept
};
// `wording` says the refusal to whoever reads it: the RPC names its
// `all_placements` option, the GUI the "Push into every placement" button
// beside the refusal (as AttachWording does for the Attach tool).
enum class PushCutWording { Rpc, Gui };
PushCutResult PushAssemblyCut(AppState& state, uint64_t id,
                              const std::vector<uint64_t>& targets,
                              bool allPlacements,
                              PushCutWording wording = PushCutWording::Rpc);

// A top-level occurrence's frame in the active assembly, as Flatten places
// what it holds (assembly::HandedStep).
glm::dmat4 OccurrenceFrame(AppState& state, const Occurrence& occ);

// The plane a cut drawn on the face of a placed part at `atMm` (assembly
// coordinates) lies on: its origin there, its normal out of the face, its x
// direction the in-plane direction nearest the assembly's X (Y when the face
// faces X), all in the assembly's frame. False with `why` when no face of
// that part is there.
bool CutPlaneOnFace(AppState& state, uint64_t occurrence,
                    const std::vector<uint64_t>& innerPath,
                    const glm::dvec3& atMm, opening::Plane& plane,
                    std::string* why);

// `plane` (assembly frame) in the frame of the cut's `on` (unchanged when
// `on` is 0), and back.
opening::Plane PlaneIntoCutFrame(AppState& state, uint64_t on,
                                 const opening::Plane& plane);
opening::Plane PlaneFromCutFrame(AppState& state, const AssemblyCut& cut);

} // namespace ui
