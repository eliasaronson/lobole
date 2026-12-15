// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyCutActions.h"

#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/JointTool.h" // FaceAtPoint

#include <cmath>

namespace ui {

std::vector<std::string> CutNamesOf(AppState& state,
                                    const assembly::FlatInstance& leaf) {
  std::vector<std::string> out;
  for (const assembly::FlatInstance::CutHit& hit : leaf.cuts) {
    const AssemblyDocument* owner =
        hit.level == 0 ? state.assembly.get()
        : hit.level <= leaf.levels.size()
            ? AssemblyDocById(state, leaf.levels[hit.level - 1].assemblyId)
            : nullptr;
    const AssemblyCut* cut =
        owner != nullptr ? owner->FindCutById(hit.cut) : nullptr;
    out.push_back(cut != nullptr && !cut->name.empty()
                      ? cut->name
                      : "cut " + std::to_string(hit.cut));
  }
  return out;
}

std::map<uint64_t, assembly::CutStatus> AssemblyCutStatus(AppState& state) {
  if (!state.assembly)
    return {};
  return assembly::CutsOf(*state.assembly, FlattenActiveAssembly(state));
}

namespace {

std::string NameOf(const AssemblyDocument& a, uint64_t id) {
  const Occurrence* o = a.FindById(id);
  return o == nullptr || o->name.empty() ? "occurrence " + std::to_string(id)
                                         : "'" + o->name + "'";
}

} // namespace

std::string AssemblyCutProblem(AppState& state, const AssemblyCut& cut,
                               uint64_t replacing) {
  if (!state.assembly)
    return "an assembly cut is made in an assembly: switch to its tab";
  const AssemblyDocument& a = *state.assembly;
  if (std::string why = assemblycut::Refusal(cut); !why.empty())
    return why;
  if (cut.on != 0 && a.FindById(cut.on) == nullptr)
    return "`on` names occurrence " + std::to_string(cut.on) +
           ", which is not in this assembly (list_occurrences)";
  for (size_t i = 0; i < cut.targets.size(); i++) {
    const uint64_t t = cut.targets[i];
    if (a.FindById(t) == nullptr)
      return "target " + std::to_string(t) +
             " is not an occurrence of this assembly (list_occurrences)";
    for (size_t k = 0; k < i; k++)
      if (cut.targets[k] == t)
        return "target " + NameOf(a, t) + " is named twice";
  }
  // Where the parts stand: a cut that removes nothing is refused, not kept
  // as a cut that does nothing.
  AssemblyDocument trial = a;
  uint64_t id = replacing;
  if (AssemblyCut* had =
          replacing != 0 ? trial.FindCutById(replacing) : nullptr) {
    AssemblyCut c = cut;
    c.id = replacing;
    *had = std::move(c);
    trial.BumpVersion();
  } else {
    id = trial.AddCut(cut);
  }
  const auto flat = assembly::Flatten(trial, PartResolverFor(state),
                                      AssemblyResolverFor(state));
  if (!flat)
    return flat.error();
  const auto status = assembly::CutsOf(trial, *flat);
  const auto it = status.find(id);
  if (it != status.end() && it->second.leaves.empty())
    return it->second.error;
  return {};
}

uint64_t AddAssemblyCut(AppState& state, AssemblyCut cut, std::string* why) {
  if (std::string problem = AssemblyCutProblem(state, cut); !problem.empty()) {
    if (why)
      *why = problem;
    return 0;
  }
  AssemblyDocument& a = *state.assembly;
  if (cut.name.empty()) {
    int n = 1;
    for (;;) {
      const std::string name = "Cut " + std::to_string(n);
      bool taken = false;
      for (const AssemblyCut& c : a.GetCuts())
        taken = taken || c.name == name;
      if (!taken) {
        cut.name = name;
        break;
      }
      n++;
    }
  }
  SnapshotAssembly(state);
  return a.AddCut(std::move(cut));
}

bool SetAssemblyCut(AppState& state, uint64_t id, AssemblyCut cut,
                    std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return false;
  };
  if (!state.assembly)
    return fail("an assembly cut is made in an assembly: switch to its tab");
  const AssemblyCut* had = state.assembly->FindCutById(id);
  if (had == nullptr)
    return fail(std::to_string(id) +
                " is not a cut of this assembly (list_assembly_cuts)");
  cut.id = id;
  if (cut.name.empty())
    cut.name = had->name;
  if (cut == *had)
    return true;
  if (std::string problem = AssemblyCutProblem(state, cut, id);
      !problem.empty())
    return fail(problem);
  SnapshotAssembly(state);
  *state.assembly->FindCutById(id) = std::move(cut);
  state.assembly->BumpVersion();
  return true;
}

bool DeleteAssemblyCut(AppState& state, uint64_t id, std::string* why) {
  if (!state.assembly || state.assembly->FindCutById(id) == nullptr) {
    if (why)
      *why = std::to_string(id) +
             " is not a cut of this assembly (list_assembly_cuts)";
    return false;
  }
  SnapshotAssembly(state);
  state.assembly->RemoveCut(id);
  return true;
}

glm::dmat4 OccurrenceFrame(AppState& state, const Occurrence& occ) {
  return assembly::HandedStep(occ.Rigid(), false, occ, PartResolverFor(state))
      .local;
}

bool CutPlaneOnFace(AppState& state, uint64_t occurrence,
                    const std::vector<uint64_t>& innerPath,
                    const glm::dvec3& atMm, opening::Plane& plane,
                    std::string* why) {
  Connector c;
  c.occurrenceId = occurrence;
  c.innerPath = innerPath;
  const FaceAtPointResult face = FaceAtPoint(state, c, atMm);
  glm::dvec3 n = face.normal;
  if (!face.face.IsSet() && !face.candidates.empty())
    n = face.candidates.front().normal; // an edge: the first face there
  else if (!face.face.IsSet()) {
    if (why)
      *why = face.why;
    return false;
  }
  if (!(glm::length(n) > 1e-9)) {
    if (why)
      *why = "the face there has no normal to cut along";
    return false;
  }
  n = glm::normalize(n);
  const glm::dvec3 ref =
      std::abs(n.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
  plane.origin = atMm;
  plane.normal = n;
  plane.xDir = glm::normalize(ref - n * glm::dot(ref, n));
  return true;
}

opening::Plane PlaneIntoCutFrame(AppState& state, uint64_t on,
                                 const opening::Plane& plane) {
  const Occurrence* o =
      on != 0 && state.assembly ? state.assembly->FindById(on) : nullptr;
  if (o == nullptr)
    return plane;
  const glm::dmat4 inv = glm::inverse(OccurrenceFrame(state, *o));
  opening::Plane out;
  out.origin = glm::dvec3(inv * glm::dvec4(plane.origin, 1.0));
  out.normal = glm::normalize(glm::dvec3(inv * glm::dvec4(plane.normal, 0.0)));
  out.xDir = glm::normalize(glm::dvec3(inv * glm::dvec4(plane.xDir, 0.0)));
  return out;
}

opening::Plane PlaneFromCutFrame(AppState& state, const AssemblyCut& cut) {
  const Occurrence* o = cut.on != 0 && state.assembly
                            ? state.assembly->FindById(cut.on)
                            : nullptr;
  if (o == nullptr)
    return cut.plane;
  const glm::dmat4 m = OccurrenceFrame(state, *o);
  opening::Plane out;
  out.origin = glm::dvec3(m * glm::dvec4(cut.plane.origin, 1.0));
  out.normal =
      glm::normalize(glm::dvec3(m * glm::dvec4(cut.plane.normal, 0.0)));
  out.xDir = glm::normalize(glm::dvec3(m * glm::dvec4(cut.plane.xDir, 0.0)));
  return out;
}

} // namespace ui
