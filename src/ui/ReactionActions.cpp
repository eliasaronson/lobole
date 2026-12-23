// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ReactionActions.h"

#include "core/InputHash.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/fem/SimDocument.h"
#include "core/io/Serialization.h"
#include "remote/InputKeys.h"
#include "render/Camera.h"
#include "ui/AppActionsInternal.h" // SlotSim
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/ViewportHandleDraw.h" // AppendHandleArrow

#include <map>
#include <tuple>
#include <variant>

namespace ui {

namespace {

// Solved cases, by what they read; emptied when the project's content
// moves (as the assembly keys' memo is, remote/InputKeys.cpp).
struct CaseMemo {
  uint64_t stamp = ~0ull;
  using Key = std::tuple<const AssemblyDocument*, uint64_t, uint64_t>;
  std::map<Key, std::variant<std::shared_ptr<const reactions::SolvedCase>,
                             std::string>>
      solved;
  // A request's whole run solved, which every worst case on it reads: by
  // the assembly and what the request and the run are.
  using RunKey = std::pair<const AssemblyDocument*, uint64_t>;
  std::map<RunKey, std::variant<std::shared_ptr<const reactions::RunSolve>,
                                std::string>>
      runs;
};

CaseMemo& Memo(AppState& state) {
  static CaseMemo memo;
  const uint64_t now = remote::ContentStamp(state);
  if (memo.stamp != now) {
    memo.stamp = now;
    memo.solved.clear();
    memo.runs.clear();
  }
  return memo;
}

// The run `run` of the case's study solved for its request, shared by the
// cases that ask the same: null with `why` when it is refused.
std::shared_ptr<const reactions::RunSolve>
SolvedRun(AppState& state, const AssemblyDocument& asmDoc,
          const AssemblyDocument& under, const ReactionCase& c,
          const motion::Result& run, const assembly::AssemblyMass* mass,
          std::string* why) {
  inputhash::Hasher which;
  which.Json(reactions::RequestJson(c.request));
  which.U64(c.motionStudy);
  which.U64(reactions::CaseConfiguration(asmDoc, c));
  which.U64(run.inputHash);
  CaseMemo& memo = Memo(state);
  const CaseMemo::RunKey key{&asmDoc, which.Digest()};
  auto it = memo.runs.find(key);
  if (it == memo.runs.end()) {
    try {
      const reactions::Prepared prep =
          reactions::Prepare(under, PartResolverFor(state),
                             AssemblyResolverFor(state), c.request, mass);
      it = memo.runs
               .emplace(key, std::make_shared<const reactions::RunSolve>(
                                 reactions::SolveRun(prep, run)))
               .first;
    } catch (const std::exception& e) {
      it = memo.runs.emplace(key, std::string(e.what())).first;
    }
  }
  if (const auto* s =
          std::get_if<std::shared_ptr<const reactions::RunSolve>>(&it->second))
    return *s;
  if (why != nullptr)
    *why = std::get<std::string>(it->second);
  return nullptr;
}

} // namespace

const motion::Result* CurrentMotionRun(AppState& state,
                                       const AssemblyDocument& asmDoc,
                                       uint64_t studyId) {
  const MotionStudy* study = asmDoc.FindMotionStudyById(studyId);
  if (study == nullptr)
    return nullptr;
  const std::shared_ptr<const motion::Result> run =
      asmDoc.MotionResult(studyId);
  if (!run || run->inputHash == 0 ||
      run->inputHash != remote::MotionStudyKey(state, asmDoc, *study))
    return nullptr;
  return run.get();
}

std::shared_ptr<const reactions::SolvedCase>
SolvedReactionCase(AppState& state, const AssemblyDocument& asmDoc,
                   const ReactionCase& c, std::string* why) {
  const motion::Result* run =
      c.motionStudy != 0 ? CurrentMotionRun(state, asmDoc, c.motionStudy)
                         : nullptr;
  inputhash::Hasher which;
  which.Json(DocumentIO::ReactionCaseToJson(c));
  which.U64(reactions::CaseConfiguration(asmDoc, c));
  which.U64(run != nullptr ? run->inputHash : 0);
  CaseMemo& memo = Memo(state);
  const CaseMemo::Key key{&asmDoc, c.id, which.Digest()};
  auto it = memo.solved.find(key);
  if (it == memo.solved.end()) {
    try {
      // The assembly as the case's configuration has it: the document
      // itself when that is the active one
      // (docs/assemblies/README.md#a-cases-configuration).
      const std::unique_ptr<AssemblyDocument> copy =
          reactions::UnderConfiguration(
              asmDoc, reactions::CaseConfiguration(asmDoc, c),
              PartResolverFor(state), AssemblyResolverFor(state),
              c.motionStudy == 0);
      const AssemblyDocument& under = copy ? *copy : asmDoc;
      std::optional<assembly::AssemblyMass> mass;
      if (reactions::NeedsMass(c.request))
        mass = assembly::MassProperties(under, PartResolverFor(state),
                                        AssemblyResolverFor(state),
                                        LaidUpResolverFor(state));
      // A worst case reads the whole run, solved once for every case on
      // the same request; the case itself still refuses what it refuses.
      std::shared_ptr<const reactions::RunSolve> all;
      if (c.worst && run != nullptr &&
          asmDoc.FindMotionStudyById(c.motionStudy) != nullptr) {
        reactions::CheckSpeed(c.request, asmDoc,
                              asmDoc.FindMotionStudyById(c.motionStudy));
        std::string err;
        all = SolvedRun(state, asmDoc, under, c, *run, mass ? &*mass : nullptr,
                        &err);
        if (!all)
          throw std::runtime_error(err);
      }
      auto solved =
          std::make_shared<const reactions::SolvedCase>(reactions::SolveCase(
              under, PartResolverFor(state), AssemblyResolverFor(state), c,
              mass ? &*mass : nullptr, run, all.get()));
      it = memo.solved.emplace(key, std::move(solved)).first;
    } catch (const std::exception& e) {
      it = memo.solved.emplace(key, std::string(e.what())).first;
    }
  }
  if (const auto* s = std::get_if<std::shared_ptr<const reactions::SolvedCase>>(
          &it->second))
    return *s;
  if (why != nullptr)
    *why = std::get<std::string>(it->second);
  return nullptr;
}

fem::ReactionOnPart ReactionOnPartFor(AppState& state,
                                      const fem::Load::ReactionRef& ref,
                                      uint64_t partId) {
  fem::ReactionOnPart out;
  const AssemblyDocument* asmDoc = AssemblyDocById(state, ref.assembly);
  if (asmDoc == nullptr) {
    out.error = "the assembly it reads (tab " + std::to_string(ref.assembly) +
                ") is gone";
    return out;
  }
  const ReactionCase* c = asmDoc->FindReactionCaseById(ref.reactionCase);
  if (c == nullptr) {
    out.error = "the assembly has no reaction case " +
                std::to_string(ref.reactionCase) + " (list_reaction_cases)";
    return out;
  }
  out.caseName = c->name;
  const Mate* mate = asmDoc->FindMateById(ref.mate);
  if (mate == nullptr) {
    out.error = "the assembly has no mate " + std::to_string(ref.mate);
    return out;
  }
  out.mateName = mate->name;
  const auto places = [&](const Connector& side) {
    const Occurrence* o = asmDoc->FindById(side.occurrenceId);
    return o != nullptr && o->refKind == OccurrenceRef::Part &&
           o->partId == partId && side.innerPath.empty();
  };
  const bool onA = places(mate->a), onB = places(mate->b);
  if (ref.side == 'a' || ref.side == 'b') {
    if (!(ref.side == 'a' ? onA : onB)) {
      out.error = std::string("mate '") + mate->name + "'s side " + ref.side +
                  " does not place the study's part";
      return out;
    }
    out.side = ref.side;
  } else if (onA && onB) {
    out.error = "mate '" + mate->name +
                "' joins two placements of the study's part: name the "
                "`side` (a or b) it loads";
    return out;
  } else if (!onA && !onB) {
    out.error = "mate '" + mate->name +
                "' does not touch the study's part: a mate_reaction load "
                "goes on a study of a part the mate joins";
    return out;
  } else {
    out.side = onA ? 'a' : 'b';
  }
  std::string why;
  const auto solved = SolvedReactionCase(state, *asmDoc, *c, &why);
  if (!solved) {
    out.error = "reaction case '" + c->name + "' does not solve: " + why;
    return out;
  }
  const int k = reactions::JointOf(*solved, mate->id);
  if (k < 0) {
    out.error = "mate '" + mate->name +
                "' carries nothing the statics can know (suppressed, or "
                "between two fixed occurrences)";
    return out;
  }
  const reactions::InPart in =
      reactions::OnSide(*solved, static_cast<size_t>(k), out.side == 'a');
  out.pointMm = in.pointMm;
  out.forceN = in.forceN;
  out.momentNmm = in.momentNmm;
  const ConnectorAnchor& anchor = (out.side == 'a' ? mate->a : mate->b).anchor;
  if (!anchor.origin && anchor.frameId == 0 && anchor.patternId == 0)
    out.face = anchor.face;
  return out;
}

std::vector<std::string> ReactionCaseReaders(AppState& state, uint64_t caseId) {
  std::vector<std::string> out;
  if (!state.assembly)
    return out;
  uint64_t asmId = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (SlotAssembly(state, i) == state.assembly.get())
      asmId = state.parts[i].id;
  for (size_t i = 0; i < state.parts.size(); i++) {
    const fem::SimDocument* sim = SlotSim(state, i);
    if (sim == nullptr)
      continue;
    for (const fem::Study& st : sim->GetStudies())
      for (const fem::Load& l : st.loads)
        if (l.type == fem::LoadType::MateReaction &&
            l.reaction.assembly == asmId && l.reaction.reactionCase == caseId) {
          out.push_back(state.parts[i].name + " / " + st.name);
          break;
        }
  }
  return out;
}

namespace {
struct Shown {
  const AssemblyDocument* in = nullptr;
  uint64_t id = 0;
};
Shown g_shown;
} // namespace

uint64_t ShownReactionCase(const AppState& state) {
  if (!state.assembly || g_shown.in != state.assembly.get() ||
      state.assembly->FindReactionCaseById(g_shown.id) == nullptr)
    return 0;
  return g_shown.id;
}

void ShowReactionCase(AppState& state, uint64_t caseId) {
  g_shown = {state.assembly.get(), state.assembly ? caseId : 0};
}

size_t AppendReactionCaseArrows(AppState& state, std::vector<PrimVertex>& out) {
  const uint64_t id = ShownReactionCase(state);
  if (id == 0)
    return 0;
  const AssemblyDocument& asmDoc = *state.assembly;
  const ReactionCase* c = asmDoc.FindReactionCaseById(id);
  std::string why;
  const auto solved = SolvedReactionCase(state, asmDoc, *c, &why);
  if (!solved)
    return 0;
  double largest = 0.0;
  for (const reactions::JointReaction& r : solved->solution.joints)
    largest = std::max(largest, glm::length(r.forceN));
  if (!(largest > 0.0))
    return 0;
  const float reach =
      state.camera ? 0.12f * state.camera->ViewDistance() : 20.0f;
  // Teal where the split is the statics' own, amber where it is the
  // least-norm share of an indeterminate one.
  const glm::vec4 known(0.25f, 0.80f, 0.78f, 1.0f);
  const glm::vec4 shared(0.98f, 0.70f, 0.20f, 1.0f);
  size_t drawn = 0;
  for (size_t k = 0; k < solved->problem.joints.size(); k++) {
    const reactions::JointReaction& r = solved->solution.joints[k];
    const double f = glm::length(r.forceN);
    if (!(f > 1e-9 * largest))
      continue;
    const float len =
        std::max(reach * static_cast<float>(f / largest), 0.08f * reach);
    AppendHandleArrow(glm::vec3(solved->problem.joints[k].pointMm),
                      glm::vec3(r.forceN / f), len,
                      r.indeterminate ? shared : known, out);
    drawn++;
  }
  return drawn;
}

} // namespace ui
