// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A beam study of a part (docs/simulation/README.md#beam-studies): its tube
// members read into a fem::beam frame model, the study's point supports and
// loads resolved onto it, every case solved on one factor. The run's whole
// answer is kept on the StudyRuntime (`beam`), which the results, the
// probes and the drawing on the tubes read.

#include "core/Expression.h"
#include "core/fem/FemBeam.h"
#include "core/fem/FemSolveOptions.h"
#include "core/fem/FemStudy.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class Document;

#include "core/fem/FemCheck.h" // StudyProblem

namespace fem {
struct StudyRuntime;
}

namespace fem::beam {

struct StudyRun {
  FrameModel model;
  Solution solution;
  // Per solved case, in the study's order: its name ("" when the study has
  // no cases) and the couples in it, for a torsional stiffness.
  struct Couple {
    uint64_t id = 0;
    glm::dvec3 origin{0.0}, axis{0.0};
    double torqueNmm = 0.0;
    std::vector<int> nodes;
  };
  std::vector<std::vector<Couple>> couples;
  // Per solved case, what it allows its members.
  std::vector<CaseLimits> limits;
  // Per load (by id): the nodes it acts at, in its points' order.
  std::vector<std::pair<uint64_t, std::vector<int>>> loadNodes;
  // The study's yield when it states its own material (else each
  // member's), for the receipt.
  std::string material;
  // Solved on CalculiX: the in-house solve of the same model beside it, as
  // a solid study's agreement is reported (relative differences of the
  // peak displacement and the peak combined stress over every case).
  struct Agreement {
    bool compared = false;
    double displacementRel = 0.0, combinedRel = 0.0;
  } agreement;
};

// What a beam study is solved from once its part is read: the study with its
// expressions evaluated, and the part's members, each with its material. It
// holds no document, so a search solves it on a worker, over sizes of its
// own (docs/simulation/README.md#sizing-the-members).
struct StudyInputs {
  Study study;
  PartMembers part;
};
bool GatherStudyInputs(const Document& doc, const Study& study,
                       StudyInputs& out, std::string* error);
bool RunBeamStudy(const StudyInputs& in, StudyRuntime& rt, std::string* error,
                  const SolveOptions& options = SolveOptions{});

// Solves beam study `study` on part `doc`, filling `rt` (its peaks, its
// case names, `solver`, and `beam`). On CalculiX when `options.calculix`
// is set (docs/simulation/README.md#a-beam-study-on-calculix). False with
// the reason.
bool RunBeamStudy(const Document& doc, const Study& study, StudyRuntime& rt,
                  std::string* error,
                  const SolveOptions& options = SolveOptions{});

// What a run of beam study `study` would refuse, before it runs: a load
// that is not a beam study's or not anchored, a frame with no members or a
// point too far from it, no support, a free rigid motion.
std::vector<StudyProblem> CheckBeamStudy(const Document& doc,
                                         const Study& study);

// The node of the model nearest `p`, and how far it is.
int NearestNode(const FrameModel& model, const glm::dvec3& p,
                double* distance = nullptr);

// A `study_result` quantity read off the member rows: the row key it is, its
// unit, whether the least of them is the worst, and whether it names one
// member (else it is the worst over them all).
struct MemberQuantity {
  const char* name;
  const char* rowKey;
  const char* unit;
  bool least = false;
  bool ofMember = true;
};
// Null for a quantity that is not one.
const MemberQuantity* MemberQuantityOf(const std::string& quantity);
// Every quantity a beam study answers, as a refusal lists them.
std::string BeamQuantityList();
bool IsBeamQuantity(const std::string& quantity);

struct BeamQuantityReading {
  double value = 0.0;
  std::string unit;
  nlohmann::json detail = nlohmann::json::object();
};

// One case's readings of a member quantity; no value where the member has
// none (a bent member's buckling, a material with no yield).
struct MemberReadings {
  std::string caseName;
  struct Row {
    std::string member;
    std::optional<double> value;
    bool compressed = false;
  };
  std::vector<Row> rows;
};
// The worst of them over the cases, of `member` or of every member when it
// is "". The members nothing could judge are named in the detail
// (`not_judged`); one asked for by name, or every one, is refused.
BeamQuantityReading WorstOverMembers(const MemberQuantity& q,
                                     const std::string& member,
                                     const std::vector<MemberReadings>& cases);

// Reads a `study_result` requirement quantity (BeamQuantityList) from a
// solved beam study, evaluating any expression in `at` against `symbols`.
// Throws on an unknown quantity, missing load case, missing member or
// missing stiffness/yield.
BeamQuantityReading ReadStudyQuantity(const Study& study,
                                      const StudyRuntime& rt,
                                      const nlohmann::json& measure,
                                      const SymbolTable& symbols);

} // namespace fem::beam
