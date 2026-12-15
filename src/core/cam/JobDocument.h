// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/InstanceIds.h"
#include "core/cam/CamJob.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// A JOB: what is in the vise, and how it gets cut
// (docs/cam/README.md#the-model).
//
// A job is a project document, the third of a shape `AssemblyDocument` and
// `DrawingDocument` already have: it references parts by their stable
// project-document id and owns no geometry of its own. An assembly says where
// parts sit in a product; a drawing says how a part is documented; a job says
// how it is MADE.
//
// It exists because a `cam::Setup` used to live in `Document::m_camSetups`,
// which made every job about exactly one part. Four brackets out of one sheet
// of ply -- the most ordinary job a router does -- was inexpressible.
namespace cam {

// One part this job cuts. `sourceDocId` is the same contract as
// `DrawingView::sourceDocId`: a reference, never a copy, so a model edit
// reaches the job instead of orphaning it. `id` is local to the job and is
// what an operation's target names -- two parts in one job can easily own the
// same feature id, so the ElementRef alone is not an answer.
struct JobPart {
  uint64_t id = 0;
  uint64_t sourceDocId = 0;
  // Display only; the source document owns the name. Kept so a job whose
  // source has been deleted can still say what is missing rather than
  // printing a number.
  std::string name;
  // Which configuration of the source this job cuts (v135); 0 = whatever it
  // has active. A blank of pawns and one of rooks are one part in two
  // configurations, not two Derived copies of it.
  uint64_t configuration = 0;
};

// An owner whose expressions do not stand after an evaluation: its label
// ("tool T3", "operation 'Pocket'") and why. Derived, never saved.
struct JobExprProblem {
  std::string owner;
  std::string error;
};

class JobDocument {
public:
  const std::vector<JobPart>& GetParts() const { return m_parts; }
  std::vector<JobPart>& GetParts() { return m_parts; }
  size_t PartCount() const { return m_parts.size(); }

  // Appends a part, assigning a fresh stable id (returned). A source document
  // may appear more than once -- that is two differently-fixtured takes on
  // one part, and refusing it here would be a guess about the job.
  uint64_t AddPart(uint64_t sourceDocId, const std::string& name);
  bool RemovePart(uint64_t id);
  JobPart* FindPart(uint64_t id);
  const JobPart* FindPart(uint64_t id) const;

  const std::vector<Setup>& GetSetups() const { return m_setups; }
  std::vector<Setup>& GetSetups() { return m_setups; }
  size_t SetupCount() const { return m_setups.size(); }

  Setup& AddSetup(const std::string& name = "");
  bool RemoveSetup(uint64_t id);
  Setup* FindSetup(uint64_t id);
  const Setup* FindSetup(uint64_t id) const;

  // One never-reused counter for parts, setups and operations alike (the
  // AssemblyDocument rule: an id names a thing unambiguously across the file).
  uint64_t AllocateId() { return m_nextId++; }
  // Loader hook: pin the counter past the highest restored id.
  void EnsureNextIdAtLeast(uint64_t next) {
    if (next > m_nextId)
      m_nextId = next;
  }
  uint64_t NextId() const { return m_nextId; }

  // Monotonic change counter (the Document/DrawingDocument pattern).
  uint64_t Version() const { return m_version; }
  void BumpVersion() { m_version++; }

  // Whether the job has changed since it was saved (Document::SaveStamp for
  // a job). Version() is only a cache key here — most edits move no body and
  // do not bump it — so an edit counts through MarkEdited, which
  // ui::MarkJobEdited and every JobUndoGuard that records a step call.
  uint64_t SaveStamp() const { return m_version + m_edits; }
  void MarkEdited() { ++m_edits; }

  // Which job this is, and the version a reader is told: as
  // AssemblyDocument::InstanceId and Revision (the revision guard,
  // docs/scripting/rpc.md#the-revision-guard).
  uint64_t InstanceId() const { return m_instanceId; }
  uint64_t Revision() const {
    const uint64_t s = SaveStamp();
    return s == m_restoredAt ? m_restoredAs : s;
  }
  void RestoredTo(uint64_t revision) {
    m_restoredAt = SaveStamp();
    m_restoredAs = revision;
  }

  // Every number that takes an expression of the project's variables
  // (docs/cam/README.md#numbers-that-are-expressions), with its owner
  // ("tool T3 in setup 'Top'") and its path in the job's JSON
  // ("cam/0/tools/2/diameter"). Evaluation, rename and the delete refusal
  // walk it.
  void VisitExprs(const std::function<void(const std::string& owner,
                                           const ExprSlot&)>& visit);
  const std::vector<JobExprProblem>& ExprProblems() const {
    return m_exprProblems;
  }
  void SetExprProblems(std::vector<JobExprProblem> p) {
    m_exprProblems = std::move(p);
  }

private:
  uint64_t m_edits = 0;
  std::vector<JobPart> m_parts;
  std::vector<Setup> m_setups;
  uint64_t m_nextId = 1;
  uint64_t m_version = 0;
  uint64_t m_instanceId = NextDocumentInstanceId();
  uint64_t m_restoredAt = 0;
  uint64_t m_restoredAs = 0;
  std::vector<JobExprProblem> m_exprProblems;
};

// One setup's numbers that take an expression, as JobDocument::VisitExprs
// hands them out, with paths relative to the setup's JSON ("tools/2/diameter"):
// what the setup's writer and reader walk to put each text beside its number.
void VisitSetupExprs(Setup& setup,
                     const std::function<void(const std::string& owner,
                                              const ExprSlot&)>& visit);

// Evaluates every bound number over `symbols` (the project's variables). An
// owner whose texts do not evaluate, or whose values cannot stand (a tool
// diameter not above 0, a count below what it counts), keeps its last good
// values and is listed in ExprProblems(). True when a value or the problems
// changed: the caller marks the job edited, so its toolpaths go stale.
bool EvaluateJobExprs(JobDocument& doc, const SymbolTable& symbols);

} // namespace cam
