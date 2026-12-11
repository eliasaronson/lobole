// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The input keys of the documents of a project: what a requirement goes
// stale by (docs/requirements/README.md) and what `input_hashes` answers
// (docs/scripting/rpc.md#input-hashes). One definition for both, so a hash
// one of them calls current the other does too.
//
// Every key here reads the model, never the session: no instance pointer,
// version counter or tab order goes in, so a project saved and reopened
// hashes as it did (which validation_revision, a session's counters, does
// not).

#include <nlohmann/json.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

class AssemblyDocument;
class Document;
class DrawingDocument;
struct MotionStudy;
namespace cam {
class JobDocument;
}
namespace fem {
class SimDocument;
}
namespace inputhash {
class Hasher;
}
namespace ui {
struct AppState;
}

namespace remote {

// What a fit or a seat reads of a part beyond its bodies: its tolerances
// and the print process it is made by.
void HashPartExtras(inputhash::Hasher& h, const Document& doc);

// A part's bodies (exact B-Rep, names, materials) and its extras.
uint64_t PartKey(const Document& doc);

// An assembly's: motion::AssemblyInputKey (every occurrence and placement,
// mate, relation and configuration, through every sub-assembly, and every
// placed part's bodies) and each placed part's extras. Memoised on
// ContentStamp, so a table of rows takes it once per change.
uint64_t AssemblyKey(ui::AppState& state, const AssemblyDocument& asmDoc);

// A motion study's: motion::InputKey, as a run takes it, through the same
// memo.
uint64_t MotionStudyKey(ui::AppState& state, const AssemblyDocument& asmDoc,
                        const MotionStudy& study);

// A CAM job's: each part it machines (its PartKey) and each setup as it
// reads back.
uint64_t JobKey(ui::AppState& state, const cam::JobDocument& job);

// A drawing's: its sheet, views, dimensions and notes as saved, and the key
// of every document a view shows.
uint64_t DrawingKey(ui::AppState& state, const DrawingDocument& drawing);

// A simulation's: each study's input hash as a run computes it
// (ui::SimStudyInputHash; 0 for a study a run would refuse) with its id.
uint64_t SimulationKey(ui::AppState& state, const fem::SimDocument& sim);

// The key of the document in slot `slot`, by its kind; 0 when the slot
// holds nothing.
uint64_t DocumentKey(ui::AppState& state, size_t slot);

// A project variable: its name and its value (NaN when there is none).
void HashVariable(inputhash::Hasher& h, const ui::AppState& state,
                  const std::string& name);
uint64_t VariableKey(const ui::AppState& state, const std::string& name);

// The whole project: every document's key with its stable id, and every
// project variable's.
uint64_t ProjectKey(ui::AppState& state);

// Resolved references of an `inputs` / `input_hashes` spec:
// `{documents?, studies?, motion_studies?, variables?}`. Shared by
// `input_hashes` and `reported` requirements so both resolve and hash the
// same vocabulary identically.
struct ResolvedFemStudy {
  size_t subjectSlot = 0;
  size_t simSlot = 0;
  uint64_t studyId = 0;
  std::string name;
};
struct ResolvedMotionStudy {
  size_t slot = 0;
  uint64_t studyId = 0;
  std::string name;
};
struct ResolvedInputRefs {
  std::vector<size_t> documents;
  std::vector<ResolvedFemStudy> studies;
  std::vector<ResolvedMotionStudy> motionStudies;
  std::vector<std::string> variables;
};

// Validates and resolves `spec` (`{documents?, studies?, motion_studies?,
// variables?}`) against `state`. Returns false and populates `why` (prefixed
// with `context`) when any entry is malformed or missing. When
// `allDocsWhenEmpty` is true and none of the four keys appear, includes every
// slot in `state.parts`.
bool ResolveInputRefs(ui::AppState& state, const nlohmann::json& spec,
                      std::string_view context, bool allDocsWhenEmpty,
                      ResolvedInputRefs& out, std::string& why);

// Hashes resolved references into `h`. Returns false and populates `why` if a
// resolved FEM study has input hash 0 (a run of it would be refused).
bool HashInputRefs(inputhash::Hasher& h, ui::AppState& state,
                   const ResolvedInputRefs& refs, std::string& why);

// Human document type label ("part", "assembly", "drawing", "job",
// "simulation") for slot `slot`.
const char* DocTypeName(const ui::AppState& state, size_t slot);

// The dirty-free sum the requirements panel caches its rows on, and the
// assembly keys' memo is cleared by: every document's save stamp, the
// requirements' own edits and the project's values. A session stamp, never
// a key.
uint64_t ContentStamp(ui::AppState& state);

} // namespace remote
