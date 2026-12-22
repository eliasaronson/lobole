// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Attachment.h"
#include "ui/AppState.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

// Joints and the attachment check in the app
// (docs/assemblies/README.md#joints-and-attachment).
//
// The joint session is the bearing session's shape: a tool window that opens
// asking for its picks -- a face on each of two occurrences -- with the kind
// as buttons and Add refused while the faces are apart.
namespace ui {

// The check on the active assembly (attach::Check over its flattened
// leaves), here and now, recorded for the panel's floating marks. Throws
// what Check throws: an unknown reference, or a ground `fixed` cannot
// settle. What a `batch` and the tests call; everything else runs it as a
// job (StartAttachmentJob).
attach::Report CheckActiveAttachment(AppState& state,
                                     const std::vector<attach::LeafRef>& ground,
                                     const std::vector<attach::LeafRef>& only);

// The check prepared on the frame for a worker: the active assembly's
// leaves with deep copies of their bodies (attach::Prepare), through the
// one cache every check shares, and the assembly's version then. Throws
// what Prepare throws (an unknown reference): a refused check starts no
// job.
struct AttachmentRun {
  std::shared_ptr<const attach::Input> input;
  uint64_t version = 0; // the assembly's, when prepared
};
AttachmentRun
PrepareActiveAttachment(AppState& state,
                        const std::vector<attach::LeafRef>& ground,
                        const std::vector<attach::LeafRef>& only);
// The same for any assembly of the project, in front or not, over `leaves`,
// its flattened tree. `asms` finds the assemblies below it; null is the
// project's own.
AttachmentRun
PrepareAttachment(AppState& state, const AssemblyDocument& top,
                  const std::vector<assembly::FlatInstance>& leaves,
                  const std::vector<attach::LeafRef>& ground,
                  const std::vector<attach::LeafRef>& only,
                  const assembly::AssemblyResolver& asms = nullptr);

// The check as a cancellable `attachment` job
// (docs/ui/long-operations.md#the-attachment-check): attach::Run on a
// worker, `done` on the main thread with the report, or the refusal
// (`error`; "cancelled" when it was). The marks are recorded for the
// version prepared before `done` is called. Returns the job's id.
using AttachmentDone = std::function<void(
    AppState&, const attach::Report* report, const std::string& error)>;
uint64_t StartAttachmentJob(AppState& state, AttachmentRun run,
                            AttachmentDone done);

// The panel's button: the check with the default ground, as a job; its
// refusal (when the ground is not one piece) kept as the summary rather
// than thrown. Nothing while one runs.
void RunAttachmentCheck(AppState& state);

// Lets go of what the checks kept (their bodies' copies, sources and
// answers): a project closing
// (docs/architecture.md#a-closed-project-is-let-go).
void ForgetAttachmentChecks();

// The marks the last check left are for the assembly as it was then.
[[nodiscard]] bool AttachmentMarksCurrent(const AppState& state);

// The weld and braze pieces of the active assembly, as leaf paths: what the
// BOM lists as weldments.
std::vector<std::vector<std::string>> ActiveWeldments(AppState& state);

// Joining two parts WHERE THEY TOUCH, with no face picked on a side: the
// face pairs attach::TouchingFaces finds between the two sides' parts (a
// face given on a side keeps the pairs on it, followed through later
// modifications). One pair, or one with most of the contact (four times the
// next's area), is chosen; `all` chooses each; several alike are refused
// with `alike` set, listing them in `why`. add_mate {joint} without a face and
// the Joint tool's "Where they touch" mode are this
// (docs/assemblies/README.md#joints-and-attachment).
struct TouchingPlan {
  std::vector<attach::Touching::Pair> chosen; // empty when refused
  std::string why;    // the refusal, without a caller's prefix
  bool alike = false; // refused for several pairs alike (`all` would join)
  size_t pairs = 0;   // the touching pairs found (on the faces given)
  std::string aPath, bPath;
  // no pair faces each other, but these meet (attach::Touching::Crossing)
  std::vector<attach::Touching::Crossing> crossings;
};
TouchingPlan PlanJointWhereTouching(AppState& state, const Mate& asked,
                                    bool all);
// The plan's joint mates added, one undo step: `asked` with each chosen
// pair's faces, each AddJointMates'. Returns their ids, or empty with `why`.
std::vector<uint64_t> AddJointsWhereTouching(AppState& state, const Mate& asked,
                                             const TouchingPlan& plan,
                                             std::string* why = nullptr);
// Joint mates added (docs/assemblies/README.md#joints-and-attachment), one
// undo step and one solve: each `asked` (a mate with a joint and a face on
// each side) checked -- its sides in two top-level placements, its type one
// its kind may take -- and its pose derived from where the parts stand, so
// adding it moves nothing. The caller has checked its faces touch (the gap
// costs a flatten). Refused whole, with `why`, when one is refused.
// Returns their ids.
std::vector<uint64_t> AddJointMates(AppState& state, std::vector<Mate> asked,
                                    std::string* why);
// Why a mate cannot join `a` and `b` of the active assembly, or "": two
// sides in one top-level placement can place nothing there, and are
// authored in the sub-assembly's own document
// (docs/assemblies/README.md#joints-and-attachment).
std::string SamePlacementRefusal(const AppState& state, const Connector& a,
                                 const Connector& b);
// "a 3 'face2' with b 7 'face5' (about 120 mm2 in contact)".
std::string TouchingPairText(const attach::Touching::Pair& pair);

// Resolves `atMm` (assembly coordinates) on `connector`'s leaf part (through
// inner_path) to the named face within attach::kJointTouchMm, with its print
// when the part is an Import. Several faces touching `atMm` (an edge, a
// corner) are disambiguated by `toward` (world direction), else refused naming
// them while keeping `candidates` so a joint mate can pick the face opposing
// the other side. No face within reach is refused naming the nearest named
// face and its distance.
struct FaceAtPointResult {
  ElementRef face;
  std::optional<sketch::ElementPrint> print;
  glm::dvec3 normal{0.0};
  std::string why;
  struct Candidate {
    ElementRef face;
    std::optional<sketch::ElementPrint> print;
    glm::dvec3 normal{0.0};
    double distanceMm = 0.0;
  };
  std::vector<Candidate> candidates;
};
FaceAtPointResult
FaceAtPoint(AppState& state, const Connector& connector, const glm::dvec3& atMm,
            const std::optional<glm::dvec3>& toward = std::nullopt);

// Resolves `at_mm` (and optional `toward`) on either or both sides of a joint
// mate, disambiguating edge/corner hits by facing the other side's face or
// point when `toward` is omitted. Throws std::runtime_error on refusal.
void ResolveJointPointConnectors(AppState& state, Mate& mate,
                                 const std::optional<glm::dvec3>& atA,
                                 const std::optional<glm::dvec3>& towardA,
                                 const std::optional<glm::dvec3>& atB,
                                 const std::optional<glm::dvec3>& towardB,
                                 const char* caller = "add_mate {joint}");

// A prepared set-joining plan for the Joint tool and add_mate {joint, a:
// [...]}.
struct JointToolSetPlan {
  attach::JoinPlan plan;
  std::vector<std::string> samePlacementDocs;
  std::string refusal;
};

struct JoinSetsRun {
  std::shared_ptr<const attach::JoinInput> input;
  std::map<uint64_t, std::string> asmNames;
  // The documents as they were flattened (ProjectStamp): the plan names
  // leaves by their place in that flattening, so it lands on nothing else.
  uint64_t stamp = 0;
};
JoinSetsRun PrepareActiveJoinSets(AppState& state,
                                  const std::vector<attach::LeafRef>& a,
                                  const std::vector<attach::LeafRef>& b,
                                  bool all, bool perBody);
using JoinSetsDone = std::function<void(
    AppState&, const attach::JoinPlan* plan,
    const std::map<uint64_t, std::string>& asmNames, const std::string& error)>;
// `done` gets a null plan and kJoinSetsOvertaken when the documents moved on
// while the job ran (docs/ui/long-operations.md#a-landing-that-was-overtaken).
uint64_t StartJoinSetsJob(AppState& state, JoinSetsRun run, JoinSetsDone done);
inline constexpr const char* kJoinSetsOvertaken =
    "add_mate {joint}: the assembly or a part changed while the touching "
    "faces were found off the frame, so nothing was joined: ask again";

// Refusal naming the sub-assembly document(s) when pairs lie in one
// placement, or empty.
std::string SamePlacementSetRefusal(
    const AppState& state,
    const std::vector<attach::JoinPlanSamePlacement>& same,
    const std::map<uint64_t, std::string>* asmNames = nullptr);

// Adds joint mates from a set-joining plan in one undo step and one solve.
std::vector<uint64_t> AddJointsFromPlan(AppState& state,
                                        const Mate& templateMate,
                                        const attach::JoinPlan& plan,
                                        bool includeAlike = false,
                                        std::string* why = nullptr);

void OpenJointTool(AppState& state);
void CloseJointTool(AppState& state);
void ArmJointFace(AppState& state, bool second);
// Routed from SlotPickClicked for kJointToolSlot.
void JointFacePicked(AppState& state, const SelectionItem& item);
// Adds the picked joint; false (with tool.why set) when it is refused.
// Where they touch, `all` joins each pair of several alike.
bool AddJointFromTool(AppState& state, bool all = false);
void DrawJointToolWindow(AppState& state);

} // namespace ui
