// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/InputKeys.h"

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/PrintAllowance.h"
#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDocument.h"
#include "core/fem/SimDocument.h"
#include "core/io/DrawingFingerprint.h"
#include "core/io/Serialization.h"
#include "remote/RemoteRequirements.h" // testing::AssemblyKeysTaken
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/SimRunActions.h"

#include <atomic>
#include <limits>
#include <map>
#include <utility>

namespace remote {

void HashPartExtras(inputhash::Hasher& h, const Document& doc) {
  h.U64(doc.GetTolerances().size());
  for (const Tolerance& t : doc.GetTolerances()) {
    h.U64(t.ref.featureId);
    h.Str(t.ref.name);
    h.U64(t.ref2.featureId);
    h.Str(t.ref2.name);
    h.Str(t.isoClass);
    h.F64(t.lower);
    h.F64(t.upper);
    if (t.printedPress) // v179; only when set, so others keep their hash
      h.Str("printed_press");
  }
  if (const auto& pp = doc.PrintProcess()) {
    // The rows' content (v169): a profile edited under the same name
    // changes what a printed fit is judged at.
    h.Str(printfit::Fingerprint(*pp));
  } else {
    h.Str("-");
  }
}

uint64_t PartKey(const Document& doc) {
  inputhash::Hasher h;
  h.Str("requirement-part/1");
  h.Bodies(doc.GetBodies());
  HashPartExtras(h, doc);
  return h.Digest();
}

uint64_t ContentStamp(ui::AppState& state) {
  uint64_t h = state.requirementsEdits * 1000003ull;
  for (size_t i = 0; i < state.parts.size(); i++) {
    uint64_t s = 0;
    if (const Document* d = ui::SlotDoc(state, i))
      s = d->SaveStamp() * 31 + d->InstanceId();
    else if (const AssemblyDocument* a = ui::SlotAssembly(state, i))
      s = a->SaveStamp() * 37 + 1;
    else if (const cam::JobDocument* j = ui::SlotJob(state, i))
      s = j->SaveStamp() * 41 + 2;
    h = h * 1099511628211ull ^ (s + state.parts[i].id);
  }
  // The project's values: a variable no part reads still moves a bound.
  inputhash::Hasher values;
  std::map<std::string, double> sorted(state.projectSymbols.begin(),
                                       state.projectSymbols.end());
  for (const auto& [name, v] : sorted) {
    values.Str(name);
    values.F64(v);
  }
  h ^= values.Digest();
  return h ^ static_cast<uint64_t>(state.activePart + 7);
}

namespace {

// AssemblyKey's answers for the content they were taken from
// (ContentStamp: every document's save stamp, the project's values): a
// table of requirements reads one assembly's key once per change, not once
// a row. On the FS car one key is a walk of 2000 placements and every
// body's digest; a panel of rows each taking it stalled the frame 6 s.
struct AssemblyKeyMemo {
  uint64_t stamp = ~0ull;
  std::map<std::pair<const AssemblyDocument*, uint64_t>, uint64_t> keys;
};
AssemblyKeyMemo& KeyMemo(ui::AppState& state) {
  static AssemblyKeyMemo memo;
  const uint64_t now = ContentStamp(state);
  if (memo.stamp != now) {
    memo.stamp = now;
    memo.keys.clear();
  }
  return memo;
}

std::atomic<uint64_t> g_assemblyKeysTaken{0};

uint64_t AssemblyKeyNow(ui::AppState& state, const AssemblyDocument& asmDoc) {
  g_assemblyKeysTaken++;
  inputhash::Hasher h;
  h.U64(motion::AssemblyInputKey(asmDoc, ui::PartResolverFor(state),
                                 ui::AssemblyResolverFor(state)));
  // What a fit, a seat or a fastener check reads beyond the bodies: the
  // tolerances on the placed parts' faces and how each is made.
  const auto parts = ui::PartResolverFor(state);
  for (const auto& [part, configuration] : assembly::SubtreePartConfigurations(
           asmDoc, ui::AssemblyResolverFor(state))) {
    h.U64(part);
    if (const Document* d = parts(part, configuration))
      HashPartExtras(h, *d);
  }
  // The joints are mates (docs/assemblies/README.md#joints-and-attachment),
  // in the key above with every document of the tree's.
  return h.Digest();
}

} // namespace

uint64_t AssemblyKey(ui::AppState& state, const AssemblyDocument& asmDoc) {
  AssemblyKeyMemo& memo = KeyMemo(state);
  const auto at = std::make_pair(&asmDoc, asmDoc.SaveStamp());
  if (const auto it = memo.keys.find(at); it != memo.keys.end())
    return it->second;
  const uint64_t key = AssemblyKeyNow(state, asmDoc);
  memo.keys[at] = key;
  return key;
}

uint64_t MotionStudyKey(ui::AppState& state, const AssemblyDocument& asmDoc,
                        const MotionStudy& study) {
  AssemblyKeyMemo& memo = KeyMemo(state);
  inputhash::Hasher which;
  which.Str("motion");
  which.Json(DocumentIO::MotionStudyToJson(study));
  const auto at = std::make_pair(&asmDoc, which.Digest() ^ asmDoc.SaveStamp());
  if (const auto it = memo.keys.find(at); it != memo.keys.end())
    return it->second;
  const uint64_t key = motion::InputKey(asmDoc, ui::PartResolverFor(state),
                                        ui::AssemblyResolverFor(state), study);
  memo.keys[at] = key;
  return key;
}

uint64_t JobKey(ui::AppState& state, const cam::JobDocument& job) {
  inputhash::Hasher h;
  h.Str("requirement-job/1");
  const auto parts = ui::PartResolverFor(state);
  for (const cam::JobPart& jp : job.GetParts()) {
    h.U64(jp.id);
    h.U64(jp.sourceDocId);
    h.U64(jp.configuration);
    if (const Document* d = parts(jp.sourceDocId, jp.configuration))
      h.U64(PartKey(*d));
    else
      h.U64(0);
  }
  // Each setup as it reads back: a field the loader fills in (an
  // operation's side) is written once the job has been saved, so the
  // session that built the job and one that reopened it hash the same job.
  for (const cam::Setup& s : job.GetSetups())
    h.Json(DocumentIO::CamSetupToJson(
        DocumentIO::CamSetupFromJson(DocumentIO::CamSetupToJson(s))));
  return h.Digest();
}

namespace {

// The slot of the document with stable id `id`, or -1.
int SlotOfId(const ui::AppState& state, uint64_t id) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].id == id)
      return static_cast<int>(i);
  return -1;
}

} // namespace

uint64_t DrawingKey(ui::AppState& state, const DrawingDocument& drawing) {
  inputhash::Hasher h;
  h.Str("drawing/1");
  h.Str(DocumentIO::DrawingFingerprint(drawing));
  // What each view projects: a part edited redraws the sheet.
  for (const DrawingView& v : drawing.GetViews()) {
    h.U64(v.sourceDocId);
    const int slot = SlotOfId(state, v.sourceDocId);
    const bool source =
        slot >= 0 && (state.parts[slot].kind == ui::DocKind::Part ||
                      state.parts[slot].kind == ui::DocKind::Assembly);
    h.U64(source ? DocumentKey(state, static_cast<size_t>(slot)) : 0);
  }
  return h.Digest();
}

uint64_t SimulationKey(ui::AppState& state, const fem::SimDocument& sim) {
  inputhash::Hasher h;
  h.Str("simulation/1");
  for (const fem::Study& s : sim.GetStudies()) {
    h.U64(s.id);
    h.U64(ui::SimStudyInputHash(state, sim, s.id));
  }
  return h.Digest();
}

uint64_t DocumentKey(ui::AppState& state, size_t slot) {
  switch (state.parts[slot].kind) {
  case ui::DocKind::Part:
    if (const Document* d = ui::SlotDoc(state, slot))
      return PartKey(*d);
    break;
  case ui::DocKind::Assembly:
    if (const AssemblyDocument* a = ui::SlotAssembly(state, slot))
      return AssemblyKey(state, *a);
    break;
  case ui::DocKind::Job:
    if (const cam::JobDocument* j = ui::SlotJob(state, slot))
      return JobKey(state, *j);
    break;
  case ui::DocKind::Drawing:
    if (const DrawingDocument* d = ui::SlotDrawing(state, slot))
      return DrawingKey(state, *d);
    break;
  case ui::DocKind::Simulation:
    if (const fem::SimDocument* s = ui::SlotSim(state, slot))
      return SimulationKey(state, *s);
    break;
  }
  return 0;
}

void HashVariable(inputhash::Hasher& h, const ui::AppState& state,
                  const std::string& name) {
  h.Str(name);
  const auto it = state.projectSymbols.find(name);
  h.F64(it == state.projectSymbols.end()
            ? std::numeric_limits<double>::quiet_NaN()
            : it->second);
}

uint64_t VariableKey(const ui::AppState& state, const std::string& name) {
  inputhash::Hasher h;
  h.Str("variable/1");
  HashVariable(h, state, name);
  return h.Digest();
}

uint64_t ProjectKey(ui::AppState& state) {
  inputhash::Hasher h;
  h.Str("project/1");
  // By stable id, not by tab order: a tab dragged is not a change.
  std::map<uint64_t, size_t> byId;
  for (size_t i = 0; i < state.parts.size(); i++)
    byId[state.parts[i].id] = i;
  for (const auto& [id, slot] : byId) {
    h.U64(id);
    h.U64(static_cast<uint64_t>(state.parts[slot].kind));
    h.U64(DocumentKey(state, slot));
  }
  std::map<std::string, double> sorted(state.projectSymbols.begin(),
                                       state.projectSymbols.end());
  for (const auto& [name, v] : sorted)
    HashVariable(h, state, name);
  return h.Digest();
}

namespace testing {
uint64_t AssemblyKeysTaken() { return g_assemblyKeysTaken.load(); }
} // namespace testing

} // namespace remote
