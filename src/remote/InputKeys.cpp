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
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "remote/RemoteRequirements.h" // testing::AssemblyKeysTaken
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/SimRunActions.h"

#include <algorithm>
#include <atomic>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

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
  // Datum features and frames (vNEXT): only when there are any, so a part
  // without GD&T keeps its hash.
  if (!doc.GetDatumFeatures().empty() ||
      !doc.GetGeometricTolerances().empty()) {
    h.Str("gdt");
    for (const DatumFeature& d : doc.GetDatumFeatures()) {
      h.Str(d.letter);
      h.U64(d.ref.featureId);
      h.Str(d.ref.name);
    }
    for (const GeometricTolerance& g : doc.GetGeometricTolerances()) {
      h.Str(GeoSymbolToString(g.fcf.symbol));
      h.F64(g.fcf.tolerance);
      h.U64(g.fcf.diameterZone ? 1 : 0);
      h.Str(MaterialModifierToString(g.fcf.modifier));
      for (const std::string& l : g.fcf.datums)
        h.Str(l);
      for (const ElementRef& r : g.refs) {
        h.U64(r.featureId);
        h.Str(r.name);
      }
    }
  }
  // What the whole part weighs (set_part_mass): it moves no body, so the
  // bodies' digest cannot see it; from its source, the catalogue mass it
  // reads. Only when set, so other parts keep their hash.
  if (const PartMass& pm = doc.GetPartMass(); pm.Any()) {
    h.Str("part_mass");
    h.F64(pm.massG.value_or(0.0));
    h.F64(pm.fromSource ? doc.PartSource().catalogueMassG.value_or(-1.0) : 0.0);
    h.Str(MassBasisName(pm.basis));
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
      s = a->SaveStamp() * 37 + a->InstanceId();
    else if (const cam::JobDocument* j = ui::SlotJob(state, i))
      s = j->SaveStamp() * 41 + 2;
    else if (const fem::SimDocument* sim = ui::SlotSim(state, i))
      s = sim->SaveStamp() * 43 + 3; // a study's load, mesh or settings
    else if (const DrawingDocument* dr = ui::SlotDrawing(state, i))
      s = dr->Version() * 47 + 4;
    h = h * 1099511628211ull ^ (s + state.parts[i].id);
  }
  // The project's values: a variable no part reads still moves a bound.
  inputhash::Hasher values;
  std::vector<std::pair<std::string_view, double>> sorted;
  sorted.reserve(state.projectSymbols.size());
  for (const auto& [name, v] : state.projectSymbols)
    sorted.emplace_back(name, v);
  std::sort(sorted.begin(), sorted.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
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
// By address AND InstanceId: another assembly put where a freed one stood,
// at the same save stamp, is not the freed one.
struct AssemblyKeyMemo {
  uint64_t stamp = ~0ull;
  std::map<std::tuple<const AssemblyDocument*, uint64_t, uint64_t>, uint64_t>
      keys;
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

// AssemblyKey's answers by what they read (ReadStamp), across edits: every
// mutating call hashes the reported requirements before and after it, so
// an edit anywhere took each assembly's key again -- on the FS car 60-80 ms
// a call -- though nothing under the assembly had moved.
struct ReadMemo {
  std::map<uint64_t, uint64_t> keys;
  std::deque<uint64_t> order;
};
ReadMemo& KeysByRead() {
  static ReadMemo memo;
  return memo;
}

// Which documents AssemblyKeyNow reads and how far each has been edited:
// the assembly and every one under it, every part placed in the
// configuration placed (each instance and both its counters, which only
// grow). The same stamp is the same content.
uint64_t ReadStamp(ui::AppState& state, const AssemblyDocument& asmDoc) {
  inputhash::Hasher h;
  h.U64(asmDoc.InstanceId());
  h.U64(asmDoc.Version());
  h.U64(asmDoc.SaveStamp());
  const auto parts = ui::PartResolverFor(state);
  const auto assemblies = ui::AssemblyResolverFor(state);
  for (const auto& [id, version] :
       assembly::SubtreeVersions(asmDoc, parts, assemblies)) {
    h.U64(id);
    h.U64(version);
    if (const AssemblyDocument* sub = assemblies(id)) {
      h.U64(sub->InstanceId());
      h.U64(sub->Version());
      h.U64(sub->SaveStamp());
    }
  }
  for (const auto& [part, configuration] :
       assembly::SubtreePartConfigurations(asmDoc, assemblies)) {
    h.U64(part);
    h.U64(configuration);
    const Document* d = parts(part, configuration);
    h.U64(d != nullptr ? d->InstanceId() : 0);
    h.U64(d != nullptr ? d->Version() : 0);
    h.U64(d != nullptr ? d->SaveStamp() : 0);
  }
  return h.Digest();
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
  const auto at =
      std::make_tuple(&asmDoc, asmDoc.InstanceId(), asmDoc.SaveStamp());
  if (const auto it = memo.keys.find(at); it != memo.keys.end())
    return it->second;
  ReadMemo& byRead = KeysByRead();
  const uint64_t read = ReadStamp(state, asmDoc);
  if (const auto it = byRead.keys.find(read); it != byRead.keys.end())
    return memo.keys[at] = it->second;
  const uint64_t key = AssemblyKeyNow(state, asmDoc);
  memo.keys[at] = key;
  if (byRead.keys.emplace(read, key).second) {
    byRead.order.push_back(read);
    if (byRead.order.size() > 64) {
      byRead.keys.erase(byRead.order.front());
      byRead.order.pop_front();
    }
  }
  return key;
}

uint64_t MotionStudyKey(ui::AppState& state, const AssemblyDocument& asmDoc,
                        const MotionStudy& study) {
  AssemblyKeyMemo& memo = KeyMemo(state);
  inputhash::Hasher which;
  which.Str("motion");
  which.Json(DocumentIO::MotionStudyToJson(study));
  const auto at = std::make_tuple(&asmDoc, asmDoc.InstanceId(),
                                  which.Digest() ^ asmDoc.SaveStamp());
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

namespace {

std::string JoinList(const std::vector<std::string>& items) {
  if (items.empty())
    return "(none)";
  std::string out;
  for (size_t i = 0; i < items.size(); ++i) {
    if (i > 0)
      out += ", ";
    out += items[i];
  }
  return out;
}

std::string DocCandidates(const ui::AppState& state, auto keep) {
  std::vector<std::string> out;
  for (const ui::PartSlot& ps : state.parts)
    if (keep(ps))
      out.push_back("'" + ps.name + "' (" + std::to_string(ps.id) + ")");
  return JoinList(out);
}

const char* KindLabel(ui::DocKind k) {
  return k == ui::DocKind::Assembly     ? "assembly"
         : k == ui::DocKind::Drawing    ? "drawing"
         : k == ui::DocKind::Job        ? "job"
         : k == ui::DocKind::Simulation ? "simulation"
                                        : "part";
}

} // namespace

const char* DocTypeName(const ui::AppState& state, size_t slot) {
  return KindLabel(state.parts[slot].kind);
}

bool ResolveInputRefs(ui::AppState& state, const nlohmann::json& spec,
                      std::string_view context, bool allDocsWhenEmpty,
                      ResolvedInputRefs& out, std::string& why) {
  out = {};
  why.clear();
  const std::string ctx(context);
  if (!spec.is_object()) {
    why = ctx +
          ": expected {documents?, studies?, motion_studies?, variables?}, "
          "got " +
          spec.dump();
    return false;
  }
  for (const auto& [k, v] : spec.items()) {
    (void)v;
    if (k != "documents" && k != "studies" && k != "motion_studies" &&
        k != "variables") {
      why = ctx + ": unknown key '" + k +
            "' (accepted: documents, studies, motion_studies, variables)";
      return false;
    }
  }

  const auto slotOf = [&](uint64_t id,
                          const std::string& what) -> std::optional<size_t> {
    const int s = SlotOfId(state, id);
    if (s >= 0)
      return static_cast<size_t>(s);
    why = ctx + ": " + what + " " + std::to_string(id) +
          " names no document; the project's documents (id in brackets): " +
          DocCandidates(state, [](const ui::PartSlot&) { return true; });
    return std::nullopt;
  };

  const auto studyRef = [&](const nlohmann::json& v, const char* key,
                            uint64_t& docId, nlohmann::json& which) -> bool {
    const std::string where = ctx + ": " + key;
    if (!v.is_object()) {
      why = where + " takes objects {document, study}; got " + v.dump();
      return false;
    }
    for (const auto& [k, x] : v.items()) {
      (void)x;
      if (k != "document" && k != "study") {
        why =
            where + ": unknown key '" + k + "' (a study is {document, study})";
        return false;
      }
    }
    if (!v.contains("document") || !readctx::IsWhole(v.at("document"))) {
      why = where +
            ": `document` is the stable id of a document (list_parts' `id`); "
            "got " +
            v.dump();
      return false;
    }
    if (!v.contains("study") ||
        !(readctx::IsWhole(v.at("study")) ||
          (v.at("study").is_string() &&
           !v.at("study").get<std::string>().empty()))) {
      why = where + ": `study` is a study's id or non-empty name; got " +
            v.dump();
      return false;
    }
    docId = v.at("document").get<uint64_t>();
    which = v.at("study");
    return true;
  };

  const bool none = !spec.contains("documents") && !spec.contains("studies") &&
                    !spec.contains("motion_studies") &&
                    !spec.contains("variables");
  if (spec.contains("documents")) {
    if (!spec.at("documents").is_array()) {
      why = ctx + ": `documents` must be a list of document ids";
      return false;
    }
    for (const nlohmann::json& id : spec.at("documents")) {
      if (!readctx::IsWhole(id)) {
        why = ctx + ": `documents` takes document ids (whole numbers), got " +
              id.dump();
        return false;
      }
      const auto slot = slotOf(id.get<uint64_t>(), "document");
      if (!slot)
        return false;
      out.documents.push_back(*slot);
    }
  } else if (allDocsWhenEmpty && none) {
    for (size_t i = 0; i < state.parts.size(); ++i)
      out.documents.push_back(i);
  }

  if (spec.contains("studies")) {
    if (!spec.at("studies").is_array()) {
      why = ctx + ": `studies` must be a list of {document, study}";
      return false;
    }
    for (const nlohmann::json& v : spec.at("studies")) {
      uint64_t docId = 0;
      nlohmann::json which;
      if (!studyRef(v, "studies", docId, which))
        return false;
      const auto slot = slotOf(docId, "studies: document");
      if (!slot)
        return false;
      std::vector<size_t> sims;
      if (state.parts[*slot].kind == ui::DocKind::Simulation)
        sims.push_back(*slot);
      else if (state.parts[*slot].kind == ui::DocKind::Part ||
               state.parts[*slot].kind == ui::DocKind::Assembly)
        sims = ui::SimulationSlotsFor(state, docId);
      else {
        why = ctx + ": studies: document " + std::to_string(docId) + " is a " +
              KindLabel(state.parts[*slot].kind) +
              "; a study's document is its simulation or the part or assembly "
              "it analyses: " +
              DocCandidates(state, [](const ui::PartSlot& ps) {
                return ps.kind == ui::DocKind::Simulation ||
                       ps.kind == ui::DocKind::Part ||
                       ps.kind == ui::DocKind::Assembly;
              });
        return false;
      }
      std::vector<std::string> known;
      std::optional<ResolvedFemStudy> found;
      for (size_t k : sims) {
        const fem::SimDocument* sim = ui::SlotSim(state, k);
        if (sim == nullptr)
          continue;
        for (const fem::Study& st : sim->GetStudies()) {
          known.push_back("'" + st.name + "' (" + std::to_string(st.id) + ")");
          const bool hit = which.is_string()
                               ? st.name == which.get<std::string>()
                               : st.id == which.get<uint64_t>();
          if (!hit)
            continue;
          if (found) {
            why = ctx + ": studies: more than one study of '" +
                  state.parts[*slot].name + "' answers to " + which.dump() +
                  ", so it does not say which: name its simulation as the "
                  "`document` (" +
                  DocCandidates(state,
                                [&](const ui::PartSlot& ps) {
                                  for (size_t sk : sims)
                                    if (state.parts[sk].id == ps.id)
                                      return true;
                                  return false;
                                }) +
                  ")" + (which.is_string() ? ", or pass the study's id" : "");
            return false;
          }
          found = ResolvedFemStudy{*slot, k, st.id, st.name};
        }
      }
      if (!found) {
        why = ctx + ": studies: no study " + which.dump() + " in '" +
              state.parts[*slot].name +
              "'; its studies (id in brackets): " + JoinList(known);
        return false;
      }
      out.studies.push_back(std::move(*found));
    }
  }

  if (spec.contains("motion_studies")) {
    if (!spec.at("motion_studies").is_array()) {
      why = ctx + ": `motion_studies` must be a list of {document, study}";
      return false;
    }
    for (const nlohmann::json& v : spec.at("motion_studies")) {
      uint64_t docId = 0;
      nlohmann::json which;
      if (!studyRef(v, "motion_studies", docId, which))
        return false;
      const auto slot = slotOf(docId, "motion_studies: document");
      if (!slot)
        return false;
      const AssemblyDocument* a = ui::SlotAssembly(state, *slot);
      if (state.parts[*slot].kind != ui::DocKind::Assembly || a == nullptr) {
        why = ctx + ": motion_studies: document " + std::to_string(docId) +
              " is a " + KindLabel(state.parts[*slot].kind) +
              "; motion studies live on assemblies: " +
              DocCandidates(state, [](const ui::PartSlot& ps) {
                return ps.kind == ui::DocKind::Assembly;
              });
        return false;
      }
      const MotionStudy* found = nullptr;
      std::vector<std::string> known;
      std::vector<const MotionStudy*> matches;
      for (const MotionStudy& ms : a->GetMotionStudies()) {
        known.push_back("'" + ms.name + "' (" + std::to_string(ms.id) + ")");
        if (which.is_string()) {
          if (ms.name == which.get<std::string>())
            matches.push_back(&ms);
        } else if (ms.id == which.get<uint64_t>()) {
          found = &ms;
        }
      }
      if (which.is_string()) {
        if (matches.size() == 1)
          found = matches[0];
        else if (matches.size() > 1) {
          std::vector<std::string> dup;
          for (const MotionStudy* m : matches)
            dup.push_back("'" + m->name + "' (" + std::to_string(m->id) + ")");
          why = ctx +
                ": motion_studies: more than one motion study is "
                "named " +
                which.dump() + " (" + JoinList(dup) + "): pass its id";
          return false;
        }
      }
      if (found == nullptr) {
        why = ctx + ": motion_studies: no motion study " + which.dump() +
              " in '" + state.parts[*slot].name +
              "'; its motion studies (id in brackets): " + JoinList(known);
        return false;
      }
      out.motionStudies.push_back({*slot, found->id, found->name});
    }
  }

  if (spec.contains("variables")) {
    if (!spec.at("variables").is_array()) {
      why = ctx + ": `variables` must be a list of project variable names";
      return false;
    }
    for (const nlohmann::json& v : spec.at("variables")) {
      if (!v.is_string() || v.get<std::string>().empty()) {
        why = ctx + ": `variables` takes non-empty variable names, got " +
              v.dump();
        return false;
      }
      const std::string name = v.get<std::string>();
      if (!state.projectSymbols.contains(name)) {
        std::vector<std::string> known;
        for (const Parameter& par : state.projectParameters)
          known.push_back(par.name);
        why = ctx + ": no project variable '" + name +
              "'; the project's variables: " + JoinList(known);
        return false;
      }
      out.variables.push_back(name);
    }
  }
  return true;
}

bool HashInputRefs(inputhash::Hasher& h, ui::AppState& state,
                   const ResolvedInputRefs& refs, std::string& why) {
  h.Str("inputs/1");
  h.U64(refs.documents.size());
  for (size_t slot : refs.documents) {
    h.Str("doc");
    h.Str(DocTypeName(state, slot));
    h.U64(DocumentKey(state, slot));
  }
  h.U64(refs.studies.size());
  for (const ResolvedFemStudy& f : refs.studies) {
    const fem::SimDocument* sim = ui::SlotSim(state, f.simSlot);
    const uint64_t key =
        sim ? ui::SimStudyInputHash(state, *sim, f.studyId) : 0;
    if (key == 0) {
      why = "study '" + f.name +
            "' has no input hash (a run of it would be refused)";
      return false;
    }
    h.Str("fem");
    h.U64(f.studyId);
    h.U64(key);
  }
  h.U64(refs.motionStudies.size());
  for (const ResolvedMotionStudy& m : refs.motionStudies) {
    const AssemblyDocument* a = ui::SlotAssembly(state, m.slot);
    const MotionStudy* ms = a ? a->FindMotionStudyById(m.studyId) : nullptr;
    if (!a || !ms) {
      why = "motion study '" + m.name + "' is gone";
      return false;
    }
    h.Str("motion");
    h.U64(m.studyId);
    h.U64(MotionStudyKey(state, *a, *ms));
  }
  h.U64(refs.variables.size());
  for (const std::string& name : refs.variables) {
    h.Str("var");
    HashVariable(h, state, name);
  }
  return true;
}

namespace testing {
uint64_t AssemblyKeysTaken() { return g_assemblyKeysTaken.load(); }
} // namespace testing

} // namespace remote
