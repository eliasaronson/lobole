// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/DerivedActions.h"
#include "ui/DrawingActions.h" // ConfiguredPartDocument

#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Attachment.h" // kJointTouchMm
#include "core/Command.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MotionSweep.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "ui/AssemblyActions.h"
#include "ui/MotionActions.h"
#include "ui/PreviewFeature.h"
#include "ui/SketchInteraction.h" // BeginPreparedSketch
#include "ui/VariableActions.h"   // SolveAssembliesPlacing

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>

namespace ui {

namespace {

// How far from parallel a face may be and still be the one a neighbour's
// pattern is copied onto from where it stands.
constexpr double kPatternParallelDeg = 0.5;

uint64_t ActiveSlotId(const AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[state.activePart].id
             : 0;
}

std::string SlotName(const AppState& state, uint64_t slotId) {
  for (const PartSlot& s : state.parts)
    if (s.id == slotId)
      return s.name;
  return "part " + std::to_string(slotId);
}

// The part a slot id names, active or stashed, WITHOUT the gate audit: the
// gate's own reads (and the existence and cycle checks, which read no
// geometry) are not a part handed to another document.
Document* RawPart(AppState& state, uint64_t slotId) {
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].kind != DocKind::Part || state.parts[i].id != slotId)
      continue;
    return static_cast<int>(i) == state.activePart ? state.document.get()
                                                   : state.parts[i].doc.get();
  }
  return nullptr;
}

// The slot id of a part document, 0 when it is none of the project's.
uint64_t SlotIdOf(AppState& state, const Document& doc) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Part &&
        RawPart(state, state.parts[i].id) == &doc)
      return state.parts[i].id;
  return 0;
}

// While the gate or the audit is reading, the resolvers it goes through do
// not audit again: the gate reads parts it is about to bring up to date.
int g_quiet = 0;
struct Quiet {
  Quiet() { g_quiet++; }
  ~Quiet() { g_quiet--; }
  Quiet(const Quiet&) = delete;
  Quiet& operator=(const Quiet&) = delete;
};

// The source a link reads: the part in the configuration the copy is taken
// in (the configured copy ConfiguredPartDocument keeps). Null, with `why`,
// when it is not there.
const Document* SourceOf(AppState& state, const Feature& d, std::string* why) {
  const Quiet quiet;
  const uint64_t part = derived::LinkSource(d);
  if (RawPart(state, part) == nullptr) {
    if (why)
      *why = "its source '" + derived::LinkSourceName(d) + "' (id " +
             std::to_string(part) + ") is not in this project";
    return nullptr;
  }
  std::string err;
  const Document* src =
      ConfiguredPartDocument(state, part, derived::LinkConfiguration(d), &err);
  if (src == nullptr && why)
    *why = "its source '" + derived::LinkSourceName(d) + "': " + err;
  return src;
}

// A source that is rolled back is mid-edit: what it would give is not the
// part, so it is not taken (docs/modeling/derived.md#copies-that-keep-up).
bool RolledBack(const Document& doc) {
  return doc.Rollback() >= 0 || doc.ViewRollback() >= 0;
}

// What taking a link now would give, by the source's stamp: the key, or the
// refusal. Cached, so a check on a source that has not moved takes nothing.
struct CurrentTake {
  bool ok = false;
  uint64_t key = 0;
  std::string why;
};

std::string StampOf(AppState& state, const Feature& d) {
  const Document* live = RawPart(state, derived::LinkSource(d));
  if (live == nullptr)
    return {};
  return std::to_string(live->InstanceId()) + ":" +
         std::to_string(live->Version()) + ":" +
         std::to_string(live->SaveStamp()) + ":" +
         std::to_string(live->ConfigurationsRevision()) + ":" +
         derived::LinkFilter(d);
}

std::map<std::string, CurrentTake>& TakeCache() {
  static std::map<std::string, CurrentTake> cache;
  return cache;
}

CurrentTake Current(AppState& state, const Feature& d) {
  const std::string stamp = StampOf(state, d);
  auto& cache = TakeCache();
  if (!stamp.empty())
    if (const auto it = cache.find(stamp); it != cache.end())
      return it->second;
  CurrentTake out;
  if (const Document* src = SourceOf(state, d, &out.why)) {
    out.why = derived::LinkKeyNow(d, *src, out.key);
    out.ok = out.why.empty();
  }
  if (!stamp.empty()) {
    if (cache.size() > 4096)
      cache.clear();
    cache[stamp] = out;
  }
  return out;
}

// Links the gate tried and could not take, by host instance and feature, at
// the source stamp it tried at: the audit does not count those (the gate
// was passed; the link stays stale and says why).
std::map<std::pair<uint64_t, uint64_t>, std::string>& Refused() {
  static std::map<std::pair<uint64_t, uint64_t>, std::string> refused;
  return refused;
}

// The context assembly of an in-context edit, stashed while the part tab is
// active (so its document pointer is live), and the edited occurrence.
struct Context {
  const AssemblyDocument* asmDoc = nullptr;
  const Occurrence* edited = nullptr;
};
Context InContext(AppState& state) {
  Context out;
  if (!state.inContext.assemblySlotId)
    return out;
  for (const PartSlot& s : state.parts)
    if (s.kind == DocKind::Assembly && s.id == state.inContext.assemblySlotId)
      out.asmDoc = s.assembly.get();
  if (out.asmDoc)
    out.edited = out.asmDoc->FindById(state.inContext.occurrenceId);
  if (!out.edited)
    out.asmDoc = nullptr;
  return out;
}

// Loaded parts other than the active one, by slot id.
std::vector<uint64_t> OtherParts(const AppState& state) {
  std::vector<uint64_t> out;
  for (const PartSlot& s : state.parts)
    if (s.kind == DocKind::Part && s.id != ActiveSlotId(state))
      out.push_back(s.id);
  return out;
}

derived::PartResolver RawResolver(AppState& state) {
  return
      [&state](uint64_t id) -> const Document* { return RawPart(state, id); };
}

std::string Refusal(AppState& state, uint64_t hostId, uint64_t sourceId) {
  if (sourceId == hostId)
    return "a part cannot derive from itself";
  if (RawPart(state, sourceId) == nullptr) {
    std::string have;
    for (uint64_t id : OtherParts(state))
      have += (have.empty() ? "" : ", ") + SlotName(state, id) + " (" +
              std::to_string(id) + ")";
    return "no part with id " + std::to_string(sourceId) + " in this project" +
           (have.empty() ? " (there is no other part to derive from)"
                         : "; the parts are: " + have);
  }
  std::string why;
  if (derived::WouldCycle(hostId, sourceId, RawResolver(state), &why))
    return why;
  return {};
}

// The undo history `part` keeps: the active tab's, or its stashed slot's.
CommandStack* CommandsOf(AppState& state, const Document& part) {
  if (state.document.get() == &part)
    return state.commands.get();
  for (PartSlot& slot : state.parts)
    if (slot.doc.get() == &part) {
      if (!slot.commands)
        slot.commands = std::make_unique<CommandStack>();
      return slot.commands.get();
    }
  return nullptr;
}

// One command replacing each of `replacements` (feature id -> the updated
// feature) in `host`, on its own undo stack: one undo step however many.
using Replacements = std::vector<std::pair<uint64_t, std::unique_ptr<Feature>>>;

Replacements One(uint64_t id, const Feature& updated) {
  Replacements out;
  out.emplace_back(id, updated.Clone());
  return out;
}

std::string ReplaceAll(AppState& state, Document& host,
                       const Replacements& replacements,
                       const std::string& description) {
  CommandStack* stack = CommandsOf(state, host);
  if (stack == nullptr)
    return "that part has no undo history of its own";
  std::vector<std::unique_ptr<Command>> parts;
  for (const auto& [id, updated] : replacements) {
    size_t index = 0;
    Feature* f = host.FindFeatureById(id, &index);
    if (f == nullptr)
      return "no feature with id " + std::to_string(id);
    nlohmann::json before = DocumentIO::FeatureToJson(*f);
    nlohmann::json after = DocumentIO::FeatureToJson(*updated);
    if (before != after)
      parts.push_back(std::make_unique<ModifyFeatureCommand>(
          index, std::move(before), std::move(after)));
  }
  if (parts.empty())
    return {};
  std::unique_ptr<Command> command =
      parts.size() == 1
          ? std::move(parts.front())
          : std::make_unique<CompositeCommand>(std::move(parts), description);
  if (!stack->Execute(std::move(command), host))
    return "the update did not apply";
  return {};
}

// True while the person is in the middle of something on the active part --
// a sketch open, a tool's preview feature -- which an update must not pull
// out from under them: its features are replaced, and the session holds
// them.
bool ActivePartBusy(AppState& state) {
  return state.sketchEdit.activeSketchId != 0 || HasPendingFeature(state);
}

} // namespace

std::vector<DerivedSource> DerivedSourceCandidates(AppState& state) {
  std::vector<DerivedSource> out;
  const uint64_t host = ActiveSlotId(state);
  // In context: the neighbours first, placed where the ghosts are. A
  // sub-assembly occurrence contributes its leaf parts, each at its own
  // placement, which is what "derive this neighbour" has to mean for it.
  const Context ctx = InContext(state);
  if (ctx.asmDoc) {
    const glm::dmat4 inv = glm::inverse(OccurrenceMatrix(*ctx.edited));
    auto flat = assembly::Flatten(*ctx.asmDoc, PartResolverFor(state),
                                  AssemblyResolverFor(state));
    if (flat) {
      for (const assembly::FlatInstance& inst : *flat) {
        if (inst.rootOccurrenceId == ctx.edited->id || !inst.visible)
          continue;
        if (!Refusal(state, host, inst.partId).empty())
          continue;
        DerivedSource s;
        s.slotId = inst.partId;
        s.name = inst.path.empty() ? SlotName(state, inst.partId) : inst.path;
        s.occurrenceId = inst.rootOccurrenceId;
        s.placement = inv * inst.world;
        out.push_back(std::move(s));
      }
    }
  }
  for (uint64_t id : OtherParts(state)) {
    if (!Refusal(state, host, id).empty())
      continue;
    DerivedSource s;
    s.slotId = id;
    s.name = SlotName(state, id);
    out.push_back(std::move(s));
  }
  return out;
}

std::vector<SourceSketch> SourceSketches(AppState& state, uint64_t slotId) {
  std::vector<SourceSketch> out;
  if (const Document* doc = RawPart(state, slotId))
    for (const auto& f : doc->GetFeatures())
      if (dynamic_cast<const SketchFeature*>(f.get()) != nullptr)
        out.push_back({f->GetId(), f->GetName()});
  return out;
}

std::string PointDerivedAt(AppState& state, DerivedFeature& feature,
                           const DerivedSource& source) {
  if (!state.document)
    return "no active part";
  if (const std::string why =
          Refusal(state, ActiveSlotId(state), source.slotId);
      !why.empty())
    return why;
  std::string why;
  const Document* src = ConfiguredPartDocument(
      state, source.slotId, feature.sourceConfiguration, &why);
  if (src == nullptr)
    return why;
  DerivedFeature trial = feature;
  trial.sourcePart = source.slotId;
  trial.sourceName = SlotName(state, source.slotId);
  if (source.occurrenceId != 0) {
    trial.position = glm::dvec3(source.placement[3]);
    trial.positionExpr = {}; // where the occurrence stands, not a variable
    trial.orientation =
        glm::normalize(glm::quat_cast(glm::dmat3(source.placement)));
  }
  if (const std::string why =
          derived::TakeSnapshot(trial, *src, *state.document);
      !why.empty())
    return why;
  feature = std::move(trial);
  return {};
}

std::string SnapshotDerived(AppState& state, Feature& feature, Document& host) {
  if (!derived::IsLink(feature))
    return "'" + feature.GetName() +
           "' is not a Derived or a hole-pattern copy";
  const uint64_t part = derived::LinkSource(feature);
  if (part == 0)
    return "'" + feature.GetName() +
           "' has no source (its link was broken); it is a frozen copy";
  if (RawPart(state, part) == nullptr)
    return "the source of '" + feature.GetName() + "' (" +
           derived::LinkSourceName(feature) + ", id " + std::to_string(part) +
           ") is not in this project";
  // A cycle is refused at the update as at the creation: a file merged or
  // opened from elsewhere can close one that no creation here allowed.
  if (const uint64_t hostId = SlotIdOf(state, host); hostId != 0) {
    std::string why;
    if (derived::WouldCycle(hostId, part, RawResolver(state), &why))
      return "'" + feature.GetName() + "': " + why;
  }
  std::string why;
  const Document* src = SourceOf(state, feature, &why);
  if (src == nullptr)
    return "'" + feature.GetName() + "': " + why;
  const std::unique_ptr<Feature> trial = feature.Clone();
  derived::SetLinkSourceName(*trial, SlotName(state, part));
  if (const std::string why = derived::TakeLink(*trial, *src, host);
      !why.empty())
    return why;
  // Through JSON, the way a command applies it: a Feature has no
  // assignment, and the snapshot is all the JSON carries anyway.
  if (auto* d = dynamic_cast<DerivedFeature*>(&feature))
    *d = *dynamic_cast<DerivedFeature*>(trial.get());
  else if (auto* hp = dynamic_cast<HolePatternFeature*>(&feature))
    *hp = *dynamic_cast<HolePatternFeature*>(trial.get());
  return {};
}

namespace {

std::optional<bool> Stale(AppState& state, const Feature& feature,
                          const Document& host, std::string* why,
                          std::set<uint64_t>& visiting) {
  const uint64_t part = derived::LinkSource(feature);
  if (part == 0)
    return false; // a broken link is a frozen copy: never behind anything
  std::string reason;
  const Document* src = SourceOf(state, feature, &reason);
  if (src == nullptr)
    return std::nullopt;
  const CurrentTake now = Current(state, feature);
  if (!now.ok) {
    if (why)
      *why = "its source cannot give it: " + now.why;
    return true;
  }
  const std::string sourceName = derived::LinkSourceName(feature);
  if (now.key != derived::LinkStoredKey(feature, host)) {
    if (why)
      *why = "'" + sourceName + "' has changed since it was taken";
    return true;
  }
  // Transitive: a copy of a part that is itself behind is behind. Read on
  // the live source, whose own links are the ones that move.
  if (!visiting.insert(part).second)
    return false; // a cycle: refused elsewhere, not a staleness
  const Document* live = RawPart(state, part);
  if (live != nullptr)
    for (const auto& f : live->GetFeatures()) {
      if (!derived::IsLink(*f))
        continue;
      std::string upWhy;
      if (Stale(state, *f, *live, &upWhy, visiting) ==
          std::optional<bool>{true}) {
        if (why)
          *why = "its source '" + sourceName + "' is itself behind ('" +
                 f->GetName() + "': " + upWhy + ")";
        visiting.erase(part);
        return true;
      }
    }
  visiting.erase(part);
  return false;
}

} // namespace

std::optional<bool> DerivedStale(AppState& state, const Feature& feature,
                                 const Document* host, std::string* why) {
  if (host == nullptr)
    host = state.document.get();
  if (host == nullptr)
    return std::nullopt;
  std::set<uint64_t> visiting;
  if (const uint64_t id = SlotIdOf(state, *host); id != 0)
    visiting.insert(id);
  return Stale(state, feature, *host, why, visiting);
}

void CreateDerived(AppState& state) {
  if (!state.document)
    return;
  auto d = std::make_unique<DerivedFeature>("Derived", 0);
  d->reference = true;
  const std::vector<DerivedSource> candidates = DerivedSourceCandidates(state);
  // One candidate is the answer; several is a question the window asks.
  if (candidates.size() == 1) {
    const std::string why = PointDerivedAt(state, *d, candidates[0]);
    if (why.empty())
      d->SetName(candidates[0].name + " (derived)");
    else
      state.sketchEdit.actionMsg = why;
  }
  BeginPreviewFeature(state, std::move(d));
}

namespace {

// The link `featureId` of the active part, or null with the refusal.
Feature* ActiveLink(AppState& state, uint64_t featureId, std::string& why) {
  if (!state.document) {
    why = "no active part";
    return nullptr;
  }
  Feature* f = state.document->FindFeatureById(featureId);
  if (f == nullptr || !derived::IsLink(*f)) {
    why = "feature " + std::to_string(featureId) +
          " is not a Derived or a hole-pattern copy";
    return nullptr;
  }
  return f;
}

} // namespace

std::string UpdateDerived(AppState& state, uint64_t featureId) {
  std::string why;
  Feature* d = ActiveLink(state, featureId, why);
  if (d == nullptr)
    return why;
  const std::unique_ptr<Feature> updated = d->Clone();
  if (const std::string why = SnapshotDerived(state, *updated, *state.document);
      !why.empty())
    return why;
  return ReplaceAll(state, *state.document, One(featureId, *updated),
                    "Update from source");
}

void UpdateAllDerived(AppState& state, std::vector<uint64_t>& updated,
                      std::vector<std::string>& skipped) {
  updated.clear();
  skipped.clear();
  if (!state.document)
    return;
  Replacements replacements;
  for (const auto& f : state.document->GetFeatures()) {
    if (!derived::IsLink(*f) || derived::LinkSource(*f) == 0)
      continue; // a broken link has nothing to update from
    std::unique_ptr<Feature> copy = f->Clone();
    if (const std::string why = SnapshotDerived(state, *copy, *state.document);
        !why.empty()) {
      skipped.push_back(f->GetName() + ": " + why);
      continue;
    }
    updated.push_back(f->GetId());
    replacements.emplace_back(f->GetId(), std::move(copy));
  }
  if (const std::string why = ReplaceAll(
          state, *state.document, replacements,
          "Update " + std::to_string(replacements.size()) + " derived copies");
      !why.empty()) {
    updated.clear();
    skipped.push_back(why);
  }
}

std::string SetDerivedFollow(AppState& state, uint64_t featureId, bool follow) {
  std::string why;
  Feature* d = ActiveLink(state, featureId, why);
  if (d == nullptr)
    return why;
  const std::unique_ptr<Feature> changed = d->Clone();
  derived::SetLinkFollow(*changed, follow);
  return ReplaceAll(state, *state.document, One(featureId, *changed),
                    follow ? "Follow source" : "Stop following source");
}

std::string BreakDerivedLink(AppState& state, uint64_t featureId) {
  std::string why;
  Feature* d = ActiveLink(state, featureId, why);
  if (d == nullptr)
    return why;
  if (derived::LinkSource(*d) == 0)
    return "'" + d->GetName() + "' is already unlinked";
  const std::unique_ptr<Feature> frozen = d->Clone();
  derived::BreakLink(*frozen);
  return ReplaceAll(state, *state.document, One(featureId, *frozen),
                    "Break link");
}

std::vector<const Feature*> StaleDerived(AppState& state, const Document& doc) {
  std::vector<const Feature*> out;
  for (const auto& f : doc.GetFeatures())
    if (derived::IsLink(*f) &&
        DerivedStale(state, *f, &doc) == std::optional<bool>{true})
      out.push_back(f.get());
  return out;
}

// ---- Hole-pattern copies ----------------------------------------------------

namespace {

// The hole patterns of `doc` that give holes, for the candidate list.
void PatternsOf(const Document& doc, const std::string& partName,
                uint64_t slotId, std::vector<PatternSource>& out,
                const PatternSource& base) {
  for (const auto& f : doc.GetFeatures()) {
    const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
    if (hp == nullptr || !hp->GetError().empty() || hp->Holes().empty())
      continue;
    PatternSource s = base;
    s.slotId = slotId;
    s.partName = partName;
    s.patternId = hp->GetId();
    s.patternName = hp->GetName();
    s.holes = hp->Holes().size();
    out.push_back(std::move(s));
  }
}

} // namespace

std::vector<PatternSource> PatternSourceCandidates(AppState& state) {
  std::vector<PatternSource> out;
  const uint64_t host = ActiveSlotId(state);
  const Quiet quiet; // a listing: nothing is handed to another document
  const Context ctx = InContext(state);
  if (ctx.asmDoc) {
    // In context: the neighbours' patterns, each where its part stands.
    const glm::dmat4 inv = glm::inverse(OccurrenceMatrix(*ctx.edited));
    auto flat = assembly::Flatten(*ctx.asmDoc, PartResolverFor(state),
                                  AssemblyResolverFor(state));
    if (flat)
      for (const assembly::FlatInstance& inst : *flat) {
        if (inst.rootOccurrenceId == ctx.edited->id || !inst.visible)
          continue;
        if (!Refusal(state, host, inst.partId).empty())
          continue;
        const Document* doc = RawPart(state, inst.partId);
        if (doc == nullptr)
          continue;
        PatternSource base;
        base.occurrenceId = inst.rootOccurrenceId;
        base.placement = inv * inst.world;
        base.mirrored = inst.mirrored;
        PatternsOf(*doc,
                   inst.path.empty() ? SlotName(state, inst.partId) : inst.path,
                   inst.partId, out, base);
      }
    return out;
  }
  for (uint64_t id : OtherParts(state)) {
    if (!Refusal(state, host, id).empty())
      continue;
    if (const Document* doc = RawPart(state, id))
      PatternsOf(*doc, SlotName(state, id), id, out, PatternSource{});
  }
  return out;
}

std::string PointPatternAt(AppState& state, HolePatternFeature& pattern,
                           uint64_t slotId, uint64_t patternId) {
  if (!state.document)
    return "no active part";
  if (const std::string why = Refusal(state, ActiveSlotId(state), slotId);
      !why.empty())
    return why;
  std::string why;
  const Document* src = ConfiguredPartDocument(state, slotId, 0, &why);
  if (src == nullptr)
    return why;
  HolePatternFeature trial = pattern;
  trial.copy = true;
  trial.sourcePart = slotId;
  trial.sourcePattern = patternId;
  trial.sourceName = SlotName(state, slotId);
  trial.sketchId = 0;
  trial.points.clear();
  trial.pointExprs.clear();
  if (const std::string why = derived::TakePatternSnapshot(trial, *src);
      !why.empty())
    return why;
  pattern = std::move(trial);
  return {};
}

std::string PatternFromPlacement(AppState& state, const PatternSource& source,
                                 const ElementRef& face,
                                 HolePatternFeature& out) {
  if (!state.document)
    return "no active part";
  if (source.occurrenceId == 0)
    return "that pattern is not a neighbour's: a copy placed from where the "
           "parts stand is made during an in-context edit";
  if (source.mirrored)
    return "the neighbour is placed mirrored: its holes as placed are the "
           "mirror image of its pattern, which no copy of it lines up with";
  const Document* srcDoc = RawPart(state, source.slotId);
  const auto* srcPat = srcDoc == nullptr
                           ? nullptr
                           : dynamic_cast<const HolePatternFeature*>(
                                 srcDoc->FindFeatureById(source.patternId));
  if (srcPat == nullptr || !srcPat->GetError().empty())
    return "the neighbour's pattern " + std::to_string(source.patternId) +
           " is gone or failed";
  // This part's face, and the frame a pattern on it stands on.
  const Body* on = nullptr;
  std::optional<int> idx;
  for (const Body& b : state.document->GetBodies()) {
    if (b.createdBy != face.featureId || b.reference)
      continue;
    if (auto i = assembly::FollowedFace(b.elementMap, face.name)) {
      on = &b;
      idx = i;
      break;
    }
  }
  if (on == nullptr)
    return "face '" + face.name + "' of feature " +
           std::to_string(face.featureId) + " is not a face of this part";
  bool planar = false;
  const auto anchor = datumframe::JointFaceFrame(on->shape, *idx, &planar);
  if (!anchor || !planar)
    return "face '" + face.name +
           "' is not flat: a pattern stands on a flat "
           "face";
  // The source's joint frame where the neighbour stands, in this part.
  const glm::dmat4 s = source.placement * srcPat->JointFrame();
  const glm::dvec3 sz = glm::normalize(glm::dvec3(s[2]));
  const glm::dvec3 az = glm::normalize(glm::dvec3((*anchor)[2]));
  const double angle =
      glm::degrees(std::acos(std::clamp(glm::dot(az, -sz), -1.0, 1.0)));
  char buf[96];
  if (angle > kPatternParallelDeg) {
    std::snprintf(buf, sizeof buf, "%.3g degrees", angle);
    return "face '" + face.name + "' does not face the neighbour's pattern '" +
           srcPat->GetName() + "': it is at " + buf +
           " to its anchor plane (a copy is made on the face that touches it)";
  }
  const double gap =
      std::abs(glm::dot(glm::dvec3((*anchor)[3]) - glm::dvec3(s[3]), sz));
  if (gap > attach::kJointTouchMm) {
    std::snprintf(buf, sizeof buf, "%.3f mm from the neighbour's pattern '",
                  gap);
    char within[48];
    std::snprintf(within, sizeof within, "%.3g mm", attach::kJointTouchMm);
    return "face '" + face.name + "' is " + buf + srcPat->GetName() +
           "' (a copy is made on the face that touches it, within " + within +
           ")";
  }
  // The copy's joint frame is the source's turned over about X; read off as
  // the anchor's origin_mm and rotation_deg.
  glm::dmat4 flip(1.0);
  flip[1][1] = -1.0;
  flip[2][2] = -1.0;
  const glm::dmat4 m = glm::inverse(*anchor) * s * flip;
  HolePatternFeature trial = out;
  trial.face = face;
  trial.frameId = 0;
  trial.origin[0] = m[3][0];
  trial.origin[1] = m[3][1];
  trial.originExpr = {};
  trial.rotationDeg = ExprValue(glm::degrees(std::atan2(m[0][1], m[0][0])));
  trial.facing = HolePatternFeature::Facing::Opposed;
  if (const std::string why =
          PointPatternAt(state, trial, source.slotId, source.patternId);
      !why.empty())
    return why;
  out = std::move(trial);
  return {};
}

std::string BeginPatternCopy(AppState& state, const ElementRef* face,
                             const glm::dvec3* clicked, uint64_t frameId) {
  if (!state.document)
    return "no active part";
  const AppState::PatternCopyChoice choice = state.patternCopy;
  const PatternSource* source = nullptr;
  const std::vector<PatternSource> candidates = PatternSourceCandidates(state);
  for (const PatternSource& c : candidates)
    if (c.slotId == choice.slotId && c.patternId == choice.patternId &&
        c.occurrenceId == choice.occurrenceId)
      source = &c;
  if (source == nullptr)
    return "Hole pattern: the pattern chosen to copy is gone - choose one "
           "again.";
  auto hp = std::make_unique<HolePatternFeature>(source->patternName +
                                                 " from " + source->partName);
  if (face != nullptr && source->occurrenceId != 0) {
    // In context: where the neighbour stands says where the holes go.
    if (std::string why = PatternFromPlacement(state, *source, *face, *hp);
        !why.empty())
      return "Hole pattern: " + why + ".";
  } else if (face != nullptr) {
    hp->face = *face;
    hp->facing = HolePatternFeature::Facing::Opposed;
    // The origin where the face was clicked, in the face's joint frame.
    for (const Body& b : state.document->GetBodies()) {
      if (b.createdBy != face->featureId)
        continue;
      const auto idx = assembly::FollowedFace(b.elementMap, face->name);
      if (!idx)
        continue;
      bool planar = false;
      const auto frame = datumframe::JointFaceFrame(b.shape, *idx, &planar);
      if (!frame || !planar)
        return "Hole pattern: that face is curved - pick a flat one, or a "
               "Frame in the tree.";
      if (clicked != nullptr) {
        const glm::dvec3 local =
            glm::dvec3(glm::inverse(*frame) * glm::dvec4(*clicked, 1.0));
        hp->origin[0] = local.x;
        hp->origin[1] = local.y;
      }
      break;
    }
    if (std::string why =
            PointPatternAt(state, *hp, source->slotId, source->patternId);
        !why.empty())
      return "Hole pattern: " + why + ".";
  } else if (frameId != 0) {
    hp->frameId = frameId; // facing: the editor asks, nothing assumes one
    if (std::string why =
            PointPatternAt(state, *hp, source->slotId, source->patternId);
        !why.empty())
      return "Hole pattern: " + why + ".";
  } else {
    return "Hole pattern: pick the face of this part the copy lands on, or a "
           "Frame in the tree.";
  }
  // The Hole that drills it: the pattern's thread at a normal clearance; a
  // pattern with no thread (dowels) takes the diameter the source drilled it
  // at, else a quarter of its closest spacing, else a quarter of this
  // part's thinnest extent -- each read off what it acts on.
  double dia = 0.0;
  if (hp->thread.empty()) {
    if (const Document* src = RawPart(state, source->slotId))
      for (const auto& f : src->GetFeatures())
        if (const auto* h = dynamic_cast<const HoleFeature*>(f.get());
            h != nullptr && h->patternId == source->patternId)
          dia = h->diameter.value;
    if (dia <= 0.0) {
      double closest = 0.0;
      for (size_t i = 0; i < hp->snapshot.size(); i++)
        for (size_t j = i + 1; j < hp->snapshot.size(); j++) {
          const double d = glm::length(hp->snapshot[i].uv - hp->snapshot[j].uv);
          closest = closest == 0.0 ? d : std::min(closest, d);
        }
      dia = closest / 4.0;
    }
    if (dia <= 0.0)
      for (const Body& b : state.document->GetBodies())
        if (!b.reference && b.shape.IsValid()) {
          glm::dvec3 lo, hi;
          b.shape.GetBoundingBox(lo, hi);
          const glm::dvec3 ext = hi - lo;
          dia = std::min({ext.x, ext.y, ext.z}) / 4.0;
          break;
        }
  }
  state.sketchEdit = SketchEditState{};
  state.patternCopy = {};
  state.document->AddFeature(std::move(hp));
  const uint64_t patternId =
      state.document->GetFeature(state.document->FeatureCount() - 1)->GetId();
  auto hole = std::make_unique<HoleFeature>(
      "Hole " + std::to_string(state.document->FeatureCount() + 1), 0,
      HoleKind::Simple, std::max(dia, 1e-3), std::max(dia, 1e-3) * 2.0);
  hole->patternId = patternId;
  hole->through = true;
  if (dia <= 0.0)
    hole->fitKind = "normal"; // the copy's thread at a normal clearance
  BeginPreviewFeature(state, std::move(hole));
  state.pendingCompanionId = patternId;
  return {};
}

// ---- Sketches ---------------------------------------------------------------

std::string SketchOnDerived(AppState& state, uint64_t derivedId,
                            uint64_t sourceSketchId) {
  if (!state.document)
    return "no active part";
  const auto* d = dynamic_cast<const DerivedFeature*>(
      state.document->FindFeatureById(derivedId));
  if (d == nullptr)
    return "feature " + std::to_string(derivedId) + " is not a Derived";
  const DerivedSketch* copied = d->FindSketch(sourceSketchId);
  if (copied == nullptr) {
    std::string have;
    for (const DerivedSketch& s : d->sketchSnapshot)
      have += (have.empty() ? "" : ", ") + s.name + " (" +
              std::to_string(s.sourceSketch) + ")";
    return "'" + d->GetName() + "' copies no sketch " +
           std::to_string(sourceSketchId) +
           (have.empty() ? std::string(" (it copies none)")
                         : " (it copies: " + have + ")");
  }
  auto sk = std::make_unique<SketchFeature>("Sketch on " + copied->name,
                                            d->PlacedPlane(*copied));
  sk->planeRef = derivedId;
  sk->planeRefSketch = copied->sourceSketch;
  for (const sketch::Entity& e : copied->entities)
    if (!std::holds_alternative<sketch::Text>(e))
      sk->AddExternalGeometry(
          ElementRef{derivedId, d->SketchEntityName(copied->sourceSketch,
                                                    sketch::EntityId(e))},
          sketch::ExternalKind::Edge);
  if (BeginPreparedSketch(state, std::move(sk)) == 0)
    return state.sketchEdit.actionMsg.empty() ? "the sketch was refused"
                                              : state.sketchEdit.actionMsg;
  return {};
}

std::string DerivedSketchBefore(AppState& state, uint64_t sourcePart,
                                uint64_t sourceSketch, size_t& beforeIndex,
                                uint64_t& derivedId) {
  derivedId = 0;
  if (!state.document)
    return "no active part";
  Document& doc = *state.document;
  // One already there, earlier, copying that sketch where it is.
  for (size_t i = 0; i < beforeIndex && i < doc.FeatureCount(); i++) {
    const auto* d = dynamic_cast<const DerivedFeature*>(doc.GetFeature(i));
    if (d != nullptr && d->sourcePart == sourcePart &&
        d->sourceConfiguration == 0 && d->IdentityPlacement() &&
        std::any_of(d->sketchSnapshot.begin(), d->sketchSnapshot.end(),
                    [&](const DerivedSketch& s) {
                      return s.sourceSketch == sourceSketch;
                    })) {
      derivedId = d->GetId();
      return {};
    }
  }
  if (const std::string why = readctx::CheckFeatureRoom(doc, 1); !why.empty())
    return why;
  auto d = std::make_unique<DerivedFeature>("Derived", 0);
  d->sketches = {sourceSketch};
  DerivedSource src;
  src.slotId = sourcePart;
  if (const std::string why = PointDerivedAt(state, *d, src); !why.empty())
    return why;
  d->SetName(d->sketchSnapshot.front().name + " from " + d->sourceName);
  if (!state.commands->Execute(
          std::make_unique<AddFeatureCommand>(std::move(d)), doc))
    return "the copy could not be added";
  const size_t added = doc.FeatureCount() - 1;
  derivedId = doc.GetFeature(added)->GetId();
  if (beforeIndex < added) {
    if (!state.commands->Execute(
            std::make_unique<MoveFeatureCommand>(added, beforeIndex), doc))
      return "the copy could not be placed before the sketch";
    beforeIndex++;
  }
  return {};
}

// ---- Swept volumes
// -----------------------------------------------------------

namespace {

// The run of `study` the sweep reads: the session's or the saved one when
// its inputs hash as they do now, else one run now without the clash check.
std::shared_ptr<const motion::Result> CurrentRun(AppState& state,
                                                 const AssemblyDocument& asmDoc,
                                                 const MotionStudy& study,
                                                 std::string& why) {
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver asms = AssemblyResolverFor(state);
  const uint64_t key = motion::InputKey(asmDoc, parts, asms, study);
  if (auto hit = state.motionResultsByInput.Find(key))
    return hit;
  if (auto saved = asmDoc.MotionResult(study.id);
      saved && saved->inputHash == key && saved->error.empty() &&
      !saved->cancelled)
    return saved;
  if (const std::string no = motion::WhyNot(asmDoc, study, asms); !no.empty()) {
    why = "study " + std::to_string(study.id) + " cannot run: " + no;
    return nullptr;
  }
  // The poses are all a sweep reads: the clash check is not run for it.
  MotionStudy poses = study;
  poses.checkClash = false;
  const uint64_t poseKey = motion::InputKey(asmDoc, parts, asms, poses);
  if (auto hit = state.motionResultsByInput.Find(poseKey))
    return hit;
  motion::Result r =
      motion::Run(asmDoc, parts, asms, poses, state.rpcCallerGone);
  if (r.cancelled) {
    why = "study " + std::to_string(study.id) + "'s run was cancelled";
    return nullptr;
  }
  if (!r.error.empty()) {
    why = "study " + std::to_string(study.id) + ": " + r.error;
    return nullptr;
  }
  r.inputHash = poseKey;
  auto run = std::make_shared<const motion::Result>(std::move(r));
  state.motionResultsByInput.Put(poseKey, run);
  LOG_INFO("swept volume: ran study {} ({} samples) for its poses", study.id,
           run->samples.size());
  return run;
}

// What a take of `f` reads, hashed: its own inputs and each study's input
// key. Equal when nothing a take reads has moved. 0: the assembly is gone.
uint64_t SweepStamp(AppState& state, const SweptVolumeFeature& f) {
  const AssemblyDocument* a = AssemblyDocById(state, f.assembly);
  if (a == nullptr)
    return 0;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver asms = AssemblyResolverFor(state);
  inputhash::Hasher h;
  h.Str("sweep-stamp/1");
  h.U64(f.assembly);
  for (uint64_t id : f.studies) {
    h.U64(id);
    const MotionStudy* s = a->FindMotionStudyById(id);
    h.U64(s ? motion::InputKey(*a, parts, asms, *s) : 0);
  }
  for (const auto& chain : f.of) {
    h.Str("of");
    for (uint64_t id : chain)
      h.U64(id);
  }
  h.Str("frame");
  for (uint64_t id : f.frame)
    h.U64(id);
  return h.Digest();
}

// What the last take of a feature saw, per (part instance, feature id): the
// stamp, and what the feature held after it -- an undo that puts an older
// snapshot back is then taken again.
struct SweepMemo {
  uint64_t stamp = 0;
  uint64_t key = 0;
  std::string refusal;
};
std::map<std::pair<uint64_t, uint64_t>, SweepMemo>& SweepMemos() {
  static std::map<std::pair<uint64_t, uint64_t>, SweepMemo> memos;
  return memos;
}

std::string AssemblyNames(AppState& state) {
  std::string names;
  for (const PartSlot& s : state.parts)
    if (s.kind == DocKind::Assembly)
      names += (names.empty() ? "" : ", ") + s.name + " (" +
               std::to_string(s.id) + ")";
  return names.empty() ? std::string("none") : names;
}

} // namespace

std::string TakeSweep(AppState& state, SweptVolumeFeature& feature,
                      Document& host) {
  const Quiet quiet;
  if (const std::string why = feature.WhyIncomplete(); !why.empty())
    return why;
  const AssemblyDocument* a = AssemblyDocById(state, feature.assembly);
  if (a == nullptr)
    return "assembly " + std::to_string(feature.assembly) +
           " is not an assembly of this project (it has: " +
           AssemblyNames(state) + ")";
  std::vector<std::shared_ptr<const motion::Result>> held;
  std::vector<const motion::Result*> runs;
  for (uint64_t id : feature.studies) {
    const MotionStudy* s = a->FindMotionStudyById(id);
    if (s == nullptr) {
      std::string have;
      for (const MotionStudy& m : a->GetMotionStudies())
        have += (have.empty() ? "" : ", ") + m.name + " (" +
                std::to_string(m.id) + ")";
      return "the assembly has no motion study " + std::to_string(id) +
             " (it has: " + (have.empty() ? std::string("none") : have) + ")";
    }
    std::string why;
    auto run = CurrentRun(state, *a, *s, why);
    if (!run)
      return why;
    runs.push_back(run.get());
    held.push_back(std::move(run));
  }
  motion::SweepSource src;
  src.of = feature.of;
  src.frame = feature.frame;
  auto bodies = std::make_shared<std::vector<motion::SweptBody>>();
  if (const std::string why =
          motion::Collect(*a, PartResolverFor(state),
                          AssemblyResolverFor(state), runs, src, *bodies);
      !why.empty())
    return why;
  // Its own part among what it sweeps: the envelope, a body of that part,
  // would be swept the next time it is taken.
  const uint64_t hostSlot = SlotIdOf(state, host);
  for (const motion::SweptBody& b : *bodies)
    if (hostSlot != 0 && b.partId == hostSlot)
      return "'" + b.name +
             "' is this part: a part cannot hold the sweep "
             "of itself (put the swept volume in another part)";
  const std::string bytes = motion::EncodeSwept(*bodies);
  const uint64_t key = SweptVolumeFeature::KeyOf(bytes);
  const std::string name = SweptVolumeFeature::AssetNameFor(key);
  if (host.GetAsset(name) == nullptr)
    host.SetAsset(name, std::vector<unsigned char>(bytes.begin(), bytes.end()));
  feature.asset = name;
  feature.sourceKey = key;
  feature.assemblyName = SlotName(state, feature.assembly);
  feature.refusal.clear();
  feature.SetSnapshot(std::move(bodies));
  return {};
}

namespace {

// Brings every SweptVolume of the project up to date with its assembly
// (the gate's second half; RefreshLinks). A take is asked only when what it
// reads has moved (SweepStamp); a take that gives the snapshot the feature
// holds changes nothing, one that is refused fails the feature with why.
void RefreshSweeps(AppState& state, std::vector<LinkUpdate>& out) {
  const Quiet quiet;
  for (const PartSlot& slot : state.parts) {
    if (slot.kind != DocKind::Part)
      continue;
    Document* host = RawPart(state, slot.id);
    if (host == nullptr)
      continue;
    std::vector<const SweptVolumeFeature*> sweeps;
    for (const auto& f : host->GetFeatures())
      if (const auto* sv = dynamic_cast<const SweptVolumeFeature*>(f.get()))
        sweeps.push_back(sv);
    if (sweeps.empty())
      continue;
    if (host == state.document.get() && ActivePartBusy(state))
      continue;
    Replacements replacements;
    for (const SweptVolumeFeature* sv : sweeps) {
      const uint64_t stamp = SweepStamp(state, *sv);
      if (stamp == 0)
        continue; // the assembly is not loaded: kept as taken
      const std::pair<uint64_t, uint64_t> memoKey{host->InstanceId(),
                                                  sv->GetId()};
      auto& memos = SweepMemos();
      if (const auto it = memos.find(memoKey);
          it != memos.end() && it->second.stamp == stamp &&
          it->second.key == sv->sourceKey && it->second.refusal == sv->refusal)
        continue; // nothing it reads has moved since it was taken
      auto updated = std::unique_ptr<SweptVolumeFeature>(
          static_cast<SweptVolumeFeature*>(sv->Clone().release()));
      if (const std::string why = TakeSweep(state, *updated, *host);
          !why.empty()) {
        updated->refusal = why;
        updated->asset.clear();
        updated->sourceKey = 0;
        LOG_WARN("swept volume '{}' in '{}' not taken: {}", sv->GetName(),
                 slot.name, why);
      }
      memos[memoKey] = {stamp, updated->sourceKey, updated->refusal};
      if (updated->sourceKey == sv->sourceKey &&
          updated->refusal == sv->refusal)
        continue; // the same snapshot
      replacements.emplace_back(sv->GetId(), std::move(updated));
    }
    if (replacements.empty())
      continue;
    std::map<uint64_t, std::string> errorsBefore;
    for (const auto& f : host->GetFeatures())
      errorsBefore[f->GetId()] = f->GetError();
    LinkUpdate update;
    update.partId = slot.id;
    update.partName = slot.name;
    for (const auto& r : replacements)
      update.features.push_back(r.first);
    if (const std::string why = ReplaceAll(
            state, *host, replacements,
            "Update " + std::to_string(replacements.size()) + " swept volumes");
        !why.empty()) {
      LOG_WARN("swept volumes of '{}' not updated: {}", slot.name, why);
      continue;
    }
    for (const auto& f : host->GetFeatures()) {
      const auto it = errorsBefore.find(f->GetId());
      if (!f->GetError().empty() &&
          (it == errorsBefore.end() || it->second.empty()))
        update.broken.push_back({f->GetId(), f->GetName(), f->GetError()});
    }
    // The features retaken, after the links of the same part if any.
    auto same = std::find_if(out.begin(), out.end(), [&](const LinkUpdate& u) {
      return u.partId == slot.id;
    });
    if (same == out.end()) {
      out.push_back(std::move(update));
    } else {
      same->features.insert(same->features.end(), update.features.begin(),
                            update.features.end());
      same->broken.insert(same->broken.end(), update.broken.begin(),
                          update.broken.end());
    }
  }
}

} // namespace

// ---- The gate ---------------------------------------------------------------

namespace {
std::vector<LinkUpdate> FinishGate(AppState& state, std::vector<LinkUpdate> out,
                                   bool notice, bool follow);
} // namespace

std::vector<LinkUpdate> RefreshLinks(AppState& state, bool notice,
                                     bool follow) {
  std::vector<LinkUpdate> out;
  const Quiet quiet;
  // The parts and the links between them: P depends on S when P has a
  // following link to S. Ordered so a source is brought up to date before
  // what copies it.
  std::vector<uint64_t> parts;
  std::map<uint64_t, std::set<uint64_t>> needs; // part -> its sources
  for (const PartSlot& slot : state.parts) {
    if (slot.kind != DocKind::Part)
      continue;
    const Document* doc = RawPart(state, slot.id);
    if (doc == nullptr)
      continue;
    parts.push_back(slot.id);
    for (const auto& f : doc->GetFeatures())
      if (const uint64_t src = derived::LinkSource(*f);
          src != 0 && derived::LinkFollows(*f) && src != slot.id &&
          RawPart(state, src) != nullptr)
        needs[slot.id].insert(src);
  }
  if (needs.empty()) {
    RefreshSweeps(state, out);
    return FinishGate(state, std::move(out), notice, follow);
  }
  std::vector<uint64_t> order;
  std::set<uint64_t> done;
  for (bool progress = true; progress;) {
    progress = false;
    for (uint64_t id : parts) {
      if (done.contains(id))
        continue;
      const std::set<uint64_t>& srcs = needs[id];
      if (std::all_of(srcs.begin(), srcs.end(),
                      [&](uint64_t s) { return done.contains(s); })) {
        order.push_back(id);
        done.insert(id);
        progress = true;
      }
    }
  }
  // What is left is in a cycle: its links are not taken (each was refused
  // where it was made; a file from elsewhere can still close one).

  for (uint64_t partId : order) {
    Document* host = RawPart(state, partId);
    if (host == nullptr || needs[partId].empty())
      continue;
    if (host == state.document.get() && ActivePartBusy(state))
      continue; // taken at the next gate, once the session ends
    Replacements replacements;
    for (const auto& f : host->GetFeatures()) {
      const Feature* d = f.get();
      const uint64_t src = derived::LinkSource(*d);
      if (src == 0 || !derived::LinkFollows(*d))
        continue;
      const Document* live = RawPart(state, src);
      if (live == nullptr || RolledBack(*live))
        continue; // stays stale, and says why where staleness is read
      const CurrentTake now = Current(state, *d);
      const std::pair<uint64_t, uint64_t> memo{host->InstanceId(), d->GetId()};
      if (now.ok && now.key == derived::LinkStoredKey(*d, *host)) {
        Refused().erase(memo);
        continue; // up to date
      }
      std::unique_ptr<Feature> updated = d->Clone();
      if (const std::string why = SnapshotDerived(state, *updated, *host);
          !why.empty()) {
        Refused()[memo] = StampOf(state, *d);
        LOG_WARN("link '{}' in '{}' not taken: {}", d->GetName(),
                 SlotName(state, partId), why);
        continue;
      }
      Refused().erase(memo);
      replacements.emplace_back(d->GetId(), std::move(updated));
    }
    if (replacements.empty())
      continue;
    std::map<uint64_t, std::string> errorsBefore;
    for (const auto& f : host->GetFeatures())
      errorsBefore[f->GetId()] = f->GetError();
    LinkUpdate update;
    update.partId = partId;
    update.partName = SlotName(state, partId);
    for (const auto& r : replacements)
      update.features.push_back(r.first);
    if (const std::string why = ReplaceAll(
            state, *host, replacements,
            "Update " + std::to_string(replacements.size()) + " linked copies");
        !why.empty()) {
      LOG_WARN("links of '{}' not updated: {}", update.partName, why);
      continue;
    }
    for (const auto& f : host->GetFeatures()) {
      const auto it = errorsBefore.find(f->GetId());
      if (!f->GetError().empty() &&
          (it == errorsBefore.end() || it->second.empty()))
        update.broken.push_back({f->GetId(), f->GetName(), f->GetError()});
    }
    LOG_INFO("links: '{}' took {} update(s){}", update.partName,
             update.features.size(),
             update.broken.empty()
                 ? std::string()
                 : ", " + std::to_string(update.broken.size()) + " broken");
    out.push_back(std::move(update));
  }
  RefreshSweeps(state, out);
  return FinishGate(state, std::move(out), notice, follow);
}

namespace {

std::vector<LinkUpdate> FinishGate(AppState& state, std::vector<LinkUpdate> out,
                                   bool notice, bool follow) {
  // An assembly placing a part the gate updated follows it, as it follows
  // a variable edit (docs/assemblies/README.md#assemblies-follow-their-parts):
  // a pattern copy that moved its holes moves the part a pattern mate places.
  if (follow && !out.empty()) {
    std::set<uint64_t> changed;
    for (const LinkUpdate& u : out)
      changed.insert(u.partId);
    const size_t followed = SolveAssembliesPlacing(state, std::move(changed));
    if (followed > 0)
      LOG_INFO("links: {} assembly(ies) solved again to follow the parts "
               "the gate updated",
               followed);
  }
  if (notice && !out.empty()) {
    state.linksNotice = LinksNoticeText(state, out);
    state.linksNoticeUntil = -2.0;
  }
  return out;
}

} // namespace

std::string LinksNoticeText(AppState& state,
                            const std::vector<LinkUpdate>& updates) {
  std::string text;
  for (const LinkUpdate& u : updates) {
    std::set<std::string> sources;
    if (const Document* host = RawPart(state, u.partId))
      for (uint64_t id : u.features)
        if (const Feature* d = host->FindFeatureById(id);
            d != nullptr && derived::IsLink(*d))
          sources.insert(derived::LinkSourceName(*d));
        else if (const auto* sv = dynamic_cast<const SweptVolumeFeature*>(d))
          sources.insert(sv->assemblyName);
    std::string from;
    for (const std::string& s : sources)
      from += (from.empty() ? "" : ", ") + s;
    std::string line = u.partName + " updated from " + from;
    for (size_t i = 0; i < u.broken.size(); i++)
      line += (i == 0 ? ": " : ", ") + u.broken[i].name + " failed";
    text += (text.empty() ? "" : "; ") + line;
  }
  return text;
}

// ---- The audit --------------------------------------------------------------

namespace {

bool g_audit = false;
int g_misses = 0;
std::string g_lastMiss;

bool AbortOnMiss() {
  static const bool abort = [] {
    const char* v = std::getenv("LOBOLE_LINK_AUDIT");
    return v != nullptr && std::string(v) == "1";
  }();
  return abort;
}

// The first following link of `doc`, or of a part upstream of it, that the
// gate would take now; empty when there is none.
std::string WouldTake(AppState& state, const Document& doc,
                      std::set<const Document*>& seen) {
  if (!seen.insert(&doc).second)
    return {};
  if (&doc == state.document.get() && ActivePartBusy(state))
    return {};
  for (const auto& f : doc.GetFeatures()) {
    const Feature* d = f.get();
    const uint64_t src = derived::LinkSource(*d);
    if (src == 0 || !derived::LinkFollows(*d))
      continue;
    const Document* live = RawPart(state, src);
    if (live == nullptr || RolledBack(*live))
      continue;
    const CurrentTake now = Current(state, *d);
    const auto memo = Refused().find({doc.InstanceId(), d->GetId()});
    const bool refusedHere =
        memo != Refused().end() && memo->second == StampOf(state, *d);
    if (!refusedHere && (!now.ok || now.key != derived::LinkStoredKey(*d, doc)))
      return "'" + d->GetName() + "' is behind '" +
             derived::LinkSourceName(*d) + "'";
    if (std::string up = WouldTake(state, *live, seen); !up.empty())
      return up;
  }
  return {};
}

} // namespace

void SetLinkAudit(bool on) { g_audit = on; }
bool LinkAuditOn() { return g_audit || AbortOnMiss(); }
int LinkAuditMisses() { return g_misses; }
std::string LinkAuditLastMiss() { return g_lastMiss; }
void ResetLinkAudit() {
  g_misses = 0;
  g_lastMiss.clear();
}

void AuditPartRead(AppState& state, const Document& part) {
  if (g_quiet > 0 || !LinkAuditOn())
    return;
  const Quiet quiet;
  std::set<const Document*> seen;
  const std::string why = WouldTake(state, part, seen);
  if (why.empty())
    return;
  const uint64_t id = SlotIdOf(state, part);
  g_misses++;
  g_lastMiss = "part '" + SlotName(state, id) +
               "' was read without passing a gate: " + why +
               " (docs/modeling/derived.md#nothing-may-miss-a-gate)";
  LOG_ERROR("link audit: {}", g_lastMiss);
  if (AbortOnMiss()) {
    std::fprintf(stderr, "link audit: %s\n", g_lastMiss.c_str());
    std::fflush(stderr);
    std::abort();
  }
}

} // namespace ui
