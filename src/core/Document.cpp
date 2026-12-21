// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Document.h"
#include "cad/OccSignals.h"
#include "core/Handedness.h"
#include "core/InstanceIds.h"

#include "core/ElementOrigin.h"
#include "core/FitBands.h"
#include "core/HeavyBuild.h"
#include "core/Measure.h"
#include "core/features/CopeFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/RetainingRingGrooveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SplitFeature.h"
#include "core/features/TemplateFeature.h"

#include "common/Logger.h"
#include "core/features/FoldFeature.h"
#include "core/io/Serialization.h" // FeatureToJson: the regen-cache hash input

#include <algorithm>
#include <atomic>
#include <bit>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <functional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>

static bool PrintDrivesGeometry(const Feature& f);
// The part's print direction (printset::Settings::direction, unset = +Z),
// unit: what a printed hole's roof points along.
static glm::dvec3 PrintUp(const printset::PartSettings& s) {
  const glm::dvec3 d = s.part.direction.value_or(glm::dvec3(0.0, 0.0, 1.0));
  const double len = glm::length(d);
  return len > 1e-12 ? d / len : glm::dvec3(0.0, 0.0, 1.0);
}
// A Hole printed as a teardrop reads the print direction.
static bool PrintUpDrivesGeometry(const Feature& f) {
  // A snap hook's limit and its thickness's rounding go by how it lies to
  // the print direction (docs/modeling/README.md#snap-hook).
  if (dynamic_cast<const SnapHookFeature*>(&f) != nullptr)
    return true;
  const auto* hole = dynamic_cast<const HoleFeature*>(&f);
  return hole != nullptr && hole->printed != HolePrinted::Round;
}

// A face a later feature MODIFIES keeps its name with ";M<tag>" appended
// (core/ElementHistory.h), and a thread recorded on it before -- a Thread, a
// tapped Hole -- still named it the old way: a chamfer on the pan/tilt base
// plate's tripod hole left the thread mill finding "no thread" on its bore.
// So after each feature, a mark whose face no longer resolves follows it to
// the one face whose name extends it. Two (a face split in two) is not one:
// the mark is left as it is, and its reader says the thread is gone.
void FollowModifiedFaces(std::vector<Body>& bodies) {
  const auto follow = [](const ElementMap& map, ElementRef& face) {
    if (map.Resolve(face.name))
      return;
    const std::string stem = face.name + ";M";
    const std::string* only = nullptr;
    for (const auto& [index, name] : map.names) {
      if (name.compare(0, stem.size(), stem) != 0)
        continue;
      if (only != nullptr)
        return;
      only = &name;
    }
    if (only != nullptr)
      face.name = *only;
  };
  for (Body& b : bodies) {
    for (ThreadMark& t : b.threads)
      follow(b.elementMap, t.face);
    for (ThreadRegion& t : b.threadRegions)
      follow(b.elementMap, t.face);
    for (RingGrip& g : b.ringGrips)
      follow(b.elementMap, g.face);
    for (SnapNose& n : b.snapNoses) {
      follow(b.elementMap, n.front);
      follow(b.elementMap, n.tip);
    }
    for (HoleMark& h : b.holes)
      follow(b.elementMap, h.bore);
  }
}

// Does `later` name what became of the face `name` through later features
// alone — `name` plus whole `;M<tag>` steps, each possibly split
// (topo::DescentOf)? A face appearance follows every piece a cut made of it,
// where a seat (AssemblySolve) must tell a split apart.
static bool DescendsByModification(const std::string& name,
                                   const std::string& later) {
  const topo::Descent d = topo::DescentOf(name, later);
  return d == topo::Descent::Modified || d == topo::Descent::Split;
}

// Injected slowdowns, for verifying the performance harness and never for
// anything else (docs/performance/README.md#injected-slowdowns): a slowdown
// planted on purpose is how `tools/bench.py compare` is shown to see one.
// LOBOLE_TEST_REGEN_DELAY_MS sleeps that long per executed feature;
// LOBOLE_TEST_NO_REGEN_CACHE=1 caps the regen cache at zero, so only the
// current chain survives an eviction and an undo re-executes. Read once; the
// log says when either is on, and the harness records it.
static int TestRegenDelayMs() {
  static const int ms = [] {
    const char* env = std::getenv("LOBOLE_TEST_REGEN_DELAY_MS");
    const int v = env ? std::max(0, std::atoi(env)) : 0;
    if (v > 0)
      LOG_WARN("LOBOLE_TEST_REGEN_DELAY_MS: every executed feature sleeps "
               "{} ms (a planted slowdown)",
               v);
    return v;
  }();
  return ms;
}

static bool TestNoRegenCache() {
  static const bool on = [] {
    const char* env = std::getenv("LOBOLE_TEST_NO_REGEN_CACHE");
    const bool v = env != nullptr && env[0] != '\0' && std::string(env) != "0";
    if (v)
      LOG_WARN("LOBOLE_TEST_NO_REGEN_CACHE: the regen cache is capped at zero "
               "(a planted slowdown)");
    return v;
  }();
  return on;
}

// Runs a feature, and warns on it when a reference it holds resolved BY
// POSITION: a split piece's ".<i>" name saved before pieces were named by
// what bounds them (docs/modeling/toponaming.md#resolving-a-name). It still
// means what it meant, but a reorder of the pieces would move it.
static bool ExecuteNoting(Feature& feature, RegenContext& ctx) {
  PositionalLookups positional;
  if (const int ms = TestRegenDelayMs(); ms > 0)
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
  const std::vector<CADShape> before = Measure::BrepShapes(ctx.bodies);
  const bool ok = feature.Execute(ctx);
  if (ok)
    Measure::NoteToleranceGrowth(feature, before,
                                 Measure::BrepShapes(ctx.bodies));
  if (ok && !positional.Names().empty()) {
    std::set<std::string> seen;
    std::string names;
    for (const std::string& n : positional.Names())
      if (seen.insert(n).second)
        names += (names.empty() ? "'" : ", '") + n + "'";
    const std::string text =
        "references " + names +
        " by position (a split piece named before pieces were named by what "
        "bounds them): re-pick it, or a change to the cut that split it can "
        "move it to another piece";
    const std::string& had = feature.GetWarning();
    feature.SetWarning(had.empty() ? text : had + "; " + text);
  }
  return ok;
}

// Monotonic for the life of the process: identity must never be reused, or
// the consumers of InstanceId() are back to guessing.
// One space for every kind of document (core/InstanceIds.h).
uint64_t NextDocumentInstanceId() {
  static std::atomic<uint64_t> next{1};
  return next.fetch_add(1, std::memory_order_relaxed);
}

uint64_t Document::NextInstanceId() { return NextDocumentInstanceId(); }

std::unique_ptr<Document> Document::CopyWithGeometry(const Document& other) {
  return std::unique_ptr<Document>(
      new Document(other, CopyKind::ReuseGeometry));
}

std::unique_ptr<Document> Document::CopyWithGeometry(
    const Document& other,
    const std::function<CADShape(const CADShape&)>& shapeOf) {
  std::unique_ptr<Document> copy = CopyWithGeometry(other);
  for (Body& b : copy->m_bodies)
    if (!b.IsMesh() && b.shape.IsValid())
      b.shape = shapeOf(b.shape);
  // The opposite hand `other` has built comes along, its bodies through
  // `shapeOf` too: without it the copy's Mirrored() reflects its bodies
  // again, into new shapes nothing has meshed or remembered. Only a current
  // one: a stale one is another version's.
  std::lock_guard<std::mutex> lock(other.m_mirroredLock);
  if (other.m_mirrored != nullptr && other.m_mirroredAt == other.m_version) {
    // Its bodies set as Mirrored() sets them, not left to the copy's
    // regeneration, which would build the part's own hand.
    copy->m_mirrored = CopyWithGeometry(*other.m_mirrored);
    copy->m_mirrored->m_bodies = other.m_mirrored->m_bodies;
    for (Body& b : copy->m_mirrored->m_bodies)
      if (!b.IsMesh() && b.shape.IsValid())
        b.shape = shapeOf(b.shape);
    copy->m_mirrored->m_version = copy->m_version;
    copy->m_mirrored->m_configurationsRevision = copy->m_configurationsRevision;
    copy->m_mirroredAt = copy->m_version;
  }
  return copy;
}

Document::Document(const Document& other) : Document(other, CopyKind::Plain) {}

namespace {

// One body as its part's opposite hand: the shape (or mesh) reflected by S,
// and every piece of geometry the body carries in the part's frame with it.
// A bend's frame-like matrix is conjugated (S M S) so it stays a placement.
// What is named by element (a face, a thread, a hole, a band) is the same
// name on the copy and needs nothing.
Body MirroredBody(const Body& b) {
  const glm::dmat4 s = hand::Reflection();
  Body out = PlacedBody(b, s);
  const auto point = [&](glm::dvec3& p) {
    p = glm::dvec3(s * glm::dvec4(p, 1.0));
  };
  const auto dir = [&](glm::dvec3& d) {
    d = glm::dvec3(s * glm::dvec4(d, 0.0));
  };
  for (BendRegion& r : out.bends) {
    point(r.axisOrigin);
    dir(r.axisDir);
    dir(r.parentDir);
    dir(r.upDir);
    point(r.flatA);
    point(r.flatB);
    r.parentPlace = s * r.parentPlace * s;
    for (BendRegion::Trim& t : r.trims) {
      point(t.point);
      dir(t.normal);
    }
  }
  return out;
}

} // namespace

const Document& Document::Mirrored() const {
  std::lock_guard<std::mutex> lock(m_mirroredLock);
  if (m_mirrored == nullptr || m_mirroredAt != m_version) {
    std::unique_ptr<Document> copy = CopyWithGeometry(*this);
    // The copy's own bodies are this document's (CopyWithGeometry reuses
    // them); replace each by its mirror image. Nothing regenerates the copy
    // after this -- it is handed out const -- so they stay.
    for (Body& b : copy->m_bodies)
      b = MirroredBody(b);
    // At its source's version, so anything stamped by a part's version (a
    // tessellation, a solve) restales with the source. Its InstanceId is
    // its own, which is what tells the two hands apart.
    copy->m_version = m_version;
    copy->m_configurationsRevision = m_configurationsRevision;
    m_mirrored = std::move(copy);
    m_mirroredAt = m_version;
  }
  // Named without regenerating (SetHandNames moves no Version): what the
  // two hands are called is always the part's own.
  m_mirrored->m_handNames = m_handNames;
  m_mirrored->m_partSource = m_partSource; // the opposite hand is bought
                                           // or made the same way
  m_mirrored->m_partMass = m_partMass;     // and weighs the same
  m_mirrored->m_reference = m_reference;
  return *m_mirrored;
}

Document::AssemblyCutCopy
Document::CutByAssembly(const std::vector<assemblycut::Tool>& tools) const {
  AssemblyCutCopy out;
  out.key = assemblycut::KeyOf(tools);
  std::lock_guard<std::mutex> lock(m_cutCopiesLock);
  if (m_cutCopiesAt != m_version) {
    m_cutCopies.clear();
    m_cutCopiesAt = m_version;
  }
  auto it = m_cutCopies.find(out.key);
  if (it == m_cutCopies.end()) {
    // A bound, so a part dragged through a cut does not keep every pose's
    // copy: the least recently used goes.
    constexpr size_t kCutCopies = 32;
    if (m_cutCopies.size() >= kCutCopies) {
      auto oldest = m_cutCopies.begin();
      for (auto e = m_cutCopies.begin(); e != m_cutCopies.end(); ++e)
        if (e->second.lastUse < oldest->second.lastUse)
          oldest = e;
      m_cutCopies.erase(oldest);
    }
    CutCopyEntry entry;
    assemblycut::Result cut = assemblycut::Cut(m_bodies, tools);
    entry.removedMm3 = std::move(cut.removedMm3);
    entry.error = std::move(cut.error);
    const bool removed =
        std::any_of(entry.removedMm3.begin(), entry.removedMm3.end(),
                    [](double v) { return v > 0.0; });
    if (removed && entry.error.empty()) {
      // As the opposite hand is made (Mirrored): this part's features and
      // everything it says of itself, its bodies the cut ones, at its
      // Version so a stamp on the part restales with it; its InstanceId is
      // its own.
      std::unique_ptr<Document> copy = CopyWithGeometry(*this);
      copy->m_bodies = std::move(cut.bodies);
      copy->m_version = m_version;
      copy->m_configurationsRevision = m_configurationsRevision;
      entry.doc = std::move(copy);
    }
    it = m_cutCopies.emplace(out.key, std::move(entry)).first;
  }
  CutCopyEntry& e = it->second;
  e.lastUse = ++m_cutCopiesClock;
  if (e.doc) {
    // Named, weighed and sourced as the part is now (none of it moves the
    // Version).
    e.doc->m_handNames = m_handNames;
    e.doc->m_partSource = m_partSource;
    e.doc->m_partMass = m_partMass;
    e.doc->m_reference = m_reference;
  }
  out.doc = e.doc.get();
  out.removedMm3 = e.removedMm3;
  out.error = e.error;
  return out;
}

void Document::AdoptEvaluations(const Document& other) {
  for (const auto& [hash, entry] : other.m_cache)
    if (entry.bodiesValid && entry.executed != nullptr &&
        m_cache.count(hash) == 0) {
      RegenCacheEntry adopted = entry;
      adopted.lastUse = ++m_regenClock;
      m_cache.emplace(hash, std::move(adopted));
    }
  for (const auto& [key, entry] : other.m_selectiveCache)
    if (entry.executed != nullptr && m_selectiveCache.count(key) == 0) {
      SelectiveCacheEntry adopted = entry;
      adopted.lastUse = ++m_regenClock;
      m_selectiveCache.emplace(key, std::move(adopted));
    }
}

namespace {
thread_local bool t_buildOffFrameScope = false;
} // namespace

Document::BuildOffFrameScope::BuildOffFrameScope()
    : m_saved(t_buildOffFrameScope) {
  t_buildOffFrameScope = true;
}
Document::BuildOffFrameScope::~BuildOffFrameScope() {
  t_buildOffFrameScope = m_saved;
}
bool Document::BuildOffFrameScopeHeld() { return t_buildOffFrameScope; }

void Document::CancelBuild(size_t hash) {
  if (hash == 0)
    return;
  m_cancelledBuilds.insert(hash);
  Regenerate();
}

bool Document::RequestBuild(uint64_t featureId) {
  if (BuildStateOf(featureId) != BuildState::Cancelled)
    return false;
  // The mark is on the evaluation, which this regeneration is about to ask
  // for again: drop every mark, since only the one it stops at matters and
  // any other is an evaluation no history reaches now. Asked for, not
  // built here: the regeneration stops at it and leaves a request, as it
  // does at a heavy feature, so what follows builds off the frame too.
  m_cancelledBuilds.clear();
  m_buildAsked = featureId;
  Regenerate();
  return true;
}

std::shared_ptr<heavy::Request> Document::SnapshotRest(bool featureOnly) const {
  if (m_pending == nullptr)
    return nullptr;
  auto job = std::make_shared<heavy::Request>();
  job->index = m_pending->index;
  job->featureId = m_pending->featureId;
  job->featureName = m_pending->featureName;
  job->hash = m_pending->hash;
  job->estimateS = m_pending->estimateS;
  job->input = m_pending->input;
  const size_t from = job->index;
  // The part as a document of its own, not evaluated: the copy
  // constructor's last Regenerate would build the whole part here, on the
  // frame.
  auto rest =
      std::shared_ptr<Document>(new Document(*this, CopyKind::Unevaluated));
  // The project's variables, owned: the worker evaluates them while the
  // frame may change the project's.
  if (m_projectSymbols != nullptr) {
    rest->m_ownProjectSymbols =
        std::make_shared<const SymbolTable>(*m_projectSymbols);
    rest->m_projectSymbols = rest->m_ownProjectSymbols.get();
  }
  if (m_projectParameters != nullptr) {
    rest->m_ownProjectParameters =
        std::make_shared<const std::vector<Parameter>>(*m_projectParameters);
    rest->m_projectParameters = rest->m_ownProjectParameters.get();
  }
  // The same stop as the part, so the chain hashes are the part's.
  rest->m_viewRollback = m_viewRollback;
  if (featureOnly)
    rest->m_viewRollback =
        static_cast<int>(std::min(from + 1, rest->m_features.size()));
  if (rest->m_viewRollback >= static_cast<int>(rest->m_features.size()))
    rest->m_viewRollback = -1;

  // The bodies the feature reads, its own (OpenCASCADE writes to a
  // builder's arguments, and the frame meshes the part's shapes).
  std::vector<Body> input = job->input;
  for (Body& b : input) {
    if (b.IsMesh() || b.shape.GeometryId() == nullptr)
      continue;
    job->original.push_back(b.shape);
    b.shape = b.shape.DetachedUnlocated().LocatedLike(b.shape);
    job->detached.push_back(b.shape);
  }
  // Seeded as a baked open seeds the cache: every feature before `from`
  // a placeholder its object already holds (DerivedFor), the one before it
  // carrying the bodies `from` reads. Its first regeneration is hits up to
  // `from`, and executes from there.
  for (size_t i = 0; i < from && i < m_chain.size(); i++) {
    rest->m_features[i]->SetDerivedFor(m_chain[i]);
    rest->m_cache[m_chain[i]] = {{}, /*bodiesValid=*/false, nullptr, 0};
  }
  if (from > 0 && from <= m_chain.size())
    rest->m_cache[m_chain[from - 1]] = {std::move(input), true, nullptr, 0};
  // The derived shapes the tail can reach: its own features' and those of
  // every feature it names.
  std::set<uint64_t> named;
  for (size_t i = from; i < rest->m_features.size(); i++) {
    rest->m_features[i]->VisitFeatureRefs(
        [&](uint64_t id) { named.insert(id); });
    rest->m_features[i]->DetachDerivedShapes();
  }
  for (size_t i = 0; i < from && i < rest->m_features.size(); i++)
    if (named.count(rest->m_features[i]->GetId()) != 0)
      rest->m_features[i]->DetachDerivedShapes();
  job->rest = std::move(rest);
  return job;
}

void Document::RemapCachedShapes(
    const std::function<CADShape(const CADShape&)>& shapeOf) {
  for (auto& [hash, entry] : m_cache)
    for (Body& b : entry.bodiesAfter)
      if (!b.IsMesh() && b.shape.GeometryId() != nullptr)
        b.shape = shapeOf(b.shape);
  for (auto& [key, entry] : m_selectiveCache)
    if (entry.body && !entry.body->IsMesh() &&
        entry.body->shape.GeometryId() != nullptr)
      entry.body->shape = shapeOf(entry.body->shape);
}

Document::LandingScope::LandingScope(Document& doc,
                                     std::unordered_set<size_t> evaluated)
    : m_doc(doc), m_evaluated(std::move(evaluated)) {
  m_doc.m_landing = &m_evaluated;
}

Document::LandingScope::~LandingScope() { m_doc.m_landing = nullptr; }

bool Document::LandBuild(heavy::Request& job) {
  if (job.rest == nullptr)
    return true;
  Document& rest = *job.rest;
  // What the build left untouched is the part's own shape again.
  rest.RemapCachedShapes([&](const CADShape& s) {
    for (size_t k = 0; k < job.detached.size(); k++)
      if (s.SameGeometryAs(job.detached[k]))
        return job.original[k];
    return s;
  });
  // AdoptEvaluations, moved rather than copied: `rest` is spent, and each
  // entry's bodies carry their element maps.
  const auto t0 = std::chrono::steady_clock::now();
  size_t adopted = 0;
  for (auto& [hash, entry] : rest.m_cache)
    if (entry.bodiesValid && entry.executed != nullptr &&
        m_cache.count(hash) == 0) {
      entry.lastUse = ++m_regenClock;
      m_cache.emplace(hash, std::move(entry));
      adopted++;
    }
  for (auto& [key, entry] : rest.m_selectiveCache)
    if (entry.executed != nullptr && m_selectiveCache.count(key) == 0) {
      entry.lastUse = ++m_regenClock;
      m_selectiveCache.emplace(key, std::move(entry));
    }
  std::unordered_set<size_t> evaluated;
  for (size_t i = job.index; i < rest.m_chain.size(); i++)
    evaluated.insert(rest.m_chain[i]);
  const auto t1 = std::chrono::steady_clock::now();
  bool ok = true;
  {
    const LandingScope landing(*this, std::move(evaluated));
    ok = Regenerate();
  }
  const auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };
  LOG_INFO("Landed '{}': {} evaluation(s) adopted in {:.0f} ms, the part "
           "regenerated in {:.0f} ms ({} executed)",
           job.featureName, adopted, ms(t0, t1),
           ms(t1, std::chrono::steady_clock::now()), m_lastStats.executed);
  return ok;
}

// The one copy implementation, behind both public forms. A list of members,
// not a `= default`, for two reasons: the features are owning pointers and
// must be CLONED, and m_instanceId must NOT come along (it is left to its
// initializer, which mints a fresh one).
//
// Anything absent below is absent on purpose — it is cache, and the
// Regenerate() at the end rebuilds it: m_bodies, the regen cache,
// m_tipHash, m_lastStats. m_version starts at 0 like any other new document.
// The baked-geometry hand-off is the one exception, and only under
// `CopyKind::ReuseGeometry`: it is set precisely so that Regenerate has
// something to install instead of rebuilding (see CopyWithGeometry).
//
// A new PERSISTENT member added to this class must be added here too, and
// tests/test_document_copy.cpp is what says so: it saves an original and its
// copy and diffs the two files, so a field that copying forgets shows up as a
// diff rather than as a duplicated tab quietly missing something. It runs
// that same diff over BOTH copy forms.
Document::Document(const Document& other, CopyKind kind)
    : m_assets(other.m_assets), m_parameters(other.m_parameters),
      m_tolerances(other.m_tolerances), m_datumFeatures(other.m_datumFeatures),
      m_geometricTolerances(other.m_geometricTolerances),
      m_configurations(other.m_configurations), m_units(other.m_units),
      m_activeConfiguration(other.m_activeConfiguration),
      m_symbols(other.m_symbols),
      // Non-owning scope pointers into the project that owns both documents.
      // A copy taken outside a project simply carries the same nulls.
      m_projectSymbols(other.m_projectSymbols),
      m_projectParameters(other.m_projectParameters), m_nextId(other.m_nextId),
      m_rollback(other.m_rollback), m_commitGeometry(other.m_commitGeometry),
      m_handNames(other.m_handNames), m_partSource(other.m_partSource),
      m_partMass(other.m_partMass), m_reference(other.m_reference) {
  // A copy is built whole, inline: it is a trial, a snapshot or a
  // configured view, and nobody starts a job for it
  // (docs/ui/long-operations.md#heavy-features).
  m_buildsOffFrame = false;
  m_generator = other.m_generator;
  m_routeOwner = other.m_routeOwner;
  // ...and a spring's: a motion run and a range search check their copies,
  // and leave out an assembly object's part only by its owner
  // (motion::pairs::PlaceBodies).
  m_springOwner = other.m_springOwner;
  m_sheetMetal = other.m_sheetMetal; // every flange's thickness comes from it
  m_tube = other.m_tube;             // what check_frame and the cut list read
  m_exprProblems = other.m_exprProblems;
  m_print = other.m_print; // what the fit checks model a print at
  m_printSettings = other.m_printSettings; // what the slicer is handed
  m_tables = other.m_tables;               // a lone part's project tables
  m_templates = other.m_templates;         // ...and its template library
  m_features.reserve(other.m_features.size());
  for (const std::unique_ptr<Feature>& f : other.m_features)
    m_features.push_back(f->Clone());
  // Hand the source's own bodies to Regenerate as baked geometry (see
  // CopyWithGeometry). The features are clones of the ones those bodies were
  // built from, so the chain hash matches and nothing executes; if it does
  // not match, Regenerate ignores the blob and rebuilds. Warnings come along
  // because nothing runs to raise them again — the same reason a baked open
  // carries them.
  if (kind == CopyKind::ReuseGeometry && other.m_tipHash != 0) {
    m_bakedBodies = other.m_bodies;
    m_bakedHash = other.m_tipHash;
    for (const std::unique_ptr<Feature>& f : other.m_features)
      if (!f->GetWarning().empty())
        m_bakedWarnings[f->GetId()] = f->GetWarning();
  }
  // SnapshotRest's copy is seeded and regenerated by the worker instead.
  if (kind != CopyKind::Unevaluated)
    Regenerate();
}

Feature* Document::GetFeature(size_t index) {
  return index < m_features.size() ? m_features[index].get() : nullptr;
}

void Document::AddFeature(std::unique_ptr<Feature> feature) {
  InsertFeature(std::move(feature), m_features.size());
}

void Document::InsertFeature(std::unique_ptr<Feature> feature, size_t index) {
  if (index > m_features.size()) {
    index = m_features.size();
  }
  // Assign a stable id, or respect one carried in (file load, RPC, undo
  // re-insertion) while keeping the counter ahead of it.
  if (feature->GetId() == 0) {
    feature->SetId(m_nextId++);
  } else {
    m_nextId = std::max(m_nextId, feature->GetId() + 1);
  }
  // ...and ahead of the ids it owns (a Template instance's features), so
  // nothing added later can be given one of them.
  feature->VisitOwnedIds(
      [this](uint64_t id) { m_nextId = std::max(m_nextId, id + 1); });
  m_features.insert(m_features.begin() + index, std::move(feature));
  Regenerate(); // deferred while a BulkEdit guard is held
}

Feature* Document::FindFeatureById(uint64_t id, size_t* outIndex) {
  if (id == 0)
    return nullptr;
  for (size_t i = 0; i < m_features.size(); i++) {
    if (m_features[i]->GetId() == id) {
      if (outIndex)
        *outIndex = i;
      return m_features[i].get();
    }
  }
  return nullptr;
}

std::unique_ptr<Feature> Document::RemoveFeature(size_t index) {
  if (index >= m_features.size()) {
    return nullptr;
  }
  std::unique_ptr<Feature> removed = std::move(m_features[index]);
  m_features.erase(m_features.begin() + index);
  Regenerate(); // deferred while a BulkEdit guard is held
  return removed;
}

bool Document::MoveFeature(size_t from, size_t to) {
  if (from >= m_features.size() || to >= m_features.size() || from == to) {
    return false;
  }
  // Erase-then-insert-at-`to` gives the natural drag behavior in both
  // directions: dragging down lands the feature after the drop target,
  // dragging up lands it before (like ImGui's reorderable-list example).
  std::unique_ptr<Feature> moved = std::move(m_features[from]);
  m_features.erase(m_features.begin() + from);
  m_features.insert(m_features.begin() + to, std::move(moved));
  Regenerate();
  return true;
}

namespace {
// What feature `f` puts into its link of the regeneration chain: its JSON,
// less what is cosmetic to the geometry, plus the document's inputs that it
// alone reads. Equal for two objects exactly when the cache would take them
// for one evaluation (given the same chain before them).
nlohmann::json KeyOf(const Feature& f,
                     const std::optional<printfit::Process>& print,
                     const printset::PartSettings& printSettings) {
  nlohmann::json fj = DocumentIO::FeatureToJson(f);
  fj.erase("images");
  fj.erase("next_image_id");
  // Appearance and material are cosmetic to the GEOMETRY (both stamp
  // passes reapply them after any cache hit): keep them out of the hash so
  // a recolour never rebuilds. Material still reaches physics — the BOM and
  // FEM read Body::material, which the stamp sets.
  fj.erase("appearance");
  fj.erase("face_appearance");
  fj.erase("material");
  fj.erase("mass_override"); // what the bodies weigh, never their shape
  // An import is WHAT it imports, not where the file sits: a save adopts
  // staged files into the project directory and rewrites the path, which
  // must not read as a changed part (every Derived copy of an imported
  // part went stale after the first save). A file that cannot be read
  // keeps its path in the hash, so it still differs from one that can.
  if (const auto* imp = dynamic_cast<const ImportFeature*>(&f))
    if (const size_t content = imp->ContentHash(); content != 0) {
      // ... nor whether the document keeps a copy of it yet (v267): the
      // copy is what the file was, and the hash says so.
      fj.erase("stored");
      fj.erase("path");
      fj["content_hash"] = content;
    }
  // A Fold's side given as a point (side_at_mm) is never written -- it is
  // resolved to `side` on the first Execute -- but until then it is an
  // input: without it two folds that differ only in the point share a key,
  // and the second is served the first one's side.
  if (const auto* fold = dynamic_cast<const FoldFeature*>(&f))
    if (fold->sideAt)
      fj["side_at_mm"] = {fold->sideAt->x, fold->sideAt->y};
  // A clearance-fitted Hole on a printed part is modelled at the fit plus
  // the process's allowance (HoleFeature::Execute), so the process is one
  // of ITS inputs — and only its: a part with no such hole keeps its
  // hashes whatever the process. The rows' CONTENT, not the names: a
  // profile's gap edited from a coupon (v169) is the same name with a
  // different number, and must rebuild what was modelled from the old one.
  // A sketch standing on a face, a datum plane, another sketch or a frame
  // works its plane out in Execute and writes it back: an OUTPUT, so it is
  // not keyed on. Kept in, the key carried the plane of whichever history
  // last executed the sketch, and a value set back missed from that sketch
  // on (Execute refuses rather than fall back to it when the reference
  // fails to resolve, so leaving it out cannot make two inputs one).
  if (const auto* sk = dynamic_cast<const SketchFeature*>(&f)) {
    if (sk->faceRef.IsSet() || sk->planeRef != 0)
      fj.erase("plane");
    // A section's drawing is an OUTPUT too: the cut of the bodies before
    // it, refitted every regeneration
    // (docs/sketching/README.md#a-section-into-a-sketch). Keyed on, an
    // upstream edit set back missed, because the entities still held the
    // edited cut.
    std::set<uint32_t> drawn;
    for (const sketch::ExternalGeom& e : sk->external)
      if (e.kind == sketch::ExternalKind::Section)
        drawn.insert(e.genIds.begin(), e.genIds.end());
    if (!drawn.empty()) {
      nlohmann::json kept = nlohmann::json::array();
      for (const nlohmann::json& e :
           fj.value("entities", nlohmann::json::array()))
        if (!e.contains("id") || !e.at("id").is_number_unsigned() ||
            drawn.count(e.at("id").get<uint32_t>()) == 0)
          kept.push_back(e);
      fj["entities"] = std::move(kept);
      for (nlohmann::json& e : fj["external"])
        if (e.value("kind", std::string()) == "section")
          e.erase("gen_ids");
    }
  }
  // A Hole with a recorded fit derives `diameter` in Execute from the fit
  // (and the pattern's thread, and `print` below) and writes it back: an
  // OUTPUT, like a dependent sketch's `plane`. Kept in, the first
  // regeneration hashed the pre-Execute placeholder into m_tipHash while
  // Save wrote the derived bore, so the baked blob missed on reopen.
  if (const auto* ho = dynamic_cast<const HoleFeature*>(&f)) {
    if (!ho->fitThread.empty() ||
        (ho->patternId != 0 && !ho->fitKind.empty())) {
      fj.erase("diameter");
      fj.erase("diameter_expr");
    }
  }
  if (print && PrintDrivesGeometry(f))
    fj["print"] = printfit::Fingerprint(*print);
  // A snap hook also reads what the fingerprint leaves out, because no
  // other geometry does: the line, the layer and the snap strains.
  if (print && print->profile &&
      dynamic_cast<const SnapHookFeature*>(&f) != nullptr)
    fj["print_snap"] = {print->profile->lineWidthMm,
                        print->profile->layerHeightMm,
                        print->profile->snapStrainInLayerPct,
                        print->profile->snapStrainAcrossLayersPct,
                        print->profile->snapStrainSource};
  // A teardrop's roof points up the print direction: an input of the
  // printed holes alone.
  if (PrintUpDrivesGeometry(f)) {
    const glm::dvec3 up = PrintUp(printSettings);
    fj["print_up"] = {up.x, up.y, up.z};
  }
  return fj;
}
} // namespace

bool Document::ReplaceFeature(size_t index, std::unique_ptr<Feature> feature) {
  if (index >= m_features.size() || !feature) {
    return false;
  }
  // Replacing a feature changes what it IS, never which one it is. A
  // replacement built from JSON that carries no "id" (the modify_feature RPC
  // sends parameters, not identity) would otherwise land with id 0 — writing
  // `0-box.json`, listing 0 in the index, and dangling every reference that
  // named the old id. Stable, never-reused ids are the contract the whole
  // directory format and merge story rest on (F1/F3/F7).
  if (feature->GetId() == 0) {
    feature->SetId(m_features[index]->GetId());
  }
  // The same evaluation under another object -- a material, a mass, an
  // appearance or a name set through modify_feature, its undo and redo --
  // keeps the old object's derived state, as a cache hit restores an
  // evaluation's clone into an object that holds another. Without it the
  // new object holds none, and on a baked open, whose cache keeps no clone
  // to restore, setting the material of a machined upright rebuilt every
  // feature it has (5 s); with it the regeneration is the hit it is.
  const Feature& old = *m_features[index];
  if (old.DerivedFor() != 0 && feature->GetId() == old.GetId() &&
      feature->TypeName() == old.TypeName() &&
      KeyOf(*feature, m_print, m_printSettings) ==
          KeyOf(old, m_print, m_printSettings)) {
    feature->CopyDerivedState(old);
    feature->SetDerivedFor(old.DerivedFor());
  }
  m_features[index] = std::move(feature);
  Regenerate();
  return true;
}

int Document::FirstConsumerIndex(uint64_t featureId) const {
  if (featureId == 0)
    return -1;
  size_t own = m_features.size();
  for (size_t i = 0; i < m_features.size(); i++) {
    if (m_features[i]->GetId() == featureId) {
      own = i;
      break;
    }
  }
  if (own == m_features.size())
    return -1; // no such feature
  std::set<uint64_t> ids = {featureId};
  m_features[own]->VisitOwnedIds([&](uint64_t id) { ids.insert(id); });
  for (size_t i = own + 1; i < m_features.size(); i++) {
    bool consumes = false;
    m_features[i]->VisitFeatureRefs([&](uint64_t id) {
      if (ids.contains(id))
        consumes = true;
    });
    if (consumes)
      return static_cast<int>(i);
  }
  return -1;
}

int Document::OwnerIndex(uint64_t id) const {
  if (id == 0)
    return -1;
  for (size_t i = 0; i < m_features.size(); i++) {
    bool owns = m_features[i]->GetId() == id;
    if (!owns)
      m_features[i]->VisitOwnedIds([&](uint64_t o) { owns = owns || o == id; });
    if (owns)
      return static_cast<int>(i);
  }
  return -1;
}

namespace {

void HashMixU64(size_t& h, uint64_t v) {
  h ^= static_cast<size_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
}

void HashMixStr(size_t& h, const std::string& s) {
  HashMixU64(h, s.size());
  HashMixU64(h, std::hash<std::string>{}(s));
}

size_t SuppressedDepKey(uint64_t featureId) {
  size_t h = 0x517cc1b727220a95ULL;
  HashMixU64(h, featureId);
  HashMixU64(h, 0x73757070ULL); // "supp"
  return h == 0 ? 1 : h;
}

} // namespace

size_t Document::ChainSeed() const {
  size_t chain = 0x9e3779b97f4a7c15ull;
  // The sheet-metal rules seed the chain rather than sitting in any one
  // feature's JSON: every sheet feature reads the gauge, so changing it
  // rebuilds all of them. Seeding is how "invalidate everything" is spelled
  // in a chained cache — and the absent case must hash as absent, or a part
  // that never was sheet metal would pick up a different tip hash and rebuild
  // once for nothing.
  if (m_sheetMetal) {
    const sheet::SheetMetalRules& r = *m_sheetMetal;
    chain = std::hash<std::string>{}(
        std::to_string(chain) + "|sheet|" + r.material + "|" + r.gauge + "|" +
        std::to_string(r.thickness) + "|" + std::to_string(r.bendRadius.value) +
        "|" + std::to_string(r.kFactor.value) + "|" +
        sheet::ReliefStyleName(r.reliefStyle) + "|" +
        std::to_string(r.reliefWidth.value) + "|" +
        std::to_string(r.reliefDepth.value));
  }
  return chain;
}

size_t Document::ChainLink(size_t before, size_t i, std::string* json) const {
  // Fold in the active configuration's effective suppression: the feature
  // JSON encodes only the authored `suppressed` flag, so a config that
  // suppresses feature i (without changing any field value) must still move
  // the cache divergence to i. Parameter overrides invalidate for free —
  // they change the evaluated field values already baked into the JSON.
  // What the feature contributes is KeyOf's (shared with ReplaceFeature).
  // Reference images (v49) are cosmetic sketch underlays contributing no
  // geometry — strip them from the hash input so toggling opacity / moving an
  // image never invalidates the cache and rebuilds downstream features.
  std::string text = KeyOf(*m_features[i], m_print, m_printSettings).dump();
  const size_t h = std::hash<std::string>{}(
      std::to_string(before) + text +
      (EffectiveSuppressed(i) ? "|cfg-suppressed" : ""));
  if (json != nullptr)
    *json = std::move(text);
  return h;
}

size_t Document::RegeneratedCount() const {
  const int marker = EffectiveRollback();
  return marker < 0 ? m_features.size()
                    : std::min(m_features.size(), static_cast<size_t>(marker));
}

bool Document::RenameInPlace(const std::function<void()>& rename) {
  const size_t upTo = RegeneratedCount();
  const auto keys = [&] {
    std::vector<size_t> out(upTo);
    for (size_t i = 0; i < upTo; i++)
      out[i] = ChainLink(i == 0 ? ChainSeed() : out[i - 1], i, nullptr);
    return out;
  };
  // Every value an expression gives, in order: a rename moves none.
  const auto values = [&] {
    std::vector<double> out;
    VisitDocumentExprs([&](const std::string&, const ExprSlot& slot) {
      if (slot.Bound())
        out.push_back(slot.Value());
    });
    return out;
  };
  const std::vector<size_t> was = keys();
  const std::vector<double> valued = values();
  // Only evaluations that are this recipe's: each filed under the key the
  // recipe has now, on an object that holds it.
  bool whole = m_unbuilt.empty() && m_bakedBodies.empty() &&
               m_tipHash == (upTo > 0 ? was.back() : 0);
  for (size_t i = 0; i < upTo && whole; i++)
    whole = m_cache.contains(was[i]) && m_features[i]->DerivedFor() == was[i];

  rename();
  MarkEdited();
  EvaluateParameters();
  EvaluateDocumentExprs();
  for (size_t i = 0; i < upTo; i++)
    m_features[i]->VisitExprs(
        [&](const ExprSlot& slot) { (void)EvaluateSlot(slot, m_symbols); });
  if (!whole || values() != valued)
    return false;

  const std::vector<size_t> now = keys();
  std::unordered_map<size_t, RegenCacheEntry> kept;
  for (size_t i = 0; i < upTo; i++) {
    RegenCacheEntry e = m_cache.at(was[i]);
    // The clone a hit restores from says the old names.
    // (An expression error stamped on the object since is not the
    // evaluation's, so the clone keeps the old one's status.)
    if (e.executed != nullptr) {
      std::shared_ptr<Feature> renamed = m_features[i]->Clone();
      renamed->CopyRegenStatus(*e.executed);
      e.executed = std::move(renamed);
    }
    e.depKey = 0; // worked out again from the new key
    m_features[i]->SetDerivedFor(now[i]);
    kept.insert_or_assign(now[i], std::move(e));
  }
  m_cache = std::move(kept);
  m_chain = now;
  m_selectiveCache.clear();
  m_selectiveChain.clear();
  if (m_bodiesFromBlob != 0)
    m_bodiesFromBlob = upTo > 0 ? now.back() : 0;
  m_tipHash = upTo > 0 ? now.back() : 0;
  return true;
}

void Document::RewriteExprTexts(
    const std::function<std::string(const std::string&)>& rewrite) {
  for (Parameter& p : m_parameters)
    p.expression = rewrite(p.expression);
  VisitDocumentExprs([&](const std::string&, const ExprSlot& slot) {
    if (slot.Bound())
      slot.Expr() = rewrite(slot.Expr());
  });
  for (Configuration& cfg : m_configurations)
    for (auto& [name, expr] : cfg.parameterOverrides)
      expr = rewrite(expr);
  m_configurationsRevision++;
  MarkEdited();
}

bool Document::Regenerate() { return RegenerateImpl(true); }

bool Document::RegeneratePreservingUnchanged() { return RegenerateImpl(false); }

bool Document::RegenerateImpl(bool bumpVersionIfUnchanged) {
  // Deferred while a BulkEdit guard is held: a loader adds N features (and
  // sets rollback, parameters, the active configuration) and gets exactly one
  // regeneration when the guard releases, instead of one per mutation.
  if (m_bulkDepth > 0)
    return true;

  const bool hadVersion = m_version > 0;
  const size_t tipBefore = m_tipHash;
  const bool fromBlobBefore = m_bodiesFromBlob != 0;
  const size_t unbuiltCountBefore = m_unbuilt.size();

  struct FeatureStatusSnap {
    std::string error;
    std::string warning;
    bool afterEarlierFailure = false;
  };
  struct BodyVersionSnap {
    uint64_t createdBy = 0;
    CADShape shape;
    size_t mapCount = 0;
    std::string material;
    bool reference = false;
    std::optional<MassOverride> massOverride;
    glm::vec3 displayColor{0.0f};
    bool hasDisplayColor = false;
    size_t fitBandsCount = 0;
  };
  std::vector<FeatureStatusSnap> featSnap;
  std::vector<BodyVersionSnap> bodySnap;
  if (!bumpVersionIfUnchanged) {
    featSnap.reserve(m_features.size());
    for (const auto& f : m_features)
      featSnap.push_back(
          {f->GetError(), f->GetWarning(), f->ErrorAfterEarlierFailure()});
    bodySnap.reserve(m_bodies.size());
    for (const Body& b : m_bodies)
      bodySnap.push_back({b.createdBy, b.shape, b.elementMap.names.size(),
                          b.material, b.reference, b.massOverride,
                          b.displayColor, b.hasDisplayColor,
                          b.fitBands.size()});
  }

  EvaluateParameters();

  bool allOk = true;
  m_lastStats = {};
  // What this regeneration leaves not built (a heavy feature it stopped at,
  // and what follows it) is decided afresh; the request survives only if it
  // asks for the same evaluation again.
  m_unbuilt.clear();
  const size_t pendingBefore = m_pending ? m_pending->hash : 0;
  std::shared_ptr<heavy::Request> pendingKept = std::move(m_pending);
  m_pending.reset();
  // RequestBuild's feature: asked for by this regeneration, and from then
  // on kept by its request.
  const uint64_t buildAsked = std::exchange(m_buildAsked, 0);
  bool stopped = false;
  const auto settlePending = [&] {
    const size_t now = m_pending ? m_pending->hash : 0;
    if (now != pendingBefore || (now == 0) != (pendingBefore == 0))
      m_pendingSerial++;
  };
  const auto finishRegen = [&](bool ok) {
    bool moved = bumpVersionIfUnchanged || !hadVersion ||
                 m_tipHash != tipBefore || m_lastStats.executed > 0 ||
                 (m_bodiesFromBlob != 0) != fromBlobBefore ||
                 m_unbuilt.size() != unbuiltCountBefore ||
                 (m_pending ? m_pending->hash : 0) != pendingBefore;
    if (!moved) {
      if (m_features.size() != featSnap.size()) {
        moved = true;
      } else {
        for (size_t k = 0; k < m_features.size(); k++) {
          if (m_features[k]->GetError() != featSnap[k].error ||
              m_features[k]->GetWarning() != featSnap[k].warning ||
              m_features[k]->ErrorAfterEarlierFailure() !=
                  featSnap[k].afterEarlierFailure) {
            moved = true;
            break;
          }
        }
      }
    }
    if (!moved) {
      if (m_bodies.size() != bodySnap.size()) {
        moved = true;
      } else {
        for (size_t k = 0; k < m_bodies.size(); k++) {
          const Body& b = m_bodies[k];
          const BodyVersionSnap& s = bodySnap[k];
          if (b.createdBy != s.createdBy || !b.shape.SameGeometryAs(s.shape) ||
              b.elementMap.names.size() != s.mapCount ||
              b.material != s.material || b.reference != s.reference ||
              b.massOverride != s.massOverride ||
              b.displayColor != s.displayColor ||
              b.hasDisplayColor != s.hasDisplayColor ||
              b.fitBands.size() != s.fitBandsCount) {
            moved = true;
            break;
          }
        }
      }
    }
    // What the configurations that are not active evaluate to: a value one
    // of their overrides reads moved, and the copy that shows it is keyed
    // on Version() (docs/variables/README.md#editing-a-project-variable).
    const size_t others = OtherConfigurationsKey();
    if (others != m_otherConfigsKey) {
      if (!bumpVersionIfUnchanged)
        moved = true;
      m_otherConfigsKey = others;
    }
    if (moved)
      m_version++;
    return ok;
  };

  // Appearance stamp (v54): each body carries its creating feature's visual
  // override. A POST-pass keyed on createdBy (rather than plumbing through
  // every Execute signature) — run at every successful exit below, so cached
  // and baked bodies re-stamp too. This is what lets the chain hash STRIP
  // appearance: a recolor re-stamps here without rebuilding any B-Rep.
  //
  // Face overrides (v164) resolve here too, by element name against each
  // body the feature created — including faces a later cut made, which the
  // body's ElementMap names — and follow a face a later feature modified or
  // split (DescendsByModification) to what it became. A name that resolves on
  // none of them is recorded on the feature and reported, never dropped. A
  // feature with no body this time (suppressed, rolled back, failed) reports
  // nothing: its faces are not stale, just absent, and a failure says so
  // itself.
  const auto stampAppearance = [this] {
    std::map<uint64_t, std::set<std::string>> resolved;
    std::set<uint64_t> hasBody;
    for (Body& b : m_bodies) {
      b.faceAppearances.clear();
      const Feature* f = FindFeatureById(b.createdBy);
      if (!f)
        continue;
      b.appearance = f->GetAppearance();
      hasBody.insert(b.createdBy);
      for (const FaceAppearance& fa : f->GetFaceAppearances()) {
        if (const std::optional<int> face = b.elementMap.Resolve(fa.element)) {
          b.faceAppearances[*face] = fa;
          resolved[b.createdBy].insert(fa.element);
          continue;
        }
        // A later feature modified the face (a pocket in a painted top
        // renames it "…;M7") or cut it in pieces: the paint follows it.
        for (const auto& [index, name] : b.elementMap.names)
          if (DescendsByModification(fa.element, name)) {
            b.faceAppearances.try_emplace(index, fa);
            resolved[b.createdBy].insert(fa.element);
          }
      }
    }
    for (const auto& f : m_features) {
      std::vector<std::string> stale;
      if (hasBody.count(f->GetId()) != 0)
        for (const FaceAppearance& fa : f->GetFaceAppearances())
          if (resolved[f->GetId()].count(fa.element) == 0)
            stale.push_back(fa.element);
      f->SetUnresolvedFaceLooks(std::move(stale));
    }
  };
  // Material, for the same reason and by the same key. It used to be stamped
  // only where a body is CREATED, which meant a recolour changed the feature
  // JSON, changed the chain hash, and re-ran every boolean after it: setting
  // one material on the intake manifold cost 42.7 s, and on the cylinder
  // head 17.5 s, for a change its own handler describes as "PBR/albedo but
  // not geometry". Features that work their material out from something
  // other than m_material say so and are left alone.
  const auto stampMaterial = [this] {
    // A feature that stamps its own material does so in Execute, and a
    // material edit is a CACHE HIT (material is out of the chain hash), so
    // Execute does not run: a walnut chess piece derived from the piece part
    // kept the source's empty material and weighed nothing. Its own
    // material, when it has one, is stamped here like everyone else's; a
    // Derived with none takes its source body's back.
    //
    // A feature that RE-OWNS a body (Feature::MaterialSource: a Boolean, a
    // body pattern or mirror, a Split) and sets no material of its own
    // continues its source's, followed back through a chain of them: a steel
    // block unioned with a boss and then subtracted from stays steel, and so
    // does it when the steel is set after the booleans exist, which is a
    // cache hit no Boolean executes for. nullopt where the chain ends at a
    // feature that works its material out itself (a Derived, a Fastener) or
    // at a feature this document does not hold: what Execute stamped, which
    // took the source body's, stands.
    const auto materialOf =
        [this](const Feature* f) -> std::optional<std::string> {
      for (size_t hops = 0; f != nullptr && hops <= m_features.size(); hops++) {
        if (!f->GetMaterial().empty())
          return f->GetMaterial();
        const uint64_t source = f->MaterialSource();
        if (source == 0)
          return f->StampsOwnMaterial() ? std::nullopt
                                        : std::optional<std::string>("");
        f = FindFeatureById(source);
      }
      return std::nullopt;
    };
    // The mass override (MassOverride) by the same key and the same chain
    // (docs/inspect/README.md#mass-overrides). A DENSITY is the stuff's and
    // continues through a re-owning feature as the material does. A MASS is
    // the body's, and follows the body: a Boolean or a Cradle makes its
    // target over (a bought motor drilled for its mounts still weighs its
    // catalogue mass), and a Split shares it among its pieces by volume (a
    // 9 kg tyre split in two is two halves of 9 kg, not two 9 kg halves). A
    // pattern or mirror of it, or a Split further up the chain, is a body
    // whose share cannot be told, and carries no mass. nullopt where the
    // chain ends at a feature that works its material out itself.
    const auto overrideOf =
        [this](const Feature* f,
               const Body& body) -> std::optional<MassOverride> {
      if (f->GetMassOverride().Any())
        return f->GetMassOverride();
      const Feature* first = f; // the feature that made `body`
      bool shareable = true;    // no pattern, no Split but `first`
      for (size_t hops = 0; hops <= m_features.size(); hops++) {
        const uint64_t source = f->MaterialSource();
        if (source == 0)
          return f->StampsOwnMaterial()
                     ? std::nullopt
                     : std::optional<MassOverride>(MassOverride{});
        if (dynamic_cast<const PatternFeature*>(f) != nullptr ||
            (f != first && dynamic_cast<const SplitFeature*>(f) != nullptr))
          shareable = false;
        f = FindFeatureById(source);
        if (f == nullptr)
          return std::nullopt;
        if (f->GetMassOverride().densityKgM3)
          return MassOverride{f->GetMassOverride().densityKgM3, {}};
        if (const std::optional<double> massG = f->GetMassOverride().massG) {
          if (!shareable)
            return MassOverride{};
          if (dynamic_cast<const SplitFeature*>(first) == nullptr)
            return MassOverride{{}, massG};
          double all = 0.0;
          for (const Body& piece : m_bodies)
            if (piece.createdBy == first->GetId() && !piece.reference &&
                piece.shape.IsValid())
              all += piece.shape.Volume();
          const double mine = body.shape.IsValid() ? body.shape.Volume() : 0.0;
          if (!(all > 0.0) || !(mine > 0.0))
            return MassOverride{};
          return MassOverride{{}, *massG * mine / all};
        }
      }
      return std::nullopt;
    };
    for (Body& b : m_bodies) {
      const Feature* f = FindFeatureById(b.createdBy);
      if (f == nullptr) {
        // A body a Template instance's feature made: the instance's own
        // material, when it has one, over what the template saved.
        const int owner = OwnerIndex(b.createdBy);
        if (owner >= 0 && !m_features[owner]->GetMaterial().empty())
          b.material = m_features[owner]->GetMaterial();
        if (owner >= 0 && m_features[owner]->GetMassOverride().Any())
          b.massOverride = m_features[owner]->GetMassOverride();
        continue;
      }
      // A mirror's copy is its seed's reflection: the seed's material and
      // its mass (a mass_g weighs the copy the same, congruent as it is),
      // unless the mirror sets its own (docs/modeling/README.md#mirror).
      if (b.mirrorOf != 0)
        if (const Feature* seed = FindFeatureById(b.mirrorOf)) {
          std::optional<MassOverride> o = f->GetMassOverride().Any()
                                              ? f->GetMassOverride()
                                              : overrideOf(seed, b);
          b.massOverride = o ? *o : MassOverride{};
          if (b.massOverride.massG && b.massShares > 1)
            *b.massOverride.massG *= b.massShares;
          if (!f->GetMaterial().empty())
            b.material = f->GetMaterial();
          else if (const std::optional<std::string> m = materialOf(seed))
            b.material = *m;
          continue;
        }
      // Always written, so a cached body never keeps a cleared override. A
      // Derived copy with none of its own takes its source body's; a chain
      // that ends anywhere else without one has none.
      std::optional<MassOverride> o = overrideOf(f, b);
      // A seed fused with its own reflection is two congruent shares.
      if (o && o->massG && b.massShares > 1)
        *o->massG *= b.massShares;
      if (!o) {
        o = MassOverride{};
        if (const auto* d = dynamic_cast<const DerivedFeature*>(f))
          for (const DerivedBody& sb : d->snapshot)
            if (sb.name == b.name) {
              o = sb.massOverride;
              break;
            }
      }
      b.massOverride = *o;
      if (!f->StampsOwnMaterial() || !f->GetMaterial().empty()) {
        if (const std::optional<std::string> m = materialOf(f))
          b.material = *m;
        continue;
      }
      // The copy carries the source body's name (DerivedFeature::Execute).
      if (const auto* d = dynamic_cast<const DerivedFeature*>(f))
        for (const DerivedBody& sb : d->snapshot)
          if (sb.name == b.name) {
            b.material = sb.material;
            break;
          }
    }
  };
  const auto stampReference = [this] {
    if (!m_reference)
      return;
    for (Body& b : m_bodies)
      if (!b.reference) {
        b.reference = true;
        b.referenceFromPart = true;
      }
  };

  // Rollback bar: only the prefix regenerates; the tail keeps its params but
  // contributes nothing (and holds no stale errors).
  const size_t upTo = RegeneratedCount();
  for (size_t i = upTo; i < m_features.size(); i++) {
    m_features[i]->ClearError();
    m_features[i]->ClearWarning();
    // Its object no longer holds an evaluation: rolling forward restores
    // the cached one, errors and all.
    m_features[i]->SetDerivedFor(0);
  }

  // Refresh expression-driven fields before hashing: the serialized feature
  // (with evaluated values) is exactly the state that determines outputs
  // (the F1 contract), so it is what the cache keys on. Failed evaluations
  // keep the field's last good value as the RENDERED fallback, but — Phase V
  // fail-loud — surface the failure as a feature error instead of silently
  // drilling the literal twin (the "unknown variable" 1 mm-hole bug). Applied
  // after the execute loop below (a rebuilt feature ClearError()s first), so
  // the message survives; it is also why it must cover cached features whose
  // unchanged literal never re-executes.
  // The rules and the tolerances first: the sheet's seed the chain below.
  EvaluateDocumentExprs();
  std::vector<std::string> exprErr(upTo);
  for (size_t i = 0; i < upTo; i++) {
    m_features[i]->VisitExprs([&, i](const ExprSlot& slot) {
      std::string why;
      // The ExprError message distinguishes the case ("unknown variable
      // 'bore'" vs. a parse / division error); first failure per feature
      // wins.
      if (!EvaluateSlot(slot, m_symbols, &why) && exprErr[i].empty())
        exprErr[i] = why;
    });
  }

  // Incremental regeneration (R3): chain hashes make any change invalidate
  // everything after it — editing feature k re-runs [k, N) at most. Precise
  // dependency tracking is deliberately v2: a matching hash implies identical
  // inputs all the way down, hence an identical evaluation, which a hit
  // restores (feature state included, Feature::CopyDerivedState).
  std::vector<size_t> hashes(upTo);
  const size_t seed = ChainSeed();
  std::vector<std::string> evalJson(upTo);
  // Feature i's link of the chain, from the link before it.
  const auto link = [&](size_t before, size_t i) {
    return ChainLink(before, i, &evalJson[i]);
  };
  for (size_t i = 0; i < upTo; i++)
    hashes[i] = link(i == 0 ? seed : hashes[i - 1], i);
  m_tipHash = upTo > 0 ? hashes[upTo - 1] : 0;
  // A feature whose evaluation writes into what it is keyed on what its
  // inputs fix (Feature::RecordsWhatItIsKeyedOn: a direct edit records the
  // fingerprint of an imported face the first time it sees it,
  // docs/modeling/README.md#direct-edit) is keyed afresh on what it now
  // says, and so is every link after it, the evaluation filed under both
  // keys. Keyed only on what it said before, the next regeneration missed
  // and built it, and everything after it, again: an Offset Face on a
  // 291-face import, twice.
  const auto rekey = [&](size_t i) {
    if (!m_features[i]->RecordsWhatItIsKeyedOn())
      return;
    const size_t now = link(i == 0 ? seed : hashes[i - 1], i);
    if (now == hashes[i])
      return;
    if (const auto it = m_cache.find(hashes[i]); it != m_cache.end())
      m_cache.insert_or_assign(now, it->second);
    m_features[i]->SetDerivedFor(now);
    hashes[i] = now;
    for (size_t j = i + 1; j < upTo; j++)
      hashes[j] = link(hashes[j - 1], j);
  };

  // Baked geometry: if the blob the loader adopted describes exactly this
  // feature list, install it and execute nothing. The regen cache holds no
  // evaluation of it, so the first edit rebuilds from the start — the trade in
  // docs/versioning/README.md#baked-geometry. Either way the hand-off is
  // consumed here, so a later edit can never resurrect it.
  if (!m_bakedBodies.empty()) {
    std::vector<Body> baked = std::move(m_bakedBodies);
    const size_t bakedHash = m_bakedHash;
    std::map<uint64_t, std::string> bakedWarnings = std::move(m_bakedWarnings);
    std::string bakedSource = std::move(m_bakedSource);
    m_bakedSource.clear();
    m_bakedBodies.clear();
    m_bakedHash = 0;
    m_bakedWarnings.clear();
    if (bakedHash != 0 && bakedHash == m_tipHash && m_cache.empty()) {
      m_bodies = std::move(baked);
      m_bodiesFromBlob = bakedHash;
      m_bodiesBlobSource = std::move(bakedSource);
      m_lastStats.cached = upTo;
      // A bake from before the marks followed their faces holds the old
      // names.
      FollowModifiedFaces(m_bodies);
      // Seed the regen cache so a LATER regeneration (the UI syncs, the RPC
      // layer, an unrelated document-version bump) is free too — without it,
      // the next Regenerate found an empty cache and rebuilt everything the
      // blob had just saved us. Only the tip entry carries bodies; the rest
      // are hashes with bodiesValid=false, which is what makes an edit
      // anywhere in the history fall back to a full rebuild.
      //
      // None of them holds a clone: nothing executed, so each object's
      // derived state is what a bake leaves (none, a datum's below), and
      // DerivedFor says the entry may be used only while that stays so.
      m_cache.clear();
      m_chain = hashes;
      for (size_t i = 0; i + 1 < upTo; i++)
        m_cache[hashes[i]] = {{}, /*bodiesValid=*/false, nullptr, 0};
      // Each body's OWN reference flag: a bake writes that one, and a copy
      // (CopyWithGeometry) hands over bodies the part's flag stamped, which
      // say so (referenceFromPart). The part's flag goes back on below
      // (stampReference). Rebuilt from Derived features alone, a ConvexHull
      // envelope or a mirror's ghost came back as matter when the part's
      // flag went off.
      for (Body& b : m_bodies)
        if (b.referenceFromPart) {
          b.reference = false;
          b.referenceFromPart = false;
        }
      if (upTo > 0)
        m_cache[hashes[upTo - 1]] = {m_bodies, /*bodiesValid=*/true, nullptr,
                                     0};
      for (size_t i = 0; i < upTo; i++)
        m_features[i]->SetDerivedFor(hashes[i]);
      // Restore the advice the features gave when this geometry was built:
      // nothing executed, so nothing would have raised it again.
      for (const auto& [id, text] : bakedWarnings) {
        if (Feature* f = FindFeatureById(id))
          f->SetWarning(text);
      }
      // ...but a DATUM's output is not a body, so the bake does not carry it
      // (Feature::IsDatum). Execute those against the bodies just installed —
      // in list order, so a frame offset from another frame reads a resolved
      // parent. Skipping this left every datum at its default: a mate
      // anchored to a Frame resolved to the identity and placed the part at
      // the origin, on a document that had just been saved correct.
      size_t datums = 0;
      bool datumsOk = true;
      for (size_t i = 0; i < upTo; i++) {
        // A Template instance's Frames are datums too: the Frames it
        // publishes (docs/modeling/templates.md#published-frames).
        auto* instance = dynamic_cast<TemplateFeature*>(m_features[i].get());
        const bool publishes =
            instance != nullptr &&
            std::any_of(instance->definition.features.begin(),
                        instance->definition.features.end(),
                        [](const nlohmann::json& f) {
                          return f.value("type", std::string{}) == "Frame";
                        });
        if ((!m_features[i]->IsDatum() && !publishes) || EffectiveSuppressed(i))
          continue;
        m_features[i]->ClearError();
        RegenContext ctx{m_bodies,  m_features,
                         i,         &m_symbols,
                         &m_assets, m_sheetMetal ? &*m_sheetMetal : nullptr};
        ctx.configuration = ActiveConfig();
        ctx.print = m_print ? &*m_print : nullptr;
        ctx.printUp = PrintUp(m_printSettings);
        datums++;
        if (publishes) {
          if (!instance->ExecuteDatums(ctx))
            datumsOk = false;
          continue;
        }
        if (!ExecuteNoting(*m_features[i], ctx)) {
          if (m_features[i]->GetError().empty())
            m_features[i]->SetError("regeneration failed");
          datumsOk = false;
        }
      }
      m_lastStats.executed = datums;
      m_lastStats.cached = upTo - datums;
      LOG_INFO("Loaded baked geometry ({} bodies): {} features, {} datums "
               "executed, {} advisories restored",
               m_bodies.size(), upTo, datums, bakedWarnings.size());
      stampAppearance();
      stampMaterial();
      fitband::Stamp(*this, m_bodies);
      stampReference();
      settlePending();
      return finishRegen(datumsOk);
    }
    LOG_INFO("Baked geometry does not match the recipe; rebuilding");
  }

  // Each feature is a lookup of its chain hash, so a hit is a hit wherever
  // the entry came from: the current history, or one an undo or a value set
  // back has just returned to. Once the chain diverges it cannot re-converge
  // (the hash folds everything before it), so a run is hits up to the edit,
  // then all hits (a state seen before) or all misses.
  //
  // `input` is feature i's input: m_bodies, or the entry that last hit,
  // copied out only when something executes or at the end (a copy per hit
  // would be a copy of every element map per feature). Null after a bake's
  // placeholder, which knows its hash but not its bodies: a feature that
  // must execute there cannot, and the pass restarts with every feature
  // executing, as a bake's first edit always has.
  // A part that builds off the frame stops at feature i: it is Building
  // (or Cancelled), everything after it Waiting, the bodies those before
  // it, and a request -- the kept one when it asks for the same evaluation
  // -- says what to build (docs/ui/long-operations.md#heavy-features).
  const auto stopAt = [&](size_t i, bool cancelled) {
    Feature& f = *m_features[i];
    const size_t h = hashes[i];
    f.ClearError();
    f.ClearWarning();
    f.SetDerivedFor(0);
    m_unbuilt[f.GetId()] =
        cancelled ? BuildState::Cancelled : BuildState::Building;
    for (size_t j = i + 1; j < upTo; j++) {
      m_features[j]->ClearError();
      m_features[j]->ClearWarning();
      m_features[j]->SetDerivedFor(0);
      m_unbuilt[m_features[j]->GetId()] = BuildState::Waiting;
    }
    if (!cancelled) {
      if (pendingKept && pendingKept->hash == h &&
          pendingKept->featureId == f.GetId()) {
        pendingKept->index = i;
        m_pending = std::move(pendingKept);
      } else {
        // Where it stopped and what the feature reads; the job's copy of
        // the part is made when it starts (SnapshotRest).
        auto req = std::make_shared<heavy::Request>();
        req->index = i;
        req->featureId = f.GetId();
        req->featureName = f.GetName();
        req->hash = h;
        req->estimateS = f.BuildCostS(m_bodies, m_print ? &*m_print : nullptr);
        req->input = m_bodies;
        m_pending = std::move(req);
      }
    }
    LOG_INFO("Feature '{}' {} off the frame; {} feature(s) after it wait",
             f.GetName(),
             cancelled ? "is not built (its build was cancelled)" : "builds",
             upTo - i - 1);
    stopped = true;
  };

  bool chainOk = true;
  for (bool executeAll : {false, true}) {
    chainOk = true;
    m_lastStats = {};
    m_bodies.clear();
    m_selectiveChain.clear();
    const std::vector<Body>* input = &m_bodies;
    const RegenCacheEntry* lastCacheHit = nullptr;
    size_t lastHitHash = 0;
    bool anyFailedYet = false;
    bool restart = false;

    std::unordered_map<uint64_t, size_t> depKeys;
    std::unordered_map<uint64_t, uint64_t> ownerOf; // owned id -> owner's
    for (const auto& feat : m_features)
      feat->VisitOwnedIds([&](uint64_t o) {
        if (o != feat->GetId())
          ownerOf.emplace(o, feat->GetId());
      });
    std::unordered_map<uint64_t, const Feature*> featuresById;
    std::unordered_map<uint64_t, size_t> bodyKeys;

    const auto snapshotBodyKeys = [&] {
      std::vector<std::pair<uint64_t, size_t>> out;
      out.reserve(bodyKeys.size());
      for (const auto& [ownerId, key] : bodyKeys)
        out.emplace_back(ownerId, key);
      return out;
    };
    const auto materializeBodyKeys = [&] {
      bodyKeys.clear();
      if (lastCacheHit != nullptr) {
        for (const auto& [ownerId, key] : lastCacheHit->bodyKeys)
          bodyKeys.emplace(ownerId, key);
        for (const Body& b : m_bodies)
          if (bodyKeys.find(b.createdBy) == bodyKeys.end())
            bodyKeys.emplace(b.createdBy, lastHitHash);
      }
    };
    struct BodyDiffSnap {
      uint64_t createdBy = 0;
      CADShape shape;
      size_t mapCount = 0;
    };
    const auto snapshotBodiesForDiff = [&] {
      std::vector<BodyDiffSnap> snap;
      snap.reserve(m_bodies.size());
      for (const Body& b : m_bodies)
        snap.push_back({b.createdBy, b.shape, b.elementMap.names.size()});
      return snap;
    };
    const auto updateBodyKeysFromBefore =
        [&](const std::vector<BodyDiffSnap>& before, size_t stepHash) {
          std::unordered_set<uint64_t> present;
          present.reserve(m_bodies.size());
          for (const Body& b : m_bodies)
            present.insert(b.createdBy);
          for (auto it = bodyKeys.begin(); it != bodyKeys.end();) {
            if (present.count(it->first) == 0)
              it = bodyKeys.erase(it);
            else
              ++it;
          }
          for (uint64_t cid : present) {
            size_t bi = 0;
            bool same = bodyKeys.count(cid) != 0;
            for (const Body& b : m_bodies) {
              if (b.createdBy != cid)
                continue;
              while (bi < before.size() && before[bi].createdBy != cid)
                bi++;
              if (bi >= before.size() ||
                  !b.shape.SameGeometryAs(before[bi].shape) ||
                  b.elementMap.names.size() != before[bi].mapCount) {
                same = false;
                break;
              }
              bi++;
            }
            if (same) {
              while (bi < before.size() && before[bi].createdBy != cid)
                bi++;
              if (bi < before.size())
                same = false;
            }
            if (!same)
              bodyKeys[cid] = stepHash;
          }
        };
    const auto computeSelKey = [&](size_t idx, bool suppressed) -> size_t {
      const Feature& feat = *m_features[idx];
      if (suppressed)
        return SuppressedDepKey(feat.GetId());
      const Feature::RegenDependency kind = feat.DependencyKind();
      if (kind == Feature::RegenDependency::FullChain)
        return hashes[idx];
      size_t key = 0xcbf29ce484222325ULL;
      HashMixU64(key, static_cast<uint64_t>(kind));
      HashMixU64(key, feat.GetId());
      HashMixStr(key, evalJson[idx]);
      const auto mixDepKey = [&](uint64_t refId) {
        auto dit = depKeys.find(refId);
        // An id a Template instance owns (a Frame it publishes) changes
        // with the instance.
        if (dit == depKeys.end())
          if (const auto o = ownerOf.find(refId); o != ownerOf.end())
            dit = depKeys.find(o->second);
        HashMixU64(key, dit != depKeys.end() ? 1ULL : 0ULL);
        if (dit != depKeys.end())
          HashMixU64(key, dit->second);
      };
      const auto mixBodyKey = [&](uint64_t ownerId) {
        const auto bit = bodyKeys.find(ownerId);
        HashMixU64(key, bit != bodyKeys.end() ? 1ULL : 0ULL);
        if (bit != bodyKeys.end())
          HashMixU64(key, bit->second);
      };
      if (kind == Feature::RegenDependency::DatumFree) {
        feat.VisitFeatureRefs([&](uint64_t refId) {
          HashMixU64(key, refId);
          mixDepKey(refId);
        });
      } else if (kind == Feature::RegenDependency::PipeNewBody) {
        const auto& pipe = static_cast<const PipeFeature&>(feat);
        HashMixU64(key, pipe.pathId);
        mixDepKey(pipe.pathId);
      } else { // CopeTarget
        const auto& cope = static_cast<const CopeFeature&>(feat);
        HashMixU64(key, cope.memberId);
        mixDepKey(cope.memberId);
        mixBodyKey(cope.memberId);
        HashMixU64(key, cope.against.size());
        for (uint64_t refId : cope.against) {
          HashMixU64(key, refId);
          const auto fit = featuresById.find(refId);
          const bool isPipe =
              fit != featuresById.end() &&
              dynamic_cast<const PipeFeature*>(fit->second) != nullptr;
          HashMixU64(key, isPipe ? 1ULL : 0ULL);
          mixDepKey(refId);
          if (!isPipe)
            mixBodyKey(refId);
        }
        HashMixU64(key, cope.mitre.size());
        for (uint64_t refId : cope.mitre) {
          HashMixU64(key, refId);
          mixDepKey(refId);
        }
      }
      return key == 0 ? 1 : key;
    };

    for (size_t i = 0; i < upTo && !restart; i++) {
      Feature& f = *m_features[i];
      const size_t h = hashes[i];
      const bool suppressed = EffectiveSuppressed(i);
      const Feature::RegenDependency depKind =
          suppressed ? Feature::RegenDependency::FullChain : f.DependencyKind();
      const auto it = executeAll ? m_cache.end() : m_cache.find(h);
      // A clone restores whatever the object last executed; without one the
      // object itself must already be this evaluation (the bake's entries).
      if (it != m_cache.end() &&
          (suppressed || it->second.executed != nullptr ||
           f.DerivedFor() == h)) {
        RegenCacheEntry& e = it->second;
        bool restored = false;
        e.lastUse = ++m_regenClock;
        if (suppressed) {
          f.ClearError();
          f.ClearWarning();
        } else if (e.executed != nullptr && f.DerivedFor() != h) {
          f.CopyDerivedState(*e.executed);
          restored = true;
        } else if (e.executed != nullptr) {
          f.CopyRegenStatus(*e.executed);
        }
        f.SetDerivedFor(h);
        input = e.bodiesValid ? &e.bodiesAfter : nullptr;
        lastCacheHit = &e;
        lastHitHash = h;
        // The evaluation restored may be one that recorded what the object
        // had not (another document's, AdoptEvaluations).
        if (restored)
          rekey(i);
        const size_t curDepKey =
            e.depKey != 0 ? e.depKey : computeSelKey(i, suppressed);
        depKeys[f.GetId()] =
            depKind == Feature::RegenDependency::FullChain && !suppressed
                ? hashes[i]
                : curDepKey;
        featuresById[f.GetId()] = &f;
        if (!suppressed && depKind != Feature::RegenDependency::FullChain)
          m_selectiveChain.push_back({f.GetId(), curDepKey});
        m_lastStats.cached++;
        // Errors from the evaluation that made the entry still count
        // against the result.
        if (!f.GetError().empty()) {
          chainOk = false;
          anyFailedYet = true;
        }
        continue;
      }
      if (input == nullptr) {
        restart = true;
        break;
      }
      if (input != &m_bodies) {
        m_bodies = *input;
        input = &m_bodies;
        materializeBodyKeys();
      }
      // A heavy feature (Feature::MayBuildOffFrame): a build another
      // document, a job or an earlier history already paid for is installed
      // like a hit; a document that builds off the frame stops here and asks
      // for one (docs/ui/long-operations.md#heavy-features).
      if (!suppressed)
        f.SeeAssets(m_assets);
      const bool heavyHere =
          !suppressed &&
          heavy::BuildsOffFrame(f, m_bodies, m_print ? &*m_print : nullptr);
      if (heavyHere) {
        if (std::optional<heavy::Built> built = heavy::Find(h)) {
          const std::vector<BodyDiffSnap> beforeHeavy = snapshotBodiesForDiff();
          m_bodiesFromBlob = 0;
          m_bodiesBlobSource.clear();
          m_bodies = built->bodiesAfter;
          f.CopyDerivedState(*built->executed);
          f.SetDerivedFor(h);
          updateBodyKeysFromBefore(beforeHeavy, h);
          depKeys[f.GetId()] = h;
          featuresById[f.GetId()] = &f;
          m_cache.insert_or_assign(
              h, RegenCacheEntry{m_bodies, true, built->executed,
                                 ++m_regenClock, h, snapshotBodyKeys()});
          rekey(i);
          depKeys[f.GetId()] = hashes[i];
          m_lastStats.cached++;
          if (!f.GetError().empty()) {
            f.SetErrorAfterEarlierFailure(anyFailedYet);
            chainOk = false;
            anyFailedYet = true;
          }
          continue;
        }
        if (m_buildsOffFrame) {
          stopAt(i, m_cancelledBuilds.count(h) != 0);
          break;
        }
      }

      const bool useSelective =
          !suppressed && depKind != Feature::RegenDependency::FullChain &&
          !heavyHere;
      const size_t selKey =
          useSelective ? computeSelKey(i, false)
                       : (suppressed ? SuppressedDepKey(f.GetId()) : h);
      const SelectiveCacheKey sKey{f.GetId(), selKey};
      if (!executeAll && useSelective &&
          m_kernelFaulted.count(f.GetId()) == 0) {
        const auto selIt = m_selectiveCache.find(sKey);
        if (selIt != m_selectiveCache.end() &&
            selIt->second.executed != nullptr) {
          bool hitValid = true;
          auto memberIt = m_bodies.end();
          if (depKind == Feature::RegenDependency::CopeTarget &&
              selIt->second.modifiedBody) {
            const uint64_t mid = static_cast<const CopeFeature&>(f).memberId;
            memberIt =
                std::find_if(m_bodies.begin(), m_bodies.end(),
                             [&](const Body& b) { return b.createdBy == mid; });
            hitValid =
                selIt->second.body.has_value() && memberIt != m_bodies.end();
          }
          if (hitValid) {
            m_bodiesFromBlob = 0;
            m_bodiesBlobSource.clear();
            selIt->second.lastUse = ++m_regenClock;
            f.CopyDerivedState(*selIt->second.executed);
            f.SetDerivedFor(h);
            if (depKind == Feature::RegenDependency::PipeNewBody) {
              if (selIt->second.body) {
                m_bodies.push_back(*selIt->second.body);
                bodyKeys[f.GetId()] = selKey;
              }
            } else if (depKind == Feature::RegenDependency::CopeTarget &&
                       selIt->second.modifiedBody) {
              memberIt->shape = selIt->second.body->shape;
              memberIt->elementMap = selIt->second.body->elementMap;
              FollowModifiedFaces(m_bodies);
              bodyKeys[memberIt->createdBy] = selKey;
            }
            depKeys[f.GetId()] = selKey;
            featuresById[f.GetId()] = &f;
            m_selectiveChain.push_back(sKey);
            m_lastStats.cached++;
            if (!f.GetError().empty()) {
              f.SetErrorAfterEarlierFailure(anyFailedYet);
              chainOk = false;
              anyFailedYet = true;
            }
            m_cache.insert_or_assign(
                h, RegenCacheEntry{m_bodies, true, selIt->second.executed,
                                   ++m_regenClock, selKey, snapshotBodyKeys()});
            continue;
          }
        }
      }

      // Not a heavy feature, but not executed here either: one whose build
      // was cancelled, the one the kept request or RequestBuild asks for,
      // and -- in the regeneration that lands a job -- one the job did not
      // build (an edit made while it built changed it). A landing never
      // executes what follows on the frame.
      if (m_buildsOffFrame && !suppressed && !heavyHere) {
        const bool cancelled = m_cancelledBuilds.count(h) != 0;
        const bool kept = pendingKept && pendingKept->hash == h &&
                          pendingKept->featureId == f.GetId();
        const bool landing = m_landing != nullptr && m_landing->count(h) == 0;
        if (cancelled || kept || landing || buildAsked == f.GetId()) {
          stopAt(i, cancelled);
          break;
        }
      }
      // A build off the frame (heavy::Run) stops on its cancel between
      // features, and moves its progress to this one.
      if (!heavy::AtFeature(i, upTo)) {
        stopped = true;
        break;
      }

      m_bodiesFromBlob = 0; // executed: the bodies are this build's now
      m_bodiesBlobSource.clear();
      f.ClearError();
      f.ClearWarning();
      bool faulted = false;
      bool execOk = true;
      std::vector<BodyDiffSnap> beforeExec;
      const size_t bodiesBeforeCount = m_bodies.size();
      if (!suppressed) {
        if (depKind == Feature::RegenDependency::FullChain)
          beforeExec = snapshotBodiesForDiff();
        RegenContext ctx{m_bodies,  m_features,
                         i,         &m_symbols,
                         &m_assets, m_sheetMetal ? &*m_sheetMetal : nullptr};
        ctx.configuration = ActiveConfig();
        ctx.print = m_print ? &*m_print : nullptr;
        ctx.printUp = PrintUp(m_printSettings);
        m_lastStats.executed++;
        const unsigned faultsBefore = occsig::FaultCount();
        try {
          execOk = ExecuteNoting(f, ctx);
        } catch (const std::exception& e) {
          if (!heavy::InBuild())
            throw;
          f.SetError(e.what());
          execOk = false;
        }
        faulted = occsig::FaultCount() != faultsBefore;
        if (faulted) {
          // A fault long-jumped out of the kernel's frames: what the cache
          // holds was built on the same heap. Drop it all, and do not cache
          // this evaluation either.
          m_kernelFaulted.insert(f.GetId());
          m_cache.clear();
          m_selectiveCache.clear();
          m_selectiveChain.clear();
          LOG_WARN("Feature '{}': a kernel fault was caught ({} this "
                   "session); the regen cache is dropped",
                   f.GetName(), occsig::FaultCount());
        } else {
          m_kernelFaulted.erase(f.GetId());
        }
        if (!execOk) {
          if (f.GetError().empty()) {
            f.SetError("regeneration failed");
          }
          // A failure downstream of another failure is usually collateral —
          // tag it so clients can point at the first red feature.
          f.SetErrorAfterEarlierFailure(anyFailedYet);
          anyFailedYet = true;
          // Continue past the failure (R1): the broken feature contributes
          // nothing; downstream features see the bodies as of this point
          // and fail on their own if they referenced its outputs.
          LOG_ERROR("Feature '{}' failed to regenerate: {}", f.GetName(),
                    f.GetError());
          chainOk = false;
        }
        FollowModifiedFaces(m_bodies);
      }
      f.SetDerivedFor(h);
      if (!faulted) {
        if (!suppressed) {
          if (depKind == Feature::RegenDependency::FullChain) {
            updateBodyKeysFromBefore(beforeExec, h);
          } else if (depKind == Feature::RegenDependency::PipeNewBody) {
            if (execOk && m_bodies.size() > bodiesBeforeCount &&
                m_bodies.back().createdBy == f.GetId())
              bodyKeys[f.GetId()] = selKey;
          } else if (depKind == Feature::RegenDependency::CopeTarget) {
            if (execOk)
              bodyKeys[static_cast<const CopeFeature&>(f).memberId] = selKey;
          }
        }
        depKeys[f.GetId()] = selKey;
        featuresById[f.GetId()] = &f;

        std::shared_ptr<const Feature> cloned;
        if (!suppressed)
          cloned = std::shared_ptr<const Feature>(f.Clone());
        if (useSelective) {
          SelectiveCacheEntry sEntry;
          sEntry.ok = execOk;
          sEntry.executed = cloned;
          sEntry.lastUse = m_regenClock + 1;
          if (depKind == Feature::RegenDependency::PipeNewBody && execOk &&
              m_bodies.size() > bodiesBeforeCount &&
              m_bodies.back().createdBy == f.GetId()) {
            sEntry.modifiedBody = true;
            sEntry.body = m_bodies.back();
          } else if (depKind == Feature::RegenDependency::CopeTarget &&
                     execOk) {
            const uint64_t mid = static_cast<const CopeFeature&>(f).memberId;
            const auto member =
                std::find_if(m_bodies.begin(), m_bodies.end(),
                             [&](const Body& b) { return b.createdBy == mid; });
            if (member != m_bodies.end()) {
              Body cachedBody{member->name, member->shape, member->material,
                              member->createdBy};
              cachedBody.elementMap = member->elementMap;
              sEntry.modifiedBody = true;
              sEntry.body = std::move(cachedBody);
            }
          }
          m_selectiveCache.insert_or_assign(sKey, std::move(sEntry));
          m_selectiveChain.push_back(sKey);
        }

        m_cache.insert_or_assign(h, RegenCacheEntry{m_bodies, true, cloned,
                                                    ++m_regenClock, selKey,
                                                    snapshotBodyKeys()});
        if (!suppressed) {
          rekey(i);
          if (depKind == Feature::RegenDependency::FullChain)
            depKeys[f.GetId()] = hashes[i];
        }
        // A heavy feature built inline (a copy, a test, a worker's load):
        // filed where every other document of the session finds it.
        if (heavyHere) {
          heavy::Put({h, m_bodies, m_cache.at(h).executed});
          if (hashes[i] != h)
            heavy::Put({hashes[i], m_bodies, m_cache.at(h).executed});
        }
      }
    }
    if (!restart && input != nullptr) {
      if (input != &m_bodies)
        m_bodies = *input;
      break;
    }
    // Only a bake's placeholders can get here, and a full rebuild replaces
    // every one of them.
    LOG_INFO("Regeneration resumes from baked geometry; rebuilding");
  }
  if (!chainOk)
    allOk = false;
  // A list that stopped at a heavy feature has no tip: nothing may bake it
  // or hand its bodies to a copy as the recipe's answer.
  m_tipHash = upTo > 0 && !stopped ? hashes[upTo - 1] : 0;
  settlePending();
  // The current chain. Entries past the rollback bar stay in it while the
  // features before the bar are unchanged, so rolling forward is instant.
  if (m_chain.size() < upTo ||
      !std::equal(hashes.begin(), hashes.end(), m_chain.begin()))
    m_chain = hashes;
  EvictRegenCache();

  // Fail-loud (Phase V): stamp the expression-resolution failures collected in
  // the refresh pass. Applied here — after Execute — so a rebuilt feature's
  // ClearError()/regen error takes precedence and this only fills in features
  // that regenerated cleanly on their stale literal (the visible-but-rendering
  // case). The feature error is transient (not serialized, not hashed), so it
  // never perturbs the cache.
  for (size_t i = 0; i < upTo; i++) {
    if (!exprErr[i].empty() && m_features[i]->GetError().empty() &&
        m_unbuilt.count(m_features[i]->GetId()) == 0) {
      m_features[i]->SetError(exprErr[i]);
      allOk = false;
    }
  }
  stampAppearance();
  stampMaterial();
  // The size bands its round faces carry (core/FitBands.h): read from the
  // tolerances and the print process, which are outside the chain hash, so
  // like the appearance they are stamped here and not by a feature.
  fitband::Stamp(*this, m_bodies);
  stampReference();
  return finishRegen(allOk);
}

// The current chain plus about two alternatives for the whole list, more
// for edits low in it. An entry costs what its feature made and nothing it
// passed through (bodies are shared shapes), so this bounds memory at a few
// times one full chain.
//
// A route's part is the exception: every new pose of what the route passes
// writes it a new run, and each kept evaluation of its tube holds the tube
// and its tessellation: 256 of them a part grew the FS car's app by tens of
// MB a pose of the steering rack, for evaluations nothing asks for again. It
// keeps the runs its route remembers (RouteActions.cpp's kRecentRuns, 4) and
// the current one, which is all a pose seen before can find
// (docs/assemblies/routing.md#a-pose-seen-before).
size_t Document::RegenCacheCap() const {
  if (TestNoRegenCache())
    return 0;
  if (m_routeOwner.route != 0)
    return 5 * m_features.size();
  return std::max<size_t>(256, 3 * m_features.size());
}

void Document::EvictRegenCache() {
  const size_t cap = RegenCacheCap();
  if (m_cache.size() > cap) {
    const std::unordered_set<size_t> current(m_chain.begin(), m_chain.end());
    std::vector<std::pair<uint64_t, size_t>> others; // lastUse, hash
    for (const auto& [hash, entry] : m_cache)
      if (current.count(hash) == 0)
        others.emplace_back(entry.lastUse, hash);
    std::sort(others.begin(), others.end());
    const size_t excess = std::min(m_cache.size() - cap, others.size());
    for (size_t i = 0; i < excess; i++)
      m_cache.erase(others[i].second);
  }
  if (m_selectiveCache.size() > cap) {
    const std::unordered_set<SelectiveCacheKey, SelectiveCacheKeyHash> current(
        m_selectiveChain.begin(), m_selectiveChain.end());
    std::vector<std::pair<uint64_t, SelectiveCacheKey>> others;
    for (const auto& [key, entry] : m_selectiveCache)
      if (current.count(key) == 0)
        others.emplace_back(entry.lastUse, key);
    std::sort(others.begin(), others.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    const size_t excess =
        std::min(m_selectiveCache.size() - cap, others.size());
    for (size_t i = 0; i < excess; i++)
      m_selectiveCache.erase(others[i].second);
  }
}

const Parameter* Document::FindParameter(const std::string& name) const {
  for (const Parameter& p : m_parameters) {
    if (p.name == name) {
      return &p;
    }
  }
  return nullptr;
}

const Tolerance* Document::FindTolerance(uint64_t id) const {
  for (const Tolerance& t : m_tolerances)
    if (t.id == id)
      return &t;
  return nullptr;
}

const Tolerance* Document::ToleranceFor(const ElementRef& ref) const {
  if (!ref.IsSet())
    return nullptr;
  for (const Tolerance& t : m_tolerances)
    if (!t.IsDistance() && t.ref.featureId == ref.featureId &&
        t.ref.name == ref.name)
      return &t;
  return nullptr;
}

const Tolerance* Document::ToleranceForSubject(const ElementRef& ref,
                                               const ElementRef& ref2) const {
  for (const Tolerance& t : m_tolerances)
    if (t.ref.featureId == ref.featureId && t.ref.name == ref.name &&
        t.ref2.featureId == ref2.featureId && t.ref2.name == ref2.name)
      return &t;
  return nullptr;
}

const Tolerance& Document::SetTolerance(Tolerance t) {
  MarkEdited();
  // A band edited on the same subject is the same tolerance: it keeps its
  // id, so a stack or a requirement that names it follows the edit rather
  // than losing its term.
  if (t.id == 0)
    if (const Tolerance* same = ToleranceForSubject(t.ref, t.ref2))
      t.id = same->id;
  if (t.id == 0)
    t.id = m_nextId++;
  else
    EnsureNextIdAtLeast(t.id + 1);
  // Upsert by SUBJECT, not by id: the same face cannot carry two sizes, and
  // the same ordered pair of faces cannot be two distances apart. A face's own
  // size and a distance measured from it are different subjects, so they
  // coexist. Replacing in place keeps list order stable for a UI listing them.
  Tolerance* stored = nullptr;
  for (Tolerance& existing : m_tolerances) {
    if (&existing == ToleranceForSubject(t.ref, t.ref2)) {
      existing = std::move(t);
      stored = &existing;
      break;
    }
  }
  if (stored == nullptr) {
    m_tolerances.push_back(std::move(t));
    stored = &m_tolerances.back();
  }
  // A tolerance rebuilds nothing, but it is a size band the contact checks
  // read off the bodies (core/FitBands.h).
  fitband::Stamp(*this, m_bodies);
  return *stored;
}

bool Document::RemoveTolerance(uint64_t id) {
  for (auto it = m_tolerances.begin(); it != m_tolerances.end(); ++it) {
    if (it->id == id) {
      m_tolerances.erase(it);
      MarkEdited();
      fitband::Stamp(*this, m_bodies);
      return true;
    }
  }
  return false;
}

void Document::RestoreTolerance(Tolerance t) {
  EnsureNextIdAtLeast(t.id + 1);
  m_tolerances.push_back(std::move(t));
  MarkEdited();
  fitband::Stamp(*this, m_bodies);
}

// ---- Geometric tolerancing ------------------------------------------------

namespace {

bool SameFace(const ElementRef& a, const ElementRef& b) {
  return a.featureId == b.featureId && a.name == b.name;
}

std::string LettersOf(const std::vector<DatumFeature>& all) {
  std::string out;
  for (const DatumFeature& d : all)
    out += (out.empty() ? "" : ", ") + d.letter;
  return out.empty() ? std::string("none") : out;
}

} // namespace

const DatumFeature* Document::FindDatumFeature(uint64_t id) const {
  for (const DatumFeature& d : m_datumFeatures)
    if (d.id == id)
      return &d;
  return nullptr;
}

const DatumFeature*
Document::DatumFeatureWithLetter(const std::string& letter) const {
  for (const DatumFeature& d : m_datumFeatures)
    if (d.letter == letter)
      return &d;
  return nullptr;
}

const DatumFeature* Document::DatumFeatureOn(const ElementRef& face) const {
  for (const DatumFeature& d : m_datumFeatures)
    if (SameFace(d.ref, face))
      return &d;
  return nullptr;
}

const GeometricTolerance* Document::FindGeometricTolerance(uint64_t id) const {
  for (const GeometricTolerance& g : m_geometricTolerances)
    if (g.id == id)
      return &g;
  return nullptr;
}

std::string Document::CheckDatumFeature(const DatumFeature& d) const {
  if (const std::string why = ValidateDatumLetter(d.letter); !why.empty())
    return why;
  if (!d.ref.IsSet())
    return "a datum feature is a face of the part: name one";
  // The one it replaces: by id, else the one already on this face.
  const DatumFeature* replaced =
      d.id != 0 ? FindDatumFeature(d.id) : DatumFeatureOn(d.ref);
  if (const DatumFeature* other = DatumFeatureWithLetter(d.letter);
      other != nullptr && other != replaced)
    return "datum " + d.letter + " is already on face '" + other->ref.name +
           "' (id " + std::to_string(other->id) +
           "): a letter names one datum feature of the part";
  if (replaced != nullptr && replaced->letter != d.letter)
    for (const GeometricTolerance& g : m_geometricTolerances)
      for (const std::string& l : g.fcf.datums)
        if (l == replaced->letter)
          return "datum " + replaced->letter + " is named by the " +
                 GeoSymbolToString(g.fcf.symbol) + " frame " +
                 std::to_string(g.id) + ": clear or change the frame first";
  return {};
}

std::string
Document::CheckGeometricTolerance(const GeometricTolerance& g) const {
  if (const std::string why = ValidateFcf(g.fcf); !why.empty())
    return why;
  if (g.refs.empty())
    return "a geometric tolerance is on one or more faces of the part: name "
           "them";
  for (size_t i = 0; i < g.refs.size(); i++) {
    if (!g.refs[i].IsSet())
      return "a geometric tolerance's face names no feature";
    for (size_t j = 0; j < i; j++)
      if (SameFace(g.refs[i], g.refs[j]))
        return "face '" + g.refs[i].name + "' is named twice";
  }
  for (const std::string& l : g.fcf.datums)
    if (DatumFeatureWithLetter(l) == nullptr)
      return "the part has no datum " + l +
             " (its datum features: " + LettersOf(m_datumFeatures) +
             "; set_datum_feature makes one)";
  return {};
}

std::string Document::CheckRemoveGdt(uint64_t id) const {
  const DatumFeature* d = FindDatumFeature(id);
  if (d == nullptr)
    return {};
  for (const GeometricTolerance& g : m_geometricTolerances)
    for (const std::string& l : g.fcf.datums)
      if (l == d->letter)
        return "datum " + d->letter + " is named by the " +
               GeoSymbolToString(g.fcf.symbol) + " frame " +
               std::to_string(g.id) + ": clear the frame first";
  return {};
}

const DatumFeature& Document::SetDatumFeature(DatumFeature d) {
  MarkEdited();
  DatumFeature* replaced = nullptr;
  for (DatumFeature& e : m_datumFeatures)
    if (d.id != 0 ? e.id == d.id : SameFace(e.ref, d.ref))
      replaced = &e;
  if (replaced != nullptr && d.id == 0)
    d.id = replaced->id;
  if (d.id == 0)
    d.id = m_nextId++;
  else
    EnsureNextIdAtLeast(d.id + 1);
  if (replaced != nullptr) {
    *replaced = std::move(d);
    return *replaced;
  }
  m_datumFeatures.push_back(std::move(d));
  return m_datumFeatures.back();
}

const GeometricTolerance&
Document::SetGeometricTolerance(GeometricTolerance g) {
  MarkEdited();
  if (g.id == 0)
    g.id = m_nextId++;
  else
    EnsureNextIdAtLeast(g.id + 1);
  for (GeometricTolerance& e : m_geometricTolerances)
    if (e.id == g.id) {
      e = std::move(g);
      return e;
    }
  m_geometricTolerances.push_back(std::move(g));
  return m_geometricTolerances.back();
}

bool Document::RemoveDatumFeature(uint64_t id) {
  for (auto it = m_datumFeatures.begin(); it != m_datumFeatures.end(); ++it)
    if (it->id == id) {
      m_datumFeatures.erase(it);
      MarkEdited();
      return true;
    }
  return false;
}

bool Document::RemoveGeometricTolerance(uint64_t id) {
  for (auto it = m_geometricTolerances.begin();
       it != m_geometricTolerances.end(); ++it)
    if (it->id == id) {
      m_geometricTolerances.erase(it);
      MarkEdited();
      return true;
    }
  return false;
}

// ---- Configurations -------------------------------------------------------

const Configuration* Document::FindConfiguration(uint64_t id) const {
  for (const Configuration& c : m_configurations)
    if (c.id == id)
      return &c;
  return nullptr;
}

Configuration& Document::AddConfiguration(const std::string& name) {
  Configuration cfg;
  cfg.id = m_nextId++;
  cfg.name =
      name.empty()
          ? ("Configuration " + std::to_string(m_configurations.size() + 1))
          : name;
  m_configurations.push_back(std::move(cfg));
  m_configurationsRevision++;
  MarkEdited();
  return m_configurations.back();
}

bool Document::RemoveConfiguration(uint64_t id) {
  for (auto it = m_configurations.begin(); it != m_configurations.end(); ++it) {
    if (it->id == id) {
      m_configurations.erase(it);
      m_configurationsRevision++;
      MarkEdited();
      if (m_activeConfiguration == id) {
        m_activeConfiguration = 0; // fall back to base
        Regenerate();
      }
      return true;
    }
  }
  return false;
}

void Document::RestoreConfiguration(Configuration cfg) {
  EnsureNextIdAtLeast(cfg.id + 1);
  m_configurations.push_back(std::move(cfg));
  m_configurationsRevision++;
  MarkEdited();
}

bool Document::ReplaceConfiguration(Configuration cfg) {
  for (Configuration& c : m_configurations) {
    if (c.id == cfg.id) {
      const bool active = m_activeConfiguration == cfg.id;
      c = std::move(cfg);
      m_configurationsRevision++;
      MarkEdited();
      if (active)
        Regenerate(); // its overrides changed the applied model
      return true;
    }
  }
  return false;
}

bool Document::SetActiveConfiguration(uint64_t id) {
  if (id != 0 && FindConfiguration(id) == nullptr)
    return false;
  m_activeConfiguration = id;
  Regenerate();
  return true;
}

const Configuration* Document::ActiveConfig() const {
  return m_activeConfiguration == 0 ? nullptr
                                    : FindConfiguration(m_activeConfiguration);
}

bool Document::EffectiveSuppressed(size_t index) const {
  if (index >= m_features.size())
    return false;
  const Configuration* c = ActiveConfig();
  // Unsuppression is the last word, so a configuration can turn ON a feature
  // the authored model keeps off — which is what a flat pattern is.
  if (c != nullptr && c->Unsuppresses(m_features[index]->GetId()))
    return false;
  if (m_features[index]->IsSuppressed())
    return true;
  return c != nullptr && c->Suppresses(m_features[index]->GetId());
}

bool Document::SetParameter(const std::string& name,
                            const std::string& expression,
                            const std::string& comment) {
  if (!ExpressionEngine::Default().IsValidParameterName(name)) {
    return false;
  }
  const auto it =
      std::find_if(m_parameters.begin(), m_parameters.end(),
                   [&](const Parameter& p) { return p.name == name; });
  if (it != m_parameters.end()) {
    it->expression = expression;
    it->comment = comment;
  } else {
    m_parameters.push_back({name, expression, comment, 0.0, {}});
  }
  Regenerate();
  return true;
}

bool Document::RemoveParameter(const std::string& name,
                               std::vector<std::string>* outReferences) {
  const auto it =
      std::find_if(m_parameters.begin(), m_parameters.end(),
                   [&](const Parameter& p) { return p.name == name; });
  if (it == m_parameters.end()) {
    return false;
  }
  std::vector<std::string> refs = FindParameterReferences(name);
  if (!refs.empty()) {
    if (outReferences != nullptr) {
      *outReferences = std::move(refs);
    }
    return false;
  }
  m_parameters.erase(it);
  Regenerate();
  return true;
}

bool Document::RenameParameter(const std::string& oldName,
                               const std::string& newName) {
  if (FindParameter(oldName) == nullptr || FindParameter(newName) != nullptr ||
      !ExpressionEngine::Default().IsValidParameterName(newName)) {
    return false;
  }
  const auto& engine = ExpressionEngine::Default();
  for (Parameter& p : m_parameters) {
    if (p.name == oldName) {
      p.name = newName;
    }
    p.expression = engine.RenameIdentifier(p.expression, oldName, newName);
  }
  RenameReferences(oldName, newName);
  Regenerate();
  return true;
}

void Document::VisitDocumentExprs(
    const std::function<void(const std::string& owner, const ExprSlot&)>&
        visit) {
  for (const auto& feature : m_features) {
    const std::string owner = "feature '" + feature->GetName() + "'";
    feature->VisitExprs([&](const ExprSlot& slot) { visit(owner, slot); });
  }
  // The part's own numbers outside its features
  // (docs/variables/README.md#numbers-that-are-expressions).
  if (m_sheetMetal)
    m_sheetMetal->VisitExprs(
        [&](const ExprSlot& slot) { visit("sheet-metal rules", slot); });
  if (m_tube)
    m_tube->VisitExprs(
        [&](const ExprSlot& slot) { visit("tube rules", slot); });
  for (Tolerance& t : m_tolerances) {
    if (!t.IsExplicit())
      continue; // a class's or a printed press's band is not stored
    const std::string owner = "tolerance " + std::to_string(t.id);
    visit(owner, ExprSlot(t.lower, ExprQuantity::Length, "lower"));
    visit(owner, ExprSlot(t.upper, ExprQuantity::Length, "upper"));
  }
}

bool Document::EvaluateDocumentExprs() {
  std::vector<DocumentExprProblem> problems;
  bool changed = false;
  // Evaluates `owner`'s slots on a copy; the copy is taken when every slot
  // evaluated and `check` finds nothing wrong with what it came to.
  // Otherwise the texts are kept (the next evaluation tries them again) and
  // the values stay the last good ones.
  const auto evaluate = [&](auto& rules, const std::string& owner,
                            const auto& check) {
    auto next = rules;
    std::string why;
    next.VisitExprs([&](const ExprSlot& slot) {
      std::string e;
      if (!EvaluateSlot(slot, m_symbols, &e) && why.empty())
        why = slot.Path() + "_expr '" + slot.Expr() + "': " + e;
    });
    if (why.empty())
      why = check(next);
    if (!why.empty()) {
      problems.push_back({owner, why});
      return;
    }
    std::vector<double> before, after;
    rules.VisitExprs([&](const ExprSlot& s) { before.push_back(s.Value()); });
    next.VisitExprs([&](const ExprSlot& s) { after.push_back(s.Value()); });
    if (before != after) {
      rules = std::move(next);
      changed = true;
    }
  };
  if (m_sheetMetal)
    evaluate(
        *m_sheetMetal, "sheet-metal rules",
        [](const sheet::SheetMetalRules& r) { return sheet::Validate(r); });
  if (m_tube)
    evaluate(*m_tube, "tube rules",
             [](const tube::TubeRules& r) { return tube::Validate(r); });
  for (Tolerance& t : m_tolerances) {
    if (!t.IsExplicit() || (!t.lower.Bound() && !t.upper.Bound()))
      continue;
    // A tolerance's two limits, as a pair of slots.
    struct Limits {
      ExprValue lower, upper;
      void VisitExprs(const ExprVisitor& visit) {
        visit({lower, ExprQuantity::Length, "lower"});
        visit({upper, ExprQuantity::Length, "upper"});
      }
    } limits{t.lower, t.upper};
    evaluate(limits, "tolerance " + std::to_string(t.id),
             [](const Limits& l) -> std::string {
               if (l.lower > l.upper)
                 return "lower (" + std::to_string(l.lower.value) +
                        ") comes out above upper (" +
                        std::to_string(l.upper.value) +
                        "): a reversed band admits nothing";
               return {};
             });
    t.lower.value = limits.lower.value;
    t.upper.value = limits.upper.value;
  }
  if (problems.size() != m_exprProblems.size())
    changed = true;
  else
    for (size_t i = 0; i < problems.size(); i++)
      if (problems[i].owner != m_exprProblems[i].owner ||
          problems[i].error != m_exprProblems[i].error)
        changed = true;
  m_exprProblems = std::move(problems);
  return changed;
}

void Document::ForEachExprText(
    const std::function<void(const std::string& owner,
                             const std::string& text)>& visit) {
  VisitDocumentExprs([&](const std::string& owner, const ExprSlot& slot) {
    if (slot.Bound())
      visit(owner, slot.Expr());
  });
}

void Document::RenameReferences(const std::string& oldName,
                                const std::string& newName) {
  // A configuration is saved without moving Version(), so a
  // change to one is stamped here; the features' is the regeneration's.
  bool savedOutsideFeatures = false;
  for (const auto& feature : m_features)
    feature->VisitExprs(
        [&](const ExprSlot& slot) { RenameInSlot(slot, oldName, newName); });
  // The rules and the tolerances: saved without a feature moving, too.
  if (m_sheetMetal)
    m_sheetMetal->VisitExprs([&](const ExprSlot& slot) {
      savedOutsideFeatures |= RenameInSlot(slot, oldName, newName);
    });
  if (m_tube)
    m_tube->VisitExprs([&](const ExprSlot& slot) {
      savedOutsideFeatures |= RenameInSlot(slot, oldName, newName);
    });
  for (Tolerance& t : m_tolerances)
    for (ExprValue* v : {&t.lower, &t.upper})
      savedOutsideFeatures |= RenameInSlot(
          ExprSlot(*v, ExprQuantity::Length, ""), oldName, newName);
  // A configuration overrides a variable BY NAME, and its override texts
  // read others: both follow the rename, or the override silently stops
  // applying to anything.
  const auto& engine = ExpressionEngine::Default();
  bool configs = false;
  for (Configuration& cfg : m_configurations)
    for (auto& [name, expr] : cfg.parameterOverrides) {
      if (name == oldName) {
        name = newName;
        configs = true;
      }
      std::string next = engine.RenameIdentifier(expr, oldName, newName);
      if (next != expr) {
        expr = std::move(next);
        configs = true;
      }
    }
  if (configs)
    m_configurationsRevision++;
  if (savedOutsideFeatures || configs)
    MarkEdited();
}

std::vector<std::string>
Document::FindParameterReferences(const std::string& name) {
  const auto& engine = ExpressionEngine::Default();
  const auto references = [&](const std::string& text) {
    if (text.empty()) {
      return false;
    }
    const auto compiled = engine.Compile(text);
    return compiled.has_value() && (*compiled)->Dependencies().contains(name);
  };

  std::vector<std::string> refs;
  for (const Parameter& p : m_parameters) {
    if (references(p.expression)) {
      refs.push_back("parameter '" + p.name + "'");
    }
  }
  // Each feature and study that reads it, once.
  VisitDocumentExprs([&](const std::string& owner, const ExprSlot& slot) {
    if (SlotReads(slot, name) && (refs.empty() || refs.back() != owner))
      refs.push_back(owner);
  });
  // A configuration whose override text reads it: deleted, the override
  // would stop evaluating and the configuration build something else.
  for (const Configuration& cfg : m_configurations)
    for (const auto& [overridden, expr] : cfg.parameterOverrides)
      if (references(expr)) {
        refs.push_back("configuration '" + cfg.name + "' (its override of '" +
                       overridden + "')");
        break;
      }
  return refs;
}

// A Hole whose fit is a clearance (close/normal/loose) is modelled at the
// print allowance when the part is printed (HoleFeature::Execute).
static bool PrintDrivesGeometry(const Feature& f) {
  // A retaining ring groove reads its face at the size it prints and cuts
  // its floor to print at d2 (docs/parts/README.md#the-groove).
  if (dynamic_cast<const RetainingRingGrooveFeature*>(&f) != nullptr)
    return true;
  // A Cradle with no clearance of its own takes the process's gap.
  if (const auto* cr = dynamic_cast<const CradleFeature*>(&f))
    return !cr->hasClearance;
  // A snap hook's permissible strain, gap and whole lines are the print's.
  if (dynamic_cast<const SnapHookFeature*>(&f) != nullptr)
    return true;
  const auto* hole = dynamic_cast<const HoleFeature*>(&f);
  // A printed hole is refused without a process, and its flat is the
  // process's bridge.
  return hole != nullptr &&
         (((!hole->fitThread.empty() ||
            (hole->patternId != 0 && !hole->fitKind.empty())) &&
           hole->fitKind != "tapped") ||
          hole->printed != HolePrinted::Round);
}

void Document::SetPrintProcess(std::optional<printfit::Process> p) {
  m_print = std::move(p);
  MarkEdited();
  if (std::any_of(m_features.begin(), m_features.end(),
                  [](const auto& f) { return PrintDrivesGeometry(*f); }))
    Regenerate();
  // A printed face's band is read at the size it prints (core/FitBands.h).
  fitband::Stamp(*this, m_bodies);
}

void Document::SetPrintSettings(printset::PartSettings s) {
  const bool turned = PrintUp(s) != PrintUp(m_printSettings);
  m_printSettings = std::move(s);
  MarkEdited();
  // A printed hole's roof follows the print direction.
  if (turned &&
      std::any_of(m_features.begin(), m_features.end(),
                  [](const auto& f) { return PrintUpDrivesGeometry(*f); }))
    Regenerate();
}

void Document::SetReference(bool reference) {
  if (m_reference == reference)
    return;
  m_reference = reference;
  MarkEdited();
  Regenerate();
}

namespace {
// Order-free (the table is unordered), exact on the bits: a NaN that stays
// a NaN does not read as a move.
size_t HashSymbols(const SymbolTable& table) {
  size_t sum = 0x53594d42ULL; // "SYMB"
  for (const auto& [name, value] : table) {
    size_t h = std::hash<std::string>{}(name);
    HashMixU64(h, std::bit_cast<uint64_t>(value));
    sum += h * 0x9E3779B97F4A7C15ULL + (h >> 29);
  }
  HashMixU64(sum, table.size());
  return sum;
}
} // namespace

void Document::EvaluateParameters() {
  EvaluateInto(ActiveConfig(), m_parameters, m_symbols);
  const size_t h = HashSymbols(m_symbols);
  if (h != m_symbolsHash) {
    m_symbolsHash = h;
    m_symbolsRevision++;
  }
}

size_t Document::OtherConfigurationsKey() {
  if (m_configurations.empty())
    return 0;
  // Compiled once, evaluated in each configuration. One that does not
  // compile evaluates to nothing in every one of them.
  const auto& engine = ExpressionEngine::Default();
  std::vector<std::unique_ptr<CompiledExpr>> exprs;
  VisitDocumentExprs([&](const std::string&, const ExprSlot& slot) {
    if (!slot.Bound())
      return;
    if (auto compiled = engine.Compile(slot.Expr()))
      exprs.push_back(std::move(*compiled));
  });
  size_t key = 0x434f4e46ULL; // "CONF"
  // A configuration without overrides evaluates exactly as base: one table
  // for all of them.
  std::optional<SymbolTable> base;
  const auto hashIn = [&](uint64_t id, const SymbolTable& table) {
    HashMixU64(key, id);
    for (const std::unique_ptr<CompiledExpr>& e : exprs) {
      const auto v = e->Evaluate(table);
      HashMixU64(key, v.has_value() ? std::bit_cast<uint64_t>(*v)
                                    : 0x6e6f6e65ULL); // "none"
    }
  };
  const auto baseTable = [&]() -> const SymbolTable& {
    if (!base)
      base = SymbolsIn(0);
    return *base;
  };
  if (m_activeConfiguration != 0)
    hashIn(0, baseTable());
  for (const Configuration& cfg : m_configurations) {
    if (cfg.id == m_activeConfiguration)
      continue;
    if (cfg.parameterOverrides.empty())
      hashIn(cfg.id, baseTable());
    else
      hashIn(cfg.id, SymbolsIn(cfg.id));
  }
  return key == 0 ? 1 : key;
}

SymbolTable Document::SymbolsIn(uint64_t configuration) const {
  std::vector<Parameter> params = m_parameters;
  SymbolTable out;
  EvaluateInto(configuration == 0 ? nullptr : FindConfiguration(configuration),
               params, out);
  return out;
}

void Document::EvaluateInto(const Configuration* cfg,
                            std::vector<Parameter>& params,
                            SymbolTable& out) const {
  // Project variables (Phase V) seed the table as the outer scope, shadowed by
  // same-named local parameters. Tables this document carries itself (no app
  // took them into the project) join that scope as cells.
  SymbolTable withTables;
  const SymbolTable* outer = m_projectSymbols;
  if (!m_tables.empty()) {
    if (m_projectSymbols != nullptr)
      withTables = *m_projectSymbols;
    lookuptable::AddCellSymbols(m_tables, withTables);
    outer = &withTables;
  }
  if (cfg == nullptr) {
    EvaluateParameterTable(params, out, outer, {});
    return;
  }
  // The active configuration overrides parameter VALUES for THIS document's
  // regeneration only (never mutating the stored expression), so dependents
  // propagate: overriding `width` re-evaluates `depth = width*3`. A local
  // parameter takes the override through the callback below. An override that
  // targets a PROJECT variable (Phase V — most variables live there now) is
  // injected as a synthetic local parameter so it shadows the project value in
  // this part alone, leaving the shared project scope and every other part
  // untouched.
  std::vector<Parameter> augmented = params;
  const auto isLocal = [&](const std::string& name) {
    return std::any_of(params.begin(), params.end(),
                       [&](const Parameter& p) { return p.name == name; });
  };
  bool overridesProject = false;
  for (const auto& [name, expr] : cfg->parameterOverrides) {
    const bool isProject =
        m_projectSymbols != nullptr && m_projectSymbols->count(name) != 0;
    if (!isLocal(name) && isProject) {
      overridesProject = true;
      augmented.push_back({name, expr, "", 0.0, {}});
    }
  }
  // Overriding a project variable must also re-derive project variables
  // computed FROM it (`height = opening + 2*sec`) — otherwise direct
  // references see the override while derived ones keep the project value,
  // splitting the document's geometry (the C-clamp configuration bug).
  // Inject the whole project table as synthetic locals: the topological
  // evaluation below re-derives exactly the affected subset, and unaffected
  // entries evaluate to their project values anyway. Requires the project
  // parameter EXPRESSIONS (wired by the app; without them, fall back to
  // shadowing just the named variables).
  if (overridesProject && m_projectParameters != nullptr) {
    for (const Parameter& pp : *m_projectParameters) {
      const bool alreadyIn =
          std::any_of(augmented.begin(), augmented.end(),
                      [&](const Parameter& a) { return a.name == pp.name; });
      if (!alreadyIn && !isLocal(pp.name))
        augmented.push_back({pp.name, pp.expression, "", pp.value, {}});
    }
  }
  EvaluateParameterTable(augmented, out, outer, [cfg](const std::string& name) {
    return cfg->OverrideFor(name);
  });
  // Copy the evaluated value/error back into the real local table (the
  // synthetic project-override entries only needed to reach `out`).
  for (Parameter& p : params) {
    for (const Parameter& a : augmented) {
      if (a.name == p.name) {
        p.value = a.value;
        p.error = a.error;
        break;
      }
    }
  }
}

bool Document::RewriteProjectVarRefs(const std::string& oldName,
                                     const std::string& newName) {
  if (!ExpressionEngine::Default().IsValidParameterName(newName)) {
    return false;
  }
  // A local parameter of the same name shadows the project variable: references
  // in this document resolve locally, so a project rename must not touch them.
  if (FindParameter(oldName) != nullptr) {
    return false;
  }
  const auto& engine = ExpressionEngine::Default();
  for (Parameter& p : m_parameters) {
    p.expression = engine.RenameIdentifier(p.expression, oldName, newName);
  }
  RenameReferences(oldName, newName);
  return true; // caller regenerates
}

void EvaluateParameterTable(
    std::vector<Parameter>& params, SymbolTable& out, const SymbolTable* base,
    const std::function<const std::string*(const std::string&)>& overrideExpr) {
  const auto& engine = ExpressionEngine::Default();
  const size_t n = params.size();

  // Seed with the outer scope (project vars), then publish every parameter's
  // last good value so dependents still resolve when a sibling fails; the local
  // value shadows any same-named outer symbol.
  out.clear();
  if (base != nullptr) {
    out = *base;
  }
  for (const Parameter& p : params) {
    out[p.name] = p.value;
  }

  // Compile everything, collect dependency edges between parameters (deps on
  // non-parameters — including outer-scope symbols — surface as constants, not
  // edges, since they carry no in-list producer).
  std::unordered_map<std::string, size_t> indexByName;
  for (size_t i = 0; i < n; i++) {
    indexByName[params[i].name] = i;
  }

  std::vector<std::unique_ptr<CompiledExpr>> compiled(n);
  std::vector<std::vector<size_t>> dependents(n);
  std::vector<size_t> pendingDeps(n, 0);
  for (size_t i = 0; i < n; i++) {
    Parameter& p = params[i];
    const std::string* ov = overrideExpr ? overrideExpr(p.name) : nullptr;
    const std::string& expression = ov ? *ov : p.expression;
    auto result = engine.Compile(expression);
    if (!result) {
      p.error = result.error().message;
      continue;
    }
    compiled[i] = std::move(*result);
    p.error.clear();
    for (const std::string& dep : compiled[i]->Dependencies()) {
      const auto it = indexByName.find(dep);
      if (it != indexByName.end() && it->second != i) {
        dependents[it->second].push_back(i);
        pendingDeps[i]++;
      }
    }
  }

  // Kahn's algorithm, in table order for determinism. Parameters that never
  // become ready are in (or downstream of) a cycle.
  std::deque<size_t> ready;
  std::vector<bool> evaluated(n, false);
  for (size_t i = 0; i < n; i++) {
    if (pendingDeps[i] == 0) {
      ready.push_back(i);
    }
  }
  while (!ready.empty()) {
    const size_t i = ready.front();
    ready.pop_front();
    evaluated[i] = true;
    Parameter& p = params[i];
    if (compiled[i] != nullptr) {
      const auto v = compiled[i]->Evaluate(out);
      if (v.has_value()) {
        p.value = *v;
        out[p.name] = *v;
        p.error.clear();
      } else {
        p.error = v.error().message; // keep last good value
      }
    }
    for (const size_t dep : dependents[i]) {
      if (--pendingDeps[dep] == 0) {
        ready.push_back(dep);
      }
    }
  }
  for (size_t i = 0; i < n; i++) {
    if (!evaluated[i]) {
      params[i].error = "circular reference";
      LOG_ERROR("Parameter '{}' has a circular reference", params[i].name);
    }
  }
}
