// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RouteActions.h"

#include "cad/CADKernel.h"
#include "common/Logger.h"
#include "core/Command.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MeshCollide.h"
#include "core/Parallel.h"
#include "core/RouteAsked.h"
#include "core/RouteField.h"
#include "core/RouteHermite.h"
#include "core/RouteSolve.h"
#include "core/features/CurveFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJob.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/FeatureBuildJob.h"
#include "ui/OpeningActions.h"
#include "ui/ProjectActions.h" // SlotVersion

#include <Standard_Failure.hxx>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <thread>
#include <unordered_map>

namespace ui {

namespace {

uint64_t ActiveSlotId(const AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[static_cast<size_t>(state.activePart)].id
             : 0;
}

// A tab name no other tab answers to, from `base`.
std::string FreeTabName(const AppState& state, const std::string& base) {
  if (PartIdByName(state, base) == 0)
    return base;
  for (int i = 2;; i++) {
    const std::string name = base + " " + std::to_string(i);
    if (PartIdByName(state, name) == 0)
      return name;
  }
}

// A part slot for route `routeId` of assembly `asmSlotId`, filed in the
// Routes folder and NOT activated: making a route's part is a side effect of
// routing, and a tab switch nobody asked for reads as a bug.
uint64_t MakeRoutePart(AppState& state, const std::string& name,
                       uint64_t asmSlotId, uint64_t routeId) {
  EnsureParts(state);
  PartSlot slot;
  slot.id = state.nextPartId++;
  slot.name = FreeTabName(state, name);
  slot.kind = DocKind::Part;
  slot.folder = kRoutesFolder;
  slot.doc = std::make_unique<Document>();
  slot.doc->SetProjectSymbols(&state.projectSymbols);
  slot.doc->SetProjectParameters(&state.projectParameters);
  slot.doc->SetRouteOwner({asmSlotId, routeId});
  slot.commands = std::make_unique<CommandStack>();
  const uint64_t id = slot.id;
  state.parts.push_back(std::move(slot));
  CreateFolder(state, kRoutesFolder);
  state.projectMetaDirty = true;
  return id;
}

// "#rrggbb" (sRGB) as the linear colour an appearance holds.
std::optional<glm::vec3> LinearColour(const std::string& hex) {
  unsigned r = 0, g = 0, b = 0;
  if (hex.size() != 7 || hex[0] != '#' ||
      std::sscanf(hex.c_str() + 1, "%2x%2x%2x", &r, &g, &b) != 3)
    return std::nullopt;
  const auto lin = [](unsigned c) {
    return static_cast<float>(std::pow(c / 255.0, 2.2));
  };
  return glm::vec3(lin(r), lin(g), lin(b));
}

// What one Curve3D + Pipe pair of a route part holds.
struct PipeSpec {
  std::string pathName, pipeName;
  Curve3DKind kind = Curve3DKind::Hermite;
  std::vector<glm::dvec3> points, tangents;
  double radius = 0.0;
  double od = 0.0, wall = 0.0;
  MassOverride mass;
};

// The label of a node for a branch's body name: its name, else "node N".
std::string NodeName(const Route& r, uint64_t id) {
  const RouteNode* n = r.FindNode(id);
  return n != nullptr && !n->name.empty() ? n->name
                                          : "node " + std::to_string(id);
}

// Whether two runs' points agree to a nanometre: a solve from another
// start (a project reopened whose run is solved again) can land within
// a few ULP of the run the part already holds, and rewriting it for that
// would change the part's input hash -- every requirement reading the
// assembly stale on an open that changed nothing.
bool SameRun(const std::vector<glm::dvec3>& a,
             const std::vector<glm::dvec3>& b) {
  constexpr double kTolMm = 1e-6;
  if (a.size() != b.size())
    return false;
  for (size_t i = 0; i < a.size(); i++)
    if (glm::length(a[i] - b[i]) > kTolMm)
      return false;
  return true;
}

// Whether two masses a run weighs agree to a microgram (its length, and
// so kg/m x length, moves by as little as the run).
bool SameMass(const MassOverride& a, const MassOverride& b) {
  MassOverride x = a, y = b;
  if (x.massG && y.massG && std::abs(*x.massG - *y.massG) <= 1e-6)
    x.massG = y.massG;
  return x == y;
}

// Writes the solved run into its part: per branch one Curve3D (the bent
// path through the corners of a rigid line, the hermite centreline of a
// hose or cable, in the assembly's frame, which is the part's: its
// occurrence stands fixed at the origin) and one Pipe of the branch's
// section -- a chain is one branch, so one pair named after the route; a
// loom's branches are named after the node each runs to, each its bundle
// and weighing its wires and sleeve. Nothing is written when the part
// already holds that run (to SameRun's nanometre) -- a project opened and
// solved again reads clean. Returns whether it wrote.
bool WriteRoutePart(Document& part, const Route& r, const route::Solved& s) {
  const bool flexible = r.kind != RouteKind::Rigid;
  std::vector<PipeSpec> specs;
  for (size_t k = 0; k < s.branches.size(); k++) {
    const route::Solved::Branch& b = s.branches[k];
    PipeSpec p;
    p.pipeName = s.branches.size() == 1
                     ? r.name
                     : r.name + " to " + NodeName(r, b.nodes.back());
    p.pathName = p.pipeName + " path";
    if (flexible) {
      p.kind = Curve3DKind::Hermite;
      p.points = b.hermitePoints;
      p.tangents = b.hermiteTangents;
    } else {
      p.kind = Curve3DKind::BentPath;
      p.points = s.corners;
      p.radius = s.formerRadiusMm;
    }
    p.od = b.diameterMm;
    p.wall = s.section.Loom() ? 0.0 : s.section.wallMm;
    if (b.massG)
      p.mass.massG = *b.massG;
    else if (s.section.kgPerM)
      p.mass.massG = *s.section.kgPerM * b.lengthMm; // kg/m * mm = g
    specs.push_back(std::move(p));
  }
  // A run solved back to within a nanometre of the one its part held as
  // saved: those bits, so a route moved away and back reads as saved.
  if (r.settled && r.settled->size() == specs.size())
    for (size_t k = 0; k < specs.size(); k++) {
      const Route::SettledBranch& was = (*r.settled)[k];
      PipeSpec& p = specs[k];
      const bool hermite = p.kind == Curve3DKind::Hermite;
      if (!SameRun(was.points, p.points) ||
          (hermite && !SameRun(was.tangents, p.tangents)))
        continue;
      p.points = was.points;
      if (hermite)
        p.tangents = was.tangents;
      if (was.massG && p.mass.massG &&
          std::abs(*was.massG - *p.mass.massG) <= 1e-6)
        p.mass.massG = was.massG;
    }
  Appearance look;
  if (const auto c = LinearColour(s.section.colour))
    look.color = *c;
  if (part.FeatureCount() == 2 * specs.size()) {
    bool same = true;
    for (size_t k = 0; k < specs.size() && same; k++) {
      const PipeSpec& p = specs[k];
      const auto* cv =
          dynamic_cast<const CurveFeature*>(part.GetFeature(2 * k));
      const auto* pipe =
          dynamic_cast<const PipeFeature*>(part.GetFeature(2 * k + 1));
      same = cv != nullptr && pipe != nullptr && cv->kind == p.kind &&
             SameRun(cv->points, p.points) &&
             (p.kind == Curve3DKind::Hermite ? SameRun(cv->tangents, p.tangents)
                                             : cv->radius.value == p.radius) &&
             cv->GetName() == p.pathName && pipe->GetName() == p.pipeName &&
             pipe->pathId == cv->GetId() && pipe->outerDiameter.value == p.od &&
             pipe->wallThickness.value == p.wall &&
             pipe->GetMaterial() == s.section.material &&
             SameMass(pipe->GetMassOverride(), p.mass) &&
             pipe->GetAppearance().color == look.color;
    }
    if (same)
      return false;
  }
  // A re-solved route keeps its part's feature ids: a joint, a measurement
  // or a seat that names the hose's faces ('2/face62') still resolves after
  // set_route moves it. Only a change in the number of branches rebuilds.
  bool inPlace = part.FeatureCount() == 2 * specs.size();
  for (size_t k = 0; k < specs.size() && inPlace; k++)
    inPlace =
        dynamic_cast<const CurveFeature*>(part.GetFeature(2 * k)) != nullptr &&
        dynamic_cast<const PipeFeature*>(part.GetFeature(2 * k + 1)) != nullptr;
  Document::BulkEdit bulk(part);
  if (!inPlace)
    while (part.FeatureCount() > 0)
      (void)part.RemoveFeature(part.FeatureCount() - 1);
  for (size_t k = 0; k < specs.size(); k++) {
    PipeSpec& p = specs[k];
    auto cv = std::make_unique<CurveFeature>(p.pathName, p.kind);
    cv->points = p.points;
    if (p.kind == Curve3DKind::Hermite)
      cv->tangents = p.tangents;
    else
      cv->radius = p.radius;
    uint64_t pathId = 0;
    if (inPlace) {
      pathId = part.GetFeature(2 * k)->GetId();
      cv->SetId(pathId);
      (void)part.ReplaceFeature(2 * k, std::move(cv));
    } else {
      part.AddFeature(std::move(cv));
      pathId = part.GetFeature(part.FeatureCount() - 1)->GetId();
    }
    auto pipe = std::make_unique<PipeFeature>(p.pipeName, pathId, p.od, p.wall);
    if (!s.section.material.empty())
      pipe->SetMaterial(s.section.material);
    if (p.mass.Any())
      pipe->SetMassOverride(p.mass);
    if (look.color)
      pipe->SetAppearance(look);
    if (inPlace) {
      pipe->SetId(part.GetFeature(2 * k + 1)->GetId());
      (void)part.ReplaceFeature(2 * k + 1, std::move(pipe));
    } else {
      part.AddFeature(std::move(pipe));
    }
  }
  return true;
}

// Whether part slot `id` reads saved: its stamp the one the last save or
// open took.
bool PartReadsSaved(AppState& state, uint64_t id) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].id == id)
      return SlotVersion(state, i) == (static_cast<int>(i) == state.activePart
                                           ? state.lastSavedVersion
                                           : state.parts[i].lastSavedVersion);
  return false;
}

// WriteRoutePart, keeping the run the part holds first while it reads
// saved (Route::settled): what a solve back to within a nanometre of it
// writes.
bool WriteSettled(AppState& state, Document& part, Route& r,
                  const route::Solved& s) {
  if (PartReadsSaved(state, r.partId)) {
    auto runs = std::make_shared<std::vector<Route::SettledBranch>>();
    for (size_t k = 0; k + 1 < part.FeatureCount() && runs; k += 2) {
      const auto* cv = dynamic_cast<const CurveFeature*>(part.GetFeature(k));
      const auto* pipe =
          dynamic_cast<const PipeFeature*>(part.GetFeature(k + 1));
      if (cv == nullptr || pipe == nullptr)
        runs = nullptr;
      else
        runs->push_back(
            {cv->points, cv->tangents, pipe->GetMassOverride().massG});
    }
    r.settled = std::move(runs);
  }
  return WriteRoutePart(part, r, s);
}

// The run a route has now among those it had lately (Route::recent), the
// latest first; a few, each of them small beside the parts it writes.
constexpr size_t kRecentRuns = 4;
void RememberRun(Route& r) {
  if (!r.solved)
    return;
  std::erase_if(r.recent, [&](const Route::Recent& was) {
    return was.run == r.solved ||
           (was.key == r.solvedKey && was.fieldKey == r.solvedFieldKey);
  });
  r.recent.insert(r.recent.begin(), {r.solved, r.solvedKey, r.solvedFieldKey});
  if (r.recent.size() > kRecentRuns)
    r.recent.resize(kRecentRuns);
}

} // namespace

void SweepRouteOrphans(AppState& state, const AssemblyDocument& asmDoc,
                       uint64_t asmSlotId) {
  for (size_t i = state.parts.size(); i-- > 0;) {
    if (static_cast<int>(i) == state.activePart)
      continue;
    const Document* d = SlotDoc(state, i);
    if (d == nullptr || d->RouteOwnerOf().assembly != asmSlotId ||
        asmDoc.FindRouteById(d->RouteOwnerOf().route) != nullptr)
      continue;
    std::string why;
    if (!DeletePart(state, i, &why))
      LOG_INFO("route part '{}' kept: {}", state.parts[i].name, why);
  }
}

void RestoreRouteParts(AppState& state, AssemblyDocument& asmDoc,
                       uint64_t asmSlotId) {
  for (Route& r : asmDoc.GetRoutes()) {
    // the live part: whether the route's own document is there at all
    const Document* part = PartDocById(state, r.partId);
    if (part != nullptr && part->RouteOwnerOf().route == r.id &&
        part->RouteOwnerOf().assembly == asmSlotId)
      continue;
    r.partId = MakeRoutePart(state, r.name, asmSlotId, r.id);
    r.solvedKey = 0; // written again by the solve that follows
    if (Occurrence* occ = asmDoc.FindById(r.occurrenceId)) {
      occ->partId = r.partId;
    } else {
      Occurrence o;
      o.name = r.name;
      o.partId = r.partId;
      o.fixed = true;
      r.occurrenceId = asmDoc.AddOccurrence(o);
    }
  }
  SweepRouteOrphans(state, asmDoc, asmSlotId);
}

namespace {

constexpr const char* kRouteJobKind = "route";
bool g_offFrame = false;
bool g_syncHeld = false; // RouteSyncHeld
// The assemblies (by slot) whose route solve waits for heavy feature
// builds to land (docs/assemblies/routing.md#solving-off-the-frame), in the
// project that asked.
std::set<uint64_t> g_deferredSlots;
uint64_t g_deferredProjectGeneration = 0;
struct RouteJob;
// The job not yet applied (main thread only): whichever of its finish and
// LandRouteSolves comes first applies it.
std::weak_ptr<RouteJob> g_pending;

// What a `route` job is handed and hands back
// (docs/assemblies/routing.md#solving-off-the-frame): copies of the
// routes, and the flattened assembly's leaves by value -- each body's box,
// placement and identity, and a handle on its shape. Everything the
// kernel does, the worker does on a deep copy of the shape, as the
// tessellation job does; the outputs are read by the main thread once the
// worker is done.
struct RouteJobInput {
  uint64_t id = 0;
  Route route;
  route::Section section;
  route::Resolution res;
  bool clearance = false;
  bool unchecked = false; // the bodies did not flatten: no field, as in place
  // A route whose own key did not change, here because a route before it
  // is solved by the job: its run, kept when its field's key is too.
  std::shared_ptr<const route::Solved> kept;
  uint64_t keptFieldKey = 0;
  // the run its part holds, which the routes after it keep clear of when
  // this solve does not build
  std::shared_ptr<const route::Solved> prior;
};
struct RouteJobOutput {
  std::shared_ptr<const route::Solved> solved;
  std::string why;
  uint64_t fieldKey = 0, bodyKey = 0, tubeKey = 0;
  route::Reach reads;
  std::vector<size_t> leaves; // the field's, by index
  bool ran = false;
  bool kept = false; // RouteJobInput::kept, unchanged
};
// The routes in solve order as the job sees them
// (docs/assemblies/routing.md#routes-keep-clear-of-each-other): one it
// solves (`input`), or one whose run is fixed (`fixed`).
struct RouteJobSlot {
  size_t input = SIZE_MAX;
  route::Tube fixed;
};
struct RouteJob {
  uint64_t asmSlot = 0, stamp = 0;
  const AssemblyDocument* asmDoc = nullptr; // identity only, never read
  std::vector<route::FieldLeaf> leaves;     // no meshes
  std::vector<uint64_t> identity;
  std::vector<CADShape> shapes;                             // per leaf
  std::vector<std::shared_ptr<const collide::Mesh>> meshes; // per leaf
  std::vector<char> built; // per leaf: meshed here, to file when it lands
  // By PlacementId, taken on the frame: the collision cache's mesh, held so
  // the cache letting it go cannot leave the worker without one, or a deep
  // copy to mesh (collide::CopyUnmeshed -- the copy reads what a frame's
  // mesher writes, so the worker never touches the documents' shapes).
  std::unordered_map<uint64_t, std::shared_ptr<const collide::Mesh>> held;
  collide::ShapeCopies copies;
  std::vector<RouteJobInput> inputs;
  std::vector<RouteJobOutput> outputs;
  std::vector<RouteJobSlot> slots;
  std::atomic<size_t> landed{0};
  size_t again = 0; // solved again in the walk after the waves
  double prepareMs = 0.0, meshMs = 0.0, solveMs = 0.0;
  size_t meshedCount = 0;
};

double MsSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}

// SetTestRouteHold; -1: not read from the environment yet.
std::atomic<int> g_testRouteHoldMs{-1};

int TestRouteHoldMs() {
  int ms = g_testRouteHoldMs.load();
  if (ms < 0) {
    const char* env = std::getenv("LOBOLE_TEST_ROUTE_MS");
    ms = env ? std::max(0, std::atoi(env)) : 0;
    g_testRouteHoldMs.store(ms);
  }
  return ms;
}

void RunRouteJob(RouteJob& job, BackgroundJob& bg) {
  HoldForTest(bg.cancel);
  const size_t n = job.inputs.size();
  // Each clearance route's region (its blind run) and the bodies in it.
  parallel::For(n, [&](size_t i) {
    const RouteJobInput& in = job.inputs[i];
    if (!in.clearance || bg.cancel.load())
      return;
    // a kept run's region is the one its blind run gives: the same key
    const route::Reach reads =
        in.kept ? in.kept->reads
                : route::BlindReads(in.route, in.section, in.res);
    job.outputs[i].reads = reads;
    job.outputs[i].bodyKey = route::KeyOver(job.leaves, job.identity, reads);
    job.outputs[i].fieldKey = job.outputs[i].bodyKey;
    if (!in.unchecked)
      job.outputs[i].leaves = route::Meeting(job.leaves, reads);
  });
  // Their meshes: the collision cache's where it has one, else built from
  // a deep copy, one per shape, on every core.
  const auto t0 = std::chrono::steady_clock::now();
  std::map<uint64_t, std::vector<size_t>> byShape; // PlacementId -> leaves
  for (const RouteJobOutput& out : job.outputs)
    for (const size_t l : out.leaves)
      byShape[job.shapes[l].PlacementId()].push_back(l);
  std::vector<const std::vector<size_t>*> groups;
  for (const auto& [key, ls] : byShape)
    groups.push_back(&ls);
  std::atomic<size_t> meshed{0};
  parallel::For(groups.size(), [&](size_t g) {
    if (bg.cancel.load())
      return;
    const std::vector<size_t>& ls = *groups[g];
    const CADShape& original = job.shapes[ls.front()];
    const uint64_t key = original.PlacementId();
    std::shared_ptr<const collide::Mesh> mesh;
    bool fresh = false;
    if (const auto h = job.held.find(key); h != job.held.end()) {
      mesh = h->second;
    } else if (const auto c = job.copies.of.find(key);
               c != job.copies.of.end() && c->second.IsValid()) {
      mesh = collide::Mesh::Build(c->second);
      fresh = true;
      meshed++;
    } else {
      mesh = collide::Mesh::Build(CADShape()); // no shape: no triangles
    }
    for (const size_t l : ls)
      job.meshes[l] = mesh;
    job.built[ls.front()] = fresh ? 1 : 0;
  });
  job.meshedCount = meshed.load();
  job.meshMs = MsSince(t0);
  // The solves, in waves (docs/assemblies/routing.md
  // #routes-keep-clear-of-each-other): the routes that do not steer first,
  // then each route keeping a clearance once every one before it whose
  // region meets its own has landed -- then the order walked once more,
  // and a route whose runs before it differ from those it was solved
  // against (a run that left its region after all) solved again there. The
  // answer is the one a solve in place gives.
  const auto t1 = std::chrono::steady_clock::now();
  std::vector<size_t> pos(n, 0);
  for (size_t k = 0; k < job.slots.size(); k++)
    if (job.slots[k].input != SIZE_MAX)
      pos[job.slots[k].input] = k;
  const auto meets = [](const route::Reach& a, const route::Reach& b) {
    for (const route::Box& x : a.boxes)
      if (b.Meets(x))
        return true;
    return false;
  };
  std::vector<int> level(n, 0);
  int levels = n > 0 ? 1 : 0;
  for (const RouteJobSlot& sl : job.slots) {
    const size_t i = sl.input;
    if (i == SIZE_MAX || !job.inputs[i].clearance)
      continue;
    level[i] = 1;
    for (const RouteJobSlot& before : job.slots) {
      if (&before == &sl)
        break;
      const size_t j = before.input;
      if (j != SIZE_MAX && job.inputs[j].clearance &&
          meets(job.outputs[j].reads, job.outputs[i].reads))
        level[i] = std::max(level[i], level[j] + 1);
    }
    levels = std::max(levels, level[i] + 1);
  }
  // each slot's run once its turn is over
  std::vector<std::optional<route::Tube>> tubeAt(job.slots.size());
  for (size_t k = 0; k < job.slots.size(); k++)
    if (job.slots[k].input == SIZE_MAX)
      tubeAt[k] = job.slots[k].fixed;
  const auto tubeOf = [&](size_t i) -> std::optional<route::Tube> {
    const auto& run =
        job.outputs[i].solved ? job.outputs[i].solved : job.inputs[i].prior;
    if (!run)
      return std::nullopt;
    return route::MakeTube(job.inputs[i].route, run);
  };
  const auto solveOne = [&](size_t i, const std::vector<route::Tube>& before) {
    const RouteJobInput& in = job.inputs[i];
    RouteJobOutput& out = job.outputs[i];
    out.solved = nullptr;
    out.why.clear();
    out.kept = false;
    if (!in.clearance) {
      out.solved = route::Build(in.route, in.section, in.res, &out.why);
      return;
    }
    std::vector<route::FieldLeaf> others =
        route::TubeLeaves(in.route, in.res.nodes, route::SizeOf(in.section),
                          before, out.reads, &out.tubeKey);
    out.fieldKey = route::CombineKeys(out.bodyKey, out.tubeKey);
    if (in.kept && out.fieldKey == in.keptFieldKey) {
      out.solved = in.kept;
      out.kept = true;
      return;
    }
    std::shared_ptr<const route::Field> field;
    if (!in.unchecked) {
      std::vector<route::FieldLeaf> leaves;
      for (const size_t l : out.leaves) {
        route::FieldLeaf f = job.leaves[l];
        f.mesh = job.meshes[l];
        leaves.push_back(std::move(f));
      }
      field = route::WithTubes(
          std::make_shared<const route::Field>(std::move(leaves)),
          std::move(others));
    }
    out.solved = route::BuildAround(in.route, in.section, in.res, &out.why,
                                    [&](const route::Reach&) { return field; });
  };
  for (int lv = 0; lv < levels && !bg.cancel.load(); lv++) {
    std::vector<size_t> now;
    std::vector<std::vector<route::Tube>> before;
    for (const RouteJobSlot& sl : job.slots)
      if (sl.input != SIZE_MAX && level[sl.input] == lv) {
        now.push_back(sl.input);
        std::vector<route::Tube>& b = before.emplace_back();
        for (size_t k = 0; k < pos[sl.input]; k++)
          if (tubeAt[k])
            b.push_back(*tubeAt[k]);
      }
    parallel::For(now.size(), [&](size_t q) {
      if (bg.cancel.load())
        return;
      solveOne(now[q], before[q]);
      job.outputs[now[q]].ran = true;
      const size_t landed = ++job.landed;
      bg.fraction.store(static_cast<double>(landed) / static_cast<double>(n));
    });
    for (const size_t i : now)
      if (job.outputs[i].ran)
        tubeAt[pos[i]] = tubeOf(i);
  }
  // the walk: each route keeping a clearance against the runs before it as
  // they finally are
  std::vector<route::Tube> walked;
  for (size_t k = 0; k < job.slots.size() && !bg.cancel.load(); k++) {
    const size_t i = job.slots[k].input;
    if (i != SIZE_MAX && job.inputs[i].clearance && job.outputs[i].ran) {
      uint64_t tk = 0;
      (void)route::TubeLeaves(job.inputs[i].route, job.inputs[i].res.nodes,
                              route::SizeOf(job.inputs[i].section), walked,
                              job.outputs[i].reads, &tk);
      if (tk != job.outputs[i].tubeKey) {
        solveOne(i, walked);
        tubeAt[k] = tubeOf(i);
        job.again++;
      }
    }
    if (tubeAt[k])
      walked.push_back(*tubeAt[k]);
  }
  job.solveMs = MsSince(t1);
}

void ApplyRouteJob(AppState& state, RouteJob& job, bool cancelled,
                   bool resubmit);

// Starts the job over `inputs` for the assembly in front. `leaves` is the
// pass's flattened assembly when a route keeping a clearance is among them.
void StartRouteJob(AppState& state, AssemblyDocument& asmDoc,
                   uint64_t asmSlotId, std::vector<RouteJobInput> inputs,
                   std::vector<RouteJobSlot> slots,
                   const route::Leaves* leaves) {
  const auto t0 = std::chrono::steady_clock::now();
  auto job = std::make_shared<RouteJob>();
  job->asmSlot = asmSlotId;
  job->asmDoc = &asmDoc;
  job->stamp = RouteWorldStamp(state, asmDoc);
  const bool flat = leaves != nullptr && leaves->Error().empty();
  for (RouteJobInput& in : inputs)
    if (in.clearance && !flat)
      in.unchecked = true;
  if (leaves != nullptr) {
    const size_t n = leaves->Size();
    job->leaves.reserve(n);
    job->identity.reserve(n);
    job->shapes.reserve(n);
    for (size_t i = 0; i < n; i++) {
      job->leaves.push_back(leaves->LeafAt(i));
      job->identity.push_back(leaves->IdentityAt(i));
      job->shapes.push_back(*leaves->ShapeAt(i));
    }
    job->meshes.resize(n);
    job->built.assign(n, 0);
    bool fields = false; // whether a solve reads the bodies' meshes
    for (const RouteJobInput& in : inputs)
      fields = fields || (in.clearance && !in.unchecked);
    if (fields) {
      std::vector<const CADShape*> unmeshed;
      for (const CADShape& s : job->shapes)
        if (s.IsValid() && s.PlacementId() != 0) {
          if (auto m = collide::Find(s))
            job->held.emplace(s.PlacementId(), std::move(m));
          else
            unmeshed.push_back(&s);
        }
      collide::CopyUnmeshed(unmeshed, job->copies);
    }
  }
  job->inputs = std::move(inputs);
  job->slots = std::move(slots);
  job->outputs.resize(job->inputs.size());
  job->prepareMs = MsSince(t0);
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = kRouteJobKind;
  bg->label = "Solving " + std::to_string(job->inputs.size()) + " route" +
              (job->inputs.size() == 1 ? "" : "s");
  bg->cancellable = true;
  bg->fraction.store(0.0);
  BackgroundJob& started = StartBackgroundJob(state, std::move(bg));
  BackgroundJob* bgp = &started;
  g_pending = job;
  started.finish = [job, bgp](AppState& st) {
    if (g_pending.lock() == job) {
      g_pending.reset();
      ApplyRouteJob(st, *job, bgp->cancel.load(), true);
    }
    return true;
  };
  started.thread = std::thread([job, bgp] {
    try {
      RunRouteJob(*job, *bgp);
    } catch (const std::exception& e) {
      bgp->error = e.what();
    }
    bgp->done.store(true);
  });
  LOG_INFO("routes: {} to solve off the frame (handed over in {:.1f} ms)",
           job->inputs.size(), job->prepareMs);
}

void ApplyRouteJob(AppState& state, RouteJob& job, bool cancelled,
                   bool resubmit) {
  // What the copies were meshed into is the original's mesh, whatever
  // happens to the runs: the next solve on the frame finds it.
  for (size_t l = 0; l < job.built.size(); l++)
    if (job.built[l] && job.meshes[l])
      collide::Adopt(job.shapes[l], job.meshes[l]);
  LOG_INFO("routes: off the frame, {} bodies meshed in {:.1f} ms, {} routes "
           "solved in {:.1f} ms ({} again in order)",
           job.meshedCount, job.meshMs, job.landed.load(), job.solveMs,
           job.again);
  const uint64_t slot = ActiveSlotId(state);
  if (!state.assembly || slot != job.asmSlot ||
      state.assembly.get() != job.asmDoc) {
    LOG_INFO("routes: the solve off the frame landed on another document; "
             "dropped");
    return;
  }
  AssemblyDocument& asmDoc = *state.assembly;
  if (cancelled || RouteWorldStamp(state, asmDoc) != job.stamp) {
    // Something moved while it ran (or it was cancelled): its runs answer
    // a question nobody asks now. The routes keep the runs they had; the
    // next solve builds what still needs it.
    LOG_INFO("routes: the solve off the frame was {}; its runs dropped",
             cancelled ? "cancelled" : "overtaken by an edit");
    if (!cancelled && resubmit) {
      RouteSolvesOffFrame offFrame;
      (void)SyncRoutes(state, asmDoc, slot);
    }
    return;
  }
  RouteSyncReport report;
  size_t solved = 0;
  for (size_t i = 0; i < job.inputs.size(); i++) {
    const RouteJobInput& in = job.inputs[i];
    const RouteJobOutput& out = job.outputs[i];
    Route* r = asmDoc.FindRouteById(in.id);
    if (r == nullptr || !out.ran || out.kept)
      continue; // a kept run is the one the route has
    solved++;
    if (!out.solved) {
      r->error = out.why;
      report.errored++;
      continue;
    }
    // The route writes the document itself, which no configuration copies:
    // the live part
    Document* part = PartDocById(state, r->partId);
    if (part == nullptr)
      continue; // SyncRoutes errored it already
    r->error.clear();
    RememberRun(*r); // the one it leaves, too: a run read from the file
    r->solved = out.solved;
    r->solvedKey = in.res.key;
    r->solvedFieldKey = out.fieldKey;
    RememberRun(*r);
    if (WriteSettled(state, *part, *r, *out.solved))
      report.written++;
    r->writtenStamp = part->SaveStamp();
  }
  if (report.written > 0)
    asmDoc.BumpVersion(); // what it places changed shape: resync
  LOG_INFO("routes: {} solved off the frame landed, {} written, {} errored",
           solved, report.written, report.errored);
  // The openings these runs pass through
  // (docs/assemblies/routing.md#openings).
  (void)SyncOpenings(state, asmDoc, slot);
}

} // namespace

uint64_t RouteWorldStamp(AppState& state, const AssemblyDocument& asmDoc) {
  inputhash::Hasher h;
  h.U64(asmDoc.InstanceId()); // which assembly: its version restarts
  h.U64(asmDoc.Version());
  for (size_t i = 0; i < state.parts.size(); i++) {
    h.U64(state.parts[i].id);
    if (const Document* d = SlotDoc(state, i)) {
      h.U64(d->InstanceId());
      h.U64(d->Version());
    }
  }
  return h.Digest();
}

RouteSyncHeld::RouteSyncHeld() { g_syncHeld = true; }
RouteSyncHeld::~RouteSyncHeld() { g_syncHeld = false; }
bool RouteSyncIsHeld() { return g_syncHeld; }

RouteSolvesOffFrame::RouteSolvesOffFrame() { g_offFrame = true; }
RouteSolvesOffFrame::~RouteSolvesOffFrame() { g_offFrame = false; }

bool RouteSolvesRunning(const AppState& state) {
  for (const std::unique_ptr<BackgroundJob>& job : state.backgroundJobs)
    if (job->kind == kRouteJobKind && !job->reaped && !job->done.load())
      return true;
  return false;
}

bool LandsRouteSolves(const std::string& method) {
  return method != "ping" && method != "frame_stats" &&
         method != "background_jobs" && method != "cancel_background_job";
}

// The job is then still running whenever the test looks, however fast this
// machine solves.
void HoldForTest(const std::atomic<bool>& cancel) {
  const int hold = TestRouteHoldMs();
  const auto until =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(hold);
  while (!cancel.load() && g_testRouteHoldMs.load() > 0 &&
         std::chrono::steady_clock::now() < until)
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

void SetTestRouteHold(int ms) { g_testRouteHoldMs.store(std::max(0, ms)); }

void LandRouteSolves(AppState& state) {
  bool cancelled = false, any = false;
  for (const std::unique_ptr<BackgroundJob>& job : state.backgroundJobs) {
    if (job->kind != kRouteJobKind || job->reaped)
      continue;
    any = true;
    if (job->thread.joinable())
      job->thread.join();
    job->done.store(true);
    cancelled = job->cancel.load();
  }
  if (!any)
    return;
  // Applied here, and the loop's reap records it. Nothing is started again
  // from inside a caller that is about to solve in place.
  if (const std::shared_ptr<RouteJob> pending = g_pending.lock()) {
    g_pending.reset();
    ApplyRouteJob(state, *pending, cancelled, false);
  }
}

bool RouteSolvesDeferred(const AppState& state) {
  return !g_deferredSlots.empty() &&
         state.projectGeneration == g_deferredProjectGeneration;
}

bool RouteSolveDeferred(const AppState& state, uint64_t asmSlotId) {
  return RouteSolvesDeferred(state) && g_deferredSlots.contains(asmSlotId);
}

namespace {

// Union-find over one assembly's occurrence ids.
struct OccurrenceGroups {
  std::map<uint64_t, uint64_t> parent;
  uint64_t Find(uint64_t x) {
    auto it = parent.try_emplace(x, x).first;
    while (it->second != x) {
      x = it->second;
      it = parent.try_emplace(x, x).first;
    }
    return x;
  }
  void Join(uint64_t a, uint64_t b) {
    if (a == 0 || b == 0)
      return;
    parent[Find(a)] = Find(b);
  }
};

// Every part slot an occurrence of `ref` places: the part, or each part
// anywhere under a placed sub-assembly.
void CollectPlacedParts(AppState& state, OccurrenceRef kind, uint64_t id,
                        std::set<uint64_t>& parts,
                        std::set<uint64_t>& assemblies) {
  if (kind == OccurrenceRef::Part) {
    parts.insert(id);
    return;
  }
  if (!assemblies.insert(id).second)
    return;
  if (const AssemblyDocument* sub = AssemblyDocById(state, id))
    for (const Occurrence& o : sub->GetOccurrences())
      CollectPlacedParts(state, o.refKind, o.partId, parts, assemblies);
}

} // namespace

std::set<uint64_t> RouteInputParts(AppState& state,
                                   const AssemblyDocument& asmDoc) {
  std::set<uint64_t> parts;
  if (asmDoc.GetRoutes().empty() && asmDoc.GetOpenings().empty())
    return parts;
  // What a route reads (docs/assemblies/routing.md#solving-off-the-frame):
  // the frames and points of the occurrences its nodes name, where those
  // occurrences stand, and -- keeping a clearance -- every body its box can
  // reach. Where they stand is the mate solve's: an occurrence is moved by
  // whatever its mates, the relations coupling those mates and its
  // attachment tie it to, and those read the geometry of the parts on their
  // other side, so a node's whole group of occurrences tied that way counts
  // (fixed or not: conservative). A clearance route counts every
  // occurrence, since which bodies fall in its box is the solve's answer.
  // Anything else that places an occurrence and is not listed here (a
  // motion's pose is not a solve input) would be a gap: add it here.
  OccurrenceGroups groups;
  for (const Occurrence& o : asmDoc.GetOccurrences()) {
    groups.Find(o.id);
    groups.Join(o.id, o.attachedTo);
  }
  for (const Mate& m : asmDoc.GetMates())
    groups.Join(m.a.occurrenceId, m.b.occurrenceId);
  // A relation's members: a mate of this document ties its two sides; one
  // inside a flexible placement ties the placement (the path's first id).
  const auto memberOcc = [&](uint64_t mate,
                             const std::vector<uint64_t>& path) -> uint64_t {
    if (!path.empty())
      return path.front();
    const Mate* m = asmDoc.FindMateById(mate);
    return m ? m->a.occurrenceId : 0;
  };
  for (const Relation& r : asmDoc.GetRelations()) {
    std::vector<uint64_t> members = {memberOcc(r.mateA, r.mateAPath),
                                     memberOcc(r.mateB, r.mateBPath)};
    for (const RelationTerm& t : r.terms)
      members.push_back(memberOcc(t.mate, t.path));
    uint64_t first = 0;
    for (const uint64_t o : members)
      if (o != 0) {
        if (first == 0)
          first = o;
        else
          groups.Join(first, o);
      }
  }
  bool everything = false;
  std::set<uint64_t> roots;
  for (const Route& r : asmDoc.GetRoutes()) {
    if (r.clearanceMm)
      everything = true;
    for (const RouteNode& n : r.nodes)
      roots.insert(groups.Find(n.at.occurrenceId));
  }
  // An opening reads its panel's body and the bodies of the parts it lets
  // through, where they stand (docs/assemblies/routing.md#openings); the
  // routes it lets through are routes above.
  for (const uint64_t occ : OpeningOccurrences(asmDoc))
    roots.insert(groups.Find(occ));
  std::set<uint64_t> assemblies;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    if (everything || roots.contains(groups.Find(o.id)))
      CollectPlacedParts(state, o.refKind, o.partId, parts, assemblies);
  // A part copying another (a Derived or a hole pattern link) changes when
  // its source does: the source counts too, and its sources in turn.
  std::vector<uint64_t> open(parts.begin(), parts.end());
  while (!open.empty()) {
    const uint64_t slot = open.back();
    open.pop_back();
    const Document* d = FeatureBuildDoc(state, slot);
    if (d == nullptr)
      continue;
    for (const auto& f : d->GetFeatures())
      if (const uint64_t src = derived::LinkSource(*f);
          src != 0 && parts.insert(src).second)
        open.push_back(src);
  }
  return parts;
}

bool RouteInputsBuilding(AppState& state, const AssemblyDocument& asmDoc) {
  if ((asmDoc.GetRoutes().empty() && asmDoc.GetOpenings().empty()) ||
      !AnyFeatureBuildPending(state))
    return false;
  for (const uint64_t slot : RouteInputParts(state, asmDoc))
    if (const Document* d = FeatureBuildDoc(state, slot);
        d != nullptr && d->PendingBuild() != nullptr)
      return true;
  return false;
}

bool RoutesPending(AppState& state, uint64_t asmSlotId) {
  if (RouteSolveDeferred(state, asmSlotId))
    return true;
  const AssemblyDocument* a = AssemblyDocById(state, asmSlotId);
  return a != nullptr && RouteInputsBuilding(state, *a);
}

bool AnyRoutesPending(AppState& state) {
  if (RouteSolvesDeferred(state))
    return true;
  if (!AnyFeatureBuildPending(state))
    return false;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (const AssemblyDocument* a = SlotAssembly(state, i);
        a != nullptr && RouteInputsBuilding(state, *a))
      return true;
  return false;
}

bool ReadsRoutes(const std::string& method) {
  static const std::set<std::string> kMethods = {"add_route",
                                                 "set_route",
                                                 "set_route_wires",
                                                 "remove_route",
                                                 "list_routes",
                                                 "route_report",
                                                 "insert_route_node",
                                                 "export_route_cut_list",
                                                 "get_state",
                                                 "bom",
                                                 "export_bom",
                                                 "check_requirements",
                                                 "render_sheet",
                                                 "export_drawing",
                                                 "route_clip_sites",
                                                 "clip_route",
                                                 "add_opening",
                                                 "set_opening",
                                                 "remove_opening",
                                                 "list_openings",
                                                 "export_route_problem",
                                                 "propose_route"};
  return kMethods.contains(method);
}

void PollDeferredRouteSolves(AppState& state) {
  if (g_deferredSlots.empty())
    return;
  if (state.projectGeneration != g_deferredProjectGeneration) {
    g_deferredSlots.clear();
    return;
  }
  // Each assembly whose routes no part they read still builds for; the
  // rest keep waiting.
  std::set<uint64_t> slots;
  for (auto it = g_deferredSlots.begin(); it != g_deferredSlots.end();) {
    const AssemblyDocument* a = AssemblyDocById(state, *it);
    if (a != nullptr && RouteInputsBuilding(state, *a)) {
      ++it;
      continue;
    }
    slots.insert(*it);
    it = g_deferredSlots.erase(it);
  }
  if (slots.empty())
    return;
  // Each assembly that asked: one not in front solved in place, as it was
  // asked; the one in front off the frame, last, so the in-place solves
  // join no job of its.
  const uint64_t active = state.assembly ? ActiveSlotId(state) : 0;
  for (const uint64_t slot : slots) {
    if (state.assembly && slot == active)
      continue;
    if (AssemblyDocument* a = AssemblyDocById(state, slot))
      (void)SyncRoutes(state, *a, slot);
  }
  if (state.assembly && slots.contains(active)) {
    RouteSolvesOffFrame offFrame;
    (void)SyncRoutes(state, *state.assembly, active);
  }
}

// ---- A route edit solved off the frame
// (docs/assemblies/routing.md#route-edits-off-the-frame)

struct RouteEditSolved {
  // the blind builds that do not build, by their store key: what
  // RouteBuildRefusal says while the edit lands
  std::map<uint64_t, std::string> failed;
  size_t built = 0; // solves the job ran (the store had none of them)
};

namespace {

constexpr const char* kRouteEditJobKind = "route_edit";

// What a trial of an edit would solve, in the order it asks: a route's
// blind build (RouteBuildRefusal), or a pass of SyncRoutes -- every route in
// solve order as the pass found it, and the bodies it flattened.
struct RouteEditCapture {
  struct Entry {
    Route r; // with the run it had, and its keys
    route::Section section;
    route::Resolution res;
    bool errored = false; // does not resolve: keeps the run it has
  };
  struct Step {
    bool blind = false;
    std::vector<Entry> entries; // one for a blind build
    std::shared_ptr<route::Leaves> leaves;
  };
  std::vector<Step> steps;
  bool deferred = false; // a part the routes read builds: no trial
};
RouteEditCapture* g_capture = nullptr;
const RouteEditSolved* g_landing = nullptr;

// SyncRoutes while a trial runs: what each route would be solved from, and
// nothing solved, written or started.
void CaptureRoutes(AppState& state, AssemblyDocument& asmDoc,
                   uint64_t asmSlotId) {
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  std::set<uint64_t> unmirrored;
  for (Route& r : asmDoc.GetRoutes()) {
    std::string why;
    if (r.mirrorOf &&
        !route::DeriveMirror(asmDoc, r, parts, assemblies, &why)) {
      r.error = why;
      unmirrored.insert(r.id);
    }
  }
  RouteEditCapture::Step step;
  bool clears = false;
  for (const size_t oi : route::SolveOrder(asmDoc.GetRoutes())) {
    const Route& r = asmDoc.GetRoutes()[oi];
    RouteEditCapture::Entry& e = step.entries.emplace_back();
    e.r = r;
    e.errored = true;
    if (unmirrored.count(r.id))
      continue;
    std::string why;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section)
      continue;
    e.res = route::Resolve(asmDoc, r, *section, parts, assemblies);
    if (!e.res.error.empty())
      continue;
    // a route added by the trial has no part yet (AddRoute makes it only
    // in place); the route's own part, the live part
    const Document* part = PartDocById(state, r.partId);
    if (r.partId != 0 &&
        (part == nullptr || part->RouteOwnerOf().route != r.id ||
         part->RouteOwnerOf().assembly != asmSlotId))
      continue;
    e.section = *section;
    e.errored = false;
    clears = clears || r.clearanceMm.has_value();
  }
  if (clears)
    step.leaves = std::make_shared<route::Leaves>(asmDoc, parts, assemblies);
  g_capture->steps.push_back(std::move(step));
}

// Every document's version, and which ones there are: what a trial must
// leave as it found it.
uint64_t DocumentsStamp(AppState& state) {
  inputhash::Hasher h;
  for (size_t i = 0; i < state.parts.size(); i++) {
    h.U64(state.parts[i].id);
    if (const Document* d = SlotDoc(state, i)) {
      h.U64(d->InstanceId());
      h.U64(d->Version());
    }
  }
  return h.Digest();
}

// The job: each step solved in turn, as the edit in place would solve it,
// into the run store. A blind build that does not build ends it: the edit
// stops there in place too.
void RunRouteEdit(const RouteEditCapture& capture, RouteEditSolved& out,
                  BackgroundJob& bg) {
  if (const int hold = TestRouteHoldMs(); hold > 0) {
    const auto until =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(hold);
    while (!bg.cancel.load() && g_testRouteHoldMs.load() > 0 &&
           std::chrono::steady_clock::now() < until)
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const route::hermite::Remember remember; // as the edit in place's
  const uint64_t before = route::ThreadBuildCount();
  size_t done = 0;
  for (const RouteEditCapture::Step& step : capture.steps) {
    if (bg.cancel.load())
      return;
    bg.fraction.store(static_cast<double>(done++) /
                      static_cast<double>(capture.steps.size()));
    if (step.blind) {
      const RouteEditCapture::Entry& e = step.entries.front();
      std::string why;
      if (!route::BuildStored(e.r, e.section, e.res, &why, nullptr).run) {
        out.failed[route::RunStore::KeyOf(e.r, e.res, nullptr, false)] = why;
        break;
      }
      continue;
    }
    // SyncRoutes' walk, run for run (docs/assemblies/routing.md
    // #routes-keep-clear-of-each-other)
    std::vector<route::Tube> tubes;
    const route::Surroundings around{step.leaves.get(), &tubes};
    for (const RouteEditCapture::Entry& e : step.entries) {
      if (bg.cancel.load())
        return;
      const Route& r = e.r;
      std::shared_ptr<const route::Solved> run = r.solved;
      if (!e.errored) {
        bool kept = r.solved && e.res.key == r.solvedKey;
        if (kept && r.clearanceMm) {
          uint64_t tk = 0;
          (void)route::TubeLeaves(r, e.res.nodes, route::SizeOf(e.section),
                                  tubes, r.solved->reads, &tk);
          kept = route::CombineKeys(step.leaves->Key(r.solved->reads), tk) ==
                 r.solvedFieldKey;
        }
        if (!kept) {
          std::string why;
          if (auto built = route::BuildStored(r, e.section, e.res, &why,
                                              r.clearanceMm ? &around : nullptr)
                               .run)
            run = std::move(built);
        }
      }
      if (run)
        tubes.push_back(route::MakeTube(r, run));
    }
  }
  out.built = route::ThreadBuildCount() - before;
}

} // namespace

uint64_t StartRouteEdit(AppState& state,
                        const std::function<void(AppState&)>& trial,
                        const std::string& label, RouteEditDone done,
                        uint64_t owner) {
  if (!state.assembly || g_capture != nullptr)
    return 0;
  const auto t0 = std::chrono::steady_clock::now();
  AssemblyDocument& asmDoc = *state.assembly;
  // What the trial is undone to: the assembly and its history as they are,
  // every other document checked unchanged after.
  AssemblyHistory& h = state.assemblyHistory;
  AssemblyDocument before = asmDoc;
  const size_t undo = h.undo.size();
  const auto redo = h.redo;
  const auto redoStamps = h.redoStamps;
  const auto partSteps = h.partSteps;
  const uint64_t docs = DocumentsStamp(state);
  const uint64_t slot = ActiveSlotId(state);
  auto capture = std::make_shared<RouteEditCapture>();
  bool refused = false;
  std::shared_ptr<OpeningAsks> openings;
  {
    g_capture = capture.get();
    BeginOpeningTrial();
    struct Off {
      std::shared_ptr<OpeningAsks>& openings;
      ~Off() {
        g_capture = nullptr;
        openings = EndOpeningTrial();
      }
    } off{openings};
    try {
      trial(state);
    } catch (...) {
      refused = true; // the edit in place says why
    }
  }
  const uint64_t trialVersion = state.assembly ? state.assembly->Version() : 0;
  // Copied back, not moved: each vector keeps its storage, so a Route,
  // Opening or Occurrence a caller holds across the edit (the Routes panel
  // drawing the route it edits) is still where it was, with what it held.
  if (state.assembly.get() == &asmDoc)
    asmDoc = before;
  h.undo.resize(std::min(h.undo.size(), undo));
  h.undoStamps.resize(std::min(h.undoStamps.size(), undo));
  h.redo = redo;
  h.redoStamps = redoStamps;
  h.partSteps = partSteps;
  size_t steps = 0;
  for (const RouteEditCapture::Step& s : capture->steps)
    if (s.blind || std::any_of(s.entries.begin(), s.entries.end(),
                               [](const RouteEditCapture::Entry& e) {
                                 return !e.errored;
                               }))
      steps++;
  // and the openings it would solve (docs/assemblies/routing.md#openings)
  if (openings)
    steps += OpeningAskCount(*openings);
  const char* why = refused                           ? "refused"
                    : capture->deferred               ? "waits for a build"
                    : state.assembly.get() != &asmDoc ? "left the assembly"
                    : DocumentsStamp(state) != docs   ? "wrote a document"
                    : steps == 0                      ? "solves nothing"
                                                      : nullptr;
  if (refused && DocumentsStamp(state) != docs)
    LOG_WARN("routes: edit '{}' was refused in its trial after writing a "
             "document, which the trial does not put back",
             label);
  if (why != nullptr) {
    // As it was, version and all: the edit is made in place next, and
    // reaches the versions the trial did with the same content.
    LOG_INFO("routes: edit '{}' made in place (its trial {})", label, why);
    return 0;
  }
  // Past every version the trial reached, so that nothing it worked out is
  // taken for what another edit makes meanwhile; not an edit (SaveStamp
  // stays).
  while (asmDoc.Version() <= trialVersion)
    asmDoc.BumpRenderVersion();
  // The bodies' meshes, made on the worker from copies.
  const auto copies = std::make_shared<collide::ShapeCopies>();
  for (RouteEditCapture::Step& s : capture->steps)
    if (s.leaves)
      s.leaves->MeshOnCopies(copies);
  auto outcome = std::make_shared<RouteEditOutcome>();
  outcome->slot = slot;
  outcome->stamp = RouteWorldStamp(state, asmDoc);
  auto solved = std::make_shared<RouteEditSolved>();
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = kRouteEditJobKind;
  bg->label = label;
  bg->cancellable = true;
  bg->owner = owner;
  bg->fraction.store(0.0);
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([capture, solved, openings, raw] {
    try {
      RunRouteEdit(*capture, *solved, *raw);
      if (openings && !raw->cancel.load())
        SolveOpeningAsks(*openings, raw->cancel);
    } catch (const std::exception& e) {
      raw->error = e.what();
    } catch (const Standard_Failure& e) {
      raw->error = e.GetMessageString();
    }
    raw->done.store(true); // last
  });
  bg->finish = [outcome, solved, openings, raw, done = std::move(done),
                label](AppState& st) {
    outcome->cancelled = raw->cancel.load();
    outcome->error = raw->error;
    outcome->solved = solved;
    if (openings && !outcome->cancelled && outcome->error.empty())
      FileOpeningAsks(*openings);
    LOG_INFO("routes: edit '{}' solved off the frame ({} built{})", label,
             solved->built, outcome->cancelled ? ", cancelled" : "");
    if (done)
      done(st, *outcome);
    return true;
  };
  outcome->job = StartBackgroundJob(state, std::move(bg)).id;
  LOG_INFO(
      "routes: edit '{}' off the frame, {} steps (its trial took {:.1f} ms)",
      label, steps, MsSince(t0));
  return outcome->job;
}

bool RouteEditTrialRunning() { return g_capture != nullptr; }

bool RouteEditCurrent(AppState& state, const RouteEditOutcome& outcome) {
  return state.assembly && ActiveSlotId(state) == outcome.slot &&
         RouteWorldStamp(state, *state.assembly) == outcome.stamp;
}

LandingRouteEdit::LandingRouteEdit(const RouteEditOutcome& outcome) {
  g_landing = outcome.solved.get();
}
LandingRouteEdit::~LandingRouteEdit() { g_landing = nullptr; }

bool RouteEditsRunning(const AppState& state) {
  for (const std::unique_ptr<BackgroundJob>& job : state.backgroundJobs)
    if (job->kind == kRouteEditJobKind && !job->reaped && !job->done.load())
      return true;
  return false;
}

void EditRoutesOffFrame(
    AppState& state, const std::string& label, RouteEditFn edit,
    std::function<void(AppState&, const std::string& why)> after) {
  const auto trial = [edit](AppState& st) {
    if (!edit(st, nullptr).empty())
      throw std::runtime_error("refused");
  };
  const auto landed = [edit, after](AppState& st, const RouteEditOutcome& o) {
    std::string why;
    if (o.cancelled)
      why = "cancelled: nothing was changed";
    else if (!o.error.empty())
      why = o.error;
    else if (!RouteEditCurrent(st, o))
      why = kRouteEditOvertaken;
    else {
      const LandingRouteEdit landing(o);
      why = edit(st, &o);
    }
    if (after)
      after(st, why);
  };
  if (StartRouteEdit(state, trial, label, landed) != 0)
    return;
  const std::string why = edit(state, nullptr);
  if (after)
    after(state, why);
}

RouteSyncReport SyncRoutes(AppState& state, AssemblyDocument& asmDoc,
                           uint64_t asmSlotId) {
  RouteSyncReport report;
  // A trial (StartRouteEdit) notes what it would solve, and writes nothing.
  if (g_capture != nullptr) {
    if (!asmDoc.GetRoutes().empty()) {
      if (RouteInputsBuilding(state, asmDoc)) {
        g_capture->deferred = true;
        report.deferred = true;
        return report;
      }
      CaptureRoutes(state, asmDoc, asmSlotId);
    }
    // and what the openings after them would solve; noted, nothing written
    (void)SyncOpenings(state, asmDoc, asmSlotId);
    return report;
  }
  // The openings after the routes they let through
  // (docs/assemblies/routing.md#openings); none of either costs a test.
  if (asmDoc.GetRoutes().empty() && asmDoc.GetOpenings().empty()) {
    (void)SyncOpenings(state, asmDoc, asmSlotId);
    return report;
  }
  // A solve in place first lands one running off the frame: the routes it
  // solved are current then, and are not solved twice.
  if (!g_offFrame && !asmDoc.GetRoutes().empty())
    LandRouteSolves(state);
  if (RouteInputsBuilding(state, asmDoc)) {
    // A part the routes read (RouteInputParts) still lacks its finished
    // bodies and landing its feature moves RouteWorldStamp anyway: this
    // assembly's routes are solved when it lands (PollDeferredRouteSolves),
    // never against unbuilt bodies. A part building that no route reads
    // holds nothing up. Meanwhile a request that reads or edits routes waits
    // parked (RoutesPending, docs/architecture.md#requests-that-wait),
    // so nothing answers from the run before the edit.
    if (g_deferredProjectGeneration != state.projectGeneration)
      g_deferredSlots.clear();
    g_deferredSlots.insert(asmSlotId);
    g_deferredProjectGeneration = state.projectGeneration;
    report.deferred = true;
    return report;
  }
  g_deferredSlots.erase(asmSlotId);
  std::vector<RouteJobInput> deferred;
  const auto t0 = std::chrono::steady_clock::now();
  size_t built = 0;
  double flattenMs = 0.0;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  // The bodies a route keeping a clearance is measured and steered against
  // (docs/assemblies/routing.md#clearance): flattened once a pass, and only
  // when such a route asks.
  std::optional<route::Leaves> leaves;
  const auto allLeaves = [&]() -> const route::Leaves& {
    if (!leaves) {
      const auto f0 = std::chrono::steady_clock::now();
      leaves.emplace(asmDoc, parts, assemblies);
      flattenMs = std::chrono::duration<double, std::milli>(
                      std::chrono::steady_clock::now() - f0)
                      .count();
    }
    return *leaves;
  };
  // The other hands first: a mirror's clearance and priority are its
  // source's, and the order reads them.
  std::set<uint64_t> unmirrored;
  for (Route& r : asmDoc.GetRoutes()) {
    std::string why;
    if (r.mirrorOf &&
        !route::DeriveMirror(asmDoc, r, parts, assemblies, &why)) {
      r.error = why;
      report.errored++;
      unmirrored.insert(r.id);
    }
  }
  // In solve order (docs/assemblies/routing.md
  // #routes-keep-clear-of-each-other): a route keeping a clearance is held
  // clear of the runs before it, `tubes` -- each route's run as it stands
  // once its turn is over (solved now, kept, or the last good one its part
  // holds). Once one is left to the job, every later route keeping a
  // clearance goes too, with the run it has: the job keys it against the
  // runs before it as they land, and keeps it when nothing it reads moved.
  std::vector<route::Tube> tubes;
  std::vector<RouteJobSlot> slots; // the job's view of the order
  bool behindJob = false;
  // The field a route keeping a clearance reads within `reads`: the bodies
  // there and the runs before it, and the key over both.
  const auto fieldKeyOf = [&](const Route& r, const route::Section& section,
                              const route::Resolution& res,
                              const route::Reach& reads) {
    uint64_t tk = 0;
    (void)route::TubeLeaves(r, res.nodes, route::SizeOf(section), tubes, reads,
                            &tk);
    return route::CombineKeys(allLeaves().Key(reads), tk);
  };
  const auto syncOne = [&](Route& r) {
    std::string why;
    if (unmirrored.count(r.id))
      return;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section) {
      r.error = why;
      report.errored++;
      return;
    }
    const route::Resolution res =
        route::Resolve(asmDoc, r, *section, parts, assemblies);
    if (!res.error.empty()) {
      r.error = res.error;
      report.errored++;
      return;
    }
    // The route writes the document itself, which no configuration copies:
    // the live part
    Document* part = PartDocById(state, r.partId);
    if (part == nullptr || part->RouteOwnerOf().route != r.id ||
        part->RouteOwnerOf().assembly != asmSlotId) {
      r.error = "its part (slot " + std::to_string(r.partId) +
                ") is gone: remove the route and add it again";
      report.errored++;
      return;
    }
    const bool toJob = g_offFrame && behindJob && r.clearanceMm.has_value();
    // Nothing it reads moved -- with a clearance, nor a body or a run before
    // it in the region its solve could read: no solve. Its run is the one it
    // has (this session's, or the one saved with the project:
    // docs/assemblies/routing.md#a-saved-solution); the part is written
    // only when something else changed it since, and then only if it no
    // longer holds that run.
    if (!toJob && r.solved && res.key == r.solvedKey &&
        (!r.clearanceMm ||
         fieldKeyOf(r, *section, res, r.solved->reads) == r.solvedFieldKey)) {
      r.error.clear();
      if (part->SaveStamp() != r.writtenStamp) {
        if (WriteSettled(state, *part, r, *r.solved))
          report.written++;
        r.writtenStamp = part->SaveStamp();
      }
      return;
    }
    // A run it had before at these keys -- a pose seen before: that run, as
    // the last one is kept, and its part written with the bits it held then
    // (docs/assemblies/routing.md#a-pose-seen-before).
    if (!toJob)
      for (const Route::Recent& was : r.recent) {
        if (was.key != res.key ||
            (r.clearanceMm &&
             fieldKeyOf(r, *section, res, was.run->reads) != was.fieldKey))
          continue;
        r.error.clear();
        const Route::Recent take = was; // RememberRun reorders the list
        RememberRun(r);
        r.solved = take.run;
        r.solvedKey = take.key;
        r.solvedFieldKey = take.fieldKey;
        RememberRun(r);
        report.recalled++;
        if (WriteSettled(state, *part, r, *r.solved))
          report.written++;
        r.writtenStamp = part->SaveStamp();
        return;
      }
    if (g_offFrame) {
      // Left to the job: the run it has stays meanwhile.
      RouteJobInput in;
      in.id = r.id;
      in.route = r;
      in.route.solved = nullptr; // the job reads the definition only
      in.section = *section;
      in.res = res;
      in.clearance = r.clearanceMm.has_value();
      in.prior = r.solved;
      if (r.solved && res.key == r.solvedKey) {
        // its own key unchanged: the job keeps this run if the field's is
        in.kept = r.solved;
        in.keptFieldKey = r.solvedFieldKey;
      }
      if (in.clearance)
        (void)allLeaves(); // flattened here, handed to the job by value
      slots.push_back({deferred.size(), {}});
      deferred.push_back(std::move(in));
      behindJob = true;
      return;
    }
    // Moved in its region, but nothing this solve asked about -- or a pose
    // solved before (an undo): that run, not a solve
    // (docs/assemblies/routing.md#what-a-solve-asked).
    const route::Surroundings around{r.clearanceMm ? &allLeaves() : nullptr,
                                     &tubes};
    const route::StoredBuild build = route::BuildStored(
        r, *section, res, &why, r.clearanceMm ? &around : nullptr);
    const std::shared_ptr<const route::Solved>& solved = build.run;
    const uint64_t fieldKey = build.fieldKey;
    if (!build.reused)
      built++;
    if (!solved) {
      r.error = why;
      report.errored++;
      return;
    }
    r.error.clear();
    RememberRun(r); // the one it leaves, too: a run read from the file
    r.solved = solved;
    r.solvedKey = res.key;
    r.solvedFieldKey = fieldKey;
    RememberRun(r);
    if (WriteSettled(state, *part, r, *solved))
      report.written++;
    r.writtenStamp = part->SaveStamp();
  };
  for (const size_t oi : route::SolveOrder(asmDoc.GetRoutes())) {
    Route& r = asmDoc.GetRoutes()[oi];
    const size_t jobBefore = deferred.size();
    syncOne(r);
    if (deferred.size() > jobBefore)
      continue; // its run is the job's to say
    if (r.solved) {
      tubes.push_back(route::MakeTube(r, r.solved));
      slots.push_back({SIZE_MAX, tubes.back()});
    }
  }
  if (report.written > 0)
    asmDoc.BumpVersion(); // what it places changed shape: resync
  if (!deferred.empty())
    StartRouteJob(state, asmDoc, asmSlotId, std::move(deferred),
                  std::move(slots), leaves ? &*leaves : nullptr);
  else // with routes still solving, when their job lands
    (void)SyncOpenings(state, asmDoc, asmSlotId);
  if (built > 0 || report.recalled > 0)
    LOG_INFO("routes: {} of {} solved, {} given a run they had, {} written, "
             "in {:.1f} ms (the bodies flattened in {:.1f} ms)",
             built, asmDoc.GetRoutes().size(), report.recalled, report.written,
             std::chrono::duration<double, std::milli>(
                 std::chrono::steady_clock::now() - t0)
                 .count(),
             flattenMs);
  return report;
}

std::string RouteBuildRefusal(AppState& state, const Route& r) {
  if (!state.assembly)
    return "the active document is not an assembly: a route runs between "
           "parts of one (set_active_part)";
  if (std::string why = route::ShapeRefusal(r); !why.empty())
    return why;
  std::string why;
  const auto section = route::ResolveSection(r, state.projectRouteTypes, &why);
  if (!section)
    return why;
  for (const RouteNode& n : r.nodes) {
    const Occurrence* o = state.assembly->FindById(n.at.occurrenceId);
    if (o == nullptr)
      return "node " + std::to_string(n.id) + ": no occurrence " +
             std::to_string(n.at.occurrenceId) + " (list_occurrences)";
    if (IsRoutePart(state, o->partId))
      return "node " + std::to_string(n.id) + " is on '" + o->name +
             "', which is a route's own part: a run is placed by the parts "
             "it passes, not by another run";
  }
  const route::Resolution res =
      route::Resolve(*state.assembly, r, *section, PartResolverFor(state),
                     AssemblyResolverFor(state));
  if (!res.error.empty())
    return res.error;
  if (g_capture != nullptr) {
    // a trial: built on the job, in the order the edit asks
    RouteEditCapture::Step& step = g_capture->steps.emplace_back();
    step.blind = true;
    step.entries.push_back({r, *section, res, false});
    return {};
  }
  if (g_landing != nullptr)
    if (const auto it = g_landing->failed.find(
            route::RunStore::KeyOf(r, res, nullptr, false));
        it != g_landing->failed.end())
      return it->second; // the job's build of it
  // (kept in the store, so the solve after it does not build it again)
  if (!route::BuildStored(r, *section, res, &why, nullptr).run)
    return why;
  return {};
}

static std::string MirroredRouteRefusal(const AssemblyDocument& asmDoc,
                                        const Route& r) {
  std::string src = "route " + std::to_string(r.mirrorOf->route);
  for (const Route& x : asmDoc.GetRoutes())
    if (x.id == r.mirrorOf->route)
      src = "'" + x.name + "'";
  return "route '" + r.name + "' is the other hand of " + src +
         ": it takes its nodes and section from there, so edit " + src +
         " (docs/assemblies/routing.md#a-routes-other-hand)";
}

uint64_t AddRoute(AppState& state, Route r, std::string* error) {
  // the spans of the check's blind run are those the solve starts from
  const route::hermite::Remember remember;
  if (std::string why = RouteBuildRefusal(state, r); !why.empty()) {
    if (error)
      *error = why;
    return 0;
  }
  const uint64_t asmSlotId = ActiveSlotId(state);
  SnapshotAssembly(state);
  const bool unnamed = r.name.empty();
  const uint64_t id = state.assembly->AddRoute(std::move(r));
  Route* added = state.assembly->FindRouteById(id);
  if (unnamed)
    added->name = "Route " + std::to_string(id);
  if (g_capture != nullptr) {
    // a trial makes no tab: the route is solved without its part, which
    // holds no body before its first run is written
    (void)SyncRoutes(state, *state.assembly, asmSlotId);
    return id;
  }
  added->partId = MakeRoutePart(state, added->name, asmSlotId, id);
  Occurrence o;
  o.name = added->name;
  o.partId = added->partId;
  o.fixed = true;
  const uint64_t occ = state.assembly->AddOccurrence(o);
  state.assembly->FindRouteById(id)->occurrenceId = occ;
  (void)SyncRoutes(state, *state.assembly, asmSlotId);
  return id;
}

bool SetRoute(AppState& state, uint64_t id, Route r, std::string* error) {
  const route::hermite::Remember remember; // as AddRoute's
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr) {
    if (error)
      *error = "no route " + std::to_string(id) + " here (list_routes)";
    return false;
  }
  r.id = id;
  r.partId = old->partId;
  r.occurrenceId = old->occurrenceId;
  if (old->mirrorOf) {
    if (error)
      *error = MirroredRouteRefusal(*state.assembly, *old);
    return false;
  }
  if (std::string why = RouteBuildRefusal(state, r); !why.empty()) {
    if (error)
      *error = why;
    return false;
  }
  SnapshotAssembly(state);
  *state.assembly->FindRouteById(id) = std::move(r); // transient cleared
  state.assembly->BumpVersion();
  (void)SyncRoutes(state, *state.assembly, ActiveSlotId(state));
  return true;
}

namespace {

// A stated span (docs/assemblies/routing.md#flexible-routes) that `r` --
// the route with stop `node` inserted -- no longer has between consecutive
// stops: the refusal naming it, else "".
std::string SpanSplitBy(const Route& r, const RouteNode& node) {
  if (node.kind != RouteNodeKind::Stop)
    return {};
  const auto label = [&](uint64_t id) {
    const RouteNode* n = r.FindNode(id);
    return n == nullptr || n->name.empty() ? "node " + std::to_string(id)
                                           : "'" + n->name + "'";
  };
  for (size_t i = 0; i < r.spans.size(); i++) {
    Route probe = r;
    probe.spans = {r.spans[i]};
    if (route::ShapeRefusal(probe).rfind("spans[", 0) == 0)
      return "the stop falls inside stated span " + label(r.spans[i].from) +
             " to " + label(r.spans[i].to) + " (spans[" + std::to_string(i) +
             "]), which then no longer runs between consecutive stops: "
             "set_route the route's `spans` with the stop in them";
  }
  return {};
}

// A route's run as nodes go into it: where along each branch every node of
// it lies, the ones put in so far among them (a chain is one branch).
struct RunNodes {
  struct Branch {
    const route::Solved::Branch* run = nullptr; // a tree's
    std::vector<uint64_t> nodes;
    std::vector<double> nodeS;
  };
  std::vector<Branch> branches;
};

RunNodes NodesAlong(const Route& r) {
  RunNodes out;
  if (!r.solved)
    return out;
  if (r.segments.empty()) {
    RunNodes::Branch b;
    b.nodeS = r.solved->nodeS;
    for (const RouteNode& n : r.nodes)
      b.nodes.push_back(n.id);
    out.branches.push_back(std::move(b));
    return out;
  }
  for (const route::Solved::Branch& b : r.solved->branches)
    out.branches.push_back({&b, b.nodes, b.nodeS});
  return out;
}

// Puts `node` into `r` -- after node `after`, or where it falls along the run
// `old` has, `run` saying which nodes lie where along it. "" or why not.
std::string PutNode(AppState& state, const Route& old, Route& r, RunNodes& run,
                    const RouteNode& node, std::optional<uint64_t> after) {
  // where the node is
  const auto place = [&](glm::dvec3& p) -> std::string {
    std::string why;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section)
      return why;
    Route probe = r;
    probe.nodes = {node};
    probe.segments.clear();
    probe.wires.clear();
    const route::Resolution res =
        route::Resolve(*state.assembly, probe, *section, PartResolverFor(state),
                       AssemblyResolverFor(state));
    if (!res.error.empty())
      return res.error;
    p = res.nodes[0].at;
    return {};
  };
  if (!r.segments.empty()) {
    // A tree: the node goes where it falls, on the nearest branch, between
    // the two nodes of that branch it lies between; its segment is split.
    if (after)
      return "route '" + r.name +
             "' is a tree (it has `segments`): a node goes where it "
             "falls along it, so give no `after` (or set_route its "
             "nodes and segments)";
    if (!old.solved)
      return "route '" + r.name +
             "' has no solved run to place the "
             "node along" +
             (old.error.empty() ? std::string() : ": " + old.error);
    glm::dvec3 p(0.0);
    if (std::string why = place(p); !why.empty())
      return why;
    double best = 1e300, bestS = 0.0;
    RunNodes::Branch* on = nullptr;
    size_t i = 0;
    for (RunNodes::Branch& br : run.branches) {
      double d = 0.0;
      const double sAt = route::NearestArcLength(*br.run, p, &d);
      if (d >= best || br.nodes.size() < 2)
        continue;
      best = d;
      bestS = sAt;
      on = &br;
      i = 0;
      while (i + 2 < br.nodes.size() && br.nodeS[i + 1] <= sAt)
        i++;
    }
    const uint64_t a = on ? on->nodes[i] : 0, b = on ? on->nodes[i + 1] : 0;
    bool split = false;
    for (size_t k = 0; k < r.segments.size() && !split; k++) {
      auto& [x, y] = r.segments[k];
      if ((x == a && y == b) || (x == b && y == a)) {
        const uint64_t other = y;
        y = node.id;
        r.segments.insert(r.segments.begin() + static_cast<std::ptrdiff_t>(k) +
                              1,
                          {node.id, other});
        split = true;
      }
    }
    if (!split)
      return "route '" + r.name + "': no segment between nodes " +
             std::to_string(a) + " and " + std::to_string(b);
    const auto at = static_cast<std::ptrdiff_t>(i) + 1;
    on->nodes.insert(on->nodes.begin() + at, node.id);
    on->nodeS.insert(on->nodeS.begin() + at, bestS);
    r.nodes.push_back(node);
    return SpanSplitBy(r, node);
  }
  size_t at = 1; // insert before this index
  if (after) {
    const auto it =
        std::find_if(r.nodes.begin(), r.nodes.end(),
                     [&](const RouteNode& n) { return n.id == *after; });
    if (it == r.nodes.end())
      return "route '" + r.name + "' has no node " + std::to_string(*after);
    if (it + 1 == r.nodes.end())
      return "node " + std::to_string(*after) +
             " is the route's last: a node goes between its ends "
             "(set_route `nodes` to extend it)";
    at = static_cast<size_t>(it - r.nodes.begin()) + 1;
  } else {
    if (!old.solved)
      return "route '" + r.name +
             "' has no solved run to place the node along" +
             (old.error.empty() ? std::string() : ": " + old.error) +
             "; name the node it follows (`after`)";
    glm::dvec3 p(0.0);
    if (std::string why = place(p); !why.empty())
      return why;
    const double s = route::NearestArcLength(*old.solved, p);
    std::vector<double>& ns = run.branches.front().nodeS;
    for (size_t i = 1; i + 1 < ns.size() && i + 1 < r.nodes.size(); i++)
      if (ns[i] <= s)
        at = i + 1;
    if (at <= ns.size())
      ns.insert(ns.begin() + static_cast<std::ptrdiff_t>(at), s);
  }
  r.nodes.insert(r.nodes.begin() + static_cast<std::ptrdiff_t>(at), node);
  return SpanSplitBy(r, node);
}

} // namespace

std::vector<uint64_t> InsertRouteNodes(AppState& state, uint64_t id,
                                       std::vector<RouteNode> nodes,
                                       std::optional<uint64_t> after,
                                       std::string* error) {
  const auto fail = [&](const std::string& why) {
    if (error)
      *error = why;
    return std::vector<uint64_t>{};
  };
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr)
    return fail("no route " + std::to_string(id) + " here (list_routes)");
  if (old->mirrorOf)
    return fail(MirroredRouteRefusal(*state.assembly, *old));
  Route r = *old;
  uint64_t next = 1;
  for (const RouteNode& n : r.nodes)
    next = std::max(next, n.id + 1);
  RunNodes run = NodesAlong(*old);
  std::vector<uint64_t> ids;
  for (RouteNode& node : nodes) {
    node.id = next++;
    if (std::string why = PutNode(state, *old, r, run, node, after);
        !why.empty())
      return fail(why);
    ids.push_back(node.id);
    if (after)
      after = node.id; // the next one after it
  }
  if (!SetRoute(state, id, std::move(r), error))
    return {};
  return ids;
}

uint64_t InsertRouteNode(AppState& state, uint64_t id, RouteNode node,
                         std::optional<uint64_t> after, std::string* error) {
  const std::vector<uint64_t> ids =
      InsertRouteNodes(state, id, {std::move(node)}, after, error);
  return ids.empty() ? 0 : ids.front();
}

bool RemoveRouteNode(AppState& state, uint64_t id, uint64_t node,
                     std::string* error) {
  const auto fail = [&](const std::string& why) {
    if (error)
      *error = why;
    return false;
  };
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr)
    return fail("no route " + std::to_string(id) + " here (list_routes)");
  if (old->mirrorOf)
    return fail(MirroredRouteRefusal(*state.assembly, *old));
  Route r = *old;
  const auto it =
      std::find_if(r.nodes.begin(), r.nodes.end(),
                   [&](const RouteNode& n) { return n.id == node; });
  if (it == r.nodes.end())
    return fail("route '" + r.name + "' has no node " + std::to_string(node));
  if (r.nodes.size() <= 2)
    return fail("route '" + r.name +
                "' runs between its two nodes: remove the route instead");
  for (const RouteWire& w : r.wires)
    if (w.from == node || w.to == node)
      return fail("wire '" + w.name + "' ends at node " + std::to_string(node) +
                  ": give it another end first");
  for (size_t i = 0; i < r.spans.size(); i++)
    if (r.spans[i].from == node || r.spans[i].to == node)
      return fail("stated span " + std::to_string(r.spans[i].from) + " to " +
                  std::to_string(r.spans[i].to) + " (spans[" +
                  std::to_string(i) + "]) ends at node " +
                  std::to_string(node) +
                  ": set_route the route's `spans` without it first");
  if (!r.segments.empty()) {
    // A tree: only a node two segments meet at leaves one run behind.
    std::vector<size_t> at;
    for (size_t k = 0; k < r.segments.size(); k++)
      if (r.segments[k].first == node || r.segments[k].second == node)
        at.push_back(k);
    if (at.size() != 2)
      return fail("node " + std::to_string(node) + " of route '" + r.name +
                  "' is " + (at.size() < 2 ? "an end" : "a breakout") +
                  " of its tree: set_route its `nodes` and `segments`");
    const auto other = [&](size_t k) {
      return r.segments[k].first == node ? r.segments[k].second
                                         : r.segments[k].first;
    };
    r.segments[at[0]] = {other(at[0]), other(at[1])};
    r.segments.erase(r.segments.begin() + static_cast<std::ptrdiff_t>(at[1]));
  }
  r.nodes.erase(it);
  return SetRoute(state, id, std::move(r), error);
}

bool MoveRouteNode(AppState& state, uint64_t id, uint64_t node, uint64_t onto,
                   std::string* error) {
  const auto fail = [&](const std::string& why) {
    if (error)
      *error = why;
    return false;
  };
  const Route* old =
      state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (old == nullptr)
    return fail("no route " + std::to_string(id) + " here (list_routes)");
  if (old->mirrorOf)
    return fail(MirroredRouteRefusal(*state.assembly, *old));
  Route r = *old;
  if (!r.segments.empty())
    return fail("route '" + r.name +
                "' is a tree (it has `segments`): its order is its "
                "segments' (set_route)");
  const auto index = [&](uint64_t n) {
    return std::find_if(r.nodes.begin(), r.nodes.end(),
                        [&](const RouteNode& m) { return m.id == n; }) -
           r.nodes.begin();
  };
  const std::ptrdiff_t from = index(node), to = index(onto);
  const std::ptrdiff_t count = static_cast<std::ptrdiff_t>(r.nodes.size());
  if (from == count || to == count)
    return fail("route '" + r.name + "' has no node " +
                std::to_string(from == count ? node : onto));
  if (from == to)
    return fail("node " + std::to_string(node) + " is already there");
  if (from < to)
    std::rotate(r.nodes.begin() + from, r.nodes.begin() + from + 1,
                r.nodes.begin() + to + 1);
  else
    std::rotate(r.nodes.begin() + to, r.nodes.begin() + from,
                r.nodes.begin() + from + 1);
  return SetRoute(state, id, std::move(r), error);
}

bool RemoveRoute(AppState& state, uint64_t id, std::string* error) {
  const Route* r = state.assembly ? state.assembly->FindRouteById(id) : nullptr;
  if (r == nullptr) {
    if (error)
      *error = "no route " + std::to_string(id) + " here (list_routes)";
    return false;
  }
  SnapshotAssembly(state);
  (void)state.assembly->RemoveOccurrence(r->occurrenceId);
  (void)state.assembly->RemoveRoute(id);
  SweepRouteOrphans(state, *state.assembly, ActiveSlotId(state));
  return true;
}

std::string RouteOwnerLabel(const AppState& state, const Document& part) {
  const Document::RouteOwner& o = part.RouteOwnerOf();
  if (!o.IsSet())
    return {};
  std::string label = "route " + std::to_string(o.route);
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].id != o.assembly)
      continue;
    const AssemblyDocument* a = static_cast<int>(i) == state.activePart
                                    ? state.assembly.get()
                                    : state.parts[i].assembly.get();
    if (a != nullptr)
      if (const Route* r = a->FindRouteById(o.route))
        label = "route '" + r->name + "' (id " + std::to_string(o.route) + ")";
    return label + " in assembly '" + state.parts[i].name + "'";
  }
  return label;
}

const Route* RouteOfPart(const AppState& state, const Document& part) {
  const Document::RouteOwner& o = part.RouteOwnerOf();
  if (!o.IsSet())
    return nullptr;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].id != o.assembly)
      continue;
    const AssemblyDocument* a = static_cast<int>(i) == state.activePart
                                    ? state.assembly.get()
                                    : state.parts[i].assembly.get();
    return a != nullptr ? a->FindRouteById(o.route) : nullptr;
  }
  return nullptr;
}

bool IsRoutePart(AppState& state, uint64_t partId) {
  const Document* d = PartDocById(state, partId);
  return d != nullptr && d->RouteOwnerOf().IsSet();
}

std::vector<BrokenRoute> RoutesBrokenBy(AppState& state, const Document& part) {
  std::vector<BrokenRoute> out;
  uint64_t partSlot = 0;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (SlotDoc(state, i) == &part)
      partSlot = state.parts[i].id;
  if (partSlot == 0)
    return out;
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  for (size_t i = 0; i < state.parts.size(); i++) {
    const AssemblyDocument* a = SlotAssembly(state, i);
    if (a == nullptr)
      continue;
    for (const Route& r : a->GetRoutes())
      for (const RouteNode& n : r.nodes) {
        if (n.kind != RouteNodeKind::Stop)
          continue;
        // The part the stop's frame is on.
        const Occurrence* o = a->FindById(n.at.occurrenceId);
        for (const uint64_t inner : n.at.innerPath) {
          const AssemblyDocument* sub =
              o != nullptr && o->refKind == OccurrenceRef::Assembly
                  ? assemblies(o->partId)
                  : nullptr;
          o = sub != nullptr ? sub->FindById(inner) : nullptr;
        }
        if (o == nullptr || o->refKind != OccurrenceRef::Part ||
            o->partId != partSlot)
          continue;
        const Feature* f = datumframe::FindById(part, n.at.anchor.frameId);
        std::string why;
        if (f == nullptr)
          why = "its frame " + std::to_string(n.at.anchor.frameId) +
                " is gone from '" + o->name + "'";
        else if (dynamic_cast<const FrameFeature*>(f) == nullptr)
          why = "feature " + std::to_string(f->GetId()) + " of '" + o->name +
                "' is not a Frame";
        else if (!f->GetError().empty())
          why = "its frame '" + f->GetName() +
                "' does not build: " + f->GetError();
        if (why.empty())
          continue;
        const std::string label =
            n.name.empty()
                ? "node " + std::to_string(n.id)
                : "'" + n.name + "' (node " + std::to_string(n.id) + ")";
        out.push_back(
            {state.parts[i].name, r.id, r.name, "stop " + label + ": " + why});
      }
  }
  return out;
}

} // namespace ui
