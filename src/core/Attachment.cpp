// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Attachment.h"

#include "cad/KernelThreads.h"
#include "common/Logger.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/Parallel.h"
#include "core/features/BearingFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/io/Serialization.h" // JointKindToString
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <mutex>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace attach {

namespace {

using assembly::FlatInstance;
using IdPath = std::vector<uint64_t>;

std::string Quote(const std::string& s) { return "'" + s + "'"; }

std::string Mm(double v) { return std::format("{:.2f} mm", v); }

IdPath KeyOf(const FlatInstance& f) {
  IdPath k{f.rootOccurrenceId};
  k.insert(k.end(), f.innerIds.begin(), f.innerIds.end());
  return k;
}

const char* MateKindName(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "fastened";
}

bool Kinematic(MateType t) {
  return t == MateType::Revolute || t == MateType::Slider ||
         t == MateType::Cylindrical || t == MateType::Ball;
}

Role RoleOf(const Document* part) {
  if (part == nullptr)
    return Role::Part;
  if (const FastenerFeature* f = SoleFastenerOf(part)) {
    const parts::Profile* p = parts::ProfileFor(f->standard);
    if (p == nullptr)
      return Role::Part;
    switch (p->kind) {
    case parts::Kind::Screw:
      return Role::Screw;
    case parts::Kind::Nut:
      return Role::Nut;
    case parts::Kind::Washer:
      return Role::Washer;
    }
  }
  if (SoleBearingOf(part) != nullptr ||
      SoleSphericalBearingOf(part) != nullptr ||
      SoleRodEndOf(part) != nullptr || SoleInnerRingOf(part) != nullptr)
    return Role::Seat;
  return Role::Part;
}

bool Hardware(Role r) {
  return r == Role::Screw || r == Role::Nut || r == Role::Washer;
}

// Every joint and mate of the tree, with the id path of the placement it is
// read through, and which configuration that placement asked for.
struct DocVisit {
  const AssemblyDocument* doc = nullptr;
  IdPath prefix;
  uint64_t configuration = 0; // 0 at the top: the document's active one
  bool top = false;
};

void Walk(const AssemblyDocument& doc, const IdPath& prefix,
          uint64_t configuration, bool top, bool parentFixed,
          const assembly::AssemblyResolver& asmById, int depth,
          std::vector<DocVisit>& docs, std::map<IdPath, bool>& fixedAll) {
  docs.push_back({&doc, prefix, configuration, top});
  for (const Occurrence& o : doc.GetOccurrences()) {
    IdPath p = prefix;
    p.push_back(o.id);
    const bool fixed = parentFixed && o.fixed;
    fixedAll[p] = fixed;
    if (o.refKind != OccurrenceRef::Assembly || depth >= 8 || !asmById)
      continue;
    if (const AssemblyDocument* sub = asmById(o.partId))
      Walk(*sub, p, o.configurationId, false, fixed, asmById, depth + 1, docs,
           fixedAll);
  }
}

bool MateSuppressedHere(const DocVisit& v, uint64_t mateId) {
  return v.top ? v.doc->MateSuppressed(mateId)
               : v.doc->MateSuppressedIn(v.configuration, mateId);
}

IdPath SidePath(const IdPath& prefix, const Connector& c) {
  IdPath p = prefix;
  p.push_back(c.occurrenceId);
  p.insert(p.end(), c.innerPath.begin(), c.innerPath.end());
  return p;
}

struct UnionFind {
  std::vector<size_t> parent;
  explicit UnionFind(size_t n) : parent(n) {
    std::iota(parent.begin(), parent.end(), size_t{0});
  }
  size_t Find(size_t x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  }
  void Join(size_t a, size_t b) { parent[Find(a)] = Find(b); }
};

// Does `path` name this leaf or a placement above it? Compared level by
// level, never as a string prefix: a name may hold a "/" itself (an inch
// thread, "7/16-20"), so "Eye bolt 7" is not above "Eye bolt 7/16-20".
bool NamesLeafOrAbove(const FlatInstance& leaf, const std::string& path) {
  std::string chain;
  const auto step = [&](const std::string& name) {
    chain += (chain.empty() ? "" : "/") + name;
    return chain == path;
  };
  for (const FlatInstance::Level& l : leaf.levels)
    if (step(l.name))
      return true;
  return step(leaf.name);
}

std::vector<size_t> Resolve(const std::vector<LeafRef>& refs,
                            const std::vector<FlatInstance>& leaves,
                            const AssemblyDocument& top, const char* what) {
  std::vector<size_t> out;
  for (const LeafRef& r : refs) {
    if ((r.occurrence != 0) == !r.path.empty())
      throw std::runtime_error(std::string(what) +
                               ": each entry is an occurrence id or a path "
                               "of names (\"Frame/Tab\"), one of them");
    size_t found = 0;
    for (size_t i = 0; i < leaves.size(); i++) {
      bool hit = false;
      if (r.occurrence != 0) {
        hit = leaves[i].rootOccurrenceId == r.occurrence &&
              leaves[i].innerIds.size() >= r.innerPath.size() &&
              std::equal(r.innerPath.begin(), r.innerPath.end(),
                         leaves[i].innerIds.begin());
      } else {
        hit = NamesLeafOrAbove(leaves[i], r.path);
      }
      if (hit) {
        out.push_back(i);
        found++;
      }
    }
    if (found == 0) {
      std::string names;
      size_t n = 0;
      for (const Occurrence& o : top.GetOccurrences()) {
        if (n++ == 12) {
          names += ", ...";
          break;
        }
        names += (names.empty() ? "" : ", ") + std::to_string(o.id) + " " +
                 Quote(o.name);
      }
      throw std::runtime_error(
          std::string(what) + ": " +
          (r.occurrence != 0 ? "occurrence " + std::to_string(r.occurrence)
                             : Quote(r.path)) +
          " names no part here. Top-level occurrences: " +
          (names.empty() ? std::string("none") : names) +
          " (a path reaches inside one: \"Unit/Part\")");
    }
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

// "'a', 'b', 'c' and 4 more"
std::string NameList(const std::vector<std::string>& names, size_t most = 4) {
  std::string out;
  for (size_t i = 0; i < names.size() && i < most; i++)
    out += (i ? ", " : "") + Quote(names[i]);
  if (names.size() > most)
    out += " and " + std::to_string(names.size() - most) + " more";
  return out;
}

// A rigid world matrix as an OCC location.
TopLoc_Location LocOf(const glm::dmat4& m) {
  const glm::dquat q = glm::normalize(glm::quat_cast(glm::dmat3(m)));
  gp_Trsf t;
  t.SetRotation(gp_Quaternion(q.x, q.y, q.z, q.w));
  t.SetTranslationPart(gp_Vec(m[3][0], m[3][1], m[3][2]));
  return TopLoc_Location(t);
}

double BoxGap(const glm::dvec3& amin, const glm::dvec3& amax,
              const glm::dvec3& bmin, const glm::dvec3& bmax) {
  double s = 0.0;
  for (int k = 0; k < 3; k++) {
    const double g = std::max({amin[k] - bmax[k], bmin[k] - amax[k], 0.0});
    s += g * g;
  }
  return std::sqrt(s);
}

// A local box placed in the world: the box of its eight corners.
void WorldBox(const glm::dvec3& lo, const glm::dvec3& hi, const glm::dmat4& m,
              glm::dvec3& wlo, glm::dvec3& whi) {
  wlo = glm::dvec3(std::numeric_limits<double>::infinity());
  whi = -wlo;
  for (int c = 0; c < 8; c++) {
    const glm::dvec3 p((c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y,
                       (c & 4) ? hi.z : lo.z);
    const glm::dvec3 w(m * glm::dvec4(p, 1.0));
    wlo = glm::min(wlo, w);
    whi = glm::max(whi, w);
  }
}

// The exact distance between two placed shapes (faces, mostly); nullopt
// when the extrema fail.
std::optional<double> ExactDistance(const TopoDS_Shape& a,
                                    const TopoDS_Shape& b) {
  try {
    BRepExtrema_DistShapeShape d(a, b, Extrema_ExtFlag_MIN);
    if (d.IsDone() && d.NbSolution() > 0)
      return d.Value();
  } catch (const Standard_Failure&) {
  }
  return std::nullopt;
}

// Exact bytes of what an answer read: the cache's keys.
struct KeyBytes {
  std::string s;
  void Add(const void* p, size_t n) {
    s.append(static_cast<const char*>(p), n);
  }
  void Add(uint64_t v) { Add(&v, sizeof v); }
  void Add(double v) { Add(&v, sizeof v); }
  void Add(const glm::dmat4& m) { Add(&m[0][0], sizeof(double) * 16); }
};

} // namespace

// ---- what a check keeps ----------------------------------------------------

// One body's matter, as the check reads it: a deep copy (or the document's
// shape, for a check run where it is asked), its collision mesh, its faces
// in the element maps' order, its boxes. Immutable once made, so any number
// of workers may read it.
struct BodyRec {
  uint64_t id = 0;
  CADShape source; // the document's: its TShape is the key, kept alive
  Body body;       // `shape` the copy, or the source
  bool copied = false;
  // What the check reads of the shape, made once (Derive) by the first
  // thread to ask: a worker, for a copy only it and its peers hold; the
  // main thread, for the document's own shape. Read-only after.
  mutable std::once_flag derived;
  mutable std::shared_ptr<const collide::Mesh> mesh;
  mutable glm::dvec3 lo{0.0}, hi{0.0}; // the shape's own conservative box
  mutable bool boxed = false;
  mutable std::vector<TopoDS_Face> faces;
  mutable Bnd_OBB obb;
  void Derive() const;
};

thread_local size_t t_derived = 0;

void BodyRec::Derive() const {
  std::call_once(derived, [this] {
    t_derived++;
    const CADShape& s = body.shape;
    if (!s.IsValid())
      return;
    // A copy carries the document's triangulation (CopyOf), so this meshes
    // nothing that was meshed; faces in the same order as the source's, so
    // the mesh's face indices name them.
    mesh = collide::Mesh::Build(s);
    // The box is memoized ON the shape: filled here, once, it is only read
    // by the workers after.
    s.GetBoundingBox(lo, hi);
    boxed = true;
    for (TopExp_Explorer e(s.GetShape(), TopAbs_FACE); e.More(); e.Next())
      faces.push_back(TopoDS::Face(e.Current()));
    try {
      BRepBndLib::AddOBB(s.GetShape(), obb,
                         /*theIsTriangulationUsed=*/false);
    } catch (const Standard_Failure&) {
      obb = Bnd_OBB();
    }
  });
}

struct PairAnswer {
  bool within = false;
  double distance = std::numeric_limits<double>::infinity();
};

class Cache {
public:
  std::mutex mutex;
  // By the source's TShape; SameGeometryAs tells placements apart.
  std::unordered_map<const void*, std::vector<std::shared_ptr<const BodyRec>>>
      bodies;
  std::unordered_map<uint64_t, uint64_t> lastUsed; // rec id -> generation
  uint64_t nextId = 1, generation = 0;
  size_t bodyCount = 0;
  std::unordered_map<std::string, PairAnswer> pairs;
  std::unordered_map<std::string, std::vector<parts::StackSegment>> screws;
  std::unordered_map<std::string, std::optional<double>> faceGaps;
  std::unordered_map<std::string, double> meshGaps; // a floating part's report
};

std::shared_ptr<Cache> NewCache() { return std::make_shared<Cache>(); }

void Clear(Cache& cache) {
  std::lock_guard lock(cache.mutex);
  cache.bodies.clear();
  cache.lastUsed.clear();
  cache.bodyCount = 0;
  cache.pairs.clear();
  cache.screws.clear();
  cache.faceGaps.clear();
  cache.meshGaps.clear();
}

namespace {

// A body no check has asked for in this many checks is dropped: a part
// regenerated has new shapes, and its old copies would only take memory.
// And never more than this many, the least recently asked first.
constexpr uint64_t kCacheChecks = 8;
constexpr size_t kCacheBodies = 20000;
// Answers name their bodies by id, never reused, so an answer about a
// dropped body is only memory: the maps are emptied past this.
constexpr size_t kCacheAnswers = 500000;

// A deep copy at the source's place, with its triangulation: a worker may
// read it while the frame meshes the source, and meshes nothing again.
CADShape CopyOf(const CADShape& source) {
  try {
    BRepBuilderAPI_Copy copier(source.GetShape().Located(TopLoc_Location()),
                               /*copyGeom=*/true, /*copyMesh=*/true);
    if (copier.IsDone())
      return CADShape(copier.Shape()).LocatedLike(source);
  } catch (const Standard_Failure&) {
  }
  return source.DetachedUnlocated().LocatedLike(source);
}

// Made on the main thread: the copy, nothing derived yet (Derive).
std::shared_ptr<const BodyRec> MakeRec(const Body& b, bool copies,
                                       uint64_t id) {
  auto rec = std::make_shared<BodyRec>();
  rec->id = id;
  rec->source = b.shape;
  rec->body = b;
  rec->copied = copies;
  if (copies && b.shape.IsValid())
    rec->body.shape = CopyOf(b.shape);
  return rec;
}

// The rec for a body: the cache's, or made (and kept) now.
std::shared_ptr<const BodyRec> RecFor(Cache& cache, const Body& b,
                                      bool copies) {
  std::lock_guard lock(cache.mutex);
  std::vector<std::shared_ptr<const BodyRec>>& bucket =
      cache.bodies[b.shape.GeometryId()];
  for (std::shared_ptr<const BodyRec>& rec : bucket) {
    if (!rec->source.SameGeometryAs(b.shape))
      continue;
    // A body's marks (threads, holes) are read with its shape; a body
    // made again with the same shape and new marks is a new body.
    if (copies && !rec->copied) {
      // Asked off the frame now: a copy, under the same id, so the answers
      // read on the document's shape stay good.
      rec = MakeRec(b, true, rec->id);
    }
    cache.lastUsed[rec->id] = cache.generation;
    return rec;
  }
  auto rec = MakeRec(b, copies, cache.nextId++);
  bucket.push_back(rec);
  cache.bodyCount++;
  cache.lastUsed[rec->id] = cache.generation;
  return rec;
}

// The bodies no recent check asked for out, then the least recently used
// past the cap; the answers emptied when there are too many.
void Evict(Cache& cache) {
  std::lock_guard lock(cache.mutex);
  uint64_t cut =
      cache.generation > kCacheChecks ? cache.generation - kCacheChecks : 0;
  if (cache.bodyCount > kCacheBodies) {
    std::vector<uint64_t> gens;
    for (const auto& [id, g] : cache.lastUsed)
      gens.push_back(g);
    std::sort(gens.begin(), gens.end());
    cut = std::max(cut, gens[gens.size() - kCacheBodies / 2]);
  }
  for (auto it = cache.bodies.begin(); it != cache.bodies.end();) {
    auto& bucket = it->second;
    std::erase_if(bucket, [&](const std::shared_ptr<const BodyRec>& r) {
      if (cache.lastUsed[r->id] >= cut)
        return false;
      cache.lastUsed.erase(r->id);
      cache.bodyCount--;
      return true;
    });
    it = bucket.empty() ? cache.bodies.erase(it) : std::next(it);
  }
  if (cache.pairs.size() + cache.screws.size() + cache.faceGaps.size() +
          cache.meshGaps.size() >
      kCacheAnswers) {
    cache.pairs.clear();
    cache.screws.clear();
    cache.faceGaps.clear();
    cache.meshGaps.clear();
  }
}

// Whether the segment p0..p1 (world) comes within `r` of the body's oriented
// box: a space frame's tubes are one leaf whose axis-aligned box is the
// whole car, and a ray traversal of every tube for every screw was most of
// a car's check. The box is the body's own, in its part's frame.
bool SegmentNear(const BodyRec& rec, const glm::dmat4& world,
                 const glm::dvec3& p0, const glm::dvec3& p1, double r) {
  const Bnd_OBB& box = rec.obb;
  if (box.IsVoid())
    return true; // nothing to judge by: keep it
  const glm::dmat4 toLocal = glm::inverse(world);
  const glm::dvec3 a(toLocal * glm::dvec4(p0, 1.0));
  const glm::dvec3 b(toLocal * glm::dvec4(p1, 1.0));
  const gp_XYZ c = box.Center();
  const gp_XYZ axes[3] = {box.XDirection(), box.YDirection(), box.ZDirection()};
  const double half[3] = {box.XHSize(), box.YHSize(), box.ZHSize()};
  double t0 = 0.0, t1 = 1.0;
  for (int k = 0; k < 3; k++) {
    const glm::dvec3 ax(axes[k].X(), axes[k].Y(), axes[k].Z());
    const double s0 = glm::dot(a - glm::dvec3(c.X(), c.Y(), c.Z()), ax);
    const double ds = glm::dot(b - a, ax);
    const double h = half[k] + r;
    if (std::abs(ds) < 1e-12) {
      if (std::abs(s0) > h)
        return false;
      continue;
    }
    double e0 = (-h - s0) / ds, e1 = (h - s0) / ds;
    if (e0 > e1)
      std::swap(e0, e1);
    t0 = std::max(t0, e0);
    t1 = std::min(t1, e1);
    if (t0 > t1)
      return false;
  }
  return true;
}

// Counters a worker bumps.
struct AtomicWork {
  std::atomic<size_t> explored{0}, joints{0}, screws{0}, seatPairs{0}, mates{0},
      exactPairs{0}, reused{0};
  // Worker time by kind of task (joint, screw, seat, mate), microseconds:
  // the log line's "where it went".
  std::atomic<int64_t> us[4] = {0, 0, 0, 0};
  Work Snapshot() const {
    return {explored.load(), joints.load(),     screws.load(), seatPairs.load(),
            mates.load(),    exactPairs.load(), reused.load()};
  }
};

// Two placed bodies: within `limit` of each other, and how far apart. The
// meshes first -- a pair whose triangles are further apart than `limit` and
// both deflections is apart -- then exact, but face against face: the face
// pair the meshes found nearest, then every face pair whose triangles come
// within `limit` and both deflections, nearest first, until one is within.
// Extrema between whole bodies (a bearing against an upright) cost seconds a
// pair on a car; between the two faces that meet, milliseconds.
PairAnswer BodiesWithin(const BodyRec& a, const glm::dmat4& wa,
                        const BodyRec& b, const glm::dmat4& wb, double limit,
                        bool distance, AtomicWork& work) {
  PairAnswer out;
  if (!a.body.shape.IsValid() || !b.body.shape.IsValid())
    return out;
  const TopLoc_Location la = LocOf(wa), lb = LocOf(wb);
  const auto whole = [&] {
    work.exactPairs++;
    if (const auto d = ExactDistance(a.body.shape.GetShape().Moved(la),
                                     b.body.shape.GetShape().Moved(lb))) {
      out.distance = *d;
      out.within = *d <= limit;
    }
    return out;
  };
  if (!a.mesh || !b.mesh || a.mesh->Empty() || b.mesh->Empty())
    return whole();
  const double tol = a.mesh->Deflection() + b.mesh->Deflection();
  // Asked how far apart (a mate's refusal says it), the nearest pair; asked
  // only whether within, the first pair that could be -- and none means
  // they are not.
  collide::Mesh::FacePair seed;
  if (distance) {
    seed = a.mesh->Closest(wa, *b.mesh, wb);
  } else if (const auto any = a.mesh->AnyWithin(wa, *b.mesh, wb, limit + tol)) {
    seed = *any;
  } else {
    seed.distance = std::numeric_limits<double>::infinity();
  }
  if (seed.distance - tol > limit) {
    // To the tessellations: a report's number (infinite when only "not
    // within" was asked).
    out.distance = seed.distance;
    return out;
  }
  bool failed = false;
  const auto exact = [&](uint32_t fa, uint32_t fb) -> std::optional<double> {
    if (fa >= a.faces.size() || fb >= b.faces.size()) {
      failed = true;
      return std::nullopt;
    }
    work.exactPairs++;
    const auto d = ExactDistance(a.faces[fa].Moved(la), b.faces[fb].Moved(lb));
    if (!d)
      failed = true;
    return d;
  };
  if (const auto d = exact(seed.a, seed.b)) {
    out.distance = *d;
    if (*d <= limit) {
      out.within = true;
      return out;
    }
  }
  for (const collide::Mesh::FacePair& p :
       a.mesh->PairsWithin(wa, *b.mesh, wb, limit + tol)) {
    if (p.a == seed.a && p.b == seed.b)
      continue;
    // The triangles are within both deflections of their faces: a pair
    // whose triangles are that much further than the best cannot beat it.
    if (p.distance - tol >= out.distance)
      break;
    if (const auto d = exact(p.a, p.b)) {
      out.distance = std::min(out.distance, *d);
      if (*d <= limit) {
        out.within = true;
        return out;
      }
    }
  }
  if (failed)
    return whole(); // a face the extrema could not take: the bodies whole
  if (!std::isfinite(out.distance))
    out.distance = seed.distance;
  return out;
}

PairAnswer PairWithCache(Cache& cache, const BodyRec& a, const glm::dmat4& wa,
                         const BodyRec& b, const glm::dmat4& wb, double limit,
                         bool distance, AtomicWork& work, bool& fresh) {
  KeyBytes key;
  key.Add(a.id);
  key.Add(wa);
  key.Add(b.id);
  key.Add(wb);
  key.Add(limit);
  key.Add(static_cast<uint64_t>(distance));
  {
    std::lock_guard lock(cache.mutex);
    if (const auto it = cache.pairs.find(key.s); it != cache.pairs.end()) {
      work.reused++;
      return it->second;
    }
  }
  fresh = true;
  const PairAnswer p = BodiesWithin(a, wa, b, wb, limit, distance, work);
  std::lock_guard lock(cache.mutex);
  cache.pairs[key.s] = p;
  return p;
}

} // namespace

// ---- the input -------------------------------------------------------------

struct LeafLevel {
  uint64_t occurrenceId = 0;
  uint64_t assemblyId = 0;
  std::string name;
};

struct LeafIn {
  std::string path;
  uint64_t root = 0;
  IdPath key;
  std::vector<LeafLevel> levels;
  Role role = Role::Part;
  glm::dmat4 world{1.0};
  bool node = false; // visible, with a part: in the graph
  bool fixed = false;
  std::vector<std::shared_ptr<const BodyRec>> bodies;   // matter, no ghosts
  std::vector<std::pair<glm::dvec3, glm::dvec3>> boxes; // per body, world
  glm::dvec3 min{0.0}, max{0.0};
  bool boxed = false;
  // A screw's shank.
  bool readable = false;
  double nominal = 0.0, length = 0.0, probe = 0.0;
  glm::dvec3 origin{0.0}, axis{0.0, 0.0, 1.0};
};

struct FaceIn {
  std::shared_ptr<const BodyRec> rec;
  int face = -1;
};

struct JointIn {
  std::string kind, name;
  uint64_t id = 0;
  std::optional<size_t> la, lb;
  std::string why; // set: refused before measuring
  FaceIn a, b;
};

struct MateIn {
  std::string name;
  const char* type = "";
  uint64_t id = 0;
  bool kinematic = false;
  std::optional<size_t> la, lb;
};

// A route (docs/assemblies/routing.md): its part is held by the parts its
// stops are frames of, and holds them to each other -- a hose is what holds
// a tee between two runs. Its via points hold nothing.
struct RouteIn {
  std::string name;
  std::optional<size_t> part; // the route part's leaf
  std::vector<std::optional<size_t>> stops;
};

struct Input {
  std::shared_ptr<Cache> cache;
  std::vector<LeafIn> leaves;
  std::vector<size_t> nodes; // the visible leaves
  std::vector<JointIn> joints;
  std::vector<MateIn> mates;
  std::vector<RouteIn> routes;
  // A spring's (docs/assemblies/README.md#springs): its part is placed by its
  // two ends, so it is held by the parts they are on, as a route's is.
  std::vector<RouteIn> springs;
  std::vector<size_t> ground; // named; empty: the fixed ones
  bool groundNamed = false;
  std::vector<size_t> must;
  bool limited = false;
  size_t hidden = 0;
};

namespace {

// A joint's face on a placed leaf: the body the feature made and the face
// the name is now (followed through later modifications), or why not.
struct DocFace {
  const Body* body = nullptr;
  int face = -1;
  std::string why;
};
DocFace ResolveDocFace(const Document& part, const ElementRef& ref,
                       const std::string& path) {
  DocFace out;
  uint64_t splitBy = 0;
  for (const Body& b : part.GetBodies()) {
    if (b.createdBy != ref.featureId)
      continue;
    if (const auto idx =
            assembly::FollowedFace(b.elementMap, ref.name, &splitBy)) {
      out.body = &b;
      out.face = *idx;
      return out;
    }
  }
  out.why = "face " + Quote(ref.name) + " is no longer on " + Quote(path);
  // The name held by a body another feature created: the reference named
  // the face's maker (list_elements' made_by), not its body's creator.
  for (const Body& b : part.GetBodies())
    if (b.createdBy != ref.featureId &&
        assembly::FollowedFace(b.elementMap, ref.name)) {
      out.why = "face " + Quote(ref.name) + " is on the body feature " +
                std::to_string(b.createdBy) + " created, not feature " +
                std::to_string(ref.featureId) +
                "'s: reference it as "
                "{feature_id: " +
                std::to_string(b.createdBy) + "} (its body's created_by)";
      return out;
    }
  if (splitBy != 0)
    out.why += ": feature " + std::to_string(splitBy) +
               " split it into pieces, so it names no one face (re-pick the "
               "face, or remove the joint)";
  return out;
}

TopoDS_Shape FaceShape(const Body& body, int index) {
  int k = 0;
  for (TopExp_Explorer e(body.shape.GetShape(), TopAbs_FACE); e.More();
       e.Next(), k++)
    if (k == index)
      return e.Current();
  return {};
}

} // namespace

std::shared_ptr<const Input> Prepare(const AssemblyDocument& top,
                                     const std::vector<FlatInstance>& leaves,
                                     const assembly::AssemblyResolver& asmById,
                                     const std::vector<LeafRef>& groundRefs,
                                     const std::vector<LeafRef>& only,
                                     std::shared_ptr<Cache> cache,
                                     bool copies) {
  const auto started = std::chrono::steady_clock::now();
  auto in = std::make_shared<Input>();
  in->cache = cache ? std::move(cache) : NewCache();
  Cache& c = *in->cache;
  uint64_t idsBefore = 0;
  {
    std::lock_guard lock(c.mutex);
    c.generation++;
    idsBefore = c.nextId;
  }
  const size_t n = leaves.size();
  in->leaves.resize(n);
  std::map<IdPath, size_t> leafByPath;
  for (size_t i = 0; i < n; i++) {
    LeafIn& l = in->leaves[i];
    const FlatInstance& f = leaves[i];
    l.path = f.path;
    l.root = f.rootOccurrenceId;
    l.key = KeyOf(f);
    l.role = RoleOf(f.part);
    l.world = f.world;
    const bool isReference = f.part != nullptr && f.part->IsReference();
    l.node = f.visible && f.part != nullptr && !isReference;
    leafByPath[l.key] = i;
    if (!f.visible || f.part == nullptr) {
      in->hidden++;
      continue;
    }
    if (isReference)
      continue;
    in->nodes.push_back(i);
    for (const Body& b : f.part->GetBodies())
      if (!b.reference && b.shape.IsValid())
        l.bodies.push_back(RecFor(c, b, copies));
    if (l.role == Role::Screw) {
      const FastenerFeature* screw = SoleFastenerOf(f.part);
      const std::optional<double> nominal = parts::NominalDiameter(screw->size);
      l.length = screw->length.value;
      l.readable = nominal.has_value() && l.length > 0.0;
      if (l.readable) {
        l.nominal = *nominal;
        const std::optional<double> bore =
            parts::WidestClearance(screw->size, nullptr);
        l.probe = bore ? *bore * 0.5 : *nominal * 0.5;
      }
      l.origin = glm::dvec3(f.world * glm::dvec4(0, 0, 0, 1));
      l.axis = glm::normalize(glm::dvec3(f.world * glm::dvec4(0, 0, 1, 0)));
    }
  }
  Evict(c);
  const auto leafAt = [&](const IdPath& p) -> std::optional<size_t> {
    const auto it = leafByPath.find(p);
    if (it == leafByPath.end() || !in->leaves[it->second].node)
      return std::nullopt;
    return it->second;
  };

  std::vector<DocVisit> docs;
  std::map<IdPath, bool> fixedAll;
  Walk(top, {}, 0, true, true, asmById, 0, docs, fixedAll);
  for (size_t i = 0; i < n; i++)
    if (const auto it = fixedAll.find(in->leaves[i].key); it != fixedAll.end())
      in->leaves[i].fixed = it->second;

  // Joint mates: their sides and faces resolved here, where the element
  // maps are.
  for (const DocVisit& v : docs)
    for (const Mate& j : v.doc->GetMates()) {
      if (!j.joint || MateSuppressedHere(v, j.id))
        continue;
      JointIn ji;
      ji.kind = DocumentIO::JointKindToString(j.joint->kind);
      ji.name = j.name.empty() ? ji.kind : j.name;
      ji.id = j.id;
      ji.la = leafAt(SidePath(v.prefix, j.a));
      ji.lb = leafAt(SidePath(v.prefix, j.b));
      if (!ji.la || !ji.lb) {
        ji.why = std::string("side ") + (!ji.la ? "a" : "b") +
                 " names no visible part (its occurrence is gone or hidden)";
      } else {
        for (const auto& [side, ref, at] :
             {std::tuple{&ji.a, &j.a.anchor.face, *ji.la},
              std::tuple{&ji.b, &j.b.anchor.face, *ji.lb}}) {
          if (!ji.why.empty())
            break;
          const DocFace df =
              ResolveDocFace(*leaves[at].part, *ref, leaves[at].path);
          if (df.body == nullptr) {
            ji.why = df.why;
            continue;
          }
          side->rec = RecFor(c, *df.body, copies);
          side->face = df.face;
        }
      }
      in->joints.push_back(std::move(ji));
    }

  // Mates: listed against the parts they name, and judged through a seat.
  for (const DocVisit& v : docs)
    for (const Mate& m : v.doc->GetMates()) {
      // A joint mate is credited as a joint, above.
      if (m.joint || MateSuppressedHere(v, m.id))
        continue;
      MateIn mi;
      mi.name = m.name.empty() ? "mate" : m.name;
      mi.type = MateKindName(m.type);
      mi.id = m.id;
      mi.kinematic = Kinematic(m.type);
      mi.la = leafAt(SidePath(v.prefix, m.a));
      mi.lb = leafAt(SidePath(v.prefix, m.b));
      in->mates.push_back(std::move(mi));
    }

  // Routes: a built one joins its part to each stop's part.
  for (const DocVisit& v : docs)
    for (const Route& r : v.doc->GetRoutes()) {
      if (!r.error.empty() || r.occurrenceId == 0)
        continue;
      RouteIn ri;
      ri.name = r.name.empty() ? "route" : r.name;
      IdPath pp = v.prefix;
      pp.push_back(r.occurrenceId);
      ri.part = leafAt(pp);
      for (const RouteNode& n : r.nodes)
        if (n.kind == RouteNodeKind::Stop)
          ri.stops.push_back(leafAt(SidePath(v.prefix, n.at)));
      in->routes.push_back(std::move(ri));
    }

  // Springs: a standing one joins its part to the parts of its two ends.
  for (const DocVisit& v : docs)
    for (const Spring& sp : v.doc->GetSprings()) {
      if (!sp.error.empty() || sp.occurrenceId == 0 ||
          sp.kind == SpringKind::Torsion)
        continue;
      RouteIn si;
      si.name = sp.name.empty() ? "spring" : sp.name;
      IdPath pp = v.prefix;
      pp.push_back(sp.occurrenceId);
      si.part = leafAt(pp);
      for (const SpringEnd* e : {&sp.a, &sp.b})
        si.stops.push_back(leafAt(SidePath(v.prefix, e->at)));
      in->springs.push_back(std::move(si));
    }

  if (!groundRefs.empty()) {
    in->groundNamed = true;
    for (size_t g : Resolve(groundRefs, leaves, top, "ground"))
      if (in->leaves[g].node)
        in->ground.push_back(g);
  }
  in->limited = !only.empty();
  in->must =
      only.empty() ? in->nodes : Resolve(only, leaves, top, "occurrences");
  std::erase_if(in->must, [&](size_t i) { return !in->leaves[i].node; });
  {
    std::lock_guard lock(c.mutex);
    LOG_INFO("check_attachment prepared {} leaves in {:.2f} s: {} bodies "
             "kept, {} new{}",
             n,
             std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           started)
                 .count(),
             c.bodyCount, c.nextId - idsBefore, copies ? " (copied)" : "");
  }
  return in;
}

namespace {

// One piece of the graph's work: a joint's gap, a screw's shank, a seat
// against one leaf, a mate through a seat. Ordered as the report lists what
// they find: joints, screws, seats, mates.
struct Task {
  enum Kind { Joint, Screw, Seat, Mate } kind;
  size_t a = 0, b = 0; // a joint's or a mate's index; a screw; a seat, other
  auto operator<=>(const Task&) const = default;
};

struct TaskResult {
  // Joint, Mate: the gap or why; Seat, Mate: within.
  std::optional<double> gap;
  std::string why;
  bool within = false;
  // Screw: the leaves on its axis, by leaf index.
  std::vector<parts::StackSegment> stack;
};

class Graph {
public:
  Graph(const Input& in, const std::atomic<bool>* cancel,
        std::atomic<double>* fraction, size_t threads)
      : m_in(in), m_cache(*in.cache), m_uf(in.leaves.size()), m_cancel(cancel),
        m_fraction(fraction), m_threads(threads),
        m_expanded(in.leaves.size(), 0), m_adj(in.leaves.size()) {
    for (size_t i : in.nodes)
      (in.leaves[i].role == Role::Screw ? m_screws : m_others).push_back(i);
    for (size_t i : in.nodes)
      if (in.leaves[i].role == Role::Seat)
        m_seats.push_back(i);
    // A screw's shank as a box, for "which screws can hold this leaf".
    for (size_t s : m_screws) {
      const LeafIn& l = in.leaves[s];
      const glm::dvec3 end = l.origin + l.axis * l.length;
      const glm::dvec3 pad(l.probe + 1.0);
      m_shank[s] = {glm::min(l.origin, end) - pad,
                    glm::max(l.origin, end) + pad};
    }
    for (size_t k = 0; k < in.joints.size(); k++)
      for (const auto& side : {in.joints[k].la, in.joints[k].lb})
        if (side)
          m_jointsOf[*side].push_back(k);
    for (size_t k = 0; k < in.mates.size(); k++)
      if (MateCounts(k))
        for (const auto& side : {in.mates[k].la, in.mates[k].lb})
          m_matesOf[*side].push_back(k);
    // A built route holds at once: nothing to measure.
    for (const RouteIn& r : in.routes)
      if (r.part)
        for (const auto& st : r.stops)
          if (st && *st != *r.part)
            Credit(*r.part, *st, kHoldRoute, r.name);
    for (const RouteIn& r : in.springs)
      if (r.part)
        for (const auto& st : r.stops)
          if (st && *st != *r.part)
            Credit(*r.part, *st, kHoldSpring, r.name);
  }

  Report rep;
  UnionFind& Uf() { return m_uf; }

  // Every piece of work there is, run.
  void All() {
    std::vector<Task> joints, rest;
    for (size_t k = 0; k < m_in.joints.size(); k++)
      joints.push_back({Task::Joint, k, 0});
    for (size_t s : m_screws)
      rest.push_back({Task::Screw, s, 0});
    for (size_t s : m_seats)
      for (size_t j : m_in.nodes)
        if (j != s && SeatNear(s, j))
          rest.push_back(SeatTask(s, j));
    for (size_t k = 0; k < m_in.mates.size(); k++)
      if (MateCounts(k))
        rest.push_back({Task::Mate, k, 0});
    m_total = joints.size() + rest.size();
    RunTasks(std::move(joints));
    RunTasks(std::move(rest));
    for (size_t i : m_in.nodes)
      m_expanded[i] = 1;
    m_work.explored = m_in.nodes.size();
  }

  // The graph built out from `starts` until each start's piece `reached`,
  // or is whole: what `occurrences` limits a check to. Cheap holds first
  // each round (joints), so a tab welded to the frame is grounded before
  // its screws and seats are looked for.
  template <typename Reached>
  void Expand(std::vector<size_t> frontier, Reached reached) {
    while (!frontier.empty()) {
      std::sort(frontier.begin(), frontier.end());
      frontier.erase(std::unique(frontier.begin(), frontier.end()),
                     frontier.end());
      std::erase_if(frontier, [&](size_t v) { return m_expanded[v] != 0; });
      std::vector<Task> cheap;
      for (size_t v : frontier)
        if (const auto it = m_jointsOf.find(v); it != m_jointsOf.end())
          for (size_t k : it->second)
            cheap.push_back({Task::Joint, k, 0});
      const size_t edgesBefore = rep.edges.size();
      RunTasks(std::move(cheap));
      std::vector<Task> costly;
      for (size_t v : frontier) {
        m_expanded[v] = 1;
        m_work.explored++;
        if (!reached(v))
          Incident(v, costly);
      }
      RunTasks(std::move(costly));
      // Onward: what the new edges and the nodes just expanded reach.
      std::vector<size_t> next;
      for (size_t e = edgesBefore; e < rep.edges.size(); e++) {
        const Edge& ed = rep.edges[e];
        if (m_expanded[ed.a] && !m_expanded[ed.b])
          next.push_back(ed.b);
        if (m_expanded[ed.b] && !m_expanded[ed.a])
          next.push_back(ed.a);
      }
      for (size_t v : frontier)
        for (size_t w : m_adj[v])
          if (!m_expanded[w])
            next.push_back(w);
      std::erase_if(next, [&](size_t w) { return reached(w); });
      frontier = std::move(next);
    }
  }

  Work WorkDone() const { return m_work.Snapshot(); }
  double Seconds(Task::Kind k) const { return m_work.us[k].load() * 1e-6; }

private:
  bool MateCounts(size_t k) const {
    const MateIn& m = m_in.mates[k];
    if (!m.la || !m.lb || *m.la == *m.lb || !m.kinematic)
      return false;
    return m_in.leaves[*m.la].role == Role::Seat ||
           m_in.leaves[*m.lb].role == Role::Seat;
  }

  bool SeatNear(size_t s, size_t j) const {
    const LeafIn& a = m_in.leaves[s];
    const LeafIn& b = m_in.leaves[j];
    return a.boxed && b.boxed &&
           BoxGap(a.min, a.max, b.min, b.max) <= kSeatTouchMm;
  }

  // A seat against another leaf, once a pair: two seats are one task.
  Task SeatTask(size_t s, size_t j) const {
    if (m_in.leaves[j].role == Role::Seat)
      return {Task::Seat, std::min(s, j), std::max(s, j)};
    return {Task::Seat, s, j};
  }

  // The costly holds a leaf may have: its screws, its seats, its mates.
  void Incident(size_t v, std::vector<Task>& out) const {
    const LeafIn& l = m_in.leaves[v];
    if (l.role == Role::Screw)
      out.push_back({Task::Screw, v, 0});
    if (l.boxed)
      for (size_t s : m_screws) {
        if (s == v)
          continue;
        const auto& [lo, hi] = m_shank.at(s);
        if (BoxGap(lo, hi, l.min, l.max) > 0.0)
          continue;
        for (const auto& [blo, bhi] : l.boxes)
          if (BoxGap(lo, hi, blo, bhi) <= 0.0) {
            out.push_back({Task::Screw, s, 0});
            break;
          }
      }
    if (l.role == Role::Seat) {
      for (size_t j : m_in.nodes)
        if (j != v && SeatNear(v, j))
          out.push_back(SeatTask(v, j));
    } else {
      for (size_t s : m_seats)
        if (SeatNear(s, v))
          out.push_back(SeatTask(s, v));
    }
    if (const auto it = m_matesOf.find(v); it != m_matesOf.end())
      for (size_t k : it->second)
        out.push_back({Task::Mate, k, 0});
  }

  void Check() const {
    if (m_cancel != nullptr && m_cancel->load())
      throw Cancelled();
  }

  // New tasks run (in parallel), then applied in task order.
  void RunTasks(std::vector<Task> tasks) {
    std::sort(tasks.begin(), tasks.end());
    tasks.erase(std::unique(tasks.begin(), tasks.end()), tasks.end());
    std::erase_if(tasks, [&](const Task& t) { return m_done.contains(t); });
    if (tasks.empty())
      return;
    Check();
    m_total = std::max(m_total, m_finished + tasks.size());
    std::vector<TaskResult> results(tasks.size());
    std::vector<std::string> errors(tasks.size());
    std::atomic<bool> stop{false};
    std::atomic<size_t> finished{0};
    const size_t budget = m_threads > 0 ? m_threads : parallel::Workers();
    parallel::For(
        tasks.size(),
        [&](size_t k) {
          if (stop.load() || (m_cancel != nullptr && m_cancel->load())) {
            stop.store(true);
            return;
          }
          ArmOccSignalHandlers();
          const auto t0 = std::chrono::steady_clock::now();
          try {
            results[k] = Compute(tasks[k]);
          } catch (const std::exception& e) {
            errors[k] = e.what();
          } catch (const Standard_Failure& e) {
            errors[k] = e.GetMessageString() ? e.GetMessageString()
                                             : "OpenCASCADE failure";
          }
          m_work.us[tasks[k].kind] +=
              std::chrono::duration_cast<std::chrono::microseconds>(
                  std::chrono::steady_clock::now() - t0)
                  .count();
          const size_t f = finished.fetch_add(1) + 1;
          if (m_fraction != nullptr && m_total > 0)
            m_fraction->store(
                std::min(0.95, 0.95 * static_cast<double>(m_finished + f) /
                                   static_cast<double>(m_total)));
        },
        std::min(budget, cad::BooleanWorkers(budget)));
    Check();
    m_finished += tasks.size();
    for (size_t k = 0; k < tasks.size(); k++) {
      m_done.insert(tasks[k]);
      Apply(tasks[k], results[k], errors[k]);
    }
  }

  void Credit(size_t a, size_t b, std::string kind, std::string via) {
    rep.edges.push_back({a, b, std::move(kind), std::move(via)});
    m_uf.Join(a, b);
    m_adj[a].push_back(b);
    m_adj[b].push_back(a);
  }

  // ---- the pieces of work, each on a worker ----

  TaskResult Compute(const Task& t) {
    switch (t.kind) {
    case Task::Joint:
      return JointGap(m_in.joints[t.a]);
    case Task::Screw:
      return Screw(t.a);
    case Task::Seat: {
      TaskResult r;
      bool fresh = false;
      r.within = LeafWithin(t.a, t.b, kSeatTouchMm, false, fresh).within;
      if (fresh)
        m_work.seatPairs++;
      return r;
    }
    case Task::Mate: {
      const MateIn& m = m_in.mates[t.a];
      bool fresh = false;
      const PairAnswer p = LeafWithin(*m.la, *m.lb, kSeatMateMm, true, fresh);
      if (fresh)
        m_work.mates++;
      TaskResult r;
      r.within = p.within;
      r.gap = p.distance;
      return r;
    }
    }
    return {};
  }

  TaskResult JointGap(const JointIn& j) {
    TaskResult r;
    if (!j.why.empty()) {
      r.why = j.why;
      return r;
    }
    const glm::dmat4& wa = m_in.leaves[*j.la].world;
    const glm::dmat4& wb = m_in.leaves[*j.lb].world;
    KeyBytes key;
    key.Add(j.a.rec->id);
    key.Add(static_cast<uint64_t>(j.a.face));
    key.Add(wa);
    key.Add(j.b.rec->id);
    key.Add(static_cast<uint64_t>(j.b.face));
    key.Add(wb);
    {
      std::lock_guard lock(m_cache.mutex);
      if (const auto it = m_cache.faceGaps.find(key.s);
          it != m_cache.faceGaps.end()) {
        m_work.reused++;
        r.gap = it->second;
        if (!r.gap)
          r.why = "the distance between the faces could not be measured";
        return r;
      }
    }
    m_work.joints++;
    std::optional<double> gap;
    if (j.a.face < static_cast<int>(j.a.rec->faces.size()) &&
        j.b.face < static_cast<int>(j.b.rec->faces.size())) {
      m_work.exactPairs++;
      gap = ExactDistance(j.a.rec->faces[j.a.face].Moved(LocOf(wa)),
                          j.b.rec->faces[j.b.face].Moved(LocOf(wb)));
    }
    {
      std::lock_guard lock(m_cache.mutex);
      m_cache.faceGaps[key.s] = gap;
    }
    r.gap = gap;
    if (!gap)
      r.why = "the distance between the faces could not be measured";
    return r;
  }

  // What a screw's shank passes through or into: to its length first, and
  // only when that holds fewer than two parts on to kNearSearchMm past it,
  // for the refusal's "what lies past its end". Most screws hold two, and
  // the rays past the end were most of a screw's classifications (a hub
  // bolt's ran on through the disc, the caliper and the wheel). The leaves
  // near the axis by their oriented boxes, then probed
  // (parts::TraverseAxis) as check_fasteners probes.
  TaskResult Screw(size_t i) {
    TaskResult r;
    const LeafIn& l = m_in.leaves[i];
    if (!l.readable)
      return r;
    r.stack = Traverse(i, l.length);
    std::set<size_t> held;
    for (const parts::StackSegment& seg : r.stack)
      if (seg.enter < l.length - 1e-3 &&
          !Hardware(m_in.leaves[static_cast<size_t>(seg.occurrence)].role))
        held.insert(static_cast<size_t>(seg.occurrence));
    if (held.size() < 2)
      r.stack = Traverse(i, l.length + kNearSearchMm);
    return r;
  }

  std::vector<parts::StackSegment> Traverse(size_t i, double reach) {
    const LeafIn& l = m_in.leaves[i];
    const glm::dvec3 end = l.origin + l.axis * reach;
    const glm::dvec3 lo = glm::min(l.origin, end) - glm::dvec3(l.probe + 1.0);
    const glm::dvec3 hi = glm::max(l.origin, end) + glm::dvec3(l.probe + 1.0);
    std::vector<parts::PlacedBody> others;
    std::vector<size_t> leafOf; // per candidate, its leaf
    KeyBytes key;
    key.Add(l.world);
    key.Add(l.probe);
    key.Add(reach);
    for (size_t j : m_in.nodes) {
      const LeafIn& o = m_in.leaves[j];
      if (j == i || !o.boxed || BoxGap(o.min, o.max, lo, hi) > 0.0)
        continue;
      for (size_t k = 0; k < o.bodies.size(); k++) {
        const BodyRec& rec = *o.bodies[k];
        if (BoxGap(o.boxes[k].first, o.boxes[k].second, lo, hi) > 0.0 ||
            !SegmentNear(rec, o.world, l.origin, end, l.probe + 1.0))
          continue;
        parts::PlacedBody pb;
        pb.body = &rec.body;
        pb.world = o.world;
        pb.part = o.path;
        // An index into the candidates, which the cached stack keeps; the
        // leaf is put back below.
        pb.occurrence = others.size();
        others.push_back(pb);
        leafOf.push_back(j);
        key.Add(rec.id);
        key.Add(o.world);
      }
    }
    std::vector<parts::StackSegment> stack;
    bool hit = false;
    {
      std::lock_guard lock(m_cache.mutex);
      if (const auto it = m_cache.screws.find(key.s);
          it != m_cache.screws.end()) {
        stack = it->second;
        hit = true;
      }
    }
    if (hit) {
      m_work.reused++;
    } else {
      m_work.screws++;
      stack = parts::TraverseAxis(others, l.origin, l.axis, l.probe, reach);
      std::lock_guard lock(m_cache.mutex);
      m_cache.screws[key.s] = stack;
    }
    for (parts::StackSegment& seg : stack)
      seg.occurrence = leafOf.at(static_cast<size_t>(seg.occurrence));
    return stack;
  }

  // Two leaves within `limit`, body against body, nearest boxes first.
  // `distance` asks for how far apart they are when they are not (a mate's
  // refusal says it); without it, only bodies whose boxes are that near are
  // asked at all.
  // `fresh` is set when any of it was measured rather than reused.
  PairAnswer LeafWithin(size_t a, size_t b, double limit, bool distance,
                        bool& fresh) {
    PairAnswer out;
    const LeafIn& la = m_in.leaves[a];
    const LeafIn& lb = m_in.leaves[b];
    std::vector<std::tuple<double, size_t, size_t>> pairs;
    for (size_t i = 0; i < la.bodies.size(); i++)
      for (size_t j = 0; j < lb.bodies.size(); j++) {
        const double g = BoxGap(la.boxes[i].first, la.boxes[i].second,
                                lb.boxes[j].first, lb.boxes[j].second);
        if (distance || g <= limit)
          pairs.emplace_back(g, i, j);
      }
    std::sort(pairs.begin(), pairs.end());
    for (const auto& [gap, i, j] : pairs) {
      if (gap >= out.distance)
        break;
      const PairAnswer p = Pair(*la.bodies[i], la.world, *lb.bodies[j],
                                lb.world, limit, distance, fresh);
      out.distance = std::min(out.distance, p.distance);
      if (p.within) {
        out.within = true;
        return out;
      }
    }
    return out;
  }

  PairAnswer Pair(const BodyRec& a, const glm::dmat4& wa, const BodyRec& b,
                  const glm::dmat4& wb, double limit, bool distance,
                  bool& fresh) {
    return PairWithCache(m_cache, a, wa, b, wb, limit, distance, m_work, fresh);
  }

  // ---- what each piece of work credits, or refuses ----

  void Apply(const Task& t, const TaskResult& r, const std::string& error) {
    switch (t.kind) {
    case Task::Joint: {
      const JointIn& j = m_in.joints[t.a];
      if (!error.empty() || !r.gap) {
        rep.refused.push_back({j.kind, j.name, j.id,
                               error.empty() ? r.why : error, std::nullopt});
        return;
      }
      if (*r.gap > kJointTouchMm) {
        rep.refused.push_back(
            {j.kind, j.name, j.id,
             "its faces on " + Quote(m_in.leaves[*j.la].path) + " and " +
                 Quote(m_in.leaves[*j.lb].path) + " are " + Mm(*r.gap) +
                 " apart (a joint holds within " + Mm(kJointTouchMm) + ")",
             *r.gap});
        return;
      }
      Credit(*j.la, *j.lb, j.kind, j.name);
      return;
    }
    case Task::Screw:
      ApplyScrew(t.a, r, error);
      return;
    case Task::Seat:
      if (error.empty() && r.within)
        Credit(t.a, t.b, kHoldSeat, m_in.leaves[t.a].path);
      return;
    case Task::Mate: {
      const MateIn& m = m_in.mates[t.a];
      if (error.empty() && r.within) {
        Credit(*m.la, *m.lb, kHoldMate, m.name);
        return;
      }
      const double d = r.gap.value_or(std::numeric_limits<double>::infinity());
      rep.refused.push_back(
          {"mate", m.name, m.id,
           std::string(m.type) +
               " mate through the seat: " + Quote(m_in.leaves[*m.la].path) +
               " and " + Quote(m_in.leaves[*m.lb].path) + " are " + Mm(d) +
               " apart (it holds within " + Mm(kSeatMateMm) + ")",
           d});
      return;
    }
    }
  }

  void ApplyScrew(size_t i, const TaskResult& r, const std::string& error) {
    const LeafIn& l = m_in.leaves[i];
    const std::string& name = l.path;
    if (!l.readable) {
      rep.refused.push_back({"fastener", name, 0,
                             "its size or length cannot be read, so what it "
                             "passes through is not known",
                             std::nullopt});
      return;
    }
    if (!error.empty()) {
      rep.refused.push_back({"fastener", name, 0,
                             "what its shank passes through could not be "
                             "found: " +
                                 error,
                             std::nullopt});
      return;
    }
    const double length = l.length;
    std::vector<size_t> joined;
    for (const parts::StackSegment& s : r.stack)
      if (s.enter < length - 1e-3 &&
          std::find(joined.begin(), joined.end(), s.occurrence) == joined.end())
        joined.push_back(static_cast<size_t>(s.occurrence));
    std::vector<std::string> held;
    for (size_t j : joined) {
      Credit(i, j, kHoldFastener, name);
      if (!Hardware(m_in.leaves[j].role))
        held.push_back(m_in.leaves[j].path);
    }
    if (held.size() >= 2)
      return;
    // It holds nothing to anything: say what it reaches, and what lies past
    // its end on its axis.
    std::string why = held.empty()
                          ? std::string("its shank passes through no part")
                          : "its shank reaches only " + Quote(held.front());
    std::optional<double> gap;
    for (const parts::StackSegment& s : r.stack) {
      const size_t j = static_cast<size_t>(s.occurrence);
      if (s.enter < length - 1e-3 || Hardware(m_in.leaves[j].role) ||
          std::find(joined.begin(), joined.end(), j) != joined.end())
        continue;
      gap = s.enter - length;
      why += "; " + Quote(m_in.leaves[j].path) + " is " + Mm(*gap) +
             " past its end";
      break;
    }
    if (!gap)
      why += "; nothing else is on its axis within " + Mm(kNearSearchMm) +
             " past its end";
    rep.refused.push_back({"fastener", name, 0, why, gap});
  }

  const Input& m_in;
  Cache& m_cache;
  UnionFind m_uf;
  const std::atomic<bool>* m_cancel;
  std::atomic<double>* m_fraction;
  size_t m_threads;
  std::vector<char> m_expanded;
  std::vector<std::vector<size_t>> m_adj;
  std::vector<size_t> m_screws, m_others, m_seats;
  std::map<size_t, std::pair<glm::dvec3, glm::dvec3>> m_shank;
  std::map<size_t, std::vector<size_t>> m_jointsOf, m_matesOf;
  std::set<Task> m_done;
  size_t m_total = 0, m_finished = 0;
  AtomicWork m_work;
};

// The leaves' nearest distance, to the tessellations (a lower bound within
// their deflections): what a floating part's report says it touches and how
// far its neighbour is. Body against body, nearest boxes first, stopping
// once no box can beat the best.
double MeshDistance(Cache& cache, const LeafIn& a, const LeafIn& b) {
  std::vector<std::tuple<double, size_t, size_t>> pairs;
  for (size_t i = 0; i < a.bodies.size(); i++)
    for (size_t j = 0; j < b.bodies.size(); j++)
      pairs.emplace_back(BoxGap(a.boxes[i].first, a.boxes[i].second,
                                b.boxes[j].first, b.boxes[j].second),
                         i, j);
  std::sort(pairs.begin(), pairs.end());
  double best = std::numeric_limits<double>::infinity();
  for (const auto& [gap, i, j] : pairs) {
    if (gap >= best || best <= 1e-9)
      break;
    const BodyRec& x = *a.bodies[i];
    const BodyRec& y = *b.bodies[j];
    KeyBytes key;
    key.Add(x.id);
    key.Add(a.world);
    key.Add(y.id);
    key.Add(b.world);
    {
      std::lock_guard lock(cache.mutex);
      if (const auto it = cache.meshGaps.find(key.s);
          it != cache.meshGaps.end()) {
        best = std::min(best, it->second);
        continue;
      }
    }
    double d = std::numeric_limits<double>::infinity();
    if (x.mesh && y.mesh && !x.mesh->Empty() && !y.mesh->Empty())
      d = std::max(0.0, x.mesh->Closest(a.world, *y.mesh, b.world).distance -
                            x.mesh->Deflection() - y.mesh->Deflection());
    else if (const auto e =
                 ExactDistance(x.body.shape.GetShape().Moved(LocOf(a.world)),
                               y.body.shape.GetShape().Moved(LocOf(b.world))))
      d = *e;
    {
      std::lock_guard lock(cache.mutex);
      cache.meshGaps[key.s] = d;
    }
    best = std::min(best, d);
  }
  return best;
}

// Shared body-derive & world-box pass used by both Run() and RunJoin().
void DeriveLeaves(std::vector<LeafIn>& leaves,
                  const std::vector<JointIn>* joints,
                  const std::atomic<bool>* cancel, size_t budget) {
  std::set<const BodyRec*> seen;
  std::vector<const BodyRec*> copies;
  const auto take = [&](const std::shared_ptr<const BodyRec>& r) {
    if (!r || !seen.insert(r.get()).second)
      return;
    if (r->copied)
      copies.push_back(r.get());
    else
      r->Derive();
  };
  for (const LeafIn& l : leaves)
    for (const auto& r : l.bodies)
      take(r);
  if (joints != nullptr) {
    for (const JointIn& j : *joints) {
      take(j.a.rec);
      take(j.b.rec);
    }
  }
  parallel::For(
      copies.size(),
      [&](size_t k) {
        ArmOccSignalHandlers();
        try {
          copies[k]->Derive();
        } catch (const Standard_Failure&) {
        }
      },
      budget);
  for (LeafIn& l : leaves) {
    std::erase_if(l.bodies, [](const std::shared_ptr<const BodyRec>& r) {
      return !r->boxed;
    });
    for (const auto& r : l.bodies) {
      glm::dvec3 lo, hi;
      WorldBox(r->lo, r->hi, l.world, lo, hi);
      l.boxes.emplace_back(lo, hi);
      l.min = l.boxed ? glm::min(l.min, lo) : lo;
      l.max = l.boxed ? glm::max(l.max, hi) : hi;
      l.boxed = true;
    }
  }
  if (cancel != nullptr && cancel->load())
    throw Cancelled();
}

} // namespace

Report Run(const Input& input, const std::atomic<bool>* cancel,
           std::atomic<double>* fraction, size_t threads) {
  const auto started = std::chrono::steady_clock::now();
  const size_t budget = threads > 0 ? threads : parallel::Workers();
  Input in = input; // its leaves' boxes are this run's to fill
  DeriveLeaves(in.leaves, &in.joints, cancel, budget);
  const auto derivedAt = std::chrono::steady_clock::now();
  Graph g(in, cancel, fraction, threads);
  Report& rep = g.rep;
  const size_t n = in.leaves.size();
  rep.paths.resize(n);
  rep.roots.resize(n);
  rep.roles.resize(n);
  for (size_t i = 0; i < n; i++) {
    rep.paths[i] = in.leaves[i].path;
    rep.roots[i] = in.leaves[i].root;
    rep.roles[i] = in.leaves[i].role;
  }
  rep.leaves = in.nodes;
  rep.hidden = in.hidden;
  rep.limited = in.limited;
  if (in.nodes.empty()) {
    if (fraction != nullptr)
      fraction->store(1.0);
    return rep;
  }
  UnionFind& uf = g.Uf();

  // Ground.
  std::vector<size_t> ground = in.ground;
  if (!in.groundNamed) {
    for (size_t i : in.nodes)
      if (in.leaves[i].fixed)
        ground.push_back(i);
    if (ground.empty())
      throw std::runtime_error(
          "nothing is fixed here, so there is no ground to hold anything to: "
          "name it (ground: [the frame's occurrence id, or a path of names "
          "like \"Frame/Main hoop\"])");
  }
  const auto groundRoots = [&] {
    std::set<size_t> roots;
    for (size_t gi : ground)
      roots.insert(uf.Find(gi));
    return roots;
  };

  if (!in.limited) {
    g.All();
  } else if (!in.groundNamed && ground.size() > 1) {
    // Whether the fixed parts are one piece: built out from them until
    // each is joined to the first, or its piece is whole.
    const size_t first = ground.front();
    g.Expand(ground, [&](size_t v) { return uf.Find(v) == uf.Find(first); });
  }
  if (!in.groundNamed) {
    std::vector<std::vector<size_t>> pieces;
    std::map<size_t, size_t> pieceOf;
    for (size_t gi : ground) {
      const size_t root = uf.Find(gi);
      const auto [it, fresh] = pieceOf.try_emplace(root, pieces.size());
      if (fresh)
        pieces.emplace_back();
      pieces[it->second].push_back(gi);
    }
    if (pieces.size() > 1) {
      std::sort(pieces.begin(), pieces.end(), [](const auto& a, const auto& b) {
        return a.size() > b.size();
      });
      std::string list;
      for (size_t k = 0; k < pieces.size() && k < 6; k++) {
        list += (k ? "; " : "") + Quote(in.leaves[pieces[k].front()].path);
        if (pieces[k].size() > 1)
          list += " with " + std::to_string(pieces[k].size() - 1) + " more";
      }
      if (pieces.size() > 6)
        list += "; and " + std::to_string(pieces.size() - 6) + " more";
      throw std::runtime_error(
          std::to_string(ground.size()) + " fixed parts fall into " +
          std::to_string(pieces.size()) + " pieces nothing holds together (" +
          list +
          "). Fixed anchors a part for the solve; it does not say what holds "
          "it. Name the ground: ground: [an occurrence id, or a path of "
          "names like \"Frame/Main hoop\"]");
    }
  }
  if (in.limited) {
    // Built out from what must reach the ground until it does.
    std::set<size_t> roots = groundRoots();
    g.Expand(in.must, [&](size_t v) {
      // Unions only ever grow a ground piece, so the roots are refreshed
      // when one is not found rather than every time.
      if (roots.contains(uf.Find(v)))
        return true;
      roots = groundRoots();
      return roots.contains(uf.Find(v));
    });
  }
  rep.ground = ground;
  const std::set<size_t> roots = groundRoots();
  const auto graphDone = std::chrono::steady_clock::now();

  // What must reach it.
  std::map<size_t, size_t> pieceIndex;
  for (size_t i : in.must) {
    rep.checked++;
    const size_t root = uf.Find(i);
    if (roots.contains(root))
      continue;
    const auto [it, fresh] = pieceIndex.try_emplace(root, rep.floating.size());
    if (fresh)
      rep.floating.emplace_back();
    rep.floating[it->second].push_back(i);
  }

  // What each floating part has instead.
  std::map<size_t, std::map<std::string, int>> matesOf;
  for (const MateIn& m : in.mates) {
    if (m.la)
      matesOf[*m.la][m.type]++;
    if (m.lb)
      matesOf[*m.lb][m.type]++;
  }
  std::vector<size_t> floatingLeaves;
  for (const std::vector<size_t>& piece : rep.floating)
    floatingLeaves.insert(floatingLeaves.end(), piece.begin(), piece.end());
  std::vector<Has> has(floatingLeaves.size());
  parallel::For(
      floatingLeaves.size(),
      [&](size_t k) {
        if (cancel != nullptr && cancel->load())
          return;
        ArmOccSignalHandlers();
        const size_t i = floatingLeaves[k];
        Has& h = has[k];
        const LeafIn& li = in.leaves[i];
        const size_t mine = uf.Find(i);
        std::vector<std::pair<double, size_t>> nearby;
        for (size_t j : in.nodes) {
          const LeafIn& lj = in.leaves[j];
          if (j == i || uf.Find(j) == mine || !li.boxed || !lj.boxed)
            continue;
          const double gap = BoxGap(li.min, li.max, lj.min, lj.max);
          if (gap <= kNearSearchMm)
            nearby.push_back({gap, j});
        }
        std::sort(nearby.begin(), nearby.end());
        double best = std::numeric_limits<double>::infinity();
        for (const auto& [boxGap, j] : nearby) {
          if (boxGap > best && boxGap > kTouchMm)
            break; // nothing further down can be nearer
          const double d = MeshDistance(*in.cache, li, in.leaves[j]);
          if (d <= kTouchMm)
            h.touching.push_back(j);
          if (d < best) {
            best = d;
            h.nearest = j;
          }
        }
        if (h.nearest)
          h.nearestMm = best;
      },
      std::min(budget, cad::BooleanWorkers(budget)));
  if (cancel != nullptr && cancel->load())
    throw Cancelled();
  for (size_t k = 0; k < floatingLeaves.size(); k++) {
    Has& h = has[k];
    if (const auto it = matesOf.find(floatingLeaves[k]); it != matesOf.end())
      h.mates = it->second;
    rep.has[floatingLeaves[k]] = std::move(h);
  }

  // The sentences.
  const auto mateText = [](const std::map<std::string, int>& mates) {
    std::string s;
    for (const auto& [kind, count] : mates)
      s += (s.empty() ? "" : ", ") + kind +
           (count > 1 ? " x" + std::to_string(count) : std::string());
    return s;
  };
  for (auto& [i, h] : rep.has) {
    std::vector<std::string> touching;
    for (size_t j : h.touching)
      if (roots.contains(uf.Find(j)))
        touching.insert(touching.begin(), in.leaves[j].path);
      else
        touching.push_back(in.leaves[j].path);
    std::string s = Quote(in.leaves[i].path) + ": ";
    if (!touching.empty())
      s += "touches " + NameList(touching);
    else if (h.nearest)
      s += "touches nothing; nearest " + Quote(in.leaves[*h.nearest].path) +
           " " + "about " + Mm(h.nearestMm) + " away";
    else
      s += "nothing within " + Mm(kNearSearchMm);
    if (!h.mates.empty())
      s += "; mated (" + mateText(h.mates) + ")";
    s += "; no joint, fastener or seat holds it";
    h.line = std::move(s);
  }
  for (const std::vector<size_t>& piece : rep.floating) {
    std::vector<std::string> parts;
    std::map<Role, int> hardware;
    std::map<std::string, int> mates;
    std::set<size_t> touchSet;
    std::optional<size_t> nearest;
    double nearestMm = std::numeric_limits<double>::infinity();
    for (size_t i : piece) {
      if (Hardware(rep.roles[i]))
        hardware[rep.roles[i]]++;
      else
        parts.push_back(in.leaves[i].path);
      const Has& h = rep.has.at(i);
      for (const auto& [k, c] : h.mates)
        mates[k] += c;
      touchSet.insert(h.touching.begin(), h.touching.end());
      if (h.nearest && h.nearestMm < nearestMm) {
        nearestMm = h.nearestMm;
        nearest = h.nearest;
      }
    }
    std::string s = parts.empty() ? std::string("hardware") : NameList(parts);
    std::string with;
    for (const auto& [role, count] : hardware) {
      const char* word = role == Role::Screw ? " screw"
                         : role == Role::Nut ? " nut"
                                             : " washer";
      with += (with.empty() ? "" : ", ") + std::to_string(count) + word +
              (count > 1 ? "s" : "");
    }
    if (!with.empty())
      s += (parts.empty() ? ": " : " with ") + with;
    s += piece.size() > 1 ? ": held together, not to ground" : ": not held";
    // What it touches that IS held comes first: that is where a joint or a
    // bolt would hold it.
    std::vector<std::string> touching, groundTouching;
    for (size_t j : touchSet)
      (roots.contains(uf.Find(j)) ? groundTouching : touching)
          .push_back(in.leaves[j].path);
    if (!groundTouching.empty())
      s += "; touches held " + NameList(groundTouching);
    if (!touching.empty())
      s += std::string(groundTouching.empty() ? "; touches " : "; and ") +
           NameList(touching);
    else if (nearest)
      s += "; nearest " + Quote(in.leaves[*nearest].path) + " about " +
           Mm(nearestMm) + " away";
    if (!mates.empty())
      s += "; mated (" + mateText(mates) + ")";
    rep.pieceLines.push_back(std::move(s));
  }
  rep.work = g.WorkDone();
  if (fraction != nullptr)
    fraction->store(1.0);
  const auto done = std::chrono::steady_clock::now();
  const auto secs = [](auto a, auto b) {
    return std::chrono::duration<double>(b - a).count();
  };
  LOG_INFO("check_attachment over {} leaves{}: bodies {:.2f} s, graph {:.2f} "
           "s, report {:.2f} s; worker time joints {:.1f} s, screws {:.1f} s, "
           "seats {:.1f} s, "
           "mates {:.1f} s; explored {}, joints {}, screws {}, seat pairs {}, "
           "mates {}, exact face pairs {}, reused {}",
           n, in.limited ? " (limited)" : "", secs(started, derivedAt),
           secs(derivedAt, graphDone), secs(graphDone, done),
           g.Seconds(Task::Joint), g.Seconds(Task::Screw),
           g.Seconds(Task::Seat), g.Seconds(Task::Mate), rep.work.explored,
           rep.work.joints, rep.work.screws, rep.work.seatPairs, rep.work.mates,
           rep.work.exactPairs, rep.work.reused);
  return rep;
}

Report Check(const AssemblyDocument& top,
             const std::vector<FlatInstance>& leaves,
             const assembly::AssemblyResolver& asmById,
             const std::vector<LeafRef>& groundRefs,
             const std::vector<LeafRef>& only, std::shared_ptr<Cache> cache,
             size_t threads) {
  const std::shared_ptr<const Input> in =
      Prepare(top, leaves, asmById, groundRefs, only, std::move(cache),
              /*copies=*/false);
  return Run(*in, nullptr, nullptr, threads);
}

std::optional<size_t> LeafOf(const std::vector<FlatInstance>& leaves,
                             const std::vector<uint64_t>& idPath) {
  for (size_t i = 0; i < leaves.size(); i++)
    if (KeyOf(leaves[i]) == idPath)
      return i;
  return std::nullopt;
}

FaceGap GapBetween(const FlatInstance& a, const ElementRef& faceA,
                   const FlatInstance& b, const ElementRef& faceB) {
  FaceGap g;
  if (a.part == nullptr || b.part == nullptr) {
    g.why = "a side's part is not loaded";
    return g;
  }
  const DocFace fa = ResolveDocFace(*a.part, faceA, a.path);
  if (fa.body == nullptr) {
    g.why = fa.why;
    return g;
  }
  const DocFace fb = ResolveDocFace(*b.part, faceB, b.path);
  if (fb.body == nullptr) {
    g.why = fb.why;
    return g;
  }
  const TopoDS_Shape sa = FaceShape(*fa.body, fa.face);
  const TopoDS_Shape sb = FaceShape(*fb.body, fb.face);
  std::optional<double> d;
  if (!sa.IsNull() && !sb.IsNull())
    d = ExactDistance(sa.Moved(LocOf(a.world)), sb.Moved(LocOf(b.world)));
  if (!d) {
    g.why = "the distance between the faces could not be measured";
    return g;
  }
  g.mm = *d;
  return g;
}

std::vector<glm::dvec3> EdgePoints(const FlatInstance& leaf,
                                   const ElementRef& edge, int samples) {
  std::vector<glm::dvec3> out;
  if (leaf.part == nullptr || samples < 1)
    return out;
  for (const Body& b : leaf.part->GetBodies()) {
    if (b.createdBy != edge.featureId)
      continue;
    const std::optional<int> idx = b.elementMap.ResolveEdge(edge.name);
    if (!idx)
      continue;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(b.shape.GetShape(), TopAbs_EDGE, edges);
    if (*idx < 0 || *idx >= edges.Extent())
      return out;
    BRepAdaptor_Curve c(TopoDS::Edge(edges(*idx + 1)));
    const double t0 = c.FirstParameter(), t1 = c.LastParameter();
    for (int k = 0; k <= samples; ++k) {
      const gp_Pnt p = c.Value(t0 + (t1 - t0) * k / samples);
      out.push_back(
          glm::dvec3(leaf.world * glm::dvec4(p.X(), p.Y(), p.Z(), 1)));
    }
    return out;
  }
  return out;
}

std::vector<std::vector<glm::dvec3>>
WeldToes(const FlatInstance& a, const ElementRef& faceA, const FlatInstance& b,
         const ElementRef& faceB, double tolMm) {
  std::vector<std::vector<glm::dvec3>> out;
  if (a.part == nullptr || b.part == nullptr)
    return out;
  const DocFace fa = ResolveDocFace(*a.part, faceA, a.path);
  const DocFace fb = ResolveDocFace(*b.part, faceB, b.path);
  if (fa.body == nullptr || fb.body == nullptr)
    return out;
  const TopoDS_Shape sa = FaceShape(*fa.body, fa.face);
  const TopoDS_Shape sb = FaceShape(*fb.body, fb.face);
  if (sa.IsNull() || sb.IsNull())
    return out;
  const TopoDS_Shape wa = sa.Moved(LocOf(a.world));
  const TopoDS_Shape wb = sb.Moved(LocOf(b.world));
  // Each boundary edge of one face that lies on the other all along it --
  // nine points, ends included -- is a toe, as a polyline in world mm.
  const auto toes = [&](const TopoDS_Shape& face, const TopoDS_Shape& other) {
    for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
      BRepAdaptor_Curve c(TopoDS::Edge(e.Current()));
      const double t0 = c.FirstParameter(), t1 = c.LastParameter();
      std::vector<glm::dvec3> line;
      bool on = true;
      for (int k = 0; k <= 8 && on; ++k) {
        const gp_Pnt p = c.Value(t0 + (t1 - t0) * k / 8.0);
        const auto d =
            ExactDistance(BRepBuilderAPI_MakeVertex(p).Vertex(), other);
        on = d && *d <= tolMm;
        line.push_back({p.X(), p.Y(), p.Z()});
      }
      if (on)
        out.push_back(std::move(line));
    }
  };
  toes(wa, wb);
  toes(wb, wa);
  return out;
}

FaceGap JointGap(const Mate& joint, const std::vector<FlatInstance>& leaves) {
  const std::optional<size_t> la = LeafOf(leaves, SidePath({}, joint.a));
  const std::optional<size_t> lb = LeafOf(leaves, SidePath({}, joint.b));
  if (!la || !lb) {
    FaceGap g;
    g.why = std::string("side ") + (!la ? "a" : "b") +
            " names no part (its occurrence is gone, or it is a "
            "sub-assembly without an inner_path down to a part)";
    return g;
  }
  if (*la == *lb) {
    FaceGap g;
    g.why = "both sides are on the same part";
    return g;
  }
  return GapBetween(leaves[*la], joint.a.anchor.face, leaves[*lb],
                    joint.b.anchor.face);
}

std::vector<uint64_t> JointMateAt::Path() const {
  std::vector<uint64_t> p = prefix;
  p.push_back(mate->id);
  return p;
}

std::vector<uint64_t> JointMateAt::SidePath(bool b) const {
  return attach::SidePath(prefix, b ? mate->b : mate->a);
}

std::vector<JointMateAt> JointMates(const AssemblyDocument& top,
                                    const assembly::AssemblyResolver& asmById) {
  std::vector<DocVisit> docs;
  std::map<IdPath, bool> fixedAll;
  Walk(top, {}, 0, true, true, asmById, 0, docs, fixedAll);
  std::vector<JointMateAt> out;
  for (const DocVisit& v : docs)
    for (const Mate& m : v.doc->GetMates())
      if (m.joint && !MateSuppressedHere(v, m.id))
        out.push_back({v.doc, &m, v.prefix});
  return out;
}

std::optional<JointMateAt>
FindJointMate(const AssemblyDocument& top,
              const assembly::AssemblyResolver& asmById,
              const std::vector<uint64_t>& path) {
  if (path.empty())
    return std::nullopt;
  const AssemblyDocument* doc = &top;
  for (size_t i = 0; i + 1 < path.size(); i++) {
    const Occurrence* o = doc->FindById(path[i]);
    if (o == nullptr || o->refKind != OccurrenceRef::Assembly || !asmById)
      return std::nullopt;
    doc = asmById(o->partId);
    if (doc == nullptr)
      return std::nullopt;
  }
  const Mate* m = doc->FindMateById(path.back());
  if (m == nullptr || !m->joint)
    return std::nullopt;
  return JointMateAt{doc, m, IdPath(path.begin(), path.end() - 1)};
}

std::string JointPathText(const std::vector<uint64_t>& path) {
  std::string out;
  for (uint64_t id : path)
    out += (out.empty() ? "" : "/") + std::to_string(id);
  return out;
}

namespace {

// The outward normal of a placed face at the point of it nearest `p`.
std::optional<glm::dvec3> NormalAt(const TopoDS_Face& face, const gp_Pnt& p) {
  try {
    const Handle(Geom_Surface) s = BRep_Tool::Surface(face);
    if (s.IsNull())
      return std::nullopt;
    GeomAPI_ProjectPointOnSurf proj(p, s);
    if (proj.NbPoints() == 0)
      return std::nullopt;
    double u = 0.0, v = 0.0;
    proj.LowerDistanceParameters(u, v);
    BRepGProp_Face prop(face); // oriented as the face is
    gp_Pnt at;
    gp_Vec n;
    prop.Normal(u, v, at, n);
    if (n.Magnitude() < 1e-12)
      return std::nullopt;
    n.Normalize();
    return glm::dvec3(n.X(), n.Y(), n.Z());
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

double Area(const TopoDS_Face& face) {
  try {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    return props.Mass();
  } catch (const Standard_Failure&) {
    return 0.0;
  }
}

// How much of `face` lies within kJointTouchMm of `other`, mm^2: its area
// times the share of a grid over its parameters that does. 0 for a line
// contact, which no grid point lands on. Asked of the smaller face of a
// pair, whose grid is the finer over what they share.
double ContactArea(const TopoDS_Face& face, const TopoDS_Face& other) {
  try {
    const double area = Area(face);
    double u0 = 0, u1 = 0, v0 = 0, v1 = 0;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    BRepAdaptor_Surface surface(face);
    constexpr int kGrid = 12;
    int inside = 0, within = 0;
    for (int i = 0; i < kGrid; i++)
      for (int j = 0; j < kGrid; j++) {
        const double u = u0 + (u1 - u0) * (i + 0.5) / kGrid;
        const double v = v0 + (v1 - v0) * (j + 0.5) / kGrid;
        BRepClass_FaceClassifier in(face, gp_Pnt2d(u, v), 1e-7);
        if (in.State() != TopAbs_IN)
          continue;
        inside++;
        const TopoDS_Vertex at =
            BRepBuilderAPI_MakeVertex(surface.Value(u, v)).Vertex();
        const auto d = ExactDistance(at, other);
        if (d && *d <= kJointTouchMm)
          within++;
      }
    return inside == 0 ? 0.0 : area * within / inside;
  } catch (const Standard_Failure&) {
    return 0.0;
  }
}

void TouchingBetweenBodyRecs(const BodyRec& x, const glm::dmat4& wa,
                             const BodyRec& y, const glm::dmat4& wb,
                             double& nearest, std::vector<Touching::Pair>& out,
                             size_t* exactCount, bool alreadyWithin,
                             Touching* why = nullptr) {
  if (!x.mesh || !y.mesh || x.mesh->Empty() || y.mesh->Empty())
    return;
  const TopLoc_Location la = LocOf(wa), lb = LocOf(wb);
  const double tol = x.mesh->Deflection() + y.mesh->Deflection();
  double cutoff = kJointTouchMm + tol;
  if (!alreadyWithin) {
    // Once an exact distance is in hand, a body pair whose meshes are
    // further than it by more than both deflections has no face pair the
    // loop below would ask (each is passed over at `p.distance - tol >
    // max(nearest, kJointTouchMm)`), so its walk looks only under that, and
    // a pair with nothing there is done: a frame of 82 tubes against a tab
    // walked every tube to its nearest point and collected every face pair of
    // the far ones (docs/assemblies/README.md#joints-and-attachment).
    const double below =
        std::isfinite(nearest)
            ? (std::max(nearest, kJointTouchMm) + tol) * (1.0 + 1e-9) + 1e-12
            : std::numeric_limits<double>::infinity();
    const collide::Mesh::FacePair seed =
        x.mesh->Closest(wa, *y.mesh, wb, below);
    if (!std::isfinite(seed.distance))
      return;
    cutoff = seed.distance - tol > kJointTouchMm ? seed.distance + tol
                                                 : kJointTouchMm + tol;
  }
  const std::vector<collide::Mesh::FacePair> pairs =
      x.mesh->PairsWithin(wa, *y.mesh, wb, cutoff);
  const double maxCut = std::max(nearest, kJointTouchMm);
  for (const collide::Mesh::FacePair& p : pairs) {
    if (p.a >= x.faces.size() || p.b >= y.faces.size() ||
        p.distance - tol > maxCut)
      continue;
    const TopoDS_Face fa = TopoDS::Face(x.faces[p.a].Moved(la));
    const TopoDS_Face fb = TopoDS::Face(y.faces[p.b].Moved(lb));
    if (exactCount != nullptr)
      (*exactCount)++;
    const auto d = ExactDistance(fa, fb);
    if (!d)
      continue;
    nearest = std::min(nearest, *d);
    if (*d > kJointTouchMm)
      continue;
    const auto na = x.body.elementMap.names.find(static_cast<int>(p.a));
    const auto nb = y.body.elementMap.names.find(static_cast<int>(p.b));
    if (na == x.body.elementMap.names.end() ||
        nb == y.body.elementMap.names.end()) {
      if (why != nullptr)
        why->unnamed = true;
      continue; // a face nothing can name cannot carry a joint
    }
    // Facing each other where they meet: not a side standing on a
    // plate along its bottom edge.
    BRepExtrema_DistShapeShape where(fa, fb, Extrema_ExtFlag_MIN);
    if (!where.IsDone() || where.NbSolution() == 0)
      continue;
    const auto nA = NormalAt(fa, where.PointOnShape1(1));
    const auto nB = NormalAt(fb, where.PointOnShape2(1));
    if (!nA || !nB)
      continue;
    Touching::Pair tp;
    tp.a = ElementRef{x.body.createdBy, na->second};
    tp.b = ElementRef{y.body.createdBy, nb->second};
    tp.gapMm = *d;
    if (glm::dot(*nA, *nB) > -0.9) {
      if (why != nullptr)
        why->crossings.push_back({std::move(tp), *nA, *nB});
      continue;
    }
    tp.contactMm2 =
        Area(fa) <= Area(fb) ? ContactArea(fa, fb) : ContactArea(fb, fa);
    out.push_back(std::move(tp));
  }
}

double ExactBodyGap(const BodyRec& a, const glm::dmat4& wa, const BodyRec& b,
                    const glm::dmat4& wb, double cap, size_t& exactCount) {
  if (!a.body.shape.IsValid() || !b.body.shape.IsValid())
    return std::numeric_limits<double>::infinity();
  const TopLoc_Location la = LocOf(wa), lb = LocOf(wb);
  const auto whole = [&] {
    exactCount++;
    return ExactDistance(a.body.shape.GetShape().Moved(la),
                         b.body.shape.GetShape().Moved(lb))
        .value_or(std::numeric_limits<double>::infinity());
  };
  if (!a.mesh || !b.mesh || a.mesh->Empty() || b.mesh->Empty())
    return whole();
  const double tol = a.mesh->Deflection() + b.mesh->Deflection();
  const double below = std::isfinite(cap)
                           ? (cap + tol) * (1.0 + 1e-9) + 1e-12
                           : std::numeric_limits<double>::infinity();
  const collide::Mesh::FacePair seed = a.mesh->Closest(wa, *b.mesh, wb, below);
  if (!std::isfinite(seed.distance) || seed.distance - tol >= cap)
    return std::numeric_limits<double>::infinity();
  double best = std::numeric_limits<double>::infinity();
  bool failed = false;
  const auto exact = [&](uint32_t fa, uint32_t fb) -> std::optional<double> {
    if (fa >= a.faces.size() || fb >= b.faces.size()) {
      failed = true;
      return std::nullopt;
    }
    exactCount++;
    const auto d = ExactDistance(a.faces[fa].Moved(la), b.faces[fb].Moved(lb));
    if (!d)
      failed = true;
    return d;
  };
  if (const auto d = exact(seed.a, seed.b))
    best = *d;
  const double cutoff = std::min(cap, best) + tol;
  for (const collide::Mesh::FacePair& p :
       a.mesh->PairsWithin(wa, *b.mesh, wb, cutoff)) {
    if (p.a == seed.a && p.b == seed.b)
      continue;
    if (p.distance - tol >= best)
      break;
    if (const auto d = exact(p.a, p.b))
      best = std::min(best, *d);
  }
  if (failed)
    return whole();
  return std::isfinite(best) ? best : seed.distance;
}

void SortTouchingPairs(std::vector<Touching::Pair>& pairs) {
  std::sort(pairs.begin(), pairs.end(),
            [](const Touching::Pair& l, const Touching::Pair& r) {
              if (l.contactMm2 != r.contactMm2)
                return l.contactMm2 > r.contactMm2;
              return l.gapMm < r.gapMm;
            });
}

} // namespace

size_t BodiesDerivedOnThisThread() { return t_derived; }

Touching TouchingFaces(const FlatInstance& a, const FlatInstance& b,
                       Cache* cache) {
  Touching out;
  if (a.part == nullptr || b.part == nullptr)
    return out;
  uint64_t id = 1;
  // Each body with its box in the assembly, the document's own (memoized
  // on its shape; nothing meshed to read it).
  struct Side {
    std::shared_ptr<const BodyRec> rec;
    glm::dvec3 lo{0.0}, hi{0.0};
  };
  const auto recs = [&](const FlatInstance& leaf) {
    std::vector<Side> v;
    for (const Body& body : leaf.part->GetBodies())
      if (!body.reference && body.shape.IsValid()) {
        // the cache's (derived once, by whoever asked first), else made
        // for this call: the document's shape, derived here on this thread
        Side& side = v.emplace_back();
        side.rec =
            cache ? RecFor(*cache, body, false) : MakeRec(body, false, id++);
        glm::dvec3 lo, hi;
        body.shape.GetBoundingBox(lo, hi);
        WorldBox(lo, hi, leaf.world, side.lo, side.hi);
      }
    return v;
  };
  const std::vector<Side> ra = recs(a), rb = recs(b);
  if (cache != nullptr)
    Evict(*cache);
  // The pairs that touch first, of the bodies whose boxes come within the
  // touch (and a millimetre): only those are meshed, and of their face
  // pairs only those whose meshes are within the touch and both
  // deflections are measured exactly. Only when none touches is the gap
  // wanted, and the nearest pair of all found as before. Every body was
  // meshed and each body pair walked to its nearest faces, measured there
  // however far they were: a spacer against the frame's 99 tubes measured
  // 34 face pairs on curved tubes, 1.6 s of a clip placement's 2 s, to
  // place one joint (docs/assemblies/routing.md#route-edits-off-the-frame).
  double nearest = std::numeric_limits<double>::infinity();
  for (const Side& x : ra)
    for (const Side& y : rb) {
      if (BoxGap(x.lo, x.hi, y.lo, y.hi) > kJointTouchMm + 1.0)
        continue; // no face of one within the touch of the other
      x.rec->Derive();
      y.rec->Derive();
      TouchingBetweenBodyRecs(*x.rec, a.world, *y.rec, b.world, nearest,
                              out.pairs, nullptr, /*alreadyWithin=*/true, &out);
    }
  if (out.pairs.empty()) {
    nearest = std::numeric_limits<double>::infinity();
    std::vector<Touching::Pair> none; // measured above, with their reasons
    for (const Side& x : ra)
      for (const Side& y : rb) {
        x.rec->Derive();
        y.rec->Derive();
        TouchingBetweenBodyRecs(*x.rec, a.world, *y.rec, b.world, nearest, none,
                                nullptr, /*alreadyWithin=*/false, nullptr);
      }
    if (std::isfinite(nearest))
      out.gapMm = nearest;
  }
  SortTouchingPairs(out.pairs);
  return out;
}

PointFaceResult NamedFacesAtPoint(const FlatInstance& leaf,
                                  const glm::dvec3& atMm) {
  PointFaceResult out;
  if (leaf.part == nullptr) {
    out.why = "'" + leaf.path + "' has no loaded part";
    return out;
  }
  const glm::dvec3 localPt(glm::inverse(leaf.world) * glm::dvec4(atMm, 1.0));
  const gp_Pnt gpLocal(localPt.x, localPt.y, localPt.z);
  const Bnd_Box ptBox(gpLocal, gpLocal);
  const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(gpLocal).Vertex();
  const glm::dmat3 rot(leaf.world);

  struct BoxedFace {
    double boxDist = 0.0;
    int bodyIdx = -1;
    int faceIdx = -1;
    uint64_t createdBy = 0;
    std::string name;
    TopoDS_Face face;
  };
  std::vector<BoxedFace> allNamed;
  const auto& bodies = leaf.part->GetBodies();
  for (size_t bi = 0; bi < bodies.size(); bi++) {
    const Body& b = bodies[bi];
    if (b.reference || !b.shape.IsValid())
      continue;
    int faceIdx = 0;
    for (TopExp_Explorer e(b.shape.GetShape(), TopAbs_FACE); e.More();
         e.Next(), faceIdx++) {
      const auto it = b.elementMap.names.find(faceIdx);
      if (it == b.elementMap.names.end())
        continue;
      const TopoDS_Face face = TopoDS::Face(e.Current());
      Bnd_Box fbox;
      try {
        BRepBndLib::Add(face, fbox, false);
      } catch (const Standard_Failure&) {
        continue;
      }
      if (fbox.IsVoid())
        continue;
      const double bdist = fbox.Distance(ptBox);
      allNamed.push_back(BoxedFace{bdist, static_cast<int>(bi), faceIdx,
                                   b.createdBy, it->second, face});
      if (bdist > kJointTouchMm + 1e-6)
        continue;
      try {
        BRepExtrema_DistShapeShape where(vtx, face, Extrema_ExtFlag_MIN);
        if (!where.IsDone() || where.NbSolution() == 0)
          continue;
        const double d = where.Value();
        if (d > kJointTouchMm)
          continue;
        const auto localN = NormalAt(face, where.PointOnShape2(1));
        if (!localN)
          continue;
        glm::dvec3 worldN = rot * *localN;
        const double len = glm::length(worldN);
        if (len > 1e-12)
          worldN /= len;
        PointFaceCandidate cand;
        cand.face = ElementRef{b.createdBy, it->second};
        cand.normal = worldN;
        cand.distanceMm = d;
        cand.bodyIndex = static_cast<int>(bi);
        cand.faceIndex = faceIdx;
        out.candidates.push_back(std::move(cand));
      } catch (const Standard_Failure&) {
      }
    }
  }
  if (!out.candidates.empty()) {
    std::stable_sort(
        out.candidates.begin(), out.candidates.end(),
        [](const PointFaceCandidate& a, const PointFaceCandidate& b) {
          return a.distanceMm < b.distanceMm;
        });
    return out;
  }
  if (allNamed.empty()) {
    out.why = "'" + leaf.path + "' has no named faces";
    return out;
  }
  std::sort(allNamed.begin(), allNamed.end(),
            [](const BoxedFace& a, const BoxedFace& b) {
              return a.boxDist < b.boxDist;
            });
  double bestDist = std::numeric_limits<double>::infinity();
  for (const BoxedFace& bf : allNamed) {
    if (bf.boxDist >= bestDist)
      break;
    const auto d = ExactDistance(vtx, bf.face);
    if (d && *d < bestDist) {
      bestDist = *d;
      out.nearestFace = ElementRef{bf.createdBy, bf.name};
      out.nearestMm = *d;
    }
  }
  if (!out.nearestFace)
    out.why = "'" + leaf.path + "' has no measurable named face near the point";
  return out;
}

std::optional<glm::dvec3> FaceNormalNear(const FlatInstance& leaf,
                                         const ElementRef& faceRef,
                                         const glm::dvec3& atMm) {
  if (leaf.part == nullptr || !faceRef.IsSet())
    return std::nullopt;
  const DocFace df = ResolveDocFace(*leaf.part, faceRef, leaf.path);
  if (df.body == nullptr)
    return std::nullopt;
  const TopoDS_Shape fs = FaceShape(*df.body, df.face);
  if (fs.IsNull())
    return std::nullopt;
  const TopoDS_Face face = TopoDS::Face(fs);
  const glm::dvec3 localPt(glm::inverse(leaf.world) * glm::dvec4(atMm, 1.0));
  const TopoDS_Vertex vtx =
      BRepBuilderAPI_MakeVertex(gp_Pnt(localPt.x, localPt.y, localPt.z))
          .Vertex();
  try {
    BRepExtrema_DistShapeShape where(vtx, face, Extrema_ExtFlag_MIN);
    if (!where.IsDone() || where.NbSolution() == 0)
      return std::nullopt;
    const auto localN = NormalAt(face, where.PointOnShape2(1));
    if (!localN)
      return std::nullopt;
    glm::dvec3 worldN = glm::dmat3(leaf.world) * *localN;
    const double len = glm::length(worldN);
    return len > 1e-12 ? std::optional<glm::dvec3>(worldN / len) : std::nullopt;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

struct JoinInput {
  std::shared_ptr<Cache> cache;
  std::vector<LeafIn> leaves;
  std::vector<size_t> a, b;
  bool selfJoin = false;
  bool all = false;
  bool perBody = false;
};

std::shared_ptr<const JoinInput> PrepareJoin(
    const AssemblyDocument& top, const std::vector<FlatInstance>& leaves,
    const std::vector<LeafRef>& refsA, const std::vector<LeafRef>& refsB,
    bool all, bool perBody, std::shared_ptr<Cache> cache, bool copies) {
  auto in = std::make_shared<JoinInput>();
  in->cache = cache ? std::move(cache) : NewCache();
  in->selfJoin = refsB.empty();
  in->all = all;
  in->perBody = perBody;
  Cache& c = *in->cache;
  {
    std::lock_guard lock(c.mutex);
    c.generation++;
  }
  in->a = Resolve(refsA, leaves, top, "add_mate `a`");
  if (!in->selfJoin)
    in->b = Resolve(refsB, leaves, top, "add_mate `b`");

  std::vector<char> need(leaves.size(), 0);
  for (size_t i : in->a)
    need[i] = 1;
  for (size_t i : in->b)
    need[i] = 1;

  in->leaves.resize(leaves.size());
  for (size_t i = 0; i < leaves.size(); i++) {
    LeafIn& l = in->leaves[i];
    const FlatInstance& f = leaves[i];
    l.path = f.path;
    l.root = f.rootOccurrenceId;
    l.key = KeyOf(f);
    for (const FlatInstance::Level& lv : f.levels)
      l.levels.push_back({lv.occurrenceId, lv.assemblyId, lv.name});
    l.world = f.world;
    const bool isReference = f.part != nullptr && f.part->IsReference();
    l.node = f.visible && f.part != nullptr && !isReference;
    if (!need[i] || !l.node)
      continue;
    for (const Body& b : f.part->GetBodies())
      if (!b.reference && b.shape.IsValid())
        l.bodies.push_back(RecFor(c, b, copies));
  }
  Evict(c);
  std::erase_if(in->a, [&](size_t i) { return !in->leaves[i].node; });
  std::erase_if(in->b, [&](size_t i) { return !in->leaves[i].node; });
  return in;
}

JoinPlan RunJoin(const JoinInput& input, const std::atomic<bool>* cancel,
                 std::atomic<double>* fraction, size_t threads) {
  const size_t budget = threads > 0 ? threads : parallel::Workers();
  JoinInput in = input;
  DeriveLeaves(in.leaves, nullptr, cancel, budget);
  if (fraction != nullptr)
    fraction->store(0.15);

  JoinPlan plan;
  const bool selfJoin = in.selfJoin;
  std::vector<std::pair<size_t, size_t>> candidates;
  std::set<std::pair<size_t, size_t>> seenPairs;
  if (selfJoin) {
    for (size_t ia = 0; ia < in.a.size(); ia++)
      for (size_t ib = ia + 1; ib < in.a.size(); ib++) {
        const size_t la = in.a[ia], lb = in.a[ib];
        if (la != lb &&
            seenPairs.emplace(std::min(la, lb), std::max(la, lb)).second)
          candidates.emplace_back(la, lb);
      }
  } else {
    for (size_t la : in.a)
      for (size_t lb : in.b) {
        if (la == lb)
          continue;
        if (seenPairs.emplace(std::min(la, lb), std::max(la, lb)).second)
          candidates.emplace_back(la, lb);
      }
  }
  plan.work.pairs = candidates.size();

  // Stage 1: prune by leaf bounding boxes (same rule as Check).
  std::vector<std::pair<size_t, size_t>> boxNear;
  for (const auto& [la, lb] : candidates) {
    const LeafIn& a = in.leaves[la];
    const LeafIn& b = in.leaves[lb];
    if (!a.boxed || !b.boxed)
      continue;
    if (BoxGap(a.min, a.max, b.min, b.max) <= kJointTouchMm)
      boxNear.emplace_back(la, lb);
  }
  plan.work.afterBoxes = boxNear.size();
  if (cancel != nullptr && cancel->load())
    throw Cancelled();
  if (fraction != nullptr)
    fraction->store(0.25);

  // Stage 2: prune body pairs by body boxes and collision meshes' within.
  struct BodyPair {
    size_t ia = 0, ib = 0;
  };
  struct PairWork {
    std::vector<BodyPair> within;
    struct Hit {
      size_t bodyA = 0, bodyB = 0;
      Touching::Pair pair;
    };
    std::vector<Hit> hits;
    size_t exactPairs = 0;
    size_t reused = 0;
  };
  std::vector<PairWork> results(boxNear.size());
  std::atomic<bool> stop{false};
  std::atomic<size_t> doneCount{0};
  parallel::For(
      boxNear.size(),
      [&](size_t k) {
        if (stop.load() || (cancel != nullptr && cancel->load())) {
          stop.store(true);
          return;
        }
        ArmOccSignalHandlers();
        const auto [la, lb] = boxNear[k];
        const LeafIn& a = in.leaves[la];
        const LeafIn& b = in.leaves[lb];
        AtomicWork localWork;
        for (size_t ia = 0; ia < a.bodies.size(); ia++)
          for (size_t ib = 0; ib < b.bodies.size(); ib++) {
            if (BoxGap(a.boxes[ia].first, a.boxes[ia].second, b.boxes[ib].first,
                       b.boxes[ib].second) > kJointTouchMm)
              continue;
            bool fresh = false;
            const PairAnswer ans = PairWithCache(
                *in.cache, *a.bodies[ia], a.world, *b.bodies[ib], b.world,
                kJointTouchMm, /*distance=*/false, localWork, fresh);
            if (ans.within)
              results[k].within.push_back({ia, ib});
          }
        results[k].exactPairs += localWork.exactPairs.load();
        results[k].reused += localWork.reused.load();
        const size_t d = doneCount.fetch_add(1) + 1;
        if (fraction != nullptr && !boxNear.empty())
          fraction->store(0.25 + 0.30 * static_cast<double>(d) /
                                     static_cast<double>(boxNear.size()));
      },
      std::min(budget, cad::BooleanWorkers(budget)));
  if (cancel != nullptr && cancel->load())
    throw Cancelled();

  std::vector<size_t> withinIndices;
  for (size_t k = 0; k < boxNear.size(); k++)
    if (!results[k].within.empty())
      withinIndices.push_back(k);
  plan.work.afterWithin = withinIndices.size();

  // Stage 3: TouchingFaces on the surviving body pairs.
  doneCount.store(0);
  parallel::For(
      withinIndices.size(),
      [&](size_t wi) {
        if (stop.load() || (cancel != nullptr && cancel->load())) {
          stop.store(true);
          return;
        }
        ArmOccSignalHandlers();
        const size_t k = withinIndices[wi];
        const auto [la, lb] = boxNear[k];
        const LeafIn& a = in.leaves[la];
        const LeafIn& b = in.leaves[lb];
        PairWork& pw = results[k];
        for (const BodyPair& bp : pw.within) {
          double dummyNearest = kJointTouchMm;
          std::vector<Touching::Pair> pairs;
          TouchingBetweenBodyRecs(*a.bodies[bp.ia], a.world, *b.bodies[bp.ib],
                                  b.world, dummyNearest, pairs, &pw.exactPairs,
                                  /*alreadyWithin=*/true);
          for (Touching::Pair& pr : pairs)
            pw.hits.push_back({bp.ia, bp.ib, std::move(pr)});
        }
        const size_t d = doneCount.fetch_add(1) + 1;
        if (fraction != nullptr && !withinIndices.empty())
          fraction->store(0.55 + 0.30 * static_cast<double>(d) /
                                     static_cast<double>(withinIndices.size()));
      },
      std::min(budget, cad::BooleanWorkers(budget)));
  if (cancel != nullptr && cancel->load())
    throw Cancelled();

  // Aggregate touching pairs deterministically.
  std::vector<char> leafTouched(in.leaves.size(), 0);
  std::vector<std::vector<char>> bodyTouched(in.leaves.size());
  for (size_t i = 0; i < in.leaves.size(); i++)
    bodyTouched[i].assign(in.leaves[i].bodies.size(), 0);

  const auto samePlacementDoc = [&](size_t la, size_t lb, uint64_t& docId,
                                    std::string& placeName) {
    const auto& lvA = in.leaves[la].levels;
    const auto& lvB = in.leaves[lb].levels;
    size_t k = 0;
    while (k < lvA.size() && k < lvB.size() &&
           lvA[k].occurrenceId == lvB[k].occurrenceId) {
      docId = lvA[k].assemblyId;
      placeName = lvA[k].name;
      k++;
    }
  };

  const auto applyGroup = [&](size_t la, size_t lb,
                              std::vector<Touching::Pair> pairs) {
    SortTouchingPairs(pairs);
    if (pairs.empty())
      return;
    const LeafIn& a = in.leaves[la];
    const LeafIn& b = in.leaves[lb];
    if (in.all || pairs.size() == 1) {
      for (const Touching::Pair& pr : pairs)
        plan.mates.push_back({la, lb, a.path, b.path, a.key, b.key, pr});
    } else if (pairs[0].contactMm2 > 0.0 &&
               pairs[0].contactMm2 >= 4.0 * pairs[1].contactMm2) {
      plan.mates.push_back({la, lb, a.path, b.path, a.key, b.key, pairs[0]});
    } else {
      plan.alike.push_back({la, lb, a.path, b.path, std::move(pairs)});
    }
  };

  for (size_t k = 0; k < boxNear.size(); k++) {
    const PairWork& pw = results[k];
    plan.work.exactPairs += pw.exactPairs;
    plan.work.reused += pw.reused;
    plan.work.touchingPairs += pw.hits.size();
    if (pw.hits.empty())
      continue;
    const auto [la, lb] = boxNear[k];
    const LeafIn& a = in.leaves[la];
    const LeafIn& b = in.leaves[lb];
    leafTouched[la] = 1;
    if (selfJoin)
      leafTouched[lb] = 1;
    for (const auto& h : pw.hits) {
      bodyTouched[la][h.bodyA] = 1;
      if (selfJoin)
        bodyTouched[lb][h.bodyB] = 1;
    }
    if (a.root == b.root) {
      uint64_t docId = 0;
      std::string placeName;
      samePlacementDoc(la, lb, docId, placeName);
      plan.samePlacement.push_back(
          {la, lb, a.path, b.path, docId, std::move(placeName)});
      continue;
    }
    if (!in.perBody) {
      std::vector<Touching::Pair> pairs;
      pairs.reserve(pw.hits.size());
      for (const auto& h : pw.hits)
        pairs.push_back(h.pair);
      applyGroup(la, lb, std::move(pairs));
    } else {
      std::map<size_t, std::vector<Touching::Pair>> byBody;
      for (const auto& h : pw.hits)
        byBody[h.bodyA].push_back(h.pair);
      for (auto& [bodyA, pairs] : byBody)
        applyGroup(la, lb, std::move(pairs));
    }
  }

  // Compute `apart`: each leaf (or body, when perBody) of `a` that touched
  // nothing, with its nearest neighbour in `b` (or other leaves of `a` when b
  // omitted) and the exact gap.
  struct ApartTask {
    size_t leafA = 0;
    std::optional<size_t> bodyA;
  };
  std::vector<ApartTask> apartTasks;
  for (size_t la : in.a) {
    if (!in.perBody) {
      if (!leafTouched[la])
        apartTasks.push_back({la, std::nullopt});
    } else {
      for (size_t ia = 0; ia < in.leaves[la].bodies.size(); ia++)
        if (!bodyTouched[la][ia])
          apartTasks.push_back({la, ia});
    }
  }
  const std::vector<size_t>& targets = selfJoin ? in.a : in.b;
  std::vector<JoinPlanApart> apartOut(apartTasks.size());
  std::vector<size_t> apartExact(apartTasks.size(), 0);
  parallel::For(
      apartTasks.size(),
      [&](size_t k) {
        if (stop.load() || (cancel != nullptr && cancel->load())) {
          stop.store(true);
          return;
        }
        ArmOccSignalHandlers();
        const ApartTask& task = apartTasks[k];
        const LeafIn& la = in.leaves[task.leafA];
        JoinPlanApart row;
        row.leafA = task.leafA;
        row.path = la.path;
        if (task.bodyA) {
          row.body = la.bodies[*task.bodyA]->body.name;
          row.bodyFeatureId = la.bodies[*task.bodyA]->body.createdBy;
        }
        // Sort target leaves by box gap to this leaf/body.
        std::vector<std::pair<double, size_t>> nearby;
        for (size_t lbIdx : targets) {
          if (lbIdx == task.leafA)
            continue;
          const LeafIn& lb = in.leaves[lbIdx];
          if (!lb.boxed)
            continue;
          double g = std::numeric_limits<double>::infinity();
          if (task.bodyA) {
            const auto& [alo, ahi] = la.boxes[*task.bodyA];
            g = BoxGap(alo, ahi, lb.min, lb.max);
          } else if (la.boxed) {
            g = BoxGap(la.min, la.max, lb.min, lb.max);
          }
          if (std::isfinite(g))
            nearby.emplace_back(g, lbIdx);
        }
        std::sort(nearby.begin(), nearby.end());
        double best = std::numeric_limits<double>::infinity();
        std::optional<size_t> nearestLb;
        for (const auto& [boxGap, lbIdx] : nearby) {
          if (boxGap >= best)
            break;
          const LeafIn& lb = in.leaves[lbIdx];
          std::vector<std::tuple<double, size_t, size_t>> bpairs;
          const size_t iaStart = task.bodyA ? *task.bodyA : 0;
          const size_t iaEnd = task.bodyA ? *task.bodyA + 1 : la.bodies.size();
          for (size_t ia = iaStart; ia < iaEnd; ia++)
            for (size_t ib = 0; ib < lb.bodies.size(); ib++) {
              const double bg = BoxGap(la.boxes[ia].first, la.boxes[ia].second,
                                       lb.boxes[ib].first, lb.boxes[ib].second);
              if (bg < best)
                bpairs.emplace_back(bg, ia, ib);
            }
          std::sort(bpairs.begin(), bpairs.end());
          for (const auto& [bg, ia, ib] : bpairs) {
            if (bg >= best)
              break;
            const double d =
                ExactBodyGap(*la.bodies[ia], la.world, *lb.bodies[ib], lb.world,
                             best, apartExact[k]);
            if (d < best) {
              best = d;
              nearestLb = lbIdx;
            }
          }
        }
        if (nearestLb) {
          row.nearestLeaf = *nearestLb;
          row.nearestPath = in.leaves[*nearestLb].path;
          row.gapMm = best;
        }
        apartOut[k] = std::move(row);
      },
      std::min(budget, cad::BooleanWorkers(budget)));
  if (cancel != nullptr && cancel->load())
    throw Cancelled();
  for (size_t k = 0; k < apartTasks.size(); k++) {
    plan.work.exactPairs += apartExact[k];
    plan.apart.push_back(std::move(apartOut[k]));
  }
  if (fraction != nullptr)
    fraction->store(1.0);
  return plan;
}

JoinPlan PlanJoinSets(const AssemblyDocument& top,
                      const std::vector<FlatInstance>& leaves,
                      const std::vector<LeafRef>& a,
                      const std::vector<LeafRef>& b, bool all, bool perBody,
                      std::shared_ptr<Cache> cache, size_t threads) {
  const std::shared_ptr<const JoinInput> in =
      PrepareJoin(top, leaves, a, b, all, perBody, std::move(cache),
                  /*copies=*/false);
  return RunJoin(*in, nullptr, nullptr, threads);
}

std::vector<std::vector<size_t>>
Weldments(const AssemblyDocument& top, const std::vector<FlatInstance>& leaves,
          const assembly::AssemblyResolver& asmById) {
  std::map<IdPath, size_t> leafByPath;
  for (size_t i = 0; i < leaves.size(); i++)
    if (leaves[i].visible && leaves[i].part != nullptr)
      leafByPath[KeyOf(leaves[i])] = i;
  std::vector<DocVisit> docs;
  std::map<IdPath, bool> fixedAll;
  Walk(top, {}, 0, true, true, asmById, 0, docs, fixedAll);
  UnionFind uf(leaves.size());
  std::set<size_t> joined;
  for (const DocVisit& v : docs)
    for (const Mate& j : v.doc->GetMates()) {
      if (!j.joint || !JointFuses(j.joint->kind) || MateSuppressedHere(v, j.id))
        continue;
      const auto a = leafByPath.find(SidePath(v.prefix, j.a));
      const auto b = leafByPath.find(SidePath(v.prefix, j.b));
      if (a == leafByPath.end() || b == leafByPath.end() ||
          a->second == b->second)
        continue;
      const FaceGap g = GapBetween(leaves[a->second], j.a.anchor.face,
                                   leaves[b->second], j.b.anchor.face);
      if (!g.mm || *g.mm > kJointTouchMm)
        continue;
      uf.Join(a->second, b->second);
      joined.insert(a->second);
      joined.insert(b->second);
    }
  std::map<size_t, size_t> index;
  std::vector<std::vector<size_t>> out;
  for (size_t i : joined) {
    const auto [it, fresh] = index.try_emplace(uf.Find(i), out.size());
    if (fresh)
      out.emplace_back();
    out[it->second].push_back(i);
  }
  return out;
}

} // namespace attach
