// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Attachment.h"

#include "common/Logger.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/features/BearingFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/io/Serialization.h" // JointKindToString
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"

#include <BRepBndLib.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>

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

// The leaves' matter and where it is: bodies without the reference ghosts,
// world boxes, and an exact distance between two leaves, cached.
class Geometry {
public:
  explicit Geometry(const std::vector<FlatInstance>& leaves)
      : m_leaves(leaves), m_min(leaves.size()), m_max(leaves.size()),
        m_boxed(leaves.size(), false) {
    for (size_t i = 0; i < leaves.size(); i++)
      if (leaves[i].part != nullptr)
        m_boxed[i] = Measure::WorldBounds(Bodies(i), leaves[i].world, m_min[i],
                                          m_max[i]);
  }

  const std::vector<Body>& Bodies(size_t i) {
    const Document* d = m_leaves[i].part;
    static const std::vector<Body> kNone;
    if (d == nullptr)
      return kNone;
    const std::vector<Body>& all = d->GetBodies();
    if (std::none_of(all.begin(), all.end(),
                     [](const Body& b) { return b.reference; }))
      return all;
    auto it = m_matter.find(d);
    if (it == m_matter.end()) {
      std::vector<Body> kept;
      for (const Body& b : all)
        if (!b.reference)
          kept.push_back(b);
      it = m_matter.emplace(d, std::move(kept)).first;
    }
    return it->second;
  }

  bool Boxed(size_t i) const { return m_boxed[i]; }
  const glm::dvec3& Min(size_t i) const { return m_min[i]; }
  const glm::dvec3& Max(size_t i) const { return m_max[i]; }

  // A lower bound on the distance between the two leaves: their boxes' gap.
  double BoxGap(size_t a, size_t b) const {
    if (!m_boxed[a] || !m_boxed[b])
      return std::numeric_limits<double>::infinity();
    double s = 0.0;
    for (int k = 0; k < 3; k++) {
      const double g =
          std::max({m_min[a][k] - m_max[b][k], m_min[b][k] - m_max[a][k], 0.0});
      s += g * g;
    }
    return std::sqrt(s);
  }

  // The exact distance between the two leaves' matter, 0 when they touch
  // or overlap. Infinity when either has nothing to measure.
  // The distance between the two leaves' matter, 0 when they touch or
  // overlap; infinity when either has nothing to measure. Exact (B-Rep
  // extrema) wherever it could be `exactWithin` or less; beyond that, to the
  // tessellations (+- their deflections), which is all a "nearest, 12 mm
  // away" needs and a fraction of the cost: extrema between a wheel and a
  // rod end 20 mm apart took seconds a pair on a car. Body against body,
  // nearest boxes first, stopping once no box can beat the best.
  double Distance(size_t a, size_t b, double exactWithin) {
    if (!m_boxed[a] || !m_boxed[b])
      return std::numeric_limits<double>::infinity();
    const auto key =
        std::make_tuple(std::min(a, b), std::max(a, b), exactWithin);
    if (const auto it = m_dist.find(key); it != m_dist.end())
      return it->second;
    const std::vector<Placed>& pa = PlacedOf(a);
    const std::vector<Placed>& pb = PlacedOf(b);
    std::vector<std::tuple<double, size_t, size_t>> pairs;
    for (size_t i = 0; i < pa.size(); i++)
      for (size_t j = 0; j < pb.size(); j++)
        pairs.emplace_back(BoxGap(pa[i].min, pa[i].max, pb[j].min, pb[j].max),
                           i, j);
    std::sort(pairs.begin(), pairs.end());
    double best = std::numeric_limits<double>::infinity();
    for (const auto& [gap, i, j] : pairs) {
      if (gap >= best || best <= 1e-9)
        break;
      const collide::Gap g =
          collide::Nearest(pa[i].body->shape, m_leaves[a].world,
                           pb[j].body->shape, m_leaves[b].world, 2.0);
      if (g.known) {
        const double lower = std::max(0.0, g.distance - g.tolerance);
        if (lower >= best)
          continue;
        // exactWithin < 0 asks for no extrema at all: what the report
        // says a floating part touches and how far its neighbour is, to
        // the tessellations, as their lower bound.
        if (exactWithin < 0.0) {
          best = std::min(best, lower);
          continue;
        }
        if (lower > exactWithin) {
          best = std::min(best, g.distance);
          continue;
        }
      }
      try {
        BRepExtrema_DistShapeShape d(pa[i].shape, pb[j].shape,
                                     Extrema_ExtFlag_MIN);
        if (d.IsDone() && d.NbSolution() > 0)
          best = std::min(best, d.Value());
      } catch (const Standard_Failure&) {
      }
    }
    m_dist[key] = best;
    return best;
  }

  // Whether the segment p0..p1 (world) comes within `r` of the body's
  // oriented box: a space frame's tubes are one leaf whose axis-aligned box
  // is the whole car, and a ray traversal of every tube for every screw was
  // most of a car's check. The box is the body's own, in its part's frame,
  // built once.
  bool SegmentNear(size_t leaf, const Body& body, const glm::dvec3& p0,
                   const glm::dvec3& p1, double r) {
    auto it = m_obb.find(&body);
    if (it == m_obb.end()) {
      Bnd_OBB box;
      try {
        if (!body.shape.GetShape().IsNull())
          BRepBndLib::AddOBB(body.shape.GetShape(), box,
                             /*theIsTriangulationUsed=*/false);
      } catch (const Standard_Failure&) {
        box = Bnd_OBB();
      }
      it = m_obb.emplace(&body, box).first;
    }
    const Bnd_OBB& box = it->second;
    if (box.IsVoid())
      return true; // nothing to judge by: keep it
    const glm::dmat4 toLocal = glm::inverse(m_leaves[leaf].world);
    const glm::dvec3 a(toLocal * glm::dvec4(p0, 1.0));
    const glm::dvec3 b(toLocal * glm::dvec4(p1, 1.0));
    const gp_XYZ c = box.Center();
    const gp_XYZ axes[3] = {box.XDirection(), box.YDirection(),
                            box.ZDirection()};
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

  // Each body of a leaf placed in the world, with its box.
  struct Placed {
    const Body* body = nullptr;
    TopoDS_Shape shape;
    glm::dvec3 min{0.0}, max{0.0};
  };
  const std::vector<Placed>& PlacedOf(size_t leaf) {
    auto it = m_placed.find(leaf);
    if (it != m_placed.end())
      return it->second;
    std::vector<Placed> out;
    const glm::dmat4& m = m_leaves[leaf].world;
    const glm::dquat q = glm::normalize(glm::quat_cast(glm::dmat3(m)));
    gp_Trsf t;
    t.SetRotation(gp_Quaternion(q.x, q.y, q.z, q.w));
    t.SetTranslationPart(gp_Vec(m[3][0], m[3][1], m[3][2]));
    const TopLoc_Location loc(t);
    for (const Body& b : Bodies(leaf)) {
      if (b.shape.GetShape().IsNull())
        continue;
      Placed p;
      p.body = &b;
      try {
        p.shape = b.shape.GetShape().Moved(loc);
        Bnd_Box box;
        BRepBndLib::Add(p.shape, box);
        if (box.IsVoid())
          continue;
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        p.min = {x0, y0, z0};
        p.max = {x1, y1, z1};
      } catch (const Standard_Failure&) {
        continue;
      }
      out.push_back(std::move(p));
    }
    return m_placed.emplace(leaf, std::move(out)).first->second;
  }

  static double BoxGap(const glm::dvec3& amin, const glm::dvec3& amax,
                       const glm::dvec3& bmin, const glm::dvec3& bmax) {
    double s = 0.0;
    for (int k = 0; k < 3; k++) {
      const double g = std::max({amin[k] - bmax[k], bmin[k] - amax[k], 0.0});
      s += g * g;
    }
    return std::sqrt(s);
  }

  // Within `limit` of each other, by the boxes first.
  bool Within(size_t a, size_t b, double limit) {
    if (BoxGap(a, b) > limit)
      return false;
    // No two bodies' boxes that near: not within, without an extrema.
    bool close = false;
    for (const Placed& x : PlacedOf(a))
      for (const Placed& y : PlacedOf(b))
        close = close || BoxGap(x.min, x.max, y.min, y.max) <= limit;
    return close && Distance(a, b, limit) <= limit;
  }

private:
  const std::vector<FlatInstance>& m_leaves;
  std::vector<glm::dvec3> m_min, m_max;
  std::vector<bool> m_boxed;
  std::map<const Document*, std::vector<Body>> m_matter;
  std::map<std::tuple<size_t, size_t, double>, double> m_dist;
  std::map<const Body*, Bnd_OBB> m_obb;
  std::map<size_t, std::vector<Placed>> m_placed;
};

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
      const bool hit = r.occurrence != 0
                           ? leaves[i].rootOccurrenceId == r.occurrence
                           : leaves[i].path == r.path ||
                                 leaves[i].path.starts_with(r.path + "/");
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

} // namespace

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
  for (const auto& [inst, face] : {std::pair{&a, &faceA}, {&b, &faceB}})
    if (!Measure::Describe(inst->part->GetBodies(), *face)) {
      g.why =
          "face " + Quote(face->name) + " is no longer on " + Quote(inst->path);
      return g;
    }
  const std::optional<Measure::DistanceResult> d = Measure::DistanceDetailed(
      a.part->GetBodies(), faceA, a.world, b.part->GetBodies(), faceB, b.world);
  if (!d) {
    g.why = "the distance between the faces could not be measured";
    return g;
  }
  g.mm = d->distance;
  return g;
}

FaceGap JointGap(const Joint& joint, const std::vector<FlatInstance>& leaves) {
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

Report Check(const AssemblyDocument& top,
             const std::vector<FlatInstance>& leaves,
             const assembly::AssemblyResolver& asmById,
             const std::vector<LeafRef>& groundRefs,
             const std::vector<LeafRef>& only) {
  Report rep;
  const size_t n = leaves.size();
  rep.paths.resize(n);
  rep.roots.resize(n);
  rep.roles.resize(n);
  std::map<IdPath, size_t> leafByPath;
  std::vector<bool> visible(n, false);
  for (size_t i = 0; i < n; i++) {
    rep.paths[i] = leaves[i].path;
    rep.roots[i] = leaves[i].rootOccurrenceId;
    rep.roles[i] = RoleOf(leaves[i].part);
    leafByPath[KeyOf(leaves[i])] = i;
    visible[i] = leaves[i].visible && leaves[i].part != nullptr;
    if (visible[i])
      rep.leaves.push_back(i);
    else
      rep.hidden++;
  }
  const auto leafAt = [&](const IdPath& p) -> std::optional<size_t> {
    const auto it = leafByPath.find(p);
    if (it == leafByPath.end() || !visible[it->second])
      return std::nullopt;
    return it->second;
  };

  std::vector<DocVisit> docs;
  std::map<IdPath, bool> fixedAll;
  Walk(top, {}, 0, true, true, asmById, 0, docs, fixedAll);

  // Where a big assembly's check spends its time: one line in the log.
  auto mark = std::chrono::steady_clock::now();
  std::string last = "setup", times;
  const auto stage = [&](const char* next) {
    const auto now = std::chrono::steady_clock::now();
    times += std::format("{}{} {:.1f} s", times.empty() ? "" : ", ", last,
                         std::chrono::duration<double>(now - mark).count());
    mark = now;
    last = next;
    if (last == std::string("done"))
      LOG_INFO("check_attachment over {} leaves: {}", n, times);
  };
  Geometry geo(leaves);
  UnionFind uf(n);
  const auto credit = [&](size_t a, size_t b, std::string kind,
                          std::string via) {
    rep.edges.push_back({a, b, std::move(kind), std::move(via)});
    uf.Join(a, b);
  };

  stage("joints");
  // Joints: their faces touch, or they do not hold.
  for (const DocVisit& v : docs)
    for (const Joint& j : v.doc->GetJoints()) {
      const std::string kind = DocumentIO::JointKindToString(j.kind);
      const std::string name = j.name.empty() ? kind : j.name;
      const std::optional<size_t> la = leafAt(SidePath(v.prefix, j.a));
      const std::optional<size_t> lb = leafAt(SidePath(v.prefix, j.b));
      if (!la || !lb) {
        rep.refused.push_back(
            {kind, name, j.id,
             std::string("side ") + (!la ? "a" : "b") +
                 " names no visible part (its occurrence is gone or hidden)",
             std::nullopt});
        continue;
      }
      const FaceGap g = GapBetween(leaves[*la], j.a.anchor.face, leaves[*lb],
                                   j.b.anchor.face);
      if (!g.mm) {
        rep.refused.push_back({kind, name, j.id, g.why, std::nullopt});
        continue;
      }
      if (*g.mm > kJointTouchMm) {
        rep.refused.push_back({kind, name, j.id,
                               "its faces on " + Quote(leaves[*la].path) +
                                   " and " + Quote(leaves[*lb].path) + " are " +
                                   Mm(*g.mm) + " apart (a joint holds within " +
                                   Mm(kJointTouchMm) + ")",
                               *g.mm});
        continue;
      }
      credit(*la, *lb, kind, name);
    }

  stage("screws");
  // Screws: what the shank passes through or into, from under the head to
  // its length, holds -- nut and washers included.
  for (size_t i = 0; i < n; i++) {
    if (!visible[i] || rep.roles[i] != Role::Screw)
      continue;
    const FastenerFeature* screw = SoleFastenerOf(leaves[i].part);
    const std::optional<double> nominal = parts::NominalDiameter(screw->size);
    const double length = screw->length.value;
    const std::string name = leaves[i].path;
    if (!nominal || length <= 0.0) {
      rep.refused.push_back({"fastener", name, 0,
                             "its size or length cannot be read, so what it "
                             "passes through is not known",
                             std::nullopt});
      continue;
    }
    const std::optional<double> bore =
        parts::WidestClearance(screw->size, nullptr);
    const double probe = bore ? *bore * 0.5 : *nominal * 0.5;
    const glm::dvec3 origin(leaves[i].world * glm::dvec4(0, 0, 0, 1));
    const glm::dvec3 axis =
        glm::normalize(glm::dvec3(leaves[i].world * glm::dvec4(0, 0, 1, 0)));
    const double reach = length + kNearSearchMm;
    const glm::dvec3 end = origin + axis * reach;
    const glm::dvec3 lo = glm::min(origin, end) - glm::dvec3(probe + 1.0);
    const glm::dvec3 hi = glm::max(origin, end) + glm::dvec3(probe + 1.0);
    std::vector<parts::PlacedBody> others;
    for (size_t j = 0; j < n; j++) {
      if (j == i || !visible[j] || !geo.Boxed(j))
        continue;
      bool apart = false;
      for (int k = 0; k < 3; k++)
        apart = apart || geo.Min(j)[k] > hi[k] || geo.Max(j)[k] < lo[k];
      if (apart)
        continue;
      for (const Body& b : geo.Bodies(j)) {
        if (!geo.SegmentNear(j, b, origin, end, probe + 1.0))
          continue;
        parts::PlacedBody pb;
        pb.body = &b;
        pb.world = leaves[j].world;
        pb.part = leaves[j].path;
        pb.occurrence = j;
        others.push_back(pb);
      }
    }
    const std::vector<parts::StackSegment> stack =
        parts::TraverseAxis(others, origin, axis, probe, reach);
    std::vector<size_t> joined;
    for (const parts::StackSegment& s : stack)
      if (s.enter < length - 1e-3 &&
          std::find(joined.begin(), joined.end(), s.occurrence) == joined.end())
        joined.push_back(static_cast<size_t>(s.occurrence));
    std::vector<std::string> held;
    for (size_t j : joined) {
      credit(i, j, "fastener", name);
      if (!Hardware(rep.roles[j]))
        held.push_back(leaves[j].path);
    }
    if (held.size() >= 2)
      continue;
    // It holds nothing to anything: say what it reaches, and what lies past
    // its end on its axis.
    std::string why = held.empty()
                          ? std::string("its shank passes through no part")
                          : "its shank reaches only " + Quote(held.front());
    std::optional<double> gap;
    for (const parts::StackSegment& s : stack) {
      const size_t j = static_cast<size_t>(s.occurrence);
      if (s.enter < length - 1e-3 || Hardware(rep.roles[j]) ||
          std::find(joined.begin(), joined.end(), j) != joined.end())
        continue;
      gap = s.enter - length;
      why += "; " + Quote(leaves[j].path) + " is " + Mm(*gap) + " past its end";
      break;
    }
    if (!gap)
      why += "; nothing else is on its axis within " + Mm(kNearSearchMm) +
             " past its end";
    rep.refused.push_back({"fastener", name, 0, why, gap});
  }

  stage("seats");
  // Seats: a bearing, a rod end or a ball holds what it touches.
  for (size_t i = 0; i < n; i++) {
    if (!visible[i] || rep.roles[i] != Role::Seat)
      continue;
    for (size_t j = 0; j < n; j++)
      if (j != i && visible[j] && geo.Within(i, j, kSeatTouchMm) &&
          !(rep.roles[j] == Role::Seat && j < i)) // each seat pair once
        credit(i, j, "seat", leaves[i].path);
  }

  stage("mates");
  // Mates: a kinematic one through a seat part holds; every mate is listed
  // against the parts it names, for the report.
  std::map<size_t, std::map<std::string, int>> matesOf;
  for (const DocVisit& v : docs)
    for (const Mate& m : v.doc->GetMates()) {
      if (MateSuppressedHere(v, m.id))
        continue;
      const std::optional<size_t> la = leafAt(SidePath(v.prefix, m.a));
      const std::optional<size_t> lb = leafAt(SidePath(v.prefix, m.b));
      if (la)
        matesOf[*la][MateKindName(m.type)]++;
      if (lb)
        matesOf[*lb][MateKindName(m.type)]++;
      if (!la || !lb || *la == *lb || !Kinematic(m.type))
        continue;
      if (rep.roles[*la] != Role::Seat && rep.roles[*lb] != Role::Seat)
        continue;
      const std::string name = m.name.empty() ? "mate" : m.name;
      if (geo.Within(*la, *lb, kSeatMateMm)) {
        credit(*la, *lb, "mate", name);
        continue;
      }
      const double d = geo.Distance(*la, *lb, kSeatMateMm);
      rep.refused.push_back(
          {"mate", name, m.id,
           std::string(MateKindName(m.type)) +
               " mate through the seat: " + Quote(leaves[*la].path) + " and " +
               Quote(leaves[*lb].path) + " are " + Mm(d) +
               " apart (it holds within " + Mm(kSeatMateMm) + ")",
           d});
    }

  stage("ground");
  // Ground.
  if (!groundRefs.empty()) {
    for (size_t g : Resolve(groundRefs, leaves, top, "ground"))
      if (visible[g])
        rep.ground.push_back(g);
  } else {
    for (size_t i : rep.leaves)
      if (const auto it = fixedAll.find(KeyOf(leaves[i]));
          it != fixedAll.end() && it->second)
        rep.ground.push_back(i);
    if (rep.ground.empty())
      throw std::runtime_error(
          "nothing is fixed here, so there is no ground to hold anything to: "
          "name it (ground: [the frame's occurrence id, or a path of names "
          "like \"Frame/Main hoop\"])");
    std::vector<std::vector<size_t>> pieces;
    std::map<size_t, size_t> pieceOf;
    for (size_t g : rep.ground) {
      const size_t root = uf.Find(g);
      const auto [it, fresh] = pieceOf.try_emplace(root, pieces.size());
      if (fresh)
        pieces.emplace_back();
      pieces[it->second].push_back(g);
    }
    if (pieces.size() > 1) {
      std::sort(pieces.begin(), pieces.end(), [](const auto& a, const auto& b) {
        return a.size() > b.size();
      });
      std::string list;
      for (size_t k = 0; k < pieces.size() && k < 6; k++) {
        list += (k ? "; " : "") + Quote(leaves[pieces[k].front()].path);
        if (pieces[k].size() > 1)
          list += " with " + std::to_string(pieces[k].size() - 1) + " more";
      }
      if (pieces.size() > 6)
        list += "; and " + std::to_string(pieces.size() - 6) + " more";
      throw std::runtime_error(
          std::to_string(rep.ground.size()) + " fixed parts fall into " +
          std::to_string(pieces.size()) + " pieces nothing holds together (" +
          list +
          "). Fixed anchors a part for the solve; it does not say what holds "
          "it. Name the ground: ground: [an occurrence id, or a path of "
          "names like \"Frame/Main hoop\"]");
    }
  }
  std::set<size_t> groundRoots;
  for (size_t g : rep.ground)
    groundRoots.insert(uf.Find(g));

  // What must reach it.
  std::vector<size_t> must =
      only.empty() ? rep.leaves : Resolve(only, leaves, top, "occurrences");
  std::map<size_t, size_t> pieceIndex;
  for (size_t i : must) {
    if (!visible[i])
      continue;
    rep.checked++;
    const size_t root = uf.Find(i);
    if (groundRoots.contains(root))
      continue;
    const auto [it, fresh] = pieceIndex.try_emplace(root, rep.floating.size());
    if (fresh)
      rep.floating.emplace_back();
    rep.floating[it->second].push_back(i);
  }

  stage("has");
  // What each floating part has instead.
  for (const std::vector<size_t>& piece : rep.floating)
    for (size_t i : piece) {
      Has h;
      if (const auto it = matesOf.find(i); it != matesOf.end())
        h.mates = it->second;
      const size_t mine = uf.Find(i);
      std::vector<std::pair<double, size_t>> nearby;
      for (size_t j : rep.leaves)
        if (j != i && uf.Find(j) != mine) {
          const double g = geo.BoxGap(i, j);
          if (g <= kNearSearchMm)
            nearby.push_back({g, j});
        }
      std::sort(nearby.begin(), nearby.end());
      double best = std::numeric_limits<double>::infinity();
      for (const auto& [boxGap, j] : nearby) {
        if (boxGap > best && boxGap > kTouchMm)
          break; // nothing further down can be nearer
        const double d = geo.Distance(i, j, -1.0);
        if (d <= kTouchMm)
          h.touching.push_back(j);
        if (d < best) {
          best = d;
          h.nearest = j;
        }
      }
      if (h.nearest)
        h.nearestMm = best;
      rep.has[i] = std::move(h);
    }

  stage("lines");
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
      if (groundRoots.contains(uf.Find(j)))
        touching.insert(touching.begin(), leaves[j].path);
      else
        touching.push_back(leaves[j].path);
    std::string s = Quote(leaves[i].path) + ": ";
    if (!touching.empty())
      s += "touches " + NameList(touching);
    else if (h.nearest)
      s += "touches nothing; nearest " + Quote(leaves[*h.nearest].path) + " " +
           "about " + Mm(h.nearestMm) + " away";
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
        parts.push_back(leaves[i].path);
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
      (groundRoots.contains(uf.Find(j)) ? groundTouching : touching)
          .push_back(leaves[j].path);
    if (!groundTouching.empty())
      s += "; touches held " + NameList(groundTouching);
    if (!touching.empty())
      s += std::string(groundTouching.empty() ? "; touches " : "; and ") +
           NameList(touching);
    else if (nearest)
      s += "; nearest " + Quote(leaves[*nearest].path) + " about " +
           Mm(nearestMm) + " away";
    if (!mates.empty())
      s += "; mated (" + mateText(mates) + ")";
    rep.pieceLines.push_back(std::move(s));
  }
  stage("done");
  return rep;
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
    for (const Joint& j : v.doc->GetJoints()) {
      if (!JointFuses(j.kind))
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
