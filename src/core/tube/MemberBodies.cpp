// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/tube/MemberBodies.h"

#include "core/Angles.h"
#include "core/AxisRef.h"
#include "core/Document.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumPlaneFeature.h" // ResolveParentPlane
#include "core/features/DerivedFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SplitFeature.h"
#include "core/features/TemplateFeature.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_TShape.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <set>

namespace tube {
namespace {

// A copy's placement: p -> m p + t, `m` a rotation or a reflection.
struct Placement {
  glm::dmat3 m{1.0};
  glm::dvec3 t{0.0};
  glm::dvec3 At(const glm::dvec3& p) const { return m * p + t; }
  // This after `first`.
  Placement After(const Placement& first) const {
    return {m * first.m, m * first.t + t};
  }
};

// Where a body may hold its Pipe's tube, read from the history alone.
struct Candidate {
  const PipeFeature* pipe = nullptr;
  const CurveFeature* curve = nullptr;
  Placement place;
  std::vector<uint64_t> through; // TubeLength::through
  uint64_t splitBy = 0;          // a Split it was cut by on the way
  // A Boolean made the body, and may have taken the tube away.
  bool byBoolean = false;
};

std::string Named(const Document& doc, uint64_t id) {
  const Feature* f = doc.FindFeatureById(id);
  return f == nullptr ? "feature " + std::to_string(id)
                      : f->TypeName() + " '" + f->GetName() + "' (" +
                            std::to_string(id) + ")";
}

// The history read forward: what the bodies a feature creates are copies of.
class History {
public:
  explicit History(const Document& doc) : m_doc(doc) {}

  // Every placement of a Pipe's tube that a body created by `id` can hold
  // once the features before `upto` have run. Which of them one body does
  // hold is its metal's to say (InMetal): a pattern's bodies share one
  // creator, and a mirror's reflection is fused into its seed when they
  // touch.
  std::vector<Candidate> MadeBy(uint64_t id, size_t upto) const {
    std::vector<Candidate> out;
    size_t at = 0;
    const Feature* f = m_doc.FindFeatureById(id, &at);
    if (f == nullptr || at >= upto || m_doc.EffectiveSuppressed(at))
      return out;
    const auto add = [&](std::vector<Candidate> more) {
      out.insert(out.end(), std::make_move_iterator(more.begin()),
                 std::make_move_iterator(more.end()));
    };
    if (const auto* pipe = dynamic_cast<const PipeFeature*>(f)) {
      add(Own(pipe));
    } else if (const auto* p = dynamic_cast<const PatternFeature*>(f)) {
      for (const uint64_t seed : SeedsOf(*p, at))
        add(Copies(*p, at, MadeBy(seed, at), true));
    } else if (const auto* s = dynamic_cast<const SplitFeature*>(f)) {
      add(MadeBy(s->bodyId, at));
      for (Candidate& c : out)
        c.splitBy = id;
    } else if (const auto* b = dynamic_cast<const BooleanFeature*>(f)) {
      add(MadeBy(b->targetId, at));
      add(MadeBy(b->toolId, at));
      for (Candidate& c : out)
        c.byBoolean = true;
    }
    if (out.empty())
      return out;
    // What later features fuse into such a body: its own reflection, and a
    // Pipe (or a pattern of one) that adds to it.
    for (size_t j = at + 1; j < std::min(upto, m_doc.FeatureCount()); j++) {
      const Feature* g = m_doc.GetFeature(j);
      if (m_doc.EffectiveSuppressed(j))
        continue;
      if (const auto* pipe = dynamic_cast<const PipeFeature*>(g)) {
        if (pipe->mode == ExtrudeMode::Add)
          add(Own(pipe));
        continue;
      }
      const auto* p = dynamic_cast<const PatternFeature*>(g);
      if (p == nullptr)
        continue;
      if (p->kind == PatternKind::Mirror) {
        const std::vector<uint64_t> seeds = SeedsOf(*p, j);
        if (std::find(seeds.begin(), seeds.end(), id) != seeds.end())
          add(Copies(*p, j, out, false));
      }
      if (const auto* tool = dynamic_cast<const PipeFeature*>(
              m_doc.FindFeatureById(p->sourceId));
          tool != nullptr && tool->mode == ExtrudeMode::Add)
        add(Copies(*p, j, Own(tool), false));
    }
    return out;
  }

  std::vector<Candidate> Of(const Body& body) const {
    const size_t all = m_doc.FeatureCount();
    // A mirror's reflection names the one seed it is of.
    size_t at = 0;
    const auto* p = dynamic_cast<const PatternFeature*>(
        m_doc.FindFeatureById(body.createdBy, &at));
    if (p == nullptr || body.mirrorOf == 0)
      return MadeBy(body.createdBy, all);
    std::vector<Candidate> out =
        Copies(*p, at, MadeBy(body.mirrorOf, at), false);
    for (size_t j = at + 1; j < all; j++) {
      const auto* g = dynamic_cast<const PatternFeature*>(m_doc.GetFeature(j));
      if (g == nullptr || g->kind != PatternKind::Mirror ||
          m_doc.EffectiveSuppressed(j))
        continue;
      const std::vector<uint64_t> seeds = SeedsOf(*g, j);
      if (std::find(seeds.begin(), seeds.end(), body.createdBy) == seeds.end())
        continue;
      std::vector<Candidate> more = Copies(*g, j, out, false);
      out.insert(out.end(), more.begin(), more.end());
    }
    return out;
  }

private:
  std::vector<Candidate> Own(const PipeFeature* pipe) const {
    const auto* curve =
        dynamic_cast<const CurveFeature*>(m_doc.FindFeatureById(pipe->pathId));
    // A tube on a sketch or a spline has no former to quote.
    if (curve == nullptr || curve->kind != Curve3DKind::BentPath)
      return {};
    Candidate c;
    c.pipe = pipe;
    c.curve = curve;
    c.through = {pipe->GetId()};
    return {c};
  }

  std::vector<uint64_t> SeedsOf(const PatternFeature& p, size_t at) const {
    if (p.kind != PatternKind::Mirror)
      return {p.sourceId};
    if (!p.allBodies)
      return p.sources.empty() ? std::vector<uint64_t>{p.sourceId} : p.sources;
    std::vector<uint64_t> out;
    for (size_t i = 0; i < at; i++)
      out.push_back(m_doc.GetFeature(i)->GetId());
    return out;
  }

  // `of` as pattern `p` copies it: the reflection, or every instance (the
  // seed with them, when `seedToo` and the pattern consumes it).
  std::vector<Candidate> Copies(const PatternFeature& p, size_t at,
                                const std::vector<Candidate>& of,
                                bool seedToo) const {
    std::vector<Candidate> out;
    if (of.empty())
      return out;
    // Read only: a plane and an axis are resolved against the features.
    RegenContext ctx{const_cast<std::vector<Body>&>(m_doc.GetBodies()),
                     m_doc.GetFeatures(), at};
    ctx.configuration = m_doc.ActiveConfig();
    std::vector<Placement> places;
    if (p.kind == PatternKind::Mirror) {
      const auto plane = ResolveParentPlane(ctx, p.planeId, p.basePlane);
      if (!plane)
        return out;
      const glm::dvec3 n = glm::normalize(plane->GetNormal());
      Placement r;
      r.m = glm::dmat3(1.0) - 2.0 * glm::outerProduct(n, n);
      r.t = 2.0 * glm::dot(plane->GetOrigin(), n) * n;
      places.push_back(r);
    } else {
      glm::dvec3 origin(0.0), dir(1.0, 0.0, 0.0);
      if (!ResolveAxis(ctx, p.axis, origin, dir))
        return out;
      dir = glm::normalize(dir);
      const int n = p.count;
      for (int k = seedToo ? 0 : 1; k < n; k++) {
        Placement r;
        if (p.kind == PatternKind::Linear) {
          r.t = dir * (k * p.spacing.value);
        } else if (k > 0) {
          const double a = angles::ToRadians(k * p.angleDeg.value);
          for (int c = 0; c < 3; c++) {
            glm::dvec3 e(0.0);
            e[c] = 1.0;
            r.m[c] = e * std::cos(a) + glm::cross(dir, e) * std::sin(a) +
                     dir * (glm::dot(dir, e) * (1.0 - std::cos(a)));
          }
          r.t = origin - r.m * origin;
        }
        places.push_back(r);
      }
    }
    for (const Placement& r : places)
      for (const Candidate& c : of) {
        Candidate moved = c;
        moved.place = r.After(c.place);
        moved.through.push_back(p.GetId());
        out.push_back(std::move(moved));
      }
    return out;
  }

  const Document& m_doc;
};

// A point of a centreline and which way it runs there.
struct Station {
  glm::dvec3 p{0.0}, along{1.0, 0.0, 0.0};
};

Station StationAt(const bentpath::Plan& plan, double s) {
  for (size_t i = 0; i < plan.pieces.size(); i++) {
    const bentpath::Piece& q = plan.pieces[i];
    if (s > q.length && i + 1 < plan.pieces.size()) {
      s -= q.length;
      continue;
    }
    const double f = std::clamp(s / q.length, 0.0, 1.0);
    if (!q.arc)
      return {q.a + (q.b - q.a) * f, glm::normalize(q.b - q.a)};
    // The circle through a, mid and b: mid is halfway round it.
    const glm::dvec3 chord = q.b - q.a, sag = q.mid - 0.5 * (q.a + q.b);
    const double half = 0.5 * glm::length(chord), h = glm::length(sag);
    const double r = (half * half + h * h) / (2.0 * h);
    const glm::dvec3 x = glm::normalize(sag), y = glm::normalize(chord);
    const glm::dvec3 c = q.mid - x * r;
    const double a = (f - 0.5) * q.length / r;
    return {c + (x * std::cos(a) + y * std::sin(a)) * r,
            y * std::cos(a) - x * std::sin(a)};
  }
  return {};
}

// Where the tube's wall is along the middle of the path, four points round
// each station. The middle, because a cope or a mitre takes the ends.
constexpr int kStations = 9;
std::vector<glm::dvec3> WallPoints(const Candidate& c,
                                   const bentpath::Plan& plan) {
  const double ro = 0.5 * c.pipe->outerDiameter;
  const double wall = c.pipe->wallThickness;
  const double r = wall > 0.0 && wall < ro ? ro - 0.5 * wall : 0.5 * ro;
  std::vector<glm::dvec3> points;
  for (int i = 0; i < kStations; i++) {
    const Station s =
        StationAt(plan, plan.length * (0.3 + 0.4 * i / (kStations - 1)));
    const glm::dvec3 p = c.place.At(s.p), x = c.place.m * s.along;
    const glm::dvec3 y = glm::normalize(glm::cross(
        x, std::abs(x.x) < 0.7 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0)));
    const glm::dvec3 z = glm::cross(x, y);
    for (const auto& [a, b] : {std::pair{r, 0.0}, std::pair{-r, 0.0},
                               std::pair{0.0, r}, std::pair{0.0, -r}})
      points.push_back(p + y * a + z * b);
  }
  return points;
}

// The tube is there when most stations' wall is, and a station's when half
// its points are (a hole through the tube takes the others).
bool MostStations(const std::vector<bool>& in) {
  int there = 0;
  for (int i = 0; i < kStations; i++)
    if (in[4 * i] + in[4 * i + 1] + in[4 * i + 2] + in[4 * i + 3] >= 2)
      there++;
  return 2 * there > kStations;
}

bool InBox(const Body& body, const std::vector<glm::dvec3>& wall) {
  glm::dvec3 lo(0.0), hi(0.0);
  body.shape.GetBoundingBox(lo, hi);
  std::vector<bool> in;
  for (const glm::dvec3& p : wall)
    in.push_back(glm::all(glm::greaterThanEqual(p, lo - 1e-3)) &&
                 glm::all(glm::lessThanEqual(p, hi + 1e-3)));
  return MostStations(in);
}

// Whether the wall points are in the body's metal. Classifying them takes
// half a second on a coped tube, and a study asks on every run, so the
// answers are kept by the TShape (held, so its address is not used again
// under the entry) and where it lies.
bool InMetal(const Body& body, const std::vector<glm::dvec3>& wall) {
  struct Entry {
    opencascade::handle<TopoDS_TShape> tshape;
    TopLoc_Location at;
    std::vector<glm::dvec3> wall;
    bool in = false;
  };
  static std::mutex mutex;
  static std::deque<Entry> kept; // most recent last
  constexpr size_t kEntries = 512;
  const TopoDS_Shape& shape = body.shape.GetShape();
  {
    const std::scoped_lock lock(mutex);
    for (const Entry& e : kept)
      if (e.tshape == shape.TShape() && e.at == shape.Location() &&
          e.wall == wall)
        return e.in;
  }
  const bool in = MostStations(body.shape.ContainsPoints(wall));
  const std::scoped_lock lock(mutex);
  kept.push_back({shape.TShape(), shape.Location(), wall, in});
  if (kept.size() > kEntries)
    kept.pop_front();
  return in;
}

std::vector<glm::dvec3> Placed(const Candidate& c) {
  std::vector<glm::dvec3> out;
  for (const glm::dvec3& p : c.curve->points)
    out.push_back(c.place.At(p));
  return out;
}

// The same path, from either end.
bool SamePath(const std::vector<glm::dvec3>& a,
              const std::vector<glm::dvec3>& b, double tol) {
  if (a.size() != b.size())
    return false;
  bool forward = true, back = true;
  for (size_t i = 0; i < a.size(); i++) {
    forward = forward && glm::length(a[i] - b[i]) <= tol;
    back = back && glm::length(a[i] - b[b.size() - 1 - i]) <= tol;
  }
  return forward || back;
}

// `a` and `b` as one path, when an end of each runs on in line into the
// other: they meet there, or each is drawn a little past the other's end.
// Nullopt when they do not, or when the two close on each other (a ring is
// two lengths, joined twice).
std::optional<std::vector<glm::dvec3>> InLine(std::vector<glm::dvec3> a,
                                              std::vector<glm::dvec3> b,
                                              double radius, double od) {
  const double tol = 1e-3 * od;
  const auto meets = [&](const std::vector<glm::dvec3>& x,
                         const std::vector<glm::dvec3>& y) {
    // x's end onto y's start.
    const glm::dvec3 ex = x.back() - x[x.size() - 2], ey = y[1] - y[0];
    const glm::dvec3 tx = glm::normalize(ex), ty = glm::normalize(ey);
    if (glm::length(tx - ty) > 1e-4)
      return false;
    const glm::dvec3 gap = y.front() - x.back();
    const double past = -glm::dot(gap, tx);
    return glm::length(gap + tx * past) <= tol && past >= -tol &&
           past < std::min(glm::length(ex), glm::length(ey));
  };
  std::optional<std::vector<glm::dvec3>> one;
  for (int flip = 0; flip < 4; flip++) {
    if (flip == 2)
      std::reverse(a.begin(), a.end());
    if (flip > 0)
      std::reverse(b.begin(), b.end());
    if (!meets(a, b))
      continue;
    if (one || meets(b, a))
      return std::nullopt;
    one.emplace(a.begin(), a.end() - 1);
    one->insert(one->end(), b.begin() + 1, b.end());
  }
  if (one && !bentpath::Build(*one, radius))
    return std::nullopt;
  return one;
}

// Where two lengths in one solid come within a diameter of each other away
// from an end of either: they cross or lie side by side, which the joint
// graph, made of ends, does not know.
bool CrossAwayFromEnds(const TubeLength& a, const TubeLength& b, double radius,
                       double od) {
  const auto pa = bentpath::Build(a.points, radius),
             pb = bentpath::Build(b.points, radius);
  if (!pa || !pb)
    return false;
  const double step = 0.25 * od, reach = 3.0 * od;
  const auto sample = [&](const bentpath::Plan& plan) {
    std::vector<glm::dvec3> out;
    for (double s = reach; s <= plan.length - reach; s += step)
      out.push_back(StationAt(plan, s).p);
    return out;
  };
  const std::vector<glm::dvec3> sa = sample(*pa), sb = sample(*pb);
  for (const glm::dvec3& p : sa)
    for (const glm::dvec3& q : sb)
      if (glm::length(p - q) < od)
        return true;
  return false;
}

TubeLength LengthAlong(const CurveFeature& curve,
                       std::vector<glm::dvec3> points, bool own,
                       std::vector<uint64_t> through) {
  TubeLength t;
  t.points = std::move(points);
  t.through = std::move(through);
  if (own) {
    t.path = curve.EdgeShape();
    t.bends = curve.Bends();
    t.length = curve.Length();
  } else {
    t.path = BentPathShape(t.points, curve.radius, t.bends, t.length);
  }
  return t;
}

} // namespace

std::vector<MemberBody> MemberBodies(const Document& doc) {
  std::vector<MemberBody> out;
  const History history(doc);
  for (const Body& body : doc.GetBodies()) {
    if (body.reference || !body.shape.IsValid())
      continue;
    const std::vector<Candidate> candidates = history.Of(body);
    if (candidates.empty())
      continue; // not a length of tube; nothing to cut or bend
    // The ones it has room for, each once: a tube lying across the mirror
    // plane is its own reflection.
    std::vector<const Candidate*> held;
    std::vector<std::vector<glm::dvec3>> paths, walls;
    for (const Candidate& c : candidates) {
      const auto plan = bentpath::Build(c.curve->points, c.curve->radius);
      if (!plan)
        continue;
      std::vector<glm::dvec3> wall = WallPoints(c, *plan);
      if (!InBox(body, wall))
        continue;
      std::vector<glm::dvec3> path = Placed(c);
      bool known = false;
      for (size_t i = 0; i < held.size(); i++)
        known =
            known || (held[i]->pipe == c.pipe &&
                      SamePath(paths[i], path, 0.01 * c.pipe->outerDiameter));
      if (known)
        continue;
      held.push_back(&c);
      paths.push_back(std::move(path));
      walls.push_back(std::move(wall));
    }
    // One is the body's, as the history has it; of several, and after a
    // Boolean, the metal says which.
    if (held.size() > 1 || (held.size() == 1 && held.front()->byBoolean))
      for (size_t i = held.size(); i-- > 0;)
        if (!InMetal(body, walls[i])) {
          const auto at = static_cast<std::ptrdiff_t>(i);
          held.erase(held.begin() + at);
          paths.erase(paths.begin() + at);
        }

    MemberBody mb;
    mb.body = &body;
    const Candidate& first = held.empty() ? candidates.front() : *held.front();
    mb.pipe = first.pipe;
    mb.curve = first.curve;
    const std::string who = "'" + body.name + "'";
    const std::string its = Named(doc, first.pipe->GetId());
    const double od = first.pipe->outerDiameter;
    const double radius = first.curve->radius;
    const auto isOwn = [](const Candidate& c) { return c.through.size() == 1; };
    const auto likeliest = [&] {
      mb.lengths = {LengthAlong(*first.curve, Placed(first), isOwn(first),
                                first.through)};
    };
    const auto other =
        std::find_if(held.begin(), held.end(),
                     [&](const Candidate* c) { return c->pipe != first.pipe; });
    if (first.splitBy != 0) {
      mb.problem = who + " is a piece of " + its + " cut by " +
                   Named(doc, first.splitBy) +
                   ", and a member is the whole of its Pipe: give each length "
                   "a Pipe of its own, or suppress the Split";
    } else if (held.empty()) {
      mb.problem = who + ", made by " + Named(doc, body.createdBy) +
                   ", is not along the path of " + its +
                   " nor where a mirror or a pattern puts that path: give it "
                   "a Pipe of its own there";
    } else if (other != held.end()) {
      mb.problem = who + ", made by " + Named(doc, body.createdBy) +
                   ", holds two Pipes in one solid, " + its + " and " +
                   Named(doc, (*other)->pipe->GetId()) +
                   ": keep each its own body (a Cope fits them without "
                   "joining them)";
    }
    if (!mb.problem.empty()) {
      likeliest();
      out.push_back(std::move(mb));
      continue;
    }

    // Copies fused end to end in line are one tube; the rest stay lengths
    // of their own.
    struct Part {
      std::vector<glm::dvec3> points;
      std::vector<uint64_t> through;
      bool own = false;
    };
    std::vector<Part> parts;
    for (size_t i = 0; i < held.size(); i++)
      parts.push_back({paths[i], held[i]->through, isOwn(*held[i])});
    for (bool joined = true; joined;) {
      joined = false;
      for (size_t i = 0; i < parts.size() && !joined; i++)
        for (size_t j = i + 1; j < parts.size() && !joined; j++)
          if (auto one = InLine(parts[i].points, parts[j].points, radius, od)) {
            parts[i].points = std::move(*one);
            parts[i].own = false;
            for (const uint64_t id : parts[j].through)
              if (std::find(parts[i].through.begin(), parts[i].through.end(),
                            id) == parts[i].through.end())
                parts[i].through.push_back(id);
            parts.erase(parts.begin() + static_cast<std::ptrdiff_t>(j));
            joined = true;
          }
    }
    for (Part& p : parts)
      mb.lengths.push_back(LengthAlong(*first.curve, std::move(p.points), p.own,
                                       std::move(p.through)));
    for (size_t i = 0; i < mb.lengths.size() && mb.problem.empty(); i++)
      for (size_t j = i + 1; j < mb.lengths.size(); j++)
        if (CrossAwayFromEnds(mb.lengths[i], mb.lengths[j], radius, od)) {
          const std::vector<uint64_t>& by = mb.lengths[j].through;
          mb.problem = who + " is copies of " + its + " that " +
                       Named(doc, by.back()) +
                       " fused where they cross or lie side by side, and "
                       "members join at their ends: give each its own Pipe, "
                       "cut where they meet";
          break;
        }
    if (!mb.problem.empty())
      likeliest();
    out.push_back(std::move(mb));
  }
  return out;
}

namespace {

// A hollow tube by its own faces: an outside and a bore that are nearly all
// of its surface, as long as each other and four diameters or more.
bool IsHollowTube(const CADShape& shape) {
  std::vector<std::pair<double, double>> byRadius; // radius, area
  double total = 0.0;
  try {
    for (TopExp_Explorer ex(shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next()) {
      const TopoDS_Face& face = TopoDS::Face(ex.Current());
      GProp_GProps props;
      BRepGProp::SurfaceProperties(face, props);
      const double area = std::abs(props.Mass());
      total += area;
      const BRepAdaptor_Surface s(face);
      double r = 0.0;
      if (s.GetType() == GeomAbs_Cylinder)
        r = s.Cylinder().Radius();
      else if (s.GetType() == GeomAbs_Torus)
        r = s.Torus().MinorRadius();
      else
        continue;
      const auto it =
          std::find_if(byRadius.begin(), byRadius.end(), [&](const auto& x) {
            return std::abs(x.first - r) < 1e-6;
          });
      if (it == byRadius.end())
        byRadius.emplace_back(r, area);
      else
        it->second += area;
    }
  } catch (const Standard_Failure&) {
    return false;
  }
  if (byRadius.size() < 2)
    return false;
  std::partial_sort(
      byRadius.begin(), byRadius.begin() + 2, byRadius.end(),
      [](const auto& a, const auto& b) { return a.second > b.second; });
  const auto [r1, a1] = byRadius[0];
  const auto [r2, a2] = byRadius[1];
  const double l1 = a1 / (2.0 * std::numbers::pi * r1),
               l2 = a2 / (2.0 * std::numbers::pi * r2);
  return a1 + a2 > 0.9 * total && std::abs(l1 - l2) < 0.1 * std::max(l1, l2) &&
         std::min(l1, l2) > 8.0 * std::max(r1, r2);
}

} // namespace

std::string TubeWithoutAPath(const Document& doc, const Body& body) {
  if (body.reference || !body.shape.IsValid())
    return {};
  // Back through whatever copied or cut it to what made it.
  uint64_t id = body.mirrorOf != 0 ? body.mirrorOf : body.createdBy;
  const Feature* f = nullptr;
  for (std::set<uint64_t> seen; id != 0 && seen.insert(id).second;) {
    f = doc.FindFeatureById(id);
    if (const auto* p = dynamic_cast<const PatternFeature*>(f))
      id = p->sourceId != 0      ? p->sourceId
           : !p->sources.empty() ? p->sources.front()
                                 : 0;
    else if (const auto* s = dynamic_cast<const SplitFeature*>(f))
      id = s->bodyId;
    else if (const auto* b = dynamic_cast<const BooleanFeature*>(f))
      id = b->targetId;
  }
  const std::string who = "'" + body.name + "'";
  if (const auto* d = dynamic_cast<const DerivedFeature*>(f))
    return IsHollowTube(body.shape)
               ? who + " is a tube that " + Named(doc, d->GetId()) +
                     " copied from part '" + d->sourceName +
                     "', whose path this part does not have: draw it here as "
                     "a Pipe, or make the copy a reference to leave it out"
               : std::string{};
  if (f != nullptr)
    return {};
  for (size_t i = 0; i < doc.FeatureCount(); i++)
    if (const auto* t = dynamic_cast<const TemplateFeature*>(doc.GetFeature(i)))
      for (const auto& inner : t->Expanded())
        if (inner->GetId() == id &&
            dynamic_cast<const PipeFeature*>(inner.get()) != nullptr)
          return who + " is a tube inside " + Named(doc, t->GetId()) +
                 ", whose path this part does not have as a feature: unlink "
                 "the template";
  return {};
}

} // namespace tube
