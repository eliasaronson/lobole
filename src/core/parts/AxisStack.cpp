// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/parts/AxisStack.h"

#include "cad/CADKernel.h"
#include "cad/KernelThreads.h"
#include "cad/LineFaces.h"
#include "core/Measure.h"
#include "core/Parallel.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>

#include <BRepIntCurveSurface_Inter.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>
#include <optional>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <glm/gtc/matrix_inverse.hpp>
#include <map>

namespace parts {

namespace {

// Where the LINE crosses one body's faces, as distances along it from
// `origin` (negative behind it), sorted, each with how the line passes the
// face: +1 into the material, -1 out of it, 0 when that cannot be said (a
// tangent). `passed` is the body's faces the line passes
// (CADShape::FacesNearLine): a face whose box the line misses cannot be
// crossed, so this is what the whole shape would report.
//
// The intersector reports every face crossing, and a solid is entered and left
// in pairs — so the crossings for a plate with a hole THE RAY MISSES are two,
// and for a plate whose hole the ray goes down are zero. That is the property
// the caller reads a misaligned hole out of, and it is why this returns the
// crossings rather than a yes/no.
struct Crossing {
  double w = 0.0;
  int into = 0;
  // On the face's boundary, not inside it: an edge or a vertex, where the
  // line may only graze the material or lie in a face it does not cross.
  bool boundary = false;
  int face = -1; // its index in the body's face table
};
std::vector<Crossing> LineCrossings(const CADShape& shape,
                                    const std::vector<int>& passed,
                                    const gp_Pnt& origin,
                                    const gp_Dir& direction) {
  std::vector<Crossing> out;
  const std::vector<TopoDS_Face> faces = cad::FacesAt(shape, passed);
  BRep_Builder builder;
  TopoDS_Compound compound;
  builder.MakeCompound(compound);
  for (const TopoDS_Face& f : faces)
    builder.Add(compound, f);
  BRepIntCurveSurface_Inter inter;
  // 1e-6 is the tolerance every other geometric comparison in this codebase
  // uses for millimetres; a coarser one merges a thin washer's two faces.
  inter.Init(compound, gp_Lin(origin, direction), 1.0e-6);
  for (; inter.More(); inter.Next()) {
    int into = 0;
    switch (inter.Transition()) {
    case IntCurveSurface_In:
      into = 1;
      break;
    case IntCurveSurface_Out:
      into = -1;
      break;
    default:
      break;
    }
    // The transition is the surface's, whose normal a reversed face turns
    // the other way round.
    if (inter.Face().Orientation() == TopAbs_REVERSED)
      into = -into;
    int face = -1;
    for (size_t j = 0; j < faces.size() && face < 0; j++)
      if (faces[j].IsEqual(inter.Face()))
        face = passed[j];
    out.push_back({inter.W(), into, inter.State() == TopAbs_ON, face});
  }
  std::sort(out.begin(), out.end(),
            [](const Crossing& a, const Crossing& b) { return a.w < b.w; });
  return out;
}

// Whether `crossings` alternate cleanly in and out: none unknown, no two
// together, each the opposite of the one before.
bool Alternate(const std::vector<Crossing>& crossings) {
  for (size_t i = 0; i < crossings.size(); i++) {
    if (crossings[i].into == 0)
      return false;
    if (i > 0 && (crossings[i].w - crossings[i - 1].w < 1.0e-6 ||
                  crossings[i].into == crossings[i - 1].into))
      return false;
  }
  return true;
}

// Whether the crossings of a whole LINE say what every point on it is:
// inside after an odd number of them. They do when they go in and out in
// turn, starting and ending outside, through the inside of every face. Two
// solids that touch are the one exception allowed, an out and an in at one
// point while inside: the material carries on. Anything else is for the
// classifier: a missed crossing leaves the count odd or two neighbours
// alike; a tangent or two entries at one point says nothing about what lies
// between; and a crossing on a face's boundary is a line that may lie IN a
// face (down a plate's side, crossing its top and bottom at their edges),
// which a parity calls material and the classifier calls ON.
bool Settled(const std::vector<Crossing>& line) {
  int depth = 0;
  for (size_t i = 0; i < line.size();) {
    size_t j = i;
    int in = 0, out = 0;
    for (; j < line.size() && line[j].w - line[i].w < 1.0e-6; j++) {
      if (line[j].boundary || line[j].into == 0)
        return false;
      (line[j].into > 0 ? in : out)++;
    }
    if (in + out == 1)
      depth += in - out;
    else if (!(in == 1 && out == 1 && depth == 1))
      return false;
    if (depth != 0 && depth != 1)
      return false;
    i = j;
  }
  return depth == 0; // no crossing at all: a line through no material
}

// The ray's part of the line's crossings: from its origin to `maxDist`.
// `clean` is false when they do not alternate in and out, a transition is
// unknown, or two fell together.
std::vector<Crossing> Transitions(const std::vector<Crossing>& line,
                                  double maxDist, bool& clean) {
  std::vector<Crossing> out;
  for (const Crossing& c : line)
    if (c.w >= -1.0e-6 && c.w <= maxDist)
      out.push_back(c);
  clean = Alternate(out);
  return out;
}

std::atomic<size_t> g_facesCast{0};
std::atomic<size_t> g_facesClassified{0};

// The solid classifiers one body has needed, built when first asked for:
// the body's own (-1) or one solid's. Constructing one explores every face it
// is given (BRepClass3d_SolidExplorer::InitShape was 11.5% of the engine
// build, and 160 s on the main thread for a screw run into a 71,000-face
// import), so it is built once for all the rays through the body, and for as
// little of it as will answer.
class Classifiers {
public:
  explicit Classifiers(const CADShape& shape) : m_shape(shape) {}
  const cad::SolidFaces& Solids() {
    if (!m_solids)
      m_solids = cad::SolidsByFace(m_shape);
    return *m_solids;
  }
  BRepClass3d_SolidClassifier& Of(int solid) {
    auto it = m_made.find(solid);
    if (it == m_made.end()) {
      const TopoDS_Shape& of =
          solid < 0 ? m_shape.GetShape()
                    : Solids().solids[static_cast<size_t>(solid)];
      size_t faces = 0;
      for (TopExp_Explorer e(of, TopAbs_FACE); e.More(); e.Next())
        faces++;
      g_facesClassified += faces;
      it = m_made.try_emplace(solid, of).first;
    }
    return it->second;
  }

private:
  const CADShape& m_shape;
  std::optional<cad::SolidFaces> m_solids;
  std::map<int, BRepClass3d_SolidClassifier> m_made;
};

// What is material along one LINE through a body: read off the line's own
// crossings with the faces it passes where they settle it, and otherwise by
// a classifier, over each solid whose own crossings do not settle where the
// body is several. One touching or overlapping another is what unsettles a
// vendor import's line, and each solid's crossings alone usually settle it;
// the material is then what is inside any of them. A body of one solid, or
// with faces in no solid, is classified whole.
class LineMaterial {
public:
  LineMaterial(const CADShape& shape, const std::vector<int>& passed,
               const glm::dvec3& origin, const glm::dvec3& direction,
               Classifiers& classifiers)
      : m_origin(origin), m_direction(direction), m_classifiers(classifiers) {
    g_facesCast += passed.size();
    m_line = LineCrossings(shape, passed, gp_Pnt(origin.x, origin.y, origin.z),
                           gp_Dir(direction.x, direction.y, direction.z));
    m_settled = Settled(m_line);
    if (m_settled)
      return;
    const cad::SolidFaces& solids = classifiers.Solids();
    std::map<int, std::vector<Crossing>> of;
    bool known = !solids.solids.empty();
    for (const Crossing& x : m_line) {
      const int k = x.face < 0 ? -1 : solids.SolidOf(x.face);
      known = known && k >= 0;
      of[k].push_back(x);
    }
    if (!known) {
      m_parts.push_back({-1, {}, false});
      return;
    }
    for (auto& [k, crossings] : of) {
      const bool alone = Settled(crossings);
      m_parts.push_back({k, std::move(crossings), alone});
    }
  }
  // Every crossing of the whole line, sorted (negative behind the origin).
  [[nodiscard]] const std::vector<Crossing>& Line() const { return m_line; }
  // IN, ON (within 1e-6 of the boundary, as a classifier says) or OUT, at
  // `t` along the line.
  TopAbs_State StateAt(double t) {
    if (m_settled)
      return StateBy(m_line, t);
    bool on = false;
    const glm::dvec3 q = m_origin + m_direction * t;
    for (const Part& part : m_parts) {
      TopAbs_State state = TopAbs_OUT;
      if (part.settled) {
        state = StateBy(part.line, t);
      } else {
        BRepClass3d_SolidClassifier& k = m_classifiers.Of(part.solid);
        k.Perform(gp_Pnt(q.x, q.y, q.z), 1e-6);
        state = k.State();
      }
      if (state == TopAbs_IN)
        return TopAbs_IN;
      on = on || state == TopAbs_ON;
    }
    return on ? TopAbs_ON : TopAbs_OUT;
  }

private:
  static TopAbs_State StateBy(const std::vector<Crossing>& line, double t) {
    int depth = 0;
    for (const Crossing& c : line) {
      if (std::abs(c.w - t) <= 1e-6)
        return TopAbs_ON;
      if (c.w < t)
        depth += c.into;
    }
    return depth == 1 ? TopAbs_IN : TopAbs_OUT;
  }
  struct Part {
    int solid = -1; // -1: the whole body
    std::vector<Crossing> line;
    bool settled = false;
  };
  glm::dvec3 m_origin, m_direction;
  Classifiers& m_classifiers;
  std::vector<Crossing> m_line;
  bool m_settled = false;
  std::vector<Part> m_parts;
};

} // namespace

std::vector<StackSegment> TraverseAxis(const std::vector<PlacedBody>& placed,
                                       const glm::dvec3& origin,
                                       const glm::dvec3& direction,
                                       double holeRadius, double maxDist) {
  std::vector<StackSegment> out;
  const double len = glm::length(direction);
  if (len < 1e-12 || maxDist <= 0.0)
    return out;
  const glm::dvec3 dir = direction / len;

  // Four origins just outside the bore wall. Offset rather than on the axis
  // because the axis runs down the hole, where there is nothing to hit; four
  // rather than one because a hole near an edge has material on some sides
  // and not others (see the header).
  glm::dvec3 u =
      glm::abs(dir.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  u = glm::normalize(glm::cross(dir, u));
  const glm::dvec3 v = glm::normalize(glm::cross(dir, u));
  const double offset = holeRadius > 1e-9 ? holeRadius * 1.05 + 0.05 : 0.0;
  // On the axis itself (no hole radius) the four are one ray: cast it once,
  // not four times over the same faces for the same union.
  const std::vector<glm::dvec3> origins =
      offset > 0.0
          ? std::vector<glm::dvec3>{origin + u * offset, origin - u * offset,
                                    origin + v * offset, origin - v * offset}
          : std::vector<glm::dvec3>{origin};

  // The BOX first. `placed` is every body of every leaf in the assembly —
  // 300-odd on an engine — and a bolt's axis crosses three or four of them.
  // Without this each fit paid four ray casts AND a solid classifier for
  // every body in the model: fit_fastener was 747 ms a call, 21% of that
  // engine's whole build. Same prune, same reason, as the hover pick
  // (docs/rendering/README.md#picking). The bounds are memoized on CADShape,
  // and the ray is already in the body's local frame, so this is a slab test
  // against numbers already computed.
  const auto reaches = [&](const glm::dvec3& localOrigin,
                           const glm::dvec3& localDir, const glm::dvec3& lo,
                           const glm::dvec3& hi) {
    double tMin = 0.0, tMax = maxDist;
    for (int a = 0; a < 3; ++a) {
      const double d = localDir[a];
      if (std::abs(d) < 1e-12) {
        if (localOrigin[a] < lo[a] || localOrigin[a] > hi[a])
          return false;
        continue;
      }
      double t0 = (lo[a] - localOrigin[a]) / d;
      double t1 = (hi[a] - localOrigin[a]) / d;
      if (t0 > t1)
        std::swap(t0, t1);
      tMin = std::max(tMin, t0);
      tMax = std::min(tMax, t1);
      if (tMin > tMax)
        return false;
    }
    return true;
  };

  // The bodies whose box the bundle can reach, in `placed` order, and the
  // faces each ray's line passes in them: the box and the face boxes read
  // here, single-threaded, fill their memos on the shape before any worker
  // reads them (core/Parallel.h).
  struct Candidate {
    const PlacedBody* p = nullptr;
    glm::dmat4 toLocal{1.0};
    glm::dvec3 localDir{0.0}, lo{0.0}, hi{0.0};
    std::vector<std::vector<int>> nearOf; // by ray: the faces its line passes
  };
  std::vector<Candidate> candidates;
  for (const PlacedBody& p : placed) {
    if (p.body == nullptr || !p.body->shape.IsValid())
      continue;
    // The ray into the body's own frame, not the body into the world: these
    // placements are rigid, so the distances along the ray are identical and
    // this copies no geometry.
    Candidate c;
    c.p = &p;
    c.toLocal = glm::inverse(p.world);
    c.localDir = glm::normalize(glm::dvec3(c.toLocal * glm::dvec4(dir, 0.0)));
    p.body->shape.GetBoundingBox(c.lo, c.hi);
    // A hair of slack: the bundle sits a hole-radius off the axis and a
    // conservative box is already generous, but a ray grazing a face at the
    // box boundary must not be pruned.
    c.lo -= glm::dvec3(1e-3);
    c.hi += glm::dvec3(1e-3);
    c.nearOf.resize(origins.size());
    bool any = false;
    for (size_t r = 0; r < origins.size(); r++) {
      const glm::dvec3 localOrigin =
          glm::dvec3(c.toLocal * glm::dvec4(origins[r], 1.0));
      if (!reaches(localOrigin, c.localDir, c.lo, c.hi))
        continue; // this ray cannot meet the body at all
      // The face boxes hold their faces (a triangulation's box is grown by
      // its deflection), so 1e-3 is slack for the arithmetic, not the mesh.
      c.nearOf[r] = p.body->shape.FacesNearLine(localOrigin, c.localDir, 1e-3);
      any = any || !c.nearOf[r].empty();
    }
    if (any)
      candidates.push_back(std::move(c));
  }

  // One body's material along the bundle, merged.
  const auto materialOf =
      [&](const Candidate& c) -> std::vector<std::pair<double, double>> {
    const PlacedBody& p = *c.p;
    const glm::dmat4& toLocal = c.toLocal;
    const glm::dvec3& localDir = c.localDir;

    // Every interval of MATERIAL the bundle finds, not one span from the
    // first entry to the last exit. A folded part is crossed twice by one
    // axis — a cart's side panel has a flange under the firebox and another
    // 650 mm below it at the floor — and reporting that as one segment made
    // the whole cart read as solid between them: the nut on the top flange
    // was called "buried in Cart side left", and a check that cries wolf on
    // a correct model is worse than no check.
    std::vector<std::pair<double, double>> spans;
    const std::vector<std::vector<int>>& nearOf = c.nearOf;
    Classifiers classifiers(p.body->shape);
    for (size_t r = 0; r < origins.size(); r++) {
      if (nearOf[r].empty())
        continue; // the line passes no face: no crossing, no material
      const glm::dvec3 localOrigin =
          glm::dvec3(toLocal * glm::dvec4(origins[r], 1.0));
      LineMaterial material(p.body->shape, nearOf[r], localOrigin, localDir,
                            classifiers);
      bool clean = false;
      const std::vector<Crossing> passes =
          Transitions(material.Line(), maxDist, clean);
      if (passes.empty())
        continue;
      // A tangent graze reports the same parameter twice and is not an
      // entry: a screw does not pass through the edge of a plate it merely
      // touches.
      std::vector<double> hits;
      for (const Crossing& c : passes)
        hits.push_back(c.w);
      hits.erase(std::unique(hits.begin(), hits.end(),
                             [](double a, double b) {
                               return std::abs(a - b) < 1.0e-6;
                             }),
                 hits.end());
      // Tangencies and coincident face boundaries need not alternate in/out.
      // Classify the intervals instead of discarding an odd crossing count:
      // discarding one hid blind floors and selected screws through them.
      const auto inside = [&](double t) {
        return material.StateAt(t) == TopAbs_IN;
      };
      // Where the state changes between `in` (inside) and `out` (not): the
      // crossing the intersector did not report.
      const auto boundary = [&](double in, double out) {
        while (std::abs(out - in) > 1e-7) {
          const double t = (in + out) / 2;
          (inside(t) ? in : out) = t;
        }
        return (in + out) / 2;
      };
      // Where the crossings alternate cleanly in and out, they say which
      // intervals are material, and only those are classified -- once, at
      // their middle, to catch a crossing the intersector missed (which
      // leaves the rest alternating) -- with the ends walked in only where
      // an interval does not start or stop at a crossing of its own. Every
      // interval of every ray classified at three points was most of an
      // attachment check (a classifier's ray against B-spline edges is a
      // global optimisation per edge). Anything else is classified as
      // before.
      if (clean) {
        bool trusted = true;
        std::vector<std::pair<double, double>> found;
        bool in = passes.front().into < 0; // out first: the ray starts in
        double previous = 0.0;
        for (size_t i = 0; i <= passes.size() && trusted; ++i) {
          const double next = i < passes.size() ? passes[i].w : maxDist;
          if (in && next - previous > 1e-6) {
            const double mid = (previous + next) / 2;
            if (!inside(mid)) {
              trusted = false;
              break;
            }
            const double inset = std::min(1e-3, (next - previous) / 4);
            double enter = previous, exit = next;
            if (i == 0 && !inside(previous + inset))
              enter = boundary(mid, previous + inset);
            if (i == passes.size() && !inside(next - inset))
              exit = boundary(mid, next - inset);
            found.emplace_back(enter, exit);
          }
          if (i < passes.size())
            in = passes[i].into > 0;
          previous = next;
        }
        if (trusted) {
          spans.insert(spans.end(), found.begin(), found.end());
          continue;
        }
      }
      double previous = 0.0;
      for (size_t i = 0; i <= hits.size(); ++i) {
        const double next = i < hits.size() ? hits[i] : maxDist;
        const double mid = (previous + next) / 2;
        if (next - previous > 1e-6 && inside(mid)) {
          // The midpoint alone is not the interval. The intersector can miss
          // a crossing: a ray down a tapped hole grazes its drill point's
          // apex 1e-13 off the axis and reports nothing there, and the
          // interval from the mouth of the hole to the far end of the part
          // read as solid from the mouth -- a burner bolted on through its
          // tapped tail was "the end of a SOLID, not a hole". So the ends are
          // classified too, and an end that is not material is walked in to
          // where the material really starts or stops.
          const double inset = std::min(1e-3, (next - previous) / 4);
          double enter = previous, exit = next;
          if (!inside(previous + inset))
            enter = boundary(mid, previous + inset);
          if (!inside(next - inset))
            exit = boundary(mid, next - inset);
          spans.emplace_back(enter, exit);
        }
        previous = next;
      }
    }
    if (spans.empty())
      return {};
    // The four rays see the same plate four times, and a chamfer or a
    // counterbore on one side makes one of them start late: intervals that
    // overlap or abut are the same piece of material and merge, which is the
    // union the comment above asks for — bounded to that piece.
    std::sort(spans.begin(), spans.end());
    std::vector<std::pair<double, double>> merged;
    for (const auto& span : spans) {
      if (!merged.empty() && span.first <= merged.back().second + 1.0e-3)
        merged.back().second = std::max(merged.back().second, span.second);
      else
        merged.push_back(span);
    }
    return merged;
  };

  // Body by body, side by side when the axis reaches several: a car-long
  // axis crosses dozens of bodies, each a ray cast and a classifier. The
  // rays and classifiers only READ the shapes. Collected by candidate and
  // put together in `placed` order, the first body's exception (by that
  // order) rethrown, so the answer is the serial loop's.
  std::vector<std::vector<std::pair<double, double>>> material(
      candidates.size());
  std::vector<std::exception_ptr> failed(candidates.size());
  const auto one = [&](size_t k) {
    try {
      material[k] = materialOf(candidates[k]);
    } catch (...) {
      failed[k] = std::current_exception();
    }
  };
  if (candidates.size() < 4) {
    for (size_t k = 0; k < candidates.size(); k++)
      one(k);
  } else {
    const size_t budget = parallel::Workers();
    parallel::For(
        candidates.size(),
        [&](size_t k) {
          ArmOccSignalHandlers();
          one(k);
        },
        std::min(budget, cad::BooleanWorkers(budget)));
  }
  for (size_t k = 0; k < candidates.size(); k++) {
    if (failed[k])
      std::rethrow_exception(failed[k]);
    const PlacedBody& p = *candidates[k].p;
    for (const auto& span : material[k]) {
      if (span.second - span.first <= 1.0e-6)
        continue;
      StackSegment seg;
      seg.part = p.part;
      seg.partId = p.partId;
      seg.occurrence = p.occurrence;
      seg.innerIds = p.innerIds;
      seg.enter = span.first;
      seg.exit = span.second;
      out.push_back(seg);
    }
  }
  std::sort(out.begin(), out.end(),
            [](const StackSegment& a, const StackSegment& b) {
              return a.enter < b.enter;
            });
  return out;
}

AxisWork AxisWorkSoFar() {
  return {g_facesCast.load(), g_facesClassified.load()};
}

double ThreadEndAlong(const std::vector<PlacedBody>& placed,
                      const glm::dvec3& origin, const glm::dvec3& dir,
                      const std::string& designation) {
  const double len = glm::length(dir);
  if (len < 1e-12)
    return 0.0;
  const glm::dvec3 axis = dir / len;
  // Every coaxial thread of that designation on the line, as the span of the
  // axis it covers, and the placement it is in.
  struct Run {
    double from = 0.0, to = 0.0;
    uint64_t occurrence = 0, partId = 0;
  };
  std::vector<Run> runs;
  for (const PlacedBody& p : placed) {
    if (p.body == nullptr)
      continue;
    for (const Measure::ThreadSpan& span :
         Measure::ThreadSpansOf(*p.body, p.world)) {
      if (span.external || span.spec.designation != designation)
        continue;
      // Coaxial with this screw, and on its line: a thread beside the axis
      // is a different hole in the same part.
      if (std::abs(std::abs(glm::dot(span.axis, axis)) - 1.0) > 1e-6)
        continue;
      const glm::dvec3 delta = span.start - origin;
      const double at = glm::dot(delta, axis);
      if (glm::length(delta - at * axis) > 1e-3)
        continue;
      const double other =
          at + (glm::dot(span.axis, axis) > 0 ? span.length : -span.length);
      if (std::max(at, other) <= 1e-6)
        continue; // behind the head
      runs.push_back(
          {std::min(at, other), std::max(at, other), p.occurrence, p.partId});
    }
  }
  if (runs.empty())
    return 0.0;
  // The nearest thread's end...
  const Run* first = &runs.front();
  for (const Run& r : runs)
    if (r.to < first->to)
      first = &r;
  // ...carried on through the rest of the SAME thread: a tapped Hole through
  // several bodies of a part threads each body's piece of its bore as a
  // region of its own (docs/modeling/holes-and-threads.md#hole). Stopping at
  // the first piece's end put the joint's end on the face between two
  // bodies, and the screw read as meeting the second one's face with "no
  // hole on this axis" (docs/parts/README.md#deriving-a-fastener-from-a-hole).
  // Only within one placement: two parts' threads that happen to meet are
  // two joints.
  double end = first->to;
  for (bool grew = true; grew;) {
    grew = false;
    for (const Run& r : runs)
      if (r.occurrence == first->occurrence && r.partId == first->partId &&
          r.from <= end + 1e-3 && r.to > end + 1e-9) {
        end = r.to;
        grew = true;
      }
  }
  return end;
}

JointExtent JointEnd(const std::vector<StackSegment>& stack,
                     const std::vector<StackSegment>& onAxis, double truncate,
                     double threadEnd, double maxSpan) {
  // A gap no screw of this size can span ends the joint before it: what lies
  // beyond is somebody else's part, however it lines up.
  if (maxSpan > 0.0) {
    double reached = -1.0;
    for (const StackSegment& seg : stack) {
      if (reached >= 0.0 && seg.enter - reached > maxSpan) {
        std::vector<StackSegment> nearStack, nearAxis;
        for (const StackSegment& s : stack)
          if (s.enter < reached + 1e-6)
            nearStack.push_back(s);
        for (const StackSegment& s : onAxis)
          if (s.enter < reached + 1e-6)
            nearAxis.push_back(s);
        return JointEnd(nearStack, nearAxis, truncate, threadEnd, 0.0);
      }
      reached = std::max(reached, seg.exit);
    }
  }
  JointExtent e;
  // Anything on the axis stops the screw there, whatever the plates beside it
  // do. `onAxis` is already in ray order, so its first hit is the near one.
  e.blind = !onAxis.empty();
  if (e.blind) {
    e.end = onAxis.front().enter;
  } else {
    for (const StackSegment& seg : stack)
      e.end = std::max(e.end, seg.exit);
  }
  // A THREAD ends the joint the way a nut does, and leaves it blind: what
  // holds a screw in a tapped hole is the thread, not something it reaches
  // through to. Applied before the caller's own bound, which may still be
  // nearer (a nut on a stud through a threaded boss).
  if (threadEnd > 0.0 && (!e.blind || threadEnd < e.end)) {
    e.end = e.blind ? std::min(e.end, threadEnd) : threadEnd;
    e.blind = true;
  }
  // A caller's own bound never reaches PAST where the axis stops: a far-end
  // pick or a nut says where the joint ends, and if the axis ended sooner
  // then the axis wins.
  //
  // And a joint that ends BEFORE whatever the axis runs into is not blind:
  // the far end is out in the open, so a nut can sit on it. Reading `blind`
  // off the axis alone refused the nut on every through-bolt whose line
  // happened to carry on into another part — an arm bolt with its nyloc on
  // the mid plate, refused because the top plate is 15 mm further up.
  //
  // AT the floor is not before it. Picking the bottom rim of a tapped hole is
  // how a caller says "the joint ends here", and that pick lands on the same
  // plane the on-axis ray found, to a rounding error. Read as a truncation it
  // turned a blind joint into a through one, and a through one is sized UP to
  // a stocked length: the grill's burner screws came back M5x14 in a 13.5 mm
  // hole, bottoming out on the floor and clamping nothing.
  if (truncate > 0.0 && truncate < e.end - 1e-3) {
    e.end = truncate;
    e.blind = false;
  }
  return e;
}

const StackSegment* SegmentAt(const std::vector<StackSegment>& stack,
                              double distance) {
  // The LAST match, not the first, and the difference is not academic: where
  // two parts abut, the boundary distance is inside both of them to within
  // tolerance, and the one that matters is the DEEPER one — the part the axis
  // is entering, not the one it is leaving. Taking the first turned "the hole
  // in Skew is not lined up with this one" into "the axis runs into Off",
  // which sends a person to the wrong part (test_actions.cpp:1753).
  const StackSegment* found = nullptr;
  for (const StackSegment& seg : stack)
    if (distance >= seg.enter - 1e-6 && distance <= seg.exit + 1e-6)
      found = &seg;
  return found;
}

double PartEnter(const std::vector<StackSegment>& stack,
                 const StackSegment& seg) {
  double enter = seg.enter;
  for (bool grew = true; grew;) {
    grew = false;
    for (const StackSegment& s : stack)
      if (s.partId == seg.partId && s.occurrence == seg.occurrence &&
          s.innerIds == seg.innerIds && s.enter < enter - 1e-9 &&
          s.exit >= enter - 1e-3) {
        enter = s.enter;
        grew = true;
      }
  }
  return enter;
}

namespace {

// A cylindrical face in the body's own space: a point on its axis, the
// axis, its radius, the face's span along the axis from the point, and how
// far round it goes (radians).
struct Cyl {
  glm::dvec3 point{0.0}, axis{0.0, 0.0, 1.0};
  double radius = 0.0, v0 = 0.0, v1 = 0.0;
  double turn = 0.0;
};
std::optional<Cyl> CylinderOf(const TopoDS_Face& face) {
  try {
    // The surface's kind first, unrestricted: restricting the adaptor to
    // the face reads its UV bounds off every edge's p-curve, and on an
    // import of B-spline faces that was seconds of a fit for faces that are
    // not cylinders whatever their bounds.
    if (BRepAdaptor_Surface(face, /*restriction=*/false).GetType() !=
        GeomAbs_Cylinder)
      return std::nullopt;
    const BRepAdaptor_Surface s(face);
    if (s.GetType() != GeomAbs_Cylinder)
      return std::nullopt;
    const gp_Cylinder c = s.Cylinder();
    Cyl out;
    out.turn = std::abs(s.LastUParameter() - s.FirstUParameter());
    const gp_Pnt o = c.Location();
    const gp_Dir d = c.Axis().Direction();
    out.point = {o.X(), o.Y(), o.Z()};
    out.axis = {d.X(), d.Y(), d.Z()};
    out.radius = c.Radius();
    out.v0 = std::min(s.FirstVParameter(), s.LastVParameter());
    out.v1 = std::max(s.FirstVParameter(), s.LastVParameter());
    return out;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

} // namespace

std::vector<BoreOnAxis> BoresOnAxis(const std::vector<PlacedBody>& placed,
                                    const glm::dvec3& origin,
                                    const glm::dvec3& direction, double maxDist,
                                    double reach) {
  std::vector<BoreOnAxis> out;
  const double len = glm::length(direction);
  if (len < 1e-12)
    return out;
  const glm::dvec3 axis = direction / len;
  const double square = std::cos(glm::radians(1.0));
  for (const PlacedBody& p : placed) {
    if (p.body == nullptr || !p.body->shape.IsValid())
      continue;
    // Which faces a Hole drilled, and its mark: the feature to name, and
    // whether it is tapped.
    std::map<int, const HoleMark*> marks;
    for (const HoleMark& h : p.body->holes)
      if (const std::optional<int> idx =
              p.body->elementMap.Resolve(h.bore.name))
        marks[*idx] = &h;
    std::map<int, const ThreadMark*> threadMarks;
    for (const ThreadMark& tm : p.body->threads)
      if (!tm.external)
        if (const std::optional<int> idx =
                p.body->elementMap.Resolve(tm.face.name))
          threadMarks[*idx] = &tm;
    // Every cylinder of the body, a face at a time; a hole's wall may be
    // two half faces, so how far round is summed over the faces on one
    // axis at one radius.
    struct Wall {
      Cyl c;
      const HoleMark* mark = nullptr;
      const ThreadMark* threadMark = nullptr;
    };
    std::vector<Wall> walls;
    Classifiers classifiers(p.body->shape);
    int index = 0;
    for (TopExp_Explorer ex(p.body->shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), index++)
      if (std::optional<Cyl> c = CylinderOf(TopoDS::Face(ex.Current()))) {
        const auto mark = marks.find(index);
        const auto tm = threadMarks.find(index);
        walls.push_back({*c, mark == marks.end() ? nullptr : mark->second,
                         tm == threadMarks.end() ? nullptr : tm->second});
      }
    const auto sameLine = [](const Cyl& x, const Cyl& y) {
      if (std::abs(x.radius - y.radius) > 1e-6 ||
          std::abs(std::abs(glm::dot(x.axis, y.axis)) - 1.0) > 1e-9)
        return false;
      const glm::dvec3 d = y.point - x.point;
      return glm::length(d - glm::dot(d, x.axis) * x.axis) < 1e-6;
    };
    for (size_t w = 0; w < walls.size(); w++) {
      const Cyl& c = walls[w].c;
      const HoleMark* h = walls[w].mark;
      const glm::dvec3 a =
          glm::normalize(glm::dvec3(p.world * glm::dvec4(c.axis, 0.0)));
      if (std::abs(glm::dot(a, axis)) < square)
        continue;
      const glm::dvec3 e0(p.world * glm::dvec4(c.point + c.axis * c.v0, 1.0));
      const glm::dvec3 e1(p.world * glm::dvec4(c.point + c.axis * c.v1, 1.0));
      const double t0 = glm::dot(e0 - origin, axis);
      const double t1 = glm::dot(e1 - origin, axis);
      const double enter = std::min(t0, t1), exit = std::max(t0, t1);
      if (exit <= 1e-3 || enter >= maxDist - 1e-3)
        continue;
      // The wall's axis against the screw's, at the middle of the span both
      // share: a hole a degree out of square is off by different amounts at
      // its two ends.
      const double mid = 0.5 * (std::max(enter, 0.0) + std::min(exit, maxDist));
      const glm::dvec3 on = origin + axis * mid;
      const glm::dvec3 m = e0 + a * glm::dot(on - e0, a);
      const double offset = glm::length(on - m);
      if (offset > c.radius + reach)
        continue;
      if (h == nullptr) {
        // No Hole drilled it: a hole only if it goes all the way round (a
        // slot's half-round end, a fillet do not) with the material outside
        // it -- its axis in air, where a boss's or a shaft's is in metal.
        double turn = 0.0;
        bool first = true;
        for (size_t o = 0; o < walls.size(); o++)
          if (walls[o].mark == nullptr && sameLine(c, walls[o].c)) {
            if (o < w)
              first = false; // judged with an earlier face of it
            turn += walls[o].c.turn;
          }
        if (!first || turn < 2.0 * M_PI - 1e-6)
          continue;
        // Read along the bore's own axis, at the faces that line passes:
        // a classifier over the whole body was seconds of a fit beside a
        // vendor import's tapped holes.
        const glm::dvec3 centre = c.point + c.axis * (0.5 * (c.v0 + c.v1));
        LineMaterial along(p.body->shape,
                           p.body->shape.FacesNearLine(centre, c.axis, 1e-3),
                           centre, c.axis, classifiers);
        if (along.StateAt(0.0) != TopAbs_OUT)
          continue;
      }
      BoreOnAxis b;
      b.part = p.part;
      b.partId = p.partId;
      b.occurrence = p.occurrence;
      b.feature = h != nullptr ? h->feature : std::string();
      b.diameter = 2.0 * c.radius;
      const ThreadMark* tm = walls[w].threadMark;
      if (h != nullptr && !h->thread.empty()) {
        b.tapped = true;
        b.thread = h->thread;
      } else if (tm != nullptr) {
        b.tapped = true;
        b.thread = tm->designation;
      }
      b.offset = offset;
      b.enter = enter;
      b.exit = exit;
      out.push_back(std::move(b));
    }
  }
  std::sort(out.begin(), out.end(),
            [](const BoreOnAxis& x, const BoreOnAxis& y) {
              return x.enter < y.enter;
            });
  return out;
}

namespace {

std::optional<glm::dvec3> FaceOutwardNormal(const TopoDS_Face& face, double u,
                                            double v) {
  try {
    const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
    if (surf.IsNull())
      return std::nullopt;
    GeomLProp_SLProps props(surf, u, v, 1, 1e-9);
    if (!props.IsNormalDefined())
      return std::nullopt;
    gp_Dir n = props.Normal();
    if (face.Orientation() == TopAbs_REVERSED)
      n.Reverse();
    return glm::dvec3(n.X(), n.Y(), n.Z());
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

bool FaceIsBend(const Body& body, const TopoDS_Face& face,
                const std::string& elemName) {
  if (body.bends.empty())
    return false;
  const auto matchesRef = [&](const ElementRef& ref) {
    if (ref.name.empty())
      return false;
    if (elemName == ref.name)
      return true;
    return elemName.size() > ref.name.size() &&
           elemName.compare(0, ref.name.size(), ref.name) == 0 &&
           elemName[ref.name.size()] == ';';
  };
  for (const BendRegion& bend : body.bends)
    if (matchesRef(bend.innerFace) || matchesRef(bend.outerFace))
      return true;
  if (const std::optional<Cyl> c = CylinderOf(face)) {
    for (const BendRegion& bend : body.bends) {
      if (glm::length(bend.axisDir) < 1e-9)
        continue;
      const glm::dvec3 bd = glm::normalize(bend.axisDir);
      if (std::abs(std::abs(glm::dot(c->axis, bd)) - 1.0) > 1e-4)
        continue;
      const glm::dvec3 d = c->point - bend.axisOrigin;
      if (glm::length(d - glm::dot(d, bd) * bd) < 0.05)
        return true;
    }
  }
  return false;
}

} // namespace

void RayIntervalFaces(const std::vector<Body>& bodies,
                      const glm::dvec3& localOrigin, const glm::dvec3& localDir,
                      double enter, double exit, double probeRadius,
                      AxisFaceHit* outEntry, AxisFaceHit* outExit) {
  if (outEntry)
    *outEntry = {};
  if (outExit)
    *outExit = {};
  const double len = glm::length(localDir);
  if (len < 1e-12)
    return;
  const glm::dvec3 dir = localDir / len;
  glm::dvec3 u =
      glm::abs(dir.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  u = glm::normalize(glm::cross(dir, u));
  const glm::dvec3 v = glm::normalize(glm::cross(dir, u));
  std::vector<glm::dvec3> origins = {localOrigin};
  // How far a crossing may lie from the interval's end and still be its
  // face: the interval was found by rays this far off the axis, and a face
  // tilted up to 45 degrees moves its crossing by at most that much between
  // two of them. On the axis alone the crossing is the end.
  double faceMatch = 1e-3;
  if (probeRadius > 1e-9) {
    const double off = probeRadius * 1.05 + 0.05;
    faceMatch = off;
    origins.push_back(localOrigin + u * off);
    origins.push_back(localOrigin - u * off);
    origins.push_back(localOrigin + v * off);
    origins.push_back(localOrigin - v * off);
  }
  double bestEntryDist = 1e30;
  double bestExitDist = 1e30;
  for (size_t bi = 0; bi < bodies.size(); bi++) {
    const Body& body = bodies[bi];
    if (body.reference || !body.shape.IsValid())
      continue;
    TopTools_IndexedMapOfShape faceMap;
    // TopExp_Explorer order matches elementMap face indices (0-based).
    std::vector<TopoDS_Face> bodyFaces;
    for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next())
      bodyFaces.push_back(TopoDS::Face(ex.Current()));
    const auto indexOf = [&](const TopoDS_Face& f) -> int {
      for (size_t i = 0; i < bodyFaces.size(); i++)
        if (bodyFaces[i].IsSame(f))
          return static_cast<int>(i);
      return -1;
    };
    for (const glm::dvec3& ro : origins) {
      BRepIntCurveSurface_Inter inter;
      inter.Init(body.shape.GetShape(),
                 gp_Lin(gp_Pnt(ro.x, ro.y, ro.z), gp_Dir(dir.x, dir.y, dir.z)),
                 1.0e-6);
      for (; inter.More(); inter.Next()) {
        const double w = inter.W();
        const TopoDS_Face& f = inter.Face();
        const int fi = indexOf(f);
        if (fi < 0)
          continue;
        int into = 0;
        switch (inter.Transition()) {
        case IntCurveSurface_In:
          into = 1;
          break;
        case IntCurveSurface_Out:
          into = -1;
          break;
        default:
          break;
        }
        if (f.Orientation() == TopAbs_REVERSED)
          into = -into;
        const auto populate = [&](AxisFaceHit& hit) {
          hit.bodyIndex = static_cast<int>(bi);
          hit.faceIndex = fi;
          hit.createdBy = body.createdBy;
          if (const std::string* nm = body.elementMap.NameOf(fi))
            hit.elementName = *nm;
          glm::dvec3 fo, fn, fx;
          hit.planar = body.shape.FacePlane(fi, fo, fn, fx);
          if (hit.planar) {
            hit.localNormal = fn;
          } else if (const auto n =
                         FaceOutwardNormal(f, inter.U(), inter.V())) {
            hit.localNormal = *n;
          }
          const gp_Pnt pt = inter.Pnt();
          hit.localPoint = glm::dvec3(pt.X(), pt.Y(), pt.Z());
          hit.distance = w;
          hit.isBend = FaceIsBend(body, f, hit.elementName);
        };
        const double dEnter = std::abs(w - enter);
        if (outEntry && into > 0 && dEnter < faceMatch &&
            dEnter < bestEntryDist) {
          bestEntryDist = dEnter;
          populate(*outEntry);
        }
        const double dExit = std::abs(w - exit);
        if (outExit && into < 0 && dExit < faceMatch && dExit < bestExitDist) {
          bestExitDist = dExit;
          populate(*outExit);
        }
      }
    }
  }
}

} // namespace parts
