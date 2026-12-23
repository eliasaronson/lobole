// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/FilletFeature.h"
#include "core/Measure.h" // InvalidReasons
#include "core/MeasureBlend.h"

#include "cad/OccSignals.h"
#include "common/Logger.h"
#include "core/ElementHistory.h"
#include "core/HeavyBuild.h" // Cancelled

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <ChFi3d.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <array>
#include <cstdio>
#include <map>
#include <numbers>
#include <optional>

FilletFeature::FilletFeature(const std::string& name,
                             std::vector<ElementRef> edges, double radius,
                             EdgeBlendOp op)
    : edges(std::move(edges)), op(op), radius(radius) {
  m_name = name;
}

const char* BlendStopName(BlendStop s) {
  switch (s) {
  case BlendStop::None:
    return "";
  case BlendStop::Bound:
    return "bound";
  case BlendStop::Edges:
    return "edges";
  case BlendStop::Builder:
    return "builder";
  case BlendStop::Fault:
    return "fault";
  case BlendStop::Invalid:
    return "invalid";
  case BlendStop::Gap:
    return "gap";
  case BlendStop::Volume:
    return "volume";
  }
  return "";
}

namespace {

// Where a picked edge ends on a seam between two faces that meet
// tangentially (Measure::SmoothEdges), the seam not one the blend runs on:
// "edge 'E' ends at (x, y, z) on the seam where faces 'A' and 'B' meet
// tangentially", or empty. The end OpenCASCADE's blend builder cannot make
// (a snap hook's flank edge on its root round, a sheet-metal relief's edge
// on the bend's tangent line): it closes it with a vertex whose tolerance
// reaches faces it does not bound, at every size.
std::string TangentSeamAtEnd(const Body& body, const std::vector<int>& indices,
                             const std::vector<std::string>& names) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape vertexEdges;
  TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE, vertexEdges);
  const std::vector<bool> smooth = Measure::SmoothEdges(body);
  const std::vector<topo::BlendContour> contours =
      topo::EdgeBlendContours(body.shape, indices, EdgeBlendOp::Fillet);
  const auto onBlend = [&](int e) {
    if (std::find(indices.begin(), indices.end(), e) != indices.end())
      return true;
    for (const topo::BlendContour& c : contours)
      if (std::find(c.edges.begin(), c.edges.end(), e) != c.edges.end())
        return true;
    return false;
  };
  for (size_t k = 0; k < indices.size(); k++) {
    if (indices[k] < 0 || indices[k] >= edges.Extent())
      continue;
    TopoDS_Vertex ends[2];
    TopExp::Vertices(TopoDS::Edge(edges(indices[k] + 1)), ends[0], ends[1]);
    for (const TopoDS_Vertex& v : ends) {
      if (v.IsNull() || !vertexEdges.Contains(v))
        continue;
      for (const TopoDS_Shape& e : vertexEdges.FindFromKey(v)) {
        const int at = edges.FindIndex(e) - 1;
        if (at < 0 || at >= static_cast<int>(smooth.size()) || !smooth[at] ||
            onBlend(at))
          continue;
        const std::optional<std::array<int, 2>> two =
            Measure::FacesOfEdgeAt(body, at);
        if (!two || (*two)[0] == (*two)[1])
          continue; // a seam of one face, or a degenerated edge
        const std::string* a = body.elementMap.NameOf((*two)[0]);
        const std::string* b = body.elementMap.NameOf((*two)[1]);
        const gp_Pnt p = BRep_Tool::Pnt(v);
        char buf[96];
        std::snprintf(buf, sizeof buf, "(%.3f, %.3f, %.3f)", p.X(), p.Y(),
                      p.Z());
        return "edge '" + names[k] + "' ends at " + buf +
               " on the seam where faces '" + (a ? *a : "?") + "' and '" +
               (b ? *b : "?") + "' meet tangentially";
      }
    }
  }
  return {};
}

// Why a blend at `size` was not kept when the loose watch (Measure::LooseGapAt)
// refused it, for the refusal to say: "at 3.2 mm the fillet left a vertex at
// (x, y, z) whose tolerance of 0.32 mm reaches face 'F', which it does not
// bound", and where picked edges (or edges of their contours) far shorter
// than the size lie near it, those edges and what to do about them. The
// size that fits is then only as large as the shortest of them, and without
// this the refusal said only how small
// (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused). Empty when
// the result leaves no such tolerance.
std::string LooseGapClause(const char* what, double size, const CADShape& built,
                           const ElementMap& builtNames, const Body& input,
                           const std::vector<int>& indices, EdgeBlendOp op) {
  const std::optional<Measure::LooseTolerance> loose =
      Measure::LooseGapAt(built);
  if (!loose)
    return {};
  const glm::dvec3 at = loose->vertexMm.value_or(loose->atMm);
  const std::string* target = loose->targetKind == "face"
                                  ? builtNames.NameOf(loose->targetIndex)
                                  : builtNames.EdgeNameOf(loose->targetIndex);
  char buf[320];
  std::snprintf(buf, sizeof buf,
                "; at %s mm the %s left %s (%.3f, %.3f, %.3f) whose tolerance "
                "of %.3g mm reaches %s '%s', which it does not bound: a solid "
                "that crosses itself there",
                fit::Mm(size).c_str(), what,
                loose->kind == "vertex" ? "a vertex at" : "an edge near", at.x,
                at.y, at.z, loose->toleranceMm, loose->targetKind.c_str(),
                target != nullptr ? target->c_str() : "?");
  std::string out = buf;

  // The edges that make it: on the blend, far shorter than the size, and
  // within reach of the place. A round closes a side much shorter than
  // itself with that vertex (an opening cut as a hull of discs, with sides
  // of micrometres where two discs' points nearly meet).
  std::vector<int> onBlend = indices;
  for (const topo::BlendContour& c :
       topo::EdgeBlendContours(input.shape, indices, op))
    for (const int e : c.edges)
      if (std::find(onBlend.begin(), onBlend.end(), e) == onBlend.end())
        onBlend.push_back(e);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(input.shape.GetShape(), TopAbs_EDGE, edges);
  const TopoDS_Vertex place =
      BRepBuilderAPI_MakeVertex(gp_Pnt(at.x, at.y, at.z)).Vertex();
  struct Short {
    double away, length;
    std::string name;
  };
  std::vector<Short> shorts;
  for (const int e : onBlend) {
    if (e < 0 || e >= edges.Extent())
      continue;
    const TopoDS_Edge& edge = TopoDS::Edge(edges(e + 1));
    if (BRep_Tool::Degenerated(edge))
      continue;
    GProp_GProps props;
    BRepGProp::LinearProperties(edge, props);
    const double length = props.Mass();
    if (length >= 0.1 * size)
      continue;
    BRepExtrema_DistShapeShape dist(place, edge);
    if (!dist.IsDone() || dist.Value() > 2.0 * size)
      continue;
    const std::string* name = input.elementMap.EdgeNameOf(e);
    shorts.push_back({dist.Value(), length, name != nullptr ? *name : "?"});
  }
  if (shorts.empty())
    return out;
  std::sort(shorts.begin(), shorts.end(),
            [](const Short& a, const Short& b) { return a.away < b.away; });
  constexpr size_t kNamed = 4;
  std::vector<std::string> named;
  for (size_t k = 0; k < shorts.size() && k < kNamed; k++) {
    char len[48];
    std::snprintf(len, sizeof len, " (%.3g mm)", shorts[k].length);
    named.push_back("'" + shorts[k].name + "'" + len);
  }
  if (shorts.size() > kNamed)
    named.push_back(std::to_string(shorts.size() - kNamed) + " more");
  std::string list;
  for (size_t k = 0; k < named.size(); k++)
    list += (k == 0 ? "" : k + 1 == named.size() ? " and " : ", ") + named[k];
  out += std::string("; ") + (shorts.size() == 1 ? "edge " : "edges ") + list +
         (shorts.size() == 1 ? " lies" : " lie") +
         " beside it on the blend, far shorter than the " +
         (op == EdgeBlendOp::Chamfer ? "distance" : "radius") +
         ": merge each into its neighbours in the outline that made " +
         (shorts.size() == 1 ? "it" : "them") + ", or leave " +
         (shorts.size() == 1 ? "it" : "them") + " out of the " + what;
  return out;
}

// What the blend builder would make of the picked edges, asked the way it
// asks (ChFi3d_Builder::PerformElement): an edge with a face on one side
// only, a degenerated one, or one whose two faces meet tangentially
// (ChFi3d::IsTangentFaces, OpenCASCADE's own test, so the two cannot
// disagree) starts no blend. When none of them can, the builder threw
// "There are no suitable edges for chamfer or fillet"; this says which edge
// and why. One among others may still be blended as part of another's
// tangent chain, so that is the builder's to answer (topo::EdgeBlendNamed
// refuses an edge it then left out).
std::string EdgeObjection(const Body& body, const std::vector<int>& indices,
                          const std::vector<std::string>& names,
                          const char* what) {
  std::string first;
  const TopoDS_Shape& shape = body.shape.GetShape();
  TopTools_IndexedMapOfShape all;
  TopExp::MapShapes(shape, TopAbs_EDGE, all);
  TopTools_IndexedDataMapOfShapeListOfShape faces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, faces);
  for (size_t k = 0; k < indices.size(); k++) {
    if (indices[k] < 0 || indices[k] + 1 > all.Extent())
      continue;
    const TopoDS_Edge& e = TopoDS::Edge(all(indices[k] + 1));
    const std::string named = std::string(what) + " edge '" + names[k] + "'";
    std::string no;
    if (BRep_Tool::Degenerated(e)) {
      no = named + " is degenerated (a point): there is nothing to round";
      if (first.empty())
        first = no;
      continue;
    }
    // The two faces as ChFi3d_conexfaces takes them.
    TopoDS_Face f1, f2;
    if (const int at = faces.FindIndex(e); at != 0) {
      for (const TopoDS_Shape& f : faces(at)) {
        if (f1.IsNull()) {
          f1 = TopoDS::Face(f);
        } else {
          f2 = TopoDS::Face(f);
          if (!f2.IsSame(f1) || BRep_Tool::IsClosed(e, f1))
            break;
          f2.Nullify();
        }
      }
    }
    if (f1.IsNull() || f2.IsNull())
      no = named + " has a face on one side only: there is nothing to " +
           "round; pick an edge where two faces meet";
    else if (ChFi3d::IsTangentFaces(e, f1, f2))
      no = named + " is where two faces meet tangentially: there is " +
           "nothing to round; pick an edge where they meet at an angle";
    if (no.empty())
      return {}; // this one starts a blend
    if (first.empty())
      first = no;
  }
  return first;
}

} // namespace

namespace {

// A vertex's edges by index, the ones with an extent.
using EdgesAt = std::vector<int>;

// A picked edge chamfered after another it meets.
struct BuiltAfter {
  int later = -1, earlier = -1;
  bool laterConcave = false;
};

// The order of picked edges at the corners where edges of both kinds meet. At a
// corner of three edges one of which is concave and two convex (a pocket's wall
// edge at its rim), or one convex and two concave (a boss's wall edge at its
// foot), the odd one comes after the two alike. BRepFilletAPI_MakeChamfer
// closes such a corner, the odd edge and another added to one build, with a
// freeform patch that follows no bevel's plane and changes with the order the
// edges are added: it reached 0.296 mm past the open face of a shell
// (tools/fuzz.py, seed 7). Which edge is odd is the solid's own, so the order
// is the same however the edges were picked and the part is placed
// (docs/modeling/README.md#a-chamfer-where-a-convex-and-a-concave-edge-meet).
std::vector<BuiltAfter>
OddAfterAlike(const Body& body, const std::vector<int>& indices,
              const std::vector<EdgesAt>& pickedAt,
              const TopTools_IndexedMapOfShape& edges,
              const TopTools_IndexedMapOfShape& vertices) {
  std::vector<BuiltAfter> after;
  if (std::none_of(pickedAt.begin(), pickedAt.end(),
                   [](const EdgesAt& at) { return at.size() >= 2; }))
    return after;
  std::vector<EdgesAt> allAt(pickedAt.size());
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge& e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e))
      continue;
    for (TopExp_Explorer v(e, TopAbs_VERTEX); v.More(); v.Next()) {
      EdgesAt& at = allAt[vertices.FindIndex(v.Current())];
      if (std::find(at.begin(), at.end(), i - 1) == at.end())
        at.push_back(i - 1);
    }
  }
  Measure::BlendProbe probe(body);
  // +1 convex, -1 concave, 0 neither (tangent faces, or one face only).
  const auto kind = [&](int idx) {
    const std::optional<double> angle = probe.Dihedral(idx);
    if (!angle || std::abs(*angle - std::numbers::pi) < 1e-2)
      return 0;
    return *angle < std::numbers::pi ? 1 : -1;
  };
  for (size_t v = 0; v < pickedAt.size(); v++) {
    if (pickedAt[v].size() < 2 || allAt[v].size() != 3)
      continue;
    int sum = 0;
    bool known = true;
    for (int idx : allAt[v]) {
      const int k = kind(idx);
      known = known && k != 0;
      sum += k;
    }
    if (!known || std::abs(sum) == 3)
      continue;
    for (int odd : pickedAt[v])
      if (kind(odd) != sum)
        for (int other : pickedAt[v])
          if (other != odd)
            after.push_back({odd, other, sum > 0});
  }
  return after;
}

// The chamfered edges in the order they are built. A corner where three or
// more of them meet is closed by BRepFilletAPI_MakeChamfer with a plane
// through their ends (a triangle cut off flat), where the bevels' own planes
// meet in a point further out: three distance-3 chamfers at a box corner
// came out 2.25 mm3 short with a face more. Built in stages, every bevel is
// its own plane cut and the corner is mitred, whatever the order: the first
// takes two edges at a vertex, each later one one more. Where a convex and a
// concave edge meet the order is the corner's (OddAfterAlike). One stage, the
// usual case, when no such corner is picked.
std::vector<std::vector<int>> ChamferStages(const Body& body,
                                            const std::vector<int>& indices) {
  if (indices.size() < 2)
    return {indices};
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, edges);
  TopTools_IndexedMapOfShape vertices;
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_VERTEX, vertices);
  const auto endsOf = [&](int idx) {
    TopoDS_Vertex a, b;
    TopExp::Vertices(TopoDS::Edge(edges(idx + 1)), a, b);
    return std::pair{a.IsNull() ? 0 : vertices.FindIndex(a),
                     b.IsNull() ? 0 : vertices.FindIndex(b)};
  };
  std::vector<EdgesAt> pickedAt(static_cast<size_t>(vertices.Extent()) + 1);
  for (int idx : indices) {
    const auto [a, b] = endsOf(idx);
    if (a != 0)
      pickedAt[a].push_back(idx);
    if (b != 0 && b != a)
      pickedAt[b].push_back(idx);
  }
  const std::vector<BuiltAfter> after =
      OddAfterAlike(body, indices, pickedAt, edges, vertices);
  std::vector<std::vector<int>> stages;
  std::vector<int> left = indices;
  while (!left.empty()) {
    // An edge waits while one it is built after is still to come. Where all
    // that is left waits, round a ring of them, the convex edges go first.
    const auto waits = [&](int idx, bool ring) {
      return std::any_of(after.begin(), after.end(), [&](const BuiltAfter& o) {
        return o.later == idx && (!ring || o.laterConcave) &&
               std::find(left.begin(), left.end(), o.earlier) != left.end();
      });
    };
    const bool ring = std::all_of(left.begin(), left.end(),
                                  [&](int idx) { return waits(idx, false); });
    // Two at a vertex in the first stage, which the builder mitres; after
    // it one, since a corner already bevelled takes only one more at a time.
    const int most = stages.empty() ? 2 : 1;
    std::map<int, int> used; // vertex -> edges of this stage on it
    std::vector<int> stage, later;
    for (int idx : left) {
      const auto [a, b] = endsOf(idx);
      if (waits(idx, ring) || (a != 0 && used[a] >= most) ||
          (b != 0 && b != a && used[b] >= most)) {
        later.push_back(idx);
        continue;
      }
      if (a != 0)
        used[a]++;
      if (b != 0 && b != a)
        used[b]++;
      stage.push_back(idx);
    }
    stages.push_back(std::move(stage));
    left = std::move(later);
  }
  return stages;
}

// The edges of `shape` that lie on `original`: what a chamfer at one of its
// ends left of it. Every edge whose ends and middle are on it, to the
// kernel's tolerance, by index in `shape`'s edge map.
std::vector<int> PiecesOf(const TopoDS_Edge& original,
                          const TopoDS_Shape& shape) {
  std::vector<int> out;
  Bnd_Box reach;
  BRepBndLib::Add(original, reach);
  const double tol =
      std::max(10.0 * Precision::Confusion(), BRep_Tool::Tolerance(original));
  reach.Enlarge(tol);
  const auto onOriginal = [&](const gp_Pnt& p) {
    BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(),
                                 original);
    return d.IsDone() && d.Value() <= tol;
  };
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e))
      continue;
    Bnd_Box box;
    BRepBndLib::Add(e, box);
    if (box.IsOut(reach))
      continue;
    BRepAdaptor_Curve c(e);
    const double a = c.FirstParameter(), b = c.LastParameter();
    if (onOriginal(c.Value(a)) && onOriginal(c.Value(0.5 * (a + b))) &&
        onOriginal(c.Value(b)))
      out.push_back(i - 1);
  }
  return out;
}

// The blend without names, for the size search, built as the feature builds
// it: a chamfer in its stages (ChamferStages), each later one on what the
// ones before left of its edges.
CADShape BlendUnnamed(const Body& body, const std::vector<int>& indices,
                      EdgeBlendOp op, double size) {
  if (op != EdgeBlendOp::Chamfer)
    return topo::EdgeBlendUnnamed(body.shape, indices, op, size,
                                  /*merge=*/false);
  const std::vector<std::vector<int>> stages = ChamferStages(body, indices);
  CADShape out = topo::EdgeBlendUnnamed(body.shape, stages[0], op, size,
                                        /*merge=*/false);
  if (stages.size() == 1)
    return out;
  TopTools_IndexedMapOfShape picked;
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, picked);
  for (size_t k = 1; k < stages.size() && out.IsValid(); k++) {
    std::vector<int> at;
    for (int idx : stages[k]) {
      const std::vector<int> left =
          PiecesOf(TopoDS::Edge(picked(idx + 1)), out.GetShape());
      if (left.empty())
        return CADShape();
      at.insert(at.end(), left.begin(), left.end());
    }
    out = topo::EdgeBlendUnnamed(out, at, op, size, /*merge=*/false);
  }
  return out;
}

} // namespace

std::optional<std::array<std::vector<std::vector<int>>, 2>>
FilletPasses(const Body& body, const std::vector<int>& indices) {
  if (indices.size() < 2)
    return std::nullopt;
  Measure::BlendProbe probe(body);
  // +1 convex, -1 concave, 0 neither (tangent faces, or one face only), as
  // OddAfterAlike reads them.
  const auto kind = [&](int idx) {
    const std::optional<double> angle = probe.Dihedral(idx);
    if (!angle || std::abs(*angle - std::numbers::pi) < 1e-2)
      return 0;
    return *angle < std::numbers::pi ? 1 : -1;
  };
  std::vector<int> convex, concave, either;
  std::vector<int> placed;
  for (const topo::BlendContour& c :
       topo::EdgeBlendContours(body.shape, indices, EdgeBlendOp::Fillet)) {
    // A contour is convex when its edges are convex or tangent (a round
    // running on across a smooth seam), concave likewise; one of both
    // kinds, or of tangent edges only, is neither.
    bool hasConvex = false, hasConcave = false;
    std::vector<int> picked;
    for (const int e : c.edges) {
      const int k = kind(e);
      hasConvex = hasConvex || k == 1;
      hasConcave = hasConcave || k == -1;
      if (std::find(indices.begin(), indices.end(), e) != indices.end())
        picked.push_back(e);
    }
    const int all = hasConvex == hasConcave ? 0 : hasConvex ? 1 : -1;
    std::vector<int>& into = all == 1 ? convex : all == -1 ? concave : either;
    for (const int e : picked)
      if (std::find(placed.begin(), placed.end(), e) == placed.end()) {
        into.push_back(e);
        placed.push_back(e);
      }
  }
  // A picked edge no contour took: the builder's to refuse, in one build.
  for (const int e : indices)
    if (std::find(placed.begin(), placed.end(), e) == placed.end())
      return std::nullopt;
  if (convex.empty() || concave.empty())
    return std::nullopt;
  // In the body's edge order, whatever order they were picked in.
  for (std::vector<int>* v : {&convex, &concave, &either})
    std::sort(v->begin(), v->end());
  std::vector<int> convexFirst = convex, concaveFirst = concave;
  convexFirst.insert(convexFirst.end(), either.begin(), either.end());
  concaveFirst.insert(concaveFirst.end(), either.begin(), either.end());
  std::sort(convexFirst.begin(), convexFirst.end());
  std::sort(concaveFirst.begin(), concaveFirst.end());
  return std::array<std::vector<std::vector<int>>, 2>{
      std::vector<std::vector<int>>{convexFirst, concave},
      std::vector<std::vector<int>>{concaveFirst, convex}};
}

TwoPasses TryTwoPasses(const std::function<bool(PassOrder, int)>& pass,
                       const std::function<bool()>& stop) {
  TwoPasses out;
  for (const PassOrder order :
       {PassOrder::ConvexFirst, PassOrder::ConcaveFirst})
    for (int k = 0; k < 2; k++) {
      if (stop()) {
        out.stopped = true;
        return out;
      }
      ++out.passes;
      if (!pass(order, k))
        break; // this order fails: the next
      if (k == 1) {
        out.kept = order;
        return out;
      }
    }
  return out;
}

std::string FilletFeature::WhyRefusedOn(const std::vector<Body>& input,
                                        const Document& doc) const {
  (void)doc;
  if (edges.empty())
    return {};
  const char* what = op == EdgeBlendOp::Chamfer ? "chamfer" : "fillet";
  for (const ElementRef& ref : edges)
    if (ref.featureId != edges[0].featureId)
      return "all edges of one blend must belong to the same body";
  std::string why;
  const Body* body = topo::FindOwningBodyOfAll(
      input, edges, topo::ElementKind::Edge, "edge", &why);
  if (body == nullptr)
    return why;
  std::vector<int> indices;
  std::vector<std::string> names;
  for (const ElementRef& ref : edges) {
    indices.push_back(*body->elementMap.ResolveEdge(ref.name));
    names.push_back(ref.name);
  }
  if (std::string no = EdgeObjection(*body, indices, names, what); !no.empty())
    return no;
  if (!(radius > 1e-9))
    return std::string(what) + " radius must be positive";
  // The edges added to the blend builder, not built: its tangent-chain walk
  // and the contours it takes them into, in milliseconds where the build
  // can take seconds (the fuzz/30 chain it could not follow round a seam).
  return topo::EdgeBlendRefusal(body->shape, body->elementMap, indices, op,
                                radius);
}

namespace {
// A face the builder meets with a numerical intersection rather than a
// closed form: a spline's extrusion, a B-spline or Bezier patch, an offset.
bool FreeForm(const TopoDS_Face& face) {
  switch (BRepAdaptor_Surface(face, false).GetType()) {
  case GeomAbs_Plane:
  case GeomAbs_Cylinder:
  case GeomAbs_Cone:
  case GeomAbs_Sphere:
  case GeomAbs_Torus:
    return false;
  default:
    return true;
  }
}
} // namespace

// Measured on a 6 mm wrench drawn with splines: eleven outline edges, ten of
// them beside an extruded spline, built in about 2 s on a P-core of the
// development machine (0.2 s an edge), where a box's twelve edges take
// about a hundredth of a second each. An edge is costed as free-form when a
// face along it or at either end is one: its corners are where the time
// goes. One build is estimated; a size that does not fit costs several.
double FilletFeature::BuildCostS(const std::vector<Body>& input,
                                 const printfit::Process* print) const {
  (void)print;
  if (edges.empty())
    return 0.0;
  const Body* body = nullptr;
  for (const Body& b : input)
    if (b.createdBy == edges[0].featureId &&
        std::all_of(edges.begin(), edges.end(), [&](const ElementRef& r) {
          return b.elementMap.ResolveEdge(r.name).has_value();
        }))
      body = &b;
  if (body == nullptr)
    return 0.0; // fails at once on the frame, naming what is gone
  constexpr double kAnalyticS = 0.01, kFreeFormS = 0.2;
  const TopoDS_Shape& shape = body->shape.GetShape();
  TopTools_IndexedMapOfShape all;
  TopExp::MapShapes(shape, TopAbs_EDGE, all);
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces, vertexFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_FACE, vertexFaces);
  const auto anyFreeForm = [](const TopTools_ListOfShape& faces) {
    for (const TopoDS_Shape& f : faces)
      if (FreeForm(TopoDS::Face(f)))
        return true;
    return false;
  };
  double cost = 0.0;
  for (const ElementRef& ref : edges) {
    const int idx = *body->elementMap.ResolveEdge(ref.name);
    if (idx < 0 || idx >= all.Extent())
      continue;
    const TopoDS_Edge edge = TopoDS::Edge(all.FindKey(idx + 1));
    bool freeForm =
        edgeFaces.Contains(edge) && anyFreeForm(edgeFaces.FindFromKey(edge));
    TopoDS_Vertex a, b;
    TopExp::Vertices(edge, a, b);
    for (const TopoDS_Vertex& v : {a, b})
      if (!freeForm && !v.IsNull() && vertexFaces.Contains(v))
        freeForm = anyFreeForm(vertexFaces.FindFromKey(v));
    cost += freeForm ? kFreeFormS : kAnalyticS;
  }
  return cost;
}

bool FilletFeature::Execute(RegenContext& ctx) {
  stoppedBy = BlendStop::Edges; // until a build says otherwise
  if (edges.empty()) {
    stoppedBy = BlendStop::None;
    return true; // previewing: no edges picked yet, nothing to do
  }
  const char* what = op == EdgeBlendOp::Chamfer ? "chamfer" : "fillet";

  const uint64_t bodyFeature = edges[0].featureId;
  for (const ElementRef& ref : edges) {
    if (ref.featureId != bodyFeature) {
      SetError("all edges of one blend must belong to the same body");
      return false;
    }
  }
  // The one body whose map names the edges: a pattern's copies and a split's
  // pieces share the createdBy, and the first of them is not always it.
  // Every name that is gone (deleted entity, consumed edge) is a first-class
  // failure with reattach, never a silent renumber.
  std::string why;
  Body* body = topo::FindOwningBodyOfAll(ctx, edges, topo::ElementKind::Edge,
                                         "edge", &why);
  if (body == nullptr) {
    SetError(why);
    return false;
  }
  // An edge that is more or less than was picked is refused, never blended
  // as it now is (docs/modeling/toponaming.md#pick-counts) -- unless the
  // builder's tangent chain takes in the other pieces anyway, which builds
  // the same solid.
  topo::PickCheck check;
  check.what = "edge";
  check.verb = op == EdgeBlendOp::Chamfer ? "chamfer" : "blend";
  check.field = "edges";
  check.absorbs = [&](int resolved, const std::vector<int>& others) {
    for (const topo::BlendContour& c :
         topo::EdgeBlendContours(body->shape, {resolved}, op)) {
      if (std::find(c.edges.begin(), c.edges.end(), resolved) == c.edges.end())
        continue;
      return std::all_of(others.begin(), others.end(), [&](int e) {
        return std::find(c.edges.begin(), c.edges.end(), e) != c.edges.end();
      });
    }
    return false;
  };
  RepickHint repick;
  if (const std::string changed = topo::PickCountChanged(
          ctx, *body, edges, topo::ElementKind::Edge, check, &repick);
      !changed.empty()) {
    SetError(changed, std::move(repick));
    return false;
  }
  std::vector<int> indices;
  std::vector<std::string> names;
  for (const ElementRef& ref : edges) {
    indices.push_back(*body->elementMap.ResolveEdge(ref.name));
    names.push_back(ref.name);
  }

  if (radius <= 1e-9) {
    SetError(std::string(what) + " radius must be positive");
    return false;
  }
  if (std::string no = EdgeObjection(*body, indices, names, what);
      !no.empty()) {
    SetError(no);
    return false;
  }

  // A size past a bound that refuses (fit::Refuses) is not built: the
  // builder's own failure far past the limit was most of what a refusal
  // cost (docs/modeling/README.md#bounds-that-refuse).
  const double asked = radius.value;
  const std::optional<fit::Bound> past = fit::RefusingBound(
      fit::RefusingBounds(*body, indices, op,
                          asked / (1.0 + fit::kRefuseMargin)),
      asked);
  // The body with the splits the blend meets merged
  // (docs/modeling/README.md#a-blend-beside-a-split): what a blend the
  // builder fails on as it is builds on, and what the size that fits
  // measures; EdgeBlendNamed merges its own copy the same way.
  std::vector<int> onBase;
  const Body base = topo::BlendBody(*body, indices, op, onBase);
  // What a blend of these edges can move the volume (fit::ReachOf), over
  // the builder's contours: measured once, at the first result to hold to
  // it (docs/modeling/README.md#a-blend-moves-the-volume-it-can).
  std::optional<std::optional<std::vector<fit::EdgeReach>>> reach;
  const auto wrongVolume = [&](const CADShape& built, double size) {
    if (!reach) {
      std::vector<int> all = onBase;
      for (const topo::BlendContour& c :
           topo::EdgeBlendContours(base.shape, onBase, op))
        for (const int e : c.edges)
          if (std::find(all.begin(), all.end(), e) == all.end())
            all.push_back(e);
      reach = fit::ReachOf(base, all);
    }
    if (!*reach)
      return std::string();
    return fit::VolumeObjection(op, size, base.shape, built,
                                fit::ReachAt(**reach, op, size));
  };
  ElementMap map;
  std::string error;
  topo::EdgeBlendFailure failure;
  CADShape result;
  // Why a built result is not kept, or empty: invalid (the blend builder
  // reported success on blends that crossed themselves, and the part went
  // on with a body check_geometry called invalid, tools/fuzz.py), or valid
  // and of a volume no blend of the size reaches (the tee of two tubes at
  // R0.143 built 773 mm3 on).
  BlendStop unkeptBy = BlendStop::None;
  const auto unkept = [&](const CADShape& built, double size) -> std::string {
    unkeptBy = BlendStop::Invalid;
    if (const std::string bad = Measure::InvalidReasons(built); !bad.empty())
      return std::string(what) + " produced an invalid solid (" + bad + ")";
    // Valid to BRepCheck and wrong: a round ending where two faces meet
    // tangentially (a snap hook's flank on its root round) left a vertex
    // whose tolerance spans the end the builder could not make
    // (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused).
    unkeptBy = BlendStop::Gap;
    if (const std::string gap = Measure::LooseGapLeft(base.shape, built);
        !gap.empty())
      return std::string(what) + " left a solid that crosses itself (" + gap +
             ")";
    // Valid, touching nothing, and open: where the builder could not close
    // the blend's end it left edges that miss each other by a gap its
    // tolerances cover, and a STEP round trip, a boolean through the gap or
    // the mesh then loses volume
    // (docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused).
    if (const std::string grew =
            Measure::ToleranceGrowth({base.shape}, {built});
        !grew.empty())
      return std::string(what) + " " + grew;
    unkeptBy = BlendStop::Volume;
    return wrongVolume(built, size);
  };
  // One stage of a blend built in stages onto `out`: the first stage's edges
  // are the body's own; a later stage's are what the stages before it left
  // of the picked ones -- shortened at the corner, and named afresh, so they
  // are found by place, on the edge they were cut from. A chamfer's stages
  // (ChamferStages) and a mixed fillet's passes (FilletPasses) both.
  TopTools_IndexedMapOfShape pickedEdges;
  TopExp::MapShapes(body->shape.GetShape(), TopAbs_EDGE, pickedEdges);
  const auto stageOnto = [&](CADShape& out, ElementMap& named,
                             const std::vector<int>& stage, bool first,
                             bool merge, std::string& err,
                             topo::EdgeBlendFailure& fail) {
    std::vector<int> at;
    if (first) {
      at = stage;
    } else {
      for (int idx : stage) {
        const std::vector<int> left =
            PiecesOf(TopoDS::Edge(pickedEdges(idx + 1)), out.GetShape());
        if (left.empty()) {
          const std::string* name = body->elementMap.EdgeNameOf(idx);
          err = std::string(what) + " edge '" +
                (name != nullptr ? *name : "?") + "' was consumed by the " +
                what + "s built before it at a corner they share";
          out = CADShape();
          return false;
        }
        at.insert(at.end(), left.begin(), left.end());
      }
    }
    ElementMap next;
    out = topo::EdgeBlendNamed(out, named, at, op, radius, GetId(), next, &err,
                               &fail, merge);
    named = std::move(next);
    return out.IsValid();
  };
  // The blend at the asked size, its splits merged or (`merge` false) the
  // body as it is.
  const auto blendAt = [&](bool merge, ElementMap& named, std::string& err,
                           topo::EdgeBlendFailure& fail) -> CADShape {
    if (op != EdgeBlendOp::Chamfer)
      return topo::EdgeBlendNamed(body->shape, body->elementMap, indices, op,
                                  radius, GetId(), named, &err, &fail, merge);
    // In stages (ChamferStages).
    const std::vector<std::vector<int>> stages = ChamferStages(*body, indices);
    CADShape out = body->shape;
    named = body->elementMap;
    for (size_t k = 0; k < stages.size(); k++)
      if (!stageOnto(out, named, stages[k], k == 0, merge, err, fail))
        return CADShape();
    return out;
  };
  // First on the body as it is, which is what a blend that builds there
  // has always built, names and all; only where that is not kept and the
  // blend meets a split is it built on the merged copy, whose merged faces
  // take one piece's name (a revolve's two coplanar caps rounded together
  // left a later feature on the other cap's name with nothing to find).
  const bool merges = !base.shape.GetShape().IsSame(body->shape.GetShape());
  std::string cause;
  if (past) {
    cause = past->why;
    stoppedBy = BlendStop::Bound;
  } else {
    const unsigned faults = occsig::FaultCount();
    result = blendAt(false, map, error, failure);
    if (result.IsValid()) {
      cause = unkept(result, asked);
      stoppedBy = unkeptBy;
    }
    if (merges && (!result.IsValid() || !cause.empty())) {
      ElementMap merged;
      std::string err;
      topo::EdgeBlendFailure fail;
      CADShape r = blendAt(true, merged, err, fail);
      std::string why = r.IsValid() ? unkept(r, asked) : std::string();
      if (r.IsValid() || !result.IsValid()) {
        // What the merged copy said: it is the faces as they are.
        fail.atBuild = fail.atBuild || failure.atBuild;
        result = std::move(r);
        map = std::move(merged);
        error = err.empty() ? error : err;
        failure = fail;
        cause = std::move(why);
        stoppedBy = unkeptBy;
      }
    }
    if (!result.IsValid()) {
      cause = error.empty() ? std::string(what) + " failed" : error;
      if (!failure.atBuild) {
        // The edges, not the size: no size would build.
        SetError(cause);
        stoppedBy = BlendStop::Edges;
        LOG_ERROR("FilletFeature '{}': {}", m_name, GetError());
        return false;
      }
      stoppedBy = occsig::FaultCount() != faults ? BlendStop::Fault
                                                 : BlendStop::Builder;
    } else if (cause.empty()) {
      stoppedBy = BlendStop::None;
      body->shape = std::move(result);
      body->elementMap = std::move(map);
      // Built as the builder walks it: past a crease nobody picked, said
      // (docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so).
      if (!failure.runOn.empty())
        SetWarning(failure.runOn);
      return true;
    }
    // Not kept in one build, its edges convex and concave: in two passes,
    // the convex rounds first, then the concave first, before any size
    // (docs/modeling/README.md#a-mixed-fillet-is-tried-in-two-passes). The
    // same edges at the same radius, held to the same checks. Bounded by its
    // count of builds, at most four, and never by a clock: what is kept
    // here is the body, and a body must not depend on how fast it was built.
    if (op == EdgeBlendOp::Fillet)
      if (const auto passes = FilletPasses(*body, indices)) {
        LOG_INFO("FilletFeature '{}': one build not kept; in two passes, "
                 "{} convex and {} concave edges",
                 m_name, (*passes)[0][0].size(), (*passes)[0][1].size());
        CADShape out;
        ElementMap named;
        std::string err;
        topo::EdgeBlendFailure fail;
        const TwoPasses tried = TryTwoPasses(
            [&](PassOrder order, int k) {
              const auto& stages =
                  (*passes)[order == PassOrder::ConvexFirst ? 0 : 1];
              if (k == 0) {
                out = body->shape;
                named = body->elementMap;
                fail = {};
              }
              const char* first =
                  order == PassOrder::ConvexFirst ? "convex" : "concave";
              const auto& edgesNow = stages[static_cast<size_t>(k)];
              if (!stageOnto(out, named, edgesNow, k == 0, merges, err, fail)) {
                LOG_INFO("FilletFeature '{}': {} first, pass {} of {} edges "
                         "did not build: {}",
                         m_name, first, k + 1, edgesNow.size(), err);
                return false;
              }
              if (k == 0)
                return true;
              const std::string no = unkept(out, asked);
              if (!no.empty())
                LOG_INFO("FilletFeature '{}': {} first, not kept: {}", m_name,
                         first, no);
              return no.empty();
            },
            [] { return heavy::Cancelled(); });
        if (tried.kept) {
          stoppedBy = BlendStop::None;
          body->shape = std::move(out);
          body->elementMap = std::move(named);
          SetWarning(*tried.kept == PassOrder::ConvexFirst
                         ? "built in two passes, the convex rounds first (one "
                           "build of all of them fails); for the other corner "
                           "make two Fillets, the concave first"
                         : "built in two passes, the concave rounds first (one "
                           "build of all of them fails, as do the convex "
                           "rounds first); for the other corner make two "
                           "Fillets, the convex first");
          return true;
        }
      }
  }

  // The size does not fit: say the one that does
  // (docs/modeling/README.md#the-size-that-fits).
  std::optional<fit::Answer> answer =
      fitMemo.For(body->shape, indices, static_cast<int>(op), asked);
  if (!answer) {
    // Past a refusing bound it is the seed: the least that refuses, and
    // nothing above it builds. Measuring every face as well cost more than
    // the one build under it (100 rims of a plate: 0.35 s against 0.3 s).
    const std::optional<fit::Bound> least =
        past ? past : fit::Least(fit::BlendBounds(base, onBase, op));
    const auto builds = [&](double size) {
      // A size builds as the feature builds it: on the body as it is,
      // or else on the merged copy; the copy first, which builds more.
      const CADShape built = BlendUnnamed(base, onBase, op, size);
      if (built.IsValid() && unkept(built, size).empty())
        return true;
      if (!merges)
        return false;
      const CADShape asIs = BlendUnnamed(*body, indices, op, size);
      return asIs.IsValid() && unkept(asIs, size).empty();
    };
    const auto stop = [] { return heavy::Cancelled(); };
    answer = fit::LargestThatBuilds(
        asked, least, builds, stop,
        // A bound OpenCASCADE has been seen to build past is a first
        // guess, and the search goes on above it when it builds.
        {.seedIsBound = least && fit::Refuses(least->kind)});
    // The search assumes what fails above fails below. Where the builder
    // is not consistent, say so, with a size that builds.
    fit::ProbeOutside(*answer, builds, stop,
                      least && fit::Refuses(least->kind)
                          ? std::optional<double>(least->size)
                          : std::nullopt);
    fitMemo = fit::Memo{body->shape, indices, static_cast<int>(op), *answer};
  }
  // Nothing builds on several edges: which of them stop it, each blended
  // alone at the least size tried -- "these edges" names none, and one
  // edge of thirty is what to leave out.
  // A subset is judged as the search judges the whole set: on the merged
  // copy first, then on the body as it is, and kept only as the feature
  // keeps a result (valid, of a volume its blends reach).
  const auto subsetBuilds = [&](const std::vector<size_t>& ks, double size) {
    std::vector<int> onB, asIs;
    for (const size_t k : ks) {
      if (k < onBase.size())
        onB.push_back(onBase[k]);
      asIs.push_back(indices[k]);
    }
    if (onB.size() == ks.size()) {
      const CADShape built = BlendUnnamed(base, onB, op, size);
      if (built.IsValid() && unkept(built, size).empty())
        return true;
    }
    if (!merges && onB.size() == ks.size())
      return false;
    const CADShape built = BlendUnnamed(*body, asIs, op, size);
    return built.IsValid() && unkept(built, size).empty();
  };
  std::string culprits;
  if (!answer->fits && !answer->alsoBuilds && !answer->stopped &&
      answer->fails < asked)
    culprits = fit::StoppingEdges(
        names, answer->fails,
        [&](size_t k) { return subsetBuilds({k}, answer->fails); },
        [] { return heavy::Cancelled(); }, 64,
        [&](const std::vector<size_t>& ks) {
          return subsetBuilds(ks, answer->fails);
        });
  // Nothing builds, every size leaving a solid that crosses itself where a
  // picked edge ends on a tangent seam: that end is what to change.
  std::string seam;
  if (!past && !answer->fits && !answer->alsoBuilds && !answer->stopped &&
      culprits.empty() && cause.find("crosses itself") != std::string::npos)
    seam = TangentSeamAtEnd(*body, indices, names);
  if (!seam.empty())
    SetError(std::string(what) + " of " + seam +
                 ", and OpenCASCADE's blend builder cannot end a " + what +
                 " there at any size (down to " + fit::Mm(answer->fails) +
                 " mm, each " + cause + "); make the " + what +
                 " before the faces that meet there, or leave that edge sharp",
             fit::HintOf(*answer));
  else if (past)
    SetError(fit::BoundSentence(op, *answer, *past, failure.places) + culprits,
             fit::BoundHint(*answer));
  else
    SetError(
        fit::Sentence(op, *answer, failure.places, cause) + culprits +
            (result.IsValid() &&
                     cause.find("crosses itself") != std::string::npos
                 ? LooseGapClause(what, asked, result, map, *body, indices, op)
             // Why the size asked was not kept, where a size that fits says
             // nothing about it: a gap the blend left open.
             : cause.find("close a gap") != std::string::npos
                 ? "; at " + fit::Mm(asked) + " mm the " + cause
                 : std::string()),
        fit::HintOf(*answer));
  LOG_ERROR("FilletFeature '{}': {}", m_name, GetError());
  return false;
}
