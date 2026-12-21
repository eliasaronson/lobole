// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/ElementHistory.h"
#include "cad/OccSignals.h"

#include "core/ElementOrigin.h"
#include "core/PlanarCorners.h"

#include "cad/KernelThreads.h" // LockBlendBuilder
#include "cad/NonDestructiveBoolean.h"
#include "common/Logger.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepTools_History.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Precision.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace topo {

namespace {

// One boolean operand: its shape and the names it carries (may be empty).
struct NamedInput {
  const TopoDS_Shape& shape;
  const ElementMap& map;
};

// Every face and edge of `shape`, in the index order ElementMap uses.
void MapSubshapes(const TopoDS_Shape& shape, TopTools_IndexedMapOfShape& faces,
                  TopTools_IndexedMapOfShape& edges) {
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
}

// Writes `name` for `sub` (a face or edge of the result) into `out`, keyed by
// the result's index maps. First writer wins: inputs are processed target
// first, tool second, index order within each, so collisions (e.g. both
// operands generating the same section edge) resolve deterministically.
struct Placer {
  const TopTools_IndexedMapOfShape& resFaces;
  const TopTools_IndexedMapOfShape& resEdges;
  ElementMap& out;

  void operator()(const TopoDS_Shape& sub, const std::string& name) const {
    if (sub.ShapeType() == TopAbs_FACE) {
      const int idx = resFaces.FindIndex(sub) - 1;
      if (idx >= 0) {
        out.names.try_emplace(idx, name);
      }
    } else if (sub.ShapeType() == TopAbs_EDGE) {
      const int idx = resEdges.FindIndex(sub) - 1;
      if (idx >= 0) {
        out.edgeNames.try_emplace(idx, name);
      }
    }
  }
};

// The results one input became, when it became several of one kind: each
// placed under `base` for now, and told apart by QualifyPieces once every
// history name is down.
struct PieceGroup {
  std::string base;
  TopAbs_ShapeEnum type;
  std::vector<int> members; // result indices, ascending
};

// Places every shape of `list` under `base`. A 1->N fan-out is recorded as a
// group per kind (faces, edges) for QualifyPieces.
void PlaceAll(const TopTools_ListOfShape& list, const std::string& base,
              const Placer& place, const TopTools_IndexedMapOfShape& resFaces,
              const TopTools_IndexedMapOfShape& resEdges,
              std::vector<PieceGroup>& groups) {
  if (list.Extent() == 1) {
    place(list.First(), base);
    return;
  }
  PieceGroup faces{base, TopAbs_FACE, {}}, edges{base, TopAbs_EDGE, {}};
  for (const TopoDS_Shape& s : list) {
    const bool face = s.ShapeType() == TopAbs_FACE;
    const int idx = (face ? resFaces : resEdges).FindIndex(s) - 1;
    if (idx < 0)
      continue;
    place(s, base);
    (face ? faces : edges).members.push_back(idx);
  }
  for (PieceGroup* g : {&faces, &edges}) {
    std::sort(g->members.begin(), g->members.end());
    g->members.erase(std::unique(g->members.begin(), g->members.end()),
                     g->members.end());
    if (g->members.size() > 1)
      groups.push_back(std::move(*g));
  }
}

// Names each group's pieces by the faces only they touch
// (docs/modeling/toponaming.md#split-pieces): a face piece's bounds are the
// named faces sharing an edge with it, an edge piece's the named faces at
// its end vertices that do not contain it, each entered by its PieceStem.
// A piece's qualifier is its bounds less those every piece of the group
// has; pieces nothing tells apart are numbered in result order.
void QualifyPieces(const std::vector<PieceGroup>& groups,
                   const TopoDS_Shape& result,
                   const TopTools_IndexedMapOfShape& resFaces,
                   const TopTools_IndexedMapOfShape& resEdges,
                   ElementMap& out) {
  if (groups.empty())
    return;
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces, vertexFaces;
  TopExp::MapShapesAndAncestors(result, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  TopExp::MapShapesAndAncestors(result, TopAbs_VERTEX, TopAbs_FACE,
                                vertexFaces);
  const auto faceStem = [&](const TopoDS_Shape& f) -> const std::string* {
    const int i = resFaces.FindIndex(f) - 1;
    return i >= 0 ? out.NameOf(i) : nullptr;
  };
  for (const PieceGroup& g : groups) {
    const bool faces = g.type == TopAbs_FACE;
    auto& names = faces ? out.names : out.edgeNames;
    std::vector<int> live;
    for (const int m : g.members)
      if (const auto it = names.find(m);
          it != names.end() && it->second == g.base)
        live.push_back(m);
    if (live.size() < 2)
      continue;
    const std::string own = PieceStem(g.base);
    std::vector<std::set<std::string>> bounds(live.size());
    for (size_t k = 0; k < live.size(); k++) {
      const auto add = [&](const TopoDS_Shape& f) {
        if (const std::string* n = faceStem(f)) {
          std::string stem = PieceStem(*n);
          if (stem != own)
            bounds[k].insert(std::move(stem));
        }
      };
      if (faces) {
        const TopoDS_Shape& face = resFaces(live[k] + 1);
        TopTools_IndexedMapOfShape boundary;
        TopExp::MapShapes(face, TopAbs_EDGE, boundary);
        for (int e = 1; e <= boundary.Extent(); e++)
          if (const int at = edgeFaces.FindIndex(boundary(e)); at > 0)
            for (const TopoDS_Shape& f : edgeFaces(at))
              if (!f.IsSame(face))
                add(f);
      } else {
        const TopoDS_Shape& edge = resEdges(live[k] + 1);
        const int at = edgeFaces.FindIndex(edge);
        const auto holds = [&](const TopoDS_Shape& f) {
          if (at <= 0)
            return false;
          for (const TopoDS_Shape& h : edgeFaces(at))
            if (h.IsSame(f))
              return true;
          return false;
        };
        TopTools_IndexedMapOfShape ends;
        TopExp::MapShapes(edge, TopAbs_VERTEX, ends);
        for (int v = 1; v <= ends.Extent(); v++)
          if (const int vi = vertexFaces.FindIndex(ends(v)); vi > 0)
            for (const TopoDS_Shape& f : vertexFaces(vi))
              if (!holds(f))
                add(f);
      }
    }
    std::set<std::string> shared = bounds.front();
    for (size_t k = 1; k < bounds.size(); k++) {
      std::set<std::string> both;
      std::set_intersection(shared.begin(), shared.end(), bounds[k].begin(),
                            bounds[k].end(), std::inserter(both, both.begin()));
      shared = std::move(both);
    }
    // Each piece's qualifier; "" for one nothing of its own tells apart.
    std::vector<std::string> quals(live.size());
    std::map<std::string, int> uses;
    for (size_t k = 0; k < live.size(); k++) {
      for (const std::string& b : bounds[k])
        if (!shared.count(b))
          quals[k] += (quals[k].empty() ? "" : "|") + b;
      uses[quals[k]]++;
    }
    std::map<std::string, int> next;
    for (size_t k = 0; k < live.size(); k++) {
      std::string name =
          g.base + (quals[k].empty() ? "" : "[" + quals[k] + "]");
      if (quals[k].empty() || uses[quals[k]] > 1)
        name += "." + std::to_string(next[quals[k]]++);
      names[live[k]] = std::move(name);
    }
  }
}

// No two faces, and no two edges, share a name: the first (lowest index)
// keeps it, every later one takes the next free ".<i>".
void MakeNamesUnique(std::map<int, std::string>& names) {
  std::set<std::string> seen;
  std::map<std::string, int> dup;
  for (const auto& [i, n] : names)
    if (!seen.insert(n).second)
      dup[n] = 1;
  if (dup.empty())
    return;
  std::set<std::string> first;
  for (auto& [i, n] : names) {
    const auto d = dup.find(n);
    if (d == dup.end() || first.insert(n).second)
      continue;
    std::string renamed;
    do
      renamed = n + "." + std::to_string(d->second++);
    while (seen.count(renamed));
    seen.insert(renamed);
    n = std::move(renamed);
  }
}

// The core rewrite: input MappedNames -> result ElementMap, driven by a
// normalized BRepTools_History plus the boolean's section edges (empty list
// for non-boolean ops), finished by the U/L fallback passes.
ElementMap PropagateNames(const std::vector<NamedInput>& inputs,
                          const BRepTools_History& hist,
                          const TopTools_ListOfShape& seamEdges,
                          const TopoDS_Shape& result, uint64_t featureTag) {
  ElementMap out;
  TopTools_IndexedMapOfShape resFaces, resEdges;
  MapSubshapes(result, resFaces, resEdges);
  const Placer place{resFaces, resEdges, out};

  const std::string tag = std::to_string(featureTag);
  const std::string mTag = ";M" + tag;
  const std::string gTag = ";G" + tag;
  std::vector<PieceGroup> groups;

  // History pass: survivor keeps its name; Modified appends M; Generated
  // appends G (booleans: a pierced face *generates* its section edges, a
  // fillet spine edge generates its blend face); removed-with-nothing-else
  // names simply die, so references to them fail — the intended signal.
  for (const NamedInput& input : inputs) {
    TopTools_IndexedMapOfShape faces, edges;
    MapSubshapes(input.shape, faces, edges);
    auto propagate = [&](const TopoDS_Shape& sub, const std::string& name) {
      const TopTools_ListOfShape& mods = hist.Modified(sub);
      if (mods.IsEmpty() && !hist.IsRemoved(sub)) {
        place(sub, name); // survivor: identity preserved for free
      } else if (!mods.IsEmpty()) {
        PlaceAll(mods, name + mTag, place, resFaces, resEdges, groups);
      }
      const TopTools_ListOfShape& gens = hist.Generated(sub);
      if (!gens.IsEmpty()) {
        PlaceAll(gens, name + gTag, place, resFaces, resEdges, groups);
      }
    };
    for (const auto& [faceIdx, name] : input.map.names) {
      if (faceIdx >= 0 && faceIdx + 1 <= faces.Extent()) {
        propagate(faces(faceIdx + 1), name);
      }
    }
    for (const auto& [edgeIdx, name] : input.map.edgeNames) {
      if (edgeIdx >= 0 && edgeIdx + 1 <= edges.Extent()) {
        propagate(edges(edgeIdx + 1), name);
      }
    }
  }

  // Boolean section edges history did not reach: "<tag>/seam<i>".
  int seam = 0;
  for (const TopoDS_Shape& e : seamEdges) {
    // A section edge handed back by the maker may itself have been modified.
    const TopTools_ListOfShape& mods = hist.Modified(e);
    if (mods.IsEmpty()) {
      place(e, tag + "/seam" + std::to_string(seam++));
    } else {
      for (const TopoDS_Shape& m : mods) {
        place(m, tag + "/seam" + std::to_string(seam++));
      }
    }
  }

  QualifyPieces(groups, result, resFaces, resEdges, out);

  // An input edge's aliases (ElementMap::edgeAliases) follow whatever its
  // name became: a result edge named `<name>...` (the same edge, ;M, ;G, a
  // qualified piece) answers to `<alias>...` too, so a reference saved
  // under the other face's U name follows the edge as far as its name does.
  std::map<std::string, std::vector<std::string>> aliasesOf;
  for (const NamedInput& input : inputs) {
    for (const auto& [alias, edgeIdx] : input.map.edgeAliases) {
      if (const std::string* n = input.map.EdgeNameOf(edgeIdx)) {
        aliasesOf[*n].push_back(alias);
      }
    }
  }
  if (!aliasesOf.empty()) {
    for (const auto& [idx, name] : out.edgeNames) {
      size_t cut = name.size();
      while (true) {
        const auto it = aliasesOf.find(name.substr(0, cut));
        if (it != aliasesOf.end()) {
          for (const std::string& alias : it->second) {
            out.edgeAliases.try_emplace(alias + name.substr(cut), idx);
          }
          break;
        }
        const size_t at =
            cut == 0 ? std::string::npos : name.rfind(';', cut - 1);
        if (at == std::string::npos) {
          break;
        }
        cut = at;
      }
    }
  }
  return out;
}

// Where an edge is, for the U pass's order: from its geometry alone, never
// from the order a builder handed the face back (which follows shape
// addresses, and so the process's allocation history). Every length is
// quantized to kUGrid, well above the kernel's noise, so two runs that agree
// to the kernel's tolerance give the same key. `mid` is the point at the
// curve's parameter midpoint; the rest -- length, curve type, the two end
// points as an unordered pair -- is only computed (`full`) for edges whose
// midpoints tie, which on a valid face is rare.
// const, not constexpr: Precision::Confusion() is constexpr only from OCC
// 7.8, and Ubuntu 24.04 ships 7.6.
const double kUGrid = Precision::Confusion() * 100.0;

using GridPoint = std::array<long long, 3>;

GridPoint Quantize(const gp_Pnt& p) {
  return {std::llround(p.X() / kUGrid), std::llround(p.Y() / kUGrid),
          std::llround(p.Z() / kUGrid)};
}

struct EdgeKey {
  GridPoint mid{};
  bool full = false;
  long long length = 0;
  int curveType = 0;
  GridPoint end0{}, end1{}; // end0 <= end1: orientation does not matter

  [[nodiscard]] auto Tail() const {
    return std::tie(length, curveType, end0, end1);
  }
};

GridPoint VertexPoint(const TopoDS_Vertex& v) {
  return v.IsNull() ? GridPoint{} : Quantize(BRep_Tool::Pnt(v));
}

EdgeKey MidKey(const TopoDS_Edge& e) {
  EdgeKey k;
  if (BRep_Tool::Degenerated(e)) { // a pole: no 3D curve, only its vertex
    k.mid = VertexPoint(TopExp::FirstVertex(e));
    return k;
  }
  const BRepAdaptor_Curve c(e);
  k.mid = Quantize(c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
  return k;
}

void CompleteKey(const TopoDS_Edge& e, EdgeKey& k) {
  if (k.full) {
    return;
  }
  k.full = true;
  TopoDS_Vertex v0, v1;
  TopExp::Vertices(e, v0, v1);
  k.end0 = VertexPoint(v0);
  k.end1 = VertexPoint(v1);
  if (k.end1 < k.end0) {
    std::swap(k.end0, k.end1);
  }
  if (BRep_Tool::Degenerated(e)) {
    k.curveType = -1;
    return;
  }
  const BRepAdaptor_Curve c(e);
  k.curveType = static_cast<int>(c.GetType());
  k.length = std::llround(GCPnts_AbscissaPoint::Length(c) / kUGrid);
}

// U pass then L pass over `shape`, writing into `map` (see header).
void FallbackPasses(const TopoDS_Shape& shape, ElementMap& map) {
  TopTools_IndexedMapOfShape resFaces, resEdges;
  MapSubshapes(shape, resFaces, resEdges);

  // U: a named face names its unnamed boundary edges `<face>;U<k>`, k its
  // edge's place among the face's unique boundary edges (named or not,
  // deduped -- a closed surface's seam edge appears twice in the wire) in
  // EdgeKey order. Edges whose keys tie are coincident geometry, which a
  // valid face cannot have; they keep their places and neither is named,
  // rather than one by a guess.
  std::vector<std::optional<EdgeKey>> keys(resEdges.Extent());
  std::vector<int> order;
  auto less = [&](int a, int b) {
    const EdgeKey &ka = *keys[a], &kb = *keys[b];
    if (ka.mid != kb.mid) {
      return ka.mid < kb.mid;
    }
    return ka.Tail() < kb.Tail();
  };
  // The naming face of an edge two named faces share is chosen by a fixed
  // rule, not by the result's face order (which a builder can hand back in
  // shape-address order, so another process named the edge from the other
  // face and a saved reference found nothing): the face with FEWER boundary
  // edges names it, then the lesser name. Fewer edges first keeps a hole's
  // rim a U name of its bore, not of the cap round it, so a reference to the
  // rim fails with the bore instead of resolving to one of the cap's edges.
  struct Namer {
    int faceIdx;
    const std::string* name;
    TopTools_IndexedMapOfShape boundary;
  };
  std::set<int> uNamed; // the edges this pass named
  std::vector<Namer> namers;
  namers.reserve(map.names.size());
  for (const auto& [faceIdx, faceName] : map.names) {
    if (faceIdx + 1 > resFaces.Extent()) {
      continue;
    }
    Namer& n = namers.emplace_back(Namer{faceIdx, &faceName, {}});
    TopExp::MapShapes(resFaces(faceIdx + 1), TopAbs_EDGE, n.boundary);
  }
  std::sort(namers.begin(), namers.end(), [](const Namer& a, const Namer& b) {
    if (a.boundary.Extent() != b.boundary.Extent()) {
      return a.boundary.Extent() < b.boundary.Extent();
    }
    if (*a.name != *b.name) {
      return *a.name < *b.name;
    }
    return a.faceIdx < b.faceIdx;
  });
  for (const Namer& namer : namers) {
    const std::string& faceName = *namer.name;
    const TopTools_IndexedMapOfShape& boundary = namer.boundary;
    order.clear();
    for (int k = 1; k <= boundary.Extent(); k++) {
      const int idx = resEdges.FindIndex(boundary(k)) - 1;
      if (idx < 0) {
        continue;
      }
      if (!keys[idx]) {
        keys[idx] = MidKey(TopoDS::Edge(resEdges(idx + 1)));
      }
      order.push_back(idx);
    }
    // Midpoints that tie take the full key, those edges alone.
    std::sort(order.begin(), order.end(),
              [&](int a, int b) { return keys[a]->mid < keys[b]->mid; });
    for (size_t i = 0; i + 1 < order.size(); i++) {
      if (keys[order[i]]->mid == keys[order[i + 1]]->mid) {
        CompleteKey(TopoDS::Edge(resEdges(order[i] + 1)), *keys[order[i]]);
        CompleteKey(TopoDS::Edge(resEdges(order[i + 1] + 1)),
                    *keys[order[i + 1]]);
      }
    }
    std::sort(order.begin(), order.end(), less);
    for (size_t i = 0; i < order.size(); i++) {
      const bool tied = (i > 0 && !less(order[i - 1], order[i])) ||
                        (i + 1 < order.size() && !less(order[i], order[i + 1]));
      if (!tied) {
        std::string name = faceName + ";U" + std::to_string(i);
        if (map.edgeNames.try_emplace(order[i], name).second) {
          uNamed.insert(order[i]);
        } else if (uNamed.count(order[i])) {
          // The other face's U name for the same edge: what a document
          // saved before the fixed rule may hold (the naming face then
          // followed the result's face order), so it still resolves here.
          map.edgeAliases.try_emplace(std::move(name), order[i]);
        }
      }
    }
  }

  // L: an unnamed face is named from its sorted boundary-edge names (catches
  // fillet corner patches bounded by the blend faces' U edges, seam faces,
  // revolve caps the history missed).
  for (int f = 1; f <= resFaces.Extent(); f++) {
    if (map.names.count(f - 1)) {
      continue;
    }
    TopTools_IndexedMapOfShape boundary;
    TopExp::MapShapes(resFaces(f), TopAbs_EDGE, boundary);
    std::vector<std::string> edgeNames;
    for (int k = 1; k <= boundary.Extent(); k++) {
      const int idx = resEdges.FindIndex(boundary(k)) - 1;
      if (const std::string* n = idx >= 0 ? map.EdgeNameOf(idx) : nullptr) {
        edgeNames.push_back(*n);
      }
    }
    if (edgeNames.empty()) {
      continue;
    }
    std::sort(edgeNames.begin(), edgeNames.end());
    std::string joined;
    for (const std::string& n : edgeNames) {
      joined += joined.empty() ? n : "," + n;
    }
    map.names[f - 1] = joined + ";L";
  }
}

// The passes after history: U/L fallback, then uniqueness.
void FinishNames(const TopoDS_Shape& shape, ElementMap& map) {
  FallbackPasses(shape, map);
  MakeNamesUnique(map.names);
  MakeNamesUnique(map.edgeNames);
}

// All faces and edges of `shape`, as the explicit argument list
// BRepTools_History's template constructor requires (it queries each argument
// directly — handing it the solid yields a silently empty history).
// A cavity whose wall touches the outer skin along a line or at a point (a
// box less a cylinder lying inside it against a wall): the boolean gives
// the cavity a shell of its own, but leaves the line in the wall's face as
// an INTERNAL edge, where the wall's triangles end on it as the cavity's
// do, so the body's mesh is one piece and its void is not one (a print
// check, a mesh export). A face's internal edge or vertex that bounds a
// face of ANOTHER shell of the same solid is that touch, and nothing of the
// face's own: the face is rebuilt without it. Null when there is none; the
// rebuild's history otherwise goes into `history`.
TopoDS_Shape DropCavityTouches(const TopoDS_Shape& shape,
                               BRepTools_History& history) {
  const auto internal = [](const TopoDS_Shape& s) {
    return s.Orientation() == TopAbs_INTERNAL ||
           s.Orientation() == TopAbs_EXTERNAL;
  };
  Handle(BRepTools_ReShape) reshape;
  BRep_Builder builder;
  for (TopExp_Explorer solids(shape, TopAbs_SOLID); solids.More();
       solids.Next()) {
    std::vector<TopoDS_Shape> shells;
    for (TopoDS_Iterator it(solids.Current()); it.More(); it.Next())
      if (it.Value().ShapeType() == TopAbs_SHELL)
        shells.push_back(it.Value());
    if (shells.size() < 2)
      continue;
    // What each shell's faces are bounded by: their edges and vertices, the
    // internal ones aside.
    std::vector<TopTools_IndexedMapOfShape> bounds(shells.size());
    for (size_t i = 0; i < shells.size(); i++)
      for (TopExp_Explorer e(shells[i], TopAbs_EDGE); e.More(); e.Next())
        if (!internal(e.Current())) {
          bounds[i].Add(e.Current());
          for (TopExp_Explorer v(e.Current(), TopAbs_VERTEX); v.More();
               v.Next())
            bounds[i].Add(v.Current());
        }
    const auto another = [&](size_t i, const TopoDS_Shape& s) {
      for (size_t j = 0; j < shells.size(); j++)
        if (j != i && bounds[j].Contains(s))
          return true;
      return false;
    };
    for (size_t i = 0; i < shells.size(); i++)
      for (TopExp_Explorer f(shells[i], TopAbs_FACE); f.More(); f.Next()) {
        const TopoDS_Shape& face = f.Current();
        // Built FORWARD from the face's children as they sit in it.
        TopoDS_Shape rebuilt = face.Oriented(TopAbs_FORWARD).EmptyCopied();
        bool dropped = false;
        for (TopoDS_Iterator c(face, false, false); c.More(); c.Next()) {
          const TopoDS_Shape& child = c.Value();
          if (child.ShapeType() != TopAbs_WIRE) {
            if (internal(child) && another(i, child))
              dropped = true;
            else
              builder.Add(rebuilt, child);
            continue;
          }
          TopoDS_Shape wire = child.Oriented(TopAbs_FORWARD).EmptyCopied();
          int kept = 0;
          bool cut = false;
          for (TopoDS_Iterator e(child, false, false); e.More(); e.Next()) {
            if (internal(e.Value()) && another(i, e.Value())) {
              cut = true;
              continue;
            }
            builder.Add(wire, e.Value());
            kept++;
          }
          if (!cut) {
            builder.Add(rebuilt, child);
            continue;
          }
          dropped = true;
          if (kept > 0) {
            wire.Closed(child.Closed());
            builder.Add(rebuilt, wire.Oriented(child.Orientation()));
          }
        }
        if (!dropped)
          continue;
        if (reshape.IsNull())
          reshape = new BRepTools_ReShape;
        reshape->Replace(face, rebuilt.Oriented(face.Orientation()));
      }
  }
  if (reshape.IsNull())
    return {};
  const TopoDS_Shape out = reshape->Apply(shape);
  history.Merge(reshape->History());
  return out;
}

void AppendSubshapeArgs(const TopoDS_Shape& shape, TopTools_ListOfShape& args) {
  TopTools_IndexedMapOfShape faces, edges;
  MapSubshapes(shape, faces, edges);
  for (int i = 1; i <= faces.Extent(); i++) {
    args.Append(faces(i));
  }
  for (int i = 1; i <= edges.Extent(); i++) {
    args.Append(edges(i));
  }
}

} // namespace

TopTools_ListOfShape HistoryArguments(const TopoDS_Shape& shape) {
  TopTools_ListOfShape args;
  AppendSubshapeArgs(shape, args);
  return args;
}

CADShape BooleanNamed(BooleanOp op, const CADShape& target,
                      const ElementMap& targetMap, const CADShape& tool,
                      const ElementMap& toolMap, uint64_t featureTag,
                      ElementMap& out, std::string* error, double fuzzy,
                      const RefineResult& refine,
                      const Message_ProgressRange& progress,
                      BooleanOperands* ranOn) {
  out = {};
  if (!target.IsValid() || !tool.IsValid()) {
    if (error)
      *error = "boolean input shape is invalid";
    return CADShape();
  }
  try {
    // On copies of both operands, topology only (the geometry is shared):
    // the target is the previous feature's cached body, and a boolean writes
    // the p-curves and tolerances it computes onto its arguments' edges, so
    // every later feature's result on that body depended on what had run on
    // it before -- a split of random design 33 lost 5.6 mm3 on a fresh body
    // and none after a cut had been tried on it. Not SetNonDestructive: that
    // reports the faces it copied as modified, and the names a saved document
    // cites ('4/g1') moved. A copy keeps the explorer order, and with it every
    // index-keyed name of the operands' maps. The two are copied as one
    // compound, so what they share they still share: two pieces of one body
    // (a Jog's halves) fused share their untouched edges, and copied apart
    // each of those came back modified.
    TopoDS_Shape targetIn, toolIn;
    {
      TopoDS_Compound both;
      BRep_Builder bb;
      bb.MakeCompound(both);
      bb.Add(both, target.GetShape());
      bb.Add(both, tool.GetShape());
      BRepBuilderAPI_Copy copy(both, false, false);
      targetIn = copy.ModifiedShape(target.GetShape());
      toolIn = copy.ModifiedShape(tool.GetShape());
    }
    if (ranOn)
      *ranOn = {targetIn, toolIn};
    std::unique_ptr<BRepAlgoAPI_BooleanOperation> mk;
    if (fuzzy > 0.0) {
      // The retry: built by hand so the fuzzy value is set before it runs.
      switch (op) {
      case BooleanOp::Union:
        mk = std::make_unique<BRepAlgoAPI_Fuse>();
        break;
      case BooleanOp::Subtract:
        mk = std::make_unique<BRepAlgoAPI_Cut>();
        break;
      case BooleanOp::Intersect:
        mk = std::make_unique<BRepAlgoAPI_Common>();
        break;
      }
      cad::BuildNonDestructive(*mk, targetIn, toolIn, fuzzy);
    } else {
      switch (op) {
      case BooleanOp::Union:
        mk = std::make_unique<BRepAlgoAPI_Fuse>(targetIn, toolIn, progress);
        break;
      case BooleanOp::Subtract:
        mk = std::make_unique<BRepAlgoAPI_Cut>(targetIn, toolIn, progress);
        break;
      case BooleanOp::Intersect:
        mk = std::make_unique<BRepAlgoAPI_Common>(targetIn, toolIn, progress);
        break;
      }
    }
    if (!mk->IsDone()) {
      if (error)
        *error = "boolean operation did not complete";
      return CADShape();
    }
    TopoDS_Shape result = mk->Shape();

    // Normalize the maker's reports onto BRepTools_History (T1 prereq 5).
    TopTools_ListOfShape args;
    AppendSubshapeArgs(targetIn, args);
    AppendSubshapeArgs(toolIn, args);
    BRepTools_History hist(args, *mk);
    // A cavity touching the outer skin keeps no line of it in the skin.
    if (const TopoDS_Shape apart = DropCavityTouches(result, hist);
        !apart.IsNull())
      result = apart;
    // The clean-up, composed onto the boolean's history: inputs -> result.
    if (refine) {
      BRepTools_History after;
      const TopoDS_Shape refined = refine(result, after);
      if (!refined.IsNull()) {
        hist.Merge(after);
        result = refined;
      }
    }

    out = PropagateNames({{targetIn, targetMap}, {toolIn, toolMap}}, hist,
                         mk->SectionEdges(), result, featureTag);
    FinishNames(result, out);
    return CADShape(result);
  } catch (const Standard_Failure& e) {
    LOG_ERROR("BooleanNamed: OCCT error: {}", e.GetMessageString());
    if (error)
      *error = std::string("OCCT error: ") + e.GetMessageString();
    out = {};
    return CADShape();
  }
}

ElementMap NamesThroughHistory(const CADShape& target,
                               const ElementMap& targetMap,
                               const CADShape& tool, const ElementMap& toolMap,
                               const BRepTools_History& history,
                               const CADShape& result, uint64_t featureTag) {
  ElementMap out = PropagateNames(
      {{target.GetShape(), targetMap}, {tool.GetShape(), toolMap}}, history,
      TopTools_ListOfShape(), result.GetShape(), featureTag);
  FinishNames(result.GetShape(), out);
  return out;
}

ElementMap NamesThroughHistory(const CADShape& input, const ElementMap& map,
                               const BRepTools_History& history,
                               const CADShape& result, uint64_t featureTag,
                               bool keepWholeFaces) {
  ElementMap out =
      PropagateNames({{input.GetShape(), map}}, history, TopTools_ListOfShape(),
                     result.GetShape(), featureTag);
  if (!keepWholeFaces) {
    FinishNames(result.GetShape(), out);
    return out;
  }
  // A clean-up rebuilds every face whose boundary edges it merged, and
  // reports each as Modified -- so the end face of two boxes unioned and
  // refined came back "1/face0;M4", though it is the same face on the same
  // surface. A result face that ONE input face became, whole, is that face:
  // it keeps the name verbatim. Faces it merged keep the ";M" naming.
  TopTools_IndexedMapOfShape inFaces, inEdges, resFaces, resEdges;
  MapSubshapes(input.GetShape(), inFaces, inEdges);
  MapSubshapes(result.GetShape(), resFaces, resEdges);
  std::map<int, std::vector<const std::string*>> onto;
  for (const auto& [idx, name] : map.names) {
    if (idx < 0 || idx + 1 > inFaces.Extent())
      continue;
    const TopoDS_Shape& f = inFaces(idx + 1);
    const TopTools_ListOfShape& mods = history.Modified(f);
    if (mods.IsEmpty()) {
      if (!history.IsRemoved(f))
        if (const int r = resFaces.FindIndex(f) - 1; r >= 0)
          onto[r].push_back(&name);
      continue;
    }
    int faces = 0, r = -1;
    for (const TopoDS_Shape& s : mods)
      if (s.ShapeType() == TopAbs_FACE) {
        ++faces;
        r = resFaces.FindIndex(s) - 1;
      }
    if (faces == 1 && r >= 0)
      onto[r].push_back(&name);
    else if (faces > 1)
      onto[-1].push_back(&name); // split: not one face's name any more
  }
  onto.erase(-1);
  for (const auto& [r, names] : onto)
    if (names.size() == 1)
      out.names[r] = *names.front();
  FinishNames(result.GetShape(), out);
  return out;
}

std::vector<std::string> FaceNamesIn(const TopoDS_Shape& part,
                                     const TopoDS_Shape& whole,
                                     const ElementMap& map) {
  TopTools_IndexedMapOfShape faces, mine;
  TopExp::MapShapes(whole, TopAbs_FACE, faces);
  TopExp::MapShapes(part, TopAbs_FACE, mine);
  std::vector<int> found;
  for (int i = 1; i <= mine.Extent(); i++)
    if (const int at = faces.FindIndex(mine(i)) - 1; at >= 0)
      found.push_back(at);
  std::sort(found.begin(), found.end());
  found.erase(std::unique(found.begin(), found.end()), found.end());
  std::vector<std::string> out;
  for (const int at : found)
    if (const std::string* n = map.NameOf(at))
      out.push_back(*n);
  return out;
}

namespace {

// Shared tail of both blend makers: build, verify, propagate, fall back.
// `built` is what the maker ran on; `named` the shape `bodyMap` indexes,
// and `before` the history from it to `built` (null when they are one:
// MergeBesideBlend merged nothing).
template <typename Maker>
CADShape RunEdgeBlend(Maker& mk, const TopoDS_Shape& built,
                      const TopoDS_Shape& named,
                      const Handle(BRepTools_History) & before,
                      const ElementMap& bodyMap, uint64_t featureTag,
                      ElementMap& out, std::string* error) {
  // In an OCC signal scope (cad/OccSignals.h): the builder segfaults on a set
  // it cannot build, and only inside such a scope is that an exception.
  if (const auto why = occsig::RunCatchingOccSignals([&] { mk.Build(); })) {
    if (error)
      *error = "the blend builder failed inside OpenCASCADE (" + *why +
               "); a smaller radius, or fewer edges at once, usually builds";
    return CADShape();
  }
  if (!mk.IsDone()) {
    if (error) {
      *error = "the blend could not be built";
    }
    return CADShape();
  }
  const TopoDS_Shape result = mk.Shape();
  if (result.IsNull()) {
    return CADShape();
  }

  TopTools_ListOfShape args;
  AppendSubshapeArgs(built, args);
  BRepTools_History hist(args, mk);
  if (!before.IsNull()) {
    // The merge and the blend as one step, so a merged face is named once:
    // its first piece's name with this blend's ";M".
    BRepTools_History composed = *before;
    composed.Merge(hist);
    hist = std::move(composed);
  }
  static const TopTools_ListOfShape kNoSeams;
  out = PropagateNames({{named, bodyMap}}, hist, kNoSeams, result, featureTag);
  FinishNames(result, out);
  return CADShape(result);
}

// WHERE the blend could not be built, not just how many places. The count
// alone is honest and unactionable: asked which three contours of eight, a
// caller can only reason about the model and guess — and the answer was
// worth having both times it came up (four d5.5 fixing holes asked for an R8
// rim; three studs standing across the rims being rounded). OCC knows which
// contours failed and which edges are on them, so say so.
std::string FaultyContourPlaces(BRepFilletAPI_MakeFillet& mk) {
  std::string out;
  for (int i = 1; i <= mk.NbFaultyContours(); i++) {
    const int contour = mk.FaultyContour(i);
    if (contour < 1 || contour > mk.NbContours() || mk.NbEdges(contour) < 1) {
      continue;
    }
    // One point per contour: a contour is a chain, and the first edge's
    // middle is enough to find it in the model.
    BRepAdaptor_Curve curve(mk.Edge(contour, 1));
    const gp_Pnt at =
        curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()));
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s(%.3f, %.3f, %.3f)",
                  out.empty() ? "" : ", ", at.X(), at.Y(), at.Z());
    out += buf;
  }
  return out.empty() ? out : " — near " + out;
}

// How far two faces may meet from tangent and still be one smooth run for
// a blend: the blend builder's own angular tolerance (ChFi3d_Builder's
// `angular`, BRepFilletAPI_MakeFillet's default 1e-2 rad, 0.57 degrees),
// within which it makes a blend's faces meet their supports, so a crease
// under it is one the builder's own blends leave. Its tangent-chain walk
// reads faces as tangent up to 0.1 rad (ChFi3d::IsTangentFaces,
// LocalAnalysis_SurfaceContinuity's angular tolerance), so a crease of up
// to 5.7 degrees is walked across, and the edge past it rounded unasked
// (docs/modeling/README.md#a-blend-that-runs-on-past-a-crease-says-so).
constexpr double kCreaseRad = 1e-2;

// The outward normal of `face` at `v`, or none where it is not defined
// (a cone's apex).
std::optional<gp_Dir> NormalAt(const TopoDS_Face& face,
                               const TopoDS_Vertex& v) {
  try {
    const gp_Pnt2d uv = BRep_Tool::Parameters(v, face);
    const BRepAdaptor_Surface s(face, false);
    gp_Pnt p;
    gp_Vec du, dv;
    s.D1(uv.X(), uv.Y(), p, du, dv);
    const gp_Vec n = du.Crossed(dv);
    if (n.Magnitude() < 1e-12)
      return std::nullopt;
    gp_Dir d(n);
    if (face.Orientation() == TopAbs_REVERSED)
      d.Reverse();
    return d;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

// The sharpest crease at `v` other than along `a` and `b`, the two edges a
// contour joins there: the largest angle between the faces' normals across
// any other edge at `v` (0 where every one is smooth).
double CreaseAt(const TopoDS_Vertex& v, const TopoDS_Shape& a,
                const TopoDS_Shape& b,
                const TopTools_IndexedDataMapOfShapeListOfShape& vertexEdges,
                const TopTools_IndexedDataMapOfShapeListOfShape& edgeFaces) {
  double most = 0.0;
  const int at = vertexEdges.FindIndex(v);
  if (at == 0)
    return most;
  for (const TopoDS_Shape& e : vertexEdges(at)) {
    if (e.IsSame(a) || e.IsSame(b) || BRep_Tool::Degenerated(TopoDS::Edge(e)))
      continue;
    const int fi = edgeFaces.FindIndex(e);
    if (fi == 0)
      continue;
    TopoDS_Face f1, f2;
    for (const TopoDS_Shape& f : edgeFaces(fi)) {
      if (f1.IsNull())
        f1 = TopoDS::Face(f);
      else if (!f.IsSame(f1))
        f2 = TopoDS::Face(f);
    }
    if (f2.IsNull())
      continue; // a seam, or a face on one side only
    const auto n1 = NormalAt(f1, v), n2 = NormalAt(f2, v);
    if (n1 && n2)
      most = std::max(most, n1->Angle(*n2));
  }
  return most;
}

// An edge the builder's tangent chain took past a crease, from a picked
// edge: what the blend would round that nobody picked.
struct RunOn {
  int from = -1, beyond = -1; // indices in the edge map
  double angle = 0.0;         // radians
  gp_Pnt at;
};

// The first edge of a contour reached from the picked edges only across a
// crease sharper than kCreaseRad, or none: every edge of every contour is
// picked or joined to a picked one through smooth vertices.
template <typename Maker>
std::optional<RunOn> RunsOnPastCrease(Maker& mk, const TopoDS_Shape& shape,
                                      const TopTools_IndexedMapOfShape& edges,
                                      const std::vector<int>& picked) {
  std::optional<TopTools_IndexedDataMapOfShapeListOfShape> vertexEdges,
      edgeFaces;
  for (int c = 1; c <= mk.NbContours(); c++) {
    const int n = mk.NbEdges(c);
    std::vector<int> chain;
    std::vector<char> reached;
    for (int j = 1; j <= n; j++) {
      const int at = edges.FindIndex(mk.Edge(c, j)) - 1;
      chain.push_back(at);
      reached.push_back(std::find(picked.begin(), picked.end(), at) !=
                        picked.end());
    }
    if (std::all_of(reached.begin(), reached.end(), [](char r) { return r; }))
      continue;
    if (!vertexEdges) {
      vertexEdges.emplace();
      edgeFaces.emplace();
      TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE,
                                    *vertexEdges);
      TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE,
                                    *edgeFaces);
    }
    // The crossing between neighbours j and j+1 (and n and 1 when the
    // contour closes): smooth, or the crease there.
    const bool closed = mk.Closed(c);
    const auto crossing = [&](int j, int k) -> std::optional<RunOn> {
      const TopoDS_Edge& a = mk.Edge(c, j + 1);
      const TopoDS_Edge& b = mk.Edge(c, k + 1);
      TopoDS_Vertex v;
      if (!TopExp::CommonVertex(a, b, v))
        return std::nullopt;
      const double angle = CreaseAt(v, a, b, *vertexEdges, *edgeFaces);
      if (angle <= kCreaseRad)
        return std::nullopt;
      return RunOn{chain[j], chain[k], angle, BRep_Tool::Pnt(v)};
    };
    std::optional<RunOn> blocked;
    for (bool grew = true; grew;) {
      grew = false;
      for (int j = 0; j < n; j++) {
        if (!reached[j])
          continue;
        for (const int k : {j - 1, j + 1}) {
          const int kk = closed ? (k + n) % n : k;
          if (kk < 0 || kk >= n || reached[kk])
            continue;
          if (const auto crease = crossing(j, kk)) {
            if (!blocked)
              blocked = crease;
            continue;
          }
          reached[kk] = 1;
          grew = true;
        }
      }
    }
    if (std::find(reached.begin(), reached.end(), 0) != reached.end() &&
        blocked)
      return blocked;
  }
  return std::nullopt;
}

// Adds the edges to a blend maker (OCC's tangent-chain walk). Adding an
// edge walks the chain of edges tangent to it, which is where the builder
// went round a vertex beside a seam for ever (patched in our OCC,
// nix/patches/occt-fillet-reorder-faces-loop.patch: it throws) -- so in the
// signal scope too, not only the build. False with `error` set when the walk
// failed, or when an edge started no contour (its faces tangent, or a face
// on one side only, and on no other edge's tangent chain -- OCC left it out
// and built the rest, saying nothing). Where the walk ran on past a crease
// to an edge nobody picked (RunsOnPastCrease) it is built, and `runOn`
// says so. `edges` indexes
// `shape`, the builder's input; `nameOf` names an edge of it by that index;
// one edge picked twice is added once.
template <typename Maker>
bool AddBlendEdges(Maker& mk, const TopoDS_Shape& shape,
                   const TopTools_IndexedMapOfShape& edges,
                   const std::vector<int>& edgeIndices, double radiusOrDistance,
                   const std::function<std::string(int)>& nameOf,
                   std::string* error, std::string* runOn = nullptr) {
  const auto why = occsig::RunCatchingOccSignals([&] {
    for (size_t k = 0; k < edgeIndices.size(); k++)
      if (std::find(edgeIndices.begin(), edgeIndices.begin() + k,
                    edgeIndices[k]) == edgeIndices.begin() + k)
        mk.Add(radiusOrDistance, TopoDS::Edge(edges(edgeIndices[k] + 1)));
  });
  if (!why) {
    for (int idx : edgeIndices) {
      if (mk.Contour(TopoDS::Edge(edges(idx + 1))) != 0)
        continue;
      if (error)
        *error = "edge '" + nameOf(idx) +
                 "' starts no blend (its two faces meet tangentially, "
                 "or it has a face on one side only): leave it out";
      return false;
    }
    if (const auto run = runOn != nullptr
                             ? RunsOnPastCrease(mk, shape, edges, edgeIndices)
                             : std::nullopt) {
      char buf[160];
      std::snprintf(buf, sizeof buf,
                    "a crease of %.3g degrees at (%.3f, %.3f, %.3f)",
                    run->angle * 180.0 / std::numbers::pi, run->at.X(),
                    run->at.Y(), run->at.Z());
      *runOn = "the blend of edge '" + nameOf(run->from) + "' runs on across " +
               buf + " to edge '" + nameOf(run->beyond) +
               "', which is not picked: OpenCASCADE's blend builder takes "
               "faces meeting within 5.7 degrees for tangent and blends it "
               "too. Pick that edge as well to make it intended";
    }
    return true;
  }
  if (error) {
    if (why->find("do not lead to the next edge's faces") != std::string::npos)
      *error = "the blend builder cannot follow the tangent chain of "
               "these edges round one of its vertices (a seam meets it "
               "there); pick another edge, or one past a sharp corner";
    else
      *error = "the blend builder failed inside OpenCASCADE while "
               "collecting the edges (" +
               *why + ")";
  }
  return false;
}

// What a blend builds on: a topology copy of the body (the builder writes
// onto its input;
// docs/modeling/README.md#kernel-calls-build-on-a-copy-of-the-cached-body) with
// the continuity of every edge between faces that meet tangentially recorded on
// it (BRepLib::EncodeRegularity). Nothing that makes a body records it, and
// ChFi3d reads it where its own geometric test does not reach: a round of a
// hinge knuckle's rim, whose arc runs on tangentially into the straight edge of
// the flat the knuckle is tangent to, ended at that vertex instead of running
// on, and left a 1.08 mm tolerance and a solid that crossed itself there. The
// copy keeps the explorer order, and with it every index-keyed name.
TopoDS_Shape BlendCopy(const TopoDS_Shape& shape) {
  TopoDS_Shape copy = BRepBuilderAPI_Copy(shape, false, false).Shape();
  BRepLib::EncodeRegularity(copy);
  return copy;
}

// Names an edge of the builder's input by its index there: through the
// merge's history back to the body's edge (`copy` indexes `bodyMap`).
std::function<std::string(int)>
EdgeNamer(const TopoDS_Shape& built, const TopoDS_Shape& copy,
          const Handle(BRepTools_History) & history,
          const ElementMap& bodyMap) {
  auto builtEdges = std::make_shared<TopTools_IndexedMapOfShape>();
  auto copyEdges = std::make_shared<TopTools_IndexedMapOfShape>();
  TopExp::MapShapes(built, TopAbs_EDGE, *builtEdges);
  TopExp::MapShapes(copy, TopAbs_EDGE, *copyEdges);
  return [=, &bodyMap](int idx) -> std::string {
    int at = -1;
    if (idx >= 0 && idx < builtEdges->Extent()) {
      const TopoDS_Shape& e = (*builtEdges)(idx + 1);
      at = copyEdges->FindIndex(e) - 1;
      if (at < 0 && !history.IsNull())
        for (int i = 1; i <= copyEdges->Extent() && at < 0; i++)
          for (const TopoDS_Shape& m : history->Modified((*copyEdges)(i)))
            if (m.IsSame(e))
              at = i - 1;
    }
    if (const std::string* n = at >= 0 ? bodyMap.EdgeNameOf(at) : nullptr)
      return *n;
    return std::to_string(idx);
  };
}

} // namespace

std::string EdgeBlendRefusal(const CADShape& body, const ElementMap& bodyMap,
                             const std::vector<int>& edgeIndices,
                             EdgeBlendOp op, double radiusOrDistance) {
  if (!body.IsValid() || edgeIndices.empty())
    return {};
  try {
    const TopoDS_Shape shape = BlendCopy(body.GetShape());
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    for (int idx : edgeIndices)
      if (idx < 0 || idx + 1 > edges.Extent())
        return "edge index out of range";
    std::string error;
    const auto nameOf = EdgeNamer(shape, shape, nullptr, bodyMap);
    if (op == EdgeBlendOp::Chamfer) {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeChamfer mk(shape);
      AddBlendEdges(mk, shape, edges, edgeIndices, radiusOrDistance, nameOf,
                    &error);
    } else {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeFillet mk(shape);
      AddBlendEdges(mk, shape, edges, edgeIndices, radiusOrDistance, nameOf,
                    &error);
    }
    return error;
  } catch (const Standard_Failure& e) {
    return std::string("the blend builder refused the edges: ") +
           e.GetMessageString();
  }
}

std::vector<BlendContour> EdgeBlendContours(const CADShape& body,
                                            const std::vector<int>& edgeIndices,
                                            EdgeBlendOp op) {
  std::vector<BlendContour> out;
  if (!body.IsValid() || edgeIndices.empty())
    return out;
  TopTools_IndexedMapOfShape mine;
  TopExp::MapShapes(body.GetShape(), TopAbs_EDGE, mine);
  for (int idx : edgeIndices)
    if (idx < 0 || idx + 1 > mine.Extent())
      return out;
  // A closed edge is a contour of its own: nothing to ask the builder.
  if (std::all_of(edgeIndices.begin(), edgeIndices.end(), [&](int idx) {
        return BRep_Tool::IsClosed(TopoDS::Edge(mine(idx + 1)));
      })) {
    for (int idx : edgeIndices)
      out.push_back({{idx}, true});
    return out;
  }
  try {
    // On a copy, as the build: the builder is not trusted with its input.
    // The copy keeps the edge map's order, so its indices are the body's.
    const TopoDS_Shape shape = BlendCopy(body.GetShape());
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    const auto collect = [&](auto& mk) {
      const auto why = occsig::RunCatchingOccSignals([&] {
        for (int idx : edgeIndices)
          mk.Add(1.0, TopoDS::Edge(edges(idx + 1)));
      });
      if (why)
        return;
      for (int c = 1; c <= mk.NbContours(); c++) {
        BlendContour contour;
        contour.closed = mk.Closed(c);
        for (int j = 1; j <= mk.NbEdges(c); j++)
          if (const int at = edges.FindIndex(mk.Edge(c, j)); at != 0)
            contour.edges.push_back(at - 1);
        out.push_back(std::move(contour));
      }
    };
    if (op == EdgeBlendOp::Chamfer) {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeChamfer mk(shape);
      collect(mk);
    } else {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeFillet mk(shape);
      collect(mk);
    }
  } catch (const Standard_Failure&) {
    out.clear();
  }
  return out;
}

namespace {

// Whether two faces may lie on one surface, for the cost of a look at their
// analytic geometry: coplanar planes, coaxial cylinders and cones of one
// size, concentric spheres and tori of one size. A necessary condition, at
// a hundred times the kernel's tolerances: the unifier decides.
bool MayShareSurface(const TopoDS_Face& a, const TopoDS_Face& b) {
  const BRepAdaptor_Surface sa(a, false), sb(b, false);
  if (sa.GetType() != sb.GetType())
    return false;
  const double lin = 100.0 * Precision::Confusion();
  const double ang = 100.0 * Precision::Angular();
  const auto parallel = [&](const gp_Dir& u, const gp_Dir& v) {
    return u.IsParallel(v, ang);
  };
  const auto onAxis = [&](const gp_Ax1& axis, const gp_Pnt& p) {
    return gp_Lin(axis).Distance(p) <= lin;
  };
  switch (sa.GetType()) {
  case GeomAbs_Plane: {
    const gp_Pln pa = sa.Plane(), pb = sb.Plane();
    return parallel(pa.Axis().Direction(), pb.Axis().Direction()) &&
           pa.Distance(pb.Location()) <= lin;
  }
  case GeomAbs_Cylinder: {
    const gp_Cylinder ca = sa.Cylinder(), cb = sb.Cylinder();
    return std::abs(ca.Radius() - cb.Radius()) <= lin &&
           parallel(ca.Axis().Direction(), cb.Axis().Direction()) &&
           onAxis(ca.Axis(), cb.Location());
  }
  case GeomAbs_Cone: {
    const gp_Cone ca = sa.Cone(), cb = sb.Cone();
    return std::abs(ca.SemiAngle() - cb.SemiAngle()) <= ang &&
           ca.Apex().Distance(cb.Apex()) <= lin &&
           parallel(ca.Axis().Direction(), cb.Axis().Direction());
  }
  case GeomAbs_Sphere: {
    const gp_Sphere ca = sa.Sphere(), cb = sb.Sphere();
    return std::abs(ca.Radius() - cb.Radius()) <= lin &&
           ca.Location().Distance(cb.Location()) <= lin;
  }
  case GeomAbs_Torus: {
    const gp_Torus ca = sa.Torus(), cb = sb.Torus();
    return std::abs(ca.MajorRadius() - cb.MajorRadius()) <= lin &&
           std::abs(ca.MinorRadius() - cb.MinorRadius()) <= lin &&
           ca.Location().Distance(cb.Location()) <= lin &&
           parallel(ca.Axis().Direction(), cb.Axis().Direction());
  }
  default:
    return false;
  }
}

} // namespace

MergedForBlend MergeBesideBlend(const TopoDS_Shape& shape,
                                const std::vector<int>& edgeIndices,
                                EdgeBlendOp op) {
  MergedForBlend out{shape, edgeIndices, nullptr};
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  for (int idx : edgeIndices)
    if (idx < 0 || idx + 1 > edges.Extent())
      return out;
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  // The splits: an edge between two faces that may share a surface.
  std::vector<int> splits;
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge& e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e) ||
        std::find(edgeIndices.begin(), edgeIndices.end(), i - 1) !=
            edgeIndices.end())
      continue;
    const int at = edgeFaces.FindIndex(e);
    if (at == 0)
      continue;
    TopoDS_Face f1, f2;
    bool more = false;
    for (const TopoDS_Shape& f : edgeFaces(at)) {
      if (f1.IsNull())
        f1 = TopoDS::Face(f);
      else if (!f.IsSame(f1)) {
        if (f2.IsNull())
          f2 = TopoDS::Face(f);
        else if (!f.IsSame(f2))
          more = true;
      }
    }
    if (!f2.IsNull() && !more && MayShareSurface(f1, f2))
      splits.push_back(i - 1);
  }
  if (splits.empty())
    return out;
  // The vertices of the blend's edges: the picked ones and the tangent
  // chains the builder brings in. A split meets the blend at one of them.
  TopTools_MapOfShape blendVertices;
  const auto addVertices = [&](int idx) {
    TopExp_Explorer v(edges(idx + 1), TopAbs_VERTEX);
    for (; v.More(); v.Next())
      blendVertices.Add(v.Current());
  };
  for (int idx : edgeIndices)
    addVertices(idx);
  for (const BlendContour& c :
       EdgeBlendContours(CADShape(shape), edgeIndices, op))
    for (int idx : c.edges)
      addVertices(idx);
  // A split meets the blend where it shares a vertex with one of the
  // blend's edges, or, between two planes, where one of them is a face the
  // blend touches: an end face the blend's section lands on (the end of a
  // round on an L's two-piece end face reaches the edge between the pieces
  // at its setback, away from the blend's own vertex).
  TopTools_IndexedDataMapOfShapeListOfShape vertexFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_FACE, vertexFaces);
  TopTools_MapOfShape touched;
  for (TopTools_MapOfShape::Iterator it(blendVertices); it.More(); it.Next())
    if (const int at = vertexFaces.FindIndex(it.Value()); at != 0)
      for (const TopoDS_Shape& f : vertexFaces(at))
        touched.Add(f);
  std::vector<int> meet;
  for (int idx : splits) {
    const TopoDS_Shape& split = edges(idx + 1);
    bool meets = false;
    for (TopExp_Explorer v(split, TopAbs_VERTEX); v.More() && !meets; v.Next())
      meets = blendVertices.Contains(v.Current());
    const TopTools_ListOfShape& faces = edgeFaces.FindFromKey(split);
    if (!meets &&
        BRepAdaptor_Surface(TopoDS::Face(faces.First()), false).GetType() ==
            GeomAbs_Plane)
      for (const TopoDS_Shape& f : faces)
        meets = meets || touched.Contains(f);
    if (meets)
      meet.push_back(idx);
  }
  if (meet.empty())
    return out;
  // Every other edge kept, so no other faces merge, and every vertex but
  // the merged splits' ends, so no other edges join.
  TopTools_MapOfShape keep, freed;
  for (int idx : meet) {
    TopExp_Explorer v(edges(idx + 1), TopAbs_VERTEX);
    for (; v.More(); v.Next())
      freed.Add(v.Current());
  }
  for (int i = 1; i <= edges.Extent(); i++)
    if (std::find(meet.begin(), meet.end(), i - 1) == meet.end())
      keep.Add(edges(i));
  TopTools_IndexedMapOfShape vertices;
  TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
  for (int i = 1; i <= vertices.Extent(); i++)
    if (!freed.Contains(vertices(i)))
      keep.Add(vertices(i));
  try {
    ShapeUpgrade_UnifySameDomain unify(shape, /*UnifyEdges=*/true,
                                       /*UnifyFaces=*/true,
                                       /*ConcatBSplines=*/false);
    unify.KeepShapes(keep);
    unify.Build();
    TopoDS_Shape merged = unify.Shape();
    const Handle(BRepTools_History) history = unify.History();
    if (merged.IsNull() || history.IsNull())
      return out;
    TopTools_IndexedMapOfShape before, after;
    TopExp::MapShapes(shape, TopAbs_FACE, before);
    TopExp::MapShapes(merged, TopAbs_FACE, after);
    if (after.Extent() >= before.Extent())
      return out; // nothing merged: the faces only looked alike
    TopTools_IndexedMapOfShape mergedEdges;
    TopExp::MapShapes(merged, TopAbs_EDGE, mergedEdges);
    std::vector<int> now;
    for (int idx : edgeIndices) {
      const TopoDS_Shape& e = edges(idx + 1);
      const TopTools_ListOfShape& mods = history->Modified(e);
      const int at =
          mods.IsEmpty()
              ? (history->IsRemoved(e) ? 0 : mergedEdges.FindIndex(e))
              : mergedEdges.FindIndex(mods.First());
      if (at == 0)
        return out; // a picked edge the merge took: build as it is
      now.push_back(at - 1);
    }
    // The unifier makes the faces it merges anew, without the continuity
    // the copy was given (BlendCopy).
    BRepLib::EncodeRegularity(merged);
    out.merged = merged;
    out.edges = std::move(now);
    out.history = history;
  } catch (const Standard_Failure& e) {
    LOG_WARN("MergeBesideBlend: {}", e.GetMessageString());
  }
  return out;
}

Body BlendBody(const Body& body, const std::vector<int>& edgeIndices,
               EdgeBlendOp op, std::vector<int>& edges) {
  edges = edgeIndices;
  if (!body.shape.IsValid() || edgeIndices.empty())
    return body;
  const TopoDS_Shape copy = BlendCopy(body.shape.GetShape());
  MergedForBlend m = MergeBesideBlend(copy, edgeIndices, op);
  if (m.history.IsNull())
    return body;
  Body out = body;
  out.shape = CADShape(m.merged);
  // Named as the input's: a merged face by its first piece, without the
  // ";M" a feature would add, so a bound's sentence names a face the
  // caller can find.
  constexpr uint64_t kNoTag = 0;
  out.elementMap = NamesThroughHistory(CADShape(copy), body.elementMap,
                                       *m.history, out.shape, kNoTag,
                                       /*keepWholeFaces=*/true);
  const std::string mark = ";M" + std::to_string(kNoTag);
  for (auto* names : {&out.elementMap.names, &out.elementMap.edgeNames})
    for (auto& [idx, name] : *names)
      if (name.size() > mark.size() &&
          name.compare(name.size() - mark.size(), mark.size(), mark) == 0)
        name.resize(name.size() - mark.size());
  edges = std::move(m.edges);
  return out;
}

CADShape EdgeBlendUnnamed(const CADShape& body,
                          const std::vector<int>& edgeIndices, EdgeBlendOp op,
                          double radiusOrDistance, bool merge) {
  if (!body.IsValid() || edgeIndices.empty())
    return CADShape();
  try {
    // On a copy, as EdgeBlendNamed: the builder writes onto its input.
    const TopoDS_Shape copy = BlendCopy(body.GetShape());
    {
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(copy, TopAbs_EDGE, all);
      for (int idx : edgeIndices)
        if (idx < 0 || idx + 1 > all.Extent())
          return CADShape();
    }
    const MergedForBlend m = merge ? MergeBesideBlend(copy, edgeIndices, op)
                                   : MergedForBlend{copy, edgeIndices, nullptr};
    const TopoDS_Shape& shape = m.merged;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    const auto build = [&](auto& mk) -> CADShape {
      const auto why = occsig::RunCatchingOccSignals([&] {
        for (size_t k = 0; k < m.edges.size(); k++)
          if (std::find(m.edges.begin(), m.edges.begin() + k, m.edges[k]) ==
              m.edges.begin() + k)
            mk.Add(radiusOrDistance, TopoDS::Edge(edges(m.edges[k] + 1)));
        mk.Build();
      });
      if (why || !mk.IsDone() || mk.Shape().IsNull())
        return CADShape();
      return CADShape(mk.Shape());
    };
    if (op == EdgeBlendOp::Chamfer) {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeChamfer mk(shape);
      const CADShape built = build(mk);
      // Its corners where its planes meet (TruePlanarCorners), as
      // EdgeBlendNamed builds it.
      return built.IsValid() ? CADShape(TruePlanarCorners(built.GetShape()))
                             : built;
    }
    const auto blendLock = cad::LockBlendBuilder();
    BRepFilletAPI_MakeFillet mk(shape);
    return build(mk);
  } catch (const Standard_Failure&) {
    return CADShape();
  }
}

CADShape EdgeBlendNamed(const CADShape& body, const ElementMap& bodyMap,
                        const std::vector<int>& edgeIndices, EdgeBlendOp op,
                        double radiusOrDistance, uint64_t featureTag,
                        ElementMap& out, std::string* error,
                        EdgeBlendFailure* failure, bool merge) {
  out = {};
  bool building = false;
  if (!body.IsValid() || edgeIndices.empty()) {
    return CADShape();
  }
  // The blend builder segfaults on a set it cannot build rather than
  // reporting a faulty contour; RunEdgeBlend builds it in a signal scope.
  try {
    // On a copy, topology only: the body is the previous feature's cached
    // result, and the blend builder writes the p-curves and tolerances it
    // computes onto its input, so a later split of the same body built other
    // pieces after a fillet had been tried on it (random design 33), and a
    // build that faulted part-way left it half-written for undo to serve. A
    // copy keeps the explorer order, and with it every index-keyed name.
    const TopoDS_Shape copy = BlendCopy(body.GetShape());
    {
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(copy, TopAbs_EDGE, all);
      for (int idx : edgeIndices) {
        if (idx < 0 || idx + 1 > all.Extent()) {
          if (error) {
            *error = "edge index out of range";
          }
          return CADShape();
        }
      }
    }
    // The splits the blend meets, merged on the copy
    // (docs/modeling/README.md#a-blend-beside-a-split).
    const MergedForBlend m = merge ? MergeBesideBlend(copy, edgeIndices, op)
                                   : MergedForBlend{copy, edgeIndices, nullptr};
    const TopoDS_Shape& shape = m.merged;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    const auto nameOf = EdgeNamer(shape, copy, m.history, bodyMap);
    const auto addAll = [&](auto& mk) {
      return AddBlendEdges(mk, shape, edges, m.edges, radiusOrDistance, nameOf,
                           error, failure ? &failure->runOn : nullptr);
    };

    if (op == EdgeBlendOp::Chamfer) {
      const auto blendLock = cad::LockBlendBuilder();
      BRepFilletAPI_MakeChamfer mk(shape);
      if (!addAll(mk))
        return CADShape();
      building = true;
      CADShape result = RunEdgeBlend(mk, shape, copy, m.history, bodyMap,
                                     featureTag, out, error);
      if (!result.IsValid() && failure)
        failure->atBuild = true;
      // A contour walked across a corner the builder reads as tangent
      // leaves that corner off the point its planes meet in: put there,
      // every face and edge where it was, so the names hold
      // (docs/modeling/README.md#a-chamfer-across-a-shallow-corner).
      if (result.IsValid())
        result = CADShape(TruePlanarCorners(result.GetShape()));
      return result;
    }
    const auto blendLock = cad::LockBlendBuilder();
    BRepFilletAPI_MakeFillet mk(shape);
    if (!addAll(mk))
      return CADShape();
    building = true;
    CADShape result = RunEdgeBlend(mk, shape, copy, m.history, bodyMap,
                                   featureTag, out, error);
    if (!result.IsValid()) {
      const std::string places = FaultyContourPlaces(mk);
      if (failure) {
        failure->atBuild = true;
        failure->places = places;
      }
      if (error && mk.NbFaultyContours() > 0)
        *error = "the fillet failed on " +
                 std::to_string(mk.NbFaultyContours()) + " contour(s)" + places;
    }
    return result;
  } catch (const Standard_Failure& e) {
    if (failure)
      failure->atBuild = building;
    LOG_ERROR("EdgeBlendNamed: OCCT error: {}", e.GetMessageString());
    if (error) {
      *error = std::string("OCCT error: ") + e.GetMessageString();
    }
    out = {};
    return CADShape();
  }
}

void NamePrimitiveElements(const CADShape& shape, const std::string& prefix,
                           ElementMap& out) {
  out = {};
  if (!shape.IsValid()) {
    return;
  }
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape.GetShape(), TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); i++) {
    out.names[i - 1] = prefix + "/face" + std::to_string(i - 1);
  }
  FallbackPasses(shape.GetShape(), out);
}

void NamesOfSubShape(const CADShape& whole, const ElementMap& wholeMap,
                     const CADShape& part, ElementMap& out) {
  out = ElementMap{};
  if (!whole.IsValid() || !part.IsValid()) {
    return;
  }
  TopTools_IndexedMapOfShape wholeFaces, wholeEdges, partFaces, partEdges;
  MapSubshapes(whole.GetShape(), wholeFaces, wholeEdges);
  MapSubshapes(part.GetShape(), partFaces, partEdges);

  for (int i = 1; i <= partFaces.Extent(); i++) {
    const int w = wholeFaces.FindIndex(partFaces(i));
    if (const std::string* n = w > 0 ? wholeMap.NameOf(w - 1) : nullptr) {
      out.names[i - 1] = *n;
    }
  }
  for (int i = 1; i <= partEdges.Extent(); i++) {
    const int w = wholeEdges.FindIndex(partEdges(i));
    if (const std::string* n = w > 0 ? wholeMap.EdgeNameOf(w - 1) : nullptr) {
      out.edgeNames[i - 1] = *n;
    }
  }
}

void ApplyFallbackPasses(const CADShape& shape, ElementMap& map) {
  if (!shape.IsValid()) {
    return;
  }
  FallbackPasses(shape.GetShape(), map);
}

void ApplyFinishNames(const CADShape& shape, ElementMap& map) {
  if (shape.IsValid())
    FinishNames(shape.GetShape(), map);
}

int EdgeIndexOf(const TopoDS_Shape& shape, const TopoDS_Shape& edge) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  return edges.FindIndex(edge) - 1;
}

glm::vec3 PolylineArcMidpoint(const std::vector<glm::vec3>& poly) {
  float total = 0.0f;
  for (size_t i = 0; i + 1 < poly.size(); i++)
    total += glm::length(poly[i + 1] - poly[i]);
  float half = total * 0.5f;
  for (size_t i = 0; i + 1 < poly.size(); i++) {
    const float seg = glm::length(poly[i + 1] - poly[i]);
    if (half <= seg)
      return poly[i] +
             (seg > 0.0f ? half / seg : 0.0f) * (poly[i + 1] - poly[i]);
    half -= seg;
  }
  return poly.empty() ? glm::vec3(0.0f) : poly.back();
}

std::optional<ElementRef> ResolveEdgeOnBody(const Body& input,
                                            const std::string& pickedName,
                                            const glm::vec3& probe) {
  if (input.elementMap.ResolveEdge(pickedName).has_value()) {
    return ElementRef{input.createdBy, pickedName};
  }

  // Geometric fallback: an edge untouched by the downstream op is identical
  // on both body states, so `probe` lies exactly on its input polyline.
  const auto distToPoly = [](const glm::vec3& p,
                             const std::vector<glm::vec3>& poly) {
    float d = FLT_MAX;
    for (size_t i = 0; i + 1 < poly.size(); i++) {
      const glm::vec3 a = poly[i];
      const glm::vec3 ab = poly[i + 1] - a;
      const float len2 = glm::dot(ab, ab);
      const float t = len2 > 0.0f
                          ? glm::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f)
                          : 0.0f;
      d = std::min(d, glm::length(p - (a + ab * t)));
    }
    return d;
  };
  const auto polys = input.shape.GenerateEdgePolylines();
  int best = -1;
  float bestD = 1e-3f; // mm; identical geometry, so effectively exact
  for (size_t e = 0; e < polys.size(); e++) {
    if (polys[e].size() < 2) {
      continue;
    }
    const float d = distToPoly(probe, polys[e]);
    if (d < bestD) {
      bestD = d;
      best = static_cast<int>(e);
    }
  }
  if (best < 0) {
    return std::nullopt;
  }
  const std::string* name = input.elementMap.EdgeNameOf(best);
  if (name == nullptr) {
    return std::nullopt;
  }
  return ElementRef{input.createdBy, *name};
}

std::string
UnresolvedReason(const ElementMap& map, const std::string& name,
                 ElementKind kind, const std::string& what,
                 const std::function<std::string(uint64_t)>& featureLabel,
                 uint32_t picked) {
  const std::string gone = what + " '" + name + "' no longer exists";
  const auto& names = kind == ElementKind::Face ? map.names : map.edgeNames;
  const PieceName want = ParsePiece(name);
  // What it became: the other pieces of the face it was a piece of, or the
  // pieces of a face it was whole.
  std::vector<std::string> pieces;
  uint64_t by = 0;
  for (const auto& [index, n] : names) {
    (void)index;
    if (n == name)
      continue;
    if (want.piece) {
      const PieceName have = ParsePiece(n);
      if (have.piece && have.of == want.of) {
        pieces.push_back(n);
        if (by == 0)
          by = have.splitBy;
        continue;
      }
    }
    uint64_t at = 0;
    if (DescentOf(name, n, &at) == Descent::Split) {
      pieces.push_back(n);
      if (by == 0)
        by = at;
    }
  }
  // A piece whose whole is there with no step of the feature that split it
  // at all (the cut moved off the part): not gone, but the whole again
  // (docs/modeling/toponaming.md#pick-counts).
  if (pieces.empty() && want.piece && want.splitBy != 0) {
    std::string whole;
    for (const std::string& step : NameSteps(want.of))
      if (step != "M" + std::to_string(want.splitBy))
        whole += (whole.empty() ? "" : ";") + step;
    if (whole != want.of)
      for (const auto& [index, n] : names) {
        (void)index;
        if (n == whole)
          return PieceNowWhole(
              what, name, kind, picked, whole,
              (featureLabel ? featureLabel(want.splitBy)
                            : "feature " + std::to_string(want.splitBy)) +
                  " no longer touches it");
      }
  }
  if (pieces.empty())
    return gone;
  // The pieces that hold any of what bounded it, when some do: the ones it
  // could have meant.
  if (want.qualified) {
    std::vector<std::string> meant;
    for (const std::string& n : pieces) {
      const PieceName have = ParsePiece(n);
      for (const std::string& b : want.boundedBy)
        if (std::find(have.boundedBy.begin(), have.boundedBy.end(), b) !=
            have.boundedBy.end()) {
          meant.push_back(n);
          break;
        }
    }
    if (!meant.empty())
      pieces = std::move(meant);
  }
  const std::string label =
      featureLabel ? featureLabel(by) : "feature " + std::to_string(by);
  constexpr size_t kListed = 6;
  std::string list;
  const size_t shown = std::min(pieces.size(), kListed);
  for (size_t i = 0; i < shown; i++) {
    if (i > 0)
      list += i + 1 == shown && shown == pieces.size() ? " and " : ", ";
    list += "'" + pieces[i] + "'";
  }
  if (pieces.size() > shown)
    list += " and " + std::to_string(pieces.size() - shown) + " more";
  return what + " '" + name + "' was split by " + label + " into " + list +
         "; pick the one you meant";
}

static std::string
UnresolvedReason(const std::vector<Body>& bodies, const ElementRef& ref,
                 ElementKind kind, const std::string& what,
                 const std::function<std::string(uint64_t)>& label) {
  std::string reason;
  for (const Body& b : bodies) {
    if (ref.featureId != 0 && b.createdBy != ref.featureId)
      continue; // 0: whichever body has it
    // A mesh body's one element names the whole mesh: it is no face or edge
    // (docs/interchange/README.md#mesh-bodies).
    if (b.IsMesh())
      if (const std::string* n = b.elementMap.NameOf(0); n && *n == ref.name)
        return MeshBodyRefusal(b, "the " + what + " '" + ref.name + "'");
    std::string r =
        UnresolvedReason(b.elementMap, ref.name, kind, what, label, ref.pieces);
    // Split, or a piece whole again: more than gone, so it is the answer.
    if (r.find("' no longer exists") == std::string::npos)
      return r;
    reason = std::move(r);
  }
  return reason.empty() ? UnresolvedReason(ElementMap{}, ref.name, kind, what)
                        : reason;
}

std::string UnresolvedReason(const std::vector<Body>& bodies,
                             const ElementRef& ref, ElementKind kind,
                             const std::string& what) {
  return UnresolvedReason(bodies, ref, kind, what, {});
}

std::string UnresolvedReason(const RegenContext& ctx, const ElementRef& ref,
                             ElementKind kind, const std::string& what) {
  return UnresolvedReason(
      ctx.bodies, ref, kind, what, [&](uint64_t id) -> std::string {
        for (const auto& f : ctx.features)
          if (f && f->GetId() == id)
            return f->GetName() + " (" + std::to_string(id) + ")";
        return "feature " + std::to_string(id);
      });
}

namespace {

bool Resolves(const Body& b, const std::string& name, ElementKind kind) {
  return kind == ElementKind::Face ? b.elementMap.Resolve(name).has_value()
                                   : b.elementMap.ResolveEdge(name).has_value();
}

std::string BodyLabel(const Body& b) { return "'" + b.name + "'"; }

std::function<std::string(uint64_t)> ContextLabel(const RegenContext& ctx) {
  return [&ctx](uint64_t id) -> std::string {
    for (const auto& f : ctx.features)
      if (f && f->GetId() == id)
        return f->GetName() + " (" + std::to_string(id) + ")";
    return "feature " + std::to_string(id);
  };
}

} // namespace

const Body* FindOwningBody(const std::vector<Body>& bodies,
                           const ElementRef& ref, ElementKind kind,
                           const std::string& what, std::string* why,
                           const std::function<std::string(uint64_t)>& label) {
  const auto featureLabel = [&](uint64_t id) {
    return label ? label(id) : "feature " + std::to_string(id);
  };
  std::vector<const Body*> withId, resolving;
  for (const Body& b : bodies) {
    if (b.createdBy != ref.featureId)
      continue;
    withId.push_back(&b);
    if (Resolves(b, ref.name, kind))
      resolving.push_back(&b);
  }
  if (resolving.size() == 1) {
    // A mesh body's one element is the mesh: nothing that wants a face or an
    // edge of it can have one (docs/interchange/README.md#mesh-bodies).
    if (resolving.front()->IsMesh()) {
      if (why)
        *why = MeshBodyRefusal(*resolving.front(),
                               "the " + what + " '" + ref.name + "'");
      return nullptr;
    }
    return resolving.front();
  }
  if (resolving.size() > 1) {
    if (why)
      *why = what + " '" + ref.name + "' is on " +
             std::to_string(resolving.size()) + " bodies made by " +
             featureLabel(ref.featureId) + " (" + BodyLabel(*resolving[0]) +
             " and " + BodyLabel(*resolving[1]) +
             "), so the reference cannot say which: pick it on a body "
             "whose names are its own";
    return nullptr;
  }
  if (withId.empty()) {
    // Named by the feature that MADE the element rather than the one that
    // created its body (an element's made_by): say which id it is on.
    for (const Body& b : bodies)
      if (b.createdBy != 0 && Resolves(b, ref.name, kind)) {
        if (why)
          *why =
              what + " '" + ref.name + "' is on the body " + BodyLabel(b) +
              ", created by " + featureLabel(b.createdBy) +
              ", not on a body of " + featureLabel(ref.featureId) +
              ": reference it as {feature_id: " + std::to_string(b.createdBy) +
              "} (its body's created_by)";
        return nullptr;
      }
    if (why)
      *why = "the body of " + what + " '" + ref.name + "' (created by " +
             featureLabel(ref.featureId) +
             ") no longer exists: that feature made no body, or a later one "
             "consumed it";
    return nullptr;
  }
  if (why)
    *why = UnresolvedReason(bodies, ref, kind, what, label);
  return nullptr;
}

Body* FindOwningBody(RegenContext& ctx, const ElementRef& ref, ElementKind kind,
                     const std::string& what, std::string* why) {
  return const_cast<Body*>(
      FindOwningBody(ctx.bodies, ref, kind, what, why, ContextLabel(ctx)));
}

const Body*
FindOwningBodyOfAll(const std::vector<Body>& bodies,
                    const std::vector<ElementRef>& refs, ElementKind kind,
                    const std::string& what, std::string* why,
                    const std::function<std::string(uint64_t)>& label) {
  const Body* first = nullptr;
  const ElementRef* firstRef = nullptr;
  for (const ElementRef& ref : refs) {
    const Body* b = FindOwningBody(bodies, ref, kind, what, why, label);
    if (b == nullptr)
      return nullptr;
    if (first == nullptr) {
      first = b;
      firstRef = &ref;
    } else if (b != first) {
      if (why)
        *why = "every " + what + " must be on one body: '" + firstRef->name +
               "' is on " + BodyLabel(*first) + " and '" + ref.name + "' on " +
               BodyLabel(*b);
      return nullptr;
    }
  }
  return first;
}

Body* FindOwningBodyOfAll(RegenContext& ctx,
                          const std::vector<ElementRef>& refs, ElementKind kind,
                          const std::string& what, std::string* why) {
  return const_cast<Body*>(FindOwningBodyOfAll(ctx.bodies, refs, kind, what,
                                               why, ContextLabel(ctx)));
}

} // namespace topo
