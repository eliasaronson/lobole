// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Pick counts (docs/modeling/toponaming.md#pick-counts): a reference that
// covers more or less than was picked is refused, in one sentence per case,
// built here and nowhere else.

#include "core/ElementHistory.h"
#include "core/ElementOrigin.h"
#include "core/PickedRefs.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HemFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/ThreadFeature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepGProp.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace topo {

namespace {

// "<tag>/g<entity>" as the seed of `name`, whose other steps are all whole
// M steps (the face modified, never renamed from another): what a sketch
// piece's name differs from it by. False for anything else.
struct SketchSeed {
  uint64_t tag = 0;
  uint32_t entity = 0;
  std::string rest; // the steps after the seed, each with its ';'
};
bool ParseSketchSeed(const std::string& name, SketchSeed& out) {
  const std::vector<std::string> steps = NameSteps(name);
  if (steps.empty())
    return false;
  const std::string& seed = steps[0];
  const size_t slash = seed.find("/g");
  if (slash == std::string::npos || slash == 0)
    return false;
  const std::string tag = seed.substr(0, slash);
  const std::string entity = seed.substr(slash + 2);
  const auto digits = [](const std::string& s) {
    return !s.empty() && s.size() < 20 &&
           std::all_of(
               s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
  };
  if (!digits(tag) || !digits(entity))
    return false;
  const unsigned long long e = std::stoull(entity);
  if (e > std::numeric_limits<uint32_t>::max())
    return false;
  out.tag = std::stoull(tag);
  out.entity = static_cast<uint32_t>(e);
  out.rest.clear();
  for (size_t i = 1; i < steps.size(); i++) {
    const std::string& st = steps[i];
    if (st.size() < 2 || st[0] != 'M' ||
        !std::all_of(st.begin() + 1, st.end(),
                     [](char c) { return c >= '0' && c <= '9'; }))
      return false;
    out.rest += ";" + st;
  }
  return true;
}

const std::map<int, std::string>& NamesOf(const ElementMap& map,
                                          ElementKind kind) {
  return kind == ElementKind::Face ? map.names : map.edgeNames;
}

// The elements named `stem`, or named as a piece of it.
void AddStemAndPieces(const std::map<int, std::string>& names,
                      const std::string& stem, std::set<int>& out) {
  for (const auto& [index, n] : names) {
    if (n == stem) {
      out.insert(index);
      continue;
    }
    if (n.size() <= stem.size() || n.compare(0, stem.size(), stem) != 0)
      continue;
    const PieceName have = ParsePiece(n);
    if (have.piece && have.of == stem)
      out.insert(index);
  }
}

// "'a', 'b' and 'c'"; past a dozen, the first ten and how many more (a
// damaged file listed one edge 226 719 times).
std::string Quoted(const std::vector<std::string>& names) {
  std::string list;
  if (names.size() > 12) {
    for (size_t i = 0; i < 10; i++)
      list += (i > 0 ? ", '" : "'") + names[i] + "'";
    return list + " and " + std::to_string(names.size() - 10) + " more";
  }
  for (size_t i = 0; i < names.size(); i++) {
    if (i > 0)
      list += i + 1 == names.size() ? " and " : ", ";
    list += "'" + names[i] + "'";
  }
  return list;
}

std::string Number(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", v);
  std::string s = buf;
  while (!s.empty() && s.back() == '0')
    s.pop_back();
  if (!s.empty() && s.back() == '.')
    s.pop_back();
  return s;
}

// ", 38 mm long" / ", 200 mm2": the size of the element at `index`.
std::string MeasureOf(const Body& body, int index, ElementKind kind) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  if (shape.IsNull() || index < 0)
    return {};
  try {
    if (kind == ElementKind::Edge) {
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(shape, TopAbs_EDGE, edges);
      if (index >= edges.Extent())
        return {};
      const BRepAdaptor_Curve c(TopoDS::Edge(edges(index + 1)));
      return ", " + Number(GCPnts_AbscissaPoint::Length(c)) + " mm long";
    }
    int i = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), i++)
      if (i == index) {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(ex.Current(), props);
        return ", " + Number(props.Mass()) + " mm2";
      }
  } catch (...) {
  }
  return {};
}

const char* KindWord(ElementKind kind) {
  return kind == ElementKind::Edge ? "edge" : "face";
}

std::string Plural(ElementKind kind, size_t n) {
  return std::string(KindWord(kind)) + (n == 1 ? "" : "s");
}

// The label "Use the whole edge", "Use both faces", "Use all 3 faces".
std::string UseLabel(ElementKind kind, size_t n) {
  if (n == 1)
    return std::string("Use the whole ") + KindWord(kind);
  if (n == 2)
    return std::string("Use both ") + Plural(kind, 2);
  return "Use all " + std::to_string(n) + " " + Plural(kind, n);
}

} // namespace

SketchSplits
SketchSplitsOf(const std::vector<std::unique_ptr<Feature>>& features) {
  return [&features](uint64_t tag, uint32_t entity) -> SketchSplit {
    const auto byId = [&](uint64_t id) -> const Feature* {
      for (const auto& f : features)
        if (f && f->GetId() == id)
          return f.get();
      return nullptr;
    };
    SketchSplit out;
    const Feature* swept = byId(tag);
    if (swept == nullptr)
      return out;
    swept->VisitFeatureRefs([&](uint64_t id) {
      const auto* sk = dynamic_cast<const SketchFeature*>(byId(id));
      if (sk == nullptr || !out.sketch.empty() ||
          sk->IndexOfEntity(entity) == std::numeric_limits<size_t>::max())
        return;
      out.pieces = sk->SplitPiecesOf(entity);
      out.sketch = sk->GetName() + " (" + std::to_string(sk->GetId()) + ")";
    });
    return out;
  };
}

SketchSplits SketchSplitsOf(const RegenContext& ctx) {
  return [&ctx](uint64_t tag, uint32_t entity) -> SketchSplit {
    SketchSplit out;
    const Feature* swept = ctx.FindById(tag);
    if (swept == nullptr)
      return out;
    swept->VisitFeatureRefs([&](uint64_t id) {
      const auto* sk = dynamic_cast<const SketchFeature*>(ctx.FindById(id));
      if (sk == nullptr || !out.sketch.empty() ||
          sk->IndexOfEntity(entity) == std::numeric_limits<size_t>::max())
        return;
      out.pieces = sk->SplitPiecesOf(entity);
      out.sketch = sk->GetName() + " (" + std::to_string(sk->GetId()) + ")";
    });
    return out;
  };
}

std::vector<int> PieceIndicesOf(const ElementMap& map, const std::string& name,
                                ElementKind kind,
                                const SketchSplits& sketches) {
  const auto& names = NamesOf(map, kind);
  // Counted from what the name resolves to, as it is named now: an edge
  // that answers to an alias (a U name an older file saved) is a piece by
  // its own name.
  std::string now = name;
  std::set<int> out;
  if (const std::optional<int> at = kind == ElementKind::Edge
                                        ? map.ResolveEdge(name)
                                        : map.Resolve(name)) {
    out.insert(*at);
    if (const auto it = names.find(*at); it != names.end())
      now = it->second;
  }
  const PieceName want = ParsePiece(now);
  const std::string stem = want.piece ? want.of : now;
  AddStemAndPieces(names, stem, out);
  // A sketch piece: a face whose seed is "<tag>/g<piece>" for an entity
  // split from this one, however later features modified it or cut it.
  SketchSeed seed;
  if (sketches && ParseSketchSeed(stem, seed)) {
    const std::vector<uint32_t> split = sketches(seed.tag, seed.entity).pieces;
    if (!split.empty())
      for (const auto& [index, n] : names) {
        SketchSeed other;
        if (ParseSketchSeed(PieceStem(n), other) && other.tag == seed.tag &&
            std::find(split.begin(), split.end(), other.entity) != split.end())
          out.insert(index);
      }
  }
  return {out.begin(), out.end()};
}

uint32_t PiecesOf(const ElementMap& map, const std::string& name,
                  ElementKind kind, const SketchSplits& sketches) {
  return static_cast<uint32_t>(
      PieceIndicesOf(map, name, kind, sketches).size());
}

std::string PieceNowWhole(const std::string& what, const std::string& name,
                          ElementKind kind, uint32_t picked,
                          const std::string& whole, const std::string& cause,
                          const std::string& measure) {
  const std::string was = picked > 1
                              ? "was 1 of " + std::to_string(picked) + " pieces"
                              : std::string("was a piece");
  return what + " '" + name + "' " + was + " when picked and is the whole " +
         KindWord(kind) + " '" + whole + "' now (" + cause + ")" + measure +
         "; re-pick it";
}

std::string PickCountChanged(const Body& body, std::vector<ElementRef>& refs,
                             ElementKind kind, const PickCheck& check,
                             const SketchSplits& sketches,
                             const std::function<std::string(uint64_t)>& label,
                             RepickHint* hint) {
  const ElementMap& map = body.elementMap;
  const auto& names = NamesOf(map, kind);
  const auto featureLabel = [&](uint64_t id) {
    return label ? label(id) : "feature " + std::to_string(id);
  };
  const auto nameAt = [&](int index) {
    const auto it = names.find(index);
    return it == names.end() ? std::string() : it->second;
  };
  std::vector<int> at(refs.size(), -1);
  for (size_t i = 0; i < refs.size(); i++) {
    const std::optional<int> idx = kind == ElementKind::Edge
                                       ? map.ResolveEdge(refs[i].name)
                                       : map.Resolve(refs[i].name);
    at[i] = idx.value_or(-1);
  }
  const auto counted = [&](const std::string& name) {
    return ElementRef{refs.front().featureId, name,
                      PiecesOf(map, name, kind, sketches)};
  };
  const auto offer = [&](std::vector<ElementRef> repicked, size_t n) {
    if (hint == nullptr)
      return;
    hint->label = UseLabel(kind, n);
    hint->field = check.field;
    hint->refs = std::move(repicked);
  };

  // Fewer: two refs on one element. Nothing picks one element twice.
  for (size_t i = 0; i < refs.size(); i++) {
    if (at[i] < 0)
      continue;
    std::vector<size_t> same{i};
    for (size_t k = i + 1; k < refs.size(); k++)
      if (at[k] == at[i])
        same.push_back(k);
    if (same.size() < 2)
      continue;
    const std::string one = nameAt(at[i]);
    std::vector<std::string> picked;
    uint64_t splitBy = 0;
    for (const size_t k : same) {
      picked.push_back(refs[k].name);
      if (splitBy == 0)
        splitBy = ParsePiece(refs[k].name).splitBy;
    }
    const std::string cause =
        splitBy != 0 ? ": " + featureLabel(splitBy) + " no longer splits it"
                     : std::string();
    std::vector<ElementRef> repicked;
    for (size_t k = 0; k < refs.size(); k++) {
      if (k == i)
        repicked.push_back(counted(one));
      else if (at[k] != at[i])
        repicked.push_back(refs[k]);
    }
    offer(std::move(repicked), 1);
    return Plural(kind, 2) + " " + Quoted(picked) + " (" +
           std::to_string(same.size()) + " picked) are one " + KindWord(kind) +
           " '" + one + "' now" + cause + "; re-pick it to " + check.verb +
           " the whole " + KindWord(kind);
  }

  std::vector<uint32_t> now(refs.size(), 0);
  for (size_t i = 0; i < refs.size(); i++) {
    if (at[i] < 0)
      continue;
    const ElementRef& ref = refs[i];
    const std::string resolved = nameAt(at[i]);
    const PieceName piece = ParsePiece(ref.name);
    const std::vector<int> pieces =
        PieceIndicesOf(map, ref.name, kind, sketches);
    now[i] = static_cast<uint32_t>(pieces.size());
    const auto replaced = [&](std::vector<ElementRef> with) {
      std::vector<ElementRef> out;
      for (size_t k = 0; k < refs.size(); k++)
        if (k == i)
          out.insert(out.end(), with.begin(), with.end());
        else
          out.push_back(refs[k]);
      return out;
    };
    // A piece that is its whole again: the stem's split is gone.
    if (piece.piece && resolved == piece.of) {
      if (ref.pieces > 1) {
        offer(replaced({counted(resolved)}), 1);
        return PieceNowWhole(check.what, ref.name, kind, ref.pieces, resolved,
                             featureLabel(piece.splitBy) +
                                 " no longer splits it",
                             MeasureOf(body, at[i], kind));
      }
      continue;
    }
    if (piece.piece || ref.pieces == 0 || now[i] == ref.pieces)
      continue;
    // A whole name: the count of the sketch pieces its entity is now.
    SketchSeed seed;
    std::string sketch = "a sketch";
    if (sketches && ParseSketchSeed(ref.name, seed))
      if (const SketchSplit s = sketches(seed.tag, seed.entity);
          !s.sketch.empty())
        sketch = s.sketch;
    if (now[i] > ref.pieces) {
      std::vector<int> others;
      for (const int p : pieces)
        if (p != at[i])
          others.push_back(p);
      if (check.absorbs && check.absorbs(at[i], others)) {
        now[i] = ref.pieces; // the builder walks onto them: the same solid
        continue;
      }
      std::vector<std::string> pieceNames;
      std::vector<ElementRef> repicked;
      for (const int p : pieces) {
        pieceNames.push_back(nameAt(p));
        repicked.push_back(counted(nameAt(p)));
      }
      offer(replaced(repicked), repicked.size());
      const std::string was =
          ref.pieces == 1
              ? "one " + std::string(KindWord(kind))
              : std::to_string(ref.pieces) + " " + Plural(kind, ref.pieces);
      return check.what + " '" + ref.name + "' was " + was +
             " when picked and is " + std::to_string(now[i]) + " now (" +
             Quoted(pieceNames) + ", split in " + sketch +
             "); re-pick the ones you mean";
    }
    // Fewer sketch pieces than when picked: the one picked covers more.
    offer(replaced({counted(ref.name)}), 1);
    if (now[i] == 1)
      return PieceNowWhole(check.what, ref.name, kind, ref.pieces, resolved,
                           sketch + " no longer splits it",
                           MeasureOf(body, at[i], kind));
    return check.what + " '" + ref.name + "' was 1 of " +
           std::to_string(ref.pieces) + " pieces when picked and is 1 of " +
           std::to_string(now[i]) + " now (split in " + sketch + ")" +
           MeasureOf(body, at[i], kind) + "; re-pick it";
  }
  for (size_t i = 0; i < refs.size(); i++)
    if (refs[i].pieces == 0 && now[i] > 0)
      refs[i].pieces = now[i];
  return {};
}

std::string PickCountChanged(const RegenContext& ctx, const Body& body,
                             std::vector<ElementRef>& refs, ElementKind kind,
                             const PickCheck& check, RepickHint* hint) {
  return PickCountChanged(
      body, refs, kind, check, SketchSplitsOf(ctx),
      [&ctx](uint64_t id) -> std::string {
        if (const Feature* f = ctx.FindById(id))
          return f->GetName() + " (" + std::to_string(id) + ")";
        for (const auto& f : ctx.features)
          if (f && f->GetId() == id)
            return f->GetName() + " (" + std::to_string(id) + ")";
        return "feature " + std::to_string(id);
      },
      hint);
}

std::string PickCountChanged(const RegenContext& ctx,
                             std::vector<ElementRef>& refs, ElementKind kind,
                             const PickCheck& check, RepickHint* hint) {
  if (refs.empty())
    return {};
  const Body* body =
      FindOwningBodyOfAll(ctx.bodies, refs, kind, check.what, nullptr);
  if (body == nullptr)
    return {};
  return PickCountChanged(ctx, *body, refs, kind, check, hint);
}

} // namespace topo

PickedRefs PickedRefsOf(Feature& f) {
  PickedRefs out;
  if (auto* x = dynamic_cast<FilletFeature*>(&f))
    out.list = &x->edges;
  else if (auto* x = dynamic_cast<EdgeFlangeFeature*>(&f))
    out.list = &x->edges;
  else if (auto* x = dynamic_cast<HemFeature*>(&f))
    out.list = &x->edges;
  else if (auto* x = dynamic_cast<DraftFeature*>(&f))
    out.list = &x->faces;
  else if (auto* x = dynamic_cast<ShellFeature*>(&f))
    out.list = &x->openFaces;
  else if (auto* x = dynamic_cast<DeleteFaceFeature*>(&f))
    out.list = &x->faces;
  else if (auto* x = dynamic_cast<MoveFaceFeature*>(&f))
    out.list = &x->faces;
  else if (auto* x = dynamic_cast<OffsetFaceFeature*>(&f))
    out.list = &x->faces;
  else if (auto* x = dynamic_cast<ThreadFeature*>(&f))
    out.single = &x->face;
  return out;
}

bool ApplyRepick(Feature& f, const RepickHint& hint) {
  const PickedRefs refs = PickedRefsOf(f);
  if (refs.list != nullptr && !hint.refs.empty()) {
    *refs.list = hint.refs;
    return true;
  }
  if (refs.single != nullptr && hint.refs.size() == 1) {
    *refs.single = hint.refs.front();
    return true;
  }
  return false;
}
