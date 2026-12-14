// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/SweepCrossing.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepExtrema_SupportType.hxx>
#include <BRepFill_TypeOfContact.hxx>
#include <BRepLProp_CLProps.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <unordered_map>

namespace sweepcheck {

bool Configure(BRepOffsetAPI_MakePipeShell& shell,
               const std::vector<TopoDS_Wire>& profiles, SweepFrame frame,
               const TopoDS_Wire& guide, bool scaleToGuide,
               const gp_Dir& binormal) {
  // RightCorner mitres a sharp corner of the path, the two pieces meeting
  // on the corner's bisecting plane, as a sharp path means: RoundCorner
  // turned the section about the corner, and an 8 x 5 bar swept round a
  // right angle came out 2782.83 mm3 for the mitred 2800.
  shell.SetTransitionMode(BRepBuilderAPI_RightCorner);
  if (!guide.IsNull()) {
    // A guide curve (auxiliary spine) supersedes the frame: it carries the
    // sections as they travel -- the "two directions" sweep/loft.
    // ContactOnBorder makes them scale to touch the guide; NoContact only
    // reorients them.
    shell.SetMode(guide, /*CurvilinearEquivalence=*/Standard_True,
                  scaleToGuide ? BRepFill_ContactOnBorder : BRepFill_NoContact);
  } else {
    switch (frame) {
    case SweepFrame::Frenet:
      shell.SetMode(/*IsFrenet=*/Standard_True);
      break;
    case SweepFrame::CorrectedFrenet:
      shell.SetMode(/*IsFrenet=*/Standard_False);
      break;
    case SweepFrame::Fixed:
      break; // leave OCC's default discrete trihedron
    case SweepFrame::Binormal:
      shell.SetMode(binormal);
      break;
    }
  }
  for (const TopoDS_Wire& p : profiles) {
    if (p.IsNull())
      return false;
    shell.Add(p);
  }
  return true;
}

namespace {

struct PathSamples {
  std::vector<gp_Pnt> pts;
  std::vector<double> at; // arc length from the path's start
  double length = 0.0;
  bool closed = false;
  bool corner = false; // a sharp corner between two edges (or a cusp)
  // Each sharp corner: where, and the path's way in and out of it.
  struct Corner {
    gp_Pnt at;
    gp_Vec in, out;
  };
  std::vector<Corner> corners;
  double tightest = 0.0; // the least bend radius, +inf on a straight path
  double step = 0.0;     // samples at most this far apart along the path
};

// The path sampled at most `step` apart (and 64 times an edge that bends),
// with its sharp corners and the tightest bend it makes.
PathSamples SamplePath(const TopoDS_Wire& spine, double step,
                       int most = 20000) {
  PathSamples out;
  out.tightest = std::numeric_limits<double>::infinity();
  std::vector<BRepAdaptor_Curve> curves;
  std::vector<double> lengths;
  std::vector<bool> reversed;
  for (BRepTools_WireExplorer ex(spine); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(ex.Current()))
      continue;
    curves.emplace_back(ex.Current());
    reversed.push_back(ex.Orientation() == TopAbs_REVERSED);
    lengths.push_back(GCPnts_AbscissaPoint::Length(curves.back()));
    out.length += lengths.back();
  }
  if (out.length <= 0.0)
    return out;
  step = std::max(step, out.length / most);
  out.step = step;
  double before = 0.0;
  gp_Vec prevEnd;
  for (size_t k = 0; k < curves.size(); k++) {
    BRepAdaptor_Curve& c = curves[k];
    const double t0 = reversed[k] ? c.LastParameter() : c.FirstParameter();
    const double t1 = reversed[k] ? c.FirstParameter() : c.LastParameter();
    gp_Pnt p;
    gp_Vec d0, d1;
    c.D1(t0, p, d0);
    c.D1(t1, p, d1);
    if (reversed[k]) {
      d0.Reverse();
      d1.Reverse();
    }
    if (k > 0 && d0.Magnitude() > 1e-12 && prevEnd.Magnitude() > 1e-12 &&
        prevEnd.Angle(d0) > 1e-3) {
      out.corner = true;
      gp_Pnt at;
      c.D0(t0, at);
      out.corners.push_back({at, prevEnd.Normalized(), d0.Normalized()});
    }
    prevEnd = d1;
    // The tightest it bends: a circle's own radius, else sampled.
    if (c.GetType() == GeomAbs_Circle) {
      out.tightest = std::min(out.tightest, c.Circle().Radius());
    } else if (c.GetType() != GeomAbs_Line) {
      const int n = std::max(64, static_cast<int>(lengths[k] / step));
      for (int i = 0; i <= n; ++i) {
        BRepLProp_CLProps props(c, t0 + (t1 - t0) * i / n, 2, 1e-9);
        if (!props.IsTangentDefined()) {
          out.corner = true; // a cusp
          continue;
        }
        const double k2 = props.Curvature();
        if (k2 > 1e-12)
          out.tightest = std::min(out.tightest, 1.0 / k2);
      }
    }
    const int n =
        std::max(2, static_cast<int>(std::ceil(lengths[k] / step)) + 1);
    GCPnts_UniformAbscissa uni(c, n);
    if (uni.IsDone()) {
      // An edge's direction in the wire does not matter: only the distance
      // along the path between samples does, and it is the edge's own.
      for (int i = 1; i <= uni.NbPoints(); i++) {
        const double u = uni.Parameter(i);
        out.pts.push_back(c.Value(u));
        // Uniform in arc length from the edge's own first parameter.
        out.at.push_back(before + lengths[k] * (i - 1) / (uni.NbPoints() - 1));
      }
    }
    before += lengths[k];
  }
  out.closed =
      out.pts.size() > 2 && out.pts.front().Distance(out.pts.back()) < 1e-7;
  return out;
}

std::optional<SelfApproach> SelfApproachOf(const PathSamples& path,
                                           double radius) {
  if (path.pts.empty() || radius <= 0.0)
    return std::nullopt;
  const std::vector<gp_Pnt>& pts = path.pts;
  const double closer = 2.0 * radius * (1.0 - 1e-9);
  const double apart = M_PI * radius;
  // Cells a diameter wide: a pair nearer than that is in neighbouring ones.
  const double cell = 2.0 * radius;
  const auto key = [&](const gp_Pnt& p) {
    const auto c = [&](double v) {
      return static_cast<int64_t>(std::floor(v / cell)) & 0x1fffff;
    };
    return (c(p.X()) << 42) | (c(p.Y()) << 21) | c(p.Z());
  };
  std::unordered_map<int64_t, std::vector<size_t>> grid;
  for (size_t i = 0; i < pts.size(); i++)
    grid[key(pts[i])].push_back(i);
  std::optional<SelfApproach> best;
  for (size_t i = 0; i < pts.size(); i++) {
    for (int dx = -1; dx <= 1; dx++)
      for (int dy = -1; dy <= 1; dy++)
        for (int dz = -1; dz <= 1; dz++) {
          const gp_Pnt q(pts[i].X() + dx * cell, pts[i].Y() + dy * cell,
                         pts[i].Z() + dz * cell);
          const auto it = grid.find(key(q));
          if (it == grid.end())
            continue;
          for (const size_t j : it->second) {
            if (j <= i)
              continue;
            double along = std::abs(path.at[j] - path.at[i]);
            if (path.closed)
              along = std::min(along, path.length - along);
            if (along <= apart)
              continue;
            const double d = pts[i].Distance(pts[j]);
            if (d < closer && (!best || d < best->distance))
              best = SelfApproach{d, pts[i], pts[j]};
          }
        }
  }
  return best;
}

// A closed wire's boundary, in order, without repeating its first point:
// `perEdge[e]` points an edge (its start included), or, when `perEdge` is
// empty, sized here and written back.
bool SampleSection(const TopoDS_Wire& w, std::vector<int>& perEdge,
                   std::vector<gp_Pnt>& out) {
  out.clear();
  std::vector<TopoDS_Edge> edges;
  std::vector<bool> reversed;
  for (BRepTools_WireExplorer ex(w); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(ex.Current()))
      continue;
    edges.push_back(ex.Current());
    reversed.push_back(ex.Orientation() == TopAbs_REVERSED);
  }
  if (edges.empty())
    return false;
  if (perEdge.empty()) {
    int curved = 0;
    for (const TopoDS_Edge& e : edges)
      if (BRepAdaptor_Curve(e).GetType() != GeomAbs_Line)
        curved++;
    // About 96 points round a section, however many curved edges it has;
    // a straight edge in four, so a point of the section lies inside a
    // side's span and not only on its corners (two stacked flat strips
    // share their faces' planes, and only such a point is inside the other).
    const int each = curved == 0 ? 1 : std::max(4, 96 / curved);
    for (const TopoDS_Edge& e : edges)
      perEdge.push_back(BRepAdaptor_Curve(e).GetType() == GeomAbs_Line ? 4
                                                                       : each);
  } else if (perEdge.size() != edges.size()) {
    return false;
  }
  for (size_t k = 0; k < edges.size(); k++) {
    BRepAdaptor_Curve c(edges[k]);
    const double t0 = reversed[k] ? c.LastParameter() : c.FirstParameter();
    const double t1 = reversed[k] ? c.FirstParameter() : c.LastParameter();
    for (int i = 0; i < perEdge[k]; i++)
      out.push_back(c.Value(t0 + (t1 - t0) * i / perEdge[k]));
  }
  return out.size() >= 3;
}

gp_Vec Newell(const std::vector<gp_Pnt>& poly) {
  gp_Vec n(0, 0, 0);
  for (size_t k = 0; k < poly.size(); k++) {
    const gp_Pnt& a = poly[k];
    const gp_Pnt& b = poly[(k + 1) % poly.size()];
    n += gp_Vec((a.Y() - b.Y()) * (a.Z() + b.Z()),
                (a.Z() - b.Z()) * (a.X() + b.X()),
                (a.X() - b.X()) * (a.Y() + b.Y()));
  }
  return n;
}

gp_Pnt Centroid(const std::vector<gp_Pnt>& poly) {
  gp_XYZ c(0, 0, 0);
  for (const gp_Pnt& p : poly)
    c += p.XYZ();
  return gp_Pnt(c / static_cast<double>(poly.size()));
}

// Where segment pq passes through the inside of triangle abc (not along
// it, not through its edges), or nullopt.
std::optional<gp_Pnt> SegmentThrough(const gp_Pnt& p, const gp_Pnt& q,
                                     const gp_Pnt& a, const gp_Pnt& b,
                                     const gp_Pnt& c) {
  constexpr double eps = 1e-7;
  const gp_Vec e1(a, b), e2(a, c), d(p, q);
  const gp_Vec h = d.Crossed(e2);
  const double det = e1.Dot(h);
  if (std::abs(det) <= 1e-14 * d.Magnitude() * e1.Magnitude() * e2.Magnitude())
    return std::nullopt;
  const gp_Vec s(a, p);
  const double u = s.Dot(h) / det;
  if (u <= eps || u >= 1.0 - eps)
    return std::nullopt;
  const gp_Vec qv = s.Crossed(e1);
  const double v = d.Dot(qv) / det;
  if (v <= eps || u + v >= 1.0 - eps)
    return std::nullopt;
  const double t = e2.Dot(qv) / det;
  if (t <= eps || t >= 1.0 - eps)
    return std::nullopt;
  return p.Translated(d * t);
}

struct Tri {
  gp_Pnt v[3];
  int band = 0;
  double lo[3], hi[3];
};

} // namespace

std::optional<SelfApproach> PathSelfApproach(const TopoDS_Wire& spine,
                                             double radius) {
  if (radius <= 0.0)
    return std::nullopt;
  return SelfApproachOf(SamplePath(spine, radius / 8.0), radius);
}

std::optional<Crossing> CrossesItself(const std::vector<TopoDS_Wire>& profiles,
                                      const TopoDS_Wire& spine,
                                      SweepFrame frame,
                                      const TopoDS_Wire& guide,
                                      bool scaleToGuide, const gp_Dir& binormal,
                                      Stats* stats) {
  if (profiles.empty() || spine.IsNull())
    return std::nullopt;
  try {
    // How far each section reaches from the path, where it stands on it.
    double reach = 0.0;
    std::vector<gp_Pnt> pts;
    for (const TopoDS_Wire& p : profiles) {
      std::vector<int> perEdge;
      if (!SampleSection(p, perEdge, pts))
        return std::nullopt;
      BRepExtrema_DistShapeShape closest(
          BRepBuilderAPI_MakeVertex(Centroid(pts)).Vertex(), spine);
      if (!closest.IsDone() || closest.NbSolution() < 1)
        return std::nullopt;
      const gp_Pnt o = closest.PointOnShape2(1);
      for (const gp_Pnt& q : pts)
        reach = std::max(reach, q.Distance(o));
    }
    if (reach <= 0.0)
      return std::nullopt;

    // The quick answer: a path that bends no tighter than the sections reach
    // and comes back nowhere within twice it holds them apart, each in its
    // own plane square to the path (a tube that wide does not cross itself).
    // A guide carries and scales the sections its own way, and a mitred
    // corner turns them on the spot, so those are always sampled.
    // Sampled a quarter of the reach apart (at most 2000 times), so a
    // place between samples is within half a step of one: the quick test
    // takes the reach that much larger, which keeps it on the safe side.
    const PathSamples path = SamplePath(spine, reach / 4.0, /*most=*/2000);
    const double safe = reach + 0.5 * path.step;
    if (path.length <= 0.0)
      return std::nullopt;
    if (guide.IsNull() && !path.corner && path.tightest > safe * (1.0 + 1e-6) &&
        !SelfApproachOf(path, safe)) {
      return std::nullopt;
    }

    // The sweep's own sections, every third of the reach along the path,
    // carried by its own law (MakePipeShell::Simulate: evenly along the
    // path, each section as the sweep places it, scaled to a guide too).
    BRepOffsetAPI_MakePipeShell shell(spine);
    if (!Configure(shell, profiles, frame, guide, scaleToGuide, binormal))
      return std::nullopt;
    const int count = std::clamp(
        static_cast<int>(std::ceil(path.length / (reach / 3.0))) + 1, 17, 801);
    TopTools_ListOfShape simulated;
    shell.Simulate(count, simulated);
    struct Section {
      std::vector<gp_Pnt> pts;
      gp_Pnt centre;
      gp_Vec normal;
      double along = 0.0;
      bool trimmed = false; // cut back to a mitre, or the mitre itself
      int corner = -1;      // the sharp corner whose mitre it stands beside
    };
    std::vector<Section> secs;
    std::vector<int> perEdge;
    for (const TopoDS_Shape& s : simulated) {
      TopExp_Explorer wx(s, TopAbs_WIRE);
      if (!wx.More())
        return std::nullopt;
      Section sec;
      if (!SampleSection(TopoDS::Wire(wx.Current()), perEdge, sec.pts))
        return std::nullopt; // sections that do not correspond
      if (!secs.empty() && sec.pts.size() != secs.front().pts.size())
        return std::nullopt;
      sec.centre = Centroid(sec.pts);
      secs.push_back(std::move(sec));
    }
    if (secs.size() < 2)
      return std::nullopt;
    const size_t m = secs.front().pts.size();
    {
      double run = 0.0;
      for (size_t i = 1; i < secs.size(); i++)
        secs[i].along = run += secs[i].centre.Distance(secs[i - 1].centre);
      if (run > 0.0)
        for (Section& sec : secs)
          sec.along *= path.length / run;
    }
    // Each section's normal, pointed the way the path goes.
    for (size_t i = 0; i < secs.size(); i++) {
      gp_Vec t = Newell(secs[i].pts);
      const gp_Vec ahead(secs[i == 0 ? 0 : i - 1].centre,
                         secs[std::min(secs.size() - 1, i + 1)].centre);
      if (t.Magnitude() < 1e-12)
        return std::nullopt;
      t.Normalize();
      if (t.Dot(ahead) < 0.0)
        t.Reverse();
      secs[i].normal = t;
    }

    // A sharp corner is mitred: each piece runs to the plane bisecting the
    // corner and stops there. The sections either side of it, placed along
    // their own straight, reach past that plane on the corner's inside; each
    // point of them is taken back (or on) along its piece to the plane, and
    // the mitre itself goes in between the two pieces.
    const double spacing = path.length / std::max(1, count - 1);
    for (size_t ci = 0; ci < path.corners.size(); ci++) {
      const PathSamples::Corner& c = path.corners[ci];
      gp_Vec bisect = c.in + c.out;
      if (bisect.Magnitude() < 1e-9)
        continue;
      bisect.Normalize();
      // How far from the corner its mitre reaches: the section's reach
      // over the cosine of half the turn.
      const double zone =
          reach / std::max(bisect.Dot(c.in), 0.2) + 2.0 * spacing;
      for (Section& sec : secs)
        if (sec.centre.Distance(c.at) <= zone)
          sec.corner = static_cast<int>(ci);
      std::vector<int> side(secs.size(), 0); // 1 the way in, 2 the way out
      for (size_t i = 0; i < secs.size(); i++) {
        Section& sec = secs[i];
        if (sec.centre.Distance(c.at) > 4.0 * reach)
          continue;
        const bool in = sec.normal.Dot(c.in) >= sec.normal.Dot(c.out);
        const double across = sec.normal.Dot(bisect);
        if (across <= 1e-6)
          continue;
        side[i] = in ? 1 : 2;
        for (gp_Pnt& p : sec.pts) {
          const double past = gp_Vec(c.at, p).Dot(bisect);
          if ((in && past > 0.0) || (!in && past < 0.0)) {
            p.Translate(sec.normal * (-past / across));
            sec.trimmed = true;
          }
        }
      }
      for (size_t i = 0; i + 1 < secs.size(); i++) {
        if (side[i] != 1 || side[i + 1] != 2)
          continue;
        Section mitre = secs[i];
        const double across = mitre.normal.Dot(bisect);
        for (gp_Pnt& p : mitre.pts)
          p.Translate(mitre.normal * (-gp_Vec(c.at, p).Dot(bisect) / across));
        mitre.centre = Centroid(mitre.pts);
        mitre.normal = bisect;
        mitre.along = 0.5 * (secs[i].along + secs[i + 1].along);
        mitre.trimmed = true;
        secs.insert(secs.begin() + static_cast<long>(i) + 1, std::move(mitre));
        break;
      }
    }
    const int n = static_cast<int>(secs.size());
    if (stats != nullptr) {
      stats->detailed = true;
      stats->sections = n;
      stats->points = static_cast<int>(m);
    }
    const int bands = n - 1;
    // How many bands apart two places are: neighbours share an edge.
    const auto apart = [&](int a, int b) {
      int d = std::abs(a - b);
      if (path.closed)
        d = std::min(d, bands - d);
      return d;
    };
    // Two stretches beside the same mitre are its two pieces, which meet on
    // the bisecting plane by construction: not asked of each other (a
    // section i, or band i from section i to i + 1, and band j).
    const auto besideOneMitre = [&](int i, int j) {
      const int c = secs[i].corner;
      return c >= 0 && secs[j].corner == c && secs[j + 1].corner == c;
    };

    // A fold: a point of the section moves back against the way the path
    // goes (the sweep's Jacobian turns negative: the path bends tighter
    // than the section reaches toward the bend's centre). A mitre turns the
    // section on the spot, which is not a fold.
    std::optional<Crossing> fold;
    int foldAt = -1;
    double deepest = 0.0;
    for (int i = 0; i + 1 < n; i++) {
      const Section& a = secs[i];
      const Section& b = secs[i + 1];
      if (a.trimmed || b.trimmed ||
          gp_Vec(a.centre, b.centre).Dot(a.normal) <= 0.0 ||
          a.normal.Angle(b.normal) > M_PI / 4.0)
        continue;
      for (size_t k = 0; k < m; k++) {
        const gp_Vec moved(a.pts[k], b.pts[k]);
        const double back = std::max(moved.Dot(a.normal), moved.Dot(b.normal));
        if (back < -1e-9 * reach && -back > deepest) {
          deepest = -back;
          foldAt = i;
          fold = Crossing{Crossing::Kind::Fold, a.pts[k], a.along};
        }
      }
    }
    if (fold) {
      fold->length = path.length;
      // The bend where the section stands, and how far the section reaches
      // toward its centre; said only where the two agree it folds.
      BRepExtrema_DistShapeShape closest(
          BRepBuilderAPI_MakeVertex(secs[foldAt].centre).Vertex(), spine);
      if (closest.IsDone() && closest.NbSolution() >= 1 &&
          closest.SupportTypeShape2(1) == BRepExtrema_IsOnEdge) {
        double u = 0.0;
        closest.ParOnEdgeS2(1, u);
        BRepAdaptor_Curve c(TopoDS::Edge(closest.SupportOnShape2(1)));
        BRepLProp_CLProps props(c, u, 2, 1e-9);
        if (props.IsTangentDefined() && props.Curvature() > 1e-12) {
          gp_Dir towards;
          props.Normal(towards);
          const double bend = 1.0 / props.Curvature();
          const double into =
              gp_Vec(closest.PointOnShape2(1), fold->at).Dot(towards);
          if (into >= 0.9 * bend) {
            fold->bend = bend;
            fold->reach = into;
          }
        }
      }
      return fold;
    }

    // A meet, first by volume: a point of one section inside the body a
    // stretch of it further along (or back) sweeps. Each band between two
    // neighbouring sections is a slab between their planes; a point
    // between them lies in the band when it is inside the section
    // interpolated there. A section at least two bands away is asked.
    struct Box {
      double lo[3], hi[3];
    };
    std::vector<Box> boxes(static_cast<size_t>(bands));
    for (int j = 0; j < bands; j++) {
      Box& b = boxes[j];
      for (int x = 0; x < 3; x++) {
        b.lo[x] = std::numeric_limits<double>::infinity();
        b.hi[x] = -std::numeric_limits<double>::infinity();
      }
      for (const int s : {j, j + 1})
        for (const gp_Pnt& p : secs[s].pts)
          for (int x = 0; x < 3; x++) {
            b.lo[x] = std::min(b.lo[x], p.Coord(x + 1));
            b.hi[x] = std::max(b.hi[x], p.Coord(x + 1));
          }
    }
    const double bandCell = reach;
    const auto bandCellOf = [&](double v) {
      return static_cast<int64_t>(std::floor(v / bandCell));
    };
    const auto key = [](int64_t x, int64_t y, int64_t z) {
      return ((x & 0x1fffff) << 42) | ((y & 0x1fffff) << 21) | (z & 0x1fffff);
    };
    std::unordered_map<int64_t, std::vector<int>> bandGrid;
    for (int j = 0; j < bands; j++) {
      const Box& b = boxes[j];
      for (int64_t x = bandCellOf(b.lo[0]); x <= bandCellOf(b.hi[0]); x++)
        for (int64_t y = bandCellOf(b.lo[1]); y <= bandCellOf(b.hi[1]); y++)
          for (int64_t z = bandCellOf(b.lo[2]); z <= bandCellOf(b.hi[2]); z++)
            bandGrid[key(x, y, z)].push_back(j);
    }
    const double margin = 1e-4 * reach;
    std::vector<double> us(m), vs(m);
    for (int i = 0; i < n; i++)
      for (const gp_Pnt& p : secs[i].pts) {
        const auto it = bandGrid.find(
            key(bandCellOf(p.X()), bandCellOf(p.Y()), bandCellOf(p.Z())));
        if (it == bandGrid.end())
          continue;
        for (const int j : it->second) {
          if (std::min(apart(i, j), apart(i, j + 1)) < 2 ||
              besideOneMitre(i, j))
            continue;
          const Box& b = boxes[j];
          bool outside = false;
          for (int x = 0; x < 3 && !outside; x++)
            outside = p.Coord(x + 1) < b.lo[x] || p.Coord(x + 1) > b.hi[x];
          if (outside)
            continue;
          const Section& a = secs[j];
          const Section& c = secs[j + 1];
          if (a.normal.Angle(c.normal) > M_PI / 3.0)
            continue;
          const double d0 = gp_Vec(a.centre, p).Dot(a.normal);
          const double d1 = gp_Vec(c.centre, p).Dot(c.normal);
          if (!(d0 > 0.0 && d1 < 0.0))
            continue;
          const double t = d0 / (d0 - d1);
          gp_Vec nt = a.normal * (1.0 - t) + c.normal * t;
          if (nt.Magnitude() < 1e-12)
            continue;
          nt.Normalize();
          const gp_Pnt ct(a.centre.XYZ() * (1.0 - t) + c.centre.XYZ() * t);
          if (std::abs(gp_Vec(ct, p).Dot(nt)) >
              a.centre.Distance(c.centre) + margin)
            continue; // past where the two planes meet
          const gp_Dir w(nt);
          const gp_Dir u =
              std::abs(w.X()) < 0.9 ? w.Crossed(gp::DX()) : w.Crossed(gp::DY());
          const gp_Dir v = w.Crossed(u);
          for (size_t k = 0; k < m; k++) {
            const gp_Vec q(
                ct, gp_Pnt(a.pts[k].XYZ() * (1.0 - t) + c.pts[k].XYZ() * t));
            us[k] = q.Dot(gp_Vec(u));
            vs[k] = q.Dot(gp_Vec(v));
          }
          const double pu = gp_Vec(ct, p).Dot(gp_Vec(u));
          const double pv = gp_Vec(ct, p).Dot(gp_Vec(v));
          bool inside = false;
          double nearest = std::numeric_limits<double>::infinity();
          for (size_t k = 0; k < m; k++) {
            const size_t l = (k + 1) % m;
            if ((vs[k] > pv) != (vs[l] > pv) &&
                pu < us[k] + (pv - vs[k]) * (us[l] - us[k]) / (vs[l] - vs[k]))
              inside = !inside;
            const double eu = us[l] - us[k], ev = vs[l] - vs[k];
            const double len2 = eu * eu + ev * ev;
            const double f =
                len2 > 0.0
                    ? std::clamp(((pu - us[k]) * eu + (pv - vs[k]) * ev) / len2,
                                 0.0, 1.0)
                    : 0.0;
            nearest = std::min(
                nearest, std::hypot(pu - us[k] - f * eu, pv - vs[k] - f * ev));
          }
          if (!inside || nearest <= margin)
            continue;
          Crossing out{Crossing::Kind::Meet, p,
                       std::min(secs[i].along, a.along),
                       std::max(secs[i].along, a.along)};
          out.length = path.length;
          return out;
        }
      }

    // Then by surface: two stretches of the body's side that are not
    // neighbours cross (a thin crossing with no section point inside).
    // Each band is two triangles a boundary segment.
    std::vector<Tri> tris;
    tris.reserve(static_cast<size_t>(bands) * m * 2);
    double extent = 0.0;
    for (int i = 0; i < bands; i++)
      for (size_t k = 0; k < m; k++) {
        const size_t k1 = (k + 1) % m;
        const gp_Pnt& a = secs[i].pts[k];
        const gp_Pnt& b = secs[i + 1].pts[k];
        const gp_Pnt& c = secs[i + 1].pts[k1];
        const gp_Pnt& d = secs[i].pts[k1];
        for (const std::array<const gp_Pnt*, 3> t :
             {std::array{&a, &b, &c}, std::array{&a, &c, &d}}) {
          Tri tri;
          tri.band = i;
          for (int v = 0; v < 3; v++) {
            tri.v[v] = *t[v];
            for (int x = 0; x < 3; x++) {
              const double coord = t[v]->Coord(x + 1);
              tri.lo[x] = v == 0 ? coord : std::min(tri.lo[x], coord);
              tri.hi[x] = v == 0 ? coord : std::max(tri.hi[x], coord);
            }
          }
          for (int x = 0; x < 3; x++)
            extent = std::max(extent, tri.hi[x] - tri.lo[x]);
          tris.push_back(tri);
        }
      }
    // Cells as large as the largest triangle: each lies in at most two a side.
    const double cell = std::max(extent, 1e-9);
    const auto cellOf = [&](double v) {
      return static_cast<int64_t>(std::floor(v / cell));
    };
    std::unordered_map<int64_t, std::vector<int>> grid;
    grid.reserve(tris.size() * 2);
    for (size_t t = 0; t < tris.size(); t++) {
      const Tri& tri = tris[t];
      for (int64_t x = cellOf(tri.lo[0]); x <= cellOf(tri.hi[0]); x++)
        for (int64_t y = cellOf(tri.lo[1]); y <= cellOf(tri.hi[1]); y++)
          for (int64_t z = cellOf(tri.lo[2]); z <= cellOf(tri.hi[2]); z++)
            grid[key(x, y, z)].push_back(static_cast<int>(t));
    }
    for (const auto& [cellKey, inCell] : grid) {
      for (size_t x = 0; x < inCell.size(); x++)
        for (size_t y = x + 1; y < inCell.size(); y++) {
          const Tri& s = tris[inCell[x]];
          const Tri& t = tris[inCell[y]];
          if (apart(s.band, t.band) <= 1 || besideOneMitre(s.band, t.band))
            continue;
          bool disjoint = false;
          double meetLo[3];
          for (int c = 0; c < 3 && !disjoint; c++) {
            disjoint = s.hi[c] < t.lo[c] || t.hi[c] < s.lo[c];
            meetLo[c] = std::max(s.lo[c], t.lo[c]);
          }
          // A pair is asked in the one cell its overlap starts in.
          if (disjoint || key(cellOf(meetLo[0]), cellOf(meetLo[1]),
                              cellOf(meetLo[2])) != cellKey)
            continue;
          for (int e = 0; e < 6; e++) {
            const Tri& from = e < 3 ? s : t;
            const Tri& into = e < 3 ? t : s;
            const std::optional<gp_Pnt> hit =
                SegmentThrough(from.v[e % 3], from.v[(e + 1) % 3], into.v[0],
                               into.v[1], into.v[2]);
            if (!hit)
              continue;
            const Tri& first = s.band < t.band ? s : t;
            const Tri& second = s.band < t.band ? t : s;
            Crossing out{Crossing::Kind::Meet, *hit, secs[first.band].along,
                         secs[second.band + 1].along};
            out.length = path.length;
            return out;
          }
        }
    }
    return std::nullopt;
  } catch (const Standard_Failure&) {
    return std::nullopt;
  }
}

std::string Sentence(const Crossing& c, const std::string& what) {
  char buf[600];
  if (c.kind == Crossing::Kind::Fold) {
    if (c.bend > 0.0)
      std::snprintf(buf, sizeof buf,
                    "%s runs into itself: %.4g mm along its %.4g mm path, at "
                    "(%.4g, %.4g, %.4g), the path bends on a %.4g mm radius "
                    "and the profile reaches %.4g mm toward the bend's "
                    "centre, so the inside of the bend folds back through "
                    "itself; bend the path wider than %.4g mm there, or make "
                    "the profile reach less far into the bend",
                    what.c_str(), c.along, c.length, c.at.X(), c.at.Y(),
                    c.at.Z(), c.bend, c.reach, c.reach);
    else
      std::snprintf(buf, sizeof buf,
                    "%s runs into itself: %.4g mm along its %.4g mm path, at "
                    "(%.4g, %.4g, %.4g), the path bends tighter than the "
                    "profile reaches toward the bend's centre, so the inside "
                    "of the bend folds back through itself; bend the path "
                    "wider there, or make the profile smaller",
                    what.c_str(), c.along, c.length, c.at.X(), c.at.Y(),
                    c.at.Z());
  } else {
    std::snprintf(buf, sizeof buf,
                  "%s runs into itself: at (%.4g, %.4g, %.4g) the body swept "
                  "%.4g mm along its %.4g mm path passes through the body "
                  "swept %.4g mm along it; move those parts of the path "
                  "further apart than the profile is wide, or make the "
                  "profile smaller",
                  what.c_str(), c.at.X(), c.at.Y(), c.at.Z(), c.along, c.length,
                  c.alongTo);
  }
  return buf;
}

} // namespace sweepcheck
