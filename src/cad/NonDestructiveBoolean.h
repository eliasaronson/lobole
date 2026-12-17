// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRep_Tool.hxx>
#include <Precision.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS_Shape.hxx>

#include <algorithm>

namespace cad {

// Builds `op` (a default-constructed BRepAlgoAPI_Common/Cut/Fuse) on `a` and
// `b` WITHOUT writing to either. An OpenCASCADE boolean stores the p-curves it
// computes on its inputs' edges unless told not to, and the flag must be set
// BEFORE the build: the two-shape constructor builds at once, so
// `BRepAlgoAPI_Cut op(a, b); op.SetNonDestructive(true);` is silently
// destructive. tests/test_conventions.cpp fails on that form
// (docs/inspect/README.md#query-booleans-are-non-destructive).
//
// `fuzzy` > 0 builds with OCC's fuzzy option at that tolerance (model units):
// geometry closer than it counts as coincident. It is a refused boolean's one
// retry (docs/modeling/README.md#a-refused-boolean-gets-one-fuzzy-retry), and
// it comes through here because the retry runs on operands that are still
// the document's — it must leave them as it found them.
template <class Op>
bool BuildNonDestructive(Op& op, const TopoDS_Shape& a, const TopoDS_Shape& b,
                         double fuzzy = 0.0) {
  TopTools_ListOfShape args, tools;
  args.Append(a);
  tools.Append(b);
  op.SetArguments(args);
  op.SetTools(tools);
  op.SetNonDestructive(Standard_True);
  if (fuzzy > 0.0)
    op.SetFuzzyValue(fuzzy);
  op.Build();
  return op.IsDone();
}

// Builds the section of `a` by `b`: every section in src/ comes through
// here (tests/test_conventions.cpp). It asks for what a Cut or a Common
// always computes and a BRepAlgoAPI_Section leaves out: the curves'
// p-curves, and a walked curve's approximation by a smooth one.
//
// Without the p-curves OpenCASCADE finds a curve's tolerance by projecting
// points of it onto both faces, a search of the whole surface each, about
// 240 a curve; without the approximation a walked curve is a polyline of
// every step, up to 10,001 points, that each later stage walks again. One
// plane through a thread flank of 607 knots cost 609 s of CPU that way and
// 39 s this way (docs/performance/README.md#sections).
//
// Where the walk itself is erratic (a spiked surface) the approximation can
// leave the curve, and the kernel says so in the edge's tolerance. A curve
// on two surfaces is as loose as they are and the approximation besides, so
// an edge looser than `a`, `b` and 1e-4 mm together is not taken, and the
// section is built again the plain way. That way is no better on a sound
// curve: a polyline has no curvature, which a cam's follower is placed by.
inline bool BuildSection(BRepAlgoAPI_Section& op, const TopoDS_Shape& a,
                         const TopoDS_Shape& b) {
  const auto build = [&](bool smooth) {
    op.Approximation(smooth);
    op.ComputePCurveOn1(smooth);
    op.ComputePCurveOn2(smooth);
    return BuildNonDestructive(op, a, b);
  };
  const auto loosest = [](const TopoDS_Shape& s) {
    return std::max(BRep_Tool::MaxTolerance(s, TopAbs_FACE),
                    BRep_Tool::MaxTolerance(s, TopAbs_EDGE));
  };
  if (build(true) && !op.Shape().IsNull()) {
    const double tol = BRep_Tool::MaxTolerance(op.Shape(), TopAbs_EDGE);
    if (tol <= 1000.0 * Precision::Confusion() + loosest(a) + loosest(b))
      return true;
  }
  return build(false);
}

} // namespace cad
