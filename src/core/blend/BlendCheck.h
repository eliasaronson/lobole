// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The rolling-ball check (docs/modeling/README.md#the-rolling-ball-check):
// whether a built constant-radius Fillet's faces are where a ball of radius
// r rolling on both faces of each edge puts them. It reads the built solid
// and the input only, so it judges any builder's result alike.

#include <TopoDS_Shape.hxx>
#include <glm/glm.hpp>

#include <optional>
#include <string>
#include <vector>

namespace blend {

enum class Verdict { Exact, Off, NotChecked };
const char* VerdictName(Verdict v); // "exact", "off", "not_checked"

// An analytic blend face (a cylinder, torus or sphere) is held by its
// parameters, to this times the coordinates' own size: a ball centre 1000 mm
// from the origin is itself only good to 1e-13 of that, and the kernel's
// closed-form blends of a 20 mm block lie within 1e-13 mm
// (tests/test_blend_check.cpp).
inline constexpr double kAnalyticRel = 1e-9;
// Any other face, at its samples: an absolute and a relative floor, ten
// times the 1e-7 mm the kernel calls one point (Precision::Confusion).
inline constexpr double kSampledMm = 1e-6;
inline constexpr double kSampledRel = 1e-6;
// Its normal curvature across the spine, times r, may differ from 1 by the
// same tolerance over r: the curvature of an arc whose radius is right to it.
// The angle between a blend's and its neighbour's normals on the edge they
// share.
inline constexpr double kContactRad = 1e-4;
// The stations along a contact edge, as many as the volume reach measures
// an edge at (fit::ReachOf).
inline constexpr int kContactStations = 9;

struct CheckResult {
  Verdict verdict = Verdict::NotChecked;
  // Off: what is wrong and by how much. NotChecked: why.
  std::string why;
  // The largest departure of any blend face from the ball's radius, mm, and
  // where; the largest departure of (curvature x r) from 1; the largest
  // angle on a contact edge.
  double worstMm = 0.0;
  std::optional<glm::dvec3> atMm;
  double worstCurvature = 0.0;
  double worstContactRad = 0.0;
  int analytic = 0; // faces held by their parameters
  int sampled = 0;  // faces held at their samples
  // Corner patches with no closed form: held only to meeting every neighbour
  // tangentially and to lying outside the ball at every place it stops
  // (`corner: g1_only`). They do not make a result Exact by themselves.
  int cornersG1Only = 0;
};

// Judges `built`, a Fillet of radius `r` on the edges `edges` of `input`
// (indices of its edge map; the picked ones and those their tangent chains
// brought in).
CheckResult Check(const TopoDS_Shape& input, const std::vector<int>& edges,
                  double r, const TopoDS_Shape& built);

} // namespace blend
