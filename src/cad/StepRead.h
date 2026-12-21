// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What the STEP reader does to a file's shapes after OpenCASCADE has made
// them (docs/interchange/README.md#what-the-reader-does-to-a-step).

class TopoDS_Shape;

namespace cad {

// Gives every edge on a line whose origin lies far away an origin at the
// edge's own start, its p-curves with it; returns how many. The curve, the
// faces and the tolerances stay what they were: only the parameter is
// counted from somewhere near.
//
// A system may write a cone's or a round's generator from its far end, 2500
// km out (nist_stc_07). The edge then runs from t = -2499830.7 to
// -2499828.4, and a point of it is a sum of numbers that large: turned by
// any placement, or the 3D line against the p-curve on the surface, it
// comes out up to 1e-7 mm elsewhere, which is the tolerance itself. The
// reader's tolerances fit the pose it read, so the body was valid there and
// invalid in every other.
int NearLineOrigins(const TopoDS_Shape& shape);

} // namespace cad
