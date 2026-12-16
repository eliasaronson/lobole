// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <TopoDS_Shape.hxx>

namespace topo {

// `shape` with every vertex whose faces are all planes, and that is off the
// point where they meet, moved onto it, every edge at it onto the line its
// two planes meet in, and the edges' far ends given the same exact point
// and tolerance; `shape` itself where no vertex is off, or where the result
// would not be valid. A vertex whose planes fix no point, or do not meet in
// one, is left as it is. The surfaces and the topology, and with them
// every explorer index (and so every index-keyed name), are kept.
//
// For a chamfer: OpenCASCADE's blend builder reads two faces meeting within
// 0.1 rad (5.7 degrees) as tangent (ChFi3d::IsTangentFaces), so it walks
// the edges of a polygon of 63 or more sides as one smooth contour and puts
// each corner of the chamfer where a tangent join would have it, off the
// corner by distance * tan(turn / 2) along the edge, with tolerances grown
// to cover the gap: the planes are right and the corners are not, and the
// volume between them is wrong
// (docs/modeling/README.md#a-chamfer-across-a-shallow-corner).
TopoDS_Shape TruePlanarCorners(const TopoDS_Shape& shape);

} // namespace topo
