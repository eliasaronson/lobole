// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What the STEP reader does to a file's shapes after OpenCASCADE has made
// them (docs/interchange/README.md#what-the-reader-does-to-a-step).

#include "cad/CADKernel.h"

#include <string>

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

// The shape's type, which a translator puts for the name of a shape the file
// did not name: not a name anyone gave it.
bool IsShapeTypeName(const std::string& name);

// Marks what a STEP carries beside its parts, by what it is
// (ImportedInstance::setAside): points and curves always, and a surface when
// the file places a solid as well. A system writes its construction planes
// and extracted faces beside the solid they were made for (AP242's
// supplemental geometry), as shapes of the same product or as products
// beside it. A surface is a part, and stays, when it is a named component of
// an assembly (a damper that is only skins), a named body of a part that has
// several, or when the file holds no solid at all. `surfaces` false marks the
// points and curves alone: an IGES's surfaces are its parts.
void SetAsideLooseGeometry(CADKernel::ImportedModel& model,
                           bool surfaces = true);

// Makes a mesh body of what a STEP gives as triangles alone (AP242's
// tessellated solids and shells): OpenCASCADE reads one as faces with a
// triangulation and no surface, which no B-Rep operation can answer about.
// A product that holds exact solids too becomes a part of both. `notes` says
// what was made.
void MeshBodiesOfTessellation(CADKernel::ImportedModel& model);

} // namespace cad
