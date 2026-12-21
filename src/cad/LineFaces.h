// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/CADKernel.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <vector>

// What a line through a shape can meet, read off its face table
// (docs/modeling/README.md#face-lookups-are-indexed), so that a question
// about a line costs the faces it passes, not the shape.
namespace cad {

// The faces at `indices` (CADShape::FacesNearLine's answer), each located
// and oriented as in the shape: a ray cast against them crosses them exactly
// as it crosses them in the whole shape. Out-of-range indices are skipped.
[[nodiscard]] std::vector<TopoDS_Face> FacesAt(const CADShape& shape,
                                               const std::vector<int>& indices);

// The shape's solids in TopExp_Explorer order, and where each one's faces
// start in the face table: the faces of solid k are the indices from
// `firstFace[k]` up to `firstFace[k + 1]` (the last up to the face count).
// Empty when the shape is one solid or none, or when a face lies in no
// solid: then only the whole shape says what is inside it.
struct SolidFaces {
  std::vector<TopoDS_Shape> solids;
  std::vector<int> firstFace;
  // The solid face `index` belongs to, -1 when out of range.
  [[nodiscard]] int SolidOf(int index) const;
};
[[nodiscard]] SolidFaces SolidsByFace(const CADShape& shape);

} // namespace cad
