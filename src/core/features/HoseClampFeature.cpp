// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/HoseClampFeature.h"

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/parts/HoseClampTable.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>

#include <cmath>
#include <cstdio>

const HoseClampFeature* SoleHoseClampOf(const Document* doc) {
  if (doc == nullptr || doc->FeatureCount() != 1)
    return nullptr;
  return dynamic_cast<const HoseClampFeature*>(doc->GetFeatures()[0].get());
}

HoseClampFeature::HoseClampFeature(const std::string& name, std::string size,
                                   double clampDMm)
    : size(std::move(size)), clampDMm(clampDMm) {
  m_name = name;
}

bool HoseClampFeature::Execute(RegenContext& ctx) {
  std::string why;
  const parts::HoseClampRow* row = parts::FindHoseClamp(size, &why);
  if (row == nullptr) {
    SetError(why);
    return false;
  }
  const double d = clampDMm;
  if (!(d >= row->dMin - 1e-9 && d <= row->dMax + 1e-9)) {
    char buf[200];
    std::snprintf(buf, sizeof buf,
                  "a DIN 3017 A %s clamps %g to %g mm; clamp_d_mm %g is "
                  "outside its range",
                  row->size.c_str(), row->dMin, row->dMax, d);
    SetError(buf);
    return false;
  }
  const double ri = d / 2.0;
  const double ro = ri + row->s1Max;
  const double half = row->b1 / 2.0;
  const std::string designation = parts::HoseClampDesignation(*row);

  CADShape solid;
  try {
    // The seam on -X, away from the housing, so neither of the band's
    // faces is split where the housing meets it.
    const gp_Ax2 axis(gp_Pnt(0, 0, -half), gp_Dir(0, 0, 1), gp_Dir(-1, 0, 0));
    BRepPrimAPI_MakeCylinder outer(axis, ro, row->b1);
    BRepPrimAPI_MakeCylinder inner(axis, ri, row->b1);
    // The housing envelope on +X: b2 along the axis, from the band's
    // inside out to h1, b2 round the band.
    const double hb = row->b2 / 2.0;
    BRepPrimAPI_MakeBox box(gp_Pnt(ri + row->s1Max * 0.5, -hb, -hb),
                            gp_Pnt(ri + row->h1, hb, hb));
    BRepAlgoAPI_Fuse fuse(outer.Shape(), box.Shape());
    fuse.Build();
    if (!fuse.IsDone())
      throw Standard_Failure("housing");
    // The housing is a stamped bridge, not a block: hollow through along
    // the band, its walls the band's thickness, so it weighs about what
    // sheet does.
    const double w = row->s1Max;
    BRepPrimAPI_MakeBox hollow(gp_Pnt(ro + w, -hb - 1.0, -hb + w),
                               gp_Pnt(ri + row->h1 - w, hb + 1.0, hb - w));
    BRepAlgoAPI_Cut open(fuse.Shape(), hollow.Shape());
    open.Build();
    if (!open.IsDone())
      throw Standard_Failure("housing hollow");
    BRepAlgoAPI_Cut cut(open.Shape(), inner.Shape());
    cut.Build();
    if (!cut.IsDone())
      throw Standard_Failure("band inside");
    solid = CADShape(cut.Shape());
  } catch (const Standard_Failure& failure) {
    SetError("could not build " + designation + " from its dimensions (" +
             std::string(failure.GetMessageString()) + ")");
    return false;
  }
  if (!solid.IsValid()) {
    SetError("could not build " + designation + " from its dimensions");
    return false;
  }
  const std::string prefix = std::to_string(GetId());
  constexpr double kTol = 1e-6;
  ElementMap map;
  int index = 0;
  for (TopExp_Explorer ex(solid.GetShape(), TopAbs_FACE); ex.More();
       ex.Next(), index++) {
    const BRepAdaptor_Surface surface(TopoDS::Face(ex.Current()));
    const char* role = nullptr;
    if (surface.GetType() == GeomAbs_Cylinder) {
      const double r = surface.Cylinder().Radius();
      role = std::abs(r - ri) < kTol   ? kBandInside
             : std::abs(r - ro) < kTol ? kBandOutside
                                       : nullptr;
    }
    map.names[index] = role != nullptr
                           ? prefix + "/" + role
                           : prefix + "/face" + std::to_string(index);
  }
  topo::ApplyFallbackPasses(solid, map);
  const std::string material = m_material.empty() ? "steel" : m_material;
  ctx.bodies.push_back({m_name.empty() ? designation : m_name, std::move(solid),
                        material, GetId()});
  ctx.bodies.back().elementMap = std::move(map);
  return true;
}
