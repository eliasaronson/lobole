// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/SphericalFeatures.h"

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/ThreadStandards.h"
#include "core/parts/SphericalTable.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>

#include <cmath>
#include <numbers>

namespace swivel {

std::string FaceName(const Feature& f, const char* role) {
  return std::to_string(f.GetId()) + "/" + role;
}

std::string RoleOf(const std::string& elementName) {
  const size_t slash = elementName.rfind('/');
  if (slash == std::string::npos)
    return {};
  const std::string role = elementName.substr(slash + 1);
  for (const char* known :
       {kBore, kSphere, kOutside, kSideA, kSideB, kThread, kShankEnd})
    if (role == known)
      return role;
  return {};
}

} // namespace swivel

namespace {

template <class T> const T* SoleOf(const Document* doc) {
  if (doc == nullptr || doc->FeatureCount() != 1)
    return nullptr;
  return dynamic_cast<const T*>(doc->GetFeatures()[0].get());
}

// A ring of width `w` centred on z = 0 from radius `rIn` to `rOut`, its two
// outer corners chamfered by `c`: revolved, so its faces are one cylinder
// and two annuli however the caller cuts it next.
TopoDS_Shape Ring(double rIn, double rOut, double w, double c) {
  BRepBuilderAPI_MakePolygon poly;
  const auto at = [&](double r, double z) { poly.Add(gp_Pnt(r, 0.0, z)); };
  at(rIn, -w / 2);
  if (c > 0.0) {
    at(rOut - c, -w / 2);
    at(rOut, -w / 2 + c);
    at(rOut, w / 2 - c);
    at(rOut - c, w / 2);
  } else {
    at(rOut, -w / 2);
    at(rOut, w / 2);
  }
  at(rIn, w / 2);
  poly.Close();
  if (!poly.IsDone())
    throw Standard_Failure("ring section");
  BRepBuilderAPI_MakeFace face(poly.Wire(), /*OnlyPlane=*/true);
  if (!face.IsDone())
    throw Standard_Failure("ring face");
  BRepPrimAPI_MakeRevol revol(face.Face(),
                              gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
                              2.0 * std::numbers::pi);
  revol.Build();
  if (!revol.IsDone())
    throw Standard_Failure("ring revolve");
  return revol.Shape();
}

TopoDS_Shape Sphere(double r) {
  BRepPrimAPI_MakeSphere s(gp_Pnt(0, 0, 0), r);
  s.Build();
  if (!s.IsDone())
    throw Standard_Failure("sphere");
  return s.Shape();
}

// A cylinder of radius r along +X from x0 to x1.
TopoDS_Shape AlongX(double r, double x0, double x1) {
  BRepPrimAPI_MakeCylinder c(gp_Ax2(gp_Pnt(x0, 0, 0), gp_Dir(1, 0, 0)), r,
                             x1 - x0);
  c.Build();
  if (!c.IsDone())
    throw Standard_Failure("shank");
  return c.Shape();
}

TopoDS_Shape Cut(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepAlgoAPI_Cut op(a, b);
  op.Build();
  if (!op.IsDone())
    throw Standard_Failure("cut");
  return op.Shape();
}
TopoDS_Shape Fuse(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepAlgoAPI_Fuse op(a, b);
  op.Build();
  if (!op.IsDone())
    throw Standard_Failure("fuse");
  return op.Shape();
}
TopoDS_Shape Common(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepAlgoAPI_Common op(a, b);
  op.Build();
  if (!op.IsDone())
    throw Standard_Failure("common");
  return op.Shape();
}

// What the namer needs to tell the faces apart: the radii a cylinder may
// have and what each is, the planes' places.
struct Roles {
  double bore = -1, outside = -1, thread = -1; // cylinder radii
  double sideZ = -1;                           // |z| of the side faces
  double shankEndX = -1;                       // x of the shank's end face
};

// Names every face by what it IS, read off the built geometry (the
// BearingFeature way); the rest keep a positional name.
ElementMap NameFaces(const CADShape& solid, uint64_t id, const Roles& roles) {
  const std::string prefix = std::to_string(id);
  constexpr double kTol = 1e-6;
  ElementMap map;
  int index = 0;
  for (TopExp_Explorer ex(solid.GetShape(), TopAbs_FACE); ex.More();
       ex.Next(), index++) {
    const TopoDS_Face f = TopoDS::Face(ex.Current());
    const BRepAdaptor_Surface surface(f);
    GProp_GProps props;
    BRepGProp::SurfaceProperties(f, props);
    const gp_Pnt m = props.CentreOfMass();
    const char* role = nullptr;
    switch (surface.GetType()) {
    case GeomAbs_Sphere:
      role = swivel::kSphere;
      break;
    case GeomAbs_Cylinder: {
      const double r = surface.Cylinder().Radius();
      if (std::abs(r - roles.bore) < kTol)
        role = swivel::kBore;
      else if (std::abs(r - roles.outside) < kTol)
        role = swivel::kOutside;
      else if (std::abs(r - roles.thread) < kTol)
        role = swivel::kThread;
      break;
    }
    case GeomAbs_Plane: {
      const gp_Dir n = surface.Plane().Axis().Direction();
      if (std::abs(std::abs(n.Z()) - 1.0) < kTol && roles.sideZ > 0 &&
          std::abs(std::abs(m.Z()) - roles.sideZ) < kTol)
        role = m.Z() < 0 ? swivel::kSideA : swivel::kSideB;
      else if (std::abs(std::abs(n.X()) - 1.0) < kTol && roles.shankEndX > 0 &&
               std::abs(m.X() - roles.shankEndX) < kTol)
        role = swivel::kShankEnd;
      break;
    }
    default:
      break;
    }
    map.names[index] = role != nullptr
                           ? prefix + "/" + role
                           : prefix + "/face" + std::to_string(index);
  }
  topo::ApplyFallbackPasses(solid, map);
  return map;
}

// A name a role was expected to land on, or "" when two faces took it or
// none did — a body named wrong is refused, not published.
bool EveryRoleOnce(const ElementMap& map, uint64_t id,
                   std::initializer_list<const char*> roles,
                   std::string& missing) {
  for (const char* role : roles) {
    const std::string want = std::to_string(id) + "/" + role;
    int n = 0;
    for (const auto& [i, name] : map.names)
      n += name == want ? 1 : 0;
    if (n != 1) {
      missing = std::string(role) + (n == 0 ? " (none)" : " (several)");
      return false;
    }
  }
  return true;
}

} // namespace

const SphericalBearingFeature* SoleSphericalBearingOf(const Document* doc) {
  return SoleOf<SphericalBearingFeature>(doc);
}
const RodEndFeature* SoleRodEndOf(const Document* doc) {
  return SoleOf<RodEndFeature>(doc);
}
const SphericalInnerRingFeature* SoleInnerRingOf(const Document* doc) {
  return SoleOf<SphericalInnerRingFeature>(doc);
}

SphericalBearingFeature::SphericalBearingFeature(const std::string& name,
                                                 std::string designation)
    : designation(std::move(designation)) {
  m_name = name;
}
RodEndFeature::RodEndFeature(const std::string& name, std::string designation)
    : designation(std::move(designation)) {
  m_name = name;
}
SphericalInnerRingFeature::SphericalInnerRingFeature(const std::string& name,
                                                     std::string designation)
    : designation(std::move(designation)) {
  m_name = name;
}

bool SphericalBearingFeature::Execute(RegenContext& ctx) {
  std::string why;
  const parts::SphericalBearingRow* row =
      parts::FindSphericalBearing(designation, &why);
  if (row == nullptr) {
    SetError(why);
    return false;
  }
  CADShape solid;
  try {
    // The ring from the bore's radius out (any radius inside the sphere's
    // opening), then the sphere taken out of it.
    solid = CADShape(Cut(Ring(row->d / 2.0, row->D / 2.0, row->C, row->r2Min),
                         Sphere(row->dk / 2.0)));
  } catch (const Standard_Failure& f) {
    SetError("could not build " + designation + " from its dimensions (" +
             std::string(f.GetMessageString()) + ")");
    return false;
  }
  if (!solid.IsValid()) {
    SetError("could not build " + designation + " from its dimensions");
    return false;
  }
  Roles roles;
  roles.outside = row->D / 2.0;
  roles.sideZ = row->C / 2.0;
  ElementMap map = NameFaces(solid, GetId(), roles);
  if (std::string missing; !EveryRoleOnce(
          map, GetId(),
          {swivel::kSphere, swivel::kOutside, swivel::kSideA, swivel::kSideB},
          missing)) {
    SetError("the " + designation + " outer ring came out without its " +
             missing + " face");
    return false;
  }
  const std::string material = m_material.empty() ? "steel" : m_material;
  ctx.bodies.push_back({m_name.empty() ? designation : m_name, std::move(solid),
                        material, GetId()});
  ctx.bodies.back().elementMap = std::move(map);
  return true;
}

bool SphericalInnerRingFeature::Execute(RegenContext& ctx) {
  std::string why;
  parts::InnerRingDims dims;
  if (!parts::InnerRingOf(designation, dims, &why)) {
    SetError(why);
    return false;
  }
  CADShape solid;
  try {
    // The ball, cut to its width and bored. Its chamfers are left off: they
    // are on the bore's edges, inside what a pin fills.
    BRepPrimAPI_MakeCylinder slabOf(
        gp_Ax2(gp_Pnt(0, 0, -dims.B / 2.0), gp_Dir(0, 0, 1)), dims.dk, dims.B);
    slabOf.Build();
    const TopoDS_Shape slab = slabOf.Shape();
    const TopoDS_Shape ball =
        Common(Sphere(dims.dk / 2.0 - swivel::kBallClearance), slab);
    BRepPrimAPI_MakeCylinder bore(
        gp_Ax2(gp_Pnt(0, 0, -dims.B), gp_Dir(0, 0, 1)), dims.d / 2.0,
        2.0 * dims.B);
    bore.Build();
    solid = CADShape(Cut(ball, bore.Shape()));
  } catch (const Standard_Failure& f) {
    SetError("could not build the inner ring of " + designation + " (" +
             std::string(f.GetMessageString()) + ")");
    return false;
  }
  if (!solid.IsValid()) {
    SetError("could not build the inner ring of " + designation);
    return false;
  }
  Roles roles;
  roles.bore = dims.d / 2.0;
  roles.sideZ = dims.B / 2.0;
  ElementMap map = NameFaces(solid, GetId(), roles);
  if (std::string missing; !EveryRoleOnce(
          map, GetId(),
          {swivel::kSphere, swivel::kBore, swivel::kSideA, swivel::kSideB},
          missing)) {
    SetError("the " + designation + " inner ring came out without its " +
             missing + " face");
    return false;
  }
  const std::string material = m_material.empty() ? "steel" : m_material;
  ctx.bodies.push_back({m_name.empty() ? designation + " inner ring" : m_name,
                        std::move(solid), material, GetId()});
  ctx.bodies.back().elementMap = std::move(map);
  return true;
}

bool RodEndFeature::Execute(RegenContext& ctx) {
  std::string why;
  const parts::RodEndRow* row = parts::FindRodEnd(designation, &why);
  if (row == nullptr) {
    SetError(why);
    return false;
  }
  std::string threadWhy;
  const auto thread = threads::Resolve(row->thread, &threadWhy);
  if (!thread) {
    SetError("the thread of " + designation + " (" + row->thread +
             ") is not one the thread tables carry: " + threadWhy);
    return false;
  }
  const double major = thread->standard.majorDia;
  const double tap = threads::TapDrill(thread->standard);
  // Where the shank starts: halfway through the eye's wall, so it fuses with
  // the eye and stays clear of the ball's sphere.
  const double x0 = (row->dk / 2.0 + row->d2 / 2.0) / 2.0;
  const double xThread = row->h - row->threadLen;
  CADShape solid;
  try {
    TopoDS_Shape body = Ring(row->d / 2.0, row->d2 / 2.0, row->C1, 0.0);
    if (row->male) {
      // The thread over its catalogue length l1 up to the end face, and the
      // neck between it and the eye drawn at the thread's minor diameter
      // (the catalogue gives the neck no diameter): a separate face, so the
      // thread is exactly the stamped region.
      body = Fuse(body, AlongX(threads::MinorDiameter(thread->standard) / 2.0,
                               x0, xThread));
      body = Fuse(body, AlongX(major / 2.0, xThread, row->h));
    } else {
      // The neck d3 next to the eye, the shank d4 over the thread's depth
      // l3, and the tapped bore: its tap drill, l3 deep from the end face.
      body = Fuse(body, AlongX(row->neck / 2.0, x0, xThread));
      body = Fuse(body, AlongX(row->shank / 2.0, xThread, row->h));
    }
    body = Cut(body, Sphere(row->dk / 2.0));
    if (!row->male)
      body = Cut(body, AlongX(tap / 2.0, xThread, row->h + 1.0));
    solid = CADShape(body);
  } catch (const Standard_Failure& f) {
    SetError("could not build " + designation + " from its dimensions (" +
             std::string(f.GetMessageString()) + ")");
    return false;
  }
  if (!solid.IsValid()) {
    SetError("could not build " + designation + " from its dimensions");
    return false;
  }
  Roles roles;
  roles.outside = row->d2 / 2.0;
  roles.thread = row->male ? major / 2.0 : tap / 2.0;
  roles.sideZ = row->C1 / 2.0;
  roles.shankEndX = row->h;
  ElementMap map = NameFaces(solid, GetId(), roles);
  if (std::string missing; !EveryRoleOnce(map, GetId(),
                                          {swivel::kSphere, swivel::kOutside,
                                           swivel::kThread, swivel::kShankEnd},
                                          missing)) {
    SetError("the " + designation + " housing came out without its " + missing +
             " face");
    return false;
  }
  const std::string material = m_material.empty() ? "steel" : m_material;
  ctx.bodies.push_back({m_name.empty() ? designation : m_name, std::move(solid),
                        material, GetId()});
  Body& out = ctx.bodies.back();
  out.elementMap = std::move(map);
  // The shank's thread, of its hand: what a tapped hole or a stud engages
  // (docs/parts/README.md#rod-ends). The whole face is threaded — the male
  // face IS l1 long, the female bore l3 deep.
  out.threadRegions.push_back(
      {ElementRef{GetId(), swivel::FaceName(*this, swivel::kThread)},
       thread->standard.designation, 0.0, 0.0, row->male, row->rightHand});
  return true;
}
