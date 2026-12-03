// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/SnapHookFeature.h"

#include "cad/CADMaterials.h"
#include "core/BodyMode.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/PrintAllowance.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace {

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

// A coordinate as it can be copied back into a call: every figure a double
// carries.
std::string Full(double v) {
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.17g", v);
  return buf;
}

double TanDeg(double deg) { return std::tan(deg * std::numbers::pi / 180.0); }

// A point of the hook's outline: x along the beam from the face, v the way
// the nose points.
struct P2 {
  double x = 0.0, v = 0.0;
};

} // namespace

namespace snaphook {

double Concentration(double thicknessMm, double radiusMm) {
  if (!(thicknessMm > 0.0) || !(radiusMm > 0.0))
    return 1.0;
  return 1.0 + 0.13 * std::pow(thicknessMm / radiusMm, 0.9);
}

double TaperFactor(double rootThicknessMm, double tipThicknessMm) {
  if (!(rootThicknessMm > 0.0) || !(tipThicknessMm > 0.0))
    return 1.0;
  const double a = 1.0 - tipThicknessMm / rootThicknessMm;
  // The closed form loses its digits as a goes to 0, where it is a series.
  if (std::abs(a) < 1e-3)
    return 1.0 + 0.75 * a + 0.6 * a * a;
  const double b = 1.0 - a;
  return 3.0 * (2.0 * b - 0.5 * b * b - std::log(b) - 1.5) / (a * a * a);
}

Strain RootStrain(double lengthMm, double thicknessMm, double tipThicknessMm,
                  double radiusMm, double deflectionMm) {
  Strain s;
  if (!(lengthMm > 0.0) || !(thicknessMm > 0.0))
    return s;
  const double taper = TaperFactor(thicknessMm, tipThicknessMm);
  s.nominalPct =
      100.0 * 1.5 * thicknessMm * deflectionMm / (lengthMm * lengthMm * taper);
  s.concentration = Concentration(thicknessMm, radiusMm);
  // The moment where the fillet meets the beam, on a beam the fillet has
  // stiffened half its radius of.
  const double r = std::clamp(radiusMm, 0.0, lengthMm);
  const double bent = lengthMm - 0.5 * r;
  s.rootPct = s.concentration * 100.0 * 1.5 * thicknessMm * deflectionMm *
              (lengthMm - r) / (bent * bent * bent * taper);
  return s;
}

Elastica LargeDeflection(double lengthMm, double rootThicknessMm,
                         double tipThicknessMm, double deflectionMm) {
  Elastica out;
  if (!(lengthMm > 0.0) || !(rootThicknessMm > 0.0) || !(deflectionMm > 0.0))
    return out;
  const double tip = tipThicknessMm > 0.0 ? tipThicknessMm : rootThicknessMm;
  const double a = 1.0 - tip / rootThicknessMm;
  // In units of the length and the root's stiffness: the load linear theory
  // needs for the deflection is alpha = P L^2 / (E I0) = 3 (y / L) / taper.
  const double alpha =
      3.0 * (deflectionMm / lengthMm) / TaperFactor(rootThicknessMm, tip);
  // Marched from the tip (sigma = 0) to the root (1): theta the slope, xi
  // the distance from the tip across the load (its moment arm), eta along
  // it. d theta / d sigma = -alpha xi / i(sigma), i the stiffness there.
  struct State {
    double theta, xi, eta;
  };
  const auto stiffness = [&](double sigma) {
    const double t = 1.0 - a * (1.0 - sigma); // thickness over the root's
    return t * t * t;
  };
  const auto slope = [&](double sigma, const State& s) {
    return State{-alpha * s.xi / stiffness(sigma), std::cos(s.theta),
                 std::sin(s.theta)};
  };
  const auto march = [&](double tipSlope) {
    constexpr int kSteps = 400;
    const double h = 1.0 / kSteps;
    State s{tipSlope, 0.0, 0.0};
    const auto plus = [](const State& p, const State& d, double k) {
      return State{p.theta + k * d.theta, p.xi + k * d.xi, p.eta + k * d.eta};
    };
    for (int i = 0; i < kSteps; ++i) {
      const double sg = i * h;
      const State k1 = slope(sg, s);
      const State k2 = slope(sg + h / 2, plus(s, k1, h / 2));
      const State k3 = slope(sg + h / 2, plus(s, k2, h / 2));
      const State k4 = slope(sg + h, plus(s, k3, h));
      s = State{s.theta +
                    h / 6 * (k1.theta + 2 * k2.theta + 2 * k3.theta + k4.theta),
                s.xi + h / 6 * (k1.xi + 2 * k2.xi + 2 * k3.xi + k4.xi),
                s.eta + h / 6 * (k1.eta + 2 * k2.eta + 2 * k3.eta + k4.eta)};
    }
    return s;
  };
  // The root's slope is 0, and it rises with the tip's: bisect on that.
  double lo = 0.0, hi = std::numbers::pi / 2.0;
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (lo + hi);
    (march(mid).theta > 0.0 ? hi : lo) = mid;
  }
  const double tipSlope = 0.5 * (lo + hi);
  out.deflectionMm = march(tipSlope).eta * lengthMm;
  out.slopeDeg = tipSlope * 180.0 / std::numbers::pi;
  return out;
}

std::optional<double> AlongForce(double forceN, double faceDeg, double mu) {
  if (faceDeg >= 90.0)
    return std::nullopt;
  const double ta = TanDeg(faceDeg);
  if (mu * ta >= 1.0)
    return std::nullopt;
  return forceN * (mu + ta) / (1.0 - mu * ta);
}

} // namespace snaphook

// What a hook will be, or why it will not: every size resolved, where it
// stands, and the report. MakePlan builds nothing.
struct SnapHookFeature::Plan {
  std::string refusal;
  int body = -1;
  int faceIndex = -1;
  gp_Pnt origin;          // `at`, on the face
  gp_Dir axis{0, 0, 1};   // the face's outward normal: along the beam
  gp_Dir nose{1, 0, 0};   // `toward`, unit
  gp_Dir across{0, 1, 0}; // axis x nose: along the width
  Report report;
};

SnapHookFeature::SnapHookFeature(const std::string& name, ElementRef face)
    : face(std::move(face)) {
  m_name = name;
}

std::string SnapHookFeature::WhyIncomplete() const {
  if (face.name.empty())
    return "pick the flat face the hook grows from";
  if (glm::length(toward) <= 0.0)
    return "give `toward`, the way the hook's nose points along that face";
  return {};
}

SnapHookFeature::Plan
SnapHookFeature::MakePlan(const std::vector<Body>& bodies,
                          const printfit::Process* print,
                          const glm::dvec3& printUp) const {
  Plan plan;
  Report& r = plan.report;
  const auto refuse = [&](std::string why) {
    plan.refusal = std::move(why);
    return plan;
  };

  // Where: the face, the point on it, the way the nose points.
  std::string why;
  const Body* body = topo::FindOwningBody(bodies, face, topo::ElementKind::Face,
                                          "the hook's face", &why);
  if (body == nullptr)
    return refuse(why);
  plan.body = static_cast<int>(body - bodies.data());
  const auto faceIdx = body->elementMap.Resolve(face.name);
  if (!faceIdx)
    return refuse(topo::UnresolvedReason(bodies, face, topo::ElementKind::Face,
                                         "the hook's face"));
  plan.faceIndex = *faceIdx;
  glm::dvec3 centre, normal, uAxis;
  if (!body->shape.FacePlane(*faceIdx, centre, normal, uAxis))
    return refuse("a snap hook grows from a FLAT face, and this one is "
                  "curved: pick a planar face, or cut a flat for it");
  // A point and a direction are typed, or copied, to a few figures, and on
  // a face square to no world axis nothing so typed lies exactly in its
  // plane. So each is taken onto the plane when it is within what a typed
  // value carries -- 0.01 mm off it, half a degree out of it -- and refused
  // past that, the plane printed in full so it can be copied back.
  constexpr double kAtTolMm = 0.01;
  const double kTowardTol = std::sin(0.5 * std::numbers::pi / 180.0);
  glm::dvec3 where = at.value_or(centre);
  if (!at)
    r.derived.push_back("at_mm");
  const double off = glm::dot(where - centre, normal);
  if (std::abs(off) > kAtTolMm)
    return refuse("at_mm is " + Mm(std::abs(off)) +
                  " mm off the face's plane: give a point ON the face (its "
                  "centroid is [" +
                  Full(centre.x) + ", " + Full(centre.y) + ", " +
                  Full(centre.z) + "])");
  where -= off * normal;
  glm::dvec3 nose = glm::normalize(toward);
  if (std::abs(glm::dot(nose, normal)) > kTowardTol)
    return refuse("toward must lie IN the face's plane (the hook's nose "
                  "points along the face, and the beam stands off it): the "
                  "face's normal is [" +
                  Full(normal.x) + ", " + Full(normal.y) + ", " +
                  Full(normal.z) + "]");
  nose = glm::normalize(nose - glm::dot(nose, normal) * normal);
  plan.origin = gp_Pnt(where.x, where.y, where.z);
  plan.axis = gp_Dir(normal.x, normal.y, normal.z);
  plan.nose = gp_Dir(nose.x, nose.y, nose.z);
  plan.across = plan.axis.Crossed(plan.nose);
  r.at = where;
  r.axis = normal;
  r.toward = nose;

  // What is given, checked before anything is derived from it.
  struct Given {
    const char* key;
    const ExprValue& v;
  };
  for (const Given& g :
       {Given{"length_mm", length}, Given{"thickness_mm", thickness},
        Given{"tip_thickness_mm", tipThickness}, Given{"width_mm", width},
        Given{"undercut_mm", undercut}, Given{"lip_mm", lip},
        Given{"root_radius_mm", rootRadius},
        Given{"catch_thickness_mm", catchThickness},
        Given{"insertion_deg", insertionDeg},
        Given{"retention_deg", retentionDeg},
        Given{"design_factor", designFactor}, Given{"friction", friction}})
    if (!std::isfinite(g.v.value) || g.v.value < 0.0)
      return refuse(std::string(g.key) + " is " + Mm(g.v.value) +
                    ": it is more than 0, or left out to be derived");
  r.insertionDeg = insertionDeg.value > 0.0 ? insertionDeg.value : 30.0;
  r.retentionDeg = retentionDeg.value > 0.0 ? retentionDeg.value : 90.0;
  if (!(insertionDeg.value > 0.0))
    r.derived.push_back("insertion_deg");
  if (!(retentionDeg.value > 0.0))
    r.derived.push_back("retention_deg");
  if (r.insertionDeg >= 90.0)
    return refuse("insertion_deg is " + Mm(r.insertionDeg) +
                  ": the ramp is between 0 and 90 degrees from the beam's "
                  "axis, and at 90 it is no ramp");
  if (r.retentionDeg > 90.0)
    return refuse("retention_deg is " + Mm(r.retentionDeg) +
                  ": the catch face is over 0 and at most 90 degrees from "
                  "the beam's axis (90 holds for good, less lets go under a "
                  "pull)");
  if (designFactor.value > 0.0 && designFactor.value < 1.0)
    return refuse("design_factor is " + Mm(designFactor.value) +
                  ": it divides the permissible strain, so it is 1 or more");

  // The length: given, or what it passes through and a gap.
  r.length = length.value;
  if (!(r.length > 0.0)) {
    if (!(catchThickness.value > 0.0))
      return refuse("a snap hook needs its length: give length_mm (the root "
                    "to the catch), or catch_thickness_mm, what the hook "
                    "passes through");
    if (print == nullptr)
      return refuse("a hook's length from its catch needs the gap between "
                    "them: the part has no print process to take it from — "
                    "set one with set_print_process, or give length_mm");
    std::string gapWhy;
    const auto gap = printfit::ForBasic(*print, printfit::Printed::Gap,
                                        catchThickness.value, &gapWhy);
    if (!gap)
      return refuse("no gap for a hook's length from its catch: " + gapWhy);
    r.length = catchThickness.value + gap->allowanceMm / 2.0;
    r.derived.push_back("length_mm");
  }

  // The way it prints, and what strain that allows.
  if (print != nullptr) {
    const double along = std::abs(glm::dot(printUp, normal));
    const double thick = std::abs(glm::dot(printUp, nose));
    const double wide = std::abs(glm::dot(printUp, glm::cross(normal, nose)));
    r.flexPlane = along >= thick && along >= wide ? "upright"
                  : thick >= wide                 ? "across_layers"
                                                  : "in_layer";
    const printfit::Profile* prof = print->profile ? &*print->profile : nullptr;
    const double measured =
        prof == nullptr                  ? 0.0
        : r.flexPlane == "in_layer"      ? prof->snapStrainInLayerPct
        : r.flexPlane == "across_layers" ? prof->snapStrainAcrossLayersPct
                                         : 0.0; // nobody measures upright
    if (measured > 0.0) {
      r.limitPct = measured;
      r.limitFrom = "profile";
      r.limitSource = prof->snapStrainSource;
      r.designFactor = snaphook::kMeasuredFactor;
    } else {
      CADMaterials::MaterialType type;
      if (CADMaterials::MaterialLibrary::TryMaterialTypeFromString(
              print->material, type)) {
        const auto& row = CADMaterials::MaterialLibrary::GetMaterial(type);
        if (row.yieldStrainPct > 0.0) {
          r.limitPct = row.yieldStrainPct;
          r.limitFrom = "material";
          r.limitSource = row.yieldStrainBasis + "; not measured on a print";
          r.designFactor = snaphook::kUnmeasuredFactor;
        }
      }
    }
    if (designFactor.value > 0.0)
      r.designFactor = designFactor.value;
    if (r.limitPct > 0.0)
      r.permissiblePct = r.limitPct / r.designFactor;
  }

  // The thickness and the undercut: both given, or one from the other at
  // the permissible strain.
  r.thickness = thickness.value;
  r.undercut = undercut.value;
  const bool sized = r.thickness > 0.0 && r.undercut > 0.0;
  if (!(r.thickness > 0.0) && !(r.undercut > 0.0))
    return refuse("a snap hook needs thickness_mm or undercut_mm (how far "
                  "its nose stands proud, which is how far it bends): the "
                  "other is then what puts its root at the permissible "
                  "strain");
  // The fillet and the taper follow the thickness unless they are given.
  const auto radiusAt = [&](double t) {
    return rootRadius.value > 0.0 ? rootRadius.value : 0.5 * t;
  };
  const auto tipAt = [&](double t) {
    return tipThickness.value > 0.0 ? tipThickness.value : t;
  };
  const auto strainAt = [&](double t, double y) {
    return snaphook::RootStrain(r.length, t, tipAt(t), radiusAt(t), y).rootPct;
  };
  if (!sized) {
    if (print == nullptr)
      return refuse(std::string("a hook's ") +
                    (r.thickness > 0.0 ? "undercut" : "thickness") +
                    " comes from the strain its root may take, which is the "
                    "print's: the part has no print process — set one with "
                    "set_print_process, or give both thickness_mm and "
                    "undercut_mm");
    if (!(r.permissiblePct > 0.0))
      return refuse("'" + print->material +
                    "' states no yield strain and its print profile no snap "
                    "strain, so nothing says what a hook's root may take "
                    "(pla and petg state one): give both thickness_mm and "
                    "undercut_mm");
  }
  if (r.thickness > 0.0 && !(r.undercut > 0.0)) {
    r.undercut = r.permissiblePct / strainAt(r.thickness, 1.0);
    r.derived.push_back("undercut_mm");
  } else if (!(r.thickness > 0.0)) {
    // The strain rises with the thickness: the thickest beam that takes the
    // undercut, then DOWN to a whole number of what the printer lays its
    // thickness in.
    double lo = 0.0, hi = r.length;
    for (int i = 0; i < 80; ++i) {
      const double mid = 0.5 * (lo + hi);
      (strainAt(mid, r.undercut) > r.permissiblePct ? hi : lo) = mid;
    }
    const printfit::Profile* prof = print->profile ? &*print->profile : nullptr;
    const bool layers = r.flexPlane == "across_layers";
    const double step = prof == nullptr ? 0.0
                        : layers        ? prof->layerHeightMm
                                        : prof->lineWidthMm;
    if (!(step > 0.0))
      return refuse(std::string("a printed beam is a whole number of ") +
                    (layers ? "layers" : "wall lines") + " thick, and " +
                    printfit::Label(*print) + " states no " +
                    (layers ? "layer_height_mm" : "line_width_mm") +
                    ": print with a profile that does (set_print_process "
                    "{profile}), or give thickness_mm");
    r.thickness = std::floor(lo / step + 1e-9) * step;
    if (!(r.thickness > 0.0))
      return refuse("no beam of a whole " +
                    std::string(layers ? "layer" : "wall line") + " (" +
                    Mm(step) + " mm) bends " + Mm(r.undercut) + " mm at " +
                    Mm(r.length) + " mm under " + Mm(r.permissiblePct) +
                    " % at its root (the thickest that does is " + Mm(lo) +
                    " mm): a longer hook or a smaller undercut");
    r.derived.push_back("thickness_mm");
  }
  r.rootRadius = radiusAt(r.thickness);
  r.tipThickness = tipAt(r.thickness);
  if (!(rootRadius.value > 0.0))
    r.derived.push_back("root_radius_mm");
  if (!(tipThickness.value > 0.0))
    r.derived.push_back("tip_thickness_mm");
  r.width = width.value > 0.0 ? width.value : 0.5 * r.length;
  if (!(width.value > 0.0))
    r.derived.push_back("width_mm");
  r.lip = lip.value > 0.0 ? lip.value : 2.0 * r.undercut;
  if (!(lip.value > 0.0))
    r.derived.push_back("lip_mm");

  // What the sizes must be to one another.
  if (r.tipThickness > r.thickness)
    return refuse("tip_thickness_mm " + Mm(r.tipThickness) +
                  " is over the root's " + Mm(r.thickness) +
                  ": a hook tapers toward its tip, or not at all");
  if (r.undercut >= r.tipThickness)
    return refuse("an undercut of " + Mm(r.undercut) +
                  " mm is not under the beam's thickness at its tip, " +
                  Mm(r.tipThickness) +
                  ": the nose would be deeper than what carries it");
  if (r.lip < r.undercut)
    return refuse("lip_mm " + Mm(r.lip) + " is under the undercut " +
                  Mm(r.undercut) + ": the nose is at least as long as deep");
  const double ramp = r.undercut / TanDeg(r.insertionDeg);
  const double back =
      r.retentionDeg < 90.0 ? r.undercut / TanDeg(r.retentionDeg) : 0.0;
  if (ramp + back > r.lip + 1e-9)
    return refuse("a nose " + Mm(r.undercut) + " mm deep with a " +
                  Mm(r.insertionDeg) + " degree ramp and a " +
                  Mm(r.retentionDeg) + " degree catch is " + Mm(ramp + back) +
                  " mm long, over lip_mm " + Mm(r.lip) +
                  ": a longer lip or steeper faces");
  if (r.rootRadius >= r.length)
    return refuse("root_radius_mm " + Mm(r.rootRadius) +
                  " leaves no beam in a length of " + Mm(r.length));

  // On the face: the root with its fillets.
  try {
    const TopoDS_Face on = [&] {
      int i = 0;
      for (TopExp_Explorer ex(body->shape.GetShape(), TopAbs_FACE); ex.More();
           ex.Next(), ++i)
        if (i == *faceIdx)
          return TopoDS::Face(ex.Current());
      return TopoDS_Face();
    }();
    const double halfV = 0.5 * r.thickness + r.rootRadius;
    const double halfW = 0.5 * r.width;
    for (const auto& [sv, sw] : std::array<std::pair<double, double>, 4>{
             {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}) {
      const gp_Pnt corner =
          plan.origin.Translated(gp_Vec(plan.nose) * (sv * halfV) +
                                 gp_Vec(plan.across) * (sw * halfW));
      const BRepClass_FaceClassifier where2(on, corner, 1e-6);
      if (where2.State() != TopAbs_IN && where2.State() != TopAbs_ON)
        return refuse("the hook leaves its face: its root with the fillets "
                      "is " +
                      Mm(2.0 * halfV) + " x " + Mm(2.0 * halfW) +
                      " mm round at_mm, and a corner of that is off the "
                      "face — move at_mm, or a smaller hook");
    }
  } catch (const Standard_Failure& e) {
    return refuse(std::string("the hook's face could not be read: ") +
                  e.GetMessageString());
  }

  // What that does to the root, and what it takes to do it.
  r.strain = snaphook::RootStrain(r.length, r.thickness, r.tipThickness,
                                  r.rootRadius, r.undercut);
  r.elastica = snaphook::LargeDeflection(r.length, r.thickness, r.tipThickness,
                                         r.undercut);
  r.friction =
      friction.value > 0.0 ? friction.value : snaphook::kAssumedFriction;
  r.frictionGiven = friction.value > 0.0;
  if (print != nullptr) {
    CADMaterials::MaterialType type;
    if (CADMaterials::MaterialLibrary::TryMaterialTypeFromString(
            print->material, type)) {
      const double young =
          CADMaterials::MaterialLibrary::GetMaterial(type).youngGPa * 1000.0;
      // P = E w t^3 y / (4 L^3), over the taper's extra give.
      r.deflectionForceN = young * r.width * std::pow(r.thickness, 3) *
                           r.undercut /
                           (4.0 * std::pow(r.length, 3) *
                            snaphook::TaperFactor(r.thickness, r.tipThickness));
      r.insertionForceN =
          snaphook::AlongForce(r.deflectionForceN, r.insertionDeg, r.friction)
              .value_or(0.0);
      r.removalForceN =
          snaphook::AlongForce(r.deflectionForceN, r.retentionDeg, r.friction);
    }
  }
  r.valid = true;
  return plan;
}

std::string SnapHookFeature::WhyRefusedOn(const std::vector<Body>& input,
                                          const Document& doc) const {
  if (!WhyIncomplete().empty())
    return {};
  const auto& print = doc.PrintProcess();
  glm::dvec3 up =
      doc.PrintSettings().part.direction.value_or(glm::dvec3(0.0, 0.0, 1.0));
  up = glm::length(up) > 1e-12 ? glm::normalize(up) : glm::dvec3(0, 0, 1);
  const Plan plan = MakePlan(input, print ? &*print : nullptr, up);
  return plan.refusal.empty() ? "" : "SnapHook: " + plan.refusal;
}

bool SnapHookFeature::Execute(RegenContext& ctx) {
  report = {};
  if (!WhyIncomplete().empty())
    return true; // previewing: not placed yet
  Plan plan = MakePlan(ctx.bodies, ctx.print, ctx.printUp);
  if (!plan.refusal.empty()) {
    SetError(plan.refusal);
    return false;
  }
  const Report& r = plan.report;
  try {
    // The outline, counter-clockwise from the front fillet's foot on the
    // face: x along the beam, v toward the nose.
    const double t = r.thickness, rr = r.rootRadius, y = r.undercut;
    const double L = r.length, end = L + r.lip;
    const double front = 0.5 * t;
    // The back tapers; the front, which carries the nose, stays straight.
    const double backAtL = front - r.tipThickness;
    const double slope = (backAtL + front) / L; // dv/dx of the back
    const double backEnd = -front + slope * end;
    const auto to3 = [&](const P2& p) {
      return plan.origin.Translated(gp_Vec(plan.axis) * p.x +
                                    gp_Vec(plan.nose) * p.v +
                                    gp_Vec(plan.across) * (-0.5 * r.width));
    };
    BRepBuilderAPI_MakeWire wire;
    const auto lineTo = [&](const P2& a, const P2& b) {
      if (std::hypot(b.x - a.x, b.v - a.v) > 1e-9)
        wire.Add(BRepBuilderAPI_MakeEdge(to3(a), to3(b)).Edge());
    };
    // A fillet between the face (the line x = 0) and a beam side leaving
    // (0, v0) along (1, m): its foot on the face, its end on the side and
    // a point between them. `up` is +1 for the front, -1 for the back.
    struct Fillet {
      P2 foot, mid, end;
    };
    const auto fillet = [&](double v0, double m, double up) {
      const double len = std::hypot(1.0, m);
      const double ux = 1.0 / len, uv = m / len; // along the side
      // The angle between the face's line (0, up) and the side.
      const double half = 0.5 * std::acos(std::clamp(up * uv, -1.0, 1.0));
      const double d = rr / std::tan(half);
      const double bx = ux, bv = uv + up; // the bisector
      const double bl = std::hypot(bx, bv);
      const double hc = rr / std::sin(half);
      const P2 centre{bx / bl * hc, v0 + bv / bl * hc};
      return Fillet{{0.0, v0 + up * d},
                    {centre.x - bx / bl * rr, centre.v - bv / bl * rr},
                    {ux * d, v0 + uv * d}};
    };
    const Fillet ff = fillet(front, 0.0, 1.0);
    const Fillet fb = fillet(-front, slope, -1.0);
    const auto arc = [&](const P2& a, const P2& mid, const P2& b) {
      wire.Add(BRepBuilderAPI_MakeEdge(
                   GC_MakeArcOfCircle(to3(a), to3(mid), to3(b)).Value())
                   .Edge());
    };
    const double rampX = end - y / TanDeg(r.insertionDeg);
    const double catchX =
        L + (r.retentionDeg < 90.0 ? y / TanDeg(r.retentionDeg) : 0.0);
    lineTo(ff.foot, fb.foot);
    arc(fb.foot, fb.mid, fb.end);
    lineTo(fb.end, {end, backEnd});
    lineTo({end, backEnd}, {end, front});
    lineTo({end, front}, {rampX, front + y});
    lineTo({rampX, front + y}, {catchX, front + y});
    lineTo({catchX, front + y}, {L, front});
    lineTo({L, front}, ff.end);
    arc(ff.end, ff.mid, ff.foot);
    if (!wire.IsDone())
      throw Standard_Failure("the outline does not close");
    BRepBuilderAPI_MakeFace mf(wire.Wire(), Standard_True);
    if (!mf.IsDone())
      throw Standard_Failure("the outline does not make a face");
    BRepPrimAPI_MakePrism prism(mf.Face(), gp_Vec(plan.across) * r.width);
    if (!prism.IsDone())
      throw Standard_Failure("extruding the outline failed");
    const CADShape tool(prism.Shape());

    // Its faces by what they are on the hook.
    const std::string prefix = std::to_string(GetId());
    ElementMap toolMap;
    int index = 0;
    for (TopExp_Explorer ex(tool.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), index++) {
      const TopoDS_Face f = TopoDS::Face(ex.Current());
      const BRepAdaptor_Surface s(f);
      GProp_GProps props;
      BRepGProp::SurfaceProperties(f, props);
      const gp_Vec c(plan.origin, props.CentreOfMass());
      const double cx = c.Dot(gp_Vec(plan.axis));
      const double cv = c.Dot(gp_Vec(plan.nose));
      const double cw = c.Dot(gp_Vec(plan.across));
      const char* role = nullptr;
      if (s.GetType() == GeomAbs_Cylinder) {
        role = cv > 0.0 ? kRootFilletFront : kRootFilletBack;
      } else if (s.GetType() == GeomAbs_Plane) {
        gp_Dir n = s.Plane().Axis().Direction();
        if (f.Orientation() == TopAbs_REVERSED)
          n.Reverse();
        const double nx = n.Dot(plan.axis), nv = n.Dot(plan.nose);
        const double nw = n.Dot(plan.across);
        const double tol = 1e-6;
        if (std::abs(nw) > 1.0 - tol)
          role = cw < 0.0 ? kFlankLeft : kFlankRight;
        else if (nx < -1.0 + tol && std::abs(cx) < tol)
          role = nullptr; // the root, which the body swallows
        else if (nx > 1.0 - tol)
          role = kTip;
        else if (nv > 1.0 - tol)
          role = cv > front + 0.5 * y ? kLand : kFlankFront;
        else if (nv > tol && nx > tol)
          role = kRamp;
        else if (nv < -tol)
          role = kFlankBack;
        else
          role = kCatch; // faces back along the beam, square or leaning
      }
      toolMap.names[index] = role != nullptr
                                 ? prefix + "/" + role
                                 : prefix + "/face" + std::to_string(index);
    }
    topo::ApplyFallbackPasses(tool, toolMap);

    Body& body = ctx.bodies[plan.body];
    CheckedBoolean fused =
        CheckedBooleanNamed(m_name, BooleanOp::Union, body.name, body.shape,
                            body.elementMap, tool, toolMap, GetId());
    if (!fused.refusal.empty() || !fused.shape.IsValid()) {
      SetError("adding the hook to its body failed: " +
               (fused.refusal.empty() ? fused.error : fused.refusal));
      return false;
    }
    if (fused.fuzzy > 0.0)
      SetWarning(fused.warning);
    body.shape = std::move(fused.shape);
    body.elementMap = std::move(fused.map);
    // The nose, for the contact checks: what of this hook may pass through
    // another part (docs/inspect/README.md#designed-overlaps).
    SnapNose nose;
    nose.front = {body.createdBy, prefix + "/" + kFlankFront};
    nose.tip = {body.createdBy, prefix + "/" + kTip};
    nose.featureId = GetId();
    nose.hook = m_name;
    nose.undercut = r.undercut;
    nose.lip = r.lip;
    nose.width = r.width;
    body.snapNoses.push_back(std::move(nose));
  } catch (const Standard_Failure& e) {
    SetError(std::string("the hook failed: ") + e.GetMessageString());
    return false;
  }
  report = plan.report;
  if (report.permissiblePct > 0.0 &&
      report.strain.rootPct > report.permissiblePct * (1.0 + 1e-9))
    SetWarning("the root strain " + Mm(report.strain.rootPct) +
               " % is over the permissible " + Mm(report.permissiblePct) +
               " % (" + report.limitFrom + ": " + Mm(report.limitPct) +
               " % over a design factor of " + Mm(report.designFactor) +
               "): a longer or thinner beam, or a smaller undercut");
  return true;
}

nlohmann::json SnapHookFeature::ReportJson() const {
  if (!report.valid)
    return nullptr;
  const Report& r = report;
  const auto vec = [](const glm::dvec3& v) {
    return nlohmann::json::array({v.x, v.y, v.z});
  };
  nlohmann::json out{
      {"length_mm", r.length},
      {"thickness_mm", r.thickness},
      {"tip_thickness_mm", r.tipThickness},
      {"width_mm", r.width},
      {"undercut_mm", r.undercut},
      {"lip_mm", r.lip},
      {"root_radius_mm", r.rootRadius},
      {"insertion_deg", r.insertionDeg},
      {"retention_deg", r.retentionDeg},
      {"at_mm", vec(r.at)},
      {"axis", vec(r.axis)},
      {"toward", vec(r.toward)},
      {"derived", r.derived},
      {"nominal_strain_pct", r.strain.nominalPct},
      {"concentration", r.strain.concentration},
      {"root_strain_pct", r.strain.rootPct},
      {"tip_slope_deg", r.elastica.slopeDeg},
      {"elastica_deflection_mm", r.elastica.deflectionMm},
      {"linear_overstates_pct",
       r.elastica.deflectionMm > 0.0
           ? 100.0 * (r.undercut - r.elastica.deflectionMm) / r.undercut
           : 0.0}};
  if (!r.flexPlane.empty())
    out["flex_plane"] = r.flexPlane;
  if (r.limitPct > 0.0) {
    out["limit_pct"] = r.limitPct;
    out["limit_from"] = r.limitFrom;
    out["limit_source"] = r.limitSource;
    out["design_factor"] = r.designFactor;
    out["permissible_strain_pct"] = r.permissiblePct;
    out["within_limit"] = r.strain.rootPct <= r.permissiblePct * (1.0 + 1e-9);
  }
  if (r.deflectionForceN > 0.0) {
    out["deflection_force_n"] = r.deflectionForceN;
    out["insertion_force_n"] = r.insertionForceN;
    out["removal_force_n"] = r.removalForceN ? nlohmann::json(*r.removalForceN)
                                             : nlohmann::json(nullptr);
    out["friction"] = r.friction;
    out["friction_from"] = r.frictionGiven ? "given" : "assumed, not measured";
  }
  return out;
}
