// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/parts/BoltJoint.h"

#include "core/parts/FastenerTable.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <sstream>

namespace parts {

namespace {

constexpr const char* kClassTable = "bolt_property_classes";
constexpr const char* kStressAreaTable = "iso898_1_stress_area";
const double kTan30 = std::tan(std::numbers::pi / 6.0);

// The class rows, by class name, each with the largest d it covers, in
// file order (ascending d within a class).
struct ClassRow {
  double dMax = 0.0;
  std::map<std::string, double> values;
};
std::map<std::string, std::vector<ClassRow>> ClassRows(std::string* error) {
  std::map<std::string, std::vector<ClassRow>> out;
  const TableFile* file = Load(kClassTable, error);
  if (file == nullptr || file->tables.empty())
    return out;
  const Table& t = file->tables.front();
  for (const std::string& key : t.order) {
    const size_t colon = key.find(':');
    if (colon == std::string::npos)
      continue;
    ClassRow row;
    row.dMax = std::stod(key.substr(colon + 1));
    row.values = t.rows.at(key);
    out[key.substr(0, colon)].push_back(std::move(row));
  }
  return out;
}

std::vector<std::string> ClassNames() {
  std::vector<std::string> names;
  const TableFile* file = Load(kClassTable, nullptr);
  if (file == nullptr || file->tables.empty())
    return names;
  for (const std::string& key : file->tables.front().order) {
    const std::string name = key.substr(0, key.find(':'));
    if (std::find(names.begin(), names.end(), name) == names.end())
      names.push_back(name);
  }
  return names;
}

std::string Num(double v, int precision = 4) {
  std::ostringstream o;
  o.precision(precision);
  o << v;
  return o.str();
}

BoltRow Unchecked(const std::string& check, const std::string& rule,
                  const std::string& why) {
  BoltRow r;
  r.check = check;
  r.verdict = "unchecked";
  r.rule = rule;
  r.why = why;
  return r;
}

BoltRow Judged(const std::string& check, double value, double limit,
               const std::string& unit, bool atMost, const std::string& rule) {
  BoltRow r;
  r.check = check;
  r.value = value;
  r.limit = limit;
  r.unit = unit;
  r.bound = atMost ? "at_most" : "at_least";
  r.rule = rule;
  const bool pass = atMost ? value <= limit : value >= limit;
  r.verdict = pass ? "pass" : "fail";
  return r;
}

} // namespace

std::string KnownClasses() {
  std::string out;
  for (const std::string& n : ClassNames())
    out += (out.empty() ? "" : ", ") + n;
  return out;
}

bool IsKnownClass(const std::string& name) {
  const std::vector<std::string> names = ClassNames();
  return std::find(names.begin(), names.end(), name) != names.end();
}

std::optional<PropertyClass>
ClassFor(const std::string& name, const std::string& size, std::string* error) {
  const auto fail =
      [&](const std::string& why) -> std::optional<PropertyClass> {
    if (error)
      *error = why;
    return std::nullopt;
  };
  std::string loadWhy;
  const auto rows = ClassRows(&loadWhy);
  if (rows.empty())
    return fail("the property class table did not load: " + loadWhy);
  const auto it = rows.find(name);
  if (it == rows.end())
    return fail("\"" + name + "\" is not a property class this build knows; " +
                "it knows " + KnownClasses() +
                " (ISO 898-1 for carbon and alloy steel, ISO 3506-1 for "
                "austenitic stainless)");
  if (!size.starts_with("M"))
    return fail("class " + name +
                " is a metric screw's (ISO 898-1, ISO "
                "3506-1); " +
                size +
                " is not a metric size, and no inch grade (SAE J429, ASTM "
                "A574) is stocked");
  const std::optional<double> d = NominalDiameter(size);
  if (!d)
    return fail("\"" + size + "\" is not a metric size");
  const bool stainless = it->second.front().values.count("Steel") != 0 &&
                         it->second.front().values.at("Steel") == 0.0;
  for (const ClassRow& row : it->second) {
    if (*d > row.dMax + 1e-9)
      continue;
    PropertyClass c;
    c.name = name;
    c.standard = stainless ? "ISO 3506-1" : "ISO 898-1";
    c.proofMPa = row.values.at("Sp");
    c.yieldMPa = row.values.at("Rp02");
    c.tensileMPa = row.values.at("Rm");
    c.proofIsYield = row.values.count("ProofIsYield") != 0 &&
                     row.values.at("ProofIsYield") != 0.0;
    c.material = stainless ? "stainless_steel" : "steel";
    return c;
  }
  return fail("class " + name + " is given by " +
              (stainless ? std::string("ISO 3506-1") : "ISO 898-1") +
              " to d = " + Num(it->second.back().dMax) + " mm; " + size +
              " is beyond it");
}

double StressAreaFormula(double d, double pitch) {
  const double d2 = d - 0.649519 * pitch;
  const double d3 = d - 1.226869 * pitch;
  const double ds = 0.5 * (d2 + d3);
  return std::numbers::pi / 4.0 * ds * ds;
}

std::optional<ThreadGeometry> MetricThread(const std::string& size,
                                           std::string* error) {
  std::string why;
  const auto area = Dimensions(kStressAreaTable, size, &why);
  if (!area) {
    if (error)
      *error = "ISO 898-1 Table 4 gives no stress area for " + size + " (" +
               why + ")";
    return std::nullopt;
  }
  // The pitch from the same table: ISO 4762's (CoarsePitch) stops at M36.
  const auto pit = area->find("P");
  const std::optional<double> pitch =
      pit != area->end() ? std::optional<double>(pit->second) : std::nullopt;
  const auto d = NominalDiameter(size);
  if (!pitch || !d) {
    if (error)
      *error = "ISO 898-1 Table 4 gives no pitch for " + size;
    return std::nullopt;
  }
  ThreadGeometry g;
  g.size = size;
  g.d = *d;
  g.pitch = *pitch;
  g.d2 = *d - 0.649519 * *pitch;
  g.d3 = *d - 1.226869 * *pitch;
  g.stressArea = area->at("As");
  return g;
}

double TighteningTorqueNmm(double preloadN, const ThreadGeometry& thread,
                           double muThread, double muHead,
                           double bearingMeanMm) {
  return preloadN * (0.16 * thread.pitch + 0.58 * thread.d2 * muThread +
                     muHead * bearingMeanMm * 0.5);
}

double PreloadFromTorque(double torqueNmm, const ThreadGeometry& thread,
                         double muThread, double muHead, double bearingMeanMm) {
  const double lever = 0.16 * thread.pitch + 0.58 * thread.d2 * muThread +
                       muHead * bearingMeanMm * 0.5;
  return lever > 0.0 ? torqueNmm / lever : 0.0;
}

double BoltStiffness(double d, double stressArea, double youngMPa,
                     double plainInGrip, double threadInGrip) {
  const double ad = std::numbers::pi / 4.0 * d * d;
  const double denom = ad * threadInGrip + stressArea * plainInGrip;
  return denom > 0.0 ? ad * stressArea * youngMPa / denom : 0.0;
}

double FrustumStiffness(double t, double D, double d, double youngMPa) {
  if (t <= 0.0)
    return 0.0;
  const double num = (2.0 * kTan30 * t + D - d) * (D + d);
  const double den = (2.0 * kTan30 * t + D + d) * (D - d);
  const double ln = std::log(num / den);
  return ln > 0.0 ? kTan30 * std::numbers::pi * youngMPa * d / ln : 0.0;
}

double MemberStiffness(const std::vector<GripLayer>& layers, double d,
                       double headBearing, double farBearing) {
  double grip = 0.0;
  for (const GripLayer& l : layers)
    grip += l.thickness;
  if (grip <= 0.0)
    return 0.0;
  const double mid = 0.5 * grip;
  double compliance = 0.0;
  double at = 0.0;
  const auto piece = [&](double a, double b, double E) {
    if (b - a <= 1e-12)
      return true;
    if (E <= 0.0)
      return false;
    // The frustum grows from the nearer bearing face.
    const double D = b <= mid + 1e-12 ? headBearing + 2.0 * a * kTan30
                                      : farBearing + 2.0 * (grip - b) * kTan30;
    const double k = FrustumStiffness(b - a, D, d, E);
    if (k <= 0.0)
      return false;
    compliance += 1.0 / k;
    return true;
  };
  for (const GripLayer& l : layers) {
    const double a = at, b = at + l.thickness;
    at = b;
    if (a < mid && b > mid) {
      if (!piece(a, mid, l.youngMPa) || !piece(mid, b, l.youngMPa))
        return 0.0;
    } else if (!piece(a, b, l.youngMPa)) {
      return 0.0;
    }
  }
  return compliance > 0.0 ? 1.0 / compliance : 0.0;
}

glm::dvec3 Centroid(const std::vector<glm::dvec3>& at) {
  glm::dvec3 c(0.0);
  for (const glm::dvec3& p : at)
    c += p;
  return at.empty() ? c : c / static_cast<double>(at.size());
}

std::vector<glm::dvec3> ShareGroupLoad(const std::vector<glm::dvec3>& at,
                                       const glm::dvec3& normalIn,
                                       const glm::dvec3& force,
                                       const glm::dvec3& moment) {
  std::vector<glm::dvec3> out(at.size(), glm::dvec3(0.0));
  if (at.empty())
    return out;
  const glm::dvec3 n = glm::normalize(normalIn);
  const double count = static_cast<double>(at.size());
  const glm::dvec3 c = Centroid(at);
  // An in-plane basis.
  const glm::dvec3 e1 =
      glm::normalize(std::abs(n.x) < 0.9 ? glm::cross(n, glm::dvec3(1, 0, 0))
                                         : glm::cross(n, glm::dvec3(0, 1, 0)));
  const glm::dvec3 e2 = glm::cross(n, e1);
  std::vector<glm::dvec3> r(at.size());
  double polar = 0.0, ixx = 0.0, iyy = 0.0, ixy = 0.0;
  for (size_t i = 0; i < at.size(); i++) {
    const glm::dvec3 v = at[i] - c;
    r[i] = v - glm::dot(v, n) * n;
    const double x = glm::dot(r[i], e1), y = glm::dot(r[i], e2);
    polar += x * x + y * y;
    ixx += x * x;
    iyy += y * y;
    ixy += x * y;
  }
  const double torsion = glm::dot(moment, n);
  const glm::dvec3 bending = moment - torsion * n;
  // I u = n x M_b in the plane (derivation in the header's rule): the
  // tension a bolt takes is (u . r_i).
  const glm::dvec3 rhs = glm::cross(n, bending);
  const double bx = glm::dot(rhs, e1), by = glm::dot(rhs, e2);
  double ux = 0.0, uy = 0.0;
  const double det = ixx * iyy - ixy * ixy;
  const double scale = std::max(ixx + iyy, 1e-30);
  if (std::abs(det) > 1e-12 * scale * scale) {
    ux = (iyy * bx - ixy * by) / det;
    uy = (-ixy * bx + ixx * by) / det;
  } else if (scale > 1e-12) {
    // On one line: only the moment that line can resist, along it.
    const double ax = ixx >= iyy ? 1.0 : 0.0, ay = ixx >= iyy ? 0.0 : 1.0;
    glm::dvec2 dir(ax, ay);
    if (std::abs(ixy) > 1e-12) {
      // The line's direction: the principal axis of the larger moment.
      const double th = 0.5 * std::atan2(2.0 * ixy, ixx - iyy);
      dir = glm::dvec2(std::cos(th), std::sin(th));
    }
    const double ii =
        ixx * dir.x * dir.x + 2.0 * ixy * dir.x * dir.y + iyy * dir.y * dir.y;
    const double proj = bx * dir.x + by * dir.y;
    if (ii > 1e-12) {
      ux = dir.x * proj / ii;
      uy = dir.y * proj / ii;
    }
  }
  const glm::dvec3 u = ux * e1 + uy * e2;
  for (size_t i = 0; i < at.size(); i++) {
    glm::dvec3 f = force / count;
    if (polar > 1e-12)
      f += torsion * glm::cross(n, r[i]) / polar;
    f += glm::dot(u, r[i]) * n;
    out[i] = f;
  }
  return out;
}

BoltJointResult EvaluateBoltJoint(const BoltJointInput& in) {
  using InputSolved = BoltJointInput::Solved;
  BoltJointResult out;
  const ThreadGeometry& th = in.thread;
  const double d = th.d;
  const double at = th.stressArea;
  const bool haveClass = in.cls.has_value();
  const std::string noClass =
      in.classWhy.empty() ? "the screw has no property class" : in.classWhy;
  if (haveClass)
    out.proofLoadN = in.cls->proofMPa * at;
  const std::string proofWord =
      haveClass && in.cls->proofIsYield
          ? "R_p0.2 (" + in.cls->standard + " gives no proof stress)"
          : "the proof load";

  // ---- the grip and its stiffness
  std::vector<GripLayer> grip;
  double gripLength = 0.0;
  std::string stiffWhy;
  for (const BoltJointInput::Layer& l : in.layers) {
    const double t = l.tapped ? 0.5 * std::min(l.engaged, d) : l.thickness;
    if (t <= 0.0)
      continue;
    if (l.youngMPa <= 0.0 && stiffWhy.empty())
      stiffWhy = "'" + l.name + "' has no modulus" +
                 (l.materialWhy.empty() ? "" : " (" + l.materialWhy + ")");
    grip.push_back({t, l.youngMPa});
    gripLength += t;
  }
  out.grip = gripLength;
  const double plainIn = std::min(in.plainLength, gripLength);
  out.boltStiffness =
      BoltStiffness(d, at, in.boltYoungMPa, plainIn, gripLength - plainIn);
  if (stiffWhy.empty() && in.boltYoungMPa <= 0.0)
    stiffWhy = "the screw's material has no modulus";
  if (stiffWhy.empty()) {
    out.memberStiffness =
        MemberStiffness(grip, d, in.headBearing,
                        in.nutBearing > 0.0 ? in.nutBearing : in.headBearing);
    if (out.memberStiffness > 0.0 && out.boltStiffness > 0.0)
      out.jointConstant =
          out.boltStiffness / (out.boltStiffness + out.memberStiffness);
    else
      stiffWhy = "the grip has no length to be stiff over";
  }
  const char* kStiffRule =
      "C = k_b / (k_b + k_m): Shigley eq. 8-17 (bolt) and 8-20 (members as "
      "30-degree frusta)";

  // ---- the preload
  const double dkm = 0.5 * (in.headBearing + in.headHole);
  if (in.solved) {
    out.preloadN = in.solved->preloadN;
    out.preloadBasis = "the study's preload";
  } else if (in.preloadN) {
    out.preloadN = *in.preloadN;
    out.preloadBasis = "stated";
  } else if (in.torqueNm && in.friction) {
    if (in.headHole > 0.0) {
      out.preloadN = PreloadFromTorque(*in.torqueNm * 1000.0, th, *in.friction,
                                       *in.friction, dkm);
      out.preloadBasis = "from the stated torque " + Num(*in.torqueNm) +
                         " N m at friction " + Num(*in.friction) +
                         ", VDI 2230 Part 1";
    } else {
      out.preloadBasis = "the hole under the head was not found, so the "
                         "stated torque gives no preload (VDI 2230 reads "
                         "its bearing diameter)";
    }
  } else if (haveClass) {
    out.preloadN = kPreloadDefaultFraction * *out.proofLoadN;
    out.preloadBasis = std::string(kPreloadDefaultRule) + "; none stated";
  } else {
    out.preloadBasis = noClass + ", and no preload or torque is stated";
  }
  if (in.torqueNm)
    out.torqueNm = *in.torqueNm;
  else if (out.preloadN && in.friction && in.headHole > 0.0)
    out.torqueNm = TighteningTorqueNmm(*out.preloadN, th, *in.friction,
                                       *in.friction, dkm) /
                   1000.0;

  std::vector<BoltRow>& rows = out.rows;
  const double P = std::max(in.axialN, 0.0);
  const bool needC = in.loaded && P > 0.0;

  // ---- tension and separation
  std::optional<double> boltForce;
  // The clamp left across the interfaces, from a study's preload.
  std::optional<double> solvedClamp;
  if (in.loaded && in.solved) {
    const InputSolved& sv = *in.solved;
    boltForce = sv.boltN;
    solvedClamp = sv.clampN;
    if (P > 0.0)
      out.studyJointConstant = (sv.boltN - sv.preloadN) / P;
    const char* kTensionRule =
        "F_b from the study's solve -- the preload and the share of the "
        "load the joint's own stiffness puts on the screw -- against the "
        "proof load S_p A_t (ISO 898-1)";
    if (!haveClass)
      rows.push_back(Unchecked("tension", kTensionRule, noClass));
    else {
      BoltRow r =
          Judged("tension", sv.boltN, *out.proofLoadN, "N", true, kTensionRule);
      if (r.verdict == "fail")
        r.why = "the bolt is loaded past " + proofWord;
      rows.push_back(std::move(r));
    }
    const char* kSepRule =
        "F_i - F_m, the clamp the load took off the interface in the study, "
        "against the preload F_i: the joint opens at F_m = 0 (Shigley eq. "
        "8-29, (1 - C) P against F_i)";
    if (!sv.clampN)
      rows.push_back(Unchecked("separation", kSepRule, sv.clampWhy));
    else {
      BoltRow r = Judged("separation", sv.preloadN - *sv.clampN, sv.preloadN,
                         "N", true, kSepRule);
      if (r.verdict == "fail")
        r.why = "the joint opens: the study bonds the interface, which holds "
                "it shut where it has opened, so past this its bolt force is "
                "not the screw's";
      rows.push_back(std::move(r));
    }
  } else if (in.loaded) {
    const char* kTensionRule =
        "F_b = F_i + C P (Shigley eq. 8-24) against the proof load S_p A_t "
        "(ISO 898-1)";
    if (!haveClass)
      rows.push_back(Unchecked("tension", kTensionRule, noClass));
    else if (!out.preloadN)
      rows.push_back(Unchecked("tension", kTensionRule, out.preloadBasis));
    else if (needC && !out.jointConstant)
      rows.push_back(Unchecked("tension", kTensionRule,
                               "no joint stiffness: " + stiffWhy));
    else {
      boltForce = *out.preloadN + (needC ? *out.jointConstant * P : 0.0);
      BoltRow r = Judged("tension", *boltForce, *out.proofLoadN, "N", true,
                         kTensionRule);
      if (r.verdict == "fail")
        r.why = "the bolt is loaded past " + proofWord;
      rows.push_back(std::move(r));
    }
    if (P > 0.0) {
      const char* kSepRule =
          "(1 - C) P against the preload F_i, Shigley eq. 8-29";
      if (!out.preloadN)
        rows.push_back(Unchecked("separation", kSepRule, out.preloadBasis));
      else if (!out.jointConstant)
        rows.push_back(Unchecked("separation", kSepRule,
                                 "no joint stiffness: " + stiffWhy));
      else {
        BoltRow r = Judged("separation", (1.0 - *out.jointConstant) * P,
                           *out.preloadN, "N", true, kSepRule);
        if (r.verdict == "fail")
          r.why = "the joint opens: the load takes the whole clamp off the "
                  "members";
        rows.push_back(std::move(r));
      }
    }
  }

  // ---- shear planes
  std::vector<const BoltJointInput::Layer*> structural;
  for (const BoltJointInput::Layer& l : in.layers)
    if (!l.hardware)
      structural.push_back(&l);
  bool anyShear = false;
  for (double v : in.planeShearN)
    anyShear = anyShear || v > 0.0;
  if (in.loaded && anyShear) {
    for (size_t k = 0; k < in.planeShearN.size(); k++) {
      const double V = std::max(in.planeShearN[k], 0.0);
      const double station =
          k + 1 < structural.size() ? structural[k + 1]->enter : 0.0;
      const bool thread = station >= in.plainLength - 1e-9;
      const double area = thread ? at : std::numbers::pi / 4.0 * d * d;
      const std::string section = thread ? "thread" : "shank";
      const std::string between =
          k + 1 < structural.size()
              ? structural[k]->name + " / " + structural[k + 1]->name
              : std::string();
      const std::string shearRule =
          std::string("V / A on the ") + section +
          (thread ? " (A_t, the stress area)" : " (pi d^2 / 4)") +
          " against 0.577 S_p, the distortion-energy shear yield";
      BoltRow shear;
      if (!haveClass)
        shear = Unchecked("shear", shearRule, noClass);
      else
        shear = Judged("shear", V / area, kShearYieldRatio * in.cls->proofMPa,
                       "MPa", true, shearRule);
      shear.plane = static_cast<int>(k);
      shear.section = section;
      shear.layer = between;
      rows.push_back(shear);
      const char* kCombRule =
          "sqrt(sigma^2 + 3 tau^2), sigma = F_b / A_t, against S_p "
          "(distortion energy)";
      BoltRow comb;
      if (!boltForce)
        comb = Unchecked("combined", kCombRule,
                         haveClass ? "the tension is not known" : noClass);
      else {
        const double s = *boltForce / at, t = V / area;
        comb = Judged("combined", std::sqrt(s * s + 3.0 * t * t),
                      in.cls->proofMPa, "MPa", true, kCombRule);
      }
      comb.plane = static_cast<int>(k);
      comb.section = section;
      comb.layer = between;
      rows.push_back(comb);
      const char* kSlipRule =
          "V against mu F_m, F_m = F_i - (1 - C) P the clamp left "
          "(Shigley eq. 8-25), mu the stated interface friction";
      BoltRow slip;
      if (!in.slipFriction)
        slip = Unchecked("slip", kSlipRule,
                         "no interface friction is stated (`slip_friction`)");
      else if (in.solved && !solvedClamp)
        slip = Unchecked("slip", kSlipRule, in.solved->clampWhy);
      else if (in.solved)
        slip = Judged("slip", V, *in.slipFriction * std::max(*solvedClamp, 0.0),
                      "N", true, kSlipRule);
      else if (!out.preloadN)
        slip = Unchecked("slip", kSlipRule, out.preloadBasis);
      else if (needC && !out.jointConstant)
        slip = Unchecked("slip", kSlipRule, "no joint stiffness: " + stiffWhy);
      else {
        const double clamp =
            *out.preloadN - (needC ? (1.0 - *out.jointConstant) * P : 0.0);
        slip = Judged("slip", V, *in.slipFriction * std::max(clamp, 0.0), "N",
                      true, kSlipRule);
        if (slip.verdict == "fail")
          slip.why = "the clamp does not hold the interface: it slips onto "
                     "the shank, and bearing and shear carry it";
      }
      slip.plane = static_cast<int>(k);
      slip.layer = between;
      rows.push_back(slip);
    }
  }

  // ---- layers: bearing, edge distance, stripping
  for (size_t i = 0; i < structural.size(); i++) {
    const BoltJointInput::Layer& l = *structural[i];
    const double F =
        i < in.layerForceN.size() ? std::max(in.layerForceN[i], 0.0) : 0.0;
    if (in.loaded && F > 0.0) {
      const double t =
          l.tapped ? std::min(l.engaged, l.thickness) : l.thickness;
      const char* kBearRule = "F / (d t) against the layer's yield (Shigley "
                              "section 8-12, bearing on the members)";
      BoltRow bear;
      if (l.yieldMPa <= 0.0)
        bear = Unchecked(
            "bearing", kBearRule,
            "'" + l.name + "' has no yield strength" +
                (l.materialWhy.empty() ? "" : " (" + l.materialWhy + ")"));
      else
        bear =
            Judged("bearing", F / (d * t), l.yieldMPa, "MPa", true, kBearRule);
      bear.layer = l.name;
      rows.push_back(bear);
      const char* kEdgeRule =
          "e / d0, the least distance from the hole's centre to the layer's "
          "edge over the hole, against 1.2 (EN 1993-1-8 Table 3.3)";
      const double d0 = l.bore.value_or(l.tapped ? d : 0.0);
      BoltRow edge;
      if (!l.edgeDistance || d0 <= 0.0)
        edge = Unchecked("edge_distance", kEdgeRule,
                         "the layer's edge round the hole was not found");
      else
        edge = Judged("edge_distance", *l.edgeDistance / d0,
                      kMinEdgeDistanceRatio, "", false, kEdgeRule);
      edge.layer = l.name;
      rows.push_back(edge);
    }
    if (l.tapped) {
      const char* kStripRule =
          "the internal thread's shear area A_n = pi d L_e (1/2 + 0.57735 "
          "(d - d2) / P) (FED-STD-H28/2, basic dimensions) times 0.577 of "
          "the layer's yield, against the screw's proof load: the screw "
          "yields before its thread strips";
      BoltRow strip;
      if (!haveClass)
        strip = Unchecked("stripping", kStripRule, noClass);
      else if (l.yieldMPa <= 0.0)
        strip = Unchecked("stripping", kStripRule,
                          "'" + l.name + "' has no yield strength");
      else {
        const double an = std::numbers::pi * d * l.engaged *
                          (0.5 + 0.57735 * (d - th.d2) / th.pitch);
        strip = Judged("stripping", kShearYieldRatio * l.yieldMPa * an,
                       *out.proofLoadN, "N", false, kStripRule);
        if (strip.verdict == "fail")
          strip.why = Num(l.engaged, 3) + " mm of thread in '" + l.name +
                      "' strips before the screw reaches " + proofWord;
      }
      strip.layer = l.name;
      rows.push_back(strip);
    }
  }
  return out;
}

} // namespace parts
