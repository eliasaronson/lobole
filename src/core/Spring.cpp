// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Spring.h"

#include "cad/CADMaterials.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

namespace spring {

const char* KindName(SpringKind k) {
  switch (k) {
  case SpringKind::Damper:
    return "damper";
  case SpringKind::Torsion:
    return "torsion";
  case SpringKind::Spring:
    break;
  }
  return "spring";
}

std::optional<SpringKind> KindFromName(const std::string& name) {
  if (name == "spring")
    return SpringKind::Spring;
  if (name == "damper")
    return SpringKind::Damper;
  if (name == "torsion")
    return SpringKind::Torsion;
  return std::nullopt;
}

const char* KindList() { return "spring, damper, torsion"; }

namespace {

bool Positive(double v) { return std::isfinite(v) && v > 0.0; }

std::string Mm(double v) { return std::format("{:.6g} mm", v); }
std::string Deg(double v) { return std::format("{:.6g} deg", v); }

constexpr double kDegPerRad = 180.0 / std::numbers::pi;

const char* MateTypeWord(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "?";
}

// The coil every kind but a damper states: wire, mean coil diameter, coils.
std::string CoilRefusal(const Spring& s) {
  for (const auto& [v, key] :
       {std::pair{s.wireDMm, "wire_d_mm"}, std::pair{s.coilDMm, "coil_d_mm"},
        std::pair{s.coils, "coils"}})
    if (!Positive(v))
      return std::string(key) + " must be a positive number";
  if (s.coilDMm <= s.wireDMm)
    return "coil_d_mm (the mean coil diameter, " + Mm(s.coilDMm) +
           ") must be larger than wire_d_mm (" + Mm(s.wireDMm) + ")";
  return {};
}

bool TorsionStated(const Spring& s) {
  return s.mateId != 0 || s.rateNmmPerRad || s.freeAngleDeg != 0.0 ||
         s.preloadNmm != 0.0 || s.minAngleDeg || s.maxAngleDeg;
}

std::string TorsionRefusal(const Spring& s) {
  if (s.a.at.occurrenceId != 0 || s.b.at.occurrenceId != 0)
    return "a torsion spring acts at its mate (`mate`), not between ends a "
           "and b: leave them out";
  if (s.mateId == 0)
    return "a torsion spring states `mate`: the revolute or cylindrical mate "
           "whose axis it turns about";
  if (s.freeLengthMm != 0.0 || s.rateNPerMm || !s.table.empty() ||
      s.preloadN != 0.0 || s.maxLengthMm || s.dampingNsPerMm != 0.0 ||
      s.bodyDMm != 0.0 || s.bodyLengthMm != 0.0 || s.rodDMm != 0.0)
    return "a torsion spring states no free_length_mm, rate_n_per_mm, table, "
           "preload_n, max_length_mm, damping_n_s_per_mm, body_d_mm, "
           "body_length_mm or rod_d_mm: those are a spring's or a damper's "
           "(kind 'spring', 'damper'). Its own are rate_n_mm_per_rad, "
           "free_angle_deg, preload_n_mm, min_angle_deg and max_angle_deg";
  if (!s.rateNmmPerRad)
    return "a torsion spring states rate_n_mm_per_rad (N*mm per radian)";
  if (!(std::isfinite(*s.rateNmmPerRad) && *s.rateNmmPerRad >= 0.0))
    return "rate_n_mm_per_rad must be a number, zero or more";
  if (!std::isfinite(s.freeAngleDeg))
    return "free_angle_deg must be a number";
  if (!std::isfinite(s.preloadNmm))
    return "preload_n_mm must be a number";
  for (const auto& [v, key] : {std::pair{s.minAngleDeg, "min_angle_deg"},
                               std::pair{s.maxAngleDeg, "max_angle_deg"}})
    if (v && !std::isfinite(*v))
      return std::string(key) + " must be a number";
  if (s.minAngleDeg && s.maxAngleDeg && *s.minAngleDeg >= *s.maxAngleDeg)
    return "min_angle_deg (" + Deg(*s.minAngleDeg) +
           ") must be below max_angle_deg (" + Deg(*s.maxAngleDeg) + ")";
  return CoilRefusal(s);
}

} // namespace

std::string Refusal(const Spring& s) {
  const auto need = [](double v, const char* key) -> std::string {
    if (!Positive(v))
      return std::string(key) + " must be a positive number";
    return {};
  };
  std::string why;
  if (s.kind != SpringKind::Torsion && TorsionStated(s))
    return "mate, rate_n_mm_per_rad, free_angle_deg, preload_n_mm, "
           "min_angle_deg and max_angle_deg are a torsion spring's (kind "
           "'torsion')";
  if (s.kind == SpringKind::Torsion) {
    if (!(why = TorsionRefusal(s)).empty())
      return why;
  } else if (s.kind == SpringKind::Spring) {
    if (s.dampingNsPerMm != 0.0 || s.bodyDMm != 0.0 || s.bodyLengthMm != 0.0 ||
        s.rodDMm != 0.0)
      return "a spring states no damping_n_s_per_mm, body_d_mm, "
             "body_length_mm or rod_d_mm: those are a damper's (kind "
             "'damper')";
    for (const auto& [v, key] :
         {std::pair{s.freeLengthMm, "free_length_mm"},
          std::pair{s.wireDMm, "wire_d_mm"}, std::pair{s.coilDMm, "coil_d_mm"},
          std::pair{s.coils, "coils"}})
      if (!(why = need(v, key)).empty())
        return why;
    if (s.coilDMm <= s.wireDMm)
      return "coil_d_mm (the mean coil diameter, " + Mm(s.coilDMm) +
             ") must be larger than wire_d_mm (" + Mm(s.wireDMm) + ")";
    if (s.rateNPerMm.has_value() == !s.table.empty())
      return "a spring states rate_n_per_mm or a force table "
             "([{length_mm, force_n}]), one of the two";
    if (s.rateNPerMm && !(std::isfinite(*s.rateNPerMm) && *s.rateNPerMm >= 0))
      return "rate_n_per_mm must be a number, zero or more";
    if (!s.table.empty()) {
      if (s.preloadN != 0.0)
        return "preload_n goes with rate_n_per_mm: a table states its force "
               "at every length";
      if (s.table.size() < 2)
        return "a force table has at least two rows";
      for (size_t i = 0; i < s.table.size(); i++) {
        if (!std::isfinite(s.table[i].lengthMm) ||
            !std::isfinite(s.table[i].forceN))
          return "force table row " + std::to_string(i) + " is not two numbers";
        if (i > 0 && s.table[i].lengthMm <= s.table[i - 1].lengthMm)
          return "the force table's lengths must increase (row " +
                 std::to_string(i) + ")";
      }
    }
    if (!std::isfinite(s.preloadN))
      return "preload_n must be a number";
    if (s.freeLengthMm <= SolidLengthMm(s))
      return "its free length (" + Mm(s.freeLengthMm) +
             ") is no longer than its solid length (coils x wire, " +
             Mm(SolidLengthMm(s)) + ")";
  } else {
    if (s.freeLengthMm != 0.0 || s.rateNPerMm || !s.table.empty() ||
        s.preloadN != 0.0 || s.wireDMm != 0.0 || s.coilDMm != 0.0 ||
        s.coils != 0.0)
      return "a damper states no free_length_mm, rate_n_per_mm, table, "
             "preload_n, wire_d_mm, coil_d_mm or coils: those are a "
             "spring's (kind 'spring')";
    for (const auto& [v, key] :
         {std::pair{s.dampingNsPerMm, "damping_n_s_per_mm"},
          std::pair{s.bodyDMm, "body_d_mm"},
          std::pair{s.bodyLengthMm, "body_length_mm"},
          std::pair{s.rodDMm, "rod_d_mm"}})
      if (!(why = need(v, key)).empty())
        return why;
    if (s.rodDMm >= s.bodyDMm)
      return "rod_d_mm (" + Mm(s.rodDMm) +
             ") must be smaller than body_d_mm (" + Mm(s.bodyDMm) +
             "): the rod runs inside the body";
  }
  if (!s.material.empty()) {
    CADMaterials::MaterialType unused;
    if (!CADMaterials::MaterialLibrary::TryMaterialTypeFromString(s.material,
                                                                  unused))
      return "unknown material '" + s.material +
             "' (known: " + CADMaterials::MaterialLibrary::SlugList() + ")";
  }
  if (s.maxLengthMm && s.kind != SpringKind::Torsion) {
    if (!Positive(*s.maxLengthMm))
      return "max_length_mm must be a positive number";
    if (*s.maxLengthMm <= SolidLengthMm(s))
      return "max_length_mm (" + Mm(*s.maxLengthMm) +
             ") must be longer than its " +
             (s.kind == SpringKind::Damper ? "body (" : "solid length (") +
             Mm(SolidLengthMm(s)) + ")";
    if (s.kind == SpringKind::Damper && *s.maxLengthMm > 2.0 * s.bodyLengthMm)
      return "max_length_mm (" + Mm(*s.maxLengthMm) +
             ") is past where the rod leaves the body (twice body_length_mm, " +
             Mm(2.0 * s.bodyLengthMm) + ")";
  }
  return {};
}

double SolidLengthMm(const Spring& s) {
  return s.kind == SpringKind::Damper ? s.bodyLengthMm : s.coils * s.wireDMm;
}

std::optional<double> MaxLengthMm(const Spring& s) {
  if (s.kind == SpringKind::Torsion)
    return std::nullopt;
  if (s.kind == SpringKind::Damper)
    return s.maxLengthMm ? std::min(*s.maxLengthMm, 2.0 * s.bodyLengthMm)
                         : 2.0 * s.bodyLengthMm;
  return s.maxLengthMm;
}

const char* StateName(State st) {
  switch (st) {
  case State::Ok:
    return "ok";
  case State::Solid:
    return "solid";
  case State::OverMax:
    return "over_max";
  case State::UnderMin:
    return "under_min";
  }
  return "ok";
}

namespace {
// An angle AT its limit is inside: degrees to radians and back agree to far
// better than this.
constexpr double kAngleSlack = 1e-9;
} // namespace

State StateAt(const Spring& s, double lengthMm) {
  if (s.kind == SpringKind::Torsion) {
    const double deg = lengthMm * kDegPerRad;
    if (s.minAngleDeg && deg < *s.minAngleDeg - kAngleSlack)
      return State::UnderMin;
    if (s.maxAngleDeg && deg > *s.maxAngleDeg + kAngleSlack)
      return State::OverMax;
    return State::Ok;
  }
  if (lengthMm <= SolidLengthMm(s))
    return State::Solid;
  if (const auto mx = MaxLengthMm(s); mx && lengthMm > *mx)
    return State::OverMax;
  return State::Ok;
}

std::string StateWhy(const Spring& s, double lengthMm) {
  if (s.kind == SpringKind::Torsion) {
    const double deg = lengthMm * kDegPerRad;
    switch (StateAt(s, lengthMm)) {
    case State::UnderMin:
      return "'" + s.name + "' is wound past its limit: its mate stands at " +
             Deg(deg) + ", its minimum is " + Deg(*s.minAngleDeg);
    case State::OverMax:
      return "'" + s.name + "' is wound past its limit: its mate stands at " +
             Deg(deg) + ", its maximum is " + Deg(*s.maxAngleDeg);
    default:
      return {};
    }
  }
  switch (StateAt(s, lengthMm)) {
  case State::Ok:
  case State::UnderMin:
    return {};
  case State::Solid:
    return s.kind == SpringKind::Damper
               ? "'" + s.name + "' is bottomed out: " + Mm(lengthMm) +
                     " between its ends, its body is " + Mm(SolidLengthMm(s))
               : "'" + s.name + "' is compressed to solid: " + Mm(lengthMm) +
                     " between its ends, its solid length (coils x wire) " +
                     Mm(SolidLengthMm(s));
  case State::OverMax:
    return "'" + s.name + "' is stretched past its maximum: " + Mm(lengthMm) +
           " between its ends, at most " + Mm(*MaxLengthMm(s));
  }
  return {};
}

double MomentNmm(const Spring& s, double angleRad) {
  return s.preloadNmm + s.rateNmmPerRad.value_or(0.0) *
                            (s.freeAngleDeg / kDegPerRad - angleRad);
}

bool TurnsAboutAxis(MateType type) {
  return type == MateType::Revolute || type == MateType::Cylindrical;
}

std::string TorsionMateRefusal(const Mate& m) {
  if (TurnsAboutAxis(m.type))
    return {};
  const std::string named =
      m.name.empty() ? "mate " + std::to_string(m.id) : "mate '" + m.name + "'";
  return named + " is a " + MateTypeWord(m.type) +
         " mate: a torsion spring turns about a revolute or a cylindrical "
         "mate's axis";
}

std::optional<double> ForceN(const Spring& s, double lengthMm,
                             std::string* why) {
  if (s.kind == SpringKind::Torsion) {
    if (why)
      *why = "a torsion spring has a moment, not a force (moment_n_mm)";
    return std::nullopt;
  }
  if (s.kind == SpringKind::Damper) {
    if (why)
      *why = "a damper's force is its damping times the stroke speed: give "
             "a driver speed";
    return std::nullopt;
  }
  if (s.rateNPerMm)
    return s.preloadN + *s.rateNPerMm * (s.freeLengthMm - lengthMm);
  const auto& t = s.table;
  if (t.empty() || lengthMm < t.front().lengthMm - 1e-9 ||
      lengthMm > t.back().lengthMm + 1e-9) {
    if (why)
      *why = "'" + s.name + "' is " + Mm(lengthMm) +
             " long, outside its force table (" +
             Mm(t.empty() ? 0.0 : t.front().lengthMm) + " to " +
             Mm(t.empty() ? 0.0 : t.back().lengthMm) + ")";
    return std::nullopt;
  }
  for (size_t i = 1; i < t.size(); i++)
    if (lengthMm <= t[i].lengthMm || i + 1 == t.size()) {
      const double f = std::clamp((lengthMm - t[i - 1].lengthMm) /
                                      (t[i].lengthMm - t[i - 1].lengthMm),
                                  0.0, 1.0);
      return t[i - 1].forceN + f * (t[i].forceN - t[i - 1].forceN);
    }
  return t.back().forceN;
}

double DamperForceN(const Spring& s, double strokeMmPerS) {
  return -s.dampingNsPerMm * strokeMmPerS;
}

double CoilRateNPerMm(double wireDMm, double coilDMm, double coils) {
  constexpr double kShearModulusMPa = 79300.0; // spring steel, N/mm^2
  return kShearModulusMPa * std::pow(wireDMm, 4) /
         (8.0 * std::pow(coilDMm, 3) * coils);
}

double TorsionRateNmmPerRad(double wireDMm, double coilDMm, double coils) {
  constexpr double kYoungsModulusMPa = 207000.0; // spring steel, N/mm^2
  return kYoungsModulusMPa * std::pow(wireDMm, 4) / (64.0 * coilDMm * coils);
}

std::optional<Ends> ResolveEnds(const AssemblyDocument& asmDoc, const Spring& s,
                                const assembly::PartResolver& parts,
                                const assembly::AssemblyResolver& asms,
                                std::string* why) {
  const auto fail = [&](std::string w) -> std::optional<Ends> {
    if (why)
      *why = std::move(w);
    return std::nullopt;
  };
  Ends out;
  if (s.kind == SpringKind::Torsion) {
    const Mate* m = asmDoc.FindMateById(s.mateId);
    if (m == nullptr)
      return fail("its mate " + std::to_string(s.mateId) + " is gone");
    if (asmDoc.MateSuppressed(m->id))
      return fail("its mate '" + m->name +
                  "' is suppressed in the active configuration");
    if (std::string w = TorsionMateRefusal(*m); !w.empty())
      return fail(std::move(w));
    for (int side = 0; side < 2; side++) {
      const Connector& c = side == 0 ? m->a : m->b;
      const Occurrence* occ = asmDoc.FindById(c.occurrenceId);
      if (occ == nullptr)
        return fail("its mate '" + m->name + "' joins occurrence " +
                    std::to_string(c.occurrenceId) + ", which is gone");
      if (asmDoc.OccurrenceSuppressed(occ->id) || !occ->visible)
        return fail("its mate '" + m->name + "' is on '" + occ->name +
                    "', which the active configuration suppresses or which "
                    "is hidden");
      if (occ->flexible && !c.innerPath.empty())
        return fail("its mate '" + m->name + "' is inside '" + occ->name +
                    "', a flexible placement: a run does not pose its parts "
                    "per sample for a spring");
      std::string w;
      const auto frame =
          assembly::MateConnectorFrame(*m, side == 1, asmDoc, parts, &w, asms);
      if (!frame)
        return fail("its mate '" + m->name +
                    "': a connector does not "
                    "resolve" +
                    (w.empty() ? "" : ": " + w));
      (side == 0 ? out.occA : out.occB) = occ->id;
      (side == 0 ? out.frameA : out.frameB) = *frame;
      (side == 0 ? out.localA : out.localB) = glm::dvec3((*frame)[3]);
    }
    if (out.occA == out.occB)
      return fail("its mate '" + m->name +
                  "' joins one placement to itself, which never turns");
    return out;
  }
  for (int side = 0; side < 2; side++) {
    const SpringEnd& e = side == 0 ? s.a : s.b;
    const std::string label = side == 0 ? "end a" : "end b";
    const Occurrence* occ = asmDoc.FindById(e.at.occurrenceId);
    if (occ == nullptr)
      return fail(label + ": occurrence " + std::to_string(e.at.occurrenceId) +
                  " is gone");
    if (asmDoc.OccurrenceSuppressed(occ->id) || !occ->visible)
      return fail(label + " is on '" + occ->name +
                  "', which the active configuration suppresses or which is "
                  "hidden");
    if (occ->flexible && !e.at.innerPath.empty())
      return fail(label + " is inside '" + occ->name +
                  "', a flexible placement: a run does not pose its parts "
                  "per sample for a spring, so put the end on a part of this "
                  "assembly or on the placement made rigid");
    glm::dvec3 local{0.0};
    if (!e.pointMm) {
      std::string w;
      const auto frame =
          assembly::ConnectorLocalFrame(e.at, asmDoc, parts, &w, asms);
      if (!frame)
        return fail(label + " on '" + occ->name + "' does not resolve" +
                    (w.empty() ? "" : ": " + w));
      local = glm::dvec3((*frame)[3]);
    } else {
      std::string path = std::to_string(occ->id);
      for (const uint64_t id : e.at.innerPath)
        path += "/" + std::to_string(id);
      const auto hit = assembly::ResolvePath(asmDoc, path, parts, asms);
      if (!hit)
        return fail(label + " does not resolve: " + hit.error());
      glm::dvec3 p = *e.pointMm;
      if (hit->mirrored)
        p.y = -p.y; // the part as modelled, reflected about its XZ plane
      const glm::dvec3 world = glm::dvec3(hit->world * glm::dvec4(p, 1.0));
      local = glm::dvec3(glm::inverse(occ->Rigid()) * glm::dvec4(world, 1.0));
    }
    (side == 0 ? out.occA : out.occB) = occ->id;
    (side == 0 ? out.localA : out.localB) = local;
  }
  return out;
}

glm::dmat4 Placement(const glm::dvec3& a, const glm::dvec3& b) {
  const glm::dvec3 d = b - a;
  const double len = glm::length(d);
  glm::dvec3 z = len > 1e-12 ? d / len : glm::dvec3(0.0, 0.0, 1.0);
  // The world X turned the least way: made square to Z (Gram-Schmidt), or
  // the world Y when Z is along X.
  glm::dvec3 x = glm::dvec3(1.0, 0.0, 0.0) - z * z.x;
  if (glm::length(x) < 1e-6)
    x = glm::dvec3(0.0, 1.0, 0.0) - z * z.y;
  x = glm::normalize(x);
  const glm::dvec3 y = glm::cross(z, x);
  glm::dmat4 m(1.0);
  m[0] = glm::dvec4(x, 0.0);
  m[1] = glm::dvec4(y, 0.0);
  m[2] = glm::dvec4(z, 0.0);
  m[3] = glm::dvec4(a, 1.0);
  return m;
}

double AngleAt(const Ends& ends, const glm::dmat4& worldA,
               const glm::dmat4& worldB, double nearRad) {
  // The mate's adjust is T Rz(rotation) Flip, and the flip about X leaves
  // X: the rotation is b's X read in a's frame (DeriveMateDofs).
  const glm::dmat4 rel =
      glm::inverse(worldA * ends.frameA) * (worldB * ends.frameB);
  const double turn = std::atan2(rel[0][1], rel[0][0]);
  const double twoPi = 2.0 * std::numbers::pi;
  return turn + twoPi * std::round((nearRad - turn) / twoPi);
}

double TorsionPitchMm(const Spring& s) { return 1.1 * s.wireDMm; }

double TorsionCoilLengthMm(const Spring& s) {
  return s.coils * TorsionPitchMm(s);
}

glm::dmat4 TorsionPlacement(const Spring& s, const glm::dmat4& frameAWorld) {
  glm::dmat4 m = frameAWorld;
  // Square, unscaled axes: a connector frame is one already.
  m[3] = frameAWorld[3] - frameAWorld[2] * (0.5 * TorsionCoilLengthMm(s));
  return m;
}

glm::dmat4 WorldAt(const motion::Sample& smp, const AssemblyDocument& asmDoc,
                   uint64_t occ) {
  for (const auto& [id, w] : smp.worlds)
    if (id == occ)
      return w;
  const Occurrence* o = asmDoc.FindById(occ);
  return o ? o->Rigid() : glm::dmat4(1.0);
}

OverRun Over(const Spring& s, const Ends& ends, const AssemblyDocument& asmDoc,
             const motion::Result& run, std::optional<double> driverSpeed) {
  OverRun out;
  const size_t n = run.samples.size();
  // A torsion spring's "length" is its angle: the mate's rotation as the
  // run stored it, else read off the poses on the turn nearest the last.
  const bool torsion = s.kind == SpringKind::Torsion;
  double nearRad = 0.0;
  if (torsion)
    if (const Mate* m = asmDoc.FindMateById(s.mateId))
      nearRad = m->rotation;
  std::vector<double> len(n, 0.0);
  for (size_t i = 0; i < n; i++) {
    const motion::Sample& smp = run.samples[i];
    if (torsion) {
      const auto stored =
          std::find_if(smp.mates.begin(), smp.mates.end(), [&](const auto& v) {
            return v.mate == s.mateId && v.path.empty();
          });
      len[i] = stored != smp.mates.end()
                   ? stored->rotation
                   : AngleAt(ends, WorldAt(smp, asmDoc, ends.occA),
                             WorldAt(smp, asmDoc, ends.occB), nearRad);
      nearRad = len[i];
      continue;
    }
    const glm::dvec3 a = glm::dvec3(WorldAt(smp, asmDoc, ends.occA) *
                                    glm::dvec4(ends.localA, 1.0));
    const glm::dvec3 b = glm::dvec3(WorldAt(smp, asmDoc, ends.occB) *
                                    glm::dvec4(ends.localB, 1.0));
    len[i] = glm::length(b - a);
  }
  bool first = true;
  for (size_t i = 0; i < n; i++) {
    const motion::Sample& smp = run.samples[i];
    SampleRow row;
    row.sample = i;
    row.driver = smp.value;
    row.solved = smp.solved;
    row.lengthMm = len[i];
    // Central differences over the solved neighbours: the length's rate per
    // driver unit.
    const size_t lo = i > 0 && run.samples[i - 1].solved ? i - 1 : i;
    const size_t hi = i + 1 < n && run.samples[i + 1].solved ? i + 1 : i;
    const double dv = run.samples[hi].value - run.samples[lo].value;
    row.lengthPerDriver = hi != lo && dv != 0.0 ? (len[hi] - len[lo]) / dv : 0;
    if (!smp.solved) {
      row.forceWhy = "the sample did not solve";
      out.rows.push_back(std::move(row));
      continue;
    }
    row.state = StateAt(s, row.lengthMm);
    if (row.state == State::Solid)
      out.solidAt.push_back(i);
    else if (row.state == State::OverMax)
      out.overMaxAt.push_back(i);
    else if (row.state == State::UnderMin)
      out.underMinAt.push_back(i);
    if (row.state != State::Ok && out.refused.empty())
      out.refused =
          "at sample " + std::to_string(i) + " " + StateWhy(s, row.lengthMm);
    if (torsion) {
      row.forceN = MomentNmm(s, row.lengthMm);
    } else if (s.kind == SpringKind::Damper) {
      if (driverSpeed)
        row.forceN = DamperForceN(s, row.lengthPerDriver * *driverSpeed);
      else
        row.forceWhy = "a damper's force needs a driver speed (driver_speed)";
    } else {
      row.forceN = ForceN(s, row.lengthMm, &row.forceWhy);
    }
    if (first) {
      out.minLengthMm = out.maxLengthMm = row.lengthMm;
      first = false;
    }
    out.minLengthMm = std::min(out.minLengthMm, row.lengthMm);
    out.maxLengthMm = std::max(out.maxLengthMm, row.lengthMm);
    if (row.forceN) {
      out.minForceN =
          std::min(out.minForceN.value_or(*row.forceN), *row.forceN);
      out.maxForceN =
          std::max(out.maxForceN.value_or(*row.forceN), *row.forceN);
    }
    out.rows.push_back(std::move(row));
  }
  return out;
}

} // namespace spring
