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
  return k == SpringKind::Damper ? "damper" : "spring";
}

std::optional<SpringKind> KindFromName(const std::string& name) {
  if (name == "spring")
    return SpringKind::Spring;
  if (name == "damper")
    return SpringKind::Damper;
  return std::nullopt;
}

namespace {

bool Positive(double v) { return std::isfinite(v) && v > 0.0; }

std::string Mm(double v) { return std::format("{:.6g} mm", v); }

} // namespace

std::string Refusal(const Spring& s) {
  const auto need = [](double v, const char* key) -> std::string {
    if (!Positive(v))
      return std::string(key) + " must be a positive number";
    return {};
  };
  std::string why;
  if (s.kind == SpringKind::Spring) {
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
  if (s.maxLengthMm) {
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
  }
  return "ok";
}

State StateAt(const Spring& s, double lengthMm) {
  if (lengthMm <= SolidLengthMm(s))
    return State::Solid;
  if (const auto mx = MaxLengthMm(s); mx && lengthMm > *mx)
    return State::OverMax;
  return State::Ok;
}

std::string StateWhy(const Spring& s, double lengthMm) {
  switch (StateAt(s, lengthMm)) {
  case State::Ok:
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

std::optional<double> ForceN(const Spring& s, double lengthMm,
                             std::string* why) {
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
  std::vector<double> len(n, 0.0);
  for (size_t i = 0; i < n; i++) {
    const motion::Sample& smp = run.samples[i];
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
    if (row.state != State::Ok && out.refused.empty())
      out.refused =
          "at sample " + std::to_string(i) + " " + StateWhy(s, row.lengthMm);
    if (s.kind == SpringKind::Damper) {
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
