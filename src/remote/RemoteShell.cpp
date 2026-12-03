// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteShell.h"

#include "core/Document.h"
#include "core/fem/FemShell.h"
#include "core/fem/FemShellStudy.h"

#include <algorithm>

using nlohmann::json;

namespace remote {

namespace {

std::string FaceName(const Document* part, int body, int face) {
  if (part == nullptr || body < 0 ||
      body >= static_cast<int>(part->GetBodies().size()))
    return {};
  const std::string* n = part->GetBodies()[body].elementMap.NameOf(face);
  return n ? *n : std::string{};
}

json LeftOutJson(const std::vector<fem::StudyBodyResult::Shell::LeftOut>& l,
                 double modelled, double body) {
  json out = json::array();
  double area = 0.0;
  for (const auto& lo : l) {
    json j = {{"face", lo.face}, {"area_mm2", lo.areaMm2}};
    if (!lo.element.empty())
      j["element"] = lo.element;
    if (!lo.feature.empty())
      j["feature"] = lo.feature;
    j["continues"] = lo.continues;
    out.push_back(std::move(j));
    area += lo.areaMm2;
  }
  (void)area;
  return out;
}

std::string
LeftOutNote(const std::vector<fem::StudyBodyResult::Shell::LeftOut>& l,
            double modelled, double body, double filled = -1.0) {
  char buf[600];
  const double share = body > 0 ? 100.0 * modelled / body : 0.0;
  std::snprintf(buf, sizeof buf,
                "the shell models %.4g mm^3 of the body's %.4g mm^3 (%.0f %%)",
                modelled, body, share);
  std::string s = buf;
  if (share < 95.0) {
    std::snprintf(buf, sizeof buf,
                  "; the other %.0f %% of its material is not in the model "
                  "and stiffens nothing, so its deflections are an upper "
                  "bound (where that material carries the load, a filled "
                  "root under a junction, many times the part's)",
                  100.0 - share);
    s += buf;
    if (filled > 0.01 * body) {
      std::snprintf(buf, sizeof buf,
                    "; %.4g mm^3 of it (%.0f %% of the body) is solid under "
                    "the picked faces thicker than their walls (over_fill "
                    "says which, and how much of each)",
                    filled, 100.0 * filled / body);
      s += buf;
    }
  }
  const size_t cont = std::count_if(l.begin(), l.end(),
                                    [](const auto& x) { return x.continues; });
  if (cont > 0)
    s += "; " + std::to_string(cont) +
         (cont == 1 ? " face joins" : " faces join") +
         " a picked face smoothly and is not picked (left_out, continues): "
         "the model's wall stops there. Where the solid fills the gap "
         "between two of its open edges (a skin's upper and lower side at "
         "a filled trailing edge) they are tied across it; anywhere else a "
         "section the part closes is open in it";
  if (l.size() > cont)
    s += "; " + std::to_string(l.size() - cont) +
         (l.size() - cont == 1 ? " face is" : " faces are") +
         " away from the wall, neither its other side nor its rim, and not "
         "modelled (a web, a rib: left_out)";
  if (!l.empty() && share >= 95.0)
    s += "; what the model leaves out it does not stiffen, so its "
         "stiffness is a lower bound";
  return s;
}

} // namespace

json ShellPlanJson(const Document& part, const fem::ResolvedShell& r) {
  json faces = json::array();
  for (size_t i = 0; i < r.plan.faces.size(); ++i) {
    json f = {{"face", r.plan.faces[i]}, {"thickness_mm", r.plan.thickness[i]}};
    if (i < r.plan.overFill.size() && r.plan.overFill[i] > 0.0)
      f["over_fill"] = r.plan.overFill[i];
    const std::string n = FaceName(&part, r.bodyIndex, r.plan.faces[i]);
    if (!n.empty())
      f["element"] = n;
    faces.push_back(std::move(f));
  }
  const std::string note =
      LeftOutNote(r.plan.leftOut, r.plan.modelledVolumeMm3,
                  r.plan.bodyVolumeMm3, r.plan.filledVolumeMm3);
  return {{"body", part.GetBodies()[r.bodyIndex].name},
          {"faces", std::move(faces)},
          {"modelled_volume_mm3", r.plan.modelledVolumeMm3},
          {"body_volume_mm3", r.plan.bodyVolumeMm3},
          {"filled_volume_mm3", r.plan.filledVolumeMm3},
          {"left_out", LeftOutJson(r.plan.leftOut, r.plan.modelledVolumeMm3,
                                   r.plan.bodyVolumeMm3)},
          {"note", note}};
}

json ShellBodyJson(const Document* part, const fem::StudyBodyResult& b, int k) {
  const fem::StudyBodyResult::Shell& s = b.shell;
  json faces = json::array();
  for (const auto& [face, t] : s.faceThickness) {
    json f = {{"face", face}, {"thickness_mm", t}};
    const std::string n = FaceName(part, b.bodyIndex, face);
    if (!n.empty())
      f["element"] = n;
    faces.push_back(std::move(f));
  }
  json out = {
      {"elements", s.elements},
      {"nodes", s.nodes},
      {"faces", std::move(faces)},
      {"modelled_volume_mm3", s.modelledVolumeMm3},
      {"body_volume_mm3", s.bodyVolumeMm3},
      {"left_out",
       LeftOutJson(s.leftOut, s.modelledVolumeMm3, s.bodyVolumeMm3)},
      {"note", LeftOutNote(s.leftOut, s.modelledVolumeMm3, s.bodyVolumeMm3)}};
  // Each surface's peak: the top is the side the faces were picked on.
  const fem::FemResults& r = b.Case(k);
  if (!r.stressTop.empty() && r.stressTop.size() == b.mesh.nodes.size()) {
    json surfaces = json::object();
    for (const char* which : {"top", "mid", "bottom"}) {
      double peak = -1.0;
      size_t at = 0;
      for (size_t i = 0; i < r.stressTop.size(); ++i) {
        fem::Stress st = r.stressTop[i];
        const std::string w = which;
        for (int q = 0; q < 6; ++q)
          st[q] = w == "top" ? r.stressTop[i][q]
                  : w == "bottom"
                      ? r.stressBottom[i][q]
                      : 0.5 * (r.stressTop[i][q] + r.stressBottom[i][q]);
        const double vm = fem::shell::VonMises(st);
        if (vm > peak) {
          peak = vm;
          at = i;
        }
      }
      const glm::dvec3 p = b.mesh.nodes[at];
      surfaces[which] = {{"max_von_mises_mpa", std::max(0.0, peak)},
                         {"at_mm", {p.x, p.y, p.z}}};
    }
    out["surfaces"] = std::move(surfaces);
  }
  if (s.junctionNodes > 0)
    out["junction_nodes"] = s.junctionNodes;
  // Each laminate's plies (docs/simulation/README.md#laminates): what it
  // is, and each ply's peaks in its own axes for case `k`.
  if (!s.laminates.empty()) {
    json lams = json::array();
    const size_t kc = k < 0 ? 0 : static_cast<size_t>(k);
    for (const auto& l : s.laminates) {
      json plies = json::array();
      const std::vector<fem::PlyPeak>* peaks =
          kc < l.peaks.size() ? &l.peaks[kc]
          : l.peaks.empty()   ? nullptr
                              : &l.peaks.front();
      double thickness = 0.0;
      for (size_t i = 0; i < l.plies.size(); ++i) {
        const auto& p = l.plies[i];
        thickness += p.thicknessMm;
        json pj = {{"ply", i + 1},
                   {"material", p.material},
                   {"thickness_mm", p.thicknessMm},
                   {"angle_deg", p.angleDeg}};
        if (peaks && i < peaks->size()) {
          const fem::PlyPeak& q = (*peaks)[i];
          pj["sigma1_mpa"] = {{"max", q.sigma1Max}, {"min", q.sigma1Min}};
          pj["sigma2_mpa"] = {{"max", q.sigma2Max}, {"min", q.sigma2Min}};
          pj["tau12_max_mpa"] = q.tau12Max;
          if (p.strengths)
            pj["failure"] = {
                {"max_stress", q.maxStress},
                {"mode", q.mode},
                {"max_stress_at_mm",
                 {q.maxStressAt.x, q.maxStressAt.y, q.maxStressAt.z}},
                {"tsai_wu", q.tsaiWu},
                {"tsai_wu_at_mm", {q.tsaiWuAt.x, q.tsaiWuAt.y, q.tsaiWuAt.z}}};
          else
            pj["failure"] = nullptr;
        }
        plies.push_back(std::move(pj));
      }
      json lj = {{"faces", l.faces},
                 {"reference_direction",
                  {l.reference[0], l.reference[1], l.reference[2]}},
                 {"thickness_mm", thickness},
                 {"mass_per_area_kg_m2", l.massPerAreaKgM2},
                 {"plies", std::move(plies)}};
      // The ply that fails first, on either index.
      if (peaks) {
        double worst = -1.0;
        json gov;
        for (size_t i = 0; i < l.plies.size() && i < peaks->size(); ++i)
          if (l.plies[i].strengths) {
            const fem::PlyPeak& q = (*peaks)[i];
            const double fi = std::max(q.tsaiWu, q.maxStress);
            if (fi > worst) {
              worst = fi;
              gov = {{"ply", i + 1},
                     {"tsai_wu", q.tsaiWu},
                     {"max_stress", q.maxStress},
                     {"mode", q.mode}};
            }
          }
        if (worst >= 0.0)
          lj["governing"] = std::move(gov);
        else
          lj["governing"] = nullptr;
        if (worst < 0.0)
          lj["note"] = "no ply states its strengths (xt_mpa, xc_mpa, yt_mpa, "
                       "yc_mpa, s12_mpa), so no failure index is read";
      }
      lams.push_back(std::move(lj));
    }
    out["laminates"] = std::move(lams);
  }
  return out;
}

} // namespace remote
