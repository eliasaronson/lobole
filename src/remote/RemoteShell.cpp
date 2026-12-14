// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteShell.h"

#include "core/Document.h"
#include "core/fem/FemShell.h"
#include "core/fem/FemShellStudy.h"

#include <algorithm>

namespace remote {

namespace {

std::string FaceName(const Document* part, int body, int face) {
  if (part == nullptr || body < 0 ||
      body >= static_cast<int>(part->GetBodies().size()))
    return {};
  const std::string* n = part->GetBodies()[body].elementMap.NameOf(face);
  return n ? *n : std::string{};
}

std::vector<SimShellLeftOut>
LeftOutRows(const std::vector<fem::StudyBodyResult::Shell::LeftOut>& l) {
  std::vector<SimShellLeftOut> out;
  for (const auto& lo : l) {
    SimShellLeftOut& r = out.emplace_back();
    r.face = lo.face;
    r.area_mm2 = lo.areaMm2;
    if (!lo.element.empty())
      r.element = lo.element;
    if (!lo.feature.empty())
      r.feature = lo.feature;
    r.continues = lo.continues;
  }
  return out;
}

std::string
LeftOutNote(const std::vector<fem::StudyBodyResult::Shell::LeftOut>& l,
            double modelled, double body, double filled = -1.0,
            double fill = 0.0) {
  char buf[600];
  const double share = body > 0 ? 100.0 * (modelled + fill) / body : 0.0;
  std::snprintf(buf, sizeof buf,
                "the shell models %.4g mm^3 of the body's %.4g mm^3 (%.0f %%)",
                modelled + fill, body, share);
  std::string s = buf;
  if (fill > 0.0) {
    std::snprintf(buf, sizeof buf,
                  ": its walls %.4g mm^3 and its fill, as tet10 tied to "
                  "them, %.4g",
                  modelled, fill);
    s += buf;
  }
  if (share < 95.0) {
    std::snprintf(buf, sizeof buf,
                  "; the other %.0f %% of its material is not in the model "
                  "and stiffens nothing, so its deflections are an upper "
                  "bound (where that material carries the load, a filled "
                  "root under a junction, many times the part's)",
                  100.0 - share);
    s += buf;
    if (filled > 0.01 * body && fill <= 0.0) {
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

SimShellPlan ShellPlanOf(const Document& part, const fem::ResolvedShell& r) {
  SimShellPlan out;
  out.body = part.GetBodies()[r.bodyIndex].name;
  for (size_t i = 0; i < r.plan.faces.size(); ++i) {
    SimShellPlanFace& f = out.faces.emplace_back();
    f.face = r.plan.faces[i];
    f.thickness_mm = r.plan.thickness[i];
    if (i < r.plan.overFill.size() && r.plan.overFill[i] > 0.0)
      f.over_fill = r.plan.overFill[i];
    const std::string n = FaceName(&part, r.bodyIndex, r.plan.faces[i]);
    if (!n.empty())
      f.element = n;
  }
  out.modelled_volume_mm3 = r.plan.modelledVolumeMm3;
  out.body_volume_mm3 = r.plan.bodyVolumeMm3;
  out.filled_volume_mm3 = r.plan.filledVolumeMm3;
  if (r.plan.fill)
    out.fill_volume_mm3 = r.plan.fillVolumeMm3;
  out.left_out = LeftOutRows(r.plan.leftOut);
  out.note = LeftOutNote(r.plan.leftOut, r.plan.modelledVolumeMm3,
                         r.plan.bodyVolumeMm3, r.plan.filledVolumeMm3,
                         r.plan.fill ? r.plan.fillVolumeMm3 : 0.0);
  return out;
}

SimShellBodyResult ShellBodyOf(const Document* part,
                               const fem::StudyBodyResult& b, int k) {
  const fem::StudyBodyResult::Shell& s = b.shell;
  SimShellBodyResult out{};
  out.elements = s.elements;
  out.nodes = s.nodes;
  for (const auto& [face, t] : s.faceThickness) {
    SimShellBodyFace& f = out.faces.emplace_back();
    f.face = face;
    f.thickness_mm = t;
    if (const std::string n = FaceName(part, b.bodyIndex, face); !n.empty())
      f.element = n;
  }
  out.modelled_volume_mm3 = s.modelledVolumeMm3;
  out.body_volume_mm3 = s.bodyVolumeMm3;
  out.left_out = LeftOutRows(s.leftOut);
  out.note = LeftOutNote(s.leftOut, s.modelledVolumeMm3, s.bodyVolumeMm3, -1.0,
                         s.fillTets > 0 ? s.fillVolumeMm3 : 0.0);
  // Each surface's peak: the top is the side the faces were picked on.
  const fem::FemResults& r = b.Case(k);
  if (!r.stressTop.empty() && r.stressTop.size() == b.mesh.nodes.size()) {
    const auto surfacePeak = [&](const std::string& w) {
      double peak = -1.0;
      size_t at = 0;
      for (size_t i = 0; i < r.stressTop.size(); ++i) {
        fem::Stress st = r.stressTop[i];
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
      return SimShellSurfacePeak{std::max(0.0, peak), Xyz(b.mesh.nodes[at])};
    };
    out.surfaces = SimShellSurfaces{surfacePeak("top"), surfacePeak("mid"),
                                    surfacePeak("bottom")};
  }
  if (s.junctionNodes > 0)
    out.junction_nodes = s.junctionNodes;
  if (s.footNodes > 0)
    out.foot_nodes = s.footNodes;
  if (s.fillTets > 0)
    out.fill = SimShellFill{s.fillVolumeMm3, s.fillTets, s.fillTiedNodes};
  // Each laminate's plies (docs/simulation/README.md#laminates): what it
  // is, and each ply's peaks in its own axes for case `k`.
  if (!s.laminates.empty()) {
    std::vector<SimShellLaminateResult> lams;
    const size_t kc = k < 0 ? 0 : static_cast<size_t>(k);
    for (const auto& l : s.laminates) {
      SimShellLaminateResult lj{};
      const std::vector<fem::PlyPeak>* peaks =
          kc < l.peaks.size() ? &l.peaks[kc]
          : l.peaks.empty()   ? nullptr
                              : &l.peaks.front();
      double thickness = 0.0;
      for (size_t i = 0; i < l.plies.size(); ++i) {
        const auto& p = l.plies[i];
        thickness += p.thicknessMm;
        SimShellPlyResult pj{};
        pj.ply = i + 1;
        pj.material = p.material;
        pj.thickness_mm = p.thicknessMm;
        pj.angle_deg = p.angleDeg;
        if (peaks && i < peaks->size()) {
          const fem::PlyPeak& q = (*peaks)[i];
          pj.sigma1_mpa = SimShellStressRange{q.sigma1Max, q.sigma1Min};
          pj.sigma2_mpa = SimShellStressRange{q.sigma2Max, q.sigma2Min};
          pj.tau12_max_mpa = q.tau12Max;
          if (p.strengths) {
            pj.failure =
                SimShellPlyFailure{q.maxStress, q.mode, Xyz(q.maxStressAt),
                                   q.tsaiWu, Xyz(q.tsaiWuAt)};
          } else {
            pj.failure.emplace();
          }
        }
        lj.plies.push_back(std::move(pj));
      }
      lj.faces = l.faces;
      lj.reference_direction = l.reference;
      lj.thickness_mm = thickness;
      lj.mass_per_area_kg_m2 = l.massPerAreaKgM2;
      // A sandwich: its core's shear and its faces' wrinkling
      // (docs/simulation/README.md#a-cores-strength), each null with the
      // reason when the core does not state what it needs.
      const fem::SandwichPeak* sw = l.sandwich.empty() ? nullptr
                                    : kc < l.sandwich.size()
                                        ? &l.sandwich[kc]
                                        : &l.sandwich.front();
      if (sw != nullptr) {
        SimShellCoreResult cj{};
        cj.ply = sw->corePly + 1;
        cj.lever_mm = sw->leverMm;
        cj.tau_l_max_mpa = sw->tauLMax;
        cj.tau_w_max_mpa = sw->tauWMax;
        if (sw->shearRead) {
          cj.shear_index = sw->shearIndex;
          cj.shear_index_at_mm = Xyz(sw->shearAt);
        } else {
          cj.shear_index.reset();
          cj.shear_note = "the core states no shear strength (tau_l_mpa "
                          "and tau_w_mpa, or tau_mpa), so its shear "
                          "index is not read";
        }
        if (sw->wrinklingRead && sw->wrinklingElement >= 0) {
          SimShellWrinkling wr{};
          wr.index = sw->wrinkling;
          wr.ply = sw->wrinklingPly + 1;
          wr.at_mm = Xyz(sw->wrinklingAt);
          cj.wrinkling = std::move(wr);
        } else if (sw->wrinklingRead) {
          SimShellWrinkling wr{};
          wr.index = 0.0;
          wr.note = "no face is in compression";
          cj.wrinkling = std::move(wr);
        } else {
          cj.wrinkling.reset();
          cj.wrinkling_note = "the core states no flatwise modulus "
                              "(e3_gpa), so face wrinkling is not read";
        }
        lj.core = std::move(cj);
      }
      // What fails first: a ply on either index, the core in shear, or a
      // face wrinkling; its factor of safety is 1 / the index.
      if (peaks) {
        double worst = -1.0;
        SimShellGoverning gov{};
        for (size_t i = 0; i < l.plies.size() && i < peaks->size(); ++i)
          if (l.plies[i].strengths) {
            const fem::PlyPeak& q = (*peaks)[i];
            const double fi = std::max(q.tsaiWu, q.maxStress);
            if (fi > worst) {
              worst = fi;
              // Which criterion reads the index, and where it peaks: a
              // peak on a support's edge is the support's, one mid-panel
              // the panel's.
              const bool tw = q.tsaiWu >= q.maxStress;
              const glm::dvec3& at = tw ? q.tsaiWuAt : q.maxStressAt;
              gov.kind = "ply";
              gov.ply = i + 1;
              gov.tsai_wu = q.tsaiWu;
              gov.max_stress = q.maxStress;
              gov.mode = q.mode;
              gov.criterion = tw ? "tsai_wu" : "max_stress";
              gov.at_mm = Xyz(at);
            }
          }
        if (sw != nullptr && sw->shearRead && sw->shearIndex > worst) {
          worst = sw->shearIndex;
          gov = SimShellGoverning{};
          gov.kind = "core_shear";
          gov.ply = static_cast<size_t>(sw->corePly + 1);
          gov.criterion = "core_shear";
          gov.at_mm = Xyz(sw->shearAt);
        }
        if (sw != nullptr && sw->wrinklingRead && sw->wrinklingElement >= 0 &&
            sw->wrinkling > worst) {
          worst = sw->wrinkling;
          gov = SimShellGoverning{};
          gov.kind = "face_wrinkling";
          gov.ply = static_cast<size_t>(sw->wrinklingPly + 1);
          gov.criterion = "face_wrinkling";
          gov.at_mm = Xyz(sw->wrinklingAt);
        }
        if (worst >= 0.0) {
          gov.index = worst;
          if (worst > 0.0)
            gov.factor_of_safety = 1.0 / worst;
          lj.governing = std::move(gov);
        } else {
          lj.governing.emplace();
          lj.note = "no ply states its strengths (xt_mpa, xc_mpa, yt_mpa, "
                    "yc_mpa, s12_mpa), and no core its shear strength, so "
                    "no failure index is read";
        }
      }
      lams.push_back(std::move(lj));
    }
    out.laminates = std::move(lams);
  }
  return out;
}

} // namespace remote
