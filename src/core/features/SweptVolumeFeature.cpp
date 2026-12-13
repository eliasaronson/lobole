// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/SweptVolumeFeature.h"

#include "common/Logger.h"
#include "core/Document.h"
#include "core/HeavyBuild.h"
#include "core/InputHash.h"

#include <cmath>
#include <cstdio>

SweptVolumeFeature::SweptVolumeFeature(const std::string& name) {
  m_name = name;
}

std::string SweptVolumeFeature::WhyIncomplete() const {
  if (assembly == 0)
    return "name the assembly whose motion it sweeps";
  if (studies.empty())
    return "name the motion studies whose runs it sweeps";
  if (of.empty())
    return "name the occurrences to sweep";
  return "";
}

uint64_t SweptVolumeFeature::KeyOf(const std::string& bytes) {
  inputhash::Hasher h;
  h.Str("swept/1");
  h.Bytes(bytes.data(), bytes.size());
  return h.Digest();
}

std::string SweptVolumeFeature::AssetNameFor(uint64_t key) {
  return "swept-" + inputhash::Hex(key) + ".bin";
}

void SweptVolumeFeature::SeeAssets(
    const std::map<std::string, std::vector<unsigned char>>& assets) {
  if (asset.empty() || Snapshot() != nullptr)
    return;
  const auto it = assets.find(asset);
  if (it == assets.end())
    return;
  auto bodies = std::make_shared<std::vector<motion::SweptBody>>();
  std::string why;
  if (!motion::DecodeSwept(
          std::string_view(reinterpret_cast<const char*>(it->second.data()),
                           it->second.size()),
          *bodies, why))
    return; // Execute says why
  SetSnapshot(std::move(bodies));
}

motion::SweepPlan
SweptVolumeFeature::PlanOn(const std::vector<motion::SweptBody>& bodies) const {
  return motion::PlanSweep(bodies, hasClearance ? clearanceMm.value : 0.0,
                           hasResolution ? resolutionMm.value : 0.0);
}

double SweptVolumeFeature::BuildCostS(const std::vector<Body>& input,
                                      const printfit::Process* print) const {
  (void)input;
  (void)print;
  const auto snap = Snapshot();
  if (!snap || !refusal.empty())
    return 0.0; // nothing to build: Execute refuses at once
  const motion::SweepPlan plan = PlanOn(*snap);
  return plan.refusal.empty() ? plan.estimateS : 0.0;
}

bool SweptVolumeFeature::Execute(RegenContext& ctx) {
  report = Report{};
  if (const std::string why = WhyIncomplete(); !why.empty()) {
    SetError("SweptVolume: " + why);
    return false;
  }
  if (!refusal.empty()) {
    SetError("SweptVolume: the motion of '" + assemblyName +
             "' could not be taken: " + refusal);
    return false;
  }
  if (asset.empty()) {
    SetError("SweptVolume: not taken from its assembly yet (the project's "
             "gate takes it when the assembly is loaded)");
    return false;
  }
  if (Snapshot() == nullptr && ctx.assets != nullptr)
    SeeAssets(*ctx.assets);
  const auto snap = Snapshot();
  if (snap == nullptr) {
    std::string why = "it is not in the document";
    if (ctx.assets != nullptr)
      if (const auto it = ctx.assets->find(asset); it != ctx.assets->end()) {
        std::vector<motion::SweptBody> scratch;
        (void)motion::DecodeSwept(
            std::string_view(reinterpret_cast<const char*>(it->second.data()),
                             it->second.size()),
            scratch, why);
      }
    SetError("SweptVolume: its snapshot '" + asset +
             "' cannot be read: " + why);
    return false;
  }
  const motion::SweepPlan plan = PlanOn(*snap);
  if (!plan.refusal.empty()) {
    SetError("SweptVolume: " + plan.refusal);
    return false;
  }
  mesh::TriMesh envelope;
  motion::SweepStats stats;
  std::string error;
  if (!motion::SweptField(
          *snap, plan, envelope, stats, error,
          [] { return heavy::Cancelled(); },
          [](double f) { heavy::ReportFraction(f); })) {
    SetError(stats.cancelled ? "cancelled" : "SweptVolume: " + error);
    return false;
  }
  LOG_INFO("SweptVolume '{}': {} poses, {} cells at {} mm, field {:.2f} s, "
           "level set {:.2f} s, {} triangles",
           m_name, plan.poses, plan.grid.Cells(), plan.cellMm, stats.fieldS,
           stats.levelSetS, envelope.TriangleCount());
  report.built = true;
  report.clearanceMm = plan.clearanceMm;
  report.resolutionMm = plan.cellMm;
  report.derivedResolution = plan.derivedCell;
  report.deviationMm = plan.deviationMm;
  report.bodies = snap->size();
  report.poses = plan.poses;
  report.cells = plan.grid.Cells();
  report.estimateS = plan.estimateS;
  report.triangles = envelope.TriangleCount();
  report.volumeMm3 = envelope.Volume();
  Body body;
  body.name = m_name;
  body.createdBy = GetId();
  body.reference = reference;
  body.mesh = std::make_shared<const mesh::TriMesh>(std::move(envelope));
  body.elementMap.names[0] = std::to_string(GetId()) + "/mesh";
  ctx.bodies.push_back(std::move(body));
  return true;
}

nlohmann::json SweptVolumeFeature::ReportJson() const {
  if (!report.built)
    return nullptr;
  nlohmann::json j = {
      {"clearance_mm", report.clearanceMm},
      {"resolution_mm", report.resolutionMm},
      {"deviation_mm", report.deviationMm},
      {"bodies", report.bodies},
      {"poses", report.poses},
      {"cells", report.cells},
      {"estimate_s", report.estimateS},
      {"triangles", report.triangles},
      {"volume_mm3", report.volumeMm3},
  };
  if (report.derivedResolution)
    j["resolution_note"] = "a hundredth of the envelope's box diagonal";
  return j;
}

void TakeSweptSnapshot(SweptVolumeFeature& feature, Document& host,
                       const std::string& bytes,
                       std::shared_ptr<std::vector<motion::SweptBody>> bodies) {
  const uint64_t key = SweptVolumeFeature::KeyOf(bytes);
  const std::string name = SweptVolumeFeature::AssetNameFor(key);
  if (host.GetAsset(name) == nullptr)
    host.SetAsset(name, std::vector<unsigned char>(bytes.begin(), bytes.end()));
  feature.asset = name;
  feature.sourceKey = key;
  feature.refusal.clear();
  feature.SetSnapshot(std::move(bodies));
}
