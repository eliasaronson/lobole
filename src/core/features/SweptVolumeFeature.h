// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"
#include "core/MotionSweep.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// The space moving parts pass through, as a mesh body of this part
// (docs/assemblies/README.md#swept-volumes): the occurrences `of` of
// assembly `assembly`, swept over the runs of its motion `studies` (their
// union), in the assembly's frame or in occurrence `frame`'s, grown by
// `clearance_mm`. A reference body by default: drawn and measured, left out
// of mass, BOM, FEM and export.
//
// It crosses a document boundary as Derived does. Regeneration never reads
// the assembly: the poses and the swept bodies' triangles are a SNAPSHOT,
// a document asset ("swept-<hash>.bin", motion::EncodeSwept) taken at the
// project's gates (ui::RefreshLinks -> ui::RefreshSweeps), which run a
// study whose stored result is not current. Execute builds the field from
// the snapshot -- a heavy feature, off the frame with progress and cancel --
// so the part stays a pure function of its own file.
class SweptVolumeFeature : public Feature {
public:
  explicit SweptVolumeFeature(const std::string& name);

  [[nodiscard]] std::string TypeName() const override { return "SweptVolume"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SweptVolumeFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SweptVolumeFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // Names no feature of this history: its inputs are another document's,
  // keyed by the snapshot (`asset`, `sourceKey`).
  void VisitFeatureRefs(const RefVisitor&) const override {}

  void VisitExprs(const ExprVisitor& visit) override {
    if (hasClearance)
      visit({clearanceMm, ExprQuantity::Length, "clearance_mm"});
    if (hasResolution)
      visit({resolutionMm, ExprQuantity::Length, "resolution_mm"});
  }

  [[nodiscard]] std::string WhyIncomplete() const override;

  [[nodiscard]] bool MayBuildOffFrame() const override { return true; }
  [[nodiscard]] double
  BuildCostS(const std::vector<Body>& input,
             const printfit::Process* print) const override;
  void SeeAssets(
      const std::map<std::string, std::vector<unsigned char>>& assets) override;

  // What the last Execute built, for the reply that made it.
  [[nodiscard]] nlohmann::json ReportJson() const;
  struct Report {
    bool built = false;
    double clearanceMm = 0.0;
    double resolutionMm = 0.0;
    bool derivedResolution = false;
    double deviationMm = 0.0;
    size_t bodies = 0;
    size_t poses = 0;
    size_t cells = 0;
    double estimateS = 0.0;
    size_t triangles = 0;
    double volumeMm3 = 0.0;
  };
  Report report;

  // ---- What it sweeps ----
  uint64_t assembly = 0;                 // the assembly's slot id
  std::vector<uint64_t> studies;         // its motion studies, by id
  std::vector<std::vector<uint64_t>> of; // occurrence chains: {12}, {2, 17}
  std::vector<uint64_t> frame;           // empty: the assembly's frame
  // Unset: 0, the swept surface itself.
  bool hasClearance = false;
  ExprValue clearanceMm{0.0};
  // Unset: a hundredth of the envelope's box diagonal.
  bool hasResolution = false;
  ExprValue resolutionMm{0.0};
  bool reference = true;

  // ---- The snapshot, taken at the gates ----
  std::string assemblyName; // when taken, for messages once it is gone
  std::string asset;        // "swept-<key hex>.bin"; empty: not taken
  uint64_t sourceKey = 0;   // FNV of the asset's bytes
  // Why the last take was refused (a study that does not solve, an
  // occurrence gone): the feature fails with it rather than keep an
  // envelope of a motion that is no longer the assembly's.
  std::string refusal;

  // The asset name for snapshot bytes, and their key.
  static uint64_t KeyOf(const std::string& bytes);
  static std::string AssetNameFor(uint64_t key);

  // The decoded snapshot, once read (SeeAssets or Execute): shared with
  // clones, keyed by `asset`.
  [[nodiscard]] std::shared_ptr<const std::vector<motion::SweptBody>>
  Snapshot() const {
    return m_snapshotAsset == asset ? m_snapshot : nullptr;
  }
  void SetSnapshot(std::shared_ptr<const std::vector<motion::SweptBody>> s) {
    m_snapshot = std::move(s);
    m_snapshotAsset = asset;
  }

private:
  [[nodiscard]] motion::SweepPlan
  PlanOn(const std::vector<motion::SweptBody>& bodies) const;
  std::shared_ptr<const std::vector<motion::SweptBody>> m_snapshot;
  std::string m_snapshotAsset;
};

class Document;

// Points `feature` at the snapshot `bytes` (motion::EncodeSwept) of
// `bodies`, storing the bytes as the host's asset under their key when it
// does not hold them yet. Content-addressed, as a Derived copy's assets are
// (TakeSnapshot): a take a batch rolls back leaves at most an orphan the
// next save prunes, never a document that reads differently.
void TakeSweptSnapshot(SweptVolumeFeature& feature, Document& host,
                       const std::string& bytes,
                       std::shared_ptr<std::vector<motion::SweptBody>> bodies);
