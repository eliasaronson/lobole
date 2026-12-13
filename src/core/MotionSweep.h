// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The space moving parts pass through (docs/assemblies/README.md#swept-
// volumes): the union, over the runs of one or more motion studies, of
// chosen leaves at their poses, in a chosen frame -- the assembly's, or an
// occurrence's, where the sweep of a crank is the region a housing round it
// must leave free.
//
// Between two samples the relative motion is one screw; poses are added
// along it until no point of the body's box moves more than a cell between
// two (ScrewSteps). The field is, at each grid node, the least signed
// distance to the body over the poses -- the node carried into the body's
// frame per pose and asked of one mesh::Bvh, within a band, signed by the
// winding number -- and the envelope is its level set at the clearance,
// contoured by mesh::Contour as the Cradle's pocket is.
//
// Two halves. Collect reads an assembly and its runs (main thread: it
// tessellates the bodies); SweptField is pure data and no OpenCASCADE, so it
// runs on a worker -- a SweptVolume feature's heavy build.

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/mesh/Field.h"
#include "core/mesh/TriMesh.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace motion {

// One body swept: its triangles in its own part's coordinates, and where it
// stands in the sweep's frame at each sample, one path per run (poses are
// interpolated along a path, never from one run to the next).
struct SweptBody {
  std::string name; // "<occurrence path>/<body>", for messages
  std::shared_ptr<const mesh::TriMesh> mesh;
  double deflectionMm = 0.0; // what its tessellation stands off the B-Rep
  uint64_t partId = 0;       // the part slot it is a body of (not in the bytes)
  std::vector<std::vector<glm::dmat4>> paths;
};

// The pose `s` (0..1) of the way along the screw from `a` to `b` (both
// rigid, body -> frame): the relative motion b·a⁻¹ as one rotation about
// an axis and a slide along it, taken in proportion.
glm::dmat4 ScrewAt(const glm::dmat4& a, const glm::dmat4& b, double s);

// How many steps the screw from `a` to `b` is cut into so that no point of
// the box [lo, hi] (body coordinates) travels more than `stepMm` in one:
// the farthest corner's arc about the screw's axis plus the slide along it.
// At least 1; capped at kMaxScrewSteps.
inline constexpr int kMaxScrewSteps = 100000;
int ScrewStepCount(const glm::dmat4& a, const glm::dmat4& b,
                   const glm::dvec3& lo, const glm::dvec3& hi, double stepMm);

// Every pose of `body` the field is filled from at a cell of `stepMm`: each
// sample, and the screw steps between consecutive samples of a path.
std::vector<glm::dmat4> Poses(const SweptBody& body, double stepMm);

// The memory a sweep's grid may take (mesh::PocketBytes): a Cradle's bound.
double SweepMemoryBudgetBytes();

// What a sweep of `bodies` comes to, before it is built: the cell, the
// grid, how many poses, the memory and the estimated seconds. A refusal when
// there is nothing to sweep, the clearance or resolution is no length, or
// the grid is past the memory bound -- naming the resolution that fits.
struct SweepPlan {
  std::string refusal;
  double clearanceMm = 0.0;
  double cellMm = 0.0;
  bool derivedCell = false;    // a hundredth of the envelope's diagonal
  glm::dvec3 lo{0.0}, hi{0.0}; // the swept bodies' box, the frame's
  mesh::PocketGrid grid;
  size_t poses = 0;       // over every body, interpolation included
  size_t nodeQueries = 0; // grid nodes inside a pose's banded box, summed
  double memoryBytes = 0.0;
  double estimateS = 0.0;
  // The worst the envelope stands off the true swept surface: the grid's
  // (mesh::PocketDeviationMm), half a step between poses, and the coarsest
  // body tessellation.
  double deviationMm = 0.0;
};
// `resolutionMm` 0 derives the cell.
SweepPlan PlanSweep(const std::vector<SweptBody>& bodies, double clearanceMm,
                    double resolutionMm);

struct SweepStats {
  size_t bandNodes = 0;    // node queries within the band
  size_t windingCalls = 0; // node queries that asked the winding number
  double fieldS = 0.0, levelSetS = 0.0;
  bool cancelled = false;
};

// The envelope: the closed mesh of { p : min over poses of the signed
// distance to the body < plan.clearanceMm }, in the frame. False with
// `error` on an empty envelope or a failed level set, with stats.cancelled
// when `cancelled` said so (polled on the calling thread, which alone gets
// `progress`, 0..1).
bool SweptField(const std::vector<SweptBody>& bodies, const SweepPlan& plan,
                mesh::TriMesh& out, SweepStats& stats, std::string& error,
                const std::function<bool()>& cancelled = nullptr,
                const std::function<void(double)>& progress = nullptr);

// What to sweep from an assembly: the occurrence chains (`of`, as
// requirements name them: {12} or {2, 17}) and the frame (empty: the
// assembly's; else the chain of the occurrence every pose is taken relative
// to).
struct SweepSource {
  std::vector<std::vector<uint64_t>> of;
  std::vector<uint64_t> frame;
};

// The bodies under `source.of` at every sample of `runs` (one path per
// run), their poses taken relative to the frame, each body tessellated once
// at its own derived deflection. MAIN THREAD: it tessellates. Returns the
// refusal in words, or empty: a chain that does not resolve (naming the
// step), a frame that is one of the swept occurrences or holds one, a run
// with no samples or one that did not solve at a sample (naming it: an
// unsolved pose is not the mechanism), or nothing visible to sweep.
[[nodiscard]] std::string Collect(const AssemblyDocument& asmDoc,
                                  const assembly::PartResolver& parts,
                                  const assembly::AssemblyResolver& assemblies,
                                  const std::vector<const Result*>& runs,
                                  const SweepSource& source,
                                  std::vector<SweptBody>& out);

// The swept bodies as bytes, what a SweptVolume feature's snapshot holds as
// a document asset: "LOBSWEP1", then each body's name, tessellation
// deflection, mesh (mesh::ToBlob) and paths of rigid poses (16 doubles
// each), little-endian. Decode checks it whole and refuses anything else.
std::string EncodeSwept(const std::vector<SweptBody>& bodies);
[[nodiscard]] bool DecodeSwept(std::string_view bytes,
                               std::vector<SweptBody>& out, std::string& why);

} // namespace motion
