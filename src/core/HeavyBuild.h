// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A heavy feature builds off the frame
// (docs/ui/long-operations.md#heavy-features). Regeneration stays on the main
// thread; a document that opts in (Document::SetBuildsOffFrame) stops at a
// heavy feature its caches miss and leaves a Request, which the UI hands to a
// `feature` job. The job regenerates a copy of the part from that feature to
// its end (Request::rest, Document::SnapshotRest) on deep copies of what it
// reads, and the part adopts that copy's evaluations: what follows the heavy
// feature builds off the frame too. A heavy feature's own evaluation is also
// filed here, keyed by its chain hash, where every copy, undo or reopen in
// the session finds it.
//
// Nothing in this header touches the UI: the store and the request are pure
// data, and Run is what the worker calls.

#include "core/Feature.h"
#include "core/PrintAllowance.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class Document;

namespace heavy {

// A feature whose estimated build reaches this many seconds builds off the
// frame: fifteen frames at 60 Hz, a hold anyone sees.
inline constexpr double kOffFrameS = 0.25;

// Whether `f`, acting on `input`, builds off the frame on a document that
// builds heavy features so (Feature::MayBuildOffFrame, BuildCostS).
[[nodiscard]] bool BuildsOffFrame(const Feature& f,
                                  const std::vector<Body>& input,
                                  const printfit::Process* print = nullptr);

// A finished heavy evaluation in the store: the bodies after the feature and
// the feature as its Execute left it -- exactly a regen cache entry.
struct Built {
  size_t hash = 0;
  std::vector<Body> bodiesAfter;
  std::shared_ptr<const Feature> executed;
};

// What a stopped regeneration hands over: where it stopped and the bodies
// that feature reads, which still share their shapes with the document. The
// job's copy of it (Start) gets `rest` on the main thread
// (Document::SnapshotRest): the part's features from `index` on, on deep
// copies, which the worker regenerates (Run).
struct Request {
  size_t index = 0;        // the feature's position when it was asked for
  uint64_t featureId = 0;  // ... and its identity
  std::string featureName; // for the job's label
  size_t hash = 0;         // its chain hash: the evaluation asked for
  double estimateS = 0.0;  // Feature::BuildCostS on `input`
  std::vector<Body> input;
  // Filled by Document::SnapshotRest. The worker reads and writes only
  // these; the main thread reads them again once the job is done.
  std::shared_ptr<Document> rest;
  // The input shapes before they were detached, and their copies, by body
  // index: a body the build leaves untouched gets its document shape back
  // at the landing, so the renderers do not tessellate a copy of what they
  // already hold (Document::RemapCachedShapes).
  std::vector<CADShape> original;
  std::vector<CADShape> detached;
  // The heavy evaluations the build filed (Put, on the worker): handed to
  // the store when the job lands or is superseded, never on a cancel.
  std::vector<Built> filed;
};

// Regenerates `request.rest` on the calling thread (a worker), with `cancel`
// and `fraction` reachable from the builders' progress indicators and from
// the regeneration itself (AtFeature, below). False when the build was
// cancelled: nothing of it is kept. A feature that fails is an evaluation
// that carries the error, as a regeneration on the frame would leave it.
bool Run(Request& request, const std::atomic<bool>* cancel,
         std::atomic<double>* fraction);

// The build's cancel and progress, for the code it runs: the direct-edit
// builders' deadline (directedit::MakeDeadline) reads Cancelled() at every
// progress point and writes its fraction, the fraction of the feature
// executing now. Thread-local, set by Run.
bool Cancelled();
void ReportFraction(double f);
// Called by Document::RegenerateImpl before it executes feature `index` of
// `count`: the job's fraction moves to that feature's share. False when the
// build is cancelled, and the regeneration stops. Always true off a build
// (the main thread, an open's workers).
bool AtFeature(size_t index, size_t count);
// Whether the calling thread is running a build (inside Run): a feature
// whose Execute throws there is an evaluation that failed, as the build of
// one feature always made it.
bool InBuild();

// The process-wide store of finished builds, keyed by chain hash -- the hash
// of every feature up to and including the built one, which is what makes
// it a content key across documents (a copy, a trial, a reopen). Bounded:
// the oldest out. Thread-safe.
// Inside Run, Put files into Request::filed instead.
std::optional<Built> Find(size_t hash);
void Put(Built built);
void ForgetAll(); // tests
size_t StoreSize();

// The test knob (tests only): every feature that may build off the frame
// does, whatever its estimate, and the worker first sleeps `delayMs` --
// polling its cancel -- so a test can watch it build and cancel it. Also set
// by LOBOLE_TEST_HEAVY_FORCE=1 and LOBOLE_TEST_HEAVY_DELAY_MS. `tailDelayMs`
// holds the worker the same way before each feature after the one asked
// for, so a test can cancel it while it builds what follows.
struct TestOptions {
  bool force = false;
  int delayMs = 0;
  int tailDelayMs = 0;
};
void SetTestOptions(const TestOptions& options);
TestOptions GetTestOptions();

} // namespace heavy
