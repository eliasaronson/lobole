// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Document.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// Worst case, RSS and Monte Carlo along a STATED chain of tolerances
// (docs/tolerances/README.md#checks).
//
// The chain is stated, not inferred, and deliberately so. A mate names the
// two faces that TOUCH, but a stack alternates a contact and a length inside
// a part, and nothing says which of a part's distances lies along the axis.
// Deriving it would work only when someone happened to tolerance exactly the
// right pairs.
//
// So: the person chooses the terms, the tool does the addition, and the
// result says outright what it does not account for. Which is a great deal —
// most of all, correlation. Two lengths driven by one variable CANCEL rather
// than add, and this cannot tell: a tolerance's nominal is measured, and
// there is no path from a measured distance back to the variable that drove
// it. Anyone reading a stack from this must know its terms are independent.
namespace tolstack {

// How a term's band is spread, for RSS and Monte Carlo
// (docs/tolerances/README.md#statistical-stack-ups). Normal: the band is
// the ±3σ range of a process centred in it (Cp = 1), the textbook RSS
// convention. Uniform: every size in the band as likely as any other, the
// honest choice when nothing is known of the process.
enum class Distribution { Normal, Uniform };

const char* DistributionName(Distribution d);
// False with a refusal naming the accepted ones for anything else.
[[nodiscard]] bool ParseDistribution(const std::string& text, Distribution& out,
                                     std::string* error);

struct Term {
  uint64_t toleranceId = 0;
  bool subtract = false; // a gap is A - B - C, not a sum of everything
  Distribution distribution = Distribution::Normal;
};

struct TermResult {
  uint64_t toleranceId = 0;
  std::string what; // the element name(s) the tolerance is on
  bool subtract = false;
  Distribution distribution = Distribution::Normal;
  double nominal = 0.0; // measured, mm
  double lower = 0.0;   // signed deviation, mm
  double upper = 0.0;
  double mean = 0.0;  // nominal + the band's centre, mm (unsigned)
  double sigma = 0.0; // the distribution's σ by the convention, mm
};

// Root sum of squares: the term means summed with their signs, and
// mean ∓ 3·√Σσᵢ².
struct Rss {
  double mean = 0.0;
  double sigma = 0.0;
  double min = 0.0;
  double max = 0.0;
};

struct Result {
  std::vector<TermResult> terms;
  double nominal = 0.0; // the signed sum of the nominals
  double min = 0.0;     // worst case low
  double max = 0.0;     // worst case high
  Rss rss;
};

// nullopt with a refusal in `error` when a term does not resolve, an id is
// unknown, or fewer than two terms are given — one term is a tolerance, not
// a stack, and answering would dress a lookup up as an analysis.
[[nodiscard]] std::optional<Result>
Sum(const Document& doc, const std::vector<Term>& terms, std::string* error);

// What a stack must stay within (a gap ≥ 0): either side may be open.
struct Limits {
  std::optional<double> min, max;
  bool Any() const { return min.has_value() || max.has_value(); }
  bool Outside(double v) const {
    return (min && v < *min) || (max && v > *max);
  }
};

inline constexpr int64_t kDefaultTrials = 100000;
// A run's samples are held to take percentiles: this many is 80 MB.
inline constexpr int64_t kMaxTrials = 10000000;

struct MonteCarloOptions {
  int64_t trials = kDefaultTrials;
  uint64_t seed = 1;
};

struct MonteCarlo {
  int64_t trials = 0;
  uint64_t seed = 0;
  double mean = 0.0;
  double sigma = 0.0;      // the samples' standard deviation
  double low = 0.0;        // the 0.135th percentile (−3σ's equivalent)
  double high = 0.0;       // the 99.865th percentile (+3σ's)
  double sampledMin = 0.0; // the extremes drawn
  double sampledMax = 0.0;
  int64_t outside = 0; // samples outside the limits given, 0 without any
};

// Each term drawn from its distribution — a normal one TRUNCATED at its
// band, since a part outside its tolerance is rejected at inspection, not
// assembled — and the signed sum taken, `trials` times. Deterministic for a
// seed (core/Rng.h). Refuses trials outside [1, kMaxTrials].
[[nodiscard]] std::optional<MonteCarlo>
Simulate(const Result& stack, const MonteCarloOptions& options,
         const Limits& limits, std::string* error);

} // namespace tolstack
