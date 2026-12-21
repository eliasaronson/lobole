// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/ToleranceStack.h"

#include "core/FitBands.h"
#include "core/FitStandards.h"
#include "core/Measure.h"
#include "core/Rng.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tolstack {
namespace {

void Fail(std::string* error, std::string why) {
  if (error)
    *error = std::move(why);
}

// A tolerance's nominal is MEASURED, never stored — the same rule the rest of
// this carries: what the kernel built is what gets made.
std::optional<double> NominalOf(const Document& doc, const Tolerance& t) {
  const std::vector<Body>& bodies = doc.GetBodies();
  if (t.IsDistance()) {
    if (const auto d = Measure::DistanceDetailed(bodies, t.ref, t.ref2))
      return d->distance;
    return std::nullopt;
  }
  if (const auto el = Measure::Describe(bodies, t.ref))
    if (el->hasRadius)
      return el->radius * 2.0;
  return std::nullopt;
}

// Half the band and its centre, and σ by the term's convention.
void Spread(TermResult& r) {
  const double half = 0.5 * (r.upper - r.lower);
  r.mean = r.nominal + 0.5 * (r.lower + r.upper);
  r.sigma = r.distribution == Distribution::Uniform ? half / std::sqrt(3.0)
                                                    : half / 3.0;
}

// The q-quantile of sorted samples, interpolated between neighbours.
double Quantile(const std::vector<double>& sorted, double q) {
  const double at = q * static_cast<double>(sorted.size() - 1);
  const size_t i = static_cast<size_t>(std::floor(at));
  if (i + 1 >= sorted.size())
    return sorted.back();
  const double f = at - static_cast<double>(i);
  return sorted[i] + f * (sorted[i + 1] - sorted[i]);
}

} // namespace

const char* DistributionName(Distribution d) {
  return d == Distribution::Uniform ? "uniform" : "normal";
}

bool ParseDistribution(const std::string& text, Distribution& out,
                       std::string* error) {
  if (text == "normal") {
    out = Distribution::Normal;
    return true;
  }
  if (text == "uniform") {
    out = Distribution::Uniform;
    return true;
  }
  Fail(error, "unknown distribution '" + text + "' (normal, uniform)");
  return false;
}

std::optional<Result> Sum(const Document& doc, const std::vector<Term>& terms,
                          std::string* error) {
  if (error)
    error->clear();
  if (terms.size() < 2) {
    Fail(error, "a stack needs at least two terms — one tolerance is a "
                "tolerance, and summing it would dress a lookup up as an "
                "analysis");
    return std::nullopt;
  }
  Result out;
  for (const Term& term : terms) {
    const Tolerance* t = doc.FindTolerance(term.toleranceId);
    if (!t) {
      Fail(error, "no tolerance with id " + std::to_string(term.toleranceId) +
                      " (list_tolerances shows them)");
      return std::nullopt;
    }
    const auto nominal = NominalOf(doc, *t);
    if (!nominal) {
      Fail(error, "tolerance " + std::to_string(term.toleranceId) +
                      " no longer resolves to geometry, so it has no nominal "
                      "to add");
      return std::nullopt;
    }
    TermResult r;
    r.toleranceId = t->id;
    r.subtract = term.subtract;
    r.distribution = term.distribution;
    r.nominal = *nominal;
    r.what = t->ref.name;
    if (t->IsDistance())
      r.what += " -> " + t->ref2.name;
    if (t->printedPress) {
      // The band the print profile gives it, at the face's modelled size.
      std::string why;
      const auto pb = fitband::PrintedPressBand(doc, t->ref, &why);
      if (!pb) {
        Fail(error, "tolerance " + std::to_string(term.toleranceId) +
                        " (printed press): " + why);
        return std::nullopt;
      }
      // Its deviations are about the pin's size; the nominal here is the
      // face's own modelled diameter.
      const double shift = pb->band.basicMm - pb->modelledMm;
      r.lower = pb->band.lowerMm + shift;
      r.upper = pb->band.upperMm + shift;
    } else if (t->isoClass.empty()) {
      r.lower = t->lower;
      r.upper = t->upper;
    } else {
      std::string why;
      const auto band = fits::Limits(*nominal, t->isoClass, &why);
      if (!band) {
        Fail(error, "tolerance " + std::to_string(term.toleranceId) + " (" +
                        t->isoClass + "): " + why);
        return std::nullopt;
      }
      r.lower = band->lower;
      r.upper = band->upper;
    }

    // Worst case, and the signs are the whole of it: a term that SUBTRACTS
    // contributes its UPPER deviation to the minimum and its lower to the
    // maximum. Getting this backwards produces a stack that is wrong by twice
    // the band and looks entirely reasonable.
    if (term.subtract) {
      out.nominal -= r.nominal;
      out.min -= r.nominal + r.upper;
      out.max -= r.nominal + r.lower;
    } else {
      out.nominal += r.nominal;
      out.min += r.nominal + r.lower;
      out.max += r.nominal + r.upper;
    }
    // RSS: a subtracted term subtracts its MEAN, so an asymmetric band
    // shifts the stack the right way; the variances add regardless of sign.
    Spread(r);
    out.rss.mean += term.subtract ? -r.mean : r.mean;
    out.rss.sigma += r.sigma * r.sigma;
    out.terms.push_back(std::move(r));
  }
  out.rss.sigma = std::sqrt(out.rss.sigma);
  out.rss.min = out.rss.mean - 3.0 * out.rss.sigma;
  out.rss.max = out.rss.mean + 3.0 * out.rss.sigma;
  return out;
}

std::optional<MonteCarlo> Simulate(const Result& stack,
                                   const MonteCarloOptions& options,
                                   const Limits& limits, std::string* error) {
  if (error)
    error->clear();
  if (options.trials < 1 || options.trials > kMaxTrials) {
    Fail(error, "trials must be from 1 to " + std::to_string(kMaxTrials) +
                    ", not " + std::to_string(options.trials));
    return std::nullopt;
  }
  if (limits.min && limits.max && *limits.min > *limits.max) {
    Fail(error, "the limits are the wrong way round: min " +
                    std::to_string(*limits.min) + " is above max " +
                    std::to_string(*limits.max));
    return std::nullopt;
  }
  rng::Normal gauss{rng::SplitMix64{options.seed}};
  const size_t n = static_cast<size_t>(options.trials);
  std::vector<double> samples(n);
  double sum = 0.0;
  for (size_t k = 0; k < n; k++) {
    double v = 0.0;
    for (const TermResult& t : stack.terms) {
      const double centre = t.nominal + 0.5 * (t.lower + t.upper);
      const double half = 0.5 * (t.upper - t.lower);
      double x;
      if (t.distribution == Distribution::Uniform) {
        x = centre + half * (2.0 * gauss.bits.Unit() - 1.0);
      } else {
        // Truncated at ±3σ, the band's ends: a deviate beyond is drawn
        // again (0.27 % of them), never clamped onto the end.
        double z;
        do
          z = gauss.Next();
        while (std::abs(z) > 3.0);
        x = centre + half * (z / 3.0);
      }
      v += t.subtract ? -x : x;
    }
    samples[k] = v;
    sum += v;
  }
  MonteCarlo out;
  out.trials = options.trials;
  out.seed = options.seed;
  out.mean = sum / static_cast<double>(n);
  double ss = 0.0;
  for (const double v : samples) {
    ss += (v - out.mean) * (v - out.mean);
    if (limits.Outside(v))
      out.outside++;
  }
  out.sigma = n > 1 ? std::sqrt(ss / static_cast<double>(n - 1)) : 0.0;
  std::sort(samples.begin(), samples.end());
  out.sampledMin = samples.front();
  out.sampledMax = samples.back();
  out.low = Quantile(samples, 0.00135);
  out.high = Quantile(samples, 0.99865);
  return out;
}

} // namespace tolstack
