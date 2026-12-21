// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

// A random sequence that is the same on every platform.
//
// std::uniform_int_distribution, std::uniform_real_distribution and
// std::normal_distribution are implementation-defined: libstdc++ and the
// macOS build's libc++ draw different samples from the same engine and
// seed, so a seeded run that must replay cannot use them. This is
// splitmix64 with its own uniform-from-bits and Box-Muller. The integer
// sequence is bit-identical everywhere; the doubles derived through libm
// (`Normal`) may differ in the last ulp between platforms.
namespace rng {

struct SplitMix64 {
  uint64_t state = 0;

  uint64_t Next() {
    uint64_t x = (state += 0x9e3779b97f4a7c15ull);
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
  }
  size_t Below(size_t n) { return static_cast<size_t>(Next() % n); }
  // [0, 1), from the top 53 bits: every value a multiple of 2^-53.
  double Unit() { return static_cast<double>(Next() >> 11) * 0x1.0p-53; }
};

// Standard normal deviates by Box-Muller, two per pair of uniforms; the
// second is kept for the next call.
struct Normal {
  SplitMix64 bits;
  bool haveSpare = false;
  double spare = 0.0;

  double Next() {
    if (haveSpare) {
      haveSpare = false;
      return spare;
    }
    const double u1 = 1.0 - bits.Unit(); // (0, 1]: the log stays finite
    const double u2 = bits.Unit();
    const double r = std::sqrt(-2.0 * std::log(u1));
    const double a = 2.0 * std::numbers::pi * u2;
    spare = r * std::sin(a);
    haveSpare = true;
    return r * std::cos(a);
  }
};

} // namespace rng
