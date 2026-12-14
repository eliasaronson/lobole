// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "MallocPerturb.h"

#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#if defined(__GLIBC__) && !defined(__SANITIZE_ADDRESS__) &&                    \
    !defined(__SANITIZE_THREAD__)
#include <malloc.h>
#define LOBOLE_GLIBC_PERTURB 1
#else
#define LOBOLE_GLIBC_PERTURB 0
#endif

namespace {
// With LOBOLE_MALLOC_PERTURB=1 (tools/merge-branch.sh sets it for every
// suite a merge runs), glibc fills every block this process frees with
// this byte, and every block it hands out with its complement. A case that
// reads a block after freeing it then reads the byte and fails every run,
// instead of reading the old contents and passing until another allocation
// happens to reuse the block: the hull-of-a-fillet case kept a pointer into
// a body list Regenerate had replaced, passed alone and crashed now and
// then under load, and failed every time with the byte set
// (docs/ui/testing.md#freed-memory-is-overwritten).
//
// Set here and not as MALLOC_PERTURB_ in the environment, so this file is
// the one place the byte is written: the variable only says whether.
// MALLOC_PERTURB_ given by hand still wins (glibc read it at startup):
// another byte to try one, 0 for none.
constexpr int kFill = 165; // 0xa5; a fresh block reads 0x5a

// "1" asks, unset, "" or "0" does not. Anything else is refused rather than
// read as either: a "yes" quietly run unperturbed is a merge that looks
// checked and is not.
bool Asked() {
  const char* v = std::getenv("LOBOLE_MALLOC_PERTURB");
  if (v == nullptr || *v == '\0' || std::strcmp(v, "0") == 0)
    return false;
  if (std::strcmp(v, "1") == 0)
    return true;
  std::fprintf(stderr,
               "designer_tests: LOBOLE_MALLOC_PERTURB=%s is neither 1 nor 0\n",
               v);
  std::exit(2);
}

int Apply() {
#if LOBOLE_GLIBC_PERTURB
  if (const char* env = std::getenv("MALLOC_PERTURB_"); env && *env)
    return std::atoi(env) & 0xff;
  if (!Asked())
    return 0;
  mallopt(M_PERTURB, kFill);
  return kFill;
#else
  // ASan and TSan bring their own allocator, which tracks freed memory
  // itself; elsewhere (macOS) there is no M_PERTURB.
  return 0;
#endif
}
const int kByte = Apply();

// Names the byte a failing case ran with, so its log says how to replay
// it: MALLOC_PERTURB_=<byte> tests/designer_tests '<case>'.
class PerturbListener : public Catch::EventListenerBase {
public:
  using EventListenerBase::EventListenerBase;
  void testCaseEnded(const Catch::TestCaseStats& stats) override {
    if (stats.totals.assertions.failed > 0)
      Say();
  }
  void fatalErrorEncountered(Catch::StringRef) override { Say(); }

private:
  static void Say() {
    if (kByte != 0)
      std::fprintf(stderr,
                   "designer_tests: freed memory was filled with 0x%02x "
                   "(replay: MALLOC_PERTURB_=%d; tests/MallocPerturb.cpp)\n",
                   kByte, kByte);
  }
};
CATCH_REGISTER_LISTENER(PerturbListener)
} // namespace

int MallocPerturbByte() { return kByte; }

UnperturbedMalloc::UnperturbedMalloc() {
#if LOBOLE_GLIBC_PERTURB
  if (kByte != 0)
    mallopt(M_PERTURB, 0);
#endif
}

UnperturbedMalloc::~UnperturbedMalloc() {
#if LOBOLE_GLIBC_PERTURB
  if (kByte != 0)
    mallopt(M_PERTURB, kByte);
#endif
}
