// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestPaths.h"

#include <cstdlib>
#include <filesystem>
#include <system_error>

const char* TestSourceDir() { return LOBOLE_SOURCE_DIR; }
const char* TestBinaryPath() { return LOBOLE_TEST_BINARY; }

namespace {
// Every case's temp files land in ITS OWN build tree, not the machine's
// /tmp. Cases name their files (`route_saved_cancel.lob`), distinct within
// one suite, but two trees -- main and a worktree -- running suites at once
// shared them, and one deleted the other's project mid-case. TMPDIR is what
// std::filesystem::temp_directory_path() reads, so setting it before any
// case runs moves all of them at once; the case "a test process writes its
// temp files in its own build tree" checks it (tests/test_conventions.cpp).
const bool kOwnTemp = [] {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::path(LOBOLE_TEST_BINARY).parent_path() / "test-home" / "tmp";
  std::error_code ec;
  fs::create_directories(dir, ec);
  if (ec)
    return false; // the machine's temp, as before
  return ::setenv("TMPDIR", dir.c_str(), 1) == 0;
}();
} // namespace

bool TestTempIsOwn() { return kOwnTemp; }
