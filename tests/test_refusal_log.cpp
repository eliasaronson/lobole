// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The tally of refused calls (docs/scripting/rpc.md#what-gets-refused): what
// it keeps, what it never does, and how it stays small.
#include "remote/RefusalLog.h"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;
using nlohmann::json;
namespace refusals = remote::refusals;

namespace {
struct ScratchDir {
  fs::path path;
  explicit ScratchDir(const char* name)
      : path(fs::temp_directory_path() /
             std::format(
                 "lobole_refusals_{}_{}", name,
                 std::hash<std::thread::id>{}(std::this_thread::get_id()))) {
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~ScratchDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

std::string Read(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

// The counts of `method` and `kind`, over every line and day.
uint64_t Count(const fs::path& p, const std::string& method,
               const std::string& kind) {
  std::istringstream in(Read(p));
  uint64_t n = 0;
  for (std::string line; std::getline(in, line);)
    if (const std::string want = "\t" + method + "\t" + kind + "\t";
        line.find(want) == 10)
      n += std::stoull(line.substr(10 + want.size()));
  return n;
}
} // namespace

TEST_CASE("a refusal's kind is its code or one of a fixed list", "[remote]") {
  CHECK(refusals::KindOf({{"code", "stale_revision"}}, "must be") ==
        "stale_revision");
  CHECK(refusals::KindOf({}, "no feature with id 9: see list_features") ==
        "not_found");
  CHECK(refusals::KindOf({}, "distance must be positive; got -3") ==
        "bad_value");
  CHECK(refusals::KindOf({}, "something else entirely") == "refused");
  // A code that is not a code of ours is not written down.
  CHECK(refusals::KindOf({{"code", "/home/someone/part.lob"}}, "x") ==
        "refused");
  CHECK(refusals::KindOf({{"code", 7}}, "x") == "refused");
}

TEST_CASE("the refusal tally counts, and keeps nothing a caller wrote",
          "[remote]") {
  const ScratchDir dir("counts");
  refusals::KeepTally(dir.path);
  const fs::path file = refusals::TallyFile(dir.path);
  for (int i = 0; i < 3; i++)
    refusals::Note("add_mate", {},
                   "no part named 'secret bracket' at /home/someone/x.lob: "
                   "there is no such thing");
  refusals::Note(refusals::kUnknownMethod, {}, "unknown method: my_password");
  CHECK(Count(file, "add_mate", "not_found") == 3);
  CHECK(Count(file, "(unknown)", "unknown_method") == 1);
  const std::string text = Read(file);
  for (const char* s : {"secret", "someone", "password"})
    CHECK(text.find(s) == std::string::npos);
}

TEST_CASE("the refusal tally is folded and stays small", "[remote]") {
  const ScratchDir dir("folds");
  const fs::path file = refusals::TallyFile(dir.path);
  {
    std::ofstream out(file);
    for (int d = 1; d <= 28; d++)
      for (int k = 0; k < 10; k++)
        out << std::format("2001-02-{:02}\tm{}\tbad_value\t2\n", d, k);
    out << "a line cut sho";
  }
  constexpr size_t kLimit = 4096;
  refusals::KeepTally(dir.path, kLimit);
  for (int i = 0; i < 500; i++) {
    refusals::Note("add_mate", {}, "must be");
    REQUIRE(fs::file_size(file) <= kLimit);
  }
  CHECK(Count(file, "add_mate", "bad_value") == 500);
  const std::string text = Read(file);
  CHECK(text.find("2001-02-01") == std::string::npos); // the oldest went
  CHECK(text.find("cut sho") == std::string::npos);
}

TEST_CASE("several writers of one refusal tally lose nothing", "[remote]") {
  const ScratchDir dir("threads");
  refusals::KeepTally(dir.path, 2048);
  std::vector<std::thread> writers;
  for (int t = 0; t < 4; t++)
    writers.emplace_back([] {
      for (int i = 0; i < 200; i++)
        refusals::Note("measure", {}, "must be");
    });
  for (std::thread& w : writers)
    w.join();
  refusals::Flush();
  CHECK(Count(refusals::TallyFile(dir.path), "measure", "bad_value") == 800);
}

#ifndef _WIN32
TEST_CASE("a held or unwritable refusal tally is waited for by nobody",
          "[remote]") {
  const ScratchDir dir("held");
  refusals::KeepTally(dir.path);
  const fs::path file = refusals::TallyFile(dir.path);
  const int fd =
      ::open((file.string() + ".lock").c_str(), O_RDWR | O_CREAT, 0600);
  REQUIRE(fd >= 0);
  REQUIRE(::flock(fd, LOCK_EX) == 0);
  refusals::Note("undo", {}, "failed");
  CHECK_FALSE(fs::exists(file)); // returned, and kept for later
  ::close(fd);
  refusals::Note("undo", {}, "failed");
  CHECK(Count(file, "undo", "failed") == 2);

  // A state directory that is a file: nothing is written, nothing thrown.
  const fs::path blocked = dir.path / "file";
  std::ofstream(blocked) << "x";
  refusals::KeepTally(blocked / "state");
  refusals::Note("undo", {}, "failed");
  refusals::Flush();
  SUCCEED();
}
#endif
