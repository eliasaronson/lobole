// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RefusalLog.h"

#include "common/Logger.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <tuple>

#ifndef _WIN32
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace remote::refusals {
namespace {

// (day, method, kind), the day as YYYY-MM-DD, so the oldest sorts first.
using Key = std::tuple<std::string, std::string, std::string>;
using Counts = std::map<Key, uint64_t>;

struct Tally {
  std::mutex lock;
  std::optional<fs::path> file; // unset: nothing is counted
  size_t foldAt = kFoldAt;
  Counts pending; // not on disk yet
};
Tally& TheTally() {
  static Tally t;
  return t;
}

// What a sentence with no diagnostic is sorted into, the first that matches.
// The left column is text our own refusals are written with; the right is all
// that is ever kept.
struct Phrase {
  std::string_view said;
  std::string_view kind;
};
constexpr Phrase kPhrases[] = {
    {"parse: ", "parse_error"},
    {"unknown method", "unknown_method"},
    {"unknown key", "unknown_argument"},
    {"unknown parameter", "unknown_argument"},
    {"expect missed", "expectation_missed"},
    {"not both", "conflicting_arguments"},
    {"one or the other", "conflicting_arguments"},
    {"switch tabs", "wrong_tab"},
    {"active document is", "wrong_tab"},
    {"needs an assembly", "wrong_tab"},
    {"needs a part", "wrong_tab"},
    {"ambiguous", "ambiguous_name"},
    {"out of range", "out_of_range"},
    {"no such", "not_found"},
    {"there is no", "not_found"},
    {"not found", "not_found"},
    {"does not exist", "not_found"},
    {"with id", "not_found"},
    {"see list_", "not_found"},
    {"unknown ", "unknown_value"},
    {"is not one", "unknown_value"},
    {"one of", "unknown_value"},
    {"must be", "bad_value"},
    {"expected", "bad_value"},
    {"; got ", "bad_value"},
    {"is not a", "bad_value"},
    {"needs ", "missing_input"},
    {"cannot", "not_possible"},
    {"failed", "failed"},
};

// A code is one of ours: lower-case words. Anything else is not written down.
bool IsCode(std::string_view s) {
  return !s.empty() && s.size() <= 40 &&
         std::all_of(s.begin(), s.end(), [](char c) {
           return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
         });
}

std::string Today() {
  return std::format("{:%Y-%m-%d}", std::chrono::floor<std::chrono::days>(
                                        std::chrono::system_clock::now()));
}

std::string Lines(const Counts& counts) {
  std::string out;
  for (const auto& [key, n] : counts)
    out += std::format("{}\t{}\t{}\t{}\n", std::get<0>(key), std::get<1>(key),
                       std::get<2>(key), n);
  return out;
}

// A line that is not one of ours (a write cut short by a full disk) is left
// out.
Counts Parse(const std::string& text) {
  Counts out;
  size_t at = 0;
  while (at < text.size()) {
    const size_t end = std::min(text.find('\n', at), text.size());
    const std::string_view line(text.data() + at, end - at);
    at = end + 1;
    const size_t a = line.find('\t');
    const size_t b = a == line.npos ? a : line.find('\t', a + 1);
    const size_t c = b == line.npos ? b : line.find('\t', b + 1);
    if (c == line.npos || a != 10)
      continue;
    uint64_t n = 0;
    const char* last = line.data() + line.size();
    const auto [ptr, ec] = std::from_chars(line.data() + c + 1, last, n);
    if (ec != std::errc() || ptr != last)
      continue;
    out[{std::string(line.substr(0, a)),
         std::string(line.substr(a + 1, b - a - 1)),
         std::string(line.substr(b + 1, c - b - 1))}] += n;
  }
  return out;
}

// The whole tally summed, and its oldest days dropped until it is at most
// half of `foldAt`: replaced in one step, so a reader never sees half of it.
void Fold(const fs::path& file, size_t foldAt) {
  std::string text;
  {
    std::ifstream in(file, std::ios::binary);
    text.assign(std::istreambuf_iterator<char>(in),
                std::istreambuf_iterator<char>());
    if (in.bad())
      return;
  }
  Counts counts = Parse(text);
  text = Lines(counts);
  while (text.size() > foldAt / 2 && !counts.empty()) {
    const std::string day = std::get<0>(counts.begin()->first);
    std::erase_if(counts,
                  [&](const auto& e) { return std::get<0>(e.first) == day; });
    text = Lines(counts);
  }
  const fs::path next = file.string() + ".new";
  {
    std::ofstream out(next, std::ios::binary | std::ios::trunc);
    out << text;
    out.flush();
    if (!out)
      return;
  }
  std::error_code ec;
  fs::rename(next, file, ec);
}

// One instance at a time, asked for and never waited for. Held on a file of
// its own, since a fold replaces the tally.
class TryLock {
public:
#ifdef _WIN32
  // Appends of a line go to the end whole; two folds at once are the one
  // race, and it loses counts, not a call.
  explicit TryLock(const fs::path&) {}
  bool Held() const { return true; }
#else
  explicit TryLock(const fs::path& tally) {
    m_fd = ::open((tally.string() + ".lock").c_str(),
                  O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    m_held = m_fd >= 0 && ::flock(m_fd, LOCK_EX | LOCK_NB) == 0;
  }
  ~TryLock() {
    if (m_fd >= 0)
      ::close(m_fd); // and with it the lock
  }
  TryLock(const TryLock&) = delete;
  TryLock& operator=(const TryLock&) = delete;
  bool Held() const { return m_held; }

private:
  int m_fd = -1;
  bool m_held = false;
#endif
};

// Under the tally's mutex.
void Write(Tally& t) {
  if (!t.file || t.pending.empty())
    return;
  std::error_code ec;
  fs::create_directories(t.file->parent_path(), ec);
  const TryLock lock(*t.file);
  if (!lock.Held())
    return;
  // A line another write left half done (a full disk, a kill) ends here, not
  // in the first line of this one.
  bool cut = false;
  if (std::ifstream in(*t.file, std::ios::binary);
      in && in.seekg(-1, std::ios::end))
    cut = in.get() != '\n';
  {
    std::ofstream out(*t.file, std::ios::binary | std::ios::app);
    out << (cut ? "\n" : "") << Lines(t.pending);
    out.flush();
    if (!out)
      return;
  }
  t.pending.clear();
  if (const auto size = fs::file_size(*t.file, ec); !ec && size > t.foldAt)
    Fold(*t.file, t.foldAt);
}

} // namespace

std::string KindOf(const nlohmann::json& diagnostic, std::string_view message) {
  if (diagnostic.is_object())
    if (const auto code = diagnostic.find("code");
        code != diagnostic.end() && code->is_string() &&
        IsCode(code->get_ref<const std::string&>()))
      return code->get<std::string>();
  for (const Phrase& p : kPhrases)
    if (message.find(p.said) != message.npos)
      return std::string(p.kind);
  return "refused";
}

fs::path TallyFile(const fs::path& stateDir) {
  return stateDir / "refusals.tsv";
}

void KeepTally(const fs::path& stateDir, size_t foldAt) {
  Tally& t = TheTally();
  std::lock_guard<std::mutex> lock(t.lock);
  t.file = TallyFile(stateDir);
  t.foldAt = foldAt;
  t.pending.clear();
}

void Note(std::string_view method, const nlohmann::json& diagnostic,
          std::string_view message) noexcept {
  try {
    const std::string kind = KindOf(diagnostic, message);
    LOG_INFO("rpc refused: {} {}", method, kind);
    Tally& t = TheTally();
    std::lock_guard<std::mutex> lock(t.lock);
    if (!t.file)
      return;
    // Bounded while the file cannot be written: what is known goes on being
    // counted, a new pair is not.
    constexpr size_t kMaxPending = 1024;
    const Key key{Today(), std::string(method), kind};
    if (t.pending.size() >= kMaxPending && !t.pending.contains(key))
      return;
    t.pending[key]++;
    Write(t);
  } catch (...) { // NOLINT: a count is never a reason for a call to fail
  }
}

void Flush() noexcept {
  try {
    Tally& t = TheTally();
    std::lock_guard<std::mutex> lock(t.lock);
    Write(t);
  } catch (...) { // NOLINT: as Note
  }
}

} // namespace remote::refusals
