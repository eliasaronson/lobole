// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemMemory.h"

#include "common/Logger.h"

#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>

namespace fem {

namespace {

constexpr size_t kKept = 64;

std::mutex& LedgerMutex() {
  static std::mutex m;
  return m;
}

std::deque<MemoryRefusal>& Ledger() {
  static std::deque<MemoryRefusal> d;
  return d;
}

std::function<void(const MemoryRefusal&)>& Hook() {
  static std::function<void(const MemoryRefusal&)> hook;
  return hook;
}

} // namespace

void SetMemoryRefusalHook(std::function<void(const MemoryRefusal&)> hook) {
  Hook() = std::move(hook);
}

nlohmann::json MemoryRefusalJson(const MemoryRefusal& r) {
  nlohmann::json j{{"stage", r.stage},
                   {"need_bytes", r.needBytes},
                   {"available_bytes", r.availableBytes},
                   {"machine", r.machine}};
  if (r.dofs > 0)
    j["dofs"] = r.dofs;
  if (r.elements > 0)
    j["elements"] = r.elements;
  return j;
}

std::string RefuseForMemory(MemoryRefusal r) {
  {
    std::lock_guard<std::mutex> lock(LedgerMutex());
    auto& d = Ledger();
    d.push_back(r);
    while (d.size() > kKept)
      d.pop_front();
  }
  // One line a reader can take apart without reading the sentence: the
  // python smokes skip on it when a refusal reached them some other way
  // than a refused call (a job's status, a requirement's result).
  LOG_INFO("fem memory refusal: {}", MemoryRefusalJson(r).dump());
  if (Hook())
    Hook()(r);
  return r.message;
}

std::string DeclineForMemory(const MemoryRefusal& r) {
  if (Hook())
    Hook()(r);
  return r.message;
}

std::optional<MemoryRefusal> MemoryRefusalIn(const std::string& error) {
  if (error.empty())
    return std::nullopt;
  std::lock_guard<std::mutex> lock(LedgerMutex());
  const auto& d = Ledger();
  for (auto it = d.rbegin(); it != d.rend(); ++it)
    if (!it->message.empty() && error.find(it->message) != std::string::npos)
      return *it;
  return std::nullopt;
}

uint64_t AvailableMemoryOverrideBytes() {
  const char* v = std::getenv("LOBOLE_AVAILABLE_MEMORY_MB");
  if (!v || !*v)
    return 0;
  char* end = nullptr;
  const double mb = std::strtod(v, &end);
  if (end == v || *end != '\0' || !(mb > 0.0)) {
    // Not a number of megabytes: said, once, rather than read as unset
    // without a word (a test that meant to force the guard would pass).
    static std::once_flag said;
    std::call_once(said, [&] {
      std::fprintf(stderr,
                   "LOBOLE_AVAILABLE_MEMORY_MB=%s is not a positive number of "
                   "megabytes; the machine's free memory is read instead\n",
                   v);
    });
    return 0;
  }
  const uint64_t bytes = static_cast<uint64_t>(mb * 1024.0 * 1024.0);
  return bytes > 0 ? bytes : 1;
}

void TraceMemoryEstimate(const char* stage, uint64_t dofs, uint64_t elements,
                         uint64_t needBytes) {
  static const bool on = [] {
    const char* v = std::getenv("LOBOLE_MEMORY_ESTIMATES");
    return v && std::string(v) == "1";
  }();
  if (on)
    std::fprintf(stderr,
                 "fem memory estimate: %s %llu DOF %llu elements %.4f GB\n",
                 stage, static_cast<unsigned long long>(dofs),
                 static_cast<unsigned long long>(elements), needBytes / 1e9);
}

} // namespace fem
