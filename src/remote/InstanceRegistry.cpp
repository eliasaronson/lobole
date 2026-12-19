// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/InstanceRegistry.h"

#include "common/Logger.h"
#include "core/io/Autosaver.h"

#include <nlohmann/json.hpp>

#include <limits>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string_view>

#ifndef _WIN32
#include <csignal>
#include <unistd.h>
#else
#include <windows.h>
#endif

namespace fs = std::filesystem;
using nlohmann::json;

namespace remote {

int CurrentPid() {
#ifndef _WIN32
  return static_cast<int>(::getpid());
#else
  return static_cast<int>(::GetCurrentProcessId());
#endif
}

namespace {

// Is that process still there? The only honest liveness test for a file left
// behind by a crash. A pid we cannot signal (another user's) counts as alive:
// refusing to attach is better than deleting someone else's announcement.
bool ProcessAlive(int pid) {
  if (pid <= 0)
    return false;
#ifndef _WIN32
  if (::kill(pid, 0) == 0)
    return true;
  return errno == EPERM;
#else
  HANDLE h = ::OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE,
                           static_cast<DWORD>(pid));
  if (h == nullptr)
    return false;
  DWORD code = 0;
  const bool alive = ::GetExitCodeProcess(h, &code) && code == STILL_ACTIVE;
  ::CloseHandle(h);
  return alive;
#endif
}

fs::path FileFor(uint16_t port) {
  return fs::path(InstancesDir()) / (std::to_string(port) + ".json");
}

int64_t NowSeconds() {
  return std::chrono::duration_cast<std::chrono::seconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

// The machine-wide claim (docs/scripting/README.md#the-instance-registry):
// /tmp/lobole-ports-<uid>/<port>, holding the pid. Never under
// XDG_STATE_HOME, which an agent's scratch instance points elsewhere and
// tools/scratch_port.py then cannot see, and never under TMPDIR, which a
// nix-shell moves per shell. LOBOLE_PORT_CLAIMS_DIR moves it for a test
// (tools/scratch_port.py reads the same). Not on Windows, where no tool
// reads it.
fs::path ClaimFor(uint16_t port) {
#ifndef _WIN32
  if (const char* dir = std::getenv("LOBOLE_PORT_CLAIMS_DIR");
      dir != nullptr && *dir != '\0')
    return fs::path(dir) / std::to_string(port);
  return fs::path("/tmp") / ("lobole-ports-" + std::to_string(::getuid())) /
         std::to_string(port);
#else
  (void)port;
  return {};
#endif
}

void WriteClaim(uint16_t port) {
  const fs::path claim = ClaimFor(port);
  if (claim.empty())
    return;
  std::error_code ec;
  fs::create_directories(claim.parent_path(), ec);
  const fs::path tmp = claim.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    out << CurrentPid() << "\n";
    if (!out)
      return;
  }
  fs::rename(tmp, claim, ec);
}

} // namespace

std::string InstancesDir() {
  return (fs::path(Autosaver::StateDir()) / "instances").string();
}

bool AnnounceInstance(uint16_t port, const std::string& mode) {
  // First, and whatever the registry below does: an instance whose state
  // dir is unwritable still holds its port.
  WriteClaim(port);
  try {
    fs::create_directories(InstancesDir());
    // Sweep first: this process may be reusing a port whose previous owner
    // crashed, and a stale file for a dead pid helps nobody.
    LiveInstances();

    json j{{"app", "lobole"},
           {"pid", CurrentPid()},
           {"port", port},
           {"mode", mode},
           {"started", NowSeconds()}};
    // Who started it (tools/headless-preview.sh records the worktree). No
    // owner means nobody's tree did: a human's instance, which an agent
    // reads from and never mutates or stops.
    if (const char* owner = std::getenv("LOBOLE_INSTANCE_OWNER");
        owner != nullptr && *owner != '\0')
      j["owner"] = owner;
    const fs::path target = FileFor(port);
    const fs::path tmp = target.string() + ".tmp";
    {
      std::ofstream out(tmp, std::ios::trunc);
      out << j.dump(2) << "\n";
      if (!out)
        return false;
    }
    fs::rename(tmp, target);
    return true;
  } catch (const std::exception& e) {
    // Discovery is a convenience; losing it must not cost the remote
    // interface, which is the actual product.
    LOG_INFO("Could not announce this instance ({}): {}", port, e.what());
    return false;
  }
}

void WithdrawInstance(uint16_t port) {
  std::error_code ec;
  fs::remove(FileFor(port), ec);
  // The claim only if it is still ours: a later instance on the port wrote
  // its own.
  const fs::path claim = ClaimFor(port);
  if (claim.empty())
    return;
  std::ifstream in(claim);
  int pid = 0;
  if (in >> pid && pid == CurrentPid()) {
    in.close();
    fs::remove(claim, ec);
  }
}

std::string PortClaimFile(uint16_t port) { return ClaimFor(port).string(); }

std::vector<InstanceInfo> LiveInstances() {
  std::vector<InstanceInfo> live;
  std::error_code ec;
  const fs::path dir(InstancesDir());
  if (!fs::exists(dir, ec))
    return live;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (entry.path().extension() != ".json")
      continue;
    InstanceInfo info;
    try {
      std::ifstream in(entry.path());
      const json j = json::parse(in);
      // Each field the type and the range it is written in, or the entry
      // announces nothing: a pid of 1.5 read as 1 (init, alive forever), a
      // pid of 0 or -1 asks kill() about a whole process group and answers
      // alive, and a port of 65537 wrapped to 1.
      const auto whole = [&](const char* key, int64_t lo, int64_t hi) {
        const auto it = j.find(key);
        if (it == j.end() || !it->is_number_integer() ||
            (it->is_number_unsigned() &&
             it->get<uint64_t>() > static_cast<uint64_t>(hi)) ||
            it->get<int64_t>() < lo || it->get<int64_t>() > hi)
          throw std::runtime_error(std::string(key) + " is not a " +
                                   "whole number in range");
        return it->get<int64_t>();
      };
      info.pid =
          static_cast<int>(whole("pid", 1, std::numeric_limits<int>::max()));
      info.port = static_cast<uint16_t>(whole("port", 1, 65535));
      info.mode = j.value("mode", std::string("headless"));
      // An instance an older build announced in its offscreen mode, which
      // is --headless now.
      if (info.mode == "offscreen")
        info.mode = "headless";
      if (auto it = j.find("owner"); it != j.end() && it->is_string())
        info.owner = it->get<std::string>();
      info.started =
          j.contains("started")
              ? whole("started", 0, std::numeric_limits<int64_t>::max())
              : 0;
    } catch (const std::exception&) {
      fs::remove(entry.path(), ec); // unparseable: it announces nothing
      continue;
    }
    if (info.port == 0 || !ProcessAlive(info.pid)) {
      fs::remove(entry.path(), ec);
      continue;
    }
    live.push_back(info);
  }
  std::sort(live.begin(), live.end(),
            [](const InstanceInfo& a, const InstanceInfo& b) {
              return a.started > b.started; // newest first
            });
  return live;
}

} // namespace remote
