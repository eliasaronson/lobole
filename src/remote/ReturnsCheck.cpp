// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/ReturnsCheck.h"

#include "common/Logger.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteServerInternal.h"
#include "remote/RpcContract.h"

#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>

using json = nlohmann::json;

namespace remote::returns {

namespace {

bool EnvOn(const char* name) {
  const char* v = std::getenv(name);
  return v != nullptr && std::string(v) == "1";
}

const std::string& LogDir() {
  static const std::string dir = [] {
    const char* v = std::getenv("LOBOLE_RETURNS_LOG");
    return std::string(v != nullptr ? v : "");
  }();
  return dir;
}

// Every typed row's schema, built once. A malformed row throws here naming
// itself; test_rpc_contract parses every row, so a test fails first.
const std::map<std::string, json>& Schemas() {
  static const std::map<std::string, json> schemas = [] {
    std::map<std::string, json> out;
    for (const auto& table : AllMethodTables())
      for (const remote::MethodDoc& d : table) {
        if (d.returns.Empty())
          continue;
        // A struct-backed row's text is its struct's (remote/RpcResult.h),
        // so the check reads what the handler is compiled against.
        try {
          if (auto c = remote::contract::ParseResultColumn(d.returns.Text()))
            out[d.name] = remote::contract::ResultSchema(*c);
        } catch (const std::invalid_argument& e) {
          throw std::logic_error(std::string("MethodDoc row '") + d.name +
                                 "' returns: " + e.what());
        }
      }
    return out;
  }();
  return schemas;
}

// A batch's call: the batch strips its `regen` and `digest` and answers
// them once, for the whole, so they are not required of the call.
const json* BatchSchemaOf(const std::string& method) {
  static std::map<std::string, json> schemas;
  if (const auto it = schemas.find(method); it != schemas.end())
    return &it->second;
  const json* plain = ReturnsSchemaOf(method);
  if (plain == nullptr)
    return nullptr;
  json s = *plain;
  json required = json::array();
  for (const json& k : s.value("required", json::array()))
    if (k != "regen" && k != "digest")
      required.push_back(k);
  s["required"] = std::move(required);
  return &schemas.emplace(method, std::move(s)).first->second;
}

std::string Shown(const json& v) {
  std::string s = v.dump();
  return s.size() > 80 ? s.substr(0, 77) + "..." : s;
}

// --- the log ---------------------------------------------------------------

constexpr int kMaxDepth = 8;
constexpr size_t kMaxElements = 32; // of an array, per answer
constexpr size_t kMapKeys = 256;    // an object this wide is a map
constexpr size_t kMaxPaths = 4000;  // per method
constexpr size_t kMaxDrifts = 20;   // distinct, per method

struct PathLog {
  uint64_t seen = 0;
  std::set<std::string> types;
};
struct DriftLog {
  std::string code, message;
  uint64_t count = 0;
};
struct MethodLog {
  uint64_t answers = 0, checked = 0, inBatch = 0;
  bool typed = false;
  std::map<std::string, uint64_t> objects;
  std::map<std::string, PathLog> paths;
  std::map<std::string, DriftLog> drifts; // by path
};

struct Log {
  std::mutex mutex;
  std::map<std::string, MethodLog> methods;
  bool fresh = false; // a method, a path or a type not written yet
  bool dirty = false; // counts not written yet
  std::chrono::steady_clock::time_point written;
};

Log& TheLog() {
  static Log log;
  return log;
}

const char* TypeName(const json& v) {
  switch (v.type()) {
  case json::value_t::number_integer:
  case json::value_t::number_unsigned:
    return "int";
  case json::value_t::number_float:
    return "number";
  case json::value_t::boolean:
    return "bool";
  case json::value_t::string:
    return "string";
  case json::value_t::null:
    return "null";
  case json::value_t::object:
    return "object";
  case json::value_t::array:
    return "array";
  default:
    return "any";
  }
}

void Note(Log& log, MethodLog& m, const std::string& path, const json& v) {
  auto it = m.paths.find(path);
  if (it == m.paths.end()) {
    if (m.paths.size() >= kMaxPaths)
      return;
    it = m.paths.emplace(path, PathLog{}).first;
    log.fresh = true;
  }
  it->second.seen++;
  if (it->second.types.insert(TypeName(v)).second)
    log.fresh = true;
}

void Walk(Log& log, MethodLog& m, const json& v, const std::string& path,
          int depth) {
  if (depth > kMaxDepth)
    return;
  if (v.is_object()) {
    if (v.size() > kMapKeys)
      return; // keyed by data (a name, an id), not a shape
    if (m.objects[path]++ == 0)
      log.fresh = true;
    for (auto it = v.begin(); it != v.end(); ++it) {
      const std::string child = path.empty() ? it.key() : path + "." + it.key();
      Note(log, m, child, it.value());
      Walk(log, m, it.value(), child, depth + 1);
    }
  } else if (v.is_array()) {
    const std::string child = path + "[]";
    for (size_t i = 0; i < v.size() && i < kMaxElements; i++) {
      Note(log, m, child, v[i]);
      Walk(log, m, v[i], child, depth + 1);
    }
  }
}

json LogJson(const Log& log) {
  json methods = json::object();
  for (const auto& [name, m] : log.methods) {
    json paths = json::object();
    for (const auto& [p, pl] : m.paths)
      paths[p] = {{"seen", pl.seen}, {"types", pl.types}};
    json drifts = json::array();
    for (const auto& [p, d] : m.drifts)
      drifts.push_back({{"path", p},
                        {"code", d.code},
                        {"message", d.message},
                        {"count", d.count}});
    methods[name] = {{"answers", m.answers},       {"checked", m.checked},
                     {"in_batch", m.inBatch},      {"typed", m.typed},
                     {"objects", m.objects},       {"paths", std::move(paths)},
                     {"drifts", std::move(drifts)}};
  }
  return {{"pid", static_cast<long>(getpid())}, {"methods", methods}};
}

// Under log.mutex.
void Write(Log& log) {
  namespace fs = std::filesystem;
  log.fresh = log.dirty = false;
  log.written = std::chrono::steady_clock::now();
  std::error_code ec;
  fs::create_directories(LogDir(), ec);
  const fs::path file =
      fs::path(LogDir()) / ("returns-" + std::to_string(getpid()) + ".json");
  const fs::path tmp = file.string() + ".tmp";
  {
    std::ofstream out(tmp);
    if (!out) {
      LOG_WARN("LOBOLE_RETURNS_LOG: cannot write {}", tmp.string());
      return;
    }
    out << LogJson(log).dump();
  }
  fs::rename(tmp, file, ec);
}

void Record(const std::string& method, const json& answer, bool typed,
            bool inBatch, const remote::ContractError* drift) {
  Log& log = TheLog();
  std::lock_guard<std::mutex> lock(log.mutex);
  static const bool registered = [] {
    std::atexit(FlushLog);
    return true;
  }();
  (void)registered;
  auto [it, added] = log.methods.try_emplace(method);
  MethodLog& m = it->second;
  log.fresh |= added;
  m.typed = typed;
  m.answers++;
  if (typed)
    m.checked++;
  if (inBatch)
    m.inBatch++;
  Walk(log, m, answer, "", 0);
  if (drift != nullptr) {
    const std::string path = drift->diagnostic.value("path", "");
    auto d = m.drifts.find(path);
    if (d == m.drifts.end() && m.drifts.size() < kMaxDrifts) {
      d = m.drifts
              .emplace(path, DriftLog{drift->diagnostic.value("violation", ""),
                                      drift->what(), 0})
              .first;
      log.fresh = true;
    }
    if (d != m.drifts.end())
      d->second.count++;
  }
  log.dirty = true;
  if (log.fresh ||
      std::chrono::steady_clock::now() - log.written > std::chrono::seconds(1))
    Write(log);
}

// The returns_contract refusal for the validator's own (which speaks of
// params, since it was written for requests).
remote::ContractError Drift(const std::string& method,
                            const remote::ContractError& e, bool inBatch) {
  const json& d = e.diagnostic;
  const std::string code = d.value("code", "");
  const std::string path = d.value("path", "/result");
  json expected = d.value("expected", json());
  const json observed = d.value("observed", json());
  std::string detail;
  if (code == "unknown_argument") {
    detail = "it carries '" + path + "', which the row does not declare";
    expected = json::array();
    for (const json& k : d.value("accepted", json::array()))
      if (k != "links_updated") // the dispatcher's, on any answer
        expected.push_back(k);
    if (!expected.empty())
      detail += " (it declares: " + Shown(expected) + ")";
  } else if (code == "missing_argument") {
    detail = "it lacks '" + path + "', which the row requires (" +
             DescribeSchema(expected) + ")";
  } else {
    detail = "'" + path + "' is " + Shown(observed) + " where the row says " +
             DescribeSchema(expected);
  }
  remote::ContractError out(
      method, "returns_contract", path, expected, observed,
      method + ": the answer breaks its row's returns: " + detail + "." +
          (inBatch ? "" : " The call ran.") +
          " This is the server's own check of what it answers "
          "(LOBOLE_STRICT_RETURNS): the method's MethodDoc row or its "
          "handler is wrong");
  out.diagnostic["violation"] = code;
  return out;
}

// The answer as RemoteServer::Send writes it: a missed expectation's
// sentences travel beside the result, not in it
// (docs/scripting/rpc.md#expect). A batch's call keeps them in its entry.
// `copy` holds the trimmed answer when one is needed.
const json& AsSent(const json& answer, bool inBatch, json& copy) {
  if (inBatch)
    return answer;
  if (answer.contains("expect_failed")) {
    copy = answer;
    copy.erase("expect_failed");
    return copy;
  }
  if (answer.contains("expect") && answer["expect"].is_object() &&
      answer["expect"].contains("expect_failed")) {
    copy = answer;
    copy["expect"].erase("expect_failed");
    return copy;
  }
  return answer;
}

} // namespace

bool Strict() {
  static const bool on = EnvOn("LOBOLE_STRICT_RETURNS");
  return on;
}

bool Logging() {
  static const bool on = !LogDir().empty();
  return on;
}

const json* ReturnsSchemaOf(const std::string& method) {
  const auto& schemas = Schemas();
  const auto it = schemas.find(method);
  return it == schemas.end() ? nullptr : &it->second;
}

std::optional<remote::ContractError> Check(const std::string& method,
                                           const json& answer, bool inBatch) {
  if (!Active())
    return std::nullopt;
  const json* schema =
      inBatch ? BatchSchemaOf(method) : ReturnsSchemaOf(method);
  std::optional<remote::ContractError> drift;
  if (schema != nullptr) {
    if (!answer.is_object()) {
      drift = remote::ContractError(
          method, "returns_contract", "/result", json{{"type", "object"}},
          answer,
          method + ": the answer breaks its row's returns: it is " +
              Shown(answer) + ", not an object");
      drift->diagnostic["violation"] = "invalid_argument";
    } else {
      try {
        json copy;
        remote::ValidateInspectionValue(*schema, AsSent(answer, inBatch, copy),
                                        method, "/result");
      } catch (const remote::ContractError& e) {
        drift = Drift(method, e, inBatch);
      }
    }
  }
  if (Logging())
    Record(method, answer, schema != nullptr, inBatch,
           drift ? &*drift : nullptr);
  if (drift && Strict()) {
    LOG_WARN("{}", drift->what());
    return drift;
  }
  return std::nullopt;
}

void FlushLog() {
  if (!Logging())
    return;
  Log& log = TheLog();
  std::lock_guard<std::mutex> lock(log.mutex);
  if (log.fresh || log.dirty)
    Write(log);
}

} // namespace remote::returns
