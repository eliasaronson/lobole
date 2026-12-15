// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The 3MF core writer (docs/interchange/README.md#exporting-3mf) and the
// print job built on it.

#include "core/io/PrintJob3mf.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <string>

namespace {

// FNV-1a: a fixed digest of an archive's bytes.
uint64_t Fnv1a(const std::string& s) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
}

printjob::Job FixtureJob() {
  printjob::Job job;
  job.bedMm = {256.0, 256.0};
  for (int k = 0; k < 3; k++) {
    printjob::Plate plate;
    plate.name = "plate <" + std::to_string(k + 1) + ">";
    for (int i = 0; i < 2; i++) {
      printjob::Object o;
      o.name = "piece & \"" + std::to_string(k) + "'" + std::to_string(i);
      const double s = 1.0 / 3.0 + k + 0.1 * i;
      o.vertices = {{0, 0, 0}, {10 * s, 0, 0}, {0, 10.25, 0}, {-0.5, 0, s}};
      o.triangles = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}};
      o.settings = {{"wall_loops", std::to_string(2 + i)},
                    {"sparse_infill_density", "15%"}};
      plate.objects.push_back(o);
    }
    job.plates.push_back(plate);
  }
  job.record = {{"name", "fixture <job>"}, {"plates", 3}};
  return job;
}

} // namespace

// The digests were taken from the print job's own writer before the 3MF core
// moved out of it (ThreeMf.cpp): the move changed no byte.
TEST_CASE("The print job's archive is the bytes it was before the split",
          "[print][threemf]") {
  printjob::Job job = FixtureJob();
  const std::string model = printjob::Archive(job);
  job.projectConfig =
      nlohmann::json{{"printer_settings_id", "Bambu Lab P1S 0.4 nozzle"},
                     {"layer_height", 0.2}};
  const std::string project = printjob::Archive(job);
  CHECK(model.size() == 2238u);
  CHECK(Fnv1a(model) == 0x16725f1725bb90a6ull);
  CHECK(project.size() == 2498u);
  CHECK(Fnv1a(project) == 0x5e9334d093968dbcull);
}
