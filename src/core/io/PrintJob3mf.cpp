// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/PrintJob3mf.h"

#include "core/io/ThreeMf.h"

#include <algorithm>
#include <cmath>

namespace printjob {

namespace {

using threemf::Escape;

constexpr const char* kBambuNs = "http://schemas.bambulab.com/package/2021";
// The Bambu Studio this format was measured against; the project form says
// it so Bambu reads its plates and config.
constexpr const char* kBambuApplication = "BambuStudio-02.08.00.50";

// The core model: one object per piece, numbered plate by plate, each
// placed at its plate's origin in Bambu's grid.
threemf::Model CoreModel(const Job& job) {
  threemf::Model m;
  m.namespaces.emplace_back("BambuStudio", kBambuNs);
  if (job.projectConfig) {
    m.metadata.emplace_back("Application", kBambuApplication);
    m.metadata.emplace_back("BambuStudio:3mfVersion", "1");
  }
  m.metadata.emplace_back("Title",
                          job.record.value("name", std::string("print job")));
  const int n = static_cast<int>(job.plates.size());
  for (int k = 0; k < n; k++) {
    const glm::dvec2 at = PlateOrigin(k, n, job.bedMm);
    for (const Object& o : job.plates[k].objects) {
      threemf::Object obj;
      obj.name = o.name;
      obj.vertices = o.vertices;
      obj.triangles = o.triangles;
      threemf::Item item;
      item.object = m.objects.size();
      item.transform[3] = glm::dvec4(at.x, at.y, 0.0, 1.0);
      item.printableAttribute = true;
      m.objects.push_back(std::move(obj));
      m.items.push_back(std::move(item));
    }
  }
  return m;
}

std::string ModelSettingsXml(const Job& job) {
  std::string x = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<config>\n";
  const auto meta = [&](const std::string& indent, const std::string& key,
                        const std::string& value) {
    x += indent + "<metadata key=\"" + Escape(key) + "\" value=\"" +
         Escape(value) + "\"/>\n";
  };
  int id = 0;
  for (const Plate& plate : job.plates)
    for (const Object& o : plate.objects) {
      ++id;
      x += "  <object id=\"" + std::to_string(id) + "\">\n";
      meta("    ", "name", o.name);
      meta("    ", "extruder", "1");
      for (const auto& [k, v] : o.settings)
        meta("    ", k, v);
      x += "    <part id=\"" + std::to_string(id) +
           "\" subtype=\"normal_part\">\n";
      meta("      ", "name", o.name);
      meta("      ", "matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1");
      x += "    </part>\n  </object>\n";
    }
  id = 0;
  for (size_t k = 0; k < job.plates.size(); k++) {
    x += "  <plate>\n";
    meta("    ", "plater_id", std::to_string(k + 1));
    meta("    ", "plater_name", job.plates[k].name);
    meta("    ", "locked", "false");
    for (size_t i = 0; i < job.plates[k].objects.size(); i++) {
      ++id;
      x += "    <model_instance>\n";
      meta("      ", "object_id", std::to_string(id));
      meta("      ", "instance_id", "0");
      // The label the G-code carries the object under.
      meta("      ", "identify_id", std::to_string(100 + id));
      x += "    </model_instance>\n";
    }
    x += "  </plate>\n";
  }
  x += "</config>\n";
  return x;
}

} // namespace

glm::dvec2 PlateOrigin(int index, int count, const glm::dvec2& bedMm) {
  // Bambu Studio's PartPlateList: sqrt(n) columns, one more when it
  // rounds down; each plate a bed and a fifth on from the last, rows going
  // toward -y.
  const double root = std::sqrt(static_cast<double>(std::max(count, 1)));
  const double rounded = std::round(root);
  const int cols = static_cast<int>(root > rounded ? rounded + 1 : rounded);
  const int col = index % std::max(cols, 1), row = index / std::max(cols, 1);
  constexpr double kGap = 1.0 / 5.0;
  // (+ 0.0: the first row is at 0, not -0, which a transform would print.)
  return {col * bedMm.x * (1.0 + kGap), -row * bedMm.y * (1.0 + kGap) + 0.0};
}

std::vector<std::pair<std::string, std::string>> Entries(const Job& job) {
  std::vector<std::pair<std::string, std::string>> e =
      threemf::CoreEntries(CoreModel(job));
  e.emplace_back("Metadata/model_settings.config", ModelSettingsXml(job));
  if (job.projectConfig)
    e.emplace_back("Metadata/project_settings.config",
                   job.projectConfig->dump(4) + "\n");
  e.emplace_back("Metadata/lobole_job.json", job.record.dump(2) + "\n");
  return e;
}

std::string Archive(const Job& job) { return threemf::Zip(Entries(job)); }

std::string MissingProjectKeys(const nlohmann::json& config) {
  if (!config.is_object())
    return "a project config is a JSON object";
  // What Bambu Studio's CLI will not load a project without (measured:
  // drop any one and it crashes), plus what the job checks it against.
  static const char* const kKeys[] = {
      "printer_settings_id", "print_settings_id", "filament_settings_id",
      "nozzle_diameter",     "printable_height",  "printable_area",
      "filament_type",       "layer_height"};
  std::string missing;
  for (const char* k : kKeys)
    if (!config.contains(k))
      missing += (missing.empty() ? "" : ", ") + std::string(k);
  return missing;
}

} // namespace printjob
