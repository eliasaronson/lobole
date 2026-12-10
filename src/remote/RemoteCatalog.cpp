// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteCatalog.h"
#include "core/catalog/Catalog.h"
#include "remote/results/CatalogResults.h"
#include "ui/AppState.h"
#include "ui/CatalogActions.h"
#include <fstream>
namespace remote {
namespace {
const MethodDoc docs[] = {
    {"preview_catalog",
     "Read CSV/JSON bearing records without mutation. options: id, revision, "
     "source, license, units (mm|in), storage? (reference default|embedded), "
     "mapping? (canonical field to column). Returns metadata, hash and up to 5 "
     "sample records. Unknown fields are reported, not engineering rules. A "
     "record's bore_diameter, outer_diameter, width and seat limits "
     "(shaft_min/max, housing_min/max, shoulder_min/max, fillet_radius_max) "
     "are mm.",
     "path, options", NotInBatch, remote::Returns<CatalogPreview>()},
    {"import_catalog",
     "Install the exact previewed file as an immutable catalog revision. "
     "expected_hash comes from preview_catalog. Reference storage omits "
     "records from saves; embedded explicitly includes them. No geometry "
     "changes; undoable across tabs.",
     "path, options, expected_hash", NotInBatch,
     remote::Returns<CatalogImported>()},
    {"list_catalogs",
     "List project catalog revisions and resolution status, without private "
     "record data.",
     "", remote::NoFlags, remote::Returns<CatalogList>()},
    {"query_catalog",
     "Get a designation or a page (limit <=100) of records from a resolved "
     "catalog. Optional hash pins the expected content. Missing references "
     "must be resolved by importing matching data. A record's sizes and "
     "limits (bore_diameter, outer_diameter, width, shaft_min/max, "
     "housing_min/max, shoulder_min/max, fillet_radius_max) are mm; "
     "next_offset is a record index, null after the last page.",
     "catalog, revision, designation, hash, offset, limit", remote::NoFlags,
     remote::Returns<CatalogQuery>()},
    {"catalog_requirements",
     "Preview bearing-seat limits against explicit measurements in mm: "
     "shaft_diameter, housing_diameter, shoulder_diameter, fillet_radius. "
     "Missing limits/observations are unverified. Does not change geometry or "
     "select fits. hash pins the record revision. Each check's maximum, "
     "minimum and observed are mm.",
     "catalog, revision, designation, hash, measurements", remote::NoFlags,
     remote::Returns<CatalogRequirements>()},
    {"export_catalog",
     "Export a versioned catalog package as reference metadata or embedded "
     "data. mode is required. Embedded export is refused for reference-only "
     "imports. No files referenced by records are copied.",
     "catalog, revision, hash, path, mode", NotInBatch,
     remote::Returns<CatalogExport>()},
};
const catalog::Json kNoMeasurements = catalog::Json::object();
const catalog::Json& Entry(const ui::AppState& state, const RpcParams& p) {
  const auto& entry =
      catalog::Find(state.catalogs, p.at("catalog").get<std::string>(),
                    p.at("revision").get<std::string>());
  if (p.contains("hash") && p.at("hash") != entry.at("hash"))
    throw std::runtime_error("catalog handle is stale: content hash differs");
  return entry;
}
// catalog::Summary of an installed entry, as its struct: every stored field
// but the records, and whether they are here.
CatalogSummary SummaryOf(const catalog::Json& e) {
  CatalogSummary out;
  out.hash = e.at("hash").get<std::string>();
  out.id = e.at("id").get<std::string>();
  out.license = e.at("license").get<std::string>();
  out.record_count = e.at("record_count").get<int64_t>();
  out.resolved = e.contains("records");
  out.revision = e.at("revision").get<std::string>();
  out.schema = e.at("schema").get<std::string>();
  out.source = e.at("source").get<std::string>();
  out.storage = e.at("storage").get<std::string>();
  out.units = e.at("units").get<std::string>();
  return out;
}
// A record as catalog::Normalize writes it. Its keys are the normaliser's,
// so one this does not know is drift in our own code, said loudly rather
// than dropped.
CatalogRecord RecordOf(const catalog::Json& r) {
  CatalogRecord out;
  for (const auto& [key, v] : r.items()) {
    if (key == "designation")
      out.designation = v.get<std::string>();
    else if (key == "bore_diameter")
      out.bore_diameter = v.get<double>();
    else if (key == "outer_diameter")
      out.outer_diameter = v.get<double>();
    else if (key == "width")
      out.width = v.get<double>();
    else if (key == "shaft_min")
      out.shaft_min = v.get<double>();
    else if (key == "shaft_max")
      out.shaft_max = v.get<double>();
    else if (key == "housing_min")
      out.housing_min = v.get<double>();
    else if (key == "housing_max")
      out.housing_max = v.get<double>();
    else if (key == "shoulder_min")
      out.shoulder_min = v.get<double>();
    else if (key == "shoulder_max")
      out.shoulder_max = v.get<double>();
    else if (key == "fillet_radius_max")
      out.fillet_radius_max = v.get<double>();
    else if (key == "step_reference")
      out.step_reference = v.get<std::string>();
    else if (key == "unsupported_fields")
      out.unsupported_fields = v.get<std::vector<std::string>>();
    else
      throw std::logic_error("catalog record key '" + key +
                             "' has no field in CatalogRecord");
  }
  return out;
}
// catalog::SeatRequirements, as its struct.
CatalogRequirements RequirementsOf(const catalog::Json& j) {
  CatalogRequirements out{.catalog = SummaryOf(j.at("catalog")),
                          .designation = j.at("designation").get<std::string>(),
                          .checks = {},
                          .status = j.at("status").get<std::string>(),
                          .evidence = j.at("evidence").get<std::string>()};
  for (const auto& c : j.at("checks")) {
    CatalogSeatCheck k{.characteristic = c.at("characteristic"),
                       .units = c.at("units"),
                       .status = c.at("status")};
    if (c.contains("reason"))
      k.reason = c.at("reason").get<std::string>();
    if (c.contains("maximum"))
      k.maximum = c.at("maximum").get<double>();
    if (c.contains("minimum"))
      k.minimum = c.at("minimum").get<double>();
    if (c.contains("observed"))
      k.observed = c.at("observed").get<double>();
    out.checks.push_back(std::move(k));
  }
  return out;
}
} // namespace
std::span<const MethodDoc> CatalogMethodDocs() { return docs; }
std::optional<nlohmann::json> HandleCatalogRpc(ui::AppState& state,
                                               const std::string& m,
                                               const RpcParams& p) {
  using catalog::Json;
  if (m == "preview_catalog") {
    auto entry =
        catalog::ReadFile(p.at("path").get<std::string>(), p.at("options"));
    CatalogPreview result;
    static_cast<CatalogSummary&>(result) = SummaryOf(entry);
    for (size_t i = 0;
         i < std::min<size_t>(
                 5, entry.contains("records") ? entry.at("records").size() : 0);
         ++i)
      result.sample.push_back(RecordOf(entry.at("records")[i]));
    return remote::Answer(result);
  }
  if (m == "import_catalog") {
    auto entry =
        catalog::ReadFile(p.at("path").get<std::string>(), p.at("options"));
    if (p.at("expected_hash") != entry.at("hash"))
      throw std::runtime_error("catalog changed after preview; preview again");
    bool changed = ui::InstallCatalog(state, entry);
    CatalogImported out{
        .catalog = SummaryOf(catalog::Find(state.catalogs, entry.at("id"),
                                           entry.at("revision"))),
        .changed = changed,
        .requirements = {}};
    return remote::Answer(out);
  }
  if (m == "list_catalogs") {
    CatalogList list;
    for (const auto& e : state.catalogs)
      list.catalogs.push_back(SummaryOf(e));
    return remote::Answer(list);
  }
  if (m == "query_catalog") {
    const auto& e = Entry(state, p);
    CatalogQuery out{.catalog = SummaryOf(e)};
    if (p.contains("designation")) {
      out.record =
          RecordOf(catalog::Record(e, p.at("designation").get<std::string>()));
      return remote::Answer(out);
    }
    if (!e.contains("records"))
      throw std::runtime_error(
          "unresolved catalog: import matching data first");
    const int offset = p.value("offset", 0), limit = p.value("limit", 20);
    if (offset < 0 || limit < 1 || limit > 100)
      throw std::runtime_error("offset >=0 and limit 1..100 required");
    auto& records = out.records.emplace();
    const auto& rows = e.at("records");
    for (size_t i = static_cast<size_t>(offset);
         i < rows.size() && records.size() < static_cast<size_t>(limit); ++i)
      records.push_back(RecordOf(rows[i]));
    const size_t next = static_cast<size_t>(offset) + records.size();
    auto& nextOffset = out.next_offset.emplace();
    if (next < rows.size())
      nextOffset = next;
    return remote::Answer(out);
  }
  if (m == "catalog_requirements") {
    const auto& e = Entry(state, p);
    if (!p.contains("hash"))
      throw std::runtime_error(
          "hash is required for a pinned requirement preview");
    return remote::Answer(RequirementsOf(
        catalog::SeatRequirements(e, p.at("designation").get<std::string>(),
                                  p.value("measurements", kNoMeasurements))));
  }
  if (m == "export_catalog") {
    auto e = Entry(state, p);
    const auto mode = p.at("mode").get<std::string>();
    if (mode != "reference" && mode != "embedded")
      throw std::runtime_error("mode must be reference or embedded");
    if (mode == "embedded" &&
        (e.at("storage") != "embedded" || !e.contains("records")))
      throw std::runtime_error(
          "embedded export requires an explicitly embedded, resolved import");
    e["storage"] = mode;
    auto package = Json{{"format", "designer-catalog"},
                        {"version", 1},
                        {"catalogs", catalog::Serialize(Json::array({e}))}};
    const auto path = p.at("path").get<std::string>();
    std::ofstream out(path, std::ios::binary);
    out << package.dump(2) << '\n';
    if (!out)
      throw std::runtime_error("cannot write catalog package");
    return remote::Answer(CatalogExport{
        .path = path, .mode = mode, .hash = e.at("hash").get<std::string>()});
  }
  return std::nullopt;
}
} // namespace remote
