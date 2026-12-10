// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the catalog RPCs answer (src/remote/RemoteCatalog.cpp). Result structs
// and their field lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// A catalog revision without its records (catalog::Summary).
struct CatalogSummary {
  std::string hash;
  std::string id;
  std::string license;
  int64_t record_count;
  bool resolved;
  std::string revision;
  std::string schema;
  std::string source;
  std::string storage;
  std::string units;
};
LOBOLE_RESULT(CatalogSummary, hash, id, license, record_count, resolved,
              revision, schema, source, storage, units)

struct CatalogList {
  std::vector<CatalogSummary> catalogs;
};
LOBOLE_RESULT(CatalogList, catalogs)

// A bearing record, mm (catalog::Normalize): the three sizes every record
// has, the seat limits it states, and the columns it did not recognise.
struct CatalogRecord {
  std::string designation;
  double bore_diameter;
  double outer_diameter;
  double width;
  std::optional<double> shaft_min;
  std::optional<double> shaft_max;
  std::optional<double> housing_min;
  std::optional<double> housing_max;
  std::optional<double> shoulder_min;
  std::optional<double> shoulder_max;
  std::optional<double> fillet_radius_max;
  std::optional<std::string> step_reference;
  std::vector<std::string> unsupported_fields;
};
LOBOLE_RESULT(CatalogRecord, designation, bore_diameter, outer_diameter, width,
              shaft_min, shaft_max, housing_min, housing_max, shoulder_min,
              shoulder_max, fillet_radius_max, step_reference,
              unsupported_fields)

// preview_catalog: the file read, and up to five of its records.
struct CatalogPreview : CatalogSummary {
  std::vector<CatalogRecord> sample;
};
LOBOLE_RESULT_EXTENDS(CatalogPreview, CatalogSummary, sample)

// import_catalog: the revision installed, and whether anything changed.
struct CatalogImported {
  CatalogSummary catalog;
  bool changed;
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(CatalogImported, catalog, changed, requirements)

// query_catalog: one record by designation, or a page of them and where the
// next page starts (null after the last).
struct CatalogQuery {
  CatalogSummary catalog;
  std::optional<CatalogRecord> record;
  std::optional<std::vector<CatalogRecord>> records;
  std::optional<remote::Nullable<size_t>> next_offset;
};
LOBOLE_RESULT(CatalogQuery, catalog, record, records, next_offset)

// One seat characteristic against the record's limits, mm.
struct CatalogSeatCheck {
  std::string characteristic;
  std::string units;
  std::string status;
  std::optional<std::string> reason;
  std::optional<double> maximum;
  std::optional<double> minimum;
  std::optional<double> observed;
};
LOBOLE_RESULT(CatalogSeatCheck, characteristic, units, status, reason, maximum,
              minimum, observed)

// catalog_requirements (catalog::SeatRequirements).
struct CatalogRequirements {
  CatalogSummary catalog;
  std::string designation;
  std::vector<CatalogSeatCheck> checks;
  std::string status;
  std::string evidence;
};
LOBOLE_RESULT(CatalogRequirements, catalog, designation, checks, status,
              evidence)

// export_catalog: the package written.
struct CatalogExport {
  std::string path;
  std::string mode;
  std::string hash;
};
LOBOLE_RESULT(CatalogExport, path, mode, hash)

} // namespace remote
