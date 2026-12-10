// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"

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

} // namespace remote
