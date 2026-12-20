// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <span>
#include <string>
#include <string_view>
#include <vector>

// describe {query}'s ranking (docs/scripting/rpc.md#describe): which methods
// and feature types a few words of a question are about, best first. A pure
// function over rows, so a test can plant one; SurfaceRows() is the app's
// own -- every MethodDoc row and every feature type.
namespace remote::find {

// One thing a query can find: a method, or a feature type (made with
// add_feature).
struct Row {
  std::string name; // the method, or the feature type ("Chamfer")
  bool featureType = false;
  std::string area;              // a method's area of the index; "" for a type
  std::string doc;               // a method's prose; "" for a type
  std::vector<std::string> keys; // its parameter keys, or the type's fields
};

struct Hit {
  size_t row; // index into the rows ranked
  double score;
};

struct Ranking {
  std::vector<Hit> hits; // best first, at most `limit`
  size_t total = 0;      // every row that matched at all
};

// The rows that match any word of `query`, best first. Per word: 4 for a
// word of the name (3 for a prefix of one, from four letters, so "fea" is
// not "feature"), 2 for one of the first sentence, 1 for a parameter key
// or the area, 0.5 for one in the rest of the doc; the exact name adds
// 100. Ties go to the shorter name, then the alphabet, so the order never
// changes between runs.
Ranking Rank(std::string_view query, std::span<const Row> rows, size_t limit);

// `text` as the ranking reads it: split on anything not a letter or digit,
// lower-cased, a trailing plural `s` dropped, stop words left out.
std::vector<std::string> Words(std::string_view text);

// A word a person asks with and the word the docs use for it
// (center -> centre, bolt -> fastener). The query word matches either.
struct Spelling {
  const char* asked;
  const char* written;
};
std::span<const Spelling> Spellings();

// Every method row of AllMethodTables() and every feature type, in
// describe's order.
const std::vector<Row>& SurfaceRows();

} // namespace remote::find
