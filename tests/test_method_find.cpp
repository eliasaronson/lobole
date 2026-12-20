// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>

#include "remote/MethodFind.h"

#include <algorithm>
#include <string>
#include <vector>

// describe {query}'s ranking (docs/scripting/rpc.md#describe): the questions
// an agent asks, and the row each must find near the top of the app's own
// surface.

namespace find = remote::find;

namespace {

std::vector<std::string> Top(const std::string& query, size_t n) {
  const auto& rows = find::SurfaceRows();
  std::vector<std::string> out;
  for (const find::Hit& h : find::Rank(query, rows, n).hits)
    out.push_back(rows[h.row].name);
  return out;
}

std::string Joined(const std::vector<std::string>& names) {
  std::string out;
  for (const std::string& n : names)
    out += (out.empty() ? "" : ", ") + n;
  return out;
}

} // namespace

TEST_CASE("describe query finds what each question is about", "[rpc]") {
  struct Case {
    const char* query;
    const char* expected;
    bool first;
  };
  const Case cases[] = {
      {"section", "section", true},
      {"mate", "add_mate", false},
      {"center of mass", "mass_properties", false},
      {"bolt", "add_fastener", false},
      {"cross section area", "section", false},
      {"rename variable", "rename_variable", true},
      {"chamfer", "Chamfer", false},
      {"gear", "add_relation", false},
      {"export pdf", "export_drawing", false},
      {"explode", "auto_explode", false},
  };
  for (const Case& c : cases) {
    const std::vector<std::string> top = Top(c.query, 3);
    INFO("query '" << c.query << "' answered " << Joined(top));
    REQUIRE(!top.empty());
    if (c.first)
      CHECK(top.front() == c.expected);
    else
      CHECK(std::find(top.begin(), top.end(), c.expected) != top.end());
  }
}

TEST_CASE("describe query: a word is a word, not a substring", "[rpc]") {
  // `mate` once answered estimate, material and automate before the mates.
  const auto& rows = find::SurfaceRows();
  const find::Ranking r = find::Rank("mate", rows, 25);
  size_t lastMate = 0, firstOther = r.hits.size();
  for (size_t i = 0; i < r.hits.size(); i++) {
    const std::string& name = rows[r.hits[i].row].name;
    if (name.ends_with("_mate") || name.ends_with("_mates"))
      lastMate = i;
    if (name.find("estimate") != std::string::npos ||
        name.find("material") != std::string::npos)
      firstOther = std::min(firstOther, i);
  }
  INFO(Joined(Top("mate", 25)));
  CHECK(lastMate < firstOther);
}

TEST_CASE("describe query: deterministic, limited, counted", "[rpc]") {
  const auto& rows = find::SurfaceRows();
  const find::Ranking a = find::Rank("fillet edge radius", rows, 8);
  const find::Ranking b = find::Rank("fillet edge radius", rows, 8);
  REQUIRE(a.hits.size() == 8);
  CHECK(a.total > 8);
  for (size_t i = 0; i < a.hits.size(); i++) {
    CHECK(a.hits[i].row == b.hits[i].row);
    if (i > 0)
      CHECK(a.hits[i - 1].score >= a.hits[i].score);
  }
  const find::Ranking one = find::Rank("fillet edge radius", rows, 1);
  REQUIRE(one.hits.size() == 1);
  CHECK(one.hits[0].row == a.hits[0].row);
  CHECK(one.total == a.total);
  const find::Ranking none = find::Rank("zzqx", rows, 8);
  CHECK(none.hits.empty());
  CHECK(none.total == 0);
  // Stop words alone ask nothing.
  CHECK(find::Rank("of the", rows, 8).total == 0);
}

TEST_CASE("describe query: a planted row named after the query ranks first",
          "[rpc]") {
  std::vector<find::Row> rows = find::SurfaceRows();
  rows.push_back({"frobnicate_widget",
                  false,
                  "modeling",
                  "Frobnicates a widget.",
                  {"widget"}});
  const find::Ranking r = find::Rank("frobnicate widget", rows, 8);
  REQUIRE(!r.hits.empty());
  CHECK(rows[r.hits[0].row].name == "frobnicate_widget");
  // And named after an existing method's words, the exact name wins.
  rows.push_back({"mass", false, "measure", "Planted.", {}});
  const find::Ranking m = find::Rank("mass", rows, 8);
  CHECK(rows[m.hits[0].row].name == "mass");
}

TEST_CASE("describe query: words are split, plural and case ignored", "[rpc]") {
  CHECK(find::Words("Center-of-MASS, mates") ==
        std::vector<std::string>{"center", "mass", "mate"});
}

TEST_CASE("describe query: every spelling points at a word some row uses",
          "[rpc]") {
  const auto& rows = find::SurfaceRows();
  for (const find::Spelling& s : find::Spellings()) {
    INFO(s.asked << " -> " << s.written);
    bool found = false;
    for (const find::Row& row : rows) {
      std::vector<std::string> words = find::Words(row.name);
      for (const std::string& w : find::Words(row.doc))
        words.push_back(w);
      if (std::find(words.begin(), words.end(), s.written) != words.end()) {
        found = true;
        break;
      }
    }
    CHECK(found);
    // Written as the ranking reads a word, or it could never match.
    CHECK(find::Words(s.written) == std::vector<std::string>{s.written});
    CHECK(find::Words(s.asked) == std::vector<std::string>{s.asked});
  }
}
