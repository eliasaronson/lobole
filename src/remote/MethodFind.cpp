// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/MethodFind.h"

#include "core/io/Serialization.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteServerInternal.h"
#include "remote/RpcContract.h"

#include <algorithm>
#include <cctype>
#include <set>

namespace remote::find {

namespace {

bool IsWordChar(char c) {
  return std::isalnum(static_cast<unsigned char>(c)) != 0;
}

char Lower(char c) {
  return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
}

// A word as both sides are compared: "mates" and "mate" are one word, and
// "mass" stays itself.
std::string Normalize(std::string w) {
  for (char& c : w)
    c = Lower(c);
  if (w.size() > 3 && w.back() == 's' && w[w.size() - 2] != 's')
    w.pop_back();
  return w;
}

bool IsStopWord(std::string_view w) {
  static const std::set<std::string_view> kStop = {
      "a",  "an", "the", "of", "to", "and", "or",   "in",   "on", "for",
      "by", "is", "it",  "at", "as", "be",  "with", "from", "its"};
  return kStop.contains(w);
}

// A name's words: snake_case and CamelCase both split ("BaseFlange" is
// base, flange), and the whole name too ("baseflange").
std::vector<std::string> NameWords(std::string_view name) {
  std::vector<std::string> out;
  std::string word;
  const auto flush = [&] {
    if (!word.empty())
      out.push_back(Normalize(word));
    word.clear();
  };
  for (size_t i = 0; i < name.size(); i++) {
    const char c = name[i];
    if (!IsWordChar(c)) {
      flush();
      continue;
    }
    if (std::isupper(static_cast<unsigned char>(c)) && i > 0 &&
        std::islower(static_cast<unsigned char>(name[i - 1])))
      flush();
    word += c;
  }
  flush();
  std::string whole;
  for (const char c : name)
    if (IsWordChar(c))
      whole += c;
  whole = Normalize(whole);
  if (std::find(out.begin(), out.end(), whole) == out.end())
    out.push_back(whole);
  return out;
}

// A doc's first sentence and the rest, split where describe's index cuts
// it: at the first . ! or ? followed by a space or the end.
std::pair<std::string_view, std::string_view>
SplitFirstSentence(std::string_view doc) {
  for (size_t i = 0; i < doc.size(); i++)
    if ((doc[i] == '.' || doc[i] == '!' || doc[i] == '?') &&
        (i + 1 == doc.size() ||
         std::isspace(static_cast<unsigned char>(doc[i + 1]))))
      return {doc.substr(0, i + 1), doc.substr(i + 1)};
  return {doc, {}};
}

std::string ExactKey(std::string_view text, bool dropSeparators) {
  std::string out;
  for (const char c : text) {
    if (IsWordChar(c))
      out += Lower(c);
    else if (!dropSeparators && !out.empty() && out.back() != '_')
      out += '_';
  }
  while (!out.empty() && out.back() == '_')
    out.pop_back();
  return out;
}

using WordSet = std::set<std::string, std::less<>>;

WordSet ToSet(const std::vector<std::string>& words) {
  return WordSet(words.begin(), words.end());
}

} // namespace

std::vector<std::string> Words(std::string_view text) {
  std::vector<std::string> out;
  std::string word;
  const auto flush = [&] {
    if (!word.empty()) {
      std::string w = Normalize(word);
      if (!IsStopWord(w))
        out.push_back(std::move(w));
    }
    word.clear();
  };
  for (const char c : text) {
    if (IsWordChar(c))
      word += c;
    else
      flush();
  }
  flush();
  return out;
}

std::span<const Spelling> Spellings() {
  // Only words a person asks with that the docs spell another way, or
  // name by the general word: each `written` occurs in some row
  // (test_method_find.cpp), so the table cannot point at nothing.
  static const Spelling kSpellings[] = {
      {"center", "centre"},      {"color", "colour"},     {"weight", "mass"},
      {"bolt", "fastener"},      {"screw", "fastener"},   {"nut", "fastener"},
      {"picture", "screenshot"}, {"image", "screenshot"},
  };
  return kSpellings;
}

Ranking Rank(std::string_view query, std::span<const Row> rows, size_t limit) {
  // Each query word with the words it stands for.
  std::vector<std::vector<std::string>> asked;
  for (std::string& w : Words(query)) {
    std::vector<std::string> alternatives{w};
    for (const Spelling& s : Spellings())
      if (w == s.asked)
        alternatives.emplace_back(s.written);
    asked.push_back(std::move(alternatives));
  }
  const std::string exactMethod = ExactKey(query, false);
  const std::string exactType = ExactKey(query, true);

  Ranking out;
  for (size_t r = 0; r < rows.size(); r++) {
    const Row& row = rows[r];
    const std::vector<std::string> nameWords = NameWords(row.name);
    const auto [first, rest] = SplitFirstSentence(row.doc);
    const WordSet sentence = ToSet(Words(first));
    const WordSet more = ToSet(Words(rest));
    WordSet keys;
    for (const std::string& k : row.keys)
      for (std::string& w : Words(k))
        keys.insert(std::move(w));
    for (std::string& w : Words(row.area))
      keys.insert(std::move(w));

    double score = 0;
    for (const std::vector<std::string>& alternatives : asked) {
      double best = 0;
      for (const std::string& w : alternatives) {
        for (const std::string& n : nameWords) {
          if (n == w)
            best = std::max(best, 4.0);
          else if (w.size() >= 4 && n.starts_with(w))
            best = std::max(best, 3.0);
        }
        if (sentence.contains(w))
          best = std::max(best, 2.0);
        if (keys.contains(w))
          best = std::max(best, 1.0);
        if (more.contains(w))
          best = std::max(best, 0.5);
      }
      score += best;
    }
    const std::string lowered = ExactKey(row.name, row.featureType);
    if (!lowered.empty() &&
        lowered == (row.featureType ? exactType : exactMethod))
      score += 100;
    if (score > 0)
      out.hits.push_back({r, score});
  }
  out.total = out.hits.size();
  std::sort(out.hits.begin(), out.hits.end(), [&](const Hit& a, const Hit& b) {
    if (a.score != b.score)
      return a.score > b.score;
    const std::string& an = rows[a.row].name;
    const std::string& bn = rows[b.row].name;
    if (an.size() != bn.size())
      return an.size() < bn.size();
    if (an != bn)
      return an < bn;
    return a.row < b.row;
  });
  if (out.hits.size() > limit)
    out.hits.resize(limit);
  return out;
}

const std::vector<Row>& SurfaceRows() {
  static const std::vector<Row> rows = [] {
    std::vector<Row> out;
    for (const MethodTable& t : AllMethodTables())
      for (const remote::MethodDoc& d : t) {
        Row& row = out.emplace_back();
        row.name = d.name;
        const char* area = MethodArea(d.name);
        row.area = area ? area : "";
        row.doc = d.doc ? d.doc : "";
        const std::string ps = d.params ? d.params : "";
        if (ps != "*")
          row.keys = remote::contract::ParamNames(ps);
      }
    for (const DocumentIO::FeatureTypeInfo& ft : DocumentIO::FeatureTypes()) {
      Row& row = out.emplace_back();
      row.name = ft.type;
      row.featureType = true;
      row.keys = remote::contract::ParamNames(ft.contract ? ft.contract : "");
    }
    return out;
  }();
  return rows;
}

} // namespace remote::find
