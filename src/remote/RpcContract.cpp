// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RpcContract.h"

#include "remote/results/CommonResults.h"

#include "core/io/Serialization.h" // FeatureTypes

#include <algorithm>

#include <cctype>
#include <cstdlib>
#include <stdexcept>

// A get_state row's schema by its feature type (RemoteDispatch.cpp).
const nlohmann::json* StateFeatureSchemaOf(const std::string& type);

namespace remote::contract {

namespace {

std::string Trim(std::string_view s) {
  size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b])))
    b++;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
    e--;
  return std::string(s.substr(b, e - b));
}

std::vector<std::string> SplitTop(std::string_view s, char sep) {
  // Literals may hold anything but a quote, and a result's object literal
  // holds separators of its own, so split outside both only.
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  int depth = 0;
  for (char c : s) {
    if (c == '\'')
      quoted = !quoted;
    else if (!quoted && c == '{')
      depth++;
    else if (!quoted && c == '}')
      depth--;
    if (c == sep && !quoted && depth == 0) {
      out.push_back(cur);
      cur.clear();
      continue;
    }
    cur += c;
  }
  out.push_back(cur);
  return out;
}

[[noreturn]] void Fail(const std::string& key, const std::string& why) {
  throw std::invalid_argument("contract key '" + key + "': " + why);
}

bool IsNumeric(Kind k) { return k == Kind::Int || k == Kind::Number; }

Alt ParseAlt(const std::string& key, std::string a) {
  Alt alt;
  if (a.empty())
    Fail(key, "an empty type in a union");
  if (a.front() == '\'') {
    if (a.size() < 2 || a.back() != '\'')
      Fail(key, "unterminated literal " + a);
    alt.kind = Kind::Literal;
    alt.text = a.substr(1, a.size() - 2);
    return alt;
  }
  if (a.front() == '@') {
    alt.kind = Kind::Vocab;
    alt.text = a.substr(1);
    if (alt.text.empty())
      Fail(key, "'@' names no vocabulary");
    for (char c : alt.text)
      if (!std::islower(static_cast<unsigned char>(c)) && c != '_')
        Fail(key, "vocabulary '" + alt.text + "' is not a describe key");
    return alt;
  }
  size_t i = 0;
  while (i < a.size() && std::isalpha(static_cast<unsigned char>(a[i])))
    i++;
  const std::string base = a.substr(0, i);
  static const std::pair<const char*, Kind> kBases[] = {
      {"int", Kind::Int},       {"number", Kind::Number},
      {"bool", Kind::Bool},     {"string", Kind::String},
      {"object", Kind::Object}, {"null", Kind::Null},
      {"any", Kind::Any},       {"revision", Kind::Revision}};
  bool known = false;
  for (const auto& [name, kind] : kBases)
    if (base == name) {
      alt.kind = kind;
      known = true;
    }
  if (!known)
    Fail(key, "unknown type '" + base +
                  "' (int, number, bool, string, object, null, any, "
                  "revision, 'literal', @vocabulary)");
  // Ranges on the scalar, then an optional [] / [N].
  while (i < a.size() && (a[i] == '>' || a[i] == '<')) {
    const bool lower = a[i] == '>';
    i++;
    const bool inclusive = i < a.size() && a[i] == '=';
    if (inclusive)
      i++;
    const char* start = a.c_str() + i;
    char* end = nullptr;
    const double v = std::strtod(start, &end);
    if (end == start)
      Fail(key, "a range bound must be a number in '" + a + "'");
    i += static_cast<size_t>(end - start);
    if (!IsNumeric(alt.kind))
      Fail(key, "a range applies to int or number, not '" + base + "'");
    if (lower) {
      alt.min = v;
      alt.minExclusive = !inclusive;
    } else {
      alt.max = v;
      alt.maxExclusive = !inclusive;
    }
  }
  if (i < a.size() && a[i] == '[') {
    const size_t close = a.find(']', i);
    if (close == std::string::npos)
      Fail(key, "unterminated '[' in '" + a + "'");
    const std::string n = a.substr(i + 1, close - i - 1);
    alt.array = true;
    if (!n.empty()) {
      for (char c : n)
        if (!std::isdigit(static_cast<unsigned char>(c)))
          Fail(key, "an array length is a count, not '" + n + "'");
      alt.length = std::atoi(n.c_str());
    }
    i = close + 1;
  }
  if (i != a.size())
    Fail(key, "unexpected '" + a.substr(i) + "' in '" + a + "'");
  return alt;
}

nlohmann::json AltSchema(const Alt& alt, const VocabResolver& vocab) {
  nlohmann::json s;
  switch (alt.kind) {
  case Kind::Int:
    s = {{"type", "integer"}};
    break;
  case Kind::Number:
    s = {{"type", "number"}};
    break;
  case Kind::Bool:
    s = {{"type", "boolean"}};
    break;
  case Kind::String:
    s = {{"type", "string"}};
    break;
  case Kind::Object:
    s = {{"type", "object"}};
    break;
  case Kind::Null:
    s = {{"type", "null"}};
    break;
  case Kind::Any:
    s = nlohmann::json::object();
    break;
  case Kind::Revision:
    s = RevisionSchema();
    break;
  case Kind::Literal:
    s = {{"type", "string"}, {"enum", {alt.text}}};
    break;
  case Kind::Vocab: {
    const Vocabulary* v = vocab ? vocab(alt.text) : nullptr;
    if (v == nullptr)
      throw std::invalid_argument("no vocabulary '" + alt.text +
                                  "' (a contract's @name is a list describe "
                                  "publishes)");
    s = {{"type", "string"}, {"enum", v->values}};
    if (!v->hint.empty())
      s["description"] = v->hint;
    break;
  }
  }
  if (alt.min)
    s[alt.minExclusive ? "exclusiveMinimum" : "minimum"] = *alt.min;
  if (alt.max)
    s[alt.maxExclusive ? "exclusiveMaximum" : "maximum"] = *alt.max;
  if (!alt.array)
    return s;
  nlohmann::json arr = {{"type", "array"}, {"items", s}};
  if (alt.length >= 0) {
    arr["minItems"] = alt.length;
    arr["maxItems"] = alt.length;
  }
  return arr;
}

} // namespace

const Param* Contract::Find(std::string_view name) const {
  for (const Param& p : params)
    if (p.name == name)
      return &p;
  return nullptr;
}

std::optional<Contract> ParseColumn(std::string_view column) {
  const std::string all = Trim(column);
  // A method that takes nothing has a complete contract already.
  if (all.empty())
    return Contract{};
  if (all == "*")
    return std::nullopt;
  std::vector<std::string> entries = SplitTop(all, ',');
  size_t typed = 0;
  for (std::string& e : entries) {
    e = Trim(e);
    if (e.find(':') != std::string::npos)
      typed++;
  }
  if (typed == 0)
    return std::nullopt;
  Contract c;
  for (const std::string& e : entries) {
    const size_t colon = e.find(':');
    std::string name = Trim(e.substr(0, colon));
    // `key^group`: one key of a choice (Param::oneOf).
    std::string group;
    if (const size_t caret = name.find('^'); caret != std::string::npos) {
      group = Trim(name.substr(caret + 1));
      name = Trim(name.substr(0, caret));
      bool word = !group.empty();
      for (char ch : group)
        word =
            word && (std::islower(static_cast<unsigned char>(ch)) || ch == '_');
      if (!word)
        Fail(name, "'^' names no group");
    }
    bool required = group.empty();
    if (!name.empty() && name.back() == '?') {
      required = false;
      name = Trim(name.substr(0, name.size() - 1));
    }
    if (name.empty())
      throw std::invalid_argument("contract entry '" + e + "' names no key");
    if (colon == std::string::npos)
      Fail(name, "untyped in a typed row (a contract types every key)");
    if (c.Find(name) != nullptr)
      Fail(name, "listed twice");
    Param p;
    p.name = name;
    p.required = required;
    p.oneOf = group;
    p.type = Trim(e.substr(colon + 1));
    for (const std::string& a : SplitTop(p.type, '|'))
      p.alts.push_back(ParseAlt(name, Trim(a)));
    c.params.push_back(std::move(p));
  }
  // A choice is one group of two keys or more.
  std::string group;
  int keys = 0;
  for (const Param& p : c.params) {
    if (p.oneOf.empty())
      continue;
    if (!group.empty() && p.oneOf != group)
      throw std::invalid_argument("a contract has one '^' group: " + group +
                                  ", " + p.oneOf);
    group = p.oneOf;
    keys++;
  }
  if (keys == 1)
    throw std::invalid_argument("contract group '^" + group +
                                "' has one key: a choice needs two");
  return c;
}

std::vector<std::string> ParamNames(std::string_view column) {
  std::vector<std::string> out;
  const std::string all = Trim(column);
  if (all.empty() || all == "*")
    return out;
  for (const std::string& e : SplitTop(all, ',')) {
    std::string name = Trim(e.substr(0, e.find(':')));
    name = Trim(name.substr(0, name.find('^')));
    if (!name.empty() && name.back() == '?')
      name = Trim(name.substr(0, name.size() - 1));
    if (!name.empty())
      out.push_back(name);
  }
  return out;
}

nlohmann::json RevisionSchema() {
  const nlohmann::json id = {
      {"type", "integer"}, {"minimum", 0}, {"maximum", 9007199254740991.0}};
  return {{"type", "object"},
          {"properties",
           {{"session", {{"type", "string"}, {"minLength", 1}}},
            {"part_id", id},
            {"instance", id},
            {"version", id}}},
          {"required", {"session", "part_id", "instance", "version"}},
          {"additionalProperties", false}};
}

nlohmann::json RequestSchema(const Contract& contract,
                             const VocabResolver& vocab) {
  nlohmann::json props = nlohmann::json::object();
  nlohmann::json required = nlohmann::json::array();
  for (const Param& p : contract.params) {
    // Consecutive literals fold into one enum, which is what a caller reads
    // as "one of".
    std::vector<nlohmann::json> alts;
    nlohmann::json literals = nlohmann::json::array();
    const auto flush = [&] {
      if (!literals.empty())
        alts.push_back({{"type", "string"}, {"enum", literals}});
      literals = nlohmann::json::array();
    };
    for (const Alt& a : p.alts) {
      if (a.kind == Kind::Literal && !a.array) {
        literals.push_back(a.text);
        continue;
      }
      flush();
      alts.push_back(AltSchema(a, vocab));
    }
    flush();
    props[p.name] =
        alts.size() == 1 ? alts.front() : nlohmann::json{{"anyOf", alts}};
    if (p.required)
      required.push_back(p.name);
  }
  nlohmann::json out = {
      {"type", "object"}, {"properties", props}, {"required", required}};
  // A choice: exactly one of its keys (`key^group`).
  nlohmann::json oneOf = nlohmann::json::array();
  for (const Param& p : contract.params)
    if (!p.oneOf.empty())
      oneOf.push_back({{"required", {p.name}}});
  if (!oneOf.empty())
    out["oneOf"] = std::move(oneOf);
  out["additionalProperties"] = false;
  return out;
}

namespace {

// `[N]` levels from `at` to the end of `a`: -1 for `[]`.
std::vector<int> ArrayDims(const std::string& key, const std::string& a,
                           size_t at) {
  std::vector<int> dims;
  while (at < a.size()) {
    if (a[at] != '[')
      Fail(key, "unexpected '" + a.substr(at) + "' in '" + a + "'");
    const size_t close = a.find(']', at);
    if (close == std::string::npos)
      Fail(key, "unterminated '[' in '" + a + "'");
    const std::string n = a.substr(at + 1, close - at - 1);
    for (char c : n)
      if (!std::isdigit(static_cast<unsigned char>(c)))
        Fail(key, "an array length is a count, not '" + n + "'");
    dims.push_back(n.empty() ? -1 : std::atoi(n.c_str()));
    at = close + 1;
  }
  return dims;
}

std::vector<ResultField> ResultEntries(std::string_view column, bool& open,
                                       bool& feature);

ResultAlt ParseResultAlt(const std::string& key, const std::string& a) {
  ResultAlt alt;
  if (a.empty())
    Fail(key, "an empty type in a union");
  std::vector<int> dims;
  if (a.front() == '{') {
    const size_t close = a.rfind('}');
    if (close == std::string::npos)
      Fail(key, "bad object literal " + a);
    alt.literal = true;
    alt.base.kind = Kind::Object;
    const std::string inner = Trim(a.substr(1, close - 1));
    if (inner.size() > 1 && inner.front() == '*' &&
        Trim(inner.substr(1)).front() == ':') {
      // A map `{*:T}`: its values' type, after the colon.
      alt.map = true;
      const std::string t = Trim(Trim(inner.substr(1)).substr(1));
      for (const std::string& v : SplitTop(t, '|'))
        alt.values.push_back(ParseResultAlt(key, Trim(v)));
      if (alt.values.empty())
        Fail(key, "a map {*:T} names no value type");
    } else {
      alt.fields = ResultEntries(a.substr(1, close - 1), alt.open, alt.feature);
    }
    dims = ArrayDims(key, a, close + 1);
  } else if (a.front() == '\'' || a.front() == '@') {
    alt.base = ParseAlt(key, a);
    return alt;
  } else {
    const size_t bracket = a.find('[');
    alt.base = ParseAlt(key, a.substr(0, bracket));
    if (bracket != std::string::npos)
      dims = ArrayDims(key, a, bracket);
  }
  if (!dims.empty()) {
    alt.base.array = true;
    alt.base.length = dims.front();
    alt.outer.assign(dims.begin() + 1, dims.end());
  }
  return alt;
}

std::vector<ResultField> ResultEntries(std::string_view column, bool& open,
                                       bool& feature) {
  std::vector<std::string> entries = SplitTop(column, ',');
  for (std::string& e : entries)
    e = Trim(e);
  feature = !entries.empty() && entries.back() == "*feature";
  open = feature || (!entries.empty() && entries.back() == "*");
  if (open)
    entries.pop_back();
  std::vector<ResultField> out;
  for (const std::string& e : entries) {
    const size_t colon = e.find(':');
    std::string name = Trim(e.substr(0, colon));
    bool required = true;
    if (!name.empty() && name.back() == '?') {
      required = false;
      name = Trim(name.substr(0, name.size() - 1));
    }
    if (name.empty())
      throw std::invalid_argument("contract entry '" + e + "' names no key");
    if (colon == std::string::npos)
      Fail(name, "untyped in a typed row");
    for (const ResultField& f : out)
      if (f.name == name)
        Fail(name, "listed twice");
    ResultField f;
    f.name = name;
    f.required = required;
    f.type = Trim(e.substr(colon + 1));
    for (const std::string& a : SplitTop(f.type, '|'))
      f.alts.push_back(ParseResultAlt(name, Trim(a)));
    out.push_back(std::move(f));
  }
  return out;
}

// `key:` or `key?:` at the start of an entry: what makes a column typed.
bool TypedEntry(const std::string& e) {
  size_t i = 0;
  if (e.empty() ||
      !(std::isalpha(static_cast<unsigned char>(e[0])) || e[0] == '_'))
    return false;
  while (i < e.size() &&
         (std::isalnum(static_cast<unsigned char>(e[i])) || e[i] == '_'))
    i++;
  if (i < e.size() && e[i] == '?')
    i++;
  while (i < e.size() && std::isspace(static_cast<unsigned char>(e[i])))
    i++;
  return i < e.size() && e[i] == ':';
}

nlohmann::json ResultObjectSchema(const std::vector<ResultField>& fields,
                                  bool open, bool feature = false);

nlohmann::json AltsSchema(const std::vector<ResultAlt>& alts);

nlohmann::json ResultAltSchema(const ResultAlt& alt) {
  nlohmann::json s;
  if (alt.literal) {
    s = alt.map
            ? nlohmann::json{{"type", "object"},
                             {"additionalProperties", AltsSchema(alt.values)}}
            : ResultObjectSchema(alt.fields, alt.open, alt.feature);
    if (alt.base.array) {
      s = {{"type", "array"}, {"items", s}};
      if (alt.base.length >= 0)
        s["minItems"] = s["maxItems"] = alt.base.length;
    }
  } else {
    s = AltSchema(alt.base, nullptr);
  }
  for (int n : alt.outer) {
    s = {{"type", "array"}, {"items", s}};
    if (n >= 0)
      s["minItems"] = s["maxItems"] = n;
  }
  return s;
}

// A union's schema: one alternative, or anyOf them, its literals one enum.
nlohmann::json AltsSchema(const std::vector<ResultAlt>& in) {
  std::vector<nlohmann::json> alts;
  nlohmann::json literals = nlohmann::json::array();
  for (const ResultAlt& a : in) {
    if (!a.literal && a.base.kind == Kind::Literal) {
      literals.push_back(a.base.text);
      continue;
    }
    if (!literals.empty())
      alts.push_back({{"type", "string"}, {"enum", literals}});
    literals = nlohmann::json::array();
    alts.push_back(ResultAltSchema(a));
  }
  if (!literals.empty())
    alts.push_back({{"type", "string"}, {"enum", literals}});
  return alts.size() == 1 ? alts.front() : nlohmann::json{{"anyOf", alts}};
}

// `{..., *feature}`: all of the listed keys (an open object) and one of a
// closed object per feature type, in kFeatureTypes' order -- the type's
// get_state schema (StateFeatureSchemaOf: its spec's, or a primitive's
// stored dialect) taking the listed keys beside it, the listed `type`
// excepted (the spec's names the one type). Checked once rather than laid
// over each type, the listed keys keep the schema a fifteenth of the size.
// tools/rpc_contract.py's _feature_rows_schema is the same reading.
nlohmann::json FeatureRowsSchema(const std::vector<ResultField>& fields) {
  // The listed keys are checked once, by the open object; each type's
  // alternative takes them as any value beside its spec's own.
  const nlohmann::json listed = ResultObjectSchema(fields, true);
  nlohmann::json alts = nlohmann::json::array();
  for (const DocumentIO::FeatureTypeInfo& info : DocumentIO::FeatureTypes()) {
    const nlohmann::json* spec = ::StateFeatureSchemaOf(info.type);
    if (spec == nullptr)
      throw std::logic_error(std::string("feature type '") + info.type +
                             "' has no spec schema");
    nlohmann::json s = *spec;
    for (auto it = listed["properties"].begin();
         it != listed["properties"].end(); ++it)
      if (it.key() != "type")
        s["properties"][it.key()] = nlohmann::json::object();
    alts.push_back(std::move(s));
  }
  return {
      {"allOf", nlohmann::json::array({listed, {{"anyOf", std::move(alts)}}})}};
}

nlohmann::json ResultObjectSchema(const std::vector<ResultField>& fields,
                                  bool open, bool feature) {
  if (feature)
    return FeatureRowsSchema(fields);
  nlohmann::json props = nlohmann::json::object();
  nlohmann::json required = nlohmann::json::array();
  for (const ResultField& f : fields) {
    props[f.name] = AltsSchema(f.alts);
    if (f.required)
      required.push_back(f.name);
  }
  nlohmann::json out = {
      {"type", "object"}, {"properties", props}, {"required", required}};
  if (!open)
    out["additionalProperties"] = false;
  return out;
}

} // namespace

ResultContract ParseResultColumn(std::string_view column) {
  const std::string all = Trim(column);
  if (all.empty())
    throw std::invalid_argument("returns column is empty");
  if (all == "{}")
    return ResultContract{}; // an answer with no keys: remote::Done
  for (std::string e : SplitTop(all, ',')) {
    e = Trim(e);
    if (e != "*" && e != "*feature" && !TypedEntry(e))
      throw std::invalid_argument("returns entry '" + e +
                                  "' is not 'key:type'");
  }
  ResultContract c;
  c.fields = ResultEntries(all, c.open, c.feature);
  return c;
}

// The envelope's fields (remote::Envelope, results/CommonResults.h): what
// the dispatcher puts on any answer, so on every result schema.
static const ResultContract& EnvelopeContract() {
  static const ResultContract c =
      ParseResultColumn(remote::result::Column<remote::Envelope>());
  return c;
}

nlohmann::json LinksUpdatedSchema() {
  return ResultObjectSchema(EnvelopeContract().fields,
                            false)["properties"]["links_updated"];
}

nlohmann::json ResultSchema(const ResultContract& contract) {
  nlohmann::json out =
      ResultObjectSchema(contract.fields, contract.open, contract.feature);
  const nlohmann::json envelope =
      ResultObjectSchema(EnvelopeContract().fields, false);
  for (auto it = envelope["properties"].begin();
       it != envelope["properties"].end(); ++it)
    if (!out["properties"].contains(it.key()))
      out["properties"][it.key()] = it.value();
  return out;
}

} // namespace remote::contract
