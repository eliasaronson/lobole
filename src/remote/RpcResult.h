// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <nlohmann/json.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// An RPC's answer as a struct (docs/scripting/rpc.md#typed-results). The
// struct is declared once, in src/remote/results/<Area>Results.h, with a
// field list beside it:
//
//   struct RouteSegment {
//     int from;
//     int to;
//     double length_mm;
//     std::optional<double> slack_pct;
//   };
//   LOBOLE_RESULT(RouteSegment, from, to, length_mm, slack_pct)
//
// and the macro makes both halves of what used to be written twice by hand:
// the JSON the handler answers (`to_json`, so `remote::Answer(row)` or any
// nlohmann conversion), and the row's `returns` text in the grammar
// RpcContract.h reads (`from:int, to:int, length_mm:number,
// slack_pct?:number`). A field the struct does not have does not compile,
// and a required field is always on the wire, because it is a member and not
// a key written under a condition.
//
//   int, int64_t, uint64_t, size_t     int
//   double                             number
//   bool, std::string                  bool, string
//   std::optional<T> (a member)        key?:T, the key absent when empty
//   remote::Nullable<T>                T|null, the key always present
//   std::vector<T>, std::array<T, N>   T[], T[N]
//   a struct with LOBOLE_RESULT        {...}
//   std::variant<A, B>                 A|B
//   std::map<std::string, T>           {*:T}, an object keyed by names the
//                                      caller chose (a swept variable, a
//                                      ply material)
//   remote::FreeObject, AnyValue       object, any (open data, named in
//                                      tests/rpc_results_gate.py's list)
//   remote::FeatureParams (`more`)     `, *feature`: a feature type's own
//                                      keys (LOBOLE_RESULT_OPEN)
//
// A member is named as its JSON key; a key that is a C++ keyword (`class`,
// `default`) is spelt with a trailing underscore, which the macro drops.
// The order of the field list is the order of the row's text (the wire is
// an nlohmann object, whose keys sort anyway).
//
// tools/rpc_results_scan.py reads the same headers without a build, for the
// generated SDK and the gates; rpc_contracts_smoke holds the two readings
// equal. A macro rather than reflection because the macOS build is Apple
// clang; when it has reflection, the macro's body becomes one and no
// struct changes.
namespace remote {

// An object whose keys are data: what a caller supplied and gets back as
// given. Every field of this type is listed, with why, in
// tests/rpc_results_baseline.json.
struct FreeObject {
  nlohmann::json value = nlohmann::json::object();
};
// A value of any JSON type, listed the same way.
struct AnyValue {
  nlohmann::json value;
};
// The keys of a feature type's own spec, on a row beside the keys it lists
// (get_state's features): an open struct's `more`, whose column ends in
// `*feature` where a FreeObject `more` ends in `*` -- the keys
// kFeatureTypes' contract gives the type the row's `type` names
// (docs/scripting/rpc.md#typed-feature-specs). Never a member's type.
struct FeatureParams {
  nlohmann::json value = nlohmann::json::object();
};

// A key always present, null when empty: `T|null`.
template <class T> struct Nullable : std::optional<T> {
  using std::optional<T>::optional;
  using std::optional<T>::operator=;
  // `x = value` and `x = other_optional`, unambiguous (the converting
  // constructor otherwise competes with optional's own assignments).
  Nullable& operator=(const T& v) {
    this->emplace(v);
    return *this;
  }
  Nullable& operator=(const std::optional<T>& v) {
    std::optional<T>::operator=(v);
    return *this;
  }
};

namespace result {

template <class C, class M> struct Field {
  std::string_view name;
  M C::* member;
};

// The JSON key a member names: a trailing underscore dropped (`class_`).
constexpr std::string_view KeyOf(std::string_view member) {
  if (member.size() > 1 && member.back() == '_')
    member.remove_suffix(1);
  return member;
}

template <class C, class M>
constexpr Field<C, M> MakeField(std::string_view member, M C::* p) {
  return {KeyOf(member), p};
}

template <class T> struct IsOptional : std::false_type {};
template <class T> struct IsOptional<std::optional<T>> : std::true_type {};
template <class T> struct IsNullable : std::false_type {};
template <class T> struct IsNullable<Nullable<T>> : std::true_type {};
template <class T> struct IsVector : std::false_type {};
template <class T, class A>
struct IsVector<std::vector<T, A>> : std::true_type {};
template <class T> struct IsArray : std::false_type {};
template <class T, size_t N>
struct IsArray<std::array<T, N>> : std::true_type {};
template <class T> struct IsMap : std::false_type {};
template <class T, class C, class A>
struct IsMap<std::map<std::string, T, C, A>> : std::true_type {};
template <class T> struct IsVariant : std::false_type {};
template <class... T> struct IsVariant<std::variant<T...>> : std::true_type {};

// Takes any field: what IsResult asks a field list with.
struct AnyField {
  template <class F> void operator()(const F&) const {}
};
// A struct with LOBOLE_RESULT: its field list is found by ADL.
template <class T, class = void> struct IsResult : std::false_type {};
template <class T>
struct IsResult<
    T, std::void_t<decltype(LoboleEachResultField(
           static_cast<const T*>(nullptr), std::declval<const AnyField&>()))>>
    : std::true_type {};

template <class T> constexpr bool IsUnion() {
  return IsVariant<T>::value || IsNullable<T>::value;
}

template <class T> nlohmann::json Encode(const T& v);

// Calls `visit` with each Field of T, in the row's order. A visit rather than
// a tuple of the fields: a tuple type and a call over all of it for every
// struct cost 5 to 14 GB a file under clang, more than the macOS runner has.
// What a visitor does with a member is a template of the member's type alone
// for the same reason: fields of one type share it.
template <class T, class Visit> void EachField(const Visit& visit) {
  LoboleEachResultField(static_cast<const T*>(nullptr), visit);
}
template <class B, class Visit> void EachBaseField(const Visit& visit) {
  if constexpr (!std::is_void_v<B>)
    EachField<B>(visit);
}

template <class T> constexpr bool IsOpen() {
  return LoboleResultOpen(static_cast<const T*>(nullptr));
}

template <class M>
void EncodeMember(nlohmann::json& j, std::string_view name, const M& m) {
  if constexpr (IsOptional<M>::value) {
    if (m)
      j[std::string(name)] = Encode(*m);
  } else {
    j[std::string(name)] = Encode(m);
  }
}

template <class T> void ToJson(nlohmann::json& j, const T& v) {
  j = nlohmann::json::object();
  EachField<T>([&](const auto& f) { EncodeMember(j, f.name, v.*(f.member)); });
  if constexpr (IsOpen<T>())
    for (auto it = v.more.value.begin(); it != v.more.value.end(); ++it)
      if (!j.contains(it.key()))
        j[it.key()] = it.value();
}

template <class T> nlohmann::json Encode(const T& v) {
  if constexpr (std::is_same_v<T, bool> || std::is_arithmetic_v<T> ||
                std::is_same_v<T, std::string>) {
    return nlohmann::json(v);
  } else if constexpr (std::is_same_v<T, FreeObject> ||
                       std::is_same_v<T, AnyValue>) {
    return v.value;
  } else if constexpr (IsNullable<T>::value) {
    return v ? Encode(*v) : nlohmann::json(nullptr);
  } else if constexpr (IsVector<T>::value || IsArray<T>::value) {
    nlohmann::json a = nlohmann::json::array();
    for (const auto& x : v)
      a.push_back(Encode(x));
    return a;
  } else if constexpr (IsMap<T>::value) {
    nlohmann::json o = nlohmann::json::object();
    for (const auto& [k, x] : v)
      o[k] = Encode(x);
    return o;
  } else if constexpr (IsVariant<T>::value) {
    return std::visit([](const auto& x) { return Encode(x); }, v);
  } else if constexpr (IsResult<T>::value) {
    nlohmann::json j;
    ToJson(j, v);
    return j;
  } else {
    static_assert(sizeof(T) == 0,
                  "not a result type: see the table in remote/RpcResult.h");
  }
}

template <class T> std::string Column();

// A member type in the row grammar.
template <class T> std::string TypeText() {
  if constexpr (std::is_same_v<T, bool>) {
    return "bool";
  } else if constexpr (std::is_integral_v<T>) {
    return "int";
  } else if constexpr (std::is_floating_point_v<T>) {
    return "number";
  } else if constexpr (std::is_same_v<T, std::string>) {
    return "string";
  } else if constexpr (std::is_same_v<T, FreeObject>) {
    return "object";
  } else if constexpr (std::is_same_v<T, AnyValue>) {
    return "any";
  } else if constexpr (IsNullable<T>::value) {
    static_assert(!IsUnion<typename T::value_type>(),
                  "a Nullable of a union: write the union with its null");
    return TypeText<typename T::value_type>() + "|null";
  } else if constexpr (IsVector<T>::value) {
    static_assert(!IsUnion<typename T::value_type>(),
                  "the row grammar has no array of a union (A|B[] is an A "
                  "or an array of B)");
    return TypeText<typename T::value_type>() + "[]";
  } else if constexpr (IsArray<T>::value) {
    static_assert(!IsUnion<typename T::value_type>(),
                  "the row grammar has no array of a union");
    return TypeText<typename T::value_type>() + "[" +
           std::to_string(std::tuple_size_v<T>) + "]";
  } else if constexpr (IsMap<T>::value) {
    return "{*:" + TypeText<typename T::mapped_type>() + "}";
  } else if constexpr (IsVariant<T>::value) {
    return []<class... A>(std::type_identity<std::variant<A...>>) {
      std::string s;
      ((s += (s.empty() ? "" : "|") + TypeText<A>()), ...);
      return s;
    }(std::type_identity<T>{});
  } else if constexpr (IsResult<T>::value) {
    return "{" + Column<T>() + "}";
  } else {
    static_assert(sizeof(T) == 0,
                  "not a result type: see the table in remote/RpcResult.h");
  }
}

// What an open struct's column ends in: `*`, or `*feature` for a feature
// row's own keys.
template <class T> constexpr const char* OpenTail() {
  using More = std::decay_t<decltype(std::declval<const T&>().more)>;
  return std::is_same_v<More, FeatureParams> ? "*feature" : "*";
}

// The struct's `returns` text: `key:type, key?:type`, `, *` when open
// (`, *feature` for a feature row's).
template <class M> void AppendColumn(std::string& out, std::string_view name) {
  if (!out.empty())
    out += ", ";
  out += name;
  if constexpr (IsOptional<M>::value) {
    static_assert(!IsOptional<typename M::value_type>::value);
    out += "?:" + TypeText<typename M::value_type>();
  } else {
    out += ":" + TypeText<M>();
  }
}

template <class T> std::string Column() {
  std::string out;
  EachField<T>([&]<class C, class M>(const Field<C, M>& f) {
    AppendColumn<M>(out, f.name);
  });
  if constexpr (IsOpen<T>())
    out += std::string(out.empty() ? "" : ", ") + OpenTail<T>();
  return out;
}

template <class T> bool HasField(std::string_view key) {
  bool found = false;
  EachField<T>([&](const auto& f) { found = found || f.name == key; });
  return found;
}

// The row's text: the struct's column, or `{}` for one with no fields (an
// answer with no keys, which an empty column would leave untyped).
template <class T> const std::string& CachedColumn() {
  static const std::string text = [] {
    std::string c = Column<T>();
    return c.empty() ? std::string("{}") : c;
  }();
  return text;
}

} // namespace result

// What a MethodDoc row's `returns` holds for a struct-backed row.
struct ResultShape {
  const std::string& (*column)();
  bool (*has)(std::string_view key);
};

template <class T>
inline constexpr ResultShape kResultShape{&result::CachedColumn<T>,
                                          &result::HasField<T>};

// The handler's answer: the struct, as JSON.
template <class T> nlohmann::json Answer(const T& row) {
  static_assert(result::IsResult<T>::value,
                "remote::Answer takes a struct declared with LOBOLE_RESULT");
  nlohmann::json j;
  result::ToJson(j, row);
  return j;
}

// --- reading an answer back --------------------------------------------------
//
// A struct filled from JSON something else built: a JSON builder in ui/ or
// core/ with other callers, or an answer kept as JSON (contact_status'
// stored report). The one decoder, so every read-back means the same thing
// (docs/scripting/rpc.md#an-answer-is-a-struct):
//
//   ReadBackStrict<T>(j, where)  every key of `j` a member, every required
//                                member present, every value of its
//                                member's JSON type, and the struct, written
//                                again, equal to `j`. Anything else throws
//                                std::logic_error naming `where` and the
//                                path: drift from our own code fails loudly
//                                rather than going missing from the wire, so
//                                each caller is driven over every branch of
//                                its source by tests/test_answer_readback.cpp.
//   ReadBackPartial(j, v)        the members `j` has, into `v`; a key `v`
//                                has no member for is left alone (the typed
//                                part of an open row, whose other keys go in
//                                `more`). A value of the wrong type throws.
//
// A variant member takes the first alternative that reads strictly.
namespace result {

enum class ReadMode { Strict, Partial };

[[noreturn]] inline void ReadBackFail(const std::string& where,
                                      const std::string& why) {
  throw std::logic_error(where + ": " + why);
}

template <class T>
void ReadBackInto(const nlohmann::json& j, T& v, ReadMode mode,
                  const std::string& where);

// One member of a struct, from the object `j` that holds it under `key`.
template <class M>
void ReadBackMember(const nlohmann::json& j, const std::string& key, M& m,
                    ReadMode mode, const std::string& where) {
  const std::string at = where + "." + key;
  if constexpr (IsOptional<M>::value) {
    if (j.contains(key)) {
      typename M::value_type x{};
      ReadBackInto(j.at(key), x, mode, at);
      m = std::move(x);
    } else if (mode == ReadMode::Strict) {
      m.reset();
    }
  } else if (j.contains(key)) {
    ReadBackInto(j.at(key), m, mode, at);
  } else if (mode == ReadMode::Strict) {
    ReadBackFail(where, "no `" + key + "`, which is required");
  }
}

template <class T>
void ReadBackInto(const nlohmann::json& j, T& v, ReadMode mode,
                  const std::string& where) {
  const auto need = [&](bool ok, const char* what) {
    if (!ok)
      ReadBackFail(where, j.dump() + " is not " + what);
  };
  if constexpr (std::is_same_v<T, bool>) {
    need(j.is_boolean(), "a bool");
    v = j.get<bool>();
  } else if constexpr (std::is_integral_v<T>) {
    need(j.is_number_integer(), "an integer");
    if constexpr (std::is_unsigned_v<T>)
      need(j.is_number_unsigned() || j.get<int64_t>() >= 0,
           "a non-negative integer");
    v = j.get<T>();
  } else if constexpr (std::is_floating_point_v<T>) {
    need(j.is_number(), "a number");
    v = j.get<T>();
  } else if constexpr (std::is_same_v<T, std::string>) {
    need(j.is_string(), "a string");
    v = j.get<std::string>();
  } else if constexpr (std::is_same_v<T, FreeObject>) {
    need(j.is_object(), "an object");
    v.value = j;
  } else if constexpr (std::is_same_v<T, AnyValue>) {
    v.value = j;
  } else if constexpr (IsNullable<T>::value) {
    if (j.is_null()) {
      v.reset();
    } else {
      typename T::value_type x{};
      ReadBackInto(j, x, mode, where);
      v = std::move(x);
    }
  } else if constexpr (IsVector<T>::value) {
    need(j.is_array(), "an array");
    v.clear();
    for (size_t k = 0; k < j.size(); ++k)
      ReadBackInto(j[k], v.emplace_back(), mode,
                   where + "[" + std::to_string(k) + "]");
  } else if constexpr (IsArray<T>::value) {
    need(j.is_array() && j.size() == v.size(),
         (std::to_string(v.size()) + " values").c_str());
    for (size_t k = 0; k < v.size(); ++k)
      ReadBackInto(j[k], v[k], mode, where + "[" + std::to_string(k) + "]");
  } else if constexpr (IsMap<T>::value) {
    need(j.is_object(), "an object");
    v.clear();
    for (auto it = j.begin(); it != j.end(); ++it)
      ReadBackInto(it.value(), v[it.key()], mode, where + "." + it.key());
  } else if constexpr (IsVariant<T>::value) {
    bool read = false;
    std::string tried;
    // Named, not a lambda inside the fold: GCC 13 (Ubuntu 24.04's) finds no
    // parameter pack in one.
    const auto tryAs = [&]<class A>(std::type_identity<A>) {
      if (read)
        return;
      try {
        A x{};
        ReadBackInto(j, x, ReadMode::Strict, where);
        v = std::move(x);
        read = true;
      } catch (const std::logic_error& e) {
        tried += std::string(tried.empty() ? "" : "; ") + e.what();
      }
    };
    [&]<class... A>(std::type_identity<std::variant<A...>>) {
      (tryAs(std::type_identity<A>{}), ...);
    }(std::type_identity<T>{});
    if (!read)
      ReadBackFail(where, "no alternative of " + TypeText<T>() + " reads it (" +
                              tried + ")");
  } else if constexpr (IsResult<T>::value) {
    need(j.is_object(), "an object");
    std::set<std::string> known;
    EachField<T>([&](const auto& f) {
      const std::string key(f.name);
      known.insert(key);
      ReadBackMember(j, key, v.*(f.member), mode, where);
    });
    if (mode == ReadMode::Strict) {
      if constexpr (IsOpen<T>()) {
        v.more.value = nlohmann::json::object();
        for (auto it = j.begin(); it != j.end(); ++it)
          if (!known.count(it.key()))
            v.more.value[it.key()] = it.value();
      } else {
        for (auto it = j.begin(); it != j.end(); ++it)
          if (!known.count(it.key()))
            ReadBackFail(where, "`" + it.key() +
                                    "` is not a field of its struct: add "
                                    "the member");
      }
    }
  } else {
    static_assert(sizeof(T) == 0,
                  "not a result type: see the table in remote/RpcResult.h");
  }
}

// JSON equality as a read-back means it: a number equal to the same number
// of another JSON type (3 and 3.0), and NaN to NaN (written as null, and
// read back as itself).
inline bool SameJson(const nlohmann::json& a, const nlohmann::json& b) {
  if (a.is_number() && b.is_number()) {
    const double x = a.get<double>(), y = b.get<double>();
    return a == b || (x != x && y != y);
  }
  if (a.is_object() && b.is_object()) {
    if (a.size() != b.size())
      return false;
    for (auto it = a.begin(); it != a.end(); ++it)
      if (!b.contains(it.key()) || !SameJson(it.value(), b.at(it.key())))
        return false;
    return true;
  }
  if (a.is_array() && b.is_array()) {
    if (a.size() != b.size())
      return false;
    for (size_t k = 0; k < a.size(); ++k)
      if (!SameJson(a[k], b[k]))
        return false;
    return true;
  }
  return a == b;
}

} // namespace result

template <class T>
T ReadBackStrict(const nlohmann::json& j, const std::string& where) {
  static_assert(result::IsResult<T>::value || result::IsVector<T>::value,
                "ReadBackStrict reads a struct declared with LOBOLE_RESULT");
  T v{};
  result::ReadBackInto(j, v, result::ReadMode::Strict, where);
  const nlohmann::json back = result::Encode(v);
  if (!result::SameJson(back, j))
    result::ReadBackFail(where, "the struct does not write back what was read "
                                "(" +
                                    j.dump() + " became " + back.dump() + ")");
  return v;
}

template <class T> void ReadBackPartial(const nlohmann::json& j, T& v) {
  static_assert(result::IsResult<T>::value,
                "ReadBackPartial reads a struct declared with LOBOLE_RESULT");
  result::ReadBackInto(j, v, result::ReadMode::Partial, "answer");
}

// A glm-free point for a result: `std::array<double, 3>`.
template <class V> std::array<double, 3> Xyz(const V& v) {
  return {static_cast<double>(v.x), static_cast<double>(v.y),
          static_cast<double>(v.z)};
}

} // namespace remote

// --- the field-list macro ---------------------------------------------------

#define LOBOLE_PP_PARENS ()
#define LOBOLE_PP_EXPAND(...)                                                  \
  LOBOLE_PP_EXPAND4(                                                           \
      LOBOLE_PP_EXPAND4(LOBOLE_PP_EXPAND4(LOBOLE_PP_EXPAND4(__VA_ARGS__))))
#define LOBOLE_PP_EXPAND4(...)                                                 \
  LOBOLE_PP_EXPAND3(                                                           \
      LOBOLE_PP_EXPAND3(LOBOLE_PP_EXPAND3(LOBOLE_PP_EXPAND3(__VA_ARGS__))))
#define LOBOLE_PP_EXPAND3(...)                                                 \
  LOBOLE_PP_EXPAND2(                                                           \
      LOBOLE_PP_EXPAND2(LOBOLE_PP_EXPAND2(LOBOLE_PP_EXPAND2(__VA_ARGS__))))
#define LOBOLE_PP_EXPAND2(...)                                                 \
  LOBOLE_PP_EXPAND1(                                                           \
      LOBOLE_PP_EXPAND1(LOBOLE_PP_EXPAND1(LOBOLE_PP_EXPAND1(__VA_ARGS__))))
#define LOBOLE_PP_EXPAND1(...) __VA_ARGS__
// F(ctx, x) for each x: up to 256 fields.
#define LOBOLE_PP_FOR_EACH(F, ctx, ...)                                        \
  __VA_OPT__(LOBOLE_PP_EXPAND(LOBOLE_PP_FOR_EACH_1(F, ctx, __VA_ARGS__)))
#define LOBOLE_PP_FOR_EACH_1(F, ctx, x, ...)                                   \
  F(ctx, x)                                                                    \
  __VA_OPT__(LOBOLE_PP_FOR_EACH_AGAIN LOBOLE_PP_PARENS(F, ctx, __VA_ARGS__))
#define LOBOLE_PP_FOR_EACH_AGAIN() LOBOLE_PP_FOR_EACH_1

#define LOBOLE_RESULT_FIELD_(T, m)                                             \
  visit_(::remote::result::MakeField(#m, &T::m));

#define LOBOLE_RESULT_BODY_(T, BASE, OPEN, ...)                                \
  /* Templates, so a file that includes the struct and never encodes it */     \
  /* instantiates neither its field list nor its encoder. */                   \
  template <class Self_, class Visit_>                                         \
    requires std::is_same_v<Self_, T>                                          \
  [[maybe_unused]] void LoboleEachResultField(const Self_*,                    \
                                              const Visit_& visit_) {          \
    ::remote::result::EachBaseField<BASE>(visit_);                             \
    LOBOLE_PP_FOR_EACH(LOBOLE_RESULT_FIELD_, T, __VA_ARGS__)                   \
  }                                                                            \
  [[maybe_unused]] constexpr bool LoboleResultOpen(const T*) { return OPEN; }  \
  template <class Json> [[maybe_unused]] void to_json(Json& j, const T& v) {   \
    ::remote::result::ToJson(j, v);                                            \
  }

// A result struct: its fields, in the row's order.
#define LOBOLE_RESULT(T, ...) LOBOLE_RESULT_BODY_(T, void, false, __VA_ARGS__)

// A struct deriving from another result: the base's fields first, then its
// own (`insert_route_node` is the route with `node`).
#define LOBOLE_RESULT_EXTENDS(T, BASE, ...)                                    \
  LOBOLE_RESULT_BODY_(T, BASE, false, __VA_ARGS__)

// The one `{..., *}` shape: an object carrying more keys than it lists.
// The struct holds them in a `remote::FreeObject more;` member, not in the
// field list, whose keys go on the wire beside the listed ones -- or, for a
// feature's row, `remote::FeatureParams more;` (`{..., *feature}`).
#define LOBOLE_RESULT_OPEN(T, ...)                                             \
  LOBOLE_RESULT_BODY_(T, void, true, __VA_ARGS__)
