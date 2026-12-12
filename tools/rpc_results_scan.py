#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Read the result structs in src/remote/results/*.h without a build.

An RPC's answer is a C++ struct with a field list beside it
(`LOBOLE_RESULT`, src/remote/RpcResult.h), and its MethodDoc row names it
(`remote::Returns<RouteAnswer>()`). The binary makes the row's `returns` text
from the struct's member types; everything made from the rows without a
binary -- python/lobole/rpc.py, api/rpc-surface.json, the row gates, and
tools/merge-branch.sh's remake in the middle of a pick -- needs the same
text, so this makes it from the source.

The headers are written in the subset a scanner reads: result structs (one
`Type name;` per member, a default initialiser allowed), their macros, the
`remote` namespace, includes and comments. Anything else is REFUSED, naming
the file and line: a header this cannot read would give the SDK a row the
binary does not answer. rpc_contracts_smoke holds the two readings equal
(describe's `returns` for every struct-backed row is this module's text).

    python3 tools/rpc_results_scan.py [RouteAnswer ...]   # print columns
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(ROOT, "src", "remote", "results")

INTS = {"int", "int64_t", "uint64_t", "size_t", "std::int64_t",
        "std::uint64_t", "std::size_t"}
SCALARS = {"double": "number", "bool": "bool", "std::string": "string",
           "FreeObject": "object", "remote::FreeObject": "object",
           "AnyValue": "any", "remote::AnyValue": "any",
           # An open row's other keys, those of its feature type: never a
           # member's type, only an open struct's `more` (`*feature`).
           "FeatureParams": "feature", "remote::FeatureParams": "feature"}
MACRO_RE = re.compile(r"LOBOLE_RESULT(_EXTENDS|_OPEN)?\s*\(")


class ResultSyntaxError(ValueError):
    pass


def _strip_comments(src):
    """Comments blanked, line breaks kept, so offsets name the right line."""
    out, i, n = [], 0, len(src)
    while i < n:
        if src.startswith("//", i):
            j = src.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif src.startswith("/*", i):
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append("".join(c if c == "\n" else " " for c in src[i:j]))
            i = j
        else:
            out.append(src[i])
            i += 1
    return "".join(out)


class _Type:
    """A parsed member type: kind in scalar/optional/nullable/vector/array/
    variant/map/struct, with its arguments."""

    def __init__(self, kind, args=(), text=None, n=None):
        self.kind, self.args, self.text, self.n = kind, list(args), text, n


def _split_args(s):
    out, depth, cur = [], 0, []
    for c in s:
        if c == "<":
            depth += 1
        elif c == ">":
            depth -= 1
        if c == "," and depth == 0:
            out.append("".join(cur).strip())
            cur = []
            continue
        cur.append(c)
    out.append("".join(cur).strip())
    return out


def _parse_type(t, where):
    t = " ".join(t.split())
    m = re.fullmatch(r"([A-Za-z_][A-Za-z0-9_:]*)\s*<(.*)>", t)
    if m:
        head, args = m.group(1), _split_args(m.group(2))
        if head == "std::optional" and len(args) == 1:
            return _Type("optional", [_parse_type(args[0], where)])
        if head in ("remote::Nullable", "Nullable") and len(args) == 1:
            return _Type("nullable", [_parse_type(args[0], where)])
        if head == "std::vector" and len(args) == 1:
            return _Type("vector", [_parse_type(args[0], where)])
        if head == "std::array" and len(args) == 2 and args[1].isdigit():
            return _Type("array", [_parse_type(args[0], where)],
                         n=int(args[1]))
        if head == "std::variant" and len(args) >= 2:
            return _Type("variant", [_parse_type(a, where) for a in args])
        if head == "std::map" and len(args) == 2 and \
                args[0] == "std::string":
            return _Type("map", [_parse_type(args[1], where)])
        raise ResultSyntaxError(f"{where}: '{t}' is not a result type "
                                "(the table in src/remote/RpcResult.h)")
    if t in INTS:
        return _Type("scalar", text="int")
    if t in SCALARS:
        return _Type("scalar", text=SCALARS[t])
    if re.fullmatch(r"(?:remote::)?[A-Z][A-Za-z0-9_]*", t):
        return _Type("struct", text=t.split("::")[-1])
    raise ResultSyntaxError(f"{where}: '{t}' is not a result type "
                            "(the table in src/remote/RpcResult.h)")


def _is_union(t):
    return t.kind in ("variant", "nullable")


class Results:
    """Every result struct of the headers, and the column text of each."""

    def __init__(self, paths=None):
        if paths is None:
            paths = sorted(os.path.join(RESULTS, f) for f in os.listdir(RESULTS)
                           if f.endswith(".h"))
        self.structs = {}
        for p in paths:
            with open(p) as f:
                self._read(p, f.read())
        for name, s in self.structs.items():
            if s["macro"] is None:
                raise ResultSyntaxError(
                    f"{s['where']}: struct {name} has no LOBOLE_RESULT")
        self._cache = {}

    # --- reading ---------------------------------------------------------

    def _read(self, path, src):
        rel = os.path.relpath(path, ROOT)
        bare = _strip_comments(src)
        i, n = 0, len(bare)

        def line_of(pos):
            return bare.count("\n", 0, pos) + 1

        depth_ns = 0
        while i < n:
            if bare[i].isspace():
                i += 1
                continue
            where = f"{rel}:{line_of(i)}"
            rest = bare[i:]
            m = re.match(r'#\s*(pragma once|include\s*(?:"[^"\n]*"|<[^>\n]*>))',
                         rest)
            if m:
                i += m.end()
                continue
            m = re.match(r"namespace\s+remote\s*\{", rest)
            if m:
                depth_ns += 1
                i += m.end()
                continue
            if rest.startswith("}") and depth_ns > 0:
                depth_ns -= 1
                i += 1
                continue
            m = re.match(r"struct\s+([A-Za-z_]\w*)\s*(?::\s*(?:public\s+)?"
                         r"((?:remote::)?[A-Za-z_]\w*)\s*)?\{", rest)
            if m:
                close = bare.find("};", i + m.end())
                if close < 0 or "{" in bare[i + m.end():close]:
                    raise ResultSyntaxError(
                        f"{where}: struct {m.group(1)} is not closed by `}};` "
                        "with nothing nested in it")
                self._struct(m.group(1), (m.group(2) or "").split("::")[-1]
                             or None, bare[i + m.end():close], where,
                             lambda off, base=i + m.end(): f"{rel}:"
                             f"{line_of(base + off)}")
                i = close + 2
                continue
            m = MACRO_RE.match(rest)
            if m:
                close = bare.find(")", i + m.end())
                if close < 0:
                    raise ResultSyntaxError(f"{where}: unclosed macro")
                args = [a.strip() for a in bare[i + m.end():close].split(",")]
                self._macro(m.group(1) or "", args, where)
                i = close + 1
                continue
            line = bare[i:bare.find("\n", i) if "\n" in bare[i:] else n]
            raise ResultSyntaxError(
                f"{where}: a results header holds result structs and their "
                f"macros only; this is not one: {line.strip()[:70]}")

    def _struct(self, name, base, body, where, line_at):
        if name in self.structs:
            raise ResultSyntaxError(
                f"{where}: struct {name} is declared twice "
                f"(also {self.structs[name]['where']})")
        members, off = [], 0
        for stmt in body.split(";"):
            here = line_at(off + len(stmt) - len(stmt.lstrip()))
            off += len(stmt) + 1
            s = " ".join(stmt.split())
            if not s:
                continue
            m = re.fullmatch(r"(.+?)\s+([A-Za-z_]\w*)\s*(?:=\s*[^=].*|\{\})?",
                             s)
            if not m or m.group(1).endswith(","):
                raise ResultSyntaxError(
                    f"{here}: '{s}' is not one `Type name;` member")
            members.append((m.group(2), _parse_type(m.group(1), here), here))
        self.structs[name] = {"base": base, "members": members,
                              "where": where, "macro": None}

    def _macro(self, kind, args, where):
        if not args or not args[0]:
            raise ResultSyntaxError(f"{where}: a result macro names its struct")
        name = args[0]
        s = self.structs.get(name)
        if s is None:
            raise ResultSyntaxError(
                f"{where}: LOBOLE_RESULT{kind}({name}, ...) before (or "
                f"without) its struct in this file")
        if s["macro"] is not None:
            raise ResultSyntaxError(f"{where}: {name} has two result macros")
        fields = args[1:]
        if kind == "_EXTENDS":
            if not fields or fields[0] != s["base"]:
                raise ResultSyntaxError(
                    f"{where}: LOBOLE_RESULT_EXTENDS({name}, BASE, ...) names "
                    f"the base the struct derives from ({s['base']})")
            fields = fields[1:]
        elif s["base"]:
            raise ResultSyntaxError(
                f"{where}: {name} derives from {s['base']}: "
                "LOBOLE_RESULT_EXTENDS")
        declared = [m[0] for m in s["members"]]
        own = [m for m in declared if not (kind == "_OPEN" and m == "more")]
        tail = None
        if kind == "_OPEN":
            more = [m for m in s["members"] if m[0] == "more"]
            if not more or more[0][1].kind != "scalar" or \
                    more[0][1].text not in ("object", "feature"):
                raise ResultSyntaxError(
                    f"{where}: an open result keeps its other keys in "
                    "`remote::FreeObject more;` (or, a feature's, "
                    "`remote::FeatureParams more;`)")
            tail = "*feature" if more[0][1].text == "feature" else "*"
        for m in s["members"]:
            if m[1].kind == "scalar" and m[1].text == "feature" and \
                    not (kind == "_OPEN" and m[0] == "more"):
                raise ResultSyntaxError(
                    f"{m[2]}: remote::FeatureParams is an open result's "
                    "`more`, not a member")
        if sorted(fields) != sorted(own) or len(set(fields)) != len(fields):
            raise ResultSyntaxError(
                f"{where}: {name}'s field list ({', '.join(fields)}) is not "
                f"its members ({', '.join(own)}): a member left out would "
                "never be answered, one named twice answered twice")
        s["macro"] = {"kind": kind, "fields": fields, "tail": tail}

    # --- the column text -------------------------------------------------

    def _type_text(self, t, where):
        if t.kind == "scalar":
            return t.text
        if t.kind == "struct":
            if t.text not in self.structs:
                raise ResultSyntaxError(
                    f"{where}: '{t.text}' is no result struct of "
                    "src/remote/results/")
            return "{" + self.column(t.text) + "}"
        if t.kind == "optional":
            raise ResultSyntaxError(
                f"{where}: std::optional is a member's (key?:T), not nested")
        if t.kind == "nullable":
            if _is_union(t.args[0]):
                raise ResultSyntaxError(f"{where}: a Nullable of a union")
            return self._type_text(t.args[0], where) + "|null"
        if t.kind in ("vector", "array"):
            if _is_union(t.args[0]):
                raise ResultSyntaxError(
                    f"{where}: the row grammar has no array of a union")
            dim = "[]" if t.kind == "vector" else f"[{t.n}]"
            return self._type_text(t.args[0], where) + dim
        if t.kind == "variant":
            return "|".join(self._type_text(a, where) for a in t.args)
        if t.kind == "map":
            return "{*:" + self._type_text(t.args[0], where) + "}"
        raise AssertionError(t.kind)

    def _raw_fields(self, name):
        """[(key, required, _Type, where)] of a struct, a base's first."""
        s = self.structs[name]
        out = list(self._raw_fields(s["base"])) if s["base"] else []
        members = {m[0]: m for m in s["members"]}
        for f in s["macro"]["fields"]:
            _, t, where = members[f]
            key = f[:-1] if len(f) > 1 and f.endswith("_") else f
            if t.kind == "optional":
                out.append((key, False, t.args[0], where))
            else:
                out.append((key, True, t, where))
        return out

    def fields(self, name):
        """[(key, required, type text)] of a struct, a base's first."""
        return [(k, req, self._type_text(t, where))
                for k, req, t, where in self._raw_fields(name)]

    def field_specs(self, name):
        """[(key, required, _Type)] of a struct, a base's first."""
        return [(k, req, t) for k, req, t, _ in self._raw_fields(name)]

    def is_open(self, name):
        return self.structs[name]["macro"]["kind"] == "_OPEN"

    def open_tail(self, name):
        """`*`, `*feature` or None: what an open struct's column ends in."""
        return self.structs[name]["macro"]["tail"]

    def column(self, name):
        """The struct's `returns` text, as remote::result::Column<T> makes
        it."""
        if name not in self._cache:
            if name not in self.structs:
                raise ResultSyntaxError(
                    f"no result struct {name} in src/remote/results/")
            self._cache[name] = None  # a cycle reads as itself
            parts = [f"{k}{'' if req else '?'}:{t}"
                     for k, req, t in self.fields(name)]
            if self.is_open(name):
                parts.append(self.open_tail(name))
            self._cache[name] = ", ".join(parts)
        if self._cache[name] is None:
            raise ResultSyntaxError(f"result struct {name} contains itself")
        return self._cache[name]

    def free_fields(self):
        """[(struct, key)] of every FreeObject/AnyValue member, at any
        depth of its type (an open struct's `more` is listed too)."""
        out = []

        def free(t):
            if t.kind == "scalar":
                return t.text in ("object", "any")
            return any(free(a) for a in t.args)
        for name, s in self.structs.items():
            for m, t, _ in s["members"]:
                if free(t):
                    out.append((name, m[:-1] if m.endswith("_") and
                                len(m) > 1 else m))
        return sorted(out)


_DEFAULT = None


def results():
    """The headers of the tree, read once."""
    global _DEFAULT
    if _DEFAULT is None:
        _DEFAULT = Results()
    return _DEFAULT


def column(name):
    return results().column(name)


def row_text(name):
    """A row's `returns` text for struct `name`, as
    remote::result::CachedColumn makes it: its column, or `{}` for a struct
    with no fields (an answer with no keys)."""
    return column(name) or "{}"


if __name__ == "__main__":
    r = Results()
    for nm in sys.argv[1:] or sorted(r.structs):
        print(f"{nm}: {r.column(nm)}")
