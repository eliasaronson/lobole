#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Generate the typed SDK stubs from the typed MethodDoc rows.

The rows in src/remote/Remote*.cpp are the one source
(docs/scripting/rpc.md#typed-contracts). This writes python/lobole/rpc.py:
a TypedDict of each contracted method's parameters and an `RpcSurface`
class with one typed method per contracted RPC, which `lobole.sdk.App`
inherits for a type checker only. Checked in; `--check` (ctest
`rpc_contracts_generated`) fails when it is stale. Needs no running app.
"""
import argparse
import glob
import keyword
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from method_doc_scan import literal, method_docs  # noqa: E402
from rpc_contract import (feature_contracts, one_of_groups,  # noqa: E402
                          state_feature_contracts,
                          parse_column, parse_result_column, request_schema,
                          result_schema)
from rpc_results_scan import Results  # noqa: E402

OUT = ROOT / "python/lobole/rpc.py"


def contracts():
    """{method: (column, params)} for every typed or parameterless row."""
    paths = sorted(glob.glob(str(ROOT / "src/remote/Remote*.cpp")))
    out = {}
    for name, row in sorted(method_docs(paths).items()):
        params = parse_column(row["column"] or "")
        if params is not None:
            out[name] = (row["column"], params)
    return out


def _header_literal(name):
    """A `const char* name = "..." "...";` or a `std::array` of literals in
    core/io/Serialization.h, joined or listed."""
    text = (ROOT / "src/core/io/Serialization.h").read_text()
    m = re.search(name + r"\s*=\s*\{?(.*?)\}?;", text, re.S)
    if not m:
        raise SystemExit(f"no {name} in Serialization.h")
    return m.group(1)


def results():
    """{method: (parsed returns column, struct name)} for every MethodDoc
    row (docs/scripting/rpc.md#typed-results)."""
    paths = sorted(glob.glob(str(ROOT / "src/remote/Remote*.cpp")))
    out = {}
    for name, row in sorted(method_docs(paths).items()):
        out[name] = (parse_result_column(row["returns"] or ""), row["struct"])
    return out


def _py_struct_type(t):
    if t.kind == "scalar":
        return {"int": "int", "number": "float", "bool": "bool",
                "string": "str", "object": "dict[str, Any]",
                "any": "Any"}[t.text]
    if t.kind == "struct":
        return t.text
    if t.kind == "nullable":
        return f"{_py_struct_type(t.args[0])} | None"
    if t.kind in ("vector", "array"):
        return f"list[{_py_struct_type(t.args[0])}]"
    if t.kind == "variant":
        types = []
        for a in t.args:
            pt = _py_struct_type(a)
            if pt not in types:
                types.append(pt)
        return " | ".join(types)
    if t.kind == "map":
        return f"dict[str, {_py_struct_type(t.args[0])}]"
    raise AssertionError(t.kind)


def _struct_order(res):
    """Topological order over Results().structs so every TypedDict's field
    types and base structs are defined before it."""
    order, visiting, visited = [], set(), set()

    def deps(t):
        if t.kind == "struct":
            yield t.text
        for a in t.args:
            yield from deps(a)

    def visit(name):
        if name in visited:
            return
        assert name not in visiting, f"cycle in result structs: {name}"
        visiting.add(name)
        s = res.structs[name]
        if s["base"]:
            visit(s["base"])
        for _, _, t in res.field_specs(name):
            for d in deps(t):
                visit(d)
        visiting.remove(name)
        visited.add(name)
        order.append(name)

    for name in sorted(res.structs):
        visit(name)
    return order


def _feature_rows(cls, res, features):
    """A `{..., *feature}` struct: one TypedDict per feature type, the
    struct's listed keys and the type's own spec (its `type` the one
    literal), and their union under the struct's name -- the server's
    schema, as types (rpc_contract._feature_rows_schema)."""
    listed = res.field_specs(cls)
    names = {k for k, _, _ in listed}
    lines, variants = [], []
    for ftype, column in features.items():
        name = cls + ftype
        if name in res.structs:
            raise SystemExit(f"{name}: a result struct already has the name "
                             f"the {cls} row of a {ftype} takes")
        fields = [f"    'type': Literal[{ftype!r}],"]
        for key, req, t in listed:
            if key == "type":
                continue
            pt = _py_struct_type(t)
            fields.append(f"    {key!r}: "
                          + (pt if req else f"NotRequired[{pt}]") + ",")
        for prm in parse_column(column):
            if prm["name"] in names:
                continue
            t = py_type(prm)
            # A choice (`key^group`) is one key of the group, each optional
            # on its own.
            fields.append(f"    {prm['name']!r}: "
                          + (t if prm["required"] else f"NotRequired[{t}]")
                          + ",")
        variants.append(name)
        lines += [f"{name} = TypedDict({name!r}, {{"] + fields + ["})"]
    lines.append(f"{cls} = " + " | ".join(variants))
    return lines


def _alt_type(alt):
    k = alt["kind"]
    t = {"int": "int", "number": "float", "bool": "bool", "string": "str",
         "object": "Mapping[str, Any]", "null": "None", "any": "Any",
         "revision": "Revision", "vocab": "str"}.get(k)
    if alt.get("array"):
        return f"Sequence[{t}]"
    return t


def py_type(param):
    literals = [a["text"] for a in param["alts"] if a["kind"] == "literal"]
    types = []
    if literals:
        types.append("Literal[" + ", ".join(repr(x) for x in literals) + "]")
    for a in param["alts"]:
        if a["kind"] != "literal":
            t = _alt_type(a)
            if t not in types:
                types.append(t)
    return " | ".join(types)


def title(method):
    return "".join(w.title() for w in method.split("_"))


def api_version():
    text = (ROOT / "src/remote/ApiVersion.h").read_text()
    m = re.search(r"kApiVersion\s*=\s*(\d+)\s*;", text)
    if not m:
        raise SystemExit("no kApiVersion in src/remote/ApiVersion.h")
    return int(m.group(1))


def generate():
    rows = contracts()
    lines = [
        "# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors",
        "# SPDX-License-Identifier: AGPL-3.0-or-later",
        "",
        "# Generated by tools/generate_rpc_contracts.py from the typed",
        "# MethodDoc rows (docs/scripting/rpc.md#typed-contracts). Do not edit.",
        "#",
        "# Annotations are deferred: a params dict names FeatureSpec, which is",
        "# defined after it, and only Python 3.14 defers them by itself.",
        "from __future__ import annotations",
        "",
        "from collections.abc import Mapping, Sequence",
        "from typing import Any, Literal, NotRequired, TypedDict, Unpack",
        "",
        "# The RPC surface these were generated against (src/remote/ApiVersion.h);",
        "# lobole.sdk.App warns when the app reports another.",
        f"API_VERSION = {api_version()}",
        "",
        "",
        "class Revision(TypedDict):",
        '    """A part revision: geometry_snapshot, get_state and every guarded',
        '    write return one; `expect_revision` names it."""',
        "    session: str",
        "    part_id: int",
        "    instance: int",
        "    version: int",
        "",
        "",
        "# The typed rows as written: the server parses the same text.",
        "COLUMNS: dict[str, str] = {",
    ]
    for name, (column, _) in rows.items():
        lines.append(f"    {name!r}: {column!r},")
    lines += ["}", ""]
    # The rows flagged ReadOnly (src/remote/RemoteHelpers.h): what a client
    # still sends to an instance another tree or a human started.
    paths = sorted(glob.glob(str(ROOT / "src/remote/Remote*.cpp")))
    read_only = sorted(n for n, r in method_docs(paths).items()
                       if "ReadOnly" in r["flags"])
    lines += ["",
              "# The methods that change nothing the instance holds (MethodFlag",
              "# ReadOnly): the only ones a client sends to an instance another",
              "# tree or a human started (docs/scripting/README.md",
              "# #the-instance-registry).",
              "READ_ONLY: frozenset[str] = frozenset({"]
    lines += [f"    {n!r}," for n in read_only]
    lines += ["})", ""]
    for name, (_, params) in rows.items():
        if not params:
            continue
        lines += ["", f"class {title(name)}Params(TypedDict):"]
        for p in params:
            t = py_type(p)
            # A spec typed by its feature type, or any mapping: generators
            # build specs as plain dicts, and only a spec annotated as one
            # (`ExtrudeSpec`) is checked field by field.
            if name in ("add_feature", "modify_feature") and \
                    p["name"] == "feature":
                t = "FeatureSpec | Mapping[str, Any]"
            # A key that is a Python keyword (`async`, `from`) is passed with
            # a trailing underscore, which the SDK strips (sdk.md).
            key = p["name"] + ("_" if keyword.iskeyword(p["name"]) else "")
            lines.append(f"    {key}: "
                         + (t if p["required"] else f"NotRequired[{t}]"))
    features = feature_contracts()
    lines += ["", "", "# Each feature type's spec, as add_feature and modify_feature take it",
              "# (docs/scripting/rpc.md#typed-feature-specs): its schema, the keys",
              "# get_state stamps around a spec and the old primitive keys the parser",
              "# refuses by name (neither is held to a schema), and its type.",
              "FEATURE_SCHEMAS: dict[str, dict[str, Any]] = {"]
    for name, column in features.items():
        lines.append(f"    {name!r}: {request_schema(parse_column(column), None)!r},")
    def keys(name):
        return repr(tuple(re.findall(r'"([a-z_]+)"', _header_literal(name))))
    lines += ["}",
              "FEATURE_ENVELOPE_KEYS: tuple[str, ...] = "
              + keys("kFeatureEnvelopeKeys"),
              "PRIMITIVE_RETIRED_KEYS: tuple[str, ...] = "
              + keys("kPrimitiveRetiredKeys"),
              ""]
    for name, column in features.items():
        params = parse_column(column)
        groups = one_of_groups(params)
        # A choice (`key^group`) is one TypedDict per key it can be, that key
        # required and the others absent: a dict holding none of them fits
        # no spec, so a type checker that picks a TypedDict by keys alone
        # (mypy before 2.1) leaves a partial plain dict alone.
        choices = [None] if not groups else next(iter(groups.values()))
        variants = []
        for chosen in choices:
            fields = []
            for prm in params:
                if prm.get("one_of") and prm["name"] != chosen:
                    continue
                t = py_type(prm)
                req = prm["required"] or prm["name"] == chosen
                fields.append(f"    {prm['name']!r}: "
                              + (t if req else f"NotRequired[{t}]") + ",")
            cls = name + ("".join(w.title() for w in chosen.split("_"))
                          if chosen else "") + "Spec"
            variants.append(cls)
            lines += ["", f"{cls} = TypedDict({cls!r}, {{"] + fields + ["})"]
        if len(variants) > 1:
            lines += [f"{name}Spec = " + " | ".join(variants)]
    lines += ["", "FeatureSpec = " + " | ".join(f"{n}Spec" for n in features), ""]
    typed_results = results()
    lines += ["", "", "# Each `returns` column, as the JSON Schema an answer is held to",
              "# (a strict lobole.client validates against these), and as types.",
              "RESULT_SCHEMAS: dict[str, dict[str, Any]] = {"]
    for name, (parsed, _) in typed_results.items():
        lines.append(f"    {name!r}: {result_schema(parsed, None)!r},")
    lines += ["}", ""]
    res = Results()
    for cls in _struct_order(res):
        fields = []
        for key, req, t in res.field_specs(cls):
            pt = _py_struct_type(t)
            fields.append(f"    {key!r}: "
                          + (pt if req else f"NotRequired[{pt}]") + ",")
        lines.append("")
        if res.is_open(cls) and res.open_tail(cls) == "*feature":
            lines += _feature_rows(cls, res, state_feature_contracts())
        elif fields:
            lines += [f"{cls} = TypedDict({cls!r}, {{"] + fields + ["})"]
        else:
            lines.append(f"{cls} = TypedDict({cls!r}, {{}})")
    aliases = []
    for name, (_, cls) in typed_results.items():
        alias = f"{title(name)}Result"
        if alias != cls and alias not in res.structs:
            aliases.append(f"{alias} = {cls}")
    if aliases:
        lines += ["",
                  "# Per-method result aliases where the C++ struct has a shared name."]
        lines += aliases
    lines += [
        "",
        "",
        "class RpcSurface:",
        '    """The contracted RPCs, typed. `lobole.sdk.App` inherits this for a',
        "    type checker only: at runtime every method is the generated",
        '    `describe` surface, validated against the same contract."""',
    ]
    for name in sorted(set(rows) | set(typed_results)):
        args = "self, _timeout: float | None = None"
        if name not in rows:
            args += ", **params: Any"
        elif rows[name][1]:
            args += f", **params: Unpack[{title(name)}Params]"
        ret = (typed_results[name][1] if name in typed_results
               else "dict[str, Any]")
        lines += ["", f"    def {name}({args}) -> {ret}:",
                  "        raise NotImplementedError"]
    return {OUT: "\n".join(lines) + "\n"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    stale = []
    for path, text in generate().items():
        if path.exists() and path.read_text() == text:
            continue
        if args.check:
            stale.append(os.path.relpath(path, ROOT))
        else:
            path.write_text(text)
    if stale:
        parser.exit(1, "Regenerate the RPC stubs (python3 "
                       "tools/generate_rpc_contracts.py): "
                       + ", ".join(stale) + "\n")


if __name__ == "__main__":
    main()
