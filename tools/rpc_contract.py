# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The typed MethodDoc `params` and `returns` columns, read in Python.

The twin of src/remote/RpcContract.{h,cpp}
(docs/scripting/rpc.md#typed-contracts): the generator types the SDK from it
(tools/generate_rpc_contracts.py) and the gates check rows with it, all
without a running app. tests/rpc_contracts_smoke.py holds this reading of
every row equal to the server's `request_schema`.

    "feature_id?:int>=0, feature:object, type?:@mate_types, mode?:'a'|'b'"

`key^group:type` puts a key in a choice: exactly one key of the group is
given (`face^place:object, frame^place:int`), and the schema says so as
`oneOf` [{required: [face]}, {required: [frame]}].

A `returns` column is the same grammar plus object literals, which a
response nests and a request does not: `bodies:{name:string,
volume_mm3:number}[]`, and `{..., *}` for an object that carries more keys
than it lists (a feature's per-type fields), and `{*:T}` for a map, an
object whose keys are names the caller chose. The server publishes the
column as written; this is its one reader (parse_result_column,
result_schema), and rpc_contracts_smoke and every strict client
(lobole.client) hold the app's answers to it.
"""
import re

BASES = ("int", "number", "bool", "string", "object", "null", "any",
         "revision")

# The tail of an object that carries more keys than it lists: `*`, any keys
# (open), or `*feature`, the keys of the feature type its `type` names
# (kFeatureTypes' contract, docs/scripting/rpc.md#typed-feature-specs).
OPEN_TAILS = {"*": True, "*feature": "feature"}


class ContractSyntaxError(ValueError):
    pass


def split_top(s, sep):
    """Split outside 'literals' and {object literals} (which may hold the
    separator)."""
    out, cur, quoted, depth = [], [], False, 0
    for c in s:
        if c == "'":
            quoted = not quoted
        elif not quoted and c == "{":
            depth += 1
        elif not quoted and c == "}":
            depth -= 1
        if c == sep and not quoted and depth == 0:
            out.append("".join(cur))
            cur = []
            continue
        cur.append(c)
    out.append("".join(cur))
    return out


_ALT_RE = re.compile(
    r"^([a-z]+)((?:(?:>=|<=|>|<)-?[0-9.eE+-]+)*)(\[(\d*)\])?((?:\[\d*\])*)$")
_RANGE_RE = re.compile(r"(>=|<=|>|<)(-?[0-9.eE+-]+)")


_OBJ_RE = re.compile(r"^\{(.*)\}(\[(\d*)\])?((?:\[\d*\])*)$", re.S)


def _outer(key, suffix, objects):
    """The array levels past the first (`string[][]`), innermost first: a
    result's, which nests where a request does not."""
    dims = re.findall(r"\[(\d*)\]", suffix or "")
    if dims and not objects:
        raise ContractSyntaxError(
            f"contract key '{key}': a nested array is a result's, not a "
            "request's")
    return [int(d) if d else None for d in dims]


def _alt(key, a, objects=False):
    if not a:
        raise ContractSyntaxError(f"contract key '{key}': an empty type")
    if a[0] == "{":
        m = _OBJ_RE.match(a)
        if not objects:
            raise ContractSyntaxError(
                f"contract key '{key}': an object literal is a result's, "
                "not a request's")
        if not m:
            raise ContractSyntaxError(
                f"contract key '{key}': bad object literal {a}")
        shape = {"kind": "object_lit", "array": m.group(2) is not None,
                 "length": int(m.group(3)) if m.group(3) else None,
                 "outer": _outer(key, m.group(4), objects)}
        inner = m.group(1).strip()
        mm = re.match(r"^\*\s*:(.*)$", inner, re.S)
        if mm:
            # A map {*:T}: an object keyed by names the caller chose.
            values = [_alt(key, v.strip(), objects)
                      for v in split_top(mm.group(1).strip(), "|")]
            return {**shape, "entries": [], "open": False, "map": values}
        return {**shape, **_entries(m.group(1), objects=True)}
    if a[0] == "'":
        if len(a) < 2 or a[-1] != "'":
            raise ContractSyntaxError(
                f"contract key '{key}': unterminated literal {a}")
        return {"kind": "literal", "text": a[1:-1]}
    if a[0] == "@":
        if not re.fullmatch(r"[a-z_]+", a[1:]):
            raise ContractSyntaxError(
                f"contract key '{key}': vocabulary '{a[1:]}' is not a "
                f"describe key")
        return {"kind": "vocab", "text": a[1:]}
    m = _ALT_RE.match(a)
    if not m or m.group(1) not in BASES:
        raise ContractSyntaxError(f"contract key '{key}': bad type '{a}'")
    alt = {"kind": m.group(1), "array": m.group(3) is not None,
           "length": int(m.group(4)) if m.group(4) else None}
    outer = _outer(key, m.group(5), objects)
    if outer:
        alt["outer"] = outer
    for op, num in _RANGE_RE.findall(m.group(2)):
        if alt["kind"] not in ("int", "number"):
            raise ContractSyntaxError(
                f"contract key '{key}': a range applies to int or number")
        v = float(num)
        if op.startswith(">"):
            alt["min"], alt["min_exclusive"] = v, op == ">"
        else:
            alt["max"], alt["max_exclusive"] = v, op == "<"
    return alt


def parse_column(column):
    """[{name, required, type, alts}] for a typed column, [] for "" (a method
    that takes nothing), None for an untyped one or "*"."""
    column = column.strip()
    if column == "":
        return []
    if column == "*":
        return None
    entries = [e.strip() for e in split_top(column, ",")]
    if not any(":" in e for e in entries):
        return None
    return _entries(column)["entries"]


def parse_result_column(column):
    """A typed `returns` column: {entries, open}. Raises ContractSyntaxError
    when empty or not every entry is `key:type`."""
    column = column.strip()
    if column == "{}":
        # An answer with no keys: a struct with no fields (remote::Done).
        return {"entries": [], "open": False}
    entries = [e.strip() for e in split_top(column, ",")] if column else []
    if not entries:
        raise ContractSyntaxError("returns column is empty")
    for e in entries:
        if e not in OPEN_TAILS and \
                not re.match(r"^[A-Za-z_][A-Za-z0-9_]*\??\s*:", e):
            raise ContractSyntaxError(
                f"returns entry '{e}' is not 'key:type'")
    return _entries(column, objects=True)


def _entries(column, objects=False):
    entries = [e.strip() for e in split_top(column, ",")]
    is_open = False
    if objects and entries and entries[-1] in OPEN_TAILS:
        is_open = OPEN_TAILS[entries[-1]]
        entries = entries[:-1]
    params, seen = [], set()
    for e in entries:
        name, sep, typ = e.partition(":")
        name = name.strip()
        # `key^group`: exactly one of the group's keys is given (a cam is
        # placed by `face` OR `frame`), each optional on its own.
        group = None
        if "^" in name:
            name, _, group = name.partition("^")
            name, group = name.strip(), group.strip()
            if not re.fullmatch(r"[a-z_]+", group or ""):
                raise ContractSyntaxError(
                    f"contract key '{name}': '^' names no group")
        required = not name.endswith("?") and group is None
        name = name.rstrip("?").strip()
        if not name:
            raise ContractSyntaxError(f"contract entry '{e}' names no key")
        if not sep:
            raise ContractSyntaxError(
                f"contract key '{name}': untyped in a typed row")
        if name in seen:
            raise ContractSyntaxError(f"contract key '{name}': listed twice")
        seen.add(name)
        typ = typ.strip()
        params.append({"name": name, "required": required, "type": typ,
                       **({"one_of": group} if group else {}),
                       "alts": [_alt(name, a.strip(), objects)
                                for a in split_top(typ, "|")]})
    return {"entries": params, "open": is_open}


def one_of_groups(params):
    """{group: [key, ...]} of a contract's `key^group` entries, in order:
    exactly one key of each group is given."""
    groups = {}
    for p in params:
        if p.get("one_of"):
            groups.setdefault(p["one_of"], []).append(p["name"])
    for g, keys in groups.items():
        if len(keys) < 2:
            raise ContractSyntaxError(
                f"contract group '^{g}' has one key ({keys[0]}): a choice "
                "needs two")
    return groups


def revision_schema():
    ident = {"type": "integer", "minimum": 0, "maximum": 9007199254740991.0}
    return {"type": "object",
            "properties": {"session": {"type": "string", "minLength": 1},
                           "part_id": ident, "instance": ident,
                           "version": ident},
            "required": ["session", "part_id", "instance", "version"],
            "additionalProperties": False}


def _alt_schema(alt, vocab):
    k = alt["kind"]
    if k == "object_lit" and alt.get("map") is not None:
        s = {"type": "object",
             "additionalProperties": _alts_schema(alt["map"], vocab)}
    elif k == "object_lit":
        s = _object_schema(alt["entries"], alt["open"], vocab)
    elif k == "vocab":
        if vocab is None or alt["text"] not in vocab:
            raise ContractSyntaxError(f"no vocabulary '{alt['text']}'")
        s = {"type": "string", "enum": list(vocab[alt["text"]])}
    elif k == "literal":
        s = {"type": "string", "enum": [alt["text"]]}
    elif k == "revision":
        s = revision_schema()
    elif k == "any":
        s = {}
    else:
        s = {"type": {"int": "integer", "bool": "boolean"}.get(k, k)}
    if "min" in alt:
        s["exclusiveMinimum" if alt["min_exclusive"] else "minimum"] = alt["min"]
    if "max" in alt:
        s["exclusiveMaximum" if alt["max_exclusive"] else "maximum"] = alt["max"]
    if not alt.get("array"):
        return s
    arr = {"type": "array", "items": s}
    if alt["length"] is not None:
        arr["minItems"] = arr["maxItems"] = alt["length"]
    for n in alt.get("outer") or []:
        arr = {"type": "array", "items": arr}
        if n is not None:
            arr["minItems"] = arr["maxItems"] = n
    return arr


def request_schema(params, vocab):
    """The JSON Schema the server publishes for this contract."""
    return _object_schema(params, False, vocab)


def envelope_schema():
    """What the dispatcher puts on ANY answer, whatever its row says: the
    struct `remote::Envelope` (src/remote/results/CommonResults.h), read
    as the binary reads it -- the cross-part links the gate before the call
    brought up to date (docs/modeling/derived.md#reporting)."""
    from rpc_results_scan import column
    parsed = parse_result_column(column("Envelope"))
    return _object_schema(parsed["entries"], False, None)["properties"]


def result_schema(parsed, vocab):
    """The JSON Schema an answer is held to, from parse_result_column."""
    out = _object_schema(parsed["entries"], parsed["open"], vocab)
    for key, schema in envelope_schema().items():
        out["properties"].setdefault(key, schema)
    return out


def _alts_schema(in_alts, vocab):
    """A union's schema: one alternative, or anyOf them, its literals one
    enum."""
    alts, literals = [], []
    for a in in_alts:
        if a["kind"] == "literal":
            literals.append(a["text"])
            continue
        if literals:
            alts.append({"type": "string", "enum": literals})
            literals = []
        alts.append(_alt_schema(a, vocab))
    if literals:
        alts.append({"type": "string", "enum": literals})
    return alts[0] if len(alts) == 1 else {"anyOf": alts}


def feature_contracts():
    """{type: whole contract column} from kFeatureTypes' rows
    (docs/scripting/rpc.md#typed-feature-specs), each with its `type` and
    the keys every spec may carry, as the server composes it
    (FeatureContractColumn)."""
    global _FEATURE_CONTRACTS
    if _FEATURE_CONTRACTS is not None:
        return _FEATURE_CONTRACTS
    import os
    from method_doc_scan import literal
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "src/core/io/Serialization.h")) as f:
        header = f.read()
    m = re.search(r"kFeatureCommonContract\s*=\s*(.*?);", header, re.S)
    if not m:
        raise SystemExit("no kFeatureCommonContract in Serialization.h")
    common = literal(m.group(1))
    with open(os.path.join(root, "src/core/io/SerializeFeatures.cpp")) as f:
        src = f.read()
    table = src[src.index("kFeatureTypes[] = {"):]
    table = table[:table.index("\n};")]
    out = {}
    # A row's version is a number, or the pending constant on a branch
    # whose format bump has not landed (docs/versioning/format.md). Spelt
    # in two halves: the landing (tools/format-version.py) numbers that
    # constant on every line a branch adds, and once numbered here the
    # pattern stopped matching the next branch's rows.
    pending = "kVersion" + "NEXT"
    for m in re.finditer(r'\{\s*"([A-Za-z0-9]+)",\s*(?:\d+|' + pending +
                         r'\d*),((?:\s*"(?:[^"\\]|\\.)*")+)'
                         r'\s*,((?:\s*"(?:[^"\\]|\\.)*")+)\s*\}', table):
        out[m.group(1)] = (f"type:'{m.group(1)}', {common}, "
                           + literal(m.group(3)))
    _FEATURE_CONTRACTS = out
    return out


_FEATURE_CONTRACTS = None


def state_feature_contracts():
    """{type: contract column} of what get_state answers of a feature: its
    spec's (feature_contracts), or for a Box, Sphere or Cylinder the stored
    world-coordinate dialect an older document holds, which RemoteDispatch.cpp's
    kStoredPrimitiveContracts names (a primitive asked for now is stored as a
    Sketch and an Extrude or Revolve)."""
    import os
    from method_doc_scan import literal
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "src/remote/RemoteDispatch.cpp")) as f:
        src = f.read()
    table = src[src.index("kStoredPrimitiveContracts[] = {"):]
    table = table[:table.index("\n};")]
    with open(os.path.join(root, "src/core/io/Serialization.h")) as f:
        header = f.read()
    common = literal(re.search(r"kFeatureCommonContract\s*=\s*(.*?);",
                               header, re.S).group(1))
    out = dict(feature_contracts())
    for m in re.finditer(r'\{\s*"([A-Za-z0-9]+)",((?:\s*"(?:[^"\\]|\\.)*")+)'
                         r'\s*\}', table):
        if m.group(1) not in out:
            raise SystemExit(f"kStoredPrimitiveContracts: {m.group(1)} is "
                             "not a feature type")
        out[m.group(1)] = (f"type:'{m.group(1)}', {common}, "
                           + literal(m.group(2)))
    return out


def _feature_rows_schema(params, vocab):
    """`{..., *feature}`: one closed object per feature type, its spec's
    schema with the listed keys laid over it (the listed `type` excepted:
    the spec's names the one type), in kFeatureTypes' order."""
    listed = _object_schema(params, False, vocab)
    alts = []
    for column in state_feature_contracts().values():
        s = request_schema(parse_column(column), None)
        for key, schema in listed["properties"].items():
            if key != "type":
                s["properties"][key] = schema
        s["required"] += [k for k in listed["required"]
                          if k not in s["required"]]
        alts.append(s)
    return {"anyOf": alts}


def _object_schema(params, is_open, vocab):
    if is_open == "feature":
        return _feature_rows_schema(params, vocab)
    props, required = {}, []
    for p in params:
        props[p["name"]] = _alts_schema(p["alts"], vocab)
        if p["required"]:
            required.append(p["name"])
    out = {"type": "object", "properties": props, "required": required}
    groups = one_of_groups(params)
    if len(groups) > 1:
        raise ContractSyntaxError(
            "a contract has one '^' group: " + ", ".join(groups))
    for keys in groups.values():
        out["oneOf"] = [{"required": [k]} for k in keys]
    if not is_open:
        out["additionalProperties"] = False
    return out
