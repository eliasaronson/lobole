#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Extract each RPC method's accepted parameter vocabulary from the source.

The vocabulary a method accepts is not written down anywhere a program can
read: `RpcParams` records it at RUNTIME, in `SeenKeys()`, but only by running
the handler, and a check that runs after the handler refuses a call it has
already carried out (cam_post wrote its G-code, then refused `_timeout`).
So the vocabulary is declared -- the MethodDoc row, which `describe` hands
out AND the dispatcher refuses unknown keys against before the handler runs
(docs/scripting/rpc.md#a-refused-call-changes-nothing) -- and then KEPT
true. This module is the "kept true" half: it reads the handlers and says
what keys each branch actually looks up, and tests/rpc_params_gate.py diffs
that against the MethodDoc tables.

Why brace-aware rather than a regex sweep: handlers group methods that share a
preamble —

    if (m == "set_occurrence_transform" || m == "set_occurrence_visible" ||
        m == "set_occurrence_fixed" || ...) {
      Occurrence* occ = state.assembly->FindById(p.at("id")...);   // all five
      if (m == "set_occurrence_transform") {
        ... p.at("transform") ...                                  // just one
      }

so `id` belongs to five methods and `transform` to one. Splitting the file at
each `m ==` mention gets 35% of branches wrong; tracking the brace depth of
each method scope gets it right, because a key belongs to whichever method
scope encloses it most tightly.
"""
import os
import re
import sys

# `p` is the RpcParams by convention in every handler; `params` appears in the
# server's own dispatch. Both spellings, so a rename shows up as a diff rather
# than as silence.
KEY_RE = re.compile(
    r'\b(?:p|params|request\.params)\s*'
    r'(?:\.\s*(?:at|value|contains)\s*\(|\[)\s*"([A-Za-z0-9_]+)"'
    r'|\bneed\s*\(\s*(?:p|params)\s*,\s*"([A-Za-z0-9_]+)"')
# A key read so that its absence is a path, not an error: `value` (with a
# default) or `contains`. A typed row's `?` must agree with this
# (tests/rpc_params_gate.py): a key only ever read with `at()` is required.
OPT_RE = re.compile(
    r'\b(?:p|params|request\.params)\s*\.\s*(?:value|contains)\s*\(\s*'
    r'"([A-Za-z0-9_]+)"')
LITERAL_RE = re.compile(r'"((?:[^"\\]|\\.)*)"')
# A number a method sets reads `<key>` and `<key>_expr` together, through one
# helper (remote/RemoteHelpers.h ExprParam), both optional:
# docs/scripting/rpc.md#numbers-that-take-an-expression
EXPR_PARAM_RE = re.compile(
    r'\bExprParam\s*\(\s*(?:p|params)\s*,\s*"([A-Za-z0-9_]+)"')
RAW_RE = re.compile(r'\b(?:p|params)\s*\.\s*raw\s*\(\s*\)')
# Method names in a condition: `m == "x"`, and the `||` chains that group
# them. `request.method` is the second spelling: `screenshot` and
# `render_sheet` are staged asynchronously BEFORE the RpcParams path exists,
# so they match on the raw request and read `request.params` directly.
# RpcParams never sees their keys, so their written-down vocabulary is the
# only check they get -- the dispatcher's, against the row.
COND_RE = re.compile(r'\b(?:m|request\.method)\s*==\s*"([A-Za-z0-9_]+)"')
# Two escape hatches, both greppable so the exceptions stay a visible list:
#   // rpc-params: opaque        — the vocabulary is genuinely free-form
#   // rpc-params: a, b, c       — these keys too, read somewhere the scanner
#                                  cannot see (a lambda taking the key as an
#                                  argument, a helper in another file)
OPT_OUT = "rpc-params: opaque"
EXTRA_RE = re.compile(r'rpc-params:\s*([a-z0-9_]+(?:\s*,\s*[a-z0-9_]+)*)\s*$',
                      re.M)
# A branch that hands its params to a function is a branch whose vocabulary
# this scanner CANNOT read: everything the helper does with them is invisible
# here, and the row beside the branch then describes a fraction of what the
# method accepts. That is not hypothetical -- `add_cam_op` reads fourteen of
# its twenty-two keys inside ApplyOpFields, the row listed the other eight,
# and this gate was satisfied by the mismatch because it compares the row
# against what it can SEE. The generated SDK builds from the row and refuses
# the rest, so `tabs` was documented in prose and unreachable through it.
#
# A hand-off to a function in these files that takes the RpcParams is now
# FOLLOWED (see `_helpers` below): its reads are the branch's reads. Anything
# else must be ANNOTATED: `// rpc-params: a, b, c` for keys the scanner cannot
# see -- read before the branch (a dispatcher's preamble), through a lambda's
# argument, or by a constructor -- or `// rpc-params: none`. The annotation
# is a claim a human makes and a reader can check; silence is not. Following
# the helpers removed 22 of them.
#
# Every call is looked at, nested ones too: `remote::Answer(Helper(p))` hands
# the params to Helper, which a regex taking `name(args)` whole read as
# Answer's argument list `Helper(p` and never saw.
CALL_RE = re.compile(r'\b([A-Za-z_][A-Za-z0-9_:]*)\s*\(')


def _calls(text):
    """(callee, [top-level argument texts], position) for every call in
    `text`, nested calls included. A call whose argument list crosses a `;`,
    `{` or `}` (a lambda, a statement) is skipped, as before."""
    for m in CALL_RE.finditer(text):
        depth, k, n = 0, m.end() - 1, len(text)
        args, start, ok = [], m.end(), False
        while k < n:
            c = text[k]
            if c in ';{}':
                break
            if c in '([':
                depth += 1
            elif c in ')]':
                depth -= 1
                if depth == 0:
                    args.append(text[start:k])
                    ok = True
                    break
            elif c == ',' and depth == 1:
                args.append(text[start:k])
                start = k + 1
            k += 1
        if ok:
            yield m.group(1), [a.strip() for a in args], m.start()


def _hands_params(args):
    return any(re.fullmatch(r'(?:const\s+)?(?:p|params)', a) for a in args)


# Not a hand-off: the readers themselves, and the scanner's own idioms.
HANDOFF_SKIP = {"if", "while", "for", "switch", "return", "need", "sizeof",
                "ExprParam"}


def _strip(src):
    """Blank out comments and string literals, preserving offsets so the
    positions we compute still index into the ORIGINAL text. A method name
    inside a comment or an error message must not read as a branch."""
    out = list(src)
    i, n = 0, len(src)
    while i < n:
        c = src[i]
        if c == '/' and i + 1 < n and src[i + 1] == '/':
            j = src.find('\n', i)
            j = n if j < 0 else j
            for k in range(i, j):
                out[k] = ' '
            i = j
        elif c == '/' and i + 1 < n and src[i + 1] == '*':
            j = src.find('*/', i + 2)
            j = n if j < 0 else j + 2
            for k in range(i, j):
                out[k] = ' '
            i = j
        elif c == '"' or (c == "'" and not (i and (src[i - 1].isalnum() or
                                                    src[i - 1] == '_'))):
            # A literal is skipped whole (a `'"'` is not a string's start).
            j = i + 1
            while j < n and src[j] != c:
                j += 2 if src[j] == '\\' else 1
            i = j + 1
        else:
            i += 1
    return ''.join(out)


def scan_source(src):
    """{method: {"keys": sorted[str], "opaque": bool}} for one .cpp."""
    # Comments are blanked (a method name in a comment is not a branch) but
    # string literals are KEPT, because the key names and the branch names
    # both live in them. Offsets are preserved either way.
    bare = _strip(src)

    out = {}

    def note(names, key=None, opaque=False, handoff=None, annotated=False,
             literal=None, optional=None, annotated_key=None):
        for nm in names:
            e = out.setdefault(nm, {"keys": set(), "opaque": False,
                                    "handoff": set(), "annotated": False,
                                    "literals": set(), "optional": set(),
                                    "annotated_keys": set()})
            if key:
                e["keys"].add(key)
            if optional:
                e["optional"].add(optional)
            if annotated_key:
                e["annotated_keys"].add(annotated_key)
            if literal:
                e["literals"].add(literal)
            if opaque:
                e["opaque"] = True
            if handoff:
                e["handoff"].add(handoff)
            if annotated:
                e["annotated"] = True

    # For each match, the innermost enclosing method scope.
    scopes = _scopes(bare)
    for mm in KEY_RE.finditer(bare):
        owner = _innermost(scopes, mm.start())
        if owner:
            note(owner, key=mm.group(1) or mm.group(2))
    for mm in OPT_RE.finditer(bare):
        owner = _innermost(scopes, mm.start())
        if owner:
            note(owner, optional=mm.group(1))
    for mm in EXPR_PARAM_RE.finditer(bare):
        owner = _innermost(scopes, mm.start())
        if owner:
            for k in (mm.group(1), mm.group(1) + "_expr"):
                note(owner, key=k)
                note(owner, optional=k)
    for mm in RAW_RE.finditer(bare):
        owner = _innermost(scopes, mm.start())
        if owner:
            note(owner, opaque=True)
    # Every string literal in the branch, which is where a RESPONSE key is
    # written. Deliberately generous — prose in an error message lands here
    # too — because tests/rpc_returns_gate.py only asks whether a declared
    # key appears at all, never whether an emitted one was declared: a
    # response nests, and this cannot tell a top-level key from a leaf.
    for mm in LITERAL_RE.finditer(bare):
        owner = _innermost(scopes, mm.start())
        if owner:
            note(owner, literal=mm.group(1))
    # The two escape hatches. `opaque` first, so a branch marked opaque is
    # not also parsed as a key list.
    for mm in re.finditer(re.escape(OPT_OUT), src):
        owner = _innermost(scopes, mm.start())
        if owner:
            note(owner, opaque=True)
    for mm in EXTRA_RE.finditer(src):
        if mm.group(1).strip() == "opaque":
            continue
        owner = _innermost(scopes, mm.start())
        if not owner:
            continue
        note(owner, annotated=True)
        # `none` is an annotation with no keys: the helper reads none of them.
        if mm.group(1).strip() == "none":
            continue
        for k in (x.strip() for x in mm.group(1).split(",")):
            note(owner, key=k, annotated_key=k)
    # Who hands the params to a helper, and to which one.
    for callee, args, pos in _calls(_blank_literals(bare)):
        if callee in HANDOFF_SKIP or not _hands_params(args):
            continue
        owner = _innermost(scopes, pos)
        if owner:
            note(owner, handoff=callee)
    # A branch with no keys at all is a real answer (a parameterless method),
    # so make sure every named method appears even when it read nothing.
    for names, _s, _e in scopes:
        note(names)
    return {k: {"keys": sorted(v["keys"]), "opaque": v["opaque"],
                "handoff": sorted(v["handoff"]), "annotated": v["annotated"],
                "literals": sorted(v["literals"]),
                "optional": sorted(v["optional"]),
                "annotated_keys": sorted(v["annotated_keys"])}
            for k, v in out.items()}


def _blank_literals(bare):
    """`bare` with the INSIDE of every string and character literal blanked,
    offsets kept: a brace, a `;` or an `if (` in a message is not code. The
    quotes stay, so a condition's `m == "x"` is still found in `bare` at the
    same offsets."""
    out = list(bare)
    i, n = 0, len(bare)
    while i < n:
        c = bare[i]
        if c == '"' or (c == "'" and not (i and (bare[i - 1].isalnum() or
                                                  bare[i - 1] == '_'))):
            j = i + 1
            while j < n and bare[j] != c and bare[j] != '\n':
                j += 2 if bare[j] == '\\' else 1
            for k in range(i + 1, min(j, n)):
                out[k] = ' '
            i = j + 1
        else:
            i += 1
    return ''.join(out)


def _scopes(bare):
    """[(names, start, end)] for every method scope, by brace matching on
    the code alone (literals blanked); the method names come from `bare`."""
    code = _blank_literals(bare)
    out, stack, depth = [], [], 0
    pending = None
    i, n = 0, len(code)
    while i < n:
        c = code[i]
        if c == '{':
            depth += 1
            if pending:
                # The scope starts at its `if`, so a key the CONDITION reads
                # (`m == "x" && p.contains("part")`) is the method's too.
                stack.append((pending[0], pending[1], depth))
                pending = None
        elif c == '}':
            while stack and stack[-1][2] == depth:
                names, start, _ = stack.pop()
                out.append((names, start, i))
            depth -= 1
        elif c == ';':
            # A braceless `if (m == "x") return ...;` opens no scope; it
            # must not claim the next block it happens to precede.
            pending = None
        elif c == 'i' and code.startswith('if', i) and \
                not (i and (code[i - 1].isalnum() or code[i - 1] == '_')):
            j = code.find('(', i)
            if j >= 0:
                d, k = 0, j
                while k < n:
                    if code[k] == '(':
                        d += 1
                    elif code[k] == ')':
                        d -= 1
                        if d == 0:
                            break
                    k += 1
                names = COND_RE.findall(bare[j:k + 1])
                if names:
                    pending = (names, i)
                i = k
        i += 1
    while stack:
        names, start, _ = stack.pop()
        out.append((names, start, n))
    return out


def _innermost(scopes, pos):
    best = None
    for names, start, end in scopes:
        if start <= pos <= end:
            if best is None or start > best[1]:
                best = (names, start)
    return best[0] if best else None


# Helpers the scanner FOLLOWS instead of trusting an annotation for: every
# function in the scanned files that takes an `RpcParams&` and is not itself a
# dispatcher (no `m == "..."` branch inside it). A branch that hands its params
# to one reads what the helper reads, recursively. The annotation route failed
# in exactly the way it can: `ApplyOpFields` gained four fields, its
# annotation did not, the gate compared the row to the stale annotation and
# passed, and the generated SDK refused all four
# (docs/cam/operations.md#the-capability-table-and-the-field-table).
#
# A helper that loops over a TABLE of keys reads the table's keys too. Named
# here, because a loop over rows is not a string the scanner can see.
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TABLE_HELPERS = {
    "ApplyOpFields": os.path.join(_ROOT, "src", "core", "cam",
                                  "CamOpFields.cpp"),
}
TABLE_KEY_RE = re.compile(r'\{"([a-z0-9_]+)",\s*OpField::')
HELPER_DEF_RE = re.compile(
    r'\b([A-Za-z_][A-Za-z0-9_]*)\s*\(([^;{}()]*?\bRpcParams\s*&\s*'
    r'(?:p|params)\b[^;{}()]*)\)\s*(?:const\s*)?\{')


def _body_end(bare, open_brace):
    depth, i = 0, open_brace
    while i < len(bare):
        if bare[i] == '{':
            depth += 1
        elif bare[i] == '}':
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return len(bare)


def _helpers(sources):
    """{name: {"keys", "opaque", "calls"}} for every non-dispatcher function
    taking RpcParams&, across `sources`."""
    found = {}
    for src in sources:
        bare = _strip(src)
        for m in HELPER_DEF_RE.finditer(bare):
            name = m.group(1)
            if name in HANDOFF_SKIP:
                continue
            end = _body_end(bare, m.end() - 1)
            body = bare[m.end():end]
            if COND_RE.search(body):
                continue  # a dispatcher: its branches are scanned as methods
            e = found.setdefault(name, {"keys": set(), "opaque": False,
                                        "calls": set(), "optional": set(),
                                        "literals": set()})
            for km in KEY_RE.finditer(body):
                e["keys"].add(km.group(1) or km.group(2))
            for km in EXPR_PARAM_RE.finditer(body):
                for k in (km.group(1), km.group(1) + "_expr"):
                    e["keys"].add(k)
                    e["optional"].add(k)
            for km in OPT_RE.finditer(body):
                e["optional"].add(km.group(1))
            # The literals it compares against, as a branch's are.
            for km in LITERAL_RE.finditer(body):
                e["literals"].add(km.group(1))
            e["opaque"] = e["opaque"] or bool(RAW_RE.search(body))
            for callee, args, _pos in _calls(body):
                callee = callee.split("::")[-1]
                if callee != name and _hands_params(args):
                    e["calls"].add(callee)
    for name, table_path in TABLE_HELPERS.items():
        if name not in found:
            raise SystemExit(f"rpc_params_scan: table helper {name} not found")
        with open(table_path) as f:
            table = TABLE_KEY_RE.findall(f.read())
        if not table:
            raise SystemExit(f"rpc_params_scan: no table rows in "
                             f"{table_path} -- did the op-field table move?")
        found[name]["keys"].update(table)
        found[name]["optional"].update(table)  # a field is set if present
        found[name].setdefault("literals", set())
    return found


def _resolve(helpers, name, seen=None):
    """A helper's keys, opacity, optionally-read keys and literals,
    following the helpers it calls."""
    seen = set() if seen is None else seen
    if name in seen or name not in helpers:
        return set(), False, set(), set()
    seen.add(name)
    h = helpers[name]
    keys, opaque, optional = set(h["keys"]), h["opaque"], set(h["optional"])
    literals = set(h.get("literals", ()))
    for c in h["calls"]:
        k, o, opt, lit = _resolve(helpers, c, seen)
        keys |= k
        opaque = opaque or o
        optional |= opt
        literals |= lit
    return keys, opaque, optional, literals


def scan_files(paths):
    merged = {}
    sources = []
    for path in paths:
        with open(path) as f:
            sources.append(f.read())
    # A helper may live beside the handlers in a file that holds no method
    # (src/remote/ElementQuery.cpp, the one element selector): its reads are
    # still the branch's, so every .cpp in the handlers' directories is read
    # for helpers, and only the given paths for branches.
    helper_sources = list(sources)
    for d in sorted({os.path.dirname(os.path.abspath(x)) for x in paths}):
        for f in sorted(os.listdir(d)):
            full = os.path.join(d, f)
            if f.endswith(".cpp") and full not in {os.path.abspath(x)
                                                   for x in paths}:
                with open(full) as fh:
                    helper_sources.append(fh.read())
    helpers = _helpers(helper_sources)
    for src in sources:
        for name, info in scan_source(src).items():
            e = merged.setdefault(name, {"keys": set(), "opaque": False,
                                         "handoff": set(),
                                         "annotated": False,
                                         "literals": set(),
                                         "optional": set(),
                                         "annotated_keys": set()})
            e["keys"].update(info["keys"])
            e["literals"].update(info.get("literals", ()))
            e["optional"].update(info.get("optional", ()))
            e["annotated_keys"].update(info.get("annotated_keys", ()))
            e["opaque"] = e["opaque"] or info["opaque"]
            e["handoff"].update(info["handoff"])
            e["annotated"] = e["annotated"] or info["annotated"]
            for h in info["handoff"]:
                h = h.split("::")[-1]
                if h in helpers:
                    keys, opaque, optional, lits = _resolve(helpers, h)
                    e["keys"].update(keys)
                    e["optional"].update(optional)
                    e["literals"].update(lits)
                    e["opaque"] = e["opaque"] or opaque
                    e["annotated"] = True
    # "optional": keys some path reads with value()/contains(), so their
    # absence is a path; "annotated_keys": keys only an annotation names,
    # whose way of being read the scanner cannot see.
    return {k: {"keys": sorted(v["keys"]), "opaque": v["opaque"],
                "handoff": sorted(v["handoff"]), "annotated": v["annotated"],
                "literals": sorted(v["literals"]),
                "optional": sorted(v["optional"]),
                "annotated_keys": sorted(v["annotated_keys"])}
            for k, v in sorted(merged.items())}


if __name__ == "__main__":
    for name, info in scan_files(sys.argv[1:]).items():
        mark = " (opaque)" if info["opaque"] else ""
        print(f"{name}: {', '.join(info['keys']) or '-'}{mark}")
