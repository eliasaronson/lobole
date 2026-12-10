#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Gate: a struct-backed RPC answers its struct, and nothing goes back.

A MethodDoc row whose `returns` is `remote::Returns<T>()` has its answer
declared once, as the C++ struct T (src/remote/RpcResult.h,
docs/scripting/rpc.md#an-answer-is-a-struct): the row's text is made from
it, so the row cannot drift from the handler -- as long as the handler
answers T. This holds it to that, on the branch scanner rpc_params_gate
uses (tools/rpc_params_scan.py):

  - in the branch of a struct-backed method every `return` is
    `remote::Answer(...)` of the row's struct (a variable declared as one,
    `T{...}`, or a function declared to return one), or -- a handler that
    answers through `json& out` -- `return true`/`false` beside an
    `out = remote::Answer(...)`; and the branch writes no `json{...}`,
    `json::object()` or `x["key"] =`;
  - a row may not go from `Returns<T>()` back to a string, and the number of
    string and empty rows may only fall: both are in
    tests/rpc_results_baseline.json, which the converting commit lowers;
  - every `remote::FreeObject` or `remote::AnyValue` field (open data) is
    listed in the baseline with its struct and why its data is open; a field
    not listed fails, and a listed one that is gone must leave the list.

It plants an ad-hoc handler, a row turned back into a string and an
unlisted free field every run, and fails if it does not catch all three,
as batch_rollback_gate does. Needs no build.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

from method_doc_scan import method_docs  # noqa: E402
from rpc_params_scan import _scopes, _strip  # noqa: E402
from rpc_results_scan import Results  # noqa: E402

REMOTE = os.path.join(ROOT, "src", "remote")
BASELINE = os.path.join(HERE, "rpc_results_baseline.json")

RETURN_RE = re.compile(r"\breturn\b([^;]*);")
ANSWER_RE = re.compile(r"^\s*(?:remote::)?Answer\s*\((.*)\)\s*$", re.S)
OUT_ANSWER_RE = re.compile(r"\bout\s*=\s*(?:remote::)?Answer\s*\(")
ADHOC_RE = re.compile(
    r'\bjson\s*\{|\bjson\s*\(|\bjson::object\s*\(|\bjson::array\s*\('
    r'|\b(?:nlohmann::)?json\s+\w+\s*(?:=|\{|;)'
    r'|\w\s*\[\s*"[A-Za-z0-9_]+"\s*\]\s*=[^=]')


PUMP_RE = re.compile(r'\brequest\.method\s*==\s*"')


def branches(src):
    """{method: [branch text]}: each scope naming the method, with the
    scopes nested in it that name OTHER methods cut out. A scope the session
    pump opens (`request.method == "x"`: a capture staged now and answered
    by the frame loop) is marked PUMP: its `return`s are the pump's, and its
    answer is built where the frame loop sends it."""
    bare = _strip(src)
    # String literals blanked too: a message mentioning `json{` is prose.
    code = re.sub(r'"(?:[^"\\\n]|\\.)*"', lambda m: '"' + " " *
                  (len(m.group(0)) - 2) + '"', bare)
    scopes = _scopes(bare)
    out = {}
    for names, start, end in scopes:
        text = list(code[start:end + 1])
        for n2, s2, e2 in scopes:
            if start < s2 and e2 <= end and set(n2) != set(names):
                for k in range(s2 - start, e2 - start + 1):
                    text[k] = " "
        branch = without_lambdas("".join(text))
        if PUMP_RE.search(bare[start:bare.find("{", start)]):
            branch = PUMP + branch
        for nm in names:
            out.setdefault(nm, []).append(branch)
    return out


PUMP = "\0pump\0"


LAMBDA_RE = re.compile(
    r"\[[^\[\]]*\]\s*(?:\((?:[^()]|\([^()]*\))*\))?\s*(?:mutable\s*)?"
    r"(?:->\s*[\w:<>&*,\s]+?)?\{")


def without_lambdas(text):
    """A lambda's `return` is the lambda's, not the branch's: its body
    blanked."""
    out = list(text)
    for m in LAMBDA_RE.finditer(text):
        depth, i = 0, m.end() - 1
        while i < len(text):
            if text[i] == "{":
                depth += 1
            elif text[i] == "}":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        for k in range(m.end(), min(i, len(text))):
            out[k] = " "
    return "".join(out)


def answer_type(arg, branch, sources):
    """The struct `Answer(arg)` answers, when the source says it."""
    arg = arg.strip()
    m = re.match(r"^(?:remote::)?([A-Z]\w*)\s*\{", arg)
    if m:
        return m.group(1)
    m = re.match(r"^([A-Za-z_]\w*)$", arg)
    if m:
        d = re.search(r"\b(?:remote::)?([A-Z]\w*)\s*&?\s+" + re.escape(arg) +
                      r"\s*(?:[;={(]|$)", branch)
        return d.group(1) if d else None
    m = re.match(r"^([A-Za-z_][\w:]*)\s*\(", arg)
    if m:
        fn = m.group(1).split("::")[-1]
        for src in sources:
            d = re.search(r"^\s*(?:static\s+|inline\s+)?(?:remote::)?"
                          r"([A-Z]\w*)\s+" +
                          re.escape(fn) + r"\s*\(", src, re.M)
            if d:
                return d.group(1)
    return None


def check_branches(docs, sources, results):
    """Problems with the handlers of struct-backed rows."""
    problems = []
    scanned = {}
    for src in sources:
        for nm, texts in branches(src).items():
            scanned.setdefault(nm, []).extend(texts)
    for name, row in sorted(docs.items()):
        want = row.get("struct")
        if not want:
            continue
        # debug_returns deliberately answers an undeclared key beside its
        # closed DebugReturnsAnswer row so LOBOLE_STRICT_RETURNS=1 catches it.
        if name == "debug_returns":
            continue
        texts = scanned.get(name)
        if not texts:
            problems.append(f"{name}: no `m == \"{name}\"` branch found to "
                            "hold to its struct")
            continue
        # A struct deriving from the row's is the row's too.
        ok_types = {want}
        for text in texts:
            for mm in ADHOC_RE.finditer(text):
                problems.append(
                    f"{name}: its row answers {want}, and its branch builds "
                    f"JSON by hand (`{mm.group(0).strip()}`): fill the "
                    "struct, and add the key to it if it is new")
                break
            if text.startswith(PUMP):
                continue  # its answer is the frame loop's, built as Answer
            outs = bool(OUT_ANSWER_RE.search(text))
            for rm in RETURN_RE.finditer(text):
                expr = rm.group(1).strip()
                if expr in ("true", "false") and outs:
                    continue
                am = ANSWER_RE.match(expr)
                if not am:
                    problems.append(
                        f"{name}: `return {expr[:50]}` -- a struct-backed "
                        f"branch returns remote::Answer({want})")
                    continue
                got = answer_type(am.group(1), text, sources)
                if got not in ok_types:
                    problems.append(
                        f"{name}: returns Answer({am.group(1).strip()[:40]})"
                        f", which the scanner cannot see is a {want} "
                        f"({got or 'no declaration found'})")
    for name, texts in sorted(scanned.items()):
        if name not in docs or docs[name].get("struct"):
            continue
        for text in texts:
            if text.startswith(PUMP):
                continue
            if OUT_ANSWER_RE.search(text) or any(
                    ANSWER_RE.match(rm.group(1).strip())
                    for rm in RETURN_RE.finditer(text)):
                problems.append(
                    f"{name}: its handler answers via remote::Answer(...), "
                    "and its MethodDoc row lacks remote::Returns<...>()")
                break
    return problems


def check_rows(docs, baseline):
    problems = []
    structs = {n for n, r in docs.items() if r.get("struct")}
    strings = len(docs) - len(structs)
    for name in baseline["struct_rows"]:
        if name in docs and name not in structs:
            problems.append(
                f"{name}: its row answered a struct "
                f"(Returns<...>()) and went back to a string -- the struct "
                "is what holds the row to its handler")
    if strings > baseline["string_rows"]:
        problems.append(
            f"{strings} rows carry a string or no `returns`, more than the "
            f"{baseline['string_rows']} of {os.path.basename(BASELINE)}: a "
            "new row answers a struct (src/remote/results/)")
    elif strings < baseline["string_rows"] or \
            set(baseline["struct_rows"]) != structs & set(docs):
        problems.append(
            f"{strings} rows carry a string or no `returns` (the baseline "
            f"says {baseline['string_rows']}): lower it, and list the "
            f"struct-backed rows, in {os.path.basename(BASELINE)} "
            "(--update writes both)")
    return problems


def check_free(results, baseline):
    problems = []
    listed = {(f["struct"], f["field"]): f for f in baseline["free_fields"]}
    have = set(results.free_fields())
    for s, f in sorted(have - set(listed)):
        problems.append(
            f"{s}.{f} is a FreeObject/AnyValue, which is for data a caller "
            "supplied and gets back as given; give it a type, or list it "
            f"with why in {os.path.basename(BASELINE)}")
    for s, f in sorted(set(listed) - have):
        problems.append(f"{s}.{f} is listed as open data and is no longer "
                        "one: take it off the list")
    for key, f in listed.items():
        if not f.get("why", "").strip():
            problems.append(f"{key[0]}.{key[1]}: listed without a why")
    return problems


PLANT_HEADER = '''
namespace remote {
struct PlantedAnswer {
  int id;
  remote::FreeObject extra;
};
LOBOLE_RESULT(PlantedAnswer, id, extra)
}
'''
PLANT_SOURCE = '''
remote::PlantedAnswer PlantedOf() { return {}; }
std::optional<json> HandlePlanted(const std::string& m, const RpcParams& p) {
  if (m == "planted") {
    json out;
    out["id"] = 1;
    return out;
  }
  if (m == "planted_good") {
    PlantedAnswer row;
    row.id = 1;
    return remote::Answer(row);
  }
  if (m == "planted_qualified") {
    return remote::Answer(remote::PlantedAnswer{1, {}});
  }
  if (m == "planted_helper") {
    return remote::Answer(PlantedOf());
  }
  if (m == "planted_unmarked") {
    return remote::Answer(PlantedOf());
  }
  return std::nullopt;
}
'''


def self_test():
    """The gate catches a planted ad-hoc handler, an unmarked Answer()
    handler, a row turned back into a string and an unlisted free field;
    and passes the honest branch."""
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        h = os.path.join(tmp, "PlantedResults.h")
        with open(h, "w") as f:
            f.write(PLANT_HEADER)
        planted = Results([h])
    docs = {"planted": {"struct": "PlantedAnswer"},
            "planted_good": {"struct": "PlantedAnswer"},
            "planted_qualified": {"struct": "PlantedAnswer"},
            "planted_helper": {"struct": "PlantedAnswer"},
            "planted_unmarked": {"struct": None}}
    got = check_branches(docs, [PLANT_SOURCE], planted)
    adhoc = [g for g in got if g.startswith("planted:")]
    unmarked = [g for g in got if g.startswith("planted_unmarked:")]
    # Honest, each: a struct named with its namespace, and a helper declared
    # to return one.
    good = [g for g in got
            if not g.startswith(("planted:", "planted_unmarked:"))]
    assert adhoc, "the planted ad-hoc handler was not caught"
    assert unmarked, "the planted unmarked Answer() handler was not caught"
    assert not good, good
    reverted = check_rows({"planted": {"struct": None}},
                          {"string_rows": 1, "struct_rows": ["planted"],
                           "free_fields": []})
    assert any("went back to a string" in g for g in reverted), reverted
    free = check_free(planted, {"free_fields": []})
    assert any("PlantedAnswer.extra" in g for g in free), free
    print("rpc results gate: the planted ad-hoc handler, string row and "
          "free field are caught")


def main():
    self_test()
    paths = sorted(os.path.join(REMOTE, f) for f in os.listdir(REMOTE)
                   if f.startswith("Remote") and f.endswith(".cpp"))
    docs = method_docs(paths)
    sources = [open(p).read() for p in paths]
    results = Results()
    structs = sorted(n for n, r in docs.items() if r.get("struct"))
    if "--update" in sys.argv:
        with open(BASELINE) as f:
            base = json.load(f)
        base["string_rows"] = len(docs) - len(structs)
        base["struct_rows"] = structs
        with open(BASELINE, "w") as f:
            json.dump(base, f, indent=1)
            f.write("\n")
    with open(BASELINE) as f:
        baseline = json.load(f)
    problems = (check_branches(docs, sources, results) +
                check_rows(docs, baseline) + check_free(results, baseline))
    print(f"rpc results gate: {len(structs)} of {len(docs)} rows answer a "
          f"struct; {len(results.structs)} result structs")
    if problems:
        print(f"\n{len(problems)} problem(s):")
        for pr in problems:
            print("  " + pr)
        return 1
    print("every struct-backed branch answers its struct")
    return 0


if __name__ == "__main__":
    sys.exit(main())
