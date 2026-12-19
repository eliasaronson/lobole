#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Gate: the two flags that let a call past a wait or an owner are earned.

`ReadOnly` (src/remote/RemoteHelpers.h) is what a client still sends to an
instance another tree or a human started
(docs/scripting/README.md#the-instance-registry); everything else is refused
there. `BuildAware` lets a call answer while heavy features build off the
frame; everything else waits while a part it may read builds
(docs/ui/long-operations.md#calls-while-features-build). Both defaults are
the safe side, so a NEW method is honest without a thought. What can go
wrong is a flag on a row that has not earned it, and that is what this reads
the source for:

  - a `list_*` / `get_*` row is ReadOnly (its name promises it, and a read
    the owner check refused would be a reader's surprise);
  - a ReadOnly row does not carry a verb that changes things (add_, set_,
    remove_, ...), is not a UI action other than a `*_items` read, and is
    not NotInBatch -- which batch_rollback_gate demands of a call that
    switches a tab or writes what no undo holds -- unless it is in
    READS_OUTSIDE with the reason;
  - a ReadOnly row's branch pushes no command, snapshot or edit mark;
  - a BuildAware row's branch reads no geometry -- bodies, an assembly's
    flattening, a measurement, a capture -- unless it is in REPORTS_BUILD
    with the reason its answer is honest while a feature builds.

Every run first plants a BuildAware row whose branch reads bodies, and a
ReadOnly one whose branch pushes a command, and checks the audit names both:
a gate nothing fails is not a gate.

Needs no app, no GPU and no display -- it reads the source.
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

from method_doc_scan import method_docs  # noqa: E402
from rpc_params_scan import _scopes, _strip  # noqa: E402

REMOTE = os.path.join(ROOT, "src", "remote")

CHANGING_VERBS = ("add_", "set_", "remove_", "delete_", "export_", "import_",
                  "rename_", "move_", "clear_", "create_", "update_",
                  "save_", "open_", "new_", "apply_", "push_", "fit_",
                  "accept_", "attach_", "edit_", "insert_", "replace_")

# ReadOnly rows that are NotInBatch, with why: they reach outside the
# document only to READ.
READS_OUTSIDE = {
    "preview_catalog": "reads the CSV/JSON file it is given, and stores "
                       "nothing",
}

# A ReadOnly branch doing one of these changes the document.
MUTATES = re.compile(
    r'\b(?:ExecuteCommand|SnapshotAssembly|MarkJobEdited|PushProjectVarUndo|'
    r'SetActivePart|RollBackEdits)\s*\(|'
    r'(?:\.|->)\s*(?:Execute|MarkEdited|AddFeature|RemoveFeature)\s*\(')

# What reads part geometry, as a handler spells it.
GEOMETRY = re.compile(
    r'(?:\.|->)\s*(?:GetBodies|Bodies|FindBody)\s*\(|'
    r'\b(?:Flatten|SolveAssembly|SolveMates|MassPropertiesOf|Measure|'
    r'BodiesInSetupFrame|CaptureViewport|RenderStill|ResolveElement|'
    r'ResolveFace|ResolveEdge|BodyDigestJson|DigestJson)\s*\(')

# BuildAware rows whose branch reads geometry, and why the answer is honest
# while a feature builds.
REPORTS_BUILD = {
    "get_state": "reports the build itself: each feature's `build` "
                 "(building, waiting, cancelled) and `regen.unbuilt`, which "
                 "makes regen.ok false",
    "undo": "an undo that leaves its part building answers when the build "
            "lands (BuildWait), its digest of the bodies as built",
    "redo": "as undo",
}

PLANTED_AWARE = "planted_build_aware"
PLANTED_READ = "planted_read_only"


def branches(sources):
    """{method: [branch text]} over every Remote*.cpp's method scopes, less
    the scopes nested in them that only other methods take (a shared
    `if (m == "set_units" || m == "get_units")` holds set_units' edit)."""
    out = {}
    for path, bare in sources.items():
        scopes = _scopes(bare)
        for names, start, end in scopes:
            for n in names:
                cuts = sorted((s, e) for nm, s, e in scopes
                              if start < s and e < end and n not in nm)
                text, at = [], start
                for s, e in cuts:
                    if s >= at:
                        text.append(bare[at:s])
                        at = e
                text.append(bare[at:end])
                out.setdefault(n, []).append("".join(text))
    return out


def audit(docs, by_method):
    problems = []
    for name, row in sorted(docs.items()):
        flags = row["flags"]
        ro, aware = "ReadOnly" in flags, "BuildAware" in flags
        if name.startswith(("list_", "get_")) and not ro:
            problems.append(f"{name}: a list_/get_ row that is not ReadOnly "
                            "-- flag it, or rename what it changes")
        text = "\n".join(by_method.get(name, []))
        if ro:
            if name.startswith(CHANGING_VERBS):
                problems.append(f"{name}: ReadOnly on a verb that changes "
                                "things")
            if "UiAction" in flags and not name.endswith("_items"):
                problems.append(f"{name}: ReadOnly on a UI action")
            if "NotInBatch" in flags and name not in READS_OUTSIDE:
                problems.append(
                    f"{name}: ReadOnly and NotInBatch -- it reaches outside "
                    "the document or edits what no undo holds; name it in "
                    "READS_OUTSIDE with why it only reads")
            if m := MUTATES.search(text):
                problems.append(f"{name}: ReadOnly, and its branch calls "
                                f"{m.group(0).strip()}")
        if aware and name not in REPORTS_BUILD:
            if m := GEOMETRY.search(text):
                problems.append(
                    f"{name}: BuildAware, and its branch reads geometry "
                    f"({m.group(0).strip()}) that a heavy feature still "
                    "building would leave wrong -- drop the flag, or name "
                    "it in REPORTS_BUILD with why its answer is honest")
    for name in sorted(set(REPORTS_BUILD) | set(READS_OUTSIDE)):
        if name not in docs:
            problems.append(f"{name}: listed here, but no row names it")
    return problems


def main():
    paths = sorted(os.path.join(REMOTE, f) for f in os.listdir(REMOTE)
                   if f.startswith("Remote") and f.endswith(".cpp"))
    docs = method_docs(paths)
    sources = {}
    for p in paths:
        with open(p) as f:
            sources[p] = _strip(f.read())
    by_method = branches(sources)

    # The plant: both must be named.
    planted = dict(docs)
    planted[PLANTED_AWARE] = {"flags": {"BuildAware"}}
    planted[PLANTED_READ] = {"flags": {"ReadOnly"}}
    plant_src = {"plant.cpp": _strip(
        f'void H(State& state, const std::string& m) {{\n'
        f'  if (m == "{PLANTED_AWARE}") {{ auto& b = doc->GetBodies(); }}\n'
        f'  if (m == "{PLANTED_READ}") {{ cmds->Execute(std::move(c)); }}\n'
        f'}}\n')}
    seen = audit(planted, {**by_method, **branches(plant_src)})
    for name in (PLANTED_AWARE, PLANTED_READ):
        if not any(p.startswith(name + ":") for p in seen):
            print(f"rpc flags gate: the planted {name} was not found -- "
                  "the audit is blind")
            return 1

    problems = audit(docs, by_method)
    ro = sum("ReadOnly" in r["flags"] for r in docs.values())
    aware = sum("BuildAware" in r["flags"] for r in docs.values())
    print(f"rpc flags gate: {ro} ReadOnly and {aware} BuildAware rows of "
          f"{len(docs)}")
    if problems:
        print(f"\n{len(problems)} problem(s):")
        for pr in problems:
            print("  " + pr)
        return 1
    print("every ReadOnly and BuildAware row earns its flag")
    return 0


if __name__ == "__main__":
    sys.exit(main())
