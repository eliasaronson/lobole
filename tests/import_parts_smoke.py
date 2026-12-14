#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: `import_parts` (docs/modeling/README.md#importing-parts).

Parts copied from a saved project are the parts they were: each one's input
hash is the one it had where it came from, it is read from its baked
geometry rather than built, and a requirement checked on it reads current --
after the import and again after a save and a reopen. A refusal (a name the
file does not hold, one the project has, a name twice, a call inside a
batch) names what is wrong and changes nothing.

Usage: import_parts_smoke.py <path-to-designer-binary>
"""
import os
import shutil
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def world(d):
    """What a refusal must leave as it was."""
    p = d.call("ping")
    return ([(r["id"], r["name"]) for r in d.call("list_parts")["parts"]],
            p.get("dirty"), p.get("project"))


def refused(d, needle, **params):
    before = world(d)
    try:
        r = d.call("import_parts", **params)
    except Refused as e:
        expect(needle in str(e), f"the refusal names {needle!r}: {e}")
        expect(world(d) == before, f"a refused import changed nothing "
                                   f"({params}): {before} -> {world(d)}")
        return
    raise AssertionError(f"import_parts {params} answered {r}")


def hashes(d, ids):
    r = d.call("input_hashes", documents=ids)
    return {row["id"]: row["input_hash"] for row in r["documents"]}


def states(d):
    return {r["name"]: r["state"]
            for r in d.call("list_requirements")["requirements"]}


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_import_parts_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    env["LOBOLE_RENDERER"] = "none"
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        src = os.path.join(tmp, "source.lob")
        dst = os.path.join(tmp, "dest.lob")

        # The source: two parts, saved.
        d.call("new_project")
        first = d.call("list_parts")["parts"][0]["id"]
        d.call("rename_part", part=first, new_name="Bracket")
        box(d, (0, 0, 0), (40, 20, 10), "Block")
        box(d, (0, 0, 10), (10, 10, 10), "Boss")
        d.call("set_material", material="steel")  # every body of it
        d.call("add_part", name="Arm")
        d.call("set_active_part", part="Arm")
        box(d, (0, 0, 0), (100, 8, 8), "Bar")
        d.call("save_project", path=src)
        src_parts = {r["name"]: r["id"]
                     for r in d.call("list_parts")["parts"]}
        src_hash = hashes(d, list(src_parts.values()))

        # The project it goes into: a part of its own, and an id used and
        # let go, so the copies are renumbered past both.
        d.call("new_project")
        base = d.call("list_parts")["parts"][0]["id"]
        d.call("rename_part", part=base, new_name="Base")
        box(d, (0, 0, 0), (5, 5, 5), "Cube")
        d.call("add_part", name="Spare")
        d.call("delete_part", part="Spare")
        d.call("set_active_part", part="Base")

        refused(d, "its parts are 'Bracket' and 'Arm'", path=src,
                parts=["Nope"])
        refused(d, "already has a document named 'Base'", path=src,
                parts=["Base"])
        refused(d, "listed twice", path=src, parts=["Arm", "Arm"])
        refused(d, "names no part", path=src, parts=[])
        refused(d, "does not exist", path=os.path.join(tmp, "none.lob"),
                parts=["Arm"])
        before = world(d)
        try:
            d.call("batch", calls=[{"method": "import_parts", "params": {
                "path": src, "parts": ["Arm"]}}])
            raise AssertionError("import_parts ran inside a batch")
        except Refused as e:
            expect("import_parts" in str(e), f"the batch names it: {e}")
        expect(world(d) == before, "the refused batch changed nothing")

        r = d.call("import_parts", path=src, parts=["Bracket", "Arm"])
        got = {row["name"]: row for row in r["parts"]}
        expect(set(got) == {"Bracket", "Arm"}, f"both came: {r}")
        for name, row in got.items():
            expect(row["from_id"] == src_parts[name], f"{name}'s source id")
            expect(row["id"] > 2, f"{name} renumbered past the used ids: "
                                  f"{row}")
            expect(not row["rebuilt"], f"{name} read, not built: {row}")
        expect(got["Bracket"]["bodies"] == 2 and got["Arm"]["bodies"] == 1,
               f"the body counts: {r}")
        expect(r["failed_features"] == [], f"nothing failed: {r}")
        active = d.call("list_parts")
        expect(active["parts"][active["active"]]["name"] == "Base",
               f"the tab in front stays in front: {active}")
        ids = {n: got[n]["id"] for n in got}
        now = hashes(d, list(ids.values()))
        for n in ids:
            expect(now[ids[n]] == src_hash[src_parts[n]],
                   f"{n} hashes as it did where it came from")
        refused(d, "already has a document named 'Arm'", path=src,
                parts=["Arm"])

        # A requirement on each reads current: checked, then after a save
        # and a reopen.
        d.call("add_requirement", name="bracket mass",
               measure={"kind": "mass", "document": ids["Bracket"]},
               bound={"kind": "at_least", "value": 1})
        d.call("add_requirement", name="arm volume",
               measure={"kind": "volume", "document": ids["Arm"]},
               bound={"kind": "within", "min": 6399, "max": 6401})
        rows = d.call("check_requirements")["requirements"]
        expect(all(row["state"] == "pass" for row in rows),
               f"both pass when checked: {rows}")
        expect(set(states(d).values()) == {"pass"}, states(d))
        d.call("save_project", path=dst)
        opened = d.call("open_project", path=dst)
        expect(opened["rebuilt_parts"] == 0,
               f"the reopen read every part: {opened}")
        expect(set(states(d).values()) == {"pass"},
               f"no row stale after the reopen: {states(d)}")
        again = hashes(d, list(ids.values()))
        expect(again == now, f"the hashes after the reopen: {now} {again}")
        print(f"import_parts_smoke: ok ({len(ids)} parts, ids "
              f"{sorted(ids.values())})")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
