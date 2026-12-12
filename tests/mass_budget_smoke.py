#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A design's mass budget over JSON-RPC (docs/inspect/README.md#a-parts-mass).

A motor part of two bodies: set_part_mass shares a datasheet mass among the motor's bodies, follows its
source's catalogue mass, says where each number came from (basis,
by_source); refused calls change nothing; undo takes each verb back.

Usage: mass_budget_smoke.py <path-to-designer-binary>
"""
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refusal should say {needle!r}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol * max(1.0, abs(b))


def part_mass(d):
    """The part's own mass (stage 1)."""
    d.call("add_part", name="motor")
    housing = box(d, (0, 0, 0), (10, 10, 10), "Housing")
    cover = box(d, (20, 0, 0), (30, 10, 10), "Cover")
    for f in (housing, cover):
        d.call("set_material", feature_id=f["id"], material="aluminum_6061_t6")
    before = d.call("mass_properties")["total"]
    expect(before.get("by_source", {}).keys() == {"material"},
           f"a material part is all material: {before}")

    # --- refused calls change nothing -----------------------------------
    refused(d, "set_part_mass", "not both", mass_g=100.0, from_source=True)
    refused(d, "set_part_mass", "positive", mass_g=-5.0)
    refused(d, "set_part_mass", "measured, datasheet, estimate",
            mass_g=100.0, basis="guess")
    refused(d, "set_part_mass", "give mass_g", basis="estimate")
    refused(d, "set_part_mass", "catalogue", from_source=True)
    refused(d, "set_mass_override", "measured, datasheet, estimate",
            feature_id=cover["id"], mass_g=5.0, basis="weighed")
    expect(d.call("mass_properties")["total"]["mass_g"] == before["mass_g"],
           "a refusal left the mass alone")

    # --- a stated mass, shared by volume ----------------------------------
    out = d.call("set_part_mass", mass_g=4000.0, basis="datasheet",
                 note="its datasheet")
    expect(close(out["mass_g"], 4000.0), f"answers the mass: {out}")
    mp = d.call("mass_properties")
    rows = {b["name"]: b for b in mp["bodies"]}
    expect(close(rows["Housing"]["mass_g"], 1000.0), f"share: {rows}")
    expect(close(rows["Cover"]["mass_g"], 3000.0), f"share: {rows}")
    expect(rows["Cover"]["mass_source"] == "part_mass", f"{rows['Cover']}")
    expect(rows["Cover"]["basis"] == "datasheet", f"{rows['Cover']}")
    expect(mp["total"]["part_mass"]["basis"] == "datasheet", f"{mp['total']}")
    expect(mp["total"]["by_source"] == {"datasheet": mp["total"]["mass_g"]},
           f"by source: {mp['total']}")
    # A body's own mass_g keeps it; a part mass below it is refused.
    d.call("set_mass_override", feature_id=housing["id"], mass_g=1500.0,
           basis="measured")
    refused(d, "set_part_mass", "less than", mass_g=1000.0)
    refused(d, "set_mass_override", "less than", feature_id=cover["id"],
            mass_g=3000.0)
    mp = d.call("mass_properties")
    rows = {b["name"]: b for b in mp["bodies"]}
    expect(close(rows["Cover"]["mass_g"], 2500.0), f"the rest: {rows}")
    expect(close(mp["total"]["by_source"]["measured"], 1500.0),
           f"by source: {mp['total']}")
    d.call("undo")      # the override
    expect(close(d.call("mass_properties")["total"]["mass_g"], 4000.0),
           "undo takes the override back")

    # A requirement on the part's mass goes stale when the part mass moves,
    # which moves no body (the key reads it: no stale "pass").
    motor = next(p["id"] for p in d.call("list_parts")["parts"]
                 if p["name"] == "motor")
    rid = d.call("add_requirement", name="motor mass", measure={
        "kind": "mass", "document": motor},
        bound={"kind": "at_most", "value": 4200.0})["id"]
    row = d.call("check_requirements", ids=[rid])["requirements"][0]
    expect(row["state"] == "pass" and close(row["value"], 4000.0), f"{row}")
    d.call("set_part_mass", mass_g=4500.0, basis="datasheet")
    row = next(r for r in d.call("list_requirements")["requirements"]
               if r["id"] == rid)
    expect(row["state"] == "stale", f"a part mass moved: {row}")
    row = d.call("check_requirements", ids=[rid])["requirements"][0]
    expect(row["state"] == "fail", f"and it is over: {row}")
    d.call("undo")
    d.call("remove_requirement", id=rid)

    # --- from its source --------------------------------------------------
    d.call("set_part_source", source="bought", vendor="Acme",
           part_number="M-1", catalogue_mass_g=3550.0)
    d.call("set_part_mass", from_source=True, basis="datasheet")
    expect(close(d.call("mass_properties")["total"]["mass_g"], 3550.0),
           "from the source")
    d.call("set_part_source", source="bought", vendor="Acme",
           part_number="M-1", catalogue_mass_g=3600.0)
    expect(close(d.call("mass_properties")["total"]["mass_g"], 3600.0),
           "follows the catalogue")
    refused(d, "set_part_source", "catalogue", source="bought", vendor="Acme",
            part_number="M-1")
    d.call("undo")      # the source edit
    d.call("undo")      # from_source
    expect(close(d.call("mass_properties")["total"]["mass_g"], 4000.0),
           "undo restores the stated mass")
    return housing, cover


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_mass_budget_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        part_mass(d)
        print("mass_budget_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
