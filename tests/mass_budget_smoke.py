#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A design's mass budget over JSON-RPC (docs/inspect/README.md#a-parts-mass,
docs/assemblies/README.md#mass-items,
docs/assemblies/README.md#mass-groups,
docs/requirements/README.md#mass-budgets).

A motor part of two bodies and a steel bracket, placed in an assembly:
set_part_mass shares a datasheet mass among the motor's bodies, follows its
source's catalogue mass, says where each number came from (basis,
by_source); mass items at a point, riding on an occurrence and spread
over one weigh in the assembly's total; mass groups and a selection
read it in parts that sum to it, and requirements on them make a budget
that goes stale when it moves; refused calls change nothing; undo
takes each verb back.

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


def mass_items(d):
    """Mass with no body in an assembly (stage 2)."""
    d.call("add_part", name="bracket")
    b = box(d, (0, 0, 0), (10, 10, 10), "Bracket")
    d.call("set_material", feature_id=b["id"], material="steel")
    d.call("add_assembly", name="car")
    d.call("set_active_part", part="car")
    motor = d.call("add_occurrence", part="motor", name="motor", fixed=True)
    bracket = d.call("add_occurrence", part="bracket", name="bracket",
                     fixed=True, transform={"position": [100, 0, 0]})
    # A placement in another configuration weighs a configured copy of the
    # part: a part mass set afterwards reaches it too (it moves no Version).
    d.call("set_active_part", part="motor")
    d.call("add_configuration", name="light")
    d.call("set_active_part", part="car")
    light = d.call("add_occurrence", part="motor", name="motor light",
                   fixed=True, configuration="light",
                   transform={"position": [0, 300, 0]})
    two = d.call("mass_properties")["total"]["mass_g"]
    d.call("set_part_mass", part="motor", mass_g=5000.0, basis="datasheet")
    expect(close(d.call("mass_properties")["total"]["mass_g"], two + 2000.0),
           "both placements, the configured one too, weigh the new mass")
    d.call("set_part_mass", part="motor", mass_g=4000.0, basis="datasheet")
    d.call("remove_occurrence", id=light["id"])
    bare = d.call("mass_properties")["total"]

    # --- refused calls change nothing -----------------------------------
    refused(d, "add_mass_item", "none is assumed", name="w", mass_g=10.0)
    refused(d, "add_mass_item", "never assumed", name="w", mass_g=10.0,
            at={})
    refused(d, "add_mass_item", "not both", name="w", mass_g=10.0,
            at={"position_mm": [0, 0, 0]}, spread_over=[bracket["id"]])
    refused(d, "add_mass_item", "measured, datasheet, estimate", name="w",
            mass_g=10.0, basis="hunch", at={"position_mm": [0, 0, 0]})
    refused(d, "add_mass_item", "is gone", name="w", mass_g=10.0,
            at={"occurrence": 9999, "position_mm": [0, 0, 0]})
    refused(d, "add_mass_item", "has no Frame", name="w", mass_g=10.0,
            at={"occurrence": bracket["id"], "frame": "Nope"})
    refused(d, "add_mass_item", "symmetric", name="w", mass_g=10.0,
            at={"position_mm": [0, 0, 0]},
            inertia_g_mm2=[[1, 2, 0], [0, 1, 0], [0, 0, 1]])
    expect(d.call("list_mass_items")["items"] == [], "nothing was added")

    # --- at a point, on an occurrence, spread -----------------------------
    w = d.call("add_mass_item", name="Wiring", mass_g=500.0, basis="estimate",
               at={"position_mm": [50, 0, 0]})["item"]
    s = d.call("add_mass_item", name="Sensor", mass_g=20.0,
               basis="datasheet",
               at={"occurrence": bracket["id"], "position_mm": [1, 2, 3]}
               )["item"]
    expect(s["world_mm"] == [101, 2, 3], f"rides on the bracket: {s}")
    p = d.call("add_mass_item", name="Paint", mass_g=7.85, basis="measured",
               spread_over=[bracket["id"]])["item"]
    mp = d.call("mass_properties")
    total = mp["total"]
    expect(close(total["mass_g"], bare["mass_g"] + 500.0 + 20.0 + 7.85),
           f"the items weigh: {total}")
    expect(close(total["by_source"]["estimate"], 500.0), f"{total}")
    expect(close(total["by_source"]["measured"], 7.85), f"{total}")
    items = {i["name"]: i for i in mp["items"]}
    expect(close(items["Paint"]["factor"], 2.0), f"paint doubles: {items}")
    alone = d.call("mass_properties", items=False)["total"]
    expect(close(alone["mass_g"], bare["mass_g"]), "items: false")

    # Moving the bracket carries its sensor.
    d.call("set_occurrence_transform", id=bracket["id"],
           transform={"position": [100, 50, 0]})
    s2 = {i["name"]: i for i in d.call("list_mass_items")["items"]}["Sensor"]
    expect(s2["world_mm"] == [101, 52, 3], f"moved with it: {s2}")

    # --- set, delete, undo ----------------------------------------------
    d.call("set_mass_item", id=w["id"], mass_g=600.0, note="loom")
    expect(close(d.call("mass_properties")["total"]["by_source"]["estimate"],
                 600.0), "set")
    d.call("delete_mass_item", id=p["id"])
    expect(len(d.call("list_mass_items")["items"]) == 2, "deleted")
    d.call("undo")
    d.call("undo")
    items = {i["name"]: i for i in d.call("list_mass_items")["items"]}
    expect(set(items) == {"Wiring", "Sensor", "Paint"} and
           close(items["Wiring"]["mass_g"], 500.0), f"undone: {items}")

    # Gone from under it: unresolved, and the mass unknown -- not dropped.
    d.call("remove_occurrence", id=bracket["id"])
    total = d.call("mass_properties")["total"]
    expect(total.get("mass_g") is None, f"unknown: {total}")
    expect(any("Sensor" in u for u in total["unknown"]), f"{total}")
    d.call("undo")
    expect(d.call("mass_properties")["total"].get("mass_g") is not None,
           "undo brings it back")
    return motor, bracket


def mass_groups(d, motor, bracket):
    """Mass groups and a selection (stage 3)."""
    items = {i["name"]: i for i in d.call("list_mass_items")["items"]}
    total = d.call("mass_properties")["total"]["mass_g"]

    # --- refused calls change nothing -----------------------------------
    refused(d, "set_mass_groups", "ungrouped", groups=[
        {"name": "ungrouped", "members": [motor["id"]]}])
    refused(d, "set_mass_groups", "two mass groups", groups=[
        {"name": "a", "members": [motor["id"]]},
        {"name": "a", "members": [bracket["id"]]}])
    refused(d, "set_mass_groups", "is in 'a'", groups=[
        {"name": "a", "members": [motor["id"]]},
        {"name": "b", "members": [motor["id"]]}])
    refused(d, "set_mass_groups", "is gone", groups=[
        {"name": "a", "members": [999]}])
    expect(d.call("get_mass_groups")["groups"] == [], "refusals set nothing")

    # --- the groups sum to the total --------------------------------------
    g = d.call("set_mass_groups", groups=[
        {"name": "drive", "members": [motor["id"],
                                      {"item": items["Wiring"]["id"]}]},
        {"name": "mounts", "members": [bracket["id"]]}])["groups"]
    ids = {x["name"]: x["id"] for x in g}
    mp = d.call("mass_properties")
    shares = {s["name"]: s for s in mp["groups"]}
    expect(set(shares) == {"drive", "mounts"}, f"{mp['groups']}")
    expect(shares["drive"]["id"] == ids["drive"], f"{shares['drive']}")
    expect(shares["drive"]["items"] == 1 and shares["drive"]["leaves"] == 1,
           f"the motor and the wiring: {shares['drive']}")
    # The sensor rides on the bracket, so it is in the bracket's group.
    expect(shares["mounts"]["items"] == 1, f"{shares['mounts']}")
    s = sum(x["mass_g"] for x in mp["groups"]) + mp["ungrouped"]["mass_g"]
    expect(close(s, total), f"groups + ungrouped {s} = total {total}")
    # By part source: the leaves only -- the wiring is no part, so the
    # three are the share less its items; the motor is bought.
    dr = shares["drive"]
    expect(close(dr["bought_g"], dr["mass_g"] - 500.0) and
           close(dr["bought_g"] + dr["made_g"] + dr["unsourced_g"],
                 dr["mass_g"] - 500.0),
           f"bought + made + unsourced is the leaves' share: {dr}")

    # A selection: everything but the bracket.
    sel = d.call("mass_properties", **{"except": [bracket["id"]]})
    expect(close(sel["selection"]["mass_g"],
                 total - shares["mounts"]["mass_g"]),
           f"a selection: {sel['selection']}")
    refused(d, "mass_properties", "is gone", occurrences=[999])

    # Kept by id when renamed; a held item cannot be deleted.
    d.call("set_mass_groups", groups=[
        {"id": ids["drive"], "name": "powertrain",
         "members": [motor["id"], {"item": items["Wiring"]["id"]}]},
        {"name": "mounts", "members": [bracket["id"]]}])
    got = {x["name"]: x["id"] for x in d.call("get_mass_groups")["groups"]}
    expect(got == {"powertrain": ids["drive"], "mounts": ids["mounts"]},
           f"ids kept: {got}")
    refused(d, "delete_mass_item", "powertrain", id=items["Wiring"]["id"])
    d.call("undo")
    got = {x["name"] for x in d.call("get_mass_groups")["groups"]}
    expect(got == {"drive", "mounts"}, f"undone: {got}")
    return ids


def mass_budget_requirements(d, motor, bracket, groups):
    """A mass budget as requirements (stage 4)."""
    car = next(p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "car")
    mp = d.call("mass_properties")
    drive = next(s for s in mp["groups"] if s["id"] == groups["drive"])

    # --- refused calls change nothing -----------------------------------
    refused(d, "add_requirement", "not both", name="x", measure={
        "kind": "mass", "document": car, "group": groups["drive"],
        "except": [bracket["id"]]}, bound={"kind": "at_most", "value": 1})
    refused(d, "add_requirement", "axis", name="x", measure={
        "kind": "centre_of_mass", "document": car},
        bound={"kind": "at_most", "value": 1})
    expect(d.call("list_requirements")["requirements"] == [],
           "refusals add nothing")

    # --- a group's budget: pass, then stale when an item moves -----------
    budget = d.call("add_requirement", name="drive budget", measure={
        "kind": "mass", "document": car, "group": groups["drive"]},
        bound={"kind": "at_most", "value": drive["mass_g"] + 50.0})["id"]
    cog = d.call("add_requirement", name="drive cog x", measure={
        "kind": "centre_of_mass", "document": car,
        "group": groups["drive"], "axis": "x"},
        bound={"kind": "at_most", "value": 1000.0})["id"]
    roll = d.call("add_requirement", name="all but the bracket, roll",
                  measure={"kind": "moment_of_inertia", "document": car,
                           "except": [bracket["id"]], "axis": "xx"},
                  bound={"kind": "at_least", "value": 0.0})["id"]
    rows = {r["id"]: r for r in d.call("check_requirements")["requirements"]}
    expect(rows[budget]["state"] == "pass" and
           close(rows[budget]["value"], drive["mass_g"]), f"{rows[budget]}")
    expect(rows[cog]["state"] == "pass" and
           close(rows[cog]["value"], drive["center_of_mass_mm"][0]),
           f"{rows[cog]}")
    sel = d.call("mass_properties", **{"except": [bracket["id"]]})
    expect(rows[roll]["state"] == "pass" and
           close(rows[roll]["value"],
                 sel["selection"]["inertia_g_mm2"][0][0] * 1e-9),
           f"kg m2: {rows[roll]}")

    wiring = next(i for i in d.call("list_mass_items")["items"]
                  if i["name"] == "Wiring")
    d.call("set_mass_item", id=wiring["id"], mass_g=600.0)
    rows = {r["id"]: r for r in d.call("list_requirements")["requirements"]}
    expect(rows[budget]["state"] == "stale", f"an item moved: {rows[budget]}")
    rows = {r["id"]: r for r in
            d.call("check_requirements", ids=[budget])["requirements"]}
    expect(rows[budget]["state"] == "fail", f"over budget: {rows[budget]}")
    d.call("undo")

    # A group that is gone leaves it unresolved, naming it.
    d.call("set_mass_groups", groups=[])
    rows = {r["id"]: r for r in
            d.call("check_requirements", ids=[budget])["requirements"]}
    expect(rows[budget]["state"] == "unresolved", f"{rows[budget]}")
    d.call("undo")
    for rid in (budget, cog, roll):
        d.call("remove_requirement", id=rid)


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
        motor, bracket = mass_items(d)
        groups = mass_groups(d, motor, bracket)
        mass_budget_requirements(d, motor, bracket, groups)
        print("mass_budget_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
