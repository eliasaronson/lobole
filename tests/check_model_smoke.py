#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""check_model: the review checklist in one call
(docs/inspect/README.md#checking-a-whole-model).

- A sound part and a sound assembly answer no finding, `ok` and `complete`.
- One planted fault of each kind is found, with its code and severity, names
  its part, carries the ids to act on, and stands in the order the
  documentation's table gives.
- Twenty like faults are one finding with a count, and `max_items` says how
  many of them are listed.
- A named tab is answered as it is when it is in front, and nothing the
  instance holds changes: the saved project, the history, the dirty flag, the
  tab, the selection.
- A slow check that did not run is `not_checked` and says how to run it;
  `run` runs it. A check that cannot run says why.
- It waits off the frame as a `check_model` job (held here by
  LOBOLE_TEST_CHECK_MODEL_MS): the app answers meanwhile, and a cancel
  refuses the call, saying so.
- Refusals name what is accepted; a batch refuses `run` studies.
- Every code is in the documentation, in order, and no other.

Usage: check_model_smoke.py <path-to-designer-binary>
"""
import glob
import json
import os
import re
import shutil
import struct
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from lobole.client import Client  # noqa: E402
from smoke_app import launch  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402
from smoke_world import World, changed  # noqa: E402

SEVERITIES = ["error", "warning", "note"]


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- any refusal, read for its words
        expect(needle in str(e), f"{method}: refused, but {e}")
        return
    raise AssertionError(f"{method} {params} was accepted")


def codes(r):
    return [f["code"] for f in r["findings"]]


def find(r, code):
    hits = [f for f in r["findings"] if f["code"] == code]
    expect(hits, f"{code} not found: {codes(r)}\n{r['checks']}")
    return hits[0]


def check(r, name):
    return next(c for c in r["checks"] if c["check"] == name)


def documented_codes():
    """[(code, severity)] of the documentation's table, in order."""
    with open(os.path.join(ROOT, "docs", "inspect", "README.md")) as f:
        page = f.read()
    section = page.split("## Checking a whole model")[1].split("\n## ")[0]
    return re.findall(r"^\| `(\w+)` \| (error|warning|note) \|", section,
                      re.M)


def source_codes():
    with open(os.path.join(ROOT, "src", "remote",
                           "RemoteCheckModel.cpp")) as f:
        src = f.read().split("constexpr Code kCodes[]")[1].split("\n};")[0]
    return [(c, s.lower()) for c, s in
            re.findall(r'\{"(\w+)",\s*Severity::(\w+)', src)]


def in_order(r, order):
    rank = [order.index((f["code"], f["severity"])) for f in r["findings"]]
    expect(rank == sorted(rank), f"worst first: {codes(r)}")
    n = {s: sum(f["count"] for f in r["findings"] if f["severity"] == s)
         for s in SEVERITIES}
    expect(r["counts"] == {"errors": n["error"], "warnings": n["warning"],
                           "notes": n["note"]}, r["counts"])
    expect(r["ok"] == (n["error"] == 0), r["summary"])


def block(d, name, size=(20, 20, 10), material="steel"):
    d.call("add_part", name=name)
    fid = box(d, (0, 0, 0), size, "Block")["id"]
    if material:
        d.call("set_material", feature_id=fid, material=material)
    return fid


def place(d, part, at, **kw):
    return d.call("add_occurrence", part=part,
                  transform={"position": [float(c) for c in at]}, **kw)["id"]


def folded_mesh(path):
    """A tetrahedron with a fifth triangle on one of its edges: three
    triangles share it, so it bounds no solid."""
    p = [(0, 0, 0), (10, 0, 0), (0, 10, 0), (0, 0, 10), (10, 10, 10)]
    tris = [(0, 2, 1), (0, 1, 3), (1, 2, 3), (0, 3, 2), (0, 1, 4)]
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for k in t:
                f.write(struct.pack("<3f", *p[k]))
            f.write(b"\0\0")


def clean(d):
    d.call("new_project")
    block(d, "Base")
    r = d.call("check_model")
    expect(r["findings"] == [] and r["ok"] and r["complete"], r)
    expect(r["type"] == "part" and r["part"] == "Base", r)
    expect(check(r, "geometry")["status"] == "passed", r["checks"])
    expect(check(r, "mates")["status"] == "not_applicable", r["checks"])
    expect(r["receipt"]["standing"] == "verified", r["receipt"])
    expect(r["to_look_at"], "what needs eyes is listed")
    block(d, "Lid")
    d.call("add_assembly", name="Unit")
    place(d, "Base", (0, 0, 0), fixed=True)
    place(d, "Lid", (0, 0, 10))
    r = d.call("check_model")
    expect(r["findings"] == [] and r["ok"] and r["complete"],
           f"two seated blocks: {r}")
    expect(check(r, "contact")["status"] == "passed", r["checks"])
    expect({c["check"] for c in r["checks"]} == {
        "features", "geometry", "literals", "contact", "attachment", "mates",
        "routes", "mass", "requirements", "print", "fasteners", "motion",
        "studies"}, "every check is in the list, run or not")
    for c in r["checks"]:
        expect(c["status"] == "passed" or c.get("why"),
               f"a check that did not pass says why: {c}")


def part_faults(d, work, order):
    d.call("new_project")
    # A fillet no edge can take, and a cut that meets nothing.
    fid = block(d, "Broken")
    edges = d.call("list_elements")["bodies"][0]["edges"]
    d.call("set_variable", name="round", expression="2")
    bad = d.call("add_feature", feature={
        "type": "Fillet", "name": "Round", "radius": 2.0,
        "radius_expr": "round",
        "edges": [{"feature_id": fid, "element": edges[0]["name"]}]})["id"]
    d.call("set_variable", name="round", expression="500")
    r = d.call("check_model")
    f = find(r, "feature_failed")
    expect(f["severity"] == "error" and "'Round' in 'Broken'" in f["message"],
           f)
    expect(f["items"][0]["feature_id"] == bad, f)
    expect(r["findings"][0]["code"] == "feature_failed", codes(r))
    expect(r["receipt"]["standing"] == "failed", r["receipt"])

    block(d, "Missed")
    cut = cylinder(d, (100, 100, 0), "z", 2, 5, "Hole", mode="cut")["id"]
    f = find(d.call("check_model"), "feature_warning")
    expect("'Hole' in 'Missed'" in f["message"] and
           f["items"][0]["feature_id"] == cut, f)

    # A mesh three triangles share an edge of.
    d.call("add_part", name="Scan")
    path = os.path.join(work, "folded.stl")
    folded_mesh(path)
    d.call("import_step", path=path, representation="mesh")
    r = d.call("check_model")
    f = find(r, "geometry_invalid")
    expect("in 'Scan'" in f["message"] or "Scan" in str(f["items"]), f)

    # No material, a typed number that is a variable, two loose bodies.
    d.call("add_part", name="Plain")
    d.call("set_variable", name="wide", expression="37", comment="mm, width",
           scope="part")
    box(d, (0, 0, 0), (37, 20, 10), "Slab")
    box(d, (100, 0, 0), (5, 5, 5), "Crumb")
    r = d.call("check_model")
    expect("'Slab'" in find(r, "mass_unknown")["message"] or
           "'Plain'" in find(r, "mass_unknown")["message"], r["findings"])
    f = find(r, "literal_dimension")
    expect(f["severity"] == "note" and "'wide'" in f["message"], f)
    expect("'Crumb'" in find(r, "floating_body")["message"] or
           "'Slab'" in find(r, "floating_body")["message"], r["findings"])
    in_order(r, order)

    # A printed table: its underside hangs in the air, off its one leg.
    d.call("add_part", name="Table")
    d.call("set_print_process", process="fdm", material="pla")
    box(d, (0, 0, 0), (10, 10, 20), "Leg")
    box(d, (-60, -60, 20), (130, 130, 5), "Top")
    r = d.call("check_model")
    f = find(r, "print_problem")
    expect(f["severity"] == "warning" and "'Table'" in f["message"], f)
    # Its top was sketched on a plane in the world, where the leg ends.
    expect("'Top sketch' in 'Table'" in find(r, "world_placement")["message"],
           r["findings"])
    in_order(r, order)

    # The same print modelled where it is used: how it lies is not judged.
    d.call("add_part", name="Shelf")
    d.call("set_print_process", process="fdm", material="pla")
    box(d, (0, 0, 50), (30, 30, 5), "Board")
    f = find(d.call("check_model"), "print_position")
    expect(f["severity"] == "note" and "50 mm off the bed" in f["message"], f)

    # A copy that does not follow its source, which then changes.
    d.call("add_part", name="Source")
    box(d, (0, 0, 0), (10, 10, 10), "Body")
    src = next(p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "Source")
    d.call("add_part", name="Copy")
    d.call("add_feature", feature={"type": "Derived", "name": "Taken",
                                   "source_part": src, "reference": False,
                                   "follow": False})
    expect("source_changed" not in codes(d.call("check_model")), "current")
    d.call("set_active_part", part="Source")
    box(d, (20, 0, 0), (10, 10, 10), "Second")
    f = find(d.call("check_model", part="Copy"), "source_changed")
    expect("'Taken' in 'Copy'" in f["message"], f)


    # A tolerance wider than the plate is thick: its corner reaches the face
    # it does not bound.
    d.call("new_project")
    box(d, (0, 0, 0), (10, 10, 1), "Plate")
    path = os.path.join(work, "loose.brep")
    d.call("export_brep", body=0, path=path)
    with open(path) as f:
        text = f.read()
    expect("Ve\n1e-07\n" in text, "the BREP writer's vertex block")
    with open(path, "w") as f:
        f.write(text.replace("Ve\n1e-07\n", "Ve\n1.5\n", 1))
    d.call("new_project")
    d.call("import_step", path=path)
    f = find(d.call("check_model"), "geometry_invalid")
    expect("a tolerance of 1.5 mm" in f["message"] and
           "at_mm" in f["items"][0], f)

    # A printed part whose table cannot weigh it as printed: its solid mass
    # is known.
    d.call("new_project")
    block(d, "Print", (10, 10, 10))
    d.call("set_print_process", process="fdm", material="pla")
    r = d.call("check_model")
    f = find(r, "mass_doubtful")
    expect(f["severity"] == "note" and "no printed mass" in f["message"], f)
    expect("mass_unknown" not in codes(r), codes(r))

    # A rule's expression that no longer gives a radius the sheet takes.
    d.call("new_project")
    d.call("add_part", name="Tray")
    d.call("set_variable", name="r_bend", expression="3")
    d.call("set_sheet_metal_rules", material="aluminum_6061_t6",
           gauge="1.5mm", bend_radius_mm_expr="r_bend")
    box(d, (0, 0, 0), (20, 20, 1.5), "Blank")
    expect("expression_failed" not in codes(d.call("check_model")), "3 mm")
    d.call("set_variable", name="r_bend", expression="1")
    r = d.call("check_model")
    f = find(r, "expression_failed")
    expect(f["severity"] == "error" and
           "sheet-metal rules in 'Tray'" in f["message"], f)
    in_order(r, order)


def assembly_faults(d, work, order):
    d.call("new_project")
    block(d, "Base", (40, 40, 10))
    block(d, "Peg", (5, 5, 5))
    block(d, "Bare", (5, 5, 5), material=None)
    d.call("add_part", name="Pin")
    d.call("add_assembly", name="Rig")
    base = place(d, "Base", (0, 0, 0), fixed=True)
    sunk = place(d, "Peg", (5, 5, 8), name="Sunk")
    place(d, "Peg", (20, 5, 10.4), name="Hover")
    far = place(d, "Peg", (0, 0, 80), name="Far")
    bare = place(d, "Bare", (30, 30, 10))
    r = d.call("check_model")
    f = find(r, "clash")
    expect(f["severity"] == "error" and "'Sunk'" in f["message"], f)
    it = f["items"][0]
    expect({it["a_ref"], it["b_ref"]} == {base, sunk}, it)
    expect(abs(it["volume_mm3"] - 50.0) < 1e-3 and
           abs(it["depth_mm"] - 2.0) < 1e-6, it)
    expect(5 <= it["at_mm"][0] <= 10 and 8 <= it["at_mm"][2] <= 10, it)
    f = find(r, "floating_part")
    expect(f["items"][0]["occurrence"] == far and "'Far'" in f["message"], f)
    # Its nearest is 'Hover', 15 mm across and 64.6 mm down.
    expect(abs(f["items"][0]["gap_mm"] - (15**2 + 64.6**2)**0.5) < 1e-3, f)
    f = find(r, "near_miss")
    expect(abs(f["items"][0]["gap_mm"] - 0.4) < 1e-3 and
           "'Hover'" in f["message"], f)
    f = find(r, "mass_unknown")
    expect(f["items"][0]["part"] == "Bare" and
           f["items"][0]["occurrence"] == bare, f)
    in_order(r, order)

    # A joint pulled apart, and two mates that cannot both hold.
    def side(occurrence, part, up):
        body = d.call("list_elements", part=part)["bodies"][0]
        face = next(x for x in body["faces"] if x["normal"] == [0, 0, up])
        return {"occurrence": occurrence,
                "face": {"feature_id": body["created_by"],
                         "element": face["name"]}}

    top, under = side(base, "Base", 1), side(far, "Peg", -1)
    ref = {"a": top, "b": side(bare, "Bare", -1)}
    d.call("add_mate", name="Weld", joint={"kind": "weld"}, **ref)
    d.call("set_occurrence_fixed", id=bare, fixed=True)
    d.call("set_occurrence_transform", id=bare,
           transform={"position": [30, 30, 13]})
    d.call("solve_assembly")
    r = d.call("check_model")
    f = find(r, "joint_apart")
    expect(f["severity"] == "error" and "'Weld'" in f["message"], f)
    expect("mate_id" in f["items"][0], f)
    expect("'Bare'" in find(r, "mated_apart")["message"], r["findings"])
    in_order(r, order)

    a = d.call("add_mate", name="Here", type="fastened",
               a=top, b=under)["id"]
    b = d.call("add_mate", name="There", type="fastened", offset=30.0,
               a=top, b=under)["id"]
    r = d.call("check_model")
    f = find(r, "mate_unsolved")
    expect(f["items"][0]["mate_id"] in (a, b), f)
    in_order(r, order)
    d.call("remove_mate", id=b)
    r = d.call("check_model")
    expect("mate_unsolved" not in codes(r), codes(r))

    # What the design is for: one failed, one never measured.
    d.call("set_active_part", part="Base")
    doc = next(p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "Base")
    for name, limit in (("light", 1.0), ("later", 9999.0)):
        d.call("add_requirement", name=name,
               measure={"kind": "mass", "document": doc},
               bound={"kind": "at_most", "value": limit})
        if name == "light":
            d.call("check_requirements")
    r = d.call("check_model")
    f = find(r, "requirement_failed")
    expect("'light'" in f["message"] and "at most 1" in f["message"], f)
    expect("'later'" in find(r, "requirement_unmet")["message"], r["findings"])
    in_order(r, order)
    states = {q["name"]: q["state"] for q in
              d.call("list_requirements")["requirements"]}
    expect(states["later"] == "unchecked", "read, not measured")

    # Named from another tab: the same answer, over the whole tree.
    named = d.call("check_model", part="Rig")
    d.call("set_active_part", part="Rig")
    front = d.call("check_model")
    expect(codes(named) == codes(front) and
           [f["message"] for f in named["findings"]] ==
           [f["message"] for f in front["findings"]],
           f"named {codes(named)}, in front {codes(front)}")

    # A mate's error is what the last solve left and is not saved, so an
    # assembly not in front since the project opened has none. It is solved
    # on a copy, or every mate of it would read as closing.
    d.call("add_mate", name="Again", type="fastened", offset=30.0,
           a=top, b=under)
    awake = d.call("check_model")
    find(awake, "mate_unsolved")
    path = os.path.join(work, "asleep")
    d.call("set_active_part", part="Base")
    d.call("save_project", path=path)
    d.call("open_project", path=path)
    asleep = d.call("check_model", part="Rig")
    expect(codes(asleep) == codes(awake),
           f"asleep {codes(asleep)}, awake {codes(awake)}")
    expect(not d.call("ping")["dirty"], "and nothing was written")
    d.call("set_active_part", part="Rig")
    expect(codes(d.call("check_model")) == codes(awake), "in front again")

    # A fault inside a placed assembly is found from the one above it.
    d.call("add_assembly", name="Whole")
    rig = d.call("add_occurrence", part="Rig")["id"]
    r = d.call("check_model")
    f = find(r, "clash")
    expect(set(f["items"][0][k] for k in ("a_ref", "b_ref")) ==
           {f"{rig}/{base}", f"{rig}/{sunk}"}, f)
    expect("in 'Rig'" in find(r, "joint_apart")["message"], r["findings"])


def not_held(d, order):
    d.call("new_project")
    block(d, "Base", (40, 40, 10))
    block(d, "Tab", (5, 5, 5))
    d.call("add_assembly", name="Held")
    base = place(d, "Base", (0, 0, 0), fixed=True)
    on = place(d, "Tab", (5, 5, 10), name="Welded")
    d.call("add_mate", name="Weld", joint={"kind": "weld"},
           a={"occurrence": base}, b={"occurrence": on})
    r = d.call("check_model")
    expect(r["findings"] == [] and
           check(r, "attachment")["status"] == "passed", r)
    # Resting on the base is not being held by it.
    loose = place(d, "Tab", (25, 25, 10), name="Resting")
    r = d.call("check_model")
    f = find(r, "not_held")
    expect(f["severity"] == "warning" and "'Resting'" in f["message"] and
           f["items"][0]["occurrence"] == loose, f)
    expect("floating_part" not in codes(r), "it touches")
    in_order(r, order)
    # Two fixed pieces: which one stands still is the asker's to say.
    d.call("set_occurrence_fixed", id=loose, fixed=True)
    place(d, "Tab", (100, 0, 0), name="Apart", fixed=True)
    c = check(d.call("check_model"), "attachment")
    expect(c["status"] == "could_not_run" and "ground" in c["why"], c)
    c = check(d.call("check_model", ground=[base]), "attachment")
    expect(c["status"] == "found", c)


def placements(d, work, order):
    """A seat whose face is gone, a screw that joins nothing, a placement of
    a part the project does not have."""
    d.call("new_project")
    block(d, "Plate", (40, 40, 10))
    hole = cylinder(d, (20, 20, 0), "z", 2.25, 10, "Hole", mode="cut")["id"]
    block(d, "Peg", (5, 5, 5))
    d.call("add_assembly", name="Seated")
    plate = place(d, "Plate", (0, 0, 0), fixed=True)
    peg = place(d, "Peg", (20, 20, 10))
    d.call("attach_occurrence", occurrence=peg, to=plate, seat="hole")
    screw = d.call("add_fastener", standard="iso4762", size="M4", length=8,
                   position=[20.0, 20.0, 10.0])
    r = d.call("check_model", ground=[plate])
    expect("placement_failed" not in codes(r), codes(r))
    f = find(r, "hold_refused")
    expect(f["severity"] == "warning" and "holds nothing" in f["message"] and
           "'ISO 4762 M4x8'" in f["message"], (f, screw))
    in_order(r, order)
    d.call("set_active_part", part="Plate")
    d.call("delete_feature", feature_id=hole)
    d.call("set_active_part", part="Seated")
    r = d.call("check_model")
    f = find(r, "placement_failed")
    expect("'Peg' could not be attached" in f["message"] and
           f["items"][0]["occurrence"] == peg, f)
    in_order(r, order)

    # delete_part refuses a placed part, so only a file edited outside the
    # app can say this.
    d.call("new_project")
    block(d, "Base")
    block(d, "Lost")
    d.call("add_assembly", name="Short")
    place(d, "Base", (0, 0, 0), fixed=True)
    gone = place(d, "Lost", (0, 0, 10))
    path = os.path.join(work, "short")
    d.call("save_project", path=path)
    lost = next(p["id"] for p in d.call("list_parts")["parts"]
                if p["name"] == "Lost")
    file = glob.glob(os.path.join(path, "assemblies", "Short", "occurrences",
                                  f"{gone}-*.json"))[0]
    with open(file) as f:
        row = json.load(f)
    keys = [k for k, v in row.items() if "part" in k.lower() and v == lost]
    expect(len(keys) == 1, f"the placement names its part: {row}")
    row[keys[0]] = 999
    with open(file, "w") as f:
        json.dump(row, f)
    d.call("open_project", path=path)
    d.call("set_active_part", part="Short")
    r = d.call("check_model")
    f = find(r, "part_missing")
    expect(f["severity"] == "error" and
           f["items"][0]["occurrence"] == gone, f)
    in_order(r, order)


def routes(d, work, order):
    """A hose bent tighter than it goes. Asked for from another tab after
    the project opened, before its routes are solved, it is not passed."""
    d.call("new_project")
    for name, z in (("port a", [1, 0, 0]), ("port b", [0, -1, 0])):
        d.call("add_part", name=name)
        d.call("add_feature", feature={
            "type": "Frame", "name": "p", "kind": "explicit",
            "origin": [0, 0, 0], "z_axis": z, "x_axis": [0, 0, 1],
            "route": {"bore_mm": 12.0}})
    d.call("add_assembly", name="Hosed")
    a = d.call("add_occurrence", part="port a", fixed=True)["id"]
    b = d.call("add_occurrence", part="port b", fixed=True, transform={
        "position": [60, 60, 0]})["id"]
    d.call("add_route", kind="hose", name="Hose", od_mm=6.0, wall_mm=1.0,
           min_bend_radius_mm=200.0,
           nodes=[{"stop": {"occurrence": a, "frame": "p"}},
                  {"stop": {"occurrence": b, "frame": "p"}}])
    r = d.call("check_model")
    f = next(f for f in r["findings"]
             if f["code"] in ("route_problem", "route_failed"))
    expect("'Hose'" in f["message"] and "route_id" in f["items"][0], f)
    in_order(r, order)
    # The fitting it ends on goes.
    d.call("set_active_part", part="port b")
    d.call("delete_feature",
           feature_id=d.call("get_state")["features"][0]["id"])
    d.call("set_active_part", part="Hosed")
    f = find(d.call("check_model"), "route_failed")
    expect(f["severity"] == "error" and "does not solve" in f["message"], f)
    d.call("set_active_part", part="port b")
    d.call("undo")
    d.call("set_active_part", part="Hosed")
    expect("route_failed" not in codes(d.call("check_model")), "it is back")
    path = os.path.join(work, "hosed")
    d.call("set_active_part", part="port a")
    d.call("save_project", path=path)
    d.call("open_project", path=path)
    c = check(d.call("check_model", part="Hosed"), "routes")
    expect(c["status"] in ("partial", "found"), c)


def grouped(d):
    d.call("new_project")
    block(d, "Bar", (400, 10, 10))
    block(d, "Tile", (5, 5, 5))
    for i in range(3):
        block(d, f"Odd {i}", (5, 5, 5), material=None)
    d.call("add_assembly", name="Row")
    place(d, "Bar", (0, 0, 0), fixed=True)
    for i in range(20):
        place(d, "Tile", (10 * i, 0, 9), name=f"Tile {i}")
    for i in range(3):
        place(d, f"Odd {i}", (300 + 10 * i, 0, 10))
    r = d.call("check_model")
    clashes = [f for f in r["findings"] if f["code"] == "clash"]
    expect(len(clashes) == 1 and clashes[0]["count"] == 20, codes(r))
    expect(len(clashes[0]["items"]) == 10 and clashes[0]["more"] == 10,
           clashes)
    r = d.call("check_model", max_items=30)
    expect(len(find(r, "clash")["items"]) == 20, "max_items lists them all")
    # Out of time is said, and nothing is made of the pairs not looked at.
    r = d.call("check_model", deadline_s=1e-6)
    c = check(r, "contact")
    expect(c["status"] == "not_checked" and "time ran out" in c["why"], c)
    expect(not r["complete"] and "floating_part" not in codes(r), codes(r))
    r = d.call("check_model")
    # Three parts with no mass are a line each: few enough to name.
    expect(codes(r).count("mass_unknown") == 3, codes(r))


def slow_ones(d):
    d.call("new_project")
    block(d, "Arm", (30, 4, 4))
    block(d, "Stop", (4, 4, 4))
    d.call("add_part", name="Ground")
    d.call("add_assembly", name="Swing")
    ground = d.call("add_occurrence", part="Ground", fixed=True)["id"]
    arm = d.call("add_occurrence", part="Arm")["id"]
    place(d, "Stop", (-4, 20, 0), fixed=True)
    axle = d.call("add_mate", type="revolute", name="Axle",
                  a={"occurrence": ground, "origin": True},
                  b={"occurrence": arm, "origin": True}, flipped=False)["id"]
    study = d.call("add_motion_study", name="Turn", driver=axle,
                   **{"from": 0}, to=360, samples=13,
                   clash_mode="exact")["id"]
    r = d.call("check_model")
    c = check(r, "motion")
    expect(c["status"] == "not_checked" and "'Turn' not run" in c["why"] and
           'run: ["motion"]' in c["why"], c)
    expect(not r["complete"], "a study that did not run is not complete")
    expect("motion" in r["summary"], r["summary"])
    refused(d, "check_model", "takes fasteners, motion and studies",
            run=["everything"])
    refused(d, "batch", "rollback",
            calls=[{"method": "check_model", "params": {"run": ["motion"]}}])
    refused(d, "check_model", "set_active_part there first", part="Arm",
            run=["motion"])
    r = d.call("check_model", run=["motion"])
    expect(check(r, "motion")["status"] == "found", check(r, "motion"))
    f = find(r, "motion_clash")
    expect(f["items"][0]["study_id"] == study and "'Turn'" in f["message"], f)
    # The result it kept is read by a call without `run`.
    expect("motion_clash" in codes(d.call("check_model")), "the kept result")

    d.call("set_active_part", part="Arm")
    d.call("add_study", name="Bend")
    d.call("set_active_part", part="Arm")
    c = check(d.call("check_model"), "studies")
    expect(c["status"] == "not_checked" and "'Bend' not run" in c["why"], c)
    # `run` starts it and waits for it: one that has no load says why.
    study = d.call("list_studies")["studies"][0]["id"]
    c = check(d.call("check_model", run=["studies"]), "studies")
    expect(c["status"] == "not_checked" and
           ("did not run: " in c["why"] or "failed: " in c["why"]), c)
    arm = d.call("list_elements")["bodies"][0]
    face = {tuple(f["normal"]): {"feature_id": arm["created_by"],
                                 "element": f["name"]} for f in arm["faces"]}
    d.call("add_load", study=study, type="fixed", face=face[(-1, 0, 0)])
    d.call("add_load", study=study, type="force", face=face[(1, 0, 0)],
           magnitude=10.0, direction=[0, 0, -1])
    d.call("set_active_part", part="Arm")
    c = check(d.call("check_model", run=["studies"]), "studies")
    feats = d.call("ping").get("features", {})
    if feats.get("fem") and feats.get("mesher"):
        expect(c["status"] == "passed" and
               c["covered"].startswith("1 current result of 1"), c)
        expect(check(d.call("check_model"), "studies")["status"] == "passed",
               "the result it kept")
    else:       # a build without a mesher says that is why
        expect(c["status"] == "not_checked" and "failed: " in c["why"], c)
    expect(not d.call("background_jobs")["jobs"], "nothing left running")

    # A screw in the air.
    d.call("set_active_part", part="Swing")
    d.call("add_fastener", standard="iso4762", size="M4", length=10,
           position=[0.0, 0.0, 200.0])
    r = d.call("check_model")
    c = check(r, "fasteners")
    expect(c["status"] == "not_checked" and "check_fasteners" in c["why"], c)
    r = d.call("check_model", run=["fasteners"])
    expect(find(r, "fastener_problem")["severity"] == "warning", codes(r))


def reads_only(d, app, work):
    world = World(d, app, work)
    parts = [p["name"] for p in d.call("list_parts")["parts"]]
    d.call("set_active_part", part=parts[0])
    files = world.settle()
    before = world.cheap()
    for name in parts:
        if name.endswith("simulation"):
            continue
        d.call("check_model", part=name)
    d.call("check_model")
    # In a batch, which runs it on the frame: the same answer.
    alone = d.call("check_model", part="Swing")
    d.call("set_active_part", part="Swing")
    d.call("set_active_part", part=parts[0])
    batched = d.call("batch", calls=[
        {"method": "check_model", "params": {"part": "Swing"}}])
    after = world.cheap()
    expect(not changed(before, after), changed(before, after))
    got = batched["results"][0]
    got = got.get("result", got)
    expect(codes(got) == codes(alone), (codes(got), codes(alone)))
    expect(world.settle() == files, "the saved project is the same")


def refusals(d):
    refused(d, "check_model", "deadline_s", deadline_s=0)
    refused(d, "check_model", "max_items", max_items=0)
    refused(d, "check_model", "is a part", part="Arm", ground=["x"])
    d.call("create_drawing", name="Sheet")
    refused(d, "check_model", "check_drawing")
    refused(d, "check_model", "no", part="Nowhere")


def cancel_check(binary):
    with launch(binary, env=dict(os.environ,
                                 LOBOLE_TEST_CHECK_MODEL_MS="60000")) as app:
        d = app.client
        d.call("new_project")
        block(d, "Base")
        out = {}

        def ask():
            try:
                out["answer"] = Client.wait_for(app.port).call("check_model")
            except Exception as e:  # noqa: BLE001 -- read for its words
                out["error"] = str(e)

        asking = threading.Thread(target=ask)
        asking.start()
        until = time.monotonic() + 20
        jobs = []
        while not jobs and time.monotonic() < until:
            jobs = [j for j in d.call("background_jobs")["jobs"]
                    if j["kind"] == "check_model"]
        expect(jobs and jobs[0]["cancellable"], f"the job is listed: {jobs}")
        d.call("cancel_background_job", kind="check_model")
        asking.join(20)
        expect("cancelled" in out.get("error", ""), out)


def unbuilt(binary, work):
    """A heavy feature whose build was cancelled as the project opened."""
    env = dict(os.environ, LOBOLE_TEST_HEAVY_FORCE="1",
               LOBOLE_TEST_HEAVY_DELAY_MS="4000")
    path = os.path.join(work, "heavy.lob")
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        body = block(d, "Plug", (40, 30, 20))
        cylinder(d, (20, 15, -1), "z", 5, 22, "Bore", mode="cut")
        bore = d.call("query_geometry", element_type="face",
                      on_point=[25, 15, 10], max_distance=0.05,
                      max_results=5)["matches"][0]["element"]
        d.call("add_feature", feature={
            "type": "DeleteFace", "name": "Fill", "body_id": body,
            "faces": [{"feature_id": body, "element": bore}]})
        d.call("save_project", path=path)
    # Rebuilt, not read back: the kept geometry goes.
    for kept in glob.glob(os.path.join(path, "parts", "*", "geometry")):
        shutil.rmtree(kept)
    with launch(binary, env=env) as app:
        d = app.client
        opening = threading.Thread(
            target=lambda: Client.wait_for(app.port).call("open_project",
                                                          path=path))
        opening.start()
        until = time.monotonic() + 20
        while time.monotonic() < until and not any(
                j["kind"] == "feature"
                for j in d.call("background_jobs")["jobs"]):
            time.sleep(0.02)
        d.call("cancel_background_job", kind="feature")
        opening.join(30)
        f = find(d.call("check_model", part="Plug"), "feature_not_built")
        expect(f["severity"] == "error" and
               "'Fill' in 'Plug' is not built (cancelled)" in f["message"], f)


def main():
    order = source_codes()
    expect(len(order) > 20, "the source's table is read")
    expect(documented_codes() == order,
           "docs/inspect/README.md lists every code, worst first:\n"
           f"{documented_codes()}\n{order}")
    work = tempfile.mkdtemp(prefix="lobole_check_model_")
    with launch(sys.argv[1]) as app:
        d = app.client
        clean(d)
        part_faults(d, work, order)
        assembly_faults(d, work, order)
        not_held(d, order)
        placements(d, work, order)
        routes(d, work, order)
        grouped(d)
        slow_ones(d)
        reads_only(d, app, work)
        refusals(d)
    cancel_check(sys.argv[1])
    unbuilt(sys.argv[1], work)
    print("check_model_smoke: OK")


if __name__ == "__main__":
    main()
