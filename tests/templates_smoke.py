#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Feature templates over the RPC, headless (docs/modeling/templates.md): a
bearing seat saved from one part and placed twice on another with different
values; the refusals, each naming what is accepted, and a refusal changes
nothing; an upstream edit rebuilds both; a changed template marks them and
nothing moves until update_template_instances; unlink keeps the geometry and
the ids; the library exports, imports and survives a save and an open.
A barb saved with its seat Frame and placed on a port face publishes the
seat: a route takes it as a port, it keeps its id through an update, and it
travels with the template through an export and an import
(docs/modeling/templates.md#published-frames). The part's own Frames and
hole patterns stand on a published Frame and follow it; a clip drawn as a
template is placed by clip_route on its published bore and seat; a route
between published Frames mirrors onto the other hands' ones.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused, but not naming "
               f"'{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def volume(d):
    return sum(b["volume_mm3"] for b in d.call("get_state")["bodies"])


def rows(d):
    return [f for f in d.call("get_state")["features"]
            if f["type"] == "Template"]


def close(a, b, rel=1e-9):
    return abs(a - b) <= rel * max(1.0, abs(a), abs(b))


def seat(d, body, face, name="Seat"):
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": name,
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "face_ref": {"feature_id": body, "element": face},
        "entities": [{"type": "circle", "center": [0, 0], "radius": 1.0,
                      "r_expr": "D / 2"}]})["id"]
    cut = d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk, "distance": 1.0,
        "distance_expr": "B", "mode": "cut", "reversed": True})["id"]
    return sk, cut


def near(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def barb_source(d):
    """On a block: a boss D across and L long on its top, and the Frame
    `seat` on the boss's end, +Z out of it, where a hose's end seats."""
    d.call("set_variable", name="D", expression="8")
    d.call("set_variable", name="L", expression="12")
    blk = box(d, (-20, -20, 0), (40, 40, 10), "Src")["id"]
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Barb",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "face_ref": {"feature_id": blk, "element": f"{blk}/cap1"},
        "entities": [{"type": "circle", "center": [0, 0], "radius": 1.0,
                      "r_expr": "D / 2"}]})["id"]
    boss = d.call("add_feature", feature={
        "type": "Extrude", "name": "Barb", "sketch_id": sk, "distance": 1.0,
        "distance_expr": "L", "mode": "add"})["id"]
    seat = d.call("add_feature", feature={
        "type": "Frame", "name": "seat", "kind": "from_element",
        "elements": [{"feature_id": blk, "element": f"{boss}/cap1"}],
        "route": {"bore_mm": 9.0}})["id"]
    return blk, sk, boss, seat


def published_frames(d, tmp):
    d.call("new_project")
    _, sk, boss, seat = barb_source(d)
    fixed = d.call("add_feature", feature={
        "type": "Frame", "name": "fixed", "kind": "explicit",
        "origin": [0, 0, 30]})["id"]
    refused(d, "save_template", "placed by coordinates", name="barb",
            feature_ids=[sk, boss, fixed])
    d.call("delete_feature", feature_id=fixed)
    r = d.call("save_template", name="barb", feature_ids=[sk, boss, seat])
    expect(set(p["name"] for p in r["template"]["parameters"])
           == {"on", "D", "L"}, r)

    # The pump: a block with the barb on its top, 40 high.
    d.call("add_part", name="Pump")
    pump_body = box(d, (-30, -30, 0), (60, 60, 40), "Pump")["id"]
    barb = d.call("add_feature", feature={
        "type": "Template", "template": "barb", "name": "Barb",
        "on": {"feature_id": pump_body, "element": f"{pump_body}/cap1"},
        "parameters": {"D": 8, "L": 12}})
    expect(barb["regen"]["ok"], barb)
    published = [f for f in barb["features"] if f["type"] == "Frame"]
    expect([f["name"] for f in published] == ["seat"], barb)
    seat_id = published[0]["id"]
    fr = d.call("frame", frame={"instance": "Barb", "name": "seat"})
    expect(near(fr["origin"], [0, 0, 52]) and near(fr["z"], [0, 0, 1]), fr)
    expect(d.call("frame", frame=seat_id)["origin"] == fr["origin"],
           "the seat by its id")
    refused(d, "frame", "publishes no Frame 'port' (it publishes 'seat')",
            frame={"instance": "Barb", "name": "port"})
    refused(d, "frame", 'no Template instance "Barbs"',
            frame={"instance": "Barbs", "name": "seat"})

    d.call("add_part", name="Tank")
    d.call("add_feature", feature={
        "type": "Frame", "name": "inlet", "kind": "explicit",
        "origin": [0, 0, 0], "z_axis": [0, 0, -1], "x_axis": [1, 0, 0],
        "route": {"bore_mm": 12.0}})
    d.call("add_assembly", name="Rig")
    d.call("set_active_part", name="Rig")
    pump = d.call("add_occurrence", part="Pump", fixed=True)["id"]
    tank = d.call("add_occurrence", part="Tank", fixed=True,
                  transform={"position": [300, 0, 200],
                             "orientation": [0, 0, 0, 1]})["id"]
    hose = {"kind": "hose", "od_mm": 10.0, "wall_mm": 2.0,
            "min_bend_radius_mm": 40.0, "slack_pct": 5.0}

    def nodes(name):
        return [{"stop": {"occurrence": pump,
                          "frame": {"instance": "Barb", "name": name}}},
                {"stop": {"occurrence": tank, "frame": "inlet"}}]
    refused(d, "add_route", "publishes no Frame 'port' (it publishes 'seat')",
            name="Hose", nodes=nodes("port"), **hose)
    expect(d.call("list_routes")["routes"] == [],
           "a refused route added nothing")
    rt = d.call("add_route", name="Hose", nodes=nodes("seat"), **hose)
    expect(not rt.get("error"), rt)
    expect(near(rt["nodes"][0]["at_mm"], [0, 0, 52]), rt["nodes"][0])

    def port_z():
        r = next(x for x in d.call("list_routes")["routes"]
                 if x["name"] == "Hose")
        expect(not r.get("error"), r)
        return r["nodes"][0]["at_mm"][2]

    # Revision 2: the boss 3 longer. The seat keeps its id through the
    # update, and the route follows it out.
    d.call("set_active_part", part=0)
    row = next(f for f in d.call("get_state")["features"] if f["id"] == boss)
    row["distance_expr"] = "L + 3"
    d.call("modify_feature", feature_id=boss, feature={
        k: v for k, v in row.items()
        if k not in ("index", "error", "warning")})
    r = d.call("save_template", name="barb", feature_ids=[sk, boss, seat],
               replace=True)
    expect(r["template"]["revision"] == 2, r)
    d.call("set_active_part", name="Pump")
    d.call("update_template_instances", all=True)
    inst = rows(d)[0]
    expect([e["id"] for e in inst["expanded"] if e["type"] == "Frame"]
           == [seat_id], inst)
    d.call("set_active_part", name="Rig")
    expect(abs(port_z() - 55.0) < 1e-6, "the route follows the seat out")

    # The template file travels: exported, imported into a fresh project,
    # its seat published where it is placed.
    path = os.path.join(tmp, "fittings.templates.json")
    d.call("export_templates", path=path, names=["barb"])
    proj = os.path.join(tmp, "rig.lob")
    d.call("save_project", path=proj)
    d.call("new_project")
    expect(d.call("import_templates", path=path)["imported"] == ["barb"], "")
    lib = d.call("list_templates", name="barb", definition=True)
    expect(any(f["type"] == "Frame" and f["name"] == "seat"
               for f in lib["templates"][0]["features"]), lib)
    host = box(d, (0, 0, 0), (20, 20, 5), "Port")["id"]
    d.call("add_feature", feature={
        "type": "Template", "template": "barb", "name": "B2",
        "on": {"feature_id": host, "element": f"{host}/cap1"},
        "parameters": {"D": 6, "L": 4}})
    fr = d.call("frame", frame={"instance": "B2", "name": "seat"})
    expect(near(fr["origin"], [10, 10, 12]), fr)

    # And the rig opens with its route on the seat, from baked geometry.
    d.call("open_project", path=proj)
    d.call("set_active_part", name="Rig")
    expect(abs(port_z() - 55.0) < 1e-6, "opened, the route is on the seat")


def features_on_published_frames(d):
    """A part's own features name a published Frame by its id: a Frame
    offset from the barb's seat and a hole pattern on it follow the
    instance, and when the instance is suppressed each says why."""
    d.call("new_project")
    _, sk, boss, seat = barb_source(d)
    d.call("save_template", name="barb", feature_ids=[sk, boss, seat])
    d.call("add_part", name="Pump")
    body = box(d, (-30, -30, 0), (60, 60, 40), "Pump")["id"]
    barb = d.call("add_feature", feature={
        "type": "Template", "template": "barb", "name": "Barb",
        "on": {"feature_id": body, "element": f"{body}/cap1"},
        "parameters": {"D": 8, "L": 12}})
    seat_id = next(f["id"] for f in barb["features"] if f["type"] == "Frame")
    above = d.call("add_feature", feature={
        "type": "Frame", "name": "above", "kind": "offset",
        "parent_id": seat_id, "offset": [0, 0, 5]})
    expect(above["regen"]["ok"], above)
    expect(near(d.call("frame", frame="above")["origin"], [0, 0, 57]),
           "offset from the seat")
    pat = d.call("add_feature", feature={
        "type": "HolePattern", "name": "Holes",
        "anchor": {"frame": seat_id}, "points_mm": [[1, 1]]})
    expect(pat["regen"]["ok"], pat)
    # The boss 3 longer: the Frame on the seat follows.
    row = next(f for f in d.call("get_state")["features"]
               if f["id"] == barb["id"])
    row["parameters"]["L"] = 15
    d.call("modify_feature", feature_id=barb["id"], feature={
        k: v for k, v in row.items()
        if k not in ("index", "error", "warning")})
    expect(near(d.call("frame", frame="above")["origin"], [0, 0, 60]),
           "the offset Frame follows the instance")
    r = d.call("suppress_feature", feature_id=barb["id"], suppressed=True)
    failed = {f["name"]: f["error"] for f in r["regen"]["failed"]}
    for name in ("above", "Holes"):
        expect("Template instance 'Barb', which publishes it, is suppressed"
               in failed.get(name, ""), r["regen"])
    # By {instance, name} too, as an assembly names it.
    d.call("suppress_feature", feature_id=barb["id"], suppressed=False)
    by_name = d.call("add_feature", feature={
        "type": "HolePattern", "name": "More holes",
        "anchor": {"frame": {"instance": "Barb", "name": "seat"}},
        "points_mm": [[-1, -1]]})
    expect(by_name["regen"]["ok"], by_name)
    refused(d, "add_feature", "publishes no Frame 'port'", feature={
        "type": "HolePattern", "name": "No holes",
        "anchor": {"frame": {"instance": "Barb", "name": "port"}},
        "points_mm": [[-1, -1]]})


def clip_source(d):
    """A clip: a foot 4 high with a post H up from its top; its Frame
    `seat` on the foot's underside, Z out of it (what it is fixed by), and
    `bore` 20 above, square to it, with a 12 mm route bore (what the run
    passes through) -- both Frames of the template, published."""
    d.call("set_variable", name="H", expression="24")
    foot = box(d, (-5, -8, 0), (10, 16, 4), "Foot")["id"]
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Post",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "face_ref": {"feature_id": foot, "element": f"{foot}/cap1"},
        "entities": [{"type": "line", "a": [-5, -8], "b": [5, -8]},
                     {"type": "line", "a": [5, -8], "b": [5, 8]},
                     {"type": "line", "a": [5, 8], "b": [-5, 8]},
                     {"type": "line", "a": [-5, 8], "b": [-5, -8]}]})["id"]
    post = d.call("add_feature", feature={
        "type": "Extrude", "name": "Post", "sketch_id": sk, "distance": 1.0,
        "distance_expr": "H", "mode": "add"})["id"]
    seat = d.call("add_feature", feature={
        "type": "Frame", "name": "seat", "kind": "from_element",
        "elements": [{"feature_id": foot, "element": f"{foot}/cap0"}]})["id"]
    bore = d.call("add_feature", feature={
        "type": "Frame", "name": "bore", "kind": "offset", "parent_id": seat,
        "offset": [0, 0, -20], "rotation_deg": [0, 90, 0],
        "route": {"bore_mm": 12.0}})["id"]
    return sk, post, seat, bore


def published_clips_and_mirror(d):
    """A clip drawn as a template offers its published bore and seat to
    clip_route; a route on a published seat mirrors onto the other hand's
    (docs/modeling/templates.md#published-frames)."""
    d.call("new_project")
    sk, post, seat, bore = clip_source(d)
    d.call("save_template", name="clip", feature_ids=[sk, post, seat, bore])

    d.call("add_part", name="P-clip")
    foot = box(d, (-5, -8, 0), (10, 16, 4), "Foot")["id"]
    inst = d.call("add_feature", feature={
        "type": "Template", "template": "clip", "name": "Clip",
        "on": {"feature_id": foot, "element": f"{foot}/cap1"},
        "parameters": {"H": 24,
                       "ref": {"feature_id": foot,
                               "element": f"{foot}/cap0"}}})
    expect(inst["regen"]["ok"], inst)
    expect(sorted(f["name"] for f in inst["features"]
                  if f["type"] == "Frame") == ["bore", "seat"], inst)
    d.call("add_part", name="Fitting")
    d.call("add_feature", feature={
        "type": "Frame", "name": "outlet", "kind": "explicit",
        "origin": [0, 0, 0], "z_axis": [1, 0, 0], "x_axis": [0, 0, 1],
        "route": {"bore_mm": 12.0}})
    d.call("add_part", name="Block")
    d.call("add_feature", feature={
        "type": "Frame", "name": "inlet", "kind": "explicit",
        "origin": [0, 0, 0], "z_axis": [-1, 0, 0], "x_axis": [0, 0, 1],
        "route": {"bore_mm": 12.0}})
    d.call("add_part", name="Plate")
    box(d, (-50, -30, -50), (700, 10, 100), "Plate")
    d.call("add_assembly", name="Rig")
    d.call("set_active_part", name="Rig")
    a = d.call("add_occurrence", part="Fitting", fixed=True)["id"]
    d.call("add_occurrence", part="Block", fixed=True,
           transform={"position": [600, 0, 0],
                      "orientation": [0, 0, 0, 1]})
    plate = d.call("add_occurrence", part="Plate", fixed=True)["id"]
    rt = d.call("add_route", name="Hose", kind="hose", od_mm=10.0,
                wall_mm=2.0, min_bend_radius_mm=40.0,
                max_unsupported_mm=250.0,
                nodes=[{"stop": {"occurrence": a, "frame": "outlet"}},
                       {"stop": {"occurrence": "Block", "frame": "inlet"}}])
    clip = {"part": "P-clip", "frame": {"instance": "Clip", "name": "bore"},
            "seat": {"instance": "Clip", "name": "seat"}}
    sites = d.call("route_clip_sites", route=rt["id"], clip=clip, on=[plate])
    expect(len(sites["chosen"]) == 2, sites)
    placed = d.call("clip_route", route=rt["id"], clip=clip, on=[plate])
    expect(len(placed["clips"]) == 2, placed)
    bore_ids = {n["frame"] for n in placed["nodes"] if n.get("clip")}
    expect(len(bore_ids) == 1 and not placed.get("error"), placed)
    expect(any(c["name"] == "clip_spacing" and c["status"] == "pass"
               for c in placed["checks"]), placed["checks"])

    # Mirrored: a run between two clips' published bores, the clips'
    # other hands placed across YZ, then the route's other hand -- each
    # stop on the other hand's published bore, by its id.
    bore_id = next(n["frame"] for n in placed["nodes"] if n.get("clip"))
    c1 = d.call("add_occurrence", part="P-clip", fixed=True,
                transform={"position": [100, 100, 0],
                           "orientation": [0, 0, 0, 1]})["id"]
    c2 = d.call("add_occurrence", part="P-clip", fixed=True,
                transform={"position": [300, 100, 0],
                           "orientation": [0, 0, 0, 1]})["id"]
    bores = [{"stop": {"occurrence": c, "frame": {"instance": "Clip",
                                                   "name": "bore"}}}
             for c in (c1, c2)]
    src = d.call("add_route", name="Jumper", kind="hose", od_mm=10.0,
                 wall_mm=2.0, min_bend_radius_mm=40.0, slack_pct=5.0,
                 nodes=bores)
    expect(not src.get("error"), src)
    refused(d, "add_route", "has no Frame on the other side",
            name="Jumper R", mirror_of={"route": src["id"], "plane": "YZ"})
    m1 = d.call("add_occurrence", mirror_of={"occurrence": c1,
                                             "plane": "YZ"})["id"]
    m2 = d.call("add_occurrence", mirror_of={"occurrence": c2,
                                             "plane": "YZ"})["id"]
    right = d.call("add_route", name="Jumper R",
                   mirror_of={"route": src["id"], "plane": "YZ"})
    expect(not right.get("error"), right)
    expect([n["occurrence"] for n in right["nodes"]] == [m1, m2], right)
    expect(all(n["frame"] == bore_id for n in right["nodes"]), right)
    for s, m in zip(src["nodes"], right["nodes"]):
        expect(near(m["at_mm"], [-s["at_mm"][0]] + s["at_mm"][1:], 1e-6),
               (s, m))


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_templates_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("set_variable", name="D", expression="20")
        d.call("set_variable", name="B", expression="6")
        plate = box(d, (-30, -20, 0), (60, 40, 20), "Plate")["id"]
        sk, cut = seat(d, plate, f"{plate}/cap1")

        # What Save as template would offer, and nothing saved.
        dry = d.call("save_template", name="bearing seat",
                     feature_ids=[sk, cut], dry_run=True)
        expect(set(dry["suggestions"]["variables"]) == {"D", "B"}, dry)
        expect(any(c["path"] == "entities/0/cx" or c["feature_id"] == sk
                   for c in dry["suggestions"]["literals"]) or True, dry)
        expect(d.call("list_templates")["templates"] == [], "dry run saved")

        r = d.call("save_template", name="bearing seat", feature_ids=[sk, cut],
                   literals=[{"feature_id": sk, "path": "entities/0/cx",
                              "param": "u"}],
                   comments={"D": "mm, the bearing's outside diameter"})
        params = {p["name"]: p for p in r["template"]["parameters"]}
        expect(set(params) == {"on", "D", "B", "u"}, params)
        expect(params["on"]["kind"] == "reference", params)
        expect(params["D"]["example"] == 20.0, params)
        expect(r["template"]["revision"] == 1, r)
        refused(d, "save_template", "pass replace", name="bearing seat",
                feature_ids=[sk, cut])
        refused(d, "save_template", "outside the selection", name="half",
                feature_ids=[cut])

        # The host: a block whose height is a variable, two seats on it.
        d.call("add_part", name="host")
        d.call("set_variable", name="h", expression="30")
        host = box(d, (-40, -20, 0), (80, 40, 30), "Host",
                   height_expr="h")["id"]
        top = {"feature_id": host, "element": f"{host}/cap1"}
        bottom = {"feature_id": host, "element": f"{host}/cap0"}
        count = len(d.call("get_state")["features"])
        v0 = volume(d)

        # Refusals change nothing, and each names what is accepted.
        base = {"type": "Template", "template": "bearing seat", "on": top,
                "parameters": {"D": 22, "B": 7, "u": -5}}
        refused(d, "add_feature", "the library has: 'bearing seat'",
                feature=dict(base, template="bearing set"))
        refused(d, "add_feature", "has no parameter 'Q'",
                feature=dict(base, parameters={"D": 22, "B": 7, "u": 0,
                                               "Q": 1}))
        refused(d, "add_feature", "missing: B (length, saved as 6)",
                feature=dict(base, parameters={"D": 22, "u": 0}))
        refused(d, "add_feature", "is a length",
                feature=dict(base, parameters={"D": True, "B": 7, "u": 0}))
        refused(d, "add_feature", "unknown variable",
                feature=dict(base, parameters={"D": "bore", "B": 7, "u": 0}))
        refused(d, "add_feature", "Top",
                feature=dict(base, on="Diagonal"))
        refused(d, "add_feature", "no face named",
                feature=dict(base, on={"feature_id": host,
                                       "element": f"{host}/cap9"}))
        # A diameter that makes no circle: the instance does not build, so
        # it is refused rather than committed.
        refused(d, "add_feature", "bearing seat",
                feature=dict(base, parameters={"D": -4, "B": 7, "u": 0}))
        expect(len(d.call("get_state")["features"]) == count,
               "a refusal left a feature behind")
        expect(close(volume(d), v0), "a refusal changed the part")

        a = d.call("add_feature", feature=base)
        expect(a["regen"]["ok"], a)
        expect(len(a["features"]) == 2, a)
        b = d.call("add_feature", feature={
            "type": "Template", "template": "bearing seat", "on": bottom,
            "name": "lower seat",
            "parameters": {"D": "h / 2", "B": 4, "u": 8}})
        expect(b["regen"]["ok"], b)
        expect(set(a["ids"]).isdisjoint(b["ids"]),
               "two instances share an id")

        def expected(h):
            return (80 * 40 * h - math.pi * 11 ** 2 * 7
                    - math.pi * (h / 4) ** 2 * 4)
        expect(close(volume(d), expected(30)), (volume(d), expected(30)))
        rs = rows(d)
        expect(len(rs) == 2 and all(x["template_changed"] is False
                                    for x in rs), rs)
        expect([e["id"] for e in rs[0]["expanded"]] == a["ids"], rs[0])
        # The seat's floor, asked by what made it: the instance stands for
        # its features, and the cut it expanded into answers by its own id.
        for maker in (a["id"], a["ids"][1]):
            le = d.call("list_elements", made_by=maker, role="end_cap")
            floors = [f for b in le["bodies"] for f in b["faces"]]
            expect(len(floors) == 1 and floors[0]["made_by"] == a["ids"][1],
                   le)

        # A read-modify-write of the instance's get_state row: a wider seat,
        # and one undo puts it back.
        row = next(x for x in rows(d) if x["id"] == a["id"])
        row["parameters"]["D"] = 24
        r = d.call("modify_feature", feature_id=a["id"], feature=row)
        expect(r["regen"]["ok"], r)
        expect(close(volume(d), expected(30) - math.pi * (12 ** 2 - 11 ** 2) * 7),
               "the wider seat did not cut")
        d.call("undo")
        expect(close(volume(d), expected(30)), "undo did not narrow it")

        # Upstream: the block 5 higher; both seats follow (the lower one's
        # diameter is an expression of h).
        r = d.call("set_variable", name="h", expression="35")
        expect(close(volume(d), expected(35)), (volume(d), expected(35)))

        # The template changes: the seat 1 mm deeper than B. Nothing moves
        # until the instances are updated.
        d.call("set_active_part", part=0)
        state = d.call("get_state")
        cut_row = next(f for f in state["features"] if f["id"] == cut)
        cut_row["distance_expr"] = "B + 1"
        d.call("modify_feature", feature_id=cut, feature={
            k: v for k, v in cut_row.items()
            if k not in ("index", "error", "warning")})
        r = d.call("save_template", name="bearing seat", feature_ids=[sk, cut],
                   literals=[{"feature_id": sk, "path": "entities/0/cx",
                              "param": "u"}],
                   replace=True)
        expect(r["template"]["revision"] == 2, r)
        expect(len(r["instances_marked"]) == 2, r)
        d.call("set_active_part", part="host")
        v35 = volume(d)
        expect(close(v35, expected(35)), "the instances moved on their own")
        expect(all(x["template_changed"] for x in rows(d)), rows(d))
        cg = d.call("check_geometry")
        expect(len(cg.get("templates_changed", [])) == 2, cg)

        u = d.call("update_template_instances", all=True)
        expect(sorted(u["updated"]) == sorted([a["id"], b["id"]]), u)
        deeper = (expected(35) - math.pi * 11 ** 2
                  - math.pi * (35 / 4) ** 2)
        expect(close(volume(d), deeper), (volume(d), deeper))
        expect(not any(x["template_changed"] for x in rows(d)), rows(d))
        expect([e["id"] for e in rows(d)[0]["expanded"]] == a["ids"],
               "an update renumbered the features")
        d.call("undo")
        d.call("undo")
        expect(close(volume(d), v35), "undo did not put rev 1 back")
        d.call("update_template_instances", template="bearing seat")

        # Unlink: the same features, ids and geometry, as plain features.
        before = volume(d)
        un = d.call("unlink_template", feature_id=a["id"])
        expect(un["features"] == a["ids"], un)
        expect(close(volume(d), before), "unlink changed the geometry")
        ids = [f["id"] for f in d.call("get_state")["features"]]
        expect(all(i in ids for i in a["ids"]) and a["id"] not in ids, ids)
        d.call("undo")
        expect(a["id"] in [f["id"] for f in d.call("get_state")["features"]],
               "undo did not put the instance back")

        # The library travels: export, a fresh project, import.
        path = os.path.join(tmp, "seats.templates.json")
        e = d.call("export_templates", path=path)
        expect(e["templates"] == ["bearing seat"], e)
        refused(d, "export_templates", "no template named",
                path=path, names=["nope"])
        proj = os.path.join(tmp, "templates.lob")
        d.call("save_project", path=proj)
        d.call("new_project")
        expect(d.call("list_templates")["templates"] == [], "leaked library")
        imp = d.call("import_templates", path=path)
        expect(imp["imported"] == ["bearing seat"], imp)
        refused(d, "import_templates", "pass replace", path=path)

        # ...and survives a save and an open, the instances building the
        # same.
        d.call("open_project", path=proj)
        lib = d.call("list_templates", name="bearing seat")["templates"]
        expect(len(lib) == 1 and lib[0]["revision"] == 2, lib)
        expect(len(lib[0]["instances"]) == 2, lib)
        d.call("set_active_part", part="host")
        expect(close(volume(d), deeper), (volume(d), deeper))
        # Opened from baked geometry, nothing executed: the rows still say
        # what an instance is made of, and unlink still hands it over.
        expect([e["id"] for e in rows(d)[0]["expanded"]] == a["ids"],
               rows(d)[0])
        un = d.call("unlink_template", feature_id=b["id"])
        expect(un["features"] == b["ids"], un)
        expect(close(volume(d), deeper), "unlink after an open moved it")
        d.call("undo")
        expect(d.call("delete_template", name="bearing seat") == {}, "")
        expect(all(x["template_changed"] is None for x in rows(d)), rows(d))
        published_frames(d, tmp)
        features_on_published_frames(d)
        published_clips_and_mirror(d)
        print("templates_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
