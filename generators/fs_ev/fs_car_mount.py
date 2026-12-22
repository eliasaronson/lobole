# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What holds the car together: the mounting round (docs/plans/
formula-student-ev.md, item 8).

The stages place every part; until this round the car was held by mates,
which place a part and hold nothing (`check_attachment` held 1 part of
509). `mount_car` runs as the car stage's last build step, on the
assembled car, and adds what a workshop would:

- welds: every frame tab on the tubes it sits on (the suspension's, the
  accumulator's, the body panels'), the accumulator's gussets on their
  brackets and its container's sheets on each other;
- bolts and screws with their nuts, through holes drilled here in the
  parts they pass (each system's below says which and why that size);
- press fits (the wheel bearings), bonds (liners, the firewall's two
  layers, the head restraint's foam), clamps (what clamps a tube) and a
  clip (the steering wheel's quick release).

Each `mount_*` function returns its receipt rows; `SYSTEMS` names which
top-level occurrences each one is meant to hold, so a system can be
checked on its own while it is worked on.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_spec as S              # noqa: E402
import fs_lugs as LUG           # noqa: E402
import fs_mount as M            # noqa: E402
import fs_dynamics as _DY       # noqa: E402

FRAME = "Frame (car)/Frame"
WITH_DRIVER = "Car with driver"     # the car and its driver (stage_car)
# what could not be held as designed: a run collects them all and the
# caller stops on them (a gap is fixed in the part, not the check)
PROBLEMS = []


class Frame:
    """The frame part's members by the feature that made each one's body
    (a joint's face names its body by it)."""

    def __init__(self, d):
        d.call("set_active_part", part="Frame")
        self.member = {b["created_by"]: b["name"]
                       for b in d.call("get_state")["bodies"]}


def soft(fn, *a, **k):
    """Run one joint; a refusal (the parts apart) is collected in
    PROBLEMS, not raised, so one run reports every gap."""
    try:
        return fn(*a, **k)
    except SystemExit as e:
        PROBLEMS.append(str(e))
        return None


def edge_or_apart(x):
    """Why a leaf or body of a join's `apart` row is not welded: within a
    weld's reach of the frame but meeting it on an edge only (no face of
    it faces a tube's: the joined sets join facing faces), or apart."""
    gap = x.get("gap_mm")
    if gap is not None and gap <= M.JOINT_TOUCH_MM:
        return (f"meets {x.get('nearest')} on an edge only ({gap:.3f} mm): "
                "no face of it faces a tube")
    return f"touches no frame tube; nearest {x.get('nearest')} {gap} mm"


def weld_to_frame(d, T, fr, paths, kind="weld", rows=None, name=None,
                  per_body=False, report=True):
    """Weld each leaf of `paths` (one path or a list) to every frame tube
    it touches, in one call (M.join: a joint a face pair where it touches
    the frame). `per_body`: every body of a leaf (a tab of a part of
    tabs) must touch a tube, else it is a problem. Returns the app's
    answer (None on a refusal)."""
    if isinstance(paths, str):
        paths = [paths]
    nm = name or ", ".join(p.split("/")[-1] for p in paths)[:60]
    r = soft(M.join, d, T.asm, kind, f"{nm} on the frame", paths, [FRAME],
             per_body=per_body)
    if r is None:
        return None
    on = {}
    for m in r.get("mates", []):
        on.setdefault(M.full_path(r, m["a"]), set()).add(
            fr.member.get(m["face_b"]["feature_id"], "?"))
    if report:
        apart = set()
        for x in r.get("apart", []):
            apart.add(M.full_path(r, x["path"]))
            what = x["path"] + (f" ({x['body']})" if x.get("body") else "")
            PROBLEMS.append(f"{what}: {edge_or_apart(x)}")
        for p in paths:
            if p not in on and p not in apart:
                PROBLEMS.append(f"{p}: touches no frame tube")
    if rows is not None:
        for k, members in sorted(on.items()):
            rows.append({"part": k, "kind": kind, "on": sorted(members)})
    return r


# ---------------------------------------------------------------------------
def mount_frame_tabs(d, T, fr):
    """Every tab on the frame's tubes: the accumulator's four (Frame
    (car)) and the suspension's 30 (susp_front / susp_rear tab_*), each
    body (each ear, or a bracket) on a tube: a tab welded by one ear while
    its other stood 9 mm off the tube passed as welded; and the body
    panels' (one part, a weld per tab body)."""
    rows = []
    # (two calls: a joint of the frame's own tabs lives in Frame (car))
    weld_to_frame(d, T, fr, [p for p in sorted(T.leaves)
                             if p.split("/")[0] == "Frame (car)" and
                             p.split("/")[-1].startswith("Tab ")],
                  rows=rows, name="frame tabs")
    weld_to_frame(d, T, fr, [p for p in sorted(T.leaves)
                             if p.split("/")[0].startswith("susp_") and
                             p.split("/")[-1].startswith("tab_")],
                  rows=rows, name="suspension tabs", per_body=True)
    path = "Bodywork (car)/Body panels/Bodywork tabs"
    if path in T.leaves:
        # a tab is a plate under its panel and, where its tube sits deeper,
        # a web from the tube's top up to it (fs_bodywork.build_tabs): one
        # part, so a weld from each body that sits on a tube holds the lot;
        # each tab (plate + web) must have one
        import re
        d.call("set_active_part", part="Bodywork tabs")
        groups = {}
        for b in d.call("get_state")["bodies"]:
            groups.setdefault(re.sub(r" \(.*\)$| web$", "", b["name"]),
                              set()).add(b["name"])
        r = weld_to_frame(d, T, fr, path, rows=rows, name="Bodywork tabs",
                          per_body=True, report=False)
        apart = {x.get("body"): x for x in (r or {}).get("apart", [])}
        for key, bodies in groups.items():
            if bodies <= set(apart):
                x = min((apart[b] for b in bodies),
                        key=lambda x: x.get("gap_mm") or 1e9)
                PROBLEMS.append(f"{key}: no body of it welded; the nearest "
                                f"{edge_or_apart(x)}")
    return rows


# ---------------------------------------------------------------------------
def _occ_ids(d, asm):
    d.call("set_active_part", part=asm)
    return {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}


def weld_touching_pairs(d, T, paths, kind, prefix, rows):
    """A joint wherever two of `paths` touch (a sheet box's walls and
    floor: welded where they meet)."""
    r = soft(M.join, d, T.asm, kind, prefix, paths)
    n = len((r or {}).get("mates", []))
    rows.append({"what": prefix, "kind": kind, "joints": n})
    return n


def rivnuts(d, part, pts, size, sheet_t, dims, name):
    """Closed-end blind rivnuts in a sheet of `part`, each (c, ax) in the
    part's frame: c on the sheet's near face (the one the screw comes
    from), ax into it. The sheet takes the barrel's hole; the barrel is a
    body of the sheet's part from the near face to dims["proud"] past the
    far one, tapped dims["thread"] deep from the near face (a thread runs
    on across abutting bodies of one part, so the screw holds in both)."""
    import fs_accumulator as A
    od = A.RIVNUT[size]["od"]
    if not pts:
        return
    M.drill(d, part, [(c, ax, od, -0.5, sheet_t + 0.5) for c, ax in pts],
            f"{name} hole")
    for k, (c, ax) in enumerate(pts):
        ax = np.asarray(ax, float) / np.linalg.norm(ax)
        c = np.asarray(c, float)
        sk = M.ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"{name} {k + 1}",
            "plane": {"origin": [float(v) for v in c],
                      "normal": [float(v) for v in ax],
                      "uAxis": [float(v) for v in M.HW.any_x(ax)]},
            "entities": [{"type": "circle", "center": [0.0, 0.0],
                          "radius": od / 2.0}]}), name)
        r = M.ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"{name} {k + 1}",
            "sketch_id": sk["id"], "distance": sheet_t + dims["proud"],
            "mode": "new_body"}), name)
        # a zinc-plated steel rivnut (it was unweighed: the sheet's part
        # had no mass while its barrels had no material)
        M.ok(d.call("set_material", feature_id=r["id"], material="steel"),
             name)
    M.tap(d, part, [(c, ax, -0.5, dims["thread"]) for c, ax in pts], size,
          f"{name} thread")


def mount_frame_joints(d, T, fr):
    """The frame's bolted joints (fs_lugs): every fork welded to its node,
    every tongue to its member, the washers clamped, and T 3.16.3's and
    T 3.16.4's bolts (two M8 8.8, one M10 8.8 a joint) with lock nuts."""
    rows = []
    laid = LUG.laid()
    d.call("set_active_part", part="Frame (car)")
    for b in LUG.bolts(laid):
        M.bolt(d, b["head"], b["out"], b["size"], b["grip"],
               name=b["name"])
    rows.append({"part": "Frame joint bolts", "kind": "bolt",
                 "on": [j["name"] for j, _ in laid]})
    top = "Frame (car)/"
    for k in ("forks", "tongues"):
        weld_part_bodies(d, T, fr, top + LUG.PARTS[k], rows)
    return rows


def mount_accumulator(d, T, fr):
    """The accumulator (EV 5.5): a TIG-welded 5052 box (every wall to the
    floor and to the walls it meets), its gussets welded to the brackets
    and the brackets (their doublers) to the walls; each bracket on its
    frame tab with an M8 8.8 (the bolt fs_accumulator.mounts sized: hand
    checks tab_stress and the bolt-group loads); the segments screwed down
    through the floor into heat-set inserts in their holders' bottom caps
    (4 x M5 each: the floor carries both vertical senses in the stage's
    EV 5.5.8 cases); the lid on ten M5 into closed-end rivnuts in the
    walls; the liners bonded; the top fan of each stack screwed to the
    lid by its flange, the lower one to it; the connectors
    through the wall; the AIRs' FR4 box bonded to the floor; the
    maintenance plugs clipped on their segments."""
    import fs_accumulator as A
    import fs_car as K
    rows = []
    box = "Accumulator/TSAC box"
    opn = box + "/TSAC open"
    acc = T.under("Accumulator")
    sheets = sorted(k for k, v in acc.items() if k.startswith(opn + "/") and
                    v["part"] in (A.PARTS["floor"], A.PARTS["u"],
                                  A.PARTS["side"], A.PARTS["centre"],
                                  A.PARTS["cross"], A.PARTS["partition"]))
    # fasteners, in the Accumulator assembly (at the identity)
    d.call("set_active_part", part="Accumulator")
    g = K.stage_graph()
    ms, _, _ = A.mounts(g)
    # the segments: four M5 ISO 4762 from under the floor into inserts
    seg_pts = [(A.RIM_X + A.PL * i, A.PT * j) for i in (1, A.ROWS - 1)
               for j in (1, A.COLS - 1)]
    grip = A.FLOOR_T + A.FLOOR_LINER
    holes_floor = []
    for k in sorted(acc):
        if not k.startswith(box + "/Segment"):
            continue
        lf = T[k]
        for x, y in seg_pts:
            holes_floor.append(M.Tree.world(lf, (x, y, -grip)))
    # the holes first (a bolt is fitted to the hole it finds); each
    # heat-set insert's thread a tapped hole in the holder's bottom cap,
    # 9 mm deep (a plain hole at the screw's diameter held nothing, and
    # fit_fastener read it as a hole that did not go through)
    for part in (A.PARTS["segment24"], A.PARTS["segment23"]):
        M.tap(d, part, [((x, y, 0.0), (0, 0, 1.0), -0.5, 9.0)
                        for x, y in seg_pts], "M5", "insert (M5)")
    for part in (A.PARTS["floor"], A.PARTS["liners"]):
        M.drill(d, part, [(w, (0, 0, 1.0), M.clearance_d("M5"), -1.0,
                           grip + 1.0) for w in holes_floor], "M5 hole")
    d.call("set_active_part", part="Accumulator")
    for w in holes_floor:
        M.bolt(d, w, (0, 0, -1.0), "M5", grip, std="iso4762",
               nut=False, length=12.0)
    rows.append({"what": "segments on the floor", "screws": len(holes_floor),
                 "size": "ISO 4762 M5x12 into heat-set inserts"})
    # the lid: ten M5 socket heads through its flange into rivnuts (a
    # TSAC screw is critical, EV 5.5.16: of T 10.1.3's types, so no
    # button heads)
    zs = (A.Z_TOP - A.LID_FLANGE + A.Z_LID) / 2.0
    lid_pts = []
    for x in (A.XW0 + 40.0, (A.XW0 + A.XW1) / 2.0, A.XW1 - 40.0):
        for s in (1.0, -1.0):
            lid_pts.append(((x, s * A.YL, zs), (0, s, 0.0)))
    # the front pair outboard of the fan stacks (A.RIVNUT_WALL: a rivnut
    # at y +-100 stood into the fans' frames), the rear pair as before
    y_front = A.FAN_Y[1] + 46.0 + A.RIVNUT["M5"]["od"] / 2.0 + 5.0
    for y in (-1.0, 1.0):
        lid_pts.append(((A.X0, y * y_front, zs), (-1.0, 0, 0)))
        lid_pts.append(((A.X1, y * 100.0, zs), (1.0, 0, 0)))
    lid_holes = [(h, o, M.clearance_d("M5"), -A.LID_T - 0.5, 0.5)
                 for h, o in lid_pts]
    M.drill(d, A.PARTS["lid"], lid_holes, "M5 hole")
    # each into a closed-end rivnut in its wall (the left wall's on +y,
    # the U's the rest), through the liner where a compartment's is on it
    off = A.LID_T + A.LID_GAP
    walls = {A.PARTS["u"]: [], A.PARTS["side"]: []}
    liner = []
    for h, o in lid_pts:
        o_ = np.asarray(o, float)
        c = np.asarray(h, float) - o_ * off       # the wall's outer face
        walls[A.PARTS["side"] if o_[1] > 0.5 else A.PARTS["u"]].append(
            (c, -o_))
        if c[0] > A.X_PART:
            liner.append((c, -o_))
    for part, pts in walls.items():
        rivnuts(d, part, pts, "M5", A.WALL_T, A.RIVNUT_WALL, "lid rivnut")
    M.drill(d, A.PARTS["liners"],
            [(c, ax, A.RIVNUT["M5"]["od"] + 1.0, A.WALL_T - 0.5,
              A.WALL_T + A.RIVNUT_WALL["proud"] + 0.5) for c, ax in liner],
            "lid rivnut clearance")
    d.call("set_active_part", part="Accumulator")
    for h, o in lid_pts:
        M.bolt(d, h, o, "M5", 0.0, std="iso4762", nut=False,
               length=12.0, name="TSAC lid screw")
    rows.append({"what": "lid", "screws": len(lid_pts),
                 "size": "ISO 4762 M5 into closed-end rivnuts"})
    # the bay's items (fs_accumulator.electrical_items), each its own
    # part: the floor items on screws through their feet (or boards) into
    # rivnuts in the floor, the fans by their flanges (the top one to the
    # lid, the lower one to it), the connectors on screws from
    # inside the bay through the left wall into them (a threaded hole
    # drawn at the screw's own diameter). The floor's rivnuts are
    # closed-end blind ones, a barrel under the floor tapped from above
    # (A.RIVNUT). Every hole first, then the screws: a bolt is fitted to
    # the hole it finds.
    tap_d = {"M4": 4.0, "M5": 5.0}
    y_in = A.W_IN / 2.0
    n_items = {}
    floor_threads = []
    screws = []                 # (head, out, size, grip, kw)
    for it in A.electrical_items():
        hold = it["hold"]
        if hold[0] == "floor":
            size = hold[1]
            part_holes = []
            for x, y in hold[2]:
                # the head on the item's seat (a board's PCB), else on top
                # of what stands at the screw (a foot)
                ztop = it.get("seat_z") or max(
                    z[1] for _, xs, ys, z in it["boxes"]
                    if xs[0] <= x <= xs[1] and ys[0] <= y <= ys[1])
                grip = ztop - A.Z_FLOOR
                part_holes.append(((x, y, A.Z_FLOOR), (0, 0, 1.0),
                                   M.clearance_d(size), -0.5, grip + 0.5))
                for a in it["at"]:
                    screws.append(((x + a[0], y + a[1], ztop), (0, 0, 1.0),
                                   size, grip, dict(
                                       std="iso4762", nut=False,
                                       length=M.screw_length(
                                           grip, size, nut=False,
                                           tapped=A.RIVNUT_FLOOR["thread"]
                                           - 1.0),
                                       name=f"{it['part']} screw")))
                    floor_threads.append(((x + a[0], y + a[1], A.Z_FLOOR),
                                          size))
            M.drill(d, it["part"], part_holes, "foot screw hole")
        elif hold[0] == "lid":
            # each fan held by a flange (its corner holes are its own,
            # A.FAN_FLANGE): the top fan's upper flange to the lid, an M4
            # down through the lid, the 1 mm under it and the flange, its
            # nut in the fan's open corner; the lower fan's upper flange to
            # the top fan's lower one, an M4 through the two from the top
            # fan's corner, its nut in the lower fan's
            size = hold[1]
            fh = A.FAN["size_mm"][2]
            ff = A.FAN_FLANGE
            pts = []
            for x, y in hold[2]:
                for dy in sorted({a[1] for a in it["at"]}):
                    pts.append((x, y + dy))
            z_mid = A.FAN_Z[0] + fh                # where the two fans meet
            for x, y in pts:
                screws.append(((x, y, A.Z_TOP), (0, 0, 1.0), size,
                               A.Z_TOP - (A.FAN_Z[1] - ff),
                               dict(std="iso4762",
                                    name="TSAC fan screw (lid)")))
            for x, y in pts:
                screws.append(((x, y, z_mid + ff), (0, 0, 1.0), size,
                               2.0 * ff, dict(std="iso4762",
                                              name="TSAC fan screw (stack)")))
            M.drill(d, A.PARTS["lid"], [((x, y, A.Z_TOP), (0, 0, 1.0),
                                         4.5, -A.LID_T - 1.0, 1.0)
                                        for x, y in pts], "fan screw hole")
        elif hold[0] == "wall":
            size = hold[1]
            L = {"M4": 10.0, "M5": 12.0}[size]
            for x, z in hold[2]:
                screws.append(((x, y_in, z), (0, -1.0, 0), size, 0.0,
                               dict(std="iso4762", nut=False, length=L,
                                    name=f"{it['part']} screw")))
            M.drill(d, A.PARTS["side"], [((x, y_in, z), (0, 1.0, 0),
                                          M.clearance_d(size), -0.5,
                                          A.WALL_T + 0.5)
                                         for x, z in hold[2]],
                    f"{it['part']} screw hole")
            M.drill(d, it["part"], [((x, y_in, z), (0, 1.0, 0),
                                     tap_d[size], A.WALL_T - 0.5, L + 0.5)
                                    for x, z in hold[2]], "thread")
        n_items[it["part"]] = len(it["at"])
    for sz in sorted({sz for _, sz in floor_threads}):
        rivnuts(d, A.PARTS["floor"], [(c, (0, 0, -1.0)) for c, s_ in
                                      floor_threads if s_ == sz],
                sz, A.FLOOR_T, A.RIVNUT_FLOOR, f"floor rivnut ({sz})")
    d.call("set_active_part", part="Accumulator")
    for head, o, size, grip, kw in screws:
        M.bolt(d, head, o, size, grip, **kw)
    rows.append({"what": "the bay's items, one part each", "items":
                 n_items, "floor_screws": len(floor_threads)})
    # the joints last: a hole cut through a face renames it, and a joint
    # made on the face before would no longer find it
    weld_touching_pairs(d, T, sheets, "weld", "TSAC box", rows)
    floor = f"{opn}/{A.PARTS['floor']}"
    # the brackets: welded to the wall they stand on, gussets to them
    mounts_ = sorted(k for k in acc if "/TSAC mounts/" in k)
    gussets = [k for k in mounts_ if k.split("/")[-1].startswith("Gusset")]
    brackets = [k for k in mounts_ if k not in gussets]
    r = soft(M.join, d, T.asm, "weld", "gussets on their brackets",
             gussets, brackets)
    for x in (r or {}).get("apart", []):
        PROBLEMS.append(f"{x['path']}: touches no bracket")
    r = soft(M.join, d, T.asm, "weld", "brackets on the walls", brackets,
             sheets)
    for x in (r or {}).get("apart", []):
        PROBLEMS.append(f"{x['path']}: touches no wall")
    soft(M.join_touching, d, "bond", "liners on the floor",
         T[f"{opn}/{A.PARTS['liners']}"], T[floor])
    soft(M.join_touching, d, "bond", "AIR box on the floor",
         T[f"{opn}/{A.PARTS['airbox']}"], T[floor])
    rows.append({"what": "brackets, gussets, liners, AIR box",
                 "kind": "weld/bond"})
    # the voltage indicator: its panel nut clamps it on the left wall
    d.call("set_active_part", part=T.asm)
    for it in A.electrical_items():
        if it["hold"][0] == "clamp":
            soft(M.join_touching, d, "clamp", f"{it['part']} on the wall",
                 T[f"{opn}/{it['part']}"],
                 T[f"{opn}/{A.PARTS['side']}"])
    # the maintenance plugs: each clipped on its segment's top cover (the
    # pack end's on the partition's front face)
    targets = [k for k in sorted(acc) if k.startswith(box + "/Segment")] + \
        [f"{opn}/{A.PARTS['partition']}"]
    plugs = [f"{box}/{name}" for name, _ in A.plug_placements()]
    r = soft(M.join, d, T.asm, "clip", "maintenance plugs", plugs, targets)
    n = len((r or {}).get("mates", []))
    for x in (r or {}).get("apart", []):
        PROBLEMS.append(f"{x['path']}: touches no segment nor the "
                        "partition")
    rows.append({"what": "maintenance plugs", "kind": "clip", "joints": n})
    # brackets on the frame's tabs cross Frame (car) <-> Accumulator: fit in Car
    d.call("set_active_part", part="Car")
    for m in ms:
        x, y, z = m["bolt_car_mm"]
        M.bolt(d, (x, y, z + A.BRACKET_T), (0, 0, 1.0), "M8", A.BRACKET_T + A.TAB_T)
    rows.append({"what": "brackets on the frame's tabs", "bolts": len(ms),
                 "size": "ISO 4017 M8 8.8 + ISO 7042"})
    return rows


# ---------------------------------------------------------------------------
FRAME_TABS = "Frame tabs (mounting round)"   # one part, a body per tab,
#                                              welded to the frame


def member(g, name):
    for m in g.members:
        if m["name"] == name:
            return m
    raise SystemExit(f"no frame member '{name}'")


def rail_y(g, side, x):
    """The lower rail's axis y at x (it runs straight from the bulkhead
    to the main hoop's base)."""
    m = member(g, f"Lower rail {side}")
    a, b = np.asarray(m["points"][0]), np.asarray(m["points"][-1])
    t = (x - a[0]) / (b[0] - a[0])
    return float(a[1] + t * (b[1] - a[1]))


def frame_tabs_part(d):
    have = {p["name"] for p in d.call("list_parts")["parts"]}
    if FRAME_TABS not in have:
        d.call("add_part", name=FRAME_TABS)
        d.call("set_active_part", part=FRAME_TABS)
        d.call("set_sheet_metal_rules", material="steel", gauge="4mm")
        occ = _occ_ids(d, "Frame (car)")
        if FRAME_TABS not in occ:
            M.ok(d.call("add_occurrence", part=FRAME_TABS, name=FRAME_TABS,
                        fixed=True), "frame tabs")
    return FRAME_TABS


def add_tab(d, g, tabs, name, member_name, at, lat, z_face, up, t=4.0,
            along=30.0, out=22.0):
    m = member(g, member_name)
    pts = [np.asarray(p, float) for p in m["points"]]
    # the segment nearest `at`
    best = min(range(len(pts) - 1), key=lambda i: np.linalg.norm(
        (pts[i] + pts[i + 1]) / 2 - np.asarray(at, float)))
    xy, zs = M.tube_tab(d, FRAME_TABS, name, pts[best], pts[best + 1],
                        m["od"] / 2.0, at, lat, z_face, t, up, along, out)
    tabs.append({"name": name, "member": member_name, "bolt_xy": xy,
                 "z": zs})
    return xy, zs


def mount_cockpit(d, T, fr):
    """The cockpit: steel tabs welded beside the frame's tubes under the
    aluminium and CFRP parts that sit on them (an aluminium part is not
    welded to a steel frame, and no frame tube is drilled), each part
    bolted down onto its tabs with M6 8.8 and nyloc nuts (T 10.2's
    positive locking); the brake pedal on an M12 pivot bolt (its 12 mm
    bore), the master cylinders on their flanges' two bolts (Tilton's
    2.25 in pattern, 5/16 in: M8), the column's support plate welded to
    the front hoop's bar, the wheel on its quick release (a clip), the
    head restraint's stand-offs clamped
    round the main hoop's V legs and its pad bonded to the plate."""
    import fs_car as K
    import fs_controls as C
    g = K.stage_graph()
    L = g.lay
    rows = []
    tabs = []
    frame_tabs_part(d)
    st, pd, se, fw, hr, rm = C.cockpit(g)
    # the pedal box: two tabs inboard of each lower rail under its tray
    z_top = pd["tray"]["z"][0]
    x0, x1 = pd["tray"]["x"]
    pedal_bolts = []
    pedal_grip = []
    for tb in C.tray_tabs(pd, g):
        s = 1.0 if tb["side"] == "L" else -1.0
        xy, _ = add_tab(d, g, tabs, f"pedal box tab {tb['side']} "
                        f"{tb['x']:.0f}", tb["member"], tb["axis"],
                        (0.0, -s, 0.0), z_top, +1, t=tb["t"])
        pedal_bolts.append(xy)
        pedal_grip.append(tb["t"])
    # and two on the bulkhead's bottom tube under the tray's front edge,
    # each under an MC bracket brace's foot (fs_controls.MC_BRACE): the
    # brace's push goes into the bulkhead there, not through the tray; the
    # tab reaches back so its bolt is the tray's FRONT_BOLT_IN from its edge
    front_bolts = []
    bb = member(g, "Bulkhead bottom")
    r_bb = bb["od"] / 2.0
    for k, (xf, yf) in enumerate(pd["tray_front_bolts"]):
        dz = abs((z_top - 4.0) - bb["points"][0][2])
        e = math.sqrt(max(r_bb * r_bb - dz * dz, 0.0)) + M.WELD_GAP
        out = 2.0 * (xf - bb["points"][0][0] - e)
        xy, _ = add_tab(d, g, tabs, f"pedal box front tab {k}",
                        "Bulkhead bottom", (bb["points"][0][0], yf, 55.0),
                        (1.0, 0.0, 0.0), z_top, +1, out=out)
        front_bolts.append(xy)
    # the rack's strip: a tab inboard of each rail under its ends
    xr = rm["centre_xz"][0]
    zr = rm["strip"]["z"][0]
    rack_bolts = []
    for side, s in (("L", 1.0), ("R", -1.0)):
        xy, _ = add_tab(d, g, tabs, f"rack strip tab {side}",
                        f"Lower rail {side}", (xr, rail_y(g, side, xr),
                                               55.0), (0.0, -s, 0.0), zr, +1,
                        along=24.0)
        rack_bolts.append(xy)
    # the seat: four tabs ahead of the seat cross
    sc = member(g, "Seat cross")
    xs, zs_ = sc["points"][0][0], sc["points"][0][2]
    seat_bolts = []
    # (all ahead of it: behind the cross the seat's back has risen off it)
    for y in (-140.0, -60.0, 60.0, 140.0):
        xy, _ = add_tab(d, g, tabs, f"seat tab {y:+.0f}", "Seat cross",
                        (xs, y, zs_), (-1.0, 0.0, 0.0), se["lowest_z"], +1,
                        along=26.0, out=20.0)
        seat_bolts.append(xy)
    _set_material(d, FRAME_TABS, "steel")
    # the harness through the seat (round 4, fs_safety.seat_cuts: T 5.3.3,
    # T 5.4.2): a notch at each rear corner of the pan for the lap anchor
    # and its belts, a slot in the back for each shoulder strap
    import fs_safety as SF
    for nm, xs, ys, zs in SF.seat_cuts(g):
        _cut_box(d, "Seat", nm, xs, ys, zs)
    # the bolted joints: each drawn once on its tabs (a hole pattern in the
    # frame tabs part, on a Frame at the face the part rests on), copied
    # into the part, the part's pattern mated to the tabs' in the car (the
    # lowest document holding both) and every hole filled there
    # (fs_fit.pattern_joint): the tabs are the frame's document's, the
    # parts the cockpit's
    pad = C.BRACE_PAD[2]                # the front ones through the pads
    import fs_fit as FIT
    import susp_hardware as HW
    nut = HW.lock_nut("M6")[0]
    tab_t = {b["name"]: b["z"][1] - b["z"][0] for b in tabs}
    deep = max(tab_t.values()) + 1.0

    def joint(name, part, z_face, xys, mate_depth, std="iso4017"):
        FIT.pattern_joint(
            d, "Car", name, FRAME_TABS, part, (0.0, 0.0, z_face),
            (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), xys, "M6", std,
            nut_std=nut, owner_depth=deep, mate_depth=mate_depth)
    joint("pedal box tray on its tabs", "Pedal box", z_top, pedal_bolts,
          C.TRAY_T + 1.0)
    joint("pedal box tray front on its tabs", "Pedal box", z_top,
          front_bolts, C.TRAY_T + pad + 1.0)
    joint("rack strip on its tabs", "Rack mount", zr, rack_bolts,
          C.RACK_STRIP_T + 1.0)
    joint("seat on its tabs", "Seat", se["lowest_z"], seat_bolts,
          S_SEAT_T() + 1.0, std="iso7380")
    # weld them (each body on its tube)
    T2 = M.Tree(d, "Car")
    weld_to_frame(d, T2, fr, f"Frame (car)/{FRAME_TABS}", rows=rows,
                  per_body=True)
    rows.append({"what": "tabs", "tabs": len(tabs), "bolts": "M6 8.8"})
    # the brake pedal's pivot: an M12 bolt through the clevises and the
    # pedal's bore, in place of the modelled shaft
    d.call("set_active_part", part="Pedal box")
    for f in d.call("get_state")["features"]:
        if f.get("name") == "Pivot shaft":
            M.ok(d.call("suppress_feature", feature_id=f["id"], suppressed=True),
                 "pivot shaft")
    piv = pd["pivot"]
    # (the throttle's own pivot is left to the accelerator pedal's system:
    # its APPS sensors sit on that axis)
    for nm, yc, w in (("brake", C.BRAKE_Y, C.PEDAL_W),):
        half = C.PEDAL_W / 2 + 2.0 + 3.0 + 3.0       # the clevis' outer face
        M.drill(d, "Pedal box", [((piv[0], yc, piv[1]), (0, 1.0, 0),
                                  M.clearance_d("M12"), -half - 1.0,
                                  half + 1.0)],
                f"{nm} pivot hole")
        d.call("set_active_part", part="Cockpit (car)")
        M.bolt(d, (piv[0], yc + half, piv[1]), (0, 1.0, 0), "M12",
               2 * half)
    # the master cylinders: two M8 through each flange and the bracket,
    # and the bracket bored for their bodies (they passed through it)
    bx = pd["mc_bracket_x"]
    zb = pd["bar"][1]
    fl = C.MC["flange_mm"]
    sp = C.MC["bolt_spacing_mm"] / 2.0
    a30 = math.radians(30.0)
    bores = [((bx[0], yc, zb), (1.0, 0, 0), C.MC["body_d_mm"] + 1.0,
              -1.0, bx[1] - bx[0] + 1.0) for yc in pd["mc_ys"]]
    M.drill(d, "Pedal box", bores, "MC bores")
    mc_specs = []
    for k, yc in enumerate(pd["mc_ys"]):
        # the cylinder part is the first one (y = mc_ys[0]); the second is
        # its mirror image (fs_controls.second_placement), its pattern reused
        # with owner_mirrored=True and x reflected about y (same pattern line
        # turned 30 deg, lower bolt outboard so it clears the brake pivot)
        sp_mc = {
            "name": f"master cylinder {k + 1}",
            "owner": C.MC_PART,
            "owner_occ": C.MC_PART if k == 0 else f"{C.MC_PART} 2",
            "owner_mirrored": k == 1,
            "mate": "Pedal box",
            "origin": (pd["mc_flange_x"], yc, zb),
            "z": (-1.0, 0.0, 0.0),
            "x": (0.0, -math.cos(a30), math.sin(a30) if k == 0
                  else -math.sin(a30)),
            "points": [(0.0, -sp), (0.0, sp)],
            "size": "M8", "std": "iso4017",
            "nut_std": HW.lock_nut("M8")[0],
            "owner_depth": fl[2] + 1.0,
            "mate_depth": (bx[1] - bx[0]) + 1.0,
            "head": "owner",
        }
        if k > 0:
            sp_mc["owner_pattern"] = "master cylinder 1"
        mc_specs.append(sp_mc)
    FIT.pattern_batch(d, "Cockpit (car)", "master cylinders on pedal box",
                      mc_specs)
    rows.append({"what": "pedals", "pivot": "M12", "mc": "4 x M8"})
    # joints
    T3 = M.Tree(d, "Car")
    ck = "Cockpit (car)"
    soft(weld_to_frame, d, T3, fr, f"{ck}/Steering column", rows=rows,
         name="column support")
    # (the wheel is held by the systems' quick release: three M6 into its
    # hub, its hub clipped on the column's spline: fs_systems.dash)
    # (the rack's housing, which the clamps close round, is not a part: the
    # suspension models the rack's bar; the rack is held by its tie rods'
    # rod ends, the clamps hold the housing)
    soft(M.join_touching, d, "bond", "head restraint pad on its plate",
         T3[f"{ck}/Head restraint pad"], T3[f"{ck}/Head restraint support"])
    soft(weld_to_frame, d, T3, fr, f"{ck}/Head restraint support",
         kind="clamp", rows=rows, name="head restraint stand-off")
    # the brake's bought parts (round 4): each reservoir strapped on the
    # pedal box's shelf, its -4AN feed hose on its outlet and the
    # cylinder's inlet; the balance bar's sleeve pressed into the pedal's
    # bar bore, each clevis pinned on its cylinder's pushrod
    soft(M.join_touching, d, "press", "balance bar sleeve in the pedal",
         T3[f"{ck}/{C.BAR_PART}"], T3[f"{ck}/Brake pedal"])
    for sfx in ("", " 2"):
        res = T3[f"{ck}/{C.RES_PART}{sfx}"]
        hose = T3[f"{ck}/{C.RES_HOSE_PART}{sfx}"]
        mc = T3[f"{ck}/{C.MC_PART}{sfx}"]
        soft(M.join_touching, d, "clamp", f"reservoir{sfx} on its shelf",
             res, T3[f"{ck}/Pedal box"])
        soft(M.join_touching, d, "clamp", f"feed hose{sfx} on the reservoir",
             hose, res)
        soft(M.join_touching, d, "clamp", f"feed hose{sfx} on the cylinder",
             hose, mc)
        soft(M.join_touching, d, "clip", f"clevis{sfx} on its pushrod",
             mc, T3[f"{ck}/{C.BAR_PART}"])
    rows.append({"what": "brake parts", "joints": "bar press, reservoir "
                 "clamps, feed hose clamps, clevis pins"})
    return rows


def S_SEAT_T():
    import fs_spec as S
    return S.SEAT_SHELL_MM


# ---------------------------------------------------------------------------
def _poly_prism(d, part, name, plane, pts, depth):
    """A prism from a closed polygon (sketch coordinates in `plane`)."""
    d.call("set_active_part", part=part)
    n = len(pts)
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name, "plane": plane,
        "entities": [{"type": "line",
                      "a": [float(pts[i][0]), float(pts[i][1])],
                      "b": [float(pts[(i + 1) % n][0]),
                            float(pts[(i + 1) % n][1])]}
                     for i in range(n)]}), name)
    return M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": float(depth), "mode": "new_body"}), name)["id"]


def _box(d, part, name, xs, ys, zs):
    return _poly_prism(d, part, name, {
        "origin": [0.0, 0.0, float(zs[0])], "normal": [0.0, 0.0, 1.0],
        "uAxis": [1.0, 0.0, 0.0]},
        [(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1])],
        zs[1] - zs[0])


def _cut_box(d, part, name, xs, ys, zs):
    """An axis-aligned box cut from every body of `part` it meets."""
    d.call("set_active_part", part=part)
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name, "plane": {
            "origin": [0.0, 0.0, float(zs[0])], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]},
        "entities": [{"type": "line", "a": [float(a[0]), float(a[1])],
                      "b": [float(b[0]), float(b[1])]} for a, b in zip(
            [(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1])],
            [(xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1]),
             (xs[0], ys[0])])]}), name)
    return M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": float(zs[1] - zs[0]), "mode": "cut"}), name)


def _union(d, part, name, target, tool):
    d.call("set_active_part", part=part)
    return M.ok(d.call("add_feature", feature={
        "type": "Boolean", "name": name, "target_id": target,
        "tool_id": tool, "op": "union"}), name)["id"]


def _new_part(d, name, asm, material="steel"):
    d.call("add_part", name=name)
    occ = _occ_ids(d, asm)
    if name not in occ:
        M.ok(d.call("add_occurrence", part=name, name=name, fixed=True),
             name)
    return name


def _set_material(d, part, material):
    d.call("set_active_part", part=part)
    for i in range(len(d.call("get_state")["bodies"])):
        d.call("set_material", body=i, material=material)


# The firewall's stand-off block on each main hoop leg: FW_BLOCK_H tall,
# its top FW_BLOCK_UNDER_GUARD under the catch can's guard (fs_systems
# SHIELD["guard"]), and FW_BLOCK_W across from the leg's inboard face, which
# puts its M5 far enough inboard of the leg to clear the grommeted cut the
# rear bay's diagonal makes in the firewall's sheet (the cut is the
# systems stage's, after this one: the width is not read off it)
FW_BLOCK_H = 20.0
FW_BLOCK_UNDER_GUARD = 15.0
FW_BLOCK_W = 22.0
AERO_MOUNTS = "Wing mounts (frame weld-on)"
FW_BLOCKS = "Firewall stand-offs (frame weld-on)"
# the tubes' grommets in the firewall (stage_controls.FW_GROMMET_PART)
FW_GROMMETS = "Firewall grommets (split silicone, round the tubes)"
NOSE_BRACKETS = "Nose brackets (frame weld-on)"
EDGE_GAP = 0.1   # mm: a bracket short of a panel's skin
UT_TABS = "Undertray tabs (frame weld-on)"


def build_mount_parts(d, rows):
    """Every new part this round welds to the frame, built before any
    joint (a hole cut later would rename the faces a joint names):
    returns what the fasteners need."""
    import fs_bodywork as B
    import fs_car as K
    import fs_controls as C
    g = K.stage_graph()
    out = {}
    # --- the wings' mounts (fs_bodywork.wing_mount_boxes) -----------------
    _new_part(d, AERO_MOUNTS, "Frame (car)")
    W = B.wing_mount_boxes(g)
    prev = None
    for nm, xs, ys, zs, union in W["front"] + W["rear"]:
        fid = _box(d, AERO_MOUNTS, nm, xs, ys, zs)
        # (each joined into what the run made so far: the union's own
        # feature names the body after it)
        prev = _union(d, AERO_MOUNTS, f"{nm} on", prev, fid) if union \
            else fid
    _set_material(d, AERO_MOUNTS, "steel")
    out["wing_bolts"] = W["bolts"]
    # --- the firewall's stand-offs ------------------------------------------
    _new_part(d, FW_BLOCKS, "Frame (car)")
    fwd = C.firewall(g.lay)
    xf = fwd["x"]
    hoop = member(g, "Main hoop")
    base = member(g, "MH base")
    pc = member(g, "MH plane cross")
    blocks = []
    xh_in = hoop["points"][0][0]
    # the base's blocks stand on its crown: beside it they were under the
    # 5 mm an M5 needs of thread
    xc = base["points"][0][0]
    zb_base = base["points"][0][2] + base["od"] / 2.0 + M.WELD_GAP
    import fs_systems as SY
    # the block on each leg under the catch can's guard, which lies on the
    # leg's rear face from its outline's lowest z up
    z_guard = min(z for _, z in SY.SHIELD["guard"])
    zb_top = z_guard - FW_BLOCK_UNDER_GUARD
    for s in (1.0, -1.0):
        yl = abs(hoop["points"][0][1])
        yi_out = yl - hoop["od"] / 2.0 - M.WELD_GAP
        # welded on the main hoop leg's inboard face, FW_BLOCK_W inboard
        # of it
        blocks.append(((xh_in, xf), (s * (yi_out - FW_BLOCK_W), s * yi_out),
                       (zb_top - FW_BLOCK_H, zb_top)))
        blocks.append(((xc - 5.0, xf), (s * 140.0, s * 160.0),
                       (zb_base, zb_base + 20.0)))
    xb = pc["points"][0][0] + pc["od"] / 2.0 + M.WELD_GAP
    blocks.append(((xb, xf), (-10.0, 10.0),
                   (pc["points"][0][2] - 10.0, pc["points"][0][2] + 10.0)))
    fw_screws = []
    for i, (xs, ys, zs) in enumerate(blocks):
        ys = tuple(sorted(ys))
        _box(d, FW_BLOCKS, f"firewall stand-off {i + 1}", xs, ys, zs)
        fw_screws.append(((xf + C.FW_INSULATOR + C.FW_AL,
                           sum(ys) / 2.0, sum(zs) / 2.0), xs[1] - xs[0]))
    _set_material(d, FW_BLOCKS, "steel")
    out["firewall"] = fw_screws
    # --- the nose's brackets -----------------------------------------------
    _new_part(d, NOSE_BRACKETS, "Frame (car)")
    N = B.nose(g)
    x0, x1 = N["x"]
    tip, rr = N["tip"], N["rear"]
    sh = B.SHELL

    def half_in(x):
        f = (x - x0) / (x1 - x0)
        return tip["half"] + f * (rr["half"] - tip["half"]) - sh / math.cos(
            math.atan((rr["half"] - tip["half"]) / (x1 - x0)))

    bs = member(g, "Bulkhead side L")
    xbk = bs["points"][0][0] - bs["od"] / 2.0 - M.WELD_GAP
    yb = abs(bs["points"][0][1])
    xa = xbk - 18.0
    nose = []
    # (95-115 mm over the nose's rear section's bottom: they moved with it)
    zs = (rr["z"][0] + 95.0, rr["z"][0] + 115.0)
    # the side front panel starts at the bulkhead's face (its outline on
    # its inner face); it leans, so its outer skin stands ahead of that
    # face, where the bracket's outboard corner was: outboard of the
    # panel's inner face the bracket stops short of the skin
    sf = B.panels(g)["Side panel front"]["plane"]
    y_pi = min(B._at_xz(sf, xbk, z)[1] for z in zs) - EDGE_GAP
    x_po = (xbk + M.WELD_GAP - B.PANEL_T * max(0.0, -float(sf.n[0]))
            - EDGE_GAP)
    for s in (1.0, -1.0):
        # outboard of the AIP's edge (round 4: it covers the bulkhead out
        # to the tubes' centrelines, |y| 185; the brackets started at 183)
        pts = [(xa, s * (yb + 0.5)), (xbk, s * (yb + 0.5))]
        if half_in(x_po) > y_pi:
            pts += [(xbk, s * y_pi), (x_po, s * y_pi),
                    (x_po, s * half_in(x_po))]
        else:
            pts += [(xbk, s * half_in(xbk))]
        pts += [(xa, s * half_in(xa))]
        _poly_prism(d, NOSE_BRACKETS, f"nose bracket {'L' if s > 0 else 'R'}",
                    {"origin": [0.0, 0.0, zs[0]], "normal": [0.0, 0.0, 1.0],
                     "uAxis": [1.0, 0.0, 0.0]}, pts, zs[1] - zs[0])
        # the screw square to the side wall (it widens rearward), its
        # head on the skin's outside
        xm = (xa + x1) / 2.0
        k = (rr["half"] - tip["half"]) / (x1 - x0)
        n = np.array([-k, 1.0, 0.0]) / math.hypot(k, 1.0)
        p_in = np.array([xm, half_in(xm), sum(zs) / 2.0])
        head = p_in + n * sh
        nose.append({"head": (head[0], s * head[1], head[2]),
                     "out": (n[0], s * n[1], 0.0)})
    _set_material(d, NOSE_BRACKETS, "steel")
    out["nose"] = nose
    # --- the undertray's tabs (fs_bodywork.mount_points: the screws) -------
    _new_part(d, UT_TABS, "Frame (car)")
    ut = []
    for (x, y), spec in zip(B.mount_points(g), B.mount_specs(g)):
        mname, lat = spec
        m = member(g, mname)
        pts = [np.asarray(p, float) for p in m["points"]]
        xy, zz = M.tube_tab(d, UT_TABS, f"undertray tab {x:.0f} {y:+.0f}",
                            pts[0], pts[-1], m["od"] / 2.0, (x, y, 55.0),
                            lat, B.UT_TAB_Z, B.UT_TAB_T, -1,
                            out=2 * B.UT_TAB_BOLT)
        ut.append((xy, zz))
    _set_material(d, UT_TABS, "steel")
    out["undertray"] = ut
    rows.append({"what": "mounting parts", "wing_bolts": len(W["bolts"]),
                 "firewall": len(fw_screws),
                 "nose": len(nose), "undertray": len(ut)})
    return out


def weld_part_bodies(d, T, fr, path, rows, kind="weld"):
    """A joint from every body of a multi-body part to the tube it sits
    on (each tab welded on its own)."""
    weld_to_frame(d, T, fr, path, kind=kind, rows=rows, per_body=True)


def sidepod_screws(d, g):
    """Where each sidepod's top lies under its cockpit surround panel: three
    places a side (x 450, 850, 1050), B.POD_SCREW_IN in from the pod's
    inner edge, found on the parts (a point snapped onto each within 1 mm).
    A place not found on both is refused, naming it: a sidepod held by
    fewer screws than it was designed with is not a quiet substitute."""
    import fs_bodywork as B
    d.call("set_active_part", part="Sidepods")
    pods = d.call("get_state")["bodies"]
    out, missed = [], []
    for s, side in ((1.0, "L"), (-1.0, "R")):
        d.call("set_active_part", part=f"Cockpit surround {side}")
        sb = d.call("get_state")["bodies"][0]["created_by"]
        # (x 850 clears Coolant shield's elbow recess x 560..830)
        for x in (450.0, 850.0, 1050.0):
            y = s * (B.side_y(g, x) + B.POD_GAP + B.POD_SCREW_IN)
            hit = None
            for pb in pods:
                r = d.call("measure", a={"feature_id": pb["created_by"],
                                         "part": "Sidepods",
                                         "point_mm": [x, y, 400.0]})
                p = (r.get("snapped_a") or {}).get("point_mm")
                if p and abs(p[0] - x) < 1.0 and abs(p[1] - y) < 1.0:
                    hit = p
            r = d.call("measure", a={"feature_id": sb, "part":
                                     f"Cockpit surround {side}",
                                     "point_mm": [x, y, 360.0]})
            q = (r.get("snapped_a") or {}).get("point_mm")
            # (the surround leans across: its underside's nearest point is
            # ~2 mm inboard of a point straight under it)
            if hit and q and abs(q[0] - x) < 3.0 and abs(q[1] - y) < 3.0:
                out.append((side, x, y, hit[2], q[2]))
            else:
                missed.append(f"{side} x {x:.0f} y {y:.1f} ("
                              + ("no sidepod top under it" if not hit else
                                 f"the surround's underside nearest at "
                                 f"{q}" if q else "no surround over it")
                              + ")")
    if missed:
        raise SystemExit("sidepod screws: no sidepod top under a cockpit "
                         "surround at " + "; ".join(missed))
    return out


def _undertray_inserts(d, ut_heads, B):
    """Pot 14 mm bonded M6 aluminum inserts flush with the floor bottom
    (RIDE_Z) up to UT_TAB_Z. Under Floor closeout, a 10 mm upper spigot
    passes through Floor closeout's 10.5 mm bore to bear directly on
    UT_TABS while the 14 mm lower body stops under Floor closeout's sheet
    (its underside read off the part). Returns [(hx, hy, over_floor)]."""
    d.call("set_active_part", part=B.FLOOR_PART)
    fl = d.call("get_state")["bodies"][0]
    fl_fid = fl["created_by"]
    # the closeout's level sheet: its underside the part's lowest face
    # (the footwell's sheet, a body of it, rises ahead), its top FLOOR_T
    # over that, and the point a head is looked for there at mid-sheet
    fl_under = float(fl["bbox_min"][2])
    fl_mid = fl_under + B.FLOOR_T / 2.0
    if abs(fl_under + B.FLOOR_T - B.UT_TAB_Z) > 0.05:
        raise SystemExit(f"Floor closeout: its sheet's top at "
                         f"{fl_under + B.FLOOR_T:.2f}, not on the undertray "
                         f"tabs' faces at {B.UT_TAB_Z:.2f}")
    flags = []
    for hx, hy, _ in ut_heads:
        r = d.call("measure", a={"feature_id": fl_fid, "part": B.FLOOR_PART,
                                 "point_mm": [float(hx), float(hy), fl_mid]})
        p = (r.get("snapped_a") or {}).get("point_mm")
        over = bool(p and math.hypot(p[0] - hx, p[1] - hy) < 1.0)
        flags.append((float(hx), float(hy), over))
    d.call("set_active_part", part="Undertray")
    n_before = len(d.call("get_state")["bodies"])
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": "undertray insert bores",
        "plane": {"origin": [0.0, 0.0, float(B.RIDE_Z - 1.0)],
                  "normal": [0.0, 0.0, 1.0], "uAxis": [1.0, 0.0, 0.0]},
        "entities": [{"type": "circle", "center": [x, y], "radius": 7.0}
                     for x, y, _ in flags]}), "undertray insert bores")
    M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": "undertray insert bores",
        "sketch_id": sk["id"], "distance": float(B.THIN + 2.0),
        "mode": "cut"}), "undertray insert bores")
    for k, (hx, hy, over) in enumerate(flags):
        base_top = fl_under if over else B.UT_TAB_Z
        sk0 = M.ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"insert {k + 1}",
            "plane": {"origin": [0.0, 0.0, float(B.RIDE_Z)],
                      "normal": [0.0, 0.0, 1.0], "uAxis": [1.0, 0.0, 0.0]},
            "entities": [{"type": "circle", "center": [hx, hy],
                          "radius": 7.0}]}), f"insert {k + 1}")
        b_id = M.ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"insert {k + 1}",
            "sketch_id": sk0["id"], "distance": float(base_top - B.RIDE_Z),
            "mode": "new_body"}), f"insert {k + 1}")["id"]
        if over:
            sk1 = M.ok(d.call("add_feature", feature={
                "type": "Sketch", "name": f"insert {k + 1} spigot",
                "plane": {"origin": [0.0, 0.0, fl_under],
                          "normal": [0.0, 0.0, 1.0],
                          "uAxis": [1.0, 0.0, 0.0]},
                "entities": [{"type": "circle", "center": [hx, hy],
                              "radius": 5.0}]}), f"insert {k + 1} spigot")
            sp_id = M.ok(d.call("add_feature", feature={
                "type": "Extrude", "name": f"insert {k + 1} spigot",
                "sketch_id": sk1["id"],
                "distance": float(B.UT_TAB_Z - fl_under),
                "mode": "new_body"}), f"insert {k + 1} spigot")["id"]
            _union(d, "Undertray", f"insert {k + 1}", b_id, sp_id)
    n_after = len(d.call("get_state")["bodies"])
    for bi in range(n_before, n_after):
        d.call("set_material", body=bi, material="aluminum_6061_t6")
    return flags


def mount_body_aero(d, T, fr, P):
    """The wings, the firewall, the nose, the undertray and the sidepods,
    on the parts build_mount_parts made (P): pattern joints (holes + mates
    + fasteners), stay pins, then the welds and bonds."""
    import fs_bodywork as B
    import fs_car as K
    import fs_controls as C
    import fs_fit as FIT
    import susp_hardware as HW
    g = K.stage_graph()
    rows = []
    nut_crit = HW.lock_nut("M6")[0]
    fw_al = "Firewall aluminium (TS side)"
    fw_fr4 = "Firewall insulator (FR4, driver side)"
    xf = C.firewall(g.lay)["x"]
    zt = B.UT_TAB_Z + B.UT_TAB_T
    ut_heads = [(xy[0], xy[1], zt) for xy, _ in P["undertray"]]
    ut_flags = _undertray_inserts(d, ut_heads, B)
    pods = sidepod_screws(d, g)

    # --- Aero (car): stay clevis bases on the rear wing pylons, then pins --
    import fs_wing_brace as WB
    import stage_systems as SS
    WBD = WB.design()
    for p_ in WBD["parts"].values():
        SS.build_part(d, p_)
        d.call("set_active_part", part="Aero (car)")
        M.ok(d.call("add_occurrence", part=p_["name"], name=p_["name"],
                    fixed=True), p_["name"])
    FIT.pattern_batch(d, "Aero (car)", "rear wing stay clevis bases", [{
        "name": f"rear wing stay clevis {b['name']}",
        "owner": "Rear wing stay clevises", "mate": "Rear wing",
        "origin": b["origin"], "z": b["z"], "x": (1.0, 0.0, 0.0),
        "points": b["points"], "size": "M6", "std": "iso4762",
        "nut_std": nut_crit, "owner_depth": b["base_t"] + 1.0,
        "mate_depth": b["pylon_t"] + 1.0, "head": "owner",
    } for b in WBD["bases"]])
    d.call("set_active_part", part="Aero (car)")
    for h, o, size, grip, std, L in WBD["bolts"]:
        M.bolt(d, h, o, size, grip, std=std, length=L)

    # --- Car: wings onto frame mounts, firewall, nose, undertray ----------
    car_specs = []
    fw_rows = [row for row in P["wing_bolts"] if row[0] == "Front wing"]
    for s, side in ((1.0, "L"), (-1.0, "R")):
        # (each side's bolts one pattern: the joint frame's x along the
        # car, its y = z x x down the pylon for the left, up for the right)
        side_rows = [row for row in fw_rows if row[2][1] * s > 0]
        _, h0, _, grip = side_rows[0]
        pylon_t = grip - B.WING_MOUNT_T
        py0 = abs(h0[1]) - pylon_t
        zj, xj = np.array([0.0, s, 0.0]), np.array([1.0, 0.0, 0.0])
        yj = np.cross(zj, xj)
        car_specs.append({
            "name": f"front wing mount {side}",
            "owner": AERO_MOUNTS, "mate": "Front wing",
            "origin": (h0[0], s * py0, h0[2]), "z": tuple(zj),
            "x": tuple(xj),
            "points": [(float((np.asarray(r[1]) - h0) @ xj),
                        float((np.asarray(r[1]) - h0) @ yj))
                       for r in side_rows],
            "size": "M6", "std": "iso4017", "nut_std": nut_crit,
            "owner_depth": B.WING_MOUNT_T + 1.0,
            "mate_depth": pylon_t + 1.0, "head": "mate",
        })
    rw_rows = [row for row in P["wing_bolts"] if row[0] == "Rear wing"]
    for s, side in ((1.0, "L"), (-1.0, "R")):
        side_rows = sorted((row for row in rw_rows if row[2][1] * s > 0),
                           key=lambda r: r[1][0])
        _, h0, _, grip = side_rows[0]
        pylon_t = grip - 2.0 * B.WING_MOUNT_T
        ry0 = abs(h0[1]) - B.WING_MOUNT_T - pylon_t
        car_specs.append({
            "name": f"rear wing mount {side}",
            "owner": AERO_MOUNTS, "mate": "Rear wing",
            "far_plate_offset": pylon_t,
            "origin": (h0[0], s * ry0, h0[2]), "z": (0.0, s, 0.0),
            "x": (1.0, 0.0, 0.0),
            "points": [(r[1][0] - h0[0], 0.0) for r in side_rows],
            "size": "M6", "std": "iso4017", "nut_std": nut_crit,
            "owner_depth": B.WING_MOUNT_T + 1.0,
            "mate_depth": pylon_t + 1.0,
        })
    car_specs.append({
        "name": "firewall stand-offs",
        "owner": FW_BLOCKS, "mate": fw_al,
        "between": [(fw_fr4, "normal", C.FW_INSULATOR + 1.0)],
        "origin": (xf, 0.0, 0.0), "z": (1.0, 0.0, 0.0),
        "x": (0.0, 1.0, 0.0),
        "points": [(h[1], h[2]) for h, _ in P["firewall"]],
        "size": "M5", "std": "iso7380",
        "owner_fit": "tapped", "owner_depth": 6.3,
        "owner_drill_point_deg": 180.0, "owner_thread_depth": 6.2,
        "mate_depth": C.FW_INSULATOR + C.FW_AL + 1.0, "head": "mate",
    })
    for k, n in enumerate(P["nose"]):
        out_v = np.asarray(n["out"], float)
        orig = np.asarray(n["head"], float) - out_v * B.SHELL
        car_specs.append({
            "name": f"nose bracket {'L' if orig[1] > 0 else 'R'}",
            "owner": NOSE_BRACKETS, "mate": "Nose",
            "origin": orig, "z": out_v, "x": (0.0, 0.0, 1.0),
            "points": [(0.0, 0.0)], "size": "M5", "std": "iso7380",
            "owner_fit": "tapped", "owner_depth": 10.0,
            "mate_depth": B.SHELL + 1.0, "head": "mate",
        })
    front_ut = [(hx, -hy) for hx, hy, over in ut_flags if over]
    rear_ut = [(hx, -hy) for hx, hy, over in ut_flags if not over]
    for tag, pts, bet in (
            ("undertray front", front_ut, [(B.FLOOR_PART, 10.5, 2.0)]),
            ("undertray rear", rear_ut, ())):
        if pts:
            car_specs.append({
                "name": tag, "owner": UT_TABS, "mate": "Undertray",
                "between": bet,
                "origin": (0.0, 0.0, B.UT_TAB_Z),
                "z": (0.0, 0.0, -1.0), "x": (1.0, 0.0, 0.0),
                "points": pts, "size": "M6", "std": "iso7380",
                "owner_depth": B.UT_TAB_T + 1.0,
                "mate_fit": "tapped", "mate_depth": 6.2,
                "mate_drill_point_deg": 180.0, "mate_thread_depth": 6.1,
                "head": "owner",
            })
    FIT.pattern_batch(d, "Car", "bodywork and aero mounts", car_specs)

    # --- Bodywork (car): sidepods to cockpit surrounds --------------------
    pod_specs = []
    for side in ("L", "R"):
        srows = [r for r in pods if r[0] == side]
        zs = srows[0][4]
        pod_specs.append({
            "name": f"sidepod {side}",
            "owner": f"Cockpit surround {side}", "mate": "Sidepods",
            "origin": (0.0, 0.0, zs), "z": (0.0, 0.0, -1.0),
            "x": (1.0, 0.0, 0.0), "points": [(r[1], -r[2]) for r in srows],
            "size": "M5", "std": "iso7380", "nut_std": "iso4032",
            "owner_depth": B.PANEL_T + 1.0, "mate_depth": 3.0,
            "head": "owner",
        })
    FIT.pattern_batch(d, "Bodywork (car)", "sidepods to cockpit surrounds",
                      pod_specs)
    rows.append({"what": "fasteners", "wings": len(P["wing_bolts"]),
                 "firewall": len(P["firewall"]), "nose": len(P["nose"]),
                 "undertray": len(ut_heads), "sidepods": len(pods)})
    # --- joints -----------------------------------------------------------------
    T2 = M.Tree(d, "Car")
    for part in (AERO_MOUNTS, FW_BLOCKS, NOSE_BRACKETS, UT_TABS):
        weld_part_bodies(d, T2, fr, f"Frame (car)/{part}", rows)
    soft(M.join_touching, d, "bond", "firewall: FR4 and aluminium",
         T2[f"Cockpit (car)/{fw_fr4}"], T2[f"Cockpit (car)/{fw_al}"])
    # the tubes' split grommets, bonded with RTV in the layers' holes
    soft(M.join_touching, d, "bond", "firewall grommets in their holes",
         T2[f"Cockpit (car)/{FW_GROMMETS}"], T2[f"Cockpit (car)/{fw_fr4}"])
    # the rod ends screwed into the stays' inserts
    soft(M.join_touching, d, "clamp", "rear wing stays: rod ends in their "
         "inserts", T2["Aero (car)/Rear wing stay rod ends (SKF SAKAC 6 M)"],
         T2["Aero (car)/Rear wing stays"])
    return rows


# ---------------------------------------------------------------------------
# Where every part comes from (docs/assemblies/README.md#part-sources). The
# first rule whose prefix a part's name starts with decides. A made part's
# output: the frame's cut list (tube), its sheet rules and flat patterns
# (sheet), else a drawing of the part (made here, one view of it).
def _b(vendor, pn, mass_g=None, url=None, why=""):
    return {"source": "bought", "vendor": vendor, "part_number": pn,
            "catalogue_mass_g": mass_g, "url": url, "why": why}


def _m(process, why="", sheet=None):
    return {"source": "made", "process": process, "why": why,
            "sheet": sheet}


SOURCES = [
    # the frame and what is welded to it
    ("TSAC tab", _m("machined", "10 mm steel plate (thicker than the "
                    "sheet table's 5 mm): sawn, drilled")),
    (FRAME_TABS, _m("sheet", "4 mm steel, laser-cut flat blanks",
                    ("steel", "4mm"))),
    (UT_TABS, _m("sheet", "4 mm steel, laser-cut flat blanks",
                 ("steel", "4mm"))),
    (AERO_MOUNTS, _m("weldment", "4 mm steel plates welded (the front "
                     "bracket's web and flange, and the rear wing's clevis "
                     "ears)")),
    (FW_BLOCKS, _m("machined", "steel blocks, drilled and tapped M5")),
    (NOSE_BRACKETS, _m("machined", "steel wedge blocks, tapped M5")),
    (LUG.PARTS["forks"], _m("weldment", "4130 plate, laser-cut cheeks and "
                            "bars, welded to the node in the frame's jig")),
    (LUG.PARTS["tongues"], _m("weldment", "4130 plate 12, 14 and 16 mm, "
                              "laser-cut, slotted into the tube's end and "
                              "welded")),
    (LUG.PARTS["washers"], _b("any (ISO 7093-1 and ISO 8738 washers)",
                              "ISO 7093-1 M8 / M10, 200 HV, and ISO 8738 "
                              "8, 160 HV (the bolts in line)",
                              why="T 3.16.3's washers")),
    ("Frame", _m("tube", "4130 tubes, the frame stage's cut list and bend "
                 "schedule")),
    ("tab_", _m("weldment", "4130 ears and spacer bosses welded (the "
                "suspension's double-shear tabs)")),
    # suspension
    ("rack_", _m("machined", "the rack bar and its housing (the "
                 "suspension's envelope of the rack; no FS rack's part "
                 "number checked, so it is ours)")),
    ("lca_", _m("weldment", "4130 tube legs and the bearing housings")),
    ("uca_", _m("weldment", "4130 tube legs and the bearing housings")),
    ("tierod_", _m("weldment", "4130 tube and its threaded inserts")),
    ("pushrod_", _m("weldment", "4130 tube and its threaded inserts")),
    ("droplink_", _m("weldment", "tube and its threaded inserts")),
    ("arb_", _m("weldment", "the anti-roll bar: a solid 4130 bar (front "
                f"{_DY.SETUP['front']['bar_mm']:g} mm, rear "
                f"{_DY.SETUP['rear']['bar_mm']:g} mm: fs_dynamics.SETUP), "
                "its journal sleeves and arms, three drop-link holes in "
                "each")),
    ("rocker_", _m("machined", "7075-T6 plates")),
    ("damper_body_", _b("Öhlins Racing", "GTTX25 (TTX 25 MkII FSAE 200/57)",
                        353.0, url="https://www.ohlins.eu/en/products/"
                        "automotive/ttx-25-mkii-fsae-200--6682", why="one "
                        "damper is two rows (body, shaft); Öhlins' 394 g a "
                        "damper without spring, split by the modelled "
                        "volumes (the solid envelope weighed 624 g)")),
    ("damper_shaft_", _b("Öhlins Racing", "GTTX25 (TTX 25 MkII FSAE "
                         "200/57), its shaft and eye", 41.0, url="https://"
                         "www.ohlins.eu/en/products/automotive/ttx-25-mkii-"
                         "fsae-200--6682")),
    ("damper_spring_", _b("Hyperco (Essex Parts)", " / ".join(sorted({
        f"{_DY.SETUP[a]['spring']} ({a}, "
        f"{_DY.SPRING[_DY.SETUP[a]['spring']]['lbf_in']} lbf/in)"
        for a in ("front", "rear")})) + " (Essex's 09.03.FSxxx, the "
        "FSAE TTX25 MkII's 36 mm ID line; fs_dynamics.SETUP)",
        url="https://www.essexparts.com/hyperco-fsae-coil-spring-300lbsin",
        why="rate, free length, OD and solid height from the catalogue and "
        "the retailers' tables (vendor/hyperco/SOURCES.txt); the wire "
        "ESTIMATED from the rate; weighed as modelled, steel")),
    # corners
    ("wheelcentre", _m("machined", "7075-T6, ours (corner_wheel)")),
    ("rim", _b("Keizer Aluminum Wheels", "10 in 12-bolt spun shells "
               "KA-08-08-9 (outer 10x1.25) + KA-08-07-8 (inner 10x6 bc)",
               1822.0, url="https://keizerwheels.com/product/10-fsae-12-"
               "bolt-shell/", why="the pair of halves one wheel takes "
               "(1.310 + 0.512 kg, Keizer's drawings); modelled from "
               "Keizer's own STEP (vendor/keizer/step) where it is in "
               "scratch")),
    ("tire", _b("Hoosier Racing Tire", "43075 16.0x7.5-10 R20 (LC0 "
                "43075LC0 for cold events)", 3630.0,
                url="https://www.hoosiertire.com/hubfs/2026%20Spec%20Tire"
                "%20Catalog.pdf", why="8 lb (Hoosier's 2026 spec "
                "catalogue, FSAE table); its beads pressed on the rim's "
                "seats")),
    ("upright_mach_", _m("machined", "7075-T6 (corner_upright.machined)")),
    ("motor_", _b("AMK Arnold Müller", "DD5-14-10-POW-18600-B5", 3550.0)),
    ("bearings_", _b("SKF", "71816 CDGB/P4 + 61814-2RS1 (a pair a corner)",
                     290.0, why="catalogue 0.15 + 0.14 kg (the modelled "
                     "rings without their balls' clearance weighed 419 g)")),
    ("hub_", _m("machined", "6061-T6 (the carrier's output)")),
    ("disc_", _m("machined", "steel friction ring laser-cut and ground, "
                 "riveted to a machined Ti-6Al-4V bell")),
    ("caliper_F", _b("ISR (via HPS)", "22-048 (4 x 25 mm, front)", 460.0)),
    ("caliper_R", _b("ISR (via HPS)", "22-049 (2 x 25 mm, rear)", 290.0)),
    ("Motor end cap", _m("machined", "7075-T6 (corner_mounting)")),
    # accumulator
    ("TSAC floor", _m("sheet", "8ga 5052, its blank")),
    ("TSAC wall", _m("sheet", "8ga 5052, its blank (the U: two bends)")),
    ("TSAC central wall", _m("sheet", "8ga 5052")),
    ("TSAC partition", _m("sheet", "8ga 5052")),
    ("TSAC cross wall", _m("sheet", "8ga 5052")),
    ("TSAC lid", _m("sheet", "2.5 mm 5052, flanged")),
    ("TSAC insulation liners", _m("machined", "FR4 and Nomex 410 sheet, "
                                  "routed")),
    ("TSAC AIR enclosure", _m("machined", "FR4 panels, routed and bonded")),
    # the bay's items and the maintenance plug: one part per purchase,
    # each declared where it is built (fs_accumulator.electrical_items)
    ("Segment", _m("weldment", "Molicel INR-21700-P50B cells spot-welded "
                   "to their busbars in printed PETG holders")),
    ("TSAC bracket", _m("machined", "8 mm 6061 plate and its doubler, "
                        "welded to the wall")),
    # cockpit
    ("Steering wheel", _m("layup", "the CFRP plate (5 mm, routed) and its "
                          "two grips (PA12 cores, suede)")),
    ("Steering column", _m("weldment", "4130 column tubes, the support "
                           "plate, with its bought joints and quick "
                           "release")),
    ("Brake pedal", _m("machined", "7075-T6")),
    ("Pedal box", _m("weldment", "6061 tray, bracket and clevises")),
    ("Master cylinder", lambda: _b(
        "Tilton Engineering", "76-series, flange mount: " + _mc_pns(),
        why="one a circuit, the second placed as the first's mirror image "
        "(the series' body is one envelope for every bore, so one "
        "modelled part carries both part numbers: the bores are "
        "controls.json's pedals.bores_in)")),
    ("Brake reservoir hose", _b("Goodridge", "-4 rubber feed hose "
                                "(200 series) by the metre, two crimped "
                                "ends", why="cut to length")),
    ("Brake reservoir", _b("Tilton Engineering", "72-577 remote "
                           "reservoir")),
    ("Balance bar", _b("Tilton Engineering", "72-250 balance bar "
                       "assembly")),
    ("Seat", _m("layup", "CFRP over foam")),
    ("Firewall insulator", _m("machined", "1.5 mm FR4, routed")),
    ("Firewall aluminium", _m("sheet", "0.5 mm aluminium",
                              ("aluminum_6061_t6", "0.5mm"))),
    ("Firewall grommets", _b("generic", "split silicone sleeve, 3 mm wall, "
                             "to each tube's OD, bonded with RTV",
                             why="T 4.8.5: the seal of each tube's hole")),
    ("Head restraint pad", _b("Kirkey (via Summit Racing)", "KIR-99405 "
                              "SFI 45.2 foam sheet, cut to the pad",
                              why="T 4.x: SFI 45.2 or Confor CF-45")),
    ("Head restraint support", _m("weldment", "6061 plate and stand-offs")),
    ("Rack mount", _m("machined", "6061 strip, saddles and straps")),
    # aero and bodywork
    ("Front wing", _m("layup", "CFRP")),
    ("Rear wing stay rod ends", _b("SKF", "SAKAC 6 M (male), two RH "
                                    "and two LH", 80.0, why="the mass "
                                    "ESTIMATED (20 g each)")),
    ("Rear wing stay clevises", _m("machined", "6061-T6: a base and two "
                                   "ears, bolted through the pylon")),
    ("Rear wing stays", _m("weldment", "4130 tube 1/2 x 0.035 in, its "
                           "threaded inserts welded in")),
    ("Rear wing", _m("layup", "CFRP")),
    ("Undertray", _m("layup", "CFRP-Nomex sandwich")),
    ("Nose", _m("layup", "CFRP")),
    ("Sidepods", _m("layup", "CFRP")),
    ("Side panel", _m("layup", "CFRP-foam sandwich")),
    ("Slant panel", _m("layup", "CFRP-foam sandwich")),
    ("Top panel", _m("layup", "CFRP-foam sandwich")),
    ("Cockpit surround", _m("layup", "CFRP-foam sandwich")),
    ("TS cover", _m("layup", "CFRP-foam sandwich")),
    ("Floor closeout", _m("sheet", "0.5 mm 5052",
                          ("aluminum_6061_t6", "0.5mm"))),
    ("Bodywork tabs", _m("sheet", "2 mm steel", ("steel", "2mm"))),
]


def _mc_pns():
    """The two master cylinders' part numbers, from the controls stage's
    bores (fs_controls.brake_bores: the front circuit's and the rear's)."""
    import fs_controls as C
    b = (S.read_stage_data("controls") or {}).get("pedals", {}).get(
        "bores_in")
    if not b:
        raise SystemExit("fs_car_mount: controls.json has no pedals."
                         "bores_in (run the controls stage)")
    return (f"{C.MC_PN[b['front']]} (front circuit, {b['front']} in) and "
            f"{C.MC_PN[b['rear']]} (rear, {b['rear']} in)")


def source_of(name):
    base = name.replace(" (mirrored)", "")
    for pre, spec in SOURCES:
        if base.startswith(pre):
            return spec() if callable(spec) else spec
    return None


def _flat_patterns(d, part):
    """A suppressed FlatPattern on every body of a sheet part with bends
    (the blank check_sources unfolds on a copy)."""
    d.call("set_active_part", part=part)
    bends = d.call("list_bends", part=part).get("bends") or []
    bodies = {b.get("body") for b in bends}
    st = d.call("get_state")
    have = {f.get("body_id") for f in st.get("features", [])
            if f.get("type") == "FlatPattern"}
    n = 0
    for bi in sorted(x for x in bodies if x is not None):
        bid = st["bodies"][bi]["created_by"] if isinstance(bi, int) else bi
        if bid in have:
            continue
        r = M.ok(d.call("add_feature", feature={
            "type": "FlatPattern", "name": "Flat pattern", "body_id": bid}),
            f"{part} flat pattern")
        d.call("suppress_feature", feature_id=r["id"], suppressed=True)
        n += 1
    return n


def _drawing(d, part):
    """A drawing with one view of the part (a made part's output), once."""
    nm = f"{part} (drawing)"
    have = {x["name"] for x in d.call("list_drawings")["drawings"]}
    if nm in have:
        return 0
    M.ok(d.call("create_drawing", name=nm), nm)
    M.ok(d.call("add_drawing_view", drawing=nm, source=part,
                orientation="iso", quality="fast"), nm)
    return 1


def source_parts(d, asm="Car"):
    """Every BOM row of `asm` (the driver's aside) given its source;
    drawings made where a made part's output is one."""
    d.call("set_active_part", part=asm)
    rows = d.call("bom")["rows"]
    done, missing, drawings = [], [], 0
    for r in rows:
        part = r["part"]
        if r.get("standard") or r.get("hand") == "mirrored" or \
                part == "Driver":
            continue
        spec = source_of(part)
        if spec is None:
            # declared where it was built (fs_accumulator's bay items):
            # only its drawing, if its process takes one, is made here
            got = d.call("get_part_source", part=part)
            src = got.get("effective")
            if src in ("bought", "made"):
                proc = (got.get("source") or {}).get("process")
                if proc in ("machined", "turned", "layup", "cast",
                            "weldment"):
                    drawings += _drawing(d, part)
                done.append({"part": part, "source": src,
                             "declared": "where it is built"})
            else:
                missing.append(part)
            continue
        if spec["source"] == "bought":
            kw = {k: spec[k] for k in ("vendor", "part_number", "url",
                                       "catalogue_mass_g") if spec.get(k)}
            M.ok(d.call("set_part_source", part=part, source="bought", **kw),
                 f"{part} source")
            if spec.get("catalogue_mass_g"):
                # the envelope weighs the catalogue's mass, read from its
                # source at every reading (set_part_mass from_source)
                S.weigh_part(d, part, basis="datasheet")
        else:
            proc = spec["process"]
            if proc == "sheet":
                if spec.get("sheet"):
                    mat, gauge = spec["sheet"]
                    d.call("set_active_part", part=part)
                    M.ok(d.call("set_sheet_metal_rules", material=mat,
                                gauge=gauge), f"{part} sheet rules")
                _flat_patterns(d, part)
            M.ok(d.call("set_part_source", part=part, source="made",
                        process=proc), f"{part} source")
            if proc in ("machined", "turned", "layup", "cast", "weldment"):
                drawings += _drawing(d, part)
        done.append({"part": part, **{k: v for k, v in spec.items()
                                      if v is not None}})
    return {"sourced": len(done), "drawings": drawings, "not_ours": missing,
            "rows": done}


SYSTEMS = ["Frame (car)", "susp_front", "susp_rear", "Accumulator",
           "Cockpit (car)", "Aero (car)", "Bodywork (car)", "Systems (car)"]


def requirements(d):
    """The car's `attached` requirement, in `Car with driver` (ground: the
    frame; every system and the driver, whom the harness holds), a
    `sourced` one per system assembly and one on the whole car (the driver
    is no part of it)."""
    from lobole.sdk import App
    app = App(d)
    ids = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    d.call("set_active_part", part=WITH_DRIVER)
    out = [app.require("car and driver: every part held to the frame", {
        "kind": "attached", "document": ids[WITH_DRIVER],
        "ground": [f"Car/{FRAME}"],
        "occurrences": [f"Car/{s}" for s in SYSTEMS] + ["Driver"]},
        source="the mounting round (fs_car_mount); round 4: the driver "
        "held by the harness")]
    d.call("set_active_part", part="Car")
    for s in SYSTEMS + ["Car"]:
        out.append(app.require(f"{s}: every part bought or made", {
            "kind": "sourced", "document": ids[s]},
            source="the mounting round (fs_car_mount)"))
    return out


def mount_springs(d, T):
    """Each damper's spring: the app's Spring between its collar and the
    shaft's seat (fs_suspension.build_assembly), so it takes no joint of
    ours: check_attachment holds its part by the two parts its ends are on
    (the preload clamps it there). Here, only that each is in the car."""
    rows = []
    for ax, A_ in (("front", "F"), ("rear", "R")):
        for s in ("L", "R"):
            sp = T.leaves.get(f"susp_{ax}/damper_spring_{A_}{s}")
            if sp is None:
                PROBLEMS.append(f"damper spring {A_}{s}: not in the car")
                continue
            rows.append(f"{A_}{s}")
    return rows


def mount_car(d):
    """The whole round on the assembled car: new parts, the corners, the
    accumulator, the cockpit, the bodywork and wings, the frame's tabs
    (every hole before any joint), then the sources. Returns the receipt
    rows; PROBLEMS lists what could not be held as designed."""
    import time
    PROBLEMS.clear()
    rec = {"steps": {}}

    def step(name, fn, *a):
        t = time.time()
        rec[name] = fn(*a)
        rec["steps"][name] = round(time.time() - t, 1)
    T = M.Tree(d, "Car")
    fr = Frame(d)
    parts_rows = []
    step("mounting parts", build_mount_parts, d, parts_rows)
    P = rec["mounting parts"]
    rec["mounting parts"] = parts_rows
    # (the corners are fastened in the corner stage's own project,
    # corner_mounting.mount_axle: corner_on_suspension.lob, which the car
    # starts from)
    step("damper springs", mount_springs, d, T)
    step("accumulator", mount_accumulator, d, T, fr)
    step("cockpit", mount_cockpit, d, T, fr)
    step("bodywork and wings", mount_body_aero, d, T, fr, P)
    step("frame joints", mount_frame_joints, d, M.Tree(d, "Car"), fr)
    step("frame tabs", mount_frame_tabs, d, M.Tree(d, "Car"), fr)
    step("sources", source_parts, d)
    step("requirements", requirements, d)
    rec["problems"] = list(PROBLEMS)
    return rec
