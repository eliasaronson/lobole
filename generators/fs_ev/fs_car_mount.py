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

import fs_mount as M            # noqa: E402
import fs_dynamics as _DY       # noqa: E402

FRAME = "Frame (car)/Frame"
WITH_DRIVER = "Car with driver"     # the car and its driver (stage_car)
# what could not be held as designed: a run collects them all and the
# caller stops on them (a gap is fixed in the part, not the check)
PROBLEMS = []


class Frame:
    """The frame part's bodies (one per member), for measuring a part
    against the tube it sits on rather than the whole frame (0.07 s
    against 14 s a measure)."""

    def __init__(self, d):
        d.call("set_active_part", part="Frame")
        self.bodies = [(b["created_by"], b["name"], np.array(b["bbox_min"]),
                        np.array(b["bbox_max"]))
                       for b in d.call("get_state")["bodies"]]

    def near(self, lo, hi, pad=3.0):
        return [(fid, nm) for fid, nm, a, b in self.bodies
                if np.all(a <= hi + pad) and np.all(lo <= b + pad)]

    def body(self, name):
        for fid, nm, _, _ in self.bodies:
            if nm == name:
                return {"feature_id": fid, "part": "Frame"}
        raise SystemExit(f"no frame member '{name}'")


def soft(fn, *a, **k):
    """Run one joint; a refusal (the parts apart) is collected in
    PROBLEMS, not raised, so one run reports every gap."""
    try:
        return fn(*a, **k)
    except SystemExit as e:
        PROBLEMS.append(str(e))
        return None


def world_box(d, lf, body=None):
    mp = d.call("mass_properties", part=lf["part"])
    bs = [b for b in mp["bodies"] if body is None or b.get("name") == body]
    lo = np.array([b["bbox_min"] for b in bs]).min(0)
    hi = np.array([b["bbox_max"] for b in bs]).max(0)
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                  for z in (lo[2], hi[2])])
    w = (lf["R"] @ c.T).T + lf["p"]
    return w.min(0), w.max(0)


def weld_to_frame(d, T, fr, path, kind="weld", side_body=None, rows=None,
                  name=None):
    """Weld leaf `path` (or one body of it, {feature_id, part, name}: a
    part placed at the identity) to every frame tube it touches."""
    lf = T[path]
    lo, hi = world_box(d, lf, side_body and side_body.get("name"))
    a = ({"feature_id": side_body["feature_id"], "part": lf["part"]}
         if side_body else {"occurrence": path})
    done = []
    gaps = []
    d.call("set_active_part", part=T.asm)
    apart = []  # proven apart by the meshes: measured only to report
    for fid, member in fr.near(lo, hi):
        tube = {"feature_id": fid, "part": "Frame"}
        near = M.touching(d, a, tube)
        if near is None:
            apart.append((member, tube))
            continue
        dist, pa, pb = near
        if dist <= M.JOINT_TOUCH_MM:
            nm = f"{name or path.split('/')[-1]} on {member}"
            M.joint(d, kind, nm, lf, pa, T[FRAME], pb)
            done.append(member)
        else:
            gaps.append((member, round(dist, 3)))
    if not done:
        for member, tube in apart:
            gaps.append((member, round(M.contact(d, a, tube)[0], 3)))
        PROBLEMS.append(f"{name or path}: touches no frame tube; nearest "
                        f"{sorted(gaps, key=lambda x: x[1])[:3]}")
    if rows is not None and done:
        rows.append({"part": name or path, "kind": kind, "on": done})
    return done


# ---------------------------------------------------------------------------
def mount_frame_tabs(d, T, fr):
    """Every tab on the frame's tubes: the accumulator's four (Frame
    (car)), the suspension's 30 (susp_front / susp_rear tab_*) and the
    body panels' (one part, a weld per tab body)."""
    rows = []
    for path in sorted(T.leaves):
        top = path.split("/")[0]
        leaf = path.split("/")[-1]
        if top == "Frame (car)" and leaf.startswith("Tab "):
            weld_to_frame(d, T, fr, path, rows=rows)
        elif top.startswith("susp_") and leaf.startswith("tab_"):
            # a weld per body (each ear, or a bracket): a tab welded by one
            # ear while its other stood 9 mm off the tube passed as welded
            d.call("set_active_part", part=T[path]["part"])
            for b in d.call("get_state")["bodies"]:
                weld_to_frame(d, T, fr, path, side_body={
                    "feature_id": b["created_by"], "name": b["name"]},
                    rows=rows, name=f"{leaf} ({b['name']})")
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
            key = re.sub(r" \(.*\)$| web$", "", b["name"])
            n0 = len(PROBLEMS)
            done = weld_to_frame(d, T, fr, path, side_body={
                "feature_id": b["created_by"], "name": b["name"]},
                rows=rows, name=f"Bodywork tab {b['name']}")
            del PROBLEMS[n0:]
            groups.setdefault(key, []).extend(done)
        for key, done in groups.items():
            if not done:
                PROBLEMS.append(f"{key}: no body of it touches a tube")
    return rows


# ---------------------------------------------------------------------------
def _quat(d, asm, occ_name):
    d.call("set_active_part", part=asm)
    for o in d.call("list_occurrences")["occurrences"]:
        if o["name"] == occ_name:
            return o
    raise SystemExit(f"{asm}: no occurrence '{occ_name}'")


def fasten(d, name, a_occ, b_occ):
    """A fastened mate (derive: pose) so the suspension's studies carry a
    fastener with the part it is in: it places, the fastener holds."""
    return M.ok(d.call("add_mate", type="fastened", name=name,
                       a={"occurrence": a_occ, "origin": True},
                       b={"occurrence": b_occ, "origin": True},
                       derive="pose"), name)["id"]


# ---------------------------------------------------------------------------
def _occ_ids(d, asm):
    d.call("set_active_part", part=asm)
    return {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}


def weld_touching_pairs(d, T, paths, kind, prefix, rows):
    """A joint between every two of `paths` that touch (a sheet box's
    walls and floor: welded where they meet)."""
    d.call("set_active_part", part=T.asm)
    n = 0
    for i, a in enumerate(paths):
        for b in paths[i + 1:]:
            near = M.touching(d, {"occurrence": a}, {"occurrence": b})
            if near is None:
                continue
            dist, pa, pb = near
            if dist <= M.JOINT_TOUCH_MM:
                M.joint(d, kind, f"{prefix}: {a.split('/')[-1]} to "
                        f"{b.split('/')[-1]}", T[a], pa, T[b], pb)
                n += 1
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
        M.ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"{name} {k + 1}",
            "sketch_id": sk["id"], "distance": sheet_t + dims["proud"],
            "mode": "new_body"}), name)
    M.tap(d, part, [(c, ax, -0.5, dims["thread"]) for c, ax in pts], size,
          f"{name} thread")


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
    for m in ms:
        x, y = m["bolt_car_mm"][:2]
        top = A.Z_BR + A.BRACKET_T
        M.bolt(d, (x, y, top), (0, 0, 1.0), "M8", A.BRACKET_T + A.TAB_T)
    rows.append({"what": "brackets on the frame's tabs", "bolts": len(ms),
                 "size": "ISO 4017 M8 8.8 + ISO 4032"})
    # the segments: four M5 ISO 7380 from under the floor into inserts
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
        M.bolt(d, w, (0, 0, -1.0), "M5", grip, std="iso7380",
               nut=False, length=12.0)
    rows.append({"what": "segments on the floor", "screws": len(holes_floor),
                 "size": "ISO 7380 M5x12 into heat-set inserts"})
    # the lid: ten M5x8 button heads through its flange into rivnuts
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
        M.bolt(d, h, o, "M5", 0.0, std="iso7380", nut=False,
               length=12.0, name="TSAC lid screw")
    rows.append({"what": "lid", "screws": len(lid_pts),
                 "size": "ISO 7380 M5 into closed-end rivnuts"})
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
                                       std="iso7380", nut=False,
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
                               dict(std="iso7380", nut=False, length=L,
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
    for k in mounts_:
        leaf = k.split("/")[-1]
        if leaf.startswith("Gusset"):
            br = k.rsplit(" ", 1)[0].replace("Gusset", "Bracket")
            soft(M.join_touching, d, "weld", f"{leaf} on its bracket",
                 T[k], T[br])
        else:
            n = 0
            for s in sheets:
                near = M.touching(d, {"occurrence": k}, {"occurrence": s})
                if near is None:
                    continue
                dist, pa, pb = near
                if dist <= M.JOINT_TOUCH_MM:
                    M.joint(d, "weld", f"{leaf} on {s.split('/')[-1]}",
                            T[k], pa, T[s], pb)
                    n += 1
            if not n:
                PROBLEMS.append(f"{k}: touches no wall")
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
    n = 0
    targets = [k for k in sorted(acc) if k.startswith(box + "/Segment")] + \
        [f"{opn}/{A.PARTS['partition']}"]
    for name, _ in A.plug_placements():
        pl = T[f"{box}/{name}"]
        done = False
        for k in targets:
            dist, pa, pb = M.contact(d, {"occurrence": pl["key"]},
                                     {"occurrence": k})
            if dist <= M.JOINT_TOUCH_MM:
                M.joint(d, "clip", f"{name} on {k.split('/')[-1]}", pl, pa,
                        T[k], pb)
                n += 1
                done = True
                break
        if not done:
            PROBLEMS.append(f"{name}: touches no segment nor the partition")
    rows.append({"what": "maintenance plugs", "kind": "clip", "joints": n})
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
                        f"Lower rail {side}", (xr, s * rail_y(g, side, xr),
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
    # the holes first: a bolt is fitted to the hole it finds
    pad = C.BRACE_PAD[2]                # the front ones through the pads
    M.drill(d, "Pedal box", [((x, y, z_top), (0, 0, 1.0),
                              M.clearance_d("M6"), -1.0, C.TRAY_T + 1.0)
                             for x, y in pedal_bolts]
            + [((x, y, z_top), (0, 0, 1.0), M.clearance_d("M6"), -1.0,
                C.TRAY_T + pad + 1.0) for x, y in front_bolts],
            "tray bolt hole")
    M.drill(d, "Rack mount", [((x, y, zr), (0, 0, 1.0), M.clearance_d("M6"),
                               -1.0, C.RACK_STRIP_T + 1.0)
                              for x, y in rack_bolts], "strip bolt hole")
    M.drill(d, "Seat", [((x, y, se["lowest_z"]), (0, 0, 1.0),
                         M.clearance_d("M6"), -1.0, S_SEAT_T() + 1.0)
                        for x, y in seat_bolts], "seat bolt hole")
    for b in tabs:
        x, y = b["bolt_xy"]
        M.drill(d, FRAME_TABS, [((x, y, b["z"][0]), (0, 0, 1.0),
                                 M.clearance_d("M6"), -1.0,
                                 b["z"][1] - b["z"][0] + 1.0)],
                b["name"] + " hole")
    # bolts, in the cockpit's assembly
    d.call("set_active_part", part="Cockpit (car)")
    for (x, y), t in zip(pedal_bolts, pedal_grip):
        M.bolt(d, (x, y, z_top + C.TRAY_T), (0, 0, 1.0), "M6",
               C.TRAY_T + t)
    for x, y in front_bolts:
        M.bolt(d, (x, y, z_top + C.TRAY_T + pad), (0, 0, 1.0), "M6",
               C.TRAY_T + pad + 4.0)
    for x, y in rack_bolts:
        M.bolt(d, (x, y, zr + C.RACK_STRIP_T), (0, 0, 1.0), "M6",
               C.RACK_STRIP_T + 4.0)
    for x, y in seat_bolts:
        M.bolt(d, (x, y, se["lowest_z"] + S_SEAT_T()), (0, 0, 1.0), "M6",
               S_SEAT_T() + 4.0, std="iso7380",
               length=M.screw_length(S_SEAT_T() + 4.0, "M6"))
    # weld them (each body on its tube)
    T2 = M.Tree(d, "Car")
    d.call("set_active_part", part=FRAME_TABS)
    for b in d.call("get_state")["bodies"]:
        weld_to_frame(d, T2, fr, f"Frame (car)/{FRAME_TABS}", side_body={
            "feature_id": b["created_by"], "name": b["name"]}, rows=rows,
            name=b["name"])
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
    mc_holes, bores = [], []
    d.call("set_active_part", part="Cockpit (car)")
    for yc in pd["mc_ys"]:
        bores.append(((bx[0], yc, zb), (1.0, 0, 0), C.MC["body_d_mm"] + 1.0,
                      -1.0, bx[1] - bx[0] + 1.0))
        # one over the other, the pattern turned 30 deg (the lower bolt
        # outboard): upright, the first cylinder's lower bolt met the brake
        # pedal's pivot bolt, 1.3 mm off its line
        out_y = -1.0 if yc < C.BRAKE_Y else 1.0
        for k in (-1.0, 1.0):
            dy = -k * out_y * sp * math.sin(math.radians(30.0))
            dz = k * sp * math.cos(math.radians(30.0))
            head = (pd["mc_flange_x"] + fl[2], yc + dy, zb + dz)
            mc_holes.append((head, (1.0, 0, 0), 9.0,
                             -fl[2] - (bx[1] - bx[0]) - 1.0, 1.0))
    M.drill(d, "Pedal box", bores + [h for h in mc_holes], "MC holes")
    # the cylinder part is the first one (y = mc_ys[0]); the second is its
    # mirror image (fs_controls.second_placement), its holes with it
    M.drill(d, C.MC_PART, mc_holes[:2], "flange bolt hole")
    d.call("set_active_part", part="Cockpit (car)")
    for head, *_ in mc_holes:
        M.bolt(d, head, (1.0, 0, 0), "M8", fl[2] + (bx[1] - bx[0]))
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


AERO_MOUNTS = "Wing mounts (frame weld-on)"
FW_BLOCKS = "Firewall stand-offs (frame weld-on)"
NOSE_BRACKETS = "Nose brackets (frame weld-on)"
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
        if union:
            _union(d, AERO_MOUNTS, nm.rsplit(" ", 1)[0], prev, fid)
        prev = fid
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
    xh = hoop["points"][0][0] + hoop["od"] / 2.0 + M.WELD_GAP
    xb = base["points"][0][0] + base["od"] / 2.0 + M.WELD_GAP
    for s in (1.0, -1.0):
        yl = abs(hoop["points"][0][1])
        # (one, at z 245: below, the rear bay's first diagonal, leaving
        # the hoop's foot aft and up, stands behind the leg; above z 270 the
        # catch can's guard lies on the leg's rear face)
        for z in (245.0,):
            blocks.append(((xh, xf), (s * (yl - 18.0), s * (yl + 0.5)),
                           (z - 10.0, z + 10.0)))
        blocks.append(((xb, xf), (s * 140.0, s * 160.0),
                       (base["points"][0][2], base["points"][0][2] + 20.0)))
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
    zs = (220.0, 240.0)
    for s in (1.0, -1.0):
        # outboard of the AIP's edge (round 4: it covers the bulkhead out
        # to the tubes' centrelines, |y| 185; the brackets started at 183)
        pts = [(xa, s * (yb + 0.5)), (xbk, s * (yb + 0.5)),
               (xbk, s * half_in(xbk)), (xa, s * half_in(xa))]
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
    part = T[path]["part"]
    d.call("set_active_part", part=part)
    for b in d.call("get_state")["bodies"]:
        weld_to_frame(d, T, fr, path, kind=kind, side_body={
            "feature_id": b["created_by"], "name": b["name"]}, rows=rows,
            name=b["name"])


def sidepod_screws(d, g):
    """Where each sidepod's top lies under its cockpit surround panel: three
    places a side (x 450, 750, 1050), found on the parts (a point snapped
    onto each within 1 mm)."""
    import fs_bodywork as B
    d.call("set_active_part", part="Sidepods")
    pods = d.call("get_state")["bodies"]
    out = []
    for s, side in ((1.0, "L"), (-1.0, "R")):
        d.call("set_active_part", part=f"Cockpit surround {side}")
        sb = d.call("get_state")["bodies"][0]["created_by"]
        for x in (450.0, 750.0, 1050.0):
            y = s * (B.side_y(g, x) + B.POD_GAP + 12.0)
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
    return out


def mount_body_aero(d, T, fr, P):
    """The wings, the firewall, the nose, the undertray and the sidepods,
    on the parts build_mount_parts made (P): holes first, then the
    fasteners, then the welds and bonds."""
    import fs_bodywork as B
    import fs_car as K
    import fs_controls as C
    g = K.stage_graph()
    rows = []
    # --- holes --------------------------------------------------------------
    for wing in ("Front wing", "Rear wing"):
        hs = [(h, o, M.clearance_d("M6"), -grip - 1.0, 1.0)
              for w, h, o, grip in P["wing_bolts"] if w == wing]
        M.drill(d, wing, hs, "mount bolt hole")
        M.drill(d, AERO_MOUNTS, hs, f"{wing} bolt hole")
    # the rear wing's crossed stays (fs_wing_brace): their clevises' bolts
    # through the pylons
    import fs_wing_brace as WB
    WBD = WB.design()
    M.drill(d, "Rear wing", [(c, ax, dia, a, b) for c, ax, dia, a, b in
                             WBD["holes"]], "stay clevis bolt hole")
    fw_al = "Firewall aluminium (TS side)"
    fw_fr4 = "Firewall insulator (FR4, driver side)"
    fwt = C.FW_INSULATOR + C.FW_AL
    for part in (fw_al, fw_fr4):
        M.drill(d, part, [(h, (1.0, 0, 0), M.clearance_d("M5"), -fwt - 0.5,
                           0.5) for h, _ in P["firewall"]], "stand-off screw")
    M.drill(d, FW_BLOCKS, [(h, (1.0, 0, 0), 5.0, -fwt - depth - 0.5, -fwt
                            + 0.5) for h, depth in P["firewall"]],
            "thread (M5)")
    M.drill(d, "Nose", [(n["head"], n["out"], M.clearance_d("M5"), -3.0, 0.5)
                        for n in P["nose"]], "bracket screw hole")
    M.drill(d, NOSE_BRACKETS, [(n["head"], n["out"], 5.0, -10.5, -B.SHELL
                                + 0.5) for n in P["nose"]], "thread (M5)")
    zt = B.UT_TAB_Z + B.UT_TAB_T
    ut_heads = [(xy[0], xy[1], zt) for xy, _ in P["undertray"]]
    M.drill(d, UT_TABS, [(h, (0, 0, 1.0), M.clearance_d("M6"),
                          -B.UT_TAB_T - 0.5, 0.5) for h in ut_heads],
            "screw hole")
    M.drill(d, "Undertray", [(h, (0, 0, 1.0), 6.0, -10.5, -B.UT_TAB_T - 0.2)
                             for h in ut_heads], "insert (M6)")
    M.drill(d, B.FLOOR_PART, [(h, (0, 0, 1.0), M.clearance_d("M6"),
                               -B.UT_TAB_T - 1.5, -B.UT_TAB_T + 0.5)
                              for h in ut_heads], "undertray screw hole")
    pods = sidepod_screws(d, g)
    for side, x, y, zp, zs in pods:
        hs = [((x, y, zs + B.PANEL_T), (0, 0, 1.0), M.clearance_d("M5"),
               -(zs + B.PANEL_T - zp) - 3.0, 0.5)]
        M.drill(d, f"Cockpit surround {side}", hs, "sidepod screw hole")
        M.drill(d, "Sidepods", hs, f"screw hole {side}")
    # --- fasteners ------------------------------------------------------------
    d.call("set_active_part", part="Aero (car)")
    for w, h, o, grip in P["wing_bolts"]:
        M.bolt(d, h, o, "M6", grip)
    # the stays, their rod ends and clevises, and their bolts
    import stage_systems as SS
    for p_ in WBD["parts"].values():
        SS.build_part(d, p_)
        d.call("set_active_part", part="Aero (car)")
        M.ok(d.call("add_occurrence", part=p_["name"], name=p_["name"],
                    fixed=True), p_["name"])
    for h, o, size, grip, std, L in WBD["bolts"]:
        M.bolt(d, h, o, size, grip, std=std, length=L)
    d.call("set_active_part", part="Cockpit (car)")
    for h, depth in P["firewall"]:
        M.bolt(d, h, (1.0, 0, 0), "M5", 0.0, std="iso7380", nut=False,
               length=6.0)
    import fs_car as K_
    d.call("set_active_part", part=K_.BODY_SHELLS)
    for n in P["nose"]:
        M.bolt(d, n["head"], n["out"], "M5", 0.0, std="iso7380", nut=False,
               length=10.0)
    for h in ut_heads:
        M.bolt(d, h, (0, 0, 1.0), "M6", 0.0, std="iso7380", nut=False,
               length=10.0)
    for side, x, y, zp, zs in pods:
        top = zs + B.PANEL_T
        M.bolt(d, (x, y, top), (0, 0, 1.0), "M5", top - zp + B.SHELL,
               std="iso7380", length=12.0)
    rows.append({"what": "fasteners", "wings": len(P["wing_bolts"]),
                 "firewall": len(P["firewall"]), "nose": len(P["nose"]),
                 "undertray": len(ut_heads), "sidepods": len(pods)})
    # --- joints -----------------------------------------------------------------
    T2 = M.Tree(d, "Car")
    for part in (AERO_MOUNTS, FW_BLOCKS, NOSE_BRACKETS, UT_TABS):
        weld_part_bodies(d, T2, fr, f"Frame (car)/{part}", rows)
    soft(M.join_touching, d, "bond", "firewall: FR4 and aluminium",
         T2[f"Cockpit (car)/{fw_fr4}"], T2[f"Cockpit (car)/{fw_al}"])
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
                     "bracket's web and flange)")),
    (FW_BLOCKS, _m("machined", "steel blocks, drilled and tapped M5")),
    (NOSE_BRACKETS, _m("machined", "steel wedge blocks, tapped M5")),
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
    ("caliper_", _b("ISR (via HPS)", "22-049", 290.0)),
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
    ("Master cylinder", _b("Tilton Engineering", "76-625 (76-series, "
                           "5/8 in bore, flange mount)", why="one a "
                           "circuit, the second placed as the first's "
                           "mirror image (a symmetric part)")),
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


def source_of(name):
    base = name.replace(" (mirrored)", "")
    for pre, spec in SOURCES:
        if base.startswith(pre):
            return spec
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


def _catalogue_override(d, part, mass_g):
    """A bought part's envelope weighed at its catalogue mass: each body's
    share by volume (a mass override)."""
    mp = d.call("mass_properties", part=part)
    v = sum(b["volume_mm3"] for b in mp["bodies"])
    d.call("set_active_part", part=part)
    for b in mp["bodies"]:
        M.ok(d.call("set_mass_override", body_name=b["name"],
                    mass_g=mass_g * b["volume_mm3"] / v), f"{part} mass")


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
            if spec.get("catalogue_mass_g"):
                _catalogue_override(d, part, spec["catalogue_mass_g"])
            M.ok(d.call("set_part_source", part=part, source="bought", **kw),
                 f"{part} source")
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
    """Each damper's spring held on its threaded collar (its preload
    clamps it between the collar and the shaft's seat)."""
    rows = []
    d.call("set_active_part", part="Car")
    for ax, A_ in (("front", "F"), ("rear", "R")):
        for s in ("L", "R"):
            sp = T.leaves.get(f"susp_{ax}/damper_spring_{A_}{s}")
            bd = T.leaves.get(f"susp_{ax}/damper_body_{A_}{s}")
            if sp is None or bd is None:
                PROBLEMS.append(f"damper spring {A_}{s}: not in the car")
                continue
            soft(M.join_touching, d, "clamp", f"spring {A_}{s} on its "
                 "collar (preloaded)", sp, bd)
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
    step("frame tabs", mount_frame_tabs, d, M.Tree(d, "Car"), fr)
    step("sources", source_parts, d)
    step("requirements", requirements, d)
    rec["problems"] = list(PROBLEMS)
    return rec
