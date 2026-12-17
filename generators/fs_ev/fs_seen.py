# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What the rules ask to be seen of the car from outside and from the
driver's seat, answered on the built car by the app's lines of sight
(docs/inspect/README.md#line-of-sight), and what may not stand round the
wheels:

- T 6.3.2: the brake light from behind;
- EV 5.8.12, EV 6.3.8, EV 4.10.10: the AMS, IMD and "TS off" lamps from the
  driver's eye and, the first two, from beside the cockpit;
- T 4.10.1: 100 deg to either side from the driver's eye;
- T 12.1.2: no part of the car before the numbers;
- T 2.1.3: the wheels unobstructed from the side, and the whole car against
  the keep-out zones round the tires.

`add` makes the `line_of_sight` requirements of `Car with driver`, checked
with fs_sight's; `report` the rules' lines from them. The eyes are this
module's reading of each rule, stated in the requirement's source."""
import math
import time

import numpy as np

EYE_Z_MM = 1600.0         # a standing person's eye, EV 4.10.8's 1.60 m
BEHIND_MM = (3000.0, 10000.0)   # the car behind at a stop and on the track
SIDEWAYS_DEG = 15.0       # either side of straight behind
BESIDE_MM = 700.0         # a marshal this far outside the car's plan
NUMBER_MM = 3000.0        # the numbers read from here, square to each
NUMBER_DEG = 30.0         # and this far to either side
WHEEL_STEP_MM = 12.0      # the side view's grid over each wheel
VISION_DEG = 100          # T 4.10.1
EYE_HALF_MM = 32.0        # half of the distance between the pupils
VISION_DOWN_DEG = (0.0, 5.0)   # level, and to the track 9 m away
VISION_OUT_MM = 20000.0
HELMET = ("helmet", "head", "neck")


def leaf_of(T, prefix, under="Car/"):
    """The one leaf whose part is named `prefix`...: (key, leaf)."""
    hit = [(k, lf) for k, lf in T.leaves.items()
           if k.startswith(under) and lf["part"].startswith(prefix)
           and not lf["part"].endswith("(frame weld-on)")]
    if len(hit) != 1:
        raise SystemExit(f"fs_seen: {len(hit)} leaves named {prefix!r}: "
                         f"{[k for k, _ in hit]}")
    return hit[0]


def faces(d, part, body, keep):
    """The faces of `part`'s `body` that `keep` takes, as a region's
    `faces`."""
    d.call("set_active_part", part=part)
    out = [{"feature_id": b["created_by"], "element": f["name"]}
           for b in d.call("list_elements")["bodies"] if b["name"] == body
           for f in b["faces"] if keep(f)]
    if not out:
        raise SystemExit(f"fs_seen: no such face on {part} / {body}")
    return out


def facing(n, cos=0.999):
    n = np.asarray(n, float)
    return lambda f: f.get("normal") is not None and float(
        np.asarray(f["normal"], float) @ n) > cos


def eye():
    """The driver's eye (fs_cockpit: on the tallest driver's helmet)."""
    import fs_cockpit as K
    return np.asarray(K.eye(), float)


def _one(eyes, ignore=None):
    """Each eye a group of its own: every one of them must see it."""
    out = []
    for name, e in eyes:
        grp = {"name": name, "points_mm": [[float(v) for v in e]]}
        if ignore:
            grp["ignore"] = ignore
        out.append(grp)
    return out


def brake_light_eyes(c):
    """T 6.3.2, 'clearly visible from the rear': [reading] the whole lens
    from straight behind and SIDEWAYS_DEG to either side, 3 and 10 m
    away, by a person standing and by a following driver (an FS driver's
    eye is about 0.8 m up: this car's own)."""
    out = []
    for r in BEHIND_MM:
        for az in (-SIDEWAYS_DEG, 0.0, SIDEWAYS_DEG):
            for z in (EYE_Z_MM, 800.0):
                a = math.radians(az)
                out.append((f"{r / 1000:g} m behind, {az:+g} deg, eye "
                            f"{z:.0f}", (c[0] + r * math.cos(a),
                                         c[1] + r * math.sin(a), z)))
    return out


def lamp_eyes(c, half):
    """EV 5.8.12 / EV 6.3.8, 'easily visible from ... outside the cockpit':
    [reading] by a marshal standing BESIDE_MM off either side of the car
    level with the lamp and level with the driver."""
    return [(f"beside the car, {'left' if s > 0 else 'right'}, "
             f"{dx:+.0f} mm", (c[0] + dx, s * (half + BESIDE_MM), EYE_Z_MM))
            for s in (1.0, -1.0) for dx in (0.0, 600.0)]


def number_eyes(where, c, out_n):
    """T 12.1.2, 'must not be obscured by parts of the vehicle': from
    NUMBER_MM in front of (or beside) the number, square to the car and
    NUMBER_DEG to either side, standing."""
    a0 = math.atan2(out_n[1], out_n[0])
    return [(f"{where}, {az:+g} deg", (
        c[0] + NUMBER_MM * math.cos(a0 + math.radians(az)),
        c[1] + NUMBER_MM * math.sin(a0 + math.radians(az)), EYE_Z_MM))
        for az in (-NUMBER_DEG, 0.0, NUMBER_DEG)]


def add(d, g, D, TW, doc, top):
    """The `line_of_sight` requirements in `top` (the car with its driver,
    the document `doc`); rows as fs_sight's (name, rule, id)."""
    import fs_sight as V
    import stage_systems as SS
    info = D["info"]
    rows = []

    def req(name, rule, groups, to, why):
        d.call("set_active_part", part=top)
        r = d.call("add_requirement", name=name, measure={
            "kind": "line_of_sight", "document": doc,
            "from": {"groups": groups}, "to": to, "expect": "clear"},
            source=why, rule=rule)
        rows.append({"name": name, "rule": rule, "id": r.get("id")})

    # T 6.3.2
    k, lf = leaf_of(TW, "Brake light (")
    bl = info["safety"]["brake_light"]
    c = [bl["x"][1], sum(bl["y"]) / 2.0, sum(bl["z"]) / 2.0]
    req("T 6.3.2: the brake light's lens seen from behind", "T 6.3.2",
        _one(brake_light_eyes(c)),
        {"occurrence": V._chain(lf),
         "faces": faces(d, lf["part"], "lens", facing((1, 0, 0)))},
        "the whole lens from 3 and 10 m behind, straight and "
        f"{SIDEWAYS_DEG:g} deg to either side, a standing person's eye "
        "(1.6 m) and a following driver's (0.8 m)")
    # the cockpit's lamps
    E = eye()
    half = SS.car_plan()[2]
    kd, dv = leaf_of(TW, "Driver", under="Driver")
    helmet = [{"occurrence": V._chain(dv), "bodies": [
        b for b in V.body_names(d, dv["part"])
        if b.lower().startswith(HELMET)]}]
    for nm, rule, outside in (("AMS", "EV 5.8.12", True),
                              ("IMD", "EV 6.3.8", True),
                              ("TS off", "EV 4.10.10", False)):
        k, lf = leaf_of(TW, f"{nm} indicator (")
        c = np.asarray(info["dash"]["lamps"][f"{nm} indicator"], float)
        # (the lens's crown: the 45 deg rounds down to its ring face away
        # from a low eye on the far side, as on any dome)
        lens = f"{nm} indicator lens"
        d.call("set_active_part", part=lf["part"])
        back = [f["normal"] for b in d.call("list_elements")["bodies"]
                if b["name"] == lens for f in b["faces"]
                if f["kind"] == "plane"]
        if len(back) != 1:
            raise SystemExit(f"fs_seen: {lens}: {len(back)} plane faces")
        to = {"occurrence": V._chain(lf), "faces": faces(
            d, lf["part"], lens, facing(-np.asarray(back[0]), 0.98))}
        req(f"{rule}: the {nm} lamp seen by the driver", rule,
            _one([("the driver's eye", E)], helmet), to,
            "the lens's whole crown from the tallest driver's eye "
            "(fs_cockpit), the head and the helmet's own shell aside")
        if outside:
            req(f"{rule}: the {nm} lamp seen from outside the cockpit",
                rule, _one(lamp_eyes(c, half)), to,
                f"the lens's whole crown from {BESIDE_MM:.0f} mm off "
                "either side of the car, level "
                "with the lamp and 600 mm behind it, 1.6 m up")
    # T 12.1.2's 'clear'
    for s in info["markings"]["numbers"]:
        k, lf = leaf_of(TW, s["part"])
        n = np.cross(s["u"], s["v"])
        flat = np.array([n[0], n[1], 0.0]) if s["where"] != "front" \
            else np.array([-1.0, 0.0, 0.0])
        req(f"T 12.1.2: the {s['where']} number not obscured", "T 12.1.2",
            _one(number_eyes(s["where"], s["centre"], flat)),
            {"occurrence": V._chain(lf), "faces": [
                f for b in s["bodies"]
                for f in faces(d, lf["part"], b, facing(n))]},
            "every character whole from 3 m, square to it and "
            f"{NUMBER_DEG:g} deg to either side, 1.6 m up")
    return rows


def wheels_abeam(d, TW, top):
    """T 2.1.3's first point, 'unobstructed when viewed from the side':
    parallel rays straight across the car over each tire's outline, on a
    WHEEL_STEP_MM grid. The first thing one meets must be the wheel (its
    tire, rim, bolts, centre and hub), or lie inboard of the wheel's centre
    plane, seen between its spokes."""
    import fs_spec as S
    R = S.TIRE_OD_MM / 2.0
    rays, key, own, cy = [], [], {}, {}
    for ax in ("front", "rear"):
        for hand, sy in (("L", 1.0), ("R", -1.0)):
            w = ax[0].upper() + hand
            p = np.asarray(TW[f"Car/susp_{ax}/tire_{w}"]["p"], float)
            own[w] = tuple(f"Car/susp_{ax}/{n}" for n in (
                f"tire_{w}", f"rim_{w}", f"rim bolt {w}", f"wheelcentre_{w}",
                f"wheel stud {w}", f"hub_{w}"))
            cy[w] = abs(float(p[1]))
            for x in np.arange(-R, R, WHEEL_STEP_MM):
                for z in np.arange(-R, R, WHEEL_STEP_MM):
                    if math.hypot(x, z) > R - 2.0:
                        continue
                    rays.append({"origin_mm": [float(p[0] + x), sy * 3000.0,
                                               float(p[2] + z)],
                                 "direction": [0.0, -sy, 0.0],
                                 "max_mm": 3000.0})
                    key.append(w)
    d.call("set_active_part", part=top)
    r = d.request("ray_cast", {"rays": rays}, timeout=600)
    if len(r["rays"]) != len(rays):
        raise SystemExit("fs_seen: ray_cast answered "
                         f"{len(r['rays'])} of {len(rays)} rays")
    n, seen, before = {}, {}, {}
    for w, x in zip(key, r["rays"]):
        n[w] = n.get(w, 0) + 1
        if not x["hit"]:
            continue
        o = str(x["occurrence"])
        if o.startswith(own[w]):
            seen[w] = seen.get(w, 0) + 1
        elif abs(float(x["point_mm"][1])) > cy[w]:
            before.setdefault(w, {}).setdefault(o, 0)
            before[w][o] += 1
    return {"rays": n, "on_the_wheel": seen, "before_it": before}


def vision(d, g, TW, top):
    """T 4.10.1: from the driver's eyes with the head turned to each degree
    up to VISION_DEG either side, a ray level and one to the track: seen
    when either eye's meets nothing of the car within VISION_OUT_MM. The
    driver's own body is left out. A degree neither eye sees is blind."""
    import fs_sight as V
    E = eye()
    rays, key = [], []
    for deg in range(-VISION_DEG, VISION_DEG + 1):
        a = math.radians(deg)
        f = np.array([-math.cos(a), math.sin(a), 0.0])
        side = np.array([f[1], -f[0], 0.0])
        for dn in VISION_DOWN_DEG:
            b = math.radians(dn)
            q = f * math.cos(b) - np.array([0.0, 0.0, math.sin(b)])
            for s in (-1.0, 1.0):
                rays.append({"origin_mm": [float(v) for v in
                                           E + s * EYE_HALF_MM * side],
                             "direction": [float(v) for v in q],
                             "max_mm": VISION_OUT_MM})
                key.append((deg, dn))
    kd, dv = leaf_of(TW, "Driver", under="Driver")
    d.call("set_active_part", part=top)
    r = d.request("ray_cast", {"rays": rays, "ignore": [V._chain(dv)]},
                  timeout=600)
    if len(r["rays"]) != len(rays):
        raise SystemExit("fs_seen: ray_cast answered "
                         f"{len(r['rays'])} of {len(rays)} rays")
    seen, by = {}, {}
    for k, x in zip(key, r["rays"]):
        seen[k] = seen.get(k, False) or not x["hit"]
        if x["hit"]:
            by.setdefault(k, set()).add(x.get("occurrence"))
    blind = sorted(k for k, v in seen.items() if not v)
    return {"rays": len(rays), "each_side_deg": VISION_DEG,
            "blind": [{"deg": k[0], "down_deg": k[1],
                       "by": sorted(str(v) for v in by[k])} for k in blind],
            "eye_mm": [round(float(v), 1) for v in E]}


# --- T 2.1.3's zones on the whole car ------------------------------------
ZONES = "Tire keep-out zones (T 2.1.3)"


def zone_exempt(key):
    """What T 2.1.3's zones do not count: the wheels they are drawn round
    and, [reading], what carries, steers and drives them, whose outer ends
    are inside the rim on every open wheel: the two suspensions' assemblies
    and the brake lines clipped to the uprights, which turn with them to
    the calipers. The hoses and leads that reach the corners from the
    chassis are counted like the rest of the car."""
    return key.startswith(("susp_front/", "susp_rear/")) or (
        "Brake line " in key and " upright" in key)


def keep_out(d, car="Car"):
    """T 2.1.3's second and third points: every leaf of `car` outside the
    suspensions against the zones' boxes (fs_templates.tire_koz), by the
    app where the boxes meet. Returns each leaf inside a zone with the
    volume it holds there."""
    import fs_mount as FM
    import fs_templates as TT
    t0 = time.time()
    T = FM.Tree(d, car)
    # (every occurrence: T.leaves keeps one of each name, and a bolt's
    # repeats)
    every = [("/".join(lf["path"] + (lf["occurrence"],)), lf)
             for lf in FM.TR.leaves(d, car, T.by_id, T.kinds)]
    d.call("set_active_part", part=car)
    boxes = TT.tire_koz()
    d.call("add_part", name=ZONES)
    d.call("set_active_part", part=ZONES)
    for b in boxes:
        TT.box(d, f"{b['rule']} {b['wheel']}", b)
    # (no reference part: a ghost clashes with nothing; it goes again below)
    d.call("set_active_part", part=car)
    zid = d.call("add_occurrence", part=ZONES, name=ZONES, fixed=True)["id"]
    ext = {}

    def extent(lf):
        p = lf["part"]
        if p not in ext:
            b = d.call("mass_properties", part=p)["bbox_mm"]
            ext[p] = (np.asarray(b["min"], float), np.asarray(b["max"], float))
        lo, hi = ext[p]
        C = np.array([[x, y, z] for x in (lo[0], hi[0])
                      for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        W = (np.asarray(lf["R"]) @ C.T).T + lf["p"]
        return W.min(axis=0), W.max(axis=0)
    inside, asked, unread = [], 0, []
    for k, lf in every:
        if zone_exempt(k) or lf["part"] == ZONES:
            continue
        try:
            lo, hi = extent(lf)
        except Exception as e:             # noqa: BLE001
            unread.append(f"{k}: {str(e)[:120]}")
            continue
        hit = [b for b in boxes if all(
            lo[i] < b[a][1] - 1e-3 and hi[i] > b[a][0] + 1e-3
            for i, a in enumerate("xyz"))]
        if not hit:
            continue
        asked += 1
        for b in hit:
            nm = f"{b['rule']} {b['wheel']}"
            r = d.request("interference", {
                "a": lf["ids"][0] if len(lf["ids"]) == 1 else
                "/".join(str(i) for i in lf["ids"]), "b": zid,
                "b_body": nm}, timeout=600)
            if r.get("clash"):
                inside.append({"leaf": k, "boxes": [nm], "volume_mm3":
                               round(float(r.get("volume_mm3") or 0.0), 1)})
    d.call("remove_occurrence", id=zid)
    d.call("delete_part", part=ZONES)
    return {"leaves": len(every), "asked": asked, "inside": inside,
            "unread": unread, "s": round(time.time() - t0, 1)}


# --- T 2.3.2: the bodywork's side sections ---------------------------------
SECTION_STEP_MM = 4.0
SECTION_Y_MM = (0.5, 40.0, 80.0, 120.0, 160.0, 200.0, 240.0)
# An outline further inside its own hull than this is concave. Not zero: the
# kernel fits a surface to the fillet where the nose's 40 mm tip round runs
# through its 45 mm corners, and that surface waves 0.22 mm about the rolling
# ball's (convex) one; a mould does not hold that either
CONCAVE_MM = 0.25
BODYWORK = "Bodywork (car)/"


def hollow(pts):
    """How far an outline seen from one side, [(along, height toward the
    viewer)], lies inside its own convex hull: (mm, where); 0 where no part
    of it is concave."""
    pts = sorted(pts)
    h = []
    for x, z in pts:
        while len(h) > 1 and (h[-1][1] - h[-2][1]) * (x - h[-2][0]) <= \
                (z - h[-2][1]) * (h[-1][0] - h[-2][0]):
            h.pop()
        h.append((x, z))
    hx, hz = [p[0] for p in h], [p[1] for p in h]
    worst, at = 0.0, None
    for x, z in pts:
        e = float(np.interp(x, hx, hz)) - z
        if e > worst:
            worst, at = e, (round(x, 1), round(z, 1))
    return worst, at


def side_sections(d, g, car="Car"):
    """T 2.3.2 on the built car: side sections (planes of constant y) of
    the bodywork and the dash cowl ahead of the cockpit opening (the front
    hoop), by rays cast across them from over, from under and from the
    front. What a ray meets first is the bodywork's outside; each piece's
    outside, from each of the three, against its own convex hull. A flat
    panel that stands along the sections (the side panels, their normals
    across the car) is cut edge-on and has no outline in them: named, not
    read. The rule leaves out what lies in T 8.2's box; this does not, so
    it asks more."""
    import fs_bodywork as B
    import fs_mount as FM
    import fs_sight as V
    t0 = time.time()
    T = FM.Tree(d, car)
    x1 = float(g.lay["x_fh"])
    along = {nm for nm, p in B.panels(g).items()
             if abs(float(p["plane"].n[1])) > math.cos(math.radians(20.0))}
    keep, flat = {}, []
    for k, lf in T.leaves.items():
        if not (k.startswith(BODYWORK) or lf["part"] == "Dash cowl") or \
                lf["part"].startswith(("ISO ", "DIN ", "Bodywork tabs")):
            continue
        if lf["part"].startswith(tuple(along)):
            flat.append(lf["part"])
            continue
        keep[k] = lf
    ignore = sorted(V._chain(lf) for k, lf in T.leaves.items()
                    if k not in keep and "/ISO " not in k)
    rays, key = [], []
    ways = (("from over", (None, 1500.0), (0, 0, -1.0), 1600.0),
            ("from under", (None, -100.0), (0, 0, 1.0), 1600.0))
    for y in SECTION_Y_MM:
        for side, (_, z), dv, reach in ways:
            for x in np.arange(-950.0, x1, SECTION_STEP_MM):
                rays.append({"origin_mm": [float(x), y, z],
                             "direction": [float(c) for c in dv],
                             "max_mm": reach, "all": True})
                key.append((y, side, float(x)))
        for z in np.arange(2.0, 900.0, SECTION_STEP_MM):
            rays.append({"origin_mm": [-1500.0, y, float(z)],
                         "direction": [1.0, 0.0, 0.0],
                         "max_mm": 1500.0 + x1, "all": True})
            key.append((y, "from the front", float(z)))
    d.call("set_active_part", part=car)
    r = d.request("ray_cast", {"rays": rays, "ignore": ignore}, timeout=900)
    if len(r["rays"]) != len(rays):
        raise SystemExit("fs_seen: ray_cast answered "
                         f"{len(r['rays'])} of {len(rays)} rays")
    prof = {}
    for (y, side, c), x in zip(key, r["rays"]):
        # (a fastener's repeats cannot all be ignored by name: passed over)
        h = next((h for h in x.get("hits") or []
                  if h["occurrence"] in keep), None)
        if h is None:
            continue
        p = h["point_mm"]
        prof.setdefault((h["occurrence"], y, side), []).append(
            (c, {"from over": p[2], "from under": -p[2],
                 "from the front": -p[0]}[side]))
    pieces, bad = {}, []
    for (o, y, side), pts in sorted(prof.items()):
        w, at = hollow(pts)
        q = pieces.setdefault(o, {"sections": 0, "hollow_mm": 0.0})
        q["sections"] += 1
        q["hollow_mm"] = round(max(q["hollow_mm"], w), 3)
        if w > CONCAVE_MM:
            bad.append({"piece": o, "y": y, "seen": side,
                        "hollow_mm": round(w, 2), "at": at})
    return {"rays": len(rays), "pieces": pieces, "concave": bad,
            "flat_along_the_section": sorted(flat), "ahead_of_x_mm": x1,
            "s": round(time.time() - t0, 1)}


# --- the rules' lines ------------------------------------------------------
def report(vis, abeam, koz, sec):
    """The lines of T 4.10.1, T 2.1.3a, T 2.1.3b/c on the whole car
    and T 2.3.2."""
    import fs_rules as R
    by = "fs_seen"
    rows = [R.report("T 4.10.1", not vis["blind"], {
        "each_side_deg": vis["each_side_deg"], "rays": vis["rays"],
        "blind_deg": sorted({b["deg"] for b in vis["blind"]}),
        "by": sorted({w for b in vis["blind"] for w in b["by"]})},
        "from the tallest driver's eyes, the head turned to each degree "
        "(T 4.10.1 allows it), level and 5 deg down, to 20 m: seen when "
        "either eye's ray meets nothing of the car (ray_cast); no mirrors "
        "needed or fitted", by=by)]
    rows.append(R.report("T 2.1.3a", not abeam["before_it"] and
                         len(abeam["on_the_wheel"]) == 4, abeam,
                         "parallel rays straight across the car over each "
                         f"tire's outline, every {WHEEL_STEP_MM:g} mm "
                         "(ray_cast): the first thing met is the wheel, or "
                         "lies inboard of its centre plane between the "
                         "spokes", by=by))
    for rid in ("T 2.1.3b", "T 2.1.3c"):
        hit = {x["leaf"]: x["volume_mm3"] for x in koz["inside"]
               if any(b.startswith(rid) for b in x["boxes"])}
        rows.append(R.report(rid, not hit and not koz["unread"], {
            "inside_mm3": hit, "leaves": koz["leaves"],
            "near": koz["asked"], "unread": koz["unread"]},
            "every leaf of the car but the two suspensions (the wheels, what "
            "turns and steers with them, the links into the rim) against the "
            "zones, by the app's exact interference", by=by))
    rows.append(R.report("T 2.3.2", bool(sec["pieces"]) and
                         not sec["concave"], {
        "pieces": {k: v["hollow_mm"] for k, v in sec["pieces"].items()},
        "concave": sec["concave"][:12], "rays": sec["rays"],
        "cut edge-on, not read": sec["flat_along_the_section"]},
        "each piece of the bodywork and the dash cowl ahead of the front "
        f"hoop, in side sections at |y| {SECTION_Y_MM[0]:g}-"
        f"{SECTION_Y_MM[-1]:g} (the car is symmetric): its outline from "
        "over, under and the front (what each ray meets first) lies on "
        "its own convex hull within "
        f"{CONCAVE_MM} mm (ray_cast, every {SECTION_STEP_MM:g} mm). The "
        "gaps between pieces are T 2.3.1's", by=by))
    return rows
