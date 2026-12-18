# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The car's clips where the app finds them (docs/assemblies/routing.md
#clip-sites): each run is a route between its ports, then
`route_clip_sites` on the built frame and the walls a clip may be fixed to
says where clips can hold it, and `clip_route` places them there.

What the generator states is what the app does not judge: which bodies a
clip may be fixed to (`on`: the frame's tubes, a drilled panel) and the
clip it is (a P-clip sized to the run, a part with its bore, seat and bolt
Frames). What holds each one:

- on a frame tube, standing off it: a weld-on stand-off (steel, the
  spacer `clip_route` places under the clip), its top tapped M5, the clip
  bolted into it (`fasten`); the stand-off welded to the tube (no frame
  tube is drilled);
- on a panel (the firewall's TS face, the pedal box's tray, the fan
  shroud's wall): the clip's ear on the panel, or on an aluminium spacer
  on it, an M5 through both drilled where the clip landed
  (`fit_fastener {through, holes: drill}`) and a nut behind;
- on a sheet whose back no nut reaches (STUDDED: the coolant shield): an
  internally threaded stud welded to its face (STUD), the clip screwed
  into it (`fasten`).

A loom's branches are bundles of different sizes: each support takes the
clip of its branch's size (`size_for`), the search asked once per size
(the app judges a site on the bundle of the branch it is on).
"""
import contextlib
import itertools
import math
import re

import numpy as np

CLIP_T = 1.2        # the band
LINER = 0.6         # the chloroprene liner
WIDTH = 13.0        # along the run
EAR = 7.0           # the ear's hole past the loop
CAP_T = 10.0        # a stand-off's tapped cap (an M5 x 10 into it: 1.6 d of thread)
POST_R = 5.0        # its post (10 mm bar)
STEP = 2.0          # stand-offs are cut in these steps
MIN_STANDOFF = 8.0  # the shortest stand-off (its cap the whole of it): an M5 x 8
MIN_BLOCK = 1.0     # the thinnest block under a clip on a panel
# the stud welded to a sheet: DIN EN ISO 13918 type IT, internal thread M5,
# AlMg3, capacitor discharge with tip ignition (it marks a 1 mm sheet's
# back, no hole), in the lengths OBO lists ("4 IM 5 x 7 x L"). Its body and
# flange from the same catalogue's table; its thread's tensile limit there
# (NR,d = 14.2 mm2 x 180 MPa / (1.25 x 1.1)) is 1.8 kN, a clip's load (at
# most 0.4 m of loom, under 0.06 kg) 12 N at 20 g
STUD = {"lengths": (10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0),
        "d": 7.1, "flange_d": 9.0, "flange_t": 1.0,
        "url": "https://media.voog.com/0000/0048/2629/files/Pages%20INTERNAL"
               "%20THREAD%20COR%20%20%20from%20OBTEC_Katalog_Qualitaets-"
               "Schweissbolzen_en-2.pdf"}
MIN_CAP = 6.0       # a hard line's shortest stand-off: a cap tapped through,
                    # an M5 x 6 in it


def size_for(od):
    """A P-clip's nominal size for a run od mm across: a millimetre over,
    so the run may curve a little through its loop (as before)."""
    return int(math.ceil(od)) + 1


def reach(S):
    """The bore's axis to the seat (the ear's underside)."""
    return S / 2.0 + LINER + CLIP_T


def bolt_at(S):
    """The ear's hole, out from the bore along the clip's X."""
    return reach(S) + EAR


HAND = {1: "", -1: " (left)"}


def clip_part(S, prefix, hand=1):
    """The part a clip of size S is (one clip at its own origin: the bore
    Frame there, Z along the run; the seat under the ear, Z out of its
    face; the bolt on the ear's top over its hole, Z along the bolt). Its
    ear out along +X, or with `hand` -1 along -X (the same clip turned
    end for end on the run: its ear on the run's other side)."""
    import fs_systems as SY
    R = reach(S)
    hb = bolt_at(S) * hand
    e0, e1 = sorted((0.0, hb + EAR * hand))
    p = {"name": f"{prefix} {S:g} mm{HAND[hand]}", "bodies": [
        SY.cyl("loop", (0.0, 0.0, -WIDTH / 2.0), (0.0, 0.0, WIDTH / 2.0),
               R, S / 2.0 + LINER),
        # the ear: a strip under the loop's foot out past the hole
        SY.plate("ear", (0.0, -R, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0),
                 SY.rect(e0, e1, -WIDTH / 2.0, WIDTH / 2.0), CLIP_T,
                 [(hb, 0.0, SY.HOLE["M5"])])],
        # (its stub the half of its width the run is held straight
        # through: two clips may stand a clip's width apart)
        "frames": [{"name": "bore", "o": [0.0, 0.0, 0.0],
                    "z": [0.0, 0.0, 1.0], "x": [1.0, 0.0, 0.0],
                    "bore_mm": S + 2.0 * LINER, "stub_mm": WIDTH / 2.0}],
        "extra_frames": [
            {"name": "seat", "o": [hb, -R, 0.0], "z": [0.0, -1.0, 0.0],
             "x": [1.0, 0.0, 0.0]},
            {"name": "bolt", "o": [hb, -R + CLIP_T, 0.0],
             "z": [0.0, -1.0, 0.0], "x": [1.0, 0.0, 0.0]}]}
    return p


def standoff_part(S, L, prefix, weld=True, hand=1):
    """The spacer under a clip of size S standing L off what it is fixed
    to: its frame on the face against the surface, Z toward the clip, X
    along the run (as clip_route places it), so the clip's ear lies over
    +Y. Welded (steel): a post and a cap tapped M5 under the ear's hole;
    else (aluminium, on a panel): a block drilled through."""
    import fs_systems as SY
    hb = bolt_at(S) * hand
    y0, y1 = sorted((-POST_R * hand, hb + EAR * hand))
    name = f"{prefix} {S:g} mm x {L:g}{HAND[hand]}"
    bodies = []
    if weld and L > CAP_T + 1.0:
        bodies.append(SY.cyl("post", (0.0, 0.0, 0.0),
                             (0.0, 0.0, L - CAP_T + 0.01), POST_R))
        z0 = L - CAP_T
    else:
        z0 = 0.0
    t = L - z0
    if weld:
        bodies.append(SY.plate(
            "cap", (0.0, 0.0, z0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            SY.rect(-WIDTH / 2.0, WIDTH / 2.0, y0, y1), t, (),
            # (blind, from the clip's side: a through tap let a bolt reach
            # whatever lay under the cap's overhang)
            # (a cap shorter than CAP_T, on its tube with nothing under its
            # overhang, is tapped through)
            taps=[(0.0, hb, "M5", CAP_T - 2.0 if t >= CAP_T else None)]))
    else:
        bodies.append(SY.plate(
            "block", (0.0, 0.0, z0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            SY.rect(-WIDTH / 2.0, WIDTH / 2.0, y0, y1), t,
            [(0.0, hb, SY.HOLE["M5"])]))
    return {"name": name, "bodies": bodies, "frames": [], "extra_frames": [
        {"name": "seat", "o": [0.0, 0.0, 0.0], "z": [0.0, 0.0, 1.0],
         "x": [1.0, 0.0, 0.0]}]}


def stud_part(L, seats, prefix):
    """The weld stud L tall: its flange on the face, its body tapped M5
    down from the top. `seats`: (clip size, hand) of each clip it is used
    under, a seat Frame each (as standoff_part's: under the run, Z toward
    the clip, X along the run), the stud under that clip's ear."""
    import fs_shapes as SH
    import fs_systems as SY
    r, t0 = STUD["d"] / 2.0, STUD["flange_t"] - 0.01
    return {"name": f"{prefix} clip weld stud M5 x {L:g}", "bodies": [
        SY.cyl("flange", (0.0, 0.0, 0.0), (0.0, 0.0, STUD["flange_t"]),
               STUD["flange_d"] / 2.0),
        SH.rplate("stud", (-r, -r, t0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                  SY.rect(0.0, 2.0 * r, 0.0, 2.0 * r), L - t0,
                  radii=r - 0.01, taps=[(r, r, "M5", CAP_T - 2.0)])],
        "frames": [], "extra_frames": [stud_seat(S, h) for S, h in seats]}


def stud_seat(S, hand):
    return {"name": f"seat {S:g} mm{HAND[hand]}",
            "o": [0.0, -bolt_at(S) * hand, 0.0], "z": [0.0, 0.0, 1.0],
            "x": [1.0, 0.0, 0.0]}


def standoff_length(s):
    """The stand-off cut for a site that stands s off: STEP steps, at
    least MIN_STANDOFF."""
    return max(MIN_STANDOFF, STEP * round(s / STEP))


def build(d, p, material, source, mass_g=None, log=print):
    """Make the part p (clip_part, standoff_part) in the open project:
    its bodies, its bore frame with its route block, its seat and bolt
    frames, its material, source and mass."""
    import stage_systems as SS
    spec = dict(p, material=material, source=source, mirror=False,
                mass_g=mass_g, sheet=None, drawing=False, print=None)
    SS.build_part(d, spec, log)
    d.call("set_active_part", part=p["name"])
    for f in p.get("extra_frames", []):
        SS.add(d, {"type": "Frame", "name": f["name"], "kind": "explicit",
                   "origin": f["o"], "z_axis": f["z"], "x_axis": f["x"]},
               f"{p['name']} frame {f['name']}")


# --- placing a route's clips ----------------------------------------------
FRAME = "Frame (car)/Frame"
# a stand-off welded to a tube reaches a run this far off it (the fins the
# loom stood on before reached 95 mm: the trunk's first support past the
# LV plate's breakout has no tube nearer)
MAX_STAND_OFF = 95.0
MAX_BLOCK = 25.0    # a block under a clip on a panel no taller than this
MAX_BLOCK_FW = 36.0  # on the firewall's driver side: what an M5 x 50 (the
                     # longest made) leaves over the ear, the two layers
                     # and a nut


class Kind:
    """A system's clips: the names of its clip and stand-off parts, what
    its clip is bought as."""

    def __init__(self, prefix, vendor, pn, url=None, clip_g=8.4,
                 exact=False, rigid=False):
        self.prefix, self.vendor, self.pn, self.url = prefix, vendor, pn, url
        self.clip_g = clip_g
        # `rigid`: a hard line's, on its straight: its stand-off cut to the
        # exact length the site stands off (STEP_EXACT), not STEP's
        self.rigid = rigid
        # `exact`: the clip is the run's own size (a hose, a hard line);
        # else a millimetre over (a loom's bundles: size_for)
        self.exact = exact

    def size(self, od):
        return round(float(od), 2) if self.exact else size_for(od)

    def clip_name(self, S, hand=1):
        return f"{self.prefix} P-clip {S:g} mm{HAND[hand]}"

    def standoff_name(self, S, L, weld=True, hand=1):
        return f"{self.prefix} clip {'stand-off' if weld else 'spacer'} " \
            f"{S:g} mm x {L:g}{HAND[hand]}"


def _parts(d):
    return {p["name"] for p in d.call("list_parts")["parts"]}


def ensure_clip(d, kind, S, log=print, hand=1):
    import fs_systems as SY
    name = kind.clip_name(S, hand)
    if name not in _parts(d):
        p = clip_part(S, kind.prefix + " P-clip", hand)
        build(d, p, "aluminum_6061_t6", SY.bought(
            kind.vendor, f"{kind.pn} for {S:g} mm" if kind.exact else
            f"{kind.pn} for {S - 1} mm", None, kind.url,
            f"aluminium with a chloroprene liner, {kind.clip_g} g each",
            verified=False), kind.clip_g, log)
    return name


def ensure_standoff(d, kind, S, L, weld, log=print, hand=1):
    import fs_systems as SY
    name = kind.standoff_name(S, L, weld, hand)
    if name not in _parts(d):
        p = standoff_part(S, L, kind.prefix + (" clip stand-off" if weld
                                               else " clip spacer"), weld,
                          hand)
        build(d, p, "steel" if weld else "aluminum_6061_t6",
              SY.made("machined", "a 10 mm bar post and a cap tapped M5, "
                      "welded to the tube" if weld else
                      "a block drilled 5.5, under the clip's ear"), None, log)
        # machined: its shop works from a drawing, the made part's output
        # (left on the part, as build leaves it: the caller switches back)
        import stage_systems as SS
        SS.make_drawings(d, [{"name": name, "drawing": True}])
        d.call("set_active_part", part=name)
    return name


def ensure_stud(d, kind, S, L, log=print, hand=1):
    """The weld stud L tall with its seat for a clip of size S:
    (part, the seat frame's name)."""
    import fs_systems as SY
    import stage_systems as SS
    seat = stud_seat(S, hand)
    name = stud_part(L, (), kind.prefix)["name"]
    if name not in _parts(d):
        build(d, stud_part(L, ((S, hand),), kind.prefix),
              "aluminum_6061_t6", SY.bought(
                  "OBO Bettermann", f"4 IM 5 x 7 x {L:g} (DIN EN ISO "
                  "13918 IT, M5, AlMg3)", None, STUD["url"],
                  "capacitor-discharge welded to the sheet; diameters, "
                  "flange and lengths from the catalogue; 6061 stands in "
                  "for AlMg3", verified=True), None, log)
        return name, seat["name"]
    d.call("set_active_part", part=name)
    if not any(x.get("type") == "Frame" and x.get("name") == seat["name"]
               for x in d.call("get_state")["features"]):
        SS.add(d, {"type": "Frame", "name": seat["name"],
                   "kind": "explicit", "origin": seat["o"],
                   "z_axis": seat["z"], "x_axis": seat["x"]},
               f"{name} frame {seat['name']}")
    return name, seat["name"]


def _branch_ods(d, route):
    r = next(x for x in d.call("list_routes")["routes"]
             if route in (x["id"], x["name"]))
    return r["id"], [b.get("diameter_mm") or r.get("diameter_mm") for b in
                     r.get("branches") or [{}]]


def _fits(c, od, panel):
    """What holds candidate c: ('seat', 0) on a panel, ('block', L) an
    aluminium block under it on a panel, ('weld', L) a weld-on stand-off
    on a frame tube; None when nothing made fills its stand-off."""
    s = float(c.get("stand_off_mm") or 0.0)
    tol = 0.5 * od - 0.1
    if panel:
        if s <= 0.0:
            return ("seat", 0.0)
        L = max(2.0, STEP * round(s / STEP))
        return ("block", L) if abs(L - s) <= tol and L <= (
            MAX_BLOCK_FW if c["on"] == FIREWALL_IN else MAX_BLOCK) else None
    L = standoff_length(s)
    return ("weld", L) if s > 0.0 and abs(L - s) <= tol else None


def _holds(c, od, panels):
    """Every way candidate c can be held: what _fits says, or on a sheet
    of STUDDED the weld stud of the length that stands nearest."""
    on = c["on"]
    if on in STUDDED:
        s_ = float(c.get("stand_off_mm") or 0.0)
        L = min(STUD["lengths"], key=lambda v: abs(v - s_))
        return [("stud", L)] if abs(L - s_) <= 0.5 * od - 0.1 else []
    panel = not on.startswith(FRAME) or any(on.startswith(p) for p in panels)
    f = _fits(c, od, panel)
    return [f] if f else []


def _as_placed(c, cands):
    """The candidate clip_route takes at c's place: of the bodies under
    `on` there, the nearest that holds it (the search lists one candidate
    per body)."""
    at = np.asarray(c["at_mm"], float)
    same = [x for x in cands if np.linalg.norm(
        np.asarray(x["at_mm"], float) - at) < 1e-6]
    return min(same or [c], key=lambda x: float(x.get("offset_mm") or 0.0))


def _excluded(c, exclude):
    """Whether site c is near a point no clip goes by (a breakout), or its
    foot on a tube no clip goes on."""
    for m in exclude or []:
        if "point" in m and np.linalg.norm(np.asarray(c["at_mm"], float) -
                                           np.asarray(m["point"])) < m["r"]:
            return m["name"]
    if not exclude or not c["on"].startswith(FRAME):
        return None
    f = np.asarray(c["foot_mm"], float)
    for m in exclude:
        if "points" not in m:
            continue
        pts = np.asarray(m["points"], float)
        for a, b in zip(pts, pts[1:]):
            ab = b - a
            t = float(np.clip((f - a) @ ab / max(ab @ ab, 1e-9), 0, 1))
            if np.linalg.norm(a + t * ab - f) <= m["od"] / 2.0 + 2.0:
                return m["name"]
    return None


DENSE = 100.0    # mm: the closer search's spacing past a window
SETTLES = 8.0    # mm: what a 400 mm run shortens by through its clips as
                 # placed, against the search's (the TS side's stretch
                 # over the firewall: 415 as searched, 406.7 as solved)
SPACING_MARGIN = 0.95   # of a route's max_unsupported_mm, searched at
STEP_EXACT = 0.05  # mm: a hard line's stand-off cut to this
NEAR_JUNCTION = 60.0  # mm: no clip nearer a loom's breakout than this
ALTS = 6         # other sites a support's window offers, tried in turn
ALTS_OTHER = 4   # and the best this many on each other body among the rest
LOOM_BEND = 58.0  # mm: the loom's largest bend radius (6 x its bundle):
                  # no clip nearer a corner than the straight it needs to
                  # turn it on that (the clip and the corner kinked it)
PAST = 150.0     # how far past an empty window a site is looked for


def _alts(picks):
    """A support's sites to try, best first: the first ALTS + 1, and the
    best ALTS_OTHER on each other body among the rest (a panel's bolt may
    not reach through it: the firewall's two skins; under the pedal box's
    tray the floor closeout leaves no seat for a nut)."""
    out, at = [], set()
    for c, f in picks:      # (one per place, body and hold)
        k = (tuple(round(v) for v in c["at_mm"]), c["on"], f[0])
        if k not in at:
            at.add(k)
            out.append((c, f))
    # (a body held another way is another body's)
    seen = {(c["on"], f[0]): ALTS_OTHER for c, f in out[:ALTS + 1]}
    rest = []
    for c, f in out[ALTS + 1:]:
        k = (c["on"], f[0])
        if seen.get(k, 0) < ALTS_OTHER:
            rest.append((c, f))
            seen[k] = seen.get(k, 0) + 1
    return out[:ALTS + 1] + rest


def _past_window(d, kind, rid, S, on, keep_clear, ws, bi, ods, panels,
                 exclude, dense):
    """For a support whose window has no site a made part holds: the
    nearest candidate of a closer search (one per size, kept in `dense`)
    on its branch within PAST past the window's far end (or before its
    near end), nearest the window first."""
    if S not in dense:
        q = {"route": rid, "on": list(on), "clip": {
            "part": kind.clip_name(S), "frame": "bore", "seat": "seat",
            "bolt": "bolt"}, "max_stand_off_mm": MAX_STAND_OFF,
            "spacing_mm": DENSE}
        if keep_clear is not None:
            q["keep_clear"] = list(keep_clear)
        d.call("set_active_part", part="Car")
        dense[S] = d.request("route_clip_sites", q, timeout=1800)
    lo, hi = ws.get("window_mm", [0.0, 0.0])
    best = None
    allc = [c for w in dense[S]["supports"] for c in w.get("candidates") or []]
    for w in dense[S]["supports"]:
        for c in w.get("candidates") or []:
            c = _as_placed(c, allc)
            if c.get("branch", 0) != bi or _excluded(c, exclude):
                continue
            sc = float(c["s_mm"])
            off = sc - hi if sc > hi else (lo - sc if sc < lo else 0.0)
            if off > PAST:
                continue
            f = _holds(c, ods[bi] if bi < len(ods) else ods[0], panels)
            if f and (best is None or off < best[0]):
                best = (off, c, f[0])
    return (best[1], best[2]) if best else None


def sites(d, kind, route, on, panels, keep_clear=None, spacing=None,
          exclude=None, log=print):
    """Each support of `route` and the site chosen for it: the app's
    search (route_clip_sites) once per clip size its branches take, each
    support taking the candidates of its branch's size; the app's choice
    where a made part holds it, else its best candidate that one holds.
    Returns (rows, unsupported)."""
    rid, ods = _branch_ods(d, route)
    sizes = {bi: kind.size(od) for bi, od in enumerate(ods)}
    if spacing is None:
        # a margin under the route's own spacing: placing a clip solves the
        # run again, and a span chosen at the limit comes back a hair over
        rt = next(x for x in d.call("list_routes")["routes"]
                  if x["id"] == rid)
        lim = next((c.get("limit") for c in rt.get("checks") or []
                    if c["name"] == "clip_spacing"), None)
        spacing = SPACING_MARGIN * lim if lim else None
    answers = {}
    for S in sorted(set(sizes.values())):
        cn = ensure_clip(d, kind, S, log)
        d.call("set_active_part", part="Car")
        q = {"route": rid, "on": list(on), "clip": {
            "part": cn, "frame": "bore", "seat": "seat", "bolt": "bolt"},
            "max_stand_off_mm": MAX_STAND_OFF}
        if keep_clear is not None:
            q["keep_clear"] = list(keep_clear)
        if spacing:
            q["spacing_mm"] = float(spacing)
        answers[S] = d.request("route_clip_sites", q, timeout=1800)
    any_ = next(iter(answers.values()))
    rows, unsupported = [], []
    dense = {}
    for i, w in enumerate(any_["supports"]):
        bi = w.get("branch", 0)
        S = sizes.get(bi, kind.size(ods[0]))
        ws = answers[S]["supports"][i]
        cands = ws.get("candidates") or []
        order = ([ws["chosen"]] if ws.get("chosen") is not None else []) \
            + list(range(len(cands)))
        picks = []
        # (each place's nearest body first, then the others there: a bolt
        # may not get through the nearest, a sandwich panel's skins)
        for c in [_as_placed(cands[k], cands) for k in order] + \
                [cands[k] for k in order]:
            if _excluded(c, exclude) or any(
                    c["at_mm"] == q[0]["at_mm"] and c["on"] == q[0]["on"]
                    for q in picks):
                continue
            picks += [(c, f) for f in _holds(
                c, ods[bi] if bi < len(ods) else ods[0], panels)]
        picks = _alts(picks)
        pick = picks[0] if picks else None
        if pick is None:
            # the window is the search's, which holds a breakout at half
            # the spacing (docs/assemblies/routing.md#known-limits): a
            # site just past it may still keep clip_spacing, so look
            # there along a closer search (DENSE) before giving up
            pick = _past_window(d, kind, rid, S, on, keep_clear, ws, bi,
                                ods, panels, exclude, dense)
        if pick is None:
            unsupported.append({"support": i + 1, "branch": bi,
                                "window_mm": [round(v) for v in
                                              ws.get("window_mm", [])],
                                "candidates": len(cands)})
            continue
        rows.append({"support": i + 1, "S": S, "branch": bi,
                     "od": ods[bi] if bi < len(ods) else ods[0],
                     "site": pick[0], "hold": pick[1],
                     "alts": [{"site": c, "hold": f} for c, f in picks[1:]]})
    return rid, rows, unsupported


def place(d, kind, rid, row, keep_clear=None, log=print):
    """One clip at a chosen site: clip_route with its stand-off (welded to
    the tube) and an M5 into the stand-off's tapped cap; on a panel seated,
    or on a block, held by its clip joint and bolted through the panel,
    drilled where the clip landed, with a nut behind."""
    c, (how, L) = row["site"], row["hold"]
    S = row["S"]
    hand = row.get("hand", 1)
    cn = ensure_clip(d, kind, S, log, hand)
    q = {"route": rid, "clip": {"part": cn, "frame": "bore", "seat": "seat",
                                "bolt": "bolt"},
         "sites": [{"at_mm": c["at_mm"], "on": c["on"]}],
         "max_stand_off_mm": MAX_STAND_OFF}
    if keep_clear is not None:
        q["keep_clear"] = list(keep_clear)
    if how == "stud":
        sp, seat = ensure_stud(d, kind, S, L, log, hand)
        q["spacer"] = {"part": sp, "frame": seat}
    if how in ("weld", "block"):
        sp = ensure_standoff(d, kind, S, L, how == "weld", log, hand)
        q["spacer"] = {"part": sp, "frame": "seat"}
        if kind.rigid:
            # the clip lands at the spacer's length off the surface: a hard
            # line's on its straight only with the spacer cut to the exact
            # stand-off (clip_route's dry run measures it on the B-Rep)
            d.call("set_active_part", part="Car")
            dry = d.request("clip_route", dict(q, dry_run=True),
                            timeout=1800)
            s_ = float(dry["clips"][0]["stand_off_mm"])
            L2 = round(STEP_EXACT * round(s_ / STEP_EXACT), 2)
            lo = MIN_CAP if how == "weld" else MIN_BLOCK
            if L2 < lo:
                # (named as clip_route's refusal: the next site is tried)
                raise RuntimeError(
                    f"clip_route: the site stands {s_:.2f} mm off, under "
                    f"the {lo:g} mm a {how} is cut to at least")
            if abs(L2 - L) > 1e-9:
                L = L2
                sp = ensure_standoff(d, kind, S, L, how == "weld", log, hand)
                q["spacer"] = {"part": sp, "frame": "seat"}
    if how in ("weld", "stud"):
        q["fasten"] = {"size": "M5", "standard": "iso4762"}
    d.call("set_active_part", part="Car")
    pred = None
    if how in ("weld", "block", "stud"):
        way = spacer_way(d, c, S, hand, kind.rigid,
                         CAP_T if row.get("post") and how == "weld" and
                         L > CAP_T + 1.0 else None)
        if way:
            # (named as _meets names it: the next site is tried)
            raise RuntimeError(f"clip_route: its spacer's way to the "
                               f"clip crosses {way}")
    if how not in ("weld", "stud"):
        # the bolt through the panel, decided on its axis before the clip
        # is placed (placing one is a route solve and the car's: seconds)
        pred = predicted_bolt(c, S, hand, kind.rigid)
        ax = bolt_axis(d, *pred)
        if not bolt_order(ax):
            ro = ax["runs_on"]
            raise RuntimeError(
                f"clip_route: its bolt: past {ax['last']['occurrence']} the "
                f"axis runs on {ro['gap_mm']:.1f} mm into {ro['occurrence']}"
                f" ({ro['body']}), too near to put a screw in from behind")
    ids0 = _occ_ids(d)
    a = d.request("clip_route", q, timeout=1800)
    pc = a["clips"][0]
    # clip_route judges the clip's site, not its spacer's way there (a
    # stand-off from a tube behind the firewall crosses it): each is
    # checked against what lies about it, the clips placed before
    # included, and the step taken back when it meets one
    # (the spacer first: its foot is the one that may dip into a tube)
    ids1 = _occ_ids(d)
    mine = [x for x in (pc.get("spacer"), pc["occurrence"]) if x is not None]
    mine += sorted(ids1 - ids0 - set(mine))
    hit = _meets(d, mine, c["at_mm"], weld=how == "weld" and
                 pc.get("spacer") is not None,
                 # (the sheet a stud stands on may turn a corner beside it)
                 also=[c["on"]] if how == "stud" else [])
    if not hit and kind is HARNESS:
        # (nor the loom itself, which the bore clears by half a
        # millimetre: where it fans out beside the clip, another branch
        # may graze the band. A hose's liner grips it: its own clips do)
        own = next(x["occurrence"] for x in d.call("list_routes")["routes"]
                   if x["id"] == rid)
        if any(r.get("clash") for _, r in
               _overlaps(d, [(o, own) for o in mine])):
            hit = "its own run"
    if hit:
        d.call("set_active_part", part="Car")
        d.request("undo", {})
        raise RuntimeError(f"clip_route: its clip or spacer meets {hit}")
    out = {"route": rid, "branch": row.get("branch", 0),
           "at": [round(v, 1) for v in c["at_mm"]], "on": c["on"],
           "S": S, "hold": how,
           "stand_off_mm": round(float(c.get("stand_off_mm") or 0.0), 1),
           "occurrence": pc["occurrence"], "spacer": pc.get("spacer"),
           "mates": pc.get("mates"), "fasteners": pc.get("fasteners")}
    if how in ("weld", "stud"):
        # the stand-off is welded to its tube, the stud to its sheet: its
        # joint to the surface that, not a clip
        ms = {m["id"]: m for m in d.call("list_mates")["mates"]}
        for mid in pc.get("mates") or []:
            m = ms.get(mid)
            if m and not m.get("bolted") and pc.get("spacer") in (
                    m["a"].get("occurrence"), m["b"].get("occurrence")):
                d.request("set_mate", {"id": mid,
                                       "joint": {"kind": "weld"}})
                out["weld"] = mid
    else:
        # bolted through the panel: the ear's hole is the clip's, the
        # panel (and a block) drilled under it, a nut on the far face
        bf = bolt_frame(d, pc["occurrence"], S, hand)
        # (the prediction the site was judged on, against the clip placed)
        out["bolt_predicted_off_mm"] = round(float(np.linalg.norm(
            bf[0] - pred[0])), 2)
        ax = bolt_axis(d, bf[0], bf[1])
        if not bolt_order(ax):
            d.request("undo", {})
            raise RuntimeError("clip_route: its bolt: as placed, the axis "
                               f"runs on past {ax['last']['occurrence']}")
        for back in bolt_order(ax):
            if back.startswith("behind"):
                # the head on the panel's far face, the nut on the ear
                ids = _ids_of(d, ax["last"]["occurrence"])
                q_ = {"through": {"occurrence": ids[0],
                                  "inner_path": ids[1:],
                                  "at_mm": [float(v) for v in ax["far_mm"]],
                                  "direction": [float(-v) for v in bf[1]]}}
            else:
                q_ = {"through": {"occurrence": pc["occurrence"],
                                  "at_mm": [float(v) for v in bf[0]],
                                  "direction": [float(v) for v in bf[1]]}}
            import fs_spec as SPEC
            q_.update(SPEC.with_class({"holes": "drill",
                                       "standard": "iso4762",
                                       "size": "M5"}))
            if back != "tapped":        # (no nut: the last layer tapped)
                q_.update(nut="iso7042",
                          washer_under_nut=back.endswith("washer"))
            last = back == bolt_order(ax)[-1]
            try:
                f = d.request("fit_fastener", q_, timeout=600)
            except (Exception, SystemExit) as e:      # noqa: BLE001 - tried again
                # no bolt through there from the clip's side: the clip
                # (clip_route's one undo step) goes, and the next site is
                # tried; from behind, the clip's side is tried next
                if back.startswith("behind") and not last:
                    continue
                d.request("undo", {})
                raise RuntimeError(f"clip_route: its bolt: {e}") from e
            bolt = sorted(_occ_ids(d) - ids1)
            hit = _meets(d, bolt, c["at_mm"])
            if not hit:
                break
            d.request("undo", {})               # fit_fastener's step
            if last:
                d.request("undo", {})           # and clip_route's
                raise RuntimeError(f"clip_route: its bolt meets {hit}")
        out["fasteners"] = f.get("fasteners") or f.get("occurrence")
        out["behind"] = back
        mine += bolt
    out["hand"] = hand
    PLACED.extend((x, np.asarray(c["at_mm"], float)) for x in mine)
    log(f"   clip {cn} on {c['on']} ({how} {L:g}) at "
        f"{[round(v) for v in c['at_mm']]}")
    return out


# what a clip or its spacer may not meet (besides the clips placed): the
# bodies about the loom's, the hoses' and the brake lines' sites
AROUND = ["Frame (car)/Frame", "Cockpit (car)/Firewall insulator (FR4, "
          "driver side)", "Cockpit (car)/Firewall aluminium (TS side)",
          "Cockpit (car)/Pedal box",
          "Systems (car)/Harness/TS duct (0.5 aluminium in 1.5 FR4, front)",
          "Systems (car)/Harness/TS duct (0.5 aluminium in 1.5 FR4, front) "
          "(R)", "Bodywork (car)/Body panels/Floor closeout",
          "Cockpit (car)/Seat"]
NEAR_PLACED = 150.0   # mm: a clip placed this near is checked against
PLACED = []           # (occurrence, site) of each clip and spacer placed
_TREE = {}            # a leaf's path in Car -> its id chain (_ids_of)


def _ids_of(d, path):
    """The id chain of the leaf at `path` in Car (the root occurrence's id
    first), as fit_fastener's `through` takes it."""
    if not _TREE:
        import fs_mount as FM
        for k, lf in FM.Tree(d, "Car").leaves.items():
            _TREE[k] = [int(i) for i in lf["ids"]]
    return _TREE[path]


WELD_DIP = 1.0   # mm3: a welded stand-off's foot in its tube


def _occ_ids(d):
    """The ids of `Car`'s occurrences (the caller has `Car` active)."""
    return {o["id"] for o in d.call("list_occurrences")["occurrences"]}


ABSENT = set()         # what _listed was asked about that this car lacks


def _listed(d, pairs, **kw):
    """`interference` on every (a, b) of `pairs` in one call: [((a, b), its
    answer)] in their order, the pairs with a body this car does not hold
    left out. One name it does not know refuses the whole list, so a refused
    list's bodies are asked about one by one, once (ABSENT)."""
    pairs = [p for p in pairs if p[1] not in ABSENT]
    if not pairs:
        return []

    def ask():
        return list(zip(pairs, d.call(
            "interference", pairs=[{"a": a, "b": b} for a, b in pairs],
            **kw)["answers"]))
    try:
        return ask()
    except Exception:       # noqa: BLE001 - a body not in this car
        gone = set()
        for b in dict.fromkeys(b for _, b in pairs):
            try:
                d.call("interference", a=pairs[0][0], b=b, mode="mesh")
            except Exception:       # noqa: BLE001 - it is this one
                gone.add(b)
        if not gone or gone == {b for _, b in pairs}:
            raise                   # not a missing body
        ABSENT.update(gone)
        pairs = [p for p in pairs if p[1] not in gone]
        return ask()


def _overlaps(d, pairs):
    """[((a, b), the exact answer)] of the `pairs` the meshes do not prove
    apart: a distance on the meshes past both deflections (`tolerance_mm`)
    puts the exact distance above 0, so no overlap can be there. Asked first
    because a named exact pair measures the exact distance even when the
    meshes settle it: 0.1-0.6 s against the frame or a firewall, 6-90 ms on
    the meshes; most pairs a clip is asked about are far apart."""
    near = []
    for p, r in _listed(d, pairs, mode="mesh"):
        dist, tol = r.get("distance_mm"), r.get("tolerance_mm")
        if not (r.get("state") == "clear" and dist is not None and
                tol is not None and float(dist) > float(tol)):
            near.append(p)
    return _listed(d, near)


def _meets(d, occs, at, weld=False, also=()):
    """The first body (AROUND, `also`, or a clip placed within
    NEAR_PLACED) one of occs overlaps by more than a trace (exact), else
    None."""
    at = np.asarray(at, float)
    near = [o for o, p in PLACED if np.linalg.norm(p - at) < NEAR_PLACED]
    bodies = AROUND + [x for x in also if x not in AROUND] + near
    for (o, b), r in _overlaps(d, [(o, b) for o in occs for b in bodies]):
        v = float(r.get("volume_mm3") or 0.0)
        # (a stand-off's foot on its tube, leaning with the line: its
        # edge in the tube's wall, under the weld; stage_car_checks
        # DESIGNED holds it to the same cubic millimetre)
        dip = WELD_DIP if weld and b == FRAME and o == occs[0] else 0.01
        if r.get("clash") and v > dip:
            return f"{b} ({v:.1f} mm3)"
    return None


M5_LONGEST = 50.0   # mm: ISO 4762 M5 is made to 50: fit_fastener's stack
                    # goes on across a gap shorter than that
M5_ENGAGE = 5.0     # mm: the thread an M5 needs in a tapped last layer
M5_INSERT = 10.0    # mm: past the stack, a head and a nut's height: room to
                    # put a screw in from behind
TOUCH = 0.5         # mm: layers this near are one stack


def predicted_bolt(c, S, hand, rigid):
    """Where the bolt of a clip of size S at candidate c would bear and
    point, before it is placed: the clip's bore frame (ClipBoreFrame) maps
    its X to n x t and its Y to n (n the surface's normal toward the run, t
    the run's direction, turned square to n on a flexible run), its bore
    the reach off the surface when it seats, else on the run."""
    n = np.asarray(c["normal"], float)
    t = np.asarray(c["direction"], float)
    if not rigid:
        t = t - (t @ n) * n
    t = t / max(np.linalg.norm(t), 1e-12)
    bore = (np.asarray(c["foot_mm"], float) + n * reach(S)
            if float(c.get("stand_off_mm") or 0.0) <= 0.0
            else np.asarray(c["at_mm"], float))
    head = bore + hand * bolt_at(S) * np.cross(n, t) + (-reach(S) + CLIP_T) * n
    return head, -n


def spacer_way(d, c, S, hand, rigid, cap=None):
    """What a spacer under candidate c would pass through on its way to the
    clip, the body it stands on aside: rays from where its top would be
    back toward the surface, on its axis and near its edges (its post or
    block in the clip's frame, predicted_bolt's). clip_route judges the
    clip at the site and not the spacer, and a spacer through a duct beside
    a tube is a committed placement taken back; a ray finds most of them
    first. The exact check (_meets) still judges each placed one. With
    `cap`, a post under a cap that thick: only the post goes the whole way
    (through an opening made for it), the cap's overhang its thickness.
    Returns
    the first body crossed ("occurrence (body)"), else None."""
    st = float(c.get("stand_off_mm") or 0.0)
    if st <= 1.0 or c.get("foot_mm") is None:
        return None
    n = np.asarray(c["normal"], float)
    t = np.asarray(c["direction"], float)
    if not rigid:
        t = t - (t @ n) * n
    t = t / max(np.linalg.norm(t), 1e-12)
    y = hand * np.cross(n, t)
    top = np.asarray(c["foot_mm"], float) + n * st
    hb = bolt_at(S)
    # (the six in one call: ray_cast takes a list)
    rays = [{"origin_mm": [float(v) for v in top + du * t + dv * y],
             "direction": [float(v) for v in -n], "all": True,
             "max_mm": st - 0.3 if cap is None or
             max(abs(du), abs(dv)) < POST_R else cap}
            for du, dv in ((0.0, 0.0), (0.4 * WIDTH, 0.0),
                           (-0.4 * WIDTH, 0.0), (0.0, -0.8 * POST_R),
                           (0.0, hb), (0.0, hb + 0.8 * EAR))]
    r = d.call("ray_cast", rays=rays)
    for ry in r.get("rays") or []:
        for h in ry.get("hits") or []:
            if h.get("occurrence") != c["on"]:
                return f"{h.get('occurrence')} ({h.get('body')})"
    return None


def bolt_axis(d, head, dirn):
    """What the bolt's axis crosses from its head (the clip's ear and a
    spacer are drilled: their holes pass it), as one ray answers: the
    layers in order {occurrence, body, enter, exit}; the stack the bolt
    clamps (the first layer and every one within TOUCH of the one before),
    its far face `far_mm` and last layer; and `runs_on`, the next body past
    the stack within an M5's span, which fit_fastener's stack would take in
    across the gap (a frame tube under a tray, the seat behind the
    firewall): no joint a clip's M5 makes from its own side. `behind` says
    whether a screw goes in from the far face (the gap past the stack holds
    the stack, a head and a nut)."""
    r = d.call("ray_cast", origin_mm=[float(v) for v in head],
               direction=[float(v) for v in dirn], all=True,
               max_mm=3.0 * M5_LONGEST)
    layers, open_ = [], {}
    for h in r.get("hits") or []:
        k = (h.get("occurrence"), h.get("body"))
        if k in open_:
            lay = open_.pop(k)
            lay["exit"] = float(h["distance_mm"])
            layers.append(lay)
        else:
            open_[k] = {"occurrence": k[0], "body": k[1],
                        "enter": float(h["distance_mm"])}
    layers.sort(key=lambda x: x["enter"])
    out = {"layers": layers, "runs_on": None, "behind": False,
           "last": None, "far_mm": None, "thick_mm": 0.0}
    if not layers:
        return out
    stack = [layers[0]]
    for lay in layers[1:]:
        if lay["enter"] - stack[-1]["exit"] <= TOUCH:
            stack.append(lay)
        else:
            gap = lay["enter"] - stack[-1]["exit"]
            if gap <= M5_LONGEST:
                out["runs_on"] = {"occurrence": lay["occurrence"],
                                  "body": lay["body"], "gap_mm": gap}
            out["behind"] = gap >= stack[-1]["exit"] + M5_INSERT
            break
    else:
        out["behind"] = True
    end = stack[-1]
    out["last"] = end
    out["thick_mm"] = end["exit"] - end["enter"]
    out["far_mm"] = np.asarray(head, float) + np.asarray(dirn, float) * \
        end["exit"]
    return out


def bolt_order(ax):
    """The bolts tried, from the axis (bolt_axis): from the clip's side a
    nut with its washer, the nut alone, the last layer tapped (only one an
    M5's thread fits); where the axis runs on past the stack, from behind
    (the head on the stack's far face, the nut on the ear) or nothing."""
    if ax["runs_on"]:
        return ("behind washer", "behind nut") if ax["behind"] else ()
    return ("washer", "nut") + (
        ("tapped",) if ax["thick_mm"] >= M5_ENGAGE else ())


def bolt_frame(d, occ, S, hand=1):
    """Where the bolt's head bears on the ear of the clip occurrence `occ`
    (size S) as placed, and the bolt's direction: the clip part's bolt
    frame, (bolt_at, -reach + band, 0) along its -Y, by the occurrence's
    pose."""
    o = next(x for x in d.call("list_occurrences")["occurrences"]
             if x["id"] == occ)
    qx, qy, qz, qw = o["transform"]["orientation"]
    R = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
         2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
         2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
         1 - 2 * (qx * qx + qy * qy)]])
    p = np.asarray(o["transform"]["position"], float)
    head = p + R @ np.array([hand * bolt_at(S), -reach(S) + CLIP_T, 0.0])
    return head, R @ np.array([0.0, -1.0, 0.0])


# --- the car's routes -----------------------------------------------------
HARNESS = Kind("Harness", "HellermannTyton", "ALU series P-clip",
               "https://www.hellermanntyton.co.uk/products/alu13c/211-15130")
COOLANT = Kind("Coolant hose", "HellermannTyton", "ALU series P-clip",
               "https://www.hellermanntyton.co.uk/products/alu13c/211-15130",
               clip_g=12.0, exact=True)
BRAKE = Kind("Brake line", "Automec", "brake pipe P-clip, rubber lined, M5 "
             "ear", clip_g=4.5, exact=True, rigid=True)
FIREWALL_TS = "Cockpit (car)/Firewall aluminium (TS side)"
PEDAL_BOX = "Cockpit (car)/Pedal box"
SHROUD = "Systems (car)/Cooling"
FIREWALL_IN = "Cockpit (car)/Firewall insulator (FR4, driver side)"
SHIELD_R = "Systems (car)/Cooling/Coolant shield (R)"
# the sheets a clip's stand-off is a weld stud on: the coolant shield's
# 1 mm, behind which is the radiator's fan. Metal to metal, so the clip is
# grounded through the shield (EV 3.1.4 beside the phase cables), which an
# adhesive-bonded stand-off is not
STUDDED = (SHIELD_R,)


def _node_spec(n):
    import stage_systems as SS
    return SS._node_spec(n)


NEAR_SITE = 40.0  # mm: how far from a hose's named site its clip may go


def _toward_motor(d, rid, at, got, to_motor):
    """How far along the run `got` lies from `at` toward the motor's end
    (the route's last stop for a hose to the motor, its first for one
    from it): the length the tail loses with its clip there."""
    rt = next(x for x in d.call("list_routes")["routes"] if x["id"] == rid)
    stops = [n for n in rt["nodes"] if n["kind"] == "stop"]
    m = np.asarray((stops[-1] if to_motor else stops[0])["at_mm"], float)
    return float(np.linalg.norm(at - m) - np.linalg.norm(got - m))


@contextlib.contextmanager
def _trying(d):
    """A call tried where another may follow: a refusal here is the
    receipt's row (out["errors"] when nothing holds), not the stage's
    failure, so the stage's observer is off for it."""
    c = getattr(d, "_remote", d)
    prev = getattr(c, "observer", None)
    c.observer = lambda *a, **k: None
    try:
        yield
    finally:
        c.observer = prev


def place_routes(d, D, log=print):
    """Every clip of the loom, the brake lines and the motor hoses, where
    the app finds them (sites, place), and each motor hose's tail cut to
    its length from its last clip (a span stating it). Returns the
    receipt: each clip, each support no made part holds, each route's
    checks after."""
    out = {"clips": [], "unsupported": [], "held_by_neighbours": [],
           "errors": [], "routes": {}}
    ex = (D.get("no_clip_members") or []) + (D.get("no_clip_points") or [])
    PLACED.clear()
    _TREE.clear()

    def spacing_fails(rn):
        rt = next(x for x in d.call("list_routes")["routes"]
                  if x["name"] == rn)
        return next((c for c in rt.get("checks") or []
                     if c["name"] == "clip_spacing" and
                     c["status"] != "pass"), None)

    def excl(rn, corners=True):
        # no clip by a loom's breakout (a junction): held there, it pins
        # where the branches part and each one kinks into it; nor by a
        # corner's via point (the clip and the corner kinked the run
        # between them)
        rt = next(x for x in d.call("list_routes")["routes"]
                  if x["name"] == rn)
        if rt["kind"] == "rigid":
            return ex
        at = {n["id"]: np.asarray(n["at_mm"], float) for n in rt["nodes"]}
        nb = {}
        for sg in rt.get("segments") or []:
            nb.setdefault(sg["from"], []).append(sg["to"])
            nb.setdefault(sg["to"], []).append(sg["from"])
        out = list(ex)
        for n in rt["nodes"]:
            if n["kind"] != "via":
                continue
            if str(n.get("name", "")).endswith("junction"):
                out.append({"name": n["name"], "point": n["at_mm"],
                            "r": NEAR_JUNCTION})
                continue
            # a corner's reach: the clip's half width and the straight the
            # run needs to turn the corner on the loom's largest bend
            ns = nb.get(n["id"], [])
            if not corners or len(ns) != 2:
                continue
            u = at[n["id"]] - at[ns[0]]
            v = at[ns[1]] - at[n["id"]]
            cosa = float(u @ v / max(np.linalg.norm(u) *
                                      np.linalg.norm(v), 1e-9))
            th = math.acos(max(-1.0, min(1.0, cosa)))
            out.append({"name": n.get("name") or "via", "point": n["at_mm"],
                        "r": WIDTH / 2.0 + LOOM_BEND * math.tan(th / 2.0)})
        return out

    def run(kind, rn, on, panels=(), spacing=None, again=True):
        try:
            rid, rows, uns = sites(d, kind, rn, on, list(panels),
                                   spacing=spacing, exclude=excl(rn),
                                   log=log)
        except (Exception, SystemExit) as e:      # noqa: BLE001 - the receipt's row
            out["errors"].append({"route": rn, "error": str(e)[:400]})
            log(f"   clip sites {rn}: {str(e)[:300]}")
            return
        for u in uns:
            out["unsupported"].append(dict(u, route=rn))
        near_breakouts(rn, rows, uns, lambda: sites(
            d, kind, rn, on, list(panels), spacing=spacing,
            exclude=excl(rn, corners=False), log=log)[1])
        for row in rows:
            tried = place_any(kind, rid, rn, row)
            if tried is not None:
                refused(rn, {"support": row["support"],
                             "on": row["site"]["on"]}, tried)
        if again:
            repair(kind, rn, on, panels)
        settle(rn)

    def near_breakouts(rn, rows, uns, by_corners):
        """A branch between two breakouts that holds no clip is bridged by
        its neighbours: the search's windows do not know it (each reaches
        half the spacing from its breakout; the branch's own length on top
        is too much). Each pair of supports across it takes the first two
        of their sites that keep the spacing over the three together; where
        none do, with the sites by a corner's via too (`by_corners` asks
        for them: as repair's, a clip by a corner beats none)."""
        rt = next(x for x in d.call("list_routes")["routes"]
                  if x["name"] == rn)
        lim = next((float(c["limit"]) for c in rt.get("checks") or []
                    if c["name"] == "clip_spacing"), None)
        brs = rt.get("branches") or []
        if lim is None or not brs:
            return
        ends = [(b["nodes"][0], b["nodes"][-1]) for b in brs]

        def out_to(opt, bi, j):      # along the branch, breakout to site
            s = float(opt["site"]["s_mm"])
            return s if ends[bi][0] == j else brs[bi]["length_mm"] - s

        def options(row):
            return [{"site": row["site"], "hold": row["hold"]}] + row["alts"]

        def fitting(o1, b1, j1, o2, b2, j2, spare):
            """The two supports' sites (as indices) that keep the spacing
            across the branch `spare` long: on each support's own body
            before another (what else is in reach may have the firewall
            between it and the loom), then with the search's margin. Where
            none do, the nearest two on their own bodies if within
            SETTLES: the run is solved again through the clips it gets and
            comes out that much straighter (spacing_fails reads it)."""
            def other(o, i):
                return o[i]["site"]["on"] != o[0]["site"]["on"]
            best = None
            for i, k in itertools.product(range(len(o1)), range(len(o2))):
                run_ = out_to(o1[i], b1, j1) + out_to(o2[k], b2, j2) + spare
                if run_ <= lim:
                    key = (other(o1, i) + other(o2, k),
                           run_ > SPACING_MARGIN * lim, i + k, i)
                    best = min(best or (key, (i, k)), (key, (i, k)))
            if best:
                return best[1]
            own = [(out_to(o1[i], b1, j1) + out_to(o2[k], b2, j2) + spare,
                    (i, k)) for i in range(len(o1)) for k in range(len(o2))
                   if not other(o1, i) and not other(o2, k)]
            return min(own)[1] if own and min(own)[0] <= lim + SETTLES \
                else None
        more = None

        for u in uns:
            b = u["branch"]
            if any(sum(j in e for e in ends) < 2 for j in ends[b]):
                continue        # (one end a connector: nothing past it)
            # each end's supports: the nearest on each other branch there
            near = []
            for j in ends[b]:
                by = {}
                for row in rows:
                    bi = row["branch"]
                    if bi == b or j not in ends[bi]:
                        continue
                    at = out_to(options(row)[0], bi, j)
                    if bi not in by or at < by[bi][0]:
                        by[bi] = (at, row)
                near.append([(j, r) for _, r in by.values()])
            for (j1, r1), (j2, r2) in itertools.product(*near):
                o1, o2 = options(r1), options(r2)
                args = (r1["branch"], j1, r2["branch"], j2,
                        brs[b]["length_mm"])
                got = fitting(o1, *args[:2], o2, *args[2:])
                if got is None:
                    if more is None:
                        more = {r["support"]: options(r)
                                for r in by_corners()}
                    o1 += more.get(r1["support"], [])
                    o2 += more.get(r2["support"], [])
                    got = fitting(o1, *args[:2], o2, *args[2:])
                if got is None:
                    continue
                left = lim - brs[b]["length_mm"]
                at1 = out_to(o1[got[0]], r1["branch"], j1)
                at2 = out_to(o2[got[1]], r2["branch"], j2)
                # (what is tried next keeps the spacing too, where it can)
                for row, o, i, j, room in ((r1, o1, got[0], j1, left - at2),
                                           (r2, o2, got[1], j2, left - at1)):
                    rest = sorted(o[:i] + o[i + 1:], key=lambda x: (
                        out_to(x, row["branch"], j) > room,
                        x["site"]["on"] != o[i]["site"]["on"]))
                    row.update(o[i], alts=rest)

    def settle(rn):
        """The supports the first search found no site for, read again once
        every clip stands. Its windows hold each breakout at half the
        spacing either side (docs/assemblies/routing.md#clip-sites), closer
        than the route asks, and a stretch's own clip may since stand in
        one. Where the route's clip_spacing passes (its longest run between
        holds, through the breakouts, within the limit) a window whose
        branch holds a clip now is held, and one without is held by its
        neighbours; where it fails each stays unsupported."""
        if spacing_fails(rn):
            return
        held = {c.get("branch") for c in out["clips"] if c["route"] == rn}
        mine = [u for u in out["unsupported"]
                if u["route"] == rn and "window_mm" in u]
        out["held_by_neighbours"] += [u for u in mine
                                      if u["branch"] not in held]
        out["unsupported"][:] = [u for u in out["unsupported"]
                                 if u not in mine]

    def refused(rn, where, tried):
        """A support whose every site clip_route (or its bolt, or what its
        spacer met) refused: no made part holds it there, as a window no
        surface holds -- the route's clip_spacing says what that leaves.
        Anything else went wrong: an error."""
        row = dict(where, route=rn, tried=tried)
        if tried and all(t.startswith("clip_route") for t in tried):
            out["unsupported"].append(row)
        else:
            out["errors"].append(dict(row, error=tried))

    def place_any(kind, rid, rn, row):
        """The support's site, else the next its window holds (clip_route
        judges each again, and a bolt may find no way in), each with its
        ear either side of the run (a stand-off's cap may meet what lies
        beside it on one side). None when one is placed, else what each
        try was refused."""
        tried = []
        for alt in [dict(a, hand=h) for a in [{}] + row.get("alts", [])
                    for h in (1, -1)]:
            try:
                with _trying(d):
                    o = place(d, kind, rid, dict(row, **alt), log=log)
                out["clips"].append(dict(o, route=rn, tried=tried))
                return None
            except (Exception, SystemExit) as e:      # noqa: BLE001 - the receipt's row
                tried.append(str(e)[:300])
                log(f"   clip {rn} support {row['support']}: "
                    f"{str(e)[:300]}")
                if not str(e).startswith("clip_route"):
                    break       # placed, then refused: not again
        return tried

    def repair(kind, rn, on, panels):
        """A stretch still over the spacing (a support whose window held no
        site, its fallback further on; a via dropped by a clip): a clip on
        the stretch itself, the closer search's candidate on the branches
        it runs along that splits it most evenly."""
        for _ in range(6):
            sf = spacing_fails(rn)
            if not sf:
                return
            ends = [int(x) for x in re.findall(r"\(node (\d+)\)",
                                                sf.get("note", ""))][:2]
            log(f"   {rn}: clip_spacing {sf.get('value', 0):.0f} mm "
                f"between nodes {ends}: a clip on that stretch")
            rt = next(x for x in d.call("list_routes")["routes"]
                      if x["name"] == rn)
            at = {n["id"]: np.asarray(n["at_mm"], float) for n in rt["nodes"]}
            if len(ends) < 2 or not all(e in at for e in ends):
                return
            A, B = at[ends[0]], at[ends[1]]
            brs = [i for i, b in enumerate(rt.get("branches") or [{}])
                   if not b.get("nodes") or ends[0] in b["nodes"] or
                   ends[1] in b["nodes"]]
            lim = 0.95 * float(sf["limit"])
            # (a clip is owed here: one by a corner beats none)
            exr = excl(rn, corners=False)
            best = []
            ods = _branch_ods(d, rn)[1]
            for S in sorted({kind.size(ods[i]) for i in brs}):
                cn = ensure_clip(d, kind, S, log)
                d.call("set_active_part", part="Car")
                a = d.request("route_clip_sites", {
                    "route": rt["id"], "on": list(on), "clip": {
                        "part": cn, "frame": "bore", "seat": "seat",
                        "bolt": "bolt"}, "max_stand_off_mm": MAX_STAND_OFF,
                    "spacing_mm": DENSE}, timeout=1800)
                allc = [c for w in a["supports"]
                        for c in w.get("candidates") or []]
                for c in allc:          # (each body at a place: _alts)
                    bi = c.get("branch", 0)
                    # (each branch in its own size's search only)
                    if bi not in brs or _excluded(c, exr) or \
                            kind.size(ods[bi]) != S:
                        continue
                    P = np.asarray(c["at_mm"], float)
                    da, db = np.linalg.norm(P - A), np.linalg.norm(P - B)
                    if max(da, db) > lim:
                        continue
                    best += [(abs(da - db), c, f) for f in
                             _holds(c, ods[bi], panels)]
            best.sort(key=lambda x: (round(x[0]),
                                     float(x[1].get("offset_mm") or 0.0)))
            if not best:
                out["unsupported"].append({"route": rn, "stretch": ends,
                                           "value": sf.get("value")})
                return
            alts = [{"site": c, "hold": f, "branch": c.get("branch", 0),
                     "S": kind.size(ods[c.get("branch", 0)]),
                     "od": ods[c.get("branch", 0)]}
                    for c, f in _alts([(x[1], x[2]) for x in best])]
            row = dict(alts[0], support=f"stretch {ends}", alts=alts[1:])
            tried = place_any(kind, rt["id"], rn, row)
            if tried is not None:
                refused(rn, {"stretch": ends}, tried)
                return

    # the motor hoses: their clips at the sites plumbing() names (judged
    # again by the app), then the tail from the one nearest the motor cut
    # to its length
    M = np.diag([1.0, -1.0, 1.0])
    shift = {}
    for r in D["routes"]:
        if not r.get("tail"):
            continue
        for right in (False, True):
            rn = r["name"] + (" (R)" if right else "")
            rid, ods = _branch_ods(d, rn)
            S = COOLANT.size(ods[0])
            cn = ensure_clip(d, COOLANT, S, log)
            # one search along the hose at a close spacing, on the shroud
            # for the sites there and on the frame for the rest: every
            # place a clip could hold it, of which the one at each named
            # site
            d.call("set_active_part", part="Car")
            cands = {}
            for where in {cs["on"] for cs in r["clip_sites"]}:
                try:
                    a = d.request("route_clip_sites", {
                        "route": rid,
                        "on": [SHROUD if where == "shroud" else FRAME],
                        "clip": {"part": cn, "frame": "bore",
                                 "seat": "seat", "bolt": "bolt"},
                        "max_stand_off_mm": MAX_STAND_OFF,
                        "spacing_mm": 20.0}, timeout=1800)
                except (Exception, SystemExit) as e:      # noqa: BLE001 - the receipt
                    out["errors"].append({"route": rn, "error": str(e)[:400]})
                    log(f"   clip sites {rn}: {str(e)[:300]}")
                    continue
                cands[where] = [c for w in a["supports"]
                                for c in w.get("candidates") or []]
            for cs in r["clip_sites"]:
                if cs["on"] not in cands:
                    continue
                at = np.asarray(cs["at"], float)
                if right:
                    at = M @ at
                try:
                    near = sorted((float(np.linalg.norm(
                        np.asarray(c["at_mm"]) - at)), k)
                        for k, c in enumerate(cands[cs["on"]]))
                    best = near[0] if near else None
                    if cs["on"] != "shroud":
                        # the nearest whose spacer has a way to the tube
                        # (one over the rail may have the TS cover or a
                        # joint's fork under it)
                        best = next((b for b in near if b[0] <= NEAR_SITE and
                                     any(spacer_way(
                                         d, cands[cs["on"]][b[1]], S, h,
                                         COOLANT.rigid,
                                         CAP_T if cs.get("ear") else None)
                                         is None for h in (1, -1))), best)
                    if best is None or best[0] > NEAR_SITE:
                        raise RuntimeError(
                            f"no site within {NEAR_SITE:g} mm of "
                            f"{at.round(1)} (nearest "
                            f"{best and round(best[0], 1)})")
                    c = cands[cs["on"]][best[1]]
                    # within a clip's width: at the named site itself;
                    # further, where the app holds it, the tail cut that
                    # much shorter or longer from there
                    sh = _toward_motor(d, rid, at,
                                       np.asarray(c["at_mm"], float),
                                       r["tail"]["to_motor"])
                    f = _fits(c, ods[0], cs["on"] == "shroud")
                    if f is None:
                        raise RuntimeError(f"its stand-off "
                                         f"{c['stand_off_mm']:.1f} mm is "
                                         "not one a made part fills")
                    row = {"support": 0, "S": S, "branch": 0, "od": ods[0],
                           "site": c, "hold": f}
                    if cs.get("ear"):
                        # the side of the hose its ear and cap go to, said
                        # with the site (the other way on the car's right)
                        ear = np.asarray(cs["ear"], float)
                        side = float(np.cross(c["normal"], c["direction"])
                                     @ (M @ ear if right else ear))
                        row.update(hand=1 if side > 0 else -1, post=True)
                    # within a clip's width: at the named site itself, if
                    # the app holds it there; else where it found it, the
                    # tail cut that much shorter or longer from there
                    o = None
                    # (on the shroud's flat wall every place is alike: the
                    # app judges the named one)
                    if best[0] <= WIDTH or cs["on"] == "shroud":
                        try:
                            with _trying(d):
                                o = place(d, COOLANT, rid, dict(
                                    row, site=dict(c, at_mm=at.tolist())),
                                    log=log)
                        except (Exception, SystemExit) as e:      # noqa: BLE001
                            log(f"   clip {rn} at the site: {str(e)[:200]}")
                    if o is None:
                        o = place(d, COOLANT, rid, row, log=log)
                        if np.linalg.norm(np.asarray(cs["at"], float) -
                                          r["tail"]["anchor"]) < 1.0:
                            shift[rn] = sh
                    out["clips"].append(dict(o, route=rn))
                except (Exception, SystemExit) as e:      # noqa: BLE001 - the receipt
                    out["errors"].append({"route": rn, "at": at.tolist(),
                                          "error": str(e)[:400]})
                    log(f"   clip {rn} at {at.round(0)}: {str(e)[:300]}")
            # the vias at the sites go: the clips hold the run there now
            rt = next(x for x in d.call("list_routes")["routes"]
                      if x["id"] == rid)
            keep = [n for n in rt["nodes"] if not (
                n["kind"] == "via" and
                str(n.get("name", "")).startswith("clip site"))]
            if len(keep) < len(rt["nodes"]):
                try:
                    d.request("set_route", {"route": rid, "nodes": [
                        _node_spec(n) for n in keep]}, timeout=600)
                except (Exception, SystemExit) as e:      # noqa: BLE001
                    out["errors"].append({"route": rn, "error": str(e)[:400]})
                    log(f"   vias {rn}: {str(e)[:300]}")
            # the tail: from the stop nearest the anchor to the motor's end
            rt = next(x for x in d.call("list_routes")["routes"]
                      if x["id"] == rid)
            A = np.asarray(r["tail"]["anchor"], float)
            if right:
                A = M @ A
            stops = [n for n in rt["nodes"] if n["kind"] == "stop"]
            if len(stops) < 3:
                out["errors"].append({"route": rn, "error": "no clip to "
                                      "cut the tail from"})
                continue
            anchor = min(stops[1:-1], key=lambda n: np.linalg.norm(
                np.asarray(n["at_mm"]) - A))
            end = stops[-1] if r["tail"]["to_motor"] else stops[0]
            span = {"from": anchor["id"], "to": end["id"],
                    "length_mm": r["tail"]["length_mm"] - shift.get(rn, 0.0)}
            if shift.get(rn):
                out.setdefault("tail_shift_mm", {})[rn] = round(shift[rn], 1)
            if not r["tail"]["to_motor"]:
                span["from"], span["to"] = end["id"], anchor["id"]
            try:
                d.request("set_route", {
                    "route": rid, "spans": [span],
                    "clearance_mm": r["tail"]["clearance_mm"]}, timeout=600)
            except (Exception, SystemExit) as e:      # noqa: BLE001
                out["errors"].append({"route": rn, "tail": span,
                                      "error": str(e)[:400]})
                log(f"   tail {rn}: {str(e)[:300]}")
    # the brake lines: on the frame's tubes, the pedal box's tray and the
    # firewall's TS face
    for r in D["routes"]:
        if r["name"].startswith("Brake line ") and "upright" not in \
                r["name"]:
            run(BRAKE, r["name"], [FRAME, PEDAL_BOX, FIREWALL_TS])
    # the loom: on the frame's tubes, the firewall's faces, the pedal box
    # and the coolant shield
    run(HARNESS, "LV harness", [FRAME, FIREWALL_TS, PEDAL_BOX, FIREWALL_IN,
                                SHIELD_R])
    run(HARNESS, "LV harness (TS side)", [FRAME, FIREWALL_TS])
    out["routes"] = route_checks(d, D)
    named_apart(d, out)
    return out


def named_apart(d, out):
    """Every clip and stand-off placed under its own name: clip_route names
    each clip of a part "<part> 1", so a check that asks by name (EV
    3.1.4's 100 mm, stage_systems.ground_proximity) would be refused, or
    would read the first of them only."""
    d.call("set_active_part", part="Car")
    taken = {}
    for o in d.call("list_occurrences")["occurrences"]:
        taken.setdefault(o["name"], []).append(o["id"])
    mine = {x for c in out["clips"] for x in (c["occurrence"], c["spacer"])
            if x is not None}
    for name, ids in list(taken.items()):
        base, n = re.sub(r" \d+$", "", name), 1
        for i in [x for x in ids[1:] if x in mine]:
            while f"{base} {n}" in taken:
                n += 1
            taken[f"{base} {n}"] = [i]
            d.request("rename_occurrence", {"id": i, "name": f"{base} {n}"})


def route_checks(d, D):
    """The checks of each clipped route as the car stands (the stage reads
    them again at its end: a later step moves what a route ends on)."""
    out = {}
    d.call("set_active_part", part="Car")
    names = {r["name"] for r in D["routes"] if r.get("tail") or
             r["name"].startswith("Brake line ")} | {
                 "LV harness", "LV harness (TS side)"}
    rank = {"pass": 0, "unchecked": 1, "fail": 2}
    for rt in d.call("list_routes")["routes"]:
        if rt["name"].replace(" (R)", "") not in names:
            continue
        row = {}
        for c in rt.get("checks") or []:
            if c["name"] not in ("clip_spacing", "clearance", "bend_radius",
                                 "does_not_reach", "clip_off_straight"):
                continue
            # (a check per branch or clip: the worst of them)
            st = c["status"]
            if rank.get(st, 2) >= rank.get(row.get(c["name"]), -1):
                row[c["name"]] = st
        out[rt["name"]] = row
    return out
