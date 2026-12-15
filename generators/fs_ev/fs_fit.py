# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A bolted joint through `fit_fastener`: the screw, its washers and nut
derived from the hole, and the parts it clamps MATED to each other where
they stand (docs/assemblies/README.md#fasteners), so a part that is bolted
follows what it is bolted to.

The generator states a joint as it always has -- the point the head bears
on, the axis out of the hole, the size, the grip -- and `bolt` finds the
hole's rim there: the leaf of the active assembly whose bounds hold the
head, and the circular edge of its part centred on the head in the plane
across the axis (query_geometry, in the part's own frame). The fit is tried
dry first; it is placed only when it agrees with the grip the generator
designed (the stack it measures is the one the generator meant). Anything
else -- no named rim there, a refusal, a stack that reaches out of the
active assembly's document (a bracket bolted to the frame, which another
document places) -- falls back to the screw placed where the generator
puts it (`add_fastener`), as before, and is recorded in `LOG` with why.
"""
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_tree as TR              # noqa: E402
import fs_spec as S               # noqa: E402

GRIP_TOL_MM = 0.5        # the fit's grip against the designed one
# the rim's axis against the designed one: a fit seats its washer and nut
# square to the RIM, so a hole tilted 2 deg off the joint's axis put the
# washer 0.3 mm3 into the tab behind it (a clash); a hole that far off is
# placed as stated instead
AXIS_TOL_DEG = 0.5

# every joint, in order: {asm, size, std, fit: bool, why?, mates, grip}
LOG = []


def summary():
    """What `LOG` says: how many joints went through fit_fastener, how many
    mates they made, and every fallback with its reason (grouped)."""
    fitted = [e for e in LOG if e["fit"]]
    why = {}
    for e in LOG:
        if not e["fit"]:
            why.setdefault(e["why"], []).append(e)
    return {"joints": len(LOG), "fitted": len(fitted),
            "by_pattern": sum(1 for e in fitted if e.get("pattern")),
            "mates": sum(e.get("mates", 0) for e in fitted),
            "fallbacks": len(LOG) - len(fitted),
            "fallback_reasons": {k: {"count": len(v),
                                     "assemblies": sorted(set(
                                         e["asm"] for e in v)),
                                     "joints": [_where(e) for e in v]}
                                 for k, v in sorted(why.items(),
                                                    key=lambda kv:
                                                    -len(kv[1]))}}


def _where(e):
    """One fallback joint, for the receipt: what it is and where its head
    bears (the active assembly's frame, mm)."""
    at = ",".join(f"{v:.1f}" for v in e["head"])
    s = f"{e.get('label') or e['size']} in {e['asm']} at ({at})"
    return s + (f": {e['detail']}" if e.get("detail") else "")


def plates_mm(summary):
    """The parts and gaps a fit's stack crosses, less its own washers and
    nut: its `summary` ("M6x14 — grip 13.57: Plate 2, Tab 3.97, washer
    1.6, nut 6; the axis carries on ...") summed without those. The grip
    the generator designs is that, head face to nut face. A part's name
    may hold ", " in its brackets ("Radiator fan (San Ace 140, 24 V)
    4.5"), and a part the joint ends inside reads "Block 12 (of 20)"."""
    body = summary.split(": ", 1)[-1].split(";")[0]
    items, depth, cur = [], 0, ""
    for ch in body:
        depth += {"(": 1, ")": -1}.get(ch, 0)
        cur += ch
        if depth == 0 and cur.endswith(", "):
            items.append(cur[:-2])
            cur = ""
    items.append(cur)
    total = 0.0
    for item in items:
        item = re.sub(r" \(of [0-9.]+\)$", "", item.strip())
        name, _, num = item.rpartition(" ")
        if name in ("washer", "nut"):
            continue
        try:
            total += float(num)
        except ValueError:
            pass
    return total


def _corners(lo, hi):
    return np.array([[x, y, z] for x in (lo[0], hi[0])
                     for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


class _Seats:
    """The leaves of one assembly a head can bear on: id chain, part, world
    rotation R and position p, world bounds. Hardware is no seat."""

    def __init__(self):
        self.asm = None
        self.leaves = []

    def load(self, d, asm):
        ids = d.call("list_parts")["parts"]
        by_id = {p["id"]: p["name"] for p in ids}
        kinds = {p["name"]: p["type"] for p in ids}
        self.asm, self.leaves = asm, []
        self._walk(d, asm, by_id, kinds, np.eye(3), np.zeros(3), (), ())
        d.call("set_active_part", part=asm)

    def _walk(self, d, asm, by_id, kinds, R0, p0, ids, names):
        d.call("set_active_part", part=asm)
        occ = d.call("list_occurrences", bounds=True)["occurrences"]
        for o in occ:
            if not o.get("visible", True):
                continue
            name = by_id[o["part_id"]]
            tr = o["transform"]
            R = R0 @ TR.quat_R(tr["orientation"])
            if tr.get("mirror") or o.get("mirrored"):
                R = R @ np.diag([1.0, -1.0, 1.0])
            p = R0 @ np.array(tr["position"], float) + p0
            if kinds.get(name) == "assembly":
                self._walk(d, name, by_id, kinds, R, p, ids + (o["id"],),
                           names + (o["name"],))
                continue
            if name.startswith(("ISO ", "ASME ")) or "bbox_min" not in o:
                continue
            c = _corners(o["bbox_min"], o["bbox_max"])
            w = (R0 @ c.T).T + p0     # its listing's frame -> the top's
            self.leaves.append({"ids": ids + (o["id"],),
                                "names": names + (o["name"],),
                                "part": name, "R": R, "p": p,
                                "lo": w.min(0), "hi": w.max(0)})


_SEATS = _Seats()


def _active(d):
    r = d.call("list_parts")
    by_id = {p["id"]: p["name"] for p in r["parts"]}
    return by_id.get(r.get("active_id"))


def _nominal_mm(size):
    """Nominal shank diameter (mm) for metric ('M6') or inch ('1/4-20', '#10-24')."""
    if size.startswith("M"):
        return float(size[1:])
    nom = size.split("-", 1)[0]
    if nom.startswith("#"):
        return (0.060 + 0.013 * int(nom[1:])) * 25.4
    if "/" in nom:
        a, b = nom.split("/", 1)
        return float(a) / float(b) * 25.4
    return float(nom) * 25.4


def find_rim(d, asm, head, out, size, far=False):
    """The rim the head bears on: {feature_id, element, occurrence,
    inner_path?} or (None, why). The rim nearest the head over every leaf
    there (a P-clip's ear and the tab under it both hold the head's
    point: the ear's rim is the one at the head). `far`: the rim at the
    far face of the stack instead (`head` is then that point), on the
    part the joint ends in -- the one on the head's side of it."""
    head = np.asarray(head, float)
    out = np.asarray(out, float) / np.linalg.norm(out)
    dia = _nominal_mm(size)
    win = (-0.5, 0.5) if far else (-1.5, 0.5)
    for attempt in (0, 1):
        if _SEATS.asm != asm or attempt == 1:
            _SEATS.load(d, asm)
        found = []
        for lf in _SEATS.leaves:
            if np.any(head < lf["lo"] - 1.0) or np.any(head > lf["hi"] + 1.0):
                continue
            if far and max(float((c - head) @ out) for c in
                           _corners(lf["lo"], lf["hi"])) <= 0.5:
                continue            # a part wholly past the joint's end
            q = lf["R"].T @ (head - lf["p"])
            ax = lf["R"].T @ out
            r = d.call("query_geometry", part=lf["part"], element_type="edge",
                       geometry_type="circle",
                       axis=[float(v) for v in ax],
                       angle_tol_deg=AXIS_TOL_DEG,
                       near_point=[float(v) for v in q],
                       max_distance=0.8 * dia + 1.0, max_results=50)
            for m in r.get("matches", []):
                v = np.array(m["midpoint"]) - q
                rad = m.get("radius", 0.0)
                along = float(v @ ax)
                # centred on the head's axis, a clearance for this size (not
                # the bolt's own shank), at the head or just under it: the
                # rim nearest the head (a sheet's far rim is deeper)
                radial = v - along * ax
                if abs(np.linalg.norm(radial) - rad) > 0.3 or \
                        not win[0] <= along <= win[1] or \
                        not 0.5 * dia <= rad <= 0.75 * dia:
                    continue
                found.append((abs(along), lf, m))
        found.sort(key=lambda f: f[0])
        unnamed = False
        for _, lf, m in found:
            if not m.get("element"):
                unnamed = True
                continue
            rim = {"feature_id": m["created_by"],
                   "element": m["element"], "occurrence": lf["ids"][0]}
            if len(lf["ids"]) > 1:
                rim["inner_path"] = list(lf["ids"][1:])
            return rim, None
        if unnamed:
            return None, "the rim there has no stable name"
    return None, ("no hole rim at the joint's far end" if far
                  else "no hole rim at the head")


def bolt(d, head, out, size, grip, std, nut_std=None, washer_under_nut=False,
         name=None, fallback=None, label=None):
    """A bolted joint in the ACTIVE assembly: the head bearing at `head`
    (world, the active assembly's frame), the shank going along -out
    through `grip` mm of parts (0: into a thread or insert, no nut), `nut_std`
    the nut (None: none) with an ISO 7089 washer under it when
    `washer_under_nut`. Through fit_fastener when the hole is there and the
    fit agrees with the grip; otherwise `fallback()` (the add_fastener
    calls the joint was placed by before), and LOG says why. Returns the
    fit's answer, or whatever `fallback` returned. `label` names the
    joint in the receipt (else `name`, else its size)."""
    asm = _active(d)
    entry = {"asm": asm, "size": size, "std": std, "grip": float(grip),
             "head": [float(v) for v in head], "label": label or name}
    LOG.append(entry)

    def fall(why):
        entry.update(fit=False, why=why)
        return fallback() if fallback else None

    rim, why = find_rim(d, asm, head, out, size)
    if rim is None:
        return fall(why)
    params = S.with_class({"rim": rim, "standard": std, "size": size})
    if nut_std:
        params["nut"] = nut_std
        params["washer_under_nut"] = bool(washer_under_nut)
    if name:
        params["name"] = name
    def dry_run():
        with S.probe_muted(d):
            try:
                return d.request("fit_fastener",
                                 dict(params, dry_run=True)), None
            except Exception as e:  # noqa: BLE001 - the app's refusal
                return None, str(e)
    dry, msg = dry_run()
    # the axis carries on past the joint (a nut in a fan's open corner, a
    # wall with the box's far side behind it): end it where the generator
    # says, at the rim on the far face of the stack (fit_fastener's
    # `far_end`); what lies between is still the fit's to measure
    if nut_std and grip > 0.0 and (dry is None or plates_mm(
            dry["summary"]) > grip + GRIP_TOL_MM):
        far, _ = find_rim(d, asm, np.asarray(head, float) -
                          np.asarray(out, float) / np.linalg.norm(out) * grip,
                          out, size, far=True)
        if far is not None:
            params["far_end"] = far
            dry2, msg2 = dry_run()
            if dry2 is not None:
                dry, msg = dry2, None
            else:
                del params["far_end"]
    if dry is None:
        entry["detail"] = msg[:400]
        return fall("refused: " + msg.split(" (")[0][:160])
    if nut_std and abs(plates_mm(dry["summary"]) - grip) > GRIP_TOL_MM:
        entry["detail"] = f"designed {grip:.2f}; fit {dry['summary']}"
        return fall("the stack in this document is not the joint's "
                    "(grip measured vs designed)")
    if not nut_std and not dry.get("blind"):
        entry["detail"] = dry.get("summary", "")
        return fall("a nutless joint whose hole the fit finds open")
    r = d.request("fit_fastener", params)
    entry.update(fit=True, mates=len(r.get("mates") or []),
                 far_end="far_end" in params,
                 grip_fit=dry["grip_mm"], length=r.get("length_mm"))
    return r


def fill(d, occurrence, pattern, size, std, nut_std=None,
         washer_under_nut=False, label=None, inner_path=None):
    """A fastener in every hole of a hole pattern, in the ACTIVE assembly:
    fit_fastener {pattern}
    (docs/assemblies/README.md#fasteners-in-a-pattern), the head on the
    part `occurrence` places, each hole's stack measured by the fit. A
    joint located by a pattern mate gets hardware only. Every hole is one
    LOG entry, fitted; a refusal stops the build (the pattern is the joint:
    there is no coordinate to fall back to). Returns how many holes."""
    asm = _active(d)
    spec = {"occurrence": occurrence, "feature_id": pattern}
    if inner_path:
        spec["inner_path"] = list(inner_path)
    params = S.with_class({"pattern": spec, "standard": std})
    if nut_std:
        params["nut"] = nut_std
        params["washer_under_nut"] = bool(washer_under_nut)
    try:
        r = d.request("fit_fastener", params)
    except Exception as e:  # noqa: BLE001 - the app's refusal, said
        raise SystemExit(f"{label or size}: fit_fastener {{pattern}} "
                         f"refused: {e}")
    for f in r.get("fits") or []:
        LOG.append({"asm": asm, "size": size, "std": std, "fit": True,
                    "pattern": True, "label": label,
                    "head": [float(v) for v in f.get("head", [0, 0, 0])]
                    if isinstance(f.get("head"), list) else [0.0] * 3,
                    "mates": len(f.get("mates") or []),
                    "grip": float(f.get("grip_mm") or 0.0)})
    return len(r.get("fits") or [])


def _leaf(d, asm, part, under=None, mirrored=False):
    """The one leaf of `asm` placing `part` (`under`: optional occurrence name
    or '/' chain when `part` is placed more than once; `mirrored`: select the
    opposite-hand placement): its id chain, rotation and position in `asm`."""
    def match(lf):
        if lf["part"] != part:
            return False
        det = float(np.linalg.det(lf["R"]))
        if (det < 0.0) if not mirrored else (det > 0.0):
            return False
        if under is None:
            return True
        chain = "/".join(lf.get("names") or ())
        return chain == under or (lf.get("names") and lf["names"][-1] == under)

    if _SEATS.asm != asm:
        _SEATS.load(d, asm)
    hits = [lf for lf in _SEATS.leaves if match(lf)]
    if len(hits) != 1:
        _SEATS.load(d, asm)
        hits = [lf for lf in _SEATS.leaves if match(lf)]
    if len(hits) != 1:
        raise SystemExit(f"{part}: {len(hits)} "
                         f"{'mirrored' if mirrored else 'unmirrored'} "
                         f"placements in {asm} (a joint pattern needs one)")
    return hits[0]


def _side(lf):
    s = {"occurrence": lf["ids"][0]}
    if len(lf["ids"]) > 1:
        s["inner_path"] = list(lf["ids"][1:])
    return s


def _add(d, part, feat):
    d.call("set_active_part", part=part)
    r = d.call("add_feature", feature=feat)
    if not isinstance(r, dict) or r.get("error") or \
            (r.get("regen") or {}).get("failed"):
        raise SystemExit(f"{part} / {feat.get('name')}: {r}")
    return r["id"]


def _drill(fit):
    """A Hole's sizing from `fit`: a fit kind ("normal", "tapped"), or a
    diameter in mm."""
    return {"fit": {"kind": fit}} if isinstance(fit, str) else \
        {"diameter": float(fit)}


def _resolve_pattern(d, part, pat):
    """Feature id of an existing HolePattern on `part`, by id or name."""
    if isinstance(pat, int):
        return pat
    d.call("set_active_part", part=part)
    for f in d.call("get_state")["features"]:
        if f.get("type") == "HolePattern" and f.get("name") == pat:
            return f["id"]
    raise SystemExit(f"{part}: HolePattern '{pat}' not found")


def _build_joint_patterns(d, asm, ids, spec):
    """Create the Frame, HolePattern/copies and Hole features for one spec
    dict (reusing owner_pattern/mate_pattern when provided); returns
    (name, head_leaf, head_pat, pair_specs) for unmirrored (and mirrored
    when spec.get('mirror'))."""
    name = spec["name"]
    owner, mate = spec["owner"], spec["mate"]
    o, z, x = (np.asarray(v, float) for v in (spec["origin"], spec["z"],
                                              spec["x"]))
    z = z / np.linalg.norm(z)
    x = x - (x @ z) * z
    x = x / np.linalg.norm(x)
    lo = _leaf(d, asm, owner, under=spec.get("owner_occ"),
               mirrored=bool(spec.get("owner_mirrored", False)))
    lm = _leaf(d, asm, mate, under=spec.get("mate_occ"),
               mirrored=bool(spec.get("mate_mirrored", False)))

    def frame(lf, part, pt=o, tag=f"{name} joint", z_dir=z):
        R, p = lf["R"], lf["p"]
        return _add(d, part, {
            "type": "Frame", "name": tag, "kind": "explicit",
            "origin": [float(v) for v in R.T @ (pt - p)],
            "z_axis": [float(v) for v in R.T @ z_dir],
            "x_axis": [float(v) for v in R.T @ x]})

    def hole(part, pat, fit, depth, tag=f"{name} holes",
             point_deg=None, thread_depth=None):
        h = {"type": "Hole", "name": tag, "pattern": pat}
        h.update(_drill(fit))
        if depth is None:
            h["through"] = True
        else:
            h["depth"] = float(depth)
        if point_deg is not None:
            h["drill_point_deg"] = float(point_deg)
        if thread_depth is not None:
            h["thread_depth"] = float(thread_depth)
        _add(d, part, h)

    if spec.get("owner_pattern") is not None:
        src = _resolve_pattern(d, owner, spec["owner_pattern"])
    else:
        src = _add(d, owner, {
            "type": "HolePattern", "name": name, "anchor":
            {"frame": frame(lo, owner)}, "origin_mm": [0.0, 0.0],
            "rotation_deg": 0.0, "thread": spec["size"],
            "points_mm": [[float(u), float(v)] for u, v in spec["points"]]})
        hole(owner, src, spec.get("owner_fit", "normal"),
             spec.get("owner_depth"),
             point_deg=spec.get("owner_drill_point_deg"),
             thread_depth=spec.get("owner_thread_depth"))
    far_pat = None
    if spec.get("far_plate_offset") is not None:
        off_ = float(spec["far_plate_offset"])
        far_pat = _add(d, owner, {
            "type": "HolePattern", "name": f"{name} (outer)", "anchor":
            {"frame": frame(lo, owner, o + z * off_, f"{name} outer joint",
                            -z)},
            "origin_mm": [0.0, 0.0], "rotation_deg": 0.0, "thread": spec["size"],
            "points_mm": [[float(u), -float(v)] for u, v in spec["points"]]})
        hole(owner, far_pat, spec.get("far_fit", spec.get("owner_fit", "normal")),
             spec.get("far_depth", spec.get("owner_depth")), f"{name} outer holes",
             point_deg=spec.get("owner_drill_point_deg"),
             thread_depth=spec.get("owner_thread_depth"))
    between = spec.get("between") or ()
    bet_nodes = []
    for item in between:
        b_occ, b_mir = None, False
        if len(item) == 5:
            part, fit, depth, b_occ, b_mir = item
        elif len(item) == 4:
            part, fit, depth, b_occ = item
        else:
            part, fit, depth = item
        lb = _leaf(d, asm, part, under=b_occ, mirrored=b_mir)
        bp = _add(d, part, {
            "type": "HolePattern", "name": f"{name} (copy)", "anchor":
            {"frame": frame(lb, part)}, "facing": "same",
            "origin_mm": [0.0, 0.0], "rotation_deg": 0.0,
            "source": {"part": ids[owner], "pattern": src}})
        hole(part, bp, fit, depth)
        bet_nodes.append((part, b_occ, b_mir, lb, bp))
    if spec.get("mate_pattern") is not None:
        cp = _resolve_pattern(d, mate, spec["mate_pattern"])
    else:
        cp = _add(d, mate, {
            "type": "HolePattern", "name": f"{name} (copy)", "anchor":
            {"frame": frame(lm, mate)}, "facing": "same",
            "origin_mm": [0.0, 0.0], "rotation_deg": 0.0,
            "source": {"part": ids[owner], "pattern": src}})
        hole(mate, cp, spec.get("mate_fit", "normal"), spec.get("mate_depth"),
             point_deg=spec.get("mate_drill_point_deg"),
             thread_depth=spec.get("mate_thread_depth"))

    def cross_pairs(chain):
        a0, pat0 = chain[0]
        seen = {a0["ids"][0]}
        targets = []
        # Walk backwards so the mate partner precedes any `between` part in
        # the returned mate list, ensuring chain resolution ends at `mate`.
        for b, pat in reversed(chain[1:]):
            top_id = b["ids"][0]
            if top_id in seen:
                continue
            seen.add(top_id)
            targets.append((b, pat))
        if not targets:
            raise SystemExit(
                f"{name}: '{owner}' and '{mate}' lie in the same placement "
                f"of {asm} (author their pattern mate in that sub-assembly)")
        return [{"a": dict(_side(a0), pattern=pat0),
                 "b": dict(_side(b), pattern=pat)} for b, pat in targets]

    head = "far" if far_pat is not None else spec.get("head", "mate")
    nodes = [(lo, src)] + [(lb, bp) for *_, lb, bp in bet_nodes] + [(lm, cp)]
    hl, hp = (lo, far_pat) if head == "far" else \
        ((lm, cp) if head == "mate" else (lo, src))
    runs = [(name, hl, hp, cross_pairs(nodes))]
    if spec.get("mirror"):
        lor = _leaf(d, asm, owner, under=spec.get("owner_occ"),
                    mirrored=not bool(spec.get("owner_mirrored", False)))
        lmr = _leaf(d, asm, mate, under=spec.get("mate_occ"),
                    mirrored=not bool(spec.get("mate_mirrored", False)))
        # (each part between on the other hand: its own flag turned over,
        # as the owner's and the mate's are)
        bet_r = [(_leaf(d, asm, part, under=b_occ, mirrored=not b_mir), bp)
                 for part, b_occ, b_mir, _, bp in bet_nodes]
        nodes_r = [(lor, src)] + bet_r + [(lmr, cp)]
        hlr = lor if head in ("owner", "far") else lmr
        runs.append((name + " (R)", hlr, hp, cross_pairs(nodes_r)))
    return runs


def pattern_prepare(d, asm, specs):
    """Build all pattern holes and frames for `specs` in `asm` without mating
    or fitting fasteners yet, so later specs' holes cannot rename earlier
    mates' faces."""
    if not specs:
        return []
    ids = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    built = []
    for sp in specs:
        for run in _build_joint_patterns(d, asm, ids, sp):
            built.append((run, sp))
    return built


def pattern_join(d, asm, name, built):
    """Add pattern mates and fit fasteners for specs returned by
    `pattern_prepare`."""
    if not built:
        return 0
    d.call("set_active_part", part=asm)
    normal_pairs = [p for (lbl, _, _, ps), sp in built
                    if not lbl.endswith(" (R)") for p in ps]
    mirror_pairs = [p for (lbl, _, _, ps), sp in built
                    if lbl.endswith(" (R)") for p in ps]
    for tag, ps in ((name, normal_pairs), (name + " (R)", mirror_pairs)):
        if not ps:
            continue
        r = d.request("add_mate", {"patterns": ps, "name": tag})
        bad = [q for q in r.get("patterns", []) if q.get("error")]
        if bad:
            raise SystemExit(f"{tag}: {bad}")
    total = 0
    for (lbl, hl, hp, _), sp in built:
        s = _side(hl)
        total += fill(d, s["occurrence"], hp, sp["size"], sp["std"],
                      nut_std=sp.get("nut_std"),
                      washer_under_nut=bool(sp.get("washer_under_nut", False)),
                      label=lbl, inner_path=s.get("inner_path"))
    return total


def pattern_batch(d, asm, name, specs):
    """Build multiple pattern joints, mate all pairs in one add_mate call
    (so 1-hole partners sharing a part or sub-assembly get >= 2 holes in
    all), and fill each head pattern. Handles mirrored pairs per spec."""
    return pattern_join(d, asm, name, pattern_prepare(d, asm, specs))


def pattern_joint(d, asm, name, owner, mate, origin, z, x, points, size,
                  std, nut_std=None, washer_under_nut=False,
                  owner_fit="normal", mate_fit="normal", owner_depth=None,
                  mate_depth=None, head="mate", between=(),
                  owner_occ=None, mate_occ=None, mirror=False):
    """A bolted joint drawn once (docs/plans' joint patterns, landed:
    docs/modeling/holes-and-threads.md#hole-patterns): in part `owner` a
    Frame at `origin` (the face the two parts meet at, in `asm`'s frame)
    with Z `z` out of the owner towards the mate and X `x`, an M`size`
    HolePattern of `points` [(u, v)] on it, drilled; in part `mate` the
    same Frame and a copy of the pattern on it (`facing: same`), drilled;
    in the ACTIVE assembly `asm` (the lowest document holding both) a
    pattern mate of the two, and fit_fastener {pattern} in every hole with
    the head on `head` ("mate" or "owner"). `*_fit` a Hole fit kind or a
    diameter, `*_depth` a blind depth (None: through). `between`: the
    parts the screw also passes [(part, fit, depth)], each with its copy
    and its own pattern mate along the stack. Each part's Frame is taken
    into its own coordinates by where `asm` places it. Returns how many
    holes."""
    return pattern_batch(d, asm, name, [{
        "name": name, "owner": owner, "mate": mate,
        "origin": origin, "z": z, "x": x, "points": points,
        "size": size, "std": std, "nut_std": nut_std,
        "washer_under_nut": washer_under_nut, "owner_fit": owner_fit,
        "mate_fit": mate_fit, "owner_depth": owner_depth,
        "mate_depth": mate_depth, "head": head, "between": between,
        "owner_occ": owner_occ, "mate_occ": mate_occ, "mirror": mirror,
    }])
