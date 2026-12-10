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
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_car_mass as KM          # noqa: E402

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
            why.setdefault(e["why"], []).append(e["asm"])
    return {"joints": len(LOG), "fitted": len(fitted),
            "mates": sum(e.get("mates", 0) for e in fitted),
            "fallbacks": len(LOG) - len(fitted),
            "fallback_reasons": {k: {"count": len(v),
                                     "assemblies": sorted(set(v))}
                                 for k, v in sorted(why.items(),
                                                    key=lambda kv:
                                                    -len(kv[1]))}}


def plates_mm(summary):
    """The parts and gaps a fit's stack crosses, less its own washers and
    nut: its `summary` ("M6x14 — grip 13.57: Plate 2, Tab 3.97, washer
    1.6, nut 6; the axis carries on ...") summed without those. The grip
    the generator designs is that, head face to nut face."""
    body = summary.split(": ", 1)[-1].split(";")[0]
    total = 0.0
    for item in body.split(", "):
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
        self._walk(d, asm, by_id, kinds, np.eye(3), np.zeros(3), ())
        d.call("set_active_part", part=asm)

    def _walk(self, d, asm, by_id, kinds, R0, p0, ids):
        d.call("set_active_part", part=asm)
        occ = d.call("list_occurrences", bounds=True)["occurrences"]
        for o in occ:
            if not o.get("visible", True):
                continue
            name = by_id[o["part_id"]]
            tr = o["transform"]
            R = R0 @ KM.quat_R(tr["orientation"])
            if tr.get("mirror") or o.get("mirrored"):
                R = R @ np.diag([1.0, -1.0, 1.0])
            p = R0 @ np.array(tr["position"], float) + p0
            if kinds.get(name) == "assembly":
                self._walk(d, name, by_id, kinds, R, p, ids + (o["id"],))
                continue
            if name.startswith("ISO ") or "bbox_min" not in o:
                continue
            c = _corners(o["bbox_min"], o["bbox_max"])
            w = (R0 @ c.T).T + p0     # its listing's frame -> the top's
            self.leaves.append({"ids": ids + (o["id"],), "part": name,
                                "R": R, "p": p, "lo": w.min(0),
                                "hi": w.max(0)})


_SEATS = _Seats()


def _active(d):
    r = d.call("list_parts")
    by_id = {p["id"]: p["name"] for p in r["parts"]}
    return by_id.get(r.get("active_id"))


def find_rim(d, asm, head, out, size):
    """The rim the head bears on: {feature_id, element, occurrence,
    inner_path?} or (None, why)."""
    head = np.asarray(head, float)
    out = np.asarray(out, float) / np.linalg.norm(out)
    dia = float(size.lstrip("M"))
    for attempt in (0, 1):
        if _SEATS.asm != asm or attempt == 1:
            _SEATS.load(d, asm)
        unnamed = False
        for lf in _SEATS.leaves:
            if np.any(head < lf["lo"] - 1.0) or np.any(head > lf["hi"] + 1.0):
                continue
            q = lf["R"].T @ (head - lf["p"])
            ax = lf["R"].T @ out
            r = d.call("query_geometry", part=lf["part"], element_type="edge",
                       geometry_type="circle",
                       axis=[float(v) for v in ax],
                       angle_tol_deg=AXIS_TOL_DEG,
                       near_point=[float(v) for v in q],
                       max_distance=0.8 * dia + 1.0, max_results=50)
            best = None
            for m in r.get("matches", []):
                v = np.array(m["midpoint"]) - q
                rad = m.get("radius", 0.0)
                along = float(v @ ax)
                # centred on the head's axis, a clearance for this size (not
                # the bolt's own shank), at the head or just under it: the
                # rim nearest the head (a sheet's far rim is deeper)
                radial = v - along * ax
                if abs(np.linalg.norm(radial) - rad) > 0.3 or \
                        not -1.5 <= along <= 0.5 or \
                        not 0.5 * dia <= rad <= 0.75 * dia:
                    continue
                if best is None or abs(along) < abs(best[0]):
                    best = (along, m)
            if best is not None:
                m = best[1]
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
    return None, "no hole rim at the head"


def bolt(d, head, out, size, grip, std, nut_std=None, washer_under_nut=False,
         name=None, fallback=None):
    """A bolted joint in the ACTIVE assembly: the head bearing at `head`
    (world, the active assembly's frame), the shank going along -out
    through `grip` mm of parts (0: into a thread or insert, no nut), `nut_std`
    the nut (None: none) with an ISO 7089 washer under it when
    `washer_under_nut`. Through fit_fastener when the hole is there and the
    fit agrees with the grip; otherwise `fallback()` (the add_fastener
    calls the joint was placed by before), and LOG says why. Returns the
    fit's answer, or whatever `fallback` returned."""
    asm = _active(d)
    entry = {"asm": asm, "size": size, "std": std, "grip": float(grip)}
    LOG.append(entry)

    def fall(why):
        entry.update(fit=False, why=why)
        return fallback() if fallback else None

    rim, why = find_rim(d, asm, head, out, size)
    if rim is None:
        return fall(why)
    params = {"rim": rim, "standard": std, "size": size}
    if nut_std:
        params["nut"] = nut_std
        params["washer_under_nut"] = bool(washer_under_nut)
    if name:
        params["name"] = name
    try:
        dry = d.request("fit_fastener", dict(params, dry_run=True))
    except Exception as e:      # noqa: BLE001 - the app's refusal, recorded
        msg = str(e)
        return fall("refused: " + msg.split(" (")[0][:160])
    if nut_std and abs(plates_mm(dry["summary"]) - grip) > GRIP_TOL_MM:
        return fall("the stack in this document is not the joint's "
                    "(grip measured vs designed)")
    if not nut_std and not dry.get("blind"):
        return fall("a nutless joint whose hole the fit finds open")
    r = d.request("fit_fastener", params)
    entry.update(fit=True, mates=len(r.get("mates") or []),
                 grip_fit=dry["grip_mm"], length=r.get("length_mm"))
    return r
