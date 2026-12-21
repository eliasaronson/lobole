# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""EV 4.5.1 on the built car: a straight insulated probe, 6 mm across and 100
mm long, must not reach a live TS part with the enclosures in place.

Each enclosure (ENCLOSURES) is probed along its six sides' normals: an axis
every GRID_MM over its box, from outside all it carries, reaches a live part
when nothing of the enclosure or of what is in it stands before the part
within the probe's length of the enclosure's own side (a gland or a plug
standing on it makes the probe no longer); where an axis does, the probe's whole width is tried round
it (the axis and six on its radius, its place on a 0.5 mm grid). Parts of the
car that are not the enclosure's never count as protection. Every row has its
own negative control from the same rays: with the cover off, the probe must
reach something live, or the row measured nothing and fails. An insulated TS
cable through an enclosure's wall (its `seals`) closes the hole round it:
the probe stops on its insulation, as on the shell.

Not modelled, so not probed: contacts inside a bought connector, the motors'
terminals inside their housings, a cable's conductor inside its insulation.
The TSAC's only openings are its fans' (fs_cov2: 5 mm holes)."""
import math

import numpy as np

PROBE_D, PROBE_L = 6.0, 100.0
GRID_MM = 3.0            # under the probe's radius: no round opening it
#                          passes lies between the axes
START_MM = 6.0

# name -> its shell, what is its cover (the control takes it off), what is
# live in it: part -> None for every body, or the bodies' name starts; "box":
# the parts whose outside the probe's length is counted from
ENCLOSURES = {
    "inverter enclosure": {
        "shell": ("Inverter enclosure", "TS bay lid", "TS bay front plate"),
        "box": ("Inverter enclosure", "TS bay lid (aluminium)"),
        "not_shell": ("Inverter enclosure tabs",),
        # the motor leads leave through its walls in grommeted holes 2-3
        # mm round them: their insulation closes the hole to the probe
        # (an insulated cable is no live part, its conductor is not probed)
        "seals": ("Phase cables (",),
        "cover": ("TS bay lid",),
        "live": {"AMK 2WD inverter": (
            "I1 power", "I1 gate", "I1 controller", "I2 power", "I2 gate",
            "I2 controller")}},
    "TS junction box": {
        "shell": ("TS junction box", "HVD (", "Cable gland (TS"),
        "box": ("TS junction box", "TS junction box lid"),
        "not_shell": ("TS junction box tabs",),
        "cover": ("TS junction box lid", "HVD ("),
        "live": {"Discharge resistor": None, "Discharge relay": None,
                 "TSMP resistor": None, "TSAL red detection board": None,
                 "Data logger sense fuse": None,
                 "Data logger (FSG": ("busbar",),
                 "HVD receptacle": ("stud",)}},
    # the sockets' metal runs from their faces to the solder cups behind the
    # panel: the hinged cover closes the front, a boot each the back
    "TS measuring points": {
        "shell": ("TSMP cover", "TSMP lead boots", "Master switch panel"),
        "box": ("TSMP cover (PETG, hinged)", "TSMP lead boots (silicone)"),
        "not_shell": (),
        "cover": ("TSMP cover", "TSMP lead boots"),
        "live": {"TS measuring point socket": None}},
}


def _is_live(live, part, body):
    for p, bodies in live.items():
        if part.startswith(p):
            return bodies is None or body.startswith(tuple(bodies))
    return False


def _boxes(d, TW, keys, top):
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for k in keys:
        lf = TW[k]
        for b in d.call("mass_properties", part=lf["part"])["bodies"]:
            a, c = b["bbox_min"], b["bbox_max"]
            for x in (a[0], c[0]):
                for y in (a[1], c[1]):
                    for z in (a[2], c[2]):
                        q = TW.world(lf, (x, y, z))
                        lo, hi = np.minimum(lo, q), np.maximum(hi, q)
    d.call("set_active_part", part=top)
    return lo, hi


def _cast(d, rays):
    out = []
    for i in range(0, len(rays), 20000):
        r = d.request("ray_cast", {"rays": rays[i:i + 20000]}, timeout=900)
        out += r["rays"]
    if len(out) != len(rays):
        raise SystemExit(f"fs_probe: {len(out)} of {len(rays)} rays answered")
    return out


def _first(hits, mine, part, live, reach, skip=()):
    """The first thing of the enclosure a probe's axis meets within `reach`
    of its start: (its depth past the start, part, body, live), else
    None."""
    for h in hits:
        k = str(h["occurrence"])
        if k not in mine or part[k].startswith(skip):
            continue
        if float(h["distance_mm"]) > reach:
            return None
        return (float(h["distance_mm"]), part[k], h["body"],
                _is_live(live, part[k], h["body"]))
    return None


def probe(d, TW, top):
    """{enclosure: what the probe reached, with its cover on and off}."""
    out = {}
    part = {k: lf["part"] for k, lf in TW.leaves.items()}
    d.call("set_active_part", part=top)
    for name, E in ENCLOSURES.items():
        shell = [k for k, p in part.items() if p.startswith(E["shell"]) and
                 not (E["not_shell"] and p.startswith(E["not_shell"]))]
        inside = [k for k, p in part.items()
                  if p.startswith(tuple(E["live"]))]
        if not shell or not inside:
            out[name] = {"pass": False, "error": "its shell or its live "
                         "parts are not in the car"}
            continue
        # what closes its openings without being its shell: protection,
        # but not where the probe starts from
        seals = [k for k, p in part.items()
                 if E.get("seals") and p.startswith(E["seals"])]
        mine = set(shell) | set(inside) | set(seals)
        lo, hi = _boxes(d, TW, inside, top)
        # (over what is live: a probe along a side's normal meets nothing
        # live beside it; from outside whatever encloses it)
        slo, shi = _boxes(d, TW, shell, top)
        slo, shi = np.minimum(slo, lo), np.maximum(shi, hi)
        box = [k for k in shell if part[k] in E["box"]]
        if len({part[k] for k in box}) != len(E["box"]):
            out[name] = {"pass": False, "error": "its box is not in the car"}
            continue
        blo, bhi = _boxes(d, TW, box, top)
        rays, axes = [], []
        for ax in range(3):
            u, v = [(1, 2), (0, 2), (0, 1)][ax]
            for sg in (1.0, -1.0):
                o_ = slo[ax] - START_MM if sg > 0 else shi[ax] + START_MM
                # (what stands out of the box's side does not eat the probe)
                reach = PROBE_L + (blo[ax] - o_ if sg > 0 else o_ - bhi[ax])
                dr = np.zeros(3)
                dr[ax] = sg
                for a in np.arange(lo[u], hi[u] + GRID_MM, GRID_MM):
                    for c in np.arange(lo[v], hi[v] + GRID_MM, GRID_MM):
                        o = np.zeros(3)
                        o[ax], o[u], o[v] = o_, a, c
                        rays.append({"origin_mm": o.tolist(),
                                     "direction": dr.tolist(), "all": True,
                                     "max_mm": float(reach)})
                        axes.append((o, dr, u, v, reach))
        hits = [x.get("hits") or [] for x in _cast(d, rays)]
        bare = {}
        near = []
        for (o, dr, u, v, far), h in zip(axes, hits):
            f = _first(h, mine, part, E["live"], far)
            if f and f[3]:
                near.append((o, dr, u, v, far, f))
            f = _first(h, mine, part, E["live"], far, E["cover"])
            if f and f[3]:
                k = f"{f[1]} ({f[2]})"
                bare[k] = bare.get(k, 0) + 1
        # where an axis gets through: does the whole probe, anywhere within
        # a grid step of it
        rim = [(0.0, 0.0)] + [
            (PROBE_D / 2 * math.cos(k * math.pi / 3),
             PROBE_D / 2 * math.sin(k * math.pi / 3)) for k in range(6)]
        steps = np.arange(-GRID_MM, GRID_MM + 0.1, 0.5)
        reached, thin = {}, {}
        for o, dr, u, v, far, f in near[:400]:
            rs = []
            for a in steps:
                for c in steps:
                    for p, q in rim:
                        w = o.copy()
                        w[u] += a + p
                        w[v] += c + q
                        rs.append({"origin_mm": w.tolist(),
                                   "direction": dr.tolist(), "all": True,
                                   "max_mm": float(far)})
            hs = [_first(x.get("hits") or [], mine, part, E["live"], far)
                  for x in _cast(d, rs)]
            ok = False
            for i in range(0, len(hs), len(rim)):
                g = hs[i:i + len(rim)]
                # (its end stops on the first thing any of it meets: live,
                # or the probe does not touch it)
                met = min((x for x in g if x), key=lambda x: x[0],
                          default=None)
                ok = ok or bool(met and met[3])
            k = f"{f[1]} ({f[2]})"
            (reached if ok else thin).setdefault(k, []).append(
                [round(float(x), 1) for x in o] + [dr.tolist()])
        n = {k: len(v) for k, v in reached.items()}
        out[name] = {
            "axes": len(rays), "shell": sorted({part[k] for k in shell}),
            "live_parts": sorted({part[k] for k in inside}),
            "reached": n, "at": {k: v[:3] for k, v in reached.items()},
            "axes_too_thin_for_the_probe": {k: len(v)
                                            for k, v in thin.items()},
            "untried_axes": max(0, len(near) - 400),
            "with_its_cover_off": bare,
            "pass": not n and len(near) <= 400 and bool(bare)}
    return out


def rows(got):
    import fs_rules as R
    return [R.report("EV 4.5.1", x["pass"], x,
                     f"the {name}: a 6 x 100 mm probe along its sides' "
                     "normals, an axis every 3 mm, reaches nothing live; "
                     "with its cover off the same rays do (the row's "
                     "control). Contacts inside bought connectors and the "
                     "motors' terminals are not modelled, so not probed")
            for name, x in got.items()]
