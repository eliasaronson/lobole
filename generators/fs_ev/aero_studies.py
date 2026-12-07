# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The aero stage's structural studies as laminate shells.

Each wing and the undertray is solved as what it is: its skins and plates
as shells with their plies (fs_laminates: a twill prepreg; the undertray
a sandwich on a Nomex core), the solid parts bonded to them (the flap
brackets, the rear wing's crossed stays) tied to the shell
(docs/simulation/README.md#shell-studies, #laminates,
#a-shell-tied-to-a-solid). Every case a part is checked under -- T
8.3.1's 200 N, T 8.3.2's 50 N, and for a wing the lateral case
(fs_wing_brace) -- is a load case of ONE static study, so the mesh and
the factor are shared. Each case reads its deflection and the
laminate's governing failure index (Tsai-Wu or max stress, a core's
shear and its faces' wrinkling), as a factor of safety.

What the shell leaves out stiffens nothing (the filled trailing edges,
the beads): the deflections are upper bounds, and each result's `note`
(the app's) says by how much material.
"""
import hashlib
import json
import math
import time

import numpy as np

import fs_aero as A
import fs_laminates as L
import fs_studies as FSS

SHELL_MESH_MM = 5.0     # the shells' element size (the skins' 0.9 mm wall:
#                         a shell's element is sized on the span, not the
#                         wall)
CAP_S = 1800.0          # a study's wall-clock cap (a hang guard)
VERSION = 2             # bump to invalidate every cached shell study


def _key(*parts):
    return hashlib.sha1(json.dumps(parts, sort_keys=True,
                                   default=FSS._jsonable).encode()
                        ).hexdigest()


def _feat_names(d):
    return {str(f["id"]): f["name"] for f in d.call("get_state")["features"]}


def _bodies(d):
    return d.call("list_elements")["bodies"]


def wing_regions(d, fused):
    """The shell regions of a wing's fused body: the elements' skins (a
    0.9 mm four-ply twill, its 0 along the span), their trailing-edge
    rounds at the wall measured under them (they lie over the filled
    trailing edge), each endplate's inner face and its patches (2.5 mm,
    ten plies), each pylon's outer face and its rib (8 mm, 32 plies)."""
    fn = _feat_names(d)
    skins, rounds, plates, pylons, brackets, braces = [], [], [], [], [], []
    # a split flap's free end: its cap and the round on it are left out
    # (picked, they leave the factor near singular: the wall closes on
    # the filled trailing edge there; docs/simulation/README.md, the FS
    # front wing)
    end_rounds = [k for k, v in fn.items() if v.endswith(" end round")]
    fw = A.front_wing()
    fw_py = fw["pylon_y"][0]
    # (a SPLIT main element's stubs inboard of the pylons are left out,
    # below; the continuous one's centre section is the wing's middle)
    fw_split = len(fw["elements"][0]["span"]) > 1
    for f in fused["faces"]:
        n = fn.get(f["name"].split("/")[0], "")
        nm = f.get("normal") or [0.0, 0.0, 0.0]
        if " hollow" in n or "bead" in n:
            continue
        side = 1.0 if f["centroid"][1] > 0 else -1.0
        if n.startswith("Rear wing stay ") and n.split()[-1] in ("A", "B"):
            # the brace strips (build_brace_strips): their +x side
            if f["kind"] == "plane" and nm[0] > 0.999:
                braces.append(f)
            continue
        if " stay " in n:
            # a flap bracket: its outer face (the plate's far side from
            # its pylon)
            if f["kind"] == "plane" and abs(abs(nm[1]) - 1) < 1e-6 and \
                    nm[1] * side > 0:
                brackets.append(f)
            continue
        if "endplate" in n:
            if f["kind"] == "plane" and abs(abs(nm[1]) - 1) < 1e-6 and \
                    nm[1] * side < 0:
                plates.append(f)
        elif "pylon" in n:
            if f["kind"] == "plane" and abs(abs(nm[1]) - 1) < 1e-6 and \
                    nm[1] * side > 0:
                pylons.append(f)
        elif f["kind"] != "plane" and abs(nm[1]) < 0.5:
            # (the face's own name, before the provenance in brackets: a
            # skin merged with faces the end round made carries its G in
            # there, and is a skin all the same)
            head = f["name"].split("[")[0].split(";")
            if any(f"G{k}" in head for k in end_rounds):
                continue
            if fw_split and n.startswith("FW ") and \
                    abs(f["centroid"][1]) < fw_py:
                # a split main element's stub inboard of its pylon: the
                # pylon's inner face (not a shell) cuts it off the rest
                # (it hangs on the pylon; 7 mm of span)
                continue
            (skins if f["area_mm2"] > 20000.0 else rounds).append(f)

    def one_plane(fs, inner):
        """Of each side's faces, those in its plate's one plane: the
        inner (endplates) or outer (pylons) one."""
        keep = []
        for sd in (1.0, -1.0):
            ys = sorted({round(f["centroid"][1], 1) for f in fs
                         if f["centroid"][1] * sd > 0}, key=abs)
            if ys:
                y = ys[0] if inner else ys[-1]
                keep += [f for f in fs if abs(f["centroid"][1] - y) < 0.2]
        return keep
    plates, pylons = one_plane(plates, True), one_plane(pylons, False)
    # the wing's own pylon and bracket thicknesses (the rear's thinner)
    w = A.rear_wing() if any(fn.get(f["name"].split("/")[0], "").startswith(
        "Rear wing") for f in pylons) else A.front_wing()
    brackets = one_plane(brackets, False)
    ref = lambda f: {"feature_id": fused["created_by"],     # noqa: E731
                     "element": f["name"]}
    regions = [
        {"faces": [ref(f) for f in skins],
         "layup": L.monolithic(A.SKIN, [0, 1, 0], ply_t=L.PLY_T)},
        {"faces": [ref(f) for f in plates],
         "layup": L.monolithic(A.PLATE, [1, 0, 0])},
        {"faces": [ref(f) for f in pylons],
         "layup": L.monolithic(w["pylon_t"], [1, 0, 0])},
    ]
    if brackets:
        regions.append({"faces": [ref(f) for f in brackets],
                        "layup": L.monolithic(w["stay_t"], [1, 0, 0])})
    if braces:
        regions.append({"faces": [ref(f) for f in braces],
                        "layup": L.isotropic(BRACE_STRIP[1], [0, 1, 0],
                                             L.STEEL_4130)})
    # (the trailing-edge rounds are not picked: they lie over the filled
    # trailing edge, at a wall measured 2.8-5.6 mm; picked, they left the
    # front wing's factor near singular, a residual of 1e-5. The skins'
    # open edges there are tied across the fill, which the model leaves
    # out: an upper bound)
    picked = {"skins": len(skins), "rounds": len(rounds),
              "endplate_faces": len(plates), "pylon_faces": len(pylons),
              "bracket_faces": len(brackets), "brace_faces": len(braces)}
    return regions, picked


def _wait(d, sid, cap=CAP_S):
    t = time.time()
    while True:
        s = d.call("study_status", study=sid)
        if not s.get("running"):
            return s, time.time() - t
        if time.time() - t > cap:
            d.call("cancel_study", study=sid)
            return {"error": f"cancelled after {cap:.0f} s"}, \
                time.time() - t
        time.sleep(2.0)


def sideways(rows):
    """The sideways mode: the one carrying the most effective mass along
    y (the first mode whose y share is its largest can be a local one:
    the rear wing's first, 32 Hz, moved 23 g of its 6 kg sideways)."""
    rows = [r for r in rows or [] if r.get("effective_mass_kg")]
    return max(rows, key=lambda r: r["effective_mass_kg"][1]) if rows \
        else None


def modal(d, part, name, regions, supports, mesh=SHELL_MESH_MM, n=6):
    """The part's modes on its shell model (the same shells and
    supports): each mode's frequency and its effective mass along y; the
    sideways mode is the first whose y share is the largest of its three
    (docs/simulation/README.md#free-free-modes, effective mass)."""
    t0 = time.time()
    sid = d.call("add_study", name=name, subject=part)["id"]
    d.call("set_study", id=sid, type="modal", mesh_size=float(mesh),
           num_modes=n)
    d.call("set_sim_geometry", shells=regions)
    for s_ in supports:
        d.call("add_load", study=sid, **s_)
    d.call("run_study", id=sid, **{"async": True})
    st, wall = _wait(d, sid)
    if st.get("error") or not st.get("has_results", True):
        print(f"   {name}: did not solve: {st.get('error') or st}",
              flush=True)
        return {"error": f"did not solve: {st.get('error') or st}"}
    res = d.call("study_results", id=sid)
    b = [x for x in res["bodies"] if x.get("modes")]
    modes = b[0]["modes"] if b else []
    rows = [{"hz": round(m["frequency_hz"], 1),
             "effective_mass_kg": [round(v, 4) for v in
                                   m.get("effective_mass_kg") or [0, 0, 0]]}
            for m in modes]
    side = sideways(rows)
    return {"modes": rows, "sideways_hz": side and side["hz"],
            "first_hz": rows[0]["hz"] if rows else None,
            "wall_s": round(time.time() - t0, 1), "solver": res.get("solver")}


def setup_cases(d, name, regions, supports, cases, mesh=SHELL_MESH_MM,
                part=None):
    """One static study on the active part: the shells (the simulation's
    geometry, which the BOM weighs the layup by whether or not the study
    is solved), the supports, a load case per entry of `cases` [(case,
    [loads])]. Returns (study id, the geometry's answer)."""
    sid = d.call("add_study", name=name,
                 **({"subject": part} if part else {}))["id"]
    d.call("set_study", id=sid, type="static", converge="never",
           mesh_size=float(mesh),
           load_cases=[{"name": c, "weight": 1.0} for c, _ in cases])
    g = d.call("set_sim_geometry", shells=regions)
    for s in supports:
        d.call("add_load", study=sid, **s)
    for c, loads in cases:
        for ld in loads:
            d.call("add_load", study=sid, case=c, **ld)
    return sid, g


def probe(d, sid, case, at, direction=None):
    """A case's displacement at `at` (the surface point nearest it): along
    `direction` (the load-carrying direction, T 8.3.1) or its size."""
    try:
        r = d.call("sample_study", id=sid, at_mm=[float(v) for v in at],
                   case=case)
    except Exception:   # noqa: BLE001 - reported as not read
        return None
    u = r.get("displacement_mm")
    if not u:
        return None
    if direction is not None:
        n = np.asarray(direction, float)
        return round(abs(float(np.dot(u, n / np.linalg.norm(n)))), 3)
    return round(float(np.linalg.norm(u)), 3)


def solve_cases(d, name, regions, supports, cases, mesh=SHELL_MESH_MM,
                setup=None):
    """setup_cases (or the one made) solved: its result, each case's
    deflection and factor, the laminates and the shell block."""
    t0 = time.time()
    sid, g = setup or setup_cases(d, name, regions, supports, cases, mesh)
    d.call("run_study", id=sid, **{"async": True})
    st, wall = _wait(d, sid)
    if st.get("error") or not st.get("has_results", True):
        print(f"   {name}: did not solve: {st.get('error') or st}",
              flush=True)
        return {"error": f"did not solve: {st.get('error') or st}",
                "wall_s": round(wall, 1)}, sid
    res = d.call("study_results", id=sid)
    body = [b for b in res["bodies"] if b.get("shell")]
    sh = body[0]["shell"] if body else {}
    out = {"study": name, "solver": res.get("solver"),
           "wall_s": round(time.time() - t0, 1),
           "mesh_mm": mesh, "nodes": sh.get("nodes"),
           "elements": sh.get("elements"),
           "modelled_share": round((sh.get("modelled_volume_mm3") or 0) /
                                   max(sh.get("body_volume_mm3") or 1, 1),
                                   3),
           "note": sh.get("note"),
           "tied": [b.get("tied") for b in res["bodies"] if b.get("tied")],
           "laminates": [{"faces": len(lm.get("faces") or []),
                          "thickness_mm": lm.get("thickness_mm"),
                          "mass_per_area_kg_m2":
                          lm.get("mass_per_area_kg_m2"),
                          "governing": lm.get("governing")}
                         for lm in sh.get("laminates") or []],
           "geometry": {"resolved_faces": len(
               ((g.get("geometry") or {}).get("shells") or [{}])[0]
               .get("resolved", {}).get("faces") or [])},
           "cases": {}}
    loads_of = dict(cases)
    for c in res.get("cases") or []:
        md = c.get("max_displacement_mm") or {}
        row = {"max_displacement_mm": md.get("value"), "at": md.get("at"),
               "factor_of_safety": c.get("factor_of_safety"),
               "max_von_mises_mpa": (c.get("max_von_mises_mpa") or {}).get(
                   "value")}
        lds = loads_of.get(c["name"]) or []
        if len(lds) == 1 and lds[0].get("region"):
            # the deflection the rule measures: at the load, in its
            # direction (T 8.3.1: "in the load carrying direction")
            ld = lds[0]
            row["at_load_mm"] = probe(d, sid, c["name"],
                                      ld["region"]["center_mm"],
                                      ld.get("direction"))
            row["at_load_size_mm"] = probe(d, sid, c["name"],
                                           ld["region"]["center_mm"])
        out["cases"][c["name"]] = row
    return out, sid


def _defl(rid, r):
    """The deflection a T 8.3 case is judged on: T 8.3.1 at the loaded
    area in the load-carrying direction, T 8.3.2 its size at the point
    (the rule's words); the largest anywhere when no probe was read."""
    k = "at_load_mm" if rid == "T 8.3.1" else "at_load_size_mm"
    v = r.get(k)
    return v if v is not None else r.get("max_displacement_mm")


def wing_study(d, wn, dw, part, ids, studies, wing_kg, braced):
    """T 8.3 and the lateral case on one wing's part (its fused body: the
    elements, endplates, pylons and flap brackets; the rear's stays as
    steel strips). Returns the row for aero.json."""
    import fs_wing_brace as WB
    d.call("set_active_part", part=part)
    bodies = _bodies(d)
    fused = [b for b in bodies if b["created_by"] == ids["body"]][0]
    ties = []
    faces = fused["faces"]
    regions, picked = wing_regions(d, fused)
    # T 8.3.2's point on the last element's trailing edge: at 92 % of
    # its chord and 10 mm round (the solid's 97 % and 6 mm fall on the
    # filled trailing edge, where the shell has no nodes)
    t83 = A.load_cases(dw, ids, faces, te_frac=0.92, point_r=10.0)
    sup = A.supports(dw, faces)
    if dw["wing"]["name"] == "Front wing":
        # the front pylons' bolted patch on the shell's own (picked, outer)
        # face: on the inner face, the wall's far side, the mid-surface
        # lies exactly half the wall away, and the right one held no node
        fx, fz = dw["wing"]["pylon_fix"]
        y1 = dw["wing"]["pylon_y"][1]
        sup = [{"type": "fixed",
                # (on the pylon's face's plane: by the nearest centroid
                # alone the flap's inner end cap, nearer the bolt than the
                # pylon's own face's middle, was picked)
                "face": A.plane_face_on(faces, [0.0, sd, 0.0],
                                        [fx, sd * y1, fz]),
                "region": {"center_mm": [fx, sd * y1, fz],
                           "radius_mm": 12.0}} for sd in (1.0, -1.0)]
    lat = WB.lateral_load(dw, wing_kg)
    # the lateral case: the inertia over the elements' skins by area (the
    # skin is most of the mass), the endplates' side force on them
    skins = [f for f in faces if any(
        f["name"].startswith(f"{e}/cap0;U0") for e in ids["elements"])
        and f["area_mm2"] > 20000.0]
    tot = sum(f["area_mm2"] for f in skins)
    lat_loads = [{"type": "force", "face": f["name"],
                  "magnitude": round(lat["inertia_n"] * f["area_mm2"] / tot,
                                     3), "direction": [0.0, -1.0, 0.0]}
                 for f in skins]
    half = dw["wing"]["endplate_y"]
    for sd in (1.0, -1.0):
        ep = dw["endplate"]
        c = [sum(x for x, _ in ep) / len(ep), sd * half,
             sum(z for _, z in ep) / len(ep)]
        lat_loads.append({"type": "force",
                          "face": A.plane_face(faces, [0.0, sd, 0.0], c),
                          "magnitude": round(lat["aero_n"] / 2.0, 3),
                          "direction": [0.0, -1.0, 0.0]})
    cases = [(c, [ld]) for c, _, ld, _ in t83] + [("lateral", lat_loads)]
    # every face by its body: a bare name resolved on the brackets too
    # ("fixed face meshed to no nodes" on a bracket)
    def own(ld):
        if isinstance(ld.get("face"), str):
            return dict(ld, face={"feature_id": fused["created_by"],
                                  "element": ld["face"]})
        return ld
    # the pylons' bolted patches 16 mm round (the M6's washer and the
    # tab's clamp): at 12 the right front pylon's patch, on its far side
    # from the picked face, held no node of the shell
    sup = [own(dict(x, region=dict(x["region"], radius_mm=16.0))
               if x.get("region") else x) for x in sup]
    cases = [(c, [own(x) for x in lds]) for c, lds in cases]
    key = _key("wing shell", VERSION, A.geometry_key(dw), regions, sup,
               cases, SHELL_MESH_MM, braced, WB.STAY_X, WB.Z_UP, WB.Z_LO,
               BRACE_STRIP)
    row = {"wing": wn, "model": part, "picked": picked, "ties": ties,
           "layups": {"skin": L.thickness(regions[0]["layup"]),
                      "skin_kg_m2": round(L.kg_m2(regions[0]["layup"]), 3),
                      "material": L.TWILL_SOURCE},
           "lateral_load": lat, "braced": braced, "key": key}
    setup = setup_cases(d, f"{wn}: T 8.3 + lateral (shell)", regions, sup,
                        cases, part=part)
    got = studies.get(key)
    if got is None and not studies.run:
        row.update(studies.skip(f"{wn}: T 8.3 + lateral (shell)"))
        row["cases"] = [{"case": c, "rule": rid, "limit_mm": lim,
                         "state": FSS.UNCHECKED} for c, rid, _, lim in t83]
        row["lateral"] = {"wing": wn, "state": FSS.UNCHECKED}
        return row
    if got is None:
        res, sid = solve_cases(d, f"{wn}: T 8.3 + lateral (shell)",
                               regions, sup, cases, setup=setup)
        if "error" not in res:
            res["sway"] = _sway(d, sid, part, dw, ids)
            # the sideways mode, a modal study on the same shells (the
            # Rayleigh estimate from the sway stays as its cross-check)
            res["modal"] = modal(d, part, f"{wn}: modes (shell)", regions,
                                 sup)
            if "error" not in res["modal"]:
                # (a result whose modal study did not answer is not kept:
                # the next run solves it again)
                studies.put(key, res)
        got = res
    row.update({k: v for k, v in got.items() if k != "cases"})
    if "error" in got:
        row["cases"] = [{"case": c, "rule": rid, "limit_mm": lim,
                         "max_displacement_mm": None,
                         "error": got["error"]} for c, rid, _, lim in t83]
        row["lateral"] = {"wing": wn, "error": got["error"]}
        return row
    rows = []
    for c, rid, ld, lim in t83:
        r = got["cases"].get(c, {})
        rows.append({"case": c, "rule": rid, "limit_mm": lim,
                     "load_n": ld["magnitude"], "direction": ld["direction"],
                     "region": ld.get("region"),
                     "max_displacement_mm": r.get("max_displacement_mm"),
                     "at": r.get("at"),
                     "deflection_mm": _defl(rid, r),
                     "factor_of_safety": r.get("factor_of_safety"),
                     "cached": got.get("cached", False),
                     "pass": _defl(rid, r) is not None and
                     _defl(rid, r) <= lim})
    row["cases"] = rows
    lr = got["cases"].get("lateral", {})
    sway = got.get("sway")
    k = lat["force_n"] / max(sway or lr.get("max_displacement_mm") or
                             1e-9, 1e-9) * 1e3
    rayleigh = math.sqrt(k / wing_kg) / (2.0 * math.pi)
    md = got.get("modal") or {}
    sw = sideways(md.get("modes"))
    mode = (sw or {}).get("hz") or rayleigh
    lrow = {"wing": wn, "model": part, "load": lat, "braced": braced,
            "max_displacement_mm": lr.get("max_displacement_mm"),
            "fos": lr.get("factor_of_safety"),
            "sway_at_cog_mm": sway,
            "stiffness_n_per_mm": round(k / 1e3, 1),
            "lateral_mode_hz": round(mode, 1),
            "modes": md.get("modes"), "modal_wall_s": md.get("wall_s"),
            "rayleigh_hz": round(rayleigh, 1),
            "sideways_mode_effective_mass_kg": (sw or {}).get(
                "effective_mass_kg"),
            "mode_how": ("a modal study on the same shells and supports: "
                         "the mode carrying the most effective mass "
                         "sideways" if sw else
                         "Rayleigh (the modal study did not answer: " +
                         str(md.get("error")) + ")") + "; the Rayleigh "
            "estimate sqrt(k / m) / 2 pi from the lateral case's sway at "
            "the centre of mass beside it",
            "cached": got.get("cached", False)}
    if braced:
        lrow["stays"] = WB.stay_hand_check(lat["force_n"])
        import stage_aero as SA
        dn = [r["downforce_n"] for r in SA.hand_estimate({wn: dw})["rows"]
              if r["speed_m_s"] == 25.0][0]
        lrow["pylons"] = WB.pylon_hand_check(wing_kg, dn)
    lrow["pass"] = (lrow["max_displacement_mm"] is not None and
                    lrow["max_displacement_mm"] <= WB.DEFL_MAX_MM and
                    (lrow["fos"] or 0) >= WB.FOS_MIN and
                    mode >= WB.MODE_MIN_HZ)
    row["lateral"] = lrow
    return row


def _sway(d, sid, part, dw, ids):
    """The lateral case's sideways motion at the wing's centre of mass
    (the surface point nearest it)."""
    mp = d.call("mass_properties", part=part)
    bs = mp["bodies"]
    mt = sum(b["mass_g"] for b in bs)
    cg = [sum(b["mass_g"] * b["center_of_mass_mm"][i] for b in bs) / mt
          for i in range(3)]
    d.call("set_active_part", part=part)
    try:
        r = d.call("sample_study", id=sid, at_mm=cg, case="lateral")
        u = r.get("displacement_mm")
        return round(abs(float(u[1])), 4) if u else None
    except Exception:   # noqa: BLE001 - reported as no sway
        return None


BRACE_STRIP = (20.0, 1.65)   # the crossed stays in the rear wing's shell
#                             model: each a steel strip of the 1/2 x 0.035
#                             in tube's area (20 x 1.65 = 33 mm^2: its axial
#                             stiffness; pinned at both ends, its bending
#                             carries nothing), from pylon to pylon in the
#                             stay's plane


def brace_strip_length():
    """One strip's length (pylon face to pylon face), mm."""
    import fs_wing_brace as WB
    st = WB.stays()[0]
    a, b = st["up"], st["lo"]
    u = (b - a) / np.linalg.norm(b - a)
    yf = WB.pylon_faces()
    return float(abs(2 * yf / u[1]))


def build_brace_strips(d, add, target):
    """The rear wing's crossed stays as shell strips fused to the wing's
    pylons (a solid tied to the shell needs a support of its own, which a
    stay has not): each a plate in its plane x = STAY_X, along the line
    through its two pins, from one pylon's inner face to the other's.
    Returns the body's feature id."""
    import fs_wing_brace as WB
    w_, t_ = BRACE_STRIP
    yf = WB.pylon_faces()
    for st in WB.stays():
        a, b = st["up"], st["lo"]
        u = (b - a) / np.linalg.norm(b - a)
        # extend along the line to the pylons' inner faces (|y| = yf)
        ta = (np.sign(a[1]) * yf - a[1]) / u[1]
        tb = (np.sign(b[1]) * yf - b[1]) / u[1]
        pa, pb = a + u * ta, b + u * tb
        nrm = np.array([-u[2], 0.0, u[1]]) / math.hypot(u[1], u[2])
        # the outline in the plane x = const: (y, z), half-width each side
        q = [pa + nrm * w_ / 2, pb + nrm * w_ / 2, pb - nrm * w_ / 2,
             pa - nrm * w_ / 2]
        x0 = st["x"] - t_ / 2.0
        sk = add(d, {"type": "Sketch", "name": f"{st['name']} strip",
                     "plane": {"origin": [float(x0), 0.0, 0.0],
                               "normal": [1.0, 0.0, 0.0],
                               "uAxis": [0.0, 1.0, 0.0]},
                     "entities": [{"type": "line",
                                   "a": [float(q[i][1]), float(q[i][2])],
                                   "b": [float(q[(i + 1) % 4][1]),
                                         float(q[(i + 1) % 4][2])]}
                                  for i in range(4)]})
        st_id = add(d, {"type": "Extrude", "name": st["name"],
                        "sketch_id": sk, "distance": float(t_),
                        "mode": "new_body"})
        target = add(d, {"type": "Boolean", "name": f"fuse {st_id}",
                         "target_id": target, "tool_id": st_id,
                         "op": "union"})
    return target


def undertray_regions(d, DB, faces, created_by):
    """The undertray's shells: the tops of its 5 mm centre and 10 mm
    zones, of the tunnels' roofs and the centre ramp (Nomex sandwiches,
    0.6 mm faces), one face of each wall and strake (3 mm twill): each
    plate's face by its plane (fs_bodywork.undertray's plates)."""
    import fs_bodywork as B
    U = DB["undertray"]
    z_thin, z_thick = B.RIDE_Z + B.THIN, B.RIDE_Z + B.THICK
    slopes = sorted({a for p_ in U["plates"]
                     for a in p_.get("shell_slopes", [])})
    sn = [(math.sin(math.radians(a)), math.cos(math.radians(a)))
          for a in slopes if a > 0]
    # each wall's face on its sketch plane (normal -y, the plane's own
    # side: one face a plate, the other lies on the next solid or faces
    # the channel beside it, which the shell needs once)
    wall_y = [p_["shell_y"] for p_ in U["plates"] if p_["layup"] == "fence"]
    thin, thick, fence = [], [], []
    for f in faces:
        n = f.get("normal")
        if f["kind"] != "plane" or not n:
            continue
        if n[2] > 0.999 and abs(f["centroid"][2] - z_thin) < 0.3:
            thin.append(f)
        elif n[2] > 0.999 and abs(f["centroid"][2] - z_thick) < 0.3:
            thick.append(f)
        elif any(abs(n[0] + s_) < 1e-3 and abs(n[2] - c_) < 1e-3
                 for s_, c_ in sn):
            thick.append(f)            # a tunnel's or the ramp's top
        elif abs(abs(n[1]) - 1) < 1e-6 and any(
                abs(f["centroid"][1] - y) < 0.3 for y in wall_y):
            fence.append(f)
    ref = lambda f: {"feature_id": created_by,        # noqa: E731
                     "element": f["name"]}
    regions = [
        {"faces": [ref(f) for f in thin],
         "layup": L.sandwich(B.THIN, B.FACE, [1, 0, 0])},
        {"faces": [ref(f) for f in thick],
         "layup": L.sandwich(B.THICK, B.FACE, [1, 0, 0])},
        {"faces": [ref(f) for f in fence],
         "layup": L.monolithic(B.FENCE, [1, 0, 0])}]
    regions = [r for r in regions if r["faces"]]     # no diffuser: no fences
    return regions, {"thin": len(thin), "thick": len(thick),
                     "fence": len(fence)}


def undertray_study(d, DB, studies):
    """T 8.3 on the undertray's model (its zones fused, no rounds, no
    vents) as a sandwich shell: every case one load case."""
    import fs_bodywork as B
    pn = "Undertray (FEM model)"
    d.call("set_active_part", part=pn)
    bodies = _bodies(d)
    faces = bodies[0]["faces"]
    regions, picked = undertray_regions(d, DB, faces,
                                        bodies[0]["created_by"])
    cases_ = B.undertray_cases(DB, faces)
    sup = B.undertray_supports(DB, faces)
    cases = [(c, [ld]) for c, _, ld, _ in cases_]
    key = _key("undertray shell", VERSION, B.geometry_key(DB), regions,
               sup, cases, SHELL_MESH_MM)
    row = {"wing": "Undertray", "model": pn, "picked": picked,
           "layups": {"5 mm": L.kg_m2(regions[0]["layup"]),
                      "10 mm": L.kg_m2(regions[1]["layup"]),
                      "core": L.NOMEX_SOURCE, "faces": L.TWILL_SOURCE},
           "key": key}
    setup = setup_cases(d, "Undertray: T 8.3 (shell)", regions, sup, cases,
                        part=pn)
    got = studies.get(key)
    if got is None and not studies.run:
        row.update(studies.skip("Undertray: T 8.3 (shell)"))
        row["cases"] = [{"case": c, "rule": rid, "limit_mm": lim,
                         "state": FSS.UNCHECKED} for c, rid, _, lim in cases_]
        return row
    if got is None:
        got, _ = solve_cases(d, "Undertray: T 8.3 (shell)", regions, sup,
                             cases, setup=setup)
        if "error" not in got:
            studies.put(key, got)
    row.update({k: v for k, v in got.items() if k != "cases"})
    row["cases"] = []
    for c, rid, ld, lim in cases_:
        r = (got.get("cases") or {}).get(c, {})
        row["cases"].append({
            "case": c, "rule": rid, "limit_mm": lim,
            "load_n": ld["magnitude"], "direction": ld["direction"],
            "max_displacement_mm": r.get("max_displacement_mm"),
            "at": r.get("at"), "deflection_mm": _defl(rid, r),
            "factor_of_safety": r.get("factor_of_safety"),
            "cached": got.get("cached", False), "error": got.get("error"),
            "pass": _defl(rid, r) is not None and _defl(rid, r) <= lim})
    return row


def laid_up(d, parts):
    """Each part as laid up (the app's BOM: a body a simulation's shells
    give a laminate weighs its faces' area times the layup's mass per area
    and the rest of the body solid), from an assembly of one occurrence
    each; `parts` {part: [bodies to leave out (model stand-ins)]}.
    Returns {part: {kg, laid_up_bodies, as_modelled_kg}}."""
    asm = "Laid-up mass (aero_studies)"
    have = [p["name"] for p in d.call("list_parts")["parts"]]
    if asm not in have:
        d.call("add_assembly", name=asm)
        d.call("set_active_part", part=asm)
        for pn in parts:
            d.call("add_occurrence", part=pn, name=pn, fixed=True)
    d.call("set_active_part", part=asm)
    rows = {r["part"]: r for r in d.call("bom")["rows"]}
    out = {}
    for pn, leave in parts.items():
        r = rows.get(pn, {})
        mp = d.call("mass_properties", part=pn)["bodies"]
        drop = sum(b.get("mass_g") or 0.0 for b in mp
                   if b.get("name") in leave) / 1000.0
        out[pn] = {"kg": round((r.get("total_mass_g") or 0.0) / 1000.0
                               - drop, 3),
                   "laid_up_bodies": (r.get("laid_up") or {}).get("bodies"),
                   "as_modelled_kg": round(sum(b.get("mass_g") or 0.0
                                               for b in mp) / 1000.0
                                           - drop, 3),
                   "left_out": leave}
    return out
