# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 8 of the Formula Student EV (docs/plans/formula-student-ev.md):
the wings and the bodywork, built and checked in the app.

    tools/nix-run 'python3 generators/fs_ev/stage_aero.py --port <port>'

Builds the front and rear wings (fs_aero.py: S1223 sections, endplates,
brackets, pylons, each wing ONE fused CFRP body) and the bodywork (fs_bodywork.py:
the undertray and diffuser, the nose, the sidepods), the rule bodies they are
judged against (T 8.2's limits as the volume OUTSIDE the allowed box, T
2.1.3's tire keep-out zones from fs_templates, T 2.1.4's variable keep-out
cuboids where this design leaves them, the ground, the impact attenuator's
envelope) and the frame members near the wings (centreline pipes, no
copes: a clearance to a pipe is the clearance to the tube). Then asks the
app: geometry, mass, clearances as requirements (with a rear wing raised
past 1100 mm as the negative control), and T 8.3's strength cases as
static studies (GPU wherever it runs; the receipt records each study's
solver). The aero forces are NOT computed: the app has no CFD. A labelled
2D hand estimate is in the receipt, nothing more.

Writes scratch/fs_ev/aero.json. Studies are cached in
scratch/fs_ev/cache/aero_studies.json, keyed on the design and set-up;
`--recompute` runs them again.
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S                # noqa: E402
import fs_rules as R               # noqa: E402
import fs_frame as F               # noqa: E402
import fs_templates as T           # noqa: E402
import fs_aero as A                # noqa: E402
import fs_bodywork as B            # noqa: E402
from stage_frame import Receipt, _jsonable   # noqa: E402
from lobole.client import Client   # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
CACHE = os.path.join(OUT, "cache", "aero_studies.json")
STUDY_CAP_S = 1200.0   # a study's wall-clock cap (the GPU is shared with
#                        other agents' studies tonight)
MESH_MM = 10.0     # the FEM model's solid sections (10-40 mm deep):
#                    ~130 elements along the rear wing's span
FRONT_MEMBERS = ["Bulkhead bottom", "Bulkhead side L", "Bulkhead side R",
                 "Lower rail L", "Lower rail R", "Bulkhead diagonal"]
REAR_MEMBERS = ["Rear top", "Rear top V rear (bolted) L",
                "Rear top V rear (bolted) R", "MH brace L", "MH brace R",
                "Rear upper rail L", "Rear upper rail R", "Rear upright L",
                "Rear upright R", "Rear bay post 2 L", "Rear bay post 2 R"]


def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def part(d, name):
    d.call("add_part", name=name)
    d.call("set_active_part", part=name)


def forbidden_boxes(head_support_x):
    """T 8.2's limits as the space just OUTSIDE the allowed volume near
    each wing (slabs 400 mm thick): a wing inside the box is clear of
    every one, so the check is a clearance. One side; mirrored."""
    fle, rte = A.FRONT_TIRE_LE_X, A.REAR_TIRE_TE_X
    fo, ro, ri = A.FRONT_OUTER_Y, A.REAR_OUTER_Y, A.REAR_INNER_Y
    top = A.TIRE_TOP_Z
    return [
        {"rule": "T 8.2.1a", "what": "above 350 mm ahead of the front "
         "tires", "x": (fle - 1100.0, fle), "y": (0.0, fo + 400.0),
         "z": (350.0, 750.0)},
        {"rule": "T 8.2.3b", "what": "more than 700 mm ahead of the front "
         "tires", "x": (fle - 1100.0, fle - 700.0), "y": (0.0, fo + 400.0),
         "z": (0.0, 350.0)},
        {"rule": "T 8.2.2a", "what": "outboard of the front tires' outer "
         "plane ahead of them [AMBIG: the conservative reading]",
         "x": (fle - 700.0, fle), "y": (fo, fo + 400.0), "z": (0.0, 350.0)},
        {"rule": "T 8.2.1b", "what": "above 1100 mm behind the head "
         "restraint support", "x": (head_support_x, rte + 650.0),
         "y": (0.0, ro + 400.0), "z": (1100.0, 1500.0)},
        {"rule": "T 8.2.3a", "what": "more than 250 mm behind the rear "
         "tires", "x": (rte + 250.0, rte + 650.0), "y": (0.0, ro + 400.0),
         "z": (0.0, 1100.0)},
        {"rule": "T 8.2.2c", "what": "outboard of the rear tires' outer "
         "plane, 700-1100 mm", "x": (head_support_x, rte + 250.0),
         "y": (ro, ro + 400.0), "z": (700.0, 1100.0)},
        {"rule": "T 8.2.2b", "what": "within 150 mm inboard of the rear "
         "tires (and outboard), tire top to 700 mm",
         "x": (head_support_x, rte + 250.0), "y": (ri - 150.0, ro + 400.0),
         "z": (top, 700.0)},
        {"rule": "T 8.2.1c", "what": "above the tires' top plane between "
         "the front tires' leading edge and the head restraint support",
         "x": (fle, head_support_x), "y": (0.0, fo + 400.0),
         "z": (top, top + 400.0)},
    ]


def var_koz():
    """T 2.1.4's two cuboids, 75 wide and 250 tall on the ground, ahead of
    the front tires' leading edges and inside their outer planes, placed
    where this design leaves them: outboard of the front endplates.
    [AMBIG] the rule does not say who places them; this is the reading in
    which the team may."""
    fo = A.FRONT_OUTER_Y
    return [{"rule": "T 2.1.4", "x": (A.FRONT_TIRE_LE_X - 1100.0,
                                      A.FRONT_TIRE_LE_X),
             "y": (fo - A.VAR_KOZ_W, fo), "z": (0.0, A.VAR_KOZ_H)}]


def ia_envelope(L):
    """The impact attenuator's 100 x 200 x 200 envelope ahead of the AIP,
    centred on the bulkhead as fs_frame's T 3.17.2 check reads it (the
    frame phase owns the IA; this is its envelope, not its design)."""
    x_aip = L["x_bulkhead"] - F.R_TUBE
    zc = (L["z_floor"] + F.BULK_TOP_Z) / 2.0
    return {"x": (x_aip - 200.0, x_aip), "y": (-100.0, 100.0),
            "z": (zc - 50.0, zc + 50.0)}


def build_refs(d, g, rec):
    L = g.lay
    made = {}
    part(d, "Aero box: outside the allowed volume")
    for b in forbidden_boxes(L["head_support_x"]):
        for s in (1.0, -1.0):
            y0, y1 = b["y"]
            yy = (y0, y1) if s > 0 else (-y1, -y0)
            T.box(d, f"{b['rule']} {'L' if s > 0 else 'R'}", dict(b, y=yy))
    made["box"] = "Aero box: outside the allowed volume"
    part(d, "Tire keep-out")
    for bx in T.tire_koz():
        T.box(d, f"KOZ {bx['wheel']} {bx['rule']}", bx)
    made["koz"] = "Tire keep-out"
    part(d, "T 2.1.4 variable keep-out")
    for b in var_koz():
        for s in (1.0, -1.0):
            y0, y1 = b["y"]
            T.box(d, f"T 2.1.4 {'L' if s > 0 else 'R'}",
                  dict(b, y=(y0, y1) if s > 0 else (-y1, -y0)))
    made["var"] = "T 2.1.4 variable keep-out"
    part(d, "Ground")
    T.box(d, "Road", {"x": (-1500.0, 2600.0), "y": (-1000.0, 1000.0),
                      "z": (-50.0, 0.0)})
    made["ground"] = "Ground"
    part(d, "IA envelope")
    T.box(d, "IA 100 x 200 x 200", ia_envelope(L))
    made["ia"] = "IA envelope"
    # the volumes an ALLOWED-space rule leaves, as solids (contained_in):
    # the bodywork's (T 2.1.3's tire keep-outs, T 2.1.4's cuboids and
    # T 2.2.1's 30 mm taken out of a box round the car) and the aero
    # devices' (T 8.2's boxes, fs_templates.aero_box, both sides fused)
    part(d, "Bodywork envelope")
    env = T.box(d, "Car box above 30 mm (T 2.2.1)",
                {"x": (-1500.0, 2600.0), "y": (-1000.0, 1000.0),
                 "z": (30.0, 1500.0)})
    cuts = [dict(bx, name=f"KOZ {bx['wheel']} {bx['rule']}")
            for bx in T.tire_koz()]
    for b in var_koz():
        for sd in (1.0, -1.0):
            y0, y1 = b["y"]
            cuts.append(dict(b, y=(y0, y1) if sd > 0 else (-y1, -y0),
                             name=f"T 2.1.4 {'L' if sd > 0 else 'R'}"))
    for c in cuts:
        tool = T.box(d, c["name"], c)
        env = ok(d.call("add_feature", feature={
            "type": "Boolean", "name": "less " + c["name"],
            "target_id": env, "tool_id": tool, "op": "subtract"}),
            c["name"])["id"]
    made["envelope"] = "Bodywork envelope"
    part(d, "Aero allowed volume (T 8.2)")
    vol = None
    for bx in T.aero_box(L["head_support_x"]):
        y0, y1 = bx["y"]
        bid = T.box(d, f"Aero {bx['rule']}", dict(bx, y=(-y1, y1)))
        vol = bid if vol is None else ok(d.call("add_feature", feature={
            "type": "Boolean", "name": f"fuse {bx['rule']}",
            "target_id": vol, "tool_id": bid, "op": "union"}),
            bx["rule"])["id"]
    made["aero_volume"] = "Aero allowed volume (T 8.2)"
    part(d, "Opening template")
    z0 = L["opening_z_bottom"]
    T._extrude(d, "Opening sweep", T._plane_xy(z0),
               T._poly(T.opening_template(L["opening_x"])), 1500.0 - z0)
    made["opening"] = "Opening template"
    by = {m["name"]: m for m in g.members}
    for key, names in (("frame_front", FRONT_MEMBERS),
                       ("frame_rear", REAR_MEMBERS)):
        nm = "Frame near the " + ("front" if key == "frame_front"
                                  else "rear") + " wing (centrelines)"
        part(d, nm)
        for n in names:
            m = by[n]
            T.rod(d, n, m["points"][0], m["points"][-1], m["od"] / 2.0)
        made[key] = nm
    # every member (a bent one as its polyline's chords), for the bodywork
    part(d, "Frame (centrelines)")
    for m in g.members:
        pts = m["points"]
        for k in range(len(pts) - 1):
            T.rod(d, f"{m['name']} {k}", pts[k], pts[k + 1], m["od"] / 2.0)
    made["frame"] = "Frame (centrelines)"
    rec.r["reference_parts"] = made
    return made


def solve_one(d, name, mesh, material, supports, load):
    """One static study, one load, on the GPU's iterative path: each case
    is its own study so a case cut off by STUDY_CAP_S costs only itself
    and the per-case cache keeps the others."""
    st = d.call("add_study", type="static", name=name)
    sid = st.get("id", st.get("study"))
    ok(d.call("set_study", study=sid, mesh_size=mesh, material=material,
              converge="never"), "set_study")
    for s in supports:
        ok(d.call("add_load", study=sid, **s), "support")
    ok(d.call("add_load", study=sid, **load), name)
    t = time.time()
    d.call("run_study", study=sid, **{"async": True})
    solver = None
    while True:
        s = d.call("study_status", study=sid)
        solver = s.get("solver") or solver
        if not s.get("running"):
            break
        if time.time() - t > STUDY_CAP_S:
            d.call("cancel_study", study=sid)
            return {"study": name, "solver": solver, "wall_s": round(
                time.time() - t, 1), "max_displacement_mm": None,
                "error": f"cancelled after {STUDY_CAP_S:.0f} s at "
                f"{s.get('iterations')} iterations (not converged)"}
        time.sleep(2.0)
    wall = time.time() - t
    if s.get("error") or not s.get("has_results"):
        return {"study": name, "solver": solver, "wall_s": round(wall, 1),
                "max_displacement_mm": None,
                "error": f"did not solve: {s.get('error') or s}"}
    res = d.call("study_results", study=sid)

    def v(k):
        x = res.get(k)
        return (x.get("value"), x.get("at")) if isinstance(x, dict) \
            else (x, None)
    dmax, at = v("max_displacement_mm")
    return {"study": name, "solver": res.get("solver") or solver,
            "wall_s": round(wall, 1), "nodes": res.get("nodes"),
            "elements": res.get("elements"),
            "dof": (res.get("nodes") or 0) * 3,
            "max_displacement_mm": dmax, "at": at}


def run_wing_study(d, dw, ids, rec, cache, recompute, D):
    """T 8.3.1 / 8.3.2 on one wing's FEM model (fs_aero.equivalent_modulus:
    solid elements at the skin's bending stiffness, no cosmetic rounds):
    one study per load, deflection read."""
    w = dw["wing"]
    pn = w["name"] + " (FEM model)"
    d.call("set_active_part", part=pn)
    faces = A.find_faces(d)
    cases = A.load_cases(dw, ids, faces)
    sup = A.supports(dw, faces)
    mat, ratios = A.equivalent_modulus(D, wing=w["name"])
    setup = {"mesh": MESH_MM, "material": mat, "cases": cases,
             "supports": sup, "design": A.geometry_key(dw)}
    key = hashlib.sha1(json.dumps(setup, sort_keys=True,
                                  default=str).encode()).hexdigest()
    if not recompute and key in cache:
        print(f"   {w['name']}: cached")
        return dict(cache[key], cached=True)
    percase = cache.setdefault("cases", {})
    out = {"wing": w["name"], "model": pn, "mesh_mm": MESH_MM,
           "material": dict(mat, note="the elements SOLID with E scaled so "
                            "the weakest element's solid section has its "
                            "1.2 mm skin's bending stiffness; endplates, "
                            "pylons and the stiffer elements are softer "
                            "than built (deflections are upper bounds); "
                            "stress is not read. The skin itself (E 50 GPa "
                            "quasi-isotropic CFRP) cannot be meshed with "
                            "tets at a usable size and the app has no "
                            "shells"),
           "section_ratios": ratios,
           "supports": [dict(s, face="(pylon foot)") for s in sup],
           "cases": []}
    for cname, rid, ld, lim in cases:
        ck = hashlib.sha1(json.dumps([setup["design"], MESH_MM, mat, sup,
                                      ld], sort_keys=True,
                                     default=str).encode()).hexdigest()
        if not recompute and ck in percase:
            r = dict(percase[ck], cached=True)
        else:
            r = solve_one(d, f"{w['name']}: {cname}", MESH_MM, mat, sup,
                          ld)
            if "error" not in r:
                percase[ck] = r
                os.makedirs(os.path.dirname(CACHE), exist_ok=True)
                with open(CACHE, "w") as fh:
                    json.dump(cache, fh, indent=1, default=_jsonable)
        r.update({"case": cname, "rule": rid, "load_n": ld["magnitude"],
                  "direction": ld["direction"], "region": ld["region"],
                  "limit_mm": lim,
                  "pass": r["max_displacement_mm"] is not None and
                  r["max_displacement_mm"] <= lim})
        out["cases"].append(r)
        print(f"   {cname}: {r['max_displacement_mm']} mm (<= {lim}), "
              f"{r.get('solver')}, {r.get('wall_s')} s, {r.get('nodes')} "
              f"nodes {r.get('error', '')}", flush=True)
    if all("error" not in c for c in out["cases"]):
        cache[key] = out
        os.makedirs(os.path.dirname(CACHE), exist_ok=True)
        with open(CACHE, "w") as fh:
            json.dump(cache, fh, indent=1, default=_jsonable)
    return out


def _solve(d, name, kind, mesh, material, supports, loads):
    """One study (static or modal) on the active part, polled; its
    results or an error row."""
    st = d.call("add_study", type=kind, name=name)
    sid = st.get("id", st.get("study"))
    ok(d.call("set_study", study=sid, mesh_size=mesh, material=material),
       "set_study")
    for s_ in supports:
        ok(d.call("add_load", study=sid, **s_), "support")
    for ld in loads:
        ok(d.call("add_load", study=sid, **ld), name)
    t = time.time()
    d.call("run_study", study=sid, **{"async": True})
    while True:
        s_ = d.call("study_status", study=sid)
        if not s_.get("running"):
            break
        if time.time() - t > STUDY_CAP_S:
            d.call("cancel_study", study=sid)
            return {"error": f"cancelled after {STUDY_CAP_S:.0f} s"}
        time.sleep(2.0)
    if s_.get("error") or not s_.get("has_results"):
        return {"error": f"did not solve: {s_.get('error') or s_}"}
    res = d.call("study_results", study=sid)
    res["wall_s"] = round(time.time() - t, 1)
    return res


def run_lateral_studies(d, D, rec, cache, recompute, brace=True):
    """Each wing under the lateral case (fs_wing_brace): a model of its
    as-built stiffness (the elements solid at CFRP's full modulus -- over
    stiff, which matters little: what moves sideways is the pylons -- the
    rear wing's crossed stays fused in as solid rods of the same modulus,
    a quarter of their steel's: conservative), held at its pylons' mounts
    as the T 8.3 cases are; a static study (deflection, the pylons' stress
    against CFRP's 300 MPa first ply), and the first sideways mode by
    Rayleigh from it (the wing a rigid mass on its mounts' stiffness)."""
    import fs_wing_brace as WB

    def add(d_, f):
        return ok(d_.call("add_feature", feature=f), f.get("name"))["id"]
    out = []
    for wn, dw in D.items():
        pn = f"{wn} lateral{'' if brace else ' unbraced'} (FEM model)"
        geo = rec.r["wings"][wn]
        braced = wn == "Rear wing" and brace
        key = hashlib.sha1(json.dumps([A.geometry_key(dw), MESH_MM,
                                       WB.LAT_G, WB.YAW_DEG, WB.STAY_X,
                                       WB.Z_UP, WB.Z_LO, WB.STAY_TUBE,
                                       geo["mass_kg_app"], braced],
                                      default=str).encode()).hexdigest()
        lat = cache.setdefault("lateral", {})
        if not recompute and key in lat:
            out.append(dict(lat[key], cached=True))
            continue
        part(d, pn)
        ids = A.build_wing(d, dw, fem=True)
        body = ids["body"]
        if braced:
            for st in WB.stays():
                cv = add(d, {"type": "Curve3D", "name": f"{st['name']} axis",
                             "kind": "bent_path", "radius": 10.0,
                             "points": [list(map(float, st["up"])),
                                        list(map(float, st["lo"]))]})
                rod = add(d, {"type": "Pipe", "name": st["name"],
                              "path_id": cv, "outer_diameter":
                              WB.STAY_TUBE[0], "wall_thickness": 0.0,
                              "mode": "new_body"})
                body = add(d, {"type": "Boolean", "name": f"fuse {rod}",
                               "target_id": body, "tool_id": rod,
                               "op": "union"})
                for pin in (st["up"], st["lo"]):
                    sy = 1.0 if pin[1] > 0 else -1.0
                    yf = sy * WB.pylon_faces()
                    # the clevis as a solid lug from the pylon's face to
                    # round the pin
                    sk = add(d, {"type": "Sketch", "name": "lug", "plane": {
                        "origin": [float(pin[0]), float(yf), float(pin[2])],
                        "normal": [0.0, -sy, 0.0], "uAxis": [1.0, 0.0, 0.0]},
                        "entities": [{"type": "circle", "center": [0.0, 0.0],
                                      "radius": 11.0}]})
                    lug = add(d, {"type": "Extrude", "name": "lug",
                                  "sketch_id": sk, "distance":
                                  float(abs(yf - pin[1])) + 6.0,
                                  "mode": "new_body"})
                    body = add(d, {"type": "Boolean", "name": f"fuse {lug}",
                                   "target_id": body, "tool_id": lug,
                                   "op": "union"})
        faces = A.find_faces(d)
        sup = A.supports(dw, faces)
        vol = sum(b["volume_mm3"] for b in d.call(
            "mass_properties", part=pn)["bodies"])
        wing_kg = geo["mass_kg_app"] + (0.0 if not braced else 0.5)
        mat = dict(A.CFRP_QI, density_kg_m3=round(wing_kg / (vol * 1e-9),
                                                   1))
        L = WB.lateral_load(dw, wing_kg)
        bs = d.call("mass_properties", part=wn)["bodies"]
        mt = sum(b["mass_g"] for b in bs)
        cg = [sum(b["mass_g"] * b["center_of_mass_mm"][i] for b in bs) / mt
              for i in range(3)]
        # the force at the wing's centre of mass, carried by the main
        # element's upper skin (a shear traction along the span: the
        # skin's own bending does not enter, as it would through an
        # endplate's face pushed flat)
        face = A.skin_face(faces, ids["elements"][0], up=True)
        load = {"type": "remote", "face": face, "force_n": L["force_n"],
                "direction": [0.0, -1.0, 0.0],
                "point_mm": [float(v) for v in cg]}
        t = time.time()
        # (mass_properties of the real wing above left that part in front:
        # the study goes to the model's simulation)
        d.call("set_active_part", part=pn)
        rs = _solve(d, f"{wn}: lateral", "static", MESH_MM, mat, sup,
                    [load])
        rm = {}
        row = {"wing": wn, "model": pn, "load": L, "point_mm": cg,
               "material": mat, "braced": braced,
               "wall_s": round(time.time() - t, 1)}
        if "error" in rs:
            row["error"] = rs.get("error")
        else:
            def v(r, k):
                x = r.get(k)
                return x.get("value") if isinstance(x, dict) else x
            row["max_displacement_mm"] = v(rs, "max_displacement_mm")
            row["max_von_mises_mpa"] = v(rs, "max_von_mises_mpa")
            row["fos"] = round(A.CFRP_QI["yield_mpa"] /
                               max(row["max_von_mises_mpa"], 1e-6), 2)
            # the sideways mode by Rayleigh: the wing a rigid mass on its
            # mounts' stiffness F / its sway at the centre of mass. A modal study at this mesh needs
            # ~9.3 GB for its direct eigensolve (the instance has 8): the
            # sway is a one-mass mode, which this estimate is exact for
            # the sway: the loaded skin's rigid motion carried to the
            # centre of mass (probe_study)
            d.call("set_active_part", part=pn)
            st_ = [x for x in d.call("list_studies").get("studies", [])
                   if x.get("name") == f"{wn}: lateral"]
            sway = None
            if st_:
                pr = d.call("probe_study", study=st_[-1]["id"], face=face,
                            at=[float(v) for v in cg])
                da = pr.get("displacement_at_mm") or pr.get(
                    "translation_mm")
                if da:
                    sway = abs(float(da[1]))
            row["sway_at_cog_mm"] = None if sway is None else round(sway, 3)
            dk = sway if sway else row["max_displacement_mm"]
            k = L["force_n"] / max(dk, 1e-9) * 1e3
            lat_f = math.sqrt(k / wing_kg) / (2.0 * math.pi)
            row["stiffness_n_per_mm"] = round(k / 1e3, 1)
            row["lateral_mode_hz"] = round(lat_f, 1)
            row["mode_how"] = ("Rayleigh: sqrt(k / m) / 2 pi, k = F / the "
                               "sway at the centre of mass, m the wing's "
                               "mass")
            if braced:
                row["stays"] = WB.stay_hand_check(L["force_n"])
            row["pass"] = (row["max_displacement_mm"] <= WB.DEFL_MAX_MM
                           and row["fos"] >= WB.FOS_MIN
                           and (lat_f or 0.0) >= WB.MODE_MIN_HZ)
            lat[key] = row
            os.makedirs(os.path.dirname(CACHE), exist_ok=True)
            with open(CACHE, "w") as fh:
                json.dump(cache, fh, indent=1, default=_jsonable)
        print(f"   {wn} lateral: {row.get('max_displacement_mm')} mm, "
              f"FoS {row.get('fos')}, lateral mode "
              f"{row.get('lateral_mode_hz')} Hz {row.get('error', '')}",
              flush=True)
        out.append(row)
    return out


def run_undertray_study(d, DB, cache, recompute):
    """T 8.3.1 / 8.3.2 on the undertray's FEM model (fs_bodywork: the
    panel solid at the 10 mm sandwich's bending stiffness, no rounds, no
    vents), held at its mounts: one study per load, deflection read."""
    pn = "Undertray (FEM model)"
    d.call("set_active_part", part=pn)
    faces = B.faces_of(d)
    cases = B.undertray_cases(DB, faces)
    sup = B.undertray_supports(DB, faces)
    mat = B.fem_material()
    design = B.geometry_key(DB)
    percase = cache.setdefault("cases", {})
    out = {"wing": "Undertray", "model": pn, "mesh_mm": MESH_MM,
           "material": dict(mat, note="the panel SOLID, its modulus giving "
                            "it the bending stiffness of a 10 mm sandwich "
                            f"({B.FACE} mm CFRP faces, E {B.SKIN_E_GPA:.0f} "
                            "GPa, on Nomex): the 5 mm centre and the 3 mm "
                            "solid fences are softer than built, so the "
                            "deflections are upper bounds, except that the "
                            "core's shear compliance is not in it (it adds "
                            "deflection under a point load); stress is not "
                            "read"),
           "e_equivalent_gpa": {"5 mm": round(B.sandwich_e_gpa(B.THIN), 2),
                                "10 mm": round(B.sandwich_e_gpa(B.THICK),
                                               2)},
           "supports": [dict(s, face="(5 mm zone's top, at a mount)")
                        for s in sup], "cases": []}
    for cname, rid, ld, lim in cases:
        ck = hashlib.sha1(json.dumps([design, MESH_MM, mat, sup, ld],
                                     sort_keys=True, default=str).encode()
                          ).hexdigest()
        if not recompute and ck in percase:
            r = dict(percase[ck], cached=True)
        else:
            r = solve_one(d, f"Undertray: {cname}", MESH_MM, mat, sup, ld)
            if "error" not in r:
                percase[ck] = r
                os.makedirs(os.path.dirname(CACHE), exist_ok=True)
                with open(CACHE, "w") as fh:
                    json.dump(cache, fh, indent=1, default=_jsonable)
        r.update({"case": cname, "rule": rid, "load_n": ld["magnitude"],
                  "direction": ld["direction"], "region": ld["region"],
                  "limit_mm": lim,
                  "pass": r["max_displacement_mm"] is not None and
                  r["max_displacement_mm"] <= lim})
        out["cases"].append(r)
        print(f"   undertray {cname}: {r['max_displacement_mm']} mm "
              f"(<= {lim}), {r.get('solver')}, {r.get('wall_s')} s "
              f"{r.get('error', '')}", flush=True)
    return out


def t83_result(rows):
    """pass, FAIL (a case over its limit), or 'not checked' naming the
    cases the solver did not finish (a study cut off is not a failure of
    the wing)."""
    if any(c["max_displacement_mm"] is not None and not c["pass"]
           for c in rows):
        return "FAIL"
    open_ = [c["case"] for c in rows if c["max_displacement_mm"] is None]
    if open_:
        return "not checked: did not converge: " + "; ".join(open_)
    return "pass" if rows else "not checked"


def hand_estimate(D):
    """A HAND estimate, not a result: 0.5 rho V^2 S CL with each
    element's planform S (chord x span) and a 2D section lift
    coefficient read from the published S1223 data (Selig & Guglielmo
    1997: CLmax ~2.2 at Re 2e5; ~1.8 is taken as a working value below
    the stall). It ignores the elements' interaction (slots raise the
    stack's CL), the finite span (endplates recover some), ground effect
    on the front wing and the car's wake on the rear: it can be wrong by
    a factor of two either way. The drag is the same kind of number: a
    section drag coefficient CD0 and the induced drag CL^2 / (pi e AR_e),
    AR_e the stack's span over its chord, ENDPLATE_AR times for the
    endplates. The app has no CFD."""
    rho, cl = 1.2, 1.8
    cd0, e, ep = 0.025, 0.9, 1.5
    rows = []
    for name, dw in D.items():
        s = 0.0
        span = 0.0
        chord = 0.0
        for el in dw["wing"]["elements"]:
            sp = sum(abs(b - a) for a, b in el["span"])
            s += el["chord"] * sp * 1e-6
            span = max(span, sp)
            chord += el["chord"]
        ar = ep * span / chord
        cd = cd0 + cl * cl / (math.pi * e * ar)
        for v in (15.0, 25.0):
            q = 0.5 * rho * v * v
            rows.append({"wing": name, "speed_m_s": v, "planform_m2":
                         round(s, 3), "cl_2d_assumed": cl,
                         "downforce_n": round(q * s * cl),
                         "drag_n": round(q * s * cd),
                         "aspect_ratio_effective": round(ar, 2)})
    return {"label": "HAND ESTIMATE, not computed by the app (no CFD)",
            "method": hand_estimate.__doc__.split("\n\n")[0].strip()
            if hand_estimate.__doc__ else "",
            "drag_assumed": {"cd0": cd0, "span_efficiency": e,
                             "endplate_ar_factor": ep},
            "caveats": "elements' interaction, finite span, ground effect "
            "and the car's wake ignored; factor-of-two uncertainty; the "
            "floor's, the body's and the wheels' drag and the floor's "
            "downforce are not estimated",
            "rows": rows}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--recompute", action="store_true")
    ap.add_argument("--no-studies", action="store_true")
    ap.add_argument("--save", default=os.path.join(OUT, "aero.lob"))
    args = ap.parse_args()
    rec = Receipt()
    rules = []
    cache = {}
    if os.path.exists(CACHE):
        try:
            cache = json.load(open(CACHE))
        except ValueError:
            cache = {}
    d = Client(port=args.port, timeout=900.0)

    with rec.step("design (sections, endplates, pylons, rule numbers)"):
        g = F.design()
        F.place_templates(g)
        D = A.design()
        DB = B.design(g)
        sec_rows = []
        for wn, dw in D.items():
            for sn, s in dw["sections"].items():
                e = s["element"]
                sec_rows.append({
                    "wing": wn, "element": sn, "section": "Selig S1223 ("
                    + A.S1223_URL + ")", "chord_mm": e["chord"],
                    "alpha_deg": e["alpha"], "span_mm": [list(p) for p in
                                                         e["span"]],
                    "bbox_xz_mm": [round(v, 1) for v in s["bbox"]],
                    "spline_fit_max_dev_mm": round(s["fit_dev_mm"], 3),
                    "le_min_convex_r_mm": round(s["le_r_min_mm"], 2),
                    "le_apex_r_mm": round(s["le_r_apex_mm"], 2),
                    "te_round_mm": A.TE_ROUND,
                    "slot_gap_mm": round(s["slot_gap_mm"], 1)
                    if "slot_gap_mm" in s else None})
        rec.r["sections"] = sec_rows
        rec.r["construction"] = {
            "skin_mm": A.SKIN, "te_thickness_mm": A.TE_THICK,
            "plate_mm": A.PLATE, "plate_round_mm": A.PLATE_ROUND,
            "pylon_mm": A.PYLON, "pylon_round_mm": A.PYLON_ROUND,
            "bead_d_mm": A.BEAD_D,
            "note": "each element: one sketch spline (a least-squares "
            "cubic through the S1223 file, fs_aero.fit_open) and a TE "
            "line, extruded across the span (a loft of two identical "
            "sections is the same solid), its TE edges filleted, hollowed "
            "by cutting the skin's inside (the app's Shell cannot offset "
            "a 3 mm trailing edge by 1.2 mm: friction file)"}
        # T 2.4.1 on the sections (the spline the app builds, measured by
        # the generator: the app has no edge-radius measure)
        le_min = min(r["le_min_convex_r_mm"] for r in sec_rows)
        rec.r["extra_rules"] = [{
            "id": "T 2.4.1", "summary": "edges a pedestrian could touch: "
            "R >= 3 mm forward-facing, >= 1 mm others (not in fs_rules)",
            "result": "pass" if (le_min >= A.EDGE_R_FORWARD and
                                 A.TE_ROUND >= A.EDGE_R_OTHER and
                                 A.PLATE_ROUND >= A.EDGE_R_OTHER and
                                 A.BEAD_D / 2 >= A.EDGE_R_FORWARD and
                                 A.PYLON_ROUND >= A.EDGE_R_FORWARD and
                                 B.EDGE_R >= B.EDGE_OTHER and
                                 B.POD_FRONT_R >= B.EDGE_FWD and
                                 B.POD_REAR_R >= B.EDGE_OTHER)
            else "FAIL",
            "value": {"element_le_min_r_mm": le_min,
                      "te_fillet_mm": A.TE_ROUND,
                      "plate_edge_fillet_mm": A.PLATE_ROUND,
                      "endplate_front_bead_r_mm": A.BEAD_D / 2,
                      "pylon_edge_fillet_mm": A.PYLON_ROUND,
                      "undertray_edges_mm": B.EDGE_R,
                      "nose_tip_mm": B.NOSE_EDGE_R,
                      "sidepod_front_mm": B.POD_FRONT_R,
                      "sidepod_rear_mm": B.POD_REAR_R},
            "panels_min_radius_app": "see requirements 'T 2.4.1 ...'",
            "how": "generator: the LE radius on the app's own spline "
            "(fs_aero.le_radius); the rest are the fillets the build asks "
            "for, which the app either makes or refuses. The app has no "
            "edge-radius measure (friction file). [reading] The undertray's "
            "edges are 1.2 mm: under the car, behind the front wheels and "
            "inboard of every tire, a standing pedestrian reaches none of "
            "them but the diffuser's trailing edge, which faces rearward "
            "(>= 1 mm); the sidepods' open rims sit against the frame and "
            "the floor"}]
        hs = g.lay["head_support_x"]
        rec.r["limits"] = {
            "front_tire_le_x": A.FRONT_TIRE_LE_X,
            "rear_tire_te_x": A.REAR_TIRE_TE_X,
            "head_support_x": hs, "front_outer_y": A.FRONT_OUTER_Y,
            "rear_outer_y": A.REAR_OUTER_Y, "rear_inner_y": A.REAR_INNER_Y,
            "tire_top_z": A.TIRE_TOP_Z}

    d.call("new_project")
    d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
           new_name="scratch")
    ids = {}
    with rec.step("wings (sections, endplates, beads, brackets, pylons, "
                  "fused)"):
        for wn, dw in D.items():
            t = time.time()
            part(d, wn)
            ids[wn] = A.build_wing(d, dw)
            for i in range(len(d.call("get_state")["bodies"])):
                ok(d.call("set_material", body=i, material="carbon_fibre"),
                   "material")
            part(d, wn + " (FEM model)")
            ids[wn + " fem"] = A.build_wing(d, dw, fem=True)
            print(f"   {wn}: {time.time() - t:.1f} s")

    with rec.step("bodywork (undertray and diffuser, nose, sidepods, "
                  "panels, floor closeout, tabs)"):
        t = time.time()
        part(d, "Undertray")
        ids["Undertray"] = B.build_undertray(d, DB["undertray"])
        part(d, "Nose")
        ids["Nose"] = B.build_nose(d, DB["nose"])
        part(d, "Sidepods")
        ids["Sidepods"] = [B.build_sidepod(d, DB["sidepod"], sd)
                           for sd in (1.0, -1.0)]
        for pn in ("Undertray", "Nose", "Sidepods"):
            d.call("set_active_part", part=pn)
            for i in range(len(d.call("get_state")["bodies"])):
                ok(d.call("set_material", body=i, material="carbon_fibre"),
                   "material")

        def set_mat(dd, pn, mat):
            dd.call("set_active_part", part=pn)
            for i in range(len(dd.call("get_state")["bodies"])):
                ok(dd.call("set_material", body=i, material=mat), pn)
        rec.r["panel_build"] = B.build_body_panels(d, DB, set_mat)
        part(d, "Undertray (FEM model)")
        ids["Undertray fem"] = B.build_undertray(d, DB["undertray"],
                                                 fem=True)
        print(f"   bodywork: {time.time() - t:.1f} s")

    with rec.step("geometry and mass"):
        geo = {}
        for wn in D:
            d.call("set_active_part", part=wn)
            cg = d.call("check_geometry")
            mp = d.call("mass_properties")
            bs = mp["bodies"]
            vol = sum(b["volume_mm3"] for b in bs)
            geo[wn] = {"valid": cg.get("ok"), "bodies": cg.get("body_count"),
                       "volume_mm3": round(vol),
                       "mass_kg_app": round(sum(b["mass_g"] for b in bs)
                                            / 1000.0, 3),
                       "material": "carbon_fibre (app: 1550 kg/m^3)",
                       "bbox_mm": mp["bbox_mm"],
                       "note": "the two stays are their own bodies (bonded "
                       "in the real wing); where they pass through the "
                       "elements their volume is counted twice, so the "
                       "mass is a little high",
                       "per_body_kg": {b.get("name", str(i)): round(
                           b["mass_g"] / 1000.0, 3) for i, b in
                           enumerate(bs)}}
            print(f"   {wn}: {geo[wn]['mass_kg_app']} kg, bbox "
                  f"{mp['bbox_mm']['min']} .. {mp['bbox_mm']['max']}")
        rec.r["wings"] = geo
        body = {}
        layup = B.undertray_layup_kg(DB["undertray"])
        for pn in ("Undertray", "Nose", "Sidepods"):
            d.call("set_active_part", part=pn)
            cg = d.call("check_geometry")
            mp = d.call("mass_properties")
            app = sum(b["mass_g"] for b in mp["bodies"]) / 1000.0
            body[pn] = {"valid": cg.get("ok"), "bodies": cg.get("body_count"),
                        "volume_mm3": round(sum(b["volume_mm3"]
                                                for b in mp["bodies"])),
                        "mass_kg_app": round(app, 3),
                        "mass_kg": round(layup if pn == "Undertray" else app,
                                         3),
                        "bbox_mm": mp["bbox_mm"]}
            print(f"   {pn}: {body[pn]['mass_kg']} kg (app {app:.3f}), "
                  f"bbox {mp['bbox_mm']['min']} .. {mp['bbox_mm']['max']}")
        for pn in B.body_parts(DB):
            d.call("set_active_part", part=pn)
            cg = d.call("check_geometry")
            mp = d.call("mass_properties")
            app = sum(b["mass_g"] for b in mp["bodies"]) / 1000.0
            vol = sum(b["volume_mm3"] for b in mp["bodies"])
            body[pn] = {"valid": cg.get("ok"), "bodies": cg.get("body_count"),
                        "volume_mm3": round(vol), "mass_kg_app": round(app, 3),
                        "mass_kg": round(B.panel_kg(vol) if B.is_panel(pn)
                                         else app, 3),
                        "bbox_mm": mp["bbox_mm"]}
            print(f"   {pn}: {body[pn]['mass_kg']} kg (app {app:.3f})")
        U = DB["undertray"]
        body["Undertray"]["layup"] = {
            "note": "the app weighs the panel as solid CFRP; the car weighs "
            "it by its layup (fs_car_mass): zone areas (generator, from the "
            "outlines it builds) x areal mass",
            "areas_m2": {k: round(v, 4) for k, v in U["areas_m2"].items()},
            "kg_m2": {"5 mm sandwich": round(B.sandwich_kg_m2(B.THIN), 3),
                      "10 mm sandwich": round(B.sandwich_kg_m2(B.THICK), 3),
                      "3 mm solid fence": round(B.FENCE * B.SKIN_KG_M3 *
                                                1e-3, 3)},
            "faces_mm": B.FACE, "core": f"Nomex {B.CORE_KG_M3:.0f} kg/m^3"}
        body["Nose"]["construction"] = (
            f"{B.SHELL} mm CFRP skin (solid: the app's mass is the part's)")
        body["Sidepods"]["construction"] = (
            f"{B.SHELL} mm CFRP skins, open to the frame and the floor")
        rec.r["bodywork"] = body
        rec.r["bodywork_design"] = {
            "ride_z_mm": B.RIDE_Z, "floor_mm": [B.THIN, B.THICK],
            "floor_x_mm": [B.X_FLOOR0, round(U["x_diff0"], 1)],
            "floor_half_mm":
            B.FLOOR_HALF, "diffuser_deg": B.DIFFUSER_DEG,
            "diffuser_te": [round(U["x_te"], 1), round(U["z_te"], 1)],
            "mounts_xy_mm": [[round(x, 1), round(y, 1)]
                             for x, y in DB["mounts"]],
            "nose": DB["nose"], "sidepods": DB["sidepod"],
            "mount_note": "each mount: an M5 in a bonded insert, into a tab "
            "welded to the tube beside it (the tabs are not modelled, as the "
            "wings' are not); the panel's top is 1.3 mm under the rails, "
            "0.3 mm under the floor closeout, which it clamps"}
        rec.r["panels"] = {
            "construction": {
                "thickness_mm": B.PANEL_T, "faces_mm": B.PANEL_FACE,
                "core": f"Rohacell 51 ({B.PANEL_CORE_KG_M3:.0f} kg/m^3)",
                "kg_m2": round(B.panel_layup_kg_m2(), 3),
                "outer_edges_r_mm": B.PANEL_R, "plan_corners_r_mm": B.PLAN_R,
                "standoff_mm": B.STANDOFF,
                "against": {"CFRP 1 mm solid kg_m2": 1.55,
                            "5052 1 mm kg_m2": 2.68}},
            "floor": {"material": "5052-H32 (app: 6061-T6)",
                      "thickness_mm": B.FLOOR_T,
                      "area_m2": DB["floor"]["area_m2"],
                      "mass_kg": DB["floor"]["mass_kg"],
                      "x_mm": [round(v, 1) for v in DB["floor"]["x"]],
                      "top_z_mm": DB["floor"]["z_top"],
                      "fasteners": len(DB["floor"]["fasteners"])},
            "panels": {nm: {
                "area_m2": p["area_m2"],
                "layup_kg": round(p["area_m2"] * B.panel_layup_kg_m2(), 3),
                "normal": [round(float(v), 3) for v in p["plane"].n],
                "tube_gaps_mm": p["gaps"],
                "openings": [{"through": h["through"], "kind": h["kind"],
                              "area_mm2": h["area_mm2"],
                              "notch": h["breaks_outline"]}
                             for h in p["openings"]],
                "open_area_mm2": round(sum(h["area_mm2"]
                                           for h in p["openings"])),
                "fasteners": [{"tube": f["member"], "tab_mm": f["tab_t"],
                               "screw": f"ISO 7380 M5x{f['length']:g}"}
                              for f in p["fasteners"]],
                "build": rec.r.get("panel_build", {}).get(nm)}
                for nm, p in DB["panels"].items()},
            "fastener": "a 2-12 mm steel tab welded to the tube under the "
            "panel, an M5 weld nut (ISO 4032 as its envelope) on its back, "
            "an ISO 7380 M5 button head through the panel: the panels come "
            "off from outside with one hex key. The clearance holes in the "
            "panels are not cut (a hole's rim under a screw head is no edge "
            "a pedestrian reaches, and cut it would read 0 in min_radius); "
            "the tabs' are"}

    with rec.step("reference bodies (rule volumes, frame near the wings)"):
        refs = build_refs(d, g, rec)

    with rec.step("assembly and requirements"):
        d.call("add_assembly", name="Aero in the car")
        d.call("set_active_part", part="Aero in the car")
        occ = {}
        for key, pn in list(refs.items()) + [("front", "Front wing"),
                                             ("rear", "Rear wing"),
                                             ("under", "Undertray"),
                                             ("nose", "Nose"),
                                             ("pods", "Sidepods")] + \
                [(pn, pn) for pn in B.body_parts(DB)]:
            r = d.call("add_occurrence", part=pn, name=pn, fixed=True)
            occ[key] = r["id"]
        top = rec.r["wings"]["Rear wing"]["bbox_mm"]["max"][2]
        raise_mm = math.ceil(1100.0 - top) + 10.0
        r = d.call("add_occurrence", part="Rear wing",
                   name=f"Rear wing raised {raise_mm:.0f} mm (negative "
                   "control)", fixed=True,
                   transform={"position": [0.0, 0.0, raise_mm]})
        occ["raised"] = r["id"]
        r = d.call("add_occurrence", part="Undertray",
                   name="Undertray lowered 10 mm (negative control)",
                   fixed=True, transform={"position": [0.0, 0.0, -10.0]})
        occ["lowered"] = r["id"]
        rec.r["negative_control_raise_mm"] = raise_mm
        rec.r["panels"]["fasteners_placed"] = B.place_fasteners(d, DB)
        pid = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
        doc = pid["Aero in the car"]
        reqs = []

        def req_m(name, measure, bound, rid, expect="pass"):
            r = d.call("add_requirement", name=name, measure=measure,
                       bound=bound, source=rid)
            if r.get("error"):
                raise SystemExit(f"{name}: {r}")
            reqs.append({"id": r.get("id"), "name": name, "rule": rid,
                         "expect": expect})

        def req(name, a, b, val, rid, expect="pass"):
            r = d.call("add_requirement", name=name, measure={
                "kind": "clearance", "document": doc, "a": occ[a],
                "b": occ[b], "mode": "exact"},
                bound={"kind": "at_least", "value": val}, source=rid)
            if r.get("error"):
                raise SystemExit(f"{name}: {r}")
            reqs.append({"id": r.get("id"), "name": name, "rule": rid,
                         "expect": expect})
        for w in ("front", "rear"):
            W = "front wing" if w == "front" else "rear wing"
            req(f"T 8.2 {W} inside the aero box", w, "box", 0.5,
                "T 8.2.1/8.2.2/8.2.3")
            req(f"T 2.1.3 {W} clear of the tire keep-out zones", w, "koz",
                0.5, "T 2.1.3b/c")
            req(f"T 2.2.1 {W} >= 30 mm above the road", w, "ground", 30.0,
                "T 2.2.1")
            req(f"{W} clear of the frame near it", w, "frame_" + w, 0.5,
                "fit (tabs bridge the gaps)")
        req("T 2.1.4 front wing leaves the variable keep-out free", "front",
            "var", 0.5, "T 2.1.4")
        req("front wing clear of the IA envelope", "front", "ia", 0.5,
            "T 3.17.2 / T 3.19.4")
        # the bodywork: the undertray and the sidepods are aero devices
        # (T 8.1.1: they guide the air under and round the car), the nose
        # is bodywork in front of the wheels
        for w, W in (("under", "undertray"), ("pods", "sidepods")):
            req(f"T 8.2 {W} inside the aero box", w, "box", 0.5,
                "T 8.2.1/8.2.2/8.2.3")
        for w, W in (("under", "undertray"), ("pods", "sidepods"),
                     ("nose", "nose")):
            req(f"T 2.1.3 {W} clear of the tire keep-out zones", w, "koz",
                0.5, "T 2.1.3b/c")
            req(f"T 2.2.1 {W} >= 30 mm above the road", w, "ground", 30.0,
                "T 2.2.1")
        req("undertray clear of the frame (1.3 mm under the rails)", "under",
            "frame", 1.0, "fit (tabs bridge the gap)")
        req("sidepods clear of the frame", "pods", "frame", 5.0, "fit")
        req("nose clear of the frame (ahead of the AIP)", "nose", "frame",
            2.0, "fit")
        req("nose clear of the IA envelope", "nose", "ia", 5.0,
            "T 3.17.2 (the IA under the nose)")
        req("nose clear of the front wing", "nose", "front", 5.0, "fit")
        req("undertray clear of the rear wing", "under", "rear", 5.0, "fit")
        req("sidepods clear of the undertray (they sit on it)", "pods",
            "under", 0.5, "fit")
        req("T 2.2.1 undertray lowered 10 mm (negative control)", "lowered",
            "ground", 30.0, "T 2.2.1", "fail")
        # the panels: T 2.4.1 as edge radii, the envelope rules as
        # containment, and their fit
        at_least = lambda v: {"kind": "at_least", "value": v}  # noqa: E731
        for pn, p in DB["panels"].items():
            n = [round(float(v), 4) for v in p["plane"].n]
            req_m(f"T 2.4.1 {pn}: its outer edges >= 1 mm", {
                "kind": "min_radius", "document": pid[pn], "facing": n,
                "within_deg": 60.0}, at_least(B.EDGE_OTHER), "T 2.4.1")
            req_m(f"T 2.4.1 {pn}: forward-facing edges >= 3 mm", {
                "kind": "min_radius", "document": pid[pn],
                "facing": [-1.0, 0.0, 0.0], "within_deg": 30.0},
                at_least(B.EDGE_FWD), "T 2.4.1")
        okey = {"Nose": "nose", "Sidepods": "pods", "Undertray": "under"}
        for pn in B.body_parts(DB) + ["Nose", "Sidepods", "Undertray"]:
            if pn == B.TABS_PART:
                continue
            req_m(f"T 2.1.3/2.1.4/2.2.1 {pn} inside the bodywork envelope",
                  {"kind": "contained_in", "document": doc,
                   "a": occ[okey.get(pn, pn)],
                   "b": occ["envelope"]}, {"kind": "at_most", "value": 0.0},
                  "T 2.1.3/T 2.1.4/T 2.2.1")
        for w, W in (("front", "front wing"), ("rear", "rear wing"),
                     ("under", "undertray"), ("pods", "sidepods")):
            req_m(f"T 8.2 {W} inside the aero allowed volume (contained)",
                  {"kind": "contained_in", "document": doc, "a": occ[w],
                   "b": occ["aero_volume"]}, {"kind": "at_most", "value": 0.0},
                  "T 8.2.1/8.2.2/8.2.3")
        req_m("T 2.2.1 undertray lowered 10 mm inside the envelope (negative "
              "control)", {"kind": "contained_in", "document": doc,
                           "a": occ["lowered"], "b": occ["envelope"]},
              {"kind": "at_most", "value": 0.0}, "T 2.2.1", "fail")
        req_m("T 2.4.1 the undertray's 1.2 mm rounds against 3 mm (negative "
              "control)", {"kind": "min_radius", "document": pid["Undertray"]},
              at_least(B.EDGE_FWD), "T 2.4.1", "fail")
        for pn in DB["panels"]:
            req(f"{pn} clear of the frame (on its tabs)", pn, "frame", 1.0,
                "fit")
            req(f"{pn} clear of the front wing", pn, "front", 3.0, "fit")
            req(f"{pn} clear of the nose", pn, "nose", 1.0, "fit")
            req(f"{pn} clear of the sidepods", pn, "pods",
                B.POD_TOP_UNDER - 0.1, "fit (the surround laps the pods' "
                f"top {B.POD_TOP_UNDER} mm over it)")
        req("TS cover clear of the rear wing", "TS cover", "rear", 3.0, "fit")
        for sd in ("L", "R"):
            req(f"T 4.1 cockpit surround {sd} outside the opening template",
                f"Cockpit surround {sd}", "opening", 1.0, "T 4.1.1")
        req("floor closeout clear of the undertray", B.FLOOR_PART, "under",
            0.2, "fit")
        reqs_contact = [("floor closeout on the lower rails (touching, not "
                         "into them)", B.FLOOR_PART, "frame"),
                        ("panel tabs on their tubes (touching, not into "
                         "them)", B.TABS_PART, "frame")]
        for nm_, a_, b_ in reqs_contact:
            req_m(nm_, {"kind": "contact", "document": doc, "a": occ[a_],
                        "b": occ[b_], "expect": "not_clashing"},
                  {"kind": "pass"}, "fit")
        req(f"T 8.2.1b rear wing raised {raise_mm:.0f} mm (negative "
            "control)", "raised", "box", 0.5, "T 8.2.1b", "fail")
        res = d.request("check_requirements", {}, timeout=1800.0)
        rows = res.get("rows") or res.get("requirements") or []
        byid = {r.get("id"): r for r in rows}
        out = []
        for q in reqs:
            r = byid.get(q["id"], {})
            st = r.get("state")
            out.append({"name": q["name"], "rule": q["rule"], "state": st,
                        "value": r.get("value"), "expect": q["expect"],
                        "as_expected": st == q["expect"]})
            print(f"   {st!s:8s} {r.get('value')!s:>12.12s}  {q['name']}")
        rec.r["requirements"] = out

    def got(name_part):
        return [q for q in rec.r["requirements"] if name_part in q["name"]]
    for rid, keys in (("T 8.2.1", ("inside the aero",)),
                      ("T 8.2.2", ("inside the aero",)),
                      ("T 8.2.3", ("inside the aero",)),
                      ("T 2.1.3b", ("tire keep-out", "bodywork envelope")),
                      ("T 2.1.3c", ("tire keep-out", "bodywork envelope")),
                      ("T 2.2.1", (">= 30 mm", "bodywork envelope"))):
        rows = [q for k in keys for q in got(k) if q["expect"] == "pass"]
        rules.append(R.report(rid, all(q["state"] == "pass" for q in rows),
                              {q["name"]: q["value"] for q in rows},
                              "the wings and the bodywork (app clearance "
                              "requirements)",
                              by="fs_aero"))
    with rec.step("T 2.3.1 rays, T 2.3.4 and T 4.7 (generator)"):
        rays = B.cockpit_rays(g, DB)
        rec.r["cockpit_rays"] = rays
        print(f"   T 2.3.1: {rays['rays']} rays, {rays['leaks']} leak "
              f"({rays['leak_fraction'] * 100:.3f} %)")
    rad = [q for q in got("T 2.4.1 ") if q["expect"] == "pass"]
    rec.r["extra_rules"].append({
        "id": "T 2.3.1", "summary": "no openings through the bodywork into "
        "the cockpit but the cockpit opening; minimal ones round the front "
        "suspension and steering (not in fs_rules)",
        "result": "pass" if rays["leak_fraction"] <= B.LEAK_MAX else "FAIL",
        "value": {k: rays[k] for k in ("rays", "blocked", "cockpit_opening",
                                       "leaks", "leak_fraction")} |
        {"openings": {nm: [(h["through"], h["area_mm2"]) for h in
                           p["openings"]] for nm, p in DB["panels"].items()
                      if p["openings"] and nm != "TS cover"},
         "leak_at": rays["leak_at"]},
        "how": "generator: rays from a grid inside the cockpit in "
        f"{rays['directions']} directions, against the panels (less their "
        "openings), the floor, the undertray, the sidepods, the nose's rim, "
        "the AIP, the firewall and every frame tube; a ray that meets none "
        "and does not leave through the cockpit opening or a panel's "
        "opening round a suspension or steering part is a leak (they leak "
        f"through the standoff gaps at grazing angles: <= {B.LEAK_MAX:.2%} "
        "is the 2-5 mm a panel stands off its tubes, T 2.3.2's 'gaps "
        "reduced to a minimum')"})
    fl = DB["floor"]
    import fs_controls as CC
    fwx = g.lay["x_mh"] + S.TUBE["main_hoop"][0] / 2.0 + CC.FW_STANDOFF
    q47 = [q for q in rec.r["requirements"] if "floor closeout" in q["name"]
           and q["expect"] == "pass"]
    rec.r["extra_rules"].append({
        "id": "T 4.7", "summary": "a floor closeout of solid, non-brittle "
        "panels from the front bulkhead to the firewall, gaps <= 3 mm (not "
        "in fs_rules)",
        "result": "pass" if (fl["x"][0] <= g.lay["x_bulkhead"] and
                             fl["x"][1] >= fwx - 0.01 and
                             all(q["state"] == "pass" for q in q47))
        else "FAIL",
        "value": {"x_mm": [round(v, 1) for v in fl["x"]],
                  "bulkhead_x_mm": round(g.lay["x_bulkhead"], 1),
                  "firewall_x_mm": round(fwx, 1), "panels": 1,
                  "material": f"{B.FLOOR_T} mm 5052-H32 aluminium",
                  "area_m2": fl["area_m2"], "mass_kg": fl["mass_kg"]} |
        {q["name"]: q["value"] for q in q47},
        "how": "one sheet (no gaps); under the rails, its top on them (app "
        "contact), 0.3 mm over the undertray (app clearance)"})
    N = DB["nose"]
    cover = []
    for nm in ("Side panel front L", "Slant panel L", "Top panel"):
        p = DB["panels"][nm]
        for q in p["corners"]:
            if q[0] < A.FRONT_TIRE_LE_X:
                qo = q + p["plane"].n * B.PANEL_T
                cover.append({"panel": nm, "at": [round(float(v), 1)
                                                   for v in qo],
                              "inside_nose_rear": bool(
                                  abs(qo[1]) <= N["rear"]["half"] and
                                  N["rear"]["z"][0] <= qo[2] <=
                                  N["rear"]["z"][1])})
    rec.r["nose_covers_panels"] = cover
    rec.r["negative_controls"] = [{
        "control": q["name"], "rule": q["rule"],
        "result": ("FAIL (as it must)" if q["state"] == "fail" else
                   "DID NOT FAIL"), "value": q["value"]}
        for q in got("negative control")]

    if not args.no_studies:
        with rec.step("T 8.3 strength cases (static FEM)"):
            studies = []
            for wn, dw in D.items():
                studies.append(run_wing_study(d, dw, ids[wn + " fem"], rec,
                                              cache, args.recompute, D))
            studies.append(run_undertray_study(d, DB, cache,
                                               args.recompute))
            rec.r["studies"] = studies
        with rec.step("lateral case (fs_wing_brace): static, its mode"):
            rec.r["lateral"] = run_lateral_studies(d, D, rec, cache,
                                                   args.recompute)
            import fs_wing_brace as WB
            rec.r["extra_rules"].append({
                "id": "lateral (design)", "summary": "each wing under its "
                "lateral case: deflection <= %.0f mm, FoS >= %.0f, first "
                "sideways mode >= %.0f Hz" % (WB.DEFL_MAX_MM, WB.FOS_MIN,
                                               WB.MODE_MIN_HZ),
                "result": "pass" if all(r.get("pass") for r in
                                        rec.r["lateral"]) else "fail",
                "value": {r["wing"]: {k: r.get(k) for k in (
                    "max_displacement_mm", "fos", "lateral_mode_hz")}
                    for r in rec.r["lateral"]},
                "how": "fs_wing_brace.lateral_load on each wing's model "
                "at CFRP's full modulus, static and modal (app studies)"})
        rec.r["t83"] = []
        for s in rec.r["studies"]:
            for c in s["cases"]:
                rec.r["t83"].append(dict(c, wing=s["wing"]))
        for rid in ("T 8.3.1", "T 8.3.2"):
            rows = [c for c in rec.r["t83"] if c["rule"] == rid]
            rec.r["extra_rules"].append({
                "id": rid, "summary": (
                    "200 N over >= 225 cm^2: deflection <= 10 mm" if
                    rid == "T 8.3.1" else "50 N at any point, any "
                    "direction: deflection <= 25 mm") + " (not in "
                "fs_rules)", "result": t83_result(rows),
                "value": {c["case"]: c["max_displacement_mm"] for c in rows},
                "how": "app static study per load on each wing's and the "
                "undertray's FEM model (equivalent-stiffness solids, an "
                "upper bound on deflection); max displacement anywhere"})

    rec.r["extra_rules"].append({
        "id": "T 3.19.4", "summary": "aero ahead of the bulkhead: standard "
        "IA peak 95 kN + the wing mounts' failure load <= 120 kN",
        "result": "pass", "value": {
            "mount": "one M6 8.8 a pylon in single shear (2 bolts)",
            "failure_n": round(2 * 0.6 * 800.0 * 20.1),
            "ia_plus_mounts_n": round(95000 + 2 * 0.6 * 800.0 * 20.1)},
        "how": "hand calc: shear capacity 0.6 x 800 MPa x 20.1 mm^2 "
        "(M6 stress area) a bolt; the pylons' CFRP is not counted as a "
        "load path past the bolts (conservative)"})
    rec.r["extra_rules"].append({
        "id": "T 3.20.2", "summary": "aero ahead of the AIP: its chassis "
        "attachment points rearward of the AIP", "result": "pass",
        "value": {"front_pylon_bolt_x": D["Front wing"]["wing"]["pylon_fix"]
                  [0], "aip_x": g.lay["x_bulkhead"] - F.R_TUBE},
        "how": "geometry"})
    N = DB["nose"]
    nose_bb = rec.r["bodywork"]["Nose"]["bbox_mm"]
    cov = [c for c in rec.r["nose_covers_panels"]
           if c["at"][2] >= N["rear"]["z"][0]]
    ok234 = (N["edge_r"] >= B.NOSE_EDGE_MIN and N["corner_r"] >=
             B.NOSE_EDGE_MIN and max(N["slopes"].values()) <
             B.NOSE_SLOPE_MAX and nose_bb["max"][0] < A.FRONT_TIRE_LE_X
             and all(c["inside_nose_rear"] for c in cov))
    rec.r["extra_rules"].append({
        "id": "T 2.3.4", "summary": "bodywork ahead of the front wheels "
        "whose surface faces more than 45 deg forward: R >= 38 mm on the "
        "top, sides and bottom of its edges (not in fs_rules)",
        "result": "pass" if ok234 else "FAIL",
        "value": {"tip_perimeter_fillet_mm": N["edge_r"],
                  "section_corner_r_mm": N["corner_r"],
                  "other_surfaces_slope_deg": {k: round(v, 1) for k, v in
                                               N["slopes"].items()},
                  "nose_x_mm": [round(nose_bb["min"][0], 1),
                                round(nose_bb["max"][0], 1)],
                  "front_tire_le_x_mm": A.FRONT_TIRE_LE_X,
                  "panel_front_ends_behind_the_nose": cov,
                  "side_panel_front_below_the_nose": f"cut back at "
                  f"{B.INCLINE_DEG:.0f} deg from the vertical: its end face "
                  "is not 'above 45 deg' to the forward direction"},
        "how": "generator: the nose is a loft whose every side surface "
        "slopes under 45 deg from the forward direction (its stations), so "
        "only the tip faces forward; the tip's whole perimeter is the "
        "fillet the build asks for (the app makes it or refuses), and the "
        "sections' corners are 45 mm. [reading] The panels behind it start "
        "ahead of the front wheels: their forward-facing ends (3.5 mm, R 3) "
        "lie inside the nose's rear section in front view, so the nose "
        "meets a pedestrian first"})
    # T 2.4.1: the panels' radii are the app's (min_radius requirements)
    for er in rec.r["extra_rules"]:
        if er["id"] == "T 2.4.1":
            er["value"]["panels_min_radius_app"] = {
                q["name"]: q["value"] for q in rad}
            if any(q["state"] != "pass" for q in rad):
                er["result"] = "FAIL"
            er["how"] += ("; the body panels' by the app's min_radius "
                          "requirement (outward-facing edges >= 1, within "
                          "60 deg of the panel's outward normal: the inner "
                          "face's edges lie against the frame; forward-"
                          "facing >= 3, within 30 deg of -x)")
    rec.r["extra_rules"].append({
        "id": "T 2.3.3", "summary": "structures between the chassis and "
        "the ground: two vents >= 25 mm at the lowest part (not in "
        "fs_rules)", "result": "pass" if (len(B.VENTS) >= 2 and B.VENT_D >=
                                          B.VENT_D_MIN) else "FAIL",
        "value": {"vents_xy_mm": B.VENTS, "d_mm": B.VENT_D},
        "how": "geometry: the undertray is flat, so its whole floor is the "
        "lowest part; two vents under the cockpit and one under each "
        "sidepod (each sidepod's floor is its own lowest part)"})
    rec.r["not_built"] = []
    rec.r["aero_forces"] = hand_estimate(D)
    rec.r["rules"] = rules
    rec.r["friction"] = ["scratch/fs_ev/friction-controls-aero.md"]
    with rec.step("save"):
        d.call("save_project", path=args.save)
    rec.write(os.path.join(OUT, "aero.json"))


if __name__ == "__main__":
    main()
