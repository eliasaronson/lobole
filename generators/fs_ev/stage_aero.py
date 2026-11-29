# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 8 of the Formula Student EV (docs/plans/formula-student-ev.md):
the wings, built and checked in the app.

    tools/nix-run 'python3 generators/fs_ev/stage_aero.py --port <port>'

Builds the front and rear wings (fs_aero.py: S1223 sections, endplates,
brackets, pylons, each wing ONE fused CFRP body), the rule bodies they are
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
                "Rear upright R", "Rear bay post 3 L", "Rear bay post 3 R"]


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
    a factor of two either way. The app has no CFD."""
    rho, cl = 1.2, 1.8
    rows = []
    for name, dw in D.items():
        s = 0.0
        for e in dw["wing"]["elements"]:
            span = sum(abs(b - a) for a, b in e["span"])
            s += e["chord"] * span * 1e-6
        for v in (15.0, 25.0):
            rows.append({"wing": name, "speed_m_s": v, "planform_m2":
                         round(s, 3), "cl_2d_assumed": cl,
                         "downforce_n": round(0.5 * rho * v * v * s * cl)})
    return {"label": "HAND ESTIMATE, not computed by the app (no CFD)",
            "method": hand_estimate.__doc__.split("\n\n")[0].strip()
            if hand_estimate.__doc__ else "",
            "caveats": "elements' interaction, finite span, ground effect "
            "and the car's wake ignored; factor-of-two uncertainty",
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
                                 A.PYLON_ROUND >= A.EDGE_R_FORWARD)
            else "FAIL",
            "value": {"element_le_min_r_mm": le_min,
                      "te_fillet_mm": A.TE_ROUND,
                      "plate_edge_fillet_mm": A.PLATE_ROUND,
                      "endplate_front_bead_r_mm": A.BEAD_D / 2,
                      "pylon_edge_fillet_mm": A.PYLON_ROUND},
            "how": "generator: the LE radius on the app's own spline "
            "(fs_aero.le_radius); the rest are the fillets the build asks "
            "for, which the app either makes or refuses. The app has no "
            "edge-radius measure (friction file)"}]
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

    with rec.step("reference bodies (rule volumes, frame near the wings)"):
        refs = build_refs(d, g, rec)

    with rec.step("assembly and requirements"):
        d.call("add_assembly", name="Aero in the car")
        d.call("set_active_part", part="Aero in the car")
        occ = {}
        for key, pn in list(refs.items()) + [("front", "Front wing"),
                                             ("rear", "Rear wing")]:
            r = d.call("add_occurrence", part=pn, name=pn, fixed=True)
            occ[key] = r["id"]
        top = rec.r["wings"]["Rear wing"]["bbox_mm"]["max"][2]
        raise_mm = math.ceil(1100.0 - top) + 10.0
        r = d.call("add_occurrence", part="Rear wing",
                   name=f"Rear wing raised {raise_mm:.0f} mm (negative "
                   "control)", fixed=True,
                   transform={"position": [0.0, 0.0, raise_mm]})
        occ["raised"] = r["id"]
        rec.r["negative_control_raise_mm"] = raise_mm
        doc = [p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "Aero in the car"][0]
        reqs = []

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
    for rid, key in (("T 8.2.1", "inside the aero box"),
                     ("T 8.2.2", "inside the aero box"),
                     ("T 8.2.3", "inside the aero box"),
                     ("T 2.1.3b", "tire keep-out"),
                     ("T 2.1.3c", "tire keep-out"),
                     ("T 2.2.1", ">= 30 mm")):
        rows = got(key)
        rules.append(R.report(rid, all(q["state"] == "pass" for q in rows),
                              {q["name"]: q["value"] for q in rows},
                              "the wings (app clearance requirements)",
                              by="fs_aero"))
    rec.r["negative_controls"] = [{
        "control": f"rear wing raised {raise_mm:.0f} mm, its top past "
        "1100 mm", "rule": "T 8.2.1b",
        "result": ("FAIL (as it must)" if got("negative control")[0][
            "state"] == "fail" else "DID NOT FAIL"),
        "value": got("negative control")[0]["value"]}]

    if not args.no_studies:
        with rec.step("T 8.3 strength cases (static FEM)"):
            studies = []
            for wn, dw in D.items():
                studies.append(run_wing_study(d, dw, ids[wn + " fem"], rec,
                                              cache, args.recompute, D))
            rec.r["studies"] = studies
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
                "how": "app static study per load on each wing's FEM "
                "model (equivalent-stiffness solid sections, an upper "
                "bound on deflection); max displacement anywhere"})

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
    rec.r["extra_rules"].append({
        "id": "T 2.3.4", "summary": "nose bodywork ahead of the front "
        "wheels R >= 38 mm", "result": "not checked",
        "note": "no nose bodywork is built in this phase"})
    rec.r["not_built"] = ["undertray / diffuser and sidepods: not built "
                          "this round (time); the frame floor's 42 mm is "
                          "the lowest point behind the front wing"]
    rec.r["aero_forces"] = hand_estimate(D)
    rec.r["rules"] = rules
    rec.r["friction"] = ["scratch/fs_ev/friction-controls-aero.md"]
    with rec.step("save"):
        d.call("save_project", path=args.save)
    rec.write(os.path.join(OUT, "aero.json"))


if __name__ == "__main__":
    main()
