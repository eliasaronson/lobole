# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The forces of each finished case, as the whole car's.

Reads each case's `forces_<group>` output (the half car: every force and
pitch moment doubled), averages the last AVG iterations and says how
flat they are; derives ClA = L / q, CdA = D / q (m^2), and the aero
balance: the front axle's share of the downforce, from the pitch moment
about the front contact patch (the front axle at x = 0 on the ground),
the extra rear load being M_y / wheelbase.

  python3 post.py NAME [NAME ...]          one JSON per case + a table
  python3 post.py --summary OUT.json NAME ...

Convergence: a coefficient is `flat` when the mean of the last AVG
iterations differs from the mean of the AVG before it by under FLAT_TOL
of its value (or 0.005 m^2 absolute), and the residuals are read off the
solverInfo output.
"""
import argparse
import glob
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(ROOT, "scratch", "fs_ev", "cfd")

AVG = 200
FLAT_TOL = 0.02


def _dat(path):
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            rows.append([float(v) for v in line.replace("(", " ")
                         .replace(")", " ").split()])
    return np.asarray(rows)


def _latest(case, fo, fname):
    paths = sorted(glob.glob(os.path.join(case, "postProcessing", fo, "*",
                                          fname)),
                   key=lambda p: float(p.split(os.sep)[-2]))
    if not paths:
        return None
    return np.vstack([_dat(p) for p in paths])


def case_result(name):
    case = os.path.join(OUT, "runs", name)
    with open(os.path.join(case, "case.json")) as f:
        meta = json.load(f)
    with open(os.path.join(OUT, "geom", "manifest.json")) as f:
        man = json.load(f)
    wb = man["wheelbase_mm"] * 1e-3
    q = 0.5 * meta["rho"] * meta["speed_m_s"] ** 2
    groups = ["car"] + meta["patches"]
    # (the variant as the case is named: a finished case kept under a
    # new name, a link in runs/, reports as its new variant)
    parts = name.split("_")
    variant = parts[1] if len(parts) == 3 else meta["variant"]
    res = {"case": name, "variant": variant, "mesh": meta["mesh"],
           "speed_m_s": meta["speed_m_s"], "q_pa": q, "groups": {}}
    for g in groups:
        F = _latest(case, f"forces_{g}", "force.dat")
        Mo = _latest(case, f"forces_{g}", "moment.dat")
        if F is None or Mo is None or len(F) < 2 * AVG:
            res["groups"][g] = {"error": "too few iterations"}
            continue
        it = F[:, 0]
        fx, fz = 2 * F[:, 1], 2 * F[:, 3]          # total, whole car
        my = 2 * Mo[:, 2]
        lift = -fz                                  # downforce +
        a = slice(-AVG, None)
        b = slice(-2 * AVG, -AVG)
        cla, cda = lift / q, fx / q
        rear = my / wb
        row = {"iterations": int(it[-1]),
               "downforce_n": round(float(lift[a].mean()), 1),
               "drag_n": round(float(fx[a].mean()), 1),
               "cla_m2": round(float(cla[a].mean()), 4),
               "cda_m2": round(float(cda[a].mean()), 4),
               "cla_std": round(float(cla[a].std()), 4),
               "cda_std": round(float(cda[a].std()), 4),
               "front_downforce_n": round(float((lift - rear)[a].mean()), 1),
               "rear_downforce_n": round(float(rear[a].mean()), 1),
               "pressure_drag_n": round(float(2 * F[a, 4].mean()), 1),
               "viscous_drag_n": round(float(2 * F[a, 7].mean()), 1)}
        lm = lift[a].mean()
        row["front_pct"] = round(float(100 * (lift - rear)[a].mean() / lm),
                                 1) if abs(lm) > 1 else None
        dcl = abs(cla[a].mean() - cla[b].mean())
        dcd = abs(cda[a].mean() - cda[b].mean())
        row["cla_drift"] = round(float(dcl), 4)
        row["cda_drift"] = round(float(dcd), 4)
        row["flat"] = bool(dcl < max(FLAT_TOL * abs(cla[a].mean()), 0.005)
                           and dcd < max(FLAT_TOL * abs(cda[a].mean()),
                                         0.005))
        res["groups"][g] = row
    rp = sorted(glob.glob(os.path.join(case, "postProcessing", "residuals",
                                       "*", "solverInfo.dat")),
                key=lambda p: float(p.split(os.sep)[-2]))
    if rp:
        lines = open(rp[-1]).read().splitlines()
        hdr = [ln for ln in lines if ln.startswith("#")][-1].lstrip("#").split()
        last = [ln for ln in lines if not ln.startswith("#")][-1].split()
        res["residuals_initial_last"] = {
            h.replace("_initial", ""): float(last[i])
            for i, h in enumerate(hdr) if h.endswith("_initial")}
    cm = os.path.join(case, "log.checkMesh")
    if os.path.exists(cm):
        txt = open(cm).read()
        for ln in txt.splitlines():
            if ln.strip().startswith("cells:"):
                res["cells"] = int(ln.split()[-1])
        res["mesh_ok"] = "Mesh OK." in txt
        res["mesh_failed_checks"] = [ln.strip() for ln in txt.splitlines()
                                     if ln.strip().startswith("***")]
    with open(os.path.join(case, "result.json"), "w") as f:
        json.dump(res, f, indent=1)
    return res


def table(results):
    print(f"{'case':22s} {'cells':>9s} {'ClA':>7s} {'CdA':>7s} {'L/D':>5s} "
          f"{'front%':>7s} flat")
    for r in results:
        c = r["groups"].get("car", {})
        if "cla_m2" not in c:
            print(f"{r['case']:22s} {c}")
            continue
        print(f"{r['case']:22s} {r.get('cells', 0):9d} {c['cla_m2']:7.3f} "
              f"{c['cda_m2']:7.3f} {c['cla_m2'] / c['cda_m2']:5.2f} "
              f"{c['front_pct']:7.1f} {c['flat']}")
        for g, v in r["groups"].items():
            if g == "car" or "cla_m2" not in v:
                continue
            print(f"   {g:18s} L {v['downforce_n']:7.1f} N  D "
                  f"{v['drag_n']:6.1f} N  ClA {v['cla_m2']:6.3f} CdA "
                  f"{v['cda_m2']:6.3f} front% {v['front_pct']}")


COMMIT = os.path.join(HERE, "aero_cfd.json")


def _coeffs(r):
    c = r["groups"]["car"]
    return {"cla_m2": c["cla_m2"], "cda_m2": c["cda_m2"],
            "front_pct": c["front_pct"],
            "downforce_n": c["downforce_n"], "drag_n": c["drag_n"],
            "speed_m_s": r["speed_m_s"], "mesh": r["mesh"],
            "cells_half": r.get("cells"), "flat": c["flat"],
            "case": r["case"],
            "components": {g: {"cla_m2": v["cla_m2"], "cda_m2": v["cda_m2"],
                               "front_pct": v["front_pct"],
                               "downforce_n": v["downforce_n"],
                               "drag_n": v["drag_n"]}
                           for g, v in r["groups"].items()
                           if g != "car" and "cla_m2" in v}}


def commit(results, built, ref_mesh, speed):
    """aero_cfd.json: each variant at the reference mesh and speed (the
    coefficients fs_laptime and the aero stage read), the variants'
    undertray mass against the built one, and the checks beside them."""
    with open(os.path.join(OUT, "geom", "manifest.json")) as f:
        man = json.load(f)
    by = {(r["variant"], r["mesh"], r["speed_m_s"]): r for r in results}
    kg_built = man["variants"][built]["undertray_layup_kg"]
    configs = {}
    for (v, m, sp), r in sorted(by.items()):
        if m == ref_mesh and sp == speed:
            c = _coeffs(r)
            mv = man["variants"][v]
            c["undertray"] = mv.get("undertray", {"diffuser_deg":
                                                  mv.get("diffuser_deg")})
            if mv.get("wings"):
                c["wings"] = mv["wings"]
            c["d_mass_kg"] = round(man["variants"][v]["undertray_layup_kg"]
                                   - kg_built, 3)
            configs[v] = c
    checks = {"mesh": [], "speed": []}
    for (v, m, sp), r in sorted(by.items()):
        if m != ref_mesh and sp == speed:
            checks["mesh"].append(_coeffs(r))
        if sp != speed:
            checks["speed"].append(_coeffs(r))
    out = {"label": "CFD: OpenFOAM v2512 (external), not the app; "
           "generators/fs_ev/cfd/README.md",
           "method": "half car, symmetry plane, moving ground, rotating "
           "wheels, steady RANS k-omega SST with wall functions, "
           "snappyHexMesh; whole-car numbers (the half doubled)",
           "built": built, "reference": {"mesh": ref_mesh,
                                         "speed_m_s": speed},
           "rho": 1.2, "geometry_obj_sha256_16": man["obj_sha256_16"],
           "configs": configs, "checks": checks}
    with open(COMMIT, "w") as f:
        json.dump(out, f, indent=1)
    print("wrote", COMMIT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="+")
    ap.add_argument("--summary", default=None)
    ap.add_argument("--commit", action="store_true")
    ap.add_argument("--built", default="built")
    ap.add_argument("--ref-mesh", default="fine")
    ap.add_argument("--speed", type=float, default=20.0)
    a = ap.parse_args()
    res = [case_result(n) for n in a.names]
    table(res)
    if a.summary:
        with open(a.summary, "w") as f:
            json.dump(res, f, indent=1)
    if a.commit:
        commit(res, a.built, a.ref_mesh, a.speed)


if __name__ == "__main__":
    main()
