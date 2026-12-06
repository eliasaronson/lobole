# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An OpenFOAM case of the half car, written from geometry.py's export.

The left half of the car in a box with a symmetry plane at y = 0; the
ground (z = 0) moves with the air, the wheels turn (a rotating wall
velocity at the rolling radius); steady RANS, simpleFoam with k-omega SST
and wall functions (no prism layers). The mesh is snappyHexMesh on a
blockMesh of BASE_M cells, refined to MEDIUM's levels less one (COARSE),
or that with the wings, the floor, the diffuser and the gap under the
floor one level finer again (FINE: 2.5 mm on the wings' curvature and
edges, 5 mm on their skins and through the floor's 36 mm gap); the pair
is the mesh-sensitivity check (cfd/README.md).

  python3 case.py write  NAME --variant diff12 --speed 20 --mesh fine
  python3 case.py run    NAME [--np 8] [--mesh-from OTHER]   (mesh + solve)

The case is in scratch/fs_ev/cfd/runs/NAME; every OpenFOAM command runs
through of.sh, its log beside it (log.<command>). Run it under
`systemd-run --user --scope -p MemoryMax=8G` (cfd/README.md).
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(ROOT, "scratch", "fs_ev", "cfd")
OF = os.path.join(HERE, "of.sh")

RHO = 1.2               # kg/m^3, as the hand estimate and fs_laptime
NU = 1.5e-5             # m^2/s, air at ~20 C
TURB_I = 0.005          # the inflow's turbulence intensity
NUT_RATIO = 10.0        # its eddy viscosity over nu

BASE_M = 0.16           # blockMesh cell (m); level n is BASE_M / 2^n
DOMAIN = {"x": (-4.0, 10.08), "y": (0.0, 3.2), "z": (0.0, 3.2)}

PATCHES = ["front_wing", "rear_wing", "floor", "diffuser", "body",
           "wheel_f", "wheel_r", "suspension", "chassis", "driver"]

# (min, max) surface level, and the feature-edge level (None: no feature
# lines, the surface snaps without them), MEDIUM's
SURF = {"front_wing": (5, 6, 6), "rear_wing": (5, 6, 6),
        "floor": (5, 5, 5), "diffuser": (5, 6, 6), "body": (4, 5, 5),
        "wheel_f": (4, 5, 5), "wheel_r": (4, 5, 5),
        "suspension": (4, 4, None), "chassis": (3, 4, None),
        "driver": (4, 4, None)}
# boxes (name, min, max, level), m, MEDIUM's
BOXES = [("wake", (-1.8, 0.0, 0.0), (7.0, 1.6, 1.8), 1),
         ("car", (-1.3, 0.0, 0.0), (4.2, 1.15, 1.45), 2),
         ("near", (-1.05, 0.0, 0.0), (2.9, 0.85, 1.2), 3),
         ("ground", (-1.0, 0.0, 0.0), (2.6, 0.75, 0.10), 4),
         ("diffwake", (1.65, 0.0, 0.0), (2.7, 0.55, 0.30), 4),
         ("underfloor", (0.25, 0.0, 0.0), (2.0, 0.50, 0.046), 5)]
# distance refinement round the wings: ((distance m, level), ...)
DIST = {"front_wing": ((0.012, 5), (0.04, 4)),
        "rear_wing": ((0.012, 5), (0.04, 4))}
# Each mesh is MEDIUM's levels plus a delta; FINE refines only where the
# downforce is made (the wings, the floor, the diffuser, the gap under the
# floor and the diffuser's wake) and keeps COARSE's levels elsewhere
# (MEDIUM in full is ~4 M cells: over an hour a solve on 8 shared cores).
MESH_DELTA = {"medium": 0, "coarse": -1, "fine": -1, "under": -1}
# UNDER: COARSE with FINE's levels under the car only (the floor, the
# diffuser, the gap under the floor and the diffuser's wake): the
# underbody's variants compared where they act, at half FINE's cost
UNDER_KEYS = {"floor", "diffuser", "underfloor", "diffwake"}
FINE_KEYS = {"front_wing", "rear_wing", "floor", "diffuser", "underfloor",
             "diffwake"}

HEADER = """FoamFile
{{
    version     2.0;
    format      ascii;
    class       {cls};
    object      {obj};
}}
"""


def foam(path, obj, body, cls="dictionary"):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(HEADER.format(cls=cls, obj=obj) + body)


def write_case(name, variant, speed, mesh, iters, np_):
    case = os.path.join(OUT, "runs", name)
    if os.path.exists(case):
        shutil.rmtree(case)
    geo = os.path.join(OUT, "geom", variant)
    with open(os.path.join(OUT, "geom", "manifest.json")) as f:
        man = json.load(f)
    patches = [p for p in PATCHES if os.path.exists(
        os.path.join(geo, p + ".stl"))]
    tri = os.path.join(case, "constant", "triSurface")
    os.makedirs(tri)
    for p in patches:
        shutil.copy(os.path.join(geo, p + ".stl"), tri)
    dl = MESH_DELTA[mesh]

    def lv(n, key=None):
        refined = FINE_KEYS if mesh == "fine" else \
            UNDER_KEYS if mesh == "under" else set()
        return max(0, n + dl + (1 if key in refined
                                else 0))

    # blockMesh
    (x0, x1), (y0, y1), (z0, z1) = DOMAIN["x"], DOMAIN["y"], DOMAIN["z"]
    n = [round((x1 - x0) / BASE_M), round((y1 - y0) / BASE_M),
         round((z1 - z0) / BASE_M)]
    foam(os.path.join(case, "system", "blockMeshDict"), "blockMeshDict", f"""
scale 1;
vertices
(
    ({x0} {y0} {z0}) ({x1} {y0} {z0}) ({x1} {y1} {z0}) ({x0} {y1} {z0})
    ({x0} {y0} {z1}) ({x1} {y0} {z1}) ({x1} {y1} {z1}) ({x0} {y1} {z1})
);
blocks ( hex (0 1 2 3 4 5 6 7) ({n[0]} {n[1]} {n[2]}) simpleGrading (1 1 1) );
boundary
(
    inlet    {{ type patch;    faces ((0 4 7 3)); }}
    outlet   {{ type patch;    faces ((1 2 6 5)); }}
    ground   {{ type wall;     faces ((0 3 2 1)); }}
    top      {{ type patch;    faces ((4 5 6 7)); }}
    side     {{ type patch;    faces ((3 7 6 2)); }}
    sym      {{ type symmetryPlane; faces ((0 1 5 4)); }}
);
""")
    # feature edges
    feats = [p for p in patches if SURF[p][2] is not None]
    body = "".join(f"""
{p}.stl
{{
    extractionMethod    extractFromSurface;
    includedAngle       150;
    subsetFeatures {{ nonManifoldEdges no; openEdges yes; }}
    writeObj            no;
}}
""" for p in feats)
    foam(os.path.join(case, "system", "surfaceFeatureExtractDict"),
         "surfaceFeatureExtractDict", body)

    geom = "".join(f"    {p}.stl {{ type triSurfaceMesh; name {p}; }}\n"
                   for p in patches)
    geom += "".join(f"    {b} {{ type box; min ({lo[0]} {lo[1]} {lo[2]}); "
                    f"max ({hi[0]} {hi[1]} {hi[2]}); }}\n"
                    for b, lo, hi, _ in BOXES)
    features = "".join(f"        {{ file \"{p}.eMesh\"; level "
                       f"{lv(SURF[p][2], p)}; }}\n" for p in feats)
    surfs = ""
    for p in patches:
        a, b, _ = SURF[p]
        surfs += (f"        {p} {{ level ({lv(a, p)} {lv(b, p)}); patchInfo "
                  f"{{ type wall; inGroups (car); }} }}\n")
    regions = "".join(f"        {b} {{ mode inside; levels ((1e15 {lv(l, b)})); }}\n"
                      for b, _, _, l in BOXES)
    for p, lvls in DIST.items():
        if p in patches:
            s = " ".join(f"({dd} {lv(l, p)})" for dd, l in lvls)
            regions += f"        {p} {{ mode distance; levels ({s}); }}\n"
    foam(os.path.join(case, "system", "snappyHexMeshDict"),
         "snappyHexMeshDict", f"""
castellatedMesh true;
snap            true;
addLayers       false;
geometry
{{
{geom}}}
castellatedMeshControls
{{
    maxLocalCells 3000000;
    maxGlobalCells 14000000;
    minRefinementCells 10;
    maxLoadUnbalance 0.10;
    nCellsBetweenLevels 3;
    features
    (
{features}    );
    refinementSurfaces
    {{
{surfs}    }}
    resolveFeatureAngle 30;
    refinementRegions
    {{
{regions}    }}
    locationInMesh (8.0131 2.9137 2.9171);
    allowFreeStandingZoneFaces true;
}}
snapControls
{{
    nSmoothPatch 3;
    tolerance 2.0;
    nSolveIter 50;
    nRelaxIter 5;
    nFeatureSnapIter 10;
    implicitFeatureSnap false;
    explicitFeatureSnap true;
    multiRegionFeatureSnap false;
}}
addLayersControls
{{
    relativeSizes true;
    layers {{}}
    expansionRatio 1.0;
    finalLayerThickness 0.3;
    minThickness 0.1;
}}
meshQualityControls
{{
    #includeEtc "caseDicts/meshQualityDict"
    minFaceWeight 0.02;
    nSmoothScale 4;
    errorReduction 0.75;
}}
mergeTolerance 1e-6;
""")
    foam(os.path.join(case, "system", "decomposeParDict"), "decomposeParDict",
         f"numberOfSubdomains {np_};\nmethod scotch;\n")

    # fields
    k = 1.5 * (TURB_I * speed) ** 2
    om = k / (NUT_RATIO * NU)
    wr = man["wheels"]
    rr = wr["rolling_r_mm"] * 1e-3
    omega_w = speed / rr
    wheel = {}
    for p, key in (("wheel_f", "front"), ("wheel_r", "rear")):
        c = [v * 1e-3 for v in wr[key]]
        # axis -y: the bottom of the wheel moves +x with the ground
        wheel[p] = (f"type rotatingWallVelocity; origin ({c[0]} {c[1]} "
                    f"{c[2]}); axis (0 -1 0); omega {omega_w:.4f};")
    fields = {
        "U": ("volVectorField", "[0 1 -1 0 0 0 0]", f"({speed} 0 0)", {
            "inlet": f"type fixedValue; value uniform ({speed} 0 0);",
            "outlet": "type inletOutlet; inletValue uniform (0 0 0); "
                      "value $internalField;",
            "ground": f"type fixedValue; value uniform ({speed} 0 0);",
            "car": "type noSlip;", **wheel}),
        "p": ("volScalarField", "[0 2 -2 0 0 0 0]", "0", {
            "inlet": "type zeroGradient;",
            "outlet": "type fixedValue; value uniform 0;",
            "ground": "type zeroGradient;", "car": "type zeroGradient;"}),
        "k": ("volScalarField", "[0 2 -2 0 0 0 0]", f"{k:.6g}", {
            "inlet": f"type fixedValue; value uniform {k:.6g};",
            "outlet": "type inletOutlet; inletValue $internalField; "
                      "value $internalField;",
            "ground": "type kqRWallFunction; value $internalField;",
            "car": "type kqRWallFunction; value $internalField;"}),
        "omega": ("volScalarField", "[0 0 -1 0 0 0 0]", f"{om:.6g}", {
            "inlet": f"type fixedValue; value uniform {om:.6g};",
            "outlet": "type inletOutlet; inletValue $internalField; "
                      "value $internalField;",
            "ground": "type omegaWallFunction; value $internalField;",
            "car": "type omegaWallFunction; value $internalField;"}),
        "nut": ("volScalarField", "[0 2 -1 0 0 0 0]", "0", {
            "inlet": "type calculated; value uniform 0;",
            "outlet": "type calculated; value uniform 0;",
            "ground": "type nutkWallFunction; value uniform 0;",
            "car": "type nutkWallFunction; value uniform 0;"}),
    }
    for fn, (cls, dim, internal, bc) in fields.items():
        bc = dict(bc)
        for p in ("top", "side"):
            bc.setdefault(p, "type slip;")
        if fn in ("k", "omega", "nut", "p"):
            for p in ("wheel_f", "wheel_r"):
                bc.setdefault(p, bc["car"])
        lines = "\n".join(f"    {p} {{ {v} }}" for p, v in bc.items())
        foam(os.path.join(case, "0.orig", fn), fn, f"""
dimensions      {dim};
internalField   uniform {internal};
boundaryField
{{
    #includeEtc "caseDicts/setConstraintTypes"
{lines}
}}
""", cls=cls)

    foam(os.path.join(case, "constant", "transportProperties"),
         "transportProperties",
         f"transportModel Newtonian;\nnu {NU};\n")
    foam(os.path.join(case, "constant", "turbulenceProperties"),
         "turbulenceProperties",
         "simulationType RAS;\nRAS { RASModel kOmegaSST; turbulence on; "
         "printCoeffs on; }\n")
    foam(os.path.join(case, "system", "fvSchemes"), "fvSchemes", """
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1;
              grad(k) cellLimited Gauss linear 1;
              grad(omega) cellLimited Gauss linear 1; }
divSchemes
{
    default         none;
    div(phi,U)      bounded Gauss linearUpwindV grad(U);
    div(phi,k)      bounded Gauss upwind;
    div(phi,omega)  bounded Gauss upwind;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear limited 0.5; }
interpolationSchemes { default linear; }
snGradSchemes { default limited 0.5; }
wallDist { method meshWave; }
""")
    foam(os.path.join(case, "system", "fvSolution"), "fvSolution", """
solvers
{
    p { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0.05; }
    Phi { $p; }
    "(U|k|omega)" { solver smoothSolver; smoother GaussSeidel;
                    tolerance 1e-8; relTol 0.1; nSweeps 1; }
}
SIMPLE
{
    nNonOrthogonalCorrectors 0;
    consistent yes;
    residualControl { p 1e-5; U 1e-6; "(k|omega)" 1e-6; }
}
potentialFlow { nNonOrthogonalCorrectors 5; }
relaxationFactors
{
    equations { U 0.7; k 0.5; omega 0.5; }
    fields { p 0.7; }
}
cache { grad(U); }
""")
    fos = ""
    groups = {p: [p] for p in patches}
    groups["car"] = patches
    for gname, pl in groups.items():
        fos += f"""
    forces_{gname}
    {{
        type forces; libs (forces);
        writeControl timeStep; writeInterval 1;
        patches ({' '.join(pl)});
        rho rhoInf; rhoInf {RHO};
        CofR (0 0 0);
        log false;
    }}
"""
    foam(os.path.join(case, "system", "controlDict"), "controlDict", f"""
application     simpleFoam;
startFrom       latestTime;
startTime       0;
stopAt          endTime;
endTime         {iters};
deltaT          1;
writeControl    timeStep;
writeInterval   {iters};
purgeWrite      0;
writeFormat     binary;
writePrecision  8;
writeCompression off;
timeFormat      general;
timePrecision   6;
runTimeModifiable true;
functions
{{
    residuals {{ type solverInfo; libs (utilityFunctionObjects);
                 fields (U p k omega); writeResidualFields no; }}
    yPlus {{ type yPlus; libs (fieldFunctionObjects);
             writeControl writeTime; }}
    wallShearStress {{ type wallShearStress; libs (fieldFunctionObjects);
             writeControl writeTime; patches (car); }}
{fos}
}}
""")
    meta = {"name": name, "variant": variant, "speed_m_s": speed,
            "mesh": mesh, "iters": iters, "np": np_, "base_m": BASE_M,
            "domain": DOMAIN, "rho": RHO, "nu": NU, "k_in": k,
            "omega_in": om, "wheel_omega_rad_s": omega_w,
            "patches": patches, "levels_delta": dl}
    with open(os.path.join(case, "case.json"), "w") as f:
        json.dump(meta, f, indent=1)
    open(os.path.join(case, "case.foam"), "w").close()
    return case


def sh(case, cmd, log, np_=None, timeout=None):
    """One OpenFOAM command through of.sh, its log in the case."""
    full = [OF] + (["mpirun", "-np", str(np_), "--bind-to", "none"]
                   if np_ else []) + cmd + (["-parallel"] if np_ else [])
    t = time.time()
    with open(os.path.join(case, "log." + log), "w") as f:
        r = subprocess.run(full, cwd=case, stdout=f, stderr=subprocess.STDOUT,
                           timeout=timeout)
    dt = time.time() - t
    print(f"   {log}: {dt:.0f} s, exit {r.returncode}", flush=True)
    if r.returncode != 0:
        raise SystemExit(f"{log} failed; see {case}/log.{log}")
    return dt


def run(name, np_, mesh_from=None, mesh_only=False, solve_only=False):
    case = os.path.join(OUT, "runs", name)
    times = {}
    if solve_only:
        pass
    elif mesh_from:
        # the same mesh as another case (a speed or angle-free change)
        src = os.path.join(OUT, "runs", mesh_from)
        for i in range(np_):
            pd = os.path.join(case, f"processor{i}")
            os.makedirs(pd, exist_ok=True)
            shutil.copytree(os.path.join(src, f"processor{i}", "constant"),
                            os.path.join(pd, "constant"), dirs_exist_ok=True)
        shutil.copy(os.path.join(src, "log.checkMesh"),
                    os.path.join(case, "log.checkMesh"))
        with open(os.path.join(case, "mesh_from"), "w") as f:
            f.write(mesh_from + "\n")
        shutil.copytree(os.path.join(src, "constant", "polyMesh"),
                        os.path.join(case, "constant", "polyMesh"),
                        dirs_exist_ok=True)
    else:
        times["blockMesh"] = sh(case, ["blockMesh"], "blockMesh")
        times["surfaceFeatureExtract"] = sh(case, ["surfaceFeatureExtract"],
                                            "surfaceFeatureExtract")
        times["decomposePar"] = sh(case, ["decomposePar", "-force"],
                                   "decomposePar")
        times["snappyHexMesh"] = sh(case, ["snappyHexMesh", "-overwrite"],
                                    "snappyHexMesh", np_)
        times["checkMesh"] = sh(case, ["checkMesh", "-constant"],
                                "checkMesh", np_)
    if mesh_only:
        return
    sh(case, ["bash", "-c", ". $WM_PROJECT_DIR/bin/tools/RunFunctions && "
              "restore0Dir -processor"], "restore0Dir")
    times["potentialFoam"] = sh(case, ["potentialFoam"], "potentialFoam",
                                np_)
    times["simpleFoam"] = sh(case, ["simpleFoam"], "simpleFoam", np_)
    with open(os.path.join(case, "times.json"), "w") as f:
        json.dump(times, f, indent=1)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("write")
    w.add_argument("name")
    w.add_argument("--variant", required=True)
    w.add_argument("--speed", type=float, required=True)
    w.add_argument("--mesh", choices=list(MESH_DELTA), default="coarse")
    w.add_argument("--iters", type=int, default=1000)
    w.add_argument("--np", type=int, default=8)
    r = sub.add_parser("run")
    r.add_argument("name")
    r.add_argument("--np", type=int, default=8)
    r.add_argument("--mesh-from", default=None)
    r.add_argument("--mesh-only", action="store_true")
    r.add_argument("--solve-only", action="store_true")
    a = ap.parse_args()
    if a.cmd == "write":
        print(write_case(a.name, a.variant, a.speed, a.mesh, a.iters, a.np))
    else:
        run(a.name, a.np, a.mesh_from, a.mesh_only, a.solve_only)


if __name__ == "__main__":
    sys.exit(main())
