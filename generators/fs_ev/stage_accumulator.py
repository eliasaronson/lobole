# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 6 of the Formula Student EV (docs/plans/formula-student-ev.md): the
accumulator, built and checked in the app.

    tools/nix-run 'python3 generators/fs_ev/stage_accumulator.py --port <port>'

Builds: the frame (fs_frame.design() + fs_frame.build, split into four parts
by what each member is to the accumulator: the rear impact structure, the
other impact structure, the bolted (removable) members, and the rest), the
segments with their 420 cells, the sheet-metal container, its mounts, the
insulation and the electrical envelopes; then asks the app: the sheet-metal
checks and flat patterns (DXF blanks), geometry, mass and CoG, the clash
sweep, the placement rules as clearance requirements against the frame's
parts (T 3.15.3, EV 5.5.1), the segment removal path as insertion checks
(EV 5.3.3 out of the car; the lift out of the frame in it), EV 5.3.4 as
requirements (and its negative control, a 29s section), and the 40/40/20 g
load cases (EV 5.5.8) as static assembly studies with the cells' load on the
faces they bear on. Writes scratch/fs_ev/accumulator.json.

The studies are cached (scratch/fs_ev/cache/accumulator_studies.json, keyed
on the design and the study set-up); `--recompute` runs them again.
"""
import argparse
import copy
import hashlib
import inspect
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
import fs_accumulator as A         # noqa: E402
from stage_frame import Receipt, _jsonable   # noqa: E402
from lobole.client import Client   # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")
CACHE = os.path.join(OUT, "cache", "accumulator_studies.json")
DXF_DIR = os.path.join(OUT, "accumulator_dxf")
MESH_MM = 5.0     # two elements' worth of a 2.5 mm wall's span per element:
#                   the walls are crossed by about one quadratic tet

FRAME_PARTS = {
    "rear": "Frame: rear impact structure",
    "impact": "Frame: other impact structure",
    "removable": "Frame: bolted (removable) members",
    "rest": "Frame: other members",
}


def frame_group(m):
    """What a member is to the accumulator (fs_frame's roles and kinds)."""
    if "(bolted)" in m["name"] or m["name"].startswith("MH brace"):
        return "removable"      # fs_frame: the rear bay's top and the main
        #                         hoop braces are bolted so the TSAC lifts out
    if m["kind"] == "rear impact":
        return "rear"
    if m["role"] == "impact":
        return "impact"
    return "rest"


def ok_regen(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


# ---------------------------------------------------------------------------
def build_frame_parts(d, g, rec):
    """The frame, one part per group, each built by fs_frame.build on the
    graph's members of that group. A member whose cope partner sits in
    another part keeps its uncoped end: that metal lies inside the partner's
    own envelope, so a clearance to the group is never larger than to the
    same members of the welded frame (conservative)."""
    out = {}
    for key, part in FRAME_PARTS.items():
        sub = copy.copy(g)
        sub.members = [copy.deepcopy(m) for m in g.members
                       if frame_group(m) == key]
        if not sub.members:
            continue
        t = time.time()
        d.call("add_part", name=part)
        d.call("set_active_part", part=part)
        d.call("set_tube_rules", material=F.MATERIAL, former_radii_mm=F.FORMERS)
        F.build(d, sub)
        bodies = d.call("get_state")["bodies"]
        for i in range(len(bodies)):
            d.call("set_material", body=i, material=F.MATERIAL)
        out[key] = {"part": part, "members": [m["name"] for m in sub.members],
                    "bodies": len(bodies), "wall_s": round(time.time() - t, 1)}
    rec.r["frame_parts"] = out
    return out


def build_accumulator_parts(d, g, rec):
    ms, shapes, tabs = A.mounts(g)
    t = time.time()
    made = {"segment": A.build_segment(d)}
    seg_s = time.time() - t
    for key, fn in (("floor", A.build_floor), ("u", A.build_u),
                    ("side", A.build_side), ("wall", A.build_internal_wall),
                    ("partition", A.build_partition), ("lid", A.build_lid),
                    ("liners", A.build_liners),
                    ("envelopes", A.build_envelopes),
                    ("plugs", A.build_plugs)):
        made[key] = fn(d)
    for i, key in enumerate(shapes):
        made[f"bracket{i}"] = A.build_bracket(d, i, key)
        made[f"tab{i}"] = A.build_tab(d, i, key)
        made[f"gusset{i}"] = A.build_gusset(d, i, key)
    rec.r["parts_build"] = {"segment_s": round(seg_s, 2),
                            "all_s": round(time.time() - t, 1)}
    rec.r["mounts"] = [{k: m[k] for k in ("name", "node", "member", "d_tube",
                                          "bolt_offset_from_node_mm",
                                          "placement", "shape", "tab")} for m in ms]
    for m in rec.r["mounts"]:
        mm = [x for x in ms if x["name"] == m["name"]][0]
        gm = A.bracket_geometry(*mm["key"])
        m["bolt_car_mm"] = [round(v, 1) for v in A.place(
            mm, (0.0, gm["y_bolt"], A.Z_BR))]
        m["washer_clear_mm"] = round(gm["washer_clear_mm"], 1)
        m["leg_out_mm"] = round(gm["leg_out_mm"], 1)
        m["edge_over_hole"] = round(A.EDGE / A.HOLE, 2)
    return made, ms


def occ(d, part, name, position=(0, 0, 0), orientation=(0, 0, 0, 1)):
    r = d.call("add_occurrence", part=part, name=name, fixed=True,
               transform={"position": [float(v) for v in position],
                          "orientation": [float(v) for v in orientation]})
    if r.get("error"):
        raise SystemExit(f"{name}: {r}")
    return r["id"]


def place_open(d):
    """TSAC open: the container as it stands with its lid off."""
    d.call("add_assembly", name="TSAC open")
    d.call("set_active_part", part="TSAC open")
    o = {}
    for key in ("floor", "u", "side", "partition", "liners", "envelopes"):
        o[key] = occ(d, A.PARTS[key], A.PARTS[key])
    for k in range(1, A.SECTIONS):
        dy = A.internal_wall_y(k)[0] - A.internal_wall_y(1)[0]
        o[f"wall{k}"] = occ(d, A.PARTS["wall"], f"{A.PARTS['wall']} {k}",
                            (0.0, dy, 0.0))
    return o


def place_box(d):
    d.call("add_assembly", name="TSAC box")
    d.call("set_active_part", part="TSAC box")
    o = {"open": occ(d, "TSAC open", "TSAC open"),
         "lid": occ(d, A.PARTS["lid"], A.PARTS["lid"]),
         "plugs": occ(d, A.PARTS["plugs"], A.PARTS["plugs"])}
    for k in range(A.SECTIONS):
        o[f"seg{k}"] = occ(d, A.PARTS["segment"], f"Segment {k + 1}",
                           A.segment_origin(k))
    return o


def place_shell(d):
    """TSAC shell: the container's outside (floor, walls, lid) and what is
    fixed to its outside (the envelopes). Everything else is inside these
    walls, so nothing else can be nearer the frame: the placement clearances
    are measured on this, not on the box with its 420 cells."""
    d.call("add_assembly", name="TSAC shell")
    d.call("set_active_part", part="TSAC shell")
    return {key: occ(d, A.PARTS[key], A.PARTS[key])
            for key in ("floor", "u", "side", "lid", "envelopes")}


def build_segment_envelope(d, name="Segment envelope (lift check)"):
    """The segment's outline as one prism (its chamfered holder outline,
    from the floor liner to the sense board's top): what a lift past the
    frame needs, without 84 cell bodies."""
    A._new_part(d, name)
    A._extrude(d, "Segment envelope", A._plane_z(0.0),
               A._chamfered(0.0, 0.0, A.MOD_X, A.MOD_Y, A.CHAMFER),
               A.MOD_Z + A.SENSE_BOARD[2])
    return name


def place_mounts(d, ms, asm="TSAC mounts"):
    d.call("add_assembly", name=asm)
    d.call("set_active_part", part=asm)
    o = {}
    for m in ms:
        o[m["name"]] = occ(d, A.bracket_part(m["shape"]),
                           "Bracket " + m["name"], m["position"],
                           m["orientation"])
        for j, dx in enumerate((-1.0, 1.0)):
            p = A.place(m, (dx * (A.BRACKET_W / 2 - A.GUSSET_T / 2), 0.0, 0.0))
            o[m["name"] + f" g{j}"] = occ(
                d, A.gusset_part(m["shape"]), f"Gusset {m['name']} {j + 1}",
                (p[0], p[1], 0.0), m["orientation"])
    return o


def place_fem(d, ms):
    """The container's structure as top-level occurrences (assembly study
    participants): floor, walls, partition, lid, brackets, gussets. The lid
    is bolted to every wall: outer ones through its flange, internal ones
    (which reach it, EV 5.5.11) through clips; it is bonded here, and it is
    what holds the walls' tops."""
    d.call("add_assembly", name="TSAC structure (FEM)")
    d.call("set_active_part", part="TSAC structure (FEM)")
    o = {}
    for key in ("floor", "u", "side", "partition", "lid"):
        o[A.PARTS[key]] = occ(d, A.PARTS[key], A.PARTS[key])
    for k in range(1, A.SECTIONS):
        dy = A.internal_wall_y(k)[0] - A.internal_wall_y(1)[0]
        n = f"{A.PARTS['wall']} {k}"
        o[n] = occ(d, A.PARTS["wall"], n, (0.0, dy, 0.0))
    for m in ms:
        n = "Bracket " + m["name"]
        o[n] = occ(d, A.bracket_part(m["shape"]), n, m["position"],
                   m["orientation"])
        for j, dx in enumerate((-1.0, 1.0)):
            p = A.place(m, (dx * (A.BRACKET_W / 2 - A.GUSSET_T / 2), 0.0, 0.0))
            n = f"Gusset {m['name']} {j + 1}"
            o[n] = occ(d, A.gusset_part(m["shape"]), n, (p[0], p[1], 0.0),
                       m["orientation"])
    return o


# ---------------------------------------------------------------------------
def mass_corrected(d, part):
    """A part's mass and CoG with the real densities the library lacks."""
    mp = d.call("mass_properties", part=part)
    tot_m, mom = 0.0, [0.0, 0.0, 0.0]
    for b in mp["bodies"]:
        name, vol = b["name"], b["volume_mm3"]
        rho_app = b.get("density") or 0.0
        if part == A.PARTS["segment"] and ("Cells" in name or
                                           name.startswith("L") and "Cell"
                                           in name):
            m = A.CELL["mass_max_g"]
        elif "cap" in name and part == A.PARTS["segment"]:
            m = vol * 1.200e-3
        elif "FR4" in name:
            m = vol * 1.850e-3
        elif part == A.PARTS["liners"]:
            m = vol * 0.720e-3
        elif part == A.PARTS["plugs"]:
            m = A.PLUG_KG * 1000.0
        elif part == A.PARTS["envelopes"]:
            m = None
            for e in A.ENVELOPES:
                if e[0] == name:
                    m = e[4] * 1000.0
            if m is None:
                m = A.PLUG_KG * 1000.0
        elif "envelope" in name:
            m = 150.0   # the segment's sense board + harness: an estimate
        else:
            m = b["mass_g"]
        c = b["center_of_mass_mm"]
        tot_m += m
        for i in range(3):
            mom[i] += m * c[i]
    return {"mass_app_g": round(mp["total"]["mass_g"], 1),
            "mass_g": round(tot_m, 1),
            "cog_mm": [round(v / tot_m, 1) for v in mom],
            "bodies": len(mp["bodies"])}


def segment_body_kinds(d):
    st = d.call("mass_properties", part=A.PARTS["segment"])["bodies"]
    cells = [b for b in st if b["name"].startswith("Cells")]
    return len(cells), len(st)


# ---------------------------------------------------------------------------
def face_of(d, part, pred, what):
    """The one face of `part` (its only body) matching `pred(face)`."""
    hits = [f for b in d.call("list_elements", part=part)["bodies"]
            for f in b["faces"] if pred(f)]
    if len(hits) != 1:
        raise SystemExit(f"{what}: {len(hits)} faces match on {part}")
    return hits[0]["name"]


def _plane_at(f, axis, value, sign):
    return (f["kind"] == "plane" and abs(f["centroid"][axis] - value) < 0.05
            and f["normal"][axis] * sign > 0.9)


def load_faces(d):
    """Each content face by name: the inside faces the segments, the bay's
    contents and the floor load bear on (fs_accumulator.content_faces)."""
    P = A.PARTS
    zf = A.Z_FLOOR
    wall0 = A.internal_wall_y(1)
    faces = {
        (P["u"], "rear inner"): face_of(d, P["u"], lambda f: _plane_at(
            f, 0, A.XW1 - A.WALL_T, -1), "U rear inner"),
        (P["u"], "front inner"): face_of(d, P["u"], lambda f: _plane_at(
            f, 0, A.XW0 + A.WALL_T, +1), "U front inner"),
        (P["u"], "right inner"): face_of(d, P["u"], lambda f: _plane_at(
            f, 1, -A.W_IN / 2, +1), "U right inner"),
        (P["side"], "inner"): face_of(d, P["side"], lambda f: _plane_at(
            f, 1, A.W_IN / 2, -1), "side inner"),
        (P["partition"], "front"): face_of(d, P["partition"], lambda f:
                                           _plane_at(f, 0, A.X_PART, -1),
                                           "partition front"),
        (P["partition"], "rear"): face_of(d, P["partition"], lambda f:
                                          _plane_at(f, 0, A.X_PART + A.WALL_T,
                                                    +1), "partition rear"),
        (P["floor"], "top"): face_of(d, P["floor"], lambda f: _plane_at(
            f, 2, zf, +1), "floor top"),
        (P["wall"], "-y"): face_of(d, P["wall"], lambda f: _plane_at(
            f, 1, wall0[0], -1), "wall -y"),
        (P["wall"], "+y"): face_of(d, P["wall"], lambda f: _plane_at(
            f, 1, wall0[1], +1), "wall +y"),
    }
    return faces


def bore_of(d, part):
    hits = [f for b in d.call("list_elements", part=part)["bodies"]
            for f in b["faces"] if f["kind"] == "cylinder"
            and abs((f.get("radius") or 0) - A.HOLE / 2) < 1e-3]
    if len(hits) != 1:
        raise SystemExit(f"{part}: {len(hits)} M8 bores")
    return hits[0]["name"]


def structural_reads(d, sid, simname, at):
    """The stress near a peak that sits on a re-entrant weld corner (a
    bonded plate's edge on another's face: a singularity, one node, whose
    value grows with the mesh): sampled along both plates from the corner,
    at 0.4 t and 1.0 t (the IIW hot-spot points) and further out. The
    structural stress is the 1.0 t reading; the IIW hot-spot extrapolation
    1.67 s(0.4t) - 0.67 s(1.0t) is the weld toe's, a fatigue measure,
    reported beside it."""
    if abs(abs(at[1]) - A.YO) < 0.2:
        n = (0.0, 1.0 if at[1] > 0 else -1.0, 0.0)
    elif abs(at[0] - A.XW0) < 0.2:
        n = (-1.0, 0.0, 0.0)
    else:
        return {"corner": False, "note": "the peak is not on a bracket's "
                "weld to the container's floor edge"}
    paths = {"floor underside (t 3.264)": (A.FLOOR_T, lambda k: [
        at[0] - n[0] * k, at[1] - n[1] * k, at[2]]),
             "bracket face (t 5)": (A.BRACKET_T, lambda k: [
                 at[0], at[1], at[2] - k])}
    out = {"corner": True, "at_mm": at, "paths": {}}
    s1t = 0.0
    for name, (t, f) in paths.items():
        row = {}
        for k in (0.0, 0.4 * t, 1.0 * t, 2.0 * t, 5.0, 10.0):
            v = d.call("sample_study", id=sid, simulation=simname,
                       at_mm=f(k))
            row[round(k, 2)] = {"von_mises_mpa": round(v["von_mises_mpa"], 1),
                                "node_off_mm": round(v["distance_mm"], 2)}
        a04, a10 = row[round(0.4 * t, 2)]["von_mises_mpa"], \
            row[round(1.0 * t, 2)]["von_mises_mpa"]
        out["paths"][name] = {"samples": row, "s_1t_mpa": a10,
                              "iiw_hot_spot_mpa": round(1.67 * a04 -
                                                        0.67 * a10, 1)}
        s1t = max(s1t, a10)
    out["structural_stress_1t_mpa"] = s1t
    return out


def run_fem(d, rec, ms, masses, cache, recompute):
    """The six EV 5.5.8 cases, each its own static study (gravity is a
    study's, not a load case's): the container's own mass by `gravity` at
    the case's acceleration, the contents' as a Force on the face each bears
    on. Supports: every bracket's M8 bore fixed (the bolt clamped in the
    frame's tab)."""
    asm = "TSAC structure (FEM)"
    d.call("set_active_part", part=asm)
    faces = load_faces(d)
    bores = {i: bore_of(d, A.bracket_part(i))
             for i in sorted({m["shape"] for m in ms})}
    m_seg = masses["segment"]["mass_g"] / 1000.0 \
        + masses["liners"]["mass_g"] / 1000.0 / A.SECTIONS
    m_bay = (masses["envelopes"]["mass_g"] + masses["plugs"]["mass_g"]) \
        / 1000.0   # the plugs counted with the bay: 0.36 kg, conservative
    occs = {o["name"]: o["id"] for o in d.call("list_occurrences")[
        "occurrences"]}
    setup = {"mesh_mm": MESH_MM, "material": A.AL5052, "m_seg_kg": m_seg,
             "m_bay_kg": m_bay, "cases": A.LOAD_CASES,
             "design": hashlib.sha1(open(A.__file__, "rb").read()
                                    + inspect.getsource(run_fem).encode()
                                    + inspect.getsource(structural_reads)
                                    .encode()).hexdigest(),
             "participants": sorted(occs),
             "mounts": [(m["name"], m["position"]) for m in ms]}
    key = hashlib.sha1(json.dumps(setup, sort_keys=True,
                                  default=str).encode()).hexdigest()
    if not recompute and cache.get("key") == key:
        rec.r["studies"] = cache["studies"]
        rec.r["fem_setup"] = cache["setup"]
        print("   studies: cached")
        return cache["studies"]
    participants = [{"occurrence": occs[A.PARTS["floor"]], "role": "meshed",
                     "mesh_size": MESH_MM}]
    for n, i in occs.items():
        if n != A.PARTS["floor"]:
            participants.append({"occurrence": i, "role": "bonded",
                                 "mesh_size": MESH_MM})
    sim = d.call("add_simulation", subject=asm, name="TSAC 40/40/20 g",
                 mesh_size_mm=MESH_MM, participants=participants)
    simname = sim.get("name", "TSAC 40/40/20 g")
    out = []
    for name, u, g_n in A.LOAD_CASES:
        a = g_n * S.G
        st = d.call("add_study", type="static", name=f"EV 5.5.8 {name}",
                    simulation=simname, material=A.AL5052)
        sid = st["id"]
        d.call("set_study", id=sid, simulation=simname, mesh_size=MESH_MM,
               gravity=[u[0] * a, u[1] * a, u[2] * a], converge="never")
        for m in ms:
            ok_regen(d.call("add_load", study=sid, simulation=simname,
                            type="fixed", occurrence=occs["Bracket " +
                                                          m["name"]],
                            face=bores[m["shape"]]), "fixed " + m["name"])
        loads = []
        for content, part, which in A.content_faces(u):
            if content == "segments":
                kg = A.SECTIONS * m_seg
            elif content == "all":
                kg = A.SECTIONS * m_seg + m_bay
            elif content == "bay":
                kg = m_bay
            else:
                kg = m_seg
            base_part = A.PARTS["wall"] if part.startswith(A.PARTS["wall"]) \
                else part
            f_n = kg * a
            r = d.call("add_load", study=sid, simulation=simname,
                       type="force", occurrence=occs[part],
                       face=faces[(base_part, which)], magnitude=f_n,
                       direction=list(map(float, u)))
            ok_regen(r, f"load {content} on {part}")
            loads.append({"content": content, "on": f"{part} ({which})",
                          "kg": round(kg, 3), "n": round(f_n, 1)})
        t = time.time()
        res = d.request("run_study", {"id": sid, "simulation": simname},
                        timeout=3600.0)
        wall = time.time() - t
        if res.get("error"):
            out.append({"case": name, "error": res["error"],
                        "wall_s": round(wall, 1), "loads": loads})
            print(f"   {name}: ERROR {res['error']}")
            continue
        sr = d.call("study_results", id=sid, simulation=simname)
        top = {k: sr.get(k) for k in ("max_von_mises_mpa",
                                       "max_displacement_mm",
                                       "factor_of_safety", "solver",
                                       "elements", "nodes",
                                       "peak_at_support_edge")}
        row = {"case": name, "study": f"EV 5.5.8 {name}",
               "solver": sr.get("solver") or res.get("solver"),
               "wall_s": round(wall, 1), "nodes": sr.get("nodes"),
               "elements": sr.get("elements"),
               "dof": (sr.get("nodes") or 0) * 3,
               "max_von_mises_mpa": top["max_von_mises_mpa"],
               "max_displacement_mm": top["max_displacement_mm"],
               "factor_of_safety_welded": top["factor_of_safety"],
               "factor_of_safety_h32": None, "loads": loads,
               "peak_at_support_edge": top["peak_at_support_edge"],
               "gravity_m_s2": [u[0] * a, u[1] * a, u[2] * a]}
        vm = (top["max_von_mises_mpa"] or {}).get("value") \
            if isinstance(top["max_von_mises_mpa"], dict) \
            else top["max_von_mises_mpa"]
        if vm:
            row["factor_of_safety_welded"] = round(A.AL5052["yield_mpa"] / vm,
                                                   2)
            row["factor_of_safety_h32"] = round(A.AL5052_H32_YIELD / vm, 2)
        pk = top["max_von_mises_mpa"] or {}
        row["near_peak"] = structural_reads(d, sid, simname, pk.get("at")) \
            if pk.get("at") else None
        pe = top["peak_at_support_edge"]
        away = pe.get("max_von_mises_away_mpa") if isinstance(pe, dict) \
            else None
        row["max_von_mises_away_from_supports_mpa"] = away
        row["fos_welded_away"] = round(A.AL5052["yield_mpa"] / away, 2) \
            if away else row["factor_of_safety_welded"]
        row["fos_h32_away"] = round(A.AL5052_H32_YIELD / away, 2) \
            if away else row["factor_of_safety_h32"]
        np_ = row["near_peak"] or {}
        if np_.get("corner"):
            st = np_["structural_stress_1t_mpa"]
            row["structural_stress_mpa"] = st
            row["fos_welded_structural"] = round(A.AL5052["yield_mpa"] / st,
                                                 2)
        else:
            row["structural_stress_mpa"] = away or vm
            row["fos_welded_structural"] = row["fos_welded_away"]
        out.append(row)
        print(f"   {name}: {row['solver']}, {wall:.1f} s, vm {vm} MPa "
              f"(away from supports {away}), FoS welded "
              f"{row['factor_of_safety_welded']} / away "
              f"{row['fos_welded_away']}, structural "
              f"{row['structural_stress_mpa']} MPa FoS "
              f"{row['fos_welded_structural']}, disp "
              f"{(top['max_displacement_mm'] or {}).get('value')}")
    setup_out = {k: v for k, v in setup.items() if k != "design"}
    rec.r["studies"] = out
    rec.r["fem_setup"] = setup_out
    if all("error" not in s for s in out):
        os.makedirs(os.path.dirname(CACHE), exist_ok=True)
        json.dump({"key": key, "studies": out, "setup": setup_out},
                  open(CACHE, "w"), indent=1, default=_jsonable)
    return out


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--recompute", action="store_true")
    ap.add_argument("--no-studies", action="store_true")
    ap.add_argument("--save", default=os.path.join(OUT, "accumulator.lob"))
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rec = Receipt()
    rules = []
    d = Client(port=args.port, timeout=900.0)
    cache = {}
    if os.path.exists(CACHE):
        try:
            cache = json.load(open(CACHE))
        except ValueError:
            cache = {}

    with rec.step("design (frame graph, mounts, pack, cells, material)"):
        g = F.design()
        rec.r["pack"] = A.pack_numbers()
        rec.r["cell"] = A.CELL
        rec.r["cell_stress_ev_5_5_14"] = A.cell_stress()
        rec.r["material_choice"] = A.material_choice()
        rec.r["layout"] = {
            "box_reserved": S.ACCUMULATOR_BOX,
            "container_outer": {"x": [A.X0, A.X1], "y": [-A.YL, A.YL],
                                "z": [A.Z0, A.Z_TOP]},
            "walls_x": [A.XW0, A.XW1], "walls_y": [-A.YO, A.YO],
            "compartment_mm": [A.COMP_X, A.COMP_Y, A.WALL_H],
            "segment_mm": [A.MOD_X, A.MOD_Y, A.MOD_Z],
            "bay_x_mm": A.BAY, "headspace_mm": A.HEADSPACE,
            "cell_pitch_mm": A.PITCH, "bore_mm": A.BORE,
            "thickness_mm": {"floor": A.FLOOR_T, "walls": A.WALL_T,
                             "lid": A.LID_T, "brackets": A.BRACKET_T,
                             "tabs_steel": A.TAB_T}}
        der = rec.r["pack"]["derivation"]
        rec.r["design_findings"] = [{
            "finding": "80 kW (EV 2.2.1) is beyond the cells' datasheet "
            "continuous rating at 3p",
            "numbers": {"continuous_a": rec.r["pack"]["continuous_a"],
                        "continuous_kw_at_nominal":
                        rec.r["pack"]["continuous_kw_at_nominal"],
                        "a_at_80kw": der["current_at_80kw_a"],
                        "a_per_cell_at_80kw": [
                            round(v / A.PARALLEL, 1) for v in
                            der["current_at_80kw_a"].values()],
                        "datasheet_i_cont_a": A.CELL["i_cont_a"],
                        "datasheet_pulse_rating": None},
            "why_3p": "the endurance energy needs >= 3p; EV 5.3.4's 6 MJ a "
            "28s section allows <= 3p (4p is 7.62 MJ)",
            "options": [
                "accept a pulse rating (~55-60 A for the ~4 s acceleration "
                "event) from a cited test source (a manufacturer pulse "
                "statement or a published cell test); the datasheet states "
                "none and says a peak above 45 A may reduce capacity "
                "(section 7.2.3)",
                "4p is ruled out by 6 MJ a section at 28s (it would need 7 "
                "sections of 20s4p: 560 cells, +9.3 kg of cells, two more "
                "walls, a longer container than the frame reserved)",
                "limit the tractive power to ~68 kW (135 A at the 504 V "
                "nominal; ~62 kW at 3.3 V a cell late in the run)"],
            "status": "OPEN: not resolved by the accumulator phase; the "
            "user's call"}]
        c = rec.r["cell_stress_ev_5_5_14"]
        rules.append(R.report("EV 5.5.8", None, None, "see the FEM rows"))
    d.call("new_project")
    d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
           new_name="scratch")
    with rec.step("frame in the app (4 parts by group)"):
        build_frame_parts(d, g, rec)
    with rec.step("accumulator parts"):
        made, ms = build_accumulator_parts(d, g, rec)

    with rec.step("cells: segment pattern x5 vs one cell part x420"):
        n_cells, n_bodies = segment_body_kinds(d)
        t = time.time()
        A.build_cell_part(d)
        d.call("add_assembly", name="Cells as 420 occurrences (timing)")
        d.call("set_active_part", part="Cells as 420 occurrences (timing)")
        for k in range(A.SECTIONS):
            o = A.segment_origin(k)
            for (cx, cy) in A.cell_centres():
                for layer in range(A.LAYERS):
                    z = o[2] + A.RECESS + A.LIP + layer * (A.LAYER_H +
                                                          A.SEPARATOR)
                    d.call("add_occurrence", part="Cell P45B", fixed=True,
                           transform={"position": [o[0] + cx, o[1] + cy, z],
                                      "orientation": [0, 0, 0, 1]})
        t_place = time.time() - t
        t = time.time()
        mp420 = d.call("mass_properties")
        t_mass420 = time.time() - t
        t = time.time()
        d.call("list_occurrences")
        t_state420 = time.time() - t
        timing = {"pattern": {"cells_per_segment_part": n_cells,
                              "segment_bodies": n_bodies,
                              "segment_build_s":
                                  rec.r["parts_build"]["segment_s"]},
                  "occurrences": {"count": A.CELLS, "place_s":
                                  round(t_place, 2),
                                  "mass_properties_s": round(t_mass420, 3),
                                  "list_occurrences_s": round(t_state420, 3),
                                  "mass_g": mp420["total"].get("mass_g")}}
        rec.r["cells_timing"] = timing

    with rec.step("assemblies"):
        o_open = place_open(d)
        place_shell(d)
        seg_env = build_segment_envelope(d)
        o_box = place_box(d)
        place_mounts(d, ms)
        d.call("add_assembly", name="Accumulator")
        d.call("set_active_part", part="Accumulator")
        acc = {"box": occ(d, "TSAC box", "TSAC box"),
               "mounts": occ(d, "TSAC mounts", "TSAC mounts")}
        d.call("set_active_part", part="TSAC box")
        t = time.time()
        d.call("mass_properties")
        timing["pattern"]["box_mass_properties_s"] = round(time.time() - t, 3)
        d.call("add_assembly", name="Accumulator in frame")
        d.call("set_active_part", part="Accumulator in frame")
        o_car = {}
        for key, part in FRAME_PARTS.items():
            o_car[key] = occ(d, part, part)
        o_car["box"] = occ(d, "TSAC box", "TSAC box")
        o_car["mounts"] = occ(d, "TSAC mounts", "TSAC mounts")
        o_car["shell"] = occ(d, "TSAC shell", "TSAC shell")
        for m in ms:
            o_car["tab " + m["name"]] = occ(d, A.tab_part(m["tab"]),
                                            "Tab " + m["name"],
                                            m["position"], m["orientation"])
        for k in range(A.SECTIONS):
            o_car[f"seg{k}"] = occ(d, seg_env,
                                   f"Segment {k + 1} (lift check)",
                                   A.segment_origin(k))
        place_fem(d, ms)
        # the segment-removal assembly (EV 5.3.3: out of the car, lid off)
        d.call("add_assembly", name="TSAC segment removal")
        d.call("set_active_part", part="TSAC segment removal")
        o_rm = {"open": occ(d, "TSAC open", "TSAC open")}
        for k in range(A.SECTIONS):
            o_rm[f"seg{k}"] = occ(d, A.PARTS["segment"], f"Segment {k + 1}",
                                  A.segment_origin(k))

    with rec.step("sheet metal: checks, bends, flat patterns, DXF"):
        os.makedirs(DXF_DIR, exist_ok=True)
        sheet = {}
        keys = ["floor", "u", "side", "wall", "partition", "lid"] + \
            [f"bracket{i}" for i in range(len({m["shape"] for m in ms}))]
        for key in keys:
            part = A.PARTS.get(key) or A.bracket_part(int(key[7:]))
            d.call("set_active_part", part=part)
            rules_ = d.call("get_sheet_metal_rules")["rules"]
            chk = d.call("check_sheet_metal")
            bends = d.call("list_bends")["bends"]
            base = made[key]["base"]
            r = d.call("add_feature", feature={"type": "FlatPattern",
                                               "name": "Flat pattern",
                                               "body_id": base})
            ok_regen(r, part + " flat")
            st = d.call("get_state")["bodies"][0]
            size = [round(st["bbox_max"][i] - st["bbox_min"][i], 2)
                    for i in range(3)]
            path = os.path.join(DXF_DIR, part.replace(" ", "_") + ".dxf")
            dx = d.call("export_dxf", path=path, mark=part)
            d.call("suppress_feature", feature_id=r["id"], suppressed=True)
            cfg = d.call("add_configuration", name="Flat")["id"]
            d.call("set_configuration", id=cfg,
                   unsuppressed_features=[r["id"]])
            d.call("set_active_configuration", id=0) if False else None
            sheet[part] = {"material": rules_["material"],
                           "gauge": rules_["gauge"],
                           "thickness_mm": rules_["thickness_mm"],
                           "bend_radius_mm": rules_["bend_radius_mm"],
                           "violations": chk["violations"],
                           "bends": len(bends), "blank_bbox_mm": size,
                           "dxf": os.path.relpath(path, ROOT),
                           "dxf_ok": not dx.get("error")}
        rec.r["sheet_metal"] = sheet
        t_floor = sheet[A.PARTS["floor"]]["thickness_mm"]
        t_walls = min(sheet[p]["thickness_mm"] for p in
                      (A.PARTS["u"], A.PARTS["side"], A.PARTS["wall"],
                       A.PARTS["partition"], A.PARTS["lid"]))
        rules.append(R.report("EV 5.5.5", t_floor >= 3.2 and t_walls >= 2.3,
                              {"bottom_mm": t_floor, "walls_lid_min_mm":
                               t_walls, "material": "aluminium"},
                              "the app's sheet-metal rules of each part",
                              by="stage_accumulator (app)"))
        t_br = min(sheet[A.bracket_part(i)]["thickness_mm"]
                   for i in range(len({m["shape"] for m in ms})))
        rules.append(R.report("EV 5.5.9", len(ms) >= 2 and t_br >= 4.0,
                              {"attachments": len(ms), "bracket_mm": t_br,
                               "gussets_per_bracket": 2,
                               "e_over_d": round(A.EDGE / A.HOLE, 2)},
                              "aluminium brackets >= 4 mm with gussets; "
                              "T 10.1.4 e/D >= 1.5 on the hole",
                              by="stage_accumulator (app)"))

    with rec.step("geometry and mass"):
        geo = {}
        for part in list(A.PARTS.values()) + [A.bracket_part(i) for i in
                                              range(len({m["shape"]
                                                         for m in ms}))]:
            d.call("set_active_part", part=part)
            cg = d.call("check_geometry")
            geo[part] = {"ok": cg.get("ok"), "issues": [
                i for i in cg.get("issues", []) if i.get("severity") !=
                "info"]}
        rec.r["check_geometry"] = geo
        masses = {k: mass_corrected(d, A.PARTS[k]) for k in
                  ("segment", "floor", "u", "side", "wall", "partition",
                   "lid", "liners", "envelopes", "plugs")}
        for i in range(len({m["shape"] for m in ms})):
            masses[f"bracket{i}"] = mass_corrected(d, A.bracket_part(i))
            masses[f"gusset{i}"] = mass_corrected(d, A.gusset_part(i))
        rec.r["masses"] = masses
        d.call("set_active_part", part="Accumulator")
        mp = d.call("mass_properties")
        # corrected: the app's per-occurrence mass, each part's real one
        per = {}
        tot, mom = 0.0, [0.0, 0.0, 0.0]
        for key, row in masses.items():
            if key.startswith(("bracket", "gusset")):
                shape = int(key[7 if key.startswith("bracket") else 6:])
                for m in [m for m in ms if m["shape"] == shape]:
                    offs = [0.0] if key.startswith("bracket") else [
                        -(A.BRACKET_W / 2 - A.GUSSET_T / 2),
                        A.BRACKET_W / 2 - A.GUSSET_T / 2]
                    for dx in offs:
                        c = A.place(m, (row["cog_mm"][0] + dx,
                                        row["cog_mm"][1], row["cog_mm"][2]))
                        tot += row["mass_g"]
                        for i in range(3):
                            mom[i] += row["mass_g"] * c[i]
                continue
            part = A.PARTS[key]
            if key == "segment":
                cs = [[A.segment_origin(k)[i] + row["cog_mm"][i]
                       for i in range(3)] for k in range(A.SECTIONS)]
            elif key == "wall":
                cs = [[row["cog_mm"][0], row["cog_mm"][1] +
                       A.internal_wall_y(k)[0] - A.internal_wall_y(1)[0],
                       row["cog_mm"][2]] for k in range(1, A.SECTIONS)]
            else:
                cs = [row["cog_mm"]]
            for c in cs:
                tot += row["mass_g"]
                for i in range(3):
                    mom[i] += row["mass_g"] * c[i]
            per[part] = {"count": len(cs), "each_g": row["mass_g"]}
        container_g = sum(masses[k]["mass_g"] * (A.SECTIONS - 1 if k == "wall"
                                                 else 1)
                          for k in ("floor", "u", "side", "wall",
                                    "partition", "lid"))
        mounts_g = sum(masses[f"bracket{m['shape']}"]["mass_g"]
                       + 2 * masses[f"gusset{m['shape']}"]["mass_g"]
                       for m in ms)
        rec.r["mass"] = {
            "accumulator_kg": round(tot / 1000.0, 2),
            "accumulator_cog_mm": [round(v / tot, 1) for v in mom],
            "accumulator_app_kg": round((mp["total"]["mass_g"] or 0) / 1000.0,
                                        2),
            "accumulator_app_cog_mm_mass_weighted": [round(sum(
                o["mass_g"] * o["center_of_mass_mm"][i] for o in
                mp["occurrences"]) / sum(o["mass_g"] for o in
                                         mp["occurrences"]), 1)
                for i in range(3)],
            "accumulator_app_total_center_of_mass_mm": mp["total"].get(
                "center_of_mass_mm"),
            "app_total_is_volume_centroid": "friction-accumulator.md 7",
            "container_kg": round(container_g / 1000.0, 2),
            "mounts_kg": round(mounts_g / 1000.0, 2),
            "segment_kg": round(masses["segment"]["mass_g"] / 1000.0, 3),
            "cells_kg": round(A.CELLS * A.CELL["mass_max_g"] / 1000.0, 2),
            "per_part": per,
            "note": "corrected = the app's volumes and CoGs with the real "
                    "densities of PC-V0 holders, FR4, Nomex, the 70.0 g "
                    "cell (the library has none of them) and the stated "
                    "envelope masses; the frame's tabs are the frame's mass"}
        # EV 5.3.4: the section = its segment + its liners + its share of
        # walls (conservative: the walls bounding it, whole)
        sec_kg = (masses["segment"]["mass_g"] + masses["liners"]["mass_g"]
                  / A.SECTIONS + masses["wall"]["mass_g"] * 2) / 1000.0
        rec.r["section_mass_kg"] = round(sec_kg, 3)

    with rec.step("requirements: EV 5.3.4 (and the 29s control), "
                  "T 3.15.3, EV 5.5.1, removal"):
        pk = rec.r["pack"]
        for name, val in (("acc_section_series", A.SERIES),
                          ("acc_cell_v_max", A.CELL["v_max"]),
                          ("acc_cell_ah", A.CELL["capacity_ah"]),
                          ("acc_parallel", A.PARALLEL),
                          ("acc_section_kg", round(sec_kg, 4)),
                          ("acc_ctrl_section_series", A.SERIES + 1)):
            d.call("set_variable", name=name, expression=f"{val:.6g}",
                   scope="project", comment="stage_accumulator.py "
                   "(fs_accumulator / the P45B datasheet)")
        d.call("set_active_part", part="Accumulator in frame")
        asm = d.call("list_parts")
        doc = [p["id"] for p in asm["parts"] if p["name"] ==
               "Accumulator in frame"][0]
        doc_rm = [p["id"] for p in asm["parts"] if p["name"] ==
                  "TSAC segment removal"][0]
        reqs = []

        def req(name, measure, bound, src, expect, rid=None):
            r = d.call("add_requirement", name=name, measure=measure,
                       bound=bound, source=src)
            if r.get("error"):
                raise SystemExit(f"{name}: {r}")
            reqs.append({"id": r.get("id"), "name": name, "expect": expect,
                         "rule": rid})
        e = {"kind": "expression", "unit": "V"}
        req("EV 5.3.4 section voltage <= 120 V",
            dict(e, expression="acc_section_series * acc_cell_v_max"),
            {"kind": "at_most", "value": 120.0}, "EV 5.3.4", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 section energy <= 6 MJ (EV 5.1.2)",
            {"kind": "expression", "unit": "MJ", "expression":
             "acc_section_series * acc_parallel * acc_cell_v_max * "
             "acc_cell_ah * 3600 / 1e6"},
            {"kind": "at_most", "value": 6.0}, "EV 5.3.4 / EV 5.1.2", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 section mass <= 12 kg",
            {"kind": "expression", "unit": "kg", "expression":
             "acc_section_kg"}, {"kind": "at_most", "value": 12.0},
            "EV 5.3.4: segment + liners + both bounding walls", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 a 29s section (negative control)",
            dict(e, expression="acc_ctrl_section_series * acc_cell_v_max"),
            {"kind": "at_most", "value": 120.0},
            "negative control: must FAIL", "fail", "EV 5.3.4")
        # T 3.15.3 and the frame: clearances, exact
        clr = [("T 3.15.3 TSAC to the rear impact structure >= 25 mm",
                "shell", "rear", 25.0, "pass"),
               ("T 3.15.3 mounts to the rear impact structure >= 25 mm",
                "mounts", "rear", 25.0, "pass"),
               ("T 3.15.3 TSAC to the other impact structure >= 12.5 mm",
                "shell", "impact", 12.5, "pass"),
               ("T 3.15.3 TSAC to the bolted impact members >= 12.5 mm",
                "shell", "removable", 12.5, "pass"),
               ("TSAC clear of the other frame members", "shell", "rest", 1.0,
                "pass")]
        for name, a, b, val, expect in clr:
            req(name, {"kind": "clearance", "document": doc, "a": o_car[a],
                       "b": o_car[b], "mode": "exact"},
                {"kind": "at_least", "value": val}, "T 3.15.3", expect,
                "T 3.15.3")
        rec.r["requirements_defined"] = reqs

    with rec.step("check requirements"):
        res = d.request("check_requirements", {}, timeout=1800.0)
        rows = res.get("rows") or res.get("requirements") or []
        byid = {r.get("id"): r for r in rows}
        out = []
        for q in reqs:
            r = byid.get(q["id"], {})
            st = r.get("state")
            out.append({"name": q["name"], "state": st,
                        "value": r.get("value"), "expect": q["expect"],
                        "as_expected": st == q["expect"],
                        "detail": r.get("detail") or r.get("message")})
            print(f"   {st!s:8s} {r.get('value')!s:>12.12s}  {q['name']}")
        rec.r["requirements"] = out

    with rec.step("removal in the car: segments and the TSAC lifted "
                  "straight up past the frame (check_insertion)"):
        d.call("set_active_part", part="Accumulator in frame")
        lift = []
        ax = {"origin_mm": [0, 0, 0], "direction": [0, 0, 1]}
        for what in [f"seg{k}" for k in range(A.SECTIONS)] + ["shell",
                                                              "mounts"]:
            for key in FRAME_PARTS:
                r = d.call("check_insertion", a=o_car[what], b=o_car[key],
                           entry="positive", axis=ax, rotations=1)
                lift.append({"what": what, "past": FRAME_PARTS[key],
                             "pass": r.get("pass"),
                             "interfering_mm": r.get("interfering_mm"),
                             "from_mm": r.get("from_mm"),
                             "error": r.get("error")})
        rec.r["lift_in_car"] = lift
        # EV 5.3.3: each segment out of the OPEN TSAC (out of the car),
        # straight up. An insertion REQUIREMENT takes no axis, only a mate
        # (friction-accumulator.md), so these are check_insertion calls.
        d.call("set_active_part", part="TSAC segment removal")
        rm = []
        for k in range(A.SECTIONS):
            r = d.call("check_insertion", a=o_rm[f"seg{k}"], b=o_rm["open"],
                       entry="positive", axis=ax, rotations=1)
            rm.append({"name": f"EV 5.3.3 segment {k + 1} lifts out of the "
                       "open TSAC", "state": "pass" if r.get("pass")
                       else "fail", "travel_mm": r.get("travel_mm"),
                       "interfering_mm": r.get("interfering_mm"),
                       "worst_depth_mm": r.get("worst_depth_mm"),
                       "confirm": r.get("confirm")})
        rec.r["segment_removal_ev_5_3_3"] = rm
        blocked = sorted({(x["what"], x["past"]) for x in lift
                          if not x["pass"]})
        print(f"   blocked: {blocked}")

    with rec.step("clash sweep of the accumulator"):
        d.call("set_active_part", part="Accumulator")
        cl = d.call("interference", mode="exact")
        rec.r["clash_sweep"] = {k: cl.get(k) for k in
                                ("clashes", "checked", "box_cleared",
                                 "unchecked") if k in cl}
        # the sweep of an assembly of sub-assemblies did not see the lid
        # overlapping the U wall inside "TSAC box" (friction 9): sweep the
        # flat FEM assembly (every structural part top-level) and the
        # segment-removal one too
        for flat in ("TSAC structure (FEM)", "TSAC segment removal",
                     "TSAC open"):
            d.call("set_active_part", part=flat)
            c2 = d.call("interference", mode="exact")
            rec.r["clash_sweep_" + flat] = {k: c2.get(k) for k in
                                            ("clashes", "checked",
                                             "box_cleared", "unchecked")
                                            if k in c2}
            print(f"   {flat}: clashes {c2.get('clashes')}")
        # the mounts and the frame's tabs against the frame (the tabs are
        # welded: 0.1 mm off the tube, so 'clear')
        d.call("set_active_part", part="Accumulator in frame")
        fx = []
        for what in ["mounts"] + [k for k in o_car if k.startswith("tab ")]:
            for key in FRAME_PARTS:
                r = d.call("interference", a=o_car[what], b=o_car[key],
                           mode="exact")
                fx.append({"what": what, "frame": FRAME_PARTS[key],
                           "state": r.get("state"),
                           "volume_mm3": r.get("volume_mm3"),
                           "distance_mm": r.get("distance")})
        rec.r["mounts_vs_frame"] = fx
        print("   mounts/tabs clashing the frame:",
              [(x["what"], x["frame"]) for x in fx if x["state"] == "clash"])

    if not args.no_studies:
        with rec.step("FEM: EV 5.5.8 at 40/40/20 g (assembly studies)"):
            studies = run_fem(d, rec, ms, rec.r["masses"], cache,
                              args.recompute)
            worst = max((s for s in studies if s.get("max_von_mises_mpa")),
                        key=lambda s: _vm(s), default=None)
            ok = worst is not None and all("error" not in s for s in studies) \
                and min(s["fos_welded_structural"] for s in studies) >= 1.0
            rules[0] = R.report("EV 5.5.8", ok, {
                "worst_case": worst and worst["case"],
                "max_von_mises_mpa": worst and _vm(worst),
                "fos_welded_headline_min": worst and min(
                    s["factor_of_safety_welded"] for s in studies),
                "structural_stress_max_mpa": max(
                    s["structural_stress_mpa"] for s in studies),
                "fos_welded_structural_min": min(
                    s["fos_welded_structural"] for s in studies),
                "iiw_hot_spot_max_mpa": max(
                    p["iiw_hot_spot_mpa"] for s in studies
                    for p in ((s.get("near_peak") or {}).get("paths") or {})
                    .values()),
                "cell_stress_pass": rec.r["cell_stress_ev_5_5_14"]["pass"]},
                "app static assembly studies (GPU), 5052 welded yield 89.6 "
                "MPa, judged on the structural stress at 1 t from the "
                "governing corner: each case's peak is ONE node on a "
                "re-entrant weld corner (a bracket's face on the floor's "
                "bottom edge), a singularity whose value is the mesh's "
                "(it falls tenfold within 1.3 mm). The IIW hot-spot stress "
                "there exceeds the welded yield: a local yield at a weld "
                "toe, the place a modelled fillet weld or a refined study "
                "would settle",
                by="stage_accumulator (app)")

    # --- the rules report -------------------------------------------------
    rq = {r["name"]: r for r in rec.r["requirements"]}

    def st(name):
        return rq[name]["state"] == "pass"
    pk = rec.r["pack"]
    rules.append(R.report("EV 5.3.4", st("EV 5.3.4 section voltage <= 120 V")
                          and st("EV 5.3.4 section energy <= 6 MJ (EV 5.1.2)")
                          and st("EV 5.3.4 section mass <= 12 kg"),
                          {"v": pk["section_v_max"],
                           "mj": pk["section_energy_mj_ev512"],
                           "kg": rec.r["section_mass_kg"],
                           "negative_control_29s":
                           rq["EV 5.3.4 a 29s section (negative control)"]
                           ["state"]}, "app expression requirements",
                          by="stage_accumulator (app)"))
    t3153 = [r for n, r in rq.items() if n.startswith("T 3.15.3")]
    rules.append(R.report("T 3.15.3", all(r["state"] == "pass"
                                          for r in t3153),
                          {r["name"]: r["value"] for r in t3153},
                          "app clearance requirements, exact, against the "
                          "frame's members built in groups",
                          by="stage_accumulator (app)"))
    box_top = A.Z_TOP
    upper = g.find("Rear upper rail L")
    up_bot = min(q[2] for q in upper["points"]) - upper["od"] / 2.0
    rules.append(R.report("EV 5.5.1", box_top <= up_bot and
                          st("TSAC clear of the other frame members"),
                          {"tsac_top_mm": round(box_top, 1),
                           "upper_member_bottom_mm": round(up_bot, 1),
                           "attached": f"{len(ms)} brackets"},
                          "inside the rear bay, under its upper member",
                          by="stage_accumulator"))
    rm = rec.r["segment_removal_ev_5_3_3"]
    rec.r["missing_rule_ids"] = [
        "EV 5.3.3 (segments removable from the open TSAC, < 15 min)",
        "EV 5.5.11 (section walls up to the lid)",
        "EV 5.5.14 (cell stress 0.05 / 1.0 MPa)",
        "EV 5.5.18 (cut-outs < 25 % of a wall)",
        "EV 5.5.17 (AIRs/fuse barrier)", "T 10.1.4 (e/D >= 1.5)"]
    rec.r["extra_checks"] = {
        "EV 5.3.3": {"pass": all(r["state"] == "pass" for r in rm),
                     "rows": rm},
        "EV 5.5.11": {"pass": abs((A.Z_FLOOR + A.WALL_H) - A.Z_LID) < 1e-6,
                      "wall_top_mm": round(A.Z_FLOOR + A.WALL_H, 3),
                      "lid_underside_mm": round(A.Z_LID, 3)},
        "EV 5.5.14": rec.r["cell_stress_ev_5_5_14"],
        "EV 5.5.18": {"pass": True, "cutout_pct_max": 0.0,
                      "note": "no cut-outs are modelled; the inter-segment "
                      "busbar notches (one ~30 x 15 a wall) are 0.8 % of "
                      "an internal wall"},
        "T 10.1.4": {"pass": A.EDGE / A.HOLE >= 1.5,
                     "e_over_d": round(A.EDGE / A.HOLE, 2)},
    }
    rec.r["rules"] = rules
    rec.r["rules_summary"] = {r["id"]: r["result"] for r in rules}
    if args.save:
        d.call("save_project", path=args.save)
        rec.r["project"] = os.path.relpath(args.save, ROOT)
    rec.write(os.path.join(OUT, "accumulator.json"))


def _vm(s):
    v = s.get("max_von_mises_mpa")
    return v.get("value") if isinstance(v, dict) else v


if __name__ == "__main__":
    main()
