# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The Formula Student EV's accumulator, built and checked in the app
(README "The accumulator").

    tools/nix-run 'python3 generators/fs_ev/stage_accumulator.py --port <port>'

Builds: the frame (fs_frame.design() + fs_frame.build, split into four parts
by what each member is to the accumulator: the rear impact structure, the
other impact structure, the bolted (removable) members, and the rest), the
six segments with their 420 P50B cells, the sheet-metal container with its
slotted walls, the AIRs' FR4 box, its four mounts and the frame's tabs, the
insulation and the electrical envelopes; then asks the app: the sheet-metal
checks and flat patterns (DXF blanks), geometry, mass and CoG, the clash
sweeps, the mounts and tabs against the frame (exact interference), the
placement rules as clearance requirements (T 3.15.3, EV 5.5.1), the
segment removal path as insertion checks (EV 5.3.3 out of the car; the
lift out of the frame in it), EV 5.3.4 as requirements (and negative
controls), and the 40/40/20 g load cases (EV 5.5.8) as static assembly
studies with the cells' load on the faces they bear on. The cooling is
fs_acc_thermal's (no app): its receipt is read in. Writes
scratch/fs_ev/accumulator.json.

The studies are cached (scratch/fs_ev/cache/accumulator_studies.json, keyed
on the design and the study set-up); `--recompute` runs them again.
"""
import argparse
import copy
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

import fs_folders as FF  # noqa: E402
import fs_spec as S                # noqa: E402
import fs_rules as R               # noqa: E402
import fs_frame as F               # noqa: E402
import fs_accumulator as A         # noqa: E402
import fs_frame_beam as FB         # noqa: E402
from stage_frame import UNCHECKED, _StandaloneCtx, _jsonable  # noqa: E402
from lobole import stages          # noqa: E402
from lobole.client import Client   # noqa: E402

MESH_MM = 5.0     # two elements' worth of a 2.5 mm wall's span per element

FRAME_PARTS = {
    "rear": "Frame: rear impact structure",
    "impact": "Frame: other impact structure",
    "removable": "Frame: bolted (removable) members",
    "rest": "Frame: other members",
}


def frame_group(m):
    """What a member is to the accumulator (fs_frame's roles and kinds;
    fs_frame.is_bolted says what comes off for the lift-out)."""
    if F.is_bolted(m):
        return "removable"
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
def build_frame_parts(d, g, data):
    """The frame, one part per group (fs_frame.build on the group's
    members). A member whose cope partner sits in another part keeps its
    uncoped end: that metal lies inside the partner's own envelope, so a
    clearance to the group is never larger than to the welded frame."""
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
        build_subset(d, sub)
        bodies = d.call("get_state")["bodies"]
        for i in range(len(bodies)):
            d.call("set_material", body=i, material=F.MATERIAL)
        out[key] = {"part": part, "members": [m["name"] for m in sub.members],
                    "bodies": len(bodies), "wall_s": round(time.time() - t, 1)}
    data["frame_parts"] = out
    return out


def build_subset(d, sub):
    """fs_frame.build on a subset of the members: a node whose through
    member is in another group has three ends meeting, which the tube
    system refuses as a mitre; crowded='cap' runs the first-tacked one
    through it (the metal is the same envelope)."""
    import chassis_frame
    from chassis_frame import Frame
    for m in sub.members:
        chassis_frame.S.OD[m["size"]] = m["od"]
        chassis_frame.S.WALL[m["size"]] = m["wall"]
    chassis_frame.S.WELD_GAP = F.WELD_GAP
    F.topology(sub)
    f = Frame(d, crowded="cap")
    for m in sorted(sub.members, key=lambda m: m["rank"]):
        f.add(m["name"], m["points"], m["size"], m["rank"], m["former"],
              through=m.get("through", (False, False)))
    return f.build(log=None)


def build_accumulator_parts(d, g, data):
    ms, shapes, _ = A.mounts(g)
    t = time.time()
    made = {}
    for n in sorted(set(A.SECTION_SERIES), reverse=True):
        made[f"segment{n}"] = A.build_segment(d, n)
    seg_s = time.time() - t
    for key, fn in (("floor", A.build_floor), ("u", A.build_u),
                    ("side", A.build_side), ("centre", A.build_central_wall),
                    ("cross", A.build_cross_wall),
                    ("partition", A.build_partition), ("lid", A.build_lid),
                    ("liners", A.build_liners), ("airbox", A.build_airbox),
                    ("envelopes", A.build_envelopes),
                    ("plugs", A.build_plugs)):
        made[key] = fn(d)
    for i, key in enumerate(shapes):
        made[f"bracket{i}"] = A.build_bracket(d, i, key)
        made[f"tab{i}"] = A.build_tab(d, i, key)
        made[f"gusset{i}"] = A.build_gusset(d, i, key)
    real_masses(d, [p for k, p in A.PARTS.items()] +
                [A.SEGMENT_PART[n] for n in set(A.SECTION_SERIES)] +
                [f(i) for i in range(len(shapes)) for f in
                 (A.bracket_part, A.gusset_part, A.tab_part)])
    data["parts_build"] = {"segments_s": round(seg_s, 2),
                           "all_s": round(time.time() - t, 1)}
    data["mounts"] = [{k: m[k] for k in (
        "name", "kind", "node", "member", "placement", "bolt_car_mm",
        "bolt_offset_from_node_mm", "shape", "tab")} for m in ms]
    for m, row in zip(ms, data["mounts"]):
        gm = A.bracket_geometry(*m["key"])
        row["plate_out_mm"] = round(gm["leg_out_mm"], 2)
        row["edge_over_hole"] = round(A.EDGE / A.HOLE, 2)
        row["tab_outline_car_xy"] = [
            [round(v, 1) for v in A.place(m, (x, y, 0.0))[:2]]
            for x, y in A.tab_outline(m["key"])]
    return made, ms


def occ(d, part, name, position=(0, 0, 0), orientation=(0, 0, 0, 1)):
    r = d.call("add_occurrence", part=part, name=name, fixed=True,
               transform={"position": [float(v) for v in position],
                          "orientation": [float(v) for v in orientation]})
    if r.get("error"):
        raise SystemExit(f"{name}: {r}")
    return r["id"]


def cross_offset(r, s):
    """Cross wall (r, s) relative to the modelled one (r 0, s 0)."""
    return (A.cross_wall_x(r)[0] - A.cross_wall_x(0)[0],
            A.comp_y(s)[0] - A.comp_y(0)[0], 0.0)


def place_walls(d, o):
    for key in ("floor", "u", "side", "centre", "partition"):
        o[key] = occ(d, A.PARTS[key], A.PARTS[key])
    for r in range(2):
        for s in range(2):
            n = A.cross_occ(r, s)
            o[n] = occ(d, A.PARTS["cross"], n, cross_offset(r, s))
    return o


def place_open(d):
    """TSAC open: the container as it stands with its lid off."""
    d.call("add_assembly", name="TSAC open")
    d.call("set_active_part", part="TSAC open")
    o = place_walls(d, {})
    for key in ("liners", "airbox"):
        o[key] = occ(d, A.PARTS[key], A.PARTS[key])
    place_items(d, o)
    return o


def place_items(d, o):
    """The bay's items, each part at every placement (fs_accumulator.
    electrical_items: one part per purchase)."""
    for part, name, at in A.item_placements():
        o[name] = occ(d, part, name, at)
    return o


def place_plugs(d, o):
    for name, at in A.plug_placements():
        o[name] = occ(d, A.PLUG_PART, name, at)
    return o


def segment_part(k):
    return A.SEGMENT_PART[A.SECTION_SERIES[k]]


def place_box(d):
    d.call("add_assembly", name="TSAC box")
    d.call("set_active_part", part="TSAC box")
    o = {"open": occ(d, "TSAC open", "TSAC open"),
         "lid": occ(d, A.PARTS["lid"], A.PARTS["lid"])}
    place_plugs(d, o)
    for k in range(A.SECTIONS):
        o[f"seg{k}"] = occ(d, segment_part(k), f"Segment {k + 1}",
                           A.segment_origin(k))
    return o


def place_shell(d):
    """TSAC shell: the container's outside (floor, walls, lid) and what is
    fixed to its outside (the envelopes). Everything else is inside these
    walls: the placement clearances are measured on this, not on the box
    with its 420 cells."""
    d.call("add_assembly", name="TSAC shell")
    d.call("set_active_part", part="TSAC shell")
    o = {key: occ(d, A.PARTS[key], A.PARTS[key])
         for key in ("floor", "u", "side", "lid")}
    return place_items(d, o)


def build_segment_envelope(d, name="Segment envelope (lift check)"):
    """The segment's outline as one prism, from the floor liner to the
    sense board's top: what a lift past the frame needs."""
    A._new_part(d, name)
    A._extrude(d, "Segment envelope", A._plane_z(0.0),
               A._chamfered(0.0, 0.0, A.MOD_X, A.MOD_Y, A.CHAMFER),
               A.MOD_Z + A.SENSE_BOARD[2])
    return name


def gusset_positions(m):
    return [A.place(m, (dx * (A.BRACKET_W / 2 - A.GUSSET_T / 2), 0.0, 0.0))
            for dx in (-1.0, 1.0)]


def place_mounts(d, ms, asm="TSAC mounts"):
    d.call("add_assembly", name=asm)
    d.call("set_active_part", part=asm)
    o = {}
    for m in ms:
        o[m["name"]] = occ(d, A.bracket_part(m["shape"]),
                           "Bracket " + m["name"], m["position"],
                           m["orientation"])
        for j, p in enumerate(gusset_positions(m)):
            o[m["name"] + f" g{j}"] = occ(
                d, A.gusset_part(m["shape"]), f"Gusset {m['name']} {j + 1}",
                (p[0], p[1], 0.0), m["orientation"])
    return o


def place_fem(d, ms):
    """The container's structure as top-level occurrences (assembly study
    participants): floor, walls, partition, lid, brackets, gussets. The lid
    is bolted to every wall (outer ones through its flange, internal ones,
    which reach it (EV 5.5.11), through clips): bonded here."""
    d.call("add_assembly", name="TSAC structure (FEM)")
    d.call("set_active_part", part="TSAC structure (FEM)")
    o = {}
    place_walls(d, o)
    o = {A.PARTS[k] if k in A.PARTS else k: v for k, v in o.items()}
    o[A.PARTS["lid"]] = occ(d, A.PARTS["lid"], A.PARTS["lid"])
    for m in ms:
        n = "Bracket " + m["name"]
        o[n] = occ(d, A.bracket_part(m["shape"]), n, m["position"],
                   m["orientation"])
        for j, p in enumerate(gusset_positions(m)):
            n = f"Gusset {m['name']} {j + 1}"
            o[n] = occ(d, A.gusset_part(m["shape"]), n, (p[0], p[1], 0.0),
                       m["orientation"])
    return o


# ---------------------------------------------------------------------------
V_CELL = math.pi / 4.0 * A.CELL_D ** 2 * A.CELL_H


def cells_in(vol):
    """Cells in a body of cans (one extrude a layer: one body of n)."""
    return int(round(vol / V_CELL))


def real_masses(d, parts):
    """The real densities the library lacks, as mass overrides on the
    bodies they belong to (fs_accumulator.REAL_DENSITY): a cell 71 g (a
    layer's body of n cans weighs n of them), the PC-V0 holder caps, FR4,
    Nomex, a stated envelope mass. The bay's items and the plugs carry
    their masses by override where they are built."""
    seg_parts = set(A.SEGMENT_PART.values())
    for part in parts:
        seg = part in seg_parts
        for b in S.part_bodies(d, part):
            name, vol, i = b["name"], b["volume_mm3"], b["body"]
            if seg and name.startswith("Cells"):
                S._override(d, part, i,
                            mass_g=cells_in(vol) * A.CELL["mass_max_g"])
            elif seg and "cap" in name:
                S._override(d, part, i, density_kg_m3=1200.0)
            elif "FR4" in name or part == A.PARTS["airbox"]:
                S._override(d, part, i, density_kg_m3=1850.0)
            elif part == A.PARTS["liners"]:
                S._override(d, part, i, density_kg_m3=720.0)
            elif seg and "envelope" in name:
                # the segment's sense board + harness: an estimate
                S._override(d, part, i, mass_g=150.0)


def part_mass(d, part):
    """A part's mass and CoG as the app weighs it (real_masses set what
    the library's densities do not say)."""
    mp = d.call("mass_properties", part=part)
    tot = mp["total"]
    if tot.get("mass_g") is None:
        raise SystemExit(f"{part}: its mass is unknown ({tot})")
    return {"mass_g": round(tot["mass_g"], 1),
            "cog_mm": [round(v, 1) for v in tot["center_of_mass_mm"]],
            "bodies": len(mp["bodies"])}


# ---------------------------------------------------------------------------
def face_of(d, part, pred, what):
    hits = [f for b in d.call("list_elements", part=part)["bodies"]
            for f in b["faces"] if pred(f)]
    if len(hits) != 1:
        raise SystemExit(f"{what}: {len(hits)} faces match on {part}")
    return hits[0]["name"]


def _plane_at(f, axis, value, sign):
    return (f["kind"] == "plane" and abs(f["centroid"][axis] - value) < 0.05
            and f["normal"][axis] * sign > 0.9)


def load_faces(d):
    """Each content face by name (fs_accumulator.content_faces)."""
    P = A.PARTS
    xc = A.cross_wall_x(0)
    spec = {
        (P["u"], "rear inner"): (0, A.X_REAR_IN, -1),
        (P["u"], "front inner"): (0, A.XW0 + A.WALL_T, +1),
        (P["u"], "right inner"): (1, -A.W_IN / 2, +1),
        (P["side"], "inner"): (1, A.W_IN / 2, -1),
        (P["centre"], "-y"): (1, -A.INNER_T / 2, -1),
        (P["centre"], "+y"): (1, A.INNER_T / 2, +1),
        (P["cross"], "front"): (0, xc[0], -1),
        (P["cross"], "rear"): (0, xc[1], +1),
        (P["partition"], "front"): (0, A.X_PART, -1),
        (P["partition"], "rear"): (0, A.X_PART + A.WALL_T, +1),
        (P["floor"], "top"): (2, A.Z_FLOOR, +1),
    }
    out = {}
    for (part, which), (ax, v, sg) in spec.items():
        out[(part, which)] = face_of(
            d, part, lambda f, ax=ax, v=v, sg=sg: _plane_at(f, ax, v, sg),
            f"{part} {which}")
    return out


def seat_of(d, m):
    """The bracket plate's underside, where it is clamped to the frame's
    tab (the support of the EV 5.5.8 studies)."""
    part, z = A.bracket_part(m["shape"]), m["bolt_car_mm"][2]
    return face_of(d, part, lambda f: _plane_at(f, 2, z, -1),
                   part + " seat")


def bore_of(d, part):
    hits = [f for b in d.call("list_elements", part=part)["bodies"]
            for f in b["faces"] if f["kind"] == "cylinder"
            and abs((f.get("radius") or 0) - A.HOLE / 2) < 1e-3]
    if len(hits) != 1:
        raise SystemExit(f"{part}: {len(hits)} M8 bores")
    return hits[0]["name"]


def structural_reads(d, sid, simname, at, ms, nudged=False):
    """The stress near a peak on a re-entrant weld corner (a plate's edge
    bonded on another's face: a singularity, one node, whose value grows
    with the mesh). From the peak, along each of the six axis directions
    that stays in material: the reading at 0.4 t and 1.0 t (t the 2.5 mm
    wall, the IIW hot-spot points). A direction along the singular edge
    itself (its 1 t reading still 0.8 of the peak) is not a way out of the
    corner and is dropped with its opposite; the structural stress is the
    largest 1 t reading of the rest. The IIW extrapolation 1.67 s(0.4t) -
    0.67 s(1t) is the weld toe's (a fatigue measure), reported beside it."""
    at = list(at)
    t = A.WALL_T
    peak = d.call("sample_study", id=sid, simulation=simname,
                  at_mm=at)["von_mises_mpa"]
    dirs = {}
    for ax in range(3):
        for sg in (-1.0, 1.0):
            row = {}
            for k in (0.4 * t, t):
                p = list(at)
                p[ax] += sg * k
                v = d.call("sample_study", id=sid, simulation=simname,
                           at_mm=p)
                row[k] = (v["von_mises_mpa"], v["distance_mm"])
            if row[t][1] > 0.75 or row[0.4 * t][1] > 0.75:
                continue          # out of the material that way
            dirs["xyz"[ax] + ("+" if sg > 0 else "-")] = {
                "s_04t": round(row[0.4 * t][0], 1),
                "s_1t": round(row[t][0], 1),
                "iiw": round(1.67 * row[0.4 * t][0] - 0.67 * row[t][0], 1)}
    if not dirs and not nudged:
        # a peak node on a thin wall's FACE (a slot's corner): every step
        # from it along an axis leaves the material on one side and runs
        # along the face on the others. Start again 0.5 mm into the wall,
        # along whichever axis the sample says is material (the mirror
        # case's peak lay mid-wall and read so; -y read its raw peak)
        for ax in range(3):
            for sg in (-1.0, 1.0):
                p = list(at)
                p[ax] += sg * 0.5
                v = d.call("sample_study", id=sid, simulation=simname,
                           at_mm=p)
                if v["distance_mm"] < 0.05:
                    r = structural_reads(d, sid, simname, p, ms,
                                         nudged=True)
                    if r.get("corner"):
                        r["nudged_from_mm"] = at
                        return r
    if not dirs:
        return {"corner": False, "note": "no direction stays in material"}
    along = [k for k, v in dirs.items() if v["s_1t"] >= 0.8 * peak]
    drop = set()
    for k in along:
        drop |= {k, k[0] + ("-" if k[1] == "+" else "+")}
    rest = {k: v for k, v in dirs.items() if k not in drop} or dirs
    s1t = max(v["s_1t"] for v in rest.values())
    return {"corner": True, "at_mm": at, "peak_sampled_mpa": round(peak, 1),
            "directions": dirs, "dropped_along_the_edge": sorted(drop),
            "structural_stress_1t_mpa": round(s1t, 1),
            "iiw_hot_spot_max_mpa": max(v["iiw"] for v in rest.values())}


def section_masses(masses):
    """kg per section (its segment, its share of the liners)."""
    lin = masses["liners"]["mass_g"] / A.SECTIONS
    return [(masses[f"segment{n}"]["mass_g"] + lin) / 1000.0
            for n in A.SECTION_SERIES]


def run_fem(d, data, ms, masses, st):
    """The six EV 5.5.8 cases, each its own static study: the container's
    own mass by `gravity` at the case's acceleration, the contents' as a
    Force on the face each bears on. Supports: every bracket plate's
    underside fixed where it is clamped to the frame's 10 mm steel tab (a
    preloaded M8 8.8, ~16 kN, against at most 3.8 kN of lift keeps the
    joint closed; an assembly study takes no pin support, and a fixed bore
    put a rigid clamp's singularity on every bolt hole). The bolt's
    bearing in the plate is checked by hand (fs_accumulator.tab_stress)."""
    asm = "TSAC structure (FEM)"
    d.call("set_active_part", part=asm)
    faces = load_faces(d)
    bores = {m["shape"]: seat_of(d, m) for m in ms}
    m_secs = section_masses(masses)
    m_bay = (masses["envelopes"]["mass_g"] + masses["plugs"]["mass_g"]
             + masses["airbox"]["mass_g"]) / 1000.0
    occs = {o["name"]: o["id"] for o in d.call("list_occurrences")[
        "occurrences"]}
    setup_out = {"mesh_mm": MESH_MM, "material": A.AL5052,
                 "m_sections_kg": [round(v, 4) for v in m_secs],
                 "m_bay_kg": round(m_bay, 4),
                 "cases": A.LOAD_CASES,
                 "participants": sorted(occs),
                 "mounts": [(m["name"], m["position"]) for m in ms]}
    participants = [{"occurrence": occs[A.PARTS["floor"]], "role": "meshed",
                     "mesh_size": MESH_MM}]
    for n, i in occs.items():
        if n != A.PARTS["floor"]:
            participants.append({"occurrence": i, "role": "bonded",
                                 "mesh_size": MESH_MM})
    sim = d.call("add_simulation", subject=asm, name="TSAC 40/40/20 g",
                 mesh_size_mm=MESH_MM, participants=participants)
    sim_id = sim["id"]
    simname = sim.get("name", "TSAC 40/40/20 g")
    out = []
    for name, u, g_n in A.LOAD_CASES:
        a = g_n * S.G
        study_r = d.call("add_study", type="static", name=f"EV 5.5.8 {name}",
                         simulation=simname, material=A.AL5052)
        sid = study_r["id"]
        d.call("set_study", id=sid, simulation=simname, mesh_size=MESH_MM,
               gravity=[u[0] * a, u[1] * a, u[2] * a], converge="never")
        for m in ms:
            ok_regen(d.call("add_load", study=sid, simulation=simname,
                            type="fixed", occurrence=occs["Bracket " +
                                                          m["name"]],
                            face=bores[m["shape"]]), "fixed " + m["name"])
        # one force per (occurrence, face): the contents bearing on it
        grouped = {}
        for content, on, part, which in A.content_faces(u):
            if content == "bay":
                kg = m_bay
            else:
                kg = m_secs[int(content.split()[-1]) - 1]
            grouped.setdefault((on, part, which), []).append((content, kg))
        loads = []
        for (on, part, which), rows in grouped.items():
            kg = sum(k for _, k in rows)
            f_n = kg * a
            r = d.call("add_load", study=sid, simulation=simname,
                       type="force", occurrence=occs[on],
                       face=faces[(part, which)], magnitude=f_n,
                       direction=list(map(float, u)))
            ok_regen(r, f"load on {on}")
            loads.append({"contents": [c for c, _ in rows],
                          "on": f"{on} ({which})", "kg": round(kg, 3),
                          "n": round(f_n, 1)})
        t = time.time()
        row_s = st.study(sid, simulation=sim_id, timeout_s=3600.0)
        wall = row_s.get("solve_s")
        if wall is None:
            wall = time.time() - t
        if row_s["how"] == "unchecked":
            out.append({"case": name, "state": UNCHECKED, "loads": loads})
            continue
        sr = row_s.result or {}
        if sr.get("error"):
            out.append({"case": name, "error": sr["error"],
                        "wall_s": round(wall, 1), "loads": loads})
            print(f"   {name}: ERROR {sr['error']}")
            continue
        top = {k: sr.get(k) for k in ("max_von_mises_mpa",
                                       "max_displacement_mm",
                                       "factor_of_safety", "solver",
                                       "elements", "nodes",
                                       "peak_at_support_edge")}
        row = {"case": name, "study": f"EV 5.5.8 {name}",
               "solver": sr.get("solver"),
               "wall_s": round(wall, 1), "nodes": sr.get("nodes"),
               "elements": sr.get("elements"),
               "dof": (sr.get("nodes") or 0) * 3,
               "max_von_mises_mpa": top["max_von_mises_mpa"],
               "max_displacement_mm": top["max_displacement_mm"],
               "factor_of_safety_welded": top["factor_of_safety"],
               "factor_of_safety_h32": None, "loads": loads,
               "peak_at_support_edge": top["peak_at_support_edge"],
               "gravity_m_s2": [u[0] * a, u[1] * a, u[2] * a]}
        vm = _vm(row)
        if vm:
            row["factor_of_safety_welded"] = round(A.AL5052["yield_mpa"] / vm,
                                                   2)
            row["factor_of_safety_h32"] = round(A.AL5052_H32_YIELD / vm, 2)
        pk = top["max_von_mises_mpa"] or {}
        row["near_peak"] = structural_reads(d, sid, simname, pk.get("at"),
                                            ms) if pk.get("at") else None
        pe = top["peak_at_support_edge"]
        away = pe.get("max_von_mises_away_mpa") if isinstance(pe, dict) \
            else None
        row["max_von_mises_away_from_supports_mpa"] = away
        row["fos_welded_away"] = round(A.AL5052["yield_mpa"] / away, 2) \
            if away else row["factor_of_safety_welded"]
        row["fos_h32_away"] = round(A.AL5052_H32_YIELD / away, 2) \
            if away else row["factor_of_safety_h32"]
        pe_ = top["peak_at_support_edge"]
        aw = pe_.get("away_at") if isinstance(pe_, dict) else None
        if aw and pk.get("at") and math.dist(aw, pk["at"]) > 1.0:
            # the largest stress off the supports is a second corner:
            # read it the same way, and judge on the worse
            row["near_away_peak"] = structural_reads(d, sid, simname, aw, ms)
        np_ = row["near_peak"] or {}
        na_ = row.get("near_away_peak") or {}
        if np_.get("corner") or na_.get("corner"):
            st_ = max(x.get("structural_stress_1t_mpa") or 0.0
                      for x in (np_, na_))
            row["structural_stress_mpa"] = st_
            row["fos_welded_structural"] = round(A.AL5052["yield_mpa"] / st_,
                                                 2)
        else:
            row["structural_stress_mpa"] = away or vm
            row["fos_welded_structural"] = row["fos_welded_away"]
        out.append(row)
        print(f"   {name}: {row['solver']}, {wall:.1f} s, vm {vm} MPa at "
              f"{pk.get('at')} (away from supports {away}), structural "
              f"{row['structural_stress_mpa']} MPa FoS welded "
              f"{row['fos_welded_structural']}, disp "
              f"{(top['max_displacement_mm'] or {}).get('value')}")
    data["studies"] = out
    data["fem_setup"] = setup_out
    return out


def _vm(s):
    v = s.get("max_von_mises_mpa")
    return v.get("value") if isinstance(v, dict) else v


# ---------------------------------------------------------------------------
def thermal_receipt(out_dir, st=None):
    """fs_acc_thermal's receipt (no app, ~5 s): memoized on its sources
    and on what the lap model reads of the car beside them (its mass and
    CoG, the aero, the lateral grip, the scoring: fs_laptime.external_inputs),
    so a heavier car's hottest cell is not the lighter one's."""
    import fs_acc_thermal as T
    import fs_laptime as LT
    srcs = [A.__file__, T.__file__, LT.__file__, S.__file__]
    thermal_p = os.path.join(out_dir, "accumulator_thermal.json")

    def compute():
        T.main()
        th = json.load(open(thermal_p))
        des = th["runs"]["design: rows, derate on"]
        raw = th["runs"]["rows, no derate (what the AMS would see)"]
        return {
            "stale": False, "operating_point": th["operating_point"],
            "conductance": th["conductance"],
            "needed_w_k": th["needed_w_k"],
            "fan_options": th["fan_options"],
            "hottest_no_derate_c": raw["t_hottest_max_c"],
            "hottest_with_derate_c": des["t_hottest_max_c"],
            "air_out_max_c": raw["t_air_out_max_c"],
            "rows_end_no_derate_c": raw["t_rows_end_c"],
            "laps_derated": des["laps_derated"],
            "derate_cost_s": th["derate_cost_s"],
            "derate_cost_points": th["derate_cost_points"],
            "hot_day_35c": {k: th["runs"]["air and start at 35 C, derate on"]
                            [k] for k in ("t_hottest_max_c", "laps_derated",
                                          "time_s")},
            "source": (os.path.relpath(thermal_p, ROOT)
                       if os.path.abspath(thermal_p).startswith(ROOT + os.sep)
                       else thermal_p),
        }

    if st is not None and hasattr(st, "memo"):
        src_hashes = {
            os.path.basename(f): hashlib.sha256(open(f, "rb").read()).hexdigest()
            for f in srcs
        }
        return st.memo("thermal", {"sources": src_hashes,
                                   "car": LT.external_inputs()}, compute)
    if (not os.path.exists(thermal_p)
            or os.path.getmtime(thermal_p) < max(os.path.getmtime(f)
                                                 for f in srcs)):
        return compute()
    th = json.load(open(thermal_p))
    des = th["runs"]["design: rows, derate on"]
    raw = th["runs"]["rows, no derate (what the AMS would see)"]
    return {
        "stale": False, "operating_point": th["operating_point"],
        "conductance": th["conductance"],
        "needed_w_k": th["needed_w_k"],
        "fan_options": th["fan_options"],
        "hottest_no_derate_c": raw["t_hottest_max_c"],
        "hottest_with_derate_c": des["t_hottest_max_c"],
        "air_out_max_c": raw["t_air_out_max_c"],
        "rows_end_no_derate_c": raw["t_rows_end_c"],
        "laps_derated": des["laps_derated"],
        "derate_cost_s": th["derate_cost_s"],
        "derate_cost_points": th["derate_cost_points"],
        "hot_day_35c": {k: th["runs"]["air and start at 35 C, derate on"][k]
                        for k in ("t_hottest_max_c", "laps_derated",
                                  "time_s")},
        "source": (os.path.relpath(thermal_p, ROOT)
                   if os.path.abspath(thermal_p).startswith(ROOT + os.sep)
                   else thermal_p),
    }


def firewall_check(g, ms):
    """The front brackets stop CLEAR behind the firewall's TS face, which
    fs_controls places: the assumption in fs_accumulator.FIREWALL_DX
    checked against fs_controls.firewall."""
    try:
        import fs_controls as C
        fw = C.firewall(g.lay)
        back = fw["x"] + C.FW_INSULATOR + C.FW_AL
    except Exception as e:     # noqa: BLE001 - a receipt row
        return {"error": str(e)}
    fronts = [m for m in ms if m["kind"] == "front"]
    gm = A.bracket_geometry(*fronts[0]["key"])
    x_end = A.XW0 - (gm["y_end"] - A.YO)
    return {"firewall_ts_face_x": round(back, 2),
            "bracket_front_x": round(x_end, 2),
            "gap_mm": round(x_end - back, 2), "pass": x_end - back >= 0.5}


# ---------------------------------------------------------------------------
def main():
    st = stages.current()
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=(st is None))
    if st is None:
        ap.add_argument("--studies", action="store_true")
        ap.add_argument("--recompute", action="store_true")
        ap.add_argument("--fem-only", action="store_true",
                        help="a development run: build, mass and the studies; "
                        "no requirements, lift or clash checks (its receipt "
                        "says so and is not a stage's)")
        ap.add_argument("--save", default=None)
    args = ap.parse_args()
    out_dir = str(st.out) if st is not None else S.out_dir()
    dxf_dir = os.path.join(out_dir, "accumulator_dxf")
    os.makedirs(out_dir, exist_ok=True)
    if st is None:
        d = Client(port=args.port, timeout=900.0)
        mode = ("recompute" if args.recompute else
                "studies" if args.studies else "default")
        st = _StandaloneCtx(d, out_dir, mode=mode)
        d.call("new_project")
    else:
        d = st.app._remote
    data = st.data
    rules = []

    with st.step("design (frame graph, mounts, pack, cells, cooling)"):
        g = F.design()
        ms0, _, _ = A.mounts(g)
        data["pack"] = A.pack_numbers()
        data["cell"] = A.CELL
        data["cell_stress_ev_5_5_14"] = A.cell_stress()
        data["material_choice"] = A.material_choice()
        data["thermal"] = thermal_receipt(out_dir, st=st)
        data["mount_screen"] = A.mount_clearance(g, ms0)
        data["firewall"] = firewall_check(g, ms0)
        data["layout"] = {
            "box_reserved": S.ACCUMULATOR_BOX,
            "container_outer": {"x": [A.X0, A.X1], "y": [-A.YL, A.YL],
                                "z": [A.Z0, A.Z_TOP]},
            "walls_x": [A.XW0, A.XW1], "walls_y": [-A.YO, A.YO],
            "compartment_mm": [A.COMP_X, A.COMP_Y, A.WALL_H],
            "compartment_rows_x": [list(A.comp_x(r)) for r in range(3)],
            "segment_mm": [A.MOD_X, A.MOD_Y, A.MOD_Z],
            "places": [A.COLS, A.ROWS, A.LAYERS],
            "bay_x_mm": A.BAY, "headspace_mm": A.HEADSPACE,
            "pitch_across_mm": A.PT, "pitch_along_mm": A.PL,
            "lane_mm": A.LANE, "bore_mm": A.BORE,
            "fans": A.FAN, "fan_z": A.FAN_Z,
            "thickness_mm": {"floor": A.FLOOR_T, "walls": A.WALL_T,
                             "lid": A.LID_T, "brackets": A.BRACKET_T,
                             "tabs_steel": A.TAB_T}}
        sc = [r for r in data["mount_screen"] if r["clearance_mm"] < 0.05]
        if sc:
            raise SystemExit(f"mounts meet the frame (screen): {sc}")
        rules.append(R.report("EV 5.5.8", None, None, "see the FEM rows"))
    d.call("rename_part", part=d.call("list_parts")["parts"][0]["name"],
           new_name="scratch")
    with st.step("frame in the app (4 parts by group)"):
        build_frame_parts(d, g, data)
    with st.step("accumulator parts"):
        made, ms = build_accumulator_parts(d, g, data)

    with st.step("assemblies"):
        place_open(d)
        place_shell(d)
        seg_env = build_segment_envelope(d)
        place_box(d)
        place_mounts(d, ms)
        d.call("add_assembly", name="Accumulator")
        d.call("set_active_part", part="Accumulator")
        occ(d, "TSAC box", "TSAC box")
        occ(d, "TSAC mounts", "TSAC mounts")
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
        # every part of the closed box top-level: an assembly's sweep does
        # not look inside its sub-assemblies (friction-accumulator.md 9),
        # and the plugs met the segments' sense boards only in the car
        d.call("add_assembly", name="TSAC box (flat)")
        d.call("set_active_part", part="TSAC box (flat)")
        place_walls(d, {})
        for key in ("liners", "airbox", "lid"):
            occ(d, A.PARTS[key], A.PARTS[key])
        place_items(d, {})
        place_plugs(d, {})
        for k in range(A.SECTIONS):
            occ(d, segment_part(k), f"Segment {k + 1}", A.segment_origin(k))
        d.call("add_assembly", name="TSAC segment removal")
        d.call("set_active_part", part="TSAC segment removal")
        o_rm = {"open": occ(d, "TSAC open", "TSAC open")}
        for k in range(A.SECTIONS):
            o_rm[f"seg{k}"] = occ(d, segment_part(k), f"Segment {k + 1}",
                                  A.segment_origin(k))

    with st.step("sheet metal: checks, flat patterns, DXF"):
        os.makedirs(dxf_dir, exist_ok=True)
        sheet = {}
        keys = ["floor", "u", "side", "centre", "cross", "partition",
                "lid"]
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
            bs = d.call("get_state")["bodies"][0]
            size = [round(bs["bbox_max"][i] - bs["bbox_min"][i], 2)
                    for i in range(3)]
            path = os.path.join(dxf_dir, part.replace(" ", "_") + ".dxf")
            dx = d.call("export_dxf", path=path, mark=part)
            d.call("suppress_feature", feature_id=r["id"], suppressed=True)
            cfg = d.call("add_configuration", name="Flat")["id"]
            d.call("set_configuration", id=cfg,
                   unsuppressed_features=[r["id"]])
            sheet[part] = {"material": rules_["material"],
                           "gauge": rules_["gauge"],
                           "thickness_mm": rules_["thickness_mm"],
                           "bend_radius_mm": rules_["bend_radius_mm"],
                           "violations": chk["violations"],
                           "bends": len(bends), "blank_bbox_mm": size,
                           "dxf": (os.path.relpath(path, ROOT)
                                   if os.path.abspath(path).startswith(
                                       ROOT + os.sep) else path),
                           "dxf_ok": not dx.get("error")}
        data["sheet_metal"] = sheet
        for f in os.listdir(dxf_dir):     # an old design's blanks
            if f.endswith(".dxf") and f[:-4].replace("_", " ") not in sheet:
                os.remove(os.path.join(dxf_dir, f))
        t_floor = sheet[A.PARTS["floor"]]["thickness_mm"]
        t_walls = min(sheet[A.PARTS[k]]["thickness_mm"] for k in
                      ("u", "side", "centre", "cross", "partition", "lid"))
        rules.append(R.report("EV 5.5.5", t_floor >= 3.2 and t_walls >= 2.3,
                              {"bottom_mm": t_floor, "walls_lid_min_mm":
                               t_walls, "internal_walls_mm": A.INNER_T,
                               "material": "aluminium"},
                              "the app's sheet-metal rules of each part",
                              by="stage_accumulator (app)"))
        t_br = A.BRACKET_T
        rules.append(R.report("EV 5.5.9", len(ms) >= 2 and t_br >= 4.0,
                              {"attachments": len(ms), "bracket_mm": t_br,
                               "gussets_per_bracket": 2,
                               "gusset_mm": A.GUSSET_T,
                               "doubler_mm": A.DOUBLER_T,
                               "e_over_d": round(A.EDGE / A.HOLE, 2)},
                              "aluminium brackets >= 4 mm with gussets; "
                              "T 10.1.4 e/D >= 1.5 on the hole",
                              by="stage_accumulator (app)"))

    with st.step("geometry and mass"):
        geo = {}
        parts = [p for k, p in A.PARTS.items()] + \
            [A.bracket_part(i) for i in range(len(ms))] + \
            [A.gusset_part(i) for i in range(len(ms))] + \
            [A.tab_part(i) for i in range(len(ms))]
        for part in parts:
            d.call("set_active_part", part=part)
            cg = d.call("check_geometry")
            geo[part] = {"ok": cg.get("ok"), "issues": [
                i for i in cg.get("issues", []) if i.get("severity") !=
                "info"]}
        data["check_geometry"] = geo
        masses = {f"segment{n}": part_mass(d, A.SEGMENT_PART[n])
                  for n in set(A.SECTION_SERIES)}
        for k in ("floor", "u", "side", "centre", "cross", "partition",
                  "lid", "liners", "airbox"):
            masses[k] = part_mass(d, A.PARTS[k])
        # the bay's items and the plugs over all their placements, from
        # their data (each part's mass is its override)
        masses["envelopes"] = A.items_mass()
        pb = A.plug_boxes()
        masses["plugs"] = {"mass_g": round(1000.0 * A.PLUG_KG * len(pb), 1),
                           "cog_mm": [round(sum((b[i + 1][0] + b[i + 1][1])
                                                / 2.0 for b in pb)
                                            / len(pb), 1) for i in range(3)]}
        for i in range(len(ms)):
            masses[f"bracket{i}"] = part_mass(d, A.bracket_part(i))
            masses[f"gusset{i}"] = part_mass(d, A.gusset_part(i))
            masses[f"tab{i}"] = part_mass(d, A.tab_part(i))
        data["masses"] = masses
        for n in set(A.SECTION_SERIES):
            cells = sum(cells_in(b["volume_mm3"]) for b in d.call(
                "mass_properties", part=A.SEGMENT_PART[n])["bodies"]
                if b["name"].startswith("Cells"))
            if cells != n * A.PARALLEL:
                raise SystemExit(f"{A.SEGMENT_PART[n]}: {cells} cell bodies")
        tot, mom = 0.0, [0.0, 0.0, 0.0]
        groups = {"cells": 0.0, "segments less cells": 0.0, "container": 0.0,
                  "liners": 0.0, "AIR box": 0.0,
                  "electrical envelopes (fans, AIRs, AMS, connectors)": 0.0,
                  "plugs": 0.0, "mounts (brackets, gussets)": 0.0}

        def add(row, c, grp, cnt=1):
            nonlocal tot
            for _ in range(cnt):
                tot += row["mass_g"]
                for i in range(3):
                    mom[i] += row["mass_g"] * c[i]
            groups[grp] += cnt * row["mass_g"] / 1000.0
        for k in range(A.SECTIONS):
            row = masses[f"segment{A.SECTION_SERIES[k]}"]
            o = A.segment_origin(k)
            add(row, [o[i] + row["cog_mm"][i] for i in range(3)],
                "segments less cells")
        cells_kg = A.CELLS * A.CELL["mass_max_g"] / 1000.0
        groups["cells"] = cells_kg
        groups["segments less cells"] -= cells_kg
        for key in ("floor", "u", "side", "centre", "partition", "lid"):
            add(masses[key], masses[key]["cog_mm"], "container")
        for r_ in range(2):
            for s_ in range(2):
                off = cross_offset(r_, s_)
                c = masses["cross"]["cog_mm"]
                add(masses["cross"], [c[i] + off[i] for i in range(3)],
                    "container")
        add(masses["liners"], masses["liners"]["cog_mm"], "liners")
        add(masses["airbox"], masses["airbox"]["cog_mm"], "AIR box")
        add(masses["envelopes"], masses["envelopes"]["cog_mm"],
            "electrical envelopes (fans, AIRs, AMS, connectors)")
        add(masses["plugs"], masses["plugs"]["cog_mm"], "plugs")
        for m in ms:
            row = masses[f"bracket{m['shape']}"]
            add(row, A.place(m, row["cog_mm"]), "mounts (brackets, gussets)")
            row = masses[f"gusset{m['shape']}"]
            for p in gusset_positions(m):
                c = row["cog_mm"]
                cc = A.place({**m, "position": [p[0], p[1], 0.0]}, c)
                add(row, cc, "mounts (brackets, gussets)")
        tabs_kg = sum(masses[f"tab{m['tab']}"]["mass_g"] for m in ms) / 1e3
        d.call("set_active_part", part="Accumulator")
        mp = d.call("mass_properties")
        cog = [v / tot for v in mom]
        data["mass"] = {
            "accumulator_kg": round(tot / 1000.0, 2),
            "accumulator_cog_mm": [round(v, 1) for v in cog],
            "by_group_kg": {k: round(v, 2) for k, v in groups.items()},
            "frame_tabs_kg": round(tabs_kg, 3),
            "accumulator_app_kg": round((mp["total"]["mass_g"] or 0) / 1000.0,
                                        2),
            "accumulator_app_cog_mm_mass_weighted": [round(sum(
                o["mass_g"] * o["center_of_mass_mm"][i] for o in
                mp["occurrences"]) / sum(o["mass_g"] for o in
                                         mp["occurrences"]), 1)
                for i in range(3)],
            "assumed": {"fs_frame_beam.TSAC_KG": FB.TSAC_KG,
                        "cog_over_box_floor_mm": FB.TSAC_COG_OVER_FLOOR},
            "cog_over_box_floor_mm": round(cog[2] - A.Z0, 1),
            "cells_kg": round(cells_kg, 2),
            "note": "corrected = the app's volumes and CoGs with the real "
                    "densities of PC-V0 holders, FR4, Nomex, the 71 g "
                    "cell and the stated envelope masses; the frame's tabs "
                    "are the frame's mass"}
        loads = A.mount_loads(tot / 1000.0, cog, ms)
        data["mount_loads_n"] = loads
        data["tab_check"] = A.tab_stress(ms, loads)
        sec = section_masses(masses)
        # EV 5.3.4: the section = its segment, its liners and, conservative,
        # the two cross/end walls and the side walls' share bounding it
        walls = 2 * masses["cross"]["mass_g"] / 1000.0
        data["section_mass_kg"] = [round(v + walls, 3) for v in sec]

    if isinstance(st, _StandaloneCtx) and args.fem_only:
        data["fem_only"] = True
        run_fem(d, data, ms, data["masses"], st)
        with open(os.path.join(out_dir, "accumulator_fem_only.json"), "w") as fh:
            json.dump({"stage": "accumulator", "data": data,
                       "steps": data["steps"], "failures": st.failures},
                      fh, indent=2, default=_jsonable)
        return
    with st.step("requirements: EV 5.3.4 (and its controls), T 3.15.3, "
                 "EV 5.5.1"):
        worst = max(range(A.SECTIONS), key=lambda k: A.SECTION_SERIES[k])
        for name, val in (("acc_section_series", A.SECTION_SERIES[worst]),
                          ("acc_cell_v_max", A.CELL["v_max"]),
                          ("acc_cell_ah", A.CELL["capacity_ah"]),
                          ("acc_parallel", A.PARALLEL),
                          ("acc_section_kg",
                           round(max(data["section_mass_kg"]), 4)),
                          ("acc_ctrl_section_series", 29),
                          ("acc_ctrl_energy_series", 27)):
            d.call("set_variable", name=name, expression=f"{val:.6g}",
                   scope="project", comment="stage_accumulator.py "
                   "(fs_accumulator / the P50B datasheet)")
        d.call("set_active_part", part="Accumulator in frame")
        doc = [p["id"] for p in d.call("list_parts")["parts"]
               if p["name"] == "Accumulator in frame"][0]
        reqs = []

        def req(name, measure, bound, src, expect, rid=None):
            # a negative control checks no clause: it rolls up under none
            kw = {"rule": rid} if rid and expect == "pass" else {}
            r = d.call("add_requirement", name=name, measure=measure,
                       bound=bound, source=src, **kw)
            if r.get("error"):
                raise SystemExit(f"{name}: {r}")
            reqs.append({"id": r.get("id"), "name": name, "expect": expect,
                         "rule": rid})
        e = {"kind": "expression", "unit": "V"}
        mj = ("acc_parallel * acc_cell_v_max * acc_cell_ah * 3600 / 1e6")
        req("EV 5.3.4 section voltage <= 120 V",
            dict(e, expression="acc_section_series * acc_cell_v_max"),
            {"kind": "at_most", "value": 120.0}, "EV 5.3.4", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 section energy <= 6 MJ (EV 5.1.2)",
            {"kind": "expression", "unit": "MJ", "expression":
             "acc_section_series * " + mj},
            {"kind": "at_most", "value": 6.0}, "EV 5.3.4 / EV 5.1.2", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 section mass <= 12 kg",
            {"kind": "expression", "unit": "kg", "expression":
             "acc_section_kg"}, {"kind": "at_most", "value": 12.0},
            "EV 5.3.4: segment + liners + both cross walls", "pass",
            "EV 5.3.4")
        req("EV 5.3.4 a 29s section (negative control)",
            dict(e, expression="acc_ctrl_section_series * acc_cell_v_max"),
            {"kind": "at_most", "value": 120.0},
            "negative control: must FAIL", "fail", "EV 5.3.4")
        req("EV 5.3.4 a 27s3p P50B section's energy (negative control)",
            {"kind": "expression", "unit": "MJ", "expression":
             "acc_ctrl_energy_series * " + mj},
            {"kind": "at_most", "value": 6.0},
            "negative control: must FAIL (6.12 MJ)", "fail", "EV 5.3.4")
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
                "T 3.15.3" if name.startswith("T 3.15.3") else None)
        data["requirements_defined"] = reqs

    with st.step("check requirements"):
        res = d.request("check_requirements", {}, timeout=1800.0)
        rows = res.get("rows") or res.get("requirements") or []
        byid = {r.get("id"): r for r in rows}
        out = []
        for q in reqs:
            r = byid.get(q["id"], {})
            stt = r.get("state")
            out.append({"name": q["name"], "state": stt,
                        "value": r.get("value"), "expect": q["expect"],
                        "as_expected": stt == q["expect"],
                        "detail": r.get("detail") or r.get("message")})
            if q["expect"] == "fail":
                if stt != "fail":
                    st.fail("negative control",
                            f"{q['name']}: expected fail, got {stt}")
                if q["id"] is not None:
                    d.call("remove_requirement", id=q["id"])
            print(f"   {stt!s:8s} {r.get('value')!s:>12.12s}  {q['name']}")
        data["requirements"] = out

    with st.step("removal in the car: segments, the TSAC and its mounts "
                 "lifted straight up past the frame (check_insertion)"):
        d.call("set_active_part", part="Accumulator in frame")
        lift = []
        ax = {"origin_mm": [0, 0, 0], "direction": [0, 0, 1]}
        for what in [f"seg{k}" for k in range(A.SECTIONS)] + ["shell",
                                                              "mounts"]:
            for key in FRAME_PARTS:
                if key == "removable":
                    continue        # they come off first (EV 5.3.1)
                r = d.call("check_insertion", a=o_car[what], b=o_car[key],
                           entry="positive", axis=ax, rotations=1)
                lift.append({"what": what, "past": FRAME_PARTS[key],
                             "pass": r.get("pass"),
                             "interfering_mm": r.get("interfering_mm"),
                             "from_mm": r.get("from_mm"),
                             "error": r.get("error")})
        data["lift_in_car"] = lift
        d.call("set_active_part", part="TSAC segment removal")
        rm = []
        for k in range(A.SECTIONS):
            r = d.call("check_insertion", a=o_rm[f"seg{k}"], b=o_rm["open"],
                       entry="positive", axis=ax, rotations=1)
            rm.append({"name": f"EV 5.3.3 segment {k + 1} lifts out of the "
                       "open TSAC", "state": "pass" if r.get("pass")
                       else "fail", "travel_mm": r.get("travel_mm"),
                       "interfering_mm": r.get("interfering_mm"),
                       "worst_depth_mm": r.get("worst_depth_mm")})
        data["segment_removal_ev_5_3_3"] = rm
        blocked = sorted({(x["what"], x["past"]) for x in lift
                          if not x["pass"]})
        print(f"   blocked: {blocked}")

    with st.step("clash sweeps; mounts and tabs against the frame"):
        for flat in ("TSAC structure (FEM)", "TSAC segment removal",
                     "TSAC open", "TSAC box (flat)"):
            d.call("set_active_part", part=flat)
            c2 = d.call("interference", mode="exact")
            data["clash_sweep_" + flat] = {k: c2.get(k) for k in
                                           ("clashes", "checked",
                                            "box_cleared", "unchecked")
                                           if k in c2}
            print(f"   {flat}: clashes {c2.get('clashes')}")
        d.call("set_active_part", part="Accumulator in frame")
        fx = []
        for what in ["mounts", "shell"] + [k for k in o_car
                                           if k.startswith("tab ")]:
            for key in FRAME_PARTS:
                r = d.call("interference", a=o_car[what], b=o_car[key],
                           mode="exact")
                fx.append({"what": what, "frame": FRAME_PARTS[key],
                           "state": r.get("state"),
                           "volume_mm3": r.get("volume_mm3"),
                           "distance_mm": r.get("distance")})
        data["mounts_vs_frame"] = fx
        bad = [(x["what"], x["frame"], x["volume_mm3"]) for x in fx
               if x["state"] == "clash"]
        print("   mounts/tabs/shell clashing the frame:", bad)

    with st.step("FEM: EV 5.5.8 at 40/40/20 g (assembly studies)"):
        studies = run_fem(d, data, ms, data["masses"], st)
        if any(x.get("state") == UNCHECKED for x in studies):
            rules[0] = dict(R.report("EV 5.5.8", None, None, "its study "
                                     "was not run (default mode)",
                                     by="stage_accumulator (app)"),
                            result=UNCHECKED)
        else:
            worst = max((s for s in studies if s.get("max_von_mises_mpa")),
                        key=_vm, default=None)
            tabs_ok = all(t["fos_welded_180"] >= 1.0
                          for t in data["tab_check"].values())
            ok = worst is not None and all("error" not in s for s in studies) \
                and min(s["fos_welded_structural"] for s in studies) >= 1.0 \
                and tabs_ok
            rules[0] = R.report("EV 5.5.8", ok, {
                "worst_case": worst and worst["case"],
                "max_von_mises_mpa": worst and _vm(worst),
                "structural_stress_max_mpa": max(
                    s["structural_stress_mpa"] for s in studies),
                "fos_welded_structural_min": min(
                    s["fos_welded_structural"] for s in studies),
                "frame_tabs_fos_min": min(t["fos_welded_180"] for t in
                                          data["tab_check"].values()),
                "cell_stress_pass": data["cell_stress_ev_5_5_14"]["pass"],
                "bracket_bearing_fos_min": min(
                    t["bearing_fos_155"] for t in
                    data["tab_check"].values()),
                # the design's own target (round 4): every one of the
                # three at 1.5 or more, not only the rule's 1.0
                "design_fos_target": 1.5,
                "design_target_met": min(
                    [s["fos_welded_structural"] for s in studies]
                    + [t["fos_welded_180"] for t in
                       data["tab_check"].values()]
                    + [t["bearing_fos_155"] for t in
                       data["tab_check"].values()]) >= 1.5},
                "app static assembly studies (GPU), 5052 welded yield 89.6 "
                "MPa, judged on the structural stress at 1 t from a peak "
                "that is one node on a re-entrant weld corner; the frame's "
                "steel tabs by hand (fs_accumulator.tab_stress, 180 MPa "
                "welded) at the bolt-group loads",
                by="stage_accumulator (app)")

    # --- the rules report -------------------------------------------------
    rq = {r["name"]: r for r in data["requirements"]}

    def req_pass(name):
        return rq[name]["state"] == "pass"
    pk = data["pack"]
    rules.append(R.report("EV 5.3.4", req_pass("EV 5.3.4 section voltage <= 120 V")
                          and req_pass("EV 5.3.4 section energy <= 6 MJ (EV 5.1.2)")
                          and req_pass("EV 5.3.4 section mass <= 12 kg"),
                          {"v": pk["section_v_max"],
                           "mj": pk["section_energy_mj_ev512"],
                           "kg": max(data["section_mass_kg"]),
                           "per_section": [{k: s[k] for k in (
                               "series", "v_max", "energy_mj_ev512")}
                               for s in pk["sections"]],
                           "negative_controls": [
                               rq["EV 5.3.4 a 29s section (negative "
                                  "control)"]["state"],
                               rq["EV 5.3.4 a 27s3p P50B section's energy "
                                  "(negative control)"]["state"]]},
                          "app expression requirements on the largest "
                          "section (24s)", by="stage_accumulator (app)"))
    t3153 = [r for n, r in rq.items() if n.startswith("T 3.15.3")]
    rules.append(R.report("T 3.15.3", all(r["state"] == "pass"
                                          for r in t3153),
                          {r["name"]: r["value"] for r in t3153},
                          "app clearance requirements, exact, against the "
                          "frame's members built in groups",
                          by="stage_accumulator (app)"))
    upper = g.find("Rear upper rail L")
    up_bot = min(q[2] for q in upper["points"]) - upper["od"] / 2.0
    rules.append(R.report("EV 5.5.1", A.Z_TOP <= up_bot and
                          req_pass("TSAC clear of the other frame members"),
                          {"tsac_top_mm": round(A.Z_TOP, 1),
                           "upper_member_bottom_mm": round(up_bot, 1),
                           "attached": f"{len(ms)} brackets"},
                          "inside the rear bay, under its upper member",
                          by="stage_accumulator"))
    rm = data["segment_removal_ev_5_3_3"]
    walls = {"cross wall": A.slot_fraction(A.COMP_Y, A.slot_rects(
        A.comp_y(0)[0])), "partition": A.slot_fraction(A.W_IN,
                                                        A.rear_slots()),
             "rear wall (the U's end)": A.slot_fraction(A.W_IN,
                                                        A.rear_slots()),
             "lid": len(A.FAN_Y) * math.pi / 4 * A.FAN_HOLE ** 2
             / ((A.X1 - A.X0) * 2 * A.YL)}
    data["extra_checks"] = {
        "EV 5.3.3": {"pass": all(r["state"] == "pass" for r in rm),
                     "rows": rm},
        "EV 5.5.11": {"pass": abs((A.Z_FLOOR + A.WALL_H) - A.Z_LID) < 1e-6,
                      "wall_top_mm": round(A.Z_FLOOR + A.WALL_H, 3),
                      "lid_underside_mm": round(A.Z_LID, 3),
                      "internal_walls": "central wall + 4 cross walls + "
                      "the partition, floor to lid"},
        "EV 5.5.14": data["cell_stress_ev_5_5_14"],
        "EV 5.5.18": {"pass": max(walls.values()) < 0.25,
                      "cutout_fraction": {k: round(v, 3)
                                          for k, v in walls.items()},
                      "note": "air slots, one per lane and layer; external "
                      "ones (the lid's fan inlets, the rear wall's outlets) "
                      "carry a guard / mesh and point up and rearward, "
                      "never at the driver (EV 5.5.19)"},
        "EV 5.5.17": {"pass": True, "how": "the AIRs and main fuse sit in "
                      "a 2 mm FR4 box (part '" + A.PARTS["airbox"] + "'): "
                      "solid insulation between them and the cells, so the "
                      "partition may be slotted for the air"},
        "EV 5.4.7": {"pass": len(A.plug_boxes()) == A.SECTIONS + 1,
                     "plugs": len(A.plug_boxes()),
                     "how": "one at each section's downstream end and one "
                     "at the pack end: both poles of every segment"},
        "EV 5.5.8 design mass": {
            "pass": data["mass"]["accumulator_kg"] <= FB.TSAC_KG,
            "accumulator_kg": data["mass"]["accumulator_kg"],
            "frame_case_kg": FB.TSAC_KG,
            "how": "the frame's EV 5.5.8 case (fs_frame_beam.TSAC_KG) "
            "carries at least the pack as built"},
        "T 10.1.4": {"pass": A.EDGE / A.HOLE >= 1.5,
                     "e_over_d": round(A.EDGE / A.HOLE, 2)},
        "EV 5.8.4": {"pass": (data["thermal"].get("hottest_no_derate_c")
                              or 99) < 60.0,
                     "hottest_cell_endurance_c": data["thermal"].get(
                         "hottest_no_derate_c"),
                     "limit_c": 60.0, "how": "fs_acc_thermal: the last row "
                     "at the end of endurance with the derate OFF"},
    }
    # EV 2.2 at the TSAC's outlet: the power map and the pack's peak
    # current (fs_spec.ev_2_2, no app)
    e22 = S.ev_2_2()
    data["ev_2_2"] = e22
    rules.append(R.report("EV 2.2.1", e22["power"]["pass"], {
        "peak_kw": e22["power"]["peak_kw"],
        **e22["power"]["by_event_kw"]}, e22["power"]["how"], by="fs_spec"))
    rules.append(R.report("EV 2.2.2", e22["current"]["pass"], {
        k: e22["current"][k] for k in ("peak_a", "at_peak_power_v_min_a",
                                       "v_min", "ams_limit_a")},
        e22["current"]["how"], by="fs_spec"))
    data["rules"] = rules
    data["rules_summary"] = {r["id"]: r["result"] for r in rules}
    data["tab_folders"] = FF.file_tabs(d)
    st.verify(recompute=False)
    with st.step("the rules as requirements (reported)"):
        app = R.as_app(d)
        # EV 5.3.4 and T 3.15.3 are the app's requirements above, which
        # carry their rules: the lines here only summarise them
        R.publish(app, R.lines(data, "stage_accumulator",
                               restated=("EV 5.3.4", "T 3.15.3")),
                  lambda ln: {"documents": ["Accumulator in frame"] + (
                      ["TSAC structure (FEM)"] if ln["id"].startswith(
                          "EV 5.5.8") else [])}, "accumulator")
        data["rule_requirements"] = R.record(app)
    if isinstance(st, _StandaloneCtx):
        save_p = args.save or os.path.join(out_dir, "accumulator.lob")
        d.call("save_project", path=save_p)
        data["project"] = (os.path.relpath(save_p, ROOT)
                           if os.path.abspath(save_p).startswith(
                               ROOT + os.sep) else save_p)
        with open(os.path.join(out_dir, "accumulator.json"), "w") as fh:
            json.dump({"stage": "accumulator", "data": data,
                       "steps": data["steps"], "failures": st.failures},
                      fh, indent=2, default=_jsonable)
    else:
        data.update(S.plain_json(data))


if __name__ == "__main__":
    main()
