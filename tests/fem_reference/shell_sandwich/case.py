# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A sandwich beam under a uniform pressure: 300 x 20 x 11 mm, its top face
the shell with a layup of two 0.5 mm faces (E 60 GPa) on a 10 mm honeycomb
core (G 30 MPa, its ribbon along the span, shear strengths 1.2 MPa along it
and 0.8 across, flatwise modulus 100 MPa), simply supported at its ends.
The core's shear index at the supports (Allen: the shear force over the
lever between the faces' centroids) and the top face's wrinkling index at
mid-span (Hoff and Mautner), against the beam's statics.

8 mm elements. A support on a rim face holds the rim's own row of nodes,
so the case reads the same on finer meshes: at 3 mm (3043 nodes) the
core's index is -0.64 % and the face's -0.01 %."""

import math

import common as c

L, B, TF, CORE = 300.0, 20.0, 0.5, 10.0
EF, GC, EC = 60000.0, 30.0, 100.0
TAU_L, TAU_W = 1.2, 0.8
Q = 0.01


def bending_stiffness():
    """D per width: the faces about the middle (the core's 1 MPa is noise,
    kept as the solver keeps it)."""
    h = CORE / 2
    faces = EF * 2 * ((h + TF) ** 3 - h ** 3) / 3
    core = 1.0 * 2 * h ** 3 / 3
    return faces + core


def reference():
    d = CORE + TF  # the faces' centroids apart
    shear = (Q * L / 2) / d  # at the supports, MPa
    moment = Q * L * L / 8  # at mid-span, N mm per mm
    face = EF * moment / bending_stiffness() * (CORE / 2 + TF)
    critical = 0.5 * (EF * EC * GC) ** (1 / 3)
    return {"core_shear_index": shear / TAU_L,
            "wrinkling_index": face / critical}


def run(d, solver):
    part = c.Part(d, c.box(d, (0, 0, 0), (L, B, CORE + 2 * TF), "Panel"),
                  "carbon_fibre")
    top = part.flat(2, CORE + 2 * TF)
    ends = [part.flat(0, 0.0), part.flat(0, L)]
    side = part.flat(1, 0.0)
    face = {"e1_gpa": EF / 1000, "e2_gpa": EF / 1000, "g12_gpa": EF / 2000,
            "g13_gpa": EF / 2000, "g23_gpa": EF / 2000, "nu12": 0.0,
            "density_kg_m3": 1600.0}
    core = {"e1_gpa": 0.001, "e2_gpa": 0.001, "g12_gpa": 0.0005,
            "g13_gpa": GC / 1000, "g23_gpa": GC / 1000, "nu12": 0.0,
            "density_kg_m3": 50.0, "tau_l_mpa": TAU_L, "tau_w_mpa": TAU_W,
            "e3_gpa": EC / 1000}
    layup = {"reference_direction": [1, 0, 0],
             "materials": {"face": face, "core": core},
             "plies": [{"material": "face", "thickness_mm": TF,
                        "angle_deg": 0},
                       {"material": "core", "thickness_mm": CORE,
                        "angle_deg": 0, "core": True},
                       {"material": "face", "thickness_mm": TF,
                        "angle_deg": 0}]}
    sid = c.study(d, "sandwich", solver=solver, mesh_size=8.0)
    d.call("set_sim_geometry", shells=[{"faces": [top], "layup": layup}])
    c.load(d, sid, "held", ends[0], hold=["z", "x"])
    c.load(d, sid, "held", ends[1], hold=["z"])
    c.load(d, sid, "held", side, hold=["y"])
    c.load(d, sid, "pressure", top, magnitude=Q)
    r = c.solve(d, sid)
    res = d.call("study_results", id=sid)
    lam = res["bodies"][0]["shell"]["laminates"][0]
    # What fails first names its criterion and place
    # (docs/simulation/README.md#where-a-factor-of-safety-is-read): the
    # core's own peak, and the study's top level carries it with its body.
    gov = lam["governing"]
    where = {"core_shear": lam["core"].get("shear_index_at_mm"),
             "face_wrinkling": lam["core"]["wrinkling"].get("at_mm")}
    assert gov["kind"] in where and gov["criterion"] == gov["kind"], gov
    assert gov["at_mm"] == where[gov["kind"]], (gov, lam["core"])
    top = res["laminate_governing"]
    assert top["body"] == res["bodies"][0]["body"] and \
        top["index"] == gov["index"] and top["at_mm"] == gov["at_mm"], top
    return {"core_shear_index": lam["core"]["shear_index"],
            "wrinkling_index": lam["core"]["wrinkling"]["index"],
            "_nodes": r.get("nodes"), "_core": lam["core"]}


if __name__ == "__main__":
    print(reference())
