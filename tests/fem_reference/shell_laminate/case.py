# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A [0/90/90/0] cross-ply square plate as a laminated shell under a uniform
pressure: 100 x 100 x 1 mm, its top face the shell with a four-ply layup of
Reddy's material (E1/E2 = 25, G12 = G13 = 0.5 E2, G23 = 0.2 E2, nu12 =
0.25; E2 = 10 GPa), simply supported on every rim. The deflection at its
middle, and the bottom 0-degree ply's fibre stress and Tsai-Wu index there,
against the Navier series of first-order shear deformation theory."""

import math

import common as c

A, H, Q = 100.0, 1.0, 0.01
E2 = 10000.0
PLY = {"e1": 25 * E2, "e2": E2, "g12": 0.5 * E2, "g13": 0.5 * E2,
       "g23": 0.2 * E2, "nu12": 0.25}
# Strengths for the index (a carbon-epoxy's order: Xt, Xc, Yt, Yc, S).
STRENGTH = {"xt": 1500.0, "xc": 1200.0, "yt": 50.0, "yc": 250.0, "s12": 70.0}
ANGLES = [0.0, 90.0, 90.0, 0.0]


def q_ply(angle):
    """The ply's plane-stress stiffness turned by `angle` (degrees)."""
    e1, e2, g12, nu12 = PLY["e1"], PLY["e2"], PLY["g12"], PLY["nu12"]
    nu21 = nu12 * e2 / e1
    d = 1 - nu12 * nu21
    q11, q22, q12, q66 = e1 / d, e2 / d, nu12 * e2 / d, g12
    if angle % 180 == 0:
        return q11, q12, q22, q66
    return q22, q12, q11, q66  # 90 degrees


def abd():
    D = [0.0] * 4  # D11 D12 D22 D66
    S55 = S44 = 0.0
    z0 = -H / 2
    for a in ANGLES:
        z1 = z0 + H / 4
        q = q_ply(a)
        for i in range(4):
            D[i] += q[i] * (z1 ** 3 - z0 ** 3) / 3
        g13, g23 = (PLY["g13"], PLY["g23"]) if a == 0 else (PLY["g23"],
                                                          PLY["g13"])
        S55 += 5 / 6 * g13 * (z1 - z0)
        S44 += 5 / 6 * g23 * (z1 - z0)
        z0 = z1
    return D, S55, S44


def solve3(K, F):
    """Cramer's rule on a 3 x 3."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(K)
    out = []
    for k in range(3):
        m = [row[:] for row in K]
        for i in range(3):
            m[i][k] = F[i]
        out.append(det(m) / d)
    return out


def navier():
    """w, and the curvatures, at the middle (Reddy, ch. 6): SS-1."""
    (D11, D12, D22, D66), S55, S44 = abd()
    w = kx = ky = 0.0
    for m in range(1, 200, 2):
        for n in range(1, 200, 2):
            al, be = m * math.pi / A, n * math.pi / A
            K = [[S55 * al * al + S44 * be * be, S55 * al, S44 * be],
                 [S55 * al, D11 * al * al + D66 * be * be + S55,
                  (D12 + D66) * al * be],
                 [S44 * be, (D12 + D66) * al * be,
                  D66 * al * al + D22 * be * be + S44]]
            W, X, Y = solve3(K, [16 * Q / (math.pi ** 2 * m * n), 0, 0])
            s = math.sin(m * math.pi / 2) * math.sin(n * math.pi / 2)
            w += W * s
            kx += -al * X * s
            ky += -be * Y * s
    return w, kx, ky


def tsai_wu(s1, s2, t12):
    xt, xc, yt, yc, s = (STRENGTH[k] for k in ("xt", "xc", "yt", "yc", "s12"))
    F1, F2 = 1 / xt - 1 / xc, 1 / yt - 1 / yc
    F11, F22, F66 = 1 / (xt * xc), 1 / (yt * yc), 1 / s ** 2
    F12 = -0.5 * math.sqrt(F11 * F22)
    a = F11 * s1 ** 2 + F22 * s2 ** 2 + F66 * t12 ** 2 + 2 * F12 * s1 * s2
    b = F1 * s1 + F2 * s2
    return 2 * a / (-b + math.sqrt(b * b + 4 * a))


def reference():
    w, kx, ky = navier()
    q11, q12, q22, _ = q_ply(0)
    z = -H / 2  # the bottom; the series' w is along the load (-z)
    s1 = -(q11 * z * kx + q12 * z * ky)
    s2 = -(q12 * z * kx + q22 * z * ky)
    return {"w": w, "sigma1": s1, "tsai_wu": tsai_wu(s1, s2, 0.0)}


def run(d, solver):
    part = c.Part(d, c.box(d, (0, 0, 0), (A, A, H), "Plate"), "carbon_fibre")
    top = part.flat(2, H)
    rims = [part.flat(0, 0.0), part.flat(0, A), part.flat(1, 0.0),
            part.flat(1, A)]
    mat = {"e1_gpa": PLY["e1"] / 1000, "e2_gpa": PLY["e2"] / 1000,
           "g12_gpa": PLY["g12"] / 1000, "g13_gpa": PLY["g13"] / 1000,
           "g23_gpa": PLY["g23"] / 1000, "nu12": PLY["nu12"],
           "density_kg_m3": 1600.0}
    mat.update({k + "_mpa": v for k, v in STRENGTH.items()})
    layup = {"reference_direction": [1, 0, 0], "materials": {"ud": mat},
             "plies": [{"material": "ud", "thickness_mm": H / 4,
                        "angle_deg": a} for a in ANGLES]}
    sid = c.study(d, "laminate", solver=solver, mesh_size=4.0)
    d.call("set_sim_geometry", shells=[{"faces": [top], "layup": layup}])
    for k, rim in enumerate(rims):
        hold = ["z"] + (["x"] if k == 0 else []) + (["y"] if k == 2 else [])
        c.load(d, sid, "held", rim, hold=hold)
    c.load(d, sid, "pressure", top, magnitude=Q)
    r = c.solve(d, sid)
    w = -c.sample(d, sid, (A / 2, A / 2, H))["displacement_mm"][2]
    res = d.call("study_results", id=sid)
    body = res["bodies"][0]
    bottom = body["shell"]["laminates"][0]["plies"][0]
    return {"w_middle": w, "sigma1_bottom_ply": bottom["sigma1_mpa"]["max"],
            "tsai_wu_bottom_ply": bottom["failure"]["tsai_wu"],
            "_nodes": r.get("nodes")}


if __name__ == "__main__":
    print(reference())
