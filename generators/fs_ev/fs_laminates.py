# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's CFRP as its plies: the materials a layup states, the layups
of the wings, the endplates, the pylons and the undertray's sandwich, and
what each weighs a square metre. The shell studies (stage_aero) state
them as `layup`s (docs/simulation/README.md#laminates); the car
(fs_car.weigh_laid_up) weighs the laminated parts by them, as the app's BOM weighs
a part its simulation lays up (docs/simulation/README.md#laid-up-mass).
"""

# A 200 g/m^2 3K 2x2 twill T300-class carbon / epoxy prepreg, cured ply
# 0.22-0.25 mm: a woven ply is balanced, so E1 = E2. The values are a
# typical datasheet's for the class (HexPly 8552 / AS4 3K plain-weave
# fabric and the like), not a fetched sheet: ESTIMATES, stated.
TWILL = {"e1_gpa": 56.0, "e2_gpa": 56.0, "g12_gpa": 4.2, "nu12": 0.05,
         "g13_gpa": 3.5, "g23_gpa": 3.5, "density_kg_m3": 1500.0,
         "xt_mpa": 600.0, "xc_mpa": 570.0, "yt_mpa": 600.0,
         "yc_mpa": 570.0, "s12_mpa": 90.0}
TWILL_SOURCE = ("200 g/m^2 3K 2x2 twill T300-class/epoxy prepreg, a "
                "typical datasheet's values (ESTIMATE)")

# Hexcel HexWeb HRH-10-1/8-3.0 (Nomex, 3.2 mm cell, 48 kg/m^3): plate
# shear L 41 MPa / 1.21 MPa, W 24 MPa / 0.69 MPa, stabilised compression
# modulus 138 MPa (Hexcel's HRH-10 data sheet, the 3.0 pcf row). Its
# in-plane moduli are a honeycomb's: next to nothing.
NOMEX = {"e1_gpa": 0.001, "e2_gpa": 0.001, "g12_gpa": 0.0005,
         "nu12": 0.3, "g13_gpa": 0.041, "g23_gpa": 0.024,
         "density_kg_m3": 48.0, "tau_l_mpa": 1.21, "tau_w_mpa": 0.69,
         "e3_gpa": 0.138}
NOMEX_SOURCE = "Hexcel HexWeb HRH-10-1/8-3.0 data sheet (3.0 pcf)"

# 4130 normalised, isotropic, as one "ply": the rear wing's stays in its
# shell model (aero_studies.BRACE_STRIP)
STEEL_4130 = {"e1_gpa": 205.0, "e2_gpa": 205.0, "g12_gpa": 80.0,
              "nu12": 0.29, "g13_gpa": 80.0, "g23_gpa": 80.0,
              "density_kg_m3": 7850.0}

PLY_T = 0.225      # the wings' skins: four plies to 0.9 mm (fs_aero.SKIN)


def _sym(angles):
    """A symmetric stack from its lower half (bottom to the middle)."""
    return list(angles) + list(reversed(angles))


def monolithic(total_mm, ref, ply_t=0.25):
    """A quasi-isotropic twill laminate of `total_mm`: plies alternating
    0 and 45 (a woven 0 is 0/90, a 45 is +-45), symmetric, as many as
    `ply_t` gives (the last ply's thickness evens it out)."""
    n = max(2, int(round(total_mm / ply_t)))
    half = [0.0 if k % 2 == 0 else 45.0 for k in range(n // 2)]
    ang = _sym(half) if n % 2 == 0 else half + [0.0] + list(reversed(half))
    return {"reference_direction": list(map(float, ref)),
            "materials": {"twill": dict(TWILL)},
            "plies": [{"material": "twill", "thickness_mm": total_mm / n,
                       "angle_deg": a} for a in ang]}


def sandwich(total_mm, face_mm, ref, face_ply_t=0.3):
    """Two twill faces of `face_mm` on a Nomex core filling the rest, the
    core's ribbon (L) along `ref`."""
    nf = max(1, int(round(face_mm / face_ply_t)))
    face = [0.0 if k % 2 == 0 else 45.0 for k in range(nf)]
    plies = [{"material": "twill", "thickness_mm": face_mm / nf,
              "angle_deg": a} for a in face]
    plies.append({"material": "nomex", "thickness_mm": total_mm - 2 * face_mm,
                  "angle_deg": 0.0, "core": True})
    plies += [{"material": "twill", "thickness_mm": face_mm / nf,
               "angle_deg": a} for a in reversed(face)]
    return {"reference_direction": list(map(float, ref)),
            "materials": {"twill": dict(TWILL), "nomex": dict(NOMEX)},
            "plies": plies}


def kg_m2(layup):
    """The layup's mass a square metre (its plies' density x thickness)."""
    m = layup["materials"]
    return sum(m[p["material"]]["density_kg_m3"] * p["thickness_mm"]
               for p in layup["plies"]) * 1e-3


def thickness(layup):
    return sum(p["thickness_mm"] for p in layup["plies"])


def isotropic(total_mm, ref, mat):
    """One isotropic layer (a steel strip as a shell region)."""
    return {"reference_direction": list(map(float, ref)),
            "materials": {"iso": dict(mat)},
            "plies": [{"material": "iso", "thickness_mm": float(total_mm),
                       "angle_deg": 0.0}]}
