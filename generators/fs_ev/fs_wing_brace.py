# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The wings held sideways: the rear wing's crossed stays and the lateral
load case both wings are checked under (the aero stage's studies).

**Why.** The rear wing stands on two 8 mm CFRP pylons (fs_aero.PYLON) in
the car's lengthwise plane, 260 mm apart, nothing across them: stiff fore
and aft and vertically, they bend about their weak axis sideways. With the
main element fused across their tops they rack as a portal frame: the
aero stage's lateral study of the unbraced wing (stage_aero, `--unbraced`
in the dev loop) reads 1.25 mm under the case below, 108 N/mm, a first
sideways mode of ~24 Hz by Rayleigh -- in the band of the car's wheel hop
and body modes, the requirement's 25 Hz just missed.

**The fix**: two stays crossed between the pylons (an X in rear view),
each a 4130 tube on two SKF SAKAC 6 M rod ends pinned in machined 6061
clevises bolted through the pylons: from one pylon's upper inner face to
the other's lower one. With the main element above and the frame's rear
top cross below, the pylons are then a braced frame; a stay's axial
stiffness E A / L ~17 kN/mm puts ~5.7 kN/mm sideways through each
(sin^2 of its 37 deg from vertical). The stays sit 40 mm apart in x so
they pass each other.

**The lateral case** (`lateral_load`): the wing's mass at 2.4 g (the
car's 1.6 g cornering, fs_frame_beam's design case, with a kerb's 1.5
dynamic factor) plus its endplates' side force at 25 m/s and 15 deg of
yaw (a flat plate's low-aspect-ratio lift slope, pi AR / 2, on the
endplates' area; one and a half plates, the downstream one shielded),
applied at the wing's centre of mass. Requirements: deflection <= 5 mm
(fs_aero.MARGIN: what every T 8.2 limit is met with, so the loaded wing
stays inside the box), the pylons' and stays' factor >= 2, the first
lateral mode >= 25 Hz (over the wheel hop's ~15-20 Hz). The front wing
gets the same case.
"""
import math

import numpy as np

import fs_aero as A

G = 9.81
LAT_G = 1.6 * 1.5                 # cornering x a kerb's dynamic factor
YAW_DEG = 15.0
V_MS = 25.0
RHO = 1.2
DEFL_MAX_MM = A.MARGIN            # 5 mm
MODE_MIN_HZ = 25.0
FOS_MIN = 2.0

STAY_TUBE = (12.7, 0.89)          # 4130, 1/2 x 0.035 in
STAY_X = (1620.0, 1660.0)         # the two stays' planes
Z_UP, Z_LO = 660.0, 415.0         # the clevises' pins on the pylons
#                                   (the lower ones' bases clear of the
#                                   pylons' frame clevises' ears, z <=
#                                   380.5: at 405 the front stay's met the
#                                   ears on the rear top cross, which the
#                                   dynamics round's frame moved back to
#                                   x 1592)
EYE_IN = 18.0                     # the pin's axis inboard of the pylon's
#                                   inner face
ROD = {"name": "SKF SAKAC 6 M", "eye_r": 10.0, "ball_r": 5.0, "B": 6.0,
       "C": 6.75, "shank_l": 22.0, "shank_r": 3.0, "mass_g": 20.0}
CLEVIS = {"base": (30.0, 60.0, 4.0), "ear_t": 3.0, "ear_r": 11.0,
          "gap": 0.5, "bolt_dz": 22.0}


def pylon_faces():
    """The rear pylons' inner faces |y|."""
    y0, _ = A.rear_wing()["pylon_y"]
    return y0


def stays():
    """Each stay: its plane x, the pylon side of its upper end (+1 left),
    and its two pins' centres (upper, lower)."""
    yf = pylon_faces()
    ye = yf - CLEVIS["base"][2] - EYE_IN
    out = []
    for k, (x, s) in enumerate(zip(STAY_X, (1.0, -1.0))):
        up = np.array([x, s * ye, Z_UP])
        lo = np.array([x, -s * ye, Z_LO])
        out.append({"name": f"Rear wing stay {'AB'[k]}", "x": x, "s": s,
                    "up": up, "lo": lo})
    return out


def stay_geometry(st):
    """The tube's ends (where the rod ends' shanks enter its inserts) and
    its direction."""
    a, b = st["up"], st["lo"]
    u = (b - a) / np.linalg.norm(b - a)
    r = ROD["eye_r"] + ROD["shank_l"]
    return a + u * r, b - u * r, u


def design():
    """The parts as fs_systems-style data (stage_systems.build_part makes
    them): the stays, their rod ends, the clevises; the bolts (each
    (head, out, size, grip, std, length)); the holes through the pylons
    (in the rear wing's frame: the car's)."""
    import fs_shapes as SH
    out = {"parts": {}, "bolts": [], "holes": [], "joints": []}

    def part(name, mat, src, mass_g=None, drawing=False):
        out["parts"][name] = {"name": name, "material": mat, "source": src,
                              "mirror": False, "mass_g": mass_g,
                              "sheet": None, "drawing": drawing,
                              "print": None, "bodies": [], "group": "aero",
                              "occurrences": None}
        return out["parts"][name]
    ST = part("Rear wing stays", "steel",
              {"source": "made", "process": "weldment", "_note": "4130 "
               "tube 1/2 x 0.035 in, an M6 threaded insert welded in each "
               "end (LH / RH: the length set by turning it); drawing"},
              drawing=True)
    RE = part("Rear wing stay rod ends (SKF SAKAC 6 M)", "steel",
              {"source": "bought", "vendor": "SKF", "part_number":
               "SAKAC 6 M (male, maintenance-free), two RH and two LH",
               "catalogue_mass_g": 4 * ROD["mass_g"], "_note": "the eye, "
               "its ball and the M6 shank (SKF's drawing, rounded); the "
               "mass ESTIMATED", "_verified": False},
              mass_g=4 * ROD["mass_g"])
    CV = part("Rear wing stay clevises", "aluminum_6061_t6",
              {"source": "made", "process": "machined", "_note": "6061-T6, "
               "a base and two ears, bolted through the pylon; drawing"},
              drawing=True)
    t_od, t_w = STAY_TUBE
    yf = pylon_faces()
    bw, bh, bt = CLEVIS["base"]
    et, er, gap = CLEVIS["ear_t"], CLEVIS["ear_r"], CLEVIS["gap"]
    half = ROD["C"] / 2.0 + gap        # the eye's face to the ear
    for st in stays():
        a, b, u = stay_geometry(st)
        ST["bodies"].append({"k": "pipe", "name": st["name"],
                             "pts": [list(map(float, a)),
                                     list(map(float, b))],
                             "od": t_od, "wall": t_w, "rb": 10.0,
                             "look": SH.STEEL})
        for nm, p_, q_ in (("upper", a, -u), ("lower", b, u)):
            ST["bodies"].append(SH.rev(f"{st['name']} {nm} insert",
                                       p_ - q_ * 0.0, -q_,
                                       [(0.0, 0.0), (t_od / 2 - t_w, 0.0),
                                        (t_od / 2 - t_w, 14.0),
                                        (0.0, 14.0)], look=SH.STEEL))
        for end, pin, dirn in (("upper", st["up"], u), ("lower", st["lo"],
                                                       -u)):
            # the rod end: its eye about the pin (along x) and the shank
            # along the stay into the insert
            x_ = np.array([1.0, 0.0, 0.0])
            RE["bodies"].append(SH.rev(
                f"{st['name']} {end} eye", pin - x_ * ROD["C"] / 2, x_,
                [(ROD["ball_r"] + 1.0, 0.0), (ROD["eye_r"], 0.0, 1.0),
                 (ROD["eye_r"], ROD["C"], 1.0), (ROD["ball_r"] + 1.0,
                                                  ROD["C"])],
                look=SH.STEEL))
            RE["bodies"].append(SH.rev(
                f"{st['name']} {end} ball", pin - x_ * ROD["B"] / 2, x_,
                [(3.0, 0.0), (ROD["ball_r"] + 1.0, 0.0),
                 (ROD["ball_r"] + 1.0, ROD["B"]), (3.0, ROD["B"])],
                look=SH.ZINC))
            RE["bodies"].append(SH.rev(
                f"{st['name']} {end} shank", pin + dirn * (ROD["eye_r"]
                                                        - 1.0), dirn,
                [(0.0, 0.0), (ROD["shank_r"] + 0.4, 0.0),
                 (ROD["shank_r"] + 0.4, 6.0), (ROD["shank_r"], 7.0),
                 (ROD["shank_r"], ROD["shank_l"] + 1.0),
                 (0.0, ROD["shank_l"] + 1.0)], look=SH.ZINC))
        for end, pin in (("upper", st["up"]), ("lower", st["lo"])):
            sy = 1.0 if pin[1] > 0 else -1.0     # which pylon
            face = sy * yf                       # its inner face
            n_in = -sy                           # inboard
            o = np.array([pin[0] - bw / 2, face, pin[2] - bh / 2])
            # the base on the pylon's inner face (u = x, v = z: n = -y;
            # built from its far face toward the pylon for the left one)
            if sy > 0:
                base = SH.rplate(f"{st['name']} {end} base",
                                 o + np.array([0.0, 0.0, 0.0]),
                                 (1, 0, 0), (0, 0, 1),
                                 [(0, 0), (bw, 0), (bw, bh), (0, bh)], bt,
                                 4.0, holes=[(bw / 2, bh / 2 + dz, 6.6)
                                             for dz in (-CLEVIS["bolt_dz"],
                                                        CLEVIS["bolt_dz"])])
            else:
                base = SH.rplate(f"{st['name']} {end} base",
                                 o + np.array([0.0, bt, 0.0]),
                                 (1, 0, 0), (0, 0, 1),
                                 [(0, 0), (bw, 0), (bw, bh), (0, bh)], bt,
                                 4.0, holes=[(bw / 2, bh / 2 + dz, 6.6)
                                             for dz in (-CLEVIS["bolt_dz"],
                                                        CLEVIS["bolt_dz"])])
            CV["bodies"].append(base)
            yb = face + n_in * bt                # the base's inner face
            for sx in (-1.0, 1.0):
                x0 = pin[0] + sx * half if sx > 0 else \
                    pin[0] - half - et
                # the ear: a plate in the yz plane (u = y, v = z, n = x),
                # from the base to round the pin
                y0, y1 = sorted((yb, pin[1] + n_in * er))
                ear = [(y0, pin[2] - er), (y1, pin[2] - er),
                       (y1, pin[2] + er), (y0, pin[2] + er)]
                # rounded round the pin (its far end, inboard)
                rr = [er - 0.5, 0.0, 0.0, er - 0.5] if sy > 0 else \
                    [0.0, er - 0.5, er - 0.5, 0.0]
                CV["bodies"].append(SH.rplate(
                    f"{st['name']} {end} ear {sx:+.0f}",
                    (x0, 0.0, 0.0), (0, 1, 0), (0, 0, 1), ear, et, rr,
                    holes=[(pin[1], pin[2], 6.6)]))
            # two M6 through the base and the pylon, nuts outboard; the pin
            # bolt through the ears and the eye
            for dz in (-CLEVIS["bolt_dz"], CLEVIS["bolt_dz"]):
                h = np.array([pin[0], yb, pin[2] + dz])
                out["bolts"].append((h, np.array([0.0, n_in, 0.0]), "M6",
                                     bt + A.rear_wing()["pylon_t"], "iso4762", None))
                out["holes"].append((np.array([pin[0], face, pin[2] + dz]),
                                     np.array([0.0, -n_in, 0.0]), 6.6,
                                     -1.0, A.rear_wing()["pylon_t"] + 1.0))
            out["bolts"].append((pin + np.array([-half - et, 0.0, 0.0]),
                                 np.array([-1.0, 0.0, 0.0]), "M6",
                                 2 * (half + et), "iso4762", None))
    return out


# --- the lateral load case ---------------------------------------------------
def endplate_area_m2(dw):
    """One endplate's side area (its outline, m^2) and height (mm)."""
    ep = dw["endplate"]
    a = 0.0
    for (x0, z0), (x1, z1) in zip(ep, ep[1:] + ep[:1]):
        a += x0 * z1 - x1 * z0
    zs = [z for _, z in ep]
    return abs(a) / 2.0 * 1e-6, max(zs) - min(zs)


def lateral_load(dw, wing_kg):
    """The case's force (N) and how it was made."""
    S, h = endplate_area_m2(dw)
    ar = (h * 1e-3) ** 2 / S
    cla = math.pi * ar / 2.0           # per rad, slender low-AR plate
    q = 0.5 * RHO * V_MS ** 2
    cy = cla * math.radians(YAW_DEG)
    f_aero = q * 1.5 * S * cy
    f_inertia = wing_kg * LAT_G * G
    return {"force_n": round(f_inertia + f_aero, 1),
            "inertia_n": round(f_inertia, 1), "aero_n": round(f_aero, 1),
            "wing_kg": round(wing_kg, 3), "endplate_m2": round(S, 4),
            "endplate_ar": round(ar, 3), "cl_alpha_per_rad": round(cla, 3),
            "how": f"{LAT_G:.1f} g on the wing's mass (1.6 g x 1.5 for a "
            f"kerb) + its endplates at {V_MS:.0f} m/s and {YAW_DEG:.0f} deg "
            "of yaw: q x 1.5 plates x S x (pi AR / 2) x yaw"}


def stay_hand_check(force_n):
    """The stays by hand: the lateral force all on one stay (the other
    slack), its axial force, Euler buckling pinned-pinned and yield."""
    st = stays()[0]
    L = float(np.linalg.norm(st["up"] - st["lo"]))
    d = st["lo"] - st["up"]
    sin_ = abs(d[1]) / L
    F = force_n / sin_
    od, w = STAY_TUBE
    I_ = math.pi / 64 * (od ** 4 - (od - 2 * w) ** 4)
    A_ = math.pi / 4 * (od ** 2 - (od - 2 * w) ** 2)
    E, sy = 205000.0, 460.0            # 4130 normalised (yield 460 MPa)
    Pcr = math.pi ** 2 * E * I_ / L ** 2
    F = float(F)
    L = float(L)
    return {"length_mm": round(L, 1), "axial_n": round(F, 1),
            "buckling_n": round(Pcr, 0), "buckling_factor": round(Pcr / F, 1),
            "stress_mpa": round(F / A_, 1), "yield_factor":
            round(sy / (F / A_), 1),
            "rod_end_static_n": 10200.0, "rod_end_factor":
            round(10200.0 / F, 1),
            "how": "the whole lateral force on one stay (the other slack): "
            "F / sin of its angle to the vertical; Euler pinned-pinned; "
            "4130's 460 MPa; an M6 rod end's ~10 kN static rating (the "
            "class: an ESTIMATE, SKF's own row not read)"}


def pylon_hand_check(wing_kg, downforce_25_n, v_top=33.0):
    """A rear pylon in compression by hand (the shell study is linear: it
    does not buckle): each pylon carries half of twice the hand estimate's
    downforce at the car's top speed (the estimate is good to a factor of
    two either way) plus the wing's mass at 2.5 g, as a column about its
    weak axis between the stays' pins (the stays and the main element
    brace the pair against sway), Euler pinned-pinned. E: the 0/45 twill
    laminate's in-plane modulus, half its plies at the twill's 56 GPa and
    half at 45 deg (~15 GPa): ~35 GPa, an ESTIMATE."""
    w = A.rear_wing()
    t = w["pylon_t"]
    dw = A.design()["Rear wing"]
    poly = np.asarray(dw["pylon"], float)
    # the pylon's least chord between the pins: its outline's x-span at
    # each height, front edge to rear edge
    zs = np.linspace(Z_LO, Z_UP, 11)
    chord = []
    for z in zs:
        xs = []
        for i in range(len(poly)):
            (x0, z0), (x1, z1) = poly[i], poly[(i + 1) % len(poly)]
            if (z0 - z) * (z1 - z) <= 0 and z0 != z1:
                xs.append(x0 + (x1 - x0) * (z - z0) / (z1 - z0))
        if len(xs) >= 2:
            chord.append(max(xs) - min(xs))
    b = float(min(chord))
    L = Z_UP - Z_LO
    E = 35000.0
    I_ = b * t ** 3 / 12.0
    Pcr = math.pi ** 2 * E * I_ / L ** 2
    down = downforce_25_n * (v_top / 25.0) ** 2
    P = (2.0 * down + 2.5 * 9.81 * wing_kg) / 2.0
    return {"pylon_mm": t, "least_chord_mm": round(b, 1),
            "span_between_pins_mm": L, "load_n": round(P, 1),
            "buckling_n": round(Pcr, 0), "buckling_factor": round(Pcr / P, 1),
            "compression_mpa": round(P / (b * t), 2),
            "how": "half of 2 x the hand downforce at %.0f m/s plus the "
            "wing at 2.5 g on each pylon; Euler pinned-pinned over the "
            "stays' pins about the plate's weak axis, E ~35 GPa (the 0/45 "
            "twill: an ESTIMATE)" % v_top}
