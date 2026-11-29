# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The suspension as assemblies in the app, and its kinematics read back.

One assembly per axle (`susp_front`, `susp_rear`): a fixed `chassis` part
standing in for the frame's pickups (fs_frame.py routes real nodes to the
same points), and per side the lower and upper wishbones, the upright (a
stand-in carrying the ball joints, the tie-rod/toe-link point and the
spindle; fs_corner.py builds the real one), the wheel and tire envelope,
the tie rod (front, to a rack on a slider) or toe link (rear, to the
chassis), the pushrod, the rocker, the damper as two bodies on a slider,
the ARB drop link and the ARB's arm. Every part is modelled at its static
place in the CAR frame (fs_spec) and placed at identity, so a sample's pose
maps a part's points straight to where they went.

Kinematic DOFs and how a study drives them:
  - heave: the left LCA's revolute, the right LCA following through a
    `linear` relation (mirror: ratio -1);
  - roll: the same driver, the right LCA through a second relation of
    ratio +1 (left up, right down);
  - steer (front): the rack's slider.
Configurations pick which relation is live (the other suppressed) and hold
the DOF a study does not drive: the rack at 0 for heave/roll, the LCA at
droop / static / bump for the three steer studies.

What the app returns per sample (`include_poses`) is turned into camber,
toe, roll centre, motion ratio, ARB twist and the anti numbers HERE
(fs_hardpoints' definitions, the same code path) and compared with the
python solution at the same wheel travel: the app is the check.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import fs_hardpoints as H  # noqa: E402
import fs_spec as S  # noqa: E402
from fs_corner import WHEEL_CENTRE_U  # noqa: E402

# --- bought parts, as datasheet envelopes ----------------------------------
# Spherical plain bearing in each wishbone's outer end (the ball joint):
# SKF GE 12 C class (d 12, D 22, B 10, C 7; SKF catalogue). The housing
# around it is the bearing OD + 2 x 3 mm wall.
BJ = {"d": 12.0, "D": 22.0, "B": 10.0, "housing_wall": 3.0}
# Rod ends on tie rods, toe links, pushrods, drop links: SKF SIKAC 8 M class
# (d 8, ball dk 15.9, head ~24 OD, B 12; SKF catalogue). Envelope only.
ROD_END = {"d": 8.0, "head_D": 24.0, "B": 12.0}
# Tubes: 4130 chromoly, the FS norm for wishbones and pushrods.
WISHBONE_TUBE = (15.88, 0.89)     # 5/8" x 0.035" (tube stock tables)
PUSHROD_TUBE = (15.88, 1.24)      # 5/8" x 0.049": the pushrod buckles first
TIE_ROD_TUBE = (12.7, 1.24)       # 1/2" x 0.049"
DROP_LINK_D = 8.0                 # solid rod
ARB_BAR = (15.88, 1.65)           # 5/8" x 0.065" torsion tube
ROCKER_D = 14.0                   # rocker arms as solid rods (envelope)
RACK_D = 20.0                     # the rack bar
RACK_HOUSING = (40.0, 5.0)        # a rack housing's OD / wall (envelope)
# Damper: Öhlins TTX25 MkII envelope (fs_hardpoints: 200 eye-to-eye
# extended, 57 stroke); body ~50 across with its piggy-back, shaft 12.
DAMPER_BODY_D = 50.0
DAMPER_BODY_L = 105.0
DAMPER_SHAFT_D = 12.0
# Wheel envelope: the tire (fs_spec OD/width, bead seat ID) and the rim's
# barrel (bead seat 254 outside, fs_hardpoints.RIM_INNER_R inside), centred
# on the wheel plane (a centred rim; fs_corner.py sets the real offset).
TIRE = (S.TIRE_OD_MM, S.RIM_DIAMETER_MM, S.TIRE_WIDTH_MM)
RIM = (S.RIM_DIAMETER_MM, 2 * H.RIM_INNER_R, S.RIM_WIDTH_MM)

SIDES = ("L", "R")


def mir(p, side):
    p = np.asarray(p, float)
    return p if side == "L" else p * np.array([1, -1, 1.0])


def any_perp(z):
    z = H.unit(np.asarray(z, float))
    a = np.array([0, 0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
    x = a - z * (a @ z)
    return H.unit(x)


def L(v):
    return [float(c) for c in v]


class Builder:
    """Parts from rods, annuli and frames, through the raw client."""

    def __init__(self, d):
        self.d = d

    def _add(self, feature, what):
        r = self.d.call("add_feature", feature=feature)
        failed = (r.get("regen") or {}).get("failed")
        if r.get("error") or failed:
            raise SystemExit(f"{what}: {failed or r}")
        return r

    def part(self, name):
        self.d.call("add_part", name=name)
        return name

    def frame(self, name, origin, z, x=None):
        z = H.unit(np.asarray(z, float))
        x = any_perp(z) if x is None else H.unit(np.asarray(x, float))
        return self._add({"type": "Frame", "name": name, "kind": "explicit",
                          "origin": L(origin), "z_axis": L(z),
                          "x_axis": L(x)}, "frame " + name)["id"]

    def rod(self, name, a, b, od, wall=0.0):
        a, b = np.asarray(a, float), np.asarray(b, float)
        p = self._add({"type": "Curve3D", "name": name + " CL",
                       "kind": "bent_path", "radius": 2.0 * od,
                       "points": [L(a), L(b)]}, name + " path")
        return self._add({"type": "Pipe", "name": name,
                          "path_id": p["id"], "outer_diameter": float(od),
                          "wall_thickness": float(wall)}, name)

    def annulus(self, name, c, axis, od, idia, width):
        axis = H.unit(np.asarray(axis, float))
        c = np.asarray(c, float)
        return self.rod(name, c - axis * width / 2, c + axis * width / 2,
                        od, (od - idia) / 2)

    def short(self, a, b, cut):
        """b moved `cut` mm toward a: a rod that stops at a housing."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        return b - H.unit(b - a) * cut


def housing(B, name, c, axis, spec=BJ):
    od = spec["D"] + 2 * spec["housing_wall"]
    return B.annulus(name, c, axis, od, spec["d"], spec["B"])


def rod_end(B, name, c, axis):
    return B.annulus(name, c, axis, ROD_END["head_D"], ROD_END["d"],
                     ROD_END["B"])


def corner_geometry(axle):
    sol = H.load()["solution"][axle]
    return H.corner(axle, sol)


def build_parts(B, axle, g):
    """Every part of one axle; returns the frame names per part."""
    ax = axle[0].upper()
    front = axle == "front"
    names = {}
    # --- chassis: frames at every pickup, tabs as small housings -----------
    ch = B.part(f"chassis_{axle}")
    for s in SIDES:
        u_l = H.unit(g["LIR"] - g["LIF"])
        u_u = H.unit(g["UIR"] - g["UIF"])
        B.frame(f"lca_{s}", mir(g["LIF"], s), mir(u_l, s))
        B.frame(f"uca_{s}", mir(g["UIF"], s), mir(u_u, s))
        B.frame(f"rocker_{s}", mir(g["RKA"], s), mir(g["RKU"], s))
        B.frame(f"damper_{s}", mir(g["DMF"], s), [0, 0, 1])
        B.frame(f"arb_{s}", mir(g["ARBC"], s), mir([0, 1.0, 0], s))
        for k, p in (("lf", "LIF"), ("lr", "LIR"), ("uf", "UIF"),
                     ("ur", "UIR")):
            u = u_l if p[0] == "L" else u_u
            B.annulus(f"tab {k} {s}", mir(g[p], s), mir(u, s), 26.0, 8.0, 8.0)
        B.annulus(f"rocker tab {s}", mir(g["RKA"], s), mir(g["RKU"], s),
                  30.0, 8.0, 6.0)
        B.annulus(f"arb bearing {s}", mir(g["ARBC"], s), [0, 1.0, 0],
                  30.0, ARB_BAR[0] + 1.0, 12.0)
        if not front:
            B.frame(f"toe_{s}", mir(g["TRI"], s), [0, 0, 1])
    if front:
        c = np.array([g["TRI"][0], 0.0, g["TRI"][2]])
        B.frame("rack_slide", c, [0, 1.0, 0])
        half = g["TRI"][1] - 45.0
        B.rod("rack housing", c - [0, half, 0], c + [0, half, 0],
              RACK_HOUSING[0], RACK_HOUSING[1])
    names["chassis"] = ch

    if front:
        B.part("rack_front")
        c = np.array([g["TRI"][0], 0.0, g["TRI"][2]])
        B.frame("rack_slide", c, [0, 1.0, 0])
        for s in SIDES:
            B.frame(f"tri_{s}", mir(g["TRI"], s), [0, 0, 1])
        B.rod("rack bar", mir(g["TRI"], "R"), g["TRI"], RACK_D)
        names["rack"] = "rack_front"

    for s in SIDES:
        m = lambda k: mir(g[k], s)  # noqa: E731
        # --- lower wishbone ------------------------------------------------
        B.part(f"lca_{ax}{s}")
        u_l = mir(H.unit(g["LIR"] - g["LIF"]), s)
        B.frame("axis", m("LIF"), u_l)
        kp = H.unit(g["UBJ"] - g["LBJ"])
        B.frame("bj", m("LBJ"), mir(kp, s))
        B.frame("prl", m("PRL"), [0, 0, 1])
        for leg in ("LIF", "LIR"):
            B.rod(f"leg {leg[2]}", m(leg), m("LBJ"), *WISHBONE_TUBE)
        housing(B, "ball joint", m("LBJ"), mir(kp, s))
        rod_end(B, "pushrod mount", m("PRL"), u_l)
        # --- upper wishbone ------------------------------------------------
        B.part(f"uca_{ax}{s}")
        u_u = mir(H.unit(g["UIR"] - g["UIF"]), s)
        B.frame("axis", m("UIF"), u_u)
        B.frame("bj", m("UBJ"), mir(kp, s))
        for leg in ("UIF", "UIR"):
            B.rod(f"leg {leg[2]}", m(leg), m("UBJ"), *WISHBONE_TUBE)
        housing(B, "ball joint", m("UBJ"), mir(kp, s))
        # --- upright stand-in ----------------------------------------------
        B.part(f"upright_{ax}{s}")
        B.frame("ubj", m("UBJ"), mir(kp, s))
        B.frame("lbj", m("LBJ"), mir(kp, s))
        B.frame("tro", m("TRO"), [0, 0, 1])
        a = mir(g["axis"], s)
        B.frame("spin", m("WC"), a)
        hub = m("WC") - a * 25.0
        cut = BJ["D"] / 2 + BJ["housing_wall"] + 1.0
        B.rod("arm upper", hub, B.short(hub, m("UBJ"), cut), 24.0)
        B.rod("arm lower", hub, B.short(hub, m("LBJ"), cut), 24.0)
        B.rod("steering arm", hub, B.short(hub, m("TRO"), ROD_END["head_D"] / 2 + 1),
              18.0)
        B.rod("spindle", hub, m("WC") + a * 30.0, 40.0)
        # --- wheel and tire envelope ----------------------------------------
        B.part(f"wheel_{ax}{s}")
        B.frame("spin", m("WC"), a)
        B.annulus("tire", m("WC"), a, *TIRE)
        B.annulus("rim", m("WC"), a, *RIM)
        # --- the wheel's centre (spokes / centre-lock face), its own part
        # so the rim's T 2.6.4 clearance and the caliper's axial clearance
        # to the centre are separate requirements
        B.part(f"wheelcentre_{ax}{s}")
        B.frame("spin", m("WC"), a)
        wu = WHEEL_CENTRE_U
        B.annulus("centre", m("WC") + a * (wu[0] + wu[1]) / 2, a,
                  RIM[1], 80.0, wu[1] - wu[0])
        # --- tie rod / toe link -------------------------------------------
        B.part(f"tierod_{ax}{s}")
        B.frame("inner", m("TRI"), [0, 0, 1])
        B.frame("outer", m("TRO"), [0, 0, 1])
        e = H.unit(m("TRO") - m("TRI"))
        B.rod("tube", m("TRI") + e * 20, m("TRO") - e * 20, *TIE_ROD_TUBE)
        rod_end(B, "outer end", m("TRO"), any_perp(e))
        rod_end(B, "inner end", m("TRI"), any_perp(e))
        # --- pushrod ----------------------------------------------------------
        B.part(f"pushrod_{ax}{s}")
        B.frame("lower", m("PRL"), [0, 0, 1])
        B.frame("upper", m("RKP"), [0, 0, 1])
        e = H.unit(m("RKP") - m("PRL"))
        B.rod("tube", m("PRL") + e * 15, m("RKP") - e * 15, *PUSHROD_TUBE)
        # --- rocker -------------------------------------------------------------
        B.part(f"rocker_{ax}{s}")
        B.frame("axis", m("RKA"), mir(g["RKU"], s))
        for k in ("RKP", "RKD", "RKB"):
            B.frame(k.lower(), m(k), [0, 0, 1])
            B.rod(f"arm {k[2].lower()}", m("RKA"), m(k), ROCKER_D)
        # --- damper: body and shaft on a slider ---------------------------
        ed = H.unit(g["DMF"] - g["RKD"])
        B.part(f"damper_body_{ax}{s}")
        B.frame("eye", m("DMF"), [0, 0, 1])
        B.frame("slide", m("DMF"), mir(-ed, s))
        B.rod("body", m("DMF") - mir(ed, s) * 12,
              m("DMF") - mir(ed, s) * (12 + DAMPER_BODY_L), DAMPER_BODY_D)
        B.part(f"damper_shaft_{ax}{s}")
        B.frame("eye", m("RKD"), [0, 0, 1])
        B.frame("slide", m("DMF"), mir(-ed, s))
        B.rod("shaft", m("RKD") + mir(ed, s) * 10,
              m("RKD") + mir(ed, s) * 70, DAMPER_SHAFT_D)
        # --- ARB drop link and arm ----------------------------------------
        B.part(f"droplink_{ax}{s}")
        B.frame("top", m("RKB"), [0, 0, 1])
        B.frame("bottom", m("ARBE"), [0, 0, 1])
        e = H.unit(m("ARBE") - m("RKB"))
        B.rod("link", m("RKB") + e * 8, m("ARBE") - e * 8, DROP_LINK_D)
        B.part(f"arb_{ax}{s}")
        B.frame("axis", m("ARBC"), mir([0, 1.0, 0], s))
        B.frame("end", m("ARBE"), [0, 0, 1])
        B.rod("arm", m("ARBC"), m("ARBE"), 12.0)
        cbar = m("ARBC").copy()
        cbar[1] = 2.0 if s == "L" else -2.0   # the halves meet at y = 0
        B.rod("bar", m("ARBC"), cbar, *ARB_BAR)
    return names


def build_assembly(d, axle, g):
    """Place every part at identity, mate it, relate the two sides."""
    ax = axle[0].upper()
    front = axle == "front"
    name = f"susp_{axle}"
    asm_id = d.call("add_assembly", name=name)["id"]
    occ = {"_assembly": asm_id}

    def place(part, fixed=False):
        r = d.call("add_occurrence", part=part, name=part, fixed=fixed,
                   transform={"position": [0, 0, 0],
                              "orientation": [0, 0, 0, 1]})
        occ[part] = r["id"]
        return r["id"]

    place(f"chassis_{axle}", fixed=True)
    if front:
        place("rack_front")
    for s in SIDES:
        for p in ("lca", "uca", "upright", "wheel", "wheelcentre", "tierod",
                  "pushrod",
                  "rocker", "damper_body", "damper_shaft", "droplink", "arb"):
            place(f"{p}_{ax}{s}")
    mates = {}
    calls = []

    def mate(key, type_, a, b, **kw):
        calls.append((key, {"type": type_, "name": key,
                            "a": {"occurrence": occ[a[0]], "frame": a[1]},
                            "b": {"occurrence": occ[b[0]], "frame": b[1]},
                            "flipped": False, **kw}))

    ch = f"chassis_{axle}"
    lim = math.degrees(math.radians(12.0))
    if front:
        lock = H.load()["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
        # positive steering stops ON THE RACK (T 2.8.2): 1 mm past the
        # 27-degree lock the hardpoints were set for
        mate("rack", "slider", (ch, "rack_slide"), ("rack_front", "rack_slide"),
             offset_range_mm=[-(lock + 1.0), lock + 1.0])
    for s in SIDES:
        o = lambda p: f"{p}_{ax}{s}"  # noqa: E731
        mate(f"lca_{s}", "revolute", (ch, f"lca_{s}"), (o("lca"), "axis"),
             rotation_range_deg=[-lim, lim])
        mate(f"uca_{s}", "revolute", (ch, f"uca_{s}"), (o("uca"), "axis"))
        mate(f"lbj_{s}", "ball", (o("lca"), "bj"), (o("upright"), "lbj"))
        mate(f"ubj_{s}", "ball", (o("uca"), "bj"), (o("upright"), "ubj"))
        mate(f"wheel_{s}", "fastened", (o("upright"), "spin"),
             (o("wheel"), "spin"))
        mate(f"wheelcentre_{s}", "fastened", (o("upright"), "spin"),
             (o("wheelcentre"), "spin"))
        mate(f"tro_{s}", "ball", (o("upright"), "tro"), (o("tierod"), "outer"))
        if front:
            mate(f"tri_{s}", "ball", ("rack_front", f"tri_{s}"),
                 (o("tierod"), "inner"))
        else:
            mate(f"tri_{s}", "ball", (ch, f"toe_{s}"), (o("tierod"), "inner"))
        mate(f"prl_{s}", "ball", (o("lca"), "prl"), (o("pushrod"), "lower"))
        mate(f"rkp_{s}", "ball", (o("rocker"), "rkp"), (o("pushrod"), "upper"))
        mate(f"rocker_{s}", "revolute", (ch, f"rocker_{s}"), (o("rocker"), "axis"))
        mate(f"dmf_{s}", "ball", (ch, f"damper_{s}"), (o("damper_body"), "eye"))
        mate(f"rkd_{s}", "ball", (o("rocker"), "rkd"), (o("damper_shaft"), "eye"))
        mate(f"damper_{s}", "slider", (o("damper_body"), "slide"),
             (o("damper_shaft"), "slide"))
        mate(f"rkb_{s}", "ball", (o("rocker"), "rkb"), (o("droplink"), "top"))
        mate(f"arbe_{s}", "ball", (o("arb"), "end"), (o("droplink"), "bottom"))
        mate(f"arb_{s}", "revolute", (ch, f"arb_{s}"), (o("arb"), "axis"))
    r = d.request("batch", {"calls": [{"method": "add_mate", "params": p}
                                      for _, p in calls]}, timeout=600)
    if r.get("failed"):
        raise SystemExit(f"{name}: mates refused: {r['failed']}")
    for (key, _), res in zip(calls, r["results"]):
        mates[key] = res["id"]
    rel = {}
    # The two LCAs coupled 1:1. `linear` couples only offsets, so this is a
    # `gear` relation of equal teeth: external (-1, the mirror's heave) and
    # internal (+1, roll: left up, right down). friction-suspension.md.
    for key, internal in (("heave", False), ("roll", True)):
        rr = d.call("add_relation", type="gear", name=key,
                    a=mates["lca_L"], b=mates["lca_R"], teeth_a=20,
                    teeth_b=20, internal=internal)
        rel[key] = rr["id"]
    return name, occ, mates, rel
