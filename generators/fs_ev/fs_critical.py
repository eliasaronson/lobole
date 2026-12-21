# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's critical fasteners (T 10), read from the screws as placed.

Nothing here talks to the app: `stage_car_checks` hands in the app's
answer to `check_fasteners {stacks: true}` on `Car` (every screw with its
standard, size, class, material, the parts its shank crosses in order,
its nut and the thread standing past it, and its world box:
docs/parts/README.md#what-each-screw-stands-in), the bearings' catalogue
rows and the frame's mesh, and gets back one row per rule:

- which screws are CRITICAL (T 10.1.1): a screw is when a part it joins
  is of the primary structure, the steering, the brakes, the driver's
  harness or the suspension (T 10.1.1), the impact attenuator on its
  plate (T 3.17.5) or the TSAC (EV 5.5.16: within it and its mounts);
- T 10.1.2: steel, M4 or more, 8.8 or more, the class identifiable (on
  the screw: its designation carries it; an inch socket head cap screw's
  standard, ASME B18.3, makes it alloy steel to ASTM A574, 1170 MPa);
- T 10.1.3: of a listed type (hex: ISO 4017, ISO 4014; socket head cap:
  ISO 4762, DIN 7984, ISO 7379; ASME B18.3 the inch socket head cap
  screw, "an equivalent standard");
- T 10.2.1: each critical screw on a lock nut of T 10.2.2's list, or
  where it is tapped, on a positive lock this module declares (LOCKS);
- T 10.2.4: two full threads (two pitches) standing past every lock nut;
- T 10.2.5: every spherical rod end and bearing in the steering and the
  suspension in double shear (a part of the joint on both sides of its
  ring), or captured by a head or washer wider than its housing's bore;
- T 10.1.5: no critical screw on the chassis lower than the chassis
  structure next to it, level (at full jounce, the chassis dropped
  square) and tilted onto each side and end (a failed corner).

Each check is a function of the records, so each has a negative control
run on an altered copy that it must fail (`controls`).
"""
import math
import re

import numpy as np

# --- T 10.1.1: which systems a part is of ---------------------------------
# (by the leaf's path in `Car`: the groups the car is assembled from)
_STEERING = re.compile(r"\b(rack_|tie_?rod|Steering|Rack mount|Paddle "
                       r"brackets)", re.I)
_BRAKES = re.compile(r"\b(caliper_|disc_|Pedal box|Brake pedal|Master "
                     r"cylinder|Brake tee|BSE manifold)")
_HARNESS = re.compile(r"\b(Harness lap|Harness shoulder|Driver harness|"
                      r"Harness anti-sub)")
_IA = re.compile(r"\b(Impact attenuator|AIP )")


def system_of(path):
    """The system of T 10.1.1 (or the rule designating it critical) a
    part at `path` is of, or None."""
    leaf = path.split("/")[-1]
    if path.startswith(("susp_front/", "susp_rear/")):
        if _STEERING.search(leaf):
            return "steering"
        if _BRAKES.search(leaf):
            return "brakes"
        return "suspension"
    if path.startswith("Accumulator/"):
        return "TSAC (EV 5.5.16)"
    if path == "Frame (car)/Frame" or \
            path.startswith("Frame (car)/Frame joint "):
        return "primary structure"
    if _STEERING.search(leaf):
        return "steering"
    if _BRAKES.search(leaf):
        return "brakes"
    if _HARNESS.search(leaf):
        return "driver's harness"
    if _IA.search(leaf):
        return "impact attenuator (T 3.17.5)"
    return None


def structure(f):
    """The parts a screw joins: its layers that are not hardware."""
    return [lay for lay in f["layers"] if not lay.get("hardware")]


def systems(f):
    """The critical systems a screw is in (empty: not critical)."""
    return sorted({s for lay in structure(f)
                   if (s := system_of(lay["part"]))})


# --- T 10.1.2 / T 10.1.3 ----------------------------------------------------
LISTED = {"iso4017": "hex bolt (ISO 4017)", "iso4014": "hex bolt (ISO 4014)",
          "iso4762": "socket head cap (ISO 4762)",
          "din7984": "socket head cap (DIN 7984)",
          "iso7379": "shoulder screw (ISO 7379)",
          "asme_b18_3": "socket head cap (ASME B18.3, the inch ISO 4762)"}
GRADE_OK = ("8.8", "9.8", "10.9", "12.9")
# a standard that makes the class: ASME B18.3 socket head cap screws are
# alloy steel to ASTM A574 (1170 MPa minimum tensile, above 8.8's 800)
GRADE_BY_STANDARD = {"asme_b18_3": "ASTM A574 (1170 MPa, alloy steel)"}
INCH_MAJOR_MM = {"#8": 4.17, "#10": 4.83, "1/4": 6.35, "5/16": 7.94,
                 "3/8": 9.53, "7/16": 11.11, "1/2": 12.7}


def diameter_mm(size):
    m = re.match(r"M(\d+(?:\.\d+)?)", size)
    if m:
        return float(m.group(1))
    return INCH_MAJOR_MM.get(size.split("-")[0])


def grade_fault(f):
    """Why a critical screw fails T 10.1.2, or None."""
    if (f.get("material") or "") != "steel":
        return f"of {f.get('material') or 'no material'}, not steel"
    d = diameter_mm(f["size"])
    if d is None or d < 4.0 - 1e-9:
        return f"{f['size']} is under M4"
    c = f.get("property_class")
    if c is None and f["standard"] in GRADE_BY_STANDARD:
        return None
    if c is None:
        return "no property class: its strength is not identifiable"
    if c not in GRADE_OK:
        return f"class {c} is under 8.8"
    return None


# T 10.1.6: in steering and suspension a screw of another type is allowed
# where its equivalence to T 10.1.2 and T 10.1.3 is shown. Each
# rocker's pushrod screw is an ISO 10642 countersunk socket screw, 10.9,
# its head sunk in the rocker's inboard plate (the frame's tube passes
# that plate at full bump closer than any listed head stands proud:
# susp_hardware.joints). Its equivalence, in the design file: it is a
# socket drive screw of a class above 8.8, marked on its head as ISO 4762's
# is; the joint carries the pushrod's load in double shear across the rod
# end, on the shank, as the ISO 4762 M8 it replaces would, and the head's
# 90 deg seat in the 7075 plate carries only the preload; locked by its
# ISO 7040 nut like every other suspension screw.
EQUIVALENT = {"iso10642": (("suspension", "steering"),
                           "countersunk socket (ISO 10642) 10.9, shown "
                           "equivalent (T 10.1.6)")}


def type_fault(f, systems_=None):
    """Why a critical screw fails T 10.1.3, or None. A screw of a type
    EQUIVALENT names passes in the systems it names alone."""
    if f["standard"] in LISTED:
        return None
    eq = EQUIVALENT.get(f["standard"])
    sy = systems(f) if systems_ is None else systems_
    if eq and sy and all(s in eq[0] for s in sy):
        return None
    return f"{f['standard']} is not a listed type ({', '.join(LISTED)})"


# --- T 10.2.1 / T 10.2.2: positive locking ----------------------------------
LOCK_NUTS = ("ISO 7040", "ISO 7042", "ISO 10512", "DIN 980",
             "ASME B18.16.6")
# Critical screws threaded into a part, where no nut goes on: each
# positively locked by safety wire through a drilled head (T 10.2.2:
# "correctly installed safety wiring"), wired in pairs or to a drilled
# tab beside it. Matched on the parts the screw joins (its last layer, the
# one it threads into); a tapped critical screw no row matches fails.
LOCKS = (
    (re.compile(r"/(upright_mach|tab_dmf|tab_rka|tab_lca_r_F)"),
     "safety wire (drilled head)",
     "the bearing bolts threaded into the upright's and the damper "
     "mount's far ear, the rocker pivots into their tabs and the front "
     "lower wishbone's rear pivot into its box bracket's near ear: wired "
     "in pairs across the clevis"),
    (re.compile(r"/rocker_[FR][LR]$"), "safety wire (drilled head)",
     "the damper eye's screw threaded into the rocker's eye plate's "
     "boss: wired to the rocker pivot's screw beside it"),
    (re.compile(r"/(hub|caliper)_"), "safety wire (drilled head)",
     "the disc's bolts into the hub and the caliper's into the upright, "
     "wired in pairs (the usual way on a hub)"),
    (re.compile(r"Harness lap pads"), "safety wire (drilled head)",
     "the lap belt's eye brackets into their welded pads"),
    (re.compile(r"Steering quick release|Paddle brackets"),
     "safety wire (drilled head)", "the wheel onto its quick release, "
     "and the paddles' brackets"),
    (re.compile(r"Brake tee"), "safety wire (drilled head)",
     "the brake tee onto the firewall"),
    (re.compile(r"^Accumulator/"), "safety wire (drilled head)",
     "the TSAC's screws threaded into its walls and floor"),
)


def lock_of(f, locks=LOCKS):
    """How a screw is positively locked (T 10.2.2), or None."""
    nut = f.get("nut") or ""
    if nut.startswith(LOCK_NUTS):
        return f"lock nut ({nut})"
    if nut:
        return None                     # a plain nut: not a lock
    last = structure(f)[-1]["part"] if structure(f) else ""
    for rx, how, _why in locks:
        if rx.search(last):
            return how
    return None


def past_fault(f):
    """Why a screw on a lock nut fails T 10.2.4 (two full threads past
    it), or None (and None for a screw on no lock nut)."""
    if not (f.get("nut") or "").startswith(LOCK_NUTS):
        return None
    p, past = f.get("pitch_mm"), f.get("past_nut_mm")
    if p is None or past is None:
        return "the thread past its nut is not known"
    if past < 2.0 * p - 1e-6:
        return f"{past:.2f} mm past its nut, under two pitches ({2 * p:.2f})"
    return None


# --- T 10.2.5: spherical bearings and rod ends ------------------------------
_RING = re.compile(r"ISO 12240-\d (\S+(?: \S+)*?) inner ring$")
# the bearing face of a head (ISO 4017: dw min; ISO 4762: dk max) and an
# ISO 7089 washer's outside diameter, by size
HEAD_D = {"iso4017": {"M6": 8.9, "M8": 11.6, "M10": 14.6, "M12": 16.6},
          "iso4014": {"M6": 8.9, "M8": 11.6, "M10": 14.6, "M12": 16.6},
          "iso4762": {"M6": 10.0, "M8": 13.0, "M10": 16.0, "M12": 18.0}}
WASHER_D = {"M4": 9.0, "M5": 10.0, "M6": 12.0, "M8": 16.0, "M10": 20.0,
            "M12": 24.0}


def bearing_fault(f, bores):
    """Why a screw through a spherical bearing or rod end fails T 10.2.5,
    or None. `bores`: the housing's inner diameter by designation (a rod
    end's ball, dk; a plain bearing's outside diameter, D: the housing's
    bore it sits in)."""
    lay = f["layers"]
    for i, l_ in enumerate(lay):
        m = _RING.search(l_["part"])
        if not m:
            continue
        des = m.group(1)
        before = [x for x in lay[:i] if not x.get("hardware")]
        after = [x for x in lay[i + 1:] if not x.get("hardware")]
        if before and after:
            continue                    # double shear: a part both sides
        bore = bores.get(des)
        if bore is None:
            return f"{des}: its housing's bore is not known"
        # captured: the head (the ring first under it) or a washer beside it
        side = []
        if i == 0:
            side.append(("head", HEAD_D.get(f["standard"], {}).get(f["size"])))
        for j in (i - 1, i + 1):
            if 0 <= j < len(lay) and (lay[j].get("hardware") or "") \
                    .startswith("ISO 7089"):
                side.append(("washer", WASHER_D.get(f["size"])))
        if any(od and od > bore + 1e-9 for _, od in side):
            continue
        return (f"{des} in single shear, not captured: "
                f"{side or 'nothing'} against its housing's {bore} mm bore")
    return None


def bearing_bores(rod_ends, bearings):
    """{designation: the housing's inner diameter} from the app's
    catalogue rows (list_rod_ends: dk, the ball; list_spherical_bearings:
    D, the bore the bearing is pressed in)."""
    out = {r["designation"]: float(r["dk_mm"]) for r in rod_ends}
    out.update({b["designation"]: float(b["D_mm"]) for b in bearings})
    return out


# --- T 10.1.5: what touches the ground first -------------------------------
_CHASSIS = re.compile(r"^Frame \(car\)/|\(frame weld-on\)|\(welded|"
                      r"/tab_(lca|uca|rka|dmf|tri)_|Harness lap pads|"
                      r"/TSAC mounts/|AIP ")


def on_chassis(f):
    """A screw attached to the chassis: one of its parts is the frame or
    welded to it (a frame tab, a suspension tab, a pad)."""
    return any(_CHASSIS.search(lay["part"]) for lay in structure(f))


def tilts(low_z, track, wheelbase):
    """The ground's attitudes to the chassis to check (name, rotation):
    level (full jounce: the chassis dropped square), and onto each side
    and each end (a failed suspension: the chassis tipped about the
    opposite wheels until its lowest point meets the ground)."""
    roll = math.atan2(low_z, track / 2.0)
    pitch = math.atan2(low_z, wheelbase / 2.0)

    def rx(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    def ry(a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return [("level", np.eye(3)), ("left down", rx(-roll)),
            ("right down", rx(roll)), ("front down", ry(-pitch)),
            ("rear down", ry(pitch))]


def ground_faults(stacks, frame_pts, cases, reach=100.0):
    """The critical screws on the chassis lower, in some attitude, than
    the chassis structure within `reach` mm of them across the ground:
    [{path, case, screw_mm, structure_mm}]. `frame_pts`: points on the
    chassis structure's surface (the frame with its welded tabs)."""
    out = []
    for name, R_ in cases:
        P = frame_pts @ R_.T
        for f in stacks:
            lo, hi = np.array(f["box_min"]), np.array(f["box_max"])
            corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                                for y in (lo[1], hi[1])
                                for z in (lo[2], hi[2])]) @ R_.T
            k = int(np.argmin(corners[:, 2]))
            c = corners[k]
            near = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= reach
            if not near.any():
                out.append({"path": f["path"], "case": name,
                            "screw_mm": round(float(c[2]), 2),
                            "structure_mm": None})
                continue
            s = float(P[near, 2].min())
            if c[2] < s - 1e-6:
                out.append({"path": f["path"], "case": name,
                            "screw_mm": round(float(c[2]), 2),
                            "structure_mm": round(s, 2)})
    return out


def stl_edge_points(path, step=10.0):
    """Points along every edge of a binary STL's triangles, `step` apart:
    the lowest point of a window on a mesh is on an edge."""
    with open(path, "rb") as fh:
        data = fh.read()
    n = int.from_bytes(data[80:84], "little")
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([
        ("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    v = rec["v"].astype(float)
    pts = [v.reshape(-1, 3)]
    for a, b in ((0, 1), (1, 2), (2, 0)):
        e = v[:, b] - v[:, a]
        L = np.linalg.norm(e, axis=1)
        k = np.maximum(1, np.ceil(L / step).astype(int))
        for m in range(1, int(k.max())):
            sel = k > m
            pts.append(v[sel, a] + e[sel] * (m / k[sel])[:, None])
    return np.unique(np.round(np.vstack(pts), 2), axis=0)


# --- the walk ---------------------------------------------------------------
def walk(stacks, bores, frame_pts, cases, locks=LOCKS):
    """Every check over the screws as placed: {critical, grade, type,
    lock, past, bearings, ground}, each a list of faults (and the
    critical screws' tallies)."""
    crit = [f for f in stacks if systems(f)]
    by_sys = {}
    for f in crit:
        for s in systems(f):
            by_sys[s] = by_sys.get(s, 0) + 1
    types = {}
    for f in crit:
        types[f["standard"]] = types.get(f["standard"], 0) + 1
    locked = {}
    for f in crit:
        how = lock_of(f, locks)
        if how:
            k = how.split(" (")[0]
            locked[k] = locked.get(k, 0) + 1

    def faults(fn, fs):
        return [{"path": f["path"], "part": f["part"],
                 "joins": [lay["part"] for lay in structure(f)], "why": w}
                for f in fs if (w := fn(f))]
    return {
        "examined": len(stacks), "critical": len(crit),
        "critical_by_system": by_sys, "critical_types": types,
        "locked_by": locked,
        "grade": faults(grade_fault, crit),
        "type": faults(type_fault, crit),
        "lock": faults(lambda f: None if lock_of(f, locks) else
                       f"no positive lock: nut {f.get('nut') or 'none'}",
                       crit),
        "past": faults(past_fault, stacks),
        "lock_nuts": sum(1 for f in stacks
                         if (f.get("nut") or "").startswith(LOCK_NUTS)),
        "bearings": faults(lambda f: bearing_fault(f, bores),
                           [f for f in crit if any(
                               _RING.search(lay["part"])
                               for lay in f["layers"])]),
        "bearing_screws": sum(1 for f in crit if any(
            _RING.search(lay["part"]) for lay in f["layers"])),
        "ground": ground_faults([f for f in crit if on_chassis(f)],
                                frame_pts, cases),
        "on_chassis": sum(1 for f in crit if on_chassis(f)),
    }


def controls(stacks, bores, frame_pts, cases):
    """Each check's negative control: an altered copy of one real screw
    that the check must fail. {check: found}."""
    import copy
    crit = [f for f in stacks if systems(f)]
    out = {}

    def first(pred):
        return next((copy.deepcopy(f) for f in crit if pred(f)), None)
    f = first(lambda f: f.get("property_class") in GRADE_OK)
    if f:
        f["property_class"] = "5.6"
        out["grade_5_6"] = bool(grade_fault(f))
    f = first(lambda f: f["standard"] in LISTED)
    if f:
        f["standard"] = "iso7380"
        out["type_iso7380"] = bool(type_fault(f))
    # (an equivalent type outside the systems T 10.1.6 opens: refused)
    f = first(lambda f: f["standard"] in LISTED and not set(
        systems(f)) <= {"suspension", "steering"})
    if f:
        f["standard"] = "iso10642"
        out["type_equivalent_outside"] = bool(type_fault(f))
    f = first(lambda f: (f.get("nut") or "").startswith(LOCK_NUTS))
    if f:
        f["nut"] = None
        f["layers"] = [lay for lay in f["layers"] if not lay.get("hardware")]
        f["layers"][-1]["part"] = "Cockpit (car)/Pedal box"
        out["lock_tapped_undeclared"] = lock_of(f) is None
        g = copy.deepcopy(f)
        g["nut"] = "ISO 4032 M6"
        out["lock_plain_nut"] = lock_of(g) is None
    f = first(lambda f: (f.get("nut") or "").startswith(LOCK_NUTS)
              and f.get("pitch_mm"))
    if f:
        f["past_nut_mm"] = f["pitch_mm"]
        out["past_one_pitch"] = bool(past_fault(f))
    f = first(lambda f: any(_RING.search(lay["part"]) for lay in f["layers"]))
    if f:
        i = next(k for k, lay in enumerate(f["layers"])
                 if _RING.search(lay["part"]))
        f["layers"] = f["layers"][:i + 1]       # the far ear gone, no washer
        out["bearing_single_shear"] = bool(bearing_fault(f, bores))
    f = first(on_chassis)
    if f:
        # (under the chassis' lowest point: 200 mm down left a screw high
        # on the main hoop still over the rails beneath it)
        f["box_min"][2] = float(np.min(frame_pts[:, 2])) - 10.0
        f["path"] += " (control)"
        out["ground_lowered"] = bool(ground_faults([f], frame_pts,
                                                   cases[:1]))
    # and the classification: a wishbone's bolt critical, a panel's not
    out["critical_suspension"] = system_of("susp_front/lca_FL") == \
        "suspension"
    out["not_critical_panel"] = system_of(
        "Bodywork (car)/Body panels/Top panel") is None
    return out
