# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Vendor STEP files the car imports, and what is done to them first.

A vendor STEP is untrusted DATA: it is read as text here and imported by
the app, never executed. They live in scratch (`scratch/fs_ev/vendor/
<vendor>/`, each with its SOURCES.txt), not in the repo, so a build looks
for them and falls back to the drawn envelope, saying so, when one is not
there: the build needs no network.

Öhlins' TTX25 MkII FSAE model (ohlins.com, "CAD Models": TTX25_stp.zip) is
ONE product whose shape is a SHELL_BASED_SURFACE_MODEL of 47 open shells
(SolidWorks' surfaces export), in two states (200 mm extended, compressed).
The car's damper is two parts on a slider (the body on the frame's eye, the
shaft on the rocker's), so `split_shells` writes the file twice, keeping
in each the shells of one side: the shaft's are the shells past the body
tube's end (y < -150 in Öhlins' frame, the frame eye at the origin, the
shaft eye at y = -200, the eyes' axis along x, the reservoir toward +z),
which are the ones that move between the extended and the compressed
model.
"""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
SCRATCH = os.environ.get("LOBOLE_SCRATCH") or os.path.join(
    HERE, "..", "..", "scratch")
VENDOR = os.path.join(SCRATCH, "fs_ev", "vendor")
CACHE = os.path.join(SCRATCH, "fs_ev", "cache", "vendor_step")

OHLINS = {
    "src": os.path.join(VENDOR, "ohlins_ttx25_fsae", "step",
                        "TTX20 - Base Assembly - 200 - Extended.STEP"),
    "url": "https://www.ohlins.com/motorsports/track/ttx25-mkii",
    # Öhlins' frame: the frame (body) eye at the origin, the shaft eye
    # 200 mm along -y (extended), both eyes' axes along x, the reservoir
    # toward +z
    "eye_to_eye_mm": 200.0, "axis": (0.0, -1.0, 0.0),
    "eye_axis": (1.0, 0.0, 0.0), "reservoir": (0.0, 0.0, 1.0),
    "split_y": -150.0,
    # the eyes' centres (their bores' axis, Ø8; the bearings Ø15.98), the
    # file's eye to eye (extended; Öhlins' drawing rounds it to 200)
    "e2e_file_mm": 199.63,
    # each eye's lug, across (Öhlins' drawing: 12.70; the file's lug faces
    # at x +-6.35), round the bearing's 8 mm inner ring
    "eye_lug_w_mm": 12.7,
    # the spring seat's face toward the body (the plate Ø46 at y -173.63
    # in the file): 26.0 mm from the shaft eye's centre
    "seat_face_from_shaft_eye_mm": 199.63 - 173.63,
    # the preload collar (its castellated adjuster and lock ring, y -67 to
    # -47, Ø51): dropped from the body, drawn where the preload puts it;
    # the thread it runs on reaches from 34 to 81 mm from the frame eye
    "collar_y": (-68.0, -46.0), "collar_d": 51.0, "collar_l": 20.0,
    "thread_from_frame_eye_mm": (34.0, 81.0),
    # the reservoir's centre in the file (axis 45 mm off the damper's, in
    # +z, from y -52.5 to -106.5)
    "reservoir_c": (0.0, -80.0, 45.0),
    "reservoir_pts": ((0.0, -55.0, 45.0), (0.0, -80.0, 45.0),
                      (0.0, -105.0, 45.0), (0.0, -35.0, 35.0)),
}


def _parse(path):
    ents, order, buf = {}, [], ""
    head = []
    with open(path, encoding="latin-1") as f:
        for line in f:
            buf += line
            if buf.rstrip().endswith(";"):
                m = re.match(r"\s*#(\d+)\s*=\s*(.*);\s*$", buf, re.S)
                if m:
                    k = int(m.group(1))
                    ents[k] = m.group(2)
                    order.append(k)
                else:
                    head.append(buf)
                buf = ""
    return ents, order, head


def _refs(s):
    return [int(x) for x in re.findall(r"#(\d+)", s)]


_NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")


def _shell_points(ents, sid):
    """The shell's points (control points included): [(x, y, z)]."""
    seen, stack, ys = set(), [sid], []
    while stack:
        k = stack.pop()
        if k in seen:
            continue
        seen.add(k)
        v = ents[k]
        if v.startswith("CARTESIAN_POINT"):
            nums = _NUM.findall(v.split("(", 2)[2])
            ys.append(tuple(float(n) for n in nums[:3]))
            continue
        stack.extend(_refs(v))
    return ys


def split_shells(src, dst_keep, keep):
    """Write `src` to `dst_keep` with its SHELL_BASED_SURFACE_MODEL's shell
    list cut to the shells `keep(lo, hi)` accepts (their points' box) (the rest of the
    file as it is: the dropped shells' entities stay, unreferenced).
    Returns (kept, total)."""
    ents, order, head = _parse(src)
    sb = [k for k in order if ents[k].startswith("SHELL_BASED_SURFACE_MODEL")]
    if len(sb) != 1:
        raise SystemExit(f"{src}: {len(sb)} shell-based surface models, "
                         "expected 1")
    k = sb[0]
    v = ents[k]
    name, rest = v.split(",", 1)
    shells = _refs(rest)
    kept = []
    for s in shells:
        pts = _shell_points(ents, s)
        lo = [min(p[i] for p in pts) for i in range(3)]
        hi = [max(p[i] for p in pts) for i in range(3)]
        if keep(lo, hi):
            kept.append(s)
    ents[k] = name + ", ( " + ", ".join(f"#{s}" for s in kept) + " ) )"
    os.makedirs(os.path.dirname(dst_keep), exist_ok=True)
    tmp = dst_keep + ".tmp"
    with open(tmp, "w", encoding="latin-1") as f:
        # the header (ISO-10303-21; HEADER ... DATA;) is the text before
        # the first entity; the trailer after the last
        txt = open(src, encoding="latin-1").read()
        i = txt.index("DATA;") + len("DATA;")
        f.write(txt[:i] + "\n")
        for e in order:
            f.write(f"#{e} = {ents[e]} ;\n")
        f.write("ENDSEC;\nEND-ISO-10303-21;\n")
    os.replace(tmp, dst_keep)
    return len(kept), len(shells)


# raised whenever the split's rules change (the cache's files carry it)
SPLIT_VERSION = "v2"


def ohlins_halves():
    """The body's and the shaft's STEP (written once into the cache from
    Öhlins' file), or None when Öhlins' file is not in scratch."""
    src = OHLINS["src"]
    if not os.path.exists(src):
        return None
    out = {}
    cut = OHLINS["split_y"]
    cy = OHLINS["collar_y"]

    def collar(lo, hi):
        return lo[1] >= cy[0] and hi[1] <= cy[1] and hi[0] - lo[0] > 45.0

    def eye_hardware(lo, hi):
        # the spherical bearing (rings and ball) and the pin in each eye:
        # within 8.1 mm of an eye's centre across, between x -11.3 and 5;
        # the joint's own GE 8 E (susp_hardware) is that bearing (Öhlins
        # ships it pressed in), and its bolt the pin
        e2e = OHLINS["e2e_file_mm"]
        return lo[0] >= -11.3 and hi[0] <= 5.0 and lo[2] >= -8.1 and \
            hi[2] <= 8.1 and any(lo[1] >= yc - 8.1 and hi[1] <= yc + 8.1
                                 for yc in (0.0, -e2e))
    for half, keep in (("body", lambda lo, hi: lo[1] >= cut and
                        not collar(lo, hi) and not eye_hardware(lo, hi)),
                       ("shaft", lambda lo, hi: lo[1] < cut and
                        not eye_hardware(lo, hi))):
        dst = os.path.join(CACHE, f"ohlins_ttx25_{half}_{SPLIT_VERSION}.step")
        if not os.path.exists(dst) or os.path.getmtime(dst) < \
                os.path.getmtime(src):
            n, of = split_shells(src, dst, keep)
            if not n:
                raise SystemExit(f"Öhlins' STEP: no shells for the {half}")
        out[half] = dst
    return out


def ohlins_breps(d):
    """The halves as BREP files (the cache): the body's STEP still costs
    the app seconds to read (OpenCASCADE's healing adds p-curves to every
    edge of its B-spline faces; minutes on a kernel without our
    occt-pcurve-bounded-newton patch), and an Import feature re-reads its
    file at every regeneration of its part. Converted once
    through the app (a scratch part, import_step, export_brep). None when
    Öhlins' STEP is not in scratch; then the dampers are drawn."""
    halves = ohlins_halves()
    if halves is None:
        return None
    out = {}
    for half, step_path in halves.items():
        brep = step_path[:-len(".step")] + ".brep"
        if not os.path.exists(brep) or os.path.getmtime(brep) < \
                os.path.getmtime(step_path):
            tmp = f"_vendor_{half}"
            parts = {p["name"] for p in d.call("list_parts")["parts"]}
            if tmp in parts:
                d.call("delete_part", part=tmp)
            d.call("add_part", name=tmp)
            r = d.request("import_step", {"path": os.path.abspath(step_path),
                                          "keep_origin": True,
                                          "up_axis": "none"}, timeout=1200)
            if r.get("error"):
                raise SystemExit(f"Öhlins {half}: {r['error']}")
            d.request("export_brep", {"path": os.path.abspath(brep)},
                      timeout=600)
            d.call("delete_part", part=tmp)
        out[half] = os.path.abspath(brep)
    return out
