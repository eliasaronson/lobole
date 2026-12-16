#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""export_mjcf and export_urdf, loaded and run in MuJoCo
(docs/interchange/README.md#exporting-mjcf-and-urdf).

The app writes the files and links no MuJoCo; this test reads them with the
python `mujoco` package and holds the physics to the app's own numbers:

- a pendulum released at 2 degrees swings at 2 pi sqrt(I / (m g d)), I and d
  from mass_properties, within 0.5 % -- from the MJCF, and from the URDF
  started at the same mate value;
- a four-bar (one loop, closed by an equality) driven slowly by its
  velocity actuator with gravity off traces the app's coupler point within
  0.2 % of its crank;
- a slider on a spring and a damper, and a hinged arm on a torsion spring,
  settle under gravity where spring_equilibrium puts them, within 0.05 mm
  and 0.05 degrees;
- a gear's two speeds keep its ratio, and an epicyclic's three Willis'
  equation, within 1e-4;
- the refusals write nothing.

`mujoco` comes from LOBOLE_MUJOCO_SITE (a site-packages folder the nightly
run builds; docs/ui/testing.md#every-suite-runs-nightly) or is already
importable; without it the test skips (77), saying so.

`--woodcutter` is the slow case: the woodcutter's mechanism (built by its
generator's own code) exported with hull collision and stepped 2 s at its
study's drive -- no NaN, no MuJoCo warning, bounded energy, and its cam and
contact relations named in not_mapped.

Usage: mjcf_export_smoke.py <designer-binary> [--woodcutter]
       mjcf_export_smoke.py --port N [--woodcutter]   (a running instance)
"""
import importlib.util
import math
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SKIP = 77


def import_mujoco():
    site = os.environ.get("LOBOLE_MUJOCO_SITE")
    if site:
        sys.path.append(site)
    try:
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
    except Exception as e:  # noqa: BLE001 -- any failure to import is a skip
        print(f"mjcf_export_smoke: SKIP: the python mujoco package does not "
              f"import ({e}); the nightly run provides it through "
              f"LOBOLE_MUJOCO_SITE (docs/ui/testing.md"
              f"#every-suite-runs-nightly)")
        sys.exit(SKIP)
    return mujoco


mujoco = import_mujoco()
import numpy as np  # noqa: E402

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def frame(d, name, origin, z, x):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit",
        "origin": list(origin), "z_axis": list(z), "x_axis": list(x)})


def steel(d, feature):
    d.call("set_material", feature_id=feature["id"], material="steel")


def joint_id(m, prefix):
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
             for i in range(m.njnt)]
    hits = [i for i, n in enumerate(names) if n.startswith(prefix)]
    expect(len(hits) == 1, f"one joint named {prefix}*: {names}")
    return hits[0]


def body_id(m, name):
    i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
    expect(i >= 0, f"a body named {name}")
    return i


def zero_crossings(ts, qs, about):
    c = np.asarray(qs) - about
    idx = np.where(np.sign(c[:-1]) != np.sign(c[1:]))[0]
    return [ts[i] - c[i] * (ts[i + 1] - ts[i]) / (c[i + 1] - c[i])
            for i in idx]


def no_file(path, what):
    expect(not os.path.exists(path), f"{what}: nothing written ({path})")
    stem = os.path.splitext(path)[0]
    expect(not os.path.exists(stem + "_meshes"),
           f"{what}: no meshes folder written")


def refused(d, contains, method, **params):
    try:
        d.call(method, **params)
    except Refused as e:
        expect(contains in str(e), f"{method} refused, saying {contains!r}: {e}")
        return str(e)
    raise AssertionError(f"{method} {params} was not refused")


# --- the pendulum ---------------------------------------------------------

def pendulum(d, out):
    d.call("new_project")
    d.call("add_part", name="base")
    steel(d, box(d, [-20, -20, 10], [40, 40, 20], name="Block"))
    frame(d, "pivot", [0, 0, 0], [0, 1, 0], [1, 0, 0])
    d.call("add_part", name="bar")
    steel(d, box(d, [-5, -5, -100], [10, 10, 100], name="Bar"))
    frame(d, "pivot", [0, 0, 0], [0, 1, 0], [1, 0, 0])
    d.call("add_assembly", name="pendulum")
    g = d.call("add_occurrence", part="base", fixed=True)["id"]
    b = d.call("add_occurrence", part="bar")["id"]
    start = math.radians(2.0)
    d.call("add_mate", type="revolute", name="hinge",
           a={"occurrence": g, "frame": "pivot"},
           b={"occurrence": b, "frame": "pivot"},
           flipped=False, rotation_deg=2.0)
    bar = [o for o in d.call("mass_properties")["occurrences"]
           if o["occurrence"] == b][0]
    m = bar["mass_g"] / 1e3
    c = np.array(bar["center_of_mass_mm"]) / 1e3
    icm = np.array(bar["inertia_g_mm2"]) * 1e-9
    axis = np.array([0.0, 1.0, 0.0])
    dist = math.hypot(c[0], c[2])
    i_pivot = axis @ icm @ axis + m * dist ** 2
    expected = 2 * math.pi * math.sqrt(i_pivot / (m * 9.81 * dist))

    def period(path, qpos0=None):
        mm = mujoco.MjModel.from_xml_path(path)
        dd = mujoco.MjData(mm)
        if qpos0 is not None:
            dd.qpos[0] = qpos0
        ts, qs = [], []
        while dd.time < 4.0 * expected:
            mujoco.mj_step(mm, dd)
            ts.append(dd.time)
            qs.append(dd.qpos[0])
        z = zero_crossings(ts, qs, 0.0)
        expect(len(z) >= 4, f"{path} swings: {z}")
        return 2 * float(np.mean(np.diff(z)))

    xml = os.path.join(out, "pendulum.xml")
    r = d.call("export_mjcf", path=xml)
    expect(r["bodies"] == 1 and r["joints"] == 1,
           f"one moving body on one joint: {r}")
    mm = mujoco.MjModel.from_xml_path(xml)
    j = joint_id(mm, "hinge")
    expect(abs(mm.qpos0[j] - start) < 1e-9,
           f"the joint's coordinate is the mate's value: {mm.qpos0[j]}")
    t_mjcf = period(xml)
    err = abs(t_mjcf - expected) / expected
    print(f"  pendulum: MJCF period {t_mjcf:.5f} s against "
          f"2 pi sqrt(I/(m g d)) = {expected:.5f} s ({100 * err:.3f} %)")
    expect(err < 0.005, "the MJCF pendulum's period within 0.5 %")

    urdf = os.path.join(out, "pendulum.urdf")
    r = d.call("export_urdf", path=urdf)
    expect(r["links"] == 2 and r["joints"] == 1, f"two links, one joint: {r}")
    mu = mujoco.MjModel.from_xml_path(urdf)
    du = mujoco.MjData(mu)
    du.qpos[0] = start
    mujoco.mj_forward(mu, du)
    dm = mujoco.MjData(mm)
    mujoco.mj_forward(mm, dm)
    gap = np.linalg.norm(du.xipos[-1] - dm.xipos[-1])
    expect(gap < 1e-9, f"the URDF at the mate's value stands where the "
                       f"MJCF starts: {gap} m apart")
    t_urdf = period(urdf, start)
    print(f"  pendulum: URDF period {t_urdf:.5f} s "
          f"({100 * abs(t_urdf - t_mjcf) / t_mjcf:.4f} % from the MJCF's)")
    expect(abs(t_urdf - t_mjcf) / t_mjcf < 1e-3,
           "the URDF pendulum swings as the MJCF one")
    return g, b


# --- the four-bar -------------------------------------------------------------

def link(d, name, length, z, frames):
    """A bar along X from 0 to `length`, at height z (its own layer, so the
    links pass over each other), with joint frames on Z."""
    d.call("add_part", name=name)
    steel(d, box(d, [-4, -4, z], [length + 8, 8, 4], name=name))
    for fname, x in frames.items():
        frame(d, fname, [x, 0, 0], [0, 0, 1], [1, 0, 0])


def four_bar(d, out):
    d.call("new_project")
    link(d, "ground", 100, -20, {"p0": 0, "p1": 100})
    link(d, "crank", 30, -14, {"p0": 0, "p1": 30})
    link(d, "coupler", 90, -8, {"p0": 0, "p1": 90})
    link(d, "rocker", 60, -2, {"p0": 0, "p1": 60})
    d.call("add_assembly", name="linkage")
    g = d.call("add_occurrence", part="ground", fixed=True)["id"]
    c = d.call("add_occurrence", part="crank")["id"]
    k = d.call("add_occurrence", part="coupler")["id"]
    r = d.call("add_occurrence", part="rocker")["id"]

    def joint(name, a, fa, b, fb, rot):
        return d.call("add_mate", type="revolute", name=name,
                      a={"occurrence": a, "frame": fa},
                      b={"occurrence": b, "frame": fb},
                      flipped=False, rotation_deg=math.degrees(rot))
    crank = joint("main bearing", g, "p0", c, "p0", 1.2)["id"]
    joint("crank pin", c, "p1", k, "p0", -0.8)
    joint("rocker pin", k, "p1", r, "p1", 1.0)
    last = joint("rocker pivot", g, "p1", r, "p0", 1.0)
    expect(last["errored_mates"] == 0, f"the linkage closes: {last}")
    at = math.degrees([m for m in d.call("list_mates")["mates"]
                       if m["id"] == crank][0]["rotation"])
    d.call("add_motion_study", name="turn", driver=crank,
           **{"from": at, "to": at + 60.0, "samples": 13,
              "check_clash": False})

    # The coupler's centre of mass, in its part's frame: what both sides
    # trace.
    occs = {o["id"]: o for o in d.call("list_occurrences")["occurrences"]}
    km = [o for o in d.call("mass_properties")["occurrences"]
          if o["occurrence"] == k][0]
    local = to_local(occs[k], np.array(km["center_of_mass_mm"]))

    xml = os.path.join(out, "four_bar.xml")
    res = d.call("export_mjcf", path=xml, drivers="velocity")
    expect(res["actuators"] == 1, f"the study's driver is an actuator: {res}")
    expect(res["equalities"] == 2,
           f"the loop closes as two connects on one revolute: {res}")
    mm = mujoco.MjModel.from_xml_path(xml)
    mm.opt.gravity[:] = 0.0
    dd = mujoco.MjData(mm)
    jc = joint_id(mm, f"main_bearing_{crank}")
    kb = body_id(mm, "coupler")
    w = 0.5  # rad/s: slow, so the loop is followed quasi-statically
    dd.ctrl[0] = w
    samples = []
    next_t = 0.1
    while dd.time < 1.6:
        mujoco.mj_step(mm, dd)
        if dd.time >= next_t:
            samples.append((float(dd.qpos[mm.jnt_qposadr[jc]]),
                            dd.xpos[kb].copy() * 1e3))
            next_t += 0.1
    expect(samples[-1][0] - samples[0][0] > 0.5,
           f"the crank turns: {samples[0][0]} -> {samples[-1][0]}")
    worst = 0.0
    for angle, point in samples:
        d.call("set_mate", id=crank, rotation_deg=math.degrees(angle))
        o = {x["id"]: x for x in
             d.call("list_occurrences")["occurrences"]}[k]
        app = to_world(o, local)
        worst = max(worst, float(np.linalg.norm(app - point)))
    print(f"  four-bar: coupler path within {worst:.4f} mm of the app's "
          f"over {len(samples)} samples ({100 * worst / 30:.4f} % of the "
          f"30 mm crank)")
    expect(worst < 0.002 * 30, "the coupler's path within 0.2 % of the crank")

    urdf = os.path.join(out, "four_bar.urdf")
    res = d.call("export_urdf", path=urdf)
    loops = [n for n in res["not_mapped"]
             if n["kind"] == "mate" and "closes a loop" in n["why"]]
    expect(len(loops) == 1, f"the URDF lists its loop-closing mate: "
                            f"{res['not_mapped']}")
    mujoco.MjModel.from_xml_path(urdf)
    print(f"  four-bar: the URDF loads; {loops[0]['name']!r} not held "
          f"(a tree)")


def quat_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def placement(o):
    t = o["transform"]
    return quat_matrix(t["orientation"]), np.array(t["position"])


def to_local(o, p):
    r, t = placement(o)
    return r.T @ (p - t)


def to_world(o, p):
    r, t = placement(o)
    return r @ p + t


# --- springs --------------------------------------------------------------

def settle(path, seconds):
    mm = mujoco.MjModel.from_xml_path(path)
    dd = mujoco.MjData(mm)
    while dd.time < seconds:
        mujoco.mj_step(mm, dd)
    return mm, dd


def springs(d, out):
    d.call("new_project")
    d.call("add_part", name="frame")
    steel(d, box(d, [-20, -20, 60], [40, 40, 20], name="Head"))
    frame(d, "rail", [0, 0, 0], [0, 0, 1], [1, 0, 0])
    d.call("add_part", name="carriage")
    steel(d, box(d, [-20, -20, 0], [40, 40, 20], name="Weight"))
    frame(d, "rail", [0, 0, 0], [0, 0, 1], [1, 0, 0])
    d.call("add_assembly", name="spring mass")
    g = d.call("add_occurrence", part="frame", fixed=True)["id"]
    c = d.call("add_occurrence", part="carriage")["id"]
    slide = d.call("add_mate", type="slider", name="slide",
                   a={"occurrence": g, "frame": "rail"},
                   b={"occurrence": c, "frame": "rail"}, flipped=False,
                   offset=-20.0)["id"]
    d.call("add_spring", kind="spring", name="coil",
           a={"occurrence": g, "point_mm": [0, 0, 60]},
           b={"occurrence": c, "point_mm": [0, 0, 20]},
           free_length_mm=60.0, rate_n_per_mm=0.5, wire_d_mm=1.0,
           coil_d_mm=10.0, coils=10.0)
    d.call("add_spring", kind="damper", name="damper",
           a={"occurrence": g, "point_mm": [0, 12, 60]},
           b={"occurrence": c, "point_mm": [0, 12, 20]},
           damping_n_s_per_mm=0.01, body_d_mm=8.0, body_length_mm=40.0,
           rod_d_mm=3.0)
    eq = d.call("spring_equilibrium", gravity=True)
    want = [x for x in eq["rest"]["coordinates"]
            if x["mate"] == slide][0]["value"]
    xml = os.path.join(out, "spring_mass.xml")
    res = d.call("export_mjcf", path=xml)
    expect(res["tendons"] == 2, f"the spring and the damper: {res}")
    mm, dd = settle(xml, 4.0)
    got = dd.qpos[mm.jnt_qposadr[joint_id(mm, "slide")]] * 1e3
    print(f"  spring-mass: settles at {got:.4f} mm, spring_equilibrium "
          f"{want:.4f} mm ({abs(got - want):.4f} mm apart)")
    expect(abs(got - want) < 0.05, "the slider settles within 0.05 mm")

    # A hinged arm, horizontal, its weight held by a torsion spring.
    d.call("new_project")
    d.call("add_part", name="post")
    steel(d, box(d, [-10, 10, -10], [20, 20, 20], name="Post"))
    frame(d, "pivot", [0, 0, 0], [0, 1, 0], [1, 0, 0])
    d.call("add_part", name="arm")
    steel(d, box(d, [0, -5, -5], [100, 10, 10], name="Arm"))
    steel(d, box(d, [80, -10, -10], [20, 20, 20], name="Weight"))
    frame(d, "pivot", [0, 0, 0], [0, 1, 0], [1, 0, 0])
    d.call("add_assembly", name="torsion arm")
    p = d.call("add_occurrence", part="post", fixed=True)["id"]
    a = d.call("add_occurrence", part="arm")["id"]
    hinge = d.call("add_mate", type="revolute", name="hinge",
                   a={"occurrence": p, "frame": "pivot"},
                   b={"occurrence": a, "frame": "pivot"},
                   flipped=False, rotation_deg=0.0)["id"]
    d.call("add_spring", kind="torsion", name="coil", mate=hinge,
           rate_n_mm_per_rad=20000.0, free_angle_deg=-10.0,
           wire_d_mm=2.0, coil_d_mm=12.0, coils=5.0)
    eq = d.call("spring_equilibrium", gravity=True)
    want = [x for x in eq["rest"]["coordinates"]
            if x["mate"] == hinge][0]["value"]
    xml = os.path.join(out, "torsion.xml")
    d.call("export_mjcf", path=xml)
    mm = mujoco.MjModel.from_xml_path(xml)
    # Nothing damps the hinge but MuJoCo's own: give it some to settle.
    j = joint_id(mm, "hinge")
    mm.dof_damping[mm.jnt_dofadr[j]] = 0.05
    dd = mujoco.MjData(mm)
    while dd.time < 6.0:
        mujoco.mj_step(mm, dd)
    got = math.degrees(dd.qpos[mm.jnt_qposadr[j]])
    print(f"  torsion arm: settles at {got:.4f} deg, spring_equilibrium "
          f"{want:.4f} deg ({abs(got - want):.4f} deg apart)")
    expect(abs(got - want) < 0.05, "the arm settles within 0.05 degrees")


# --- gears ---------------------------------------------------------------

def disc(d, name, r, z):
    d.call("add_part", name=name)
    steel(d, cylinder(d, [0, 0, z], "z", r, 4, name=name))
    frame(d, "axis", [0, 0, 0], [0, 0, 1], [1, 0, 0])


def gears(d, out):
    d.call("new_project")
    d.call("add_part", name="plate")
    steel(d, box(d, [-60, -60, -30], [160, 120, 5], name="Plate"))
    frame(d, "a", [0, 0, 0], [0, 0, 1], [1, 0, 0])
    frame(d, "b", [60, 0, 0], [0, 0, 1], [1, 0, 0])
    disc(d, "small", 20, 0)
    disc(d, "large", 38, 6)
    disc(d, "sun", 14, 12)
    disc(d, "ring", 40, 18)
    disc(d, "carrier", 30, 24)
    d.call("add_assembly", name="trains")
    p = d.call("add_occurrence", part="plate", fixed=True)["id"]

    def on(part, at):
        o = d.call("add_occurrence", part=part)["id"]
        return d.call("add_mate", type="revolute", name=part,
                      a={"occurrence": p, "frame": at},
                      b={"occurrence": o, "frame": "axis"},
                      flipped=False)["id"]
    small, large = on("small", "a"), on("large", "b")
    sun, ring, carrier = on("sun", "a"), on("ring", "a"), on("carrier", "a")
    d.call("add_relation", type="gear", a=small, b=large, teeth_a=20,
           teeth_b=38, name="pair")
    d.call("add_relation", type="epicyclic", sun=sun, ring=ring,
           carrier=carrier, teeth_sun=14, teeth_ring=40, name="train")
    for m in (small, sun):
        d.call("add_motion_study", driver=m, **{"from": 0.0, "to": 90.0,
                                               "samples": 5,
                                               "check_clash": False})
    xml = os.path.join(out, "gears.xml")
    res = d.call("export_mjcf", path=xml, drivers="velocity")
    expect(res["actuators"] == 2 and res["tendons"] == 1,
           f"two drives, the epicyclic as a tendon: {res}")
    mm = mujoco.MjModel.from_xml_path(xml)
    dd = mujoco.MjData(mm)
    dd.ctrl[:] = [1.0, 2.0]
    while dd.time < 1.0:
        mujoco.mj_step(mm, dd)

    def v(name):
        return dd.qvel[mm.jnt_dofadr[joint_id(mm, name)]]
    ws, wl = v(f"small_{small}"), v(f"large_{large}")
    gear_err = abs(wl / ws - (-20 / 38))
    wsun, wring, wcar = v(f"sun_{sun}"), v(f"ring_{ring}"), \
        v(f"carrier_{carrier}")
    willis = abs(14 * wsun + 40 * wring - 54 * wcar) / (14 * abs(wsun))
    print(f"  gears: ratio {wl / ws:.6f} against {-20 / 38:.6f} "
          f"({gear_err:.2e}); Willis off by {willis:.2e} of the sun's term")
    expect(gear_err < 1e-4, "the gear keeps its ratio within 1e-4")
    expect(willis < 1e-4, "the epicyclic keeps Willis within 1e-4")


# --- sub-assemblies ------------------------------------------------------

def subassemblies(d, out):
    """A unit (a housing and a crank on a revolute) placed twice: rigid, it
    is one body with the ground; flexible, its crank moves on a joint named
    by its path, and a chain from the top's drive couples them."""
    d.call("new_project")
    d.call("add_part", name="housing")
    steel(d, box(d, [-40, -5, -5], [8, 10, 10], name="Housing"))
    frame(d, "axis", [0, 0, 0], [0, 0, 1], [1, 0, 0])
    d.call("add_part", name="crank")
    steel(d, box(d, [2, -2, 6], [28, 4, 4], name="Crank"))
    frame(d, "axis", [0, 0, 0], [0, 0, 1], [1, 0, 0])
    d.call("add_assembly", name="crank unit")
    ho = d.call("add_occurrence", part="housing", fixed=True)["id"]
    co = d.call("add_occurrence", part="crank")["id"]
    inner = d.call("add_mate", type="revolute", name="crank",
                   a={"occurrence": ho, "frame": "axis"},
                   b={"occurrence": co, "frame": "axis"}, flipped=False)["id"]
    d.call("add_assembly", name="machine")
    fo = d.call("add_occurrence", part="housing", fixed=True,
                name="frame")["id"]
    do = d.call("add_occurrence", part="crank", name="drive")["id"]
    drive = d.call("add_mate", type="revolute", name="drive",
                   a={"occurrence": fo, "frame": "axis"},
                   b={"occurrence": do, "frame": "axis"}, flipped=False)["id"]
    d.call("add_occurrence", part="crank unit", name="rigid", fixed=True,
           transform={"position": [0, 100, 0]})
    unit = d.call("add_occurrence", part="crank unit", name="unit",
                  fixed=True, flexible=True,
                  transform={"position": [100, 0, 0]})["id"]
    d.call("add_relation", type="chain", a=drive, b=inner, b_path=[unit],
           ratio=1.0, name="drive to crank")
    xml = os.path.join(out, "machine.xml")
    r = d.call("export_mjcf", path=xml)
    merged = {m["body"]: m["occurrences"] for m in r["merged"]}
    expect(r["bodies"] == 2 and r["equalities"] == 1,
           f"the drive and the unit's crank move, coupled: {r}")
    expect("rigid" in merged["world"] and "unit" in merged["world"],
           f"the rigid unit and the flexible one's housing are grounded: "
           f"{merged}")
    expect(any(v == ["unit/crank"] for v in merged.values()),
           f"the flexible unit's crank is a body, named by its path: "
           f"{merged}")
    mm = mujoco.MjModel.from_xml_path(xml)
    dd = mujoco.MjData(mm)
    dd.qvel[mm.jnt_dofadr[joint_id(mm, f"drive_{drive}")]] = 1.0
    while dd.time < 0.5:
        mujoco.mj_step(mm, dd)
    a = dd.qpos[mm.jnt_qposadr[joint_id(mm, f"drive_{drive}")]]
    b = dd.qpos[mm.jnt_qposadr[joint_id(mm, f"crank_{unit}_{inner}")]]
    print(f"  sub-assemblies: the rigid unit grounded, the flexible unit's "
          f"crank at {b:.5f} rad as the drive turns to {a:.5f}")
    expect(a > 0.1 and abs(a - b) < 1e-4,
           "the chain turns the inner crank with the drive")


# --- refusals ----------------------------------------------------------------

def refusals(d, out):
    d.call("new_project")
    d.call("add_part", name="block")
    steel(d, box(d, [0, 0, 0], [10, 10, 10], name="Block"))
    path = os.path.join(out, "refused.xml")
    refused(d, "assembly", "export_mjcf", path=path)
    no_file(path, "a part tab")
    d.call("add_assembly", name="loose")
    blk = d.call("add_occurrence", part="block")["id"]
    refused(d, "floating: true", "export_mjcf", path=path)
    no_file(path, "nothing grounded")
    refused(d, "hull, none", "export_mjcf", path=path, collision="decompose")
    no_file(path, "collision decompose")
    refused(d, "position, velocity, none", "export_mjcf", path=path,
            drivers="torque")
    refused(d, "hull, none", "export_urdf", path=path, collision="exact")
    refused(d, "timestep_s", "export_mjcf", path=path, timestep_s=0.0)
    no_file(path, "a bad timestep")
    r = d.call("export_mjcf", path=path, floating=True)
    expect(r["joints"] == 1 and os.path.exists(path),
           f"floating: the loose block on a free joint: {r}")
    mujoco.MjModel.from_xml_path(path)
    u = os.path.join(out, "floating.urdf")
    d.call("export_urdf", path=u, floating=True)
    mujoco.MjModel.from_xml_path(u)
    print("  refusals: a part, nothing grounded, decompose, an unknown "
          "driver, a bad timestep; each wrote nothing")

    # A hole the assembly cuts through the block: its mesh is the block as
    # the assembly has it, not as its part was designed.
    d.call("add_assembly_cut", kind="hole", name="bore", diameter_mm=4.0,
           face={"occurrence": blk, "point_mm": [5, 5, 10]})
    cut = d.call("mass_properties")["total"]["volume_mm3"]
    expect(cut < 1000.0 - 100.0, f"the assembly cuts the block: {cut}")
    r = d.call("export_mjcf", path=path, floating=True)
    mm = mujoco.MjModel.from_xml_path(path)
    meshes = os.listdir(r["meshes_dir"])
    expect(len(meshes) == 1, f"one mesh: {meshes}")
    vol = stl_volume(os.path.join(r["meshes_dir"], meshes[0])) * 1e9
    print(f"  assembly cut: the exported block holds {vol:.2f} mm^3, the "
          f"assembly's {cut:.2f} mm^3, the part's 1000")
    expect(abs(vol - cut) < 0.01 * cut, "the mesh is the cut block")


def stl_volume(path):
    """A binary STL's enclosed volume, in its own units cubed."""
    with open(path, "rb") as f:
        data = f.read()
    n = int.from_bytes(data[80:84], "little")
    tris = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype(
        [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"]
    tris = tris.astype(np.float64)
    return abs(np.einsum("ij,ij->i", tris[:, 0],
                         np.cross(tris[:, 1], tris[:, 2])).sum() / 6.0)


# --- the woodcutter (slow) -----------------------------------------------------

def woodcutter(d, out, port):
    gen = os.path.join(os.path.dirname(HERE), "generators", "woodcutter")
    sys.path.insert(0, gen)
    sys.path.insert(0, os.path.dirname(gen))
    spec = importlib.util.spec_from_file_location(
        "woodcutter_build", os.path.join(gen, "build.py"))
    wc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(wc)
    S, P = wc.S, wc.P
    d.call("new_project")
    seed = subprocess.run(
        [sys.executable, os.path.join(os.path.dirname(gen), "print_coupon.py"),
         "--port", str(port), "--seed"], capture_output=True, text=True,
        timeout=300)
    expect(seed.returncode == 0, f"the profiles seed: {seed.stderr}")
    proc = {"profile": "K5 PLA on P1S"}
    mat = d.call("describe", area="materials")["materials"]["pla"]
    strength = {k: mat[k] for k in ("yield_mpa", "interlayer_mpa")}
    s0 = S.solve(120.0, 0.0, 0.0, strength)
    gap = d.call("print_allowance", kind="gap", size_mm=s0["d_rod"],
                 **proc)["allowance_mm"]
    press = d.call("print_allowance", kind="press", size_mm=s0["d_pin"],
                   **proc)["allowance_mm"]
    s = S.solve(120.0, gap, press, strength)
    S.layout(s, s["hub_floor"], s["bird_base_pressure"])
    for name, fn, *a in wc.PARTS:
        if fn is P.build_cam:
            a = a + [s[f"{a[0]}_base"]]
        wc.build_part(d, name, proc, "pla", fn, s, *a)
    o, m, rel, _ = wc.build_assembly(d, s)
    wc.add_study(d, m, "one crank turn", 0.0, 360.0, 49, s["g"] / 5.0)
    xml = os.path.join(out, "woodcutter.xml")
    res = d.call("export_mjcf", path=xml, drivers="velocity")
    kinds = {}
    for n in res["not_mapped"]:
        if n["kind"] == "relation":
            kinds.setdefault(n["why"].split(" ")[1], []).append(n["name"])
    print(f"  woodcutter: {res['bodies']} bodies, {res['joints']} joints, "
          f"{res['equalities']} equalities, {len(res['not_mapped'])} not "
          f"mapped; relations left out: {kinds}")
    expect(any("contact" in n["why"] for n in res["not_mapped"]
               if n["kind"] == "relation"),
           f"its contact relations are named: {res['not_mapped']}")
    mm = mujoco.MjModel.from_xml_path(xml)
    dd = mujoco.MjData(mm)
    dd.ctrl[0] = 2 * math.pi  # one crank turn a second
    energy = []
    mm.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    while dd.time < 2.0:
        mujoco.mj_step(mm, dd)
        expect(np.all(np.isfinite(dd.qpos)), f"no NaN at {dd.time} s")
        energy.append(dd.energy[0] + dd.energy[1])
    warned = [w for w in range(len(dd.warning)) if dd.warning[w].number > 0]
    expect(not warned, f"no MuJoCo warning: "
                       f"{[(w, dd.warning[w].number) for w in warned]}")
    spread = max(energy) - min(energy)
    print(f"  woodcutter: 2 s at one turn a second, energy within "
          f"{spread:.4f} J, no warning")
    expect(spread < 10.0, f"bounded energy: {spread} J")


def main():
    args = sys.argv[1:]
    slow = "--woodcutter" in args
    args = [a for a in args if a != "--woodcutter"]
    out = tempfile.mkdtemp(prefix="lobole_mjcf_")
    if args and args[0] == "--port":
        port = int(args[1])
        d = Client(port=port)
        run(d, out, port, slow)
        return 0
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    with launch(args[0], env=env) as app:
        run(app.client, out, app.port, slow)
    return 0


def run(d, out, port, slow):
    print(f"mjcf_export_smoke: mujoco {mujoco.__version__}, files in {out}")
    if slow:
        woodcutter(d, out, port)
    else:
        pendulum(d, out)
        four_bar(d, out)
        springs(d, out)
        gears(d, out)
        subassemblies(d, out)
        refusals(d, out)
    print("mjcf_export_smoke: OK")


if __name__ == "__main__":
    sys.exit(main())
