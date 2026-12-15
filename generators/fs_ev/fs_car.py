# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 9 of the Formula Student EV (docs/plans/formula-student-ev.md): the
whole car, assembled in one project from every stage's own build functions.

Nothing here designs a system. Each stage's module designs it and each
stage's build functions model it; this module calls them into ONE document
and places the results:

- the suspension and the left corners: the corner stage's project
  (scratch/fs_ev/corner_on_suspension.lob, which is the suspension's project
  with the corners fastened to its left uprights) is the starting document,
  so its mates and motion studies come along;
- the right corners come with it: the corner stage places each left
  corner part again as a mirrored occurrence (corner_assembly.right_corner);
- the frame (stage_frame.build_frame), the accumulator (stage_accumulator's
  part builders and assemblies), the cockpit (stage_controls' builders), the
  wings (fs_aero.build_wing), the bodywork (fs_bodywork: undertray and
  diffuser, nose, sidepods) and a driver body (built here: Percy's points
  with a segmented 75 kg body).

The mass budget is stated here too: the allowance for what is not modelled
as a mass item of the accumulator, the groups `Car` is read in and its
targets as mass requirements; the app weighs them. The car's sub-stages
(stage_car_*.py, build.py) run it and stage_car.py merges their receipts.
"""
import copy
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S              # noqa: E402
import fs_frame as F             # noqa: E402
import fs_templates as T         # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")

# Suspension parts carry no material in the suspension's project (the
# kinematics did not need one): the car's materials, by part-name prefix.
SUSP_MATERIALS = [
    ("rack_", "steel"), ("lca_", "steel"), ("uca_", "steel"),
    ("tierod_", "steel"), ("pushrod_", "steel"), ("droplink_", "steel"),
    ("arb_", "steel"), ("rocker_", "aluminum_7075_t6"),
    ("damper_body_", "aluminum_6061_t6"), ("damper_shaft_", "steel"),
    ("damper_spring_", "steel"),
    ("upright_mach_", "aluminum_7075_t6"), ("motor_", "aluminum_6061_t6"),
    ("tab_", "steel_4130_normalized"),
]
# stand-ins the car hides: the suspension's frame stand-in (its pickups'
# brackets on a box frame) and its upright stand-ins, which the machined
# uprights replace
HIDDEN_PREFIX = ("chassis_front", "chassis_rear", "upright_FL", "upright_FR",
                 "upright_RL", "upright_RR")

CONTROLS_MATERIALS = {   # stage_controls.main's table (its parts' materials)
    "Steering wheel": "carbon_fibre", "Steering column": "steel",
    "Brake pedal": "aluminum_6082_t6", "Pedal box": "aluminum_6061_t6",
    "Master cylinder": "aluminum_6061_t6", "Brake reservoir": "plastic_black",
    "Brake reservoir hose": "rubber", "Balance bar": "steel",
    "Seat": "carbon_fibre",
    "Firewall insulator (FR4, driver side)": "fr4",
    "Firewall aluminium (TS side)": "aluminum_6061_t6",
    "Firewall grommets (split silicone, round the tubes)": "rubber",
    "Head restraint pad": "rubber",
    "Head restraint support": "aluminum_6061_t6",
    "Rack mount": "aluminum_6061_t6"}

def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def part_ids(d):
    return {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}


def set_part_material(d, part, material):
    d.call("set_active_part", part=part)
    n = len(d.call("get_state")["bodies"])
    for i in range(n):
        ok(d.call("set_material", body=i, material=material),
           f"{part} material")
    return n


# ---------------------------------------------------------------------------
# the design inputs, exactly as each stage computes them
def frame_graph():
    """stage_frame's graph: designed (its members at fs_frame_sizes.json's
    sizes), templates placed."""
    g = F.design()
    F.place_templates(g)
    return g


def stage_graph():
    """The graph the accumulator, controls and aero stages read (the same
    as frame_graph's now: the sizes are part of the design)."""
    g = F.design()
    F.place_templates(g)
    return g


# ---------------------------------------------------------------------------
def _systems_design():
    import fs_systems as SY
    return SY.design(stage_graph())


def systems_design():
    """fs_systems.design() on stage_graph()'s frame, designed once for
    every stage that reads it (S.code_memo: the car's sub-stages and the
    systems stage), not once a process (~40 s with the frame)."""
    return S.code_memo("fs_systems.design", _systems_design)


# ---------------------------------------------------------------------------
def import_from(d, stage, parts, out):
    """`parts` copied from stage `stage`'s saved project (`import_parts`,
    docs/modeling/README.md#importing-parts): read from its baked geometry,
    not built. A part the app had to build (its geometry stale, as after a
    geometry format bump) is named in `out["imported"][stage]["rebuilt"]`."""
    path = S.saved_project(stage)
    r = d.request("import_parts", {"path": str(path), "parts": list(parts)},
                  timeout=1800.0)
    if r.get("failed_features"):
        raise SystemExit(f"import from {stage}: {r['failed_features']}")
    out.setdefault("imported", {})[stage] = {
        "parts": len(r["parts"]),
        "rebuilt": [p["name"] for p in r["parts"] if p.get("rebuilt")]}
    return r


def build_frame(d, g, out):
    """stage_frame's `Frame`, imported from frame.lob; the document's first
    (empty) part goes, as the build renamed it to the frame."""
    first = d.call("list_parts")["parts"][0]
    import_from(d, "frame", ["Frame"], out)
    if first["name"] != "Frame" and first.get("type", "part") == "part":
        d.call("set_active_part", part=first["name"])
        if not d.call("get_state")["features"]:
            d.call("delete_part", part=first["name"])
    d.call("set_active_part", part="Frame")
    out["frame_build"] = {"members": len(g.members),
                          "bodies": len(d.call("get_state")["bodies"])}


def build_accumulator(d, g, out):
    """stage_accumulator's parts and its 'Accumulator' assembly (the TSAC
    box with its five segments, and the mounts)."""
    import stage_accumulator as SA
    rec_d = {}
    made, ms = SA.build_accumulator_parts(d, g, rec_d)
    SA.place_open(d)
    box = SA.place_box(d)
    SA.place_mounts(d, ms)
    d.call("add_assembly", name="Accumulator")
    d.call("set_active_part", part="Accumulator")
    box_id = SA.occ(d, "TSAC box", "TSAC box")
    SA.occ(d, "TSAC mounts", "TSAC mounts")
    # what the pack has that is not modelled, spread over its segments so
    # it sits where the cells are (docs/assemblies/README.md#mass-items)
    segs = [f"{box_id}/{box[k]}" for k in sorted(box)
            if k.startswith("seg")]
    for name, (g_, note) in NOT_MODELLED.items():
        ok(d.call("add_mass_item", name=name, mass_g=g_, basis="estimate",
                  note=note, spread_over=segs), name)
    out["accumulator_build"] = rec_d.get("parts_build")
    return ms


# what the model does not have (an ESTIMATE, not measured and not from a
# datasheet), held by the accumulator as a mass item: the TSAC's internal HV
# leads and busbars and the AMS's harness, which round 3's two envelopes
# carried as 1.1 kg of estimate and the split parts (one per purchase,
# fs_accumulator.electrical_items) do not. Every other allowance the car
# once carried is modelled now (the systems, the bodywork, the fasteners
# and tabs, the brake lines, the belts, the IA and its AIP).
NOT_MODELLED = {
    "TSAC internal HV leads, busbars and AMS harness": (
        700.0, "an estimate: round 3's envelopes carried 1.1 kg of it, the "
        "split parts carry none; spread over the segments"),
}


# ---------------------------------------------------------------------------
# the mass budget: the groups `Car` is read in, and its targets as mass
# requirements (docs/assemblies/README.md#mass-groups,
# docs/requirements/README.md#mass-budgets)
CORNER_PARTS = ("upright_mach", "motor", "bearings", "hub", "disc",
                "caliper", "rim", "tire", "wheelcentre", "Motor end cap")


def group_of(lf):
    """The mass group a leaf of `Car` is weighed in (None: ungrouped)."""
    import fs_systems as SY
    top = lf["path"][0] if lf["path"] else lf["occurrence"]
    part = lf["part"]
    if top.startswith("Frame"):
        return "frame"
    if top.startswith("susp_"):
        if SY.group_of(part) not in ("other", "fasteners"):
            # a systems part its motor carries (fs_systems on_motor):
            # its system's group, where it is placed notwithstanding
            return "systems: " + SY.group_of(part)
        if part.startswith(CORNER_PARTS):
            return "corners"
        return "suspension"
    for pre, g_ in (("Accumulator", "accumulator"), ("Cockpit", "controls"),
                    ("Aero", "aero"), ("Bodywork", "bodywork")):
        if top.startswith(pre):
            return g_
    if not lf["path"] and part.startswith("Firewall grommet"):
        return "controls"     # a run's grommet in the firewall, its seal
    if not lf["path"] and SY.group_of(part) not in ("other", "fasteners"):
        # a route's own part (docs/assemblies/routing.md#the-route-part),
        # placed in the car itself: its system's group by its name
        return "systems: " + SY.group_of(part)
    if top.startswith("Systems"):
        # the system's sub-assembly (fs_systems.GROUPS) names its group
        sub = lf["path"][1] if len(lf["path"]) > 1 else None
        if sub in SY.FOLDER_GROUP:
            return "systems: " + SY.FOLDER_GROUP[sub]
        return "systems: " + SY.group_of(part)
    return None


def mass_groups(d, asm="Car"):
    """`asm`'s mass groups (set_mass_groups): every leaf's group
    (`group_of`), each named by the occurrence nearest it up the tree that
    holds no leaf of another group, so a suspension is one member and its
    corners' parts members of their own. What no group holds (a fastener
    a joint between two of the car's placements put in the car itself)
    is `ungrouped`. Returns {group name: id}."""
    import fs_tree as TR
    parts = d.call("list_parts")["parts"]
    by_id = {p["id"]: p["name"] for p in parts}
    kinds = {p["name"]: p["type"] for p in parts}
    refs = {p["name"] for p in parts if p.get("reference")}
    tree = {}
    for lf in TR.leaves(d, asm, by_id, kinds):
        if lf["part"] in refs:
            continue                  # weighs nothing (the Skeleton)
        node = tree
        for i in lf["ids"][:-1]:
            node = node.setdefault(i, {})
        node[lf["ids"][-1]] = group_of(lf)
    members = {}

    def count(node, n):
        if not isinstance(node, dict):
            n[node] = n.get(node, 0) + 1
        else:
            for v in node.values():
                count(v, n)
        return n

    def walk(node, chain, held):
        # name a node for its group where every leaf under it is that
        # group's; where they differ, name it for its most numerous one
        # and go down to the rest
        for k, v in node.items():
            c = chain + (k,)
            n = count(v, {})
            if set(n) == {held}:
                continue
            if None in n:
                if held is not None or not isinstance(v, dict):
                    raise SystemExit(f"{asm} leaf chain {c}: ungrouped "
                                     f"leaves under a grouped one")
                walk(v, c, None)
                continue
            top_ = max(n, key=n.get)
            if top_ != held:
                members.setdefault(top_, []).append(c)
            if len(n) > 1:
                walk(v, c, top_)
    walk(tree, (), None)
    names = sorted(members)
    d.call("set_active_part", part=asm)
    ok(d.call("set_mass_groups", groups=[
        {"name": n, "members": ["/".join(str(i) for i in c)
                                for c in members[n]]} for n in names]),
       "mass groups")
    return {g_["name"]: g_["id"]
            for g_ in d.call("get_mass_groups")["groups"]}


def mass_budget(d, groups, with_driver):
    """The car's targets (fs_spec.TARGET) and the accumulator's budget as
    requirements the app checks: the car's mass without its driver, the
    frame's and the pack's groups, the centre of mass with the driver (its
    height, and x for the front axle's share at static ride height).
    Returns their ids by key."""
    import fs_frame_beam as FB
    T_ = S.TARGET
    wb = S.WHEELBASE_MM
    lo, hi = T_["front_weight_pct"]
    rows = [
        ("car_mass", "mass budget: the car without its driver",
         {"kind": "mass", "document": "Car"},
         {"kind": "at_most", "value": 1000.0 * T_["car_mass_kg"]},
         "fs_spec.TARGET car_mass_kg"),
        ("frame_mass", "mass budget: the frame and what is welded to it",
         {"kind": "mass", "document": "Car", "group": groups["frame"]},
         {"kind": "at_most", "value": 1000.0 * T_["frame_mass_kg"]},
         "fs_spec.TARGET frame_mass_kg"),
        ("accumulator_mass", "mass budget: the accumulator",
         {"kind": "mass", "document": "Car",
          "group": groups["accumulator"]},
         {"kind": "at_most", "value": 1000.0 * FB.TSAC_KG},
         "the frame's EV 5.5.8 case carries at least the pack as built "
         "(fs_frame_beam.TSAC_KG)"),
        ("cog_height", "centre of mass height with the driver",
         {"kind": "centre_of_mass", "document": with_driver, "axis": "z"},
         {"kind": "at_most", "value": T_["cog_height_mm"]},
         "fs_spec.TARGET cog_height_mm, at static ride height"),
        ("cog_x", f"centre of mass x with the driver: {lo:g}-{hi:g} % "
         "on the front axle",
         {"kind": "centre_of_mass", "document": with_driver, "axis": "x"},
         {"kind": "within", "min": wb * (1 - hi / 100.0),
          "max": wb * (1 - lo / 100.0)},
         "fs_spec.TARGET front_weight_pct: front = (wheelbase - x) / "
         "wheelbase, x from the front axle"),
    ]
    docs = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    out = {}
    for key, name, meas, bound, src in rows:
        meas = dict(meas, document=docs[meas["document"]])
        out[key] = ok(d.call("add_requirement", name=name, measure=meas,
                             bound=bound, source=src), name)["id"]
    return out


def frame_assembly(d, g_frame, out):
    """The frame and the accumulator's weld-on tabs (frame parts; built by
    fs_accumulator.build_tab inside build_accumulator, placed from the
    frame's graph as stage_frame does)."""
    import fs_accumulator as A
    ms, _, _ = A.mounts(g_frame)
    d.call("add_assembly", name="Frame (car)")
    d.call("set_active_part", part="Frame (car)")
    ok(d.call("add_occurrence", part="Frame", name="Frame", fixed=True),
       "frame")
    for m in ms:
        ok(d.call("add_occurrence", part=A.tab_part(m["tab"]),
                  name="Tab " + m["name"], fixed=True, transform={
                      "position": [float(v) for v in m["position"]],
                      "orientation": [float(v) for v in m["orientation"]]}),
           "tab")
    out["frame_tabs"] = len(ms)


def controls_design(g):
    """stage_controls.main's design glue (fs_controls.cockpit)."""
    import fs_controls as C
    return C.cockpit(g)


def build_controls(d, g, out):
    st, pd, se, fw, hr, rm = controls_design(g)
    import_from(d, "controls", list(CONTROLS_MATERIALS), out)
    import fs_controls as C
    import fs_systems as SY
    for pn, mat in CONTROLS_MATERIALS.items():
        set_part_material(d, pn, mat)
        C.body_materials(d, pn)
        if pn.startswith("Firewall"):      # T 7.2.3's covers too
            SY.set_service(d, pn, mat, SY.SILICONE_SERVICE
                           if pn.startswith("Firewall grommets") else None)
    d.call("add_assembly", name="Cockpit (car)")
    d.call("set_active_part", part="Cockpit (car)")
    for pn in CONTROLS_MATERIALS:
        ok(d.call("add_occurrence", part=pn, name=pn, fixed=True), pn)
    # the second circuit's cylinder, reservoir and feed hose
    for pn in C.TWICE:
        ok(d.call("add_occurrence", part=pn, name=pn + " 2", fixed=True,
                  transform=C.second_placement(pn)), pn)
    out["controls"] = {"steering_wheel_centre_xz": st["W"],
                       "parts": list(CONTROLS_MATERIALS)}
    return st


def laid_up_kg():
    """{part: kg} the aero stage weighed as laid up (aero.json
    `laid_up`: its BOM over the shell studies' layups): the wings and the
    undertray."""
    lu = (S.read_stage_data("aero") or {}).get("laid_up") or {}
    return {k: r["kg"] for k, r in lu.items()
            if isinstance(r, dict) and r.get("kg")}


def weigh_laid_up(d, part):
    """The part weighs its laid-up mass (the shell studies that give it
    live in aero.lob, not here): each body's mass_g override its share
    by what it weighs solid. False where the aero stage gave none."""
    kg = laid_up_kg().get(part)
    if not kg:
        return False
    S.share_part_mass(d, part, 1000.0 * kg, by="mass")
    return True


def build_aero(d, out):
    import fs_aero as AE
    D = AE.design()
    import_from(d, "aero", list(D), out)
    for wn in D:
        set_part_material(d, wn, "carbon_fibre")
        weigh_laid_up(d, wn)
    d.call("add_assembly", name="Aero (car)")
    d.call("set_active_part", part="Aero (car)")
    for wn in D:
        ok(d.call("add_occurrence", part=wn, name=wn, fixed=True), wn)
    out["aero"] = {"wings": list(D)}
    return list(D)


BODY_PANELS = "Bodywork: panels"
BODY_SHELLS = "Bodywork: undertray, nose, sidepods"


# the coolant cover panels' layup (fs_bodywork.COOLANT_COVER_PANELS, and the
# sidepods' skins): faces
# of a 120 C-cure epoxy prepreg, Tg >= 120 C, rated 20 C under it; Rohacell
# IG-F core (to 130 C). The layup is specified for T 7.2.3; the rating is
# the class's, to confirm on the chosen prepreg's sheet
PANEL_SERVICE = (100.0, "120 C-cure epoxy prepreg faces (Tg >= 120 C, "
                 "service to Tg - 20 C) on Rohacell IG-F (to 130 C): the "
                 "layup specified, its class's rating; to confirm on the "
                 "chosen prepreg's sheet")


def build_bodywork(d, g, out):
    """fs_bodywork's undertray, nose, sidepods (CFRP), the body panels,
    the floor closeout and the panels' tabs, in 'Bodywork (car)' with the
    panels' screws and weld nuts. The undertray and the panels are
    weighed by their layup (mass overrides)."""
    import fs_bodywork as B
    DB = B.design(g)
    d.call("add_part", name="Undertray")
    d.call("set_active_part", part="Undertray")
    B.build_undertray(d, DB["undertray"])
    d.call("add_part", name="Nose")
    d.call("set_active_part", part="Nose")
    B.build_nose(d, DB["nose"])
    d.call("add_part", name="Sidepods")
    d.call("set_active_part", part="Sidepods")
    for sd in (1.0, -1.0):
        B.build_sidepod(d, DB["sidepod"], sd)
    parts = ["Undertray", "Nose", "Sidepods"]
    for pn in parts:
        set_part_material(d, pn, "carbon_fibre")
    if not weigh_laid_up(d, "Undertray"):
        # no laid-up mass from the aero stage: its layup by the zones
        S.share_part_mass(d, "Undertray", 1000.0 * B.undertray_layup_kg(
            DB["undertray"]), by="mass")
    rep = B.build_body_panels(d, DB, lambda dd, pn, mat:
                              set_part_material(dd, pn, mat))
    panels = B.body_parts(DB)
    # T 7.2.3's cover panels: their layup's rating on the part (fs_sight
    # reads it; a panel with none covers nothing)
    import fs_systems as SY
    for pn in panels:
        if pn.startswith(B.COOLANT_COVER_PANELS):
            SY.set_service(d, pn, rating=PANEL_SERVICE)
    # and the sidepods' skins, laid up the same (over the radiators: what
    # the driver's lines to the shield's top cross)
    SY.set_service(d, "Sidepods", rating=PANEL_SERVICE)
    # two sub-assemblies: the body panels (with their tabs, floor and
    # screws) and the aero bodies (undertray, nose, sidepods: their screws
    # come with the mounting round, fs_car_mount)
    d.call("add_assembly", name=BODY_PANELS)
    d.call("set_active_part", part=BODY_PANELS)
    for pn in panels:
        ok(d.call("add_occurrence", part=pn, name=pn, fixed=True), pn)
    n = B.place_fasteners(d, DB)
    d.call("add_assembly", name=BODY_SHELLS)
    d.call("set_active_part", part=BODY_SHELLS)
    for pn in parts:
        ok(d.call("add_occurrence", part=pn, name=pn, fixed=True), pn)
    d.call("add_assembly", name="Bodywork (car)")
    d.call("set_active_part", part="Bodywork (car)")
    for an, on in ((BODY_PANELS, "Body panels"),
                   (BODY_SHELLS, "Undertray, nose and sidepods")):
        ok(d.call("add_occurrence", part=an, name=on, fixed=True), an)
    parts += panels
    out["bodywork"] = {"parts": list(parts), "ride_z_mm": B.RIDE_Z,
                       "fasteners": n,
                       # (a round not made, or an edge left out of it,
                       # fails build_panel, naming the panel)
                       "panel_rounds": {k: {"rounded": v.get("rounded"),
                                            "edges": v.get("edges"),
                                            "reduced": v.get("reduced", {})}
                                        for k, v in rep.items()}}
    return list(parts)


def build_systems(d, g, out):
    """The systems round's parts (fs_systems.design, stage_systems'
    builder) in 'Systems (car)'. Returns the design and what was built
    (for the welds, which the car assembly makes once both the frame and
    the systems are placed in it)."""
    import stage_systems as SS
    D = systems_design()
    SS.BUILD_ERRORS.clear()
    built = SS.build_systems(d, D, log=lambda *a: None)
    out["systems"] = {"parts": len(D["parts"]),
                      "fasteners": len(D["fasteners"]),
                      "routes": len(D["routes"]),
                      # a body the app refused: the receipt's (they were
                      # collected and never reported: a part built empty)
                      "build_errors": list(SS.BUILD_ERRORS)}
    return D, built


# ---------------------------------------------------------------------------
# the driver
def _sphere(d, name, c, r):
    import fs_aero as AE
    AE.build_sphere(d, name, [float(v) for v in c], float(r))


def driver_points(L, st):
    """Percy's hip, shoulder and head (T 4.3), the pedal face, the steering
    wheel's grips: the joints of a seated 95th-percentile driver."""
    p = L["percy"]
    hip = np.array([p["hip"][0], 0.0, p["hip"][1]])
    sh = np.array([p["shoulder"][0], 0.0, p["shoulder"][1]])
    head = np.array([p["head"][0], 0.0, p["head"][1]])
    pedal = np.array([S.PEDAL_FACE_X, 0.0, S.PEDAL_FACE_Z])
    W = np.array([st["W"][0], 0.0, st["W"][1]])
    return hip, sh, head, pedal, W


def _knee(a, b, l1, l2, up):
    """The joint between a and b for segments l1, l2, bent toward `up`."""
    v = b - a
    dd = np.linalg.norm(v)
    u = v / dd
    x = (l1 ** 2 - l2 ** 2 + dd ** 2) / (2 * dd)
    h = math.sqrt(max(l1 ** 2 - x ** 2, 0.0))
    w = up - (up @ u) * u
    w /= np.linalg.norm(w)
    return a + u * x + w * h


DRIVER_SEGMENTS = {   # fractions of the body mass (Winter, "Biomechanics and
    #                   Motor Control of Human Movement", 4th ed., table 4.1;
    #                   "head" is the head and neck)
    "head": 0.081, "trunk": 0.497, "upper arm": 0.028, "forearm": 0.016,
    "hand": 0.006, "thigh": 0.100, "shank": 0.0465, "foot": 0.0145}


def driver_masses(d):
    """Each segment's body weighs its fraction of S.DRIVER_KG (a mass
    override); the neck shares the head's by volume."""
    rows = S.part_bodies(d, "Driver")
    seg = {}
    for b in rows:
        nm = "head" if b["name"] == "neck" else b["name"]
        hit = [k for k in DRIVER_SEGMENTS if nm.startswith(k)]
        if len(hit) != 1:
            raise SystemExit(f"Driver body {b['name']!r}: no segment")
        seg.setdefault(hit[0], []).append(b)
    for k, bs in seg.items():
        # a paired segment (L, R) is one fraction per side
        per = DRIVER_SEGMENTS[k] * S.DRIVER_KG * 1000.0
        sides = {b["name"][-1] for b in bs if b["name"][-2:] in (" L", " R")}
        for side in (sides or {None}):
            grp = [b for b in bs if side is None or b["name"].endswith(
                " " + side)]
            v = sum(b["volume_mm3"] for b in grp)
            for b in grp:
                S._override(d, "Driver", b["body"],
                            mass_g=per * b["volume_mm3"] / v)
    tot = d.call("mass_properties", part="Driver")["total"]["mass_g"]
    if abs(tot - S.DRIVER_KG * 1000.0) > 1.0:
        raise SystemExit(f"Driver weighs {tot} g, not {S.DRIVER_KG} kg")


def build_driver(d, L, st, out):
    """'Driver': a body per segment, sized on Percy (hip/shoulder discs
    200 mm, helmet 300 mm) so it sits where the template does. Its mass is
    set per segment (DRIVER_SEGMENTS x 75 kg, driver_masses); the app's
    own material on it is only for its look."""
    hip, sh, head, pedal, W = driver_points(L, st)
    d.call("add_part", name="Driver")
    d.call("set_active_part", part="Driver")
    bodies = {}
    rod = T.rod
    rod(d, "trunk", hip, sh, 100.0)
    bodies["trunk"] = "trunk"
    _sphere(d, "head", head, 150.0)
    rod(d, "neck", sh, head + np.array([0, 0, -140.0]), 55.0)
    reach = np.linalg.norm(pedal - hip)
    for sgn, side in ((1.0, "L"), (-1.0, "R")):
        dy = np.array([0.0, sgn * 95.0, 0.0])
        h = hip + dy
        ball = pedal + dy + np.array([30.0, 0.0, 0.0])
        lt = ls = reach / 2.0 + 12.0          # a slight knee bend
        knee = _knee(h, ball, lt, ls, np.array([0, 0, 1.0]))
        rod(d, f"thigh {side}", h, knee, 72.0)
        rod(d, f"shank {side}", knee, ball + np.array([20.0, 0, -40.0]),
            48.0)
        rod(d, f"foot {side}", ball + np.array([45.0, 0, -95.0]),
            ball + np.array([-20.0, 0, 70.0]), 38.0)
        s = sh + np.array([0.0, sgn * 175.0, 0.0])
        grip = W + np.array([0.0, sgn * (S.WHEEL_DIAMETER_MM / 2 - 5.0),
                             0.0]) + np.array([40.0, 0, 0])
        elbow = _knee(s, grip, 290.0, 280.0, np.array([0, sgn, -1.0]))
        rod(d, f"upper arm {side}", s, elbow, 45.0)
        rod(d, f"forearm {side}", elbow, grip, 37.0)
        _sphere(d, f"hand {side}", grip + np.array([25.0, 0, 0]), 45.0)
    set_part_material(d, "Driver", "plastic_white")
    out["driver"] = {}
    driver_masses(d)
    out["driver"].update({"hip": hip.tolist(), "shoulder": sh.tolist(),
                     "head": head.tolist(), "pedal_face": pedal.tolist(),
                     "mass_kg": S.DRIVER_KG,
                     "segments": "Winter's fractions (DRIVER_SEGMENTS), one "
                     "body per segment, each a mass override; the head's "
                     "row is the head and neck, shared by volume"})
