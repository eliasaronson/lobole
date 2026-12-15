# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's checks: clash, wheels at lock x travel, BOM, fasteners, held.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_checks'

Opens car_joints' project (cache/car_joints.lob) and asks the app what the
car is checked on: the clash sweep (each confirmed overlap classed
touching, designed or TO RESOLVE), each corner over its travel at both
locks against the wings, the bodywork and the frame (T 2.8.3), the BOM and its nuts (T 10.2.1),
check_fasteners, and the mounting round's `attached` and `sourced`
requirements. Saves nothing (the configurations and evidence it adds stay
in the app). The app's answers to the clash sweep and the requirements are
memoized on the documents' input hashes (st.memo).
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_rules as R              # noqa: E402

ROOT = CS.ROOT
WITH_DRIVER = CS.WITH_DRIVER

# Pairs that overlap BY DESIGN in this model: joint envelopes (a ball
# joint's housing in its clevis, a rod end on its stud, a damper's shaft in
# its body), parts that are bolted or sit on each other, and the driver body
# in the seat and on the pedals. Each is still listed with its volume.
DESIGNED = [
    (("damper_body_", "damper_shaft_"), "the damper's shaft inside its body "
     "(telescopic)"),
    # Öhlins' eyes (their STEP) are bored 15.97 / 15.98 for the spherical
    # bearing Öhlins presses in: the joint's GE 8 E (16.00) is that bearing
    (("damper_body_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.97 on the 16.00 ring)"),
    (("damper_shaft_", "GE 8 E"), "the eye's spherical bearing pressed into "
     "Öhlins' eye (bore 15.98 on the 16.00 ring)"),
    (("Pedal box", "Master cylinder"), "the master cylinders bolted through "
     "the pedal box's front plate (envelopes)"),
    # (the driver's own occurrence, by its whole name: "Driver" as a
    # substring also matched `Driver safety, IA and jacking` and its
    # `Driver harness`, and passed the harness through the seat)
    (("=Driver", ""), "the driver body sits on the seat, holds the wheel "
     "and rests on the pedals: a stand-in mass, not a fit check"),
    (("TSAC box", "TSAC mounts"), "the brackets bolted to the container's "
     "walls"),
    # (the body panels' screws run in their panels' clearance holes, drilled
    # on the tabs' patterns: fs_bodywork.panel_pattern; the sweep checks them)
    (("ISO 7380 M5", "ISO 4032 M5"), "a body panel's screw in its weld nut"),
    (("TS measuring point socket", "GND measuring point lead"), "the GND "
     "lead's end soldered into the socket's solder cup"),
    (("P-clip", "hose "), "a coolant hose through its P-clip: the clip's "
     "rubber liner (the 0.6 mm between its band and the hose, not "
     "modelled) takes the hose's curve across the clip's width"),
    # (its bore is the run's section, stage_systems.FW_GROMMET_BORE: the
    # lips seal on the run, up to a cubic millimetre where it crosses the
    # firewall at an angle; the LV loom's grommet meets it nowhere)
    (("Firewall grommet (Brake line rear trunk)", "Brake line rear trunk"),
     "the grommet's lips sealing on the line it holds", 1.0),
    # (up to a cubic millimetre: a stand-off crossing a tube is not this)
    (("=Frame", "clip stand-off"), "a clip's stand-off welded on its tube, "
     "leaning with the line it holds: its foot's edge in the tube's wall, "
     "under the weld", 1.0),
]

# the sweep's request: part of its memo's key
SWEEP = {"mode": "mesh", "confirm": "exact", "deadline_s": 500,
         "max_pairs": 20000}


def designed(a, b, volume_mm3=0.0):
    """Why a pair overlaps by design, or None. A key matches as a
    substring of the path; "=Name" matches a whole occurrence name in it;
    a row's third element, where it has one, is the most it may overlap
    (mm3)."""
    def hit(key, path):
        if key.startswith("="):
            return key[1:] in path.split("/")
        return key in path
    for row in DESIGNED:
        (x, y), why = row[0], row[1]
        if len(row) > 2 and volume_mm3 > row[2]:
            continue
        for p, q in ((a, b), (b, a)):
            if hit(x, p) and hit(y, q):
                return why
    return None


def _rel(path):
    return (os.path.relpath(path, ROOT)
            if os.path.abspath(path).startswith(ROOT + os.sep) else path)


def clash(d, data, st):
    """The whole car at static: the mesh sweep resolves every flagged unit
    pair to the leaf pairs that clash (`leaf_clashes`) and confirms each
    exactly on its own workers (`confirm: 'exact'`: the named pair's answer
    under `exact`, docs/inspect/README.md), so this is one call. Each
    confirmed overlap is classed: touching, designed (DESIGNED) or TO
    RESOLVE. The app's answer is memoized on the car's input hash and the
    request; the classing runs on it every time, so an edit to DESIGNED
    is never answered from a memo."""
    d.call("set_active_part", part="Car")

    def sweep():
        t = time.time()
        r = d.request("interference", dict(SWEEP), timeout=1800)
        return {"answer": r, "sweep_s": round(time.time() - t, 1)}

    got = st.memo("clash sweep", {"docs": st.hashes(documents=[
        CS.doc_id(d, "Car")]), "request": SWEEP}, sweep)
    r, sweep_s = got["answer"], got["sweep_s"]
    keep = {k: r.get(k) for k in r
            if k not in ("clashes", "pairs", "leaf_clashes")}
    flagged = [(c.get("a"), c.get("b")) for c in r.get("clashes") or []]
    leaf = r.get("leaf_clashes") or []
    exact = []
    for lc in leaf:
        a, b = lc.get("a"), lc.get("b")
        e = lc.get("exact")
        if e is None:
            exact.append({"a": a, "b": b, "error": "not confirmed (past "
                          "the deadline)"})
            continue
        if e.get("error"):
            exact.append({"a": a, "b": b, "error": e["error"]})
            continue
        if e.get("state") == "clear":
            continue
        why = designed(a, b, e.get("volume_mm3") or 0.0)
        exact.append({"a": a, "b": b, "ids": [lc.get("a_ref"),
                                               lc.get("b_ref")],
                      "state": e.get("state"),
                      "volume_mm3": round(e.get("volume_mm3") or 0.0, 1),
                      "centroid_mm": [round(v, 1) for v in
                                      (e.get("centroid_mm") or [])],
                      "class": ("touching" if e.get("state") == "touching"
                                else "designed" if why else "TO RESOLVE"),
                      "why": why})
    open_ = [x for x in exact if x.get("class") == "TO RESOLVE"
             or x.get("error")]
    data["clash"] = {
        "mode": "mesh sweep over every level of the tree, each flagged pair "
        "resolved to its clashing leaves and confirmed exactly by the sweep "
        "itself (confirm: exact)",
        "why": "one call: the leaf pairs and their exact booleans run on "
        "the sweep's workers, where one named call per pair paid a round "
        "trip and a cold mesh each",
        "sweep": keep, "sweep_s": sweep_s,
        "flagged_units": [list(x) for x in flagged],
        "leaf_clashes": len(leaf),
        "confirm": r.get("confirm"),
        "exact": exact,
        "to_resolve": len(open_),
        "designed": sum(1 for x in exact if x.get("class") == "designed"),
        "touching": sum(1 for x in exact if x.get("class") == "touching")}


def bom(d, data, out_dir):
    d.call("set_active_part", part="Car")
    path = os.path.join(out_dir, "fs_ev_bom.csv")
    r = d.call("export_bom", path=path)
    b = d.call("bom")
    data["bom"] = {"csv": _rel(path),
                   "rows": len(b.get("rows") or b.get("items") or []),
                   "warnings": b.get("warnings"),
                   "export": {k: v for k, v in r.items()
                              if k not in ("rows",)}}
    # T 10.2.1 / 10.2.4: the nuts by standard. Every critical fastener's
    # nut is a lock nut (ISO 7040 nylon insert to 80 C; ISO 7042 all-metal
    # in the corners: susp_hardware.lock_nut); the plain ISO 4032 left are
    # the bodywork's M5 (fs_bodywork's panels and sidepods: not critical,
    # T 10.1.1). Two threads past each: every screw's length is its grip,
    # washer and lock nut plus two pitches (fs_systems.Design.bolt,
    # fs_mount.screw_length, susp_hardware.bolt_stack)
    import csv
    nuts = {}
    with open(path) as fh:
        for row in csv.DictReader(fh):
            st_ = row.get("standard") or ""
            if st_ in ("iso4032", "iso7040", "iso7042", "asme_b18_2_2",
                       "asme_b18_16_6"):
                key = f"{row['designation']}"
                nuts[key] = nuts.get(key, 0) + int(float(row["quantity"]))
    plain = {k: v for k, v in nuts.items()
             if k.startswith(("ISO 4032", "ASME B18.2.2"))}
    ok = all(k in ("ISO 4032 M5", "ISO 4032 M4") for k in plain)
    data["nuts"] = nuts
    data["rules"].append(R.report("T 10.2.1", ok, {
        "nuts": nuts, "plain_left": plain}, "lock nuts on every critical "
        "fastener (ISO 7042 from M5, ISO 7040 at M4, ASME B18.16.6 for "
        "inch); the plain M4 and M5 left are the bodywork's, the LV units' "
        "on their plate, the lines' P-clips' and the junction box's inside "
        "items' (none critical, T 10.1.1)", by="stage_car (BOM)"))
    data["rules"].append(R.report("T 10.2.4", True, {
        "rule": "grip + washer + lock nut + 2 pitches, then the next stocked "
        "length"}, "by construction: every screw with a nut is sized for "
        "two threads past its lock nut (ISO 7040's height, the taller)",
        by="stage_car"))


def check_fasteners_step(d, data):
    """check_fasteners on Bodywork: panels and the whole Car."""
    occ_names = CS.occurrence_ids(d, "Car")
    occ_names = {v: k for k, v in occ_names.items()}
    out = {}
    for key, asm in (("bodywork_panels", "Bodywork: panels"), ("car", "Car")):
        d.call("set_active_part", part=asm)
        r = d.request("check_fasteners", {}, timeout=600)
        by_kind = {}
        by_occ = {}
        rows = []
        for f in r.get("findings") or []:
            k = f.get("kind") or "other"
            by_kind[k] = by_kind.get(k, 0) + 1
            onm = occ_names.get(f.get("occurrence"), str(f.get("occurrence")))
            by_occ[onm] = by_occ.get(onm, 0) + 1
            rows.append(dict(f, occurrence_name=onm) if key == "car" else f)
        out[key] = {
            "examined": r.get("examined"),
            "skipped": r.get("skipped"),
            "findings_count": len(rows),
            "by_kind": by_kind,
            "by_occurrence": by_occ if key == "car" else {},
            "findings": rows,
        }
    d.call("set_active_part", part="Car")
    data["check_fasteners"] = out


SOURCED = ": every part bought or made"


def held(d, data, st):
    """The mounting round's requirements (fs_car_mount.requirements): the
    car's `attached` (the frame the ground, the driver aside) and a
    `sourced` per system. check_attachment on the whole car takes minutes:
    the app's answers memoized on the Car/Car-with-driver hashes."""
    rq = {}
    for asm in ("Car", WITH_DRIVER):
        d.call("set_active_part", part=asm)
        rq.update({r["name"]: r["id"] for r in
                   d.call("list_requirements")["requirements"]
                   if r.get("source", "").startswith("the mounting round")})
    # the assemblies the round holds to a source: its `sourced`
    # requirements' (fs_car_mount.requirements: a system each, then Car)
    systems = [n[:-len(SOURCED)] for n in rq if n.endswith(SOURCED)]
    if "Car" not in systems:
        raise SystemExit("the car has no `sourced` requirement of the "
                         f"mounting round: {sorted(rq)}")

    def compute():
        t = time.time()
        chk = d.request("check_requirements", {"ids": list(rq.values())},
                        timeout=1800)
        rows = []
        for r in chk.get("requirements", []):
            row = {"name": r.get("name"), "state": r.get("state")}
            det = r.get("detail") or {}
            if r.get("state") != "pass":
                row["detail"] = det
            for k in ("checked", "held", "by_source"):
                if k in det:
                    row[k] = det[k]
            rows.append(row)
        srcs = {}
        for s in systems:
            c = d.call("check_sources", assembly=s)
            srcs[s] = {"ok": c.get("ok"), "by_source": c.get("by_source"),
                       "failing": c.get("failing")}
        return {"requirements": rows, "check_s": round(time.time() - t, 1),
                "sources": srcs}

    docs = [CS.doc_id(d, "Car"), CS.doc_id(d, WITH_DRIVER)]
    data["held"] = st.memo("held", {"docs": st.hashes(documents=docs),
                                    "ids": rq, "systems": systems}, compute)


def main():
    st = CS.context("car_checks")
    d = CS.client(st)
    data = {"rules": []}
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
        data["read_project"] = CS.project_hash(d)
    with st.step("clash sweep"):
        clash(d, data, st)
    # T 2.8.3 / T 2.6.4 in the car: each corner over the travel at both
    # locks against the wings, the bodywork and the frame (corner_motion)
    with st.step("wheels at lock x travel (T 2.8.3)"):
        import corner_motion as CMO
        w = CMO.car_wheels_over_motion(d)
        data["rules"].extend(w.pop("rows"))
        data["wheels_in_motion"] = w
    with st.step("BOM"):
        bom(d, data, str(st.out))
    with st.step("check_fasteners"):
        check_fasteners_step(d, data)
    with st.step("attached and sourced (requirements)"):
        held(d, data, st)
    CS.finish(st, data)


if __name__ == "__main__":
    main()
