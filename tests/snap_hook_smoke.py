#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The SnapHook feature over the RPC (docs/modeling/README.md#snap-hook):
what a call that adds one answers, what it derives from the print, that a
refused call changes nothing, and the feature's own root strain against a
static study of the hook it built. The arithmetic and every refusal's words
are tests/test_snap_hook.cpp's.

    python3 tests/snap_hook_smoke.py build/lobole
"""
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "python"))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402

from smoke_shapes import box  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 2.2, "dofs": 1000, "elements": 252000}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, needle, feature):
    before = d.call("get_state")
    try:
        d.call("add_feature", feature=feature)
    except RuntimeError as e:
        expect(needle in str(e), f"refused, but not naming '{needle}': {e}")
        after = d.call("get_state")
        expect(len(after["features"]) == len(before["features"]),
               "a refused hook added nothing")
        return
    raise AssertionError(f"add_feature accepted {feature}")


def hook_of(d):
    return [f for f in d.call("get_state")["features"]
            if f["type"] == "SnapHook"][0]


def flexure(d, sid, body, faces, rep, per_mm):
    """The same study held by a `flexure` requirement
    (docs/requirements/README.md#flexure): scaled to the hook's undercut it
    reads the study's strain per mm times that, against the print's limit;
    past yield it says plastic; and what it refuses."""
    doc = d.call("list_parts")["active_id"]

    def ref(role):
        return {"feature_id": body, "element": faces[role]}

    base = {"kind": "flexure", "document": doc, "study": sid,
            "face": ref("land"), "root": [ref("root_fillet_front")]}

    def held(**more):
        rid = d.call("add_requirement", name="flex",
                     measure=dict(base, **more), bound={"kind": "pass"})["id"]
        row = [r for r in d.call("check_requirements", ids=[rid])
               ["requirements"] if r["id"] == rid][0]
        d.call("remove_requirement", id=rid)
        return row

    y = rep["undercut_mm"]
    row = held(deflection_mm=y, direction=[1, 0, 0], flex_plane="in_layer")
    det = row["detail"]
    expect(abs(row["value"] - per_mm * y) < 1e-6 * per_mm and row["unit"]
           == "%" and abs(det["load_scale"] * det["studied_mm"] - y) < 1e-9,
           f"the study scaled to the undercut: {row}")
    # The part is printed on the profile that measured 1.2 % in the layer
    # plane: that is the limit, as it is.
    expect(det["limit_from"] == "profile" and det["limit_pct"] == 1.2
           and det["design_factor"] == 1.0
           and row["state"] == ("pass" if row["value"] <= 1.2 else "fail"),
           f"held to the profile's snap strain: {row}")
    expect("across_layers_mpa" in det and det["across_layers_mpa"]
           < det["interlayer_limit_mpa"] and det["print_direction"]
           == [0.0, 1.0, 0.0], f"and the layers at the root: {det}")
    # Without a flex plane nothing says which of the profile's numbers
    # applies: the material's yield strain, at half.
    det = held(deflection_mm=y, direction=[1, 0, 0])["detail"]
    expect(det["limit_from"] == "material" and det["design_factor"] == 2.0
           and abs(det["permissible_strain_pct"] - 1.45) < 1e-12
           and "not measured" in det["limit_source"],
           f"the material's, unmeasured: {det}")
    # A limit of the caller's own, and a design factor over it.
    row = held(deflection_mm=y, direction=[1, 0, 0],
               permissible_strain_pct=per_mm * y * 1.5, design_factor=2)
    expect(row["state"] == "fail" and row["detail"]["limit_from"] == "given"
           and "over the permissible" in str(row["detail"]["why"]),
           f"a given limit over a factor: {row}")
    # Twice as far is twice the strain: linear.
    twice = held(deflection_mm=2 * y, direction=[1, 0, 0],
                 permissible_strain_pct=100)
    expect(abs(twice["value"] - 2 * per_mm * y) < 1e-6 * per_mm,
           f"twice the deflection, twice the strain: {twice}")
    # Bent far enough to be past yield it fails whatever limit is given,
    # and says the bend is plastic: a linear study cannot say how long a
    # root that yields at every bend lasts.
    far = held(deflection_mm=10 * y, direction=[1, 0, 0],
               permissible_strain_pct=100)
    expect(far["state"] == "fail" and "plastic" in far["detail"]
           and "yield" in far["detail"]["plastic"],
           f"past yield is plastic, never a pass: {far}")
    fold = held(fold_deg=90, permissible_strain_pct=100)
    expect(fold["state"] == "fail" and "plastic" in fold["detail"]
           and abs(fold["detail"]["turn_deg"] - 90) < 1e-6,
           f"a fold of the same beam: {fold}")
    # The fold's own shape of the detail, as the measure wrote it and the
    # row read it back (ReqFlexure): degrees where a deflection has mm.
    fdet = fold["detail"]
    expect(fdet["fold_deg"] == 90 and fdet["studied_deg"] > 0
           and "deflection_mm" not in fdet and "studied_mm" not in fdet,
           f"a fold says its turn in degrees: {fdet}")
    for more, word in (({}, "deflection_mm"),
                       ({"deflection_mm": y, "fold_deg": 10}, "exactly one"),
                       ({"deflection_mm": 0}, "more than 0"),
                       ({"fold_deg": 10, "direction": [1, 0, 0]}, "a turn"),
                       ({"deflection_mm": y, "flex_plane": "upright"},
                        "in_layer"),
                       ({"deflection_mm": y, "design_factor": 0.5},
                        "1 or more"),
                       ({"deflection_mm": y, "strain": 1}, "strain")):
        try:
            d.call("add_requirement", name="bad", bound={"kind": "pass"},
                   measure=dict(base, **more))
        except RuntimeError as e:
            expect(word in str(e), f"the refusal names {word!r}: {e}")
        else:
            raise AssertionError(f"add_requirement accepted {more}")
    try:
        d.call("add_requirement", name="bad", bound={"kind": "pass"},
               measure=dict(base, deflection_mm=y, root=ref("land")))
    except RuntimeError as e:
        expect("list of the faces" in str(e), f"root is a list: {e}")
    else:
        raise AssertionError("a root that is not a list was accepted")
    print("snap hook smoke: flexure OK")


def designed_overlap(d):
    """A hook's nose through another part is what the hook bends out of the
    way of (docs/inspect/README.md#designed-overlaps): the named pair, the
    sweep, contact_report and an exact motion study relieve it and list it;
    what reaches past the nose into the beam is still a clash, and says
    why."""
    d.call("new_project")
    d.call("add_part", name="Base")
    box(d, (-40, -15, 0), (40, 30, 6), "Plate")
    body = d.call("list_elements")["bodies"][0]
    top = [f for f in body["faces"]
           if f["kind"] == "plane" and f["normal"][2] > 0.9][0]
    # At (-20, 0, 6), its nose toward +X: the nose is x -19..-18, 6 wide,
    # over the hook's last 2 mm, z 18..20.
    r = d.call("add_feature", feature={
        "type": "SnapHook", "name": "Latch",
        "face": {"feature_id": body["created_by"], "element": top["name"]},
        "toward": [1, 0, 0], "length_mm": 12, "thickness_mm": 2,
        "undercut_mm": 1})
    expect(r["regen"]["ok"], f"the latch built: {r['regen']}")
    d.call("add_part", name="Lug")  # half way into the nose
    box(d, (-18.5, -2, 18.5), (4.5, 4, 1), "Lug")
    d.call("add_part", name="Deep")  # and half a millimetre into the beam
    box(d, (-19.5, -2, 18.5), (4.5, 4, 1), "Deep")

    d.call("add_assembly", name="Lid")
    base = d.call("add_occurrence", part="Base", fixed=True)["id"]
    lug = d.call("add_occurrence", part="Lug")["id"]
    axle = d.call("add_mate", type="revolute", name="hinge",
                  a={"occurrence": base, "origin": True},
                  b={"occurrence": lug, "origin": True}, flipped=False)["id"]
    r = d.call("interference", a="Base", b="Lug")
    expect(r["clash"] is False and r["volume_mm3"] < 1e-9,
           f"a nose through its catch is not a clash: {r}")
    snap = r["snap_engagements"]
    expect(len(snap) == 1 and snap[0]["hook"] == "Latch"
           and abs(snap[0]["depth_mm"] - 0.5) < 1e-6
           and snap[0]["undercut_mm"] == 1.0 and snap[0]["volume_mm3"] > 0.1
           and abs(r["snap_volume_mm3"] - snap[0]["volume_mm3"]) < 1e-12
           and "snap_refused" not in r, f"and is listed: {r}")
    m = d.request("interference", {"a": "Base", "b": "Lug", "mode": "mesh"})
    expect("snap hook" in m["relieves"],
           f"mesh says what it does not relieve: {m}")
    r = d.call("interference")
    expect(r["clash"] is False and r["clashes"] == [],
           f"the sweep is clean: {r}")
    r = d.call("contact_report")
    expect(r["clashes"] == [], f"contact_report too: {r['clashes']}")

    # The lug swung away about the hinge: in the nose at the start, clear
    # of it by the end, and never into the beam.
    sid = d.call("add_motion_study", driver=axle, **{"from": 0}, to=45,
                 samples=7, name="open", clash_mode="exact")["id"]
    r = d.call("run_motion_study", study=sid)
    expect(r["collision_status"] == "passed",
           f"a latch riding over its catch is clean: {r['collision_status']} "
           f"{r['samples'][0]}")
    e = r["snap_engagements"]
    expect(len(e) == 1 and e[0]["hook"] == "Latch" and {e[0]["a"], e[0]["b"]}
           == {base, lug} and 0.5 - 1e-6 <= e[0]["max_depth_mm"] <= 1.0
           and e[0]["first_sample"] == 0 and e[0]["engaged_at_end"] is False,
           f"the run lists the engagement, clear at its end: {e}")
    sid = d.call("add_motion_study", driver=axle, **{"from": 45}, to=0,
                 samples=7, name="close", clash_mode="exact")["id"]
    r = d.call("run_motion_study", study=sid)
    e = r["snap_engagements"]
    expect(len(e) == 1 and e[0]["engaged_at_end"] is True
           and e[0]["last_sample"] == len(r["samples"]) - 1,
           f"a run that ends in the nose says so: {e}")

    # Past the nose, into the beam: deeper than the hook bends.
    d.call("add_occurrence", part="Deep")
    r = d.call("interference", a="Base", b="Deep")
    expect(r["clash"] is True and abs(r["volume_mm3"] - 0.5 * 4 * 1) < 0.02
           and len(r["snap_engagements"]) == 1
           and len(r["snap_refused"]) == 1
           and "deeper than" in r["snap_refused"][0]["reason"]
           and abs(r["snap_refused"][0]["volume_mm3"] - r["volume_mm3"])
           < 1e-9, f"what is left past the nose is a clash: {r}")
    r = d.call("interference")
    hit = [c for c in r["clashes"] if {c["a"], c["b"]} == {"Base", "Deep"}]
    expect(r["clash"] is True and len(hit) == 1 and "snap_refused" in hit[0],
           f"the sweep says so too: {r['clashes']}")
    r = d.call("contact_report")
    hit = [c for c in r["clashes"] if {c["a"], c["b"]} == {"Base", "Deep"}]
    expect(len(hit) == 1 and "snap_refused" in hit[0],
           f"and contact_report: {r['clashes']}")
    print("snap hook smoke: designed overlap OK")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_snap_hook_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env, memory_ceiling=MEMORY_CEILING)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_feature", feature={
            "type": "Box", "name": "Plate", "on": "Top", "width": 40,
            "depth": 30, "height": 6})
        body = d.call("list_elements")["bodies"][0]
        top = [f for f in body["faces"]
               if f["kind"] == "plane" and f["normal"][2] > 0.9][0]
        face = {"feature_id": body["created_by"], "element": top["name"]}
        hook = {"type": "SnapHook", "name": "Latch", "face": face,
                "toward": [1, 0, 0], "length_mm": 12, "undercut_mm": 0.6}

        # Without a print nothing says what the root may take.
        refused(d, "set_print_process", hook)
        refused(d, "thickness_mm or undercut_mm",
                {k: v for k, v in hook.items() if k != "undercut_mm"})
        refused(d, "IN the face's plane", dict(hook, toward=[0, 0, 1],
                                                thickness_mm=2))
        refused(d, "undercut_mm", dict(hook, undercut=0.6))

        d.call("save_print_profile", profile={
            "name": "Snap PLA", "process": "fdm", "material": "pla",
            "line_width_mm": 0.45, "layer_height_mm": 0.2,
            "snap_strain_in_layer_pct": 2.4,
            "snap_strain_source": "snap_coupon, ten snaps each"})
        d.call("set_print_process", profile="Snap PLA")
        # Standing up the print direction, as +Z prints it: no coupon
        # measures that, so the data sheet's yield strain at half.
        r = d.call("add_feature", feature=hook)
        expect(r["regen"]["ok"], f"the hook built: {r['regen']}")
        rep = r["report"]
        expect(rep["flex_plane"] == "upright" and rep["limit_from"] ==
               "material" and rep["design_factor"] == 2.0
               and "not measured" in rep["limit_source"],
               f"upright reads the material: {rep}")
        expect("thickness_mm" in rep["derived"]
               and abs(rep["thickness_mm"] / 0.45
                       - round(rep["thickness_mm"] / 0.45)) < 1e-9
               and rep["root_strain_pct"] <= rep["permissible_strain_pct"]
               and rep["within_limit"],
               f"whole lines under the limit: {rep}")
        expect(rep["removal_force_n"] is None
               and rep["insertion_force_n"] > rep["deflection_force_n"] > 0
               and rep["friction_from"].startswith("assumed"),
               f"the forces: {rep}")
        names = {f["name"].split(";")[0].split("/")[-1]
                 for f in d.call("list_elements")["bodies"][0]["faces"]}
        for role in ("root_fillet_front", "root_fillet_back", "catch",
                     "land", "ramp", "tip", "flank_front", "flank_back",
                     "flank_left", "flank_right"):
            expect(role in names, f"the hook's {role} is named: {names}")
        expect(hook_of(d)["report"] == rep, "get_state carries the report")
        upright = rep["thickness_mm"]

        # Laid with its width up the print direction it flexes in the layer
        # plane: the profile's own number, and a thicker beam for it.
        d.call("set_print_settings", direction=[0, 1, 0])
        rep = hook_of(d)["report"]
        expect(rep["flex_plane"] == "in_layer" and rep["limit_from"] ==
               "profile" and rep["limit_pct"] == 2.4
               and rep["thickness_mm"] > upright,
               f"in the layer plane reads the profile: {rep}")
        # The profile's strain is an input of the hook: a profile that
        # measured less makes a thinner one.
        d.call("save_print_profile", profile={
            "name": "Snap PLA", "process": "fdm", "material": "pla",
            "line_width_mm": 0.45, "layer_height_mm": 0.2,
            "snap_strain_in_layer_pct": 1.2,
            "snap_strain_source": "snap_coupon, a worse spool"})
        d.call("set_print_process", profile="Snap PLA")
        thinner = hook_of(d)["report"]
        expect(thinner["limit_pct"] == 1.2
               and thinner["thickness_mm"] < rep["thickness_mm"],
               f"the hook follows the profile: {thinner}")

        # An edit answers with what the hook now is.
        index = hook_of(d)["index"]
        m = d.call("modify_feature", index=index,
                   feature=dict(hook, thickness_mm=1.35))
        expect(m["regen"]["ok"] and m["report"]["thickness_mm"] == 1.35
               and "thickness_mm" not in m["report"]["derived"],
               f"modify_feature reports: {m}")
        rep = m["report"]

        # The study comparison needs a mesher; a build without Netgen
        # still checks the feature and the designed overlap.
        meshed = d.call("ping").get("features", {}).get("mesher")
        if meshed:
            # The feature's root strain against a study of the hook it built:
            # one newton on the nose's flat, the root fillet's strain over how
            # far the flat moved. The feature leaves out what the root and
            # shear give, so it reads the same or a little more, never less.
            faces = {f["name"].split(";")[0].split("/")[-1]: f["name"]
                     for f in d.call("list_elements")["bodies"][0]["faces"]}
            d.call("set_material", feature_id=body["created_by"], material="pla")
            st = d.call("add_study", type="static", name="one newton")
            sid = st.get("id", st.get("study"))
            d.call("add_load", study=sid, type="fixed", face=faces["cap0"])
            d.call("add_load", study=sid, type="force", face=faces["land"],
                   magnitude=1.0, direction=[-1, 0, 0])
            d.call("set_study", study=sid, mesh_size=2.0)
            d.call("add_refinement", study=sid,
                   face=faces["root_fillet_front"],
                   size=rep["root_radius_mm"] / 4)
            d.call("run_study", study=sid, **{"async": True})
            deadline = time.time() + 120
            while d.call("study_status", study=sid).get("running"):
                expect(time.time() < deadline, "the study did not finish")
                time.sleep(0.2)
            root = d.call("probe_study", study=sid,
                          face=faces["root_fillet_front"])
            moved = abs(d.call("probe_study", study=sid,
                               face=faces["land"])["translation_mm"][0])
            study = root["principal_strain_max_pct"] / moved
            feature = rep["root_strain_pct"] / rep["undercut_mm"]
            expect(1.0 <= feature / study <= 1.25,
                   f"the feature's {feature:.3f} % per mm against the study's "
                   f"{study:.3f}")
            force = rep["deflection_force_n"] / rep["undercut_mm"]
            expect(0.9 <= force * moved <= 1.15,
                   f"the feature's {force:.2f} N per mm against the study's "
                   f"{1 / moved:.2f}")
            flexure(d, sid, body["created_by"], faces, rep, study)
        designed_overlap(d)
        if meshed:
            print(f"snap hook smoke OK (the feature's root strain is "
                  f"{feature / study:.2f} of the study's)")
        else:
            print("snap hook smoke OK (no mesher: the study comparison skipped)")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
