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


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_snap_hook_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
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
        print(f"snap hook smoke OK (the feature's root strain is "
              f"{feature / study:.2f} of the study's)")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
