# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car, step 4 of 4: the routes and the joints they carry.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_joints'

Opens car_mount's project and adds the brake lines and hoses (before the
joints: a joint may hold a part to a hose), their clips where the app
finds the sites (fs_clips: route_clip_sites, clip_route; each motor
hose's tail then cut to its length from its last clip), the
accelerator's pivot, the
cockpit's and the systems' joints, the driver's harness joints, then files
every tab in its folder and states the mass budget (`Car`'s mass groups,
its targets as mass requirements: fs_car.mass_groups, mass_budget). Then
checks again every requirement the car's stages moved: the suspension's and the corner's rows were checked where
they were made, and the car gives their parts materials, masses and
sources and hangs fittings on the corners, so their evidence is about a
design that is not the car's
(docs/requirements/README.md#input-hashes-read-the-design).
Saves cache/car_joints.lob: the car as built, which the numbers, the
checks, the renders and the systems stage open, and car_rules saves as
car.lob with its rules.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_clips as CL             # noqa: E402
import fs_car as K                # noqa: E402
import fs_fit as FIT              # noqa: E402
import fs_folders as FF           # noqa: E402
import stage_systems as SS        # noqa: E402


def failures(s):
    """The routes and joints the app refused (car.json build_failures)."""
    out = []
    for e in s.get("joint_errors") or []:
        out.append(f"joint '{e.get('why', '?')}' ({e.get('hand', '')}): "
                   f"{str(e.get('error'))[:160]}")
    for e in (s.get("clips") or {}).get("errors") or []:
        out.append(f"clip on route {e.get('route')}: "
                   f"{str(e.get('error'))[:160]}")
    for rows in (s.get("routes"), s.get("driver_joints")):
        if isinstance(rows, list):
            for r in rows:
                if isinstance(r, dict) and r.get("error"):
                    who = ("route " + str(r["route"]) if "route" in r
                           else "joint " + repr(r.get("why")))
                    out.append(f"{who}: {str(r['error'])[:160]}")
    return out


def recheck(d):
    """Check every requirement whose evidence the car's stages moved (the
    app measures only those; a `reported` row is its script's to state),
    and count what they read now."""
    chk = d.request("check_requirements", {}, timeout=3600)
    states = {}
    for r in chk.get("requirements", []):
        states[r.get("state")] = states.get(r.get("state"), 0) + 1
    return {"checked": chk.get("checked"), "states": states,
            "needs_script": [r.get("name")
                             for r in chk.get("needs_script") or []]}


def loom_cut_lists(d, out):
    """The LV loom's two cut lists (each wire's colour, gauge and cut
    length), as its clips left it: {route: file}."""
    import fs_loom
    files = {fs_loom.ROUTE: "lv_loom_cut_list.csv",
             fs_loom.ROUTE_TS: "lv_loom_ts_cut_list.csv"}
    for route, fn in files.items():
        d.call("export_route_cut_list", route=route,
               path=os.path.join(str(out), fn))
    return files


def main():
    st = CS.context("car_joints")
    d = CS.client(st)
    ids = CS.data_of("car_assemble")["ids"]
    with st.step("open the mounted car"):
        CS.open_saved(st, "car_mount")
    top = CS.occurrence_ids(d, "Car")
    top_d = CS.occurrence_ids(d, CS.WITH_DRIVER)
    d.call("set_active_part", part="Car")
    systems = [top["Systems (car)"]]
    D_sys = K.systems_design()
    s = {}
    with st.step("systems: the routes (brake lines, hoses)"):
        s["routes"] = SS.make_routes(d, D_sys, ids, "Car", systems)
        d.call("set_active_part", part="Car")
    with st.step("systems: the clips, where the app finds them"):
        s["clips"] = CL.place_routes(d, D_sys)
        d.call("set_active_part", part="Car")
    with st.step("systems: the loom's cut lists"):
        s["loom_cut_lists"] = loom_cut_lists(d, st.out)
    with st.step("systems: the firewall's grommets and openings"):
        s["firewall_openings"] = SS.firewall_openings(d, "Car")
        for r in s["firewall_openings"]:
            if r["errors"] or r["fit"] != "pass":
                st.fail("firewall_openings", r)
        d.call("set_active_part", part="Car")
    with st.step("systems: the hoses through the TS bay's skirt"):
        s["skirt_openings"] = SS.skirt_openings(d, D_sys, "Car")
        for r in s["skirt_openings"]:
            if r["errors"] or r["opening"] is None:
                st.fail("skirt_openings", r)
        d.call("set_active_part", part="Car")
    with st.step("systems: the catch cans' vents through the undertray"):
        s["vent_openings"] = SS.vent_openings(d, "Car")
        for r in s["vent_openings"]:
            if r["errors"] or r["opening"] is None:
                st.fail("vent_openings", r)
        d.call("set_active_part", part="Car")
    with st.step("systems: the accelerator's pivot"):
        s["accelerator_pivot"] = SS.accelerator_pivot(d, D_sys)
    with st.step("systems: the joints"):
        s["cockpit_joints"] = SS.mount_cockpit_joints(d, D_sys)
        jr = SS.make_joints(d, D_sys, ids, "Car", systems)
        s["joints"] = len([r for r in jr if r.get("gap_mm") is not None])
        s["joint_errors"] = [r for r in jr if r.get("error")]
        # the harness holds the driver: its joints in `Car with driver`
        s["driver_joints"] = SS.make_joints(
            d, {"joints": D_sys.get("joints_driver", [])}, ids,
            CS.WITH_DRIVER, [top_d["Car"], top["Systems (car)"]])
        d.call("set_active_part", part="Car")
    tabs = FF.file_tabs(d)
    with st.step("the mass budget: groups and targets"):
        groups = K.mass_groups(d, "Car")
        budget = K.mass_budget(d, groups, CS.WITH_DRIVER)
        d.call("set_active_part", part="Car")
    with st.step("the requirements the car moved, checked again"):
        s["recheck"] = recheck(d)
    if s.get("clips"):
        s["clips"]["routes"] = CL.route_checks(d, D_sys)
    bad = failures(s)
    for f in bad:
        st.fail("build_failures", f)
    CS.finish(st, {"build": {"systems": s, "tab_folders": tabs},
                   "mass_groups": groups, "budget": budget,
                   "fit_log": list(FIT.LOG)})
    if bad:
        raise SystemExit(f"{len(bad)} route(s) or joint(s) the app refused")


if __name__ == "__main__":
    main()
