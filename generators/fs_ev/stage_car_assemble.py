# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car, step 2 of 4: the top assemblies and what the frame carries.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_assemble'

Opens car_parts' project and places the car: `Car` (the frame, both
suspensions, the accumulator, the cockpit, the wings, the bodywork and the
systems) and `Car with driver` (the car and the driver), hides the
suspension's stand-ins, places the parts the motors carry and welds the
systems' tabs to the frame. Saves cache/car_premount.lob, the project
fs_car_mount starts from.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_car as K                # noqa: E402
import fs_fit as FIT              # noqa: E402
import stage_systems as SS        # noqa: E402

TOP = ("Frame (car)", "susp_front", "susp_rear", "Accumulator",
       "Cockpit (car)", "Aero (car)", "Bodywork (car)", "Systems (car)")


def main():
    st = CS.context("car_assemble")
    d = CS.client(st)
    ids = CS.data_of("car_parts")["ids"]
    with st.step("open the car's parts"):
        CS.open_saved(st, "car_parts")
    out = {"systems": {}}
    with st.step("car assembly"):
        d.call("add_assembly", name="Car")
        d.call("set_active_part", part="Car")
        top = {sub: CS.ok(d.call("add_occurrence", part=sub, name=sub,
                                 fixed=True), sub)["id"] for sub in TOP}
        hidden = []
        for asm in ("susp_front", "susp_rear"):
            d.call("set_active_part", part=asm)
            for o in d.call("list_occurrences")["occurrences"]:
                if o["name"] in K.HIDDEN_PREFIX:
                    CS.ok(d.call("set_occurrence_visible", id=o["id"],
                                 visible=False), o["name"])
                    hidden.append(f"{asm}/{o['name']}")
        out["hidden"] = hidden
        # the car and its driver: the driver is no part of the car (not a
        # BOM row, nothing bought or made), so `Car` is the car and `Car
        # with driver` places it and the driver, whom the harness holds
        d.call("add_assembly", name=CS.WITH_DRIVER)
        d.call("set_active_part", part=CS.WITH_DRIVER)
        for n in ("Car", "Driver"):
            CS.ok(d.call("add_occurrence", part=n, name=n, fixed=True), n)
        d.call("set_active_part", part="Car")
    D_sys = K.systems_design()
    with st.step("systems: the parts the motors carry"):
        out["systems"]["on_motors"] = SS.place_on_motors(d, D_sys, ids, top)
        d.call("set_active_part", part="Car")
    with st.step("systems: weld the tabs to the frame"):
        d.call("set_active_part", part="Frame (car)")
        fo = [o["id"] for o in d.call("list_occurrences")["occurrences"]
              if o["name"] == "Frame"][0]
        rows = SS.weld_tabs(d, D_sys, None, "Car", [top["Frame (car)"], fo],
                            [top["Systems (car)"]], ids)
        out["systems"]["welds"] = len([r for r in rows
                                       if r.get("gap_mm") is not None])
        errors = [r for r in rows if r.get("error")]
        out["systems"]["weld_errors"] = errors
        d.call("set_active_part", part="Car")
    for e in errors:
        st.fail("weld", f"'{e.get('why', '?')}' ({e.get('hand', '')}): "
                f"{str(e.get('error'))[:160]}")
    CS.finish(st, {"build": out, "ids": ids, "fit_log": list(FIT.LOG)})
    if errors:
        raise SystemExit(f"{len(errors)} weld(s) did not attach")


if __name__ == "__main__":
    main()
