# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car, step 1 of 4: every part, in one project (fs_car builds them).

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_parts'

Starts from the corner stage's corner_on_suspension.lob (the suspension
with its left corners fastened), gives the suspension its materials, then
builds the frame, the accumulator, the cockpit, the wings, the bodywork,
the driver and the systems' parts from their stages' build functions, in
the order they change least to most. Saves cache/car_parts.lob; the
receipt carries the systems' part and occurrence ids (`ids`) and the
fit_fastener rows (`fit_log`) for the sub-stages after it.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_car as K                # noqa: E402
import fs_fit as FIT              # noqa: E402


def main():
    st = CS.context("car_parts")
    d = CS.client(st)
    out = {}
    with st.step("open the suspension + left corners"):
        CS.ok(d.call("open_project", path=os.path.join(
            str(st.out), "corner_on_suspension.lob")), "open")
        CS.check_corner(d)
    with st.step("suspension materials"):
        mats = {}
        for pn in K.part_ids(d):
            for pre, mat in K.SUSP_MATERIALS:
                if pn.startswith(pre):
                    K.set_part_material(d, pn, mat)
                    mats[pn] = mat
        out["suspension_materials"] = mats
    g_frame = K.frame_graph()
    g = K.stage_graph()
    with st.step("frame"):
        K.build_frame(d, g_frame, out)
    with st.step("accumulator"):
        K.build_accumulator(d, g, out)
    with st.step("frame assembly (frame + weld-on tabs)"):
        K.frame_assembly(d, g_frame, out)
    with st.step("controls and cockpit"):
        st_cfg = K.build_controls(d, g, out)
    with st.step("aero"):
        K.build_aero(d, out)
    with st.step("bodywork"):
        K.build_bodywork(d, g, out)
    with st.step("driver"):
        K.build_driver(d, g.lay, st_cfg, out)
    with st.step("systems"):
        _, ids = K.build_systems(d, g, out)
    errors = out["systems"]["build_errors"]
    for e in errors:
        st.fail("body", f"{e['part']} / {e['body']}: {str(e['error'])[:160]}")
    CS.finish(st, {"build": out, "ids": ids, "fit_log": list(FIT.LOG)})
    if errors:
        raise SystemExit(f"the app refused {len(errors)} systems bod"
                         f"{'y' if len(errors) == 1 else 'ies'}")


if __name__ == "__main__":
    main()
