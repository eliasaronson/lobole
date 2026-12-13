# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car, step 3 of 4: the mounting round (fs_car_mount.mount_car).

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_mount'

Opens car_assemble's project (cache/car_premount.lob) and holds every part
of the car to what carries it: the new brackets, the springs, the
accumulator, the cockpit, the bodywork and wings, the frame's tabs, then
every part's source and the mounting requirements. Saves
cache/car_mount.lob.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_car_mount as CM         # noqa: E402
import fs_fit as FIT              # noqa: E402


def main():
    st = CS.context("car_mount")
    d = CS.client(st)
    with st.step("open the assembled car"):
        CS.open_saved(st, "car_assemble")
        d.call("set_active_part", part="Car")
    with st.step("mounting and sources (fs_car_mount)"):
        mounting = CM.mount_car(d)
        d.call("set_active_part", part="Car")
    CS.finish(st, {"build": {"mounting": mounting},
                   "fit_log": list(FIT.LOG)})


if __name__ == "__main__":
    main()
