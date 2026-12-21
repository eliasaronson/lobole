# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The lap-time model on the car as weighed (fs_laptime.main).

    tools/nix-run 'python3 generators/fs_ev/build.py --only lap_model'

Needs no app: fs_laptime reads the car's mass and CoG (car_mass), the
lateral grip after the load transfer (car_dynamics' dynamics.json), the
CFD's ClA, CdA and front share (cfd/aero_cfd.json) and the aero stage's
hand estimate, and writes laptime.json. A stage, so laptime.json cannot
stand on a car the build no longer makes: it reruns when any of those
moves (build.py keys it on fs_laptime.external_inputs, less what the
model writes itself), and its receipt (lap_model.json; laptime.json is
the model's own output) carries the car it ran on.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_laptime as LT           # noqa: E402


def main():
    st = CS.context("lap_model")
    # the receipts it reads, by name (the pipeline's `after`), so a car
    # missing one is refused here and not modelled on the targets
    CS.data_of("car_mass")
    CS.data_of("car_dynamics")
    with st.step("lap-time model (fs_laptime: the five events, the "
                 "mass and aero prices)"):
        out = LT.main()
    best = {p["name"]: p["points"] for p in out["packs"]}
    CS.finish(st, {"car": out["car"], "mass_price": out["mass_price"],
                   "aero_price": out["aero_price"], "points": best,
                   "lat_grip": out["lat_grip"],
                   "output": "laptime.json"})


if __name__ == "__main__":
    main()
