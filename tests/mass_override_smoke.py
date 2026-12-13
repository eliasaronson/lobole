#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A body's mass override over JSON-RPC (docs/inspect/README.md#mass-overrides).

An envelope part (a 10 mm rubber cube that must weigh 900 g) beside a
steel block, in an assembly: set_mass_override changes the part's mass,
says so in every report (mass_source, overridden), moves the assembly's
centre of mass, reaches the BOM, and a refused call changes nothing.

Usage: mass_override_smoke.py <path-to-designer-binary>
"""
import os
import subprocess
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refusal should say {needle!r}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol * max(1.0, abs(b))


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_mass_override_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="block")
        blk = box(d, (0, 0, 0), (10, 10, 10), "Blk")
        d.call("set_material", feature_id=blk["id"], material="steel")
        steel_g = d.call("mass_properties")["total"]["mass_g"]

        d.call("add_part", name="tyre")
        tyre = box(d, (0, 0, 0), (10, 10, 10), "Tyre")
        d.call("set_material", feature_id=tyre["id"], material="rubber")
        rubber = d.call("mass_properties")
        row = rubber["bodies"][0]
        expect(row["mass_source"] == "material", f"material: {row}")
        expect("overridden" not in rubber["total"], f"none: {rubber['total']}")

        # --- refused calls change nothing -----------------------------------
        refused(d, "set_mass_override", "not both", feature_id=tyre["id"],
                mass_g=900.0, density_kg_m3=1000.0)
        refused(d, "set_mass_override", "positive", feature_id=tyre["id"],
                mass_g=-1.0)
        refused(d, "set_mass_override", "body_name", body_name="nope",
                mass_g=900.0)
        expect(d.call("mass_properties")["bodies"][0]["mass_g"] ==
               row["mass_g"], "a refusal left the mass alone")

        # --- the override, and every report saying so ------------------------
        out = d.call("set_mass_override", feature_id=tyre["id"], mass_g=900.0)
        expect("regen" in out, f"answers its regen: {out}")
        mp = d.call("mass_properties")
        row = mp["bodies"][0]
        expect(row["mass_source"] == "mass_override", f"source: {row}")
        # No basis given: reported as unset, never as one of the three.
        expect(row["mass_override"] == {"mass_g": 900.0, "basis": "unset"},
               f"given: {row}")
        expect(row["material"] == "rubber", f"still rubber: {row}")
        expect(close(row["mass_g"], 900.0), f"mass: {row}")
        expect(close(row["density"], 900.0 / 1e-6 / 1000.0),
               f"effective density: {row}")
        expect(mp["total"]["overridden"] == ["Tyre"], f"total: {mp['total']}")
        # Its inertia is the 900 g cube's: m s^2 / 6.
        expect(close(mp["total"]["inertia_g_mm2"][0][0], 900.0 * 100 / 6),
               f"inertia: {mp['total']}")

        # --- an override on a feature whose body a later one took ----------
        # (docs/inspect/README.md#mass-overrides): refused naming the owner,
        # and the document as it was.
        d.call("add_part", name="row")
        seed = box(d, (0, 0, 0), (10, 10, 10), "Seed")
        row_pat = d.call("add_feature", feature={
            "type": "Pattern", "name": "Row", "kind": "linear",
            "source_id": seed["id"], "axis": {"kind": "x"}, "count": 2,
            "spacing": 20.0})
        before = d.call("mass_properties")["total"]
        refused(d, "set_mass_override", "'Row'", feature_id=seed["id"],
                mass_g=500.0)
        expect(d.call("mass_properties")["total"] == before,
               "the refused override changed nothing")
        d.call("set_mass_override", feature_id=row_pat["id"], mass_g=500.0)
        expect(close(d.call("mass_properties")["total"]["mass_g"], 1000.0),
               "set where the body is, it weighs each copy")

        # --- the assembly's centre of mass and the BOM ----------------------
        d.call("add_assembly", name="car")
        d.call("add_occurrence", part="block", fixed=True)
        d.call("add_occurrence", part="tyre",
               transform={"position": [100, 0, 0],
                          "orientation": [0, 0, 0, 1]})
        am = d.call("mass_properties")
        want_x = (steel_g * 5 + 900.0 * 105) / (steel_g + 900.0)
        expect(close(am["total"]["mass_g"], steel_g + 900.0),
               f"assembly mass: {am['total']}")
        expect(close(am["total"]["center_of_mass_mm"][0], want_x),
               f"assembly centre: {am['total']} vs {want_x}")
        expect(len(am["total"]["overridden"]) == 1 and
               am["total"]["overridden"][0].endswith("/Tyre"),
               f"assembly overridden: {am['total']}")
        tyre_row = next(r for r in am["occurrences"] if "tyre" in r["name"])
        expect(tyre_row["overridden"] == ["Tyre"], f"occurrence: {tyre_row}")

        bom = d.call("bom")
        rows = {r["part"]: r for r in bom["rows"]}
        expect(close(rows["tyre"]["unit_mass_g"], 900.0), f"bom: {rows}")
        expect(rows["tyre"]["overridden"] == ["Tyre"], f"bom row: {rows}")
        expect("overridden" not in rows["block"], f"block: {rows['block']}")

        # --- cleared: the material's again ---------------------------------
        parts = {p["name"]: p for p in d.call("list_parts")["parts"]}
        d.call("set_active_part", index=parts["tyre"]["index"])
        d.call("set_mass_override", feature_id=tyre["id"])
        mp = d.call("mass_properties")
        expect(mp["bodies"][0]["mass_source"] == "material", f"cleared: {mp}")
        expect(close(mp["total"]["mass_g"], rubber["total"]["mass_g"]),
               f"back to rubber: {mp['total']}")
        # And undo brings the override back.
        d.call("undo")
        expect(close(d.call("mass_properties")["total"]["mass_g"], 900.0),
               "undo restores it")
        print("mass_override_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()


if __name__ == "__main__":
    main()
