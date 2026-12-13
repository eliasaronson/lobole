#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""DIN 3017-1 hose clamps over the RPC
(docs/parts/README.md#hose-clamps).

- A 20 mm hose between two barbs, fit_hose_clamp at both ends: the range
  that holds 20 mm with the smallest upper end (12-22x9), on the run's
  axis one band width in from each port; the band touches the hose
  (contact_report), and the BOM has one row of two with its designation.
- route_report's clamp rows pass; the hose's section grown to 25 mm,
  both fail naming the range.
- Refused, changing nothing: a second clamp on an end, a band the table
  has not, a hose no range holds, a size add_hose_clamp does not carry.

Usage: hose_clamp_smoke.py <path-to-designer-binary>
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(d, method, **params):
    try:
        d.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- the message is the point
        return str(e)
    raise AssertionError(f"{method} was not refused")


def frame(d, name, z, x):
    d.call("add_feature", feature={
        "type": "Frame", "name": name, "kind": "explicit",
        "origin": [0, 0, 0], "z_axis": list(z), "x_axis": list(x)})


def clamp_rows(d, route):
    rep = d.call("route_report", route=route)["routes"][0]
    return [c for c in rep["checks"] if c["name"] == "clamp"]


def main(binary):
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        d.call("add_part", name="Pump")
        d.call("set_active_part", name="Pump")
        frame(d, "out", [1, 0, 0], [0, 0, 1])
        d.call("add_part", name="Radiator")
        d.call("set_active_part", name="Radiator")
        frame(d, "in", [-1, 0, 0], [0, 0, 1])
        d.call("add_assembly", name="Car")
        d.call("set_active_part", name="Car")
        pump = d.call("add_occurrence", part="Pump", fixed=True)["id"]
        rad = d.call("add_occurrence", part="Radiator", fixed=True,
                     transform={"position": [400, 100, 0],
                                "orientation": [0, 0, 0, 1]})["id"]
        hose = d.call("add_route", kind="hose", name="Coolant", od_mm=20.0,
                      wall_mm=3.5, min_bend_radius_mm=60.0,
                      nodes=[{"stop": {"occurrence": pump, "frame": "out"}},
                             {"stop": {"occurrence": rad, "frame": "in"}}])
        expect(not hose.get("error"), f"the hose builds: {hose.get('error')}")
        rows = clamp_rows(d, hose["id"])
        expect(len(rows) == 2 and all(c["status"] == "unchecked"
                                      for c in rows),
               "unclamped ends are unchecked, not failed")

        dry = d.call("fit_hose_clamp", route="Coolant", end="start",
                     dry_run=True)
        expect(dry["occurrence"] is None and dry["size"] == "12-22x9",
               f"a dry run sizes it and places nothing: {dry['size']}")
        a = d.call("fit_hose_clamp", route="Coolant", end="start")
        b = d.call("fit_hose_clamp", route=hose["id"], end="end")
        expect(a["designation"] == "DIN 3017 A 12-22x9",
               f"the range holding 20 mm: {a['designation']}")
        pa, pb = a["position"], b["position"]
        expect(abs(pa[0] - 9.0) < 1e-6 and abs(pa[1]) < 1e-6,
               f"one band width in from the pump's port, on its axis: {pa}")
        expect(abs(pb[0] - 391.0) < 1e-6 and abs(pb[1] - 100.0) < 1e-6,
               f"and from the radiator's: {pb}")

        contact = d.call("contact_report")
        route_occ = hose["occurrence"]
        touching = [p for p in contact["pairs"]
                    if {p.get("a_id"), p.get("b_id")} in
                    ({a["occurrence"], route_occ},
                     {b["occurrence"], route_occ})]
        expect(len(touching) == 2 and
               all(p["state"] == "touching" for p in touching),
               f"each band touches the hose: "
               f"{[(p['state'], p['distance']) for p in touching]}")

        bom = [r for r in d.call("bom")["rows"]
               if r.get("standard") == "din3017-1"]
        expect(len(bom) == 1 and bom[0]["quantity"] == 2 and
               bom[0]["designation"] == "A 12-22x9",
               f"one BOM row of two: {bom}")
        rows = clamp_rows(d, hose["id"])
        expect(len(rows) == 2 and all(c["status"] == "pass" for c in rows),
               f"both ends clamped: {[c['note'] for c in rows]}")

        before = len(d.call("list_occurrences")["occurrences"])
        why = refused(d, "fit_hose_clamp", route="Coolant", end="start")
        expect("already clamped" in why, f"one clamp to an end: {why}")
        why = refused(d, "fit_hose_clamp", route="Coolant", end="start",
                      band_mm=12)
        expect("9, 13" in why, f"a band it has not, naming them: {why}")
        why = refused(d, "add_hose_clamp", size="20-30x9", clamp_d_mm=25)
        expect("20-32x9" in why, f"a size it does not carry: {why}")
        why = refused(d, "add_hose_clamp", size="20-32x9", clamp_d_mm=18)
        expect("20 to 32" in why, f"a diameter outside its range: {why}")
        expect(len(d.call("list_occurrences")["occurrences"]) == before,
               "and nothing was placed")

        d.call("set_route", route=hose["id"], od_mm=25.0, wall_mm=3.5,
               min_bend_radius_mm=75.0)
        rows = clamp_rows(d, hose["id"])
        expect(len(rows) == 2 and all(c["status"] == "fail" and
                                      "12 to 22" in c["note"]
                                      for c in rows),
               f"a grown hose fails both clamps: {[c['note'] for c in rows]}")
        rep = d.call("route_report", route=hose["id"])["routes"][0]
        expect(rep["pass"] is False, "and the route with them")

        listed = d.call("list_hose_clamps", fits_od_mm=25, band_mm=13)
        expect([c["size"] for c in listed["clamps"]] ==
               ["16-27x13", "20-32x13", "25-40x13"],
               f"list_hose_clamps narrows: {listed['clamps']}")


if __name__ == "__main__":
    main(sys.argv[1])
    print("hose_clamp_smoke: PASS")
