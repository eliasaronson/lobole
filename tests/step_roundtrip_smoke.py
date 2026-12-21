#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A part written to STEP and read back is the part: its volume, its solids,
its faces, and a valid B-Rep.

The three designs the fuzzer's `--metamorphic` STEP check failed on
(docs/interchange/README.md#step-round-trip):

- a hemisphere cut into a block's face, which came back 8181 mm3 short --
  the whole sphere cut gone -- because the writer turned the left-handed
  sphere right-handed and left its face's parameters outside the sphere's
  first period, and the reader closed the face across three half-turns;
- a half revolve with a cylinder cut tangent to its outer wall, which came
  back `unorientable`: the hole's circle touches the face's edge at one
  vertex, and the writer's vertex split gave that closed edge a second
  vertex at one end only;
- a body of two disjoint solids, which the check read back as one solid
  because it counted get_state's bodies, which carry no `solids`; the file
  always held both.

Usage: step_roundtrip_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402

XY = {"normal": [0, 0, 1], "origin": [0, 0, 0], "uAxis": [1, 0, 0]}

DESIGNS = {
    # step-46: a block, three through holes, a Ø25 sphere cut centred on a
    # side face (a hemisphere, its rim crossing a hole).
    "hemisphere cut": [
        {"type": "Box", "name": "Base", "on": "Top", "width": 30.0,
         "depth": 40.0, "height": 40.0, "ids": [100, 101]},
        {"type": "Sketch", "name": "HS1", "id": 111,
         "plane": {"origin": [-15.0, 0.0, 17.5], "normal": [-1.0, 0.0, 0.0],
                   "uAxis": [0.0, 1.0, 0.0]},
         "entities": [{"type": "point", "p": [10.0, -12.5]},
                      {"type": "point", "p": [-10.0, -5.0]},
                      {"type": "point", "p": [7.5, 7.5]}]},
        {"type": "Hole", "name": "H1", "id": 110, "hole_kind": "simple",
         "sketch_id": 111, "diameter": 3.5, "depth": 20.0, "through": True},
        {"type": "Sphere", "name": "P3", "ids": [130, 131], "diameter": 25.0,
         "mode": "cut", "offset": [-2.0, 0.0],
         "on": {"feature_id": 100, "element": "100/g1539613994;M110"}},
    ],
    # step-5: half a revolved ring, a Ø7.5 cylinder cut from its end face
    # whose wall touches the ring's outer wall along a line.
    "tangent cylinder cut": [
        {"type": "Sketch", "name": "Base section", "id": 101,
         "plane": {"origin": [0, 0, 0], "normal": [0, 1, 0],
                   "uAxis": [1, 0, 0]},
         "entities": [{"type": "rect", "c1": [0.0, 0], "c2": [22.5, -30.0]}]},
        {"type": "Revolve", "name": "Base", "id": 100, "sketch_id": 101,
         "axis": {"kind": "custom", "origin": [0, 0, 0],
                  "direction": [0, 0, 1]},
         "angle_deg": 180.0, "mode": "new_body"},
        {"type": "Cylinder", "name": "P1", "ids": [110, 111], "diameter": 7.5,
         "height": 10.0, "mode": "cut", "offset": [7.5, -2.5],
         "reversed": True, "on": {"feature_id": 100, "element": "100/cap0"}},
    ],
    # step-25: a boss on a block, mirrored across XZ to where the block is
    # not: one body of two disjoint solids.
    "two solids": [
        {"type": "Sketch", "name": "Base sketch", "id": 101, "plane": XY,
         "entities": [
             {"type": "line", "a": [-20.0, -30.0], "b": [20.0, -30.0]},
             {"type": "line", "a": [20.0, -30.0], "b": [20.0, 0]},
             {"type": "arc", "center": [0, 0], "radius": 20.0,
              "start_angle_deg": 0, "end_angle_deg": 180},
             {"type": "line", "a": [-20.0, 0], "b": [-20.0, -30.0]}]},
        {"type": "Extrude", "name": "Base", "id": 100, "sketch_id": 101,
         "distance": 10.0, "mode": "new_body"},
        {"type": "Sketch", "name": "S1", "id": 111,
         "plane": {"origin": [0.0, -30.0, 10.0], "normal": [0.0, -1.0, 0.0],
                   "uAxis": [1.0, 0.0, 0.0]},
         "entities": [{"type": "circle", "center": [0.0, -10.0],
                       "radius": 10.0}]},
        {"type": "Extrude", "name": "E1", "id": 110, "sketch_id": 111,
         "distance": 20.0, "mode": "add"},
        {"type": "Pattern", "name": "Pat2", "id": 120, "kind": "mirror",
         "source_id": 110, "base_plane": "xz"},
    ],
}


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def faces(d):
    els = d.call("list_elements")
    return [len(b.get("faces", [])) + b.get("unnamed_faces", 0)
            for b in els.get("bodies", [])]


def data_section(path):
    """The file past its header, which carries the time it was written."""
    text = open(path).read()
    return text[text.index("DATA;"):]


def pmi(d, tmp):
    """A part's GD&T goes in as semantic PMI (docs/interchange/README.md#pmi),
    the reply says so, and `pmi: false` writes the file a part without any
    writes."""
    d.call("new_project")
    box = d.call("add_feature", feature={
        "type": "Box", "name": "Block", "on": "Top", "width": 60.0,
        "depth": 40.0, "height": 20.0})["id"]
    planar = [f for b in d.call("list_elements")["bodies"]
              for f in b.get("faces", []) if f.get("kind") == "plane"]

    def by_normal(f):
        n = f["normal"]
        axis = max(range(3), key=lambda k: abs(n[k]))
        return 2 * axis + (1 if n[axis] > 0 else 0)
    faces = [f["name"] for f in sorted(planar, key=by_normal)]
    plain = os.path.join(tmp, "pmi_none.step")
    first = d.call("export_step", path=plain)
    expect(first["pmi"] == {"schema": "AP214", "datums": 0, "dimensions": 0,
                            "tolerances": 0, "not_written": []},
           f"no GD&T, no PMI: {first}")

    a = d.call("set_datum_feature", feature_id=box, element=faces[4],
               letter="A")
    d.call("set_geometric_tolerance",
           faces=[{"feature_id": box, "element": faces[4]}],
           symbol="flatness", tolerance_mm=0.05)
    d.call("set_geometric_tolerance",
           faces=[{"feature_id": box, "element": faces[5]}],
           symbol="parallelism", tolerance_mm=0.1, datums=["A"])
    d.call("set_tolerance", feature_id=box, element=faces[0],
           b={"feature_id": box, "element": faces[1]},
           lower=-0.02, upper=0.05)
    path = os.path.join(tmp, "pmi.step")
    r = d.call("export_step", path=path)
    expect(r["pmi"] == {"schema": "AP242", "datums": 1, "dimensions": 1,
                        "tolerances": 2, "not_written": []},
           f"the part's GD&T written: {r}")
    head = open(path).read(4000)
    expect("AP242" in head, "the file names AP242")
    off = os.path.join(tmp, "pmi_off.step")
    r = d.call("export_step", path=off, pmi=False)
    expect(r["pmi"]["schema"] == "AP214" and r["pmi"]["tolerances"] == 0,
           f"pmi off: {r}")
    expect(data_section(off) == data_section(plain),
           "pmi: false writes the file the part wrote with no GD&T")

    # The AP242 file still reads back as the part.
    d.call("add_part", name="Back")
    d.call("set_active_part", name="Back")
    back = d.call("import_step", path=path,
                  keep_origin=True)["digest"]["bodies"]
    expect(len(back) == 1 and abs(back[0]["volume_mm3"] - 48000.0) < 1e-6,
           f"the block reads back: {back}")
    refused_call(d, "export_step", "pmi", path=off,
                 pmi="yes")
    expect(a["letter"] == "A", a)


def refused_call(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused, but not with {needle}: "
               f"{e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_step_roundtrip_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        for name, design in DESIGNS.items():
            d.call("new_project")
            built = None
            for feature in design:
                r = d.call("add_feature", feature=feature)
                expect(not r.get("regen", {}).get("failed"),
                       f"{name}: {feature['name']} failed: {r.get('regen')}")
                built = r["digest"]["bodies"]
            built_faces = faces(d)
            expect(d.call("check_geometry")["ok"], f"{name}: built invalid")
            path = os.path.join(tmp, name.replace(" ", "_") + ".step")
            d.call("export_step", path=path)
            d.call("add_part", name="Back")
            d.call("set_active_part", name="Back")
            back = d.call("import_step", path=path,
                          keep_origin=True)["digest"]["bodies"]
            geom = d.call("check_geometry")
            expect(geom["ok"], f"{name}: read back invalid: {geom['bodies']}")
            expect(len(back) == len(built),
                   f"{name}: {len(built)} bodies written, {len(back)} read")
            for b, r in zip(built, back):
                expect(r["solids"] == b["solids"],
                       f"{name}: {b['solids']} solids written, "
                       f"{r['solids']} read")
                # The writer turns a left-handed surface right-handed, and
                # the volume integrates over it again: parts in 1e-6.
                expect(abs(r["volume_mm3"] - b["volume_mm3"])
                       <= 1e-6 * b["volume_mm3"],
                       f"{name}: {b['volume_mm3']:.4f} mm3 written, "
                       f"{r['volume_mm3']:.4f} read")
            expect(faces(d) == built_faces,
                   f"{name}: {built_faces} faces written, {faces(d)} read")
            print(f"{name}: {built[0]['volume_mm3']:.3f} mm3, "
                  f"{built[0]['solids']} solid(s), {built_faces} faces: "
                  f"read back the same")
        pmi(d, tmp)
        print("step_roundtrip_smoke: OK")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
