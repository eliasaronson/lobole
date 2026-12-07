#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An imported part keeps its geometry, says what failed, and stays saved.

docs/interchange/README.md#the-file-is-kept-in-the-document,
docs/ui/long-operations.md#import. The car's wheels opened with no rims: the
rim part's Imports named a STEP in a worktree deleted since, the open rebuilt
them, they failed, and open_project said nothing. Now:

- a save keeps a copy of every Import's file in the document; with the file
  deleted, the project reopens with its bodies and no failure;
- a feature that does fail on open is in open_project's own reply
  (`failed_features`, part, feature, error), with a `warning`;
- opening a project and only reading it -- an assembly tab, interference,
  mass_properties -- leaves it saved;
- an import whose client goes away lands whole (the reply to a timeout says
  "do not send it again");
- one imported body is named after its feature, so renaming the feature
  renames it; a placement takes an axis and an angle;
- an open body's mass is refused, and so is a mass override on it.

Usage: import_store_smoke.py <path-to-designer-binary>
"""
import json
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402
from lobole.client import Client  # noqa: E402

FIXTURES = os.path.join(HERE, "fixtures", "import")


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def refused(call, *args, **kwargs):
    try:
        call(*args, **kwargs)
    except Exception as e:  # noqa: BLE001 -- the message is the point
        return str(e)
    return ""


def wait_for(cond, what, timeout=60.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        got = cond()
        if got:
            return got
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def main():
    binary = sys.argv[1]
    with tempfile.TemporaryDirectory(prefix="lobole-import-store-") as tmp:
        vendor = os.path.join(tmp, "vendor")
        os.makedirs(vendor)
        src = os.path.join(vendor, "Inner Half.STEP")
        shutil.copy(os.path.join(FIXTURES, "box-lobole.step"), src)
        open_src = os.path.join(vendor, "open.step")
        shutil.copy(os.path.join(FIXTURES, "box-open.step"), open_src)
        project = os.path.join(tmp, "car.lob")

        with launch(binary) as app:
            d = app.client
            d.call("rename_part", part=0, new_name="rim")
            rep = d.call("import_step", path=src, placement={
                "rotate_axis": [0, 0, 1], "rotate_angle_deg": 90})
            expect(rep.get("bodies") == 1, f"import: {rep}")
            state = d.call("get_state")
            imp = state["features"][-1]
            body = state["bodies"][0]
            # One body: the feature's name, which the file gave it.
            expect(body["name"] == imp["name"] == "Inner Half",
                   f"body {body['name']!r}, feature {imp['name']!r}")
            # The quarter turn about Z, written as Euler angles.
            spec = dict(imp)
            expect(spec["placement"]["rotate_deg"] == [0.0, 0.0, 90.0],
                   f"placement {spec.get('placement')}")
            # Renaming the feature renames its body.
            for key in ("id", "index", "error", "warning",
                        "after_earlier_failure"):
                spec.pop(key, None)
            spec["name"] = "Rim inner half"
            d.call("modify_feature", feature_id=imp["id"], feature=spec)
            names = [b["name"] for b in d.call("get_state")["bodies"]]
            expect(names == ["Rim inner half"], f"after rename: {names}")

            # An open body: its mass is refused, and an override on it.
            d.call("add_part", name="damper")
            d.call("set_active_part", part="damper")
            d.call("import_step", path=open_src)
            said = refused(d.call, "mass_properties")
            expect("is open" in said, f"mass_properties of an open body: "
                   f"{said or 'answered'}")
            said = refused(d.call, "set_mass_override", body=0, mass_g=450)
            expect("is open" in said, f"set_mass_override on an open body: "
                   f"{said or 'accepted'}")

            # An assembly of the rim, to read on reopen.
            d.call("add_assembly", name="wheel")
            d.call("set_active_part", part="wheel")
            d.call("add_occurrence", part="rim")
            d.call("save_project", path=project)
            expect(not d.call("ping")["dirty"], "dirty right after a save")

        # The source deleted -- the worktree it was in is gone.
        shutil.rmtree(vendor)
        with launch(binary) as app:
            d = app.client
            rep = d.call("open_project", path=project)
            expect(rep.get("failed_features") == [],
                   f"open with the file gone: {rep.get('failed_features')}")
            expect(not d.call("ping")["dirty"], "dirty right after an open")
            d.call("set_active_part", part="rim")
            bodies = d.call("get_state")["bodies"]
            expect(len(bodies) == 1, f"rim bodies with the file gone: "
                   f"{bodies}")
            # Reading only: an assembly tab, its interference, a mass.
            d.call("set_active_part", part="wheel")
            d.call("interference")
            d.call("set_active_part", part="rim")
            d.call("mass_properties")
            expect(not d.call("ping")["dirty"],
                   "reading the project left it unsaved")

        # A feature that fails on open is in open_project's reply. The copy
        # and the bake both taken away, the Import has nothing to build from.
        rim = os.path.join(project, "parts", "rim")
        for name in os.listdir(os.path.join(rim, "features")):
            p = os.path.join(rim, "features", name)
            with open(p) as fh:
                feature = json.load(fh)
            if feature.get("type") == "Import":
                feature.pop("stored", None)
                with open(p, "w") as fh:
                    json.dump(feature, fh, indent=2)
        shutil.rmtree(os.path.join(rim, "assets"), ignore_errors=True)
        shutil.rmtree(os.path.join(rim, "geometry"), ignore_errors=True)
        with launch(binary) as app:
            d = app.client
            rep = d.call("open_project", path=project)
            failed = rep.get("failed_features") or []
            expect(len(failed) == 1 and failed[0]["part"] == "rim" and
                   failed[0]["feature"] == "Rim inner half" and
                   "Inner Half.STEP" in failed[0]["error"],
                   f"failed_features: {failed}")
            expect("failed to build" in rep.get("warning", ""),
                   f"open warning: {rep.get('warning')!r}")

        # An import outlives the client that asked for it: it lands whole.
        shutil.copy(os.path.join(FIXTURES, "box-lobole.step"),
                    os.path.join(tmp, "late.step"))
        with launch(binary,
                    env={"LOBOLE_TEST_IMPORT_HOLD_MS": "1500"}) as app:
            other = Client.wait_for(app.port)
            before = len(other.call("get_state")["features"])
            gone = Client.wait_for(app.port)
            gone.sock.sendall((json.dumps({
                "id": 1, "method": "import_step",
                "params": {"path": os.path.join(tmp, "late.step")}})
                + "\n").encode())
            wait_for(lambda: [j for j in other.call("background_jobs")["jobs"]
                              if j["kind"] == "import"], "the import job")
            gone.close()
            wait_for(lambda: len(other.call("get_state")["features"]) ==
                     before + 1, "the import to land after its client left")
            other.close()
    print("import_store_smoke: ok")


if __name__ == "__main__":
    main()
