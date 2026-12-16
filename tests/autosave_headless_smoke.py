#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A --headless instance autosaves only when told to
(docs/versioning/README.md#autosave-and-recovery).

Agents and generators drive headless instances over RPC, and every instance
on the machine shares the projects. Autosaving on the person's interval, a
generator's instance left sidecars beside the saved projects it read and
built -- dirtied by a look, or stopped mid-edit -- and the person's next open
of one offered them back as "Recover autosave?".

In a scratch state and config dir whose preference autosaves every second:

  1. --headless with no --autosave: a saved project with an unsaved edit
     gets no sidecar, however long it waits;
  2. --headless --autosave 1: it does.

Usage: autosave_headless_smoke.py <path-to-designer-binary>
"""
import json
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def edited_project(d, path):
    d.call("add_feature", feature={
        "type": "Box", "name": "Saved", "on": "Top",
        "width": 10, "depth": 10, "height": 10})
    d.call("save_project", path=path)
    d.call("add_feature", feature={
        "type": "Box", "name": "Unsaved", "on": "Top",
        "width": 5, "depth": 5, "height": 20})
    expect(d.call("ping")["dirty"], "the project has an unsaved edit")


def main():
    binary = sys.argv[1]
    scratch = tempfile.mkdtemp(prefix="lobole_autosave_headless_")
    config = os.path.join(scratch, "config")
    os.makedirs(os.path.join(config, "lobole"))
    # The person's preference: every second.
    with open(os.path.join(config, "lobole", "settings.json"), "w") as f:
        json.dump({"autosave_interval": 1}, f)
    env = dict(os.environ, XDG_STATE_HOME=os.path.join(scratch, "state"),
               XDG_CONFIG_HOME=config)
    try:
        # 1 -------------------------------------------------------------
        quiet = os.path.join(scratch, "quiet.json")
        with launch(binary, env=env) as app:
            edited_project(app.client, quiet)
            time.sleep(3.0)  # three intervals of the preference
            app.client.call("ping")
            expect(not os.path.exists(quiet + ".autosave"),
                   "a headless instance wrote no autosave on the "
                   "person's interval")

        # 2 -------------------------------------------------------------
        told = os.path.join(scratch, "told.json")
        with launch(binary, extra_args=["--autosave", "1"], env=env) as app:
            edited_project(app.client, told)
            deadline = time.monotonic() + 20.0
            while (not os.path.exists(told + ".autosave")
                   and time.monotonic() < deadline):
                time.sleep(0.2)
            expect(os.path.exists(told + ".autosave"),
                   "--autosave 1 still autosaves a headless instance")
    finally:
        shutil.rmtree(scratch, ignore_errors=True)
    print("autosave_headless_smoke: PASS")


if __name__ == "__main__":
    main()
