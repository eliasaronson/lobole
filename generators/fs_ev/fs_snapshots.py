# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What one stage hands another as a snapshot file (snapshots/), read here
so that the reader imports nothing of the writer: a stage's key follows its
imports, and the snapshot (which build.py hashes) carries the change."""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SYSTEMS_JSON = os.path.join(HERE, "snapshots", "bodywork_systems.json")


def systems_snapshot():
    """What the systems (fs_systems.write_bodywork_snapshot) ask of the
    bodywork and the controls: the sidepods' radiator inlet, the harness's
    pass-throughs of the body panels and the firewall, the pedal tray's
    holes."""
    if not os.path.exists(SYSTEMS_JSON):
        return {}
    return json.load(open(SYSTEMS_JSON))
