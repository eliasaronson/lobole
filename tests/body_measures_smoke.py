#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A part's bodies are measured off the frame when many are asked at once.

A part imported from a whole car (4096 bodies) held the frame 40 s while
open_project's answer took every body's volume and exact box for its
digest, and 12 s while the first save took every body's input digest. Now
the open answers parked, once a `body-measures` job has measured them on
copies off the frame, and the save waits on the same job for the digests
(docs/ui/long-operations.md#body-measures). The answers are the ones the
frame gave: the digest the open answers with carries the same volumes and
boxes the adds reported, and the saved part reopens with the same.

Usage: body_measures_smoke.py <path-to-designer-binary>
"""
import os
import sys

from smoke_app import launch  # noqa: E402

BODIES = 70  # over the job's floor (ui::kBodyMeasuresMinBodies, 64)


def expect(cond, what):
    if not cond:
        print(f"FAIL: {what}")
        sys.exit(1)


def by_id(digest):
    return {b["created_by"]: b for b in digest["bodies"]}


def main():
    with launch(sys.argv[1]) as app:
        d = app.client
        made = {}
        for i in range(BODIES):
            a = d.call("add_feature", feature={
                "type": "Box", "name": f"b{i}", "on": "Top",
                "mode": "new_body", "offset": [30.0 * i, 0.0],
                "width": 5.0 + 0.1 * i, "depth": 8.0, "height": 3.0})
            for b in a["digest"]["bodies"]:
                made[b["created_by"]] = b
        expect(len(made) == BODIES, f"{len(made)} bodies made")
        path = os.path.join(app.tmp, "many.lob")
        # None of their digests is known yet: the save waits for the job.
        d.call("save_project", path=path)
        expect("Body measures off the frame: 70 bodies" in app.log(),
               "the save's digests were not taken off the frame")
        d.call("new_project")
        before = app.log().count("Body measures off the frame")
        opened = d.call("open_project", path=path)
        expect(app.log().count("Body measures off the frame") == before + 1,
               "the open's digest was not measured off the frame")
        got = by_id(opened["digest"])
        expect(set(got) == set(made),
               f"the open's digest lists {len(got)} of {len(made)} bodies")
        for k, b in made.items():
            g = got[k]
            expect(g["volume_mm3"] == b["volume_mm3"],
                   f"{b['name']}: volume {g['volume_mm3']} opened, "
                   f"{b['volume_mm3']} made")
            expect(g["bbox_min"] == b["bbox_min"] and
                   g["bbox_max"] == b["bbox_max"],
                   f"{b['name']}: box {g['bbox_min']}..{g['bbox_max']} "
                   f"opened, {b['bbox_min']}..{b['bbox_max']} made")
    print("ok")


if __name__ == "__main__":
    main()
