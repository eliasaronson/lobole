#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The action matrix as tests (docs/modeling/README.md#action-matrix).

    action_matrix_smoke.py <designer-binary> --sample
    action_matrix_smoke.py <designer-binary> --shard K/N
    action_matrix_smoke.py <designer-binary> --determinism
    action_matrix_smoke.py <designer-binary> --body
    action_matrix_smoke.py --self-test

--sample is one (design, action, family) in 32 of the reference parts, eight
random designs and the gear, against the committed baseline: the inner loop's
share. --shard K/N is every action on the designs whose name hashes to K,
each shard on one instance of its own (`slow;action_matrix`). --determinism
builds a sample twice in fresh instances and runs every action in it twice.
--body is the body actions (BODY_ACTIONS) on every design, judged against
the baseline's rows for those actions alone: what a plain merge runs when
the branch reaches the matrix's ground (docs/ui/testing.md#what-a-merge-runs;
`action_matrix_body`, label `body_actions`). A regression names the design
and the action.
--self-test feeds the classifier and the ratchet planted answers. Every run
writes into a private directory, never the repo's scratch/; a shard's is
<build>/records/action_matrix-KofN/, kept.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(os.path.dirname(HERE), "tools", "action_matrix.py")
BUILD_JOBS = os.path.join(os.path.dirname(HERE), "tools", "build-jobs")
# A mirror of a ghost body that turned it inside out landed through a plain
# merge that ran no part of the matrix; these four over all 273 designs
# caught it in 69 s at four workers (205 s of CPU).
BODY_ACTIONS = ("body.mirror", "body.pattern_linear", "body.pattern_circular",
                "body.split")
BODY_JOBS = 4


def body_jobs():
    """Four workers, fewer when free memory holds fewer instances."""
    try:
        free = int(subprocess.run([BUILD_JOBS, "1200"], capture_output=True,
                                  text=True, check=True).stdout.strip())
    except (OSError, ValueError, subprocess.CalledProcessError):
        free = 1
    return max(1, min(BODY_JOBS, free))


def main():
    args = sys.argv[1:]
    if args == ["--self-test"]:
        return subprocess.call([sys.executable, TOOL, "self-test"])
    if len(args) < 2:
        sys.exit(__doc__)
    binary, mode = os.path.abspath(args[0]), args[1:]
    keep = len(mode) == 2 and mode[0] == "--shard"
    if keep:
        # A shard's rows, each with its geometry record
        # (docs/inspect/README.md#the-record-of-real-parts), are kept
        # beside the binary for tools/geometry_record.py summary.
        out = os.path.join(os.path.dirname(binary), "records",
                           "action_matrix-" + mode[1].replace("/", "of"))
        shutil.rmtree(out, ignore_errors=True)
        os.makedirs(out)
    else:
        out = tempfile.mkdtemp(prefix="action_matrix_smoke_")
    try:
        cmd = [sys.executable, TOOL, "run", "--binary", binary, "--out", out]
        cmd += ["--jobs", str(body_jobs()) if mode == ["--body"] else "1"]
        if mode == ["--body"]:
            cmd += ["--actions", ",".join(BODY_ACTIONS)]
        elif mode == ["--sample"]:
            cmd.append("--sample")
        elif mode == ["--determinism"]:
            cmd.append("--determinism")
        elif len(mode) == 2 and mode[0] == "--shard":
            cmd += ["--shard", mode[1]]
        else:
            sys.exit(__doc__)
        rc = subprocess.call(cmd)
        if rc != 0 and os.path.exists(os.path.join(out, "report.md")):
            with open(os.path.join(out, "report.md")) as f:
                print(f.read()[:20000])
        return rc
    finally:
        if not keep:
            shutil.rmtree(out, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
