#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""`tools/format-version.py land` in a scratch repository, with the
pre-commit hook armed: a numbered placeholder that leaves a trailing comment
misaligned is formatted before the commit, so the hook passes and the
landing does not stop there (it once did: "number wtmass's format change
v240"). A JSON file the numbering touches is not reflowed.

Exits 77 (skipped) where git-clang-format cannot be had, as the hook then
checks nothing either.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

HEADER_BASE = """inline constexpr int kVersionLanded = 5;
inline constexpr int kVersionPending = 0;
inline constexpr int kVersion = kVersionLanded + kVersionPending;
inline constexpr int kVersionNEXT = kVersionLanded + 1;
"""
FORMAT_BASE = """# Format

## History

| Version | Change |
|---|---|
| 5 | the last one |

## Pending changes

| Version | Change |
|---|---|
"""
CPP_BASE = """int Old() { return 1; }
"""
# Aligned as clang-format aligns them while the token is `kVersionNEXT`;
# `6` is eleven columns shorter, so the comments are left out of line.
CPP_BRANCH = CPP_BASE + """int a = kVersionNEXT; // the new field
int bb = 2;           // its neighbour
"""


def run(cmd, cwd, check=True):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if check and r.returncode != 0:
        sys.exit(f"format_version_selftest: {' '.join(cmd)} failed "
                 f"(exit {r.returncode}):\n{r.stdout}{r.stderr}")
    return r


def main() -> int:
    if not shutil.which("git-clang-format") and not shutil.which("nix-shell"):
        print("format_version_selftest: no git-clang-format; skipped")
        return 77
    tmp = Path(tempfile.mkdtemp(prefix="lobole_format_version_"))
    try:
        repo = tmp / "repo"
        (repo / "tools").mkdir(parents=True)
        (repo / "src/core/io").mkdir(parents=True)
        (repo / "docs/versioning").mkdir(parents=True)
        (repo / ".githooks").mkdir()
        shutil.copy(ROOT / "tools/format-version.py", repo / "tools")
        shutil.copy(ROOT / ".githooks/pre-commit", repo / ".githooks")
        shutil.copy(ROOT / ".clang-format", repo)
        header = repo / "src/core/io/SerializationInternal.h"
        fmt = repo / "docs/versioning/format.md"
        cpp = repo / "src/feature.cpp"
        js = repo / "src/table.json"
        header.write_text(HEADER_BASE)
        fmt.write_text(FORMAT_BASE)
        cpp.write_text(CPP_BASE)
        js.write_text('{"a": 1}\n')
        git = ["git", "-c", "user.name=t", "-c", "user.email=t@t"]
        run(["git", "init", "-q", "-b", "main"], repo)
        run(["git", "config", "core.hooksPath", ".githooks"], repo)
        run(["git", "add", "."], repo)
        run(git + ["commit", "-q", "--no-verify", "-m", "base"], repo)
        base = run(["git", "rev-parse", "HEAD"], repo).stdout.strip()

        # The branch: a pending bump, written as placeholders.
        header.write_text(HEADER_BASE.replace("kVersionPending = 0",
                                              "kVersionPending = 1"))
        fmt.write_text(FORMAT_BASE + "| vNEXT | a new field |\n")
        cpp.write_text(CPP_BRANCH)
        # A JSON file on an added line, laid out as clang-format would not.
        js.write_text('{"a": 1,\n "since":   "vNEXT"}\n')
        run(["git", "add", "."], repo)
        run(git + ["commit", "-q", "-m", "feat: a new field"], repo)

        env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")
        r = subprocess.run([sys.executable, "tools/format-version.py", "land",
                            "--base", base, "--label", "wtx"], cwd=repo,
                           env=env, capture_output=True, text=True)
        failures = []
        if r.returncode != 0:
            failures.append(f"land failed (exit {r.returncode}):\n"
                            f"{r.stdout}{r.stderr}")
        subject = run(["git", "log", "-1", "--format=%s"], repo).stdout.strip()
        if subject != "chore(format): number wtx's format change v6":
            failures.append(f"the numbering was not committed: {subject!r}")
        if run(["git", "status", "--porcelain"], repo).stdout.strip():
            failures.append("the numbering left the tree dirty:\n" +
                            run(["git", "status", "--porcelain"],
                                repo).stdout)
        got = cpp.read_text()
        # Only the numbered line is formatted, as the hook checks only it:
        # its comment rejoins its neighbour's column.
        want = CPP_BASE + ("int a = 6;            // the new field\n"
                           "int bb = 2;           // its neighbour\n")
        if got != want:
            failures.append(f"feature.cpp not formatted:\n{got}")
        if js.read_text() != '{"a": 1,\n "since":   "v6"}\n':
            failures.append(f"table.json was reflowed: {js.read_text()!r}")
        json.loads(js.read_text())
        for f in failures:
            print("format_version_selftest: FAIL:", f)
        if failures:
            return 1
        print("format_version_selftest: OK")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
