#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Live terminal dashboard for open plans, completed stages, and active worktrees.

Plan files in docs/plans/ deliberately carry no status markers or decision logs
(docs/README.md). This tool leaves them untouched and combines three sources:

  1. Structure parsed directly from docs/plans/*.md (stage tables, Build order /
     Stages lists, Stage N headings, numbered work items, and touched files).
  2. Live machine and git telemetry:
     - active git worktrees (`git worktree list`) and unmerged `wt*` branches,
       matched to plans and stages by touched file paths and branch/commit clues;
     - active compile and test claims (`/tmp/lobole-cpu-claims-<uid>/*`) plus
       system memory (`/proc/meminfo`) and load (`/proc/loadavg`);
     - claimed scratch ports (`~/.local/state/lobole/port-claims/*.json`) and
       live app instances (`~/.local/state/lobole/instances/*.json`).
  3. External stage progress stored in `~/.local/state/lobole/plans.json`
     (toggleable interactively with Space/d or via `tools/plans-tui.py mark`),
     augmented by automatic git/codebase inference (e.g. prose "Stages 1-4 ...
     have landed", "(closed)" rows, or newly planned files already on `main`).

Usage:
    tools/plans-tui.py                           # interactive curses TUI
    tools/plans-tui.py --once                    # print snapshot to stdout
    tools/plans-tui.py --once --active           # only active / in-progress plans
    tools/plans-tui.py --json                    # machine-readable JSON snapshot
    tools/plans-tui.py mark <plan> <stage> done  # record stage done|pending|auto
    tools/plans-tui.py --self-test               # run parser & matcher checks
    tools/plans-tui.py --check-aliases           # every branch alias names an open plan
"""

from __future__ import annotations

import argparse
import curses
import glob
import json
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parent.parent
PLANS_DIR = ROOT / "docs" / "plans"
DEV_WATCH_PORT = 8799

NON_STAGE_H2 = {
    "problem",
    "the problem",
    "the problem left",
    "what the app already does",
    "what the app has",
    "what is missing",
    "files",
    "what it touches",
    "verification",
    "verified by",
    "how it is verified",
    "risks",
    "format",
    "not in it",
}

STAGE_SECTION_H2 = {
    "stages",
    "build order",
    "order",
}

SHAPE_SECTION_H2 = {
    "shape of the fix",
    "the shape of the fix",
    "the shape of the work",
}


def state_home() -> Path:
    xdg = os.environ.get("XDG_STATE_HOME")
    if xdg:
        return Path(xdg) / "lobole"
    return Path.home() / ".local" / "state" / "lobole"


def state_file_path() -> Path:
    override = os.environ.get("LOBOLE_PLANS_STATE")
    if override:
        return Path(override)
    return state_home() / "plans.json"


def load_saved_state() -> dict[str, Any]:
    path = state_file_path()
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
            if isinstance(data, dict):
                return data
    except (OSError, json.JSONDecodeError):
        pass
    return {"stages": {}, "worktrees": {}}


def save_state(data: dict[str, Any]) -> None:
    path = state_file_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, sort_keys=True)
        f.write("\n")
    os.replace(tmp, path)


@dataclass
class Stage:
    id: str
    title: str
    files: set[str] = field(default_factory=set)
    new_files: set[str] = field(default_factory=set)
    inferred_done: bool = False
    inferred_reason: str = ""
    status: str = "pending"  # done | active | branched | pending
    status_source: str = ""  # manual | prose | git | worktree
    active_branches: list[str] = field(default_factory=list)


@dataclass
class Plan:
    slug: str
    title: str
    path: Path
    stages: list[Stage] = field(default_factory=list)
    files: set[str] = field(default_factory=set)
    active_branches: list[str] = field(default_factory=list)

    @property
    def done_count(self) -> int:
        return sum(1 for s in self.stages if s.status == "done")

    @property
    def active_count(self) -> int:
        return sum(1 for s in self.stages if s.status in ("active", "branched"))

    @property
    def total_count(self) -> int:
        return len(self.stages)


@dataclass
class CpuClaim:
    pid: int
    jobs: int
    mem_mb: int
    what: str
    cwd: str = ""


@dataclass
class AppInstance:
    port: int
    pid: int
    kind: str
    project: str
    cwd: str = ""


@dataclass
class WorkStream:
    name: str  # branch name
    path: str  # worktree path, or "" if branch-only
    head: str
    ahead: int = 0
    dirty: int = 0
    port: int | None = None
    touched_files: set[str] = field(default_factory=set)
    subjects: list[str] = field(default_factory=list)
    claims: list[CpuClaim] = field(default_factory=list)
    instances: list[AppInstance] = field(default_factory=list)
    matched_plan: str = ""
    matched_stages: list[str] = field(default_factory=list)


def clean_md(text: str) -> str:
    """Strip lightweight markdown emphasis/links for compact TUI display."""
    text = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", text)
    text = text.replace("**", "").replace("`", "")
    text = re.sub(r"\s+", " ", text).strip()
    return text.rstrip(".:;—-")


def expand_braces(token: str) -> list[str]:
    m = re.search(r"\{([^{}]+)\}", token)
    if not m:
        return [token]
    prefix = token[: m.start()]
    suffix = token[m.end() :]
    out: list[str] = []
    for part in m.group(1).split(","):
        out.extend(expand_braces(prefix + part.strip() + suffix))
    return out


PATH_ROOTS = (
    "src/",
    "tests/",
    "tools/",
    "python/",
    "generators/",
    "docs/",
    "assets/",
    "api/",
    "packaging/",
    "benchmarks/",
    ".github/",
)
STANDALONE_FILES = {"CMakeLists.txt", "flake.nix", "shell.nix"}


def extract_paths_from_line(line: str) -> tuple[set[str], set[str]]:
    """Return (all_paths, marked_new_paths) mentioned on a plan line."""
    paths: set[str] = set()
    new_paths: set[str] = set()
    last_dir = ""
    raw_tokens = re.findall(
        r"[A-Za-z0-9_./*{}-]+(?:\{[A-Za-z0-9_,.-]+\}[A-Za-z0-9_./*-]*)?",
        line,
    )
    is_line_new = bool(re.search(r"\bnew\b", line, re.IGNORECASE))
    for tok in raw_tokens:
        tok = tok.strip(".,:;()[]")
        if not tok:
            continue
        for exp in expand_braces(tok):
            exp = exp.rstrip("/")
            if any(exp.startswith(r) for r in PATH_ROOTS) or exp in STANDALONE_FILES:
                if exp.startswith("docs/plans/"):
                    continue
                paths.add(exp)
                if "/" in exp and not exp.endswith("*"):
                    last_dir = exp.rsplit("/", 1)[0]
                if is_line_new:
                    new_paths.add(exp)
            elif (
                last_dir
                and re.match(r"^[A-Za-z0-9_*.-]+\.(?:h|cpp|py|sh|md|json|nix)$", exp)
            ):
                full = f"{last_dir}/{exp}"
                if not full.startswith("docs/plans/"):
                    paths.add(full)
                    if is_line_new:
                        new_paths.add(full)
    return paths, new_paths


def parse_plan_file(path: Path) -> Plan:
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    slug = path.stem
    title = slug
    for ln in lines:
        if ln.startswith("# "):
            title = clean_md(ln[2:])
            break

    # Split into H2 sections.
    h2_sections: list[tuple[str, list[str]]] = []
    cur_h2 = ""
    cur_lines: list[str] = []
    for ln in lines:
        if ln.startswith("## "):
            if cur_h2 or cur_lines:
                h2_sections.append((cur_h2, cur_lines))
            cur_h2 = ln[3:].strip()
            cur_lines = []
        else:
            cur_lines.append(ln)
    if cur_h2 or cur_lines:
        h2_sections.append((cur_h2, cur_lines))

    all_files: set[str] = set()
    stage_file_hints: dict[str, set[str]] = {}
    stage_new_hints: dict[str, set[str]] = {}

    for h2, body in h2_sections:
        for ln in body:
            p_set, n_set = extract_paths_from_line(ln)
            if not p_set:
                continue
            all_files |= p_set
            m_st = re.match(
                r"^\s*(?:[-*]\s*)?(?:\*\*)?(?:Stage\s+)?([0-9]+|[A-E])\b[.:)\s]*",
                ln,
                re.IGNORECASE,
            )
            if m_st:
                key = m_st.group(1).upper()
                stage_file_hints.setdefault(key, set()).update(p_set)
                stage_new_hints.setdefault(key, set()).update(n_set)

    stages: list[Stage] = []

    # 1. Explicit `## Stages` / `## Build order` / `## Order` section.
    for h2, body in h2_sections:
        if h2.lower().strip() not in STAGE_SECTION_H2:
            continue
        # Detect prose "Stages 1-4 ... have landed" (may wrap across lines).
        section_text = " ".join(ln.strip() for ln in body if ln.strip())
        for m_landed in re.finditer(
            r"Stages?\s+(\d+)(?:\s*[-–]\s*(\d+))?[^.]*\bhave landed\b",
            section_text,
            re.IGNORECASE,
        ):
            a = int(m_landed.group(1))
            b = int(m_landed.group(2) or a)
            for k in range(a, b + 1):
                stages.append(
                    Stage(
                        id=str(k),
                        title=f"Stage {k} (landed earlier)",
                        inferred_done=True,
                        inferred_reason="prose in plan",
                    )
                )
        # Check markdown table rows: | # | what | ... |
        table_rows: list[tuple[str, str, set[str], set[str]]] = []
        for ln in body:
            s = ln.strip()
            if not (s.startswith("|") and s.endswith("|")):
                continue
            cells = [c.strip() for c in s.strip("|").split("|")]
            if len(cells) < 2:
                continue
            if re.match(r"^[-:]+$", cells[0]) or cells[0].lower() in (
                "#",
                "stage",
                "step",
                "file",
            ):
                continue
            sid = clean_md(cells[0])
            stitle = clean_md(cells[1])
            if sid and stitle:
                p_set, n_set = extract_paths_from_line(ln)
                table_rows.append((sid, stitle, p_set, n_set))
        if table_rows:
            for sid, stitle, p_set, n_set in table_rows:
                stages.append(
                    Stage(
                        id=sid,
                        title=f"Stage {sid}: {stitle}"
                        if re.match(r"^\d+$", sid)
                        else f"{sid}: {stitle}",
                        files=p_set | stage_file_hints.get(sid.upper(), set()),
                        new_files=n_set | stage_new_hints.get(sid.upper(), set()),
                    )
                )
            break

        # Numbered list items inside Stages / Build order / Order.
        list_items: list[tuple[str, str, str]] = []
        cur_id = ""
        cur_text: list[str] = []
        for ln in body:
            m_num = re.match(r"^(\d+)\.\s+(.*)$", ln)
            if m_num:
                if cur_id:
                    list_items.append((cur_id, cur_text[0], " ".join(cur_text)))
                cur_id = m_num.group(1)
                cur_text = [m_num.group(2).strip()]
            elif cur_id and (ln.startswith("   ") or ln.startswith("\t")) and ln.strip():
                cur_text.append(ln.strip())
            elif cur_id and not ln.strip():
                list_items.append((cur_id, cur_text[0], " ".join(cur_text)))
                cur_id = ""
                cur_text = []
        if cur_id:
            list_items.append((cur_id, cur_text[0], " ".join(cur_text)))

        if list_items:
            for sid, first_ln, full_ln in list_items:
                p_set, n_set = extract_paths_from_line(full_ln)
                raw_clean = clean_md(first_ln)
                closed = bool(re.match(r"^\(closed\)", raw_clean, re.IGNORECASE))
                short = raw_clean
                if len(short) > 88:
                    short = short[:85].rsplit(" ", 1)[0] + "…"
                stages.append(
                    Stage(
                        id=sid,
                        title=f"{sid}. {short}",
                        files=p_set | stage_file_hints.get(sid.upper(), set()),
                        new_files=n_set | stage_new_hints.get(sid.upper(), set()),
                        inferred_done=closed,
                        inferred_reason="marked (closed) in plan" if closed else "",
                    )
                )
            break

    # 2. Fallback: `### Stage N: ...` or `### 1. ...` / `### A. ...` headings.
    if not stages:
        h3_stages: list[tuple[str, str, list[str]]] = []
        for h2, body in h2_sections:
            if h2.lower().strip() in NON_STAGE_H2:
                continue
            cur_sid = ""
            cur_stitle = ""
            cur_sbody: list[str] = []
            for ln in body:
                m_h3 = re.match(
                    r"^###\s+(?:(Stage|Phase)\s+(\d+)\s*:\s*(.*)|([0-9]+|[A-E])\.\s+(.*))$",
                    ln,
                    re.IGNORECASE,
                )
                if m_h3:
                    if cur_sid:
                        h3_stages.append((cur_sid, cur_stitle, cur_sbody))
                    if m_h3.group(2):
                        kind = m_h3.group(1).capitalize()
                        cur_sid = m_h3.group(2)
                        cur_stitle = f"{kind} {cur_sid}: {clean_md(m_h3.group(3))}"
                    else:
                        cur_sid = m_h3.group(4).upper()
                        cur_stitle = f"{cur_sid}. {clean_md(m_h3.group(5))}"
                    cur_sbody = []
                elif cur_sid:
                    cur_sbody.append(ln)
            if cur_sid:
                h3_stages.append((cur_sid, cur_stitle, cur_sbody))

        if h3_stages:
            if h3_stages[0][0].isdigit():
                first_n = int(h3_stages[0][0])
                if 1 < first_n <= 6:
                    for k in range(1, first_n):
                        stages.append(
                            Stage(
                                id=str(k),
                                title=f"Stage {k} (landed earlier)",
                                inferred_done=True,
                                inferred_reason="precedes first remaining stage",
                            )
                        )
            for sid, stitle, sbody in h3_stages:
                p_set: set[str] = set(stage_file_hints.get(sid.upper(), set()))
                n_set: set[str] = set(stage_new_hints.get(sid.upper(), set()))
                for ln in sbody:
                    lp, ln_new = extract_paths_from_line(ln)
                    p_set |= lp
                    n_set |= ln_new
                stages.append(
                    Stage(id=sid, title=stitle, files=p_set, new_files=n_set)
                )

    # 3. Fallback: numbered items under Shape of the fix / work sections.
    if not stages:
        for h2, body in h2_sections:
            if h2.lower().strip() not in SHAPE_SECTION_H2:
                continue
            numbered: list[tuple[str, str, str]] = []
            cur_id = ""
            cur_lines_item: list[str] = []
            for ln in body:
                m_num = re.match(r"^(\d+)\.\s+(.*)$", ln)
                if m_num:
                    if cur_id:
                        numbered.append(
                            (cur_id, cur_lines_item[0], " ".join(cur_lines_item))
                        )
                    cur_id = m_num.group(1)
                    cur_lines_item = [m_num.group(2).strip()]
                elif cur_id and (ln.startswith("   ") or ln.startswith("\t")) and ln.strip():
                    cur_lines_item.append(ln.strip())
                elif cur_id and not ln.strip():
                    numbered.append(
                        (cur_id, cur_lines_item[0], " ".join(cur_lines_item))
                    )
                    cur_id = ""
                    cur_lines_item = []
            if cur_id:
                numbered.append((cur_id, cur_lines_item[0], " ".join(cur_lines_item)))
            if numbered:
                for sid, first_ln, full_ln in numbered:
                    p_set, n_set = extract_paths_from_line(full_ln)
                    short = clean_md(first_ln)
                    if len(short) > 88:
                        short = short[:85].rsplit(" ", 1)[0] + "…"
                    stages.append(
                        Stage(
                            id=sid,
                            title=f"{sid}. {short}",
                            files=p_set | stage_file_hints.get(sid, set()),
                            new_files=n_set | stage_new_hints.get(sid, set()),
                        )
                    )
                break

    # 4. Fallback: remaining work H2 sections (e.g. one-launch-mode.md, snap-fits.md).
    if not stages:
        work_h2 = [
            (h2, body)
            for h2, body in h2_sections
            if h2 and h2.lower().strip() not in NON_STAGE_H2
        ]
        if (
            len(work_h2) == 1
            and work_h2[0][0].lower().strip() in SHAPE_SECTION_H2
        ):
            h3s: list[tuple[str, list[str]]] = []
            cur_t = ""
            cur_b: list[str] = []
            for ln in work_h2[0][1]:
                if ln.startswith("### "):
                    if cur_t:
                        h3s.append((cur_t, cur_b))
                    cur_t = clean_md(ln[4:])
                    cur_b = []
                elif cur_t:
                    cur_b.append(ln)
            if cur_t:
                h3s.append((cur_t, cur_b))
            if h3s:
                for idx, (stitle, sbody) in enumerate(h3s, 1):
                    p_set = set()
                    n_set = set()
                    for ln in sbody:
                        lp, ln_new = extract_paths_from_line(ln)
                        p_set |= lp
                        n_set |= ln_new
                    stages.append(
                        Stage(
                            id=str(idx),
                            title=f"{idx}. {stitle}",
                            files=p_set,
                            new_files=n_set,
                        )
                    )
        if not stages and work_h2:
            for idx, (h2, sbody) in enumerate(work_h2, 1):
                p_set = set()
                n_set = set()
                for ln in sbody:
                    lp, ln_new = extract_paths_from_line(ln)
                    p_set |= lp
                    n_set |= ln_new
                stages.append(
                    Stage(
                        id=str(idx),
                        title=f"{idx}. {clean_md(h2)}",
                        files=p_set,
                        new_files=n_set,
                    )
                )

    if not stages:
        stages.append(Stage(id="1", title="1. Implementation", files=set(all_files)))

    if len(stages) == 1 and not stages[0].files:
        stages[0].files = set(all_files)

    for st in stages:
        if st.inferred_done:
            continue
        concrete_new = [
            f for f in st.new_files if "*" not in f and not f.startswith("docs/")
        ]
        if concrete_new and all((ROOT / f).exists() for f in concrete_new):
            st.inferred_done = True
            st.inferred_reason = "planned new files exist on main"

    for st in stages:
        if st.inferred_done:
            continue
        if "InputKeys" in st.title and (ROOT / "src/remote/InputKeys.h").exists():
            st.inferred_done = True
            st.inferred_reason = "src/remote/InputKeys.h exists on main"

    return Plan(slug=slug, title=title, path=path, stages=stages, files=all_files)


def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    stat_path = Path(f"/proc/{pid}/stat")
    try:
        content = stat_path.read_text(encoding="utf-8")
        rparen = content.rfind(")")
        if rparen != -1 and len(content) > rparen + 2:
            if content[rparen + 2] == "Z":
                return False
        return True
    except OSError:
        return False


def pid_cwd(pid: int) -> str:
    try:
        return os.readlink(f"/proc/{pid}/cwd")
    except OSError:
        return ""


def read_system_stats() -> dict[str, Any]:
    mem_total_mb = 0
    mem_avail_mb = 0
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for ln in f:
                if ln.startswith("MemTotal:"):
                    mem_total_mb = int(ln.split()[1]) // 1024
                elif ln.startswith("MemAvailable:"):
                    mem_avail_mb = int(ln.split()[1]) // 1024
    except OSError:
        pass
    load1 = 0.0
    try:
        load1 = float(Path("/proc/loadavg").read_text(encoding="utf-8").split()[0])
    except (OSError, ValueError, IndexError):
        pass
    return {
        "mem_total_mb": mem_total_mb,
        "mem_avail_mb": mem_avail_mb,
        "load1": load1,
        "nproc": os.cpu_count() or 1,
    }


def read_cpu_claims() -> list[CpuClaim]:
    claims_dir = Path(
        os.environ.get("LOBOLE_CLAIMS_DIR", f"/tmp/lobole-cpu-claims-{os.getuid()}")
    )
    out: list[CpuClaim] = []
    if not claims_dir.is_dir():
        return out
    for entry in sorted(claims_dir.iterdir()):
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if not pid_alive(pid):
            continue
        try:
            parts = entry.read_text(encoding="utf-8").strip().split(None, 2)
            if not parts:
                continue
            jobs = int(parts[0])
            mem_mb = int(parts[1]) if len(parts) > 1 else 0
            what = parts[2] if len(parts) > 2 else "job"
            out.append(
                CpuClaim(
                    pid=pid,
                    jobs=jobs,
                    mem_mb=mem_mb,
                    what=what,
                    cwd=pid_cwd(pid),
                )
            )
        except (OSError, ValueError):
            continue
    return out


def read_port_claims() -> dict[str, int]:
    """Map resolved worktree path -> claimed scratch port."""
    out: dict[str, int] = {}
    pattern = str(state_home() / "port-claims" / "*.json")
    for p in glob.glob(pattern):
        try:
            with open(p, "r", encoding="utf-8") as f:
                d = json.load(f)
            wt = os.path.realpath(str(d["worktree"]))
            port = int(d["port"])
            if os.path.isdir(wt):
                out[wt] = port
        except (OSError, KeyError, ValueError, json.JSONDecodeError):
            continue
    return out


def read_instances() -> list[AppInstance]:
    out: list[AppInstance] = []
    seen_ports: set[int] = set()
    pattern = str(state_home() / "instances" / "*.json")
    for p in sorted(glob.glob(pattern)):
        try:
            with open(p, "r", encoding="utf-8") as f:
                d = json.load(f)
            port = int(d["port"])
            pid = int(d.get("pid", 0))
            if pid and not pid_alive(pid):
                continue
            seen_ports.add(port)
            proj = str(d.get("project") or "")
            if proj:
                proj = Path(proj).name
            out.append(
                AppInstance(
                    port=port,
                    pid=pid,
                    kind=str(d.get("kind") or ("dev-watch" if port == DEV_WATCH_PORT else "app")),
                    project=proj,
                    cwd=pid_cwd(pid) if pid else "",
                )
            )
        except (OSError, KeyError, ValueError, json.JSONDecodeError):
            continue

    port_dir = Path(f"/tmp/lobole-ports-{os.getuid()}")
    if port_dir.is_dir():
        for entry in sorted(port_dir.iterdir()):
            if not entry.name.isdigit():
                continue
            port = int(entry.name)
            if port in seen_ports:
                continue
            try:
                pid = int(entry.read_text(encoding="utf-8").strip().splitlines()[0])
            except (OSError, ValueError, IndexError):
                continue
            if not pid_alive(pid):
                continue
            out.append(
                AppInstance(
                    port=port,
                    pid=pid,
                    kind="headless",
                    project="",
                    cwd=pid_cwd(pid),
                )
            )
    return out


def run_git(args: list[str], cwd: Path = ROOT) -> str:
    try:
        res = subprocess.run(
            ["git", *args],
            cwd=str(cwd),
            capture_output=True,
            text=True,
            timeout=3.0,
            check=False,
        )
        if res.returncode == 0:
            return res.stdout
    except (OSError, subprocess.SubprocessError):
        pass
    return ""


def read_workstreams(
    claims: list[CpuClaim],
    instances: list[AppInstance],
    port_claims: dict[str, int],
) -> list[WorkStream]:
    raw = run_git(["worktree", "list", "--porcelain"])
    streams: list[WorkStream] = []
    active_branches: set[str] = set()

    blocks: list[dict[str, str]] = []
    cur: dict[str, str] = {}
    for ln in raw.splitlines():
        if not ln.strip():
            if cur:
                blocks.append(cur)
                cur = {}
            continue
        parts = ln.split(" ", 1)
        cur[parts[0]] = parts[1] if len(parts) > 1 else ""
    if cur:
        blocks.append(cur)

    main_real = os.path.realpath(str(ROOT))
    for b in blocks:
        wt_path = b.get("worktree", "")
        if not wt_path:
            continue
        wt_real = os.path.realpath(wt_path)
        if wt_real == main_real:
            continue
        ref = b.get("branch", "")
        branch = ref.removeprefix("refs/heads/") if ref else Path(wt_path).name
        active_branches.add(branch)
        head = b.get("HEAD", "")[:9]
        wt_dir = Path(wt_path)

        log_out = run_git(["log", "--oneline", "main..HEAD"], cwd=wt_dir)
        subjects = [ln.split(" ", 1)[1] for ln in log_out.splitlines() if " " in ln]
        ahead = len(subjects)

        diff_committed = run_git(["diff", "--name-only", "main...HEAD"], cwd=wt_dir)
        status_out = run_git(["status", "--porcelain"], cwd=wt_dir)
        touched: set[str] = {
            ln.strip() for ln in diff_committed.splitlines() if ln.strip()
        }
        dirty = 0
        for ln in status_out.splitlines():
            if len(ln) > 3:
                dirty += 1
                fp = ln[3:].strip()
                if " -> " in fp:
                    fp = fp.split(" -> ", 1)[1].strip()
                fp = fp.strip('"')
                if not fp.startswith("HANDOVER"):
                    touched.add(fp)

        wt_claims = [
            c
            for c in claims
            if wt_real in c.what
            or (c.cwd and os.path.realpath(c.cwd).startswith(wt_real))
        ]
        port = port_claims.get(wt_real)
        wt_insts = [
            inst
            for inst in instances
            if (port and inst.port == port)
            or (inst.cwd and os.path.realpath(inst.cwd).startswith(wt_real))
        ]
        streams.append(
            WorkStream(
                name=branch,
                path=wt_path,
                head=head,
                ahead=ahead,
                dirty=dirty,
                port=port,
                touched_files=touched,
                subjects=subjects,
                claims=wt_claims,
                instances=wt_insts,
            )
        )

    branches_out = run_git(
        ["for-each-ref", "--format=%(refname:short) %(objectname:short)", "refs/heads/"]
    )
    for ln in branches_out.splitlines():
        parts = ln.split()
        if len(parts) != 2:
            continue
        br, sha = parts
        if br == "main" or br in active_branches:
            continue
        cherry = run_git(["cherry", "-v", "main", br])
        unmerged_lines = [c for c in cherry.splitlines() if c.startswith("+ ")]
        if not unmerged_lines:
            continue
        subjects = [
            c.split(" ", 2)[2] for c in unmerged_lines if len(c.split(" ", 2)) == 3
        ]
        diff_files = run_git(["diff", "--name-only", f"main...{br}"])
        touched = {f.strip() for f in diff_files.splitlines() if f.strip()}
        streams.append(
            WorkStream(
                name=br,
                path="",
                head=sha,
                ahead=len(unmerged_lines),
                dirty=0,
                port=None,
                touched_files=touched,
                subjects=subjects,
            )
        )

    return streams


BRANCH_ALIASES: list[tuple[str, str, str | None]] = [
    ("skel", "skeleton-modelling", None),
    ("launch", "one-launch-mode", None),
    ("dyn", "fs-dynamics", None),
    ("sweep", "swept-volumes", None),
    ("cutout", "pass-through-cutouts", None),
    ("attach", "auto-attachment", None),
    ("react", "linkage-reactions", None),
    ("kin", "kinematic-points-and-optimize", None),
    ("flex", "motion-clearance-flexible", None),
    ("snap", "snap-fits", None),
    ("mac", "macos-release", None),
]


def path_matches_pattern(touched: str, pattern: str) -> bool:
    if touched == pattern:
        return True
    if pattern.endswith("*"):
        return touched.startswith(pattern[:-1])
    if "/" not in pattern and Path(touched).name == pattern:
        return True
    if "." not in Path(pattern).name and touched.startswith(pattern.rstrip("/") + "/"):
        return True
    return False


def score_file_overlap(touched: set[str], plan_files: set[str]) -> int:
    if not touched or not plan_files:
        return 0
    hits = 0
    for tf in touched:
        if any(path_matches_pattern(tf, pf) for pf in plan_files):
            hits += 1
    return hits


def match_workstreams_to_plans(
    plans: list[Plan],
    streams: list[WorkStream],
    saved: dict[str, Any],
) -> None:
    by_slug = {p.slug: p for p in plans}
    manual_wt: dict[str, Any] = saved.get("worktrees", {})

    for ws in streams:
        if ws.name in manual_wt:
            entry = manual_wt[ws.name]
            slug = entry.get("plan", "")
            if slug in by_slug:
                ws.matched_plan = slug
                ws.matched_stages = [str(x) for x in entry.get("stages", [])]
                continue

        best_slug = ""
        explicit_stage: str | None = None
        stem = ws.name.removeprefix("wt").lstrip("-_")
        for prefix, slug, fixed_stage in BRANCH_ALIASES:
            if stem.startswith(prefix) and slug in by_slug:
                best_slug = slug
                rest = stem[len(prefix) :].lstrip("-_")
                if fixed_stage:
                    explicit_stage = fixed_stage
                elif rest.isdigit():
                    explicit_stage = rest
                break

        if not best_slug:
            best_score = 0
            haystack = " ".join([ws.name, *ws.subjects]).lower()
            for p in plans:
                score = score_file_overlap(ws.touched_files, p.files) * 3
                for tok in p.slug.split("-"):
                    if len(tok) >= 4 and tok in haystack:
                        score += 2
                if score > best_score:
                    best_score = score
                    best_slug = p.slug

        if not best_slug or best_slug not in by_slug:
            continue

        plan = by_slug[best_slug]
        ws.matched_plan = best_slug

        if explicit_stage and any(s.id == explicit_stage for s in plan.stages):
            ws.matched_stages = [explicit_stage]
            continue

        matched_st: list[str] = []
        haystack = " ".join(ws.subjects).lower()
        for st in plan.stages:
            if st.inferred_done:
                continue
            m_stage_word = re.search(
                rf"\bstage\s+{re.escape(st.id.lower())}\b", haystack
            )
            ov = score_file_overlap(ws.touched_files, st.files)
            if m_stage_word or ov > 0:
                matched_st.append(st.id)

        if not matched_st:
            for st in plan.stages:
                if not st.inferred_done and st.status != "done":
                    matched_st.append(st.id)
                    break

        ws.matched_stages = matched_st


def build_snapshot() -> tuple[dict[str, Any], list[Plan], list[WorkStream], list[CpuClaim], list[AppInstance]]:
    saved = load_saved_state()
    saved_stages: dict[str, dict[str, str]] = saved.get("stages", {})

    plans = [
        parse_plan_file(p)
        for p in sorted(PLANS_DIR.glob("*.md"))
        if p.name != "README.md"
    ]

    for plan in plans:
        manual_for_plan = saved_stages.get(plan.slug, {})
        for st in plan.stages:
            override = manual_for_plan.get(st.id)
            if override in ("done", "pending"):
                st.status = override
                st.status_source = "manual"
            elif st.inferred_done:
                st.status = "done"
                st.status_source = st.inferred_reason or "git"

    sys_stats = read_system_stats()
    claims = read_cpu_claims()
    port_claims = read_port_claims()
    instances = read_instances()
    streams = read_workstreams(claims, instances, port_claims)

    match_workstreams_to_plans(plans, streams, saved)

    by_slug = {p.slug: p for p in plans}
    for ws in streams:
        if not ws.matched_plan or ws.matched_plan not in by_slug:
            continue
        plan = by_slug[ws.matched_plan]
        if ws.name not in plan.active_branches:
            plan.active_branches.append(ws.name)
        kind = "active" if ws.path else "branched"
        for sid in ws.matched_stages:
            for st in plan.stages:
                if st.id == sid:
                    if ws.name not in st.active_branches:
                        st.active_branches.append(ws.name)
                    if st.status != "done":
                        if kind == "active" or st.status == "pending":
                            st.status = kind
                            st.status_source = ws.name

    def plan_sort_key(p: Plan) -> tuple[int, int, int, str]:
        has_live_wt = any(s.status == "active" for s in p.stages)
        has_branch = any(s.status == "branched" for s in p.stages)
        has_done = p.done_count > 0
        return (
            0 if has_live_wt else (1 if has_branch else (2 if has_done else 3)),
            -p.active_count,
            -p.done_count,
            p.slug,
        )

    plans.sort(key=plan_sort_key)
    return sys_stats, plans, streams, claims, instances


def stream_activity_badge(ws: WorkStream) -> str:
    parts: list[str] = []
    if not ws.path:
        parts.append("branch ready")
    for c in ws.claims:
        w = c.what.lower()
        if "build" in w or "ninja" in w:
            parts.append(f"BUILD -j{c.jobs} ({c.mem_mb / 1024:.1f}G)")
        elif "ctest" in w or "gui" in w:
            parts.append(f"TEST -j{c.jobs}")
        else:
            parts.append(f"JOB -j{c.jobs}")
    for inst in ws.instances:
        parts.append(f"APP :{inst.port}")
    if not parts:
        if ws.dirty:
            parts.append(f"editing ({ws.dirty} dirty)")
        elif ws.ahead:
            parts.append(f"{ws.ahead} commit{'s' if ws.ahead != 1 else ''} ahead")
        else:
            parts.append("idle")
    return " · ".join(parts)


def progress_bar(done: int, active: int, total: int, width: int = 8) -> str:
    if total <= 0:
        return " " * width
    done_cells = round((done / total) * width)
    act_cells = round((active / total) * width)
    if active > 0 and act_cells == 0 and done_cells < width:
        act_cells = 1
    if done > 0 and done_cells == 0:
        done_cells = 1
    while done_cells + act_cells > width:
        if done_cells > act_cells and done_cells > 1:
            done_cells -= 1
        elif act_cells > 0:
            act_cells -= 1
        else:
            done_cells -= 1
    rem = max(0, width - done_cells - act_cells)
    return "█" * done_cells + "▒" * act_cells + "░" * rem


def format_once(active_only: bool = False) -> str:
    sys_stats, plans, streams, claims, instances = build_snapshot()
    use_color = sys.stdout.isatty() and os.environ.get("NO_COLOR") is None

    def c(code: str, s: str) -> str:
        return f"\033[{code}m{s}\033[0m" if use_color else s

    out: list[str] = []
    mem_av = sys_stats["mem_avail_mb"] / 1024
    mem_tot = sys_stats["mem_total_mb"] / 1024
    claimed_jobs = sum(x.jobs for x in claims)
    claimed_gb = sum(x.mem_mb for x in claims) / 1024
    done_stages = sum(p.done_count for p in plans)
    tot_stages = sum(p.total_count for p in plans)
    act_plans = sum(1 for p in plans if p.active_count > 0)

    out.append(
        c(
            "1;36",
            f"Loböle Plans — {len(plans)} open ({act_plans} active, {done_stages}/{tot_stages} stages done)",
        )
        + f"  |  RAM {mem_av:.1f}/{mem_tot:.1f} GB free"
        + f"  |  Load {sys_stats['load1']:.1f}/{sys_stats['nproc']}"
        + (f"  |  Claims: {claimed_jobs}j / {claimed_gb:.1f} GB" if claims else "")
    )
    out.append("─" * 96)

    if streams:
        out.append(c("1", "Active Worktrees & Unmerged Branches:"))
        for ws in streams:
            port_s = f":{ws.port}" if ws.port else "     "
            target = ws.matched_plan or "(unmapped)"
            if ws.matched_stages:
                target += f" [stage {','.join(ws.matched_stages)}]"
            badge = stream_activity_badge(ws)
            color = "33" if ws.path else "34"
            out.append(
                f"  {c(color, '●' if ws.path else '◐')} {c('1', f'{ws.name:<14}')} {port_s:<6} "
                f"+{ws.ahead:<2} Δ{ws.dirty:<2}  {badge:<28} -> {c('36', target)}"
            )
        out.append("")

    shown = [
        p
        for p in plans
        if not active_only or p.active_count > 0 or p.done_count > 0
    ]
    out.append(c("1", f"Open Plans ({len(shown)}/{len(plans)}):"))
    for p in shown:
        bar = progress_bar(p.done_count, p.active_count, p.total_count, 8)
        cnt = f"{p.done_count}/{p.total_count}"
        branches = f"  [{', '.join(p.active_branches)}]" if p.active_branches else ""
        head_col = (
            "1;33"
            if any(s.status == "active" for s in p.stages)
            else (
                "1;34"
                if any(s.status == "branched" for s in p.stages)
                else ("32" if p.done_count > 0 else "0")
            )
        )
        out.append(
            f"  [{bar}] {cnt:>4}  {c(head_col, p.slug):<34} — {p.title}{c('33', branches)}"
        )
        if p.active_count > 0 or p.done_count > 0 or not active_only:
            for st in p.stages:
                if st.status == "done":
                    sym = c("32", "✓")
                    line_txt = c("2", st.title)
                elif st.status == "active":
                    sym = c("1;33", "●")
                    br = f" ({', '.join(st.active_branches)})" if st.active_branches else ""
                    line_txt = c("1", st.title) + c("33", br)
                elif st.status == "branched":
                    sym = c("1;34", "◐")
                    br = f" ({', '.join(st.active_branches)})" if st.active_branches else ""
                    line_txt = st.title + c("34", br)
                else:
                    if not active_only and p.active_count == 0 and p.done_count == 0 and len(p.stages) > 4:
                        continue
                    sym = c("2", "○")
                    line_txt = st.title
                out.append(f"       {sym} {line_txt}")
    return "\n".join(out)


def to_json_dict() -> dict[str, Any]:
    sys_stats, plans, streams, claims, instances = build_snapshot()
    return {
        "system": sys_stats,
        "state_file": str(state_file_path()),
        "claims": [c.__dict__ for c in claims],
        "instances": [i.__dict__ for i in instances],
        "workstreams": [
            {
                "name": w.name,
                "path": w.path,
                "head": w.head,
                "ahead": w.ahead,
                "dirty": w.dirty,
                "port": w.port,
                "activity": stream_activity_badge(w),
                "matched_plan": w.matched_plan,
                "matched_stages": w.matched_stages,
                "touched_files_count": len(w.touched_files),
            }
            for w in streams
        ],
        "plans": [
            {
                "slug": p.slug,
                "title": p.title,
                "path": str(p.path.relative_to(ROOT)),
                "done": p.done_count,
                "active": p.active_count,
                "total": p.total_count,
                "active_branches": p.active_branches,
                "stages": [
                    {
                        "id": s.id,
                        "title": s.title,
                        "status": s.status,
                        "status_source": s.status_source,
                        "active_branches": s.active_branches,
                        "files": sorted(s.files),
                    }
                    for s in p.stages
                ],
            }
            for p in plans
        ],
    }


def safe_addnstr(win: Any, y: int, x: int, text: str, max_w: int, attr: int = 0) -> None:
    h, w = win.getmaxyx()
    if y < 0 or y >= h or x >= w or max_w <= 0:
        return
    avail = min(max_w, w - x)
    if x + avail == w and y == h - 1:
        avail -= 1
    if avail <= 0:
        return
    try:
        win.addnstr(y, x, text, avail, attr)
    except curses.error:
        pass


def run_tui(stdscr: Any) -> None:
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    has_colors = curses.has_colors()
    if has_colors:
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_CYAN, -1)
        curses.init_pair(2, curses.COLOR_GREEN, -1)
        curses.init_pair(3, curses.COLOR_YELLOW, -1)
        curses.init_pair(4, curses.COLOR_BLUE, -1)
        curses.init_pair(5, curses.COLOR_MAGENTA, -1)
        curses.init_pair(6, curses.COLOR_WHITE, -1)

    def col(pair: int, extra: int = 0) -> int:
        return (curses.color_pair(pair) if has_colors else 0) | extra

    plan_idx = 0
    stage_idx = 0
    focus = "plans"
    filter_mode = 0
    filter_names = ["all", "in-progress", "active-only"]
    last_refresh = 0.0
    refresh_interval = 1.5
    spinner_frames = ("⠋", "⠙", "⠹", "⠸", "⠼", "⠴", "⠦", "⠧", "⠇", "⠏")
    tick = 0
    flash_msg = ""
    flash_until = 0.0

    sys_stats: dict[str, Any] = {}
    all_plans: list[Plan] = []
    streams: list[WorkStream] = []
    claims: list[CpuClaim] = []
    instances: list[AppInstance] = []

    def visible_plans() -> list[Plan]:
        if filter_mode == 1:
            res = [p for p in all_plans if p.active_count > 0 or p.done_count > 0]
            return res or all_plans
        if filter_mode == 2:
            res = [p for p in all_plans if p.active_count > 0]
            return res or all_plans
        return all_plans

    while True:
        now = time.monotonic()
        if now - last_refresh >= refresh_interval or not all_plans:
            keep_slug = ""
            shown_prev = visible_plans()
            if 0 <= plan_idx < len(shown_prev):
                keep_slug = shown_prev[plan_idx].slug
            sys_stats, all_plans, streams, claims, instances = build_snapshot()
            shown_now = visible_plans()
            if keep_slug:
                for idx, p in enumerate(shown_now):
                    if p.slug == keep_slug:
                        plan_idx = idx
                        break
            last_refresh = now

        shown = visible_plans()
        if not shown:
            plan_idx = 0
        else:
            plan_idx = max(0, min(plan_idx, len(shown) - 1))

        cur_plan = shown[plan_idx] if shown else None
        if cur_plan and cur_plan.stages:
            stage_idx = max(0, min(stage_idx, len(cur_plan.stages) - 1))
        else:
            stage_idx = 0

        stdscr.erase()
        h, w = stdscr.getmaxyx()
        spin = spinner_frames[tick % len(spinner_frames)]
        tick += 1

        done_stages = sum(p.done_count for p in all_plans)
        tot_stages = sum(p.total_count for p in all_plans)
        act_plans = sum(1 for p in all_plans if p.active_count > 0)
        mem_av = sys_stats.get("mem_avail_mb", 0) / 1024
        mem_tot = sys_stats.get("mem_total_mb", 0) / 1024
        claimed_jobs = sum(c.jobs for c in claims)
        claimed_gb = sum(c.mem_mb for c in claims) / 1024

        hdr_left = (
            f" LOBÖLE PLANS  {len(all_plans)} open · {act_plans} active · "
            f"{done_stages}/{tot_stages} stages done"
        )
        hdr_right = (
            f"RAM {mem_av:.1f}/{mem_tot:.1f}G free · "
            f"Load {sys_stats.get('load1', 0.0):.1f}/{sys_stats.get('nproc', 1)}"
        )
        if claims:
            hdr_right += f" · Claims {claimed_jobs}j/{claimed_gb:.1f}G "
        else:
            hdr_right += " · Idle "

        safe_addnstr(stdscr, 0, 0, hdr_left, w, col(1, curses.A_BOLD))
        if len(hdr_left) + len(hdr_right) + 2 < w:
            safe_addnstr(
                stdscr,
                0,
                w - len(hdr_right),
                hdr_right,
                len(hdr_right),
                col(5 if claims else 6),
            )
        safe_addnstr(stdscr, 1, 0, "─" * w, w, curses.A_DIM)

        y = 2
        if streams and h >= 16:
            inst_tags = [
                f":{i.port} {'dev-watch' if i.port == DEV_WATCH_PORT else i.kind}"
                for i in instances
            ]
            inst_str = f"  (instances: {', '.join(inst_tags)})" if inst_tags else ""
            safe_addnstr(
                stdscr,
                y,
                1,
                f"Active Worktrees & Branches ({len(streams)}){inst_str}",
                w - 2,
                col(6, curses.A_BOLD),
            )
            y += 1
            max_ws_rows = min(len(streams), max(2, (h - 12) // 4))
            for ws in streams[:max_ws_rows]:
                is_live = bool(ws.path)
                icon = spin if (is_live and (ws.claims or ws.instances)) else ("●" if is_live else "◐")
                ic_attr = col(3, curses.A_BOLD) if is_live else col(4, curses.A_BOLD)
                port_s = f":{ws.port}" if ws.port else "     "
                badge = stream_activity_badge(ws)
                target = ws.matched_plan or "unmapped"
                if ws.matched_stages:
                    target += f" → stage {','.join(ws.matched_stages)}"
                safe_addnstr(stdscr, y, 2, icon, 2, ic_attr)
                safe_addnstr(stdscr, y, 4, f"{ws.name:<13}", 14, col(6, curses.A_BOLD))
                safe_addnstr(stdscr, y, 18, f"{port_s:<6} +{ws.ahead:<2} Δ{ws.dirty:<2}", 16, curses.A_DIM)
                act_attr = col(5, curses.A_BOLD) if ws.claims else (col(3) if ws.instances else col(6))
                safe_addnstr(stdscr, y, 35, f"{badge:<27}", 28, act_attr)
                safe_addnstr(stdscr, y, 64, f"→ {target}", w - 65, col(1))
                y += 1
            safe_addnstr(stdscr, y, 0, "─" * w, w, curses.A_DIM)
            y += 1

        footer_y = h - 1
        body_h = max(1, footer_y - y)
        left_w = max(36, min(54, int(w * 0.44))) if w >= 88 else w
        right_x = left_w + 1 if w >= 88 else 0
        right_w = w - right_x if w >= 88 else 0

        lhdr = f" Plans [{filter_names[filter_mode]}] ({len(shown)}/{len(all_plans)})"
        safe_addnstr(
            stdscr,
            y,
            0,
            lhdr,
            left_w,
            col(1, curses.A_BOLD) if focus == "plans" else col(6, curses.A_BOLD),
        )

        list_h = max(1, body_h - 1)
        scroll_top = 0
        if plan_idx >= list_h:
            scroll_top = plan_idx - list_h + 1

        for row_i in range(list_h):
            idx = scroll_top + row_i
            if idx >= len(shown):
                break
            p = shown[idx]
            py = y + 1 + row_i
            selected = idx == plan_idx
            bar = progress_bar(p.done_count, p.active_count, p.total_count, 6)
            cnt = f"{p.done_count}/{p.total_count}"
            has_live = any(s.status == "active" for s in p.stages)
            has_br = any(s.status == "branched" for s in p.stages)
            prefix = "▸" if selected else ("●" if has_live else ("◐" if has_br else " "))
            br_tag = f" [{','.join(p.active_branches)}]" if p.active_branches else ""
            slug_avail = max(8, left_w - 16 - len(br_tag))
            slug_txt = p.slug[:slug_avail]
            line = f" {prefix} [{bar}] {cnt:>4} {slug_txt}{br_tag}"

            if selected:
                attr = curses.A_REVERSE | (curses.A_BOLD if focus == "plans" else 0)
                if has_live:
                    attr |= col(3)
                elif has_br:
                    attr |= col(4)
                elif p.done_count == p.total_count and p.total_count > 0:
                    attr |= col(2)
                safe_addnstr(stdscr, py, 0, line.ljust(left_w), left_w, attr)
            else:
                p_attr = (
                    col(3, curses.A_BOLD)
                    if has_live
                    else (col(4) if has_br else (col(2) if p.done_count > 0 else col(6)))
                )
                safe_addnstr(stdscr, py, 0, line, left_w, p_attr)

        if right_w > 10 and cur_plan:
            for ry in range(y, footer_y):
                safe_addnstr(stdscr, ry, left_w, "│", 1, curses.A_DIM)

            rhdr = f" {cur_plan.title}"
            safe_addnstr(
                stdscr,
                y,
                right_x,
                rhdr,
                right_w,
                col(1, curses.A_BOLD) if focus == "stages" else col(6, curses.A_BOLD),
            )
            sub = (
                f" {cur_plan.path.relative_to(ROOT)}  ·  "
                f"{cur_plan.done_count}/{cur_plan.total_count} done"
            )
            if cur_plan.active_branches:
                sub += f"  ·  active: {', '.join(cur_plan.active_branches)}"
            safe_addnstr(stdscr, y + 1, right_x, sub, right_w, curses.A_DIM)

            sy_start = y + 3
            stages_avail_h = max(1, footer_y - sy_start - 4)
            st_scroll = 0
            if stage_idx >= stages_avail_h:
                st_scroll = stage_idx - stages_avail_h + 1

            for s_row in range(stages_avail_h):
                s_i = st_scroll + s_row
                if s_i >= len(cur_plan.stages):
                    break
                st = cur_plan.stages[s_i]
                ry = sy_start + s_row
                st_sel = focus == "stages" and s_i == stage_idx

                if st.status == "done":
                    sym = "✓"
                    s_attr = col(2)
                elif st.status == "active":
                    sym = spin
                    s_attr = col(3, curses.A_BOLD)
                elif st.status == "branched":
                    sym = "◐"
                    s_attr = col(4, curses.A_BOLD)
                else:
                    sym = "○"
                    s_attr = col(6)

                extra = ""
                if st.active_branches:
                    extra = f"  [{', '.join(st.active_branches)}]"
                elif st.status_source == "manual":
                    extra = "  (saved)"

                row_txt = f" {'▸' if st_sel else ' '} {sym} {st.title}{extra}"
                if st_sel:
                    safe_addnstr(
                        stdscr,
                        ry,
                        right_x,
                        row_txt.ljust(right_w),
                        right_w,
                        s_attr | curses.A_REVERSE,
                    )
                else:
                    safe_addnstr(stdscr, ry, right_x, row_txt, right_w, s_attr)

            files_y = footer_y - 3
            if files_y > sy_start + 1:
                sel_stage = (
                    cur_plan.stages[stage_idx]
                    if cur_plan.stages and 0 <= stage_idx < len(cur_plan.stages)
                    else None
                )
                show_files = sorted(
                    sel_stage.files if (sel_stage and sel_stage.files) else cur_plan.files
                )
                if show_files:
                    lbl = (
                        f" Stage {sel_stage.id} files ({len(show_files)}):"
                        if (sel_stage and sel_stage.files)
                        else f" Plan files ({len(show_files)}):"
                    )
                    safe_addnstr(stdscr, files_y, right_x, lbl, right_w, curses.A_DIM)
                    joined = ", ".join(show_files)
                    safe_addnstr(
                        stdscr, files_y + 1, right_x + 2, joined, right_w - 3, curses.A_DIM
                    )

        if flash_msg and now < flash_until:
            foot = f" {flash_msg}"
            safe_addnstr(stdscr, footer_y, 0, foot.ljust(w), w, col(2, curses.A_BOLD))
        else:
            foot = (
                " ↑/↓ j/k move · Tab switch pane (plans/stages) · "
                "Space toggle stage done · u auto · f filter · r refresh · q quit"
            )
            safe_addnstr(stdscr, footer_y, 0, foot, w, curses.A_DIM)

        stdscr.refresh()

        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            ch = stdscr.getch()
            if ch == -1:
                time.sleep(0.03)
                continue
            if ch in (ord("q"), ord("Q"), 27):
                return
            if ch in (curses.KEY_BTAB, ord("\t"), curses.KEY_LEFT, curses.KEY_RIGHT, ord("h"), ord("l")):
                if ch in (curses.KEY_LEFT, ord("h")):
                    focus = "plans"
                elif ch in (curses.KEY_RIGHT, ord("l")):
                    focus = "stages"
                else:
                    focus = "stages" if focus == "plans" else "plans"
                break
            if ch in (curses.KEY_UP, ord("k")):
                if focus == "plans":
                    plan_idx = max(0, plan_idx - 1)
                    stage_idx = 0
                else:
                    stage_idx = max(0, stage_idx - 1)
                break
            if ch in (curses.KEY_DOWN, ord("j")):
                if focus == "plans":
                    plan_idx = min(max(0, len(shown) - 1), plan_idx + 1)
                    stage_idx = 0
                elif cur_plan:
                    stage_idx = min(max(0, len(cur_plan.stages) - 1), stage_idx + 1)
                break
            if ch == ord("f"):
                filter_mode = (filter_mode + 1) % len(filter_names)
                plan_idx = 0
                stage_idx = 0
                break
            if ch == ord("r"):
                last_refresh = 0.0
                flash_msg = "Refreshed live git & build state."
                flash_until = time.monotonic() + 1.8
                break
            if ch in (ord(" "), ord("d"), ord("u")) and cur_plan and cur_plan.stages:
                st = cur_plan.stages[stage_idx]
                data = load_saved_state()
                st_map = data.setdefault("stages", {}).setdefault(cur_plan.slug, {})
                if ch == ord("u"):
                    st_map.pop(st.id, None)
                    msg = f"Reset {cur_plan.slug} stage {st.id} to automatic."
                else:
                    new_val = "pending" if st.status == "done" else "done"
                    st_map[st.id] = new_val
                    msg = f"Marked {cur_plan.slug} stage {st.id} -> {new_val}."
                if not st_map:
                    data["stages"].pop(cur_plan.slug, None)
                save_state(data)
                last_refresh = 0.0
                flash_msg = msg
                flash_until = time.monotonic() + 2.5
                break


def cmd_mark(plan_query: str, stage_id: str, status: str) -> int:
    slug = plan_query.removesuffix(".md")
    matches = [
        p.stem
        for p in sorted(PLANS_DIR.glob("*.md"))
        if p.stem == slug or slug in p.stem
    ]
    if not matches:
        print(f"plans-tui: no open plan matching '{plan_query}' in {PLANS_DIR}", file=sys.stderr)
        return 1
    if len(matches) > 1 and slug not in matches:
        print(
            f"plans-tui: ambiguous plan '{plan_query}'; matches: {', '.join(matches)}",
            file=sys.stderr,
        )
        return 1
    chosen = slug if slug in matches else matches[0]
    plan = parse_plan_file(PLANS_DIR / f"{chosen}.md")
    valid_ids = [s.id for s in plan.stages]
    norm_id = re.sub(r"^(?:stage|phase)[-\s]*", "", stage_id.strip(), flags=re.IGNORECASE)
    target_id = stage_id if stage_id in valid_ids else (norm_id if norm_id in valid_ids else "")
    if not target_id:
        print(
            f"plans-tui: plan '{chosen}' has stages {valid_ids}, not '{stage_id}'",
            file=sys.stderr,
        )
        return 1

    data = load_saved_state()
    st_map = data.setdefault("stages", {}).setdefault(chosen, {})
    if status == "auto":
        st_map.pop(target_id, None)
        if not st_map:
            data["stages"].pop(chosen, None)
    else:
        st_map[target_id] = status
    save_state(data)
    print(f"plans-tui: {chosen} stage {target_id} -> {status} ({state_file_path()})")
    return 0


def check_aliases() -> int:
    """Every BRANCH_ALIASES row names a plan docs/plans/ holds: a plan is
    deleted when its work lands, and an alias left behind matches nothing.
    Registered as the `plans_tui_aliases` convention test, so a docs-only
    change that deletes a plan runs it."""
    missing = [
        f"{prefix} -> {slug}"
        for prefix, slug, _ in BRANCH_ALIASES
        if not (PLANS_DIR / f"{slug}.md").is_file()
    ]
    if missing:
        print(
            "plans-tui: BRANCH_ALIASES names plans docs/plans/ no longer "
            "holds; remove each alias with its plan: " + ", ".join(missing),
            file=sys.stderr,
        )
        return 1
    print(f"plans-tui: {len(BRANCH_ALIASES)} aliases, each naming an open plan")
    return 0


def run_self_test() -> int:
    plans = [
        parse_plan_file(p)
        for p in sorted(PLANS_DIR.glob("*.md"))
        if p.name != "README.md"
    ]
    assert plans, "expected open plans in docs/plans/"
    for p in plans:
        assert p.title, f"{p.slug} missing title"
        assert p.stages, f"{p.slug} parsed zero stages"

    assert check_aliases() == 0

    import ast

    tree = ast.parse(Path(__file__).read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "curses":
            assert hasattr(curses, node.attr), f"curses has no attribute {node.attr!r} (line {node.lineno})"

    snap = format_once()
    assert "Loböle Plans" in snap
    print(f"plans-tui self-test: OK ({len(plans)} plans parsed)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Live TUI and status reporter for docs/plans/ and active git worktrees."
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="Print a single dashboard snapshot to stdout and exit.",
    )
    parser.add_argument(
        "--active",
        action="store_true",
        help="With --once, show only active or partially completed plans.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Print machine-readable JSON snapshot and exit.",
    )
    parser.add_argument(
        "--check-aliases",
        action="store_true",
        help="Check that every branch alias names a plan in docs/plans/ and exit.",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run parser and snapshot self-checks and exit.",
    )
    sub = parser.add_subparsers(dest="cmd")
    mark_p = sub.add_parser("mark", help="Set a plan stage's external status.")
    mark_p.add_argument("plan", help="Plan slug (e.g. skeleton-modelling).")
    mark_p.add_argument("stage", help="Stage id (e.g. 2, 4, A).")
    mark_p.add_argument(
        "status",
        choices=("done", "pending", "auto"),
        help="New status saved in ~/.local/state/lobole/plans.json.",
    )

    args = parser.parse_args()
    if args.cmd == "mark":
        return cmd_mark(args.plan, args.stage, args.status)
    if args.check_aliases:
        return check_aliases()
    if args.self_test:
        return run_self_test()
    if args.json:
        print(json.dumps(to_json_dict(), indent=2))
        return 0
    if args.once or not sys.stdout.isatty():
        print(format_once(active_only=args.active))
        return 0

    try:
        curses.wrapper(run_tui)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
