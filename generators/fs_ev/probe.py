# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A geometry question asked of a stage's saved project, in seconds.

    tools/nix-run 'python3 generators/fs_ev/probe.py --port P \\
        --project suspension --asm susp_front \\
        --mate uca_L:rotation_deg=1.8 --clash "uca_L" "rocker_L"'

Opens a COPY of a saved stage's project (scratch/fs_ev/probe/, never the
stage's own file: a project queried mid-build is how a stage's output got
damaged), applies the change where the saved model expresses it, and asks
the question:

- `--hp f.uca_f=dx,dy,dz` moves a suspension point (the left one; the right
  is its mirror) by its `hp_*` project variables (README "The skeleton");
  `--var NAME=EXPR` sets any project variable; `--feature PART/FEATURE
  key=value` edits a feature's parameter (`modify_feature`); `--mate
  NAME:key=value` sets a mate's value in `--asm` (`set_mate`, then the
  assembly is solved); `--config NAME` makes a configuration active.
- `--range MATE` finds the mate's range from where its parts first touch
  (`mate_range`); `--clash A B` the exact interference of two occurrences
  (names or id chains, `interference`); `--clearance A B` their distance
  (`measure`).

What the saved model cannot express is refused, naming the stage to
rebuild: a hardpoint with no variable, a variable, part, feature, mate or
configuration the project does not hold. A moved hardpoint that a part's
BAKED rest was computed from (the tabs' ears, the rocker plates' outline,
the dampers' lengths: `fs_skeleton --stale`) is answered, and the parts
that did not follow are named: their shapes are the old ones until the
suspension stage runs. Exit 0 answered, 2 refused.

Projects: `suspension` (suspension.lob), `corner`
(corner_on_suspension.lob, the suspension with the left corners),
`car` (cache/car_joints.lob, the whole car as mounted), or a path.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for _p in (HERE, os.path.join(ROOT, "python")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import fs_spec as S
from lobole.client import Client

PROJECTS = {
    "suspension": ("suspension.lob", "suspension"),
    "corner": ("corner_on_suspension.lob", "corner"),
    "car": (os.path.join("cache", "car_joints.lob"), "car_joints"),
}


class Refused(Exception):
    """A change or a question the saved project cannot answer."""


def parse_kv(text):
    """'key=value' with value as JSON when it parses, else the string."""
    if "=" not in text:
        raise Refused(f"{text!r} is not key=value")
    k, v = text.split("=", 1)
    try:
        return k.strip(), json.loads(v)
    except ValueError:
        return k.strip(), v


def copy_project(src, out_dir):
    """A copy beside the stage outputs, never the stage's own file
    (a reflink where the filesystem has them: instant)."""
    if not os.path.isdir(src):
        raise Refused(f"{src} does not exist: run its stage first "
                      "(build.py --port P --only <stage>)")
    dst_dir = os.path.join(out_dir, "probe")
    os.makedirs(dst_dir, exist_ok=True)
    dst = os.path.join(dst_dir, os.path.basename(src.rstrip("/")))
    if os.path.exists(dst):
        shutil.rmtree(dst)
    r = subprocess.run(["cp", "-a", "--reflink=auto", src, dst],
                       check=False, capture_output=True, text=True)
    if r.returncode != 0:
        shutil.copytree(src, dst)
    return dst


class Probe:
    def __init__(self, d, asm, log):
        self.d = d
        self.asm = asm
        self.log = log
        self.vars = {v["name"]: v for v in
                     d.call("list_variables")["variables"]}
        self.answer = {"changes": [], "questions": [], "did_not_follow": []}

    # -- where the names are ----------------------------------------------
    def activate(self):
        if self.asm is None:
            raise Refused("--asm names the assembly the mates and "
                          "occurrences are in")
        parts = [p["name"] for p in self.d.call("list_parts")["parts"]]
        if self.asm not in parts:
            raise Refused(f"no document {self.asm!r} in this project; it "
                          f"holds {', '.join(sorted(parts))}")
        self.d.call("set_active_part", part=self.asm)

    def mates(self):
        self.activate()
        return {m["name"]: m for m in self.d.call("list_mates")["mates"]}

    def mate(self, name):
        ms = self.mates()
        if name not in ms:
            near = sorted(n for n in ms if name.split("_")[0] in n)[:20]
            raise Refused(f"no mate {name!r} in {self.asm}; "
                          f"e.g. {', '.join(near or sorted(ms)[:20])}")
        return ms[name]

    # -- changes ----------------------------------------------------------
    def _regen(self, what, r):
        regen = r.get("regen") or r.get("project_regen") or {}
        failed = regen.get("failed") if isinstance(regen, dict) else None
        row = {"change": what, "failed": failed or []}
        stale = [q.get("name") for q in r.get("requirements") or []
                 if q.get("state") == "stale"]
        if stale:
            row["requirements_stale"] = len(stale)
        self.answer["changes"].append(row)
        self.log(f"  {what}" + (f": FAILED {failed}" if failed else ""))

    def set_var(self, name, expr):
        if name not in self.vars:
            near = sorted(n for n in self.vars if n.startswith(name[:6]))
            raise Refused(
                f"no project variable {name!r}"
                + (f" (near: {', '.join(near[:12])})" if near else "")
                + ": the value is baked; change it in the generator and "
                "rebuild its stage")
        r = self.d.call("set_variable", name=name, expression=str(expr))
        if r.get("error"):
            raise Refused(f"set_variable {name}: {r['error']}")
        self._regen(f"{name} = {expr}", r)

    def move_hp(self, spec):
        """`f.uca_f=dx,dy,dz` (mm, car frame): the left point's three
        variables moved by the deltas."""
        try:
            where, delta = spec.split("=", 1)
            axle, pt = where.split(".", 1)
            dxyz = [float(v) for v in delta.split(",")]
            assert axle in ("f", "r") and len(dxyz) == 3
        except (ValueError, AssertionError) as exc:
            raise Refused(f"--hp {spec!r}: want f|r.<point>=dx,dy,dz") \
                from exc
        names = [f"hp_{axle}_{pt}_{c}" for c in "xyz"]
        missing = [n for n in names if n not in self.vars]
        if missing:
            pts = sorted({n[len(f"hp_{axle}_"):-2] for n in self.vars
                          if n.startswith(f"hp_{axle}_")})
            raise Refused(
                f"no {', '.join(missing)} in this project"
                + (f" (its points: {', '.join(pts)})" if pts else
                   ": its suspension is not on the skeleton's variables")
                + "; move it in fs_hardpoints.json and rebuild "
                "(build.py --from suspension)")
        for n, dv in zip(names, dxyz):
            if dv:
                v = float(self.vars[n].get("value"))
                self.set_var(n, f"{v + dv:.6f}")
        self.moved_hp = True

    def feature(self, target, kvs):
        if "/" not in target:
            raise Refused(f"--feature {target!r}: want PART/FEATURE")
        part, feat = target.split("/", 1)
        parts = [p["name"] for p in self.d.call("list_parts")["parts"]]
        if part not in parts:
            raise Refused(f"no part {part!r} in this project")
        self.d.call("set_active_part", part=part)
        feats = self.d.call("get_state").get("features", [])
        row = next((f for f in feats if f.get("name") == feat), None)
        if row is None:
            raise Refused(f"no feature {feat!r} in {part}; it has "
                          f"{', '.join(f.get('name', '?') for f in feats)}")
        # the row as get_state gives it, changed and sent back: the
        # ordinary edit (modify_feature replaces the spec; rpc.md "A row
        # sent back")
        change = dict(kv for kv in kvs)
        unknown = sorted(k for k in change if k not in row)
        if unknown:
            raise Refused(f"{target} has no {', '.join(unknown)}; its "
                          f"fields: {', '.join(sorted(row))}")
        r = self.d.call("modify_feature", feature_id=row["id"],
                        feature=dict(row, **change))
        self._regen(f"{target} {change}", r)

    def set_mate(self, spec):
        if ":" not in spec:
            raise Refused(f"--mate {spec!r}: want NAME:key=value")
        name, kv = spec.split(":", 1)
        m = self.mate(name)
        k, v = parse_kv(kv)
        r = self.d.call("set_mate", id=m["id"], **{k: v})
        self._regen(f"mate {name} {k}={v}", r)
        sol = self.d.call("solve_assembly")
        bad = sol.get("errored_mates") or []
        if bad:
            self.log(f"  solve: mates in error {bad}")
            self.answer["changes"][-1]["solve_errors"] = bad

    def no_limits(self):
        """Every mate's limits in --asm cleared: a range then ends where
        the parts first touch, not on a limit a stage wrote."""
        cleared = []
        for m in self.mates().values():
            lim = m.get("limits") or {}
            keys = {k: None for k in ("rotation_range_deg", "offset_range_mm",
                                      "dx_range_mm", "dy_range_mm")
                    if k in lim}
            if keys:
                self.d.call("set_mate", id=m["id"], **keys)
                cleared.append(m["name"])
        self.answer["changes"].append({"change": "limits cleared",
                                       "mates": cleared})
        self.log(f"  limits cleared: {', '.join(cleared) or 'none'}")

    def config(self, name):
        self.activate()
        cfgs = self.d.call("list_configurations").get("configurations", [])
        row = next((c for c in cfgs if c.get("name") == name), None)
        if row is None:
            raise Refused(f"no configuration {name!r} in {self.asm}; it has "
                          f"{', '.join(c.get('name', '?') for c in cfgs)}")
        self.d.call("set_active_configuration", id=row["id"])
        self.answer["changes"].append({"change": f"configuration {name}"})

    def did_not_follow(self):
        """The parts whose baked rest was computed from a variable that
        moved (fs_skeleton's record): their shape is the old one."""
        import fs_skeleton as SK
        now = {v["name"]: v.get("value") for v in
               self.d.call("list_variables")["variables"]}
        try:
            rows = SK.stale(now)
        except OSError:
            return
        for area, part, moved in rows:
            self.answer["did_not_follow"].append(
                {"area": area, "part": part,
                 "variables": [m[0] for m in moved]})
        if rows:
            self.log("  did not follow (baked; the old shape until the "
                     "suspension stage runs): "
                     + ", ".join(f"{p}" for _, p, _ in rows))

    # -- questions --------------------------------------------------------
    def mate_range(self, name):
        m = self.mate(name)
        t = time.time()
        r = self.d.request("mate_range", {"mate": m["id"]}, timeout=1800)
        u = "deg" if r["dof"] == "rotation" else "mm"
        row = {"question": f"range {name}", "dof": r["dof"],
               "seconds": round(time.time() - t, 1)}
        for end in ("min", "max"):
            e = r[end]
            row[end] = {"state": e["state"],
                        f"limit_{u}": e.get(f"limit_{u}"),
                        "pair": (f"{e['pair']['a_name']} / "
                                 f"{e['pair']['b_name']}"
                                 if e.get("pair") else None),
                        "text": e.get("text")}
            self.log(f"  {name} {end}: {e.get('text')}")
        self.answer["questions"].append(row)

    def clash(self, a, b):
        self.activate()
        t = time.time()
        r = self.d.request("interference", {"a": a, "b": b}, timeout=900)
        row = {"question": f"clash {a} / {b}", "state": r.get("state"),
               "volume_mm3": r.get("volume_mm3"),
               "distance_mm": r.get("distance", r.get("distance_mm")),
               "seconds": round(time.time() - t, 1)}
        self.log(f"  {a} / {b}: {row['state']}, volume "
                 f"{row['volume_mm3']} mm3, distance {row['distance_mm']} mm")
        self.answer["questions"].append(row)

    def clearance(self, a, b):
        self.activate()
        t = time.time()
        r = self.d.request("measure", {"a": {"occurrence": a},
                                       "b": {"occurrence": b}}, timeout=900)
        row = {"question": f"clearance {a} / {b}",
               "distance_mm": r.get("distance"),
               "point_a": r.get("point_a"), "point_b": r.get("point_b"),
               "seconds": round(time.time() - t, 1)}
        self.log(f"  {a} / {b}: {row['distance_mm']} mm")
        self.answer["questions"].append(row)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", default="suspension",
                    help="suspension | corner | car | a .lob path")
    ap.add_argument("--asm", help="the assembly the mates and occurrences "
                    "are in (susp_front, susp_rear, Car, ...)")
    ap.add_argument("--hp", action="append", default=[])
    ap.add_argument("--var", action="append", default=[])
    ap.add_argument("--feature", nargs="+", action="append", default=[],
                    metavar=("PART/FEATURE", "KEY=VALUE"))
    ap.add_argument("--mate", action="append", default=[])
    ap.add_argument("--config", help="a configuration of --asm to make "
                    "active (the suspension's ranges: heave)")
    ap.add_argument("--no-limits", action="store_true",
                    help="clear --asm's mate limits first")
    ap.add_argument("--range", action="append", default=[])
    ap.add_argument("--clash", nargs=2, action="append", default=[])
    ap.add_argument("--clearance", nargs=2, action="append", default=[])
    ap.add_argument("--json", action="store_true",
                    help="print the answer as JSON")
    a = ap.parse_args(argv)

    out_dir = S.out_dir()
    src, stage = PROJECTS.get(a.project, (a.project, None))
    src = src if os.path.isabs(src) else os.path.join(out_dir, src)
    t0 = time.time()

    def log(msg):
        if not a.json:
            print(msg, flush=True)

    try:
        copy = copy_project(src, out_dir)
        d = Client(a.port, timeout=900)
        t = time.time()
        r = d.call("open_project", path=copy)
        if isinstance(r, dict) and r.get("error"):
            raise Refused(f"open {copy}: {r['error']}")
        log(f"opened a copy of {os.path.relpath(src, out_dir)} "
            f"({time.time() - t:.1f} s)")
        p = Probe(d, a.asm, log)
        p.moved_hp = False
        for spec in a.hp:
            p.move_hp(spec)
        for spec in a.var:
            k, v = parse_kv(spec)
            p.set_var(k, v)
        for spec in a.feature:
            p.feature(spec[0], [parse_kv(x) for x in spec[1:]])
        if a.config:
            p.config(a.config)
        if a.no_limits:
            p.no_limits()
        for spec in a.mate:
            p.set_mate(spec)
        if p.moved_hp:
            p.did_not_follow()
        for name in a.range:
            p.mate_range(name)
        for x, y in a.clash:
            p.clash(x, y)
        for x, y in a.clearance:
            p.clearance(x, y)
        p.answer["seconds"] = round(time.time() - t0, 1)
        p.answer["project"] = os.path.relpath(src, out_dir)
        if a.json:
            print(json.dumps(p.answer, indent=1))
        else:
            log(f"answered in {p.answer['seconds']} s")
        return 0
    except Refused as exc:
        msg = str(exc)
        if stage and "build.py" not in msg:
            msg += (f" (the saved project is {stage}'s: build.py --port P "
                    f"--from {stage})")
        if a.json:
            print(json.dumps({"refused": msg}))
        else:
            print(f"refused: {msg}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
