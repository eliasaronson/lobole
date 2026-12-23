# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The performance harness's workloads and fixtures (tools/bench.py).

A WORKLOAD is a row: its instance kind, its fixture, an untimed setup, a
timed body, the reset between repeats, its repeats, and the assertions that
prove it measured what its name says. The body times its own calls
(`ctx.timed`), so a check inside it costs nothing; `ctx.note` keeps what the
app reported (regen counts, log phases) beside the times, and a phase the app
stopped reporting is kept as missing, never as zero.

A FIXTURE is a project a generator builds, once, into
~/.cache/lobole/bench/fixtures/<name>-<hash>/: the hash is over the
generator's own files, the generators it imports, generators/_lib.py and its
recipe, so editing any of them builds it again. Most recipes are the
generator's own test.json (generators/README.md#the-big-generators-as-tests);
the chassis has none and is declared here.

docs/performance/README.md#the-workloads says why each one is here.
"""
import dataclasses
import hashlib
import importlib.util
import json
import math
import os
import re
import shutil
import subprocess
import sys
from typing import Callable, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
GEN = os.path.join(ROOT, "generators")
sys.path.insert(0, HERE)
import generator_tests  # noqa: E402


# --------------------------------------------------------------- fixtures --

def _imports(path):
    try:
        with open(path, encoding="utf-8") as f:
            text = f.read()
    except OSError:
        return set()
    return set(re.findall(r"^\s*(?:from|import)\s+([A-Za-z_]\w*)", text,
                          re.M))


def _module_files():
    """{module name: generators file} for every .py under generators/."""
    found = {}
    for dirpath, _, files in os.walk(GEN):
        for f in files:
            if f.endswith(".py"):
                found.setdefault(f[:-3], os.path.join(dirpath, f))
    return found


@dataclasses.dataclass
class Fixture:
    name: str
    project: str          # the saved project, relative to the output dir
    decl: dict            # test.json-shaped: steps, markers, instance, ...
    set: str = "default"  # default | big
    probe: Optional[Callable] = None  # (client, project) -> dict, at build

    def files(self):
        """The files the hash covers, relative to generators/: the
        generator's own (its directory, or its one file), every generators
        module they import, transitively, the scripts its steps name, and
        _lib.py."""
        mods = _module_files()
        root = os.path.join(GEN, self.name)
        todo = []
        if os.path.isdir(root):
            for dirpath, _, fs in os.walk(root):
                todo += [os.path.join(dirpath, f) for f in fs
                         if not f.endswith((".pyc",))]
        for step in self.decl["steps"]:
            for a in step:
                if a.startswith("{generators}/"):
                    todo.append(os.path.join(GEN, a[len("{generators}/"):]))
        todo.append(os.path.join(GEN, "_lib.py"))
        seen = set()
        while todo:
            p = os.path.normpath(todo.pop())
            if p in seen or not os.path.isfile(p):
                continue
            seen.add(p)
            if p.endswith(".py"):
                for m in _imports(p):
                    if m in mods:
                        todo.append(mods[m])
        return sorted(os.path.relpath(p, GEN) for p in seen)

    def hash(self):
        h = hashlib.sha256()
        h.update(json.dumps({"steps": self.decl["steps"],
                             "project": self.project},
                            sort_keys=True).encode())
        for rel in self.files():
            h.update(rel.encode() + b"\0")
            with open(os.path.join(GEN, rel), "rb") as f:
                h.update(f.read())
            h.update(b"\0")
        return h.hexdigest()[:12]


def fixture_command(fx, port, out, python):
    return generator_tests.command(fx.decl, port, out, python)


def _probe_cam(client, project):
    """The board job's move counts, per operation, as the fixture's build
    made them: cam/chess-board asserts the binary under test makes the
    same."""
    client.request("open_project", {"path": project}, timeout=600)
    return {"cam_moves": cam_moves(client, cam_toolpath_all(client))}


def _declared():
    tests = generator_tests.load()
    fx = {}

    def from_test(name, project, set_="default", probe=None):
        fx[name] = Fixture(name, project, tests[name], set_, probe)

    # --stage preview saves the project it checked as om615-unchecked.lob:
    # "unchecked" is the motion it did not run, not the build.
    from_test("om615", "om615/om615-unchecked.lob")
    from_test("engine", "engine/engine.lob")
    from_test("hook", "hook/hook.lob")
    from_test("hinge_box", "hinge_box/hinge_box.lob")
    from_test("chess", "chess/chess_only.lob", probe=_probe_cam)
    fx["chassis"] = Fixture("chassis", "chassis/chassis.lob", {
        "steps": [["{python}", "-u", "{generators}/chassis/chassis.py",
                   "--port", "{port}", "--out", "{out}/chassis",
                   "--save", "{out}/chassis/chassis.lob"]],
        "markers": ["project saved to"],
        "renders": False,
        "budget_s": 900,
    })
    from_test("clock", "clock/clock.lob", "big")
    from_test("planetary", "planetary/planetary.lob", "big")
    # The Formula Student car, every stage: its rounds and fillets on aero
    # parts build off the frame, and what follows each was the hold
    # open/settled measures (docs/ui/long-operations.md#heavy-features).
    # It has no test.json; declared here, as the chassis is.
    fx["fs_ev"] = Fixture("fs_ev", "fs_ev/car.lob", {
        "steps": [["{python}", "-u", "{generators}/fs_ev/build.py",
                   "--port", "{port}"]],
        "markers": ["rules: "],
        "renders": False,
        "budget_s": 14400,
    }, "big")
    return fx


FIXTURES = _declared()


# ------------------------------------------------------------ the helpers --

def get_state(ctx):
    return ctx.call("get_state")


def regen_executed(ctx):
    r = get_state(ctx).get("regen", {})
    return r.get("executed"), r.get("cached")


SYNC_RE = re.compile(r"(Document|Job|Assembly) synced: .*? in (\d+(?:\.\d+)?)"
                     r" ms \[([^\]]*)\]")
PAIR_RE = re.compile(r"([a-z][a-z ]*?) (\d+(?:\.\d+)?)")


def sync_phases(text):
    """The phases of the last "... synced ... in N ms [a N, b N]" line in
    `text`, in ms, keyed "<kind> sync" and "<kind> sync: <phase>"; {} when
    there is none."""
    found = list(SYNC_RE.finditer(text))
    if not found:
        return {}
    m = found[-1]
    kind = m.group(1).lower()
    out = {f"{kind}_sync_ms": float(m.group(2))}
    for k, v in PAIR_RE.findall(m.group(3)):
        out[f"{kind}_sync_{k.strip().replace(' ', '_')}_ms"] = float(v)
    return out


def cam_toolpath_all(client):
    """cam_toolpath of every setup of the open job, {setup: result}."""
    setups = client.request("list_cam_setups", {}, timeout=600)
    out = {}
    for s in setups.get("setups", []):
        sid = s.get("id", s.get("name"))
        out[str(sid)] = client.request("cam_toolpath", {"setup": sid},
                                       timeout=1800)
    return out


def cam_moves(client, results):
    return {sid: [op.get("moves") for op in r.get("operations", [])]
            for sid, r in results.items()}


# -------------------------------------------------------------- workloads --

@dataclasses.dataclass
class Workload:
    name: str
    doc: str
    # headless (LOBOLE_RENDERER=none), renders (the renderer started at
    # launch) or lazy (left to the first pixel call): all --headless.
    kind: str
    body: Callable
    setup: Callable = lambda ctx: None
    reset: Optional[Callable] = None
    finish: Optional[Callable] = None
    fixture: Optional[str] = None
    repeats: int = 5
    inputs: tuple = ()
    set: str = "default"
    launches: bool = False          # the body launches its own instance
    fresh_instance: bool = False    # one instance per repeat
    estimate_s: float = 60.0        # rough, for --dry-run before a history
    setup_s: float = 10.0


def _new_project(ctx):
    ctx.call("new_project")


# startup ------------------------------------------------------------------

def _startup():
    # "lazy": no LOBOLE_RENDERER, as an instance nobody configured runs --
    # and what an older build's --headless accepts, so `ab` against one
    # compares the same launch.
    def body(ctx):
        ping = ctx.launch_timed("lazy")
        ctx.expect(ping.get("mode") == "headless",
                   f"the instance launched is {ping.get('mode')}, not "
                   "headless")
        state = (ping.get("renderer") or {}).get("state", "not_started")
        ctx.expect(state == "not_started",
                   f"the renderer is {state} at the first ping: nothing "
                   "asked for pixels")
    return Workload(
        "startup/headless", "launch --headless to the first ping answered "
        "(no renderer started)", "lazy", body, launches=True, estimate_s=10,
        setup_s=0)


def _first_render(which):
    # Launch to the first screenshot answered: the renderer's bring-up on
    # the first rung LOBOLE_RENDERER leaves (a GPU, or lavapipe), plus one
    # capture of an empty part.
    renderer = {"gpu": "hardware", "software": "software"}[which]

    def body(ctx):
        shot = os.path.join(ctx.work, "first.png")
        ctx.launch_timed(
            "lazy", env={"LOBOLE_RENDERER": renderer},
            then=lambda app: app.client.request(
                "screenshot", {"path": shot}, timeout=180),
            phase="launch_to_first_screenshot")
        ctx.expect(os.path.exists(shot), "the first screenshot was written")
    return Workload(
        f"first-render/{which}", "launch --headless with "
        f"LOBOLE_RENDERER={renderer} to the first screenshot answered",
        "lazy", body, launches=True, estimate_s=20, setup_s=0)


# open -----------------------------------------------------------------------

# Rough seconds for a whole open/rebuild row (warm-up and five repeats), for
# --dry-run before this machine has a history of it. Rough on purpose: the
# history replaces them after the first run.
REBUILD_S = {"om615": 300, "engine": 90, "clock": 900, "planetary": 400,
             "fs_ev": 600}

def _open_baked(fx, kind="headless"):
    # "lazy" is the instance nobody configured (an MCP or agent instance):
    # it can render, so an open that frames the camera exactly instead of
    # leaving that to the first look costs here and not in the "headless"
    # row, which cannot render (docs/rendering/README.md#the-camera-fit-waits-for-a-look).
    def setup(ctx):
        ctx.working_copy()
        ctx.call("new_project")

    def body(ctx):
        r = ctx.timed("open", "open_project", path=ctx.state["copy"])
        rebuilt = r.get("rebuilt_parts")
        ctx.expect(rebuilt == 0,
                   f"a baked open rebuilt {rebuilt} part(s) "
                   f"({r.get('rebuild_reason')})")

    name = f"open/baked/{fx}" if kind == "headless" else \
        f"open/baked-{kind}/{fx}"
    return Workload(
        name, f"open_project of {fx}, baked by this build, on a {kind} "
        "instance",
        kind, body, setup, reset=_new_project, fixture=fx,
        set=FIXTURES[fx].set, estimate_s=REBUILD_S.get(fx, 30) // 10 + 10,
        setup_s=10)


def _strip_geometry(src, dst):
    """A copy of the project at `src` with every part's saved geometry
    removed (`<part dir>/geometry/`, docs/versioning/README.md#baked-geometry).
    Returns the names of the parts that had one: an empty part bakes
    nothing, so it has nothing to rebuild."""
    shutil.copytree(src, dst, symlinks=True)
    index = os.path.join(dst, "project.json")
    if not os.path.isfile(index):
        # A one-part project is the part's own directory.
        geo = os.path.join(dst, "geometry")
        if os.path.isdir(geo):
            shutil.rmtree(geo)
            return [os.path.basename(src)]
        return []
    with open(index) as f:
        docs = json.load(f).get("documents", [])
    names = []
    for d in docs:
        geo = os.path.join(dst, d.get("dir", ""), "geometry")
        if d.get("type") == "part" and os.path.isdir(geo):
            shutil.rmtree(geo)
            names.append(d["name"])
    return sorted(names)


def _stripped_setup(ctx):
    if "stripped" not in ctx.state:
        src = ctx.working_copy()
        dst = os.path.join(ctx.work, "rebuild-" + os.path.basename(src))
        ctx.state["removed"] = _strip_geometry(src, dst)
        ctx.state["stripped"] = dst
    ctx.expect(bool(ctx.state["removed"]),
               "the project has no part with saved geometry to remove")
    ctx.call("new_project")


def _open_rebuild(fx):
    setup = _stripped_setup

    def body(ctx):
        r = ctx.timed("open", "open_project", path=ctx.state["stripped"])
        # open_project answers a count, and the reason when they share one.
        rebuilt, want = r.get("rebuilt_parts"), len(ctx.state["removed"])
        ctx.note("rebuilt_parts", rebuilt)
        ctx.expect(rebuilt == want,
                   f"{rebuilt} part(s) rebuilt, not every one of the {want} "
                   f"whose geometry was removed ({ctx.state['removed']})")
        ctx.expect(r.get("rebuild_reason") == "no saved geometry",
                   f"the rebuild's reason is {r.get('rebuild_reason')!r}, "
                   "not \"no saved geometry\"")

    return Workload(
        f"open/rebuild/{fx}",
        f"open_project of {fx} with every part's geometry/ removed",
        "headless", body, setup, reset=_new_project, fixture=fx,
        set=FIXTURES[fx].set, estimate_s=REBUILD_S.get(fx, 30), setup_s=10)


def _open_settled(fx):
    # open/rebuild stops at the answer, which comes before any heavy
    # feature's build lands; this one goes on until the last `feature` job
    # has landed, with the longest hold of the main thread meanwhile: what
    # a second connection pinging every 20 ms waited longest for.
    import threading
    import time

    def body(ctx):
        from lobole.client import Client
        pinger = Client(ctx.app.port, timeout=600)
        gaps, stop = [], threading.Event()

        def ping():
            last = time.monotonic()
            while not stop.is_set():
                pinger.request("ping", {}, timeout=600)
                now = time.monotonic()
                gaps.append(now - last)
                last = now
                time.sleep(0.02)

        th = threading.Thread(target=ping)
        th.start()
        jobs = set()
        try:
            t0 = time.perf_counter()
            ctx.timed("open", "open_project", path=ctx.state["stripped"])
            while True:
                now = [j for j in ctx.call("background_jobs")["jobs"]
                       if j["kind"] == "feature"]
                jobs.update(j["id"] for j in now)
                if not now:
                    break
                time.sleep(0.05)
            settled = time.perf_counter() - t0
        finally:
            stop.set()
            th.join()
            pinger.close()
        if ctx.sample is not None:
            ctx.sample["total"] += settled - ctx.sample["phases"]["open"]
            ctx.sample["phases"]["settled"] = round(settled, 6)
        ctx.note("feature_jobs", len(jobs))
        ctx.note("longest_hold_ms", round(1000 * max(gaps or [0.0]), 1))
        unbuilt = []
        for part in ctx.call("list_parts").get("parts", []):
            if part.get("type", "part") != "part":
                continue
            regen = ctx.call("get_state", part=part["name"]).get("regen", {})
            if regen.get("unbuilt"):
                unbuilt.append(part["name"])
        ctx.expect(not unbuilt, f"parts left not built: {unbuilt[:8]}")

    return Workload(
        f"open/settled/{fx}",
        f"open_project of {fx} with every part's geometry/ removed, until "
        "the last heavy feature's build has landed",
        "headless", body, _stripped_setup, reset=_new_project, fixture=fx,
        set=FIXTURES[fx].set, estimate_s=2 * REBUILD_S.get(fx, 30),
        setup_s=10)


# history ------------------------------------------------------------------

HEAD_PART = "cylinder head"


def _history_setup(ctx):
    """Open the head and evaluate it once, untimed. A baked open installs
    the tip's bodies and nothing else, so the first return to the opened
    state rebuilds from the start by design
    (docs/versioning/README.md#baked-geometry); what is measured is the
    cache a session has, not the load."""
    ctx.call("open_project", path=ctx.working_copy())
    ctx.call("set_active_part", part=HEAD_PART)
    ctx.state["edit"] = _head_edit(ctx)
    ctx.state["edits"] = 0
    ctx.call("set_rollback", index=0)
    ctx.call("set_rollback", index=-1)


def _head_edit(ctx):
    """The edit: the second Extrude's distance, 1 % longer, so everything
    after it executes and its undo has a whole chain to find in the cache.
    Not a variable edit: no feature of the generated head reads a variable
    (its two part parameters drive nothing), and an edit nothing reads
    executes nothing."""
    feats = get_state(ctx)["features"]
    extrudes = [f for f in feats if f.get("type") == "Extrude"
                and isinstance(f.get("distance"), (int, float))
                and f.get("end_mode", "blind") == "blind"]
    if len(extrudes) < 2:
        raise RuntimeError(f"{HEAD_PART} has no second blind Extrude to edit")
    f = dict(extrudes[1])
    spec = {k: v for k, v in f.items() if k not in (
        "error", "warning", "status", "index", "regen", "derived",
        "error_after_earlier_failure")}
    return {"id": f["id"], "spec": spec, "distance": f["distance"]}


def _history_body(ctx):
    def returned(what):
        ex, _ = regen_executed(ctx)
        ctx.note(f"{what}_executed", ex)
        ctx.expect(ex == 0, f"{what} executed {ex} feature(s), not 0: the "
                   "regen cache missed")

    ctx.timed("rollback_start", "set_rollback", index=0)
    ctx.timed("rollback_back", "set_rollback", index=-1)
    returned("rollback_back")
    # A distance no repeat has used, so the edit executes every time and
    # leaves the same amount behind it.
    e = ctx.state["edit"]
    ctx.state["edits"] += 1
    spec = dict(e["spec"], distance=round(
        e["distance"] * (1 + 0.01 * ctx.state["edits"]), 6))
    ctx.timed("edit", "modify_feature", feature_id=e["id"], feature=spec)
    ex, _ = regen_executed(ctx)
    ctx.note("edit_executed", ex)
    ctx.expect(ex is not None and ex > 0,
               f"the edit executed {ex} feature(s): it measured nothing")
    ctx.timed("undo", "undo")
    returned("undo")
    ctx.timed("redo", "redo")
    returned("redo")


# boolean --------------------------------------------------------------------

def _plate_n(ctx):
    return 20 if ctx.scale == "full" else 3


def _plate_calls(n, pitch=5.0, dia=2.0):
    """A plate with an n x n Hole pattern from one point sketch, and beside
    it a plate of n*n separate Cylinder cuts: one batch."""
    size = n * pitch
    plane = {"origin": [0, 0, 3], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}
    calls = [
        {"method": "add_feature", "params": {"feature": {
            "type": "Box", "name": "Patterned", "on": "Top", "width": size,
            "depth": size, "height": 3, "centered": False, "offset": [0, 0],
            "mode": "new_body"}}},
        {"method": "add_feature", "params": {"feature": {
            "type": "Sketch", "name": "Hole centres", "plane": plane,
            "entities": [{"type": "point",
                          "p": [pitch / 2 + i * pitch, pitch / 2 + j * pitch]}
                         for i in range(n) for j in range(n)]}}},
        {"method": "add_feature", "params": {"feature": {
            "type": "Hole", "name": "Holes", "sketch_id": {"$ref": 2},
            "diameter": dia, "through": True}}},
        {"method": "add_feature", "params": {"feature": {
            "type": "Box", "name": "Separate", "on": "Top", "width": size,
            "depth": size, "height": 3, "centered": False,
            "offset": [size + 10, 0], "mode": "new_body"}}},
    ]
    for i in range(n):
        for j in range(n):
            calls.append({"method": "add_feature", "params": {"feature": {
                "type": "Cylinder", "name": f"Cut {i},{j}", "on": "Top",
                "diameter": dia, "height": 10,
                "offset": [size + 10 + pitch / 2 + i * pitch,
                           pitch / 2 + j * pitch], "mode": "cut"}}})
    return calls


def _plate_body(ctx):
    n = _plate_n(ctx)
    ctx.timed("batch", "batch", calls=_plate_calls(n))
    ex, _ = regen_executed(ctx)
    ctx.note("executed", ex)
    bodies = ctx.call("list_elements", max_faces=100000)["bodies"]
    holes = [sum(1 for f in b["faces"] if f.get("kind") == "cylinder"
                 and abs((f.get("radius") or 0) - 1.0) < 1e-6)
             for b in bodies]
    ctx.expect(holes == [n * n, n * n],
               f"hole faces per plate {holes}, not [{n * n}, {n * n}]")


# scaling --------------------------------------------------------------------

def _run_scaling(ctx, base_n, run_once):
    """Run `run_once(ctx, n, phase)` at `n` and `2n` with a fresh project
    between them, asserting closed-form volume and body count at both."""
    ctx.note("count", base_n)
    run_once(ctx, base_n, "n")
    _new_project(ctx)
    run_once(ctx, 2 * base_n, "2n")
    ph = ctx.sample["phases"] if ctx.sample else {}
    tn, t2n = ph.get("n"), ph.get("2n")
    if isinstance(tn, (int, float)) and tn > 0 \
            and isinstance(t2n, (int, float)):
        ctx.note("growth", round(t2n / tn, 3))


def _assert_mass(ctx, expected_vol, expected_bodies, what, rel_tol=1e-5):
    mp = ctx.call("mass_properties")
    bodies = mp.get("bodies", [])
    vol = (mp.get("total") or {}).get("volume_mm3", 0.0)
    ctx.expect(len(bodies) == expected_bodies,
               f"{what}: {len(bodies)} bodies, expected {expected_bodies}")
    ctx.expect(math.isclose(vol, expected_vol, rel_tol=rel_tol),
               f"{what}: volume {vol:.6f} mm3, expected {expected_vol:.6f}")


def _check_regen(ctx, r, what):
    failed = (r.get("regen") or {}).get("failed", [])
    ctx.expect(not failed, f"{what} regen failed: {failed}")


def _pegs_once(ctx, n, phase):
    cols = max(1, int(math.ceil(math.sqrt(n))))
    rows = max(1, int(math.ceil(n / cols)))
    pitch, r, h, plate_h = 6.0, 1.5, 10.0, 5.0
    w, d = (cols + 1) * pitch, (rows + 1) * pitch
    ctx.call("add_feature", feature={
        "type": "Box", "name": "Plate", "on": "Top", "width": w, "depth": d,
        "height": plate_h, "centered": False, "offset": [0.0, 0.0],
        "mode": "new_body"})
    pts = [[(i % cols + 1) * pitch, (i // cols + 1) * pitch] for i in range(n)]
    sk = ctx.call("add_feature", feature={
        "type": "Sketch", "name": "Pegs",
        "plane": {"origin": [0, 0, plate_h], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "circle", "center": p, "radius": r}
                     for p in pts]})
    res = ctx.timed(phase, "add_feature", feature={
        "type": "Extrude", "name": "AddPegs", "sketch_id": sk["id"],
        "distance": h, "mode": "add"})
    _check_regen(ctx, res, f"pegs({n})")
    expected = w * d * plate_h + n * math.pi * r * r * h
    _assert_mass(ctx, expected, 1, f"boolean/pegs({n})")


def _pegs_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 4, _pegs_once)


def _fins_once(ctx, n, phase):
    disc_r, disc_h = 40.0, 5.0
    fin_l, fin_w, fin_h = 20.0, 1.0, 15.0
    ctx.call("add_feature", feature={
        "type": "Cylinder", "name": "Hub", "on": "Top",
        "diameter": 2.0 * disc_r, "height": disc_h, "mode": "new_body"})
    sk = ctx.call("add_feature", feature={
        "type": "Sketch", "name": "Fin",
        "plane": {"origin": [0, 0, disc_h], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "rect", "c1": [15.0, -fin_w / 2.0],
                      "c2": [15.0 + fin_l, fin_w / 2.0]}]})
    fin = ctx.call("add_feature", feature={
        "type": "Extrude", "name": "SeedFin", "sketch_id": sk["id"],
        "distance": fin_h, "mode": "add"})
    res = ctx.timed(phase, "add_feature", feature={
        "type": "Pattern", "name": "Fins", "kind": "circular",
        "source_id": fin["id"], "axis": {"kind": "z"},
        "count": n, "angle_deg": 360.0 / n})
    _check_regen(ctx, res, f"fins({n})")
    expected = math.pi * disc_r * disc_r * disc_h + n * fin_l * fin_w * fin_h
    _assert_mass(ctx, expected, 1, f"pattern/fins({n})")


def _fins_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 4, _fins_once)


def _pins_once(ctx, n, phase):
    cols = 4 if ctx.scale == "full" else 2
    rows = n // cols
    r, h = 2.0, 10.0
    pin = ctx.call("add_feature", feature={
        "type": "Cylinder", "name": "Pin", "on": "Top",
        "diameter": 2.0 * r, "height": h, "mode": "new_body"})
    row = ctx.call("add_feature", feature={
        "type": "Pattern", "name": "Row", "kind": "linear",
        "source_id": pin["id"], "axis": {"kind": "x"},
        "count": cols, "spacing": 8.0})
    res = ctx.timed(phase, "add_feature", feature={
        "type": "Pattern", "name": "Grid", "kind": "linear",
        "source_id": row["id"], "axis": {"kind": "y"},
        "count": rows, "spacing": 8.0})
    _check_regen(ctx, res, f"pins({n})")
    total_pins = cols * rows
    expected = total_pins * math.pi * r * r * h
    _assert_mass(ctx, expected, total_pins, f"pattern/pins({n})")


def _pins_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 4, _pins_once)


def _ring_once(ctx, n, phase):
    r, h, d = 5.0, 10.0, 7.0
    ring_r = d / (2.0 * math.sin(math.pi / n))
    ctx.call("add_feature", feature={
        "type": "Cylinder", "name": "Seg0", "on": "Top",
        "diameter": 2.0 * r, "height": h, "offset": [ring_r, 0.0],
        "mode": "new_body"})
    calls = [{"method": "add_feature", "params": {"feature": {
        "type": "Cylinder", "name": f"Seg{i}", "on": "Top",
        "diameter": 2.0 * r, "height": h,
        "offset": [ring_r * math.cos(2.0 * math.pi * i / n),
                   ring_r * math.sin(2.0 * math.pi * i / n)],
        "mode": "add"}}} for i in range(1, n)]
    res = ctx.timed(phase, "batch", calls=calls)
    _check_regen(ctx, res, f"ring({n})")
    lens = (2.0 * r * r * math.acos(d / (2.0 * r))
            - 0.5 * d * math.sqrt(4.0 * r * r - d * d))
    expected = n * (math.pi * r * r * h - lens * h)
    _assert_mass(ctx, expected, 1, f"boolean/ring({n})")


def _ring_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 5, _ring_once)


def _grooves_once(ctx, n, phase):
    w_box, h_box = 60.0, 30.0
    r_fillet, r_bore = 3.0, 15.0
    r_in, r_out, w_g = 14.0, 17.0, 1.0
    box = ctx.call("add_feature", feature={
        "type": "Box", "name": "Block", "on": "Top", "width": w_box,
        "depth": w_box, "height": h_box, "centered": True,
        "offset": [0.0, 0.0], "mode": "new_body"})
    ctx.call("add_feature", feature={
        "type": "Fillet", "name": "CornerFillet", "radius": r_fillet,
        "edges": {"made_by": box["id"], "min_length": h_box - 1.0,
                  "max_length": h_box + 1.0, "expected_count": 4}})
    ctx.call("add_feature", feature={
        "type": "Cylinder", "name": "Bore", "on": "Top",
        "diameter": 2.0 * r_bore, "height": h_box, "offset": [0.0, 0.0],
        "mode": "cut"})
    calls = []
    for i in range(n):
        th = 2.0 * math.pi * i / n
        c, s = math.cos(th), math.sin(th)
        local_pts = [(r_in, -w_g / 2.0), (r_out, -w_g / 2.0),
                     (r_out, w_g / 2.0), (r_in, w_g / 2.0)]
        pts = [[x * c - y * s, x * s + y * c] for x, y in local_pts]
        ents = [{"type": "line", "a": pts[k], "b": pts[(k + 1) % 4]}
                for k in range(4)]
        calls.append({"method": "add_feature", "params": {"feature": {
            "type": "Sketch", "name": f"GSk{i}",
            "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
            "entities": ents}}})
        calls.append({"method": "add_feature", "params": {"feature": {
            "type": "Extrude", "name": f"Grv{i}",
            "sketch_id": {"$ref": 2 * i + 1}, "distance": h_box,
            "mode": "cut"}}})
    res = ctx.timed(phase, "batch", calls=calls)
    _check_regen(ctx, res, f"grooves({n})")
    a = w_g / 2.0
    bore_sector = a * math.sqrt(r_bore * r_bore - a * a) \
        + r_bore * r_bore * math.asin(a / r_bore)
    groove_area = w_g * r_out - bore_sector
    expected = (w_box * w_box * h_box
                - (4.0 - math.pi) * r_fillet * r_fillet * h_box
                - math.pi * r_bore * r_bore * h_box
                - n * h_box * groove_area)
    _assert_mass(ctx, expected, 1, f"boolean/grooves({n})")


def _grooves_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 4, _grooves_once)


def _outline_once(ctx, n, phase):
    r, h, d = 30.0, 10.0, 1.0
    pts = [[r * math.cos(2.0 * math.pi * i / n),
            r * math.sin(2.0 * math.pi * i / n)] for i in range(n)]
    sk = ctx.call("add_feature", feature={
        "type": "Sketch", "name": "Polygon",
        "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "line", "a": pts[i], "b": pts[(i + 1) % n]}
                     for i in range(n)]})
    ext = ctx.call("add_feature", feature={
        "type": "Extrude", "name": "Prism", "sketch_id": sk["id"],
        "distance": h, "mode": "new_body"})
    res = ctx.timed(phase, "add_feature", feature={
        "type": "Chamfer", "name": "OutlineChamfer", "radius": d,
        "edges": {"between": [
            {"made_by": ext["id"], "role": "end_cap", "normal": [0, 0, 1]},
            {"made_by": ext["id"], "role": "side"}],
            "expected_count": n}})
    _check_regen(ctx, res, f"outline({n})")
    apothem = r * math.cos(math.pi / n)
    t = math.tan(math.pi / n)
    base_area = n * apothem * apothem * t
    expected = base_area * (h - d) + n * t * (
        apothem ** 3 - (apothem - d) ** 3) / 3.0
    _assert_mass(ctx, expected, 1, f"blend/outline({n})")


def _outline_body(ctx):
    _run_scaling(ctx, 16 if ctx.scale == "full" else 4, _outline_once)


# step -------------------------------------------------------------------------

STEP_FILES = {
    "linkrods": "~/Documents/CAD/OCCT/data/step/linkrods.step",
    "usb3stacked": "~/Documents/CAD/kicad-source-mirror/demos/cm5_minima/"
                   "CM5IO.3dshapes/USB3stacked.STEP",
}


def _bodies(ctx):
    return len(get_state(ctx).get("bodies", []))


def _step_import(name, path):
    def body(ctx):
        ctx.timed("import", "import_step", path=os.path.expanduser(path))
        n = _bodies(ctx)
        ctx.note("bodies", n)
        ctx.expect(n > 0, "the import made no body")
        first = ctx.state.setdefault("bodies", n)
        ctx.expect(n == first, f"{n} bodies, where the first import made "
                   f"{first}")

    return Workload(
        f"step/import/{name}", f"import_step of {path}", "headless", body,
        _new_project, reset=_new_project, inputs=(path,), estimate_s=20,
        setup_s=2)


def _step_export(name, path):
    def setup(ctx):
        ctx.call("new_project")
        ctx.call("import_step", path=os.path.expanduser(path))
        ctx.state["bodies"] = _bodies(ctx)
        ctx.state["out"] = os.path.join(ctx.work, "export.step")

    def body(ctx):
        r = ctx.timed("export", "export_step", path=ctx.state["out"])
        ctx.expect(os.path.getsize(ctx.state["out"]) > 0,
                   "the export wrote nothing")
        ctx.note("bodies", len(r.get("bodies", [])) if isinstance(
            r.get("bodies"), list) else r.get("bodies"))

    def finish(ctx):
        ctx.call("new_project")
        ctx.call("import_step", path=ctx.state["out"])
        n = _bodies(ctx)
        ctx.expect(n == ctx.state["bodies"],
                   f"the export reads back as {n} bodies, not "
                   f"{ctx.state['bodies']}")

    return Workload(
        f"step/export/{name}", f"export_step of what {path} imported",
        "headless", body, setup, finish=finish, inputs=(path,),
        estimate_s=20, setup_s=10)


# render -----------------------------------------------------------------------

RENDER_FIXTURES = ("om615", "chassis")


def _first_capture(fx):
    def setup(ctx):
        if "copy" not in ctx.state:
            ctx.working_copy()
        ctx.call("new_project")

    def body(ctx):
        mark = ctx.log_mark()
        ctx.timed("open", "open_project", path=ctx.state["copy"])
        ctx.timed("capture", "screenshot",
                  path=os.path.join(ctx.work, "first.png"))
        ph = sync_phases(ctx.log_since(mark))
        ctx.expect(bool(ph), "no \"... synced\" line was logged: the "
                   "capture did not project the scene")
        if not ph:
            ctx.note("sync_ms", None)  # missing, not zero
        for k, v in ph.items():
            ctx.note(k, v)

    return Workload(
        f"render/first-capture/{fx}",
        f"open {fx} in a fresh --headless instance with its renderer up, "
        "then the first screenshot, which projects the scene", "renders",
        body, setup,
        fixture=fx, fresh_instance=True, set=FIXTURES[fx].set,
        estimate_s=60, setup_s=10)


def _passes(fx):
    def setup(ctx):
        path = ctx.working_copy()
        ctx.call("open_project", path=path)
        ctx.call("screenshot", path=os.path.join(ctx.work, "warm.png"))

    def body(ctx):
        n = 30 if ctx.scale == "full" else 3
        ctx.call("frame_stats", reset=True)
        r = ctx.timed("renders", "frame_stats", renders=n)
        gpu = r.get("gpu") or {}
        passes = {f"gpu_{k}": v for k, v in gpu.items()
                  if k.endswith("_ms") and isinstance(v, (int, float))}
        ctx.expect(gpu.get("supported") is True and bool(passes),
                   f"no GPU pass times in frame_stats: {gpu}")
        for k, v in passes.items():
            ctx.note(k, v)

    return Workload(
        f"render/passes/{fx}", f"frame_stats renders on {fx}: the GPU "
        "pass split", "renders", body, setup, fixture=fx,
        set=FIXTURES[fx].set, estimate_s=20, setup_s=10)


def _still(fx):
    def setup(ctx):
        path = ctx.working_copy()
        ctx.call("open_project", path=path)
        r = ctx.call("render_still", path=os.path.join(ctx.work, "warm.png"),
                     width=64, height=64, samples=1)
        if not r.get("ok"):
            raise RuntimeError(f"no path-traced still: {r.get('error')}")

    def body(ctx):
        for label, extra in (("bounces_0", {"bounces": 0}), ("default", {})):
            mark = ctx.log_mark()
            ctx.timed(label, "render_still",
                      path=os.path.join(ctx.work, "still.png"), width=1280,
                      height=720, samples=64, **extra)
            m = re.search(r"Render: still .* trace (\d+)", ctx.log_since(mark))
            ctx.expect(m is not None, "no \"Render: still\" line was logged")
            ctx.note(f"{label}_trace_ms", float(m.group(1)) if m else None)

    return Workload(
        f"render/still/{fx}", f"path-traced stills of {fx}: without bounces "
        "and at the default", "renders", body, setup, fixture=fx,
        set=FIXTURES[fx].set, estimate_s=20, setup_s=10)


# assembly / motion / cam / fem ---------------------------------------------

def _open_copy(ctx):
    ctx.call("open_project", path=ctx.state["copy"])


def _assembly_setup(ctx):
    ctx.working_copy()
    _assembly_reset(ctx)


def _activate_assembly(ctx):
    """Make the project's (first) assembly the active tab."""
    asms = [p for p in ctx.call("list_parts")["parts"]
            if p.get("type") == "assembly"]
    if not ctx.expect(bool(asms), f"{ctx.fixture.name} has no assembly"):
        raise RuntimeError(f"{ctx.fixture.name} has no assembly")
    ctx.call("set_active_part", part=asms[0]["name"])


def _assembly_reset(ctx):
    _open_copy(ctx)
    _activate_assembly(ctx)


def _assembly_body(ctx):
    s = ctx.timed("solve", "solve_assembly")
    ctx.expect(not s.get("errored_mates"),
               f"{s.get('errored_mates')} mate(s) errored")
    # The sweep stops at a deadline (20 s by default) and says what it left
    # unchecked: a slower build would check fewer pairs in about the same
    # time and read as no change. So no deadline here, and a truncated
    # sweep fails the workload.
    r = ctx.timed("interference", "interference", deadline_s=3600.0)
    clashes = r.get("clashes", r.get("pairs", []))
    ctx.note("pairs_checked", r.get("pairs_checked"))
    ctx.expect(not r.get("truncated"),
               f"the sweep was truncated: {r.get('truncation')}")
    ctx.expect(not clashes, f"the sweep found {len(clashes)} clash(es): "
               + ", ".join(str(c.get("a", c)) + "/" + str(c.get("b", ""))
                           for c in clashes[:4]))


def _motion_setup(ctx):
    ctx.working_copy()
    _open_copy(ctx)
    _activate_assembly(ctx)
    studies = ctx.call("list_motion_studies").get("studies", [])
    ctx.expect(bool(studies), "the hinge box has no motion study")
    sid = studies[0].get("id")
    ctx.state["study"] = sid
    saved = ctx.call("run_motion_study", study=sid)
    ctx.state["saved_clean"] = saved.get("clean")
    ctx.expect(saved.get("reused") is True,
               "the saved study's result was not reused, so there is no "
               "saved verdict to hold the run to")


def _motion_body(ctx):
    r = ctx.timed("run", "run_motion_study", study=ctx.state["study"],
                  recompute=True)
    ctx.note("pairs_checked", r.get("pairs_checked"))
    ctx.note("app_seconds", r.get("seconds"))
    ctx.expect(r.get("clean") is True and ctx.state["saved_clean"] is True,
               f"the swing is not clean (run {r.get('clean')}, saved "
               f"{ctx.state['saved_clean']})")


def _cam_setup(ctx):
    ctx.working_copy()
    _open_copy(ctx)


def _cam_body(ctx):
    setups = ctx.call("list_cam_setups").get("setups", [])
    results = {}
    for s in setups:
        sid = s.get("id", s.get("name"))
        results[str(sid)] = ctx.timed(f"setup_{sid}", "cam_toolpath",
                                      setup=sid)
    got = cam_moves(ctx.client, results)
    want = ctx.fixture_meta.get("probes", {}).get("cam_moves")
    ctx.note("moves", sum(sum(m or 0 for m in ms) for ms in got.values()))
    ctx.expect(got == want, f"move counts {got}, the fixture made {want}")


def _fem_setup(ctx):
    ctx.working_copy()
    _open_copy(ctx)
    studies = ctx.call("list_studies").get("studies", [])
    ctx.expect(bool(studies), "the hook has no study")
    sid = studies[0].get("id")
    ctx.state["study"] = sid
    saved = ctx.call("run_study", id=sid)
    ctx.state["saved_fos"] = _fos(saved)
    ctx.expect(saved.get("reused") is True,
               "the saved result was not reused: no saved factor of safety "
               "to hold the run to")


def _fos(r):
    for k in ("min_factor_of_safety", "factor_of_safety", "min_fos", "fos"):
        if isinstance(r.get(k), (int, float)):
            return float(r[k])
    res = r.get("result") or r.get("results") or {}
    if isinstance(res, dict):
        return _fos(res) if res is not r else None
    return None


def _fem_body(ctx):
    r = ctx.timed("solve", "run_study", id=ctx.state["study"], recompute=True)
    fos, saved = _fos(r), ctx.state["saved_fos"]
    ctx.note("factor_of_safety", fos)
    ctx.expect(fos is not None and saved is not None
               and math.isclose(fos, saved, rel_tol=0.01),
               f"factor of safety {fos}, the saved study read {saved}")


# mesh -----------------------------------------------------------------------

# The organic fixtures (tests/mesh_organic.h) as STL, at the sizes the mesh
# budgets are set from (docs/performance/README.md#mesh-workloads): a sculpt
# download (10k, 300k) and a phone scan (2M). Written once by
# build/mesh_fixture_writer into ~/.cache/lobole/bench/meshes/, keyed by the generator's own source, with
# the fixture's known answers beside each as <file>.json.
MESH_SIZES = (10000, 300000, 2000000)
MESH_SRC = [os.path.join(ROOT, "tests", f) for f in
            ("mesh_organic.h", "mesh_organic.cpp", "mesh_fixture_writer.cpp")]
MESH_CACHE = os.path.join(os.environ.get("XDG_CACHE_HOME")
                          or os.path.expanduser("~/.cache"),
                          "lobole", "bench", "meshes")


def mesh_fixture(name, triangles):
    """(path, answers) of the organic fixture `name` at about `triangles`,
    written on first use."""
    h = hashlib.sha256()
    for f in MESH_SRC:
        with open(f, "rb") as fh:
            h.update(fh.read())
    path = os.path.join(MESH_CACHE,
                        f"{name}-{triangles}-{h.hexdigest()[:12]}.stl")
    if not os.path.isfile(path + ".json"):
        os.makedirs(MESH_CACHE, exist_ok=True)
        writer = os.path.join(ROOT, "build", "mesh_fixture_writer")
        subprocess.run([os.path.join(ROOT, "tools", "nix-run"),
                        "ninja -C build mesh_fixture_writer"], cwd=ROOT,
                       check=True, stdout=subprocess.DEVNULL)
        subprocess.run([writer, name, str(triangles), path], check=True)
    with open(path + ".json") as f:
        return path, json.load(f)


def _mesh_import(ctx, name, n):
    path, answers = mesh_fixture(name, n)
    ctx.state["answers"] = answers
    ctx.call("new_project")
    # keep_origin: the answers are in the file's coordinates. Past the facet
    # import's triangle limit it is let through: what it costs is the row.
    return ctx.call("import_step", path=path, keep_origin=True,
                    allow_large_mesh=True)


def _mesh_size_label(n):
    return f"{n // 1000}k" if n < 1000000 else f"{n // 1000000}M"


def _mesh_rows():
    rows = []
    for n in MESH_SIZES:
        label = _mesh_size_label(n)
        heavy = n >= 300000
        # The rows past 10k are mesh bodies (`auto`) and still the slow
        # ones: one repeat after the warm-up.
        reps = 1 if heavy else 3

        def import_body(ctx, n=n):
            path, answers = mesh_fixture("figurine", n)
            r = ctx.timed("import", "import_step", path=path,
                          keep_origin=True, allow_large_mesh=True)
            mesh = r.get("mesh") or {}
            ctx.note("triangles", mesh.get("triangles"))
            ctx.note("expected_s", mesh.get("expected_s"))
            # Recognised (the default preference) or sewn as facets, and why.
            ctx.note("fell_back", (r.get("recognition") or {}).get(
                "fell_back"))
            ctx.expect(_bodies(ctx) == 1,
                       f"the import made {_bodies(ctx)} bodies, not 1")

        rows.append(Workload(
            f"mesh/import/figurine-{label}",
            f"import_step of the {label}-triangle metaball figure (STL)",
            "headless", import_body, _new_project, reset=_new_project,
            repeats=reps, set="mesh", estimate_s=5 if not heavy else 3600,
            setup_s=10))

        def sync_setup(ctx, n=n):
            _mesh_import(ctx, "figurine", n)

        def sync_body(ctx):
            mark = ctx.log_mark()
            ctx.timed("capture", "screenshot",
                      path=os.path.join(ctx.work, "sync.png"))
            ph = sync_phases(ctx.log_since(mark))
            ctx.expect(bool(ph), "no \"... synced\" line was logged: the "
                       "capture did not project the figure")
            for k, v in ph.items():
                ctx.note(k, v)

        rows.append(Workload(
            f"mesh/render-sync/figurine-{label}",
            f"the first screenshot after importing the {label} figure, "
            "which projects it into the renderers (tessellation, outline "
            "adjacency, picker)", "renders", sync_body, sync_setup,
            reset=sync_setup, repeats=reps, set="mesh",
            estimate_s=10 if not heavy else 3600, setup_s=10))

        def mass_setup(ctx, n=n):
            _mesh_import(ctx, "sphere", n)

        def mass_body(ctx):
            r = ctx.timed("mass", "mass_properties")
            a = ctx.state["answers"]
            vol = sum(b.get("volume_mm3", 0.0) for b in r.get("bodies", []))
            ctx.note("volume_mm3", vol)
            ctx.expect(abs(vol - a["volume_mm3"]) <= a["volume_tolerance_mm3"],
                       f"volume {vol} mm3, the sphere's is "
                       f"{a['volume_mm3']} +- {a['volume_tolerance_mm3']}")

        rows.append(Workload(
            f"mesh/mass/sphere-{label}",
            f"mass_properties of the {label}-triangle noisy sphere, held to "
            "its analytic volume", "headless", mass_body, mass_setup,
            repeats=reps, set="mesh", estimate_s=5 if not heavy else 600,
            setup_s=10 if not heavy else 3600))

        def section_setup(ctx, n=n):
            _mesh_import(ctx, "figurine", n)
            ctx.call("screenshot", path=os.path.join(ctx.work, "warm.png"))

        def section_body(ctx):
            ctx.timed("set_section", "set_section", base_plane="xy",
                      offset=50.0)
            ctx.timed("capture", "screenshot",
                      path=os.path.join(ctx.work, "section.png"))
            r = ctx.timed("section", "section", base_plane="xy", offset=50.0)
            ctx.note("area_mm2", r.get("area_mm2"))
            ctx.expect((r.get("area_mm2") or 0) > 0,
                       "the cut through the figure's body has no area")

        def section_reset(ctx):
            ctx.call("set_section", enabled=False)

        rows.append(Workload(
            f"mesh/section/figurine-{label}",
            f"a section through the {label} figure's body: the clip and its "
            "cap drawn, and the section's area", "renders", section_body,
            section_setup, reset=section_reset, repeats=reps, set="mesh",
            estimate_s=10 if not heavy else 1800,
            setup_s=10 if not heavy else 3600))
    return rows


# routes --------------------------------------------------------------------

# Written by tools/route-problem-fixtures.py.
ROUTE_PROBLEMS = os.path.join(ROOT, "tests", "fixtures", "route_problems")
ROUTE_PEGS_S = 2


def _route_solve_body(ctx):
    r = ctx.timed("solve", "solve_route_problem",
                  path=os.path.join(ROUTE_PROBLEMS, "pegs"))
    ctx.note("solve_ms", r["solve_ms"])
    for run in r["routes"]:
        bad = [c["name"] for c in run["checks"] if c["status"] == "fail"]
        ctx.expect(not bad, f"{run['name']} does not hold {bad}")
    digests = [run["digest"] for run in r["routes"]]
    ctx.expect(ctx.state.setdefault("digests", digests) == digests,
               "a repeat solved to another run")


def _route_propose_setup(ctx):
    ctx.state["hose"] = _route_scenes().wall(ctx)[0]


def _route_propose_body(ctx):
    r = ctx.timed("propose", "propose_route",
                  routes=[ctx.state["hose"]])["routes"][0]
    ctx.note("solves", r["solves"])
    ctx.expect(r["status"] == "clear" and len(r["vias_at_mm"]) <= 2,
               f"{r['status']} through {len(r['vias_at_mm'])} vias")
    at = r["vias_at_mm"]
    ctx.expect(ctx.state.setdefault("at", at) == at,
               "a repeat proposed other points")


def _route_scenes():
    spec = importlib.util.spec_from_file_location(
        "route_problem_fixtures",
        os.path.join(HERE, "route-problem-fixtures.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# the table -----------------------------------------------------------------

def _all():
    rows = [_startup(), _first_render("gpu"), _first_render("software")]
    for fx in FIXTURES:
        rows.append(_open_baked(fx))
    # The biggest default assembly once more, on the instance kind an agent
    # gets when it configures nothing.
    rows.append(_open_baked("om615", "lazy"))
    for fx in FIXTURES:
        rows.append(_open_rebuild(fx))
    for fx in FIXTURES:
        rows.append(_open_settled(fx))
    rows.append(Workload(
        "history/om615-head",
        "on the OM615 cylinder head: rollback to the start and back, an "
        "early Extrude's distance edited, undo, redo; every return must "
        "execute nothing",
        "headless", _history_body, _history_setup, fixture="om615",
        estimate_s=200, setup_s=40))
    rows.append(Workload(
        "boolean/plate-holes",
        "one batch: a plate with a 20 x 20 Hole pattern, and a plate of 400 "
        "separate Cylinder cuts (3 x 3 at --scale small)", "headless",
        _plate_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=240, setup_s=0))
    rows.append(Workload(
        "boolean/pegs",
        "separate pegs joined to a plate in one Extrude (n and 2n)",
        "headless", _pegs_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=10, setup_s=0))
    rows.append(Workload(
        "pattern/fins",
        "circular Pattern of an add fin on a hub (n and 2n)",
        "headless", _fins_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=10, setup_s=0))
    rows.append(Workload(
        "pattern/pins",
        "rectangular Pattern of a pin body (n and 2n)",
        "headless", _pins_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=10, setup_s=0))
    rows.append(Workload(
        "boolean/ring",
        "overlapping cylinder segments joined round a ring (n and 2n)",
        "headless", _ring_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=10, setup_s=0))
    rows.append(Workload(
        "boolean/grooves",
        "grooves cut in a bore that carries an unrelated fillet (n and 2n)",
        "headless", _grooves_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=20, setup_s=0))
    rows.append(Workload(
        "blend/outline",
        "Chamfer of every top edge of an n-gon polyline outline (n and 2n)",
        "headless", _outline_body, _new_project, reset=_new_project, repeats=3,
        estimate_s=10, setup_s=0))
    for name, path in STEP_FILES.items():
        rows.append(_step_import(name, path))
        rows.append(_step_export(name, path))
    for fx in RENDER_FIXTURES:
        rows.append(_first_capture(fx))
    for fx in RENDER_FIXTURES:
        rows.append(_passes(fx))
    for fx in RENDER_FIXTURES:
        rows.append(_still(fx))
    rows.append(Workload(
        "assembly/engine", "solve_assembly, then the no-pair interference "
        "sweep, on the engine", "headless", _assembly_body, _assembly_setup,
        reset=_assembly_reset, fixture="engine", estimate_s=20))
    rows.append(Workload(
        "motion/hinge-swing", "run_motion_study (recompute) of the hinge "
        "box's 0-180 degree swing", "headless", _motion_body, _motion_setup,
        fixture="hinge_box", estimate_s=10))
    rows.append(Workload(
        "cam/chess-board", "cam_toolpath of every setup of the chess "
        "board's job", "headless", _cam_body, _cam_setup, fixture="chess",
        estimate_s=40))
    rows.append(Workload(
        "fem/hook", "run_study (recompute) of the hook's study at its saved "
        "mesh", "headless", _fem_body, _fem_setup, fixture="hook",
        estimate_s=150))
    rows.append(Workload(
        "route/pegs", "solve_route_problem: eight hoses steered past pegs "
        "and a ninth that crosses one", "headless", _route_solve_body,
        estimate_s=ROUTE_PEGS_S, setup_s=0))
    rows.append(Workload(
        "route/propose-wall", "propose_route: via points through the one "
        "hole of a wall", "headless", _route_propose_body,
        _route_propose_setup, estimate_s=10, setup_s=1))
    rows += _mesh_rows()
    return rows


_ROWS = _all()


def workloads(which="default"):
    """The rows of a set: default (fixtures of the default set and no
    fixture), big (adds the clock and planetary), mesh (the organic
    meshes, by size), all."""
    if which == "all":
        return list(_ROWS)
    if which == "big":
        return [w for w in _ROWS if w.set in ("default", "big")]
    if which == "mesh":
        return [w for w in _ROWS if w.set == "mesh"]
    return [w for w in _ROWS if w.set == "default"]
