#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What a lobole.stages stage is keyed on, without the app
(docs/scripting/sdk.md#what-a-stage-is-keyed-on).

- A module's key ignores its docstrings and comments, and the body of a
  function that did not run; a module-level value, a decorator or a
  default argument, and the body of one that ran, move it.
- `load_json` keys a stage on the values it read: an edit elsewhere in
  the file leaves it fresh; iteration reads the key set; comparing,
  copying, pickling or changing a dict reads it whole; a raw open keys
  the whole file.
- A code memo hands the stage the keys it took: an edit to a function the
  memo ran reruns the stage that read it, one to a function nothing ran
  does not.
- A project a stage wrote and a project the next one opened are keyed on
  their content: damaged after the run, the stage that wrote it reruns and
  so does the one that read it, rather than being reused.

Usage: stages_keys_test.py   (no app; app=False script stages)
"""
import copy
import json
import os
import pickle
import re
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "python"))
from lobole import stages


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def write(p: Path, text: str) -> None:
    p.write_text(textwrap.dedent(text))


# --- the syntax-tree key --------------------------------------------------
def test_py_key(tmp: Path) -> None:
    m = tmp / "keymod.py"
    base = '''\
        """Module doc."""
        K = 1  # a comment


        def used(x=2):
            """Doc."""
            return x + K


        def unused():
            return 3


        class C:
            """Class doc."""
            def m(self):
                return 4
        '''
    write(m, base)
    ran = {"used", "C.m"}
    k0 = stages._py_key(m, ran)
    expect(k0.startswith("py:"), k0)
    expect(stages._py_key(m, None).startswith("pyall:"), "pyall")

    def key_after(old, new, which=ran):
        write(m, base.replace(old, new))
        try:
            return stages._py_key(m, which)
        finally:
            write(m, base)

    expect(key_after('"""Module doc."""', '"""Edited."""') == k0,
           "a module docstring moved the key")
    expect(key_after('"""Doc."""', '"""Edited doc."""') == k0,
           "a function docstring moved the key")
    expect(key_after("# a comment", "# another") == k0,
           "a comment moved the key")
    expect(key_after("return 3", "return 33") == k0,
           "the body of a function that did not run moved the key")
    expect(key_after("return x + K", "return x - K") != k0,
           "the body of a function that ran did not move the key")
    expect(key_after("return 4", "return 44") != k0,
           "a method that ran did not move the key")
    expect(key_after("K = 1", "K = 2") != k0,
           "a module-level value did not move the key")
    expect(key_after("def unused():", "def unused(y=1):") != k0,
           "a signature (it runs where the def does) did not move the key")
    expect(key_after("return 3", "return 33", None)
           != stages._py_key(m, None),
           "pyall: every body counts")

    # a docstring read as data (`used.__doc__` anywhere in the stage's
    # modules) is keyed like code
    reader = tmp / "reader.py"
    write(reader, """\
        import keymod
        HOW = keymod.used.__doc__
        """)
    names = stages._doc_reads([m, reader])
    expect(names == {"used"}, f"doc reads {names}")
    k1 = stages._py_keys({m: ran, reader: set()})[m]
    write(m, base.replace('"""Doc."""', '"""Edited doc."""'))
    expect(stages._py_keys({m: ran, reader: set()})[m] != k1,
           "a docstring read as data did not move the key")
    expect(stages._py_key(m, ran) == k0, "unread docstrings moved it")
    write(m, base)
    reader.unlink()


def test_constants(tmp: Path) -> None:
    """A module-level constant is keyed where something keyed reads it."""
    c = tmp / "consts.py"
    u = tmp / "user.py"
    cbase = '''\
        import math
        A = 1.0
        B = A * 2           # read by A's reader through B
        C = 3.0             # read only by a function that does not run
        D = math.pi         # read by another module through the alias
        E = 5.0             # read through `from consts import E`
        F = len([1, 2])
        G = compute()       # a call: it stays in the module's own key


        def compute():
            return 7


        def runs():
            return B


        def idle():
            return C
        '''
    ubase = '''\
        import consts as K
        from consts import E


        def go():
            return K.D + E
        '''
    write(c, cbase)
    write(u, ubase)
    mods = {c: {"runs"}, u: {"go"}}
    k0 = stages._py_keys(mods)

    def moved(old, new, which=c, ran=None):
        f = c if which == "c" else u
        text = cbase if which == "c" else ubase
        write(f, text.replace(old, new, 1))
        try:
            return stages._py_keys(ran or mods) != k0
        finally:
            write(f, text)

    expect(moved("A = 1.0", "A = 1.5", "c"), "a constant read through "
           "another one did not move the key")
    expect(not moved("C = 3.0", "C = 4.0", "c"),
           "a constant only an idle function reads moved the key")
    expect(moved("C = 3.0", "C = 4.0", "c", {c: {"runs", "idle"},
                                             u: {"go"}}),
           "a constant a function that ran reads did not move the key")
    expect(moved("D = math.pi", "D = math.e", "c"),
           "a constant read through an alias did not move the key")
    expect(moved("E = 5.0", "E = 6.0", "c"),
           "a constant read through `from m import` did not move the key")
    expect(not moved("F = len([1, 2])", "F = len([1, 2, 3])", "c"),
           "an unread constant moved the key")
    expect(moved("G = compute()", "G = compute() + 1", "c"),
           "a module-level call is not in the module's key")
    expect(not moved("A = 1.0", "A = 1.0\n        UNUSED = 2", "c"),
           "a constant added that nothing reads moved the key")
    # the module used as a value: everything of it may be read
    write(u, ubase.replace("return K.D + E", "return getattr(K, 'F')"))
    try:
        k1 = stages._py_keys(mods)
        write(c, cbase.replace("F = len([1, 2])", "F = len([1, 2, 3])"))
        expect(stages._py_keys(mods) != k1,
               "a module passed as a value kept a constant out")
    finally:
        write(c, cbase)
        write(u, ubase)
    # `from m import *`: everything of it may be read
    write(u, ubase.replace("from consts import E", "from consts import *"))
    try:
        k1 = stages._py_keys(mods)
        write(c, cbase.replace("F = len([1, 2])", "F = len([1, 2, 3])"))
        expect(stages._py_keys(mods) != k1,
               "a star import kept a constant out")
    finally:
        write(c, cbase)
        write(u, ubase)
    # rebound elsewhere (a `global` in a function): in the skeleton
    write(c, cbase + "\n\ndef setc():\n    global C\n    C = 9\n")
    try:
        k1 = stages._py_keys(mods)
        write(c, (cbase + "\n\ndef setc():\n    global C\n    C = 9\n"
                  ).replace("C = 3.0", "C = 4.0"))
        expect(stages._py_keys(mods) != k1,
               "a constant a function rebinds was left out")
    finally:
        write(c, cbase)


# --- what ran -------------------------------------------------------------
def test_ran(tmp: Path) -> None:
    m = tmp / "ranmod.py"
    write(m, '''\
        def a():
            return b()


        def b():
            return 1


        def c():
            return 2


        class D:
            def m(self):
                return 5
        ''')
    sys.path.insert(0, str(tmp))
    import ranmod
    rec = stages._ran_start()
    try:
        ranmod.a()
        ranmod.D().m()
    finally:
        stages._ran_stop(rec)
    expect(rec.blind is None, f"blind: {rec.blind}")
    got = rec.ran.get(str(m), set()) | rec.ran.get(str(m.resolve()), set())
    expect({"a", "b", "D.m"} <= got and "c" not in got, f"ran {got}")
    # a second recorder sees what the first one disabled
    rec2 = stages._ran_start()
    try:
        ranmod.a()
    finally:
        stages._ran_stop(rec2)
    got2 = rec2.ran.get(str(m), set()) | rec2.ran.get(str(m.resolve()), set())
    expect({"a", "b"} <= got2, f"second recorder saw {got2}")
    # a fork blinds it: its modules are then keyed whole
    rec3 = stages._ran_start()
    try:
        pid = os.fork()
        if pid == 0:
            os._exit(0)
        os.waitpid(pid, 0)
    finally:
        stages._ran_stop(rec3)
    expect(rec3.blind == "a fork", f"fork: {rec3.blind}")


# --- load_json ------------------------------------------------------------
def test_load_json(tmp: Path) -> None:
    data = {"a": {"x": [1, 2], "y": 3.5}, "b": {"z": {"w": 1}},
            "c": "text", "d": {"p": 1, "q": 2}}
    jp = tmp / "data.json"
    jp.write_text(json.dumps(data))

    def run(fn):
        tracer = stages._TraceState()
        stages._ACTIVE_TRACERS.append(tracer)
        try:
            d = stages.load_json(jp)
            fn(d)
        finally:
            stages._ACTIVE_TRACERS.pop()
        return tracer.json_reads.get(jp.resolve(), {})

    def moved(entries, change):
        new = copy.deepcopy(data)
        change(new)
        jp.write_text(json.dumps(new))
        try:
            key = stages._JSON_KEY + stages._sha256_text(
                stages._canonical_json(dict(sorted(entries.items()))))
            cur, which = stages._current_key(jp, key, entries)
            return cur != key, which
        finally:
            jp.write_text(json.dumps(data))

    reads = run(lambda d: d["a"]["y"])
    expect(moved(reads, lambda n: n["b"]["z"].update(w=2))[0] is False,
           "an unread value moved a value read")
    expect(moved(reads, lambda n: n["a"].update(x=[9]))[0] is False,
           "a sibling moved a value read")
    got = moved(reads, lambda n: n["a"].update(y=4.0))
    expect(got == (True, "a.y"), f"the value read did not move it: {got}")

    reads = run(lambda d: list(d["d"]))
    expect(moved(reads, lambda n: n["d"].update(p=7))[0] is False,
           "iteration read a value")
    expect(moved(reads, lambda n: n["d"].update(r=7))[0] is True,
           "a key added did not move an iteration")

    for name, fn in (("==", lambda d: d["b"] == {}),
                     ("deepcopy", lambda d: copy.deepcopy(d["b"])),
                     ("pickle", lambda d: pickle.dumps(d["b"])),
                     ("json.dumps", lambda d: json.dumps(d["b"])),
                     ("dict()", lambda d: dict(d["b"])["z"]["w"]),
                     ("**", lambda d: {**d["b"]}["z"]["w"]),
                     ("mutation", lambda d: d["b"].update(n=1))):
        reads = run(fn)
        expect(moved(reads, lambda n: n["b"]["z"].update(w=5))[0] is True,
               f"{name} did not read the whole subtree")
        expect(moved(reads, lambda n: n.update(c="other"))[0] is False,
               f"{name} read more than its subtree")

    # the value it hands out behaves as the plain one
    tracer = stages._TraceState()
    stages._ACTIVE_TRACERS.append(tracer)
    try:
        d = stages.load_json(jp)
        expect(isinstance(d, dict) and d == data, "not the plain value")
        expect(json.loads(json.dumps(d)) == data, "json round trip")
        expect(type(pickle.loads(pickle.dumps(d))) is dict, "pickles plain")
        expect(type(copy.deepcopy(d)) is dict, "deep-copies plain")
        expect(sorted(d) == sorted(data) and len(d) == 4, "keys")
        expect(d.get("nope", 7) == 7 and "a" in d, "get/in")
    finally:
        stages._ACTIVE_TRACERS.pop()
    # outside a stage it is json.load
    expect(type(stages.load_json(jp)) is dict, "outside a stage")


# --- a pipeline of app=False stages ----------------------------------------
PIPE = '''\
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lobole.stages import Pipeline

p = Pipeline("keys", out=str(Path(__file__).resolve().parent / "out"))
p.stage("a", script="stage_a.py", app=False)
p.stage("b", script="stage_b.py", after=("a",), app=False)
p.stage("c", script="stage_c.py", app=False)
if __name__ == "__main__":
    sys.exit(p.main())
'''

HELPER = '''\
"""Helper doc."""
import json
from lobole import stages


def read_value():
    return HP()["front"]["x"]


def HP():
    return stages.load_json(__file__.replace("helper.py", "hp.json"))


def designed():
    return {"g": read_value() * 2}


def not_called():
    return 0
'''

STAGE_A = '''\
import os
import helper
from lobole import client, stages

st = stages.current()
st.data["v"] = st.code_memo("designed", helper.designed)["g"]
side = os.path.join(str(st.out), "side.txt")
for hook in list(client._REQUEST_HOOKS):
    hook("save_project", {"path": side})
with open(side, "w") as fh:
    fh.write("good %s\\n" % st.data["v"])
'''

STAGE_B = '''\
import os
from lobole import client, stages

st = stages.current()
side = os.path.join(str(st.out), "side.txt")
for hook in list(client._REQUEST_HOOKS):
    hook("open_project", {"path": side})
st.data["read"] = open(side).read()
'''


STAGE_C = '''\
import os
from lobole import stages

st = stages.current()
if os.path.exists(os.path.join(os.path.dirname(__file__), "fail_c")):
    raise SystemExit("c fails")
st.data["c"] = 1
'''


def test_pipeline(tmp: Path) -> None:
    d = tmp / "pipe"
    d.mkdir()
    (d / "build.py").write_text(PIPE)
    (d / "helper.py").write_text(HELPER)
    (d / "stage_a.py").write_text(STAGE_A)
    (d / "stage_b.py").write_text(STAGE_B)
    (d / "stage_c.py").write_text(STAGE_C)
    hp = {"front": {"x": 1.5}, "rear": {"x": 2.0}}
    (d / "hp.json").write_text(json.dumps(hp))
    env = dict(os.environ)
    env["PYTHONPATH"] = (str(HERE.parent / "python") + os.pathsep
                         + env.get("PYTHONPATH", ""))
    env.pop("LOBOLE_SCRATCH", None)

    def cli(*args):
        r = subprocess.run([sys.executable, str(d / "build.py"), *args],
                           check=False,
                           cwd=str(d), env=env, capture_output=True,
                           text=True, timeout=120)
        return r.returncode, r.stdout + r.stderr

    def dry():
        rc, out = cli("--dry-run")
        expect(rc == 0, out)
        return {ln.split(":")[0].strip(): ln.split(":", 1)[1].strip()
                for ln in out.splitlines() if ln.startswith("  ")}

    rc, out = cli()
    expect(rc == 0, f"first run failed:\n{out}")
    rec = json.loads((d / "out" / "a.json").read_text())
    mods = rec["inputs"]["modules"]
    expect(mods.get("helper.py", "").startswith("py:"), f"helper: {mods}")
    expect(mods.get("hp.json", "").startswith("json:"), f"hp: {mods}")
    expect("side.txt" in rec["outputs"]["files"], f"outputs {rec['outputs']}")
    expect([m["how"] for m in rec["memos"]] == ["computed"],
           f"the memo was not kept: {rec['memos']}\n{out}")
    recb = json.loads((d / "out" / "b.json").read_text())
    expect("side.txt" in recb["inputs"]["files"], f"b inputs {recb['inputs']}")
    expect(all(v == "fresh" for v in dry().values()), f"not fresh: {dry()}")

    def edited(path, old, new):
        p = d / path
        text = p.read_text()
        p.write_text(text.replace(old, new, 1))
        try:
            return dry()
        finally:
            p.write_text(text)

    s = edited("helper.py", '"""Helper doc."""', '"""Edited doc."""')
    expect(s["a"] == "fresh", f"a docstring reran a: {s}")
    s = edited("helper.py", "return 0", "return 1")
    expect(s["a"] == "fresh", f"a function nothing ran reran a: {s}")
    s = edited("helper.py", "* 2}", "* 3}")
    expect(s["a"].startswith("stale") and "helper.py" in s["a"],
           f"the memo's function edited did not rerun a: {s}")
    s = edited("hp.json", '"rear": {"x": 2.0}', '"rear": {"x": 2.5}')
    expect(s["a"] == "fresh", f"a value nothing read reran a: {s}")
    s = edited("hp.json", '"front": {"x": 1.5}', '"front": {"x": 1.25}')
    expect(s["a"].startswith("stale") and "front.x" in s["a"],
           f"the value read did not rerun a: {s}")

    # the side output damaged after the run: a reruns (its output moved),
    # b reruns (what it read is not there); run, and b reads the good one
    side = d / "out" / "side.txt"
    side.write_text("damaged\n")
    s = dry()
    expect(s["a"].startswith("stale") and "output:side.txt" in s["a"], s)
    expect(s["b"].startswith("stale") and "file:side.txt" in s["b"], s)
    rc, out = cli("--only", "b")
    expect(rc == 0, out)
    expect("damaged" in json.loads(
        (d / "out" / "b.json").read_text())["data"]["read"], "b read it")
    rc, out = cli()
    expect(rc == 0, out)
    expect("== a (" in out and "== b (" in out,
           f"a damaged output was reused:\n{out}")
    recb = json.loads((d / "out" / "b.json").read_text())
    expect(recb["data"]["read"].startswith("good"),
           f"b still read the damaged file: {recb['data']}")
    expect(all(v == "fresh" for v in dry().values()), f"not fresh: {dry()}")

    # a stage that failed last time runs first among what can run
    (d / "fail_c").write_text("")
    rc, out = cli("--force", "c")
    expect(rc != 0 and "== c: built, standing=failed" in out, out)
    (d / "fail_c").unlink()
    (d / "helper.py").write_text(HELPER.replace("* 2}", "* 4}"))
    rc, out = cli()
    expect(rc == 0, out)
    heads = [m.group(1) for m in re.finditer(r"^== (\S+) \(", out, re.MULTILINE)]
    expect(heads[:2] == ["c", "a"], f"the failed stage did not go first: "
           f"{heads}\n{out}")


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="stages-keys-") as t:
        tmp = Path(t)
        for name, fn in (("py_key", test_py_key),
                         ("constants", test_constants), ("ran", test_ran),
                         ("load_json", test_load_json),
                         ("pipeline", test_pipeline)):
            sub = tmp / name
            sub.mkdir()
            fn(sub)
            print(f"ok {name}", flush=True)
    print("stages_keys_test: all passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
