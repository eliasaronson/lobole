#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""`tools/merge_plan.py reuse` in a scratch repository: a worktree's pass on
one tree is reused for main's tree after the pick only where the difference
between the two cannot reach the suite (docs/ui/testing.md#what-a-merge-runs).

Each case stamps a tree, moves "main" by some paths, and checks the verdict
per suite: the same files reuse everything; docs or a test file leave the
headless suite to the subset they reach and reuse the rest; code anywhere
runs the headless and GUI suites whole, and the heavy suites whose ground it
is; another toolchain, a tree the repository lacks, or --release with any
difference reuses nothing; a pass without freed memory filled stands for
no suite that runs designer_tests (a merge fills it).

And `classify` for the area suites (heavy_fem, heavy_photo;
docs/ui/testing.md#the-area-suites): a plain merge runs an area's label
only when a path is in its ground -- its code or its own tests -- never for
code elsewhere or for docs; --full and --release leave it to the whole
headless suite, and run it by its ground when the suite is a subset.

And the GUI categories a plain merge runs (GUI_AREAS): the code a branch
changes picks them, the harness or the runner's own files run the whole
suite, code no category covers runs none; --full is unchanged. Every file
under src/ui and src/core is covered by a row or NO_GUI. A worktree's GUI
pass, whole or cut to categories that hold the merge's, is reused where
main's difference from its tree reaches none of the merge's categories.

And the action matrix's body actions (matrix_body): a plain merge runs them
on the full matrix's ground and nowhere else; --full and --release leave
them to the whole matrix. A pass of them, or of the full sweep, is reused
where main's difference does not reach that ground.
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import merge_plan  # noqa: E402
import suite_stamp  # noqa: E402

FAILS = []


def run(cmd, cwd):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("merge_reuse_selftest: %s failed:\n%s%s"
                 % (" ".join(cmd), r.stdout, r.stderr))
    return r.stdout.strip()


def commit(repo, files):
    for path, text in files.items():
        full = os.path.join(repo, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w") as f:
            f.write(text)
    run(["git", "add", "-A"], repo)
    run(["git", "commit", "-qm", "x", "--allow-empty"], repo)
    return run(["git", "rev-parse", "HEAD^{tree}"], repo)


def build_dir(path, src, build_type="Release"):
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, "CMakeCache.txt"), "w") as f:
        f.write("CMAKE_BUILD_TYPE:STRING=%s\n" % build_type)
        f.write("CMAKE_HOME_DIRECTORY:INTERNAL=%s\n" % src)
    return path


def fill_env(fill):
    """The environment with designer_tests' freed-memory fill on or off."""
    env = {k: v for k, v in os.environ.items()
           if k not in ("LOBOLE_MALLOC_PERTURB", "MALLOC_PERTURB_")}
    if fill:
        env["LOBOLE_MALLOC_PERTURB"] = "1"
    return env


def stamp(build, tree, *key, fill=False):
    subprocess.run([sys.executable, os.path.join(ROOT, "tools",
                                                 "suite_stamp.py"),
                    "write", build, tree] + list(key), check=True,
                   env=fill_env(fill))


def reuse(repo, mode, stamps, build, tree, fill=False, gui=None):
    delta = os.path.join(os.path.dirname(repo), "delta.txt")
    if os.path.exists(delta):
        os.remove(delta)
    r = subprocess.run([sys.executable, os.path.join(ROOT, "tools",
                                                     "merge_plan.py"),
                        "reuse", "--mode", mode, "--stamps", stamps,
                        "--build", build, "--tree", tree, "--delta", delta]
                       + (["--gui-categories", gui] if gui else []),
                       cwd=repo, capture_output=True, text=True,
                       env=fill_env(fill))
    if r.returncode != 0:
        sys.exit("merge_reuse_selftest: reuse failed:\n" + r.stderr)
    out = {}
    for line in r.stdout.splitlines():
        if line.startswith("reuse-"):
            k, v = line[len("reuse-"):].split("=", 1)
            out[k] = v
    paths = open(delta).read().split() if os.path.exists(delta) else None
    return out, paths, r.stdout


def expect(name, got, want, paths=None, want_paths=None, log=""):
    bad = {k: (got.get(k), v) for k, v in want.items() if got.get(k) != v}
    if want_paths is not None and sorted(paths or []) != sorted(want_paths):
        bad["delta"] = (paths, want_paths)
    if bad:
        FAILS.append("%s: %s\n%s" % (name, bad, log))
    else:
        print("ok   %s" % name)


ALL = ("headless", "gui", "generators", "action_matrix", "matrix_body",
       "reader_fuzz_all", "fem_reference", "step_corpus", "heavy_fem",
       "heavy_photo")


def classify_cases():
    def case(name, mode, changed, want, no_skip=False):
        got, why = merge_plan.classify(mode, no_skip, changed)
        expect(name, got, want, log="\n".join(why))

    case("an unrelated code change does not run an area", "fast",
         ["src/remote/RemoteRoute.cpp", "src/core/Feature.cpp"],
         {"headless": "all", "heavy_fem": "no", "heavy_photo": "no"})
    case("the FEM's code runs heavy_fem", "fast",
         ["src/core/fem/FemSolver.cpp"],
         {"headless": "all", "heavy_fem": "yes", "heavy_photo": "no"})
    case("the simulation RPC runs heavy_fem", "fast",
         ["src/remote/RemoteSimulation.cpp"], {"heavy_fem": "yes"})
    case("docs alone run no area", "fast",
         ["docs/simulation/README.md", "docs/interchange/photos.md"],
         {"headless": "subset", "heavy_fem": "no", "heavy_photo": "no"})
    case("an area's own Catch2 file runs it", "fast",
         ["tests/test_fem_calculix.cpp"],
         {"headless": "subset", "heavy_fem": "yes", "heavy_photo": "no"})
    case("an area's own smoke script runs it", "fast",
         ["tests/nonlinear_smoke.py"], {"heavy_fem": "yes"})
    case("another test file runs no area", "fast",
         ["tests/test_sketch.cpp"],
         {"headless": "subset", "heavy_fem": "no", "heavy_photo": "no"})
    case("lobole.photo runs heavy_photo, not heavy_fem", "fast",
         ["python/lobole/photo/hull.py"],
         {"heavy_fem": "no", "heavy_photo": "yes"})
    case("the kernel runs both", "fast", ["shell.nix"],
         {"heavy_fem": "yes", "heavy_photo": "yes"})
    case("--full: the whole headless suite runs them", "full",
         ["src/core/fem/FemSolver.cpp"],
         {"headless": "all", "heavy_fem": "no", "heavy_photo": "no"})
    case("--full with a headless subset: by the ground", "full",
         ["tests/test_fem_calculix.cpp"],
         {"headless": "subset", "heavy_fem": "yes", "heavy_photo": "no"})
    case("--release: the whole headless suite runs them", "release",
         ["guide/a.md"], {"headless": "all", "heavy_fem": "no",
                         "heavy_photo": "no"})
    case("--no-skip runs every area", "fast", ["guide/a.md"],
         {"heavy_fem": "yes", "heavy_photo": "yes"}, no_skip=True)
    case("no changed paths runs every area", "fast", [],
         {"heavy_fem": "yes", "heavy_photo": "yes"})

    # The action matrix's body actions, on the matrix's ground.
    case("the STEP reader runs the STEP corpus", "fast",
         ["src/cad/CADKernel.cpp"], {"step_corpus": "yes"})
    case("the corpus's own rows run it", "fast",
         ["tests/step_corpus/nist-pmi.json"], {"step_corpus": "yes"})
    case("other code does not run the STEP corpus", "full",
         ["src/core/cam/CamSetup.cpp"], {"step_corpus": "no"})
    case("a feature's code runs the body actions", "fast",
         ["src/core/features/PatternFeature.cpp"],
         {"matrix_body": "yes", "action_matrix": "no"})
    case("the RPC layer runs them", "fast", ["src/remote/RemoteModeling.cpp"],
         {"matrix_body": "yes"})
    case("the baseline runs them", "fast",
         ["tests/action_matrix/baseline.json"], {"matrix_body": "yes"})
    case("the matrix's tool runs them", "fast", ["tools/action_matrix.py"],
         {"matrix_body": "yes"})
    case("python/lobole runs them", "fast", ["python/lobole/client.py"],
         {"matrix_body": "yes"})
    case("CAM's code does not", "fast", ["src/core/cam/CamSetup.cpp",
                                         "src/ui/CamPanel.cpp"],
         {"matrix_body": "no"})
    case("the renderers do not", "fast", ["src/render/MeshRenderer.cpp"],
         {"matrix_body": "no"})
    case("docs do not", "fast", ["docs/modeling/README.md"],
         {"matrix_body": "no"})
    case("another test file does not", "fast", ["tests/test_sketch.cpp"],
         {"matrix_body": "no"})
    case("--no-skip runs them", "fast", ["guide/a.md"],
         {"matrix_body": "yes"}, no_skip=True)
    case("no changed paths runs them", "fast", [], {"matrix_body": "yes"})
    case("--full: the whole matrix holds them", "full",
         ["src/core/features/PatternFeature.cpp"],
         {"matrix_body": "no", "action_matrix": "yes"})
    case("--release: the whole matrix holds them", "release", ["guide/a.md"],
         {"matrix_body": "no", "action_matrix": "yes"})

    # The GUI categories of a plain merge.
    features = ",".join(sorted(set(merge_plan.MODELING +
                                   merge_plan.FEATURE_TOOLS)))
    case("a feature's code runs the modeling categories", "fast",
         ["src/core/features/FilletFeature.cpp"],
         {"gui": "categories", "gui_categories": features})
    for path in ("src/core/SweepCrossing.cpp", "src/ui/CreateActions.cpp",
                 "src/ui/FeatureEditor.cpp"):
        case("%s runs the modeling categories" % path, "fast", [path],
             {"gui": "categories", "gui_categories": features})
    case("the FEM runs sim and the creation tools' defaults", "fast",
         ["src/core/fem/Mesher.cpp"],
         {"gui": "categories", "gui_categories": "defaults,sim"})
    case("the study panel runs sim and defaults", "fast",
         ["src/ui/StudyPanel.cpp"],
         {"gui": "categories", "gui_categories": "defaults,sim"})
    case("CAM runs cam", "fast", ["src/core/cam/CamStrategies.cpp",
                                  "src/ui/CamPanel.cpp"],
         {"gui": "categories", "gui_categories": "cam"})
    case("two areas run both", "fast", ["src/core/cam/CamSetup.cpp",
                                        "src/core/fem/Mesher.cpp"],
         {"gui": "categories", "gui_categories": "cam,defaults,sim"})
    case("a sketch runs the sketch categories", "fast",
         ["src/core/sketch/SketchSolver.cpp"],
         {"gui": "categories",
          "gui_categories": ",".join(sorted(set(merge_plan.SKETCH)))})
    case("a drawing runs drawing and defaults", "fast",
         ["src/core/drawing/Views.cpp"],
         {"gui": "categories", "gui_categories": "defaults,drawing"})
    case("a route runs routes and defaults", "fast",
         ["src/core/Route.cpp"],
         {"gui": "categories", "gui_categories": "assembly,defaults,routes"})
    case("a GUI test file runs the categories it registers", "fast",
         ["src/app/guitests/GuiTestsSimulation.cpp"],
         {"gui": "categories"})
    got, _ = merge_plan.classify(
        "fast", False, ["src/app/guitests/GuiTestsSimulation.cpp"])
    expect("... sim among them", {"sim": "sim" in
                                   got["gui_categories"].split(",")},
           {"sim": True})
    case("the harness runs the whole suite", "fast",
         ["src/app/guitests/GuiTestsCommon.cpp"], {"gui": "yes"})
    case("the runner runs the whole suite", "fast",
         ["tools/gui_shard.py"], {"gui": "yes"})
    case("code no category covers runs none", "fast",
         ["src/remote/RemoteRoute.cpp", "src/ui/AppState.h"], {"gui": "no"})
    case("docs run no GUI", "fast", ["docs/ui/testing.md"], {"gui": "no"})
    case("--no-skip runs the whole suite", "fast", ["guide/a.md"],
         {"gui": "yes"}, no_skip=True)
    case("--full runs the whole suite for any code", "full",
         ["src/core/fem/Mesher.cpp"], {"gui": "yes", "gui_categories": ""})
    case("--release runs it whatever changed", "release", ["guide/a.md"],
         {"gui": "yes"})
    missing = merge_plan.gui_coverage()
    expect("every file under src/ui and src/core reaches a GUI row",
           {"missing": missing}, {"missing": []})
    guitests = os.path.join(ROOT, "src", "app", "guitests")
    registered = {c for f in os.listdir(guitests) if f.endswith(".cpp")
                  for c in merge_plan.gui_file_categories(
                      "src/app/guitests/" + f)}
    stray = [c for _, _, cats in merge_plan.GUI_AREAS for c in cats
             if c != "*" and c not in registered]
    expect("every category a row names is one a GUI test registers",
           {"stray": sorted(set(stray))}, {"stray": []})
    expect("an area with creation tools reaches `defaults`",
           {"short": merge_plan.defaults_gaps()}, {"short": []})
    expect("... and a row without it is caught",
           {"caught": bool(merge_plan.defaults_gaps(
               [(n, g, [c for c in cats if c != "defaults"])
                for n, g, cats in merge_plan.GUI_AREAS]))},
           {"caught": True})


def main():
    classify_cases()
    with tempfile.TemporaryDirectory() as tmp:
        repo = os.path.join(tmp, "repo")
        os.makedirs(repo)
        run(["git", "init", "-q", "-b", "main"], repo)
        run(["git", "config", "user.email", "t@t"], repo)
        run(["git", "config", "user.name", "t"], repo)
        base = {"src/core/Feature.cpp": "1", "guide/a.md": "a",
                "tests/test_sketch.cpp": "1", "python/lobole/x.py": "1",
                "src/core/io/Serialize.cpp": "1"}
        s = commit(repo, base)
        wt = build_dir(os.path.join(tmp, "wt-build"), repo)
        main = build_dir(os.path.join(tmp, "main-build"), repo)
        for key in (merge_plan.FAST_LANE, ["-L", "heavy_fem"],
                    ["-L", "heavy_photo"], ["gui-suite"],
                    ["-C", "generators", "-L", "generators"],
                    ["-C", "action_matrix", "-L", "action_matrix"],
                    ["-C", "action_matrix", "-L", "body_actions"],
                    ["-C", "reader_fuzz", "-L", "reader_fuzz_all"],
                    ["-C", "fem_reference", "-L", "fem_reference"],
                    ["-C", "step_corpus", "-L", "step_corpus"]):
            stamp(wt, s, *key)

        got, _, log = reuse(repo, "fast", wt, main, s)
        expect("the same tree reuses every suite", got,
               {k: "yes" for k in ALL}, log=log)

        t = commit(repo, {"guide/a.md": "b"})
        got, paths, log = reuse(repo, "fast", wt, main, t)
        expect("docs since: the headless subset they reach, the rest reused",
               got, dict({k: "yes" for k in ALL}, headless="subset"),
               paths, ["guide/a.md"], log)

        t = commit(repo, {"tests/test_sketch.cpp": "2"})
        got, paths, log = reuse(repo, "fast", wt, main, t)
        expect("a test file since: its cases, not the suite", got,
               dict({k: "yes" for k in ALL}, headless="subset"), paths,
               ["guide/a.md", "tests/test_sketch.cpp"], log)

        t = commit(repo, {"python/lobole/x.py": "2"})
        got, paths, log = reuse(repo, "fast", wt, main, t)
        expect("python since: the python tests, and the generators run",
               got, {"headless": "subset", "gui": "yes",
                     "generators": "no", "action_matrix": "no",
                     "matrix_body": "no", "reader_fuzz_all": "yes", "fem_reference": "yes",
                     "heavy_fem": "yes", "heavy_photo": "yes"},
               log=log)

        t = commit(repo, {"src/core/Feature.cpp": "2"})
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("code since: headless and GUI whole; heavy by their ground",
               got, {"headless": "no", "gui": "no", "generators": "no",
                     "action_matrix": "no", "matrix_body": "no",
                     "reader_fuzz_all": "yes",
                     "fem_reference": "yes", "heavy_fem": "yes",
                     "heavy_photo": "yes"}, log=log)

        t = commit(repo, {"src/core/io/Serialize.cpp": "2"})
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("the readers since: the reader fuzz runs", got,
               {"reader_fuzz_all": "no", "fem_reference": "yes",
                "heavy_fem": "yes"}, log=log)

        t = commit(repo, {"src/cad/CADKernel.cpp": "2"})
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("the STEP reader since: the STEP corpus runs", got,
               {"step_corpus": "no", "fem_reference": "yes"}, log=log)

        t = commit(repo, {"src/core/fem/FemSolver.cpp": "2"})
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("the FEM since: heavy_fem runs, heavy_photo is reused", got,
               {"fem_reference": "no", "heavy_fem": "no",
                "heavy_photo": "yes"}, log=log)

        t = commit(repo, {"python/lobole/photo/hull.py": "2"})
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("lobole.photo since: heavy_photo runs", got,
               {"heavy_photo": "no"}, log=log)

        # Undone on main: the bytes the suite saw are back.
        for gone_path in ("src/cad/CADKernel.cpp",
                          "src/core/fem/FemSolver.cpp",
                          "python/lobole/photo/hull.py"):
            run(["git", "rm", "-q", gone_path], repo)
        t = commit(repo, base)
        got, _, log = reuse(repo, "fast", wt, main, t)
        expect("a tree with the stamped tree's files reuses everything", got,
               {k: "yes" for k in ALL}, log=log)

        t2 = commit(repo, {"guide/a.md": "c"})
        got, _, log = reuse(repo, "release", wt, main, t2)
        expect("--release: any difference runs every suite", got,
               {k: "no" for k in ALL}, log=log)
        got, _, log = reuse(repo, "release", wt, main, s)
        expect("--release: the same tree is still reused", got,
               {"gui": "yes", "generators": "yes"}, log=log)

        other = build_dir(os.path.join(tmp, "other-build"), repo, "Debug")
        got, _, log = reuse(repo, "fast", wt, other, s)
        expect("another toolchain reuses nothing", got,
               {k: "no" for k in ALL}, log=log)

        gone = "0123456789abcdef0123456789abcdef01234567"
        wt2 = build_dir(os.path.join(tmp, "wt2-build"), repo)
        stamp(wt2, gone, "gui-suite")
        got, _, log = reuse(repo, "fast", wt2, main, s)
        expect("a stamped tree the repository lacks reuses nothing", got,
               {k: "no" for k in ALL}, log=log)

        # The fast lane is the headless suite less `slow`: a pass of the
        # whole headless suite covers a plain merge, not the reverse.
        wt3 = build_dir(os.path.join(tmp, "wt3-build"), repo)
        stamp(wt3, s, "-LE", "gui")
        got, _, log = reuse(repo, "fast", wt3, main, s)
        expect("the whole headless suite stands for the fast lane", got,
               {"headless": "yes", "heavy_fem": "yes", "heavy_photo": "yes"},
               log=log)
        # The fast lane before the areas left it held them.
        wt4 = build_dir(os.path.join(tmp, "wt4-build"), repo)
        stamp(wt4, s, "-LE", "gui|slow")
        got, _, log = reuse(repo, "fast", wt4, main, s)
        expect("the lane less `slow` alone stands for the lane and areas",
               got, {"headless": "yes", "heavy_fem": "yes",
                     "heavy_photo": "yes"}, log=log)
        # A fast-lane pass holds no area.
        wt5 = build_dir(os.path.join(tmp, "wt5-build"), repo)
        stamp(wt5, s, *merge_plan.FAST_LANE)
        got, _, log = reuse(repo, "fast", wt5, main, s)
        expect("the fast lane does not stand for an area", got,
               {"headless": "yes", "heavy_fem": "no", "heavy_photo": "no"},
               log=log)
        got, _, log = reuse(repo, "full", wt, main, s)
        expect("the fast lane does not stand for the headless suite", got,
               {"headless": "no", "gui": "yes"}, log=log)

        # A merge fills freed memory in designer_tests: an unfilled pass
        # stands only for the suites that do not run it, and the reason
        # says how to make one that does.
        got, _, log = reuse(repo, "fast", wt, main, s, fill=True)
        expect("an unfilled pass stands only for suites without the C++ "
               "cases", got,
               {"headless": "no", "reader_fuzz_all": "no", "heavy_fem": "no",
                "heavy_photo": "no", "gui": "yes", "generators": "yes",
                "action_matrix": "yes", "matrix_body": "yes",
                "fem_reference": "yes"}, log=log)
        if "LOBOLE_MALLOC_PERTURB=1" not in log:
            FAILS.append("an unfilled pass: the reason does not say how to "
                         "fill\n" + log)
        wt6 = build_dir(os.path.join(tmp, "wt6-build"), repo)
        stamp(wt6, s, *merge_plan.FAST_LANE, fill=True)
        got, _, log = reuse(repo, "fast", wt6, main, s, fill=True)
        expect("a filled pass stands for a filled merge", got,
               {"headless": "yes"}, log=log)
        got, _, log = reuse(repo, "fast", wt6, main, s)
        expect("a filled pass does not stand for an unfilled run", got,
               {"headless": "no"}, log=log)

        # A plain merge's GUI run, cut to categories: a whole-suite pass
        # stands for it, and so does a category pass holding its
        # categories; main's difference counts only where it reaches them.
        wt7 = build_dir(os.path.join(tmp, "wt7-build"), repo)
        stamp(wt7, s, "gui-suite", "--categories", "cam,sim")
        got, _, log = reuse(repo, "fast", wt7, main, s, gui="sim")
        expect("a category pass holding the merge's stands for it", got,
               {"gui": "yes"}, log=log)
        got, _, log = reuse(repo, "fast", wt7, main, s, gui="sim,drawing")
        expect("a category pass missing one of them does not", got,
               {"gui": "no"}, log=log)
        got, _, log = reuse(repo, "full", wt7, main, s)
        expect("a category pass is not the suite for --full", got,
               {"gui": "no"}, log=log)
        t = commit(repo, {"src/core/cam/CamSetup.cpp": "1"})
        got, _, log = reuse(repo, "fast", wt7, main, t, gui="sim")
        expect("CAM since: a sim run is reused", got, {"gui": "yes"},
               log=log)
        got, _, log = reuse(repo, "fast", wt, main, t, gui="cam")
        expect("CAM since: a cam run is not, even from the whole suite",
               got, {"gui": "no"}, log=log)
        got, _, log = reuse(repo, "fast", wt, main, t, gui="sim")
        expect("the whole suite's pass stands for a sim run", got,
               {"gui": "yes"}, log=log)
        t = commit(repo, {"src/app/guitests/GuiTestsCommon.cpp": "1"})
        got, _, log = reuse(repo, "fast", wt, main, t, gui="sim")
        expect("the harness since: no category is reused", got,
               {"gui": "no"}, log=log)

        # The body actions: the full sweep's pass holds them, and a pass of
        # either is reused where main's difference misses the matrix's
        # ground (CAM), not where it reaches it.
        wt8 = build_dir(os.path.join(tmp, "wt8-build"), repo)
        stamp(wt8, s, "-C", "action_matrix", "-L", "action_matrix")
        got, _, log = reuse(repo, "fast", wt8, main, s)
        expect("the full sweep's pass stands for the body actions", got,
               {"matrix_body": "yes"}, log=log)
        wt9 = build_dir(os.path.join(tmp, "wt9-build"), repo)
        stamp(wt9, t, "-C", "action_matrix", "-L", "body_actions")
        t = commit(repo, {"src/core/cam/CamStrategies.cpp": "1"})
        got, _, log = reuse(repo, "fast", wt9, main, t)
        expect("CAM since: the body actions' pass is reused", got,
               {"matrix_body": "yes", "action_matrix": "no"}, log=log)
        t = commit(repo, {"src/core/features/PatternFeature.cpp": "1"})
        got, _, log = reuse(repo, "fast", wt9, main, t)
        expect("a feature since: the body actions run", got,
               {"matrix_body": "no"}, log=log)

        # The loader agrees with the stamp the writer made.
        assert suite_stamp.load(wt3, ["-LE", "gui"])["tree"] == s

    for f in FAILS:
        print("FAIL " + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
