#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What a merge has to run, from the paths it changes.

  merge_plan.py classify --mode M [--no-skip] CHANGED
      prints the decision, one `key=value` line per suite at the end
  merge_plan.py select --build BUILD CHANGED OUT
      writes the headless tests a subset plan runs, one exact name a line
      (ctest --tests-from-file), and prints how many and why
  merge_plan.py reuse --mode M --stamps WT_BUILD --build BUILD --tree TREE
                      --delta OUT [--gui-categories A,B]
      which of the worktree's passing suites (WT_BUILD/suite-stamps) stand
      for TREE, main's tree after the pick; one `reuse-SUITE=` line each:
      `yes` (reuse it), `subset` (the headless tests OUT's paths reach, OUT
      being the difference between the stamped tree and TREE) or `no`;
      with --gui-categories, the GUI suite's verdict is for a run cut to
      those categories (a plain merge's)

CHANGED is a file of repo-relative paths, one a line. M is `fast` (a plain
merge: tools/test-fast.sh, the area suites whose ground the merge touches,
the GUI categories its code reaches, GUI_AREAS, and the action matrix's body
actions when it touches the matrix's ground), `full` (the headless suite and the GUI suite, and the heavy
suites whose ground the merge touches) or `release` (every suite, whatever
changed). --no-skip runs the mode's every suite, whatever changed.

The map is CONSERVATIVE: a path it does not know is `code`, and code runs
everything the mode runs. It narrows only where the skipped tests cannot
observe the change (docs/ui/testing.md#what-a-merge-runs):

  docs      docs/**, *.md     the [docs] and other convention cases, the
                              format gates, and the tests that read a page
                              as input (DOC_READERS). Nothing else does.
  tests     a test source     the cases that file declares (Catch2's own
                              listing says which file each case is in), a
                              smoke script's own ctest entries; a helper
                              no test names directly is all of them
  python    python/lobole/**  every python test (they all drive the app
                              through it), and the heavy suites
  tools     tools/**          the tests that name the tool; the GUI suite
                              when it is the GUI runner's; code when the
                              build reads it (tools/icons)
  code      anything else     everything the mode runs

The heavy suites in a `full` merge, each run only when a path is in its
ground (and always by `release`):

  generators       code and python/lobole/** and generators/** (a big
                   generator drives nearly every subsystem, CAM, drawings
                   and studies included); not a GUI test's own source
  action_matrix    code outside CAM, FEM, drawings, the renderers and the
                   GUI tests (it sends modeling actions to a headless
                   app), python/lobole/**, its corpus (tests/action_matrix,
                   tests/golden, generators/**), tools/action_matrix.py
  reader_fuzz_all  the readers and serializers (src/core/io/**), the
                   goldens and reader cases, the mutators (tests/mutate),
                   tests/test_reader_fuzz.cpp, tools/reader-fuzz.py, and
                   the kernel (shell.nix, nix/**)
  fem_reference    the FEM code (src/core/fem/**, src/femgpu/**), the
                   material library (src/cad/CADMaterials*), the mesher's
                   kernel (shell.nix, nix/**), the cases
                   (tests/fem_reference/**), tools/fem_reference.py, the
                   simulation RPC (src/remote/RemoteSimulation*) and the
                   page it writes; only its own ground, as reader_fuzz_all

The STEP corpus (step_corpus): NIST's files read, graded and sent round
through `export_step` (`-C step_corpus`, under a minute at four workers), in
every mode, when a path is in its ground: the STEP reader and writer
(src/cad/CADKernel*, the integrator that measures them, the Import feature,
src/ui/StepExport*), the kernel and its patches (shell.nix, nix/**), its
tool, manifests and rows; and always by --release.

The matrix's body actions (matrix_body): a plain merge runs the action
matrix's mirror, linear and circular pattern and split on every design
(`-C action_matrix -L body_actions`, about 70 s at four workers) when a
path is in the full matrix's ground above, judged against the baseline's
rows for those actions. A mirror regression on ghost bodies landed through
a plain merge that ran no part of the matrix. --full and --release run the
whole matrix on that ground instead, which holds them.

The area suites: the few tests of half a minute or more that would set the
fast lane's floor carry a label `heavy_<area>` where they are written (a
Catch2 tag, `LABELS` in tests/CMakeLists.txt). tools/test-fast.sh leaves
them out; the whole headless suite (`-LE gui`) runs them, so `--full` and
`--release` need nothing more when it runs whole. Otherwise -- a plain
merge, or a headless suite narrowed to a subset -- an area's label runs
when a path is in its ground, and only then: code elsewhere (a routing RPC)
does not run it, and the next whole headless suite does
(docs/ui/testing.md#the-area-suites). A ground is its listed paths plus
the area's own tests: a test file under tests/ that carries the tag, a
smoke script registered with the label.

  heavy_fem        the FEM code (src/core/fem/**: the studies, the mesher,
                   CalculiX's deck), src/femgpu/**, the material library,
                   the mesher's integrator (src/cad/Integrate*), the child
                   process ccx runs in, the simulation RPC, the kernel and
                   Netgen (shell.nix, nix/**), the tests' helpers and the
                   client they drive the app through (not rpc.py: its
                   simulation rows are the simulation RPC's)
  heavy_photo      lobole.photo (python/lobole/photo/**, the package's
                   __init__) and OpenCV's and numpy's version (shell.nix,
                   nix/**); it never drives the app, so no code reaches it

The GUI suite: `--full` and `--release` run it whole when code (or the
runner) changed. A plain merge runs the GUI CATEGORIES its code reaches
(`gui=categories`, `gui_categories=a,b`): each row of GUI_AREAS is an area
of src/ and the categories whose tests drive it, a GUI test file runs the
categories it registers, and the harness every test runs in (`*`), the
runner's own files, --no-skip or no changed paths run the whole suite. The
runner cuts its shards to them (gui-tests-xvfb.sh --categories). Two GUI
failures landed through plain merges that ran none.
"""

import fnmatch
import json
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# The tools that run the suites. Running the suites a merge runs exercises
# them; the GUI runner's own need the GUI suite.
GUI_RUNNER = {"gui-tests-xvfb.sh", "gui_shard.py", "gui_shard_record.py",
              "xvfb-exec.sh", "xvfb-run-path"}

DOC_NAMED_TESTS = ["format_version_gate", "generator_table_gate",
                   "The version history covers every kVersion"]
# The pages a test reads as input, beyond the conventions' scan of all of
# them. Pages are cited in test comments everywhere; a citation is not a
# read, so this is a list, not a grep.
DOC_READERS = {"docs/modeling/reference-parts.md": ["reference_parts"]}

MATRIX_NOT = ["src/core/cam/*", "src/core/fem/*", "src/femgpu/*",
              "src/core/drawing/*", "src/render/*", "src/shaders/*",
              "src/app/guitests/*", "src/remote/RemoteCam*",
              "src/remote/RemoteDrawing*", "src/ui/Cam*", "src/ui/Drawing*"]
MATRIX_ALSO = ["python/lobole/*", "tests/action_matrix*", "tests/golden/*",
               "generators/*", "tools/action_matrix.py",
               "tests/action_matrix_smoke.py"]
READER_GROUND = ["src/core/io/*", "tests/golden/*", "tests/reader_cases/*",
                 "tests/mutate/*", "tests/test_reader_fuzz.cpp",
                 "tests/test_reader_cases.cpp", "tools/reader-fuzz.py",
                 "shell.nix", "nix/*"]
FEM_REFERENCE_GROUND = ["src/core/fem/*", "src/femgpu/*", "src/cad/CADMaterials*",
                        "shell.nix", "nix/*", "tests/fem_reference/*",
                        "tools/fem_reference.py",
                        "src/remote/RemoteSimulation*",
                        "docs/simulation/reference-cases.md"]
STEP_CORPUS_GROUND = ["src/cad/CADKernel*", "src/cad/XcafDocument*",
                      "src/cad/Occ*", "src/cad/Integrate*",
                      "src/core/features/ImportFeature*",
                      "src/core/io/ImportCheck*", "src/ui/StepExport*",
                      "shell.nix", "nix/*", "tools/step-bakeoff.py",
                      "tools/step-bakeoff-manifests/*", "tests/step_corpus/*"]
# The area suites (see the docstring): label -> the paths that can change
# their verdict, beside the area's own test sources (area_sources).
AREAS = {
    "heavy_fem": ["src/core/fem/*", "src/femgpu/*", "src/cad/CADMaterials*",
                  "src/cad/Integrate*", "src/common/ChildProcess*",
                  "src/remote/RemoteSimulation*", "shell.nix", "nix/*",
                  "tests/study_fixtures.h", "tests/topo_testmesh.h",
                  "tests/smoke_app.py", "tests/smoke_shapes.py",
                  "python/lobole/client.py", "python/lobole/contracts.py",
                  "python/lobole/errors.py"],
    "heavy_photo": ["python/lobole/photo/*", "python/lobole/__init__.py",
                    "shell.nix", "nix/*"],
}
# The GUI categories a plain merge runs (docs/ui/testing.md#what-a-merge-runs):
# a code path runs the categories of every row it matches, through the GUI
# runner's --categories (the shards of tools/gui_shard.py, cut to those
# categories). `*` is the whole suite: the harness every GUI test runs in.
# A GUI test's own file runs the categories it registers (gui_file_categories),
# read from it. A code path no row matches runs no GUI category in a plain
# merge; --full runs the whole suite. An area with a creation tool runs
# `defaults` too, the tests of its defaults (defaults_gaps() checks it from
# the GUI tests). gui_coverage() (merge_reuse_selftest)
# requires every file under src/ui and src/core to match a row or NO_GUI, so
# a new area cannot land unmapped.
MODELING = ["defaults", "defaults_scale", "curves", "document", "properties",
            "pattern", "direct"]
FEATURE_TOOLS = ["fillet", "chamfer", "hole", "thread", "shell", "draft",
                 "rib", "revolve", "loft", "sweep", "primitive", "preview",
                 "tree", "datum", "refine", "cradle", "snap_hook",
                 "cam_profile", "split", "slots", "modeling", "handles"]
SKETCH = ["sketch", "dims", "drag", "region", "trim", "mirror", "infer",
          "constraints", "dimension", "split", "pick"]
ASSEMBLY = ["assembly", "parts", "joint", "isolation", "flexible", "configs"]
PROJECT = ["tabs", "history", "disk", "conflicts", "file", "autosave",
           "crash", "templates", "parity", "derived", "requirements",
           "unsaved"]
VIEWPORT = ["viewport", "view", "camera", "pick", "select", "selection",
            "section", "handles", "render", "measure"]
SHELL = ["app", "toolbar", "keys", "palette", "shortcuts", "help", "settings",
         "tabs", "prompt", "frametime"]
GUI_AREAS = [
    ("the GUI test harness", ["src/app/GuiTests.*",
                              "src/app/guitests/GuiTestsCommon*",
                              "deps/imgui_test_engine*"], ["*"]),
    ("features", ["src/core/features/*", "src/core/SweepCrossing*",
                  "src/core/Feature.*", "src/core/HelicalSweep*",
                  "src/core/BentPath*", "src/core/Primitives*",
                  "src/core/HeavyBuild*", "src/core/BlendFit*",
                  "src/core/blend/*",
                  "src/core/SizeFit*",
                  "src/core/PlanarCorners*",
                  "src/core/FeatureTrial*",
                  "src/core/BodyMode*", "src/core/Opening*",
                  "src/core/tube/*", "src/core/InputHash*",
                  "src/cad/*", "src/ui/CreateActions*",
                  "src/ui/FeatureEditor*", "src/ui/PreviewFeature*",
                  "src/ui/PreviewHandles*", "src/ui/PrimitiveTool*",
                  "src/ui/FeatureTreePanel*", "src/ui/FeatureBuildJob*",
                  "src/ui/Opening*", "src/ui/ViewportHandle*",
                  "src/ui/BodyAppearance*"], MODELING + FEATURE_TOOLS),
    ("the document", ["src/core/Document.*", "src/core/InstanceIds.h",
                      "src/core/Command.*",
                      "src/core/Element*", "src/core/Pick*",
                      "src/core/Receipt*",
                      "src/core/Conventions*", "src/core/ModelSpace*",
                      "src/ui/Undo*"],
     MODELING + ["history", "selection", "tree"]),
    ("worm gears", ["src/core/WormGear*", "src/core/features/Worm*"],
     ["worm"]),
    ("sheet metal", ["src/core/SheetMetal*", "src/core/sheet/*",
                     "src/core/features/SheetMetal*", "src/ui/SheetMetal*"],
     ["sheetmetal"]),
    ("direct edits", ["src/core/DirectEdit*"], ["direct"]),
    ("templates", ["src/core/Template*", "src/ui/Template*"], ["templates"]),
    ("derived parts", ["src/core/features/Derived*", "src/core/PartSource*",
                       "src/ui/DerivedActions*", "src/ui/PartSources*",
                       "src/ui/SourcePanel*"], ["derived"]),
    ("expressions and variables", [
        "src/core/Expression*", "src/core/ExprValue*", "src/core/Literals*",
        "src/core/LookupTable*", "src/core/Units*", "src/core/Angles*",
        "src/core/AssemblyExprs*", "src/core/SolvedSketches*",
        "src/ui/Variable*", "src/ui/Literal*",
        "src/ui/Expr*", "src/ui/LengthText*", "src/ui/TablesPanel*"],
     ["variables", "properties", "document"]),
    ("configurations", ["src/core/Configuration*",
                        "src/ui/ConfigurationsPanel*"],
     ["configs", "variables"]),
    ("sketches", ["src/core/sketch/*", "src/ui/Sketch*",
                  "src/ui/SectionToSketch*"], SKETCH),
    ("assemblies", ["src/core/Assembly*", "src/core/Occurrence*",
                    "src/core/Mate*", "src/core/PatternMate*",
                    "src/core/ContactFollower*", "src/core/FollowerCheck*",
                    "src/core/CollisionCache*", "src/core/Attachment*",
                    "src/core/DatumFrame*", "src/core/FrameMath*",
                    "src/core/AxisRef*", "src/core/Handedness*",
                    "src/core/GeneratedComponent*", "src/core/parts/*",
                    "src/core/catalog/*", "src/ui/Assembly*",
                    "src/ui/Mate*", "src/ui/JointTool*",
                    "src/ui/OccurrencePanel*", "src/ui/Bom*",
                    "src/ui/Bearing*", "src/ui/Fastener*",
                    "src/ui/RetainingRing*", "src/ui/Spherical*",
                    "src/ui/HoseClamp*", "src/ui/PatternMate*",
                    "src/ui/Reaction*", "src/ui/Placement*",
                    "src/ui/GizmoInput*", "src/ui/Catalog*",
                    "src/ui/Flexible*", "src/ui/BoltLoads*",
                    "src/ui/AttachTool*"],
     ASSEMBLY + ["pattern", "defaults"]),
    ("motion", ["src/core/Motion*", "src/core/SequenceTimeline*",
                "src/core/MotionClearance*", "src/ui/Motion*",
                "src/ui/SequencePlayback*", "src/ui/DisplayPose*",
                "src/ui/Shutter.*"],
     ["assembly", "capture"]),
    ("routes", ["src/core/Route*", "src/ui/Route*", "src/ui/HarnessDrawing*",
                "src/core/Spring*", "src/ui/Spring*"],
     ["routes", "assembly", "defaults"]),
    ("tolerances and printing", [
        "src/core/Tolerance*", "src/core/Fit*", "src/core/ThreadStandards*",
        "src/core/GeometricTolerance*", "src/core/Rng.h",
        "src/core/Print*", "src/ui/Tolerance*", "src/ui/FitTool*",
        "src/ui/Print*", "src/ui/MachineActions*"],
     ["tolerance", "fit", "thread"]),
    ("measure", ["src/core/Measure*", "src/core/MassProps*",
                 "src/core/MassBasis*", "src/core/PartMeasures*",
                 "src/core/MeshMeasure*", "src/core/FaceLine*",
                 "src/ui/Measure*"],
     ["measure", "section"]),
    ("requirements", ["src/core/Requirements*", "src/core/DesignSweep*",
                      "src/core/Optimize*", "src/ui/Requirements*",
                      "src/ui/DesignSweep*"], ["requirements"]),
    ("drawings", ["src/core/drawing/*", "src/ui/Drawing*"],
     ["drawing", "defaults"]),
    ("simulation", ["src/core/fem/*", "src/femgpu/*", "src/ui/Study*",
                    "src/ui/Sim*", "src/ui/TopoJob*"], ["sim", "defaults"]),
    ("CAM", ["src/core/cam/*", "src/core/CamProfileMath*", "src/ui/Cam*"],
     ["cam"]),
    ("imports, scans and meshes", [
        "src/core/Import*", "src/core/ScanCompare*", "src/core/MeshFit*",
        "src/core/MeshOperand*", "src/core/MeshCollide*", "src/core/mesh/*",
        "src/core/LightRig*", "src/ui/Import*", "src/ui/OpenJob*",
        "src/ui/StepExport*", "src/ui/StlExport*", "src/ui/ThreeMfExport*",
        "src/ui/MeshReport*",
        "src/ui/AlignTool*", "src/ui/ScanCompareTool*",
        "src/ui/ScanRelations*"],
     ["import", "interchange", "align", "scan_compare", "fit", "section"]),
    ("the project and its files", [
        "src/core/io/*", "src/ui/ProjectActions*", "src/ui/DocumentSlots*",
        "src/ui/ProjectImport*", "src/ui/ProjectRead*",
        "src/core/DocumentRefs*",
        "src/ui/DiskPoller*", "src/ui/HistoryPanel*", "src/ui/ConflictsPanel*",
        "src/ui/FileDialogs*", "src/ui/SyncJob*", "src/ui/ListSelection*",
        "src/ui/UnsavedPrompt*"],
     PROJECT),
    ("background jobs", ["src/ui/BackgroundJob*", "src/ui/JobActions*",
                         "src/ui/BodyMeasures*"],
     ["frametime", "file", "disk", "cradle", "align", "import"]),
    ("the viewport", ["src/ui/ViewActions*", "src/ui/ViewportInput*",
                      "src/ui/SelectionPipeline*", "src/ui/RayMath*",
                      "src/ui/DragMath*", "src/ui/SceneOverlays*",
                      "src/ui/Overlays*", "src/ui/RendererSync*",
                      "src/ui/TessellationCache*", "src/render/*",
                      "src/shaders/*", "src/app/GpuOwners*",
                      "src/app/FrameReuse*", "src/app/FramePacer*"],
     VIEWPORT + ["app", "ask", "settings", "capture", "frametime"]),
    ("the app's shell", ["src/app/main.cpp", "src/app/StartupReport*",
                         "src/app/CrashHandler*", "src/ui/UI.*",
                         "src/ui/Widgets*", "src/ui/Theme*",
                         "src/ui/Toolbar*", "src/ui/MainMenuBar*",
                         "src/ui/Commands*", "src/ui/CommandPalette*",
                         "src/ui/DockLayout*", "src/ui/PanelLayout*",
                         "src/ui/PanelTitles*", "src/ui/FloatingWindow*",
                         "src/ui/Icons*", "src/ui/TextFit*",
                         "src/ui/SettingsWindow*", "src/ui/PerfHud*",
                         "src/core/io/Keymap*", "src/core/io/Settings*",
                         "src/core/io/CrashReports*"], SHELL + ["crash"]),
    ("the terminal", ["src/ui/TerminalPanel*", "src/ui/AskReference*",
                      "src/common/PtySession*",
                      "src/common/TerminalScreen*"], ["terminal", "ask"]),
    ("the remote's GUI actions", ["src/remote/RemoteUiActions*"],
     ["parity"]),
]
# Under src/ui and src/core, what no GUI category is for: no GUI test can
# tell a change to it (a header of plain data, the shared action helpers,
# whose behaviour is in the file that calls them). AppState.h is here
# because it is a struct of fields every file reads: it changes about once
# a day, and the behaviour of a field is in the .cpp that uses it, which
# brings its own categories.
NO_GUI = ["src/ui/AppState.h", "src/ui/AppActionsInternal.h",
          "src/ui/BackgroundJob.h", "src/core/Parallel.h",
          "src/core/ElementMap.h"]
GENERATORS_NOT = ["src/app/guitests/*"]
GENERATORS_ALSO = ["python/lobole/*", "generators/*", "tests/generator_runs.py",
                   "tools/generator_tests.py"]


def match(path, patterns):
    return any(fnmatch.fnmatch(path, p) for p in patterns)


_AREA_SOURCES = {}


def area_sources(label):
    """The test sources under tests/ that hold a test labelled LABEL: a
    Catch2 file naming the tag `[LABEL]`, a script whose ctest entry
    tests/CMakeLists.txt gives the label. Read from this checkout, so a
    test labelled where it is written is in its area's ground without a
    list here."""
    if label in _AREA_SOURCES:
        return _AREA_SOURCES[label]
    tests_dir = os.path.join(ROOT, "tests")
    found = set()
    for f in sorted(os.listdir(tests_dir)):
        if f.endswith(".cpp"):
            try:
                with open(os.path.join(tests_dir, f), errors="replace") as fh:
                    if "[%s]" % label in fh.read():
                        found.add("tests/" + f)
            except OSError:
                pass
    try:
        with open(os.path.join(tests_dir, "CMakeLists.txt")) as fh:
            cmake = fh.read()
    except OSError:
        cmake = ""
    scripts = {}
    for m in re.finditer(r"add_test\(NAME (\S+)(.*?)\)\n", cmake, re.S):
        sm = re.search(r"\$\{CMAKE_CURRENT_SOURCE_DIR\}/(\w+\.py)", m.group(2))
        if sm:
            scripts[m.group(1)] = "tests/" + sm.group(1)
    for m in re.finditer(r"set_tests_properties\((\S+) PROPERTIES(.*?)\)",
                         cmake, re.S):
        if re.search(r"LABELS\s+\"?[^\n]*\b%s\b" % re.escape(label),
                     m.group(2)) and m.group(1) in scripts:
            found.add(scripts[m.group(1)])
    _AREA_SOURCES[label] = sorted(found)
    return _AREA_SOURCES[label]


_GUI_FILE_CATEGORIES = {}


def gui_file_categories(path):
    """The categories a GUI test file registers (IM_REGISTER_TEST), read
    from this checkout; a file that registers none is a helper of them all
    (`*`)."""
    if path not in _GUI_FILE_CATEGORIES:
        try:
            with open(os.path.join(ROOT, path), errors="replace") as fh:
                text = fh.read()
        except OSError:
            text = ""
        cats = sorted(set(re.findall(
            r'IM_REGISTER_TEST\(\s*\w+\s*,\s*"([^"]+)"', text)))
        _GUI_FILE_CATEGORIES[path] = cats or ["*"]
    return _GUI_FILE_CATEGORIES[path]


def defaults_gaps(areas=None):
    """The GUI test files whose `defaults` tests (a creation tool placing
    with derived defaults or refusing, docs/ui/tool-sessions.md
    #defaults-and-refusals) a change to their area would not run: for each
    file registering one, the row of AREAS (GUI_AREAS) covering most of
    its other tests must name `defaults` too. Read from the tests, so a
    new area's first creation tool cannot land outside the merge's run."""
    areas = GUI_AREAS if areas is None else areas
    guitests = os.path.join(ROOT, "src", "app", "guitests")
    out = []
    for f in sorted(os.listdir(guitests)):
        if not f.endswith(".cpp"):
            continue
        with open(os.path.join(guitests, f), errors="replace") as fh:
            cats = re.findall(r'IM_REGISTER_TEST\(\s*\w+\s*,\s*"([^"]+)"',
                              fh.read())
        if "defaults" not in cats:
            continue
        others = [c for c in cats if c != "defaults"]
        best = max(areas, key=lambda row: sum(c in row[2] for c in others))
        if "defaults" not in best[2]:
            out.append(f"{f}: its area `{best[0]}` does not run defaults")
    return out


def gui_categories(changed):
    """The GUI categories CHANGED reaches in a plain merge: {category:
    [(area, path), ...]}, `*` for the whole suite."""
    got = {}
    for p in changed:
        if kind(p) != "code":
            continue
        rows = []
        if fnmatch.fnmatch(p, "src/app/guitests/*.cpp") or fnmatch.fnmatch(
                p, "src/app/guitests/*.h"):
            rows.append(("its own tests", gui_file_categories(p)))
        for name, ground, cats in GUI_AREAS:
            if match(p, ground):
                rows.append((name, cats))
        for name, cats in rows:
            for c in cats:
                got.setdefault(c, []).append((name, p))
    return got


def gui_times(path=None):
    """Recorded seconds per GUI test (tools/gui-test-times.txt)."""
    times = {}
    try:
        with open(path or os.path.join(ROOT, "tools", "gui-test-times.txt")) as f:
            for line in f:
                secs, _, name = line.rstrip("\n").partition("\t")
                try:
                    times[name] = float(secs)
                except ValueError:
                    continue
    except OSError:
        pass
    return times


def gui_estimate(categories):
    """The recorded serial seconds of CATEGORIES' tests, and how many."""
    times = gui_times()
    hit = [t for c in categories for n, t in times.items()
           if n.partition("/")[0] == c]
    return sum(hit), len(hit)


def gui_coverage(root=ROOT):
    """The files under src/ui and src/core that no GUI row and no NO_GUI
    entry covers."""
    out = []
    for top in ("src/ui", "src/core"):
        for d, _, files in os.walk(os.path.join(root, top)):
            for f in files:
                p = os.path.relpath(os.path.join(d, f), root)
                if match(p, NO_GUI):
                    continue
                if not any(match(p, g) for _, g, _ in GUI_AREAS):
                    out.append(p)
    return sorted(out)


def area_hits(label, changed):
    """The changed paths in LABEL's ground."""
    own = set(area_sources(label))
    return [p for p in changed if p in own or match(p, AREAS[label])]


def kind(path):
    if path.startswith("docs/") or path.endswith(".md"):
        return "docs"
    if path.startswith("python/lobole/"):
        return "python"
    if path.startswith("tools/"):
        # The build reads these (the icon font); a test cannot see the
        # rest except by naming them.
        if path.startswith("tools/icons/"):
            return "code"
        return "tools"
    if path.startswith("tests/"):
        if path == "tests/CMakeLists.txt" or not re.search(
                r"\.(cpp|py)$", path) or "/" in path[len("tests/"):]:
            return "code"  # registration, data, goldens, helpers in a dir
        return "tests"
    return "code"


def read_changed(path):
    with open(path) as f:
        return [ln.strip() for ln in f if ln.strip()]


def classify(mode, no_skip, changed):
    kinds = {}
    for p in changed:
        kinds.setdefault(kind(p), []).append(p)
    out = {}
    why = []
    code = no_skip or "code" in kinds or mode == "release"
    narrow = not code and bool(kinds)
    if not changed:
        why.append("no changed paths: runs what the mode runs")
        code = True
        narrow = False
    for k in ("docs", "tests", "python", "tools", "code"):
        if k in kinds:
            ps = kinds[k]
            more = " ..." if len(ps) > 4 else ""
            why.append("%-7s %d: %s%s" % (k, len(ps), " ".join(ps[:4]), more))
    if mode == "release":
        why.append("--release: every suite, whatever changed")
    elif no_skip:
        why.append("--no-skip: every suite the mode runs")

    docs_only = set(kinds) == {"docs"} and not code
    out["build"] = "if-stale" if docs_only else "yes"
    if code:
        out["headless"] = "all"
    elif narrow:
        out["headless"] = "subset"
    else:
        out["headless"] = "all"

    gui_runner = any(os.path.basename(p) in GUI_RUNNER
                     for p in kinds.get("tools", []))
    out["gui_categories"] = ""
    if mode != "fast":
        out["gui"] = "yes" if (code or gui_runner) else "no"
    elif no_skip:
        out["gui"] = "yes"
        why.append("gui     whole: --no-skip")
    elif not changed:
        out["gui"] = "yes"
        why.append("gui     whole: no changed paths to judge by")
    elif gui_runner:
        out["gui"] = "yes"
        why.append("gui     whole: the GUI runner's own files changed")
    else:
        # A plain merge runs the GUI categories its code reaches
        # (GUI_AREAS), not the suite: two GUI failures landed through plain
        # merges that ran none.
        cats = gui_categories(changed)
        if "*" in cats:
            out["gui"] = "yes"
            why.append("gui     whole: %s (%s)" % (
                cats["*"][0][1], cats["*"][0][0]))
        elif cats:
            out["gui"] = "categories"
            out["gui_categories"] = ",".join(sorted(cats))
            secs, n = gui_estimate(cats)
            why.append("gui     %d categor%s, %d test(s) recorded at %.0f s "
                       "serial: %s" % (len(cats), "y" if len(cats) == 1
                                       else "ies", n, secs,
                                       " ".join(sorted(cats))))
            by_area = {}
            for c, hits in cats.items():
                for area, p in hits:
                    by_area.setdefault(area, [set(), set()])
                    by_area[area][0].add(c)
                    by_area[area][1].add(p)
            for area, (cs, ps) in sorted(by_area.items()):
                ps = sorted(ps)
                why.append("gui       %s, from %s%s: %s" % (
                    area, " ".join(ps[:2]), " ..." if len(ps) > 2 else "",
                    " ".join(sorted(cs))))
        else:
            out["gui"] = "no"
            if code:
                why.append("gui     none: no GUI category covers the code "
                           "changed (--full runs the suite)")

    def ground_hits(ground, exclude=()):
        return [p for p in changed
                if (kind(p) == "code" and not match(p, exclude)) or
                match(p, ground)]

    def touches(hit):
        return "touches its ground: " + " ".join(hit[:3]) + (
            " ..." if len(hit) > 3 else "")

    def heavy(name, ground, exclude=()):
        if mode == "release":
            return "yes", "--release"
        if mode != "full":
            return "no", "not a --full merge"
        if no_skip:
            return "yes", "--no-skip"
        hit = ground_hits(ground, exclude)
        if not changed:
            return "yes", "no changed paths to judge by"
        if hit:
            return "yes", touches(hit)
        return "no", "nothing it covers changed"

    for name, ground, exclude in (
            ("generators", GENERATORS_ALSO, GENERATORS_NOT),
            ("action_matrix", MATRIX_ALSO, MATRIX_NOT),
            ("reader_fuzz_all", READER_GROUND, None),
            ("fem_reference", FEM_REFERENCE_GROUND, None)):
        if name in ("reader_fuzz_all", "fem_reference"):
            # Only its own ground: a code change elsewhere is what the
            # sample in the headless suite is for.
            v, r = heavy(name, ground, exclude=["*"])
        else:
            v, r = heavy(name, ground, exclude)
        out[name] = v
        why.append("%-15s %-3s %s" % (name, v, r))

    # The matrix's body actions: a plain merge's share of the matrix, on
    # the full matrix's ground (which --full and --release run whole).
    if mode != "fast":
        v, r = "no", ("the full action matrix holds them"
                      if out["action_matrix"] == "yes" else
                      "nothing the action matrix covers changed")
    elif no_skip:
        v, r = "yes", "--no-skip"
    elif not changed:
        v, r = "yes", "no changed paths to judge by"
    else:
        hit = ground_hits(MATRIX_ALSO, MATRIX_NOT)
        v, r = ("yes", touches(hit)) if hit else (
            "no", "nothing the action matrix covers changed")
    out["matrix_body"] = v
    why.append("%-15s %-3s %s%s" % (
        "matrix_body", v, r, "; the mirror, the patterns and the split on "
        "every design, against the baseline" if v == "yes" else ""))

    # The STEP corpus: cheap enough for any merge that touches its ground.
    if mode == "release":
        v, r = "yes", "--release"
    elif no_skip:
        v, r = "yes", "--no-skip"
    elif not changed:
        v, r = "yes", "no changed paths to judge by"
    else:
        hit = [p for p in changed if match(p, STEP_CORPUS_GROUND)]
        v, r = ("yes", touches(hit)) if hit else (
            "no", "nothing it covers changed")
    out["step_corpus"] = v
    why.append("%-15s %-3s %s" % ("step_corpus", v, r))

    for label in AREAS:
        if mode != "fast" and out["headless"] == "all":
            v, r = "no", "the whole headless suite runs it"
        elif no_skip:
            v, r = "yes", "--no-skip"
        elif not changed:
            v, r = "yes", "no changed paths to judge by"
        else:
            hit = area_hits(label, changed)
            if hit:
                v, r = "yes", "touches its ground: " + " ".join(hit[:3]) + (
                    " ..." if len(hit) > 3 else "")
            else:
                v, r = "no", "nothing in its area changed"
        out[label] = v
        why.append("%-15s %-3s %s" % (label, v, r))
    if out["headless"] == "subset":
        why.append("headless        subset: only what the changed paths "
                   "can reach (tools/merge_plan.py select)")
    elif docs_only:
        pass
    return out, why


def ctest_tests(build):
    r = subprocess.run(["ctest", "-N", "--show-only=json-v1"], cwd=build,
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("merge_plan: ctest -N failed in %s: %s" % (build, r.stderr))
    tests = []
    for t in json.loads(r.stdout)["tests"]:
        props = {p["name"]: p["value"] for p in t.get("properties", [])}
        tests.append({"name": t["name"], "command": t.get("command", []),
                      "labels": props.get("LABELS", [])})
    return tests


def catch_files(build):
    """Catch2 case name -> the source file it is declared in."""
    exe = os.path.join(build, "tests", "designer_tests")
    if not os.path.exists(exe):
        return None
    r = subprocess.run([exe, "--list-tests", "--reporter", "json",
                        "--verbosity", "high"], capture_output=True,
                       text=True, cwd=os.path.dirname(exe))
    try:
        listing = json.loads(r.stdout)["listings"]["tests"]
    except (ValueError, KeyError):
        return None
    out = {}
    for t in listing:
        loc = t.get("source-location", {}).get("filename", "")
        # __FILE__ as the compiler was given it: relative to the build
        # directory (the launcher's CCACHE_BASEDIR makes paths relative).
        out[t["name"]] = os.path.normpath(os.path.join(build, loc))
    return out


def mentions(name, files):
    """The test sources under tests/ that name `name` (a tool, a page)."""
    hits = []
    for f in files:
        try:
            with open(f, errors="replace") as fh:
                if name in fh.read():
                    hits.append(f)
        except OSError:
            continue
    return hits


def select(build, changed, out_path):
    tests = ctest_tests(build)
    names = set()
    why = []
    tests_dir = os.path.join(ROOT, "tests")
    py_sources = [os.path.join(tests_dir, f) for f in os.listdir(tests_dir)
                  if f.endswith(".py")]
    cmake = os.path.join(tests_dir, "CMakeLists.txt")
    tools_dir = os.path.join(ROOT, "tools")
    selftests = [os.path.join(tools_dir, f) for f in os.listdir(tools_dir)
                 if "selftest" in f and f.endswith(".py")]

    def by_script(script):
        return [t["name"] for t in tests
                if any(os.path.normpath(c) == os.path.normpath(script)
                       for c in t["command"])]

    def named_in_cmake(text):
        """ctest tests whose add_test block in tests/CMakeLists.txt names
        `text` (a tool passed as the command, a page given as input)."""
        found = []
        src = open(cmake).read()
        for m in re.finditer(r"add_test\(NAME (\S+)(.*?)\)\n", src, re.S):
            if text in m.group(2):
                found.append(m.group(1))
        return found

    every_python = [t["name"] for t in tests
                    if any(c.endswith(".py") for c in t["command"])]

    def by_scripts(paths):
        """Their ctest entries; a script with none is a helper the others
        import (smoke_app.py), so every python test."""
        got = []
        for f in paths:
            own = by_script(f)
            got += own if own else every_python
        return got
    files = None
    for p in changed:
        k = kind(p)
        full = os.path.join(ROOT, p)
        base = os.path.basename(p)
        if k == "docs":
            got = [t["name"] for t in tests if "convention" in t["labels"]]
            got += [n for n in DOC_NAMED_TESTS
                    if any(t["name"] == n for t in tests)]
            got += [n for n in DOC_READERS.get(p, [])
                    if any(t["name"] == n for t in tests)]
            names.update(got)
            why.append("%s: %d (conventions, format gates, its readers)"
                       % (p, len(got)))
        elif k == "tests" and p.endswith(".py"):
            got = by_script(full)
            if not got:
                # A helper the scripts import (smoke_app.py, host_load.py).
                got = every_python
                why.append("%s: a helper, so every python test (%d)"
                           % (p, len(got)))
            else:
                why.append("%s: its own %d" % (p, len(got)))
            names.update(got)
        elif k == "tests":
            if files is None:
                files = catch_files(build)
            if files is None:
                return None, why + ["%s: no Catch2 listing; run all" % p]
            got = [n for n, f in files.items()
                   if os.path.normpath(f) == os.path.normpath(full)]
            ctest_names = {t["name"] for t in tests}
            got = [n for n in got if n in ctest_names]
            if not got:
                return None, why + [
                    "%s: declares no case ctest runs (a helper); run all" % p]
            names.update(got)
            why.append("%s: its %d case(s)" % (p, len(got)))
        elif k == "python":
            names.update(every_python)
            why.append("%s: every python test (%d)" % (p, len(every_python)))
        elif k == "tools":
            stem = os.path.splitext(base)[0]
            got = by_scripts(set(mentions(base, py_sources) + (
                mentions(stem, py_sources) if len(stem) > 5 else [])))
            got += named_in_cmake(base)
            # A tool's selftest is a tools/ script of its own; only its
            # registered entries, never every python test.
            for f in selftests:
                if f != full and (mentions(base, [f]) or (
                        len(stem) > 5 and mentions(stem, [f]))):
                    got += by_script(f)
            got = sorted(set(got))
            names.update(got)
            why.append("%s: %d test(s) name it" % (p, len(got)))
        else:
            return None, why + ["%s: code; run all" % p]
    # The conventions always: they scan the tree for what a change forgot.
    names.update(t["name"] for t in tests if "convention" in t["labels"])
    # An area's tests are its own suite's, run when its ground is touched
    # (classify); a changed test file of theirs is in that ground.
    area = {t["name"] for t in tests if any(lb in AREAS for lb in t["labels"])}
    if names & area:
        why.append("%d test(s) of an area suite left to it (%s)" % (
            len(names & area), ", ".join(sorted(AREAS))))
        names -= area
    with open(out_path, "w") as f:
        for n in sorted(names):
            f.write(n + "\n")
    return len(names), why


# The stamp keys (tools/suite_stamp.py) that stand for each suite a merge
# runs, best first. The fast lane is the headless suite less `slow` and the
# area labels, so a pass of the headless suite less `slow` alone (the fast
# lane before the areas left it) or of the whole headless suite covers it
# too, and covers each area as well.
FAST_LANE = ["-LE", "gui|slow|heavy_"]
STAMP_KEYS = {
    "headless": {"fast": [FAST_LANE, ["-LE", "gui|slow"], ["-LE", "gui"]],
                 "full": [["-LE", "gui"]], "release": [["-LE", "gui"]]},
    "gui": [["gui-suite"]],
    "generators": [["-C", "generators", "-L", "generators"]],
    "action_matrix": [["-C", "action_matrix", "-L", "action_matrix"]],
    # The full sweep holds the body actions.
    "matrix_body": [["-C", "action_matrix", "-L", "body_actions"],
                    ["-C", "action_matrix", "-L", "action_matrix"]],
    "reader_fuzz_all": [["-C", "reader_fuzz", "-L", "reader_fuzz_all"]],
    "fem_reference": [["-C", "fem_reference", "-L", "fem_reference"]],
    "step_corpus": [["-C", "step_corpus", "-L", "step_corpus"]],
}
for _label in AREAS:
    STAMP_KEYS[_label] = [["-L", _label], ["-LE", "gui|slow"], ["-LE", "gui"]]
# The suites that run designer_tests, whose pass stands for a merge's only
# when it filled freed memory as the merge does (tools/suite_stamp.py
# fill). The others run the app and python, which the fill does not reach.
FILLED_SUITES = {"headless", "reader_fuzz_all"} | set(AREAS)


def git(*args):
    return subprocess.run(["git"] + list(args), capture_output=True,
                          text=True)


def gui_category_stamps(stamps):
    """The GUI runner's category passes in STAMPS (`gui-suite --categories
    a,b`): [(set of categories, stamp)]."""
    out = []
    d = os.path.join(stamps, "suite-stamps")
    try:
        names = sorted(os.listdir(d))
    except OSError:
        return out
    for n in names:
        try:
            with open(os.path.join(d, n)) as f:
                st = json.load(f)
        except (OSError, ValueError):
            continue
        key = st.get("key") or []
        if len(key) == 3 and key[:2] == ["gui-suite", "--categories"]:
            out.append((set(key[2].split(",")), st))
    return out


def reuse(mode, stamps, build, tree, delta_path, gui_cats=None):
    """Whether a worktree's pass stands for TREE, suite by suite.

    A pass on tree S says every test of the suite passed on S's bytes. On
    TREE, a test whose inputs are the same bytes gives the same verdict, so
    only the tests the difference S..TREE can reach need to run -- and
    `classify`/`select` already say what a set of paths can reach, for the
    branch's own changes. The same map applied to S..TREE: nothing changed
    reuses the pass; docs, tests, python or tools run the subset those
    paths reach; code reaches the whole suite, so it runs whole. The
    branch's own changes need no second look: they are in S, and passed
    there. What main gained since S is the difference, and every test it
    can reach runs on TREE, beside the branch's change -- the interaction
    a merge exists to catch.

    GUI_CATS, the categories a plain merge's GUI run is cut to: a pass of
    the whole GUI suite stands for it, and so does a category pass that
    holds every one of them; on another tree, the difference is mapped to
    categories as a plain merge maps its changes, and the pass stands when
    none of those is one the merge runs."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import suite_stamp
    tc = suite_stamp.toolchain(build)
    out, why = {}, []
    diffs = {}
    for suite in ("headless", "gui", "generators", "action_matrix",
                  "matrix_body", "reader_fuzz_all", "fem_reference",
                  "step_corpus") + tuple(AREAS):
        keys = STAMP_KEYS[suite]
        if isinstance(keys, dict):
            keys = keys[mode]
        found, reason = None, "no stamp"
        candidates = [(key, suite_stamp.load(stamps, key)) for key in keys]
        if suite == "gui" and mode == "fast" and gui_cats:
            candidates += [(st["key"], st)
                           for cats, st in gui_category_stamps(stamps)
                           if gui_cats <= cats]
        for key, s in candidates:
            if s is None:
                continue
            if s.get("toolchain") != tc or not tc:
                reason = "stamped on another toolchain"
                continue
            unfilled = (suite_stamp.fill_reason(s.get("fill", ""),
                                                suite_stamp.fill())
                        if suite in FILLED_SUITES else None)
            if unfilled:
                reason = unfilled
                continue
            found = s
            break
        label = "%-15s" % suite
        if found is None:
            out[suite] = "no"
            why.append("reuse %s no   %s" % (label, reason))
            continue
        st = found["tree"]
        what = "pass of `%s` on %s" % (" ".join(found["key"]), st[:12])
        if st == tree:
            out[suite] = "yes"
            why.append("reuse %s yes  %s: main's tree" % (label, what))
            continue
        if st not in diffs:
            r = git("diff", "--name-only", "--no-renames", st, tree)
            diffs[st] = (None if r.returncode != 0 else
                         [ln for ln in r.stdout.splitlines() if ln])
        delta = diffs[st]
        if delta is None:
            out[suite] = "no"
            why.append("reuse %s no   %s: that tree is not in this "
                       "repository" % (label, what))
            continue
        shown = " ".join(delta[:3]) + (" ..." if len(delta) > 3 else "")
        if not delta:
            out[suite] = "yes"
            why.append("reuse %s yes  %s: the same files" % (label, what))
            continue
        if mode == "release":
            # Every suite, unnarrowed: the map's judgement is what
            # --release exists to do without.
            out[suite] = "no"
            why.append("reuse %s no   %s; --release reuses only a pass on "
                       "the same files (the tree after the pick differs in %s)"
                       % (label, what, shown))
            continue
        if suite in AREAS:
            # By its ground alone: whether the plan for these paths would
            # run it depends on how the headless suite runs, which is not
            # the question here.
            hit = area_hits(suite, delta)
            if hit:
                out[suite] = "no"
                why.append("reuse %s no   %s; the tree after the pick differs "
                           "in its area (%s)" % (label, what, " ".join(hit[:3])))
            else:
                out[suite] = "yes"
                why.append("reuse %s yes  %s; nothing in its area differs (%s)"
                           % (label, what, shown))
            continue
        if suite == "gui" and mode == "fast" and gui_cats:
            # As a plain merge maps its own changes (classify): the runner's
            # files or the harness reach every category.
            plan, _ = classify("fast", False, delta)
            if plan["gui"] == "yes":
                reached = set(gui_cats)
            else:
                reached = set(gui_categories(delta)) & gui_cats
            if reached:
                out[suite] = "no"
                why.append("reuse %s no   %s; the tree after the pick differs "
                           "where the categories it runs reach (%s: %s)"
                           % (label, what, " ".join(sorted(reached)[:4]),
                              shown))
            else:
                out[suite] = "yes"
                why.append("reuse %s yes  %s; nothing the categories it runs "
                           "cover differs (%s)" % (label, what, shown))
            continue
        plan, _ = classify("full", False, delta)
        if suite == "headless":
            if plan["headless"] == "subset":
                with open(delta_path, "w") as f:
                    f.write("\n".join(delta) + "\n")
                out[suite] = "subset"
                why.append("reuse %s part %s; the tree after the pick differs in %d "
                           "path(s) that are not code (%s): only what "
                           "they reach runs" % (label, what, len(delta),
                                                shown))
            else:
                code = [p for p in delta if kind(p) == "code"]
                out[suite] = "no"
                why.append("reuse %s no   %s; the tree after the pick differs in code "
                           "(%s%s), which reaches the whole suite"
                           % (label, what, " ".join(code[:3]),
                              " ..." if len(code) > 3 else ""))
            continue
        # The body actions' ground is the full matrix's.
        if plan["action_matrix" if suite == "matrix_body" else suite] == "no":
            out[suite] = "yes"
            why.append("reuse %s yes  %s; nothing it covers differs (%s)"
                       % (label, what, shown))
        else:
            out[suite] = "no"
            why.append("reuse %s no   %s; the tree after the pick differs where it "
                       "reaches (%s)" % (label, what, shown))
    return out, why


def main():
    a = sys.argv[1:]
    if a[:1] == ["classify"]:
        mode, no_skip, rest = "fast", False, []
        i = 1
        while i < len(a):
            if a[i] == "--mode":
                mode = a[i + 1]
                i += 2
                continue
            if a[i] == "--no-skip":
                no_skip = True
            else:
                rest.append(a[i])
            i += 1
        if mode not in ("fast", "full", "release") or len(rest) != 1:
            sys.exit(__doc__)
        out, why = classify(mode, no_skip, read_changed(rest[0]))
        for w in why:
            print("merge-plan: " + w)
        for k, v in out.items():
            print("%s=%s" % (k, v))
        return 0
    if a[:1] == ["select"] and len(a) == 5 and a[1] == "--build":
        n, why = select(os.path.abspath(a[2]), read_changed(a[3]), a[4])
        for w in why:
            print("merge-plan: " + w)
        if n is None:
            print("merge-plan: the subset cannot be named; the whole suite runs")
            return 3
        print("merge-plan: %d headless test(s) in the subset" % n)
        return 0
    if a[:1] == ["reuse"]:
        opts = dict(zip(a[1::2], a[2::2]))
        need = ("--mode", "--stamps", "--build", "--tree", "--delta")
        if len(a) not in (11, 13) or any(k not in opts for k in need) or \
                opts["--mode"] not in ("fast", "full", "release") or \
                (len(a) == 13 and "--gui-categories" not in opts):
            sys.exit(__doc__)
        cats = set(c for c in opts.get("--gui-categories", "").split(",")
                   if c)
        out, why = reuse(opts["--mode"], opts["--stamps"], opts["--build"],
                         opts["--tree"], opts["--delta"], cats or None)
        for w in why:
            print("merge-plan: " + w)
        for k, v in out.items():
            print("reuse-%s=%s" % (k, v))
        return 0
    sys.exit(__doc__)


if __name__ == "__main__":
    sys.exit(main())
