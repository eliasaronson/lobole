#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A refused call changes nothing.

`cam_post {setup, path, _timeout}` wrote its G-code and THEN answered
"unknown parameter '_timeout'": the unknown-key check ran after the handler,
because a method's vocabulary was learned by which keys it read. A caller
told "error" retries, and the file it was told was not written is on disk
twice over. The rule (docs/scripting/rpc.md#a-refused-call-changes-nothing)
is now held three ways, and this test holds each of them:

  1. Every method, an unknown key: refused by the DISPATCHER against the
     method's describe row, before any handler runs -- so before a required
     key is missed, before a tab gate, before a file is opened.
  2. Every method, every key of the wrong type, on each kind of tab: a
     refusal must leave the world as it was.
  3. The calls that DO reach outside the document -- files, tabs, settings,
     the machine store -- from a VALID baseline, with each of their keys
     made wrong in turn, and an extra key; plus the edits the single-call
     rollback takes back (part, assembly, job) and the late checks this test
     was written against, each named.

"The world" is: the saved project (every tab), the tab list and the active
tab, undo/redo, the files under the app's scratch dirs and its cwd, the
settings file, the machine store and the background jobs. The project is
saved clean before each call, so `ping`'s `dirty` says whether ANY document
moved without a save per call.

Usage: refused_calls_smoke.py <path-to-designer-binary>
"""
import copy
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import launch  # noqa: E402
from lobole import InsufficientMemory  # noqa: E402  (smoke_app's path)

from smoke_meshes import stepped_shaft  # noqa: E402
from smoke_shapes import cylinder, mesh_sphere, sphere  # noqa: E402
from smoke_world import (World, build_fixture, changed,  # noqa: E402
                         outside_baselines)

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.13, "dofs": 400, "elements": 240}

BOGUS = "__not_a_parameter__"
BAD = {"__bad__": True}  # an object: no scalar key accepts it


# A stand-in ccx (docs/simulation/README.md#nonlinear-static): it converges
# one increment, to 40 % of the load, and then stops converging, saying so
# as ccx does.
STALLING_CCX = r"""#!/bin/sh
if [ "$1" = "-v" ]; then echo; echo 'This is Version 2.23'; exit 201; fi
nodes=$(awk '/^\*NODE, NSET=NALL/{on=1;next} /^\*/{on=0} on{sub(/,.*/,"");print}' job.inp)
sup=$(awk '/^\*NSET, NSET=NSUP/{on=1;next} /^\*/{on=0} on{gsub(/,/," ");print}' job.inp)
{ echo; echo ' displacements (vx,vy,vz) for set NALL and time  4.0000000E-01'
  echo; for n in $nodes; do echo "  $n  0.0E+00  0.0E+00  0.0E+00"; done; echo
  echo ' forces (fx,fy,fz) for set NSUP and time  4.0000000E-01'
  echo; for n in $sup; do echo "  $n  0.0E+00  0.0E+00  0.0E+00"; done
  echo; } > job.dat
printf '  STEP INC ATT ITRS TOT STEP INC\n     1  1  1  3  4.0E-01  4.0E-01  4.0E-01\n' > job.sta
echo ' *ERROR: increment size smaller than minimum'
exit 201
"""


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def call(d, method, params):
    try:
        return True, d.request(method, params, timeout=120)
    except InsufficientMemory:
        # The machine's free memory, not the refusal a check is after: the
        # smoke stops here, and `launch` skips it (or fails it, past its
        # ceiling).
        raise
    except Exception as e:  # noqa: BLE001 — the message is the result
        return False, str(e)


def main():
    binary = os.path.abspath(sys.argv[1])
    work = tempfile.mkdtemp(prefix="designer_refused_")
    os.makedirs(os.path.join(work, "fp"))
    out = os.path.join(work, "out")
    os.makedirs(out)
    # The app inherits this as its cwd, so a file written to a relative path
    # (render_still's default render.png) lands where the world can see it.
    os.chdir(work)
    problems = []
    try:
        with launch(binary, memory_ceiling=MEMORY_CEILING) as app:
            d = app.client
            features = d.call("ping").get("features", {})
            cam = features.get("cam", True)
            # Without a mesher a run is refused before ccx would start.
            mesher = features.get("mesher", True)
            part, occ, setup = build_fixture(d, cam)
            world = World(d, app, work)
            methods = d.call("describe", all=True)["methods"]
            tabs = [part["name"], "Asm", "Dwg"] + (["Job"] if cam else [])

            def note(cond, msg):
                if not cond:
                    problems.append(msg)

            def check(label, method, params, must_refuse=True,
                      needle=None, tab=None):
                """Call; a refusal must change nothing. Returns ok."""
                if tab is not None:
                    d.call("set_active_part", part=tab)
                world.settle()
                before = world.cheap()
                ok, said = call(d, method, params)
                after = world.cheap()
                if ok:
                    if must_refuse:
                        problems.append(f"{label}: {method} {params} was "
                                        f"ACCEPTED; it should be refused")
                    return ok
                if needle and needle not in said:
                    problems.append(f"{label}: {method} refused without "
                                    f"'{needle}': {said[:300]}")
                diff = changed(before, after)
                if diff:
                    problems.append(f"{label}: {method} {params} was REFUSED "
                                    f"({said[:160]}) but changed: "
                                    f"{'; '.join(diff)}")
                return ok

            # --- 1. Every method, an unknown key --------------------------
            # The refusal must name the key, and must come from the row: a
            # method with a required key would otherwise answer "missing
            # required parameter" first, and a part-gated one "switch to a
            # part tab", because a handler (or the gate) ran before the
            # check. That it names THIS key on an assembly tab, for every
            # method, is what "before anything runs" looks like from outside.
            d.call("set_active_part", part="Asm")
            world.settle()
            before = world.cheap()
            swept = 0
            for m in methods:
                if m.get("params_free_form"):
                    continue
                try:
                    d.request(m["name"], {BOGUS: 1}, timeout=120)
                    ok, said, contract = True, "", None
                except Exception as e:  # noqa: BLE001
                    ok, said = False, str(e)
                    contract = getattr(e, "diagnostic", None)
                swept += 1
                # A method with an inspection contract refuses through it,
                # also before the handler, with a structured diagnostic.
                by_contract = bool(contract) and " at /params" in said
                if ok or (f"unknown parameter '{BOGUS}'" not in said
                          and not by_contract):
                    problems.append(
                        f"unknown key: {m['name']} answered "
                        f"{'OK' if ok else said[:200]!r} -- the dispatcher "
                        f"must refuse a key outside the row before the "
                        f"handler runs")
                diff = changed(before, world.cheap())
                if diff:
                    how = "ran" if ok else "was refused"
                    problems.append(f"unknown key: {m['name']} {how} and "
                                    f"changed: {'; '.join(diff)}")
                    # It ran (new_project, delete_part...): start again.
                    part, occ, setup = build_fixture(d, cam)
                    d.call("set_active_part", part="Asm")
                    world.settle()
                    before = world.cheap()
            # A free-form method checks its own keys, before applying any.
            check("free-form", "set_settings", {BOGUS: 1}, needle=BOGUS)
            check("free-form", "set_settings",
                  {"ui_font_scale": 1.25, BOGUS: 1}, needle=BOGUS)

            # --- 2. Every key of the wrong type, on every tab -------------
            typed = 0
            for tab in tabs:
                d.call("set_active_part", part=tab)
                world.settle()
                before = world.cheap()
                for m in methods:
                    keys = m.get("params") or []
                    if m.get("params_free_form") or not keys:
                        continue
                    ok, said = call(d, m["name"], {k: BAD for k in keys})
                    typed += 1
                    now = world.cheap()
                    diff = changed(before, now)
                    if diff and not ok:
                        problems.append(
                            f"[{tab}] {m['name']} refused ({said[:160]}) "
                            f"but changed: {'; '.join(diff)}")
                    if ok or diff:
                        # Accepted: whatever it did is its answer. Put the
                        # tab back and start from here.
                        d.call("set_active_part", part=tab)
                        world.settle()
                        now = world.cheap()
                    before = now

            # --- 3. Calls that reach outside the document -----------------
            # A VALID baseline each, then every key of it made wrong in turn,
            # every other key of the row added wrong, and an extra key. The
            # baseline itself is never run here: what is checked is that a
            # refusal of each variant writes nothing and moves nothing.
            def path(name):
                return os.path.join(out, name)

            def make_baselines():
                return outside_baselines(part, setup, out, cam)

            baselines = make_baselines()
            fixture_tabs = [p["name"] for p in d.call("list_parts")["parts"]]
            rows = {m["name"]: m for m in methods}
            variants = 0
            for i in range(len(baselines)):
                tab, method, base = baselines[i]
                row = rows[method]
                keys = row.get("params") or []
                cases = [({**base, BOGUS: 1}, BOGUS)]
                for k in keys:
                    v = base.get(k)
                    wrong = (123 if isinstance(v, str) else
                             "not a number" if isinstance(v, (int, float))
                             else BAD)
                    cases.append(({**base, k: wrong}, None))
                for params, needle in cases:
                    variants += 1
                    check(f"baseline {method}", method, params,
                          must_refuse=False, needle=needle, tab=tab)
                    # A variant that was accepted did its work for real (a
                    # tab made, renamed or deleted): start from a fresh
                    # fixture, so the next variant is judged on its own.
                    shutil.rmtree(out, ignore_errors=True)
                    os.makedirs(out)
                    tabs_now = [p["name"] for p in
                                d.call("list_parts")["parts"]]
                    if tabs_now != fixture_tabs:
                        part, occ, setup = build_fixture(d, cam)
                        baselines = make_baselines()
                        tab, method, base = baselines[i]
            # import_parts' baseline reads a saved project holding a part
            # the open one does not have.
            d.call("add_part", name="Import me")
            d.call("add_assembly", name="Import us")
            d.call("save_project", path=path("src.lob"))
            d.call("delete_part", part="Import us")
            d.call("delete_part", part="Import me")
            d.call("set_active_part", part=part["name"])
            check("import_parts unknown part", "import_parts",
                  {"path": path("src.lob"), "parts": ["Nope"]},
                  needle="its parts are", tab=part["name"])
            check("import_parts a name it has", "import_parts",
                  {"path": path("src.lob"), "parts": [part["name"]]},
                  needle="already has a document named", tab=part["name"])
            check("import_parts missing path", "import_parts",
                  {"path": path("none.lob"), "parts": ["Import me"]},
                  needle="does not exist", tab=part["name"])
            check("import_assembly unknown assembly", "import_assembly",
                  {"path": path("src.lob"), "assembly": "Nope"},
                  needle="its assemblies are", tab=part["name"])
            check("import_assembly a part", "import_assembly",
                  {"path": path("src.lob"), "assembly": "Import me"},
                  needle="not an assembly", tab=part["name"])
            check("import_assembly an empty prefix", "import_assembly",
                  {"path": path("src.lob"), "assembly": "Import us",
                   "prefix": ""},
                  needle="`prefix` is empty", tab=part["name"])
            # The baselines must be the real thing, or the variants above
            # proved nothing: each one, as written, is accepted.
            for tab, method, base in baselines:
                if method in ("delete_part", "set_active_part"):
                    continue  # they would rearrange what the rest relies on
                d.call("set_active_part", part=tab)
                ok, said = call(d, method, base)
                expect(ok, f"baseline {method} {base} is not a valid call: "
                           f"{said}")
                if method == "rename_part":
                    d.call("rename_part", part="Dwg 2", new_name="Dwg")

            # --- The late checks this was written against, by name -------
            if cam:
                nc = path("late.nc")
                check("cam_post _timeout", "cam_post",
                      {"setup": setup, "path": nc, "_timeout": 30},
                      needle="unknown parameter '_timeout'", tab="Job")
                note(not os.path.exists(nc),
                     "cam_post wrote its file and then refused the call")
            check("export_step deflection", "export_step",
                  {"path": path("late.step"), "deflection": 0.1},
                  needle="unknown parameter 'deflection'", tab=part["name"])
            # Renamed to check_print's name for it: refused, naming it.
            check("export_stl deflection", "export_stl",
                  {"path": path("late.stl"), "deflection": 0.1},
                  needle="'deflection' (renamed: it is 'stl_deflection_mm' "
                         "now)", tab=part["name"])
            # A convex decomposition is not built in: refused by name before
            # a mesh is written (docs/interchange/README.md
            # #exporting-mjcf-and-urdf).
            check("export_mjcf decompose", "export_mjcf",
                  {"path": path("late.xml"), "collision": "decompose"},
                  needle="hull, none", tab="Asm")
            check("save_project message", "save_project",
                  {"path": path("late"), "message": 5},
                  tab=part["name"])
            notproj_txt = path("not_a_project.txt")
            with open(notproj_txt, "w") as fh:
                fh.write("hello\n")
            notproj_json = path("not_a_project.json")
            with open(notproj_json, "w") as fh:
                fh.write('{"not": "a project"}\n')
            check("adopt_results missing path", "adopt_results",
                  {"path": path("missing.lob")}, needle="does not exist",
                  tab=part["name"])
            check("adopt_results non-project txt", "adopt_results",
                  {"path": notproj_txt}, needle="not a Lobole project",
                  tab=part["name"])
            check("adopt_results non-project json", "adopt_results",
                  {"path": notproj_json}, tab=part["name"])
            for p_rm in (notproj_txt, notproj_json):
                os.remove(p_rm)
            check("compare_geometry second path", "compare_geometry",
                  {"a": 0, "b": 1, "missing_path": path("late-m.brep"),
                   "extra_path": 5}, tab=part["name"])
            check("compare_geometry materialize", "compare_geometry",
                  {"a": occ["id"], "b": occ["id"],
                   "missing_path": path("late-m.brep"),
                   "materialize": True}, needle="part tab", tab="Asm")
            check("set_keybinding reset+chord", "set_keybinding",
                  {"command": "part.fillet", "reset": True,
                   "chord": "Shift+B"}, needle="pass one", tab=part["name"])
            check("set_active_part twice", "set_active_part",
                  {"part": "Asm", "index": 0}, needle="once",
                  tab=part["name"])
            check("delete_part twice", "delete_part",
                  {"part": "Dwg", "index": 0}, needle="once",
                  tab=part["name"])
            check("delete_variable scope", "delete_variable",
                  {"name": "nope", "scope": "projct"}, needle="scope",
                  tab=part["name"])

            # A section into a sketch
            # (docs/sketching/README.md#a-section-into-a-sketch): every
            # parameter checked before the sketch is touched, and a plane
            # that cuts nothing rolled back.
            d.call("set_active_part", part=part["name"])
            probe = d.call("add_feature", feature={
                "type": "Sketch", "name": "Section probe",
                "plane": {"origin": [0, 0, 500], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]}, "entities": []})["id"]
            for label, params, needle in [
                    ("project_section unknown fit",
                     {"sketch_id": probe, "fit": "smooth"}, "smooth"),
                    ("project_section zero tolerance",
                     {"sketch_id": probe, "tolerance_mm": 0},
                     "tolerance_mm"),
                    ("project_section unknown body",
                     {"sketch_id": probe, "bodies": ["Nope"]}, "Nope"),
                    ("project_section a plane that cuts nothing",
                     {"sketch_id": probe}, "cuts none"),
                    ("project_section detail on another fit",
                     {"sketch_id": probe, "fit": "arcs", "detail": 0.5},
                     "pieces fit's"),
                    ("project_section detail past 1",
                     {"sketch_id": probe, "fit": "pieces", "detail": 2},
                     "from 0"),
                    ("project_section detail not a number",
                     {"sketch_id": probe, "fit": "pieces", "detail": "fine"},
                     "detail")]:
                check(label, "project_section", params, needle=needle,
                      tab=part["name"])
            # Tracing a section (docs/sketching/README.md#tracing-a-section):
            # refused before anything is drawn.
            for label, method, params, needle in [
                    ("trace_section a sketch with no section", "trace_section",
                     {"sketch_id": probe, "section": 0}, "no section"),
                    ("section_fit a sketch with no section", "section_fit",
                     {"sketch_id": probe}, "no section"),
                    ("sketch_candidates a sketch with no section",
                     "sketch_candidates", {"sketch_id": probe}, "no section"),
                    ("accept_candidates a sketch with no section",
                     "accept_candidates", {"sketch_id": probe}, "no section")]:
                check(label, method, params, needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=probe)
            cut = d.call("add_feature", feature={
                "type": "Sketch", "name": "Trace probe",
                "plane": {"origin": [0, 0, 10], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]}, "entities": []})["id"]
            sec = d.call("project_section", sketch_id=cut, fit="pieces")
            for label, params, needle in [
                    ("trace_section not a section",
                     {"sketch_id": cut, "section": sec["external_index"] + 3},
                     "its sections: %d" % sec["external_index"]),
                    ("trace_section detail past 1",
                     {"sketch_id": cut, "section": sec["external_index"],
                      "detail": -0.5}, "from 0")]:
                check(label, "trace_section", params, needle=needle,
                      tab=part["name"])
            # The relations the scan supports
            # (docs/sketching/README.md#relations-the-scan-supports):
            # nothing traced, then each parameter, refused changing nothing.
            check("sketch_candidates nothing traced", "sketch_candidates",
                  {"sketch_id": cut}, needle="nothing is traced",
                  tab=part["name"])
            d.call("trace_section", sketch_id=cut,
                   section=sec["external_index"])
            for label, params, needle in [
                    ("accept_candidates max_sigmas 0",
                     {"sketch_id": cut, "max_sigmas": 0}, "> 0"),
                    ("accept_candidates max_move_mm negative",
                     {"sketch_id": cut, "max_move_mm": -1}, "> 0"),
                    ("accept_candidates only not a list",
                     {"sketch_id": cut, "only": "parallel:1,2"},
                     "array"),
                    ("accept_candidates an unknown key",
                     {"sketch_id": cut, "only": ["parallel:99998,99999"]},
                     "no candidate parallel:99998,99999")]:
                check(label, "accept_candidates", params, needle=needle,
                      tab=part["name"])
            d.call("delete_feature", feature_id=cut)

            # A sketch fillet (docs/sketching/README.md#fillet): every
            # refusal computed before the first entity changes.
            fil = d.call("add_feature", feature={
                "type": "Sketch", "name": "Fillet probe",
                "plane": {"origin": [0, 0, 600], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [
                    {"type": "line", "a": [0, 0], "b": [10, 0]},
                    {"type": "arc", "center": [5, 0], "radius": 5,
                     "start_angle_deg": 0, "end_angle_deg": 180},
                    {"type": "spline",
                     "poles": [[50, 0], [52, 3], [54, -2], [50, 0]]},
                    {"type": "line", "a": [30, 0], "b": [40, 0]}]})
            fl, fa, fs, far = fil["entity_ids"]
            for label, params, needle in [
                    ("fillet too large", {"entity1": fl, "entity2": fa,
                                          "radius": 4, "near": [0, 0]},
                     "largest that does"),
                    ("fillet two shared ends without near",
                     {"entity1": fl, "entity2": fa, "radius": 1},
                     "share two ends"),
                    # A spline end is filleted (remote_smoke.py); a
                    # closed one has none.
                    ("fillet a closed spline", {"entity1": fl, "entity2": fs,
                                                "radius": 1},
                     "is closed, which has no end to round"),
                    ("fillet no shared end", {"entity1": fl, "entity2": far,
                                              "radius": 1}, "share no end"),
                    ("fillet zero radius", {"entity1": fl, "entity2": fa,
                                            "radius": 0, "near": [0, 0]},
                     "positive"),
                    ("fillet near not a point",
                     {"entity1": fl, "entity2": fa, "radius": 1,
                      "near": [0]}, "'near' must be an array")]:
                check(label, "fillet", dict(sketch_id=fil["id"], **params),
                      needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=fil["id"])

            # A sketch split (docs/sketching/README.md#split): every refusal
            # read and checked before the first entity changes.
            spl = d.call("add_feature", feature={
                "type": "Sketch", "name": "Split probe",
                "plane": {"origin": [0, 0, 700], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [
                    {"type": "line", "a": [0, 0], "b": [10, 0]},
                    {"type": "circle", "center": [20, 0], "radius": 3},
                    {"type": "spline",
                     "poles": [[30, 0], [32, 3], [34, -2], [30, 0]]},
                    {"type": "line", "a": [0, 5], "b": [10, 5]},
                    {"type": "line", "a": [0, 8], "b": [10, 8]},
                    {"type": "ellipse", "center": [60, 0], "r_major": 3,
                     "r_minor": 3, "rotation": 0}]})
            sl, sc, ssp, sfar, seq, sel = spl["entity_ids"]
            d.call("add_constraint", sketch_id=spl["id"], kind="equal",
                   refs=[[sfar, 0], [seq, 0]])
            for label, params, needle in [
                    ("split at an end", {"entity_id": sl, "at": [0, 0]},
                     "at an end"),
                    ("split off the curve", {"entity_id": sl, "at": [5, 2]},
                     "a hundredth of its length"),
                    ("split a circle once", {"entity_id": sc, "at": [23, 0]},
                     "takes two cuts"),
                    # A spline and an ellipse split (remote_smoke.py); a
                    # closed spline takes one cut, at its seam none, and a
                    # circle-shaped ellipse is rigid.
                    ("split a closed spline twice",
                     {"entity_id": ssp, "at": [[32, 1], [33, 0]]},
                     "seam is its other"),
                    ("split a closed spline at its seam",
                     {"entity_id": ssp, "at": [30, 0]}, "the seam of"),
                    ("split a circle-shaped ellipse",
                     {"entity_id": sel, "at": [[63, 0], [57, 0]]},
                     "circle-shaped"),
                    ("split a crossing that does not cross",
                     {"entity_id": sl, "at": [5, 0], "crossing": sfar},
                     "does not cross"),
                    ("split an equal length",
                     {"entity_id": sfar, "at": [5, 5]}, "equal length"),
                    ("split crossing per cut, wrong count",
                     {"entity_id": sl, "at": [5, 0], "crossing": [sc, sc]},
                     "crossing is an entity id"),
                    ("split at not a point",
                     {"entity_id": sl, "at": [5]}, "at is [u, v]")]:
                check(label, "split", dict(sketch_id=spl["id"], **params),
                      needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=spl["id"])

            # Smooth (docs/sketching/README.md#smooth): the meeting ends of
            # two splines of one degree joined by a coincident, or refused
            # naming what it takes, the sketch unchanged.
            smo = d.call("add_feature", feature={
                "type": "Sketch", "name": "Smooth probe",
                "plane": {"origin": [0, 0, 720], "normal": [0, 0, 1],
                          "uAxis": [1, 0, 0]},
                "entities": [
                    {"type": "spline",
                     "poles": [[0, 0], [2, 3], [4, -1], [6, 0]]},
                    {"type": "spline",
                     "poles": [[6, 0], [8, 1], [10, -2], [12, 0]]},
                    {"type": "spline", "degree": 2,
                     "poles": [[12, 0], [14, 2], [16, 0]]},
                    {"type": "line", "a": [-4, 0], "b": [0, 0]}]})
            sa, sb, sq, sline = smo["entity_ids"]
            d.call("add_constraints", sketch_id=smo["id"], constraints=[
                {"kind": "coincident", "refs": [[sb, 3], [sq, 0]]},
                {"kind": "coincident", "refs": [[sline, 1], [sa, 0]]}])
            for label, refs, needle in [
                    ("smooth not joined", [[sa, 3], [sb, 0]],
                     "join them with a coincident first"),
                    ("smooth on a pole", [[sa, 1], [sb, 0]],
                     "must be an END of each spline"),
                    ("smooth across degrees", [[sb, 3], [sq, 0]],
                     "smooth joins two splines of one degree"),
                    ("smooth on a line", [[sline, 1], [sa, 0]],
                     "`tangent` or `curvature`")]:
                check(label, "add_constraint",
                      dict(sketch_id=smo["id"], kind="smooth", refs=refs),
                      needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=smo["id"])

            # Imports (docs/interchange/README.md#up-axis,
            # docs/sketching/README.md#importing-dxf-and-svg): every one read
            # and checked before a feature, a sketch or a tab exists.
            fx = os.path.join(HERE, "fixtures", "import")
            glb = os.path.join(work, "refuse-units.glb")
            mesh_sphere(glb)
            for label, method, params, needle in [
                    ("import_step unknown up_axis", "import_step",
                     {"path": os.path.join(fx, "box-solidworks.step"),
                      "up_axis": "y"}, "Accepted: auto, none, +x"),
                    ("import_step units on IGES", "import_step",
                     {"path": os.path.join(fx, "box-solid.igs"),
                      "units": "in"}, "IGES, which declares its own unit"),
                    ("import_step units on glTF", "import_step",
                     {"path": glb, "units": "m"},
                     "metres by its specification"),
                    ("import_step a drawing", "import_step",
                     {"path": os.path.join(fx, "unitless.dxf")},
                     "import_sketch"),
                    ("import_step a mirror for a scale", "import_step",
                     {"path": os.path.join(fx, "box-solidworks.step"),
                      "scale": -1}, "greater than 0"),
                    ("import_step an unknown placement key", "import_step",
                     {"path": os.path.join(fx, "box-solidworks.step"),
                      "placement": {"move_mm": [0, 0, 1]}},
                     "translate_mm and rotate_deg"),
                    ("import_sketch unit contradicting $INSUNITS",
                     "import_sketch",
                     {"path": os.path.join(fx, "plate-ezdxf.dxf"),
                      "units": "mm"}, "declares $INSUNITS 1"),
                    ("import_sketch rational spline", "import_sketch",
                     {"path": os.path.join(fx, "refuse-rational-spline.dxf")},
                     "rational spline"),
                    ("import_sketch unknown layer", "import_sketch",
                     {"path": os.path.join(fx, "plate-ezdxf.dxf"),
                      "layers": ["OUTLINE", "NOPE"]},
                     "no layer 'NOPE'. Its layers:"),
                    ("import_sketch clip-path", "import_sketch",
                     {"path": os.path.join(fx, "refuse-clip.svg")},
                     "is clipped"),
                    ("import_sketch sketch_id and plane", "import_sketch",
                     {"path": os.path.join(fx, "unitless.dxf"),
                      "sketch_id": 1, "plane": "Top"}, "one or the other")]:
                check(label, method, params, needle=needle,
                      tab=part["name"])

            # Aligning an import, refused on its inputs and on the geometry
            # before the placement is written
            # (docs/interchange/README.md#placing-an-import). The import is
            # removed again after.
            d.call("set_active_part", part=part["name"])
            got = d.call("import_step",
                         path=os.path.join(fx, "box-solidworks.step"))
            note(not got.get("regen", {}).get("errors"),
                 f"align fixture import failed: {got}")
            imp = d.call("get_state")["features"][-1]["id"]
            for label, params, needle in [
                    ("align_import unknown mode",
                     {"mode": "flor", "point_mm": [0, 0, 0]},
                     "floor, three_points, principal, scale"),
                    ("align_import distance on a floor",
                     {"mode": "floor", "point_mm": [0, 0, 0],
                      "distance_mm": 10}, "distance_mm is scale's"),
                    ("align_import a point off the import",
                     {"mode": "floor", "point_mm": [5000, 0, 0]},
                     "nearest surface"),
                    ("align_import three points in a line",
                     {"mode": "three_points",
                      "points_mm": [[0, 0, 0], [1, 0, 0], [2, 0, 0]]},
                     "in a line"),
                    ("align_import two points for three",
                     {"mode": "three_points",
                      "points_mm": [[0, 0, 0], [1, 0, 0]]},
                     "three_points takes three"),
                    ("align_import scale without a distance",
                     {"mode": "scale", "points_mm": [[0, 0, 0], [1, 0, 0]]},
                     "distance_mm")]:
                check(label, "align_import", dict(params, feature_id=imp),
                      needle=needle, tab=part["name"])
            # A best fit, refused before its job starts
            # (docs/interchange/README.md#laying-a-scan-onto-a-body): onto
            # another body of the part, never the import itself.
            others = [b.get("created_by")
                      for b in d.call("get_state").get("bodies", [])
                      if b.get("created_by") not in (None, imp)]
            note(others, "no body besides the import to lay it onto")
            onto = others[0] if others else imp
            line = [[[0, 0, 0], [0, 0, 0]], [[1, 0, 0], [1, 0, 0]],
                    [[2, 0, 0], [2, 1, 0]]]
            for label, params, needle in [
                    ("align_import best_fit without onto",
                     {"mode": "best_fit"}, "best_fit takes onto"),
                    ("align_import best_fit onto no feature",
                     {"mode": "best_fit", "onto": 987654},
                     "onto: no feature with id"),
                    ("align_import best_fit onto itself",
                     {"mode": "best_fit", "onto": imp},
                     "is the import itself"),
                    ("align_import best_fit with a scale",
                     {"mode": "best_fit", "onto": onto, "scale": 1.02},
                     "unknown parameter 'scale'"),
                    ("align_import best_fit pairs in a line",
                     {"mode": "best_fit", "onto": onto, "pairs_mm": line},
                     "in a line"),
                    ("align_import best_fit two pairs",
                     {"mode": "best_fit", "onto": onto,
                      "pairs_mm": line[:2]}, "three pairs"),
                    ("align_import best_fit region of a third body",
                     {"mode": "best_fit", "onto": onto,
                      "region": {"feature_id": 987654, "point_mm": [0, 0, 0],
                                 "radius_mm": 5}},
                     "neither the import"),
                    ("align_import best_fit region off the import",
                     {"mode": "best_fit", "onto": onto,
                      "region": {"feature_id": imp,
                                 "point_mm": [5000, 0, 0], "radius_mm": 5}},
                     "no surface within"),
                    ("align_import onto on a floor",
                     {"mode": "floor", "point_mm": [0, 0, 0], "onto": onto},
                     "onto is best_fit's")]:
                check(label, "align_import", dict(params, feature_id=imp),
                      needle=needle, tab=part["name"])
            # How far a body is from a scan
            # (docs/inspect/README.md#how-far-a-body-is-from-a-scan): refused
            # before its job starts, the map left as it was.
            for label, method, params, needle in [
                    ("compare_scan a scan that is no mesh body",
                     "compare_scan", {"scan": imp, "body": onto},
                     "is not a mesh body"),
                    ("compare_scan scan of no feature", "compare_scan",
                     {"scan": 987654, "body": onto},
                     "scan: no feature with id"),
                    ("compare_scan body of no feature", "compare_scan",
                     {"scan": imp, "body": 987654},
                     "body: no feature with id"),
                    ("compare_scan body is the scan", "compare_scan",
                     {"scan": imp, "body": imp}, "is the scan itself"),
                    ("compare_scan scan not an id", "compare_scan",
                     {"scan": "scan", "body": onto}, "must be an integer"),
                    ("compare_scan zero tolerance", "compare_scan",
                     {"scan": imp, "body": onto, "tolerance_mm": 0},
                     "must be a number > 0"),
                    ("set_scan_deviation a scan that is no mesh body",
                     "set_scan_deviation", {"scan": imp, "body": onto},
                     "is not a mesh body"),
                    ("set_scan_deviation clear false", "set_scan_deviation",
                     {"clear": False}, "clear is true"),
                    ("set_scan_deviation clear with a scan",
                     "set_scan_deviation", {"clear": True, "scan": imp},
                     "clear takes nothing else")]:
                check(label, method, params, needle=needle, tab=part["name"])
            # A primitive fitted from a point, and the datums that keep it
            # (docs/modeling/README.md#datums-on-a-scan): refused on the
            # inputs and on the geometry, the datum before it is added.
            for label, method, params, needle in [
                    ("fit_primitive unknown kind", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "kind": "cylindre"},
                     "plane, cylinder, cone, sphere, torus, auto"),
                    ("fit_primitive zero tolerance", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "tolerance_mm": 0}, "must be a number > 0"),
                    ("fit_primitive a point off the import", "fit_primitive",
                     {"feature_id": imp, "point_mm": [5000, 0, 0]},
                     "nearest surface"),
                    ("fit_primitive no such feature", "fit_primitive",
                     {"feature_id": 987654, "point_mm": [0, 0, 0]},
                     "no feature with id"),
                    # Reading a round or a thread off the scan
                    # (docs/modeling/README.md#reading-a-round-off-a-scan).
                    ("read_round a B-Rep import", "read_round",
                     {"feature_id": imp, "point_mm": [0, 0, 0]},
                     "made no mesh body"),
                    ("read_round point not three numbers", "read_round",
                     {"feature_id": imp, "point_mm": [0, 0]}, "point_mm"),
                    ("read_thread a B-Rep import", "read_thread",
                     {"feature_id": imp, "point_mm": [0, 0, 0]},
                     "made no mesh body"),
                    ("read_thread no such feature", "read_thread",
                     {"feature_id": 987654, "point_mm": [0, 0, 0]},
                     "no feature with id"),
                    ("DatumAxis from_fit of a plane", "add_feature",
                     {"feature": {
                         "type": "DatumAxis", "name": "Bad", "kind": "from_fit",
                         "fit": {"body_id": imp, "point_mm": [0, 0, 0],
                                 "kind": "plane"}}},
                     "accepted: cylinder, cone"),
                    ("DatumPlane from_fit auto", "add_feature",
                     {"feature": {
                         "type": "DatumPlane", "name": "Bad", "kind": "from_fit",
                         "fit": {"body_id": imp, "point_mm": [0, 0, 0],
                                 "kind": "auto"}}}, "accepted: plane"),
                    # The clip and the hints (docs/modeling/README.md#hints).
                    ("fit_primitive clip_sigma 4", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "clip_sigma": 4}, '1, 2, 3 or "all"'),
                    ("fit_primitive clip_sigma most", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "clip_sigma": "most"}, '1, 2, 3 or "all"'),
                    ("fit_primitive unknown side", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "side": "outer"}, "inside (a bore"),
                    ("fit_primitive side on a plane", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "kind": "plane", "side": "inside"},
                     "side is for a curved kind"),
                    ("fit_primitive radius on a cone", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "kind": "cone", "radius_mm": [1, 2]},
                     "radius_mm is for a cylinder or a sphere"),
                    ("fit_primitive radius on a torus", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "kind": "torus", "radius_mm": [1, 2]},
                     "a torus has two radii"),
                    ("DatumAxis from_fit torus with a radius", "add_feature",
                     {"feature": {
                         "type": "DatumAxis", "name": "Bad", "kind": "from_fit",
                         "fit": {"body_id": imp, "point_mm": [0, 0, 0],
                                 "kind": "torus", "radius_mm": [1, 2]}}},
                     "radius_mm does not apply to a torus"),
                    ("fit_primitive radius backwards", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "radius_mm": [5, 2]}, "radius_mm is [min, max]"),
                    ("fit_primitive axis without a tolerance", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "axis": [0, 0, 1]}, "axis_tolerance_deg go together"),
                    ("fit_primitive point outside within", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "within": {"min_mm": [1, 1, 1], "max_mm": [2, 2, 2]}},
                     "outside within"),
                    ("fit_primitive within unknown key", "fit_primitive",
                     {"feature_id": imp, "point_mm": [0, 0, 0],
                      "within": {"min_mm": [-1, -1, -1], "max_mm": [1, 1, 1],
                                 "pad_mm": 1}}, "Accepted: min_mm, max_mm"),
                    ("DatumAxis from_fit unknown side", "add_feature",
                     {"feature": {
                         "type": "DatumAxis", "name": "Bad", "kind": "from_fit",
                         "fit": {"body_id": imp, "point_mm": [0, 0, 0],
                                 "kind": "cylinder", "side": "outer"}}},
                     "inside (a bore"),
                    ("DatumAxis from_fit clip_sigma 0", "add_feature",
                     {"feature": {
                         "type": "DatumAxis", "name": "Bad", "kind": "from_fit",
                         "fit": {"body_id": imp, "point_mm": [0, 0, 0],
                                 "kind": "cylinder", "clip_sigma": 0}}},
                     '1, 2, 3 or "all"')]:
                check(label, method, params, needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=imp)

            # What a fit found where one surface does not explain the region
            # (docs/modeling/README.md#two-surfaces): two cylinders, two
            # planes, a plane along the crown of a round -- each refused,
            # naming what is there, and changing nothing.
            shaft_stl = os.path.join(work, "stepped-shaft.stl")
            stepped_shaft(shaft_stl)
            d.call("import_step", path=shaft_stl, representation="mesh",
                   keep_origin=True, up_axis="none")
            shaft = d.call("get_state")["features"][-1]["id"]
            side = [5.18, 0, 6]
            for label, params, needle in [
                    ("fit_primitive two cylinders",
                     {"point_mm": side, "kind": "cylinder",
                      "tolerance_mm": 0.6},
                     "two cylinders here: R4.68 mm and R5.18 mm, stepping "
                     "at 12.4 mm along the axis"),
                    ("fit_primitive auto over two cylinders",
                     {"point_mm": side, "tolerance_mm": 0.6},
                     "two cylinders here"),
                    ("fit_primitive two planes",
                     {"point_mm": [3.5, 0, 25], "kind": "plane",
                      "tolerance_mm": 0.6},
                     "two planes here: 0.30 mm apart"),
                    ("fit_primitive a plane on a crown",
                     {"point_mm": side, "kind": "plane"},
                     "strip along the crown of a round")]:
                check(label, "fit_primitive", dict(params, feature_id=shaft),
                      needle=needle, tab=part["name"])
            d.call("delete_feature", feature_id=shaft)

            # An expression requirement and a design sweep
            # (docs/requirements/README.md#expression, #design-sweep): every
            # refusal before anything is stored or started.
            d.call("set_active_part", part=part["name"])
            d.call("set_variable", name="seat_od", expression="22")
            d.call("set_variable", name="seat_bore", expression="15")
            d.call("set_variable", name="unread", expression="3")
            d.call("add_requirement", name="wall",
                   measure={"kind": "expression",
                            "expression": "seat_od - seat_bore"},
                   bound={"kind": "within", "min": 4, "max": 12})

            def expr_req(expression, **measure):
                return {"name": "x",
                        "measure": dict(kind="expression",
                                        expression=expression, **measure),
                        "bound": {"kind": "at_least", "value": 1}}
            check("expression unknown name", "add_requirement",
                  expr_req("seat_od - seat_bor"),
                  needle="not a variable of the project (its variables:",
                  tab=part["name"])
            check("expression malformed", "add_requirement",
                  expr_req("seat_od -"), needle="does not read",
                  tab=part["name"])
            check("expression configuration without a part",
                  "add_requirement", expr_req("seat_od", configuration=0),
                  needle="needs `document`", tab=part["name"])
            check("expression configuration the part lacks",
                  "add_requirement",
                  expr_req("seat_od", document=part["id"], configuration=99),
                  needle="its configurations: 0 (base)", tab=part["name"])
            check("delete a variable a requirement reads", "delete_variable",
                  {"name": "seat_bore"}, needle="requirement 'wall'",
                  tab=part["name"])
            # Reported requirements & report_evidence refusals: none mutates.
            d.call("set_variable", name="rep_var", expression="10")
            rep_doc = d.call("add_requirement",
                             name="rep_num",
                             measure={"kind": "reported",
                                      "by": "ref_script",
                                      "inputs": {"variables": ["rep_var"]},
                                      "unit": "mm"},
                             bound={"kind": "at_most", "value": 30.0})
            rep_v = d.call("add_requirement",
                           name="rep_verd",
                           measure={"kind": "reported",
                                    "by": "ref_script",
                                    "inputs": {"variables": ["rep_var"]}})
            rep_num_id = rep_doc["id"]
            rep_v_id = rep_v["id"]
            rep_num_hash = rep_doc["requirement"]["current_input_hash"]
            rep_v_hash = rep_v["requirement"]["current_input_hash"]
            wall_id = d.call("list_requirements")["requirements"][0]["id"]

            check("delete variable read by reported input", "delete_variable",
                  {"name": "rep_var"}, needle="rep_num", tab=part["name"])
            check("reported missing by", "add_requirement",
                  {"name": "bad_rep", "measure": {"kind": "reported"},
                   "bound": {"kind": "pass"}},
                  needle="needs `by`", tab=part["name"])
            check("reported missing unit on numeric", "add_requirement",
                  {"name": "bad_rep2",
                   "measure": {"kind": "reported", "by": "s"},
                   "bound": {"kind": "at_most", "value": 1}},
                  needle="unit", tab=part["name"])
            check("reported unit on pass", "add_requirement",
                  {"name": "bad_rep3",
                   "measure": {"kind": "reported", "by": "s", "unit": "mm"},
                   "bound": {"kind": "pass"}},
                  needle="omit `unit`", tab=part["name"])
            check("report_evidence stale input_hash", "report_evidence",
                  {"rows": [{"id": rep_num_id,
                             "input_hash": "0x0123456789abcdef",
                             "value": 10.0}]},
                  needle="stale", tab=part["name"])
            check("report_evidence pass on number", "report_evidence",
                  {"rows": [{"id": rep_num_id,
                             "input_hash": rep_num_hash,
                             "pass": True}]},
                  needle="report `value`", tab=part["name"])
            check("report_evidence value on verdict", "report_evidence",
                  {"rows": [{"id": rep_v_id,
                             "input_hash": rep_v_hash,
                             "value": 1.0}]},
                  needle="report `pass`", tab=part["name"])
            check("reported naming no input", "add_requirement",
                  {"name": "rep_bare",
                   "measure": {"kind": "reported", "by": "ref_script"},
                   "bound": {"kind": "pass"}},
                  needle="must name at least one document", tab=part["name"])
            check("report_evidence on non-reported kind", "report_evidence",
                  {"rows": [{"id": wall_id,
                             "input_hash": rep_num_hash,
                             "value": 3.0}]},
                  needle="not 'reported'", tab=part["name"])
            check("report_evidence second row invalid leaves first unwritten",
                  "report_evidence",
                  {"rows": [{"id": rep_v_id, "input_hash": rep_v_hash,
                             "pass": True},
                            {"id": rep_num_id, "input_hash": rep_num_hash,
                             "pass": True}]},
                  needle="report `value`", tab=part["name"])
            d.call("remove_requirement", id=rep_num_id)
            d.call("remove_requirement", id=rep_v_id)
            d.call("delete_variable", name="rep_var")
            span = {"name": "seat_bore", "min": 10, "max": 20}
            for label, params, needle in [
                    ("not in scope",
                     {"variables": [dict(span, name="seat_bor")]},
                     "variables in scope:"),
                    ("nothing reads it",
                     {"variables": [dict(span, name="unread")]},
                     "no part or assembly reads 'unread'"),
                    ("min above max",
                     {"variables": [dict(span, min=30)]}, "is above max"),
                    ("an unknown key in a variable",
                     {"variables": [dict(span, step=1)]},
                     "unknown key 'step'"),
                    ("samples", {"variables": [span], "samples": 99},
                     "`samples` is a whole number from 2 to 33"),
                    ("refine", {"variables": [span], "refine": 9},
                     "`refine` is a whole number from 0 to 8"),
                    ("over the cap",
                     {"variables": [span], "samples": 33, "max_points": 10},
                     "would run 33 points, over the cap of 10"),
                    ("a cap over the ceiling",
                     {"variables": [span], "max_points": 1000},
                     "`max_points` is a whole number from 1 to 256"),
                    ("documents not a part",
                     {"variables": [span], "documents": [occ["id"] + 999]},
                     "documents:"),
                    ("an assembly as a document",
                     {"variables": [span],
                      "documents": [next(p["id"] for p in
                                         d.call("list_parts")["parts"]
                                         if p["name"] == "Asm")]},
                     "this measure reads a part"),
                    ("no variables", {}, "needs `variables`")]:
                check(f"design_sweep {label}", "design_sweep", params,
                      needle=needle, tab=part["name"])
                check(f"design_sweep {label} (async)", "design_sweep",
                      dict(params, **{"async": True}), needle=needle,
                      tab=part["name"])
            check("design_sweep_result of no sweep", "design_sweep_result",
                  {"job": 987654}, needle="no design sweep 987654",
                  tab=part["name"])
            # optimize: the same variables, its own keys, refused before a
            # copy is written (docs/requirements/README.md#optimize).
            run = {"max_evaluations": 10, "budget_s": 30.0}
            for label, params, needle in [
                    ("without max_evaluations",
                     {"variables": [span], "budget_s": 30.0},
                     "requires `max_evaluations`"),
                    ("without budget_s",
                     {"variables": [span], "max_evaluations": 10},
                     "requires `budget_s`"),
                    ("a budget of none",
                     dict(run, variables=[span], budget_s=0),
                     "`budget_s` is seconds above 0"),
                    ("nothing reads it",
                     dict(run, variables=[dict(span, name="unread")]),
                     "no part or assembly reads 'unread'"),
                    ("a variable in two forms",
                     dict(run, variables=[dict(span, values=[10, 20])]),
                     "exactly one of"),
                    ("an unknown method",
                     dict(run, variables=[span], method="newton"),
                     "accepted: lm, grid, pattern"),
                    ("lm over a list",
                     dict(run, method="lm", variables=[
                         {"name": "seat_bore", "values": [10, 12]}]),
                     "continuous variables only"),
                    ("a grid over the cap",
                     dict(run, method="grid", max_evaluations=2, variables=[
                         {"name": "seat_bore", "values": [10, 12, 14]}]),
                     "grid has 3 combinations"),
                    ("a minimise that does not evaluate",
                     dict(run, variables=[span],
                          minimise=[{"expression": "seat_bore +"}]),
                     "minimise expression"),
                    ("a satisfy id that is not there",
                     dict(run, variables=[span], satisfy=[987654]),
                     "987654")]:
                check(f"optimize {label}", "optimize", params,
                      needle=needle, tab=part["name"])
            check("optimize_result of no search", "optimize_result",
                  {"job": 987654}, needle="987654", tab=part["name"])
            # size_members: its studies read before anything starts
            # (docs/simulation/README.md#sizing-the-members); a frame's own
            # refusals are size_members_smoke's.
            for label, params, needle in [
                    ("no studies", {"studies": []}, "non-empty list"),
                    ("a study that is not an id", {"studies": ["Twist"]},
                     "named by its id"),
                    ("an entry's unknown key",
                     {"studies": [{"sim": 1, "study": 1}]},
                     "does not take `sim`"),
                    ("a simulation that is not there",
                     {"studies": [{"simulation": "Nope", "study": 1}]},
                     "no simulation"),
                    ("no rounds", {"studies": [1], "max_rounds": 0},
                     "at least 1")]:
                check(f"size_members {label}", "size_members",
                      dict(params, apply=True), needle=needle,
                      tab=part["name"])
            check("size_members_result of no search", "size_members_result",
                  {"job": 987654}, needle="987654", tab=part["name"])

            # A table thread with another pitch is refused, never re-pitched
            # to the table's (docs/modeling/holes-and-threads.md#thread) --
            # added or modified, before anything is committed.
            d.call("set_active_part", part=part["name"])
            cylinder(d, (80, 0, 0), "z", 3.0, 12.0, name="M6 boss")
            face = next(
                {"feature_id": b["created_by"], "element": f["name"]}
                for b in d.call("list_elements")["bodies"]
                for f in b["faces"]
                if f["kind"] == "cylinder" and abs(f["radius"] - 3.0) < 1e-6)
            m6 = {"type": "Thread", "name": "M6", "face": face,
                  "designation": "M6"}
            check("thread pitch on add", "add_feature",
                  {"feature": dict(m6, pitch=1.25)},
                  needle="accepted: pitch 1 ", tab=part["name"])
            check("custom thread without a pitch", "add_feature",
                  {"feature": dict(m6, designation="boss thread")},
                  needle="needs its pitch", tab=part["name"])
            # A designation that claims a series and is not a row is refused
            # the same way, before it is stored -- not kept as a feature
            # error that get_print_process then read as "external, Ø0".
            # Both spellings: "M8 printed" was stored and "M8 printed nut"
            # refused by one path, each the other way round by another.
            for bad in ("M6 printed", "M6 printed nut"):
                check(f"thread designation {bad!r}", "add_feature",
                      {"feature": dict(m6, designation=bad)},
                      needle="not in the ISO metric thread table",
                      tab=part["name"])
            # A Cradle (docs/modeling/README.md#cradle) refused on its
            # inputs before it is stored: the boss as the block, a ball
            # inside it as the scan (removed again after).
            boss = d.call("get_state")["bodies"][-1]["created_by"]
            ball = sphere(d, (80, 0, 6), 2.0, name="Cradle scan")
            scan = d.call("get_state")["bodies"][-1]["created_by"]
            cradle = {"type": "Cradle", "target_id": boss, "tool_id": scan,
                      "clearance_mm": 0.5}
            check("cradle direction zero", "add_feature",
                  {"feature": dict(cradle, direction=[0, 0, 0])},
                  needle="non-zero", tab=part["name"])
            check("cradle past the budget", "add_feature",
                  {"feature": dict(cradle, resolution_mm=1e-4)},
                  needle="cost budget", tab=part["name"])
            check("cradle sweep not a bool", "add_feature",
                  {"feature": dict(cradle, sweep="no")},
                  needle="sweep", tab=part["name"])
            for fid in ball.get("ids", [ball["id"]]):  # the solid first
                d.call("delete_feature", feature_id=fid)
            tid = d.call("add_feature", feature=m6)["id"]
            check("thread designation on modify", "modify_feature",
                  {"feature_id": tid,
                   "feature": dict(m6, designation="M6 printed")},
                  needle="not in the ISO metric thread table",
                  tab=part["name"])
            # A material on a feature that creates no body sets nothing:
            # refused, naming the feature that made the body it modifies
            # (the clock weighed every body null this way).
            boss = face["feature_id"]
            bore = cylinder(d, (80, 0, 6), "z", 1.0, 10.0, name="M6 bore",
                            mode="cut")["id"]
            check("set_material on a cut", "set_material",
                  {"feature_id": bore, "material": "steel"},
                  needle=f"It modifies 'M6 boss', made by feature_id {boss}",
                  tab=part["name"])
            check("set_material on a thread", "set_material",
                  {"feature_id": tid, "material": "steel"},
                  needle="created no body", tab=part["name"])
            check("set_appearance on a thread", "set_appearance",
                  {"feature_id": tid, "color": [0.5, 0.5, 0.5]},
                  needle="created no body", tab=part["name"])
            check("thread pitch on modify", "modify_feature",
                  {"feature_id": tid, "feature": dict(m6, pitch=1.25)},
                  needle="accepted: pitch 1 ", tab=part["name"])
            check("thread fine pitch named", "modify_feature",
                  {"feature_id": tid,
                   "feature": dict(m6, designation="M8", pitch=1.0)},
                  needle="M8x1", tab=part["name"])

            # What the bodies refuse (Feature::WhyRefusedOn), before the
            # feature is committed (docs/modeling/README.md#refused-on-the-bodies):
            # an element named by the feature that MADE it rather than the
            # one that created its body, and a pattern of a feature that
            # made no body.
            d.call("set_active_part", part=part["name"])
            plate = next(b for b in d.call("list_elements")["bodies"]
                         if b["name"] == "Plate")
            rim = next(e["name"] for e in plate["edges"]
                       if not e.get("smooth"))
            rounded = d.call("add_feature", feature={
                "type": "Fillet", "name": "Round",
                "edges": [{"feature_id": plate["created_by"],
                           "element": rim}], "radius": 1.0})["id"]
            plate = next(b for b in d.call("list_elements")["bodies"]
                         if b["name"] == "Plate")
            by_round = next(e["name"] for e in plate["edges"]
                            if e.get("made_by") == rounded
                            and not e.get("smooth"))
            check("fillet named by made_by", "add_feature",
                  {"feature": {"type": "Fillet", "name": "Again",
                               "edges": [{"feature_id": rounded,
                                          "element": by_round}],
                               "radius": 0.5}},
                  needle=f"reference it as {{feature_id: "
                         f"{plate['created_by']}}}", tab=part["name"])
            # An element query whose count is not the one stated, one
            # without a count, and one with a key it does not take: refused
            # naming what matched / the accepted keys, nothing changed
            # (docs/modeling/README.md#selecting-by-query).
            check("a fillet query matching another count", "add_feature",
                  {"feature": {"type": "Fillet", "name": "ByQuery",
                               "radius": 0.5,
                               "edges": {"body": 0, "geometry_type": "line",
                                         "expected_count": 1}}},
                  needle="and expected_count is 1", tab=part["name"])
            check("a fillet query without a count", "add_feature",
                  {"feature": {"type": "Fillet", "name": "ByQuery",
                               "radius": 0.5,
                               "edges": {"geometry_type": "line"}}},
                  needle="needs expected_count", tab=part["name"])
            check("a fillet query with an unknown key", "add_feature",
                  {"feature": {"type": "Fillet", "name": "ByQuery",
                               "radius": 0.5,
                               "edges": {"made_bye": rounded,
                                         "expected_count": 1}}},
                  needle="takes no 'made_bye'", tab=part["name"])
            check("pattern of a fillet", "add_feature",
                  {"feature": {"type": "Pattern", "name": "Row",
                               "kind": "linear", "source_id": rounded,
                               "count": 2, "spacing": 100,
                               "axis": {"kind": "x"}}},
                  needle=f"source_id: {plate['created_by']}",
                  tab=part["name"])

            # A round too large for the rim is refused with the size that
            # fits, in a diagnostic, and changes nothing; that size, sent
            # back, builds (docs/scripting/rpc.md#structured-errors).
            # An edge the round above left sharp.
            plate = next(b for b in d.call("list_elements")["bodies"]
                         if b["name"] == "Plate")
            sharp = next(e["name"] for e in plate["edges"]
                         if not e.get("smooth")
                         and e.get("made_by") != rounded)
            too_big = {"type": "Fillet", "name": "TooBig",
                       "edges": [{"feature_id": plate["created_by"],
                                  "element": sharp}], "radius": 1000.0}
            check("a fillet that does not fit", "add_feature",
                  {"feature": too_big}, needle="does not fit",
                  tab=part["name"])
            try:
                d.request("add_feature", {"feature": too_big}, timeout=120)
                diag = None
            except Exception as e:  # noqa: BLE001
                diag = getattr(e, "diagnostic", None)
            fits = (diag or {}).get("fits") or {}
            note((diag or {}).get("code") == "does_not_fit"
                 and diag.get("param") == "radius"
                 and diag.get("observed") == 1000.0
                 and isinstance(fits.get("fits_mm"), (int, float)),
                 f"the refused fillet's diagnostic: {diag}")
            if isinstance(fits.get("fits_mm"), (int, float)):
                ok, said = call(d, "add_feature", {"feature": dict(
                    too_big, name="Fits", radius=fits["fits_mm"])})
                note(ok and said["regen"]["ok"],
                     f"the size that fits, sent back, builds: {said}")
                if ok:
                    d.call("undo")

            # Two refs on one edge, and a count sent back that is not what
            # the pick covers now: refused in the regeneration's own
            # sentence, naming the counts, nothing changed
            # (docs/modeling/toponaming.md#pick-counts).
            check("a fillet naming one edge twice", "add_feature",
                  {"feature": {"type": "Fillet", "name": "Twice",
                               "radius": 0.5,
                               "edges": [{"feature_id": plate["created_by"],
                                          "element": sharp}] * 2}},
                  needle="(2 picked) are one edge", tab=part["name"])
            stale = copy.deepcopy(next(
                f for f in d.call("get_state")["features"]
                if f["id"] == rounded))
            stale["edges"][0]["pieces"] = 2
            check("a fillet sent back with a stale count", "modify_feature",
                  {"feature_id": rounded, "feature": stale},
                  needle="was 1 of 2 pieces when picked", tab=part["name"])

            # `fit` beside `feature`, refused, changing nothing, where it
            # names no mode, names a feature with no size to reduce, or could
            # not keep its promise to store the size it built
            # (docs/modeling/README.md#reducing-on-the-call).
            check("an unknown fit", "add_feature",
                  {"feature": too_big, "fit": "smaller"},
                  needle="'fit' must be one of: exact, reduce",
                  tab=part["name"])
            fitted = {"Fillet", "Chamfer", "Shell", "Draft", "OffsetFace",
                      "Extrude", "Rib", "EdgeFlange", "Jog"}
            spec = next((f for f in d.call("get_state")["features"]
                         if f.get("type") not in fitted), None)
            note(spec is not None, "a feature with no size a search answers")
            if spec is not None:
                check(f"fit on a {spec['type']}", "modify_feature",
                      {"feature_id": spec["id"], "feature": spec,
                       "fit": "reduce"},
                      needle="'fit' applies to a Fillet, Chamfer, Shell, "
                             "Draft", tab=part["name"])
            # An offset through the plate is refused with the offset that
            # builds, and changes nothing
            # (docs/modeling/README.md#an-offset-faces-distance).
            flat = next(f["name"] for f in plate["faces"]
                        if f.get("kind") == "plane")
            check("an offset through the body", "add_feature",
                  {"feature": {"type": "OffsetFace", "name": "Through",
                               "body_id": plate["created_by"],
                               "faces": [{"feature_id": plate["created_by"],
                                          "element": flat}],
                               "distance_mm": -1000.0}},
                  needle="consumes the body", tab=part["name"])
            check("fit reduce on an expression", "add_feature",
                  {"feature": dict(too_big, radius_expr="1000"),
                   "fit": "reduce"},
                  needle="which a number would overwrite", tab=part["name"])
            # A batch with a call that draws, on an instance with no
            # renderer (smoke_app's LOBOLE_RENDERER=none): refused whole,
            # before the transaction opens, so the edit before it never
            # lands (docs/scripting/rpc.md#a-refused-call-changes-nothing).
            check("a pixel call in a batch, no renderer", "batch",
                  {"calls": [{"method": "add_feature",
                              "params": {"feature": too_big}},
                             {"method": "select_face",
                              "params": {"mesh": 0, "face": 0}}]},
                  needle="no_renderer", tab=part["name"])
            check("fit reduce in a batch", "batch",
                  {"calls": [{"method": "add_feature",
                              "params": {"feature": too_big,
                                         "fit": "reduce"}}]},
                  needle="refused inside a batch", tab=part["name"])
            # Where nothing fits: a Shell of a threaded screw's face, which
            # no wall builds (tests/fixtures/occ/shell-arc-bind-order.brep).
            screw = d.call("add_feature", feature={
                "type": "Import", "name": "Screw", "keep_origin": True,
                "path": os.path.join(HERE, "fixtures", "occ",
                                     "shell-arc-bind-order.brep")})
            screw_body = screw["id"]
            face0 = next(f["name"] for b in d.call("list_elements")["bodies"]
                         if b["created_by"] == screw_body
                         for f in b["faces"] if f["name"].endswith("/face0"))
            check("fit reduce where nothing fits", "add_feature",
                  {"feature": {"type": "Shell", "name": "Hollow",
                               "body_id": screw_body,
                               "open_faces": [{"feature_id": screw_body,
                                               "element": face0}],
                               "thickness": 0.05},
                   "fit": "reduce"},
                  needle="no wall builds", tab=part["name"])
            d.call("undo")  # the Screw
            note(screw["regen"]["ok"], f"the screw imports: {screw}")

            # A section cut on a datum that is not there: add_section added
            # the cut and update_section applied base_plane, each before
            # refusing the plane_id. Both now check first.
            d.call("set_active_part", part=part["name"])

            def sections():
                return d.call("list_sections")["sections"]
            cuts = sections()
            check("add_section on no datum", "add_section",
                  {"base_plane": "xz", "plane_id": 987654},
                  needle="no feature with that id", tab=part["name"])
            note(sections() == cuts,
                 f"add_section left a cut under a refusal: {sections()}")
            cut = d.call("add_section", base_plane="xy", offset=1.0)["id"]
            cuts = sections()
            check("update_section on no datum", "update_section",
                  {"id": cut, "base_plane": "yz", "offset": 2.0,
                   "plane_id": 987654},
                  needle="no feature with that id", tab=part["name"])
            note(sections() == cuts,
                 f"update_section changed the cut under a refusal: "
                 f"{cuts} -> {sections()}")
            d.call("remove_section", id=cut)

            # The single-call rollback: a handler that edited and THEN
            # refused leaves nothing behind -- part, job.
            d.call("set_active_part", part=part["name"])
            feats = d.call("get_state")["features"]
            last = feats[-1]["id"]
            check("part rollback", "delete_feature",
                  {"feature_id": last, "index": 0},
                  needle="rolled back", tab=part["name"])
            note(d.call("get_state")["features"][-1]["id"] == last,
                 "delete_feature deleted a feature under a refusal")
            # An assembly edit that snapshotted before it refused.
            check("assembly rollback", "set_occurrence_transform",
                  {"id": 1, "transform": {"position": "not a point"}},
                  needle="rolled back", tab="Asm")
            if cam:
                check("job rollback", "set_cam_setup",
                      {"id": setup, "name": "Renamed",
                       "post": "no-such-post"},
                      needle="rolled back", tab="Job")
                names = [s["name"] for s in
                         d.call("list_cam_setups")["setups"]]
                note("Renamed" not in names,
                     f"set_cam_setup renamed the setup under a refusal: "
                     f"{names}")
                # finish_stock is left FOR a finishing pass: without a
                # finish_tool the save dropped it (the reader refuses it in
                # a file), so the call refuses it, naming what it needs.
                ops = [o for s in d.call("list_cam_setups")["setups"]
                       if s["id"] == setup for o in s["operations"]]
                check("finish_stock without finish_tool", "add_cam_op",
                      {"setup": setup, "type": "profile", "top_z": 21.0,
                       "bottom_z": 0.0, "finish_stock": 0.3},
                      needle="set finish_tool", tab="Job")
                check("finish_stock without finish_tool on set_cam_op",
                      "set_cam_op",
                      {"id": ops[0]["id"], "name": "Restocked",
                       "finish_stock": 0.3},
                      needle="set finish_tool", tab="Job")
                after = [o for s in d.call("list_cam_setups")["setups"]
                         if s["id"] == setup for o in s["operations"]]
                note(after == ops,
                     f"a refused finish_stock changed the operations: "
                     f"{ops} -> {after}")

            # CalculiX (docs/simulation/README.md#calculix): each refused
            # before anything starts -- no job, no run directory, no file.
            d.call("set_active_part", part=part["name"])
            static = d.call("add_study", name="On CalculiX")["id"]
            modal = d.call("add_study", name="Modes", type="modal")["id"]
            # A solid's modes: CalculiX runs a shell model's.
            body0 = d.call("list_elements")["bodies"][0]
            d.call("set_material", feature_id=body0["created_by"],
                   material="steel")
            d.call("add_load", study=modal, type="fixed",
                   face={"feature_id": body0["created_by"],
                         "element": body0["faces"][0]["name"]})
            d.call("set_study", id=modal, solver="calculix")
            check("calculix on a solid's modal study", "run_study",
                  {"id": modal}, needle="solved in-house", tab=part["name"])
            d.call("set_study", id=modal, solver="auto")
            check("a solver that is none", "set_study",
                  {"id": static, "solver": "ccx"},
                  needle="auto, in_house, calculix", tab=part["name"])
            check("timeout_s on an in-house study", "run_study",
                  {"id": static, "timeout_s": 5},
                  needle="timeout_s bounds a CalculiX run", tab=part["name"])
            check("a deck into no folder", "export_study_inp",
                  {"id": static, "path": path(os.path.join("no", "x.inp"))},
                  needle="does not exist", tab=part["name"])
            check("a deck of a modal study", "export_study_inp",
                  {"id": modal, "path": path("m.inp")},
                  needle="static, buckling or thermal", tab=part["name"])
            d.call("set_study", id=static, solver="calculix")
            d.call("set_settings",
                   calculix_path=os.path.join(work, "no-ccx-here"))
            check("no ccx", "run_study", {"id": static},
                  needle="sudo apt install calculix-ccx", tab=part["name"])
            check("no ccx, async", "run_study", {"id": static, "async": True},
                  needle="calculix_path setting", tab=part["name"])
            d.call("set_settings", calculix_path="")
            d.call("remove_study", id=modal)
            d.call("remove_study", id=static)
            # Buckling (docs/simulation/README.md#buckling): a factor scales
            # one load set.
            buck = d.call("add_study", name="Buckle", type="buckling")["id"]
            check("load cases on a buckling study", "set_study",
                  {"id": buck, "load_cases": [{"name": "a"}]},
                  needle="takes no load cases", tab=part["name"])
            check("an analysis that is none", "add_study",
                  {"type": "bucking"},
                  needle="static, modal, topology, buckling", tab=part["name"])
            d.call("remove_study", id=buck)
            # Beam studies (docs/simulation/README.md#beam-studies): what the
            # model does not take, and a point with no frame to land on.
            check("a modal beam study", "add_study",
                  {"model": "beam", "type": "modal"},
                  needle="a beam study is static", tab=part["name"])
            check("a model that is none", "add_study", {"model": "truss"},
                  needle="solid, beam", tab=part["name"])
            beam = d.call("add_study", name="Beams", model="beam")["id"]
            check("a face load on a beam study", "add_load",
                  {"study": beam, "type": "pressure", "point_mm": [0, 0, 0]},
                  needle="a beam study takes", tab=part["name"])
            check("a beam load with no tube to land on", "add_load",
                  {"study": beam, "type": "fixed", "point_mm": [0, 0, 0]},
                  needle="no tube members", tab=part["name"])
            check("converge on a beam study", "run_study",
                  {"id": beam, "converge": "always"},
                  needle="no mesh to refine", tab=part["name"])
            d.call("remove_study", id=beam)
            pin = d.call("add_study", name="Solid pins")["id"]
            check("a beam load on a solid study", "add_load",
                  {"study": pin, "type": "pinned", "point_mm": [0, 0, 0]},
                  needle="a beam study's", tab=part["name"])
            d.call("remove_study", id=pin)
            # Nonlinear (docs/simulation/README.md#nonlinear-static): what a
            # study cannot take is refused by set_study, and a run that stops
            # converging is refused with the load it reached, nothing stored.
            nl = d.call("add_study", name="Nonlinear")["id"]
            large = {"large_deformation": True}
            check("a nonlinear study in-house", "set_study",
                  {"id": nl, "solver": "in_house", "nonlinear": large},
                  needle="in-house solver is linear", tab=part["name"])
            check("nonlinear without large_deformation", "set_study",
                  {"id": nl, "nonlinear": {"snap_through": True}},
                  needle="large_deformation: true", tab=part["name"])
            check("a nonlinear key that is none", "set_study",
                  {"id": nl, "nonlinear": {"large_deformation": True,
                                           "riks": True}},
                  needle="has no key 'riks'", tab=part["name"])
            check("nonlinear on a modal study", "set_study",
                  {"id": nl, "type": "modal", "nonlinear": large},
                  needle="a static study's", tab=part["name"])
            check("nonlinear with load cases", "set_study",
                  {"id": nl, "nonlinear": large,
                   "load_cases": [{"name": "a"}]},
                  needle="takes no load cases", tab=part["name"])
            d.call("set_study", id=nl, mesh_size=5.0,
                   nonlinear={"large_deformation": True,
                              "snap_through": True})
            check("in_house on a nonlinear study", "set_study",
                  {"id": nl, "solver": "in_house"},
                  needle="in-house solver is linear", tab=part["name"])
            check("converge always on a snap-through run", "run_study",
                  {"id": nl, "converge": "always"},
                  needle="peak load factor", tab=part["name"])
            d.call("set_study", id=nl, nonlinear=large)
            cube = [b for b in d.call("list_elements")["bodies"]
                    if b["name"] == "Cube"][0]

            def face(sign):
                return {"feature_id": cube["created_by"],
                        "element": [f["name"] for f in cube["faces"]
                                    if abs(f["normal"][2] - sign) < 1e-6][0]}
            d.call("set_material", feature_id=cube["created_by"],
                   material="steel")
            d.call("add_load", study=nl, type="fixed", face=face(-1.0))
            d.call("add_load", study=nl, type="force", face=face(1.0),
                   magnitude=100.0, direction=[1, 0, 0])
            stalls = os.path.join(work, "stalling-ccx")
            with open(stalls, "w") as f:
                f.write(STALLING_CCX)
            os.chmod(stalls, 0o755)
            d.call("set_settings", calculix_path=stalls)
            if mesher:
                check("a nonlinear run that stops converging", "run_study",
                      {"id": nl},
                      needle="stopped converging at 40 % of the load",
                      tab=part["name"])
            listed = [x for x in d.call("list_studies")["studies"]
                      if x["id"] == nl][0]
            note(not listed["has_results"],
                 f"a refused nonlinear run stored a result: {listed}")
            d.call("set_settings", calculix_path="")
            # Plasticity (docs/simulation/README.md#plasticity): refused
            # where nonlinear is, and on a material with no hardening curve
            # -- never run perfectly plastic.
            plastic = {"plasticity": True}
            check("a plastic study in-house", "set_study",
                  {"id": nl, "solver": "in_house", "nonlinear": plastic},
                  needle="a plastic study solves on CalculiX",
                  tab=part["name"])
            check("plasticity on a modal study", "set_study",
                  {"id": nl, "type": "modal", "nonlinear": plastic},
                  needle="a static study's", tab=part["name"])
            check("plasticity with load cases", "set_study",
                  {"id": nl, "nonlinear": plastic,
                   "load_cases": [{"name": "a"}]},
                  needle="takes no load cases", tab=part["name"])
            check("plasticity that is not a flag", "set_study",
                  {"id": nl, "nonlinear": {"plasticity": "yes"}},
                  needle="plasticity is true or false", tab=part["name"])
            d.call("set_study", id=nl, nonlinear=plastic)
            check("converge always on a plastic run", "run_study",
                  {"id": nl, "converge": "always"},
                  needle="plastic strain", tab=part["name"])
            d.call("set_material", feature_id=cube["created_by"],
                   material="pla")
            # A ccx is there (the stand-in), so the material is what refuses.
            d.call("set_settings", calculix_path=stalls)
            check("a plastic run on a material with no hardening curve",
                  "run_study", {"id": nl},
                  needle="has no hardening curve", tab=part["name"])
            d.call("set_settings", calculix_path="")
            listed = [x for x in d.call("list_studies")["studies"]
                      if x["id"] == nl][0]
            note(not listed["has_results"],
                 f"a refused plastic run stored a result: {listed}")
            d.call("set_material", feature_id=cube["created_by"],
                   material="steel")
            d.call("remove_study", id=nl)
            # A bearing load, a free-free study and what a result keeps
            # (docs/simulation/README.md#bearing-loads, #free-free-modes,
            # #a-full-result): each refused naming what is accepted.
            five = d.call("add_study", name="Five")["id"]
            check("a keep that is none", "set_study",
                  {"id": five, "keep": "whole"}, needle="surface, full",
                  tab=part["name"])
            check("free on a static study", "set_study",
                  {"id": five, "free": True}, needle="modal study's",
                  tab=part["name"])
            bearing = {"study": five, "type": "bearing", "face": face(1.0),
                       "force_n": 10.0, "direction": [1, 0, 0]}
            check("a bearing load on a flat face", "add_load", bearing,
                  needle="not cylindrical", tab=part["name"])
            check("a bearing load given a magnitude", "add_load",
                  {**bearing, "magnitude": 10.0}, needle="force_n",
                  tab=part["name"])
            check("a bearing load with no direction", "add_load",
                  {k: v for k, v in bearing.items() if k != "direction"},
                  needle="needs `direction`", tab=part["name"])
            hanging = d.call("add_study", name="Hanging",
                             type="modal")["id"]
            d.call("set_study", id=hanging, free=True)
            check("a support on a free-free study", "add_load",
                  {"study": hanging, "type": "fixed", "face": face(-1.0)},
                  needle="free-free", tab=part["name"])
            check("a free-free study made static", "set_study",
                  {"id": hanging, "type": "static"}, needle="free: false",
                  tab=part["name"])
            d.call("remove_study", id=hanging)
            d.call("remove_study", id=five)
            # Thermal (docs/simulation/README.md#thermal): each refused by
            # the call that says it, naming what is accepted; nothing is
            # defaulted.
            heat = d.call("add_study", name="Heat", type="thermal")["id"]
            hot = {"study": heat, "face": face(1.0)}
            check("a thermal load type that is none", "add_load",
                  dict(hot, type="heat"), needle="heat_flux, convection",
                  tab=part["name"])
            check("a thermal key that is none", "add_load",
                  dict(hot, type="temperature", temperature_c=20.0,
                       emissivity=0.9),
                  needle="emissivity", tab=part["name"])
            check("a structural load on a thermal study", "add_load",
                  dict(hot, type="force", magnitude=10.0),
                  needle="a structural load", tab=part["name"])
            check("a temperature below absolute zero", "add_load",
                  dict(hot, type="temperature", temperature_c=-300.0),
                  needle="absolute zero", tab=part["name"])
            check("both power_w and flux_w_m2", "add_load",
                  dict(hot, type="heat_flux", power_w=1.0, flux_w_m2=5.0),
                  needle="exactly one", tab=part["name"])
            check("a convection without its film coefficient", "add_load",
                  dict(hot, type="convection", ambient_c=20.0),
                  needle="film_w_m2k", tab=part["name"])
            check("load cases on a thermal study", "set_study",
                  {"id": heat, "load_cases": [{"name": "a"}]},
                  needle="takes no load cases", tab=part["name"])
            stat = d.call("add_study", name="Expanded")["id"]
            check("a thermal load on a static study", "add_load",
                  {"study": stat, "face": face(1.0), "type": "temperature",
                   "temperature_c": 20.0},
                  needle="study of type thermal", tab=part["name"])
            modes = d.call("add_study", name="Modes", type="modal")["id"]
            check("thermal_load on a modal study", "set_study",
                  {"id": modes, "thermal_load": {"uniform_c": 50.0,
                                                 "stress_free_c": 20.0}},
                  needle="a static study's", tab=part["name"])
            d.call("remove_study", id=modes)
            buckle = d.call("add_study", name="Buckle", type="buckling")["id"]
            check("thermal_load on a buckling study", "set_study",
                  {"id": buckle, "thermal_load": {"uniform_c": 50.0,
                                                  "stress_free_c": 20.0}},
                  needle="thermal buckling", tab=part["name"])
            d.call("remove_study", id=buckle)
            check("a uniform thermal_load without stress_free_c", "set_study",
                  {"id": stat, "thermal_load": {"uniform_c": 50.0}},
                  needle="stress_free_c", tab=part["name"])
            check("a thermal field without stress_free_c", "set_study",
                  {"id": stat, "thermal_load": {"field_c": "20 + z_mm"}},
                  needle="stress_free_c", tab=part["name"])
            check("a thermal field that does not parse", "set_study",
                  {"id": stat, "thermal_load": {"field_c": "20 + (z_mm",
                                                "stress_free_c": 20.0}},
                  needle="field_c '20 + (z_mm'", tab=part["name"])
            check("a thermal field of a name that is nothing", "set_study",
                  {"id": stat, "thermal_load": {"field_c": "20 + r_mm",
                                                "stress_free_c": 20.0}},
                  needle="unknown variable 'r_mm'", tab=part["name"])
            check("a thermal field beside a uniform temperature", "set_study",
                  {"id": stat, "thermal_load": {"field_c": "20 + z_mm",
                                                "uniform_c": 50.0,
                                                "stress_free_c": 20.0}},
                  needle="EITHER", tab=part["name"])
            check("a surface a shell does not have", "sample_study",
                  {"id": stat, "at_mm": [0, 0, 0], "surface": "outer"},
                  needle="worst, top, mid or bottom", tab=part["name"])
            check("thermal_load from a study that is not thermal",
                  "set_study", {"id": stat, "thermal_load": {"from_study": stat}},
                  needle="not a thermal study", tab=part["name"])
            d.call("add_load", study=heat, type="temperature", face=face(1.0),
                   temperature_c=80.0)
            check("thermal_load whose stress-free temperature cannot be "
                  "derived", "set_study",
                  {"id": stat, "thermal_load": {"from_study": heat}},
                  needle="stress_free_c", tab=part["name"])
            d.call("set_material", feature_id=cube["created_by"],
                   material="copper")
            check("a thermal run on a material with no conductivity",
                  "run_study", {"id": heat},
                  needle="aluminum_6061_t6", tab=part["name"])
            d.call("set_material", feature_id=cube["created_by"],
                   material="steel")
            d.call("remove_study", id=heat)
            heat = d.call("add_study", name="Heat", type="thermal")["id"]
            d.call("add_load", study=heat, type="heat_flux", face=face(1.0),
                   power_w=1.0)
            check("a body whose heat has nowhere to go", "run_study",
                  {"id": heat}, needle="nowhere to go", tab=part["name"])
            d.call("remove_study", id=heat)
            d.call("remove_study", id=stat)
            # An assembly takes a uniform thermal load only
            # (docs/simulation/README.md#a-thermal-load-on-an-assembly).
            d.call("set_active_part", part="Asm")
            ast = d.call("add_study", name="Heated")["id"]
            check("a thermal study on an assembly", "set_study",
                  {"id": ast, "type": "thermal"},
                  needle="does not solve heat", tab="Asm")
            check("thermal_load from_study on an assembly", "set_study",
                  {"id": ast, "thermal_load": {"from_study": ast}},
                  needle="uniform", tab="Asm")
            check("a thermal field on an assembly", "set_study",
                  {"id": ast, "thermal_load": {"field_c": "20 + z_mm",
                                               "stress_free_c": 20.0}},
                  needle="one part's frame", tab="Asm")
            check("probe_study on an assembly without its occurrence",
                  "probe_study", {"id": ast, "face": "1/face0"},
                  needle="needs `occurrence`", tab="Asm")
            d.call("set_active_part", part="Asm")
            d.call("remove_study", id=ast)
            check("generic aluminium", "set_material",
                  {"feature_id": cube["created_by"], "material": "aluminum"},
                  needle="aluminum_6061_t6", tab=part["name"])
            # Contact (docs/simulation/README.md#contact): refused where a
            # nonlinear study is -- in-house, another analysis, load cases
            # -- and with what only a contact says: a curved face on the
            # ground, a negative friction, a pin beside it.
            ct = d.call("add_study", name="Contact")["id"]
            check("a contact on the ground", "add_load",
                  {"study": ct, "type": "contact", "face": face(-1.0)},
                  must_refuse=False, tab=part["name"])
            listed = [x for x in d.call("list_studies")["studies"]
                      if x["id"] == ct][0]
            rest = [ld for ld in listed["loads"]
                    if ld["type"] == "contact"][0]["id"]
            check("in_house on a contact study", "set_study",
                  {"id": ct, "solver": "in_house"},
                  needle="a study with a contact solves on CalculiX",
                  tab=part["name"])
            check("a contact study made modal", "set_study",
                  {"id": ct, "type": "modal"},
                  needle="a contact is a static study's", tab=part["name"])
            check("load cases on a contact study", "set_study",
                  {"id": ct, "load_cases": [{"name": "a"}]},
                  needle="takes no load cases", tab=part["name"])
            check("converge always on a contact study", "run_study",
                  {"id": ct, "converge": "always"},
                  needle="converge: always", tab=part["name"])
            check("snap-through on a contact study", "set_study",
                  {"id": ct, "nonlinear": {"large_deformation": True,
                                           "snap_through": True}},
                  needle="cannot hold a contact", tab=part["name"])
            check("a negative friction", "add_load",
                  {"study": ct, "type": "contact", "face": face(1.0),
                   "friction": -0.2},
                  needle="friction is a coefficient", tab=part["name"])
            check("a contact with a magnitude", "add_load",
                  {"study": ct, "type": "contact", "face": face(1.0),
                   "magnitude": 3.0},
                  needle="does not take `magnitude`", tab=part["name"])
            check("friction on a fixed support", "add_load",
                  {"study": ct, "type": "fixed", "face": face(1.0),
                   "friction": 0.3},
                  needle="does not take `friction`", tab=part["name"])
            check("contact_with on a part study", "add_load",
                  {"study": ct, "type": "contact", "contact_with": 1},
                  needle="assembly study", tab=part["name"])
            d.call("remove_load", study=ct, id=rest)
            mod = d.call("add_study", name="Contact modes", type="modal")["id"]
            check("a contact on a modal study", "add_load",
                  {"study": mod, "type": "contact", "face": face(-1.0)},
                  needle="a contact is a static study's", tab=part["name"])
            ih = d.call("add_study", name="In-house")["id"]
            d.call("set_study", id=ih, solver="in_house")
            check("a contact on an in-house study", "add_load",
                  {"study": ih, "type": "contact", "face": face(-1.0)},
                  needle="a study with a contact solves on CalculiX",
                  tab=part["name"])
            for sid in (ct, mod, ih):
                d.call("remove_study", id=sid)

            # Routes (docs/assemblies/routing.md): a route that cannot be
            # built where its parts stand is refused before its part's tab,
            # its occurrence or its undo step exists.
            rocc = occ["id"]
            vias = [{"via": {"occurrence": rocc, "point_mm": pt}}
                    for pt in ([0, 0, 0], [30, 0, 0], [30, 0.5, 0])]
            line = {"od_mm": 4.75, "wall_mm": 0.7, "min_bend_radius_mm": 10.0}
            check("a hard line too tight for its former", "add_route",
                  dict(line, kind="rigid", nodes=vias), needle="former",
                  tab="Asm")
            check("a hose cut shorter than it reaches", "add_route",
                  {"kind": "hose", "nodes": vias[:2],
                   "type": "brake_hose_3_ptfe", "fixed_length_mm": 10.0},
                  needle="does_not_reach", tab="Asm")
            check("slack on a hard line", "add_route",
                  dict(line, kind="rigid", nodes=vias[:2], slack_pct=5.0),
                  needle="slack_pct", tab="Asm")
            check("a stop on no frame", "add_route",
                  {"kind": "rigid", "type": "brake_tube_4_75_cunifer",
                   "nodes": [{"stop": {"occurrence": rocc, "frame": "Nope"}},
                             vias[1]]}, needle="no Frame", tab="Asm")
            check("a section without its minimum bend", "add_route",
                  {"kind": "rigid", "nodes": vias[:2], "od_mm": 4.75,
                   "wall_mm": 0.7}, needle="min_bend", tab="Asm")
            check("a type that is not in the library", "add_route",
                  {"kind": "rigid", "nodes": vias[:2],
                   "type": "brake_tube_cunifer"},
                  needle="brake_tube_4_75_cunifer", tab="Asm")
            d.call("set_active_part", part="Asm")
            rt = d.call("add_route", kind="hose", nodes=vias[:2],
                        type="brake_hose_3_ptfe")["id"]
            check("a node after a route's last", "insert_route_node",
                  {"route": rt, "node": vias[2], "after": 2},
                  needle="last", tab="Asm")
            check("a node after one the route has not", "insert_route_node",
                  {"route": rt, "node": vias[2], "after": 9},
                  needle="no node 9", tab="Asm")
            # Stages 1 & 3 refusals: bad spans and invalid swivel_deg / about.
            d.call("set_active_part", part=part["name"])
            for fname, orig, zax in (("P1", [0, 0, 0], [1, 0, 0]),
                                     ("P2", [10, 0, 0], [1, 0, 0]),
                                     ("P3", [20, 0, 0], [-1, 0, 0])):
                d.call("add_feature",
                       feature={"type": "Frame", "name": fname,
                                "kind": "explicit", "origin": orig,
                                "z_axis": zax, "x_axis": [0, 0, 1]})
            d.call("set_active_part", part="Asm")
            stops3 = [{"stop": {"occurrence": rocc, "frame": "P1"}},
                      {"stop": {"occurrence": rocc, "frame": "P2"}},
                      {"stop": {"occurrence": rocc, "frame": "P3"}}]
            check("spans across non-consecutive stops", "add_route",
                  {"kind": "hose", "nodes": stops3,
                   "type": "brake_hose_3_ptfe",
                   "spans": [{"from": 1, "to": 3, "slack_pct": 10.0}]},
                  needle="consecutive", tab="Asm")
            check("swivel_deg over 90 without about", "add_route",
                  {"kind": "hose",
                   "nodes": [{"stop": {"occurrence": rocc, "frame": "P1",
                                       "swivel_deg": 120.0}},
                             {"stop": {"occurrence": rocc, "frame": "P3"}}],
                   "type": "brake_hose_3_ptfe"},
                  needle="about", tab="Asm")
            check("swivel about axis z", "add_route",
                  {"kind": "hose",
                   "nodes": [{"stop": {"occurrence": rocc, "frame": "P1",
                                       "swivel_deg": 45.0, "about": "z"}},
                             {"stop": {"occurrence": rocc, "frame": "P3"}}],
                   "type": "brake_hose_3_ptfe"},
                  needle="about", tab="Asm")
            # A route with a stated span: new nodes it no longer fits, and
            # a stop inserted inside it, are refused naming it -- the span
            # is never dropped quietly.
            d.call("set_active_part", part=part["name"])
            for fname, orig, zax in (("Q1", [0, 40, 0], [1, 0, 0]),
                                     ("Q2", [80, 40, 0], [1, 0, 0]),
                                     ("Q3", [200, 100, 0], [-1, 0, 0]),
                                     ("Q4", [140, 70, 0], [1, 0, 0])):
                d.call("add_feature",
                       feature={"type": "Frame", "name": fname,
                                "kind": "explicit", "origin": orig,
                                "z_axis": zax, "x_axis": [0, 0, 1]})
            d.call("set_active_part", part="Asm")
            q = [{"stop": {"occurrence": rocc, "frame": f}}
                 for f in ("Q1", "Q2", "Q3", "Q4")]
            sp = d.call("add_route", kind="hose", nodes=q[:3],
                        type="brake_hose_3_ptfe",
                        spans=[{"from": 2, "to": 3, "slack_pct": 10.0}])["id"]
            check("new nodes a stated span no longer fits", "set_route",
                  {"route": sp, "nodes": [q[0], q[2]]},
                  needle="spans", tab="Asm")
            check("a stop inserted inside a stated span",
                  "insert_route_node",
                  {"route": sp, "node": q[3], "after": 2},
                  needle="stated span", tab="Asm")
            # Clip sites (docs/assemblies/routing.md#clip-sites): a run
            # with no spacing stated anywhere, and a clip with no seat, place
            # nothing.
            clip = {"part": part["name"], "frame": "P1", "seat": "P2"}
            check("clips at no spacing", "clip_route",
                  {"route": rt, "clip": clip, "on": [rocc]},
                  needle="max_unsupported_mm", tab="Asm")
            check("a clip with no seat", "clip_route",
                  {"route": rt, "clip": {"part": part["name"], "frame": "P1"},
                   "on": [rocc], "spacing_mm": 10.0},
                  needle="seat", tab="Asm")
            d.call("remove_route", route=sp)
            d.call("set_active_part", part="Asm")
            d.call("remove_route", route=rt)

            # Sight (ray_cast & line_of_sight): refusals before casting leave
            # the world untouched.
            check("ray_cast both direction and to_mm", "ray_cast",
                  {"origin_mm": [0, 0, 0], "direction": [1, 0, 0],
                   "to_mm": [10, 0, 0]},
                  needle="not both", tab="Asm")
            check("ray_cast unknown ignore", "ray_cast",
                  {"origin_mm": [0, 0, 0], "direction": [1, 0, 0],
                   "ignore": ["NoSuchOccurrence"]},
                  needle="not found", tab="Asm")
            check("line_of_sight unknown occurrence", "line_of_sight",
                  {"from": {"occurrence": "NoSuchOccurrence"},
                   "to": {"points_mm": [[0, 0, 0]]}, "expect": "clear"},
                  needle="not found", tab="Asm")
            check("line_of_sight by with expect clear", "line_of_sight",
                  {"from": {"points_mm": [[0, 0, 0]]},
                   "to": {"points_mm": [[10, 0, 0]]}, "expect": "clear",
                   "by": [rocc]},
                  needle="only accepted when expect is 'blocked'", tab="Asm")
            check("line_of_sight empty by with blocked", "line_of_sight",
                  {"from": {"points_mm": [[0, 0, 0]]},
                   "to": {"points_mm": [[10, 0, 0]]}, "expect": "blocked"},
                  needle="requires non-empty 'by'", tab="Asm")
            check("ray_cast on part tab", "ray_cast",
                  {"origin_mm": [0, 0, 0], "direction": [1, 0, 0]},
                  needle="assembly tab", tab=part["name"])
            check("line_of_sight on part tab", "line_of_sight",
                  {"from": {"points_mm": [[0, 0, 0]]},
                   "to": {"points_mm": [[10, 0, 0]]}, "expect": "clear"},
                  needle="assembly tab", tab=part["name"])

            # Connectors by point (`at_mm`) and joining sets: every refusal
            # leaves the assembly untouched.
            check("add_mate at_mm off the part", "add_mate",
                  {"type": "fastened",
                   "a": {"occurrence": rocc, "at_mm": [1000, 0, 0]},
                   "b": {"occurrence": rocc, "at_mm": [20, 15, 20]}},
                  needle="mm", tab="Asm")
            check("add_mate at_mm on an edge without toward", "add_mate",
                  {"type": "fastened",
                   "a": {"occurrence": rocc, "at_mm": [40, 15, 20]},
                   "b": {"occurrence": rocc, "at_mm": [20, 15, 20]}},
                  needle="toward", tab="Asm")
            check("add_mate at_mm with zero toward", "add_mate",
                  {"type": "fastened",
                   "a": {"occurrence": rocc, "at_mm": [40, 15, 20],
                         "toward": [0, 0, 0]},
                   "b": {"occurrence": rocc, "at_mm": [20, 15, 20]}},
                  needle="non-zero", tab="Asm")
            check("add_mate joint empty set", "add_mate",
                  {"joint": {"kind": "weld"}, "a": []},
                  needle="non-empty list", tab="Asm")
            check("add_mate joint unknown path in set", "add_mate",
                  {"joint": {"kind": "weld"}, "a": ["NoSuchOccurrence"]},
                  needle="names no part", tab="Asm")
            check("add_mate per_body without a set", "add_mate",
                  {"joint": {"kind": "weld"},
                   "a": {"occurrence": rocc}, "b": {"occurrence": rocc},
                   "per_body": True},
                  needle="list", tab="Asm")
            check("add_mate joint self-join on same leaf", "add_mate",
                  {"joint": {"kind": "weld"}, "a": [rocc]},
                  needle="needs at least two", tab="Asm")

            # fit_fastener {through} / {along} refusals leave all parts and
            # the assembly untouched.
            check("fit_fastener through and rim mutually exclusive",
                  "fit_fastener",
                  {"through": {"occurrence": rocc, "at_mm": [20, 15, 20]},
                   "rim": {"occurrence": rocc,
                           "element": {"feature_id": 1, "element": "e"}},
                   "size": "M6"},
                  needle="exactly one", tab="Asm")
            check("fit_fastener through unknown fit", "fit_fastener",
                  {"through": {"occurrence": rocc, "at_mm": [20, 15, 20]},
                   "size": "M6", "holes": "drill", "fit": "tight"},
                  needle="fit", tab="Asm")
            check("fit_fastener through point off part", "fit_fastener",
                  {"through": {"occurrence": rocc, "at_mm": [999, 0, 0]},
                   "size": "M6", "holes": "drill"},
                  needle="mm", tab="Asm")
            check("fit_fastener along missing pitch and count", "fit_fastener",
                  {"along": {"occurrence": rocc,
                             "face": {"feature_id": 1, "element": "top"}},
                   "size": "M6"},
                  needle="pitch_mm", tab="Asm")
            check("fit_fastener along without holes", "fit_fastener",
                  {"along": {"occurrence": rocc, "pitch_mm": 20.0,
                             "face": {"feature_id": 1, "element": "top"}},
                   "size": "M6"},
                  needle="holes", tab="Asm")
            check("fit_fastener through fit with nothing to drill",
                  "fit_fastener",
                  {"through": {"occurrence": rocc, "at_mm": [20, 15, 20]},
                   "size": "M6", "holes": "require", "fit": "close"},
                  needle="`fit`", tab="Asm")

            if problems:
                print("refused_calls_smoke: FAILED")
                for p in problems:
                    print("  - " + p)
                return 1
            print(f"refused_calls_smoke: {swept} methods refuse an unknown "
                  f"key first; {typed} wrong-type calls over {len(tabs)} "
                  f"tabs, {variants} variants of {len(baselines)} "
                  f"outside-the-document calls -- every refusal changed "
                  f"nothing")
            return 0
    finally:
        os.chdir(HERE)
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
