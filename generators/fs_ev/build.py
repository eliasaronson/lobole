# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The Formula Student EV, every stage in order, and the rules report.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port>'
    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car'
    tools/nix-run 'python3 generators/fs_ev/build.py --only report'

Runs frame, suspension, corner, accumulator, controls, aero, the car's chain
(car_parts .. car_present, then car: README "The car's stages"), equipment
and systems via ``lobole.stages.Pipeline``. Each stage is skipped when its
traced module closure and upstream stage hashes have not changed since its
last receipt; `--force` runs anyway.

Writes scratch/fs_ev/fs_ev.json (the pipeline summary, per-stage headlines,
car targets and rules summary) and the rules report,
scratch/fs_ev/rules_report.md and rules_report.json.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
PY = os.path.join(ROOT, "python")
for _p in (HERE, PY):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import fs_spec as S  # noqa: E402
from lobole import stages  # noqa: E402
from stage_frame import check_frame  # noqa: E402

OUT = S.out_dir()
NAMES = [
    "frame",
    "suspension",
    "corner",
    "accumulator",
    "controls",
    "aero",
    "car_loads",
    "car",
    "equipment",
    "systems",
]
UNCHECKED = "unchecked (studies not run)"
CAR_SUBSTAGES = ("car_parts", "car_assemble", "car_mount", "car_joints",
                 "car_mass", "car_dynamics", "car_checks", "car_rules",
                 "car_present")


def _digest(data):
    import hashlib
    return hashlib.sha256(json.dumps(data, sort_keys=True, default=str)
                          .encode()).hexdigest()

def _thermal_inputs():
    """What fs_laptime reads of the car beyond its code (EV 5.8.4's hottest
    cell depends on it): fs_laptime.external_inputs."""
    import fs_laptime as LT
    return {"thermal": _digest(LT.external_inputs())}


def _laptime_inputs():
    """What fs_laptime reads besides its code, less the scoring
    assumptions it writes itself (laptime.json's own, which would key it
    on its last run)."""
    import fs_laptime as LT
    ins = LT.external_inputs()
    ins.pop("scoring_assumptions", None)
    return {"inputs": _digest(ins)}


def build_pipeline(out_dir=None):
    """Build and return the fs_ev ``Pipeline``."""
    out = out_dir or S.out_dir()
    p = stages.Pipeline("fs_ev", out=out, roots=("..",))
    p.stage("frame", script="stage_frame.py", saves="frame.lob",
            cap_s=1800, check=check_frame)
    p.stage("suspension", script="stage_suspension.py", saves="suspension.lob",
            cap_s=1800)
    p.stage("corner", script="stage_corner.py", after=("suspension",),
            saves="corner.lob", cap_s=3600)
    # the cells' heating reads the car the later stages weigh (car_mass),
    # the aero and the dynamics: their values are the stage's params, so a
    # heavier car reruns it (its project unchanged stops the chain there)
    p.stage("accumulator", script="stage_accumulator.py",
            saves="accumulator.lob", cap_s=2400, params=_thermal_inputs)
    p.stage("controls", script="stage_controls.py", after=("corner",),
            saves="controls.lob", cap_s=1800)
    p.stage("aero", script="stage_aero.py", saves="aero.lob", cap_s=3600)
    # the car: a chain of sub-stages, each opening the project the one
    # before saved, so an edit reruns only the steps that read it and a
    # step that rebuilds the same project stops the chain (README: the
    # car's stages)
    p.stage("car_parts", script="stage_car_parts.py",
            after=("frame", "suspension", "corner",
                   "accumulator", "controls", "aero"),
            saves="cache/car_parts.lob", cap_s=2400)
    p.stage("car_assemble", script="stage_car_assemble.py",
            after=("car_parts",), saves="cache/car_premount.lob", cap_s=900)
    p.stage("car_mount", script="stage_car_mount.py",
            after=("car_assemble",), saves="cache/car_mount.lob", cap_s=1800)
    p.stage("car_joints", script="stage_car_joints.py",
            after=("car_mount",), saves="cache/car_joints.lob", cap_s=1800)
    # the numbers, the checks and the pictures read car_joints' project
    # and save nothing: what each hands on is its receipt's data
    p.stage("car_mass", script="stage_car_mass.py",
            after=("car_joints", "frame"), cap_s=900)
    # the frame under the car's design cases, loaded by the suspensions'
    # own mates on the car as weighed (its own copy of the car, saved
    # beside the others; its rows are its receipt's)
    p.stage("car_loads", script="stage_car_loads.py",
            after=("car_joints", "car_mass", "frame"),
            saves="cache/car_loads.lob", cap_s=1800)
    p.stage("car_dynamics", script="stage_car_dynamics.py",
            after=("car_mass", "suspension", "aero", "controls", "corner"),
            app=False, cap_s=900)
    p.stage("car_checks", script="stage_car_checks.py",
            after=("car_joints",), cap_s=1800)
    # what they computed, as requirements of the car: car_joints' project
    # with its rules, saved as car.lob (a picture is not among its inputs)
    p.stage("car_rules", script="stage_car_rules.py",
            after=("car_joints", "car_mass", "car_dynamics", "car_checks"),
            saves="car.lob", cap_s=900)
    p.stage("car_present", script="stage_car_present.py",
            after=("car_joints", "car_mass"), cap_s=1800)
    # car.json, merged in the shape its readers know (no app); its params
    # are the sub-stages' data, so a receipt-only change still remerges
    p.stage("car", script="stage_car.py", after=CAR_SUBSTAGES, app=False,
            params=lambda: {s: (_load(f"{s}.json", out) and _digest(
                _load(f"{s}.json", out))) for s in CAR_SUBSTAGES},
            cap_s=300)
    # the team's equipment (push bar, jacks, TSAC hand cart, charger) in its
    # own project, from the car's mass (car_mass); aero.lob opened read only
    p.stage("equipment", script="stage_equipment.py",
            after=("car_mass", "aero", "accumulator"),
            saves="equipment.lob", cap_s=900)
    # the lap-time model on the car as weighed: laptime.json reruns when
    # what it reads moves (the car's mass and CoG, the lateral grip, the
    # CFD's and the hand estimate's aero), never stands on an older car
    # (its receipt is lap_model.json: laptime.json is the model's own)
    p.stage("lap_model", script="stage_laptime.py",
            after=("car_mass", "car_dynamics", "aero"), app=False,
            params=_laptime_inputs, cap_s=900)
    # the systems are built in the car (fs_car.build_systems); this stage
    # checks them there: sources, attachment, the rules' zones, the TSAL
    p.stage("systems", script="stage_systems.py", after=("car_joints",),
            saves="systems.lob", cap_s=1800)
    return p


# ---------------------------------------------------------------------------
# the rules report
def _load(name, out_dir=None):
    p = os.path.join(out_dir or OUT, name)
    if not os.path.exists(p):
        return {}
    with open(p) as fh:
        raw = json.load(fh)
    if isinstance(raw, dict) and "data" in raw and isinstance(raw["data"], dict):
        return raw["data"]
    return raw if isinstance(raw, dict) else {}


# a requirement's state as the report words it: `unresolved` is a
# requirement its script could not compute (a reported error), which the
# report has always called `not checked`
STATE = {"pass": "pass", "fail": "FAIL", "unchecked": UNCHECKED,
         "stale": "stale", "unresolved": "not checked"}
# how a rule's rows decide it, worst first
ORDER = ("FAIL", UNCHECKED, "stale", "pass")


def _evidence(stage, row):
    """One requirement row (fs_rules.record's) as a line of evidence."""
    if row["state"] not in STATE:
        raise ValueError(f"{stage}: requirement {row['name']!r} reads "
                         f"{row['state']!r}; the report knows "
                         f"{sorted(STATE)}")
    if row.get("kind") == "reported" and row.get("value") is None:
        value = row.get("values")
    elif row.get("unit"):
        value = f"{row.get('value')} {row['unit']}"
    else:
        value = row.get("value")
    note = (row.get("note") or "") if row["state"] != "pass" else ""
    who = row.get("by") or "app"
    return {"stage": stage, "result": STATE[row["state"]], "value": value,
            "requirement": row["name"], "by": who,
            "note": note or f"{row['name']} ({who})"}


CHECKS = ("geo", "koz", "fem", "mass", "calc")
RULES_DIR = os.path.join(ROOT, "scratch", "fs_ev", "rules")


def check_table(rules_dir=None):
    """Refuse a rule the digest lists that fs_rules.py does not carry, and
    a row whose clause rules.txt does not state (fs_rules.check_against).
    The rulebook is not in the repository: without it there is nothing to
    hold the table to, which is refused too."""
    import fs_rules as R
    d = rules_dir or RULES_DIR
    digest = os.path.join(d, "digest.md")
    if not os.path.exists(digest):
        raise SystemExit(f"no rules digest at {digest}: the rules report "
                         "holds fs_rules.py to it (README: the rules as "
                         "requirements)")
    txt = os.path.join(d, "rules.txt")
    R.check_against(digest, txt if os.path.exists(txt) else None)


def _decide(r, evidence):
    """A check row's status from its evidence, worst first."""
    res = {e["result"] for e in evidence}
    worst = next((x for x in ORDER if x in res), None)
    if worst == "FAIL":
        return "fail", ""
    if worst == UNCHECKED:
        # a study-backed row whose study was not run: never pass
        return UNCHECKED, "; ".join(sorted({e["note"] for e in evidence
                                            if e["result"] == UNCHECKED}))
    if worst is not None:
        return worst, ""
    return "not checked", ("; ".join(e["note"] for e in evidence)
                           or r.note or "no project's requirement carries "
                           "it")


def rules_report(out_dir=None, rules_dir=None):
    """Every row fs_rules.py carries (the rulebook's T, EV and IN design
    rules, and the design checks no rule asks) as ONE table, decided from
    the projects' requirements as the app answered them: each stage records
    its project's rows that carry a `rule` (fs_rules.record: the app's
    measurements and the stage's `reported` lines alike, a project's
    inherited rows left to the project that stated them). A check row
    fails if any requirement under it fails, else is unchecked if any is,
    else stale, else passes; a `doc` row names its document, a `test` row
    the row that predicts it (and reads that row's status), an `n/a` row
    why it applies to nothing here. Refuses a requirement whose rule the
    table does not carry, and a table the digest has outgrown."""
    import fs_rules as R
    check_table(rules_dir)
    out = out_dir or OUT
    os.makedirs(out, exist_ok=True)
    recs = {s: _load(f"{s}.json", out) for s in NAMES}
    table = R.RULES + R.DESIGN
    ev = {r.id: [] for r in table}
    stray = {}
    unrecorded = [s for s, rec in recs.items()
                  if "rule_requirements" not in rec]
    for stage, rec in recs.items():
        for row in (rec.get("rule_requirements") or {}).get("rows") or []:
            e = _evidence(stage, row)
            under = R.row_of(row["rule"])
            if not under:
                stray.setdefault(row["rule"], []).append(
                    f"{stage}: {row['name']}")
            for k in under:
                ev[k].append(e)
    if stray:
        raise SystemExit(
            "requirements under a rule fs_rules.py does not carry (add the "
            "row, or report under the carried id): " + "; ".join(
                f"{k!r} ({', '.join(v[:3])})" for k, v in sorted(
                    stray.items())))
    rows = {}
    for r in table:
        row = {"id": r.id, "summary": r.summary, "kind": r.kind,
               "module": r.module, "design": r.id not in R.RULE_IDS,
               "evidence": ev[r.id]}
        if r.kind in CHECKS:
            row["status"], row["why"] = _decide(r, ev[r.id])
        elif r.kind == "doc":
            row["status"], row["why"] = "document", r.note
        elif r.kind == "n/a":
            row["status"], row["why"] = "n/a", r.note
        rows[r.id] = row
    for r in table:                      # a test reads what predicts it
        if r.kind != "test":
            continue
        row = rows[r.id]
        if r.predicts:
            p = rows[r.predicts]
            row["status"] = f"predicted {p['status']}"
            row["why"] = f"{r.predicts}: {r.note}"
            row["predicted_by"] = r.predicts
        else:
            row["status"], row["why"] = "not predicted", r.note
    for row in rows.values():
        row["proved_by"] = sorted({e["stage"] for e in row["evidence"]
                                   if e["result"] == "pass"})

    def totals(rs):
        t = {}
        for x in rs:
            t[x["status"]] = t.get(x["status"], 0) + 1
        return dict(sorted(t.items()))
    rule_rows = [rows[r.id] for r in R.RULES]
    design_rows = [rows[r.id] for r in R.DESIGN]
    by_kind = {}
    for x in rule_rows:
        by_kind[x["kind"]] = by_kind.get(x["kind"], 0) + 1
    rep = {"rules_edition": "FS Rules 2027 v1.1",
           "fs_rules_rows": len(rule_rows), "by_kind": dict(sorted(
               by_kind.items())),
           "totals": totals(x for x in rule_rows if x["kind"] in CHECKS),
           "tests": totals(x for x in rule_rows if x["kind"] == "test"),
           "design_totals": totals(design_rows),
           "stages_without_rows": unrecorded,
           "rules": rule_rows, "design": design_rows}
    with open(os.path.join(out, "rules_report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, default=str)
    write_md(rep, out)
    return rep


def _short(v, n=110):
    s = json.dumps(v, default=str) if not isinstance(v, str) else v
    return s if len(s) <= n else s[:n - 1] + "\u2026"


def _counts(d):
    return ", ".join(f"{v} {k}" for k, v in d.items()) or "none"


def write_md(rep, out_dir=None):
    out = out_dir or OUT
    L = ["# Formula Student EV: the rules report", "",
         f"FS Rules 2027 v1.1. Generated by generators/fs_ev/build.py from "
         f"the requirements of every stage's project in scratch/fs_ev/, as "
         f"the app answered them, against fs_rules.py, which carries every "
         f"T, EV and IN design rule the digest "
         f"(scratch/fs_ev/rules/digest.md) lists.", "",
         f"**{rep['fs_rules_rows']} rules** by kind: "
         f"{_counts(rep['by_kind'])}.", "",
         f"- the checks (geo, koz, fem, mass, calc): "
         f"{_counts(rep['totals'])};",
         f"- the physical tests at the event: {_counts(rep['tests'])};",
         f"- {rep['by_kind'].get('doc', 0)} documents and "
         f"{rep['by_kind'].get('n/a', 0)} rules that apply to no part of "
         f"this car, each saying which or why;",
         f"- and {len(rep['design'])} design checks no rule asks (the "
         f"frame's design cases, the dynamics' targets, the routes over "
         f"the motion): {_counts(rep['design_totals'])}.", "",
         "A check passes when a project's requirement under it passes and "
         "none fails; the proof is the stage and the value. A requirement "
         "the app measures and one a stage computed and reported (its "
         "`reported` rows, stale once what they declare they read moves) "
         "count alike. Several rows of one rule (a load case per direction, "
         "a clearance per part) are summarised by the first failing one, "
         "else the first passing one. A test reads the status of the row "
         "that predicts it."]
    if rep.get("stages_without_rows"):
        L += ["", "**Not recorded** (a receipt from before the rules were "
              "requirements, or none): " + ", ".join(
                  rep["stages_without_rows"]) + "."]
    L += ["", "| rule | kind | status | proved by | value | note |",
          "|---|---|---|---|---|---|"]
    for r in rep["rules"] + rep["design"]:
        ev = [e for e in r["evidence"] if e["result"] in ("pass", "FAIL")]
        e0 = next((e for e in ev if e["result"] == "FAIL"), ev[0] if ev
                  else None)
        if r.get("predicted_by"):
            p = next(x for x in rep["rules"] if x["id"] == r["predicted_by"])
            pe = [e for e in p["evidence"] if e["result"] in ("pass",
                                                              "FAIL")]
            e0 = next((e for e in pe if e["result"] == "FAIL"),
                      pe[0] if pe else None)
        L.append("| {} | {} | {} | {} | {} | {} |".format(
            r["id"], r["kind"] + (" (design)" if r["design"] else ""),
            r["status"], ", ".join(r["proved_by"]) or "-",
            _short(e0["value"]).replace("|", "/") if e0 else "-",
            _short(r.get("why") or (e0 or {}).get("note") or "", 90)
            .replace("|", "/")))
    with open(os.path.join(out, "rules_report.md"), "w") as fh:
        fh.write("\n".join(L) + "\n")


# ---------------------------------------------------------------------------
def headline(name, rec):
    if name == "frame":
        return {"frame_kg": rec.get("mass", {}).get("frame_with_tabs_kg"),
                "torsion_nm_per_deg": rec.get("torsion", {}).get(
                    "stiffness_nm_per_deg")}
    if name == "suspension":
        return rec.get("requirements_summary")
    if name == "accumulator":
        return {"kg": rec.get("mass", {}).get("accumulator_kg")}
    if name == "equipment":
        return {"kg": {k: v.get("mass_kg") for k, v in
                       (rec.get("mass") or {}).items()},
                "rules_failing": [r["id"] for r in rec.get("rules") or []
                                  if r.get("result") == "FAIL"]}
    if name == "systems":
        return {"sources": rec.get("sources", {}).get("by_source"),
                "attachment_held": rec.get("attachment", {}).get("held"),
                "attachment_checked": rec.get("attachment", {}).get(
                    "checked"),
                "zones_pass": rec.get("zones", {}).get("all_pass")}
    if name == "car":
        m = rec.get("mass", {})
        return {"mass_kg": m.get("without_driver", {}).get("mass_kg"),
                "with_driver_kg": m.get("with_driver", {}).get("mass_kg"),
                "cog_mm": m.get("with_driver", {}).get("cog_mm"),
                "front_pct": rec.get("splits", {}).get("front_pct")}
    return {}


def _split_report_flag(argv):
    """Strip ``report`` from ``--only`` so ``Pipeline`` sees only stage names.

    Returns ``(pipe_argv, want_report, report_only)``.
    """
    out = []
    saw_only = False
    only_items = []
    i = 0
    while i < len(argv):
        tok = argv[i]
        if tok == "--only":
            saw_only = True
            i += 1
            while i < len(argv) and not argv[i].startswith("-"):
                only_items.extend(s.strip() for s in argv[i].split(",")
                                  if s.strip())
                i += 1
            continue
        if tok.startswith("--only="):
            saw_only = True
            only_items.extend(s.strip() for s in tok.split("=", 1)[1].split(",")
                              if s.strip())
            i += 1
            continue
        out.append(tok)
        i += 1

    if not saw_only:
        return argv, True, False
    want_report = "report" in only_items
    stages_only = [s for s in only_items if s != "report"]
    if not stages_only and want_report:
        return out, True, True
    if stages_only:
        out.extend(["--only", *stages_only])
    return out, want_report, False


def main(argv=None):
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    out = S.out_dir()
    p = build_pipeline(out)

    if "-h" in raw_argv or "--help" in raw_argv:
        return p.main(raw_argv)

    pipe_argv, want_report, report_only = _split_report_flag(raw_argv)
    dry_run = "--dry-run" in raw_argv
    if report_only:
        if dry_run:
            print("  report: ready", flush=True)
            return 0
        rep = rules_report(out)
        print("rules:", rep["by_kind"], "checks:", rep["totals"], "tests:",
              rep["tests"], "design:", rep["design_totals"], flush=True)
        return 0

    rc = p.main(pipe_argv)
    if dry_run:
        return rc

    summary_path = os.path.join(out, "fs_ev.json")
    summary = {}
    if os.path.exists(summary_path):
        with open(summary_path) as fh:
            summary = json.load(fh)
        for name, srow in (summary.get("stages") or {}).items():
            srow["headline"] = headline(name, _load(f"{name}.json", out))
        if want_report and rc == 0:
            rep = rules_report(out)
            summary["rules_report"] = {
                "md": os.path.relpath(os.path.join(out, "rules_report.md"),
                                      ROOT),
                "json": os.path.relpath(os.path.join(out, "rules_report.json"),
                                        ROOT),
                "by_kind": rep["by_kind"], "totals": rep["totals"],
                "tests": rep["tests"], "design": rep["design_totals"],
            }
            print("rules:", rep["by_kind"], "checks:", rep["totals"],
                  "tests:", rep["tests"], "design:", rep["design_totals"],
                  flush=True)
        car = _load("car.json", out)
        if car:
            summary["targets"] = car.get("targets")
        tmp = summary_path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(summary, fh, indent=1, default=str)
        os.replace(tmp, summary_path)
        print("receipt:", os.path.relpath(summary_path, ROOT), flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
