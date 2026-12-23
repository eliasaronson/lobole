#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The blend scoreboard (docs/modeling/README.md#the-blend-scoreboard): how
many Fillets build, how many of those are where a rolling ball puts them, and
how many failed where a blend exists.

    tools/blend_scoreboard.py run BUILD [--full] [--source S] [--reverse]
                              [--jobs N] [--out FILE] [-k TEXT]
    tools/blend_scoreboard.py bless BUILD [--because TEXT]
    tools/blend_scoreboard.py summary FILE [--split tune|held_out]
    tools/blend_scoreboard.py compare BEFORE AFTER
    tools/blend_scoreboard.py replay BUILD KEY SIZE [--keep DIR]
    tools/blend_scoreboard.py self-test

BUILD is a build directory with lobole and tests/designer_tests in it. A run
exports the bodies with that build (a few seconds a source), rounds edge sets
of them in the hidden test "[.blend_score]", each build in a process of its
own under a CPU cap, prints the summary and holds the rows to
tests/blend_scoreboard/accepted.json: a row that moved fails. The edge sets
are a fixed sample, chosen by a hash of each one's key (SAMPLE); --full takes
every one, compares those the file holds and writes the rest to --out only.

Sources: `kernel` (the kernel cases' first fillets, all of them), `matrix`
(the action matrix's bodies: every sharp edge at four sizes, and two Fillets
at each vertex), `nist` (NIST's STEP files from step-bakeoff's cache, never
downloaded: every sharp edge at four sizes, and all at once at nine; without
the files the source is left out and said).

`bless` rewrites the rows, printing what moved, and refuses while a row got
worse, unless --because says why; the reason is kept beside those rows.
"""
import argparse
import collections
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
ACCEPTED = os.path.join(ROOT, "tests", "blend_scoreboard", "accepted.json")
MANIFEST = os.path.join(HERE, "step-bakeoff-manifests", "nist-pmi.json")
SOURCES = ("kernel", "matrix", "nist")
SETS = {"kernel": "case", "matrix": "matrix", "nist": "nist"}
# NIST's archive holds each of its eleven designs in up to four files (AP203
# with and without PMI, two AP242 editions): one is swept, so a design counts
# once.
NIST_FILES = r"^nist_[cf]tc_\d+_asme1_ap242-e\d\."
# One edge set in this many, by its key's hash: what keeps a run to a few
# minutes. The kernel cases are few and each its own shape; the other two hold
# the same edges many times over (a gear's teeth, a plate's holes).
SAMPLE = {"kernel": 1, "matrix": 12, "nist": 16}
# CPU seconds one build may take before it is ended and its row `stopped`.
CPU_CAP_S = 10.0
# `edges` is the builder refusing the edges as it collects them, before any
# radius: a failure like the others where a blend exists.
FAILED = ("edges", "builder", "fault", "invalid", "gap", "volume", "crash")
# A stopped build is not a failed one: it might have built. It is counted
# apart and is in no pool.
OUTCOMES = ("built", "bound", "no_first", "no_edge", "stopped") + FAILED


def key_hash(s):
    """FNV-1a, as tests/test_blend_fit_sweep.cpp's KeyHash."""
    h = 14695981039346656037
    for b in s.encode():
        h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def split_of(source, edge_set):
    """One edge set in three is held out, all its sizes with it. The salt
    keeps the split apart from the sample, which the same hash draws."""
    return "held_out" if key_hash(f"split|{source}|{edge_set}") % 3 == 0 \
        else "tune"


# ------------------------------------------------------------------ rows

def parse(source, line):
    """(key, row) of one line of the sweep."""
    edge_set, size, *fields = line.rstrip("\n").split("\t")
    row = {"source": source, "set": edge_set, "size": size}
    for f in fields:
        name, _, value = f.partition("=")
        row[name] = value
    if row.get("outcome") not in OUTCOMES:
        raise SystemExit(f"blend-scoreboard: a row of no known outcome: {line}")
    return f"{source}|{edge_set}|{size}", row


def score(row):
    """What the accepted file holds of a row: the outcome and the verdict on
    it, whether a blend exists, whether the class is one of stage 1's, and
    the class."""
    out = row["outcome"]
    if out == "built":
        out += " " + row.get("verdict", "not_checked")
    v1 = "v1" if row.get("v1") == "1" else "-"
    return (f"{out} | {row.get('exists', 'unknown')} {v1} | "
            f"{row.get('class', '?')} | "
            f"{split_of(row['source'], row['set'])}")


def fields_of(text):
    outcome, exists, cls, split = text.split(" | ")
    built, _, verdict = outcome.partition(" ")
    ex, v1 = exists.split(" ")
    return {"outcome": built, "verdict": verdict, "exists": ex,
            "v1": v1 == "v1", "class": cls, "split": split}


RANK = {"exact": 3, "exact+g1_only": 3, "not_checked": 1, "off": 1,
        "not_checked+g1_only": 1, "off+g1_only": 1}


def rank(f):
    """How good an outcome is: exact, built, neither."""
    return RANK.get(f["verdict"], 1) if f["outcome"] == "built" else 0


def near_cap(row):
    return float(row.get("cpu") or 0.0) > 0.5 * CPU_CAP_S


def moved(old, new, row):
    """Whether a row moved: not where a build that ran out of time then took
    over half of it now, or the other way round (the machine's speed)."""
    if old == new:
        return False
    a, b = fields_of(old), fields_of(new)
    if a["outcome"] == "stopped" and near_cap(row):
        return False
    return not (b["outcome"] == "stopped" and a["class"] == "?")


# ------------------------------------------------------------- the sweep

def nix(cmd, **kw):
    return subprocess.run(cmd, check=False, **kw)


def export(source, build, out):
    """The source's bodies as BREPs; False when it is not to be had."""
    app = os.path.join(build, "lobole")
    py = sys.executable
    cmd = {
        "kernel": [py, os.path.join(HERE, "kernel_cases.py"), "export-breps",
                   app, out],
        "matrix": [py, os.path.join(HERE, "action_matrix.py"), "export-breps",
                   out, "--binary", app],
        "nist": [py, os.path.join(HERE, "step-bakeoff.py"), "export-breps",
                 app, MANIFEST, out, "-k", NIST_FILES],
    }[source]
    r = nix(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode == 77:
        print(r.stdout.strip())
        return False
    if r.returncode != 0:
        print(r.stdout)
        raise SystemExit(f"blend-scoreboard: exporting {source} failed")
    if source == "matrix":
        drop_twins(out)
    return True


def drop_twins(out):
    """One of each body: a fifth of the corpus' bodies are the same block
    again, and a block's edges counted ten times say nothing ten times."""
    seen = set()
    for name in sorted(os.listdir(out)):
        path = os.path.join(out, name)
        with open(path, "rb") as f:
            digest = hashlib.sha256(f.read()).digest()
        if digest in seen:
            os.remove(path)
        seen.add(digest)


def default_jobs():
    """By free memory (700 MB a sweep process), four cores left free."""
    try:
        by_memory = int(subprocess.run(
            [os.path.join(HERE, "build-jobs"), "700"], capture_output=True,
            text=True, check=True).stdout)
    except (OSError, ValueError, subprocess.CalledProcessError):
        by_memory = 2
    return max(1, min(8, by_memory, (os.cpu_count() or 2) - 4))


def sweep(source, build, bodies, args, sample):
    """{key: row} of the source's edge sets, over args.jobs processes."""
    tests = os.path.join(build, "tests", "designer_tests")
    rows = {}
    with tempfile.TemporaryDirectory(prefix="blend_score_") as scratch:
        procs = []
        for k in range(args.jobs):
            out = os.path.join(scratch, f"{k}.tsv")
            env = dict(os.environ,
                       LOBOLE_BLEND_SCORE_DIR=bodies,
                       LOBOLE_BLEND_SCORE_SETS=SETS[source],
                       LOBOLE_BLEND_SCORE_OUT=out,
                       LOBOLE_BLEND_SCORE_SHARD=f"{k}/{args.jobs}",
                       LOBOLE_BLEND_SCORE_SAMPLE=str(sample),
                       LOBOLE_BLEND_SCORE_CPU_S=str(CPU_CAP_S),
                       LOBOLE_BLEND_SCORE_REVERSE="1" if args.reverse else "",
                       LOBOLE_BLEND_SCORE_ONLY=args.k,
                       LOBOLE_BLEND_SCORE_KEEP=getattr(args, "keep", "") or "")
            log = open(os.path.join(scratch, f"{k}.log"), "w+")
            procs.append((subprocess.Popen([tests, "[.blend_score]"], env=env,
                                           stdout=log, stderr=log), out, log))
        bad = ""
        for p, out, log in procs:
            code = p.wait()  # by its pid
            log.seek(0)
            text = log.read()
            log.close()
            if code != 0:
                bad = bad or text[-3000:]
            if p is procs[0][0]:
                print("  " + next((x for x in text.splitlines()
                                   if x.startswith("blend_score ")), "?"))
            if os.path.exists(out):
                with open(out, errors="replace") as f:
                    for line in f:
                        key, row = parse(source, line)
                        if key in rows:
                            raise SystemExit(f"blend-scoreboard: {key} twice")
                        rows[key] = row
        if bad:
            print(bad)
            raise SystemExit(f"blend-scoreboard: the {source} sweep failed")
    return rows


def run_all(args):
    build = os.path.abspath(args.build)
    args.jobs = args.jobs or default_jobs()
    rows, missing = {}, []
    for source in SOURCES:
        if args.source and source != args.source:
            continue
        t0 = time.time()
        with tempfile.TemporaryDirectory(prefix="blend_breps_") as bodies:
            if not export(source, build, bodies):
                missing.append(source)
                continue
            t1 = time.time()
            got = sweep(source, build, bodies, args,
                        1 if args.full else SAMPLE[source])
        rows.update(got)
        cpu = sum(float(r.get("cpu") or 0) for r in got.values())
        print(f"{source}: {len(got)} rows, exported in {t1 - t0:.0f} s, built "
              f"in {time.time() - t1:.0f} s ({cpu:.0f} s of CPU in builds)",
              flush=True)
    return rows, missing


# ------------------------------------------------------------ the summary

def pct(a, b):
    return f"{100.0 * a / b:.1f} %" if b else "-"


def summarise(scores, split=None):
    """The summary's lines, from {key: score text}."""
    lines = []
    rows = {k: fields_of(v) for k, v in scores.items()}
    if split:
        rows = {k: f for k, f in rows.items() if f["split"] == split}
    # A row that asks nothing of the builder is no attempt: past a bound
    # that refuses, an edge the first round took, or a first that failed.
    idle = ("bound", "no_first", "no_edge")
    lines.append(f"{'source':8} {'rows':>6} {'tried':>6} {'built':>14} "
                 f"{'exact':>14} {'pool':>5} {'sets':>5} {'v1 pool':>8} "
                 f"{'v1 sets':>8} {'unknown':>8} {'stopped':>8}")
    pool_classes = collections.Counter()
    unknown_classes = collections.Counter()
    everywhere = collections.Counter()
    for source in SOURCES + ("all",):
        mine = {k: f for k, f in rows.items()
                if source in ("all", k.split("|")[0])}
        if not mine:
            continue
        tried = [f for f in mine.values() if f["outcome"] not in idle]
        built = [f for f in tried if f["outcome"] == "built"]
        exact = [f for f in built if f["verdict"].startswith("exact")]
        failed = {k: f for k, f in mine.items() if f["outcome"] in FAILED}
        pool = {k: f for k, f in failed.items() if f["exists"] == "yes"}
        v1 = {k: f for k, f in pool.items() if f["v1"]}
        unknown = [f for f in failed.values() if f["exists"] == "unknown"]
        sets = {k.rsplit("|", 1)[0] for k in pool}
        v1_sets = {k.rsplit("|", 1)[0] for k in v1}
        lines.append(
            f"{source:8} {len(mine):6} {len(tried):6} "
            f"{len(built):6} {pct(len(built), len(tried)):>7} "
            f"{len(exact):6} {pct(len(exact), len(built)):>7} "
            f"{len(pool):5} {len(sets):5} {len(v1):8} {len(v1_sets):8} "
            f"{len(unknown):8} "
            f"{sum(f['outcome'] == 'stopped' for f in tried):8}")
        if source != "all":
            for f in pool.values():
                pool_classes[(source, f["class"],
                              "v1" if f["v1"] else "-")] += 1
            for f in unknown:
                unknown_classes[(source, f["class"])] += 1
        else:
            everywhere.update(f["outcome"] + (" " + f["verdict"]
                                              if f["verdict"] else "")
                              for f in mine.values())
    lines += ["", "outcomes: " + ", ".join(
        f"{n} {o}" for o, n in everywhere.most_common())]
    lines += ["", "the target pool (failed where a blend exists), by class:"]
    lines += [f"  {n:5} {src:7} {v:2} {cls}" for (src, cls, v), n in
              sorted(pool_classes.items(), key=lambda x: (-x[1], x[0]))[:25]]
    lines += ["", "failed where it is not known whether one exists:"]
    lines += [f"  {n:5} {src:7} {cls}" for (src, cls), n in
              sorted(unknown_classes.items(),
                     key=lambda x: (-x[1], x[0]))[:25]]
    wrong = [k for k, f in rows.items()
             if f["outcome"] == "built" and f["exists"] == "no"]
    if wrong:
        lines += ["", f"{len(wrong)} built where none exists: "
                  + ", ".join(sorted(wrong)[:10])]
    return lines


# ----------------------------------------------------------- the accepted

def read_accepted():
    try:
        with open(ACCEPTED) as f:
            return json.load(f)
    except FileNotFoundError:
        return {"because": {}, "rows": {}}


def write_accepted(table):
    os.makedirs(os.path.dirname(ACCEPTED), exist_ok=True)

    def block(d):
        return "{\n" + ",\n".join(
            f"  {json.dumps(k)}: {json.dumps(v, ensure_ascii=False)}"
            for k, v in sorted(d.items())) + "\n }" if d else "{}"
    with open(ACCEPTED, "w") as f:
        f.write('{\n "because": ' + block(table["because"])
                + ',\n "rows": ' + block(table["rows"]) + "\n}\n")


def in_sample(key):
    source, edge_set, _ = key.split("|")
    return key_hash(edge_set) % SAMPLE[source] == 0


def against(accepted, rows, sources):
    """What moved from the accepted rows, as lines; `rows` are the run's."""
    said = []
    for key, row in sorted(rows.items()):
        if not in_sample(key):
            continue
        old, new = accepted.get(key), score(row)
        if old is None:
            said.append(f"{key}: no accepted row (now {new})")
        elif moved(old, new, row):
            said.append(f"{key}: {old}  ->  {new}")
    for key in sorted(accepted):
        if key.split("|")[0] in sources and key not in rows:
            said.append(f"{key}: accepted, and no such row now")
    return said


def cmd_run(args):
    rows, missing = run_all(args)
    print()
    print("\n".join(summarise({k: score(r) for k, r in rows.items()})))
    if args.out:
        write_rows(args.out, rows)
    said = []
    if not args.k:
        ran = [s for s in SOURCES if s not in missing
               and (not args.source or s == args.source)]
        said = against(read_accepted()["rows"], rows, ran)
    for line in said[:200]:
        print("BLEND-SCOREBOARD: " + line)
    print(f"blend-scoreboard: {len(rows)} rows, {len(said)} moved"
          + (f"; left out: {', '.join(missing)}" if missing else ""))
    return 1 if said else 0


def cmd_bless(args):
    args.full, args.source, args.reverse, args.k = False, "", False, ""
    rows, missing = run_all(args)
    if missing:
        print(f"blend-scoreboard: not blessed: {', '.join(missing)} missing")
        return 1
    table = read_accepted()
    new = {k: score(r) for k, r in rows.items()}
    worse = []
    for key, old in table["rows"].items():
        if key not in new:
            worse.append(f"{key}: {old}  ->  gone")
        elif moved(old, new[key], rows[key]):
            better = rank(fields_of(new[key])) > rank(fields_of(old))
            line = f"{key}: {old}  ->  {new[key]}"
            print(("better: " if better else "moved: ") + line)
            if rank(fields_of(new[key])) < rank(fields_of(old)):
                worse.append(line)
        else:
            new[key] = old
    if worse and not args.because:
        print("\n".join(worse[:100]))
        print(f"blend-scoreboard: {len(worse)} row(s) got worse: not blessed "
              "without --because")
        return 1
    because = {k: v for k, v in table["because"].items() if k in new}
    for line in worse:
        key = line.split(": ")[0]
        if key in new:
            because[key] = args.because
    write_accepted({"because": because, "rows": new})
    print("\n".join(summarise(new)))
    return 0


def write_rows(path, rows):
    with open(path, "w") as f:
        json.dump(rows, f, indent=0, sort_keys=True)


def cmd_summary(args):
    with open(args.file) as f:
        rows = json.load(f)
    print("\n".join(summarise({k: score(r) for k, r in rows.items()},
                              args.split)))
    return 0


def cmd_compare(args):
    """Two runs' rows (--out files): what one gained and lost over the
    other, by split."""
    with open(args.before) as f:
        a = json.load(f)
    with open(args.after) as f:
        b = json.load(f)
    counts = collections.Counter()
    for key in sorted(set(a) | set(b)):
        if key not in a or key not in b:
            counts["in one only"] += 1
            print(f"in one only: {key}")
            continue
        old, new = score(a[key]), score(b[key])
        if not moved(old, new, b[key]):
            continue
        fa, fb = fields_of(old), fields_of(new)
        how = {1: "gained", 0: "changed", -1: "lost"}[
            (rank(fb) > rank(fa)) - (rank(fb) < rank(fa))]
        counts[f"{how} ({fa['split']})"] += 1
        print(f"{how}: {key}: {old}  ->  {new}")
    print("blend-scoreboard: " + (", ".join(
        f"{n} {what}" for what, n in sorted(counts.items())) or "no row moved"))
    return 1 if counts else 0


def cmd_replay(args):
    source, _, edge_set = args.key.partition("|")
    if source not in SOURCES or not edge_set:
        raise SystemExit("blend-scoreboard: KEY is source|edge set, as the "
                         "rows are keyed (their size left out)")
    args.source, args.k = source, edge_set
    args.full, args.reverse, args.jobs, args.keep = True, False, 1, args.keep
    if args.keep:
        os.makedirs(args.keep, exist_ok=True)
    rows, _ = run_all(args)
    for key, row in sorted(rows.items()):
        if row["set"] == edge_set and (not args.size
                                       or row["size"] == args.size):
            print(json.dumps(row, indent=1))
    return 0


def cmd_self_test(_args):
    """The parser, the ratchet and the summary on planted rows."""
    def row(line):
        return parse("matrix", line)

    k, r = row("b:1\t0.5\tmm=2\tcpu=0.01\toutcome=built\tverdict=exact\t"
               "class=plane convex edge\tv1=1\texists=yes")
    assert k == "matrix|b:1|0.5"
    assert score(r).startswith("built exact | yes v1 | plane convex edge | ")
    _, lost = row("b:1\t0.5\tmm=2\tcpu=0.01\toutcome=builder\t"
                  "class=plane convex edge\tv1=1\texists=yes")
    assert moved(score(r), score(lost), lost)
    assert rank(fields_of(score(lost))) < rank(fields_of(score(r)))
    _, slow = row(f"b:1\t0.5\tmm=2\tcpu={CPU_CAP_S * 0.9}\toutcome=built\t"
                  "verdict=exact\tclass=plane convex edge\tv1=1\texists=yes")
    _, stopped = row("b:1\t0.5\tmm=2\toutcome=stopped")
    assert not moved(score(stopped), score(slow), slow)
    assert moved(score(stopped), score(r), r)
    taken = SAMPLE["matrix"]
    SAMPLE["matrix"] = key_hash("b:1") + 1
    assert against({}, {k: r}, ["matrix"]) == [], "a set outside the sample"
    SAMPLE["matrix"] = 1
    said = against({k: score(r), "matrix|gone:1|0.5": score(r)}, {k: lost},
                   ["matrix"])
    assert [("no such row" in s) for s in said] == [False, True], said
    assert against({k: score(r)}, {k: r}, ["matrix"]) == []
    SAMPLE["matrix"] = taken
    text = "\n".join(summarise({k: score(lost)}))
    assert "    1 matrix  v1 plane convex edge" in text, text
    # The split is fixed: these never move, and it is a third.
    assert [split_of("matrix", f"b:{i}") for i in range(6)] == SPLIT_OF_SIX, \
        [split_of("matrix", f"b:{i}") for i in range(6)]
    held = sum(split_of("nist", f"x:{i}") == "held_out" for i in range(9000))
    assert abs(held - 3000) < 200, held
    try:
        row("b:1\t0.5\tmm=2\toutcome=nonsense")
    except SystemExit:
        pass
    else:
        raise AssertionError("an unknown outcome was read")
    print("blend-scoreboard: self-test ok")
    return 0


SPLIT_OF_SIX = ["held_out", "tune", "tune", "held_out", "tune", "held_out"]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("build")
    r.add_argument("--full", action="store_true")
    r.add_argument("--source", choices=SOURCES, default="")
    r.add_argument("--reverse", action="store_true")
    r.add_argument("--jobs", type=int, default=0)
    r.add_argument("--out", default="")
    r.add_argument("-k", default="", help="only edge sets with this text")
    b = sub.add_parser("bless")
    b.add_argument("build")
    b.add_argument("--because", default="")
    b.add_argument("--jobs", type=int, default=0)
    s = sub.add_parser("summary")
    s.add_argument("file")
    s.add_argument("--split", choices=("tune", "held_out"))
    c = sub.add_parser("compare")
    c.add_argument("before")
    c.add_argument("after")
    p = sub.add_parser("replay")
    p.add_argument("build")
    p.add_argument("key")
    p.add_argument("size", nargs="?", default="")
    p.add_argument("--keep", default="")
    sub.add_parser("self-test")
    args = ap.parse_args()
    return {"run": cmd_run, "bless": cmd_bless, "summary": cmd_summary,
            "compare": cmd_compare, "replay": cmd_replay,
            "self-test": cmd_self_test}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
