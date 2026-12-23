#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How well the STEP reader does on files other programs wrote
(docs/interchange/README.md#the-step-bake-off). An occasional audit, like
tools/bench.py: how an OpenCASCADE upgrade or a reader patch is measured.

    tools/step-bakeoff.py fetch MANIFEST        the pinned files, into the cache
    tools/step-bakeoff.py run BINARY (MANIFEST | --dir DIR) [--json OUT]
    tools/step-bakeoff.py check BINARY MANIFEST [--shard K/N] [-k TEXT]
    tools/step-bakeoff.py bless BINARY MANIFEST
    tools/step-bakeoff.py export-breps BINARY MANIFEST DIR [-k REGEX]
    tools/step-bakeoff.py self-test

A MANIFEST is JSON: {"corpus": name, "archive"?: {"url", "sha256"},
"files": [{"url" | "member", "sha256", "reference"?: {"volume_mm3",
"surface_area_mm2"?, "centroid_mm"?, "solids"?, "source"}}]}: a file is downloaded from its `url`, or read out
of the pinned `archive` by its `member` path. The pinned corpora are in
tools/step-bakeoff-manifests/. `fetch` keeps each file
in ~/.cache/lobole/step-bakeoff/<sha256>.step, never the repository
(some corpora are not ours to redistribute), and refuses one whose bytes
are not the pinned SHA-256. `run` imports each file (`import_step` with
`keep_origin`) in a headless instance of its own and reports per file:
opened, the import's warning, valid and closed (`check_geometry`), the
volume against the reference keyed by the file's SHA-256, and seconds; and
in `--json`, each body's `geometry` record (`check_geometry {deep: true}`'s
max tolerance, loose entries and deep verdict,
docs/inspect/README.md#the-record-of-real-parts). A cached file is checked
against its pinned SHA-256 again before `run` reads it.
`--dir` runs every .step/.stp/.igs/.iges/.brep under a directory instead, with
no reference.

`check` is the corpus as a test (`tools/ctest -C step_corpus -L step_corpus`):
each file held to its row of tests/step_corpus/<manifest's name>, which says
`pass`, or `known: <class>[+<class>] (<doc entry>)` for a file with a known
fault, beside the accepted numbers of its import. A file is graded on opening
valid and closed, on the volume, area and centroid it states itself, and on
coming back the same after `export_step` and `import_step`. It fails on a
pass that no longer passes, a known row that passes or fails otherwise, a
number that moved from its accepted one (drift), and a file with no row. It
never downloads: with a file missing from the cache it exits 77, naming the
`fetch` command. `bless` writes the accepted numbers and the `pass` rows,
and refuses while a failing file has no `known` row. `export-breps` writes
every body the files import as (one BREP a body; with -k, of the files whose
name the pattern matches) into DIR, for the blend
scoreboard (docs/modeling/README.md#the-blend-scoreboard); it never
downloads either, and exits 77 as `check` does. `self-test` grades
planted results, with no app and no files.
"""
import argparse
import glob
import hashlib
import json
import math
import os
import re
import shutil
import sys
import tempfile
import time
import urllib.request
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tests"))
sys.path.insert(0, os.path.join(ROOT, "python"))
sys.path.insert(0, HERE)
import geometry_record  # noqa: E402
CACHE = os.path.join(os.path.expanduser("~"), ".cache", "lobole",
                     "step-bakeoff")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 16), b""):
            h.update(block)
    return h.hexdigest()


def cached(entry):
    name = entry.get("member") or entry["url"]
    ext = os.path.splitext(name.split("?")[0])[1].lower() or ".step"
    return os.path.join(CACHE, entry["sha256"] + ext)


def download(url, sha, out):
    """`url` into `out` when its bytes are `sha`'s; False when they are
    not (nothing is kept)."""
    if os.path.exists(out) and sha256(out) == sha:
        return True
    tmp = out + ".part"
    req = urllib.request.Request(url, headers={"User-Agent": "step-bakeoff"})
    with urllib.request.urlopen(req, timeout=300) as r, open(tmp, "wb") as f:
        shutil.copyfileobj(r, f)
    if sha256(tmp) != sha:
        os.remove(tmp)
        print(f"refused {url}: not the pinned SHA-256 {sha}")
        return False
    os.replace(tmp, out)
    return True


def cmd_fetch(args):
    with open(args.manifest) as f:
        manifest = json.load(f)
    os.makedirs(CACHE, exist_ok=True)
    archive = manifest.get("archive")
    zf = None
    if archive:
        path = os.path.join(CACHE, archive["sha256"] + ".zip")
        if not download(archive["url"], archive["sha256"], path):
            return 1
        zf = zipfile.ZipFile(path)
    bad = 0
    for e in manifest["files"]:
        out = cached(e)
        if os.path.exists(out) and sha256(out) == e["sha256"]:
            continue
        if "member" in e:
            # Read from the pinned archive, never extracted as a tree: the
            # member's own digest is checked before it is kept.
            data = zf.read(e["member"]) if zf else b""
            if hashlib.sha256(data).hexdigest() != e["sha256"]:
                print(f"refused {e['member']}: not the pinned SHA-256")
                bad += 1
                continue
            with open(out + ".part", "wb") as f:
                f.write(data)
            os.replace(out + ".part", out)
        elif not download(e["url"], e["sha256"], out):
            bad += 1
    print(f"fetched {len(manifest['files']) - bad} of "
          f"{len(manifest['files'])} into {CACHE}")
    return 1 if bad else 0


def import_one(binary, path):
    """One file in a fresh headless instance: what the import said and
    what it brought in."""
    from smoke_app import launch_app
    from lobole.client import Client
    app = launch_app(binary)
    out = {"file": path, "sha256": sha256(path)}
    try:
        d = Client.wait_for(app.port, strict=True)
        t0 = time.time()
        try:
            r = d.call("import_step", path=path, keep_origin=True)
        except Exception as e:  # noqa: BLE001 -- the reader said no
            out.update(opened=False, error=str(e),
                       seconds=time.time() - t0)
            return out
        out["seconds"] = time.time() - t0
        bodies = (r.get("digest") or {}).get("bodies", [])
        out.update(opened=bool(bodies), warning=r.get("warning", ""),
                   bodies=len(bodies),
                   solids=sum(b.get("solids", 0) for b in bodies),
                   volume_mm3=sum(b.get("volume_mm3", 0.0) for b in bodies))
        g = d.call("check_geometry")
        out["valid"] = bool(g.get("valid"))
        out["closed"] = all(b.get("free_edges", 0) == 0
                            for b in g.get("bodies", []))
        # The tolerance watch and the deep check, beside the verdicts above,
        # which they do not change
        # (docs/inspect/README.md#the-record-of-real-parts).
        out["geometry"] = geometry_record.record(
            lambda m, p: d.request(m, p, timeout=600))
        return out
    finally:
        app.terminate()  # by its pid: the Popen's
        try:
            app.wait(timeout=10)
        except Exception:  # noqa: BLE001
            app.kill()
            app.wait(timeout=10)


def watch_line(rec):
    """The record in a few columns: the largest tolerance, the loose
    entries, and whether the deep check passed every body."""
    if not rec:
        return f"{'':28s}"
    if "error" in rec:
        return f"{'watch refused':28s}"
    bodies = [b for b in rec["bodies"] if not b.get("mesh")]
    tol = max((b.get("max_tolerance_mm", 0.0) for b in bodies), default=0.0)
    loose = sum(len(b.get("loose") or []) for b in bodies)
    deep = [b.get("deep") or {} for b in bodies]
    verdict = ("deep ok" if all(x.get("checked") and not x.get("reasons")
                                for x in deep) else
               "DEEP" if any(x.get("reasons") and x.get("checked")
                             for x in deep) else "deep ?")
    return f"tol {tol:7.1e} loose {loose:3d} {verdict:7s}"


def cmd_run(args):
    refs = {}
    names = {}
    if args.manifest:
        with open(args.manifest) as f:
            manifest = json.load(f)
        files = []
        for e in manifest["files"]:
            p = cached(e)
            if not os.path.exists(p):
                print(f"missing {p}: run `fetch` first")
                return 2
            # Checked before it is read: a cached file changed since it was
            # fetched is not the pinned one.
            if sha256(p) != e["sha256"]:
                print(f"refused {p}: not the pinned SHA-256 {e['sha256']}")
                return 2
            files.append(p)
            names[p] = os.path.basename(e.get("member") or e["url"])
            if "reference" in e:
                refs[e["sha256"]] = e["reference"]
    else:
        files = sorted(p for p in glob.glob(os.path.join(args.dir, "**", "*"),
                                            recursive=True)
                       if os.path.splitext(p)[1].lower()
                       in (".step", ".stp", ".igs", ".iges", ".brep"))
    rows = []
    for p in files:
        row = import_one(os.path.abspath(args.binary), p)
        row["name"] = names.get(p, os.path.basename(p))
        ref = refs.get(row["sha256"])
        if ref and row.get("opened"):
            want = ref["volume_mm3"]
            row["volume_rel"] = abs(row["volume_mm3"] - want) / max(
                abs(want), 1e-12)
        rows.append(row)
        print(f"{row['name'][:40]:40s} "
              f"{watch_line(row.get('geometry'))} "
              f"{'opened' if row.get('opened') else 'FAILED':6s} "
              f"{'valid' if row.get('valid') else 'invalid':7s} "
              f"{'closed' if row.get('closed') else 'open':6s} "
              f"{row.get('volume_mm3', 0.0):14.4f} "
              + (f"rel {row['volume_rel']:.1e} " if "volume_rel" in row
                 else "")
              + f"{row.get('seconds', 0.0):6.2f} s"
              + (f"  {row['warning'][:60]}" if row.get("warning") else ""))
    n = len(rows)
    print(f"step-bakeoff: {n} file(s): "
          f"{sum(bool(r.get('opened')) for r in rows)} opened, "
          f"{sum(bool(r.get('valid')) for r in rows)} valid, "
          f"{sum(bool(r.get('closed')) for r in rows)} closed; "
          f"{sum(1 for r in rows if 'DEEP' in watch_line(r.get('geometry')))}"
          " fail the deep check")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(rows, f, indent=1)
    return 0


# ---- the corpus as a test ---------------------------------------------------

# The classes a file fails in, all of them named in its row.
#   open       import_step refused it, or it brought in nothing
#   invalid    a body is not valid, or not closed
#   reference  a volume, area or centroid the file states is missed
#   export     export_step refused it
#   roundtrip  what was exported did not come back the same
CLASSES = ("open", "invalid", "reference", "export", "roundtrip")
# The file's own numbers were integrated by another program over its own
# B-rep at its own precision; a centroid is held to this much of the
# bounding box's diagonal.
REFERENCE_REL = 1e-5
ROUND_TRIP_REL = 1e-6
DRIFT_REL = 1e-9
ROWS = os.path.join(ROOT, "tests", "step_corpus")
SKIP = 77


def name_of(entry):
    """A file's path in its archive, or its url: what its row is keyed by
    (two folders of the archive hold files of one name)."""
    name = entry.get("member") or entry["url"]
    return name.split("/", 1)[1] if "member" in entry else name


def rows_path(manifest):
    return os.path.join(ROWS, os.path.basename(manifest))


def read_rows(manifest):
    try:
        with open(rows_path(manifest)) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def write_rows(manifest, rows):
    os.makedirs(ROWS, exist_ok=True)
    with open(rows_path(manifest), "w") as f:
        f.write("{\n" + ",\n".join(
            f" {json.dumps(k)}: {json.dumps(v)}"
            for k, v in sorted(rows.items())) + "\n}\n")


def measure(d, digest):
    """The part's numbers: its bodies, solids and whole faces (an analytic
    surface once, as the kernel cases count them), volume, area, centroid and
    bounding box, and what is wrong with it. A mesh body has triangles."""
    import kernel_cases as kc
    from lobole.errors import Refused
    bodies = (digest or {}).get("bodies", [])
    g = d.call("check_geometry")
    bad = []
    for b in g.get("bodies", []):
        if not b.get("valid") or b.get("free_edges", 0):
            bad.append(f"body {b.get('name')!r}: "
                       + ("; ".join(b.get("reasons") or [])
                          or f"{b.get('free_edges', 0)} free edge(s)"))
    lo = [min(b["bbox_min"][i] for b in bodies) for i in range(3)]
    hi = [max(b["bbox_max"][i] for b in bodies) for i in range(3)]
    out = {"bodies": len(bodies),
           "solids": sum(b.get("solids", 0) for b in bodies),
           "diagonal_mm": math.dist(lo, hi)}
    try:
        mass = d.call("mass_properties")
        out["volume_mm3"] = mass["total"]["volume_mm3"]
        out["area_mm2"] = sum(b["surface_area_mm2"] for b in mass["bodies"])
        out["centroid_mm"] = mass["total"]["center_of_mass_mm"]
    except Refused as e:
        # An open body encloses no volume: graded invalid, on its counts.
        if " is open " not in str(e):
            raise
        bad.append(str(e).split(":")[0])
    out["invalid"] = "; ".join(bad)
    triangles = sum((b.get("mesh") or {}).get("triangles", 0)
                    for b in g.get("bodies", []))
    if triangles:
        out["triangles"] = triangles
    else:
        out["faces"] = kc.whole_faces(d)
    return out


def check_one(binary, path, scratch):
    """One file in a fresh instance: {"error"} when it did not open, else
    {"import", and "export_error" or "back", its round trip}."""
    from smoke_app import launch_app
    from lobole.client import Client
    from lobole.errors import Refused
    app = launch_app(binary)
    try:
        d = Client.wait_for(app.port, strict=True)

        def read(p):
            r = d.request("import_step", {"path": p, "keep_origin": True},
                          timeout=600)
            return r.get("digest")

        try:
            digest = read(path)
        except Refused as e:
            return {"error": str(e)}
        if not (digest or {}).get("bodies"):
            return {"error": "it brought in no body"}
        out = {"import": measure(d, digest)}
        back = os.path.join(scratch, "back.step")
        try:
            out["faces_split"] = d.request(
                "export_step", {"path": back},
                timeout=600).get("faces_split") or 0
        except Refused as e:
            out["export_error"] = str(e)
            return out
        d.call("new_project")
        try:
            out["back"] = measure(d, read(back))
        except Refused as e:
            out["back_error"] = str(e)
        return out
    finally:
        app.terminate()  # by its pid: the Popen's
        try:
            app.wait(timeout=10)
        except Exception:  # noqa: BLE001
            app.kill()
            app.wait(timeout=10)


def off(what, got, want, limit):
    """"" when `got` is `want` to `limit` relatively, else a sentence."""
    if got is None or want is None:
        return "" if got is want else f"{what} {got} against {want}"
    rel = abs(got - want) / max(abs(want), 1e-12)
    return "" if rel <= limit else (f"{what} {got:.10g} against {want:.10g} "
                                    f"({rel:.1e}, limit {limit:.0e})")


def off_point(got, want, diagonal, limit):
    if got is None or want is None:
        return "" if got is want else f"centroid {got} against {want}"
    rel = math.dist(got, want) / max(diagonal, 1e-12)
    return "" if rel <= limit else (
        f"centroid {[round(x, 6) for x in got]} against "
        f"{[round(x, 6) for x in want]} ({rel:.1e} of the diagonal, limit "
        f"{limit:.0e})")


def grade(result, reference):
    """[(class, sentence)] of everything wrong with a file, empty when it
    passes."""
    if "error" in result:
        return [("open", result["error"])]
    m = result["import"]
    bad = []
    if m["invalid"]:
        bad.append(("invalid", m["invalid"]))
    if reference:
        for key, mine in (("volume_mm3", "volume_mm3"),
                          ("surface_area_mm2", "area_mm2")):
            if key in reference:
                bad.append(("reference", off(
                    f"stated {key}: measured", m.get(mine), reference[key],
                    REFERENCE_REL)))
        if "centroid_mm" in reference:
            bad.append(("reference", off_point(
                m.get("centroid_mm"), reference["centroid_mm"], m["diagonal_mm"],
                REFERENCE_REL)))
    if "export_error" in result:
        bad.append(("export", result["export_error"]))
    elif "back_error" in result:
        bad.append(("roundtrip", "the export was refused by the reader: "
                    + result["back_error"]))
    else:
        b = result["back"]
        # What the file itself brought in wrong is not the round trip's.
        bad.append(("roundtrip", b["invalid"] and not m["invalid"] and
                    "came back with " + b["invalid"]))
        for key in ("bodies", "solids", "faces", "triangles"):
            # A face written as two halves comes back as two
            # (docs/interchange/README.md#step-round-trip).
            more = result.get("faces_split", 0) if key == "faces" else 0
            want, got = m.get(key), b.get(key)
            if got != want and not (more and want is not None and
                                    got is not None and
                                    want < got <= want + more):
                bad.append(("roundtrip", f"{key}: {want} came back as "
                                         f"{got}"))
        for key in ("volume_mm3", "area_mm2"):
            bad.append(("roundtrip", off(f"{key} came back", b.get(key),
                                         m.get(key),
                                         ROUND_TRIP_REL)))
        bad.append(("roundtrip", off_point(
            b.get("centroid_mm"), m.get("centroid_mm"), m["diagonal_mm"],
            ROUND_TRIP_REL)))
    return [x for x in bad if x[1]]


def status_of(bad):
    got = [c for c in CLASSES if any(c == b[0] for b in bad)]
    return "fail: " + "+".join(got) if got else "pass"


ACCEPTED = ("bodies", "solids", "faces", "triangles", "volume_mm3",
            "area_mm2", "centroid_mm")


def accepted_of(result):
    """What a row freezes of a file's import; None when it did not open."""
    m = result.get("import")
    return {k: m[k] for k in ACCEPTED if k in m} if m else None


def drift(accepted, result):
    """How a file's import differs from the accepted one, a sentence each."""
    now = accepted_of(result)
    if now is None or accepted is None:
        return [] if now == accepted else [
            "it opened, and its row holds no accepted numbers" if now else
            "it does not open, and its row holds accepted numbers"]
    out = []
    for key in ACCEPTED:
        was, got = accepted.get(key), now.get(key)
        if key == "centroid_mm":
            out.append(off_point(got, was, result["import"]["diagonal_mm"],
                                 DRIFT_REL))
        elif key.endswith(("_mm3", "_mm2")):
            out.append(off(key, got, was, DRIFT_REL))
        elif was != got:
            out.append(f"{key} {was} is now {got}")
    return [x for x in out if x]


def ratchet(name, row, result, reference):
    """What is wrong with a file against its row: a list of sentences."""
    bad = grade(result, reference)
    status = status_of(bad)
    why = "; ".join(f"{c}: {text}" for c, text in bad)
    if row is None:
        return [f"{name}: no row (it came out {status!r}: {why})"]
    said = row["status"]
    out = []
    if said.startswith("known: "):
        classes, _, entry = said[len("known: "):].partition(" (")
        if not entry.endswith(")") or not set(classes.split("+")) <= set(
                CLASSES):
            return [f"{name}: the row {said!r} is not `known: <class>[+"
                    f"<class>] (<entry>)` with classes of {list(CLASSES)}"]
        if status == "pass":
            out.append(f"{name}: PASSES but its row is {said!r}: take the "
                       "entry out and bless")
        elif status != "fail: " + classes:
            out.append(f"{name}: known as {classes}, came out {status!r} "
                       f"({why})")
    elif said != "pass":
        return [f"{name}: the row {said!r} is neither pass nor known"]
    elif status != "pass":
        out.append(f"{name}: was pass, came out {status!r} ({why})")
    return out + [f"{name}: DRIFT: {x}" for x in
                  drift(row.get("accepted"), result)]


def corpus(args):
    """(the manifest's files, each cached and unchanged), or None: some are
    missing, said."""
    with open(args.manifest) as f:
        files = json.load(f)["files"]
    missing = [e for e in files if not os.path.exists(cached(e))]
    if missing:
        print(f"step-corpus: {len(missing)} of {len(files)} file(s) are not in "
              f"{CACHE}: tools/step-bakeoff.py fetch {args.manifest}")
        return None
    for e in files:
        if sha256(cached(e)) != e["sha256"]:
            raise SystemExit(f"refused {cached(e)}: not the pinned SHA-256; "
                             "delete it and fetch again")
    return files


def in_shard(name, shard):
    if not shard:
        return True
    k, n = (int(x) for x in shard.split("/"))
    if not 0 <= k < n:
        raise SystemExit(f"--shard {shard}: want K/N with 0 <= K < N")
    return int(hashlib.sha256(name.encode()).hexdigest(), 16) % n == k


def run_corpus(args, files):
    results = {}
    with tempfile.TemporaryDirectory(prefix="step_corpus_") as scratch:
        for e in files:
            t0 = time.time()
            name = name_of(e)
            results[name] = check_one(os.path.abspath(args.binary), cached(e),
                                      scratch)
            bad = grade(results[name], e.get("reference"))
            print(f"{name:58s} {status_of(bad):24s} {time.time() - t0:6.1f} s",
                  flush=True)
            for cls, text in bad:
                print(f"    {cls}: {text[:300]}")
    return results


def cmd_check(args):
    files = corpus(args)
    if files is None:
        return SKIP
    rows = read_rows(args.manifest)
    t0 = time.time()
    mine = [e for e in files if in_shard(name_of(e), args.shard) and
            args.k in name_of(e)]
    results = run_corpus(args, mine)
    said = check_table(files, rows)
    for e in mine:
        name = name_of(e)
        if name in rows:  # check_table names one that is not
            said += ratchet(name, rows[name], results[name],
                            e.get("reference"))
    for line in said:
        print("STEP-CORPUS: " + line)
    print(f"step-corpus: {len(mine)} file(s) in {time.time() - t0:.0f} s, "
          f"{len(said)} against {os.path.relpath(rows_path(args.manifest), ROOT)}")
    return 1 if said else 0


def check_table(files, rows):
    """Every file has a row and every row a file."""
    names = {name_of(e) for e in files}
    return ([f"{n}: a file with no row" for n in sorted(names - set(rows))] +
            [f"{n}: a row for no file" for n in sorted(set(rows) - names)])


def cmd_bless(args):
    files = corpus(args)
    if files is None:
        return 1
    rows = read_rows(args.manifest)
    results = run_corpus(args, files)
    new, unrowed = {}, []
    for e in files:
        name = name_of(e)
        said = rows.get(name, {}).get("status", "")
        status = status_of(grade(results[name], e.get("reference")))
        if said.startswith("known: "):
            new[name] = {"status": said}
        elif status == "pass":
            new[name] = {"status": "pass"}
        else:
            unrowed.append(f"{name}: {status}")
            continue
        old = rows.get(name, {}).get("accepted")
        moved = drift(old, results[name])
        # A move inside the floor is noise: the line stays as it was.
        new[name]["accepted"] = accepted_of(results[name]) if moved else old
        for line in moved:
            print(f"  {name}: {line}")
    if unrowed:
        for line in unrowed:
            print("NO ROW: " + line)
        print("bless: give each its `known` row by hand, {\"status\": "
              "\"known: <class> (<doc entry>)\"}, then bless. Nothing was "
              "written.")
        return 1
    write_rows(args.manifest, new)
    bad = [x for e in files for x in ratchet(
        name_of(e), new[name_of(e)], results[name_of(e)], e.get("reference"))]
    for line in bad:
        print("STEP-CORPUS: " + line)
    print(f"bless: {len(new)} row(s) written")
    return 1 if bad else 0


def cmd_export_breps(args):
    """Every body of every file, as the app imports it."""
    from smoke_app import launch_app
    from lobole.client import Client
    files = corpus(args)
    if files is None:
        return SKIP
    os.makedirs(args.out, exist_ok=True)
    app = launch_app(os.path.abspath(args.binary))
    try:
        d = Client.wait_for(app.port, strict=True)
        for e in files:
            if not re.search(args.k, name_of(e)):
                continue
            stem = os.path.splitext(name_of(e))[0].replace("/", "__")
            d.call("new_project")
            try:
                d.call("import_step", path=cached(e), keep_origin=True)
                n = len(d.call("get_state")["bodies"])
                for b in range(n):
                    d.call("export_brep", body=b, path=os.path.join(
                        os.path.abspath(args.out), f"{stem}-b{b}.brep"))
            except (ConnectionError, TimeoutError):
                raise
            except Exception as err:  # noqa: BLE001 -- the app said no
                print(f"{stem}: not exported: {err}", flush=True)
                continue
            print(f"{stem}: {n} body(ies)", flush=True)
    finally:
        app.terminate()  # by its pid: the Popen's
        try:
            app.wait(timeout=10)
        except Exception:  # noqa: BLE001
            app.kill()
            app.wait(timeout=10)
    return 0


def cmd_self_test(_args):
    """The grading on planted results, and every manifest's table."""
    import copy
    problems = []

    def expect(what, got, want):
        if got != want:
            problems.append(what)
            print(f"step-corpus self-test: {what}: {got!r}, want {want!r}")

    part = {"bodies": 1, "solids": 1, "faces": 12, "volume_mm3": 5000.0,
            "area_mm2": 1700.0, "centroid_mm": [1.0, 2.0, 3.0],
            "diagonal_mm": 100.0, "invalid": ""}
    good = {"import": part, "back": copy.deepcopy(part), "faces_split": 0}
    ref = {"volume_mm3": 5000.01, "surface_area_mm2": 1700.001,
           "centroid_mm": [1.0, 2.0, 3.0005]}

    def planted(**changes):
        """`good` with `import__key` or `back__key` (or a key of its own)
        changed."""
        r = copy.deepcopy(good)
        for key, v in changes.items():
            side, _, inner = key.partition("__")
            if inner:
                r[side][inner] = v
            else:
                r[key] = v
        return r

    def classes(result):
        return status_of(grade(result, ref))

    expect("a sound file", classes(good), "pass")
    for what, result, want in (
            ("a stated volume missed", planted(
                import__volume_mm3=5000.2, back__volume_mm3=5000.2),
             "fail: reference"),
            ("a stated area missed", planted(
                import__area_mm2=1700.1, back__area_mm2=1700.1),
             "fail: reference"),
            ("a stated centroid missed", planted(
                import__centroid_mm=[1.0, 2.0, 3.01],
                back__centroid_mm=[1.0, 2.0, 3.01]), "fail: reference"),
            ("a re-import with a face lost", planted(back__faces=11),
             "fail: roundtrip"),
            ("a re-import with a body lost", planted(back__bodies=0),
             "fail: roundtrip"),
            ("a re-import whose volume moved", planted(
                back__volume_mm3=5000.02), "fail: roundtrip"),
            ("a re-import whose centroid moved", planted(
                back__centroid_mm=[1.0, 2.0, 3.001]), "fail: roundtrip"),
            ("a re-import that is open", planted(back__invalid="2 free"),
             "fail: roundtrip"),
            ("an open body that comes back as open", planted(
                import__invalid="2 free", back__invalid="2 free"),
             "fail: invalid"),
            ("a face written as two halves", planted(
                faces_split=1, back__faces=13), "pass"),
            ("a face more than was split", planted(
                faces_split=1, back__faces=14), "fail: roundtrip"),
            ("an open body", planted(import__invalid="2 free"),
             "fail: invalid"),
            ("two faults, both named", planted(
                import__invalid="2 free", back__faces=11),
             "fail: invalid+roundtrip"),
            ("a file that does not open", {"error": "no"}, "fail: open"),
            ("an export refused", {"import": part, "export_error": "no"},
             "fail: export")):
        expect(what, classes(result), want)
    row = {"status": "pass", "accepted": accepted_of(good)}
    known = {"status": "known: roundtrip (a planted entry)",
             "accepted": accepted_of(good)}
    lost = planted(back__faces=11)
    moved = planted(import__volume_mm3=5000.0 * (1 + 2 * DRIFT_REL),
                    back__volume_mm3=5000.0 * (1 + 2 * DRIFT_REL))
    for what, r, result, want in (
            ("a pass", row, good, 0), ("no row", None, good, 1),
            ("a pass that fails", row, lost, 1),
            ("a known failure", known, lost, 0),
            ("a known failure that passes", known, good, 1),
            ("a known failure of another class", known, planted(
                import__invalid="2 free"), 1),
            ("a volume moved inside its tolerance", row, moved, 1),
            ("a face count moved", row, planted(
                import__faces=13, back__faces=13), 1),
            ("a row that says neither", {**row, "status": "ok"}, good, 1),
            ("a known class nobody grades", {
                **row, "status": "known: odd (x)"}, lost, 1)):
        expect(what, len(ratchet("planted", r, result, ref)), want)
    expect("the moved volume passes its tolerances", classes(moved), "pass")
    expect("the moved volume is drift", "DRIFT: volume_mm3" in ratchet(
        "planted", row, moved, ref)[0], True)
    for name in sorted(os.listdir(ROWS)):
        with open(os.path.join(HERE, "step-bakeoff-manifests", name)) as f:
            files = json.load(f)["files"]
        expect(f"{name}'s table", check_table(files, read_rows(name)), [])
        for file, r in read_rows(name).items():
            entry = r["status"].partition(" (")[2].rstrip(")").split("#")[0]
            if r["status"] != "pass":
                expect(f"{file}'s entry", os.path.isfile(
                    os.path.join(ROOT, entry)), True)
    print(f"step-corpus self-test: {len(problems)} problem(s)")
    return 1 if problems else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fetch")
    f.add_argument("manifest")
    r = sub.add_parser("run")
    r.add_argument("binary")
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument("manifest", nargs="?")
    g.add_argument("--dir")
    r.add_argument("--json")
    c = sub.add_parser("check")
    c.add_argument("binary")
    c.add_argument("manifest")
    c.add_argument("--shard", help="K/N: the files whose name hashes to K")
    c.add_argument("-k", default="", help="only files whose name has this")
    b = sub.add_parser("bless")
    b.add_argument("binary")
    b.add_argument("manifest")
    x = sub.add_parser("export-breps")
    x.add_argument("binary")
    x.add_argument("manifest")
    x.add_argument("out")
    x.add_argument("-k", default="", help="only files this pattern matches")
    sub.add_parser("self-test")
    args = ap.parse_args()
    return {"fetch": cmd_fetch, "run": cmd_run, "check": cmd_check,
            "bless": cmd_bless, "export-breps": cmd_export_breps, "self-test": cmd_self_test}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
