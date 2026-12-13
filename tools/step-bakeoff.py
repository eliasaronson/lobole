#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How well the STEP reader does on files other programs wrote
(docs/interchange/README.md#the-step-bake-off). An occasional audit, like
tools/bench.py: how an OpenCASCADE upgrade or a reader patch is measured.

    tools/step-bakeoff.py fetch MANIFEST        the pinned files, into the cache
    tools/step-bakeoff.py run BINARY (MANIFEST | --dir DIR) [--json OUT]

A MANIFEST is JSON: {"corpus": name, "archive"?: {"url", "sha256"},
"files": [{"url" | "member", "sha256", "reference"?: {"volume_mm3",
"solids"?, "source"}}]}: a file is downloaded from its `url`, or read out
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
"""
import argparse
import glob
import hashlib
import json
import os
import shutil
import sys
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
    args = ap.parse_args()
    return cmd_fetch(args) if args.cmd == "fetch" else cmd_run(args)


if __name__ == "__main__":
    sys.exit(main())
