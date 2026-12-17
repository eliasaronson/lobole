# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Staged pipeline runner and receipt recorder for Loböle generators.

A generator is a Pipeline of stages that each build or open a project,
run studies or exact checks, save their project, and leave a structured receipt
(<out>/<stage>.json, schema lobole.stage-receipt/1).

See docs/scripting/sdk.md#staged-pipelines.
"""
from __future__ import annotations

import argparse
import ast
import copy
import hashlib
import inspect
import json
import os
import pickle
import runpy
import signal
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, cast

from lobole.client import (pop_observer, pop_request_hook, push_observer,
                           push_request_hook)
from lobole.errors import Refused, SdkError
from lobole.sdk import App, connect


RECEIPT_SCHEMA = "lobole.stage-receipt/1"
SUMMARY_SCHEMA = "lobole.pipeline-summary/1"
MEMO_SCHEMA = "lobole.stage-memo/1"
CODE_MEMO_SCHEMA = "lobole.code-memo/2"

MODES = ("default", "studies", "recompute", "check")

# Study requirement kinds that trigger solves in check_requirements when
# no cached result exists yet.
_STUDY_REQ_KINDS = frozenset((
    "study_probe", "flexure", "study_result", "motion_clean",
    "follower", "motion_value",
))

_ACTIVE_CURRENT: StageContext | None = None
_ACTIVE_TRACERS: list[_TraceState] = []
_HOOK_INSTALLED = False


class _StageTimeout(BaseException):
    """Raised on SIGALRM when an in-process stage outlives cap_s."""


def current() -> StageContext | None:
    """The active StageContext inside a running stage, or None."""
    return _ACTIVE_CURRENT


def _canonical_json(value: Any) -> str:
    def _default(v: Any) -> Any:
        if isinstance(v, os.PathLike):
            return os.fspath(v)
        raise TypeError(f"Object of type {type(v).__name__} is not JSON "
                        "serializable")

    return json.dumps(value, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False, default=_default)


def _sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1 << 16):
            h.update(chunk)
    return h.hexdigest()


def _safe_filename(name: str) -> str:
    out = "".join(c if c.isalnum() or c in "-_." else "_" for c in name.strip())
    return out or "memo"


def _plain_default(obj: Any) -> Any:
    """json.dumps' fallback for a receipt whose data is not plain: an
    array or a numpy scalar as its value, anything else as its repr."""
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if isinstance(obj, (set, frozenset)):
        return sorted(obj, key=repr)
    return repr(obj)


def _atomic_write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.",
                                    dir=str(path.parent))
    tmp = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, sort_keys=False)
            f.write("\n")
        tmp.replace(path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


def _is_git_checkout(d: Path) -> bool:
    """Whether `d` holds a repository git itself would find: a `.git`
    directory with a HEAD, or a `.git` file naming one (a worktree). An
    empty `.git` is not one. A sandbox makes one in /tmp as a mount point
    for each command it runs and removes it afterwards; taken for the repo
    root, it moved every module key of a pipeline under /tmp between two
    runs, and a fresh stage read as stale (its modules "missing")."""
    marker = d / ".git"
    try:
        if marker.is_dir():
            return (marker / "HEAD").is_file()
        if marker.is_file():
            with marker.open("r", encoding="utf-8", errors="replace") as f:
                return f.read(8) == "gitdir: "
    except OSError:
        pass
    return False


def _find_repo_root(start: Path) -> Path | None:
    cur = start.resolve()
    for parent in (cur, *cur.parents):
        if _is_git_checkout(parent):
            return parent
    return None


def _resolve_out(name: str, out: str | os.PathLike[str] | None,
                 anchor: Path) -> Path:
    scratch_env = os.environ.get("LOBOLE_SCRATCH")
    if out is None:
        base = Path(scratch_env) if scratch_env else anchor / "scratch"
        return (base / name).resolve()
    p = Path(out)
    if not p.is_absolute():
        if p.parts and p.parts[0] == "scratch":
            if scratch_env:
                rest = Path(*p.parts[1:]) if len(p.parts) > 1 else Path()
                return (Path(scratch_env) / rest).resolve()
            return (anchor / p).resolve()
        if scratch_env:
            return (Path(scratch_env) / p).resolve()
        return (anchor / p).resolve()
    resolved = p.resolve()
    default_scratch = (anchor / "scratch").resolve()
    if scratch_env and resolved.is_relative_to(default_scratch):
        rel = resolved.relative_to(default_scratch)
        return (Path(scratch_env) / rel).resolve()
    return resolved


def _portable(path: Path | None, root: Path | None) -> str | None:
    """A path a receipt stores: relative to the pipeline's output directory
    (`root`) when it lies inside it, so a copied scratch directory reads its
    receipts as its own; absolute only for a path outside it."""
    if path is None:
        return None
    if root is not None:
        try:
            return path.resolve().relative_to(root.resolve()).as_posix()
        except ValueError:
            pass
    return str(path)


def _same_output(prev: Any, cur: dict[str, Any]) -> bool:
    """Whether a receipt's stamp of its saved project still matches the disk.

    The files (names, sizes, mtimes) decide it. The path is compared only
    when both stamps carry it relative to the output directory: a receipt
    from before paths were relative carries an absolute one, which names
    where the scratch directory was, not what is in it."""
    if not isinstance(prev, dict):
        return False
    if prev.get("files") != cur.get("files"):
        return False
    pp, cp = prev.get("path"), cur.get("path")
    if (isinstance(pp, str) and isinstance(cp, str)
            and not Path(pp).is_absolute() and not Path(cp).is_absolute()):
        return pp == cp
    return True


def _stamp_output(path: Path | None,
                  base: Path | None = None) -> dict[str, Any] | None:
    """Lightweight disk stamp of a stage's saved project (.lob or .json),
    its path relative to `base` (the pipeline's output directory)."""
    if path is None or not path.exists():
        return None
    if path.is_file():
        st = path.stat()
        return {
            "path": _portable(path, base),
            "files": [{"rel": path.name, "size": st.st_size,
                       "mtime_ns": st.st_mtime_ns}],
        }
    if not path.is_dir():
        return None
    files: list[dict[str, Any]] = []
    for root, dirs, names in os.walk(path):
        dirs[:] = sorted(d for d in dirs if d != ".git")
        for fn in sorted(names):
            fp = Path(root) / fn
            if not fp.is_file():
                continue
            st = fp.stat()
            files.append({
                "rel": fp.relative_to(path).as_posix(),
                "size": st.st_size,
                "mtime_ns": st.st_mtime_ns,
            })
    files.sort(key=lambda r: r["rel"])
    return {"path": _portable(path, base), "files": files}


@dataclass
class _TraceState:
    read: set[str] = field(default_factory=set)
    written: set[str] = field(default_factory=set)
    executed: set[str] = field(default_factory=set)
    # load_json's files, and what was read of each ({entry: digest})
    json_files: set[Path] = field(default_factory=set)
    json_reads: dict[Path, dict[str, str]] = field(default_factory=dict)
    json_seen: set[tuple[int, tuple[Any, ...], str]] = field(
        default_factory=set)
    # the keys of the code memos this stage was answered from
    memo_keys: list[dict[str, Any]] = field(default_factory=list)


def _audit_hook(event: str, args: tuple[Any, ...]) -> None:
    if event == "subprocess.Popen":
        _python_child(args)
        return
    if not _ACTIVE_TRACERS or _QUIET[0]:
        return
    if event == "open":
        if not args or args[0] is None or isinstance(args[0], int):
            return
        try:
            raw = os.fspath(args[0])
        except TypeError:
            return
        mode = args[1] if len(args) > 1 else None
        flags = args[2] if len(args) > 2 else 0
        is_write = (
            (isinstance(mode, str) and any(c in mode for c in "wax+"))
            or (mode is None and isinstance(flags, int)
                and (flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT
                              | os.O_TRUNC | os.O_APPEND)) != 0)
        )
        tracer = _ACTIVE_TRACERS[-1]
        if is_write:
            tracer.written.add(raw)
        else:
            tracer.read.add(raw)
    elif event == "import":
        if len(args) >= 2 and args[1]:
            try:
                _ACTIVE_TRACERS[-1].read.add(os.fspath(args[1]))
            except TypeError:
                pass


def _ensure_audit_hook() -> None:
    global _HOOK_INSTALLED
    if not _HOOK_INSTALLED:
        sys.addaudithook(_audit_hook)
        _HOOK_INSTALLED = True


def _source_path_for(raw: str) -> Path | None:
    if not raw or raw.startswith("<"):
        return None
    try:
        p = Path(raw).resolve()
    except OSError:
        return None
    if p.parent.name == "__pycache__" and p.suffix == ".pyc":
        stem = p.name.split(".", 1)[0]
        cand = p.parent.parent / f"{stem}.py"
        if cand.is_file():
            p = cand.resolve()
    if not p.is_file():
        return None
    return p


def _static_local_imports(entry_file: Path, watch_roots: Sequence[Path],
                          seen: set[Path] | None = None) -> set[Path]:
    if seen is None:
        seen = set()
    if entry_file in seen or not entry_file.is_file():
        return seen
    seen.add(entry_file)
    try:
        tree = ast.parse(entry_file.read_text(encoding="utf-8"),
                         filename=str(entry_file))
    except (OSError, SyntaxError, UnicodeDecodeError):
        return seen
    bases = [entry_file.parent, *watch_roots]
    for node in ast.walk(tree):
        names: list[str] = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for mod_name in names:
            parts = mod_name.split(".")
            for base in bases:
                cand_py = (base / "/".join(parts)).with_suffix(".py")
                cand_pkg = base / "/".join(parts) / "__init__.py"
                top_py = (base / parts[0]).with_suffix(".py")
                for cand in (cand_py, cand_pkg, top_py):
                    if cand.is_file():
                        _static_local_imports(cand.resolve(), watch_roots,
                                              seen)
                        break
                else:
                    continue
                break
    return seen


_Keys = tuple[dict[str, str], dict[str, list[str]], dict[str, dict[str, str]]]


def _collect_watched_modules(
    raw_reads: Iterable[str],
    raw_writes: Iterable[str],
    extra_files: Iterable[Path],
    watch_roots: Sequence[Path],
    out_dir: Path,
    pipeline_dir: Path,
    repo_root: Path | None,
    t_start: float,
    allow_static_roots: bool = True,
    pipeline_file: Path | None = None,
    *,
    tracer: _TraceState | None = None,
    ran: _RanRecorder | None = None,
    imported: set[Path] | None = None,
    keep_out: bool = False,
) -> _Keys:
    """A stage's keys on the files under its watched roots: (modules
    {name: key}, ran {name: [qualified names]}, reads {name: {entry:
    digest}}). An imported module is keyed on its syntax tree and the
    bodies of the functions that ran (`ran`; every body when it is None
    or blind); a file read through load_json and nothing else, on what was
    read of it; any other file, on its bytes. A code memo the stage was
    answered from adds its own keys (`tracer.memo_keys`)."""
    written: set[Path] = set()
    for w in raw_writes:
        p = _source_path_for(w)
        if p is not None:
            written.add(p)

    raw: set[Path] = set()
    for r in raw_reads:
        p = _source_path_for(r)
        if p is not None:
            raw.add(p)
    candidates: set[Path] = set(raw)
    for ef in extra_files:
        p = _source_path_for(str(ef))
        if p is not None:
            candidates.add(p)

    # Catch non-callable constant modules imported by helper stage modules
    # without statically crawling pipeline_file itself (which imports all stages).
    if allow_static_roots:
        static_more: set[Path] = set()
        for c in list(candidates):
            if pipeline_file is not None and c == pipeline_file:
                continue
            if c.suffix == ".py" and any(c.is_relative_to(rt)
                                         for rt in watch_roots):
                _static_local_imports(c, watch_roots, static_more)
        candidates |= static_more

    # what ran, by file; what was read of each JSON; the memos' own keys
    ran_by: dict[Path, set[str] | None] = {}
    blind = ran is None or ran.blind is not None
    if ran is not None:
        for fname, quals in ran.ran.items():
            sp = _source_path_for(fname)
            if sp is not None:
                ran_by.setdefault(sp, set()).update(quals)  # type: ignore[union-attr]
    json_by: dict[Path, dict[str, str]] = {}
    if tracer is not None:
        for jp in tracer.json_files:
            json_by.setdefault(jp, {})
        for jp, entries in tracer.json_reads.items():
            json_by.setdefault(jp, {}).update(entries)
    memo_full: set[Path] = set()
    memo_py: set[Path] = set()
    for mk in (tracer.memo_keys if tracer is not None else []):
        for rel, key in (mk.get("modules") or {}).items():
            mp = _resolve_module_key(rel, pipeline_dir, repo_root)
            mp = _source_path_for(str(mp)) or mp
            candidates.add(mp)
            if key.startswith(_PY_KEY):
                memo_py.add(mp)
                cur = ran_by.setdefault(mp, set())
                if cur is not None:
                    cur.update((mk.get("ran") or {}).get(rel, []))
            elif key.startswith(_PYALL_KEY):
                memo_py.add(mp)
                memo_full.add(mp)
            elif key.startswith(_JSON_KEY):
                json_by.setdefault(mp, {}).update(
                    (mk.get("reads") or {}).get(rel, {}))
            else:
                raw.add(mp)
    candidates |= set(json_by)

    anchor = repo_root or pipeline_dir
    out_resolved = out_dir.resolve()
    keep: list[tuple[Path, str]] = []
    for p in sorted(candidates):
        if p in written:
            continue
        if p.is_relative_to(out_resolved) and not keep_out:
            continue
        if not any(p.is_relative_to(rt) for rt in watch_roots):
            continue
        try:
            key = p.relative_to(anchor).as_posix()
        except ValueError:
            key = str(p)
        keep.append((p, key))
    # the Python modules' keys are taken together: a constant is keyed
    # where any of them reads it (_py_keys)
    py_mods: dict[Path, set[str] | None] = {}
    for p, _key in keep:
        if p.suffix != ".py" or not p.is_file():
            continue
        if (imported is None or p in imported or p in memo_py) and not (
                blind or p in memo_full):
            py_mods[p] = set(ran_by.get(p) or ())
        else:
            py_mods[p] = None
    with _quiet():
        py_keys = _py_keys(py_mods)
    modules: dict[str, str] = {}
    ran_out: dict[str, list[str]] = {}
    reads_out: dict[str, dict[str, str]] = {}
    for p, key in keep:
        try:
            if p.stat().st_mtime > t_start:
                modules[key] = "edited during the run"
                continue
            with _quiet():
                if p in py_keys:
                    modules[key] = py_keys[p]
                    ran_set = py_mods[p]
                    if ran_set is not None and modules[key].startswith(
                            _PY_KEY):
                        ran_out[key] = sorted(ran_set)
                elif p in json_by and p not in raw:
                    entries = dict(sorted(json_by[p].items()))
                    modules[key] = _JSON_KEY + _sha256_text(
                        _canonical_json(entries))
                    reads_out[key] = entries
                else:
                    modules[key] = _sha256_file(p)
        except OSError:
            modules[key] = "missing"
    return (dict(sorted(modules.items())), dict(sorted(ran_out.items())),
            dict(sorted(reads_out.items())))


def _imported_files() -> set[Path]:
    """The source files of every module this process has imported."""
    out: set[Path] = set()
    for mod in list(sys.modules.values()):
        mf = getattr(mod, "__file__", None)
        sp = _source_path_for(mf) if mf else None
        if sp is not None:
            out.add(sp)
    return out


def _current_keys(
    keys: Mapping[str, str], ran: Mapping[str, Sequence[str]],
    reads: Mapping[str, Mapping[str, str]], resolve: Callable[[str], Path],
) -> dict[str, tuple[str, str | None]]:
    """{name: (the key it has now, in the kind it was taken, and for a JSON
    key the first entry that moved)} of a receipt's or memo's keys; the
    Python modules' taken together, as they were (_py_keys). A file gone
    is ("missing", None)."""
    out: dict[str, tuple[str, str | None]] = {}
    py: dict[Path, Iterable[str] | None] = {}
    names: dict[Path, str] = {}
    for rel, old in keys.items():
        p = resolve(rel)
        if not p.is_file():
            out[rel] = ("missing", None)
        elif str(old).startswith((_PY_KEY, _PYALL_KEY)):
            py[p] = (ran.get(rel) or ()) if str(old).startswith(_PY_KEY) \
                else None
            names[p] = rel
        else:
            out[rel] = _current_key(p, str(old), reads.get(rel))
    with _quiet():
        for p, k in _py_keys(py).items():
            out[names[p]] = (k, None)
    return out


def _current_key(path: Path, old: str,
                 reads: Mapping[str, str] | None) -> tuple[str, str | None]:
    """(the key a data file or other file has now, in the kind `old` was
    taken, and for a JSON key the first entry that moved)."""
    with _quiet():
        if old.startswith(_JSON_KEY):
            try:
                cur = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                return "unreadable", None
            entries = {}
            moved = None
            for name, dig in sorted((reads or {}).items()):
                keys, kind = json.loads(name)
                now = _json_entry(cur, keys, kind)
                entries[name] = now
                if now != dig and moved is None:
                    moved = ".".join(str(k) for k in keys) or "(root)"
            return (_JSON_KEY + _sha256_text(_canonical_json(entries)),
                    moved)
        return _sha256_file(path), None


def _resolve_module_key(key: str, pipeline_dir: Path,
                        repo_root: Path | None) -> Path:
    p = Path(key)
    if p.is_absolute():
        return p
    anchor = repo_root or pipeline_dir
    return anchor / p


def _mode_satisfies(prev_mode: str | None, cur_mode: str) -> bool:
    if cur_mode in ("recompute", "check"):
        return False
    if cur_mode == "studies":
        return prev_mode in ("studies", "recompute")
    if cur_mode == "default":
        return prev_mode in ("default", "studies", "recompute")
    return False


# ---------------------------------------------------------------------------
# What a stage's result depends on, finer than a file
# (docs/scripting/sdk.md#staged-pipelines: what a stage is keyed on).
#
# A Python module is keyed on its syntax tree without docstrings (comments
# are not in it), with the body of every function that did not run in the
# stage left out ("py:"; "pyall:" keeps every body). A JSON file read through
# load_json is keyed on the values the stage read ("json:"). Anything else
# is the SHA-256 of its bytes, as is a receipt's key from before.

_PY_KEY = "py:"
_PYALL_KEY = "pyall:"
_JSON_KEY = "json:"
_KEY_SALT = f"lobole.stages-keys/2 python {sys.version_info[0]}.{sys.version_info[1]}"

_QUIET = [0]          # >0: the pipeline's own reads, not the stage's


@contextmanager
def _quiet():
    _QUIET[0] += 1
    try:
        yield
    finally:
        _QUIET[0] -= 1


def _is_docstring(stmt: ast.stmt) -> bool:
    return (isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Constant)
            and isinstance(stmt.value.value, str))


class _DropDocstrings(ast.NodeTransformer):
    def _strip(self, node: Any) -> Any:
        body = getattr(node, "body", None)
        if body and _is_docstring(body[0]):
            node.body = body[1:] or [ast.Pass()]
        self.generic_visit(node)
        return node

    visit_Module = visit_ClassDef = _strip
    visit_FunctionDef = visit_AsyncFunctionDef = _strip


@dataclass
class _Refs:
    """What a piece of code can read: names (of its own module), `A.x` on
    an import alias, `from m import x`, an alias used as a value (the
    module escapes: anything of it can be read), and whether it reaches
    globals dynamically (`globals()`, `vars()`, `eval`, `__dict__`)."""
    names: set[str] = field(default_factory=set)
    attrs: set[tuple[str, str]] = field(default_factory=set)
    imports: set[tuple[str, str]] = field(default_factory=set)
    escapes: set[str] = field(default_factory=set)
    dynamic: bool = False


def _own_locals(fn: ast.AST) -> set[str]:
    """The names a function binds in its own scope (its arguments, what it
    assigns, the defs and classes it holds, `for`/`with`/`except` names),
    less what it declares `global` or imports: a name it binds shadows a
    module alias of that name everywhere in it. Nested scopes and
    comprehension targets are not its own."""
    out: set[str] = set()
    glob: set[str] = set()
    imported: set[str] = set()
    args = getattr(fn, "args", None)
    if isinstance(args, ast.arguments):
        for x in args.posonlyargs + args.args + args.kwonlyargs:
            out.add(x.arg)
        for va in (args.vararg, args.kwarg):
            if va is not None:
                out.add(va.arg)
    stack = list(getattr(fn, "body", []))
    while stack:
        n = stack.pop()
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef,
                          ast.ClassDef)):
            out.add(n.name)
            continue            # its own scope
        if isinstance(n, (ast.Lambda, ast.ListComp, ast.SetComp,
                          ast.DictComp, ast.GeneratorExp)):
            continue
        if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store,
                                                          ast.Del)):
            out.add(n.id)
        elif isinstance(n, ast.ExceptHandler) and n.name:
            out.add(n.name)
        elif isinstance(n, ast.Global):
            glob.update(n.names)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            for al in n.names:
                imported.add((al.asname or al.name).split(".")[0])
        stack.extend(ast.iter_child_nodes(n))
    return out - glob - imported


def _refs_of(node: ast.AST, aliases: Mapping[str, Any],
             shadowed: Iterable[str] = ()) -> _Refs:
    """What `node` can read (_Refs). `shadowed`: names that are not the
    module aliases of that name here (a function's own locals)."""
    r = _Refs()
    hidden = set(shadowed)
    al = {k: v for k, v in aliases.items() if k not in hidden}
    bases: set[int] = set()
    for n in ast.walk(node):
        if isinstance(n, ast.Attribute):
            v = n.value
            if isinstance(v, ast.Name) and v.id in al:
                r.attrs.add((v.id, n.attr))
                bases.add(id(v))
                if n.attr == "__dict__":
                    r.escapes.add(v.id)
            elif (isinstance(v, ast.Call) and isinstance(v.func, ast.Name)
                  and v.func.id == "__import__" and v.args
                  and isinstance(v.args[0], ast.Constant)
                  and isinstance(v.args[0].value, str)):
                # __import__("m").x
                r.imports.add((v.args[0].value, n.attr))
                bases.add(id(v.func))
        elif (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
              and n.func.id in ("getattr", "hasattr") and len(n.args) >= 2
              and isinstance(n.args[0], ast.Name) and n.args[0].id in al
              and isinstance(n.args[1], ast.Constant)
              and isinstance(n.args[1].value, str)):
            # getattr(M, "NAME", ...): an attribute by its name
            r.attrs.add((n.args[0].id, n.args[1].value))
            bases.add(id(n.args[0]))
        elif isinstance(n, ast.ImportFrom) and n.module:
            for a in n.names:
                r.imports.add((n.module, a.name))
        elif isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and (
                n.func.id == "globals"
                or (n.func.id == "vars" and not n.args)):
            # its own module's globals by name
            r.escapes.add("")
    for n in ast.walk(node):
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
            r.names.add(n.id)
            if n.id in ("eval", "exec"):
                r.dynamic = True
            if n.id == "__import__" and id(n) not in bases:
                r.dynamic = True
            if n.id in al and id(n) not in bases:
                r.escapes.add(n.id)
    return r


def _bound_names(stmt: ast.stmt) -> set[str]:
    out: set[str] = set()
    for n in ast.walk(stmt):
        if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store,
                                                          ast.Del)):
            out.add(n.id)
        elif isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef,
                            ast.ClassDef)):
            out.add(n.name)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            for a in n.names:
                out.add((a.asname or a.name).split(".")[0])
        elif isinstance(n, ast.Global):
            out.update(n.names)
    return out


_PURE_CALLS = frozenset((
    "dict", "list", "tuple", "set", "frozenset", "float", "int", "str",
    "bool", "round", "abs", "min", "max", "sum", "len", "sorted", "range",
    "zip", "enumerate", "reversed", "any", "all", "map", "filter"))
_PURE_MODULES = frozenset(("math", "np", "numpy", "os.path"))


def _pure(expr: ast.AST) -> bool:
    """Whether evaluating `expr` at import can do nothing but compute its
    value: no call but to a builtin constructor or math, no walrus, no
    yield. A lambda's body does not run there."""
    for n in ast.walk(expr):
        if isinstance(n, (ast.NamedExpr, ast.Yield, ast.YieldFrom,
                          ast.Await)):
            return False
        if isinstance(n, ast.Call):
            f = n.func
            if isinstance(f, ast.Name) and f.id in _PURE_CALLS:
                continue
            if isinstance(f, ast.Attribute):
                base = ast.unparse(f.value)
                if base in _PURE_MODULES:
                    continue
            return False
    return True


def _const_targets(stmt: ast.stmt) -> list[str] | None:
    """The names a module-level constant assignment binds (`X = ...`,
    `A, B = ...`, `X: T = ...` with a pure value), else None."""
    if isinstance(stmt, ast.Assign):
        names: list[str] = []
        for t in stmt.targets:
            elts = t.elts if isinstance(t, ast.Tuple) else [t]
            for e in elts:
                if not isinstance(e, ast.Name):
                    return None
                names.append(e.id)
        return names if _pure(stmt.value) else None
    if (isinstance(stmt, ast.AnnAssign) and isinstance(stmt.target, ast.Name)
            and stmt.value is not None and _pure(stmt.value)):
        return [stmt.target.id]
    return None


class _Skeleton(ast.NodeTransformer):
    """The module with every function's body taken out (its decorators,
    arguments and defaults stay: they run where the def does), each body's
    digest and what it reads kept by the function's qualified name."""

    def __init__(self, aliases: Mapping[str, Any]) -> None:
        self.stack: list[str] = []
        self.bodies: dict[str, list[str]] = {}
        self.body_refs: dict[str, _Refs] = {}
        self.aliases = aliases

    def visit_ClassDef(self, node: ast.ClassDef) -> Any:
        self.stack.append(node.name)
        self.generic_visit(node)
        self.stack.pop()
        return node

    def _func(self, node: Any) -> Any:
        qual = ".".join(self.stack + [node.name])
        body = ast.Module(body=node.body, type_ignores=[])
        self.bodies.setdefault(qual, []).append(
            _sha256_text(ast.dump(body)))
        r = _refs_of(body, self.aliases, _own_locals(node))
        prev = self.body_refs.get(qual)
        if prev is not None:
            r = _merge_refs(prev, r)
        self.body_refs[qual] = r
        node.body = [ast.Expr(ast.Constant(qual))]
        return node

    visit_FunctionDef = visit_AsyncFunctionDef = _func


def _merge_refs(a: _Refs, b: _Refs) -> _Refs:
    return _Refs(a.names | b.names, a.attrs | b.attrs, a.imports | b.imports,
                 a.escapes | b.escapes, a.dynamic or b.dynamic)


@dataclass
class _PyUnits:
    skeleton: str                       # the module: bodies, docstrings and
    #                                     constants out
    skeleton_refs: _Refs
    bodies: dict[str, list[str]]        # qualname -> its bodies' digests
    body_refs: dict[str, _Refs]
    consts: dict[str, str]              # a module-level constant -> digest
    const_refs: dict[str, _Refs]
    aliases: dict[str, set[str]]        # import alias -> module names
    docs: dict[str, list[str]]          # a def's or class's name -> its
    #                                     docstrings' digests ("" the module)
    doc_reads: set[str]                 # names whose `.__doc__` it reads
    reads_own_doc: bool                 # a bare `__doc__`: its own


_PY_UNITS: dict[str, _PyUnits | None] = {}
# where a pipeline keeps the units it parsed, by the source's digest
# (<out>/.py-units): a dry run parses only what changed
_PY_UNITS_DIR: list[Path | None] = [None]


def _py_units(path: Path) -> _PyUnits | None:
    """A module's units, or None when it does not parse (then it is keyed
    on its bytes)."""
    data = path.read_bytes()
    k = hashlib.sha256(_KEY_SALT.encode() + b"\0" + data).hexdigest()
    if k in _PY_UNITS:
        return _PY_UNITS[k]
    cache = (_PY_UNITS_DIR[0] / f"{k}.pickle"
             if _PY_UNITS_DIR[0] is not None else None)
    if cache is not None and cache.is_file():
        try:
            with _quiet(), cache.open("rb") as f:
                got = pickle.load(f)
            if isinstance(got, _PyUnits):
                _PY_UNITS[k] = got
                return got
        except (OSError, EOFError, pickle.UnpicklingError, AttributeError,
                ValueError):
            pass
    got = _parse_units(data, path)
    _PY_UNITS[k] = got
    if cache is not None and got is not None:
        try:
            cache.parent.mkdir(parents=True, exist_ok=True)
            tmp = cache.with_name(f"{cache.name}.tmp{os.getpid()}")
            with tmp.open("wb") as f:
                pickle.dump(got, f, protocol=pickle.HIGHEST_PROTOCOL)
            os.replace(tmp, cache)
        except OSError:
            pass
    return got


def _parse_units(data: bytes, path: Path) -> _PyUnits | None:
    try:
        tree = ast.parse(data, filename=str(path))
    except (SyntaxError, ValueError):
        return None
    docs: dict[str, list[str]] = {}
    doc_reads: set[str] = set()
    own = False
    # import alias -> every module it is bound to anywhere in the file
    aliases: dict[str, set[str]] = {}
    for node in ast.walk(tree):
        body = getattr(node, "body", None)
        if (isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef,
                              ast.AsyncFunctionDef))
                and body and _is_docstring(body[0])):
            docs.setdefault(getattr(node, "name", ""), []).append(
                _sha256_text(body[0].value.value))  # type: ignore[attr-defined]
        if isinstance(node, ast.Attribute) and node.attr == "__doc__":
            v = node.value
            if isinstance(v, ast.Name):
                doc_reads.add(v.id)
            elif isinstance(v, ast.Attribute):
                doc_reads.add(v.attr)
        elif isinstance(node, ast.Name) and node.id == "__doc__":
            own = True
        elif isinstance(node, ast.Import):
            for a in node.names:
                aliases.setdefault(a.asname or a.name.split(".")[0],
                                   set()).add(a.name if a.asname
                                              else a.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            # `from pkg import mod` may bind a module: the stage's modules
            # say whether one is called that (`_py_keys`)
            for a in node.names:
                aliases.setdefault(a.asname or a.name, set()).add(
                    f"{node.module}.{a.name}")
    tree = _DropDocstrings().visit(tree)
    # module-level constants: a unit each, keyed only where something the
    # stage keys reads it; a name bound anywhere else at module level (or
    # rebound by a function's `global`) stays in the skeleton
    cands: dict[str, list[ast.stmt]] = {}
    other_bound: set[str] = set()
    for stmt in tree.body:
        names = _const_targets(stmt)
        if names is None:
            other_bound |= _bound_names(stmt) if not isinstance(
                stmt, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)
            ) else {stmt.name}
        else:
            for n in names:
                cands.setdefault(n, []).append(stmt)
    for g in ast.walk(tree):
        if isinstance(g, ast.Global):
            other_bound.update(g.names)
    sep: dict[int, ast.stmt] = {}
    for name, stmts in cands.items():
        if name in other_bound or len(stmts) > 1:
            continue
        s = stmts[0]
        if all(nm not in other_bound and len(cands[nm]) == 1
               for nm in (_const_targets(s) or [])):
            sep[id(s)] = s
    consts: dict[str, str] = {}
    const_refs: dict[str, _Refs] = {}
    for s in sep.values():
        dig = _sha256_text(ast.dump(s))
        r = _refs_of(s.value, aliases)  # type: ignore[attr-defined]
        for nm in _const_targets(s) or []:
            consts[nm] = dig
            const_refs[nm] = r
    tree.body = [s for s in tree.body if id(s) not in sep]
    sk = _Skeleton(aliases)
    tree = sk.visit(tree)
    return _PyUnits(_sha256_text(ast.dump(tree)), _refs_of(tree, aliases),
                    sk.bodies, sk.body_refs, consts, const_refs, aliases,
                    docs, doc_reads, own)


def _doc_reads(paths: Iterable[Path]) -> frozenset[str]:
    """The names whose docstring any of these modules reads (`X.__doc__`):
    a docstring read as data is keyed like code."""
    out: set[str] = set()
    for p in paths:
        if p.suffix != ".py":
            continue
        try:
            u = _py_units(p)
        except OSError:
            continue
        if u is not None:
            out |= u.doc_reads
    return frozenset(out)


def _py_keys(mods: Mapping[Path, Iterable[str] | None]) -> dict[Path, str]:
    """The keys of a stage's Python modules, taken together: each module's
    skeleton, the bodies of its functions that ran (`mods[path]`; every
    body when None: "pyall:"), the docstrings the stage reads as data, and
    the module-level constants something of that reads -- its own code,
    another module's through `alias.NAME` or `from m import NAME`, another
    constant -- found to a fixed point. A module used as a value (passed,
    `getattr` on it, its `__dict__`) has every constant read; so does
    every module when any of them reaches globals dynamically."""
    units: dict[Path, _PyUnits] = {}
    keys: dict[Path, str] = {}
    for p in mods:
        u = _py_units(p)
        if u is None:
            keys[p] = _sha256_file(p)
        else:
            units[p] = u
    by_stem: dict[str, list[Path]] = {}
    for p in units:
        by_stem.setdefault(p.stem, []).append(p)

    def targets(mod_name: str) -> list[Path]:
        return by_stem.get(mod_name.split(".")[-1], [])

    doc_names: set[str] = set()
    for u in units.values():
        doc_names |= u.doc_reads
    want: dict[Path, set[str]] = {p: set() for p in units}
    full: set[Path] = set()
    every = False
    seen: set[tuple[Path, str]] = set()
    work: list[tuple[Path, _Refs]] = []
    for p, u in units.items():
        ran = mods[p]
        work.append((p, u.skeleton_refs))
        for q, r in u.body_refs.items():
            if ran is None or q in set(ran):
                work.append((p, r))
    while work:
        p, r = work.pop()
        u = units[p]
        if r.dynamic:
            every = True
        for nm in r.names:
            if nm in u.consts and (p, nm) not in seen:
                seen.add((p, nm))
                want[p].add(nm)
                work.append((p, u.const_refs[nm]))
        hits: list[tuple[str, str]] = [
            (m, x) for a, x in r.attrs for m in u.aliases.get(a, ())]
        hits += list(r.imports)
        whole: list[Path] = [t for a in r.escapes
                             for m in u.aliases.get(a, ()) for t in targets(m)]
        if "" in r.escapes:         # globals(): its own, by name
            whole.append(p)
        for mod_name, x in hits:
            for t in targets(mod_name):
                tu = units[t]
                if x == "*":        # from m import *: all of it
                    whole.append(t)
                    continue
                if x in tu.consts and (t, x) not in seen:
                    seen.add((t, x))
                    want[t].add(x)
                    work.append((t, tu.const_refs[x]))
        for t in whole:
            if t not in full:
                full.add(t)
                for x, xr in units[t].const_refs.items():
                    if (t, x) not in seen:
                        seen.add((t, x))
                        want[t].add(x)
                        work.append((t, xr))
    for p, u in units.items():
        ran = mods[p]
        names = sorted(u.bodies) if ran is None else sorted(
            q for q in set(ran) if q in u.bodies)
        parts = [_KEY_SALT, u.skeleton]
        for q in names:
            parts.append(q + "=" + ",".join(u.bodies[q]))
        consts = sorted(u.consts) if every else sorted(want[p])
        for c in consts:
            parts.append(f"const {c}={u.consts[c]}")
        wanted = doc_names | ({""} if u.reads_own_doc else set())
        for n in sorted(wanted & set(u.docs)):
            parts.append(f"doc {n}=" + ",".join(u.docs[n]))
        keys[p] = ((_PYALL_KEY if ran is None else _PY_KEY)
                   + _sha256_text("\n".join(parts)))
    return keys


def _py_key(path: Path, ran: Iterable[str] | None,
            doc_names: Iterable[str] = ()) -> str:
    """One module's key on its own (`_py_keys` of it alone)."""
    del doc_names       # read from the module itself
    return _py_keys({path: ran})[path]


# --- what ran: sys.monitoring, one PY_START per code object ---------------
_RAN_RECORDERS: list[_RanRecorder] = []
_MON_TOOL: list[int | None] = [None]
_FORK_HOOKED = [False]
_OWN_CHILD = [0]      # >0: a child process the pipeline starts itself


@dataclass
class _RanRecorder:
    ran: dict[str, set[str]] = field(default_factory=dict)
    # a Python child (a fork, a pool, a python subprocess) runs code this
    # process cannot see: its modules are keyed whole
    blind: str | None = None


def _on_py_start(code: Any, _offset: int) -> Any:
    for rec in _RAN_RECORDERS:
        rec.ran.setdefault(code.co_filename, set()).add(code.co_qualname)
    return sys.monitoring.DISABLE


def _on_fork() -> None:
    for rec in _RAN_RECORDERS:
        rec.blind = rec.blind or "a fork"


def _ran_start() -> _RanRecorder:
    rec = _RanRecorder()
    mon = getattr(sys, "monitoring", None)
    if mon is None:
        rec.blind = "no sys.monitoring"
        return rec
    if _MON_TOOL[0] is None:
        for tid in (4, 3, 2, 1):
            try:
                mon.use_tool_id(tid, "lobole.stages")
            except ValueError:
                continue
            mon.register_callback(tid, mon.events.PY_START, _on_py_start)
            _MON_TOOL[0] = tid
            break
        else:
            rec.blind = "no free sys.monitoring tool"
            return rec
    if not _FORK_HOOKED[0] and hasattr(os, "register_at_fork"):
        os.register_at_fork(before=_on_fork)
        _FORK_HOOKED[0] = True
    _RAN_RECORDERS.append(rec)
    tool = _MON_TOOL[0]
    assert tool is not None
    # a code object another recorder saw was DISABLEd: see it again
    mon.restart_events()
    mon.set_events(tool, mon.events.PY_START)
    return rec


def _ran_stop(rec: _RanRecorder) -> None:
    if rec in _RAN_RECORDERS:
        _RAN_RECORDERS.remove(rec)
    mon = getattr(sys, "monitoring", None)
    if mon is not None and _MON_TOOL[0] is not None and not _RAN_RECORDERS:
        mon.set_events(_MON_TOOL[0], 0)


def _python_child(args: tuple[Any, ...]) -> None:
    """The audit hook's subprocess.Popen: a Python child blinds the
    recorders (the pipeline's own children excepted)."""
    if _OWN_CHILD[0] or not _RAN_RECORDERS:
        return
    try:
        exe, argv = args[0], args[1]
        first = (os.fspath(argv[0]) if isinstance(argv, (list, tuple))
                 and argv else os.fspath(argv) if argv else "")
        names = [os.path.basename(os.fspath(exe)) if exe else "",
                 os.path.basename(str(first).split()[0]) if first else ""]
    except (TypeError, IndexError, ValueError):
        names = ["?"]
    if any(n.startswith("python") or n == os.path.basename(sys.executable)
           or n == "?" for n in names):
        for rec in _RAN_RECORDERS:
            rec.blind = rec.blind or "a Python child process"


# --- JSON read through load_json, keyed on what was read ------------------
@dataclass
class _JsonRoot:
    path: Path
    pristine: Any
    tracer: _TraceState | None


def _json_at(obj: Any, keys: Sequence[Any]) -> tuple[bool, Any]:
    for k in keys:
        if not isinstance(obj, dict) or k not in obj:
            return False, None
        obj = obj[k]
    return True, obj


def _json_entry(obj: Any, keys: Sequence[Any], kind: str) -> str:
    """The digest of one read: `v` a value, `k` a dict's key set, `t` its
    type (a dict reached on the way to something below it)."""
    found, val = _json_at(obj, keys)
    if not found:
        return "missing"
    if kind == "k":
        return _sha256_text(_canonical_json(
            sorted(val) if isinstance(val, dict) else val))
    if kind == "t":
        return type(val).__name__
    return _sha256_text(_canonical_json(val))


def _entry_name(keys: Sequence[Any], kind: str) -> str:
    return json.dumps([list(keys), kind])


def _record_read(root: _JsonRoot, keys: tuple[Any, ...], kind: str) -> None:
    if _QUIET[0] or not _ACTIVE_TRACERS:
        return
    tracer = _ACTIVE_TRACERS[-1]
    seen = (id(root), keys, kind)
    if seen in tracer.json_seen:
        return
    tracer.json_seen.add(seen)
    if tracer is not root.tracer:
        # loaded before this stage began: what it read at load is not
        # known here, so the whole file is
        tracer.read.add(str(root.path))
        return
    entries = tracer.json_reads.setdefault(root.path, {})
    name = _entry_name(keys, kind)
    if name not in entries:
        entries[name] = _json_entry(root.pristine, keys, kind)


def _plain(obj: Any) -> Any:
    if isinstance(obj, _TrackedDict):
        return {k: _plain(v) for k, v in dict.items(obj)}
    if isinstance(obj, list):
        return [_plain(v) for v in obj]
    return obj


class _TrackedDict(dict):  # type: ignore[type-arg]
    """A dict from load_json that records what is read of it: a value
    (`d[k]` of a leaf or a list), a key set (iteration, len, `in`, a missing
    key), or the whole subtree (compared, printed, copied, pickled or
    changed). A dict below it is handed out tracked in turn."""

    __slots__ = ("_lj_keys", "_lj_root")
    _lj_keys: tuple[Any, ...]
    _lj_root: _JsonRoot

    def _lj(self, kind: str, keys: tuple[Any, ...] | None = None) -> None:
        _record_read(self._lj_root, self._lj_keys if keys is None else keys,
                     kind)

    def _child(self, k: Any, v: Any) -> Any:
        keys = self._lj_keys + (k,)
        if type(v) is dict:
            w = _TrackedDict(v)
            w._lj_root, w._lj_keys = self._lj_root, keys
            dict.__setitem__(self, k, w)
            v = w
        if isinstance(v, _TrackedDict):
            _record_read(self._lj_root, keys, "t")
        else:
            _record_read(self._lj_root, keys, "v")
        return v

    def __getitem__(self, k: Any) -> Any:
        try:
            v = dict.__getitem__(self, k)
        except KeyError:
            self._lj("k")
            raise
        return self._child(k, v)

    def get(self, k: Any, default: Any = None) -> Any:
        if dict.__contains__(self, k):
            return self[k]
        self._lj("k")
        return default

    def __contains__(self, k: Any) -> bool:
        self._lj("k")
        return dict.__contains__(self, k)

    def __iter__(self) -> Any:
        self._lj("k")
        return dict.__iter__(self)

    def __len__(self) -> int:
        self._lj("k")
        return dict.__len__(self)

    def keys(self) -> Any:
        self._lj("k")
        return dict.keys(self)

    def values(self) -> Any:
        self._lj("k")
        return [self._child(k, dict.__getitem__(self, k))
                for k in list(dict.keys(self))]

    def items(self) -> Any:
        self._lj("k")
        return [(k, self._child(k, dict.__getitem__(self, k)))
                for k in list(dict.keys(self))]

    def copy(self) -> dict[Any, Any]:
        return dict(self.items())

    __copy__ = copy

    def __deepcopy__(self, memo: dict[int, Any]) -> Any:
        self._lj("v")
        return copy.deepcopy(_plain(self), memo)

    def __reduce_ex__(self, protocol: Any) -> Any:
        self._lj("v")
        return (dict, (_plain(self),))

    def __eq__(self, other: object) -> bool:
        self._lj("v")
        return _plain(self) == _plain(other)

    def __ne__(self, other: object) -> bool:
        return not self.__eq__(other)

    __hash__ = None  # type: ignore[assignment]

    def __repr__(self) -> str:
        self._lj("v")
        return repr(_plain(self))

    def __or__(self, other: Any) -> Any:
        self._lj("v")
        return _plain(self) | _plain(other)

    def __ror__(self, other: Any) -> Any:
        self._lj("v")
        return _plain(other) | _plain(self)


def _mutator(name: str) -> Callable[..., Any]:
    base = getattr(dict, name)

    def method(self: _TrackedDict, *a: Any, **kw: Any) -> Any:
        self._lj("v")
        return base(self, *a, **kw)
    method.__name__ = name
    return method


for _m in ("__setitem__", "__delitem__", "__ior__", "pop", "popitem",
           "setdefault", "update", "clear"):
    setattr(_TrackedDict, _m, _mutator(_m))


def load_json(path: str | os.PathLike[str]) -> Any:
    """`json.load` of a data file, keyed on what the stage reads of it.

    Inside a stage (or a code memo) the stage is keyed on the values it
    read, by key path, not on the whole file: an edit to a value no code
    of the stage read leaves it fresh. Outside one it is `json.load`.
    A dict comes back as a dict subclass that records the reads; a list
    is read whole."""
    p = Path(path).resolve()
    if not _ACTIVE_TRACERS:
        with open(p, encoding="utf-8") as fh:
            return json.load(fh)
    tracer = _ACTIVE_TRACERS[-1]
    with _quiet():
        text = p.read_text(encoding="utf-8")
    tracer.json_files.add(p)
    root = _JsonRoot(path=p, pristine=json.loads(text), tracer=tracer)
    live = json.loads(text)
    if type(live) is not dict:
        _record_read(root, (), "v")
        return live
    w = _TrackedDict(live)
    w._lj_root, w._lj_keys = root, ()
    return w


# --- the content of the projects a stage writes and opens -----------------
_DIGEST_CACHE_FILE = ".content-digests.json"
# what a save writes about when and how long, not about what: a project
# saved twice from the same model differs in these alone (a requirement's
# evidence's `checked_at`, a motion result's `seconds`)
_VOLATILE_KEYS = ("checked_at", "seconds")
_VOLATILE_TOKENS = tuple(f'"{k}"'.encode() for k in _VOLATILE_KEYS)


def _strip_volatile(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {k: _strip_volatile(v) for k, v in obj.items()
                if k not in _VOLATILE_KEYS}
    if isinstance(obj, list):
        return [_strip_volatile(v) for v in obj]
    return obj


def _file_content_digest(fp: Path) -> str:
    """A file's bytes' SHA-256; a JSON file that holds a volatile key, its
    canonical JSON's without them."""
    data = fp.read_bytes()
    if fp.suffix == ".json" and any(tok in data for tok in _VOLATILE_TOKENS):
        try:
            return "j:" + _sha256_text(_canonical_json(
                _strip_volatile(json.loads(data))))
        except ValueError:
            pass
    return hashlib.sha256(data).hexdigest()
_WRITE_PREFIXES = ("save", "export", "render", "screenshot", "capture",
                   "write")


def _stat_stamp(path: Path) -> tuple[str, list[tuple[str, Path]]] | None:
    """(a digest of every file's name, size, times and inode, [(its name
    under `path`, the file)]): a cache key for the content digest. `.git`
    is left out."""
    rows: list[tuple[str, Path, os.stat_result]] = []
    if path.is_file():
        rows.append((path.name, path, path.stat()))
    elif path.is_dir():
        def walk(d: str, rel: str) -> None:
            # os.walk's order: a folder's files by name, then its folders
            with os.scandir(d) as it:
                ents = sorted(it, key=lambda e: e.name)
            subs = []
            for e in ents:
                if e.is_dir():
                    if e.name != ".git" and not e.is_symlink():
                        subs.append(e)
                elif e.is_file():
                    rows.append((f"{rel}{e.name}", Path(e.path), e.stat()))
            for e in subs:
                walk(e.path, f"{rel}{e.name}/")
        walk(str(path), "")
    else:
        return None
    h = hashlib.sha256()
    for r, _fp, s in rows:
        h.update(f"{r}\0{s.st_size}\0{s.st_mtime_ns}\0{s.st_ctime_ns}\0"
                 f"{s.st_ino}\n".encode())
    return h.hexdigest(), [(r, fp) for r, fp, _s in rows]


def content_digest(path: str | os.PathLike[str],
                   cache_dir: str | os.PathLike[str] | None = None
                   ) -> str | None:
    """The SHA-256 over a file's bytes, or a project folder's files (their
    names and bytes, `.git` left out; a JSON file without what a save
    writes about when and how long: `_VOLATILE_KEYS`), so the same model
    saved twice has one digest; None when it does not exist. Cached
    in `<cache_dir>/.content-digests.json` by the files' stat (size, times,
    inode), which a copy, an edit or a save all move."""
    p = Path(path).resolve()
    with _quiet():
        st = _stat_stamp(p)
        if st is None:
            return None
        stamp, files = st
        cache_p = (Path(cache_dir) / _DIGEST_CACHE_FILE
                   if cache_dir is not None else None)
        cache: dict[str, Any] = {}
        if cache_p is not None and cache_p.is_file():
            try:
                cache = json.loads(cache_p.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                cache = {}
        hit = cache.get(str(p))
        if isinstance(hit, dict) and hit.get("stamp") == stamp:
            return str(hit["digest"])
        h = hashlib.sha256()
        for rel, fp in files:
            h.update(rel.encode() + b"\0" + _file_content_digest(fp).encode()
                     + b"\n")
        digest = h.hexdigest()
        if cache_p is not None:
            cache[str(p)] = {"stamp": stamp, "digest": digest}
            try:
                _atomic_write_json(cache_p, cache)
            except OSError:
                pass
        return digest


def _paths_in(value: Any, depth: int = 0) -> Iterable[str]:
    if depth > 6:
        return
    if isinstance(value, str):
        if os.sep in value or value.endswith(".lob"):
            yield value
    elif isinstance(value, dict):
        for v in value.values():
            yield from _paths_in(v, depth + 1)
    elif isinstance(value, (list, tuple)):
        for v in value:
            yield from _paths_in(v, depth + 1)


def _canonical_study_ref(ref: Any, default_sim: int | None = None
                         ) -> dict[str, Any]:
    if isinstance(ref, dict):
        return dict(ref)
    if isinstance(ref, tuple) and len(ref) == 2:
        doc, st = ref
        doc_id = getattr(doc, "id", doc)
        if doc_id is None:
            raise SdkError(f"study ref document handle has no id: {ref!r}")
        return {"document": int(doc_id), "study": st}
    if default_sim is not None:
        return {"document": default_sim, "study": ref}
    raise SdkError(f"study ref must be {{document, study}} or "
                   f"(part_or_asm, study), got {ref!r}")


def _force_reuse_active(study_id: int, study_name: str) -> bool:
    raw = os.environ.get("LOBOLE_STAGES_FORCE_REUSE", "").strip()
    if not raw or raw == "0":
        return False
    if raw == "1" or raw.lower() == "all":
        return True
    wanted = {tok.strip() for tok in raw.split(",") if tok.strip()}
    return study_name in wanted or str(study_id) in wanted


def _receipt_has_fail(rec: dict[str, Any]) -> bool:
    if rec.get("standing") == "failed":
        return True
    return any(c.get("verdict") == "fail" for c in rec.get("claims", []))


def _receipt_has_unverifiable(rec: dict[str, Any]) -> bool:
    if rec.get("standing") == "unverified":
        return True
    claims = rec.get("claims", [])
    return any(c.get("verdict") == "unverifiable" for c in claims)


def _receipt_is_predicted(rec: dict[str, Any]) -> bool:
    if rec.get("standing") == "provisional":
        return True
    return any(
        c.get("basis") in ("predicted", "reported")
        for c in rec.get("claims", [])
    )


class StudyRow(dict[str, Any]):
    """Receipt study row that keeps its run result in memory off-disk."""

    def __init__(self, row: dict[str, Any], result: Mapping[str, Any] | None):
        super().__init__(row)
        self.result: dict[str, Any] | None = (
            cast(dict[str, Any], dict(result)) if result is not None else None
        )


class _NoApp:
    """st.app of a stage declared app=False: any use is refused, by name."""

    def __init__(self, stage: str) -> None:
        self._stage = stage

    def __getattr__(self, name: str) -> Any:
        raise SdkError(
            f"stage {self._stage!r} is declared app=False: it runs without "
            f"the app, so st.app.{name} is not available")


@dataclass
class StageDef:
    name: str
    fn: Callable[[StageContext], Any] | None = None
    script: str | None = None
    after: tuple[str, ...] = ()
    params: dict[str, Any] | Callable[[], dict[str, Any]] | None = None
    saves: str | None = None
    cap_s: float | None = None
    extra_args: tuple[str, ...] = ()
    check_fn: Callable[[StageContext], Any] | None = None
    app: bool = True


class StageContext:
    """Handle handed to a stage as `st`, and via `stages.current()`."""

    def __init__(
        self,
        pipeline: Pipeline,
        stage: StageDef,
        app: App,
        mode: str,
        building: bool,
        params_val: dict[str, Any],
        saves_path: Path | None,
        prev_saves_exists: bool,
        prev_receipt: dict[str, Any] | None,
    ) -> None:
        self.pipeline = pipeline
        self.name = stage.name
        self.out = pipeline.out
        self.app = app
        self.mode = mode
        self.building = building
        self.params = copy.deepcopy(params_val)
        self._saves_path = saves_path
        self._prev_saves_exists = prev_saves_exists
        self._prev_receipt = prev_receipt
        self._stage_def = stage

        self.data: dict[str, Any] = {}
        self._steps: list[dict[str, Any]] = []
        self._studies: list[dict[str, Any]] = []
        self._memos: list[dict[str, Any]] = []
        self._requirements: dict[str, Any] | None = None
        self._has_reported_req = False
        self._claims: list[dict[str, Any]] = []
        self._failures: list[dict[str, str]] = []
        self._failure_keys: set[tuple[str, str]] = set()
        self._adopted_from: dict[tuple[str, int, int], str] = {}
        self._adopted_seen_keys: set[tuple[str, int, int]] = set()
        self._adopted_once = False
        self._saved_early = False
        # the projects under `out` this stage handed the app to open (with
        # their content digest as it read them) and to write
        self._files_read: dict[Path, str | None] = {}
        self._files_written: set[Path] = set()

    def _observe_request(self, method: str, params: Any) -> None:
        """lobole.client's request hook: the paths under `out` a request
        names. A save, export or render writes; anything else reads."""
        if not params:
            return
        write = method.startswith(_WRITE_PREFIXES)
        out = self.out.resolve()
        for raw in _paths_in(params):
            try:
                p = Path(raw)
                p = (p if p.is_absolute() else Path.cwd() / p).resolve()
            except (OSError, ValueError):
                continue
            if p == out or not p.is_relative_to(out):
                continue
            if write:
                self._files_written.add(p)
            elif (p not in self._files_written and p not in self._files_read
                  and p.exists()):
                self._files_read[p] = content_digest(p, out)

    def _file_keys(self, saves_p: Path | None
                   ) -> tuple[dict[str, str], dict[str, str]]:
        """(inputs.files, outputs.files): {path under out: content
        digest}. A file it read and then changed is an output; its own
        saved project is never an input (adopting its previous results
        opens it)."""
        out = self.out.resolve()
        written = set(self._files_written)
        if saves_p is not None:
            written.add(saves_p.resolve())
        ins: dict[str, str] = {}
        for p, dig in self._files_read.items():
            if p in written:
                continue
            now = content_digest(p, out)
            if now != dig:
                written.add(p)
                continue
            if dig is not None:
                ins[p.relative_to(out).as_posix()] = dig
        outs: dict[str, str] = {}
        for p in written:
            dig = content_digest(p, out) if p.is_relative_to(out) else None
            if dig is not None:
                outs[p.relative_to(out).as_posix()] = dig
        return dict(sorted(ins.items())), dict(sorted(outs.items()))

    @property
    def failed(self) -> bool:
        return self.standing == "failed"

    @property
    def standing(self) -> str:
        return self._compute_standing()

    @property
    def saves_path(self) -> Path | None:
        return self._saves_path

    def saved(self, stage_name: str) -> Path:
        return self.pipeline.saved_path(stage_name)

    def fail(self, what: str, error: str) -> None:
        """Record a failure on this stage's receipt."""
        key = (str(what), str(error))
        if key not in self._failure_keys:
            self._failure_keys.add(key)
            self._failures.append({"what": str(what), "error": str(error)})

    def _observe_rpc(self, method: str, result: Any,
                     error: BaseException | None) -> None:
        if error is not None:
            self.fail(method, str(error))
            return
        if not isinstance(result, dict):
            return
        regen = result.get("regen")
        if isinstance(regen, dict) and regen.get("ok") is False:
            failed_rows = regen.get("failed") or []
            if failed_rows:
                for row in failed_rows:
                    fname = row.get("name", "?")
                    ferr = row.get("error", str(row))
                    self.fail(f"{method}: {fname}", str(ferr))
            else:
                for bucket in ("assemblies", "jobs", "drawings"):
                    for item in regen.get(bucket) or []:
                        doc_name = item.get("name") or item.get(
                            {"assemblies": "assembly", "jobs": "job",
                             "drawings": "drawing"}[bucket], "?")
                        for sub in item.get("failed") or []:
                            self.fail(
                                f"{method}: {doc_name}/{sub.get('owner', '?')}",
                                str(sub.get("error", sub)),
                            )
                if not any(regen.get(b) for b in ("assemblies", "jobs", "drawings")):
                    self.fail(method, f"regen.ok is false: {regen}")
        failed_feats = result.get("failed_features")
        if isinstance(failed_feats, list):
            for ff in failed_feats:
                part = ff.get("part", "?")
                feat = ff.get("feature", "?")
                self.fail(f"{method}: {part}/{feat}",
                          str(ff.get("error", ff)))
        batch_failed = result.get("failed")
        if method == "batch" and isinstance(batch_failed, list):
            for bf in batch_failed:
                self.fail(f"batch[{bf.get('call', '?')}]: "
                          f"{bf.get('method', '?')}",
                          str(bf.get("error", bf)))

    def _app_pid(self) -> int | None:
        """The pid of the instance this stage drives (`ping`), or None."""
        if not hasattr(self, "_pid"):
            self._pid = None
            try:
                self._pid = int(self.app.ping()["pid"])
            except Exception:  # noqa: BLE001 -- timing is best effort
                self._pid = None
        return self._pid

    def _app_cpu_s(self) -> float | None:
        """The app's CPU time so far (user + system, every thread), read from
        /proc; None where there is none to read."""
        pid = self._app_pid()
        if pid is None:
            return None
        try:
            with open(f"/proc/{pid}/stat", encoding="ascii") as f:
                fields = f.read().rsplit(")", 1)[1].split()
            # utime and stime are fields 14 and 15 of stat(5), counted from
            # the one after the command's closing parenthesis as 3
            ticks = int(fields[11]) + int(fields[12])
            return ticks / os.sysconf("SC_CLK_TCK")
        except (OSError, ValueError, IndexError):
            return None

    @contextmanager
    def step(self, name: str):
        """Times a step: its wall clock, the CPU the app spent in it
        (`app_cpu_s`, every thread) and this script's (`py_cpu_s`), and the
        host's 1-minute load as it started, so a slow step on a loaded
        machine can be told from one that does more work."""
        t0 = time.monotonic()
        app0 = self._app_cpu_s()
        py0 = time.process_time()
        load = os.getloadavg()[0] if hasattr(os, "getloadavg") else None
        ok = True
        try:
            yield
        except BaseException:
            ok = False
            raise
        finally:
            row: dict[str, Any] = {
                "step": name, "wall_s": round(time.monotonic() - t0, 3),
                "ok": ok,
                "py_cpu_s": round(time.process_time() - py0, 3)}
            app1 = self._app_cpu_s()
            if app0 is not None and app1 is not None:
                row["app_cpu_s"] = round(app1 - app0, 3)
            if load is not None:
                row["load"] = round(load, 1)
            self._steps.append(row)

    def hashes(
        self,
        *,
        documents: Sequence[Any] | None = None,
        studies: Sequence[Any] | None = None,
        motion_studies: Sequence[Any] | None = None,
        variables: Sequence[str] | None = None,
    ) -> dict[str, Any]:
        kw: dict[str, Any] = {}
        if documents is not None:
            kw["documents"] = [int(getattr(d, "id", d)) for d in documents]
        if studies is not None:
            kw["studies"] = [_canonical_study_ref(s) for s in studies]
        if motion_studies is not None:
            kw["motion_studies"] = [
                _canonical_study_ref(m) for m in motion_studies
            ]
        if variables is not None:
            kw["variables"] = list(variables)
        return cast(dict[str, Any], dict(self.app.input_hashes(**kw)))

    def adopt(self, path: str | os.PathLike[str] | None = None) -> dict[str, Any] | None:
        target = Path(path) if path is not None else self._saves_path
        if target is None or not target.exists():
            return None
        res = self.app.adopt_results(path=os.fspath(target))
        self._adopted_once = True
        for row in res.get("studies", []):
            kind = "fem" if "simulation" in row else "motion"
            doc_key = int(row.get("simulation") or row["document"])
            key = (kind, doc_key, int(row["study"]))
            self._adopted_seen_keys.add(key)
            if row.get("adopted") and row.get("from"):
                self._adopted_from[key] = str(row["from"])
        return cast(dict[str, Any], dict(res))

    def _ensure_adopted(self, key: tuple[str, int, int] | None = None) -> None:
        if self.mode in ("recompute", "check"):
            return
        if self._saves_path is None or not self._prev_saves_exists:
            return
        if self._saved_early or not self._saves_path.exists():
            return
        if not self._adopted_once or (
            key is not None and key not in self._adopted_seen_keys
        ):
            self.adopt(self._saves_path)

    def _resolve_fem_study(self, study: Any, simulation: Any = None
                           ) -> tuple[int, int, Mapping[str, Any]]:
        sims = self.app.list_simulations()["simulations"]
        if simulation is not None:
            sims = [
                sm for sm in sims
                if (isinstance(simulation, int) and sm["id"] == simulation)
                or (isinstance(simulation, str) and sm["name"] == simulation)
            ]
            if not sims:
                raise SdkError(f"no simulation matching {simulation!r}")
        if isinstance(study, dict):
            study_ref = study.get("id", study.get("study"))
        else:
            study_ref = study
        matches: list[tuple[int, int, Mapping[str, Any]]] = []
        for sm in sims:
            st_list = self.app.list_studies(simulation=sm["id"])["studies"]
            for row in st_list:
                if (isinstance(study_ref, int) and not isinstance(study_ref, bool)
                        and row["id"] == study_ref):
                    matches.append((sm["id"], sm["subject"]["id"], row))
                elif isinstance(study_ref, str) and row["name"] == study_ref:
                    matches.append((sm["id"], sm["subject"]["id"], row))
        if not matches:
            available = []
            for sm in sims:
                for row in self.app.list_studies(simulation=sm["id"])["studies"]:
                    available.append(f"{row['name']} ({row['id']})")
            raise SdkError(
                f"no FEM study matching {study!r}; available: "
                f"{', '.join(available) or 'none'}"
            )
        if len(matches) > 1:
            raise SdkError(
                f"FEM study {study!r} is ambiguous across simulations; pass "
                "simulation="
            )
        return matches[0]

    def _resolve_motion_study(self, study: Any, assembly: Any = None
                              ) -> tuple[int, Mapping[str, Any]]:
        asms = self.app.assemblies()
        if assembly is not None:
            want_id = getattr(assembly, "id", assembly)
            asms = [
                a for a in asms
                if (isinstance(want_id, int) and a["id"] == want_id)
                or (isinstance(want_id, str) and a["name"] == want_id)
            ]
            if not asms:
                raise SdkError(f"no assembly matching {assembly!r}")
        if isinstance(study, dict):
            study_ref = study.get("id", study.get("study"))
        else:
            study_ref = study
        prev_active = self.app.active()
        matches: list[tuple[int, Mapping[str, Any]]] = []
        try:
            for a in asms:
                self.app.set_active_part(part=a["id"])
                for row in self.app.list_motion_studies()["studies"]:
                    if (isinstance(study_ref, int)
                            and not isinstance(study_ref, bool)
                            and row["id"] == study_ref):
                        matches.append((a["id"], row))
                    elif isinstance(study_ref, str) and row["name"] == study_ref:
                        matches.append((a["id"], row))
        finally:
            if prev_active:
                self.app.set_active_part(part=prev_active)
        if not matches:
            raise SdkError(f"no motion study matching {study!r}")
        if len(matches) > 1:
            raise SdkError(
                f"motion study {study!r} is ambiguous across assemblies; "
                "pass assembly="
            )
        return matches[0]

    def study(self, study: Any, timeout_s: float | None = None, *,
              simulation: Any = None, **run_kw: Any) -> StudyRow:
        """Run or inspect an FEM study according to the pipeline mode."""
        sim_id, subject_id, st_row = self._resolve_fem_study(
            study, simulation=simulation)
        study_id = int(st_row["id"])
        study_name = str(st_row["name"])
        key = ("fem", sim_id, study_id)
        self._ensure_adopted(key)

        cur_hash_res = self.app.input_hashes(
            studies=[{"document": sim_id, "study": study_id}]
        )["studies"][0]
        cur_hash = cur_hash_res.get("input_hash")

        if self.mode == "default":
            ss = self.app.study_status(id=study_id, simulation=sim_id)
            if ss.get("has_results") and not ss.get("stale"):
                res = self.app.study_results(id=study_id, simulation=sim_id)
                row: dict[str, Any] = {
                    "study": study_id,
                    "name": study_name,
                    "input_hash": ss.get("input_hash") or cur_hash,
                    "how": "reused",
                }
                if key in self._adopted_from:
                    row["from"] = self._adopted_from[key]
                self._studies.append(dict(row))
                return StudyRow(row, res)
            row = {
                "study": study_id,
                "name": study_name,
                "input_hash": cur_hash,
                "how": "unchecked",
            }
            self._studies.append(dict(row))
            return StudyRow(row, None)

        want_recompute = self.mode in ("recompute", "check")
        held_reuse = _force_reuse_active(study_id, study_name)
        call_kw: dict[str, Any] = {
            "id": study_id,
            "simulation": sim_id,
            **run_kw,
        }
        if st_row.get("type") != "beam":
            call_kw.setdefault("async_", True)
        if want_recompute and not held_reuse:
            call_kw["recompute"] = True
        if timeout_s is not None and st_row.get("solver") == "calculix":
            call_kw["timeout_s"] = float(timeout_s)

        deadline = (time.monotonic() + float(timeout_s)
                    if timeout_s is not None else None)
        ans = self.app.run_study(**call_kw)
        reused = bool(ans.get("reused", False))
        if ans.get("started") and ans.get("running"):
            job_id = ans["job"]
            poll = 0.2
            while True:
                st_job = self.app.study_status(job=job_id)
                if not st_job.get("running"):
                    break
                if deadline is not None and time.monotonic() > deadline:
                    self.app.cancel_study(job=job_id)
                    self.fail(
                        f"study {study_name}",
                        f"timed out after {timeout_s:g} s; cancelled",
                    )
                    row = {
                        "study": study_id,
                        "name": study_name,
                        "input_hash": cur_hash,
                        "how": "unchecked",
                    }
                    self._studies.append(dict(row))
                    return StudyRow(row, None)
                time.sleep(poll)
                poll = min(1.0, poll * 1.5)
            if st_job.get("outcome") != "done":
                err_msg = (st_job.get("error")
                           or st_job.get("cancel_reason")
                           or st_job.get("outcome"))
                self.fail(f"study {study_name}", str(err_msg))
                row = {
                    "study": study_id,
                    "name": study_name,
                    "input_hash": cur_hash,
                    "how": "unchecked",
                }
                self._studies.append(dict(row))
                return StudyRow(row, None)
            res = self.app.study_results(id=study_id, simulation=sim_id)
            ss_after = self.app.study_status(id=study_id, simulation=sim_id)
            solve_s = (res.get("solve_seconds")
                       or ss_after.get("solve_seconds")
                       or st_job.get("seconds"))
            reused = False
        else:
            res = ans
            solve_s = res.get("solve_seconds")
            if res.get("cancelled"):
                self.fail(f"study {study_name}", "study was cancelled")

        how = "reused" if reused else "solved"
        row = {
            "study": study_id,
            "name": study_name,
            "input_hash": res.get("input_hash") or cur_hash,
            "how": how,
        }
        if not reused and solve_s is not None:
            row["solve_s"] = round(float(solve_s), 4)
        if reused and key in self._adopted_from:
            row["from"] = self._adopted_from[key]
        if want_recompute and how != "solved":
            self.fail(
                f"study {study_name}",
                f"--{self.mode} required solving study '{study_name}' "
                f"(id {study_id}), but got '{how}'",
            )
        self._studies.append(dict(row))
        return StudyRow(row, res)

    def motion(self, study: Any, timeout_s: float | None = None, *,
               assembly: Any = None, **run_kw: Any) -> StudyRow:
        """Run or inspect a motion study according to the pipeline mode."""
        asm_id, ms_row = self._resolve_motion_study(study, assembly=assembly)
        study_id = int(ms_row["id"])
        study_name = str(ms_row["name"])
        key = ("motion", asm_id, study_id)
        self._ensure_adopted(key)

        self.app.set_active_part(part=asm_id)
        cur_hash = self.app.input_hashes(
            motion_studies=[{"document": asm_id, "study": study_id}]
        )["motion_studies"][0]["input_hash"]

        if self.mode == "default":
            ms = self.app.motion_status(study=study_id)
            if ms.get("has_result") and not ms.get("stale"):
                res = ms["result"]
                row: dict[str, Any] = {
                    "study": study_id,
                    "name": study_name,
                    "input_hash": res.get("input_hash") or cur_hash,
                    "how": "reused",
                }
                if key in self._adopted_from:
                    row["from"] = self._adopted_from[key]
                self._studies.append(dict(row))
                return StudyRow(row, res)
            row = {
                "study": study_id,
                "name": study_name,
                "input_hash": cur_hash,
                "how": "unchecked",
            }
            self._studies.append(dict(row))
            return StudyRow(row, None)

        want_recompute = self.mode in ("recompute", "check")
        held_reuse = _force_reuse_active(study_id, study_name)
        leave_at = run_kw.pop("leave_at", None)
        leave_at_deg = run_kw.pop("leave_at_deg", None)
        leave_at_mm = run_kw.pop("leave_at_mm", None)
        trace = run_kw.pop("trace", None)
        include_poses = run_kw.pop("include_poses", False)

        call_kw: dict[str, Any] = {"study": study_id, "async_": True, **run_kw}
        if want_recompute and not held_reuse:
            call_kw["recompute"] = True

        deadline = (time.monotonic() + float(timeout_s)
                    if timeout_s is not None else None)
        ans = self.app.run_motion_study(**call_kw)
        reused = bool(ans.get("reused", False))
        if ans.get("started") and ans.get("running"):
            job_id = ans["job"]
            poll = 0.25
            while True:
                st_job = self.app.study_status(job=job_id)
                if not st_job.get("running"):
                    break
                if deadline is not None and time.monotonic() > deadline:
                    self.app.cancel_study(job=job_id)
                    self.fail(
                        f"motion study {study_name}",
                        f"timed out after {timeout_s:g} s; cancelled",
                    )
                    row = {
                        "study": study_id,
                        "name": study_name,
                        "input_hash": cur_hash,
                        "how": "unchecked",
                    }
                    self._studies.append(dict(row))
                    return StudyRow(row, None)
                time.sleep(poll)
                poll = min(1.5, poll * 1.4)
            if st_job.get("outcome") != "done":
                err_msg = (st_job.get("error")
                           or st_job.get("cancel_reason")
                           or st_job.get("outcome"))
                self.fail(f"motion study {study_name}", str(err_msg))
                row = {
                    "study": study_id,
                    "name": study_name,
                    "input_hash": cur_hash,
                    "how": "unchecked",
                }
                self._studies.append(dict(row))
                return StudyRow(row, None)
            reused = False
            self.app.set_active_part(part=asm_id)
            status_kw: dict[str, Any] = {"study": study_id}
            if include_poses:
                status_kw["include_poses"] = True
            if trace is not None:
                status_kw["trace"] = trace
            res_run: Mapping[str, Any] = self.app.motion_status(**status_kw)["result"]
            solve_s = res_run.get("seconds") or st_job.get("seconds")
        else:
            self.app.set_active_part(part=asm_id)
            status_kw = {"study": study_id}
            if include_poses:
                status_kw["include_poses"] = True
            if trace is not None:
                status_kw["trace"] = trace
            res_run = self.app.motion_status(**status_kw).get("result") or ans
            solve_s = res_run.get("seconds")

        if (leave_at is not None or leave_at_deg is not None
                or leave_at_mm is not None):
            leave_kw: dict[str, Any] = {"study": study_id}
            if leave_at is not None:
                leave_kw["leave_at"] = leave_at
            if leave_at_deg is not None:
                leave_kw["leave_at_deg"] = leave_at_deg
            if leave_at_mm is not None:
                leave_kw["leave_at_mm"] = leave_at_mm
            self.app.run_motion_study(**leave_kw)

        how = "reused" if reused else "solved"
        row = {
            "study": study_id,
            "name": study_name,
            "input_hash": res_run.get("input_hash") or cur_hash,
            "how": how,
        }
        if not reused and solve_s is not None:
            row["solve_s"] = round(float(solve_s), 4)
        if reused and key in self._adopted_from:
            row["from"] = self._adopted_from[key]
        if want_recompute and how != "solved":
            self.fail(
                f"motion study {study_name}",
                f"--{self.mode} required solving motion study '{study_name}' "
                f"(id {study_id}), but got '{how}'",
            )
        self._studies.append(dict(row))
        return StudyRow(row, res_run)

    def reading(
        self,
        row: StudyRow | dict[str, Any] | None,
        reader: str | Sequence[str] | Callable[..., Any],
        *args: Any,
        **kwargs: Any,
    ) -> Any:
        """Read a number or probe from a study row, returning 'unchecked'
        whenever the study was not checked or solved."""
        if not row or row.get("how") == "unchecked":
            return "unchecked"
        result = row.result if isinstance(row, StudyRow) else row.get("result")
        if result is None:
            return "unchecked"
        if callable(reader):
            try:
                sig = inspect.signature(reader)
                params = [
                    p for p in sig.parameters.values()
                    if p.kind in (inspect.Parameter.POSITIONAL_ONLY,
                                  inspect.Parameter.POSITIONAL_OR_KEYWORD)
                ]
                has_varargs = any(
                    p.kind == inspect.Parameter.VAR_POSITIONAL
                    for p in sig.parameters.values()
                )
            except (TypeError, ValueError):
                return reader(result, *args, **kwargs)
            if not params and not has_varargs and not args:
                return reader(**kwargs)
            return reader(result, *args, **kwargs)
        keys = reader.split(".") if isinstance(reader, str) else list(reader)
        cur: Any = result
        for k in keys:
            if isinstance(cur, list) and k.isdigit():
                cur = cur[int(k)]
            else:
                cur = cur[k]
        return cur

    def memo(self, name: str, inputs: Any, fn: Callable[[], Any]) -> Any:
        """Memoize a costly JSON-returning computation keyed on `inputs`."""
        input_hash = _sha256_text(_canonical_json(inputs))
        memo_path = (self.out / "memos" / self.name
                     / f"{_safe_filename(name)}.json")
        if self.mode not in ("recompute", "check") and memo_path.is_file():
            try:
                cached = json.loads(memo_path.read_text(encoding="utf-8"))
                if (isinstance(cached, dict)
                        and cached.get("schema") == MEMO_SCHEMA
                        and cached.get("input_hash") == input_hash
                        and "value" in cached):
                    self._memos.append({
                        "memo": name,
                        "name": name,
                        "input_hash": input_hash,
                        "how": "reused",
                    })
                    return cached["value"]
            except (OSError, json.JSONDecodeError):
                pass
        value = fn()
        # Validate JSON-serializable cleanly without NaN/inf.
        _canonical_json(value)
        _atomic_write_json(memo_path, {
            "schema": MEMO_SCHEMA,
            "name": name,
            "input_hash": input_hash,
            "value": value,
        })
        self._memos.append({
            "memo": name,
            "name": name,
            "input_hash": input_hash,
            "how": "computed",
        })
        return value

    def code_memo(self, name: str, fn: Callable[[], Any]) -> Any:
        """Memoize a pure-Python computation across the pipeline's stages.

        `fn` is a module-level function of no arguments that talks to no
        app: what it returns is decided by the code it runs and the files
        it reads. On a miss it runs in a clean child process under the
        module trace, so what it depends on is exactly what it imported
        and opened there; its value is pickled to
        <out>/memos/code/<name>.pickle beside the SHA-256 of each of those
        files. Any stage answers from it while every one is unchanged, and
        hashing them puts them in that stage's own module trace, as if it
        had computed the value itself. `--recompute` and `--check` always
        compute."""
        mod_name = getattr(fn, "__module__", None)
        qual = getattr(fn, "__qualname__", "")
        if not mod_name or mod_name == "__main__" or "<" in qual:
            raise SdkError(
                f"code_memo {name!r}: {fn!r} is not a module-level function "
                "(a child process imports it by name)")
        path = (self.out / "memos" / "code"
                / f"{_safe_filename(name)}.pickle")
        if self.mode not in ("recompute", "check"):
            got = self._code_memo_load(path)
            if got is not None:
                self._memos.append({"memo": name, "name": name,
                                    "kind": "code", "input_hash": got[0],
                                    "how": "reused"})
                return got[1]
        roots = self.pipeline.watch_roots
        spec = {"module": mod_name, "qualname": qual, "path": str(path),
                "name": name, "sys_path": list(sys.path),
                "roots": [str(r) for r in roots], "out": str(self.out),
                "anchor": str(self.pipeline.repo_root
                              or self.pipeline.pipeline_dir)}
        _OWN_CHILD[0] += 1
        try:
            res = subprocess.run(
                [sys.executable, "-c", "import sys, lobole.stages as s; "
                 "sys.exit(s._exec_code_memo(sys.argv[1]))",
                 json.dumps(spec)],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        finally:
            _OWN_CHILD[0] -= 1
        if res.stdout:
            print(res.stdout, end="", flush=True)
        got = self._code_memo_load(path)
        if res.returncode != 0 or got is None:
            # not kept (a file edited while it ran, a value pickle refuses)
            # or it raised: computed here, where an error is the caller's
            value = fn()
            self._memos.append({"memo": name, "name": name, "kind": "code",
                                "input_hash": None,
                                "how": "computed (not kept)"})
            return value
        self._memos.append({"memo": name, "name": name, "kind": "code",
                            "input_hash": got[0], "how": "computed"})
        return got[1]

    def _code_memo_load(self, path: Path) -> tuple[str, Any] | None:
        """(digest, value) when every key the memo took is unchanged (its
        modules by what ran, its JSON by what was read, other files by
        their bytes); the stage takes the memo's keys as its own."""
        try:
            with _quiet(), path.open("rb") as f:
                head = pickle.load(f)
                if not (isinstance(head, dict)
                        and head.get("schema") == CODE_MEMO_SCHEMA
                        and isinstance(head.get("modules"), dict)):
                    return None
                ran = head.get("ran") or {}
                reads = head.get("reads") or {}
                try:
                    now = _current_keys(
                        head["modules"], ran, reads,
                        lambda key: _resolve_module_key(
                            key, self.pipeline.pipeline_dir,
                            self.pipeline.repo_root))
                except OSError:
                    return None
                if any(now[k][0] != v for k, v in head["modules"].items()):
                    return None
                value = pickle.load(f)
        except (OSError, EOFError, pickle.UnpicklingError, AttributeError,
                ImportError, ValueError):
            return None
        if _ACTIVE_TRACERS:
            _ACTIVE_TRACERS[-1].memo_keys.append(
                {"modules": head["modules"], "ran": ran, "reads": reads})
        return str(head.get("digest")), value

    def verify(self, *, ids: Sequence[int] | None = None,
               recompute: bool | None = None) -> dict[str, Any]:
        """Run App.verify_requirements and record counts and non-passing rows.

        When studies are off (`default` mode), study-backed requirements whose
        study has no current result are skipped so verifying does not solve
        them behind the caller's back; they stay `unchecked` in the summary.
        """
        self._ensure_adopted()
        want_recompute = (recompute if recompute is not None
                          else self.mode == "recompute")
        all_rows = self.app.list_requirements()["requirements"]
        if ids is not None:
            want_ids = set(ids)
            all_rows = [r for r in all_rows if r["id"] in want_ids]
        run_ids: list[int] | None = (
            [r["id"] for r in all_rows] if ids is not None else None
        )

        if self.mode == "default" and all_rows:
            current_fems, current_motions = self._current_study_ids()
            eligible: list[int] = []
            for r in all_rows:
                m = r.get("measure") or {}
                kind = m.get("kind", "")
                if "motion_study" in m:
                    if int(m["motion_study"]) in current_motions:
                        eligible.append(int(r["id"]))
                elif kind in ("motion_clean", "follower", "motion_value"):
                    if int(m.get("study", 0)) in current_motions:
                        eligible.append(int(r["id"]))
                elif kind in _STUDY_REQ_KINDS:
                    if int(m.get("study", 0)) in current_fems:
                        eligible.append(int(r["id"]))
                else:
                    eligible.append(int(r["id"]))
            run_ids = eligible

        if run_ids is None or run_ids:
            self.app.verify_requirements(
                ids=run_ids, recompute=want_recompute, raise_on_failure=False)
        out = self.app.list_requirements()
        rows = out.get("requirements", [])
        if ids is not None:
            want_ids = set(ids)
            rows = [r for r in rows if r["id"] in want_ids]
        counts = out.get("summary") or {
            st_k: sum(1 for r in rows if r.get("state") == st_k)
            for st_k in ("pass", "fail", "stale", "unresolved", "unchecked")
        }
        not_pass = [r for r in rows if r.get("state") != "pass"]
        self._has_reported_req = any(
            (r.get("measure") or {}).get("kind") == "reported" for r in rows
        )
        req_rec: dict[str, Any] = {"counts": counts, "not_pass": not_pass}
        if out.get("rules"):
            req_rec["rules"] = out["rules"]
        self._requirements = req_rec
        return cast(dict[str, Any], dict(out))

    def _current_study_ids(self) -> tuple[set[int], set[int]]:
        fems: set[int] = set()
        motions: set[int] = set()
        for sm in self.app.list_simulations()["simulations"]:
            for sr in self.app.list_studies(simulation=sm["id"])["studies"]:
                if sr.get("has_results") and not sr.get("stale"):
                    fems.add(int(sr["id"]))
        prev_active = self.app.active()
        try:
            for asm in self.app.assemblies():
                self.app.set_active_part(part=asm["id"])
                for ms in self.app.list_motion_studies()["studies"]:
                    if ms.get("has_result") and not ms.get("stale"):
                        motions.add(int(ms["id"]))
        finally:
            if prev_active:
                self.app.set_active_part(part=prev_active)
        return fems, motions

    def check(self, target: Any, *args: Any, name: str | None = None,
              **kwargs: Any) -> Any:
        """Call a verdict RPC (or ValidationReport) and keep its receipt."""
        label: str
        if callable(target):
            res = target(*args, **kwargs)
            label = str(name or getattr(target, "__name__", "check"))
        elif isinstance(target, str):
            res = self.app.call(target, **kwargs)
            label = str(name or target)
        else:
            res = target
            label = str(name or "check")

        if isinstance(res, dict) and isinstance(res.get("receipt"), dict):
            self._claims.append(copy.deepcopy(res["receipt"]))
            return res
        if (isinstance(res, dict) and "claims" in res
                and "standing" in res):
            self._claims.append(copy.deepcopy(res))
            return res
        if hasattr(res, "data") and hasattr(res, "current"):
            self._claims.append(self._validation_to_receipt(res.data, label))
            return res
        if isinstance(res, dict) and "ok" in res:
            verdict = "pass" if res["ok"] else "fail"
            self._claims.append({
                "schema": "designer.receipt/1",
                "standing": "verified" if res["ok"] else "failed",
                "claims": [{
                    "name": label,
                    "oracle": {"id": label, "version": "1"},
                    "verdict": verdict,
                    "basis": "verified",
                }],
            })
            return res
        raise SdkError(
            "st.check expected a verdict RPC carrying 'receipt', a "
            f"ValidationReport, or an {{ok}} answer; got {type(res).__name__}"
        )

    @staticmethod
    def _validation_to_receipt(data: dict[str, Any], label: str
                               ) -> dict[str, Any]:
        claims = []
        stage = str(data.get("stage", "validation"))
        for phase in ("geometry", "standing", "motion"):
            entry = data.get(phase)
            if not isinstance(entry, dict):
                continue
            status = entry.get("status", "not_checked")
            if status == "not_checked":
                continue
            verdict = ("pass" if status == "passed"
                       else "fail" if status == "failed"
                       else "unverifiable")
            claims.append({
                "name": f"{label}: {phase}",
                "oracle": {"id": f"lobole.validation/{stage}", "version": "1"},
                "verdict": verdict,
                "basis": "verified",
            })
        if not claims:
            status = data.get("status", "incomplete")
            verdict = ("pass" if status == "passed"
                       else "fail" if status == "failed"
                       else "unverifiable")
            claims.append({
                "name": label,
                "oracle": {"id": f"lobole.validation/{stage}", "version": "1"},
                "verdict": verdict,
                "basis": "verified",
            })
        if any(c["verdict"] == "fail" for c in claims):
            standing = "failed"
        elif any(c["verdict"] == "unverifiable" for c in claims):
            standing = "unverified"
        else:
            standing = "verified"
        return {
            "schema": "designer.receipt/1",
            "standing": standing,
            "claims": claims,
        }

    def study_totals(self) -> dict[str, int]:
        return {
            how: sum(1 for row in self._studies if row.get("how") == how)
            for how in ("solved", "reused", "unchecked")
        }

    def _compute_standing(self) -> str:
        if self._failures:
            return "failed"
        if any(not step.get("ok", True) for step in self._steps):
            return "failed"
        if self.mode in ("recompute", "check") and any(
            row.get("how") != "solved" for row in self._studies
        ):
            return "failed"
        if self._requirements is not None:
            for row in self._requirements.get("not_pass", []):
                if row.get("state") == "fail":
                    return "failed"
        if any(_receipt_has_fail(c) for c in self._claims):
            return "failed"

        if any(row.get("how") == "unchecked" for row in self._studies):
            return "unverified"
        if self._requirements is not None and self._requirements.get("not_pass"):
            return "unverified"
        if any(_receipt_has_unverifiable(c) for c in self._claims):
            return "unverified"

        has_req_pass = (
            self._requirements is not None
            and self._requirements.get("counts", {}).get("pass", 0) > 0
        )
        if not self._claims and not has_req_pass:
            return "unverified"

        if self._has_reported_req or any(_receipt_is_predicted(c) for c in self._claims):
            return "provisional"
        return "verified"


class Pipeline:
    """Declarative multi-stage pipeline with model-hash skipping & receipts."""

    def __init__(
        self,
        name: str,
        out: str | os.PathLike[str] | None = None,
        roots: Sequence[str | os.PathLike[str]] = (),
    ) -> None:
        self.name = name
        caller_file: Path | None = None
        frame = inspect.currentframe()
        if frame is not None and frame.f_back is not None:
            fname = frame.f_back.f_code.co_filename
            if fname and not fname.startswith("<"):
                caller_file = Path(fname).resolve()
        self.pipeline_file = caller_file
        self.pipeline_dir = (caller_file.parent if caller_file is not None
                             else Path.cwd().resolve())
        self.repo_root = _find_repo_root(self.pipeline_dir)
        anchor = self.repo_root or self.pipeline_dir
        self.out = _resolve_out(name, out, anchor)
        _PY_UNITS_DIR[0] = self.out / ".py-units"

        resolved_roots: list[Path] = [self.pipeline_dir]
        for r in roots:
            rp = Path(r)
            if not rp.is_absolute():
                rp = (self.pipeline_dir / rp)
            rp = rp.resolve()
            if rp not in resolved_roots:
                resolved_roots.append(rp)
        self.watch_roots = tuple(resolved_roots)

        self._stages: list[StageDef] = []
        self._by_name: dict[str, StageDef] = {}

    def stage(
        self,
        name: str,
        fn: Callable[[StageContext], Any] | None = None,
        *,
        script: str | None = None,
        after: Sequence[str] = (),
        params: dict[str, Any] | Callable[[], dict[str, Any]] | None = None,
        saves: str | None = None,
        cap_s: float | None = None,
        extra_args: Sequence[str] = (),
        check: Callable[[StageContext], Any] | None = None,
        app: bool = True,
    ) -> Callable[..., Any]:
        if name in self._by_name:
            raise SdkError(f"duplicate stage {name!r}")
        if fn is not None and script is not None:
            raise SdkError(f"stage {name!r}: pass either fn or script, not both")
        if not app and (script is None or saves is not None):
            raise SdkError(
                f"stage {name!r}: app=False is for a script= stage that "
                "saves no project (it runs without connecting to the app)")

        def _register(func: Callable[[StageContext], Any] | None) -> None:
            sd = StageDef(
                name=name,
                fn=func,
                script=script,
                after=tuple(after),
                params=params,
                saves=saves,
                cap_s=cap_s,
                extra_args=tuple(extra_args),
                check_fn=check,
                app=app,
            )
            self._stages.append(sd)
            self._by_name[name] = sd

        if script is not None or fn is not None:
            _register(fn)
            return fn if fn is not None else (lambda *_a, **_kw: None)

        def decorator(func: Callable[[StageContext], Any]
                      ) -> Callable[[StageContext], Any]:
            _register(func)
            return func

        return decorator

    def _saves_path(self, stage: StageDef) -> Path | None:
        if stage.saves is None:
            return None
        p = Path(stage.saves)
        return p.resolve() if p.is_absolute() else (self.out / p).resolve()

    def saved_path(self, stage_name: str) -> Path:
        if stage_name not in self._by_name:
            raise SdkError(
                f"unknown stage {stage_name!r}; stages: "
                f"{', '.join(s.name for s in self._stages)}"
            )
        p = self._saves_path(self._by_name[stage_name])
        if p is None:
            raise SdkError(
                f"stage {stage_name!r} does not save a project (saves=None)")
        return p

    def _receipt_path(self, stage_name: str) -> Path:
        return self.out / f"{stage_name}.json"

    def _load_receipt(self, stage_name: str) -> dict[str, Any] | None:
        p = self._receipt_path(stage_name)
        if not p.is_file():
            return None
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            return data if isinstance(data, dict) else None
        except (OSError, json.JSONDecodeError):
            return None

    def _ordered_stages(self) -> list[StageDef]:
        for s in self._stages:
            for dep in s.after:
                if dep not in self._by_name:
                    raise SdkError(
                        f"stage {s.name!r} names unknown dependency {dep!r}; "
                        f"stages: {', '.join(x.name for x in self._stages)}"
                    )
        visited: dict[str, int] = {}
        order: list[StageDef] = []

        def visit(sd: StageDef) -> None:
            st = visited.get(sd.name, 0)
            if st == 1:
                raise SdkError(f"cycle in stage dependencies involving "
                               f"{sd.name!r}")
            if st == 2:
                return
            visited[sd.name] = 1
            for dep in sd.after:
                visit(self._by_name[dep])
            visited[sd.name] = 2
            order.append(sd)

        for sd in self._stages:
            visit(sd)
        return order

    def _failed_first(self, selected: list[StageDef]) -> list[StageDef]:
        """The selected stages in an order their `after` allows, a stage
        whose last run failed as early as it can go: what failed last
        time is what most likely fails again, so it is found before the
        stages that need not precede it have run."""
        def failed(sd: StageDef) -> bool:
            rec = self._load_receipt(sd.name)
            return (rec is not None and rec.get("standing") == "failed"
                    and rec.get("ran") != "skipped")
        if not any(failed(sd) for sd in selected):
            return selected
        names = {sd.name for sd in selected}
        # what each must wait for: its `after`, directly or through a
        # stage not selected
        def needs(sd: StageDef, seen: set[str]) -> set[str]:
            out: set[str] = set()
            for dep in sd.after:
                if dep in seen:
                    continue
                seen.add(dep)
                if dep in names:
                    out.add(dep)
                else:
                    out |= needs(self._by_name[dep], seen)
            return out
        need = {sd.name: needs(sd, set()) for sd in selected}
        # a failed stage pulls what it needs forward with it
        urgent: set[str] = set()
        stack = [sd.name for sd in selected if failed(sd)]
        while stack:
            n = stack.pop()
            if n not in urgent:
                urgent.add(n)
                stack.extend(need[n])
        order = ([sd for sd in selected if sd.name in urgent]
                 + [sd for sd in selected if sd.name not in urgent])
        done: set[str] = set()
        out: list[StageDef] = []
        pending = list(order)
        while pending:
            for i, sd in enumerate(pending):
                if need[sd.name] <= done:
                    out.append(pending.pop(i))
                    done.add(sd.name)
                    break
            else:       # a cycle: _ordered_stages refuses it before here
                out.extend(pending)
                break
        return out

    def _evaluate_params(self, stage: StageDef
                         ) -> tuple[dict[str, Any], str, set[Path], set[str]]:
        if stage.params is None:
            return {}, _sha256_text("{}"), set(), set()
        if not callable(stage.params):
            val = dict(stage.params)
            return val, _sha256_text(_canonical_json(val)), set(), set()

        _ensure_audit_hook()
        tracer = _TraceState()
        _ACTIVE_TRACERS.append(tracer)
        prev_profile = sys.getprofile()

        def _prof(frame: Any, event: str, _arg: Any) -> None:
            if event == "call":
                tracer.executed.add(frame.f_code.co_filename)

        sys.setprofile(_prof)
        try:
            raw = stage.params()
        finally:
            sys.setprofile(prev_profile)
            _ACTIVE_TRACERS.pop()
        val = dict(raw) if raw is not None else {}
        extra: set[Path] = set()
        try:
            src = inspect.getsourcefile(stage.params)
            if src:
                extra.add(Path(src).resolve())
        except TypeError:
            pass
        for ex in tracer.executed:
            sp = _source_path_for(ex)
            if sp is not None:
                extra.add(sp)
        return (val, _sha256_text(_canonical_json(val)),
                extra, set(tracer.read))

    def _after_hashes(self, stage: StageDef) -> dict[str, str]:
        """What each `after` stage handed on: its saved project's input
        hash, or (a stage that saves none) its receipt data's digest."""
        out: dict[str, str] = {}
        for dep in stage.after:
            rec = self._load_receipt(dep)
            key = ("data" if self._by_name[dep].saves is None else "project")
            if rec and isinstance(rec.get("outputs"), dict):
                proj = rec["outputs"].get(key)
                if proj:
                    out[dep] = (f"data:{proj}" if key == "data"
                                else str(proj))
                    continue
            saves_p = self._saves_path(self._by_name[dep])
            if saves_p is not None and saves_p.exists():
                out[dep] = _sha256_text(_canonical_json(
                    _stamp_output(saves_p, self.out)))
            else:
                out[dep] = "missing"
        return out

    def _freshness(
        self,
        stage: StageDef,
        mode: str,
        force_set: set[str],
    ) -> tuple[bool, list[str], dict[str, Any], str, dict[str, Any] | None]:
        prev = self._load_receipt(stage.name)
        params_val, params_hash, _, _ = self._evaluate_params(stage)
        after_h = self._after_hashes(stage)
        moved: list[str] = []

        if stage.name in force_set or "*" in force_set:
            moved.append("forced")
        if mode == "recompute":
            moved.append("mode (recompute)")
        elif mode == "check":
            moved.append("mode (check)")

        if prev is None:
            return False, ["no previous receipt"], params_val, params_hash, None
        if prev.get("schema") != RECEIPT_SCHEMA:
            return False, ["receipt schema"], params_val, params_hash, prev
        if prev.get("standing") == "failed":
            moved.append("previous run failed")

        prev_inputs = prev.get("inputs") or {}
        prev_mode = prev_inputs.get("mode")
        if not _mode_satisfies(prev_mode, mode):
            moved.append(f"mode ({prev_mode!r} -> {mode!r})")
        if prev_inputs.get("params") != params_hash:
            moved.append("params")

        prev_after = prev_inputs.get("after") or {}
        if set(prev_after) != set(after_h):
            moved.append("after")
        else:
            for dep, cur_h in after_h.items():
                if prev_after.get(dep) != cur_h:
                    moved.append(f"after:{dep}")

        prev_mods = prev_inputs.get("modules") or {}
        now = _current_keys(
            prev_mods, prev_inputs.get("ran") or {},
            prev_inputs.get("reads") or {},
            lambda rel: _resolve_module_key(rel, self.pipeline_dir,
                                            self.repo_root))
        for rel, old_key in sorted(prev_mods.items()):
            cur, which = now[rel]
            if cur == "missing":
                moved.append(f"module:{rel} (missing)")
                continue
            if cur != old_key:
                moved.append(f"module:{rel}" + (f" [{which}]" if which
                                                 else ""))

        # the projects it opened, as it read them; what it wrote, as it
        # left them (a file damaged since, or rewritten by a rerun
        # upstream that handed on the same input hash, is not reused)
        for rel, dig in sorted((prev_inputs.get("files") or {}).items()):
            got = content_digest(self.out / rel, self.out)
            if got != dig:
                moved.append(f"file:{rel} " + ("(missing)" if got is None
                                               else "(changed since read)"))
        prev_outs = (prev.get("outputs") or {}).get("files") or {}
        for rel, dig in sorted(prev_outs.items()):
            got = content_digest(self.out / rel, self.out)
            if got != dig:
                moved.append(f"output:{rel} " + (
                    "(missing)" if got is None
                    else "(changed since it was written)"))

        saves_p = self._saves_path(stage)
        if saves_p is not None:
            cur_stamp = _stamp_output(saves_p, self.out)
            if cur_stamp is None:
                moved.append(f"saved:{stage.saves} (missing)")
            elif not _same_output(prev.get("output_file"), cur_stamp):
                moved.append(f"saved:{stage.saves}")

        return len(moved) == 0, moved, params_val, params_hash, prev

    def _run_check_mode(
        self,
        stage: StageDef,
        app: App,
        params_val: dict[str, Any],
        prev_receipt: dict[str, Any] | None,
        t0: float,
    ) -> dict[str, Any]:
        saves_p = self._saves_path(stage)
        if saves_p is None:
            raise SdkError(
                f"stage {stage.name!r} has no saved project (saves=None) "
                "to --check")
        if not saves_p.exists():
            raise SdkError(
                f"stage {stage.name!r}: saved project {saves_p} does not exist "
                "yet")

        st = StageContext(
            self, stage, app, mode="check", building=False,
            params_val=params_val, saves_path=saves_p,
            prev_saves_exists=True, prev_receipt=prev_receipt,
        )
        global _ACTIVE_CURRENT
        prev_cur = _ACTIVE_CURRENT
        _ACTIVE_CURRENT = st
        app._remote.observer = st._observe_rpc
        push_observer(st._observe_rpc)
        try:
            with st.step("open"):
                app.open_project(path=str(saves_p))
            with st.step("studies"):
                fem_rows = []
                motion_rows = []
                for sm in app.list_simulations()["simulations"]:
                    for sr in app.list_studies(simulation=sm["id"])["studies"]:
                        fem_rows.append((sm["id"], sr, st.study(sr["id"], simulation=sm["id"])))
                for asm in app.assemblies():
                    app.set_active_part(part=asm["id"])
                    for ms in app.list_motion_studies()["studies"]:
                        motion_rows.append((asm["id"], ms, st.motion(ms["id"], assembly=asm["id"])))
            reqs = app.list_requirements()["requirements"]
            if reqs:
                with st.step("requirements"):
                    st.verify(recompute=False)
            if stage.check_fn is not None:
                with st.step("check"):
                    stage.check_fn(st)
            if not st._claims and st._requirements is None:
                for _sim_id, sr, row in fem_rows:
                    if (sr.get("type") != "topology"
                            and isinstance(row.result, dict)
                            and isinstance(row.result.get("receipt"), dict)):
                        st.check(row.result)
                for _asm_id, _ms, row in motion_rows:
                    if (isinstance(row.result, dict)
                            and isinstance(row.result.get("receipt"), dict)):
                        st.check(row.result)
            outputs = _safe_input_hashes(app, saves_p, st, self.out)
        except BaseException as exc:
            st.fail(stage.name, str(exc))
            outputs = _safe_input_hashes(app, saves_p, st, self.out)
        finally:
            pop_observer(st._observe_rpc)
            app._remote.observer = None
            _ACTIVE_CURRENT = prev_cur

        wall_s = round(time.monotonic() - t0, 3)
        prev_inputs = (copy.deepcopy(prev_receipt["inputs"])
                       if prev_receipt and isinstance(prev_receipt.get("inputs"),
                                                     dict)
                       else {})
        prev_out_file = (copy.deepcopy(prev_receipt["output_file"])
                         if prev_receipt and "output_file" in prev_receipt
                         else _stamp_output(saves_p, self.out))
        receipt = _build_receipt(
            stage_name=stage.name,
            mode="check",
            ran="checked",
            wall_s=wall_s,
            standing=st.standing,
            inputs=prev_inputs,
            outputs=outputs,
            output_file=prev_out_file,
            st=st,
        )
        _atomic_write_json(self._receipt_path(stage.name), receipt)
        return receipt

    def _run_function_stage(
        self,
        stage: StageDef,
        app: App,
        mode: str,
        params_val: dict[str, Any],
        params_hash: str,
        after_h: dict[str, str],
        extra_param_files: set[Path],
        param_reads: set[str],
        prev_receipt: dict[str, Any] | None,
        emit: Callable[[str], None],
    ) -> dict[str, Any]:
        assert stage.fn is not None
        saves_p = self._saves_path(stage)
        prev_saves_exists = saves_p is not None and saves_p.exists()

        st = StageContext(
            self, stage, app, mode=mode, building=True,
            params_val=params_val, saves_path=saves_p,
            prev_saves_exists=prev_saves_exists, prev_receipt=prev_receipt,
        )
        t0 = time.monotonic()
        t_wall_start = time.time()

        _ensure_audit_hook()
        tracer = _TraceState()
        tracer.read.update(param_reads)
        _ACTIVE_TRACERS.append(tracer)
        prev_profile = sys.getprofile()

        def _prof(frame: Any, event: str, _arg: Any) -> None:
            if event == "call":
                tracer.executed.add(frame.f_code.co_filename)

        prev_cur = globals()["_ACTIVE_CURRENT"]
        globals()["_ACTIVE_CURRENT"] = st
        app._remote.observer = st._observe_rpc
        push_observer(st._observe_rpc)

        prev_alarm = None
        if stage.cap_s is not None:
            def _on_alarm(_signum: int, _frame: Any) -> None:
                raise _StageTimeout(
                    f"stage '{stage.name}' exceeded cap_s={stage.cap_s:g} s; "
                    "stopped"
                )
            prev_alarm = signal.signal(signal.SIGALRM, _on_alarm)
            signal.setitimer(signal.ITIMER_REAL, float(stage.cap_s))

        push_request_hook(st._observe_request)
        ran = _ran_start()
        sys.setprofile(_prof)
        try:
            app.new()
            stage.fn(st)
        except BaseException as exc:
            st.fail(stage.name, str(exc))
        finally:
            sys.setprofile(prev_profile)
            _ran_stop(ran)
            pop_request_hook(st._observe_request)
            if stage.cap_s is not None:
                signal.setitimer(signal.ITIMER_REAL, 0.0)
                if prev_alarm is not None:
                    signal.signal(signal.SIGALRM, prev_alarm)
            pop_observer(st._observe_rpc)
            app._remote.observer = None
            globals()["_ACTIVE_CURRENT"] = prev_cur
            _ACTIVE_TRACERS.pop()

        extra_files = set(extra_param_files)
        try:
            fn_src = inspect.getsourcefile(stage.fn)
            if fn_src:
                extra_files.add(Path(fn_src).resolve())
        except TypeError:
            pass
        for ex in tracer.executed:
            sp = _source_path_for(ex)
            if sp is not None:
                extra_files.add(sp)

        modules = _collect_watched_modules(
            tracer.read, tracer.written, extra_files, self.watch_roots,
            self.out, self.pipeline_dir, self.repo_root, t_wall_start,
            allow_static_roots=True, pipeline_file=self.pipeline_file,
            tracer=tracer, ran=ran, imported=_imported_files(),
        )
        return self._finalize_build(
            stage, st, app, mode, params_hash, after_h, modules,
            saves_p, prev_receipt, t0, emit,
        )

    def _run_script_stage(
        self,
        stage: StageDef,
        port: int,
        mode: str,
        params_val: dict[str, Any],
        params_hash: str,
        after_h: dict[str, str],
        prev_receipt: dict[str, Any] | None,
        emit: Callable[[str], None],
    ) -> dict[str, Any]:
        assert stage.script is not None
        script_p = Path(stage.script)
        if not script_p.is_absolute():
            script_p = self.pipeline_dir / script_p
        script_p = script_p.resolve()
        if not script_p.is_file():
            raise SdkError(
                f"stage {stage.name!r}: script not found: {script_p}")

        saves_p = self._saves_path(stage)
        receipt_p = self._receipt_path(stage.name)
        spec_fd, spec_name = tempfile.mkstemp(prefix=f".spec-{stage.name}-",
                                              suffix=".json",
                                              dir=str(self.out))
        spec_path = Path(spec_name)
        spec_data = {
            "pipeline_name": self.name,
            "out": str(self.out),
            "pipeline_dir": str(self.pipeline_dir),
            "pipeline_file": str(self.pipeline_file) if self.pipeline_file else None,
            "repo_root": str(self.repo_root) if self.repo_root else None,
            "watch_roots": [str(r) for r in self.watch_roots],
            "stage": stage.name,
            "script": str(script_p),
            "extra_args": list(stage.extra_args),
            "port": int(port),
            "mode": mode,
            "params": params_val,
            "params_hash": params_hash,
            "after": after_h,
            "saves_path": str(saves_p) if saves_p is not None else None,
            "stage_saves": {
                s.name: (str(self._saves_path(s))
                         if self._saves_path(s) is not None else None)
                for s in self._stages
            },
            "receipt_path": str(receipt_p),
            "prev_receipt": prev_receipt,
            "app": stage.app,
            "parent_pid": os.getpid(),
        }
        with os.fdopen(spec_fd, "w", encoding="utf-8") as f:
            json.dump(spec_data, f)

        env = dict(os.environ, PYTHONUNBUFFERED="1")
        pkg_parent = str(Path(__file__).resolve().parent.parent)
        old_pp = env.get("PYTHONPATH", "")
        if pkg_parent not in old_pp.split(os.pathsep):
            env["PYTHONPATH"] = (pkg_parent + (os.pathsep + old_pp
                                               if old_pp else ""))

        cmd = [
            sys.executable, "-u", "-c",
            "import sys, lobole.stages; "
            "sys.exit(lobole.stages._exec_stage_subprocess(sys.argv[1]))",
            str(spec_path),
        ]
        t0 = time.monotonic()
        stage_log = self.out / f"stage_{stage.name}.log"
        timed_out = False
        try:
            with stage_log.open("w", encoding="utf-8") as fh:
                proc = subprocess.Popen(
                    cmd, cwd=str(self.repo_root or self.pipeline_dir),
                    env=env, stdout=fh, stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    rc = proc.wait(timeout=stage.cap_s)
                except subprocess.TimeoutExpired:
                    timed_out = True
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    proc.wait()
                    rc = -9
            for line in stage_log.read_text(encoding="utf-8",
                                            errors="replace").splitlines():
                emit(line)
        finally:
            try:
                spec_path.unlink()
            except OSError:
                pass

        wall_s = round(time.monotonic() - t0, 3)
        if timed_out:
            receipt = _empty_failed_receipt(
                stage_name=stage.name,
                mode=mode,
                wall_s=wall_s,
                after_h=after_h,
                params_hash=params_hash,
                saves_p=saves_p,
                root=self.out,
                what="cap_s",
                error=f"stage '{stage.name}' exceeded cap_s={stage.cap_s:g} s; "
                      "stopped",
            )
            _atomic_write_json(receipt_p, receipt)
            emit("studies: solved=0 reused=0 unchecked=0")
            return receipt

        loaded = self._load_receipt(stage.name)
        if loaded is not None:
            if rc != 0 and loaded.get("standing") != "failed":
                loaded["standing"] = "failed"
                loaded.setdefault("failures", []).append({
                    "what": stage.name,
                    "error": f"stage exited with status {rc}",
                })
                _atomic_write_json(receipt_p, loaded)
            return loaded

        receipt = _empty_failed_receipt(
            stage_name=stage.name,
            mode=mode,
            wall_s=wall_s,
            after_h=after_h,
            params_hash=params_hash,
            saves_p=saves_p,
            root=self.out,
            what=stage.name,
            error=f"stage exited with status {rc} without writing a receipt",
        )
        _atomic_write_json(receipt_p, receipt)
        emit("studies: solved=0 reused=0 unchecked=0")
        return receipt

    def _finalize_build(
        self,
        stage: StageDef,
        st: StageContext,
        app: App,
        mode: str,
        params_hash: str,
        after_h: dict[str, str],
        modules: _Keys,
        saves_p: Path | None,
        prev_receipt: dict[str, Any] | None,
        t0: float,
        emit: Callable[[str], None] | None = None,
    ) -> dict[str, Any]:
        return _finalize_build_receipt(
            stage_name=stage.name,
            receipt_path=self._receipt_path(stage.name),
            st=st,
            app=app,
            mode=mode,
            params_hash=params_hash,
            after_h=after_h,
            modules=modules,
            saves_p=saves_p,
            prev_receipt=prev_receipt,
            t0=t0,
            emit=emit,
        )

    def run(
        self,
        *,
        port: int | None = None,
        only: Sequence[str] | None = None,
        from_stage: str | None = None,
        skip: Sequence[str] = (),
        force: Sequence[str] | None = None,
        mode: str = "default",
        dry_run: bool = False,
        keep_going: bool = False,
    ) -> int:
        if mode not in MODES:
            raise SdkError(f"unknown mode {mode!r} (accepted: "
                           f"{', '.join(MODES)})")

        ordered = self._ordered_stages()
        known = [s.name for s in ordered]
        known_set = set(known)

        def _validate_names(names: Iterable[str], flag: str) -> list[str]:
            out_names = []
            for n in names:
                if n not in known_set:
                    raise SdkError(
                        f"{flag}: unknown stage {n!r}; available stages: "
                        f"{', '.join(known)}"
                    )
                out_names.append(n)
            return out_names

        selected = list(ordered)
        if from_stage is not None:
            _validate_names([from_stage], "--from")
            idx = next(i for i, s in enumerate(selected)
                       if s.name == from_stage)
            selected = selected[idx:]
        if only is not None:
            only_set = set(_validate_names(only, "--only"))
            selected = [s for s in selected if s.name in only_set]
        if skip:
            skip_set = set(_validate_names(skip, "--skip"))
            selected = [s for s in selected if s.name not in skip_set]

        selected = self._failed_first(selected)

        if force is None:
            force_set: set[str] = set()
        elif len(force) == 0:
            force_set = {"*"}
        else:
            force_set = set(_validate_names(force, "--force"))

        if dry_run:
            # a fresh stage after one that runs runs too unless that one
            # hands on the same output (`rebuilt, unchanged`): it waits
            may_run: set[str] = set()
            for sd in selected:
                fresh, moved, _, _, _ = self._freshness(sd, mode, force_set)
                waits = [dep for dep in sd.after if dep in may_run]
                if not fresh:
                    may_run.add(sd.name)
                    why = ", ".join(moved)
                    print(f"  {sd.name}: stale ({why})", flush=True)
                elif waits:
                    may_run.add(sd.name)
                    print(f"  {sd.name}: fresh, unless "
                          f"{', '.join(waits)} hand(s) on a new output",
                          flush=True)
                else:
                    print(f"  {sd.name}: fresh", flush=True)
            return 0

        self.out.mkdir(parents=True, exist_ok=True)
        log_path = self.out / f"{self.name}.log"
        summary_path = self.out / f"{self.name}.json"

        t_pipe = time.monotonic()
        app: App | None = None
        summary_stages: dict[str, dict[str, Any]] = {}
        failed_upstream: set[str] = set()
        any_failed = False

        with log_path.open("w", encoding="utf-8") as log_f:
            def emit(msg: str) -> None:
                print(msg, flush=True)
                log_f.write(msg + "\n")
                log_f.flush()

            need_app = any(
                s.fn is not None or mode == "check"
                for s in selected
            )
            # a pipeline whose stages all run without the app (app=False)
            # connects to none
            any_app = need_app or any(s.app for s in selected)
            if need_app or (port is None and any_app):
                app = connect(port)
            run_port = (int(port) if port is not None else int(
                app._remote._address[1])  # type: ignore[union-attr]
                if app is not None else 0)

            def skip_dependents(failed: str, rest: list[StageDef]) -> None:
                """Every selected stage after `failed` (directly or not)
                is not run, and its receipt says why: a failed receipt
                naming the stage that failed and its first failure."""
                rec = self._load_receipt(failed) or {}
                first = (rec.get("failures") or [{}])[0]
                why = f"{failed} failed"
                if first.get("error"):
                    why += f" ({first.get('what')}: {first['error']})"
                for sd in rest:
                    if not any(dep in failed_upstream for dep in sd.after):
                        continue
                    failed_upstream.add(sd.name)
                    emit(f"== {sd.name} (not run: {why})")
                    _atomic_write_json(
                        self._receipt_path(sd.name), _empty_failed_receipt(
                            stage_name=sd.name, mode=mode, wall_s=0.0,
                            after_h=self._after_hashes(sd),
                            params_hash="", saves_p=self._saves_path(sd),
                            root=self.out,
                            what="upstream", error=f"not run: {why}",
                            ran="skipped"))
                    summary_stages[sd.name] = {
                        "ran": "skipped",
                        "standing": "failed",
                        "wall_s": 0.0,
                        "studies": {"solved": 0, "reused": 0,
                                    "unchecked": 0},
                    }

            try:
                for i_sd, sd in enumerate(selected):
                    if sd.name in failed_upstream:
                        continue

                    fresh, moved, params_val, params_hash, prev_rec = (
                        self._freshness(sd, mode, force_set)
                    )
                    if fresh and prev_rec is not None:
                        emit(f"== {sd.name}: reused")
                        updated = copy.deepcopy(prev_rec)
                        updated["ran"] = "reused"
                        updated["mode"] = mode
                        updated["wall_s"] = 0.0
                        # the stamp as this directory names it (a receipt
                        # copied from elsewhere named its own)
                        reused_p = self._saves_path(sd)
                        if reused_p is not None:
                            updated["output_file"] = _stamp_output(
                                reused_p, self.out)
                            if isinstance(updated.get("outputs"), dict):
                                updated["outputs"]["saves"] = _portable(
                                    reused_p, self.out)
                        _atomic_write_json(self._receipt_path(sd.name), updated)
                        totals = updated.get("totals") or {
                            how: sum(1 for r in updated.get("studies", [])
                                     if r.get("how") == how)
                            for how in ("solved", "reused", "unchecked")
                        }
                        emit(
                            f"studies: solved={totals['solved']} "
                            f"reused={totals['reused']} "
                            f"unchecked={totals['unchecked']}"
                        )
                        summary_stages[sd.name] = {
                            "ran": "reused",
                            "standing": updated.get("standing", "unverified"),
                            "wall_s": 0.0,
                            "studies": totals,
                        }
                        continue

                    emit(f"== {sd.name} ({', '.join(moved)})")
                    after_h = self._after_hashes(sd)

                    if mode == "check":
                        if self._saves_path(sd) is None:
                            if only is not None and sd.name in only:
                                raise SdkError(
                                    f"stage {sd.name!r} has no saved project "
                                    "(saves=None) to --check"
                                )
                            emit(f"  {sd.name}: skipped in --check (saves=None)")
                            continue
                        if app is None:
                            app = connect(run_port)
                        rec = self._run_check_mode(
                            sd, app, params_val, prev_rec, time.monotonic())
                        totals = rec["totals"]
                        emit(
                            f"studies: solved={totals['solved']} "
                            f"reused={totals['reused']} "
                            f"unchecked={totals['unchecked']}"
                        )
                    elif sd.script is not None:
                        rec = self._run_script_stage(
                            sd, run_port, mode, params_val, params_hash,
                            after_h, prev_rec, emit,
                        )
                    else:
                        if app is None:
                            app = connect(run_port)
                        _, _, extra_p, p_reads = self._evaluate_params(sd)
                        rec = self._run_function_stage(
                            sd, app, mode, params_val, params_hash,
                            after_h, extra_p, p_reads, prev_rec, emit,
                        )

                    emit(
                        f"== {sd.name}: {rec['ran']}, "
                        f"standing={rec['standing']} ({rec['wall_s']:.2f} s)"
                    )
                    totals = rec["totals"]
                    summary_stages[sd.name] = {
                        "ran": rec["ran"],
                        "standing": rec["standing"],
                        "wall_s": rec["wall_s"],
                        "studies": totals,
                    }
                    if rec["standing"] == "failed":
                        any_failed = True
                        failed_upstream.add(sd.name)
                        skip_dependents(sd.name, selected[i_sd + 1:])
                        if not keep_going:
                            break
            finally:
                if app is not None:
                    app.close()

            pipe_wall = round(time.monotonic() - t_pipe, 3)
            standings = [v["standing"] for v in summary_stages.values()]
            if any_failed or "failed" in standings:
                pipe_standing = "failed"
            elif not standings or "unverified" in standings:
                pipe_standing = "unverified"
            elif "provisional" in standings:
                pipe_standing = "provisional"
            else:
                pipe_standing = "verified"

            _atomic_write_json(summary_path, {
                "schema": SUMMARY_SCHEMA,
                "pipeline": self.name,
                "mode": mode,
                "standing": pipe_standing,
                "ok": not any_failed,
                "wall_s": pipe_wall,
                "stages": summary_stages,
            })
            emit("failed" if any_failed else "done")

        return 1 if any_failed else 0

    def main(self, argv: Sequence[str] | None = None) -> int:
        ap = argparse.ArgumentParser(
            description=f"{self.name} pipeline runner")
        ap.add_argument("--port", type=int, default=None,
                        help="running Loböle RPC port")
        ap.add_argument("--only", nargs="+", default=None,
                        help="run only these stages")
        ap.add_argument("--from", dest="from_stage", default=None,
                        help="resume from this stage onward")
        ap.add_argument("--skip", nargs="+", default=[],
                        help="omit these stages")
        ap.add_argument("--force", nargs="*", default=None,
                        help="run even when fresh (all stages if none named)")
        mg = ap.add_mutually_exclusive_group()
        mg.add_argument("--studies", action="store_true",
                        help="solve FEM and motion studies when inputs moved")
        mg.add_argument("--recompute", action="store_true",
                        help="force every study and memo to recompute")
        mg.add_argument("--check", action="store_true",
                        help="open each stage's saved project and recompute "
                             "every study")
        ap.add_argument("--dry-run", action="store_true",
                        help="report fresh/stale per stage and exit")
        ap.add_argument("--keep-going", action="store_true",
                        help="continue independent stages after a failure")
        args = ap.parse_args(list(argv) if argv is not None else None)

        def _split_list(vals: Sequence[str] | None) -> list[str] | None:
            if vals is None:
                return None
            out: list[str] = []
            for v in vals:
                for part in v.split(","):
                    if part.strip():
                        out.append(part.strip())
            return out

        mode = ("check" if args.check else "recompute" if args.recompute
                else "studies" if args.studies else "default")
        try:
            rc = self.run(
                port=args.port,
                only=_split_list(args.only),
                from_stage=args.from_stage,
                skip=_split_list(args.skip) or [],
                force=_split_list(args.force),
                mode=mode,
                dry_run=args.dry_run,
                keep_going=args.keep_going,
            )
        except SdkError as e:
            print(f"{self.name}: {e}", file=sys.stderr, flush=True)
            sys.exit(2)
        if argv is None:
            sys.exit(rc)
        return rc


def _safe_input_hashes(app: App, saves_p: Path | None,
                       st: StageContext,
                       root: Path | None) -> dict[str, Any]:
    try:
        ih = app.input_hashes()
        return {
            "project": ih.get("project"),
            "documents": ih.get("documents", []),
            "saves": _portable(saves_p, root),
        }
    except Exception as exc:
        st.fail("input_hashes", str(exc))
        return {
            "project": None,
            "documents": [],
            "saves": _portable(saves_p, root),
        }


def _build_receipt(
    *,
    stage_name: str,
    mode: str,
    ran: str,
    wall_s: float,
    standing: str,
    inputs: dict[str, Any],
    outputs: dict[str, Any],
    output_file: dict[str, Any] | None,
    st: StageContext,
) -> dict[str, Any]:
    totals = st.study_totals()
    rec: dict[str, Any] = {
        "schema": RECEIPT_SCHEMA,
        "stage": stage_name,
        "mode": mode,
        "ran": ran,
        "wall_s": wall_s,
        "standing": standing,
        "inputs": inputs,
        "outputs": outputs,
        "output_file": output_file,
        "steps": st._steps,
        "studies": st._studies,
        "totals": totals,
        "memos": st._memos,
        "claims": st._claims,
        "failures": st._failures,
        "data": st.data,
    }
    if st._requirements is not None:
        rec["requirements"] = st._requirements
    return rec


def _empty_failed_receipt(
    *,
    stage_name: str,
    mode: str,
    wall_s: float,
    after_h: dict[str, str],
    params_hash: str,
    saves_p: Path | None,
    root: Path | None,
    what: str,
    error: str,
    ran: str = "built",
) -> dict[str, Any]:
    """Minimal failed receipt: a subprocess stage that stopped early, or
    (`ran: skipped`) a stage not run because one before it failed."""
    return {
        "schema": RECEIPT_SCHEMA,
        "stage": stage_name,
        "mode": mode,
        "ran": ran,
        "wall_s": wall_s,
        "standing": "failed",
        "inputs": {
            "after": after_h,
            "params": params_hash,
            "mode": mode,
            "modules": {},
            "modules_digest": _sha256_text("{}"),
        },
        "outputs": {
            "project": None,
            "documents": [],
            "saves": _portable(saves_p, root),
        },
        "steps": [],
        "studies": [],
        "totals": {"solved": 0, "reused": 0, "unchecked": 0},
        "memos": [],
        "claims": [],
        "failures": [{"what": what, "error": error}],
        "data": {},
    }


def _wait_for_feature_builds(app: App, st: StageContext,
                             deadline_s: float = 3600.0) -> None:
    """Waits until no `feature` job runs (the heavy features an edit or
    the open left building); a deadline passed fails the stage rather than
    save the parts unbaked."""
    t0 = time.monotonic()
    while True:
        jobs = [j for j in app.background_jobs()["jobs"]
                if j["kind"] == "feature"]
        if not jobs:
            return
        if time.monotonic() - t0 > deadline_s:
            st.fail("save", "heavy features still building after "
                    f"{deadline_s:g} s: " + ", ".join(j["label"]
                                                      for j in jobs))
            return
        time.sleep(0.5)


def _finalize_build_receipt(
    *,
    stage_name: str,
    receipt_path: Path,
    st: StageContext,
    app: App | None,
    mode: str,
    params_hash: str,
    after_h: dict[str, str],
    modules: _Keys,
    saves_p: Path | None,
    prev_receipt: dict[str, Any] | None,
    t0: float,
    emit: Callable[[str], None] | None = None,
) -> dict[str, Any]:
    """Save a built stage's project (when non-failed) and write its receipt.

    A stage that saves a project hands the next one its project's input
    hash (`outputs.project`); one that saves none hands it its receipt's
    data (`outputs.data`, a digest): what it computed is its output, and a
    rerun that computed the same is `rebuilt, unchanged`."""
    if st.standing != "failed" and saves_p is not None:
        saves_p.parent.mkdir(parents=True, exist_ok=True)
        assert app is not None
        # Saved while a heavy feature still builds off the frame, a part
        # holds no baked geometry for it, and the next stage to open or
        # import it builds it again (docs/ui/long-operations.md#heavy-features).
        _wait_for_feature_builds(app, st)
        if st.standing != "failed":
            app.save_project(path=str(saves_p), force=True)

    if app is not None:
        outputs = _safe_input_hashes(app, saves_p, st, receipt_path.parent)
    else:
        outputs = {"project": None, "documents": [], "saves": None}
    try:
        outputs["data"] = _sha256_text(_canonical_json(st.data))
    except (TypeError, ValueError) as exc:
        st.fail("data", f"the receipt's data is not plain JSON: {exc}")
        outputs["data"] = None
        # The receipt is still written, its data made plain, so the
        # failure that left it so (a stage that raised before flattening
        # its data) reaches the receipt instead of dying in json.dump.
        st.data = json.loads(json.dumps(st.data, default=_plain_default))
    standing = st.standing
    output_file = (_stamp_output(saves_p, receipt_path.parent)
                   if saves_p is not None and standing != "failed" else None)

    key = "project" if saves_p is not None else "data"
    prev_out = (prev_receipt.get("outputs", {}).get(key)
                if prev_receipt else None)
    if (standing != "failed" and prev_receipt is not None
            and prev_receipt.get("standing") != "failed"
            and prev_out is not None
            and outputs.get(key) == prev_out):
        ran = "rebuilt, unchanged"
    else:
        ran = "built"

    files_in, files_out = st._file_keys(saves_p)
    outputs["files"] = files_out
    wall_s = round(time.monotonic() - t0, 3)
    mods, ran_keys, reads = modules
    inputs_obj = {
        "after": after_h,
        "params": params_hash,
        "mode": mode,
        "modules": mods,
        "modules_digest": _sha256_text(_canonical_json(mods)),
        "ran": ran_keys,
        "reads": reads,
        "files": files_in,
    }
    receipt = _build_receipt(
        stage_name=stage_name,
        mode=mode,
        ran=ran,
        wall_s=wall_s,
        standing=standing,
        inputs=inputs_obj,
        outputs=outputs,
        output_file=output_file,
        st=st,
    )
    _atomic_write_json(receipt_path, receipt)
    totals = receipt["totals"]
    line = (f"studies: solved={totals['solved']} "
            f"reused={totals['reused']} unchecked={totals['unchecked']}")
    if emit is not None:
        emit(line)
    else:
        print(line, flush=True)
    return receipt


def _exec_code_memo(spec_json: str) -> int:
    """StageContext.code_memo's child: import the function by name, run it
    under the module trace, and pickle its value beside its keys: every
    module it imported (by the functions that ran), every JSON it read
    through load_json (by what it read), every other file it opened under
    the watched roots or the pipeline's output (by its bytes)."""
    import importlib
    spec = json.loads(spec_json)
    sys.path[:] = list(spec["sys_path"])
    roots = [Path(r).resolve() for r in spec["roots"]]
    out = Path(spec["out"]).resolve()
    _PY_UNITS_DIR[0] = out / ".py-units"
    anchor = Path(spec["anchor"])
    _ensure_audit_hook()
    tracer = _TraceState()
    _ACTIVE_TRACERS.append(tracer)
    ran = _ran_start()
    t_start = time.time()
    try:
        obj: Any = importlib.import_module(spec["module"])
        for part in spec["qualname"].split("."):
            obj = getattr(obj, part)
        value = obj()
        # pickled while traced: a tracked dict in the value is read whole
        payload = pickle.dumps(value, protocol=pickle.HIGHEST_PROTOCOL)
    finally:
        _ran_stop(ran)
        _ACTIVE_TRACERS.pop()
    imported = _imported_files()
    # (a stage's output it read, under `out`, is kept as well: the memo
    # must not be answered once that output moved)
    mods, ran_out, reads = _collect_watched_modules(
        tracer.read, tracer.written, imported, [*roots, out], out,
        anchor, anchor, t_start, allow_static_roots=False,
        tracer=tracer, ran=ran, imported=imported, keep_out=True)
    for key, val in mods.items():
        if val in ("edited during the run", "missing"):
            print(f"code_memo {spec['name']}: {key} {val}; not kept",
                  flush=True)
            return 1
    path = Path(spec["path"])
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.tmp{os.getpid()}")
    with tmp.open("wb") as f:
        pickle.dump({"schema": CODE_MEMO_SCHEMA, "name": spec["name"],
                     "digest": _sha256_text(_canonical_json(mods)),
                     "modules": mods, "ran": ran_out, "reads": reads}, f)
        f.write(payload)
    os.replace(tmp, path)
    return 0


def _die_with_parent(parent: int | None) -> None:
    """A script stage runs in a session of its own, so that a cap_s stops
    all of it -- which a kill of its pipeline does not reach: the stage went
    on driving the app. It goes with its parent instead, and its own
    children with it: the kernel's parent-death signal where there is one
    (Linux), whose handler takes the stage's process group, and a watch of
    the parent's pid everywhere (macOS, and a parent gone before the signal
    was asked for)."""
    if not parent:
        return

    def take_all(*_: object) -> None:
        try:
            os.killpg(os.getpgrp(), signal.SIGKILL)
        finally:
            os._exit(1)

    if sys.platform.startswith("linux"):
        try:
            import ctypes
            libc = ctypes.CDLL(None, use_errno=True)
            signal.signal(signal.SIGTERM, take_all)
            libc.prctl(1, int(signal.SIGTERM))  # PR_SET_PDEATHSIG
        except (OSError, AttributeError, ValueError):
            pass
    if os.getppid() != parent:
        take_all()

    def watch() -> None:
        while os.getppid() == parent:
            time.sleep(0.2)
        take_all()

    import threading
    threading.Thread(target=watch, name="stage-parent-watch",
                     daemon=True).start()


def _exec_stage_subprocess(spec_path: str) -> int:
    spec = json.loads(Path(spec_path).read_text(encoding="utf-8"))
    _die_with_parent(spec.get("parent_pid"))
    out_dir = Path(spec["out"])
    pipeline_dir = Path(spec["pipeline_dir"])
    pipeline_file = (Path(spec["pipeline_file"])
                     if spec.get("pipeline_file") else None)
    repo_root = Path(spec["repo_root"]) if spec.get("repo_root") else None
    watch_roots = tuple(Path(r) for r in spec["watch_roots"])
    stage_name = str(spec["stage"])
    script_path = Path(spec["script"])
    saves_path = Path(spec["saves_path"]) if spec.get("saves_path") else None
    receipt_path = Path(spec["receipt_path"])
    prev_receipt = spec.get("prev_receipt")
    mode = str(spec["mode"])

    pipe = Pipeline(spec["pipeline_name"], out=out_dir, roots=watch_roots)
    pipe.pipeline_dir = pipeline_dir
    pipe.pipeline_file = pipeline_file
    pipe.repo_root = repo_root
    pipe.watch_roots = watch_roots
    for sname, spath in (spec.get("stage_saves") or {}).items():
        if sname == stage_name:
            sd_other = StageDef(name=sname, script=str(script_path), saves=spath)
        else:
            sd_other = StageDef(name=sname, saves=spath)
        pipe._stages.append(sd_other)
        pipe._by_name[sname] = sd_other
    if stage_name not in pipe._by_name:
        sd = StageDef(name=stage_name, script=str(script_path),
                      saves=spec["saves_path"])
        pipe._stages.append(sd)
        pipe._by_name[stage_name] = sd
    else:
        sd = pipe._by_name[stage_name]

    # an app=False stage runs without the app: st.app refuses every use
    app = connect(int(spec["port"])) if spec.get("app", True) else None
    st = StageContext(
        pipe, sd, app if app is not None else cast(App, _NoApp(stage_name)),
        mode=mode, building=True,
        params_val=spec["params"], saves_path=saves_path,
        prev_saves_exists=saves_path is not None and saves_path.exists(),
        prev_receipt=prev_receipt,
    )
    t0 = time.monotonic()
    t_wall_start = time.time()

    _ensure_audit_hook()
    tracer = _TraceState()
    _ACTIVE_TRACERS.append(tracer)
    global _ACTIVE_CURRENT
    prev_cur = _ACTIVE_CURRENT
    _ACTIVE_CURRENT = st
    if app is not None:
        app._remote.observer = st._observe_rpc
    push_observer(st._observe_rpc)
    push_request_hook(st._observe_request)
    ran = _ran_start()

    sys.argv = [str(script_path), "--port", str(spec["port"])] + list(
        spec.get("extra_args", []))
    if str(pipeline_dir) not in sys.path:
        sys.path.insert(0, str(pipeline_dir))

    try:
        if app is not None:
            app.new()
        runpy.run_path(str(script_path), run_name="__main__")
    except SystemExit as exc:
        if exc.code not in (None, 0):
            st.fail(stage_name, f"SystemExit({exc.code})")
    except BaseException as exc:
        st.fail(stage_name, str(exc))
    finally:
        _ran_stop(ran)
        pop_request_hook(st._observe_request)
        pop_observer(st._observe_rpc)
        if app is not None:
            app._remote.observer = None
        _ACTIVE_CURRENT = prev_cur
        _ACTIVE_TRACERS.pop()

    imported = _imported_files()
    extra_files = {script_path.resolve()} | imported
    imported.add(script_path.resolve())

    modules = _collect_watched_modules(
        tracer.read, tracer.written, extra_files, watch_roots,
        out_dir, pipeline_dir, repo_root, t_wall_start,
        allow_static_roots=False, pipeline_file=pipeline_file,
        tracer=tracer, ran=ran, imported=imported,
    )
    try:
        receipt = _finalize_build_receipt(
            stage_name=stage_name,
            receipt_path=receipt_path,
            st=st,
            app=app,
            mode=mode,
            params_hash=spec["params_hash"],
            after_h=spec["after"],
            modules=modules,
            saves_p=saves_path,
            prev_receipt=prev_receipt,
            t0=t0,
        )
    finally:
        if app is not None:
            app.close()
    return 1 if receipt["standing"] == "failed" else 0


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--_exec-stage":
        sys.exit(_exec_stage_subprocess(sys.argv[2]))
    sys.exit("lobole.stages is a library; run a generator's pipeline script")
