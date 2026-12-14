#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Require static diagnostics on each seeded error, not simply a failing mypy;
and the whole lobole package type-checks."""
import importlib.util
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]

# ctest reads 77 as "skipped". mypy is a DEV tool, not a build dependency:
# the nix shell carries it and CI's build-and-test installs it, but a
# stock-Ubuntu container built from the README's list has no reason to, and
# there this gate cannot run at all — it failed every such job with
# "No module named mypy" rather than saying so.
#
# A skip is only honest while the gate really runs somewhere, so the job that
# installs mypy ALSO runs this script directly (ci.yml, "Typing gate"): a
# dropped package is a red build there, not a quiet skip everywhere.
SKIP = 77
if importlib.util.find_spec('mypy') is None:
    print(f'inspection typing: SKIP — no mypy for this interpreter '
          f'({sys.executable}). nix-shell has it; apt: python3-mypy')
    sys.exit(SKIP)
# mypy's cache lives in the checkout's build directory, not a fresh temp dir:
# the generated python/lobole/rpc.py is ~16k lines and a cold check of the
# package costs ~40 CPU-s, which timed this gate out on a loaded machine. mypy
# re-checks any file whose content changed, so a warm cache only skips work.
# The fixtures and the package run with different options, and mypy drops a
# cache written under other options, so each has its own.
cache = str(ROOT / 'build' / 'mypy-cache' / 'fixtures')
package_cache = str(ROOT / 'build' / 'mypy-cache' / 'package')
os.makedirs(cache, exist_ok=True)
os.makedirs(package_cache, exist_ok=True)
with tempfile.TemporaryDirectory(prefix='inspection-mypy-') as scratch:
    env = dict(os.environ, MYPYPATH=str(ROOT / 'python'))
    base = [sys.executable, '-m', 'mypy', '--follow-imports=silent',
            '--show-error-codes', '--no-error-summary', '--no-pretty',
            '--cache-dir', cache]
    for name in ('inspection_valid', 'inspection_invalid', 'rpc_valid',
                 'rpc_invalid'):
        path = ROOT / 'tests/typing' / f'{name}.py'
        result = subprocess.run(base + [str(path)], env=env, text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        errors = {int(n) for n in re.findall(r':(\d+): error:', result.stdout)}
        expected = {i for i, line in enumerate(path.read_text().splitlines(), 1)
                    if '# type-error' in line}
        assert errors == expected, result.stdout
        assert result.returncode == (1 if expected else 0), result.stdout
    # The whole package type-checks, as a user's checker reads it: it ships
    # py.typed, so every signature in it is a claim about its API — the
    # generated stubs and the hand-written SDK alike. Run from a scratch
    # directory so the checkout's own python/ is found only through
    # MYPYPATH, as an installed package would be.
    package = subprocess.run(
        [sys.executable, '-m', 'mypy', '--show-error-codes',
         '--no-error-summary', '--no-pretty', '--cache-dir', package_cache,
         '-p', 'lobole'],
        env=env, text=True, capture_output=True, cwd=scratch)
    assert package.returncode == 0, package.stdout + package.stderr
print('inspection + rpc typing: valid fixtures and every seeded error '
      'verified, and the lobole package type-checks')
