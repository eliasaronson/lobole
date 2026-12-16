#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# Print the site-packages folder of a python carrying the `mujoco` package,
# built from the dev shell's own nixpkgs, for LOBOLE_MUJOCO_SITE: what
# tests/mjcf_export_smoke.py appends to its path. The app links no MuJoCo
# and shell.nix carries no mujoco, so merges, worktrees and CI never build
# it; the nightly run asks for it here (docs/ui/testing.md#every-suite-runs-nightly).
#
#   LOBOLE_MUJOCO_SITE=$(tools/mujoco-site.sh) tools/ctest -L mjcf
#
# The python is the shell's (the same nixpkgs, the same version), or its
# compiled extension would not load; that is checked, and a mismatch fails.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
if [ "$(uname -s)" = Darwin ]; then
  echo "mujoco-site: no nix on macOS: pip install mujoco instead" >&2
  exit 1
fi
env="$(nix-build --no-out-link -E \
  'with import <nixpkgs> {}; python3.withPackages (ps: [ ps.mujoco ])')"
want="$("$root/tools/nix-run" \
  'python3 -c "import sys; print(\"%d.%d\" % sys.version_info[:2])"')"
have="$("$env/bin/python3" -c 'import sys; print("%d.%d" % sys.version_info[:2])')"
if [ "$want" != "$have" ]; then
  echo "mujoco-site: the shell's python is $want, mujoco's $have" >&2
  exit 1
fi
site="$env/lib/python$have/site-packages"
[ -d "$site/mujoco" ] || { echo "mujoco-site: no mujoco in $site" >&2; exit 1; }
echo "$site"
