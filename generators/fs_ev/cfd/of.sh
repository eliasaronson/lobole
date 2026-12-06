#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
#
# Run one command in OpenFOAM's environment (nixpkgs' `openfoam`, the ESI
# release, with its OpenMPI and ParaView): `of.sh simpleFoam -case X`.
# No nix-shell: nixpkgs' wrapper of each OpenFOAM binary sets PATH and
# sources the release's etc/bashrc, so this reads those two lines off one
# wrapper and applies them here, which also gives mpirun, foamDictionary
# and pvbatch. The store path is resolved once and cached.
set -euo pipefail
cache="${XDG_CACHE_HOME:-$HOME/.cache}/lobole-openfoam-path"
of=""
[ -f "$cache" ] && of=$(cat "$cache")
if [ -z "$of" ] || [ ! -x "$of/bin/simpleFoam" ]; then
  of=$(nix-build --no-out-link '<nixpkgs>' -A openfoam 2>/dev/null | tail -1)
  echo "$of" > "$cache"
fi
wrapper="$of/bin/simpleFoam"
set +eu
eval "$(grep -m1 '^ *export PATH=' "$wrapper")"
eval "$(grep -m1 '^ *source ' "$wrapper")"
set -e
exec "$@"
