#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
#
# The round's cases, one after another on NP cores (default 8), each in
# scratch/fs_ev/cfd/runs/<name>; a case whose result is there is skipped.
# Run the whole of it under a memory cap, in the background:
#   systemd-run --user --scope -p MemoryMax=8G generators/fs_ev/cfd/all.sh
# geometry.py must have run first (it needs an app instance).
#
#   c_* COARSE mesh, f_* FINE (cfd/case.py MESH_DELTA), the speed in m/s
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
runs="$root/scratch/fs_ev/cfd/runs"
np=${NP:-8}
iters=${ITERS:-1000}
cases=${CASES:-"c_diff12_20 c_flat_20 c_diff8_20 c_diff12_12 f_diff12_20 f_flat_20"}

for name in $cases; do
  if [ -f "$runs/$name/postProcessing/forces_car/0/force.dat" ] &&
     [ -d "$runs/$name/processor0/$iters" ]; then
    echo "== $name: done before"; continue
  fi
  IFS=_ read -r m variant speed <<< "$name"
  mesh=$(case "$m" in f) echo fine;; u) echo under;; *) echo coarse;; esac)
  python3 "$here/case.py" write "$name" --variant "$variant" --speed "$speed" \
    --mesh "$mesh" --iters "$iters" --np "$np" > /dev/null
  # a speed changes no mesh: reuse the same variant's at the other speed
  from=""
  for other in "$runs/${m}_${variant}_"*; do
    o=$(basename "$other")
    if [ "$o" != "$name" ] && [ -f "$other/log.checkMesh" ]; then
      from="--mesh-from $o"; break
    fi
  done
  echo "== $name ($mesh, $variant, $speed m/s) $from"
  python3 "$here/case.py" run "$name" --np "$np" $from
done
