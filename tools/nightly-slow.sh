#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# The nightly run of the `[slow]` set on main's checkout
# (docs/ui/testing.md#the-slow-set-runs-nightly). A merge and test-fast.sh
# leave those tests out, so this is the one place they run between
# releases: it builds main, runs `tools/ctest -L slow`, and writes what it
# found where the morning reads it.
#
#   tools/nightly-slow.sh            # what the timer runs
#   tools/nightly-slow.sh --status   # the last run's one line
#
# Each run keeps its whole log, <state>/lobole/nightly-slow/<date>-<sha>.log,
# appends one line to history.tsv there and rewrites latest.txt:
# date, commit, verdict (green, red, build_failed), passed/total, wall
# seconds, and the failing tests' names. A red run raises a desktop
# notification where one can be shown. Exit status: 0 green, 1 otherwise.
#
# It builds and tests the checkout as it stands; uncommitted files are
# counted in the line (`dirty=N`) so a red caused by one is told apart.
# tools/build.sh and tools/ctest take build/'s lock, so a merge running at
# the same time waits for it, or it for the merge.
set -euo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
state="${XDG_STATE_HOME:-$HOME/.local/state}/lobole/nightly-slow"
mkdir -p "$state"

if [[ "${1:-}" == "--status" ]]; then
  cat "$state/latest.txt" 2>/dev/null || echo "nightly-slow: no run yet"
  exit 0
fi

cd "$repo"
sha="$(git rev-parse --short HEAD)"
dirty="$(git status --porcelain --untracked-files=no | wc -l)"
day="$(date +%F)"
log="$state/$day-$sha.log"
start="$(date +%s)"
verdict=green passed=0 total=0 failed=""

(
  echo "nightly-slow: $day at $sha (dirty=$dirty)"
  if ! tools/build.sh 2>&1 || grep -q FAILED "$log"; then
    echo "nightly-slow: the build failed"
    exit 3
  fi
  tools/ctest -L slow -j4 --output-on-failure 2>&1 || true
) > "$log" 2>&1 || verdict=build_failed

if [[ "$verdict" == green ]]; then
  summary="$(grep -E 'tests passed.* out of [0-9]+' "$log" | tail -1 || true)"
  if [[ -z "$summary" ]]; then
    verdict=red
  else
    total="$(sed -E 's/.* out of ([0-9]+).*/\1/' <<<"$summary")"
    nfail="$(grep -oE '[0-9]+ tests? failed' <<<"$summary" | grep -oE '^[0-9]+' || echo 0)"
    passed=$((total - nfail))
    if ((nfail > 0)); then
      verdict=red
      failed="$(sed -n '/The following tests FAILED:/,$p' "$log" \
        | grep -E '^\s+[0-9]+ - ' | sed -E 's/^\s+[0-9]+ - //; s/ \((Failed|Timeout|.*)\).*$//' \
        | paste -sd ';' -)"
    fi
  fi
fi

wall=$(($(date +%s) - start))
line="$(printf '%s\t%s\t%s\t%s/%s\t%ss\tdirty=%s\t%s' \
  "$day" "$sha" "$verdict" "$passed" "$total" "$wall" "$dirty" "$failed")"
echo "$line" >> "$state/history.tsv"
echo "$line" > "$state/latest.txt"
echo "$line"

if [[ "$verdict" != green ]]; then
  command -v notify-send >/dev/null 2>&1 &&
    notify-send -u critical "Loböle nightly slow set: $verdict" \
      "$sha: ${failed:-see $log}" 2>/dev/null || true
  exit 1
fi
