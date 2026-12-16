#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# Every suite on main's checkout, once a night, as the last item of the
# night's queue (docs/ui/testing.md#every-suite-runs-nightly). A merge runs
# only what its paths reach and never the `[slow]` tests, so this is the one
# place the whole of it runs between releases: it builds main, runs the
# headless suite (`-LE gui`, the slow tests included), the GUI suite and the
# python GUI smokes (`-L pygui`), and writes what it found where the
# morning reads it.
#
#   tools/nightly-suites.sh            # the night's last queue item
#   tools/nightly-suites.sh --status   # the last run's one line
#
# Each run keeps its whole log, <state>/lobole/nightly/<date>-<sha>.log,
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
state="${XDG_STATE_HOME:-$HOME/.local/state}/lobole/nightly"
mkdir -p "$state"

if [[ "${1:-}" == "--status" ]]; then
  cat "$state/latest.txt" 2>/dev/null || echo "nightly-suites: no run yet"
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
  echo "nightly-suites: $day at $sha (dirty=$dirty)"
  if ! tools/build.sh 2>&1 || grep -q FAILED "$log"; then
    echo "nightly-suites: the build failed"
    exit 3
  fi
  # The MuJoCo checks run here and nowhere else: the package is built for
  # this run, not carried by shell.nix (docs/ui/testing.md
  # #every-suite-runs-nightly). Without it they skip, saying so.
  if site="$(tools/mujoco-site.sh 2>"$state/mujoco-site.err")"; then
    export LOBOLE_MUJOCO_SITE="$site"
    echo "nightly-suites: mujoco from $site"
  else
    echo "nightly-suites: no mujoco, its smokes skip: $(tail -3 "$state/mujoco-site.err")"
  fi
  tools/ctest -LE gui -j"$(nproc)" --output-on-failure 2>&1 || true
  ./tools/gui-tests-xvfb.sh 2>&1 || true
  tools/ctest -L pygui -j1 --output-on-failure 2>&1 || true
) > "$log" 2>&1 || verdict=build_failed

if [[ "$verdict" == green ]]; then
  # Two ctest summaries ("N% tests passed, F tests failed out of T") and the
  # GUI runner's "GUI tests: P/T passed"; a suite that printed none is red.
  nsum="$(grep -cE 'tests passed.* out of [0-9]+' "$log" || true)"
  gui="$(grep -E '^GUI tests: [0-9]+/[0-9]+ passed' "$log" | tail -1 || true)"
  if ((nsum < 2)) || [[ -z "$gui" ]]; then
    verdict=red
  fi
  while read -r line; do
    t="$(sed -E 's/.* out of ([0-9]+).*/\1/' <<<"$line")"
    f="$(grep -oE '[0-9]+ tests? failed' <<<"$line" | grep -oE '^[0-9]+' || echo 0)"
    total=$((total + t)) passed=$((passed + t - f))
  done < <(grep -E 'tests passed.* out of [0-9]+' "$log")
  if [[ -n "$gui" ]]; then
    gp="$(sed -E 's/^GUI tests: ([0-9]+)\/([0-9]+).*/\1/' <<<"$gui")"
    gt="$(sed -E 's/^GUI tests: ([0-9]+)\/([0-9]+).*/\2/' <<<"$gui")"
    total=$((total + gt)) passed=$((passed + gp))
  fi
  ((passed < total)) && verdict=red
  failed="$(sed -n '/The following tests FAILED:/,/^Errors while running/p' "$log" \
    | grep -E '^\s+[0-9]+ - ' | sed -E 's/^\s+[0-9]+ - //; s/ \((Failed|Timeout|.*)\).*$//' \
    | paste -sd ';' - || true)" # a green log names none: not an error
  guifail="$(grep -aoE '[A-Za-z0-9_/]+ test failed' "$log" | sed 's/ test failed$//' | sort -u | paste -sd ';' - || true)"
  [[ -n "$guifail" ]] && failed="${failed:+$failed;}gui:$guifail"
fi

wall=$(($(date +%s) - start))
line="$(printf '%s\t%s\t%s\t%s/%s\t%ss\tdirty=%s\t%s' \
  "$day" "$sha" "$verdict" "$passed" "$total" "$wall" "$dirty" "$failed")"
echo "$line" >> "$state/history.tsv"
echo "$line" > "$state/latest.txt"
echo "$line"

if [[ "$verdict" != green ]]; then
  command -v notify-send >/dev/null 2>&1 &&
    notify-send -u critical "Loböle nightly suites: $verdict" \
      "$sha: ${failed:-see $log}" 2>/dev/null || true
  exit 1
fi
