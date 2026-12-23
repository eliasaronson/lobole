#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# Land a worktree branch on main: cherry-pick, build, test, remove the worktree.
#
#   tools/merge-branch.sh BRANCH            # test-fast after the build,
#                                           # the area suites (heavy_fem,
#                                           # heavy_photo) whose ground the
#                                           # branch touches, the GUI
#                                           # categories its code reaches,
#                                           # and the action matrix's body
#                                           # actions on the matrix's ground
#   tools/merge-branch.sh BRANCH --full     # the headless suite and the GUI
#                                           # suite, and the heavy suites
#                                           # whose ground the branch touches
#   tools/merge-branch.sh BRANCH --release  # every suite, whatever changed:
#                                           # the big generators, the full
#                                           # action matrix, every reader-
#                                           # fuzz case
#   tools/merge-branch.sh BRANCH --no-skip  # the mode's every suite, not
#                                           # narrowed by what changed
#   tools/merge-branch.sh BRANCH --dry-run  # print the plan; change nothing
#   tools/merge-branch.sh BRANCH --pick-only  # pick and number, then stop:
#                                           # no build, no suite, no removal
#
# What runs follows from the paths the branch changes (tools/merge_plan.py,
# docs/ui/testing.md#what-a-merge-runs), and the script prints the decision:
# a docs-only branch runs the conventions and the format gates and builds
# only if the binaries are behind; a branch of tests, python or tools runs
# the tests those paths can reach; anything else runs all the mode runs.
# The big generators (~45 min), the full action matrix (~16 min) and every
# reader-fuzz case (a third of the old headless suite) ran on every --full
# merge, an hour of six to twelve busy cores that slowed every other agent;
# they now run on --full only when the branch touches what they cover, and
# always on --release.
#
# A suite the worktree passed (its stamp) is reused where main's tree after
# the pick differs from the stamped one only in what that suite cannot reach
# (tools/merge_plan.py reuse): rebase, run
# `LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`, then land.
#
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$root"
# Every suite a merge runs fills freed memory in designer_tests, so a read
# after free fails every run instead of now and then under load
# (tests/MallocPerturb.cpp, docs/ui/testing.md#freed-memory-is-overwritten).
# It costs the C++ cases about 8% of CPU, so the inner loop goes without; a
# stamp records it, and a worktree's pass stands for the merge's only when
# it ran filled too: `LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`.
export LOBOLE_MALLOC_PERTURB=1
branch="" mode=fast no_skip=0 dry=0 pick=1 pick_only=0
for a in "$@"; do
  case "$a" in
    --full) mode=full ;;
    --release) mode=release ;;
    --no-skip) no_skip=1 ;;
    --dry-run) dry=1 ;;
    --no-pick) pick=0 ;;
    --pick-only) pick_only=1 ;;
    -h|--help) sed -n '2,50p' "$0"; exit 0 ;;
    -*) echo "merge-branch: unknown option $a" >&2; exit 2 ;;
    *) branch="$a" ;;
  esac
done
[ -n "$branch" ] || { echo "merge-branch: name the branch" >&2; exit 2; }
git rev-parse --verify -q "$branch" >/dev/null || { echo "merge-branch: no branch $branch" >&2; exit 2; }
# One merge at a time on this checkout. build/'s lock is held only while the
# tree changes and is shared during the suites, so a second merge started
# mid-suite would pick, build and run its own suite in the same build tree,
# and the two suites overwrite each other's temp files (a golden's
# round-trip read back empty). A second merge waits for the first. Taken
# after the arguments are read, so a typo is refused at once rather than
# after the merge it waited for, and not for a dry run, which changes
# nothing. `-o`: the lock's fd is not handed to the script and so to every
# process it starts -- a test left orphaned by a suite held it, and every
# later merge waited on it forever.
if [ "$dry" = 0 ] && [ "${LOBOLE_MERGE_LOCKED:-}" != "1" ]; then
  export LOBOLE_MERGE_LOCKED=1
  mkdir -p "$root/build"
  if ! flock -n "$root/build/.merge.lock" true; then
    echo "merge-branch: another merge is running on this checkout; waiting for it" >&2
  fi
  exec flock -o "$root/build/.merge.lock" "$root/tools/merge-branch.sh" "$@"
fi
# A dry run reads the branch against main from anywhere, and changes nothing.
[ "$dry" = 1 ] || [ "$(git rev-parse --abbrev-ref HEAD)" = main ] ||
  { echo "merge-branch: not on main" >&2; exit 2; }
if [ "$dry" = 0 ] && [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "merge-branch: main has uncommitted changes; commit or set them aside first" >&2
  exit 2
fi
wt="$(git worktree list --porcelain | awk -v b="refs/heads/$branch" '/^worktree /{w=$2} $0=="branch "b{print w}')"
# Absolute: ctest reads the test list from inside the build directory.
state="$(git rev-parse --absolute-git-dir)/merge-branch"
base_file="$state/$branch.base"

# The paths the branch changes, for the plan: the files of the commits to be
# picked (kept, so a --no-pick after a conflict plans the same).
changed_file="$state/$branch.changed"
mkdir -p "$state"
if [ "$pick" = 1 ]; then
  pending="$(git rev-list --reverse --cherry-pick --right-only --no-merges main..."$branch")"
  # shellcheck disable=SC2086
  { [ -z "$pending" ] || git show --name-only --format= $pending; } |
    sed '/^$/d' | sort -u > "$changed_file.new"
  mv "$changed_file.new" "$changed_file"
elif [ ! -f "$changed_file" ]; then
  : > "$changed_file" # nothing known: the plan runs everything
fi
plan_args=(--mode "$mode")
[ "$no_skip" = 1 ] && plan_args+=(--no-skip)
plan="$(python3 "$root/tools/merge_plan.py" classify "${plan_args[@]}" "$changed_file")"
echo "$plan" | grep '^merge-plan:' || true
plan_get() { echo "$plan" | sed -n "s/^$1=//p"; }
# A plain merge's GUI run, cut to the categories the branch's code reaches
# (tools/merge_plan.py GUI_AREAS); the plan's `gui` lines above say why.
gui_cats="$(plan_get gui_categories)"
# The area suites the plan names (tools/merge_plan.py AREAS): labels a few
# long tests carry, which the fast lane leaves out.
areas="$(echo "$plan" | sed -n 's/^\(heavy_[a-z0-9_]*\)=.*/\1/p')"
if [ "$dry" = 1 ]; then
  echo "merge-branch: --dry-run: $(wc -l < "$changed_file") path(s) in" \
       "$(echo "${pending:-}" | sed '/^$/d' | wc -l) commit(s); would run:"
  for k in build headless $areas gui generators matrix_body action_matrix reader_fuzz_all fem_reference step_corpus; do
    v="$(plan_get "$k")"
    [ "$k" != gui ] || [ -z "$gui_cats" ] || v="$v: $gui_cats"
    printf '  %-16s %s\n' "$k" "$v"
  done
  # Main's tree after the pick, predicted by a three-way merge of the
  # branch onto main (before any vNEXT is numbered), against the stamps.
  if [ -z "$wt" ] || [ ! -d "$wt/build/suite-stamps" ]; then
    echo "  no stamp can be reused: $branch has no worktree with stamps"
  elif t="$(git merge-tree --write-tree main "$branch" 2>/dev/null | head -1)" &&
       [ -n "$t" ]; then
    echo "  stamps against the predicted tree $(echo "$t" | cut -c1-12):"
    python3 "$root/tools/merge_plan.py" reuse --mode "$mode" --stamps "$wt/build" \
      --build "$root/build" --tree "$t" --delta "$state/$branch.delta.dry" \
      ${gui_cats:+--gui-categories "$gui_cats"} |
      sed -n 's/^merge-plan: reuse /    /p'
    rm -f "$state/$branch.delta.dry"
  else
    echo "  no stamp predicted: $branch does not merge onto main cleanly"
  fi
  exit 0
fi

# The files made from the MethodDoc rows. A pick that conflicts in these
# alone has them made again from the merged rows (which conflicted nowhere)
# and goes on; anything else is a person's to resolve. Returns non-zero when
# the conflict is not only theirs, or remaking them fails.
generated="python/lobole/rpc.py api/rpc-surface.json"
remake_generated() {
  local unmerged f
  unmerged="$(git diff --name-only --diff-filter=U)"
  [ -n "$unmerged" ] || return 1
  for f in $unmerged; do
    case " $generated " in *" $f "*) ;; *) return 1 ;; esac
  done
  echo "merge-branch: $(echo $unmerged) conflicted alone: made again from the rows"
  # Main's side first: the snapshot's own fields (released, its version)
  # are read before it is rewritten, and a file full of markers reads as
  # nothing.
  # shellcheck disable=SC2086
  git checkout --ours -- $unmerged &&
    python3 "$root/tools/generate_rpc_contracts.py" >/dev/null &&
    python3 "$root/tests/api_surface_gate.py" --update >/dev/null || return 1
  # shellcheck disable=SC2086
  git add -- $generated
  # Either may stop on the next commit's conflict: the caller looks again.
  if git diff --cached --quiet; then
    # Made again, the commit changes nothing main does not already have.
    git cherry-pick --skip || true
  else
    GIT_EDITOR=true git cherry-pick --continue || true
  fi
}

# The branch's vNEXT format bumps get main's next numbers, in one commit; then
# nothing may be pending. Run under build/'s lock, before the build.
number_format() {
  python3 "$root/tools/format-version.py" land --base "$(cat "$base_file")" --label "$branch"
  python3 "$root/tools/format-version.py" check --landed
  rm -f "$base_file"
}

if [ "$pick" = 1 ]; then
  commits="$(git rev-list --reverse --cherry-pick --right-only --no-merges main..."$branch")"
  if [ -z "$commits" ]; then
    echo "merge-branch: nothing on $branch that main lacks"
  elif git diff main..."$branch" -- src/core/io/SerializationInternal.h |
       grep -q '^-inline constexpr int kVersionLanded = '; then
    # It chose a number, which is what collided: a branch raises
    # kVersionPending and writes vNEXT, and the landing numbers it.
    echo "merge-branch: $branch edits kVersionLanded itself;" \
         "a branch raises kVersionPending and writes vNEXT" \
         "(docs/versioning/format.md#a-bump-takes-its-number-when-it-lands)" >&2
    exit 2
  else
    # Exclusive: it waits for a build, and for every suite running from
    # build/ (tools/ctest, the GUI runner hold it shared).
    # shellcheck source=build-lock.sh
    . "$root/tools/build-lock.sh"
    build_lock_exclusive "$root/build" 9
    echo "merge-branch: cherry-picking $(echo "$commits" | wc -l) commit(s)"
    # What was picked, so a commit whose conflict was resolved by hand (its
    # patch no longer matches the branch's) still counts as landed below.
    mkdir -p "$state"
    echo "$commits" > "$state/$branch"
    # Where main stood, so the numbering sees only the lines the branch added.
    git rev-parse HEAD > "$base_file"
    # shellcheck disable=SC2086
    if ! git cherry-pick $commits; then
      # Each later commit may stop on the generated files again.
      while [ -e "$(git rev-parse --git-path CHERRY_PICK_HEAD)" ] &&
            remake_generated; do :; done
      if [ -e "$(git rev-parse --git-path CHERRY_PICK_HEAD)" ] ||
         [ -e "$(git rev-parse --git-path sequencer)" ]; then
        echo "merge-branch: CONFLICT. Resolve, 'git cherry-pick --continue', then: $0 $branch --no-pick" >&2
        exit 1
      fi
    fi
    # The tree as picked, before the numbering: the worktree's stamps are on
    # vNEXT, and the numbering is a mechanical rename its own tests check.
    git rev-parse 'HEAD^{tree}' > "$state/$branch.picked"
    number_format
    exec 9>&-
  fi
elif [ -f "$base_file" ]; then
  # --no-pick after a conflict resolved by hand: the numbering is still owed.
  # shellcheck source=build-lock.sh
  . "$root/tools/build-lock.sh"
  build_lock_exclusive "$root/build" 9
  number_format
  exec 9>&-
fi

if [ "$pick_only" = 1 ]; then
  echo "merge-branch: picked (--pick-only): not built, not tested, $branch kept"
  exit 0
fi

# A branch that adds a submodule (deps/manifold) leaves main's checkout of it
# empty, and cmake fails regenerating build.ninja.
git -C "$root" submodule status | awk '/^-/ { print $2 }' | while read -r sub; do
  echo "merge-branch: checking out the new submodule $sub"
  git -C "$root" submodule update --init -- "$sub"
done
ran=() skipped=() reused=()
# A suite the worktree already passed is not run again in full
# (tools/suite_stamp.py, docs/ui/testing.md#what-a-merge-runs): on exactly
# main's tree it is reused; on another tree, the difference between the two
# is mapped as a branch's changes are, and only what it can reach runs --
# nothing when it reaches nothing, the headless tests it reaches when it is
# not code, the whole suite when it is.
main_tree="$(git rev-parse 'HEAD^{tree}')"
# The stamps are compared with the tree as picked; when the numbering changed
# it, the tests that check a numbering run on main's tree as well (below).
reuse_tree="$main_tree" numbered=0
if [ -f "$state/$branch.picked" ]; then
  reuse_tree="$(cat "$state/$branch.picked")"
  [ "$reuse_tree" = "$main_tree" ] || numbered=1
  rm -f "$state/$branch.picked"
fi
delta_file="$state/$branch.delta"
reuse_get() { echo "$reuse_out" | sed -n "s/^reuse-$1=//p"; }
stamped() { # suite: 0 when the worktree's pass stands for main's tree
  [ "$(reuse_get "$1")" = yes ] || return 1
  reused+=("$(echo "$reuse_out" |
    sed -n "s/^merge-plan: reuse $1 *yes *//p")")
}
if [ "$(plan_get build)" = if-stale ] &&
   "$root/tools/nix-run" "$(printf '%q %q' "$root/tools/stale-binaries.sh" "$root/build")" >/dev/null; then
  skipped+=("build (docs only, and the binaries are current)")
else
  "$root/tools/build.sh"
  ran+=(build)
fi
# After the build: the toolchain is read from the tree it configured.
reuse_out=""
if [ -n "$wt" ] && [ -d "$wt/build/suite-stamps" ]; then
  reuse_out="$(python3 "$root/tools/merge_plan.py" reuse --mode "$mode" \
    --stamps "$wt/build" --build "$root/build" --tree "$reuse_tree" \
    --delta "$delta_file" ${gui_cats:+--gui-categories "$gui_cats"})" ||
    reuse_out=""
  echo "$reuse_out" | grep '^merge-plan: reuse' || true
fi
# The suite's whole output, a failing test's own included, is kept: the
# summary below is all that is printed, and a failure that passes on the
# rerun is otherwise gone (LastTest.log is the next run's).
suite_log="$root/build/merge-branch-suite.log"
echo "merge-branch: the suite's whole output goes to $suite_log"
: > "$suite_log"
headless="$(plan_get headless)"
subset_from="$changed_file" subset_what="the changed paths"
case "$(reuse_get headless)" in
  yes) stamped headless; headless=reused ;;
  subset)
    # The worktree's pass holds for everything main's difference from the
    # stamped tree cannot reach: that difference picks the subset, not the
    # branch's changes (which passed in the stamped tree).
    headless=subset subset_from="$delta_file"
    subset_what="main's difference from the tree the worktree passed on" ;;
esac
if [ "$headless" = subset ]; then
  names="$state/$branch.tests"
  if "$root/tools/nix-run" "$(printf 'python3 %q select --build %q %q %q' \
       "$root/tools/merge_plan.py" "$root/build" "$subset_from" "$names")"; then
    "$root/tools/ctest" --tests-from-file "$names" \
      -j"$("$root/tools/build-jobs" 700)" --output-on-failure 2>&1 |
      tee -a "$suite_log" | grep -E 'tests passed|\(Failed\)'
    ran+=("headless subset ($(wc -l < "$names") tests)")
    skipped+=("the rest of the headless suite ($subset_what cannot reach it)")
    [ "$subset_from" = "$changed_file" ] || reused+=("$(echo "$reuse_out" |
      sed -n 's/^merge-plan: reuse headless *part *//p')")
  else
    headless=all
  fi
  rm -f "$names"
fi
rm -f "$delta_file"
if [ "$numbered" = 1 ] && [ "$headless" != all ]; then
  # The worktree passed on vNEXT; the numbered names are checked here.
  "$root/tools/ctest" -LE gui -R 'format_version|[Gg]olden|action_matrix_selftest' \
    -j"$("$root/tools/build-jobs" 700)" --output-on-failure 2>&1 |
    tee -a "$suite_log" | grep -E 'tests passed|\(Failed\)'
  ran+=("the numbering's tests (format gates, goldens, matrix selftest)")
fi
if [ "$headless" = all ]; then
  if [ "$mode" = fast ]; then
    "$root/tools/test-fast.sh" 2>&1 | tee -a "$suite_log" |
      grep -E 'tests passed|\(Failed\)'
    ran+=("headless fast lane")
  else
    "$root/tools/ctest" -LE gui -j"$("$root/tools/build-jobs" 700)" --output-on-failure 2>&1 |
      tee -a "$suite_log" | grep -E 'tests passed|\(Failed\)'
    ran+=("headless suite")
  fi
fi
# The area suites (docs/ui/testing.md#the-area-suites): in the whole
# headless suite of --full and --release already; otherwise run when the
# plan says the branch reaches the area, or when the plan counted on a whole
# headless suite that a stamp narrowed -- then the area's own stamp decides.
for area in $areas; do
  if [ "$mode" != fast ] && [ "$headless" = all ]; then
    continue # ran in the headless suite above
  fi
  if [ "$(plan_get "$area")" = yes ] ||
     { [ "$mode" != fast ] && [ "$(plan_get headless)" = all ]; }; then
    if stamped "$area"; then
      continue
    fi
    "$root/tools/ctest" -L "$area" -j"$("$root/tools/build-jobs" 700)" \
      --output-on-failure 2>&1 | tee -a "$suite_log" |
      grep -E 'tests passed|\(Failed\)|\(Timeout\)'
    ran+=("$area")
  else
    skipped+=("$area: $(echo "$plan" | sed -n "s/^merge-plan: $area *no *//p")")
  fi
done
if [ "$(plan_get generators)" = yes ] && stamped generators; then
  :
elif [ "$(plan_get generators)" = yes ]; then
  # The big generators, each from nothing on its own instance
  # (generators/README.md#the-big-generators-as-tests): after the headless
  # suite, not beside it -- two at a time is what memory and one GPU take.
  # The verdict, and on a failure the test's own message: why (exit code,
  # budget, no success marker), where its output was kept, and the last
  # lines the generator printed -- not the app's whole log, which follows.
  "$root/tools/ctest" -C generators -L generators -j2 --output-on-failure |
    awk '/tests passed|\(Failed\)|\(Timeout\)/ { print; next }
         /^[a-z0-9_]+: (exit|over its budget)/ { n = 40 }
         n > 0 { print; n-- }'
  ran+=("big generators")
else
  skipped+=("big generators: $(echo "$plan" | sed -n 's/^merge-plan: generators *no *//p')")
fi
gui_plan="$(plan_get gui)"
if { [ "$gui_plan" = yes ] || [ "$gui_plan" = categories ]; } && stamped gui; then
  :
elif [ "$gui_plan" = yes ] || [ "$gui_plan" = categories ]; then
  # The verdict, and on a failure what failed and where it is archived with
  # its seed: the last line alone ("SOME FAILED") invites a re-run, which
  # passes and hides an order-dependent failure the archive can replay.
  gui_args=()
  if [ "$gui_plan" = categories ]; then
    gui_args=(--categories "$gui_cats")
    echo "merge-branch: GUI categories, from the code the branch changes: $gui_cats"
  fi
  "$root/tools/gui-tests-xvfb.sh" "${gui_args[@]}" |
    grep -E '^--- shard|test failed|Error |archived:|^GUI tests: [0-9]+/|^MISMATCH|^shards:|^categories:|^no GUI test' |
    sed 's/\x1b\[[0-9;]*m//g'
  if [ "$gui_plan" = categories ]; then
    ran+=("GUI categories $gui_cats")
    skipped+=("the other GUI categories: the branch's code does not reach them (--full runs the suite)")
  else
    ran+=("GUI suite")
  fi
elif [ "$mode" != fast ]; then
  skipped+=("GUI suite: nothing the GUI tests run changed")
else
  skipped+=("GUI suite: no GUI category covers what the branch changes (--full runs it)")
fi
if [ "$(plan_get matrix_body)" = yes ] && stamped matrix_body; then
  :
elif [ "$(plan_get matrix_body)" = yes ]; then
  # A plain merge's share of the action matrix
  # (docs/ui/testing.md#what-a-merge-runs): the mirror, the two patterns and
  # the split on every design, against the baseline's rows for them; a
  # regression names the design, the entity and the action. About 70 s on
  # four instances.
  "$root/tools/ctest" -C action_matrix -L body_actions --output-on-failure 2>&1 |
    tee -a "$suite_log" |
    grep -E 'tests passed|\(Failed\)|\(Timeout\)|FAILED|^  - '
  ran+=("the action matrix's body actions")
elif [ "$mode" = fast ]; then
  skipped+=("the action matrix's body actions: $(echo "$plan" | sed -n 's/^merge-plan: matrix_body *no *//p')")
fi
if [ "$(plan_get action_matrix)" = yes ] && stamped action_matrix; then
  :
elif [ "$(plan_get action_matrix)" = yes ]; then
  # The full action matrix (docs/modeling/README.md#action-matrix) against
  # the committed baseline: every ordinary action on every face, edge and
  # body of the corpus, which the headless suite only samples. Last, and
  # four shards at a time: each is an instance of its own.
  "$root/tools/ctest" -C action_matrix -L action_matrix -j4 \
    --output-on-failure 2>&1 | tee -a "$suite_log" |
    grep -E 'tests passed|\(Failed\)|\(Timeout\)|^  - '
  ran+=("full action matrix")
else
  skipped+=("full action matrix: $(echo "$plan" | sed -n 's/^merge-plan: action_matrix *no *//p')")
fi
if [ "$(plan_get reader_fuzz_all)" = yes ] && stamped reader_fuzz_all; then
  :
elif [ "$(plan_get reader_fuzz_all)" = yes ]; then
  # Every reader-fuzz case (docs/versioning/README.md#reader-fuzzing), by
  # memory: a family peaks at 1.4 GB.
  "$root/tools/ctest" -C reader_fuzz -L reader_fuzz_all \
    -j"$("$root/tools/build-jobs" 1500)" --output-on-failure 2>&1 |
    tee -a "$suite_log" | grep -E 'tests passed|\(Failed\)|\(Timeout\)'
  ran+=("every reader-fuzz case")
else
  skipped+=("every reader-fuzz case: $(echo "$plan" | sed -n 's/^merge-plan: reader_fuzz_all *no *//p')")
fi
if [ "$(plan_get fem_reference)" = yes ] && stamped fem_reference; then
  :
elif [ "$(plan_get fem_reference)" = yes ]; then
  # The FEM reference cases (docs/simulation/README.md#reference-cases):
  # every published benchmark and closed form, in-house and on CalculiX,
  # one instance; the planted Gauss weight must be caught.
  "$root/tools/ctest" -C fem_reference -L fem_reference -j1 \
    --output-on-failure 2>&1 | tee -a "$suite_log" |
    grep -E 'tests passed|\(Failed\)|\(Timeout\)|^fem-reference: (FAIL|PASSING|DRIFT|planted)'
  ran+=("FEM reference cases")
else
  skipped+=("FEM reference cases: $(echo "$plan" | sed -n 's/^merge-plan: fem_reference *no *//p')")
fi
if [ "$(plan_get step_corpus)" = yes ] && stamped step_corpus; then
  :
elif [ "$(plan_get step_corpus)" = yes ]; then
  # NIST's STEP files (docs/interchange/README.md#the-step-corpus-as-a-test):
  # read, graded and sent round through export_step. Skipped, saying so,
  # where nobody has fetched them.
  "$root/tools/ctest" -C step_corpus -L step_corpus -j4 \
    --output-on-failure 2>&1 | tee -a "$suite_log" |
    grep -E 'tests passed|\(Failed\)|\(Timeout\)|\(Skipped\)|STEP-CORPUS'
  ran+=("the STEP corpus")
else
  skipped+=("the STEP corpus: $(echo "$plan" | sed -n 's/^merge-plan: step_corpus *no *//p')")
fi
echo "merge-branch: ran: $(IFS=,; echo "${ran[*]:-nothing}" | sed 's/,/, /g')"
for k in "${skipped[@]}"; do echo "merge-branch: skipped $k"; done
for k in "${reused[@]}"; do
  echo "merge-branch: reused the worktree's $k"
done
[ "${#reused[@]}" -gt 0 ] || [ -z "$wt" ] ||
  echo "merge-branch: no stamp reused (the worktree passed no suite on this" \
       "toolchain, or main differs from its tree where each suite reaches)"

# Every commit of the branch now on main (by patch), and nothing uncommitted.
if [ -n "$wt" ] && [ -d "$wt" ]; then
  picked="$state/$branch"
  left="$(git rev-list --cherry-pick --right-only --no-merges main..."$branch" \
          | { if [ -f "$picked" ]; then grep -vxF -f "$picked" || true; else cat; fi; } | wc -l)"
  dirty="$(git -C "$wt" status --porcelain --untracked-files=no)"
  if [ "$left" -eq 0 ] && [ -z "$dirty" ]; then
    git worktree unlock "$wt" 2>/dev/null || true
    # A generator's output lives in the worktree's untracked scratch/, which
    # the rm below would take with it. Carry it over, never over main's own.
    # A PROJECT FOLDER (.lob, .dsgn) moves whole or not at all: merged file by
    # file, the older copy's files that the newer one's saves removed come
    # back untracked beside them, and one claiming a file's id refuses the
    # open (docs/versioning/README.md#a-file-no-save-wrote). One main already
    # has stays main's; the worktree's goes beside it, named for the branch.
    if [ -d "$wt/scratch" ]; then
      mkdir -p "$root/scratch"
      projects=()
      while IFS= read -r -d '' p; do
        projects+=("${p#"$wt/scratch/"}")
      done < <(find "$wt/scratch" -type d \( -name '*.lob' -o -name '*.dsgn' \) \
                 -prune -print0)
      for rel in "${projects[@]}"; do
        dest="$root/scratch/$rel"
        # The same last save on both sides, nothing uncommitted: nothing to
        # carry. (A project without a history is never taken as the same.)
        if [ -d "$dest/.git" ] && [ -d "$wt/scratch/$rel/.git" ] &&
           [ "$(git -C "$dest" rev-parse -q HEAD 2>/dev/null)" = \
             "$(git -C "$wt/scratch/$rel" rev-parse -q HEAD 2>/dev/null)" ] &&
           [ -z "$(git -C "$dest" status --porcelain 2>/dev/null)" ] &&
           [ -z "$(git -C "$wt/scratch/$rel" status --porcelain 2>/dev/null)" ]; then
          continue
        fi
        # Main's last save is in the worktree's history and main has nothing
        # uncommitted (the worktree started from main's copy and saved on):
        # the worktree's REPLACES main's, whole.
        # Each with a history of its own: without one git would answer for
        # the checkout round it, whose HEAD is always an ancestor.
        mainHead=""
        [ -d "$dest/.git" ] && [ -d "$wt/scratch/$rel/.git" ] &&
          mainHead="$(git -C "$dest" rev-parse -q HEAD 2>/dev/null || true)"
        if [ -n "$mainHead" ] &&
           [ -z "$(git -C "$dest" status --porcelain 2>/dev/null)" ] &&
           git -C "$wt/scratch/$rel" merge-base --is-ancestor "$mainHead" HEAD \
             2>/dev/null; then
          rm -rf "$dest"
          echo "merge-branch: scratch/$rel is the worktree's (main's last save" \
               "is in its history)"
        elif [ -e "$dest" ]; then
          dest="$dest.$branch"
          rm -rf "$dest"
          echo "merge-branch: main has scratch/$rel; the worktree's copy is" \
               "scratch/$rel.$branch"
        fi
        mkdir -p "$(dirname "$dest")"
        cp -a "$wt/scratch/$rel" "$dest"
      done
      # Everything else file by file, never over a file main has.
      (cd "$wt/scratch" &&
         find . -type d \( -name '*.lob' -o -name '*.dsgn' \) -prune \
           -o ! -type d -print0) |
        while IFS= read -r -d '' f; do
          [ -e "$root/scratch/$f" ] || [ -L "$root/scratch/$f" ] && continue
          mkdir -p "$(dirname "$root/scratch/$f")"
          cp -a "$wt/scratch/$f" "$root/scratch/$f"
        done
      echo "merge-branch: kept $wt/scratch in scratch/ (existing files untouched)"
    fi
    rm -rf "$wt"
    git worktree prune
    git branch -D "$branch" >/dev/null
    rm -f "$picked"
    echo "merge-branch: $branch landed; worktree $wt removed"
  else
    echo "merge-branch: kept $wt ($left commit(s) not on main, uncommitted: ${dirty:+yes})"
  fi
fi
