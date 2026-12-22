# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# cpu-claims.sh -- how many CPUs the other builds and suites on this machine
# are using, sourced by the scripts that pick a job count.
#
#   . tools/cpu-claims.sh
#   cpu_claim 8              # this shell runs 8 jobs until it exits
#   cpu_claimed_by_others    # CPUs claimed by every other live claimant
#   busy_cpus "$(nproc)"     # CPUs busy right now, over one second
#   free_cpus                # nproc less the larger of the two
#
# A one-second /proc/stat sample (what tools/ctest took alone) sees only
# work that has already started: K agents starting their suites in the same
# minute each saw an idle machine and each ran -j22. A claim is written
# BEFORE the jobs start, so the second suite sees the first one's -j at
# once, and the sample still sees what claims nothing (a generator's worker
# pool, a human's build). tools/ctest, tools/build-jobs and
# tools/gui-tests-xvfb.sh claim what they run.
#
# A claim is a file named for the claiming shell's pid, holding its job
# count, the memory it may take (MB) and what it is, in one directory per
# user under /tmp. A claim whose pid is gone is ignored and removed, so a
# SIGKILLed suite leaks nothing that counts.
#
# Memory is the one thing work WAITS for (docs/architecture.md#the-development-loop):
#   mem_budget_mb            # MB a new build or suite may take now
#   mem_wait 3072 "a build"  # wait until the budget holds 3072 MB
# Started at -j1 on a full machine, a build crawled beside the others and
# all of them were slow; waiting its turn, it starts at a proper -j. The
# budget is the smaller of what is free now (all real use, claimed or not:
# the person's own programs, app instances) and what the claims leave of
# the total (a build that started a second ago and has not grown yet), each
# less the person's reserve. Long-lived app instances claim nothing: they
# idle most of the time, and what they use is already out of what is free.

_cpu_claims_dir="${LOBOLE_CLAIMS_DIR:-/tmp/lobole-cpu-claims-$(id -u)}"
# Default MB budgeted per compiler (`cc1plus`): ~1.6 GB average across normal
# and template-heavy TUs (peak RPC/readback TUs reach 3-5 GB, covered by
# .claim.lock serialization and mem_reserve_mb headroom).
LOBOLE_COMPILER_MB="${LOBOLE_COMPILER_MB:-1600}"

cpu_claim() { # jobs [mem_mb] [what...] -- claimed for this shell ($$)
  # No EXIT trap (it would replace the caller's): a claim lasts exactly as
  # long as its pid, and the next reader removes it once the pid is gone.
  local jobs="$1" mem="${2:-0}"
  shift
  [ $# -gt 0 ] && shift
  mkdir -p "$_cpu_claims_dir" 2>/dev/null || return 0
  echo "$jobs $mem ${*:-$(basename "$0")}" > "$_cpu_claims_dir/$$" \
    2>/dev/null || true
}

# Whether pid $1 is a zombie: from /proc, or `ps` where there is none (macOS).
_is_zombie() {
  local state
  if [ -r "/proc/$1/stat" ]; then
    state="$(sed 's/.*) //; s/ .*//' "/proc/$1/stat" 2>/dev/null)"
  elif [ ! -r /proc/self/stat ]; then
    state="$(ps -o state= -p "$1" 2>/dev/null)"
  fi
  case "${state:-}" in Z*) return 0 ;; esac
  return 1
}

# Every other live claim, one line each: "pid jobs mem_mb what...".
_live_claims() {
  local f pid line
  for f in "$_cpu_claims_dir"/*; do
    [ -f "$f" ] || continue
    pid="${f##*/}"
    [ "$pid" = "$$" ] && continue
    case "$pid" in *[!0-9]*) continue ;; esac
    # Gone, or a zombie its parent has not reaped yet (kill -0 still
    # answers for one, and it holds nothing): a claim of the past.
    if ! kill -0 "$pid" 2>/dev/null || _is_zombie "$pid"; then
      rm -f "$f"
      continue
    fi
    line="$(head -1 "$f" 2>/dev/null)" || continue
    echo "$pid $line"
  done
}

cpu_claimed_by_others() {
  local pid n mem what total=0
  while read -r pid n mem what; do
    case "$n" in '' | *[!0-9]*) continue ;; esac
    total=$((total + n))
  done < <(_live_claims)
  echo "$total"
}

mem_claimed_by_others() { # MB
  local pid n mem what total=0
  while read -r pid n mem what; do
    case "$mem" in '' | *[!0-9]*) continue ;; esac
    total=$((total + mem))
  done < <(_live_claims)
  echo "$total"
}

mem_reserve_mb() { # what stays free for the person at the machine
  local reserve_file reserve_mb
  reserve_file="${XDG_CONFIG_HOME:-$HOME/.config}/lobole-dev/memory-reserve-mb"
  reserve_mb="${LOBOLE_MEM_RESERVE_MB:-}"
  if [ -z "$reserve_mb" ] && [ -r "$reserve_file" ]; then
    reserve_mb="$(tr -dc '0-9' < "$reserve_file")"
  fi
  case "$reserve_mb" in '' | *[!0-9]*) reserve_mb=4096 ;; esac
  echo "$reserve_mb"
}

_mem_kb() { # "available_kb total_kb"
  # $LOBOLE_MEMINFO names a file in /proc/meminfo's form to read instead: a
  # test of the claim logic must not depend on what the machine has free.
  if [ -n "${LOBOLE_MEMINFO:-}" ]; then
    awk '/MemAvailable/ {a = $2} /MemTotal/ {t = $2} END {print a, t}' \
      "$LOBOLE_MEMINFO"
  elif [ "$(uname -s)" = Darwin ]; then
    local page free_pages
    page="$(sysctl -n hw.pagesize)"
    free_pages="$(vm_stat | awk '/Pages (free|inactive|speculative|purgeable)/ {gsub(/\./, "", $NF); n += $NF} END {print n}')"
    echo "$((free_pages * page / 1024)) $(($(sysctl -n hw.memsize) / 1024))"
  else
    awk '/MemAvailable/ {a = $2} /MemTotal/ {t = $2} END {print a, t}' \
      /proc/meminfo
  fi
}

mem_budget_mb() { # MB a new build or suite may take now (may be negative)
  local avail_kb total_kb reserve now left
  read -r avail_kb total_kb < <(_mem_kb)
  reserve="$(mem_reserve_mb)"
  now=$((avail_kb / 1024 - reserve))
  left=$((total_kb / 1024 - reserve - $(mem_claimed_by_others)))
  if [ "$now" -lt "$left" ]; then echo "$now"; else echo "$left"; fi
}

# Waits until the budget holds `need` MB. Says what it waits for (each
# claim, by what it is) when it starts and once a minute. Never forever:
# after $LOBOLE_MEM_WAIT_S (1800) it goes ahead and says so, so a claim
# that leaks past its pid's check cannot stop every build on the machine.
# LOBOLE_MEM_WAIT=0 does not wait at all. Called under .claim.lock
# (claim_jobs, tools/ctest), it lets the lock go while it sleeps and takes
# it again to look: held across the wait, one build short of memory stopped
# every other build and suite on the machine for up to half an hour, each
# waiting on the lock and saying nothing -- even one that needed no wait.
mem_wait() { # need_mb [who]
  local need="$1" who="${2:-$(basename "$0")}" budget waited=0 told=-60
  local limit="${LOBOLE_MEM_WAIT_S:-1800}" step="${LOBOLE_MEM_WAIT_STEP_S:-5}"
  local relock=0
  [ "${LOBOLE_MEM_WAIT:-1}" = 0 ] && return 0
  while :; do
    budget="$(mem_budget_mb)"
    [ "$budget" -ge "$need" ] && return 0
    if [ "$waited" -ge "$limit" ]; then
      echo "$who: waited ${waited} s for ${need} MB; starting with ${budget} MB" >&2
      return 0
    fi
    if [ $((waited - told)) -ge 60 ]; then
      told=$waited
      echo "$who: waiting for memory: needs ${need} MB, the budget holds ${budget} MB" \
        "(reserve $(mem_reserve_mb) MB; LOBOLE_MEM_WAIT=0 skips the wait). Claimed by:" >&2
      _live_claims | while read -r pid n mem what; do
        echo "  $what (pid $pid): ${mem:-0} MB, -j${n}" >&2
      done
    fi
    relock=$_claim_locked
    [ "$relock" = 1 ] && _claim_unlock
    sleep "$step"
    [ "$relock" = 1 ] && _claim_lock
    waited=$((waited + step))
  done
}

_claim_locked=0
_claim_lock() {
  mkdir -p "$_cpu_claims_dir" 2>/dev/null || return 0
  command -v flock >/dev/null 2>&1 || return 0
  exec 8>"$_cpu_claims_dir/.claim.lock"
  flock 8
  _claim_locked=1
}
_claim_unlock() {
  if [ "$_claim_locked" = 1 ]; then
    exec 8>&-
    _claim_locked=0
  fi
}

_jobs_for_memory() { # per_mb [who] -- sets CLAIMED_JOBS (after mem_wait)
  local per_mb="$1" who="${2:-$(basename "$0")}"
  local cores min_jobs budget jobs left floor
  if [ "$(uname -s)" = Darwin ]; then
    cores="$(sysctl -n hw.ncpu)"
  else
    cores="$(nproc)"
  fi
  min_jobs="${LOBOLE_MIN_JOBS:-2}"
  [ "$min_jobs" -gt "$cores" ] && min_jobs="$cores"
  mem_wait $((min_jobs * per_mb)) "$who"
  budget="$(mem_budget_mb)"
  jobs=$((budget / per_mb))
  [ "$jobs" -lt 1 ] && jobs=1
  [ "$jobs" -gt "$cores" ] && jobs="$cores"
  left=$((cores - $(cpu_claimed_by_others)))
  floor=$(((jobs + 3) / 4))
  [ "$left" -lt "$floor" ] && left=$floor
  [ "$jobs" -gt "$left" ] && jobs=$left
  CLAIMED_JOBS="$jobs"
}

# Atomically wait for memory, size jobs, and write this shell's claim so
# concurrent builds cannot read the same free RAM and overcommit before either
# writes its claim file. Sets CLAIMED_JOBS.
claim_jobs() { # per_mb [what...]
  local per_mb="$1"
  shift || true
  local what="${*:-$(basename "$0")}"
  _claim_lock
  _jobs_for_memory "$per_mb" "$what"
  cpu_claim "$CLAIMED_JOBS" $((CLAIMED_JOBS * per_mb)) "$what"
  _claim_unlock
}

busy_cpus() { # ncpus -- busy over one second, from /proc/stat
  local a b
  [ -r /proc/stat ] || return 1
  a="$(head -1 /proc/stat)" || return 1
  sleep 1
  b="$(head -1 /proc/stat)" || return 1
  awk -v a="$a" -v b="$b" -v n="$1" 'BEGIN {
    split(a, x); split(b, y); t = 0; idle = 0
    for (i = 2; i <= 9; i++) t += y[i] - x[i]
    idle = (y[5] - x[5]) + (y[6] - x[6])
    if (t <= 0) exit 1
    printf "%d\n", (t - idle) / t * n + 0.5 }'
}

free_cpus() { # CPUs neither busy now nor claimed by another suite or build
  local n busy claimed used
  n="$(nproc)"
  busy="$(busy_cpus "$n")" || busy=0
  claimed="$(cpu_claimed_by_others)"
  used=$busy
  [ "$claimed" -gt "$used" ] && used=$claimed
  [ "$used" -gt "$n" ] && used=$n
  echo $((n - used))
}
