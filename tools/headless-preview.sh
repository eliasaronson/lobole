#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# headless-preview — a Designer instance that renders WITHOUT a visible window
# or your display session, for agents and CI to drive + screenshot themselves.
#
# Default is `lobole --headless`: no window and no display server at all,
# and a real Vulkan renderer started the first time something asks for
# pixels — screenshot, render_still, render_sheet, render options and face
# selection all work, no Xvfb involved; --start returns at the first ping,
# before any renderer is paid for. The one thing it
# cannot do is DRIVE the GUI (ui_action needs an interface to click), so
# `--gui` keeps the old shape: the windowed app, invisible, under Xvfb.
#
# It runs on a SCRATCH port (tools/scratch_port.py), so parallel agents and
# git worktrees each get their own without colliding with one another or
# with an instance a human launched.
#
# Usage:
#   tools/headless-preview.sh [port]            # serve until Ctrl-C (default 8798)
#   tools/headless-preview.sh --start [port]    # background it, WAIT until it
#                                               # answers, print its pid, exit
#   tools/headless-preview.sh --gui [port]      # windowed under Xvfb: ui_action works
#   tools/headless-preview.sh --stop [port] [--force]
#                                               # stop it, by the pid it announced
#   tools/headless-preview.sh --render PROJECT OUT.png [port]
#                                               # one-shot: open, screenshot, exit
#
# Drive it with `python3 -m lobole.client <port> ...` or the MCP server
# (LOBOLE_PORT=<port>).
#
# An instance belongs to whoever started it: every form here records the
# starter's worktree (its git top level, else the directory) as
# LOBOLE_INSTANCE_OWNER in the app's environment (read back from /proc);
# --start refuses a port tools/scratch_port.py claimed for another worktree,
# and --stop refuses an instance another tree started unless given --force.
# An instance with NO owner was launched some other way -- by a human, whose
# instance and open document an agent never touches -- and --stop refuses it
# even with --force. An agent once opened
# its project in another's instance mid-render and then stopped it: the
# port was its worktree's, but the other had started an instance there
# (docs/scripting/README.md#the-instance-registry).
set -eu

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$ROOT/build/lobole"
[ -x "$BIN" ] || { echo "headless-preview: no binary at $BIN — build it first." >&2; exit 1; }
if [ "$(uname -s)" = Darwin ]; then
  # shellcheck source=macos-env.sh
  . "$ROOT/tools/macos-env.sh"
fi
# An agent's instance: no native message box waits for a click
# (app/StartupReport.h).
export LOBOLE_NO_DIALOG="${LOBOLE_NO_DIALOG:-1}"

# Only the --gui path needs a display server; resolve Xvfb lazily so the
# default path works on a machine that has neither X nor xvfb-run.
resolve_xvfb() {
  # PATH, or nixpkgs resolved once and kept (tools/xvfb-run-path). The
  # nix-shell lookup can fail (a GC'd/HOME-less env) and yield nothing, so it
  # is guarded instead of exec'ing nothing ("exec: : not found").
  if ! XVFB_RUN="$("$ROOT/tools/xvfb-run-path")"; then
    echo "headless-preview: xvfb-run not found (not on PATH, and the nixpkgs" >&2
    echo "  fallback failed). Install it or run inside 'nix-shell -p xvfb-run'." >&2
    exit 1
  fi
}

# Whether pid $1 still runs. kill -0 also answers for a zombie, which holds
# nothing and never goes where nobody reaps it: in a container whose first
# process is not an init, every stopped instance stays one.
running() {
  kill -0 "$1" 2>/dev/null || return 1
  [ -r /proc/self/stat ] || return 0 # macOS has no /proc
  # Nothing to read: it was reaped since the line above.
  case "$(sed 's/.*) //; s/ .*//' "/proc/$1/stat" 2>/dev/null)" in
  "" | Z) return 1 ;;
  esac
}

# Block until the remote answers ping, so callers know it's drivable. Given
# the pid just launched, the answer must come from THAT process: a port handed
# out earlier (worktree-build.sh prints one) can be taken by another instance
# before this one binds it, and then the new app fails to listen while the old
# one answers every ping -- a parallel agent once drove another's instance for
# minutes that way. So: the launched process must still be alive, and the pid
# `ping` reports must be it.
wait_ready() {
  local port="$1" want="${2:-}" i out got
  for i in $(seq 1 100); do
    if [ -n "$want" ] && ! running "$want"; then
      echo "headless-preview: the instance for port $port exited before" \
        "answering (is the port taken?)" >&2
      return 1
    fi
    if out="$(PYTHONPATH="$ROOT/python" python3 -m lobole.client "$port" ping 2>/dev/null)"; then
      [ -z "$want" ] && return 0
      got="$(printf '%s' "$out" | python3 -c \
        'import json, sys; print(json.load(sys.stdin).get("pid", ""))')"
      [ "$got" = "$want" ] && return 0
      echo "headless-preview: port $port is answered by pid ${got:-unknown}," \
        "not the $want just started: another instance holds it" >&2
      kill "$want" 2>/dev/null || true
      return 1
    fi
    sleep 0.2
  done
  echo "headless-preview: instance on $port never became ready" >&2
  return 1
}

# A scratch instance must not write the HUMAN's preferences. Settings live in
# $XDG_CONFIG_HOME/lobole (docs/ui/settings.md), and an agent calling
# set_settings — or just toggling shadows to compare a render — would
# otherwise change the config of the human's own app. Point it at a
# per-port scratch dir, seeded from the real one so the preview still LOOKS
# like the user's app. Same reasoning as the per-shard isolation in
# gui-tests-xvfb.sh. Override by exporting XDG_CONFIG_HOME yourself.
if [ -z "${LOBOLE_PREVIEW_CONFIG:-}" ]; then
  LOBOLE_PREVIEW_CONFIG="${TMPDIR:-/tmp}/designer-preview-config-$$"
  mkdir -p "$LOBOLE_PREVIEW_CONFIG/lobole"
  REAL_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/lobole"
  [ -f "$REAL_DIR/settings.json" ] &&
    cp "$REAL_DIR/settings.json" "$LOBOLE_PREVIEW_CONFIG/lobole/settings.json"
  # ...and the MACHINE store. A setup names its machine by name, so a preview
  # without one refuses every CAM job with "no machine called '6090'" against
  # a machine plainly on disk -- the same trap the headless RPC path fell into
  # (docs/cam/setup.md#machine-profiles), arriving from the other side. Copied, so
  # an agent editing a machine here cannot touch the shop's.
  #
  # The print profile store likewise
  # (docs/tolerances/README.md#print-profiles): a printed part names its
  # profile, and a preview without the store reports every one `missing`.
  #
  # settings.json, machines/ and print_profiles/ only, explicitly. `cp -r` of
  # the whole directory would take anything else kept there with it, and a
  # scratch dir under /tmp is not where credentials belong.
  [ -d "$REAL_DIR/machines" ] &&
    cp -r "$REAL_DIR/machines" "$LOBOLE_PREVIEW_CONFIG/lobole/"
  [ -d "$REAL_DIR/print_profiles" ] &&
    cp -r "$REAL_DIR/print_profiles" "$LOBOLE_PREVIEW_CONFIG/lobole/"
fi
export XDG_CONFIG_HOME="$LOBOLE_PREVIEW_CONFIG"

# --stop <port>: kill the instance on that port, by the PID IT ANNOUNCED.
# There was no supported way to stop one, so the reflex is `pkill -f designer`
# or `pgrep -f "remote 8842"` — and BOTH match the shell that runs them, so an
# agent tearing down its own scratch instance kills its own session instead.
#
# The pid is found WHATEVER XDG_STATE_HOME the instance was started with: an
# instance started under a scratch state dir announces itself in THAT
# registry, and a --stop from a shell without the variable found nothing.
# So, in order, the first candidate that is a live lobole serving this
# port wins:
#   1. the pid file --start writes in a state-independent run dir;
#   2. the instance itself: `ping` reports its pid, no registry needed;
#   3. the registry under this shell's XDG_STATE_HOME, then the default one.
# A candidate counts only when /proc says it IS a lobole with `--remote
# PORT` on its command line, so a stale file naming a recycled pid never
# kills a stranger. The registry it announced in is read from the process's
# own environment, and cleared with the pid file.
RUN_DIR="${XDG_RUNTIME_DIR:-${TMPDIR:-/tmp}}/designer-preview"
# Who is asking: the worktree the shell is in, else its directory.
CALLER="$(git rev-parse --show-toplevel 2>/dev/null || pwd -P)"
inside() { # path owner -- whether path is owner or below it
  local path owner
  path="$(cd "$1" 2>/dev/null && pwd -P || printf '%s' "$1")"
  owner="$(cd "$2" 2>/dev/null && pwd -P || printf '%s' "$2")"
  case "$path/" in "$owner"/*) return 0 ;; esac
  return 1
}
is_instance() { # pid port
  local pid="$1" port="$2" cmd
  [ -n "$pid" ] || return 1
  if [ "$(uname -s)" = Darwin ]; then
    cmd="$(ps -p "$pid" -o command= 2>/dev/null) "
  else
    [ -r "/proc/$pid/cmdline" ] || return 1
    cmd="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
  fi
  case "$cmd" in
    *lobole*" --remote $port "*) return 0 ;;
  esac
  return 1
}
reg_pid() {
  sed -n 's/.*"pid"[[:space:]]*:[[:space:]]*\([0-9]*\).*/\1/p' "$1" 2>/dev/null
}
ping_pid() {
  PYTHONPATH="$ROOT/python" python3 -m lobole.client "$1" ping 2>/dev/null |
    python3 -c 'import json, sys; print(json.load(sys.stdin).get("pid", ""))' \
      2>/dev/null
}
# Every instance started below is this tree's: --stop reads it back.
export LOBOLE_INSTANCE_OWNER="$CALLER"
if [ "${1:-}" = "--stop" ]; then
  PORT="${2:-8798}"
  FORCE=""
  [ "${2:-}" = "--force" ] && { PORT="${3:-8798}"; FORCE=1; }
  [ "${3:-}" = "--force" ] && FORCE=1
  PID=""
  for cand in "$(cat "$RUN_DIR/$PORT.pid" 2>/dev/null)" "$(ping_pid "$PORT")" \
      "$(reg_pid "${XDG_STATE_HOME:-$HOME/.local/state}/lobole/instances/$PORT.json")" \
      "$(reg_pid "$HOME/.local/state/lobole/instances/$PORT.json")"; do
    if is_instance "$cand" "$PORT"; then PID="$cand"; break; fi
  done
  if [ -z "$PID" ]; then
    # The pid file is the most reliable of the four candidates, so it is kept
    # when the stop FAILS: deleting it here used to remove the one record that
    # would have found the instance on a later attempt, which turned a stop
    # that matched nothing into a stop that could never match again.
    echo "headless-preview: no lobole instance serving port $PORT" >&2
    exit 1
  fi
  # Where it announced itself and who started it: its own environment,
  # read before it dies.
  ITS_STATE=""
  ITS_OWNER=""
  if [ -r "/proc/$PID/environ" ]; then
    ITS_STATE="$(tr '\0' '\n' <"/proc/$PID/environ" 2>/dev/null |
      sed -n 's/^XDG_STATE_HOME=//p')"
    ITS_OWNER="$(tr '\0' '\n' <"/proc/$PID/environ" 2>/dev/null |
      sed -n 's/^LOBOLE_INSTANCE_OWNER=//p')"
  fi
  ITS_REG="${ITS_STATE:-$HOME/.local/state}/lobole/instances/$PORT.json"
  # Without /proc (macOS) the owner is read from the registry entry, which
  # the app writes from the same variable.
  if [ ! -r "/proc/$PID/environ" ]; then
    for reg in "${XDG_STATE_HOME:-$HOME/.local/state}/lobole/instances/$PORT.json" \
        "$HOME/.local/state/lobole/instances/$PORT.json"; do
      [ "$(reg_pid "$reg")" = "$PID" ] || continue
      ITS_REG="$reg"
      ITS_OWNER="$(python3 -c 'import json, sys
print(json.load(open(sys.argv[1])).get("owner", ""))' "$reg" 2>/dev/null || true)"
      break
    done
  fi
  # An instance with no owner was not started from here: a human's launch
  # (or a test's, which stops its own by pid). It is never this script's to
  # stop, --force or not -- a --stop by port once killed the human's own
  # instance.
  if [ -z "$ITS_OWNER" ]; then
    echo "headless-preview: port $PORT is served by pid $PID, which no" \
      "worktree started (a human's instance?): it is never stopped from here" >&2
    exit 1
  fi
  # Ours only when this tree started it; --force takes another tree's.
  if [ -z "$FORCE" ] && [ -n "$ITS_OWNER" ] && ! inside "$CALLER" "$ITS_OWNER"; then
    echo "headless-preview: port $PORT is served by pid $PID, which" \
      "$ITS_OWNER started: not this tree's ($CALLER) to stop. Stop it" \
      "from there, or pass --force if it is yours" >&2
    exit 1
  fi
  rm -f "$RUN_DIR/$PORT.pid"
  # SIGTERM, then make sure. An instance in the middle of a FEM
  # factorization shuts down only once the factorization ends (it has no
  # interruption points), and "stopped" printed after a bare kill left one
  # holding 9 GB for an hour. So wait for it to go, and SIGKILL it if it has
  # not within the grace period.
  kill "$PID"
  for _ in $(seq 50); do
    running "$PID" || break
    sleep 0.2
  done
  if running "$PID"; then
    if kill -KILL "$PID" 2>/dev/null; then
      echo "headless-preview: $PID ignored SIGTERM for 10 s; killed it" >&2
    fi
  fi
  echo "headless-preview: stopped $PID on port $PORT"
  [ "$(reg_pid "$ITS_REG")" = "$PID" ] && rm -f "$ITS_REG"
  exit 0
fi

# --start <port>: the same headless instance, BACKGROUNDED, waited for, and
# announced. Without it every caller writes `nohup ... &` followed by a sleep,
# and the sleep is always a guess -- one dogfooding round spent six and a half
# minutes sleeping 16 s at a time past an instance that is drivable in about
# one. `wait_ready` below is the answer and was reachable only from --render.
if [ "${1:-}" = "--start" ]; then
  PORT="${2:-8798}"
  CLAIMED="$(python3 "$ROOT/tools/scratch_port.py" --claimed-by "$PORT" 2>/dev/null || true)"
  if [ -n "$CLAIMED" ] && ! inside "$CALLER" "$CLAIMED"; then
    echo "headless-preview: port $PORT is claimed for the worktree $CLAIMED," \
      "not this one ($CALLER); pick another with tools/scratch_port.py" >&2
    exit 1
  fi
  LOG="${LOBOLE_PREVIEW_LOG:-${TMPDIR:-/tmp}/designer-preview-$PORT.log}"
  # Its own session, so it survives the shell that started it and takes no
  # SIGHUP when that shell goes away. `nohup` is the fallback where setsid is
  # not installed; both leave the app parented to init, which is what --stop
  # (and the instance registry it reads) already assumes.
  if command -v setsid >/dev/null; then
    setsid "$BIN" --headless --remote "$PORT" >"$LOG" 2>&1 </dev/null &
  else
    nohup "$BIN" --headless --remote "$PORT" >"$LOG" 2>&1 </dev/null &
  fi
  # setsid and nohup both exec in place here (a background job is not a
  # process-group leader), so $! is the app itself.
  APP=$!
  wait_ready "$PORT" "$APP" || { echo "headless-preview: see $LOG" >&2; exit 1; }
  # The pid file --stop reads first: outside any XDG_STATE_HOME, so a
  # --stop from a shell that does not share this one's finds it.
  mkdir -p "$RUN_DIR" && echo "$APP" >"$RUN_DIR/$PORT.pid"
  echo "headless-preview: ready on $PORT (pid $APP, log $LOG)"
  echo "headless-preview: stop it with $0 --stop $PORT"
  exit 0
fi

if [ "${1:-}" = "--render" ]; then
  PROJECT="$2"; OUT="$3"; PORT="${4:-8798}"
  # One-shot: serve headless, drive, tear down. The app dies with the trap.
  "$BIN" --headless --remote "$PORT" &
  APP=$!
  trap 'kill "$APP" 2>/dev/null || true' EXIT
  wait_ready "$PORT" "$APP"
  PYTHONPATH="$ROOT/python" python3 -m lobole.client "$PORT" open_project "{\"path\": \"$PROJECT\"}" >/dev/null
  PYTHONPATH="$ROOT/python" python3 -m lobole.client "$PORT" fit_view >/dev/null 2>&1 || true
  PYTHONPATH="$ROOT/python" python3 -m lobole.client "$PORT" screenshot "{\"path\": \"$OUT\"}" >/dev/null
  echo "headless-preview: wrote $OUT"
  exit 0
fi

if [ "${1:-}" = "--gui" ]; then
  PORT="${2:-8798}"
  if [ "$(uname -s)" = Darwin ]; then
    echo "headless-preview: starting WINDOWED instance on --remote $PORT (hidden; ui_action works)"
    exec "$BIN" --hidden --remote "$PORT"
  fi
  resolve_xvfb
  # GLFW prefers Wayland whenever WAYLAND_DISPLAY is set, so from a shell in
  # a Wayland session the "Xvfb" instance opened a hidden window on the
  # user's own compositor instead, never presented, and stalled.
  unset WAYLAND_DISPLAY
  echo "headless-preview: starting WINDOWED instance on --remote $PORT (Xvfb; ui_action works)"
  exec "$XVFB_RUN" -a -s '-screen 0 1280x720x24' \
    nix-shell "$ROOT/shell.nix" --run "'$BIN' --hidden --remote $PORT"
fi

PORT="${1:-8798}"
echo "headless-preview: starting headless instance on --remote $PORT (no display server; it renders when asked)"
exec "$BIN" --headless --remote "$PORT"
