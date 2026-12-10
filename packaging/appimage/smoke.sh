#!/usr/bin/env bash
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# Run the GUI AppImage the way a user's machine would, in a fresh image
# that has never seen the build (docs/packaging/README.md#the-gui-appimage):
#
#   packaging/appimage/smoke.sh APPIMAGE VERSION [--no-vulkan | --no-driver]
#
# Installs only what any desktop already has (python3 for the smoke itself,
# the Vulkan loader with Mesa's lavapipe, X11, fontconfig, D-Bus) and Xvfb,
# with whichever package manager the image has, then:
#   - tools/release-smoke.py: it starts, models with OpenCASCADE, solves a
#     sketch, finds the ccx it carries and solves a study on it (--calculix),
#     and its --headless instance starts a renderer for one screenshot, on
#     a software device (--screenshot --expect-software: no container has a
#     GPU), which ping names;
#   - a GUI test (app/boots_and_renders) in a window on Xvfb: the host's
#     Vulkan driver loads into the bundled app and renders, which is what
#     the nix bundle could not do;
#   - with VK_ICD_FILENAMES=/nonexistent, the start restarts itself on the
#     host's lavapipe (docs/rendering/README.md#the-device-ladder): ping says
#     so, and app/boots_and_renders passes through the restart;
#   - with no Vulkan driver at all and LOBOLE_SOFTWARE_DRIVER=none, exit 3
#     and last-startup-failure.txt, with and without a way to show a box.
#
# --no-vulkan is the other host: X11, fontconfig, D-Bus and python, and
# neither the Vulkan loader nor any driver (a VM, the AppImage catalog's
# test machine). The bundled loader is what runs: release-smoke.py passes
# over --headless, and a window renders on the lavapipe the AppImage
# carries (release-smoke.py --software-device: software in ping, a saved
# part opened again, a screenshot, kept in $LOBOLE_SMOKE_LOG_DIR or /tmp);
# with LOBOLE_SOFTWARE_DRIVER=none it is exit 3 with the report naming the
# driver packages, with and without a way to show a box. --no-driver is the
# same with the host's loader and no driver. Each fails if the image has
# what it must not (a driver manifest; for --no-vulkan, a loader), so it
# cannot pass as the first lane. No container has a GPU (/dev/dri).
# Containers have no FUSE, so the AppImage runs extracted.
set -euo pipefail

appimage="$(realpath "$1")"
version="$2"
lane=mesa
[ "${3:-}" = --no-vulkan ] && lane=none
[ "${3:-}" = --no-driver ] && lane=loader
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

if command -v apt-get > /dev/null; then
  vulkan="libvulkan1 mesa-vulkan-drivers"
  [ "$lane" = none ] && vulkan=
  [ "$lane" = loader ] && vulkan=libvulkan1
  apt-get update
  # shellcheck disable=SC2086 # $vulkan is a list, or nothing
  "$repo/tools/apt-retry" apt-get install -y --no-install-recommends \
    python3 $vulkan xvfb libx11-6 libx11-xcb1 \
    libxcursor1 libxrandr2 libxinerama1 libxi6 libfontconfig1 libdbus-1-3 \
    libxcb-dri3-0 libdrm2 libwayland-client0
elif command -v dnf > /dev/null; then
  vulkan="vulkan-loader mesa-vulkan-drivers"
  [ "$lane" = none ] && vulkan=
  [ "$lane" = loader ] && vulkan=vulkan-loader
  # shellcheck disable=SC2086
  dnf install -y python3 $vulkan \
    xorg-x11-server-Xvfb libX11 libX11-xcb libXcursor libXrandr libXinerama \
    libXi fontconfig dbus-libs libdrm libwayland-client
else
  echo "no apt-get or dnf in this image" >&2
  exit 1
fi

# Its update information (docs/packaging/README.md#updating-the-appimage),
# read back by the runtime itself: what AppImageUpdate would follow.
info="$("$appimage" --appimage-updateinformation 2> /dev/null || true)"
case "$info" in
  "gh-releases-zsync|"*"|latest|lobole-*-x86_64.AppImage.zsync") ;;
  *)
    echo "FAIL: the AppImage carries no update information ('$info')" >&2
    exit 1
    ;;
esac

if [ "$lane" != mesa ]; then
  # What these lanes are for: no driver anywhere the loader would look, and
  # for --no-vulkan no loader where the dynamic linker would.
  found=
  [ "$lane" = none ] &&
    found="$( (ldconfig -p 2> /dev/null | grep 'libvulkan\.so\.1 ') || true)"
  for d in /usr/share/vulkan/icd.d /etc/vulkan/icd.d /usr/local/share/vulkan/icd.d; do
    [ -d "$d" ] && found="$found $(ls "$d")"
  done
  if [ -n "${found// /}" ]; then
    echo "appimage-smoke: $3, yet the image has Vulkan: $found" >&2
    exit 1
  fi
fi

# The smoke drives the app with the SDK, which needs Python 3.11; 22.04's
# python3 is 3.10. The app itself needs no Python.
python=python3
if ! python3 -c 'import sys; sys.exit(sys.version_info < (3, 11))'; then
  "$repo/tools/apt-retry" apt-get install -y --no-install-recommends \
    python3.11
  python=python3.11
fi

export APPIMAGE_EXTRACT_AND_RUN=1
shots="${LOBOLE_SMOKE_LOG_DIR:-/tmp}"
mkdir -p "$shots"
"$python" "$repo/tools/release-smoke.py" --port 8437 --version "$version" \
  --calculix --screenshot "$shots/headless-$lane.png" --expect-software \
  -- "$appimage"

Xvfb :99 -screen 0 1600x1000x24 &
xvfb=$!
trap 'kill $xvfb' EXIT
for _ in $(seq 50); do [ -e /tmp/.X11-unix/X99 ] && break; sleep 0.2; done
if [ "$lane" = mesa ]; then
  DISPLAY=:99 "$appimage" --gui-tests --gui-test-filter boots_and_renders
  echo "appimage-smoke: the window opened and rendered"

  # A driver variable pointing nowhere (a stale VK_ICD_FILENAMES): the start
  # cannot get a hardware renderer and restarts itself on lavapipe, which
  # draws the window (docs/rendering/README.md#the-device-ladder).
  DISPLAY=:99 LOBOLE_NO_DIALOG=1 VK_ICD_FILENAMES=/nonexistent \
    VK_DRIVER_FILES=/nonexistent "$python" "$repo/tools/release-smoke.py" \
    --software-restart --port 8438 -- "$appimage"
  DISPLAY=:99 VK_ICD_FILENAMES=/nonexistent VK_DRIVER_FILES=/nonexistent \
    "$appimage" --gui-tests --gui-test-filter boots_and_renders
  echo "appimage-smoke: with no hardware driver it restarted on lavapipe"
else
  # No driver on the host: the lavapipe the AppImage carries renders the
  # window, added to the loader's drivers by AppRun or, where the loader is
  # too old for VK_ADD_DRIVER_FILES, through the software restart.
  shots="${LOBOLE_SMOKE_LOG_DIR:-/tmp}"
  mkdir -p "$shots"
  DISPLAY=:99 LOBOLE_NO_DIALOG=1 "$python" "$repo/tools/release-smoke.py" \
    --software-device "$shots/appimage-software-device.png" --port 8438 \
    -- "$appimage"
  DISPLAY=:99 LOBOLE_NO_DIALOG=1 "$appimage" --gui-tests \
    --gui-test-filter boots_and_renders
  echo "appimage-smoke: with no driver on the host it rendered on its own lavapipe"
fi

# No usable renderer is exit 3 and a failure file, never a crash or a hang
# (docs/packaging/README.md#when-it-will-not-start). Twice: once with the
# box suppressed, once without LOBOLE_NO_DIALOG, zenity, kdialog or a
# session bus (this image has none of them), where the chain must end at
# the text file.
# LOBOLE_SOFTWARE_DRIVER=none turns the restart off and keeps AppRun from
# adding the bundled lavapipe, so no lane has a driver for this.
state="$(mktemp -d)"
no_renderer() {
  local code=0
  env "$@" XDG_STATE_HOME="$state" VK_ICD_FILENAMES=/nonexistent \
    VK_DRIVER_FILES=/nonexistent LOBOLE_SOFTWARE_DRIVER=none DISPLAY=:99 \
    timeout 120 "$appimage" --hidden --autosave 0 > "$state/out.txt" 2>&1 || code=$?
  if [ "$code" != 3 ] || [ ! -s "$state/lobole/last-startup-failure.txt" ]; then
    echo "appimage-smoke: with no Vulkan driver, expected exit 3 and the" \
      "failure file; got exit $code:" >&2
    cat "$state/out.txt" >&2
    exit 1
  fi
  if [ "$lane" != mesa ] &&
     ! grep -q 'libvulkan1 mesa-vulkan-drivers' "$state/lobole/last-startup-failure.txt"; then
    echo "appimage-smoke: the report does not name the driver packages:" >&2
    cat "$state/lobole/last-startup-failure.txt" >&2
    exit 1
  fi
  rm -f "$state/lobole/last-startup-failure.txt"
}
no_renderer LOBOLE_NO_DIALOG=1
no_renderer -u LOBOLE_NO_DIALOG DBUS_SESSION_BUS_ADDRESS=unix:path=/nonexistent
echo "appimage-smoke: no driver says why (exit 3, last-startup-failure.txt)"
