#!/bin/sh
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
#
# Writes the Sculta fixtures in this directory (docs/interchange/sculta.md,
# tests/sculta_import_smoke.py).
#
# Provenance: flange.step, flange.glb and grip.stl are OUTPUTS of Sculta
# 0.4.6 (https://github.com/wrong-nebula/sculta, GPL-3.0, a separate
# project), written from the two scripts beside this one, which are ours.
# No Sculta code or documentation is in this repository; the files are
# committed so no test needs Sculta installed.
#
# Usage: make.sh SCULTA   (the sculta binary: `cargo build --release` in a
#                          checkout of it gives target/release/sculta)
set -eu
sculta=${1:?usage: make.sh SCULTA}
cd "$(dirname "$0")"
# Exact B-Rep: Sculta lifts the planes and cylinders of a mechanical part.
"$sculta" eval --out flange.step flange.sculta
# The same part as glTF: metres and Y up by the format.
"$sculta" eval --out flange.glb flange.sculta
# Organic: subdivided, twisted and bent, then decimated to keep the file
# small. STEP would be one planar face per triangle; STL is the export.
"$sculta" eval --out grip.stl grip.sculta
