# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""`lobole-photo`: the sheet to print, and photos to a mesh.

    lobole-photo sheet sheet.pdf [--paper a4|letter]
    lobole-photo carve a.jpg b.jpg c.jpg --out object.stl
                 [--check-x-mm 140.2 --check-y-mm 139.9] [--outlines DIR]
"""
from __future__ import annotations

import argparse
import json
import sys

from . import PhotoError, carve, write_sheet


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        prog="lobole-photo",
        description="Phone photos of an object on a printed sheet, to a "
                    "mesh of it at true size.")
    sub = ap.add_subparsers(dest="command", required=True)
    s = sub.add_parser("sheet", help="write the sheet to print (a PDF)")
    s.add_argument("path")
    s.add_argument("--paper", default="a4", choices=["a4", "letter"])
    c = sub.add_parser(
        "carve", help="photos of ONE resting position to a mesh (STL)")
    c.add_argument("photos", nargs="+")
    c.add_argument("--out", required=True, help="the STL to write")
    c.add_argument("--check-x-mm", type=float,
                   help="the check length under the top row, as measured")
    c.add_argument("--check-y-mm", type=float,
                   help="the check length beside the left column, as measured")
    c.add_argument("--outlines", metavar="DIR",
                   help="also write each photo with the mesh's outline on it")
    args = ap.parse_args(argv)
    try:
        if args.command == "sheet":
            reply = write_sheet(args.path, args.paper)
        else:
            reply = carve(args.photos, args.out, args.check_x_mm,
                          args.check_y_mm, args.outlines)
    except PhotoError as e:
        print(f"lobole-photo: {e}", file=sys.stderr)
        return 2
    print(json.dumps(reply, indent=1))
    for w in reply.get("warnings", []):
        print(f"lobole-photo: warning: {w}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
