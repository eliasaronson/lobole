#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A result struct turns a wrong answer into a build error
(docs/scripting/rpc.md#an-answer-is-a-struct).

Compiles three handlers against src/remote/RpcResult.h with -fsyntax-only:
an honest one, which must build (so a failure below is the planted mistake
and not a missing include), one assigning a misspelt field
(`row.length_modee`), and one returning the struct by aggregate
initialisation with a required member left out, under
-Werror=missing-field-initializers -- which a bare key in an ad-hoc JSON
object never was.

    rpc_results_compile_gate.py <c++ compiler> <include dir>...
"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), "src")

HEAD = '''
#include "remote/RpcResult.h"
namespace remote {
struct Seg {
  int from;
  int to;
  double length_mm;
  std::optional<std::string> length_mode;
};
LOBOLE_RESULT(Seg, from, to, length_mm, length_mode)
}
'''
CASES = {
    "honest": (True, '''
nlohmann::json Handle() {
  remote::Seg row{1, 2, 3.0, std::nullopt};
  row.length_mode = "slack";
  return remote::Answer(row);
}'''),
    "misspelt": (False, '''
nlohmann::json Handle() {
  remote::Seg row{1, 2, 3.0, std::nullopt};
  row.length_modee = "slack";
  return remote::Answer(row);
}'''),
    "required_left_out": (False, '''
nlohmann::json Handle() { return remote::Answer(remote::Seg{1, 2}); }'''),
}


def main():
    cxx, includes = sys.argv[1], sys.argv[2:]
    flags = ["-std=c++23", "-fsyntax-only",
             "-Werror=missing-field-initializers", "-I", SRC]
    for inc in includes:
        for d in inc.split(";"):
            # The compiler's own directory again would put it before the C++
            # library's, whose <cstdlib> then finds no stdlib.h after it.
            if d and os.path.normpath(d) != "/usr/include":
                flags += ["-isystem", d]
    bad = []
    with tempfile.TemporaryDirectory() as tmp:
        for name, (builds, body) in CASES.items():
            path = os.path.join(tmp, name + ".cpp")
            with open(path, "w") as f:
                f.write(HEAD + body + "\n")
            r = subprocess.run([cxx, *flags, path], capture_output=True,
                               text=True)
            if (r.returncode == 0) != builds:
                bad.append(f"{name}: {'did not build' if builds else 'built'}"
                           f"\n{r.stderr[-2000:]}")
            else:
                print(f"{name}: {'builds' if builds else 'refused'}")
    if bad:
        print("\n".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
