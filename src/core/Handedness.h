// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <stdexcept>
#include <string>

// The one reflection a mirrored occurrence means
// (docs/assemblies/README.md#mirrored-occurrences), and the two rules that
// keep it out of every placement matrix.
//
// S is the reflection about the part's own XZ plane, diag(1, -1, 1). Any
// reflection about any plane is a proper placement times S, so one constant
// is enough: a mirrored occurrence is its part's bodies reflected by S once
// (Document::Mirrored), placed by its ordinary rotation + translation.
namespace hand {

// S, as a matrix. Applied to GEOMETRY only -- Document::Mirrored and a
// connector's frame (MirroredFrame) -- never composed into a placement.
inline glm::dmat4 Reflection() {
  glm::dmat4 s(1.0);
  s[1][1] = -1.0;
  return s;
}

// A connector frame F of the part, as it stands on the part's mirror image:
// S * F is the reflected frame, left-handed, so its X axis is negated to make
// it proper again. The origin and the Z axis (every mate's axis) are the
// reflected ones exactly, so a revolute on a mirrored part turns about the
// mirror image of its axis -- and reads opposite in sense, which is the
// physics of an opposite-hand part, not a quirk.
inline glm::dmat4 MirroredFrame(const glm::dmat4& f) {
  glm::dmat4 flipX(1.0);
  flipX[0][0] = -1.0;
  return Reflection() * f * flipX;
}

// Whether `m` is a rigid placement's matrix rather than a reflection: the
// determinant of its 3x3 is positive.
inline bool IsProper(const glm::dmat4& m) {
  return glm::determinant(glm::dmat3(m)) > 0.0;
}

// Thrown when a reflection reaches code that can only hold a rotation (a
// quaternion write-back): a bug, never an input, so it is loud.
inline void RequireProper(const glm::dmat4& m, const char* where) {
  if (!IsProper(m))
    throw std::logic_error(std::string(where) +
                           ": handed a reflection (determinant < 0); a "
                           "placement is a rotation and a translation, and "
                           "a mirrored occurrence's reflection lives in its "
                           "geometry, never in its matrix");
}

// Why a placed sub-assembly is not mirrored, and why a standard part is not:
// the refusals every entry point (the file, the RPCs, the GUI) gives.
inline constexpr const char* kMirrorAssemblyRefusal =
    "a placed sub-assembly cannot be mirrored (its bought and standard parts "
    "would have to keep their hand while the rest reflects); mirror the parts "
    "inside it instead";
inline constexpr const char* kMirrorStandardRefusal =
    "is a standard part, bought in one hand (a right-hand thread is never "
    "left-hand by placement), so it cannot be mirrored; place it as it is";

} // namespace hand
