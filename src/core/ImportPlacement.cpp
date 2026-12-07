// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/ImportPlacement.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace importplace {

namespace {

constexpr double kPi = 3.14159265358979323846;

double Rad(double deg) { return deg * kPi / 180.0; }

// glm is column-major: m[col][row].
glm::dmat3 AboutX(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return glm::dmat3(1, 0, 0, 0, c, s, 0, -s, c);
}
glm::dmat3 AboutY(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return glm::dmat3(c, 0, -s, 0, 1, 0, s, 0, c);
}
glm::dmat3 AboutZ(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return glm::dmat3(c, s, 0, -s, c, 0, 0, 0, 1);
}

// To 1e-9 degree, and never -0.
double Clean(double deg) {
  const double r = std::round(deg * 1e9) / 1e9;
  return r == 0.0 ? 0.0 : r;
}

} // namespace

bool Placement::IsIdentity() const {
  return translateMm == glm::dvec3(0.0) && rotateDeg == glm::dvec3(0.0) &&
         scale == 1.0;
}

glm::dmat3 Placement::Rotation() const {
  return AboutZ(Rad(rotateDeg.z)) * AboutY(Rad(rotateDeg.y)) *
         AboutX(Rad(rotateDeg.x));
}

glm::dmat4 Placement::Rigid() const {
  glm::dmat4 m(Rotation());
  m[3] = glm::dvec4(translateMm, 1.0);
  return m;
}

glm::dmat4 Placement::Matrix() const {
  glm::dmat4 m(Rotation() * scale);
  m[3] = glm::dvec4(translateMm, 1.0);
  return m;
}

Placement Placement::Then(const glm::dvec3& moveMm, const glm::dmat3& turn,
                          double factor) const {
  // T(d)·Rd·S(f) · T(t)·R·S(s) = T(d + f·Rd·t) · (Rd·R) · S(f·s).
  Placement out;
  out.translateMm = moveMm + factor * (turn * translateMm);
  out.rotateDeg = EulerDeg(turn * Rotation());
  out.scale = factor * scale;
  for (int i = 0; i < 3; i++)
    out.translateMm[i] =
        std::abs(out.translateMm[i]) < 1e-12 ? 0.0 : out.translateMm[i];
  return out;
}

glm::dvec3 EulerDeg(const glm::dmat3& r) {
  // R = Rz(c)·Ry(b)·Rx(a): R20 = -sin b, R21 = cos b sin a, R22 = cos b cos
  // a, R10 = sin c cos b, R00 = cos c cos b (row, column; glm reads
  // r[column][row]).
  const double r20 = r[0][2];
  double a = 0.0, b = 0.0, c = 0.0;
  if (std::abs(r20) < 1.0 - 1e-12) {
    b = std::asin(-r20);
    a = std::atan2(r[1][2], r[2][2]);
    c = std::atan2(r[0][1], r[0][0]);
  } else {
    // Gimbal lock: X and Z turn about the same axis; all of it goes to X.
    b = r20 < 0.0 ? kPi / 2.0 : -kPi / 2.0;
    c = 0.0;
    a = std::atan2(-r[2][1], r[1][1]);
  }
  return {Clean(a * 180.0 / kPi), Clean(b * 180.0 / kPi),
          Clean(c * 180.0 / kPi)};
}

void ReadPlacement(const nlohmann::json& pl, Placement& out,
                   const std::string& who) {
  const std::string forms =
      "translate_mm and rotate_deg: [x, y, z] (about the world axes, X then Y "
      "then Z), or for the turn instead rotate_axis: [x, y, z] with "
      "rotate_angle_deg (a right-hand turn about that axis), or x_axis and "
      "z_axis: [x, y, z] (where the file's X and Z axes go; perpendicular)";
  if (!pl.is_object())
    throw std::runtime_error(who + ": placement is " + forms + ", not " +
                             pl.dump());
  for (const auto& [key, value] : pl.items())
    if (key != "translate_mm" && key != "rotate_deg" &&
        key != "translate_mm_expr" && key != "rotate_deg_expr" &&
        key != "rotate_axis" && key != "rotate_angle_deg" && key != "x_axis" &&
        key != "z_axis")
      throw std::runtime_error(who + ": placement has no '" + key +
                               "'; it takes " + forms);
  const auto triple = [&](const char* key, glm::dvec3& into) {
    if (!pl.contains(key))
      return;
    const nlohmann::json& v = pl.at(key);
    bool ok = v.is_array() && v.size() == 3;
    for (size_t i = 0; ok && i < 3; i++)
      ok = v[i].is_number() && std::isfinite(v[i].get<double>());
    if (!ok)
      throw std::runtime_error(who + ": placement " + key +
                               " is [x, y, z], three finite numbers, not " +
                               v.dump());
    into = {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
  };
  const bool euler =
      pl.contains("rotate_deg") || pl.contains("rotate_deg_expr");
  const bool axisAngle =
      pl.contains("rotate_axis") || pl.contains("rotate_angle_deg");
  const bool frame = pl.contains("x_axis") || pl.contains("z_axis");
  if (int(euler) + int(axisAngle) + int(frame) > 1)
    throw std::runtime_error(
        who + ": placement turns one way, not several: " + forms);
  triple("translate_mm", out.translateMm);
  triple("rotate_deg", out.rotateDeg);
  const auto unit = [&](const char* key) {
    glm::dvec3 v(0.0);
    if (!pl.contains(key))
      throw std::runtime_error(who + ": placement " + key +
                               " is missing: " + forms);
    triple(key, v);
    const double n = glm::length(v);
    if (!(n > 1e-12))
      throw std::runtime_error(who + ": placement " + key +
                               " is a direction, not [0, 0, 0]");
    return v / n;
  };
  if (axisAngle) {
    const glm::dvec3 axis = unit("rotate_axis");
    const nlohmann::json* a =
        pl.contains("rotate_angle_deg") ? &pl.at("rotate_angle_deg") : nullptr;
    if (a == nullptr || !a->is_number() || !std::isfinite(a->get<double>()))
      throw std::runtime_error(
          who +
          ": placement rotate_angle_deg is the turn about rotate_axis, "
          "a finite number of degrees" +
          (a == nullptr ? std::string() : ", not " + a->dump()));
    // Rodrigues: R = cI + s[k]x + (1-c)kk^T.
    const double t = Rad(a->get<double>());
    const double c = std::cos(t), s = std::sin(t), C = 1.0 - c;
    const glm::dvec3& k = axis;
    glm::dmat3 r; // r[column][row]
    r[0] = {c + k.x * k.x * C, k.y * k.x * C + k.z * s,
            k.z * k.x * C - k.y * s};
    r[1] = {k.x * k.y * C - k.z * s, c + k.y * k.y * C,
            k.z * k.y * C + k.x * s};
    r[2] = {k.x * k.z * C + k.y * s, k.y * k.z * C - k.x * s,
            c + k.z * k.z * C};
    out.rotateDeg = EulerDeg(r);
  } else if (frame) {
    const glm::dvec3 x = unit("x_axis");
    const glm::dvec3 z = unit("z_axis");
    const double cosAngle = glm::dot(x, z);
    // Within about a tenth of a degree of square: a frame read off a
    // drawing or a solver is square to that, and anything further off is
    // a mistake the turn would hide.
    if (std::abs(cosAngle) > 2e-3)
      throw std::runtime_error(
          who +
          ": placement x_axis and z_axis must be perpendicular; they "
          "are " +
          std::to_string(std::acos(std::clamp(cosAngle, -1.0, 1.0)) * 180.0 /
                         kPi) +
          " degrees apart");
    // Square it up about z: z is the axis kept exactly.
    const glm::dvec3 xs = glm::normalize(x - cosAngle * z);
    const glm::dvec3 y = glm::cross(z, xs);
    out.rotateDeg = EulerDeg(glm::dmat3(xs, y, z));
  }
}

void ReadScale(const nlohmann::json& sc, Placement& out,
               const std::string& who) {
  if (!sc.is_number() || !std::isfinite(sc.get<double>()) ||
      !(sc.get<double>() > 0.0))
    throw std::runtime_error(who +
                             ": scale is a factor greater than 0 (a mirror "
                             "is not a placement), not " +
                             sc.dump());
  out.scale = sc.get<double>();
}

} // namespace importplace
