// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/MjcfWriter.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <sstream>

namespace sim {

std::string Num(double v) {
  if (v == 0.0 || !std::isfinite(v))
    return "0";
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.9g", v);
  return buf;
}

namespace {

std::string Esc(const std::string& s) {
  std::string out;
  for (char c : s) {
    switch (c) {
    case '&':
      out += "&amp;";
      break;
    case '<':
      out += "&lt;";
      break;
    case '>':
      out += "&gt;";
      break;
    case '"':
      out += "&quot;";
      break;
    default:
      out += c;
    }
  }
  return out;
}

std::string Vec(const glm::dvec3& v) {
  return Num(v.x) + " " + Num(v.y) + " " + Num(v.z);
}

std::string Quat(const glm::dquat& q) { // MuJoCo: w x y z
  return Num(q.w) + " " + Num(q.x) + " " + Num(q.y) + " " + Num(q.z);
}

std::string Rgba(const glm::dvec4& c) {
  return Num(c.r) + " " + Num(c.g) + " " + Num(c.b) + " " + Num(c.a);
}

} // namespace

std::string WriteMjcf(const Model& model, const std::vector<MeshFile>& meshes,
                      const std::string& modelName,
                      const std::string& meshDir) {
  std::ostringstream x;
  x << "<mujoco model=\"" << Esc(modelName) << "\">\n";
  x << "  <!-- Written by Loboele: SI units, Z up. Each joint's coordinate is "
       "its mate's value (ref = the value as exported). -->\n";
  x << "  <compiler angle=\"radian\" autolimits=\"true\" "
       "inertiafromgeom=\"false\" balanceinertia=\"true\" meshdir=\""
    << Esc(meshDir) << "\"/>\n";
  x << "  <option timestep=\"" << Num(model.timestep)
    << "\" gravity=\"0 0 -9.81\"/>\n";
  if (!meshes.empty()) {
    x << "  <asset>\n";
    for (const MeshFile& m : meshes)
      x << "    <mesh name=\"" << Esc(m.name) << "\" file=\"" << Esc(m.file)
        << "\"/>\n";
    x << "  </asset>\n";
  }

  std::vector<std::vector<int>> children(model.bodies.size());
  for (size_t i = 1; i < model.bodies.size(); i++)
    if (model.bodies[i].parent >= 0)
      children[model.bodies[i].parent].push_back(static_cast<int>(i));

  const auto geoms = [&](const Body& b, const std::string& pad) {
    for (const Geom& g : b.geoms) {
      x << pad << "<geom type=\"mesh\" mesh=\"" << Esc(meshes[g.mesh].name)
        << "\" pos=\"" << Vec(g.pos) << "\" quat=\"" << Quat(g.quat)
        << "\" rgba=\"" << Rgba(g.rgba) << "\"";
      if (!g.collide)
        x << " contype=\"0\" conaffinity=\"0\" group=\"1\"";
      x << "/>\n";
    }
    for (const Site& s : b.sites)
      x << pad << "<site name=\"" << Esc(s.name) << "\" pos=\"" << Vec(s.pos)
        << "\" size=\"0.002\"/>\n";
  };
  std::function<void(int, const std::string&)> body =
      [&](int i, const std::string& pad) {
        const Body& b = model.bodies[i];
        const glm::dvec3 pos = b.world - model.bodies[b.parent].world;
        x << pad << "<body name=\"" << Esc(b.name) << "\" pos=\"" << Vec(pos)
          << "\">\n";
        const std::string in = pad + "  ";
        const glm::dmat3& I = b.inertia;
        x << in << "<inertial pos=\"" << Vec(b.com) << "\" mass=\""
          << Num(b.mass) << "\" fullinertia=\"" << Num(I[0][0]) << " "
          << Num(I[1][1]) << " " << Num(I[2][2]) << " " << Num(I[1][0]) << " "
          << Num(I[2][0]) << " " << Num(I[2][1]) << "\"/>\n";
        for (const Joint& j : b.joints) {
          if (j.type == Joint::Type::Free) {
            x << in << "<freejoint name=\"" << Esc(j.name) << "\"/>\n";
            continue;
          }
          x << in << "<joint name=\"" << Esc(j.name) << "\" type=\""
            << (j.type == Joint::Type::Hinge   ? "hinge"
                : j.type == Joint::Type::Slide ? "slide"
                                               : "ball")
            << "\" pos=\"" << Vec(j.pos) << "\"";
          if (j.type != Joint::Type::Ball)
            x << " axis=\"" << Vec(j.axis) << "\" ref=\"" << Num(j.ref) << "\"";
          if (j.range)
            x << " range=\"" << Num(j.range->lo) << " " << Num(j.range->hi)
              << "\"";
          if (j.stiffness > 0.0)
            x << " stiffness=\"" << Num(j.stiffness) << "\" springref=\""
              << Num(j.springref) << "\"";
          x << "/>\n";
        }
        geoms(b, in);
        for (int c : children[i])
          body(c, in);
        x << pad << "</body>\n";
      };

  x << "  <worldbody>\n";
  geoms(model.bodies[0], "    ");
  for (int c : children[0])
    body(c, "    ");
  x << "  </worldbody>\n";

  if (!model.excludes.empty()) {
    x << "  <contact>\n";
    for (const Exclude& e : model.excludes)
      x << "    <exclude body1=\"" << Esc(model.bodies[e.body1].name)
        << "\" body2=\"" << Esc(model.bodies[e.body2].name) << "\"/>\n";
    x << "  </contact>\n";
  }

  if (!model.linearTendons.empty() || !model.spatialTendons.empty()) {
    x << "  <tendon>\n";
    for (const LinearTendon& t : model.linearTendons) {
      x << "    <fixed name=\"" << Esc(t.name) << "\">\n";
      for (const auto& [joint, coef] : t.terms)
        x << "      <joint joint=\"" << Esc(joint) << "\" coef=\"" << Num(coef)
          << "\"/>\n";
      x << "    </fixed>\n";
    }
    for (const SpatialTendon& t : model.spatialTendons) {
      x << "    <spatial name=\"" << Esc(t.name) << "\"";
      if (t.stiffness > 0.0)
        x << " stiffness=\"" << Num(t.stiffness) << "\" springlength=\""
          << Num(t.springlength) << "\"";
      if (t.damping > 0.0)
        x << " damping=\"" << Num(t.damping) << "\"";
      if (t.range)
        x << " range=\"" << Num(t.range->lo) << " " << Num(t.range->hi) << "\"";
      x << ">\n      <site site=\"" << Esc(t.site1)
        << "\"/>\n      <site site=\"" << Esc(t.site2)
        << "\"/>\n    </spatial>\n";
    }
    x << "  </tendon>\n";
  }

  if (model.EqualityCount() > 0) {
    x << "  <equality>\n";
    for (const Connect& c : model.connects)
      x << "    <connect body1=\"" << Esc(model.bodies[c.body1].name)
        << "\" body2=\"" << Esc(model.bodies[c.body2].name) << "\" anchor=\""
        << Vec(c.anchor) << "\"/>\n";
    // MuJoCo reads a joint equality about qpos0, which is the pose
    // exported: joint1 - ref1 = ratio (joint2 - ref2).
    for (const Coupling& c : model.couplings)
      x << "    <joint joint1=\"" << Esc(c.joint1) << "\" joint2=\""
        << Esc(c.joint2) << "\" polycoef=\"0 " << Num(c.ratio)
        << " 0 0 0\"/>\n";
    for (const LinearTendon& t : model.linearTendons)
      x << "    <tendon tendon1=\"" << Esc(t.name)
        << "\" polycoef=\"0 0 0 0 0\"/>\n";
    for (const Pin& p : model.pins)
      x << "    <joint name=\"" << Esc(p.name) << "\" joint1=\"" << Esc(p.joint)
        << "\" polycoef=\"" << Num(p.value - p.ref) << " 0 0 0 0\""
        << (p.active ? "" : " active=\"false\"") << "/>\n";
    x << "  </equality>\n";
  }

  if (!model.actuators.empty()) {
    x << "  <actuator>\n";
    for (const Actuator& a : model.actuators) {
      if (a.velocity) {
        x << "    <velocity name=\"" << Esc(a.name) << "\" joint=\""
          << Esc(a.joint) << "\" kv=\"" << Num(a.kv) << "\"/>\n";
      } else {
        x << "    <position name=\"" << Esc(a.name) << "\" joint=\""
          << Esc(a.joint) << "\" kp=\"" << Num(a.kp) << "\" kv=\"" << Num(a.kv)
          << "\"";
        if (a.ctrlrange)
          x << " ctrlrange=\"" << Num(a.ctrlrange->lo) << " "
            << Num(a.ctrlrange->hi) << "\"";
        x << "/>\n";
      }
    }
    x << "  </actuator>\n";
    // Started where it was exported: a position servo's ctrl at its joint's
    // value, so loading the keyframe holds the pose instead of pulling every
    // driven joint to zero.
    x << "  <keyframe>\n    <key name=\"as_exported\" ctrl=\"";
    for (size_t i = 0; i < model.actuators.size(); i++)
      x << (i ? " " : "") << Num(model.actuators[i].ctrl);
    x << "\"/>\n  </keyframe>\n";
  }
  x << "</mujoco>\n";
  return x.str();
}

} // namespace sim
