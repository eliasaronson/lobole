// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/UrdfWriter.h"
#include "core/io/MjcfWriter.h" // Num

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <functional>
#include <map>
#include <sstream>

namespace sim {

namespace {

std::string Esc(const std::string& s) {
  std::string out;
  for (char c : s)
    out += c == '"'   ? std::string("&quot;")
           : c == '&' ? std::string("&amp;")
           : c == '<' ? std::string("&lt;")
                      : std::string(1, c);
  return out;
}

std::string Vec(const glm::dvec3& v) {
  return Num(v.x) + " " + Num(v.y) + " " + Num(v.z);
}

// URDF's origin: xyz, and rpy with R = Rz(yaw) Ry(pitch) Rx(roll).
std::string Origin(const glm::dmat4& m) {
  const glm::dmat3 r(m);
  // glm is column-major: r[c][row].
  const double r20 = r[0][2], r21 = r[1][2], r22 = r[2][2];
  const double r10 = r[0][1], r00 = r[0][0];
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  pitch = std::asin(std::clamp(-r20, -1.0, 1.0));
  if (std::abs(r20) < 1.0 - 1e-12) {
    roll = std::atan2(r21, r22);
    yaw = std::atan2(r10, r00);
  } else {
    yaw = std::atan2(-r[1][0], r[1][1]);
  }
  return "<origin xyz=\"" + Vec(glm::dvec3(m[3])) + "\" rpy=\"" + Num(roll) +
         " " + Num(pitch) + " " + Num(yaw) + "\"/>";
}

glm::dmat4 T(const glm::dvec3& v) { return glm::translate(glm::dmat4(1.0), v); }
glm::dmat4 R(const glm::dvec3& axis, double a) {
  return glm::rotate(glm::dmat4(1.0), a, axis);
}

} // namespace

UrdfText WriteUrdf(const Model& model, const std::vector<MeshFile>& meshes,
                   const std::string& robotName, const std::string& meshDir) {
  UrdfText out;
  const auto held = [&](const char* kind, const Ref& r, std::string why) {
    out.notHeld.push_back({kind, r, std::move(why)});
  };
  std::ostringstream x;
  x << "<?xml version=\"1.0\"?>\n";
  x << "<robot name=\"" << Esc(robotName) << "\">\n";
  x << "  <!-- Written by Loboele: SI units, Z up. Each link's frame is its "
       "joint's at mate value 0, so a joint's coordinate is its mate's "
       "value. -->\n";
  // MuJoCo's URDF reader: keep the mesh paths as written and the visuals.
  x << "  <mujoco>\n    <compiler strippath=\"false\" "
       "discardvisual=\"false\" balanceinertia=\"true\"/>\n  </mujoco>\n";

  // Which joint mimics which: joint1 = ratio * joint2 + offset, the offset
  // read off the pose exported (URDF has no ref).
  std::map<std::string, const Joint*> jointByName;
  for (const Body& b : model.bodies)
    for (const Joint& j : b.joints)
      jointByName[j.name] = &j;
  struct Mimic {
    std::string joint;
    double multiplier = 1.0, offset = 0.0;
  };
  std::map<std::string, Mimic> mimics;
  for (const Coupling& c : model.couplings) {
    const Joint* j1 = jointByName.at(c.joint1);
    const Joint* j2 = jointByName.at(c.joint2);
    if (mimics.contains(c.joint1)) {
      held("relation", c.relation,
           "URDF: a joint mimics one other joint, and " + c.joint1 +
               " already mimics " + mimics[c.joint1].joint);
      continue;
    }
    mimics[c.joint1] = {c.joint2, c.ratio, j1->ref - c.ratio * j2->ref};
  }

  const auto geoms = [&](const Body& b, const glm::dmat4& tl,
                         const std::string& pad) {
    for (const Geom& g : b.geoms) {
      const glm::dmat4 at = tl * T(g.pos) * glm::mat4_cast(g.quat);
      const std::string file = meshDir + "/" + meshes[g.mesh].file;
      x << pad << "<visual>\n"
        << pad << "  " << Origin(at) << "\n"
        << pad << "  <geometry><mesh filename=\"" << Esc(file)
        << "\"/></geometry>\n"
        << pad << "  <material name=\"\"><color rgba=\"" << Num(g.rgba.r) << " "
        << Num(g.rgba.g) << " " << Num(g.rgba.b) << " " << Num(g.rgba.a)
        << "\"/></material>\n"
        << pad << "</visual>\n";
      if (g.collide)
        x << pad << "<collision>\n"
          << pad << "  " << Origin(at) << "\n"
          << pad << "  <geometry><mesh filename=\"" << Esc(file)
          << "\"/></geometry>\n"
          << pad << "</collision>\n";
    }
  };
  const auto inertial = [&](double mass, const glm::dmat4& at,
                            const glm::dmat3& I) {
    x << "    <inertial>\n      " << Origin(at) << "\n      <mass value=\""
      << Num(mass) << "\"/>\n      <inertia ixx=\"" << Num(I[0][0])
      << "\" ixy=\"" << Num(I[1][0]) << "\" ixz=\"" << Num(I[2][0])
      << "\" iyy=\"" << Num(I[1][1]) << "\" iyz=\"" << Num(I[2][1])
      << "\" izz=\"" << Num(I[2][2]) << "\"/>\n    </inertial>\n";
  };
  // A link between two joints of one body: as near massless as a reader
  // takes (MuJoCo refuses a moving body with none).
  const auto between = [&](const std::string& name) {
    x << "  <link name=\"" << Esc(name) << "\">\n";
    inertial(1e-6, glm::dmat4(1.0), glm::dmat3(1e-9));
    x << "  </link>\n";
    out.links++;
  };

  std::vector<std::vector<int>> children(model.bodies.size());
  for (size_t i = 1; i < model.bodies.size(); i++)
    if (model.bodies[i].parent >= 0)
      children[model.bodies[i].parent].push_back(static_cast<int>(i));
  // Each body's frame in its last link's: what its children are placed
  // from and its geometry is written in.
  std::vector<glm::dmat4> tail(model.bodies.size(), glm::dmat4(1.0));
  const std::string base = "base";
  x << "  <link name=\"" << base << "\">\n";
  geoms(model.bodies[0], glm::dmat4(1.0), "    ");
  x << "  </link>\n";
  out.links++;

  bool unrangedSlide = false, anyLimit = false;
  std::function<void(int)> visit = [&](int i) {
    const Body& b = model.bodies[i];
    const Body& p = model.bodies[b.parent];
    glm::dmat4 m = tail[b.parent] * T(b.world - p.world);
    std::string prev = b.parent == 0 ? base : p.name;
    // The joints in order, a ball as three revolutes about its body's axes.
    struct Step {
      const Joint* joint;
      std::string name;
      std::string type;
      glm::dvec3 axis;
      double ref;
    };
    std::vector<Step> steps;
    for (const Joint& j : b.joints) {
      switch (j.type) {
      case Joint::Type::Hinge:
        steps.push_back(
            {&j, j.name, j.range ? "revolute" : "continuous", j.axis, j.ref});
        break;
      case Joint::Type::Slide:
        steps.push_back({&j, j.name, "prismatic", j.axis, j.ref});
        break;
      case Joint::Type::Ball:
        steps.push_back({&j, j.name + "_x", "continuous", {1, 0, 0}, 0.0});
        steps.push_back({&j, j.name + "_y", "continuous", {0, 1, 0}, 0.0});
        steps.push_back({&j, j.name + "_z", "continuous", {0, 0, 1}, 0.0});
        held("mate", j.mate,
             "URDF has no ball joint: written as three revolutes about the "
             "body's X, Y and Z through its centre, zero where it was "
             "exported" +
                 std::string(j.range ? "; its cone is not held" : ""));
        break;
      case Joint::Type::Free:
        steps.push_back({&j, j.name, "floating", {0, 0, 1}, 0.0});
        break;
      }
    }
    if (steps.empty())
      steps.push_back({nullptr, b.name + "_fixed", "fixed", {0, 0, 1}, 0.0});
    for (size_t k = 0; k < steps.size(); k++) {
      const Step& s = steps[k];
      const bool last = k + 1 == steps.size();
      const std::string child = last ? b.name : b.name + "__" + s.name;
      const bool hinge = s.type == "revolute" || s.type == "continuous";
      const glm::dvec3 anchor = s.joint ? s.joint->pos : glm::dvec3(0.0);
      // The ball's three share one centre: the first moves there, the last
      // moves back.
      const bool ballFirst =
          s.joint && s.joint->type == Joint::Type::Ball && s.axis.x == 1.0;
      const bool ballLast =
          s.joint && s.joint->type == Joint::Type::Ball && s.axis.z == 1.0;
      const bool ball = s.joint && s.joint->type == Joint::Type::Ball;
      glm::dmat4 origin = m;
      if (hinge && (!ball || ballFirst))
        origin = m * T(anchor);
      x << "  <joint name=\"" << Esc(s.name) << "\" type=\"" << s.type
        << "\">\n    <parent link=\"" << Esc(prev) << "\"/>\n    <child link=\""
        << Esc(child) << "\"/>\n    " << Origin(origin) << "\n";
      if (s.type != "fixed" && s.type != "floating")
        x << "    <axis xyz=\"" << Vec(s.axis) << "\"/>\n";
      if (s.type == "revolute" || s.type == "prismatic") {
        anyLimit = true;
        double lo = -1000.0, hi = 1000.0;
        if (s.joint->range) {
          lo = s.joint->range->lo;
          hi = s.joint->range->hi;
        } else {
          unrangedSlide = true;
        }
        x << "    <limit lower=\"" << Num(lo) << "\" upper=\"" << Num(hi)
          << "\" effort=\"0\" velocity=\"0\"/>\n";
      }
      if (s.joint && s.joint->stiffness > 0.0)
        held("joint", s.joint->mate,
             "URDF has no joint spring: the torsion spring on " + s.name +
                 " is not held");
      if (const auto it = mimics.find(s.name); it != mimics.end())
        x << "    <mimic joint=\"" << Esc(it->second.joint)
          << "\" multiplier=\"" << Num(it->second.multiplier) << "\" offset=\""
          << Num(it->second.offset) << "\"/>\n";
      x << "  </joint>\n";
      out.joints++;
      // What the next frame is in this link's: undo the value it was
      // exported at (URDF's zero is the mate's zero).
      if (hinge && !ball)
        m = R(s.axis, -s.ref) * T(-anchor);
      else if (s.type == "prismatic")
        m = T(-s.axis * s.ref);
      else if (ball)
        m = ballLast ? T(-anchor) : glm::dmat4(1.0);
      else if (s.type == "floating")
        m = glm::dmat4(1.0);
      // "fixed": m stands
      if (!last)
        between(child);
      prev = child;
    }
    tail[i] = m;
    x << "  <link name=\"" << Esc(b.name) << "\">\n";
    inertial(b.mass, m * T(b.com), b.inertia);
    geoms(b, m, "    ");
    x << "  </link>\n";
    out.links++;
    for (int c : children[i])
      visit(c);
  };
  for (int c : children[0])
    visit(c);
  x << "</robot>\n";
  out.xml = x.str();

  if (anyLimit)
    held("urdf", {},
         "URDF asks every revolute and prismatic joint for an effort and a "
         "velocity limit, which the assembly does not state: written as 0");
  if (unrangedSlide)
    held("urdf", {},
         "URDF asks a prismatic joint for its limits: an unranged slide is "
         "written from -1000 m to 1000 m");
  for (const Ref& r : model.loopClosures)
    held("mate", r, "not held: URDF is a tree, and this mate closes a loop");
  for (const SpatialTendon& t : model.spatialTendons)
    held("spring", t.spring, "not held: URDF has no springs or dampers");
  for (const LinearTendon& t : model.linearTendons)
    held("relation", t.relation,
         "not held: URDF's mimic couples two joints, and this relation "
         "couples more");
  for (const Pin& p : model.pins)
    held(p.ownerKind.c_str(), p.owner,
         "not held: URDF has no equality to hold " + p.joint + " at a value");
  for (const Actuator& a : model.actuators)
    held("motion_study", a.study,
         "not held: URDF has no actuators (a ROS transmission is the "
         "reader's)");
  if (!model.excludes.empty())
    held("urdf", {},
         "URDF has no contact exclusions: mated neighbours are left to the "
         "reader's adjacency filter");
  return out;
}

} // namespace sim
