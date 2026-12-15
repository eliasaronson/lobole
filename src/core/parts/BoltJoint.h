// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <optional>
#include <string>
#include <vector>

// What a bolt carries (docs/parts/README.md#what-a-bolt-carries).
//
// A placed screw has a length and an engagement, which check_fasteners
// judges; whether it HOLDS is a second question, answered here from the
// joint it is in and a load. Nothing in this file is a literal about a
// joint: the strengths are read from the class tables (ISO 898-1, ISO
// 3506-1), the thread from the size, the stiffness from the stack's layers
// and their materials, and every rule says where it comes from. The method
// is the textbook one for a preloaded joint, Shigley's Mechanical
// Engineering Design (10th ed., chapter 8), with the tightening torque of
// VDI 2230 Part 1 and the minimum edge distance of EN 1993-1-8; each row
// names its own.
//
// Pure: the caller (ui/BoltLoads) derives the joint from the assembly and
// the loads from a statement or a study, and hands both over as numbers.
namespace parts {

// ---- Property classes -------------------------------------------------------

// One class at one size: ISO 898-1:2013 Table 3 for 8.8, 10.9, 12.9; ISO
// 3506-1:2009 Table 3 for A2-70 and A4-80 (assets/parts/
// bolt_property_classes.csv).
struct PropertyClass {
  std::string name;        // "8.8"
  std::string standard;    // "ISO 898-1", "ISO 3506-1"
  double proofMPa = 0.0;   // S_p; R_p0.2 where `proofIsYield`
  double yieldMPa = 0.0;   // R_p0.2 (minimum)
  double tensileMPa = 0.0; // R_m (minimum)
  // ISO 3506-1 defines no proof stress: its "proof" is the yield.
  bool proofIsYield = false;
  // The material slug a screw of this class is made of.
  std::string material;
};

// "8.8, 10.9, 12.9, A2-70, A4-80": the classes the table carries.
[[nodiscard]] std::string KnownClasses();
// Whether `name` is one of them, at any size.
[[nodiscard]] bool IsKnownClass(const std::string& name);
// The class at a metric size, or a refusal naming the classes (an unknown
// one), the size range the class's standard covers (a size beyond it), or
// that only metric screws take one.
[[nodiscard]] std::optional<PropertyClass>
ClassFor(const std::string& name, const std::string& size, std::string* error);

// The basic metric thread of a size (ISO 68-1, ISO 724): nominal d, coarse
// pitch, pitch diameter d2 = d - 0.649519 P, minor diameter d3 = d -
// 1.226869 P, and the stress area ISO 898-1 Table 4 gives it (mm^2). A
// size the table does not list is refused naming the ones it does.
struct ThreadGeometry {
  std::string size;
  double d = 0.0;
  double pitch = 0.0;
  double d2 = 0.0;
  double d3 = 0.0;
  double stressArea = 0.0;
};
[[nodiscard]] std::optional<ThreadGeometry>
MetricThread(const std::string& size, std::string* error);
// pi/4 ((d2 + d3)/2)^2 of the basic thread, ISO 898-1 9.1.6.1: what Table 4
// is figured from (the test reads every row against it).
[[nodiscard]] double StressAreaFormula(double d, double pitch);

// ---- Tightening (VDI 2230 Part 1) -------------------------------------------

// M_A = F_M (0.16 P + 0.58 d2 mu_G + mu_K D_Km / 2), N mm: the torque that
// gives preload F_M (N) with thread friction mu_G and under-head friction
// mu_K, D_Km the mean diameter of the head's bearing ring, (d_w + d_h)/2.
[[nodiscard]] double TighteningTorqueNmm(double preloadN,
                                         const ThreadGeometry& thread,
                                         double muThread, double muHead,
                                         double bearingMeanMm);
// The preload a torque gives: the same relation solved for F_M.
[[nodiscard]] double PreloadFromTorque(double torqueNmm,
                                       const ThreadGeometry& thread,
                                       double muThread, double muHead,
                                       double bearingMeanMm);

// ---- Stiffness (Shigley 10th ed., section 8-4 and 8-5) ----------------------

// The bolt in the grip, eq. 8-17: k_b = A_d A_t E / (A_d l_t + A_t l_d),
// A_d the plain shank's area and l_d its length in the grip, A_t the stress
// area and l_t the threaded length in the grip. N/mm.
[[nodiscard]] double BoltStiffness(double d, double stressArea, double youngMPa,
                                   double plainInGrip, double threadInGrip);
// A 30-degree frustum of a member, eq. 8-20: thickness t, its smaller
// diameter D, the bolt's d, modulus E. N/mm.
[[nodiscard]] double FrustumStiffness(double t, double D, double d,
                                      double youngMPa);
// The members a bolt clamps, each a layer of the grip, head side first:
// two frusta from the bearing faces (diameters `headBearing` and
// `farBearing`) meet at mid-grip, every piece of a layer is a frustum of
// its own modulus, and the pieces are springs in series. Zero when a layer
// has no modulus.
struct GripLayer {
  double thickness = 0.0;
  double youngMPa = 0.0;
};
[[nodiscard]] double MemberStiffness(const std::vector<GripLayer>& layers,
                                     double d, double headBearing,
                                     double farBearing);

// ---- Bolt groups (the elastic method) ---------------------------------------

// The load each bolt of a group takes of a force and a moment about the
// group's centroid carried across one interface of normal `normal`: the
// force shared equally (direct, by count), the moment about the normal
// shared as shear in proportion to each bolt's distance from the centroid
// and square to it, and the moment in the plane shared as tension in
// proportion to each bolt's distance from the axis through the centroid.
// `at` are the bolts' points on the interface; returned in their order.
// Bolts on one line carry none of a moment about that line (a pseudo-
// inverse): it is the contact's, not theirs.
[[nodiscard]] std::vector<glm::dvec3>
ShareGroupLoad(const std::vector<glm::dvec3>& at, const glm::dvec3& normal,
               const glm::dvec3& force, const glm::dvec3& momentAboutCentroid);
[[nodiscard]] glm::dvec3 Centroid(const std::vector<glm::dvec3>& at);

// ---- The joint and its rows -------------------------------------------------

// One row of the check: `verdict` pass | fail | unchecked; `value` and
// `limit` with their `unit`, `bound` at_most | at_least (what passing
// means); `rule` names the method; `why` says what an unchecked row lacks
// or what a failing one means. `layer` names a layer's row, `plane` a
// shear plane's (0 = the first interface under the head).
struct BoltRow {
  std::string check;
  std::string verdict;
  std::optional<double> value;
  std::optional<double> limit;
  std::string unit;
  std::string bound;
  std::string rule;
  std::string why;
  std::string layer;
  int plane = -1;
  std::string section; // shear: "thread" | "shank"
};

struct BoltJointInput {
  ThreadGeometry thread;
  // No class: `classWhy` says so, and the rows that need one are
  // unchecked.
  std::optional<PropertyClass> cls;
  std::string classWhy;
  double boltYoungMPa = 0.0;
  // Under the head, mm, and how much of it is plain shank (0: threaded to
  // the head).
  double screwLength = 0.0;
  double plainLength = 0.0;
  // The bearing faces' outer diameters: the head's, and the nut's (0 when
  // the screw threads into the last layer).
  double headBearing = 0.0;
  double nutBearing = 0.0;
  // The hole under the head, mm: D_Km = (headBearing + headHole) / 2.
  double headHole = 0.0;
  struct Layer {
    std::string name;
    double thickness = 0.0; // its material along the axis
    double enter = 0.0;     // where it begins, from the head's face
    double youngMPa = 0.0;  // 0: unknown (`materialWhy`)
    double yieldMPa = 0.0;
    std::string materialWhy;
    bool hardware = false; // a washer: in the grip, not a structural layer
    bool tapped = false;   // the screw threads into it (the last)
    double engaged = 0.0;  // tapped: thread engaged, mm
    // The bore's diameter, and the least distance from the axis to the
    // layer's edge in its plane; unset when not found.
    std::optional<double> bore;
    std::optional<double> edgeDistance;
  };
  std::vector<Layer> layers; // head to tip
  // Tightening, as stated on the occurrence: a preload, or a torque with
  // its friction; or neither, and the class's default.
  std::optional<double> preloadN;
  std::optional<double> torqueNm;
  std::optional<double> friction;
  // The load: P along the axis (positive pulls the layers apart), the shear
  // across each plane between structural layers (in order), and each
  // structural layer's in-plane force for its bearing. `loaded` false: no
  // load rows, only the preload.
  bool loaded = false;
  double axialN = 0.0;
  std::vector<double> planeShearN;
  std::vector<double> layerForceN;
  std::optional<double> slipFriction;
  // Read off a study that carries this screw's preload
  // (docs/simulation/README.md#bolt-preload): the preload it was tightened
  // to, the tension its solve gives (F_b), and the clamp left across its
  // interfaces (F_m, the least of them; unset when none was read, and
  // `clampWhy` says why). The tension, separation, combined and slip rows
  // read these instead of Shigley's joint constant; `axialN` is then the
  // load F_b - F_m the parts pull the screw with.
  struct Solved {
    double preloadN = 0.0;
    double boltN = 0.0;
    std::optional<double> clampN;
    std::string clampWhy;
  };
  std::optional<Solved> solved;
};

struct BoltJointResult {
  std::optional<double> preloadN;
  std::string preloadBasis;
  std::optional<double> torqueNm;
  std::optional<double> proofLoadN;
  std::optional<double> jointConstant; // C = k_b / (k_b + k_m)
  // From a study's preload: (F_b - F_i) / P, the share of the load the
  // solved joint puts on the screw (unset without a load).
  std::optional<double> studyJointConstant;
  double boltStiffness = 0.0;
  double memberStiffness = 0.0;
  double grip = 0.0;
  std::vector<BoltRow> rows;
};

// Every row of one bolt: tension (F_i + C P against the proof load, Shigley
// eq. 8-24), separation ((1 - C) P against F_i, eq. 8-29), and per shear
// plane its shear on the section it meets, the shear and tension combined
// (von Mises against the proof stress) and slip (the clamp times the
// stated interface friction); per structural layer its bearing (force over
// d t against the layer's yield) and edge distance (against EN 1993-1-8
// Table 3.3's 1.2 d0); and a tapped layer's thread stripping against the
// proof load.
[[nodiscard]] BoltJointResult EvaluateBoltJoint(const BoltJointInput& in);

// The rule's words, in one place: what each row cites.
inline constexpr const char* kPreloadDefaultRule =
    "0.75 x proof load, Shigley eq. 8-31 (a reused fastener)";
inline constexpr double kPreloadDefaultFraction = 0.75;
// EN 1993-1-8 Table 3.3: e1, e2 >= 1.2 d0.
inline constexpr double kMinEdgeDistanceRatio = 1.2;
// The distortion-energy shear yield, S_sy = 0.577 S_y (Shigley eq. 5-21).
inline constexpr double kShearYieldRatio = 0.577;

} // namespace parts
