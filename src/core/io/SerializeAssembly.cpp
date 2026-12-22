// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h"

#include "cad/CADMaterials.h"
#include "core/InputHash.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Opening.h"
#include "core/PatternMate.h" // IsPatternMate
#include "core/RouteSolve.h"
#include "core/Spring.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <climits>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>

using nlohmann::json;

namespace DocumentIO {

json OccurrenceToJson(const Occurrence& o) {
  json j;
  j["type"] = "Occurrence";
  j["id"] = o.id;
  j["name"] = o.name;
  j["part_id"] = o.partId;
  // v55: what part_id points at. Absent in v54 and older ⇒ "part", which is
  // what every existing file means.
  j["ref_kind"] = o.refKind == OccurrenceRef::Assembly ? "assembly" : "part";
  j["part_version"] = o.partVersion ? json(*o.partVersion) : json(nullptr);
  j["transform"] = {{"position", Vec3ToJson(o.position)},
                    {"orientation", QuatToJson(o.orientation)}};
  // v220: a coordinate bound to an expression (an occurrence nothing else
  // places), written only when one is.
  WriteExprTexts(j["transform"], "position",
                 {o.positionExpr.begin(), o.positionExpr.end()});
  // v246: the opposite hand (docs/assemblies/README.md#mirrored-occurrences),
  // written only when it is, so every other assembly is byte-identical.
  if (o.mirror)
    j["transform"]["mirror"] = true;
  j["visible"] = o.visible;
  j["fixed"] = o.fixed;
  // v256: out of the bill of materials
  // (docs/assemblies/README.md#not-in-the-bom), written only when it is.
  if (!o.inBom)
    j["in_bom"] = false;
  // v281: how a screw is tightened
  // (docs/parts/README.md#what-a-bolt-carries), written only when stated.
  if (o.tightening.IsSet()) {
    json t = json::object();
    if (o.tightening.preloadN)
      t["preload_n"] = *o.tightening.preloadN;
    if (o.tightening.torqueNm)
      t["torque_n_m"] = *o.tightening.torqueNm;
    if (o.tightening.friction)
      t["friction"] = *o.tightening.friction;
    j["tightening"] = std::move(t);
  }
  // What it rides on (v72). Omitted when free, so every existing assembly
  // serializes byte-identically.
  if (o.attachedTo != 0) {
    j["attached_to"] = o.attachedTo;
    j["attach_offset"] = {o.attachOffset.x, o.attachOffset.y, o.attachOffset.z};
    j["attach_rotation"] = {o.attachRotation.x, o.attachRotation.y,
                            o.attachRotation.z, o.attachRotation.w};
    // v157: the faces it is seated on, by name; the offset is then in the
    // seat's frame (docs/parts/README.md#attached-and-mated). Omitted when
    // it rides the part's own frame, so a v72..v156 rider re-saves
    // unchanged.
    if (o.attachSeat.IsSet()) {
      json seat{{"face",
                 {{"feature_id", o.attachSeat.face.featureId},
                  {"element", o.attachSeat.face.name}}},
                {"axis",
                 {{"feature_id", o.attachSeat.axis.featureId},
                  {"element", o.attachSeat.axis.name}}}};
      if (!o.attachSeat.innerPath.empty())
        seat["inner_path"] = o.attachSeat.innerPath;
      j["attach_seat"] = std::move(seat);
    } else if (!o.attachSeat.innerPath.empty()) {
      // v292: no seat, but the part inside a sub-assembly it rides on; the
      // offset is then in that part's frame, so it follows the part when a
      // flexible placement moves it (docs/parts/README.md#attached-and-mated).
      j["attach_inner_path"] = o.attachSeat.innerPath;
    }
  }
  // v56: which configuration of the reference this placement uses; 0 (and
  // absent, in every older file) = that document's active one.
  j["configuration_id"] = o.configurationId;
  // v135: the material this placement is made of; absent = the part's own.
  if (!o.material.empty())
    j["material"] = o.material;
  // v129: a flexible placement and the poses it keeps for its sub-assembly.
  // Omitted when rigid, so every earlier assembly serializes unchanged.
  if (o.flexible) {
    j["flexible"] = true;
    json poses = json::array();
    for (const InnerPose& p : o.innerPoses)
      poses.push_back({{"occurrence", p.occurrence},
                       {"position", Vec3ToJson(p.position)},
                       {"orientation", QuatToJson(p.orientation)}});
    j["inner_poses"] = std::move(poses);
    json dofs = json::array();
    for (const InnerMateDof& d : o.innerMateDofs) {
      json dj{{"mate", d.mate}};
      WriteExprRadians(dj, "rotation", d.rotation);
      WriteExpr(dj, "offset", d.offset);
      if (d.dx != 0.0 || d.dy != 0.0) {
        dj["dx"] = d.dx;
        dj["dy"] = d.dy;
      }
      if (d.ballRotation != glm::dquat(1.0, 0.0, 0.0, 0.0))
        dj["ball_rotation"] = QuatToJson(d.ballRotation);
      dofs.push_back(std::move(dj));
    }
    j["inner_mate_dofs"] = std::move(dofs);
  }
  return j;
}

BoltTightening TighteningFromJson(const json& t, const std::string& who) {
  if (!t.is_object())
    throw std::runtime_error(who +
                             ": tightening is {preload_n?, torque_n_m?, "
                             "friction?}, not " +
                             t.dump());
  readctx::RefuseUnknownKeys(t, {"preload_n", "torque_n_m", "friction"},
                             "tightening");
  BoltTightening out;
  const auto positive = [&](const char* key) -> std::optional<double> {
    if (!t.contains(key))
      return std::nullopt;
    const json& v = t.at(key);
    if (!v.is_number() || !(v.get<double>() > 0.0))
      throw std::runtime_error(who + ": tightening " + key +
                               " is a number over 0, not " + v.dump());
    return v.get<double>();
  };
  out.preloadN = positive("preload_n");
  out.torqueNm = positive("torque_n_m");
  out.friction = positive("friction");
  if (out.preloadN && out.torqueNm)
    throw std::runtime_error(who + ": tightening states a preload_n or a "
                                   "torque_n_m, not both -- one is what the "
                                   "other gives");
  if (out.torqueNm && !out.friction)
    throw std::runtime_error(who + ": tightening torque_n_m needs its "
                                   "friction -- the preload a torque gives "
                                   "is set by it");
  if (out.friction && *out.friction >= 1.0)
    throw std::runtime_error(who +
                             ": tightening friction is a coefficient "
                             "under 1 (0.08 to 0.2 for a steel "
                             "thread), not " +
                             std::to_string(*out.friction));
  if (!out.IsSet())
    throw std::runtime_error(who + ": tightening states nothing; leave it "
                                   "out");
  return out;
}

Occurrence OccurrenceFromJson(const json& j) {
  readctx::RequireTag(j, "Occurrence", "occurrence");
  readctx::RefuseUnknownKeys(j,
                             {"type",
                              "id",
                              "name",
                              "part_id",
                              "ref_kind",
                              "part_version",
                              "transform",
                              "visible",
                              "fixed",
                              "in_bom",
                              "tightening",
                              "attached_to",
                              "attach_offset",
                              "attach_rotation",
                              "attach_seat",
                              "configuration_id",
                              "material",
                              "flexible",
                              "inner_poses",
                              "inner_mate_dofs",
                              "attach_inner_path"},
                             "occurrence");
  Occurrence o;
  o.id = j.at("id").get<uint64_t>();
  o.name = j.value("name", std::string{});
  o.partId = j.at("part_id").get<uint64_t>();
  o.refKind = j.value("ref_kind", std::string("part")) == "assembly"
                  ? OccurrenceRef::Assembly
                  : OccurrenceRef::Part;
  o.configurationId = j.value("configuration_id", uint64_t{0});
  o.material = j.value("material", std::string{});
  CADMaterials::MaterialType unusedType;
  if (!CADMaterials::MaterialLibrary::TryMaterialTypeFromString(o.material,
                                                                unusedType))
    throw std::runtime_error(
        "occurrence '" + o.name + "': unknown material '" + o.material +
        "' (known: " + CADMaterials::MaterialLibrary::SlugList() + ")");
  if (j.contains("part_version") && !j.at("part_version").is_null())
    o.partVersion = j.at("part_version").get<std::string>();
  // Both halves of the transform are optional: a caller placing a part by
  // position alone should not have to spell out an identity quaternion, and
  // omitting it used to surface as a raw "[json.exception.out_of_range.403]
  // key 'orientation' not found" (found by the scale round, writing exactly
  // that call).
  const json& t = j.at("transform");
  readctx::RefuseUnknownKeys(
      t, {"position", "position_expr", "orientation", "mirror"},
      "occurrence transform");
  if (t.contains("position"))
    o.position = Vec3FromJson(t.at("position"));
  {
    const std::vector<std::string> texts = ReadExprTexts(t, "position", 3);
    std::copy(texts.begin(), texts.end(), o.positionExpr.begin());
  }
  if (t.contains("orientation"))
    o.orientation = QuatFromJson(t.at("orientation"));
  if (t.contains("mirror")) { // v246
    if (!t.at("mirror").is_boolean())
      throw std::runtime_error("occurrence '" + o.name +
                               "': transform.mirror must be true or false");
    // On a sub-assembly since v253: its every part the other hand, its
    // standard parts their own
    // (docs/assemblies/README.md#mirrored-sub-assemblies); an older build
    // refuses it.
    o.mirror = t.at("mirror").get<bool>();
  }
  o.visible = j.value("visible", true);
  o.fixed = j.value("fixed", false);
  if (j.contains("in_bom")) { // v256
    if (!j.at("in_bom").is_boolean())
      throw std::runtime_error("occurrence '" + o.name +
                               "': in_bom must be true or false");
    o.inBom = j.at("in_bom").get<bool>();
  }
  if (j.contains("tightening")) // v281
    o.tightening =
        TighteningFromJson(j.at("tightening"), "occurrence '" + o.name + "'");
  o.attachedTo = j.value("attached_to", uint64_t{0}); // v72
  // Written only beside what it rides on: without it, a save would drop
  // them and the rider would come loose with no word.
  if (o.attachedTo == 0)
    for (const char* key : {"attach_offset", "attach_rotation", "attach_seat",
                            "attach_inner_path"})
      if (j.contains(key))
        throw std::runtime_error(std::string("occurrence: ") + key +
                                 " without attached_to (what it rides on)");
  if (const auto it = j.find("attach_offset");
      HasArrayOf(j, "attach_offset", 3)) {
    o.attachOffset = glm::dvec3((*it)[0].get<double>(), (*it)[1].get<double>(),
                                (*it)[2].get<double>());
  }
  if (const auto it = j.find("attach_rotation");
      HasArrayOf(j, "attach_rotation", 4)) {
    o.attachRotation =
        glm::dquat((*it)[3].get<double>(), (*it)[0].get<double>(),
                   (*it)[1].get<double>(), (*it)[2].get<double>());
  }
  if (const auto it = j.find("attach_seat"); it != j.end()) { // v157
    readctx::RefuseUnknownKeys(*it, {"face", "axis", "inner_path"},
                               "occurrence attach_seat");
    // Both faces or nothing: a seat named by its face alone has no axis, and
    // reading it as "no seat" would quietly put the offset in the PART's
    // frame — the rider would load somewhere else and look placed.
    const auto ref = [&](const char* key) {
      const auto f = it->find(key);
      if (f == it->end() || !f->is_object() ||
          f->value("feature_id", uint64_t{0}) == 0 ||
          f->value("element", std::string{}).empty())
        throw std::runtime_error(
            "occurrence '" + o.name + "': attach_seat needs `" + key +
            "` as {feature_id, element}; it has " + it->dump());
      readctx::RefuseUnknownKeys(*f, {"feature_id", "element"},
                                 "occurrence attach_seat face");
      return ElementRef{f->at("feature_id").get<uint64_t>(),
                        f->at("element").get<std::string>()};
    };
    if (o.attachedTo == 0)
      throw std::runtime_error("occurrence '" + o.name +
                               "': attach_seat without attached_to — a seat "
                               "is on the part it rides on");
    o.attachSeat.face = ref("face");
    o.attachSeat.axis = ref("axis");
    if (it->contains("inner_path"))
      o.attachSeat.innerPath =
          it->at("inner_path").get<std::vector<uint64_t>>();
  }
  if (const auto it = j.find("attach_inner_path"); it != j.end()) { // v292
    if (j.contains("attach_seat"))
      throw std::runtime_error("occurrence '" + o.name +
                               "': attach_inner_path beside attach_seat -- a "
                               "seat names its own inner_path");
    if (!it->is_array() || it->empty())
      throw std::runtime_error("occurrence '" + o.name +
                               "': attach_inner_path is a list of occurrence "
                               "ids into the sub-assembly it rides on, not " +
                               it->dump());
    for (const json& v : *it)
      if (!v.is_number_unsigned())
        throw std::runtime_error("occurrence '" + o.name +
                                 "': attach_inner_path lists occurrence ids, "
                                 "not " +
                                 v.dump());
    o.attachSeat.innerPath = it->get<std::vector<uint64_t>>();
  }
  o.flexible = j.value("flexible", false); // v129
  for (const json& pj : j.value("inner_poses", json::array())) {
    readctx::RefuseUnknownKeys(pj, {"occurrence", "position", "orientation"},
                               "occurrence inner pose");
    InnerPose p;
    p.occurrence = pj.at("occurrence").get<uint64_t>();
    p.position = Vec3FromJson(pj.at("position"));
    p.orientation = QuatFromJson(pj.at("orientation"));
    o.innerPoses.push_back(p);
  }
  for (const json& dj : j.value("inner_mate_dofs", json::array())) {
    readctx::RefuseUnknownKeys(dj,
                               {"mate", "rotation", "rotation_expr", "offset",
                                "offset_expr", "dx", "dy", "ball_rotation"},
                               "occurrence inner mate dof");
    InnerMateDof d;
    d.mate = dj.at("mate").get<uint64_t>();
    ReadExprRadians(dj, "rotation", d.rotation);
    ReadExpr(dj, "offset", d.offset);
    d.dx = dj.value("dx", 0.0);
    d.dy = dj.value("dy", 0.0);
    if (dj.contains("ball_rotation"))
      d.ballRotation = QuatFromJson(dj.at("ball_rotation"));
    o.innerMateDofs.push_back(d);
  }
  if (!o.flexible && (!o.innerPoses.empty() || !o.innerMateDofs.empty()))
    throw std::runtime_error("occurrence " + std::to_string(o.id) +
                             " carries inner_poses or inner_mate_dofs but is "
                             "not flexible — only a flexible placement moves "
                             "its sub-assembly");
  return o;
}

// ---- Mates (A3) -----------------------------------------------------------

namespace {

// The mate types, in one place: the string, and what the enum is. Both the
// parser's refusal and `describe` read this, so a seventh type cannot be
// added and left undocumented.
constexpr std::pair<const char*, MateType> kMateTypes[] = {
    {"fastened", MateType::Fastened}, {"revolute", MateType::Revolute},
    {"slider", MateType::Slider},     {"cylindrical", MateType::Cylindrical},
    {"planar", MateType::Planar},     {"ball", MateType::Ball}};

constexpr std::pair<const char*, RelationKind> kRelationKinds[] = {
    {"gear", RelationKind::Gear},
    {"rack", RelationKind::Rack},
    {"screw", RelationKind::Screw},
    {"linear", RelationKind::Linear},
    {"chain", RelationKind::Chain},
    {"cam", RelationKind::Cam},
    {"freewheel", RelationKind::Freewheel},
    {"click", RelationKind::Click},
    {"worm", RelationKind::Worm},
    {"linear_n", RelationKind::LinearN},
    {"epicyclic", RelationKind::Epicyclic},
    {"planet", RelationKind::Planet},
    {"intermittent", RelationKind::Intermittent},
    {"contact", RelationKind::Contact},
    {"sum", RelationKind::Sum},
    {"table_2d", RelationKind::Table2D}};

template <typename T, size_t N>
std::string NameList(const std::pair<const char*, T> (&table)[N]) {
  std::string out;
  for (size_t i = 0; i < N; ++i)
    out += (i ? ", " : "") + std::string(table[i].first);
  return out;
}

const char* MateTypeToString(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "fastened";
}

MateType MateTypeFromString(const std::string& s) {
  if (s == "fastened")
    return MateType::Fastened;
  if (s == "revolute")
    return MateType::Revolute;
  if (s == "slider")
    return MateType::Slider;
  if (s == "cylindrical")
    return MateType::Cylindrical;
  if (s == "planar")
    return MateType::Planar;
  if (s == "ball")
    return MateType::Ball;
  // Anything else used to fall through to Fastened, which made a typo the
  // most expensive kind of mistake: add_mate(type: "revolut") was ACCEPTED
  // and produced a RIGID joint. The assembly then solved perfectly well with
  // the wrong degrees of freedom, so nothing looked wrong until someone tried
  // to rotate it. Same on load, where a hand-edited or merged file silently
  // demoted every unrecognised mate to fastened.
  throw std::runtime_error("unknown mate type '" + s +
                           "' (expected one of: " + NameList(kMateTypes) +
                           "). To COUPLE two mates' degrees of freedom -- "
                           "gears, a rack and pinion, a screw -- the thing to "
                           "add is a RELATION, not a mate: see add_relation");
}

// An imported element's print (v201), in the shape a sketch's projection
// writes it (v195): written only while it is the print of the element named
// beside it -- one taken for another name is stale, and the reader refuses
// one that disagrees.
void PutPrint(json& ref, const std::optional<sketch::ElementPrint>& print,
              bool face) {
  if (!print || print->element != ref.value("element", std::string{}))
    return;
  ref["fingerprint"] = {
      {"element", print->element},
      {"shape", print->shape},
      {face ? "area_mm2" : "length_mm", print->size},
      {"centroid_mm",
       {print->centroid.x, print->centroid.y, print->centroid.z}}};
}

std::optional<sketch::ElementPrint> GetPrint(const json& ref, bool face,
                                             const char* what) {
  if (!ref.contains("fingerprint"))
    return std::nullopt;
  const json& p = ref.at("fingerprint");
  const char* sizeKey = face ? "area_mm2" : "length_mm";
  readctx::RefuseUnknownKeys(p, {"element", "shape", sizeKey, "centroid_mm"},
                             std::string(what) + " fingerprint");
  sketch::ElementPrint out;
  out.element = p.at("element").get<std::string>();
  if (out.element != ref.value("element", std::string{}))
    throw std::runtime_error(std::string(what) + " fingerprint is of '" +
                             out.element + "', not of the element it names");
  out.shape = p.at("shape").get<std::string>();
  out.size = p.at(sizeKey).get<double>();
  const json& c = p.at("centroid_mm");
  if (!c.is_array() || c.size() != 3)
    throw std::runtime_error(std::string(what) +
                             " fingerprint's centroid_mm is [x, y, z]");
  out.centroid = {c[0].get<double>(), c[1].get<double>(), c[2].get<double>()};
  if (!std::isfinite(out.size) || !std::isfinite(out.centroid.x) ||
      !std::isfinite(out.centroid.y) || !std::isfinite(out.centroid.z))
    throw std::runtime_error(std::string(what) +
                             " fingerprint holds a number that is not finite");
  return out;
}

json ConnectorToJson(const Connector& c) {
  json j;
  j["occurrence"] = c.occurrenceId;
  // v57: the chain into a sub-assembly, omitted in the ordinary case so
  // every existing mate serializes byte-identically.
  if (!c.innerPath.empty())
    j["inner_path"] = c.innerPath;
  if (c.anchor.patternId != 0) { // v273: a hole pattern of the part
    j["anchor"] = {{"pattern", c.anchor.patternId}};
  } else if (c.anchor.frameId != 0) { // v86: a named Frame of the part
    j["anchor"] = {{"frame", c.anchor.frameId}};
  } else if (c.anchor.origin) {
    j["anchor"] = {{"origin", true}};
  } else {
    json anchor = {{"face",
                    {{"feature_id", c.anchor.face.featureId},
                     {"element", c.anchor.face.name}}}};
    if (c.anchor.snapEdge.IsSet()) // inference snap (v26); omit when unset
      anchor["snap_edge"] = {{"feature_id", c.anchor.snapEdge.featureId},
                             {"element", c.anchor.snapEdge.name}};
    // The second edge of a CORNER snap (v65). Only ever set alongside the
    // first, and omitted otherwise so nothing else re-saves differently.
    if (c.anchor.snapEdge2.IsSet())
      anchor["snap_edge2"] = {{"feature_id", c.anchor.snapEdge2.featureId},
                              {"element", c.anchor.snapEdge2.name}};
    PutPrint(anchor["face"], c.anchor.facePrint, true); // v201
    if (anchor.contains("snap_edge"))
      PutPrint(anchor["snap_edge"], c.anchor.snapPrint, false);
    if (anchor.contains("snap_edge2"))
      PutPrint(anchor["snap_edge2"], c.anchor.snap2Print, false);
    j["anchor"] = std::move(anchor);
  }
  return j;
}

Connector ConnectorFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j, {"occurrence", "inner_path", "anchor"},
                             "mate connector");
  Connector c;
  c.occurrenceId = j.at("occurrence").get<uint64_t>();
  if (j.contains("inner_path"))
    c.innerPath = j.at("inner_path").get<std::vector<uint64_t>>();
  const json& a = j.at("anchor");
  readctx::RefuseUnknownKeys(
      a, {"frame", "pattern", "origin", "face", "snap_edge", "snap_edge2"},
      "mate anchor");
  // An anchor is ONE of a frame, a pattern, the origin or a face (with its
  // snaps): the others beside it would be read past and dropped on save.
  if ((a.contains("pattern") &&
       (a.contains("frame") || a.contains("origin") || a.contains("face"))) ||
      (a.contains("frame") && (a.contains("origin") || a.contains("face"))) ||
      (a.contains("origin") && a.contains("face")) ||
      (!a.contains("face") &&
       (a.contains("snap_edge") || a.contains("snap_edge2"))))
    throw std::runtime_error("mate anchor " + a.dump().substr(0, 120) +
                             ": a frame, a pattern, the origin, or a face "
                             "with its snaps -- one of them");
  if (a.contains("pattern")) { // v273
    c.anchor.patternId = a.at("pattern").get<uint64_t>();
    if (c.anchor.patternId == 0)
      throw std::runtime_error("mate anchor pattern is a hole pattern's "
                               "feature id, not 0");
  } else if (a.contains("frame")) { // v86
    c.anchor.frameId = a.at("frame").get<uint64_t>();
  } else if (a.value("origin", false)) {
    c.anchor.origin = true;
  } else if (a.contains("face")) {
    const json& f = a.at("face");
    readctx::RefuseUnknownKeys(f, {"feature_id", "element", "fingerprint"},
                               "mate anchor face");
    c.anchor.face = ElementRef{f.value("feature_id", uint64_t{0}),
                               f.value("element", std::string{})};
    c.anchor.facePrint = GetPrint(f, true, "mate anchor face");
    if (a.contains("snap_edge")) {
      const json& s = a.at("snap_edge");
      readctx::RefuseUnknownKeys(s, {"feature_id", "element", "fingerprint"},
                                 "mate anchor snap_edge");
      c.anchor.snapEdge = ElementRef{s.value("feature_id", uint64_t{0}),
                                     s.value("element", std::string{})};
      c.anchor.snapPrint = GetPrint(s, false, "mate anchor snap_edge");
      RequireSetOrEmpty(c.anchor.snapEdge, "mate anchor snap_edge");
    }
    if (a.contains("snap_edge2")) {
      const json& s2 = a.at("snap_edge2");
      readctx::RefuseUnknownKeys(s2, {"feature_id", "element", "fingerprint"},
                                 "mate anchor snap_edge2");
      c.anchor.snapEdge2 = ElementRef{s2.value("feature_id", uint64_t{0}),
                                      s2.value("element", std::string{})};
      c.anchor.snap2Print = GetPrint(s2, false, "mate anchor snap_edge2");
      RequireSetOrEmpty(c.anchor.snapEdge2, "mate anchor snap_edge2");
    }
  }
  return c;
}

} // namespace

Connector ParseConnector(const json& j) { return ConnectorFromJson(j); }
json ConnectorJson(const Connector& c) { return ConnectorToJson(c); }

MateType MateTypeNamed(const std::string& s) { return MateTypeFromString(s); }

// What a joint mate's sides and type must be, read or made: a face on each
// side (a joint joins material), and a weld, a braze or a bond does not
// move.
void CheckJointMate(const Mate& m) {
  if (!m.joint)
    return;
  for (const Connector* c : {&m.a, &m.b})
    if (c->anchor.origin || c->anchor.frameId != 0 ||
        c->anchor.patternId != 0 || !c->anchor.face.IsSet())
      throw std::runtime_error(
          "joint mate " + std::to_string(m.id) +
          ": each side names a FACE (a joint joins material), not an origin, "
          "a frame or a pattern");
  if (m.type != MateType::Fastened &&
      (m.joint->kind == JointKind::Weld || m.joint->kind == JointKind::Braze ||
       m.joint->kind == JointKind::Bond))
    throw std::runtime_error(
        std::string("a ") + JointKindToString(m.joint->kind) +
        " does not move: its mate is fastened (a press fit or a clip may "
        "turn or slide)");
}

json MateToJson(const Mate& m) {
  json j;
  j["type"] = "Mate";
  j["id"] = m.id;
  j["name"] = m.name;
  j["mate_type"] = MateTypeToString(m.type);
  j["a"] = ConnectorToJson(m.a);
  j["b"] = ConnectorToJson(m.b);
  j["flipped"] = m.flipped;
  // Radians, as the file has always held them; an expression beside each
  // (v220), the rotation's in degrees.
  WriteExprRadians(j, "rotation", m.rotation);
  WriteExpr(j, "offset", m.offset);
  // Additive DOF for the wider mate set (v25); omit when zero/identity so
  // fastened/revolute/slider files stay byte-identical to v24.
  if (m.dx != 0.0 || m.dx.Bound())
    WriteExpr(j, "dx", m.dx);
  if (m.dy != 0.0 || m.dy.Bound())
    WriteExpr(j, "dy", m.dy);
  if (m.ballRotation != glm::dquat(1.0, 0.0, 0.0, 0.0))
    j["ball_rotation"] = QuatToJson(m.ballRotation);
  // Limits (v218, docs/assemblies/README.md#mate-limits), in the units of
  // the values they bound: radians and mm. Omitted when there are none, so
  // a file without them is byte-identical to before.
  json limits = json::object();
  const auto range = [&](const char* key, const std::optional<MateRange>& r) {
    if (!r)
      return;
    limits[key] = json::array({r->min.value, r->max.value});
    WriteExprTexts(limits, key, {r->min.expr, r->max.expr});
  };
  range("rotation", m.rotationRange);
  range("offset", m.offsetRange);
  range("dx", m.dxRange);
  range("dy", m.dyRange);
  if (m.coneRad)
    WriteExprRadians(limits, "cone", *m.coneRad);
  if (!limits.empty())
    j["limits"] = std::move(limits);
  if (m.joint) // v269
    j["joint"] = MateJointToJson(*m.joint);
  if (m.bolted) // v274: a fastener mate fit_fastener made
    j["bolted"] = true;
  return j;
}

Mate MateFromJson(const json& j) {
  readctx::RequireTag(j, "Mate", "mate");
  readctx::RefuseUnknownKeys(j,
                             {"type", "id", "name", "mate_type", "a", "b",
                              "flipped", "rotation", "rotation_expr", "offset",
                              "offset_expr", "dx", "dx_expr", "dy", "dy_expr",
                              "ball_rotation", "limits", "joint", "bolted"},
                             "mate");
  Mate m;
  m.id = j.at("id").get<uint64_t>();
  m.name = j.value("name", std::string{});
  m.type = MateTypeFromString(j.value("mate_type", std::string{"fastened"}));
  m.a = ConnectorFromJson(j.at("a"));
  m.b = ConnectorFromJson(j.at("b"));
  m.flipped = j.value("flipped", true);
  ReadExprRadians(j, "rotation", m.rotation);
  ReadExpr(j, "offset", m.offset);
  ReadExpr(j, "dx", m.dx);
  ReadExpr(j, "dy", m.dy);
  if (j.contains("ball_rotation"))
    m.ballRotation = QuatFromJson(j.at("ball_rotation"));
  if (j.contains("limits")) {
    const json& l = j.at("limits");
    if (!l.is_object())
      throw std::runtime_error("mate limits is an object, not " + l.dump());
    readctx::RefuseUnknownKeys(l,
                               {"rotation", "rotation_expr", "offset",
                                "offset_expr", "dx", "dx_expr", "dy", "dy_expr",
                                "cone", "cone_expr"},
                               "mate limits");
    const auto range = [&](const char* key) -> std::optional<MateRange> {
      if (!l.contains(key))
        return std::nullopt;
      const json& r = l.at(key);
      if (!r.is_array() || r.size() != 2 || !r[0].is_number() ||
          !r[1].is_number())
        throw std::runtime_error(std::string("mate limits ") + key +
                                 " is [min, max], not " + r.dump());
      MateRange out{r[0].get<double>(), r[1].get<double>()};
      const std::vector<std::string> texts = ReadExprTexts(l, key, 2);
      out.min.expr = texts[0];
      out.max.expr = texts[1];
      return out;
    };
    for (const char* key : {"rotation", "offset", "dx", "dy"})
      if (l.contains(std::string(key) + "_expr") && !l.contains(key))
        throw std::runtime_error(std::string("mate limits ") + key +
                                 "_expr without the range it binds");
    m.rotationRange = range("rotation");
    m.offsetRange = range("offset");
    m.dxRange = range("dx");
    m.dyRange = range("dy");
    if (l.contains("cone")) {
      if (!l.at("cone").is_number())
        throw std::runtime_error("mate limits cone is a number (radians), "
                                 "not " +
                                 l.at("cone").dump());
      ExprAngle cone;
      ReadExprRadians(l, "cone", cone);
      m.coneRad = cone;
    } else if (l.contains("cone_expr")) {
      throw std::runtime_error("mate limits cone_expr without the cone it "
                               "binds");
    }
    // A range the type does not free, or one upside down, is refused as
    // set_mate refuses it: loaded quietly it would hold the wrong value.
    if (std::string why = assembly::MateRangeProblem(m); !why.empty())
      throw std::runtime_error(why);
  }
  if (j.contains("joint")) { // v269
    m.joint = MateJointFromJson(j.at("joint"));
    CheckJointMate(m);
  }
  if (j.contains("bolted")) { // v274
    const json& b = j.at("bolted");
    if (!b.is_boolean())
      throw std::runtime_error("mate `bolted` is true or false, not " +
                               b.dump());
    m.bolted = b.get<bool>();
    // A fastener mate holds two parts where a bolt found them: fastened,
    // on faces. A joint or a pattern mate marked as one would be replaced
    // by a pattern mate's conflict check as if fit_fastener had made it.
    if (m.bolted &&
        (m.type != MateType::Fastened || m.joint || assembly::IsPatternMate(m)))
      throw std::runtime_error("mate `bolted` marks a fastened mate "
                               "fit_fastener made; this one is " +
                               std::string(m.joint ? "a joint"
                                           : m.type != MateType::Fastened
                                               ? "not fastened"
                                               : "a pattern mate"));
  }
  return m;
}

// ---- The assembly sequence (v187; groups and poses v188) ----------------

json AssemblySequenceToJson(const AssemblySequence& seq) {
  json j;
  if (seq.allowanceMm != 0.0 || seq.allowanceMm.Bound())
    WriteExpr(j, "allowance_mm", seq.allowanceMm);
  j["steps"] = json::array();
  for (const SequenceStep& s : seq.steps) {
    json sj = json::object();
    if (s.IsPose()) {
      json pose = json::array();
      for (const SequencePose& p : s.pose) {
        json pj{{"mate", p.mateId}};
        WriteExpr(pj, p.dof == MateDof::Rotation ? "rotation_deg" : "offset_mm",
                  p.value);
        pose.push_back(std::move(pj));
      }
      sj["pose"] = std::move(pose);
    } else if (s.occurrences.size() == 1) {
      sj["occurrence"] = s.occurrences[0];
    } else {
      sj["occurrences"] = s.occurrences;
    }
    if (s.direction)
      sj["direction"] = {s.direction->x, s.direction->y, s.direction->z};
    if (s.origin)
      sj["origin_mm"] = {s.origin->x, s.origin->y, s.origin->z};
    if (s.mateId != 0)
      sj["mate"] = s.mateId;
    if (s.distanceMm >= 0.0 || s.distanceMm.Bound())
      WriteExpr(sj, "distance_mm", s.distanceMm);
    if (s.turnDeg != 0.0 || s.turnDeg.Bound())
      WriteExpr(sj, "turn_deg", s.turnDeg);
    if (s.thread)
      sj["thread"] = true;
    if (!s.note.empty())
      sj["note"] = s.note;
    j["steps"].push_back(std::move(sj));
  }
  return j;
}

json MassItemToJson(const MassItem& item) {
  json j;
  j["id"] = item.id;
  j["name"] = item.name;
  j["mass_g"] = item.massG;
  if (item.basis != MassBasis::Unset)
    j["basis"] = MassBasisName(item.basis);
  if (!item.note.empty())
    j["note"] = item.note;
  switch (item.place) {
  case MassItem::Place::At:
    j["place"] = "at";
    break;
  case MassItem::Place::On:
    j["place"] = "on";
    j["occurrence"] = item.occurrence;
    if (item.frameId != 0)
      j["frame"] = item.frameId;
    break;
  case MassItem::Place::Spread:
    j["place"] = "spread";
    j["spread_over"] = item.spreadOver;
    break;
  }
  if (item.place != MassItem::Place::Spread)
    j["position_mm"] = {item.positionMm.x, item.positionMm.y,
                        item.positionMm.z};
  if (item.inertiaGmm2) {
    json rows = json::array();
    for (int r = 0; r < 3; r++)
      rows.push_back({(*item.inertiaGmm2)[0][r], (*item.inertiaGmm2)[1][r],
                      (*item.inertiaGmm2)[2][r]});
    j["inertia_g_mm2"] = rows;
  }
  return j;
}

MassItem MassItemFromJson(const json& j) {
  if (!j.is_object())
    throw std::runtime_error("a mass item is an object");
  static const char* kKeys[] = {"id",          "name",         "mass_g",
                                "basis",       "note",         "place",
                                "occurrence",  "frame",        "spread_over",
                                "position_mm", "inertia_g_mm2"};
  for (auto it = j.begin(); it != j.end(); ++it)
    if (std::none_of(std::begin(kKeys), std::end(kKeys),
                     [&](const char* k) { return it.key() == k; }))
      throw std::runtime_error(
          "unknown mass item key '" + it.key() +
          "' (accepted: id, name, mass_g, basis, note, place, occurrence, "
          "frame, spread_over, position_mm, inertia_g_mm2)");
  MassItem item;
  item.id = j.at("id").get<uint64_t>();
  item.name = j.at("name").get<std::string>();
  item.massG = j.at("mass_g").get<double>();
  if (j.contains("basis") &&
      !MassBasisFromString(j.at("basis").get<std::string>(), item.basis))
    throw std::runtime_error("mass item '" + item.name + "': unknown basis '" +
                             j.at("basis").get<std::string>() +
                             "' (accepted: " + MassBasisList() + ")");
  item.note = j.value("note", std::string());
  const std::string place = j.at("place").get<std::string>();
  if (place == "at")
    item.place = MassItem::Place::At;
  else if (place == "on")
    item.place = MassItem::Place::On;
  else if (place == "spread")
    item.place = MassItem::Place::Spread;
  else
    throw std::runtime_error("mass item '" + item.name + "': unknown place '" +
                             place + "' (accepted: at, on, spread)");
  if (j.contains("occurrence"))
    item.occurrence = j.at("occurrence").get<std::vector<uint64_t>>();
  item.frameId = j.value("frame", uint64_t{0});
  if (j.contains("spread_over"))
    item.spreadOver =
        j.at("spread_over").get<std::vector<std::vector<uint64_t>>>();
  if (j.contains("position_mm")) {
    const json& v = j.at("position_mm");
    if (!v.is_array() || v.size() != 3)
      throw std::runtime_error("mass item '" + item.name +
                               "': position_mm is three numbers");
    item.positionMm = {v[0].get<double>(), v[1].get<double>(),
                       v[2].get<double>()};
  } else if (item.place != MassItem::Place::Spread) {
    throw std::runtime_error("mass item '" + item.name +
                             "' has no position_mm");
  }
  if (j.contains("inertia_g_mm2")) {
    const json& m = j.at("inertia_g_mm2");
    if (!m.is_array() || m.size() != 3)
      throw std::runtime_error("mass item '" + item.name +
                               "': inertia_g_mm2 is a 3x3 array");
    glm::dmat3 I(0.0);
    for (int r = 0; r < 3; r++) {
      if (!m[r].is_array() || m[r].size() != 3)
        throw std::runtime_error("mass item '" + item.name +
                                 "': inertia_g_mm2 is a 3x3 array");
      for (int c = 0; c < 3; c++)
        I[c][r] = m[r][c].get<double>();
    }
    item.inertiaGmm2 = I;
  }
  if (const std::string why = MassItemRefusal(item); !why.empty())
    throw std::runtime_error("mass item '" + item.name + "': " + why);
  return item;
}

json ReactionCaseToJson(const ReactionCase& c) {
  json j = reactions::RequestJson(c.request);
  j["id"] = c.id;
  j["name"] = c.name;
  if (c.motionStudy != 0) {
    j["motion_study"] = c.motionStudy;
    if (c.worst) // v306
      j["worst"] = {{"mate", c.worst->mate},
                    {"quantity", reactions::QuantityName(c.worst->quantity)}};
    else
      j["sample"] = c.sample;
  }
  if (c.configuration) // v307
    j["configuration"] = *c.configuration;
  return j;
}

ReactionCase ReactionCaseFromJson(const json& j) {
  if (!j.is_object())
    throw std::runtime_error("a reaction case is an object");
  static const char* kKeys[] = {
      "id",         "name",         "loads",  "gravity", "acceleration_g",
      "hold",       "motion_study", "sample", "worst",   "speed_rpm",
      "speed_mm_s", "configuration"};
  for (auto it = j.begin(); it != j.end(); ++it)
    if (std::none_of(std::begin(kKeys), std::end(kKeys),
                     [&](const char* k) { return it.key() == k; }))
      throw std::runtime_error(
          "unknown reaction case key '" + it.key() +
          "' (accepted: id, name, loads, gravity, acceleration_g, hold, "
          "speed_rpm, speed_mm_s, motion_study, sample, worst, "
          "configuration)");
  ReactionCase c;
  c.id = j.at("id").get<uint64_t>();
  c.name = j.at("name").get<std::string>();
  if (c.name.empty())
    throw std::runtime_error("reaction case " + std::to_string(c.id) +
                             " has no name");
  try {
    c.request = reactions::ParseRequest(j);
  } catch (const std::exception& e) {
    throw std::runtime_error("reaction case '" + c.name + "': " + e.what());
  }
  if (j.contains("sample") && j.contains("worst"))
    throw std::runtime_error("reaction case '" + c.name +
                             "': it stands at one `sample` or at the run's "
                             "`worst`, not both");
  const bool pose = j.contains("sample") || j.contains("worst");
  if (j.contains("motion_study") != pose)
    throw std::runtime_error("reaction case '" + c.name +
                             "': motion_study and sample (or worst) go "
                             "together");
  if (j.contains("motion_study")) {
    c.motionStudy = j.at("motion_study").get<uint64_t>();
    if (c.motionStudy == 0)
      throw std::runtime_error("reaction case '" + c.name +
                               "': motion_study is a study id, not 0");
    if (j.contains("sample"))
      c.sample = j.at("sample").get<size_t>();
  }
  if (j.contains("worst")) {
    const json& w = j.at("worst");
    if (!w.is_object() || !w.contains("mate") ||
        !w.at("mate").is_number_unsigned() || !w.contains("quantity") ||
        !w.at("quantity").is_string() || w.size() != 2)
      throw std::runtime_error("reaction case '" + c.name +
                               "': worst is {mate: a mate id, quantity}; "
                               "got " +
                               w.dump());
    ReactionCase::Worst worst;
    worst.mate = w.at("mate").get<uint64_t>();
    try {
      worst.quantity =
          reactions::ParseQuantity(w.at("quantity").get<std::string>());
    } catch (const std::exception& e) {
      throw std::runtime_error("reaction case '" + c.name +
                               "': worst: " + e.what());
    }
    c.worst = worst;
  }
  if (j.contains("configuration")) {
    if (!j.at("configuration").is_number_unsigned())
      throw std::runtime_error("reaction case '" + c.name +
                               "': configuration is a configuration's id "
                               "(0 = the base); got " +
                               j.at("configuration").dump());
    c.configuration = j.at("configuration").get<uint64_t>();
  }
  if ((c.request.speedRpm || c.request.speedMmS) && c.motionStudy == 0)
    throw std::runtime_error("reaction case '" + c.name +
                             "': a driver speed stands at a motion study, "
                             "and the case has none");
  return c;
}

json MassGroupsToJson(const std::vector<MassGroup>& groups) {
  json out = json::array();
  for (const MassGroup& g : groups) {
    json members = json::array();
    for (const MassGroupMember& m : g.members) {
      if (m.item != 0) {
        members.push_back({{"item", m.item}});
        continue;
      }
      std::string t;
      for (const uint64_t id : m.occurrence)
        t += (t.empty() ? "" : "/") + std::to_string(id);
      members.push_back(t);
    }
    out.push_back({{"id", g.id}, {"name", g.name}, {"members", members}});
  }
  return out;
}

std::vector<MassGroup> MassGroupsFromJson(const json& j) {
  if (!j.is_array())
    throw std::runtime_error("mass_groups is a list of {name, members}");
  std::vector<MassGroup> out;
  for (const json& gj : j) {
    if (!gj.is_object())
      throw std::runtime_error("a mass group is {name, members}");
    for (auto it = gj.begin(); it != gj.end(); ++it)
      if (it.key() != "id" && it.key() != "name" && it.key() != "members")
        throw std::runtime_error("unknown mass group key '" + it.key() +
                                 "' (accepted: id, name, members)");
    MassGroup g;
    g.id = gj.at("id").get<uint64_t>();
    g.name = gj.at("name").get<std::string>();
    for (const json& mj : gj.at("members")) {
      MassGroupMember m;
      if (mj.is_object()) {
        for (auto it = mj.begin(); it != mj.end(); ++it)
          if (it.key() != "item")
            throw std::runtime_error("unknown mass group member key '" +
                                     it.key() + "' (accepted: item)");
        m.item = mj.at("item").get<uint64_t>();
      } else {
        const std::string t = mj.get<std::string>();
        size_t at = 0;
        while (true) {
          const size_t slash = t.find('/', at);
          const std::string step = t.substr(
              at, slash == std::string::npos ? std::string::npos : slash - at);
          if (step.empty() ||
              !std::all_of(step.begin(), step.end(), [](unsigned char c) {
                return std::isdigit(c) != 0;
              }))
            throw std::runtime_error("mass group '" + g.name +
                                     "': a member is an id chain \"2/17\", "
                                     "not '" +
                                     t + "'");
          m.occurrence.push_back(std::stoull(step));
          if (slash == std::string::npos)
            break;
          at = slash + 1;
        }
      }
      g.members.push_back(std::move(m));
    }
    out.push_back(std::move(g));
  }
  if (const std::string why = MassGroupsRefusal(out); !why.empty())
    throw std::runtime_error(why);
  return out;
}

AssemblySequence AssemblySequenceFromJson(const json& j) {
  AssemblySequence seq;
  if (!j.is_object())
    throw std::runtime_error("an assembly sequence is an object {steps, "
                             "allowance_mm?}");
  for (auto it = j.begin(); it != j.end(); ++it)
    if (it.key() != "steps" && it.key() != "allowance_mm" &&
        it.key() != "allowance_mm_expr")
      throw std::runtime_error("unknown assembly sequence key '" + it.key() +
                               "' (accepted: steps, allowance_mm, "
                               "allowance_mm_expr)");
  // A sequence is written only with steps: one without would be dropped by
  // the next save, its allowance with it.
  if (!j.contains("steps") || !j.at("steps").is_array() ||
      j.at("steps").empty())
    throw std::runtime_error("an assembly sequence lists its steps; this one "
                             "has none");
  ReadExpr(j, "allowance_mm", seq.allowanceMm);
  const auto vec = [](const json& v, const char* key) {
    if (!v.is_array() || v.size() != 3 ||
        !std::all_of(v.begin(), v.end(),
                     [](const json& e) { return e.is_number(); }))
      throw std::runtime_error(std::string("a sequence step's ") + key +
                               " is three numbers");
    return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                      v[2].get<double>());
  };
  for (const json& sj : j.value("steps", json::array())) {
    for (auto it = sj.begin(); it != sj.end(); ++it) {
      static const char* kKeys[] = {
          "occurrence", "occurrences",   "pose",        "direction",
          "origin_mm",  "mate",          "distance_mm", "distance_mm_expr",
          "turn_deg",   "turn_deg_expr", "thread",      "note"};
      if (std::none_of(std::begin(kKeys), std::end(kKeys),
                       [&](const char* k) { return it.key() == k; }))
        throw std::runtime_error(
            "unknown sequence step key '" + it.key() +
            "' (accepted: occurrence, occurrences, pose, direction, "
            "origin_mm, mate, distance_mm, distance_mm_expr, turn_deg, "
            "turn_deg_expr, thread, note)");
    }
    SequenceStep s;
    const int what = int(sj.contains("occurrence")) +
                     int(sj.contains("occurrences")) + int(sj.contains("pose"));
    if (what != 1)
      throw std::runtime_error("a sequence step states one of occurrence, "
                               "occurrences (a group) or pose");
    if (sj.contains("occurrence"))
      s.occurrences.push_back(sj.at("occurrence").get<uint64_t>());
    if (sj.contains("occurrences"))
      s.occurrences = sj.at("occurrences").get<std::vector<uint64_t>>();
    if (sj.contains("pose")) {
      for (const json& pj : sj.at("pose")) {
        readctx::RefuseUnknownKeys(pj,
                                   {"mate", "rotation_deg", "rotation_deg_expr",
                                    "offset_mm", "offset_mm_expr"},
                                   "sequence pose value");
        SequencePose p;
        p.mateId = pj.at("mate").get<uint64_t>();
        const bool rot = pj.contains("rotation_deg"),
                   off = pj.contains("offset_mm");
        if (rot == off ||
            pj.size() != 2 + size_t(pj.contains(rot ? "rotation_deg_expr"
                                                    : "offset_mm_expr")))
          throw std::runtime_error("a pose value is {mate, rotation_deg} or "
                                   "{mate, offset_mm}");
        p.dof = rot ? MateDof::Rotation : MateDof::Offset;
        ReadExpr(pj, rot ? "rotation_deg" : "offset_mm", p.value);
        s.pose.push_back(p);
      }
      if (s.pose.empty())
        throw std::runtime_error("a pose step sets at least one mate value");
    }
    if (s.occurrences.empty() && !sj.contains("pose"))
      throw std::runtime_error("a group step names its occurrences");
    if (sj.contains("direction"))
      s.direction = vec(sj.at("direction"), "direction");
    if (sj.contains("origin_mm"))
      s.origin = vec(sj.at("origin_mm"), "origin_mm");
    s.mateId = sj.value("mate", uint64_t{0});
    ReadExpr(sj, "distance_mm", s.distanceMm);
    ReadExpr(sj, "turn_deg", s.turnDeg);
    s.thread = sj.value("thread", false);
    s.note = sj.value("note", std::string{});
    seq.steps.push_back(std::move(s));
  }
  return seq;
}

// ---- Exploded views (v27, A4) ---------------------------------------------

json ExplodedViewToJson(const ExplodedView& v) {
  json j;
  j["type"] = "ExplodedView";
  j["id"] = v.id;
  j["name"] = v.name;
  j["steps"] = json::array();
  for (const ExplodeStep& s : v.steps) {
    json step{{"occurrence", s.occurrenceId},
              {"offset", {s.offset.x, s.offset.y, s.offset.z}}};
    WriteExprTexts(step, "offset", {s.offsetExpr.begin(), s.offsetExpr.end()});
    if (!s.path.empty()) // v130: a moving part inside a flexible placement
      step["path"] = s.path;
    j["steps"].push_back(std::move(step));
  }
  return j;
}

ExplodedView ExplodedViewFromJson(const json& j) {
  readctx::RequireTag(j, "ExplodedView", "explodedview");
  readctx::RefuseUnknownKeys(j, {"type", "id", "name", "steps"},
                             "exploded view");
  ExplodedView v;
  v.id = j.at("id").get<uint64_t>();
  v.name = j.value("name", std::string{});
  for (const json& sj : j.value("steps", json::array())) {
    readctx::RefuseUnknownKeys(
        sj, {"occurrence", "offset", "offset_expr", "path"}, "explode step");
    ExplodeStep s;
    s.occurrenceId = sj.at("occurrence").get<uint64_t>();
    const auto& o = sj.at("offset");
    // Three numbers: a fourth would be dropped by the next save.
    if (!o.is_array() || o.size() != 3)
      throw std::runtime_error("an explode step's offset is [x, y, z]; got " +
                               o.dump().substr(0, 80));
    s.offset = glm::dvec3(o.at(0).get<double>(), o.at(1).get<double>(),
                          o.at(2).get<double>());
    {
      const std::vector<std::string> texts = ReadExprTexts(sj, "offset", 3);
      std::copy(texts.begin(), texts.end(), s.offsetExpr.begin());
    }
    if (sj.contains("path")) {
      s.path = sj.at("path").get<std::vector<uint64_t>>();
      if (s.path.size() > 1) // only one level moves; never half-applied
        throw std::runtime_error(
            "an explode step's path is one flexible placement, [occurrence]; "
            "this one goes " +
            std::to_string(s.path.size()) + " levels down");
    }
    v.steps.push_back(std::move(s));
  }
  return v;
}

std::vector<std::string> MateTypeNames() {
  std::vector<std::string> out;
  for (const auto& [name, type] : kMateTypes)
    out.emplace_back(name);
  return out;
}

std::vector<std::string> RelationKindNames() {
  std::vector<std::string> out;
  for (const auto& [name, kind] : kRelationKinds)
    out.emplace_back(name);
  return out;
}

// ---- Relations (v83) ------------------------------------------------------

const char* RelationKindToString(RelationKind kind) {
  switch (kind) {
  case RelationKind::Gear:
    return "gear";
  case RelationKind::Rack:
    return "rack";
  case RelationKind::Screw:
    return "screw";
  case RelationKind::Linear:
    return "linear";
  case RelationKind::Chain:
    return "chain";
  case RelationKind::Cam:
    return "cam";
  case RelationKind::Freewheel:
    return "freewheel";
  case RelationKind::Click:
    return "click";
  case RelationKind::Worm:
    return "worm";
  case RelationKind::LinearN:
    return "linear_n";
  case RelationKind::Epicyclic:
    return "epicyclic";
  case RelationKind::Planet:
    return "planet";
  case RelationKind::Intermittent:
    return "intermittent";
  case RelationKind::Contact:
    return "contact";
  case RelationKind::Sum:
    return "sum";
  case RelationKind::Table2D:
    return "table_2d";
  }
  return "gear";
}

RelationKind RelationKindFromString(const std::string& s) {
  if (s == "gear")
    return RelationKind::Gear;
  if (s == "rack")
    return RelationKind::Rack;
  if (s == "screw")
    return RelationKind::Screw;
  if (s == "linear")
    return RelationKind::Linear;
  if (s == "chain")
    return RelationKind::Chain;
  if (s == "cam")
    return RelationKind::Cam;
  if (s == "freewheel")
    return RelationKind::Freewheel;
  if (s == "click")
    return RelationKind::Click;
  if (s == "worm")
    return RelationKind::Worm;
  if (s == "linear_n")
    return RelationKind::LinearN;
  if (s == "epicyclic")
    return RelationKind::Epicyclic;
  if (s == "planet")
    return RelationKind::Planet;
  if (s == "intermittent")
    return RelationKind::Intermittent;
  if (s == "contact")
    return RelationKind::Contact;
  if (s == "sum")
    return RelationKind::Sum;
  if (s == "table_2d")
    return RelationKind::Table2D;
  throw std::runtime_error("unknown relation type '" + s +
                           "' (expected one of: " + NameList(kRelationKinds) +
                           ")");
}

const char* MateDofToString(MateDof dof) {
  return dof == MateDof::Rotation ? "rotation" : "offset";
}

const char* FreewheelDrivesToString(int drives) {
  return drives < 0 ? "negative" : "positive";
}

int FreewheelDrivesFromString(const std::string& s) {
  if (s == "positive")
    return 1;
  if (s == "negative")
    return -1;
  throw std::runtime_error("unknown freewheel direction '" + s +
                           "' (expected positive or negative — the "
                           "direction b is driven in)");
}

int IntermittentSlotsFor(const std::string& motion, int slots) {
  if (motion == "uniform" || motion == "table") {
    if (slots != 0)
      throw std::runtime_error("slots is a Geneva's; a " + motion +
                               " step has none");
    return 0;
  }
  if (motion == "geneva") {
    if (slots < 3)
      throw std::runtime_error("a Geneva has at least 3 slots");
    return slots;
  }
  throw std::runtime_error("unknown intermittent motion '" + motion +
                           "' (expected uniform, geneva or table)");
}

std::vector<std::pair<double, double>>
IntermittentTableFromJson(const json& j) {
  std::vector<std::pair<double, double>> out;
  if (!j.is_array())
    throw std::runtime_error("an intermittent table is an array of "
                             "[driver fraction, step fraction] points");
  for (const json& pt : j) {
    if (!pt.is_array() || pt.size() != 2 || !pt[0].is_number() ||
        !pt[1].is_number())
      throw std::runtime_error("an intermittent table's point is "
                               "[driver fraction, step fraction]: " +
                               pt.dump());
    out.emplace_back(pt[0].get<double>(), pt[1].get<double>());
  }
  if (const std::string why = IntermittentTableError(out); !why.empty())
    throw std::runtime_error(why);
  return out;
}

namespace {
int IntermittentMotionFromJson(const json& j) {
  return IntermittentSlotsFor(j.at("motion").get<std::string>(),
                              j.value("slots", 0));
}
// A table motion's points (v184); a table under any other motion is
// refused rather than dropped.
std::vector<std::pair<double, double>> IntermittentTableOf(const json& j) {
  const bool table = j.at("motion").get<std::string>() == "table";
  if (table != j.contains("table"))
    throw std::runtime_error(table ? "a table motion needs its `table`"
                                   : "`table` is a table motion's");
  return table ? IntermittentTableFromJson(j.at("table"))
               : std::vector<std::pair<double, double>>{};
}
} // namespace

MateDof MateDofFromString(const std::string& s) {
  if (s == "rotation")
    return MateDof::Rotation;
  if (s == "offset")
    return MateDof::Offset;
  throw std::runtime_error("unknown mate degree of freedom '" + s +
                           "' (expected rotation or offset)");
}

json RelationToJson(const Relation& r) {
  json j;
  j["type"] = "Relation";
  j["id"] = r.id;
  j["name"] = r.name;
  j["kind"] = RelationKindToString(r.kind);
  if (r.HasTerms()) {
    // v171: a relation over several mates is its terms and a constant,
    // sum(coefficient * dof) = constant; an epicyclic's and a planet's
    // members carry the tooth counts their coefficients came from.
    json terms = json::array();
    for (const RelationTerm& t : r.terms) {
      json tj{{"mate", t.mate}, {"dof", MateDofToString(t.dof)}};
      WriteExpr(tj, "coefficient", t.coefficient);
      if (!t.path.empty())
        tj["path"] = t.path;
      if (t.teeth > 0)
        tj["teeth"] = t.teeth;
      terms.push_back(std::move(tj));
    }
    j["terms"] = std::move(terms);
    WriteExpr(j, "constant", r.phase);
    if (r.planetTeethSun > 0 && r.planetTeethRing > 0) { // v242: stepped
      j["teeth_planet_sun"] = r.planetTeethSun;
      j["teeth_planet_ring"] = r.planetTeethRing;
    }
    if (r.kind == RelationKind::Table2D) {
      // v301: the grid as authored, each axis in its input's unit (degrees
      // for a turn, mm for a slide), the values in the driven DOF's, one
      // row per x point.
      const Relation::Table2D& t = r.table2d;
      json rows = json::array();
      for (size_t i = 0; i < t.x.size(); i++) {
        json row = json::array();
        for (size_t k = 0; k < t.y.size(); k++)
          row.push_back(i * t.y.size() + k < t.values.size()
                            ? t.values[i * t.y.size() + k]
                            : 0.0);
        rows.push_back(std::move(row));
      }
      j["table_2d"] = {{"x", t.x},
                       {"y", t.y},
                       {"values", std::move(rows)},
                       {"periodic_x", t.periodicX},
                       {"periodic_y", t.periodicY}};
    }
    return j;
  }
  j["mate_a"] = r.mateA;
  j["mate_b"] = r.mateB;
  // v129: a side inside a flexible placement names its path; absent = a
  // mate of this document.
  if (!r.mateAPath.empty())
    j["mate_a_path"] = r.mateAPath;
  if (!r.mateBPath.empty())
    j["mate_b_path"] = r.mateBPath;
  j["dof_a"] = MateDofToString(r.dofA);
  j["dof_b"] = MateDofToString(r.dofB);
  WriteExpr(j, "ratio", r.ratio);
  if (r.teethA > 0 && r.teethB > 0) { // v171: what the ratio came from
    j["teeth_a"] = r.teethA;
    j["teeth_b"] = r.teethB;
  }
  if (r.internal)
    j["internal"] = true; // v171
  if (r.threadPart || r.threadFeature) {
    j["thread_part"] = r.threadPart;
    j["thread_feature"] = r.threadFeature;
  }
  WriteExpr(j, "phase", r.phase);
  if (!r.lift.empty()) { // v88, cam only; absent for every other kind
    json lift = json::array();
    for (const auto& [angle, mm] : r.lift)
      lift.push_back({angle, mm});
    j["lift"] = std::move(lift);
    // v220: an entry's expressions, [angle, lift] texts per entry.
    bool bound = false;
    for (const auto& e : r.liftExpr)
      bound = bound || !e[0].empty() || !e[1].empty();
    if (bound && r.liftExpr.size() == r.lift.size()) {
      json texts = json::array();
      for (const auto& e : r.liftExpr)
        texts.push_back({e[0], e[1]});
      j["lift_expr"] = std::move(texts);
    }
  }
  if (r.kind == RelationKind::Intermittent) {
    // v174: the step in the follower's unit (degrees for a turn, as a cam's
    // lift), a's angles in degrees, and the law over the window.
    const Relation::Intermittent& im = r.intermittent;
    WriteExpr(j, "step", im.step);
    WriteExpr(j, "period_deg", im.periodDeg);
    WriteExpr(j, "start_deg", im.startDeg);
    WriteExpr(j, "duration_deg", im.durationDeg);
    j["motion"] = im.slots > 0        ? "geneva"
                  : !im.table.empty() ? "table"
                                      : "uniform";
    if (im.slots > 0)
      j["slots"] = im.slots;
    if (!im.table.empty()) { // v184
      json t = json::array();
      for (const auto& [f, st] : im.table)
        t.push_back({f, st});
      j["table"] = std::move(t);
    }
  }
  if (r.profilePart != 0 || r.profileFeature != 0) // v198, cam only
    j["profile"] = {{"part", r.profilePart}, {"feature", r.profileFeature}};
  if (r.kind == RelationKind::Contact) {
    // v197: the occurrences and bodies when named (absent = derived), and
    // the sense the follower is held in. Nothing derived from the geometry
    // is written: the table is rebuilt on the first solve.
    if (r.camOccurrence != 0)
      j["cam"] = r.camOccurrence;
    if (r.followerOccurrence != 0)
      j["follower"] = r.followerOccurrence;
    if (r.camBody != 0)
      j["cam_body"] = r.camBody;
    if (r.followerBody != 0)
      j["follower_body"] = r.followerBody;
    j["toward"] = r.toward < 0 ? "negative" : "positive";
    if (r.rollerMate != 0) { // v299: a roller on its own pin
      j["roller"] = r.rollerMate;
      j["roller_phase"] = r.rollerPhase;
    }
    if (r.grooved) { // v299: captive in a groove, the pose it was made in
      j["groove"] = {{"a", r.grooveA}, {"b", r.grooveB}};
    }
  }
  if (r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click) {
    j["drives"] = FreewheelDrivesToString(r.drives); // v104, click v105
    j["lead"] = r.lead;
  }
  if (r.teeth > 0) { // v105, freewheel only
    j["teeth"] = r.teeth;
    if (r.rideMate != 0) {
      j["ride"] = {{"amount", r.rideAmount},
                   {"mate", r.rideMate},
                   {"dof", MateDofToString(r.rideDof)}};
    }
  }
  return j;
}

json ClearanceAssertionToJson(const ClearanceAssertion& a) {
  json j;
  j["type"] = "ClearanceAssertion";
  j["id"] = a.id;
  j["name"] = a.name;
  j["a"] = a.a;
  j["b"] = a.b;
  j["min_mm"] = a.minMm;
  j["mode"] = a.mode;
  if (!a.why.empty())
    j["why"] = a.why;
  // The last answer travels WITH the assertion: a document that has been
  // verified and a document that never has are different documents, and the
  // difference is exactly what a reader needs to know.
  if (!a.verdict.empty()) {
    j["verdict"] = a.verdict;
    j["measured_mm"] = a.measuredMm;
    j["checked_key"] = a.checkedKey;
    if (!a.note.empty())
      j["note"] = a.note;
  }
  return j;
}

ClearanceAssertion ClearanceAssertionFromJson(const json& j) {
  readctx::RequireTag(j, "ClearanceAssertion", "clearance assertion");
  readctx::RefuseUnknownKeys(j,
                             {"type", "id", "name", "a", "b", "min_mm", "mode",
                              "why", "verdict", "measured_mm", "checked_key",
                              "note"},
                             "clearance assertion");
  ClearanceAssertion a;
  a.id = j.at("id").get<uint64_t>();
  a.name = j.value("name", std::string{});
  a.a = j.at("a").get<uint64_t>();
  a.b = j.at("b").get<uint64_t>();
  a.minMm = j.at("min_mm").get<double>();
  a.mode = j.value("mode", std::string("mesh"));
  if (a.mode != "mesh" && a.mode != "exact")
    throw std::runtime_error("unknown clearance assertion mode '" + a.mode +
                             "' (expected mesh or exact)");
  a.why = j.value("why", std::string{});
  a.verdict = j.value("verdict", std::string{});
  if (!a.verdict.empty() && a.verdict != "holds" && a.verdict != "violated" &&
      a.verdict != "unverifiable")
    throw std::runtime_error("unknown clearance assertion verdict '" +
                             a.verdict +
                             "' (expected holds, violated or unverifiable)");
  // The last answer is written only beside its verdict: without one, the
  // next save would drop it.
  if (a.verdict.empty())
    for (const char* key : {"measured_mm", "checked_key", "note"})
      if (j.contains(key))
        throw std::runtime_error(std::string("clearance assertion: ") + key +
                                 " without the verdict it belongs to");
  a.measuredMm = j.value("measured_mm", 0.0);
  a.checkedKey = j.value("checked_key", uint64_t{0});
  a.note = j.value("note", std::string{});
  return a;
}

namespace {
// The joint kinds, in one place: the parser's refusal and `describe` read
// this, so a seventh cannot be added and left undocumented.
constexpr std::pair<const char*, JointKind> kJointKinds[] = {
    {"weld", JointKind::Weld},   {"braze", JointKind::Braze},
    {"bond", JointKind::Bond},   {"press", JointKind::Press},
    {"clamp", JointKind::Clamp}, {"clip", JointKind::Clip}};
} // namespace

const char* JointKindToString(JointKind kind) {
  for (const auto& [name, k] : kJointKinds)
    if (k == kind)
      return name;
  return "weld";
}

JointKind JointKindFromString(const std::string& s) {
  for (const auto& [name, k] : kJointKinds)
    if (s == name)
      return k;
  throw std::runtime_error("unknown joint kind '" + s +
                           "' (expected one of: " + NameList(kJointKinds) +
                           "). A bolt or a screw is not a joint kind: it is "
                           "a fastener (add_fastener / fit_fastener), "
                           "credited from its shank");
}

std::vector<std::string> JointKindNames() {
  std::vector<std::string> out;
  for (const auto& [name, k] : kJointKinds)
    out.emplace_back(name);
  return out;
}

namespace {
constexpr std::pair<const char*, WeldForm> kWeldForms[] = {
    {"fillet", WeldForm::Fillet},
    {"butt", WeldForm::Butt},
    // v257: ISO 2553's single-V and single-bevel butts, plug and spot.
    {"v", WeldForm::V},
    {"bevel", WeldForm::Bevel},
    {"plug", WeldForm::Plug},
    {"spot", WeldForm::Spot}};
} // namespace

json WeldSpecToJson(const WeldSpec& w) {
  json j = json::object();
  for (const auto& [name, f] : kWeldForms)
    if (f == w.form)
      j["form"] = name;
  if (w.aMm)
    j["a_mm"] = *w.aMm;
  if (w.lengthMm)
    j["length_mm"] = *w.lengthMm;
  if (w.bothSides)
    j["both_sides"] = true;
  return j;
}

WeldSpec WeldSpecFromJson(const json& j) {
  if (!j.is_object())
    throw std::runtime_error("a joint's weld is an object {form?, a_mm?, "
                             "length_mm?, both_sides?}");
  readctx::RefuseUnknownKeys(j, {"form", "a_mm", "length_mm", "both_sides"},
                             "joint weld");
  WeldSpec w;
  if (j.contains("form")) {
    const std::string f =
        j.at("form").is_string() ? j.at("form").get<std::string>() : "";
    bool known = false;
    for (const auto& [name, form] : kWeldForms)
      if (f == name) {
        w.form = form;
        known = true;
      }
    if (!known)
      throw std::runtime_error("unknown weld form '" + j.at("form").dump() +
                               "' (expected one of: " + NameList(kWeldForms) +
                               ")");
  }
  for (const auto& [key, field] :
       {std::pair{"a_mm", &w.aMm}, std::pair{"length_mm", &w.lengthMm}}) {
    if (!j.contains(key))
      continue;
    if (!j.at(key).is_number() || !(j.at(key).get<double>() > 0.0))
      throw std::runtime_error(std::string("a weld's ") + key +
                               " is a positive number of millimetres");
    *field = j.at(key).get<double>();
  }
  if (w.aMm && w.form != WeldForm::Fillet && w.form != WeldForm::Unstated)
    throw std::runtime_error("a_mm is a fillet weld's throat; a " +
                             j.at("form").get<std::string>() +
                             " weld has none");
  if (j.contains("both_sides")) {
    if (!j.at("both_sides").is_boolean())
      throw std::runtime_error("a weld's both_sides is true or false");
    w.bothSides = j.at("both_sides").get<bool>();
  }
  return w;
}

json MateJointToJson(const MateJoint& joint) {
  json j{{"kind", JointKindToString(joint.kind)}};
  if (joint.weld) // v254
    j["weld"] = WeldSpecToJson(*joint.weld);
  return j;
}

MateJoint MateJointFromJson(const json& j) {
  if (!j.is_object())
    throw std::runtime_error("a mate's joint is an object {kind, weld?}, not " +
                             j.dump());
  readctx::RefuseUnknownKeys(j, {"kind", "weld"}, "mate joint");
  if (!j.contains("kind") || !j.at("kind").is_string())
    throw std::runtime_error("a mate's joint needs `kind`: one of " +
                             NameList(kJointKinds));
  MateJoint out;
  out.kind = JointKindFromString(j.at("kind").get<std::string>());
  if (j.contains("weld") && !j.at("weld").is_null()) {
    if (out.kind != JointKind::Weld)
      throw std::runtime_error(
          std::string("only a weld carries `weld`, and this joint is a ") +
          JointKindToString(out.kind));
    out.weld = WeldSpecFromJson(j.at("weld"));
  }
  return out;
}

Mate JointMateFromOldJson(const json& j) {
  readctx::RequireTag(j, "Joint", "joint");
  readctx::RefuseUnknownKeys(
      j, {"type", "id", "name", "kind", "a", "b", "weld"}, "joint");
  Mate m;
  m.id = j.at("id").get<uint64_t>();
  m.name = j.value("name", std::string{});
  m.type = MateType::Fastened;
  MateJoint joint;
  joint.kind = JointKindFromString(j.at("kind").get<std::string>());
  m.a = ConnectorFromJson(j.at("a"));
  m.b = ConnectorFromJson(j.at("b"));
  if (j.contains("weld")) { // v254
    if (joint.kind != JointKind::Weld)
      throw std::runtime_error("joint " + std::to_string(m.id) +
                               ": only a weld carries `weld`, and this is a " +
                               JointKindToString(joint.kind));
    joint.weld = WeldSpecFromJson(j.at("weld"));
  }
  m.joint = joint;
  CheckJointMate(m);
  // It placed nothing: where its parts stand is the pose it holds.
  m.derivePose = true;
  return m;
}

// A route (v260, docs/assemblies/routing.md#saved-form): its kind, its
// nodes (a stop is a mate connector on a Frame, a via an occurrence and a
// point), its library type or its section in full, and the part it writes.
json RouteToJson(const Route& r) {
  json j;
  j["type"] = "Route";
  j["id"] = r.id;
  j["name"] = r.name;
  j["kind"] = route::KindName(r.kind);
  if (!r.type.empty()) {
    j["route_type"] = r.type;
  } else if (r.wires.empty()) { // a loom's section is its wires'
    const RouteSectionSpec& c = r.section;
    json sec{{"od_mm", c.odMm}};
    if (r.kind != RouteKind::Cable)
      sec["wall_mm"] = c.wallMm;
    if (c.minBendRadiusMm)
      sec["min_bend_radius_mm"] = *c.minBendRadiusMm;
    if (c.minBendRatio)
      sec["min_bend_ratio"] = *c.minBendRatio;
    if (c.formerRadiusMm)
      sec["former_radius_mm"] = *c.formerRadiusMm;
    if (c.kgPerM)
      sec["kg_per_m"] = *c.kgPerM;
    if (!c.material.empty())
      sec["material"] = c.material;
    j["section"] = std::move(sec);
  }
  json nodes = json::array();
  for (const RouteNode& n : r.nodes) {
    json nj{{"id", n.id}};
    if (!n.name.empty())
      nj["name"] = n.name;
    if (n.kind == RouteNodeKind::Stop) {
      nj["stop"] = ConnectorToJson(n.at);
      // v279: a stop free to turn inside a cone or about one axis
      if (n.swivelDeg > 0.0)
        nj["swivel_deg"] = n.swivelDeg;
      if (!n.about.empty())
        nj["about"] = n.about;
    } else {
      json via{{"occurrence", n.at.occurrenceId},
               {"point_mm", Vec3ToJson(n.pointMm)}};
      if (!n.at.innerPath.empty())
        via["inner_path"] = n.at.innerPath;
      // v263: a soft via (docs/assemblies/routing.md#soft-via-points)
      if (n.radiusMm > 0.0)
        via["radius_mm"] = n.radiusMm;
      nj["via"] = std::move(via);
    }
    nodes.push_back(std::move(nj));
  }
  j["nodes"] = std::move(nodes);
  // v261: a flexible run's length, and the clip spacing it is held to
  if (r.slackPct)
    j["slack_pct"] = *r.slackPct;
  if (r.fixedLengthMm)
    j["fixed_length_mm"] = *r.fixedLengthMm;
  if (r.maxUnsupportedMm)
    j["max_unsupported_mm"] = *r.maxUnsupportedMm;
  // v263: the clearance it keeps (docs/assemblies/routing.md#clearance)
  if (r.clearanceMm)
    j["clearance_mm"] = *r.clearanceMm;
  // v293: how it yields to other routes
  // (docs/assemblies/routing.md#routes-keep-clear-of-each-other)
  if (r.priority != 0)
    j["priority"] = r.priority;
  if (!r.bundledWith.empty())
    j["bundled_with"] = r.bundledWith;
  // v262: a tree's segments, and a loom's wires, sleeve and fill
  if (!r.segments.empty()) {
    json segs = json::array();
    for (const auto& [a, b] : r.segments)
      segs.push_back(json::array({a, b}));
    j["segments"] = std::move(segs);
  }
  // v279: per-span lengths
  if (!r.spans.empty()) {
    json sp = json::array();
    for (const RouteSpan& s : r.spans) {
      json sj{{"from", s.from}, {"to", s.to}};
      if (s.slackPct)
        sj["slack_pct"] = *s.slackPct;
      if (s.lengthMm)
        sj["length_mm"] = *s.lengthMm;
      sp.push_back(std::move(sj));
    }
    j["spans"] = std::move(sp);
  }
  if (!r.wires.empty()) {
    json wires = json::array();
    for (const RouteWire& w : r.wires) {
      json wj{{"name", w.name}, {"from", w.from}, {"to", w.to}};
      if (!w.type.empty())
        wj["wire_type"] = w.type;
      if (w.odMm > 0.0)
        wj["od_mm"] = w.odMm;
      if (w.gaugeMm2)
        wj["gauge_mm2"] = *w.gaugeMm2;
      if (w.kgPerM)
        wj["kg_per_m"] = *w.kgPerM;
      if (!w.colour.empty())
        wj["colour"] = w.colour;
      if (!w.partNumber.empty())
        wj["part_number"] = w.partNumber;
      wires.push_back(std::move(wj));
    }
    j["wires"] = std::move(wires);
  }
  if (!r.sleeve.empty())
    j["sleeve"] = r.sleeve;
  if (r.fill)
    j["fill"] = *r.fill;
  j["part_id"] = r.partId;
  j["occurrence"] = r.occurrenceId;
  if (r.mirrorOf) // v288: the other hand of a route
    j["mirror_of"] = {{"route", r.mirrorOf->route},
                      {"origin_mm", Vec3ToJson(r.mirrorOf->originMm)},
                      {"normal", Vec3ToJson(r.mirrorOf->normal)}};
  return j;
}

Route RouteFromJson(const json& j) {
  readctx::RequireTag(j, "Route", "route");
  readctx::RefuseUnknownKeys(j,
                             {"type",
                              "id",
                              "name",
                              "kind",
                              "route_type",
                              "section",
                              "nodes",
                              "part_id",
                              "occurrence",
                              "slack_pct",
                              "fixed_length_mm",
                              "max_unsupported_mm",
                              "segments",
                              "spans",
                              "wires",
                              "sleeve",
                              "fill",
                              "clearance_mm",
                              "mirror_of",
                              "priority",
                              "bundled_with"},
                             "route");
  Route r;
  r.id = j.at("id").get<uint64_t>();
  r.name = j.value("name", std::string{});
  const std::string what = "route " + std::to_string(r.id);
  const std::string kind = j.at("kind").get<std::string>();
  const auto k = route::KindFromName(kind);
  if (!k)
    throw std::runtime_error(what + ": kind '" + kind + "' is not one of " +
                             route::KindNames());
  r.kind = *k;
  if (j.contains("wires")) {
    if (j.contains("route_type") || j.contains("section"))
      throw std::runtime_error(what + ": a loom's section is its wires': it "
                                      "writes no `route_type` or `section`");
  } else if (j.contains("route_type") == j.contains("section")) {
    throw std::runtime_error(what + ": a route names a `route_type` or "
                                    "states its `section`, one of the two");
  }
  if (j.contains("route_type"))
    r.type = j.at("route_type").get<std::string>();
  if (j.contains("section")) {
    const json& sec = j.at("section");
    readctx::RefuseUnknownKeys(sec,
                               {"od_mm", "wall_mm", "min_bend_radius_mm",
                                "min_bend_ratio", "former_radius_mm",
                                "kg_per_m", "material"},
                               "route section");
    RouteSectionSpec& c = r.section;
    c.odMm = sec.at("od_mm").get<double>();
    c.wallMm = sec.value("wall_mm", 0.0);
    if (sec.contains("min_bend_radius_mm"))
      c.minBendRadiusMm = sec.at("min_bend_radius_mm").get<double>();
    if (sec.contains("min_bend_ratio"))
      c.minBendRatio = sec.at("min_bend_ratio").get<double>();
    if (sec.contains("former_radius_mm"))
      c.formerRadiusMm = sec.at("former_radius_mm").get<double>();
    if (sec.contains("kg_per_m"))
      c.kgPerM = sec.at("kg_per_m").get<double>();
    c.material = sec.value("material", std::string{});
    if (c.minBendRadiusMm.has_value() == c.minBendRatio.has_value())
      throw std::runtime_error(what + ": its section states ONE of "
                                      "`min_bend_radius_mm` or "
                                      "`min_bend_ratio`");
  }
  bool anySwivel = false;
  for (const json& nj : j.at("nodes")) {
    readctx::RefuseUnknownKeys(
        nj, {"id", "name", "stop", "via", "swivel_deg", "about"}, "route node");
    RouteNode n;
    n.id = nj.at("id").get<uint64_t>();
    n.name = nj.value("name", std::string{});
    if (nj.contains("stop") == nj.contains("via"))
      throw std::runtime_error(what + " node " + std::to_string(n.id) +
                               ": a node is a `stop` or a `via`");
    if (nj.contains("stop")) {
      n.kind = RouteNodeKind::Stop;
      n.at = ConnectorFromJson(nj.at("stop"));
      if (n.at.anchor.frameId == 0)
        throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                 ": a stop is a Frame of a part (anchor "
                                 "{frame}), not a face or an origin");
      if (nj.contains("swivel_deg")) {
        n.swivelDeg = nj.at("swivel_deg").get<double>();
        if (!(std::isfinite(n.swivelDeg) && n.swivelDeg > 0.0 &&
              n.swivelDeg <= 180.0))
          throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                   ": `swivel_deg` is above 0 and at most 180 "
                                   "(written only when it swivels)");
        anySwivel = true;
      }
      if (nj.contains("about")) {
        n.about = nj.at("about").get<std::string>();
        if (n.about != "x" && n.about != "y")
          throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                   ": `about` is 'x' or 'y'");
        if (!(n.swivelDeg > 0.0))
          throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                   ": `about` needs `swivel_deg` above 0");
      }
      if (n.swivelDeg > 90.0 && n.about.empty())
        throw std::runtime_error(
            what + " node " + std::to_string(n.id) +
            ": `swivel_deg` above 90 degrees needs `about` ('x' or 'y')");
    } else {
      if (nj.contains("swivel_deg") || nj.contains("about"))
        throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                 ": only a stop takes `swivel_deg` or `about`");
      const json& v = nj.at("via");
      readctx::RefuseUnknownKeys(
          v, {"occurrence", "inner_path", "point_mm", "radius_mm"},
          "route via");
      n.kind = RouteNodeKind::Via;
      n.at.occurrenceId = v.at("occurrence").get<uint64_t>();
      if (v.contains("inner_path"))
        n.at.innerPath = v.at("inner_path").get<std::vector<uint64_t>>();
      n.pointMm = Vec3FromJson(v.at("point_mm"));
      if (v.contains("radius_mm")) {
        n.radiusMm = v.at("radius_mm").get<double>();
        if (!(std::isfinite(n.radiusMm) && n.radiusMm > 0.0))
          throw std::runtime_error(what + " node " + std::to_string(n.id) +
                                   ": a soft via's `radius_mm` is above 0 "
                                   "(written only when it is soft)");
      }
    }
    r.nodes.push_back(std::move(n));
  }
  if (j.contains("slack_pct"))
    r.slackPct = j.at("slack_pct").get<double>();
  if (j.contains("fixed_length_mm"))
    r.fixedLengthMm = j.at("fixed_length_mm").get<double>();
  if (j.contains("max_unsupported_mm"))
    r.maxUnsupportedMm = j.at("max_unsupported_mm").get<double>();
  if (j.contains("clearance_mm"))
    r.clearanceMm = j.at("clearance_mm").get<double>();
  if (j.contains("priority")) {
    const nlohmann::json& v = j.at("priority");
    if (!v.is_number_integer() ||
        (v.is_number_unsigned()
             ? v.get<uint64_t>() > INT_MAX
             : v.get<int64_t>() < INT_MIN || v.get<int64_t>() > INT_MAX))
      throw std::runtime_error(what +
                               ": `priority` is a whole number in "
                               "the int range, not " +
                               v.dump());
    r.priority = v.get<int>();
  }
  if (j.contains("bundled_with")) {
    const json& b = j.at("bundled_with");
    if (!b.is_array() || b.empty())
      throw std::runtime_error(what + ": `bundled_with` is a non-empty list "
                                      "of route ids");
    for (const json& x : b) {
      if (!x.is_number_unsigned())
        throw std::runtime_error(what +
                                 ": `bundled_with` lists route ids, "
                                 "not " +
                                 x.dump());
      const uint64_t id = x.get<uint64_t>();
      if (id == r.id || std::find(r.bundledWith.begin(), r.bundledWith.end(),
                                  id) != r.bundledWith.end())
        throw std::runtime_error(
            what + ": `bundled_with` names " +
            (id == r.id ? std::string("the route itself")
                        : "route " + std::to_string(id) + " twice"));
      r.bundledWith.push_back(id);
    }
  }
  if (j.contains("segments")) {
    for (const json& sj : j.at("segments")) {
      if (!sj.is_array() || sj.size() != 2)
        throw std::runtime_error(what + ": a segment is [node id, node id]");
      r.segments.push_back({sj[0].get<uint64_t>(), sj[1].get<uint64_t>()});
    }
    if (r.segments.empty())
      throw std::runtime_error(what + ": `segments` is written only when "
                                      "the route has some");
  }
  if (j.contains("spans")) {
    if (!j.at("spans").is_array() || j.at("spans").empty())
      throw std::runtime_error(
          what + ": `spans` is a non-empty list of {from, to, ...}");
    for (const json& sj : j.at("spans")) {
      readctx::RefuseUnknownKeys(sj, {"from", "to", "slack_pct", "length_mm"},
                                 "route span");
      RouteSpan s;
      s.from = sj.at("from").get<uint64_t>();
      s.to = sj.at("to").get<uint64_t>();
      if (sj.contains("slack_pct"))
        s.slackPct = sj.at("slack_pct").get<double>();
      if (sj.contains("length_mm"))
        s.lengthMm = sj.at("length_mm").get<double>();
      r.spans.push_back(std::move(s));
    }
  }
  if (j.contains("wires")) {
    for (const json& wj : j.at("wires")) {
      readctx::RefuseUnknownKeys(wj,
                                 {"name", "from", "to", "wire_type", "od_mm",
                                  "gauge_mm2", "kg_per_m", "colour",
                                  "part_number"},
                                 "route wire");
      RouteWire w;
      w.name = wj.at("name").get<std::string>();
      w.from = wj.at("from").get<uint64_t>();
      w.to = wj.at("to").get<uint64_t>();
      w.type = wj.value("wire_type", std::string{});
      w.odMm = wj.value("od_mm", 0.0);
      if (wj.contains("gauge_mm2"))
        w.gaugeMm2 = wj.at("gauge_mm2").get<double>();
      if (wj.contains("kg_per_m"))
        w.kgPerM = wj.at("kg_per_m").get<double>();
      w.colour = wj.value("colour", std::string{});
      w.partNumber = wj.value("part_number", std::string{});
      r.wires.push_back(std::move(w));
    }
  }
  r.sleeve = j.value("sleeve", std::string{});
  if (j.contains("fill"))
    r.fill = j.at("fill").get<double>();
  if (r.kind == RouteKind::Rigid && (r.slackPct || r.fixedLengthMm))
    throw std::runtime_error(what + ": a rigid line takes no `slack_pct` or "
                                    "`fixed_length_mm`");
  if (r.slackPct && r.fixedLengthMm)
    throw std::runtime_error(what + ": `slack_pct` or `fixed_length_mm`, "
                                    "not both");
  if ((r.slackPct && !(*r.slackPct >= 0.0)) ||
      (r.fixedLengthMm && !(*r.fixedLengthMm > 0.0)) ||
      (r.maxUnsupportedMm && !(*r.maxUnsupportedMm > 0.0)))
    throw std::runtime_error(what + ": `slack_pct` is not below 0, and "
                                    "`fixed_length_mm` and "
                                    "`max_unsupported_mm` are above 0");
  r.partId = j.at("part_id").get<uint64_t>();
  r.occurrenceId = j.at("occurrence").get<uint64_t>();
  if (j.contains("mirror_of")) { // v288
    const json& m = j.at("mirror_of");
    readctx::RefuseUnknownKeys(m, {"route", "origin_mm", "normal"},
                               "route mirror_of");
    Route::Mirror mo;
    mo.route = m.at("route").get<uint64_t>();
    mo.originMm = Vec3FromJson(m.at("origin_mm"));
    mo.normal = Vec3FromJson(m.at("normal"));
    if (mo.route == r.id || !(glm::length(mo.normal) > 1e-12))
      throw std::runtime_error(what + ": `mirror_of` names another route "
                                      "and a plane with a normal");
    r.mirrorOf = mo;
  }
  // its tree, its spans, its swivels and its wires: what no solve could build
  // from is refused here
  if (!r.segments.empty() || !r.wires.empty() || !r.spans.empty() || anySwivel)
    if (std::string why = route::ShapeRefusal(r); !why.empty())
      throw std::runtime_error(what + ": " + why);
  return r;
}

// An opening (v283, docs/assemblies/routing.md#saved-form): its panel, what
// passes through it, its clearance, shape and web.
// ---- springs (v294, docs/assemblies/README.md#springs) ---------------------

json SpringEndToJson(const SpringEnd& e) {
  json j{{"occurrence", e.at.occurrenceId}};
  if (!e.at.innerPath.empty())
    j["inner_path"] = e.at.innerPath;
  if (e.pointMm)
    j["point_mm"] = Vec3ToJson(*e.pointMm);
  else
    j["frame"] = e.at.anchor.frameId;
  return j;
}

SpringEnd SpringEndFromJson(const json& j, const std::string& what) {
  if (!j.is_object())
    throw std::runtime_error(what + " is {occurrence, inner_path?, frame | "
                                    "point_mm}");
  readctx::RefuseUnknownKeys(
      j, {"occurrence", "inner_path", "frame", "point_mm"}, what);
  SpringEnd e;
  e.at.occurrenceId = j.at("occurrence").get<uint64_t>();
  if (j.contains("inner_path"))
    e.at.innerPath = j.at("inner_path").get<std::vector<uint64_t>>();
  if (j.contains("frame") == j.contains("point_mm"))
    throw std::runtime_error(what + " is a Frame of a part (`frame`) or a "
                                    "point in its coordinates (`point_mm`), "
                                    "one of the two");
  if (j.contains("frame")) {
    e.at.anchor.frameId = j.at("frame").get<uint64_t>();
    if (e.at.anchor.frameId == 0)
      throw std::runtime_error(what + ": `frame` is a Frame feature's id, "
                                      "not 0");
  } else {
    e.pointMm = Vec3FromJson(j.at("point_mm"));
  }
  return e;
}

namespace {

double SpringNumber(const json& j, const char* key) {
  if (!j.is_number())
    throw std::runtime_error(std::string(key) + " is a number");
  return j.get<double>();
}

} // namespace

const std::vector<std::string>& SpringFieldKeys() {
  static const std::vector<std::string> keys = {"kind",
                                                "a",
                                                "b",
                                                "name",
                                                "free_length_mm",
                                                "rate_n_per_mm",
                                                "table",
                                                "preload_n",
                                                "wire_d_mm",
                                                "coil_d_mm",
                                                "coils",
                                                "damping_n_s_per_mm",
                                                "body_d_mm",
                                                "body_length_mm",
                                                "rod_d_mm",
                                                "max_length_mm",
                                                "mate",
                                                "rate_n_mm_per_rad",
                                                "free_angle_deg",
                                                "preload_n_mm",
                                                "min_angle_deg",
                                                "max_angle_deg",
                                                "material"};
  return keys;
}

void ReadSpringFields(const json& j, Spring& s) {
  if (j.contains("kind")) {
    const std::string k = j.at("kind").get<std::string>();
    const auto kind = spring::KindFromName(k);
    if (!kind)
      throw std::runtime_error("kind '" + k + "' is not one of " +
                               spring::KindList());
    s.kind = *kind;
  }
  if (j.contains("a"))
    s.a = SpringEndFromJson(j.at("a"), "end a");
  if (j.contains("b"))
    s.b = SpringEndFromJson(j.at("b"), "end b");
  if (j.contains("name"))
    s.name = j.at("name").get<std::string>();
  const auto num = [&](const char* key, double& out) {
    if (j.contains(key))
      out = j.at(key).is_null() ? 0.0 : SpringNumber(j.at(key), key);
  };
  num("free_length_mm", s.freeLengthMm);
  num("preload_n", s.preloadN);
  num("wire_d_mm", s.wireDMm);
  num("coil_d_mm", s.coilDMm);
  num("coils", s.coils);
  num("damping_n_s_per_mm", s.dampingNsPerMm);
  num("body_d_mm", s.bodyDMm);
  num("body_length_mm", s.bodyLengthMm);
  num("rod_d_mm", s.rodDMm);
  num("free_angle_deg", s.freeAngleDeg);
  num("preload_n_mm", s.preloadNmm);
  if (j.contains("mate")) {
    const json& m = j.at("mate");
    if (!m.is_number_unsigned() || m.get<uint64_t>() == 0)
      throw std::runtime_error("mate is a mate's id (list_mates)");
    s.mateId = m.get<uint64_t>();
  }
  const auto opt = [&](const char* key, std::optional<double>& out) {
    if (!j.contains(key))
      return;
    if (j.at(key).is_null())
      out.reset();
    else
      out = SpringNumber(j.at(key), key);
  };
  opt("rate_n_mm_per_rad", s.rateNmmPerRad);
  opt("min_angle_deg", s.minAngleDeg);
  opt("max_angle_deg", s.maxAngleDeg);
  if (j.contains("rate_n_per_mm")) {
    const json& r = j.at("rate_n_per_mm");
    if (r.is_null())
      s.rateNPerMm.reset();
    else
      s.rateNPerMm = SpringNumber(r, "rate_n_per_mm");
  }
  if (j.contains("max_length_mm")) {
    const json& r = j.at("max_length_mm");
    if (r.is_null())
      s.maxLengthMm.reset();
    else
      s.maxLengthMm = SpringNumber(r, "max_length_mm");
  }
  if (j.contains("table")) {
    s.table.clear();
    const json& t = j.at("table");
    if (!t.is_null()) {
      if (!t.is_array())
        throw std::runtime_error("table is [{length_mm, force_n}, ...]");
      for (const json& row : t) {
        if (!row.is_object())
          throw std::runtime_error("a table row is {length_mm, force_n}");
        readctx::RefuseUnknownKeys(row, {"length_mm", "force_n"},
                                   "spring table row");
        s.table.push_back({SpringNumber(row.at("length_mm"), "length_mm"),
                           SpringNumber(row.at("force_n"), "force_n")});
      }
    }
  }
  if (j.contains("material"))
    s.material =
        j.at("material").is_null() ? "" : j.at("material").get<std::string>();
}

json SpringToJson(const Spring& s) {
  json j;
  j["type"] = "Spring";
  j["id"] = s.id;
  j["name"] = s.name;
  j["kind"] = spring::KindName(s.kind);
  if (s.kind == SpringKind::Torsion) {
    // v298: at its mate, not between two ends.
    j["mate"] = s.mateId;
    if (s.rateNmmPerRad)
      j["rate_n_mm_per_rad"] = *s.rateNmmPerRad;
    j["free_angle_deg"] = s.freeAngleDeg;
    if (s.preloadNmm != 0.0)
      j["preload_n_mm"] = s.preloadNmm;
    if (s.minAngleDeg)
      j["min_angle_deg"] = *s.minAngleDeg;
    if (s.maxAngleDeg)
      j["max_angle_deg"] = *s.maxAngleDeg;
    j["wire_d_mm"] = s.wireDMm;
    j["coil_d_mm"] = s.coilDMm;
    j["coils"] = s.coils;
  } else {
    j["a"] = SpringEndToJson(s.a);
    j["b"] = SpringEndToJson(s.b);
  }
  if (s.kind == SpringKind::Spring) {
    j["free_length_mm"] = s.freeLengthMm;
    if (s.rateNPerMm)
      j["rate_n_per_mm"] = *s.rateNPerMm;
    if (!s.table.empty()) {
      json t = json::array();
      for (const SpringTableRow& r : s.table)
        t.push_back({{"length_mm", r.lengthMm}, {"force_n", r.forceN}});
      j["table"] = std::move(t);
    }
    if (s.preloadN != 0.0)
      j["preload_n"] = s.preloadN;
    j["wire_d_mm"] = s.wireDMm;
    j["coil_d_mm"] = s.coilDMm;
    j["coils"] = s.coils;
  } else if (s.kind == SpringKind::Damper) {
    j["damping_n_s_per_mm"] = s.dampingNsPerMm;
    j["body_d_mm"] = s.bodyDMm;
    j["body_length_mm"] = s.bodyLengthMm;
    j["rod_d_mm"] = s.rodDMm;
  }
  if (s.maxLengthMm)
    j["max_length_mm"] = *s.maxLengthMm;
  if (!s.material.empty())
    j["material"] = s.material;
  j["part_id"] = s.partId;
  j["occurrence"] = s.occurrenceId;
  return j;
}

Spring SpringFromJson(const json& j) {
  readctx::RequireTag(j, "Spring", "spring");
  std::vector<std::string> keys = SpringFieldKeys();
  for (const char* k : {"type", "id", "part_id", "occurrence"})
    keys.push_back(k);
  for (auto it = j.begin(); it != j.end(); ++it)
    if (std::find(keys.begin(), keys.end(), it.key()) == keys.end()) {
      std::string list;
      for (const std::string& k : keys)
        list += (list.empty() ? "" : ", ") + k;
      throw std::runtime_error("unknown spring key '" + it.key() +
                               "' (accepted: " + list + ")");
    }
  Spring s;
  s.id = j.at("id").get<uint64_t>();
  const std::string what = "spring " + std::to_string(s.id);
  const bool torsion = j.contains("kind") && j.at("kind").is_string() &&
                       spring::KindFromName(j.at("kind").get<std::string>()) ==
                           SpringKind::Torsion;
  if (!j.contains("kind") ||
      (torsion ? !j.contains("mate") : !j.contains("a") || !j.contains("b")))
    throw std::runtime_error(what + ": a spring states its kind and its two "
                                    "ends a and b (a torsion spring its "
                                    "mate)");
  try {
    ReadSpringFields(j, s);
  } catch (const std::exception& e) {
    throw std::runtime_error(what + ": " + e.what());
  }
  if (const std::string why = spring::Refusal(s); !why.empty())
    throw std::runtime_error(what + " ('" + s.name + "'): " + why);
  s.partId = j.at("part_id").get<uint64_t>();
  s.occurrenceId = j.at("occurrence").get<uint64_t>();
  return s;
}

json OpeningToJson(const Opening& o) {
  json j;
  j["type"] = "Opening";
  j["id"] = o.id;
  j["name"] = o.name;
  json panel = {{"occurrence", o.panelOccurrence}};
  if (!o.panelPath.empty())
    panel["inner_path"] = o.panelPath;
  if (o.panelBody != 0)
    panel["body_id"] = o.panelBody;
  j["panel"] = std::move(panel);
  json through = json::array();
  for (const OpeningThrough& t : o.through) {
    json tj;
    if (t.route != 0) {
      tj["route"] = t.route;
      if (t.branch)
        tj["branch"] = *t.branch;
    } else {
      tj["occurrence"] = t.occurrenceId;
      if (!t.innerPath.empty())
        tj["inner_path"] = t.innerPath;
    }
    through.push_back(std::move(tj));
  }
  j["through"] = std::move(through);
  if (o.clearanceMm)
    j["clearance_mm"] = *o.clearanceMm;
  if (o.shape)
    j["shape"] = opening::ShapeName(*o.shape);
  if (o.minWebMm)
    j["min_web_mm"] = *o.minWebMm;
  if (o.study != 0) // v284: over a motion study
    j["study"] = o.study;
  if (o.allowance) { // v284: a grommet or an edge trim
    json a = {{"for", opening::AllowanceName(o.allowance->kind)}};
    if (o.allowance->part != 0)
      a["part"] = o.allowance->part;
    if (o.allowance->mm)
      a["mm"] = *o.allowance->mm;
    j["allowance"] = std::move(a);
  }
  return j;
}

Opening OpeningFromJson(const json& j) {
  readctx::RequireTag(j, "Opening", "opening");
  readctx::RefuseUnknownKeys(j,
                             {"type", "id", "name", "panel", "through",
                              "clearance_mm", "shape", "min_web_mm", "study",
                              "allowance"},
                             "opening");
  Opening o;
  o.id = j.at("id").get<uint64_t>();
  o.name = j.value("name", std::string{});
  const std::string what = "opening " + std::to_string(o.id);
  const json& pj = j.at("panel");
  readctx::RefuseUnknownKeys(pj, {"occurrence", "inner_path", "body_id"},
                             what + " panel");
  o.panelOccurrence = pj.at("occurrence").get<uint64_t>();
  if (pj.contains("inner_path"))
    o.panelPath = pj.at("inner_path").get<std::vector<uint64_t>>();
  o.panelBody = pj.value("body_id", uint64_t{0});
  for (const json& tj : j.at("through")) {
    readctx::RefuseUnknownKeys(
        tj, {"route", "branch", "occurrence", "inner_path"}, what + " through");
    OpeningThrough t;
    if (tj.contains("route") == tj.contains("occurrence"))
      throw std::runtime_error(what + ": each of `through` names a `route` "
                                      "or an `occurrence`, one of them");
    if (tj.contains("route")) {
      t.route = tj.at("route").get<uint64_t>();
      if (tj.contains("branch"))
        t.branch = tj.at("branch").get<size_t>();
      if (tj.contains("inner_path"))
        throw std::runtime_error(what + ": a route takes no `inner_path`");
    } else {
      t.occurrenceId = tj.at("occurrence").get<uint64_t>();
      if (tj.contains("branch"))
        throw std::runtime_error(what + ": a part takes no `branch`");
      if (tj.contains("inner_path"))
        t.innerPath = tj.at("inner_path").get<std::vector<uint64_t>>();
    }
    o.through.push_back(std::move(t));
  }
  if (o.through.empty())
    throw std::runtime_error(what + ": nothing passes through it");
  if (j.contains("clearance_mm")) {
    o.clearanceMm = j.at("clearance_mm").get<double>();
    if (!(*o.clearanceMm >= 0.0))
      throw std::runtime_error(what + ": clearance_mm is 0 or more");
  }
  if (j.contains("shape")) {
    const std::string sh = j.at("shape").get<std::string>();
    o.shape = opening::ShapeFromName(sh);
    if (!o.shape)
      throw std::runtime_error(what + ": unknown shape '" + sh +
                               "' (expected " + opening::ShapeNames() + ")");
  }
  if (j.contains("min_web_mm")) {
    o.minWebMm = j.at("min_web_mm").get<double>();
    if (!(*o.minWebMm > 0.0))
      throw std::runtime_error(what + ": min_web_mm is over 0");
  }
  if (j.contains("study")) {
    if (!j.at("study").is_number_unsigned() ||
        j.at("study").get<uint64_t>() == 0)
      throw std::runtime_error(what + ": study is a motion study's id");
    o.study = j.at("study").get<uint64_t>();
  }
  if (j.contains("allowance")) {
    const json& aj = j.at("allowance");
    if (!aj.is_object())
      throw std::runtime_error(what + ": allowance is {for, part?, mm?}");
    readctx::RefuseUnknownKeys(aj, {"for", "part", "mm"}, what + " allowance");
    OpeningAllowance a;
    const std::string kind = aj.at("for").get<std::string>();
    const auto k = opening::AllowanceFromName(kind);
    if (!k)
      throw std::runtime_error(what + ": unknown allowance '" + kind +
                               "' (expected " + opening::AllowanceNames() +
                               ")");
    a.kind = *k;
    a.part = aj.value("part", uint64_t{0});
    if (aj.contains("mm"))
      a.mm = aj.at("mm").get<double>();
    if (std::string why = opening::AllowanceProblem(a); !why.empty())
      throw std::runtime_error(what + ": " + why);
    o.allowance = a;
  }
  return o;
}

json MotionStudyToJson(const MotionStudy& s) {
  json j;
  j["type"] = "MotionStudy";
  j["id"] = s.id;
  j["name"] = s.name;
  j["driver_mate"] = s.driverMate;
  j["driver_dof"] = MateDofToString(s.driverDof);
  if (!s.driverPath.empty())
    j["driver_path"] = s.driverPath; // v129
  WriteExpr(j, "from", s.from);
  WriteExpr(j, "to", s.to);
  WriteExpr(j, "samples", s.samples);
  j["check_clash"] = s.checkClash;
  j["clash_mode"] = s.clashMode;
  if (s.clashDeflectionMm > 0.0 || s.clashDeflectionMm.Bound())
    WriteExpr(j, "clash_deflection_mm", s.clashDeflectionMm); // v167
  if (s.configuration)
    j["configuration"] = *s.configuration; // v128; 0 = the base
  if (s.maxRefine != MotionStudy::kDefaultMaxRefine)
    j["max_refine"] = s.maxRefine; // v179; absent = the default
  if (!s.holds.empty()) {          // v289: mates held for the run
    json hs = json::array();
    for (const MotionHold& h : s.holds) {
      json hj{{"mate", h.mate},
              {"dof", MateDofToString(h.dof)},
              {"value", h.value}};
      if (!h.path.empty())
        hj["path"] = h.path;
      hs.push_back(std::move(hj));
    }
    j["holds"] = std::move(hs);
  }
  return j;
}

MotionStudy MotionStudyFromJson(const json& j) {
  readctx::RequireTag(j, "MotionStudy", "motionstudy");
  readctx::RefuseUnknownKeys(
      j,
      {"type", "id", "name", "driver_mate", "driver_dof", "driver_path", "from",
       "from_expr", "to", "to_expr", "samples", "samples_expr", "check_clash",
       "clash_mode", "clash_deflection_mm", "clash_deflection_mm_expr",
       "configuration", "max_refine", "holds"},
      "motion study");
  MotionStudy s;
  s.id = j.at("id").get<uint64_t>();
  s.name = j.value("name", std::string{});
  s.driverMate = j.at("driver_mate").get<uint64_t>();
  s.driverDof = MateDofFromString(j.at("driver_dof").get<std::string>());
  if (j.contains("driver_path")) // v129
    s.driverPath = j.at("driver_path").get<std::vector<uint64_t>>();
  (void)j.at("from"); // required, as ever
  (void)j.at("to");
  ReadExpr(j, "from", s.from);
  ReadExpr(j, "to", s.to);
  ReadExpr(j, "samples", s.samples);
  if (s.samples < 2)
    throw std::runtime_error("a motion study needs at least 2 samples");
  s.checkClash = j.value("check_clash", true);
  s.clashMode = j.value("clash_mode", std::string("mesh"));
  if (s.clashMode != "mesh" && s.clashMode != "exact")
    throw std::runtime_error("unknown motion study clash_mode '" + s.clashMode +
                             "' (expected mesh or exact)");
  if (j.contains("configuration") && !j.at("configuration").is_null())
    s.configuration = j.at("configuration").get<uint64_t>();
  if (j.contains("max_refine")) { // v179
    const json& v = j.at("max_refine");
    if (!v.is_number_integer() || v.get<int>() < 0 ||
        v.get<int>() > MotionStudy::kMaxMaxRefine)
      throw std::runtime_error("motion study '" + s.name + "': max_refine " +
                               v.dump() +
                               " is not a number of halvings from 0 to " +
                               std::to_string(MotionStudy::kMaxMaxRefine));
    s.maxRefine = v.get<int>();
  }
  for (const json& hj : j.value("holds", json::array())) { // v289
    readctx::RefuseUnknownKeys(hj, {"mate", "path", "dof", "value"},
                               "motion study hold");
    MotionHold h;
    h.mate = hj.at("mate").get<uint64_t>();
    if (hj.contains("path"))
      h.path = hj.at("path").get<std::vector<uint64_t>>();
    h.dof = MateDofFromString(hj.at("dof").get<std::string>());
    h.value = hj.at("value").get<double>();
    if (!std::isfinite(h.value))
      throw std::runtime_error("motion study '" + s.name +
                               "': a hold's value is not a finite number");
    s.holds.push_back(std::move(h));
  }
  if (j.contains("clash_deflection_mm") ||
      j.contains("clash_deflection_mm_expr")) { // v167
    ReadExpr(j, "clash_deflection_mm", s.clashDeflectionMm);
    if (const std::string why = MotionStudyDeflectionProblem(s); !why.empty())
      throw std::runtime_error("motion study '" + s.name + "': " + why);
  }
  return s;
}

namespace {
// A tooth count a relation states: written only when there is one, so one
// that is there is a whole number above 0. A 0 or a -1 read as "no teeth"
// and the save then dropped it.
int TeethOf(const json& j, const char* key) {
  if (!j.contains(key))
    return 0;
  const json& v = j.at(key);
  if (!v.is_number_integer() || v.get<int64_t>() <= 0 ||
      v.get<int64_t>() > 1000000)
    throw std::runtime_error(std::string(key) + ": " + v.dump() +
                             " is not a tooth count");
  return static_cast<int>(v.get<int64_t>());
}
} // namespace

Relation RelationFromJson(const json& j) {
  readctx::RequireTag(j, "Relation", "relation");
  readctx::RefuseUnknownKeys(j,
                             {"type",
                              "id",
                              "name",
                              "kind",
                              "terms",
                              "constant",
                              "table_2d",
                              "mate_a",
                              "mate_b",
                              "mate_a_path",
                              "mate_b_path",
                              "dof_a",
                              "dof_b",
                              "ratio",
                              "teeth_a",
                              "teeth_b",
                              "teeth_planet_sun",
                              "teeth_planet_ring",
                              "internal",
                              "thread_part",
                              "thread_feature",
                              "phase",
                              "lift",
                              "step",
                              "period_deg",
                              "start_deg",
                              "duration_deg",
                              "motion",
                              "slots",
                              "table",
                              "drives",
                              "lead",
                              "teeth",
                              "ride",
                              "profile",
                              "cam",
                              "follower",
                              "cam_body",
                              "follower_body",
                              "toward",
                              "roller",
                              "roller_phase",
                              "groove",
                              "ratio_expr",
                              "phase_expr",
                              "constant_expr",
                              "lift_expr",
                              "step_expr",
                              "period_deg_expr",
                              "start_deg_expr",
                              "duration_deg_expr"},
                             "relation");
  Relation r;
  r.id = j.at("id").get<uint64_t>();
  r.name = j.value("name", std::string{});
  r.kind = RelationKindFromString(j.at("kind").get<std::string>());
  if (r.HasTerms()) { // v171
    if (!j.contains("terms") || !j.at("terms").is_array())
      throw std::runtime_error(std::string("a ") +
                               RelationKindToString(r.kind) +
                               " relation needs its `terms`");
    for (const json& tj : j.at("terms")) {
      readctx::RefuseUnknownKeys(
          tj,
          {"mate", "path", "dof", "coefficient", "coefficient_expr", "teeth"},
          "relation term");
      RelationTerm t;
      t.mate = tj.at("mate").get<uint64_t>();
      if (tj.contains("path"))
        t.path = tj.at("path").get<std::vector<uint64_t>>();
      t.dof = MateDofFromString(tj.at("dof").get<std::string>());
      (void)tj.at("coefficient");
      ReadExpr(tj, "coefficient", t.coefficient);
      t.teeth = TeethOf(tj, "teeth");
      r.terms.push_back(std::move(t));
    }
    ReadExpr(j, "constant", r.phase);
    r.ratio = 1.0;
    if (r.TwoInputs() && r.terms.size() != 3)
      throw std::runtime_error(std::string("a ") +
                               RelationKindToString(r.kind) +
                               " relation has three terms: x, y and the "
                               "driven mate");
    if (r.kind == RelationKind::Table2D) { // v301
      if (!j.contains("table_2d") || !j.at("table_2d").is_object())
        throw std::runtime_error("a table_2d relation needs its `table_2d`");
      const json& tj = j.at("table_2d");
      readctx::RefuseUnknownKeys(
          tj, {"x", "y", "values", "periodic_x", "periodic_y"}, "table_2d");
      Relation::Table2D& t = r.table2d;
      t.x = tj.at("x").get<std::vector<double>>();
      t.y = tj.at("y").get<std::vector<double>>();
      for (const json& row : tj.at("values")) {
        if (!row.is_array() || row.size() != t.y.size())
          throw std::runtime_error(
              "table_2d: each row of values has one entry per y point");
        for (const json& v : row)
          t.values.push_back(v.get<double>());
      }
      t.periodicX = tj.value("periodic_x", false);
      t.periodicY = tj.value("periodic_y", false);
      if (std::string why = Table2DError(t); !why.empty())
        throw std::runtime_error("table_2d: " + why);
    } else if (j.contains("table_2d")) {
      throw std::runtime_error(std::string("relation: table_2d is a "
                                           "table_2d relation's; this one "
                                           "is a ") +
                               RelationKindToString(r.kind));
    }
    // v242: a stepped planet's two counts, as a pair and only on an
    // epicyclic. The coefficients above are what the solve reads; the
    // counts are what they came from, so set_relation can edit them.
    r.planetTeethSun = TeethOf(j, "teeth_planet_sun");
    r.planetTeethRing = TeethOf(j, "teeth_planet_ring");
    if ((r.planetTeethSun > 0) != (r.planetTeethRing > 0))
      throw std::runtime_error(
          "relation: teeth_planet_sun and teeth_planet_ring come as a pair; "
          "this one has only " +
          std::string(r.planetTeethSun > 0 ? "teeth_planet_sun"
                                           : "teeth_planet_ring"));
    if (r.planetTeethSun > 0 && r.kind != RelationKind::Epicyclic)
      throw std::runtime_error(
          "relation: stepped planet teeth are an epicyclic's; this one is a " +
          std::string(RelationKindToString(r.kind)));
    return r;
  }
  for (const char* k : {"teeth_planet_sun", "teeth_planet_ring"})
    if (j.contains(k))
      throw std::runtime_error(std::string("relation: ") + k +
                               " is an epicyclic's; this one is a " +
                               RelationKindToString(r.kind));
  r.mateA = j.at("mate_a").get<uint64_t>();
  r.mateB = j.at("mate_b").get<uint64_t>();
  if (j.contains("mate_a_path")) // v129
    r.mateAPath = j.at("mate_a_path").get<std::vector<uint64_t>>();
  if (j.contains("mate_b_path"))
    r.mateBPath = j.at("mate_b_path").get<std::vector<uint64_t>>();
  r.dofA = MateDofFromString(j.at("dof_a").get<std::string>());
  r.dofB = MateDofFromString(j.at("dof_b").get<std::string>());
  (void)j.at("ratio");
  ReadExpr(j, "ratio", r.ratio);
  r.teethA = TeethOf(j, "teeth_a"); // v171
  r.teethB = TeethOf(j, "teeth_b");
  // Written as a pair (what the ratio came from); one alone would be dropped.
  if ((r.teethA > 0) != (r.teethB > 0))
    throw std::runtime_error("relation: teeth_a and teeth_b come as a pair; "
                             "this one has only " +
                             std::string(r.teethA > 0 ? "teeth_a" : "teeth_b"));
  r.internal = j.value("internal", false);
  if (r.internal && r.kind != RelationKind::Gear)
    throw std::runtime_error("`internal` is a gear relation's; this one is a " +
                             std::string(RelationKindToString(r.kind)));
  r.threadPart = j.value("thread_part", uint64_t{0});
  r.threadFeature = j.value("thread_feature", uint64_t{0});
  ReadExpr(j, "phase", r.phase);
  for (const json& pt : j.value("lift", json::array())) { // v88
    if (!pt.is_array() || pt.size() != 2)
      throw std::runtime_error(
          "a cam's lift table is [[angle_deg, lift_mm], ...]");
    r.lift.emplace_back(pt.at(0).get<double>(), pt.at(1).get<double>());
  }
  if (j.contains("lift_expr")) { // v220
    const json& le = j.at("lift_expr");
    if (!le.is_array() || le.size() != r.lift.size())
      throw std::runtime_error("a cam's lift_expr is one [angle, lift] pair "
                               "of texts per lift entry; it has " +
                               std::to_string(le.is_array() ? le.size() : 0) +
                               " for " + std::to_string(r.lift.size()));
    for (const json& e : le) {
      if (!e.is_array() || e.size() != 2)
        throw std::runtime_error("a lift_expr entry is [angle, lift] texts, "
                                 "not " +
                                 e.dump());
      r.liftExpr.push_back({ExprTextFromJson(e[0], "lift_expr"),
                            ExprTextFromJson(e[1], "lift_expr")});
    }
  }
  // A ride is part of a toothed freewheel's statement: written only with
  // its teeth, and refused without them -- read alone it was skipped, and
  // the save dropped it.
  if (j.contains("ride") && !(j.value("teeth", 0) > 0))
    throw std::runtime_error("a relation's `ride` comes with its `teeth` "
                             "(a whole number above 0)");
  if (j.contains("teeth") &&
      !(j.at("teeth").is_number_integer() && j.at("teeth").get<int64_t>() > 0))
    throw std::runtime_error("teeth: " + j.at("teeth").dump() +
                             " is not a whole number above 0");
  if (r.teeth > 0 || j.contains("teeth")) { // v105
    r.teeth = j.value("teeth", 0);
    if (j.contains("ride")) {
      const json& ride = j.at("ride");
      readctx::RefuseUnknownKeys(ride, {"amount", "mate", "dof"},
                                 "relation ride");
      r.rideAmount = ride.at("amount").get<double>();
      // A mate's id, whole and above 0: -0 read as 0, no ride, and the
      // save dropped it.
      if (!readctx::IsWhole(ride.at("mate")) ||
          ride.at("mate").get<uint64_t>() == 0)
        throw std::runtime_error("relation ride: mate " +
                                 ride.at("mate").dump() +
                                 " is not a mate's id");
      r.rideMate = ride.at("mate").get<uint64_t>();
      r.rideDof = MateDofFromString(ride.at("dof").get<std::string>());
    }
  }
  if (r.kind == RelationKind::Intermittent) { // v174
    for (const char* k : {"step", "start_deg", "duration_deg", "motion"})
      if (!j.contains(k))
        throw std::runtime_error(
            std::string("an intermittent relation needs `") + k + "`");
    Relation::Intermittent& im = r.intermittent;
    ReadExpr(j, "step", im.step);
    ReadExpr(j, "period_deg", im.periodDeg);
    ReadExpr(j, "start_deg", im.startDeg);
    ReadExpr(j, "duration_deg", im.durationDeg);
    im.slots = IntermittentMotionFromJson(j);
    im.table = IntermittentTableOf(j);
  }
  if (j.contains("profile")) { // v198
    if (r.kind != RelationKind::Cam)
      throw std::runtime_error("`profile` is a cam relation's; this one is a " +
                               std::string(RelationKindToString(r.kind)));
    const json& pj = j.at("profile");
    readctx::RefuseUnknownKeys(pj, {"part", "feature"}, "relation profile");
    r.profilePart = pj.at("part").get<uint64_t>();
    r.profileFeature = pj.at("feature").get<uint64_t>();
  }
  for (const char* k : {"cam", "follower", "cam_body", "follower_body",
                        "toward", "roller", "roller_phase", "groove"})
    if (j.contains(k) && r.kind != RelationKind::Contact)
      throw std::runtime_error(std::string("`") + k +
                               "` is a contact relation's; this one is a " +
                               RelationKindToString(r.kind));
  if (r.kind == RelationKind::Contact) { // v197
    r.camOccurrence = j.value("cam", uint64_t{0});
    r.followerOccurrence = j.value("follower", uint64_t{0});
    r.camBody = j.value("cam_body", uint64_t{0});
    r.followerBody = j.value("follower_body", uint64_t{0});
    if (!j.contains("toward"))
      throw std::runtime_error(
          "a contact relation needs `toward` (positive or negative)");
    const std::string t = j.at("toward").get<std::string>();
    if (t != "positive" && t != "negative")
      throw std::runtime_error("a contact relation's toward is '" + t +
                               "'; it is positive or negative");
    r.toward = t == "positive" ? 1 : -1;
    if (j.contains("roller_phase") && !j.contains("roller"))
      throw std::runtime_error(
          "a contact relation's `roller_phase` belongs with its `roller`");
    r.rollerMate = j.value("roller", uint64_t{0});
    r.rollerPhase = j.value("roller_phase", 0.0);
    if (j.contains("groove")) {
      const auto& g = j.at("groove");
      if (!g.is_object() || !g.contains("a") || !g.contains("b") ||
          !g.at("a").is_number() || !g.at("b").is_number())
        throw std::runtime_error("a contact relation's `groove` is {a, b}: "
                                 "the pose it was made in; got " +
                                 g.dump());
      readctx::RefuseUnknownKeys(g, {"a", "b"}, "contact relation groove");
      r.grooved = true;
      r.grooveA = g.at("a").get<double>();
      r.grooveB = g.at("b").get<double>();
    }
  }
  if (r.kind == RelationKind::Freewheel ||
      r.kind == RelationKind::Click) { // v104: the direction is required
    if (!j.contains("drives"))
      throw std::runtime_error(
          "a freewheel relation needs `drives` (positive or negative)");
    r.drives = FreewheelDrivesFromString(j.at("drives").get<std::string>());
    r.lead = j.value("lead", 0.0);
  }
  return r;
}

// ---- Motion result (v153, binary v154) -------------------------------------
// Saved beside its study (motion/<id>-<slug>.result.json and .result.bin)
// with the input hash that produced it: a reopened project's run of the same
// inputs is answered from it (docs/simulation/README.md#studies-as-jobs).
// Everything the table, the scrub, the export and the RPCs read; each
// placement a matrix of 16 f64 in the .bin, column by column (a v153 file
// held them inline).

namespace {

glm::dmat4 Mat4FromJson(const json& j) {
  if (!j.is_array() || j.size() != 16)
    throw std::runtime_error("motion result: a placement is not 16 numbers");
  glm::dmat4 m(1.0);
  for (int c = 0; c < 4; ++c)
    for (int r = 0; r < 4; ++r)
      m[c][r] = j.at(c * 4 + r).get<double>();
  return m;
}

json ClashToJson(const motion::Clash& c) {
  json j = {{"a", c.a},
            {"b", c.b},
            {"a_name", c.aName},
            {"b_name", c.bName},
            {"within_min", Vec3ToJson(c.withinMin)},
            {"within_max", Vec3ToJson(c.withinMax)}};
  if (c.aInner != 0)
    j["a_inner"] = c.aInner;
  if (c.bInner != 0)
    j["b_inner"] = c.bInner;
  if (c.rigid)
    j["rigid"] = true;
  if (c.known)
    j["overlap"] = {{"volume", c.volume},
                    {"centroid", Vec3ToJson(c.centroid)},
                    {"bbox_min", Vec3ToJson(c.bboxMin)},
                    {"bbox_max", Vec3ToJson(c.bboxMax)}};
  return j;
}

// v159: a press fit the run relieved (docs/tolerances/README.md#press-fits).
json PressFitToJson(const motion::PressFit& f) {
  json j = {{"a", f.a},
            {"b", f.b},
            {"a_name", f.aName},
            {"b_name", f.bName},
            {"fit", f.fit},
            {"interference_mm", f.interference},
            {"max_interference_mm", f.maxInterference},
            {"volume_mm3", f.volume}};
  if (f.aInner != 0)
    j["a_inner"] = f.aInner;
  if (f.bInner != 0)
    j["b_inner"] = f.bInner;
  return j;
}

motion::PressFit PressFitFromJson(const json& j) {
  motion::PressFit f;
  f.a = j.at("a").get<uint64_t>();
  f.b = j.at("b").get<uint64_t>();
  f.aInner = j.value("a_inner", uint64_t{0});
  f.bInner = j.value("b_inner", uint64_t{0});
  f.aName = j.value("a_name", std::string{});
  f.bName = j.value("b_name", std::string{});
  f.fit = j.at("fit").get<std::string>();
  f.interference = j.at("interference_mm").get<double>();
  f.maxInterference = j.at("max_interference_mm").get<double>();
  f.volume = j.at("volume_mm3").get<double>();
  return f;
}

motion::Clash ClashFromJson(const json& j) {
  motion::Clash c;
  c.a = j.at("a").get<uint64_t>();
  c.b = j.at("b").get<uint64_t>();
  c.aInner = j.value("a_inner", uint64_t{0});
  c.bInner = j.value("b_inner", uint64_t{0});
  c.aName = j.value("a_name", std::string{});
  c.bName = j.value("b_name", std::string{});
  c.rigid = j.value("rigid", false);
  if (j.contains("within_min"))
    c.withinMin = Vec3FromJson(j.at("within_min"));
  if (j.contains("within_max"))
    c.withinMax = Vec3FromJson(j.at("within_max"));
  if (j.contains("overlap")) {
    const json& o = j.at("overlap");
    c.known = true;
    c.volume = o.value("volume", 0.0);
    c.centroid = Vec3FromJson(o.at("centroid"));
    c.bboxMin = Vec3FromJson(o.at("bbox_min"));
    c.bboxMax = Vec3FromJson(o.at("bbox_max"));
  }
  return c;
}

} // namespace

json MotionResultToJson(const motion::Result& r) {
  // The placements go to the .result.bin (v154): each distinct matrix once
  // in `placements`, 16 f64 column by column -- a pose is the model's, which
  // is double (docs/conventions.md#the-model-is-double) -- and each sample's
  // poses as indices into it. Most occurrences hold still through a run,
  // and one that does is one matrix, not one a sample. Distinct by bits, so
  // the table gives back exactly what was written.
  ResultArrayWriter w;
  std::map<std::array<std::uint64_t, 16>, int> seen;
  std::vector<double> table;
  const auto placements = [&](const std::vector<const glm::dmat4*>& ms) {
    std::vector<int> indices;
    indices.reserve(ms.size());
    for (const glm::dmat4* m : ms) {
      std::array<std::uint64_t, 16> bits;
      for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row)
          bits[c * 4 + row] = std::bit_cast<std::uint64_t>((*m)[c][row]);
      const auto [it, added] =
          seen.emplace(bits, static_cast<int>(table.size() / 16));
      if (added)
        for (int c = 0; c < 4; ++c)
          for (int row = 0; row < 4; ++row)
            table.push_back((*m)[c][row]);
      indices.push_back(it->second);
    }
    return w.Index(indices);
  };
  json samples = json::array();
  for (const motion::Sample& s : r.samples) {
    json occurrences = json::array();
    std::vector<const glm::dmat4*> worlds;
    for (const auto& [id, m] : s.worlds) {
      occurrences.push_back(id);
      worlds.push_back(&m);
    }
    json sj = {{"t", s.t},
               {"value", s.value},
               {"solved", s.solved},
               {"worlds",
                {{"occurrences", std::move(occurrences)},
                 {"world", placements(worlds)}}}};
    if (s.erroredMates != 0)
      sj["errored_mates"] = s.erroredMates;
    if (s.residualMm != 0.0)
      sj["residual_mm"] = s.residualMm;
    if (!s.leaves.empty()) {
      json leaves = json::array();
      std::vector<const glm::dmat4*> leafWorlds;
      for (const motion::Sample::LeafWorld& l : s.leaves) {
        leaves.push_back({{"root", l.root}, {"occurrence", l.occurrence}});
        leafWorlds.push_back(&l.world);
      }
      sj["leaves"] = std::move(leaves);
      sj["leaf_world"] = placements(leafWorlds);
    }
    if (!s.clashes.empty()) {
      json clashes = json::array();
      for (const motion::Clash& c : s.clashes)
        clashes.push_back(ClashToJson(c));
      sj["clashes"] = std::move(clashes);
    }
    if (!s.touching.empty()) { // v180: a mesh check's seated pairs
      json touching = json::array();
      for (const motion::Touch& t : s.touching) {
        json tj = {
            {"a", t.a}, {"b", t.b}, {"a_name", t.aName}, {"b_name", t.bName}};
        if (t.aInner != 0)
          tj["a_inner"] = t.aInner;
        if (t.bInner != 0)
          tj["b_inner"] = t.bInner;
        touching.push_back(std::move(tj));
      }
      sj["touching"] = std::move(touching);
    }
    if (!s.unknownContacts.empty()) {
      json unknown = json::array();
      for (const motion::UnknownContact& u : s.unknownContacts) {
        json uj = {{"a", u.a},
                   {"b", u.b},
                   {"a_name", u.aName},
                   {"b_name", u.bName},
                   {"reason", u.reason}};
        if (u.aInner != 0)
          uj["a_inner"] = u.aInner;
        if (u.bInner != 0)
          uj["b_inner"] = u.bInner;
        unknown.push_back(std::move(uj));
      }
      sj["unknown_contacts"] = std::move(unknown);
    }
    if (s.refined)
      sj["refined"] = true; // v179
    if (const auto& b = s.branchJump) {
      json bj = {{"mate", b->mate},         {"name", b->name},
                 {"rotation", b->rotation}, {"jump", b->jump},
                 {"expected", b->expected}, {"at", b->atValue},
                 {"step", b->stepValue}};
      if (!b->path.empty())
        bj["path"] = b->path;
      sj["branch_jump"] = std::move(bj); // v179
    }
    if (!s.mates.empty()) {
      json mates = json::array();
      for (const motion::Sample::MateValue& m : s.mates) {
        json mj = {{"mate", m.mate},
                   {"rotation", m.rotation},
                   {"offset", m.offset},
                   {"turns", m.turns},
                   {"slides", m.slides}};
        if (!m.path.empty())
          mj["path"] = m.path;
        if (!m.name.empty())
          mj["name"] = m.name;
        mates.push_back(std::move(mj));
      }
      sj["mates"] = std::move(mates);
    }
    samples.push_back(std::move(sj));
  }
  json out = {{"samples", std::move(samples)},
              {"pairs_rigid", r.pairsRigid},
              {"pairs_rigid_checked", r.pairsRigidChecked},
              {"rigid_checked_at", r.rigidCheckedAt},
              {"clean", r.clean},
              {"worst_sample", r.worstSample},
              {"deflection_mm", r.deflectionMm},
              {"pairs_cached", r.pairsCached},
              {"pairs_repeated", r.pairsRepeated},
              {"pairs_unknown", r.pairsUnknown},
              {"checked_clashes", r.checkedClashes},
              {"pairs_checked", r.pairsChecked},
              {"seconds", r.seconds},
              {"cancelled", r.cancelled}};
  if (r.refinedSamples != 0)
    out["refined_samples"] = r.refinedSamples; // v179
  if (r.branchJumps != 0)
    out["branch_jumps"] = r.branchJumps; // v179
  if (!r.error.empty())
    out["error"] = r.error;
  if (r.stoppedBy) { // v218: a follower reached its limit
    const motion::Result::LimitStop& l = *r.stoppedBy;
    json sj{{"mate", l.mate},
            {"name", l.name},
            {"value", assembly::RangedValueName(l.value)},
            {"limit", l.bound},
            {"at", l.atValue},
            {"sample", l.sample}};
    if (!l.path.empty())
      sj["path"] = l.path;
    out["stopped_by"] = std::move(sj);
  }
  if (!r.pressFits.empty()) {
    json fits = json::array();
    for (const motion::PressFit& f : r.pressFits)
      fits.push_back(PressFitToJson(f));
    out["press_fits"] = std::move(fits);
  }
  if (r.inputHash != 0)
    out["input_hash"] = inputhash::Hex(r.inputHash);
  out["placements"] = w.F64(table);
  out[kResultData] = w.Take();
  out["bin_bytes"] = out[kResultData].get_binary().size();
  return out;
}

motion::Result MotionResultFromJson(const json& j) {
  motion::Result r;
  const ResultArrayReader bin(j, "motion result");
  // The distinct placements, and `count` of them named by indices (v154).
  std::vector<double> table;
  if (j.contains("placements")) {
    table = bin.Reals(j.at("placements"), "placements");
    if (table.size() % 16 != 0)
      throw std::runtime_error(
          "motion result: placements is not a whole number of matrices");
  }
  const auto placements = [&](const json& ref, size_t count, const char* name) {
    const std::vector<int> indices = bin.Indices(ref, name);
    if (indices.size() != count)
      throw std::runtime_error("motion result: " + std::string(name) +
                               " names " + std::to_string(indices.size()) +
                               " placements for " + std::to_string(count));
    std::vector<glm::dmat4> out(count, glm::dmat4(1.0));
    for (size_t i = 0; i < count; ++i) {
      const int k = indices[i];
      if (k < 0 || static_cast<size_t>(k) >= table.size() / 16)
        throw std::runtime_error("motion result: " + std::string(name) +
                                 " names placement " + std::to_string(k) +
                                 " of " + std::to_string(table.size() / 16));
      for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row)
          out[i][c][row] = table[k * 16 + c * 4 + row];
    }
    return out;
  };
  for (const json& sj : j.at("samples")) {
    motion::Sample s;
    s.t = sj.at("t").get<double>();
    s.value = sj.at("value").get<double>();
    s.solved = sj.value("solved", true);
    s.erroredMates = sj.value("errored_mates", 0);
    s.residualMm = sj.value("residual_mm", 0.0);
    const json worlds = sj.value("worlds", json::array());
    if (worlds.is_object()) {
      const auto ids = worlds.at("occurrences").get<std::vector<uint64_t>>();
      const auto ms = placements(worlds.at("world"), ids.size(), "worlds");
      for (size_t i = 0; i < ids.size(); ++i)
        s.worlds.emplace_back(ids[i], ms[i]);
    } else {
      for (const json& wj : worlds) // v153: inline
        s.worlds.emplace_back(wj.at("occurrence").get<uint64_t>(),
                              Mat4FromJson(wj.at("world")));
    }
    const json leaves = sj.value("leaves", json::array());
    std::vector<glm::dmat4> leafWorlds;
    if (sj.contains("leaf_world"))
      leafWorlds = placements(sj.at("leaf_world"), leaves.size(), "leaves");
    for (size_t i = 0; i < leaves.size(); ++i) {
      const json& lj = leaves[i];
      s.leaves.push_back(
          {lj.at("root").get<uint64_t>(), lj.at("occurrence").get<uint64_t>(),
           leafWorlds.empty() ? Mat4FromJson(lj.at("world")) : leafWorlds[i]});
    }
    for (const json& cj : sj.value("clashes", json::array()))
      s.clashes.push_back(ClashFromJson(cj));
    for (const json& tj : sj.value("touching", json::array())) {
      motion::Touch t;
      t.a = tj.at("a").get<uint64_t>();
      t.b = tj.at("b").get<uint64_t>();
      t.aName = tj.value("a_name", std::string{});
      t.bName = tj.value("b_name", std::string{});
      t.aInner = tj.value("a_inner", uint64_t{0});
      t.bInner = tj.value("b_inner", uint64_t{0});
      s.touching.push_back(std::move(t));
    }
    for (const json& uj : sj.value("unknown_contacts", json::array())) {
      motion::UnknownContact u;
      u.a = uj.at("a").get<uint64_t>();
      u.b = uj.at("b").get<uint64_t>();
      u.aName = uj.value("a_name", std::string{});
      u.bName = uj.value("b_name", std::string{});
      u.reason = uj.value("reason", u.reason);
      u.aInner = uj.value("a_inner", uint64_t{0});
      u.bInner = uj.value("b_inner", uint64_t{0});
      s.unknownContacts.push_back(std::move(u));
    }
    s.refined = sj.value("refined", false);
    if (sj.contains("branch_jump")) {
      const json& bj = sj.at("branch_jump");
      motion::Sample::BranchJump b;
      b.mate = bj.at("mate").get<uint64_t>();
      b.name = bj.value("name", std::string{});
      b.rotation = bj.value("rotation", true);
      b.jump = bj.value("jump", 0.0);
      b.expected = bj.value("expected", 0.0);
      b.atValue = bj.value("at", 0.0);
      b.stepValue = bj.value("step", 0.0);
      b.path = bj.value("path", std::vector<uint64_t>{});
      s.branchJump = std::move(b);
    }
    for (const json& mj : sj.value("mates", json::array())) {
      motion::Sample::MateValue m;
      m.mate = mj.at("mate").get<uint64_t>();
      m.rotation = mj.value("rotation", 0.0);
      m.offset = mj.value("offset", 0.0);
      m.turns = mj.value("turns", false);
      m.slides = mj.value("slides", false);
      m.path = mj.value("path", std::vector<uint64_t>{});
      m.name = mj.value("name", std::string{});
      s.mates.push_back(std::move(m));
    }
    r.samples.push_back(std::move(s));
  }
  r.pairsRigid = j.value("pairs_rigid", size_t{0});
  r.pairsRigidChecked = j.value("pairs_rigid_checked", size_t{0});
  r.rigidCheckedAt = j.value("rigid_checked_at", -1);
  r.clean = j.value("clean", true);
  r.worstSample = j.value("worst_sample", size_t{0});
  r.deflectionMm = j.value("deflection_mm", 0.0);
  r.pairsCached = j.value("pairs_cached", size_t{0});
  r.pairsRepeated = j.value("pairs_repeated", size_t{0});
  r.pairsUnknown = j.value("pairs_unknown", size_t{0});
  r.checkedClashes = j.value("checked_clashes", false);
  r.pairsChecked = j.value("pairs_checked", size_t{0});
  r.seconds = j.value("seconds", 0.0);
  r.cancelled = j.value("cancelled", false);
  r.refinedSamples = j.value("refined_samples", size_t{0});
  r.branchJumps = j.value("branch_jumps", size_t{0});
  r.error = j.value("error", std::string{});
  if (j.contains("stopped_by")) {
    const json& sj = j.at("stopped_by");
    motion::Result::LimitStop l;
    l.mate = sj.at("mate").get<uint64_t>();
    l.name = sj.value("name", std::string{});
    const std::string v = sj.at("value").get<std::string>();
    bool known = false;
    for (RangedValue rv : {RangedValue::Rotation, RangedValue::Offset,
                           RangedValue::Dx, RangedValue::Dy, RangedValue::Cone})
      if (v == assembly::RangedValueName(rv)) {
        l.value = rv;
        known = true;
      }
    if (!known)
      throw std::runtime_error("motion result: stopped_by value '" + v +
                               "' (accepted: rotation, offset, dx, dy, cone)");
    l.bound = sj.at("limit").get<double>();
    l.atValue = sj.at("at").get<double>();
    l.sample = sj.at("sample").get<size_t>();
    l.path = sj.value("path", std::vector<uint64_t>{});
    r.stoppedBy = std::move(l);
  }
  for (const json& fj : j.value("press_fits", json::array()))
    r.pressFits.push_back(PressFitFromJson(fj));
  if (j.contains("input_hash") &&
      !inputhash::FromHex(j.at("input_hash").get<std::string>(), r.inputHash))
    throw std::runtime_error("motion result: input_hash " +
                             j.at("input_hash").dump() +
                             " is not 0x and 16 hex digits");
  if (r.worstSample >= std::max<size_t>(r.samples.size(), 1))
    throw std::runtime_error("motion result: worst_sample " +
                             std::to_string(r.worstSample) + " of " +
                             std::to_string(r.samples.size()) + " samples");
  return r;
}

json AssemblyCutToJson(const AssemblyCut& c) {
  json j;
  j["type"] = "AssemblyCut";
  j["id"] = c.id;
  j["name"] = c.name;
  j["kind"] = assemblycut::KindName(c.kind);
  if (c.on != 0)
    j["on"] = c.on;
  j["plane"] = {{"origin", Vec3ToJson(c.plane.origin)},
                {"normal", Vec3ToJson(c.plane.normal)},
                {"x_dir", Vec3ToJson(c.plane.xDir)}};
  if (c.kind == AssemblyCutKind::Extrude) {
    json loops = json::array();
    for (const opening::Loop& l : c.profile) {
      if (l.circle) {
        loops.push_back(
            {{"circle",
              {{"center", {l.center.x, l.center.y}}, {"radius", l.radius}}}});
      } else {
        json pts = json::array();
        for (const glm::dvec2& q : l.points)
          pts.push_back({q.x, q.y});
        loops.push_back({{"points", std::move(pts)}});
      }
    }
    j["profile"] = std::move(loops);
  } else {
    j["diameter_mm"] = c.holeDiameterMm;
    if (!c.fitThread.empty())
      j["fit"] = {{"thread", c.fitThread}, {"kind", c.fitKind}};
    json pts = json::array();
    for (const glm::dvec2& q : c.points)
      pts.push_back({q.x, q.y});
    j["points"] = std::move(pts);
  }
  if (c.throughAll) {
    j["through_all"] = true;
    if (c.bothSides)
      j["both_sides"] = true;
  } else {
    j["depth_mm"] = c.depthMm;
  }
  if (!c.targets.empty())
    j["targets"] = c.targets;
  return j;
}

AssemblyCut AssemblyCutFromJson(const json& j) {
  readctx::RequireTag(j, "AssemblyCut", "assembly cut");
  readctx::RefuseUnknownKeys(
      j,
      {"type", "id", "name", "kind", "on", "plane", "profile", "diameter_mm",
       "fit", "points", "through_all", "both_sides", "depth_mm", "targets"},
      "assembly cut");
  AssemblyCut c;
  c.id = j.at("id").get<uint64_t>();
  c.name = j.value("name", std::string{});
  const std::string what = "assembly cut " + std::to_string(c.id);
  const std::string kind = j.at("kind").get<std::string>();
  if (!assemblycut::KindFromName(kind, c.kind))
    throw std::runtime_error(what + ": unknown kind '" + kind +
                             "' (expected extrude or hole)");
  c.on = IdField(j, "on", false);
  const json& pj = j.at("plane");
  readctx::RefuseUnknownKeys(pj, {"origin", "normal", "x_dir"},
                             what + " plane");
  c.plane.origin = Vec3FromJson(pj.at("origin"));
  c.plane.normal = Vec3FromJson(pj.at("normal"));
  c.plane.xDir = Vec3FromJson(pj.at("x_dir"));
  const auto uv = [](const json& q) {
    RequireArrayOf(q, 2, "[u, v]");
    return glm::dvec2(q.at(0).get<double>(), q.at(1).get<double>());
  };
  if (j.contains("profile"))
    for (const json& lj : j.at("profile")) {
      readctx::RefuseUnknownKeys(lj, {"circle", "points"}, what + " profile");
      opening::Loop l;
      if (lj.contains("circle") == lj.contains("points"))
        throw std::runtime_error(
            what + ": a profile loop is a `circle` or `points`, one of them");
      if (lj.contains("circle")) {
        const json& k = lj.at("circle");
        readctx::RefuseUnknownKeys(k, {"center", "radius"}, what + " circle");
        l.circle = true;
        l.center = uv(k.at("center"));
        l.radius = k.at("radius").get<double>();
      } else {
        for (const json& q : lj.at("points"))
          l.points.push_back(uv(q));
      }
      c.profile.push_back(std::move(l));
    }
  c.holeDiameterMm = j.value("diameter_mm", 0.0);
  if (j.contains("fit")) {
    const json& fj = j.at("fit");
    readctx::RefuseUnknownKeys(fj, {"thread", "kind"}, what + " fit");
    c.fitThread = fj.at("thread").get<std::string>();
    c.fitKind = fj.at("kind").get<std::string>();
  }
  if (j.contains("points"))
    for (const json& q : j.at("points"))
      c.points.push_back(uv(q));
  if (j.contains("through_all") == j.contains("depth_mm"))
    throw std::runtime_error(what +
                             ": it goes through_all or depth_mm, one of them");
  c.throughAll = j.value("through_all", false);
  if (j.contains("through_all") && !c.throughAll)
    throw std::runtime_error(what + ": through_all is written only as true");
  c.bothSides = j.value("both_sides", false);
  c.depthMm = j.value("depth_mm", 0.0);
  if (j.contains("targets")) {
    const json& ids = j.at("targets");
    if (!ids.is_array())
      throw std::runtime_error(what + ": targets is a list of ids, not " +
                               ids.type_name());
    for (const json& t : ids) {
      if (!readctx::IsWhole(t))
        throw std::runtime_error(what + ": targets: " + t.dump() +
                                 " is not an id");
      c.targets.push_back(t.get<uint64_t>());
    }
  }
  if (const std::string why = assemblycut::Refusal(c); !why.empty())
    throw std::runtime_error(what + ": " + why);
  return c;
}

} // namespace DocumentIO
