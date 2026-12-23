// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/ImportFeature.h"
#include "remote/AnswerReadBack.h"
#include "remote/ApiVersion.h"
#include "remote/ElementQuery.h"
#include "remote/FeatureReports.h"
#include "remote/InspectionContracts.h"
#include "remote/RefusalLog.h"
#include "remote/RemoteCatalog.h"
#include "remote/RemoteServer.h"
#include "remote/results/ProjectResults.h"
#include "ui/OpeningActions.h"
#include "ui/SimRunActions.h"

#include "remote/InstanceRegistry.h"

#include <Standard_ConstructionError.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>

#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "cad/FaceSelector.h"
#include "cad/MeshExport.h"
#include "cad/OccPatches.h"
#include "cad/OccSignals.h"
#include "common/Logger.h"
#include "common/Platform.h"
#include "common/RuntimePaths.h"
#include "core/Angles.h"
#include "core/Conventions.h"
#include "core/Expression.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/Opening.h"
#include "core/drawing/DrawingExport.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/WormFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/Checkpoints.h"
#include "core/io/CrashReports.h"
#include "core/io/GitVault.h"
#include "core/io/Keymap.h"
#include "core/io/RecognitionJson.h"
#include "core/io/Serialization.h"
#include "core/io/Settings.h"
#include "core/sketch/SketchSolver.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteAssemblyCuts.h"
#include "remote/RemoteCam.h"
#include "remote/RemoteCheckModel.h"
#include "remote/RemoteConfigurations.h"
#include "remote/RemoteContact.h"
#include "remote/RemoteDrawings.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteMeasure.h"
#include "remote/RemoteModeling.h"
#include "remote/RemoteMotion.h"
#include "remote/RemotePrint.h"
#include "remote/RemotePrintFit.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteReactions.h"
#include "remote/RemoteRequirements.h"
#include "remote/RemoteRouting.h"
#include "remote/RemoteSheetMetal.h"
#include "remote/RemoteSimulation.h"
#include "remote/RemoteSources.h"
#include "remote/RemoteSprings.h"
#include "remote/RemoteTemplates.h"
#include "remote/RemoteTube.h"
#include "remote/ReturnsCheck.h"
#include "remote/RpcContract.h"
#include "remote/RpcErrors.h"
#include "remote/RpcParams.h"
#include "remote/results/DispatchResults.h"
#include "ui/TemplateActions.h"

#include "core/LightRig.h"
#include "core/fem/Calculix.h" // FindCalculix, for ping's features
#include "render/Camera.h"
#include "render/FrameTimer.h"
#include "render/GpuDiagnostics.h"
#include "render/MeshRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/RenderSheet.h"
#include "render/Screenshot.h"
#include "ui/AppActionsInternal.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/CamJobs.h"
#include "ui/Commands.h" // ActiveContext (get_keymap)
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/MotionActions.h" // FfmpegPath, for ping's features
#include "ui/PreviewFeature.h"
#include "ui/ProjectActions.h"
#include "ui/RendererSync.h"
#include "ui/RouteActions.h"
#include "ui/SelectionPipeline.h" // ResolveFaceItem (U1b)
#include "ui/SettingsWindow.h"    // ApplySettings / the save debounce
#include "ui/Shutter.h"
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // FaceElementRef
#include "ui/SpringActions.h"
#include "ui/VariableActions.h"
#include "ui/ViewActions.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <thread>

#include "imgui.h"
#ifdef HAVE_TEST_ENGINE
#include "imgui_te_context.h"
#include "imgui_te_engine.h"
#endif

#include <cstdlib>
#include <cstring>
#include <exception>
#ifndef _WIN32
#include <unistd.h> // debug_crash sigpipe
#endif

using nlohmann::json;

#include "remote/MethodFind.h"
#include "remote/RemoteServerInternal.h"

// Deciding what an RPC MEANS: the server's own methods, the part-tab gate, and
// the routing to the domain modules that own everything else.
//
// What gates a method is the `flags` column of its MethodDoc row, next to its
// handler -- docs/architecture.md#the-remote-json-rpc. These are members of
// RemoteServer, defined across several translation units.

// RemoteHelpers.h already has this one. Defining a second, non-inline copy at
// global scope made a STRONG symbol that collides with the inline one in
// SerializationInternal.h -- which ELF resolves silently in favour of the
// strong definition and PE/COFF refuses outright, so it only ever failed on
// the Windows cross build.
using remote::Vec3ToJson;

// render_still's `outlines`: a bool, or refused -- nlohmann's own message
// for a string here is a type error naming no parameter.
[[nodiscard]] static bool StillOutlinesParam(const remote::RpcParams& p) {
  if (!p.contains("outlines"))
    return true;
  const json& v = p["outlines"];
  if (!v.is_boolean())
    throw std::runtime_error("outlines is true or false; got " + v.dump());
  return v.get<bool>();
}
// The camera `cam` moved as set_camera's params say (target, eye, direction,
// up, distance: in that order, each optional; fov_deg moves nothing), or a
// refusal: set_camera, and the `camera` of a render_still sub-frame.
[[nodiscard]] static Camera CameraMoved(Camera cam,
                                        const remote::RpcParams& p) {
  // Checked before anything moves. 1e308 narrowed to float is infinity,
  // and the camera answered a NaN position as nulls.
  float distance = 0.0f;
  if (p.contains("distance")) {
    const double d = p.at("distance").get<double>();
    if (!(d > 0.0) || d > 1e9)
      throw std::runtime_error("distance must be positive and at most 1e9 "
                               "mm; got " +
                               p.at("distance").dump());
    distance = static_cast<float>(d);
  }
  if (p.contains("fov_deg")) {
    const double fov = p.at("fov_deg").get<double>();
    if (!(fov >= Camera::kMinFovDegrees && fov <= Camera::kMaxFovDegrees))
      throw std::runtime_error(
          std::format("fov_deg is the vertical field of view, {} to {} "
                      "degrees ({} is the default lens); got {}",
                      Camera::kMinFovDegrees, Camera::kMaxFovDegrees,
                      Camera::kDefaultFovDegrees, p.at("fov_deg").dump()));
    // The eye stays: the lens is what changes.
    cam.SetFOV(static_cast<float>(fov));
  }
  // The camera is float; a value past its range is refused, never
  // narrowed to infinity (a NaN camera answered with nulls before).
  auto vec3 = [](const json& a, const char* what) {
    const glm::dvec3 v = remote::Vec3Param(a, what);
    for (int i = 0; i < 3; i++)
      if (std::abs(v[i]) > 1e9)
        throw std::runtime_error(std::string("'") + what +
                                 "' is out of the camera's range: " + a.dump() +
                                 " (each within 1e9 mm)");
    return glm::vec3(v);
  };
  for (const char* key : {"up", "target", "eye", "direction"})
    if (p.contains(key))
      (void)vec3(p[key], key);
  // An `up` within 1 degree of the line of sight fixes no roll: the view
  // comes back at whatever roll the cross product's rounding picks. Checked
  // against the direction this call ends up looking along, before anything
  // moves, so a refused call leaves the camera where it was.
  if (p.contains("up")) {
    const glm::vec3 up = vec3(p["up"], "up");
    if (glm::length(up) < 1e-9f)
      throw std::runtime_error("up must be non-zero");
    const glm::vec3 target =
        p.contains("target") ? vec3(p["target"], "target") : cam.GetTarget();
    // Toward the camera, as `direction` is: the last of eye/direction wins.
    glm::vec3 back = -cam.GetForward();
    if (p.contains("eye"))
      back = vec3(p["eye"], "eye") - target;
    if (p.contains("direction"))
      back = vec3(p["direction"], "direction");
    if (glm::length(back) > 1e-9f) {
      const double c = std::abs(glm::dot(glm::normalize(glm::dvec3(up)),
                                         glm::normalize(glm::dvec3(back))));
      const double deg = angles::ToDegrees(std::acos(std::min(1.0, c)));
      if (deg < 1.0) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.3g", deg);
        throw std::runtime_error(
            std::string("up is ") + buf +
            " degrees from the view direction (eye to target); it must be "
            "at least 1 degree away to set the roll. Pass an up "
            "perpendicular to the line of sight: world Y when looking "
            "along Z, world Z otherwise");
      }
    }
  }
  if (p.contains("target"))
    cam.SetTarget(vec3(p["target"], "target"));
  if (p.contains("eye")) {
    // V5: an explicit camera position — the intuitive form. Derives the
    // (target -> camera) direction and the distance, so it composes with
    // an earlier `target` in the same call.
    const glm::vec3 eye = vec3(p["eye"], "eye");
    const glm::vec3 offset = eye - cam.GetTarget();
    if (glm::length(offset) < 1e-6f)
      throw std::runtime_error("eye must not equal the target");
    const glm::vec3 up =
        p.contains("up") ? vec3(p["up"], "up") : conv::kWorldUpF;
    cam.SnapToView(glm::normalize(offset), up);
    cam.AllowDistance(glm::length(offset)); // where it was asked to stand
    cam.SetDistance(glm::length(offset));
  }
  if (p.contains("direction")) {
    const glm::vec3 dir = vec3(p["direction"], "direction");
    if (glm::length(dir) < 1e-9f)
      throw std::runtime_error("direction must be non-zero");
    const glm::vec3 up =
        p.contains("up") ? vec3(p["up"], "up") : conv::kWorldUpF;
    cam.SnapToView(glm::normalize(dir), up);
  }
  // `up` on its own re-rolls the current view. It used to be read only
  // alongside eye/direction and dropped silently otherwise.
  if (p.contains("up") && !p.contains("eye") && !p.contains("direction"))
    cam.SnapToView(-cam.GetForward(), vec3(p["up"], "up"));
  if (p.contains("distance")) {
    cam.SetMaxDistance(std::max(20.0f * distance, 1000.0f));
    cam.SetDistance(distance);
  }
  return cam;
}

// render_still's `sub_frames` (docs/rendering/still-render.md#motion-blur),
// every one read, checked and solved before any is drawn. Refusals name the
// sub-frame.
[[nodiscard]] static std::vector<ui::SubFrame>
ReadSubFrames(ui::AppState& state, const json& list) {
  const std::string takes =
      "sub_frames is a list of 1 to " + std::to_string(ui::kMaxSubFrames) +
      " {pose?: {occurrences, mates, spins, routes}, camera?: {target, eye, "
      "direction, up, distance, fov_deg}}, evenly spaced over the shutter";
  if (!list.is_array() || list.empty() || list.size() > ui::kMaxSubFrames)
    throw std::runtime_error(takes + "; got " +
                             (list.is_array()
                                  ? std::to_string(list.size()) + " of them"
                                  : list.dump().substr(0, 80)));
  const auto only = [](const remote::RpcParams& p, const std::string& what,
                       const char* accepted) {
    if (const std::vector<std::string> unknown = p.UnknownKeys();
        !unknown.empty())
      throw std::runtime_error(what + " key '" + unknown.front() +
                               "' is not one; it takes " + accepted);
  };
  std::vector<ui::SubFrame> frames;
  for (size_t i = 0; i < list.size(); i++) {
    const std::string at = "sub_frames[" + std::to_string(i) + "]";
    const json& e = list[i];
    if (!e.is_object())
      throw std::runtime_error(at + " is not an object; " + takes);
    const remote::RpcParams entry(e);
    const bool posed = entry.contains("pose"), aimed = entry.contains("camera");
    only(entry, at, "pose and camera");
    if (!posed && !aimed)
      throw std::runtime_error(at + " gives neither a pose nor a camera; " +
                               takes);
    if (posed != list[0].contains("pose") ||
        aimed != list[0].contains("camera"))
      throw std::runtime_error(
          at + " does not give what sub_frames[0] does: every sub-frame "
               "gives a pose, or every one a camera, or every one both");
    ui::SubFrame f;
    try {
      if (posed) {
        if (!e.at("pose").is_object())
          throw std::runtime_error("pose is an object {occurrences, mates, "
                                   "spins, routes}");
        const remote::RpcParams p(e.at("pose"));
        const ui::DisplayPoseRequest req = remote::ReadDisplayPose(p);
        only(p, "pose", "occurrences, mates, spins and routes");
        if (req.routes == ui::PoseRoutes::Solving)
          throw std::runtime_error(
              "routes 'solving' draws a run when it lands, and a still is "
              "drawn once; give carried, solved or kept");
        f.pose = ui::PrepareDisplayPose(
            state, req, frames.empty() ? nullptr : frames.back().pose.get());
      }
      if (aimed) {
        if (!e.at("camera").is_object() || e.at("camera").empty())
          throw std::runtime_error("camera is an object {target, eye, "
                                   "direction, up, distance, fov_deg}, at "
                                   "least one");
        const remote::RpcParams p(e.at("camera"));
        f.camera = CameraMoved(*state.camera, p);
        only(p, "camera", "target, eye, direction, up, distance and fov_deg");
      }
    } catch (const std::exception& why) {
      throw std::runtime_error(at + ": " + why.what());
    }
    frames.push_back(std::move(f));
  }
  return frames;
}

// What the answer says of the shutter's sub-frames.
static void TellSubFrames(const ui::Shutter& shutter,
                          remote::RenderStillAnswer* out) {
  out->sub_frames = shutter.Count();
  if (shutter.Shown().empty())
    return;
  out->poses.emplace();
  for (size_t i = 0; i < shutter.Shown().size(); i++)
    out->poses->push_back(
        remote::DisplayPoseShownOf(shutter.Shown()[i], shutter.Routes()[i]));
}

// A quick still's line weight, px of the output image: from a hairline to a
// heavy pen, both well inside every device's line range at 4x.
static constexpr double kMinLineWeight = 0.25, kMaxLineWeight = 4.0;

// Levenshtein distance, for the "did you mean" hint on a rejected param key,
// or `cap + 1` once it is known to be past `cap`. The distance is at least the
// difference in length, so a name far longer than every candidate costs
// nothing: a 64 KiB method name against every method name was half a billion
// steps, and describe stalled the main thread (the hostile sweep, under
// ASan).
size_t EditDistance(const std::string& a, const std::string& b,
                    size_t cap = std::numeric_limits<size_t>::max()) {
  const size_t gap =
      a.size() > b.size() ? a.size() - b.size() : b.size() - a.size();
  if (gap > cap)
    return cap + 1;
  std::vector<size_t> prev(b.size() + 1), cur(b.size() + 1);
  for (size_t j = 0; j <= b.size(); j++)
    prev[j] = j;
  for (size_t i = 1; i <= a.size(); i++) {
    cur[0] = i;
    for (size_t j = 1; j <= b.size(); j++) {
      const size_t cost = a[i - 1] == b[j - 1] ? 0 : 1;
      cur[j] = std::min({prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + cost});
    }
    std::swap(prev, cur);
  }
  return prev[b.size()];
}

// The names in `pool` a caller who typed `name` probably meant: a near miss
// by edit distance, or one containing the other ("mate" -> add_mate,
// list_mates). Best first, at most five.
static std::vector<std::string>
CloseNames(const std::string& name, const std::vector<std::string>& pool) {
  std::vector<std::pair<size_t, std::string>> scored;
  const size_t within = std::max<size_t>(2, name.size() / 3);
  for (const std::string& k : pool) {
    const size_t d = EditDistance(name, k, within);
    const bool contains =
        name.size() >= 3 && (k.find(name) != std::string::npos ||
                             name.find(k) != std::string::npos);
    if (d <= within || contains)
      scored.emplace_back(contains ? std::min(d, within) : d, k);
  }
  std::sort(scored.begin(), scored.end());
  std::vector<std::string> out;
  for (const auto& [d, k] : scored) {
    if (out.size() == 5)
      break;
    if (std::find(out.begin(), out.end(), k) == out.end())
      out.push_back(k);
  }
  return out;
}

// The JSON type name a caller would recognise in their own request.
const char* JsonTypeName(const json& v) {
  switch (v.type()) {
  case json::value_t::null:
    return "null";
  case json::value_t::boolean:
    return "a boolean";
  case json::value_t::string:
    return "a string";
  case json::value_t::array:
    return "an array";
  case json::value_t::object:
    return "an object";
  case json::value_t::number_integer:
  case json::value_t::number_unsigned:
  case json::value_t::number_float:
    return "a number";
  default:
    return "a value";
  }
}

// Message for a request whose params carried keys the handler never read —
// a silently-ignored typo under the old path. Names the offending key(s),
// suggests the closest accepted key, and lists the method's vocabulary.
// A parameter renamed, by method: the old name is refused, as any unknown
// key is, and the refusal says what it is called now. Never accepted as an
// alias -- a caller reading its own call would go on believing the old name.
const std::map<std::pair<std::string, std::string>, std::string>&
RenamedParams() {
  static const std::map<std::pair<std::string, std::string>, std::string>
      renamed = {
          // check_print's name for the same chord deviation.
          {{"export_stl", "deflection"}, "stl_deflection_mm"},
          // a chord tolerance carries its unit (docs/conventions.md)
          {{"export_visual", "deflection"}, "deflection_mm"},
          {{"export_3mf", "deflection"}, "deflection_mm"},
          {{"export_mjcf", "deflection"}, "deflection_mm"},
          {{"export_urdf", "deflection"}, "deflection_mm"},
      };
  return renamed;
}

std::string UnknownParamError(const std::string& method,
                              const std::vector<std::string>& unknown,
                              const std::set<std::string>& accepted) {
  std::string msg = "unknown parameter";
  msg += unknown.size() > 1 ? "s " : " ";
  for (size_t i = 0; i < unknown.size(); i++) {
    msg += (i ? ", '" : "'") + unknown[i] + "'";
    if (const auto it = RenamedParams().find({method, unknown[i]});
        it != RenamedParams().end()) {
      msg += " (renamed: it is '" + it->second + "' now)";
      continue;
    }
    // Closest accepted key within a small edit distance = probable typo.
    std::string best;
    size_t bestDist = 3; // only suggest a genuinely near miss
    for (const std::string& k : accepted) {
      const size_t d = EditDistance(unknown[i], k, bestDist);
      if (d < bestDist) {
        bestDist = d;
        best = k;
      }
    }
    if (!best.empty())
      msg += " (did you mean '" + best + "'?)";
  }
  msg += " for '" + method + "'.";
  if (!accepted.empty()) {
    msg += " Accepted: ";
    bool first = true;
    for (const std::string& k : accepted) {
      msg += (first ? "" : ", ") + k;
      first = false;
    }
    msg += ".";
  }
  return msg;
}

std::optional<remote::ContractError> NulStringError(const std::string& method,
                                                    const json& params) {
  const std::optional<std::string> at = remote::FirstNulString(params);
  if (!at)
    return std::nullopt;
  return remote::ContractError(
      method, "invalid_argument", "/params" + *at, "a string with no NUL byte",
      "a string holding a NUL byte",
      method + ": the string at /params" + *at +
          " holds a NUL byte, which every file name, label and lookup below "
          "this call would read as its end. Nothing was done.");
}

std::string TypeErrorMessage(const std::string& method, const json& params,
                             const std::set<std::string>& seen,
                             const std::string& what) {
  std::string msg =
      "'" + method + "': a parameter has the wrong type — " +
      what.substr(what.find(']') == std::string::npos ? 0 : what.find(']') + 2);
  if (params.is_object() && !params.empty()) {
    msg += ". Given: ";
    bool first = true;
    for (auto it = params.begin(); it != params.end(); ++it) {
      msg += (first ? "" : ", ") + it.key() + " = " + JsonTypeName(it.value());
      first = false;
    }
  }
  if (!seen.empty()) {
    msg += ". This method reads: ";
    bool first = true;
    for (const std::string& k : seen) {
      msg += (first ? "" : ", ") + k;
      first = false;
    }
  }
  msg += ". `describe {method: \"" + method +
         "\"}` says what each parameter takes";
  return msg;
}

// Snap the camera to a named standard view (optionally fitting first). Shared
// by the `view` RPC and the raw `screenshot` handler so a raw screenshot(view=)
// orients the same way the MCP wrapper does. Returns false for an unknown name.
// Directions come from conv::kNamedViews — the same table as the view.*
// commands, the view cube and the drawings' OrientationAxes.
// boxMin/boxMax (both or neither) fit the camera to that WORLD box instead
// of the whole document — the render_sheet focus path.
bool ApplyStandardView(ui::AppState& state, const std::string& name, bool fit,
                       const glm::vec3* boxMin, const glm::vec3* boxMax) {
  const conv::NamedView* v = conv::FindView(name);
  if (v == nullptr)
    return false;
  // Unfitted, the view turns about the camera's pivot at its distance: the
  // fitted ones, when an open still owes the fit.
  if (!fit)
    ui::SettleCameraFit(state);
  // Orient first, then fit: the fit solves for the view it is given and
  // never turns the camera, but its aim is off the model's centre whenever
  // the free part of the viewport is (docs/ui/README.md#viewport), so a snap
  // AFTER it swung the model about that aim and out of the frame it was
  // fitted to.
  state.camera->ResetLens(); // as the GUI's named views
  state.camera->SnapToView(glm::vec3(v->toCamera), glm::vec3(v->up));
  if (fit) {
    if (boxMin != nullptr && boxMax != nullptr)
      ui::FitCameraToWorldBox(state, *boxMin, *boxMax);
    else
      ui::FitCameraToDocument(state);
  }
  return true;
}

// The methods RemoteServer dispatches itself, a table per area of
// describe's index (AllMethodTables): the session here, then the viewport,
// the settings, the project's tabs and the UI events. describe: one row per
// `m ==` branch — extend together. `screenshot` and the UI actions are
// dispatched outside HandleSemantic but are part of the same surface.
static constexpr remote::MethodDoc kServerMethods[] = {
    {"batch",
     "Run {calls: [{method, params}]} as ONE transaction: one regeneration "
     "at the end instead of one per call, and ONE undo step. A param value "
     "{\"$ref\": n} anywhere is the result of the n-th call in this batch "
     "(1-based, BACKWARD only) — its `id` by default, or another field with "
     "{\"$ref\": n, \"key\": \"...\"} — so a sketch and the extrude "
     "that names it are one batch. A call that "
     "throws rolls the WHOLE batch back and names which call failed and why "
     "(stop_on_error, default true; false runs on and reports each error in "
     "place). Returns {results: [...], regen, digest, calls, failed?, "
     "regenerations, expect?}: each result is {call, method, id?, result} -- "
     "`id` "
     "the one the call created (a feature, a mate, an occurrence), as "
     "the call alone answers it -- and the per-call `regen`/`digest` are "
     "STRIPPED: geometry is answered once, at the end, by the batch's own "
     "`regen` and `digest` (against the bodies before its first call). "
     "Refuses to nest, and "
     "refuses anything whose effect a rollback could not take back "
     "(screenshots, exports, project and git verbs, UI actions), naming it. "
     "A feature that fails to BUILD is not a failed call: it is reported in "
     "the final regen, exactly as it would be on its own -- except a direct "
     "edit (DeleteFace, OffsetFace, MoveFace, ReplaceFace), which "
     "add_feature and modify_feature refuse. `expect_revision` "
     "(a part revision, as get_state reports it) is checked once before the "
     "first call and refused as stale_revision if the part has moved. "
     "`expect` {volume_mm3?, mass_g?, body_count?, bbox_mm?: [x, y, z], "
     "tolerance_pct, part?} states what the batch should produce: checked "
     "with the rest before the first call (a malformed one is refused, the "
     "document unchanged) and judged after the last regeneration as "
     "check_expect judges it, answered as `expect` {ok, checks}. A miss "
     "leaves the batch applied, as one undo step, and the message carries "
     "`expect_failed` (one sentence per miss). `rollback_on` "
     "'regen'|'expect'|'both' (off by default) undoes the batch on a bad "
     "RESULT as a failed call does: 'regen' when a feature fails that was "
     "not failing before the first call (a part tab only), 'expect' on a "
     "miss (needs `expect`), 'both' on either; refused as "
     "batch_rolled_back, the diagnostic carrying regen.failed (with fits) "
     "or expect.checks. In the batch's "
     "regen.warnings, rows with the same warning text are folded into one, "
     "{warning, count, features: [{index, name}], more?}.",
     "calls:object[], stop_on_error?:bool, expect_revision?:revision, "
     "expect?:object, rollback_on?:'regen'|'expect'|'both'",
     remote::NoFlags, remote::Returns<remote::BatchAnswer>()},
    {"describe",
     "This endpoint, in parts (docs/scripting/rpc.md#describe): with no "
     "argument the index -- the areas (session, modeling, sketch, assembly, "
     "studies, cam, ..., and the vocabularies feature_types, materials and "
     "enums), each with one line and its method or entry names. {area} "
     "answers that area's rows (doc, params, requires_part_doc, read_only, "
     "answers_while_building, returns, request_schema) or its vocabulary "
     "tables; an unknown area is refused "
     "naming the areas. {query} ranks the methods and feature types by "
     "how well they match its words: a word of the name counts most, then "
     "one of the first sentence, a parameter key or the area, then the "
     "rest of the doc; words, not substrings, case and a plural s ignored, "
     "and a few plain words read as the docs spell them (center as centre, "
     "bolt as fastener). It answers the best `limit` (default 8), best "
     "first, each with its `rank` and `signature`, and `total`, how many "
     "matched at all; a feature type comes with `via` (add_feature) and "
     "its `fields`. {method} narrows to that method's row alone, with its "
     "`signature`; an unknown method is refused naming close matches. "
     "{all: true} is every row and every vocabulary at once, for a program "
     "that reads the whole surface. One of the four at most.",
     "method?:string, area?:string, query?:string, all?:bool, "
     "limit?:int>=1<=25",
     remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::DescribeAnswer>()},
    {"ping",
     "Liveness check; returns {ok, app, port, pid, mode, ui_actions, "
     "project, dirty, gpu, renderer, safe_mode, occ, features, "
     "binary_replaced, kernel_faults, occ_patches, owner?}. `pid` is this "
     "process's id, so "
     "a launcher can tell its own instance from one already on the port. "
     "`owner` is the tree that started it (absent: a human did); a client "
     "refuses to change an instance another tree or a human started. `gpu` "
     "is the device that answers "
     "renders — empty until the renderer is up (a --headless instance "
     "starts it the first time something asks for pixels, or renderer_start "
     "does). `renderer` says whether there is one and how start-up got to "
     "it (docs/rendering/README.md#the-device-ladder): {state "
     "(not_started|ready|unavailable|lost: --headless starts not_started; "
     "unavailable once its bring-up failed or under LOBOLE_RENDERER=none, "
     "when every method that draws is refused as no_renderer; lost at the "
     "backstop), unavailable ({step, result, tried, reason}, or null), "
     "device, type "
     "(discrete|integrated|virtual|software|other), "
     "software, driver (its driver version), fallback (a better device "
     "here was tried and failed, was skipped, or this is the software "
     "restart), reason (which, and how), forced (LOBOLE_RENDERER: "
     "software|hardware, or empty), restarted (this process is the restart "
     "on software rendering after a start that could not get a hardware "
     "renderer; `reason` is that start's failure), skipped ({device, "
     "driver, why}[]: devices left out because their driver crashed a "
     "start; set_settings {gpu_retry: device} tries one again), "
     "ray_tracing (the path-traced still is available), missing "
     "(renderers whose initialization failed), lost (the graphics device "
     "was lost and stays lost -- the rebuild in place failed, or it died "
     "again within 60 s of the last one: every method that draws is refused "
     "as device_lost), lost_reason, rebuilds (how often the device was "
     "rebuilt in place this session: a lost device, or a gpu_device change; "
     "docs/rendering/README.md#rebuilding-the-device), last_rebuild "
     "({reason: device_lost|gpu_preference, from, to, ms}, or null)}. "
     "`safe_mode` is true in a window started in safe mode. "
     "`occ` is the "
     "OpenCASCADE version this build was compiled against. `features` "
     "is what this BUILD contains (cam, cam_adaptive, fem, mesher) and "
     "whether ffmpeg is on PATH (ffmpeg: export_motion_video's mp4, webm "
     "and gif), and `calculix`: {path, version} of the ccx a study solved "
     "on CalculiX would run now, or null "
     "(docs/simulation/README.md#calculix). "
     "`occ_patches` lists the kernel patches this build's OpenCASCADE "
     "carries (nix/patches/, comma-separated; empty for a distro's). "
     "`kernel_faults` counts the faults inside OpenCASCADE this process "
     "caught as a feature's error (a SIGSEGV in a draft builder): above "
     "zero, save and restart -- the fault may have written somewhere first "
     "(docs/modeling/README.md#a-caught-kernel-fault). "
     "`binary_replaced` is true when this process is running an executable "
     "that has since been rebuilt on disk: it will keep serving the OLD "
     "code, which is indistinguishable from a missing feature or a "
     "regression unless you ask.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::PingAnswer>()},
    {"crash_reports",
     "The crash reports on this machine, newest first: one folder each under "
     "the state dir's crashes/, made at start-up from a session that ended "
     "badly (docs/architecture.md#crashes-and-stalls). `reason` says how it "
     "ended (\"crashed: SIGSEGV\", or \"ended without a crash report\" for "
     "a kill, the OOM killer or a power cut); `autosaves` lists the copies "
     "of that session's autosaves in the folder's autosave/; a lost "
     "graphics device writes one too, its reason \"graphics device lost: "
     "...\". `last_startup_failure` is {path, text} when the last start "
     "that found no renderer left its message "
     "(last-startup-failure.txt), else null; `renderer_fallback` is {path, "
     "text} when a start could not get a hardware renderer and restarted "
     "on software rendering (renderer-fallback.json, the failure it "
     "recorded), else null. Read-only, and "
     "nothing is ever sent anywhere.",
     "", remote::Deferrable | remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::CrashReportsAnswer>()},
    {"debug_crash",
     "Crash this process on purpose, to test crash reports end to end after "
     "edits have been made (--crash-test crashes before there are any): "
     "kind segv (a null write), abort, exception (one nothing catches), "
     "system_fault (a new thread hands the system C library's memcpy an "
     "unmapped source: a fault in system code, on a worker), or "
     "system_probe (a new thread asks the system whether an unmapped "
     "address is readable -- IsBadReadPtr, which faults and catches its own "
     "fault; Windows only -- and answers {unreadable}: the process lives), "
     "or heap_corruption (corrupts the C library's heap so its allocator "
     "aborts holding its own lock, where anything the crash handler "
     "allocated would wait for good; glibc builds without a sanitizer only, "
     "refused elsewhere), or sigpipe (writes to a pipe whose reader is "
     "closed, without the guard the RPC socket has: refused on Windows). "
     "Otherwise there is no answer. Refused unless the app was started with "
     "LOBOLE_ALLOW_DEBUG_CRASH=1 in its environment.",
     "kind:'segv'|'abort'|'exception'|'system_fault'|'system_probe'|"
     "'heap_corruption'|'sigpipe'",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::DebugCrashAnswer>()},
    {"debug_fault",
     "Fail on purpose, the ways a handler can, so the tests that judge a "
     "failure can be shown to see it (tests/hostile_params_smoke.py "
     "--self-test): kind out_of_range, json_out_of_range, "
     "bad_optional_access or standard_failure (each refused with "
     "diagnostic.code internal), refusal (a deliberate runtime_error), "
     "type_error (the wrong-type path), edit_then_out_of_range (adds a Box, "
     "then falls over: rolled back), nonfinite (answers NaN and infinity, "
     "listed under `nonfinite`), write_then_refuse (writes "
     "debug_fault.txt in the app's cwd, then refuses: the one rule it "
     "breaks on purpose) or occ_fault (a null write inside an "
     "OpenCASCADE signal scope, on this thread and on a new one: answers "
     "{this_thread, worker_thread}, each the failure it became, where a "
     "crash would mean the scope did not catch it), or device_lost (marks "
     "the graphics device lost as the frame loop does on "
     "VK_ERROR_DEVICE_LOST: the next frame boundary rebuilds the device in "
     "place -- requests wait meanwhile, and ping's renderer.rebuilds counts "
     "it -- unless it is the second loss within 60 s or the rebuild fails "
     "(LOBOLE_FAULT=rebuild), when the work is autosaved, a report written, "
     "and every method that draws refused as device_lost; answers {lost, "
     "lost_reason}). Refused unless the app "
     "was started with LOBOLE_ALLOW_DEBUG_CRASH=1 in its environment.",
     "kind:'out_of_range'|'json_out_of_range'|'bad_optional_access'|"
     "'standard_failure'|'refusal'|'type_error'|'edit_then_out_of_range'|"
     "'nonfinite'|'write_then_refuse'|'occ_fault'|'device_lost'",
     remote::BuildAware, remote::Returns<remote::DebugFaultAnswer>()},
    {"debug_still_lighting",
     "Light the NEXT path-traced still for a test of the path tracer's "
     "energy: environment uniform gives every direction the radiance `value` "
     "(0-10, linear) and turns the key, fill, rim and studio sweep off, so a "
     "white surface that loses nothing comes back as `value`; environment "
     "normal takes that back. One still uses it up. Refused unless the app "
     "was started with LOBOLE_ALLOW_DEBUG_CRASH=1 in its environment.",
     "environment:'uniform'|'normal', value?:number", remote::BuildAware,
     remote::Returns<remote::DebugStillLightingAnswer>()},
    {"debug_returns",
     "Answer a key this row does not declare, on purpose, so the server's "
     "check of its own answers can be shown to catch it "
     "(tests/rpc_contracts_smoke.py): answers {declared, undeclared} where "
     "the row declares `declared` alone. An app started with "
     "LOBOLE_STRICT_RETURNS=1 refuses the answer as returns_contract naming "
     "/result/undeclared, alone or as a batch's call; any other sends it. "
     "Refused unless the app was started with LOBOLE_ALLOW_DEBUG_CRASH=1 in "
     "its environment.",
     "", remote::BuildAware, remote::Returns<remote::DebugReturnsAnswer>()},
    {"background_jobs",
     "Every long operation running off the frame, as {jobs: [{id, kind, label, "
     "fraction, cancellable, elapsed_seconds}]}. `fraction` is -1 when the "
     "job cannot say. Kinds: `cam` (an adaptive clearing pass; see "
     "cam_toolpath's `async`, and what a waiting cam_toolpath, cam_post, "
     "cam_verify or cam_simulate is waiting for), `cam-verify` (the panel's "
     "verification, or a waiting cam_verify's simulation), `cam-simulate` "
     "(reading what a setup's earlier setups left before its playback opens, "
     "for the panel's Simulate or a waiting cam_simulate), `sync` (git "
     "fetch/push/clone), `topo`, `study` (a FEM solve), `mesh`, `import`, "
     "`import_project` (import_parts, import_assembly), `motion`, "
     "`motion-video` (export_motion_video), `open` (a "
     "project opening), `requirements` (check_requirements, async or "
     "what a synchronous one is waiting for), `check` "
     "(check_topology), `job-warm` (framing the job tabs after an open), "
     "`fit-warm` "
     "(a big assembly's or part's exact boxes after an open), "
     "`body-measures` (the volumes, exact boxes and digests of a part's "
     "many bodies, which a waiting open_project, import_step or "
     "save_project reads), "
     "`requirements-digests` (the bodies' digests the Requirements "
     "panel's rows read), `route` (the routes an open found stale, solved "
     "off the frame; any other call waits for it first, parked), "
     "`drawing` (a drawing view projecting, one job per "
     "view, the next started as one lands; what a waiting update_drawing, "
     "check_drawing, export_drawing, layout_balloons, add_drawing_view or "
     "set_drawing_view is waiting for), `interference` (an exact "
     "interference of two named sides: its boolean and distance, what the "
     "waiting call is waiting for), `contact` (contact_report with "
     "`async`: the sweep over every pair, followed by contact_status), "
     "`insertion`, `assembly_sequence` and `containment` (what a waiting "
     "check_insertion, check_assembly_sequence or check_containment is "
     "waiting for), `design_sweep` "
     "(design_sweep: the model regenerated over its variables' ranges on "
     "copies, async or what a synchronous one is waiting for), "
     "`size_members` (a frame's tubes sized on its beam studies), `optimize` "
     "(optimize: design search over variables against requirements and "
     "objectives on copies, async or what a synchronous one is waiting for), "
     "`feature` "
     "(a heavy feature -- a Delete Face of many faces -- building off the "
     "frame, one per part; what a waiting edit, and every geometry read of "
     "that part, is waiting for; cancelled, it rolls back the edit that "
     "made it when that is still the part's last, else leaves the feature "
     "not built (cancelled) until build_feature), `align` (an "
     "align_import best_fit, or the Align tool's: what the waiting call is "
     "waiting for; cancelled, the import stays where it stood), `deviation` "
     "(a compare_scan or set_scan_deviation, or the Compare to scan tool's: "
     "what the waiting call is waiting for; cancelled, it is refused and "
     "nothing is shown), `attachment` (check_attachment, or the BOM "
     "window's Check attachment: what the waiting call is waiting for; "
     "cancelled, it is refused and the marks stay), `check_model` "
     "(check_model's checks; cancelled, it is refused), `join` (add_mate "
     "{joint} "
     "joining sets of parts: what the waiting call is waiting for; "
     "cancelled, nothing is joined), `motion_clearance` (motion_clearance, "
     "or the Motion window's Nearest approach: runs a study not current "
     "first, then measures; cancelled, nothing is answered), `mate_range` "
     "(mate_range, or the Edit Mate window's Find range; cancelled, "
     "nothing is found or written), `route_report` and `route_clip_sites` "
     "(what the waiting call, or Find clip sites, is waiting for; "
     "cancelled, nothing is answered), `clip_route` (its sites; cancelled, "
     "no clip is placed), `route_edit` (the solve of an edit of a route -- "
     "add_route, set_route, insert_route_node, clip_route, the Routes "
     "panel's -- made once it lands; cancelled, it is not made), "
     "`route_problem` (an export_route_problem or a solve_route_problem; "
     "cancelled, nothing is written or answered), `route_propose` (a "
     "propose_route; cancelled, nothing is proposed). Empty "
     "when nothing is running. Not the CAM job document -- that is "
     "list_job_parts.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::BackgroundJobsAnswer>()},
    {"cancel_background_job",
     "Ask every job of {kind} to stop; returns {asked}. A job with no "
     "interruption points (a `cam` pass) finishes the piece it is on and "
     "starts nothing further; the answer says `cancellable: false` for it. "
     "Refuses a kind that is not running, naming what is.",
     "kind:string", remote::BuildAware,
     remote::Returns<remote::CancelJobAnswer>()},
    {"get_state",
     "Full snapshot: features (with errors), bodies (volume_mm3, solids, the "
     "bbox measured off the surfaces, as mass_properties'), "
     "selection (`selection_items[].clicked`: where the person clicked it), "
     "camera (its `distance` in mm; on a --headless instance "
     "an open's exact fit waits for the first look, and until then the "
     "camera says `fit_pending: true` and omits distance, position and "
     "target), undo/redo, rollback, regen summary. `part` (a slot "
     "name, stable id or index) reads ANOTHER part without switching to it — "
     "the tab-wide fields (selection, camera, undo/redo) then describe the "
     "active tab still, since that is where they live. Prefer it to "
     "set_active_part for a read: switching tabs clears the selection, the "
     "hidden bodies, the measure session and the explode state, which on "
     "somebody's running instance is their work. `revision` is what a "
     "guarded write (add_feature, modify_feature, delete_feature, "
     "set_material, set_mass_override, batch) names as expect_revision. A "
     "datum fitted to a body (from_fit) carries `fitted`, what its last "
     "regeneration fitted "
     "(fit_primitive's reply). A Worm, WormWheel, CamProfile or SnapHook "
     "carries its `report`, as add_feature answers it (a worm's or wheel's "
     "sizes in mm: pitch_diameter, tip_diameter, root_diameter, "
     "axial_pitch, length, centre_distance, throat_diameter, "
     "tip_crest_diameter, face_width, worm_pitch_diameter).",
     "part?:string|int", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::GetStateAnswer>()},
    {"undo",
     "Undo one step (assembly snapshot history on an assembly tab). The "
     "history is bounded by memory (setting `undo_memory_mb`): the oldest "
     "steps go first, and `can_undo` is false once none is left. On a "
     "part tab the answer carries the bodies' `digest` (as add_feature's: "
     "each body's volume and bbox, and the delta), `feature_count` and the "
     "part's `revision`, so what the step gave back needs no get_state.",
     "", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::UndoAnswer>()},
    {"redo",
     "Redo one step; on a part tab with the bodies' `digest`, "
     "`feature_count` and `revision`, as undo.",
     "", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::RedoAnswer>()},
};

// The viewport: camera, picks, captures and renders.
static constexpr remote::MethodDoc kViewMethods[] = {
    {"view",
     "Orient the camera to a named view {name: front|back|left|right|top|"
     "bottom|iso}. Answers where it stands: `position` and `target` (mm), "
     "`distance` (mm) between them, `fov_deg` and the viewport's `aspect`. "
     "A named view is seen through the default lens, 30 degrees: give "
     "set_camera's `fov_deg` after it.",
     "fit?:bool, name:@views", remote::NoFlags,
     remote::Returns<remote::ViewAnswer>()},
    {"fit_view",
     "Frame the geometry in the viewport -- in the largest part of it that "
     "nothing draws over (an open tool window, the view cube, the floating "
     "windows; docs/ui/README.md#viewport). `width` and `height` (PIXELS, both "
     "together) frame it for a picture of that size instead — which is what "
     "`render_still` renders at, and a fit solved for the viewport crops a "
     "still whose aspect is narrower. Under --headless there is no window, so "
     "the "
     "viewport's own aspect is whatever the framebuffer happens to be: pass "
     "the size you are about to render.",
     "height?:number, width?:number", remote::NoFlags,
     remote::Returns<remote::Done>()},
    {"set_camera",
     "Direct camera control {target?, eye?, direction?, up?, distance?, "
     "fov_deg?}. "
     "NOTE: direction points from target TOWARD the camera (a view-from "
     "vector); passing eye [x,y,z] derives direction+distance instead. "
     "`distance` and every point here are model MILLIMETRES. `up` sets "
     "the roll, so it is refused within 1 degree of the view direction "
     "(eye to target), where it would fix none. `fov_deg` is the lens, the "
     "VERTICAL field of view in degrees, 2 to 120 (default 30): the eye stays "
     "where it is, so fit_view after it to frame the model again. It holds for "
     "every picture until another is given or a named view (`view`, "
     "render_sheet) goes back to 30; it is not saved. Answers `position`, "
     "`target`, `distance` and `fov_deg`.",
     "direction?:number[3], distance?:number, eye?:number[3], "
     "fov_deg?:number, "
     "target?:number[3], up?:number[3]",
     remote::BuildAware, remote::Returns<remote::SetCameraAnswer>()},
    {"orient_to_face",
     "Look straight at the selected face. Draws: starts a --headless "
     "instance's renderer, refused as no_renderer when none can be had and "
     "as device_lost once the graphics device is lost.",
     "", remote::NeedsRenderer, remote::Returns<remote::Done>()},
    {"select_face",
     "Select a face by {mesh, face} or stable {element}/{feature_id, "
     "element}; returns normal/center. Picks through the render meshes: "
     "starts a --headless instance's renderer, refused as no_renderer when "
     "none can be had and as device_lost once the graphics device is lost.",
     "element?:string, face?:int, mesh?:int",
     remote::NeedsPart | remote::NeedsRenderer,
     remote::Returns<remote::SelectFaceAnswer>()},
    {"screenshot",
     "Write the rendered viewport to {path}. A --headless instance starts "
     "its renderer for the first one (a GPU, else Mesa's lavapipe) and draws "
     "the 3D viewport alone, full frame; refused with diagnostic code "
     "no_renderer when no renderer can be had (ping's renderer.unavailable "
     "says why) and device_lost once the graphics device is lost.",
     "fit?:bool, path:string, view?:string",
     remote::NotInBatch | remote::NeedsRenderer,
     remote::Returns<remote::ScreenshotAnswer>()},
    {"render_sheet",
     "One PNG: tiled named views (default iso/front/right/top, up to 6 via "
     "{views}) with a numeric footer — bbox, mass, volume, and on an "
     "assembly the contact_report summary. {focus: occurrence name|id} "
     "frames that one occurrence large in every view (close-ups without "
     "camera math). Draws: starts a --headless instance's renderer, refused "
     "as no_renderer when none can be had.",
     "focus?:int|string, path:string, views?:string[]",
     remote::NotInBatch | remote::NeedsRenderer,
     remote::Returns<remote::RenderSheetAnswer>()},
    {"render_still",
     "Path-traced still to {path} (ray tracing; needs GPU support). Defaults "
     "to 1920x1080 at 512 samples, the same as the GUI's Render dialog. "
     "`backdrop`: studio (a neutral sweep, the default), environment (the "
     "HDRI itself) or sky (a procedural outdoor sky that lights the model as "
     "well as backing it, its sun the key light; `sun_azimuth_deg` "
     "counter-clockwise from +X seen from above, default where the studio "
     "key stands for this camera, and `sun_elevation_deg` (0-90], default "
     "40; the answer's `sun` says which it used). `bounces` (0-16, default "
     "3): how many times light may bounce between surfaces before it reaches "
     "the camera; 0 traces none, costs least (a script rendering many "
     "stills) and lights enclosed places evenly. `outlines`: edges over "
     "the image, as the viewport draws them (default true). `fit` frames the "
     "model for THIS picture's aspect "
     "first: the still projects at width/height, while a plain `fit_view` "
     "solves for the viewport, so fit-then-render crops whenever the two "
     "differ — and under --headless the viewport is whatever the framebuffer "
     "happens to be. `mode`: path (default, the path tracer) or quick — the "
     "model as the VIEWPORT draws it (materials, lights, shadow map, SSAO, "
     "outlines; no sketches, gizmos or selection tints) at this size in "
     "about a second, `supersample` 1-4 (default 2) times wider and taller "
     "and averaged down. `line_weight` (quick only): the edges' width in "
     "PIXELS of the output image, 0.25-4, default the viewport's (1) -- "
     "drawn k times wider at k times the size, so lines stay as dark as on "
     "screen at any supersample. Quick `backdrop`: viewport (default, the "
     "viewport's colour) or sky -- the path tracer's sky behind the model "
     "and lighting it, its sun the key light, placed in the WORLD by "
     "sun_azimuth_deg/sun_elevation_deg (defaults as path), so a moving "
     "camera does not move the light; `ground` (default true with sky) a "
     "matte floor under the scene that takes the shadows; with either the "
     "shadow map is fitted round the camera's target "
     "(docs/rendering/still-render.md#outdoors). samples, seed "
     "and bounces are refused in quick mode. The path tracer needs a GPU with "
     "ray tracing: on a software device (ping's renderer.software) or in "
     "safe mode it answers ok: false with the reason, and mode: quick still "
     "works. A --headless instance starts its renderer for it; with none to "
     "be had both are refused as no_renderer, and once the graphics device "
     "is lost as device_lost. `sub_frames` (1-256, either mode) is motion "
     "blur (docs/rendering/still-render.md#motion-blur): the picture is the "
     "mean, in linear light, of the scene at moments evenly spaced over a "
     "shutter, each {pose?: set_display_pose's occurrences, mates, spins and "
     "routes, camera?: set_camera's params, from the camera as it stands}, "
     "every one giving the same of the two. The document, the pose shown and "
     "the camera are left as they were. A traced one shares `samples` out "
     "over them, rounded up to a multiple (the answer's `samples`); the "
     "answer adds `sub_frames`, their count, and `poses`, what "
     "set_display_pose answers of each. Not beside `fit`. `linear_path` "
     "(path only) writes the picture in linear light as well -- before the "
     "tone curve that cuts a speck off at white, without the outlines -- as a "
     "32-bit float .pfm, for measuring "
     "(docs/rendering/still-render.md#measuring-noise).",
     "backdrop?:string, bounces?:int, fit?:bool, ground?:bool, "
     "height?:int>=1, "
     "line_weight?:number, linear_path?:string, mode?:string, outlines?:bool, "
     "path?:string, "
     "samples?:int>=1, seed?:int, sub_frames?:object[], "
     "sun_azimuth_deg?:number, sun_elevation_deg?:number, supersample?:int>=1, "
     "width?:int>=1",
     remote::NotInBatch | remote::NeedsRenderer,
     remote::Returns<remote::RenderStillAnswer>()},
    {"rt_build", "Build ray-tracing acceleration structures.", "",
     remote::NeedsRenderer, remote::Returns<remote::RtBuildAnswer>()},
    {"set_render_options", "Toggle shadows/SSAO/quality options.",
     "shadow_map?:int, shadows?:bool, ssao?:string",
     remote::NeedsRenderer | remote::BuildAware,
     remote::Returns<remote::RenderOptionsAnswer>()},
    {"renderer_start",
     "Start the renderer if it is not up, and say how it went: answers "
     "ping's `renderer` object (state ready). A --headless instance starts "
     "with no renderer and brings one up the first time something asks for "
     "pixels; this is how a launcher, a benchmark or a test asks \"will this "
     "instance render\" without drawing. Refused as no_renderer when no "
     "device holds (renderer.unavailable says why) or LOBOLE_RENDERER=none "
     "(docs/rendering/README.md#starting-the-renderer-when-first-asked).",
     "", remote::NeedsRenderer | remote::BuildAware,
     remote::Returns<remote::RendererStatusRow>()},
    {"frame_stats",
     "Frame-time statistics over the last {window} frames (default 240): "
     "fps, avg/p50/p95/max ms and the update|ui|wait|record|present split; "
     "idle_frames (paced by the idle throttle) and drawn_frames (drawn and "
     "presented: an idle frame that would be the one on screen is not). "
     "{hud: true|false} toggles the overlay (off by default; also "
     "Ctrl+Shift+F). cpu_ms vs display_ms is the read: which of "
     "wait/present holds the vsync idle is driver-dependent. In --headless "
     "there is no frame loop, so it reports the PER-PASS GPU time of the "
     "renders taken so far (one sample per screenshot) and no frame numbers "
     "— which is where to measure a shader, since a windowed frame's `main` "
     "includes the wait for the swapchain image; it starts the renderer, and "
     "is refused as no_renderer when none can be had. {reset:true} clears "
     "the GPU pass samples so the next "
     "renders are measured on their own; in --headless {renders:N} draws N "
     "frames back to back (saving nothing) and reports THOSE — which is how "
     "to measure a pass, since the encode between saved captures leaves the "
     "GPU idle enough to drop its clocks. Both modes carry `memory`: each "
     "device memory heap's size_mb, and its usage_mb and budget_mb where the "
     "device reports them (VK_EXT_memory_budget; `budget` false where it "
     "does not), read at the call "
     "(docs/rendering/gpu-debugging.md#device-memory).",
     "hud?:bool, renders?:int, reset?:bool, window?:int>=1",
     remote::NeedsRenderer | remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::FrameStatsAnswer>()},
};

// The user's preferences, keymap and layout.
static constexpr remote::MethodDoc kSettingsMethods[] = {
    {"get_settings",
     "Read the user preferences (docs/ui/settings.md). `devices` (the "
     "graphics devices this machine offers) is empty on a --headless "
     "instance until its renderer is up: reading the preferences never "
     "starts it.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::GetSettingsAnswer>()},
    {"set_settings",
     "Change user preferences {key: value, ...}; persists (in safe mode, "
     "for the session only: settings.json is not written). A gpu_device "
     "that moves the first rung of the device ladder rebuilds the device in "
     "place (docs/rendering/README.md#rebuilding-the-device): the answer "
     "waits until that has run -- after a path-traced render or a motion "
     "video in flight -- and carries `renderer` (ping's) saying where it "
     "landed. `gpu_retry: <device>` is not a preference but \"Try this "
     "device again\": it takes a device off renderer.skipped (its driver "
     "crashed a start) and rebuilds onto it when the ladder now puts it "
     "first, answering the same way; a device that is not skipped is "
     "refused, naming those that are.",
     "*", remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::SetSettingsAnswer>()},
    {"get_keymap",
     "The keyboard bindings (docs/ui/keybindings.md): every command with "
     "its context, label, current chord and default, plus any conflicts. "
     "{context: \"sketch\"} narrows it. A context binding SHADOWS a global "
     "one with the same chord — that is how N is Coincident while sketching "
     "and align-to-face everywhere else.",
     "context?:string", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::GetKeymapAnswer>()},
    {"set_keybinding",
     "Rebind one command: {command: \"part.fillet\", chord: \"Shift+B\"}. "
     "An empty chord unbinds it; {reset: true} restores the default. "
     "Persists. Escape/Enter/Delete/arrows are fixed and have no command.",
     "chord?:string, command:string, reset?:bool",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::KeybindingAnswer>()},
    {"reset_layout", "Reset the dock layout.", "",
     remote::NotInBatch | remote::BuildAware, remote::Returns<remote::Done>()},
};

// The project's tabs.
static constexpr remote::MethodDoc kTabMethods[] = {
    {"add_part", "Add a new empty part tab.", "name?:string",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::TabAnswer>()},
    {"add_assembly", "Add an assembly tab.", "name?:string",
     remote::NotInBatch | remote::BuildAware,
     remote::Returns<remote::TabAnswer>()},
    {"list_parts",
     "List project TABS — every one, with `type`: part | assembly | "
     "drawing | job | simulation. Not parts alone, whatever the name says: a "
     "sweep that filed 'everything list_parts returned and nothing else "
     "claimed' into a Fasteners folder put the engine and the carburettor "
     "there. Filter on `type` unless you mean all five.",
     "", remote::ReadOnly | remote::BuildAware,
     remote::Returns<remote::ListPartsAnswer>()},
    {"rename_part", "Rename a part.", "new_name:string, part:string|int",
     remote::BuildAware, remote::Returns<remote::TabAnswer>()},
};

// Driving the GUI as a user does: each goes on the ImGui queue (UiAction).
static constexpr remote::MethodDoc kUiMethods[] = {
    {"menu_click", "Drive a menu item by path, e.g. \"Edit/Undo\".",
     "path:string", remote::UiAction, remote::Returns<remote::Done>()},
    {"menu_items",
     "List the menu bar's contents: no {path} = the top-level "
     "menus, {path: \"File\"} = that menu's items (submenu: "
     "true = walk deeper). The menu closes again.",
     "path?:string", remote::UiAction | remote::ReadOnly,
     remote::Returns<remote::MenuItemsAnswer>()},
    {"key_press",
     "Send a key chord, e.g. \"Ctrl+Z\". It goes to the focused text field "
     "when there is one: Enter commits it, Escape reverts it, Tab takes a "
     "completion.",
     "chord:string", remote::UiAction, remote::Returns<remote::Done>()},
    {"key_chars",
     "UI test tier: type {text} at the caret of the text field with the "
     "focus, and leave it focused: item_click a field first "
     "(item_double_click a number field), key_press \"Ctrl+A\" to replace "
     "what it holds, then \"Enter\" to commit. Returns the field's whole "
     "text. Refused when no text field has the focus.",
     "text:string", remote::UiAction,
     remote::Returns<remote::KeyCharsAnswer>()},
    {"item_click",
     "UI test tier: click a widget by {ref} or by the {id} ui_items reports "
     "(the only handle on hidden-label widgets like a combo). Ref example: "
     "\"//##DockHost/**/###tb_box\" (//window, ** = any depth, ### = the "
     "widget's stable id); {button: 1} right-clicks. A text field clicked "
     "keeps the focus for key_chars and key_press.",
     "button?:int, ref^target:string, id^target:int", remote::UiAction,
     remote::Returns<remote::Done>()},
    {"item_double_click",
     "UI test tier: double-click a widget (same ref "
     "grammar as item_click).",
     "ref^target:string, id^target:int", remote::UiAction,
     remote::Returns<remote::Done>()},
    {"item_input",
     "UI test tier: replace a field's text and commit it with Enter, "
     "{ref|id, value}. To type without committing: item_click, key_chars.",
     "ref^target:string, id^target:int, value:number|string", remote::UiAction,
     remote::Returns<remote::Done>()},
    {"item_hover",
     "UI test tier: hover a widget {ref|id} — shows its "
     "tooltip and hover state without clicking.",
     "ref^target:string, id^target:int", remote::UiAction,
     remote::Returns<remote::Done>()},
    {"popup_click",
     "UI test tier: open the popup of {ref|id} ({button}: 1 "
     "= context menu) and click {item} in it — the only way "
     "to reach a menu that is not the main menu bar (the tab "
     "bar's '+', context menus). {item} may be a submenu path, "
     "\"Part 1/Front\".",
     "button?:int, ref^target:string, id^target:int, item:string",
     remote::UiAction, remote::Returns<remote::Done>()},
    {"popup_items",
     "UI test tier: list what the popup of {ref|id} holds "
     "(submenu: true = address its children as "
     "\"Parent/Child\"), then close it.",
     "button?:int, ref^target:string, id^target:int",
     remote::UiAction | remote::ReadOnly,
     remote::Returns<remote::PopupItemsAnswer>()},
    {"item_combo",
     "UI test tier: choose {value} in the combo {ref|id} "
     "(opens and picks in one action — the popup does not "
     "survive between RPCs).",
     "button?:int, ref^target:string, id^target:int, value:string",
     remote::UiAction, remote::Returns<remote::Done>()},
    {"ui_items",
     "UI test tier: list the widgets under {ref} (default the "
     "focused window, {depth}): label, id, window, disabled, "
     "screen centre. The GUI, self-described. Labels come from a "
     "32-byte buffer, so a long one is CUT — `label_truncated` "
     "says so, and the numeric `id` is the handle item_click "
     "always accepts.",
     "depth?:int, ref?:string", remote::UiAction | remote::ReadOnly,
     remote::Returns<remote::UiItemsAnswer>()},
    {"scroll_panel",
     "UI test tier: scroll a docked panel {window, to: top|bottom|<y>}; "
     "returns the widget list afterwards. This is for SEEING — a screenshot "
     "shows only what is on screen, so the bottom of a long panel needs "
     "scrolling to appear in one. It is not needed to reach a widget: no "
     "panel here uses a list clipper, so ui_items lists items below the fold "
     "and item_click scrolls them into view by itself. (`scroll` is a "
     "different thing: it zooms the 3D viewport.)",
     "to?:'top'|'bottom'|number, window:string", remote::UiAction,
     remote::Returns<remote::ScrollPanelAnswer>()},
    {"focus_panel",
     "UI test tier: bring a docked panel's TAB forward {name}, e.g. \"CAM\", "
     "\"Model\", \"History\". A panel tabbed behind another is invisible to "
     "item_click, so without this the only panels a script could drive were "
     "whichever the saved layout happened to leave in front.",
     "name:string", remote::UiAction,
     remote::Returns<remote::FocusPanelAnswer>()},
    {"viewport_click",
     "Click the 3D viewport at (x, y) as 0-1 fractions OF THE VIEWPORT "
     "rect (0.5,0.5 = its centre, whatever is docked around it).",
     "button?:int, ctrl?:bool, x?:number, y?:number", remote::UiAction,
     remote::Returns<remote::Done>()},
    {"viewport_drag",
     "Drag in the viewport with button 0/1/2 (left/right/middle; default "
     "middle) and ctrl/shift/alt held: what it does is whatever "
     "Preferences > Navigation binds that gesture to (get_settings "
     "nav_orbit/nav_pan/nav_zoom/nav_roll). From (x0, y0) to (x1, y1), the "
     "same 0-1 fractions of the viewport rect; the defaults drag from its "
     "centre a tenth of the way out.",
     "alt?:bool, button?:int, ctrl?:bool, shift?:bool, x0?:number, "
     "x1?:number, y0?:number, y1?:number",
     remote::UiAction, remote::Returns<remote::Done>()},
    {"scroll",
     "Scroll (zoom) the viewport at (x, y), 0-1 fractions of the viewport "
     "rect (default its centre), with ctrl/shift held. The zoom heads for "
     "what is under that point unless Preferences > Navigation > Zoom to "
     "cursor is off; shift pans instead. With `window`, scrolls that panel "
     "by dy pixels instead.",
     "amount?:number, ctrl?:bool, dy?:number, shift?:bool, "
     "window?:string, x?:number, y?:number",
     remote::UiAction, remote::Returns<remote::Done>()},
};

// Every method's row, by name.
//
// This replaced four separate std::set<std::string> -- kNoPartDoc (166 names),
// kNotInBatch (31), kDeferrable (10) and IsUiAction -- none of which sat next
// to a handler, so adding a method meant remembering four places and no test
// compared them. Building it found three names that were in those lists for
// methods that DO NOT EXIST (export_mesh, move_feature, rename_feature): dead
// entries a list apart from its handlers accumulates in silence.
// docs/architecture.md#the-remote-json-rpc.
// The areas describe's index groups the surface by
// (docs/scripting/rpc.md#describe), in the index's order: the method areas
// AllMethodTables files every row under, then the vocabularies. An agent
// reads this list first, so a name is the word it would guess and a summary
// is one line.
std::span<const DescribeAreaDef> DescribeAreas() {
  static constexpr DescribeAreaDef areas[] = {
      {"session",
       "The connection and the app: batch (many calls as one transaction), "
       "describe, ping, get_state, undo/redo, background jobs, crash "
       "reports, settings and keymap.",
       false},
      {"project",
       "The project and its history: new/open/save, part and assembly tabs, "
       "variables, tables, units, folders, checkpoints, branches and merges, "
       "git remotes, autosave, generated components.",
       false},
      {"io",
       "Files in and out: import_step reads every 3D format, import_sketch a "
       "DXF or SVG into a sketch; STEP, STL, BREP and visual exports (an "
       "area's own exporters stay in it: describe(query='export')).",
       false},
      {"modeling",
       "Part features: add, modify, delete, suppress, roll back, preview; "
       "derived copies, feature templates, materials and appearance, mass "
       "overrides, literal lint.",
       false},
      {"sketch",
       "Sketch editing beyond add_feature: constraints, "
       "fillet/split/offset/mirror/pattern/hull, projected and traced "
       "geometry, scan candidates, reference images.",
       false},
      {"measure",
       "Measuring and checking geometry: check_geometry, mass_properties, "
       "measure, list_elements, sections, primitive fits, snapshots and "
       "comparisons, interference, insertion, seal and line-of-sight checks.",
       false},
      {"assembly",
       "Assemblies: occurrences, mates, relations, patterns, solving, "
       "attachment, edit in context, exploded views, assembly sequence, "
       "assembly cuts.",
       false},
      {"standard_parts",
       "Fasteners, bearings, rod ends, retaining rings and hose clamps in "
       "an assembly: sizes, place, fit, preload, seat checks.",
       false},
      {"bom",
       "The bill of materials: BOM and its export, part sources, part mass, "
       "reference parts, hand names, mass items and groups.",
       false},
      {"motion",
       "Motion studies, poses and videos, and the loads mates carry "
       "(reaction cases).",
       false},
      {"routing",
       "Routed hoses, pipes and wires: routes, nodes, route types, clips, "
       "hose clamps on hose ends, openings, cut lists.",
       false},
      {"catalog", "Part catalogues: preview, import, query and export them.",
       false},
      {"configurations",
       "Configurations of a part or an assembly: add, set, activate, list.",
       false},
      {"drawings",
       "2D drawings: sheets, views, dimensions, notes, balloons, weld notes, "
       "harness views, export.",
       false},
      {"print",
       "3D printing and fits: printability, print profiles and processes, "
       "per-body print settings, print jobs, allowances, tolerances, "
       "stack-ups.",
       false},
      {"sheet_metal",
       "Sheet metal: rules, checks, bends and the DXF flat pattern.", false},
      {"tubes",
       "Tube frames: rules, member checks, cut lists and bend schedules.",
       false},
      {"studies",
       "FEM studies: simulation geometry, loads, refinements, mesh, run, "
       "results, probes, topology optimisation.",
       false},
      {"requirements",
       "Requirements, assertions, evidence, design sweeps and optimisation.",
       false},
      {"cam",
       "CAM jobs: machines, job parts and fixtures, setups, operations, "
       "toolpaths, verify, simulate, post.",
       false},
      {"view",
       "The viewport: camera, named views, face picks, screenshots, "
       "render_sheet, path-traced stills, render options.",
       false},
      {"gui",
       "Driving the GUI as a user does: menus, items, popups, keys, viewport "
       "clicks and drags (needs a window).",
       false},
      {"feature_types",
       "Every add_feature type and sketch entity type, each field with its "
       "unit, and the type's typed contract (help('feature/<Type>') has its "
       "format).",
       true},
      {"materials",
       "The material library: each slug's density, modulus, Poisson's ratio, "
       "strengths and thermal data.",
       true},
      {"enums",
       "The other vocabularies a call takes: constraint kinds and their "
       "value units, mate types, relation and joint kinds, route kinds, "
       "opening shapes, extrude modes, axis kinds, drawing dim kinds, views.",
       true}};
  return areas;
}

// Every module's table and its area, in describe's order: the one list of
// them. A table's rows are in its area unless a row names another
// (MethodDoc::area), so a new method cannot be left out of the index.
std::span<const MethodTable> AllMethodTables() {
  static const MethodTable tables[] = {
      {"session", kServerMethods},
      {"view", kViewMethods},
      {"session", kSettingsMethods},
      {"project", kTabMethods},
      {"gui", kUiMethods},
      {"modeling", remote::ModelingMethodDocs()},
      {"project", remote::ProjectMethodDocs()},
      {"modeling", remote::TemplateMethodDocs()},
      {"assembly", remote::AssemblyMethodDocs()},
      {"assembly", remote::AssemblyCutMethodDocs()},
      {"motion", remote::MotionMethodDocs()},
      {"motion", remote::ReactionsMethodDocs()},
      {"motion", remote::SpringsMethodDocs()},
      {"routing", remote::RoutingMethodDocs()},
      {"measure", remote::MeasureMethodDocs()},
      {"measure", remote::ContactMethodDocs()},
      {"measure", remote::CheckModelMethodDocs()},
      {"print", remote::PrintFitMethodDocs()},
      {"catalog", remote::CatalogMethodDocs()},
      {"cam", remote::CamMethodDocs()},
      {"drawings", remote::DrawingMethodDocs()},
      {"configurations", remote::ConfigurationMethodDocs()},
      {"sheet_metal", remote::SheetMetalMethodDocs()},
      {"tubes", remote::TubeMethodDocs()},
      {"bom", remote::SourcesMethodDocs()},
      {"print", remote::PrintMethodDocs()},
      {"studies", remote::SimulationMethodDocs()},
      {"requirements", remote::RequirementMethodDocs()}};
  return tables;
}

const char* MethodArea(const std::string& method) {
  static const std::map<std::string, const char*> byName = [] {
    const auto isMethodArea = [](const char* name) {
      for (const DescribeAreaDef& a : DescribeAreas())
        if (!a.vocabulary && std::string_view(a.name) == name)
          return true;
      return false;
    };
    std::map<std::string, const char*> out;
    for (const MethodTable& table : AllMethodTables()) {
      if (!isMethodArea(table.area))
        throw std::logic_error(std::string("AllMethodTables: '") + table.area +
                               "' is not a method area");
      for (const remote::MethodDoc& d : table) {
        const char* area = d.area ? d.area : table.area;
        if (!isMethodArea(area))
          throw std::logic_error(std::string("MethodDoc row '") + d.name +
                                 "': area '" + area +
                                 "' is not a method area of DescribeAreas()");
        out.emplace(d.name, area);
      }
    }
    return out;
  }();
  const auto it = byName.find(method);
  return it == byName.end() ? nullptr : it->second;
}

const remote::MethodDoc* FindMethod(const std::string& m) {
  static const std::map<std::string, const remote::MethodDoc*> byName = [] {
    std::map<std::string, const remote::MethodDoc*> out;
    for (const auto& table : AllMethodTables())
      for (const remote::MethodDoc& d : table)
        out.emplace(d.name, &d);
    return out;
  }();
  const auto it = byName.find(m);
  return it == byName.end() ? nullptr : it->second;
}

std::string UnknownMethodError(const std::string& method) {
  std::vector<std::string> names;
  for (const auto& t : AllMethodTables())
    for (const auto& d : t)
      names.emplace_back(d.name);
  const std::vector<std::string> close = CloseNames(method, names);
  std::string msg = "unknown method '" + method + "'";
  if (!close.empty()) {
    msg += "; close: ";
    for (size_t i = 0; i < close.size(); i++)
      msg += (i ? ", " : "") + close[i];
  }
  // import_stl, import_mesh, import_obj: an agent asks for the format by
  // name, and edit distance cannot get from there to import_step.
  std::string lower = method;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  bool importLike = lower.find("import") != std::string::npos;
  if (lower.find("export") == std::string::npos)
    // Not "ply": every apply_* would look like an import (import_ply has
    // "import" in it already).
    for (const char* format : {"stl", "obj", "glb", "gltf", "step", "stp",
                               "iges", "igs", "brep", "dxf", "svg"})
      importLike = importLike || lower.find(format) != std::string::npos;
  if (importLike)
    msg += ". Every 3D file -- STEP, IGES, STL, OBJ, PLY, glTF, BREP -- is "
           "read by "
           "import_step (an STL's planes, cylinders, cones and spheres "
           "rebuilt as true faces with `representation: recognize`), and a "
           "DXF or SVG into a sketch by import_sketch";
  msg += ". describe with no arguments lists every method";
  return msg;
}

// The flags of `m`, or 0 for a method we do not know. An unknown method having
// no flags is what keeps the part gate below quiet about it -- a typo must
// fall through to "unknown method", not be answered with "switch to a part
// tab", which sends the caller hunting a problem that does not exist.
uint8_t MethodFlags(const std::string& m) {
  const remote::MethodDoc* d = FindMethod(m);
  return d == nullptr ? uint8_t{0} : d->flags;
}

// Every method any module documents. The describe tables are the registry
// (a branch without a row is caught by its own test), so this needs no
// second list to drift out of step.
// A batch's `regen.warnings`, with the rows whose `warning` text is the same
// folded into one: {warning, count, features: [{index, name, ...}], more?}.
// Fifty cuts that each missed every body were fifty rows of one sentence. A
// warning only one feature has keeps its row as a single call answers it
// (docs/scripting/rpc.md#batch).
static remote::BatchRegen
FoldRepeatedWarnings(const remote::RegenSummary& regen) {
  constexpr size_t kListed = 10;
  remote::BatchRegen out;
  out.ok = regen.ok;
  out.failed = regen.failed;
  out.owners = regen.owners;
  out.unbuilt = regen.unbuilt;
  out.assemblies = regen.assemblies;
  out.executed = regen.executed;
  out.cached = regen.cached;
  std::map<std::string, size_t> count;
  for (const remote::RegenWarning& row : regen.warnings)
    count[row.warning]++;
  std::map<std::string, size_t> folded; // text -> its row in `out`
  for (const remote::RegenWarning& row : regen.warnings) {
    if (row.warning.empty() || count[row.warning] < 2) {
      out.warnings.push_back({row.index, row.name, row.warning,
                              row.face_appearance, std::nullopt, std::nullopt,
                              std::nullopt});
      continue;
    }
    const remote::BatchWarningFeature feature{row.index, row.name,
                                              row.face_appearance};
    const auto it = folded.find(row.warning);
    if (it == folded.end()) {
      folded[row.warning] = out.warnings.size();
      remote::BatchRegenWarning& entry = out.warnings.emplace_back();
      entry.warning = row.warning;
      entry.count = count[row.warning];
      entry.features = std::vector<remote::BatchWarningFeature>{feature};
      continue;
    }
    remote::BatchRegenWarning& entry = out.warnings[it->second];
    if (entry.features->size() < kListed)
      entry.features->push_back(feature);
    else
      entry.more = entry.more.value_or(0) + 1;
  }
  return out;
}

static bool IsKnownMethod(const std::string& m) {
  return FindMethod(m) != nullptr;
}

// Whether a batch call's params hold a {"$ref": n} anywhere.
static bool ContainsRef(const json& v) {
  if (v.is_object()) {
    if (v.contains("$ref"))
      return true;
    for (const auto& [k, e] : v.items())
      if (ContainsRef(e))
        return true;
  } else if (v.is_array()) {
    for (const json& e : v)
      if (ContainsRef(e))
        return true;
  }
  return false;
}

// Why a batch refuses this call for what it is GIVEN, or "" when it does not.
// NotInBatch refuses a whole method; these switch tabs, or make an edit no
// undo history holds, only with some parameters, so the same verb on the
// active tab stays batchable (docs/scripting/rpc.md#batch). A value a $ref
// stands in for is judged when its call runs, with the value resolved.
// tests/batch_rollback_gate.py reads the methods named here as covered.
static std::string BatchRefusalFor(const ui::AppState& state,
                                   const std::string& method,
                                   const json& params) {
  if (!params.is_object())
    return {};
  const ui::PartSlot* active =
      state.activePart >= 0 &&
              state.activePart < static_cast<int>(state.parts.size())
          ? &state.parts[static_cast<size_t>(state.activePart)]
          : nullptr;
  const auto switches = [&](const ui::PartSlot& slot,
                            const char* what) -> std::string {
    if (&slot == active)
      return {};
    return "names " + std::string(what) + " '" + slot.name +
           "', which is not the active tab: it would switch to it, and a "
           "batch's rollback cannot switch back";
  };
  // The tab `key` names, found as SelectJob/SelectDrawing find it: by stable
  // id or by name. One they do not find is the handler's to refuse, and
  // nothing has moved by then.
  const auto otherTab = [&](const char* key, ui::DocKind kind,
                            const char* what) -> std::string {
    if (!params.contains(key) || ContainsRef(params.at(key)))
      return {};
    const json& which = params.at(key);
    for (const ui::PartSlot& slot : state.parts)
      if (slot.kind == kind &&
          (which.is_number_integer() ? slot.id == which.get<uint64_t>()
           : which.is_string()       ? slot.name == which.get<std::string>()
                                     : false))
        return switches(slot, what);
    return {};
  };
  const auto declares = [](const remote::MethodDoc& row, const char* key) {
    const std::vector<std::string> keys =
        remote::contract::ParamNames(row.params);
    return std::find(keys.begin(), keys.end(), key) != keys.end();
  };
  // Every verb of the CAM and drawing modules that takes the tab it acts on.
  for (const remote::MethodDoc& row : remote::CamMethodDocs())
    if (method == row.name)
      return declares(row, "job") ? otherTab("job", ui::DocKind::Job, "job")
                                  : std::string();
  for (const remote::MethodDoc& row : remote::DrawingMethodDocs())
    if (method == row.name)
      return declares(row, "drawing")
                 ? otherTab("drawing", ui::DocKind::Drawing, "drawing")
                 : std::string();
  // Studies run and kept are what no rollback takes back.
  if (method == "check_model" && params.contains("run") &&
      params.at("run").is_array())
    for (const json& r : params.at("run"))
      if (r == "motion" || r == "studies")
        return "runs studies and keeps their results, which a batch's "
               "rollback cannot take back";
  // A component claimed, or an update applied, switches to its part's tab.
  const bool applies = params.contains("apply") &&
                       params.at("apply").is_boolean() &&
                       params.at("apply").get<bool>();
  if (method == "claim_component" ||
      (method == "update_component" && applies)) {
    if (!params.contains("part_id") ||
        !params.at("part_id").is_number_integer())
      return {};
    const uint64_t id = params.at("part_id").get<uint64_t>();
    for (const ui::PartSlot& slot : state.parts)
      if (slot.id == id && slot.kind == ui::DocKind::Part)
        return switches(slot, "part");
    return {};
  }
  // A simulation's calls act on a simulation tab without switching to it,
  // except where they would make one (add_study on a part or an assembly
  // that has none) or show one (the display calls, which bring it forward,
  // and exit_simulation, which goes back to its subject).
  {
    const bool display = method == "enter_simulation" ||
                         method == "set_result_display" ||
                         method == "set_mesh_display";
    if (method == "exit_simulation" && state.sim)
      return "leaves the simulation tab for its subject's, and a batch's "
             "rollback cannot switch back";
    if ((display || method == "add_study") && !ContainsRef(params)) {
      // rpc-params: simulation
      const uint64_t front = ui::ActiveSimSlotId(state);
      uint64_t named = 0;
      if (params.contains("simulation"))
        for (const ui::PartSlot& slot : state.parts)
          if (slot.kind == ui::DocKind::Simulation &&
              ((params.at("simulation").is_string() &&
                slot.name == params.at("simulation").get<std::string>()) ||
               (params.at("simulation").is_number_unsigned() &&
                slot.id == params.at("simulation").get<uint64_t>())))
            named = slot.id;
      if (display && (named != 0 ? named != front : front == 0))
        return "shows a simulation that is not the active tab: it would "
               "switch to it, and a batch's rollback cannot switch back";
      // rpc-params: subject
      const ui::PartSlot* target = active;
      if (method == "add_study" && params.contains("subject"))
        for (const ui::PartSlot& slot : state.parts)
          if ((params.at("subject").is_string() &&
               slot.name == params.at("subject").get<std::string>()) ||
              (params.at("subject").is_number_unsigned() &&
               slot.id == params.at("subject").get<uint64_t>()))
            target = &slot;
      if (method == "add_study" && named == 0 &&
          (front == 0 || params.contains("subject")) && target != nullptr &&
          !params.contains("simulation") &&
          ui::SimulationSlotsFor(state, target->id).empty())
        return "would make '" + target->name +
               "' its first simulation, a tab of its own, which a batch's "
               "rollback cannot take away -- add one study first, outside "
               "the batch";
    }
  }
  // The diff solids written as files: measuring alone (and drawing the
  // delta on the part, a display) is the batch's to undo, a file is not.
  if (method == "compare_geometry")
    for (const char* key : {"missing_path", "extra_path"})
      if (params.contains(key))
        return "is given `" + std::string(key) +
               "`, which writes the diff to a file, and a batch's rollback "
               "cannot take a file back";
  // A run is made on a copy; `leave_at` then poses the live assembly at one
  // of its samples, writing placements and mate values with no snapshot,
  // as set_motion_pose does.
  if (method == "run_motion_study")
    for (const char* key : {"leave_at", "leave_at_deg", "leave_at_mm"})
      if (params.contains(key))
        return "is given `" + std::string(key) +
               "`, which poses the assembly with no undo snapshot, so a "
               "batch's rollback cannot put it back";
  // A part variable's rename rewrites the requirements reading it outside
  // the part's command; a project variable's is a project-history entry,
  // which the rollback unwinds. The scope is decided as the handler does.
  if (method == "rename_variable") {
    if (ContainsRef(params) || !params.contains("name") ||
        !params.at("name").is_string())
      return {};
    const std::string name = params.at("name").get<std::string>();
    std::string scope;
    if (params.contains("scope") && params.at("scope").is_string())
      scope = params.at("scope").get<std::string>();
    else
      scope = ui::FindProjectParameter(state, name) != nullptr ||
                      !state.document ||
                      state.document->FindParameter(name) == nullptr
                  ? "project"
                  : "part";
    if (scope == "part")
      return "renames the part variable '" + name +
             "', and the requirements reading it are rewritten outside the "
             "part's undo history, where a batch's rollback cannot reach";
  }
  return {};
}

// The id of the part slot holding `doc`, or 0. An identity lookup, not a
// read: PartDocById audits every part it hands out, and an undo leaves the
// parts linked to the active one behind until the next gate
// (docs/modeling/derived.md#nothing-may-miss-a-gate).
static uint64_t PartSlotIdOf(const ui::AppState& state, const Document* doc) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == ui::DocKind::Part &&
        (static_cast<int>(i) == state.activePart
             ? state.document.get()
             : state.parts[i].doc.get()) == doc)
      return state.parts[i].id;
  return 0;
}

json ActiveRevision(ui::AppState& state) {
  if (state.activePart < 0 ||
      state.activePart >= static_cast<int>(state.parts.size()))
    return nullptr;
  const uint64_t slot = state.parts[state.activePart].id;
  if (state.document)
    return remote::PartRevision(*state.document, slot);
  if (state.assembly)
    return remote::RevisionJson(slot, state.assembly->InstanceId(),
                                state.assembly->Revision());
  if (state.job)
    return remote::RevisionJson(slot, state.job->InstanceId(),
                                state.job->Revision());
  return nullptr;
}

json JobSlotRevision(const ui::AppState& state, size_t slot) {
  if (slot >= state.parts.size() || state.parts[slot].kind != ui::DocKind::Job)
    return nullptr;
  const cam::JobDocument* job = static_cast<int>(slot) == state.activePart
                                    ? state.job.get()
                                    : state.parts[slot].job.get();
  if (job == nullptr)
    return nullptr;
  return remote::RevisionJson(state.parts[slot].id, job->InstanceId(),
                              job->Revision());
}

// What the active tab is, for a refusal: "a part", "an assembly", ...
static const char* ActiveKindName(const ui::AppState& state) {
  return state.document   ? "a part"
         : state.assembly ? "an assembly"
         : state.drawing  ? "a drawing"
         : state.job      ? "a CAM job"
         : state.sim      ? "a simulation"
                          : "empty";
}

// The revision guard (docs/scripting/rpc.md#the-revision-guard): the call
// carries the revision of the document it was built from, and runs only if
// that document is still exactly that -- the same tab, the same document
// instance (not reopened or replaced) and the same version. The document is
// the active tab's (a part, an assembly or a CAM job), except for a CAM
// call that names its `job`, which acts on that job whichever tab is in
// front, and so is checked against it.
static void CheckExpectedRevision(ui::AppState& state, const std::string& m,
                                  const remote::RpcParams& p,
                                  const json& expected) {
  json current;
  std::string kind;
  const char* area = MethodArea(m);
  if (area != nullptr && std::string_view(area) == "cam" && p.contains("job")) {
    const json& which = p.at("job");
    std::optional<size_t> found;
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].kind == ui::DocKind::Job &&
          (which.is_number()
               ? state.parts[i].id == which.get<uint64_t>()
               : which.is_string() &&
                     state.parts[i].name == which.get<std::string>()))
        found = i;
    if (!found)
      return; // the handler refuses the job it cannot find, by name
    current = JobSlotRevision(state, *found);
    kind = "a CAM job";
  } else {
    current = ActiveRevision(state);
    kind = ActiveKindName(state);
  }
  const std::string at = "/params/expect_revision";
  const std::string unchanged = " Nothing was changed.";
  if (current.is_null())
    throw remote::ContractError(
        m, "stale_revision", at, "a part, an assembly or a CAM job", expected,
        m +
            ": expect_revision guards a write to a part, an assembly or a "
            "CAM job, and the active tab is " +
            kind + " — switch to the document (set_active_part)." + unchanged);
  if (expected == current)
    return;
  std::string why;
  if (expected.value("part_id", uint64_t{0}) !=
      current.value("part_id", uint64_t{0}))
    why = "it names part " + expected.value("part_id", json()).dump() +
          " and the tab it acts on is " + current["part_id"].dump() + ", " +
          kind + " — switch tabs, or take the revision of this one";
  else if (expected.value("session", "") != current.value("session", ""))
    why = "it was taken from another server session";
  else if (expected.value("instance", uint64_t{0}) !=
           current.value("instance", uint64_t{0}))
    why = std::string("the ") +
          (kind == "a part" ? "part" : kind.substr(kind.find(' ') + 1)) +
          " was reopened or replaced since";
  else
    why = std::string(kind == "a part" ? "the part has regenerated"
                                       : "it has changed") +
          " since (version " + expected.value("version", json()).dump() +
          ", now " + current["version"].dump() + ")";
  throw remote::ContractError(
      m, "stale_revision", at, current, expected,
      m + ": the revision this call was built from is stale: " + why +
          ". Re-read it (get_state, list_occurrences, list_cam_setups) and "
          "rebuild the call from what is there now." +
          unchanged);
}

namespace remote {
namespace {

// An exception nothing can catch: thrown from a noexcept function, so the
// runtime goes straight to std::terminate.
[[gnu::noinline]] void ThrowPastEveryCatch() noexcept {
  std::rethrow_exception(std::make_exception_ptr(
      std::runtime_error("debug_crash: an exception nothing catches")));
}
} // namespace

// debug_crash's payload. Its own function, never inlined, so a report's
// stack names it (tests/crash_report_smoke.py looks for it).
enum class DebugCrashKind {
  Segv,
  Abort,
  Exception,
  SystemFault,
  HeapCorruption,
  Sigpipe
};
[[gnu::noinline]] [[noreturn]] void DebugCrash(DebugCrashKind kind) {
  LOG_WARN("debug_crash: crashing on purpose");
  if (kind == DebugCrashKind::Segv) {
    volatile int* p = nullptr;
    *p = 1; // NOLINT: the point
  } else if (kind == DebugCrashKind::Exception) {
    ThrowPastEveryCatch();
  } else if (kind == DebugCrashKind::SystemFault) {
    // On a thread of its own: on Windows a worker's next frame up is
    // mcfgthread's, which is what lost this kind of crash's report.
    std::thread(platform::FaultInSystemCopy).join();
  } else if (kind == DebugCrashKind::HeapCorruption) {
    platform::CorruptHeapUnderLock();
  } else if (kind == DebugCrashKind::Sigpipe) {
#ifndef _WIN32
    // What a client that vanished mid-answer did to the app before the
    // socket was written with MSG_NOSIGNAL: a plain write() to a pipe with
    // no reader raises SIGPIPE, whose default action is a silent exit.
    int fds[2];
    if (::pipe(fds) == 0) {
      ::close(fds[0]);
      const char byte = 0;
      [[maybe_unused]] auto n = ::write(fds[1], &byte, 1);
    }
#endif
  }
  std::abort();
}

// debug_fault occ_fault: a null write inside an OCC signal scope, which must
// come back as that call's failure, on this thread and on one of its own
// (cad/OccSignals.h: on Windows the two reach different handlers).
[[gnu::noinline]] void NullWrite() {
  // The pointer itself volatile: a null constant is undefined behaviour the
  // compiler may assume away, and mingw's GCC dropped the whole call.
  volatile int* volatile p = nullptr;
  *p = 1; // NOLINT: the point
}
DebugFaultAnswer FaultInOccScope() {
  const auto fault = [] {
    return occsig::RunCatchingOccSignals([] { NullWrite(); })
        .value_or("(returned: the fault did not happen)");
  };
  DebugFaultAnswer out;
  out.this_thread = fault();
  std::string worker;
  std::thread([&] { worker = fault(); }).join();
  out.worker_thread = worker;
  return out;
}

// debug_returns deliberately breaks its closed DebugReturnsAnswer row so
// LOBOLE_STRICT_RETURNS=1 catches /result/undeclared.
nlohmann::json DebugReturnsDrift() {
  return {{"declared", true}, {"undeclared", true}};
}

// ping's `renderer`, which set_settings {gpu_device} answers with too.
RendererStatusRow RendererStatusOf(const ui::AppState& state) {
  const ui::AppState::RendererStatus& r = state.renderer;
  RendererStatusRow out;
  out.state = r.lost && r.backstop ? "lost" : r.state;
  if (r.state == "unavailable")
    out.unavailable = RendererUnavailable{
        r.unavailableStep, r.unavailableResult, r.tried, r.unavailableReason};
  for (const auto& d : r.skipped)
    out.skipped.push_back({d.device, d.driver, d.why});
  if (r.rebuilds > 0)
    out.last_rebuild = RendererRebuild{r.lastRebuildReason, r.lastRebuildFrom,
                                       r.lastRebuildTo, r.lastRebuildMs};
  out.device = r.device;
  out.type = r.type;
  out.software = r.software;
  out.driver = r.driver;
  out.fallback = r.fallback;
  out.reason = r.reason;
  out.forced = r.forced;
  out.restarted = r.restarted;
  out.ray_tracing = r.rayTracing;
  out.missing = r.missing;
  // `lost` is the lost STATE: a loss being rebuilt is not one, and no
  // request is answered while it is (the queue waits).
  out.lost = r.lost && r.backstop;
  out.lost_reason = r.lost ? r.lostReason : std::string();
  out.rebuilds = r.rebuilds;
  return out;
}

// set_settings {gpu_retry: device}: "Try this device again", which is not a
// preference and is not saved. Taken out of `raw` and checked: a device that
// is not on the skip list is refused, naming those that are.
static std::string TakeGpuRetry(const ui::AppState& state, json& raw) {
  if (!raw.is_object() || !raw.contains("gpu_retry"))
    return {};
  const json v = raw["gpu_retry"];
  raw.erase("gpu_retry");
  std::string skipped;
  for (const auto& d : state.renderer.skipped)
    skipped += (skipped.empty() ? "'" : ", '") + d.device + "'";
  const std::string accepted = skipped.empty()
                                   ? "no device is skipped on this start"
                                   : "it takes a skipped device: " + skipped;
  if (!v.is_string())
    throw std::runtime_error("gpu_retry must be a device name; " + accepted);
  const std::string name = v.get<std::string>();
  // A --headless bring-up that failed: any name tries the renderer again
  // when it is next asked for (gpuowners::AtFrameBoundary).
  if (state.renderer.state == "unavailable")
    return name.empty() ? std::string("renderer") : name;
  for (const auto& d : state.renderer.skipped)
    if (d.device == name)
      return name;
  throw std::runtime_error("gpu_retry is '" + name + "'; " + accepted);
}

// set_settings, applied: validated first, so a rejected value leaves
// nothing half-applied, and saved before it is applied.
SetSettingsAnswer ApplySettingsRequest(ui::AppState& state, const json& rawIn) {
  const settings::Settings before = state.settings;
  json raw = rawIn;
  const std::string retry = TakeGpuRetry(state, raw);
  std::string error;
  if (!settings::ApplyJson(state.settings, raw, &error))
    throw std::runtime_error(error);
  // Persist NOW rather than arming the window's debounce: that debounce is
  // pumped by the GUI main loop, which a --headless instance does not run,
  // so a scripted change would apply and then never reach the file. And
  // BEFORE applying: a save that fails is refused, and a refused call
  // leaves the preferences as they were, not changed for this session only.
  if (!settings::Save(state.settings, state.settingsSaved, &error)) {
    state.settings = before;
    throw std::runtime_error("could not save settings: " + error);
  }
  ui::ApplySettings(state);
  // The font atlas is rebuilt between frames, on request: ApplySettings
  // only moves the number, so a scripted font size changed nothing on
  // screen until something else asked.
  if (before.uiFontScale != state.settings.uiFontScale)
    state.fontRebuildRequested = true;
  state.settingsSaved = state.settings;
  state.settingsDirtyAt = -1.0;
  if (!retry.empty())
    state.gpuRetry = retry; // the next frame boundary acts on it
  SetSettingsAnswer out;
  static_cast<SettingsValues&>(out) = ReadBackStrict<SettingsValues>(
      settings::ToJson(state.settings), "set_settings");
  return out;
}

namespace {
// set_settings {gpu_device} on an instance that renders: applied at once,
// and answered once the frame boundary has acted on it -- rebuilt onto the
// device the ladder now puts first, found it is the same device, or (a
// rebuild that failed) reached the backstop
// (docs/rendering/README.md#rebuilding-the-device).
class SettingsParking final : public Parking {
public:
  explicit SettingsParking(SetSettingsAnswer answer)
      : m_answer(std::move(answer)) {}
  Next Poll(ui::AppState& state, const RpcParams& params,
            json& answer) override {
    (void)params.raw(); // every key was read when it was applied
    const ui::AppState::RendererStatus& r = state.renderer;
    if (!r.backstop &&
        (r.appliedPreference != state.settings.gpuDevice ||
         r.preferenceWaiting || r.lost || !state.gpuRetry.empty()))
      return Next::Wait;
    SetSettingsAnswer out = m_answer;
    out.renderer = RendererStatusOf(state);
    answer = Answer(out);
    return Next::Answer;
  }

private:
  SetSettingsAnswer m_answer;
};
} // namespace

std::unique_ptr<Parking> ParkSettingsRequest(ui::AppState& state,
                                             const std::string& method,
                                             RpcParams& params) {
  if (method != "set_settings" || state.renderer.device.empty() ||
      !params.raw().is_object() ||
      !(params.raw().contains("gpu_device") ||
        params.raw().contains("gpu_retry")))
    return nullptr;
  // A value the handler would refuse is left to it: nothing parks, nothing
  // changes, and the refusal is its.
  settings::Settings probe = state.settings;
  std::string error;
  json raw = params.raw();
  try {
    (void)TakeGpuRetry(state, raw);
  } catch (const std::exception&) {
    return nullptr;
  }
  if (!settings::ApplyJson(probe, raw, &error))
    return nullptr;
  return std::make_unique<SettingsParking>(
      ApplySettingsRequest(state, params.raw()));
}
} // namespace remote

// A get_state row's schema by its feature type (below), and the same taking
// the keys StateFeature lists as any value.
const nlohmann::json* StateFeatureSchemaOf(const std::string& type);
const nlohmann::json* StateFeatureRowSchemaOf(const std::string& type);

// --- the answers of the typed rows above (results/DispatchResults.h) -------
namespace remote {
namespace {

// A state-dir file and its text, when it exists (crash_reports).
std::optional<CrashFileText> StateFileText(const std::filesystem::path& f) {
  std::error_code ec;
  if (!std::filesystem::exists(f, ec))
    return std::nullopt;
  std::ifstream in(f, std::ios::binary);
  return CrashFileText{f.string(),
                       std::string((std::istreambuf_iterator<char>(in)),
                                   std::istreambuf_iterator<char>())};
}

// A visual override, each part only when it is set.
StateLook StateLookOf(const Appearance& look) {
  StateLook out;
  if (look.color)
    out.color = Xyz(*look.color);
  if (look.roughness)
    out.roughness = *look.roughness;
  if (look.metallic)
    out.metallic = *look.metallic;
  if (look.anisotropy)
    out.anisotropy = *look.anisotropy;
  if (look.brush)
    out.brush = CADMaterials::BrushModeName(*look.brush);
  if (look.brushAxis)
    out.brush_axis = Xyz(*look.brushAxis);
  if (look.clearcoat)
    out.clearcoat = *look.clearcoat;
  if (look.clearcoatRoughness)
    out.clearcoat_roughness = *look.clearcoatRoughness;
  if (look.painted)
    out.painted = true;
  return out;
}

// One feature of get_state: what its serializer wrote (the keys every
// feature has, typed; its type's own in `more`), then what get_state adds.
StateFeature StateFeatureOf(ui::AppState& state, Document& doc, size_t i) {
  const Feature& feature = *doc.GetFeature(i);
  StateFeature f;
  f.more.value =
      readback::StateFeatureParams(DocumentIO::FeatureToJson(feature));
  ReadBackPartial(f.more.value, f);
  f.index = i;
  // Regeneration errors, so remote callers see WHY a feature contributed
  // nothing instead of silently reading stale bodies.
  if (!feature.GetError().empty()) {
    f.error = feature.GetError();
    // Failure downstream of another failure — usually collateral; fix
    // the first red feature first.
    if (feature.ErrorAfterEarlierFailure())
      f.after_earlier_failure = true;
  }
  // Not built: a heavy feature building off the frame, its build
  // cancelled, or waiting behind one
  // (docs/ui/long-operations.md#heavy-features).
  if (const char* b = BuildStateName(doc.BuildStateOf(feature.GetId())))
    f.build = b;
  // Non-fatal advisory (e.g. a cut that intersected nothing): the feature
  // built a valid result, but likely not the intended one.
  if (!feature.GetWarning().empty())
    f.warning = feature.GetWarning();
  // Face appearances whose face is gone (v164): kept, and said.
  if (!feature.UnresolvedFaceLooks().empty())
    f.face_appearance_unresolved = feature.UnresolvedFaceLooks();
  // A datum fitted to a body says what the last regeneration fitted
  // (docs/modeling/README.md#datums-on-a-scan): fit_primitive's reply, kept
  // by the feature as JSON.
  if (const auto* dp = dynamic_cast<const DatumPlaneFeature*>(&feature);
      dp != nullptr && dp->FitReport().is_object())
    f.fitted =
        ReadBackStrict<FitResultRow>(dp->FitReport(), "get_state fitted");
  if (const auto* da = dynamic_cast<const DatumAxisFeature*>(&feature);
      da != nullptr && da->FitReport().is_object())
    f.fitted =
        ReadBackStrict<FitResultRow>(da->FitReport(), "get_state fitted");
  // A Derived copy says whether its source has moved (v84): true/false,
  // or null when the source is not loaded — unknown is not fresh.
  // A hole-pattern copy says the same
  // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
  if (derived::IsLink(feature)) {
    std::string why;
    const std::optional<bool> stale =
        ui::DerivedStale(state, feature, &doc, &why);
    Nullable<bool> known;
    known = stale;
    f.stale = known;
    if (stale == std::optional<bool>{true} && !why.empty())
      f.stale_reason = why; // transitive: names the part behind
    f.follow = derived::LinkFollows(feature);
  }
  // A template instance says whether the library has moved on from the
  // definition it expands (true/false, or null when the library has no
  // template by its name), and which features it expanded into
  // (docs/modeling/templates.md#rpcs). The definition itself is in the
  // row already; it is what the instance builds.
  if (auto* tf = dynamic_cast<const TemplateFeature*>(&feature)) {
    Nullable<bool> changed;
    changed = ui::TemplateChanged(state, *tf);
    f.template_changed = changed;
    f.expanded = ReadBackStrict<std::vector<StateExpandedRow>>(
        tf->ExpandedRows(), "get_state expanded");
  }
  // A hole pattern's holes and joint frame, in the part
  // (docs/modeling/holes-and-threads.md#hole-patterns): what a copy, a mate
  // and a script read of it.
  if (auto* hp = dynamic_cast<const HolePatternFeature*>(&feature);
      hp != nullptr && hp->GetError().empty()) {
    const glm::dmat4& m = hp->JointFrame();
    const auto v = [](const glm::dvec3& p) {
      return std::array<double, 3>{p.x, p.y, p.z};
    };
    const glm::dvec3 z(m[2]);
    auto& holes = f.holes.emplace();
    for (const PatternHole& h : hp->Holes())
      holes.push_back({h.id, v(h.position), v(z)});
    f.joint_frame = StateJointFrame{v(glm::dvec3(m[3])), v(glm::dvec3(m[0])),
                                    v(glm::dvec3(m[1])), v(z)};
  }
  // A worm, a wheel, a cam profile or a snap hook says what it built: a
  // report of its own shape per type (FeatureReports.h).
  if (auto report = FeatureReportOf(feature))
    std::visit(
        [&f](const auto& r) {
          if constexpr (std::is_constructible_v<decltype(f.report),
                                                decltype(r)>)
            f.report = r;
        },
        *report);
  // What a mesh import became: counts only here; the import's own
  // reply lists every surface.
  if (auto* imp = dynamic_cast<const ImportFeature*>(&feature))
    if (json rec = interchange::RecognitionJson(*imp, false); !rec.is_null())
      f.recognition =
          ReadBackStrict<StateRecognition>(rec, "get_state recognition");
  return f;
}

// The revision of the part get_state describes, null when it has no slot.
Nullable<StateRevision> StateRevisionOf(const ui::AppState& state,
                                        const Document* doc) {
  Nullable<StateRevision> out;
  if (const uint64_t id = PartSlotIdOf(state, doc))
    out = ReadBackStrict<StateRevision>(PartRevision(*doc, id),
                                        "get_state revision");
  return out;
}

// describe's `materials`: each slug's properties, the ones it has.
std::map<std::string, DescribeMaterial> MaterialsMap() {
  std::map<std::string, DescribeMaterial> out;
  for (const std::string& slug : CADMaterials::MaterialLibrary::AllSlugs()) {
    const auto& mp = CADMaterials::MaterialLibrary::GetMaterial(
        CADMaterials::MaterialLibrary::MaterialTypeFromString(slug));
    DescribeMaterial& m = out[slug];
    m.name = mp.name;
    const auto put = [](std::optional<double>& at, double v) {
      if (v > 0.0)
        at = v;
    };
    put(m.density_kg_m3, mp.density);
    put(m.young_gpa, mp.youngGPa);
    put(m.poisson, mp.poisson);
    put(m.yield_mpa, mp.yieldMPa);
    put(m.ultimate_mpa, mp.ultimateMPa);
    put(m.interlayer_mpa, mp.interlayerMPa);
    if (mp.yieldStrainPct > 0.0) {
      m.yield_strain_pct = mp.yieldStrainPct;
      m.yield_strain_source = mp.yieldStrainBasis;
    }
    put(m.conductivity_w_mk, mp.conductivityWmK);
    put(m.expansion_per_k, mp.expansionPerK);
    if (!std::isnan(mp.serviceMaxC))
      m.service_max_c = mp.serviceMaxC;
    // A thermostatic bimetal's maker's constants
    // (docs/simulation/README.md#material-data).
    if (mp.specificCurvaturePerK > 0.0)
      m.bimetal = DescribeBimetal{
          mp.specificCurvaturePerK, mp.specificCurvatureTolerance,
          mp.specificDeflectionPerK, mp.linearFromC, mp.linearToC};
  }
  return out;
}

// frame_stats' phase split, by render::FramePhase.
FramePhases FramePhasesOf(const std::array<double, render::kPhaseCount>& ms) {
  static_assert(render::kPhaseCount == 5,
                "a frame phase was added: give FramePhases its member "
                "(results/DispatchResults.h)");
  using render::FramePhase;
  const auto at = [&](FramePhase p) { return ms[static_cast<size_t>(p)]; };
  return {at(FramePhase::Update), at(FramePhase::BuildUI), at(FramePhase::Wait),
          at(FramePhase::Record), at(FramePhase::Present)};
}

// frame_stats' per-pass GPU time.
FrameGpu FrameGpuOf(const ui::AppState& state) {
  FrameGpu out;
  out.supported = state.gpuStats.supported;
  out.samples = state.gpuStats.samples;
  out.shadow_ms = state.gpuStats.shadowMs;
  out.ssao_ms = state.gpuStats.ssaoMs;
  out.main_ms = state.gpuStats.mainMs;
  out.total_ms = state.gpuStats.totalMs;
  return out;
}

// frame_stats' device memory, read now (render/GpuDiagnostics.h).
FrameMemory FrameMemoryNow() {
  const gpudiag::MemoryReport r = gpudiag::Memory();
  FrameMemory out;
  out.budget = r.budget;
  constexpr double kMb = 1.0 / 1048576.0;
  for (const gpudiag::Heap& h : r.heaps) {
    FrameMemoryHeap& row = out.heaps.emplace_back();
    row.heap = static_cast<int>(h.index);
    row.device_local = h.deviceLocal;
    row.size_mb = static_cast<double>(h.sizeBytes) * kMb;
    if (r.budget) {
      row.budget_mb = static_cast<double>(h.budgetBytes) * kMb;
      row.usage_mb = static_cast<double>(h.usageBytes) * kMb;
    }
  }
  return out;
}

// What an undo or redo answers about the part tab it left: the part's
// regen, digest (against `before`), feature count and revision.
void StepOf(const ui::AppState& state, StepAnswer& out, const json& before) {
  const Document* doc = state.document.get();
  SetRegen(out, doc, before);
  if (doc == nullptr)
    return;
  out.feature_count = doc->FeatureCount();
  if (const uint64_t id = PartSlotIdOf(state, doc))
    out.revision =
        ReadBackStrict<StateRevision>(PartRevision(*doc, id), "undo revision");
}

// The whole settings struct, read back from settings::ToJson, so the
// answer follows the settings table (core/io/Settings.cpp kFields): a row
// the struct has no member for refuses the call, naming it.
GetSettingsAnswer SettingsAnswerOf(const ui::AppState& state) {
  json j = settings::ToJson(state.settings);
  j["path"] = settings::ConfigPath();
  j["devices"] = state.gpuDevices; // what gpu_device may be set to
  return ReadBackStrict<GetSettingsAnswer>(j, "get_settings");
}

} // namespace

json readback::Settings(const ui::AppState& state) {
  return Answer(SettingsAnswerOf(state));
}

namespace {
// Two reported values alike: numbers within a nanometre (a row through a
// client that writes floats its own way), everything else exactly.
bool SameReported(const json& x, const json& y) {
  if (x.is_number() && y.is_number())
    return std::abs(x.get<double>() - y.get<double>()) <= 1e-6;
  if (x.type() != y.type() && !(x.is_number() && y.is_number()))
    return false;
  if (x.is_array()) {
    if (x.size() != y.size())
      return false;
    for (size_t i = 0; i < x.size(); i++)
      if (!SameReported(x[i], y[i]))
        return false;
    return true;
  }
  if (x.is_object()) {
    if (x.size() != y.size())
      return false;
    for (auto it = x.begin(); it != x.end(); ++it)
      if (!y.contains(it.key()) || !SameReported(it.value(), y.at(it.key())))
        return false;
    return true;
  }
  return x == y;
}

// What changes a reported key, for the refusal.
const char* WhatMoves(const std::string& key) {
  if (key == "holes" || key == "joint_frame")
    return "anchor, origin_mm, rotation_deg, points_mm or sketch_id (a "
           "copy's holes are its source's: update_derived)";
  return "update_derived or set_derived_follow";
}
} // namespace

void TakeReportedEcho(ui::AppState& state, Document& doc, size_t index,
                      json& spec) {
  if (!spec.is_object())
    return;
  std::optional<json> row;
  for (const char* key : DocumentIO::kFeatureReportedKeys) {
    if (!spec.contains(key))
      continue;
    if (!row)
      row = Answer(StateFeatureOf(state, doc, index));
    const bool same = row->contains(key)
                          ? SameReported(spec.at(key), row->at(key))
                          : spec.at(key).is_null();
    if (!same)
      throw std::runtime_error(
          std::string("`") + key + "` is what get_state reports of '" +
          doc.GetFeature(index)->GetName() +
          "', not a field it takes, and the one sent differs from what it "
          "reports now: change " +
          WhatMoves(key) +
          " instead, or leave it out (sent back unchanged it is ignored: "
          "docs/scripting/rpc.md#a-row-sent-back)");
    spec.erase(key);
  }
}

void RefuseReportedKeys(const json& spec) {
  if (!spec.is_object())
    return;
  for (const char* key : DocumentIO::kFeatureReportedKeys)
    if (spec.contains(key))
      throw std::runtime_error(
          std::string("`") + key +
          "` is what get_state reports of a feature, not a field it takes: "
          "a new feature has nothing to report yet, so leave it out "
          "(docs/scripting/rpc.md#a-row-sent-back)");
}
json readback::DatumFit(const json& fit) {
  return Answer(ReadBackStrict<FitResultRow>(fit, "get_state fitted"));
}

json readback::StateFeatureParams(const json& written) {
  const std::string type = written.value("type", std::string());
  // The keys StateFeature lists are typed by it; the rest are the spec's.
  const json* schema = ::StateFeatureRowSchemaOf(type);
  if (schema == nullptr)
    throw std::logic_error("get_state: feature type '" + type +
                           "' has no kFeatureTypes row");
  try {
    ValidateInspectionValue(*schema, written, "get_state", "/feature");
  } catch (const ContractError& e) {
    throw std::logic_error("get_state: the " + type +
                           " row breaks its spec: " + e.what());
  }
  return written;
}

json readback::StateRecognition(const json& recognition) {
  return Answer(ReadBackStrict<remote::StateRecognition>(
      recognition, "get_state recognition"));
}
json readback::StateRevision(const json& revision) {
  return Answer(
      ReadBackStrict<remote::StateRevision>(revision, "get_state revision"));
}

} // namespace remote

json RemoteServer::HandleSemantic(const Request& request, ui::AppState& state,
                                  bool& handled, remote::RpcParams& p) {
  const std::string& m = request.method;
  Document* doc = state.document.get();
  handled = true;
  // A tessellation job's workers copy the document's shapes while the frames
  // run; a call about to run the kernel here (a boolean writes to its
  // arguments) waits until they are done. Two calls touch no shape and the
  // poll loops depend on them answering while a big assembly is still
  // appearing (docs/assemblies/README.md#opening-a-big-assembly).
  // The pump parked the call while the workers ran (JobGate,
  // RemoteUiActions.cpp), so this waits for nothing still working.
  if (ui::WaitsForTessellation(m))
    ui::FinishTessellationJobs(state);
  // Routes an open left to solve off the frame land before any call that
  // could read or move them, so no answer is about a run still in flight
  // (docs/assemblies/routing.md#solving-off-the-frame). The job's own
  // status and cancel are answered without waiting for it. The pump parked
  // the call while the job ran (JobGate, RemoteUiActions.cpp), so this
  // finds it done and joins nothing that is still working.
  if (ui::LandsRouteSolves(m))
    ui::LandRouteSolves(state);
  // The method's typed contract, if it has one (an inspection contract or a
  // typed row, docs/scripting/rpc.md#typed-contracts). ProcessPending has
  // checked a single call already; this is the check a batch's calls get
  // once their $refs are resolved.
  ValidateRequestContract(m, request.params);
  // A write built from a snapshot names the geometry it was built from, and
  // is refused when the part has moved since. Only a row that lists the key
  // gets this far with it (the dispatcher refuses an undeclared key first).
  if (p.contains("expect_revision"))
    CheckExpectedRevision(state, m, p, p.at("expect_revision"));

  // UI actions (item_click, viewport_click, …) fall through to QueueUiAction,
  // not HandleSemantic, so don't guard them here — they drive the assembly tab.
  //
  // An UNKNOWN method falls through too, or the gate answers a typo with
  // "switch to a part tab" and sends the caller hunting a tab problem that
  // does not exist. Whether a method needs a part is only a sensible thing
  // to say about a method that exists.
  // A lost device refuses what would draw, by its code, before anything runs
  // — inside a batch too (docs/rendering/README.md#a-lost-device).
  if (state.renderer.lost && (MethodFlags(m) & remote::NeedsRenderer))
    throw remote::ContractError(
        remote::DeviceLostMessage(m, state.renderer.lostReason),
        remote::DeviceLostDiagnostic(m, state.renderer.lostReason));
  // A --headless instance starts its renderer here, the first time a method
  // that draws runs (docs/rendering/README.md
  // #starting-the-renderer-when-first-asked); when none can be had it is
  // refused by its code, as a lost one is.
  if (MethodFlags(m) & remote::NeedsRenderer) {
    std::string why;
    if (!remote::EnsureRenderer(state, &why))
      throw remote::ContractError(remote::NoRendererMessage(m, why),
                                  remote::NoRendererDiagnostic(m, why));
    // A look: the exact fit an open left for it is made first, before the
    // call sets anything of its own (docs/rendering/README.md
    // #the-camera-fit-waits-for-a-look).
    ui::SettleCameraFit(state);
  }

  if (!doc && (MethodFlags(m) & remote::NeedsPart)) {
    // Named, every kind: the fall-through used to read "the active document
    // is not a part, not a part" on a CAM job's tab.
    const char* kind = state.assembly  ? "an assembly"
                       : state.drawing ? "a drawing"
                       : state.job     ? "a CAM job"
                       : state.sim     ? "a simulation"
                                       : "empty";
    throw std::runtime_error("the active document is " + std::string(kind) +
                             ", not a part; switch to a part tab");
  }

  if (m == "batch") {
    const remote::BatchAnswer out = RunBatch(state, p);
    return remote::Answer(out);
  }

  if (m == "describe") {
    // API introspection (docs/scripting/rpc.md#describe), safe with no
    // document. The whole surface is most of a megabyte and every new verb
    // grows it, so with no argument it is the INDEX: the areas, each with a
    // line and its method names. {area} answers one area's rows or its
    // vocabulary tables, {query} the methods and feature types its words
    // are about, best first, {method} one row (three separate dogfooding agents
    // reached for it before it existed), and {all: true} everything, for a
    // program that types itself from it (the SDK, the gates).
    const std::string only = p.value("method", std::string{});
    const std::string areaName = p.value("area", std::string{});
    const std::string query = p.value("query", std::string{});
    const bool all = p.value("all", false);
    {
      std::vector<std::string> given;
      if (p.contains("method"))
        given.push_back("method");
      if (p.contains("area"))
        given.push_back("area");
      if (p.contains("query"))
        given.push_back("query");
      if (p.contains("all"))
        given.push_back("all");
      if (given.size() > 1)
        throw std::runtime_error(
            "describe takes one of method, area, query or all; it was given " +
            given[0] + " and " + given[1]);
    }
    if (p.contains("method") && only.empty())
      throw std::runtime_error("describe: `method` is empty; name a method, "
                               "or call describe() for the index");
    if (p.contains("query") &&
        query.find_first_not_of(" \t") == std::string::npos)
      throw std::runtime_error("describe: `query` is empty; give a word of a "
                               "method's name or doc, e.g. {query: 'fillet'}");
    if (p.contains("all") && !all)
      throw std::runtime_error(
          "describe: `all` is only ever true (the whole surface); leave it "
          "out for the index");
    if (p.contains("limit") && !p.contains("query"))
      throw std::runtime_error(
          "describe: `limit` is how many rows a {query} answers; it goes "
          "with query only");
    const size_t limit = p.contains("limit") ? p.at("limit").get<size_t>() : 8;
    const DescribeAreaDef* area = nullptr;
    if (p.contains("area")) {
      std::vector<std::string> names;
      for (const DescribeAreaDef& a : DescribeAreas()) {
        names.emplace_back(a.name);
        if (areaName == a.name)
          area = &a;
      }
      if (area == nullptr) {
        std::string msg =
            "describe: unknown area '" + areaName + "'; the areas are ";
        for (size_t i = 0; i < names.size(); i++)
          msg += (i ? ", " : "") + names[i];
        throw std::runtime_error(msg);
      }
    }
    remote::DescribeAnswer out;
    out.app = "lobole";
    out.api_version = remote::kApiVersion;
    out.document_format_version = DocumentIO::DocumentFormatVersion();
    const auto addRow = [&](const remote::MethodDoc& d) {
      remote::DescribeMethod& entry = out.methods.value().emplace_back();
      entry.name = d.name;
      entry.area = MethodArea(d.name);
      entry.doc = d.doc;
      entry.requires_part_doc = (d.flags & remote::NeedsPart) != 0;
      entry.read_only = (d.flags & remote::ReadOnly) != 0;
      entry.answers_while_building = !remote::WaitsForBuilds(d.flags);
      // "" = takes nothing; "*" = a free-form spec read opaquely, where
      // the strict unknown-key check is off and prose is the only guide.
      const std::string ps = d.params ? d.params : "";
      if (ps == "*")
        entry.params_free_form = true;
      else { // the names alone; the types are in `request_schema`
        entry.params = remote::contract::ParamNames(ps);
        // One row asked for, or found: the column as written, which is the
        // next call's whole shape in one line.
        if (!only.empty() || !query.empty())
          entry.signature = ps;
      }
      // What comes BACK, as the row states it: its nesting is the half a
      // caller gets wrong (tests/rpc_returns_gate.py).
      entry.returns = std::string(d.returns.Text());
      entry.since = d.since;
      // A typed method's request contract
      // (docs/scripting/rpc.md#typed-contracts), and an inspection
      // method's result schema too.
      if (const json* schema = RequestSchemaOf(d.name))
        entry.request_schema = remote::AnyValue{*schema};
      // Narrowed to the method, the schema its answer is held to
      // (remote/ReturnsCheck.h): rpc_contracts_smoke holds it equal to
      // the Python reading the SDK is generated from.
      if (!only.empty())
        if (const json* schema = remote::returns::ReturnsSchemaOf(d.name))
          entry.returns_schema = remote::AnyValue{*schema};
      const auto& contracts = remote::InspectionContracts().at("methods");
      if (contracts.contains(d.name))
        entry.result_schema = remote::AnyValue{contracts[d.name]["result"]};
    };
    const auto featureTypes = [&] {
      auto& rows = out.feature_types.emplace();
      for (const auto& ft : DocumentIO::FeatureTypes())
        rows.push_back(
            {ft.type, ft.sinceVersion, ft.params, FeatureContractColumn(ft)});
    };
    const auto entityTypes = [&] {
      auto& rows = out.sketch_entity_types.emplace();
      for (const auto& et : DocumentIO::SketchEntityTypes())
        rows.push_back({et.type, et.sinceVersion, et.params});
    };
    const auto materials = [&] {
      out.material_slugs = ContractVocabulary("material_slugs")->values;
      out.materials = remote::MaterialsMap();
    };
    // The enums area: every table, keyed by its name in the answer. The
    // index lists these names, so they are written once.
    static const char* const kEnumTables[] = {"constraint_kinds",
                                              "constraint_value_units",
                                              "mate_types",
                                              "relation_kinds",
                                              "joint_kinds",
                                              "route_kinds",
                                              "route_type_kinds",
                                              "opening_shapes",
                                              "extrude_modes",
                                              "extrude_end_modes",
                                              "drawing_dim_kinds",
                                              "axis_kinds",
                                              "views"};
    const auto enums = [&] {
      out.constraint_kinds = remote::ConstraintKindNames();
      out.mate_types = ContractVocabulary("mate_types")->values;
      out.relation_kinds = ContractVocabulary("relation_kinds")->values;
      out.joint_kinds = DocumentIO::JointKindNames();
      out.route_kinds = ContractVocabulary("route_kinds")->values;
      out.route_type_kinds = ContractVocabulary("route_type_kinds")->values;
      out.opening_shapes = ContractVocabulary("opening_shapes")->values;
      std::map<std::string, std::string>& units =
          out.constraint_value_units.emplace();
      for (const auto& [kind, unit] : remote::ConstraintValueUnits())
        units[kind] = unit;
      out.extrude_modes = std::vector<std::string>{"new_body", "add", "cut"};
      out.extrude_end_modes = std::vector<std::string>{
          "blind",      "symmetric",   "two_sided",
          "up_to_face", "through_all", "through_all_both"};
      const std::vector<const char*> dimKinds = DrawingDimKindNames();
      out.drawing_dim_kinds.emplace(dimKinds.begin(), dimKinds.end());
      out.axis_kinds = std::vector<std::string>{
          "x", "y", "z", "sketch_line", "datum_axis", "custom"};
      out.views = ContractVocabulary("views")->values;
    };
    const auto inspection = [&] {
      out.inspection_contract = remote::DescribeInspectionContract{
          remote::InspectionContracts()["version"].get<int>(), // checked: ours
          std::string(remote::kInspectionContractHash),
          remote::InspectionContracts()["dialect"].get<std::string>()};
    };

    if (!only.empty()) {
      // Narrowed: that method's row, and not the catalogue around it.
      if (const remote::MethodDoc* d = FindMethod(only)) {
        out.methods.emplace();
        addRow(*d);
        return remote::Answer(out);
      }
      throw std::runtime_error(UnknownMethodError(only));
    }
    if (area != nullptr) {
      out.area = area->name;
      const std::string_view a = area->name;
      if (a == "feature_types") {
        featureTypes();
        entityTypes();
      } else if (a == "materials") {
        materials();
      } else if (a == "enums") {
        enums();
      } else {
        out.methods.emplace();
        for (const MethodTable& t : AllMethodTables())
          for (const remote::MethodDoc& d : t)
            if (a == MethodArea(d.name))
              addRow(d);
      }
      return remote::Answer(out);
    }
    if (!query.empty()) {
      // Ranked (remote/MethodFind.h): the feature types beside the methods,
      // since add_feature is how most of a part is made and "chamfer" is a
      // type, not a method. One ranking; `rank` says where each row is in
      // it.
      out.query = query;
      out.methods.emplace();
      out.feature_types.emplace();
      const std::vector<remote::find::Row>& rows = remote::find::SurfaceRows();
      const remote::find::Ranking ranking =
          remote::find::Rank(query, rows, limit);
      out.total = static_cast<int>(ranking.total);
      int rank = 0;
      for (const remote::find::Hit& hit : ranking.hits) {
        const remote::find::Row& row = rows[hit.row];
        ++rank;
        if (!row.featureType) {
          addRow(*FindMethod(row.name));
          out.methods->back().rank = rank;
          continue;
        }
        for (const auto& ft : DocumentIO::FeatureTypes())
          if (row.name == ft.type) {
            remote::DescribeFeatureType& t = out.feature_types->emplace_back(
                remote::DescribeFeatureType{ft.type, ft.sinceVersion, ft.params,
                                            FeatureContractColumn(ft)});
            t.via = "add_feature";
            t.fields = row.keys;
            t.rank = rank;
          }
      }
      if (ranking.total == 0)
        out.next = "nothing matched '" + query +
                   "'; describe() lists every area and its methods";
      return remote::Answer(out);
    }

    // The index, which {all: true} carries too.
    auto& areas = out.areas.emplace();
    for (const DescribeAreaDef& a : DescribeAreas()) {
      remote::DescribeArea& row = areas.emplace_back();
      row.name = a.name;
      row.summary = a.summary;
      std::vector<std::string> names;
      const std::string_view an = a.name;
      if (an == "feature_types") {
        for (const auto& ft : DocumentIO::FeatureTypes())
          names.push_back(ft.type);
        for (const auto& et : DocumentIO::SketchEntityTypes())
          names.push_back(et.type);
      } else if (an == "materials") {
        names = ContractVocabulary("material_slugs")->values;
      } else if (an == "enums") {
        names.assign(std::begin(kEnumTables), std::end(kEnumTables));
      } else {
        for (const MethodTable& t : AllMethodTables())
          for (const remote::MethodDoc& d : t)
            if (an == MethodArea(d.name))
              names.emplace_back(d.name);
      }
      row.count = static_cast<int>(names.size());
      (a.vocabulary ? row.entries : row.methods) = std::move(names);
    }
    inspection();
    if (!all) {
      out.next = "describe {area} for an area's rows (each method's doc, its "
                 "params and what it returns) or its vocabulary; {query} "
                 "for the methods and feature types its words are about, "
                 "best first, with their signatures; {method} for one row "
                 "whole; help('<method>') for its prose";
      return remote::Answer(out);
    }
    out.methods.emplace();
    for (const MethodTable& t : AllMethodTables())
      for (const remote::MethodDoc& d : t)
        addRow(d);
    featureTypes();
    entityTypes();
    enums();
    materials();
    return remote::Answer(out);
  }

  // Doc-level-object RPCs carved into their own module (decision 7). The
  // config RPCs target whichever tab is active — part or assembly.
  // Sheet metal is a PART-only object (the rules describe one blank), so
  // unlike the config RPCs it has no assembly half — but its READ-ONLY half
  // names the part it is asking about, and a question that names its part has
  // no business caring which tab is active. It is consulted from any tab and
  // refuses for itself when there is neither a name nor an active part.
  if (json tubeOut; remote::HandleTubeRpc(state, doc, m, p, tubeOut))
    return tubeOut;
  // Part sources (docs/assemblies/README.md#part-sources): set on any part,
  // checked over any assembly, from any tab.
  if (json srcOut; remote::HandleSourcesRpc(state, doc, m, p, srcOut))
    return srcOut;
  // Assembly cuts (docs/assemblies/README.md#assembly-cuts).
  if (json cutOut; remote::HandleAssemblyCutRpc(state, m, p, cutOut))
    return cutOut;
  if (json printOut; remote::HandlePrintRpc(state, doc, m, p, printOut))
    return printOut;
  if (json smOut; remote::HandleSheetMetalRpc(state, doc, m, p, smOut))
    return smOut;
  // A read that names its part answers from any tab, like get_state.
  if (m == "list_configurations" && p.contains("part")) {
    return remote::Answer(remote::ListConfigurationsOf(
        *remote::ResolvePartParam(state, p.at("part"))));
  }
  if (doc) {
    if (json cfgOut; remote::HandleConfigurationRpc(state, *doc, m, p, cfgOut))
      return cfgOut;
  } else if (state.assembly) {
    if (json cfgOut; remote::HandleAssemblyConfigurationRpc(
            state, *state.assembly, m, p, cfgOut))
      return cfgOut;
  } else {
    // Neither tab kind (a drawing is active): recognize config methods so
    // they fail with guidance instead of falling through to
    // "unknown method".
    for (const auto& d : remote::ConfigurationMethodDocs()) {
      if (m == d.name) {
        throw std::runtime_error(
            m + " needs a part or assembly tab (the active tab is a "
                "drawing) — switch with set_active_part");
      }
    }
  }

  if (m == "renderer_start") {
    // The NeedsRenderer gate above started it, or refused.
    return remote::Answer(remote::RendererStatusOf(state));
  }
  if (m == "ping") {
    // Enough for a client to say WHICH instance it just attached to, live
    // rather than from a file: the port, whether this build can screenshot,
    // the open project and whether it has unsaved changes. A client that
    // silently attaches to the wrong window is the failure this prevents.
    const std::string project =
        state.projectPath.empty() ? std::string{} : state.projectPath;
    remote::PingAnswer out;
    out.ok = true;
    out.app = "lobole";
    out.port = m_port;
    out.pid = remote::CurrentPid();
    out.mode = ModeName(m_mode);
    out.ui_actions = UiActionsAvailable();
    out.project = project;
    out.dirty = ui::ProjectDirty(state);
    out.gpu = state.gpuName;
    out.renderer = remote::RendererStatusOf(state);
    out.safe_mode = state.safeMode.active;
    out.occ = OCC_VERSION_COMPLETE;
    out.occ_patches = occpatch::List();
    out.kernel_faults = occsig::FaultCount();
#ifdef HAVE_CAM
    out.features.cam = true;
#else
    out.features.cam = false;
#endif
#ifdef HAVE_CAM_ADAPTIVE
    out.features.cam_adaptive = true;
#else
    out.features.cam_adaptive = false;
#endif
#ifdef HAVE_FEM_SOLVER
    out.features.fem = true;
#else
    out.features.fem = false;
#endif
#ifdef HAVE_NETGEN
    out.features.mesher = true;
#else
    out.features.mesher = false;
#endif
    out.features.ffmpeg = !ui::FfmpegPath().empty();
    if (const auto ccx =
            fem::FindCalculix(state.settings.calculixPath, nullptr))
      out.features.calculix = remote::PingCalculix{ccx->path, ccx->Version()};
    out.binary_replaced = BinaryReplaced();
    // Who started it, read where the registry entry reads it from
    // (InstanceRegistry.cpp): the environment it was started with.
    if (const char* owner = std::getenv("LOBOLE_INSTANCE_OWNER");
        owner != nullptr && *owner != '\0')
      out.owner = owner;
    return remote::Answer(out);
  }
  if (m == "crash_reports") {
    const std::filesystem::path stateDir = RuntimePaths::UserStateDir();
    remote::CrashReportsAnswer out;
    out.folder = crash::ReportsDir(stateDir).string();
    for (const crash::Report& r : crash::ListReports(stateDir))
      out.reports.push_back({.autosaves = r.autosaves,
                             .build = r.build,
                             .crashed = r.crashed,
                             .mode = r.mode,
                             .os = r.os,
                             .path = r.dir.string(),
                             .project = r.project,
                             .reason = r.reason,
                             .started = r.started,
                             .stem = r.stem,
                             .version = r.version});
    // The last start that found no renderer is not a crash and has no
    // folder: it said why in this file (app/StartupReport.h).
    out.last_startup_failure =
        remote::StateFileText(stateDir / "last-startup-failure.txt");
    // A start that restarted on software rendering recorded why
    // (docs/rendering/README.md#the-device-ladder).
    out.renderer_fallback =
        remote::StateFileText(stateDir / "renderer-fallback.json");
    return remote::Answer(out);
  }
  if (m == "debug_crash") {
    const std::string kind = p.at("kind").get<std::string>();
    const bool probe = kind == "system_probe";
    const bool heap = kind == "heap_corruption";
    const bool sigpipe = kind == "sigpipe";
    const remote::DebugCrashKind how =
        kind == "segv"        ? remote::DebugCrashKind::Segv
        : kind == "abort"     ? remote::DebugCrashKind::Abort
        : kind == "exception" ? remote::DebugCrashKind::Exception
        : heap                ? remote::DebugCrashKind::HeapCorruption
        : sigpipe             ? remote::DebugCrashKind::Sigpipe
        : kind == "system_fault" || probe
            ? remote::DebugCrashKind::SystemFault
            : throw std::runtime_error(
                  "debug_crash: kind is segv, abort, exception, "
                  "system_fault, system_probe, heap_corruption or sigpipe");
    const char* allow = std::getenv("LOBOLE_ALLOW_DEBUG_CRASH");
    if (allow == nullptr || std::string(allow) != "1")
      throw std::runtime_error(
          "debug_crash is refused: it crashes the app, so it runs only when "
          "the app was started with LOBOLE_ALLOW_DEBUG_CRASH=1 in its "
          "environment. Nothing was done.");
    if (probe) {
      bool unreadable = false, ok = false;
      std::string why;
      std::thread([&] {
        ok = platform::ProbeWithSystem(&unreadable, &why);
      }).join();
      if (!ok)
        throw std::runtime_error("debug_crash: system_probe is refused: " +
                                 why + ". Nothing was done.");
      remote::DebugCrashAnswer out;
      out.unreadable = unreadable;
      return remote::Answer(out);
    }
    if (heap) {
      std::string why;
      if (!platform::CanCorruptHeap(&why))
        throw std::runtime_error("debug_crash: heap_corruption is refused: " +
                                 why + ". Nothing was done.");
    }
#ifdef _WIN32
    if (sigpipe)
      throw std::runtime_error("debug_crash: sigpipe is refused: Windows has "
                               "no SIGPIPE. Nothing was done.");
#endif
    remote::DebugCrash(how);
  }
  if (m == "debug_fault") {
    const remote::DebugFaultAnswer out = RunDebugFault(state, p);
    return remote::Answer(out);
  }
  if (m == "debug_still_lighting") {
    const char* allow = std::getenv("LOBOLE_ALLOW_DEBUG_CRASH");
    if (allow == nullptr || std::string(allow) != "1")
      throw std::runtime_error(
          "debug_still_lighting is refused: it lights a still wrongly on "
          "purpose, so it runs only when the app was started with "
          "LOBOLE_ALLOW_DEBUG_CRASH=1 in its environment. Nothing was done.");
    const std::string environment = p.at("environment").get<std::string>();
    if (environment != "uniform" && environment != "normal")
      throw std::runtime_error("unknown environment: " + environment +
                               "; environments: uniform, normal");
    remote::DebugStillLightingAnswer out{environment, {}};
    if (environment == "normal") {
      if (p.contains("value"))
        throw std::runtime_error(
            "`value` is the uniform environment's radiance; environment "
            "normal takes none");
      state.debugStillLight.reset();
      return remote::Answer(out);
    }
    const double value = p.value("value", 1.0);
    if (!std::isfinite(value) || value < 0.0 || value > 10.0)
      throw std::runtime_error(
          std::format("value is a radiance, 0 to 10; got {}", value));
    state.debugStillLight = static_cast<float>(value);
    out.value = value;
    return remote::Answer(out);
  }
  if (m == "debug_returns") {
    const char* allow = std::getenv("LOBOLE_ALLOW_DEBUG_CRASH");
    if (allow == nullptr || std::string(allow) != "1")
      throw std::runtime_error(
          "debug_returns is refused: it breaks its own row on purpose, so it "
          "runs only when the app was started with "
          "LOBOLE_ALLOW_DEBUG_CRASH=1 in its environment. Nothing was done.");
    return remote::DebugReturnsDrift();
  }
  if (m == "background_jobs") {
    remote::BackgroundJobsAnswer out;
    for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
      out.jobs.push_back(
          {j.id, j.kind, j.label, j.fraction, j.cancellable, j.elapsedSeconds});
    return remote::Answer(out);
  }
  if (m == "cancel_background_job") {
    const std::string kind = p.at("kind").get<std::string>();
    if (!ui::BackgroundJobRunning(state, kind)) {
      std::string running;
      for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
        running += (running.empty() ? "" : ", ") + j.kind;
      throw std::runtime_error(
          "no background job of kind '" + kind + "' is running" +
          (running.empty() ? std::string(" (nothing is)")
                           : " (running: " + running + ")"));
    }
    // The domain gets to say what cancelling means for what was queued
    // behind the running piece.
    if (kind == "cam")
      ui::CancelCamPasses(state);
    const size_t asked = ui::CancelBackgroundJobs(state, kind);
    bool cancellable = false;
    for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
      if (j.kind == kind)
        cancellable |= j.cancellable;
    return remote::Answer(remote::CancelJobAnswer{asked, cancellable});
  }
  if (m == "get_state") {
    // Another part, read without activating it. `doc` is the active tab's;
    // the fields below that are about the DOCUMENT follow `stateDoc`, and the
    // ones about the tab (selection, camera, history) stay with the tab.
    Document* stateDoc = doc;
    if (p.contains("part"))
      stateDoc = remote::ResolvePartParam(state, p.at("part"));
    // Off the part gate now (it has to be, to answer for another part), so it
    // owns the refusal: on an assembly tab with no `part` there is no feature
    // list to describe, and saying so beats a null dereference.
    if (stateDoc == nullptr)
      throw std::runtime_error(
          std::string("the active document is ") +
          (state.assembly  ? "an assembly"
           : state.drawing ? "a drawing"
           : state.job     ? "a CAM job"
           : state.sim     ? "a simulation"
                           : "not a part") +
          ", which has no feature list — pass `part` to read one (see "
          "list_parts), or switch to a part tab");
    remote::GetStateAnswer out;
    for (size_t i = 0; i < stateDoc->FeatureCount(); i++)
      out.features.push_back(remote::StateFeatureOf(state, *stateDoc, i));
    // A windowed instance projects every frame regardless, so pulling it
    // here is version-gated to nothing — and it closes the narrow window
    // where an RPC edit is answered before the frame that would have
    // projected it, which would make `mesh` blink out of a GUI session's
    // get_state. --headless must NOT be pulled here: this is the hot poll,
    // and forcing the projection there is exactly what made an edit on a
    // 200-body part cost seconds.
    if (m_mode == RemoteMode::Gui)
      ui::SyncRenderersToDocument(state);
    // Asked once, not per body: do the render ids below describe THIS version
    // of the document?
    const bool renderMeshesCurrent = ui::RenderMeshesCurrent(state);
    for (size_t i = 0; i < stateDoc->GetBodies().size(); i++) {
      const auto& body = stateDoc->GetBodies()[i];
      glm::dvec3 min, max;
      // The MEASURED box, off the surfaces. The conservative one bounds a
      // B-spline face by its control points, and an exported part's faces
      // are B-splines: a 62 x 36 x 78 bracket read 164 x 345 x 156, and a
      // script reading this field for a size or a placement was off five
      // times. The tight box is memoized on the shape (and by TShape and
      // location, CADShape::GetBoundingBox), so a body pays for it once per
      // regeneration, not per call; the digest every mutating reply carries
      // reads the same one.
      BodyBounds(body, min, max, /*tight=*/true);
      // `created_by` is here because it is FREE here and expensive
      // anywhere else: it was only ever readable from list_elements, which
      // enumerates every face and edge of the body to hand back one
      // integer. The SDK reads it after each extrude to return the body it
      // made, so a cylinder head paid 341 ms a time, 161 times, for 55 s of
      // full surface analysis it never looked at.
      remote::StateBody& entry = out.bodies.emplace_back();
      entry.name = body.name;
      entry.volume_mm3 = body.shape.Volume();
      entry.solids = body.IsMesh() ? 0 : body.shape.SolidCount();
      entry.material = body.material;
      entry.created_by = body.createdBy;
      entry.bbox_min = remote::Xyz(min);
      entry.bbox_max = remote::Xyz(max);
      if (body.reference) // a Derived ghost: drawn on, weighed as nothing
        entry.reference = true;
      // A mesh body: its triangles' volume when they close, and what it is
      // (docs/interchange/README.md#mesh-bodies).
      if (body.IsMesh()) {
        const bool closed = body.mesh->Closed();
        entry.volume_mm3 = closed ? body.mesh->Volume() : 0.0;
        entry.mesh_body =
            remote::StateMeshBody{body.mesh->triangles.size(), closed};
      }
      if (body.appearance.Any()) // v54 visual override, set_appearance
        entry.appearance = remote::StateLookOf(body.appearance);
      // Its painted faces (v164), each with the face index it resolved to
      // this regeneration — the index select_face and list_elements use.
      if (!body.faceAppearances.empty()) {
        auto& faces = entry.face_appearance.emplace();
        for (const auto& [index, fa] : body.faceAppearances) {
          const remote::StateLook look = remote::StateLookOf(fa.look);
          faces.push_back({.element = fa.element,
                           .face = index,
                           .color = look.color,
                           .roughness = look.roughness,
                           .metallic = look.metallic,
                           .anisotropy = look.anisotropy,
                           .brush = look.brush,
                           .brush_axis = look.brush_axis,
                           .clearcoat = look.clearcoat,
                           .clearcoat_roughness = look.clearcoat_roughness,
                           .painted = look.painted});
        }
      }
      // Render/picking mesh id (used by select_face); ids change on
      // regeneration, so always read them fresh from here. OMITTED rather
      // than guessed when the projection is behind the document (--headless
      // projects lazily): the list is still the right LENGTH after an edit,
      // so an index would read back a plausible id for superseded geometry —
      // select_face would then pick a real face that is not this one. An
      // absent key is a loud failure; a wrong id is a silent one.
      if (renderMeshesCurrent && i < state.gpu.documentMeshes.size())
        entry.mesh = state.gpu.documentMeshes[i].meshId;
    }
    // Legacy single-face block, now derived from the Selection (not the
    // FaceSelector mirror, which only updates when a frame runs — RPC
    // batches would read stale state).
    if (const ui::SelectionItem* it =
            state.selection.First(ui::SelectionItem::Kind::Face)) {
      uint32_t mesh = 0, face = 0;
      if (state.faceSelector && ui::ResolveFaceItem(state, *it, mesh, face))
        out.selection = remote::StateSelection{
            mesh, face,
            remote::Xyz(state.faceSelector->GetFaceNormal(mesh, face)),
            remote::Xyz(state.faceSelector->GetFaceCenter(mesh, face))};
    }
    // The typed Selection (U1): every item, stable refs only.
    for (const ui::SelectionItem& it : state.selection.items) {
      const char* kind =
          it.kind == ui::SelectionItem::Kind::Face          ? "face"
          : it.kind == ui::SelectionItem::Kind::Edge        ? "edge"
          : it.kind == ui::SelectionItem::Kind::Body        ? "body"
          : it.kind == ui::SelectionItem::Kind::Feature     ? "feature"
          : it.kind == ui::SelectionItem::Kind::Occurrence  ? "occurrence"
          : it.kind == ui::SelectionItem::Kind::Mate        ? "mate"
          : it.kind == ui::SelectionItem::Kind::Relation    ? "relation"
          : it.kind == ui::SelectionItem::Kind::Connector   ? "connector"
          : it.kind == ui::SelectionItem::Kind::Operation   ? "operation"
          : it.kind == ui::SelectionItem::Kind::SketchCurve ? "sketch_curve"
          : it.kind == ui::SelectionItem::Kind::CamSetup    ? "cam_setup"
          : it.kind == ui::SelectionItem::Kind::JobPart     ? "job_part"
          : it.kind == ui::SelectionItem::Kind::Fixture     ? "fixture"
          : it.kind == ui::SelectionItem::Kind::CamTool     ? "cam_tool"
          : it.kind == ui::SelectionItem::Kind::SimStudy    ? "sim_study"
          : it.kind == ui::SelectionItem::Kind::SimLoad     ? "sim_load"
          : it.kind == ui::SelectionItem::Kind::RefFrame    ? "ref_frame"
                                                            : "sketch_region";
      remote::StateSelectionItem& entry = out.selection_items.emplace_back();
      entry.kind = kind;
      if (it.id != 0)
        entry.id = it.id;
      // A moving part of a flexible placement: id is the placement, path
      // the part inside it (docs/assemblies/README.md#flexible-sub-assemblies).
      if ((it.kind == ui::SelectionItem::Kind::Occurrence ||
           it.kind == ui::SelectionItem::Kind::RefFrame) &&
          !it.innerPath.empty())
        entry.path = it.innerPath;
      // A reference Frame is named by its feature id alone: id is the
      // occurrence placing it, path the parts below, element the Frame.
      if (!it.element.name.empty() ||
          (it.kind == ui::SelectionItem::Kind::RefFrame &&
           it.element.featureId != 0))
        entry.element =
            remote::StateElement{it.element.featureId, it.element.name};
      if (const auto spot = ui::ClickSpotOf(state, it)) {
        remote::StateClicked& c = entry.clicked.emplace();
        c.at_mm = remote::Xyz(spot->at);
        if (spot->normal)
          c.normal = remote::Xyz(*spot->normal);
        if (!entry.element && !spot->element.name.empty())
          c.element =
              remote::StateElement{spot->element.featureId, spot->element.name};
        if (spot->partId != 0) {
          remote::StateClickInPart& in = c.in_part.emplace();
          in.part_id = spot->partId;
          if (!spot->path.empty())
            in.path = spot->path;
          in.at_mm = remote::Xyz(spot->atInPart);
          if (spot->normalInPart)
            in.normal = remote::Xyz(*spot->normalInPart);
          if (spot->mirrored)
            in.mirrored = true;
        }
      }
    }
    out.selected_feature = ui::SelectedFeatureIndexOrMinus1(state);
    // `fov` (VERTICAL, degrees) and `aspect` are here so a caller can
    // reproduce the projection and check its own framing. Without them the
    // block said where the camera is and not what it sees, and a script
    // could not tell a fitted view from a cropped one
    // (docs/rendering/still-render.md#framing).
    // Not settled here, as the projection is not pulled: this is the hot
    // poll, and an open's exact fit waits for a look. Reported pending, its
    // placement omitted, as `bodies[].mesh` is while the projection is
    // behind (docs/rendering/README.md#the-camera-fit-waits-for-a-look).
    out.camera = {.aspect = state.camera->GetAspectRatio(),
                  .fov_deg = state.camera->GetFOV()};
    if (ui::CameraFitPending(state)) {
      out.camera.fit_pending = true;
    } else {
      out.camera.distance = state.camera->GetDistance();
      out.camera.position = remote::Xyz(state.camera->GetPosition());
      out.camera.target = remote::Xyz(state.camera->GetTarget());
    }
    out.can_undo = ui::CanGlobalUndo(state);
    out.can_redo = ui::CanGlobalRedo(state);
    out.rollback = stateDoc->Rollback();
    // A GUI sketch edit hides everything built from the open sketch.
    // Reported alongside the bar, and always (-1 = off, like `rollback`),
    // because the alternative is an agent reading a body list that is short
    // by a feature with no field saying why — the same honesty rule the
    // regen summary answers to.
    out.view_rollback = stateDoc->ViewRollback();
    out.regen = remote::RegenSummaryOf(*stateDoc);
    out.regen.executed = stateDoc->LastRegenStats().executed;
    out.regen.cached = stateDoc->LastRegenStats().cached;
    // What a guarded write names as `expect_revision`
    // (docs/scripting/rpc.md#the-revision-guard): the revision of the part
    // this state describes.
    out.revision = remote::StateRevisionOf(state, stateDoc);
    out.pending_feature_id = state.pendingFeatureId;
    if (stateDoc->IsReference())
      out.reference = true;
    if (stateDoc->SpringOwnerOf().IsSet())
      out.spring = ui::SpringOwnerLabel(state, *stateDoc);
    return remote::Answer(out);
  }
  if (m == "rt_build") {
    // SyncRayTracingScene reads the raster sync's tessellation cache when it
    // has one, which is the difference between a copy and re-meshing every
    // body; under a lazy projection there is nothing there until we ask.
    ui::SyncRenderersToDocument(state);
    // Build the ray-tracing acceleration structures from the current document.
    // Verification hook for the offline-render work (R4).
    bool ok = ui::SyncRayTracingScene(state);
    return remote::Answer(remote::RtBuildAnswer{
        ok,
        state.rayTracer ? static_cast<size_t>(state.rayTracer->GeometryCount())
                        : size_t{0},
        state.rayTracer && state.rayTracer->HasTLAS()});
  }
  if (m == "render_still") {
    // Assemblies render too: SyncRayTracingScene walks every visible
    // occurrence at its solved placement. What must still fail loudly is a
    // tab with nothing in it, which used to "succeed" with a picture of the
    // environment alone — the dock round's silently-wrong papercut.
    if (state.assembly && state.assembly->OccurrenceCount() == 0)
      throw std::runtime_error(
          "this assembly has no occurrences — there is nothing to render");
    // A drawing or a job tab has no scene to render; say which tab it is
    // rather than "no geometry" about a model that has plenty.
    if (const std::string why = ui::StillTabRefusal(state); !why.empty())
      throw std::runtime_error(why);
    const std::string mode = p.value("mode", std::string("path"));
    if (mode != "path" && mode != "quick")
      throw std::runtime_error("unknown mode: " + mode +
                               "; modes: path (the path tracer), quick (what "
                               "the viewport draws)");
    if (p.contains("fit") && p.contains("sub_frames"))
      throw std::runtime_error(
          "fit frames one picture, and sub_frames say where the camera "
          "stands in each: fit_view with this width and height first");
    // Read last of all in both modes, its poses solved: null for a plain
    // still.
    std::optional<ui::Shutter> shutter;
    // The sun a moving camera places holds still over the shutter: as its
    // middle sub-frame has it.
    std::optional<double> middleSunDeg;
    const auto openShutter = [&] {
      if (!p.contains("sub_frames"))
        return;
      std::vector<ui::SubFrame> frames =
          ReadSubFrames(state, p.at("sub_frames"));
      if (const auto& c = frames[frames.size() / 2].camera)
        middleSunDeg = ui::DefaultSunAzimuthDeg(*c, state.lightsLockedToModel);
      shutter.emplace(state, std::move(frames));
    };
    if (mode == "quick") {
      // What the viewport rasterizes, at this size
      // (docs/rendering/still-render.md#quick-mode). The path tracer's
      // parameters mean nothing here, and are refused rather than dropped: a
      // caller asking for 4096 samples of a raster image has the wrong idea
      // about what came back.
      for (const char* k : {"samples", "seed", "bounces", "linear_path"})
        if (p.contains(k))
          throw std::runtime_error(
              std::string("`") + k +
              "` is a path-tracer setting; a quick render draws what the "
              "viewport draws (supersample sets its smoothness, outlines and "
              "line_weight its edges). Drop it, or use mode: path");
      // Outdoors (docs/rendering/still-render.md#outdoors): the path
      // tracer's sky and a ground, drawn by the viewport's renderers. The
      // studio sweep and the HDRI are the path tracer's alone.
      const std::string quickBackdrop =
          p.value("backdrop", std::string("viewport"));
      if (quickBackdrop != "viewport" && quickBackdrop != "sky")
        throw std::runtime_error(
            "backdrop " + quickBackdrop +
            (quickBackdrop == "studio" || quickBackdrop == "environment"
                 ? " is the path tracer's (mode: path)"
                 : std::string(" is not one")) +
            "; a quick render's backdrops: viewport (the viewport's colour, "
            "the default), sky (the path tracer's outdoor sky, its sun the "
            "key light)");
      const bool quickSky = quickBackdrop == "sky";
      if (p.contains("ground") && !p.at("ground").is_boolean())
        throw std::runtime_error("ground is true or false; got " +
                                 p.at("ground").dump());
      if (!state.captureRaster)
        throw std::runtime_error(
            "a quick render needs a renderer, and this instance has none");
      ui::AppState::RasterStill req;
      req.width = p.value("width", 1920u);
      req.height = p.value("height", 1080u);
      req.supersample = p.value("supersample", 2u);
      if (req.supersample < 1 || req.supersample > 4)
        throw std::runtime_error("supersample is 1 to 4 (the image is drawn "
                                 "that many times wider and taller)");
      req.outlines = StillOutlinesParam(p);
      // The lines' width in pixels of THIS picture, whatever the
      // supersample: the capture draws them k times wider
      // (docs/rendering/still-render.md#lines-in-a-quick-still).
      if (p.contains("line_weight")) {
        const json& lw = p["line_weight"];
        const double v = lw.is_number() ? lw.get<double>() : -1.0;
        if (!lw.is_number() || !std::isfinite(v) || v < kMinLineWeight ||
            v > kMaxLineWeight)
          throw std::runtime_error(
              "line_weight is a width in pixels of the output image, " +
              std::format("{} to {}", kMinLineWeight, kMaxLineWeight) +
              " (the viewport's is 1); got " + lw.dump());
        req.lineWeight = static_cast<float>(v);
      }
      req.path = p.value("path", std::string("render.png"));
      req.sky = quickSky;
      req.ground = p.value("ground", quickSky);
      for (const char* k : {"sun_azimuth_deg", "sun_elevation_deg"}) {
        if (!p.contains(k))
          continue;
        if (!quickSky)
          throw std::runtime_error(std::string("`") + k +
                                   "` places the sun of backdrop: sky; this "
                                   "still's backdrop is " +
                                   quickBackdrop);
        const json& v = p[k];
        if (!v.is_number() || !std::isfinite(v.get<double>()))
          throw std::runtime_error(std::string(k) +
                                   " is an angle in degrees; got " + v.dump());
      }
      if (quickSky) {
        if (p.contains("sun_elevation_deg")) {
          const double el = p["sun_elevation_deg"].get<double>();
          if (el <= 0.0 || el > 90.0)
            throw std::runtime_error(
                std::format("sun_elevation_deg is the sun's height above the "
                            "horizon, more than 0 and at most 90; got {}",
                            el));
          req.sunElevationDeg = el;
        } else {
          req.sunElevationDeg = ui::kDefaultSunElevationDeg;
        }
        if (p.contains("sun_azimuth_deg")) {
          req.sunAzimuthDeg = std::fmod(
              std::fmod(p["sun_azimuth_deg"].get<double>(), 360.0) + 360.0,
              360.0);
        } else if (state.camera) {
          // Where the studio key stands for this camera, as a path sky
          // still's sun: over the viewer's left shoulder.
          req.sunAzimuthDeg = ui::DefaultSunAzimuthDeg(
              *state.camera, state.lightsLockedToModel);
        }
      }
      const auto t0 = std::chrono::steady_clock::now();
      std::string error, warning;
      ui::RasterFrame frame;
      bool ok = false;
      {
        struct SuppressRefGuard {
          ui::AppState& s;
          bool prev;
          explicit SuppressRefGuard(ui::AppState& st)
              : s(st), prev(st.suppressReferenceGeometry) {
            s.suppressReferenceGeometry = true;
          }
          ~SuppressRefGuard() { s.suppressReferenceGeometry = prev; }
        } suppress(state);
        if (p.value("fit", false))
          ui::FitCameraToDocument(state, static_cast<float>(req.width) /
                                             static_cast<float>(req.height));
        openShutter();
        if (shutter)
          req.shutter = &*shutter;
        if (middleSunDeg && !p.contains("sun_azimuth_deg"))
          req.sunAzimuthDeg = *middleSunDeg;
        if (!shutter)
          ui::SyncRenderersToDocument(state);
        // Captured on this (the main) thread, then averaged down and written
        // in line: the RPC answers with the file on disk.
        ok = state.captureRaster(req, &frame, &error, &warning) &&
             DownsampleToPng(frame.rgb, frame.width, frame.height, frame.factor,
                             req.path, &error);
      }
      remote::RenderStillAnswer result;
      result.ok = ok;
      result.mode = "quick";
      result.path = req.path;
      result.width = req.width;
      result.height = req.height;
      result.supersample = req.supersample;
      result.outlines = req.outlines;
      result.error = error;
      result.seconds =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
              .count();
      if (req.outlines && frame.lineWeight > 0.0f)
        result.line_weight = frame.lineWeight;
      result.backdrop = quickBackdrop;
      if (quickSky)
        result.sun = remote::StillSun{req.sunAzimuthDeg, req.sunElevationDeg};
      if (shutter)
        TellSubFrames(*shutter, &result);
      if (!warning.empty())
        result.warnings = std::vector<std::string>{warning};
      return remote::Answer(result);
    }
    if (p.contains("line_weight"))
      throw std::runtime_error(
          "`line_weight` is a quick-mode setting (mode: quick); a traced "
          "still's edges are drawn at the viewport's outline width");
    // Offline path-traced still to a PNG. Runs synchronously on the main thread
    // (ProcessPending) using the same idle-queue one-shot submits as the AS
    // build, so it needs no swapchain interaction.
    //
    // The defaults used to be 640x480 at 64 samples — a size chosen for smoke
    // tests, which every scripted and agent-driven render then inherited while
    // the GUI dialog defaulted to 1920x1080. A picture that small reads as a
    // low-resolution render of a high-resolution model, and that was most of
    // what "the exported render looks worse than the app" meant. The GUI's
    // default is the default here too now. Samples are close to free: at 720p
    // the sample count does not move the wall clock at all, and at 4K eight
    // times the samples costs 1.7x, because the fixed costs (scene sync, AS
    // build, readback, PNG encode) dominate. Tests that want the old cheap
    // render pass width/height/samples explicitly.
    uint32_t width = p.value("width", 1920u);
    uint32_t height = p.value("height", 1080u);
    uint32_t samples = p.value("samples", 512u);
    uint32_t seed = p.value("seed", 1u);
    std::string path = p.value("path", std::string("render.png"));
    // The same picture before the tone curve, for whoever measures it
    // (docs/rendering/still-render.md#measuring-noise).
    std::string linearPath;
    if (p.contains("linear_path")) {
      linearPath = p.at("linear_path").get<std::string>();
      if (std::filesystem::path(linearPath).extension() != ".pfm")
        throw std::runtime_error("linear_path is a .pfm file (32-bit float "
                                 "rgb in linear light); got " +
                                 p.at("linear_path").dump());
      if (linearPath == path)
        throw std::runtime_error("linear_path is a second file beside `path`'s "
                                 "PNG; both name " +
                                 linearPath);
    }
    bool ground = p.value("ground", true); // shadow-catcher plane
    // Frame the model for THIS picture before taking it. Off by default —
    // the camera the caller set is the camera they get — but asking for it
    // is the only way a script can frame correctly, because the still
    // projects at width/height while `fit_view` alone solves for the
    // viewport, which under --headless is whatever the framebuffer happens to
    // be (docs/rendering/still-render.md#framing). Read here, applied once the
    // keys below have all passed: a refused render leaves the camera alone.
    const bool fit = p.value("fit", false);
    // Light between surfaces (docs/rendering/still-render.md
    // #light-between-surfaces), 0 for a script that renders thousands.
    int bounces = kDefaultStillBounces;
    if (p.contains("bounces"))
      bounces =
          remote::IntParam(p.at("bounces"), "bounces", 0, kMaxStillBounces);
    // Edges over the traced image. On by default because the viewport draws
    // them and their absence is what made butted boards render as one slab;
    // false renders the bare path-traced image.
    const bool outlines = StillOutlinesParam(p);
    // "studio" (default) shows a neutral sweep; "environment" shows the HDRI
    // itself, which is what it was before there was a choice; "sky" is the
    // procedural outdoor sky, which lights the model as well as backing it
    // (docs/rendering/still-render.md#the-sky).
    const std::string backdrop = p.value("backdrop", std::string("studio"));
    if (backdrop != "studio" && backdrop != "environment" &&
        backdrop != "sky") {
      throw std::runtime_error("unknown backdrop: " + backdrop +
                               "; backdrops: studio, environment, sky");
    }
    ui::StillBackground background;
    background.backdrop = backdrop == "sky" ? StillBackdrop::Sky
                          : backdrop == "environment"
                              ? StillBackdrop::Environment
                              : StillBackdrop::Studio;
    // Where the sun stands, sky only: refused elsewhere rather than ignored,
    // since a studio still has no sun to move.
    for (const char* k : {"sun_azimuth_deg", "sun_elevation_deg"}) {
      if (!p.contains(k))
        continue;
      if (backdrop != "sky")
        throw std::runtime_error(std::string("`") + k +
                                 "` places the sun of backdrop: sky; this "
                                 "still's backdrop is " +
                                 backdrop);
      const json& v = p[k];
      if (!v.is_number() || !std::isfinite(v.get<double>()))
        throw std::runtime_error(std::string(k) +
                                 " is an angle in degrees; got " + v.dump());
    }
    if (p.contains("sun_azimuth_deg"))
      background.sunAzimuthDeg = std::fmod(
          std::fmod(p["sun_azimuth_deg"].get<double>(), 360.0) + 360.0, 360.0);
    if (p.contains("sun_elevation_deg")) {
      const double el = p["sun_elevation_deg"].get<double>();
      if (el <= 0.0 || el > 90.0)
        throw std::runtime_error(
            std::format("sun_elevation_deg is the sun's height above the "
                        "horizon, more than 0 and at most 90; got {}",
                        el));
      background.sunElevationDeg = el;
    }
    if (fit) {
      struct SuppressRefGuard {
        ui::AppState& s;
        bool prev;
        explicit SuppressRefGuard(ui::AppState& st)
            : s(st), prev(st.suppressReferenceGeometry) {
          s.suppressReferenceGeometry = true;
        }
        ~SuppressRefGuard() { s.suppressReferenceGeometry = prev; }
      } suppress(state);
      ui::FitCameraToDocument(state, height > 0 ? static_cast<float>(width) /
                                                      static_cast<float>(height)
                                                : 0.0f);
    }
    openShutter();
    if (shutter) {
      samples = ui::SharedSamples(std::max(samples, 1u), shutter->Count());
      if (!background.sunAzimuthDeg)
        background.sunAzimuthDeg = middleSunDeg;
    } else {
      // As rt_build: the still is built from the raster tessellation cache
      // when there is one, and a lazy projection has not filled it yet. (A
      // shutter syncs at every sub-frame.)
      ui::SyncRenderersToDocument(state);
    }
    std::string error, warning;
    bool ok = ui::RenderStillBlocking(
        state, width, height, samples, path, seed, ground, &error, &warning,
        &background, outlines, bounces, shutter ? &*shutter : nullptr,
        linearPath);
    remote::RenderStillAnswer result;
    result.ok = ok;
    result.path = path;
    if (!linearPath.empty())
      result.linear_path = linearPath;
    result.width = width;
    result.height = height;
    result.samples = samples;
    result.bounces = bounces;
    result.error = error;
    result.backdrop = backdrop;
    // The sun the sky was lit by, derived or not: a default the caller did
    // not choose is still one they should be able to read back.
    if (background.backdrop == StillBackdrop::Sky && background.sunAzimuthDeg &&
        background.sunElevationDeg)
      result.sun = remote::StillSun{*background.sunAzimuthDeg,
                                    *background.sunElevationDeg};
    if (shutter)
      TellSubFrames(*shutter, &result);
    // The postcondition a screenshot already carries: saying "ok" about a
    // picture of nothing is the confident wrong answer this codebase keeps
    // paying for.
    if (ok && !warning.empty())
      result.warnings = std::vector<std::string>{warning};
    return remote::Answer(result);
  }
  // Part-document domain modules (disjoint method sets; order doesn't matter).
  if (doc) {
    if (auto r = remote::HandleModelingRpc(state, *doc, m, p))
      return *r;
  }
  // Studies live on a part OR an assembly (S1): the handler takes a nullable
  // part and finds the assembly itself.
  if (auto r = remote::HandleSimulationRpc(state, doc, m, p))
    return *r;
  // Inspection takes a nullable doc: interference works on assembly
  // occurrence pairs, list_elements/measure on any part via `part`.
  if (auto r = remote::HandleCamRpc(state, doc, m, p))
    return *r;
  if (auto r = remote::HandleCatalogRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleMeasureRpc(state, doc, m, p))
    return *r;
  if (auto r = remote::HandleContactRpc(state, doc, m, p))
    return *r;
  if (auto r = remote::HandlePrintFitRpc(state, doc, m, p))
    return *r;
  if (m == "undo") {
    // Global undo (Phase V): the active tab's stack OR the cross-tab
    // project-variable stack, whichever was most recently mutated.
    //
    // Undo regenerates, so it can leave a feature broken — stepping back past
    // the edit that gave a fillet an edge to bite on, say. It used to report
    // only `can_undo`, so a script learned nothing about the state it had just
    // restored. `state.document` is re-read AFTER the undo: a tab switch is
    // undoable, so the active document may not be the one captured above.
    //
    // And the bodies' digest, as add_feature answers with: what the step
    // gave back, in the call that gave it, so a caller checking an undo
    // (tools/action_matrix.py) needs no get_state after it.
    const auto pre = remote::BodyDigestOf(state.document.get());
    std::string refused;
    ui::GlobalUndo(state, &refused);
    if (!refused.empty())
      throw std::runtime_error("undo: " + refused);
    remote::UndoAnswer out;
    out.can_undo = ui::CanGlobalUndo(state);
    remote::StepOf(state, out, pre);
    return remote::Answer(out);
  }
  if (m == "redo") {
    const auto pre = remote::BodyDigestOf(state.document.get());
    std::string refused;
    ui::GlobalRedo(state, &refused);
    if (!refused.empty())
      throw std::runtime_error("redo: " + refused);
    remote::RedoAnswer out;
    out.can_redo = ui::CanGlobalRedo(state);
    remote::StepOf(state, out, pre);
    return remote::Answer(out);
  }
  if (m == "list_parts") {
    // Multi-document project (assemblies A1/A2): the tabs and which is active.
    ui::EnsureParts(state);
    remote::ListPartsAnswer out;
    for (size_t i = 0; i < state.parts.size(); i++) {
      // A CAM job is its own kind of document and says so. It used to fall
      // through to "part", so a client filtering for parts was handed a job
      // and every part call against it was then refused ("the active
      // document is a CAM job") -- with nothing in the listing to explain
      // why.
      const char* type =
          state.parts[i].kind == ui::DocKind::Assembly     ? "assembly"
          : state.parts[i].kind == ui::DocKind::Drawing    ? "drawing"
          : state.parts[i].kind == ui::DocKind::Job        ? "job"
          : state.parts[i].kind == ui::DocKind::Simulation ? "simulation"
                                                           : "part";
      remote::PartTabRow& entry = out.parts.emplace_back();
      entry.name = state.parts[i].name;
      entry.index = i;
      entry.id = state.parts[i].id;
      entry.type = type;
      if (state.parts[i].kind == ui::DocKind::Part)
        if (const Document* part = ui::SlotDoc(state, i);
            part != nullptr && part->IsReference())
          entry.reference = true;
      if (!state.parts[i].folder.empty())
        entry.folder = state.parts[i].folder;
    }
    // `active` is the INDEX (what it has always been); `active_id` is the
    // same tab's stable id, which is what every other call and every client
    // handle uses. Without it "which tab is in front?" needed the index and
    // the list to be cross-referenced by hand, and a client caching the
    // active tab had no way to check itself
    // (generators/README.md#single-cylinder-and-air-cooled-engines).
    out.active = state.activePart;
    out.active_id =
        state.activePart >= 0 &&
                state.activePart < static_cast<int>(state.parts.size())
            ? state.parts[state.activePart].id
            : 0;
    if (!state.tabFolders.empty()) // tab-bar folder registry (may hold empty)
      out.folders = state.tabFolders;
    return remote::Answer(out);
  }
  if (m == "add_part") {
    // A duplicate name is refused (names address tabs); the DEFAULT skips
    // taken names, since "Part parts.size()+1" collided after a deletion.
    std::string name;
    if (p.contains("name")) {
      name = p.at("name").get<std::string>();
      remote::RequireFreshTabName(state, name);
    } else {
      name = remote::FreshDefaultTabName(state, "Part");
    }
    const size_t idx = ui::AddPart(state, name);
    return remote::Answer(remote::TabAnswer{idx, name, state.parts[idx].id});
  }
  if (m == "add_assembly") {
    std::string name;
    if (p.contains("name")) {
      name = p.at("name").get<std::string>();
      remote::RequireFreshTabName(state, name);
    } else {
      name = remote::FreshDefaultTabName(state, "Assembly");
    }
    const size_t idx = ui::AddAssembly(state, name);
    return remote::Answer(remote::TabAnswer{idx, name, state.parts[idx].id});
  }
  if (m == "rename_part") {
    // Rename an existing tab (part/assembly/drawing) so the default "Part 1"
    // isn't permanent — it feeds BOM + add_occurrence. Occurrences reference
    // parts by stable id, so a name change never breaks a reference. `part`
    // resolves by name, stable id, or slot index. params: {part, new_name}
    const size_t slot = remote::ResolveSlotIndex(state, p.at("part"));
    const std::string newName = p.at("new_name").get<std::string>();
    // The tab menu's Rename goes through the same action and refusals.
    std::string why;
    bool renamed = false;
    {
      const ui::TabLayoutUndo undo(state); // one undo step; none if refused
      renamed = ui::RenameDocument(state, slot, newName, &why);
    }
    if (!renamed)
      throw std::runtime_error(why);
    return remote::Answer(
        remote::TabAnswer{slot, newName, state.parts[slot].id});
  }
  if (auto r = remote::HandleDrawingRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleMotionRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleReactionsRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleSpringsRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleRoutingRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleAssemblyRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleProjectRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleRequirementsRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleCheckModelRpc(state, m, p))
    return *r;
  if (auto r = remote::HandleTemplateRpc(state, m, p))
    return *r;
  if (m == "fit_view") {
    // The aspect of the PICTURE being framed, when that is not the viewport.
    // A `render_still` projects at the size it was asked for, so a fit solved
    // for the viewport crops it (docs/rendering/still-render.md#framing).
    // Both or neither: a width without a height is an aspect nobody stated,
    // and applying half of it silently frames for the wrong picture.
    const bool hasW = p.contains("width"), hasH = p.contains("height");
    if (hasW != hasH)
      throw std::runtime_error(
          "fit_view takes width AND height together — they are the size of "
          "the picture being framed, and one alone is not an aspect");
    float aspect = 0.0f;
    if (hasW) {
      const double w = p.at("width").get<double>();
      const double h = p.at("height").get<double>();
      if (!(w > 0.0) || !(h > 0.0))
        throw std::runtime_error("fit_view width and height are pixels, both "
                                 "greater than zero");
      aspect = static_cast<float>(w / h);
    }
    ui::FitCameraToDocument(state, aspect);
    return remote::Answer(remote::Done{});
  }
  if (m == "view") {
    // Standard view, snapped instantly (no animation) so the very next
    // screenshot captures the final framing.
    // params: {name: front|back|left|right|top|bottom|iso, fit?: true}
    const std::string name = p.at("name").get<std::string>();
    if (!ApplyStandardView(state, name, p.value("fit", true)))
      throw std::runtime_error(
          "unknown view: " + name +
          "; views: front, back, left, right, top, bottom, iso");
    return remote::Answer(remote::ViewAnswer{
        remote::Xyz(state.camera->GetPosition()),
        remote::Xyz(state.camera->GetTarget()), state.camera->GetDistance(),
        state.camera->GetFOV(), state.camera->GetAspectRatio()});
  }
  if (m == "frame_stats") {
    // The door that matters for agents and CI: a HUD nobody is looking at
    // proves nothing
    // (docs/rendering/frame-pacing.md#the-frame-time-instrument).
    if (p.contains("hud"))
      state.perfHudOpen = p.at("hud").get<bool>();
    // Start a fresh measurement window and say so, rather than returning an
    // average of the configuration you just changed and the one before it.
    if (p.value("reset", false)) {
      state.gpuStatsReset = true;
      // Clear what a reader sees NOW, not when the loop next runs: the flag
      // reaches the timer's ring a tick later, and a caller that asks again
      // in the same batch of requests would otherwise be handed the very
      // samples it just discarded.
      state.gpuStats = {};
      remote::FrameStatsAnswer out;
      out.reset = true;
      out.note = "GPU pass samples cleared; render again, then ask";
      return remote::Answer(out);
    }
    const size_t window = p.value("window", render::FrameTimer::kHistory);
    const render::FrameTimer::Stats fs = state.frameTimer.Snapshot(window);
    if (m_mode == RemoteMode::Headless) {
      // No frame loop here — this mode draws only when asked — so there is no
      // fps, no phase split and none of them are reported as zero, which
      // would read as "infinitely fast" to anything that plots it. What IS
      // measured is the part nothing else can measure honestly: with no
      // swapchain there is no image to wait for, so `main` is shading and not
      // the display stalling inside it
      // (docs/rendering/frame-pacing.md#measuring-a-pass-offscreen). Each
      // capture is one sample. {renders: N} measures N renders taken back to
      // back, saving nothing: the PNG encode between captures is what leaves
      // the GPU idle long enough for a laptop to drop its clocks, so a burst
      // measures the card as it runs in a real frame loop rather than at its
      // idle floor.
      if (p.contains("renders")) {
        const long want = p.at("renders").get<long>();
        if (want <= 0 || want > 10000)
          throw std::runtime_error(
              "renders must be between 1 and 10000 (it is a count of frames "
              "to draw, back to back, for the measurement)");
        if (!state.renderBurst)
          throw std::runtime_error("this build cannot render a burst here");
        state.renderBurst(static_cast<size_t>(want));
      }
      if (state.gpuStats.samples == 0)
        throw std::runtime_error(
            "nothing rendered yet in --headless: pass {renders: N} to draw "
            "N frames and measure them, or take a screenshot (each one is a "
            "sample), then ask again");
      remote::FrameStatsAnswer out;
      out.mode = "headless";
      out.renders = state.gpuStats.samples;
      remote::FrameGpu& gpu = out.gpu.emplace(remote::FrameGpuOf(state));
      // Read THESE when measuring: the first render after a state change
      // carries first-use work, and one outlier in six renders moved a
      // 0.05 ms pass to 2.47.
      gpu.shadow_p50_ms = state.gpuStats.shadowP50Ms;
      gpu.ssao_p50_ms = state.gpuStats.ssaoP50Ms;
      gpu.main_p50_ms = state.gpuStats.mainP50Ms;
      gpu.total_p50_ms = state.gpuStats.totalP50Ms;
      out.memory = remote::FrameMemoryNow();
      out.note = "per-pass GPU time over the last renders; no frame loop, so "
                 "no fps or CPU phase split. `main` is the scene alone (no "
                 "interface is drawn) and carries no swapchain wait, which a "
                 "windowed frame's does.";
      return remote::Answer(out);
    }
    if (fs.frames == 0)
      throw std::runtime_error(
          "no frames measured yet (the window may be minimised)");
    // The conclusion, not just the ingredients: which of wait/present holds
    // the vsync idle is a driver detail, so a caller reading one of them
    // alone would draw the wrong one.
    const double display =
        fs.phaseMs[static_cast<size_t>(render::FramePhase::Wait)] +
        fs.phaseMs[static_cast<size_t>(render::FramePhase::Present)];
    remote::FrameStatsAnswer out;
    out.frames = fs.frames;
    out.total_frames = state.frameTimer.TotalFrames();
    out.fps = fs.fps;
    out.avg_ms = fs.avgMs;
    out.p50_ms = fs.p50Ms;
    out.p95_ms = fs.p95Ms;
    out.max_ms = fs.maxMs;
    out.phases_ms = remote::FramePhasesOf(fs.phaseMs);
    out.cpu_ms = fs.avgMs - display;
    out.display_ms = display;
    // Iterations the idle throttle paced
    // (docs/rendering/frame-pacing.md#idle-throttle): a low fps with a high
    // idle share is the app resting, not the app slow.
    out.idle_frames = fs.idleFrames;
    // Frames drawn and presented; an idle frame that would be the one on
    // screen is shown again instead
    // (docs/rendering/frame-pacing.md#an-unchanged-frame-is-not-drawn).
    out.drawn_frames = fs.drawnFrames;
    // Who last held/restored full rate, and how long ago — "idle 0% while
    // hands-off" is undiagnosable without the waker's name.
    out.wake = state.pacerWake;
    out.wake_age_s = state.pacerWakeAgeS;
    // The worst frame's own phase split (its total is max_ms): which phase
    // held the hitch the averages dilute away.
    out.worst_phases_ms = remote::FramePhasesOf(fs.worstPhaseMs);
    out.worst_idle = fs.worstIdle;
    // Which PASS the GPU spends its time on — the number the CPU split
    // cannot see. supported:false names the reason (a queue with no
    // timestamp support) instead of omitting the key.
    out.gpu = remote::FrameGpuOf(state);
    // The display half's own shape. A present time that is a MULTIPLE of the
    // refresh period with `images` at 2 is the FIFO cliff, not a slow GPU —
    // and nothing else in the app can be asked about it.
    out.swapchain =
        remote::FrameSwapchain{state.swapchainImages, state.presentMode};
    out.hud = state.perfHudOpen;
    out.memory = remote::FrameMemoryNow();
    return remote::Answer(out);
  }
  if (m == "get_settings") {
    // The whole struct, not one method per setting: the assistant and the
    // human stay on the same interface, and every setting is testable
    // headlessly.
    return remote::Answer(remote::SettingsAnswerOf(state));
  }
  if (m == "set_settings") {
    // rpc-params: opaque
    // Not parked: --headless, or no gpu_device in it (ParkSettingsRequest).
    return remote::Answer(remote::ApplySettingsRequest(state, p.raw()));
  }
  if (m == "get_keymap") {
    const keymap::Keymap& keys = state.settings.keys;
    const bool filtered = p.contains("context");
    std::string want;
    if (filtered) {
      want = p.at("context").get<std::string>();
      bool known = false;
      for (keymap::Context c : keymap::AllContexts())
        known = known || want == keymap::ContextName(c);
      if (!known)
        throw std::runtime_error("unknown context: " + want);
    }
    remote::GetKeymapAnswer out;
    for (const keymap::Binding& b : keymap::Defaults()) {
      if (filtered && want != keymap::ContextName(b.ctx))
        continue;
      remote::KeymapBinding& row = out.bindings.emplace_back();
      row.id = b.id;
      row.context = keymap::ContextName(b.ctx);
      row.section = b.section;
      row.label = b.label;
      row.chord = keys.Text(b.id);
      row.default_ = b.chord;
      row.custom = !keys.IsDefault(b.id);
      if (const keymap::Chord alt = keys.Alt(b.id))
        row.alt = keymap::FormatChord(alt);
      if (b.hidden)
        row.hidden = true;
    }
    for (const keymap::Conflict& c : keys.Conflicts())
      out.conflicts.push_back({.context = keymap::ContextName(c.ctx),
                               .chord = keymap::FormatChord(c.chord),
                               .commands = {c.a, c.b}});
    for (keymap::Context c : keymap::AllContexts())
      out.contexts.push_back(keymap::ContextName(c));
    out.active = keymap::ContextName(ui::ActiveContext(state));
    return remote::Answer(out);
  }
  if (m == "set_keybinding") {
    const std::string command = p.at("command").get<std::string>();
    if (keymap::Find(command) == nullptr)
      throw std::runtime_error(
          "unknown command: " + command +
          " (get_keymap lists them; Escape/Enter/Delete are fixed verbs, not "
          "commands)");
    keymap::Keymap& keys = state.settings.keys;
    const keymap::Keymap before = keys;
    const bool reset = p.contains("reset") && p.at("reset").get<bool>();
    // Two answers to one question, refused before either is applied -- the
    // chord used to go unread, and was refused as unknown after the reset
    // had been saved.
    if (reset && p.contains("chord"))
      throw std::runtime_error(
          "set_keybinding: {reset: true} restores the default chord; a "
          "`chord` as well says something else -- pass one of them");
    if (reset) {
      keys.Reset(command);
    } else {
      // An absent `chord` is not the same as an empty one: empty UNBINDS on
      // purpose, absent is a caller who forgot which they meant.
      if (!p.contains("chord"))
        throw std::runtime_error(
            "set_keybinding needs a 'chord' (\"\" unbinds) or {reset: true}");
      std::string error;
      if (!keys.Set(command, p.at("chord").get<std::string>(), &error))
        throw std::runtime_error(error);
    }
    // Persist NOW rather than arming the window's debounce, for the same
    // reason set_settings does: a --headless instance runs no GUI main loop.
    // A save that fails takes the binding back with it.
    std::string error;
    if (!settings::Save(state.settings, state.settingsSaved, &error)) {
      keys = before;
      throw std::runtime_error("could not save settings: " + error);
    }
    state.settingsSaved = state.settings;
    return remote::Answer(remote::KeybindingAnswer{command, keys.Text(command),
                                                   !keys.IsDefault(command)});
  }
  if (m == "set_render_options") {
    // Viewport render quality (S3): shadows on/off, SSAO off|half|full,
    // shadow-map size. Session state; the main loop applies target
    // recreation. With no params this just reads the current state.
    if (!state.meshRenderer) // the NeedsRenderer gate started it, or refused
      throw std::runtime_error("render options need a renderer, and this "
                               "instance has none");
    if (p.contains("shadows"))
      state.showShadows = p.at("shadows").get<bool>();
    if (p.contains("shadow_map")) {
      const int size = remote::IntParam(p.at("shadow_map"), "shadow_map");
      if (size != 1024 && size != 2048)
        throw std::runtime_error("shadow_map must be 1024 or 2048");
      state.shadowMapSize = size;
    }
    if (p.contains("ssao")) {
      const std::string q = p.at("ssao").get<std::string>();
      if (q == "off") {
        state.showAmbientOcclusion = false;
      } else if (q == "half" || q == "full") {
        state.showAmbientOcclusion = true;
        state.ssaoFullRes = (q == "full");
      } else {
        throw std::runtime_error("ssao must be off, half or full");
      }
    }
    return remote::Answer(remote::RenderOptionsAnswer{
        state.showShadows,
        !state.showAmbientOcclusion ? "off"
                                    : (state.ssaoFullRes ? "full" : "half"),
        state.shadowMapSize});
  }
  if (m == "select_face") {
    if (!state.faceSelector || !state.meshRenderer)
      throw std::runtime_error(
          "face selection needs render meshes, and this instance has none");
    // --headless projects the document into the renderers only when
    // something reads it (ui::SyncRenderersToDocument). This is one of those
    // readers: without it, every id below belongs to the geometry as it was
    // before the last edit — a face that resolves, and is the wrong face.
    ui::SyncRenderersToDocument(state);
    uint32_t mesh = 0, face = 0;
    if (p.contains("element")) {
      // Stable element name (list_elements), e.g. {"element": "2/g4"} — no
      // volatile mesh ids needed. Names are unique per document (prefixed by
      // the creating feature), so the body scan is unambiguous.
      if (!state.document)
        throw std::runtime_error("no document");
      const std::string el = p.at("element").get<std::string>();
      const auto& bodies = state.document->GetBodies();
      bool found = false;
      for (size_t i = 0; i < bodies.size() && !found; ++i) {
        for (const auto& [idx, name] : bodies[i].elementMap.names) {
          if (name != el)
            continue;
          if (i >= state.gpu.documentMeshes.size())
            throw std::runtime_error("body has no render mesh yet");
          mesh = state.gpu.documentMeshes[i].meshId;
          face = static_cast<uint32_t>(idx);
          found = true;
          break;
        }
      }
      if (!found)
        throw std::runtime_error("no face named '" + el +
                                 "' (see list_elements)");
    } else {
      // Without an element the call names {mesh, face}.
      // rpc-params: mesh, face
      mesh = p.at("mesh").get<uint32_t>();
      face = p.at("face").get<uint32_t>();
    }
    uint32_t first = 0, count = 0;
    if (!state.faceSelector->GetFaceVertexRange(mesh, face, first, count))
      throw std::runtime_error("no such face");
    // Drive the Selection (U1b) — renderer highlights are its projection.
    // The mirror into FaceSelector happens in SyncSelectionHighlights; a
    // direct write here would be cleared next frame.
    {
      const auto ref = ui::FaceElementRef(state, mesh, face);
      if (!ref)
        throw std::runtime_error("face has no stable name");
      state.selection.Replace({ui::SelectionItem::Kind::Face, 0, *ref});
    }
    return remote::Answer(remote::SelectFaceAnswer{
        remote::Xyz(state.faceSelector->GetFaceNormal(mesh, face)),
        remote::Xyz(state.faceSelector->GetFaceCenter(mesh, face))});
  }
  if (m == "set_camera") {
    // Direct camera control (the view/fit RPCs only snap to standard views):
    // params: {target?: [x,y,z], direction?: [x,y,z] (unit offset from target
    // toward the camera), up?: [x,y,z], distance?: mm, fov_deg?: degrees}.
    // Applied in that order; each field optional. Works headless (camera state
    // only).
    if (!state.camera)
      throw std::runtime_error("no camera");
    // Read whole before anything moves. A call that places the whole camera
    // replaces the fit an open owes; any other moves from the fitted camera,
    // which is made first
    // (docs/rendering/README.md#the-camera-fit-waits-for-a-look).
    (void)CameraMoved(*state.camera, p);
    if (p.contains("target") &&
        (p.contains("eye") ||
         (p.contains("direction") && p.contains("distance"))))
      ui::DropCameraFit(state);
    else
      ui::SettleCameraFit(state);
    Camera& cam = *state.camera;
    cam = CameraMoved(cam, p);
    return remote::Answer(remote::SetCameraAnswer{
        remote::Xyz(cam.GetPosition()), remote::Xyz(cam.GetTarget()),
        cam.GetDistance(), cam.GetFOV()});
  }
  if (m == "reset_layout") {
    // Rebuild the default dock layout (panels re-docked to their edges) — the
    // recovery for a wedged imgui.ini state, without restarting the app.
    state.buildDefaultDockLayout = true;
    return remote::Answer(remote::Done{});
  }
  if (m == "orient_to_face") {
    if (!state.faceSelector)
      throw std::runtime_error(
          "face selection needs render meshes, and this instance has none");
    ui::SyncRenderersToDocument(state); // resolves through documentMeshes
    const ui::SelectionItem* it =
        state.selection.First(ui::SelectionItem::Kind::Face);
    uint32_t mesh = 0, face = 0;
    if (it == nullptr || !ui::ResolveFaceItem(state, *it, mesh, face))
      throw std::runtime_error("no face selected");
    state.camera->AlignToFace(state.faceSelector->GetFaceCenter(mesh, face),
                              state.faceSelector->GetFaceNormal(mesh, face));
    return remote::Answer(remote::Done{});
  }

  handled = false;
  return json();
}

remote::DebugFaultAnswer
RemoteServer::RunDebugFault(ui::AppState& state, const remote::RpcParams& p) {
  const std::string kind = p.at("kind").get<std::string>();
  const char* allow = std::getenv("LOBOLE_ALLOW_DEBUG_CRASH");
  if (allow == nullptr || std::string(allow) != "1")
    throw std::runtime_error(
        "debug_fault is refused: it fails on purpose, so it runs only when "
        "the app was started with LOBOLE_ALLOW_DEBUG_CRASH=1 in its "
        "environment. Nothing was done.");
  LOG_WARN("debug_fault: failing on purpose ({})", kind);
  if (kind == "out_of_range") {
    (void)std::vector<int>{}.at(1);
    return {};
  }
  if (kind == "json_out_of_range") {
    (void)json::object().at("debug_fault");
    return {};
  }
  if (kind == "bad_optional_access") {
    (void)std::optional<int>{}.value();
    return {};
  }
  if (kind == "standard_failure")
    throw Standard_ConstructionError("debug_fault: a kernel throw");
  if (kind == "refusal")
    throw std::runtime_error("debug_fault: a deliberate refusal");
  if (kind == "type_error") {
    (void)json("text").get<int>(); // checked: the planted throw
    return {};
  }
  if (kind == "edit_then_out_of_range") {
    if (!state.document)
      throw std::runtime_error("debug_fault edit_then_out_of_range needs "
                               "a part tab");
    Request add;
    add.method = "add_feature";
    add.params = {{"feature",
                   {{"type", "Box"},
                    {"name", "debug_fault"},
                    {"on", "Top"},
                    {"width", 1.0},
                    {"depth", 1.0},
                    {"height", 1.0}}}};
    remote::RpcParams addParams{add.params}; // holds a reference
    bool addHandled = false;
    HandleSemantic(add, state, addHandled, addParams);
    (void)std::vector<int>{}.at(1);
    return {};
  }
  if (kind == "occ_fault")
    return remote::FaultInOccScope();
  if (kind == "device_lost") {
    // Marks the device lost as the frame loop does on
    // VK_ERROR_DEVICE_LOST; the frame boundary that sees it next rebuilds
    // the device in place, or reaches the backstop
    // (docs/rendering/README.md#rebuilding-the-device).
    if (state.renderer.device.empty())
      throw std::runtime_error(
          "debug_fault device_lost needs a renderer, and this instance has "
          "not started one (renderer.state " +
          state.renderer.state + "): there is nothing to lose");
    ui::InjectDeviceLoss(state, "debug_fault");
    remote::DebugFaultAnswer out;
    out.lost = true;
    out.lost_reason = state.renderer.lostReason;
    return out;
  }
  if (kind == "nonfinite") {
    remote::DebugFaultAnswer out;
    out.nan = std::numeric_limits<double>::quiet_NaN();
    out.values = {1.0, std::numeric_limits<double>::infinity()};
    return out;
  }
  if (kind == "write_then_refuse") {
    std::ofstream("debug_fault.txt") << "written before a refusal\n";
    throw std::runtime_error("debug_fault: refused after writing "
                             "debug_fault.txt");
  }
  throw std::runtime_error("debug_fault: no kind '" + kind + "'");
}

// A refused batch whose calls pushed nothing edited nothing (a batch's calls
// edit through the histories): its deferred regeneration rebuilt the part
// as it stood, which reads the revision it had
// (docs/scripting/rpc.md#a-refused-call-changes-nothing).
static void KeepRevisionIfUntouched(ui::AppState& state, const EditMarks& marks,
                                    const std::string& undone) {
  if (undone.empty() && state.document &&
      state.document.get() == marks.document && state.commands &&
      state.commands.get() == marks.commands &&
      state.commands->UndoDepth() == marks.commandDepth)
    state.document->RestoredTo(marks.revision);
}

remote::BatchAnswer RemoteServer::RunBatch(ui::AppState& state,
                                           remote::RpcParams& p) {
  // One transaction, one regeneration, one undo step
  // (docs/scripting/rpc.md#batch). The gripper dogfood spent 86 calls on
  // two parts and an assembly, each paying a full regeneration of a
  // 200-body part; adding the features and regenerating once is the same
  // document for a fraction of the work (Document::BulkEdit's own
  // rationale, which had no way in from here).
  if (m_inBatch)
    throw std::runtime_error(
        "batch does not nest — put the inner calls in the outer list");
  const json& calls = p.at("calls");
  const bool stopOnError = p.value("stop_on_error", true);
  if (!calls.is_array())
    throw std::runtime_error(
        "batch 'calls' is an array of {method, params} objects");
  if (calls.empty())
    throw std::runtime_error("batch 'calls' is empty — nothing to run");

  for (size_t i = 0; i < calls.size(); i++) {
    if (!calls[i].is_object() || !calls[i].contains("method"))
      throw std::runtime_error("batch call " + std::to_string(i + 1) +
                               " is not {method, params}");
    const std::string sub = calls[i].at("method").get<std::string>();
    if (sub == "batch")
      throw std::runtime_error(
          "batch does not nest — put the inner calls in the outer list. "
          "The document is unchanged.");
    // A call that draws needs the renderer up before the transaction
    // opens, so a refusal changes nothing
    // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    if (MethodFlags(sub) & remote::NeedsRenderer) {
      std::string why;
      if (!remote::EnsureRenderer(state, &why))
        throw remote::ContractError(
            "batch call " + std::to_string(i + 1) + ": " +
                remote::NoRendererMessage(sub, why) + " The batch ran nothing.",
            remote::NoRendererDiagnostic(sub, why));
      ui::SettleCameraFit(state); // a look, before the transaction opens
    }
    if (MethodFlags(sub) & remote::NotInBatch)
      throw std::runtime_error(
          "batch call " + std::to_string(i + 1) + ": '" + sub +
          "' cannot run inside a batch: a batch rolls the document's undo "
          "histories back on failure, and this reaches outside them (a "
          "file, the git tree, the window, a tab, or an edit no undo "
          "history holds). Call it on its own, before or after the batch. "
          "The document is unchanged.");
    if (IsUiAction(sub))
      throw std::runtime_error(
          "'" + sub +
          "' is a UI action, which drives the real window through the test "
          "engine and cannot be rolled back: call it outside the batch. The "
          "document is unchanged.");
    if (!IsKnownMethod(sub))
      throw std::runtime_error("batch call " + std::to_string(i + 1) +
                               ": no method '" + sub +
                               "' (see describe). The document is "
                               "unchanged.");
    // Every call's keys against its row before ANY call runs: a $ref
    // replaces a value, never a key, so this is already the final shape.
    // A typed call's values too, unless a $ref stands in for one: that
    // value is only known when the call it names has run, and the call is
    // checked again then. Not under stop_on_error: false, which reports a
    // failed call in place and runs the rest.
    if (calls[i].contains("params")) {
      const json& sp = calls[i].at("params");
      std::optional<remote::ContractError> refusal =
          UndeclaredParamsError(sub, sp);
      if (!refusal)
        refusal = NulStringError(sub, sp);
      if (!refusal && stopOnError && !ContainsRef(sp)) {
        try {
          ValidateRequestContract(sub, sp);
        } catch (const remote::ContractError& e) {
          refusal = e;
        }
      }
      if (refusal) {
        json diagnostic = refusal->diagnostic;
        diagnostic["call"] = i + 1;
        throw remote::ContractError("batch call " + std::to_string(i + 1) +
                                        ": " + refusal->what() +
                                        " The document is unchanged.",
                                    diagnostic);
      }
      if (const std::string why = BatchRefusalFor(state, sub, sp); !why.empty())
        throw std::runtime_error(
            "batch call " + std::to_string(i + 1) + ": '" + sub + "' " + why +
            ". Call it on its own, before or after the batch. The "
            "document is unchanged.");
    }
  }

  // What the batch says it will produce, read and checked with the rest
  // before anything runs (docs/scripting/rpc.md#expect).
  std::optional<remote::Expectations> expectations;
  if (p.contains("expect"))
    expectations = remote::ReadExpectations(state, p.at("expect"), "batch");

  // Whether a bad RESULT undoes the batch as a failed call does
  // (docs/scripting/rpc.md#a-batch-that-undoes-itself): read with the rest,
  // so a rollback_on the batch cannot honour is refused before it runs.
  bool rollbackOnRegen = false;
  bool rollbackOnExpect = false;
  if (p.contains("rollback_on")) {
    const json& v = p.at("rollback_on");
    if (!v.is_string() || (v != "regen" && v != "expect" && v != "both")) {
      remote::ContractError e(
          "batch", "invalid_argument", "/params/rollback_on",
          json{{"enum", {"regen", "expect", "both"}}}, v,
          "batch: 'rollback_on' must be one of: regen, expect, both; got " +
              v.dump() + ". The batch ran nothing.");
      e.diagnostic["accepted"] = {"regen", "expect", "both"};
      throw e;
    }
    const std::string on = v.get<std::string>();
    rollbackOnRegen = on == "regen" || on == "both";
    rollbackOnExpect = on == "expect" || on == "both";
    if (rollbackOnExpect && !expectations)
      throw remote::ContractError(
          "batch", "missing_argument", "/params/expect", "an expect object",
          nullptr,
          "batch: rollback_on '" + on +
              "' rolls the batch back on an `expect` miss, and this batch "
              "states no `expect` {volume_mm3?, mass_g?, body_count?, "
              "bbox_mm?, tolerance_pct}. Add one, or send rollback_on "
              "'regen'. The batch ran nothing.");
    if (rollbackOnRegen && !state.document)
      throw remote::ContractError(
          "batch", "invalid_argument", "/params/rollback_on", "a part tab", on,
          "batch: rollback_on '" + on +
              "' judges the part's regeneration, and the active tab is "
              "not a part. Switch to the part, or send rollback_on "
              "'expect'. The batch ran nothing.");
  }

  // The marks a rollback rewinds to. Both are taken before anything runs:
  // a part batch unwinds its commands, an assembly batch restores the
  // snapshot its first mutation pushed.
  const EditMarks marks = MarkEdits(state);
  const size_t undoMark = marks.commandDepth;
  // The heavy build the batch's one regeneration may ask for is the
  // batch's (Command::CausedBuild), noted once it is one undo step.
  const Document* batchDoc = state.document.get();
  const uint64_t batchSerial =
      batchDoc != nullptr ? batchDoc->PendingSerial() : 0;
  // The batch answers geometry ONCE, for the whole: its members' digests
  // are stripped below, and this is what the batch's own is against.
  const json preDigest = remote::BodyDigestOf(state.document.get());
  const size_t asmMark = marks.assemblyUndo;
  // The features failing before the first call, by id: rollback_on
  // 'regen' undoes the batch only for a failure it introduced, so a batch
  // that repairs part of a broken part is not undone for what it did not
  // break.
  std::set<uint64_t> failingBefore;
  if (rollbackOnRegen && batchDoc != nullptr)
    for (const auto& f : batchDoc->GetFeatures())
      if (!f->GetError().empty())
        failingBefore.insert(f->GetId());

  std::vector<remote::BatchCall> results;
  std::vector<remote::BatchFailure> failed;
  json failures = json::array();
  // Each call's result by index, for {"$ref": n}. Null where a call failed
  // or has not run; a reference into either is refused rather than
  // resolving to nothing.
  std::vector<json> byIndex(calls.size(), json());
  size_t regenerations = 0;
  std::optional<Document::BulkEdit> bulk;
  Document* bulkDoc = nullptr;
  const auto flush = [&] {
    if (bulk) {
      bulk.reset(); // the guard's release IS the regeneration
      bulkDoc = nullptr;
      regenerations++;
    }
  };

  m_inBatch = true;
  struct Guard {
    bool& flag;
    ~Guard() { flag = false; }
  } guard{m_inBatch};

  std::string fatal;
  std::vector<remote::LinkUpdated> batchLinks;
  for (size_t i = 0; i < calls.size(); i++) {
    const std::string sub = calls[i].at("method").get<std::string>();
    json subParams =
        calls[i].contains("params") ? calls[i].at("params") : json::object();
    // {"$ref": n} anywhere in the params is the result of call n — by
    // default its `id`, or {"$ref": n, "key": "..."} for another field.
    // Without this a batch could not express the API's commonest pair, a
    // sketch and the extrude that names it, and the whole verb would be
    // limited to calls that happen not to depend on each other.
    std::function<json(const json&)> resolveRefs = [&](const json& v) -> json {
      if (v.is_array()) {
        json out = json::array();
        for (const json& e : v)
          out.push_back(resolveRefs(e));
        return out;
      }
      if (!v.is_object())
        return v;
      if (v.contains("$ref")) {
        const json& which = v.at("$ref");
        if (!which.is_number_unsigned() || which.get<size_t>() == 0)
          throw std::runtime_error(
              "$ref takes the 1-based number of an EARLIER call in this "
              "batch, e.g. {\"$ref\": 1}");
        const size_t n = which.get<size_t>();
        if (n > i)
          throw std::runtime_error(
              "$ref names call " + std::to_string(n) +
              ", which has not run yet — a $ref points BACKWARD (this is "
              "call " +
              std::to_string(i + 1) + ")");
        if (byIndex[n - 1].is_null())
          throw std::runtime_error("$ref names call " + std::to_string(n) +
                                   ", which failed, so it returned nothing");
        const std::string key = v.value("key", std::string("id"));
        if (!byIndex[n - 1].is_object() || !byIndex[n - 1].contains(key)) {
          std::vector<std::string> had;
          if (byIndex[n - 1].is_object())
            for (auto it = byIndex[n - 1].begin(); it != byIndex[n - 1].end();
                 ++it)
              had.push_back(it.key());
          throw std::runtime_error("call " + std::to_string(n) +
                                   " returned no '" + key +
                                   "'; it returned: " + remote::KnownList(had));
        }
        return byIndex[n - 1].at(key);
      }
      json out = json::object();
      for (auto it = v.begin(); it != v.end(); ++it)
        out[it.key()] = resolveRefs(it.value());
      return out;
    };
    // A primitive placed `on` a face or a datum reads that geometry when
    // it is ADDED, not when it regenerates: deferred behind the batch's
    // regeneration it found no face, and [Box, Cylinder on the Box's
    // face] was refused as a batch while the same two calls one at a time
    // built (tools/fuzz.py, the replay from nothing). It flushes first.
    const json* subFeature = calls[i].contains("params") &&
                                     calls[i]["params"].is_object() &&
                                     calls[i]["params"].contains("feature")
                                 ? &calls[i]["params"]["feature"]
                                 : nullptr;
    // So does a feature whose element field is a query
    // (remote/ElementQuery.h): it is resolved on the bodies when added.
    const bool readsGeometryNow =
        (sub == "add_feature" && subFeature != nullptr &&
         subFeature->is_object() && subFeature->contains("on") &&
         (*subFeature)["on"].is_object()) ||
        ((sub == "add_feature" || sub == "modify_feature") &&
         subFeature != nullptr && remote::HoldsElementQuery(*subFeature));
    if ((MethodFlags(sub) & remote::Deferrable) && state.document &&
        !readsGeometryNow) {
      if (bulkDoc != state.document.get()) {
        flush();
        bulk.emplace(*state.document);
        bulkDoc = state.document.get();
      }
    } else {
      flush();
      // The gate before a read, as for a call made alone
      // (docs/modeling/derived.md#copies-that-keep-up).
      for (remote::LinkUpdated& u : LinksUpdatedRows(ui::RefreshLinks(state)))
        batchLinks.push_back(std::move(u));
    }
    try {
      subParams = resolveRefs(subParams);
      // Judged again with its $refs resolved, and against the document
      // the earlier calls have made (a variable one of them added).
      if (const std::string why = BatchRefusalFor(state, sub, subParams);
          !why.empty())
        throw std::runtime_error("'" + sub + "' " + why +
                                 ". Call it on its own, before or after "
                                 "the batch");
      bool subHandled = false;
      remote::RpcParams subP{subParams};
      Request subRequest;
      subRequest.method = sub;
      subRequest.params = subParams;
      const Document* subDoc = state.document.get();
      const uint64_t subStamp = subDoc ? subDoc->SaveStamp() : 0;
      const uint64_t subOpenings =
          subDoc ? ui::OpeningFeaturesDigest(*subDoc) : 0;
      json r = HandleSemantic(subRequest, state, subHandled, subP);
      // A route's part is its route's to write, and an opening's feature
      // its assembly's, inside a batch too.
      if (state.document.get() == subDoc) {
        std::string why = remote::RoutePartEditRefusal(state, subDoc, subStamp);
        if (why.empty())
          why = ui::SpringPartEditRefusal(state, subDoc, subStamp);
        if (why.empty())
          why = ui::OpeningEditRefusal(state, subDoc, subOpenings);
        if (!why.empty())
          throw std::runtime_error(why);
      }
      if (!subHandled)
        throw std::runtime_error(
            "'" + sub +
            "' is not a semantic method (it needs the GUI or a renderer) — "
            "call it outside the batch");
      // The same strict check the single-call path runs. Inside a
      // transaction it is not "applied, then rejected": the batch rolls
      // back, so a typo'd key leaves nothing behind.
      if (auto unknown = subP.UnknownKeys(); !unknown.empty())
        throw std::runtime_error(
            UnknownParamError(sub, unknown, subP.SeenKeys()));
      // Geometry is answered ONCE, by the batch's own regen. A per-call
      // summary here would be read from a document that has not
      // regenerated yet — the honest thing is not to send one.
      if (r.is_object()) {
        r.erase("regen");
        r.erase("digest");
      }
      // Held to its row as the same call made alone is
      // (remote/ReturnsCheck.h); a drift fails the call, and so rolls the
      // batch back.
      if (remote::returns::Active())
        if (auto drift = remote::returns::Check(sub, r, true))
          throw *drift;
      byIndex[i] = r;
      remote::BatchCall entry;
      entry.call = i + 1;
      entry.method = sub;
      entry.result = remote::AnyValue{r};
      // The id the call created, beside its number, as the same call made
      // alone answers it at its top level: a caller reads results[k].id
      // instead of listing what it just made.
      if (r.is_object() && r.contains("id"))
        entry.id = remote::AnyValue{r.at("id")};
      results.push_back(std::move(entry));
    } catch (...) {
      // Every exception, a kernel Standard_Failure included: one that got
      // past this used to leave the batch's earlier calls applied, since
      // the rollback below never ran. A handler that fell over carries
      // `internal` in its diagnostic (remote/RpcErrors.h).
      const remote::CaughtError caught = remote::DescribeCurrentException(sub);
      NoteRefusal(sub, caught.diagnostic, caught.message);
      json failure{{"call", i + 1}, {"method", sub}, {"error", caught.message}};
      if (!caught.diagnostic.is_null())
        failure["diagnostic"] = caught.diagnostic;
      failures.push_back(failure);
      remote::BatchFailure row{i + 1, sub, caught.message, std::nullopt};
      if (!caught.diagnostic.is_null())
        row.diagnostic = remote::FreeObject{caught.diagnostic};
      failed.push_back(row);
      if (stopOnError) {
        fatal = "batch call " + std::to_string(i + 1) + " (" + sub +
                ") failed: " + caught.message;
        break;
      }
      results.push_back(remote::BatchCall{row.call, row.method, std::nullopt,
                                          std::nullopt, row.error,
                                          row.diagnostic});
    }
  }
  flush();

  if (!fatal.empty()) {
    // Roll the whole thing back: the commands this batch pushed, and the
    // assembly state its first mutation snapshotted.
    // ...and the drawing's and the job's: every snapshot history the
    // calls pushed onto.
    const std::string undone = RollBackEdits(state, marks);
    KeepRevisionIfUntouched(state, marks, undone);
    const std::string message =
        fatal + ". The batch was rolled back: " +
        (undone.empty() ? std::string("nothing had changed") : undone) +
        ", so the document is as it was before the batch. " +
        std::to_string(calls.size() - results.size() - 1) +
        " later call(s) did not run.";
    // Always structured, whether or not the failure carried a diagnostic
    // of its own: the call's number and method are fields, not only words
    // of the sentence (docs/scripting/rpc.md#batch).
    const json& stopped = failures.back();
    remote::ContractError error("batch", "batch_failed", "/params/calls",
                                "all calls valid", failures, message);
    error.diagnostic["failures"] = failures;
    error.diagnostic["call"] = stopped.at("call");
    error.diagnostic["method"] = stopped.at("method");
    throw error;
  }

  // The result judged before it is kept: the regeneration summary and the
  // expectation, then either a rollback (rollback_on) or one undo step.
  json regenNow;
  std::optional<remote::RegenSummary> regenSummary;
  if (state.document) {
    regenSummary = remote::RegenSummaryOf(*state.document);
    regenNow = remote::Answer(*regenSummary);
  }
  json expectNow;
  std::optional<remote::ExpectAnswer> expectAnswer;
  if (expectations) {
    expectAnswer = remote::ExpectAnswerOf(state, *expectations);
    expectNow = remote::Answer(*expectAnswer);
  }
  json introduced = json::array();
  if (rollbackOnRegen && state.document && state.document.get() == batchDoc &&
      regenNow.contains("failed")) {
    const auto& features = state.document->GetFeatures();
    for (const json& row : regenNow.at("failed")) {
      const size_t index = row.value("index", size_t{0});
      if (index < features.size() &&
          !failingBefore.contains(features[index]->GetId()))
        introduced.push_back(row);
    }
  }
  const bool expectMissed =
      rollbackOnExpect && expectNow.is_object() && !expectNow.value("ok", true);
  if (!introduced.empty() || expectMissed) {
    json diagnostic{{"operation", "batch"},
                    {"code", "batch_rolled_back"},
                    {"path", "/params/rollback_on"},
                    {"param", "rollback_on"},
                    {"expected", p.at("rollback_on")}};
    std::vector<std::string> why;
    if (!introduced.empty()) {
      diagnostic["regen"] = {{"failed", introduced}};
      for (const json& row : introduced) {
        std::string said =
            "feature '" + row.value("name", std::string()) + "' (index " +
            std::to_string(row.value("index", size_t{0})) +
            ") failed to build: " + row.value("error", std::string());
        if (row.contains("fits") && row["fits"].is_object()) {
          const json& fit = row["fits"];
          if (fit.contains("fits_mm") && fit["fits_mm"].is_number())
            said += " (" + fit.value("param", std::string("size")) +
                    " fits up to " +
                    std::format("{:.6g}", fit["fits_mm"].get<double>()) +
                    " mm)";
        }
        why.push_back(said);
      }
    }
    if (expectMissed) {
      diagnostic["expect"] = {{"ok", false},
                              {"checks", expectNow.value("checks", json())}};
      for (const json& miss : expectNow.value("expect_failed", json::array()))
        why.push_back("expect missed: " + miss.get<std::string>());
    }
    diagnostic["observed"] = why;
    const std::string undone = RollBackEdits(state, marks);
    KeepRevisionIfUntouched(state, marks, undone);
    std::string message = "batch rolled back (rollback_on '" +
                          p.at("rollback_on").get<std::string>() + "'): ";
    for (size_t i = 0; i < why.size(); i++)
      message += (i ? "; " : "") + why[i];
    message += ". The batch was rolled back: " +
               (undone.empty() ? std::string("nothing had changed") : undone) +
               ", so the document is as it was before the batch.";
    throw remote::ContractError(message, std::move(diagnostic));
  }

  // One undo step for the whole batch, and one assembly snapshot.
  if (state.commands)
    state.commands->CoalesceSince(
        undoMark, "Batch of " + std::to_string(calls.size()) + " calls");
  if (state.commands && state.document && state.document.get() == batchDoc)
    state.commands->NoteCausedBuild(*state.document, batchSerial);
  if (state.assemblyHistory.undo.size() > asmMark + 1) {
    state.assemblyHistory.undo.resize(asmMark + 1);
    state.assemblyHistory.undoStamps.resize(asmMark + 1);
  }

  remote::BatchAnswer out;
  out.calls = calls.size();
  out.results = std::move(results);
  out.regenerations = regenerations;
  if (!failed.empty())
    out.failed = std::move(failed);
  if (!batchLinks.empty())
    out.links_updated = std::move(batchLinks);
  if (state.document) {
    out.regen = FoldRepeatedWarnings(*regenSummary);
    out.digest = remote::DigestOf(preDigest, *state.document);
  }
  // Judged after the last regeneration. Without rollback_on a miss leaves
  // the batch applied: the bodies are the evidence the caller needs to see
  // why.
  out.expect = std::move(expectAnswer);
  return out;
}

void NoteRefusal(const std::string& method, const json& diagnostic,
                 const std::string& message) {
  // A batch stopped by a call: that call was counted as it failed.
  if (method == "batch" && diagnostic.is_object() &&
      diagnostic.value("code", json()) == "batch_failed")
    return;
  remote::refusals::Note(method.empty() ? remote::refusals::kNoMethod
                         : FindMethod(method) != nullptr
                             ? std::string_view(method)
                             : remote::refusals::kUnknownMethod,
                         diagnostic, message);
}

namespace remote {
uint8_t MethodFlagsOf(const std::string& method) { return MethodFlags(method); }

bool MethodWaitsForBuilds(const std::string& method) {
  const MethodDoc* d = FindMethod(method);
  return d != nullptr && WaitsForBuilds(d->flags);
}

bool EnsureRenderer(ui::AppState& state, std::string* why) {
  if (!state.startRenderer) // the window: built before the first request
    return true;
  return state.startRenderer(why);
}

bool MayAttachRequirements(const std::string& method) {
  const MethodDoc* d = FindMethod(method);
  if (d == nullptr)
    return true;
  // Every answer is closed: it carries `requirements` only when its struct
  // declares the field.
  return d->returns.Names("requirements");
}
} // namespace remote

// The refusal for a request whose params the method's row does not take,
// BEFORE any handler runs (docs/scripting/rpc.md#parameters). The row is the
// vocabulary: rpc_params_gate holds it equal to the keys the handler reads,
// in both directions, so a key outside it is one no path of the handler
// reads. Learning that by running the handler -- which is how this used to
// work -- refused `cam_post {_timeout}` after it had written the G-code.
//
// Structured like a contract refusal (code unknown_argument, the key, the
// keys the row takes), for every method, typed or not.
std::optional<remote::ContractError>
UndeclaredParamsError(const std::string& method, const json& params) {
  const remote::MethodDoc* d = FindMethod(method);
  if (d == nullptr)
    return std::nullopt; // "unknown method" is the dispatcher's to say
  if (params.is_null())
    return std::nullopt;
  if (!params.is_object())
    return remote::ContractError(
        method, "invalid_argument", "/params", json{{"type", "object"}}, params,
        "'" + method + "' takes its params as an object {key: value}; got " +
            std::string(JsonTypeName(params)));
  const std::string ps = d->params ? d->params : "";
  if (ps == "*")
    return std::nullopt; // a free-form spec, read opaquely
  std::set<std::string> accepted;
  for (const std::string& k : remote::contract::ParamNames(ps))
    accepted.insert(k);
  std::vector<std::string> unknown;
  for (auto it = params.begin(); it != params.end(); ++it)
    if (accepted.count(it.key()) == 0)
      unknown.push_back(it.key());
  if (unknown.empty())
    return std::nullopt;
  remote::ContractError e(method, "unknown_argument", "/params/" + unknown[0],
                          json(accepted), params.at(unknown[0]),
                          UnknownParamError(method, unknown, accepted));
  e.diagnostic["accepted"] = json(accepted);
  if (unknown.size() > 1)
    e.diagnostic["unknown"] = unknown;
  return e;
}

// The vocabularies a typed row may name as `@name`: the same lists describe
// publishes under those keys, from the tables the parsers refuse against, so
// a contract cannot accept a value the handler then rejects.
const remote::contract::Vocabulary* ContractVocabulary(std::string_view name) {
  static const std::map<std::string, remote::contract::Vocabulary, std::less<>>
      vocabularies = [] {
        std::map<std::string, remote::contract::Vocabulary, std::less<>> v;
        // The remedy MateTypeFromString gives, which the contract now
        // refuses before it: a coupling is not a mate.
        v["mate_types"] = {DocumentIO::MateTypeNames(),
                           "To COUPLE two mates' degrees of freedom -- gears, "
                           "a rack and pinion, a screw -- the thing to add is "
                           "a RELATION, not a mate: see add_relation"};
        v["relation_kinds"] = {DocumentIO::RelationKindNames(), ""};
        v["route_kinds"] = {{route::KindName(RouteKind::Hose),
                             route::KindName(RouteKind::Cable),
                             route::KindName(RouteKind::Rigid)},
                            ""};
        v["route_type_kinds"] = {{route::KindName(RouteKind::Hose),
                                  route::KindName(RouteKind::Cable),
                                  route::KindName(RouteKind::Rigid), "wire",
                                  "sleeve"},
                                 ""};
        v["opening_shapes"] = {{opening::ShapeName(OpeningShape::Round),
                                opening::ShapeName(OpeningShape::Outline),
                                opening::ShapeName(OpeningShape::Rect)},
                               ""};
        v["material_slugs"] = {CADMaterials::MaterialLibrary::AllSlugs(), ""};
        std::vector<std::string> views;
        for (const conv::NamedView& view : conv::kNamedViews)
          views.emplace_back(view.name);
        v["views"] = {std::move(views), ""};
        return v;
      }();
  const auto it = vocabularies.find(name);
  return it == vocabularies.end() ? nullptr : &it->second;
}

// Every method's request schema: an inspection contract's, or the one its
// typed row declares (docs/scripting/rpc.md#typed-contracts). Built once; a
// malformed row throws here naming itself, and rpc_contracts_smoke asks
// describe for every schema, so a test fails first.
const json* RequestSchemaOf(const std::string& method) {
  static const std::map<std::string, json> schemas = [] {
    std::map<std::string, json> out;
    const auto& inspection = remote::InspectionContracts().at("methods");
    for (auto it = inspection.begin(); it != inspection.end(); ++it)
      out[it.key()] = it.value().at("request");
    for (const auto& table : AllMethodTables())
      for (const remote::MethodDoc& d : table) {
        try {
          if (auto c = remote::contract::ParseColumn(d.params ? d.params : ""))
            out[d.name] =
                remote::contract::RequestSchema(*c, ContractVocabulary);
        } catch (const std::invalid_argument& e) {
          throw std::logic_error(std::string("MethodDoc row '") + d.name +
                                 "': " + e.what());
        }
      }
    return out;
  }();
  const auto it = schemas.find(method);
  return it == schemas.end() ? nullptr : &it->second;
}

// A feature spec's schema, by its type: the row's typed fields
// (FeatureTypeInfo::contract) with the keys every spec may carry beside
// them (docs/scripting/rpc.md#typed-feature-specs). Null for a type no row
// names; FeatureFromJson refuses that with the list of types.
const json* FeatureSchemaOf(const std::string& type) {
  static const std::map<std::string, json> schemas = [] {
    std::map<std::string, json> out;
    for (const DocumentIO::FeatureTypeInfo& info : DocumentIO::FeatureTypes()) {
      const std::string column = FeatureContractColumn(info);
      try {
        out[info.type] = remote::contract::RequestSchema(
            *remote::contract::ParseColumn(column), ContractVocabulary);
      } catch (const std::invalid_argument& e) {
        throw std::logic_error(std::string("feature type '") + info.type +
                               "' contract: " + e.what());
      }
    }
    return out;
  }();
  const auto it = schemas.find(type);
  return it == schemas.end() ? nullptr : &it->second;
}

// What get_state answers of a primitive: the stored world-coordinate
// dialect an older document holds (DocumentIO::kPrimitiveRetiredKeys), since
// a primitive asked for now is stored as a Sketch and an Extrude or Revolve
// and never as a Box, Sphere or Cylinder. tools/rpc_contract.py reads this
// table for the same schema.
constexpr std::pair<std::string_view, std::string_view>
    kStoredPrimitiveContracts[] = {
        {"Box", "position:number[3], position_expr?:string[3], "
                "width:number, width_expr?:string, height:number, "
                "height_expr?:string, depth:number, depth_expr?:string"},
        {"Sphere", "center:number[3], center_expr?:string[3], "
                   "radius:number, radius_expr?:string"},
        {"Cylinder", "center:number[3], center_expr?:string[3], "
                     "direction:number[3], radius:number, "
                     "radius_expr?:string, height:number, "
                     "height_expr?:string"},
};

// A get_state row's schema, by its type: its spec's, or a primitive's
// stored dialect.
const json* StateFeatureSchemaOf(const std::string& type) {
  static const std::map<std::string, json> stored = [] {
    std::map<std::string, json> out;
    for (const auto& [name, contract] : kStoredPrimitiveContracts)
      out[std::string(name)] = remote::contract::RequestSchema(
          *remote::contract::ParseColumn("type:'" + std::string(name) + "', " +
                                         DocumentIO::kFeatureCommonContract +
                                         ", " + std::string(contract)),
          ContractVocabulary);
    return out;
  }();
  const auto it = stored.find(type);
  return it != stored.end() ? &it->second : FeatureSchemaOf(type);
}

// Built once: a 50 000-feature get_state holds every row to it.
const json* StateFeatureRowSchemaOf(const std::string& type) {
  static const std::map<std::string, json> rows = [] {
    std::vector<std::string> types;
    for (const DocumentIO::FeatureTypeInfo& info : DocumentIO::FeatureTypes())
      types.emplace_back(info.type);
    for (const auto& [name, contract] : kStoredPrimitiveContracts)
      types.emplace_back(name);
    std::map<std::string, json> out;
    for (const std::string& t : types)
      if (const json* spec = StateFeatureSchemaOf(t)) {
        json s = *spec;
        remote::result::EachField<remote::StateFeature>([&](const auto& f) {
          if (f.name != "type")
            s["properties"][std::string(f.name)] = json::object();
        });
        out[t] = std::move(s);
      }
    return out;
  }();
  const auto it = rows.find(type);
  return it != rows.end() ? &it->second : nullptr;
}

std::string FeatureContractColumn(const DocumentIO::FeatureTypeInfo& info) {
  return std::string("type:'") + info.type + "', " +
         DocumentIO::kFeatureCommonContract + ", " + info.contract;
}

void ValidateRequestContract(const std::string& method, const json& params) {
  if (const json* schema = RequestSchemaOf(method))
    remote::ValidateInspectionValue(
        *schema, params.is_null() ? json::object() : params, method);
  // The spec inside add_feature and modify_feature is `feature:object` to
  // the method's own row; its type's contract types what is inside it, so a
  // wrong field is refused with the same structured diagnostic, by path,
  // before anything is built.
  if ((method == "add_feature" || method == "modify_feature") &&
      params.is_object() && params.contains("feature")) {
    const json& f = params.at("feature");
    if (f.is_object() && f.contains("type") && f.at("type").is_string())
      if (const json* schema =
              FeatureSchemaOf(f.at("type").get<std::string>())) {
        json spec = f;
        for (const char* k : DocumentIO::kFeatureEnvelopeKeys)
          spec.erase(k);
        // get_state's reports, which the handler compares with what the
        // feature reports now (TakeReportedEcho) or refuses on a new one.
        for (const char* k : DocumentIO::kFeatureReportedKeys)
          spec.erase(k);
        const std::string type = spec.at("type").get<std::string>();
        bool retired = false;
        if (type == "Box" || type == "Sphere" || type == "Cylinder")
          for (const char* k : DocumentIO::kPrimitiveRetiredKeys)
            retired = retired || spec.contains(k);
        if (!retired)
          remote::ValidateInspectionValue(*schema, spec, method,
                                          "/params/feature");
      }
  }
}

// The active tab's save stamp, whichever kind of document it holds (the
// value ProjectDirty compares against state.lastSavedVersion).
static uint64_t ActiveSaveStamp(const ui::AppState& state) {
  if (state.document)
    return state.document->SaveStamp();
  if (state.assembly)
    return state.assembly->SaveStamp();
  if (state.drawing)
    return state.drawing->Version();
  if (state.job)
    return state.job->SaveStamp();
  if (state.sim)
    return state.sim->SaveStamp();
  return 0;
}

EditMarks MarkEdits(const ui::AppState& state, bool forRollback) {
  EditMarks marks;
  marks.activePart = state.activePart;
  marks.activeStamp = ActiveSaveStamp(state);
  marks.lastSaved = state.lastSavedVersion;
  marks.document = state.document.get();
  marks.commands = state.commands.get();
  marks.commandDepth = state.commands ? state.commands->UndoDepth() : 0;
  marks.revision = state.document ? state.document->Revision() : 0;
  marks.assembly = state.assembly.get();
  marks.assemblyRevision = state.assembly ? state.assembly->Revision() : 0;
  marks.jobRevision = state.job ? state.job->Revision() : 0;
  marks.assemblyUndo = state.assemblyHistory.undo.size();
  marks.drawing = state.drawing.get();
  marks.drawingUndo = state.drawingHistory.undo.size();
  marks.job = state.job.get();
  marks.jobUndo = state.jobHistory.undo.size();
  marks.sim = state.sim.get();
  marks.simUndo = state.simHistory.undo.size();
  marks.projectVarUndo = state.projectVarHistory.undo.size();
  marks.projectMetaDirty = state.projectMetaDirty;
  if (!forRollback)
    return marks;
  if (state.commands)
    marks.commandRedo = state.commands->MarkRedo();
  marks.assemblyRedo = state.assemblyHistory.redo;
  marks.assemblyRedoStamps = state.assemblyHistory.redoStamps;
  marks.drawingRedo = state.drawingHistory.redo;
  marks.drawingRedoStamps = state.drawingHistory.redoStamps;
  marks.jobRedo = state.jobHistory.redo;
  marks.jobRedoStamps = state.jobHistory.redoStamps;
  marks.simRedo = state.simHistory.redo;
  marks.simRedoStamps = state.simHistory.redoStamps;
  marks.projectVarRedo = state.projectVarHistory.redo;
  auto& mutableState = const_cast<ui::AppState&>(state);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (static_cast<int>(i) != state.activePart &&
        ui::SlotVersion(mutableState, i) == state.parts[i].lastSavedVersion)
      marks.savedOtherSlots.push_back(state.parts[i].id);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (static_cast<int>(i) != state.activePart && state.parts[i].sim) {
      const ui::PartSlot& slot = state.parts[i];
      marks.stashedSims.push_back(
          {slot.id, slot.sim.get(), slot.simHistory.undo.size(),
           slot.sim->Version(),
           std::make_shared<const fem::SimDocument>(*slot.sim),
           slot.simHistory.redo, slot.simHistory.redoStamps});
    }
  for (size_t i = 0; i < state.parts.size(); i++)
    if (static_cast<int>(i) != state.activePart && state.parts[i].doc) {
      const ui::PartSlot& slot = state.parts[i];
      marks.stashedStacks.push_back(
          {slot.id, slot.doc.get(), slot.commands.get(),
           slot.commands ? slot.commands->UndoDepth() : 0,
           slot.commands ? slot.commands->MarkRedo() : CommandStack::RedoMark{},
           slot.doc->Revision()});
    }
  return marks;
}

std::string RollBackEdits(ui::AppState& state, const EditMarks& marks) {
  std::vector<std::string> what;
  // Each history only where the tab is still the one marked: a call that
  // switched tabs moved the histories with them, and the marks say nothing
  // about the tab that is active now.
  const bool partMarked = state.document && state.commands &&
                          state.document.get() == marks.document &&
                          state.commands.get() == marks.commands;
  // The project scope is one history for every tab, so it rolls back
  // whichever tab is active -- and interleaved with the part's commands,
  // newest first by the action clock both are stamped from: a feature edit
  // and a project edit that each saved the same feature's prior state
  // (extract_variables, then modify_feature) only come back right in the
  // reverse of the order they were made.
  auto& vars = state.projectVarHistory;
  size_t undone = 0;
  size_t varsUndone = 0;
  size_t tabsUndone = 0; // of varsUndone: tab renames and folder verbs
  if (vars.undo.size() > marks.projectVarUndo) {
    // The active part regenerates once, after the whole unwind.
    std::optional<Document::BulkEdit> bulk;
    if (partMarked)
      bulk.emplace(*state.document);
    for (;;) {
      const bool command =
          partMarked && state.commands->UndoDepth() > marks.commandDepth;
      const bool var = vars.undo.size() > marks.projectVarUndo;
      if (command &&
          (!var || state.commands->TopUndoStamp() > vars.undo.back().stamp))
        undone += state.commands->RollbackSince(state.commands->UndoDepth() - 1,
                                                *state.document);
      else if (var) {
        const bool tabs = vars.undo.back().layout.has_value();
        if (!ui::UndoProjectVars(state))
          break;
        varsUndone++;
        tabsUndone += tabs ? 1 : 0;
      } else
        break;
    }
    // Undo moved each entry onto redo; what was there before the call -- the
    // redo its first edit cleared -- goes back instead.
    vars.redo = marks.projectVarRedo;
    // Every entry the call pushed is undone: project.json holds what it held,
    // so it reads as saved as it did (the undo marked it edited).
    if (vars.undo.size() == marks.projectVarUndo && !marks.projectMetaDirty)
      state.projectMetaDirty = false;
  } else if (partMarked) {
    undone = state.commands->RollbackSince(marks.commandDepth, *state.document);
  }
  // The redo the call's first edit cleared. Only where the stack is back at
  // its mark: a call that undid below it moved entries the mark never saw.
  if (partMarked && state.commands->UndoDepth() == marks.commandDepth) {
    state.commands->RestoreRedo(marks.commandRedo);
    // The part is as it stood, so it reads the revision it had: the edit's
    // regeneration and its undo's moved Version(), which no caller should
    // see as a change (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    if (undone > 0 || varsUndone > 0)
      state.document->RestoredTo(marks.revision);
  }
  if (undone > 0)
    what.push_back(std::to_string(undone) + " edit(s) undone");
  if (varsUndone > tabsUndone)
    what.push_back("the project variables restored");
  if (tabsUndone > 0)
    what.push_back("the tabs' names and folders restored");
  // An edit made on another part tab by naming it, on that tab's own stack.
  // Only where the tab is still stashed and still holds the document marked:
  // a stack that moved there by a tab switch is not this one's to unwind.
  std::vector<uint64_t> restoredSlots;
  for (size_t i = 0; i < state.parts.size(); i++) {
    ui::PartSlot& slot = state.parts[i];
    if (static_cast<int>(i) == state.activePart || !slot.doc ||
        !slot.commands || slot.commands.get() == marks.commands)
      continue;
    for (const EditMarks::StashedStack& m : marks.stashedStacks)
      if (m.slot == slot.id && m.document == slot.doc.get() &&
          (m.commands == slot.commands.get() || m.commands == nullptr)) {
        const size_t depth = m.commands ? m.depth : 0;
        const size_t n = slot.commands->RollbackSince(depth, *slot.doc);
        if (n > 0) {
          what.push_back(std::to_string(n) + " edit(s) on '" + slot.name +
                         "' undone");
          restoredSlots.push_back(slot.id);
        }
        if (m.commands && slot.commands->UndoDepth() == depth) {
          slot.commands->RestoreRedo(m.redo);
          if (n > 0 || varsUndone > 0)
            slot.doc->RestoredTo(m.revision);
        }
      }
  }
  // A simulation edited behind the active tab: its document as marked, and
  // the steps its edits pushed taken off its history.
  for (size_t i = 0; i < state.parts.size(); i++) {
    ui::PartSlot& slot = state.parts[i];
    if (static_cast<int>(i) == state.activePart || !slot.sim)
      continue;
    for (const EditMarks::StashedSim& m : marks.stashedSims)
      if (m.slot == slot.id && m.sim == slot.sim.get() &&
          (slot.sim->Version() != m.version ||
           slot.simHistory.undo.size() > m.undo)) {
        *slot.sim = *m.before;
        auto& h = slot.simHistory;
        if (h.undo.size() > m.undo)
          h.undo.resize(m.undo);
        if (h.undoStamps.size() > m.undo)
          h.undoStamps.resize(m.undo);
        h.redo = m.redo;
        h.redoStamps = m.redoStamps;
        what.push_back("'" + slot.name + "' restored");
        restoredSlots.push_back(slot.id);
      }
  }
  // A project edit and its undo regenerated every part, and a stashed tab's
  // rollback moved its stamp: the ones saved before the call hold what they
  // held then, so they read saved again.
  for (size_t i = 0; i < state.parts.size(); i++) {
    const uint64_t id = state.parts[i].id;
    if (static_cast<int>(i) != state.activePart &&
        (varsUndone > 0 || std::find(restoredSlots.begin(), restoredSlots.end(),
                                     id) != restoredSlots.end()) &&
        std::find(marks.savedOtherSlots.begin(), marks.savedOtherSlots.end(),
                  id) != marks.savedOtherSlots.end())
      state.parts[i].lastSavedVersion = ui::SlotVersion(state, i);
  }
  // The snapshot histories: every edit pushed its pre-edit copy, so undoing
  // back to the mark restores exactly the state before the call; the redo
  // the call's first edit cleared then goes back as marked, in place of the
  // entries the undo moved onto it.
  const auto putRedoBack = [](auto& h, size_t undoMark, const auto& redo,
                              const std::vector<uint64_t>& stamps) {
    if (h.undo.size() != undoMark)
      return;
    h.redo = redo;
    h.redoStamps = stamps;
  };
  if (state.assembly && state.assembly.get() == marks.assembly) {
    if (state.assemblyHistory.undo.size() > marks.assemblyUndo) {
      while (state.assemblyHistory.undo.size() > marks.assemblyUndo &&
             ui::UndoAssembly(state)) {
      }
      ui::SolveActiveAssembly(state);
      what.push_back("the assembly restored");
      // As it stood, so it reads the revision it had (as a part does).
      if (state.assemblyHistory.undo.size() == marks.assemblyUndo)
        state.assembly->RestoredTo(marks.assemblyRevision);
    }
    putRedoBack(state.assemblyHistory, marks.assemblyUndo, marks.assemblyRedo,
                marks.assemblyRedoStamps);
  }
  if (state.drawing && state.drawing.get() == marks.drawing) {
    if (state.drawingHistory.undo.size() > marks.drawingUndo) {
      while (state.drawingHistory.undo.size() > marks.drawingUndo &&
             ui::UndoDrawing(state)) {
      }
      what.push_back("the drawing restored");
    }
    putRedoBack(state.drawingHistory, marks.drawingUndo, marks.drawingRedo,
                marks.drawingRedoStamps);
  }
  if (state.job && state.job.get() == marks.job) {
    if (state.jobHistory.undo.size() > marks.jobUndo) {
      while (state.jobHistory.undo.size() > marks.jobUndo &&
             ui::UndoJob(state)) {
      }
      what.push_back("the job restored");
      if (state.jobHistory.undo.size() == marks.jobUndo)
        state.job->RestoredTo(marks.jobRevision);
    }
    putRedoBack(state.jobHistory, marks.jobUndo, marks.jobRedo,
                marks.jobRedoStamps);
  }
  if (state.sim && state.sim.get() == marks.sim) {
    if (state.simHistory.undo.size() > marks.simUndo) {
      while (state.simHistory.undo.size() > marks.simUndo &&
             ui::UndoSim(state)) {
      }
      what.push_back("the simulation restored");
    }
    putRedoBack(state.simHistory, marks.simUndo, marks.simRedo,
                marks.simRedoStamps);
  }
  // Saved before the call and restored now: saved still. The restore moved
  // the stamp on, and without this a refused call would leave the project
  // reading as edited. Also when nothing was undone: a batch's deferred
  // regeneration runs even when its first call failed, and a regeneration
  // moves the stamp too -- `batch {calls: [delete_feature {$ref: 2}, ...]}`
  // was refused, "nothing had changed", and the project read as unsaved
  // (hostile_params_smoke). The histories are back at their marks either way.
  if (state.activePart == marks.activePart &&
      marks.activeStamp == marks.lastSaved &&
      state.lastSavedVersion == marks.lastSaved)
    state.lastSavedVersion = ActiveSaveStamp(state);
  std::string out;
  for (size_t i = 0; i < what.size(); i++)
    out += (i == 0 ? "" : i + 1 == what.size() ? " and " : ", ") + what[i];
  return out;
}
