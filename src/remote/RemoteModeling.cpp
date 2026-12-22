// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteModeling.h"
#include "remote/AnswerReadBack.h"

#include "core/features/ImportFeature.h"
#include "remote/ElementQuery.h"
#include "remote/ExprArgs.h"
#include "remote/FeatureReports.h"
#include "remote/RemoteServerInternal.h" // TakeReportedEcho
#include "ui/SelectionPipeline.h"

#include "cad/CADMaterials.h"
#include "cad/FaceSelector.h"
#include "core/Angles.h"
#include "core/Command.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/ElementOrigin.h"
#include "core/Expression.h"
#include "core/FeatureTrial.h"
#include "core/HeavyBuild.h"
#include "core/ImportAlign.h"
#include "core/Literals.h"
#include "core/MassProps.h"
#include "core/PickedRefs.h"
#include "core/Primitives.h"
#include "core/PrintSplit.h"
#include "core/Units.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/ReplaceFaceFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/features/WormFeature.h"
#include "core/io/MeshImportCost.h"
#include "core/io/ReadContext.h" // kMaxPartFeatures
#include "core/io/RecognitionJson.h"
#include "core/io/Serialization.h"
#include "core/sketch/SectionTrace.h"
#include "core/sketch/SketchCandidates.h"
#include "core/sketch/SketchOrientation.h"
#include "core/sketch/SketchSection.h"
#include "core/sketch/SketchSolver.h"
#include "core/sketch/SketchSplit.h"
#include "remote/InspectionContracts.h" // ContractError
#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RemotePrintFit.h" // PrintedThreadJson
#include "remote/RemoteProject.h"  // RequireFreshTabName
#include "remote/RemoteTemplates.h"
#include "remote/RpcContract.h"
#include "remote/results/ModelingResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // PartDocById
#include "ui/BackgroundJobs.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ImportActions.h" // ImportSketch
#include "ui/LiteralActions.h"
#include "ui/PreviewFeature.h"
#include "ui/RendererSync.h"
#include "ui/SketchInteraction.h"
#include "ui/ToleranceActions.h" // PrintedThreadFor

#include "common/ImageLimits.h"
#include "thirdparty/stb_image.h" // stbi_info_from_memory (impl in IBL.cpp)

#include <glm/glm.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

using nlohmann::json;

namespace remote {

// A printed thread's row, defined in RemotePrintFit.cpp beside
// PrintedThreadJson.
PrintedThreadRow PrintedThreadOf(const ui::PrintedThread& t);

namespace {
thread_local bool t_heavyTrialAllowed = false;
} // namespace

HeavyTrialScope::HeavyTrialScope(bool allowed) : m_was(t_heavyTrialAllowed) {
  t_heavyTrialAllowed = allowed;
}
HeavyTrialScope::~HeavyTrialScope() { t_heavyTrialAllowed = m_was; }
bool HeavyTrialScope::Allowed() { return t_heavyTrialAllowed; }

namespace {

// Radians from whichever spelling the caller used, refusing both at once.
//
// The third copy of the shape set_mate settled on (RemoteAssembly.cpp's
// MateRotationRadians) and the arc parser reuses (SerializeFeatures.cpp's
// AngleRadians): bare name = RADIANS, `_deg` twin = degrees, never both. They
// stay separate small readers rather than one shared helper because each
// names what IS accepted in its own message, and the part that must not drift
// — the factor — is core/Angles.h now.
//
// `absent` is what a caller who passed neither gets, so an optional angle and
// a required one share one reader.
//
// Takes the VALUES rather than the params object, exactly as
// MateRotationRadians does and for its reason: rpc_params_gate learns a
// method's vocabulary by reading which keys the handler touches, and a helper
// that reached into `p` itself would make the method look as though it had
// quietly stopped accepting either spelling.
double AngleParam(bool hasRad, double rad, bool hasDeg, double deg,
                  const char* radKey, const char* degKey, double absent) {
  if (hasRad && hasDeg)
    throw std::runtime_error(std::string("pass ") + radKey + " (radians) or " +
                             degKey + " (degrees), not both");
  if (hasDeg)
    return angles::ToRadians(deg);
  if (!hasRad)
    return absent;
  // The one check that rests on GEOMETRY rather than on guessing what the
  // caller meant: more than a full turn is a circle, not a sweep or a pinned
  // angle. A number meant as degrees trips it from 7 upward, which is every
  // realistic case, and the message names the likely cause instead of
  // building a plausible wrong part. Same defence as the arc parser's.
  if (!angles::IsPlausibleSweep(rad))
    throw std::runtime_error(
        std::string(radKey) + " is RADIANS and " + std::to_string(rad) +
        " is more than a full turn — pass " + degKey + " to say degrees");
  return rad;
}

// A Thread the tables refuse -- a designation that claims a series and is
// not a row ("M8 printed nut"), a pitch that is not the row's (never
// swapped for the table's), a custom thread without one, a class suffix
// the series lacks or that disagrees with thread_class, a flank angle
// outside the range -- is refused before it is stored, so the call changes
// nothing (docs/scripting/rpc.md#a-refused-call-changes-nothing):
// ThreadFeature::WhyRefused, the one check regeneration also makes, so the
// call and the feature's error can never disagree. What needs the face (a
// thread_class on the wrong side, a designation that does not fit the
// face) stays the feature's error, reported in `regen`. A thread that was
// stored refused was reported later as "external, Ø0" by get_print_process,
// describing a thread that was never there.
void RefuseThread(const Feature& f) {
  if (const auto* th = dynamic_cast<const ThreadFeature*>(&f))
    if (const std::string why = th->WhyRefused(); !why.empty())
      throw std::runtime_error("Thread: " + why);
}

// An Import of a mesh past the triangle limit, added or edited in: built
// here it would sew on the frame for minutes with nothing to cancel it.
// import_step reads it off the frame, with progress, a cancel and the
// override (docs/interchange/README.md#what-a-mesh-costs). A mesh under the
// limit is as before.
void RefuseLargeMeshImport(const Feature& f) {
  const auto* imp = dynamic_cast<const ImportFeature*>(&f);
  if (imp == nullptr)
    return;
  // A mesh body sews nothing: its own limit is the read's.
  if (imp->representation == mesh::Representation::Mesh ||
      imp->representation == mesh::Representation::Auto)
    return;
  if (const auto cost = interchange::MeshImportCost(imp->path);
      cost && cost->overLimit)
    throw std::runtime_error(
        "Import: " +
        interchange::LargeMeshRefusal(imp->path, *cost,
                                      "import_step {allow_large_mesh: true}, "
                                      "which reads it off the frame with "
                                      "progress and a cancel"));
}

// An Import's `representation` names a mesh, and a new mesh import that
// names none takes the user's preference -- a saved one that names none is
// facets, which is how its faces were named
// (docs/interchange/README.md#recognising-a-faceted-mesh).
void ImportRepresentationDefault(const ui::AppState& state, json& fj) {
  if (!fj.is_object() || fj.value("type", std::string{}) != "Import")
    return;
  const std::string path = fj.value("path", std::string{});
  if (!ImportFeature::IsMesh(path)) {
    if (fj.contains("representation"))
      throw std::runtime_error("Import: representation: '" + path +
                               "' is not a mesh; it is for STL, OBJ, PLY "
                               "and glTF");
    return;
  }
  if (!fj.contains("representation"))
    fj["representation"] = mesh::ToString(ui::MeshRepresentationSetting(state));
}

// Changing what an Import's mesh becomes renumbers every face it has, so a
// feature that names one would land on another: refused while anything in
// the part refers to the import, naming what does.
void RefuseReferencedRepresentationChange(const Document& doc,
                                          const ImportFeature& was,
                                          const ImportFeature& now) {
  if (was.representation == now.representation &&
      (now.representation != mesh::Representation::Recognize ||
       was.minSides == now.minSides))
    return;
  const std::string users = ui::ImportReferrers(doc, was);
  if (!users.empty())
    throw std::runtime_error(
        "Import '" + was.GetName() +
        "': changing its representation or min_sides renumbers every face "
        "it has, and " +
        users + " refer to them; delete or re-pick those first");
}

// A HolePattern's `anchor: {frame}` may name the frame; the feature stores
// its id. A name or id that is no Frame, DatumPlane or DatumAxis of the part
// is refused listing the ones it has (datumframe::Find).
void ResolveHolePatternFrame(const Document& doc, json& fj) {
  if (!fj.is_object() || fj.value("type", std::string{}) != "HolePattern" ||
      !fj.contains("anchor") || !fj.at("anchor").is_object() ||
      !fj.at("anchor").contains("frame"))
    return;
  json& frame = fj["anchor"]["frame"];
  if (!frame.is_string() && !frame.is_number_integer() && !frame.is_object())
    return; // the reader refuses it in its own words
  // A Frame a Template instance publishes too, by id, name or {instance,
  // name} (docs/modeling/templates.md#published-frames).
  std::string anchors;
  const Feature* fr = nullptr;
  try {
    fr = datumframe::Find(doc, frame, anchors, /*published=*/true);
  } catch (const std::exception& e) {
    throw std::runtime_error(
        "HolePattern refused: anchor frame: " + std::string(e.what()) +
        ". The document is unchanged");
  }
  if (fr == nullptr)
    throw std::runtime_error(
        "HolePattern refused: anchor frame " + frame.dump() +
        " is not a Frame, DatumPlane or DatumAxis of this part; it has: " +
        (anchors.empty() ? std::string("none") : anchors) +
        ". The document is unchanged");
  frame = fr->GetId();
}

// A datum's point `{frame}` may name the Frame
// (docs/modeling/README.md#datums-on-datums); the feature stores its id. A
// name no Frame of the part has, or two have, is refused listing the Frames.
// An id is left to the feature, which refuses one that is no earlier Frame.
void ResolveDatumPointFrames(const Document& doc, json& fj) {
  if (!fj.is_object())
    return;
  const std::string type = fj.value("type", std::string{});
  std::vector<json*> points;
  if (type == "Frame") {
    for (const char* key : {"origin", "toward", "beside"})
      if (fj.contains(key))
        points.push_back(&fj[key]);
  } else if (type == "DatumAxis" || type == "DatumPlane" || type == "Curve3D") {
    if (fj.contains("points") && fj.at("points").is_array())
      for (json& p : fj["points"])
        points.push_back(&p);
  }
  for (json* p : points) {
    if (!p->is_object() || !p->contains("frame") ||
        !(p->at("frame").is_string() || p->at("frame").is_object()))
      continue;
    // The part's own Frames and those its Template instances publish, by
    // name or as {instance, name}
    // (docs/modeling/templates.md#published-frames).
    const json want = p->at("frame");
    std::string frames;
    for (const Feature* f : datumframe::Frames(doc))
      frames += (frames.empty() ? "" : ", ") + std::to_string(f->GetId()) +
                " (" + datumframe::DisplayName(doc, f->GetId()) + ")";
    const Feature* found = nullptr;
    try {
      std::string listing;
      found = datumframe::Find(doc, want, listing, /*published=*/true);
    } catch (const std::exception& e) {
      throw std::runtime_error(type + " refused: a point's frame: " + e.what() +
                               ". The document is unchanged");
    }
    if (found == nullptr || dynamic_cast<const FrameFeature*>(found) == nullptr)
      throw std::runtime_error(type + " refused: a point's frame " +
                               want.dump() +
                               " is no Frame of this part; its Frames: " +
                               (frames.empty() ? std::string("none") : frames) +
                               ". The document is unchanged");
    (*p)["frame"] = found->GetId();
  }
}

// What a key that takes a Frame or a datum by id may name instead
// (docs/modeling/README.md#frames-and-datums-by-name).
enum class AnchorWanted { Frame, Plane, FrameOrPlane };

// `v` -- a name, or {instance, name} where a Frame is wanted -- becomes the
// id of the one anchor it names, so the feature stores the id and a rename
// cannot break it. A name nothing has, two share, or that names the wrong
// kind is refused listing what is accepted. A number is left to the feature.
void ResolveAnchorName(const Document& doc, json& v, AnchorWanted wanted,
                       const std::string& what) {
  const bool frames = wanted != AnchorWanted::Plane;
  const bool planes = wanted != AnchorWanted::Frame;
  if (!v.is_string() && !(frames && v.is_object()))
    return;
  std::string accepted;
  const auto list = [&](const Feature& f) {
    accepted += (accepted.empty() ? "" : ", ") + std::to_string(f.GetId()) +
                " '" + datumframe::DisplayName(doc, f.GetId()) + "'";
  };
  if (frames)
    for (const Feature* f : datumframe::Frames(doc))
      list(*f);
  if (planes)
    for (const auto& f : doc.GetFeatures())
      if (!f->IsSuppressed() &&
          dynamic_cast<const DatumPlaneFeature*>(f.get()) != nullptr)
        list(*f);
  const char* kind = wanted == AnchorWanted::Frame   ? "Frame"
                     : wanted == AnchorWanted::Plane ? "DatumPlane"
                                                     : "Frame or DatumPlane";
  const Feature* found = nullptr;
  try {
    std::string listing;
    found = datumframe::Find(doc, v, listing, /*published=*/frames);
  } catch (const std::exception& e) {
    throw std::runtime_error(what + ": " + e.what() +
                             ". The document is unchanged");
  }
  const bool ok =
      found != nullptr &&
      ((frames && dynamic_cast<const FrameFeature*>(found) != nullptr) ||
       (planes && dynamic_cast<const DatumPlaneFeature*>(found) != nullptr));
  if (!ok)
    throw std::runtime_error(
        what + " " + v.dump() + " is no " + kind + " of this part; it takes " +
        (accepted.empty() ? std::string("none: the part has none") : accepted) +
        ". The document is unchanged");
  v = found->GetId();
}

// Every key of a feature spec that takes a Frame or a datum plane by id.
void ResolveAnchorNames(const Document& doc, json& fj) {
  if (!fj.is_object())
    return;
  const std::string type = fj.value("type", std::string{});
  const auto at = [&](json& obj, const char* key, AnchorWanted wanted) {
    if (obj.is_object() && obj.contains(key))
      ResolveAnchorName(doc, obj[key], wanted,
                        type + " refused: " + std::string(key));
  };
  if (type == "Frame")
    at(fj, "parent_id", AnchorWanted::Frame);
  else if (type == "CamProfile")
    at(fj, "frame", AnchorWanted::Frame);
  else if (type == "Sketch")
    at(fj, "plane_ref", AnchorWanted::FrameOrPlane);
  else if (type == "DatumPlane" || type == "Pattern")
    at(fj, "parent_id", AnchorWanted::Plane);
  else if (type == "Split")
    at(fj, "datum_id", AnchorWanted::Plane);
  else if (type == "ReplaceFace" && fj.contains("target"))
    at(fj["target"], "datum_id", AnchorWanted::Plane);
}

// The refusal's diagnostic for a size that does not build
// (docs/scripting/rpc.md#structured-errors): code does_not_fit, the field's
// path, and `expected` {max_mm}, {max_deg}, {min_mm} or {min_deg} by the
// hint's unit and side, null where nothing builds.
json DoesNotFitDiagnostic(const FitHint& fit) {
  const bool least = fit.side == "at_least", deg = fit.unit == "deg";
  const char* key =
      least ? (deg ? "min_deg" : "min_mm") : (deg ? "max_deg" : "max_mm");
  return {{"code", "does_not_fit"},
          {"path", "/params/feature/" + fit.param},
          {"param", fit.param},
          {"observed", fit.askedMm},
          {"expected", fit.fitsMm ? json{{key, *fit.fitsMm}} : json(nullptr)},
          {"fits", FitHintJson(fit)}};
}

// A sketch fillet's radius the corner is too small for: does_not_fit, as a
// feature's, at the op's own field.
json SketchFilletDiagnostic(double asked, double largest) {
  FitHint hint;
  hint.param = "radius";
  hint.askedMm = asked;
  hint.fitsMm = largest;
  hint.failsMm = asked;
  json out = DoesNotFitDiagnostic(hint);
  out["path"] = "/params/radius";
  return out;
}

// A direct edit, a Fillet, Chamfer or Shell, a HolePattern and a Hole on one,
// and a Draft are tried on a copy of the part before anything is committed
// (core/FeatureTrial.h, which the GUI's Draft tool shares): one whose own
// build fails is refused with its error, the document unchanged -- not the
// features, not the revision, inside a batch or out of one
// (docs/scripting/rpc.md#a-refused-call-changes-nothing). A size that does
// not fit is refused with the size that does, in a `diagnostic` of code
// does_not_fit (docs/scripting/rpc.md#structured-errors). An upstream edit
// that later breaks a stored one is a broken feature in that edit's regen.
// An edit that builds is not built again: the copy's evaluation goes into
// the document's regen cache, which the commit then hits. `at` is the index
// a modify replaces; absent, the edit is appended.
//
// True when the edit was tried and built; false when it was not tried.
bool RefuseFailingDirectEdit(Document& doc, const Feature& f,
                             std::optional<size_t> at) {
  trial::Outcome tried = trial::TryOnACopy(doc, f, at);
  switch (tried.kind) {
  case trial::Outcome::Kind::NotTried:
    return false;
  case trial::Outcome::Kind::Built:
    return true;
  case trial::Outcome::Kind::Heavy:
    // With none in the heavy store, a call that can park asks for the trial
    // off the frame (HeavyTrialNeeded) and comes back when it is stored; one
    // that cannot commits the edit, which builds off the frame and is
    // refused and rolled back then if its own build fails (BuildWait,
    // RemoteUiActions.cpp; docs/ui/long-operations.md#heavy-features).
    if (HeavyTrialScope::Allowed())
      throw HeavyTrialNeeded{std::move(tried.heavy)};
    return false;
  case trial::Outcome::Kind::Refused:
    break;
  }
  if (const auto& fit = tried.fit)
    throw remote::ContractError(tried.message, DoesNotFitDiagnostic(*fit));
  throw std::runtime_error(tried.message);
}

// `fit` beside `feature` on add_feature and modify_feature
// (docs/modeling/README.md#reducing-on-the-call): "exact" (the default)
// builds the size asked, "reduce" builds the size that fits when the asked
// one does not, stores it, and says so in `reduced`. Read and checked before
// anything changes.
bool ReduceRequested(const RpcParams& p, const Document& doc, const Feature& f,
                     const char* method) {
  if (!p.contains("fit"))
    return false;
  const json& v = p.at("fit");
  if (!v.is_string() || (v != "exact" && v != "reduce")) {
    remote::ContractError e(method, "invalid_argument", "/params/fit",
                            json{{"enum", {"exact", "reduce"}}}, v,
                            std::string(method) +
                                ": 'fit' must be one of: exact, reduce; got " +
                                v.dump());
    e.diagnostic["accepted"] = {"exact", "reduce"};
    throw e;
  }
  // Every feature with a field a size search answers (Feature::FitField),
  // named from the one list (fit::FitFeatureTypes).
  const std::vector<std::string> params = f.FitParams();
  if (params.empty()) {
    std::string names;
    const std::vector<std::string>& types = fit::FitFeatureTypes();
    for (size_t k = 0; k < types.size(); k++)
      names += (k == 0 ? "" : k + 1 == types.size() ? " or " : ", ") + types[k];
    throw remote::ContractError(
        method, "invalid_argument", "/params/fit",
        json{{"feature_types", types}}, f.TypeName(),
        std::string(method) + ": 'fit' applies to a " + names +
            ", whose size can be changed to one that builds; this " +
            f.TypeName() + " has none. Send it without 'fit'");
  }
  if (v != "reduce")
    return false;
  for (const std::string& field : params) {
    const ExprValue* size = const_cast<Feature&>(f).FitField(field);
    if (size != nullptr && size->Bound())
      throw std::runtime_error(
          std::string(method) +
          ": fit \"reduce\" stores the size that builds, "
          "and this " +
          f.TypeName() + "'s " + field + " is the expression '" + size->expr +
          "', which a number would overwrite; send a number, or change the "
          "variable");
  }
  if (doc.InBulkEdit())
    throw std::runtime_error(std::string(method) +
                             ": fit \"reduce\" is refused inside a batch, "
                             "whose regeneration is deferred: there is no "
                             "built body to find the size that fits on. "
                             "Send it outside the batch");
  return true;
}

// The edit tried on a copy (RefuseFailingDirectEdit) at the size asked, and,
// when that is refused as does_not_fit with a size that fits, at that size:
// `f`'s field then holds it, and the answer is `reduced`, {param, asked_mm,
// built_mm, basis}; empty when the asked size built. Refused as the edit
// would be when nothing fits, and when the part cannot be tried now.
std::optional<FitReduced> ReduceToFit(Document& doc, Feature& f,
                                      std::optional<size_t> at) {
  // The field the refusal's hint names, and its value as asked.
  std::string param, unit = "mm";
  double asked = 0.0;
  std::string basis;
  // The size that fits was built by the search that named it, so it builds
  // again; a second round is for a bound's size the search went under.
  for (int round = 0;; round++) {
    try {
      if (!RefuseFailingDirectEdit(doc, f, at))
        throw std::runtime_error(
            f.TypeName() + ": fit \"reduce\" needs the part built, to try "
                           "the size on; it is building. Send it again when "
                           "it has built. The document is unchanged");
      break;
    } catch (const remote::ContractError& e) {
      const json& d = e.diagnostic;
      if (round >= 2 || d.value("code", "") != "does_not_fit" ||
          !d.contains("fits"))
        throw;
      const json& fits = d["fits"];
      const bool deg = fits.contains("fits_deg");
      const char* key = deg ? "fits_deg" : "fits_mm";
      ExprValue* size = f.FitField(fits.value("param", ""));
      if (size == nullptr || !fits.contains(key) || !fits[key].is_number())
        throw;
      if (param.empty()) {
        param = fits.value("param", "");
        unit = deg ? "deg" : "mm";
        asked = size->value;
      }
      *size = fits[key].get<double>();
      basis = fits.value("basis", "built");
    }
  }
  if (param.empty())
    return std::nullopt;
  const double built = f.FitField(param)->value;
  if (built == asked)
    return std::nullopt;
  FitReduced r;
  r.param = param;
  r.basis = basis;
  if (unit == "deg") {
    r.asked_deg = asked;
    r.built_deg = built;
  } else {
    r.asked_mm = asked;
    r.built_mm = built;
  }
  return r;
}

// What a spline's cut dropped (SketchFeature::CutReport::dropped), for a
// script: the ids it can match -- the spline, the constraint's index before
// the cut, the 0-based poles -- and the sentence a person reads, in mm
// (sketch::DescribeCutDrop).
std::vector<CutDropRow>
CutDropsOf(const std::vector<SketchFeature::CutDrop>& drops) {
  using Where = SketchFeature::CutDrop::Where;
  std::vector<CutDropRow> out;
  for (const SketchFeature::CutDrop& d : drops) {
    CutDropRow& j = out.emplace_back();
    j.spline = d.spline;
    j.text = sketch::DescribeCutDrop(d, units::System{});
    if (d.constraint >= 0) {
      j.constraint = d.constraint;
      j.kind = sketch::ConstraintWord(d.kind);
      j.where = d.where == Where::Poles        ? "poles"
                : d.where == Where::RemovedEnd ? "removed_end"
                                               : "removed_part";
    } else {
      j.expression = d.field;
    }
    if (!d.poles.empty())
      j.poles = d.poles;
  }
  return out;
}

// Sketch entity ids, as an answer holds them.
std::vector<uint64_t> IdsOf(const std::vector<uint32_t>& ids) {
  return {ids.begin(), ids.end()};
}

// add_constraint's `measured`: what a driven spec measures, null for one
// that does not measure; add_constraints' one per spec, null for one that
// is not driven.
json NumberOrNull(const std::optional<double>& v) {
  return v ? json(*v) : json(nullptr);
}
template <class F> json MeasuredList(size_t n, const F& measured) {
  json list = json::array();
  for (size_t i = 0; i < n; i++)
    list.push_back(NumberOrNull(measured(i)));
  return list;
}

} // namespace

// An import's up axis as interchange::ToJson writes it.
ImportUpAxisRow UpAxisOf(const interchange::UpDecision& d) {
  return ImportUpAxisRow{interchange::ToString(d.requested),
                         interchange::ToString(d.applied), d.turnDeg, d.because,
                         d.system};
}

// An import's placement as importalign::PlacementJson writes it.
ImportPlacementRow PlacementOf(const importplace::Placement& p) {
  return ImportPlacementRow{Xyz(p.translateMm), Xyz(p.rotateDeg)};
}

// interchange::RecognitionJson's answer, read into its struct. Strict: a
// key the struct does not hold is drift from that builder, and throws.
ImportRecognitionRow RecognitionRowOf(const json& j) {
  return ReadBackStrict<ImportRecognitionRow>(j, "recognition");
}
std::optional<ImportRecognitionRow> RecognitionOf(const ImportFeature& imp) {
  const json j = interchange::RecognitionJson(imp, true);
  if (j.is_null())
    return std::nullopt;
  return RecognitionRowOf(j);
}

namespace {

// A feature type's report, read back strictly as its struct.
template <class F, class R>
std::optional<remote::FeatureReport> ReadReport(const Feature& f) {
  const auto* typed = dynamic_cast<const F*>(&f);
  if (typed == nullptr)
    return std::nullopt;
  const json rep = typed->ReportJson();
  if (rep.is_null())
    return std::nullopt;
  return remote::ReadBackStrict<R>(rep, std::string("the ") + f.TypeName() +
                                            " report");
}

struct ReportingType {
  std::string_view type;
  std::optional<remote::FeatureReport> (*read)(const Feature&);
};
// Every feature type with a ReportJson, and the struct it reads as.
constexpr ReportingType kReportingTypes[] = {
    {"Worm", &ReadReport<WormFeature, WormReport>},
    {"WormWheel", &ReadReport<WormWheelFeature, WormWheelReport>},
    {"CamProfile", &ReadReport<CamProfileFeature, CamProfileReport>},
    {"Cradle", &ReadReport<CradleFeature, CradleReport>},
    {"Boolean", &ReadReport<BooleanFeature, BooleanMeshReport>},
    {"ConvexHull", &ReadReport<ConvexHullFeature, ConvexHullReport>},
    {"SnapHook", &ReadReport<SnapHookFeature, SnapHookReport>},
    {"SweptVolume", &ReadReport<SweptVolumeFeature, SweptVolumeReport>},
};

// A face or an edge named by a handle read BEFORE a later feature modified
// it -- an SDK Body's faces read, then a fillet on the face's rim -- no
// longer resolves on the bodies a feature appended now sees: the history
// appended `;M<tag>` to its name (docs/modeling/toponaming.md). The naming
// scheme names its successor: the ONE element whose name is the old one
// plus whole, unsplit `;M<tag>` steps (topo::DescentOf, Modified) -- the same
// face, modified, which a fastener's seat already follows. Every
// {feature_id, element} in the request `fj` that resolves nowhere but has
// exactly that one successor is rewritten to it, and returned as {feature_id,
// from, to} for the answer to say. One that was split, or that two elements
// claim, is refused naming them: there is no one element it means. Nothing
// is checked in a batch or while a heavy feature builds (the bodies are not
// the ones the feature will see), nor for an insert before the tip, nor for
// a Derived feature, whose references name another part's bodies.
std::vector<FollowedName> FollowModifiedNames(const Document& doc, json& fj) {
  std::vector<FollowedName> followed;
  if (!fj.is_object() || fj.value("type", std::string{}) == "Derived" ||
      doc.InBulkEdit() || doc.HasUnbuilt() ||
      (doc.Rollback() >= 0 &&
       static_cast<size_t>(doc.Rollback()) < doc.FeatureCount()))
    return followed;
  const std::vector<Body>& bodies = doc.GetBodies();
  const std::function<void(json&)> walk = [&](json& j) {
    if (j.is_array()) {
      for (json& x : j)
        walk(x);
      return;
    }
    if (!j.is_object())
      return;
    if ((j.size() == 2 || (j.size() == 3 && j.contains("pieces"))) &&
        j.contains("feature_id") && j.contains("element") &&
        j.at("feature_id").is_number_unsigned() &&
        j.at("element").is_string()) {
      const uint64_t fid = j.at("feature_id").get<uint64_t>();
      const std::string name = j.at("element").get<std::string>();
      std::vector<std::string> descendants;
      bool modified = false, owned = false;
      const ElementMap* map = nullptr;
      topo::ElementKind kind = topo::ElementKind::Face;
      for (const Body& b : bodies) {
        if (b.createdBy != fid)
          continue;
        owned = true;
        if (b.elementMap.Resolve(name) || b.elementMap.ResolveEdge(name))
          return; // it names something here: nothing to follow
        for (const auto* names : {&b.elementMap.names, &b.elementMap.edgeNames})
          for (const auto& [idx, later] : *names) {
            (void)idx;
            // Only what the element itself became: an edge named after a
            // face (`<face>;U2`) descends from its name too, but is not it.
            const topo::Descent d = topo::DescentOf(name, later);
            if (d != topo::Descent::Modified && d != topo::Descent::Split)
              continue;
            descendants.push_back(later);
            modified = d == topo::Descent::Modified;
            map = &b.elementMap;
            kind = names == &b.elementMap.names ? topo::ElementKind::Face
                                                : topo::ElementKind::Edge;
          }
      }
      if (!owned || descendants.empty())
        return; // the feature's own error says what is missing
      if (descendants.size() == 1 && modified) {
        followed.push_back(FollowedName{fid, name, descendants[0]});
        j["element"] = descendants[0];
        return;
      }
      std::string list;
      for (size_t i = 0; i < descendants.size(); i++)
        list += (i == 0                        ? "'"
                 : i + 1 == descendants.size() ? " and '"
                                               : ", '") +
                descendants[i] + "'";
      throw std::runtime_error(
          topo::UnresolvedReason(*map, name, kind, "element") +
          " (a later feature made it " + list +
          "): no one element is the one it named; pick the one you meant. "
          "The document is unchanged");
    }
    for (auto& [key, value] : j.items()) {
      (void)key;
      walk(value);
    }
  };
  walk(fj);
  return followed;
}

// What a feature says about the bodies it would act on (Feature::WhyRefusedOn):
// an element on no body or on two, a blend edge with nothing to round, a
// shell wall the body cannot take, a pattern of a feature that made no body.
// Refused here with the document unchanged, where it used to be committed as
// a feature that could only fail. `at` is the index a modify replaces; the
// input is then the cached bodies before it (unknown: not checked), and for
// an add the tip, unless the rollback bar stops short of it.
void RefuseOnInput(const Document& doc, const Feature& f,
                   std::optional<size_t> at) {
  // Inside a batch the regeneration is deferred, and the bodies are the
  // batch's start: the feature's own Execute runs the same checks, and a
  // feature they fail is reported in the batch's `regen`, as any other.
  if (doc.InBulkEdit())
    return;
  // While a heavy feature builds the bodies are those before it, not the
  // input of anything after it: the feature's own Execute checks.
  if (doc.HasUnbuilt())
    return;
  static const std::vector<Body> kNone;
  const std::vector<Body>* input = nullptr;
  if (!at) {
    if (doc.Rollback() < 0 ||
        static_cast<size_t>(doc.Rollback()) >= doc.FeatureCount())
      input = &doc.GetBodies();
  } else if (*at == 0) {
    input = &kNone;
  } else {
    input = doc.CachedBodiesAfter(*at - 1);
  }
  if (input == nullptr)
    return;
  if (const std::string why = f.WhyRefusedOn(*input, doc); !why.empty())
    throw std::runtime_error(f.TypeName() + " refused: " + why +
                             ". The document is unchanged");
}

// The field of a feature type whose picks' counts it checks
// (docs/modeling/toponaming.md#pick-counts), by the spec's key.
struct PickedField {
  const char* key;
  topo::ElementKind kind;
  const char* what;
  const char* verb;
  bool single; // one ref, not a list (a Thread's face)
};
std::optional<PickedField> PickedFieldOf(const std::string& type) {
  using K = topo::ElementKind;
  static const std::map<std::string, PickedField, std::less<>> kFields = {
      {"Fillet", {"edges", K::Edge, "edge", "blend", false}},
      {"Chamfer", {"edges", K::Edge, "edge", "chamfer", false}},
      {"EdgeFlange", {"edges", K::Edge, "edge", "flange", false}},
      {"Hem", {"edges", K::Edge, "edge", "hem", false}},
      {"Draft", {"faces", K::Face, "drafted face", "draft", false}},
      {"Shell", {"open_faces", K::Face, "open face", "open", false}},
      {"Thread", {"face", K::Face, "threaded face", "thread", true}},
      {"DeleteFace", {"faces", K::Face, "face to delete", "delete", false}},
      {"MoveFace", {"faces", K::Face, "face to move", "move", false}},
      {"OffsetFace", {"faces", K::Face, "face to offset", "offset", false}},
  };
  const auto it = kFields.find(type);
  if (it == kFields.end())
    return std::nullopt;
  return it->second;
}

// What the app records of a pick sent over the RPC: never the caller's
// word. A ref sent without `pieces` takes the count it has on the input the
// feature sees, written into the spec; one sent WITH it -- a spec read from
// get_state before an upstream change and sent back -- is refused when the
// count it says is not what the pick covers now, and so are two refs on one
// element, in the regeneration's own sentence. Returns the positions of the
// refs sent without `pieces`. Where the input is not known here (a batch, a
// feature building off the frame, an insert past the rollback bar) nothing
// is checked: the feature's regeneration records and checks.
std::vector<size_t> CheckPickCounts(const Document& doc, json& spec,
                                    std::optional<size_t> at) {
  if (!spec.is_object())
    return {};
  const std::string type = spec.value("type", std::string{});
  const std::optional<PickedField> field = PickedFieldOf(type);
  if (!field || !spec.contains(field->key))
    return {};
  json& value = spec.at(field->key);
  std::vector<json*> items;
  if (field->single && value.is_object())
    items.push_back(&value);
  else if (!field->single && value.is_array())
    for (json& item : value)
      items.push_back(&item);
  std::vector<size_t> absent;
  std::vector<ElementRef> refs;
  for (size_t i = 0; i < items.size(); i++) {
    const json& item = *items[i];
    // Anything else is the parser's to refuse.
    if (!item.is_object() || !item.contains("feature_id") ||
        !item.contains("element") || !readctx::IsWhole(item.at("feature_id")) ||
        !item.at("element").is_string())
      return {};
    ElementRef ref{item.at("feature_id").get<uint64_t>(),
                   item.at("element").get<std::string>()};
    if (item.contains("pieces")) {
      if (!item.at("pieces").is_number_integer() ||
          item.at("pieces").get<int64_t>() < 1)
        return {};
      ref.pieces = item.at("pieces").get<uint32_t>();
    } else {
      absent.push_back(i);
    }
    refs.push_back(std::move(ref));
  }
  if (refs.empty() || doc.InBulkEdit() || doc.HasUnbuilt())
    return absent;
  static const std::vector<Body> kNone;
  const std::vector<Body>* input = nullptr;
  if (!at) {
    if (doc.Rollback() < 0 ||
        static_cast<size_t>(doc.Rollback()) >= doc.FeatureCount())
      input = &doc.GetBodies();
  } else if (*at == 0) {
    input = &kNone;
  } else {
    input = doc.CachedBodiesAfter(*at - 1);
  }
  if (input == nullptr)
    return absent;
  const Body* body = topo::FindOwningBodyOfAll(*input, refs, field->kind,
                                               field->what, nullptr);
  if (body == nullptr)
    return absent; // the feature's own refusal or error says why
  topo::PickCheck check;
  check.what = field->what;
  check.verb = field->verb;
  check.field = field->key;
  const auto label = [&doc](uint64_t id) -> std::string {
    if (const Feature* f = doc.FindFeatureById(id))
      return f->GetName() + " (" + std::to_string(id) + ")";
    return "feature " + std::to_string(id);
  };
  if (const std::string why = topo::PickCountChanged(
          *body, refs, field->kind, check,
          topo::SketchSplitsOf(doc.GetFeatures()), label, nullptr);
      !why.empty())
    throw std::runtime_error(type + " refused: " + why +
                             ". The document is unchanged");
  for (const size_t i : absent)
    if (refs[i].pieces > 1)
      (*items[i])["pieces"] = refs[i].pieces;
  return absent;
}

// The refs at `positions` of the feature's checked field, made unrecorded.
void UncountPicks(Feature& f, const std::vector<size_t>& positions) {
  const PickedRefs refs = PickedRefsOf(f);
  if (refs.single != nullptr && !positions.empty())
    refs.single->pieces = 0;
  if (refs.list != nullptr)
    for (const size_t i : positions)
      if (i < refs.list->size())
        (*refs.list)[i].pieces = 0;
}

// An element field given as ONE query (remote/ElementQuery.h) in place of
// its list -- a Fillet's `edges`, a Shell's `open_faces`, a Draft's `faces`
// -- replaced by the names it matches on the feature's input, before the
// spec is parsed: the stored feature holds names, and so do get_state and
// the file (docs/modeling/README.md#selecting-by-query). `replacing` is
// the index modify_feature replaces, whose input is the bodies before it.
std::optional<ElementsResolved>
ResolveQueryField(ui::AppState& state, Document& doc, json& spec,
                  std::optional<size_t> replacing) {
  if (!HoldsElementQuery(spec))
    return std::nullopt;
  const std::string type = spec.at("type").get<std::string>();
  if (doc.HasUnbuilt())
    throw std::runtime_error(
        type + ": a query reads the bodies, and a feature is still building "
               "off the frame -- call again when its job has landed. The "
               "document is unchanged");
  static const std::vector<Body> kNone;
  const std::vector<Body>* input = nullptr;
  if (!replacing)
    input = &doc.GetBodies();
  else if (*replacing == 0)
    input = &kNone;
  else
    input = doc.CachedBodiesAfter(*replacing - 1);
  if (input == nullptr)
    throw std::runtime_error(
        type + ": a query reads the bodies before the feature, and they are "
               "not built (the feature lies past the rollback bar, or after "
               "one that failed) -- name the elements instead. The document "
               "is unchanged");
  ElementsResolved out;
  out.field = ElementQueryField(type);
  for (const ElementRef& r : ResolveElementQuery(state, doc, *input, spec))
    out.elements.push_back({r.featureId, r.name});
  out.count = out.elements.size();
  return out;
}

// V2 strict inputs: the feature dialect used to IGNORE unknown fields — a
// Box with mode:"add" was accepted and the mode silently dropped (the dock
// dogfooding round's silent-failure class). Rather than maintain a per-type
// schema table, round-trip the built feature: any top-level request key that
// neither serializes back nor sits in the small allowlist cannot have been
// consumed, so reject it with the accepted vocabulary. File loading stays
// tolerant — only the RPC path is strict.
void RejectUnknownFeatureFields(const json& request, const Feature& built) {
  if (!request.is_object())
    return;
  json out;
  try {
    out = DocumentIO::FeatureToJson(built);
  } catch (...) {
    return; // unserializable type: cannot validate, stay permissive
  }
  // "type" is the FromJson dispatch key; the rest are the get_state envelope
  // (index/error state stamped AROUND the dialect), so a read-modify-write of
  // a get_state feature entry — a legitimate agent pattern — stays valid.
  // A template instance's row adds what get_state says about it
  // (template_changed, expanded).
  std::set<std::string> allow = {"type"};
  for (const char* k : DocumentIO::kFeatureEnvelopeKeys)
    allow.insert(k);
  // The round trip alone is not enough: a key whose value is EMPTY
  // serializes back to nothing, so `"external": []` on a sketch (a filter
  // that found no edges — the SO-101 gripper's) was refused as an unknown
  // field naming a vocabulary that did not include it. The type's own typed
  // contract settles those: its keys, which the dispatcher has already held
  // the request to (docs/scripting/rpc.md#typed-feature-specs). This is the
  // check behind it, for a spec that reaches here by another way.
  std::set<std::string> dialect;
  for (const DocumentIO::FeatureTypeInfo& info : DocumentIO::FeatureTypes()) {
    if (built.TypeName() != info.type)
      continue;
    for (const std::string& k : remote::contract::ParamNames(info.contract))
      dialect.insert(k);
    break;
  }
  for (auto it = request.begin(); it != request.end(); ++it) {
    if (out.contains(it.key()) || allow.count(it.key()) != 0)
      continue;
    // Documented for this type, and it did not serialize back: an empty
    // value, or the DEFAULT, which the dialect omits so older files re-save
    // byte-identically (`keep_origin: false`, an Import's `units: "mm"`).
    // Either way it was consumed; refusing it named a vocabulary that did not
    // include it. An UNdocumented key — a typo, a field of another type — is
    // still refused below.
    if (dialect.count(it.key()) != 0)
      continue;
    // What this feature serialized is what it is SURE of; the type's own
    // row lists the rest, including every field left at its default (a Hem's
    // `kind`, `gap` and `outside` are all accepted, and none of them shows
    // up here). Naming only these as "accepted" sent a caller to delete a
    // field that works — and printed `type` twice, once as the prefix and
    // once out of the round trip.
    std::string accepted = "type";
    for (auto o = out.begin(); o != out.end(); ++o)
      if (o.key() != "type")
        accepted += ", " + o.key();
    throw std::runtime_error(
        "unknown field '" + it.key() + "' for " + built.TypeName() +
        ". This one serialized: " + accepted + " — the rest of what " +
        built.TypeName() +
        " accepts is in its row of describe {method: \"add_feature\"}.");
  }
}

// A Box, Cylinder or Sphere is a one-call convenience that stores what a
// person would have drawn: a dimensioned Sketch on what it names in `on`,
// and an Extrude (or a Revolve) of it, as ONE undo step
// (docs/modeling/README.md#primitives). The stored primitive types are not
// reachable here: an old document may hold one, nothing new makes one.
FeatureAdded AddPrimitive(ui::AppState& state, Document& doc, const json& fj) {
  const primitive::Spec spec = primitive::SpecFromJson(fj);
  const json preDigest = BodyDigestJson(doc);
  const primitive::Added added = primitive::Add(doc, *state.commands, spec);
  size_t index = 0;
  doc.FindFeatureById(added.solidId, &index);
  FeatureAdded out;
  out.index = index;
  out.id = added.solidId;
  out.ids = std::vector<uint64_t>{added.solidId, added.sketchId};
  SetRegen(out, doc, preDigest);
  return out;
}

// modify_feature cannot turn anything into a stored primitive either.
void RefusePrimitiveSpec(const json& fj) {
  if (!fj.is_object())
    return;
  const auto kind = primitive::KindFromName(fj.value("type", std::string{}));
  if (!kind)
    return;
  throw std::runtime_error(
      std::string(primitive::KindName(*kind)) +
      " is not a stored feature: add_feature {type: \"" +
      primitive::KindName(*kind) +
      "\", on, ...} stores a Sketch and an Extrude (a Sphere, a Revolve). "
      "Change one through what it stored: a dimension's value in its Sketch "
      "(modify_feature on the sketch; it re-solves), a variable when the "
      "size was given as an expression (set_variable), or the height "
      "(modify_feature on the Extrude's distance)");
}

// Error-audit round: "no such feature/sketch" names the candidates that DO
// exist, id + name, so the correction is one edit away.
std::string FeatureCandidates(Document& doc, bool sketchesOnly) {
  std::vector<std::string> known;
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    Feature* f = doc.GetFeature(i);
    if (sketchesOnly && dynamic_cast<SketchFeature*>(f) == nullptr)
      continue;
    known.push_back(std::to_string(f->GetId()) + " (" + f->GetName() + ")");
  }
  return KnownList(known);
}
} // namespace

std::span<const std::string_view> ReportingFeatureTypes() {
  static const auto types = [] {
    std::array<std::string_view, std::size(kReportingTypes)> out{};
    for (size_t i = 0; i < out.size(); ++i)
      out[i] = kReportingTypes[i].type;
    return out;
  }();
  return types;
}

std::optional<FeatureReport> FeatureReportOf(const Feature& f) {
  for (const ReportingType& r : kReportingTypes)
    if (r.type == f.TypeName())
      return r.read(f);
  return std::nullopt;
}

json readback::FeatureReport(const Feature& f) {
  const auto rep = FeatureReportOf(f);
  return rep ? result::Encode(*rep) : json(nullptr);
}

json readback::ImportRecognition(const json& recognition) {
  return Answer(RecognitionRowOf(recognition));
}

namespace {
using AlignFit = decltype(AlignImportAnswer::fit);

// align_import's `fit`: importalign's report read back strictly as its
// mode's struct, so a key the fit writes that the struct lacks throws.
AlignFit AlignFitOf(importalign::Mode mode, const json& report) {
  const char* where = "align_import fit";
  switch (mode) {
  case importalign::Mode::Floor:
    return ReadBackStrict<AlignFitFloor>(report, where);
  case importalign::Mode::ThreePoints:
    return ReadBackStrict<AlignFitThreePoints>(report, where);
  case importalign::Mode::Principal:
    return ReadBackStrict<AlignFitPrincipal>(report, where);
  case importalign::Mode::Scale:
    return ReadBackStrict<AlignFitScale>(report, where);
  case importalign::Mode::BestFit:
    return ReadBackStrict<AlignFitBestFit>(report, where);
  }
  throw std::logic_error("align_import fit: a mode with no struct");
}
} // namespace

json readback::AlignFit(const std::string& mode, const json& report) {
  const auto m = importalign::ModeFromString(mode);
  if (!m)
    throw std::logic_error("align_import fit: no mode '" + mode + "'");
  return result::Encode(AlignFitOf(*m, report));
}

// Modeling / feature-tree RPCs (select_feature..list_variables) carved out of
// RemoteServer::HandleSemantic. All act on the active part document.
// Sketch constraint kinds accepted by add_constraint(s), also served by the
// describe endpoint. Keep in lockstep with sketch::ConstraintKind.
static const std::map<std::string, sketch::ConstraintKind>&
ConstraintKindTable() {
  static const std::map<std::string, sketch::ConstraintKind> kinds = {
      {"coincident", sketch::ConstraintKind::Coincident},
      {"horizontal", sketch::ConstraintKind::Horizontal},
      {"vertical", sketch::ConstraintKind::Vertical},
      {"parallel", sketch::ConstraintKind::Parallel},
      {"perpendicular", sketch::ConstraintKind::Perpendicular},
      {"equal", sketch::ConstraintKind::Equal},
      {"distance", sketch::ConstraintKind::Distance},
      {"radius", sketch::ConstraintKind::Radius},
      {"angle", sketch::ConstraintKind::Angle},
      {"tangent", sketch::ConstraintKind::Tangent},
      {"point_on_line", sketch::ConstraintKind::PointOnLine},
      {"symmetric", sketch::ConstraintKind::Symmetric},
      {"midpoint", sketch::ConstraintKind::Midpoint},
      {"fixed", sketch::ConstraintKind::Fixed},
      {"concentric", sketch::ConstraintKind::Concentric},
      {"collinear", sketch::ConstraintKind::Collinear},
      {"distance_x", sketch::ConstraintKind::DistanceX},
      {"distance_y", sketch::ConstraintKind::DistanceY},
      {"diameter", sketch::ConstraintKind::Diameter},
      {"distance_pl", sketch::ConstraintKind::DistancePL},
      {"curvature", sketch::ConstraintKind::Curvature},
      {"arc_length", sketch::ConstraintKind::ArcLength},
      {"smooth", sketch::ConstraintKind::SplineJoint}};
  return kinds;
}

std::vector<std::string> ConstraintKindNames() {
  std::vector<std::string> names;
  for (const auto& [name, kind] : ConstraintKindTable())
    names.push_back(name);
  return names;
}

std::vector<std::pair<std::string, std::string>> ConstraintValueUnits() {
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& [name, kind] : ConstraintKindTable()) {
    if (!sketch::IsDimension(kind))
      continue;
    out.emplace_back(name, kind == sketch::ConstraintKind::Angle
                               ? "radians (or value_deg for degrees; `expr` "
                                 "is in DEGREES)"
                               : "mm");
  }
  return out;
}

// describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc ModelingMethods[] = {
    {"select_feature",
     "Select a feature by index or feature_id (-1/0 clears); "
     "drives the same selection the tree uses.",
     "feature_id?:int, index?:int", remote::NeedsPart, remote::Returns<Done>()},
    {"accept_pending",
     "Commit the pending (preview) feature, like clicking the checkmark.", "",
     remote::NeedsPart, remote::Returns<ProjectEdit>()},
    {"cancel_pending", "Discard the pending (preview) feature.", "",
     remote::NeedsPart, remote::Returns<Done>()},
    {"add_feature",
     "Append a feature (`describe` lists its JSON dialect in "
     "feature_types[], and the fields every type accepts — including "
     "`material`, whose slug is refused if unrecognised: describe's "
     "material_slugs) and regenerate; returns {index, id, "
     "entity_ids?, regen}. A part holds at most 50 000 features: one past "
     "that is refused (docs/versioning/README.md#what-a-load-refuses). A Box, "
     "Cylinder or Sphere names what it is `on` "
     "(a planar face, a DatumPlane, a Sketch, a Frame, or Top/Front/Right) "
     "and is stored as a dimensioned Sketch plus an Extrude (a Sphere, a "
     "Revolve), one undo step; it also returns `ids`, the solid's first "
     "(docs/modeling/README.md#primitives); a Cylinder at a world point "
     "along any axis stands on an explicit Frame placed there {type: Frame, "
     "kind: explicit, origin, z_axis}. A Thread on a PRINTED part "
     "(set_print_process) "
     "also returns `print`: what the print wants it modelled at (its "
     "`pitch` and diameters in mm), since the "
     "basic profile it cuts prints tight (docs/tolerances/README.md). A "
     "DeleteFace, OffsetFace, MoveFace or ReplaceFace that would not build "
     "is refused with its error, the document unchanged "
     "(docs/modeling/README.md#direct-edit). So is a Fillet, Chamfer, "
     "Shell, Draft, OffsetFace, tapered Extrude or Rib whose size does not "
     "build, with the size that does: a `diagnostic` {code: does_not_fit, "
     "param: radius | thickness | angle_deg | distance_mm | taper_deg, "
     "observed, expected: {max_mm} | {max_deg} | {min_mm} | {min_deg}, "
     "fits: {param, asked_mm, fits_mm, fails_mm (or asked_deg, fits_deg, "
     "fails_deg for an angle), side: at_most | at_least, basis: built | "
     "bound, element?}} (docs/modeling/README.md#the-size-that-fits); an "
     "EdgeFlange's radius or length and a Jog's height under their rules' "
     "least are broken features whose regen.failed[].fits names it. `fit` "
     "\"reduce\" (default \"exact\") on a Fillet, Chamfer, Shell, Draft, "
     "OffsetFace, Extrude, Rib, EdgeFlange or Jog builds the size "
     "that builds instead and STORES it, answering `reduced` {param, "
     "asked_mm, built_mm (or asked_deg, built_deg), basis} beside `regen`, "
     "and nothing when the size asked built; "
     "refused for a size given as an expression, inside a batch, and where "
     "nothing fits (docs/modeling/README.md#reducing-on-the-call). So is a "
     "feature the bodies "
     "cannot take, naming what they would: an element on no body or on two, "
     "or named by the feature that made it rather than its body's "
     "created_by; a blend whose edges start no blend; a Draft face square "
     "to the pull; a Shell wall that breaks through an open face; a Pattern "
     "or Mirror of a feature that made no body "
     "(docs/modeling/README.md#refused-on-the-bodies). A Fillet's or "
     "Chamfer's `edges`, a Shell's `open_faces` and a Draft's `faces` take "
     "ONE query object in place of the list -- {made_by, circular: true, "
     "expected_count: 8}, query_geometry's keys, expected_count required -- "
     "resolved on the bodies to the stable names it matches, which are what "
     "is stored, and answered `resolved` {field, count, elements: "
     "[{feature_id, element}]}; another count, a match with no stable name "
     "or one on two bodies is refused naming what it found "
     "(docs/modeling/README.md#selecting-by-query). An element named "
     "before a later feature modified it (a handle read before a fillet "
     "on its rim) is followed to the ONE element it became, `followed` "
     "[{feature_id, from, to}] saying so; one a later feature split, or "
     "two claim, is refused naming them "
     "(docs/modeling/toponaming.md#following-a-modified-name). A picked "
     "element's count -- `pieces` on a Fillet's, Chamfer's, EdgeFlange's or "
     "Hem's edge, a Draft's, Shell's, DeleteFace's, MoveFace's or "
     "OffsetFace's face and a Thread's face: how many elements it was one "
     "of -- is recorded by the app from the bodies; one sent that is not "
     "what the pick covers now is refused, and so are two refs on one "
     "element (docs/modeling/toponaming.md#pick-counts). A Cradle "
     "returns "
     "`report` {clearance_mm, clearance_from, resolution_mm, deviation_mm, "
     "cells, estimate_s, triangles}, a SweptVolume {clearance_mm, "
     "resolution_mm, deviation_mm, bodies, poses, cells, estimate_s, "
     "triangles, volume_mm3} (docs/assemblies/README.md#swept-volumes), and "
     "a Boolean with a mesh operand "
     "{mesh, triangles, target_deflection_mm?, tool_deflection_mm?} "
     "(docs/modeling/README.md#cradle); a Worm or WormWheel its sizes in "
     "mm (pitch_diameter, tip_diameter, root_diameter, axial_pitch, length; "
     "a wheel's centre_distance, throat_diameter, tip_crest_diameter, "
     "face_width, worm_pitch_diameter) and self-locking "
     "(docs/modeling/worm-gears.md), and a CamProfile, ConvexHull or "
     "SnapHook what it built, each its type's own struct. A heavy feature (a "
     "DeleteFace of "
     "many faces, a Cradle) builds off the frame as a `feature` job and "
     "the call answers when it lands; cancelled (cancel_background_job "
     "{kind: \"feature\"}) the call is rolled back and refused "
     "(docs/ui/long-operations.md#heavy-features).",
     "feature:object, fit?:string, expect_revision?:revision",
     remote::NeedsPart | remote::Deferrable, remote::Returns<FeatureAdded>()},
    {"import_sketch",
     "Read a 2D drawing — a DXF (R12 to R2018, ASCII) or an SVG — into a "
     "sketch as ordinary, editable entities "
     "(docs/sketching/README.md#importing-dxf-and-svg): into `sketch_id`, "
     "else a new Sketch on `plane` (\"Top\" | \"Front\" | \"Right\" | "
     "{feature_id, element} a flat face | {feature_id} a datum plane; Top "
     "when absent), centred on the sketch origin unless `keep_origin`. "
     "`units` is the drawing's unit when the file declares none: a DXF "
     "takes mm (default), cm, m, in and refuses one that contradicts its "
     "$INSUNITS; an SVG takes mm, cm, m, in, px (default, 1/96 in), pt and "
     "refuses it when its root width/height fix the scale. `layers` keeps "
     "only those DXF layers, `construction_layers` brings those in as "
     "construction (a flat pattern's BEND_*); an unknown layer is refused, "
     "listing the file's. The file is read whole or refused whole, naming "
     "the entity (kind and handle, or the element id) — a rational spline, "
     "a polyline with width, an extrusion off +/-Z, mixed elevations, an "
     "SVG clip-path or mask — and nothing is created. Annotation (TEXT, "
     "DIMENSION, HATCH, ...; an SVG's text, image and hidden elements) is "
     "left out and counted in `not_imported`. One undo step. `open_ends` "
     "(sketch UV, mm) are endpoints joining nothing: why an outline will "
     "not extrude. A 3D file (STEP, IGES, STL, OBJ, BREP) is import_step's.",
     "path:string, sketch_id?:int>=0, plane?:any, units?:string, "
     "layers?:string[], construction_layers?:string[], keep_origin?:bool",
     remote::NeedsPart | remote::NotInBatch,
     remote::Returns<SketchImportAnswer>(), 1, "io"},
    {"split_for_printing",
     "Cut a body into pieces that fit a printer's bed, each piece its own "
     "part {bed_mm: [x, y, z], body?, part?, cuts?: [{axis: x|y|z, at_mm}], "
     "prefix?, dry_run?}. `bed_mm` is the build volume in MILLIMETRES; "
     "`cuts` are axis-aligned planes in the part's coordinates (at_mm, "
     "MILLIMETRES) -- without them the body is cut into the fewest equal "
     "slabs along its longest axis whose pieces all fit. A piece fits when "
     "its box fits the bed in one of the six axis-aligned orientations "
     "(`orientation` says which of its axes lies along the bed's x, y and "
     "z, z up). If one does not fit, NOTHING is created and the refusal "
     "names it and its size. Each piece is a new part '<prefix>_<n>' "
     "(default prefix '<part>_piece'): a Derived copy of the body, a box "
     "and an intersect, so it carries the body's material and, through the "
     "boolean, its face names, and follows the source when the Derived is "
     "updated. `body` names the body when the part has several; `part` "
     "(name or id) splits another part than the active one. `dry_run` "
     "answers the plan without making parts. A body that fits whole answers "
     "fits_whole and makes nothing "
     "(docs/topopt/README.md#split-for-printing).",
     "bed_mm:number[3], body?:string, cuts?:object[], dry_run?:bool, "
     "part?:int|string, prefix?:string",
     remote::NeedsPart | remote::NotInBatch,
     remote::Returns<PrintSplitAnswer>()},
    {"update_derived",
     "Retake a Derived feature's snapshot, or a hole-pattern copy's, from its "
     "source part (one undo step): {feature_id} or {index}, or {all: true} "
     "for every linked Derived and pattern copy of the active part, as ONE "
     "undo step. Refuses a source that "
     "is not in the project, a broken link, or a cycle. Returns {updated: "
     "[ids taken], skipped?: [\"<name>: <why>\"], regen, digest}. A copy "
     "that follows its source (`follow`, the default) is retaken at the "
     "gates anyway -- an RPC that reads geometry answers `links_updated` "
     "-- so this is for one with follow off (docs/modeling/derived.md).",
     "all?:bool, feature_id?:int, index?:int", remote::NeedsPart,
     remote::Returns<DerivedUpdated>()},
    {"set_derived_follow",
     "Turn a Derived feature's, or a hole-pattern copy's, `follow` on or off "
     "(one undo step): "
     "{feature_id, follow: bool}. A copy that follows is retaken at the "
     "gates (docs/modeling/derived.md#copies-that-keep-up); one that does "
     "not stays as taken until update_derived, and get_state reads it "
     "stale when behind. Returns {regen, digest}.",
     "feature_id:int, follow:bool", remote::NeedsPart | remote::Deferrable,
     remote::Returns<PartEdit>()},
    {"derive_occurrence",
     "In an in-context edit (edit_in_context): add a Derived copy of a "
     "neighbour occurrence's part, placed where the ghost is "
     "(OccMatrix(edited)^-1 * OccMatrix(neighbour)); {occurrence, name?, "
     "reference?: true, bodies?: [created_by ids], body_names?: [names]}. "
     "Returns {index, id, "
     "regen, digest}. Refused past a part's 50 000 features.",
     "bodies?:int[], body_names?:string[], name?:string, "
     "occurrence:int, reference?:bool",
     remote::NeedsPart, remote::Returns<FeaturePlaced>()},
    {"derive_pattern",
     "In an in-context edit (edit_in_context): add a COPY of a neighbour "
     "occurrence's hole pattern on a flat face of the part being edited, "
     "placed from where the neighbour stands: {occurrence, pattern (the "
     "neighbour part's HolePattern id), face {feature_id, element}, name?}. "
     "origin_mm and rotation_deg are read off the current placement and "
     "stored as numbers, facing opposed; after that the copy is the part's "
     "own and the assembly is never read again. Refused outside an "
     "in-context edit, on an occurrence that is not a neighbour, a pattern "
     "it has not, a mirrored neighbour, and a face that is not flat, not "
     "parallel to the pattern's anchor plane (naming the angle) or not "
     "within 0.1 mm of it (naming the gap). Returns {index, id, regen, "
     "digest} (docs/modeling/holes-and-threads.md#a-copy-from-another-part).",
     "face:object, name?:string, occurrence:int, pattern:int",
     remote::NeedsPart, remote::Returns<FeaturePlaced>()},
    {"modify_feature",
     "Change a feature to `feature` JSON; one undo step; returns {regen} "
     "(and `print` for a Thread on a printed part, as add_feature, its "
     "`pitch` in mm). "
     "Name it by `feature_id` (what every other call hands you) or by "
     "`index` (its position in the tree). REPLACES the whole spec rather "
     "than patching it, so `feature` must be complete and carry its `type`; "
     "read it out of get_state, change what you want and send it back. "
     "It keeps its IDENTITY: omit \"id\" INSIDE the feature and it keeps the "
     "one it has, so references to it (sketch_id, mates, drawing dimensions) "
     "keep resolving. Pass a different \"id\" there only to mean 'this is a "
     "different feature now', which deliberately dangles those references. "
     "Its name is kept the same way: omit \"name\" and it keeps the one "
     "it has; and so, for a spec of the same type, is what set_material, "
     "set_mass_override and set_appearance put on it (`material`, "
     "`mass_override`, `appearance`, `face_appearance`): omit one and it "
     "keeps it, name it to change it (set_material \"\" restores the "
     "default). "
     "A Sketch whose dimension values changed is re-solved from its "
     "current geometry; a value that cannot be met, or that would mirror a "
     "triangle of distances or turn an arc inside out, is refused naming "
     "the dimension, and the document is unchanged; a direct edit (DeleteFace, "
     "OffsetFace, MoveFace, ReplaceFace) that would not build is refused "
     "with its error, the document unchanged, a Fillet, Chamfer, Shell, "
     "Draft, OffsetFace, tapered Extrude or Rib whose size does not build "
     "is refused with the size that does "
     "(diagnostic code does_not_fit, as add_feature) -- or, with `fit` "
     "\"reduce\", stored at that size and answered `reduced`, as "
     "add_feature -- and so is a feature the "
     "bodies before it cannot take, as add_feature says "
     "(docs/modeling/README.md#refused-on-the-bodies). An element query in "
     "place of a Fillet's, Chamfer's, Shell's or Draft's list is resolved "
     "on the bodies BEFORE the feature, as add_feature does, and answered "
     "`resolved`. A picked edge or face sent without `pieces` records the "
     "count it covers now (a re-pick); one sent with a `pieces` that is not "
     "that count -- a spec read before an upstream change -- is refused "
     "naming both (docs/scripting/rpc.md#modify-keeps-what-it-does-not-name).",
     "feature:object, feature_id?:int>=0, index?:int>=0, fit?:string, "
     "expect_revision?:revision",
     remote::NeedsPart | remote::Deferrable,
     remote::Returns<FeatureModified>()},
    {"align_import",
     "Place an Import from what it is, writing its `placement` and `scale` "
     "(docs/interchange/README.md#placing-an-import) as one undo step. "
     "`mode`: floor (fit a plane to the flat grown from `point_mm`, a point "
     "on it, within `tolerance_mm` -- default a five-hundredth of the "
     "import's diagonal; on an open scan a point on a triangle at the rim of "
     "the hole where the table was fits the rim -- and lay it on z = 0 "
     "facing down), three_points (the plane through `points_mm` [3 points], "
     "laid on z = 0), principal (the surface's principal axes onto the "
     "world's: the widest spread along X, the least along Z) or scale "
     "(`points_mm` [2 points] and the true `distance_mm` between them give "
     "the factor; scaled about the origin, so a floor on z = 0 stays there). "
     "The plane modes put the bodies above the floor and centre them over "
     "the origin in x and y; principal centres them. best_fit "
     "(docs/interchange/README.md#laying-a-scan-onto-a-body) lays the "
     "import onto the body `onto` made (its feature_id; the import's own is "
     "refused): rigid only -- it never scales (`scale` is no parameter of "
     "it) -- "
     "from the placement as it stands and the principal attitudes (each "
     "also turned 45 deg, each placed by the centroid and by the corners of "
     "the box), screened, the best run to rest by point-to-plane ICP on a "
     "thinned sample, each point matched to the nearest surface facing its "
     "way, the winner by its capped mean distance over every sample, then "
     "refined. `pairs_mm` [[on the import, on the body] x 3] give the one "
     "start instead (three in a line refused); `region` {feature_id (the "
     "import's or onto's), point_mm, radius_mm} limits it to the patch "
     "within the radius, laid from where it stands. It runs as an `align` "
     "job (background_jobs, cancel_background_job {kind: align}) and "
     "answers when it lands; cancelled, or its part edited or its tab "
     "left meanwhile, it changes nothing. "
     "Points are where the "
     "bodies stand now (get_state, measure, a pick), in mm. Any other mode is "
     "refused, naming the five. Returns the inputs, the new {placement: "
     "{translate_mm, rotate_deg}, scale}, `fit` (floor: {fitted: region | "
     "boundary_loop, body, triangles | loop_vertices, area_mm2, rms_mm, "
     "max_mm, tolerance_mm, normal}; three_points: {normal}; principal: "
     "{spread_mm, note?}; scale: {measured_mm, factor}; best_fit: {onto, "
     "rotate_deg and translate_mm (the motion applied), moved_mm (the "
     "farthest any vertex moved), mean_mm and p95_mm (of the samples' "
     "distances after), within_mm (the scan's noise, never under the "
     "body's chord_mm) and within (the share inside it), unmatched (the "
     "share with no surface facing its way within the cap), samples, "
     "starts, winner (placement | principal | pairs), score_mm, runner_up? "
     "{score_mm, turn_deg, move_mm} (the best start that ended elsewhere), "
     "note? (when it comes close: the shape barely tells the two apart), "
     "ambiguous? (true with that note), pairs_scale_differ? (the share by "
     "which the picked pairs' distances differ, past 5%)}), "
     "regen and digest.",
     "feature_id:int>=0, mode:string, "
     "point_mm?:number[3], points_mm?:any[], distance_mm?:number, "
     "tolerance_mm?:number, onto?:int>=0, pairs_mm?:any[], region?:object",
     remote::NeedsPart, remote::Returns<AlignImportAnswer>()},
    {"set_material",
     "Assign a material slug (describe's material_slugs) to a body's creating "
     "feature, by feature_id (its created_by), by body index, or by "
     "body_name (a name two bodies share is refused naming them; an "
     "unknown one is refused listing the bodies); '' restores "
     "default. An unrecognised slug is refused, naming the accepted set, "
     "and so is a feature_id that creates no body (a cut, a fillet, a "
     "thread, a sketch), naming the feature that made the body it "
     "modifies: a material there would change nothing. "
     "Drives mass, BOM and FEM as well as appearance. The write lands on the "
     "CREATING feature: a Boolean, a body pattern or mirror and a Split make "
     "a new body named after themselves, which keeps its source's material "
     "until a material is set on the new body. With no body named it sets "
     "every body of the part, one undo step (`features`: how many creating "
     "features it wrote).",
     "material?:string, feature_id?:int>=0, body?:int>=0, "
     "body_name?:string, expect_revision?:revision",
     remote::NeedsPart | remote::Deferrable, remote::Returns<MaterialSet>()},
    {"set_mass_override",
     "What a body WEIGHS when its material's density does not say it: what "
     "geometry cannot carry (a sandwich panel no material row is, the "
     "inside of a bought sealed unit modelled by its outside). Not the fix "
     "for a part modelled as its envelope: model its real shape. "
     "Refused on an open body (shells outside any solid): it has no centre "
     "to put a mass at. "
     "Addressed as set_material (feature_id | body | body_name, written on "
     "the creating feature). density_kg_m3: its stuff weighs this per "
     "volume (continued like the material through a Boolean, a body "
     "pattern or mirror, a Split, and into a Derived copy). mass_g: this "
     "one body weighs exactly this, spread evenly over its volume; it "
     "follows the body -- kept through a Boolean or a Cradle on it (a "
     "bought part drilled for its mounts keeps its catalogue mass), shared "
     "by volume among a Split's pieces, dropped by a body pattern or "
     "mirror (docs/inspect/README.md#mass-overrides). Neither clears "
     "the override; both, or a value that is not positive, is refused. The "
     "material stays what the body IS (look, FEM stiffness, grade, CAM "
     "class); the override wins over it for mass_properties (mass, centre "
     "of mass, inertia_g_mm2; each body row says mass_source: material | "
     "density_override | mass_override, a total lists `overridden`), the "
     "BOM, requirements, motion, an occurrence's material, and a study's "
     "density (modal, gravity). basis (measured, datasheet or estimate) "
     "and note say where the number came from (unset is reported as "
     "unset); only with a value. Under a part mass (set_part_mass) a "
     "mass_g that would weigh more than the part is refused. Returns regen "
     "and digest.",
     "density_kg_m3?:number, mass_g?:number, basis?:string, note?:string, "
     "feature_id?:int>=0, "
     "body?:int>=0, body_name?:string, expect_revision?:revision",
     remote::NeedsPart | remote::Deferrable,
     remote::Returns<GuardedPartEdit>()},
    {"set_appearance",
     "Visual override SEPARATE from the physical material (v54): "
     "{feature_id|body|body_name (as set_material), color?: [r,g,b] LINEAR "
     "0..1 (not sRGB: the renderer "
     "lights it as linear and STEP/GLB are handed it as linear, so an sRGB "
     "grey "
     "of 0.5 comes out near 0.73 — convert with c^2.2, e.g. 0.2 for a mid "
     "grey; lit, a colour renders about as its sRGB encode, so a photo's "
     "colour converted that way needs no darkening), roughness?: 0..1, "
     "metallic?: 0..1, and a finish: anisotropy? 0..1 (brushed: how far the "
     "highlight is drawn out across the strokes), brush? linear (default) or "
     "circular (turned, spun), brush_axis? [x,y,z] in the body's own frame "
     "(default: a sheet's length, a turned part's axis), clearcoat? 0..1 and "
     "clearcoat_roughness? 0..1 (lacquer or resin over the surface; car "
     "paint is a colour with clearcoat 1, clearcoat_roughness 0.05), "
     "painted?: bool (with `color`: paint that HIDES the material's weave, "
     "grain, metal, brushing and coat, where a colour alone tints them; the "
     "other fields then say what the paint is like, unset a matt one)}. Unset "
     "fields inherit from the "
     "material; passing NO "
     "optional fields clears the override. Never affects mass/FEM/BOM, and "
     "recoloring rebuilds no geometry. Add `element` (a face name from "
     "list_elements on that body — a face a later cut made included) to "
     "paint ONE FACE instead (v164): its unset fields inherit from the "
     "body's look, it survives regeneration by name, and a name that stops "
     "resolving is reported in every regen summary's warnings and in "
     "get_state, never dropped. {feature_id|body, element} with no optional "
     "field clears that face, even a stale one.",
     "anisotropy?:number, body?:int, body_name?:string, brush?:string, "
     "brush_axis?:number[3], clearcoat?:number, clearcoat_roughness?:number, "
     "color?:number[3], element?:string, "
     "feature_id?:int, metallic?:number, painted?:bool, roughness?:number",
     remote::NeedsPart, remote::Returns<AppearanceSet>()},
    {"set_rollback",
     "Move the rollback bar: only features before it regenerate. Takes "
     "`feature_id` — the bar stops just BEFORE that feature — or `index` "
     "(features [0, index) regenerate; -1 = end). Answers {rollback, "
     "regen, digest}: the bodies as of the bar, against those shown "
     "before -- an intermediate state read in the same call.",
     "feature_id^at:int, index^at:int", remote::NeedsPart,
     remote::Returns<RollbackSet>()},
    {"suppress_feature",
     "Toggle suppression by feature_id; suppressed "
     "features are skipped but keep parameters.",
     "feature_id:int, suppressed:bool", remote::NeedsPart | remote::Deferrable,
     remote::Returns<PartEdit>()},
    {"build_feature",
     "Build a feature whose off-the-frame build was cancelled -- a heavy "
     "feature, such as a Delete Face of many faces, or one after it that "
     "an edit changed while it built -- which get_state marks "
     "`build: cancelled` and regen lists in `unbuilt` "
     "(docs/ui/long-operations.md#heavy-features). It builds as a "
     "`feature` job with every feature after it, and the call answers "
     "when that lands, with {regen, digest}. Saved state is not edited, "
     "so there is no undo step. "
     "Refused for a feature that is built, building or waiting behind "
     "another, saying which.",
     "feature_id:int>=0", remote::NeedsPart | remote::Deferrable,
     remote::Returns<BuildFeatureAnswer>()},
    {"delete_feature",
     "Delete a feature by `feature_id` (`id` is the older spelling) or "
     "`index`; one undo step; returns {regen}.",
     "feature_id?:int>=0, id?:int>=0, index?:int>=0, expect_revision?:revision",
     remote::NeedsPart | remote::Deferrable,
     remote::Returns<GuardedPartEdit>()},
    {"project_geometry",
     "Project a body face/edge (feature_id + element) into "
     "a sketch as live locked construction geometry. A curved face gives "
     "its edges and then its outline as the sketch sees it (a cylinder's "
     "or cone's two sides, a sphere's circle, a turned surface's profile "
     "seen square to its axis: docs/sketching/README.md"
     "#external-projected-geometry). An entity of another "
     "part's sketch copied by a Derived (element \"<derived id>/<sketch "
     "id>/<entity id>\", kind edge, the default for one) is projected as "
     "it is drawn there -- a profile line stays one -- solver-fixed and "
     "following the copy (docs/modeling/derived.md#sketches). An Import's "
     "face or edge is fingerprinted as projected: when its file changes, a "
     "renumbered element is followed and one the file no longer holds fails "
     "the sketch naming it "
     "(docs/sketching/README.md#projecting-an-imported-part). kind: "
     "face | edge; anything else is refused.",
     "element:string, feature_id:int, kind?:string, sketch_id:int",
     remote::NeedsPart, remote::Returns<GeometryProjected>(), 1, "sketch"},
    {"project_section",
     "Draw where a sketch's plane cuts the bodies before it -- a scan's mesh "
     "body or a B-Rep -- into the sketch as locked construction geometry "
     "that follows them: refitted from the cut on every regeneration, never "
     "kept as an index, so a re-scan or an upstream edit draws the new cut "
     "(docs/sketching/README.md#a-section-into-a-sketch). `bodies` (names or "
     "creating-feature ids; default every body before the sketch); "
     "`tolerance_mm` (default 1/1000 of the cut bodies' bounding diagonal); "
     "`fit`: polyline | arcs (default; lines and arcs) | spline (the "
     "sketch's cubic B-splines) | pieces (the lines and arcs the cut is made "
     "of, found from its own scatter: the tolerance is then only the noise "
     "floor of an exact cut, docs/sketching/README.md#the-pieces-fit); "
     "anything else is refused. `detail` (pieces only, a number from 0 to "
     "1, default 0.5): fewer, longer pieces toward 0, more, shorter ones "
     "toward 1. Returns {external_index, gen_ids, tolerance_mm, deviation_mm "
     "(the largest distance from the true cut to what was drawn), chains, "
     "open_chains (an open scan's cut does not close), regen, digest}, and "
     "for pieces `detail` and `pieces`, per drawn entity {id, kind, chain, "
     "from, to (its span of the chain's points), points, sigma_mm (its "
     "points' rms miss), stretch_mm (the worst mean miss over a few "
     "points), angle_deg and angle_sigma_deg and offset_sigma_mm for a "
     "line, radius_mm, radius_sigma_mm, centre_mm and centre_sigma_mm for an "
     "arc (one sigma, from the fit's own normal equations)}. A plane that "
     "cuts none of the bodies is refused and changes nothing. The clearance "
     "round it is the sketch's `offset`, which takes this construction "
     "outline and makes real geometry; `trace_section` draws real geometry "
     "over it.",
     "sketch_id:int>=1, bodies?:any[], tolerance_mm?:number>0, "
     "fit?:string, detail?:number",
     remote::NeedsPart, remote::Returns<ProjectSectionAnswer>(), 1, "sketch"},
    {"trace_section",
     "Trace a sketch's section (`section`: its external_index, as "
     "project_section returned it) as REAL lines and arcs: the pieces fit "
     "of its current cut at `detail` (0 to 1; default the section's own "
     "for a pieces section, else 0.5), added as ordinary, non-construction "
     "geometry, coincident where consecutive pieces meet, over the section, "
     "which stays as it is underneath "
     "(docs/sketching/README.md#tracing-a-section). Each traced entity "
     "records where it came from (in the sketch's `traced`); it does not "
     "follow a "
     "re-scan -- `section_fit` says how far the cut has moved from it. One "
     "undo step. Returns {section, ids, pieces (as project_section's), "
     "coincident, deviation_mm, regen, digest}. Refused, changing nothing: "
     "a sketch with no section, a `section` that is not one of its "
     "sections, a detail outside 0 to 1, a section with no cut.",
     "sketch_id:int>=1, section:int>=0, detail?:number", remote::NeedsPart,
     remote::Returns<TraceSectionAnswer>(), 1, "sketch"},
    {"section_fit",
     "How far a sketch's current section cut stands from each entity "
     "traced over it (docs/sketching/README.md#tracing-a-section): per "
     "traced entity {id, kind, section, chain, from, to, cut (false when no "
     "point of the cut lies along it), points, sigma_mm (the rms distance "
     "of the cut's points along it), mean_mm (their signed mean: + outside "
     "an arc, left of a line's direction), stretch_mm (the worst mean miss "
     "over a few points) and stretch_at [u, v] (where, sketch mm), noise_mm "
     "(its chain's own scatter), on_cut (the pieces fit's own three tests "
     "still pass)}. A traced entity whose section was removed is not "
     "listed. Read-only. Refused for a sketch with no section.",
     "sketch_id:int>=1", remote::NeedsPart | remote::ReadOnly,
     remote::Returns<SectionFitAnswer>(), 1, "sketch"},
    {"sketch_candidates",
     "What the geometry traced over a sketch's section nearly is "
     "(docs/sketching/README.md#relations-the-scan-supports): each traced "
     "entity refitted on the CURRENT cut, and every relation (horizontal, "
     "vertical, parallel, perpendicular, collinear, on_axis, equal_length, "
     "equal_radius, concentric, at_origin, tangent, symmetric) and round "
     "size (length, distance, radius, diameter, angle: 0.5 mm below 10 mm "
     "and 1 mm above, radii to 0.5 mm, angles to 5 deg; an inch document "
     "in 32nds below an inch and 16ths above) it comes within `max_sigmas` "
     "(default 3) of its own uncertainty. Tangent, equal and an angle only "
     "between neighbours: pieces that meet, are one piece apart, or face "
     "each other. Rows fewest sigmas first: {key (accept_candidates' "
     "`only`), kind, entities, datum? (x_axis | y_axis | origin), off_mm or "
     "off_deg (how far the fit is from it), sigma_mm or sigma_deg (the "
     "fit's uncertainty of that), sigmas, and for a size measured_mm/_deg "
     "and nominal_mm/_deg}. A relation the sketch already holds is not "
     "listed. Read-only. Refused for a sketch with no section, or nothing "
     "traced over it (trace_section).",
     "sketch_id:int>=1, max_sigmas?:number>0",
     remote::NeedsPart | remote::ReadOnly,
     remote::Returns<SketchCandidatesAnswer>(), 1, "sketch"},
    {"accept_candidates",
     "Add sketch_candidates' rows as ordinary constraints and driving "
     "dimensions (each at its nominal), relations before sizes and each "
     "fewest sigmas first, solving after each "
     "(docs/sketching/README.md#accepting-them): one the solver cannot "
     "meet or reads as redundant is taken back, and so is one that moves a "
     "traced entity further off its section points than `max_move_mm` "
     "(default three times that entity's own sigma; measured on the curve "
     "at its points). `only`: the keys to try (default every row within "
     "`max_sigmas`, default 3); a key no candidate has refuses the call. "
     "One undo step. Returns {accepted, left (each a candidate row with "
     "move_mm, the largest move it caused, and for a left one its "
     "`reason`), section_fit (as section_fit's entities, after), regen, "
     "digest}.",
     "sketch_id:int>=1, max_sigmas?:number>0, max_move_mm?:number>0, "
     "only?:string[]",
     remote::NeedsPart, remote::Returns<AcceptCandidatesAnswer>(), 1, "sketch"},
    {"add_reference_image",
     "Attach an image underlay to a sketch from an image file (`path`: PNG, "
     "JPEG or BMP, up to 16384 px a side; anything else is refused). "
     "Placement, the same in add and set_reference_image: `at` [u, v] puts "
     "the image's CENTRE there, `origin` [u, v] its (0, 0) pixel corner -- "
     "sketch mm, one of the two, never both (default: centred on the plane "
     "origin); `units_per_pixel` is sketch mm per image pixel; `rotation` "
     "(RADIANS, CCW) or `rotation_deg`, never both, turns it about its "
     "centre. `show_always` (default false) draws it whenever its sketch is "
     "shown and in quick stills, not only while the sketch is edited. "
     "Returns image_id, and the placement as both `at` and `origin`.",
     "at?:number[2], opacity?:number, origin?:number[2], "
     "rotation?:number, rotation_deg?:number, show_always?:bool, "
     "sketch_id:int, units_per_pixel?:number, path:string",
     remote::NeedsPart, remote::Returns<ReferenceImageAnswer>(), 1, "sketch"},
    {"set_reference_image",
     "Update an underlay's placement, opacity or visibility (`hidden`; "
     "`show_always` draws it outside sketch edit and in quick stills) by "
     "{sketch_id, image_id}. Placement means what it does in "
     "add_reference_image: `at` the centre or `origin` the (0, 0) pixel "
     "corner, never both; a new `rotation`/`rotation_deg` or "
     "`units_per_pixel` with neither keeps the CENTRE where it was. Returns "
     "the placement as both `at` and `origin`.",
     "at?:number[2], opacity?:number, origin?:number[2], "
     "rotation?:number, rotation_deg?:number, show_always?:bool, "
     "sketch_id:int, units_per_pixel?:number, hidden?:bool, image_id:int",
     remote::NeedsPart, remote::Returns<ReferenceImageAnswer>(), 1, "sketch"},
    {"calibrate_reference_image",
     "Scale an underlay so two picked image points span a given distance, in "
     "sketch MILLIMETRES — which is what sets its units_per_pixel.",
     "align?:'none'|'horizontal'|'vertical', distance:number, "
     "image_id:int, p1:number[2], p2:number[2], sketch_id:int",
     remote::NeedsPart, remote::Returns<ReferenceImageAnswer>(), 1, "sketch"},
    {"delete_reference_image", "Remove an underlay by {sketch_id, image_id}.",
     "image_id:int, sketch_id:int", remote::NeedsPart,
     remote::Returns<ReferenceImageAnswer>(), 1, "sketch"},
    {"add_constraint",
     "Append one sketch constraint {sketch_id, kind, refs, value?/expr?}; "
     "kinds in constraint_kinds; solves once. `value` is MILLIMETRES for "
     "distance/radius/diameter/arc_length (r x sweep of a circular arc) and "
     "RADIANS for angle (or pass value_deg, "
     "never both — more than a full turn is refused as degrees). `expr` is "
     "an expression in the document's base units, where angles are DEGREES: "
     "\"45\", \"45deg\" and \"0.785rad\" all mean the same 45 degrees. "
     "Refs are [entity_id, which]: an ellipse's 0 = centre, 3/4 = "
     "major-axis ends, 5/6 = minor-axis ends (a radius is a `distance` from "
     "0 to 3 or 5); a spline's k = pole k. A constraint the solver cannot "
     "represent (radius on an ellipse, tangent to a spline away from its "
     "end) is refused naming what its kind takes. `curvature` (G2) takes "
     "two curves joined end to end by a coincident, at least one a spline, "
     "and holds them tangent with equal curvature there. `smooth` takes the "
     "meeting ENDS of two splines of one degree (2 or more) joined by a "
     "coincident, refs [[a, its end pole], [b, its end pole]], and holds "
     "their derivatives equal there (C2; C1 at degree 2) -- what Split "
     "joins a spline's two pieces with. One that "
     "constrains nothing -- the sketch already fixes it, or it contradicts "
     "the sketch -- is refused too, naming the constraints (indices) it "
     "repeats or contradicts. A `midpoint` takes the place of a "
     "`point_on_line` of the same point on the same line, answered as "
     "`replaced` (a count). "
     "`driven: true` on a dimension kind, with no value/value_deg/expr, adds "
     "a DRIVEN (reference) dimension: no equation, its value is what the "
     "geometry measures, answered as `measured` (mm; radians for an angle). "
     "Every answer gives the sketch's `dof` after the add. The geometry is "
     "taken literally: unlike the GUI's first dimension, nothing is "
     "rescaled. To drive a dimension by a NEW variable, batch set_variable "
     "and add_constraint with `expr` naming it: one undo step with "
     "set_variable's scope \"part\"; a project variable is undone on its "
     "own, a second step.",
     "driven?:bool, expr?:string, kind:string, refs:any[], "
     "sketch_id:int, value?:number, value_deg?:number",
     remote::NeedsPart, remote::Returns<ConstraintsAdded>(), 1, "sketch"},
    {"add_constraints",
     "Append MANY constraints in one solve+regen+undo step: "
     "{sketch_id, constraints: [...]}, each spec as add_constraint's. "
     "Judged over the whole list: one refused spec adds nothing and the "
     "error names its index (constraints[i]). `measured` (when any spec is "
     "driven) lists each spec's measure, null for a driving one.",
     "constraints:object[], sketch_id:int", remote::NeedsPart,
     remote::Returns<ConstraintsAdded>(), 1, "sketch"},
    {"delete_entity",
     "Delete a sketch entity by {sketch_id, entity_id}, "
     "dropping constraints that reference it.",
     "entity_id:int, sketch_id:int", remote::NeedsPart,
     remote::Returns<EntityDeleted>(), 1, "sketch"},
    {"fillet",
     "Sketch fillet: round the corner two curves make at a shared end "
     "{sketch_id, entity1, entity2, radius (mm), near?: [u, v] (sketch mm)} "
     "with a tangent arc, trimming both to it. Lines, arcs, elliptical arcs "
     "and open splines; a spline is cut exactly at its tangent point and its "
     "corner side removed, one spline left. `near` picks the corner when the "
     "two share two "
     "ends (refused without it). A radius too large is refused naming the "
     "largest that fits, in a `diagnostic` {code: does_not_fit, path: "
     "/params/radius, expected: {max_mm}, fits: {param, asked_mm, fits_mm, "
     "side, basis}} as a feature's size is. Returns arc_id, `replaced` "
     "([{spline, pieces}]: "
     "each cut spline and its pieces in order) and `dropped` (what each cut "
     "could not keep: [{spline, constraint (its index before the cut), "
     "kind, where, poles (0-based), text}], or {spline, expression, poles, "
     "text} for a pole's expression; `text` says it as the sketch shows "
     "it).",
     "entity1:int, entity2:int, near?:number[2], radius:number, "
     "sketch_id:int",
     remote::NeedsPart, remote::Returns<SketchOpAnswer>(), 1, "sketch"},
    {"split",
     "Sketch split: cut a line, an arc, a circle, an ellipse, an elliptical "
     "arc or a spline into pieces that stay one curve {sketch_id, "
     "entity_id, at: [u, v] (sketch mm; a circle or an ellipse takes two: "
     "[[u, v], [u, v]]), crossing?: entity id (or one per cut, null for "
     "none)}. With `crossing` a cut is that curve's crossing nearest its "
     "`at` and the joint is held on it, so the DOF does not change; at "
     "another curve's end the joint becomes coincident with it; elsewhere "
     "`at` moves to the nearest point of the curve (refused past a "
     "hundredth of its length) and the joint slides, one more DOF. A line's "
     "pieces stay collinear, an arc's concentric, an ellipse's on one "
     "ellipse; a spline is cut exactly by knot insertion into TWO splines "
     "on its own knots, joined coincident and `smooth` (as smooth as the "
     "curve was there; a closed spline takes one cut, its seam is the "
     "other), and a "
     "constraint on a pole the cut replaced is dropped and named in "
     "`dropped` ([{spline, constraint (its index before the cut), kind, "
     "where, poles (0-based), text}]; `text` says it as the sketch shows "
     "it: \"distance 2.24 mm on the spline's 3rd pole\"). A generated entity, "
     "a circle-shaped ellipse, a cut at an "
     "end, an equal length on the line and an arc_length on the arc are "
     "refused by name. Returns entity_ids in order along the curve (the "
     "first keeps the id; of a spline's pieces the longest does), dropped, "
     "dof, regen, digest.",
     "at:any[], crossing?:int|null|any[], entity_id:int, sketch_id:int",
     remote::NeedsPart, remote::Returns<EntitySplit>(), 1, "sketch"},
    {"offset",
     "Offset a closed sketch chain {sketch_id, chain: [entity ids], distance "
     "(mm; the sign picks the side), join_arc?}. entity1/entity2/near/"
     "radius are `fillet`'s, which shares this branch.",
     "chain:int[], distance:number, join_arc?:bool, sketch_id:int",
     remote::NeedsPart, remote::Returns<SketchOpAnswer>(), 1, "sketch"},
    {"mirror",
     "Mirror sketch entities across a line {sketch_id, "
     "sources: [entity ids], axis: <line entity id>, link?}. entity1/"
     "entity2/near/radius are `fillet`'s, which shares this branch.",
     "axis:int, link?:bool, sketch_id:int, sources:int[]", remote::NeedsPart,
     remote::Returns<SketchOpAnswer>(), 1, "sketch"},
    {"pattern",
     "Sketch pattern of entities: linear {step: [du, dv] mm} or circular "
     "{circular: true, center: [u, v], angle (RADIANS) or angle_deg, never "
     "both}. The circular angle is the PER-STEP angle about the centre, not "
     "the total sweep — 3 instances 45 degrees apart is angle_deg: 45. More "
     "than a full turn in `angle` is refused: it was meant as degrees. "
     "With link (the default) `count_expr`, `step_expr` ([du, dv] texts, "
     "\"\" where step's own number stands), `center_expr` and "
     "`angle_deg_expr` bind the op to the part's variables, evaluated now "
     "and refused naming the key when they do not; a variable change "
     "re-runs the pattern. "
     "entity1/entity2/near/radius are `fillet`'s, which shares this "
     "branch.",
     "angle?:number, angle_deg?:number, angle_deg_expr?:string, "
     "center?:number[2], center_expr?:string[], circular?:bool, "
     "count?:int, count_expr?:string, link?:bool, sketch_id:int, "
     "sources:int[], step?:number[2], step_expr?:string[]",
     remote::NeedsPart, remote::Returns<SketchOpAnswer>(), 1, "sketch"},
    {"sketch_hull",
     "Add the 2D convex hull of `points` ([[u, v], ...] in sketch mm) or "
     "existing sketch `entities` ([entity ids]; the hull holds their whole "
     "curves, not only their end and centre points) as a closed chain of "
     "lines joined by coincident constraints {sketch_id (or sketch), points "
     "| entities, construction?}. Refuses fewer than 3 non-collinear points. "
     "Returns generated (line entity ids), dof, regen, digest.",
     "construction?:bool, entities?:int[], points?:any[], "
     "sketch?:int>=1, sketch_id?:int>=1",
     remote::NeedsPart, remote::Returns<SketchOpAnswer>(), 1, "sketch"},
    {"check_literals",
     "ADVISORY lint for numbers that should be expressions "
     "(docs/variables/README.md#literals-that-should-be-expressions); it "
     "reports and never refuses, and a finding is a suggestion, not a "
     "failure. `literals`: feature fields holding a bare number EQUAL to a "
     "variable in scope (`variables` names each, '-name' for the negation) "
     "-- lengths compared with lengths, angles and counts only with "
     "variables used as such; `value` is mm for a length, degrees for an "
     "angle. `placements`: a sketch (a primitive is one) or an explicit "
     "Frame placed in the WORLD (a base plane, an offset of one, a datum "
     "plane, a fixed frame) whose plane a planar face of the part already "
     "lies on, over that face -- `face` is what to attach it to "
     "(face_ref), so it follows the part instead of floating when it "
     "changes. `part` (name or id) lints another part than the active one. "
     "Run it after building a part from literals; extract_variables "
     "{reuse: true} binds the literal findings.",
     "part?:int|string", remote::ReadOnly,
     remote::Returns<CheckLiteralsAnswer>()},
    {"extract_variables",
     "Turn the active part's literal dimensions into named variables with "
     "expressions (docs/variables/README.md#extracting-variables). Without "
     "`apply` it is a DRY RUN that changes nothing and answers the plan: "
     "each proposed variable {name, expression, value, quantity, uses[] -- "
     "the fields it would drive}, and every literal `left_alone` with the "
     "reason (no expression twin, a unitless count, zero, a coordinate a "
     "sketch constraint fixes, a hole diameter its fit sets). With `apply: "
     "true` it creates the variables and sets each field's expression as "
     "ONE undo step; the geometry does not move. `feature_ids` limits it "
     "to those features, `fields` to those field paths (as the dry run "
     "and check_literals name them: \"distance\", \"constraints/3\", "
     "\"entities/1/r\"); an unknown one is refused naming what exists. "
     "Names are <feature>_<field>, after `prefix`. Equal literals in "
     "DIFFERENT features share one variable only with `merge_equal: "
     "true` (equal is not the same as related); within one feature they "
     "always do. `reuse: true` binds a literal to the ONE existing "
     "variable it equals (check_literals' finding) instead. `scope` is "
     "'project' (the default) or 'part'. `value` is mm for a length, "
     "degrees for an angle.",
     "apply?:bool, feature_ids?:int[], fields?:string[], "
     "merge_equal?:bool, prefix?:string, reuse?:bool, "
     "scope?:'project'|'part'",
     remote::NoFlags, remote::Returns<ExtractVariablesAnswer>()},
    // NOTE: list_variables is documented and handled in RemoteProject.cpp,
    // where the handler is. A second row here made `describe` list the
    // method TWICE — the convention is one row per `m ==` branch, and this
    // module has no such branch.
};
std::span<const MethodDoc> ModelingMethodDocs() { return ModelingMethods; }

namespace {

// A pieces fit's `detail`: a number from 0 to 1, else refused.
double SectionDetail(const json& d, const std::string& method) {
  if (!d.is_number() || !(d.get<double>() >= 0.0) || !(d.get<double>() <= 1.0))
    throw std::runtime_error(method +
                             ": detail is a number from 0 (fewer, longer "
                             "pieces) to 1 (more, shorter ones); got " +
                             d.dump());
  return d.get<double>();
}

// section_fit's rows: how far the current cut stands from each traced
// entity (docs/sketching/README.md#tracing-a-section).
std::vector<SectionFitRow> SectionFitRows(const SketchFeature& sk) {
  std::vector<SectionFitRow> rows;
  for (const sketch::TracedMiss& t : sketch::SectionFitReport(sk)) {
    const size_t idx = sk.IndexOfEntity(t.from.entity);
    const sketch::Entity& e = sk.entities[idx];
    SectionFitRow r;
    r.id = t.from.entity;
    r.kind = std::holds_alternative<sketch::Line>(e)     ? "line"
             : std::holds_alternative<sketch::Circle>(e) ? "circle"
                                                         : "arc";
    r.section = t.from.section;
    r.chain = t.from.chain;
    r.from = t.from.from;
    r.to = t.from.to;
    r.cut = t.cut;
    r.noise_mm = t.noiseMm;
    if (t.cut) {
      r.points = t.miss.points;
      r.sigma_mm = t.miss.sigmaMm;
      r.mean_mm = t.miss.meanMm;
      r.stretch_mm = t.miss.stretchMm;
      r.stretch_at =
          std::array<double, 2>{t.miss.stretchAt.x, t.miss.stretchAt.y};
      r.on_cut = t.miss.explained;
    } else {
      r.on_cut = false;
    }
    rows.push_back(std::move(r));
  }
  return rows;
}

// The sketch a sketch_candidates / accept_candidates call names: one with
// a section and geometry traced over it, else refused naming what is
// missing.
SketchFeature* TracedSketch(Document& doc, uint64_t sketchId,
                            const std::string& m, size_t* index) {
  size_t at = 0;
  auto* sk = dynamic_cast<SketchFeature*>(doc.FindFeatureById(sketchId, &at));
  if (!sk)
    throw std::runtime_error(
        "no sketch with id " + std::to_string(sketchId) +
        ". Sketches here: " + FeatureCandidates(doc, true) +
        " (ids come from add_feature results / get_state)");
  bool sections = false;
  for (const sketch::ExternalGeom& e : sk->external)
    sections |= e.kind == sketch::ExternalKind::Section;
  if (!sections)
    throw std::runtime_error(m + ": sketch " + std::to_string(sketchId) +
                             " has no section (project_section draws one)");
  if (sk->traced.empty())
    throw std::runtime_error(m + ": nothing is traced over sketch " +
                             std::to_string(sketchId) +
                             "'s section (trace_section draws it)");
  if (index != nullptr)
    *index = at;
  return sk;
}

// A number above 0, else refused naming it.
double PositiveParam(const json& v, const std::string& m, const char* key) {
  if (!v.is_number() || !(v.get<double>() > 0.0))
    throw std::runtime_error(m + ": " + key + " is a number above 0; got " +
                             v.dump());
  return v.get<double>();
}

// One candidate as sketch_candidates and accept_candidates list it
// (docs/sketching/README.md#relations-the-scan-supports): its quantity's
// unit is in each key, a datum it names by name.
SketchCandidate CandidateOf(const sketch::Candidate& c) {
  SketchCandidate row;
  row.key = c.key;
  row.kind = sketch::ToString(c.kind);
  for (uint32_t id : c.entities) {
    if (id == sketch::kAxisX)
      row.datum = "x_axis";
    else if (id == sketch::kAxisY)
      row.datum = "y_axis";
    else if (id == sketch::kOrigin)
      row.datum = "origin";
    else
      row.entities.push_back(id);
  }
  remote::Nullable<double> sigma;
  if (std::isfinite(c.sigma))
    sigma = c.sigma;
  if (c.degrees) {
    row.off_deg = c.off;
    row.sigma_deg = sigma;
  } else {
    row.off_mm = c.off;
    row.sigma_mm = sigma;
  }
  row.sigmas = c.sigmas;
  if (sketch::IsSize(c.kind)) {
    (c.degrees ? row.measured_deg : row.measured_mm) = c.measured;
    (c.degrees ? row.nominal_deg : row.nominal_mm) = c.nominal;
  }
  return row;
}

// One piece of a pieces fit, drawn as entity `id` of `sk`
// (docs/sketching/README.md#the-pieces-fit). A sigma the fit could not give
// is null; `centre_sigma_mm`'s two go as they are, which a non-finite one
// writes as null too (nlohmann dumps NaN and infinity as null).
// A candidate tried, as accept_candidates lists it.
SketchCandidateOutcome CandidateOutcomeOf(const sketch::CandidateOutcome& oc) {
  SketchCandidateOutcome r;
  static_cast<SketchCandidate&>(r) = CandidateOf(oc.candidate);
  r.move_mm = oc.moveMm;
  if (!oc.reason.empty())
    r.reason = oc.reason;
  return r;
}

// import_sketch's `imported`: the entities made, by sketch entity type
// (ui::ImportSketch counts them by EntityKind's names).
SketchImportCounts SketchImportCountsOf(const std::map<std::string, int>& by) {
  SketchImportCounts out;
  const std::pair<const char*, std::optional<int> SketchImportCounts::*>
      kinds[] = {{"point", &SketchImportCounts::point},
                 {"line", &SketchImportCounts::line},
                 {"circle", &SketchImportCounts::circle},
                 {"arc", &SketchImportCounts::arc},
                 {"ellipse", &SketchImportCounts::ellipse},
                 {"ellipse_arc", &SketchImportCounts::ellipse_arc},
                 {"spline", &SketchImportCounts::spline},
                 {"text", &SketchImportCounts::text}};
  // These are every name EntityKind (ui/ImportActions.cpp) gives.
  for (const auto& [name, n] : by)
    for (const auto& [k, member] : kinds)
      if (name == k)
        out.*member = n;
  return out;
}

SectionPiece PieceOf(const SketchFeature& sk, uint32_t id,
                     const sketch::PieceFit& p) {
  const auto finite = [](double v) {
    remote::Nullable<double> out;
    if (std::isfinite(v))
      out = v;
    return out;
  };
  SectionPiece j;
  j.id = id;
  j.kind = p.arc ? "arc" : "line";
  j.chain = p.chain;
  j.from = p.from;
  j.to = p.to;
  j.points = p.points;
  j.sigma_mm = p.sigmaMm;
  j.stretch_mm = p.stretchMm;
  const size_t idx = sk.IndexOfEntity(id);
  const sketch::Entity* e =
      idx < sk.entities.size() ? &sk.entities[idx] : nullptr;
  if (p.arc) {
    if (e != nullptr) {
      if (const auto* a = std::get_if<sketch::Arc>(e)) {
        j.radius_mm = a->radius;
        j.centre_mm = std::array<double, 2>{a->center.x, a->center.y};
      } else if (const auto* c = std::get_if<sketch::Circle>(e)) {
        j.kind = "circle";
        j.radius_mm = c->radius;
        j.centre_mm = std::array<double, 2>{c->center.x, c->center.y};
      }
    }
    j.radius_sigma_mm = finite(p.radiusSigmaMm);
    if (p.heldTangent != 0)
      j.held_tangent = p.heldTangent;
    j.centre_sigma_mm =
        std::array<double, 2>{p.centreSigmaMm.x, p.centreSigmaMm.y};
  } else {
    if (e != nullptr)
      if (const auto* l = std::get_if<sketch::Line>(e))
        j.angle_deg =
            angles::ToDegrees(std::atan2(l->b.y - l->a.y, l->b.x - l->a.x));
    j.angle_sigma_deg = finite(angles::ToDegrees(p.angleSigma));
    j.offset_sigma_mm = finite(p.offsetSigmaMm);
  }
  return j;
}

} // namespace

namespace {

// FeatureFromJson reads its fields with `at()`, so a MISSING required one
// surfaces as `[json.exception.out_of_range.403] key 'direction' not found` —
// which names neither the feature type nor where the answer is written down.
// The same surface already names UNKNOWN fields well ("unknown parameter 'x'
// for 'add_drawing_view'. Accepted: ..."), and `describe` documents every
// type's params. This makes the two match.
namespace {
// A document keeps an expression that does not parse (a file with one still
// opens, the feature marked broken), but a call is refused one: it could
// only ever fail (docs/scripting/rpc.md#numbers-that-take-an-expression).
std::unique_ptr<Feature> RefusingUnreadable(std::unique_ptr<Feature> f) {
  if (f)
    f->VisitExprs([](const ExprSlot& slot) {
      RefuseUnreadableExpr(slot.Expr(), slot.Path() + "_expr");
    });
  return f;
}
} // namespace

std::unique_ptr<Feature> FeatureFromJsonNamed(const nlohmann::json& j) {
  try {
    // A get_state entry sent back carries what get_state stamps AROUND the
    // dialect (index, error, ...): not the feature's, and FeatureFromJson
    // refuses a key that is not, so they are dropped here first.
    if (j.is_object()) {
      nlohmann::json spec = j;
      for (const char* k : DocumentIO::kFeatureEnvelopeKeys)
        spec.erase(k);
      // `name` is optional in the contract (kFeatureCommonContract) but the
      // file reader requires one, so a spec without it was refused as
      // missing a required field. Unnamed, a feature is named for its type,
      // as the tree would show it.
      if (!spec.contains("name") && spec.contains("type") &&
          spec["type"].is_string())
        spec["name"] = spec["type"];
      return RefusingUnreadable(DocumentIO::FeatureFromJson(spec));
    }
    return RefusingUnreadable(DocumentIO::FeatureFromJson(j));
  } catch (const nlohmann::json::out_of_range& e) {
    const std::string type = j.value("type", "");
    std::string missing = e.what();
    // An array shorter than its field takes: [] where a point goes.
    if (e.id == 401)
      throw std::runtime_error(
          (type.empty() ? std::string("that feature") : type) +
          " has an array too short for its field (" +
          missing.substr(missing.find(']') + 2) +
          ") — describe feature_types[] lists the fields each type takes");
    // "...key 'direction' not found" -> direction
    const size_t open = missing.find('\'');
    const size_t close = open == std::string::npos
                             ? std::string::npos
                             : missing.find('\'', open + 1);
    if (open != std::string::npos && close != std::string::npos)
      missing = missing.substr(open + 1, close - open - 1);
    throw std::runtime_error(
        (type.empty() ? std::string("that feature") : type) +
        " is missing the required field \"" + missing +
        "\" — describe feature_types[] lists the fields each type takes");
  }
}

} // namespace

namespace {

// check_literals
// (docs/variables/README.md#literals-that-should-be-expressions).
CheckLiteralsAnswer CheckLiterals(ui::AppState& state, Document& active,
                                  const RpcParams& p) {
  size_t slot = static_cast<size_t>(state.activePart);
  if (p.contains("part"))
    slot = ResolveSlotIndex(state, p.at("part"));
  if (slot >= state.parts.size() || state.parts[slot].kind != ui::DocKind::Part)
    throw std::runtime_error("check_literals: `part` is not a part");
  const Document* doc = slot == static_cast<size_t>(state.activePart)
                            ? &active
                            : ui::PartDocById(state, state.parts[slot].id);
  if (doc == nullptr)
    throw std::runtime_error("check_literals: part '" + state.parts[slot].name +
                             "' is not loaded");
  const literals::Report report = ui::LintDocument(state, *doc);
  CheckLiteralsAnswer out;
  for (const literals::LiteralFinding& f : report.literals) {
    LiteralRow j;
    j.feature_id = f.featureId;
    j.feature = f.feature;
    j.field = f.field.path;
    j.label = f.field.label;
    j.value = f.field.value;
    j.quantity = literals::QuantityName(f.field.quantity);
    j.variables = f.variables;
    out.literals.push_back(std::move(j));
  }
  for (const literals::PlacementFinding& f : report.placements) {
    LiteralPlacementRow j;
    j.feature_id = f.featureId;
    j.feature = f.feature;
    j.on = f.on;
    j.origin = Xyz(f.origin);
    j.normal = Xyz(f.normal);
    j.face.feature_id = f.face.featureId;
    j.face.element = f.face.name;
    j.face_made_by = f.faceMadeBy;
    j.face_feature = f.faceFeature;
    out.placements.push_back(std::move(j));
  }
  out.part = state.parts[slot].name;
  out.checked.fields = report.fieldsChecked;
  out.checked.placements = report.placementsChecked;
  return out;
}

// extract_variables (docs/variables/README.md#extracting-variables).
ExtractVariablesAnswer ExtractVariables(ui::AppState& state, Document& doc,
                                        const RpcParams& p) {
  literals::ExtractOptions options;
  if (p.contains("feature_ids")) {
    const json& ids = p.at("feature_ids");
    if (!ids.is_array())
      throw std::runtime_error("feature_ids is an array of feature ids");
    for (const json& id : ids)
      options.featureIds.push_back(id.get<uint64_t>());
  }
  if (p.contains("fields")) {
    const json& fields = p.at("fields");
    if (!fields.is_array())
      throw std::runtime_error("fields is an array of field paths "
                               "(\"distance\", \"constraints/3\")");
    for (const json& f : fields)
      options.paths.push_back(f.get<std::string>());
  }
  options.prefix = p.value("prefix", std::string{});
  options.mergeEqual = p.value("merge_equal", false);
  options.reuse = p.value("reuse", false);
  const std::string scope = p.value("scope", std::string("project"));
  if (scope != "project" && scope != "part")
    throw std::runtime_error("scope is 'project' (the default) or 'part', "
                             "not '" +
                             scope + "'");
  const bool apply = p.value("apply", false);

  const literals::ExtractPlan plan =
      ui::PlanExtractVariables(state, std::move(options));
  ExtractVariablesAnswer out;
  for (const literals::Proposal& pr : plan.proposals) {
    ExtractedVariable v;
    for (const literals::Use& u : pr.uses) {
      ExtractedUse j;
      j.feature_id = u.featureId;
      j.feature = u.feature;
      j.field = u.field.path;
      j.label = u.field.label;
      j.expression = u.expression;
      v.uses.push_back(std::move(j));
    }
    v.name = pr.name;
    v.expression = pr.expression;
    v.value = pr.value;
    v.quantity = literals::QuantityName(pr.quantity);
    v.existing = pr.existing;
    out.variables.push_back(std::move(v));
  }
  for (const literals::LeftAlone& l : plan.leftAlone) {
    LeftAloneRow j;
    j.feature_id = l.featureId;
    j.feature = l.feature;
    j.field = l.path;
    j.label = l.label;
    j.reason = l.reason;
    if (l.hasValue)
      j.value = l.value;
    out.left_alone.push_back(std::move(j));
  }
  out.applied = false;
  out.scope = scope;
  if (!apply)
    return out;
  const json preDigest = BodyDigestJson(doc);
  if (const std::string why =
          ui::ApplyExtractVariables(state, plan, scope == "project");
      !why.empty())
    throw std::runtime_error("extract_variables: " + why);
  out.applied = !plan.proposals.empty();
  out.regen = RegenSummaryOf(doc);
  out.digest = DigestOf(preDigest, doc);
  return out;
}

// split_for_printing (docs/topopt/README.md#split-for-printing).
PrintSplitAnswer SplitForPrinting(ui::AppState& state, Document& active,
                                  const RpcParams& p) {
  // The source part: the active one, or one named.
  size_t srcSlot = state.activePart;
  if (p.contains("part"))
    srcSlot = ResolveSlotIndex(state, p.at("part"));
  if (srcSlot >= state.parts.size() ||
      state.parts[srcSlot].kind != ui::DocKind::Part)
    throw std::runtime_error("split_for_printing: `part` is not a part");
  const uint64_t srcId = state.parts[srcSlot].id;
  const std::string srcName = state.parts[srcSlot].name;
  const Document* src =
      srcSlot == state.activePart ? &active : ui::PartDocById(state, srcId);
  if (src == nullptr)
    throw std::runtime_error("split_for_printing: part '" + srcName +
                             "' is not loaded");

  // The body: by name, or the part's only one.
  std::vector<const Body*> solids;
  for (const Body& b : src->GetBodies())
    if (!b.reference)
      solids.push_back(&b);
  const Body* body = nullptr;
  std::string names;
  for (const Body* b : solids)
    names += (names.empty() ? "'" : ", '") + b->name + "'";
  if (p.contains("body")) {
    const std::string want = p.at("body").get<std::string>();
    if (const Body* const* b = UniqueNamed(
            solids, want, "split_for_printing: body",
            [](const Body* x) -> const std::string& { return x->name; },
            [](const Body* x) { return x->createdBy; }))
      body = *b;
    if (body == nullptr)
      throw std::runtime_error(
          "split_for_printing: part '" + srcName + "' has no body '" + want +
          "' (it has " + (names.empty() ? std::string("none") : names) + ")");
  } else if (solids.size() == 1) {
    body = solids.front();
  } else {
    throw std::runtime_error(
        "split_for_printing: part '" + srcName + "' has " +
        std::to_string(solids.size()) + " bodies; name one with `body` (" +
        (names.empty() ? std::string("none") : names) + ")");
  }

  const json& bj = p.at("bed_mm");
  if (!bj.is_array() || bj.size() != 3)
    throw std::runtime_error("bed_mm is the bed's [x, y, z] in millimetres");
  const glm::dvec3 bed(bj.at(0).get<double>(), bj.at(1).get<double>(),
                       bj.at(2).get<double>());
  std::string err;
  std::optional<printsplit::Plan> plan;
  if (p.contains("cuts")) {
    std::vector<printsplit::Cut> cuts;
    for (const json& cj : p.at("cuts")) {
      if (!cj.is_object() || !cj.contains("axis") || !cj.contains("at_mm"))
        throw std::runtime_error("each cut is {axis: x|y|z, at_mm}");
      const std::string a = cj.at("axis").get<std::string>();
      if (a != "x" && a != "y" && a != "z")
        throw std::runtime_error("a cut's axis is x, y or z, not '" + a +
                                 "' (cuts are axis-aligned)");
      cuts.push_back({a == "x"   ? 0
                      : a == "y" ? 1
                                 : 2,
                      cj.at("at_mm").get<double>()});
    }
    if (cuts.empty())
      throw std::runtime_error("cuts is empty; leave it out to have the cuts "
                               "chosen along the longest axis");
    plan = printsplit::PlanCuts(body->shape.GetShape(), bed, cuts, &err);
  } else {
    plan = printsplit::PlanAutomatic(body->shape.GetShape(), bed, &err);
  }
  if (!plan)
    throw std::runtime_error("split_for_printing: " + err);
  for (size_t i = 0; i < plan->pieces.size(); ++i) {
    const printsplit::Piece& pc = plan->pieces[i];
    if (!pc.fits) {
      const glm::dvec3 s = pc.Size();
      char buf[240];
      std::snprintf(buf, sizeof(buf),
                    "split_for_printing: piece %zu (%.1f x %.1f x %.1f mm) "
                    "does not fit the %.1f x %.1f x %.1f mm bed in any "
                    "orientation; nothing was created -- add a cut through it",
                    i + 1, s.x, s.y, s.z, bed.x, bed.y, bed.z);
      throw std::runtime_error(buf);
    }
  }

  const std::string prefix = p.value("prefix", srcName + "_piece");
  const bool dryRun = p.value("dry_run", false) || plan->fitsWhole;
  const auto vec = [](const glm::dvec3& v) {
    return json::array({v.x, v.y, v.z});
  };
  static const char* kAxis[3] = {"x", "y", "z"};
  PrintSplitAnswer out;
  std::vector<std::string> partNames;
  for (size_t i = 0; i < plan->pieces.size(); ++i) {
    const printsplit::Piece& pc = plan->pieces[i];
    partNames.push_back(prefix + "_" + std::to_string(i + 1));
    PrintSplitPiece piece;
    piece.index = i;
    piece.size_mm = Xyz(pc.Size());
    piece.bbox_min = Xyz(pc.min);
    piece.bbox_max = Xyz(pc.max);
    piece.volume_mm3 = pc.volume;
    piece.solids = pc.solids;
    piece.fits = pc.fits;
    piece.material = body->material;
    piece.orientation.bed_x = kAxis[pc.orientation[0]];
    piece.orientation.bed_y = kAxis[pc.orientation[1]];
    piece.orientation.up = kAxis[pc.orientation[2]];
    out.pieces.push_back(std::move(piece));
  }
  for (const printsplit::Cut& c : plan->cuts)
    out.cuts.push_back(PrintSplitCut{c.at, kAxis[c.axis]});
  out.part = srcName;
  out.body = body->name;
  out.bed_mm = Xyz(bed);
  out.automatic = plan->automatic;
  out.fits_whole = plan->fitsWhole;
  if (dryRun)
    return out;

  // Every name is checked before anything is made.
  for (const std::string& n : partNames)
    RequireFreshTabName(state, n);
  const std::string bodyName = body->name;
  const std::string material = body->material;
  const std::vector<printsplit::Piece> planned = plan->pieces;
  const uint64_t wasActive = state.parts[state.activePart].id;
  const auto add = [&](json fj) {
    // A fresh tab has room; asked all the same, as every add path asks.
    if (const std::string why = readctx::CheckFeatureRoom(*state.document, 1);
        !why.empty())
      throw std::runtime_error("split_for_printing: " + why);
    auto feature = FeatureFromJsonNamed(fj);
    if (auto* d = dynamic_cast<DerivedFeature*>(feature.get())) {
      ui::DerivedSource from;
      from.slotId = d->sourcePart;
      if (const std::string why = ui::PointDerivedAt(state, *d, from);
          !why.empty())
        throw std::runtime_error("split_for_printing: Derived: " + why);
    }
    state.commands->Execute(
        std::make_unique<AddFeatureCommand>(std::move(feature)),
        *state.document);
    const Feature* added =
        state.document->GetFeature(state.document->FeatureCount() - 1);
    if (!added->GetError().empty())
      throw std::runtime_error("split_for_printing: " + added->TypeName() +
                               " '" + added->GetName() +
                               "': " + added->GetError());
    return added->GetId();
  };
  // A piece whose feature fails to build refuses the call -- and a refused
  // call leaves nothing behind, so the tabs made before it go again and the
  // caller is put back on the tab they were on
  // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
  std::vector<uint64_t> made;
  const auto backToWhereItWas = [&] {
    for (size_t i = 0; i < state.parts.size(); ++i)
      if (state.parts[i].id == wasActive) {
        ui::SetActivePart(state, i);
        break;
      }
  };
  try {
    for (size_t i = 0; i < planned.size(); ++i) {
      const printsplit::Piece& pc = planned[i];
      const size_t slot = ui::AddPart(state, partNames[i]);
      made.push_back(state.parts[slot].id);
      out.pieces[i].part = partNames[i];
      out.pieces[i].part_id = state.parts[slot].id;
      const uint64_t derived = add({{"type", "Derived"},
                                    {"name", bodyName},
                                    {"source_part", srcId},
                                    {"body_names", {bodyName}},
                                    {"reference", false}});
      const glm::dvec3 size = pc.cellMax - pc.cellMin;
      const uint64_t box = add({{"type", "Box"},
                                {"name", "Piece cell"},
                                {"position", vec(pc.cellMin)},
                                {"width", size.x},
                                {"height", size.y},
                                {"depth", size.z}});
      json boolean = {{"type", "Boolean"},
                      {"name", "Piece " + std::to_string(i + 1)},
                      {"op", "intersect"},
                      {"target_id", derived},
                      {"tool_id", box}};
      if (!material.empty())
        boolean["material"] = material;
      add(boolean);
    }
  } catch (...) {
    backToWhereItWas();
    for (const uint64_t id : made)
      for (size_t s = 0; s < state.parts.size(); ++s)
        if (state.parts[s].id == id) {
          std::string why;
          (void)ui::DeletePart(state, s, &why);
          break;
        }
    backToWhereItWas();
    throw;
  }
  backToWhereItWas();
  return out;
}

// A reference image's `at` (its centre) and `origin` (its (0, 0) pixel
// corner) are two names for one placement; add and set take either, never
// both.
void RefuseTwoPlacements(const RpcParams& p) {
  if (p.contains("at") && p.contains("origin"))
    throw std::runtime_error(
        "pass `at` (the image's centre) or `origin` (its (0, 0) pixel "
        "corner), not both: they are two names for one placement");
}

// The creating feature of the body set_material / set_appearance address:
// exactly one of `feature_id` (the body's created_by), `body` (an index into
// get_state's bodies) or `body_name`. A name is resolved as every other
// RPC that takes body names resolves one (ResolvePartBodies), and must name
// ONE body: a name two bodies share is refused naming them, since writing
// either would be a guess, and an unknown name is refused listing the bodies
// there are. The write lands on the creating feature in every case, so a
// feature that made several bodies gets them all.
Feature* BodyOwnerFor(Document& doc, const RpcParams& p, const char* method,
                      size_t& index) {
  const int given = int(p.contains("feature_id")) + int(p.contains("body")) +
                    int(p.contains("body_name"));
  if (given != 1)
    throw std::runtime_error(
        std::string(method) +
        " needs exactly one of feature_id (the body's created_by from "
        "get_state/list_elements), body (an index into get_state's bodies) "
        "or body_name (a body's name, as get_state lists it)");
  if (p.contains("feature_id")) {
    const uint64_t id = p.at("feature_id").get<uint64_t>();
    Feature* f = doc.FindFeatureById(id, &index);
    if (!f)
      throw std::runtime_error(
          "no feature with id " + std::to_string(id) +
          " (must be a body's created_by — get_state lists bodies). "
          "Features here: " +
          FeatureCandidates(doc, false));
    // The write lands on the CREATING feature, and the material is stamped
    // from there (Document::Regenerate). A feature that creates no body -- a
    // cut, a fillet, a modelled thread, a sketch -- would take the slug and
    // change nothing: the clock's every body weighed null that way. Refused,
    // naming the feature that made the body it modifies.
    // A body's creator, or a feature it continues the material of (a
    // Boolean, a body pattern or mirror, a Split re-owns its source's body
    // and keeps the source's material: Feature::MaterialSource), counts.
    const auto& bodies = doc.GetBodies();
    const int self = static_cast<int>(index);
    for (const Body& b : bodies) {
      if (doc.OwnerIndex(b.createdBy) == self)
        return f;
      const Feature* c = doc.FindFeatureById(b.createdBy);
      for (size_t hops = 0; c != nullptr && hops <= doc.FeatureCount();
           hops++) {
        if (c->GetId() == id)
          return f;
        c = c->MaterialSource() ? doc.FindFeatureById(c->MaterialSource())
                                : nullptr;
      }
    }
    std::vector<std::string> modifies;
    for (const Body& b : bodies) {
      bool touched = false;
      for (const auto& [face, name] : b.elementMap.names) {
        const topo::ElementOrigin o = topo::DecodeElementName(name);
        if (o.madeBy == id ||
            std::find(o.modifiedBy.begin(), o.modifiedBy.end(), id) !=
                o.modifiedBy.end()) {
          touched = true;
          break;
        }
      }
      if (!touched)
        continue;
      const Feature* owner = doc.FindFeatureById(b.createdBy);
      const int ownerIdx = owner ? -1 : doc.OwnerIndex(b.createdBy);
      const Feature* named = owner           ? owner
                             : ownerIdx >= 0 ? doc.GetFeature(ownerIdx)
                                             : nullptr;
      modifies.push_back(
          "'" + b.name + "', made by feature_id " +
          std::to_string(named ? named->GetId() : b.createdBy) +
          (named ? " (" + named->TypeName() + " '" + named->GetName() + "')"
                 : std::string{}));
    }
    std::vector<std::string> made;
    for (size_t i = 0; i < bodies.size(); i++)
      made.push_back("#" + std::to_string(i) + " '" + bodies[i].name +
                     "' (created_by " + std::to_string(bodies[i].createdBy) +
                     ")");
    std::string why = std::string(method) + ": feature " + std::to_string(id) +
                      " (" + f->TypeName() + " '" + f->GetName() +
                      "') created no body, so " +
                      (std::string(method) == "set_appearance" ? "an appearance"
                                                               : "a material") +
                      " set on it would change nothing";
    if (!f->GetError().empty())
      why += " (it failed to build: " + f->GetError() + ")";
    if (!modifies.empty())
      why += ". It modifies " + KnownList(modifies) +
             ": pass that feature_id (a body's created_by), or the body or "
             "body_name";
    else
      why += ". Pass a body's created_by as feature_id, or body / "
             "body_name. Bodies here: " +
             (made.empty() ? std::string("none") : KnownList(made));
    throw std::runtime_error(why + "; the document is unchanged");
  }
  const auto& bodies = doc.GetBodies();
  uint64_t owner = 0;
  if (p.contains("body")) {
    const int body = IntParam(p.at("body"), "body");
    if (body < 0 || body >= static_cast<int>(bodies.size()))
      throw std::runtime_error(
          IndexError("body", body, bodies.size(), "get_state lists bodies"));
    owner = bodies[body].createdBy;
  } else {
    const json& name = p.at("body_name");
    if (!name.is_string())
      throw std::runtime_error("body_name is a body's name (a string, as "
                               "get_state lists it), not " +
                               name.dump());
    // Refuses a name no body has, listing those there are.
    const std::set<uint64_t> owners =
        ResolvePartBodies(doc, json::array({name}), "body_name");
    std::vector<std::string> matches;
    for (const Body& b : bodies)
      if (b.name == name.get<std::string>())
        matches.push_back("#" + std::to_string(&b - bodies.data()) +
                          " (created_by " + std::to_string(b.createdBy) + ")");
    if (matches.size() > 1)
      throw std::runtime_error(std::string(method) + ": " +
                               std::to_string(matches.size()) +
                               " bodies are named '" + name.get<std::string>() +
                               "': " + KnownList(matches) +
                               " — name one by feature_id or body instead");
    owner = *owners.begin();
  }
  // Add/Cut keep the original creator, so this reaches everything fused
  // into that body.
  Feature* f = doc.FindFeatureById(owner, &index);
  if (!f)
    throw std::runtime_error("body has no creating feature");
  return f;
}

// Body i's owner, found as set_material {body: i} finds it. The params
// hold a reference, so the object they read lives here.
Feature* BodyOwnerAt(Document& doc, size_t i, size_t& at) {
  const json body{{"body", static_cast<int>(i)}};
  return BodyOwnerFor(doc, RpcParams(body), "set_material", at);
}

} // namespace

namespace {

// An align_import best_fit, packed by the handler for ParkModelingRequest
// instead of computed: the fit to run on a job, and the commit to run on
// the frame when it lands.
struct OffFrameAlign {
  std::function<importalign::Result(const std::atomic<bool>&,
                                    std::atomic<double>&)>
      compute;
  std::function<AlignImportAnswer(ui::AppState&, const importalign::Result&,
                                  bool)>
      commit;
  std::string label;
};
thread_local OffFrameAlign* g_offFrameAlign = nullptr;

} // namespace

std::optional<json> HandleModelingRpc(ui::AppState& state, Document& document,
                                      const std::string& m,
                                      const RpcParams& p) {
  Document* doc = &document;
  if (m == "split_for_printing") {
    const PrintSplitAnswer out = SplitForPrinting(state, document, p);
    return remote::Answer(out);
  }
  if (m == "check_literals") {
    const CheckLiteralsAnswer out = CheckLiterals(state, document, p);
    return remote::Answer(out);
  }
  if (m == "extract_variables") {
    const ExtractVariablesAnswer out = ExtractVariables(state, document, p);
    return remote::Answer(out);
  }
  if (m == "select_feature") {
    // Select a feature by index or feature_id (-1 / 0 clears). Drives the
    // same Selection the feature tree sets, so Properties shows/edits it.
    if (p.contains("feature_id")) {
      const uint64_t id = p.at("feature_id").get<uint64_t>();
      if (id == 0) {
        state.selection.Clear();
      } else if (doc->FindFeatureById(id) == nullptr) {
        throw std::runtime_error("no such feature id");
      } else {
        ui::SelectFeature(state, id);
      }
      return remote::Answer(Done{});
    }
    int index = p.value("index", -1);
    if (index >= 0 && index >= static_cast<int>(doc->FeatureCount()))
      throw std::runtime_error("feature index out of range");
    if (index < 0)
      state.selection.Clear();
    else
      ui::SelectFeatureByIndex(state, static_cast<size_t>(index));
    return remote::Answer(Done{});
  }
  if (m == "accept_pending") {
    ui::AcceptPendingFeature(state);
    return remote::Answer(ProjectEdit{});
  }
  if (m == "cancel_pending") {
    ui::CancelPendingFeature(state);
    return remote::Answer(Done{});
  }
  if (m == "import_sketch") {
    ui::SketchImportRequest req;
    req.path = p.at("path").get<std::string>();
    req.sketchId = p.value("sketch_id", uint64_t{0});
    if (p.contains("plane")) {
      if (req.sketchId != 0)
        throw std::runtime_error("plane: a sketch_id already says where the "
                                 "drawing goes; give one or the other");
      req.plane = p.at("plane");
    }
    req.units = p.value("units", std::string{});
    if (p.contains("layers"))
      req.layers = p.at("layers").get<std::vector<std::string>>();
    if (p.contains("construction_layers"))
      req.constructionLayers =
          p.at("construction_layers").get<std::vector<std::string>>();
    req.keepOrigin = p.value("keep_origin", false);
    const auto preDigest = BodyDigestJson(*doc);
    const ui::SketchImportResult r = ui::ImportSketch(state, req);
    SketchImportAnswer out;
    out.sketch_id = r.sketchId;
    out.entity_ids.assign(r.entityIds.begin(), r.entityIds.end());
    out.imported = SketchImportCountsOf(r.imported);
    out.not_imported = r.notImported;
    out.units.unit = r.unit;
    out.units.source = r.unitSource;
    for (const glm::dvec2& e : r.openEnds)
      out.open_ends.push_back({e.x, e.y});
    out.regen = RegenSummaryOf(*doc);
    out.digest = DigestOf(preDigest, *doc);
    if (r.recentred)
      out.recentred_by =
          std::array<double, 2>{r.recentredBy.x, r.recentredBy.y};
    if (!r.notes.empty())
      out.notes = r.notes;
    return remote::Answer(out);
  }
  if (m == "add_feature") {
    auto fj = p.at("feature");
    remote::RefuseReportedKeys(fj);
    // A part holds at most kMaxPartFeatures, so the app never writes one it
    // cannot open (a primitive adds its sketch too).
    const bool twoFeatures =
        fj.is_object() &&
        primitive::KindFromName(fj.value("type", std::string{})).has_value();
    if (const std::string why =
            readctx::CheckFeatureRoom(*doc, twoFeatures ? 2 : 1);
        !why.empty())
      throw std::runtime_error(why);
    if (fj.is_object() &&
        primitive::KindFromName(fj.value("type", std::string{})))
      return remote::Answer(AddPrimitive(state, *doc, fj));
    // A template instance names a template of the project's library and
    // gives every value (docs/modeling/templates.md#rpcs).
    if (fj.is_object() && fj.value("type", std::string{}) == "Template")
      return remote::Answer(AddTemplateFeature(state, *doc, fj));
    // A Derived's configuration may be NAMED ("pawn"); the feature stores
    // the id, which survives a rename. An unknown name is refused with the
    // ones the source has, never read as "whichever is active".
    if (fj.is_object() && fj.value("type", std::string{}) == "Derived" &&
        fj.contains("configuration") && fj.at("configuration").is_string()) {
      const std::string want = fj.at("configuration").get<std::string>();
      const Document* src =
          ui::PartDocById(state, fj.value("source_part", uint64_t{0}));
      if (src == nullptr)
        throw std::runtime_error("Derived: configuration '" + want +
                                 "' names a configuration of source_part, "
                                 "which is not a part of this project");
      uint64_t id = 0;
      std::string known;
      if (const Configuration* c = UniqueNamed(
              src->GetConfigurations(), want, "Derived: configuration",
              [](const Configuration& x) -> const std::string& {
                return x.name;
              },
              [](const Configuration& x) { return x.id; }))
        id = c->id;
      for (const Configuration& c : src->GetConfigurations())
        known += (known.empty() ? "" : ", ") + c.name;
      if (id == 0)
        throw std::runtime_error(
            "Derived: the source part has no configuration '" + want +
            "' (it has: " + (known.empty() ? std::string("none") : known) +
            ")");
      fj["configuration"] = id;
    }
    const std::optional<ElementsResolved> resolved =
        ResolveQueryField(state, *doc, fj, std::nullopt);
    ImportRepresentationDefault(state, fj);
    ResolveHolePatternFrame(*doc, fj);
    ResolveDatumPointFrames(*doc, fj);
    ResolveAnchorNames(*doc, fj);
    const std::vector<FollowedName> followed = FollowModifiedNames(*doc, fj);
    const std::vector<size_t> uncounted =
        CheckPickCounts(*doc, fj, std::nullopt);
    auto feature = FeatureFromJsonNamed(fj);
    RejectUnknownFeatureFields(fj, *feature);
    // A pick sent without its count is recorded by the feature's first
    // regeneration, on the input it sees -- this call's, also in a batch.
    UncountPicks(*feature, uncounted);
    // The GUI refuses a tool with missing inputs; the script API used to
    // accept one and commit a feature that does nothing (a fillet with no
    // edges regenerates happily). Same rule, both surfaces.
    // A Derived arrives without its snapshot (the request names a source;
    // the copy is taken here, through the project): refuses a part that is
    // not loaded, the part itself, and a cycle — in words naming the parts
    // that ARE there (docs/modeling/derived.md).
    if (auto* d = dynamic_cast<DerivedFeature*>(feature.get())) {
      ui::DerivedSource src;
      src.slotId = d->sourcePart;
      if (const std::string why = ui::PointDerivedAt(state, *d, src);
          !why.empty())
        throw std::runtime_error("Derived: " + why);
    }
    // A swept volume likewise: its motion is taken from the assembly here
    // (docs/assemblies/README.md#swept-volumes), a study run when its
    // stored result is not current.
    if (auto* sv = dynamic_cast<SweptVolumeFeature*>(feature.get())) {
      if (fj.contains("snapshot"))
        throw std::runtime_error(
            "SweptVolume: `snapshot` is what the app takes from the "
            "assembly, not an input: leave it out");
      if (const std::string why = ui::TakeSweep(state, *sv, *doc); !why.empty())
        throw std::runtime_error("SweptVolume: " + why +
                                 ". The document is unchanged");
    }
    // A hole-pattern copy likewise: the handler takes the source's holes
    // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
    if (auto* hp = dynamic_cast<HolePatternFeature*>(feature.get());
        hp != nullptr && hp->copy) {
      if (const std::string why =
              ui::PointPatternAt(state, *hp, hp->sourcePart, hp->sourcePattern);
          !why.empty())
        throw std::runtime_error("HolePattern copy refused: " + why +
                                 ". The document is unchanged");
    }
    RefuseThread(*feature);
    RefuseLargeMeshImport(*feature);
    if (const std::string why = feature->WhyIncomplete(); !why.empty()) {
      throw std::runtime_error(feature->TypeName() + " is incomplete: " + why);
    }
    const bool reduce = ReduceRequested(p, *doc, *feature, "add_feature");
    RefuseOnInput(*doc, *feature, std::nullopt);
    std::optional<FitReduced> reduced;
    if (reduce)
      reduced = ReduceToFit(*doc, *feature, std::nullopt);
    else
      RefuseFailingDirectEdit(*doc, *feature, std::nullopt);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<AddFeatureCommand>(std::move(feature)), *doc);
    const size_t index = doc->FeatureCount() - 1;
    // Return the id the document actually assigned, so callers reference it
    // (a downstream extrude names its sketch by id) without guessing.
    FeatureAdded resp;
    resp.index = index;
    resp.id = doc->GetFeature(index)->GetId();
    // A name read before a later feature modified its element, followed to
    // the element it became: said in the call that did it.
    if (!followed.empty())
      resp.followed = followed;
    // For sketches, also return the stable entity ids assigned on load (clients
    // send entities without ids and reference these in add_constraint).
    if (auto* sk = dynamic_cast<const SketchFeature*>(doc->GetFeature(index))) {
      std::vector<uint64_t>& ids = resp.entity_ids.emplace();
      for (const auto& e : sk->entities)
        ids.push_back(sketch::EntityId(e));
    }
    // An import is CENTRED unless it was told not to be. Say by how much, in
    // the call that did it: a caller who baked file coordinates on purpose
    // otherwise discovers the move by measuring, and reads the result as an
    // interference rather than a placement.
    if (auto* imp = dynamic_cast<const ImportFeature*>(doc->GetFeature(index));
        imp != nullptr) {
      if (imp->Shift() != glm::dvec3(0.0))
        resp.recentred_by = Xyz(imp->Shift());
      // Which axis was up, and how the import knows (auto reads the header).
      resp.up_axis = UpAxisOf(imp->UpApplied());
      if (!imp->placement.IsIdentity()) {
        resp.placement = PlacementOf(imp->placement);
        resp.scale = imp->placement.scale;
      }
      // What a mesh became, in the call that made it.
      resp.recognition = RecognitionOf(*imp);
    }
    // A worm or a wheel, a cam profile, a cradle (its clearance and
    // resolution, docs/modeling/README.md#cradle), a mesh boolean, a hull or
    // a snap hook (docs/modeling/README.md#snap-hook) says what it built, in
    // the call that built it.
    resp.report = remote::FeatureReportOf(*doc->GetFeature(index));
    // A Thread on a PRINTED part says, in the call that made it, what the
    // print wants it modelled at (docs/tolerances/README.md#printed-parts) —
    // the basic profile it cuts prints tight.
    if (auto* th = dynamic_cast<const ThreadFeature*>(doc->GetFeature(index)))
      if (const auto r = ui::PrintedThreadFor(*doc, *th))
        resp.print = PrintedThreadOf(*r);
    SetRegen(resp, doc, preDigest);
    resp.reduced = reduced;
    resp.resolved = resolved;
    return remote::Answer(resp);
  }
  if (m == "update_derived") {
    const auto preDigest = BodyDigestJson(*doc);
    DerivedUpdated resp;
    if (p.value("all", false)) {
      // One undo step for them all; `updated` lists exactly the ones taken
      // and `skipped` each one that was not, with its reason.
      std::vector<uint64_t> ids;
      std::vector<std::string> skipped;
      ui::UpdateAllDerived(state, ids, skipped);
      if (ids.empty() && !skipped.empty())
        throw std::runtime_error(skipped.front());
      resp.updated = ids;
      SetRegen(resp, doc, preDigest);
      if (!skipped.empty())
        resp.skipped = skipped;
      return remote::Answer(resp);
    }
    uint64_t id = 0;
    if (p.contains("feature_id")) {
      id = p.at("feature_id").get<uint64_t>();
    } else if (p.contains("index")) {
      const size_t index = p.at("index").get<size_t>();
      Feature* f = doc->GetFeature(index);
      if (!f)
        throw std::runtime_error(IndexError(
            "feature", index, doc->FeatureCount(), "get_state lists features"));
      id = f->GetId();
    } else {
      throw std::runtime_error(
          "pass {feature_id} or {index} of a Derived feature, or {all: true}");
    }
    if (const std::string why = ui::UpdateDerived(state, id); !why.empty())
      throw std::runtime_error(why);
    resp.updated.push_back(id);
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "set_derived_follow") {
    const uint64_t id = p.at("feature_id").get<uint64_t>();
    if (!p.at("follow").is_boolean())
      throw std::runtime_error("set_derived_follow: follow is true or false");
    const bool follow = p.at("follow").get<bool>();
    const auto preDigest = BodyDigestJson(*doc);
    if (const std::string why = ui::SetDerivedFollow(state, id, follow);
        !why.empty())
      throw std::runtime_error(why);
    PartEdit resp;
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "derive_occurrence") {
    if (!state.inContext.assemblySlotId)
      throw std::runtime_error(
          "derive_occurrence works during an in-context edit — open the "
          "assembly and call edit_in_context {occurrence} first; from a plain "
          "part tab use add_feature {type: Derived, source_part}");
    const uint64_t occ = p.at("occurrence").get<uint64_t>();
    const ui::DerivedSource* pick = nullptr;
    std::string neighbours;
    const std::vector<ui::DerivedSource> candidates =
        ui::DerivedSourceCandidates(state);
    for (const ui::DerivedSource& c : candidates) {
      if (c.occurrenceId == 0)
        continue;
      neighbours += (neighbours.empty() ? "" : ", ") + c.name + " (" +
                    std::to_string(c.occurrenceId) + ")";
      if (c.occurrenceId == occ && pick == nullptr)
        pick = &c;
    }
    if (pick == nullptr)
      throw std::runtime_error("occurrence " + std::to_string(occ) +
                               " is not a neighbour of the part being edited" +
                               (neighbours.empty()
                                    ? " (there are none)"
                                    : "; the neighbours are: " + neighbours));
    if (const std::string why = readctx::CheckFeatureRoom(*doc, 1);
        !why.empty())
      throw std::runtime_error(why);
    auto d = std::make_unique<DerivedFeature>(
        p.value("name", pick->name + " (derived)"), 0);
    d->reference = p.value("reference", true);
    if (p.contains("bodies"))
      d->bodies = p.at("bodies").get<std::vector<uint64_t>>();
    if (p.contains("body_names"))
      d->bodyNames = p.at("body_names").get<std::vector<std::string>>();
    if (const std::string why = ui::PointDerivedAt(state, *d, *pick);
        !why.empty())
      throw std::runtime_error("Derived: " + why);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(std::make_unique<AddFeatureCommand>(std::move(d)),
                            *doc);
    FeaturePlaced resp;
    resp.index = doc->FeatureCount() - 1;
    resp.id = doc->GetFeature(resp.index)->GetId();
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "derive_pattern") {
    // docs/modeling/holes-and-threads.md#a-copy-from-another-part
    if (!state.inContext.assemblySlotId)
      throw std::runtime_error(
          "derive_pattern works during an in-context edit -- open the "
          "assembly and call edit_in_context {occurrence} first; from a plain "
          "part tab use add_feature {type: HolePattern, source: {part, "
          "pattern}, anchor, origin_mm, rotation_deg}");
    const uint64_t occ = p.at("occurrence").get<uint64_t>();
    const uint64_t pattern = p.at("pattern").get<uint64_t>();
    const json& fj = p.at("face");
    if (!fj.is_object() || !fj.contains("feature_id") ||
        !fj.contains("element") || !fj.at("element").is_string())
      throw std::runtime_error("derive_pattern: face is {feature_id, element}, "
                               "a flat face of the part being edited");
    const ElementRef face{fj.at("feature_id").get<uint64_t>(),
                          fj.at("element").get<std::string>()};
    std::vector<const ui::PatternSource*> matches;
    std::string neighbours, patterns;
    const std::vector<ui::PatternSource> candidates =
        ui::PatternSourceCandidates(state);
    std::set<uint64_t> named;
    for (const ui::PatternSource& c : candidates) {
      if (named.insert(c.occurrenceId).second)
        neighbours += (neighbours.empty() ? "" : ", ") + c.partName + " (" +
                      std::to_string(c.occurrenceId) + ")";
      if (c.occurrenceId != occ)
        continue;
      patterns += (patterns.empty() ? "" : ", ") + c.patternName + " (" +
                  std::to_string(c.patternId) + " in " + c.partName + ")";
      if (c.patternId == pattern)
        matches.push_back(&c);
    }
    if (matches.empty()) {
      if (patterns.empty())
        throw std::runtime_error(
            "occurrence " + std::to_string(occ) +
            " is not a neighbour with a hole pattern of the part being "
            "edited" +
            (neighbours.empty()
                 ? " (no neighbour has one)"
                 : "; the neighbours with patterns are: " + neighbours));
      throw std::runtime_error(
          "occurrence " + std::to_string(occ) + " has no hole pattern " +
          std::to_string(pattern) + "; its patterns are: " + patterns);
    }
    if (matches.size() > 1) {
      std::string which;
      for (const ui::PatternSource* c : matches)
        which += (which.empty() ? "" : ", ") + c->partName;
      throw std::runtime_error("pattern " + std::to_string(pattern) +
                               " names a pattern in more than one part of "
                               "occurrence " +
                               std::to_string(occ) + " (" + which +
                               "): edit in context next to the part itself");
    }
    if (const std::string why = readctx::CheckFeatureRoom(*doc, 1);
        !why.empty())
      throw std::runtime_error(why);
    auto hp = std::make_unique<HolePatternFeature>(
        p.value("name", matches.front()->patternName + " from " +
                            matches.front()->partName));
    if (const std::string why =
            ui::PatternFromPlacement(state, *matches.front(), face, *hp);
        !why.empty())
      throw std::runtime_error("derive_pattern refused: " + why +
                               ". The document is unchanged");
    RefuseFailingDirectEdit(*doc, *hp, std::nullopt);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(std::make_unique<AddFeatureCommand>(std::move(hp)),
                            *doc);
    FeaturePlaced resp;
    resp.index = doc->FeatureCount() - 1;
    resp.id = doc->GetFeature(resp.index)->GetId();
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "modify_feature") {
    // `feature_id` as well as `index`, because an id is what everything else
    // hands you and turning one into a position cost a get_state round trip.
    // NOT `id`: `feature.id` inside the spec already means the feature's own
    // IDENTITY, and two readings of one word beside each other would be worse
    // than the round trip
    // (generators/README.md#single-cylinder-and-air-cooled-engines).
    size_t index = 0;
    if (p.contains("feature_id")) {
      const uint64_t fid = p.at("feature_id").get<uint64_t>();
      bool found = false;
      for (size_t i = 0; i < doc->FeatureCount(); i++)
        if (doc->GetFeature(i)->GetId() == fid) {
          index = i;
          found = true;
          break;
        }
      if (!found)
        throw std::runtime_error(
            "no feature with id " + std::to_string(fid) +
            " — get_state lists every feature with its id and index");
    } else if (p.contains("index")) {
      index = p.at("index").get<size_t>();
    } else {
      throw std::runtime_error(
          "modify_feature needs the feature to change: `feature_id` (what "
          "every other call hands you) or `index` (its position in the tree)");
    }
    Feature* feature = doc->GetFeature(index);
    if (!feature)
      throw std::runtime_error(IndexError("feature", index, doc->FeatureCount(),
                                          "get_state lists features with "
                                          "their indices"));
    // A REPLACEMENT, not a patch, and it has to say so itself. A partial
    // feature — {"depth": 20} — used to reach FeatureFromJson and come back
    // as `[json.exception.out_of_range.403] key 'type' not found`, which is
    // an nlohmann internal rather than a refusal that names what is wanted.
    if (!p.at("feature").is_object() || !p.at("feature").contains("type"))
      throw std::runtime_error(
          "modify_feature REPLACES the whole feature, so `feature` must be a "
          "complete spec including its `type` — not just the fields you want "
          "changed. Read the feature out of get_state, change what you want "
          "and send it back; describe feature_types[] lists the fields each "
          "type takes.");
    RefusePrimitiveSpec(p.at("feature"));
    // A replacement that does not mention the name keeps it, as one without
    // an `id` keeps the feature's identity (Document::ReplaceFeature): mates
    // name a part's frames, and a name is how a script finds a feature
    // again. It was stored without one and the file reader, which requires
    // it, answered `[json.exception.out_of_range.403] key 'name' not found`.
    auto spec = p.at("feature");
    // get_state's reports sent back unchanged are dropped; changed, refused
    // (docs/scripting/rpc.md#a-row-sent-back).
    remote::TakeReportedEcho(state, *doc, index, spec);
    if (!spec.contains("name"))
      spec["name"] = feature->GetName();
    // What its own calls set on the body -- set_material, set_mass_override,
    // set_appearance -- is kept the same way, for a feature of the same
    // type: a Pipe resized by a spec that never mentioned its material came
    // back Default, and a beam study then refused it for want of stiffness
    // data. The default left in place of a value nobody named is the
    // substitute docs/scripting/rpc.md#modify-keeps-what-it-does-not-name
    // rules out; naming the key still changes it.
    if (spec.value("type", std::string{}) == feature->TypeName()) {
      const auto held = DocumentIO::FeatureToJson(*feature);
      for (const char* key :
           {"material", "mass_override", "appearance", "face_appearance"})
        if (!spec.contains(key) && held.contains(key))
          spec[key] = held.at(key);
    }
    const std::optional<ElementsResolved> resolved =
        ResolveQueryField(state, *doc, spec, index);
    ResolveHolePatternFrame(*doc, spec);
    ResolveDatumPointFrames(*doc, spec);
    ResolveAnchorNames(*doc, spec);
    CheckPickCounts(*doc, spec, index);
    std::optional<FitReduced> reduced;
    // Build a throwaway from the request first: validates the JSON AND lets
    // the round-trip unknown-field check run before anything is committed.
    {
      const auto probe = FeatureFromJsonNamed(spec);
      RejectUnknownFeatureFields(spec, *probe);
      // A hole-pattern copy sent without its snapshot, or naming another
      // source than the one it holds, is taken through the project here; one
      // sent back as get_state gave it keeps what it holds.
      if (auto* hp = dynamic_cast<HolePatternFeature*>(probe.get());
          hp != nullptr && hp->copy) {
        const auto* was = dynamic_cast<const HolePatternFeature*>(feature);
        const bool sameSource = was != nullptr && was->copy &&
                                was->sourcePart == hp->sourcePart &&
                                was->sourcePattern == hp->sourcePattern;
        if (!spec.contains("snapshot") || !sameSource) {
          if (const std::string why = ui::PointPatternAt(
                  state, *hp, hp->sourcePart, hp->sourcePattern);
              !why.empty())
            throw std::runtime_error("HolePattern copy refused: " + why +
                                     ". The document is unchanged");
          spec["snapshot"] = DocumentIO::FeatureToJson(*hp).at("snapshot");
          spec["source_name"] = hp->sourceName;
        }
      }
      // A swept volume is taken again from its assembly when what it sweeps
      // changed, or when it is sent without its snapshot; sent back as
      // get_state gave it, it keeps what it holds.
      if (auto* sv = dynamic_cast<SweptVolumeFeature*>(probe.get())) {
        const auto* was = dynamic_cast<const SweptVolumeFeature*>(feature);
        const bool same = was != nullptr && was->assembly == sv->assembly &&
                          was->studies == sv->studies && was->of == sv->of &&
                          was->frame == sv->frame;
        if (!spec.contains("snapshot") || !same) {
          if (const std::string why = ui::TakeSweep(state, *sv, *doc);
              !why.empty())
            throw std::runtime_error("SweptVolume: " + why +
                                     ". The document is unchanged");
          spec["snapshot"] = DocumentIO::FeatureToJson(*sv).at("snapshot");
        }
      }
      RefuseThread(*probe);
      // A new file only: an import already past the limit (imported with
      // the override) keeps its other edits.
      const auto* was = dynamic_cast<const ImportFeature*>(feature);
      const auto* now = dynamic_cast<const ImportFeature*>(probe.get());
      if (now != nullptr && (was == nullptr || was->path != now->path))
        RefuseLargeMeshImport(*probe);
      if (now != nullptr && was != nullptr)
        RefuseReferencedRepresentationChange(*doc, *was, *now);
      const bool reduce = ReduceRequested(p, *doc, *probe, "modify_feature");
      // The feature it replaces is its place in the history: what names a
      // later feature (a datum's point on a Frame after it) is refused.
      probe->SetId(feature->GetId());
      RefuseOnInput(*doc, *probe, index);
      if (reduce) {
        reduced = ReduceToFit(*doc, *probe, index);
        // The size built is the size stored.
        if (reduced)
          spec[reduced->param] =
              reduced->built_mm ? *reduced->built_mm : *reduced->built_deg;
      } else {
        RefuseFailingDirectEdit(*doc, *probe, index);
      }
    }
    auto before = DocumentIO::FeatureToJson(*feature);
    auto after = spec;
    // Stored, and read back by the command: without get_state's envelope.
    for (const char* k : DocumentIO::kFeatureEnvelopeKeys)
      after.erase(k);
    // A sketch whose dimension VALUE changed is re-solved here, so the
    // geometry follows the number. A sketch with literal dimensions is not
    // re-solved at regeneration (only expression-driven ones are), so a
    // changed `value` used to be stored beside geometry that ignored it --
    // and a primitive's size is exactly such a dimension
    // (docs/modeling/README.md#primitives).
    if (const auto* oldSk = dynamic_cast<const SketchFeature*>(feature)) {
      auto built = FeatureFromJsonNamed(after);
      auto* newSk = dynamic_cast<SketchFeature*>(built.get());
      // Each changed dimension steps from what the geometry it is sent
      // with measures (so a flip of the refs reads as one) to its new
      // value, and an edit that would turn the sketch over is refused
      // (docs/sketching/README.md#solving).
      //
      // A driven dimension's value is a measure, not an input, so it changes
      // nothing; one made DRIVING is judged as an addition is, and refused
      // when it would over-constrain the sketch
      // (docs/sketching/README.md#constraints).
      std::vector<sketch::ValueChange> changes;
      const bool sameList = newSk != nullptr && newSk->constraints.size() ==
                                                    oldSk->constraints.size();
      bool madeDriving = false;
      if (sameList)
        for (size_t c = 0; c < newSk->constraints.size(); c++) {
          const sketch::Constraint& nc = newSk->constraints[c];
          const sketch::Constraint& oc = oldSk->constraints[c];
          if (!sketch::IsDimension(nc.kind) || nc.driven)
            continue;
          const auto from = sketch::MeasureDimension(*newSk, c);
          if (oc.driven) {
            madeDriving = true;
            if (from && nc.value != *from)
              changes.push_back({c, *from, nc.value});
          } else if (nc.value != oc.value) {
            changes.push_back({c, from.value_or(oc.value), nc.value});
          }
        }
      if (madeDriving) {
        // Judged at the measured values, so only the switch is judged; the
        // value change is the edit below.
        newSk->plane = oldSk->plane;
        SketchFeature was = *newSk, now = *newSk;
        for (size_t c = 0; c < now.constraints.size(); c++) {
          if (!oldSk->constraints[c].driven || now.constraints[c].driven)
            continue;
          was.constraints[c].driven = true;
          now.constraints[c].value = sketch::MeasureDimension(now, c).value_or(
              now.constraints[c].value);
        }
        const sketch::AddVerdict v = sketch::JudgeAddition(was, now);
        if (!v.accepted)
          throw std::runtime_error((v.unsupported != SIZE_MAX
                                        ? v.reason
                                        : "a dimension made driving would "
                                          "over-constrain the sketch: " +
                                              v.reason) +
                                   "; the document is unchanged");
      }
      if (!changes.empty()) {
        newSk->plane = oldSk->plane; // the resolved plane, for the solve
        sketch::Solver solver;
        solver.Load(*newSk);
        const sketch::EditOutcome r = solver.SolveValueEdit(changes);
        if (!r.Accepted())
          throw std::runtime_error(r.refusal + "; the document is unchanged");
        solver.WriteBack(newSk->entities);
        const auto solved = DocumentIO::FeatureToJson(*newSk);
        after["entities"] = solved.at("entities");
      }
    }
    const auto preDigest = BodyDigestJson(*doc);
    if (!state.commands->Execute(
            std::make_unique<ModifyFeatureCommand>(index, before, after),
            *doc)) {
      throw std::runtime_error(
          "modify failed — the replacement feature did not apply and the "
          "document is unchanged (its regeneration failed where the original "
          "succeeded). Check the JSON against describe feature_types[].params");
    }
    FeatureModified resp;
    SetRegen(resp, doc, preDigest);
    if (auto* th = dynamic_cast<const ThreadFeature*>(doc->GetFeature(index)))
      if (const auto r = ui::PrintedThreadFor(*doc, *th))
        resp.print = PrintedThreadOf(*r);
    // An edited snap hook says what it now is, as an added one does.
    if (auto* h = dynamic_cast<const SnapHookFeature*>(doc->GetFeature(index)))
      if (auto rep = remote::FeatureReportOf(*h))
        resp.report = std::get<SnapHookReport>(*rep);
    resp.reduced = reduced;
    resp.resolved = resolved;
    return remote::Answer(resp);
  }
  if (m == "align_import") {
    // Every input is read and checked before anything changes: a refused
    // call changes nothing.
    const uint64_t fid = p.at("feature_id").get<uint64_t>();
    size_t index = 0;
    Feature* feature = doc->FindFeatureById(fid, &index);
    if (feature == nullptr)
      throw std::runtime_error(
          "no feature with id " + std::to_string(fid) +
          " — get_state lists every feature with its id and index");
    auto* imp = dynamic_cast<ImportFeature*>(feature);
    if (imp == nullptr)
      throw std::runtime_error(
          "feature " + std::to_string(fid) + " ('" + feature->GetName() +
          "') is a " + feature->TypeName() +
          ", not an Import: align_import places an imported file");
    const json& modeJson = p.at("mode");
    const std::optional<importalign::Mode> mode =
        modeJson.is_string()
            ? importalign::ModeFromString(modeJson.get<std::string>())
            : std::nullopt;
    if (!mode)
      throw std::runtime_error("mode: unknown " + modeJson.dump() +
                               ". Accepted: " + importalign::AcceptedModes());
    importalign::Request request;
    request.mode = *mode;
    const bool bestFit = *mode == importalign::Mode::BestFit;
    const auto point = [](const json& v, const std::string& what) {
      if (!v.is_array() || v.size() != 3 || !v[0].is_number() ||
          !v[1].is_number() || !v[2].is_number())
        throw std::runtime_error(what + " is [x, y, z] in mm, not " + v.dump());
      return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    const char* modeName = importalign::ToString(*mode);
    const auto takesNone = [&](const char* key, const char* whose) {
      if (p.contains(key))
        throw std::runtime_error(std::string(key) + " is " + whose + "; " +
                                 modeName + " takes none");
    };
    if (p.contains("point_mm")) {
      if (*mode != importalign::Mode::Floor)
        throw std::runtime_error(
            std::string("point_mm is floor's; ") + modeName + " takes " +
            (*mode == importalign::Mode::Principal || bestFit ? "no points"
                                                              : "points_mm"));
      request.pointsMm.push_back(point(p.at("point_mm"), "point_mm"));
    }
    if (p.contains("points_mm")) {
      if (*mode == importalign::Mode::Floor ||
          *mode == importalign::Mode::Principal || bestFit)
        throw std::runtime_error(
            std::string("points_mm is for three_points "
                        "and scale; ") +
            modeName + " takes " +
            (*mode == importalign::Mode::Floor ? "one point_mm"
             : bestFit ? "pairs_mm, three [on the import, on the body] pairs"
                       : "no points"));
      const json& pts = p.at("points_mm");
      if (!pts.is_array())
        throw std::runtime_error("points_mm is a list of [x, y, z] points, "
                                 "not " +
                                 pts.dump());
      for (size_t i = 0; i < pts.size(); i++)
        request.pointsMm.push_back(
            point(pts[i], "points_mm[" + std::to_string(i) + "]"));
    }
    if (p.contains("distance_mm")) {
      if (*mode != importalign::Mode::Scale)
        throw std::runtime_error(std::string("distance_mm is scale's; ") +
                                 modeName + " takes none");
      if (!p.at("distance_mm").is_number())
        throw std::runtime_error("distance_mm is a number of mm");
      request.distanceMm = p.at("distance_mm").get<double>();
    }
    if (p.contains("tolerance_mm")) {
      if (*mode != importalign::Mode::Floor)
        throw std::runtime_error(std::string("tolerance_mm is floor's; ") +
                                 modeName + " takes none");
      if (!p.at("tolerance_mm").is_number())
        throw std::runtime_error("tolerance_mm is a number of mm");
      request.toleranceMm = p.at("tolerance_mm").get<double>();
    }
    std::vector<const Body*> ontoBodies;
    std::string ontoName;
    if (!bestFit) {
      takesNone("onto", "best_fit's");
      takesNone("pairs_mm", "best_fit's");
      takesNone("region", "best_fit's");
    } else {
      if (!p.contains("onto"))
        throw std::runtime_error(
            "best_fit takes onto: the feature_id of the body to lay the "
            "import onto (get_state lists each body with created_by)");
      const json& ontoJson = p.at("onto");
      if (!ontoJson.is_number_unsigned())
        throw std::runtime_error("onto is the feature_id (an integer) of the "
                                 "body to lay the import onto, not " +
                                 ontoJson.dump());
      const uint64_t ontoId = ontoJson.get<uint64_t>();
      if (ontoId == fid)
        throw std::runtime_error(
            "onto " + std::to_string(ontoId) + " is the import itself ('" +
            imp->GetName() +
            "'): a best fit lays it onto ANOTHER body -- a part's, or an "
            "earlier scan's");
      const Feature* ontoFeature = doc->FindFeatureById(ontoId);
      if (ontoFeature == nullptr)
        throw std::runtime_error(
            "onto: no feature with id " + std::to_string(ontoId) +
            " — get_state lists every body with the feature that made it "
            "(created_by)");
      for (const Body& body : doc->GetBodies())
        if (body.createdBy == ontoId)
          ontoBodies.push_back(&body);
      if (ontoBodies.empty())
        throw std::runtime_error(
            "onto " + std::to_string(ontoId) + " ('" + ontoFeature->GetName() +
            "', a " + ontoFeature->TypeName() +
            ") made no body to lay the import onto: name the feature that "
            "made the body (get_state's created_by)");
      ontoName = ontoFeature->GetName();
      if (p.contains("pairs_mm")) {
        const json& pairs = p.at("pairs_mm");
        if (!pairs.is_array())
          throw std::runtime_error("pairs_mm is three pairs [[on the import "
                                   "[x, y, z], on the body [x, y, z]], ...], "
                                   "not " +
                                   pairs.dump());
        for (size_t i = 0; i < pairs.size(); i++) {
          const std::string what = "pairs_mm[" + std::to_string(i) + "]";
          if (!pairs[i].is_array() || pairs[i].size() != 2)
            throw std::runtime_error(what +
                                     " is a pair [on the import [x, y, z], on "
                                     "the body [x, y, z]], not " +
                                     pairs[i].dump());
          request.pairsMm.push_back({point(pairs[i][0], what + "[0]"),
                                     point(pairs[i][1], what + "[1]")});
        }
      }
      if (p.contains("region")) {
        const json& region = p.at("region");
        if (!region.is_object())
          throw std::runtime_error("region is {feature_id, point_mm, "
                                   "radius_mm}, not " +
                                   region.dump());
        for (const auto& [key, value] : region.items())
          if (key != "feature_id" && key != "point_mm" && key != "radius_mm")
            throw std::runtime_error("region: unknown key '" + key +
                                     "'. Accepted: feature_id, point_mm, "
                                     "radius_mm");
        if (!region.contains("feature_id") || !region.contains("point_mm") ||
            !region.contains("radius_mm"))
          throw std::runtime_error("region takes all of feature_id (the "
                                   "import's or onto's), point_mm and "
                                   "radius_mm");
        if (!region.at("feature_id").is_number_unsigned())
          throw std::runtime_error("region: feature_id is an integer");
        const uint64_t on = region.at("feature_id").get<uint64_t>();
        if (on != fid && on != ontoId)
          throw std::runtime_error("region: feature_id " + std::to_string(on) +
                                   " is neither the import (" +
                                   std::to_string(fid) + ") nor onto (" +
                                   std::to_string(ontoId) +
                                   "): a region is a patch of one of the two");
        if (!region.at("radius_mm").is_number())
          throw std::runtime_error("region: radius_mm is a number of mm");
        request.region = importalign::Request::Region{
            on == fid, point(region.at("point_mm"), "region: point_mm"),
            region.at("radius_mm").get<double>()};
      }
    }
    importalign::CheckRequest(request);
    // The reply's echo of what was asked, and the commit both paths share.
    AlignImportAnswer echo{};
    echo.feature_id = fid;
    echo.mode = modeName;
    for (const auto& [key, member] :
         {std::pair{"point_mm", &AlignImportAnswer::point_mm},
          std::pair{"points_mm", &AlignImportAnswer::points_mm},
          std::pair{"onto", &AlignImportAnswer::onto},
          std::pair{"pairs_mm", &AlignImportAnswer::pairs_mm},
          std::pair{"region", &AlignImportAnswer::region}})
      if (p.contains(key))
        echo.*member = remote::AnyValue{p.at(key)};
    if (p.contains("distance_mm"))
      echo.distance_mm = request.distanceMm;
    if (p.contains("tolerance_mm"))
      echo.tolerance_mm = *request.toleranceMm;
    const importplace::Placement current = imp->placement;
    Document* const asked = doc;
    // Which part, and how far edited: the fit is of the triangles gathered
    // now, so a parked one lands only on the part as it stands now.
    const uint64_t instance = doc->InstanceId(), stamp = doc->SaveStamp();
    // `parked`: the fit ran on a job, and the document may have moved on
    // since it was asked.
    const auto commit = [fid, echo, current, asked, instance, stamp](
                            ui::AppState& state,
                            const importalign::Result& aligned, bool parked) {
      const char* const mode = echo.mode.c_str();
      if (aligned.cancelled)
        throw std::runtime_error(std::string("align_import ") + mode +
                                 ": cancelled; the document is unchanged");
      Document* const target =
          !parked ? asked
          : state.document != nullptr &&
                  state.document->InstanceId() == instance &&
                  state.document->SaveStamp() == stamp
              ? state.document.get()
              : nullptr;
      size_t at = 0;
      auto* now =
          target != nullptr
              ? dynamic_cast<ImportFeature*>(target->FindFeatureById(fid, &at))
              : nullptr;
      if (now == nullptr || !(now->placement == current))
        throw std::runtime_error(
            std::string("align_import ") + mode +
            ": the part was edited (the import moved or removed, the body it "
            "is laid onto changed) or its tab left while the fit ran; nothing "
            "was changed -- ask again");
      const json before = DocumentIO::FeatureToJson(*now);
      json after;
      {
        ImportFeature placed(*now);
        placed.placement = aligned.placement;
        // Written whole: what it moved no longer follows a text.
        placed.translateExpr = {};
        placed.rotateExpr = {};
        placed.scaleExpr.clear();
        after = DocumentIO::FeatureToJson(placed);
      }
      const json preDigest = BodyDigestJson(*target);
      if (!state.commands->Execute(
              std::make_unique<ModifyFeatureCommand>(at, before, after),
              *target))
        throw std::runtime_error("align_import: the placed import did not "
                                 "regenerate; the document is unchanged");
      AlignImportAnswer resp = echo;
      resp.placement = PlacementOf(aligned.placement);
      resp.scale = aligned.placement.scale;
      resp.fit =
          AlignFitOf(*importalign::ModeFromString(echo.mode), aligned.report);
      SetRegen(resp, *target, preDigest);
      return resp;
    };
    if (!bestFit) {
      // Asked by ParkModelingRequest: only a best fit waits; this one is
      // answered when it is dispatched, and must not be done twice.
      if (g_offFrameAlign != nullptr)
        return remote::Answer(AlignImportAnswer{}); // not sent
      importalign::Result aligned;
      std::string why;
      if (!importalign::Align(importalign::ImportBodies(*doc, *imp), current,
                              request, aligned, why))
        throw std::runtime_error("align_import: " + why +
                                 "; the document is unchanged");
      const AlignImportAnswer out = commit(state, aligned, false);
      return remote::Answer(out);
    }
    // The triangles gathered here, on the frame (a B-Rep is tessellated on
    // a copy); the fit needs nothing else of the document.
    auto input = std::make_shared<const importalign::BestFitInput>(
        importalign::GatherBestFit(importalign::ImportBodies(*doc, *imp),
                                   ontoBodies));
    if (const std::string why = importalign::CheckBestFit(*input, request);
        !why.empty())
      throw std::runtime_error("align_import: " + why +
                               "; the document is unchanged");
    const auto compute = [input, current,
                          request](const std::atomic<bool>& cancel,
                                   std::atomic<double>& fraction) {
      importalign::Progress progress;
      progress.cancel = &cancel;
      progress.fraction = [&fraction](double f) { fraction.store(f); };
      importalign::Result aligned;
      std::string why;
      if (!importalign::BestFit(*input, current, request, progress, aligned,
                                why))
        throw std::runtime_error("align_import: " + why +
                                 "; the document is unchanged");
      return aligned;
    };
    if (g_offFrameAlign != nullptr) {
      // Parked: the fit runs on an `align` job, and the reply waits for it
      // (ParkModelingRequest).
      g_offFrameAlign->compute = compute;
      g_offFrameAlign->commit = commit;
      g_offFrameAlign->label =
          "Best fit of '" + imp->GetName() + "' onto '" + ontoName + "'";
      return remote::Answer(AlignImportAnswer{}); // not sent: it parks
    }
    // In a batch, or wherever nothing parks: on this thread.
    std::atomic<bool> never{false};
    std::atomic<double> fraction{0.0};
    const AlignImportAnswer out =
        commit(state, compute(never, fraction), false);
    return remote::Answer(out);
  }
  if (m == "set_material") {
    // Assign a material to a body-creating feature — by feature_id (the
    // body's created_by), by body index (get_state order) or by body_name
    // (BodyOwnerFor). params: {feature_id? | body? | body_name?, material}
    // where material is a library slug (e.g. "steel") or "" for default.
    // Commits one undoable edit and regenerates.
    const std::string slugAll = p.value("material", std::string{});
    if (!p.contains("feature_id") && !p.contains("body") &&
        !p.contains("body_name")) {
      // No body named: every body of the part, one undo step -- each body's
      // owner found as `body: i` finds it, each owner written once.
      const size_t n = doc->GetBodies().size();
      if (n == 0)
        throw std::runtime_error("set_material: the part has no bodies");
      std::vector<std::pair<size_t, Feature*>> owners;
      for (size_t i = 0; i < n; i++) {
        size_t at = 0;
        Feature* o = BodyOwnerAt(*doc, i, at);
        if (std::none_of(owners.begin(), owners.end(),
                         [&](const auto& w) { return w.second == o; }))
          owners.emplace_back(at, o);
      }
      // the slug checked before anything is written: a refused call
      // changes nothing
      {
        Feature* probe = owners.front().second;
        const std::string was = probe->GetMaterial();
        probe->SetMaterial(slugAll); // throws on an unknown slug
        probe->SetMaterial(was);
      }
      const auto preDigest = BodyDigestJson(*doc);
      std::vector<std::unique_ptr<Command>> parts;
      for (const auto& [at, o] : owners) {
        auto before = DocumentIO::FeatureToJson(*o);
        o->SetMaterial(slugAll);
        auto after = DocumentIO::FeatureToJson(*o);
        parts.push_back(
            std::make_unique<ModifyFeatureCommand>(at, before, after));
      }
      doc->Regenerate();
      state.commands->Execute(
          std::make_unique<CompositeCommand>(std::move(parts), "set material"),
          *doc);
      state.gpu.syncedDocumentVersion = UINT64_MAX;
      MaterialSet out;
      out.features = owners.size();
      SetRegen(out, doc, preDigest);
      return remote::Answer(out);
    }
    size_t index = 0;
    Feature* f = BodyOwnerFor(*doc, p, "set_material", index);
    // An unrecognised slug is refused by SetMaterial below, naming what IS
    // accepted — the same funnel add_feature and document load go through.
    // This used to sniff for `== DEFAULT` here, which caught it on this one
    // path and named nothing.
    const std::string slug = p.value("material", std::string{});
    const auto preDigest = BodyDigestJson(*doc);
    auto before = DocumentIO::FeatureToJson(*f);
    f->SetMaterial(slug);
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*f);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    // A material change touches PBR/albedo but not geometry, so the body meshes
    // are unchanged and SyncDocumentRenderers would skip the re-push. Force a
    // resync so the shaded body recolors immediately (no other edit needed).
    state.gpu.syncedDocumentVersion = UINT64_MAX;
    MaterialSet out;
    SetRegen(out, doc, preDigest);
    return remote::Answer(out);
  }
  if (m == "set_mass_override") {
    // What a body weighs over its material (MassOverride,
    // docs/inspect/README.md#mass-overrides), on its creating feature, by the
    // same addressing as set_material. Every parameter is read and checked
    // before anything changes; neither form clears.
    size_t index = 0;
    Feature* f = BodyOwnerFor(*doc, p, "set_mass_override", index);
    MassOverride o;
    if (p.contains("density_kg_m3"))
      o.densityKgM3 = p.at("density_kg_m3").get<double>();
    if (p.contains("mass_g"))
      o.massG = p.at("mass_g").get<double>();
    if (p.contains("basis")) {
      const std::string b = p.at("basis").get<std::string>();
      if (!MassBasisFromString(b, o.basis))
        throw std::runtime_error("set_mass_override: basis '" + b +
                                 "' is not one of: " + MassBasisList());
    }
    if (p.contains("note"))
      o.note = p.at("note").get<std::string>();
    if (std::string why = MassOverrideRefusal(o); !why.empty())
      throw std::runtime_error(why);
    // Under a part mass, the bodies' own mass_g may not weigh more than the
    // part (docs/inspect/README.md#a-parts-mass): weighed as it would be.
    if (const auto share = Measure::PartShareOf(*doc); share) {
      std::vector<Body> trial = doc->GetBodies();
      for (Body& b : trial)
        if (b.createdBy == f->GetId())
          b.massOverride = o;
      std::string err;
      if (!Measure::MassOfBodies(trial, &err, {}, nullptr, &*share))
        throw std::runtime_error("set_mass_override: " + err);
    }
    // An open body has no volume and no centre: a mass put on it would sit
    // at a centre nothing defines (docs/inspect/README.md#mass-overrides).
    for (const Body& b : doc->GetBodies())
      if (b.createdBy == f->GetId() && !b.IsMesh() && b.shape.OpenPieces() > 0)
        throw std::runtime_error(
            "set_mass_override: body '" + b.name + "' is open (" +
            std::to_string(b.shape.OpenPieces()) +
            " shells or faces outside any solid): it encloses no volume, so "
            "there is no centre to put a mass at; close it, or weigh the "
            "part by a solid modelled for it");
    const auto preDigest = BodyDigestJson(*doc);
    auto before = DocumentIO::FeatureToJson(*f);
    const MassOverride was = f->GetMassOverride();
    std::vector<MassOverride> stamped;
    for (const Body& b : doc->GetBodies())
      stamped.push_back(b.massOverride);
    f->SetMassOverride(o);
    doc->Regenerate(); // out of the chain hash: a cache hit and a restamp
    // An override no body takes up -- a feature whose body a later one
    // consumed (a pattern, a Split further on) -- would be accepted and
    // weigh nothing: refused, naming who holds the body, and put back.
    if (!(was == o)) {
      bool taken = false;
      const auto& now = doc->GetBodies();
      for (size_t i = 0; i < now.size() && !taken; i++)
        taken = i >= stamped.size() || !(now[i].massOverride == stamped[i]);
      if (!taken) {
        f->SetMassOverride(was);
        doc->Regenerate();
        std::vector<std::string> holders;
        for (const Body& b : now) {
          bool mine = b.createdBy == f->GetId();
          for (const auto& [face, name] : b.elementMap.names)
            if (topo::DecodeElementName(name).madeBy == f->GetId())
              mine = true;
          if (!mine)
            continue;
          const Feature* owner = doc->FindFeatureById(b.createdBy);
          holders.push_back(
              "'" + b.name + "', created by feature_id " +
              std::to_string(b.createdBy) +
              (owner ? " (" + owner->TypeName() + " '" + owner->GetName() + "')"
                     : std::string{}));
        }
        throw std::runtime_error(
            "set_mass_override: feature " + std::to_string(f->GetId()) + " ('" +
            f->GetName() + "') no longer owns a body that would " +
            "carry it -- a later feature took its body over" +
            (holders.empty() ? std::string{}
                             : ": " + KnownList(holders) +
                                   " holds it; set the override there") +
            " (docs/inspect/README.md#mass-overrides); the document is "
            "unchanged");
      }
    }
    auto after = DocumentIO::FeatureToJson(*f);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    GuardedPartEdit out;
    SetRegen(out, doc, preDigest);
    return remote::Answer(out);
  }
  if (m == "set_appearance") {
    // V-appearance: a visual override on a body's creating feature, separate
    // from the physical material
    // (docs/rendering/materials.md#appearance-override). Same addressing as
    // set_material: {feature_id | body | body_name}. Optional fields color
    // [r,g,b] (LINEAR 0..1), roughness, metallic; passing none clears the
    // override. Appearance is stripped from the regen chain hash, so this never
    // rebuilds geometry — just restamps and resyncs.
    size_t index = 0;
    Feature* f = BodyOwnerFor(*doc, p, "set_appearance", index);
    Appearance ap;
    const auto unit = [&](const char* field) {
      const double v = p.at(field).get<double>();
      if (v < 0.0 || v > 1.0)
        throw std::runtime_error(std::string(field) + " is " +
                                 std::to_string(v) +
                                 " — appearance fields are 0..1 (linear / "
                                 "PBR fractions), not 0..255");
      return static_cast<float>(v);
    };
    if (p.contains("color")) {
      const json& c = p.at("color");
      const glm::vec3 col(c.at(0).get<float>(), c.at(1).get<float>(),
                          c.at(2).get<float>());
      if (col.x < 0 || col.x > 1 || col.y < 0 || col.y > 1 || col.z < 0 ||
          col.z > 1)
        throw std::runtime_error(
            "color components are LINEAR 0..1, not 0..255 — got [" +
            std::to_string(col.x) + ", " + std::to_string(col.y) + ", " +
            std::to_string(col.z) + "]");
      ap.color = col;
    }
    if (p.contains("roughness"))
      ap.roughness = unit("roughness");
    if (p.contains("metallic"))
      ap.metallic = unit("metallic");
    if (p.contains("anisotropy"))
      ap.anisotropy = unit("anisotropy");
    if (p.contains("clearcoat"))
      ap.clearcoat = unit("clearcoat");
    if (p.contains("clearcoat_roughness"))
      ap.clearcoatRoughness = unit("clearcoat_roughness");
    if (p.contains("brush"))
      ap.brush =
          CADMaterials::BrushModeFromString(p.at("brush").get<std::string>());
    if (p.contains("brush_axis")) {
      const json& v = p.at("brush_axis");
      const glm::dvec3 axis(v.at(0).get<double>(), v.at(1).get<double>(),
                            v.at(2).get<double>());
      if (!(glm::length(axis) > 1e-9))
        throw std::runtime_error("brush_axis is a direction in the body's own "
                                 "frame; got " +
                                 v.dump());
      ap.brushAxis = glm::normalize(axis);
    }
    if (p.contains("painted")) {
      ap.painted = p.at("painted").get<bool>();
      if (ap.painted && !ap.color)
        throw std::runtime_error(
            "painted needs a color [r,g,b] (LINEAR 0..1): the paint's");
    }
    // A FACE of the body (v164): `element` names it, as list_elements does,
    // on the body `f` created — a face a later cut made included. Checked
    // before anything changes.
    std::optional<int> faceIndex;
    std::string element;
    if (p.contains("element")) {
      element = p.at("element").get<std::string>();
      const bool hadOne = std::any_of(
          f->GetFaceAppearances().begin(), f->GetFaceAppearances().end(),
          [&](const FaceAppearance& fa) { return fa.element == element; });
      bool owns = false, isEdge = false;
      for (const Body& b : doc->GetBodies()) {
        if (b.createdBy != f->GetId())
          continue;
        owns = true;
        if (!faceIndex)
          faceIndex = b.elementMap.Resolve(element);
        isEdge |= b.elementMap.ResolveEdge(element).has_value();
      }
      if (!owns && !(hadOne && !ap.Any()))
        throw std::runtime_error(
            "set_appearance: feature " + std::to_string(f->GetId()) + " (" +
            f->GetName() +
            ") created no body, so it has no faces to paint — `feature_id` is "
            "the body's created_by (get_state lists bodies)");
      // Clearing a name that no longer resolves is how a stale override is
      // removed, so it needs only to BE an override; setting one needs a face.
      if (!faceIndex && !(hadOne && !ap.Any()))
        throw std::runtime_error(
            "set_appearance: element '" + element + "' " +
            (isEdge ? std::string("is an edge — only a face takes an "
                                  "appearance")
                    : "names no face of " + f->GetName() +
                          "'s body (list_elements {feature_id: " +
                          std::to_string(f->GetId()) + "} lists them)") +
            (ap.Any() ? "" : "; and it carries no face override to clear"));
    }
    const auto preDigest = BodyDigestJson(*doc);
    auto before = DocumentIO::FeatureToJson(*f);
    if (p.contains("element"))
      f->SetFaceAppearance(element, ap);
    else
      f->SetAppearance(ap);
    doc->Regenerate(); // full cache hit (hash-stripped): restamps only
    auto after = DocumentIO::FeatureToJson(*f);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    // Colors changed but no meshes did — force the renderer resync (the
    // same nudge set_material needs).
    state.gpu.syncedDocumentVersion = UINT64_MAX;
    AppearanceSet resp;
    SetRegen(resp, doc, preDigest);
    resp.cleared = !ap.Any();
    if (p.contains("element")) {
      resp.element = element;
      resp.face = faceIndex;
    }
    return remote::Answer(resp);
  }
  if (m == "set_rollback") {
    // Move the rollback bar: regeneration executes features [0, index) only;
    // -1 (or >= count) = end. One undo step: the bar is saved with the part.
    // params: {feature_id | index}
    //
    // `feature_id` because that is how every other method here names a
    // feature, and because an INDEX is the one thing a caller holding a
    // feature does not have — it has to count the tree to roll back to the
    // thing it just made.
    int stop = -1;
    if (p.contains("feature_id")) {
      size_t index = 0;
      const uint64_t id = p.at("feature_id").get<uint64_t>();
      if (doc->FindFeatureById(id, &index) == nullptr)
        throw std::runtime_error("no feature with id " + std::to_string(id) +
                                 " (get_state lists features with their ids)");
      stop = static_cast<int>(index); // the bar stops just BEFORE it
    } else {
      stop = IntParam(p.at("index"), "index");
    }
    // What the bar's move shows: the bodies as of that point, against the
    // ones shown before -- the digest is how a caller reads an
    // intermediate state without a get_state after it.
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(std::make_unique<SetRollbackCommand>(stop), *doc);
    RollbackSet out;
    out.rollback = doc->Rollback();
    SetRegen(out, doc, preDigest);
    return remote::Answer(out);
  }
  if (m == "suppress_feature") {
    // Toggle suppression (by feature id) as one undoable edit; a suppressed
    // feature is skipped by regeneration but keeps its parameters. params:
    // {feature_id, suppressed}
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("feature_id").get<uint64_t>(), &index);
    if (!f)
      throw std::runtime_error(
          "no feature with id " +
          std::to_string(p.at("feature_id").get<uint64_t>()) +
          ". Features here: " + FeatureCandidates(*doc, false));
    auto before = DocumentIO::FeatureToJson(*f);
    const auto preDigest = BodyDigestJson(*doc);
    f->SetSuppressed(p.at("suppressed").get<bool>());
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*f);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    PartEdit out;
    SetRegen(out, doc, preDigest);
    return remote::Answer(out);
  }
  if (m == "build_feature") {
    const uint64_t id = p.at("feature_id").get<uint64_t>();
    const Feature* f = doc->FindFeatureById(id);
    if (f == nullptr)
      throw std::runtime_error("no feature with id " + std::to_string(id) +
                               " (get_state lists features with their ids)");
    switch (doc->BuildStateOf(id)) {
    case Document::BuildState::Built:
      throw std::runtime_error("build_feature: '" + f->GetName() +
                               "' is built; nothing to build");
    case Document::BuildState::Building:
      throw std::runtime_error("build_feature: '" + f->GetName() +
                               "' is building now (background_jobs, kind "
                               "`feature`)");
    case Document::BuildState::Waiting:
      throw std::runtime_error(
          "build_feature: '" + f->GetName() +
          "' waits on a feature before it that is not built; build that one "
          "(get_state: the feature whose `build` is `cancelled` or "
          "`building`)");
    case Document::BuildState::Cancelled:
      break;
    }
    const auto preDigest = BodyDigestJson(*doc);
    doc->RequestBuild(id);
    BuildFeatureAnswer out;
    out.regen = RegenSummaryOf(*doc);
    out.digest = DigestOf(preDigest, *doc);
    return remote::Answer(out);
  }
  if (m == "delete_feature") {
    const auto preDigest = BodyDigestJson(*doc);
    // `id` as well as `index`: every other verb that names a feature takes
    // an id, and get_state reports both, so requiring the index here was a
    // detour every caller made once.
    // `feature_id` as well, because that is what every OTHER method naming a
    // feature takes — suppress_feature, select_feature, modify_feature,
    // update_derived, set_material, set_appearance, frame. This was the one
    // out of step, and a caller who had just written suppress_feature had to
    // learn it twice.
    size_t index = 0;
    const char* idKey = p.contains("feature_id") ? "feature_id"
                        : p.contains("id")       ? "id"
                                                 : nullptr;
    if (idKey != nullptr) {
      const uint64_t id = p.at(idKey).get<uint64_t>();
      if (doc->FindFeatureById(id, &index) == nullptr)
        throw std::runtime_error("no feature with id " + std::to_string(id) +
                                 " (get_state lists features with their ids)");
    } else if (p.contains("index")) {
      index = p.at("index").get<size_t>();
    } else {
      throw std::runtime_error("delete_feature needs `feature_id` (or `id`) "
                               "or `index` (get_state lists features with "
                               "both)");
    }
    if (!state.commands->Execute(std::make_unique<RemoveFeatureCommand>(index),
                                 *doc)) {
      throw std::runtime_error(IndexError("feature", index, doc->FeatureCount(),
                                          "get_state lists features with "
                                          "their indices"));
    }
    GuardedPartEdit out;
    SetRegen(out, doc, preDigest);
    return remote::Answer(out);
  }
  if (m == "project_geometry") {
    // Add LIVE external (projected) geometry to a sketch: a face or edge of a
    // body earlier in the history, projected onto the sketch plane as locked
    // construction geometry that tracks the source when it moves. params:
    // {sketch_id, feature_id, element, kind?: "face"|"edge"}
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    auto before = DocumentIO::FeatureToJson(*sk);
    // A copied sketch's entity is an edge whatever `kind` was left at.
    bool copiedSketchEntity = false;
    if (const auto* dv = dynamic_cast<const DerivedFeature*>(
            doc->FindFeatureById(p.at("feature_id").get<uint64_t>()))) {
      const DerivedSketch* cs = nullptr;
      const sketch::Entity* ce = nullptr;
      copiedSketchEntity =
          dv->ResolveSketchEntity(p.at("element").get<std::string>(), cs, ce);
    }
    const std::string kindName =
        p.value("kind", std::string(copiedSketchEntity ? "edge" : "face"));
    if (kindName != "face" && kindName != "edge")
      throw std::runtime_error("project_geometry: kind '" + kindName +
                               "' is not one (accepted: face, edge)");
    const sketch::ExternalKind kind = kindName == "edge"
                                          ? sketch::ExternalKind::Edge
                                          : sketch::ExternalKind::Face;
    const size_t ei =
        sk->AddExternalGeometry(ElementRef{p.at("feature_id").get<uint64_t>(),
                                           p.at("element").get<std::string>()},
                                kind);
    doc->Regenerate();
    if (!sk->GetError().empty()) { // the ref did not resolve — roll back
      const std::string err = sk->GetError();
      sk->RemoveExternalGeometry(ei);
      doc->Regenerate();
      throw std::runtime_error(err);
    }
    auto after = DocumentIO::FeatureToJson(*sk);
    // Capture the reply BEFORE the command runs — Execute rebuilds the feature
    // object from JSON, so `sk` dangles afterwards.
    GeometryProjected resp;
    resp.external_index = ei;
    resp.gen_ids.assign(sk->external[ei].genIds.begin(),
                        sk->external[ei].genIds.end());
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "project_section") {
    // The sketch's plane through the bodies, refitted every regeneration
    // (docs/sketching/README.md#a-section-into-a-sketch). Every parameter is
    // read and checked before the sketch is touched.
    size_t index = 0;
    const uint64_t sketchId = p.at("sketch_id").get<uint64_t>();
    auto* sk =
        dynamic_cast<SketchFeature*>(doc->FindFeatureById(sketchId, &index));
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " + std::to_string(sketchId) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    sketch::SectionFit fit = sketch::SectionFit::Arcs;
    if (p.contains("fit")) {
      const std::string name =
          p.at("fit").is_string() ? p.at("fit").get<std::string>() : "";
      const auto parsed = sketch::SectionFitFromString(name);
      if (!parsed)
        throw std::runtime_error(
            "project_section: fit " + p.at("fit").dump() +
            " is not one (accepted: " + sketch::kSectionFits + ")");
      fit = *parsed;
    }
    double toleranceMm = 0.0;
    if (p.contains("tolerance_mm")) {
      const json& t = p.at("tolerance_mm");
      if (!t.is_number() || !std::isfinite(t.get<double>()) ||
          !(t.get<double>() > 0.0))
        throw std::runtime_error(
            "project_section: tolerance_mm is millimetres above 0; got " +
            t.dump());
      toleranceMm = t.get<double>();
    }
    double detail = 0.5;
    if (p.contains("detail")) {
      if (fit != sketch::SectionFit::Pieces)
        throw std::runtime_error(
            "project_section: detail is the pieces fit's; pass fit "
            "\"pieces\" with it (this fit is " +
            std::string(sketch::ToString(fit)) + ")");
      detail = SectionDetail(p.at("detail"), "project_section");
    }
    std::vector<uint64_t> bodies;
    if (p.contains("bodies")) {
      const std::set<uint64_t> chosen =
          ResolvePartBodies(*doc, p.at("bodies"), "bodies");
      bodies.assign(chosen.begin(), chosen.end());
    }
    const auto before = DocumentIO::FeatureToJson(*sk);
    const uint64_t revision = doc->Revision();
    const size_t ei = sk->AddSectionGeometry(bodies, toleranceMm, fit);
    sk->external[ei].detail = detail;
    doc->Regenerate();
    if (!sk->GetError().empty()) { // nothing cut, or a body after it
      const std::string err = sk->GetError();
      sk->RemoveExternalGeometry(ei);
      doc->Regenerate();
      // As it stood, so the revision it had: a refusal moves nothing
      // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
      doc->RestoredTo(revision);
      throw std::runtime_error("project_section: " + err);
    }
    const sketch::ExternalGeom& ext = sk->external[ei];
    ProjectSectionAnswer resp;
    resp.external_index = ei;
    resp.gen_ids.assign(ext.genIds.begin(), ext.genIds.end());
    resp.tolerance_mm = ext.usedToleranceMm;
    resp.deviation_mm = ext.deviationMm;
    resp.chains = ext.sectionChains;
    resp.open_chains = ext.sectionOpen;
    resp.fit = sketch::ToString(ext.fit);
    if (ext.fit == sketch::SectionFit::Pieces) {
      resp.detail = ext.detail;
      std::vector<SectionPiece> pieces;
      for (size_t k = 0; k < ext.pieces.size() && k < ext.genIds.size(); k++)
        pieces.push_back(PieceOf(*sk, ext.genIds[k], ext.pieces[k]));
      resp.pieces = std::move(pieces);
    }
    const auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    resp.regen = RegenSummaryOf(*doc);
    resp.digest = DigestOf(preDigest, *doc);
    return remote::Answer(resp);
  }
  if (m == "section_fit") {
    // How far the cut stands from each traced entity
    // (docs/sketching/README.md#tracing-a-section). Read-only.
    size_t index = 0;
    const uint64_t sketchId = p.at("sketch_id").get<uint64_t>();
    auto* sk =
        dynamic_cast<SketchFeature*>(doc->FindFeatureById(sketchId, &index));
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " + std::to_string(sketchId) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    std::vector<size_t> sections;
    for (size_t i = 0; i < sk->external.size(); i++)
      if (sk->external[i].kind == sketch::ExternalKind::Section)
        sections.push_back(i);
    if (sections.empty())
      throw std::runtime_error(m + ": sketch " + std::to_string(sketchId) +
                               " has no section (project_section draws one)");
    SectionFitAnswer out;
    out.entities = SectionFitRows(*sk);
    return remote::Answer(out);
  }
  if (m == "sketch_candidates") {
    // What the traced geometry nearly is
    // (docs/sketching/README.md#relations-the-scan-supports). Read-only.
    SketchFeature* sk =
        TracedSketch(*doc, p.at("sketch_id").get<uint64_t>(), m, nullptr);
    double maxSigmas = 3.0;
    if (p.contains("max_sigmas"))
      maxSigmas = PositiveParam(p.at("max_sigmas"), m, "max_sigmas");
    SketchCandidatesAnswer out;
    for (const sketch::Candidate& c :
         sketch::FindCandidates(*sk, {maxSigmas, doc->Units().length}))
      out.candidates.push_back(CandidateOf(c));
    return remote::Answer(out);
  }
  if (m == "accept_candidates") {
    // Accepting them (docs/sketching/README.md#accepting-them). Every
    // parameter is read and checked before the sketch is touched.
    size_t index = 0;
    SketchFeature* sk =
        TracedSketch(*doc, p.at("sketch_id").get<uint64_t>(), m, &index);
    sketch::AcceptOptions o;
    o.unit = doc->Units().length;
    if (p.contains("max_sigmas"))
      o.maxSigmas = PositiveParam(p.at("max_sigmas"), m, "max_sigmas");
    if (p.contains("max_move_mm"))
      o.maxMoveMm = PositiveParam(p.at("max_move_mm"), m, "max_move_mm");
    if (p.contains("only")) {
      const json& only = p.at("only");
      if (!only.is_array())
        throw std::runtime_error(m +
                                 ": only is a list of candidate keys "
                                 "(sketch_candidates' `key`); got " +
                                 only.dump());
      for (const json& k : only) {
        if (!k.is_string())
          throw std::runtime_error(m +
                                   ": only is a list of candidate keys "
                                   "(strings); got " +
                                   k.dump());
        o.only.push_back(k.get<std::string>());
      }
    }
    const auto before = DocumentIO::FeatureToJson(*sk);
    // On a copy: a refused call leaves the sketch as it was.
    SketchFeature work = *sk;
    const sketch::AcceptResult res = sketch::AcceptCandidates(work, o);
    if (!res.unknown.empty()) {
      std::string have;
      for (const sketch::Candidate& c :
           sketch::FindCandidates(*sk, {o.maxSigmas, o.unit}))
        have += (have.empty() ? "" : ", ") + c.key;
      std::string bad;
      for (const std::string& k : res.unknown)
        bad += (bad.empty() ? "" : ", ") + k;
      throw std::runtime_error(
          m + ": no candidate " + bad + " within " +
          std::to_string(o.maxSigmas) + " sigmas (the candidates: " +
          (have.empty() ? std::string("none") : have) + ")");
    }
    sk->entities = work.entities;
    sk->constraints = work.constraints;
    sk->RegenerateDerived();
    doc->Regenerate();
    AcceptCandidatesAnswer resp;
    for (const auto& oc : res.accepted)
      resp.accepted.push_back(CandidateOutcomeOf(oc));
    for (const auto& oc : res.left)
      resp.left.push_back(CandidateOutcomeOf(oc));
    resp.section_fit = SectionFitRows(*sk);
    const auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    resp.regen = RegenSummaryOf(*doc);
    resp.digest = DigestOf(preDigest, *doc);
    return remote::Answer(resp);
  }
  if (m == "trace_section") {
    // Real geometry over a section, and how far the cut stands from it
    // (docs/sketching/README.md#tracing-a-section). Every parameter is read
    // and checked before the sketch is touched.
    size_t index = 0;
    const uint64_t sketchId = p.at("sketch_id").get<uint64_t>();
    auto* sk =
        dynamic_cast<SketchFeature*>(doc->FindFeatureById(sketchId, &index));
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " + std::to_string(sketchId) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    std::vector<size_t> sections;
    for (size_t i = 0; i < sk->external.size(); i++)
      if (sk->external[i].kind == sketch::ExternalKind::Section)
        sections.push_back(i);
    if (sections.empty())
      throw std::runtime_error(m + ": sketch " + std::to_string(sketchId) +
                               " has no section (project_section draws one)");
    const json& sj = p.at("section");
    std::string accepted;
    for (size_t i : sections)
      accepted += (accepted.empty() ? "" : ", ") + std::to_string(i);
    if (!sj.is_number_integer() || sj.get<int64_t>() < 0 ||
        std::find(sections.begin(), sections.end(), sj.get<size_t>()) ==
            sections.end())
      throw std::runtime_error("trace_section: section " + sj.dump() +
                               " is not one of sketch " +
                               std::to_string(sketchId) +
                               "'s sections (its sections: " + accepted + ")");
    const size_t ei = sj.get<size_t>();
    const sketch::ExternalGeom& ext = sk->external[ei];
    double detail = ext.fit == sketch::SectionFit::Pieces ? ext.detail : 0.5;
    if (p.contains("detail"))
      detail = SectionDetail(p.at("detail"), "trace_section");
    if (ext.cut.empty())
      throw std::runtime_error("trace_section: section " + std::to_string(ei) +
                               " has no cut to trace" +
                               (sk->GetError().empty()
                                    ? std::string()
                                    : " (the sketch: " + sk->GetError() + ")"));
    const auto before = DocumentIO::FeatureToJson(*sk);
    const sketch::TraceResult tr = sketch::TraceSection(*sk, ei, detail);
    if (!tr.error.empty()) // refused before anything was added
      throw std::runtime_error("trace_section: " + tr.error);
    sketch::Solver solver;
    solver.Load(*sk);
    if (solver.Solve().ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    TraceSectionAnswer resp;
    for (size_t k = 0; k < tr.ids.size(); k++)
      resp.pieces.push_back(PieceOf(*sk, tr.ids[k], tr.pieces[k]));
    resp.section = ei;
    resp.ids.assign(tr.ids.begin(), tr.ids.end());
    resp.coincident = tr.coincident;
    resp.deviation_mm = tr.deviation;
    const auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    resp.regen = RegenSummaryOf(*doc);
    resp.digest = DigestOf(preDigest, *doc);
    return remote::Answer(resp);
  }
  if (m == "add_constraint" || m == "add_constraints") {
    // Append one constraint (add_constraint: {sketch_id, kind, refs, value?/
    // expr?}) or MANY (add_constraints: {sketch_id, constraints: [{kind,
    // refs, value?/expr?}, ...]}) to a sketch, then solve + regen + commit
    // ONCE. The plural form is the fast path for importers: dozens of
    // constraints without a full regeneration per constraint.
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");

    const auto& kinds = ConstraintKindTable();

    // Build one Constraint from a spec object. Throws on a bad kind/expr.
    const auto build = [&](const RpcParams& spec) -> sketch::Constraint {
      sketch::Constraint c;
      auto it = kinds.find(spec.at("kind").get<std::string>());
      if (it == kinds.end()) {
        std::string known;
        for (const auto& [name, kind] : kinds)
          known += (known.empty() ? "" : ", ") + name;
        throw std::runtime_error("unknown constraint kind \"" +
                                 spec.at("kind").get<std::string>() +
                                 "\". Known kinds: " + known);
      }
      c.kind = it->second;
      // A driven (reference) dimension measures the sketch: a dimension
      // kind with no input (docs/sketching/README.md#constraints).
      if (spec.contains("driven")) {
        if (!spec.at("driven").is_boolean())
          throw std::runtime_error("driven must be true or false");
        c.driven = spec.at("driven").get<bool>();
      }
      if (c.driven) {
        if (!sketch::IsDimension(c.kind)) {
          std::string dims;
          for (const auto& [name, kind] : kinds)
            if (sketch::IsDimension(kind))
              dims += (dims.empty() ? "" : ", ") + name;
          throw std::runtime_error("a " + it->first +
                                   " cannot be driven: only a dimension "
                                   "measures something (" +
                                   dims + ")");
        }
        for (const char* input : {"value", "value_deg", "expr"})
          if (spec.contains(input))
            throw std::runtime_error(
                std::string("a driven dimension takes no ") + input +
                ": its value is what the sketch measures. Drop driven to "
                "drive it, or the " +
                input + " to measure it");
      }
      if (c.kind == sketch::ConstraintKind::Angle) {
        // `value` was DEGREES here and RADIANS in the same field of the same
        // sketch reached through add_feature (ConstraintFromJson), and
        // get_state echoed the radians back: set 45, read 0.785, and both
        // were "right". So the bare name means what it means everywhere else
        // in this file since the arc fix — radians — and `value_deg` says
        // degrees, refusing both at once.
        //
        // `expr` is NOT part of that swap and deliberately stays on the
        // expression language's angle base, which is degrees ("45", "45deg",
        // "0.785rad" all work) exactly as it is for angle_expr on Revolve and
        // Pattern. The two live in different worlds and each says which.
        c.value =
            AngleParam(spec.contains("value"), spec.value("value", 0.0),
                       spec.contains("value_deg"), spec.value("value_deg", 0.0),
                       "value", "value_deg", 0.0);
      } else {
        c.value = spec.value("value", 0.0);
      }
      c.valueExpr = spec.value("expr", std::string{});
      if (!c.valueExpr.empty()) {
        const auto v = ExpressionEngine::Default().EvaluateText(c.valueExpr,
                                                                doc->Symbols());
        if (!v)
          throw std::runtime_error("bad expr: " + v.error().message);
        c.value =
            (c.kind == sketch::ConstraintKind::Angle) ? glm::radians(*v) : *v;
      }
      const json& refs = spec.at("refs");
      if (refs.size() > 0)
        c.a = {refs[0][0].get<uint32_t>(), refs[0][1].get<uint8_t>()};
      if (refs.size() > 1)
        c.b = {refs[1][0].get<uint32_t>(), refs[1][1].get<uint8_t>()};
      if (refs.size() > 2)
        c.c = {refs[2][0].get<uint32_t>(), refs[2][1].get<uint8_t>()};
      return c;
    };

    // Every spec is read before the sketch is touched: a refused call
    // changes nothing (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    // A key the constraint's kind does not read (value_deg on a distance,
    // a typo) is refused, never dropped.
    const auto unread = [](const RpcParams& spec) {
      const std::vector<std::string> unknown = spec.UnknownKeys();
      if (unknown.empty())
        return;
      std::string list;
      for (const std::string& k : unknown)
        list += (list.empty() ? "" : ", ") + k;
      throw std::runtime_error(
          "this constraint takes none of: " + list +
          " (a constraint is {kind, refs, value | value_deg | expr, driven?}; "
          "value_deg is an angle's)");
    };
    const bool plural = m == "add_constraints";
    std::vector<sketch::Constraint> adds;
    if (m == "add_constraints") {
      size_t i = 0;
      for (const json& one : p.at("constraints")) {
        try {
          const RpcParams spec(one);
          adds.push_back(build(spec));
          unread(spec);
        } catch (const std::exception& e) {
          throw std::runtime_error("constraints[" + std::to_string(i) +
                                   "]: " + e.what());
        }
        i++;
      }
    } else if (m == "add_constraint") {
      // build reads the call's own keys:
      // rpc-params: kind, refs, value, value_deg, expr, driven
      adds.push_back(build(p));
      unread(p);
    }
    // What the additions take the place of (sketch::SubsumedBy: a midpoint
    // over a point-on-line of the same point and line) is out of the sketch
    // they are judged against, and out of the one they land in.
    SketchFeature base = *sk;
    {
      std::set<size_t> gone;
      for (const sketch::Constraint& c : adds)
        for (size_t k : sketch::SubsumedBy(*sk, c))
          gone.insert(k);
      for (auto it = gone.rbegin(); it != gone.rend(); ++it)
        base.constraints.erase(base.constraints.begin() +
                               static_cast<std::ptrdiff_t>(*it));
    }
    const size_t replaced = sk->constraints.size() - base.constraints.size();
    const size_t had = base.constraints.size();
    const auto refuse = [&](size_t i, const sketch::AddVerdict& v) {
      const std::string at =
          plural ? "constraints[" + std::to_string(i) + "]: " : std::string();
      // One the solver cannot represent names what its kind takes.
      if (v.unsupported != SIZE_MAX)
        throw std::runtime_error(at + v.reason);
      const sketch::Constraint& c = adds[i];
      const bool offerDriven = sketch::IsDimension(c.kind) && !c.driven;
      throw std::runtime_error(
          at + "not added: " + v.reason +
          (offerDriven ? "; pass driven: true (and no value) to add it as a "
                         "reference dimension"
                       : "") +
          ". The sketch is unchanged");
    };

    // Judged once over the whole list: a constraint the solver cannot
    // represent, or one that constrains nothing (the sketch already fixes
    // it, or it contradicts the sketch), is refused and nothing is added
    // (docs/sketching/README.md#refusals). Only a refusal is traced one
    // spec at a time, to name the first one refused.
    SketchFeature trial = base;
    sketch::Solver solver;
    solver.Load(trial);
    const sketch::SolveResult start = solver.Solve();
    std::vector<bool> driving;
    for (const sketch::Constraint& c : trial.constraints)
      driving.push_back(!c.driven);
    trial.constraints.insert(trial.constraints.end(), adds.begin(), adds.end());
    sketch::AddVerdict verdict =
        sketch::JudgeAddition(start, driving, trial, &solver);
    if (!verdict.accepted && verdict.unsupported != SIZE_MAX)
      refuse(verdict.unsupported - had, verdict);
    if (!verdict.accepted) {
      SketchFeature step = base;
      sketch::SolveResult prev = start;
      std::vector<bool> stepDriving = driving;
      for (size_t i = 0; i < adds.size(); i++) {
        step.constraints.push_back(adds[i]);
        const sketch::AddVerdict v =
            sketch::JudgeAddition(prev, stepDriving, step);
        if (!v.accepted)
          refuse(i, v);
        prev = v.after;
        stepDriving.push_back(!adds[i].driven);
      }
      // Each spec alone constrains but the list does not (they repeat each
      // other in a way no prefix shows): name the last.
      refuse(adds.size() - 1, verdict);
    }

    auto before = DocumentIO::FeatureToJson(*sk);
    sk->constraints = base.constraints;
    sk->constraints.insert(sk->constraints.end(), adds.begin(), adds.end());
    if (verdict.after.ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    ConstraintsAdded resp;
    resp.added = adds.size();
    resp.dof = verdict.after.dof;
    SetRegen(resp, doc, preDigest);
    // A driven dimension answers what it measures, in its kind's unit (mm;
    // radians for an angle), read from the solved geometry.
    const auto* now =
        dynamic_cast<const SketchFeature*>(doc->GetFeature(index));
    const auto measured = [&](size_t i) {
      std::optional<double> v;
      if (adds[i].driven && now != nullptr)
        v = sketch::MeasureDimension(*now, had + i);
      return v;
    };
    if (!plural) {
      if (adds[0].driven)
        resp.measured = remote::AnyValue{NumberOrNull(measured(0))};
    } else if (std::any_of(
                   adds.begin(), adds.end(),
                   [](const sketch::Constraint& c) { return c.driven; })) {
      resp.measured = remote::AnyValue{MeasuredList(adds.size(), measured)};
    }
    if (replaced > 0)
      resp.replaced = static_cast<int>(replaced);
    return remote::Answer(resp);
  }
  if (m == "split") {
    // docs/sketching/README.md#split. Everything is read and checked before
    // the sketch changes: SplitEntity refuses with nothing changed.
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    const uint32_t id = p.at("entity_id").get<uint32_t>();
    const auto point = [](const json& a) -> std::optional<glm::dvec2> {
      if (!a.is_array() || a.size() != 2 || !a[0].is_number() ||
          !a[1].is_number())
        return std::nullopt;
      return glm::dvec2(a[0].get<double>(), a[1].get<double>());
    };
    const json& atJ = p.at("at");
    std::vector<SketchFeature::SplitCut> cuts;
    if (const auto one = point(atJ)) {
      cuts.push_back({*one, 0});
    } else if (atJ.is_array() && !atJ.empty()) {
      for (const json& a : atJ) {
        const auto q = point(a);
        if (!q)
          throw std::runtime_error(
              "split: at is [u, v] in sketch mm, or [[u, v], [u, v]] for a "
              "circle's two cuts; got " +
              atJ.dump());
        cuts.push_back({*q, 0});
      }
    } else {
      throw std::runtime_error("split: at is [u, v] in sketch mm, or [[u, v], "
                               "[u, v]] for a circle's two cuts; got " +
                               atJ.dump());
    }
    if (p.contains("crossing")) {
      const json& cj = p.at("crossing");
      const auto idOf = [](const json& v) -> std::optional<uint32_t> {
        if (v.is_null())
          return 0u;
        if (v.is_number_unsigned() && v.get<uint64_t>() > 0 &&
            v.get<uint64_t>() <= UINT32_MAX)
          return v.get<uint32_t>();
        return std::nullopt;
      };
      const std::string shape = "split: crossing is an entity id, or one per "
                                "cut (null for none); got " +
                                cj.dump();
      if (cj.is_array()) {
        if (cj.size() != cuts.size())
          throw std::runtime_error(shape + " for " +
                                   std::to_string(cuts.size()) + " cut(s)");
        for (size_t i = 0; i < cuts.size(); i++) {
          const auto c = idOf(cj[i]);
          if (!c)
            throw std::runtime_error(shape);
          cuts[i].crossing = *c;
        }
      } else {
        const auto c = idOf(cj);
        if (!c || *c == 0)
          throw std::runtime_error(shape);
        for (SketchFeature::SplitCut& cut : cuts)
          cut.crossing = *c;
      }
    }
    auto before = DocumentIO::FeatureToJson(*sk);
    std::string why;
    SketchFeature::CutReport report;
    const std::vector<uint32_t> ids = sk->SplitEntity(id, cuts, &why, &report);
    if (ids.empty())
      throw std::runtime_error("split failed: " + why);
    sketch::Solver solver;
    solver.Load(*sk);
    const sketch::SolveResult solved = solver.Solve();
    if (solved.ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    EntitySplit resp;
    resp.entity_ids.assign(ids.begin(), ids.end());
    resp.dropped = CutDropsOf(report.dropped);
    resp.dof = solved.dof;
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  if (m == "mirror" || m == "fillet" || m == "pattern" || m == "offset") {
    // Generative op on a sketch (by id), solve, and commit one edit.
    // mirror params:  {sketch_id, sources:[id,...], axis:lineId, link?}
    // fillet params:  {sketch_id, entity1, entity2, radius, near?}
    // pattern params: {sketch_id, sources:[id,...], count, link?,
    //                  circular?, step:[dx,dy] | center:[x,y], angle}
    // offset params:  {sketch_id, chain:[id,...], distance, join_arc?}
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");

    auto before = DocumentIO::FeatureToJson(*sk);
    SketchOpAnswer result;
    if (m == "mirror") {
      std::vector<uint32_t> sources;
      for (const auto& s : p.at("sources"))
        sources.push_back(s.get<uint32_t>());
      result.generated = IdsOf(sk->MirrorEntities(
          sources, p.at("axis").get<uint32_t>(), p.value("link", true)));
    } else if (m == "pattern") {
      // Read through the ExprArgs copy, which the scanner cannot see:
      // rpc-params: angle, angle_deg, angle_deg_expr, center, center_expr
      // rpc-params: circular, count, count_expr, link, sources, step
      // rpc-params: step_expr
      // count, step, center and angle_deg may each be an expression of the
      // part's variables, evaluated now, refused naming the key before
      // anything changes, and bound onto the linked op the call makes
      // (docs/sketching/README.md#patterns-that-are-expressions).
      const ExprArgs exprs(p, {"count", "step", "center", "angle_deg"},
                           doc->Symbols(),
                           "a sketch reads its part's variables");
      const RpcParams& q = exprs.Params();
      std::vector<uint32_t> sources;
      for (const auto& s : q.at("sources"))
        sources.push_back(s.get<uint32_t>());
      const int count = IntParam(q.at("count"), "count");
      const bool link = q.value("link", true);
      const bool bound =
          !exprs.Text("count").empty() || !exprs.Text("step", 0).empty() ||
          !exprs.Text("step", 1).empty() || !exprs.Text("center", 0).empty() ||
          !exprs.Text("center", 1).empty() || !exprs.Text("angle_deg").empty();
      if (bound && !link)
        throw std::runtime_error(
            "pattern: an expression needs link: true -- a baked pattern "
            "keeps no op to hold it");
      if (bound && q.value("circular", false) && q.contains("angle"))
        throw std::runtime_error(
            "pattern: give the step angle as angle_deg with angle_deg_expr "
            "-- every angle expression is in degrees");
      const size_t opsBefore = sk->derived.size();
      const auto bindOp = [&] {
        if (!bound || sk->derived.size() <= opsBefore)
          return;
        sketch::DerivedOp& op = sk->derived.back();
        exprs.Bind("count", op.count.expr);
        const bool circular = op.kind == sketch::DerivedKind::CircularPattern;
        const char* vec = circular ? "center" : "step";
        exprs.Bind(vec, op.vecExpr[0], 0);
        exprs.Bind(vec, op.vecExpr[1], 1);
        if (circular)
          exprs.Bind("angle_deg", op.scalarExpr);
      };
      if (q.value("circular", false)) {
        const auto& c = q.at("center");
        // PER-STEP, and radians. Both halves were wrong in the MCP layer,
        // which called it "the total sweep in degrees" and passed it through
        // unconverted: a 3-instance pattern asked for 90 came out as 90
        // radians per step (folded, 335.6 degrees) instead of the 45-degree
        // steps the caller drew in their head. Two errors in one number, and
        // the sketch it builds looks deliberate.
        result.generated = IdsOf(sk->AddCircularPattern(
            sources, {c[0].get<double>(), c[1].get<double>()},
            AngleParam(q.contains("angle"), q.value("angle", 0.0),
                       q.contains("angle_deg"), q.value("angle_deg", 0.0),
                       "angle", "angle_deg", 0.0),
            count, link));
      } else {
        const auto& s = q.at("step");
        result.generated = IdsOf(sk->AddLinearPattern(
            sources, {s[0].get<double>(), s[1].get<double>()}, count, link));
      }
      bindOp();
    } else if (m == "offset") {
      std::vector<uint32_t> chain;
      for (const auto& s : p.at("chain"))
        chain.push_back(s.get<uint32_t>());
      const std::vector<uint32_t> made = sk->OffsetChain(
          chain, p.at("distance").get<double>(), p.value("join_arc", true));
      // Loud, as fillet is: an empty list read as success to a script.
      if (made.empty())
        throw std::runtime_error(
            "offset failed: the chain is not one closed loop of this "
            "sketch's entities, the distance is 0, or OpenCASCADE could not "
            "offset it (an inward offset past the loop's own size)");
      result.generated = IdsOf(made);
    } else if (m == "fillet") { // the branch's last op, named for the gate
      std::string whyNot;
      std::optional<glm::dvec2> nearUV;
      if (p.contains("near")) {
        const json& n = p.at("near");
        if (!n.is_array() || n.size() != 2 || !n[0].is_number() ||
            !n[1].is_number())
          throw std::runtime_error("fillet: near is [u, v] in sketch mm, got " +
                                   n.dump());
        nearUV = glm::dvec2(n[0].get<double>(), n[1].get<double>());
      }
      SketchFeature::CutReport report;
      double largest = 0.0;
      const double asked = p.at("radius").get<double>();
      const uint32_t arcId = sk->FilletCorner(
          p.at("entity1").get<uint32_t>(), p.at("entity2").get<uint32_t>(),
          asked, nearUV, &whyNot, &largest, &report);
      // A radius the corner is too small for is refused with the largest
      // that fits, as a feature's size is
      // (docs/scripting/rpc.md#structured-errors).
      if (arcId == 0 && largest > 0.0)
        throw remote::ContractError("fillet failed: " + whyNot,
                                    SketchFilletDiagnostic(asked, largest));
      if (arcId == 0) // loud, not {"arc_id": 0} — a silent no-op to a script
        throw std::runtime_error("fillet failed: " + whyNot);
      result.arc_id = arcId;
      std::vector<SplineReplaced>& replaced = result.replaced.emplace();
      for (const SketchFeature::CutReport::Replaced& r : report.replaced)
        replaced.push_back(SplineReplaced{r.spline, IdsOf(r.pieces)});
      result.dropped = CutDropsOf(report.dropped);
    }
    sketch::Solver solver;
    solver.Load(*sk);
    if (solver.Solve().ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    SetRegen(result, doc, preDigest);
    return remote::Answer(result);
  }
  if (m == "sketch_hull") {
    const bool hasSid = p.contains("sketch_id");
    const bool hasSk = p.contains("sketch");
    if (hasSid == hasSk)
      throw std::runtime_error(
          "sketch_hull: specify one of `sketch_id` or `sketch`, not both or "
          "neither");
    const uint64_t sketchId = hasSid ? p.at("sketch_id").get<uint64_t>()
                                     : p.at("sketch").get<uint64_t>();
    size_t index = 0;
    Feature* f = doc->FindFeatureById(sketchId, &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " + std::to_string(sketchId) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    const bool hasPts = p.contains("points");
    const bool hasEnts = p.contains("entities");
    if (hasPts == hasEnts)
      throw std::runtime_error(
          "sketch_hull: specify one of `points` or `entities`, not both or "
          "neither");
    std::vector<glm::dvec2> pts;
    std::vector<uint32_t> ents;
    if (hasPts) {
      const json& arr = p.at("points");
      if (!arr.is_array() || arr.empty())
        throw std::runtime_error(
            "sketch_hull: `points` must be a non-empty list of [u, v]");
      pts.reserve(arr.size());
      for (size_t i = 0; i < arr.size(); i++) {
        const json& pt = arr[i];
        if (!pt.is_array() || pt.size() != 2 || !pt[0].is_number() ||
            !pt[1].is_number())
          throw std::runtime_error("sketch_hull: points[" + std::to_string(i) +
                                   "] must be [u, v]");
        pts.emplace_back(pt[0].get<double>(), pt[1].get<double>());
      }
    } else {
      const json& arr = p.at("entities");
      if (!arr.is_array() || arr.empty())
        throw std::runtime_error(
            "sketch_hull: `entities` must be a non-empty list of entity ids");
      ents.reserve(arr.size());
      for (size_t i = 0; i < arr.size(); i++) {
        if (!arr[i].is_number_integer() || arr[i].get<int64_t>() <= 0)
          throw std::runtime_error("sketch_hull: entities[" +
                                   std::to_string(i) +
                                   "] must be a positive entity id");
        ents.push_back(arr[i].get<uint32_t>());
      }
    }
    const bool construction = p.value("construction", false);
    auto before = DocumentIO::FeatureToJson(*sk);
    const auto made = ui::AddSketchHull(*sk, pts, ents, construction);
    if (!made)
      throw std::runtime_error(made.error());
    SketchOpAnswer result;
    result.generated = IdsOf(*made);
    sketch::Solver solver;
    solver.Load(*sk);
    if (solver.Solve().ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    SetRegen(result, doc, preDigest);
    return remote::Answer(result);
  }
  if (m == "add_reference_image" || m == "calibrate_reference_image" ||
      m == "set_reference_image" || m == "delete_reference_image") {
    // Sketch reference underlays
    // (v49, docs/sketching/README.md#reference-images-underlays).
    // add:       {sketch_id, path, [at:[u,v]]|[origin:[u,v]],
    //             [units_per_pixel], [opacity], [rotation]|[rotation_deg],
    //             [show_always]}
    // calibrate: {sketch_id, image_id, p1:[u,v], p2:[u,v], distance,
    //             [align:"none"|"horizontal"|"vertical"]}
    // set:       {sketch_id, image_id, [opacity]|[hidden]|[rotation]|
    //             [units_per_pixel]|[at:[u,v]]|[origin:[u,v]]|[show_always]}
    // One placement convention in both: `at` is the image's centre and
    // `origin` its (0, 0) pixel corner (what is stored), and a turn is about
    // the centre. add used to take only the centre and set only the corner,
    // so a script placing by one and adjusting by the other moved the image
    // by half its turned extent.
    // delete:    {sketch_id, image_id}
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    auto before = DocumentIO::FeatureToJson(*sk);
    ReferenceImageAnswer result;
    // The sketch is edited IN PLACE below and committed as one command at
    // the end, so every parameter is read and checked before the first
    // edit: a type error on the last key used to leave the earlier ones
    // applied to the sketch with no undo step behind them
    // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
    const auto uv = [&p](const char* key) {
      const json& a = p.at(key);
      if (!a.is_array() || a.size() != 2 || !a[0].is_number() ||
          !a[1].is_number())
        throw std::runtime_error(std::string(key) +
                                 " is a point on the sketch plane, [u, v]; "
                                 "got " +
                                 a.dump());
      return glm::dvec2(a[0].get<double>(), a[1].get<double>());
    };
    // From the image's centre to its (0, 0) corner, turned with the image.
    const auto centreToCorner = [](const sketch::ReferenceImage& ri) {
      const glm::dvec2 half =
          0.5 * glm::dvec2(ri.widthPx, ri.heightPx) * ri.unitsPerPixel;
      const double c = std::cos(ri.rotation), sn = std::sin(ri.rotation);
      return -glm::dvec2(c * half.x - sn * half.y, sn * half.x + c * half.y);
    };
    const auto placement = [&](const sketch::ReferenceImage& ri) {
      const glm::dvec2 centre = ri.origin - centreToCorner(ri);
      result.at = std::array<double, 2>{centre.x, centre.y};
      result.origin = std::array<double, 2>{ri.origin.x, ri.origin.y};
    };

    if (m == "add_reference_image") {
      RefuseTwoPlacements(p);
      const std::string path = p.at("path").get<std::string>();
      const std::optional<double> unitsPerPixel =
          p.contains("units_per_pixel")
              ? std::optional<double>(p.at("units_per_pixel").get<double>())
              : std::nullopt;
      const double opacity = p.value("opacity", 0.5);
      // Centred on `at` (default the plane origin), or cornered on `origin`.
      const glm::dvec2 center =
          p.contains("at") ? uv("at") : glm::dvec2(0.0, 0.0);
      const std::optional<glm::dvec2> corner =
          p.contains("origin") ? std::optional<glm::dvec2>(uv("origin"))
                               : std::nullopt;
      // rpc-params: at, origin
      // Turned about that centre — the point the caller placed it by.
      const double rotation =
          AngleParam(p.contains("rotation"), p.value("rotation", 0.0),
                     p.contains("rotation_deg"), p.value("rotation_deg", 0.0),
                     "rotation", "rotation_deg", 0.0);
      const bool showAlways =
          p.contains("show_always") && p.at("show_always").get<bool>();
      std::ifstream in(path, std::ios::binary);
      if (!in)
        throw std::runtime_error("cannot open image: " + path);
      std::string data((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
      if (data.empty())
        throw std::runtime_error("empty image: " + path);
      std::vector<unsigned char> bytes(data.begin(), data.end());

      sketch::ReferenceImage img;
      int w = 0, h = 0, comp = 0;
      if (!stbi_info_from_memory(bytes.data(), static_cast<int>(bytes.size()),
                                 &w, &h, &comp))
        w = h = 0;
      if (const char* problem = ImageSizeProblem(w, h))
        throw std::runtime_error(std::string("cannot use image: ") + path +
                                 " is " + problem +
                                 " (accepted: " + kImageFormats + ", up to " +
                                 std::to_string(kMaxImageSide) + " px a side)");
      img.widthPx = w;
      img.heightPx = h;
      // Default scale: make the image ~4 plane units wide so it lands visible,
      // unless the caller pins one. (Recalibrated to a real dimension next.)
      img.unitsPerPixel = unitsPerPixel.value_or(w > 0 ? 4.0 / w : 0.01);
      img.opacity = opacity;
      img.rotation = rotation;
      img.showAlways = showAlways;
      const uint32_t id = sk->AddImage(img);
      sketch::ReferenceImage& ri = sk->images[sk->IndexOfImage(id)];
      // Stable asset name carrying the source extension, keyed in the doc
      // store.
      std::string ext = std::filesystem::path(path).extension().string();
      if (ext.empty())
        ext = ".png";
      ri.asset = std::to_string(sk->GetId()) + "-" + std::to_string(id) + ext;
      ri.origin = corner ? *corner : center + centreToCorner(ri);
      doc->SetAsset(ri.asset, std::move(bytes));
      result.image_id = id;
      result.width_px = ri.widthPx;
      result.height_px = ri.heightPx;
      result.asset = ri.asset;
      placement(ri);
    } else if (m == "calibrate_reference_image") {
      // The points reach RpcParams through uv()'s argument.
      // rpc-params: p1, p2
      const glm::dvec2 a = uv("p1");
      const glm::dvec2 b = uv("p2");
      const std::string al = p.value("align", std::string("none"));
      // Refused, not read as "none": a typo'd "vertcal" calibrated the
      // image without the rotation the caller asked for.
      if (al != "none" && al != "horizontal" && al != "vertical")
        throw std::runtime_error("unknown align '" + al +
                                 "' (expected one of: none, horizontal, "
                                 "vertical)");
      const int align = al == "horizontal" ? 0 : al == "vertical" ? 1 : -1;
      const uint32_t imageId = p.at("image_id").get<uint32_t>();
      const double distance = p.at("distance").get<double>();
      if (!sk->CalibrateImage(imageId, a, b, distance, align))
        throw std::runtime_error(
            "calibration failed (unknown image or coincident points)");
      result.ok = true;
    } else if (m == "set_reference_image") {
      const size_t ii = sk->IndexOfImage(p.at("image_id").get<uint32_t>());
      if (ii == std::numeric_limits<size_t>::max())
        throw std::runtime_error("no such image");
      RefuseTwoPlacements(p);
      // Onto a copy, put in place only once every key has been read.
      sketch::ReferenceImage ri = sk->images[ii];
      const glm::dvec2 centreBefore = ri.origin - centreToCorner(ri);
      if (p.contains("opacity"))
        ri.opacity = p.at("opacity").get<double>();
      if (p.contains("hidden"))
        ri.hidden = p.at("hidden").get<bool>();
      if (p.contains("show_always"))
        ri.showAlways = p.at("show_always").get<bool>();
      if (p.contains("rotation") || p.contains("rotation_deg"))
        ri.rotation =
            AngleParam(p.contains("rotation"), p.value("rotation", 0.0),
                       p.contains("rotation_deg"), p.value("rotation_deg", 0.0),
                       "rotation", "rotation_deg", ri.rotation);
      if (p.contains("units_per_pixel"))
        ri.unitsPerPixel = p.at("units_per_pixel").get<double>();
      // The corner as given, the centre as given, or -- a turn or a rescale
      // with neither -- the centre where it was.
      if (p.contains("origin"))
        ri.origin = uv("origin"); // rpc-params: origin
      else if (p.contains("at") || p.contains("rotation") ||
               p.contains("rotation_deg") || p.contains("units_per_pixel"))
        ri.origin = (p.contains("at") ? uv("at") : centreBefore) +
                    centreToCorner(ri); // rpc-params: at
      sk->images[ii] = ri;
      result.ok = true;
      placement(ri);
    } else if (m == "delete_reference_image") {
      // Orphaned pixel bytes stay in the doc store; save-time pruning drops
      // any asset no image references (and keeps redo working meanwhile).
      result.ok = sk->DeleteImage(p.at("image_id").get<uint32_t>());
    }
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    SetRegen(result, doc, preDigest);
    return remote::Answer(result);
  }
  if (m == "delete_entity") {
    // Remove a sketch entity by id, cleaning up dependent constraints; commit
    // one undoable edit. params: {sketch_id, entity_id}
    size_t index = 0;
    Feature* f =
        doc->FindFeatureById(p.at("sketch_id").get<uint64_t>(), &index);
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (!sk)
      throw std::runtime_error(
          "no sketch with id " +
          std::to_string(p.at("sketch_id").get<uint64_t>()) +
          ". Sketches here: " + FeatureCandidates(*doc, true) +
          " (ids come from add_feature results / get_state)");
    auto before = DocumentIO::FeatureToJson(*sk);
    const size_t dropped = sk->DeleteEntity(p.at("entity_id").get<uint32_t>());
    sketch::Solver solver;
    solver.Load(*sk);
    if (solver.Solve().ok)
      solver.WriteBack(sk->entities);
    sk->RegenerateDerived();
    doc->Regenerate();
    auto after = DocumentIO::FeatureToJson(*sk);
    const auto preDigest = BodyDigestJson(*doc);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after), *doc);
    EntityDeleted resp;
    resp.dropped_constraints = dropped;
    SetRegen(resp, doc, preDigest);
    return remote::Answer(resp);
  }
  return std::nullopt;
}

namespace {

// A parked best fit: answered on the frame once its job lands, by the
// commit the handler packed -- one undo step, or the refusal of a cancel.
class AlignWait : public Parking {
public:
  struct Run {
    std::function<AlignImportAnswer(ui::AppState&, const importalign::Result&,
                                    bool)>
        commit;
    importalign::Result result;
    std::string error;
    std::atomic<bool> done{false};
  };
  explicit AlignWait(std::shared_ptr<Run> run) : m_run(std::move(run)) {}
  Next Poll(ui::AppState&, const RpcParams&, json& answer) override;

private:
  std::shared_ptr<Run> m_run;
};

Parking::Next AlignWait::Poll(ui::AppState& state, const RpcParams&,
                              json& answer) {
  if (!m_run->done.load(std::memory_order_acquire))
    return Next::Wait;
  if (!m_run->error.empty())
    throw std::runtime_error(m_run->error);
  answer = remote::Answer(m_run->commit(state, m_run->result, true));
  return Next::Answer;
}

} // namespace

std::unique_ptr<Parking> ParkModelingRequest(ui::AppState& state,
                                             const std::string& m,
                                             const RpcParams& p) {
  if (m != "align_import" || !state.document)
    return nullptr;
  OffFrameAlign slot;
  g_offFrameAlign = &slot;
  try {
    (void)HandleModelingRpc(state, *state.document, m, p);
  } catch (...) {
    g_offFrameAlign = nullptr;
    return nullptr; // the handler refuses it again, in its own words
  }
  g_offFrameAlign = nullptr;
  // Not a best fit (answered as it was asked), or a key no handler read:
  // the server refuses that before anything starts.
  if (!slot.compute || !p.UnknownKeys().empty())
    return nullptr;
  auto run = std::make_shared<AlignWait::Run>();
  run->commit = std::move(slot.commit);
  auto bg = std::make_unique<ui::BackgroundJob>();
  bg->kind = "align";
  bg->label = slot.label;
  bg->cancellable = true;
  bg->fraction.store(0.0);
  ui::BackgroundJob* raw = bg.get();
  // Holds the job before it computes (tests only), so a smoke can cancel it
  // while it runs.
  int holdMs = 0;
  if (const char* ms = std::getenv("LOBOLE_TEST_ALIGN_MS"))
    holdMs = std::max(0, std::atoi(ms));
  bg->thread = std::thread([run, raw, holdMs,
                            compute = std::move(slot.compute)]() {
    for (int waited = 0; waited < holdMs && !raw->cancel.load(); waited += 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    try {
      run->result = compute(raw->cancel, raw->fraction);
    } catch (const std::exception& e) {
      run->error = e.what();
    }
    run->done.store(true, std::memory_order_release);
    raw->done.store(true); // last
  });
  bg->finish = [](ui::AppState&) { return true; };
  ui::StartBackgroundJob(state, std::move(bg));
  return std::make_unique<AlignWait>(std::move(run));
}

} // namespace remote
