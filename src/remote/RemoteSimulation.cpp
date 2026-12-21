// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteSimulation.h"
#include "remote/AnswerReadBack.h"

#include "cad/CADMaterials.h"
#include "core/Command.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/Units.h"
#include "core/fem/Calculix.h"
#include "core/fem/FemMemory.h"
#include "core/fem/FemMeshReport.h" // kCoarseWallMeasure
#include "core/fem/FemReferenceCases.h"
#include "core/fem/FemShellStudy.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "core/fem/FemTopo.h"
#include "core/fem/SimDocument.h"
#include "core/io/Serialization.h"
#include "core/io/SerializeSimulation.h" // LayupFromJson
#include "remote/RemoteBeam.h"
#include "remote/RemoteBeamSizing.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteProject.h" // RequireFreshTabName
#include "remote/RemoteShell.h"
#include "remote/results/SimulationResults.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // PartDocById, SnapshotAssembly, OccurrenceMatrix
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h" // AddPart, SetActivePart
#include "ui/DrawingActions.h" // ConfiguredPartDocument
#include "ui/ImportActions.h"
#include "ui/ProjectActions.h"
#include "ui/ReactionActions.h"
#include "ui/SimRunActions.h"
#include "ui/SimulationActions.h"
#include "ui/SimulationView.h"

#include <glm/gtc/quaternion.hpp>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using nlohmann::json;

namespace remote {

namespace {

// A static result's factor of safety against yield: the solve's own, which
// reads each material against its own yield where materials meet
// (docs/simulation/README.md#stress-where-materials-meet); on a result
// saved before it, the body's yield over the peak. 0 = none.
double FactorOfSafety(const fem::FemResults& r, double bodyYield) {
  if (r.factorOfSafety > 0)
    return r.factorOfSafety;
  return bodyYield > 0 && r.maxVonMises > 0 ? bodyYield / r.maxVonMises : 0.0;
}

// A study whose loads make a stress to settle and whose supports may be
// pins: a static one, and a buckling one, whose base state is a static
// solve (docs/simulation/README.md#buckling).
bool SettlesStress(fem::AnalysisType t) {
  return t == fem::AnalysisType::Static || t == fem::AnalysisType::Buckling;
}
// A roller's, held or cylindrical support's own keys
// (docs/simulation/README.md#rollers-held-directions-and-cylindrical-supports):
// `hold`, the list of directions held (a held support's x, y, z; a cylindrical
// one's radial, tangential, axial), a held support's `dx_mm`, `dy_mm`, `dz_mm`
// (each an expression too) and its `frame` (a Frame or datum, by id or
// name). Every key is refused on a type that does not take it.
void ReadFrameSupportParams(const RpcParams& p, fem::Load& l,
                            const Document& doc) {
  const bool held = l.type == fem::LoadType::Held;
  const bool roller = l.type == fem::LoadType::Roller;
  const char* type = fem::LoadTypeToString(l.type);
  if (p.contains("hold")) {
    if (roller)
      throw std::runtime_error("a roller holds its face's normal and takes "
                               "no `hold`; held directions are a `held` "
                               "support's");
    const char* const* names =
        held ? fem::kHeldAxisNames : fem::kCylindricalAxisNames;
    const json& h = p.at("hold");
    if (!h.is_array() || h.empty())
      throw std::runtime_error(std::string("`hold` is a list of the "
                                           "directions held: any of ") +
                               names[0] + ", " + names[1] + ", " + names[2]);
    for (const json& d : h) {
      int k = -1;
      for (int i = 0; i < 3; ++i)
        if (d.is_string() && d.get<std::string>() == names[i])
          k = i;
      if (k < 0)
        throw std::runtime_error(std::string("`hold` names ") + d.dump() +
                                 "; a " + type + " support holds " + names[0] +
                                 ", " + names[1] + " or " + names[2]);
      l.hold[k] = true;
    }
  } else if (!roller) {
    throw std::runtime_error(
        std::string("a ") + type + " support names the directions it holds: " +
        "`hold`, any of " + (held ? "x, y, z" : "radial, tangential, axial"));
  }
  for (int k = 0; k < 3; ++k) {
    const std::string key = std::string("d") + fem::kHeldAxisNames[k] + "_mm";
    if (!p.contains(key) && !p.contains(key + "_expr"))
      continue;
    if (!held)
      throw std::runtime_error("`" + key + "` is a held support's: a " + type +
                               " support holds at zero");
    if (!l.hold[k])
      throw std::runtime_error(
          "`" + key + "` is given but " + fem::kHeldAxisNames[k] +
          " is not in `hold`; hold it, or drop `" + key + "`");
    (void)ExprParam(p, key, l.prescribedMm[k]);
  }
  if (p.contains("frame")) {
    if (!held)
      throw std::runtime_error(std::string("`frame` is a held support's: a ") +
                               type + " support's directions are its face's");
    std::string listing;
    const Feature* f = datumframe::Find(doc, p.at("frame"), listing);
    if (f == nullptr)
      throw std::runtime_error(
          "no Frame, DatumPlane or DatumAxis " + p.at("frame").dump() +
          " on this part; there: " +
          (listing.empty() ? std::string("none (add_feature type Frame)")
                           : listing));
    l.frame = f->GetId();
  }
}

// A study whose run refines round a peak until it settles: a stress's, or
// a thermal study's temperature rise.
bool Converges(fem::AnalysisType t) {
  return SettlesStress(t) || t == fem::AnalysisType::Thermal;
}

// Which study a verb that ACTS ON one is addressing.
//
// `id` is what every other object in this API answers to — a mate, a
// section, a relation, a configuration, a CAM setup — and the study family
// was the one holdout, naming its own subject `study` in all 23 of its
// methods. Both work now, exactly as `remove_occurrence` takes `id` or
// `occurrence`. A verb that acts on something ELSE and merely names the
// study for context (add_load, add_refinement, set_result_display) still
// takes `study` only: there, `id` would mean the load or the refinement.
//
// Takes the VALUES, not the params object, so both key names stay visible
// at the call site — `rpc_params_gate` reads the handler for the keys it
// touches, and a helper that reached into `p` itself once made add_mate
// look as though it had quietly stopped accepting either.
uint64_t StudySubject(bool hasId, uint64_t id, bool hasStudy, uint64_t study) {
  if (hasId && hasStudy && id != study)
    throw std::runtime_error(
        "id and study name different studies — pass one of them");
  if (hasId)
    return id;
  if (hasStudy)
    return study;
  throw std::runtime_error(
      "which study? pass `id` (or `study`, which means the same here)");
}

// --- A study job by its id (docs/simulation/README.md#studies-as-jobs) ----

bool IsStudyJobKind(const std::string& kind) {
  return kind == "motion" || kind == "topo" || kind == "study" ||
         kind == "mesh" || kind == "check" || kind == "requirements" ||
         kind == "design_sweep" || kind == "optimize" || kind == "size_members";
}

// The study jobs there are to ask about: running, then recently ended.
std::string KnownStudyJobs(const ui::AppState& state) {
  std::vector<std::string> have;
  for (const ui::BackgroundJobInfo& j : ui::ListBackgroundJobs(state))
    if (IsStudyJobKind(j.kind))
      have.push_back(std::to_string(j.id) + " (" + j.kind + ", running)");
  for (const ui::FinishedJob& f : state.finishedJobs)
    if (IsStudyJobKind(f.kind))
      have.push_back(std::to_string(f.id) + " (" + f.kind + ", " + f.outcome +
                     ")");
  return KnownList(have);
}

[[noreturn]] void RefuseNotStudyJob(uint64_t id, const std::string& kind) {
  throw std::runtime_error("job " + std::to_string(id) + " is a '" + kind +
                           "' job, not a study -- background_jobs lists it and "
                           "cancel_background_job {kind} stops it");
}

// study_status {job} and cancel_study {job}: a running job reports how far
// it is (or is asked to stop); one that has ended reports how it ended. An
// id that names no study job is refused, naming the ones there are.
StudyStatus StudyJobOf(ui::AppState& state, uint64_t id, bool cancel) {
  StudyStatus out;
  if (ui::BackgroundJob* j = ui::FindBackgroundJobById(state, id)) {
    if (!IsStudyJobKind(j->kind))
      RefuseNotStudyJob(id, j->kind);
    out.job = id;
    out.kind = j->kind;
    out.study = j->studyId;
    if (cancel) {
      if (!j->cancellable)
        throw std::runtime_error("job " + std::to_string(id) +
                                 " cannot be cancelled");
      ui::CancelBackgroundJobById(state, id, "cancel_study");
      out.cancelled = true;
      return out;
    }
    const double elapsed = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - j->started)
                               .count();
    out.label = j->label;
    out.running = true;
    out.elapsed_seconds = elapsed;
    out.cancellable = j->cancellable;
    out.cancel_requested = j->cancel.load();
    out.outlives_client = j->owner == 0;
    const double fraction = j->fraction.load();
    out.fraction.emplace();
    if (fraction >= 0.0)
      *out.fraction = fraction;
    return out;
  }
  if (const ui::FinishedJob* f = ui::FinishedJobById(state, id)) {
    if (!IsStudyJobKind(f->kind))
      RefuseNotStudyJob(id, f->kind);
    if (cancel)
      throw std::runtime_error("job " + std::to_string(id) +
                               " has already ended (" + f->outcome +
                               "); there is nothing to cancel");
    out.job = id;
    out.kind = f->kind;
    out.study = f->studyId;
    out.label = f->label;
    out.running = false;
    out.outcome = f->outcome;
    out.seconds = f->seconds;
    if (!f->error.empty()) {
      out.error = f->error;
      if (const auto r = fem::MemoryRefusalIn(f->error)) {
        StudyMemoryRefusal m;
        m.stage = r->stage;
        m.need_bytes = r->needBytes;
        m.available_bytes = r->availableBytes;
        if (r->dofs > 0)
          m.dofs = r->dofs;
        if (r->elements > 0)
          m.elements = r->elements;
        out.refused_on_memory = m;
      }
    }
    if (!f->cancelReason.empty())
      out.cancel_reason = f->cancelReason;
    return out;
  }
  throw std::runtime_error("no study job " + std::to_string(id) +
                           "; study jobs: " + KnownStudyJobs(state));
}

// cancel_study {job}: the job asked to stop, as StudyJobOf answers it.
StudyCancelled StudyJobCancelled(ui::AppState& state, uint64_t id) {
  const StudyStatus job = StudyJobOf(state, id, true);
  StudyCancelled out;
  out.cancelled = true;
  out.job = job.job;
  out.kind = job.kind;
  out.study = job.study;
  return out;
}

// A load case named by `v` (its name, or its 0-based index) among `names`;
// refused naming the cases there are.
int CaseIndex(const std::vector<std::string>& names, const json& v) {
  std::string known;
  for (const std::string& n : names)
    known += (known.empty() ? "'" : ", '") + n + "'";
  if (names.empty())
    throw std::runtime_error("`case`: this study has no load cases");
  if (v.is_number_integer()) {
    const int k = IntParam(v, "case");
    if (k < 0 || k >= static_cast<int>(names.size()))
      throw std::runtime_error("`case` " + std::to_string(k) +
                               " is out of range; the cases are " + known);
    return k;
  }
  if (v.is_string())
    for (size_t k = 0; k < names.size(); ++k)
      if (names[k] == v.get<std::string>())
        return static_cast<int>(k);
  throw std::runtime_error("no load case " + v.dump() + "; the cases are " +
                           known);
}

// Why one body's result gives no strain (docs/simulation/README.md#strain);
// empty when it does. The strain is the stored stress through the body's
// isotropic compliance, so it is read only where that IS the strain: one
// linear material, small deformation.
std::string StrainRefusal(const fem::StudyBodyResult& b,
                          const fem::FemResults& r,
                          const CADMaterials::MaterialProperties& mp) {
  if (r.stress.empty())
    return "the result was saved without its stress tensor (before format "
           "v172) -- run_study with recompute: true";
  if (mp.youngGPa <= 0.0)
    return "the body's material has no Young's modulus";
  if (!b.mesh.tetDomain.empty())
    return "the mesh joins several materials, and the stress kept at a node "
           "where they meet does not say which one it is in";
  if (!r.plasticStrain.empty() ||
      (b.nonlinear.solved && b.nonlinear.plasticity))
    return "the result is plastic, so its stress is not its strain through "
           "the elastic modulus; the strain past yield is plastic_strain_max";
  if (b.nonlinear.solved && b.nonlinear.largeDeformation)
    return "the result is a large-deformation one, whose stress is not its "
           "strain through the small-strain compliance";
  return {};
}

// A printed part's build direction, `layer_normal` [x, y, z] in the part's
// frame (docs/simulation/README.md#printed-layers), as a unit vector.
// Refused unless it is three finite numbers that are not all zero.
glm::dvec3 LayerNormalOf(const json& v) {
  const char* what = "`layer_normal` is the build direction [x, y, z] in the "
                     "part's frame: the normal of the printed layers, which "
                     "need not be unit but cannot be zero";
  if (!v.is_array() || v.size() != 3)
    throw std::runtime_error(what);
  glm::dvec3 n(0.0);
  for (int k = 0; k < 3; ++k) {
    if (!v.at(k).is_number())
      throw std::runtime_error(what);
    n[k] = v.at(k).get<double>();
  }
  const double len = glm::length(n);
  if (!std::isfinite(len) || len <= 1e-12)
    throw std::runtime_error(what);
  return n / len;
}

// A static study's `converge` (docs/simulation/README.md
// #a-peak-that-has-settled): one of the three, or refused naming them.
// One body's nonlinear run, as study_results reports it.
SimNonlinearBody NonlinearBodyOf(const fem::StudyBodyResult::Nonlinear& n,
                                 double yieldMPa) {
  SimNonlinearBody out{};
  out.factor = n.factor;
  out.increments = n.increments;
  out.ccx_runs = n.ccxRuns;
  for (const auto& [f, u] : n.curve)
    out.curve.push_back(SimNonlinearPoint{f, u});
  out.equilibrium = SimNonlinearEquilibrium{n.residualCriterion, n.imbalance,
                                            fem::kNonlinearBalance};
  if (n.firstYieldFactor > 0)
    out.first_yield_factor = n.firstYieldFactor;
  else if (yieldMPa > 0)
    out.first_yield_factor.emplace();
  // A contact run (docs/simulation/README.md#contact).
  out.large_deformation = n.largeDeformation;
  if (n.stabilization > 0)
    out.stabilization = n.stabilization;
  // A plastic run (docs/simulation/README.md#plasticity).
  if (n.plasticity) {
    SimNonlinearPlasticity p{};
    p.unloaded = n.unloaded;
    p.strain_limit = n.strainLimit;
    p.collapsed = n.collapsed;
    if (n.collapsed)
      p.collapse_bracket = std::array<double, 2>{n.factor, n.collapseHigh};
    out.plasticity = std::move(p);
  }
  if (n.snapped)
    out.snapped = SimNonlinearSnapped{n.snappedFrom, n.snappedTo};
  if (n.snapThrough) {
    out.max_factor = n.maxFactor;
    out.linear_factor = n.linearFactor;
    out.imperfection_mm = n.imperfectionMm;
    out.imperfection = n.imperfectionGiven
                           ? "stated"
                           : "derived: a tenth of the wall the first mode "
                             "bends (a thousandth of the part's size where "
                             "no wall is measured)";
    out.deflection_limit_mm = n.deflectionLimitMm;
    out.peak_at = n.peakAt;
    if (n.peakAt == "none") {
      out.peak_factor.emplace();
      out.why_none = n.none;
    } else {
      out.peak_factor = n.peakFactor;
      out.peak_bracket = std::array<double, 2>{n.peakLow, n.peakHigh};
    }
  }
  return out;
}

// set_study's `nonlinear` (docs/simulation/README.md#nonlinear-static):
// null or false is linear; an object states the whole of it.
fem::Nonlinear NonlinearOf(const json& v) {
  fem::Nonlinear nl;
  if (v.is_null() || (v.is_boolean() && !v.get<bool>()))
    return nl;
  if (!v.is_object())
    throw std::runtime_error(
        "nonlinear is {large_deformation?, plasticity?, increments?, "
        "snap_through?, imperfection_mm?, deflection_limit_mm?}, or null for "
        "a linear study");
  for (const auto& [k, _] : v.items())
    if (k != "large_deformation" && k != "plasticity" && k != "increments" &&
        k != "snap_through" && k != "imperfection_mm" &&
        k != "deflection_limit_mm")
      throw std::runtime_error("nonlinear has no key '" + k +
                               "' (it takes large_deformation, plasticity, "
                               "increments, snap_through, imperfection_mm, "
                               "deflection_limit_mm)");
  const auto flag = [&](const char* k) {
    if (!v.contains(k))
      return false;
    if (!v.at(k).is_boolean())
      throw std::runtime_error(std::string("nonlinear ") + k +
                               " is true or false");
    return v.at(k).get<bool>();
  };
  const auto mm = [&](const char* k, bool& has) {
    has = v.contains(k);
    if (!has)
      return 0.0;
    if (!v.at(k).is_number())
      throw std::runtime_error(std::string("nonlinear ") + k +
                               " is a number of millimetres");
    return v.at(k).get<double>();
  };
  nl.largeDeformation = flag("large_deformation");
  nl.plasticity = flag("plasticity");
  nl.snapThrough = flag("snap_through");
  if (v.contains("increments")) {
    nl.increments = IntParam(v.at("increments"), "nonlinear increments");
    if (nl.increments < 1)
      throw std::runtime_error("nonlinear increments is at least 1");
  }
  nl.imperfectionMm = mm("imperfection_mm", nl.hasImperfection);
  nl.deflectionLimitMm = mm("deflection_limit_mm", nl.hasDeflectionLimit);
  return nl;
}

// The faces of a solved mesh that lie on `face` (world coordinates, as an
// assembly study's placed bodies are): every boundary facet whose six nodes
// are on it, within a millionth of the mesh's size (the placement's float
// rounding) and never under 1e-4 mm. How an assembly study's probe finds a
// part's face in the imprinted fuse it meshed, whose faces are not the
// part's.
std::vector<int> MeshFacesOn(const fem::FemMesh& mesh,
                             const TopoDS_Shape& face) {
  std::vector<int> out;
  if (mesh.nodes.empty())
    return out;
  glm::dvec3 lo = mesh.nodes[0], hi = mesh.nodes[0];
  for (const glm::dvec3& n : mesh.nodes) {
    lo = glm::min(lo, n);
    hi = glm::max(hi, n);
  }
  const double tol = std::max(1e-4, 1e-6 * glm::length(hi - lo));
  Bnd_Box box;
  BRepBndLib::Add(face, box);
  box.Enlarge(tol);
  std::map<int, bool> onIt; // node -> on the face
  const auto nodeOn = [&](int n) {
    if (const auto it = onIt.find(n); it != onIt.end())
      return it->second;
    const glm::dvec3& q = mesh.nodes[n];
    bool on = false;
    if (!box.IsOut(gp_Pnt(q.x, q.y, q.z))) {
      BRepExtrema_DistShapeShape d(
          BRepBuilderAPI_MakeVertex(gp_Pnt(q.x, q.y, q.z)).Vertex(), face);
      on = d.IsDone() && d.Value() <= tol;
    }
    onIt[n] = on;
    return on;
  };
  for (const fem::FemMesh::BoundaryTri& t : mesh.boundary) {
    if (std::find(out.begin(), out.end(), t.faceIndex) != out.end())
      continue;
    bool all = true;
    for (int n : t.nodes)
      all = all && nodeOn(n);
    if (all)
      out.push_back(t.faceIndex);
  }
  return out;
}

// add_study's and set_study's `material`: the study's own constants, or null
// for each body's library material. The file's reader, so the wire and the
// file refuse the same things in the same words.
std::optional<fem::StudyMaterial> StudyMaterialOf(const json& v) {
  if (v.is_null())
    return std::nullopt;
  return DocumentIO::StudyMaterialFromJson(v);
}

// set_study's thermal_load: {from_study, stress_free_c?}, {uniform_c,
// stress_free_c}, {field_c, stress_free_c}, or null. A field is read against
// `symbols` here, so one that does not parse or names nothing is refused. A
// from_study that names no thermal study of the part is refused here, naming
// those it has; on an assembly (no `doc`) a from_study is refused outright,
// since an assembly solves no heat.
fem::ThermalLoad ThermalLoadOf(const json& v, const fem::SimDocument* doc,
                               uint64_t self, const SymbolTable& symbols) {
  fem::ThermalLoad tl;
  if (v.is_null())
    return tl;
  if (!v.is_object())
    throw std::runtime_error(
        "thermal_load is {from_study, stress_free_c?} (a thermal study's "
        "temperature), {uniform_c, stress_free_c}, {field_c, "
        "stress_free_c}, or null for none");
  for (const auto& [key, _] : v.items())
    if (key != "from_study" && key != "uniform_c" && key != "field_c" &&
        key != "stress_free_c")
      throw std::runtime_error("thermal_load does not take `" + key +
                               "`; it takes from_study, uniform_c, field_c "
                               "and stress_free_c");
  if (v.contains("from_study") + v.contains("uniform_c") +
          v.contains("field_c") !=
      1)
    throw std::runtime_error("thermal_load is EITHER {from_study} (a thermal "
                             "study's temperature) OR {uniform_c, "
                             "stress_free_c} (one temperature everywhere) OR "
                             "{field_c, stress_free_c} (an expression of "
                             "x_mm, y_mm and z_mm)");
  const auto number = [&](const char* key) {
    if (!v.at(key).is_number())
      throw std::runtime_error(std::string("thermal_load ") + key +
                               " is a number, degrees C");
    return v.at(key).get<double>();
  };
  if (v.contains("from_study")) {
    tl.kind = fem::ThermalLoad::Kind::FromStudy;
    if (doc == nullptr) {
      fem::Study probe;
      probe.thermalLoad = tl;
      throw std::runtime_error(fem::AssemblyThermalRefusal(probe));
    }
    tl.fromStudy = v.at("from_study").get<uint64_t>();
    const fem::Study* src = doc->FindStudy(tl.fromStudy);
    if (src == nullptr || src->type != fem::AnalysisType::Thermal ||
        tl.fromStudy == self) {
      std::string names;
      for (const fem::Study& st : doc->GetStudies())
        if (st.type == fem::AnalysisType::Thermal)
          names += (names.empty() ? "" : ", ") + std::to_string(st.id) + " ('" +
                   st.name + "')";
      throw std::runtime_error(
          "thermal_load from_study " + std::to_string(tl.fromStudy) +
          " is not a thermal study of this part (it has: " +
          (names.empty() ? "none" : names) + ")");
    }
  } else if (v.contains("field_c")) {
    if (!v.at("field_c").is_string())
      throw std::runtime_error(
          "thermal_load field_c is the text of an expression of x_mm, y_mm "
          "and z_mm, degrees C (one temperature everywhere is uniform_c)");
    tl.kind = fem::ThermalLoad::Kind::Field;
    tl.fieldC = v.at("field_c").get<std::string>();
    std::string why;
    if (!fem::ResolveThermalField(tl, symbols, &why))
      throw std::runtime_error("thermal_load field_c '" + tl.fieldC +
                               "': " + why);
    tl.fieldVariables.clear(); // read again at each run
  } else {
    tl.kind = fem::ThermalLoad::Kind::Uniform;
    tl.uniformC = number("uniform_c");
  }
  if (v.contains("stress_free_c")) {
    tl.hasStressFree = true;
    tl.stressFreeC = number("stress_free_c");
  } else if (tl.kind == fem::ThermalLoad::Kind::FromStudy &&
             !fem::DerivedStressFree(*doc->FindStudy(tl.fromStudy))) {
    throw std::runtime_error(
        "thermal_load needs stress_free_c: thermal study " +
        std::to_string(tl.fromStudy) +
        "'s convections do not share one ambient for the part to have been "
        "at before it was heated");
  }
  return tl;
}

fem::ConvergeMode ConvergeOf(const json& v) {
  fem::ConvergeMode mode;
  if (!v.is_string() ||
      !fem::ConvergeModeFromString(v.get<std::string>(), mode))
    throw std::runtime_error("converge " + v.dump() +
                             " is not one of: " + fem::kConvergeModeNames);
  return mode;
}

// Why a result's peak is not settled, in words; empty when it is.
std::string NotConvergedWhy(const fem::Convergence& c) {
  if (!c.checked)
    return "not checked: " +
           (c.why.empty() ? std::string("no check ran") : c.why);
  if (c.converged)
    return {};
  if (c.stopped == "time") {
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "stopped for time: a step took %.1f s, past "
                  "converge_auto_s",
                  c.stoppedSeconds);
    return buf;
  }
  if (c.stopped == "failed")
    return "a refinement failed: " + c.why;
  char buf[160];
  std::snprintf(buf, sizeof buf, "still moving %.1f %% after %d refinements",
                c.lastChangePct, static_cast<int>(c.steps.size()) - 1);
  return buf;
}

// What a static result says of its convergence check, `convergence`
// {status: converged | not converged | not checked, ...}.
SimConvergence ConvergenceOf(const fem::Convergence& c) {
  SimConvergence out{};
  if (!c.checked) {
    out.status = "not checked";
    out.why = c.why.empty() ? "the result was solved without a "
                              "convergence check (saved before it, or "
                              "a static study of a topology result)"
                            : c.why;
    out.reason = "not checked: " + *out.why;
    return out;
  }
  out.status = c.converged ? "converged" : "not converged";
  out.converged = c.converged;
  if (!c.converged)
    out.reason = NotConvergedWhy(c);
  if (!c.stopped.empty())
    out.stopped = c.stopped;
  if (c.stopped == "time")
    out.stopped_seconds = c.stoppedSeconds;
  if (!c.why.empty())
    out.why = c.why;
  out.last_change_pct = c.lastChangePct;
  if (c.hasLayerNormal)
    out.layer_normal = Xyz(c.layerNormal);
  out.steps.emplace();
  for (const fem::ConvergenceStep& st : c.steps) {
    SimConvergenceStep row{};
    for (const fem::ConvergenceRefinement& r : st.refined)
      row.refined.push_back(SimConvergenceRefinement{r.body, r.face, r.sizeMm});
    row.nodes = st.nodes;
    row.seconds = st.seconds;
    for (const fem::ConvergencePeak& pk : st.peaks)
      row.peaks.push_back(
          SimConvergencePeak{pk.body, pk.quantity, pk.away, pk.mpa});
    out.steps->push_back(std::move(row));
  }
  return out;
}

// An occurrence of an assembly subject, by id or by name.
const Occurrence& OccurrenceIn(const AssemblyDocument* asmDoc, const json& v,
                               const char* what) {
  if (!asmDoc)
    throw std::runtime_error(std::string(what) +
                             " names an occurrence, which only an "
                             "assembly's study has");
  if (v.is_number_unsigned() || v.is_number_integer()) {
    const Occurrence* occ = asmDoc->FindById(v.get<uint64_t>());
    if (!occ)
      throw std::runtime_error(std::string(what) + ": no occurrence with id " +
                               std::to_string(v.get<uint64_t>()) +
                               " (list_occurrences names them)");
    return *occ;
  }
  if (v.is_string()) {
    if (const Occurrence* occ = UniqueNamed(
            asmDoc->GetOccurrences(), v.get<std::string>(), what,
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; }))
      return *occ;
    throw std::runtime_error(std::string(what) + ": no occurrence named '" +
                             v.get<std::string>() +
                             "' (list_occurrences names them)");
  }
  throw std::runtime_error(std::string(what) + " is an occurrence id or name");
}

// A participants table, the whole list at once (a role table is one
// statement, not a sequence of edits): [{occurrence, role, mesh_size?,
// friction?}], refused naming what is wrong before anything changes.
std::vector<fem::Participant> ParticipantsOf(const AssemblyDocument* asmDoc,
                                             const json& list) {
  if (!list.is_array())
    throw std::runtime_error(
        "participants is a list of {occurrence, role: "
        "meshed|bonded|contact|rigid|ignored, mesh_size?, friction?}");
  std::vector<fem::Participant> out;
  for (const json& pj : list) {
    if (!pj.is_object() || !pj.contains("occurrence"))
      throw std::runtime_error(
          "each participant is {occurrence, role, mesh_size?}");
    for (const auto& [key, value] : pj.items()) {
      (void)value;
      if (key != "occurrence" && key != "role" && key != "mesh_size" &&
          key != "mesh_size_expr" && key != "friction")
        throw std::runtime_error("a participant has no '" + key +
                                 "'; it is {occurrence, role, mesh_size?, "
                                 "mesh_size_expr?, friction?}");
    }
    fem::Participant pt;
    const Occurrence& occ =
        OccurrenceIn(asmDoc, pj.at("occurrence"), "participant");
    pt.occurrenceId = occ.id;
    const std::string role = pj.value("role", std::string{"rigid"});
    if (!fem::ParticipantRoleFromString(role, pt.role))
      throw std::runtime_error(
          "participant role '" + role +
          "' is not one of meshed, bonded, contact, rigid, ignored");
    if (pj.contains("friction")) {
      if (pt.role != fem::ParticipantRole::Contact)
        throw std::runtime_error(
            "friction is a contact participant's (role: contact)");
      if (!pj.at("friction").is_number())
        throw std::runtime_error(
            "friction is a number: the coefficient, unitless");
      pt.friction = pj.at("friction").get<double>();
    }
    (void)ReadExprParam(pj, "mesh_size", pt.meshSize);
    for (const fem::Participant& have : out)
      if (have.occurrenceId == pt.occurrenceId)
        throw std::runtime_error("participant " + occ.name +
                                 " is listed twice");
    out.push_back(std::move(pt));
  }
  return out;
}

// Where the studies live: a simulation document (a tab of its own,
// docs/simulation/README.md#the-simulation-document-core), named by the
// call's `simulation` or found from the tab in front (ResolveHost). Its
// subject -- a part, or an assembly -- is read through `part` and `asmDoc`
// and never edited here. Every edit is a SimSlotUndoGuard step on the
// simulation's own tab, whether or not it is in front.
// The assembly tab, reaction case and mate a mate_reaction load names
// (docs/simulation/README.md#a-load-from-a-reaction-case), each by id or
// name, refused naming what there is.
struct ReactionSource {
  const AssemblyDocument* asmDoc = nullptr;
  uint64_t assembly = 0;
  const ReactionCase* reactionCase = nullptr;
};
ReactionSource ReactionSourceOf(ui::AppState& state, const json& assemblyArg,
                                const json* caseArg) {
  ReactionSource out;
  const size_t slot = ResolveSlotIndex(state, assemblyArg);
  out.asmDoc = ui::SlotAssembly(state, slot);
  if (out.asmDoc == nullptr)
    throw std::runtime_error("'" + state.parts[slot].name +
                             "' is not an assembly: a reaction case is an "
                             "assembly's");
  out.assembly = state.parts[slot].id;
  if (caseArg == nullptr)
    return out;
  for (const ReactionCase& c : out.asmDoc->GetReactionCases())
    if ((caseArg->is_string() && c.name == caseArg->get<std::string>()) ||
        (caseArg->is_number_unsigned() && c.id == caseArg->get<uint64_t>()))
      out.reactionCase = &c;
  if (out.reactionCase == nullptr) {
    std::string have;
    for (const ReactionCase& c : out.asmDoc->GetReactionCases())
      have += (have.empty() ? "" : ", ") + std::to_string(c.id) + " (" +
              c.name + ")";
    throw std::runtime_error("'" + state.parts[slot].name +
                             "' has no reaction case " + caseArg->dump() +
                             "; its cases: " + (have.empty() ? "none" : have));
  }
  return out;
}

const Mate& MateNamed(const AssemblyDocument& asmDoc, const json& arg) {
  for (const Mate& m : asmDoc.GetMates())
    if ((arg.is_string() && m.name == arg.get<std::string>()) ||
        (arg.is_number_unsigned() && m.id == arg.get<uint64_t>()))
      return m;
  std::string have;
  for (const Mate& m : asmDoc.GetMates())
    have +=
        (have.empty() ? "" : ", ") + std::to_string(m.id) + " (" + m.name + ")";
  throw std::runtime_error("the assembly has no mate " + arg.dump() +
                           "; its mates: " + (have.empty() ? "none" : have));
}

struct Host {
  ui::AppState& state;
  Document* part = nullptr;                 // the subject, when a part
  const AssemblyDocument* asmDoc = nullptr; // the subject, when an assembly
  fem::SimDocument* sim = nullptr;
  uint64_t simSlot = 0;

  bool IsAssembly() const { return asmDoc != nullptr; }
  const std::vector<fem::Study>& Studies() const { return sim->GetStudies(); }
  // A RUN's access (StudyForRun): meshing and solving write the study's
  // transient fields. An edit is Modify, below.
  fem::Study* Find(uint64_t id) { return sim->StudyForRun(id); }
  fem::Study& Require(uint64_t id) {
    fem::Study* s = Find(id);
    if (!s)
      throw std::runtime_error("no such study");
    return *s;
  }
  const fem::StudyRuntime* Results(uint64_t id) const {
    return sim->StudyResults(id);
  }
  bool Stale(uint64_t id) { return ui::SimStudyStale(state, *sim, id); }
  uint64_t AllocateId() { return sim->AllocateId(); }
  const SymbolTable& Symbols() const {
    return part ? part->Symbols() : state.projectSymbols;
  }
  const fem::Study& Add(const std::string& name, fem::AnalysisType type) {
    return sim->AddStudy(name, type);
  }
  void Remove(uint64_t id) {
    Require(id);
    sim->RemoveStudy(id);
  }
  // One mutation of one study (the call's SimSlotUndoGuard records it). The
  // roles are the document's: a study's `participants` edit lands there.
  void Modify(uint64_t id, const std::string& desc,
              const std::function<void(fem::Study&)>& mutate) {
    (void)desc;
    fem::Study copy = Require(id);
    copy.participants = sim->Roles();
    mutate(copy); // may throw, before anything changed
    const auto same = [](const std::vector<fem::Participant>& a,
                         const std::vector<fem::Participant>& b) {
      if (a.size() != b.size())
        return false;
      for (size_t i = 0; i < a.size(); i++)
        if (a[i].occurrenceId != b[i].occurrenceId || a[i].role != b[i].role ||
            a[i].friction != b[i].friction ||
            a[i].meshSize.value != b[i].meshSize.value ||
            a[i].meshSize.expr != b[i].meshSize.expr)
          return false;
      return true;
    };
    if (!same(copy.participants, sim->Roles()))
      sim->SetRoles(copy.participants);
    copy.participants.clear();
    sim->ReplaceStudy(std::move(copy));
  }
  // A study as the RPCs report it: its document's roles as its participants.
  fem::Study Shown(const fem::Study& s) const {
    fem::Study out = s;
    if (asmDoc != nullptr)
      out.participants = sim->Roles();
    return out;
  }
  // The material of a solved body, for the factor of safety: a part's body
  // by index, an assembly's meshed occurrence's placed body by index.
  std::string BodyMaterial(const fem::Study& s, int bodyIndex) {
    (void)s;
    const std::vector<Body>& bodies =
        part != nullptr ? part->GetBodies() : MeshedBodies();
    return bodyIndex >= 0 && bodyIndex < (int)bodies.size()
               ? bodies[bodyIndex].material
               : std::string{};
  }
  // On an assembly, the meshed participant's placed bodies, walked once a
  // call: the subject's context flattens the whole assembly, and a result
  // asks a material per body.
  const std::vector<Body>& MeshedBodies() {
    if (!meshedBodies) {
      meshedBodies.emplace();
      for (const fem::Participant& pt : sim->Roles())
        if (pt.role == fem::ParticipantRole::Meshed) {
          const fem::SimContext ctx = ui::SimContextFor(state, *sim);
          if (ctx.placedBodies)
            *meshedBodies = ctx.placedBodies(pt.occurrenceId);
          break;
        }
    }
    return *meshedBodies;
  }
  std::optional<std::vector<Body>> meshedBodies;
  // An occurrence of the assembly, by id or by name.
  const Occurrence& OccurrenceOf(const json& v, const char* what) {
    return OccurrenceIn(asmDoc, v, what);
  }
  std::string OccurrenceName(uint64_t id) const {
    const Occurrence* occ = asmDoc ? asmDoc->FindById(id) : nullptr;
    return occ ? occ->name : std::to_string(id);
  }
};

// The names of simulation tabs, for a refusal that lists them.
std::string SimulationNames(const ui::AppState& state,
                            const std::vector<size_t>& slots) {
  std::string out;
  for (size_t k : slots)
    out += (out.empty() ? "'" : ", '") + state.parts[k].name + "' (" +
           std::to_string(state.parts[k].id) + ")";
  return out;
}

// Which simulation a call acts on (docs/scripting/rpc.md#simulations): the
// `simulation` it names (a simulation tab's name or id); else the simulation
// tab in front; else the one simulation of the part or assembly in front --
// several are refused, naming them. 0 when the part or assembly in front
// has none (MakeFirstSimulation makes one for add_study).
const ui::PartSlot& SubjectSlotOf(ui::AppState& state, const json& v);

// The part or assembly a call names as `subject` (add_study's), else the
// one in front; null when the tab in front is neither.
const ui::PartSlot* SubjectOrFront(ui::AppState& state, const RpcParams& p) {
  if (p.contains("subject"))
    return &SubjectSlotOf(state, p.at("subject"));
  if (state.activePart < 0 ||
      static_cast<size_t>(state.activePart) >= state.parts.size() ||
      (!state.document && !state.assembly))
    return nullptr;
  return &state.parts[state.activePart];
}

uint64_t ResolveSimulationSlot(ui::AppState& state, const RpcParams& p) {
  std::vector<size_t> all;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == ui::DocKind::Simulation)
      all.push_back(i);
  if (p.contains("simulation")) {
    const json& v = p.at("simulation");
    for (size_t k : all)
      if ((v.is_string() && state.parts[k].name == v.get<std::string>()) ||
          (v.is_number_unsigned() && state.parts[k].id == v.get<uint64_t>()))
        return state.parts[k].id;
    if (!v.is_string() && !v.is_number_unsigned())
      throw std::runtime_error(
          "simulation is a simulation tab's name or id (list_parts lists "
          "them as type \"simulation\")");
    throw std::runtime_error(
        "no simulation " + v.dump() + " (the project has: " +
        (all.empty() ? std::string("none") : SimulationNames(state, all)) +
        ")");
  }
  // A `subject` names the part or assembly whose simulation is meant, in
  // front or not: what a read of another part leaves in front is not the
  // call's business.
  if (!p.contains("subject"))
    if (const uint64_t front = ui::ActiveSimSlotId(state))
      return front;
  if (SubjectOrFront(state, p) == nullptr) {
    const char* kind = state.drawing ? "a drawing"
                       : state.job   ? "a job"
                                     : "not a part";
    throw std::runtime_error(
        "the active document is " + std::string(kind) +
        "; studies live in a simulation of a part or an assembly -- switch to "
        "one of those tabs, or name it with `simulation`");
  }
  const ui::PartSlot& front = *SubjectOrFront(state, p);
  const std::vector<size_t> mine = ui::SimulationSlotsFor(state, front.id);
  if (mine.size() > 1)
    throw std::runtime_error("'" + front.name + "' has " +
                             std::to_string(mine.size()) +
                             " simulations: " + SimulationNames(state, mine) +
                             " -- name one with `simulation` "
                             "(list_simulations lists them)");
  if (mine.size() == 1)
    return state.parts[mine.front()].id;
  return 0;
}

// add_study's or enter_simulation's first simulation of the part or the
// assembly in front, made once what the call is given is checked.
uint64_t MakeFirstSimulation(ui::AppState& state, const std::string& m,
                             const RpcParams& p) {
  const ui::PartSlot* subject = SubjectOrFront(state, p);
  if (subject == nullptr)
    throw std::runtime_error("studies live in a simulation of a part or an "
                             "assembly: name one with `subject`");
  const bool onAssembly = subject->kind == ui::DocKind::Assembly;
  if (m == "add_study") {
    (void)p.value("name", std::string{}); // read: a wrong type refuses here
    fem::AnalysisType type = fem::AnalysisType::Static;
    const std::string want = p.contains("type")
                                 ? p.at("type").get<std::string>()
                                 : p.value("kind", std::string{});
    if ((p.contains("kind") || p.contains("type")) &&
        !fem::AnalysisTypeFromString(want, type))
      throw std::runtime_error("study type '" + want +
                               "' is not one of: " + fem::kAnalysisTypeNames);
    if (type == fem::AnalysisType::Topology && onAssembly)
      throw std::runtime_error("topology optimisation is a part study; an "
                               "assembly study is static or modal");
    if (type == fem::AnalysisType::Thermal && onAssembly)
      throw std::runtime_error(
          "a thermal study is a part study's: an assembly study does not "
          "solve heat yet (docs/simulation/README.md#not-done)");
    if (p.contains("material"))
      (void)StudyMaterialOf(p.at("material"));
    if (p.contains("model")) {
      fem::StudyModel model = fem::StudyModel::Solid;
      const std::string want = p.at("model").get<std::string>();
      if (!fem::StudyModelFromString(want, model))
        throw std::runtime_error("model '" + want +
                                 "' is not one of: " + fem::kStudyModelNames);
      if (const std::string why = fem::StudyModelRefusal(model, type);
          !why.empty())
        throw std::runtime_error(why);
      if (model == fem::StudyModel::Beam && onAssembly)
        throw std::runtime_error("a beam study is a part's: it reads one "
                                 "part's tube members");
    }
  } else if (p.contains("study")) {
    throw std::runtime_error("no such study");
  }
  return ui::SimulationSlotFor(state, subject->id, true);
}

// A display call's simulation, brought forward and in simulation mode.
void ShowSimulation(ui::AppState& state, uint64_t simSlot) {
  if (ui::ActiveSimSlotId(state) != simSlot)
    if (const auto at = ui::SlotIndexById(state, simSlot))
      ui::SetActivePart(state, *at);
  ui::EnterSimulation(state);
}

// The host for a simulation slot: its document and its subject.
Host HostOf(ui::AppState& state, uint64_t simSlot) {
  Host host{state};
  host.simSlot = simSlot;
  host.sim = ui::SimBySlotId(state, simSlot);
  if (host.sim == nullptr)
    throw std::runtime_error("no such simulation");
  const fem::SimSubject& subject = host.sim->Subject();
  if (subject.kind == fem::SubjectKind::Assembly)
    host.asmDoc = ui::AssemblyDocById(state, subject.docId);
  else
    host.part = ui::PartDocById(state, subject.docId);
  if (host.part == nullptr && host.asmDoc == nullptr)
    throw std::runtime_error("the subject of this simulation ('" +
                             subject.name + "') is gone");
  return host;
}

// A simulation's subject named by a call (add_simulation's and
// list_simulations' `subject`): a part's or an assembly's tab, by name or id.
const ui::PartSlot& SubjectSlotOf(ui::AppState& state, const json& v) {
  const ui::PartSlot& slot = state.parts[ResolveSlotIndex(state, v)];
  if (slot.kind != ui::DocKind::Part && slot.kind != ui::DocKind::Assembly)
    throw std::runtime_error("subject: '" + slot.name +
                             "' is not a part or an assembly; a simulation "
                             "analyses one of those");
  return slot;
}

// What add_simulation and set_simulation set, each read and checked
// before anything changes
// (docs/scripting/rpc.md#a-refused-call-changes-nothing).
struct SimSettings {
  std::optional<uint64_t> configuration;
  std::optional<ExprValue> meshSize;
  std::optional<std::vector<fem::Participant>> roles;
};

SimSettings ReadSimSettings(ui::AppState& state, const fem::SimSubject& subject,
                            const RpcParams& p) {
  SimSettings out;
  const bool assembly = subject.kind == fem::SubjectKind::Assembly;
  const Document* part =
      assembly ? nullptr : ui::PartDocById(state, subject.docId);
  const AssemblyDocument* asmDoc =
      assembly ? ui::AssemblyDocById(state, subject.docId) : nullptr;
  if (part == nullptr && asmDoc == nullptr)
    throw std::runtime_error("the subject of this simulation ('" +
                             subject.name + "') is gone");
  if (p.contains("configuration")) {
    const json& c = p.at("configuration");
    if (!c.is_string() && !c.is_number_unsigned())
      throw std::runtime_error(
          "configuration is a configuration's name or id (0 or \"\" = the "
          "subject's active one)");
    const bool active = (c.is_number_unsigned() && c.get<uint64_t>() == 0) ||
                        (c.is_string() && c.get<std::string>().empty());
    if (active) {
      out.configuration = 0;
    } else if (assembly) {
      throw std::runtime_error(
          "an assembly simulation analyses the assembly as it stands; "
          "analysing one of its configurations is not built yet "
          "(configuration takes 0 here)");
    } else {
      std::string known;
      uint64_t id = 0;
      if (c.is_string()) {
        if (const Configuration* cfg = UniqueNamed(
                part->GetConfigurations(), c.get<std::string>(),
                "configuration of '" + subject.name + "'",
                [](const Configuration& x) -> const std::string& {
                  return x.name;
                },
                [](const Configuration& x) { return x.id; }))
          id = cfg->id;
      }
      for (const Configuration& cfg : part->GetConfigurations()) {
        known += (known.empty() ? "" : ", ") + cfg.name + " (" +
                 std::to_string(cfg.id) + ")";
        if (c.is_number_unsigned() && cfg.id == c.get<uint64_t>())
          id = cfg.id;
      }
      if (id == 0)
        throw std::runtime_error(
            "no configuration " + c.dump() + " in '" + subject.name +
            "'; it has: " + (known.empty() ? "none" : known));
      std::string bad;
      if (ui::ConfiguredPartDocument(state, subject.docId, id, &bad) == nullptr)
        throw std::runtime_error("configuration " + c.dump() + ": " + bad);
      out.configuration = id;
    }
  }
  ExprValue size;
  if (ExprParam(p, "mesh_size_mm", size,
                part != nullptr ? part->Symbols() : state.projectSymbols)) {
    if (!std::isfinite(size.value) || size.value < 0.0)
      throw std::runtime_error(
          "mesh_size_mm is a size in millimetres, 0 for auto; got " +
          std::to_string(size.value));
    out.meshSize = size;
  }
  if (p.contains("participants")) {
    if (!assembly)
      throw std::runtime_error(
          "participants are an assembly simulation's: a part's bodies are "
          "its one meshed participant");
    out.roles = ParticipantsOf(asmDoc, p.at("participants"));
  }
  return out;
}

// Applied once every key is read: each setter is the document's, so the
// results each one reaches read stale.
void ApplySimSettings(fem::SimDocument& sim, SimSettings set) {
  if (set.configuration && *set.configuration != sim.Subject().configuration) {
    fem::SimSubject subject = sim.Subject();
    subject.configuration = *set.configuration;
    sim.SetSubject(std::move(subject));
  }
  if (set.meshSize) {
    fem::SimMesh mesh = sim.Mesh();
    if (mesh.size.value != set.meshSize->value ||
        mesh.size.expr != set.meshSize->expr) {
      mesh.size = *set.meshSize;
      sim.SetMesh(std::move(mesh));
    }
  }
  if (set.roles)
    sim.SetRoles(std::move(*set.roles));
}

// A simulation as list_simulations answers it.
// The geometry step as list_simulations and set_sim_geometry answer it:
// each suppressed feature by id and name (and its part on an assembly), the
// symmetry plane.

// A shell's laminate as DocumentIO::LayupToJson writes it (the project
// file's form), read strictly; the materials keyed by their names.
SimLayup LayupOf(const fem::Layup& layup) {
  return ReadBackStrict<SimLayup>(DocumentIO::LayupToJson(layup), "layup");
}

size_t g_shellResolves = 0;

SimGeometryRow SimGeometryOf(ui::AppState& state, const fem::SimDocument& sim) {
  const fem::SimGeometry& g = sim.Geometry();
  SimGeometryRow out;
  for (const fem::SuppressedFeature& f : g.suppressed) {
    const uint64_t doc = f.document != 0 ? f.document : sim.Subject().docId;
    const Document* part = ui::PartDocById(state, doc);
    const Feature* feat = part ? part->FindFeatureById(f.feature) : nullptr;
    SimSuppressedRow row;
    row.feature = f.feature;
    row.name = feat ? feat->GetName() : std::string{};
    if (f.document != 0) {
      const std::optional<size_t> at = ui::SlotIndexById(state, f.document);
      row.part =
          SimNamedRef{f.document, at ? state.parts[*at].name : std::string{}};
    }
    out.suppressed.push_back(std::move(row));
  }
  if (g.symmetry.On()) {
    SimSymmetry sym;
    sym.flip = g.symmetry.flip;
    if (g.symmetry.datum != 0) {
      const Document* part = ui::PartDocById(state, sim.Subject().docId);
      const Feature* feat =
          part ? part->FindFeatureById(g.symmetry.datum) : nullptr;
      sym.datum =
          SimNamedRef{g.symmetry.datum, feat ? feat->GetName() : std::string{}};
    } else {
      sym.face = SimFaceRef{g.symmetry.face.featureId, g.symmetry.face.name};
    }
    out.symmetry = sym;
  }
  // The shells as set, and what each resolves to on the part now: its
  // body, faces and walls, and what it leaves out.
  const Document* subject = sim.Subject().kind == fem::SubjectKind::Part
                                ? ui::PartDocById(state, sim.Subject().docId)
                                : nullptr;
  // Resolving the shells measures the part's faces and walls exactly
  // (seconds on a wing's skin), and list_simulations makes every row: the
  // last answers are kept by the part's instance and version and the
  // geometry step itself, so a listing of what did not change measures
  // nothing.
  struct Resolved {
    uint64_t instance = 0, version = 0;
    fem::SimGeometry geometry;
    bool ok = false;
    std::vector<fem::ResolvedShell> shells;
    std::string why;
  };
  static std::deque<Resolved> memo;
  std::vector<fem::ResolvedShell> resolved;
  std::string why;
  bool ok = false;
  if (subject != nullptr && !g.shells.empty()) {
    const auto hit = std::find_if(memo.begin(), memo.end(), [&](const auto& m) {
      return m.instance == subject->InstanceId() &&
             m.version == subject->Version() && m.geometry == g;
    });
    if (hit != memo.end()) {
      ok = hit->ok;
      resolved = hit->shells;
      why = hit->why;
    } else {
      g_shellResolves++;
      ok = fem::ResolveShells(*subject, g, resolved, &why);
      memo.push_back(
          {subject->InstanceId(), subject->Version(), g, ok, resolved, why});
      if (memo.size() > 16)
        memo.pop_front();
    }
  }
  for (size_t i = 0; i < g.shells.size(); ++i) {
    const fem::ShellRegion& r = g.shells[i];
    SimShellRow row;
    if (!r.body.empty())
      row.body = r.body;
    for (const ElementRef& f : r.faces)
      row.faces.push_back(SimFaceRef{f.featureId, f.name});
    row.measured = !(r.thickness.value > 0.0);
    if (r.smooth)
      row.smooth = true;
    if (r.thickness.value > 0.0)
      row.thickness_mm = r.thickness.value;
    if (!r.thickness.expr.empty())
      row.thickness_mm_expr = r.thickness.expr;
    if (r.layup.On())
      row.layup = LayupOf(r.layup);
    if (!r.tie.empty())
      row.tie = r.tie;
    if (r.fill)
      row.fill = true;
    // What it resolves to: its body's shell, every region of that body
    // together (several regions of one body are its zones).
    const fem::ResolvedShell* mine = nullptr;
    if (ok)
      for (const fem::ResolvedShell& rs : resolved)
        if (std::find(rs.regions.begin(), rs.regions.end(), i) !=
            rs.regions.end())
          mine = &rs;
    if (mine != nullptr)
      row.resolved = remote::ShellPlanOf(*subject, *mine);
    else if (!why.empty())
      row.error = why;
    out.shells.push_back(std::move(row));
  }
  return out;
}

SimulationRow SimulationRowOf(ui::AppState& state, const ui::PartSlot& slot,
                              const fem::SimDocument& sim) {
  const fem::SimSubject& subject = sim.Subject();
  const std::optional<size_t> at = ui::SlotIndexById(state, subject.docId);
  SimulationRow out;
  out.id = slot.id;
  out.name = slot.name;
  out.active = ui::ActiveSimSlotId(state) == slot.id;
  out.subject =
      SimSubjectRef{fem::SubjectKindToString(subject.kind), subject.docId,
                    at ? state.parts[*at].name : subject.name, at.has_value()};
  out.configuration = subject.configuration;
  out.mesh_size_mm = sim.Mesh().size.value;
  if (subject.configuration != 0 && subject.kind == fem::SubjectKind::Part)
    if (const Document* part = ui::PartDocById(state, subject.docId))
      for (const Configuration& cfg : part->GetConfigurations())
        if (cfg.id == subject.configuration)
          out.configuration_name = cfg.name;
  if (!sim.Mesh().size.expr.empty())
    out.mesh_size_mm_expr = sim.Mesh().size.expr;
  if (subject.kind == fem::SubjectKind::Assembly) {
    const AssemblyDocument* asmDoc = ui::AssemblyDocById(state, subject.docId);
    std::vector<SimParticipantRow> roles;
    for (const fem::Participant& pt : sim.Roles()) {
      const Occurrence* occ =
          asmDoc != nullptr ? asmDoc->FindById(pt.occurrenceId) : nullptr;
      SimParticipantRow row;
      row.occurrence = pt.occurrenceId;
      row.name = occ != nullptr ? occ->name : std::to_string(pt.occurrenceId);
      row.role = fem::ParticipantRoleToString(pt.role);
      if (pt.role == fem::ParticipantRole::Contact)
        row.friction = pt.friction;
      if (pt.meshSize.value != 0.0 || !pt.meshSize.expr.empty())
        row.mesh_size = pt.meshSize.value;
      roles.push_back(std::move(row));
    }
    out.participants = std::move(roles);
  }
  for (const fem::Study& st : sim.GetStudies())
    out.studies.push_back(SimStudyBrief{
        st.id, st.name, fem::AnalysisTypeToString(st.type),
        st.shapeFrom.study == 0 && fem::SimDocument::SharesMesh(st)});
  out.stored = SimStored{sim.ResultIds().size(), sim.Meshes().size()};
  out.geometry = SimGeometryOf(state, sim);
  return out;
}

// add_simulation's and set_simulation's answer: the listed row.
SimulationEdited SimulationEditedOf(ui::AppState& state,
                                    const ui::PartSlot& slot) {
  const fem::SimDocument* sim = ui::SimBySlotId(state, slot.id);
  if (sim == nullptr)
    throw std::runtime_error("simulation '" + slot.name + "' is gone");
  SimulationEdited out;
  static_cast<SimulationRow&>(out) = SimulationRowOf(state, slot, *sim);
  return out;
}

// A load as list_studies lists it: its values evaluated, and the keys its
// type has.
StudyLoadRow StudyLoadRowOf(Host& host, const fem::Load& l) {
  StudyLoadRow lj;
  lj.id = l.id;
  lj.type = fem::LoadTypeToString(l.type);
  // An assembly study's anchor says whose face it is, or which
  // occurrence's contact it clamps (S1).
  if (l.contactWith != 0) {
    lj.contact_with = l.contactWith;
    lj.contact_with_name = host.OccurrenceName(l.contactWith);
  } else {
    lj.face = SimFaceRef{l.face.featureId, l.face.name};
  }
  if (l.type == fem::LoadType::Preload) {
    lj.face.reset();
    lj.fastener = l.occurrenceId;
    lj.fastener_name = host.OccurrenceName(l.occurrenceId);
    if (fem::PreloadStated(l)) {
      lj.preload_n = l.magnitude.value;
      if (l.magnitude.Bound())
        lj.preload_n_expr = l.magnitude.expr;
    } else {
      lj.preload_from = "tightening";
    }
    return lj;
  }
  if (l.occurrenceId != 0) {
    lj.occurrence = l.occurrenceId;
    lj.occurrence_name = host.OccurrenceName(l.occurrenceId);
  }
  if (fem::IsThermalLoad(l.type)) {
    lj.face.reset();
    const auto given = [](std::optional<double>& key, double v) {
      if (!std::isnan(v))
        key = v;
    };
    given(lj.temperature_c, l.temperatureC);
    given(lj.power_w, l.powerW);
    given(lj.flux_w_m2, l.fluxWm2);
    given(lj.film_w_m2k, l.filmWm2K);
    given(lj.ambient_c, l.ambientC);
    if (l.type == fem::LoadType::HeatGeneration)
      lj.body = l.body;
    else
      lj.face = SimFaceRef{l.face.featureId, l.face.name};
  } else if (!fem::IsSupport(l.type))
    lj.magnitude = l.magnitude.value;
  if (l.type == fem::LoadType::Pin)
    lj.fix_rotation = l.fixRotation;
  if (l.type == fem::LoadType::Contact)
    lj.friction = l.friction;
  // A held or cylindrical support: its `hold`, a held one's displacements
  // (the evaluated values, with `_expr` where bound) and frame.
  if (l.type == fem::LoadType::Held || l.type == fem::LoadType::Cylindrical) {
    const bool held = l.type == fem::LoadType::Held;
    const char* const* names =
        held ? fem::kHeldAxisNames : fem::kCylindricalAxisNames;
    std::vector<std::string> hold;
    for (int k = 0; k < 3; ++k)
      if (l.hold[k])
        hold.push_back(names[k]);
    lj.hold = std::move(hold);
    if (held) {
      std::optional<double>* value[3] = {&lj.dx_mm, &lj.dy_mm, &lj.dz_mm};
      std::optional<std::string>* expr[3] = {&lj.dx_mm_expr, &lj.dy_mm_expr,
                                             &lj.dz_mm_expr};
      for (int k = 0; k < 3; ++k)
        if (l.hold[k]) {
          *value[k] = l.prescribedMm[k].value;
          if (l.prescribedMm[k].Bound())
            *expr[k] = l.prescribedMm[k].expr;
        }
      lj.frame = l.frame;
    }
  }
  if (l.type == fem::LoadType::Force || l.type == fem::LoadType::Remote)
    lj.direction = remote::Xyz(l.direction);
  if (l.type == fem::LoadType::Torque) {
    lj.torque_nmm = l.magnitude.value;
    // The axis it turns about: its own, or its cylindrical face's.
    if (l.HasAxis()) {
      lj.axis_origin_mm = remote::Xyz(l.axisOrigin);
      lj.axis_dir = remote::Xyz(l.axisDirection);
    } else {
      lj.axis_from_face = true;
    }
  }
  if (l.type == fem::LoadType::Force && l.hasPoint)
    lj.point_mm = remote::Xyz(l.point);
  if (l.type == fem::LoadType::Remote) {
    lj.force_n = l.magnitude.value;
    lj.point_mm = remote::Xyz(l.point);
    if (l.momentNmm != glm::dvec3(0.0))
      lj.moment_n_mm = remote::Xyz(l.momentNmm);
  }
  if (l.type == fem::LoadType::Spread) {
    lj.point_mm = remote::Xyz(
        glm::dvec3(l.atMm[0].value, l.atMm[1].value, l.atMm[2].value));
    lj.force_xyz_n = remote::Xyz(l.forceN);
    lj.moment_n_mm = remote::Xyz(l.momentNmm);
  }
  if (l.type == fem::LoadType::MateReaction) {
    lj.assembly = l.reaction.assembly;
    lj.reaction_case = l.reaction.reactionCase;
    lj.mate = l.reaction.mate;
    if (l.reaction.side != 0)
      lj.side = std::string(1, l.reaction.side);
    if (l.face.name.empty())
      lj.face.reset();
  }
  if (!l.loadCase.empty())
    lj.case_ = l.loadCase;
  // Part of the face, as the file writes it (DocumentIO::StudyToJson).
  if (l.region.kind == fem::LoadRegion::Kind::Band)
    lj.region = StudyRegionBand{remote::Xyz(l.region.normal), l.region.fromMm,
                                l.region.toMm};
  else if (l.region.kind == fem::LoadRegion::Kind::Sphere)
    lj.region =
        StudyRegionSphere{remote::Xyz(l.region.center), l.region.radiusMm};
  return lj;
}

// A study's own material as DocumentIO::StudyMaterialToJson writes it: the
// rest only where stated.
StudyMaterialRow StudyMaterialRowOf(const fem::StudyMaterial& m) {
  StudyMaterialRow mat;
  mat.young_gpa = m.youngGPa;
  mat.poisson = m.poisson;
  const auto put = [](std::optional<double>& key, double v) {
    if (v != 0.0)
      key = v;
  };
  put(mat.density_kg_m3, m.densityKgM3);
  put(mat.yield_mpa, m.yieldMPa);
  put(mat.conductivity_w_mk, m.conductivityWmK);
  put(mat.expansion_per_k, m.expansionPerK);
  return mat;
}

// add_load's answer: the new load's id.
StudyLoadAdded StudyLoadAddedOf(uint64_t id) {
  StudyLoadAdded out;
  out.id = id;
  return out;
}

// A limit a study or a case states; nothing where it inherits one.
std::optional<double> Stated(const ExprValue& v) {
  return v.value != 0.0 || v.Bound() ? std::optional(v.value) : std::nullopt;
}

StudyRow StudyRowOf(Host& host, const fem::Study& s) {
  // Report evaluated sizes/magnitudes (against current parameters) without
  // mutating the stored study.
  fem::Study eval = host.Shown(s); // the document's roles as its own
  fem::EvaluateStudyExprs(eval, host.Symbols(), nullptr);
  StudyRow sj;
  for (const fem::Load& l : eval.loads)
    sj.loads.push_back(StudyLoadRowOf(host, l));
  sj.id = s.id;
  sj.name = s.name;
  sj.type = fem::AnalysisTypeToString(s.type);
  sj.mesh_size = eval.meshSize.value;
  sj.refinements = eval.refinements.size();
  sj.has_results = host.Results(s.id) != nullptr;
  sj.stale = host.Stale(s.id);
  if (Converges(s.type))
    sj.converge = fem::ConvergeModeToString(s.converge);
  if (s.type == fem::AnalysisType::Modal)
    sj.free = s.freeFree;
  if (s.type != fem::AnalysisType::Topology)
    sj.keep = fem::KeepModeToString(s.keep);
  if (s.material)
    sj.material = StudyMaterialRowOf(*s.material);
  if (s.thermalLoad.On()) {
    StudyThermalLoadRow t;
    if (s.thermalLoad.kind == fem::ThermalLoad::Kind::FromStudy)
      t.from_study = s.thermalLoad.fromStudy;
    else if (s.thermalLoad.kind == fem::ThermalLoad::Kind::Field)
      t.field_c = s.thermalLoad.fieldC;
    else
      t.uniform_c = s.thermalLoad.uniformC;
    if (s.thermalLoad.hasStressFree)
      t.stress_free_c = s.thermalLoad.stressFreeC;
    sj.thermal_load = t;
  }
  // A contact makes a study nonlinear by itself
  // (docs/simulation/README.md#contact): its increments are listed,
  // and `contact` says why it solves on CalculiX.
  if (fem::IsNonlinear(s) || s.nonlinear.increments > 0) {
    StudyNonlinearRow n;
    n.large_deformation = s.nonlinear.largeDeformation;
    if (s.nonlinear.plasticity)
      n.plasticity = true;
    if (fem::HasContact(s))
      n.contact = true;
    if (s.nonlinear.increments > 0)
      n.increments = s.nonlinear.increments;
    if (s.nonlinear.snapThrough)
      n.snap_through = true;
    if (s.nonlinear.hasImperfection)
      n.imperfection_mm = s.nonlinear.imperfectionMm;
    if (s.nonlinear.hasDeflectionLimit)
      n.deflection_limit_mm = s.nonlinear.deflectionLimitMm;
    sj.nonlinear = n;
  }
  if (s.type == fem::AnalysisType::Modal ||
      s.type == fem::AnalysisType::Buckling)
    sj.num_modes = s.numModes;
  if (!eval.participants.empty()) {
    std::vector<SimParticipantRow> parts;
    for (const fem::Participant& pt : eval.participants) {
      SimParticipantRow pj;
      pj.occurrence = pt.occurrenceId;
      pj.name = host.OccurrenceName(pt.occurrenceId);
      pj.role = fem::ParticipantRoleToString(pt.role);
      if (pt.meshSize > 0.0)
        pj.mesh_size = pt.meshSize.value;
      if (pt.role == fem::ParticipantRole::Contact)
        pj.friction = pt.friction;
      parts.push_back(std::move(pj));
    }
    sj.participants = std::move(parts);
  }
  if (s.type == fem::AnalysisType::Topology) {
    sj.volume_fraction = eval.volumeFraction.value;
    sj.filter_radius = eval.filterRadius.value;
    sj.max_iterations = eval.maxIterations;
    sj.keep_faces = eval.keepFaces.size();
    std::vector<StudyKeepOutRow> kos;
    for (const fem::KeepOut& k : eval.keepOuts) {
      StudyKeepOutRow ko; // KeepOutJson's shape
      if (!k.body.empty()) {
        ko.body = k.body;
      } else {
        ko.box_min = remote::Xyz(k.boxMin);
        ko.box_max = remote::Xyz(k.boxMax);
      }
      kos.push_back(std::move(ko));
    }
    sj.keep_outs = std::move(kos);
  }
  if (!eval.loadCases.empty()) {
    std::vector<StudyLoadCaseRow> cs;
    for (const fem::LoadCase& c : eval.loadCases)
      cs.push_back(StudyLoadCaseRow{c.name, c.weight.value,
                                    Stated(c.limits.allowableMPa),
                                    Stated(c.limits.bucklingSafety)});
    sj.load_cases = std::move(cs);
  }
  sj.allowable_mpa = Stated(eval.limits.allowableMPa);
  sj.buckling_safety_factor = Stated(eval.limits.bucklingSafety);
  if (eval.shapeFrom.study != 0) {
    StudyShapeFrom from; // ShapeFromJson's shape
    from.study = eval.shapeFrom.study;
    if (eval.shapeFrom.whole)
      from.whole = true;
    else
      from.threshold = eval.shapeFrom.threshold;
    sj.shape_from = from;
  }
  if (s.solver != fem::Solver::Auto)
    sj.solver = fem::SolverToString(s.solver);
  return sj;
}

} // namespace

json readback::Layup(const fem::Layup& layup) { return Answer(LayupOf(layup)); }

json readback::StudyFixParams(const nlohmann::json& params) {
  return Answer(
      ReadBackStrict<remote::StudyFixParams>(params, "study fix params"));
}

// FEM study RPCs, carved out of RemoteServer::HandleSemantic. All act on the
// active PART or, since S1, the active ASSEMBLY (see Host above); a drawing
// or job tab is refused by the handler, naming where studies live. Returns the
// result json when `m` is one of ours, std::nullopt otherwise; throws
// std::runtime_error on error (the caller's try/catch turns it into an error
// response). describe: one row per `m ==` branch below — extend together.
static constexpr MethodDoc SimulationMethods[] = {
    {"enter_simulation",
     "Bring a simulation's tab forward in simulation mode, as the "
     "Simulation button does: `simulation` (a simulation tab's name or "
     "id), else the simulation tab in front, else the active part's or "
     "assembly's one simulation -- made first, with a study, when it has "
     "none. Every study verb below takes the same optional `simulation`; "
     "several simulations of the part in front are refused, naming them "
     "(docs/scripting/rpc.md#simulations). Only this, set_result_display "
     "and set_mesh_display switch tabs.",
     "study?:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimulationShown>()},
    {"exit_simulation",
     "Leave simulation mode: from a simulation tab, back to the part or "
     "assembly it analyses.",
     "", remote::NoFlags, remote::Returns<Done>()},
    {"list_simulations",
     "The project's simulations, or those of one part or assembly "
     "(`subject`: its tab's name or id). Each is a tab of its own "
     "(docs/scripting/rpc.md#simulations), and its name or id is the "
     "`simulation` every study verb takes. Each answers its subject "
     "{type: part|assembly, id, name, present}, the configuration it "
     "analyses (0 = the subject's active one), the mesh size every study "
     "that sets none of its own solves on (mesh_size_mm, MILLIMETRES, 0 = "
     "auto), on an assembly its participants (one table for all its "
     "studies; a participant's own mesh_size is MILLIMETRES), its studies, "
     "what it keeps stored (results, meshes), its geometry step (the "
     "features suppressed for the analysis, the symmetry plane: "
     "set_sim_geometry; each shell with what it resolves to now: its "
     "body, faces and walls and what it leaves out) and whether it is the "
     "tab in front.",
     "subject?:int|string", remote::ReadOnly,
     remote::Returns<SimulationList>()},
    {"add_simulation",
     "Make another simulation {subject?: a part's or an assembly's tab name "
     "or id (default: the subject of the simulation tab in front, else the "
     "part or assembly in front), name? (default \"<subject> simulation\", "
     "made unique; a name another tab has is refused), configuration?, "
     "mesh_size_mm?, mesh_size_mm_expr?, participants?} -- each of the last "
     "four as set_simulation takes it. The tab goes BEHIND the one in "
     "front, which does not switch, and it holds no study (add_study "
     "{simulation} adds them). A second simulation of one subject is how a "
     "script gets studies with different participant tables, since every "
     "study of a simulation shares its table; with two, a study verb that "
     "names no `simulation` on their subject's tab is refused, naming "
     "both. Answers the simulation as list_simulations does (a "
     "participant's mesh_size in MILLIMETRES).",
     "configuration?:int|string, mesh_size_mm?:number|string, "
     "mesh_size_mm_expr?:string, name?:string, participants?:object[], "
     "subject?:int|string",
     remote::NotInBatch, remote::Returns<SimulationEdited>()},
    {"set_simulation",
     "Edit what a simulation's studies share {simulation?, configuration?, "
     "mesh_size_mm?, mesh_size_mm_expr?, participants?}, one undo step on "
     "its tab, in front or not. `configuration` is the subject's "
     "configuration analysed, by name or id (0 or \"\" = its active one; a "
     "part's -- an assembly simulation analyses the assembly as it stands). "
     "`mesh_size_mm` is the size, MILLIMETRES (0 = auto: each body's "
     "bounding diagonal / 15), of the mesh every study solves on unless it "
     "sets a mesh_size or a refinement of its own (set_study), and "
     "mesh_size_mm_expr the same as an expression of the variables. "
     "`participants` is an assembly simulation's role table, the whole "
     "list at once, as set_study takes it: [{occurrence, role: "
     "meshed|bonded|contact|rigid|ignored, mesh_size?, friction?}] -- every "
     "study of the simulation shares it (add_simulation makes another for a "
     "different one); refused on a part. Every result the change reaches "
     "reads stale. Answers the simulation as list_simulations does.",
     "configuration?:int|string, mesh_size_mm?:number|string, "
     "mesh_size_mm_expr?:string, participants?:object[], "
     "simulation?:int|string",
     remote::NoFlags, remote::Returns<SimulationEdited>()},
    {"set_sim_geometry",
     "Edit the geometry the analysis sees, for every study of the "
     "simulation (docs/simulation/README.md#the-geometry-step) {simulation?, "
     "suppress?, unsuppress?, part?, symmetry?, flip?, shells?}, one undo "
     "step; the "
     "subject itself is never changed. `suppress` / `unsuppress`: features "
     "(each an id or a name; on an assembly's simulation of `part`, the "
     "part's tab name or id) taken out of the analysis shape or put back -- "
     "fastener holes, logos, small fillets, which mesh to many elements for "
     "nothing. `symmetry`: the plane the analysis shape is cut on, a roller "
     "holding the cut -- {datum: a datum plane's id or name} or {face: a "
     "flat face, its element name or {feature_id, element}}, or null to "
     "remove it; the side its normal points to is kept, the other with "
     "`flip`: true. A part simulation's, and a static or thermal study's "
     "(the half model of a part and loads symmetric about the plane: the "
     "same peak stress and deflection, half the reactions). Refused, "
     "changing nothing: a feature the part does not have (naming those it "
     "has), suppressing what leaves another feature failing or no body, a "
     "study's load, refinement or kept face on a face a suppressed feature "
     "made (naming both), a datum that is not a plane, a face that is not "
     "flat, and on an assembly a symmetry plane or a study solved beside a "
     "neighbour. Every result and mesh it reaches reads stale. Answers the "
     "simulation's `geometry` as list_simulations does. `shells`: the walls "
     "solved as shell elements instead of tets "
     "(docs/simulation/README.md#shell-studies), a list replacing the one "
     "there ([] or null clears it), each {faces?: the faces of ONE side of "
     "the wall (element names or {feature_id, element}), body?: the body's "
     "name, alone meaning its largest face and every face joined to it "
     "smoothly -- a sheet's one side; thickness_mm? (+_expr): the wall, "
     "checked against what is measured across each face (within a tenth), "
     "default each face's own measured wall or a sheet-metal part's gauge; "
     "smooth?: true adds to each listed face every face joined to it "
     "smoothly; layup?: the section as a ply stack in place of "
     "thickness_mm (docs/simulation/README.md#laminates), "
     "{reference_direction: [x, y, z] (the world direction the plies' "
     "angles are measured from, projected onto the surface), materials: "
     "{NAME: {e1_gpa, e2_gpa, g12_gpa, nu12, g13_gpa, g23_gpa, "
     "density_kg_m3, and xt_mpa, xc_mpa, yt_mpa, yc_mpa, s12_mpa all five or "
     "none; a core's material also tau_l_mpa and tau_w_mpa (a honeycomb's "
     "shear strengths along and across its ribbon, the ply's 1 axis) or "
     "tau_mpa (a foam's), and e3_gpa (its flatwise modulus, for face "
     "wrinkling): docs/simulation/README.md#a-cores-strength}}, plies: "
     "[{material: NAME, thickness_mm, angle_deg, core?: true for a "
     "sandwich's core}] bottom (the "
     "far side) to top (the picked side)} -- its total checked against the "
     "wall as a stated one is, its plies' stresses and failure indices "
     "(max stress, Tsai-Wu) in study_results' shell block; tie?: [names of "
     "solid bodies of the part] solved with the shell as tet10, bonded where "
     "they touch, the shell's rotations carried into them "
     "(#a-shell-tied-to-a-solid; static only); fill?: true models what the "
     "walls leave of the body (a root, a filled trailing edge) as tet10 tied "
     "to them (#a-fill-in-the-same-body)}. Several entries may name "
     "one body: zones of it, each its own faces and wall or layup, a node "
     "where two walls meet split onto each wall's mid-surface and tied "
     "(#thick-to-thin-junctions); a face in two entries is refused. "
     "A body with a shell is meshed as shells, all of it: the picked faces "
     "triangulated and moved half a wall in, and what they do not cover is "
     "not modelled -- the answer's `shells[].left_out` names those faces "
     "(a web inside a skin, a solid fill) and the volume modelled against "
     "the body's, and under half the body is refused. A part simulation's, "
     "static or modal, with fixed supports, forces, pressures and "
     "gravity on whole faces; a face of the wall's other side holds or loads "
     "the shell under it, a rim face the shell's edge. solver: calculix "
     "runs it on ccx's S6, static or modal, laminates too "
     "(#a-shell-study-on-calculix); a tie, tied solid, fill or core is "
     "refused naming in_house.",
     "flip?:bool, part?:int|string, shells?:any[]|null, "
     "simulation?:int|string, suppress?:any[], symmetry?:object|null, "
     "unsuppress?:any[]",
     remote::NoFlags, remote::Returns<SimGeometryEdited>()},
    {"check_sim_geometry",
     "Read-only: what in a study's analysis shape (with the suppressed "
     "features out, before the symmetry cut) is smaller than the element "
     "size it will be meshed at (docs/simulation/README.md"
     "#the-geometry-check) {study?, simulation?} -- each edge shorter "
     "than it, each face narrower than it (4 x area / perimeter), and each "
     "two faces that do not touch closer than it (`through`: material, a "
     "wall one element thick; air, a slot the mesh bridges), with the "
     "feature that made it, so you know what to suppress (set_sim_geometry) "
     "or refine (add_refinement) before meshing. `suppressible` is false "
     "for the body's own first solid. What is on the far side of a "
     "symmetry plane is left out. Answers {study, bodies: [{name, "
     "element_size_mm, faces, edges}], findings: [{kind: edge|face|gap, "
     "body, size_mm, element_size_mm, element?, other_element?, feature?: "
     "{id, name}, suppressible, through?, at_mm}], gaps_skipped?, note?}.",
     "simulation?:int|string, study?:int", remote::ReadOnly,
     remote::Returns<SimGeometryCheckAnswer>()},
    {"clear_sim_storage",
     "Clear a simulation's stored meshes and results {simulation?}, as its "
     "toolbar's Clear stored meshes and results does "
     "(docs/simulation/README.md#clearing-stored-meshes-and-results): the "
     "studies stay, and the next run or mesh rebuilds what it needs. Not "
     "undoable -- what it drops is derived. Answers how many went "
     "{results, meshes}.",
     "simulation?:int|string", remote::NotInBatch,
     remote::Returns<SimStored>()},
    {"add_study",
     "Add a study {type: static|modal|topology|buckling|thermal, name?} to a "
     "simulation (`simulation`, or as enter_simulation finds one); on a part "
     "or an assembly that has none, its simulation is made, behind the tab "
     "in front, which does not switch. `subject` (a part's or an "
     "assembly's tab, name or id) names whose simulation, whatever is in "
     "front; without it, the simulation in front, else the part or assembly "
     "in front. The answer says `subject` {id, name}. "
     "(thermal: steady heat conduction, a part study's; "
     "docs/simulation/README.md#thermal). `kind` is "
     "accepted for the same thing — the enum, the file and `list_studies` "
     "all say `type`, and so do add_mate/add_load/add_cam_op/add_relation. "
     "A new study's solver is auto (in-house); set_study `solver` changes "
     "it. A part that carries a load gets a static study of each way it is "
     "loaded AND a buckling study of each load that compresses something "
     "(struts, ribs, thin walls, tubes, levers in compression), with "
     "requirements on factor_of_safety and buckling_factor: a part that "
     "buckles passes its static study (docs/simulation/README.md#buckling). "
     "`material` states the study's own material, as set_study takes it. "
     "`model: beam` (default solid) makes a BEAM study of a part's tube "
     "frame (docs/simulation/README.md#beam-studies): every body a Pipe on "
     "a bent path made is a chain of Timoshenko beams along its design "
     "path, a mirrored or patterned copy along that path where the copy is "
     "(docs/tube/README.md#where-a-copy-runs), joined where the frame's Copes "
     "(else the nearest path within "
     "one OD) say, an eccentric joint by an exact rigid link; static only "
     "(modal and buckling on beams are refused), its loads at points "
     "(add_load point_mm), solved in milliseconds on the call; `solver: "
     "calculix` solves it on CalculiX's B32R beams instead "
     "(docs/simulation/README.md#a-beam-study-on-calculix).",
     "kind?:string, material?:object|null, model?:string, name?:string, "
     "type?:string, simulation?:int|string, subject?:int|string",
     remote::NoFlags, remote::Returns<StudyAdded>()},
    {"remove_study",
     "Remove a study {id}. `study` names the same thing here and in every "
     "verb that ACTS ON a study (set_study, mesh_study, run_study, "
     "study_results, study_status, cancel_study): `id` is what a mate, a "
     "section, a relation, a configuration and a CAM setup all answer to, "
     "and this family was the holdout. A verb that only names a study for "
     "CONTEXT (add_load, add_refinement, set_result_display) still takes "
     "`study`, because there `id` would mean the load or the refinement.",
     "id?:int, study?:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimEdit>()},
    {"list_studies",
     "List a simulation's studies with status (mesh_size and filter_radius "
     "in mm). A load's `magnitude` is N for a force, remote or bearing load "
     "and MPa for a pressure (a torque's is `torque_nmm`); `fix_rotation` is "
     "a pin's flag, no unit; `thermal_load` is a structural study's "
     "temperature field, `uniform_c` and `stress_free_c` in degrees C, "
     "`field_c` the expression that gives degrees C from x_mm, y_mm and "
     "z_mm, or `from_study`, the thermal study whose field it takes.",
     "simulation?:int|string", remote::ReadOnly, remote::Returns<StudyList>()},
    {"set_study",
     "Edit study settings (mesh size, materials, solver options). mesh_size "
     "and filter_radius are MILLIMETRES; each of them, volume_fraction and "
     "a participant's mesh_size or a load case's weight takes an expression "
     "of the variables as `<key>_expr` beside it (the older spelling, a "
     "string in the number's place, is still read: "
     "docs/scripting/rpc.md#numbers-that-take-an-expression); `gravity` is "
     "metres per second "
     "squared (m/s^2) as a [x, y, z] vector, so Earth down is [0, 0, -9.81] "
     "with Z up. volume_fraction is a fraction of 1 and the iteration counts "
     "are counts. Takes `id` (or `study`, the same thing here) — see "
     "remove_study.\n"
     "On an ASSEMBLY, `participants` is the study: a list of {occurrence, "
     "role: meshed|bonded|contact|rigid|ignored, mesh_size?, friction?}. "
     "Exactly one occurrence "
     "is `meshed`; `bonded` is meshed AND glued to it where they touch, with "
     "its own material; `contact` is meshed APART from it and in contact "
     "with it where their faces face each other -- it presses on it and may "
     "lift off or slide, with `friction` (the coefficient, unitless; default "
     "0, frictionless), solved on CalculiX "
     "(docs/simulation/README.md#contact); `rigid` is not meshed and holds "
     "the meshed part where they touch — but only once CLAMPED, which is a "
     "load (add_load {type: fixed, contact_with}) or rests it on it "
     "(add_load {type: contact, contact_with}), not a consequence of the "
     "role. "
     "A clamp is resolved against the whole group, so a rigid support that "
     "touches only a bonded member holds it just the same; one that touches "
     "nothing meshed is refused by name.\n"
     "`load_cases` is the whole list of a static or topology study's load "
     "cases, [{name, weight?, allowable_mpa?, buckling_safety_factor?}], an "
     "unknown key refused (weight a plain factor, default 1, or an "
     "expression): each force or pressure then names its case (add_load "
     "`case`) and the supports hold in all of them. A topology study "
     "minimises the weighted sum of its cases' compliances; a static study "
     "solves every case on one K (one factor of it below the iterative "
     "threshold, each case iteratively -- the GPU first -- above it) and "
     "reports each (docs/topopt/README.md#load-cases). A BEAM study, and "
     "each of its load cases over it, also takes what its members are held "
     "to (docs/simulation/README.md#what-a-case-allows): `allowable_mpa` "
     "(MPa, the combined stress a member may reach; default each member's "
     "own yield) and `buckling_safety_factor` (unitless, how many times its "
     "compression a member's Euler load must be; default 1), each with an "
     "_expr, 0 to take the study's (on the study, the default) again; "
     "refused on a solid study. `shape_from` makes a "
     "STATIC study solve a topology study's result instead of meshing the "
     "body: {study, "
     "threshold? (0..1, 0 = the volume-matched level)} or {study, whole: "
     "true} (every tet of its design domain, the solid reference); null "
     "clears it "
     "(docs/topopt/README.md#a-static-study-of-the-optimised-shape). "
     "`num_modes` is a modal study's (its frequencies) or a buckling "
     "study's (its factors; default 3, as a symmetric section has two "
     "equal first modes), and `volume_fraction`, "
     "`filter_radius` and `max_iterations` a topology study's: each is "
     "refused on another type unless the same call sets that type (type "
     "is applied first). `solver` is auto|in_house|calculix: auto and "
     "in_house solve every type in-house; calculix solves a STATIC study on "
     "CalculiX (ccx, an external program: refused on topology and a "
     "solid's modes, and "
     "at run_study when no ccx is found, naming how to install one) on the "
     "same mesh, loads and supports, as a second, independent answer whose "
     "displacement is checked against this study's own stiffness "
     "(docs/simulation/README.md#calculix), a shell body's on S6 shells "
     "(#a-shell-study-on-calculix); it solves a BUCKLING study "
     "there too (*BUCKLE). A buckling study takes no `load_cases` (a factor "
     "scales one load set). `converge` is a static or buckling (its base "
     "state) study's: auto (the default) | always | never -- whether a run "
     "refines round its peak stress until it settles "
     "(docs/simulation/README.md#a-peak-that-has-settled); anything else is "
     "refused, naming the three.\n"
     "`nonlinear` solves a STATIC study past linear, on CalculiX (auto picks "
     "it; in_house is refused): {large_deformation? (NLGEOM), plasticity? "
     "(each material past its yield along its library hardening curve; a "
     "material with none -- every one but steel today -- is refused, never "
     "run perfectly plastic; docs/simulation/README.md#plasticity), at least "
     "one of the two (or a contact), increments? (the step's largest increment "
     "is its load over this many; "
     "default 10, 20 on a snap-through run), snap_through? (seed the shape "
     "with the first linear buckling mode and step the load up to its PEAK: "
     "the answer for an arch or a curved wall loaded across its curve, "
     "which linear buckling cannot see), imperfection_mm? (the seed's peak "
     "motion, MILLIMETRES; default a tenth of the wall the mode bends; 0 = "
     "the perfect shape), deflection_limit_mm? (MILLIMETRES of motion past "
     "which the part counts as failed; default a tenth of its size)}, or "
     "null for linear. Large deformation steps the load up on the deformed "
     "part: a pressure follows its face, a force keeps its direction, a "
     "torque or remote load is carried from a reference node "
     "(docs/simulation/README.md#nonlinear-static). Refused with load "
     "cases, on another analysis type, with an unknown key, and with "
     "converge always on a snap-through or plastic run. snap_through needs "
     "large_deformation. A study with a CONTACT (a "
     "contact support, or a contact participant) is nonlinear by that "
     "alone, and takes `nonlinear` {increments?} without large_deformation "
     "(solved at small deformation) or with it; it is refused in_house, on "
     "another analysis, with load cases, with snap_through, and with "
     "converge always (docs/simulation/README.md#contact).\n"
     "`thermal_load` expands a STATIC study under a "
     "temperature: {from_study: <a thermal study's id>, stress_free_c?} "
     "re-solves that study's heat on this study's own mesh (both must load "
     "the same bodies; stress_free_c, degrees C, defaults to its one "
     "convection ambient and is required when it has none or several), or "
     "{uniform_c, stress_free_c} (degrees C, one temperature everywhere), "
     "or {field_c, stress_free_c}, field_c the text of an expression giving "
     "degrees C at a point from x_mm, y_mm and z_mm (its coordinates in the "
     "part's frame) and the document's variables, read at every node "
     "(\"20 + 0.5*z_mm\"), or null for none. The thermal strain is alpha (T - "
     "T0) with the "
     "material's expansion coefficient (one without is refused, naming the "
     "materials that have one); every load case carries it, as gravity is. "
     "Refused on any other study (thermal buckling is not solved yet), with "
     "snap_through, "
     "beside a contact participant, and with an unknown key "
     "(docs/simulation/README.md#the-thermal-load-on-a-static-study). On an "
     "ASSEMBLY study only the uniform form is taken: each meshed or bonded "
     "member expands by its own material's coefficient (a bimetal), and "
     "from_study is refused, since an assembly solves no heat, and "
     "field_c, which is one part's "
     "(docs/simulation/README.md#a-thermal-load-on-an-assembly). A "
     "THERMAL study takes converge (on its peak temperature rise) and "
     "solver (calculix solves it with *HEAT TRANSFER as a cross-check), and "
     "refuses load_cases, gravity, nonlinear, shape_from and thermal_load.\n"
     "`material` is the study's own material, read by every body (or meshed "
     "and bonded member) in place of its library material: {young_gpa "
     "(Young's modulus, GPa, above 0), poisson (above 0, below 0.5), "
     "density_kg_m3? (kg/m^3), yield_mpa? (MPa), conductivity_w_mk? "
     "(W/(m K)), expansion_per_k? (1/K)} -- the keys describe's `materials` "
     "uses -- or null for each body's own. A number left out is not stated, "
     "and what needs it (modal or gravity a density, a factor of safety a "
     "yield, a thermal study a conductivity, a thermal load an expansion) "
     "is refused or left out as for a library material without it; a plastic "
     "study is refused, the study stating no hardening curve. For a "
     "benchmark that prescribes its constants "
     "(docs/simulation/README.md#a-study-states-its-own-material). An "
     "unknown key, a missing young_gpa or poisson, and a value outside its "
     "range are refused. Part of the study's input: a change makes its "
     "result stale.\n"
     "`free: true` makes a MODAL study free-free: the part with no support "
     "at all (docs/simulation/README.md#free-free-modes). Its six rigid "
     "modes are found first, each labelled `rigid`, then `num_modes` "
     "elastic ones; every mode carries its effective mass per direction. "
     "Refused on any other type, and on a study with any support or load "
     "(remove them first, or free: false) -- a support is never dropped to "
     "make a study free; a free study whose type moves away from modal is "
     "refused until the same call says free: false. On an assembly "
     "simulation it is refused (its participants are held by their "
     "neighbours), and under a symmetry cut as every modal study is.\n"
     "`keep` is what the stored result keeps: surface (the default: the "
     "boundary surface the panels and RPCs read) | full (every node and "
     "element as well, saved against the mesh it was solved on, so a "
     "reopened result can be sectioned, sampled inside -- sample_study "
     "interpolates in the element holding the point -- and exported as "
     "VTU; a convergence run's refined mesh is kept with the result as a "
     "child of the one it started from: "
     "docs/simulation/README.md#a-full-result). Anything else is refused "
     "naming the two; refused on a topology study, whose result keeps its "
     "whole mesh already. Part of the study's input, so changing it makes "
     "the result stale. `model` solid | beam changes what the study models "
     "the part as (docs/simulation/README.md#beam-studies); a load that "
     "does not belong on the model it becomes is refused, naming it.",
     "allowable_mpa?:number|string, allowable_mpa_expr?:string, "
     "buckling_safety_factor?:number|string, "
     "buckling_safety_factor_expr?:string, "
     "converge?:string, filter_radius?:number|string, "
     "filter_radius_expr?:string, free?:bool, gravity?:number[3], "
     "id?:int, keep?:string|null, load_cases?:object[], "
     "material?:object|null, max_iterations?:int, "
     "mesh_size?:number|string, mesh_size_expr?:string, model?:string, "
     "name?:string, nonlinear?:object|bool|null, num_modes?:int, "
     "participants?:object[], shape_from?:object|number|null, "
     "solver?:string, study?:int, thermal_load?:object|null, "
     "type?:string, volume_fraction?:number|string, "
     "volume_fraction_expr?:string, simulation?:int|string",
     remote::NoFlags, remote::Returns<StudyEdited>()},
    {"add_load",
     "Add a load/fixture to a study {study, type: fixed|force|pressure|"
     "torque|remote|bearing|pin|contact|roller|held|cylindrical|preload, "
     "face, "
     "...}. "
     "force/pressure take `magnitude`: "
     "NEWTONS "
     "for a force -- the total on that face, spread over its area -- and MPa "
     "for a pressure, which pushes along the inward normal; `direction?`. "
     "A force with `point_mm` ([x, y, z] mm, no region) acts at that point "
     "of a SHELL body's wall, its face naming which wall: split onto the "
     "corners of the element it lands in, refused farther than half the "
     "wall from the mid-surface, and refused on a body solved as tets "
     "(docs/simulation/README.md#a-force-at-a-point). "
     "`fixed` takes neither. A torque takes `torque_nmm` (N*mm, right-handed "
     "about the axis) and turns the face about `axis_origin_mm` + "
     "`axis_dir` -- both omitted on a cylindrical face, which lends its own "
     "axis (signed so its largest component is positive); a torque on any "
     "other face without them is refused. It is the traction (T/J) a x "
     "(x - o): exactly T about the axis, and no net force on a face "
     "symmetric about it. A remote load takes `force_n` (N), `direction?` "
     "and `point_mm` (required, [x, y, z] mm): that force acting at that "
     "point, carried by the face as its share F/A plus the linear traction "
     "that carries the moment (p - c) x F about the face's centroid, the "
     "way an RBE3 spreads it. A `bearing` load takes `force_n` (N, the "
     "total) and `direction` (required, [x, y, z] across the axis: a share "
     "of more than 1e-3 of its length along the axis is refused) on a "
     "CYLINDRICAL face (a bore or a shaft; any other face is refused): the "
     "way a pin or a shaft in it presses, a normal pressure p0 cos(theta) "
     "over the half the direction pushes on and none on the other, p0 "
     "scaled so the resultant is exactly force_n along direction with no "
     "moment about the axis (docs/simulation/README.md#bearing-loads); a "
     "static, buckling or topology study's, on a whole face (no region). "
     "A face that does not hold the whole loaded half is refused at the "
     "run; under a symmetry cut it is refused, as a torque is. A key "
     "another type takes is refused, naming "
     "the right one. On an assembly study the axis and point are WORLD "
     "coordinates (docs/simulation/README.md#torque-and-remote-loads). "
     "magnitude, force_n and torque_nmm each take an expression of the "
     "variables as `<key>_expr` "
     "(docs/scripting/rpc.md#numbers-that-take-an-expression). "
     "Every result scales linearly with these numbers and a wrong unit is "
     "invisible in the answer, so it is stated here rather than left to be "
     "inferred from the solver. An omitted force `direction` pushes into "
     "the picked face (the same default a GUI placement takes). A `face` is "
     "{feature_id, element}, or just the element name — the body that has "
     "it is then found for you. On a study with load cases a force, "
     "pressure, torque or remote load names its `case`; a support names "
     "none (it holds in every case), except on a BEAM study, whose "
     "support may name one and holds in that case only "
     "(docs/simulation/README.md#supports-per-load-case). `region` puts the "
     "load or the support "
     "on PART of its face, on a part study: {normal, from_mm, to_mm} the "
     "band of the face between the planes n.p = from_mm and n.p = to_mm "
     "(n the unit normal, mm in the part's frame), or {center_mm, "
     "radius_mm} the face within that radius of a point; applied to the "
     "face's mesh facets whose centroids are in it, the force the whole "
     "`magnitude` over them (a seat on a shaft, without a step to make it "
     "a face; docs/simulation/README.md#loads-on-part-of-a-face). A `pin` "
     "is a support on a CYLINDRICAL face (a bore, or a shaft in a bearing; "
     "any other face is refused): a rigid pin on the face's axis that holds "
     "it radially and axially only where the part presses on it -- "
     "compression only, found by a short iteration of solves -- and lets it "
     "turn about the axis unless `fix_rotation: true`. A part free to turn "
     "on one pin, or one the loads lift off its pins, is refused, naming "
     "the free motion. Static and buckling part studies only (a buckling "
     "study holds the contact its base state settled on, at every factor); "
     "it takes no magnitude or "
     "direction (docs/simulation/README.md#pin-supports). A `contact` is a "
     "COMPRESSION-ONLY support solved on CalculiX: the face rests on the "
     "ground -- the plane a FLAT face lies on (a curved one is refused) -- "
     "or, on an assembly study, with `contact_with` a rigid participant, on "
     "that occurrence where their faces face each other; it pushes and "
     "never pulls, the part may lift off it, and `friction` is its "
     "coefficient (unitless, 0 or more; default 0, frictionless). It takes "
     "no magnitude, direction or region, and is refused where a nonlinear "
     "study is (in_house, another analysis, load cases) and beside a pin; "
     "study_results reports each contact's closed and open area, its "
     "pressure and its force (docs/simulation/README.md#contact). Three "
     "supports hold some directions and leave the rest free, both ways and "
     "with no contact iteration (see docs/simulation/README.md, its section "
     "on rollers, held directions and cylindrical supports): a `roller` holds "
     "its face's normal -- on a flat face a symmetry plane (an inclined one "
     "as well as an axis-aligned one), on a curved face a frictionless seat; "
     "`held` holds `hold`, any of [\"x\", \"y\", \"z\"] of the world or of "
     "the Frame, DatumPlane or DatumAxis `frame` (id or name), each at zero "
     "or at `dx_mm`/`dy_mm`/`dz_mm` (a prescribed displacement, mm along "
     "that axis, each taking `_expr`; a static linear study's only, and "
     "refused on a direction not held); `cylindrical` (a cylindrical face "
     "only) holds `hold`, any of [\"radial\", \"tangential\", \"axial\"] "
     "about the face's axis -- unlike a pin it holds both ways. None takes "
     "a magnitude or direction, every one takes `region`, and each is a "
     "part study's (static, modal or buckling; not topology). Where two "
     "supports meet they hold the span of both, and a node they hold at "
     "displacements that disagree is refused, naming both; one beside a "
     "pin's face is refused. Verified by the reference cases "
     "(docs/simulation/reference-cases.md): NAFEMS LE1 and FV32, Kirsch's "
     "plate and Lame's cylinder stand on rollers. A THERMAL "
     "study's loads (each refused on any other study, and every structural "
     "load refused on a thermal one): `temperature` {face, temperature_c} "
     "holds the face at that many degrees C; `heat_flux` {face, power_w | "
     "flux_w_m2} puts heat into it -- exactly one of the total in watts, "
     "spread uniformly, or watts per square metre (negative: out); "
     "`convection` {face, film_w_m2k, ambient_c} cools it by a fluid at "
     "ambient_c with that film coefficient, W/(m^2 K) (Incropera's Table "
     "1.1: free convection in gases 2-25, forced 25-250, liquids higher); "
     "`heat_generation` {body, power_w} makes that many watts through the "
     "body named, spread over its volume. None has a default: each value "
     "is required, a temperature below -273.15 C and a film coefficient "
     "that is not positive are refused. All but heat_generation take "
     "`region` (docs/simulation/README.md#thermal). A BEAM study's loads "
     "(add_study model: beam; docs/simulation/README.md#beam-studies) sit "
     "at a point on the frame, never a face: `point_mm` [x, y, z] (mm, the "
     "part's frame; each coordinate a number or the text of an expression "
     "of the variables, so a pickup variable moves the load with it) "
     "resolves onto the nearest point of the nearest member's path, which "
     "becomes a node; a point farther than one OD from every path is "
     "refused unless `link: true`, which ties a node at the point to that "
     "nearest point by a rigid offset (a tab, exact). `joint` [member, "
     "member] (bodies' or Pipes' names) names their joint instead. Types: "
     "`fixed` (six DOF), `pinned` (three translations), `held` {hold: any "
     "of x, y, z, rx, ry, rz}, `force` {force_n [x, y, z] N}, `moment` "
     "{moment_nmm [x, y, z] N*mm}, `couple` {points_mm [[x, y, z], ...], "
     "torque_nmm (N*mm), axis_origin_mm, axis_dir, direction?}: equal "
     "forces at the points summing to the torque about the axis, each "
     "square to the axis and its lever, or with `direction` each along it "
     "signed by its lever (a frame twisted through vertical wheel loads); "
     "`spread` {point_mm, force_n [x, y, z] N, moment_nmm? N*mm, "
     "points_mm, link?}: that wrench at point_mm carried to the points by "
     "forces alone, least norm (a bolt group); points that cannot carry the "
     "moment are refused (docs/simulation/README.md#a-spread-load). "
     "A load names its `case` as on a solid study. "
     "A `mate_reaction` load {assembly, reaction_case, mate (each name or "
     "id), side? (a | b, when the mate joins two placements of the part), "
     "face?, case?, region?} is what that assembly's reaction case puts on "
     "the part through the mate, read at every run (stale exactly when it "
     "moves): on a solid study a remote load on the mate's connector face "
     "(`face` for a Frame-anchored mate), on a beam study a force and "
     "moment at the joint point, linked; static part studies only "
     "(docs/simulation/README.md#a-load-from-a-reaction-case). A "
     "`remote` load takes `moment_n_mm` [x, y, z] (N*mm) beside its force. "
     "A `preload` {fastener (a placed screw, id or name), preload_n? (N; "
     "left out, its own tightening as check_fasteners reads it)} tightens "
     "the screw across the parts it clamps, in every case: the screw, its "
     "nut and washers not taking part, its head and nut bearing on meshed "
     "or bonded parts; a linear static in-house assembly study's "
     "(docs/simulation/README.md#bolt-preload).",
     "ambient_c?:number, assembly?:int|string, axis_dir?:number[3], "
     "axis_origin_mm?:number[3], body?:string, case?:int|string, "
     "contact_with?:int|string, direction?:number[3], "
     "dx_mm?:number|string, dx_mm_expr?:string, dy_mm?:number|string, "
     "dy_mm_expr?:string, dz_mm?:number|string, dz_mm_expr?:string, "
     "face?:object|string, fastener?:int|string, film_w_m2k?:number, "
     "fix_rotation?:bool, flux_w_m2?:number, "
     "force_n?:number[3]|number|string, force_n_expr?:string, "
     "frame?:int|string|object, friction?:number, hold?:string[], "
     "joint?:object, link?:bool, magnitude?:number|string, "
     "magnitude_expr?:string, mate?:int|string, moment_n_mm?:number[3], "
     "moment_nmm?:number[3], occurrence?:int|string, point_mm?:any[3], "
     "points_mm?:any[], power_w?:number, preload_n?:number|string, "
     "preload_n_expr?:string, reaction_case?:int|string, "
     "region?:object, side?:'a'|'b', study:int, temperature_c?:number, "
     "torque_nmm?:number|string, torque_nmm_expr?:string, type:string, "
     "simulation?:int|string",
     remote::NoFlags, remote::Returns<StudyLoadAdded>()},
    {"load_cases_from_reactions",
     "Load a part's static study from an assembly's reaction cases. {study, "
     "assembly, cases? (names or ids; omitted, all), occurrence? (when the "
     "part is placed twice)}: a load case per reaction case, named after "
     "it, with a `mate_reaction` load for each mate of the part; `skipped` "
     "names mates between two fixed occurrences. `join`: a load case of "
     "that name the study has takes these loads beside its own (another "
     "assembly's at the same instant: a frame under both axles), answered "
     "in `joined`; without it the name is refused. A case that does not "
     "solve, a mate a load of the case reads already, a Frame-anchored "
     "mate on a solid study or a load in no case refuses it "
     "(docs/simulation/README.md#a-load-from-a-reaction-case).",
     "assembly:int|string, cases?:any[], join?:bool, "
     "occurrence?:int|string, study:int, simulation?:int|string",
     remote::NoFlags, remote::Returns<LoadCasesFromReactions>()},
    {"remove_load",
     "Remove a load from a study {study, id}. `load` is accepted for the "
     "same thing. It is the load's ID, as `add_load` and `list_studies` "
     "report it — this row said \"by index\", which is the same number only "
     "until you remove one.",
     "id^load:int, load^load:int, study:int, simulation?:int|string",
     remote::NoFlags, remote::Returns<SimEdit>()},
    {"add_refinement",
     "Add a local mesh refinement on an element: `size` is the target element "
     "edge length there, in MILLIMETRES (above 0), or an expression of the "
     "variables (size_expr; "
     "docs/scripting/rpc.md#numbers-that-take-an-expression). On `study` it "
     "is that study's own, and the study meshes apart; with no `study` it "
     "is on the simulation's mesh, which every study that sets none shares "
     "(the toolbar's Refine). A face refined already takes the size given "
     "(one refinement a face). A face a feature suppressed for the analysis "
     "made is refused, naming it.",
     "face:object|string, occurrence?:int|string, size?:number|string, "
     "size_expr?:string, study?:int, simulation?:int|string",
     remote::NoFlags, remote::Returns<SimEdit>()},
    {"remove_refinement",
     "Remove a refinement {face, study?}: the study's, or with no `study` "
     "the simulation's mesh's.",
     "face:object|string, study?:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimEdit>()},
    {"add_keep_face", "Topology optimization: mark a face to keep.",
     "face:object|string, study:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimEdit>()},
    {"add_keep_out",
     "Topology optimization: a region the result must leave empty "
     "{study, body} -- a body of this part, by name (a neighbour arrives as "
     "a Derived reference body) -- or {study, box_min, box_max}, a box in "
     "part coordinates, both corners [x, y, z] in MILLIMETRES. The tets "
     "whose centroids fall inside are removed before the run: void, and not "
     "design space (the volume fraction is of what remains). A body the "
     "part does not have is refused naming those it has; a keep-out that "
     "would take a support's, a load's or a keep face's tet is refused at "
     "the run (docs/topopt/README.md#keep-outs). Returns its index.",
     "body?:string, box_max?:number[3], box_min?:number[3], study:int, "
     "simulation?:int|string",
     remote::NoFlags, remote::Returns<StudyKeepOutAdded>()},
    {"remove_keep_out",
     "Remove a keep-out {study, index} (0-based, as list_studies lists "
     "them).",
     "index:int, study:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimEdit>()},
    {"check_topology",
     "A static check of a topology result before re-modelling from it "
     "{study, threshold?}: makes (or refreshes) two static studies of the "
     "result -- '<name>: shape', its tets at or above `threshold` (0..1, "
     "default the volume-matched level) connected to the supports, and "
     "'<name>: solid', every tet of the design domain -- with the topology "
     "study's supports, loads and load cases, and solves both as a JOB "
     "(kind 'check'; each one solve of K serving every case): it answers "
     "{started, job, kind, shape_study, solid_study}, study_status {job} "
     "follows it, cancel_study {job} stops it, and it is cancelled with "
     "its connection unless `outlive_client: true`. When both studies "
     "hold results for their inputs (a check already run, or a reopened "
     "project's) nothing starts and it answers per case the shape's and "
     "the solid's max_displacement_mm, max_von_mises_mpa and "
     "factor_of_safety, their displacement ratio, and each one's "
     "volume_mm3 and mass_g, `reused: true`: call it again when the job "
     "is done. `recompute: true` solves anyway. The two studies stay, for "
     "probe_study {case} and set_result_display {case}. Solid elements at "
     "a threshold, not SIMP-penalised stiffness "
     "(docs/topopt/README.md#a-static-study-of-the-optimised-shape).",
     "outlive_client?:bool, recompute?:bool, study:int, "
     "threshold?:number, simulation?:int|string",
     remote::NoFlags, remote::Returns<TopoCheckAnswer>()},
    {"remove_keep_face", "Unmark a kept face.",
     "face:object|string, study:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimEdit>()},
    {"mesh_study",
     "Mesh the study (Netgen tets) and KEEP the mesh for set_mesh_display "
     "(a part study with no loads yet meshes every solid body); "
     "returns per body its counts, worst quality and `report` "
     "(worst_elements with where each is, size_mm {min, mean, max}, "
     "thin_walls -- a wall crossed by ONE element, straightened_nodes -- "
     "what the fold check flattened, refinement_misses, volume {mesh_mm3, "
     "body_mm3, apart_mm3, allowed_mm3}, and on a bonded group its "
     "interfaces, unshared_nodes and loose_members, and `estimate` {tets, "
     "nodes, bytes, mean_wall_mm, thinnest_wall_mm?, wall_size_mm?, "
     "from_surface?: {tets, nodes, bytes}, available_bytes?} -- what the "
     "mesh was estimated to be before Netgen started and after its surface "
     "phase), and `findings`, the "
     "same as rows {level, code, text, at?, radius_mm?}. A mesh whose "
     "volume is not its body's, past what its curved faces' deflection "
     "allows, is refused. A mesh estimated past 80 % of the memory this "
     "instance has (its cgroup's limit when it runs under one) is refused "
     "before Netgen starts, naming the wall that sets its size; past 40 % "
     "it is made and its `estimate` finding is a warning. "
     "Synchronous by default — a fine mesh takes minutes, so either give the "
     "client a long timeout (the server finishes even if the client gives "
     "up) or pass `async: true`: the mesh then runs on a background job and "
     "study_status answers {running, meshing: true} until it lands, after "
     "which its `mesh` carries the same bodies/nodes/elements/worst_quality. "
     "Async answers `job` (its id) and, like run_study's, the job is "
     "cancelled when the connection that started it closes unless "
     "`outlive_client: true`. "
     "Takes `id` (or `study`, the same thing here) — see remove_study.",
     "async?:bool, id?:int, outlive_client?:bool, study?:int, "
     "simulation?:int|string",
     remote::NoFlags, remote::Returns<StudyMeshAnswer>()},
    {"run_study",
     "Solve the study (blocking, or `async` and poll study_status). Async "
     "meshes AND solves off the frame; the result is stored into the part "
     "the study belongs to even if another tab is active when it lands. A "
     "topology study always runs async. An async run is a JOB: the reply's "
     "`job` is its id, which study_status {job} and cancel_study {job} take, "
     "and it is cancelled when the connection that started it closes "
     "unless `outlive_client: true`. A run whose INPUTS hash the same as a "
     "stored result (the study with its expressions evaluated, the bodies' "
     "exact geometry, names and materials; on an assembly the taking-part "
     "occurrences and their placed bodies) is answered from it with "
     "`reused: true` and nothing computed -- a reopened project's result "
     "of any kind included; `input_hash` names the inputs, `recompute: true` "
     "runs anyway. A static run checks its peak has settled "
     "(docs/simulation/README.md#a-peak-that-has-settled): it halves the "
     "element size on the face each governing peak lies on (von Mises; for "
     "a printed material also the stress across the layers along "
     "`layer_normal` [x, y, z], the build direction in the part's frame, "
     "unitless -- without one, the largest principal stress), re-meshes "
     "and re-solves until every peak moves under 2 % or four refinements "
     "are spent; a peak on a support's edge is read away from it. "
     "`converge`: auto | always | never overrides the study's for this run "
     "(auto runs the check while a solve takes under the converge_auto_s "
     "preference, seconds). The refinements belong to the run and never to "
     "the study; the answer's `convergence` says what happened. Both are "
     "inputs, so a run with them is not answered from one without. Takes "
     "`id` (or `study`, the same thing here) — see remove_study. A study "
     "whose solver is calculix runs ccx in its own directory under the "
     "cache ($XDG_CACHE_HOME/lobole/calculix/<pid>-<n>, removed on success, "
     "kept and named in the refusal on failure); it is refused before "
     "anything starts when no ccx is found (naming every way to install "
     "one) or when its memory estimate exceeds what the machine has free, "
     "and a ccx failure is refused with ccx's first *ERROR line. "
     "`timeout_s` (seconds, CalculiX runs only; refused on an in-house "
     "study) kills ccx past it and refuses the run "
     "(docs/simulation/README.md#calculix). A NONLINEAR study (set_study "
     "nonlinear) runs on CalculiX the same way; one whose solve stops "
     "converging before its load is refused with the fraction of the load it "
     "reached and nothing stored; a snap-through run stops at its peak, and "
     "a jump or the deflection limit is bracketed by a second ccx run "
     "(docs/simulation/README.md#nonlinear-static). A synchronous (or reused) "
     "call answers the same summary as study_results (`reused`, `started: "
     "false`, `temperature` {min_c, max_c, stress_free_c}, `bulk_conductivity` "
     "flag, `max_stress` failure index ratio, `through_thickness` note, "
     "nonlinear `tolerance` ratio; beam `rotation` probes are study_results' "
     "alone).",
     "id?:int>=0, study?:int>=0, async?:bool, outlive_client?:bool, "
     "recompute?:bool, timeout_s?:number>0, converge?:string, "
     "layer_normal?:number[], simulation?:string|int",
     remote::NoFlags, remote::Returns<StudyResultAnswer>()},
    {"cancel_study",
     "Cancel a running study: {job} (the id run_study, run_motion_study, "
     "mesh_study, check_requirements or design_sweep answered -- any study "
     "job, motion included; a design sweep stops between points, keeping "
     "them) or `id` (or "
     "`study`, the same thing here; a part or assembly study's running "
     "job). A topology run keeps the best shape so far; a static or modal "
     "run stops at its next boundary (after meshing, or within a few "
     "iterations of an iterative solve; a direct factorization has no "
     "interruption points and ends first) and drops its answer. A job "
     "id that names no study job, or one that has ended, is refused.",
     "id?:int, job?:int, study?:int, simulation?:int|string",
     remote::BuildAware, remote::Returns<StudyCancelled>()},
    {"study_status",
     "Status/progress of a study: {running, job, meshing?, iteration…} "
     "while a job runs, else the cached result's state (with `input_hash`) "
     "plus `mesh` from the last mesh_study {async} (as mesh_study answers "
     "it: each body's report, its `volume` in mm3). Takes `id` (or `study`, "
     "the same thing here) — see remove_study — or `job`, a study job's id "
     "from any tab: {job, kind, study, running, fraction, elapsed_seconds, "
     "cancellable, outlives_client} while it runs, {running: false, outcome "
     "(done|cancelled|failed), error?, refused_on_memory?, cancel_reason?, "
     "seconds} once it has ended -- `refused_on_memory` {stage, need_bytes, "
     "available_bytes, dofs?, elements?} when the run was refused before it "
     "started because its estimate is past the free memory, as a blocking "
     "run's diagnostic insufficient_memory says it; an id that names no study "
     "job is refused, naming those there "
     "are. A running CalculiX study also says `memory_estimate_bytes` once "
     "its mesh is made, and its `solver` names the phase (writing the deck, "
     "solving, checking the answer); a nonlinear one also `load_fraction` "
     "(the load reached over the load it runs to, from ccx's .sta, as each "
     "increment lands). A running in-house static study says `iterations`: "
     "its iterative solve's so far, on the CPU or the GPU (0 for a direct "
     "one), and `solver` only once it has chosen one (from its mesh's size: "
     "absent while it meshes and assembles); `gpu_declined`, once a GPU "
     "that was offered is not solving it, says why (too little device "
     "memory, or the GPU solve gave up) while it runs on the CPU instead.",
     "id?:int, job?:int, study?:int, simulation?:int|string",
     remote::ReadOnly | remote::BuildAware, remote::Returns<StudyStatus>()},
    {"study_results",
     "Result summary: {type, elements, nodes, stale} plus a `bodies` "
     "array, one entry PER BODY, because a part study meshes and solves each "
     "body separately (a part's bodies share no bonded contact, but for a "
     "shell's `tie`: docs/simulation/README.md#a-shell-tied-to-a-solid, each "
     "side's `tied`); an assembly "
     "study bonds its participants "
     "(docs/simulation/README.md#assembly-studies). A body carries "
     "max_displacement_mm: {value, at}, max_von_mises_mpa: {value, at} and "
     "factor_of_safety with factor_of_safety_at_mm for a static study (the "
     "top level: factor_of_safety_at {at_mm, body, criterion}, and, with "
     "laminates, laminate_governing {body, faces, kind, ply, criterion, "
     "index, factor_of_safety, at_mm}: "
     "docs/simulation/README.md#where-a-factor-of-safety-is-read), "
     "`frequencies_hz` for a modal one, "
     "and the optimization summary for a topology one (a modal body also "
     "`modes`: each {frequency_hz, rigid, effective_mass_kg [x, y, z], "
     "mass_fraction [x, y, z] (that mass over the body's `mass_kg`: a mode "
     "carrying 0.4 % of the body sideways is a local one, not its sway)}, "
     "with `mass_kg`, `effective_mass_fraction` (the modes' sum) and, "
     "free-free, "
     "`rigid_modes`, and at the top `free`: "
     "docs/simulation/README.md#free-free-modes); the static "
     "maxima are "
     "also aggregated at the top level. Read a modal result as "
     "`bodies[i].frequencies_hz`. A shell body's `shell` block carries, for "
     "a laminate, `laminates`: [{faces, reference_direction, thickness_mm, "
     "mass_per_area_kg_m2, plies: [{ply, material, thickness_mm, angle_deg, "
     "sigma1_mpa {max, min}, sigma2_mpa, tau12_max_mpa, failure: "
     "{max_stress, mode, tsai_wu, max_stress_at_mm, tsai_wu_at_mm} | null "
     "(no strengths)}], core?: {ply, lever_mm, tau_l_max_mpa, "
     "tau_w_max_mpa, shear_index | null, shear_index_at_mm, wrinkling: "
     "{index, ply, at_mm} | null} for a sandwich "
     "(docs/simulation/README.md#a-cores-strength), governing: {kind: ply | "
     "core_shear | face_wrinkling, ply, criterion, at_mm, index, "
     "factor_of_safety, ...}}] "
     "(docs/simulation/README.md#laminates), "
     "and `junction_nodes`. A solid wall meshed one tet10 through and long "
     "against its wall and curvature puts `coarse_walls` [{body, face, "
     "element?, wall_mm, element_mm, radius_mm, measure, "
     "trusted_element_mm, at_mm}] and a warning in this answer and "
     "run_study's (#coarse-tet10-on-a-thin-wall). This row used to name the "
     "per-body keys "
     "as though they were top-level, which is a KeyError rather than a wrong "
     "answer, but only after the solve has been paid for. Refused with "
     "\"study has not been run\" when there is "
     "nothing to report: a study never run. A result is saved with the "
     "project beside its study and reads current after a reopen while its "
     "inputs hash as they did, stale otherwise (`has_results`, `stale` in "
     "list_studies). Takes `id` (or "
     "`study`, the same thing here) — see remove_study. A static study also "
     "reports max_principal_mpa {value, at, body}: the largest TENSILE "
     "principal stress, MPa, which a brittle material (a printed plastic) "
     "breaks on where von Mises is the yield check. `layer_normal` [x, y, z] "
     "(a direction in the part's frame, unitless; a part study only) is a "
     "printed part's BUILD direction: the answer adds max_across_layers_mpa "
     "{value, at, body} (the largest normal stress on the layer planes, n·σ·n, "
     "tension positive) and interlayer_factor_of_safety against the "
     "material's interlayer strength (pla 17, petg 18 MPa). The study is "
     "isotropic, so one solve answers every orientation "
     "(docs/simulation/README.md#printed-layers). Refused on a material with "
     "no interlayer strength, and on a result saved before v172, which kept "
     "no stress tensor. Beside them max_principal_strain_pct {value, at, "
     "body} (and with `layer_normal` max_across_layers_strain_pct): the "
     "largest tensile principal strain, percent, which a member meant to "
     "bend (a snap hook, a flexure) is judged on against the material's "
     "yield_strain_pct (describe `materials`). It is the stress through the "
     "body's isotropic compliance, so it is absent where that is not the "
     "strain: a plastic or large-deformation result, a mesh joining several "
     "materials, a result without its tensor "
     "(docs/simulation/README.md#strain). A static body (and each case) "
     "also carries "
     "`reactions` [{support, type, force_n [x,y,z] N -- what the support "
     "exerts on the part; moment_n_mm [x,y,z] N mm, its moment about the "
     "frame's origin (the part's; world on an assembly study), absent on a "
     "result saved before it was kept; a pin's contact_area_mm2 of "
     "face_area_mm2}], and, "
     "when its peak von Mises sits within one element of a support's edge "
     "(a clamp's rim, where the stress is a singularity that grows with the "
     "mesh), `peak_at_support_edge` {support, type, max_von_mises_away_mpa, "
     "away_at, factor_of_safety_away}: the largest stress farther than the "
     "support's reach from every support's edge (a quarter of a pin's bore "
     "radius; a quarter of a fixed face's largest extent; never less than "
     "one element). With layer_normal it adds max_across_layers_away_mpa "
     "and across_layers_away_at, the stress across the layers read the "
     "same way, and factor_of_safety_away is the governing (smaller) of the "
     "two, named by `governing`. The top level carries the flag of its own "
     "peak, and the factor of safety's receipt says so "
     "(docs/simulation/README.md#a-peak-on-a-supports-edge). A static "
     "result names its `solver`; one solved on CalculiX says \"calculix "
     "2.NN\", carries `calculix` {residual, residual_floor, "
     "energy_residual} (its displacement's |K u - f| / |f| against this "
     "study's own stiffness, the part of it the printed precision accounts "
     "for, and |u . (K u - f)| / |u . f|, which the precision barely moves "
     "and which is held to 1e-6), and, when the "
     "session holds an in-house result of the same study, "
     "`in_house_agreement` {max_displacement_rel, max_von_mises_rel}, or "
     "{not_compared: why} when the two runs ended on different meshes: "
     "reported beside the answer, never folded into its receipt, which "
     "stays a prediction with oracle calculix/static "
     "(docs/simulation/README.md#calculix). A static "
     "result also carries `convergence` {status: converged | not converged "
     "| not checked, converged, stopped? (time | steps | failed), "
     "stopped_seconds?, why?, last_change_pct, layer_normal?, steps "
     "[{refined [{body, face, size_mm}], nodes, seconds, peaks [{body, "
     "quantity, away_from_support_edge, mpa}]}]} "
     "(docs/simulation/README.md#a-peak-that-has-settled), and the receipt "
     "says whether its peak converged. A BUCKLING result "
     "(docs/simulation/README.md#buckling) carries, per body, "
     "`buckling_factors` (every factor found, signed -- a negative one "
     "buckles under the reversed load -- ascending by magnitude), "
     "`buckling_factor` (the smallest positive; null with `why_none` when "
     "nothing in the load buckles), `knockdown` {value, class: flat | "
     "member | cylinder | cone | sphere, face?, radius_mm?, wall_mm?} (NASA "
     "SP-8007 on a curved wall the first mode peaks on; 1 on a flat face "
     "or a member), `yield_factor` (yield / peak von Mises of the base "
     "state, factor 1), `interlayer_factor` (a printed material: interlayer "
     "strength / peak tension, `interlayer_from` max_principal, or "
     "across_layers with `layer_normal`), `governing_factor` (1/g = "
     "1/(knockdown x buckling) + 1/min(yield, interlayer): Rankine-Gordon), "
     "`base_state` {max_von_mises_mpa, max_displacement_mm}, and the flags "
     "`mode_at_load_edge` {load, type, face} (the first mode is local "
     "where a load enters: crippling, not member buckling) and "
     "`through_thickness` (the mode bends a wall with one element through "
     "it). The top level has buckling_factor, governing_factor, "
     "factor_of_safety (= governing_factor), `notes`, `warnings`, "
     "`convergence` of the base state, and a receipt with oracle "
     "in_house/buckle (calculix/buckle on CalculiX), basis predicted. A "
     "NONLINEAR result (set_study nonlinear) carries per body `nonlinear` "
     "{factor (the load factor its fields are at: 1, or the peak), "
     "increments, ccx_runs, curve [{factor, max_displacement_mm}] (every "
     "converged increment), equilibrium {residual_criterion (ccx's largest "
     "residual over the mean nodal force), imbalance (the supports' total "
     "reaction against the load applied there, a pressure on the deformed "
     "faces, over the load carried), tolerance}, first_yield_factor (the "
     "factor the peak von Mises first reaches yield at; null when it does "
     "not), snapped? {from_factor, to_factor} (a large-deformation run "
     "that jumped to another branch on its way: warned), and on a "
     "snap-through run linear_factor, imperfection_mm, imperfection, "
     "deflection_limit_mm, max_factor (the cap: twice the linear factor), "
     "peak_at (limit_point | snap | deflection_limit | none), peak_factor, "
     "peak_bracket [low, high] (null with why_none at none)}; the top level "
     "has `nonlinear` {kind: large_deformation | snap_through, peak_factor, "
     "governing_factor (the peak, or the first yield when earlier), peak_at, "
     "body}, `notes` and `warnings`. A snap-through study's "
     "factor_of_safety is its governing factor, with a receipt claim "
     "\"peak load factor >= 1\" (oracle calculix/nonlinear); a "
     "large-deformation one's is yield over the Cauchy stress at the load "
     "(docs/simulation/README.md#nonlinear-static). A study with a CONTACT "
     "also carries per body `contacts` [{support | occurrence (the contact "
     "support's load id, or the contact participant's occurrence), kind: "
     "support | participant, name (ground, or the partner), friction "
     "(unitless), penalty_mpa_per_mm (the derived contact stiffness: "
     "pressure per overclosure), area_mm2 (the pair's faces on the body's "
     "side), closed_area_mm2 and open_area_mm2 (of those, in contact and "
     "not), force_n [x,y,z] N and moment_n_mm [x,y,z] N mm (what the "
     "partner exerts on that side, the moment about the frame's origin), "
     "normal_force_n, shear_force_n, max_pressure_mpa, mean_pressure_mpa "
     "(normal force over the closed area)}], a contact support's "
     "`reactions` row its contact_area_mm2 of face_area_mm2, `nonlinear` "
     "{large_deformation, stabilization? (what the weak springs holding a "
     "part held only by a contact carried, over the load)}, and the top "
     "level `nonlinear` {kind: contact} (docs/simulation/README.md#contact). "
     "A PLASTIC study (nonlinear plasticity: true) carries per body "
     "max_plastic_strain (the peak equivalent plastic strain, unitless), "
     "max_residual_displacement_mm (what is left once the load is taken off "
     "again; absent when it collapsed), and in `nonlinear` `plasticity` "
     "{unloaded, strain_limit (where its hardening data ends), collapsed, "
     "collapse_bracket? [low, high]}; the top level max_plastic_strain "
     "{value, at, body}, max_residual_displacement_mm {value, at, body}, "
     "and `nonlinear` {kind: plasticity, collapse_factor?}. Its stress is "
     "CalculiX's own at each Gauss point, carried to the nodes. A run that "
     "stops converging as its stiffness runs out has COLLAPSED below its "
     "load: that factor is its factor_of_safety (receipt \"collapse load "
     "factor >= 1\"); one that carries its load keeps yield over the peak "
     "von Mises. A plastic strain past strain_limit is warned "
     "(docs/simulation/README.md#plasticity). A THERMAL result carries per "
     "body max_temperature_c, min_temperature_c and max_heat_flux_w_m2 "
     "{value, at}, `flows` [{load, type, watts_out}] (the heat through each "
     "load, W, positive out of the part: a held face's from K_T T - Q at its "
     "nodes, a convecting face's integral of h (T - T_amb), a flux face's "
     "and a source's their applied power), `balance` {in_w, out_w, "
     "imbalance_w}, and where the material has a service temperature "
     "temperature_margin_k, service_max_c and service_basis; the top level "
     "the peaks {value, at, body} (null when no body was solved), "
     "temperature_margin_k {value, body, "
     "service_max_c, basis}, `convergence` (on the peak temperature rise), "
     "`warnings` (bulk_conductivity: true when a printed material's "
     "conductivity is its bulk resin's), "
     "and a receipt claiming \"peak temperature below the material's "
     "service temperature\" (oracle in_house/heat or calculix/heat). A "
     "static result under a thermal_load adds `temperature` {min_c, max_c, "
     "stress_free_c, from_study?} and warns of a body past its service "
     "temperature (docs/simulation/README.md#thermal). A static result's "
     "`reaction_total` {force_n [x,y,z]} is the resultant of every "
     "support's reaction, and a result run in this session adds "
     "`applied_total` {force_n}, the resultant of everything applied "
     "(forces, pressures, gravity): the two cancel when the study is in "
     "balance, so that check is one read (per case in `cases`). A BEAM "
     "study's result (docs/simulation/README.md#beam-studies) is {model: "
     "beam, solver, nodes, elements, dof, max_von_mises (MPa, the combined "
     "stress), max_displacement (mm), frame {members [{name, member, od_mm, "
     "wall_mm, material, path_length_mm, modelled_mm}], joints [{members, "
     "kind: cope | mitre | near, at_mm, eccentricity_mm, linked}], "
     "unattached, not_modelled [{body, why}], mass_kg (node to node), "
     "path_mass_kg}, cases [{name, allowable_mpa (null: each member's own "
     "yield), buckling_safety_factor, members [{name, axial_n (the largest "
     "magnitude), axial_max_n and axial_min_n (signed, tension positive: "
     "the most tensile and the most compressive along the member), shear_n, "
     "torque_nmm, moment_nmm, axial_stress_mpa, bending_stress_mpa, "
     "combined_stress_mpa, at_mm (arc length along the member's path), "
     "fibre_stress_mpa, fibre_at_mm, factor_of_safety, stress_ratio (the "
     "combined stress over what the case allows), buckling_ratio (the most "
     "compression times the case's factor over the Euler load, pinned ends; "
     "null on a bent member), buckling_length_mm (its longest span between "
     "joints), strain_energy_mj}], "
     "max_combined_stress_mpa, max_at, max_fibre_stress_mpa, max_fibre_at, "
     "max_displacement_mm, reactions [{load, force_n, moment_nmm}], "
     "load_points [{load, type, points [{at_mm, displacement_mm, "
     "rotation_rad}]}], residual, nodes? (with `nodes: true`: every node's "
     "at_mm, displacement_mm, rotation_rad), rotation?}], not_checked, "
     "receipt}. `rotation` {points_mm, axis_origin_mm, axis_dir} is a "
     "probe: per case the least-squares rigid rotation (rotation_deg) of "
     "the nodes nearest those points about the axis, and, when the case "
     "has one couple about the same axis, torsional_stiffness_nm_per_deg "
     "(its torque over that rotation). `members` [names] answers those "
     "members only, each a body or a Pipe name (an unknown one refused "
     "naming them): their rows, and each case's maxima and the receipt "
     "over them; on any study that is not a beam (a topology one "
     "included) `nodes`, `rotation` and `members` are refused. Solved on "
     "CalculiX (set_study solver: calculix), "
     "`in_house_agreement` {max_displacement_rel, max_von_mises_rel} "
     "compares it with the in-house beams' answer "
     "(docs/simulation/README.md#a-beam-study-on-calculix).",
     "id?:int, layer_normal?:number[3], members?:string[], nodes?:bool, "
     "rotation?:object, study?:int, simulation?:int|string",
     remote::ReadOnly, remote::Returns<StudyResultAnswer>()},
    {"size_members",
     "Size a tube frame's members from stocked sizes "
     "(docs/simulation/README.md#sizing-the-members) {studies: [study ids of "
     "the simulation in front, or {simulation: its name or id, study}], "
     "ladders?, groups?, stiffness?, max_rounds?, apply?, async?, "
     "outlive_client?}. Every study is a BEAM study, in-house, of one part "
     "or of several; each round solves them all and steps every member over "
     "what its cases allow (a member row's stress_ratio or buckling_ratio "
     "above 1: set_study allowable_mpa, buckling_safety_factor) one size up "
     "its ladder. When only members at the top of theirs are over, the "
     "neighbour at their joints that stores the most strain energy there "
     "steps (relief); with everything holding and a `stiffness` requirement "
     "unmet, the one whose strain energy per gram at its next size is the "
     "largest. A member never steps down, so start from the smallest size "
     "it may have. `ladders` [{members: [names], sizes: [designations, "
     "\"25.4x1.65\", smallest first]}]: stocked sizes of the member's "
     "material, each larger than the one before in area and second moment; "
     "its present size alone holds a member at it; default every stocked "
     "size above the present one that its bends take. `groups` [[names]]: "
     "members sized together, as one name in two studied parts is already. "
     "A member is named by its body or its "
     "Pipe. `stiffness` [requirement ids]: study_result requirements on these "
     "studies, torsional_stiffness at_least, max_displacement or "
     "displacement_at at_most. `max_rounds` (default: the steps the ladders "
     "hold, and one). Answers {job, feasible, stopped_by: holds | ladders "
     "(nothing left can step) | max_rounds | cancelled, over [{member, kind: "
     "stress | buckling, ratio, simulation, study, case?, at_top}] (empty "
     "when every member holds), groups [{members, before, after, od_mm, "
     "wall_mm, worst, set_by? {from, to, why: stress | buckling | relief | "
     "stiffness, because?, requirement?}}], stiffness? [{requirement, value, "
     "unit, bound, met}], parts [{part, name, mass_before_kg, "
     "mass_after_kg}] (node to node), not_judged (bent members in "
     "compression, which no Euler load describes), rounds [{max_ratio, "
     "stiffness?, steps}], seconds}. Without `apply` the document is "
     "unchanged. `apply: true` sets the sizes of a feasible answer on the "
     "Pipes of every part in one undo step, solves the studies again on the "
     "rebuilt parts and takes the edit back if something does not hold "
     "there: `applied`, `not_applied` (why), `regen`, `requirements` (the "
     "ones it moved). Refused before anything starts: an unknown key, "
     "member, size or requirement, a study that is not a beam study or "
     "solves on CalculiX, a member with no allowable and no yield, a Pipe "
     "sized by an expression with a ladder to climb, members together that "
     "start at two sizes (a Pipe's mirrored and patterned copies are always "
     "together, each judged where it is). A job (size_members): "
     "async answers {job}; "
     "study_status {job} follows it, cancel_study {job} stops it, the "
     "document unchanged; otherwise the call waits. size_members_result "
     "{job?} reads the last few answers.",
     "apply?:bool, async?:bool, groups?:any[], ladders?:object[], "
     "max_rounds?:int, outlive_client?:bool, stiffness?:int[], "
     "studies:any[]",
     remote::NotInBatch, remote::Returns<SizeMembersAnswer>()},
    {"size_members_result",
     "A size_members search's answer {job?: the job id, else the last one}: "
     "what size_members answered once finished, or {job, running: true, "
     "fraction, label} while it runs. Refused naming the jobs kept.",
     "job?:int", remote::Deferrable | remote::ReadOnly | remote::BuildAware,
     remote::Returns<SizeMembersAnswer>()},
    {"set_result_display",
     "Choose the result field the VIEWPORT draws, and how far it exaggerates "
     "the deformation {study, field, deform_scale?, mode? (0-based, which "
     "mode shape for a modal or buckling study), threshold?, range_min?, "
     "range_max?, layer_normal?, markers?}. `field`: von_mises | "
     "displacement | principal_max | principal_mid | principal_min (the "
     "principal stresses, MPa, tension positive) | factor_of_safety (yield / "
     "von Mises, its low end the hot one) | across_layers (the normal stress "
     "along `layer_normal` [x, y, z], the build direction in the part's "
     "frame, MPa) | interlayer_factor (the material's interlayer strength "
     "over it) | plastic_strain (a plastic study's) | contact_pressure (MPa, "
     "a contact study's, run in this session) | temperature | heat_flux | "
     "shape | density | none; a BEAM study's, drawn on its tubes "
     "(docs/simulation/README.md#the-result-drawn-on-the-tubes): "
     "combined_stress | fibre_stress | bending_stress (MPa) | axial_stress "
     "(MPa) | axial_force (N; both signed, tension positive) | displacement "
     "| factor_of_safety, a solid study's field refused on it and its own "
     "on a solid one. A field the study's result does not hold is "
     "refused, saying what is missing. `range_min` / `range_max` clamp the "
     "legend in the field's own unit (null gives that end back to the "
     "field): past them the picture takes the over and under colours. "
     "range_max \"yield\" (a stress field's) sets it at the least yield "
     "strength of the solved bodies, which shows what has yielded. "
     "`markers` (default on) marks the field's maximum and minimum (a "
     "factor's least only). "
     "(temperature: a "
     "thermal study's, or a static one's under a thermal_load, its legend in "
     "degrees C; heat_flux: a thermal study's, W/m^2). It colours the raster "
     "viewport, which is "
     "what "
     "`screenshot` captures. It does NOT reach `render_still`: the path "
     "tracer renders the MODEL, so a still taken after this shows the "
     "undeformed part in its own material and looks like the call silently "
     "did nothing. A static study with load cases shows `case` (its name or "
     "0-based index). `mirror` (a simulation with a symmetry plane's) "
     "draws the half model with its mirror image. `surface` (a shell "
     "result's: docs/simulation/README.md#shell-studies): worst (default, "
     "the worse of the wall's two surfaces at each node), top (the side its "
     "faces were picked on), mid or bottom, which every stress field and "
     "the factor of safety read.",
     "case?:int|string, deform_scale?:number, field?:string, "
     "layer_normal?:number[3]|null, markers?:bool, mirror?:bool, "
     "mode?:int>=0, range_max?:number|'yield'|null, "
     "range_min?:number|null, study?:int, surface?:string, "
     "threshold?:number, simulation?:int|string",
     remote::NoFlags, remote::Returns<SimResultDisplay>()},
    {"set_mesh_display",
     "Draw the mesh mesh_study kept in place of the body {study?, view: off "
     "| edges | quality | size}: its element edges, alone or over a colour "
     "by each element's quality (the worse of its shape and its scaled "
     "Jacobian, 1 good) or its size in mm. A section then cuts it along "
     "whole elements, so the interior tets show. Display only; it colours "
     "the raster viewport, which is what `screenshot` captures, and switches "
     "a result field off (one picture at a time). Refused when the study has "
     "no kept mesh. Answers `stale` when the geometry or the mesh settings "
     "moved since it was made.",
     "study?:int, view?:string, simulation?:int|string", remote::NoFlags,
     remote::Returns<SimMeshDisplay>()},
    {"check_study",
     "Everything a run of the study would refuse, AT ONCE, each with the "
     "call that fixes it {id (or study)} -> {ok, problems: [{code, message, "
     "load_id?, body?, face?, fix?: {method, params, note?}}]}. Read-only: "
     "nothing is meshed, solved or changed. `code`: no_loads | no_support | "
     "material | anchor | refinement_anchor (a face that is gone) | "
     "load_geometry (a torque on a face that is not a cylinder, a remote "
     "load with no point, a pin on a flat face) | region (a load region "
     "holding no facet of its face: found once mesh_study has kept a mesh) | "
     "load_cases | setup | expression | stale_mesh | solver (CalculiX is not "
     "installed) | mesh_memory (a body's mesh estimated past 80 % of the "
     "memory this instance has, naming the wall that sets it) | plan (what the "
     "planner refuses that is not itemised; on "
     "an assembly study every refusal is this one row). `fix.params` is the "
     "call to make, with null where the caller chooses (a face, a "
     "material). run_study refuses the first of these; this is the list.",
     "id?:int, study?:int, simulation?:int|string", remote::ReadOnly,
     remote::Returns<StudyCheckAnswer>()},
    {"export_study_result",
     "Write a solved study's result as a VTK unstructured grid {id (or "
     "study), path, case?} for ParaView or another post-processor: the "
     "tet10 mesh as VTK_QUADRATIC_TETRA (VTK's node order, right-handed) "
     "with point data displacement (mm), von_mises and stress (MPa; the "
     "tensor as XX YY ZZ XY YZ XZ), and where the result holds them "
     "plastic_strain, temperature (degrees C), heat_flux (W/m^2) and "
     "mode_<k>; cell data body, domain and a topology result's density. "
     "ASCII, written to `path` (a .vtu), never returned inline. It writes "
     "the WHOLE result, which the session keeps from a run, and which a "
     "study with keep: full stores, after a reopen too "
     "(docs/simulation/README.md#a-full-result); a surface result "
     "reopened from disk keeps its boundary surface only and is refused, "
     "saying to run again (run_study {recompute: true}) or to keep the "
     "whole field. A BEAM study's frame is written with each element a "
     "VTK_LINE: point data displacement (mm) and rotation (rad), cell data "
     "member, axial_n (signed, + tension), combined_mpa and fibre_mpa. A "
     "study with load "
     "cases names `case` (its name or 0-based index).",
     "case?:int|string, id?:int, path?:string, study?:int, "
     "simulation?:int|string",
     remote::NotInBatch, remote::Returns<StudyVtuExport>()},
    {"probe_study",
     "How one FACE moved and how hard it is stressed under a solved static "
     "study {id (or study), face, occurrence?, at?}; on an ASSEMBLY study "
     "`occurrence` names the placed part the face is on, and the facets of "
     "the meshed fuse that lie on it are read (at and the answer in world "
     "coordinates). Stress: von_mises_max_mpa (the "
     "largest nodal von Mises on the face, MPa) at von_mises_max_at_mm, and "
     "von_mises_mean_mpa (area-weighted over the face) -- a tooth root or a "
     "fillet, where the global peak may sit in a sharp corner whose value "
     "grows with the mesh. Motion, as a rigid body: the least-squares "
     "small-displacement fit "
     "of the face's mesh nodes, u(p) = translation + rotation x (p - "
     "centroid), each node weighted by the area it stands for. Returns "
     "{nodes, area_mm2, von_mises_max_mpa, von_mises_max_at_mm, "
     "von_mises_mean_mpa, centroid_mm, translation_mm (the centroid's "
     "displacement, MILLIMETRES), rotation_rad (a small-angle rotation "
     "vector, RADIANS), rotation_magnitude_deg, rms_residual_mm (what the "
     "rigid fit leaves: the face's own distortion)}. `at` is a point "
     "[x, y, z] in MILLIMETRES (part coordinates): the fitted motion carried "
     "there comes back as displacement_at_mm -- where whatever the face "
     "holds rigidly goes, a bearing seat's shaft, the lens on that shaft. "
     "The maxima study_results reports are somewhere on the part; this is "
     "what one seat did. Refused on a stale study (re-run it: the face "
     "named now may not be the face that was meshed), an assembly study "
     "without `occurrence` (or a part study with one), "
     "or a modal or topology one (docs/simulation/README.md#probing-a-face). "
     "A study with load cases takes `case` (its name or 0-based index; "
     "default the first). Also principal_max_mpa, principal_max_at_mm and "
     "principal_mean_mpa: the face's largest TENSILE principal stress; and "
     "with `layer_normal` [x, y, z] (the build direction, unitless, as "
     "study_results takes it) across_layers_max_mpa, "
     "across_layers_max_at_mm and across_layers_mean_mpa: the tension "
     "pulling the face's printed layers apart "
     "(docs/simulation/README.md#printed-layers). The STRAIN on the face, "
     "percent: principal_strain_max_pct, principal_strain_max_at_mm and "
     "principal_strain_mean_pct (the largest tensile principal strain), and "
     "with `layer_normal` across_layers_strain_max_pct, _max_at_mm and "
     "_mean_pct; where the result gives no strain, `strain_unavailable` "
     "says why instead (docs/simulation/README.md#strain). A plastic "
     "result adds "
     "plastic_strain_max (and _at_mm) and plastic_strain_mean (the "
     "equivalent plastic strain on the face, unitless), and "
     "residual_translation_mm / residual_rotation_rad: the face's rigid "
     "motion once the load is off (docs/simulation/README.md#plasticity).",
     "at?:number[3], case?:int|string, face?:object|string, id?:int, "
     "layer_normal?:number[3], occurrence?:int|string, study?:int, "
     "simulation?:int|string",
     remote::ReadOnly, remote::Returns<StudyProbe>()},
    {"export_study_inp",
     "Write the CalculiX deck a STATIC, BUCKLING or THERMAL study would run "
     "{id (or study), "
     "path, body?, case?} -- a nonlinear one's large-deformation deck "
     "(NLGEOM steps, a pressure as a follower *DLOAD, a torque or remote load "
     "on a *COUPLING reference node; a snap-through run's is refused, its "
     "seed and cap being found when it runs): our Netgen mesh as C3D10 "
     "elements (one ELSET per "
     "bonded member), a material per domain (E and density in MPa and "
     "t/mm^3: the deck is mm, N, MPa), the assembled nodal forces as *CLOAD "
     "(every load kind, gravity included, as the in-house solve applies "
     "them), fixed supports as *BOUNDARY and a pin's nodes in a cylindrical "
     "*TRANSFORM held where the in-house contact iteration found the pin "
     "pressing. Meshes now; needs no ccx. A study meshing several bodies "
     "names one with `body`; one with load cases names `case` (its name or "
     "0-based index): each is its own deck. A thermal study's is its heat "
     "deck (*HEAT TRANSFER, STEADY STATE: *CONDUCTIVITY, held nodes on "
     "degree of freedom 11, the nodal heat as *CFLUX, *FILM on the "
     "convecting faces; mm, mW, degrees C); a static study's under a "
     "thermal_load carries *EXPANSION and the nodes' *TEMPERATURE. Refused "
     "on a modal or topology study (docs/simulation/README.md#calculix).",
     "body?:string, case?:int|string, id?:int, path?:string, "
     "study?:int, simulation?:int|string",
     remote::NotInBatch, remote::Returns<StudyInpExport>()},
    {"sample_study",
     "The solved fields at one POINT of a static, buckling (its base state) "
     "or thermal study {id (or study), at_mm: [x, y, z], case?}. A result "
     "that keeps its whole field (keep: full, after a reopen too: "
     "docs/simulation/README.md#a-full-result) answers from the element "
     "holding the point, through its quadratic shape functions (`inside` "
     "true, `element` which, `node_at_mm` the point itself, `distance_mm` "
     "0); otherwise, and for a point in no element, the solved node "
     "nearest `at_mm` (part coordinates, mm; a surface result keeps its "
     "boundary only, so a point inside the part reads the nearest "
     "surface node), `inside` false, `node_at_mm` and `distance_mm` saying "
     "which, its "
     "displacement_mm, stress_mpa [xx, yy, zz, xy, yz, zx] (MPa, tension "
     "positive), von_mises_mpa, and where the result has them "
     "temperature_c and plastic_strain. What a benchmark's target is read "
     "at -- a stress component at a named point "
     "(docs/simulation/reference-cases.md). Refused on a stale or unrun "
     "study, a modal or topology one, and an at_mm that is not three "
     "finite numbers. `surface` says which of a shell's surfaces the "
     "stresses are of, as set_result_display's does: worst (default), top, "
     "mid or bottom; refused where the body was solved as tets.",
     "at_mm?:number[3], case?:int|string, id?:int, study?:int, "
     "surface?:string, simulation?:int|string",
     remote::ReadOnly, remote::Returns<StudySample>()},
    {"set_topo_ghost", "Toggle the topology-optimization ghost overlay.",
     "on?:bool, study:int, simulation?:int|string", remote::NoFlags,
     remote::Returns<TopoGhost>()},
    {"export_topo_stl", "Export the optimized topology as STL.",
     "path:string, smooth?:int, study:int, threshold?:number, "
     "simulation?:int|string",
     remote::NotInBatch, remote::Returns<TopoStlExport>()},
    {"topo_to_body",
     "A topology result as a body to model against {study, path, name?, "
     "threshold?, smooth?}: the smoothed iso-surface (export_topo_stl's) is "
     "written to `path` and imported, in the part's own coordinates, as a "
     "new part `name` (default '<study> shape') with the design body's "
     "material -- a sewn solid of the surface's triangles that booleans, "
     "measures, sections and derived copies take. The import re-reads "
     "`path` when it regenerates, so keep the file with the project. "
     "Returns the part, its volume_mm3, the triangle count and whether the "
     "surface was watertight (docs/topopt/README.md#a-body-from-the-result).",
     "name?:string, path:string, smooth?:int, study:int, "
     "threshold?:number, simulation?:int|string",
     remote::NotInBatch, remote::Returns<TopoBodyAnswer>()},
    {"adopt_results",
     "Read the FEM and motion study results saved in the project at `path` "
     "and install each one whose stored input hash equals the current input "
     "hash of a study in the open project, matched by input hash rather "
     "than by id or name. Answers a row per study of the open project "
     "(`studies`: [{document, simulation?, study, name, input_hash, "
     "adopted, from?}]); a saved result with no match is ignored, a study "
     "with no match keeps what it has, and nothing is solved. Missing "
     "`path` or one that is not a project is refused before anything is "
     "installed.",
     "path:string", remote::NotInBatch, remote::Returns<AdoptResultsAnswer>()},
};
std::span<const MethodDoc> SimulationMethodDocs() { return SimulationMethods; }

namespace {

// Which of a shell's surfaces `surface` names (docs/simulation/README.md
// #shell-studies).
fem::ShellSurface ShellSurfaceOf(const json& v) {
  const std::string w = v.is_string() ? v.get<std::string>() : "";
  if (w == "worst")
    return fem::ShellSurface::Worst;
  if (w == "top")
    return fem::ShellSurface::Top;
  if (w == "mid")
    return fem::ShellSurface::Mid;
  if (w == "bottom")
    return fem::ShellSurface::Bottom;
  throw std::runtime_error("surface is worst, top, mid or bottom (a "
                           "shell result's); got " +
                           v.dump());
}

// sample_study: the fields at the solved surface's node nearest a point.
StudySample SampleStudy(ui::AppState& state, Host& host, const RpcParams& p) {
  ui::ReapBackgroundJobs(state);
  const uint64_t id =
      StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                   p.contains("study"), p.value("study", uint64_t{0}));
  const fem::Study& s = host.Require(id);
  if (s.type == fem::AnalysisType::Modal ||
      s.type == fem::AnalysisType::Topology)
    throw std::runtime_error(
        std::string("sample_study reads a static, buckling or thermal "
                    "study's fields; this study is ") +
        fem::AnalysisTypeToString(s.type));
  if (!p.contains("at_mm"))
    throw std::runtime_error("sample_study needs `at_mm`, the point [x, y, z] "
                             "(mm, part coordinates)");
  const glm::dvec3 at = remote::Vec3Param(p.at("at_mm"), "at_mm");
  if (!std::isfinite(at.x) || !std::isfinite(at.y) || !std::isfinite(at.z))
    throw std::runtime_error("at_mm is three finite numbers");
  const fem::ShellSurface surface = p.contains("surface")
                                        ? ShellSurfaceOf(p.at("surface"))
                                        : fem::ShellSurface::Worst;
  const fem::StudyRuntime* rt = host.Results(id);
  if (!rt)
    throw std::runtime_error("study has not been run");
  if (host.Stale(id))
    throw std::runtime_error("the study is stale: the part changed after it "
                             "was solved -- run_study again first");
  const int caseIdx =
      p.contains("case") ? CaseIndex(rt->caseNames, p.at("case")) : 0;
  // A result that kept its interior (keep: full, docs/simulation/README.md
  // #a-full-result): the element that holds the point, and the fields
  // there through its own quadratic shape functions.
  for (const fem::StudyBodyResult& b : rt->bodies) {
    const fem::FemMesh& mesh = b.mesh;
    for (size_t t = 0; t < mesh.tets.size(); ++t) {
      const auto& e = mesh.tets[t];
      const glm::dvec3 x0 = mesh.nodes[e[0]];
      const glm::dmat3 J(mesh.nodes[e[1]] - x0, mesh.nodes[e[2]] - x0,
                         mesh.nodes[e[3]] - x0);
      const double det = glm::determinant(J);
      if (std::abs(det) < 1e-18)
        continue;
      const glm::dvec3 l = glm::inverse(J) * (at - x0);
      const double l0 = 1.0 - l.x - l.y - l.z;
      constexpr double kOn = -1e-9;
      if (l.x < kOn || l.y < kOn || l.z < kOn || l0 < kOn)
        continue;
      const double L[4] = {l0, l.x, l.y, l.z};
      double N[10];
      for (int i = 0; i < 4; ++i)
        N[i] = L[i] * (2.0 * L[i] - 1.0);
      static constexpr int kEdge[6][2] = {{0, 1}, {1, 2}, {0, 2},
                                          {0, 3}, {1, 3}, {2, 3}};
      for (int k = 0; k < 6; ++k)
        N[4 + k] = 4.0 * L[kEdge[k][0]] * L[kEdge[k][1]];
      if (surface != fem::ShellSurface::Worst)
        throw std::runtime_error(
            "surface is a shell's; the point is in body '" + b.bodyName +
            "', solved as tets");
      const fem::FemResults& r = b.Case(caseIdx);
      const size_t n = mesh.nodes.size();
      StudySample out;
      out.body = b.bodyName;
      out.inside = true;
      out.element = t;
      out.node_at_mm = remote::Xyz(at);
      out.distance_mm = 0.0;
      if (r.displacement.size() == n) {
        glm::dvec3 u(0.0);
        for (int i = 0; i < 10; ++i)
          u += N[i] * r.displacement[e[i]];
        out.displacement_mm = remote::Xyz(u);
      }
      if (r.stress.size() == n) {
        fem::Stress st{};
        for (int i = 0; i < 10; ++i)
          for (int k = 0; k < 6; ++k)
            st[k] += N[i] * r.stress[e[i]][k];
        out.stress_mpa = st;
      }
      const auto scalar = [&](const std::vector<double>& f,
                              std::optional<double>& key) {
        if (f.size() != n)
          return;
        double v = 0.0;
        for (int i = 0; i < 10; ++i)
          v += N[i] * f[e[i]];
        key = v;
      };
      scalar(r.vonMises, out.von_mises_mpa);
      scalar(r.temperature, out.temperature_c);
      scalar(r.plasticStrain, out.plastic_strain);
      return out;
    }
  }
  const fem::StudyBodyResult* best = nullptr;
  int node = -1;
  double dist = std::numeric_limits<double>::infinity();
  for (const fem::StudyBodyResult& b : rt->bodies)
    for (size_t n = 0; n < b.mesh.nodes.size(); ++n) {
      const double d = glm::length(b.mesh.nodes[n] - at);
      if (d < dist) {
        dist = d;
        best = &b;
        node = static_cast<int>(n);
      }
    }
  if (!best)
    throw std::runtime_error("the result has no nodes");
  const fem::FemResults& r = best->Case(caseIdx);
  const glm::dvec3 x = best->mesh.nodes[node];
  StudySample out;
  out.body = best->bodyName;
  out.inside = false;
  out.node_at_mm = remote::Xyz(x);
  out.distance_mm = dist;
  if (static_cast<size_t>(node) < r.displacement.size())
    out.displacement_mm = remote::Xyz(r.displacement[node]);
  if (static_cast<size_t>(node) < r.stress.size())
    out.stress_mpa = r.stress[node];
  if (static_cast<size_t>(node) < r.vonMises.size())
    out.von_mises_mpa = r.vonMises[node];
  if (surface != fem::ShellSurface::Worst) {
    const size_t n = static_cast<size_t>(node);
    if (n >= r.stressTop.size() || n >= r.stressBottom.size())
      throw std::runtime_error("surface is a shell's; body '" + best->bodyName +
                               "' was solved as tets");
    fem::Stress st =
        surface == fem::ShellSurface::Top ? r.stressTop[n] : r.stressBottom[n];
    if (surface == fem::ShellSurface::Mid)
      for (int k = 0; k < 6; ++k)
        st[k] = 0.5 * (r.stressTop[n][k] + r.stressBottom[n][k]);
    out.stress_mpa = st;
    out.von_mises_mpa = fem::shell::VonMises(st);
  }
  if (static_cast<size_t>(node) < r.temperature.size())
    out.temperature_c = r.temperature[node];
  if (static_cast<size_t>(node) < r.plasticStrain.size())
    out.plastic_strain = r.plasticStrain[node];
  return out;
}

// export_study_inp (docs/simulation/README.md#calculix): the deck a static
// study would hand CalculiX, for body `body` and load case `case`, meshed
// here. Needs no ccx. Every parameter is read, and the deck written into
// memory, before the file is touched.

// A kept mesh as mesh_study and study_status answer it
// (docs/simulation/README.md#the-mesh-report): per body its counts and
// report, and `findings`, the rows the panel lists.
StudyMeshReport MeshReportOf(ui::AppState& state, const ui::MeshReport& mr,
                             uint64_t studyId) {
  StudyMeshReport out;
  for (const ui::MeshReport::Body& b : mr.bodies) {
    const fem::MeshBodyReport& r = b.report;
    SimMeshBodyReport report;
    report.worst_quality = r.worstQuality;
    for (const auto& e : r.worst)
      report.worst_elements.push_back(SimMeshWorstElement{
          e.tet, e.quality, e.shape, e.jacobian, e.size, remote::Xyz(e.at)});
    report.size_mm = SimMeshSizes{r.sizeMin, r.sizeMean, r.sizeMax};
    report.boundary_triangles = r.boundaryTris;
    report.straightened_nodes = r.straightenedNodes;
    for (const auto& w : r.thinWalls)
      report.thin_walls.push_back(
          SimMeshThinWall{ui::MeshFaceName(state, b, w.faceA),
                          ui::MeshFaceName(state, b, w.faceB), w.thicknessMm,
                          w.tets, remote::Xyz(w.at)});
    for (const auto& m : r.refinementMisses)
      report.refinement_misses.push_back(SimMeshRefinementMiss{
          ui::MeshFaceName(state, b, m.faceIndex), m.askedMm, m.gotMm, m.why});
    if (r.shapeVolumeMm3 > 0.0)
      report.volume = SimMeshVolume{r.volumeMm3, r.shapeVolumeMm3,
                                    std::abs(r.volumeMm3 - r.shapeVolumeMm3),
                                    r.volumeSlackMm3};
    if (r.estimate.tets > 0.0) {
      const auto brief = [](const fem::MeshEstimate& e) {
        return SimMeshEstimateBrief{std::llround(e.tets), std::llround(e.nodes),
                                    e.bytes};
      };
      SimMeshEstimate est;
      static_cast<SimMeshEstimateBrief&>(est) = brief(r.estimate);
      est.mean_wall_mm = r.estimate.meanWallMm;
      if (r.estimate.thinnestMm > 0.0)
        est.thinnest_wall_mm = r.estimate.thinnestMm;
      if (r.estimate.wallSizeMm > 0.0)
        est.wall_size_mm = r.estimate.wallSizeMm;
      if (r.surfaceEstimate.tets > 0.0)
        est.from_surface = brief(r.surfaceEstimate);
      if (r.availableBytes > 0)
        est.available_bytes = r.availableBytes;
      report.estimate = est;
    }
    if (r.domains > 1) {
      report.members = r.domains;
      auto& interfaces = report.interfaces.emplace();
      for (const auto& i : r.interfaces)
        interfaces.push_back(SimMeshInterface{
            i.domainA, i.domainB, i.sharedFaces, remote::Xyz(i.at)});
      report.unshared_nodes = r.unsharedNodes;
      report.loose_members = r.looseDomains;
    }
    out.bodies.push_back(SimMeshBody{b.name, b.nodes, b.elements,
                                     b.worstQuality, std::move(report)});
  }
  for (const ui::MeshFinding& f : ui::MeshFindings(state, mr)) {
    SimMeshFinding row;
    row.level = f.level == ui::MeshFinding::Level::Warning ? "warning" : "info";
    row.code = f.code;
    row.text = f.text;
    row.body = f.body;
    if (f.hasPlace) {
      row.at = remote::Xyz(f.at);
      row.radius_mm = f.radiusMm;
    }
    out.findings.push_back(std::move(row));
  }
  out.seconds = mr.seconds;
  out.stale = ui::StudyMeshStale(state, studyId);
  return out;
}

// check_study's problems: FemCheck's rows as structs, read back strictly
// against StudyFixParams so every fix method's params shape stays declared.
std::vector<StudyProblemRow>
ProblemRowsOf(const std::vector<fem::StudyProblem>& problems) {
  std::vector<StudyProblemRow> out;
  for (const fem::StudyProblem& p : problems) {
    StudyProblemRow row;
    row.code = p.code;
    row.message = p.message;
    if (p.loadId != 0)
      row.load_id = p.loadId;
    if (!p.body.empty())
      row.body = p.body;
    if (p.hasFace)
      row.face = p.face.name;
    if (!p.fixMethod.empty() || !p.fixNote.empty()) {
      StudyFixRow fix;
      if (!p.fixMethod.empty()) {
        fix.method = p.fixMethod;
        fix.params = remote::ReadBackStrict<remote::StudyFixParams>(
            p.fixParams, "check_study problem.fix.params");
      }
      if (!p.fixNote.empty())
        fix.note = p.fixNote;
      row.fix = std::move(fix);
    }
    out.push_back(std::move(row));
  }
  return out;
}

StudyInpExport ExportStudyInp(ui::AppState& state, Host& host,
                              const RpcParams& p) {
  const uint64_t id =
      StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                   p.contains("study"), p.value("study", uint64_t{0}));
  fem::Study* s = &host.Require(id);
  if (s->type != fem::AnalysisType::Static &&
      s->type != fem::AnalysisType::Buckling &&
      s->type != fem::AnalysisType::Thermal)
    throw std::runtime_error(
        std::string("a CalculiX deck is written for a static, buckling or "
                    "thermal study; this one is ") +
        fem::AnalysisTypeToString(s->type));
  if (!p.contains("path") || !p.at("path").is_string() ||
      p.at("path").get<std::string>().empty())
    throw std::runtime_error("path is required: the .inp file to write");
  const std::filesystem::path path = p.at("path").get<std::string>();
  std::error_code ec;
  const std::filesystem::path parent =
      path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
  if (!std::filesystem::is_directory(parent, ec))
    throw std::runtime_error("path: the folder " + parent.string() +
                             " does not exist");
  fem::StudyPlan plan;
  std::string err;
  const bool planned =
      fem::PlanSimStudy(ui::SimContextFor(state, *host.sim), s->id, plan, &err);
  fem::StudyJobInput input;
  if (!planned || !fem::MeshPlannedStudy(plan, input, &err))
    throw std::runtime_error(err);
  // Which body: by name, or the only one.
  size_t body = 0;
  if (p.contains("body")) {
    const std::string want = p.at("body").get<std::string>();
    std::string names;
    bool found = false;
    for (size_t i = 0; i < input.bodies.size(); ++i) {
      names += (i ? ", " : "") + input.bodies[i].bodyName;
      if (input.bodies[i].bodyName == want) {
        body = i;
        found = true;
      }
    }
    if (!found)
      throw std::runtime_error("body '" + want +
                               "' is not one this study meshes: " + names);
  } else if (input.bodies.size() > 1) {
    std::string names;
    for (size_t i = 0; i < input.bodies.size(); ++i)
      names += (i ? ", " : "") + input.bodies[i].bodyName;
    throw std::runtime_error("this study meshes " +
                             std::to_string(input.bodies.size()) +
                             " bodies, each its own deck: name one with "
                             "`body` (" +
                             names + ")");
  }
  // Which case: by name or 0-based index, or the only one.
  size_t caseIndex = 0;
  if (p.contains("case")) {
    const json& c = p.at("case");
    bool found = false;
    for (size_t k = 0; k < input.caseNames.size(); ++k)
      if ((c.is_string() && c.get<std::string>() == input.caseNames[k]) ||
          (c.is_number_unsigned() && c.get<size_t>() == k)) {
        caseIndex = k;
        found = true;
      }
    if (!found)
      throw std::runtime_error(
          "case " + c.dump() +
          (input.caseNames.empty()
               ? std::string(" names a load case, and this study has none")
               : " is not one of this study's load cases"));
  } else if (input.caseNames.size() > 1) {
    std::string names;
    for (size_t k = 0; k < input.caseNames.size(); ++k)
      names += (k ? ", " : "") + input.caseNames[k];
    throw std::runtime_error("each load case is its own deck: name one with "
                             "`case` (" +
                             names + ")");
  }
  std::ostringstream deck;
  std::string title =
      "study '" + s->name + "', body '" + input.bodies[body].bodyName + "'";
  if (!input.caseNames.empty())
    title += ", load case '" + input.caseNames[caseIndex] + "'";
  if (!fem::WriteStudyDeck(input, body, caseIndex, deck, title, &err))
    throw std::runtime_error(err);
  const std::string text = deck.str();
  std::ofstream out(path, std::ios::binary);
  out << text;
  out.close();
  if (!out)
    throw std::runtime_error("could not write " + path.string());
  StudyInpExport done;
  done.path = path.string();
  done.body = input.bodies[body].bodyName;
  done.nodes = input.bodies[body].mesh.nodes.size();
  done.elements = input.bodies[body].mesh.tets.size();
  done.bytes = text.size();
  return done;
}

// The material of the part's last feature (topo_to_body's import), as one
// undoable edit.
void SetLastFeatureMaterial(ui::AppState& state, Document& made,
                            const std::string& material) {
  Feature* imp = made.GetFeature(made.FeatureCount() - 1);
  const json before = DocumentIO::FeatureToJson(*imp);
  json after = before;
  after["material"] = material;
  state.commands->Execute(std::make_unique<ModifyFeatureCommand>(
                              made.FeatureCount() - 1, before, after),
                          made);
}

// check_topology (docs/topopt/README.md#a-static-study-of-the-optimised-shape):
// the topology result's shape and its solid design domain, each a static
// study with the topology study's supports, loads and cases, run now and
// compared case by case.
TopoCheckAnswer CheckTopology(ui::AppState& state, Host& host,
                              const RpcParams& p) {
  ui::ReapBackgroundJobs(state);
  if (host.IsAssembly() || host.part == nullptr)
    throw std::runtime_error("check_topology reads a part's topology study");
  const uint64_t id = p.at("study").get<uint64_t>();
  const fem::Study topo = host.Require(id); // a copy: studies are added below
  if (topo.type != fem::AnalysisType::Topology)
    throw std::runtime_error("check_topology: study " + std::to_string(id) +
                             " is not a topology study");
  const fem::StudyRuntime* trt = host.Results(id);
  if (trt == nullptr)
    throw std::runtime_error("check_topology: '" + topo.name +
                             "' has not been run");
  if (host.Stale(id))
    throw std::runtime_error(
        "check_topology: '" + topo.name +
        "' is stale -- the part changed after it ran; run it again first");
  const double threshold = p.value("threshold", 0.0);
  if (threshold < 0.0 || threshold >= 1.0)
    throw std::runtime_error(
        "threshold must be in [0, 1) (0 = the volume-matched level)");

  // The two studies, found by what they are (a static study of this result,
  // whole or not) so a second check refreshes them rather than adding more,
  // solved as a job unless both hold results for their inputs.
  uint64_t shapeId = 0, solidId = 0;
  std::string err;
  ui::JobStart start;
  start.recompute = p.value("recompute", false);
  start.owner = p.value("outlive_client", false) ? 0 : state.rpcConnection;
  if (!ui::StartSimTopologyCheck(state, host.simSlot, id, threshold, &shapeId,
                                 &solidId, &err, &start))
    throw std::runtime_error("check_topology: " + err);
  TopoCheckAnswer out;
  out.shape_study = shapeId;
  out.solid_study = solidId;
  if (!start.reused) {
    out.started = true;
    out.running = true;
    out.job = start.jobId;
    out.kind = "check";
    out.outlives_client = start.owner == 0;
    return out;
  }
  const fem::StudyRuntime* shape = host.Results(shapeId);
  const fem::StudyRuntime* solid = host.Results(solidId);
  const fem::Study* shapeStudy = host.Find(shapeId);

  // Mass from the material's density and the solved solid's volume.
  const std::string material =
      trt->bodies.empty()
          ? std::string{}
          : host.BodyMaterial(*shapeStudy, trt->bodies.front().bodyIndex);
  const auto mp = fem::StudyMaterialRow(*shapeStudy, material);
  const double yield = mp.yieldMPa;
  const auto side = [&](const fem::StudyRuntime& rt, int k, uint64_t sid) {
    const fem::FemResults& r = rt.bodies.front().Case(k);
    TopoCheckSide j;
    j.study = sid;
    j.max_displacement_mm = r.maxDisplacement;
    j.max_displacement_at = remote::Xyz(r.maxDispAt);
    j.max_von_mises_mpa = r.maxVonMises;
    j.max_von_mises_at = remote::Xyz(r.maxVmAt);
    j.volume_mm3 = rt.shapeVolume;
    if (const double fos = FactorOfSafety(r, yield); fos > 0)
      j.factor_of_safety = fos;
    if (mp.density > 0)
      j.mass_g = rt.shapeVolume * 1e-9 * mp.density * 1000.0;
    return j;
  };
  std::vector<TopoCheckCase> cases;
  const size_t n = std::max<size_t>(1, shape->caseNames.size());
  for (size_t k = 0; k < n; ++k) {
    TopoCheckCase c;
    c.shape = side(*shape, static_cast<int>(k), shapeId);
    c.solid = side(*solid, static_cast<int>(k), solidId);
    const double da = c.shape.max_displacement_mm;
    const double db = c.solid.max_displacement_mm;
    c.name = shape->caseNames.empty() ? std::string{} : shape->caseNames[k];
    c.displacement_ratio = db > 0 ? da / db : 0.0;
    cases.push_back(std::move(c));
  }
  out.reused = true;
  out.topology = id;
  out.threshold = shape->shapeThreshold;
  out.threshold_lowered_from = shape->shapeThresholdLoweredFrom;
  out.dropped_tets = shape->shapeIslandTets;
  out.islands = TopoIslandsRow{trt->islands.components, trt->islands.keepFaces,
                               trt->islands.loadPathBroken, trt->islands.tets,
                               trt->islands.volume};
  out.cases = std::move(cases);
  return out;
}

} // namespace

// set_sim_geometry's edit, read and checked: the simulation's geometry
// step with the call's suppressions, symmetry and shells, refused (naming
// why) before anything changes.
fem::SimGeometry SimGeometryEditOf(ui::AppState& state, Host& host,
                                   const RpcParams& p) {
  fem::SimGeometry g = host.sim->Geometry();
  const bool assembly = host.IsAssembly();
  // The part the features are in: the subject, or on an assembly's
  // simulation the part `part` names.
  uint64_t document = 0;
  const Document* part = host.part;
  if (p.contains("part")) {
    if (!assembly)
      throw std::runtime_error("`part` names whose features an assembly's "
                               "simulation suppresses; this one's subject "
                               "is the part");
    const ui::PartSlot& slot = SubjectSlotOf(state, p.at("part"));
    if (slot.kind != ui::DocKind::Part)
      throw std::runtime_error("part: '" + slot.name +
                               "' is an assembly; "
                               "a feature is a part's");
    document = slot.id;
    part = ui::PartDocById(state, slot.id);
  } else if (assembly && (p.contains("suppress") || p.contains("unsuppress"))) {
    throw std::runtime_error("on an assembly's simulation, `part` says "
                             "whose features to suppress (its tab name or "
                             "id)");
  }
  const auto featureOf = [&](const json& v) -> const Feature& {
    if (part == nullptr)
      throw std::runtime_error("the part is gone");
    const Feature* f = nullptr;
    if (v.is_number_unsigned() || v.is_number_integer())
      f = part->FindFeatureById(v.get<uint64_t>());
    else if (v.is_string())
      for (const auto& feat : part->GetFeatures())
        if (feat->GetName() == v.get<std::string>())
          f = feat.get();
    if (f == nullptr) {
      std::string known;
      for (const auto& feat : part->GetFeatures())
        known += (known.empty() ? "" : ", ") + feat->GetName() + " (" +
                 std::to_string(feat->GetId()) + ")";
      throw std::runtime_error("the part has no feature " + v.dump() +
                               "; it has: " + known);
    }
    return *f;
  };
  const auto idsOf = [&](const char* key) {
    std::vector<uint64_t> ids;
    if (!p.contains(key))
      return ids;
    const json& v = p.at(key);
    if (v.is_array()) {
      for (const json& e : v)
        ids.push_back(featureOf(e).GetId());
    } else {
      ids.push_back(featureOf(v).GetId());
    }
    return ids;
  };
  for (const uint64_t id : idsOf("suppress"))
    if (!g.IsSuppressed(document, id))
      g.suppressed.push_back({document, id});
  for (const uint64_t id : idsOf("unsuppress")) {
    if (!g.IsSuppressed(document, id))
      throw std::runtime_error(
          "'" + featureOf(json(id)).GetName() +
          "' is not suppressed for the analysis; nothing to put back");
    std::erase(g.suppressed, fem::SuppressedFeature{document, id});
  }
  if (p.contains("symmetry")) {
    const json& v = p.at("symmetry");
    if (v.is_null()) {
      g.symmetry = {};
    } else {
      if (assembly)
        throw std::runtime_error("a symmetry cut is a part simulation's: "
                                 "an assembly's simulation is solved whole");
      if (!v.is_object() || v.contains("datum") == v.contains("face"))
        throw std::runtime_error("symmetry is {datum: a datum plane's id or "
                                 "name} or {face: a flat face}, or null; "
                                 "got " +
                                 v.dump());
      for (const auto& [k, x] : v.items())
        if (k != "datum" && k != "face")
          throw std::runtime_error("symmetry: unknown key '" + k +
                                   "' (accepted: datum, face)");
      fem::SymmetryPlane plane;
      plane.flip = g.symmetry.flip;
      if (v.contains("datum")) {
        plane.datum = featureOf(v.at("datum")).GetId();
      } else {
        const json& fv = v.at("face");
        if (fv.is_string())
          plane.face = ElementRef{0, fv.get<std::string>()};
        else if (fv.is_object() && fv.contains("element") &&
                 fv.at("element").is_string())
          plane.face = ElementRef{fv.value("feature_id", uint64_t{0}),
                                  fv.at("element").get<std::string>()};
        else
          throw std::runtime_error("symmetry: a face is {feature_id, "
                                   "element}, or just the element name");
        fem::ResolvedFace rf;
        std::string why;
        if (part == nullptr ||
            !fem::ResolveFace(*part, plane.face, "symmetry plane", rf, &why))
          throw std::runtime_error("symmetry: " + why);
        plane.face.featureId = part->GetBodies()[rf.bodyIndex].createdBy;
      }
      g.symmetry = plane;
    }
  }
  if (p.contains("flip")) {
    if (!p.at("flip").is_boolean())
      throw std::runtime_error("flip is true or false; got " +
                               p.at("flip").dump());
    if (!g.symmetry.On())
      throw std::runtime_error("flip keeps the other side of the symmetry "
                               "plane, and there is none: set `symmetry`");
    g.symmetry.flip = p.at("flip").get<bool>();
  }
  if (p.contains("shells")) {
    const json& v = p.at("shells");
    if (assembly)
      throw std::runtime_error("a shell model is a part simulation's: an "
                               "assembly's simulation meshes its parts as "
                               "solids");
    if (!v.is_null() && !v.is_array())
      throw std::runtime_error("shells is a list of {faces?, body?, "
                               "thickness_mm?}, or null; got " +
                               v.dump());
    g.shells.clear();
    if (v.is_array())
      for (size_t i = 0; i < v.size(); ++i) {
        const json& e = v[i];
        const std::string at = "shells[" + std::to_string(i) + "]";
        if (!e.is_object())
          throw std::runtime_error(at +
                                   " is {faces?, body?, "
                                   "thickness_mm?}; got " +
                                   e.dump());
        for (const auto& [k, x] : e.items())
          if (k != "faces" && k != "body" && k != "thickness_mm" &&
              k != "thickness_mm_expr" && k != "smooth" && k != "layup" &&
              k != "tie" && k != "fill")
            throw std::runtime_error(at + ": unknown key '" + k +
                                     "' (accepted: faces, body, "
                                     "thickness_mm, thickness_mm_expr, "
                                     "smooth, layup, tie, fill)");
        if (e.contains("smooth") && !e.at("smooth").is_boolean())
          throw std::runtime_error(at + ": smooth is true or false");
        if (e.contains("fill") && !e.at("fill").is_boolean())
          throw std::runtime_error(at + ": fill is true or false");
        fem::ShellRegion r;
        if (e.contains("body")) {
          if (!e.at("body").is_string())
            throw std::runtime_error(at + ": body is a body's name");
          r.body = e.at("body").get<std::string>();
        }
        if (e.contains("faces")) {
          const json& fl = e.at("faces");
          if (!fl.is_array() || fl.empty())
            throw std::runtime_error(at + ": faces is a list of faces");
          for (const json& fv : fl) {
            ElementRef ref;
            if (fv.is_string())
              ref = ElementRef{0, fv.get<std::string>()};
            else if (fv.is_object() && fv.contains("element") &&
                     fv.at("element").is_string())
              ref = ElementRef{fv.value("feature_id", uint64_t{0}),
                               fv.at("element").get<std::string>()};
            else
              throw std::runtime_error(at +
                                       ": a face is its element name "
                                       "or {feature_id, element}; "
                                       "got " +
                                       fv.dump());
            fem::ResolvedFace rf;
            std::string why;
            if (part == nullptr ||
                !fem::ResolveFace(*part, ref, at + "'s face", rf, &why))
              throw std::runtime_error(why);
            ref.featureId = part->GetBodies()[rf.bodyIndex].createdBy;
            r.faces.push_back(ref);
          }
        }
        if (r.faces.empty() && r.body.empty())
          throw std::runtime_error(at + ": name its faces, or the body "
                                        "whose sheet it is");
        r.smooth = e.value("smooth", false);
        ExprValue t;
        bool given = false;
        if (e.contains("thickness_mm") || e.contains("thickness_mm_expr")) {
          json both = json::object();
          for (const char* k : {"thickness_mm", "thickness_mm_expr"})
            if (e.contains(k))
              both[k] = e.at(k);
          given = ReadExprParam(both, "thickness_mm", t);
          std::string why;
          if (given && t.Bound() &&
              !EvaluateSlot(ExprSlot(t, ExprQuantity::Other, "thickness_mm"),
                            part != nullptr ? part->Symbols()
                                            : state.projectSymbols,
                            &why))
            throw std::runtime_error(at + ": thickness_mm_expr '" + t.expr +
                                     "': " + why);
        }
        if (given) {
          if (!std::isfinite(t.value) || t.value <= 0.0)
            throw std::runtime_error(at +
                                     ": thickness_mm is a wall in "
                                     "millimetres above 0 (leave it "
                                     "out to measure it); got " +
                                     std::to_string(t.value));
          r.thickness = t;
        }
        // A laminate (docs/simulation/README.md#laminates) and the solid
        // bodies bonded to the shell (#a-shell-tied-to-a-solid).
        if (e.contains("layup")) {
          if (given)
            throw std::runtime_error(
                at + ": a layup's wall is its plies'; state thickness_mm "
                     "or a layup, not both");
          r.layup = DocumentIO::LayupFromJson(e.at("layup"), at + ".layup");
        }
        if (e.contains("tie")) {
          const json& tl = e.at("tie");
          if (!tl.is_array() || tl.empty())
            throw std::runtime_error(at +
                                     ": tie is a list of the solid "
                                     "bodies' names; got " +
                                     tl.dump());
          for (const json& b : tl) {
            if (!b.is_string())
              throw std::runtime_error(at +
                                       ": tie is a list of the solid "
                                       "bodies' names; got " +
                                       b.dump());
            r.tie.push_back(b.get<std::string>());
          }
        }
        r.fill = e.value("fill", false);
        g.shells.push_back(std::move(r));
      }
  }
  const fem::SimContext ctx = ui::SimContextFor(state, *host.sim);
  const std::string why =
      fem::SimGeometryRefusal(ctx, g, [&](uint64_t id) -> const Document* {
        return id == 0 ? ctx.part : ui::PartDocById(state, id);
      });
  if (!why.empty())
    throw std::runtime_error(why);
  return g;
}

StudyResultAnswer
BuildStudyResultOf(ui::AppState& state, Host& host, uint64_t id, bool isRun,
                   bool reused, const std::optional<glm::dvec3>& layerNormal,
                   const RpcParams* probes) {
  const fem::Study& s = host.Require(id);
  const fem::StudyRuntime* rt = host.Results(id);
  if (!rt)
    throw std::runtime_error("study has not been run");

  // What every answer below carries: the inputs it is for, and on a run
  // whether it was computed or reused.
  const auto stamp = [&](StudyResultAnswer out) {
    if (rt->inputHash != 0)
      out.input_hash = inputhash::Hex(rt->inputHash);
    // What the procedure rests on (docs/simulation/reference-cases.md).
    if (out.receipt) {
      const bool hasShell =
          std::any_of(rt->bodies.begin(), rt->bodies.end(),
                      [](const fem::StudyBodyResult& b) { return b.shell.on; });
      if (const fem::ReferenceProcedure* rp =
              fem::ReferenceProcedureOf(s, hasShell))
        out.receipt->verified_by = ReceiptVerifiedBy{
            std::string(rp->procedure), std::string(rp->cases),
            "docs/simulation/reference-cases.md"};
    }
    if (isRun) {
      out.reused = reused;
      if (reused)
        out.started = false;
    }
    // A thin wall one tet10 through and long against its wall and its
    // curvature reads stiff (docs/simulation/README.md
    // #coarse-tet10-on-a-thin-wall): every answer says so, in the run's
    // own response as in study_results.
    std::vector<SimCoarseWall> coarse;
    for (const fem::StudyBodyResult& b : rt->bodies)
      for (const fem::StudyBodyResult::CoarseWall& c : b.coarseWalls) {
        const double trusted =
            c.radiusMm > 0.0 ? std::sqrt(c.radiusMm * c.wallMm) : 0.0;
        const std::string* name =
            host.part != nullptr && b.bodyIndex >= 0 &&
                    b.bodyIndex < int(host.part->GetBodies().size())
                ? host.part->GetBodies()[b.bodyIndex].elementMap.NameOf(c.face)
                : nullptr;
        SimCoarseWall cj{};
        cj.body = b.bodyName;
        cj.face = c.face;
        cj.wall_mm = c.wallMm;
        cj.element_mm = c.elementMm;
        cj.radius_mm = c.radiusMm;
        cj.measure = c.measure;
        cj.trusted_element_mm = trusted;
        cj.at_mm = Xyz(c.at);
        if (name != nullptr)
          cj.element = *name;
        coarse.push_back(std::move(cj));
        char buf[900];
        std::snprintf(
            buf, sizeof buf,
            "body '%s': face %d's %.3g mm wall is one tet10 through, its "
            "elements %.3g mm long on a %.3g mm radius (h^2/(R t) = %.2g, "
            "trusted under %.2g): a curved quadratic tet that long against "
            "its wall locks, and reads the wall too stiff -- measured on a "
            "1.2 mm tube, half as soft as it is at 10 mm elements. Refine "
            "the face to %.2g mm (add_refinement), or model the wall as a "
            "shell (set_sim_geometry {shells: [{body: '%s'}]})",
            b.bodyName.c_str(), c.face, c.wallMm, c.elementMm, c.radiusMm,
            c.measure, fem::kCoarseWallMeasure, trusted, b.bodyName.c_str());
        if (!out.warnings)
          out.warnings.emplace();
        out.warnings->push_back(buf);
      }
    if (!coarse.empty())
      out.coarse_walls = std::move(coarse);
    return out;
  };

  // Topology studies report the optimization summary (the density field is
  // read via set_result_display / export, not echoed here).
  if (s.type == fem::AnalysisType::Topology) {
    std::size_t nodes = 0, elements = 0;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      nodes += b.mesh.stats.nodeCount;
      elements += b.mesh.stats.tetCount;
    }
    StudyResultAnswer out{};
    out.type = "topology";
    out.nodes = nodes;
    out.elements = elements;
    out.iterations = rt->iterations;
    out.converged = rt->converged;
    out.cancelled = rt->cancelled;
    out.volume_fraction = rt->volumeFractionAchieved;
    out.compliance =
        rt->complianceHistory.empty() ? 0.0 : rt->complianceHistory.back();
    out.solver = rt->solver;
    out.solve_seconds = rt->solveSeconds;
    out.stale = host.Stale(id);
    // Each case's own compliance; `compliance` is their weighted sum.
    if (!rt->caseNames.empty()) {
      std::vector<TopoStudyCase> cases;
      for (size_t k = 0; k < rt->caseNames.size(); ++k)
        cases.push_back(TopoStudyCase{
            rt->caseNames[k],
            k < rt->caseWeights.size() ? rt->caseWeights[k] : 1.0,
            k < rt->caseCompliance.size() ? rt->caseCompliance[k] : 0.0});
      out.cases.emplace().emplace<std::vector<TopoStudyCase>>(std::move(cases));
    }
    std::vector<TopoStudyKeepOut> kos;
    for (const fem::KeepOutReport& k : rt->keepOuts)
      kos.push_back(TopoStudyKeepOut{k.what, k.tets, k.volume});
    out.keep_outs = std::move(kos);
    // What the connectivity filter removed, and the keep faces it held:
    // a keep face nothing connects is named, not silently printed as a
    // floating ring.
    out.islands =
        TopoStudyIslands{rt->islands.threshold, rt->islands.components,
                         rt->islands.tets,      rt->islands.volume,
                         rt->islands.keepFaces, rt->islands.loadPathBroken};
    return stamp(std::move(out));
  }

  // A beam study's answer (docs/simulation/README.md#beam-studies).
  if (s.IsBeam()) {
    if (!rt->beam)
      throw std::runtime_error("study has not been run");
    BeamStudyResult br = remote::BeamResultsOf(s, *rt, host.Stale(id), probes);
    StudyResultAnswer out{};
    out.type = std::move(br.type);
    out.model = std::move(br.model);
    out.solver = std::move(br.solver);
    out.solve_seconds = br.solve_seconds;
    out.stale = br.stale;
    out.nodes = br.nodes;
    out.elements = br.elements;
    out.dof = br.dof;
    out.max_von_mises = br.max_von_mises;
    out.max_vm_body = std::move(br.max_vm_body);
    out.max_vm_at = br.max_vm_at;
    out.max_displacement = br.max_displacement;
    out.max_disp_at = br.max_disp_at;
    if (br.in_house_agreement)
      out.in_house_agreement.emplace().emplace<BeamInHouseAgreement>(
          *br.in_house_agreement);
    out.frame = std::move(br.frame);
    out.cases.emplace().emplace<std::vector<BeamCaseResult>>(
        std::move(br.cases));
    out.members_asked = std::move(br.members_asked);
    out.not_checked = std::move(br.not_checked);
    out.receipt = std::move(br.receipt);
    return stamp(std::move(out));
  }

  // An assembly study's answer carries its role table (S1): the reader
  // must know which bound each neighbour holds — absent is a lower bound
  // on stiffness, rigid an upper one.
  std::vector<SimStudyParticipant> roles;
  for (const fem::Participant& pt : host.sim->Roles()) {
    SimStudyParticipant row{};
    row.occurrence = pt.occurrenceId;
    row.name = host.OccurrenceName(pt.occurrenceId);
    row.role = fem::ParticipantRoleToString(pt.role);
    roles.push_back(std::move(row));
  }

  // Modal studies report per-body natural frequencies instead of stress.
  if (s.type == fem::AnalysisType::Modal) {
    std::size_t nodes = 0, elements = 0;
    std::vector<ModalBodyResult> bodies;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      nodes += b.mesh.stats.nodeCount;
      elements += b.mesh.stats.tetCount;
      ModalBodyResult bj{};
      bj.body = b.bodyName;
      for (const auto& mode : b.results.modes)
        bj.frequencies_hz.push_back(mode.frequencyHz);
      glm::dvec3 sum(0.0);
      int rigid = 0;
      const double massKg = b.results.modalMassKg;
      for (const auto& mode : b.results.modes) {
        const glm::dvec3& me = mode.effectiveMassKg;
        sum += me;
        rigid += mode.rigid ? 1 : 0;
        ModalModeRow mj{};
        mj.frequency_hz = mode.frequencyHz;
        mj.rigid = mode.rigid;
        mj.effective_mass_kg = Xyz(me);
        if (massKg > 0)
          mj.mass_fraction = std::array<double, 3>{me.x / massKg, me.y / massKg,
                                                   me.z / massKg};
        bj.modes.push_back(std::move(mj));
      }
      if (b.results.modalMassKg > 0) {
        const double m = b.results.modalMassKg;
        bj.mass_kg = m;
        bj.effective_mass_fraction =
            std::array<double, 3>{sum.x / m, sum.y / m, sum.z / m};
      }
      if (s.freeFree)
        bj.rigid_modes = rigid;
      if (b.shell.on) {
        elements += static_cast<std::size_t>(b.shell.elements);
        bj.shell = remote::ShellBodyOf(host.part, b, -1);
      }
      bodies.push_back(std::move(bj));
    }
    StudyResultAnswer out{};
    out.type = "modal";
    out.nodes = nodes;
    out.elements = elements;
    out.bodies.emplace().emplace<std::vector<ModalBodyResult>>(
        std::move(bodies));
    out.free = s.freeFree;
    out.stale = host.Stale(id);
    // ccx's when a shell model's modes ran there
    // (docs/simulation/README.md#a-shell-study-on-calculix).
    if (rt->solver.rfind("calculix", 0) == 0)
      out.solver = rt->solver;
    if (!roles.empty())
      out.participants = std::move(roles);
    return stamp(std::move(out));
  }

  // Thermal studies (docs/simulation/README.md#thermal): each body's
  // temperature range, its flux peak, the heat through each load and the
  // balance, and its margin to its material's service temperature.
  if (s.type == fem::AnalysisType::Thermal) {
    std::size_t nodes = 0, elements = 0;
    std::vector<ThermalBodyResult> bodies;
    bool first = true, haveMargin = false, bulk = false;
    SimBodyPeak maxT{}, minT{}, maxFlux{};
    ThermalMarginSummary margin{};
    double maxV = 0, minV = 0, fluxV = 0, marginV = 0;
    std::vector<std::string> warnings;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      nodes += b.mesh.stats.nodeCount;
      elements += b.mesh.stats.tetCount;
      const fem::StudyBodyResult::Thermal& t = b.thermal;
      ThermalBodyResult bj{};
      bj.body = b.bodyName;
      bj.max_temperature_c = SimPointPeak{t.maxC, Xyz(t.maxAt)};
      bj.min_temperature_c = SimPointPeak{t.minC, Xyz(t.minAt)};
      bj.max_heat_flux_w_m2 = SimPointPeak{t.maxFluxWm2, Xyz(t.maxFluxAt)};
      for (const fem::HeatFlow& f : t.flows)
        bj.flows.push_back(
            ThermalHeatFlowRow{f.id, fem::LoadTypeToString(f.type), f.watts});
      bj.balance = ThermalBalance{t.inW, t.outW, t.imbalanceW};
      if (t.hasService) {
        bj.temperature_margin_k = t.marginK;
        bj.service_max_c = t.serviceMaxC;
        bj.service_basis = t.serviceBasis;
        if (t.marginK < 0)
          warnings.push_back("body '" + b.bodyName +
                             "' runs past its material's service "
                             "temperature (" +
                             t.serviceBasis + "): it softens there");
        if (!haveMargin || t.marginK < marginV) {
          haveMargin = true;
          marginV = t.marginK;
          margin = ThermalMarginSummary{t.marginK, b.bodyName, t.serviceMaxC,
                                        t.serviceBasis};
        }
      }
      if (t.bulkConductivity) {
        bj.bulk_conductivity = true;
        bulk = true;
      }
      if (first || t.maxC > maxV) {
        maxV = t.maxC;
        maxT = SimBodyPeak{t.maxC, Xyz(t.maxAt), b.bodyName};
      }
      if (first || t.minC < minV) {
        minV = t.minC;
        minT = SimBodyPeak{t.minC, Xyz(t.minAt), b.bodyName};
      }
      if (first || t.maxFluxWm2 > fluxV) {
        fluxV = t.maxFluxWm2;
        maxFlux = SimBodyPeak{t.maxFluxWm2, Xyz(t.maxFluxAt), b.bodyName};
      }
      first = false;
      bodies.push_back(std::move(bj));
    }
    if (bulk)
      warnings.push_back(
          "a printed material's conductivity is its bulk resin's, and a "
          "printed part conducts less (air between its roads and layers): "
          "its hot spots run hotter than predicted and its gradients "
          "steeper");
    StudyResultAnswer out{};
    out.type = "thermal";
    out.nodes = nodes;
    out.elements = elements;
    out.bodies.emplace().emplace<std::vector<ThermalBodyResult>>(
        std::move(bodies));
    // With no body solved there is no peak: null, not a zero at the origin.
    out.max_temperature_c.emplace();
    out.min_temperature_c.emplace();
    out.max_heat_flux_w_m2.emplace();
    if (!first) {
      *out.max_temperature_c = maxT;
      *out.min_temperature_c = minT;
      *out.max_heat_flux_w_m2 = maxFlux;
    }
    out.stale = host.Stale(id);
    out.convergence = ConvergenceOf(rt->convergence);
    if (haveMargin)
      out.temperature_margin_k = margin;
    if (!rt->solver.empty())
      out.solver = rt->solver;
    const bool onCalculix = rt->solver.rfind("calculix", 0) == 0;
    if (onCalculix && rt->residual > 0)
      out.calculix =
          CalculixResidual{rt->residual, rt->residualFloor, rt->energyResidual};
    out.notes = std::vector<std::string>{
        "steady conduction with each material's room-temperature "
        "conductivity; heat flux peaks at a re-entrant edge, which "
        "refining never settles, so it is reported and not chased"};
    if (!warnings.empty())
      out.warnings = warnings;
    receipt::Receipt r;
    const receipt::Oracle solver =
        onCalculix ? receipt::Oracle{"calculix/heat",
                                     rt->solver.substr(
                                         std::string("calculix ").size())}
                   : receipt::Oracle{"in_house/heat",
                                     rt->solver.empty() ? "cpu" : rt->solver};
    if (host.Stale(id)) {
      r.Unverifiable("the results describe the current geometry", solver,
                     "the part changed after this study was solved — these "
                     "numbers are the previous geometry's. Re-run the study "
                     "before believing them");
    } else if (!haveMargin) {
      r.Unverifiable("peak temperature below the material's service "
                     "temperature",
                     solver,
                     "no body's material has a service temperature in the "
                     "library (the printed plastics carry their heat "
                     "deflection temperature)");
    } else {
      receipt::Claim c(
          "peak temperature below the material's service temperature", solver,
          marginV >= 0.0 ? receipt::Verdict::Pass : receipt::Verdict::Fail);
      c.basis = receipt::Basis::Predicted;
      c.value = marginV;
      c.unit = "K";
      c.note = "steady conduction on " + std::to_string(elements) +
               " elements; the margin is against " + margin.basis;
      const std::string unsettled = NotConvergedWhy(rt->convergence);
      if (!unsettled.empty())
        c.note += ". Its peak is NOT converged (" + unsettled + ")";
      for (const std::string& w : warnings)
        c.note += ". " + w;
      r.Add(std::move(c));
    }
    out.receipt = ReceiptOf(r);
    return stamp(std::move(out));
  }

  // Buckling studies (docs/simulation/README.md#buckling): each body's
  // factors, the corrections that make the governing one, and the flags.
  if (s.type == fem::AnalysisType::Buckling) {
    std::size_t nodes = 0, elements = 0;
    std::vector<BucklingBodyResult> bodies;
    bool any = false, anyBuckles = false;
    double governing = 0.0, buckling = 0.0;
    std::string governingBody, bucklingBody, whyNone;
    std::vector<std::string> warnings;
    bool anyPin = false;
    for (const fem::Load& l : s.loads)
      anyPin = anyPin || l.type == fem::LoadType::Pin;
    const auto orNull = [](double v) {
      return v > 0 ? remote::Nullable<double>(v) : remote::Nullable<double>{};
    };
    for (const fem::StudyBodyResult& b : rt->bodies) {
      nodes += b.mesh.stats.nodeCount;
      elements += b.mesh.stats.tetCount;
      const fem::StudyBodyResult::Buckling& k = b.buckling;
      const auto mp =
          fem::StudyMaterialRow(s, host.BodyMaterial(s, b.bodyIndex));
      std::vector<double> factors;
      for (const auto& mode : b.results.modes)
        factors.push_back(mode.factor);
      // The stress across the layers, when the build direction is given;
      // the largest principal stress bounds it otherwise.
      double interlayer = k.interlayerFactor;
      std::string interlayerFrom = "max_principal";
      if (layerNormal && mp.interlayerMPa > 0 && !b.results.stress.empty()) {
        const fem::FieldPeak lk = fem::PeakOf(
            b.mesh, fem::AcrossLayersField(b.results, *layerNormal));
        interlayer =
            lk.node >= 0 && lk.value > 0 ? mp.interlayerMPa / lk.value : 0.0;
        interlayerFrom = "across_layers";
      }
      double plastic = k.yieldFactor;
      if (interlayer > 0 && (plastic == 0 || interlayer < plastic))
        plastic = interlayer;
      const double elastic = k.buckles ? k.knockdown * k.factor : 0.0;
      const double gov = elastic > 0 && plastic > 0
                             ? 1.0 / (1.0 / elastic + 1.0 / plastic)
                             : (elastic > 0 ? elastic : plastic);
      BucklingBodyResult bj{};
      bj.body = b.bodyName;
      bj.buckling_factors = std::move(factors);
      if (k.buckles)
        bj.buckling_factor = k.factor;
      bj.knockdown.value = k.knockdown;
      bj.knockdown.class_ = k.shapeClass;
      if (k.face >= 0)
        bj.knockdown.face = k.face;
      if (k.radiusMm > 0)
        bj.knockdown.radius_mm = k.radiusMm;
      if (k.wallMm > 0)
        bj.knockdown.wall_mm = k.wallMm;
      bj.yield_factor = orNull(k.yieldFactor);
      bj.interlayer_factor = orNull(interlayer);
      bj.governing_factor = orNull(gov);
      bj.base_state =
          BucklingBaseState{b.results.maxVonMises, b.results.maxDisplacement};
      if (interlayer > 0)
        bj.interlayer_from = interlayerFrom;
      if (!k.buckles)
        bj.why_none = k.none;
      if (k.atLoadEdge) {
        bj.mode_at_load_edge =
            BucklingModeAtEdge{k.edgeLoad, k.edgeType, k.edgeFace};
        warnings.push_back(
            "body '" + b.bodyName +
            "': the first mode is local where a load enters (face " +
            std::to_string(k.edgeFace) +
            "): crippling at the load's edge, not the member buckling");
      }
      if (k.wallLayers > 0)
        bj.wall_layers = k.wallLayers;
      if (k.wallLayers == 1) {
        char wall[32];
        std::snprintf(wall, sizeof(wall), "%.3g", k.wallMm);
        bj.through_thickness =
            "the first mode bends a wall with one element through it";
        warnings.push_back(
            "body '" + b.bodyName + "': the first mode bends a " + wall +
            " mm wall (face " + std::to_string(k.face) +
            ") with one element through it, which reads a little stiff "
            "(within 1.3 % of two on a 1 mm plate); add_refinement on that "
            "face at half the wall confirms it");
      }
      if (!k.buckles && whyNone.empty())
        whyNone = k.none;
      if (k.buckles && (!anyBuckles || k.factor < buckling)) {
        buckling = k.factor;
        bucklingBody = b.bodyName;
        anyBuckles = true;
      }
      if (gov > 0 && (!any || gov < governing)) {
        governing = gov;
        governingBody = b.bodyName;
        any = true;
      }
      bodies.push_back(std::move(bj));
    }
    StudyResultAnswer out{};
    out.type = "buckling";
    out.nodes = nodes;
    out.elements = elements;
    out.bodies.emplace().emplace<std::vector<BucklingBodyResult>>(
        std::move(bodies));
    out.buckling_factor = orNull(anyBuckles ? buckling : 0.0);
    out.governing_factor = orNull(any ? governing : 0.0);
    out.stale = host.Stale(id);
    out.convergence = ConvergenceOf(rt->convergence);
    if (!anyBuckles)
      out.why_none = whyNone;
    // What a factor of safety reads on a buckling study: the governing
    // factor, buckling and yield together.
    if (any)
      out.factor_of_safety = governing;
    if (!rt->solver.empty())
      out.solver = rt->solver;
    const bool onCalculix = rt->solver.rfind("calculix", 0) == 0;
    if (onCalculix && rt->residual > 0)
      out.calculix =
          CalculixResidual{rt->residual, rt->residualFloor, rt->energyResidual};
    std::vector<std::string> notes;
    notes.push_back("every load scales together by the factor" +
                    std::string(glm::length(s.gravity) > 0
                                    ? ", gravity with the rest"
                                    : ""));
    if (anyPin)
      notes.push_back("each pin is held where the base state presses on "
                      "it, at every factor: a linear factor scales the "
                      "load without turning it");
    out.notes = std::move(notes);
    if (!warnings.empty())
      out.warnings = warnings;
    if (!roles.empty())
      out.participants = std::move(roles);
    receipt::Receipt r;
    const receipt::Oracle solver =
        onCalculix ? receipt::Oracle{"calculix/buckle",
                                     rt->solver.substr(
                                         std::string("calculix ").size())}
                   : receipt::Oracle{"in_house/buckle",
                                     rt->solver.empty() ? "cpu" : rt->solver};
    if (host.Stale(id)) {
      r.Unverifiable("the results describe the current geometry", solver,
                     "the part changed after this study was solved — these "
                     "numbers are the previous geometry's. Re-run the study "
                     "before believing them");
    } else if (!any) {
      r.Unverifiable("governing buckling factor", solver,
                     whyNone.empty()
                         ? std::string("no factor was found")
                         : whyNone + ", and no material has a yield "
                                     "strength to bound it");
    } else {
      receipt::Claim c("governing buckling factor >= 1", solver,
                       governing >= 1.0 ? receipt::Verdict::Pass
                                        : receipt::Verdict::Fail);
      c.basis = receipt::Basis::Predicted;
      c.value = governing;
      c.unit = "x";
      c.note = "linear buckling on " + std::to_string(elements) +
               " elements: an upper bound, which the imperfection "
               "knockdown and the yield interaction (Rankine-Gordon) "
               "correct for. Snap-through -- an arch or a curved wall "
               "loaded across its curve -- needs a nonlinear run, which "
               "linear buckling does not see: a static study with "
               "nonlinear {large_deformation: true, snap_through: true} "
               "reports its peak load factor";
      if (onCalculix)
        c.note += ". Solved by CalculiX " + solver.version +
                  " on this study's own mesh and loads: a second, "
                  "independent answer, not a stronger one";
      const std::string unsettled = NotConvergedWhy(rt->convergence);
      if (!unsettled.empty())
        c.note +=
            ". Its base state's peak is NOT converged (" + unsettled + ")";
      for (const std::string& w : warnings)
        c.note += ". " + w;
      r.Add(std::move(c));
    }
    out.receipt = ReceiptOf(r);
    return stamp(std::move(out));
  }

  // Aggregate mesh size and a factor of safety (min over bodies with yield
  // data) from the governing von Mises.
  std::size_t nodes = 0, elements = 0;
  double minFoS = 0.0;
  bool haveFoS = false;
  std::optional<StaticFactorAt> minFoSAt;
  std::optional<SimLaminateGoverning> lamGoverning;
  fem::FieldPeak principal, across, strain, acrossStrain;
  std::string principalBody, acrossBody, strainBody, acrossStrainBody;
  bool missingStress = false, anyInterlayer = false, haveIlFoS = false;
  double minIlFoS = 0.0;
  // What each support carried, and a peak that sits on a support's edge
  // (docs/simulation/README.md#a-peak-on-a-supports-edge).
  const auto reactionsOf = [](const fem::FemResults& r) {
    std::vector<StaticReactionRow> out;
    for (const fem::FemResults::SupportReaction& sr : r.reactions) {
      StaticReactionRow rj{};
      rj.support = sr.support;
      rj.type = fem::LoadTypeToString(sr.type);
      rj.force_n = Xyz(sr.forceN);
      if (sr.hasMoment)
        rj.moment_n_mm = Xyz(sr.momentNmm);
      if (sr.type == fem::LoadType::Pin || sr.type == fem::LoadType::Contact) {
        rj.contact_area_mm2 = sr.contactAreaMm2;
        rj.face_area_mm2 = sr.faceAreaMm2;
      }
      out.push_back(std::move(rj));
    }
    return out;
  };
  const auto balanceInto = [&](std::optional<StaticBalanceForce>& reactionTotal,
                               std::optional<StaticBalanceForce>& appliedTotal,
                               int k) {
    glm::dvec3 applied(0.0), carried(0.0);
    bool haveApplied = !rt->bodies.empty(), haveReactions = false;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      const fem::FemResults& r = b.Case(k);
      haveApplied = haveApplied && r.hasApplied;
      applied += r.appliedN;
      for (const fem::FemResults::SupportReaction& sr : r.reactions) {
        carried += sr.forceN;
        haveReactions = true;
      }
    }
    if (haveReactions)
      reactionTotal = StaticBalanceForce{Xyz(carried)};
    if (haveApplied)
      appliedTotal = StaticBalanceForce{Xyz(applied)};
  };
  const auto edgeOf = [](const fem::FemResults& r, double yield) {
    const fem::FemResults::SupportEdgePeak& e = r.supportEdgePeak;
    StaticSupportEdgePeak j{};
    j.support = e.support;
    j.type = fem::LoadTypeToString(e.type);
    j.max_von_mises_away_mpa = e.awayMPa;
    j.away_at = Xyz(e.awayAt);
    if (yield > 0 && e.awayMPa > 0)
      j.factor_of_safety_away = yield / e.awayMPa;
    return j;
  };
  struct AcrossAway {
    bool any = false;
    double peak = 0.0;
    double away = 0.0;
    glm::dvec3 at{0.0};
    fem::FemResults::SupportEdgePeak edge;
    double interlayer = 0.0;
  };
  const auto withAcross = [](std::optional<StaticSupportEdgePeak> edge,
                             const fem::FemResults& r, double yield,
                             const AcrossAway& a) {
    if (!a.any)
      return edge;
    if (!edge) {
      if (!a.edge.flagged)
        return edge;
      // Only the across-layers peak sits on an edge; von Mises does not.
      StaticSupportEdgePeak e{};
      e.support = a.edge.support;
      e.type = fem::LoadTypeToString(a.edge.type);
      e.max_von_mises_away_mpa = r.maxVonMises;
      e.away_at = Xyz(r.maxVmAt);
      edge = std::move(e);
    }
    edge->max_across_layers_away_mpa = a.away;
    edge->across_layers_away_at = Xyz(a.at);
    const double vm = edge->max_von_mises_away_mpa;
    double fos = 0.0;
    std::string governs;
    if (yield > 0 && vm > 0) {
      fos = yield / vm;
      governs = "von_mises";
    }
    if (a.interlayer > 0 && a.away > 0 &&
        (governs.empty() || a.interlayer / a.away < fos)) {
      fos = a.interlayer / a.away;
      governs = "across_layers";
    }
    if (!governs.empty()) {
      edge->factor_of_safety_away = fos;
      edge->governing = governs;
    }
    return edge;
  };
  AcrossAway topAcross;
  // The flag that goes with the top-level peak: the body and case it is in.
  std::optional<StaticSupportEdgePeak> topEdge;
  double topEdgeVm = -1.0;
  const fem::FemResults* topEdgeResults = nullptr;
  double topEdgeYield = 0.0;
  std::vector<StaticBodyResult> perBody;
  bool plasticPeak = false, residualPeak = false;
  double plasticMax = 0.0, residualMax = 0.0;
  glm::dvec3 plasticAt(0.0), residualAt(0.0);
  std::string plasticBody, residualBody;
  for (const fem::StudyBodyResult& b : rt->bodies) {
    nodes += b.mesh.stats.nodeCount;
    elements += b.mesh.stats.tetCount;
    StaticBodyResult bj{};
    bj.body = b.bodyName;
    bj.max_von_mises_mpa = b.results.maxVonMises;
    bj.max_displacement_mm = b.results.maxDisplacement;
    if (b.shell.on) {
      elements += static_cast<std::size_t>(b.shell.elements);
      bj.shell = remote::ShellBodyOf(host.part, b, -1);
    }
    const auto mp = fem::StudyMaterialRow(s, host.BodyMaterial(s, b.bodyIndex));
    if (!b.results.reactions.empty())
      bj.reactions = reactionsOf(b.results);
    if (b.nonlinear.solved)
      bj.nonlinear = NonlinearBodyOf(b.nonlinear, mp.yieldMPa);
    // A plastic body: its peak plastic strain, and what unloading left.
    if (!b.results.plasticStrain.empty()) {
      bj.max_plastic_strain = b.results.maxPlasticStrain;
      if (!plasticPeak || b.results.maxPlasticStrain > plasticMax) {
        plasticPeak = true;
        plasticMax = b.results.maxPlasticStrain;
        plasticAt = b.results.maxPeAt;
        plasticBody = b.bodyName;
      }
    }
    if (!b.results.residualDisplacement.empty()) {
      bj.max_residual_displacement_mm = b.results.maxResidualDisplacement;
      if (!residualPeak || b.results.maxResidualDisplacement > residualMax) {
        residualPeak = true;
        residualMax = b.results.maxResidualDisplacement;
        residualAt = b.results.maxResidualAt;
        residualBody = b.bodyName;
      }
    }
    // Each contact at the factor reported (docs/simulation/README.md
    // #contact): its pressure, and how much of its faces it closed.
    if (!b.contacts.empty()) {
      std::vector<StaticContactResult> cs;
      for (const fem::StudyBodyResult::ContactResult& c : b.contacts) {
        StaticContactResult row{};
        if (c.participant)
          row.occurrence = c.id;
        else
          row.support = c.id;
        row.kind = c.participant ? "participant" : "support";
        row.name = c.name;
        row.friction = c.friction;
        row.penalty_mpa_per_mm = c.penaltyMPaPerMm;
        row.area_mm2 = c.areaMm2;
        row.closed_area_mm2 = c.closedMm2;
        row.open_area_mm2 = std::max(0.0, c.areaMm2 - c.closedMm2);
        row.force_n = Xyz(c.forceN);
        row.moment_n_mm = Xyz(c.momentNmm);
        row.normal_force_n = c.normalN;
        row.shear_force_n = c.shearN;
        row.max_pressure_mpa = c.maxPressureMPa;
        row.mean_pressure_mpa = c.meanPressureMPa;
        cs.push_back(std::move(row));
      }
      bj.contacts = std::move(cs);
    }
    for (size_t k = 0; k < std::max<size_t>(1, b.cases.size()); ++k) {
      const fem::FemResults& r = b.Case(static_cast<int>(k));
      if (r.maxVonMises > topEdgeVm) {
        topEdgeVm = r.maxVonMises;
        topEdgeResults = &r;
        topEdgeYield = mp.yieldMPa;
        if (r.supportEdgePeak.flagged)
          topEdge = edgeOf(r, mp.yieldMPa);
        else
          topEdge.reset();
      }
    }
    AcrossAway bodyAcross;
    // Factor of safety against yield, when the body's material defines one.
    if (b.results.maxVonMises > 0) {
      if (const double fos = FactorOfSafety(b.results, mp.yieldMPa); fos > 0) {
        const glm::dvec3& at = b.results.maxVmAt;
        bj.factor_of_safety = fos;
        bj.factor_of_safety_at_mm = Xyz(at);
        if (!haveFoS || fos < minFoS) {
          minFoS = fos;
          minFoSAt = StaticFactorAt{Xyz(at), b.bodyName, "von_mises"};
        }
        haveFoS = true;
      }
    }
    // The laminates' governing failure, the worst over the study's
    // bodies, with its body: what fails first and where.
    if (bj.shell && bj.shell->laminates)
      for (const SimShellLaminateResult& l : *bj.shell->laminates)
        if (l.governing && *l.governing &&
            (!lamGoverning ||
             l.governing->value().index > lamGoverning->index)) {
          SimLaminateGoverning lg{};
          static_cast<SimShellGoverning&>(lg) = l.governing->value();
          lg.body = b.bodyName;
          lg.faces = l.faces;
          lamGoverning = std::move(lg);
        }
    // The largest tensile principal stress and the largest tension across
    // the layers, over every case, on the nodes the result keeps.
    for (size_t k = 0; k < std::max<size_t>(1, b.cases.size()); ++k) {
      const fem::FemResults& r = b.Case(static_cast<int>(k));
      if (r.stress.empty()) {
        missingStress = true;
        continue;
      }
      const fem::FieldPeak pk = fem::PeakOf(b.mesh, fem::MaxPrincipalField(r));
      if (pk.node >= 0 && (principal.node < 0 || pk.value > principal.value)) {
        principal = pk;
        principalBody = b.bodyName;
      }
      if (pk.node >= 0 &&
          (!bj.max_principal_mpa || pk.value > *bj.max_principal_mpa))
        bj.max_principal_mpa = pk.value;
      // The strain the stress stands for, in percent, where it is one.
      const bool strainOk = StrainRefusal(b, r, mp).empty();
      const fem::Material elasticOf = fem::MaterialFromLibrary(mp);
      const auto pct = [](fem::FieldPeak p) {
        p.value *= 100.0;
        return p;
      };
      if (strainOk) {
        const fem::FieldPeak sk = pct(
            fem::PeakOf(b.mesh, fem::MaxPrincipalStrainField(r, elasticOf)));
        if (sk.node >= 0 && (strain.node < 0 || sk.value > strain.value)) {
          strain = sk;
          strainBody = b.bodyName;
        }
        if (sk.node >= 0 && (!bj.max_principal_strain_pct ||
                             sk.value > *bj.max_principal_strain_pct))
          bj.max_principal_strain_pct = sk.value;
      }
      if (!layerNormal)
        continue;
      if (strainOk) {
        const fem::FieldPeak sk = pct(fem::PeakOf(
            b.mesh, fem::AcrossLayersStrainField(r, *layerNormal, elasticOf)));
        if (sk.node >= 0 &&
            (acrossStrain.node < 0 || sk.value > acrossStrain.value)) {
          acrossStrain = sk;
          acrossStrainBody = b.bodyName;
        }
        if (sk.node >= 0 && (!bj.max_across_layers_strain_pct ||
                             sk.value > *bj.max_across_layers_strain_pct))
          bj.max_across_layers_strain_pct = sk.value;
      }
      const std::vector<double> acrossField =
          fem::AcrossLayersField(r, *layerNormal);
      const fem::FieldPeak lk = fem::PeakOf(b.mesh, acrossField);
      if (lk.node < 0)
        continue;
      {
        AcrossAway a;
        a.any = true;
        a.peak = lk.value;
        a.interlayer = mp.interlayerMPa;
        a.edge = fem::PeakAwayFromEdges(b.mesh, acrossField, lk.node,
                                        b.supportEdgeZone, b.edgeOwners);
        a.away = a.edge.flagged ? a.edge.awayMPa : lk.value;
        a.at = a.edge.flagged ? a.edge.awayAt : lk.at;
        if (!bodyAcross.any || a.away > bodyAcross.away)
          bodyAcross = a;
        if (!topAcross.any || a.peak > topAcross.peak)
          topAcross = a;
      }
      if (across.node < 0 || lk.value > across.value) {
        across = lk;
        acrossBody = b.bodyName;
      }
      if (!bj.max_across_layers_mpa || lk.value > *bj.max_across_layers_mpa)
        bj.max_across_layers_mpa = lk.value;
    }
    {
      std::optional<StaticSupportEdgePeak> edge;
      if (b.results.supportEdgePeak.flagged)
        edge = edgeOf(b.results, mp.yieldMPa);
      edge = withAcross(std::move(edge), b.results, mp.yieldMPa, bodyAcross);
      if (edge)
        bj.peak_at_support_edge = std::move(edge);
    }
    if (layerNormal && mp.interlayerMPa > 0) {
      anyInterlayer = true;
      const double v =
          bj.max_across_layers_mpa ? *bj.max_across_layers_mpa : 0.0;
      if (v > 0) {
        const double fos = mp.interlayerMPa / v;
        bj.interlayer_factor_of_safety = fos;
        if (!haveIlFoS || fos < minIlFoS)
          minIlFoS = fos;
        haveIlFoS = true;
      }
    }
    perBody.push_back(std::move(bj));
  }
  if (layerNormal && missingStress)
    throw std::runtime_error(
        "this result was saved without its stress tensor (before format "
        "v172), so the stress across layers cannot be read from it -- "
        "run_study with recompute: true");
  if (layerNormal && !anyInterlayer)
    throw std::runtime_error(
        "layer_normal asks how hard a PRINTED part's layers are pulled "
        "apart, and no body in this study is of a material with an "
        "interlayer strength (pla, petg)");

  StudyResultAnswer result{};
  result.nodes = nodes;
  result.elements = elements;
  result.max_von_mises_mpa =
      SimBodyPeak{rt->maxVonMises, Xyz(rt->maxVmAt), rt->maxVmBody};
  result.max_displacement_mm =
      SimBodyPeak{rt->maxDisplacement, Xyz(rt->maxDispAt), rt->maxDispBody};
  result.bodies.emplace().emplace<std::vector<StaticBodyResult>>(
      std::move(perBody));
  result.stale = host.Stale(id);
  if (haveFoS) {
    result.factor_of_safety = minFoS;
    result.factor_of_safety_at = std::move(minFoSAt);
  }
  if (lamGoverning)
    result.laminate_governing = std::move(lamGoverning);
  if (rt->caseNames.empty())
    balanceInto(result.reaction_total, result.applied_total, -1);
  if (plasticPeak)
    result.max_plastic_strain =
        SimBodyPeak{plasticMax, Xyz(plasticAt), plasticBody};
  if (residualPeak)
    result.max_residual_displacement_mm =
        SimBodyPeak{residualMax, Xyz(residualAt), residualBody};
  if (topEdgeResults != nullptr)
    topEdge = withAcross(std::move(topEdge), *topEdgeResults, topEdgeYield,
                         topAcross);
  if (topEdge)
    result.peak_at_support_edge = topEdge;
  const bool onCalculix = rt->solver.rfind("calculix", 0) == 0;
  if (!rt->solver.empty())
    result.solver = rt->solver;
  if (onCalculix && rt->residual > 0)
    result.calculix =
        CalculixResidual{rt->residual, rt->residualFloor, rt->energyResidual};
  if (onCalculix && !fem::IsNonlinear(s)) {
    fem::Study twin = s;
    twin.solver = fem::Solver::Auto;
    fem::SimDocument withTwin = *host.sim;
    withTwin.ReplaceStudy(twin);
    const uint64_t twinHash =
        fem::SimStudyInputKey(ui::SimContextFor(state, withTwin), twin.id);
    if (const auto own = twinHash != 0
                             ? state.studyResultsByInput.Find(twinHash)
                             : nullptr) {
      const auto rel = [](double a, double b) {
        const double m = std::max(std::abs(a), std::abs(b));
        return m > 0 ? std::abs(a - b) / m : 0.0;
      };
      const auto countNodes = [](const fem::StudyRuntime& r) {
        size_t n = 0;
        for (const auto& b : r.bodies) {
          std::vector<char> on(b.mesh.nodes.size(), 0);
          for (const fem::FemMesh::BoundaryTri& t : b.mesh.boundary)
            for (int v : t.nodes)
              if (v >= 0 && static_cast<size_t>(v) < on.size() && !on[v]) {
                on[v] = 1;
                ++n;
              }
        }
        return n;
      };
      const size_t ours = countNodes(*own), theirs = countNodes(*rt);
      if (ours == theirs)
        result.in_house_agreement.emplace().emplace<StaticInHouseCompared>(
            StaticInHouseCompared{
                inputhash::Hex(twinHash),
                rel(rt->maxDisplacement, own->maxDisplacement),
                rel(rt->maxVonMises, own->maxVonMises)});
      else
        result.in_house_agreement.emplace().emplace<StaticInHouseSkipped>(
            StaticInHouseSkipped{
                inputhash::Hex(twinHash),
                "the two runs ended on different meshes (" +
                    std::to_string(ours) + " surface nodes in-house, " +
                    std::to_string(theirs) +
                    " on CalculiX): each refined until its peak settled or "
                    "its time ran out"});
    }
  }
  result.convergence = ConvergenceOf(rt->convergence);
  std::vector<std::string> nlWarnings;
  bool haveCollapse = false;
  double collapse = 0.0, collapseHigh = 0.0;
  std::string collapseBody;
  bool snapRun = false, havePeak = false;
  double peak = 0.0, governing = 0.0;
  std::string peakBody, peakAt, whyNoPeak;
  for (const fem::StudyBodyResult& b : rt->bodies) {
    const fem::StudyBodyResult::Nonlinear& n = b.nonlinear;
    if (!n.solved)
      continue;
    if (n.snapped)
      nlWarnings.push_back(
          "body '" + b.bodyName + "' SNAPPED THROUGH between factor " +
          std::to_string(n.snappedFrom) + " and " +
          std::to_string(n.snappedTo) +
          " of the load: the fields are of the branch it landed on, and a "
          "snap-through run (nonlinear snap_through: true) reports the peak");
    if (n.firstYieldFactor > 0 && !n.plasticity)
      nlWarnings.push_back("body '" + b.bodyName + "' reaches yield at " +
                           std::to_string(n.firstYieldFactor) +
                           " of the load, past which this elastic answer "
                           "does not hold");
    if (n.plasticity && n.collapsed) {
      nlWarnings.push_back(
          "body '" + b.bodyName + "' COLLAPSED at " + std::to_string(n.factor) +
          " of the load: the solve stopped converging there as its "
          "stiffness ran out, and the fields are of the last increment "
          "before it");
      if (!haveCollapse || n.factor < collapse) {
        haveCollapse = true;
        collapse = n.factor;
        collapseHigh = n.collapseHigh;
        collapseBody = b.bodyName;
      }
    }
    if (n.plasticity && n.strainLimit > 0 &&
        b.results.maxPlasticStrain > n.strainLimit)
      nlWarnings.push_back(
          "body '" + b.bodyName + "' reaches a plastic strain of " +
          std::to_string(b.results.maxPlasticStrain) +
          ", past the end of its material's hardening data (" +
          std::to_string(n.strainLimit) +
          "), where CalculiX holds the stress at the curve's last point: "
          "past it the answer is the data's extrapolation, not the "
          "material's");
    if (!n.snapThrough)
      continue;
    snapRun = true;
    if (n.peakAt == "none") {
      if (whyNoPeak.empty())
        whyNoPeak = n.none;
      continue;
    }
    double g = n.peakFactor;
    if (n.firstYieldFactor > 0 && n.firstYieldFactor < g)
      g = n.firstYieldFactor;
    if (!havePeak || g < governing) {
      governing = g;
      peak = n.peakFactor;
      peakBody = b.bodyName;
      peakAt = n.peakAt;
      havePeak = true;
    }
  }
  if (snapRun) {
    StaticNonlinearSummary nj{};
    nj.kind = "snap_through";
    if (havePeak) {
      nj.peak_factor = peak;
      nj.governing_factor = governing;
      nj.peak_at = peakAt;
      nj.body = peakBody;
      result.factor_of_safety = governing;
    } else {
      nj.peak_factor.emplace();
      nj.governing_factor.emplace();
      nj.why_none = whyNoPeak;
      result.factor_of_safety.reset();
    }
    result.nonlinear = std::move(nj);
  } else if (s.nonlinear.plasticity) {
    StaticNonlinearSummary nj{};
    nj.kind = "plasticity";
    if (haveCollapse) {
      nj.collapse_factor = collapse;
      nj.collapse_bracket = std::array<double, 2>{collapse, collapseHigh};
      nj.body = collapseBody;
      result.factor_of_safety = collapse;
    }
    result.nonlinear = std::move(nj);
  } else if (s.nonlinear.On()) {
    StaticNonlinearSummary nj{};
    nj.kind = "large_deformation";
    result.nonlinear = std::move(nj);
  } else if (fem::HasContact(s)) {
    StaticNonlinearSummary nj{};
    nj.kind = "contact";
    result.nonlinear = std::move(nj);
  }
  if (fem::IsNonlinear(s)) {
    std::vector<std::string> notes;
    if (s.nonlinear.plasticity)
      notes.push_back(
          "plasticity: each material past its yield along its library "
          "hardening curve (isotropic, von Mises), the stress and the "
          "equivalent plastic strain CalculiX's own at each Gauss point, "
          "carried to the nodes; the load is then taken off again, and "
          "what it leaves is the residual displacement. A run that stops "
          "converging as its stiffness runs out has collapsed there (load "
          "control cannot pass a peak)");
    if (s.nonlinear.largeDeformation) {
      notes.push_back(
          "large deformation (NLGEOM): the load is stepped up and each "
          "increment is solved on the part as it has deformed; the stress "
          "is the Cauchy stress of the deformed part");
      notes.push_back("a force keeps its direction (a dead load); a "
                      "pressure follows its face as it turns; a torque or "
                      "remote load is carried from a reference node by its "
                      "face (*COUPLING, *DISTRIBUTING)");
    }
    if (fem::HasContact(s))
      notes.push_back(
          "contact: face-to-face penalty contact on CalculiX, pressed and "
          "never pulled, the load stepped up as each contact closes or "
          "opens; a part held by a contact alone is held by weak springs "
          "while it closes (their share of the load is `stabilization`); "
          "each contact's closed area, pressure and force are per body "
          "under `contacts`");
    for (const fem::Load& l : s.loads)
      if (l.type == fem::LoadType::Pin) {
        notes.push_back("each pin is held where the linear solve of the "
                        "same load presses on it, at every increment");
        break;
      }
    if (snapRun)
      notes.push_back(
          "a snap-through run seeds the shape with the first linear "
          "buckling mode and steps every load up together until the solve "
          "stops converging as the stiffness runs out, an increment jumps "
          "to another branch, or the motion passes the deflection limit; "
          "CalculiX has no arc-length method, so the path past a peak is "
          "not followed");
    result.notes = std::move(notes);
    if (!nlWarnings.empty())
      result.warnings = nlWarnings;
  }
  if (s.thermalLoad.On()) {
    bool firstT = true;
    double lo = 0, hi = 0, t0 = 0;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      if (!b.thermal.load)
        continue;
      if (firstT || b.thermal.minC < lo)
        lo = b.thermal.minC;
      if (firstT || b.thermal.maxC > hi)
        hi = b.thermal.maxC;
      t0 = b.thermal.stressFreeC;
      firstT = false;
      if (b.thermal.hasService && b.thermal.marginK < 0)
        nlWarnings.push_back(
            "body '" + b.bodyName + "' reaches " +
            std::to_string(b.thermal.maxC) +
            " C, past its material's service temperature (" +
            b.thermal.serviceBasis +
            "): the stiffness and strength it was solved with are room "
            "temperature's and do not hold there");
    }
    StaticTemperatureSummary t{lo, hi, t0, std::nullopt};
    if (s.thermalLoad.kind == fem::ThermalLoad::Kind::FromStudy)
      t.from_study = s.thermalLoad.fromStudy;
    result.temperature = t;
    if (!nlWarnings.empty())
      result.warnings = nlWarnings;
  }
  const auto peakOf = [](const fem::FieldPeak& pk, const std::string& b) {
    return SimBodyPeak{pk.value, Xyz(pk.at), b};
  };
  if (principal.node >= 0)
    result.max_principal_mpa = peakOf(principal, principalBody);
  if (strain.node >= 0)
    result.max_principal_strain_pct = peakOf(strain, strainBody);
  if (layerNormal && acrossStrain.node >= 0)
    result.max_across_layers_strain_pct =
        peakOf(acrossStrain, acrossStrainBody);
  if (layerNormal) {
    result.layer_normal = Xyz(*layerNormal);
    if (across.node >= 0)
      result.max_across_layers_mpa = peakOf(across, acrossBody);
    if (haveIlFoS)
      result.interlayer_factor_of_safety = minIlFoS;
  }
  if (!roles.empty())
    result.participants = std::move(roles);
  // The screws the study preloads, in case k
  // (docs/simulation/README.md#bolt-preload).
  const auto boltsOf = [&](int k) -> std::optional<std::vector<StaticBoltRow>> {
    std::vector<StaticBoltRow> rows;
    for (const fem::StudyBodyResult& b : rt->bodies)
      for (const fem::FemResults::BoltForce& f : b.Case(k).bolts) {
        const double sum = f.stiffnessNmm + f.memberStiffnessNmm;
        rows.push_back(StaticBoltRow{f.screw, host.OccurrenceName(f.screw),
                                     f.preloadN, f.forceN, f.stiffnessNmm,
                                     f.memberStiffnessNmm,
                                     sum > 0.0 ? f.stiffnessNmm / sum : 0.0});
      }
    if (rows.empty())
      return std::nullopt;
    return rows;
  };
  if (rt->caseNames.empty())
    result.bolts = boltsOf(0);
  // Load cases: each one's maxima (the top level is the worst of them).
  if (!rt->caseNames.empty()) {
    std::vector<StaticCaseResult> cases;
    for (size_t k = 0; k < rt->caseNames.size(); ++k) {
      double vm = 0.0, disp = 0.0;
      glm::dvec3 vmAt(0.0), dispAt(0.0);
      double fos = 0.0;
      bool caseFoS = false;
      std::optional<StaticSupportEdgePeak> caseEdge;
      std::vector<StaticCaseReactionRow> caseReactions;
      for (const fem::StudyBodyResult& b : rt->bodies) {
        const fem::FemResults& r = b.Case(static_cast<int>(k));
        for (const StaticReactionRow& rj : reactionsOf(r)) {
          StaticCaseReactionRow cr{};
          static_cast<StaticReactionRow&>(cr) = rj;
          cr.body = b.bodyName;
          caseReactions.push_back(std::move(cr));
        }
        const double yield =
            fem::StudyMaterialRow(s, host.BodyMaterial(s, b.bodyIndex))
                .yieldMPa;
        if (r.maxVonMises > vm) {
          vm = r.maxVonMises;
          vmAt = r.maxVmAt;
          if (r.supportEdgePeak.flagged)
            caseEdge = edgeOf(r, yield);
          else
            caseEdge.reset();
        }
        if (r.maxDisplacement > disp) {
          disp = r.maxDisplacement;
          dispAt = r.maxDispAt;
        }
        if (const double f = FactorOfSafety(r, yield); f > 0) {
          if (!caseFoS || f < fos)
            fos = f;
          caseFoS = true;
        }
      }
      StaticCaseResult cj{};
      cj.name = rt->caseNames[k];
      cj.max_displacement_mm = SimPointPeak{disp, Xyz(dispAt)};
      cj.max_von_mises_mpa = SimPointPeak{vm, Xyz(vmAt)};
      if (caseFoS)
        cj.factor_of_safety = fos;
      if (caseEdge)
        cj.peak_at_support_edge = std::move(caseEdge);
      if (!caseReactions.empty())
        cj.reactions = std::move(caseReactions);
      cj.bolts = boltsOf(static_cast<int>(k));
      balanceInto(cj.reaction_total, cj.applied_total, static_cast<int>(k));
      cases.push_back(std::move(cj));
    }
    result.cases.emplace().emplace<std::vector<StaticCaseResult>>(
        std::move(cases));
  }
  if (s.shapeFrom.study != 0)
    result.shape = StaticShapeSummary{
        s.shapeFrom.study, s.shapeFrom.whole,   rt->shapeThreshold,
        rt->shapeVolume,   rt->shapeIslandTets, rt->shapeThresholdLoweredFrom};
  {
    receipt::Receipt r;
    const receipt::Oracle solver =
        onCalculix ? receipt::Oracle{"calculix/static",
                                     rt->solver.substr(
                                         std::string("calculix ").size())}
                   : receipt::Oracle{"designer/fem-static",
                                     rt->solver.empty() ? "cpu" : rt->solver};
    const bool stale = host.Stale(id);
    if (stale) {
      r.Unverifiable("the results describe the current geometry", solver,
                     "the part changed after this study was solved — these "
                     "numbers are the previous geometry's. Re-run the study "
                     "before believing them");
    } else if (rt->topology && !rt->converged) {
      r.Unverifiable("the optimization converged", solver,
                     "the run stopped at the iteration cap without reaching "
                     "the change tolerance");
    } else if (snapRun) {
      const receipt::Oracle nlOracle{"calculix/nonlinear", solver.version};
      if (!havePeak) {
        r.Unverifiable("peak load factor", nlOracle,
                       whyNoPeak.empty() ? std::string("no peak was found")
                                         : whyNoPeak);
      } else {
        receipt::Claim c("peak load factor >= 1", nlOracle,
                         governing >= 1.0 ? receipt::Verdict::Pass
                                          : receipt::Verdict::Fail);
        c.basis = receipt::Basis::Predicted;
        c.value = governing;
        c.unit = "x";
        c.note = "snap-through run on CalculiX " + solver.version +
                 " (large deformation, the shape seeded with its first "
                 "buckling mode) on " +
                 std::to_string(elements) +
                 " elements: the load steps up "
                 "until the part stops carrying more (" +
                 peakAt + "). Elastic: the first yield on the way bounds it";
        for (const std::string& w : nlWarnings)
          c.note += ". " + w;
        r.Add(std::move(c));
      }
    } else if (haveCollapse) {
      const receipt::Oracle nlOracle{"calculix/nonlinear", solver.version};
      receipt::Claim c("collapse load factor >= 1", nlOracle,
                       collapse >= 1.0 ? receipt::Verdict::Pass
                                       : receipt::Verdict::Fail);
      c.basis = receipt::Basis::Predicted;
      c.value = collapse;
      c.unit = "x";
      c.note = "elastic-plastic run on CalculiX " + solver.version + " on " +
               std::to_string(elements) +
               " elements, each material along its library hardening "
               "curve: the solve stopped converging as body '" +
               collapseBody + "' ran out of stiffness, between factor " +
               std::to_string(collapse) + " and " +
               std::to_string(collapseHigh) +
               " (load control cannot pass a peak)";
      for (const std::string& w : nlWarnings)
        c.note += ". " + w;
      r.Add(std::move(c));
    } else if (!haveFoS) {
      r.Unverifiable("factor of safety against yield", solver,
                     "no body in this study has a material with a yield "
                     "strength, so there is nothing to divide by — a stress "
                     "with no yield is not a margin");
    } else {
      receipt::Claim c("factor of safety against yield >= 1", solver,
                       minFoS >= 1.0 ? receipt::Verdict::Pass
                                     : receipt::Verdict::Fail);
      c.basis = receipt::Basis::Predicted;
      c.value = minFoS;
      c.unit = "x";
      c.note =
          std::string(s.nonlinear.plasticity
                          ? "elastic-plastic static solve (past yield "
                            "the stress follows the hardening curve, "
                            "so this reads how far past yield the peak "
                            "is; max_plastic_strain says how much it "
                            "yielded)"
                      : s.nonlinear.On()
                          ? "large-deformation (NLGEOM) static solve"
                      : fem::HasContact(s) ? "contact (nonlinear) static solve"
                                           : "linear-elastic static solve") +
          " on " + std::to_string(elements) +
          " elements, against the library yield strength. A prediction,"
          " not a measurement";
      for (const std::string& w : nlWarnings)
        c.note += ". " + w;
      if (onCalculix)
        c.note += ". Solved by CalculiX " + solver.version +
                  " on this study's own mesh and loads: a second, "
                  "independent answer, not a stronger one";
      if (topEdge)
        c.note += ". The peak sits on support " +
                  std::to_string(topEdge->support) +
                  "'s edge, where a clamp's stress grows with the mesh; "
                  "away from every support's edge the largest is " +
                  std::to_string(topEdge->max_von_mises_away_mpa) +
                  " MPa (peak_at_support_edge)";
      const std::string unsettled = NotConvergedWhy(rt->convergence);
      if (unsettled.empty())
        c.note += ". Its peak converged: it moved " +
                  std::to_string(rt->convergence.lastChangePct) +
                  " % on the last of " +
                  std::to_string(rt->convergence.steps.size() - 1) +
                  " refinements round it";
      else
        c.note += ". Its peak is NOT converged (" + unsettled +
                  "): a finer mesh may move it";
      r.Add(std::move(c));
    }
    result.receipt = ReceiptOf(r);
  }
  return stamp(std::move(result));
}

StudyResultAnswer RunStudyOf(ui::AppState& state, Host& host,
                             const RpcParams& p) {
  ui::ReapBackgroundJobs(state);
  const uint64_t id =
      StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                   p.contains("study"), p.value("study", uint64_t{0}));
  const fem::Study* s = &host.Require(id);
  ui::JobStart start;
  start.recompute = p.value("recompute", false);
  start.owner = p.value("outlive_client", false) ? 0 : state.rpcConnection;
  if (p.contains("timeout_s")) {
    start.timeoutSeconds = p.at("timeout_s").get<double>();
    if (fem::EffectiveSolver(*s) != fem::Solver::Calculix)
      throw std::runtime_error(
          "timeout_s bounds a CalculiX run, and this study is solved "
          "in-house (set_study solver: calculix to run it on CalculiX)");
  }
  if (s->IsBeam() && (p.contains("converge") || p.contains("layer_normal")))
    throw std::runtime_error(
        "converge and layer_normal settle a solid mesh's peak; a beam "
        "study has no mesh to refine and no layers");
  if (p.contains("converge") || p.contains("layer_normal")) {
    if (!SettlesStress(s->type))
      throw std::runtime_error(
          std::string("converge and layer_normal settle a static or "
                      "buckling study's peak; this study is ") +
          fem::AnalysisTypeToString(s->type));
    if (p.contains("converge")) {
      const fem::ConvergeMode mode = ConvergeOf(p.at("converge"));
      if (const std::string why = fem::NonlinearRefusal(
              s->solver, s->type, s->nonlinear, s->loadCases.size(), mode,
              fem::HasContact(*s));
          !why.empty())
        throw std::runtime_error(why);
      start.converge = static_cast<int>(mode);
    }
    if (p.contains("layer_normal")) {
      if (host.IsAssembly())
        throw std::runtime_error(
            "layer_normal is one PART's build direction, and an "
            "assembly study bonds several parts each printed its own "
            "way -- study the part, loaded as the assembly loads it");
      const glm::dvec3 n = LayerNormalOf(p.at("layer_normal"));
      start.hasLayerNormal = true;
      for (int k = 0; k < 3; ++k)
        start.layerNormal[k] = n[k];
    }
  }
  const auto started = [&](const char* kind) {
    StudyResultAnswer out{};
    out.started = true;
    out.running = true;
    out.job = start.jobId;
    out.kind = kind;
    out.outlives_client = start.owner == 0;
    return out;
  };
  if (s->type == fem::AnalysisType::Topology) {
    if (p.contains("async") && !p.at("async").get<bool>())
      throw std::runtime_error(
          "a topology study always runs off the frame (async); poll "
          "study_status for it, or leave `async` out");
    std::string err;
    if (host.IsAssembly())
      throw std::runtime_error("topology optimisation is a part study; an "
                               "assembly study is static or modal");
    if (!ui::StartSimTopologyRun(state, host.simSlot, id, &err, &start))
      throw std::runtime_error(err);
    if (!start.reused)
      return started("topo");
  } else if (s->IsBeam()) {
    (void)p.value("async", false);
    if (!ui::ReuseSimStudyResult(state, host.simSlot, id, &start)) {
      std::string err;
      if (!ui::RunSimStudyAndCache(state, host.simSlot, id, &err,
                                   start.timeoutSeconds, &start))
        throw std::runtime_error(err);
      if (const fem::StudyRuntime* done = host.Results(id))
        ui::RememberStudyResult(state, *done);
    }
  } else if (p.value("async", false)) {
    std::string err;
    const bool ok = ui::StartSimStudyRun(state, host.simSlot, id, &err, &start);
    if (!ok)
      throw std::runtime_error(err);
    if (!start.reused && !start.solvedInline)
      return started("study");
  } else if (!ui::ReuseSimStudyResult(state, host.simSlot, id, &start)) {
    std::string err;
    const bool ran = ui::RunSimStudyAndCache(state, host.simSlot, id, &err,
                                             start.timeoutSeconds, &start);
    if (!ran)
      throw std::runtime_error(err);
    if (const fem::StudyRuntime* done = host.Results(id))
      ui::RememberStudyResult(state, *done);
  }
  return BuildStudyResultOf(state, host, id, true, start.reused, std::nullopt,
                            nullptr);
}

StudyResultAnswer StudyResultsOf(ui::AppState& state, Host& host,
                                 const RpcParams& p) {
  ui::ReapBackgroundJobs(state);
  const uint64_t id =
      StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                   p.contains("study"), p.value("study", uint64_t{0}));
  const fem::Study& s = host.Require(id);
  const fem::StudyRuntime* rt = host.Results(id);
  if (!rt)
    throw std::runtime_error("study has not been run");
  if (!s.IsBeam() &&
      (p.contains("nodes") || p.contains("rotation") || p.contains("members")))
    throw std::runtime_error("nodes, rotation and members read a beam "
                             "study's result (model: beam)");
  std::optional<glm::dvec3> layerNormal;
  if (p.contains("layer_normal")) {
    if (!SettlesStress(s.type))
      throw std::runtime_error(std::string("layer_normal reads a static or "
                                           "buckling study's stresses; this "
                                           "study is ") +
                               fem::AnalysisTypeToString(s.type));
    if (host.IsAssembly())
      throw std::runtime_error(
          "layer_normal is one PART's build direction, and an assembly "
          "study bonds several parts each printed its own way -- study the "
          "part, loaded as the assembly loads it");
    layerNormal = LayerNormalOf(p.at("layer_normal"));
  }
  // rpc-params: nodes, rotation, members
  return BuildStudyResultOf(state, host, id, false, false, layerNormal, &p);
}

uint64_t SimulationSlotFor(ui::AppState& state, const RpcParams& p) {
  return ResolveSimulationSlot(state, p);
}

std::optional<json> HandleSimulationRpc(ui::AppState& state, Document* doc,
                                        const std::string& m,
                                        const RpcParams& p) {
  // Only ours past this point; and only where studies live.
  {
    bool ours = false;
    for (const MethodDoc& d : SimulationMethods)
      ours = ours || m == d.name;
    if (!ours)
      return std::nullopt;
  }
  // A study JOB is asked about by its id from any tab: it may be running on
  // one that is not active (a motion study's assembly, a part behind it).
  if ((m == "study_status" || m == "cancel_study") && p.contains("job")) {
    if (p.contains("id") || p.contains("study"))
      throw std::runtime_error(
          "job and id/study both name what to ask about; pass one -- job is "
          "the id run_study or run_motion_study answered, id the study's");
    ui::ReapBackgroundJobs(state);
  }
  if (m == "cancel_study" && p.contains("job")) {
    return remote::Answer(
        StudyJobCancelled(state, p.at("job").get<uint64_t>()));
  }
  if (m == "study_status" && p.contains("job")) {
    return remote::Answer(
        StudyJobOf(state, p.at("job").get<uint64_t>(), false));
  }
  // Leaving the mode needs no simulation: it goes back to the subject.
  if (m == "exit_simulation") {
    ui::ExitSimulation(state);
    return remote::Answer(Done{});
  }
  if (m == "adopt_results") {
    const std::string path = p.at("path").get<std::string>();
    const auto adopted = ui::AdoptProjectResults(state, path);
    if (!adopted)
      throw std::runtime_error(adopted.error());
    AdoptResultsAnswer out;
    for (const ui::AdoptedStudyRow& r : *adopted) {
      AdoptResultRow& row = out.studies.emplace_back();
      row.document = r.document;
      row.simulation = r.simulation;
      row.study = r.study;
      row.name = r.name;
      if (r.inputHash != 0)
        row.input_hash = inputhash::Hex(r.inputHash);
      row.adopted = r.adopted;
      if (r.adopted && !r.from.empty())
        row.from = r.from;
    }
    return remote::Answer(out);
  }
  // The simulations themselves.
  if (m == "list_simulations") {
    std::optional<uint64_t> of;
    if (p.contains("subject"))
      of = SubjectSlotOf(state, p.at("subject")).id;
    SimulationList out;
    for (const ui::PartSlot& slot : state.parts)
      if (slot.kind == ui::DocKind::Simulation)
        if (const fem::SimDocument* sim = ui::SimBySlotId(state, slot.id);
            sim != nullptr && (!of || sim->Subject().docId == *of))
          out.simulations.push_back(SimulationRowOf(state, slot, *sim));
    return remote::Answer(out);
  }
  if (m == "add_simulation") {
    // The subject: named, else the one the simulation in front analyses,
    // else the part or assembly in front.
    uint64_t subjectId = 0;
    if (p.contains("subject")) {
      subjectId = SubjectSlotOf(state, p.at("subject")).id;
    } else if (const uint64_t front = ui::ActiveSimSlotId(state)) {
      subjectId = ui::SimBySlotId(state, front)->Subject().docId;
    } else if (state.activePart >= 0 &&
               static_cast<size_t>(state.activePart) < state.parts.size() &&
               (state.parts[state.activePart].kind == ui::DocKind::Part ||
                state.parts[state.activePart].kind == ui::DocKind::Assembly)) {
      subjectId = state.parts[state.activePart].id;
    } else {
      throw std::runtime_error(
          "add_simulation needs a part or an assembly: name it with "
          "`subject`, or switch to its tab");
    }
    const std::optional<size_t> at = ui::SlotIndexById(state, subjectId);
    if (!at)
      throw std::runtime_error("the subject of the simulation in front is "
                               "gone; name one with `subject`");
    const ui::PartSlot& subjectSlot = state.parts[*at];
    fem::SimDocument sim;
    sim.SetSubject({subjectSlot.kind == ui::DocKind::Assembly
                        ? fem::SubjectKind::Assembly
                        : fem::SubjectKind::Part,
                    subjectSlot.id, 0, subjectSlot.name});
    const std::string name = p.value("name", std::string{});
    // rpc-params: configuration, mesh_size_mm, mesh_size_mm_expr, participants
    SimSettings set = ReadSimSettings(state, sim.Subject(), p);
    if (!name.empty())
      RequireFreshTabName(state, name);
    ApplySimSettings(sim, std::move(set));
    std::string why;
    const uint64_t made =
        ui::AppendSimulation(state, std::move(sim), name, &why);
    if (made == 0)
      throw std::runtime_error(why);
    return remote::Answer(SimulationEditedOf(
        state, state.parts[*ui::SlotIndexById(state, made)]));
  }
  if (auto sized = HandleBeamSizingRpc(state, m, p))
    return sized;
  // Which simulation (ResolveSimulationSlot).
  const bool display = m == "enter_simulation" || m == "set_result_display" ||
                       m == "set_mesh_display";
  uint64_t simSlot = ResolveSimulationSlot(state, p);
  if (simSlot == 0 && m == "list_studies")
    return remote::Answer(StudyList{}); // nothing analysed it yet
  // add_study makes the part's or the assembly's first simulation, behind
  // the tab in front; enter_simulation, like the GUI's Simulation button,
  // makes it and brings it forward. Only once the call is known to be
  // accepted: a refused call leaves no tab behind
  // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
  if (simSlot == 0 && (m == "add_study" || m == "enter_simulation"))
    simSlot = MakeFirstSimulation(state, m, p);
  if (simSlot == 0)
    throw std::runtime_error(
        "'" + state.parts[state.activePart].name +
        "' has no simulation yet: add_study or add_simulation makes one (the "
        "Simulation button too)");
  Host host = HostOf(state, simSlot);
  // What reads the studies through the app's host (a kept mesh, a check, an
  // export) reads this simulation, in front or not.
  const ui::StudyHostOverride hostScope(simSlot);
  // Every edit is one undo step on the simulation's own tab, in front or
  // not (a refused call leaves nothing to record). A display call brings the
  // tab forward instead (ShowSimulation), once it is accepted.
  // Clearing stored meshes and results is not undone: what it drops is
  // derived (docs/simulation/README.md#clearing-stored-meshes-and-results).
  std::optional<ui::SimSlotUndoGuard> undo;
  if (!display && m != "clear_sim_storage")
    undo.emplace(state, simSlot);
  // The study a display call shows when it names none: the one in front on
  // its tab, else its first.
  const auto frontStudy = [&]() -> uint64_t {
    if (ui::ActiveSimSlotId(state) == host.simSlot)
      return state.simulation.activeStudyId;
    return host.Studies().empty() ? 0 : host.Studies().front().id;
  };
  // The part the studies stand on, for what reads its geometry; null on an
  // assembly subject.
  doc = host.part;
  const auto topoOnly = [&]() {
    if (host.IsAssembly())
      throw std::runtime_error("topology optimisation is a part study; an "
                               "assembly study is static or modal");
  };
  if (m == "set_simulation") {
    // rpc-params: configuration, mesh_size_mm, mesh_size_mm_expr, participants
    SimSettings set = ReadSimSettings(state, host.sim->Subject(), p);
    ApplySimSettings(*host.sim, std::move(set));
    return remote::Answer(SimulationEditedOf(
        state, state.parts[*ui::SlotIndexById(state, simSlot)]));
  }
  if (m == "set_sim_geometry") {
    // rpc-params: flip, part, shells, suppress, symmetry, unsuppress
    fem::SimGeometry g = SimGeometryEditOf(state, host, p);
    if (!(g == host.sim->Geometry()))
      host.sim->SetGeometry(std::move(g));
    SimGeometryEdited answer;
    answer.geometry = SimGeometryOf(state, *host.sim);
    return remote::Answer(answer);
  }
  if (m == "check_sim_geometry") {
    const uint64_t id =
        p.contains("study") ? p.at("study").get<uint64_t>() : frontStudy();
    host.Require(id);
    fem::GeometryCheck check;
    std::string why;
    if (!fem::CheckSimGeometry(ui::SimContextFor(state, *host.sim), id, check,
                               &why))
      throw std::runtime_error(why);
    SimGeometryCheckAnswer out;
    out.study = id;
    for (const fem::GeometryCheck::Body& b : check.bodies)
      out.bodies.push_back(SimCheckBody{b.name, b.elementMm, b.faces, b.edges});
    for (const fem::GeometryFinding& f : check.findings) {
      SimCheckFinding row;
      row.kind = fem::GeometryFindingKindName(f.kind);
      row.body = f.body;
      row.size_mm = f.sizeMm;
      row.element_size_mm = f.elementMm;
      row.suppressible = f.suppressible;
      row.at_mm = remote::Xyz(f.at);
      if (!f.element.empty())
        row.element = f.element;
      if (!f.otherElement.empty())
        row.other_element = f.otherElement;
      if (f.feature != 0)
        row.feature = SimNamedRef{f.feature, f.featureName};
      if (f.kind == fem::GeometryFinding::Kind::Gap)
        row.through = f.throughMaterial ? "material" : "air";
      out.findings.push_back(std::move(row));
    }
    if (check.gapsSkipped)
      out.gaps_skipped = true;
    if (!check.note.empty())
      out.note = check.note;
    return remote::Answer(out);
  }
  if (m == "clear_sim_storage") {
    const ui::SimStorage gone = ui::ClearSimStorage(state);
    return remote::Answer(SimStored{gone.results, gone.meshes});
  }
  if (m == "add_study") {
    // Optional `kind` sets the analysis type at creation (the doc row always
    // promised it; it used to require a second set_study call). Folding it
    // into the create keeps this one undo step.
    // `type` is what the enum (fem::AnalysisType), the serialization
    // (AnalysisTypeToString) and `list_studies` all call this, and what the
    // other add_ verbs take (add_mate, add_load, add_cam_op, add_relation).
    // This one asked for `kind` and then reported `type` back, so the word
    // you wrote was not the word you read. Both are accepted.
    if (p.contains("subject")) {
      const ui::PartSlot& named = SubjectSlotOf(state, p.at("subject"));
      if (host.sim->Subject().docId != named.id)
        throw std::runtime_error(
            "simulation '" +
            state.parts[*ui::SlotIndexById(state, simSlot)].name +
            "' analyses '" + host.sim->Subject().name + "', not the subject '" +
            named.name + "'");
    }
    fem::AnalysisType type = fem::AnalysisType::Static;
    const bool hasKind = p.contains("kind") || p.contains("type");
    const std::string want = p.contains("type")
                                 ? p.at("type").get<std::string>()
                                 : p.value("kind", std::string{});
    if (hasKind && !fem::AnalysisTypeFromString(want, type))
      throw std::runtime_error("study type '" + want +
                               "' is not one of: " + fem::kAnalysisTypeNames);
    if (hasKind && type == fem::AnalysisType::Topology)
      topoOnly();
    if (type == fem::AnalysisType::Thermal && host.IsAssembly())
      throw std::runtime_error(
          "a thermal study is a part study's: an assembly study does not "
          "solve heat yet (docs/simulation/README.md#not-done)");
    // Read before anything is added: a refused material adds no study.
    const std::optional<fem::StudyMaterial> material =
        p.contains("material") ? StudyMaterialOf(p.at("material"))
                               : std::nullopt;
    // A beam study of a tube frame (docs/simulation/README.md#beam-studies).
    fem::StudyModel model = fem::StudyModel::Solid;
    if (p.contains("model")) {
      const std::string want = p.at("model").get<std::string>();
      if (!fem::StudyModelFromString(want, model))
        throw std::runtime_error("model '" + want +
                                 "' is not one of: " + fem::kStudyModelNames);
      if (const std::string why = fem::StudyModelRefusal(model, type);
          !why.empty())
        throw std::runtime_error(why);
      if (model == fem::StudyModel::Beam && host.IsAssembly())
        throw std::runtime_error(
            "a beam study is a part's: it reads one part's tube members (an "
            "assembly's frame is studied on the part that holds it)");
    }
    const fem::Study* s = &host.Add(p.value("name", std::string{}), type);
    if (material || model != fem::StudyModel::Solid) {
      fem::Study with = *s;
      with.material = material;
      with.model = model;
      host.sim->ReplaceStudy(std::move(with));
      s = host.Find(s->id);
    }
    StudyAdded out;
    out.id = s->id;
    out.name = s->name;
    out.type = fem::AnalysisTypeToString(s->type);
    // Whose study it is: a caller that assumed the part in front sees at
    // once that it was another.
    const auto subjectAt = ui::SlotIndexById(state, host.sim->Subject().docId);
    out.subject = SimNamedRef{host.sim->Subject().docId,
                              subjectAt ? state.parts[*subjectAt].name
                                        : host.sim->Subject().name};
    if (s->IsBeam())
      out.model = "beam";
    if (s->material)
      out.material = StudyMaterialRowOf(*s->material);
    return remote::Answer(out);
  }
  if (m == "remove_study") {
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    host.Remove(id);
    return remote::Answer(SimEdit{});
  }
  if (m == "list_studies") {
    StudyList out;
    for (const fem::Study& s : host.Studies())
      out.studies.push_back(StudyRowOf(host, s));
    return remote::Answer(out);
  }

  // Face-ref decode shared by the study mutation RPCs.
  //
  // An element name already CARRIES its feature id -- "30/face0", "1/b1/f2"
  // -- so demanding `feature_id` beside it made the caller repeat what they
  // had just been handed by list_elements, and getting it wrong read as
  // nlohmann's "key 'feature_id' not found". Take the name alone (as a bare
  // string, or as {element}) and read the id off its prefix; an explicit
  // feature_id still wins.
  // A face is {feature_id, element} — or just the element name, as a bare
  // string or {element}, in which case the body that HAS it is found. The
  // name's own prefix is not the answer: it is the feature that created the
  // element, which after a boolean is not the body's created_by.
  auto studyFaceOf = [](const json& r) {
    if (r.is_string())
      return ElementRef{0, r.get<std::string>()};
    if (!r.is_object() || !r.contains("element"))
      throw std::runtime_error(
          "a face is {feature_id, element}, or just the element name "
          "(list_elements names them) and the body that has it is found");
    return ElementRef{r.contains("feature_id")
                          ? r.at("feature_id").get<uint64_t>()
                          : uint64_t{0},
                      r.at("element").get<std::string>()};
  };
  // Runs one study mutation as one undo step on its simulation: `mutate`
  // applied to a copy, which replaces the study.
  auto modifyStudy = [&](uint64_t id, const std::string& desc,
                         const std::function<void(fem::Study&)>& mutate) {
    host.Modify(id, desc, mutate);
  };

  if (m == "set_study") {
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    modifyStudy(id, "Edit study", [&](fem::Study& s) {
      if (p.contains("name"))
        s.name = p.at("name").get<std::string>();
      (void)ExprParam(p, "mesh_size", s.meshSize); // evaluated at mesh time
      const fem::AnalysisType typeWas = s.type;
      if (p.contains("type") &&
          !fem::AnalysisTypeFromString(p.at("type").get<std::string>(), s.type))
        throw std::runtime_error("analysis type '" +
                                 p.at("type").get<std::string>() +
                                 "' is not one of: " + fem::kAnalysisTypeNames);
      // A beam or a solid model (docs/simulation/README.md#beam-studies):
      // each load the study has must belong on the model it becomes, and a
      // beam study is static.
      if (p.contains("model")) {
        const std::string want = p.at("model").get<std::string>();
        if (!fem::StudyModelFromString(want, s.model))
          throw std::runtime_error("model '" + want +
                                   "' is not one of: " + fem::kStudyModelNames);
        for (const fem::Load& l : s.loads)
          if (const std::string why = fem::LoadModelRefusal(s.model, l);
              !why.empty())
            throw std::runtime_error("load " + std::to_string(l.id) + ": " +
                                     why + " (remove it first)");
        if (s.IsBeam() && host.IsAssembly())
          throw std::runtime_error(
              "a beam study is a part's: it reads one part's tube members");
      }
      if (const std::string why = fem::StudyModelRefusal(s.model, s.type);
          !why.empty())
        throw std::runtime_error(why);
      // A study made buckling takes its own default number of factors
      // unless the call gives one.
      if (s.type == fem::AnalysisType::Buckling &&
          typeWas != fem::AnalysisType::Buckling && !p.contains("num_modes"))
        s.numModes = fem::kBucklingFactorsDefault;
      if (s.type == fem::AnalysisType::Topology && host.IsAssembly())
        topoOnly();
      // Which program solves it (docs/simulation/README.md#calculix), after
      // `type`, so one call can set both; a pair that does not go together
      // is refused whichever key moved.
      if (p.contains("solver")) {
        const std::string want = p.at("solver").get<std::string>();
        if (!fem::SolverFromString(want, s.solver))
          throw std::runtime_error("solver '" + want +
                                   "' is not one of: " + fem::kSolverNames);
      }
      if (const std::string why = fem::SolverRefusal(s.solver, s.type);
          !why.empty())
        throw std::runtime_error(
            why + (p.contains("solver")
                       ? std::string()
                       : "; this study's solver is calculix, so set solver: "
                         "auto in the same call"));
      if (p.contains("converge")) {
        const fem::ConvergeMode mode = ConvergeOf(p.at("converge"));
        if (!Converges(s.type))
          throw std::runtime_error(
              std::string("converge applies to a static, buckling or "
                          "thermal study, and this one is ") +
              fem::AnalysisTypeToString(s.type) +
              "; set type: static (in this call or before it)");
        s.converge = mode;
      }
      // Assembly studies (S1): who takes part, and how. The whole list at
      // once — a role table is one statement, not a sequence of edits.
      if (p.contains("participants"))
        s.participants = ParticipantsOf(host.asmDoc, p.at("participants"));
      // A modal study's alone: on another the save drops it, and the reader
      // refuses it in a file, so it is refused here, where it is said.
      // After `type`, so one call can make a study modal and size it.
      if (p.contains("num_modes")) {
        if (s.type != fem::AnalysisType::Modal &&
            s.type != fem::AnalysisType::Buckling)
          throw std::runtime_error(
              std::string("num_modes applies to a modal study (its "
                          "frequencies) or a buckling one (its factors), and "
                          "this one is ") +
              fem::AnalysisTypeToString(s.type) +
              "; set type: modal or buckling (in this call or before it)");
        const int n = IntParam(p.at("num_modes"), "num_modes");
        if (n < 1)
          throw std::runtime_error("num_modes is at least 1");
        s.numModes = n;
      }
      // Free-free (docs/simulation/README.md#free-free-modes): a modal
      // study's, after `type`. A study with supports is refused, not
      // stripped of them, and a free study made another type is refused
      // until the same call says free: false.
      if (p.contains("free")) {
        if (!p.at("free").is_boolean())
          throw std::runtime_error("free is true or false");
        s.freeFree = p.at("free").get<bool>();
      }
      if (const std::string why = fem::FreeFreeRefusal(s); !why.empty())
        throw std::runtime_error(
            why + (p.contains("free") || s.type == fem::AnalysisType::Modal
                       ? std::string()
                       : "; this study is free-free, so set free: false in "
                         "the same call"));
      // What the stored result keeps (docs/simulation/README.md
      // #a-full-result).
      if (p.contains("keep")) {
        const std::string k =
            p.at("keep").is_string() ? p.at("keep").get<std::string>() : "";
        if (!fem::KeepModeFromString(k, s.keep))
          throw std::runtime_error("keep " + p.at("keep").dump() +
                                   " is not one of: " + fem::kKeepModeNames);
      }
      if (s.keep != fem::KeepMode::Surface &&
          s.type == fem::AnalysisType::Topology)
        throw std::runtime_error(
            "keep applies to a static, modal, buckling or thermal study; a "
            "topology result keeps its whole mesh already" +
            std::string(p.contains("keep") ? ""
                                           : " (set keep: surface in the "
                                             "same call)"));
      if (p.contains("gravity")) {
        s.gravity = remote::Vec3Param(p.at("gravity"), "gravity");
      }
      // Topology parameters (expression-or-literal, like mesh size). A
      // topology study's alone, as num_modes is a modal one's: on another
      // the save drops them and the reader refuses them in a file, so they
      // are refused here, after `type`.
      for (const char* k :
           {"volume_fraction", "volume_fraction_expr", "filter_radius",
            "filter_radius_expr", "max_iterations"})
        if (p.contains(k) && s.type != fem::AnalysisType::Topology)
          throw std::runtime_error(
              std::string(k) +
              " applies to a topology study, and this one "
              "is " +
              fem::AnalysisTypeToString(s.type) +
              "; set type: topology (in this call or before it)");
      // What a beam study holds its members to
      // (docs/simulation/README.md#what-a-case-allows); 0 = the members'
      // own yield, and a factor of 1.
      const SymbolTable limitSymbols =
          doc != nullptr ? doc->Symbols() : SymbolTable{};
      (void)ExprParam(p, "allowable_mpa", s.limits.allowableMPa, limitSymbols);
      (void)ExprParam(p, "buckling_safety_factor", s.limits.bucklingSafety,
                      limitSymbols);
      (void)ExprParam(p, "volume_fraction", s.volumeFraction);
      (void)ExprParam(p, "filter_radius", s.filterRadius);
      if (p.contains("max_iterations"))
        s.maxIterations = IntParam(p.at("max_iterations"), "max_iterations");
      if (p.contains("load_cases")) {
        const json& list = p.at("load_cases");
        if (!list.is_array())
          throw std::runtime_error(
              "load_cases is a list of {name, weight?, allowable_mpa?, "
              "buckling_safety_factor?} -- the whole list");
        std::vector<fem::LoadCase> cases;
        for (const json& cj : list) {
          if (!cj.is_object() || !cj.contains("name") ||
              !cj.at("name").is_string())
            throw std::runtime_error(
                "each load case is {name, weight?, allowable_mpa?, "
                "buckling_safety_factor?}");
          for (const auto& [key, v] : cj.items()) {
            static constexpr const char* kCaseKeys[] = {
                "name", "weight", "allowable_mpa", "buckling_safety_factor"};
            const std::string base =
                key.ends_with("_expr") ? key.substr(0, key.size() - 5) : key;
            if (key == "name_expr" ||
                std::none_of(std::begin(kCaseKeys), std::end(kCaseKeys),
                             [&](const char* k) { return base == k; }))
              throw std::runtime_error(
                  "a load case does not take `" + key +
                  "`: it takes name, weight, allowable_mpa and "
                  "buckling_safety_factor (each number with an _expr)");
          }
          fem::LoadCase c;
          c.name = cj.at("name").get<std::string>();
          if (c.name.empty())
            throw std::runtime_error("a load case needs a name");
          for (const fem::LoadCase& have : cases)
            if (have.name == c.name)
              throw std::runtime_error("load case '" + c.name +
                                       "' is listed twice");
          (void)ReadExprParam(cj, "weight", c.weight);
          if (c.weight.expr.empty() && !(c.weight > 0.0))
            throw std::runtime_error("load case '" + c.name +
                                     "': weight must be positive");
          for (const auto& [key, v] :
               {std::pair{"allowable_mpa", &c.limits.allowableMPa},
                std::pair{"buckling_safety_factor",
                          &c.limits.bucklingSafety}}) {
            std::string why;
            if (ReadExprParam(cj, key, *v) && v->Bound() &&
                !EvaluateSlot(ExprSlot(*v, ExprQuantity::Other, key),
                              limitSymbols, &why))
              throw std::runtime_error("load case '" + c.name + "': " + key +
                                       "_expr '" + v->expr + "': " + why);
          }
          cases.push_back(std::move(c));
        }
        if (!cases.empty() && host.IsAssembly())
          throw std::runtime_error(
              "load cases are a part study's (static or topology)");
        if (!cases.empty() && s.type == fem::AnalysisType::Modal)
          throw std::runtime_error("a modal study has no loads to put in "
                                   "load cases");
        if (!cases.empty() && s.type == fem::AnalysisType::Buckling)
          throw std::runtime_error(
              "a buckling factor scales ONE load set, so a buckling study "
              "takes no load cases: make a buckling study for each way the "
              "part is loaded");
        // A load may not be left naming a case that is gone.
        for (const fem::Load& l : s.loads) {
          if (l.loadCase.empty())
            continue;
          bool found = false;
          for (const fem::LoadCase& c : cases)
            found = found || c.name == l.loadCase;
          if (!found)
            throw std::runtime_error(
                "load " + std::to_string(l.id) + " is in load case '" +
                l.loadCase +
                "', which the new list drops: remove or re-add that load "
                "first");
        }
        s.loadCases = std::move(cases);
      }
      if (const std::string why = fem::BeamLimitsRefusal(s); !why.empty())
        throw std::runtime_error(why);
      if (p.contains("shape_from")) {
        const json& v = p.at("shape_from");
        if (v.is_null() || (v.is_number() && v.get<double>() == 0)) {
          s.shapeFrom = fem::ShapeSource{};
        } else {
          if (!v.is_object() || !v.contains("study"))
            throw std::runtime_error(
                "shape_from is {study, threshold?} or {study, whole: true}, "
                "or null to mesh the body again");
          if (host.IsAssembly())
            throw std::runtime_error(
                "shape_from is a part study's: a topology result is a part's");
          if (s.type != fem::AnalysisType::Static)
            throw std::runtime_error(
                "only a static study takes its shape from a topology result");
          fem::ShapeSource src;
          src.study = v.at("study").get<uint64_t>();
          const fem::Study* topo = host.sim->FindStudy(src.study);
          if (topo == nullptr || topo->type != fem::AnalysisType::Topology)
            throw std::runtime_error("shape_from: study " +
                                     std::to_string(src.study) +
                                     " is not a topology study of this part");
          src.whole = v.value("whole", false);
          src.threshold = v.value("threshold", 0.0);
          if (src.threshold < 0.0 || src.threshold >= 1.0)
            throw std::runtime_error(
                "shape_from threshold must be in [0, 1) (0 = the "
                "volume-matched level)");
          if (src.whole && src.threshold != 0.0)
            throw std::runtime_error(
                "shape_from: whole takes every tet, so it takes no threshold");
          s.shapeFrom = src;
        }
      }
      // Solved past linear (docs/simulation/README.md#nonlinear-static),
      // and checked against everything else this call left the study with.
      if (p.contains("nonlinear"))
        s.nonlinear = NonlinearOf(p.at("nonlinear"));
      if (const std::string why = fem::ContactRefusal(s); !why.empty())
        throw std::runtime_error(
            why + (p.contains("nonlinear") || !s.nonlinear.On()
                       ? std::string()
                       : "; this study is nonlinear, so set nonlinear: null "
                         "in the same call to make it linear"));
      // Thermal expansion under a temperature field
      // (docs/simulation/README.md#the-thermal-load-on-a-static-study).
      if (p.contains("thermal_load"))
        s.thermalLoad = ThermalLoadOf(p.at("thermal_load"),
                                      host.IsAssembly() ? nullptr : host.sim,
                                      s.id, host.Symbols());
      // The study's own material
      // (docs/simulation/README.md#a-study-states-its-own-material).
      if (p.contains("material"))
        s.material = StudyMaterialOf(p.at("material"));
      if (host.IsAssembly())
        if (const std::string why = fem::AssemblyThermalRefusal(s);
            !why.empty())
          throw std::runtime_error(why);
      if (const std::string why = fem::ThermalRefusal(s); !why.empty())
        throw std::runtime_error(why);
    });
    // The participants are the simulation's, one table for its studies: a
    // change to them is every study's, and the reply says whose.
    StudyEdited out;
    if (p.contains("participants") && host.IsAssembly()) {
      auto& shared = out.participants_shared_with.emplace();
      for (const fem::Study& other : host.Studies())
        if (other.id != id)
          shared.push_back(other.id);
    }
    return remote::Answer(out);
  }
  if (m == "add_keep_face" || m == "remove_keep_face") {
    // Topology keep-faces: frozen solid so bolt bosses / bearing seats survive
    // the optimization. params: {study, face:{feature_id, element}}
    const uint64_t id = p.at("study").get<uint64_t>();
    const ElementRef face = studyFaceOf(p.at("face"));
    if (m == "add_keep_face") {
      modifyStudy(id, "Add keep face",
                  [&](fem::Study& s) { s.keepFaces.push_back(face); });
    } else {
      modifyStudy(id, "Remove keep face", [&](fem::Study& s) {
        s.keepFaces.erase(std::remove_if(s.keepFaces.begin(), s.keepFaces.end(),
                                         [&](const ElementRef& f) {
                                           return f.featureId ==
                                                      face.featureId &&
                                                  f.name == face.name;
                                         }),
                          s.keepFaces.end());
      });
    }
    return remote::Answer(SimEdit{});
  }
  // A topology study's keep-outs (docs/topopt/README.md#keep-outs).
  const auto keepOutStudy = [&](uint64_t id) {
    topoOnly();
    if (host.Require(id).type != fem::AnalysisType::Topology)
      throw std::runtime_error("keep-outs belong to a topology study");
  };
  if (m == "remove_keep_out") {
    const uint64_t id = p.at("study").get<uint64_t>();
    keepOutStudy(id);
    const int index = IntParam(p.at("index"), "index");
    modifyStudy(id, "Remove keep-out", [&](fem::Study& s) {
      if (index < 0 || index >= static_cast<int>(s.keepOuts.size()))
        throw std::runtime_error("keep-out index " + std::to_string(index) +
                                 " is out of range; the study has " +
                                 std::to_string(s.keepOuts.size()));
      s.keepOuts.erase(s.keepOuts.begin() + index);
    });
    return remote::Answer(SimEdit{});
  }
  if (m == "add_keep_out") {
    const uint64_t id = p.at("study").get<uint64_t>();
    keepOutStudy(id);
    fem::KeepOut k;
    if (p.contains("body")) {
      if (p.contains("box_min") || p.contains("box_max"))
        throw std::runtime_error(
            "a keep-out is a body OR a box (box_min, box_max), not both");
      k.body = p.at("body").get<std::string>();
      if (doc == nullptr)
        throw std::runtime_error("add_keep_out: a keep-out body is a part's; "
                                 "this simulation analyses an assembly");
      std::string names;
      bool found = false;
      for (const Body& b : doc->GetBodies()) {
        names += (names.empty() ? "'" : ", '") + b.name + "'";
        found = found || b.name == k.body;
      }
      if (!found)
        throw std::runtime_error(
            "add_keep_out: the part has no body '" + k.body + "' (it has " +
            names +
            "); a neighbour's geometry arrives as a Derived reference body");
    } else if (p.contains("box_min") && p.contains("box_max")) {
      const auto vec = [&](const char* key) {
        const json& v = p.at(key);
        if (!v.is_array() || v.size() != 3)
          throw std::runtime_error(std::string(key) +
                                   " is a point [x, y, z] in millimetres");
        return glm::dvec3(v.at(0).get<double>(), v.at(1).get<double>(),
                          v.at(2).get<double>());
      };
      k.boxMin = vec("box_min");
      k.boxMax = vec("box_max");
      if (!(k.boxMax.x > k.boxMin.x && k.boxMax.y > k.boxMin.y &&
            k.boxMax.z > k.boxMin.z))
        throw std::runtime_error(
            "add_keep_out: box_max must exceed box_min on every axis");
    } else {
      throw std::runtime_error(
          "add_keep_out takes {study, body} or {study, box_min, box_max}");
    }
    size_t index = 0;
    modifyStudy(id, "Add keep-out", [&](fem::Study& s) {
      index = s.keepOuts.size();
      s.keepOuts.push_back(k);
    });
    StudyKeepOutAdded out;
    out.index = index;
    return remote::Answer(out);
  }
  if (m == "check_topology") {
    // rpc-params: study, threshold, recompute, outlive_client
    return remote::Answer(CheckTopology(state, host, p));
  }
  if (m == "export_study_inp") {
    // rpc-params: id, study, path, body, case
    return remote::Answer(ExportStudyInp(state, host, p));
  }
  if (m == "sample_study") {
    // rpc-params: id, study, at_mm, case, surface
    return remote::Answer(SampleStudy(state, host, p));
  }
  // A face a feature suppressed for the analysis made is not in the shape
  // the study solves (docs/simulation/README.md#the-geometry-step): a load
  // there is refused naming the feature, as the run would refuse it.
  const auto refuseSuppressedFace = [&](const fem::Load& l) {
    if (l.face.name.empty() || host.sim->Geometry().suppressed.empty())
      return;
    uint64_t document = 0;
    const Document* part = host.part;
    if (l.occurrenceId != 0 && host.asmDoc != nullptr)
      if (const Occurrence* occ = host.asmDoc->FindById(l.occurrenceId)) {
        document = occ->partId;
        part = ui::OccurrencePartDoc(state, *occ);
      }
    const std::vector<uint64_t> ids =
        host.sim->Geometry().SuppressedIn(document);
    if (part == nullptr || ids.empty())
      return;
    fem::Study one;
    one.loads.push_back(l);
    std::string why;
    if (!fem::StudyForAnalysis(*part, one, ids, &why))
      throw std::runtime_error(why);
  };
  if (m == "add_refinement") {
    fem::Refinement r;
    r.face = studyFaceOf(p.at("face"));
    if (p.contains("occurrence"))
      r.occurrenceId = host.OccurrenceOf(p.at("occurrence"), "refinement").id;
    else if (host.IsAssembly())
      throw std::runtime_error(
          "a refinement on an assembly study says whose face: pass "
          "occurrence (id or name)");
    if (!ExprParam(p, "size", r.size))
      throw std::runtime_error(
          "add_refinement needs size: mm, or an expression (size_expr)");
    if (!(r.size.value > 0.0) || !std::isfinite(r.size.value))
      throw std::runtime_error("a refinement's size is an element size "
                               "above 0 mm; got " +
                               std::to_string(r.size.value));
    {
      fem::Load at; // read through the suppressed features as a load is
      at.type = fem::LoadType::Fixed;
      at.face = r.face;
      at.occurrenceId = r.occurrenceId;
      refuseSuppressedFace(at);
    }
    // On a study, its own (it then meshes apart); without one, the
    // simulation's mesh, which every study that sets none shares. One a
    // face, as the toolbar's Refine keeps it: a face refined already takes
    // the size given.
    const auto same = [&](const fem::Refinement& x) {
      return x.face.featureId == r.face.featureId &&
             x.face.name == r.face.name && x.occurrenceId == r.occurrenceId;
    };
    if (p.contains("study")) {
      const uint64_t id = p.at("study").get<uint64_t>();
      modifyStudy(id, "Add refinement", [&](fem::Study& s) {
        std::erase_if(s.refinements, same);
        s.refinements.push_back(r);
      });
    } else {
      fem::SimMesh mesh = host.sim->Mesh();
      std::erase_if(mesh.refinements, same);
      mesh.refinements.push_back(r);
      host.sim->SetMesh(std::move(mesh));
    }
    return remote::Answer(SimEdit{});
  }
  if (m == "remove_refinement") {
    const ElementRef face = studyFaceOf(p.at("face"));
    const auto matches = [&](const fem::Refinement& r) {
      return (face.featureId == 0 || r.face.featureId == face.featureId) &&
             r.face.name == face.name;
    };
    if (p.contains("study")) {
      const uint64_t id = p.at("study").get<uint64_t>();
      modifyStudy(id, "Remove refinement", [&](fem::Study& s) {
        std::erase_if(s.refinements, matches);
      });
    } else {
      fem::SimMesh mesh = host.sim->Mesh();
      if (std::erase_if(mesh.refinements, matches) == 0)
        throw std::runtime_error("the simulation's mesh has no refinement on "
                                 "'" +
                                 face.name + "'");
      host.sim->SetMesh(std::move(mesh));
    }
    return remote::Answer(SimEdit{});
  }
  // One load case per reaction case, with a mate_reaction load for every
  // mate that carries the study's part in it
  // (docs/simulation/README.md#a-load-from-a-reaction-case).
  if (m == "load_cases_from_reactions") {
    const uint64_t id = p.at("study").get<uint64_t>();
    if (host.part == nullptr)
      throw std::runtime_error(
          "load_cases_from_reactions is a part simulation's: on an "
          "assembly's simulation the parts' own neighbours carry the load "
          "across each joint");
    const fem::Study& st = host.Require(id);
    if (st.type != fem::AnalysisType::Static)
      throw std::runtime_error(
          std::string("a mate_reaction load is a static study's; this "
                      "study is ") +
          fem::AnalysisTypeToString(st.type));
    const ReactionSource src =
        ReactionSourceOf(state, p.at("assembly"), nullptr);
    const AssemblyDocument& asmDoc = *src.asmDoc;
    const bool join = p.contains("join") && p.at("join").get<bool>();
    // Which cases: every one, or those named.
    std::vector<const ReactionCase*> cases;
    if (p.contains("cases")) {
      const json& list = p.at("cases");
      if (!list.is_array() || list.empty())
        throw std::runtime_error("cases is a list of reaction cases (names "
                                 "or ids), one or more; omit it for every "
                                 "case");
      for (const json& c : list) {
        const ReactionCase* rc =
            ReactionSourceOf(state, p.at("assembly"), &c).reactionCase;
        for (const ReactionCase* have : cases)
          if (have == rc)
            throw std::runtime_error("reaction case '" + rc->name +
                                     "' is listed twice");
        cases.push_back(rc);
      }
    } else {
      for (const ReactionCase& c : asmDoc.GetReactionCases())
        cases.push_back(&c);
      if (cases.empty())
        throw std::runtime_error("the assembly has no reaction cases "
                                 "(add_reaction_case)");
    }
    // Which placement of the part: the one there is, or the one named.
    const uint64_t partId = host.sim->Subject().docId;
    const Occurrence* occ = nullptr;
    if (p.contains("occurrence")) {
      const json& o = p.at("occurrence");
      for (const Occurrence& have : asmDoc.GetOccurrences())
        if ((o.is_string() && have.name == o.get<std::string>()) ||
            (o.is_number_unsigned() && have.id == o.get<uint64_t>()))
          occ = &have;
      if (occ == nullptr)
        throw std::runtime_error("the assembly has no occurrence " + o.dump());
      if (occ->refKind != OccurrenceRef::Part || occ->partId != partId)
        throw std::runtime_error("occurrence '" + occ->name +
                                 "' does not place the study's part");
    } else {
      std::string names;
      for (const Occurrence& have : asmDoc.GetOccurrences())
        if (have.refKind == OccurrenceRef::Part && have.partId == partId) {
          names += (names.empty() ? "'" : ", '") + have.name + "'";
          if (occ != nullptr)
            throw std::runtime_error(
                "the assembly places the study's part more than once (" +
                names + ", ...): name the `occurrence` whose loads it takes");
          occ = &have;
        }
      if (occ == nullptr)
        throw std::runtime_error(
            "the assembly does not place the study's part at its top level");
    }
    // Its mates, each with the side it is on.
    std::vector<std::pair<uint64_t, char>> mates;
    for (const Mate& mt : asmDoc.GetMates()) {
      const bool onA = mt.a.occurrenceId == occ->id && mt.a.innerPath.empty();
      const bool onB = mt.b.occurrenceId == occ->id && mt.b.innerPath.empty();
      if (onA != onB)
        mates.push_back({mt.id, onA ? 'a' : 'b'});
    }
    if (mates.empty())
      throw std::runtime_error("occurrence '" + occ->name +
                               "' is in no mate: nothing carries a load to "
                               "it");
    // Every load read now: refused before anything changes.
    LoadCasesFromReactions out;
    std::vector<fem::LoadCase> newCases;
    std::vector<fem::Load> loads;
    for (const ReactionCase* rc : cases) {
      if (st.FindLoadCase(rc->name) >= 0) {
        if (!join)
          throw std::runtime_error(
              "the study has a load case '" + rc->name +
              "' already (join: true adds these loads to it)");
        out.joined.push_back(rc->name);
      } else {
        fem::LoadCase lc;
        lc.name = rc->name;
        newCases.push_back(lc);
      }
      std::string why;
      const auto solved = ui::SolvedReactionCase(state, asmDoc, *rc, &why);
      if (!solved)
        throw std::runtime_error("reaction case '" + rc->name +
                                 "' does not solve: " + why);
      for (const auto& [mateId, side] : mates) {
        // A mate between two fixed occurrences carries what the statics
        // cannot know: it is left out, and the answer says so.
        if (reactions::JointOf(*solved, mateId) < 0) {
          const std::string name = asmDoc.FindMateById(mateId)->name;
          if (std::find(out.skipped.begin(), out.skipped.end(), name) ==
              out.skipped.end())
            out.skipped.push_back(name);
          continue;
        }
        fem::Load l;
        l.type = fem::LoadType::MateReaction;
        l.reaction = {src.assembly, rc->id, mateId, side};
        l.loadCase = rc->name;
        // A load reading this already would count the mate twice.
        for (const fem::Load& have : st.loads)
          if (have.type == fem::LoadType::MateReaction &&
              have.reaction.assembly == src.assembly &&
              have.reaction.reactionCase == rc->id &&
              have.reaction.mate == mateId && have.loadCase == rc->name)
            throw std::runtime_error(
                "load " + std::to_string(have.id) + " of case '" + rc->name +
                "' reads mate '" + asmDoc.FindMateById(mateId)->name +
                "' of this reaction case already");
        const fem::ReactionOnPart r =
            ui::ReactionOnPartFor(state, l.reaction, partId);
        if (!r.error.empty())
          throw std::runtime_error("reaction case '" + rc->name +
                                   "': " + r.error);
        if (!st.IsBeam() && r.face.name.empty())
          throw std::runtime_error(
              "mate '" + r.mateName +
              "' is anchored on the part by a Frame, the origin or a "
              "pattern, not a face: add its load by hand, naming the face "
              "(add_load type: mate_reaction, face)");
        loads.push_back(std::move(l));
      }
    }
    if (st.loadCases.empty()) {
      // A study with loads outside any case would have them refused.
      for (const fem::Load& l : st.loads)
        if (!fem::IsSupport(l.type) && l.type != fem::LoadType::Preload)
          throw std::runtime_error(
              "load " + std::to_string(l.id) +
              " is in no load case: a study with load cases puts every load "
              "in one (add_load case), so move it first or start from a "
              "study with supports only");
    }
    if (loads.empty())
      throw std::runtime_error("occurrence '" + occ->name +
                               "' is fixed, and so is every part it is "
                               "mated to: the statics knows no load on it");
    for (fem::Load& l : loads) {
      l.id = host.AllocateId();
      out.loads.push_back(l.id);
    }
    modifyStudy(id, "Load cases from reactions", [&](fem::Study& s) {
      for (fem::LoadCase& c : newCases)
        s.loadCases.push_back(c);
      for (fem::Load& l : loads)
        s.loads.push_back(l);
    });
    for (const fem::LoadCase& c : newCases)
      out.cases.push_back(c.name);
    out.occurrence = occ->name;
    return remote::Answer(out);
  }
  if (m == "add_load") {
    const uint64_t id = p.at("study").get<uint64_t>();
    fem::Load l;
    l.id = host.AllocateId();
    // The part a load's face, body or frame is read on: the subject part,
    // or on an assembly the part of the occurrence the call names.
    const auto paramPart = [&]() -> const Document& {
      if (doc != nullptr)
        return *doc;
      if (!p.contains("occurrence"))
        throw std::runtime_error(
            "a load on an assembly study says whose face: pass occurrence "
            "(id or name)");
      const Occurrence& occ =
          host.OccurrenceOf(p.at("occurrence"), "occurrence");
      l.occurrenceId = occ.id;
      const Document* d = ui::OccurrencePartDoc(state, occ);
      if (d == nullptr)
        throw std::runtime_error("occurrence " + occ.name +
                                 " refers to no part in this project");
      return *d;
    };
    if (!fem::LoadTypeFromString(p.at("type").get<std::string>(), l.type))
      throw std::runtime_error("unknown load type '" +
                               p.at("type").get<std::string>() +
                               "' (accepted: " + fem::kLoadTypeNames + ")");
    // A load from an assembly's reaction case
    // (docs/simulation/README.md#a-load-from-a-reaction-case).
    if (l.type == fem::LoadType::MateReaction) {
      // rpc-params: assembly, reaction_case, mate, side, face, case, region
      for (const char* key :
           {"magnitude", "magnitude_expr", "direction", "force_n",
            "force_n_expr", "torque_nmm", "point_mm", "points_mm", "joint",
            "link", "moment_n_mm", "moment_nmm", "axis_origin_mm", "axis_dir",
            "occurrence", "contact_with", "fix_rotation", "friction", "hold"})
        if (p.contains(key))
          throw std::runtime_error(
              std::string("a mate_reaction load takes its force, moment and "
                          "point from the reaction case: it does not take `") +
              key + "`");
      if (host.part == nullptr)
        throw std::runtime_error(
            "a mate_reaction load is a part simulation's: on an assembly's "
            "simulation the parts' own neighbours carry the load across "
            "each joint");
      const fem::Study& st = host.Require(id);
      if (st.type != fem::AnalysisType::Static)
        throw std::runtime_error(
            std::string("a mate_reaction load is a static study's; this "
                        "study is ") +
            fem::AnalysisTypeToString(st.type));
      const auto caseArg = p.at("reaction_case");
      const ReactionSource src =
          ReactionSourceOf(state, p.at("assembly"), &caseArg);
      l.reaction.assembly = src.assembly;
      l.reaction.reactionCase = src.reactionCase->id;
      l.reaction.mate = MateNamed(*src.asmDoc, p.at("mate")).id;
      if (p.contains("side")) {
        const json& sd = p.at("side");
        if (!sd.is_string() ||
            (sd.get<std::string>() != "a" && sd.get<std::string>() != "b"))
          throw std::runtime_error("side is 'a' or 'b', the mate's side "
                                   "whose part the load is on; got " +
                                   sd.dump());
        l.reaction.side = sd.get<std::string>()[0];
      }
      if (st.IsBeam()) {
        if (p.contains("face") || p.contains("region"))
          throw std::runtime_error(
              "a mate_reaction load on a beam study acts at the joint "
              "point, linked to the nearest member: it takes no face or "
              "region");
      } else {
        if (p.contains("face")) {
          l.face = studyFaceOf(p.at("face"));
          fem::ResolvedFace rf;
          std::string why;
          if (!fem::ResolveFace(*host.part, l.face, "load", rf, &why))
            throw std::runtime_error(why);
        }
        if (p.contains("region"))
          l.region = DocumentIO::LoadRegionFromJson(p.at("region"), "add_load");
      }
      if (p.contains("case")) {
        l.loadCase = p.at("case").get<std::string>();
        if (st.FindLoadCase(l.loadCase) < 0) {
          std::vector<std::string> names;
          for (const fem::LoadCase& c : st.loadCases)
            names.push_back(c.name);
          CaseIndex(names, p.at("case")); // refuses, naming the cases
        }
      }
      // What the run will read, read now: refused before anything changes.
      const fem::ReactionOnPart r =
          ui::ReactionOnPartFor(state, l.reaction, host.sim->Subject().docId);
      if (!r.error.empty())
        throw std::runtime_error(r.error);
      if (!st.IsBeam() && l.face.name.empty() && r.face.name.empty())
        throw std::runtime_error(
            "mate '" + r.mateName +
            "' is anchored on the part by a Frame, the origin or a pattern, "
            "not a face, so the load has no face to land on: name one "
            "(`face`)");
      if (const std::string why = fem::LoadModelRefusal(st.model, l);
          !why.empty())
        throw std::runtime_error(why);
      if (!st.IsBeam())
        refuseSuppressedFace(l);
      modifyStudy(id, "Add load", [&](fem::Study& s) { s.loads.push_back(l); });
      return remote::Answer(StudyLoadAddedOf(l.id));
    }
    // A screw's preload (docs/simulation/README.md#bolt-preload): anchored
    // on the screw, its preload stated or its tightening's.
    if (l.type == fem::LoadType::Preload) {
      // rpc-params: fastener, preload_n, preload_n_expr
      for (const char* key : {"magnitude",      "magnitude_expr",
                              "direction",      "force_n",
                              "force_n_expr",   "torque_nmm",
                              "point_mm",       "points_mm",
                              "joint",          "link",
                              "moment_n_mm",    "moment_nmm",
                              "axis_origin_mm", "axis_dir",
                              "occurrence",     "contact_with",
                              "fix_rotation",   "friction",
                              "hold",           "face",
                              "region",         "case"})
        if (p.contains(key))
          throw std::runtime_error(
              std::string("a preload is anchored on its screw (`fastener`) "
                          "and takes `preload_n` (N; left out, the screw's "
                          "own tightening), in every load case: it does not "
                          "take `") +
              key + "`");
      if (!host.IsAssembly())
        throw std::runtime_error(
            "a preload tightens a screw placed in an assembly across the "
            "parts it clamps: it is an assembly simulation's "
            "(docs/simulation/README.md#bolt-preload)");
      if (!p.contains("fastener"))
        throw std::runtime_error(
            "a preload names its screw: `fastener` (occurrence id or name)");
      const Occurrence& screw = host.OccurrenceOf(p.at("fastener"), "fastener");
      l.occurrenceId = screw.id;
      if (ExprParam(p, "preload_n", l.magnitude, host.Symbols()) &&
          !(std::isfinite(l.magnitude.value) && l.magnitude.value > 0.0))
        throw std::runtime_error("preload_n is a tension over 0 N; left out, "
                                 "the preload is the screw's own tightening");
      fem::Study with = host.Shown(host.Require(id));
      with.loads.push_back(l);
      // What the run will read, read now: refused before anything changes.
      if (const std::string why =
              ui::PreloadAddRefusal(state, *host.sim, with, screw.id);
          !why.empty())
        throw std::runtime_error(why);
      modifyStudy(id, "Add preload",
                  [&](fem::Study& s) { s.loads.push_back(l); });
      return remote::Answer(StudyLoadAddedOf(l.id));
    }
    for (const char* key : {"fastener", "preload_n", "preload_n_expr"})
      if (p.contains(key))
        throw std::runtime_error(std::string("`") + key +
                                 "` is a preload's (type: preload), not a " +
                                 fem::LoadTypeToString(l.type) + "'s");
    // A thermal study's load (docs/simulation/README.md#thermal): its own
    // keys, each in the unit its name says, and nothing a structural load
    // takes.
    static constexpr const char* kThermalKeys[] = {
        "temperature_c", "power_w",   "flux_w_m2",
        "film_w_m2k",    "ambient_c", "body"};
    if (fem::IsThermalLoad(l.type)) {
      // rpc-params: ambient_c, film_w_m2k, flux_w_m2, power_w, temperature_c
      for (const char* key :
           {"magnitude", "direction", "torque_nmm", "force_n", "point_mm",
            "axis_origin_mm", "axis_dir", "fix_rotation", "friction", "case",
            "contact_with"})
        if (p.contains(key))
          throw std::runtime_error(
              std::string("a ") + fem::LoadTypeToString(l.type) +
              " load does not take `" + key + "`: it takes " +
              (l.type == fem::LoadType::Temperature ? "temperature_c"
               : l.type == fem::LoadType::HeatFlux  ? "power_w or flux_w_m2"
               : l.type == fem::LoadType::Convection
                   ? "film_w_m2k and ambient_c"
                   : "power_w and body"));
      const auto number = [&](const char* key, double& into) {
        if (!p.contains(key))
          return;
        if (!p.at(key).is_number())
          throw std::runtime_error(std::string("`") + key + "` is a number");
        into = p.at(key).get<double>();
      };
      const auto only = [&](const char* key, fem::LoadType a, fem::LoadType b) {
        if (p.contains(key) && l.type != a && l.type != b)
          throw std::runtime_error(
              std::string("`") + key + "` is a " + fem::LoadTypeToString(a) +
              (a != b ? std::string(" or ") + fem::LoadTypeToString(b) : "") +
              " load's, not a " + fem::LoadTypeToString(l.type) + "'s");
      };
      using LT = fem::LoadType;
      only("temperature_c", LT::Temperature, LT::Temperature);
      only("power_w", LT::HeatFlux, LT::HeatGeneration);
      only("flux_w_m2", LT::HeatFlux, LT::HeatFlux);
      only("film_w_m2k", LT::Convection, LT::Convection);
      only("ambient_c", LT::Convection, LT::Convection);
      only("body", LT::HeatGeneration, LT::HeatGeneration);
      number("temperature_c", l.temperatureC);
      number("power_w", l.powerW);
      number("flux_w_m2", l.fluxWm2);
      number("film_w_m2k", l.filmWm2K);
      number("ambient_c", l.ambientC);
      if (l.type == LT::HeatGeneration) {
        if (p.contains("face") || p.contains("region"))
          throw std::runtime_error(
              "a heat_generation heats a whole body, named by `body`; it "
              "takes no face or region");
        if (!p.contains("body") || !p.at("body").is_string())
          throw std::runtime_error(
              "a heat_generation names the body it heats: `body`, its name");
        l.body = p.at("body").get<std::string>();
        std::string names;
        bool found = false;
        for (const Body& b : paramPart().GetBodies()) {
          if (b.reference)
            continue;
          names += (names.empty() ? "'" : ", '") + b.name + "'";
          found = found || b.name == l.body;
        }
        if (!found)
          throw std::runtime_error("the part has no body '" + l.body +
                                   "' (it has " + names + ")");
      } else {
        l.face = studyFaceOf(p.at("face"));
        fem::ResolvedFace rf;
        std::string why;
        if (!fem::ResolveFace(paramPart(), l.face, "load", rf, &why))
          throw std::runtime_error(why);
        if (p.contains("region"))
          l.region = DocumentIO::LoadRegionFromJson(p.at("region"), "add_load");
      }
      if (const std::string why = fem::ThermalLoadRefusal(l); !why.empty())
        throw std::runtime_error(why);
      fem::Study with = host.Require(id);
      with.loads.push_back(l);
      if (const std::string why = fem::ThermalRefusal(with); !why.empty())
        throw std::runtime_error(why);
      refuseSuppressedFace(l);
      modifyStudy(id, "Add load", [&](fem::Study& s) { s.loads.push_back(l); });
      return remote::Answer(StudyLoadAddedOf(l.id));
    }
    for (const char* key : kThermalKeys)
      if (p.contains(key))
        throw std::runtime_error(std::string("`") + key +
                                 "` is a thermal load's (" +
                                 fem::kThermalLoadTypeNames + "), not a " +
                                 fem::LoadTypeToString(l.type) + "'s");
    // A beam study's load sits at a point on the frame
    // (docs/simulation/README.md#beam-studies).
    if (host.Require(id).IsBeam()) {
      // rpc-params: force_n, joint, link, moment_nmm, point_mm, points_mm
      remote::ReadBeamLoad(p, l, paramPart(), host.Require(id), host.Symbols());
      modifyStudy(id, "Add load", [&](fem::Study& s) { s.loads.push_back(l); });
      return remote::Answer(StudyLoadAddedOf(l.id));
    }
    for (const char* key : remote::kBeamLoadKeys)
      if (p.contains(key) && std::string(key) != "point_mm")
        throw std::runtime_error(std::string("`") + key +
                                 "` anchors a beam study's load (add_study "
                                 "model: beam); a solid study's is on a face");
    if (fem::IsBeamOnlyLoad(l.type))
      throw std::runtime_error(
          fem::LoadModelRefusal(fem::StudyModel::Solid, l));
    // Each type's own keys; a key another type takes is refused rather than
    // ignored, because its unit is another unit (a torque's `magnitude`
    // read as newtons would be a thousand times off on a 1 m lever).
    const bool torque = l.type == fem::LoadType::Torque;
    const bool remote = l.type == fem::LoadType::Remote;
    const bool bearing = l.type == fem::LoadType::Bearing;
    const auto refuseKey = [&](const char* key, const char* instead) {
      if (p.contains(key))
        throw std::runtime_error(
            std::string("a ") + fem::LoadTypeToString(l.type) +
            " load does not take `" + key + "`" +
            (instead[0] ? std::string("; it takes `") + instead + "`"
                        : std::string()));
    };
    if (torque || remote || bearing)
      refuseKey("magnitude", torque ? "torque_nmm" : "force_n");
    if (!torque) {
      refuseKey("torque_nmm", "");
      refuseKey("axis_origin_mm", "");
      refuseKey("axis_dir", "");
    }
    if (!remote && !bearing)
      refuseKey("force_n", "");
    const bool pointForce =
        l.type == fem::LoadType::Force && p.contains("point_mm");
    if (!remote && !pointForce)
      refuseKey("point_mm", "");
    if (pointForce && p.contains("region"))
      throw std::runtime_error(
          "a force at a point (point_mm) takes no region: it acts at the "
          "point");
    if (bearing) {
      if (!p.contains("force_n"))
        throw std::runtime_error("a bearing load needs force_n (N, the total "
                                 "it presses its bore with)");
      if (!p.contains("direction"))
        throw std::runtime_error(
            "a bearing load needs `direction`, [x, y, z] across its bore's "
            "axis: the way the shaft in it pushes");
      refuseKey("region", "");
      const fem::Study& st = host.Require(id);
      if (st.type == fem::AnalysisType::Modal ||
          st.type == fem::AnalysisType::Thermal)
        throw std::runtime_error(
            std::string("a bearing load is a static, buckling or topology "
                        "study's; this study is ") +
            fem::AnalysisTypeToString(st.type));
    }
    const bool pin = l.type == fem::LoadType::Pin;
    if (pin) {
      refuseKey("magnitude", "");
      refuseKey("direction", "");
      const fem::AnalysisType at = host.Require(id).type;
      if (!SettlesStress(at))
        throw std::runtime_error(
            std::string("a pin support is a static or buckling study's: a ") +
            fem::AnalysisTypeToString(at) +
            " study holds its part with fixed supports");
      if (p.contains("fix_rotation")) {
        if (!p.at("fix_rotation").is_boolean())
          throw std::runtime_error("fix_rotation is true or false");
        l.fixRotation = p.at("fix_rotation").get<bool>();
      }
    } else {
      refuseKey("fix_rotation", "");
    }
    // A roller, held directions, a cylindrical support.
    if (fem::IsFrameSupport(l.type)) {
      refuseKey("magnitude", "");
      refuseKey("direction", "");
      // rpc-params: dx_mm, dx_mm_expr, dy_mm, dy_mm_expr, dz_mm, dz_mm_expr
      ReadFrameSupportParams(p, l, paramPart());
    } else {
      for (const char* key : {"hold", "dx_mm", "dy_mm", "dz_mm", "dx_mm_expr",
                              "dy_mm_expr", "dz_mm_expr", "frame"})
        refuseKey(key, "");
    }
    // A compression-only support (docs/simulation/README.md#contact).
    const bool contact = l.type == fem::LoadType::Contact;
    if (contact) {
      refuseKey("magnitude", "");
      refuseKey("direction", "");
      refuseKey("region", "");
      if (p.contains("friction")) {
        if (!p.at("friction").is_number())
          throw std::runtime_error(
              "friction is a number: the coefficient, unitless");
        l.friction = p.at("friction").get<double>();
      }
    } else {
      refuseKey("friction", "");
    }
    if (torque && !p.contains("torque_nmm"))
      throw std::runtime_error("a torque load needs torque_nmm (N*mm, "
                               "right-handed about its axis)");
    if (remote && !p.contains("force_n"))
      throw std::runtime_error("a remote load needs force_n (N)");
    if (remote && !p.contains("point_mm"))
      throw std::runtime_error("a remote load needs point_mm, the point "
                               "[x, y, z] (mm) the force acts at");
    if (torque && p.contains("axis_origin_mm") != p.contains("axis_dir"))
      throw std::runtime_error("a torque's axis is axis_origin_mm AND "
                               "axis_dir; pass both, or neither on a "
                               "cylindrical face");
    const auto vec3 = [&](const char* key) {
      const json& v = p.at(key);
      if (!v.is_array() || v.size() != 3)
        throw std::runtime_error(std::string("`") + key + "` is [x, y, z]");
      return glm::dvec3(v.at(0).get<double>(), v.at(1).get<double>(),
                        v.at(2).get<double>());
    };
    if (torque && p.contains("axis_dir")) {
      l.axisOrigin = vec3("axis_origin_mm");
      l.axisDirection = vec3("axis_dir");
      if (!l.HasAxis())
        throw std::runtime_error("axis_dir is zero: a torque turns about a "
                                 "direction");
    }
    if (pointForce) {
      // A force at a point of a shell (docs/simulation/README.md
      // #a-force-at-a-point): its face says which wall.
      l.point = vec3("point_mm");
      l.hasPoint = true;
    }
    if (remote) {
      l.point = vec3("point_mm");
      l.hasPoint = true;
      // rpc-params: moment_n_mm
      if (p.contains("moment_n_mm"))
        l.momentNmm = vec3("moment_n_mm");
    } else {
      refuseKey("moment_n_mm", "");
    }
    // An assembly study's anchor (S1): a face on a named occurrence, or —
    // for a fixed support — the CONTACT with a rigid occurrence, which has
    // no face to name because the patch exists in neither part.
    const Document* faceDoc = doc;
    if (p.contains("contact_with")) {
      if (l.type != fem::LoadType::Fixed && !contact)
        throw std::runtime_error(
            "only a fixed support or a contact support anchors on a contact; "
            "a force or pressure names a face (occurrence + face)");
      if (!host.IsAssembly())
        throw std::runtime_error(
            "contact_with names an occurrence of an assembly study; on a "
            "part a contact support rests on the ground under its face");
      l.contactWith =
          host.OccurrenceOf(p.at("contact_with"), "contact_with").id;
      const fem::Study& study = host.Require(id);
      (void)study;
      const fem::Participant* pt = host.sim->FindRole(l.contactWith);
      if (!pt || pt->role != fem::ParticipantRole::Rigid)
        throw std::runtime_error(
            "contact_with " + host.OccurrenceName(l.contactWith) +
            ": not a rigid participant of this study (set_study "
            "participants: [{occurrence, role: rigid}, ...] first)");
    } else {
      l.face = studyFaceOf(p.at("face"));
      if (p.contains("occurrence")) {
        const Occurrence& occ =
            host.OccurrenceOf(p.at("occurrence"), "occurrence");
        l.occurrenceId = occ.id;
        faceDoc = ui::OccurrencePartDoc(state, occ);
        if (!faceDoc)
          throw std::runtime_error("occurrence " + occ.name +
                                   " refers to no part in this project");
        fem::ResolvedFace rf;
        std::string why;
        if (!fem::ResolveFace(*faceDoc, l.face, "load", rf, &why))
          throw std::runtime_error(why + " (on " + occ.name + ")");
      } else if (host.IsAssembly()) {
        throw std::runtime_error(
            "a load on an assembly study says whose face: pass occurrence "
            "(id or name), or contact_with for a fixed support at a contact");
      }
    }
    // rpc-params: magnitude, magnitude_expr, force_n_expr, torque_nmm_expr
    const char* magKey = torque              ? "torque_nmm"
                         : remote || bearing ? "force_n"
                                             : "magnitude";
    (void)ExprParam(p, magKey, l.magnitude);
    // A torque on a face that lends no axis is refused here, before the
    // study changes, as well as at the run (a file can carry one too).
    if (torque && !l.HasAxis() && l.contactWith == 0 &&
        !(faceDoc && fem::CylindricalFaceAxis(*faceDoc, l.face)))
      throw std::runtime_error(
          "face '" + l.face.name +
          "' is not cylindrical, so it has no axis of its own: a torque on "
          "it needs axis_origin_mm and axis_dir");
    // On the ground: the plane a flat face lies on.
    if (contact && l.contactWith == 0 && faceDoc) {
      fem::ResolvedFace rf;
      std::string why;
      if (!fem::ResolveFace(*faceDoc, l.face, "contact support", rf, &why))
        throw std::runtime_error(why);
      const auto info = Measure::DescribeFaceAt(
          faceDoc->GetBodies()[rf.bodyIndex], rf.faceIndex);
      if (!info || info->kind != "plane")
        throw std::runtime_error(
            "face '" + l.face.name +
            "' is not flat: a contact support without contact_with rests on "
            "the ground, the plane a flat face lies on; a curved face rests "
            "on a rigid occurrence in an assembly study (contact_with)");
    }
    if (l.type == fem::LoadType::Cylindrical &&
        !(faceDoc && fem::CylindricalFaceAxis(*faceDoc, l.face)))
      throw std::runtime_error(
          "face '" + l.face.name +
          "' is not cylindrical: a cylindrical support holds radial, "
          "tangential and axial directions about a cylindrical face's axis; "
          "hold another face with a roller or held directions");
    if (bearing) {
      const auto axis =
          faceDoc ? fem::CylindricalFaceAxis(*faceDoc, l.face) : std::nullopt;
      if (!axis)
        throw std::runtime_error(
            "face '" + l.face.name +
            "' is not cylindrical: a bearing load presses a bore or a "
            "shaft across its axis (a force on a flat face is type: force)");
      fem::Load check = l;
      check.direction = remote::Vec3Param(p.at("direction"), "direction");
      check.axisDirection = axis->direction;
      if (l.occurrenceId != 0)
        if (const Occurrence* occ = host.asmDoc->FindById(l.occurrenceId))
          check.axisDirection =
              glm::mat3_cast(occ->orientation) * check.axisDirection;
      if (const std::string why = fem::BearingDirectionRefusal(check);
          !why.empty())
        throw std::runtime_error(why);
    }
    if (pin && !(faceDoc && fem::CylindricalFaceAxis(*faceDoc, l.face)))
      throw std::runtime_error(
          "face '" + l.face.name +
          "' is not cylindrical: a pin support goes on a cylindrical face "
          "(a bore or a shaft), whose axis it holds");
    if (torque && p.contains("direction"))
      throw std::runtime_error("a torque load does not take `direction`; "
                               "it turns about axis_dir");
    if (p.contains("direction")) {
      l.direction = remote::Vec3Param(p.at("direction"), "direction");
    } else if (l.type == fem::LoadType::Force || remote) {
      // No direction given: push into the face, exactly as a GUI placement
      // does. The alternative was the struct's literal, which is a world
      // direction that knows nothing about the face it was applied to.
      if (faceDoc)
        if (const auto into = fem::DefaultForceDirection(*faceDoc, l.face)) {
          l.direction = *into;
          // A part's inward normal, turned into the world the placed part
          // is solved in.
          if (l.occurrenceId != 0)
            if (const Occurrence* occ = host.asmDoc->FindById(l.occurrenceId))
              l.direction = glm::mat3_cast(occ->orientation) * l.direction;
        }
    }
    if (p.contains("case")) {
      // A beam study's support may hold in one case only (a frame held at
      // other wheels in each: docs/simulation/README.md#beam-studies).
      if (fem::IsSupport(l.type) && !host.Require(id).IsBeam())
        throw std::runtime_error(
            "a solid study's support holds in every load case, so it names "
            "none; `case` is for a force or a pressure (a beam study's "
            "support may name one)");
      l.loadCase = p.at("case").get<std::string>();
      const fem::Study& st = host.Require(id);
      if (st.FindLoadCase(l.loadCase) < 0) {
        std::vector<std::string> names;
        for (const fem::LoadCase& c : st.loadCases)
          names.push_back(c.name);
        CaseIndex(names, p.at("case")); // refuses, naming the cases
      }
    }
    if (p.contains("region")) {
      if (host.Require(id).type == fem::AnalysisType::Topology)
        throw std::runtime_error(
            "region: a topology study freezes whole faces, so its loads "
            "are on whole faces");
      l.region = DocumentIO::LoadRegionFromJson(p.at("region"), "add_load");
    }
    // What the study would be with it: a contact refused where a nonlinear
    // study is (in-house, another analysis, load cases), a pin beside one; a
    // structural load on a thermal study.
    {
      fem::Study with = host.Require(id);
      with.loads.push_back(l);
      if (const std::string why = fem::ContactRefusal(with); !why.empty())
        throw std::runtime_error(why);
      if (const std::string why = fem::ThermalRefusal(with); !why.empty())
        throw std::runtime_error(why);
      if (const std::string why = fem::FrameSupportRefusal(with); !why.empty())
        throw std::runtime_error(why);
      // A free-free study holds nothing (docs/simulation/README.md
      // #free-free-modes): a support or load on it is refused, not added
      // for the run to drop or to make it a supported study.
      if (const std::string why = fem::FreeFreeRefusal(with); !why.empty())
        throw std::runtime_error(why);
    }
    refuseSuppressedFace(l);
    modifyStudy(id, "Add load", [&](fem::Study& s) { s.loads.push_back(l); });
    return remote::Answer(StudyLoadAddedOf(l.id));
  }
  if (m == "remove_load") {
    // The load is what this acts on, so it is `id`; the study is context and
    // stays `study`. `load` remains accepted. The row said "by index" and
    // the code has always compared against `l.id` — which happen to differ
    // the moment you remove one.
    const uint64_t id = p.at("study").get<uint64_t>();
    const uint64_t loadId = p.contains("id") ? p.at("id").get<uint64_t>()
                                             : p.at("load").get<uint64_t>();
    modifyStudy(id, "Remove load", [&](fem::Study& s) {
      s.loads.erase(
          std::remove_if(s.loads.begin(), s.loads.end(),
                         [&](const fem::Load& l) { return l.id == loadId; }),
          s.loads.end());
    });
    return remote::Answer(SimEdit{});
  }
  if (m == "mesh_study") {
    // Mesh (no solve) every body the study touches; a headless milestone
    // before the solver exists. params: {study, async?}
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    fem::Study* s = &host.Require(id);
    if (p.value("async", false)) {
      // Off the frame (docs/ui/long-operations.md#fem-meshing-and-solving): the
      // plan is made here, the mesh on a worker; study_status says `meshing:
      // true` until it lands and then carries the same `bodies` this returns.
      std::string err;
      ui::JobStart start;
      start.owner = p.value("outlive_client", false) ? 0 : state.rpcConnection;
      if (!ui::StartSimMeshRun(state, host.simSlot, id, &err, &start))
        throw std::runtime_error(err);
      StudyMeshAnswer out;
      out.started = true;
      out.running = true;
      out.job = start.jobId;
      out.kind = "mesh";
      out.outlives_client = start.owner == 0;
      return remote::Answer(out);
    }
    // Meshed here and kept (ui::MeshStudyNow): what set_mesh_display
    // draws, and what check_study reads a load's region against.
    std::string err;
    if (!ui::MeshStudyNow(state, id, &err))
      throw std::runtime_error(err);
    (void)s;
    const ui::MeshReport* mr = ui::StudyMesh(state, id);
    if (mr == nullptr)
      throw std::runtime_error("the mesh was made and not kept");
    const StudyMeshReport report = MeshReportOf(state, *mr, id);
    StudyMeshAnswer out;
    out.bodies = report.bodies;
    out.findings = report.findings;
    out.seconds = report.seconds;
    out.stale = report.stale;
    return remote::Answer(out);
  }
  if (m == "check_study") {
    // Everything a run would refuse, at once; read-only
    // (docs/simulation/README.md#checking-a-study). params: {id | study}
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    host.Require(id);
    const std::vector<fem::StudyProblem> problems =
        ui::CheckStudyNow(state, id, true);
    StudyCheckAnswer out;
    out.ok = problems.empty();
    out.problems = ProblemRowsOf(problems);
    // What `ok` covers and what it does not: the setup rules and the
    // planner were read, and what a run refuses only after it has meshed
    // and assembled (a part its supports leave free to move, a pin that
    // lifts off, a nonlinear run that stops converging) was not.
    receipt::Receipt r;
    const receipt::Oracle oracle{"designer/study-check",
                                 host.IsAssembly() ? "assembly-planner"
                                                   : "part-planner"};
    receipt::Claim c("the study's setup is one a run accepts", oracle,
                     problems.empty() ? receipt::Verdict::Pass
                                      : receipt::Verdict::Fail);
    c.basis = receipt::Basis::Verified;
    c.value = static_cast<double>(problems.size());
    c.unit = "problems";
    c.note = "the rules run_study's planner reads, collected instead of "
             "stopping at the first";
    r.Add(std::move(c));
    r.Unverifiable("a run of the study solves", oracle,
                   "what a run refuses after meshing is not checked here: "
                   "supports that leave the part free to move, a pin that "
                   "lifts off, a solve that does not converge. run_study "
                   "answers those");
    out.receipt = ReceiptOf(r);
    return remote::Answer(out);
  }
  if (m == "set_mesh_display") {
    // Draw the kept mesh in place of the body (display only).
    // params: {study?, view: off | edges | quality | size}
    std::optional<uint64_t> study;
    if (p.contains("study")) {
      study = p.at("study").get<uint64_t>();
      host.Require(*study);
    }
    if (!p.contains("view") || !p.at("view").is_string())
      throw std::runtime_error("view is required: off, edges, quality or "
                               "size");
    const std::string v = p.at("view").get<std::string>();
    ui::SimulationState::MeshView view = ui::SimulationState::MeshView::Off;
    if (v == "off")
      view = ui::SimulationState::MeshView::Off;
    else if (v == "edges")
      view = ui::SimulationState::MeshView::Edges;
    else if (v == "quality")
      view = ui::SimulationState::MeshView::Quality;
    else if (v == "size")
      view = ui::SimulationState::MeshView::Size;
    else
      throw std::runtime_error("unknown view: " + v +
                               "; views: off, edges, quality, size");
    const uint64_t shown = study.value_or(frontStudy());
    if (view != ui::SimulationState::MeshView::Off &&
        ui::StudyMesh(state, shown) == nullptr)
      throw std::runtime_error(
          "study " + std::to_string(shown) +
          " has no mesh to draw: mesh_study {id} makes one and keeps it");
    ShowSimulation(state, host.simSlot);
    if (study)
      state.simulation.activeStudyId = *study;
    state.simulation.meshView = view;
    if (view != ui::SimulationState::MeshView::Off)
      state.simulation.field = ui::SimulationState::Field::None;
    return remote::Answer(SimMeshDisplay{
        v, ui::StudyMeshStale(state, state.simulation.activeStudyId)});
  }
  if (m == "export_study_result") {
    // A solved study's whole result as a .vtu, written to a file
    // (docs/simulation/README.md#vtu-export). params: {id | study, path,
    // case?}
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    host.Require(id);
    if (!p.contains("path") || !p.at("path").is_string() ||
        p.at("path").get<std::string>().empty())
      throw std::runtime_error("path is required: the .vtu file to write");
    const std::string path = p.at("path").get<std::string>();
    const fem::StudyRuntime* rt = host.Results(id);
    if (!rt)
      throw std::runtime_error("study has not been run");
    int caseIndex = -1;
    if (p.contains("case"))
      caseIndex = CaseIndex(rt->caseNames, p.at("case"));
    else if (rt->caseNames.size() > 1)
      throw std::runtime_error(
          "this study has " + std::to_string(rt->caseNames.size()) +
          " load cases, each its own file: name one with `case` (its name "
          "or 0-based index)");
    ui::VtuExport done;
    std::string err;
    if (!ui::ExportStudyResultVtu(state, id, path, caseIndex, &done, &err))
      throw std::runtime_error(err);
    StudyVtuExport out;
    out.path = path;
    out.points = done.points;
    out.cells = done.cells;
    out.cell_type = rt->beam ? "VTK_LINE" : "VTK_QUADRATIC_TETRA";
    out.point_data = done.pointData;
    out.cell_data = done.cellData;
    out.bytes = done.bytes;
    return remote::Answer(out);
  }
  // The job running a study, of whichever FEM kind: one at a time each.
  const auto studyJobOf = [&](uint64_t id) -> ui::BackgroundJob* {
    for (const char* kind : {"topo", "study", "mesh"})
      if (ui::BackgroundJob* j = ui::FindBackgroundJob(state, kind))
        if (j->studyId == id)
          return j;
    return nullptr;
  };
  if (m == "cancel_study") {
    // A static or modal job stops at its next boundary and drops its
    // answer; a topology job keeps the best shape so far.
    ui::ReapBackgroundJobs(state);
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    host.Require(id);
    StudyCancelled out;
    out.cancelled = false;
    if (ui::BackgroundJob* j = studyJobOf(id)) {
      const uint64_t jobId = j->id;
      ui::CancelBackgroundJobById(state, jobId, "cancel_study");
      out.cancelled = true;
      out.job = jobId;
    }
    return remote::Answer(out);
  }
  if (m == "study_status") {
    // Catch a finished async run first, so its result is stored before we
    // read (the registry stores it into the part it ran on, whichever tab
    // is active).
    ui::ReapBackgroundJobs(state);
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    const fem::Study* s = &host.Require(id);
    const ui::BackgroundJob* job = studyJobOf(id);
    const uint64_t jobId = job ? job->id : 0;
    StudyStatus out;
    const ui::MeshRunStatus mrs = ui::GetMeshRunStatus(state, id, host.simSlot);
    if (mrs.running) {
      out.running = true;
      out.job = jobId;
      out.meshing = true;
      out.elapsed_seconds = mrs.elapsedSeconds;
      // What the mesh was estimated to be before Netgen started
      // (docs/simulation/README.md#the-mesh-estimate).
      if (mrs.estimateTets > 0.0)
        out.estimate = StudyMeshingEstimate{std::llround(mrs.estimateTets),
                                            mrs.estimateBytes};
      return remote::Answer(out);
    }
    const ui::StudyRunStatus srs =
        ui::GetStudyRunStatus(state, id, host.simSlot);
    if (srs.running) {
      out.running = true;
      out.job = jobId;
      out.elapsed_seconds = srs.elapsedSeconds;
      // Absent until the run has chosen one: a static study chooses once
      // its mesh says how big K is.
      if (*srs.solver != '\0')
        out.solver = srs.solver;
      // A CalculiX run's memory estimate, once its mesh said how big
      // (docs/simulation/README.md#calculix).
      if (srs.memoryEstimateBytes > 0)
        out.memory_estimate_bytes = srs.memoryEstimateBytes;
      // A nonlinear run's progress (docs/simulation/README.md
      // #nonlinear-static): the load reached, from ccx's .sta.
      if (srs.loadFraction >= 0)
        out.load_fraction = srs.loadFraction;
      // An iterative solve's iterations so far, on the CPU or the GPU.
      out.iterations = srs.iterations;
      // Why an offered GPU is not solving, once it runs on the CPU
      // instead: said while it runs, not only in the result.
      if (!srs.gpuDeclined.empty())
        out.gpu_declined = srs.gpuDeclined;
      return remote::Answer(out);
    }
    const ui::TopoRunStatus st = ui::GetTopologyStatus(state, id, host.simSlot);
    if (st.running) {
      out.running = true;
      out.job = jobId;
      out.iteration = st.iteration;
      out.max_iterations = st.maxIterations;
      out.compliance = st.compliance;
      out.max_change = st.maxChange;
      out.volume_fraction = st.volumeFraction;
      out.solver = st.solver;
      out.elapsed_seconds = st.elapsedSeconds;
      return remote::Answer(out);
    }
    // Not running -- report the cached result's state (if any), and what
    // the last mesh_study {async} found.
    const fem::StudyRuntime* rt = host.Results(id);
    out.running = false;
    out.has_results = rt != nullptr;
    out.converged = rt && rt->converged;
    out.cancelled = rt && rt->cancelled;
    out.iterations = rt ? rt->iterations : 0;
    out.solver = rt ? rt->solver : "";
    out.solve_seconds = rt ? rt->solveSeconds : 0.0;
    out.stale = host.Stale(id);
    if (rt && rt->inputHash != 0)
      out.input_hash = inputhash::Hex(rt->inputHash);
    if (!s->error.empty())
      out.error = s->error;
    if (const ui::MeshReport* mr =
            ui::SimMeshReportFor(state, host.simSlot, id)) {
      StudyMeshReport mesh = MeshReportOf(state, *mr, id);
      if (!mr->error.empty())
        mesh.error = mr->error;
      out.mesh = std::move(mesh);
    }
    return remote::Answer(out);
  }
  if (m == "run_study") {
    const remote::StudyResultAnswer out = RunStudyOf(state, host, p);
    return remote::Answer(out);
  }
  if (m == "study_results") {
    const remote::StudyResultAnswer out = StudyResultsOf(state, host, p);
    return remote::Answer(out);
  }
  if (m == "probe_study") {
    // How one face moved, as a rigid body (fem::FitFaceMotion): what a
    // bearing in a seat, or anything else carried by a face, does under the
    // load. The maxima study_results reports are somewhere on the part; the
    // question a mechanism asks is what its own seats did.
    ui::ReapBackgroundJobs(state);
    const uint64_t id =
        StudySubject(p.contains("id"), p.value("id", uint64_t{0}),
                     p.contains("study"), p.value("study", uint64_t{0}));
    const fem::Study& s = host.Require(id);
    if (host.IsAssembly() && !p.contains("occurrence"))
      throw std::runtime_error(
          "probe_study on an assembly study needs `occurrence`: the face is "
          "a part's, and the study meshed the imprinted fuse of its "
          "participants, so which placed part it is on says where it is");
    if (!host.IsAssembly() && p.contains("occurrence"))
      throw std::runtime_error(
          "probe_study takes `occurrence` on an assembly study only; a part "
          "study's face is the part's own");
    if (s.type != fem::AnalysisType::Static)
      throw std::runtime_error(
          std::string("probe_study reads a static study's displacements; "
                      "this study is ") +
          fem::AnalysisTypeToString(s.type));
    const fem::StudyRuntime* rt = host.Results(id);
    if (!rt)
      throw std::runtime_error("study has not been run");
    if (host.Stale(id))
      throw std::runtime_error(
          "the study is stale: the part changed after it was solved, so a "
          "face named now may not be the face that was meshed -- run_study "
          "again first");
    if (!p.contains("face"))
      throw std::runtime_error("probe_study needs `face` (the element, as "
                               "add_load takes it)");
    const ElementRef face = studyFaceOf(p.at("face"));
    const fem::StudyBodyResult* body = nullptr;
    std::vector<int> faces; // the solved mesh's faces the face is
    if (!host.IsAssembly()) {
      fem::ResolvedFace rf;
      std::string why;
      if (!fem::ResolveFace(*doc, face, "probe", rf, &why))
        throw std::runtime_error(why);
      for (const fem::StudyBodyResult& b : rt->bodies)
        if (b.bodyIndex == rf.bodyIndex)
          body = &b;
      if (!body)
        throw std::runtime_error(
            "face '" + face.name +
            "' is on a body this study did not solve: a part study meshes "
            "only the bodies its loads are on");
      faces = {rf.faceIndex};
    } else {
      // An assembly study (docs/simulation/README.md#probing-a-face): the
      // part's face, placed, and the solved mesh's facets that lie on it.
      const Occurrence& occ = host.OccurrenceOf(p.at("occurrence"), "probe");
      const std::vector<Body> placed =
          ui::SimContextFor(state, *host.sim).placedBodies(occ.id);
      TopoDS_Shape onFace;
      for (const Body& b : placed) {
        if (face.featureId != 0 && b.createdBy != face.featureId)
          continue;
        if (const auto idx = b.elementMap.Resolve(face.name)) {
          int i = 0;
          for (TopExp_Explorer ex(b.shape.GetShape(), TopAbs_FACE); ex.More();
               ex.Next(), ++i)
            if (i == *idx)
              onFace = ex.Current();
          break;
        }
      }
      if (onFace.IsNull())
        throw std::runtime_error("face '" + face.name + "' is not on '" +
                                 occ.name + "' (list_elements names them)");
      for (const fem::StudyBodyResult& b : rt->bodies) {
        faces = MeshFacesOn(b.mesh, onFace);
        if (!faces.empty()) {
          body = &b;
          break;
        }
      }
      if (!body)
        throw std::runtime_error(
            "face '" + face.name + "' of '" + occ.name +
            "' is on no surface this study meshed: is the occurrence a "
            "meshed or bonded participant, and is the face on its outside?");
    }
    const int caseIdx =
        p.contains("case") ? CaseIndex(rt->caseNames, p.at("case")) : 0;
    const auto fm =
        fem::FitFaceMotion(body->mesh, body->Case(caseIdx).displacement, faces);
    if (!fm)
      throw std::runtime_error("face '" + face.name +
                               "' has no triangles in the study's mesh");
    std::optional<glm::dvec3> layerNormal;
    if (p.contains("layer_normal"))
      layerNormal = LayerNormalOf(p.at("layer_normal"));
    const fem::FemResults& caseResult = body->Case(caseIdx);
    if (layerNormal && caseResult.stress.empty())
      throw std::runtime_error(
          "this result was saved without its stress tensor (before format "
          "v172), so the stress across layers cannot be read from it -- "
          "run_study with recompute: true");
    const auto stress =
        fem::FaceStressOf(body->mesh, caseResult.vonMises, faces);
    const auto vec = [](const glm::dvec3& v) { return remote::Xyz(v); };
    StudyProbe out;
    out.face = face.name;
    out.body = body->bodyName;
    if (!rt->caseNames.empty())
      out.case_ = rt->caseNames[caseIdx];
    out.nodes = fm->nodes;
    out.area_mm2 = fm->area;
    out.centroid_mm = vec(fm->centroid);
    out.translation_mm = vec(fm->translation);
    out.translation_magnitude_mm = glm::length(fm->translation);
    out.rotation_determined = fm->rotationDetermined;
    out.rms_residual_mm = fm->rmsResidual;
    if (stress) {
      out.von_mises_max_mpa = stress->maxMPa;
      out.von_mises_max_at_mm = vec(stress->maxAt);
      out.von_mises_mean_mpa = stress->meanMPa;
    }
    if (!caseResult.stress.empty()) {
      if (const auto pr = fem::FaceStressOf(
              body->mesh, fem::MaxPrincipalField(caseResult), faces)) {
        out.principal_max_mpa = pr->maxMPa;
        out.principal_max_at_mm = vec(pr->maxAt);
        out.principal_mean_mpa = pr->meanMPa;
      }
    }
    if (layerNormal) {
      out.layer_normal = vec(*layerNormal);
      if (const auto al = fem::FaceStressOf(
              body->mesh, fem::AcrossLayersField(caseResult, *layerNormal),
              faces)) {
        out.across_layers_max_mpa = al->maxMPa;
        out.across_layers_max_at_mm = vec(al->maxAt);
        out.across_layers_mean_mpa = al->meanMPa;
      }
    }
    // The strain on the face, in percent: what a member meant to bend is
    // judged on. Where the result gives none, the reason and not a number.
    {
      const auto mp =
          fem::StudyMaterialRow(s, host.BodyMaterial(s, body->bodyIndex));
      const std::string why = StrainRefusal(*body, caseResult, mp);
      if (!why.empty()) {
        out.strain_unavailable = why;
      } else {
        const fem::Material elasticOf = fem::MaterialFromLibrary(mp);
        if (const auto ps = fem::FaceStressOf(
                body->mesh, fem::MaxPrincipalStrainField(caseResult, elasticOf),
                faces)) {
          out.principal_strain_max_pct = 100.0 * ps->maxMPa;
          out.principal_strain_max_at_mm = vec(ps->maxAt);
          out.principal_strain_mean_pct = 100.0 * ps->meanMPa;
        }
        if (layerNormal)
          if (const auto as =
                  fem::FaceStressOf(body->mesh,
                                    fem::AcrossLayersStrainField(
                                        caseResult, *layerNormal, elasticOf),
                                    faces)) {
            out.across_layers_strain_max_pct = 100.0 * as->maxMPa;
            out.across_layers_strain_max_at_mm = vec(as->maxAt);
            out.across_layers_strain_mean_pct = 100.0 * as->meanMPa;
          }
      }
    }
    if (fm->rotationDetermined) {
      out.rotation_rad = vec(fm->rotation);
      out.rotation_magnitude_deg = glm::degrees(glm::length(fm->rotation));
    }
    // A plastic result (docs/simulation/README.md#plasticity): the plastic
    // strain on the face, and how the face is left once the load is off.
    if (!caseResult.plasticStrain.empty()) {
      if (const auto pe =
              fem::FaceStressOf(body->mesh, caseResult.plasticStrain, faces)) {
        out.plastic_strain_max = pe->maxMPa;
        out.plastic_strain_max_at_mm = vec(pe->maxAt);
        out.plastic_strain_mean = pe->meanMPa;
      }
    }
    if (!caseResult.residualDisplacement.empty())
      if (const auto rm = fem::FitFaceMotion(
              body->mesh, caseResult.residualDisplacement, faces)) {
        out.residual_translation_mm = vec(rm->translation);
        if (rm->rotationDetermined)
          out.residual_rotation_rad = vec(rm->rotation);
      }
    if (p.contains("at")) {
      const json& a = p.at("at");
      if (!a.is_array() || a.size() != 3)
        throw std::runtime_error("`at` is a point [x, y, z] in millimetres");
      const glm::dvec3 at(a.at(0).get<double>(), a.at(1).get<double>(),
                          a.at(2).get<double>());
      if (!fm->rotationDetermined)
        throw std::runtime_error(
            "face '" + face.name +
            "': its nodes lie on a line, so a rotation about that line moves "
            "none of them and the motion cannot be carried to `at`");
      out.at_mm = vec(at);
      out.displacement_at_mm = vec(fm->At(at));
    }
    return remote::Answer(out);
  }
  if (m == "set_topo_ghost") {
    // Toggle the modeling-mode shape-guide ghost for a topology study: a
    // translucent render of its optimized shape, to re-model against.
    // params: {study, on?: true}
    const uint64_t id = p.at("study").get<uint64_t>();
    host.Require(id);
    const bool on = p.value("on", true);
    state.topoGhostStudyId = on ? id : 0;
    state.gpu.syncedDocumentVersion = UINT64_MAX; // force a renderer resync
    return remote::Answer(TopoGhost{id, on});
  }
  if (m == "export_topo_stl") {
    // Export a topology result's optimized shape (iso-surface, Taubin-smoothed)
    // as a binary STL. params: {study, path, threshold?: 0..1 (0=auto),
    // smooth?: iterations (default 3)}
    ui::ReapBackgroundJobs(state);
    const uint64_t id = p.at("study").get<uint64_t>();
    fem::Study* s = &host.Require(id);
    if (s->type != fem::AnalysisType::Topology)
      throw std::runtime_error("not a topology study");
    const fem::StudyRuntime* rt = host.Results(id);
    if (!rt || rt->bodies.empty())
      throw std::runtime_error("study has no result to export");
    const fem::StudyBodyResult& b = rt->bodies.front();
    const double thr =
        p.contains("threshold") && p.at("threshold").get<double>() > 0
            ? p.at("threshold").get<double>()
            : fem::AutoIsoThreshold(b.mesh, b.density,
                                    rt->volumeFractionAchieved);
    const std::string path = p.at("path").get<std::string>();
    std::string err;
    fem::TopoStlStats stats;
    if (!fem::ExportTopoStl(b.mesh, b.density, thr, p.value("smooth", 3), path,
                            &err, &stats))
      throw std::runtime_error(err);
    // The same honesty export_stl gives: a non-watertight mesh still
    // exports, but flag it before anyone slices the file.
    return remote::Answer(TopoStlExport{path, thr, stats.triangles,
                                        stats.boundaryEdges, stats.watertight});
  }
  if (m == "topo_to_body") {
    ui::ReapBackgroundJobs(state);
    topoOnly();
    const uint64_t id = p.at("study").get<uint64_t>();
    const fem::Study& s = host.Require(id);
    if (s.type != fem::AnalysisType::Topology)
      throw std::runtime_error("topo_to_body: not a topology study");
    const fem::StudyRuntime* rt = host.Results(id);
    if (!rt || rt->bodies.empty())
      throw std::runtime_error("topo_to_body: the study has no result");
    const fem::StudyBodyResult& b = rt->bodies.front();
    const double thr =
        p.contains("threshold") && p.at("threshold").get<double>() > 0
            ? p.at("threshold").get<double>()
            : fem::AutoIsoThreshold(b.mesh, b.density,
                                    rt->volumeFractionAchieved);
    const std::string path = p.at("path").get<std::string>();
    const std::string name = p.value("name", s.name + " shape");
    RequireFreshTabName(state, name);
    std::string material;
    if (b.bodyIndex >= 0 &&
        b.bodyIndex < static_cast<int>(doc->GetBodies().size()))
      material = doc->GetBodies()[b.bodyIndex].material;
    std::string err;
    fem::TopoStlStats stats;
    if (!fem::ExportTopoStl(b.mesh, b.density, thr, p.value("smooth", 3), path,
                            &err, &stats))
      throw std::runtime_error("topo_to_body: " + err);
    const uint64_t wasActive = state.parts[state.activePart].id;
    const size_t slot = ui::AddPart(state, name);
    const uint64_t partId = state.parts[slot].id;
    // A topology result is a smoothed density surface, not a tessellated
    // CAD part: there is nothing to recognise, so it stays as its facets
    // whatever the preference says.
    if (!ui::ImportAsFeature(state, path, nullptr, &err,
                             units::Length::Millimetre, /*keepOrigin=*/true,
                             interchange::UpAxis::Auto, 0.0,
                             mesh::Representation::Facets)) {
      // A refused call leaves no empty tab behind, and puts the caller back
      // where they were
      // (docs/scripting/rpc.md#a-refused-call-changes-nothing).
      for (size_t i = 0; i < state.parts.size(); ++i)
        if (state.parts[i].id == wasActive) {
          ui::SetActivePart(state, i);
          break;
        }
      for (size_t i = 0; i < state.parts.size(); ++i)
        if (state.parts[i].id == partId) {
          std::string why;
          (void)ui::DeletePart(state, i, &why);
          break;
        }
      throw std::runtime_error("topo_to_body: " + err);
    }
    Document* made = state.document.get();
    if (!material.empty() && made->FeatureCount() > 0)
      SetLastFeatureMaterial(state, *made, material);
    double volume = 0.0;
    bool valid = !made->GetBodies().empty();
    for (const Body& body : made->GetBodies()) {
      volume += body.shape.Volume();
      valid = valid && Measure::CheckGeometry(body.shape).valid;
    }
    for (size_t i = 0; i < state.parts.size(); ++i)
      if (state.parts[i].id == wasActive) {
        ui::SetActivePart(state, i);
        break;
      }
    TopoBodyAnswer out;
    out.part = name;
    out.part_id = partId;
    out.path = path;
    out.triangles = stats.triangles;
    out.watertight = stats.watertight;
    out.threshold = thr;
    out.volume_mm3 = volume;
    out.valid = valid;
    return remote::Answer(out);
  }
  if (m == "enter_simulation") {
    // Enter the FEM simulation workspace (the GUI mode), optionally selecting a
    // study. The LLM drives the same mode a human enters from the toolbar.
    // params: {study?}
    // The study is checked BEFORE the mode is entered: entering makes a
    // default study on a part that has none, and a refused call used to
    // leave both the mode and that study behind.
    std::optional<uint64_t> study;
    if (p.contains("study")) {
      study = p.at("study").get<uint64_t>();
      host.Require(*study);
    }
    ShowSimulation(state, host.simSlot);
    if (study)
      state.simulation.activeStudyId = *study;
    return remote::Answer(SimulationShown{state.simulation.active,
                                          state.simulation.activeStudyId});
  }
  if (m == "set_result_display") {
    // Show/warp a study's result overlay (display only, like set_explode).
    // params: {study?, field: "von_mises"|"displacement"|"shape"|"density"|
    //          "none", deform_scale?, mode?, threshold?}
    // shape/density are topology views; threshold (0..1, 0=auto) sets the
    // iso-surface level for the "shape" view.
    //
    // Every key is read and checked before anything is set -- the mode
    // entered (which makes a default study on a part with none) or a single
    // display field: a bad `threshold` used to be refused with the field,
    // the scale and the mode already changed.
    std::optional<uint64_t> study;
    if (p.contains("study")) {
      study = p.at("study").get<uint64_t>();
      host.Require(*study);
    }
    // An unknown field is refused, not drawn as von Mises: a misspelled
    // "displacment" would otherwise show a plausible stress plot.
    const std::string f = p.value("field", std::string("von_mises"));
    ui::SimulationState::Field field = ui::SimulationState::Field::VonMises;
    if (f == "shape")
      field = ui::SimulationState::Field::Shape;
    else if (f == "density")
      field = ui::SimulationState::Field::Density;
    else if (f == "none")
      field = ui::SimulationState::Field::None;
    else if (const auto rf = fem::ResultFieldFromKey(f))
      field = ui::FieldOfResult(*rf);
    else
      throw std::runtime_error("unknown field: " + f +
                               "; fields: " + fem::ResultFieldKeys() +
                               ", shape, density, none");
    // The legend's range, in the field's own unit: a number sets that end,
    // null gives it back to the field.
    struct Bound {
      bool given = false, on = false;
      double value = 0.0;
    };
    const auto boundOf = [&](const char* key) {
      Bound b;
      if (!p.contains(key))
        return b;
      b.given = true;
      const json& v = p.at(key);
      if (v.is_null())
        return b;
      // "yield", the Above yield preset: a stress's range topped at the
      // least yield of the solved bodies, so what is over it has yielded.
      if (v.is_string() && v.get<std::string>() == "yield" &&
          std::string(key) == "range_max") {
        using F = ui::SimulationState::Field;
        if (field != F::VonMises && field != F::PrincipalMax &&
            field != F::PrincipalMin && field != F::CombinedStress &&
            field != F::FibreStress)
          throw std::runtime_error("range_max \"yield\" tops a stress "
                                   "read against yield (von_mises, "
                                   "principal_max, principal_min, "
                                   "combined_stress, fibre_stress); field " +
                                   f + " is not one");
        const std::optional<double> y =
            ui::YieldClampMPa(state, study.value_or(frontStudy()));
        if (!y)
          throw std::runtime_error("range_max \"yield\": no solved body's "
                                   "material has a yield strength");
        b.on = true;
        b.value = *y;
        return b;
      }
      if (!v.is_number() || !std::isfinite(v.get<double>()))
        throw std::runtime_error(std::string(key) +
                                 std::string(std::string(key) == "range_max"
                                                 ? " is a number, null or "
                                                   "\"yield\""
                                                 : " is a number or null") +
                                 " (a number in the field's unit, null for "
                                 "the field's own); got " +
                                 v.dump());
      b.on = true;
      b.value = v.get<double>();
      return b;
    };
    // rpc-params: range_max, range_min
    const Bound rangeMin = boundOf("range_min"),
                rangeMax = boundOf("range_max");
    {
      // The range as it would stand: a bound given here, else the one the
      // same field already has (another field's is dropped with it).
      const bool same = state.simulation.field == field;
      const bool loOn =
          rangeMin.given ? rangeMin.on : same && state.simulation.clampLo;
      const bool hiOn =
          rangeMax.given ? rangeMax.on : same && state.simulation.clampHi;
      const double lo =
          rangeMin.given ? rangeMin.value : state.simulation.rangeLo;
      const double hi =
          rangeMax.given ? rangeMax.value : state.simulation.rangeHi;
      if (loOn && hiOn && !(hi > lo))
        throw std::runtime_error("range_max must be above range_min; got " +
                                 std::to_string(hi) + " over " +
                                 std::to_string(lo));
    }
    std::optional<glm::dvec3> layerNormal;
    if (p.contains("layer_normal")) {
      const json& v = p.at("layer_normal");
      if (!v.is_array() || v.size() != 3 || !v[0].is_number() ||
          !v[1].is_number() || !v[2].is_number())
        throw std::runtime_error("layer_normal is [x, y, z], the build "
                                 "direction in the part's frame; got " +
                                 v.dump());
      layerNormal = glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                               v[2].get<double>());
      if (!(glm::dot(*layerNormal, *layerNormal) > 0.0) ||
          !std::isfinite(glm::dot(*layerNormal, *layerNormal)))
        throw std::runtime_error("layer_normal must have a length; got " +
                                 v.dump());
    }
    const bool layered = field == ui::SimulationState::Field::AcrossLayers ||
                         field == ui::SimulationState::Field::InterlayerFactor;
    if (layered && !layerNormal)
      throw std::runtime_error(
          "field " + f +
          " needs layer_normal [x, y, z]: the build direction the layers "
          "are stacked along, in the part's frame");
    std::optional<bool> markers;
    if (p.contains("markers")) {
      if (!p.at("markers").is_boolean())
        throw std::runtime_error("markers is true or false; got " +
                                 p.at("markers").dump());
      markers = p.at("markers").get<bool>();
    }
    // The half model drawn with its mirror image: a simulation cut on a
    // symmetry plane's (docs/simulation/README.md#the-symmetry-cut).
    std::optional<bool> mirror;
    if (p.contains("mirror")) {
      if (!p.at("mirror").is_boolean())
        throw std::runtime_error("mirror is true or false; got " +
                                 p.at("mirror").dump());
      mirror = p.at("mirror").get<bool>();
      if (*mirror && !host.sim->Geometry().symmetry.On())
        throw std::runtime_error("mirror draws a half model with its mirror "
                                 "image, and this simulation has no symmetry "
                                 "plane (set_sim_geometry {symmetry})");
    }
    // A field the study's result does not hold is refused with what is
    // missing, not drawn as nothing (a study not yet run takes the choice:
    // it is shown when the run lands).
    {
      const uint64_t shownStudy = study.value_or(frontStudy());
      if (field != ui::SimulationState::Field::None &&
          host.Find(shownStudy) != nullptr &&
          host.Results(shownStudy) != nullptr) {
        const glm::dvec3 keep = state.simulation.layerNormal;
        if (layerNormal)
          state.simulation.layerNormal = *layerNormal;
        const std::string why = ui::FieldRefusal(state, shownStudy, field);
        state.simulation.layerNormal = keep;
        if (!why.empty())
          throw std::runtime_error("field " + f + ": " + why);
      }
    }
    // A shell result's surface (docs/simulation/README.md#shell-studies).
    std::optional<fem::ShellSurface> surface;
    if (p.contains("surface"))
      surface = ShellSurfaceOf(p.at("surface"));
    std::optional<float> deformScale, threshold;
    std::optional<int> mode, caseIndex;
    // Float on the display side: a scale past its range would be infinity,
    // answered as null (hostile_params_smoke).
    if (p.contains("deform_scale")) {
      const double v = p.at("deform_scale").get<double>();
      if (!(std::abs(v) <= 1e9))
        throw std::runtime_error("deform_scale must be within +-1e9; got " +
                                 p.at("deform_scale").dump());
      deformScale = static_cast<float>(v);
    }
    if (p.contains("mode")) { // modal: which mode shape to display (0-based)
      const json& v = p.at("mode");
      if (!v.is_number_integer() || v.get<long long>() < 0 ||
          v.get<long long>() > 100000)
        throw std::runtime_error("mode is a mode shape's 0-based index; got " +
                                 v.dump());
      mode = v.get<int>(); // checked above
    }
    if (p.contains("case")) {
      const fem::StudyRuntime* rt = host.Results(study.value_or(frontStudy()));
      if (!rt)
        throw std::runtime_error("`case`: the study has not been run");
      caseIndex = CaseIndex(rt->caseNames, p.at("case"));
    }
    if (p.contains("threshold")) { // topology iso-surface level (0..1, 0=auto)
      const double v = p.at("threshold").get<double>();
      if (!(v >= 0.0 && v <= 1.0))
        throw std::runtime_error("threshold is the iso-surface level in "
                                 "[0, 1] (0 = automatic); got " +
                                 p.at("threshold").dump());
      threshold = static_cast<float>(v);
    }

    ShowSimulation(state, host.simSlot);
    if (study)
      state.simulation.activeStudyId = *study;
    if (state.simulation.field != field) // a range is one field's
      state.simulation.clampLo = state.simulation.clampHi = false;
    state.simulation.field = field;
    if (field != ui::SimulationState::Field::None)
      state.simulation.meshView = ui::SimulationState::MeshView::Off;
    if (rangeMin.given) {
      state.simulation.clampLo = rangeMin.on;
      state.simulation.rangeLo = rangeMin.value;
    }
    if (rangeMax.given) {
      state.simulation.clampHi = rangeMax.on;
      state.simulation.rangeHi = rangeMax.value;
    }
    if (layerNormal)
      state.simulation.layerNormal = *layerNormal;
    if (surface)
      state.simulation.shellSurface = *surface;
    if (markers)
      state.simulation.showExtremes = *markers;
    if (mirror)
      state.simulation.mirror = *mirror;
    if (deformScale)
      state.simulation.deformScale = *deformScale;
    if (mode)
      state.simulation.activeMode = *mode;
    if (caseIndex)
      state.simulation.activeCase = *caseIndex;
    if (threshold)
      state.simulation.topoThreshold = *threshold;
    const char* kSurfaces[] = {"worst", "top", "mid", "bottom"};
    SimResultDisplay out;
    out.field = f;
    out.surface = kSurfaces[static_cast<int>(state.simulation.shellSurface)];
    out.deform_scale = state.simulation.deformScale;
    out.mode = state.simulation.activeMode;
    out.case_ = state.simulation.activeCase;
    out.threshold = state.simulation.topoThreshold;
    out.markers = state.simulation.showExtremes;
    out.mirror = state.simulation.mirror && host.sim->Geometry().symmetry.On();
    if (state.simulation.clampLo)
      out.range_min = state.simulation.rangeLo;
    if (state.simulation.clampHi)
      out.range_max = state.simulation.rangeHi;
    if (const auto rf = ui::ResultFieldOf(field))
      out.unit = fem::SpecOf(*rf).unit;
    return remote::Answer(out);
  }
  return std::nullopt;
}

size_t SimShellResolves() { return g_shellResolves; }

} // namespace remote
