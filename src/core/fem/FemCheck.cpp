// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemCheck.h"

#include "cad/CADMaterials.h"
#include "core/Document.h"
#include "core/fem/Calculix.h" // AvailableMemoryBytes
#include "core/fem/FemMemory.h"
#include "core/fem/FemMeshEstimate.h"
#include "core/fem/FemSolver.h"

#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <map>

namespace fem {

void OfferFix(StudyProblem& p, FixShape shape, const FixArgs& a) {
  using json = nlohmann::json;
  switch (shape) {
  case FixShape::SetStudy:
    p.fixMethod = "set_study";
    p.fixParams = {{"id", a.study}};
    return;
  case FixShape::SetStudyLoadCases:
    p.fixMethod = "set_study";
    p.fixParams = {{"id", a.study}, {"load_cases", nullptr}};
    return;
  case FixShape::SetStudyNotFree:
    p.fixMethod = "set_study";
    p.fixParams = {{"id", a.study}, {"free", false}};
    return;
  case FixShape::SetStudyMaterial:
    p.fixMethod = "set_study";
    p.fixParams = {{"id", a.study}, {"material", nullptr}};
    return;
  case FixShape::SetBodyMaterial:
    p.fixMethod = "set_material";
    p.fixParams = {{"body_name", a.name}, {"material", nullptr}};
    return;
  case FixShape::RemoveLoad:
    p.fixMethod = "remove_load";
    p.fixParams = {{"study", a.study}, {"id", a.load}};
    return;
  case FixShape::RemoveRefinement:
    p.fixMethod = "remove_refinement";
    p.fixParams = {{"study", a.study}, {"face", a.name}};
    return;
  case FixShape::AddSupport:
    p.fixMethod = "add_load";
    p.fixParams = {{"study", a.study}, {"type", "fixed"}, {"face", nullptr}};
    return;
  case FixShape::AddAssemblySupport:
    p.fixMethod = "add_load";
    p.fixParams = {{"study", a.study},
                   {"type", "fixed"},
                   {"face", nullptr},
                   {"occurrence", nullptr}};
    return;
  case FixShape::AddHeldTemperature:
    p.fixMethod = "add_load";
    p.fixParams = {{"study", a.study},
                   {"type", "temperature"},
                   {"face", nullptr},
                   {"temperature_c", nullptr}};
    return;
  case FixShape::MeshStudy:
    p.fixMethod = "mesh_study";
    p.fixParams = {{"id", a.study}};
    return;
  case FixShape::Count:
    break;
  }
  p.fixMethod.clear();
  p.fixParams = json::object();
}

namespace {

using json = nlohmann::json;

TopoDS_Shape FaceAt(const TopoDS_Shape& shape, int index) {
  int i = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), ++i)
    if (i == index)
      return ex.Current();
  return {};
}

} // namespace

std::vector<StudyProblem> CheckStudy(const Document& doc, const Study& original,
                                     const std::vector<CheckMesh>* meshes,
                                     bool backstop,
                                     const StudySiblings* siblings) {
  std::vector<StudyProblem> out;
  Study study = original; // expressions are evaluated into the copy
  const uint64_t sid = study.id;
  const auto add = [&](const char* code, std::string message) -> StudyProblem& {
    StudyProblem p;
    p.code = code;
    p.message = std::move(message);
    out.push_back(std::move(p));
    return out.back();
  };

  std::string err;
  if (!EvaluateStudyExprs(study, doc.Symbols(), &err)) {
    StudyProblem& p = add("expression", err);
    p.fixNote = "correct the expression where it was typed (set_study, "
                "add_load or add_refinement), or define the variable it "
                "reads (set_variable)";
  }
  err.clear();
  if (!ValidateLoadCases(study, &err)) {
    StudyProblem& p = add("load_cases", err);
    OfferFix(p, FixShape::SetStudyLoadCases, {.study = sid});
    p.fixNote = "load_cases: the list of {name, weight} every load's `case` "
                "names";
  }
  if (const std::string why = ContactRefusal(study); !why.empty()) {
    StudyProblem& p = add("setup", why);
    OfferFix(p, FixShape::SetStudy, {.study = sid});
    p.fixNote = "the message names the setting to change";
  }
  if (const std::string why = ThermalRefusal(study); !why.empty()) {
    StudyProblem& p = add("setup", why);
    OfferFix(p, FixShape::SetStudy, {.study = sid});
    p.fixNote = "the message names the setting to change";
  }
  if (const std::string why = PreloadRefusal(study, study.IsAssemblyStudy());
      !why.empty()) {
    StudyProblem& p = add("setup", why);
    OfferFix(p, FixShape::SetStudy, {.study = sid});
    p.fixNote = "the message names the setting to change";
  }
  // A roller, held or cylindrical support that cannot mean what it says
  // (docs/simulation/README.md
  // #rollers-held-directions-and-cylindrical-supports).
  for (const Load& l : study.loads) {
    if (!IsFrameSupport(l.type))
      continue;
    Study one = study;
    one.loads = {l};
    if (const std::string why = FrameSupportRefusal(one); !why.empty()) {
      StudyProblem& p = add("setup", why);
      p.loadId = l.id;
      p.hasFace = true;
      p.face = l.face;
      OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
      p.fixNote = "then add_load it again with what the message says it "
                  "takes";
    }
  }

  // A free-free modal study (docs/simulation/README.md#free-free-modes):
  // nothing holds it, and nothing may.
  if (const std::string why = FreeFreeRefusal(study); !why.empty()) {
    StudyProblem& p = add("setup", why);
    OfferFix(p, FixShape::SetStudyNotFree, {.study = sid});
    p.fixNote = "or remove its loads and supports to keep it free";
  }
  if (study.freeFree && study.loads.empty()) {
    for (const Body& body : doc.GetBodies()) {
      if (body.reference)
        continue;
      const auto mp = StudyMaterialRow(study, body);
      std::string why = CADMaterials::ElasticDataRefusal(mp);
      if (why.empty() && mp.density <= 0.0f)
        why = "has no density (needed for modal analysis)";
      if (why.empty())
        continue;
      StudyProblem& p = add(
          "material", "body '" + body.name + "': material '" +
                          (body.material.empty() ? "default" : body.material) +
                          "' " + why);
      p.body = body.name;
      OfferFix(p, FixShape::SetBodyMaterial, {.name = body.name});
      p.fixNote = "material: a library material that has the property";
    }
    return out;
  }
  if (study.loads.empty()) {
    StudyProblem& p = add("no_loads", "the study has no loads or supports");
    OfferFix(p, FixShape::AddSupport, {.study = sid});
    p.fixNote = "face: the face that is held (list_elements names them); "
                "then a force, pressure, torque or remote load the same way";
    return out;
  }

  // --- Every anchor, and the loads grouped by the body they land on.
  const auto& bodies = doc.GetBodies();
  struct Placed {
    int faceIndex;
    size_t load;
  };
  std::map<int, std::vector<Placed>> perBody;
  for (size_t i = 0; i < study.loads.size(); ++i) {
    const Load& l = study.loads[i];
    if (l.type == LoadType::Preload)
      continue; // anchored on a screw: PreloadRefusal above
    ResolvedFace rf;
    if (l.type == LoadType::HeatGeneration) {
      int index = -1, hits = 0;
      for (size_t b = 0; b < bodies.size(); ++b)
        if (!bodies[b].reference && bodies[b].name == l.body) {
          index = static_cast<int>(b);
          ++hits;
        }
      if (hits != 1) {
        StudyProblem& p =
            add("anchor", "heat_generation " + std::to_string(l.id) +
                              (hits == 0 ? ": no body is named '"
                                         : ": more than one body is named '") +
                              l.body + "'");
        p.loadId = l.id;
        OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
        p.fixNote = "then add_load it again with `body` naming one body";
        continue;
      }
      perBody[index].push_back({-1, i});
      continue;
    }
    err.clear();
    if (!ResolveFace(doc, l.face, "load " + std::to_string(i + 1), rf, &err)) {
      StudyProblem& p = add("anchor", err);
      p.loadId = l.id;
      OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
      p.fixNote = "its face is gone from the part; then add_load it again "
                  "on a face that exists (list_elements names them)";
      continue;
    }
    perBody[rf.bodyIndex].push_back({rf.faceIndex, i});
  }
  for (size_t i = 0; i < study.refinements.size(); ++i) {
    ResolvedFace rf;
    err.clear();
    if (!ResolveFace(doc, study.refinements[i].face,
                     "refinement " + std::to_string(i + 1), rf, &err)) {
      StudyProblem& p = add("refinement_anchor", err);
      OfferFix(p, FixShape::RemoveRefinement,
               {.study = sid, .name = study.refinements[i].face.name});
      p.fixNote = "its face is gone from the part";
    }
  }

  const bool thermalStudy = study.type == AnalysisType::Thermal;
  const bool gravity =
      study.gravity.x != 0 || study.gravity.y != 0 || study.gravity.z != 0;
  for (const auto& [bodyIndex, placed] : perBody) {
    const Body& body = bodies[bodyIndex];
    const auto mp = StudyMaterialRow(study, body);
    const auto material = [&](std::string why) {
      StudyProblem& p = add("material", std::move(why));
      p.body = body.name;
      OfferFix(p, FixShape::SetBodyMaterial, {.name = body.name});
      p.fixNote = "material: a library material that has the property "
                  "(describe's `materials` lists each one's numbers)";
      // The study states its own material: the number is the study's to
      // give, not the body's.
      if (study.material) {
        OfferFix(p, FixShape::SetStudyMaterial, {.study = sid});
        p.fixNote = "material: the study's own constants with the missing "
                    "one stated (young_gpa, poisson, density_kg_m3, ...), "
                    "or null for each body's library material";
      }
    };
    if (!thermalStudy)
      if (const std::string why = CADMaterials::ElasticDataRefusal(mp);
          !why.empty())
        material("body '" + body.name + "': material '" +
                 (body.material.empty() ? "default" : body.material) + "' " +
                 why);
    if (mp.density <= 0.0f && (study.type == AnalysisType::Modal || gravity))
      material(
          "body '" + body.name + "': material has no density (needed for " +
          (study.type == AnalysisType::Modal ? "modal analysis" : "gravity") +
          ")");

    bool held = false, sink = false;
    for (const Placed& pl : placed) {
      const Load& l = study.loads[pl.load];
      held = held || IsSupport(l.type);
      sink = sink || l.type == LoadType::Temperature ||
             l.type == LoadType::Convection;
    }
    if (thermalStudy && !sink) {
      StudyProblem& p =
          add("no_support",
              "body '" + body.name +
                  "': its heat has nowhere to go -- no face of it is held at "
                  "a temperature or cooled by convection, so its temperature "
                  "is not determined");
      p.body = body.name;
      OfferFix(p, FixShape::AddHeldTemperature, {.study = sid});
      p.fixNote = "face and temperature_c: the face that is held and what "
                  "at; or a convection load {film_w_m2k, ambient_c}";
    }
    if (!thermalStudy && !held && !study.freeFree) {
      StudyProblem& p = add("no_support", "body '" + body.name +
                                              "' has loads but no fixed "
                                              "support");
      p.body = body.name;
      OfferFix(p, FixShape::AddSupport, {.study = sid});
      p.fixNote = "face: the face of '" + body.name +
                  "' that is held (list_elements names them)";
    }

    for (const Placed& pl : placed) {
      const Load& l = study.loads[pl.load];
      if (pl.faceIndex < 0 || IsThermalLoad(l.type))
        continue;
      if (l.type == LoadType::Pin && study.type == AnalysisType::Modal) {
        StudyProblem& p =
            add("load_geometry",
                "load " + std::to_string(l.id) +
                    ": a modal study's supports are fixed; a pin holds where "
                    "a load presses the part onto it, and a mode has none");
        p.loadId = l.id;
        p.hasFace = true;
        p.face = l.face;
        OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
        p.fixNote = "then add_load {type: fixed} on the same face";
      }
      if (l.type != LoadType::Contact) {
        Load copy = l;
        err.clear();
        if (!CompleteLoadGeometry(FaceAt(body.shape.GetShape(), pl.faceIndex),
                                  copy, &err)) {
          StudyProblem& p = add("load_geometry", err);
          p.loadId = l.id;
          p.hasFace = true;
          p.face = l.face;
          OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
          p.fixNote =
              l.type == LoadType::Torque
                  ? "then add_load {type: torque} again with axis_origin_mm "
                    "and axis_dir, or on a cylindrical face"
              : l.type == LoadType::Remote
                  ? "then add_load {type: remote} again with point_mm"
              : l.type == LoadType::Bearing
                  ? "then add_load {type: bearing} again on a cylindrical "
                    "face, with a direction across its axis"
                  : "then add_load it again on a cylindrical face";
        }
      }
      // What only a mesh shows: a region that takes none of its face.
      if (meshes != nullptr && !l.region.IsWhole())
        for (const CheckMesh& bm : *meshes) {
          if (bm.bodyIndex != bodyIndex || bm.mesh == nullptr)
            continue;
          bool any = false;
          for (const FemMesh::BoundaryTri& tri : bm.mesh->boundary) {
            if (tri.faceIndex != pl.faceIndex)
              continue;
            glm::dvec3 c(0.0);
            for (int k = 0; k < 3; ++k)
              c += bm.mesh->nodes[tri.nodes[k]];
            if (l.region.Contains(c / 3.0)) {
              any = true;
              break;
            }
          }
          if (!any) {
            StudyProblem& p =
                add("region", "body '" + body.name + "': load " +
                                  std::to_string(l.id) +
                                  "'s region holds none of its face's mesh "
                                  "facets");
            p.loadId = l.id;
            p.hasFace = true;
            p.face = l.face;
            OfferFix(p, FixShape::RemoveLoad, {.study = sid, .load = l.id});
            p.fixNote = "then add_load it again with a `region` that "
                        "reaches the face, or a finer mesh there "
                        "(add_refinement)";
          }
        }
    }
  }

  // The backstop: what the planner refuses that is not itemised above.
  if (out.empty() && backstop) {
    StudyPlan plan;
    err.clear();
    Study scratch = original;
    if (study.type == AnalysisType::Topology) {
      // A topology run plans inside its own job; its setup rules above are
      // the ones shared with it.
    } else if (!PlanStudy(doc, scratch, plan, &err, siblings)) {
      add("plan", err);
    } else {
      // The mesh each body would be, against the instance's memory
      // (docs/simulation/README.md#the-mesh-estimate): what a run refuses
      // before Netgen starts.
      const uint64_t available = AvailableMemoryBytes();
      for (const StudyBodyPlan& bp : plan.bodies) {
        if (bp.premeshed || bp.stored || bp.shape.IsNull())
          continue;
        MeshSettings settings = bp.settings;
        if (plan.type == AnalysisType::Static &&
            plan.solver != Solver::Calculix)
          settings.solveBytesPerTet = kStaticSolveBytesPerTet;
        const MeshEstimate e = EstimateMesh(bp.shape, settings);
        TraceMemoryEstimate("mesh", 0, static_cast<uint64_t>(e.tets),
                            std::max(e.bytes, e.solveBytes));
        if (std::string why = MeshMemoryRefusal(e, available); !why.empty()) {
          // Recorded as a run's refusal is (fem::MemoryRefusal): the run
          // this check stands for would be refused on memory.
          why = RecordMeshMemoryRefusal(e, available, true, std::move(why));
          StudyProblem& p = add("mesh_memory", "body '" + bp.bodyName +
                                                   "': " + std::move(why));
          p.body = bp.bodyName;
          p.fixNote = "the message names the wall that sets the mesh; a "
                      "symmetry cut (set_sim_geometry) or a coarser "
                      "mesh_size where the size is what sets it";
        }
      }
    }
  }
  return out;
}

} // namespace fem
