// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/SimExport.h"

#include "cad/CADKernel.h"
#include "cad/MeshShape.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Spring.h"
#include "core/io/MjcfWriter.h"
#include "core/io/Serialization.h" // WriteTextAtomic, AtomicTargetOk
#include "core/io/UrdfWriter.h"
#include "core/mesh/Hull.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // PartResolverFor, AssemblyResolverFor
#include "ui/DerivedActions.h"  // RefreshLinks
#include "ui/StepExport.h"      // PartStepBodies
#include "ui/StlExport.h"       // kUnprintedDeflectionMm

#include <glm/gtc/constants.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <set>
#include <tuple>

namespace ui {

namespace {

constexpr double kMm = 1e-3;

glm::dmat4 InMetres(glm::dmat4 m) {
  m[3] = glm::dvec4(glm::dvec3(m[3]) * kMm, 1.0);
  return m;
}

float SrgbOf(float linear) {
  const float c = std::clamp(linear, 0.0f, 1.0f);
  return c <= 0.0031308f ? 12.92f * c
                         : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

// One part body's triangles, in the part's frame, metres.
struct MeshData {
  std::string name;
  std::vector<glm::vec3> vertices;
  std::vector<uint32_t> indices;
};

std::string BinaryStl(const MeshData& m) {
  std::string out(80, '\0');
  const std::string head = "Loboele " + m.name;
  std::memcpy(out.data(), head.data(), std::min<size_t>(head.size(), 79));
  const uint32_t n = static_cast<uint32_t>(m.indices.size() / 3);
  out.append(reinterpret_cast<const char*>(&n), 4);
  for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    const glm::vec3 a = m.vertices[m.indices[t]];
    const glm::vec3 b = m.vertices[m.indices[t + 1]];
    const glm::vec3 c = m.vertices[m.indices[t + 2]];
    glm::vec3 nrm = glm::cross(b - a, c - a);
    const float len = glm::length(nrm);
    nrm = len > 0.0f ? nrm / len : glm::vec3(0.0f);
    for (const glm::vec3& v : {nrm, a, b, c})
      out.append(reinterpret_cast<const char*>(&v), 12);
    out.append(2, '\0');
  }
  return out;
}

// The hull's volume over the mesh's, or 0 when either cannot be measured.
double HullOverVolume(const MeshData& m) {
  double vol = 0.0;
  for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    const glm::dvec3 a = m.vertices[m.indices[t]];
    const glm::dvec3 b = m.vertices[m.indices[t + 1]];
    const glm::dvec3 c = m.vertices[m.indices[t + 2]];
    vol += glm::dot(a, glm::cross(b, c)) / 6.0;
  }
  vol = std::abs(vol);
  if (!(vol > 0.0))
    return 0.0;
  std::vector<glm::dvec3> pts(m.vertices.begin(), m.vertices.end());
  const auto h = hull::Compute3D(pts);
  if (!h)
    return 0.0;
  double hv = 0.0;
  for (const hull::Face& f : h->faces)
    for (size_t k = 1; k + 1 < f.loop.size(); k++)
      hv += glm::dot(h->vertices[f.loop[0]],
                     glm::cross(h->vertices[f.loop[k]],
                                h->vertices[f.loop[k + 1]])) /
            6.0;
  return std::abs(hv) / vol;
}

std::string Quoted(const std::string& name, uint64_t id) {
  return name.empty() ? "#" + std::to_string(id)
                      : "'" + name + "' (id " + std::to_string(id) + ")";
}

std::optional<sim::RangeIn> Range(const Mate& m, RangedValue v, double scale) {
  const std::optional<MateRange> r = assembly::RangeOf(m, v);
  if (!r)
    return std::nullopt;
  return sim::RangeIn{r->min * scale, r->max * scale};
}

} // namespace

std::expected<SimExportResult, std::string>
ExportSim(AppState& state, SimFormat format, const SimExportOptions& options,
          const std::string& path) {
  const char* what = format == SimFormat::Mjcf ? "MJCF" : "URDF";
  // ---- Every parameter, before anything is read or written --------------
  const auto collision = sim::CollisionFromName(options.collision);
  if (!collision)
    return std::unexpected(
        "collision '" + options.collision +
        "' is not one of: " + sim::CollisionList() +
        " (hull: each part body collides as its convex hull; none: visuals "
        "only). A convex decomposition is not built in");
  const auto drivers = sim::DriversFromName(options.drivers);
  if (!drivers)
    return std::unexpected("drivers '" + options.drivers +
                           "' is not one of: " + sim::DriversList());
  if (options.deflectionMm &&
      !(std::isfinite(*options.deflectionMm) && *options.deflectionMm > 0.0))
    return std::unexpected("deflection_mm must be a positive chord deviation "
                           "in mm");
  if (options.timestepS &&
      !(std::isfinite(*options.timestepS) && *options.timestepS > 0.0 &&
        *options.timestepS <= 0.1))
    return std::unexpected("timestep_s must be a positive number of seconds, "
                           "at most 0.1");
  if (!state.assembly)
    return std::unexpected(std::string(what) +
                           " export writes an assembly: switch to an "
                           "assembly tab");
  if (std::string why; !DocumentIO::AtomicTargetOk(path, &why))
    return std::unexpected(why);

  RefreshLinks(state); // the gate: docs/modeling/derived.md#copies-that-keep-up
  const AssemblyDocument& top = *state.assembly;
  for (const assembly::SolveError& e : assembly::SolveErrorsOf(top)) {
    if (e.path.empty() && e.kind == InnerError::Kind::Mate)
      if (const Mate* m = top.FindMateById(e.id); m && !MateErrored(*m))
        continue; // a joint held apart is a check, not a broken solve
    return std::unexpected(
        "the assembly's last solve left an error, so the pose the model "
        "would start from does not hold its own constraints: " +
        assembly::SolveErrorText(e));
  }
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver asms = AssemblyResolverFor(state);
  const assembly::FlexibleExpansion ex =
      assembly::ExpandFlexible(top, parts, asms);
  const AssemblyDocument& doc = ex.doc;
  const auto flat = assembly::Flatten(top, parts, asms);
  if (!flat)
    return std::unexpected("the assembly cannot be walked: " + flat.error());
  const assembly::AssemblyMass am =
      assembly::MassProperties(top, parts, asms, LaidUpResolverFor(state));

  sim::Input in;
  const auto refOfOcc = [&](uint64_t id) {
    sim::Ref r;
    const Occurrence* o = doc.FindById(id);
    r.name = o ? o->name : std::string{};
    if (const auto it = ex.occOf.find(id); it != ex.occOf.end()) {
      r.id = it->second.second;
      r.path = {it->second.first};
    } else {
      r.id = id;
    }
    return r;
  };
  const auto labelOf = [&](uint64_t id) {
    const Occurrence* o = doc.FindById(id);
    std::string s = o ? o->name : "#" + std::to_string(id);
    if (const auto it = ex.occOf.find(id); it != ex.occOf.end())
      if (const Occurrence* root = top.FindById(it->second.first))
        s = root->name + "/" + s;
    return s;
  };
  const auto mateRef = [&](const Mate& m) {
    sim::Ref r{m.id, {}, m.name};
    if (const auto it = ex.mateOf.find(m.id); it != ex.mateOf.end()) {
      r.id = it->second.second;
      r.path = {it->second.first};
    }
    return r;
  };
  // A chain of occurrence ids from the top to the unit that moves it: the
  // root, or the moving occurrence of a flexible placement it is under.
  const auto unitOfChain = [&](const std::vector<uint64_t>& chain) {
    if (chain.empty())
      return uint64_t{0};
    if (chain.size() > 1)
      if (const auto it = ex.occIdOf.find({chain[0], chain[1]});
          it != ex.occIdOf.end())
        return it->second;
    return chain[0];
  };

  // ---- Units ---------------------------------------------------------------
  std::set<uint64_t> partsOfSprings, partsOfRoutes;
  for (const Spring& s : top.GetSprings())
    partsOfSprings.insert(s.occurrenceId);
  for (const Route& r : top.GetRoutes())
    partsOfRoutes.insert(r.occurrenceId);
  std::map<uint64_t, size_t> unitIndex;
  for (const Occurrence& o : doc.GetOccurrences()) {
    if (!o.visible || doc.OccurrenceSuppressed(o.id))
      continue;
    sim::UnitIn u;
    u.key = o.id;
    u.ref = refOfOcc(o.id);
    u.label = labelOf(o.id);
    // A spring's or a route's part is placed fixed; it rides with its end.
    u.grounded = o.fixed && !partsOfSprings.contains(o.id) &&
                 !partsOfRoutes.contains(o.id);
    unitIndex[o.id] = in.units.size();
    in.units.push_back(std::move(u));
  }
  const auto unitAt = [&](uint64_t key) -> sim::UnitIn* {
    const auto it = unitIndex.find(key);
    return it == unitIndex.end() ? nullptr : &in.units[it->second];
  };

  // Masses: mass_properties' rows, each into the unit its leaf moves with.
  for (const assembly::OccurrenceMass& row : am.occurrences) {
    sim::UnitIn* u = unitAt(unitOfChain(row.chain));
    if (u == nullptr)
      continue;
    if (!row.massKnown) {
      // A spring's or a route's part with no material is unweighed by
      // design (its definition's `material` is optional): left out of the
      // body it rides with, and said so, rather than refusing the body.
      if (!row.chain.empty() && (partsOfSprings.contains(row.chain[0]) ||
                                 partsOfRoutes.contains(row.chain[0]))) {
        in.notMapped.push_back(
            {partsOfSprings.contains(row.chain[0]) ? "spring" : "route", u->ref,
             "its part has no material, so its weight is left out of the "
             "body it rides with"});
        continue;
      }
      u->unknownMass.push_back(row.name);
      continue;
    }
    u->masses.push_back(
        {row.massG * kMm, row.centerOfMass * kMm, row.inertiaGmm2 * 1e-9});
  }
  for (const assembly::ItemMass& item : am.items) {
    if (item.hidden || item.place != "on")
      continue; // "at": the world's; "spread": in the rows already
    sim::Ref r{item.id, item.via, item.name};
    if (!item.resolved) {
      in.notMapped.push_back(
          {"mass_item", r, "left out: it does not resolve (" + item.why + ")"});
      continue;
    }
    if (sim::UnitIn* u = unitAt(unitOfChain(item.on)))
      u->masses.push_back(
          {item.massG * kMm, item.centerOfMass * kMm, item.inertiaGmm2 * 1e-9});
  }

  // Geometry: every visible leaf's bodies, each product meshed once.
  const double deflection =
      options.deflectionMm.value_or(kUnprintedDeflectionMm);
  std::vector<MeshData> meshes;
  std::map<std::tuple<uint64_t, uint64_t, std::string, bool, uint64_t>,
           std::vector<std::pair<size_t, glm::dvec4>>>
      products;
  std::map<size_t, std::pair<glm::dvec3, glm::dvec3>> boxes; // per mesh
  std::map<uint64_t, std::pair<glm::dvec3, glm::dvec3>> extents;
  for (const assembly::FlatInstance& inst : *flat) {
    if (!inst.visible || inst.part == nullptr || inst.part->IsReference())
      continue;
    std::vector<uint64_t> chain{inst.rootOccurrenceId};
    chain.insert(chain.end(), inst.innerIds.begin(), inst.innerIds.end());
    const uint64_t key = unitOfChain(chain);
    sim::UnitIn* u = unitAt(key);
    if (u == nullptr)
      continue;
    const auto pk = std::make_tuple(inst.partId, inst.configurationId,
                                    inst.material, inst.mirrored, inst.cutKey);
    auto it = products.find(pk);
    if (it == products.end()) {
      std::vector<std::pair<size_t, glm::dvec4>> list;
      for (const CADKernel::StepBody& b : PartStepBodies(
               *inst.part, static_cast<size_t>(inst.partId), inst.material)) {
        const CADShape::Mesh mesh =
            cad::IsTriangulationShape(b.shape)
                ? b.shape.GenerateMesh(deflection)
                : b.shape.GenerateMeshDetached(deflection);
        if (mesh.indices.size() < 3)
          continue;
        MeshData md;
        md.name = inst.path.substr(inst.path.rfind('/') + 1) +
                  (b.name.empty() ? "" : " " + b.name);
        glm::dvec3 lo(1e300), hi(-1e300);
        for (const auto& v : mesh.vertices) {
          md.vertices.push_back(v.position * static_cast<float>(kMm));
          lo = glm::min(lo, glm::dvec3(md.vertices.back()));
          hi = glm::max(hi, glm::dvec3(md.vertices.back()));
        }
        md.indices = mesh.indices;
        const glm::vec3 c = b.color.value_or(glm::vec3(0.8f));
        boxes[meshes.size()] = {lo, hi};
        list.push_back({meshes.size(), glm::dvec4(SrgbOf(c.r), SrgbOf(c.g),
                                                  SrgbOf(c.b), 1.0f)});
        meshes.push_back(std::move(md));
      }
      it = products.emplace(pk, std::move(list)).first;
    }
    const glm::dmat4 world = InMetres(inst.world);
    const bool visualOnly = partsOfSprings.contains(inst.rootOccurrenceId) ||
                            partsOfRoutes.contains(inst.rootOccurrenceId);
    for (const auto& [mesh, rgba] : it->second) {
      u->geoms.push_back({mesh, world, rgba, !visualOnly});
      auto& [lo, hi] =
          extents.try_emplace(key, glm::dvec3(1e300), glm::dvec3(-1e300))
              .first->second;
      const auto& [blo, bhi] = boxes[mesh];
      for (int k = 0; k < 8; k++) {
        const glm::dvec3 p((k & 1) ? bhi.x : blo.x, (k & 2) ? bhi.y : blo.y,
                           (k & 4) ? bhi.z : blo.z);
        const glm::dvec3 w(world * glm::dvec4(p, 1.0));
        lo = glm::min(lo, w);
        hi = glm::max(hi, w);
      }
    }
  }
  for (auto& [key, box] : extents)
    if (sim::UnitIn* u = unitAt(key))
      u->extentM = glm::length(box.second - box.first);

  // ---- What cannot move against what ---------------------------------------
  for (const Occurrence& o : doc.GetOccurrences())
    if (o.attachedTo != 0 && unitAt(o.id) && unitAt(o.attachedTo))
      in.merges.push_back({o.id, o.attachedTo});
  for (const Route& r : top.GetRoutes()) {
    if (r.nodes.empty() || !unitAt(r.occurrenceId))
      continue;
    std::set<uint64_t> stops;
    for (const RouteNode& n : r.nodes) {
      std::vector<uint64_t> chain{n.at.occurrenceId};
      chain.insert(chain.end(), n.at.innerPath.begin(), n.at.innerPath.end());
      stops.insert(unitOfChain(chain));
    }
    std::vector<uint64_t> first{r.nodes.front().at.occurrenceId};
    first.insert(first.end(), r.nodes.front().at.innerPath.begin(),
                 r.nodes.front().at.innerPath.end());
    in.merges.push_back({r.occurrenceId, unitOfChain(first)});
    if (stops.size() > 1)
      in.notMapped.push_back(
          {"route",
           {r.id, {}, r.name},
           "its run is written rigid with the body at its first stop, and "
           "visual only: it spans occurrences that may move apart, and a "
           "run bends where a rigid body cannot"});
  }

  // ---- Mates ----------------------------------------------------------------
  for (const Mate& m : doc.GetMates()) {
    if (doc.MateSuppressed(m.id))
      continue;
    if (!unitAt(m.a.occurrenceId) || !unitAt(m.b.occurrenceId)) {
      in.notMapped.push_back(
          {"mate", mateRef(m),
           "a side is on a hidden or suppressed occurrence, which the model "
           "does not hold"});
      continue;
    }
    std::string why;
    const auto fa =
        assembly::MateConnectorFrame(m, false, doc, parts, &why, asms);
    const auto fb =
        fa ? assembly::MateConnectorFrame(m, true, doc, parts, &why, asms)
           : std::nullopt;
    const Occurrence* oa = doc.FindById(m.a.occurrenceId);
    const Occurrence* ob = doc.FindById(m.b.occurrenceId);
    if (!fa || !fb || !oa || !ob)
      return std::unexpected("mate " + Quoted(m.name, m.id) +
                             ": a connector does not resolve" +
                             (why.empty() ? "" : " (" + why + ")"));
    sim::MateIn mi;
    mi.key = m.id;
    mi.ref = mateRef(m);
    mi.type = m.type;
    mi.joint = m.joint.has_value();
    mi.a = m.a.occurrenceId;
    mi.b = m.b.occurrenceId;
    mi.frameA = InMetres(oa->Rigid() * *fa);
    mi.frameB = InMetres(ob->Rigid() * *fb);
    mi.rotation = m.rotation;
    mi.offset = m.offset * kMm;
    mi.dx = m.dx * kMm;
    mi.dy = m.dy * kMm;
    mi.rotationRange = Range(m, RangedValue::Rotation, 1.0);
    mi.offsetRange = Range(m, RangedValue::Offset, kMm);
    mi.dxRange = Range(m, RangedValue::Dx, kMm);
    mi.dyRange = Range(m, RangedValue::Dy, kMm);
    if (m.coneRad)
      mi.coneRad = m.coneRad->value;
    in.mates.push_back(std::move(mi));
    // The configuration's hold on its values.
    if (const MateOverride* o = doc.MateOverrideFor(m.id)) {
      const Configuration* cfg = doc.ActiveConfig();
      const sim::Ref owner{cfg ? cfg->id : 0, {}, cfg ? cfg->name : ""};
      if (o->rotation &&
          (m.type == MateType::Revolute || m.type == MateType::Cylindrical ||
           m.type == MateType::Planar))
        in.holds.push_back({owner, "configuration", m.id, MateDof::Rotation,
                            o->rotation->value, true});
      if (o->offset &&
          (m.type == MateType::Slider || m.type == MateType::Cylindrical ||
           (m.type == MateType::Planar && m.offsetRange)))
        in.holds.push_back({owner, "configuration", m.id, MateDof::Offset,
                            o->offset->value * kMm, true});
    }
  }

  // ---- Relations
  // --------------------------------------------------------------
  for (const Relation& r : doc.GetRelations()) {
    if (doc.RelationSuppressed(r.id))
      continue;
    sim::RelationIn ri;
    ri.ref = {r.id, {}, r.name};
    if (const auto it = ex.relOf.find(r.id); it != ex.relOf.end()) {
      ri.ref.id = it->second.second;
      ri.ref.path = {it->second.first};
    }
    ri.kind = r.kind;
    ri.mateA = r.mateA;
    ri.mateB = r.mateB;
    ri.dofA = r.dofA;
    ri.dofB = r.dofB;
    ri.ratio = r.ratio;
    for (const RelationTerm& t : r.terms)
      ri.terms.push_back({t.mate, t.dof, t.coefficient});
    in.relations.push_back(std::move(ri));
  }

  // ---- Springs
  // ----------------------------------------------------------------
  for (const Spring& s : top.GetSprings()) {
    sim::SpringIn si;
    si.ref = {s.id, {}, s.name};
    si.kind = s.kind;
    std::string why;
    const auto ends = spring::ResolveEnds(top, s, parts, asms, &why);
    if (!ends) {
      si.unresolved = why;
      in.springs.push_back(std::move(si));
      continue;
    }
    if (s.kind == SpringKind::Torsion) {
      si.mate = s.mateId;
      // Its coil rides the hinge's a side.
      if (unitAt(s.occurrenceId) && unitAt(ends->occA))
        in.merges.push_back({s.occurrenceId, ends->occA});
      si.rateNmPerRad = s.rateNmmPerRad.value_or(0.0) * kMm;
      si.freeAngleRad = glm::radians(s.freeAngleDeg);
      si.preloadNm = s.preloadNmm * kMm;
      in.springs.push_back(std::move(si));
      continue;
    }
    const Occurrence* oa = top.FindById(ends->occA);
    const Occurrence* ob = top.FindById(ends->occB);
    if (!oa || !ob) {
      si.unresolved = "an end's occurrence is gone";
      in.springs.push_back(std::move(si));
      continue;
    }
    si.unitA = ends->occA;
    si.unitB = ends->occB;
    si.endA = glm::dvec3(oa->Rigid() * glm::dvec4(ends->localA, 1.0)) * kMm;
    si.endB = glm::dvec3(ob->Rigid() * glm::dvec4(ends->localB, 1.0)) * kMm;
    si.table = !s.table.empty();
    si.rateNPerM = s.rateNPerMm.value_or(0.0) / kMm;
    si.freeLengthM = s.freeLengthMm * kMm;
    si.preloadN = s.preloadN;
    si.dampingNsPerM = s.dampingNsPerMm / kMm;
    si.solidLengthM = spring::SolidLengthMm(s) * kMm;
    if (const auto mx = spring::MaxLengthMm(s))
      si.maxLengthM = *mx * kMm;
    if (unitAt(s.occurrenceId) && unitAt(ends->occA))
      in.merges.push_back({s.occurrenceId, ends->occA});
    in.springs.push_back(std::move(si));
  }

  // ---- Motion studies: drivers and holds
  // --------------------------------------
  for (const MotionStudy& st : top.GetMotionStudies()) {
    const sim::Ref ref{st.id, {}, st.name};
    const uint64_t mate = ex.MateId(st.driverPath, st.driverMate);
    const double scale = st.driverDof == MateDof::Offset ? kMm : 1.0;
    if (mate == 0) {
      in.notMapped.push_back(
          {"motion_study", ref, "its driver mate is not in the assembly"});
    } else {
      in.drivers.push_back(
          {ref, mate, st.driverDof, st.from * scale, st.to * scale});
    }
    for (const MotionHold& h : st.holds) {
      const uint64_t hm = ex.MateId(h.path, h.mate);
      if (hm == 0)
        continue;
      in.holds.push_back({ref, "motion_study", hm, h.dof,
                          h.value * (h.dof == MateDof::Offset ? kMm : 1.0),
                          false});
    }
  }

  sim::Options opt;
  opt.collision = *collision;
  opt.drivers = format == SimFormat::Mjcf ? *drivers : sim::Drivers::None;
  opt.floating = options.floating;
  opt.timestepS = options.timestepS;
  auto model = sim::Build(in, opt);
  if (!model)
    return std::unexpected(model.error());

  // ---- Written: the meshes the model uses, then the file ------------------
  const std::filesystem::path file(path);
  const std::string stem = file.stem().string();
  const std::string meshDirName = stem + "_meshes";
  const std::filesystem::path meshDir = file.parent_path() / meshDirName;
  std::set<size_t> used;
  for (const sim::Body& b : model->bodies)
    for (const sim::Geom& g : b.geoms)
      used.insert(g.mesh);
  std::vector<sim::MeshFile> files(meshes.size());
  for (size_t i = 0; i < meshes.size(); i++)
    files[i] = {"mesh_" + std::to_string(i), std::to_string(i) + "_" +
                                                 sim::XmlName(meshes[i].name) +
                                                 ".stl"};

  SimExportResult r;
  r.path = path;
  r.meshesDir = meshDir.string();
  r.collision = options.collision;
  r.deflectionMm = deflection;
  r.timestepS = model->timestep;
  r.timestepFrom = model->timestepFrom;
  for (size_t i = 1; i < model->bodies.size(); i++)
    r.merged.push_back({model->bodies[i].name, model->bodies[i].members});
  if (!model->bodies[0].members.empty())
    r.merged.insert(r.merged.begin(),
                    {model->bodies[0].name, model->bodies[0].members});
  if (*collision == sim::Collision::Hull) {
    std::vector<std::pair<std::string, double>> ratios;
    for (const size_t i : used)
      if (const double k = HullOverVolume(meshes[i]); k > 1.1)
        ratios.push_back({files[i].file, k});
    std::sort(ratios.begin(), ratios.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    if (ratios.size() > 5)
      ratios.resize(5);
    r.hullExcess = ratios;
  }

  std::string text;
  r.notMapped = model->notMapped;
  if (format == SimFormat::Mjcf) {
    text = sim::WriteMjcf(*model, files, stem, meshDirName);
    r.bodies = model->bodies.size() - 1;
    r.joints = model->JointCount();
    r.equalities = model->EqualityCount();
    r.tendons = model->linearTendons.size() + model->spatialTendons.size();
    r.actuators = model->actuators.size();
  } else {
    sim::UrdfText u = sim::WriteUrdf(*model, files, stem, meshDirName);
    text = std::move(u.xml);
    r.bodies = u.links;
    r.joints = u.joints;
    r.notMapped.insert(r.notMapped.end(), u.notHeld.begin(), u.notHeld.end());
  }

  std::error_code ec;
  std::filesystem::create_directories(meshDir, ec);
  if (ec)
    return std::unexpected("could not make " + meshDir.string() + ": " +
                           ec.message());
  for (const size_t i : used) {
    std::string why;
    if (!DocumentIO::WriteTextAtomic(meshDir / files[i].file,
                                     BinaryStl(meshes[i]), &why))
      return std::unexpected("could not write a mesh: " + why);
    r.meshFiles++;
  }
  if (std::string why; !DocumentIO::WriteTextAtomic(path, text, &why))
    return std::unexpected("could not write " + path + ": " + why);
  return r;
}

std::string SimExportSummary(const SimExportResult& r) {
  std::string s = std::to_string(r.bodies) + " bodies, " +
                  std::to_string(r.joints) + " joints";
  if (!r.notMapped.empty())
    s += ", " + std::to_string(r.notMapped.size()) + " not mapped";
  return s;
}

} // namespace ui
