// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Feature.h"

#include "cad/CADMaterials.h"
#include "common/Logger.h"
#include "core/AxisRef.h"
#include "core/Configuration.h"
#include "core/ElementHistory.h"
#include "core/ModelSpace.h"
#include "core/features/FrameFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/mesh/TriMesh.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>

void VisitRefs(const AxisRef& ref, const Feature::RefVisitor& visit) {
  // Only the id this KIND resolves. Moving an axis from a sketch line back to
  // X leaves sketchId set, and reporting it then would claim a dependency the
  // feature does not have — the one place over-reporting is not harmless,
  // since it would roll a sketch edit back past features that do not use it.
  // No default: a new AxisRef kind has to be answered here.
  switch (ref.kind) {
  case AxisRef::Kind::SketchLine:
    visit(ref.sketchId);
    break;
  case AxisRef::Kind::DatumAxis:
    visit(ref.datumAxisId);
    break;
  case AxisRef::Kind::X:
  case AxisRef::Kind::Y:
  case AxisRef::Kind::Z:
  case AxisRef::Kind::Custom: // written out in full: it depends on nothing
    break;
  }
}

void VisitRefs(const ElementRef& ref, const Feature::RefVisitor& visit) {
  visit(ref.featureId); // the feature whose body owns the named element
}

void VisitRefs(const std::vector<ElementRef>& refs,
               const Feature::RefVisitor& visit) {
  for (const ElementRef& r : refs)
    VisitRefs(r, visit);
}

const Feature* RegenContext::FindById(uint64_t id) const {
  if (id == 0)
    return nullptr;
  // A template's own features first: they are what its references name,
  // and none of them is ever suppressed on its own.
  if (inner != nullptr)
    for (size_t i = 0; i < innerIndex && i < inner->size(); i++)
      if ((*inner)[i]->GetId() == id)
        return (*inner)[i].get();
  for (size_t i = 0; i < currentIndex && i < features.size(); i++) {
    // A suppressed feature is invisible to references — its consumers fail
    // with their normal missing-reference errors, same rule as deletion (R1).
    if (features[i]->GetId() != id)
      continue;
    if (configuration != nullptr && configuration->Unsuppresses(id))
      return features[i].get();
    const bool suppressed =
        features[i]->IsSuppressed() ||
        (configuration != nullptr && configuration->Suppresses(id));
    return suppressed ? nullptr : features[i].get();
  }
  // A Frame an earlier Template instance publishes
  // (docs/modeling/templates.md#published-frames): a Frame offset from it, a
  // point on it, a sketch or a hole pattern standing on it name it by its
  // id, as they name the part's own. None from an instance that is off.
  for (size_t i = 0; i < currentIndex && i < features.size(); i++) {
    const auto* t = dynamic_cast<const TemplateFeature*>(features[i].get());
    if (t == nullptr ||
        (configuration != nullptr && !configuration->Unsuppresses(t->GetId()) &&
         configuration->Suppresses(t->GetId())))
      continue;
    for (const FrameFeature* fr : t->PublishedFrames())
      if (fr->GetId() == id)
        return fr;
  }
  return nullptr;
}

BoxFeature::BoxFeature(const std::string& name, const glm::dvec3& position,
                       double width, double height, double depth)
    : position(position), width(width), height(height), depth(depth) {
  m_name = name;
}

namespace {
// A stored primitive outside the model space (core/ModelSpace.h) is refused
// by name, as a Hole or a Sketch is: a cylinder at 2^53 mm reached a
// thread's geometry and took seconds, where it should have taken nothing.
bool InSpace(const glm::dvec3& v) {
  return InModelSpace(v.x) && InModelSpace(v.y) && InModelSpace(v.z);
}
std::string OutsideSpace(const char* what) {
  return std::string(what) + " is outside the " +
         std::to_string(static_cast<long>(kModelSpaceMm)) +
         " mm model space (core/ModelSpace.h)";
}
} // namespace

bool BoxFeature::Execute(RegenContext& ctx) {
  if (!InSpace(position) || !InModelSpace(width) || !InModelSpace(height) ||
      !InModelSpace(depth)) {
    SetError(OutsideSpace("its position or a size"));
    return false;
  }
  auto& bodies = ctx.bodies;
  CADShape shape = CADKernel::Instance().CreateBox(width, height, depth);
  if (!shape.IsValid()) {
    LOG_ERROR("BoxFeature '{}': invalid dimensions {}x{}x{}", m_name, width,
              height, depth);
    return false;
  }
  shape.Translate(position);
  ElementMap map;
  topo::NamePrimitiveElements(shape, std::to_string(GetId()), map);
  bodies.push_back({m_name, std::move(shape), m_material, GetId()});
  bodies.back().elementMap = std::move(map);
  return true;
}

SphereFeature::SphereFeature(const std::string& name, const glm::dvec3& center,
                             double radius)
    : center(center), radius(radius) {
  m_name = name;
}

bool SphereFeature::Execute(RegenContext& ctx) {
  if (!InSpace(center) || !InModelSpace(radius)) {
    SetError(OutsideSpace("its centre or its radius"));
    return false;
  }
  auto& bodies = ctx.bodies;
  CADShape shape = CADKernel::Instance().CreateSphere(center, radius);
  if (!shape.IsValid()) {
    LOG_ERROR("SphereFeature '{}': invalid radius {}", m_name, radius);
    return false;
  }
  ElementMap map;
  topo::NamePrimitiveElements(shape, std::to_string(GetId()), map);
  bodies.push_back({m_name, std::move(shape), m_material, GetId()});
  bodies.back().elementMap = std::move(map);
  return true;
}

CylinderFeature::CylinderFeature(const std::string& name,
                                 const glm::dvec3& center,
                                 const glm::dvec3& direction, double radius,
                                 double height)
    : center(center), direction(direction), radius(radius), height(height) {
  m_name = name;
}

bool CylinderFeature::Execute(RegenContext& ctx) {
  if (!InSpace(center) || !InSpace(direction) || !InModelSpace(radius) ||
      !InModelSpace(height)) {
    SetError(OutsideSpace("its centre, axis, radius or height"));
    return false;
  }
  auto& bodies = ctx.bodies;
  CADShape shape =
      CADKernel::Instance().CreateCylinder(center, direction, radius, height);
  if (!shape.IsValid()) {
    LOG_ERROR("CylinderFeature '{}': invalid radius {} / height {}", m_name,
              radius, height);
    return false;
  }
  ElementMap map;
  topo::NamePrimitiveElements(shape, std::to_string(GetId()), map);
  bodies.push_back({m_name, std::move(shape), m_material, GetId()});
  bodies.back().elementMap = std::move(map);
  return true;
}

std::string MeshBodyRefusal(const Body& body, const std::string& what) {
  if (!body.IsMesh())
    return "";
  const std::string head = what + " needs a B-Rep, and body '" + body.name +
                           "' is a mesh (" +
                           std::to_string(body.mesh->triangles.size()) +
                           " triangles, no faces or edges)";
  // Made one by a feature of this part: the B-Rep work belongs before it
  // (docs/modeling/README.md#after-a-cradle).
  if (!body.meshSince.empty())
    return head + " since " + body.meshSince +
           ": move this before it -- do the B-Rep work (fillets, chamfers, "
           "bosses) first, and the cradle and mesh-tool booleans last";
  return head + ": measure, section and export it as it is, or re-import a "
                "mechanical part with representation `recognize` to rebuild "
                "its faces";
}

bool BodyBounds(const Body& body, glm::dvec3& lo, glm::dvec3& hi, bool tight) {
  lo = hi = glm::dvec3(0.0);
  if (body.IsMesh()) {
    if (body.mesh->positions.empty())
      return false;
    body.mesh->Bounds(lo, hi);
    return true;
  }
  if (!body.shape.IsValid())
    return false;
  body.shape.GetBoundingBox(lo, hi, tight);
  return true;
}

namespace {

// A mesh body placed where it was placed last time is the same placed
// mesh, not a fresh copy: the contact checks file a mesh's collision tree
// by the TriMesh it was built from, and a 750k-triangle scan rebuilt its
// tree on every interference call because each call placed it anew
// (docs/inspect/README.md#mesh-bodies-in-the-contact-checks). Kept while
// its source lives, the least recently used dropped past a budget of
// triangles, so a mesh moved through a motion leaves no trail.
struct PlacedMesh {
  std::weak_ptr<const mesh::TriMesh> source;
  const mesh::TriMesh* key = nullptr;
  glm::dmat4 xf{1.0};
  std::shared_ptr<const mesh::TriMesh> placed;
  uint64_t used = 0;
};
std::mutex g_placedMutex;
std::vector<PlacedMesh> g_placed;
uint64_t g_placedClock = 0;
constexpr size_t kPlacedTriangleBudget = 4'000'000;

std::shared_ptr<const mesh::TriMesh>
PlacedMeshOf(const std::shared_ptr<const mesh::TriMesh>& source,
             const glm::dmat4& xf) {
  if (xf == glm::dmat4(1.0))
    return source;
  {
    std::lock_guard<std::mutex> lock(g_placedMutex);
    for (PlacedMesh& e : g_placed)
      if (e.key == source.get() && e.xf == xf && !e.source.expired()) {
        e.used = ++g_placedClock;
        return e.placed;
      }
  }
  auto placed =
      std::make_shared<const mesh::TriMesh>(mesh::Transformed(*source, xf));
  std::lock_guard<std::mutex> lock(g_placedMutex);
  std::erase_if(g_placed,
                [](const PlacedMesh& e) { return e.source.expired(); });
  g_placed.push_back({source, source.get(), xf, placed, ++g_placedClock});
  size_t total = 0;
  for (const PlacedMesh& e : g_placed)
    total += e.placed->triangles.size();
  while (total > kPlacedTriangleBudget && g_placed.size() > 1) {
    auto oldest =
        std::min_element(g_placed.begin(), g_placed.end() - 1,
                         [](const PlacedMesh& a, const PlacedMesh& b) {
                           return a.used < b.used;
                         });
    total -= oldest->placed->triangles.size();
    g_placed.erase(oldest);
  }
  return placed;
}

} // namespace

Body PlacedBody(const Body& body, const glm::dmat4& xf) {
  Body out = body;
  if (body.IsMesh())
    out.mesh = PlacedMeshOf(body.mesh, xf);
  else
    out.shape = body.shape.Transformed(xf);
  if (!body.hullPlanes.empty()) {
    const glm::dmat3 lin(xf);
    const double det = glm::determinant(lin);
    out.hullPlanes.clear();
    if (std::abs(det) > 1e-12) {
      const glm::dmat3 invT = glm::transpose(glm::inverse(lin));
      out.hullPlanes.reserve(body.hullPlanes.size());
      for (const Body::HullPlane& hp : body.hullPlanes) {
        const glm::dvec3 n = invT * hp.normal;
        const double len = glm::length(n);
        if (len > 1e-12) {
          const glm::dvec3 nUnit = n / len;
          const glm::dvec3 pWorld =
              glm::dvec3(xf * glm::dvec4(hp.normal * hp.offset, 1.0));
          out.hullPlanes.push_back({nUnit, glm::dot(nUnit, pWorld)});
        }
      }
    }
  }
  return out;
}

bool Feature::SetFaceAppearance(const std::string& element,
                                const Appearance& look) {
  const auto it = std::find_if(
      m_faceAppearances.begin(), m_faceAppearances.end(),
      [&](const FaceAppearance& f) { return f.element == element; });
  const bool had = it != m_faceAppearances.end();
  if (!look.Any()) {
    if (had)
      m_faceAppearances.erase(it);
  } else if (had) {
    it->look = look;
  } else {
    m_faceAppearances.push_back({element, look});
  }
  return had;
}

void Feature::SetMaterial(const std::string& material) {
  // The ONE funnel every material ingress runs through: the set_material RPC,
  // and FeatureFromJson, which is what add_feature, modify_feature and
  // document load all use. Refusing here is what closes the hole where
  // add_feature(feature={..., "material":"unobtanium"}) was accepted and the
  // bad string sat on the feature until a renderer or a mass query tripped
  // over it — the add_mate(type:"revolut") shape, RPC-reachable.
  //
  // Throws, naming what IS accepted. The empty slug stays legal and means
  // default. The GUI only ever passes MaterialLibrary::Slug() output, so it
  // cannot reach this.
  (void)CADMaterials::MaterialLibrary::MaterialTypeFromString(material);
  m_material = material;
}

std::string MassOverrideRefusal(const MassOverride& o) {
  if (o.densityKgM3 && o.massG)
    return "a mass override is a density_kg_m3 OR a mass_g, not both: a "
           "density says what the body's stuff weighs, a mass what the one "
           "body weighs";
  const auto bad = [](double v) { return !std::isfinite(v) || v <= 0.0; };
  if (o.densityKgM3 && bad(*o.densityKgM3))
    return "density_kg_m3 must be a positive number (kg/m^3: water is 1000), "
           "got " +
           std::to_string(*o.densityKgM3);
  if (o.massG && bad(*o.massG))
    return "mass_g must be a positive number (grams), got " +
           std::to_string(*o.massG);
  if (!o.Any() && (o.basis != MassBasis::Unset || !o.note.empty()))
    return "a basis or a note says where a body's mass came from: give "
           "density_kg_m3 or mass_g with it";
  return {};
}

void Feature::SetMassOverride(const MassOverride& o) {
  if (std::string why = MassOverrideRefusal(o); !why.empty())
    throw std::runtime_error(why);
  m_massOverride = o;
}
