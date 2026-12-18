// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/PatternFeature.h"

#include "core/Document.h"
#include "core/features/HolePatternFeature.h"

#include "core/ModelSpace.h"

#include "common/Logger.h"
#include "core/BodyMode.h"
#include "core/ElementOrigin.h"
#include "core/Expression.h"
#include "core/features/DatumPlaneFeature.h" // ResolveParentPlane
#include "core/features/ExtrudeFeature.h"

#include <glm/gtc/constants.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>

PatternFeature::PatternFeature(const std::string& name, PatternKind kind,
                               uint64_t sourceId)
    : kind(kind), sourceId(sourceId) {
  m_name = name;
}

namespace {

// One instance's names: the source's, with an instance suffix ("4/g7" ->
// "4/g7#2", a mirror's "#m"), so a face of the third bar is as referenceable
// as one of the first. topo::DecodeElementName reads the suffix as the
// element's pattern instance.
ElementMap Suffixed(const ElementMap& src, const std::string& tag) {
  ElementMap m;
  for (const auto& [i, n] : src.names)
    m.names[i] = n + "#" + tag;
  for (const auto& [i, n] : src.edgeNames)
    m.edgeNames[i] = n + "#" + tag;
  return m;
}

// What the seed's features wrote on its faces -- a Hole's HoleMark, a tapped
// Hole's or a Thread's ThreadMark and ThreadRegion -- for the copies to carry.
// The marks hold no geometry, only the face's name: whoever reads one finds
// the axis and the position from the face itself, so a copy's mark is the
// seed's with the copy's face. Without them CAM drilled a patterned tapped
// hole as a plain bore and listed only the seed as uncut, and a screw in a
// copy clashed with its thread.
struct SeedMarks {
  std::vector<HoleMark> holes;
  std::vector<ThreadMark> threads;
  std::vector<ThreadRegion> regions;
  bool Empty() const {
    return holes.empty() && threads.empty() && regions.empty();
  }
};

// A face's identity across copies: its name with the instance suffixes
// taken out and the modification steps after it dropped ("4/p7/bore#2;M9"
// -> "4/p7/bore"), and the last instance suffix ("2"), empty on the seed.
std::string CopyKey(const std::string& name, std::string* tag) {
  std::string out;
  tag->clear();
  int depth = 0; // inside a piece qualifier, whose names are opaque
  size_t step = std::string::npos;
  for (size_t i = 0; i < name.size();) {
    const char c = name[i];
    if (c == '[' || (c == ']' && depth > 0)) {
      depth += c == '[' ? 1 : -1;
      out += name[i++];
      continue;
    }
    if (depth > 0 || c != '#') {
      if (depth == 0 && step == std::string::npos && c == ';' &&
          i + 1 < name.size() && name[i + 1] == 'M')
        step = out.size();
      out += name[i++];
      continue;
    }
    size_t j = i + 1;
    while (j < name.size() && name[j] != ';' && name[j] != ',' &&
           name[j] != '#' && name[j] != '[')
      j++;
    *tag = name.substr(i + 1, j - i - 1);
    i = j;
  }
  if (step != std::string::npos)
    out.resize(step);
  return out;
}

// The instance suffixes a set of copies' names carry.
void CollectTags(const ElementMap& map, std::set<std::string>& tags) {
  std::string tag;
  for (const auto& [index, name] : map.names) {
    CopyKey(name, &tag);
    if (!tag.empty())
      tags.insert(tag);
  }
}

// Each body's faces that are a copy (by `tags`, and the seed itself when
// `seed`) of a marked seed face get the seed's mark, on that face. A face
// already marked keeps its own.
void CarryMarks(std::vector<Body>& bodies, const SeedMarks& marks,
                const std::set<std::string>& tags, bool seed,
                uint64_t onlyCreatedBy) {
  if (marks.Empty())
    return;
  const auto keyOf = [](const std::string& n) {
    std::string t;
    return CopyKey(n, &t);
  };
  std::string tag;
  for (Body& body : bodies) {
    if (body.reference || !body.shape.IsValid() ||
        (onlyCreatedBy != 0 && body.createdBy != onlyCreatedBy))
      continue;
    for (const auto& [index, name] : body.elementMap.names) {
      const std::string key = CopyKey(name, &tag);
      if (tag.empty() ? !seed : tags.count(tag) == 0)
        continue;
      const ElementRef here{body.createdBy, name};
      const auto same = [&here](const ElementRef& r) {
        return r.featureId == here.featureId && r.name == here.name;
      };
      for (const HoleMark& h : marks.holes) {
        if (keyOf(h.bore.name) != key ||
            std::any_of(body.holes.begin(), body.holes.end(),
                        [&](const HoleMark& o) { return same(o.bore); }))
          continue;
        body.holes.push_back(h);
        body.holes.back().bore = here;
      }
      for (const ThreadMark& t : marks.threads) {
        if (keyOf(t.face.name) != key ||
            std::any_of(body.threads.begin(), body.threads.end(),
                        [&](const ThreadMark& o) { return same(o.face); }))
          continue;
        body.threads.push_back(t);
        body.threads.back().face = here;
      }
      for (const ThreadRegion& r : marks.regions) {
        if (keyOf(r.face.name) != key ||
            std::any_of(body.threadRegions.begin(), body.threadRegions.end(),
                        [&](const ThreadRegion& o) { return same(o.face); }))
          continue;
        body.threadRegions.push_back(r);
        body.threadRegions.back().face = here;
      }
    }
  }
}

} // namespace

// The count, the reach and the step angle, refused before any copy is made:
// spacing 1e308 put copies past where OpenCASCADE can tell points apart and
// the fuse hung; angle_deg 1e308 made the second copy's angle infinity, a NaN
// rotation that hung the same way (hostile_params_smoke).
bool PatternFeature::PatternInRange(int n) {
  constexpr int kMaxCopies = 10000; // each is a boolean against the body
  // At least the seed: a count of 0 (or below) is refused, not made 1.
  if (n < 1) {
    SetError("count is the number of instances, the seed included, so 1 or "
             "more; got " +
             std::to_string(n));
    return false;
  }
  if (n > kMaxCopies) {
    SetError("a pattern makes at most " + std::to_string(kMaxCopies) +
             " copies; count is " + std::to_string(n));
    return false;
  }
  if (kind == PatternKind::Linear &&
      !InModelSpace(spacing * static_cast<double>(n - 1))) {
    SetError("the pattern reaches " + std::to_string(spacing * (n - 1)) +
             " mm (spacing x (count - 1)), past the " +
             std::to_string(static_cast<long>(kModelSpaceMm)) +
             " mm model space (core/ModelSpace.h)");
    return false;
  }
  if (kind == PatternKind::Circular &&
      !(std::isfinite(angleDeg) && std::abs(angleDeg) <= 360.0)) {
    SetError("angle_deg is the angle between neighbouring copies, within "
             "+-360; got " +
             std::to_string(angleDeg));
    return false;
  }
  return true;
}

// A Pattern or Mirror of a HolePattern is refused
// (docs/modeling/holes-and-threads.md#hole-patterns): its layout is the
// pattern's own points, which the two sides of a joint name by id, and a
// repeated or mirrored copy would be holes no id names.
static std::string HolePatternRefusal(PatternKind kind, const Feature& src) {
  if (dynamic_cast<const HolePatternFeature*>(&src) == nullptr)
    return {};
  return std::string("cannot ") +
         (kind == PatternKind::Mirror ? "mirror" : "pattern") +
         " hole pattern '" + src.GetName() + "' (" +
         std::to_string(src.GetId()) +
         "): its layout is its own points -- add the holes to it "
         "(points_mm or its sketch), or pattern the Hole drilled on it";
}

// A pattern or mirror of a MESH body (docs/interchange/README.md#mesh-bodies)
// is refused naming the body: its copies would be fused by a B-Rep boolean,
// which a body of triangles cannot take ("fusing pattern instance 2
// failed"). Asked of the bodies the pattern would repeat, before and in
// Execute alike.
static std::string MeshSeedRefusal(PatternKind kind,
                                   const std::vector<Body>& bodies,
                                   const std::vector<uint64_t>& seeds) {
  for (const Body& b : bodies) {
    if (!b.IsMesh() ||
        std::find(seeds.begin(), seeds.end(), b.createdBy) == seeds.end())
      continue;
    const char* what = kind == PatternKind::Mirror     ? "a mirror"
                       : kind == PatternKind::Circular ? "a circular pattern"
                                                       : "a linear pattern";
    return MeshBodyRefusal(b, what) +
           "; to repeat it, place the part as occurrences in an assembly, "
           "which take a mesh body as it is";
  }
  return {};
}

// A cut limited to bodies repeats as a tool that would cut every body:
// refused, saying so (docs/modeling/README.md#a-cut-limited-to-bodies).
static std::string ScopedCutRefusal(PatternKind kind, const Feature* src) {
  const auto* ext = dynamic_cast<const ExtrudeFeature*>(src);
  if (ext == nullptr || ext->cutBodies.empty())
    return {};
  return std::string("cannot ") +
         (kind == PatternKind::Mirror ? "mirror" : "pattern") + " " +
         ext->GetName() +
         ": its cut is limited to bodies, and a copy of its tool would cut "
         "every body (sketch the copies in its profile instead)";
}

std::string PatternFeature::WhyRefusedOn(const std::vector<Body>& input,
                                         const Document& doc) const {
  if (std::string why = MeshSeedRefusal(kind, input,
                                        kind == PatternKind::Mirror
                                            ? MirrorSeeds(input)
                                            : std::vector<uint64_t>{sourceId});
      !why.empty())
    return why;
  if (sourceId == 0)
    return {};
  const Feature* src = doc.FindFeatureById(sourceId);
  if (std::string why = ScopedCutRefusal(kind, src); !why.empty())
    return why;
  if (src != nullptr)
    if (std::string why = HolePatternRefusal(kind, *src); !why.empty())
      return why;
  for (const Body& b : input)
    if (b.createdBy == sourceId)
      return {};
  if (src != nullptr && src->ToolShape() != nullptr &&
      src->ToolShape()->IsValid())
    return {};
  const char* what = kind == PatternKind::Mirror ? "mirror" : "pattern";
  const std::string label =
      src != nullptr ? src->GetName() + " (" + std::to_string(sourceId) + ")"
                     : "feature " + std::to_string(sourceId);
  std::string out = std::string("cannot ") + what + " " + label +
                    ": it made no body of its own and swept no tool to repeat";
  // A Fillet, a Shell, a Draft changes the body another feature created:
  // that feature's id is the body's, and the one to pattern.
  for (const Body& b : input)
    for (const auto& [index, name] : b.elementMap.names) {
      (void)index;
      if (topo::DecodeElementName(name).madeBy != sourceId)
        continue;
      return out + "; it changed the body '" + b.name + "', created by " +
             "feature " + std::to_string(b.createdBy) + ": " + what +
             " that body with {source_id: " + std::to_string(b.createdBy) + "}";
    }
  return src == nullptr ? std::string(what) + " source feature " +
                              std::to_string(sourceId) + " does not exist"
                        : out;
}

std::vector<uint64_t>
PatternFeature::MirrorSeeds(const std::vector<Body>& bodies) const {
  std::vector<uint64_t> out;
  if (allBodies) {
    for (const Body& b : bodies)
      if (!b.reference && b.createdBy != 0 &&
          std::find(out.begin(), out.end(), b.createdBy) == out.end())
        out.push_back(b.createdBy);
    return out;
  }
  if (!sources.empty())
    return sources;
  if (sourceId != 0)
    out.push_back(sourceId);
  return out;
}

bool PatternFeature::Execute(RegenContext& ctx) {
  if (kind == PatternKind::Mirror && (allBodies || !sources.empty()))
    return ExecuteMirror(ctx);
  if (kind == PatternKind::Mirror)
    for (const Body& b : ctx.bodies)
      if (b.createdBy == sourceId) {
        if (const Feature* seed = ctx.FindById(sourceId))
          if (std::string why = HolePatternRefusal(kind, *seed); !why.empty()) {
            SetError(why);
            return false;
          }
        return ExecuteMirror(ctx);
      }
  // Collect the seed body/bodies produced by the referenced feature, each
  // with its names — an instance that arrives unnamed leaves unnamed, and a
  // face with no name cannot be picked, threaded, filleted or fitted.
  std::vector<std::pair<CADShape, ElementMap>> instances;
  for (const Body& b : ctx.bodies) {
    if (b.createdBy == sourceId) {
      // copy: the source stays until we replace it
      instances.emplace_back(b.shape, b.elementMap);
    }
  }
  // A CUT or ADD source leaves no body of its own behind to replicate —
  // replicate its TOOL instead: transformed copies of what the source just
  // swept, each applied in the source's mode (R14 for cuts). Patterned
  // holes used to refuse "source body not found", pushing every repeated
  // hole into one multi-loop sketch; so did a ring of teeth added to a
  // pinion face, which went in as one extrude per tooth.
  // A hole pattern's layout is its own points: never repeated or mirrored.
  if (const Feature* seed = ctx.FindById(sourceId))
    if (std::string why = HolePatternRefusal(kind, *seed); !why.empty()) {
      SetError(why);
      return false;
    }
  if (std::string why = MeshSeedRefusal(kind, ctx.bodies, {sourceId});
      !why.empty()) {
    SetError(why);
    return false;
  }
  const Feature* src = instances.empty() ? ctx.FindById(sourceId) : nullptr;
  if (std::string why = ScopedCutRefusal(kind, src); !why.empty()) {
    SetError(why);
    return false;
  }
  const CADShape* tool = src != nullptr ? src->ToolShape() : nullptr;
  // Nothing to repeat is the first thing wrong with a pattern, whatever its
  // step: a pattern opened on a source that failed says so, not that its
  // (underived) spacing is 0.
  if (instances.empty() && (tool == nullptr || !tool->IsValid())) {
    SetError("source body (feature " + std::to_string(sourceId) +
             ") not found — did the source feature fail? (an Extrude that "
             "cuts or adds patterns its tool instead)");
    return false;
  }
  // A step that lands every copy on the seed builds nothing while the
  // pattern reads as one that worked (a cut source only warned that its
  // copies removed nothing). `angle_deg` is the STEP between instances, so
  // six round a circle is 60 and 360 stacks all six on the first.
  if (kind != PatternKind::Mirror) {
    const int n = count;
    if (n > 1 && kind == PatternKind::Linear && std::abs(spacing) < 1e-9) {
      SetError("spacing 0 puts every copy on the seed");
      return false;
    }
    if (n > 1 && kind == PatternKind::Circular) {
      const double turn = std::fmod(std::abs(angleDeg), 360.0);
      if (turn < 1e-9 || 360.0 - turn < 1e-9) {
        char msg[200];
        std::snprintf(msg, sizeof msg,
                      "angle_deg %g puts every copy on the seed: it is the "
                      "step between instances (%d round a circle is %g)",
                      angleDeg.value, n, 360.0 / n);
        SetError(msg);
        return false;
      }
    }
  }
  if (instances.empty()) {
    const ElementMap* toolMap = src->ToolMap();
    return ExecuteToolPattern(ctx, *tool,
                              toolMap != nullptr ? *toolMap : ElementMap{},
                              src->ToolAdds());
  }
  const size_t seedCount = instances.size();

  if (kind == PatternKind::Mirror) {
    const auto plane = ResolveParentPlane(ctx, planeId, basePlane);
    if (!plane) {
      SetError("mirror plane not found");
      return false;
    }
    const glm::dvec3 o = plane->GetOrigin();
    const glm::dvec3 n = plane->GetNormal();
    for (size_t i = 0; i < seedCount; i++) {
      CADShape reflected = instances[i].first;
      reflected.Mirror(o, n);
      instances.emplace_back(std::move(reflected),
                             Suffixed(instances[i].second, "m"));
    }
  } else {
    glm::dvec3 axisOrigin{0.0};
    glm::dvec3 axisDir{1.0, 0.0, 0.0};
    if (!ResolveAxis(ctx, axis, axisOrigin, axisDir)) {
      SetError("pattern axis not found");
      return false;
    }
    // The count as evaluated (Document::Regenerate, before execution).
    const int n = count;
    if (!PatternInRange(n)) // a count, spacing or angle past what it can take
      return false;

    for (size_t i = 0; i < seedCount; i++) {
      for (int k = 1; k < n; k++) {
        CADShape copy = instances[i].first;
        if (kind == PatternKind::Linear) {
          copy.Translate(axisDir * (k * spacing));
        } else { // Circular
          copy.RotateAbout(axisOrigin, axisDir,
                           glm::radians(static_cast<double>(k) * angleDeg));
        }
        instances.emplace_back(
            std::move(copy), Suffixed(instances[i].second, std::to_string(k)));
      }
    }
  }

  // The fuse makes new bodies and drops the seeds' marks: collect them
  // first, and give them back to the seed and every copy after.
  SeedMarks marks;
  for (const Body& b : ctx.bodies) {
    if (b.createdBy != sourceId)
      continue;
    marks.holes.insert(marks.holes.end(), b.holes.begin(), b.holes.end());
    marks.threads.insert(marks.threads.end(), b.threads.begin(),
                         b.threads.end());
    marks.regions.insert(marks.regions.end(), b.threadRegions.begin(),
                         b.threadRegions.end());
  }
  std::set<std::string> tags;
  for (size_t i = seedCount; i < instances.size(); i++)
    CollectTags(instances[i].second, tags);

  // The copies are the seed's matter: its material unless this pattern sets
  // its own (Document's stamp says the same after a cached regeneration).
  std::string material = m_material;
  if (material.empty())
    for (const Body& b : ctx.bodies)
      if (b.createdBy == sourceId) {
        material = b.material;
        break;
      }
  std::string fuseErr, fuseWarning;
  const bool ok = FuseInstancesReplacingSource(
      ctx.bodies, sourceId, std::move(instances), m_name, material, GetId(),
      &fuseErr, &fuseWarning);
  if (!ok)
    SetError(fuseErr.empty() ? "pattern failed" : fuseErr);
  else if (!fuseWarning.empty())
    SetWarning(fuseWarning);
  else
    CarryMarks(ctx.bodies, marks, tags, true, GetId());
  return ok;
}

// A mirror keeps its seeds (docs/modeling/README.md#mirror). Each seed body
// stays where it is, its feature's: created_by, element names, marks and
// every reference to them unchanged. Its reflection is a body of this
// Pattern named "<seed body> #m", faces suffixed "#m", Body::mirrorOf naming
// the seed so Document's stamp gives it the seed's material and mass_g;
// where the reflection touches its own seed (a part split by the plane, a
// bracket welded to its other hand) the two fuse into the seed's body,
// which then holds two shares of its mass_g. A reflection is never fused
// with another seed's body: two bodies that touch stay two bodies, as they
// were before the mirror.
bool PatternFeature::ExecuteMirror(RegenContext& ctx) {
  // A ghost (Body::reference) named as a source reflects as a ghost: an
  // envelope or a Derived reference copy for the other hand. all_bodies
  // takes the part's matter only, as MirrorSeeds does.
  const auto Reflects = [this](const Body& b) {
    return !(b.reference && allBodies);
  };
  const std::vector<uint64_t> seeds = MirrorSeeds(ctx.bodies);
  if (seeds.empty()) {
    SetError(allBodies ? "all_bodies: the part has no body before this "
                         "mirror to reflect"
                       : "pick the bodies to mirror (sources)");
    return false;
  }
  // Every seed checked before anything changes.
  for (uint64_t id : seeds) {
    const Feature* seed = ctx.FindById(id);
    if (seed != nullptr)
      if (std::string why = HolePatternRefusal(kind, *seed); !why.empty()) {
        SetError(why);
        return false;
      }
    if (id == GetId()) {
      SetError("a mirror cannot list itself as a source");
      return false;
    }
    bool any = false;
    for (const Body& b : ctx.bodies) {
      if (b.createdBy != id || !Reflects(b))
        continue;
      any = true;
      if (b.IsMesh()) {
        SetError(MeshSeedRefusal(kind, ctx.bodies, {id}));
        return false;
      }
      if (!b.shape.IsValid()) {
        SetError(MeshBodyRefusal(b, "a mirror"));
        return false;
      }
    }
    if (!any) {
      SetError("source " +
               (seed != nullptr ? seed->TypeName() + " '" + seed->GetName() +
                                      "' (" + std::to_string(id) + ")"
                                : "feature " + std::to_string(id)) +
               " has no body here to mirror (it made none, failed, or a "
               "later feature took its body over: mirror that feature's "
               "body by its created_by)");
      return false;
    }
  }
  const auto plane = ResolveParentPlane(ctx, planeId, basePlane);
  if (!plane) {
    SetError("mirror plane not found");
    return false;
  }
  const glm::dvec3 o = plane->GetOrigin();
  const glm::dvec3 n = plane->GetNormal();
  const std::set<std::string> tags{"m"};

  std::vector<Body> copies;
  const size_t before = ctx.bodies.size();
  for (size_t i = 0; i < before; i++) {
    Body& seed = ctx.bodies[i];
    if (!Reflects(seed) ||
        std::find(seeds.begin(), seeds.end(), seed.createdBy) == seeds.end())
      continue;
    SeedMarks marks{seed.holes, seed.threads, seed.threadRegions};
    CADShape reflected = seed.shape;
    reflected.Mirror(o, n);
    ElementMap reflectedMap = Suffixed(seed.elementMap, "m");
    // Touching is decided by the union: one boolean only where the boxes
    // meet (a reflection across a plane the seed does not reach is the
    // common case, and costs none).
    glm::dvec3 amin, amax, bmin, bmax;
    seed.shape.GetBoundingBox(amin, amax);
    reflected.GetBoundingBox(bmin, bmax);
    constexpr double kTouch = 1e-6;
    const bool boxesMeet =
        amin.x <= bmax.x + kTouch && bmin.x <= amax.x + kTouch &&
        amin.y <= bmax.y + kTouch && bmin.y <= amax.y + kTouch &&
        amin.z <= bmax.z + kTouch && bmin.z <= amax.z + kTouch;
    if (boxesMeet) {
      // A checked union (CheckedBooleanNamed): a coil crossing its own
      // reflection came back from the kernel EMPTY, and was kept as the
      // seed's body with no word said
      // (docs/modeling/README.md#a-boolean-is-checked-before-it-is-kept).
      CheckedBoolean fused = CheckedBooleanNamed(
          m_name, BooleanOp::Union, seed.name, seed.shape, seed.elementMap,
          reflected, reflectedMap, GetId());
      if (!fused.refusal.empty()) {
        SetError(fused.refusal);
        return false;
      }
      if (!fused.shape.IsValid()) {
        SetError("fusing '" + seed.name + "' with its reflection failed" +
                 (fused.error.empty() ? std::string{} : ": " + fused.error));
        return false;
      }
      if (fused.fuzzy > 0.0)
        SetWarning(fused.warning);
      const size_t parts =
          seed.shape.SplitSolids().size() + reflected.SplitSolids().size();
      if (fused.shape.SplitSolids().size() < parts) {
        seed.shape = std::move(fused.shape);
        seed.elementMap = std::move(fused.map);
        seed.massShares *= 2;
        std::vector<Body> one;
        one.push_back(std::move(seed));
        CarryMarks(one, marks, tags, false, 0);
        seed = std::move(one.front());
        continue;
      }
    }
    Body copy;
    copy.name = seed.name + " #m";
    copy.shape = std::move(reflected);
    copy.material = m_material.empty() ? seed.material : m_material;
    copy.createdBy = GetId();
    copy.mirrorOf = seed.createdBy;
    copy.reference = seed.reference; // a ghost's reflection is a ghost
    copy.massShares = seed.massShares;
    copy.elementMap = std::move(reflectedMap);
    copy.appearance = seed.appearance;
    copy.hasDisplayColor = seed.hasDisplayColor;
    copy.displayColor = seed.displayColor;
    std::vector<Body> one;
    one.push_back(std::move(copy));
    CarryMarks(one, marks, tags, false, 0);
    copies.push_back(std::move(one.front()));
  }
  for (Body& c : copies)
    ctx.bodies.push_back(std::move(c));
  return true;
}

bool PatternFeature::ExecuteToolPattern(RegenContext& ctx, const CADShape& tool,
                                        const ElementMap& toolMap, bool adds) {
  const auto suffixed = [&toolMap](const std::string& tag) {
    return Suffixed(toolMap, tag);
  };
  std::vector<std::pair<CADShape, ElementMap>> cutters;
  if (kind == PatternKind::Mirror) {
    const auto plane = ResolveParentPlane(ctx, planeId, basePlane);
    if (!plane) {
      SetError("mirror plane not found");
      return false;
    }
    CADShape reflected = tool;
    reflected.Mirror(plane->GetOrigin(), plane->GetNormal());
    cutters.emplace_back(std::move(reflected), suffixed("m"));
  } else {
    glm::dvec3 axisOrigin{0.0};
    glm::dvec3 axisDir{1.0, 0.0, 0.0};
    if (!ResolveAxis(ctx, axis, axisOrigin, axisDir)) {
      SetError("pattern axis not found");
      return false;
    }
    const int n = count;
    if (!PatternInRange(n)) // a count, spacing or angle past what it can take
      return false;
    for (int k = 1; k < n; k++) { // k = 0 is the source cut itself
      CADShape copy = tool;
      if (kind == PatternKind::Linear)
        copy.Translate(axisDir * (k * spacing));
      else
        copy.RotateAbout(axisOrigin, axisDir,
                         glm::radians(static_cast<double>(k) * angleDeg));
      cutters.emplace_back(std::move(copy), suffixed(std::to_string(k)));
    }
  }
  // The source's marks (a Hole's, a tapped Hole's thread), wherever it
  // drilled them, for the copies' faces.
  SeedMarks marks;
  for (const Body& b : ctx.bodies) {
    for (const HoleMark& h : b.holes)
      if (h.featureId == sourceId)
        marks.holes.push_back(h);
    for (const ThreadMark& t : b.threads)
      if (t.featureId == sourceId)
        marks.threads.push_back(t);
    for (const ThreadRegion& r : b.threadRegions)
      if (topo::DecodeElementName(r.face.name).madeBy == sourceId)
        marks.regions.push_back(r);
  }
  std::set<std::string> tags;
  for (auto& [shape, map] : cutters) {
    CollectTags(map, tags);
    if (!ApplyBodyModeReporting(ctx.bodies, std::move(shape), std::move(map),
                                adds ? ExtrudeMode::Add : ExtrudeMode::Cut,
                                *this))
      return false;
  }
  CarryMarks(ctx.bodies, marks, tags, false, 0);
  return true;
}
