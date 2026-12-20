// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblySolve.h"
#include "core/CamProfileMath.h"
#include "core/ContactFollower.h"
#include "core/ElementHistory.h"
#include "core/Handedness.h"
#include "core/PatternMate.h"
#include "core/features/BearingFeature.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/features/RetainingRingFeature.h"
#include "core/features/SphericalFeatures.h"

#include "core/Angles.h"
#include "core/ElementOrigin.h"
#include "core/ThreadStandards.h"
#include "core/features/ThreadFeature.h"

#include "core/DatumFrame.h"
#include "core/FrameMath.h"
#include "core/features/FrameFeature.h"

#include "cad/CADKernel.h"
#include "core/Attachment.h"
#include "core/Document.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/sketch/ExternalPrint.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace assembly {

const Document* PlacedPartOf(const PartResolver& partById,
                             const Occurrence& occ) {
  if (!partById || occ.refKind != OccurrenceRef::Part)
    return nullptr;
  const Document* part = partById(occ.partId, occ.configurationId);
  if (part != nullptr && occ.mirror)
    return &part->Mirrored();
  return part;
}

bool KeepsHand(const Document* part) {
  return part != nullptr &&
         (SoleFastenerOf(part) || SoleBearingOf(part) ||
          SoleSphericalBearingOf(part) || SoleRodEndOf(part) ||
          SoleInnerRingOf(part) || SoleRetainingRingOf(part) ||
          SoleHoseClampOf(part));
}

HandedPlacement HandedStep(const glm::dmat4& local, bool parentMirrored,
                           const Occurrence& occ,
                           const PartResolver& partById) {
  if (!parentMirrored)
    return {local, occ.mirror};
  HandedPlacement out{hand::Conjugated(local), !occ.mirror};
  if (occ.refKind == OccurrenceRef::Part && !occ.mirror && partById &&
      KeepsHand(partById(occ.partId, occ.configurationId))) {
    out.local = out.local * hand::KeptHandTurn();
    out.mirrored = false;
  }
  return out;
}

std::string HandedName(const Occurrence& occ, bool parentMirrored,
                       const PartResolver& partById) {
  if (!parentMirrored || occ.mirror || occ.refKind != OccurrenceRef::Part ||
      !partById)
    return occ.name;
  const Document* part = partById(occ.partId, occ.configurationId);
  if (part == nullptr || KeepsHand(part))
    return occ.name;
  const Document::HandNames& h = part->GetHandNames();
  if (h.asModelled.empty() || h.mirrored.empty() ||
      occ.name.compare(0, h.asModelled.size(), h.asModelled) != 0)
    return occ.name;
  return h.mirrored + occ.name.substr(h.asModelled.size());
}

void DecomposeRigid(const glm::dmat4& m, glm::dvec3& position,
                    glm::dquat& orientation) {
  hand::RequireProper(m, "assembly::DecomposeRigid");
  position = glm::dvec3(m[3]);
  orientation = glm::normalize(glm::quat_cast(glm::dmat3(m)));
}

namespace {

// Whether a solved pose is the one an occurrence holds, to a nanometre and
// a nano-radian: a solve from another start (a project reopened) lands a
// few ULP off the pose it saved, and writing that would change the
// assembly's input hash and turn every requirement reading it stale on an
// open that changed nothing.
bool SamePose(const glm::dvec3& pos, const glm::dquat& rot,
              const glm::dvec3& heldPos, const glm::dquat& heldRot) {
  constexpr double kPosMm = 1e-6, kRot = 1e-9;
  if (glm::length(pos - heldPos) > kPosMm)
    return false;
  // (q and -q are one rotation)
  const glm::dquat a = glm::dot(rot, heldRot) < 0.0 ? -rot : rot;
  for (int i = 0; i < 4; i++)
    if (std::abs(a[i] - heldRot[i]) > kRot)
      return false;
  return true;
}

} // namespace

bool PoseToWrite(glm::dvec3& pos, glm::dquat& rot,
                 const AssemblyDocument& asmDoc, const Occurrence& o) {
  // Where it stood as saved first: a placement moved away and solved back,
  // or left by a motion sample a few ULP (or a quaternion's sign) off where
  // it stood, is put back on those bits.
  if (const AssemblyDocument::SettledPose* s = asmDoc.Settled(o.id);
      s != nullptr && SamePose(pos, rot, s->position, s->orientation)) {
    pos = s->position;
    rot = s->orientation;
    return pos != o.position || rot != o.orientation;
  }
  return !SamePose(pos, rot, o.position, o.orientation);
}

namespace {

struct FlattenCtx {
  const PartResolver& partById;
  const AssemblyResolver& asmById;
  int maxDepth;
  std::vector<uint64_t> stack; // assembly slot ids on the current path
  std::vector<std::string> names;
  std::vector<uint64_t> ids; // occurrence ids below the root, current path
  std::vector<FlatInstance::Level> levels; // sub-assembly placements, path
  std::vector<FlatInstance> out;
  std::string error;
  int outOfBom = 0; // placements on the current path that are not in the BOM
};

// `owner` is the placement whose sub-assembly `asmDoc` is when that
// placement is FLEXIBLE (v129): its own poses place what is inside.
// `mirrored` is the parity of the mirrors above `asmDoc`'s contents
// (docs/assemblies/README.md#mirrored-sub-assemblies).
bool FlattenInto(FlattenCtx& ctx, const AssemblyDocument& asmDoc,
                 const glm::dmat4& parentWorld, uint64_t rootOccurrenceId,
                 bool parentVisible, int depth, uint64_t configurationId,
                 const Occurrence* owner, bool mirrored);

bool DescendOccurrence(FlattenCtx& ctx, const Occurrence& occ,
                       const glm::dmat4& local, const glm::dmat4& world,
                       uint64_t rootOccurrenceId, bool visible, int depth,
                       bool mirrored) {
  const AssemblyDocument* sub = ctx.asmById(occ.partId);
  if (sub == nullptr)
    return true; // dangling: the tree still shows what remains
  // A cycle renders forever; say which reference closes it.
  for (const uint64_t onPath : ctx.stack) {
    if (onPath == occ.partId) {
      std::string chain;
      for (const std::string& n : ctx.names)
        chain += n + " -> ";
      ctx.error = "assembly reference cycle: " + chain + occ.name;
      return false;
    }
  }
  ctx.stack.push_back(occ.partId);
  ctx.names.push_back(occ.name);
  ctx.levels.push_back(
      {occ.id, occ.partId, occ.configurationId, local, occ.name, mirrored});
  // Not the root itself: the chain records what is INSIDE it.
  if (!ctx.names.empty() && ctx.names.size() > 1)
    ctx.ids.push_back(occ.id);
  // The placement chooses the sub-assembly's configuration (v56): two
  // Gangways, one "short", one "long", from one document.
  ctx.outOfBom += occ.inBom ? 0 : 1;
  const bool ok =
      FlattenInto(ctx, *sub, world, rootOccurrenceId, visible, depth + 1,
                  occ.configurationId, occ.flexible ? &occ : nullptr, mirrored);
  ctx.outOfBom -= occ.inBom ? 0 : 1;
  ctx.levels.pop_back();
  ctx.names.pop_back();
  ctx.stack.pop_back();
  if (!ctx.ids.empty() && ctx.names.size() >= 1)
    ctx.ids.pop_back();
  return ok;
}

// Where one occurrence of a level put its leaves in ctx.out, and its
// placement in that level's frame.
struct CutSpan {
  uint64_t occ = 0;
  size_t begin = 0, end = 0;
  glm::dmat4 local{1.0};
};

// `asmDoc`'s own assembly cuts (docs/assemblies/README.md#assembly-cuts) on
// the leaves this level put in ctx.out from `levelStart`: each leaf a cut
// reaches is handed out as its part's cut copy. `parentWorld` is the level's
// frame in the top's.
void ApplyCuts(FlattenCtx& ctx, const AssemblyDocument& asmDoc,
               const glm::dmat4& parentWorld, size_t levelStart,
               const std::vector<CutSpan>& spans) {
  const size_t level = ctx.levels.size();
  const auto spanOf = [&](uint64_t occ) -> const CutSpan* {
    for (const CutSpan& s : spans)
      if (s.occ == occ)
        return &s;
    return nullptr;
  };
  struct Pending {
    std::vector<assemblycut::Tool> tools;
    std::vector<uint64_t> cuts;
  };
  std::map<size_t, Pending> perLeaf;
  for (const AssemblyCut& cut : asmDoc.GetCuts()) {
    if (!assemblycut::Refusal(cut).empty())
      continue; // CutsOf says why
    glm::dmat4 planeWorld = parentWorld;
    if (cut.on != 0) {
      const CutSpan* on = spanOf(cut.on);
      if (on == nullptr)
        continue; // drawn on something no longer here: CutsOf says so
      planeWorld = parentWorld * on->local;
    }
    std::vector<size_t> leaves;
    if (cut.targets.empty()) {
      for (size_t i = levelStart; i < ctx.out.size(); i++)
        leaves.push_back(i);
    } else {
      for (const uint64_t t : cut.targets)
        if (const CutSpan* s = spanOf(t))
          for (size_t i = s->begin; i < s->end; i++)
            leaves.push_back(i);
    }
    for (const size_t i : leaves) {
      const FlatInstance& leaf = ctx.out[i];
      if (leaf.part == nullptr || leaf.part->IsReference())
        continue;
      glm::dvec3 lo(1e300), hi(-1e300);
      for (const Body& b : leaf.part->GetBodies()) {
        if (b.reference || b.IsMesh() || !b.shape.IsValid())
          continue;
        // The tight box: the conservative one is grown by tolerances, which
        // would key a plate the plane lies on apart from one it lies above.
        glm::dvec3 blo, bhi;
        b.shape.GetBoundingBox(blo, bhi, /*tight=*/true);
        lo = glm::min(lo, blo);
        hi = glm::max(hi, bhi);
      }
      if (lo.x > hi.x)
        continue; // nothing to cut
      assemblycut::Tool tool;
      if (!assemblycut::ToolIn(cut, glm::inverse(leaf.world) * planeWorld, lo,
                               hi, tool))
        continue;
      Pending& p = perLeaf[i];
      p.tools.push_back(std::move(tool));
      p.cuts.push_back(cut.id);
    }
  }
  for (auto& [i, p] : perLeaf) {
    FlatInstance& leaf = ctx.out[i];
    const Document::AssemblyCutCopy copy = leaf.part->CutByAssembly(p.tools);
    if (!copy.error.empty()) {
      leaf.cutError = copy.error;
      continue;
    }
    if (copy.doc == nullptr)
      continue; // reached nothing of it
    leaf.part = copy.doc;
    leaf.cutKey = (leaf.cutKey * 0x100000001b3ULL) ^ copy.key;
    for (size_t k = 0; k < p.cuts.size(); k++)
      if (copy.removedMm3[k] > 0.0)
        leaf.cuts.push_back({p.cuts[k], level, copy.removedMm3[k]});
  }
}

bool FlattenInto(FlattenCtx& ctx, const AssemblyDocument& asmDoc,
                 const glm::dmat4& parentWorld, uint64_t rootOccurrenceId,
                 bool parentVisible, int depth, uint64_t configurationId,
                 const Occurrence* owner, bool mirrored) {
  if (depth > ctx.maxDepth) {
    ctx.error = "assemblies nested deeper than " +
                std::to_string(ctx.maxDepth) + " levels";
    return false;
  }
  const size_t levelStart = ctx.out.size();
  std::vector<CutSpan> spans;
  if (!asmDoc.GetCuts().empty())
    spans.reserve(asmDoc.GetOccurrences().size());
  for (const Occurrence& occ : asmDoc.GetOccurrences()) {
    const size_t occStart = ctx.out.size();
    // Suppression and visibility compose down the tree: hiding a
    // sub-assembly hides everything in it.
    // `configurationId` is the one the PLACEMENT asked for (v56); 0 means
    // this document's active one, so a top-level walk is unchanged.
    const bool visible =
        parentVisible && occ.visible &&
        !asmDoc.OccurrenceSuppressedIn(configurationId, occ.id);
    // By hand: under a mirrored level the placement is S L S, and the
    // leaf's hand is the parity of the mirrors on its path.
    const HandedPlacement handed =
        HandedStep(owner != nullptr ? InnerPlacement(*owner, occ) : occ.Rigid(),
                   mirrored, occ, ctx.partById);
    const glm::dmat4& local = handed.local;
    const glm::dmat4 world = parentWorld * local;
    // The TOP-LEVEL occurrence owns everything below it — that is what makes
    // a sub-assembly one contact node, one explode step, one drawing ref.
    const uint64_t root = rootOccurrenceId ? rootOccurrenceId : occ.id;
    const std::string prefix = ctx.names.empty() ? std::string{} : [&] {
      std::string p;
      for (const std::string& n : ctx.names)
        p += n + "/";
      return p;
    }();

    if (occ.refKind == OccurrenceRef::Assembly) {
      if (!DescendOccurrence(ctx, occ, local, world, root, visible, depth,
                             handed.mirrored))
        return false;
      if (!asmDoc.GetCuts().empty())
        spans.push_back({occ.id, occStart, ctx.out.size(), local});
      continue;
    }
    const Document* part =
        ctx.partById ? ctx.partById(occ.partId, occ.configurationId) : nullptr;
    if (part == nullptr)
      continue; // dangling part reference, as today
    if (handed.mirrored)
      part = &part->Mirrored();
    FlatInstance fi;
    fi.mirrored = handed.mirrored;
    fi.partId = occ.partId;
    fi.configurationId = occ.configurationId;
    fi.material = occ.material;
    fi.part = part;
    fi.world = world;
    // Inside a mirrored unit a part that declares its hands reads by its
    // mirrored hand's name (docs/assemblies/README.md#mirroring-a-unit).
    fi.path = prefix + HandedName(occ, mirrored, ctx.partById);
    fi.rootOccurrenceId = root;
    fi.innerIds = ctx.ids;
    if (!ctx.names.empty())
      fi.innerIds.push_back(occ.id); // the leaf's own id inside its parent
    fi.visible = visible;
    fi.inBom = occ.inBom && ctx.outOfBom == 0;
    fi.levels = ctx.levels;
    fi.occurrenceId = occ.id;
    fi.local = local;
    fi.name = occ.name;
    ctx.out.push_back(std::move(fi));
    if (!asmDoc.GetCuts().empty())
      spans.push_back({occ.id, occStart, ctx.out.size(), local});
  }
  if (!asmDoc.GetCuts().empty())
    ApplyCuts(ctx, asmDoc, parentWorld, levelStart, spans);
  return true;
}
} // namespace

std::expected<std::vector<FlatInstance>, std::string>
Flatten(const AssemblyDocument& top, const PartResolver& partById,
        const AssemblyResolver& asmById, int maxDepth, bool mirrored) {
  FlattenCtx ctx{partById, asmById, maxDepth, {}, {}, {}, {}, {}, {}, 0};
  // The top itself uses its own active configuration (nobody placed it).
  if (!FlattenInto(ctx, top, glm::dmat4(1.0), 0, true, 0, 0, nullptr, mirrored))
    return std::unexpected(ctx.error);
  return ctx.out;
}

std::map<uint64_t, CutStatus> CutsOf(const AssemblyDocument& top,
                                     const std::vector<FlatInstance>& flat) {
  std::map<uint64_t, CutStatus> out;
  for (const AssemblyCut& cut : top.GetCuts())
    out[cut.id];
  for (const FlatInstance& leaf : flat)
    for (const FlatInstance::CutHit& hit : leaf.cuts)
      if (hit.level == 0)
        if (const auto it = out.find(hit.cut); it != out.end())
          it->second.leaves.push_back({leaf.path, leaf.rootOccurrenceId,
                                       leaf.innerIds, leaf.partId,
                                       hit.removedMm3});
  const auto nameOf = [&](uint64_t id) {
    const Occurrence* o = top.FindById(id);
    return o == nullptr
               ? "occurrence " + std::to_string(id)
               : "'" + (o->name.empty() ? std::to_string(id) : o->name) + "'";
  };
  for (const AssemblyCut& cut : top.GetCuts()) {
    CutStatus& st = out[cut.id];
    if (!st.leaves.empty())
      continue;
    if (std::string why = assemblycut::Refusal(cut); !why.empty()) {
      st.error = why;
      continue;
    }
    if (cut.on != 0 && top.FindById(cut.on) == nullptr) {
      st.error = "it is drawn on occurrence " + std::to_string(cut.on) +
                 ", which is not in this assembly";
      continue;
    }
    for (const uint64_t t : cut.targets)
      if (top.FindById(t) == nullptr) {
        st.error = "it names occurrence " + std::to_string(t) +
                   ", which is not in this assembly";
        break;
      }
    if (!st.error.empty())
      continue;
    for (const FlatInstance& leaf : flat) {
      const bool named = cut.targets.empty() ||
                         std::find(cut.targets.begin(), cut.targets.end(),
                                   leaf.rootOccurrenceId) != cut.targets.end();
      if (named && !leaf.cutError.empty()) {
        st.error = "cutting '" + leaf.path + "' failed: " + leaf.cutError;
        break;
      }
    }
    if (!st.error.empty())
      continue;
    std::string names;
    for (size_t i = 0; i < cut.targets.size(); i++)
      names += (i == 0                        ? ""
                : i + 1 == cut.targets.size() ? " or "
                                              : ", ") +
               nameOf(cut.targets[i]);
    st.error = "it removes nothing from " +
               (names.empty() ? std::string("any part") : names) +
               " where they stand: its outline does not pass through them";
  }
  return out;
}

namespace {
// The occurrences of `doc` one step of `ref` (from `at`) can name, each with
// where the rest of the path starts (npos at the end). A step is an id (all
// digits, up to the next "/") or a NAME -- and a name may hold a "/" itself
// (an inch thread is written "7/16-20", and a fastener is named by its
// designation), so a name is matched whole against the text and must end
// where the path does or at a "/".
struct StepMatch {
  const Occurrence* occ;
  size_t next;
};
std::vector<StepMatch> StepsInto(const AssemblyDocument& doc,
                                 const std::string& ref, size_t at,
                                 bool mirrored = false,
                                 const PartResolver& partById = {}) {
  std::vector<StepMatch> out;
  const size_t slash = ref.find('/', at);
  const std::string first = ref.substr(
      at, slash == std::string::npos ? std::string::npos : slash - at);
  const auto after = [&](size_t end) {
    return end == ref.size() ? std::string::npos : end + 1;
  };
  if (!first.empty() &&
      first.find_first_not_of("0123456789") == std::string::npos) {
    const uint64_t id = std::stoull(first);
    for (const Occurrence& o : doc.GetOccurrences())
      if (o.id == id)
        out.push_back({&o, after(at + first.size())});
  }
  for (const Occurrence& o : doc.GetOccurrences()) {
    // By its own name, or inside a mirrored unit by the name its path
    // reads (HandedName): what a finding printed is an address.
    std::string handed = HandedName(o, mirrored, partById);
    for (const std::string* name :
         std::initializer_list<const std::string*>{&o.name, &handed}) {
      if (name->empty() || ref.compare(at, name->size(), *name) != 0)
        continue;
      const size_t end = at + name->size();
      const bool already =
          std::any_of(out.begin(), out.end(), [&](const StepMatch& m) {
            return m.occ == &o && m.next == after(end);
          }); // named by its own id, or both names alike
      if ((end == ref.size() || ref[end] == '/') && !already)
        out.push_back({&o, after(end)});
    }
  }
  return out;
}

// One full reading of a path: the occurrences it steps through.
using PathReading = std::vector<const Occurrence*>;

// Every reading of `ref` from `at` down from `doc`, at most `limit` of them
// (two already say "ambiguous").
void ReadPath(const AssemblyDocument& doc, const std::string& ref, size_t at,
              const AssemblyResolver& asmById, int depthLeft,
              PathReading& stack, std::vector<PathReading>& out,
              std::string& deepest, bool mirrored,
              const PartResolver& partById) {
  for (const StepMatch& m : StepsInto(doc, ref, at, mirrored, partById)) {
    if (out.size() >= 2)
      return;
    stack.push_back(m.occ);
    if (m.next == std::string::npos) {
      out.push_back(stack);
    } else if (depthLeft > 0) {
      const AssemblyDocument* sub = m.occ->refKind == OccurrenceRef::Assembly
                                        ? asmById(m.occ->partId)
                                        : nullptr;
      if (sub != nullptr)
        ReadPath(
            *sub, ref, m.next, asmById, depthLeft - 1, stack, out, deepest,
            HandedStep(glm::dmat4(1.0), mirrored, *m.occ, partById).mirrored,
            partById);
      else if (deepest.empty())
        deepest = "'" + m.occ->name + "' is a part, so nothing is inside it";
    }
    stack.pop_back();
  }
}
} // namespace

std::expected<PathHit, std::string> ResolvePath(const AssemblyDocument& top,
                                                const std::string& ref,
                                                const PartResolver& partById,
                                                const AssemblyResolver& asmById,
                                                int maxDepth) {
  if (ref.empty() || ref.front() == '/')
    return std::unexpected("empty occurrence path");
  std::vector<PathReading> readings;
  PathReading stack;
  std::string deepest;
  ReadPath(top, ref, 0, asmById, maxDepth, stack, readings, deepest, false,
           partById);
  if (readings.size() > 1) {
    std::string a, b;
    for (const Occurrence* o : readings[0])
      a += (a.empty() ? "" : "/") + std::to_string(o->id);
    for (const Occurrence* o : readings[1])
      b += (b.empty() ? "" : "/") + std::to_string(o->id);
    return std::unexpected(
        "'" + ref + "' names more than one occurrence (ids " + a + " and " + b +
        ") -- names are not unique, and a name may hold a "
        "'/' -- use the ids instead (list_occurrences "
        "shows them)");
  }
  if (readings.empty()) {
    if (!deepest.empty())
      return std::unexpected(deepest);
    // Say how far it got: the longest prefix of whole steps that resolves.
    std::string got, missing = ref;
    const AssemblyDocument* doc = &top;
    size_t at = 0;
    while (doc != nullptr) {
      const std::vector<StepMatch> ms = StepsInto(*doc, ref, at);
      if (ms.size() != 1 || ms[0].next == std::string::npos)
        break;
      got = ref.substr(0, ms[0].next - 1);
      missing = ref.substr(ms[0].next);
      at = ms[0].next;
      doc = ms[0].occ->refKind == OccurrenceRef::Assembly
                ? asmById(ms[0].occ->partId)
                : nullptr;
    }
    if (static_cast<int>(std::count(ref.begin(), ref.end(), '/')) > maxDepth &&
        got.empty())
      return std::unexpected("occurrence path is deeper than " +
                             std::to_string(maxDepth) + " levels");
    return std::unexpected("no occurrence '" + missing + "'" +
                           (got.empty() ? "" : " inside '" + got + "'"));
  }

  PathHit hit;
  std::string canonical;
  const Occurrence* owner = nullptr; // the placement the next step is inside
  for (size_t i = 0; i < readings[0].size(); i++) {
    const Occurrence* occ = readings[0][i];
    hit.owner = i == 0 ? &top : asmById(owner->partId);
    hit.occ = occ;
    const HandedPlacement handed = HandedStep(
        owner != nullptr && owner->flexible ? InnerPlacement(*owner, *occ)
                                            : occ->Rigid(),
        hit.mirrored, *occ, partById);
    hit.world = hit.world * handed.local;
    hit.mirrored = handed.mirrored;
    owner = occ;
    if (i == 0)
      hit.rootId = occ->id;
    canonical += (canonical.empty() ? "" : "/") + std::to_string(occ->id);
  }
  hit.path = canonical;
  return hit;
}

bool WouldCycle(const AssemblyDocument& host, uint64_t hostSlotId,
                uint64_t refId, OccurrenceRef kind,
                const AssemblyResolver& asmById, std::string* why) {
  if (kind != OccurrenceRef::Assembly)
    return false;
  if (refId == hostSlotId) {
    if (why)
      *why = "an assembly cannot contain itself";
    return true;
  }
  // Does the candidate already reach the host, anywhere below it?
  std::vector<uint64_t> stack{refId};
  std::vector<uint64_t> seen;
  while (!stack.empty()) {
    const uint64_t id = stack.back();
    stack.pop_back();
    if (std::find(seen.begin(), seen.end(), id) != seen.end())
      continue;
    seen.push_back(id);
    const AssemblyDocument* doc = asmById(id);
    if (doc == nullptr)
      continue;
    for (const Occurrence& occ : doc->GetOccurrences()) {
      if (occ.refKind != OccurrenceRef::Assembly)
        continue;
      if (occ.partId == hostSlotId) {
        if (why)
          *why = "that assembly already contains this one, so placing it here "
                 "would close a cycle";
        return true;
      }
      stack.push_back(occ.partId);
    }
  }
  return false;
}

std::vector<std::pair<uint64_t, uint64_t>>
SubtreeVersions(const AssemblyDocument& top, const PartResolver& partById,
                const AssemblyResolver& asmById, int maxDepth) {
  std::vector<std::pair<uint64_t, uint64_t>> out;
  std::vector<std::pair<const AssemblyDocument*, int>> stack{{&top, 0}};
  std::vector<uint64_t> visited;
  while (!stack.empty()) {
    const auto [doc, depth] = stack.back();
    stack.pop_back();
    if (depth > maxDepth)
      continue;
    for (const Occurrence& occ : doc->GetOccurrences()) {
      if (occ.refKind == OccurrenceRef::Assembly) {
        const AssemblyDocument* sub = asmById(occ.partId);
        if (sub == nullptr)
          continue;
        // The sub's OWN version: an occurrence moved inside it changes
        // nothing about its parts, and must still restale the top.
        out.emplace_back(occ.partId, sub->Version());
        if (std::find(visited.begin(), visited.end(), occ.partId) ==
            visited.end()) {
          visited.push_back(occ.partId);
          stack.push_back({sub, depth + 1});
        }
      } else if (const Document* part = partById(occ.partId, 0)) {
        // One stamp per PART, whatever configuration a placement asks for
        // (a caller keys them by part): its Version, and its configurations'
        // revision, since editing a configuration a placement uses moves no
        // Version. Choosing another is an edit of the assembly itself.
        out.emplace_back(occ.partId,
                         part->Version() ^ (part->ConfigurationsRevision() *
                                            0x9E3779B97F4A7C15ull));
      }
    }
  }
  return out;
}

std::vector<std::pair<uint64_t, uint64_t>>
SubtreePartConfigurations(const AssemblyDocument& top,
                          const AssemblyResolver& asmById, int maxDepth) {
  std::vector<std::pair<uint64_t, uint64_t>> out;
  std::vector<std::pair<const AssemblyDocument*, int>> stack{{&top, 0}};
  std::vector<uint64_t> visited;
  while (!stack.empty()) {
    const auto [doc, depth] = stack.back();
    stack.pop_back();
    if (depth > maxDepth)
      continue;
    for (const Occurrence& occ : doc->GetOccurrences()) {
      if (occ.refKind == OccurrenceRef::Assembly) {
        const AssemblyDocument* sub = asmById ? asmById(occ.partId) : nullptr;
        if (sub != nullptr && std::find(visited.begin(), visited.end(),
                                        occ.partId) == visited.end()) {
          visited.push_back(occ.partId);
          stack.push_back({sub, depth + 1});
        }
        continue;
      }
      const std::pair<uint64_t, uint64_t> key{occ.partId, occ.configurationId};
      if (std::find(out.begin(), out.end(), key) == out.end())
        out.push_back(key);
    }
  }
  return out;
}

namespace {

// The one frame builder (core/FrameMath.h): origin, in-plane X hint, primary
// Z, columns X Y Z origin, exactly orthonormal.
glm::dmat4 FrameMatrix(const glm::dvec3& origin, const glm::dvec3& xHint,
                       const glm::dvec3& zAxis) {
  return frame::Build(origin, xHint, zAxis);
}

// Adjustment from a's connector frame to b's connector frame, composed as
// T(dx,dy,offset) · Rz(rotation) · R_ball · Flip. Each mate type uses a
// subset: fastened/revolute/slider/cylindrical leave dx=dy=0 and R_ball=I (so
// this reduces to the original T(0,0,offset)·Rz·Flip); planar adds the in-plane
// dx,dy; ball uses R_ball. An optional 180° flip about X makes two touching
// planar faces oppose normals. For a fastened mate with no flip and zero DOF
// this is the identity ⇒ the two frames coincide exactly.
glm::dmat4 MateAdjust(const Mate& m) {
  // ONE definition of this composition, in AssemblyLoopSolve — the loop solver
  // evaluates the same transform thousands of times per solve, and a second
  // copy of a transform in this codebase has drifted from the first before.
  return MateAdjustFor(m.flipped, m.rotation, m.offset, m.dx, m.dy,
                       m.ballRotation);
}

// Short, stable rendering of a millimetre figure for a mate error message.
std::string FormatMm(double mm) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4g", mm);
  return buf;
}

// "'crank pin' connector A (crank)": a mate by its name (or id), and which of
// its connectors, by the occurrence that connector sits on.
std::string SuspectLabel(const LoopTiltTrial& t,
                         const AssemblyDocument& asmDoc) {
  const Mate* m = asmDoc.FindMateById(t.mate);
  std::string s = "mate ";
  s += m != nullptr && !m->name.empty() ? "'" + m->name + "'"
                                        : "#" + std::to_string(t.mate);
  if (m == nullptr || t.connector == 0)
    return s;
  const Connector& c = t.connector == 'b' ? m->b : m->a;
  s += t.connector == 'b' ? " connector B" : " connector A";
  if (const Occurrence* o = asmDoc.FindById(c.occurrenceId))
    s += " (" + o->name + ")";
  return s;
}

std::string FormatDeg(double radians) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f", angles::ToDegrees(radians));
  return std::string(buf) + "\xC2\xB0"; // degree sign, UTF-8
}

// What a failed loop's diagnosis adds to its cut mates' error, or nothing
// when it found no single tilted connector. Several suspects are named
// together and none is picked: the numbers do not say which.
std::string LoopHint(const LoopDiagnosis& d, const AssemblyDocument& asmDoc) {
  if (d.suspects.empty())
    return "";
  if (d.suspects.size() == 1) {
    const LoopTiltTrial& t = d.suspects.front();
    return t.connector == 0
               ? "; " + SuspectLabel(t, asmDoc) +
                     " closes it if its axis tilts " + FormatDeg(t.tiltRad) +
                     " at either connector - check both"
               : "; " + SuspectLabel(t, asmDoc) + " closes it if its axis " +
                     "tilts " + FormatDeg(t.tiltRad) +
                     " - check that connector";
  }
  std::string s = "; any one of ";
  for (size_t i = 0; i < d.suspects.size(); i++) {
    if (i > 0)
      s += i + 1 == d.suspects.size() ? " or " : ", ";
    s += SuspectLabel(d.suspects[i], asmDoc) + " (" +
         FormatDeg(d.suspects[i].tiltRad) + ")";
  }
  return s + " closes it with that tilt; the loop cannot say which - check "
             "their connectors";
}

using topo::Descent;
using topo::DescentOf;

// ---- prints of imported elements (v201) ---------------------------------
//
// A print is an OCC surface or curve analysis, and a drag solves many times
// a second: both what an element under a name is now, and where a print
// went, are kept per (part instance, part version), which only a
// regeneration moves.
struct PrintKey {
  uint64_t doc, version;
  size_t body;
  bool face;
  int index;
  auto operator<=>(const PrintKey&) const = default;
};
struct FoundKey {
  uint64_t doc, version, feature;
  bool face;
  std::string shape;
  double size;
  double x, y, z;
  auto operator<=>(const FoundKey&) const = default;
};
struct FoundAt {
  size_t body;
  int index;
  std::string name;
};
constexpr size_t kPrintCacheMax = 1u << 14;
std::mutex g_printMutex;
// The element at `index` as it now is: whether it is an imported file's
// own (only those are printed), its print, and its body's diagonal, which
// the print is compared to.
struct PrintedNow {
  bool own = false;
  std::optional<sketch::ElementPrint> print;
  double diagonal = 1.0;
};

std::map<PrintKey, PrintedNow> g_printNow;
std::map<FoundKey, std::vector<FoundAt>> g_printFound;

size_t BodyIndex(const Document& part, const Body* body) {
  return static_cast<size_t>(body - part.GetBodies().data());
}

PrintedNow PrintNow(const Document& part, const Body& body, bool face,
                    int index, const std::string& name) {
  const PrintKey key{part.InstanceId(), part.Version(), BodyIndex(part, &body),
                     face, index};
  {
    std::scoped_lock lock(g_printMutex);
    if (const auto it = g_printNow.find(key); it != g_printNow.end()) {
      PrintedNow p = it->second;
      if (p.print)
        p.print->element = name;
      return p;
    }
  }
  PrintedNow p;
  p.own = sketch::IsFileOwn(
      [&](uint64_t id) -> const Feature* { return part.FindFeatureById(id); },
      name);
  if (p.own) {
    p.print = sketch::PrintAt(body, face, index, name);
    p.diagonal = sketch::PrintDiagonal(body);
  }
  std::scoped_lock lock(g_printMutex);
  if (g_printNow.size() > kPrintCacheMax)
    g_printNow.clear();
  g_printNow[key] = p;
  return p;
}

std::vector<FoundAt> FindPrintedNow(const Document& part, uint64_t feature,
                                    bool face,
                                    const sketch::ElementPrint& was) {
  const FoundKey key{
      part.InstanceId(), part.Version(), feature,        face,
      was.shape,         was.size,       was.centroid.x, was.centroid.y,
      was.centroid.z};
  {
    std::scoped_lock lock(g_printMutex);
    if (const auto it = g_printFound.find(key); it != g_printFound.end())
      return it->second;
  }
  std::vector<FoundAt> out;
  for (const sketch::Found& f : sketch::FindPrinted(
           part.GetBodies(),
           [&](uint64_t id) -> const Feature* {
             return part.FindFeatureById(id);
           },
           feature, face, was))
    out.push_back({BodyIndex(part, f.body), f.index, f.name});
  std::scoped_lock lock(g_printMutex);
  if (g_printFound.size() > kPrintCacheMax)
    g_printFound.clear();
  g_printFound[key] = out;
  return out;
}

// Checks the element at `index` (named `name`) on `*body` against its
// stored print, following it when the file moved it: `*body` and `index`
// then say where it went. `now` receives its print as it stands (empty when
// it is not an imported file's own element), `followed` the name it moved
// to. False with `why` when nothing, or more than one thing, is it.
bool CheckPrinted(const Document& part, const Body*& body, bool face,
                  int& index, const std::string& name,
                  const std::optional<sketch::ElementPrint>& stored,
                  std::optional<sketch::ElementPrint>* now,
                  std::string* followed, std::string& why) {
  const bool checked = stored && stored->element == name;
  if (!checked && now == nullptr)
    return true;
  const PrintedNow at = PrintNow(part, *body, face, index, name);
  if (!at.own)
    return true;
  std::optional<sketch::ElementPrint> current = at.print;
  if (checked &&
      !(current && sketch::SamePrint(*stored, *current, at.diagonal))) {
    std::vector<FoundAt> found =
        FindPrintedNow(part, body->createdBy, face, *stored);
    // A snap edge stays on the body its face is on.
    if (!face)
      std::erase_if(found, [&](const FoundAt& f) {
        return f.body != BodyIndex(part, body);
      });
    const char* what = face ? "face" : "snap edge";
    if (found.size() != 1) {
      why = std::string("its ") + what + " '" + name +
            "' is not the one it was picked on, " +
            sketch::Describe(*stored, face) + ": the imported file " +
            (found.empty() ? std::string("has no such ") + what + " now"
                           : "now has " + std::to_string(found.size()) +
                                 " alike, and which one is meant is not "
                                 "known") +
            " -- re-pick the connector";
      return false;
    }
    body = &part.GetBodies()[found[0].body];
    index = found[0].index;
    if (followed)
      *followed = found[0].name;
    current = *stored;
    current->element = found[0].name;
  }
  if (now)
    *now = current;
  return true;
}

void TakePrints(Connector& c, const ConnectorPrints& p) {
  if (!c.anchor.takePrints)
    return;
  const auto take = [](const ElementRef& ref,
                       std::optional<sketch::ElementPrint>& stored,
                       const std::optional<sketch::ElementPrint>& now,
                       const std::string& followed) {
    if (!followed.empty() || !now || !ref.IsSet())
      return; // a followed print is the stored one; nothing to take
    if (!stored || stored->element != ref.name)
      stored = now;
  };
  take(c.anchor.face, c.anchor.facePrint, p.face, p.faceFollowed);
  take(c.anchor.snapEdge, c.anchor.snapPrint, p.snap, p.snapFollowed);
  take(c.anchor.snapEdge2, c.anchor.snap2Print, p.snap2, p.snap2Followed);
}

} // namespace

// Whether `later` (a descendant of `name`) is a face a later feature
// generated from it: whole ";M<tag>" steps, then a ";G<tag>" one.
static bool GeneratedFrom(const std::string& name, const std::string& later) {
  size_t at = name.size();
  while (at + 2 < later.size() && later[at] == ';') {
    const char k = later[at + 1];
    if (!std::isdigit(static_cast<unsigned char>(later[at + 2])))
      return false;
    if (k == 'G')
      return true;
    if (k != 'M')
      return false;
    at = later.find(';', at + 1);
    if (at == std::string::npos)
      return false;
  }
  return false;
}

std::optional<int> FollowedFace(const ElementMap& map, const std::string& name,
                                uint64_t* splitBy) {
  if (const auto exact = map.Resolve(name))
    return exact;
  // The one face whose name is this one plus whole, unsplit `;M<tag>`
  // steps. Any other descendant beside it (a split piece) and there is no
  // one face. A face a later feature GENERATED from it (";G<tag>...": an
  // opening's wall, named by the faces it runs between) is a new face, not
  // a piece of this one.
  int descendants = 0;
  std::optional<int> modified;
  for (const auto& [idx, later] : map.names) {
    uint64_t by = 0;
    const Descent d = DescentOf(name, later, &by);
    if (d == Descent::None)
      continue;
    if (d == Descent::Other && GeneratedFrom(name, later))
      continue;
    ++descendants;
    if (d == Descent::Modified)
      modified = idx;
    if (d == Descent::Split && splitBy != nullptr && *splitBy == 0)
      *splitBy = by;
  }
  if (descendants == 1 && modified)
    return modified;
  return std::nullopt;
}

std::optional<glm::dmat4>
ConnectorLocalFrame(const Connector& c, const AssemblyDocument& asmDoc,
                    const PartResolver& partById, std::string* whyNot,
                    const AssemblyResolver& asmById, bool followModified,
                    ConnectorPrints* prints, bool jointFrame) {
  // A joint's face is followed through later modifications, as a seat's.
  followModified = followModified || jointFrame;
  const auto fail = [&](std::string why) {
    if (whyNot)
      *whyNot = std::move(why);
    return std::nullopt;
  };
  const Occurrence* occ = asmDoc.FindById(c.occurrenceId);
  if (!occ)
    return fail("its occurrence no longer exists");

  // A hole pattern's joint frame (docs/assemblies/README.md#pattern-mates):
  // resolved by id against the leaf's part like a Frame; a suppressed or
  // errored pattern refuses the mate, naming it.
  if (c.anchor.patternId != 0) {
    const auto side =
        ResolveConnectorPattern(c, asmDoc, partById, asmById, whyNot);
    if (!side)
      return std::nullopt;
    return PlacedJointFrame(*side);
  }

  // A5/v57: walk into the sub-assembly to the part the anchor means, keeping
  // the transform from the UNIT's frame down to that part. Everything below
  // then works on a part exactly as it always did, and the frame comes back
  // pre-multiplied — so the caller still just composes the occurrence matrix.
  glm::dmat4 innerXf(1.0);
  const Document* partForFace = nullptr;
  // The frame is resolved on the part AS MODELLED; a mirrored leaf -- the
  // parity of the mirrors on its path, HandedStep -- hands it back as it
  // stands on the mirror image, made proper (hand::MirroredFrame).
  bool mirroredLeaf = occ->mirror;
  const auto placed = [&](const glm::dmat4& f) -> std::optional<glm::dmat4> {
    return innerXf * (mirroredLeaf ? hand::MirroredFrame(f) : f);
  };
  if (!c.innerPath.empty()) {
    if (occ->refKind != OccurrenceRef::Assembly)
      return fail("it has a path into a sub-assembly but places a part");
    const AssemblyDocument* doc = asmById ? asmById(occ->partId) : nullptr;
    if (doc == nullptr)
      return fail("its sub-assembly is not loaded");
    const Occurrence* inner = nullptr;
    const Occurrence* owner = occ; // whose document `doc` is
    for (size_t i = 0; i < c.innerPath.size(); i++) {
      if (doc == nullptr)
        return fail("its path goes deeper than the assembly does");
      inner = doc->FindById(c.innerPath[i]);
      if (inner == nullptr)
        return fail("the part it points at inside the sub-assembly is gone");
      // A flexible placement (v129) places what is inside it at its own
      // poses, and a connector reads the unit as it stands.
      const HandedPlacement handed = HandedStep(
          owner->flexible ? InnerPlacement(*owner, *inner) : inner->Rigid(),
          mirroredLeaf, *inner, partById);
      innerXf = innerXf * handed.local;
      mirroredLeaf = handed.mirrored;
      owner = inner;
      doc = inner->refKind == OccurrenceRef::Assembly && asmById
                ? asmById(inner->partId)
                : nullptr;
    }
    // An ORIGIN anchor with a path is the origin of what the path names —
    // a part inside the unit, or a sub-assembly inside it — not the unit's
    // own origin, which it used to answer before walking the path at all.
    if (c.anchor.origin)
      return placed(glm::dmat4(1.0));
    const Document* innerPart = partById(inner->partId, inner->configurationId);
    if (innerPart == nullptr)
      return fail("the part inside the sub-assembly is not loaded");
    partForFace = innerPart; // resolve the face on the part the path names
  }
  if (c.anchor.origin)
    return placed(glm::dmat4(1.0)); // the part's coordinate origin

  const Document* part =
      partForFace ? partForFace : partById(occ->partId, occ->configurationId);
  if (!part) {
    // A5: distinguish "gone" from "it is a sub-assembly". A face anchor
    // names a face of a PART; a placed assembly has no faces of its own, and
    // saying "not loaded" sends someone looking for a missing file.
    if (occ->refKind == OccurrenceRef::Assembly)
      return fail("it references a sub-assembly, which has no faces of its "
                  "own — mate to its origin instead, or open that assembly "
                  "and mate the part inside it");
    return fail("the part document is not loaded");
  }

  // v86: a named Frame of the part — the mate as designed. Resolved by id
  // against the part's history; an errored frame refuses the mate rather
  // than handing it a stale matrix.
  if (c.anchor.frameId != 0) {
    // Or a DatumPlane / DatumAxis: a scan's fitted datums
    // (docs/modeling/README.md#datums-on-a-scan).
    std::string anchors;
    const Feature* fr = datumframe::Find(
        *part, nlohmann::json(c.anchor.frameId), anchors, /*published=*/true);
    if (fr == nullptr) {
      if (std::string why =
              datumframe::WhyNotPublished(*part, c.anchor.frameId);
          !why.empty())
        return fail("frame " + std::to_string(c.anchor.frameId) + ": " + why);
      return fail("frame " + std::to_string(c.anchor.frameId) +
                  " is not a Frame, DatumPlane or DatumAxis of its part; "
                  "there: " +
                  (anchors.empty() ? std::string("none") : anchors));
    }
    if (!fr->GetError().empty())
      return fail(std::string(datumframe::KindLabel(*fr)) + " '" +
                  fr->GetName() + "' did not resolve: " + fr->GetError());
    return placed(datumframe::Matrix(*fr));
  }

  const ElementRef& ref = c.anchor.face;
  // One feature can make several bodies -- an import makes one per solid
  // in the file, its face names carrying the body ("12/b3/..."), and a cope
  // splits its tube in two -- so the face's body is the one of them whose
  // map has it, not the first. Taking the first refused every face of an
  // imported part's second and later solids: a joint `add_mate` had just
  // found touching (docs/assemblies/README.md#joints-and-attachment).
  const Body* owner = nullptr;
  for (const Body& body : part->GetBodies()) {
    if (body.createdBy != ref.featureId)
      continue;
    if (owner == nullptr)
      owner = &body; // none has it: the first says why
    if (followModified ? FollowedFace(body.elementMap, ref.name).has_value()
                       : body.elementMap.Resolve(ref.name).has_value()) {
      owner = &body;
      break;
    }
  }
  for (const Body& body : part->GetBodies()) {
    if (&body != owner)
      continue;
    // A seat follows its face through later modifications (FollowedFace).
    auto faceIdx = followModified ? FollowedFace(body.elementMap, ref.name)
                                  : body.elementMap.Resolve(ref.name);
    if (!faceIdx) {
      // Owner found, name no longer resolves. The usual cause: a feature
      // added AFTER the mate modified the face, extending its history name
      // ("6/g1;M6" -> "6/g1;M6;M7") — suggest current names that keep the
      // failing name as a prefix. A SPLIT is said as one: "39/p1/bore;M39"
      // becoming "...;M39.0" and "...;M39.1" is a face cut in two (here a
      // hole breaking out through the part's end), which no re-pick of "the
      // new name" repairs.
      std::string similar;
      int pieces = 0;
      uint64_t splitBy = 0;
      for (const auto& [idx, name] : body.elementMap.names) {
        (void)idx;
        if (name.size() > ref.name.size() &&
            name.compare(0, ref.name.size(), ref.name) == 0) {
          if (!similar.empty())
            similar += ", ";
          similar += name;
          uint64_t by = 0;
          if (DescentOf(ref.name, name, &by) == Descent::Split) {
            ++pieces;
            if (splitBy == 0)
              splitBy = by;
          }
        }
      }
      std::string why = "face '" + ref.name + "' not found on its part";
      if (!similar.empty() && pieces > 0)
        why += "; similar: " + similar + " (feature " +
               std::to_string(splitBy) + " split the face into " +
               std::to_string(pieces) +
               " pieces, so the name means no one face — find out what cut "
               "it, or re-pick)";
      else if (!similar.empty())
        why += "; similar: " + similar +
               " (the face was modified by a later feature — update the "
               "connector to the new name)";
      return fail(std::move(why));
    }

    // A mesh body has no face to put a connector on
    // (docs/interchange/README.md#mesh-bodies).
    if (std::string why = MeshBodyRefusal(body, "a mate's connector");
        !why.empty())
      return fail(std::move(why));
    // An imported face is the one picked, or followed to where the file
    // moved it (v201).
    const Body* on = &body;
    int faceAt = *faceIdx;
    if (std::string why;
        !CheckPrinted(*part, on, true, faceAt, ref.name, c.anchor.facePrint,
                      prints ? &prints->face : nullptr,
                      prints ? &prints->faceFollowed : nullptr, why))
      return fail(std::move(why));
    faceIdx = faceAt;

    // A joint's frame stands on the face's SURFACE, not at its centroid
    // (docs/assemblies/solver.md#holding-mates; datumframe::JointFaceFrame,
    // which a HolePattern's face anchor shares): trimming the face -- a hole
    // through a welded plate, a cope on a tube -- leaves it where it was. A
    // joint holds on any face -- a tyre's bead on a toroidal seat -- and one
    // with no frame of its own holds by its part's origin: its pose is read
    // off where the parts stand, and its check is the faces' gap.
    if (jointFrame) {
      if (const auto f = datumframe::JointFaceFrame(on->shape, *faceIdx))
        return placed(*f);
      return placed(glm::dmat4(1.0));
    }
    glm::dvec3 origin, primary, xHint;
    const bool plane = on->shape.FacePlane(*faceIdx, origin, primary, xHint);
    const bool ok =
        plane || on->shape.FaceAxis(*faceIdx, origin, primary, xHint);
    if (!ok)
      return fail("face '" + ref.name +
                  "' has no connector frame (planar, cylindrical, conical, "
                  "and spherical faces do)");

    // Inference snap (A2.5 phase 4): override the origin with the snapped
    // edge's characteristic point (a hole center, etc.), keeping the face's Z
    // normal.
    if (c.anchor.snapEdge.IsSet()) {
      if (auto edgeIdx = on->elementMap.ResolveEdge(c.anchor.snapEdge.name)) {
        // An imported edge as its face is: checked, and followed.
        const Body* edgeOn = on;
        int edgeAt = *edgeIdx;
        if (std::string why;
            !CheckPrinted(*part, edgeOn, false, edgeAt, c.anchor.snapEdge.name,
                          c.anchor.snapPrint, prints ? &prints->snap : nullptr,
                          prints ? &prints->snapFollowed : nullptr, why))
          return fail(std::move(why));
        edgeIdx = edgeAt;
        glm::dvec3 snap;
        // A CORNER (v65) when a second edge is named: the vertex the two
        // share. Falls back to the first edge's own point when they share
        // none or more than one — an ambiguous pair names no single corner,
        // and a plausible guess is worse than the point that IS well defined.
        bool cornered = false;
        if (c.anchor.snapEdge2.IsSet()) {
          if (auto edgeIdx2 =
                  on->elementMap.ResolveEdge(c.anchor.snapEdge2.name)) {
            const Body* edge2On = on;
            int edge2At = *edgeIdx2;
            if (std::string why; !CheckPrinted(
                    *part, edge2On, false, edge2At, c.anchor.snapEdge2.name,
                    c.anchor.snap2Print, prints ? &prints->snap2 : nullptr,
                    prints ? &prints->snap2Followed : nullptr, why))
              return fail(std::move(why));
            cornered = on->shape.CornerPoint(*edgeIdx, edge2At, snap);
          }
        }
        if (cornered || on->shape.EdgeSnapPoint(*edgeIdx, snap))
          origin = snap;
      } else {
        // Gone, the connector is NOT the face's own frame: that is a
        // different point (the centroid), and a bolted joint snapped to its
        // hole would quietly slide the parts by the distance between them.
        return fail("its snap edge '" + c.anchor.snapEdge.name +
                    "' is not on its part any more (consumed by a later "
                    "feature, a fillet or chamfer on it?) — re-pick the "
                    "connector");
      }
    }
    // innerXf is identity unless the anchor reached into a sub-assembly, in
    // which case the frame comes back in the UNIT's space — which is what
    // the solve composes with the occurrence matrix.
    return placed(FrameMatrix(origin, xHint, /*z=*/primary));
  }
  // The usual cause: the face named by the feature that MADE it (a hole's
  // bore, a cut's wall) instead of the one that created its body; the
  // reference's feature_id is the body's created_by
  // (docs/modeling/toponaming.md). Say which id it is on.
  std::string why;
  if (topo::FindOwningBody(part->GetBodies(), ref, topo::ElementKind::Face,
                           "face", &why) == nullptr &&
      !why.empty())
    return fail(why);
  return fail("no body created by feature " + std::to_string(ref.featureId) +
              " on its part (feature deleted or contributing nothing?)");
}

std::optional<glm::dmat4>
MateConnectorFrame(const Mate& mate, bool b, const AssemblyDocument& asmDoc,
                   const PartResolver& partById, std::string* whyNot,
                   const AssemblyResolver& asmById, ConnectorPrints* prints) {
  // A fastener mate's faces are what its screw clamps: followed through
  // later modifications as a joint's are (a hole drilled through the plate
  // after the bolt went in).
  return ConnectorLocalFrame(b ? mate.b : mate.a, asmDoc, partById, whyNot,
                             asmById, mate.bolted, prints,
                             mate.joint.has_value());
}

namespace {
// One face of a seat, resolved as a mate connector on it would be. A memo
// (per ApplyAttachments call) answers a face many riders share once: every
// screw of a pattern bears on the same plate face, and resolving a face
// computes its centroid.
using FaceMemo =
    std::map<std::string, std::pair<std::optional<glm::dmat4>, std::string>>;

std::optional<glm::dmat4>
SeatFaceFrame(const ElementRef& face, const std::vector<uint64_t>& innerPath,
              const Occurrence& parent, const AssemblyDocument& asmDoc,
              const PartResolver& partById, const AssemblyResolver& asmById,
              std::string& why, FaceMemo* memo) {
  std::string key;
  if (memo != nullptr) {
    key = std::to_string(parent.id) + "/" + std::to_string(face.featureId) +
          "/" + face.name;
    for (const uint64_t step : innerPath)
      key += "|" + std::to_string(step);
    if (const auto it = memo->find(key); it != memo->end()) {
      why = it->second.second;
      return it->second.first;
    }
  }
  Connector c;
  c.occurrenceId = parent.id;
  c.innerPath = innerPath;
  c.anchor.face = face;
  const auto frame = ConnectorLocalFrame(c, asmDoc, partById, &why, asmById,
                                         /*followModified=*/true);
  if (memo != nullptr)
    (*memo)[key] = {frame, why};
  return frame;
}

std::optional<glm::dmat4> SeatFrameMemo(const AttachSeat& seat,
                                        const Occurrence& parent,
                                        const AssemblyDocument& asmDoc,
                                        const PartResolver& partById,
                                        const AssemblyResolver& asmById,
                                        std::string* whyNot, FaceMemo* memo) {
  const auto fail = [&](std::string why) -> std::optional<glm::dmat4> {
    if (whyNot)
      *whyNot = std::move(why);
    return std::nullopt;
  };
  if (!seat.IsSet())
    return fail("it names no seat");
  if (!partById)
    return fail("nothing resolves the part it is seated in");
  std::string why;
  const auto onFace = SeatFaceFrame(seat.face, seat.innerPath, parent, asmDoc,
                                    partById, asmById, why, memo);
  if (!onFace)
    return fail("its face: " + why);
  auto onAxis = SeatFaceFrame(seat.axis, seat.innerPath, parent, asmDoc,
                              partById, asmById, why, memo);
  // A bore its own feature cut in pieces ("4/p1/bore;M4" regenerating as
  // "...;M4.0" and "...;M4.1", the cylinder's seam falling elsewhere when the
  // hole moved): for the AXIS any piece is the same cylinder, so the first
  // piece stands in (docs/parts/README.md#attached-and-mated). A face seat
  // still refuses a split: its pieces are different faces.
  for (int k = 0; !onAxis && k < 8; k++) {
    ElementRef piece = seat.axis;
    piece.name += "." + std::to_string(k);
    std::string pieceWhy;
    onAxis = SeatFaceFrame(piece, seat.innerPath, parent, asmDoc, partById,
                           asmById, pieceWhy, memo);
  }
  if (!onAxis)
    return fail("its axis: " + why);
  const glm::dvec3 n = glm::normalize(glm::dvec3((*onFace)[2]));
  const glm::dvec3 inPlane((*onFace)[3]);
  const glm::dvec3 d = glm::normalize(glm::dvec3((*onAxis)[2]));
  const glm::dvec3 onLine((*onAxis)[3]);
  // Square, as a hole is to the face it opens in and a groove's floor to
  // its flank. An axis that has tilted off its face (the names now meaning
  // different faces) has no one point to seat anything at, and picking one
  // is how hardware ends up in a wall.
  const double c0 = glm::dot(d, n);
  if (std::abs(c0) < 1.0 - 1e-6)
    return fail("its axis is no longer square to its face (" +
                FormatDeg(std::acos(std::min(1.0, std::abs(c0)))) + " off)");
  const glm::dvec3 origin = onLine + d * (glm::dot(inPlane - onLine, n) / c0);
  // The twist about the axis from the PARENT's axes, never a face's own
  // parametrization, which a regeneration is free to change.
  const glm::dvec3 xHint = std::abs(n.x) < 0.9 ? glm::dvec3(1.0, 0.0, 0.0)
                                               : glm::dvec3(0.0, 1.0, 0.0);
  return FrameMatrix(origin, xHint, n);
}
} // namespace

std::optional<glm::dmat4>
InnerPartFrame(const Occurrence& parent, const std::vector<uint64_t>& innerPath,
               const AssemblyDocument& asmDoc, const PartResolver& partById,
               const AssemblyResolver& asmById, std::string* whyNot) {
  Connector c;
  c.occurrenceId = parent.id;
  c.innerPath = innerPath;
  c.anchor.origin = true;
  return ConnectorLocalFrame(c, asmDoc, partById, whyNot, asmById);
}

std::optional<glm::dmat4>
SeatFrame(const AttachSeat& seat, const Occurrence& parent,
          const AssemblyDocument& asmDoc, const PartResolver& partById,
          const AssemblyResolver& asmById, std::string* whyNot) {
  return SeatFrameMemo(seat, parent, asmDoc, partById, asmById, whyNot,
                       nullptr);
}

bool SeatRider(const AssemblyDocument& asmDoc, Occurrence& rider,
               const AttachSeat& seat, const PartResolver& partById,
               const AssemblyResolver& asmById, std::string* whyNot) {
  const Occurrence* parent =
      rider.attachedTo != 0 ? asmDoc.FindById(rider.attachedTo) : nullptr;
  if (parent == nullptr) {
    if (whyNot)
      *whyNot = "it rides on nothing";
    return false;
  }
  const auto frame =
      SeatFrame(seat, *parent, asmDoc, partById, asmById, whyNot);
  if (!frame)
    return false;
  glm::dvec3 pos;
  glm::dquat rot;
  DecomposeRigid(glm::inverse(parent->Rigid() * *frame) * rider.Rigid(), pos,
                 rot);
  rider.attachSeat = seat;
  rider.seatCacheDoc = 0; // a new seat: resolve it afresh
  rider.attachOffset = pos;
  rider.attachRotation = rot;
  rider.attachWarning.clear();
  rider.attachError.clear();
  return true;
}

namespace {
// The parts under `parent` a hole can be in, each with its placement in the
// parent's space and the path a Connector names it by.
struct HoleLeaf {
  const Document* part = nullptr;
  glm::dmat4 unit{1.0};
  std::vector<uint64_t> innerPath;
};

std::vector<HoleLeaf> LeavesOf(const AssemblyDocument& asmDoc,
                               const Occurrence& parent,
                               const PartResolver& partById,
                               const AssemblyResolver& asmById) {
  std::vector<HoleLeaf> out;
  if (!partById)
    return out;
  if (parent.refKind == OccurrenceRef::Part) {
    if (const Document* part = PlacedPartOf(partById, parent))
      out.push_back({part, glm::dmat4(1.0), {}});
    return out;
  }
  const auto flat = Flatten(asmDoc, partById, asmById);
  if (!flat)
    return out;
  const glm::dmat4 toUnit = glm::inverse(parent.Rigid());
  for (const FlatInstance& inst : *flat)
    if (inst.rootOccurrenceId == parent.id && inst.part != nullptr)
      out.push_back({inst.part, toUnit * inst.world, inst.innerIds});
  return out;
}

// The part inside the sub-assembly `parent` places that a piece at
// `riderWorld` sits on: the one whose box holds its origin (to within what
// a pose written in floats agrees to), the smallest such box when several
// do (a clip on a wheel inside the housing's box is on the wheel). Its path
// and its display name; nullopt on a part placement, or on nothing.
std::optional<std::pair<std::vector<uint64_t>, std::string>>
LeafUnder(const AssemblyDocument& asmDoc, const Occurrence& parent,
          const glm::dmat4& riderWorld, const PartResolver& partById,
          const AssemblyResolver& asmById) {
  if (parent.refKind != OccurrenceRef::Assembly)
    return std::nullopt;
  constexpr double kOn = 1e-3; // mm
  const glm::dvec3 at(glm::inverse(parent.Rigid()) * riderWorld[3]);
  const HoleLeaf* best = nullptr;
  double bestVolume = 0.0;
  const std::vector<HoleLeaf> leaves =
      LeavesOf(asmDoc, parent, partById, asmById);
  for (const HoleLeaf& leaf : leaves) {
    if (leaf.innerPath.empty())
      continue;
    glm::dvec3 lo, hi;
    if (!Measure::WorldBounds(leaf.part->GetBodies(), leaf.unit, lo, hi))
      continue;
    if (glm::any(glm::lessThan(at, lo - kOn)) ||
        glm::any(glm::greaterThan(at, hi + kOn)))
      continue;
    const glm::dvec3 d = hi - lo;
    const double volume = d.x * d.y * d.z;
    if (best == nullptr || volume < bestVolume) {
      best = &leaf;
      bestVolume = volume;
    }
  }
  if (best == nullptr)
    return std::nullopt;
  // The name of the part it names, as the sub-assembly calls it.
  std::string name;
  const AssemblyDocument* doc = asmById ? asmById(parent.partId) : nullptr;
  for (const uint64_t id : best->innerPath) {
    const Occurrence* o = doc ? doc->FindById(id) : nullptr;
    if (o == nullptr)
      break;
    name = o->name;
    doc = o->refKind == OccurrenceRef::Assembly && asmById ? asmById(o->partId)
                                                           : nullptr;
  }
  if (name.empty())
    name = "occurrence " + std::to_string(best->innerPath.back());
  return std::make_pair(best->innerPath, name);
}
} // namespace

std::optional<AttachSeat>
FindHoleSeat(const AssemblyDocument& asmDoc, const Occurrence& parent,
             const glm::dmat4& riderWorld, const PartResolver& partById,
             const AssemblyResolver& asmById, std::string* whyNot) {
  const auto fail = [&](std::string why) -> std::optional<AttachSeat> {
    if (whyNot)
      *whyNot = std::move(why);
    return std::nullopt;
  };
  const std::vector<HoleLeaf> leaves =
      LeavesOf(asmDoc, parent, partById, asmById);
  if (leaves.empty())
    return fail("its part is not loaded");
  // The piece's axis in the parent's space: a fastener's origin is its
  // bearing face and its Z the axis it sits on.
  const glm::dmat4 rider = glm::inverse(parent.Rigid()) * riderWorld;
  const glm::dvec3 at(rider[3]);
  const glm::dvec3 axis = glm::normalize(glm::dvec3(rider[2]));
  // Coincidence, not a design size: what OCC's exact geometry and a pose
  // written in floats agree to.
  constexpr double kOn = 1e-3;     // mm
  constexpr double kSquare = 1e-6; // 1 - |cos|
  const auto offAxis = [&](const glm::dvec3& p) {
    const glm::dvec3 v = p - at;
    return glm::length(v - glm::dot(v, axis) * axis);
  };

  struct Face {
    const HoleLeaf* leaf;
    const Body* body;
    int index;
    double s;
    glm::dvec3 point, normal;
  };
  // Only the faces whose boxes the axis passes through can be the seat or
  // the bore (each has a circle centred on the axis): a body's faces are
  // filtered by their boxes before any is asked what it is. Asking every
  // face of every part in a unit put a 71,000-face vendor import beside a
  // drilled plate through minutes of face walks for one screw
  // (docs/parts/README.md#attached-and-mated).
  const auto nearAxis = [&](const HoleLeaf& leaf, const Body& body) {
    const glm::dmat4 toBody = glm::inverse(leaf.unit);
    return body.shape.FacesNearLine(glm::dvec3(toBody * glm::dvec4(at, 1.0)),
                                    glm::dvec3(toBody * glm::dvec4(axis, 0.0)),
                                    kOn);
  };
  std::optional<Face> best;
  std::vector<CADShape::FaceSnap> snaps;
  for (const HoleLeaf& leaf : leaves) {
    for (const Body& body : leaf.part->GetBodies()) {
      if (body.reference)
        continue;
      for (const int index : nearAxis(leaf, body)) {
        if (body.elementMap.NameOf(index) == nullptr)
          continue;
        glm::dvec3 c, n, u;
        if (!body.shape.FacePlane(index, c, n, u))
          continue;
        const glm::dvec3 nu =
            glm::normalize(glm::dvec3(leaf.unit * glm::dvec4(n, 0.0)));
        if (std::abs(glm::dot(nu, axis)) < 1.0 - kSquare)
          continue;
        const glm::dvec3 cu(leaf.unit * glm::dvec4(c, 1.0));
        // The piece stands on the face's OUTSIDE, on it or beyond it by
        // what is stacked between (a washer under a head).
        const double s = glm::dot(at - cu, nu);
        if (s < -kOn || (best && s >= best->s))
          continue;
        // ...and the face is this hole's: a circle of its edge on the axis.
        snaps.clear();
        body.shape.FaceSnapPoints(index, snaps);
        const bool rimmed =
            std::any_of(snaps.begin(), snaps.end(), [&](const auto& sp) {
              return sp.circleCenter &&
                     offAxis(glm::dvec3(leaf.unit *
                                        glm::dvec4(sp.point, 1.0))) < kOn;
            });
        if (rimmed)
          best = Face{&leaf, &body, index, s, cu, nu};
      }
    }
  }
  if (!best)
    return fail("no face of " + parent.name +
                " with a hole on the piece's axis faces it");

  // The bore: coaxial, and opening in that face's plane. A cylinder running
  // INTO the material first (the bore under a counterbore floor), then any
  // cylinder, then a cone (a countersink, whose rim is on the face).
  const HoleLeaf& leaf = *best->leaf;
  const Body& body = *best->body;
  int bore = -1;
  int rank = 4;
  for (const int index : nearAxis(leaf, body)) {
    if (body.elementMap.NameOf(index) == nullptr)
      continue;
    glm::dvec3 o, a, x;
    if (body.shape.FacePlane(index, o, a, x) ||
        !body.shape.FaceAxis(index, o, a, x))
      continue;
    const auto info = Measure::DescribeFaceAt(body, index);
    if (!info || (info->kind != "cylinder" && info->kind != "cone"))
      continue;
    const glm::dvec3 au =
        glm::normalize(glm::dvec3(leaf.unit * glm::dvec4(a, 0.0)));
    if (std::abs(glm::dot(au, axis)) < 1.0 - kSquare ||
        offAxis(glm::dvec3(leaf.unit * glm::dvec4(o, 1.0))) > kOn)
      continue;
    snaps.clear();
    body.shape.FaceSnapPoints(index, snaps);
    bool inPlane = false, behind = false;
    for (const auto& sp : snaps) {
      if (!sp.circleCenter)
        continue;
      const double h = glm::dot(
          glm::dvec3(leaf.unit * glm::dvec4(sp.point, 1.0)) - best->point,
          best->normal);
      inPlane |= std::abs(h) < kOn;
      behind |= h < -kOn;
    }
    if (!inPlane)
      continue;
    const int r = info->kind == "cylinder" ? (behind ? 0 : 1) : 2;
    if (r < rank) {
      rank = r;
      bore = index;
    }
  }
  if (bore < 0)
    return fail("the face it bears on in " + parent.name +
                " has no bore on the piece's axis");
  AttachSeat seat;
  seat.face = ElementRef{body.createdBy, body.elementMap.names.at(best->index)};
  seat.axis = ElementRef{body.createdBy, body.elementMap.names.at(bore)};
  seat.innerPath = leaf.innerPath;
  return seat;
}

bool BindRiderToHole(const AssemblyDocument& asmDoc, Occurrence& rider,
                     const PartResolver& partById,
                     const AssemblyResolver& asmById) {
  rider.attachSearched = true;
  const Occurrence* parent =
      rider.attachedTo != 0 ? asmDoc.FindById(rider.attachedTo) : nullptr;
  if (parent == nullptr)
    return false;
  std::string why;
  const auto seat =
      FindHoleSeat(asmDoc, *parent, rider.Rigid(), partById, asmById, &why);
  if (!seat || !SeatRider(asmDoc, rider, *seat, partById, asmById, &why)) {
    // No hole, but on a sub-assembly placement it still sits ON one part
    // inside it: it rides that part's frame, so a flexible placement
    // moving the part (a wheel heaving in its corner) moves it too, as it
    // would a seated rider (docs/parts/README.md#attached-and-mated).
    std::string on = parent->name;
    if (const auto leaf =
            LeafUnder(asmDoc, *parent, rider.Rigid(), partById, asmById)) {
      std::string frameWhy;
      if (const auto frame = InnerPartFrame(*parent, leaf->first, asmDoc,
                                            partById, asmById, &frameWhy)) {
        glm::dvec3 pos;
        glm::dquat rot;
        DecomposeRigid(glm::inverse(parent->Rigid() * *frame) * rider.Rigid(),
                       pos, rot);
        rider.attachSeat = AttachSeat{};
        rider.attachSeat.innerPath = leaf->first;
        rider.seatCacheDoc = 0;
        rider.attachOffset = pos;
        rider.attachRotation = rot;
        rider.attachError.clear();
        on = leaf->second + " in " + parent->name;
      }
    }
    rider.attachWarning = "rides " + on + " at a fixed offset: " + why +
                          ", so it will not follow a hole if the part changes";
    return false;
  }
  return true;
}

int BindRidersToHoles(AssemblyDocument& asmDoc, const PartResolver& partById,
                      const AssemblyResolver& asmById) {
  int bound = 0;
  for (Occurrence& o : asmDoc.GetOccurrences()) {
    if (o.attachedTo == 0 || o.attachSeat.IsSet() || o.attachSearched)
      continue;
    const Occurrence* parent = asmDoc.FindById(o.attachedTo);
    if (parent == nullptr || parent->attachedTo != 0)
      continue; // ApplyAttachments leaves these alone too
    // Where the old offset puts it NOW: the parent may have moved since the
    // rider's pose was written (and the part inside it it rides, v292).
    glm::dmat4 inner(1.0);
    if (!o.attachSeat.innerPath.empty()) {
      const auto frame = InnerPartFrame(*parent, o.attachSeat.innerPath, asmDoc,
                                        partById, asmById);
      if (!frame)
        continue; // ApplyAttachments says why
      inner = *frame;
    }
    DecomposeRigid(parent->Rigid() * inner *
                       glm::translate(glm::dmat4(1.0), o.attachOffset) *
                       glm::mat4_cast(o.attachRotation),
                   o.position, o.orientation);
    if (BindRiderToHole(asmDoc, o, partById, asmById))
      bound++;
  }
  return bound;
}

int ApplyAttachments(AssemblyDocument& asmDoc, const PartResolver& partById,
                     const AssemblyResolver& asmById, int* errored) {
  int moved = 0;
  int failed = 0;
  FaceMemo memo;
  for (Occurrence& o : asmDoc.GetOccurrences()) {
    if (o.attachedTo == 0)
      continue;
    const Occurrence* parent = asmDoc.FindById(o.attachedTo);
    if (parent == nullptr)
      continue; // the parent went; the rider keeps its last pose
    if (parent->attachedTo != 0)
      continue; // one level (see the header)
    glm::dmat4 seat(1.0);
    if (o.attachSeat.IsSet()) {
      // The part the seat is in, when the parent places one directly: what
      // the cached frame was resolved against. A path into a sub-assembly
      // is resolved every time (a flexible unit moves what is inside it).
      const Document* leaf = partById && o.attachSeat.innerPath.empty() &&
                                     parent->refKind == OccurrenceRef::Part
                                 ? PlacedPartOf(partById, *parent)
                                 : nullptr;
      if (leaf != nullptr && o.seatCacheDoc == leaf->InstanceId() &&
          o.seatCacheVersion == leaf->Version()) {
        seat = o.seatCacheFrame;
      } else {
        std::string why;
        const auto frame = SeatFrameMemo(o.attachSeat, *parent, asmDoc,
                                         partById, asmById, &why, &memo);
        o.seatCacheDoc = 0;
        if (!frame) {
          // Left where it was, and SAID: a screw standing where its hole
          // used to be is the plausible-and-wrong this must not be quiet
          // about.
          o.attachError = "its seat in " + parent->name + " is gone: " + why;
          failed++;
          continue;
        }
        o.attachError.clear();
        seat = *frame;
        if (leaf != nullptr) {
          o.seatCacheDoc = leaf->InstanceId();
          o.seatCacheVersion = leaf->Version();
          o.seatCacheFrame = seat;
        }
      }
    } else if (!o.attachSeat.innerPath.empty()) {
      // No seat, but a part inside the sub-assembly it rides on: the offset
      // is in that part's frame, as a flexible placement poses it, so the
      // rider follows the part and not just the placement.
      std::string why;
      const auto frame = InnerPartFrame(*parent, o.attachSeat.innerPath, asmDoc,
                                        partById, asmById, &why);
      if (!frame) {
        o.attachError =
            "the part it rides in " + parent->name + " is gone: " + why;
        failed++;
        continue;
      }
      o.attachError.clear();
      seat = *frame;
    }
    const glm::dmat4 world = parent->Rigid() * seat *
                             glm::translate(glm::dmat4(1.0), o.attachOffset) *
                             glm::mat4_cast(o.attachRotation);
    glm::dvec3 pos;
    glm::dquat rot;
    DecomposeRigid(world, pos, rot);
    if (PoseToWrite(pos, rot, asmDoc, o)) {
      o.position = pos;
      o.orientation = rot;
      moved++;
    }
  }
  if (errored)
    *errored = failed;
  return moved;
}

bool MateHasDof(MateType type, MateDof dof) {
  switch (type) {
  case MateType::Revolute:
    return dof == MateDof::Rotation;
  case MateType::Slider:
    return dof == MateDof::Offset;
  case MateType::Cylindrical:
    return true;
  case MateType::Planar:
    return dof == MateDof::Rotation;
  case MateType::Ball:
  case MateType::Fastened:
    break;
  }
  return false;
}

double MateDofValue(const Mate& m, MateDof dof) {
  return dof == MateDof::Rotation ? m.rotation : m.offset;
}

void SetMateDof(Mate& m, MateDof dof, double value) {
  if (dof == MateDof::Rotation)
    m.rotation = value;
  else
    m.offset = value;
}

namespace {
// Where a toothed freewheel DRIVES from: the notch at or behind its lead,
// in the direction it drives. Between notches it is riding over a tooth, and
// the input has to travel the rest of the pitch before it drives again —
// a ratchet's dead band. Without teeth the lead is the whole of it.
double FreewheelNotch(const Relation& r) {
  if (r.teeth <= 0)
    return r.lead;
  const double pitch = 2.0 * M_PI / r.teeth;
  const double k = r.lead / pitch;
  return (r.drives > 0 ? std::floor(k + 1e-9) : std::ceil(k - 1e-9)) * pitch;
}
} // namespace

std::optional<double>
ThreadRatio(const Relation& r, const PartResolver& partById, std::string* why) {
  const Document* doc = partById ? partById(r.threadPart, 0) : nullptr;
  const ThreadFeature* thread = nullptr;
  if (doc)
    for (size_t i = 0; i < doc->GetFeatures().size(); ++i) {
      if (doc->EffectiveRollback() >= 0 &&
          i >= static_cast<size_t>(doc->EffectiveRollback()))
        break;
      const auto& f = doc->GetFeatures()[i];
      if (f->GetId() == r.threadFeature && !doc->EffectiveSuppressed(i))
        thread = dynamic_cast<const ThreadFeature*>(f.get());
    }
  if (!thread || thread->IsSuppressed() || r.kind != RelationKind::Screw ||
      !thread->GetError().empty()) {
    if (why)
      *why = "screw thread reference is missing, invalid or unsupported";
    return std::nullopt;
  }
  // The table's pitch for a known designation, else the custom thread's
  // own -- what every printed thread is (PrintedThreadFor models one so).
  // A left-hand thread advances the other way for the same turn.
  const auto spec = threads::Lookup(thread->designation);
  const double pitch = spec ? spec->pitch : thread->pitch;
  if (!(pitch > 0.0)) {
    if (why)
      *why = "the screw's thread has no pitch";
    return std::nullopt;
  }
  return (thread->rightHanded ? 1.0 : -1.0) * pitch /
         (2.0 * 3.14159265358979323846);
}

std::shared_ptr<const cammech::PreparedMotion>
CamProfileMotion(const Relation& r, const PartResolver& partById,
                 std::string* why) {
  const Document* doc = partById ? partById(r.profilePart, 0) : nullptr;
  if (doc == nullptr) {
    *why = "the cam profile's part (" + std::to_string(r.profilePart) +
           ") is not loaded";
    return nullptr;
  }
  const CamProfileFeature* cp = nullptr;
  for (size_t i = 0; i < doc->GetFeatures().size(); ++i) {
    if (doc->EffectiveRollback() >= 0 &&
        i >= static_cast<size_t>(doc->EffectiveRollback()))
      break;
    const auto& f = doc->GetFeatures()[i];
    if (f->GetId() == r.profileFeature && !doc->EffectiveSuppressed(i))
      cp = dynamic_cast<const CamProfileFeature*>(f.get());
  }
  if (cp == nullptr) {
    *why = "feature " + std::to_string(r.profileFeature) +
           " of that part is not a CamProfile (or is suppressed)";
    return nullptr;
  }
  if (!cp->report.valid) {
    *why = "the cam profile '" + cp->GetName() + "' did not build" +
           (cp->GetError().empty() ? std::string() : ": " + cp->GetError());
    return nullptr;
  }
  const bool turns =
      cp->report.follower.motion == cammech::FollowerMotion::Turn;
  if (turns != (r.dofB == MateDof::Rotation)) {
    *why = std::string("the cam profile was cut for a ") +
           (turns ? "turning" : "sliding") + " follower, and b " +
           (r.dofB == MateDof::Rotation ? "turns" : "slides");
    return nullptr;
  }
  return std::make_shared<const cammech::PreparedMotion>(cp->report.motion,
                                                         cp->report.follower);
}

double RelationValue(const Relation& r, double a) {
  // A contact relation reads the table its geometry filled
  // (docs/assemblies/relations.md#contact).
  if (r.kind == RelationKind::Contact)
    return (r.contactModel ? contact::Value(*r.contactModel, a) : 0.0) +
           r.phase;
  // A cam's table is in the follower's unit, so a turning follower's lift is
  // DEGREES and becomes the radians a rotation DOF holds here.
  // A cam reading its CamProfile: the motion it was cut for, in b's unit
  // already (radians for a turn).
  if (r.kind == RelationKind::Cam && r.profileMotion)
    return r.profileMotion->At(angles::ToDegrees(a)).s + r.phase;
  if (r.kind == RelationKind::Cam) {
    const double lift = CamLift(r.lift, a);
    return (r.dofB == MateDof::Rotation ? angles::ToRadians(lift) : lift) +
           r.phase;
  }
  // A carry steps once a period of a and stands still between
  // (docs/assemblies/relations.md#intermittent).
  if (r.kind == RelationKind::Intermittent)
    return IntermittentValue(r, a) + r.phase;
  // A click stands at the mark it was last carried to or held at.
  if (r.kind == RelationKind::Click)
    return r.lead;
  // A freewheel carries its history in `lead`
  // (docs/assemblies/relations.md#freewheel).
  if (r.kind == RelationKind::Freewheel)
    return r.ratio * a + r.phase + FreewheelNotch(r);
  return r.ratio * a + r.phase;
}

namespace {
// How far a freewheel's output may stand behind its drive line and still
// count as ON it. The line is recomputed on every pass, and a loop solve may
// have moved the output by its closing tolerance since; without this slack a
// second propagation would read that as the input going backwards and grow
// `lead` by rounding noise on every pass.
double FreewheelSlack(double v) { return 1e-6 * std::max(1.0, std::abs(v)); }
} // namespace

namespace {
// A contact relation's roller pin at driver value `a`: rolling without slip
// (docs/assemblies/relations.md#a-roller-on-its-own-pin).
bool HasRoller(const Relation& r) {
  return r.kind == RelationKind::Contact && r.rollerMate != 0 &&
         r.contactModel && r.contactModel->roll;
}
double RollerPinValue(const Relation& r, double a) {
  return contact::PinValue(*r.contactModel, a) + r.rollerPhase;
}
} // namespace

namespace {
// Why a table_2d does not apply where its inputs stand: input `which` (1 or
// 2) is outside its grid, named in its own unit.
std::string Table2DOutside(const Relation& r, int which, double x, double y) {
  const size_t k = which == 1 ? 0 : 1;
  const bool turn = r.terms[k].dof == MateDof::Rotation;
  const std::vector<double>& g = k == 0 ? r.table2d.x : r.table2d.y;
  const double v = k == 0 ? x : y;
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "input %s (mate %llu) stands at %.4g %s, outside the table's "
                "%.4g..%.4g %s: the table says nothing there",
                k == 0 ? "x" : "y",
                static_cast<unsigned long long>(r.terms[k].mate),
                turn ? angles::ToDegrees(v) : v, turn ? "deg" : "mm",
                g.empty() ? 0.0 : g.front(), g.empty() ? 0.0 : g.back(),
                turn ? "deg" : "mm");
  return buf;
}
} // namespace

int PropagateRelations(AssemblyDocument& asmDoc, uint64_t drivenMateId,
                       const PartResolver& partById) {
  int wrote = 0;
  std::vector<Relation>& rels = asmDoc.GetRelations();
  // Validate first: a relation with a problem is reported and skipped, and
  // never half-applied.
  std::vector<bool> usable(rels.size(), false);
  for (size_t i = 0; i < rels.size(); i++) {
    Relation& r = rels[i];
    r.error.clear();
    r.held.clear();
    r.heldTerms.clear();
    // Out of the active configuration: not applied, and not an error.
    if (asmDoc.RelationSuppressed(r.id))
      continue;
    if (r.HasTerms()) {
      // A relation over several mates (v171). A member inside a flexible
      // placement is applied only once the solve has expanded it, like a
      // binary relation's side named by path below.
      bool byPath = false;
      for (const RelationTerm& t : r.terms) {
        if (t.path.empty())
          continue;
        byPath = true;
        const Occurrence* o = asmDoc.FindById(t.path.front());
        if (o == nullptr)
          r.error = "the placement its path names is gone";
        else if (t.path.size() != 1)
          r.error = "its path goes more than one level down, and only one "
                    "level of sub-assembly is flexible";
        else if (!o->flexible)
          r.error = "it names a mate inside '" + o->name +
                    "', which is not flexible — set_occurrence_flexible to "
                    "let its mechanism move here";
      }
      if (byPath)
        continue;
      if (std::string why = RelationProblem(asmDoc, r); !why.empty()) {
        r.error = std::move(why);
        continue;
      }
      // Two inputs drive forward only: a driven DOF that reaches its own
      // input has no order to be solved in.
      if (r.TwoInputs())
        if (std::string why = DriveCycle(asmDoc, r); !why.empty()) {
          r.error = std::move(why);
          continue;
        }
      usable[i] = true;
      continue;
    }
    // A side named by a path (v129) is a mate inside a flexible placement.
    // Only the solve can apply it — it expands the placement first — so
    // here it is checked for its path and otherwise left alone.
    if (!r.mateAPath.empty() || !r.mateBPath.empty()) {
      for (const std::vector<uint64_t>* path : {&r.mateAPath, &r.mateBPath}) {
        if (path->empty())
          continue;
        const Occurrence* o = asmDoc.FindById(path->front());
        if (o == nullptr)
          r.error = "the placement its path names is gone";
        else if (path->size() != 1)
          r.error = "its path goes more than one level down, and only one "
                    "level of sub-assembly is flexible";
        else if (!o->flexible)
          r.error = "it names a mate inside '" + o->name +
                    "', which is not flexible — set_occurrence_flexible to "
                    "let its mechanism move here";
      }
      continue;
    }
    if (r.threadPart || r.threadFeature) {
      if (!partById) {
        r.error = "thread-backed relation needs a part resolver";
        continue;
      }
      const auto ratio = ThreadRatio(r, partById, &r.error);
      if (!ratio)
        continue;
      r.ratio = *ratio;
    }
    const Mate* a = asmDoc.FindMateById(r.mateA);
    const Mate* b = asmDoc.FindMateById(r.mateB);
    if (a == nullptr || b == nullptr) {
      r.error = "a mate this relation couples is gone";
      continue;
    }
    if (!MateHasDof(a->type, r.dofA) || !MateHasDof(b->type, r.dofB)) {
      r.error = "a mate this relation couples no longer has that degree of "
                "freedom";
      continue;
    }
    if (r.mateA == r.mateB && r.dofA == r.dofB &&
        r.kind != RelationKind::Click) {
      r.error = "a relation cannot couple a degree of freedom to itself";
      continue;
    }
    if (r.kind == RelationKind::Click && r.mateA != r.mateB) {
      r.error = "a click holds ONE mate's degree of freedom: a and b are the "
                "same mate";
      continue;
    }
    if ((r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click) &&
        r.drives != 1 && r.drives != -1) {
      r.error = "a freewheel drives positive or negative; this one has no "
                "direction";
      continue;
    }
    if (r.kind == RelationKind::Contact) {
      // The follower's pose comes from the two bodies' shapes: the table is
      // built once per geometry (cached) and read below like a cam's.
      r.contactModel.reset();
      std::string why;
      auto model = contact::ModelFor(asmDoc, r, partById, &why);
      if (!model) {
        r.error = std::move(why);
        continue;
      }
      r.contactModel = std::move(model);
      usable[i] = true;
      continue;
    }
    if (r.kind == RelationKind::Cam &&
        (r.profilePart != 0 || r.profileFeature != 0)) {
      // Re-read on every solve, as a thread-backed screw reads its pitch:
      // an edit to the profile moves the follower.
      r.profileMotion = CamProfileMotion(r, partById, &r.error);
      if (!r.profileMotion)
        continue;
    } else if (r.kind == RelationKind::Cam && r.lift.size() < 2) {
      r.error = "a cam relation needs a lift table of at least two "
                "(angle, lift) points";
      continue;
    }
    if (r.kind == RelationKind::Intermittent) {
      const Relation::Intermittent& im = r.intermittent;
      if (im.periodDeg <= 0.0 || im.durationDeg <= 0.0 ||
          im.durationDeg > im.periodDeg || im.step == 0.0) {
        r.error = "an intermittent relation needs a step, a period and a "
                  "window inside it (0 < duration <= period)";
        continue;
      }
      if (im.slots != 0 && (im.slots < 3 || r.dofB != MateDof::Rotation)) {
        r.error = "a Geneva has at least 3 slots and its wheel turns";
        continue;
      }
      if (!im.table.empty())
        if (std::string why = IntermittentTableError(im.table); !why.empty()) {
          r.error = std::move(why);
          continue;
        }
    }
    usable[i] = true;
  }
  // The graph's nodes are (mate, degree of freedom) PAIRS, not mates. A
  // cylindrical mate's turn and its slide are two nodes, so each takes its
  // own relation: the watch's clutch is turned by its stem and slid by its
  // yoke. Settling a whole MATE the first time any relation reached it
  // accepted the second relation and never applied it.
  //
  // Walk from the driven mate FIRST, and only then from whatever it did not
  // reach — ONE root at a time. A node reached once is settled; a later
  // relation that would move it again is either a loop row (the loop pass
  // balances it) or a conflict, which the residual check in Solve reports.
  //
  // The two-phase order is the point. Seeding every A at once and letting
  // the LIFO decide meant a relation whose A is a FREE mate could win the
  // race for a mate the driver was about to set — and then write it from a
  // stale value. A cam lifting a valve through a rocker is exactly that
  // shape: the cam relation drives the valve's slide, and the rack that
  // makes the rocker follow has the rocker as its A. Reached from the
  // rocker instead, the rack drove the VALVE from last sample's rocker
  // angle, and the pair ran away to 60 mm of lift on an 8 mm cam.
  //
  // And one root at a time, not every remaining A at once: seeding them all
  // settled every mate that is both a follower and a driver before anything
  // reached it, so a chain was applied at its two ends only — a plain
  // solve_assembly left a watch's keyless works off their phases until
  // something drove the stem.
  struct Node {
    uint64_t mate;
    MateDof dof;
    bool operator==(const Node& o) const {
      return mate == o.mate && dof == o.dof;
    }
  };
  // Whether each freewheel may DRAG its input when its output is pushed
  // back against it. A lone clutch does: spin a bicycle's wheel backwards
  // and the pedals turn with it. One inside a CYCLE must not — a reverser's
  // two paths reach the same output, so dragging one input turns the other
  // wheel forward, which drives the output further the way that caused the
  // drag, and the pose runs away (a watch's ratchet reached 5e10 degrees).
  // The real mechanism locks there, and a lock is a constraint, not a drive:
  // the relation says its output stands behind its line instead.
  // Every (mate, DOF) a relation touches: its two sides, or each of its
  // terms for a relation over several mates.
  const auto membersOf = [&](size_t k) {
    std::vector<Node> out;
    if (rels[k].HasTerms()) {
      for (const RelationTerm& t : rels[k].terms)
        out.push_back({t.mate, t.dof});
    } else {
      out.push_back({rels[k].mateA, rels[k].dofA});
      out.push_back({rels[k].mateB, rels[k].dofB});
    }
    return out;
  };
  std::vector<bool> mayDrag(rels.size(), false);
  for (size_t i = 0; i < rels.size(); i++) {
    if (!usable[i] || rels[i].kind != RelationKind::Freewheel)
      continue;
    // Is this freewheel's INPUT reachable from its output through the other
    // relations? Walk them as undirected edges: which end a relation is
    // driven from depends on what moves, and the question is only whether
    // the two are tied together some other way.
    const Node from{rels[i].mateB, rels[i].dofB};
    const Node goal{rels[i].mateA, rels[i].dofA};
    std::vector<Node> seen{from}, stack{from};
    bool cycle = false;
    while (!stack.empty() && !cycle) {
      const Node at = stack.back();
      stack.pop_back();
      for (size_t k = 0; k < rels.size() && !cycle; k++) {
        if (k == i || !usable[k])
          continue;
        // A relation over several mates ties every member to every other.
        const std::vector<Node> members = membersOf(k);
        if (std::find(members.begin(), members.end(), at) == members.end())
          continue;
        for (const Node& there : members) {
          if (there == at ||
              std::find(seen.begin(), seen.end(), there) != seen.end())
            continue;
          if (there == goal) {
            cycle = true;
            break;
          }
          seen.push_back(there);
          stack.push_back(there);
        }
      }
    }
    mayDrag[i] = !cycle;
  }
  std::vector<Node> frontier;
  std::vector<Node> settled;
  const auto isSettled = [&](const Node& n) {
    return std::find(settled.begin(), settled.end(), n) != settled.end();
  };
  const auto settle = [&](const Node& n) {
    settled.push_back(n);
    frontier.push_back(n);
  };
  if (drivenMateId != 0) {
    if (const Mate* m = asmDoc.FindMateById(drivenMateId)) {
      for (MateDof d : {MateDof::Rotation, MateDof::Offset}) {
        if (!MateHasDof(m->type, d))
          continue;
        // A screw couples the driven mate's own two DOFs; its B follows
        // its A (which the caller changed cannot be known), so it is not
        // pre-settled.
        const bool screwB =
            std::any_of(rels.begin(), rels.end(), [&](const Relation& r) {
              return r.mateA == drivenMateId && r.mateB == drivenMateId &&
                     r.dofB == d && r.dofA != d;
            });
        if (!screwB)
          settle({drivenMateId, d});
      }
    }
  }
  // A DOF the active configuration HOLDS (v101) is set, not solved: it
  // stands like the driver's, and its relations drive FROM it.
  if (const Configuration* cfg = asmDoc.ActiveConfig())
    for (const MateOverride& o : cfg->mateOverrides) {
      const Mate* m = asmDoc.FindMateById(o.mate);
      if (m == nullptr)
        continue;
      if (o.rotation && MateHasDof(m->type, MateDof::Rotation) &&
          !isSettled({o.mate, MateDof::Rotation}))
        settle({o.mate, MateDof::Rotation});
      if (o.offset && MateHasDof(m->type, MateDof::Offset) &&
          !isSettled({o.mate, MateDof::Offset}))
        settle({o.mate, MateDof::Offset});
    }
  // The value a node stands at: the configuration's hold when there is one.
  const auto valueOf = [&](const Mate& m, MateDof d) -> double {
    if (const MateOverride* o = asmDoc.MateOverrideFor(m.id)) {
      if (d == MateDof::Rotation && o->rotation)
        return *o->rotation;
      if (d == MateDof::Offset && o->offset)
        return *o->offset;
    }
    return MateDofValue(m, d);
  };
  // A member of a relation over several mates, as its error and note name it.
  const auto memberWord = [&](const Relation& r, size_t k) {
    const RelationTerm& t = r.terms[k];
    const Mate* m = asmDoc.FindMateById(t.mate);
    return RelationTermRole(r, k) + " (" +
           (m != nullptr && !m->name.empty()
                ? m->name
                : "mate " + std::to_string(t.mate)) +
           ")";
  };
  // What a directed relation still waiting on an input will set: its
  // driven DOFs and everything the walk would carry on to from them (the
  // directed relations forward, the rest both ways), unsettled. A root or
  // a hold there would claim a DOF before the relation that drives it ran:
  // the walk orders relations by their inputs, as a DAG (a loop of drives
  // is refused, so one exists;
  // docs/assemblies/relations.md#the-order-a-walk-takes).
  const bool anyDirected = [&] {
    for (size_t i = 0; i < rels.size(); i++)
      if (usable[i] && IsDirected(rels[i]))
        return true;
    return false;
  }();
  const auto downstream = [&]() {
    std::vector<Node> out;
    if (!anyDirected)
      return out;
    const auto toNode = [](const DofNode& n) { return Node{n.mate, n.dof}; };
    const auto add = [&](const Node& n) {
      if (!isSettled(n) && std::find(out.begin(), out.end(), n) == out.end())
        out.push_back(n);
    };
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i] || !IsDirected(rels[i]))
        continue;
      const std::vector<DofNode> in = DirectedInputs(rels[i]);
      if (std::all_of(in.begin(), in.end(),
                      [&](const DofNode& n) { return isSettled(toNode(n)); }))
        continue;
      for (const DofNode& n : DirectedOutputs(rels[i]))
        add(toNode(n));
    }
    for (size_t at = 0; at < out.size(); at++) {
      const Node n = out[at];
      for (size_t k = 0; k < rels.size(); k++) {
        if (!usable[k])
          continue;
        if (IsDirected(rels[k])) {
          const std::vector<DofNode> in = DirectedInputs(rels[k]);
          if (std::any_of(in.begin(), in.end(),
                          [&](const DofNode& d) { return toNode(d) == n; }))
            for (const DofNode& o : DirectedOutputs(rels[k]))
              add(toNode(o));
          continue;
        }
        const std::vector<Node> members = membersOf(k);
        if (std::find(members.begin(), members.end(), n) != members.end())
          for (const Node& m : members)
            add(m);
      }
    }
    return out;
  };
  const auto nextRoot = [&]() {
    const std::vector<Node> later = downstream();
    const auto isLater = [&](const Node& n) {
      return std::find(later.begin(), later.end(), n) != later.end();
    };
    // A relation over several mates that the walk REACHED but could not
    // finish — a differential with one input driven — is completed first,
    // before any new component starts: its first unsettled member, in term
    // order, is held where it stands, and the relation says so. A new
    // component started first could claim that member from the far side
    // (a gear on the carrier taking the carrier) and turn the held one.
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i] || !rels[i].HasTerms() || rels[i].TwoInputs())
        continue;
      const std::vector<Node> members = membersOf(i);
      size_t open = 0, first = members.size();
      for (size_t k = 0; k < members.size(); k++)
        if (!isSettled(members[k])) {
          open++;
          if (!isLater(members[k]))
            first = std::min(first, k);
        }
      if (open >= 2 && open < members.size() && first < members.size()) {
        settle(members[first]);
        Relation& r = rels[i];
        r.held += (r.held.empty() ? "" : "; ") + memberWord(r, first) +
                  " held where it stands: nothing drives it";
        r.heldTerms.push_back(first);
        return true;
      }
    }
    // A component nothing has reached: its first relation's A is the root
    // (a relation over several mates: its first member) -- unless a
    // directed relation still waiting will set it. A relation with two
    // inputs is not a root of its own: its inputs are driven from their
    // own side, or held below.
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i] || rels[i].TwoInputs())
        continue;
      const std::vector<Node> members = membersOf(i);
      if (std::none_of(members.begin(), members.end(), isSettled) &&
          !isLater(members.front())) {
        settle(members.front());
        return true;
      }
    }
    // An input of a relation with two inputs that nothing drives: held
    // where it stands, and said, once every component that could drive it
    // has been walked.
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i] || !rels[i].TwoInputs())
        continue;
      const std::vector<Node> members = membersOf(i);
      for (size_t k = 0; k + 1 < members.size(); k++) {
        if (isSettled(members[k]) || isLater(members[k]))
          continue;
        settle(members[k]);
        Relation& r = rels[i];
        r.held += (r.held.empty() ? "" : "; ") + memberWord(r, k) +
                  " held where it stands: nothing drives it";
        r.heldTerms.push_back(k);
        return true;
      }
    }
    // An A that was reached only as far as its B (a cam, which is never
    // driven backwards): it stands where it is.
    for (size_t i = 0; i < rels.size(); i++) {
      const Node a{rels[i].mateA, rels[i].dofA};
      if (usable[i] && !rels[i].HasTerms() && !isSettled(a) && !isLater(a)) {
        settle(a);
        return true;
      }
    }
    // Only DOFs a directed relation is waiting to set are left, and its
    // inputs stand behind one of them -- a pose no acyclic order reaches
    // (a loop of drives is refused before this). The first stands where
    // it is, as before there was an order.
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i])
        continue;
      for (const Node& n : membersOf(i))
        if (!isSettled(n)) {
          settle(n);
          return true;
        }
    }
    return false;
  };
  while (!frontier.empty() || nextRoot()) {
    const Node from = frontier.back();
    frontier.pop_back();
    for (size_t i = 0; i < rels.size(); i++) {
      if (!usable[i])
        continue;
      Relation& r = rels[i];
      if (r.HasTerms()) {
        // A HYPEREDGE: one equation over all its members. It settles the
        // last member once every other is settled, and otherwise waits —
        // for the walk to reach the rest, or for nextRoot to hold one.
        const std::vector<Node> members = membersOf(i);
        if (std::find(members.begin(), members.end(), from) == members.end())
          continue;
        size_t open = members.size(), count = 0;
        for (size_t k = 0; k < members.size(); k++)
          if (!isSettled(members[k])) {
            open = k;
            count++;
          }
        if (count != 1)
          continue;
        // Two inputs drive their driven DOF forward only, once both stand.
        if (r.TwoInputs() && open + 1 != members.size())
          continue;
        if (r.kind == RelationKind::Table2D) {
          const Mate* mx = asmDoc.FindMateById(members[0].mate);
          const Mate* my = asmDoc.FindMateById(members[1].mate);
          int outside = 0;
          const double v = Table2DValue(
              r.table2d, members[0].dof == MateDof::Rotation,
              members[1].dof == MateDof::Rotation,
              members[2].dof == MateDof::Rotation, valueOf(*mx, members[0].dof),
              valueOf(*my, members[1].dof), nullptr, nullptr, &outside);
          if (outside != 0) {
            r.error = Table2DOutside(r, outside, valueOf(*mx, members[0].dof),
                                     valueOf(*my, members[1].dof));
            continue;
          }
          SetMateDof(*asmDoc.FindMateById(members[2].mate), members[2].dof, v);
          settle(members[2]);
          wrote++;
          continue;
        }
        double sum = r.phase;
        for (size_t k = 0; k < members.size(); k++)
          if (k != open)
            sum -=
                r.terms[k].coefficient *
                valueOf(*asmDoc.FindMateById(members[k].mate), members[k].dof);
        SetMateDof(*asmDoc.FindMateById(members[open].mate), members[open].dof,
                   sum / r.terms[open].coefficient);
        settle(members[open]);
        wrote++;
        continue;
      }
      const Node an{r.mateA, r.dofA};
      const Node bn{r.mateB, r.dofB};
      Mate* a = asmDoc.FindMateById(r.mateA);
      Mate* b = asmDoc.FindMateById(r.mateB);
      // A roller on its own pin turns with the cam, rolling: a second node
      // the contact relation drives forward.
      if (an == from && HasRoller(r)) {
        const Node rn{r.rollerMate, MateDof::Rotation};
        Mate* pin = asmDoc.FindMateById(r.rollerMate);
        if (pin != nullptr && !isSettled(rn)) {
          SetMateDof(*pin, MateDof::Rotation,
                     RollerPinValue(r, valueOf(*a, r.dofA)));
          settle(rn);
          wrote++;
        }
      }
      if (an == from && !isSettled(bn)) {
        if (r.kind == RelationKind::Freewheel) {
          // The input moved. Where its drive line is at or ahead of b (in
          // the drive direction) it drives b. Behind, the clutch SLIPS: b
          // is left where it is and, just as important, left UNSETTLED —
          // another relation may be the one that moves it, which is how a
          // reverser works (docs/assemblies/relations.md#freewheel). The
          // history is reconciled once, after the walk.
          const double line = RelationValue(r, valueOf(*a, r.dofA));
          const double now = valueOf(*b, r.dofB);
          if ((line - now) * r.drives < -FreewheelSlack(now))
            continue; // slipping
          SetMateDof(*b, r.dofB, line);
        } else {
          SetMateDof(*b, r.dofB, RelationValue(r, valueOf(*a, r.dofA)));
        }
        settle(bn);
        wrote++;
      } else if (bn == from && !isSettled(an) &&
                 r.kind == RelationKind::Freewheel && r.ratio != 0.0) {
        // Something else moved the OUTPUT. Forward in the drive direction
        // it OVERRUNS: the input is not dragged, and is left unsettled for
        // whatever else may drive it. Backward, the clutch engages and
        // drags the input back with it.
        const double line = RelationValue(r, valueOf(*a, r.dofA));
        const double now = valueOf(*b, r.dofB);
        if ((now - line) * r.drives > FreewheelSlack(now) || !mayDrag[i])
          continue; // overrunning, or holding rather than dragging
        SetMateDof(*a, r.dofA, (now - r.phase - r.lead) / r.ratio);
        settle(an);
        wrote++;
      } else if (bn == from && !isSettled(an) && r.kind != RelationKind::Cam &&
                 r.kind != RelationKind::Intermittent &&
                 r.kind != RelationKind::Contact && r.ratio != 0.0) {
        // A cam is deliberately absent here: many angles give one lift, so
        // driving it backwards would have to pick a branch, and a plausible
        // branch is the substitution this project refuses. So is an
        // intermittent relation: a locked output says nothing about where
        // its input stands, and turning it is what a lock refuses — the
        // residual check reports the disagreement instead.
        SetMateDof(*a, r.dofA, (valueOf(*b, r.dofB) - r.phase) / r.ratio);
        settle(an);
        wrote++;
      }
    }
  }
  // The history, once the walk has finished moving things. Where the output
  // ended up, less where this freewheel's drive line puts it, is how far it
  // has slipped, and `lead` absorbs it — so the relation holds exactly and
  // the next pass finds nothing to do. Reconciling HERE rather than in the
  // walk is what lets two freewheels drive one output (a reverser): the
  // slipping one is reached with both its ends already settled by the path
  // that is driving, and it simply takes up the difference.
  //
  // The other way round — the output BEHIND the line, where this freewheel
  // would have been driving it — is two drivers that disagree, and is said
  // on the relation rather than absorbed.
  for (size_t i = 0; i < rels.size(); i++) {
    Relation& r = rels[i];
    if (!usable[i] ||
        (r.kind != RelationKind::Freewheel && r.kind != RelationKind::Click))
      continue;
    const Mate* a = asmDoc.FindMateById(r.mateA);
    Mate* b = asmDoc.FindMateById(r.mateB);
    if (a == nullptr || b == nullptr)
      continue;
    if (r.kind == RelationKind::Click) {
      // A pawl. Moved the way it lets go, the mark follows; moved against
      // it, the click HOLDS — the DOF goes back to the mark, and whatever
      // drove it is left disagreeing, which its own residual reports.
      const double v = valueOf(*b, r.dofB);
      if ((v - r.lead) * r.drives >= -FreewheelSlack(v)) {
        r.lead = v;
      } else {
        SetMateDof(*b, r.dofB, r.lead);
        wrote++;
      }
      continue;
    }
    const double now = valueOf(*b, r.dofB);
    // Where the output stands relative to the input, which is all `lead`
    // is — SET, not accumulated: adding the gap to the drive line would
    // count the part of a tooth already ridden over twice, and the lead
    // would drift a fraction of a pitch every pass.
    const double raw = now - (r.ratio * valueOf(*a, r.dofA) + r.phase);
    const double gap = raw - FreewheelNotch(r);
    if (gap * r.drives > FreewheelSlack(now)) {
      r.lead = raw;
      wrote++;
    } else if (gap * r.drives < -FreewheelSlack(now)) {
      r.error = "not satisfied: this freewheel's output stands behind the "
                "drive line it would be driven along — another relation "
                "drives it too, and they disagree";
    }
    // Riding over the teeth lifts the DOF the relation names, by where it
    // stands between notches. Applied HERE, after the walk, so it adds to
    // whatever drove that DOF — the yoke's rack, for a watch's clutch — and
    // nothing propagates from it. What the last pass added is taken back
    // where the walk did not recompute the base itself.
    if (r.teeth > 0 && r.rideMate != 0) {
      if (Mate* rm = asmDoc.FindMateById(r.rideMate)) {
        // OFF its notch the clutch stands CLEAR, and seated it stands
        // where it was drawn: dogs are solid, so one part way over another
        // would be inside it. (A real Breguet tooth ramps and its clutch
        // rides part way out; drawing that takes a swept helical tooth,
        // which generators/watch/README.md#approximate-and-not-modelled leaves
        // out.)
        const double lift =
            std::abs(r.lead - FreewheelNotch(r)) > FreewheelSlack(r.lead)
                ? r.rideAmount
                : 0.0;
        const bool fresh = isSettled({r.rideMate, r.rideDof});
        const double base =
            MateDofValue(*rm, r.rideDof) - (fresh ? 0.0 : r.rideApplied);
        if (std::abs(base + lift - MateDofValue(*rm, r.rideDof)) > 1e-12)
          wrote++;
        SetMateDof(*rm, r.rideDof, base + lift);
        r.rideApplied = lift;
      }
    }
  }
  return wrote;
}

namespace {
// ---- The solver trace ----------------------------------------------------

// LOBOLE_SOLVER_TRACE: one JSON line per solve that had a loop to close,
// to stderr ("1") or appended to the file it names.
std::mutex g_traceMutex;
void WriteDiagLine(const char* env, const std::string& line) {
  const char* v = std::getenv(env);
  if (v == nullptr || *v == '\0' || std::string(v) == "0")
    return;
  const std::lock_guard<std::mutex> lock(g_traceMutex);
  if (std::string(v) == "1") {
    std::fprintf(stderr, "%s\n", line.c_str());
    return;
  }
  if (FILE* f = std::fopen(v, "a")) {
    std::fprintf(f, "%s\n", line.c_str());
    std::fclose(f);
  }
}

std::string JsonStr(const std::string& in) {
  std::string out = "\"";
  for (const char c : in) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof(buf), "\\u%04x", c);
      out += buf;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

double MsSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}

// A fastened mate inside one rigid cluster, judged in closed form: the same
// six numbers a cut's residual rows hold (translation, then the rotation
// vector times a characteristic length), the worst of them.
double ClosureMm(const glm::dmat4& wa, const glm::dmat4& fa,
                 const glm::dmat4& adjust, const glm::dmat4& wb,
                 const glm::dmat4& fb, double charLen) {
  const glm::dmat4 err = glm::inverse(wa * fa * adjust) * (wb * fb);
  double worst =
      std::max({std::abs(err[3][0]), std::abs(err[3][1]), std::abs(err[3][2])});
  const glm::dquat q = glm::quat_cast(glm::dmat3(err));
  const glm::dvec3 v(q.x, q.y, q.z);
  const double s = glm::length(v);
  if (s > 0.0) {
    const double angle = 2.0 * std::atan2(s, std::abs(q.w));
    const glm::dvec3 w = v / s * angle * (q.w < 0.0 ? -1.0 : 1.0);
    worst = std::max({worst, std::abs(w.x) * charLen, std::abs(w.y) * charLen,
                      std::abs(w.z) * charLen});
  }
  return worst;
}
} // namespace

static SolveReport SolveCore(AssemblyDocument& asmDoc,
                             const PartResolver& partById,
                             const AssemblyResolver& asmById,
                             const Driven& driven, bool diagnose) {
  SolveReport report;
  const auto tStart = std::chrono::steady_clock::now();
  // The active configuration's held DOFs (v101) stand in for the mates' own
  // values for the whole solve — placement, relations, the loop pass — and
  // the authored values go back at the end. An overlay, never an edit: the
  // configuration can be left, and the mate is where it was.
  struct Held {
    size_t index;
    MateDof dof;
    double authored;
  };
  std::vector<Held> held;
  if (const Configuration* cfg = asmDoc.ActiveConfig())
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
      Mate& m = asmDoc.GetMates()[i];
      const MateOverride* o = cfg->OverrideForMate(m.id);
      if (o == nullptr)
        continue;
      if (o->rotation && MateHasDof(m.type, MateDof::Rotation)) {
        held.push_back({i, MateDof::Rotation, m.rotation});
        m.rotation = *o->rotation;
      }
      if (o->offset) { // a slide, or a revolute's axial seat
        held.push_back({i, MateDof::Offset, m.offset});
        m.offset = *o->offset;
      }
    }

  // Relations hold before anything is placed: in a mate tree this IS their
  // enforcement; in a loop they are rows below as well. A solve that KNOWS
  // what is being driven says so, so the driver's own chain settles before
  // anything else claims a mate on it.
  (void)PropagateRelations(asmDoc, driven.mate, partById);
  for (const auto& r : asmDoc.GetRelations())
    if (!r.error.empty())
      report.erroredMates++;

  // Pre-derive both connector frames for every mate; a mate whose connectors
  // don't resolve (dangling ref / missing part) is stamped errored and sits
  // out the propagation — its occurrences may still be placed by other mates
  // or keep their stored transforms.
  struct MateFrames {
    bool usable = false;
    glm::dmat4 fa{1.0};
    glm::dmat4 fb{1.0};
  };
  std::vector<MateFrames> frames(asmDoc.GetMates().size());

  for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
    Mate& mate = asmDoc.GetMates()[i];
    mate.error.clear();
    mate.residualMm = 0.0;
    mate.misalignedMm = 0.0;
    // Out of the active configuration (v101): it sits out like an unusable
    // mate, without an error — so does one touching a hidden occurrence.
    if (asmDoc.MateSuppressed(mate.id))
      continue;
    std::string whyA, whyB;
    ConnectorPrints printsA, printsB;
    const auto fa =
        MateConnectorFrame(mate, false, asmDoc, partById, &whyA, asmById,
                           mate.a.anchor.takePrints ? &printsA : nullptr);
    const auto fb =
        MateConnectorFrame(mate, true, asmDoc, partById, &whyB, asmById,
                           mate.b.anchor.takePrints ? &printsB : nullptr);
    // A connector made now takes the prints of the imported elements it
    // names, as they are when it is first solved (v201).
    if (fa)
      TakePrints(mate.a, printsA);
    if (fb)
      TakePrints(mate.b, printsB);
    if (!fa || !fb) {
      // Name WHICH side failed (occurrence + why), so a stale toponame is
      // fixable without probing both connectors.
      const auto side = [&](const char* letter, const Connector& c,
                            const std::string& why) {
        const Occurrence* occ = asmDoc.FindById(c.occurrenceId);
        std::string s = std::string("connector ") + letter;
        if (occ)
          s += " (" + occ->name + ")";
        return s + ": " + why;
      };
      std::string err;
      if (!fa)
        err = side("A", mate.a, whyA);
      if (!fb) {
        if (!err.empty())
          err += "; ";
        err += side("B", mate.b, whyB);
      }
      mate.error = err;
      report.erroredMates++;
      continue;
    }
    frames[i] = {true, *fa, *fb};
    // A joint read from a file older than joint mates holds its parts where
    // they stand: its pose is read off them now, once.
    if (mate.derivePose) {
      const Occurrence* oa = asmDoc.FindById(mate.a.occurrenceId);
      const Occurrence* ob = asmDoc.FindById(mate.b.occurrenceId);
      if (oa != nullptr && ob != nullptr &&
          DeriveMateDofs(glm::inverse(oa->Rigid() * *fa) * (ob->Rigid() * *fb),
                         MateDerive::Pose, mate.flipped, mate.rotation.value,
                         mate.dx.value, mate.dy.value, mate.offset.value,
                         mate.ballRotation))
        mate.derivePose = false;
    }
  }

  const double framesMs = MsSince(tStart);
  // Joint mates HOLD (docs/assemblies/solver.md#holding-mates): taken after
  // every other mate, never a cut.
  std::vector<bool> holds(asmDoc.GetMates().size(), false);
  for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
    Mate& m = asmDoc.GetMates()[i];
    holds[i] = m.joint.has_value();
    m.hold = HoldState::None;
  }
  std::vector<size_t> holdChecks;
  // Placement state: an occurrence's solved world transform, once known.
  std::unordered_map<uint64_t, glm::dmat4> world;
  const auto isPlaced = [&](uint64_t occId) { return world.count(occId) != 0; };

  // A6: the same propagation, now recording the SHAPE of the walk — which
  // mates placed something (the spanning forest), which found both ends
  // already placed (the cut set, one per loop), and where each component got
  // pinned. A loop-free assembly produces an EMPTY cut set and nothing below
  // this block runs at all, so its placement stays closed-form and identical.
  LoopProblem loop;
  loop.mates.resize(asmDoc.GetMates().size());
  for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
    const Mate& m = asmDoc.GetMates()[i];
    LoopMate& lm = loop.mates[i];
    lm.id = m.id;
    lm.type = m.type;
    lm.aOcc = m.a.occurrenceId;
    lm.bOcc = m.b.occurrenceId;
    lm.fa = frames[i].fa;
    lm.fb = frames[i].fb;
    lm.flipped = m.flipped;
    lm.rotation = m.rotation;
    lm.offset = m.offset;
    lm.dx = m.dx;
    lm.dy = m.dy;
    lm.ballRotation = m.ballRotation;
    lm.rotationRange = m.rotationRange;
    lm.offsetRange = m.offsetRange;
    lm.dxRange = m.dxRange;
    lm.dyRange = m.dyRange;
    lm.coneRad = m.coneRad;
  }
  {
    std::unordered_map<uint64_t, size_t> indexOfMate;
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++)
      indexOfMate[asmDoc.GetMates()[i].id] = i;
    for (const Relation& r : asmDoc.GetRelations()) {
      if (!r.error.empty() || asmDoc.RelationSuppressed(r.id))
        continue;
      // A freewheel is an inequality — it may slip — and the loop solve
      // holds only equations. It is left out, and reported below if the loop
      // moves one of its mates (docs/assemblies/relations.md#freewheel).
      if (r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click)
        continue;
      if (r.HasTerms()) {
        // One row over all its members (v171).
        LoopRelation lr;
        lr.phase = r.phase;
        bool all = true;
        for (const RelationTerm& t : r.terms) {
          const auto it = indexOfMate.find(t.mate);
          if (it == indexOfMate.end()) {
            all = false;
            break;
          }
          lr.terms.push_back({it->second, t.dof, t.coefficient});
        }
        if (all && r.kind == RelationKind::Table2D) {
          // driven - T(x, y): a value row over the two inputs.
          const Relation::Table2D table = r.table2d;
          const bool tx = r.terms[0].dof == MateDof::Rotation;
          const bool ty = r.terms[1].dof == MateDof::Rotation;
          const bool td = r.terms[2].dof == MateDof::Rotation;
          lr.value2 = [table, tx, ty, td](double x, double y) {
            return Table2DValue(table, tx, ty, td, x, y);
          };
        }
        if (all)
          loop.relations.push_back(std::move(lr));
        continue;
      }
      const auto ia = indexOfMate.find(r.mateA);
      const auto ib = indexOfMate.find(r.mateB);
      if (ia == indexOfMate.end() || ib == indexOfMate.end())
        continue;
      loop.relations.push_back(
          {ia->second, ib->second, r.dofA, r.dofB, r.ratio, r.phase, r.lift});
      if (r.kind == RelationKind::Intermittent ||
          r.kind == RelationKind::Contact || r.profileMotion)
        loop.relations.back().value = [r](double a) {
          return RelationValue(r, a);
        };
      // A roller's pin, when the loop holds it, is a second value row.
      if (HasRoller(r))
        if (const auto ir = indexOfMate.find(r.rollerMate);
            ir != indexOfMate.end()) {
          loop.relations.push_back({ia->second,
                                    ir->second,
                                    r.dofA,
                                    MateDof::Rotation,
                                    r.ratio,
                                    0.0,
                                    {}});
          loop.relations.back().value = [r](double a) {
            return RollerPinValue(r, a);
          };
        }
    }
  }
  // The driven DOF is PINNED while the loop closes: without it the solver
  // treats it as one more unknown and moves it, so a crank set to 90 degrees
  // solved to 67 (generators/README.md#single-cylinder-and-air-cooled-engines).
  if (driven.mate != 0) {
    std::unordered_map<uint64_t, size_t> indexOfMate;
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++)
      indexOfMate[asmDoc.GetMates()[i].id] = i;
    const auto it = indexOfMate.find(driven.mate);
    if (it != indexOfMate.end() &&
        MateHasDof(asmDoc.GetMates()[it->second].type, driven.dof))
      loop.pinned.push_back(
          {it->second, driven.dof,
           MateDofValue(asmDoc.GetMates()[it->second], driven.dof)});
    // ...and every further one a display pose gives with it.
    for (const Driven::Pin& pin : driven.more) {
      const auto at = indexOfMate.find(pin.mate);
      if (pin.mate != 0 && at != indexOfMate.end() &&
          MateHasDof(asmDoc.GetMates()[at->second].type, pin.dof))
        loop.pinned.push_back(
            {at->second, pin.dof,
             MateDofValue(asmDoc.GetMates()[at->second], pin.dof)});
    }
  }
  // So is every member a relation over several mates HELD in propagation:
  // the loop's least squares would otherwise share the turn among them all.
  {
    std::unordered_map<uint64_t, size_t> indexOfMate;
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++)
      indexOfMate[asmDoc.GetMates()[i].id] = i;
    for (const Relation& r : asmDoc.GetRelations())
      for (size_t k : r.heldTerms) {
        if (k >= r.terms.size())
          continue;
        const auto it = indexOfMate.find(r.terms[k].mate);
        if (it != indexOfMate.end())
          loop.pinned.push_back(
              {it->second, r.terms[k].dof,
               MateDofValue(asmDoc.GetMates()[it->second], r.terms[k].dof)});
      }
  }
  // So is every DOF the configuration holds.
  for (const Held& h : held)
    if (MateHasDof(asmDoc.GetMates()[h.index].type, h.dof))
      loop.pinned.push_back(
          {h.index, h.dof, MateDofValue(asmDoc.GetMates()[h.index], h.dof)});

  std::vector<bool> classified(asmDoc.GetMates().size(), false);
  const auto pin = [&](uint64_t occId, const glm::dmat4& at) {
    world[occId] = at;
    loop.anchor.emplace_back(occId, at);
  };

  // Rigid clusters (docs/assemblies/solver.md#rigid-clusters): union-find over
  // occurrences, joined by every fixed occurrence (one ground cluster, root 0)
  // and by every fastened mate that PLACES a side. A fastened mate that then
  // finds both sides in one cluster cannot move anything: it is judged in
  // closed form after the loop pass and never enters the loop problem.
  std::unordered_map<uint64_t, uint64_t> cparent;
  const std::function<uint64_t(uint64_t)> cfind = [&](uint64_t x) {
    auto it = cparent.find(x);
    if (it == cparent.end() || it->second == x)
      return x;
    const uint64_t root = cfind(it->second);
    cparent[x] = root;
    return root;
  };
  const auto cunite = [&](uint64_t a, uint64_t b) {
    cparent.emplace(a, a);
    cparent.emplace(b, b);
    const uint64_t ra = cfind(a), rb = cfind(b);
    if (ra != rb)
      cparent[ra] = rb;
  };
  std::vector<size_t> inCluster;

  // Anchors: every `fixed` occurrence starts at its stored transform — unless
  // the active configuration hides it.
  for (const Occurrence& o : asmDoc.GetOccurrences())
    if (o.fixed && !asmDoc.OccurrenceSuppressed(o.id)) {
      pin(o.id, o.Rigid());
      cunite(o.id, 0);
    }

  // Propagate to a fixpoint, anchoring the lowest-id occurrence of each
  // still-unplaced floating component in between. The
  // fastened mates go first, to a fixpoint, before each mate that moves
  // places anything: a cluster is then as large as the fastened mates make it.
  while (true) {
    bool progress = true;
    while (progress) {
      progress = false;
      const auto sweep = [&](bool fastenedOnly) {
        bool placed = false;
        for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
          const Mate& mate = asmDoc.GetMates()[i];
          if (!frames[i].usable || holds[i])
            continue;
          const bool fastened = mate.type == MateType::Fastened;
          if (fastenedOnly && !fastened)
            continue;
          if (!fastenedOnly && placed)
            break; // back to the fastened mates first
          const uint64_t aId = mate.a.occurrenceId;
          const uint64_t bId = mate.b.occurrenceId;
          const bool aP = isPlaced(aId), bP = isPlaced(bId);
          const glm::dmat4 adjust = MateAdjust(mate);

          if (aP && !bP) {
            // b's connector frame = a's connector world frame · adjust.
            const glm::dmat4 wa = world[aId] * frames[i].fa;
            world[bId] = wa * adjust * glm::inverse(frames[i].fb);
            loop.tree.push_back({i, aId, bId, false});
            classified[i] = true;
            placed = true;
            if (fastened)
              cunite(aId, bId);
          } else if (bP && !aP) {
            const glm::dmat4 wb = world[bId] * frames[i].fb;
            world[aId] = wb * glm::inverse(adjust) * glm::inverse(frames[i].fa);
            loop.tree.push_back({i, bId, aId, true});
            classified[i] = true;
            placed = true;
            if (fastened)
              cunite(aId, bId);
          } else if (aP && bP && !classified[i]) {
            // Both ends already placed: this mate CLOSES A LOOP. A6 collects it
            // instead of judging it here — comparing the two frames could only
            // ever say "over-constrained", which cannot tell three consistent
            // bolts through a flange from a mechanism that genuinely conflicts.
            classified[i] = true;
            if (fastened && cfind(aId) == cfind(bId))
              inCluster.push_back(i);
            else
              loop.cut.push_back(i);
          }
        }
        return placed;
      };
      while (sweep(true))
        progress = true;
      if (sweep(false))
        progress = true;
    }

    // Holding mates, once nothing else places anything: one places the
    // side nothing else placed (the held part follows the part it is held
    // on), and one with both sides placed is a check, judged after the loop
    // pass. Never a cut: a joint does not drive a mechanism.
    bool heldPlaced = false;
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
      if (!holds[i] || !frames[i].usable || classified[i])
        continue;
      const Mate& mate = asmDoc.GetMates()[i];
      const uint64_t aId = mate.a.occurrenceId;
      const uint64_t bId = mate.b.occurrenceId;
      const bool aP = isPlaced(aId), bP = isPlaced(bId);
      const glm::dmat4 adjust = MateAdjust(mate);
      if (aP && !bP) {
        const glm::dmat4 wa = world[aId] * frames[i].fa;
        world[bId] = wa * adjust * glm::inverse(frames[i].fb);
        loop.tree.push_back({i, aId, bId, false});
      } else if (bP && !aP) {
        const glm::dmat4 wb = world[bId] * frames[i].fb;
        world[aId] = wb * glm::inverse(adjust) * glm::inverse(frames[i].fa);
        loop.tree.push_back({i, bId, aId, true});
      } else if (aP && bP) {
        classified[i] = true;
        holdChecks.push_back(i);
        continue;
      } else {
        continue;
      }
      classified[i] = true;
      asmDoc.GetMates()[i].hold = HoldState::Placed;
      cunite(aId, bId);
      heldPlaced = true;
    }
    if (heldPlaced)
      continue;

    // Any usable mate with an unplaced occurrence? Anchor the lowest-id such
    // occurrence at its stored transform (a floating component with no fixed
    // anchor stays where the user left it), then propagate again.
    uint64_t floatingAnchor = 0;
    for (size_t i = 0; i < asmDoc.GetMates().size(); i++) {
      if (!frames[i].usable)
        continue;
      for (uint64_t id : {asmDoc.GetMates()[i].a.occurrenceId,
                          asmDoc.GetMates()[i].b.occurrenceId}) {
        if (!isPlaced(id) && (floatingAnchor == 0 || id < floatingAnchor))
          floatingAnchor = id;
      }
    }
    if (floatingAnchor == 0)
      break;
    if (const Occurrence* o = asmDoc.FindById(floatingAnchor))
      pin(floatingAnchor, o->Rigid());
    else
      break; // shouldn't happen (mate referenced a real occurrence)
  }

  // Every member of an anchored rigid cluster stands still in the loop pass:
  // it is an anchor there, and the components split at it.
  {
    std::unordered_set<uint64_t> anchoredRoots, listed;
    for (const auto& [occ, at] : loop.anchor) {
      anchoredRoots.insert(cfind(occ));
      listed.insert(occ);
    }
    for (const auto& [occ, at] : world)
      if (!listed.count(occ) && anchoredRoots.count(cfind(occ)))
        loop.anchor.emplace_back(occ, at);
    loop.splitAtAnchors = true;
  }

  // ---- A6: close the loops --------------------------------------------------
  report.loopMates = static_cast<int>(loop.cut.size() + inCluster.size());
  loop.diagnose = diagnose;
  const auto tLoop = std::chrono::steady_clock::now();
  std::vector<LoopComponentStat> loopStats;
  if (!loop.cut.empty()) {
    const LoopSolution closed = SolveLoops(loop);
    loopStats = closed.stats;
    if (!closed.unavailable.empty()) {
      // No Eigen in this build. Say so on every mate that closes a loop —
      // an unsolved loop placed anyway would look right and be wrong.
      for (size_t idx : loop.cut) {
        asmDoc.GetMates()[idx].error = closed.unavailable;
        report.erroredMates++;
      }
      report.loopsClosed = false;
    } else {
      report.dof = closed.dof;
      report.residualMm = closed.residualMm;
      report.loopsClosed = closed.converged;
      report.redundantMates = closed.redundant;
      // MERGE, never replace: the loop pass returns placements only for the
      // components that actually had a loop, so an occurrence in a mate tree
      // elsewhere in the document must keep the one the walk just gave it.
      for (const auto& [id, m] : closed.world)
        world[id] = m;

      // A freewheel's mates as propagation left them: if the loop moves one,
      // the freewheel was inside the loop, which it cannot be (it was left
      // out of the rows above) — said on the relation, never held silently.
      struct FreewheelAt {
        Relation* r;
        double a, b;
      };
      std::vector<FreewheelAt> freewheels;
      for (Relation& r : asmDoc.GetRelations())
        if (r.kind == RelationKind::Freewheel && r.error.empty() &&
            !asmDoc.RelationSuppressed(r.id))
          if (const Mate* ma = asmDoc.FindMateById(r.mateA))
            if (const Mate* mb = asmDoc.FindMateById(r.mateB))
              freewheels.push_back(
                  {&r, MateDofValue(*ma, r.dofA), MateDofValue(*mb, r.dofB)});
      // A mate inside a loop has OUTPUT DOF now: turn the crank and the
      // rocker follows. Written back so the file reopens where it converged
      // — and only for mates the loop pass actually saw, so a loop-free
      // document is still never dirtied by a solve.
      for (size_t i = 0;
           i < closed.solved.size() && i < asmDoc.GetMates().size(); i++) {
        Mate& m = asmDoc.GetMates()[i];
        const LoopMate& s = closed.solved[i];
        m.rotation = s.rotation;
        m.offset = s.offset;
        m.dx = s.dx;
        m.dy = s.dy;
        m.ballRotation = s.ballRotation;
      }
      for (const FreewheelAt& f : freewheels) {
        const Mate* ma = asmDoc.FindMateById(f.r->mateA);
        const Mate* mb = asmDoc.FindMateById(f.r->mateB);
        if (std::abs(MateDofValue(*ma, f.r->dofA) - f.a) >
                FreewheelSlack(f.a) ||
            std::abs(MateDofValue(*mb, f.r->dofB) - f.b) >
                FreewheelSlack(f.b)) {
          f.r->error = "a freewheel cannot be inside a mate loop: it may "
                       "slip, and the loop solve holds only equations — it "
                       "was left out of the loop";
          report.erroredMates++;
        }
      }

      // Only a loop that could NOT close is an error, and it says by how
      // much — its OWN residual, not the worst in the document. The mate
      // that carries the error is only the one the tree walk happened to
      // close the loop with, which depends on anchors and creation order,
      // so when the diagnosis found the connector that is actually wrong
      // the message names it.
      //
      // The diagnosis runs HERE, after the solve, and not when the mate is
      // created: before the first solve, the angle between two connectors
      // is wherever the parts happened to be dropped, so a check at
      // add_mate would fire on nearly every correct mate. What does carry
      // information is the failed loop itself — which single tilt would
      // close it
      // (docs/assemblies/solver.md#naming-the-mate-that-keeps-a-loop-open).
      report.diagnoses = closed.diagnoses;
      for (size_t k = 0; k < closed.conflicting.size(); k++) {
        const uint64_t id = closed.conflicting[k];
        Mate* m = asmDoc.FindMateById(id);
        if (m == nullptr)
          continue;
        m->residualMm = k < closed.conflictingMm.size()
                            ? closed.conflictingMm[k]
                            : closed.residualMm;
        m->error =
            "loop does not close (off by " + FormatMm(m->residualMm) + " mm)";
        for (const LoopDiagnosis& d : closed.diagnoses)
          if (std::find(d.conflicting.begin(), d.conflicting.end(), id) !=
              d.conflicting.end())
            m->error += LoopHint(d, asmDoc);
        report.erroredMates++;
      }
      // A limit that held a loop which then did not close
      // (docs/assemblies/README.md#mate-limits): said on the mate whose
      // limit it is, as a closure error is said on the mate that closes.
      for (const LoopLimit& l : closed.limits) {
        Mate* m = asmDoc.FindMateById(l.mate);
        if (m == nullptr)
          continue;
        const std::string text = std::string("held at its ") +
                                 RangedValueName(l.value) +
                                 (l.value == RangedValue::Cone ? " "
                                  : l.upper                    ? " max "
                                                               : " min ") +
                                 FormatRangedValue(l.value, l.bound) +
                                 ": the loop cannot close inside its range";
        if (m->error.empty()) {
          m->error = text;
          report.erroredMates++;
        } else {
          m->error += "; " + text;
        }
        report.limits.push_back({m->id,
                                 {},
                                 m->name,
                                 l.value,
                                 l.bound,
                                 RangedValueOf(*m, l.value),
                                 true});
      }
    }
  }
  const double loopMs = MsSince(tLoop);
  // The fastened mates inside one rigid cluster, each judged once on the
  // placement the loop pass left: its cluster moved as one, so its closure
  // is what propagation gave it. The rotation weighs by the cluster's own
  // spread, as a cut's weighs by its component's.
  if (!inCluster.empty()) {
    std::unordered_map<uint64_t, std::pair<glm::dvec3, glm::dvec3>> spread;
    for (const auto& [occ, m] : world) {
      const glm::dvec3 t(m[3]);
      auto [it, fresh] = spread.try_emplace(cfind(occ), t, t);
      if (!fresh) {
        it->second.first = glm::min(it->second.first, t);
        it->second.second = glm::max(it->second.second, t);
      }
    }
    for (size_t i : inCluster) {
      Mate& m = asmDoc.GetMates()[i];
      const auto& box = spread[cfind(m.a.occurrenceId)];
      const double charLen = std::max(1.0, glm::length(box.second - box.first));
      const double mm =
          ClosureMm(world[m.a.occurrenceId], frames[i].fa, MateAdjust(m),
                    world[m.b.occurrenceId], frames[i].fb, charLen);
      if (mm < 1e-3) {
        report.redundantMates.push_back(m.id);
        continue;
      }
      m.residualMm = mm;
      m.error = "loop does not close (off by " + FormatMm(mm) + " mm)";
      report.erroredMates++;
      report.loopsClosed = false;
      report.residualMm = std::max(report.residualMm, mm);
    }
  }
  // Joint mates with both sides placed by something else: judged by the
  // joint rule -- their two FACES within attach::kJointTouchMm, placed --
  // not by connector closure, which a hole through a welded face moves
  // while the faces still touch. A closure under the loop tolerance needs
  // no measuring; anything else is measured, on the leaves as this solve
  // placed them. Held apart is said on the mate, naming both sides down to
  // the part, and is not a solve error.
  if (!holdChecks.empty()) {
    std::optional<std::vector<FlatInstance>> flat;
    bool flatTried = false;
    const auto leafAt = [&](const Connector& c) -> std::optional<FlatInstance> {
      if (!flatTried) {
        flatTried = true;
        auto f = Flatten(asmDoc, partById, asmById);
        if (f)
          flat = std::move(*f);
      }
      if (!flat)
        return std::nullopt;
      std::vector<uint64_t> path{c.occurrenceId};
      path.insert(path.end(), c.innerPath.begin(), c.innerPath.end());
      const std::optional<size_t> at = attach::LeafOf(*flat, path);
      if (!at)
        return std::nullopt;
      FlatInstance leaf = (*flat)[*at];
      // Flatten placed it under the occurrence's stored transform; this
      // solve may have moved the occurrence.
      const auto w = world.find(c.occurrenceId);
      if (w != world.end()) {
        const glm::dmat4 rootLocal =
            leaf.levels.empty() ? leaf.local : leaf.levels.front().local;
        leaf.world = w->second * glm::inverse(rootLocal) * leaf.world;
      }
      return leaf;
    };
    const auto named = [&](const Connector& c) {
      const Occurrence* o = asmDoc.FindById(c.occurrenceId);
      std::string out = o ? o->name : std::to_string(c.occurrenceId);
      const AssemblyDocument* doc =
          o != nullptr && o->refKind == OccurrenceRef::Assembly && asmById
              ? asmById(o->partId)
              : nullptr;
      for (uint64_t id : c.innerPath) {
        const Occurrence* in = doc != nullptr ? doc->FindById(id) : nullptr;
        out += "/" + (in != nullptr ? in->name : std::to_string(id));
        doc = in != nullptr && in->refKind == OccurrenceRef::Assembly && asmById
                  ? asmById(in->partId)
                  : nullptr;
      }
      return "'" + out + "'";
    };
    for (size_t i : holdChecks) {
      Mate& m = asmDoc.GetMates()[i];
      const double closure =
          ClosureMm(world[m.a.occurrenceId], frames[i].fa, MateAdjust(m),
                    world[m.b.occurrenceId], frames[i].fb, 1.0);
      std::optional<double> gap;
      std::string why;
      if (closure < 1e-3) {
        gap = 0.0;
      } else {
        const std::optional<FlatInstance> la = leafAt(m.a), lb = leafAt(m.b);
        if (la && lb) {
          const attach::FaceGap g =
              attach::GapBetween(*la, m.a.anchor.face, *lb, m.b.anchor.face);
          gap = g.mm;
          why = g.why;
        } else {
          why = "a side names no part";
        }
      }
      if (gap && *gap <= attach::kJointTouchMm) {
        m.hold = HoldState::Holding;
        report.holdingMates.push_back(m.id);
        continue;
      }
      m.hold = HoldState::HeldApart;
      m.residualMm = gap.value_or(closure);
      m.error =
          (gap ? "held apart by " + FormatMm(*gap) + " mm"
               : "held apart (" + why + ")") +
          ": " + named(m.a) + " and " + named(m.b) +
          " are each placed by something else (fixed, or moved by a "
          "mechanism), and a joint places neither -- the held part must be "
          "free to follow, or live in the moving sub-assembly";
      report.heldApartMates.push_back(m.id);
    }
  }
  if (!loop.cut.empty() || !inCluster.empty()) {
    std::string line =
        std::string("{\"solve_trace\":1") +
        ",\"occurrences\":" + std::to_string(asmDoc.GetOccurrences().size()) +
        ",\"mates\":" + std::to_string(asmDoc.GetMates().size()) +
        ",\"tree\":" + std::to_string(loop.tree.size()) +
        ",\"cut\":" + std::to_string(loop.cut.size()) +
        ",\"in_cluster\":" + std::to_string(inCluster.size()) +
        ",\"anchors\":" + std::to_string(loop.anchor.size());
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  ",\"frames_ms\":%.3f,\"loop_ms\":%.3f,\"total_ms\":%.3f",
                  framesMs, loopMs, MsSince(tStart));
    line += buf;
    line += ",\"components\":[";
    for (size_t k = 0; k < loopStats.size(); k++) {
      const LoopComponentStat& st = loopStats[k];
      std::snprintf(buf, sizeof(buf),
                    "%s{\"occ\":%d,\"anchors\":%d,\"mates\":%d,\"cols\":%d,"
                    "\"rows\":%d,\"cuts\":%d,\"iters\":%d,\"res_mm\":%.3g,"
                    "\"ms\":%.3f,\"cut_names\":[",
                    k ? "," : "", st.occurrences, st.anchors, st.mates, st.cols,
                    st.rows, st.cuts, st.iterations, st.residualMm, st.ms);
      line += buf;
      for (size_t j = 0; j < st.cutMates.size(); j++) {
        const Mate* cm = asmDoc.FindMateById(st.cutMates[j]);
        line += (j ? "," : "") + JsonStr(cm ? cm->name : std::string("?"));
      }
      line += "]}";
    }
    line += "]}";
    WriteDiagLine("LOBOLE_SOLVER_TRACE", line);
  }
  // A value standing outside its range (docs/assemblies/README.md
  // #mate-limits): a relation drove it there in a mate tree, or the file
  // says so. Placed where it says, and said -- never clamped silently.
  for (Mate& m : asmDoc.GetMates()) {
    if (asmDoc.MateSuppressed(m.id))
      continue;
    for (RangedValue v : RangedValuesFor(m.type)) {
      const double at = RangedValueOf(m, v);
      const std::string why = RangeRefusal(m, v, at);
      if (why.empty())
        continue;
      const std::optional<MateRange> r = RangeOf(m, v);
      const std::string text =
          std::string(RangedValueName(v)) + " " + FormatRangedValue(v, at) +
          " is outside its range" +
          (v == RangedValue::Cone ? std::string(" (a cone of ") +
                                        FormatRangedValue(v, r->max) + ")"
                                  : " " + FormatRangedValue(v, r->min) +
                                        " .. " + FormatRangedValue(v, r->max));
      if (m.error.empty()) {
        m.error = text;
        report.erroredMates++;
      } else {
        m.error += "; " + text;
      }
      report.limits.push_back(
          {m.id, {}, m.name, v, at > r->max ? r->max : r->min, at, false});
      break;
    }
  }
  // Write solved transforms back to the non-`fixed` occurrences. Anchors keep
  // their stored transform (their world entry equals it); unmated occurrences
  // have no world entry and are untouched.
  for (Occurrence& o : asmDoc.GetOccurrences()) {
    if (o.fixed)
      continue;
    const auto it = world.find(o.id);
    if (it == world.end())
      continue;
    glm::dvec3 pos;
    glm::dquat rot;
    DecomposeRigid(it->second, pos, rot);
    if (!PoseToWrite(pos, rot, asmDoc, o))
      continue; // (the pose it holds, to a nanometre: kept as it is)
    report.placed++;
    o.position = pos;
    o.orientation = rot;
  }

  // Each pattern mate's two layouts compared again, closed form
  // (docs/assemblies/solver.md#pattern-mates): one that does not line up
  // says so on the mate, and the placement stands, as for a loop that does
  // not close.
  {
    std::vector<bool> usable(frames.size());
    for (size_t i = 0; i < frames.size(); i++)
      usable[i] = frames[i].usable;
    report.erroredMates += CheckPatternMates(asmDoc, partById, asmById, usable);
  }

  // Riders last: their parents have just been placed, and an attachment is a
  // composition off the result rather than an input to it.
  report.placed +=
      ApplyAttachments(asmDoc, partById, asmById, &report.erroredAttachments);

  // Every relation the solve could apply must now HOLD. One that does not is
  // a degree of freedom driven twice by relations that disagree — in a tree
  // the second is never applied, in a loop the pass settles on a compromise
  // — and either way the document claims a coupling the model does not
  // have. Reported on the relation, never left silent.
  // What a clutch or a pawl riding over its teeth has LIFTED, per DOF: the
  // relation that drives that DOF gave it its base, and the ride was added
  // on top, so the base is what this check must compare against. Without
  // this, a watch's yoke reports a fault every time its clutch rides up a
  // dog (generators/watch/README.md#keyless-works-and-winding).
  std::vector<std::pair<std::pair<uint64_t, MateDof>, double>> ridden;
  for (const Relation& r : asmDoc.GetRelations())
    if (r.rideMate != 0 && r.rideApplied != 0.0 &&
        !asmDoc.RelationSuppressed(r.id))
      ridden.push_back({{r.rideMate, r.rideDof}, r.rideApplied});
  const auto rideOn = [&](uint64_t mate, MateDof dof) {
    double sum = 0.0;
    for (const auto& [key, amount] : ridden)
      if (key.first == mate && key.second == dof)
        sum += amount;
    return sum;
  };
  for (Relation& r : asmDoc.GetRelations()) {
    if (!r.error.empty() || asmDoc.RelationSuppressed(r.id))
      continue;
    // A freewheel and a click are inequalities — one may slip, the other
    // holds — and their own pass says when they disagree. An equality test
    // here would read a clutch riding over a tooth as a fault.
    if (r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click)
      continue;
    uint64_t mateB = r.mateB;
    MateDof dofB = r.dofB;
    double want = 0.0, got = 0.0;
    if (r.HasTerms()) {
      // Over several mates: what the LAST member must be for the others
      // as they stand (an epicyclic's carrier, a planet's carrier). Any
      // member off the equation shows here, whichever one it is.
      if (r.terms.empty())
        continue;
      bool all = true;
      double sum = r.phase;
      for (size_t k = 0; k + 1 < r.terms.size(); k++) {
        const Mate* m = asmDoc.FindMateById(r.terms[k].mate);
        if (m == nullptr) {
          all = false;
          break;
        }
        sum -= r.terms[k].coefficient * MateDofValue(*m, r.terms[k].dof);
      }
      const RelationTerm& last = r.terms.back();
      const Mate* m = asmDoc.FindMateById(last.mate);
      if (!all || m == nullptr)
        continue;
      mateB = last.mate;
      dofB = last.dof;
      want = sum / last.coefficient + rideOn(mateB, dofB);
      got = MateDofValue(*m, dofB);
      if (r.kind == RelationKind::Table2D) {
        const Mate* mx = asmDoc.FindMateById(r.terms[0].mate);
        const Mate* my = asmDoc.FindMateById(r.terms[1].mate);
        const double x = MateDofValue(*mx, r.terms[0].dof);
        const double y = MateDofValue(*my, r.terms[1].dof);
        int outside = 0;
        want = Table2DValue(r.table2d, r.terms[0].dof == MateDof::Rotation,
                            r.terms[1].dof == MateDof::Rotation,
                            dofB == MateDof::Rotation, x, y, nullptr, nullptr,
                            &outside) +
               rideOn(mateB, dofB);
        if (outside != 0) {
          r.error = Table2DOutside(r, outside, x, y);
          report.erroredMates++;
          continue;
        }
      }
    } else {
      const Mate* a = asmDoc.FindMateById(r.mateA);
      const Mate* b = asmDoc.FindMateById(r.mateB);
      if (a == nullptr || b == nullptr)
        continue;
      want =
          RelationValue(r, MateDofValue(*a, r.dofA)) + rideOn(r.mateB, r.dofB);
      got = MateDofValue(*b, r.dofB);
      // A roller's pin first: rolling is the relation's too.
      if (const Mate* pin =
              HasRoller(r) ? asmDoc.FindMateById(r.rollerMate) : nullptr) {
        const double pw = RollerPinValue(r, MateDofValue(*a, r.dofA));
        const double pg = MateDofValue(*pin, MateDof::Rotation);
        if (std::abs(pw - pg) > 1e-4 * std::max(1.0, std::abs(pw)) &&
            std::abs(want - got) <= 1e-4 * std::max(1.0, std::abs(want))) {
          mateB = r.rollerMate;
          dofB = MateDof::Rotation;
          want = pw;
          got = pg;
        }
      }
    }
    // A loop closes to a tolerance, not exactly: allow it at the magnitude.
    if (std::abs(want - got) > 1e-4 * std::max(1.0, std::abs(want))) {
      const bool rot = dofB == MateDof::Rotation;
      const double k = rot ? angles::kDegPerRad : 1.0;
      // Name the other driver only when there is one. Said of every miss,
      // it sent the woodcutter's author looking for a second relation when
      // a loop's solve had moved the value (generators/woodcutter).
      bool another = false;
      for (const Relation& o : asmDoc.GetRelations()) {
        if (o.id == r.id || asmDoc.RelationSuppressed(o.id))
          continue;
        if (o.HasTerms()) {
          for (const RelationTerm& t : o.terms)
            another = another || (t.mate == mateB && t.dof == dofB);
        } else {
          another = another || (o.mateB == mateB && o.dofB == dofB);
        }
      }
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "not satisfied: mate %llu's %s is %.4f %s where this "
                    "relation wants %.4f — %s",
                    static_cast<unsigned long long>(mateB),
                    rot ? "rotation" : "offset", got * k, rot ? "deg" : "mm",
                    want * k,
                    another ? "another relation drives it too, and they "
                              "disagree"
                            : "the mates round it hold it elsewhere (a "
                              "loop that closes only there, or a held "
                              "value)");
      r.error = buf;
      report.erroredMates++;
    }
  }
  // The held DOFs go back to their authored values (see the top).
  for (const Held& h : held)
    SetMateDof(asmDoc.GetMates()[h.index], h.dof, h.authored);
  return report;
}

namespace {
std::atomic<uint64_t> g_solveCount{0};
} // namespace

uint64_t SolveCount() { return g_solveCount.load(); }

namespace {
// A mate whose expressions do not stand (assembly::EvaluateExprs) says so in
// every solve's answer: it stood at its last good values, which is not what
// it was asked for.
SolveReport WithExprErrors(AssemblyDocument& asmDoc, SolveReport report) {
  for (Mate& m : asmDoc.GetMates()) {
    if (m.exprError.empty())
      continue;
    if (m.error.empty()) {
      m.error = m.exprError;
      report.erroredMates++;
    } else if (m.error.find(m.exprError) == std::string::npos) {
      m.error = m.exprError + "; " + m.error;
    }
  }
  return report;
}
} // namespace

namespace {
SolveReport SolveOnce(AssemblyDocument& asmDoc, const PartResolver& partById,
                      const AssemblyResolver& asmById, const Driven& driven,
                      bool diagnose) {
  // Flexible sub-assemblies (v129) are solved by WRAPPING: the solve runs on
  // a copy with every flexible placement's inside added, and the answer is
  // written back. Nothing flexible, nothing to wrap.
  bool flexible = false;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    flexible = flexible || o.flexible;
  if (!flexible || !asmById) {
    // Nothing collapses, so nothing inside a placement is in error now.
    for (Occurrence& o : asmDoc.GetOccurrences())
      o.innerErrors.clear();
    Driven own = driven;
    if (!driven.path.empty())
      own.mate = 0; // a path with nothing to expand names no mate here
    std::erase_if(own.more,
                  [](const Driven::Pin& pin) { return !pin.path.empty(); });
    return WithExprErrors(asmDoc,
                          SolveCore(asmDoc, partById, asmById, own, diagnose));
  }
  FlexibleExpansion ex = ExpandFlexible(asmDoc, partById, asmById);
  Driven inner = driven;
  inner.mate = ex.MateId(driven.path, driven.mate);
  inner.path.clear();
  for (Driven::Pin& pin : inner.more) {
    pin.mate = ex.MateId(pin.path, pin.mate);
    pin.path.clear();
  }
  SolveReport report = SolveCore(ex.doc, partById, asmById, inner, diagnose);
  CollapseFlexible(ex, asmDoc, &report);
  return WithExprErrors(asmDoc, std::move(report));
}

} // namespace

SolveReport Solve(AssemblyDocument& asmDoc, const PartResolver& partById,
                  const AssemblyResolver& asmById, const Driven& driven,
                  bool diagnose) {
  g_solveCount.fetch_add(1, std::memory_order_relaxed);
  return SolveOnce(asmDoc, partById, asmById, driven, diagnose);
}

glm::dmat3 InertiaAbout(const std::vector<PointInertia>& parts,
                        const glm::dvec3& centre) {
  glm::dmat3 out(0.0);
  for (const PointInertia& p : parts) {
    const glm::dvec3 d = p.centre - centre;
    out += p.inertiaGmm2 + p.massG * (glm::dot(d, d) * glm::dmat3(1.0) -
                                      glm::outerProduct(d, d));
  }
  return out;
}

namespace {

void PlacementsInto(const AssemblyDocument& doc, const glm::dmat4& world,
                    const std::vector<uint64_t>& chain, const std::string& path,
                    bool mirrored, bool visible, uint64_t configurationId,
                    const Occurrence* owner, const PartResolver& partById,
                    const AssemblyResolver& asmById,
                    std::vector<uint64_t>& stack,
                    std::vector<AssemblyPlacement>& out) {
  if (stack.size() > 32)
    return; // Flatten refuses the tree, and says so
  for (const Occurrence& occ : doc.GetOccurrences()) {
    if (occ.refKind != OccurrenceRef::Assembly)
      continue;
    const AssemblyDocument* sub = asmById ? asmById(occ.partId) : nullptr;
    if (sub == nullptr ||
        std::find(stack.begin(), stack.end(), occ.partId) != stack.end())
      continue; // dangling, or a cycle Flatten names
    const bool vis = visible && occ.visible &&
                     !doc.OccurrenceSuppressedIn(configurationId, occ.id);
    const HandedPlacement handed =
        HandedStep(owner != nullptr ? InnerPlacement(*owner, occ) : occ.Rigid(),
                   mirrored, occ, partById);
    AssemblyPlacement pl;
    pl.doc = sub;
    pl.assemblyId = occ.partId;
    pl.world = world * handed.local;
    pl.chain = chain;
    pl.chain.push_back(occ.id);
    pl.path = path.empty() ? occ.name : path + "/" + occ.name;
    pl.mirrored = handed.mirrored;
    pl.visible = vis;
    out.push_back(pl);
    stack.push_back(occ.partId);
    PlacementsInto(*sub, pl.world, pl.chain, pl.path, pl.mirrored, vis,
                   occ.configurationId, occ.flexible ? &occ : nullptr, partById,
                   asmById, stack, out);
    stack.pop_back();
  }
}

// S as a 3x3: a point or a tensor of a reflected (opposite-hand) frame.
glm::dmat3 Reflection3() { return glm::dmat3(hand::Reflection()); }

std::string ChainText(const std::vector<uint64_t>& chain) {
  std::string t;
  for (const uint64_t id : chain)
    t += (t.empty() ? "" : "/") + std::to_string(id);
  return t;
}

bool StartsWith(const std::vector<uint64_t>& chain,
                const std::vector<uint64_t>& prefix) {
  return chain.size() >= prefix.size() &&
         std::equal(prefix.begin(), prefix.end(), chain.begin());
}

} // namespace

std::vector<AssemblyPlacement>
AssemblyPlacements(const AssemblyDocument& top, const PartResolver& partById,
                   const AssemblyResolver& asmById) {
  std::vector<AssemblyPlacement> out;
  AssemblyPlacement self;
  self.doc = &top;
  out.push_back(self);
  std::vector<uint64_t> stack;
  PlacementsInto(top, glm::dmat4(1.0), {}, "", false, true, 0, nullptr,
                 partById, asmById, stack, out);
  return out;
}

std::optional<glm::dvec3> MassItemWorld(const MassItem& item,
                                        const std::vector<FlatInstance>& flat,
                                        std::string* why) {
  const auto fail = [&](std::string w) -> std::optional<glm::dvec3> {
    if (why)
      *why = std::move(w);
    return std::nullopt;
  };
  if (item.place == MassItem::Place::At)
    return item.positionMm;
  if (item.place == MassItem::Place::Spread)
    return fail("a spread item is where what it is spread over is");
  for (const FlatInstance& inst : flat) {
    if (inst.rootOccurrenceId != item.occurrence.front() ||
        inst.innerIds.size() + 1 != item.occurrence.size() ||
        !std::equal(inst.innerIds.begin(), inst.innerIds.end(),
                    item.occurrence.begin() + 1))
      continue;
    glm::dmat4 frame = inst.world;
    if (item.frameId != 0) {
      const auto* f = dynamic_cast<const FrameFeature*>(
          datumframe::FindById(*inst.part, item.frameId));
      if (f == nullptr)
        return fail("its Frame (" + std::to_string(item.frameId) +
                    ") is gone from the part");
      frame = inst.mirrored ? frame * hand::Reflection() * f->Matrix() *
                                  hand::Reflection()
                            : frame * f->Matrix();
    }
    glm::dvec3 local = item.positionMm;
    if (inst.mirrored)
      local.y = -local.y;
    return glm::dvec3(frame * glm::dvec4(local, 1.0));
  }
  return fail("occurrence " + ChainText(item.occurrence) + " is gone");
}

AssemblyMass MassProperties(const AssemblyDocument& asmDoc,
                            const PartResolver& partById,
                            const AssemblyResolver& asmById,
                            const LaidUpResolver& laidUpOf,
                            const MassOptions& options) {
  AssemblyMass out;
  // By mass when every occurrence's is known; else the volume centroid,
  // which `massKnown` false labels (the RPC says `center_of_mass_from`).
  glm::dvec3 volumeMoment(0.0);
  // A5: aggregate over the LEAF parts of the tree. A resolver that finds no
  // assemblies flattens to exactly the top-level occurrences, which is the
  // pre-A5 behaviour.
  const AssemblyResolver none = [](uint64_t) -> const AssemblyDocument* {
    return nullptr;
  };
  const AssemblyResolver& subs = asmById ? asmById : none;
  auto flat = Flatten(asmDoc, partById, subs);
  if (!flat) {
    out.skipped.push_back(flat.error());
    out.massKnown = false;
    return out;
  }
  // Each leaf's whole id chain, and the row it weighs in (or none).
  std::vector<std::vector<uint64_t>> chains;
  std::vector<int> rowOf;
  for (const FlatInstance& inst : *flat) {
    std::vector<uint64_t> chain{inst.rootOccurrenceId};
    chain.insert(chain.end(), inst.innerIds.begin(), inst.innerIds.end());
    chains.push_back(chain);
    rowOf.push_back(-1);
    if (!inst.visible || (inst.part && inst.part->IsReference()))
      continue; // hidden/suppressed or reference parts weigh nothing
    std::string err;
    const Measure::LaidUpBodies laid =
        laidUpOf ? laidUpOf(inst) : Measure::LaidUpBodies{};
    const auto mass =
        Measure::MassOfPart(*inst.part, &err, inst.material, &laid);
    if (!mass) {
      out.skipped.push_back(inst.path + " (" + err + ")");
      out.massKnown = false;
      continue;
    }
    const glm::dmat4& xf = inst.world;
    const glm::dvec3 worldCom =
        glm::dvec3(xf * glm::dvec4(mass->centerOfMass, 1.0));

    OccurrenceMass om;
    // The TOP-LEVEL occurrence: a sub-assembly reports as one line, which is
    // the same choice contact and drawings make.
    om.occurrenceId = inst.rootOccurrenceId;
    om.name = inst.path;
    om.partId = inst.partId;
    om.chain = chain;
    om.volume = mass->volume; // volume is rigid-transform invariant
    om.centerOfMass = worldCom;
    om.massKnown = mass->massKnown; // mass is rigid-transform invariant
    om.massG = mass->massG;
    if (om.massKnown) {
      // The part's own, about its centre, turned with the placement.
      const glm::dmat3 rot(xf);
      om.inertiaGmm2 = rot * mass->inertiaGmm2 * glm::transpose(rot);
    }
    om.overridden = mass->overridden;
    for (const std::string& body : mass->overridden)
      out.overridden.push_back(inst.path + "/" + body);
    om.laidUp = mass->laidUp;
    for (const std::string& body : mass->laidUp)
      out.laidUp.push_back(inst.path + "/" + body);
    om.bySource = mass->bySource;
    om.part = inst.part;
    rowOf.back() = static_cast<int>(out.occurrences.size());
    out.occurrences.push_back(om);

    out.volume += mass->volume;
    volumeMoment += worldCom * mass->volume;
    if (!mass->massKnown)
      out.massKnown = false;
  }

  // The mass items (docs/assemblies/README.md#mass-items): the top's, and
  // each sub-assembly's through every placement of it.
  std::vector<PointInertia> points; // the items at a point, as weighed
  if (options.items) {
    // What each occurrence weighed before any spread item: each item takes
    // its share of these, so two items over one part add, not compound.
    std::vector<double> baseMass;
    std::vector<glm::dmat3> baseInertia;
    for (const OccurrenceMass& om : out.occurrences) {
      baseMass.push_back(om.massKnown ? om.massG : 0.0);
      baseInertia.push_back(om.inertiaGmm2);
    }
    const glm::dmat3 S = Reflection3();
    for (const AssemblyPlacement& pl :
         AssemblyPlacements(asmDoc, partById, subs)) {
      for (const MassItem& item : pl.doc->GetMassItems()) {
        ItemMass im;
        im.id = item.id;
        im.name = item.name;
        im.path = pl.path;
        im.via = pl.chain;
        im.massG = item.massG;
        im.basis = item.basis;
        im.note = item.note;
        const std::string who = pl.path.empty()
                                    ? "'" + item.name + "'"
                                    : "'" + pl.path + "/" + item.name + "'";
        const auto unresolved = [&](std::string why) {
          im.resolved = false;
          im.why = std::move(why);
          out.unknown.push_back(who + ": " + im.why);
          out.massKnown = false;
        };
        if (item.place == MassItem::Place::Spread) {
          im.place = "spread";
          // The visible leaves under each named occurrence.
          std::vector<size_t> leaves;
          for (const auto& c : item.spreadOver) {
            std::vector<uint64_t> full = pl.chain;
            full.insert(full.end(), c.begin(), c.end());
            size_t found = 0;
            for (size_t k = 0; k < flat->size(); k++)
              if (StartsWith(chains[k], full)) {
                found++;
                if (rowOf[k] >= 0 &&
                    std::find(leaves.begin(), leaves.end(), k) == leaves.end())
                  leaves.push_back(k);
              }
            if (found == 0 &&
                OccurrenceAtChain(asmDoc, full, subs) == nullptr) {
              unresolved("spread over occurrence " + ChainText(c) +
                         ", which is gone");
              break;
            }
          }
          if (!im.resolved) {
            out.items.push_back(im);
            continue;
          }
          double sum = 0.0;
          glm::dvec3 moment(0.0);
          bool unknown = false;
          for (const size_t k : leaves) {
            const OccurrenceMass& om = out.occurrences[rowOf[k]];
            if (!om.massKnown)
              unknown = true;
            sum += baseMass[rowOf[k]];
            moment += baseMass[rowOf[k]] * om.centerOfMass;
          }
          if (unknown) {
            unresolved("what it is spread over has an unknown mass");
          } else if (sum <= 0.0 || !pl.visible) {
            im.hidden = true; // hidden or suppressed: nothing to carry it
          } else {
            im.centerOfMass = moment / sum;
            im.factor = 1.0 + item.massG / sum;
            for (const size_t k : leaves) {
              OccurrenceMass& om = out.occurrences[rowOf[k]];
              const double share = item.massG / sum;
              om.massG += baseMass[rowOf[k]] * share;
              om.inertiaGmm2 += baseInertia[rowOf[k]] * share;
              om.spreadFactor += share;
              om.bySource[MassBasisName(item.basis)] +=
                  baseMass[rowOf[k]] * share;
            }
          }
          out.items.push_back(im);
          continue;
        }
        // At a point: of the assembly that holds it, or riding on a leaf.
        glm::dmat4 frame = pl.world; // the frame `positionMm` is in
        bool reflected = pl.mirrored;
        bool shown = pl.visible;
        im.place = item.place == MassItem::Place::On ? "on" : "at";
        if (item.place == MassItem::Place::On) {
          std::vector<uint64_t> full = pl.chain;
          full.insert(full.end(), item.occurrence.begin(),
                      item.occurrence.end());
          const FlatInstance* leaf = nullptr;
          for (size_t k = 0; k < flat->size() && !leaf; k++)
            if (chains[k] == full)
              leaf = &(*flat)[k];
          if (leaf == nullptr) {
            std::string why;
            const Occurrence* occ = OccurrenceAtChain(asmDoc, full, subs, &why);
            unresolved(occ == nullptr
                           ? why
                           : "occurrence " + ChainText(item.occurrence) +
                                 " is a sub-assembly; an item rides on a "
                                 "part");
            out.items.push_back(im);
            continue;
          }
          im.on = full;
          frame = leaf->world;
          reflected = leaf->mirrored;
          shown = leaf->visible && !leaf->part->IsReference();
          if (item.frameId != 0) {
            const auto* f = dynamic_cast<const FrameFeature*>(
                datumframe::FindById(*leaf->part, item.frameId));
            if (f == nullptr) {
              unresolved("its Frame (" + std::to_string(item.frameId) +
                         ") is gone from the part");
              out.items.push_back(im);
              continue;
            }
            // In the part's own frame: the Frame's placement. On the
            // opposite hand the part's bodies are reflected, and the
            // Frame with them.
            frame = reflected ? frame * hand::Reflection() * f->Matrix() *
                                    hand::Reflection()
                              : frame * f->Matrix();
          }
        }
        const glm::dvec3 local =
            reflected ? glm::dvec3(item.positionMm.x, -item.positionMm.y,
                                   item.positionMm.z)
                      : item.positionMm;
        im.centerOfMass = glm::dvec3(frame * glm::dvec4(local, 1.0));
        glm::dmat3 rot(frame);
        if (reflected)
          rot = rot * S; // a tensor given in the hand the part was drawn in
        if (item.inertiaGmm2)
          im.inertiaGmm2 = rot * *item.inertiaGmm2 * glm::transpose(rot);
        if (!shown) {
          im.hidden = true;
        } else {
          points.push_back({item.massG, im.centerOfMass, im.inertiaGmm2});
          out.bySource[MassBasisName(item.basis)] += item.massG;
        }
        out.items.push_back(im);
      }
    }
  }

  // The totals: every leaf as weighed (spread items in them), then the
  // items at a point.
  std::vector<PointInertia> all;
  glm::dvec3 massMoment(0.0);
  for (const OccurrenceMass& om : out.occurrences) {
    if (!om.massKnown)
      continue;
    out.massG += om.massG;
    massMoment += om.centerOfMass * om.massG;
    all.push_back({om.massG, om.centerOfMass, om.inertiaGmm2});
    for (const auto& [key, g] : om.bySource)
      out.bySource[key] += g;
  }
  for (const PointInertia& pt : points) {
    out.massG += pt.massG;
    massMoment += pt.centre * pt.massG;
    all.push_back(pt);
  }
  if (out.massKnown && out.massG > 0.0) {
    out.centerOfMass = massMoment / out.massG;
    out.inertiaGmm2 = InertiaAbout(all, out.centerOfMass);
  } else
    out.centerOfMass =
        out.volume > 0.0 ? volumeMoment / out.volume : glm::dvec3(0.0);
  if (!out.massKnown) {
    out.massG = 0.0;
    out.bySource.clear();
  }
  return out;
}

bool ChainUnder(const std::vector<uint64_t>& chain,
                const std::vector<uint64_t>& prefix) {
  return !prefix.empty() && chain.size() >= prefix.size() &&
         std::equal(prefix.begin(), prefix.end(), chain.begin());
}

MassShare
ShareOf(const AssemblyMass& am, const std::string& name,
        const std::function<bool(const std::vector<uint64_t>&)>& takeLeaf,
        const std::function<bool(const ItemMass&)>& takeItem) {
  MassShare out;
  out.name = name;
  std::vector<PointInertia> all;
  glm::dvec3 moment(0.0);
  for (size_t k = 0; k < am.occurrences.size(); k++) {
    const OccurrenceMass& om = am.occurrences[k];
    if (!takeLeaf(om.chain))
      continue;
    out.leaves++;
    out.occurrenceRows.push_back(k);
    if (!om.massKnown) {
      out.massKnown = false;
      out.unknown.push_back(om.name + ": a body with no material");
      continue;
    }
    out.massG += om.massG;
    moment += om.massG * om.centerOfMass;
    all.push_back({om.massG, om.centerOfMass, om.inertiaGmm2});
    for (const auto& [key, g] : om.bySource)
      out.bySource[key] += g;
  }
  for (const ItemMass& im : am.items) {
    // A spread item's mass is in the leaves it is spread over.
    if ((im.place == "spread" && im.resolved) || !takeItem(im))
      continue;
    out.items++;
    if (!im.resolved) {
      out.massKnown = false;
      out.unknown.push_back("mass item '" + im.name + "': " + im.why);
      continue;
    }
    if (im.hidden)
      continue; // on a hidden occurrence: it weighs nothing
    out.massG += im.massG;
    moment += im.massG * im.centerOfMass;
    all.push_back({im.massG, im.centerOfMass, im.inertiaGmm2});
    out.bySource[MassBasisName(im.basis)] += im.massG;
  }
  if (out.massKnown && out.massG > 0.0) {
    out.centerOfMass = moment / out.massG;
    out.inertiaGmm2 = InertiaAbout(all, out.centerOfMass);
  }
  if (!out.massKnown) {
    out.massG = 0.0;
    out.bySource.clear();
  }
  return out;
}

std::vector<MassShare> GroupShares(const AssemblyMass& am,
                                   const std::vector<MassGroup>& groups) {
  // Each leaf's group (-1: none): the member nearest it up the tree.
  const auto groupOfChain = [&](const std::vector<uint64_t>& chain) -> int {
    int best = -1;
    size_t depth = 0;
    for (size_t g = 0; g < groups.size(); g++)
      for (const MassGroupMember& m : groups[g].members)
        if (!m.occurrence.empty() && ChainUnder(chain, m.occurrence) &&
            m.occurrence.size() > depth) {
          best = static_cast<int>(g);
          depth = m.occurrence.size();
        }
    return best;
  };
  const auto groupOfItem = [&](const ItemMass& im) -> int {
    if (im.via.empty())
      for (size_t g = 0; g < groups.size(); g++)
        for (const MassGroupMember& m : groups[g].members)
          if (m.item != 0 && m.item == im.id)
            return static_cast<int>(g);
    if (!im.on.empty())
      return groupOfChain(im.on);
    if (!im.via.empty())
      return groupOfChain(im.via);
    return -1;
  };
  std::vector<MassShare> out;
  for (size_t g = 0; g <= groups.size(); g++) {
    const int want = g < groups.size() ? static_cast<int>(g) : -1;
    out.push_back(ShareOf(
        am, g < groups.size() ? groups[g].name : "ungrouped",
        [&](const std::vector<uint64_t>& c) { return groupOfChain(c) == want; },
        [&](const ItemMass& im) { return groupOfItem(im) == want; }));
  }
  return out;
}

const Occurrence* OccurrenceAtChain(const AssemblyDocument& top,
                                    const std::vector<uint64_t>& chain,
                                    const AssemblyResolver& asmById,
                                    std::string* why, bool* flexible) {
  if (flexible)
    *flexible = false;
  const AssemblyDocument* doc = &top;
  const Occurrence* occ = nullptr;
  std::string got;
  for (size_t i = 0; i < chain.size(); i++) {
    if (i > 0) {
      if (occ->refKind != OccurrenceRef::Assembly) {
        if (why)
          *why = "occurrence " + got + " ('" + occ->name +
                 "') is a part, so nothing is inside it";
        return nullptr;
      }
      if (flexible && occ->flexible)
        *flexible = true;
      doc = asmById ? asmById(occ->partId) : nullptr;
    }
    occ = doc ? doc->FindById(chain[i]) : nullptr;
    if (occ == nullptr) {
      if (why)
        *why = "occurrence " + std::to_string(chain[i]) +
               (got.empty() ? std::string() : " inside " + got) + " is gone";
      return nullptr;
    }
    got += (got.empty() ? "" : "/") + std::to_string(chain[i]);
  }
  if (occ == nullptr && why)
    *why = "an empty occurrence chain";
  return occ;
}

bool IsReferenceEnvelope(const Body& body) {
  return body.reference && (!body.hullPlanes.empty() || body.IsMesh());
}

std::vector<Body> OccurrenceChainBodies(const AssemblyDocument& top,
                                        const PartResolver& partById,
                                        const AssemblyResolver& asmById,
                                        const std::vector<uint64_t>& chain,
                                        bool referenceEnvelopes) {
  if (chain.empty())
    return {};
  const auto flat = Flatten(top, partById, asmById);
  if (!flat)
    return {};
  std::vector<Body> out;
  for (const FlatInstance& inst : *flat) {
    if (!inst.visible || inst.part == nullptr ||
        inst.rootOccurrenceId != chain.front() ||
        inst.innerIds.size() < chain.size() - 1 ||
        !std::equal(chain.begin() + 1, chain.end(), inst.innerIds.begin()))
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (referenceEnvelopes) {
        if (!IsReferenceEnvelope(b))
          continue;
        Body nb = PlacedBody(b, inst.world);
        nb.reference = false; // the envelope is the volume's matter
        out.push_back(std::move(nb));
        continue;
      }
      if (b.reference)
        continue; // a derived ghost is not the occurrence's matter
      out.push_back(PlacedBody(b, inst.world));
    }
  }
  return out;
}

} // namespace assembly
