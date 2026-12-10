// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/PatternMate.h"

#include "core/Document.h"
#include "core/Handedness.h"
#include "core/features/HolePatternFeature.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <map>

namespace assembly {

namespace {

std::string Mm2(double mm) { return std::format("{:.2f}", mm); }

// The patterns a part has, "id (name)", for a refusal.
std::string PatternsOf(const Document& part) {
  std::string out;
  for (const auto& f : part.GetFeatures())
    if (dynamic_cast<const HolePatternFeature*>(f.get()) != nullptr)
      out += (out.empty() ? "" : ", ") + std::to_string(f->GetId()) + " (" +
             f->GetName() + ")";
  return out.empty() ? std::string("none") : out;
}

// A copy's snapshot is behind its source's holes as they are now.
bool Behind(const HolePatternFeature& copy, const HolePatternFeature& source) {
  const std::vector<PatternHole>& now = source.Holes();
  if (now.size() != copy.snapshot.size())
    return true;
  std::map<uint32_t, glm::dvec2> at;
  for (const PatternHole& h : now)
    at[h.id] = h.uv;
  for (const HolePatternFeature::SnapshotHole& s : copy.snapshot) {
    const auto it = at.find(s.id);
    if (it == at.end() || glm::length(it->second - s.uv) > 1e-9)
      return true;
  }
  return copy.thread != source.thread;
}

} // namespace

std::optional<PlacedPatternSide>
ResolveConnectorPattern(const Connector& c, const AssemblyDocument& asmDoc,
                        const PartResolver& partById,
                        const AssemblyResolver& asmById, std::string* whyNot) {
  const auto fail = [&](std::string why) -> std::optional<PlacedPatternSide> {
    if (whyNot != nullptr)
      *whyNot = std::move(why);
    return std::nullopt;
  };
  const Occurrence* occ = asmDoc.FindById(c.occurrenceId);
  if (occ == nullptr)
    return fail("its occurrence no longer exists");
  PlacedPatternSide side;
  side.mirrored = occ->mirror;
  side.label = occ->name;
  const Occurrence* leaf = occ;
  if (!c.innerPath.empty()) {
    if (occ->refKind != OccurrenceRef::Assembly)
      return fail("it has a path into a sub-assembly but places a part");
    const AssemblyDocument* doc = asmById ? asmById(occ->partId) : nullptr;
    if (doc == nullptr)
      return fail("its sub-assembly is not loaded");
    const Occurrence* owner = occ;
    for (const uint64_t id : c.innerPath) {
      if (doc == nullptr)
        return fail("its path goes deeper than the assembly does");
      const Occurrence* inner = doc->FindById(id);
      if (inner == nullptr)
        return fail("the part it points at inside the sub-assembly is gone");
      const HandedPlacement handed = HandedStep(
          owner->flexible ? InnerPlacement(*owner, *inner) : inner->Rigid(),
          side.mirrored, *inner, partById);
      side.innerXf = side.innerXf * handed.local;
      side.mirrored = handed.mirrored;
      side.label += "/" + inner->name;
      owner = inner;
      leaf = inner;
      doc = inner->refKind == OccurrenceRef::Assembly && asmById
                ? asmById(inner->partId)
                : nullptr;
    }
  }
  if (leaf->refKind == OccurrenceRef::Assembly)
    return fail("'" + leaf->name +
                "' is a sub-assembly, which has no hole patterns of its own: "
                "give inner_path down to the part whose pattern you mean");
  const Document* part = partById(leaf->partId, leaf->configurationId);
  if (part == nullptr)
    return fail("the part document is not loaded");
  const Feature* f = part->FindFeatureById(c.anchor.patternId);
  const auto* hp = dynamic_cast<const HolePatternFeature*>(f);
  if (hp == nullptr)
    return fail(
        "pattern " + std::to_string(c.anchor.patternId) +
        " is not a hole pattern of its part; there: " + PatternsOf(*part));
  if (hp->IsSuppressed())
    return fail("hole pattern '" + hp->GetName() + "' is suppressed");
  if (!hp->GetError().empty())
    return fail("hole pattern '" + hp->GetName() +
                "' did not resolve: " + hp->GetError());
  side.part = part;
  side.pattern = hp;
  side.partId = leaf->partId;
  side.label += "/" + hp->GetName();
  return side;
}

glm::dvec3 HandedPoint(const glm::dvec3& p, bool mirrored) {
  return mirrored ? glm::dvec3(hand::Reflection() * glm::dvec4(p, 1.0)) : p;
}

glm::dmat4 PlacedJointFrame(const PlacedPatternSide& side) {
  const glm::dmat4& f = side.pattern->JointFrame();
  return side.innerXf * (side.mirrored ? hand::MirroredFrame(f) : f);
}

std::vector<std::pair<uint32_t, glm::dvec2>>
PlacedHoles(const PlacedPatternSide& side) {
  std::vector<std::pair<uint32_t, glm::dvec2>> out;
  for (const PatternHole& h : side.pattern->Holes())
    out.push_back({h.id, side.mirrored ? glm::dvec2(-h.uv.x, h.uv.y) : h.uv});
  return out;
}

PatternComparison ComparePatterns(const PlacedPatternSide& a,
                                  const PlacedPatternSide& b) {
  PatternComparison out;
  const auto holesA = PlacedHoles(a);
  auto holesB = PlacedHoles(b);
  // b's frame on a's, turned over about X: [u, v] -> [u, -v].
  for (auto& [id, uv] : holesB)
    uv.y = -uv.y;
  out.holesA = holesA.size();
  out.holesB = holesB.size();
  const HolePatternFeature& pa = *a.pattern;
  const HolePatternFeature& pb = *b.pattern;
  const bool aCopiesB =
      pa.copy && pa.sourcePart == b.partId && pa.sourcePattern == pb.GetId();
  const bool bCopiesA =
      pb.copy && pb.sourcePart == a.partId && pb.sourcePattern == pa.GetId();
  out.linked = aCopiesB || bCopiesA;
  if (aCopiesB && Behind(pa, pb))
    out.behind = "'" + a.label + "' is behind '" + b.label + "'";
  else if (bCopiesA && Behind(pb, pa))
    out.behind = "'" + b.label + "' is behind '" + a.label + "'";

  const double inf = std::numeric_limits<double>::infinity();
  const auto worse = [&](uint32_t id, double mm) {
    if (mm > out.worstMm) {
      out.worstMm = mm;
      out.worstHole = id;
    }
  };
  if (out.linked) {
    std::map<uint32_t, glm::dvec2> atB;
    for (const auto& [id, uv] : holesB)
      atB[id] = uv;
    std::string unpaired;
    for (const auto& [id, uv] : holesA) {
      const auto it = atB.find(id);
      if (it == atB.end()) {
        if (unpaired.empty())
          unpaired = "hole " + std::to_string(id) + " of '" + a.label +
                     "' has no partner in '" + b.label + "'";
        worse(id, inf);
        continue;
      }
      worse(id, glm::length(it->second - uv));
      atB.erase(it);
    }
    for (const auto& [id, uv] : atB) {
      (void)uv;
      if (unpaired.empty())
        unpaired = "hole " + std::to_string(id) + " of '" + b.label +
                   "' has no partner in '" + a.label + "'";
      worse(id, inf);
    }
    out.ok = out.worstMm <= kPatternAlignMm;
    if (!out.ok)
      out.text = !unpaired.empty() ? unpaired
                                   : "hole " + std::to_string(out.worstHole) +
                                         " is " + Mm2(out.worstMm) + " mm off";
    return out;
  }
  if (holesA.size() != holesB.size()) {
    out.worstMm = inf;
    out.text = "'" + a.label + "' has " + std::to_string(holesA.size()) +
               " holes and '" + b.label + "' " + std::to_string(holesB.size());
    return out;
  }
  // Unlinked: each hole's nearest on the other side, both ways round, so two
  // holes of a sharing one of b's leaves b's other hole reading far.
  const auto nearest = [](const glm::dvec2& p, const auto& others) {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& [id, uv] : others) {
      (void)id;
      best = std::min(best, glm::length(uv - p));
    }
    return best;
  };
  for (const auto& [id, uv] : holesA)
    worse(id, nearest(uv, holesB));
  for (const auto& [id, uv] : holesB) {
    const double mm = nearest(uv, holesA);
    if (mm > out.worstMm) {
      // Named by the nearest hole of a, which is the one a reader finds.
      uint32_t closest = id;
      double best = inf;
      for (const auto& [ida, uva] : holesA)
        if (glm::length(uva - uv) < best) {
          best = glm::length(uva - uv);
          closest = ida;
        }
      out.worstMm = mm;
      out.worstHole = closest;
    }
  }
  out.ok = out.worstMm <= kPatternAlignMm;
  if (!out.ok)
    out.text = "hole " + std::to_string(out.worstHole) + " is " +
               Mm2(out.worstMm) + " mm off";
  return out;
}

bool IsPatternMate(const Mate& m) {
  return m.a.anchor.patternId != 0 && m.b.anchor.patternId != 0;
}

int CheckPatternMates(AssemblyDocument& asmDoc, const PartResolver& partById,
                      const AssemblyResolver& asmById,
                      const std::vector<bool>& usable) {
  int errored = 0;
  std::vector<Mate>& mates = asmDoc.GetMates();
  for (size_t i = 0; i < mates.size(); i++) {
    Mate& m = mates[i];
    if (i >= usable.size() || !usable[i] || !IsPatternMate(m))
      continue;
    const auto a = ResolveConnectorPattern(m.a, asmDoc, partById, asmById);
    const auto b = ResolveConnectorPattern(m.b, asmDoc, partById, asmById);
    if (!a || !b)
      continue; // the frames resolved, so this cannot fail; nothing to say
    const PatternComparison cmp = ComparePatterns(*a, *b);
    if (cmp.ok)
      continue;
    if (std::isfinite(cmp.worstMm)) // a hole with no partner has no distance
      m.misalignedMm = cmp.worstMm;
    std::string text = "holes do not line up: " + cmp.text;
    if (!cmp.behind.empty())
      text += " (" + cmp.behind + ")";
    if (m.error.empty()) {
      m.error = std::move(text);
      errored++;
    } else {
      m.error += "; " + text;
    }
  }
  return errored;
}

} // namespace assembly
