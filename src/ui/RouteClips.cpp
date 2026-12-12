// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Clip sites in the app (docs/assemblies/routing.md#clip-sites): the search
// (core/RouteSites.h) over the assembly in front, with its clip read off a
// part, and clip_route, which places a clip at each site -- the clip, its
// stop on the run, and the joint or the bolt that holds it -- as one undo
// step.

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/RouteField.h"
#include "core/RouteMotion.h"
#include "core/RouteSites.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/JointTool.h"
#include "ui/MotionActions.h"
#include "ui/RouteActions.h"

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Standard_Failure.hxx>
#include <gp_Pnt.hxx>

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

namespace ui {

namespace {

const FrameFeature* FrameOf(Document& part, uint64_t id) {
  return id == 0 ? nullptr
                 : dynamic_cast<const FrameFeature*>(part.FindFeatureById(id));
}

std::string PartName(const AppState& state, uint64_t partId) {
  for (const PartSlot& s : state.parts)
    if (s.id == partId)
      return s.name;
  return "part " + std::to_string(partId);
}

// The part's bodies as one shape: what a clip's mesh and box are read off.
std::optional<CADShape> PartShape(Document& part) {
  std::vector<CADShape> shapes;
  for (const Body& b : part.GetBodies())
    if (b.shape.IsValid())
      shapes.push_back(b.shape);
  if (shapes.empty())
    return std::nullopt;
  return shapes.size() == 1 ? shapes.front() : CADShape::CompoundOf(shapes);
}

// The box of `mesh` (in its own frame) seen from `frame` (that frame's
// coordinates of it): the eight corners, transformed.
route::Box BoxIn(const collide::Mesh& mesh, const glm::dmat4& toFrame) {
  route::Box b;
  for (int k = 0; k < 8; k++) {
    const glm::dvec3 c((k & 1) ? mesh.Max().x : mesh.Min().x,
                       (k & 2) ? mesh.Max().y : mesh.Min().y,
                       (k & 4) ? mesh.Max().z : mesh.Min().z);
    b.Add(glm::dvec3(toFrame * glm::dvec4(c, 1.0)));
  }
  return b;
}

uint64_t ActiveSlot(const AppState& state) {
  return state.parts[static_cast<size_t>(state.activePart)].id;
}

// A placement as an occurrence holds it.
void SetPlacement(Occurrence& o, const glm::dmat4& m) {
  o.position = glm::dvec3(m[3]);
  o.orientation = glm::normalize(glm::quat_cast(glm::dmat3(m)));
}

// The exact nearest point of a leaf's body to `p` (assembly frame), from
// its B-Rep: a seat placed off the mesh would stand up to the mesh's
// deflection off a curved face, and a joint takes faces within 0.1 mm.
std::optional<glm::dvec3> ExactFoot(AppState& state, uint64_t root,
                                    const std::vector<uint64_t>& inner,
                                    size_t body, const glm::dvec3& p) {
  for (const assembly::FlatInstance& f : FlattenActiveAssembly(state)) {
    if (f.rootOccurrenceId != root || f.innerIds != inner || !f.part)
      continue;
    if (body >= f.part->GetBodies().size())
      return std::nullopt;
    const CADShape& shape = f.part->GetBodies()[body].shape;
    const glm::dvec3 local =
        glm::dvec3(glm::inverse(f.world) * glm::dvec4(p, 1.0));
    try {
      BRepExtrema_DistShapeShape d(
          BRepBuilderAPI_MakeVertex(gp_Pnt(local.x, local.y, local.z)).Vertex(),
          shape.GetShape(), Extrema_ExtFlag_MIN);
      if (!d.IsDone() || d.NbSolution() < 1)
        return std::nullopt;
      const gp_Pnt q = d.PointOnShape2(1);
      return glm::dvec3(f.world * glm::dvec4(q.X(), q.Y(), q.Z(), 1.0));
    } catch (const Standard_Failure&) {
      return std::nullopt;
    }
  }
  return std::nullopt;
}

} // namespace

std::string ReadClipShape(AppState& state, const ClipPart& clip,
                          route::ClipShape& out) {
  Document* part = PartDocById(state, clip.partId);
  if (part == nullptr)
    return "no part " + std::to_string(clip.partId) + " (list_parts)";
  const std::string name = PartName(state, clip.partId);
  const FrameFeature* bore = FrameOf(*part, clip.frameId);
  if (bore == nullptr)
    return "the clip's `frame` is no Frame of '" + name +
           "': name the Frame its bore runs along";
  const FrameFeature* seat = FrameOf(*part, clip.seatId);
  if (seat == nullptr)
    return "the clip needs `seat`: a Frame of '" + name +
           "' on the face it is fixed by, its Z out of that face toward what "
           "it is fixed to";
  const glm::dvec3 bz = glm::normalize(bore->ZAxis());
  const glm::dvec3 sz = glm::normalize(seat->ZAxis());
  if (std::abs(glm::dot(bz, sz)) >
      std::sin(route::kSquareDeg * 3.14159265358979323846 / 180.0))
    return "the clip's seat does not stand square to its bore (its Z is " +
           std::format("{:.1f}",
                       std::acos(std::clamp(glm::dot(bz, sz), -1.0, 1.0)) *
                           180.0 / 3.14159265358979323846) +
           " degrees from the bore's)";
  out.reachMm = glm::dot(seat->Origin() - bore->Origin(), sz);
  if (!(out.reachMm > 0.0))
    return "the clip's seat is not out from its bore along the seat's Z "
           "(its reach is " +
           Mm(out.reachMm) + ")";
  const glm::dmat4 toBore = glm::inverse(bore->Matrix());
  out.seatDir = glm::normalize(glm::dvec3(toBore * glm::dvec4(sz, 0.0)));
  out.boreMm = bore->route ? bore->route->boreMm.value : 0.0;
  if (bore->route && bore->route->stubMm)
    out.stubMm = bore->route->stubMm->value;
  const std::optional<CADShape> shape = PartShape(*part);
  if (!shape)
    return "'" + name + "' has no body to be a clip";
  out.mesh = collide::Cached(*shape);
  if (!out.mesh || out.mesh->Empty())
    out.mesh = collide::Mesh::Build(*shape);
  if (!out.mesh || out.mesh->Empty())
    return "'" + name + "' does not mesh";
  out.meshToBore = toBore;
  const route::Box box = BoxIn(*out.mesh, toBore);
  out.widthMm = box.hi.z - box.lo.z;
  if (!(out.widthMm > 0.0))
    return "'" + name + "' has no width along its bore";
  return {};
}

namespace {

// The search set up: the route, its run, the fields, the clip.
struct Search {
  const Route* route = nullptr;
  route::Section section;
  route::Resolution res;
  std::shared_ptr<const route::Field> on, keep;
  std::vector<std::vector<uint64_t>> onPaths;
  route::SitesIn in;
};

bool Prepare(AppState& state, const ClipSiteAsk& ask, Search& s,
             std::string* why, bool needSpacing = true) {
  const auto fail = [&](const std::string& w) {
    if (why)
      *why = w;
    return false;
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  AssemblyDocument& a = *state.assembly;
  s.route = a.FindRouteById(ask.route);
  if (s.route == nullptr)
    return fail("no route " + std::to_string(ask.route) +
                " here (list_routes)");
  const Route& r = *s.route;
  if (!r.solved || !r.error.empty())
    return fail("route '" + r.name + "' has no solved run to search along" +
                (r.error.empty() ? std::string() : ": " + r.error));
  const double spacing =
      ask.spacingMm ? *ask.spacingMm : r.maxUnsupportedMm.value_or(0.0);
  if (needSpacing && !(spacing > 0.0))
    return fail("route '" + r.name +
                "' states no max_unsupported_mm: give spacing_mm, the "
                "longest run a clip may leave unheld");
  if (ask.on.empty())
    return fail("`on` names no occurrence a clip may be fixed to");
  std::string w;
  const auto sec = route::ResolveSection(r, state.projectRouteTypes, &w);
  if (!sec)
    return fail(w);
  s.section = *sec;
  s.res = route::Resolve(a, r, *sec, PartResolverFor(state),
                         AssemblyResolverFor(state));
  if (!s.res.error.empty())
    return fail(s.res.error);
  route::ClipShape clip;
  if (ask.clip) {
    if (ask.reachMm || ask.widthMm || ask.boreMm)
      return fail("the clip's reach, width and bore are read off its part: "
                  "give `clip` or reach_mm and width_mm, not both");
    if (std::string e = ReadClipShape(state, *ask.clip, clip); !e.empty())
      return fail(e);
  } else {
    if (!ask.reachMm || !ask.widthMm)
      return fail("without `clip` (a part with its bore and seat frames), "
                  "give reach_mm (its bore's axis to its seat) and width_mm "
                  "(along the run)");
    clip.reachMm = *ask.reachMm;
    clip.widthMm = *ask.widthMm;
    clip.boreMm = ask.boreMm.value_or(0.0);
  }
  if (clip.boreMm > 0.0 && clip.boreMm + 1e-9 < s.section.odMm)
    return fail("the clip's " + Mm(clip.boreMm) + " bore does not pass the " +
                Mm(s.section.odMm) + " run");
  // the bodies near the run: its samples grown by what a site reaches
  const double stand = ask.maxStandOffMm.value_or(clip.reachMm);
  route::Reach reach;
  for (const route::Solved::Branch& b : r.solved->branches)
    reach.AddLine(b.samples, 100.0,
                  clip.reachMm + stand + clip.widthMm + s.section.odMm);
  s.onPaths = ask.on;
  const route::Leaves onLeaves(a, PartResolverFor(state),
                               AssemblyResolverFor(state), ask.on);
  if (!onLeaves.Error().empty())
    return fail(onLeaves.Error());
  s.on = onLeaves.Take(reach);
  if (clip.mesh) {
    const route::Leaves keep(
        a, PartResolverFor(state), AssemblyResolverFor(state),
        ask.keepClear.value_or(std::vector<std::vector<uint64_t>>{}));
    if (!keep.Error().empty())
      return fail(keep.Error());
    s.keep = keep.Take(reach);
  }
  s.in.route = s.route;
  s.in.solved = r.solved.get();
  s.in.nodes = &s.res.nodes;
  s.in.spacingMm = spacing;
  s.in.from = ask.from;
  s.in.to = ask.to;
  s.in.clip = clip;
  s.in.maxStandOffMm = stand;
  s.in.on = s.on.get();
  s.in.keepClear = s.keep.get();
  if (ask.study) {
    const MotionStudy* study = a.FindMotionStudyById(*ask.study);
    if (study == nullptr)
      return fail("no motion study " + std::to_string(*ask.study) +
                  " in this assembly (list_motion_studies)");
    const motion::Result* run = MotionResultFor(state, *ask.study);
    if (run == nullptr || MotionResultStale(state, *ask.study))
      return fail(
          "the sites are scored over a stored run, and study '" + study->name +
          "' has " +
          (run ? "a stale one (" + MotionStaleWhy(state, *ask.study) + ")"
               : std::string("none")) +
          ": run_motion_study first");
    for (const motion::Sample& smp : run->samples)
      if (!smp.solved)
        return fail("a sample of study '" + study->name +
                    "' did not solve, so the run there is unknown");
    route::SitesMotionIn mi;
    mi.motion.asmDoc = &a;
    mi.motion.parts = PartResolverFor(state);
    mi.motion.assemblies = AssemblyResolverFor(state);
    mi.motion.run = run;
    mi.motion.projectTypes = state.projectRouteTypes;
    mi.route = s.route;
    mi.section = s.section;
    mi.on = s.on.get();
    mi.onPaths = s.onPaths;
    mi.clipBoreMm = clip.boreMm;
    mi.clipStubMm = clip.stubMm;
    std::string mw;
    s.in.overMotion = route::ClipSitesOverMotion(mi, &mw);
    if (!s.in.overMotion)
      return fail("route '" + r.name + "' over study '" + study->name +
                  "': " + mw);
  }
  return true;
}

} // namespace

bool FindRouteClipSites(AppState& state, const ClipSiteAsk& ask,
                        route::Sites& out, std::string* why) {
  Search s;
  if (!Prepare(state, ask, s, why))
    return false;
  out = route::FindClipSites(s.in);
  if (!out.error.empty()) {
    if (why)
      *why = out.error;
    return false;
  }
  return true;
}

bool ClipRoute(AppState& state, const ClipRouteAsk& ask,
               std::vector<ClipPlaced>& out, std::string* why) {
  out.clear();
  const auto fail = [&](const std::string& w) {
    if (why)
      *why = w;
    return false;
  };
  if (!ask.search.clip)
    return fail("clip_route places a part: give `clip` {part, frame, seat}");
  if (!state.assembly)
    return fail("the active document is not an assembly");
  Search s;
  ClipSiteAsk search = ask.search;
  if (!ask.sites.empty() && search.on.empty())
    for (const ClipRouteAsk::Site& site : ask.sites)
      if (std::find(search.on.begin(), search.on.end(), site.on) ==
          search.on.end())
        search.on.push_back(site.on);
  if (!Prepare(state, search, s, why, ask.sites.empty()))
    return false;
  const Route& r = *s.route;
  // The sites: given, each judged again where it is, or the search's.
  std::vector<route::SiteCandidate> sites;
  if (ask.sites.empty()) {
    const route::Sites found = route::FindClipSites(s.in);
    if (!found.error.empty())
      return fail(found.error);
    std::string missing;
    for (size_t i = 0; i < found.supports.size(); i++) {
      const route::SiteWindow& w = found.supports[i];
      if (w.chosen < 0) {
        missing +=
            (missing.empty() ? "" : "; ") +
            std::format("support {} ({:.0f}-{:.0f} mm along the run): ", i + 1,
                        w.loMm, w.hiMm) +
            w.why;
        continue;
      }
      sites.push_back(w.candidates[static_cast<size_t>(w.chosen)]);
    }
    if (!missing.empty())
      return fail("route '" + r.name +
                  "' has supports with no site, so no "
                  "clip was placed: " +
                  missing +
                  " -- give `sites` for the rest (route_clip_sites lists "
                  "them), or another `on`");
    if (sites.empty())
      return fail("route '" + r.name + "' needs no clip at a spacing of " +
                  Mm(s.in.spacingMm));
  } else {
    for (size_t i = 0; i < ask.sites.size(); i++) {
      const ClipRouteAsk::Site& site = ask.sites[i];
      size_t leaf = SIZE_MAX;
      double bestOffset = std::numeric_limits<double>::infinity();
      route::SiteCandidate best;
      for (size_t k = 0; k < s.on->Leaves().size(); k++) {
        const route::FieldLeaf& l = s.on->Leaves()[k];
        std::vector<uint64_t> path{l.root};
        path.insert(path.end(), l.inner.begin(), l.inner.end());
        if (path.size() < site.on.size() ||
            !std::equal(site.on.begin(), site.on.end(), path.begin()))
          continue;
        // the body under it nearest the run there
        bool found = false;
        route::SiteCandidate c = route::SiteAt(s.in, site.atMm, k, &found);
        if (found && c.offsetMm < bestOffset) {
          bestOffset = c.offsetMm;
          leaf = k;
          best = std::move(c);
        }
      }
      if (leaf != SIZE_MAX)
        sites.push_back(best);
      if (leaf == SIZE_MAX)
        return fail(std::format("sites[{}]: no surface of its `on` within the "
                                "clip's reach of the run there",
                                i));
      if (!sites.back().rule.empty())
        return fail(std::format("sites[{}]: ", i) + sites.back().rejected);
      if (s.in.overMotion) {
        int sample = -1;
        if (const std::string w = s.in.overMotion(sites.back(), &sample);
            !w.empty())
          return fail(std::format("sites[{}]: ", i) + w);
      }
    }
  }
  // Where each clip (and spacer) goes, checked before anything is placed.
  Document* clipDoc = PartDocById(state, ask.search.clip->partId);
  const FrameFeature* boreF = FrameOf(*clipDoc, ask.search.clip->frameId);
  const FrameFeature* boltF =
      ask.fasten ? FrameOf(*clipDoc, ask.search.clip->boltId) : nullptr;
  if (ask.fasten && boltF == nullptr)
    return fail("to bolt it, the clip names `bolt`: a Frame of '" +
                PartName(state, ask.search.clip->partId) +
                "' where the bolt's head bears, its Z along the bolt");
  double spacerT = 0.0;
  glm::dmat4 spacerFrame{1.0};
  if (ask.spacer) {
    Document* sp = PartDocById(state, ask.spacer->partId);
    if (sp == nullptr)
      return fail("no spacer part " + std::to_string(ask.spacer->partId));
    const FrameFeature* f = FrameOf(*sp, ask.spacer->frameId);
    if (f == nullptr)
      return fail("the spacer's `frame` is no Frame of '" +
                  PartName(state, ask.spacer->partId) +
                  "': name the Frame on its face against the surface, its Z "
                  "toward the clip");
    spacerFrame = f->Matrix();
    const std::optional<CADShape> shape = PartShape(*sp);
    if (!shape)
      return fail("the spacer '" + PartName(state, ask.spacer->partId) +
                  "' has no body");
    auto mesh = collide::Cached(*shape);
    if (!mesh || mesh->Empty())
      mesh = collide::Mesh::Build(*shape);
    spacerT = BoxIn(*mesh, glm::inverse(spacerFrame)).hi.z;
    if (!(spacerT > 0.0))
      return fail("the spacer stands nothing out along its frame's Z");
  }
  const route::ClipShape& clip = s.in.clip;
  const double od = s.section.odMm;
  for (size_t i = 0; i < sites.size(); i++) {
    const route::SiteCandidate& c = sites[i];
    ClipPlaced p;
    p.atMm = c.at;
    p.sMm = c.sMm;
    p.on = c.on;
    p.standOffMm = c.standOffMm;
    const std::optional<glm::dvec3> foot =
        ExactFoot(state, c.onRoot, c.onInner, c.onBody, c.at);
    const glm::dvec3 f = foot.value_or(c.foot);
    glm::dvec3 n = c.at - f;
    n = glm::length(n) > 1e-12 ? glm::normalize(n) : c.normal;
    double lift = clip.reachMm;
    if (c.standOffMm > 0.0) {
      if (!ask.spacer)
        return fail(std::format("the site at {:.0f} mm along the run stands "
                                "{} off '{}': name a `spacer` that fills it "
                                "(or another site)",
                                c.sMm, Mm(c.standOffMm), c.on));
      if (std::abs(c.standOffMm - spacerT) > 0.5 * od)
        return fail(std::format(
            "the site at {:.0f} mm along the run stands {} off '{}', and the "
            "spacer is {} thick: the clip on it would hold the run {} off "
            "where it passes",
            c.sMm, Mm(c.standOffMm), c.on, Mm(spacerT),
            Mm(std::abs(c.standOffMm - spacerT))));
      lift += spacerT;
      // the spacer's face on the surface, its Z toward the clip, its X
      // along the run
      glm::dvec3 x = c.direction - glm::dot(c.direction, n) * n;
      x = glm::length(x) > 1e-9
              ? glm::normalize(x)
              : glm::normalize(glm::cross(n, std::abs(n.z) < 0.9
                                                 ? glm::dvec3(0, 0, 1)
                                                 : glm::dvec3(1, 0, 0)));
      glm::dmat4 w(1.0);
      w[0] = glm::dvec4(x, 0.0);
      w[1] = glm::dvec4(glm::cross(n, x), 0.0);
      w[2] = glm::dvec4(n, 0.0);
      w[3] = glm::dvec4(f, 1.0);
      p.spacerAt = w * glm::inverse(spacerFrame);
    }
    const glm::dmat4 bore =
        route::ClipBoreFrame(clip, f + n * lift, c.direction, n);
    p.clipAt = bore * glm::inverse(boreF->Matrix());
    out.push_back(p);
  }
  if (ask.dryRun)
    return true;

  // Placed as ONE undo step: every clip and spacer, every stop, every joint
  // or bolt. Each step below takes its own snapshot; they are folded back
  // into this one, and a refusal half way takes the whole step back.
  const uint64_t slot = ActiveSlot(state);
  SnapshotAssembly(state);
  const size_t base = state.assemblyHistory.undo.size();
  const auto fold = [&] {
    while (state.assemblyHistory.undo.size() > base)
      DropAssemblySnapshot(state);
  };
  const auto rollBack = [&](const std::string& w) {
    fold();
    if (UndoAssembly(state)) {
      state.assemblyHistory.redo.pop_back();
      state.assemblyHistory.redoStamps.pop_back();
    }
    RestoreRouteParts(state, *state.assembly, slot);
    (void)SolveActiveAssembly(state);
    out.clear();
    return fail(w + " (nothing was placed)");
  };
  const std::string clipName = PartName(state, ask.search.clip->partId);
  for (size_t i = 0; i < out.size(); i++) {
    Occurrence o;
    o.name = std::format("{} {}", clipName, i + 1);
    o.partId = ask.search.clip->partId;
    SetPlacement(o, out[i].clipAt);
    out[i].clip = state.assembly->AddOccurrence(o);
    if (sites[i].standOffMm > 0.0) {
      Occurrence sp;
      sp.name =
          std::format("{} {}", PartName(state, ask.spacer->partId), i + 1);
      sp.partId = ask.spacer->partId;
      SetPlacement(sp, out[i].spacerAt);
      out[i].spacer = state.assembly->AddOccurrence(sp);
    }
  }
  (void)SolveActiveAssembly(state);
  for (size_t i = 0; i < out.size(); i++) {
    RouteNode n;
    n.kind = RouteNodeKind::Stop;
    n.name = state.assembly->FindById(out[i].clip)->name;
    n.at.occurrenceId = out[i].clip;
    n.at.anchor.frameId = ask.search.clip->frameId;
    std::string w;
    out[i].node = InsertRouteNode(state, r.id, n, std::nullopt, &w);
    fold();
    if (out[i].node == 0)
      return rollBack(std::format("clip {} could not join the run: ", i + 1) +
                      w);
  }
  for (size_t i = 0; i < out.size(); i++) {
    const auto join = [&](const Connector& a,
                          const Connector& b) -> std::string {
      Mate asked;
      asked.joint = MateJoint{JointKind::Clip, std::nullopt};
      asked.type = MateType::Fastened;
      asked.name = "Clip";
      asked.a = a;
      asked.b = b;
      const TouchingPlan plan = PlanJointWhereTouching(state, asked, false);
      if (plan.chosen.empty())
        return plan.why;
      std::string w;
      const std::vector<uint64_t> ids =
          AddJointsWhereTouching(state, asked, plan, &w);
      fold();
      if (ids.empty())
        return w;
      out[i].mates.insert(out[i].mates.end(), ids.begin(), ids.end());
      return {};
    };
    Connector clipC, under;
    clipC.occurrenceId = out[i].clip;
    if (out[i].spacer != 0) {
      under.occurrenceId = out[i].spacer;
      Connector surf;
      surf.occurrenceId = sites[i].onRoot;
      surf.innerPath = sites[i].onInner;
      if (std::string w = join(under, surf); !w.empty())
        return rollBack(
            std::format("clip {}'s spacer on '{}': ", i + 1, sites[i].on) + w);
    } else {
      under.occurrenceId = sites[i].onRoot;
      under.innerPath = sites[i].onInner;
    }
    if (ask.fasten) {
      ThroughPick pick;
      pick.occurrence = out[i].clip;
      const glm::dmat4& m = out[i].clipAt;
      pick.atMm = glm::dvec3(m * glm::dvec4(boltF->Origin(), 1.0));
      pick.direction =
          glm::normalize(glm::dvec3(m * glm::dvec4(boltF->ZAxis(), 0.0)));
      pick.holes = "require"; // a drilled hole is its part's own edit
      FastenerRequest req;
      req.standard = ask.fasten->standard;
      req.size = ask.fasten->size;
      const FastenerFit fit = FitFastenerThrough(state, pick, req);
      fold();
      if (!fit.ok)
        return rollBack(std::format("clip {}'s bolt: ", i + 1) +
                        (fit.why.empty() ? fit.refusal : fit.why));
      out[i].fasteners = fit.placed;
      out[i].mates.insert(out[i].mates.end(), fit.mates.begin(),
                          fit.mates.end());
      continue;
    }
    if (std::string w = join(clipC, under); !w.empty())
      return rollBack(
          std::format("clip {} on '{}': ", i + 1,
                      out[i].spacer ? std::string("its spacer") : sites[i].on) +
          w);
  }
  fold();
  (void)SolveActiveAssembly(state);
  return true;
}

} // namespace ui
