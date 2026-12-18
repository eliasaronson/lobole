// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Clip sites in the app (docs/assemblies/routing.md#clip-sites): the search
// (core/RouteSites.h) over the assembly in front, with its clip read off a
// part, and clip_route, which places a clip at each site -- the clip, its
// stop on the run, and the joint or the bolt that holds it -- as one undo
// step.

#include "ui/RouteClips.h"

#include "cad/CADKernel.h"
#include "core/Angles.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/RouteField.h"
#include "core/RouteHermite.h"
#include "core/RouteMotion.h"
#include "core/RouteSites.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/JointTool.h"
#include "ui/MotionActions.h"
#include "ui/RouteActions.h"
#include "ui/RouteTool.h"

#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Standard_Failure.hxx>
#include <gp_Pnt.hxx>

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>

namespace ui {

namespace {

// The part's own Frame or one its Template instances publish
// (docs/modeling/templates.md#published-frames), by id.
const FrameFeature* FrameOf(Document& part, uint64_t id) {
  return id == 0 ? nullptr
                 : dynamic_cast<const FrameFeature*>(
                       datumframe::FindById(part, id));
}

// " (Template instance 'Barb', which publishes it, is suppressed)" when
// Frame `id` is one an instance would publish and does not; empty else.
std::string Unpublished(const Document& part, uint64_t id) {
  const std::string why = id == 0 ? "" : datumframe::WhyNotPublished(part, id);
  return why.empty() ? why : " (" + why + ")";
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
  // the live part: a clip's shape is the part's own, placed new at each site
  Document* part = PartDocById(state, clip.partId);
  if (part == nullptr)
    return "no part " + std::to_string(clip.partId) + " (list_parts)";
  const std::string name = PartName(state, clip.partId);
  const FrameFeature* bore = FrameOf(*part, clip.frameId);
  if (bore == nullptr)
    return "the clip's `frame` is no Frame of '" + name + "'" +
           Unpublished(*part, clip.frameId) +
           ": name the Frame its bore runs along";
  const FrameFeature* seat = FrameOf(*part, clip.seatId);
  if (seat == nullptr)
    return "the clip needs `seat`" + Unpublished(*part, clip.seatId) +
           ": a Frame of '" + name +
           "' on the face it is fixed by, its Z out of that face toward what "
           "it is fixed to";
  const glm::dvec3 bz = glm::normalize(bore->ZAxis());
  const glm::dvec3 sz = glm::normalize(seat->ZAxis());
  if (std::abs(glm::dot(bz, sz)) >
      std::sin(angles::ToRadians(route::kSquareDeg)))
    return "the clip's seat does not stand square to its bore (its Z is " +
           std::format("{:.1f}", angles::ToDegrees(std::acos(std::clamp(
                                     glm::dot(bz, sz), -1.0, 1.0)))) +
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

// The spacer a clip stands on, off its part. "" or why it is none.
std::string ReadSpacerShape(AppState& state, const ClipPart& spacer,
                            route::SpacerShape& out) {
  // the live part: a spacer's shape is the part's own, placed new at a site
  Document* part = PartDocById(state, spacer.partId);
  if (part == nullptr)
    return "no spacer part " + std::to_string(spacer.partId);
  const std::string name = PartName(state, spacer.partId);
  const FrameFeature* f = FrameOf(*part, spacer.frameId);
  if (f == nullptr)
    return "the spacer's `frame` is no Frame of '" + name +
           "': name the Frame on its face against the surface, its Z toward "
           "the clip";
  const std::optional<CADShape> shape = PartShape(*part);
  if (!shape)
    return "the spacer '" + name + "' has no body";
  out.mesh = collide::Cached(*shape);
  if (!out.mesh || out.mesh->Empty())
    out.mesh = collide::Mesh::Build(*shape);
  if (!out.mesh || out.mesh->Empty())
    return "the spacer '" + name + "' does not mesh";
  out.meshToFoot = glm::inverse(f->Matrix());
  out.heightMm = BoxIn(*out.mesh, out.meshToFoot).hi.z;
  if (!(out.heightMm > 0.0))
    return "the spacer stands nothing out along its frame's Z";
  return {};
}

// The search set up: the route, its run, the bodies, the clip -- copies, so
// that what Prepare leaves to Ready any thread may do. `in` points into it.
struct Search {
  Search() = default;
  Search(const Search&) = delete;
  Search& operator=(const Search&) = delete;
  Route route;
  route::Section section;
  route::Resolution res;
  std::shared_ptr<route::Leaves> onLeaves, keepLeaves;
  route::Reach reach; // the region both are read in
  std::shared_ptr<const route::Field> on, keep;
  std::shared_ptr<route::SitesMotionWork> motion;
  std::string study;
  route::SitesIn in;
};

// What of a search needs no document: the bodies near the run meshed, and
// the route held over the study. "" or why not.
std::string Ready(Search& s, const route::Progress& progress = {}) {
  s.on = s.onLeaves->Take(s.reach);
  if (s.keepLeaves)
    s.keep = s.keepLeaves->Take(s.reach);
  s.in.on = s.on.get();
  s.in.keepClear = s.keep.get();
  if (s.motion && !progress.Stop()) {
    std::string mw;
    s.in.overMotion =
        route::ClipSitesOverMotion(*s.motion, *s.on, &mw, progress);
    if (!s.in.overMotion && !progress.Stop())
      return "route '" + s.route.name + "' over study '" + s.study + "': " + mw;
  }
  return {};
}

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
  const Route* route = a.FindRouteById(ask.route);
  if (route == nullptr)
    return fail("no route " + std::to_string(ask.route) +
                " here (list_routes)");
  s.route = *route;
  const Route& r = s.route;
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
  if (ask.spacer) {
    if (!ask.clip)
      return fail("a `spacer` stands under a clip part: give `clip`");
    route::SpacerShape under;
    if (std::string e = ReadSpacerShape(state, *ask.spacer, under); !e.empty())
      return fail(e);
    s.in.spacer = std::move(under);
  }
  // (a loom's branches are thinner than its section: a bore passing the
  // thinnest may clip that one, each site judged on its own branch)
  double thinnest = s.section.odMm;
  for (const route::Solved::Branch& b : r.solved->branches)
    if (b.diameterMm > 0.0)
      thinnest = std::min(thinnest, b.diameterMm);
  if (clip.boreMm > 0.0 && clip.boreMm + 1e-9 < thinnest)
    return fail("the clip's " + Mm(clip.boreMm) + " bore does not pass the " +
                Mm(thinnest) + " run");
  // the bodies near the run: its samples grown by what a site reaches
  const double stand = ask.maxStandOffMm.value_or(clip.reachMm);
  for (const route::Solved::Branch& b : r.solved->branches)
    s.reach.AddLine(b.samples, 100.0,
                    clip.reachMm + stand + clip.widthMm + s.section.odMm);
  s.onLeaves = std::make_shared<route::Leaves>(
      a, PartResolverFor(state), AssemblyResolverFor(state), ask.on);
  if (!s.onLeaves->Error().empty())
    return fail(s.onLeaves->Error());
  if (clip.mesh) {
    s.keepLeaves = std::make_shared<route::Leaves>(
        a, PartResolverFor(state), AssemblyResolverFor(state),
        ask.keepClear.value_or(std::vector<std::vector<uint64_t>>{}));
    if (!s.keepLeaves->Error().empty())
      return fail(s.keepLeaves->Error());
  }
  s.in.route = &s.route;
  s.in.solved = r.solved.get();
  s.in.nodes = &s.res.nodes;
  s.in.spacingMm = spacing;
  s.in.from = ask.from;
  s.in.to = ask.to;
  s.in.clip = clip;
  s.in.maxStandOffMm = stand;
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
    mi.route = &s.route;
    mi.section = s.section;
    mi.onPaths = ask.on;
    mi.clipBoreMm = clip.boreMm;
    mi.clipStubMm = clip.stubMm;
    s.motion = route::PrepareClipSitesOverMotion(mi);
    s.study = study->name;
  }
  return true;
}

} // namespace

bool FindRouteClipSites(AppState& state, const ClipSiteAsk& ask,
                        route::Sites& out, std::string* why) {
  Search s;
  if (!Prepare(state, ask, s, why))
    return false;
  std::string w = Ready(s);
  if (w.empty()) {
    out = route::FindClipSites(s.in);
    w = out.error;
  }
  if (!w.empty() && why)
    *why = w;
  return w.empty();
}

uint64_t StartClipSiteSearch(AppState& state, const ClipSiteAsk& ask,
                             ClipSitesDone done, std::string* why,
                             uint64_t owner) {
  auto s = std::make_shared<Search>();
  if (!Prepare(state, ask, *s, why))
    return 0;
  const auto copies = std::make_shared<collide::ShapeCopies>();
  s->onLeaves->MeshOnCopies(copies);
  if (s->keepLeaves)
    s->keepLeaves->MeshOnCopies(copies);
  auto out = std::make_shared<ClipSitesOutcome>();
  out->clip = s->in.clip;
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "route_clip_sites";
  bg->label = "Finding clip sites on '" + s->route.name + "'";
  bg->cancellable = true;
  bg->owner = owner;
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([s, out, raw]() {
    ArmOccSignalHandlers();
    try {
      out->error = Ready(*s, {&raw->cancel, {}});
      if (out->error.empty() && !raw->cancel.load()) {
        out->sites = route::FindClipSites(s->in);
        out->error = out->sites.error;
      }
    } catch (const std::exception& e) {
      out->error = e.what();
    } catch (const Standard_Failure& e) {
      out->error = e.GetMessageString();
    }
    raw->error = out->error;
    raw->done.store(true); // last
  });
  bg->finish = [out, done, raw](AppState& st) {
    out->job = raw->id;
    out->cancelled = raw->cancel.load();
    if (done)
      done(st, *out);
    return true;
  };
  return StartBackgroundJob(state, std::move(bg)).id;
}

// A clip_route worked out (RouteClips.h): the search, set up on the main
// thread, and the sites any thread found.
struct ClipPlan {
  ClipRouteAsk ask;
  Search s;
  std::vector<route::SiteCandidate> sites;
  uint64_t slot = 0; // what it was read from
  // ...and when: moved on by a route edit's trial (RestampClipPlan)
  mutable uint64_t stamp = 0;
};

namespace {

std::shared_ptr<ClipPlan> PreparePlan(AppState& state, const ClipRouteAsk& ask,
                                      std::string* why) {
  const auto fail = [&](const std::string& w) {
    if (why)
      *why = w;
    return nullptr;
  };
  if (!ask.search.clip)
    return fail("clip_route places a part: give `clip` {part, frame, seat}");
  if (!state.assembly)
    return fail("the active document is not an assembly");
  auto plan = std::make_shared<ClipPlan>();
  plan->ask = ask;
  ClipSiteAsk& search = plan->ask.search;
  if (!ask.sites.empty() && search.on.empty())
    for (const ClipRouteAsk::Site& site : ask.sites)
      if (std::find(search.on.begin(), search.on.end(), site.on) ==
          search.on.end())
        search.on.push_back(site.on);
  if (!Prepare(state, search, plan->s, why, ask.sites.empty()))
    return nullptr;
  if (ask.fasten) {
    Document* clip = PartDocById(state, search.clip->partId);
    if (FrameOf(*clip, search.clip->boltId) == nullptr)
      return fail("to bolt it, the clip names `bolt`: a Frame of '" +
                  PartName(state, search.clip->partId) +
                  "' where the bolt's head bears, its Z along the bolt");
  }
  plan->slot = ActiveSlot(state);
  plan->stamp = RouteWorldStamp(state, *state.assembly);
  return plan;
}

// The plan's sites: given, each judged again where it is, or the search's.
// Reads no document, so any thread may. "" or why one is refused.
std::string FindSites(ClipPlan& plan, const route::Progress& progress = {}) {
  Search& s = plan.s;
  const ClipRouteAsk& ask = plan.ask;
  if (std::string w = Ready(s, progress); !w.empty() || progress.Stop())
    return w;
  const Route& r = s.route;
  std::vector<route::SiteCandidate>& sites = plan.sites;
  if (ask.sites.empty()) {
    const route::Sites found = route::FindClipSites(s.in);
    if (!found.error.empty())
      return found.error;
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
      return ("route '" + r.name +
              "' has supports with no site, so no "
              "clip was placed: " +
              missing +
              " -- give `sites` for the rest (route_clip_sites lists "
              "them), or another `on`");
    if (sites.empty())
      return ("route '" + r.name + "' needs no clip at a spacing of " +
              Mm(s.in.spacingMm));
  } else {
    for (size_t i = 0; i < ask.sites.size() && !progress.Stop(); i++) {
      const ClipRouteAsk::Site& site = ask.sites[i];
      size_t leaf = SIZE_MAX;
      double bestOffset = std::numeric_limits<double>::infinity();
      route::SiteCandidate best;
      // a body as a refusal names it: its occurrence's path and its index
      const auto label = [](const route::FieldLeaf& l) {
        return std::format("'{}' body {}", l.path, l.body) +
               (l.bodyName.empty() ? "" : " ('" + l.bodyName + "')");
      };
      std::string under; // the bodies `on` has, for a `body` it has not
      bool named = false;
      std::vector<std::string> holding; // the bodies that hold it here
      for (size_t k = 0; k < s.on->Leaves().size(); k++) {
        const route::FieldLeaf& l = s.on->Leaves()[k];
        std::vector<uint64_t> path{l.root};
        path.insert(path.end(), l.inner.begin(), l.inner.end());
        if (path.size() < site.on.size() ||
            !std::equal(site.on.begin(), site.on.end(), path.begin()))
          continue;
        if (site.body) {
          under += (under.empty() ? "" : ", ") + label(l);
          if (path.size() != site.on.size() || l.body != *site.body)
            continue;
          named = true;
        }
        // the body under it nearest the run there that holds it, as the
        // search chose (a nearer body it may not stand on does not refuse
        // the site); the nearest of all when none does, to say why
        bool found = false;
        route::SiteCandidate c = route::SiteAt(s.in, site.atMm, k, &found);
        const bool holds = found && c.rule.empty();
        if (holds)
          holding.push_back(label(l));
        const bool held = leaf != SIZE_MAX && best.rule.empty();
        if (found && (holds != held ? holds : c.offsetMm < bestOffset)) {
          bestOffset = c.offsetMm;
          leaf = k;
          best = std::move(c);
        }
      }
      if (site.body && !named)
        return std::format("sites[{}]: `on` has no body {} it can sit on "
                           "(its bodies: {}): `body` is the index of a body "
                           "of the part `on` places",
                           i, *site.body, under.empty() ? "none" : under);
      // two bodies that both hold a clip here: which one it is fixed to
      // is the caller's to say, not the nearest's
      if (holding.size() > 1) {
        std::string names;
        for (const std::string& h : holding)
          names += (names.empty() ? "" : ", ") + h;
        return std::format("sites[{}]: {} bodies under its `on` hold a clip "
                           "there ({}): name one, `on` its occurrence and "
                           "`body` its index",
                           i, holding.size(), names);
      }
      if (leaf != SIZE_MAX)
        sites.push_back(best);
      if (leaf == SIZE_MAX)
        return (std::format("sites[{}]: no surface of its `on` within the "
                            "clip's reach of the run there",
                            i));
      if (!sites.back().rule.empty())
        return (std::format("sites[{}]: ", i) + sites.back().rejected);
      if (s.in.overMotion) {
        int sample = -1;
        if (const std::string w = s.in.overMotion(sites.back(), &sample);
            !w.empty())
          return (std::format("sites[{}]: ", i) + w);
      }
    }
  }
  for (const route::SiteCandidate& c : sites)
    if (c.standOffMm > 0.0 && !ask.search.spacer)
      return std::format("the site at {:.0f} mm along the run stands {} off "
                         "'{}': name a `spacer` that fills it (or another "
                         "site)",
                         c.sMm, Mm(c.standOffMm), c.on);
  return {};
}

} // namespace

bool PlaceClips(AppState& state, const ClipPlan& plan,
                std::vector<ClipPlaced>& out, std::string* why) {
  out.clear();
  const auto fail = [&](const std::string& w) {
    if (why)
      *why = w;
    return false;
  };
  if (!state.assembly || ActiveSlot(state) != plan.slot ||
      RouteWorldStamp(state, *state.assembly) != plan.stamp)
    return fail("the document changed while the clips' sites were worked out, "
                "so nothing was placed: ask again");
  const ClipRouteAsk& ask = plan.ask;
  const Search& s = plan.s;
  const Route& r = s.route;
  const std::vector<route::SiteCandidate>& sites = plan.sites;
  const route::hermite::Remember remember; // every solve below asks alike
  glm::dmat4 spacerFrame{1.0};
  if (s.in.spacer)
    spacerFrame = FrameOf(*PartDocById(state, ask.search.spacer->partId),
                          ask.search.spacer->frameId)
                      ->Matrix();
  // Where each clip (and spacer) goes, checked before anything is placed.
  Document* clipDoc = PartDocById(state, ask.search.clip->partId);
  const FrameFeature* boreF = FrameOf(*clipDoc, ask.search.clip->frameId);
  const FrameFeature* boltF =
      ask.fasten ? FrameOf(*clipDoc, ask.search.clip->boltId) : nullptr;
  const route::ClipShape& clip = s.in.clip;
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
    // a site that stands off, measured again to the exact surface (the
    // mesh's foot is within its deflection): what a spacer cut to length
    // fills, so a hard line's clip lands on its straight
    if (c.standOffMm > 0.0 && foot)
      p.standOffMm = std::max(0.0, glm::length(c.at - f) - clip.reachMm);
    double lift = clip.reachMm;
    if (c.standOffMm > 0.0) {
      lift += s.in.spacer->heightMm;
      const glm::dmat4 w =
          route::SpacerFootFrame(r, clip, *s.in.spacer, f, c.direction, n);
      p.spacerAt = w * glm::inverse(spacerFrame);
    }
    const glm::dmat4 bore = route::ClipBoreFrame(
        clip, f + n * lift, route::ClipAxis(r, c.direction, n), n);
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
    // A trial (StartRouteEdit) puts the assembly back itself, and must
    // leave every other document as it found it: no part made or solved.
    if (!RouteEditTrialRunning()) {
      RestoreRouteParts(state, *state.assembly, slot);
      (void)SolveActiveAssembly(state);
    }
    out.clear();
    return fail(w + " (nothing was placed)");
  };
  // numbered on from the highest of the part's already there, so that two
  // calls never give two clips one name
  const auto numbered = [&](uint64_t partId) {
    const std::string name = PartName(state, partId);
    uint64_t last = 0;
    for (const Occurrence& o : state.assembly->GetOccurrences()) {
      if (!o.name.starts_with(name + " "))
        continue;
      const char* from = o.name.data() + name.size() + 1;
      const char* end = o.name.data() + o.name.size();
      uint64_t k = 0;
      if (const auto [p, ec] = std::from_chars(from, end, k);
          ec == std::errc() && p == end)
        last = std::max(last, k);
    }
    return std::format("{} {}", name, last + 1);
  };
  for (size_t i = 0; i < out.size(); i++) {
    Occurrence o;
    o.name = numbered(ask.search.clip->partId);
    o.partId = ask.search.clip->partId;
    SetPlacement(o, out[i].clipAt);
    out[i].clip = state.assembly->AddOccurrence(o);
    if (sites[i].standOffMm > 0.0) {
      Occurrence sp;
      sp.name = numbered(ask.search.spacer->partId);
      sp.partId = ask.search.spacer->partId;
      SetPlacement(sp, out[i].spacerAt);
      out[i].spacer = state.assembly->AddOccurrence(sp);
    }
  }
  {
    // the routes are solved once, with the clips' stops in the run (the
    // first InsertRouteNode below): solved here too, every one near a clip
    // was built against a run about to change
    const RouteSyncHeld held;
    (void)SolveActiveAssembly(state);
  }
  {
    std::vector<RouteNode> stops;
    for (const ClipPlaced& c : out) {
      RouteNode& n = stops.emplace_back();
      n.kind = RouteNodeKind::Stop;
      n.name = state.assembly->FindById(c.clip)->name;
      n.at.occurrenceId = c.clip;
      n.at.anchor.frameId = ask.search.clip->frameId;
    }
    std::string w;
    const std::vector<uint64_t> ids =
        InsertRouteNodes(state, r.id, stops, std::nullopt, &w);
    fold();
    if (ids.size() != stops.size()) {
      // which of them: one at a time, as far as they go
      for (size_t i = 0; stops.size() > 1 && i < stops.size(); i++) {
        std::string one;
        const uint64_t id =
            InsertRouteNode(state, r.id, stops[i], std::nullopt, &one);
        fold();
        if (id == 0)
          return rollBack(
              std::format("clip {} could not join the run: ", i + 1) + one);
      }
      return rollBack("the clips could not join the run: " + w);
    }
    for (size_t i = 0; i < out.size(); i++)
      out[i].node = ids[i];
  }
  // A trial (StartRouteEdit) stops here: the joints hold each clip where
  // it was placed, and the run with its stops is what it asks to solve.
  if (RouteEditTrialRunning())
    return true;
  for (size_t i = 0; i < out.size(); i++) {
    // `down`: the way a's seat faces, into b
    const auto join = [&](const Connector& a, const glm::dvec3& down,
                          const Connector& b) -> std::string {
      Mate asked;
      asked.joint = MateJoint{JointKind::Clip, std::nullopt};
      asked.type = MateType::Fastened;
      asked.name = "Clip";
      asked.a = a;
      asked.b = b;
      TouchingPlan plan = PlanJointWhereTouching(state, asked, false);
      if (plan.chosen.empty()) {
        // A seat that leans with a hard line runs into a round or leaning
        // surface along its edge, and crosses it rather than lying on it:
        // held by the face that is the seat and the one it faces most.
        const attach::Touching::Crossing* on = nullptr;
        for (const attach::Touching::Crossing& c : plan.crossings)
          if (glm::dot(c.normalA, down) > 0.99 &&
              glm::dot(c.normalA, c.normalB) < 0.0 &&
              (on == nullptr || glm::dot(c.normalA, c.normalB) <
                                    glm::dot(on->normalA, on->normalB)))
            on = &c;
        if (on == nullptr)
          return plan.why;
        plan.chosen = {on->pair};
      }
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
      const glm::dvec3 foot(-(out[i].spacerAt * spacerFrame[2]));
      if (std::string w = join(under, foot, surf); !w.empty())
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
    const glm::dvec3 seat(out[i].clipAt * boreF->Matrix() *
                          glm::dvec4(clip.seatDir, 0.0));
    if (std::string w = join(clipC, seat, under); !w.empty())
      return rollBack(
          std::format("clip {} on '{}': ", i + 1,
                      out[i].spacer ? std::string("its spacer") : sites[i].on) +
          w);
  }
  fold();
  (void)SolveActiveAssembly(state);
  return true;
}

bool ClipPlanIsDry(const ClipPlan& plan) { return plan.ask.dryRun; }

void RestampClipPlan(const ClipPlan& plan, uint64_t stamp) {
  plan.stamp = stamp;
}

bool ClipRoute(AppState& state, const ClipRouteAsk& ask,
               std::vector<ClipPlaced>& out, std::string* why) {
  out.clear();
  const std::shared_ptr<ClipPlan> plan = PreparePlan(state, ask, why);
  if (!plan)
    return false;
  if (const std::string w = FindSites(*plan); !w.empty()) {
    if (why)
      *why = w;
    return false;
  }
  return PlaceClips(state, *plan, out, why);
}

uint64_t StartClipPlan(AppState& state, const ClipRouteAsk& ask,
                       ClipPlanDone done, std::string* why, uint64_t owner) {
  auto out = std::make_shared<ClipPlanOutcome>();
  const std::shared_ptr<ClipPlan> plan = PreparePlan(state, ask, why);
  if (!plan)
    return 0;
  out->plan = plan;
  const auto copies = std::make_shared<collide::ShapeCopies>();
  plan->s.onLeaves->MeshOnCopies(copies);
  if (plan->s.keepLeaves)
    plan->s.keepLeaves->MeshOnCopies(copies);
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "clip_route";
  bg->label = "Clipping '" + plan->s.route.name + "'";
  bg->cancellable = true;
  bg->owner = owner;
  BackgroundJob* raw = bg.get();
  bg->thread = std::thread([plan, out, raw]() {
    ArmOccSignalHandlers();
    try {
      out->error = FindSites(*plan, {&raw->cancel, {}});
    } catch (const std::exception& e) {
      out->error = e.what();
    } catch (const Standard_Failure& e) {
      out->error = e.GetMessageString();
    }
    raw->error = out->error;
    raw->done.store(true); // last
  });
  bg->finish = [out, done, raw](AppState& st) {
    out->job = raw->id;
    out->cancelled = raw->cancel.load();
    if (done)
      done(st, *out);
    return true;
  };
  return StartBackgroundJob(state, std::move(bg)).id;
}

// The GUI's Find clip sites (docs/assemblies/routing.md#in-the-gui).

std::vector<ClipChoice> ClipPartsFor(AppState& state, const Route& r) {
  std::vector<ClipChoice> out;
  if (!r.solved)
    return out;
  const double od = r.solved->section.odMm;
  const double square = std::sin(angles::ToRadians(route::kSquareDeg));
  for (const PartSlot& slot : state.parts) {
    if (slot.kind != DocKind::Part || IsRoutePart(state, slot.id))
      continue;
    Document* part = PartDocById(state, slot.id);
    if (part == nullptr)
      continue;
    // Its own Frames and those its Template instances publish: a clip
    // drawn as a template offers its bore and seat as a hand-made one does.
    std::vector<const FrameFeature*> frames;
    for (const Feature* f : datumframe::Frames(*part))
      if (const auto* fr = dynamic_cast<const FrameFeature*>(f);
          fr != nullptr && fr->GetError().empty())
        frames.push_back(fr);
    for (const FrameFeature* bore : frames) {
      if (!bore->route || bore->route->boreMm.value + 1e-9 < od)
        continue;
      const glm::dvec3 bz = glm::normalize(bore->ZAxis());
      for (const FrameFeature* seat : frames) {
        if (seat == bore)
          continue;
        const glm::dvec3 sz = glm::normalize(seat->ZAxis());
        if (std::abs(glm::dot(bz, sz)) > square ||
            !(glm::dot(seat->Origin() - bore->Origin(), sz) > 0.0))
          continue;
        ClipChoice c;
        c.part = slot.id;
        c.frame = bore->GetId();
        c.seat = seat->GetId();
        c.name =
            slot.name + ": " + datumframe::DisplayName(*part, bore->GetId());
        c.boreMm = bore->route->boreMm.value;
        out.push_back(c);
        break;
      }
    }
  }
  std::stable_sort(out.begin(), out.end(),
                   [](const ClipChoice& a, const ClipChoice& b) {
                     return a.boreMm < b.boreMm;
                   });
  return out;
}

namespace {

// What a search found, into the session as the panel and the run show it.
void ShowClipSites(RouteSession::ClipSites& cs, const route::Sites& found);

} // namespace

bool FindClipSitesInPanel(AppState& state, uint64_t id, const ClipChoice& clip,
                          std::string* why) {
  RouteSession& s = RouteSessionOf(state);
  s.clipSites = RouteSession::ClipSites{};
  if (!state.assembly)
    return false;
  ClipSiteAsk ask;
  ask.route = id;
  ask.clip = ClipPart{clip.part, clip.frame, clip.seat, 0};
  // Anything placed but the route parts and the clips already there.
  for (const Occurrence& o : state.assembly->GetOccurrences())
    if (o.refKind != OccurrenceRef::Part ||
        (o.partId != clip.part && !IsRoutePart(state, o.partId)))
      ask.on.push_back({o.id});
  RouteSession::ClipSites cs;
  cs.route = id;
  cs.stamp = RouteWorldStamp(state, *state.assembly);
  cs.clipPart = clip.part;
  cs.clipFrame = clip.frame;
  cs.clipSeat = clip.seat;
  cs.on = ask.on;
  cs.boreMm = clip.boreMm;
  if (s.clipSearch != 0) // the newest asked wins
    CancelBackgroundJobById(state, s.clipSearch, "another search was asked");
  s.clipSearch = 0;
  const uint64_t job = StartClipSiteSearch(
      state, ask,
      [cs](AppState& st, const ClipSitesOutcome& o) mutable {
        RouteSession& now = RouteSessionOf(st);
        if (now.clipSearch != o.job)
          return; // another was asked, or the tab was left
        now.clipSearch = 0;
        if (o.cancelled)
          now.panelMessage = "No clip sites: the search was cancelled";
        else if (!o.error.empty())
          now.panelMessage = "No clip sites: " + o.error;
        else if (!st.assembly || RouteWorldStamp(st, *st.assembly) != cs.stamp)
          now.panelMessage = "No clip sites: the assembly or a part changed "
                             "while they were looked for; find them again";
        else {
          ShowClipSites(cs, o.sites);
          now.clipSites = std::move(cs);
        }
      },
      why);
  s.clipSearch = job;
  s.clipSearchRoute = id;
  return job != 0;
}

namespace {

void ShowClipSites(RouteSession::ClipSites& cs, const route::Sites& found) {
  cs.supports = found.supports.size();
  cs.widthMm = found.stepMm * 2.0;
  for (size_t i = 0; i < found.supports.size(); i++) {
    const route::SiteWindow& w = found.supports[i];
    if (w.candidates.empty())
      cs.unsupported++;
    // Shown: the chosen one, then the best of the rest at least a clip's
    // width from each shown -- every candidate, half a width apart, would
    // be a solid tube of rings.
    std::vector<size_t> shown;
    if (w.chosen >= 0)
      shown.push_back(static_cast<size_t>(w.chosen));
    for (size_t k = 0; k < w.candidates.size(); k++) {
      if (static_cast<int>(k) == w.chosen)
        continue;
      bool apart = true;
      for (const size_t j : shown)
        apart = apart && std::abs(w.candidates[j].sMm - w.candidates[k].sMm) >=
                             cs.widthMm;
      if (apart)
        shown.push_back(k);
    }
    for (const size_t k : shown) {
      const route::SiteCandidate& c = w.candidates[k];
      RouteSession::ClipSites::Site site;
      site.at = c.at;
      site.foot = c.foot;
      site.direction = c.direction;
      site.on = {c.onRoot};
      site.on.insert(site.on.end(), c.onInner.begin(), c.onInner.end());
      site.onName = c.on;
      site.body = c.onBody;
      site.standOffMm = c.standOffMm;
      site.support = i;
      site.chosen = static_cast<int>(k) == w.chosen;
      cs.sites.push_back(std::move(site));
    }
  }
  int chosen = 0;
  for (const auto& site : cs.sites)
    chosen += site.chosen ? 1 : 0;
  cs.summary =
      std::format("{} support{} wanted, {} site{} shown, {} chosen",
                  cs.supports, cs.supports == 1 ? "" : "s", cs.sites.size(),
                  cs.sites.size() == 1 ? "" : "s", chosen);
  if (cs.unsupported > 0)
    cs.summary += std::format("; {} with no surface in reach", cs.unsupported);
}

} // namespace

bool PlaceChosenClips(AppState& state, std::string* why) {
  RouteSession& s = RouteSessionOf(state);
  RouteSession::ClipSites& cs = s.clipSites;
  const auto fail = [&](const std::string& w) {
    if (why)
      *why = w;
    return false;
  };
  if (cs.route == 0 || !state.assembly)
    return fail("no clip sites found: Find clip sites first");
  if (RouteWorldStamp(state, *state.assembly) != cs.stamp)
    return fail("the assembly or a part changed since the sites were found: "
                "find them again");
  ClipRouteAsk ask;
  ask.search.route = cs.route;
  ask.search.clip = ClipPart{cs.clipPart, cs.clipFrame, cs.clipSeat, 0};
  ask.search.on = cs.on;
  for (const auto& site : cs.sites)
    if (site.chosen)
      ask.sites.push_back({site.at, site.on, site.body});
  if (ask.sites.empty())
    return fail("no site chosen: click a ghost clip to choose it");
  const uint64_t job = StartClipPlan(
      state, ask,
      [](AppState& st, const ClipPlanOutcome& o) {
        RouteSession& now = RouteSessionOf(st);
        if (now.clipSearch != o.job)
          return; // another was asked, or the tab was left
        now.clipSearch = 0;
        if (o.cancelled || !o.error.empty()) {
          now.panelMessage = "The clips were not placed: " +
                             (o.cancelled ? std::string("cancelled") : o.error);
          return;
        }
        // placed with the run's new stops solved off the frame
        // (docs/assemblies/routing.md#route-edits-off-the-frame)
        const std::shared_ptr<const ClipPlan> plan = o.plan;
        EditRoutesOffFrame(
            st, "Solving the run with its clips",
            [plan](AppState& at, const RouteEditOutcome* landing) {
              if (landing != nullptr)
                RestampClipPlan(*plan, landing->stamp);
              std::vector<ClipPlaced> placed;
              std::string w;
              (void)PlaceClips(at, *plan, placed, &w);
              return w;
            },
            [](AppState& at, const std::string& w) {
              RouteSession& then = RouteSessionOf(at);
              if (w.empty())
                then.clipSites = RouteSession::ClipSites{};
              else
                then.panelMessage = "The clips were not placed: " + w;
            });
      },
      why);
  if (job == 0)
    return false;
  s.clipSearch = job;
  s.clipSearchRoute = cs.route;
  return true;
}

} // namespace ui
