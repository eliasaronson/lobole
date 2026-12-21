// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RouteTool.h"

#include "cad/FaceSelector.h"
#include "core/AssemblySolve.h"
#include "core/DatumFrame.h"
#include "core/InputHash.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/features/FrameFeature.h"
#include "render/Camera.h"
#include "render/SketchRenderer.h" // PrimVertex
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/PreviewFeature.h" // BeginToolWindowFrame
#include "ui/RayMath.h"        // PerpTo
#include "ui/RouteActions.h"
#include "ui/RouteLive.h"
#include "ui/SelectionPipeline.h" // SelectedOccurrenceId
#include "ui/SketchInteraction.h" // WorldToScreen
#include "ui/SketchOverlay.h"     // AppendPrimLine, AppendPrimDot
#include "ui/SpringActions.h"
#include "ui/ViewportHandle.h"
#include "ui/ViewportHandleDraw.h" // AppendHandleRing

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>

namespace ui {

namespace {

// A handle's sub-id: a port (its index into the listed ports) or a via
// (its route and node).
constexpr uint64_t kPortTag = 1ull << 52;
constexpr uint64_t kViaTag = 2ull << 52;
constexpr uint64_t kTagMask = 0xFull << 52;
uint64_t PortHandleId(size_t i) {
  return HandleId(HandleOwner::Route, kPortTag | i);
}
uint64_t ViaHandleId(uint64_t route, uint64_t node) {
  return HandleId(HandleOwner::Route,
                  kViaTag | ((route & 0xFFFFFFFFull) << 16) | (node & 0xFFFF));
}

const glm::vec3 kPortColour(0.98f, 0.62f, 0.18f);     // a port with a bore
const glm::vec3 kBarePortColour(0.55f, 0.55f, 0.58f); // a frame without one
const glm::vec3 kViaColour(0.35f, 0.85f, 0.95f);
const glm::vec3 kClipColour(0.55f, 0.95f, 0.45f);
const glm::vec4 kPreviewColour(0.98f, 0.62f, 0.18f, 1.0f);
const glm::vec4 kLiveColour(0.35f, 0.85f, 0.95f, 1.0f);
const glm::vec4 kSelectedColour(1.0f, 0.86f, 0.30f, 0.9f);
const glm::vec4 kErrorColour(0.95f, 0.35f, 0.30f, 1.0f);

Ray MouseRay(const AppState& state) {
  const ImGuiIO& io = ImGui::GetIO();
  return state.faceSelector->ScreenToWorldRay(
      io.MousePos.x - state.viewportPos.x, io.MousePos.y - state.viewportPos.y,
      static_cast<int>(state.viewportSize.x),
      static_cast<int>(state.viewportSize.y), *state.camera);
}

// The sizes of a port's glyph in PIXELS, from the font the interface is set
// in (so they follow its scale): a glyph is as big on a car as on a clip,
// and as big far from the camera's pivot as at it.
struct GlyphPx {
  float dot;    // the radius of a bored port's dot
  float ring;   // the radius of the ring on a port a drag may land on
  float arrow;  // the length of the arrow of a port being aimed at
  float grab;   // how near the cursor grabs that arrow
  float reveal; // how near the cursor a port turns into its arrow
};
GlyphPx Glyph() {
  const float em = ImGui::GetFontSize();
  // `reveal` is past `arrow + grab`: a port that can be grabbed is already
  // drawn as the arrow that is grabbed.
  return {0.28f * em, 0.7f * em, 2.4f * em, 0.5f * em, 4.5f * em};
}

// How much of the model one pixel covers at `p`; nullopt behind the camera.
std::optional<float> WorldPerPixel(const AppState& state, const glm::dvec3& p) {
  if (!state.camera || state.viewportSize.y <= 0.0f)
    return std::nullopt;
  const glm::mat4& proj = state.camera->GetProjectionMatrix();
  const glm::vec4 clip =
      proj * state.camera->GetViewMatrix() * glm::vec4(glm::vec3(p), 1.0f);
  if (clip.w <= 1e-6f)
    return std::nullopt;
  return 2.0f * clip.w / (std::abs(proj[1][1]) * state.viewportSize.y);
}

// What the port list was made for: the assembly's version and every
// document's, so an edit to a part that moves a frame lists them again.
uint64_t PortsKey(AppState& state) {
  inputhash::Hasher h;
  h.U64(state.assembly ? state.assembly->Version() : 0);
  for (size_t i = 0; i < state.parts.size(); i++) {
    h.U64(state.parts[i].id);
    if (const Document* d = state.parts[i].doc.get())
      h.U64(d->Version());
    if (const AssemblyDocument* a = state.parts[i].assembly.get())
      h.U64(a->Version());
  }
  return h.Digest();
}

const std::vector<RoutePort>& Ports(AppState& state) {
  RouteSession& s = RouteSessionOf(state);
  const uint64_t key = PortsKey(state);
  if (key != s.portsKey) {
    s.ports = ActiveRoutePorts(state);
    s.unoffered = UnofferedPortNotes(state);
    s.portsKey = key;
  }
  return s.ports;
}

bool SamePort(const RoutePort& a, const RoutePort& b) {
  return a.at.occurrenceId == b.at.occurrenceId &&
         a.at.innerPath == b.at.innerPath &&
         a.at.anchor.frameId == b.at.anchor.frameId;
}

// Port `i` as the arrow it is when aimed at: what is published, drawn and
// hit. nullopt behind the camera.
std::optional<ViewportHandle> PortArrow(const AppState& state,
                                        const RoutePort& p, size_t i) {
  const auto perPx = WorldPerPixel(state, p.origin);
  if (!perPx)
    return std::nullopt;
  const GlyphPx px = Glyph();
  ViewportHandle h;
  h.id = PortHandleId(i);
  h.kind = HandleKind::Linear;
  h.origin = glm::vec3(p.origin);
  h.dir = glm::vec3(p.z);
  h.length = px.arrow * *perPx;
  h.grab = px.grab * *perPx;
  h.color = p.boreMm ? kPortColour : kBarePortColour;
  return h;
}

// The port under `ray`, or -1: each as its arrow. A port near enough to be
// hit is near enough to be drawn as one (Glyph).
int PortUnder(AppState& state, const Ray& ray) {
  const std::vector<RoutePort>& ports = Ports(state);
  std::vector<ViewportHandle> hs;
  std::vector<int> which;
  hs.reserve(ports.size());
  which.reserve(ports.size());
  for (size_t i = 0; i < ports.size(); i++)
    if (const auto h = PortArrow(state, ports[i], i)) {
      hs.push_back(*h);
      which.push_back(static_cast<int>(i));
    }
  const int hit = HitTestHandles(hs, ray, 0.0f);
  return hit < 0 ? -1 : which[static_cast<size_t>(hit)];
}

// The outside diameter of the run a drag out of `from` would be made as:
// its kind's type for that bore. nullopt when the port has no bore or no
// type passes it.
std::optional<double> RunOdFrom(const AppState& state, const RouteSession& s,
                                const RoutePort& from) {
  if (!from.boreMm)
    return std::nullopt;
  const auto last = s.lastType.find(s.kind);
  const auto type = RouteTypeForBore(
      state.projectRouteTypes, s.kind, *from.boreMm,
      last == s.lastType.end() ? std::string() : last->second, nullptr);
  if (!type)
    return std::nullopt;
  const route::RouteType* t = route::FindType(state.projectRouteTypes, *type);
  return t ? std::optional<double>(t->odMm) : std::nullopt;
}

// Whether the run being dragged out would fit port `p`: its bore passes the
// run's diameter (`runOd`, of a drag from a bored port), or -- dragged from
// a frame without a bore, when `p` sizes the run -- a type passes its bore.
bool DragFits(const AppState& state, const RouteSession& s,
              const std::optional<double>& runOd, const RoutePort& p) {
  if (!p.boreMm)
    return false;
  if (s.drag.from.boreMm)
    return runOd && *runOd <= *p.boreMm + 1e-9;
  return RunOdFrom(state, s, p).has_value();
}

// A ring of `radius` facing the camera, thinner than a handle's: a mark on
// a port, not something to grab.
void AppendThinRing(const glm::vec3& centre, const glm::vec3& normal,
                    float radius, const glm::vec4& colour,
                    std::vector<PrimVertex>& out) {
  const glm::vec3 b1 = PerpTo(normal), b2 = glm::cross(normal, b1);
  constexpr int kSegments = 20;
  glm::vec3 prev = centre + b1 * radius;
  for (int k = 1; k <= kSegments; k++) {
    const float a = static_cast<float>(k) / kSegments * 6.2831853f;
    const glm::vec3 q = centre + (std::cos(a) * b1 + std::sin(a) * b2) * radius;
    AppendPrimLine(prev, q, 1.0f, colour, out);
    prev = q;
  }
}

// A body under `ray` that a via point can be put on: its occurrence (and
// path into it), the point in that part's coordinates and in the world.
// Route parts are left out: a run is placed by what it passes, not by
// another run.
struct BodyHit {
  Connector at;
  glm::dvec3 local{0.0}, world{0.0};
};
std::optional<BodyHit> BodyUnder(AppState& state, const Ray& ray) {
  if (!state.faceSelector || !state.assembly)
    return std::nullopt;
  const RayHit hit = state.faceSelector->PickFace(ray);
  if (!hit.hit)
    return std::nullopt;
  const DocumentRenderMesh* rm = nullptr;
  for (const DocumentRenderMesh& m : state.gpu.documentMeshes)
    if (m.meshId == hit.meshId)
      rm = &m;
  if (rm == nullptr || rm->occurrenceId == 0)
    return std::nullopt;
  const Occurrence* occ = state.assembly->FindById(rm->occurrenceId);
  if (occ == nullptr || IsRoutePart(state, occ->partId) ||
      IsSpringPart(state, occ->partId))
    return std::nullopt;
  std::string path = std::to_string(occ->id);
  for (const uint64_t id : rm->innerPath)
    path += "/" + std::to_string(id);
  const auto ph =
      assembly::ResolvePath(*state.assembly, path, PartResolverFor(state),
                            AssemblyResolverFor(state));
  if (!ph)
    return std::nullopt;
  BodyHit out;
  out.at.occurrenceId = occ->id;
  out.at.innerPath = rm->innerPath;
  out.world = glm::dvec3(hit.point);
  glm::dvec3 p = glm::dvec3(glm::inverse(ph->world) * glm::dvec4(out.world, 1));
  // A mirrored leaf's coordinates are reflected about its XZ plane, as
  // route::Resolve reads them.
  if (ph->mirrored)
    p.y = -p.y;
  out.local = p;
  return out;
}

// Where the cursor is on the plane facing the camera through `through`.
std::optional<glm::dvec3> OnViewPlane(const AppState& state, const Ray& ray,
                                      const glm::dvec3& through) {
  const glm::dvec3 n = glm::dvec3(state.camera->GetForward());
  const glm::dvec3 o(ray.origin), d(ray.direction);
  const double along = glm::dot(d, n);
  if (std::abs(along) < 1e-9)
    return std::nullopt;
  const double t = glm::dot(through - o, n) / along;
  if (t <= 0.0)
    return std::nullopt;
  return o + d * t;
}

std::string KindLabel(RouteKind k) {
  switch (k) {
  case RouteKind::Hose:
    return "hose";
  case RouteKind::Cable:
    return "cable";
  case RouteKind::Rigid:
    return "hard line";
  }
  return "run";
}

// A cubic Hermite from `a` leaving along `ta` to `b` arriving along `tb`,
// sampled: the preview's shape, the run's own family.
void AppendHermite(const glm::dvec3& a, const glm::dvec3& ta,
                   const glm::dvec3& b, const glm::dvec3& tb,
                   std::vector<glm::dvec3>& out) {
  const double L = glm::length(b - a);
  const glm::dvec3 m0 = ta * L, m1 = tb * L;
  constexpr int kN = 24;
  for (int i = out.empty() ? 0 : 1; i <= kN; i++) {
    const double t = static_cast<double>(i) / kN, t2 = t * t, t3 = t2 * t;
    out.push_back((2 * t3 - 3 * t2 + 1) * a + (t3 - 2 * t2 + t) * m0 +
                  (-2 * t3 + 3 * t2) * b + (t3 - t2) * m1);
  }
}

void AppendPolyline(const std::vector<glm::dvec3>& pts, float halfPx,
                    const glm::vec4& colour, std::vector<PrimVertex>& out) {
  for (size_t i = 1; i < pts.size(); i++)
    AppendPrimLine(glm::vec3(pts[i - 1]), glm::vec3(pts[i]), halfPx, colour,
                   out);
}

std::vector<std::vector<glm::dvec3>> Lines(const route::Solved& s) {
  std::vector<std::vector<glm::dvec3>> out;
  for (const route::Solved::Branch& b : s.branches)
    if (b.samples.size() >= 2)
      out.push_back(b.samples);
  if (out.empty() && s.samples.size() >= 2)
    out.push_back(s.samples);
  return out;
}

void Refuse(RouteSession& s, std::string why) {
  s.message = std::move(why);
  s.refused = true;
}

void EndPortDrag(RouteSession& s) { s.drag = RouteSession::PortDrag{}; }

// The port drag landed on a port, a body or nothing.
void LandPortDrag(AppState& state, const Ray& ray) {
  RouteSession& s = RouteSessionOf(state);
  RouteSession::PortDrag& d = s.drag;
  d.held = false;
  const std::vector<RoutePort>& ports = Ports(state);
  const int at = PortUnder(state, ray);
  if (s.spring) {
    // A spring: from the port the drag began at to a port, or to a point
    // on a part (docs/assemblies/README.md#springs-in-the-gui).
    SpringEnd a, b;
    a.at = d.from.at;
    std::string onto;
    if (at >= 0) {
      const RoutePort& to = ports[static_cast<size_t>(at)];
      if (SamePort(to, d.from)) {
        if (!d.moved)
          return; // a click on the port: the spring follows the cursor
        Refuse(s, "A spring cannot end on the Frame it starts from: release "
                  "on another Frame, or on a part.");
        return;
      }
      b.at = to.at;
      onto = to.label;
    } else if (const auto body = BodyUnder(state, ray)) {
      b.at = body->at;
      b.pointMm = body->local;
      const Occurrence* o = state.assembly->FindById(body->at.occurrenceId);
      onto = "a point on '" + (o ? o->name : std::string("the part")) + "'";
    } else {
      EndPortDrag(s);
      Refuse(s, "Released over nothing: no spring made. Release on another "
                "Frame, or on a part for a point end.");
      return;
    }
    const std::string from = d.from.label;
    EndPortDrag(s);
    std::string why;
    if (const uint64_t id = MakeSpringBetween(state, a, b, &why)) {
      const Spring* sp = state.assembly->FindSpringById(id);
      s.message = std::format(
          "Made '{}' from {} to {}: free at {:.1f} mm, {:.3g} N/mm. Edit it "
          "in the Model panel's Springs.",
          sp ? sp->name : std::string("the spring"), from, onto,
          sp ? sp->freeLengthMm : 0.0, sp ? sp->rateNPerMm.value_or(0.0) : 0.0);
      s.refused = false;
    } else {
      Refuse(s, "No spring made: " + why);
    }
    return;
  }
  if (at >= 0) {
    const RoutePort& to = ports[static_cast<size_t>(at)];
    if (SamePort(to, d.from)) {
      if (d.vias.empty() && !d.moved)
        return; // a click on the port: the run follows the cursor from it
      Refuse(s, "A run cannot end on the port it starts from: release on "
                "another port.");
      return;
    }
    const RoutePort from = d.from;
    const std::vector<RouteNode> vias = d.vias;
    EndPortDrag(s);
    MakeRouteBetween(
        state, from, vias, to,
        [from, to](AppState& st, uint64_t id, const std::string& why) {
          RouteSession& now = RouteSessionOf(st);
          if (id == 0) {
            Refuse(now, "No run made: " + why);
            return;
          }
          const Route* r = st.assembly->FindRouteById(id);
          now.message = std::format("Made '{}': a {} from {} to {}.",
                                    r ? r->name : std::string("the route"),
                                    KindLabel(now.kind), from.label, to.label);
          now.refused = false;
          now.selectedRoute = id;
        });
    return;
  }
  if (const auto body = BodyUnder(state, ray)) {
    RouteNode via;
    via.kind = RouteNodeKind::Via;
    via.at = body->at;
    via.pointMm = body->local;
    d.vias.push_back(via);
    d.viaWorld.push_back(body->world);
    s.message = std::format("A via point on '{}'. Release on a port to "
                            "finish, or on a part for another; Esc cancels.",
                            [&] {
                              const Occurrence* o = state.assembly->FindById(
                                  body->at.occurrenceId);
                              return o ? o->name : std::string("the part");
                            }());
    s.refused = false;
    return;
  }
  EndPortDrag(s);
  Refuse(s, "Released over nothing: no run made. Release on a port to make "
            "the run, or on a part to pass a via point there.");
}

// The working copy of a route with its via moved to `world`.
bool MoveVia(AppState& state, RouteSession::ViaDrag& v,
             const glm::dvec3& world) {
  for (RouteNode& n : v.working.nodes) {
    if (n.id != v.node)
      continue;
    std::string path = std::to_string(n.at.occurrenceId);
    for (const uint64_t id : n.at.innerPath)
      path += "/" + std::to_string(id);
    const auto ph =
        assembly::ResolvePath(*state.assembly, path, PartResolverFor(state),
                              AssemblyResolverFor(state));
    if (!ph)
      return false;
    glm::dvec3 p = glm::dvec3(glm::inverse(ph->world) * glm::dvec4(world, 1));
    if (ph->mirrored)
      p.y = -p.y;
    n.pointMm = p;
    v.world = world;
    return true;
  }
  return false;
}

// Where via `node` of `r` stands, from its last solve (where the run passed,
// for a soft one: `at` is that; its own point is what the handle moves).
std::optional<glm::dvec3> ViaPoint(AppState& state, const Route& r,
                                   const RouteNode& n) {
  std::string path = std::to_string(n.at.occurrenceId);
  for (const uint64_t id : n.at.innerPath)
    path += "/" + std::to_string(id);
  const auto ph =
      assembly::ResolvePath(*state.assembly, path, PartResolverFor(state),
                            AssemblyResolverFor(state));
  if (!ph)
    return std::nullopt;
  glm::dvec3 p = n.pointMm;
  if (ph->mirrored)
    p.y = -p.y;
  (void)r;
  return glm::dvec3(ph->world * glm::dvec4(p, 1.0));
}

// A route's vias are handles while it is the one the panel shows: on a car
// with forty routes, every via of every run at once is a field of rings.
bool ShowsVias(const RouteSession& s, const Route& r) {
  return s.selectedRoute == r.id || (s.via.active && s.via.route == r.id);
}

// Whether `p` is within `radiusPx` of the cursor on screen: a port being
// aimed at.
bool NearCursor(AppState& state, const glm::dvec3& p, float radiusPx) {
  const ImVec2 m = ImGui::GetIO().MousePos;
  const glm::vec2 at = WorldToScreen(state, glm::vec3(p));
  const float dx = at.x - m.x, dy = at.y - m.y;
  return dx * dx + dy * dy < radiusPx * radiusPx;
}

RouteSession::LiveOwner LiveOwnerNow(const AppState& state) {
  RouteSession::LiveOwner o;
  o.project = state.projectGeneration;
  if (state.activePart >= 0 &&
      static_cast<size_t>(state.activePart) < state.parts.size())
    o.slot = state.parts[static_cast<size_t>(state.activePart)].id;
  const AssemblyHistory& h = state.assemblyHistory;
  o.undo = h.undoStamps.empty() ? 0 : h.undoStamps.back();
  o.redo = h.redoStamps.empty() ? 0 : h.redoStamps.back();
  return o;
}

} // namespace

std::vector<RoutePort> ActiveRoutePorts(AppState& state) {
  std::vector<RoutePort> out;
  if (!state.assembly)
    return out;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (inst.part == nullptr || !inst.visible || inst.part->AssemblyOutput())
      continue;
    const Occurrence* root = state.assembly->FindById(inst.rootOccurrenceId);
    if (root == nullptr || state.assembly->OccurrenceSuppressed(root->id))
      continue;
    // Its own Frames and those its Template instances publish
    // (docs/modeling/templates.md#published-frames): a barb's seat is a
    // port as a Frame added by hand is.
    for (const Feature* f : datumframe::Frames(*inst.part)) {
      const auto* fr = dynamic_cast<const FrameFeature*>(f);
      if (fr == nullptr || !fr->GetError().empty() || fr->IsSuppressed())
        continue;
      RoutePort p;
      p.at.occurrenceId = inst.rootOccurrenceId;
      p.at.innerPath = inst.innerIds;
      p.at.anchor.frameId = fr->GetId();
      // The pose the route solve reads (route::Resolve): the top-level
      // placement times the frame within it.
      const auto local = assembly::ConnectorLocalFrame(
          p.at, *state.assembly, parts, nullptr, assemblies);
      if (!local)
        continue;
      const glm::dmat4 world = root->Rigid() * *local;
      p.origin = glm::dvec3(world[3]);
      p.z = glm::normalize(glm::dvec3(world[2]));
      if (fr->route)
        p.boreMm = fr->route->boreMm.value;
      p.label = (inst.path.empty() ? root->name : inst.path) + ": " +
                datumframe::DisplayName(*inst.part, fr->GetId());
      out.push_back(std::move(p));
    }
  }
  return out;
}

std::vector<std::string> UnofferedPortNotes(AppState& state) {
  return UnofferedFrameNotes(state, "ports");
}

const std::vector<std::string>& UnofferedConnectorNotes(AppState& state) {
  // Listed again when the assembly or a part changes, as the ports are.
  static uint64_t key = 0;
  static std::vector<std::string> notes;
  const uint64_t now = PortsKey(state);
  if (now != key) {
    notes = UnofferedFrameNotes(state, "connectors");
    key = now;
  }
  return notes;
}

std::vector<std::string> UnofferedFrameNotes(AppState& state,
                                             const std::string& role) {
  std::vector<std::string> out;
  if (!state.assembly)
    return out;
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (inst.part == nullptr || !inst.visible || inst.part->AssemblyOutput())
      continue;
    const Occurrence* root = state.assembly->FindById(inst.rootOccurrenceId);
    if (root == nullptr || state.assembly->OccurrenceSuppressed(root->id))
      continue;
    for (const datumframe::Unpublished& u :
         datumframe::UnpublishedFrames(*inst.part)) {
      std::string names;
      for (const std::string& n : u.frames)
        names += (names.empty() ? "'" : ", '") + n + "'";
      std::string note = (inst.path.empty() ? root->name : inst.path) + ": " +
                         u.why + " (" + names + " not " + role + ")";
      if (std::find(out.begin(), out.end(), note) == out.end())
        out.push_back(std::move(note));
    }
  }
  return out;
}

std::optional<std::string>
RouteTypeForBore(const std::vector<route::RouteType>& project, RouteKind kind,
                 double boreMm, const std::string& lastUsed, std::string* why) {
  const route::RouteType* best = nullptr;
  const route::RouteType* last = nullptr;
  for (const std::vector<route::RouteType>* list :
       {&route::BuiltInTypes(), &project})
    for (const route::RouteType& t : *list) {
      if (t.role != route::TypeRole::Run || t.kind != kind ||
          t.odMm > boreMm + 1e-9)
        continue;
      if (t.name == lastUsed)
        last = &t;
      if (best == nullptr || t.odMm > best->odMm)
        best = &t;
    }
  if (last != nullptr)
    return last->name;
  if (best != nullptr)
    return best->name;
  if (why)
    *why = std::format("no {} type fits a {:.1f} mm bore: add one "
                       "(add_route_type), or set the frame's bore",
                       route::KindName(kind), boreMm);
  return std::nullopt;
}

void MakeRouteBetween(AppState& state, const RoutePort& from,
                      const std::vector<RouteNode>& vias, const RoutePort& to,
                      MadeRoute made) {
  const auto fail = [&](const std::string& w) {
    if (made)
      made(state, 0, w);
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  RouteSession& s = RouteSessionOf(state);
  const RoutePort* bored = from.boreMm ? &from : (to.boreMm ? &to : nullptr);
  if (bored == nullptr)
    return fail("'" + from.label + "' has no route bore, nor has '" + to.label +
                "': set one on the frame (its Route bore), and the run's "
                "size is taken from it");
  std::string w;
  const auto type = RouteTypeForBore(state.projectRouteTypes, s.kind,
                                     *bored->boreMm, s.lastType[s.kind], &w);
  if (!type)
    return fail("'" + bored->label + "': " + w);
  Route r;
  r.kind = s.kind;
  r.type = *type;
  if (r.kind != RouteKind::Rigid)
    r.slackPct = kNewRouteSlackPct;
  uint64_t next = 1;
  RouteNode a;
  a.id = next++;
  a.kind = RouteNodeKind::Stop;
  a.at = from.at;
  r.nodes.push_back(a);
  for (RouteNode v : vias) {
    v.id = next++;
    r.nodes.push_back(v);
  }
  RouteNode b;
  b.id = next++;
  b.kind = RouteNodeKind::Stop;
  b.at = to.at;
  r.nodes.push_back(b);
  // solved off the frame (docs/assemblies/routing.md#route-edits-off-the-frame)
  auto id = std::make_shared<uint64_t>(0);
  EditRoutesOffFrame(
      state, "Solving the new route",
      [r = std::move(r), id](AppState& st, const RouteEditOutcome*) {
        std::string why;
        *id = AddRoute(st, r, &why);
        return why;
      },
      [id, kind = s.kind, type = *type, made](AppState& st,
                                              const std::string& why) {
        if (!why.empty())
          *id = 0;
        else
          RouteSessionOf(st).lastType[kind] = type;
        if (made)
          made(st, *id, why);
      });
}

RouteSession& RouteSessionOf(AppState& state) {
  if (!state.routeSession)
    state.routeSession = std::make_shared<RouteSession>();
  return *state.routeSession;
}

bool RouteToolOpen(const AppState& state) {
  return state.routeSession && state.routeSession->open;
}

void OpenRouteTool(AppState& state) {
  RouteSession& s = RouteSessionOf(state);
  s.open = true;
  s.message.clear();
  s.refused = false;
  EndPortDrag(s);
  s.portsKey = 0; // listed again: a frame may have been added meanwhile
}

void CloseRouteTool(AppState& state) {
  if (!state.routeSession)
    return;
  RouteSession& s = *state.routeSession;
  s.open = false;
  EndPortDrag(s);
  s.message.clear();
}

void ResetRouteSession(AppState& state) { state.routeSession.reset(); }

void DetachRouteSession(AppState& state) {
  if (!state.routeSession)
    return;
  auto fresh = std::make_shared<RouteSession>();
  fresh->open = state.routeSession->open;
  fresh->kind = state.routeSession->kind;
  fresh->lastType = state.routeSession->lastType;
  state.routeSession = std::move(fresh); // the old one's workers are joined
}

bool RouteDragActive(const AppState& state) {
  return state.routeSession &&
         (state.routeSession->drag.active || state.routeSession->via.active);
}

bool RoutesHeldForDrag(const AppState& state) { return state.gizmoDrag.active; }

float RoutePortArrowLength(const AppState& state, const RoutePort& port) {
  const auto h = PortArrow(state, port, 0);
  return h ? h->length : 0.0f;
}

void PublishRouteHandles(AppState& state) {
  if (!state.routeSession)
    return;
  RouteSession& s = *state.routeSession;
  s.glyphs.clear();
  if (!state.assembly || state.gizmoDrag.active)
    return;
  const GlyphPx px = Glyph();
  if (s.open) {
    const std::vector<RoutePort>& ports = Ports(state);
    const std::optional<double> runOd =
        s.drag.active ? RunOdFrom(state, s, s.drag.from) : std::nullopt;
    s.glyphs.assign(ports.size(), PortGlyph::Hidden);
    int named = -1; // the port the cursor is on: it says which it is
    for (size_t i = 0; i < ports.size(); i++) {
      const RoutePort& p = ports[i];
      auto h = PortArrow(state, p, i);
      if (!h)
        continue; // behind the camera
      const bool landing =
          s.drag.active && s.drag.hoverPort == static_cast<int>(i);
      const bool from = s.drag.active && SamePort(p, s.drag.from);
      if (landing || from || NearCursor(state, p.origin, px.reveal)) {
        s.glyphs[i] = PortGlyph::Arrow;
        if (landing || from)
          h->color = glm::min(h->color * 1.6f, glm::vec3(1.0f));
        if (landing || (!s.drag.active && state.hoveredHandle == h->id))
          named = static_cast<int>(i);
        state.viewportHandles.push_back(*h);
      } else if (p.boreMm) {
        s.glyphs[i] = s.drag.active && DragFits(state, s, runOd, p)
                          ? PortGlyph::Target
                          : PortGlyph::Dot;
      }
    }
    if (named >= 0) {
      const RoutePort& p = ports[static_cast<size_t>(named)];
      if (p.boreMm)
        ImGui::SetTooltip("%s\nbore %.1f mm", p.label.c_str(), *p.boreMm);
      else
        ImGui::SetTooltip("%s\nno route bore", p.label.c_str());
    }
  }
  if (s.drag.active)
    return;
  const glm::vec3 facing =
      state.camera ? state.camera->GetForward() : glm::vec3(0.0f, 0.0f, 1.0f);
  for (const Route& r : state.assembly->GetRoutes()) {
    if (!ShowsVias(s, r))
      continue;
    for (const RouteNode& n : r.nodes) {
      if (n.kind != RouteNodeKind::Via)
        continue;
      std::optional<glm::dvec3> at;
      if (s.via.active && s.via.route == r.id && s.via.node == n.id)
        at = s.via.world;
      else
        at = ViaPoint(state, r, n);
      if (!at)
        continue;
      const auto perPx = WorldPerPixel(state, *at);
      if (!perPx)
        continue;
      ViewportHandle h;
      h.id = ViaHandleId(r.id, n.id);
      h.kind = HandleKind::Rotate; // a small ring facing the camera
      h.origin = glm::vec3(*at);
      h.dir = facing;
      // In pixels where it stands, as a port is; grabbed anywhere inside it.
      h.length = 0.6f * px.ring * *perPx;
      h.grab = 0.9f * px.ring * *perPx;
      h.color = kViaColour;
      state.viewportHandles.push_back(h);
    }
  }
}

bool HandleRouteInput(AppState& state, bool overViewport) {
  if (!state.assembly || !state.routeSession || !state.faceSelector ||
      !state.camera)
    return false;
  RouteSession& s = *state.routeSession;
  const bool clicked =
      overViewport && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
  const bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
  const bool released = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
  const Ray ray = MouseRay(state);

  // A via handle being dragged: it moves on the surface of the part it is
  // on (else on the plane facing the camera), and is set on release.
  if (s.via.active) {
    const RouteNode* dragged = s.via.working.FindNode(s.via.node);
    if (dragged == nullptr || state.assembly->Version() != s.via.asmVersion) {
      // An undo or an RPC changed the assembly under the drag: the copy
      // being dragged is of a route that is no longer the document's.
      s.via = RouteSession::ViaDrag{};
      Refuse(s, "The via point stays where it was: the assembly changed "
                "while it was being dragged.");
      return true;
    }
    if (down && !released) {
      std::optional<glm::dvec3> p;
      if (const auto body = BodyUnder(state, ray);
          body && body->at.occurrenceId == dragged->at.occurrenceId)
        p = body->world;
      else
        p = OnViewPlane(state, ray, s.via.world);
      if (p)
        (void)MoveVia(state, s.via, *p);
      return true;
    }
    Route working = std::move(s.via.working);
    const uint64_t id = s.via.route;
    s.via = RouteSession::ViaDrag{};
    EditRoutesOffFrame(
        state, "Solving the route",
        [id, working = std::move(working)](AppState& st,
                                           const RouteEditOutcome*) {
          std::string why;
          (void)SetRoute(st, id, working, &why);
          return why;
        },
        [](AppState& st, const std::string& why) {
          RouteSession& now = RouteSessionOf(st);
          if (why.empty()) {
            now.message = "Via point moved.";
            now.refused = false;
          } else {
            Refuse(now, "The via point stays where it was: " + why);
          }
        });
    return true;
  }

  if (s.drag.active) {
    RouteSession::PortDrag& d = s.drag;
    if (state.assembly->Version() != d.asmVersion) {
      // The ports and the via points were read off the assembly as it was.
      EndPortDrag(s);
      Refuse(s, "No run made: the assembly changed while the run was being "
                "drawn. Drag from the port again.");
      return true;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Escape) ||
        ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
      EndPortDrag(s);
      s.message = "Cancelled: no run made.";
      s.refused = false;
      return true;
    }
    d.hoverPort = PortUnder(state, ray);
    const glm::dvec3 anchor =
        d.viaWorld.empty() ? d.from.origin : d.viaWorld.back();
    if (d.hoverPort >= 0)
      d.cursor = Ports(state)[static_cast<size_t>(d.hoverPort)].origin;
    else if (const auto body = BodyUnder(state, ray))
      d.cursor = body->world;
    else if (const auto p = OnViewPlane(state, ray, anchor))
      d.cursor = *p;
    if (glm::length(d.cursor - d.from.origin) > 1e-9 && d.hoverPort < 0)
      d.moved = true;
    if (clicked)
      d.held = true;
    if (d.held && (released || !down))
      LandPortDrag(state, ray);
    return true;
  }

  // A clip site found (the panel's Find clip sites): a click on one
  // chooses it or lets it go -- one per support, so choosing one lets go
  // of the support's other. The nearest within a few pixels.
  if (clicked && state.hoveredHandle == 0 && s.clipSites.route != 0 &&
      RouteWorldStamp(state, *state.assembly) == s.clipSites.stamp) {
    RouteSession::ClipSites& cs = s.clipSites;
    const float reachPx = Glyph().reveal * 0.5f;
    const ImVec2 m = ImGui::GetIO().MousePos;
    int best = -1;
    float bestD2 = reachPx * reachPx;
    for (size_t i = 0; i < cs.sites.size(); i++) {
      const glm::vec2 at = WorldToScreen(state, glm::vec3(cs.sites[i].at));
      const float d2 =
          (at.x - m.x) * (at.x - m.x) + (at.y - m.y) * (at.y - m.y);
      if (d2 < bestD2) {
        bestD2 = d2;
        best = static_cast<int>(i);
      }
    }
    if (best >= 0) {
      RouteSession::ClipSites::Site& site = cs.sites[static_cast<size_t>(best)];
      const bool now = !site.chosen;
      for (RouteSession::ClipSites::Site& other : cs.sites)
        if (other.support == site.support)
          other.chosen = false;
      site.chosen = now;
      return true;
    }
  }
  if (!clicked || OwnerOf(state.hoveredHandle) != HandleOwner::Route)
    return false;
  const uint64_t sub = SubOf(state.hoveredHandle);
  if ((sub & kTagMask) == kPortTag && s.open) {
    const size_t i = static_cast<size_t>(sub & ~kTagMask);
    const std::vector<RoutePort>& ports = Ports(state);
    if (i >= ports.size())
      return false;
    EndPortDrag(s);
    s.drag.active = true;
    s.drag.held = true;
    s.drag.from = ports[i];
    s.drag.cursor = ports[i].origin;
    s.drag.asmVersion = state.assembly->Version();
    // What the run will be, from this port's bore, and so what is ringed.
    const auto last = s.lastType.find(s.kind);
    const auto type =
        ports[i].boreMm
            ? RouteTypeForBore(
                  state.projectRouteTypes, s.kind, *ports[i].boreMm,
                  last == s.lastType.end() ? std::string() : last->second,
                  nullptr)
            : std::nullopt;
    s.message = (type ? "A " + *type +
                            ": release on another port to make the run (the "
                            "ringed ones take it in their bore)"
                      : std::string("Release on another port to make the "
                                    "run")) +
                ", or on a part to pass a via point there.";
    s.refused = false;
    return true;
  }
  if ((sub & kTagMask) == kViaTag) {
    const uint64_t routeLow = (sub >> 16) & 0xFFFFFFFFull;
    const uint64_t node = sub & 0xFFFF;
    for (const Route& r : state.assembly->GetRoutes()) {
      if ((r.id & 0xFFFFFFFFull) != routeLow)
        continue;
      const RouteNode* n = r.FindNode(node);
      if (n == nullptr || n->kind != RouteNodeKind::Via)
        return false;
      const auto at = ViaPoint(state, r, *n);
      if (!at)
        return false;
      s.via.active = true;
      s.via.route = r.id;
      s.via.node = node;
      s.via.world = *at;
      s.via.planeNormal = glm::dvec3(state.camera->GetForward());
      s.via.asmVersion = state.assembly->Version();
      s.via.working = r;
      s.via.working.solved = nullptr;
      s.via.working.error.clear();
      s.selectedRoute = r.id;
      return true;
    }
  }
  return false;
}

void UpdateLiveRoutes(AppState& state) {
  if (!state.routeSession)
    return;
  RouteSession& s = *state.routeSession;
  const bool dragging =
      state.assembly != nullptr && (state.gizmoDrag.active || s.via.active);
  const RouteSession::LiveOwner owner =
      dragging ? LiveOwnerNow(state) : RouteSession::LiveOwner{};
  if (!dragging || owner != s.liveOwner) {
    // The drag is over, or the document under it is another (a tab, a
    // project, an undo): what was solved and what is being solved was for
    // the one before. A solve running now finishes and is dropped.
    s.live.clear();
    if (s.solver)
      s.solver->Clear();
    s.liveLeaves.reset(); // the bodies of the drag before, or of another doc
    s.liveOwner = owner;
    if (!dragging)
      return;
  }
  if (s.solver)
    for (RouteLiveSolver::Result& done : s.solver->Take()) {
      RouteSession::Live& L = s.live[done.route];
      L.lines = std::move(done.lines);
      L.tooNear = std::move(done.tooNear);
      L.steered = std::move(done.steered);
      L.clearance = std::move(done.clearance);
      L.error = std::move(done.error);
      L.shownKey = done.key;
      L.shownFieldKey = done.fieldKey;
      s.liveSolves++;
      s.liveSolveMs.push_back(done.ms);
      if (s.liveSolveMs.size() > 512)
        s.liveSolveMs.erase(s.liveSolveMs.begin(), s.liveSolveMs.begin() + 256);
    }
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  // The bodies a route keeping a clearance is solved against: flattened at
  // the first such route of the drag, then placed again each frame from
  // the placements the drag writes (docs/assemblies/routing.md#in-the-gui).
  bool leavesPlaced = false;
  const auto leaves = [&]() -> const route::Leaves* {
    if (!s.liveLeaves)
      s.liveLeaves =
          std::make_shared<route::Leaves>(*state.assembly, parts, assemblies);
    else if (!leavesPlaced)
      s.liveLeaves->Repose(*state.assembly);
    leavesPlaced = true;
    return s.liveLeaves->Error().empty() ? s.liveLeaves.get() : nullptr;
  };
  // In solve order, each route keeping a clearance against the document
  // runs of the routes before it (docs/assemblies/routing.md
  // #routes-keep-clear-of-each-other).
  std::vector<route::Tube> tubes;
  const Route* before = nullptr;
  for (const size_t oi : route::SolveOrder(state.assembly->GetRoutes())) {
    if (before != nullptr && before->solved)
      tubes.push_back(route::MakeTube(*before, before->solved));
    const Route& stored = state.assembly->GetRoutes()[oi];
    before = &stored;
    const Route& r =
        s.via.active && s.via.route == stored.id ? s.via.working : stored;
    RouteSession::Live& L = s.live[stored.id];
    std::string why;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &why);
    if (!section)
      continue;
    route::Resolution res =
        route::Resolve(*state.assembly, r, *section, parts, assemblies);
    if (!res.error.empty()) {
      L.lines.clear();
      L.error = res.error;
      L.shownKey = res.key;
      continue;
    }
    // A route keeping a clearance reads the bodies in the region its run
    // read when it was last solved: their key says whether one moved.
    const route::Leaves* around =
        r.clearanceMm && stored.solved && !stored.solved->reads.Empty()
            ? leaves()
            : nullptr;
    uint64_t tubeKey = 0;
    std::vector<route::FieldLeaf> others;
    if (around)
      others = route::TubeLeaves(r, res.nodes, route::SizeOf(*section), tubes,
                                 stored.solved->reads, &tubeKey);
    const uint64_t fieldKey =
        around ? route::CombineKeys(around->Key(stored.solved->reads), tubeKey)
               : uint64_t{0};
    if ((res.key == L.shownKey && fieldKey == L.shownFieldKey) ||
        (s.solver && s.solver->InFlight(stored.id) == res.key &&
         s.solver->InFlightField(stored.id) == fieldKey))
      continue;
    if (L.shownKey == 0 && stored.solved && res.key == stored.solvedKey &&
        (!around || fieldKey == stored.solvedFieldKey)) {
      // nothing it reads has moved: nothing to draw
      L.shownKey = res.key;
      L.shownFieldKey = fieldKey;
      continue;
    }
    // One of a route keeping a clearance already waits for a worker: it is
    // taken again once that one starts, not each frame -- its field is the
    // main thread's work.
    if (around && s.solver && s.solver->Waiting(stored.id))
      continue;
    RouteLiveSolver::Around field;
    if (around) {
      // meshes fetched here, on the main thread, only for the routes about
      // to solve; the worker reads them and nothing else
      field.field = route::WithTubes(around->Take(stored.solved->reads),
                                     std::move(others));
      field.key = fieldKey;
    }
    // Latest wins: this replaces a solve of the route still waiting.
    if (!s.solver)
      s.solver = std::make_shared<RouteLiveSolver>();
    s.solver->Submit(stored.id, r, *section, std::move(res), std::move(field));
  }
}

void AppendRouteOverlay(AppState& state, std::vector<PrimVertex>& out) {
  if (!state.assembly || !state.routeSession)
    return;
  RouteSession& s = *state.routeSession;
  const glm::vec3 facing =
      state.camera ? state.camera->GetForward() : glm::vec3(0.0f, 0.0f, 1.0f);
  // The ports that are not being aimed at (PublishRouteHandles sorted them
  // this frame): a dot each, ringed where the run being dragged would fit.
  if (s.open && s.glyphs.size() == s.ports.size()) {
    const GlyphPx px = Glyph();
    for (size_t i = 0; i < s.ports.size(); i++) {
      const PortGlyph g = s.glyphs[i];
      if (g != PortGlyph::Dot && g != PortGlyph::Target)
        continue;
      const glm::vec3 at(s.ports[i].origin);
      if (g == PortGlyph::Dot) {
        // Fainter while a run is dragged that would not fit it.
        AppendPrimDot(at, px.dot,
                      glm::vec4(kPortColour, s.drag.active ? 0.45f : 0.9f),
                      out);
        continue;
      }
      const glm::vec4 bright(glm::min(kPortColour * 1.3f, glm::vec3(1.0f)),
                             1.0f);
      AppendPrimDot(at, px.dot, bright, out);
      if (const auto perPx = WorldPerPixel(state, s.ports[i].origin))
        AppendThinRing(at, facing, px.ring * *perPx, bright, out);
    }
  }
  // The run being dragged out of a port: the family the run is built in,
  // leaving the port along its Z and arriving at a port against its Z.
  if (s.drag.active) {
    std::vector<glm::dvec3> pts;
    glm::dvec3 a = s.drag.from.origin, ta = s.drag.from.z;
    for (const glm::dvec3& v : s.drag.viaWorld) {
      const glm::dvec3 dir =
          glm::length(v - a) > 1e-9 ? glm::normalize(v - a) : ta;
      AppendHermite(a, ta, v, dir, pts);
      a = v;
      ta = dir;
    }
    glm::dvec3 tb = glm::length(s.drag.cursor - a) > 1e-9
                        ? glm::normalize(s.drag.cursor - a)
                        : ta;
    if (s.drag.hoverPort >= 0)
      tb = -Ports(state)[static_cast<size_t>(s.drag.hoverPort)].z;
    AppendHermite(a, ta, s.drag.cursor, tb, pts);
    AppendPolyline(pts, 2.0f, kPreviewColour, out);
    for (const glm::dvec3& v : s.drag.viaWorld)
      AppendPrimDot(glm::vec3(v), 4.0f, kLiveColour, out);
  }
  // The runs as they will be when the drag is let go.
  for (const auto& [id, L] : s.live) {
    const Route* r = state.assembly->FindRouteById(id);
    if (r == nullptr || (r->solved && L.shownKey == r->solvedKey &&
                         L.shownFieldKey == r->solvedFieldKey))
      continue;
    for (const auto& line : L.lines)
      AppendPolyline(line, 2.0f, kLiveColour, out);
    // where it comes nearer a body than its clearance, over it, and the
    // points the solve steered it through
    for (const auto& line : L.tooNear)
      AppendPolyline(line, 3.0f, kErrorColour, out);
    for (const glm::dvec3& p : L.steered)
      AppendPrimDot(glm::vec3(p), 4.0f, kLiveColour, out);
  }
  // The route the panel shows, and the balls of its soft vias.
  for (const Route& r : state.assembly->GetRoutes()) {
    const bool selected = r.id == s.selectedRoute;
    if (selected && r.solved && s.live.empty())
      for (const auto& line : Lines(*r.solved))
        AppendPolyline(line, 1.0f,
                       r.error.empty() ? kSelectedColour : kErrorColour, out);
    if (!ShowsVias(s, r))
      continue;
    for (const RouteNode& n : r.nodes)
      if (n.kind == RouteNodeKind::Via && n.radiusMm > 0.0)
        if (const auto at = ViaPoint(state, r, n))
          AppendHandleRing(glm::vec3(*at), facing,
                           static_cast<float>(n.radiusMm),
                           glm::vec4(kViaColour, 0.45f), out);
  }
  if (s.marked)
    AppendPrimDot(glm::vec3(*s.marked), 6.0f, kErrorColour, out);
  // Each clip site found: a ring round the run where the clip's bore would
  // be, and a line to the surface it is fixed to; the chosen ones solid,
  // the others ghosts.
  if (s.clipSites.route != 0 &&
      RouteWorldStamp(state, *state.assembly) == s.clipSites.stamp)
    if (const Route* r = state.assembly->FindRouteById(s.clipSites.route);
        r != nullptr && r->solved) {
      const float radius =
          float(0.5 * std::max(s.clipSites.boreMm, r->solved->section.odMm));
      for (const RouteSession::ClipSites::Site& site : s.clipSites.sites) {
        const glm::vec4 c(kClipColour, site.chosen ? 1.0f : 0.4f);
        AppendThinRing(glm::vec3(site.at), glm::vec3(site.direction), radius, c,
                       out);
        if (site.chosen)
          AppendThinRing(glm::vec3(site.at), glm::vec3(site.direction),
                         radius * 1.15f, c, out);
        AppendPrimLine(glm::vec3(site.at), glm::vec3(site.foot), 1.0f, c, out);
        AppendPrimDot(glm::vec3(site.foot), site.chosen ? 5.0f : 3.0f, c, out);
      }
    }
}

int DropClipsOnRoutes(AppState& state, uint64_t occId, std::string* why) {
  if (!state.assembly || state.assembly->GetRoutes().empty())
    return 0;
  // Listed fresh: the drag just moved the frames.
  const std::vector<RoutePort> ports = ActiveRoutePorts(state);
  int inserted = 0;
  for (const RoutePort& p : ports) {
    if (p.at.occurrenceId != occId)
      continue;
    // The run it lies on, nearest first.
    uint64_t best = 0;
    double bestD = 1e300;
    for (const Route& r : state.assembly->GetRoutes()) {
      if (!r.solved || !r.error.empty())
        continue;
      bool already = false;
      for (const RouteNode& n : r.nodes)
        already = already || (n.kind == RouteNodeKind::Stop &&
                              n.at.occurrenceId == p.at.occurrenceId &&
                              n.at.innerPath == p.at.innerPath &&
                              n.at.anchor.frameId == p.at.anchor.frameId);
      if (already)
        continue;
      double d = 0.0;
      (void)route::NearestArcLength(*r.solved, p.origin, &d);
      const double reach = std::max(r.solved->section.odMm, 1e-6);
      if (d <= reach && d < bestD) {
        bestD = d;
        best = r.id;
      }
    }
    if (best == 0)
      continue;
    RouteNode clip;
    clip.kind = RouteNodeKind::Stop;
    clip.at = p.at;
    std::string w;
    if (InsertRouteNode(state, best, clip, std::nullopt, &w) != 0) {
      // Folded into the drag's step: one undo takes the move and the clip.
      DropAssemblySnapshot(state);
      inserted++;
      RouteSession& s = RouteSessionOf(state);
      const Route* r = state.assembly->FindRouteById(best);
      s.message = std::format("'{}' clipped into '{}'.", p.label,
                              r ? r->name : std::string("the route"));
      s.refused = false;
    } else {
      RouteSession& s = RouteSessionOf(state);
      Refuse(s, "'" + p.label + "' lies on a run but was not clipped in: " + w);
      if (why)
        *why = w;
    }
  }
  return inserted;
}

void DrawRouteToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Route");
  RouteSession& s = RouteSessionOf(state);
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("A route runs between parts of an ASSEMBLY. Switch to "
                       "an assembly tab.");
    if (ImGui::Button("Close###route_done_notab"))
      CloseRouteTool(state);
    ImGui::End();
    return;
  }
  ImGui::TextDisabled("Kind");
  const struct {
    RouteKind kind;
    const char* label;
  } kinds[] = {{RouteKind::Hose, "Hose###route_kind_hose"},
               {RouteKind::Cable, "Cable###route_kind_cable"},
               {RouteKind::Rigid, "Hard line###route_kind_rigid"}};
  for (size_t i = 0; i < std::size(kinds); i++) {
    if (i > 0)
      ImGui::SameLine();
    ImGui::BeginDisabled(!s.spring && s.kind == kinds[i].kind);
    if (ImGui::Button(kinds[i].label)) {
      s.kind = kinds[i].kind;
      s.spring = false;
    }
    ImGui::EndDisabled();
  }
  ImGui::SameLine();
  ImGui::BeginDisabled(s.spring);
  if (ImGui::Button("Spring###route_kind_spring"))
    s.spring = true;
  ImGui::EndDisabled();
  if (s.spring)
    ImGui::TextWrapped(
        "Drag from a Frame to another Frame, or onto a part for a point end. "
        "The spring is made free at the length it spans, its coil a quarter "
        "of that, its wire an eighth of the coil and its rate a steel coil's; "
        "change them in the Model panel's Springs.");
  const std::vector<RoutePort>& ports = Ports(state);
  size_t bored = 0;
  for (const RoutePort& p : ports)
    bored += p.boreMm ? 1 : 0;
  if (ports.empty())
    ImGui::TextWrapped("No part here has a Frame to route from. Add a Frame "
                       "where the run leaves a part (Z along the run), with "
                       "a route bore.");
  else
    ImGui::TextWrapped(
        "Drag from a port to another port. Release on a part on the way to "
        "pass a via point there. %zu frame%s, %zu with a route bore (an "
        "orange dot; its arrow near the cursor).",
        ports.size(), ports.size() == 1 ? "" : "s", bored);
  // A Template instance that publishes nothing now: its Frames are not
  // ports, and the window says why rather than leave them missing
  // (docs/modeling/templates.md#in-the-gui).
  if (!s.unoffered.empty()) {
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
    for (const std::string& note : s.unoffered)
      ImGui::TextWrapped("%s", note.c_str());
    ImGui::PopStyleColor();
  }
  if (!s.message.empty()) {
    ImGui::Spacing();
    if (s.refused)
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
    ImGui::TextWrapped("%s", s.message.c_str());
    if (s.refused)
      ImGui::PopStyleColor();
  }
  // Routes that do not build, here as well as in the panel: a run the
  // gesture just moved out of reach says so where the gesture was made.
  int errored = 0;
  for (const Route& r : state.assembly->GetRoutes())
    errored += r.error.empty() ? 0 : 1;
  if (errored > 0) {
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
    ImGui::TextWrapped("%d route%s do%s not build:", errored,
                       errored == 1 ? "" : "s", errored == 1 ? "es" : "");
    for (const Route& r : state.assembly->GetRoutes())
      if (!r.error.empty())
        ImGui::BulletText("%s: %s", r.name.c_str(), r.error.c_str());
    ImGui::PopStyleColor();
  }
  ImGui::Separator();
  if (ImGui::Button("Done###route_done"))
    CloseRouteTool(state);
  ImGui::End();
}

} // namespace ui
