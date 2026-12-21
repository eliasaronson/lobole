// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/Toolbar.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutTool.h"
#include "ui/AttachTool.h"
#include "ui/JobActions.h" // ActiveCamSetup
#include "ui/OpeningTool.h"
#include "ui/RouteTool.h"
#include "ui/SimulationActions.h"
#include "ui/SimulationView.h" // SimStoredBytesOf
#include "ui/StudyHost.h"

#include "common/Logger.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h" // BuildLoops (extrude gating)
#include "render/OutlineRenderer.h"    // the viewport's line width
#include "render/RayTracingRenderer.h"
#include "ui/BackgroundJobs.h"
#include "ui/BearingTool.h"
#include "ui/CamPanel.h" // ActiveCamSetup (the job bar's rotary button)
#include "ui/Commands.h"
#include "ui/DrawingActions.h"
#include "ui/FastenerTool.h"
#include "ui/FeatureEditor.h" // kCamToolSlot (the CAM session's pick slot)
#include "ui/FileDialogs.h"
#include "ui/Icons.h"
#include "ui/JointTool.h"
#include "ui/PatternMateActions.h"
#include "ui/Placement.h"
#include "ui/PreviewFeature.h"
#include "ui/RendererSync.h"
#include "ui/ScanCompareTool.h" // ScanCompareRefusal
#include "ui/ScanRelations.h"
#include "ui/SketchInteraction.h"
#include "ui/SketchToolbar.h" // BeginSketchExtrude/Revolve (U8a)
#include "ui/Theme.h"         // AccentColor (the modes dot)
#include "ui/ViewActions.h"
#include "ui/Widgets.h"

#include "IconsFontAwesome6.h"
#include "imgui.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <initializer_list>
#include <string>

namespace ui {

namespace {

// The offline-render dialog: resolution + sample count, a live progress bar
// while a render is in flight, and the last result. Opened by the toolbar's
// Render button; the actual tracing is pumped once a frame by
// PollBackgroundJobs (PumpRenderJob, ui/BackgroundJobs.cpp).
void DrawRenderModal(AppState& state) {
  struct Res {
    const char* label;
    uint32_t w, h;
  };
  // Ordered biggest first, because the complaint about a still is almost
  // always that it is too small: the list stopped at 1920x1080, and this
  // machine's own panel is 3200x2000, so even the largest render was being
  // upscaled 1.7x the moment anyone opened it full-screen and it read as a
  // low-resolution picture of a high-resolution model.
  static const Res kRes[] = {
      {"3840 x 2160 (4K)", 3840, 2160}, {"2560 x 1440", 2560, 1440},
      {"1920 x 1080", 1920, 1080},      {"1280 x 720", 1280, 720},
      {"960 x 540", 960, 540},          {"640 x 480", 640, 480}};
  static int resIdx = 2; // 1920 x 1080, the old default
  // 512, not 128: measured on a 4060, tracing is not what a still costs. At
  // 720p the sample count does not move the wall clock at all; at 4K eight
  // times the samples buys 1.7x, because scene sync, the AS build, the
  // readback and the PNG encode dominate. Noise falls as 1/sqrt(N), so this
  // is most of a stop and a half of cleanliness for nothing.
  static int samples = 512;
  static int bounces = kDefaultStillBounces;
  static bool ground = true;
  static bool studio = true;
  // QUICK is the default: the model as the viewport draws it, at this size,
  // in about a second — which at anything short of the tracer's top settings
  // usually looks as good, and needs no ray tracing
  // (docs/rendering/still-render.md#quick-mode).
  static bool quick = true;
  static int supersample = 2;
  // Edges over the picture, and (quick) their width in pixels of the still:
  // the viewport's until the user picks another.
  static bool outlines = true;
  static float lineWeight = 0.0f; // 0 until the dialog first shows

  ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal("Render Still", nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;

  RenderJob& job = state.renderJob;

  if (job.active) {
    char status[64], overlay[48];
    std::snprintf(status, sizeof(status), "Rendering %u x %u ...", job.width,
                  job.height);
    JobProgress bar;
    bar.status = status;
    if (job.quick) {
      // Drawing, then the worker's average and PNG encode.
      std::snprintf(overlay, sizeof(overlay), "%s",
                    !job.started          ? "Drawing"
                    : job.progress < 0.6f ? "Averaging down"
                                          : "Writing PNG");
      bar.fraction = job.progress;
    } else {
      std::snprintf(overlay, sizeof(overlay), "%u / %u samples", job.done,
                    job.totalSamples);
      bar.fraction = job.totalSamples ? static_cast<float>(job.done) /
                                            static_cast<float>(job.totalSamples)
                                      : -1.0;
    }
    bar.overlay = overlay;
    bar.cancelAsked = job.cancel;
    bar.cancelId = "###still_cancel";
    if (DrawJobProgress(bar))
      job.cancel = true;
  } else {
    if (job.finished) {
      if (job.success) {
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 0.45f, 1.0f), "%s Saved: %s",
                           ICON_FA_CIRCLE_CHECK, job.resultPath.c_str());
        // Saved is not the same as good: a still that framed nothing is a
        // valid PNG of the backdrop, and it used to be reported as a success
        // with no further comment.
        if (!job.warning.empty())
          ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.35f, 1.0f), "%s",
                             job.warning.c_str());
      } else
        ImGui::TextColored(ImVec4(0.95f, 0.5f, 0.4f, 1.0f), "Failed: %s",
                           job.error.c_str());
      ImGui::Separator();
    }

    const bool rtReady = state.rayTracer && state.rayTracer->IsInitialized();
    if (ImGui::RadioButton("Quick###render_mode_quick", quick))
      quick = true;
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("The model as the viewport draws it — materials, "
                        "lights, shadows, ambient occlusion, outlines — "
                        "without sketches, gizmos or selection. About a "
                        "second, even at 4x.");
    ImGui::SameLine();
    ImGui::BeginDisabled(!rtReady);
    if (ImGui::RadioButton("Path traced###render_mode_path", !quick))
      quick = false;
    ImGui::EndDisabled();
    // Disabled says THAT; the tooltip says why — a software device has no
    // ray tracing, and that is the machine, not a setting.
    if (!rtReady && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", PathTracerRefusal(state).c_str());
    if (!rtReady)
      quick = true;

    ImGui::TextUnformatted("Resolution");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##res", kRes[resIdx].label)) {
      for (int i = 0; i < IM_ARRAYSIZE(kRes); ++i)
        if (ImGui::Selectable(kRes[i].label, i == resIdx))
          resIdx = i;
      ImGui::EndCombo();
    }
    if (quick) {
      static const char* kSs[] = {"1x (as drawn)", "2x", "3x", "4x"};
      ImGui::TextUnformatted("Supersampling");
      ImGui::SetNextItemWidth(-FLT_MIN);
      int ssIdx = supersample - 1;
      if (ImGui::Combo("###render_ss", &ssIdx, kSs, IM_ARRAYSIZE(kSs)))
        supersample = ssIdx + 1;
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Draw the picture this many times wider and taller "
                          "and average it down: smoother edges and lines.");
    }
    ImGui::Checkbox("Outlines###render_outlines", &outlines);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("The model's edges over the picture, as the viewport "
                        "draws them.");
    if (quick) {
      if (lineWeight <= 0.0f)
        lineWeight =
            state.outlineRenderer
                ? state.outlineRenderer->GetOutlineSettings().rasterLineWidth
                : 1.0f;
      ImGui::BeginDisabled(!outlines);
      ImGui::TextUnformatted("Line weight");
      ImGui::SetNextItemWidth(-FLT_MIN);
      ImGui::SliderFloat("###render_line_weight", &lineWeight, 0.25f, 4.0f,
                         "%.2f px");
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Edge width in pixels of the saved picture, at any "
                          "supersampling. The viewport draws 1 px.");
      ImGui::EndDisabled();
    }
    if (!quick) {
      ImGui::TextUnformatted("Samples");
      ImGui::SetNextItemWidth(-FLT_MIN);
      ImGui::SliderInt("##spp", &samples, 16, 1024);
      ImGui::TextUnformatted("Bounces");
      ImGui::SetNextItemWidth(-FLT_MIN);
      ImGui::SliderInt("###render_bounces", &bounces, 0, 8);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How many times light may bounce between surfaces "
                          "before it reaches the camera: what lights the "
                          "inside of a box, and puts a red panel's colour on "
                          "its neighbour. 0 is the quickest and lights "
                          "enclosed places evenly.");
      ImGui::Checkbox("Ground shadows", &ground);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Catch soft shadows on an invisible floor plane");
      ImGui::Checkbox("Studio backdrop", &studio);
      if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("A neutral sweep behind the model. Off shows the "
                          "environment photograph itself, which is a 1k HDRI "
                          "and reads as a blur at this size.");
      }
    }

    // What the ray tracer will actually be given: a part's bodies, or — on an
    // assembly tab, where `document` is null — its visible occurrences. The
    // part-only test left this button dead behind a working Render entry.
    const bool hasBodies =
        state.assembly
            ? state.assembly->OccurrenceCount() > 0
            : (state.document && !state.document->GetBodies().empty());
    const bool canRender =
        hasBodies && (quick ? state.captureRaster != nullptr : rtReady);

    ImGui::Spacing();
    ImGui::BeginDisabled(!canRender);
    // "###" ids: the visible label starts with an icon glyph, which no test
    // or script should have to spell in a ref.
    const bool clicked =
        ImGui::Button(ICON_FA_CAMERA " Render###render_go", ImVec2(150, 0));
    if (clicked && quick) {
      // The capture runs on the next frame and the encode on a worker
      // (PumpRenderJob), so the bar shows and the app keeps drawing.
      job = RenderJob{};
      job.active = true;
      job.quick = true;
      job.width = kRes[resIdx].w;
      job.height = kRes[resIdx].h;
      job.supersample = static_cast<uint32_t>(supersample);
      job.outlines = outlines;
      job.lineWeight = lineWeight;
      job.outPath = "render.png";
    } else if (clicked) {
      job = RenderJob{};
      job.active = true;
      job.width = kRes[resIdx].w;
      job.height = kRes[resIdx].h;
      job.totalSamples = static_cast<uint32_t>(samples);
      job.bounces = bounces;
      job.seed = 1;
      job.groundPlane = ground;
      job.studioBackdrop = studio;
      job.outlines = outlines;
      job.outPath = "render.png";
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Close###render_close", ImVec2(120, 0)))
      ImGui::CloseCurrentPopup();

    if (!rtReady)
      ImGui::TextDisabled("Path tracing needs ray tracing, which this GPU "
                          "does not have; quick renders still work.");
    if (!hasBodies)
      ImGui::TextDisabled(state.assembly ? "Insert a part to render."
                                         : "Add a body to render.");
  }
  ImGui::EndPopup();
}

} // namespace

// Progress for a background STEP import (ui/ImportJob.h). Same shape as the
// render modal above: a bar, a line of text, and a Cancel that only exists
// while cancelling is still safe.
//
// Not a BeginPopupModal keyed to a button press — an import can be started
// from the menu or the file browser, so the modal opens itself whenever a job
// is running and closes when it finishes.
//
// Called from DockLayout, NOT from a toolbar, and that is load-bearing.
// ImGui builds a popup's id from the ID stack of the window that opens it,
// and DrawToolbar is an if/else over the active tab kind inside a child
// window — so a modal opened from the model toolbar would be orphaned the
// moment materialization creates the assembly tab and the branch switches to
// DrawAssemblyToolbar. Half of an import is spent on the far side of exactly
// that switch. Same trap as a keybinding calling OpenPopup (U12).
// Why a Simulate press did not start, where the press was made. Modal like
// the import one, so the response to a click cannot be missed; small, because
// it is one sentence and a way out.
void DrawCamRefusalModal(AppState& state) {
  constexpr const char* kTitle = "Cannot simulate";
  if (state.camRefusalPopup && !ImGui::IsPopupOpen(kTitle))
    ImGui::OpenPopup(kTitle);
  state.camRefusalPopup = false;
  ImGui::SetNextWindowSize(ImVec2(420, 0), ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kTitle, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26.0f);
  ImGui::TextUnformatted(state.camPlaybackRefusal.c_str());
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  if (ImGui::Button("Close###cam_refusal_close", ImVec2(120, 0)) ||
      ImGui::IsKeyPressed(ImGuiKey_Escape))
    ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
}

namespace {

// File > Import of a mesh past the triangle limit: what it will cost, and
// whether to go on (AppState::importAsk).
void DrawImportAsk(AppState& state) {
  if (state.importAsk.path.empty())
    return;
  static constexpr const char* kAsk = "Import a large mesh?###import_ask";
  if (!ImGui::IsPopupOpen(kAsk))
    ImGui::OpenPopup(kAsk);
  ImGui::SetNextWindowSize(ImVec2(420, 0), ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kAsk, nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    return;
  const AppState::ImportAsk ask = state.importAsk;
  ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 400.0f);
  ImGui::Text("%s is a mesh of %s.",
              std::filesystem::path(ask.path).filename().string().c_str(),
              interchange::DescribeTriangles(ask.triangles).c_str());
  ImGui::TextWrapped(
      "Every triangle becomes a face and the faces are sewn: it is expected "
      "to take %s, against %s for %s. It runs in the background and can be "
      "cancelled; a mesh decimated below that imports in less.",
      interchange::DescribeSeconds(ask.expectedSeconds).c_str(),
      interchange::DescribeSeconds(interchange::kPatientImportSeconds).c_str(),
      interchange::DescribeTriangles(interchange::MeshTriangleLimit()).c_str());
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  bool close = false;
  if (ImGui::Button("Import anyway###import_ask_go", ImVec2(140, 0))) {
    ImportRequest request;
    request.path = ask.path;
    request.allowLargeMesh = true;
    std::string error;
    if (!StartImport(state, request, &error))
      state.importError = error;
    close = true;
  }
  ImGui::SameLine();
  if (ImGui::Button("Cancel###import_ask_cancel", ImVec2(120, 0)) ||
      ImGui::IsKeyPressed(ImGuiKey_Escape))
    close = true;
  if (close) {
    state.importAsk = {};
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

} // namespace

void DrawImportModal(AppState& state) {
  DrawImportAsk(state);
  // Cancelled, the modal goes at once: what is left of a mesh read may be a
  // step that cannot be interrupted, and its result is dropped when it
  // ends (background_jobs still lists it until then).
  if (const BackgroundJob* running = FindBackgroundJob(state, "import");
      !ImportRunning(state) || (running != nullptr && running->cancel.load()))
    return; // not calling BeginPopupModal is what closes it
  // Asked every frame rather than on a rising edge off a static bool. The
  // static version desynced the moment anything reset around it (the GUI
  // suite re-running this test was enough): it came back believing the popup
  // was already open, so OpenPopup never fired and the import ran with no
  // modal at all. IsPopupOpen is the actual state, so this cannot drift.
  static constexpr const char* kModal = "Importing###import_modal";
  if (!ImGui::IsPopupOpen(kModal))
    ImGui::OpenPopup(kModal);

  ImGui::SetNextWindowSize(ImVec2(360, 0), ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kModal, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;

  BackgroundJob* bg = FindBackgroundJob(state, "import");
  if (state.importJob == nullptr || bg == nullptr) {
    ImGui::EndPopup();
    return;
  }
  const ImportJob& job = *state.importJob;
  const double fraction = job.fraction.load(std::memory_order_relaxed);
  const auto phase =
      static_cast<ImportJob::Phase>(job.phase.load(std::memory_order_relaxed));

  // Cancelling once tabs exist would leave a half-built assembly behind, so
  // the button goes away exactly when unwinding stops being free.
  const bool cancellable = phase != ImportJob::Phase::Materializing;
  JobProgress bar;
  bar.status = ImportStatusLine(state);
  bar.fraction = fraction; // < 0 is indeterminate, and the widget says so
  bar.cancellable = cancellable;
  bar.cancelAsked = bg->cancel.load();
  bar.cancelId = "###import_cancel";
  if (DrawJobProgress(bar))
    bg->cancel.store(true);
  if (!cancellable) {
    ImGui::SameLine();
    ImGui::TextDisabled("finishing");
  }
  ImGui::EndPopup();
}

namespace {

// Start a new row when the next item would not fit. U4 chose a horizontal
// scrollbar over clipping so no button was lost — but a dogfooding round
// measured what that costs: at 1280x720 the row overflows, and the tools
// past the edge are not merely off-screen, they are CULLED, so nothing can
// click them until the bar is scrolled. The ones that fall off are the last
// in the row, which is Simulation, CAM, Section and Measure — the
// mode-level tools, and CAM had no other route at all. Wrapping keeps U4's
// intent (lose nothing) and costs one row of height instead.
void WrapIfNeeded(float itemWidth) {
  const float x = ImGui::GetCursorPosX();
  if (x > ImGui::GetStyle().WindowPadding.x &&
      x + itemWidth > ImGui::GetContentRegionMax().x)
    ImGui::NewLine();
}

// An icon button with a tooltip. Returns true when clicked. The low-level
// one: prefer CommandButton, which fills in the chord and the gate.
bool ToolButton(const char* icon, const char* tooltip, bool enabled = true) {
  WrapIfNeeded(ImGui::CalcTextSize(icon, nullptr, true).x +
               ImGui::GetStyle().FramePadding.x * 2.0f +
               ImGui::GetStyle().ItemSpacing.x);
  ImGui::BeginDisabled(!enabled);
  const bool clicked = ImGui::Button(icon);
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("%s", tooltip);
  ImGui::SameLine();
  return clicked;
}

// The toolbar's normal button: an icon, the command it runs, and a tooltip
// that carries the command's LIVE chord — "Fit view (F)" is generated, not
// typed. Enablement comes from the command's own gate, so the button and the
// key can never disagree about whether the action is available, and the
// palette agrees with both (docs/ui/keybindings.md).
//
// Every button on every toolbar goes through this. A new button without a
// command id fails the keys/every_toolbar_button_is_a_command GUI test.
// A command's button showing a glyph of the caller's choosing: for a toggle
// whose face says what the NEXT click does (the planes eye). Everything else
// is a CommandButton, which cannot name a glyph at all.
bool CommandButtonShowing(AppState& state, const char* icon, const char* id,
                          const char* tooltip, bool active = false) {
  if (active)
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
  const bool clicked = ToolButton(icon, WithChord(state, id, tooltip).c_str(),
                                  CommandEnabled(state, id));
  if (active)
    ImGui::PopStyleColor();
  if (clicked)
    RunCommand(state, id);
  return clicked;
}

// A command's button: the glyph is the command's own (ui/Icons.h), so it is
// the same here, in any flyout, and on the tree row of what the command made.
// `tbId` is the "###tb_*" id tests and agents address the button by.
bool CommandButton(AppState& state, const char* tbId, const char* id,
                   const char* tooltip, bool active = false) {
  return CommandButtonShowing(state,
                              (std::string(CommandIcon(id)) + tbId).c_str(), id,
                              tooltip, active);
}

void Divider() {
  ImGui::SameLine();
  // A divider that lands at the wrap point would open a row with a stray
  // separator, so it wraps too — and then the new row starts with a button.
  WrapIfNeeded(ImGui::CalcTextSize("|").x +
               ImGui::GetStyle().ItemSpacing.x * 2.0f);
  if (ImGui::GetCursorPosX() > ImGui::GetStyle().WindowPadding.x) {
    ImGui::TextDisabled("|");
    ImGui::SameLine();
  }
}

// The disclosure caret of a flyout group, hung off the tool button it
// belongs to. It used to be ICON_FA_CARET_DOWN in a button of its own, which
// made it the loudest thing on the sketch bar: the glyph is drawn at the ICON
// size (the tool icons' size) and the frame is a full tool-button frame, so a
// hint read as a second tool. Commercial CAD hangs a small unframed arrow
// off the icon instead.
//
// Sized off the FRAME, not the icon font: a caret must stay a fraction of the
// button it is attached to at any UI scale (Theme.cpp ScaleAllSizes), which a
// glyph cannot do. Frameless until pointed at, so the group reads as one
// tool with an affordance rather than two buttons.
bool FlyoutCaret() {
  const float h = ImGui::GetFrameHeight();
  const float w = std::floor(h * 0.45f);
  ImGui::SameLine(0.0f, 0.0f);
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const bool pressed = ImGui::InvisibleButton("###more", ImVec2(w, h));
  const bool hovered = ImGui::IsItemHovered();
  const bool held = ImGui::IsItemActive();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  if (hovered || held) {
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h),
                      ImGui::GetColorU32(held ? ImGuiCol_ButtonActive
                                              : ImGuiCol_ButtonHovered),
                      ImGui::GetStyle().FrameRounding);
  }
  // ~8 x 5 px at the default font, the size both references use.
  const float halfW = std::max(2.0f, ImGui::GetFontSize() * 0.25f);
  const float halfH = halfW * 0.62f;
  const ImVec2 c(p.x + w * 0.5f, p.y + h * 0.5f);
  dl->AddTriangleFilled(
      ImVec2(c.x - halfW, c.y - halfH), ImVec2(c.x + halfW, c.y - halfH),
      ImVec2(c.x, c.y + halfH),
      ImGui::GetColorU32(ImGuiCol_Text, hovered || held ? 1.0f : 0.6f));
  return pressed;
}

// The model-mode toolbar: create features, fit, planes.
// The Section tool button. Shared by the part and assembly toolbars — a
// section is a property of the VIEW, so it means the same thing on either,
// and one id (###tb_section) is what tests and agents address. Only one
// toolbar is drawn at a time, so the shared id is unambiguous.
void SectionToolButton(AppState& state) {
  CommandButton(state, "###tb_section", "view.section",
                "Section view (up to four cut planes at once)",
                state.sectionToolOpen);
}

// A flyout group of COMMANDS — the sketch bar's toolGroup, for a toolbar
// whose buttons run a command rather than arm a tool.
//
// Nine sheet-metal tools in a row made the part bar unreadable: the bar is
// what a person scans for the one thing they are after, and a workstream
// that adds nine buttons to it drowns the twenty that were already there.
// The group shows the one last used, and the caret opens the rest — so every
// tool is still one click from the bar, and the bar is still scannable.
//
// Each variant keeps its own "###tb_*" id, on the face when it is the one
// showing and on its row in the popup otherwise, because that id is what
// tests, the defaults gate and agents address.
struct CommandVariant {
  const char* tbId; // "###tb_*"
  const char* id;
  const char* label;
};

// Every command group drawn, in bar order, with where its face index lives.
struct GroupRecord {
  ToolbarGroup group;
  int* current = nullptr;
};
std::vector<GroupRecord>& GroupRecords() {
  static std::vector<GroupRecord> records;
  return records;
}

void CommandGroup(AppState& state, const char* groupId, int& current,
                  std::initializer_list<CommandVariant> variants) {
  const CommandVariant* v = variants.begin();
  const int n = static_cast<int>(variants.size());
  if (current < 0 || current >= n)
    current = 0;
  {
    std::vector<GroupRecord>& records = GroupRecords();
    if (std::none_of(records.begin(), records.end(), [&](const GroupRecord& r) {
          return r.group.id == groupId;
        })) {
      GroupRecord r;
      r.group.id = groupId;
      for (int i = 0; i < n; i++)
        r.group.tbIds.emplace_back(v[i].tbId);
      r.current = &current;
      records.push_back(std::move(r));
    }
  }
  ImGui::PushID(groupId);
  if (CommandButton(state, v[current].tbId, v[current].id, v[current].label))
    ; // the command ran; the face keeps showing it
  if (FlyoutCaret())
    ImGui::OpenPopup("variants");
  if (ImGui::BeginPopup("variants")) {
    for (int i = 0; i < n; i++) {
      // The row carries the "###tb_*" id, so it is addressable by the same
      // name the face button would have.
      const std::string item = std::string(CommandIcon(v[i].id)) + "   " +
                               WithChord(state, v[i].id, v[i].label) +
                               v[i].tbId;
      ImGui::BeginDisabled(!CommandEnabled(state, v[i].id));
      if (ImGui::Selectable(item.c_str(), i == current)) {
        current = i;
        RunCommand(state, v[i].id);
      }
      ImGui::EndDisabled();
    }
    ImGui::EndPopup();
  }
  ImGui::PopID();
  ImGui::SameLine();
}

} // namespace

std::vector<ToolbarGroup> ToolbarGroups() {
  std::vector<ToolbarGroup> out;
  for (const GroupRecord& r : GroupRecords())
    out.push_back(r.group);
  return out;
}

bool RevealToolbarButton(std::string_view tbId) {
  for (GroupRecord& r : GroupRecords())
    for (size_t i = 0; i < r.group.tbIds.size(); i++)
      if (r.group.tbIds[i] == tbId) {
        *r.current = static_cast<int>(i);
        return true;
      }
  return false;
}

namespace {
void DrawModelToolbar(AppState& state) {
  // Icon buttons carry a stable "###tb_*" id (hidden from the glyph label) so
  // the GUI/remote tests can address them regardless of the icon codepoint.
  // The tooltip's chord and the enable gate both come from the command.
  const auto btn = [&state](const char* tbId, const char* id, const char* tip) {
    CommandButton(state, tbId, id, tip);
  };

  btn("###tb_new_sketch", "part.new_sketch", "New Sketch");

  Divider();

  btn("###tb_box", "part.box", "Box");
  btn("###tb_sphere", "part.sphere", "Sphere");
  btn("###tb_cylinder", "part.cylinder", "Cylinder");
  // Brought in from elsewhere in the project.
  static int insertTool = 0;
  CommandGroup(
      state, "insert", insertTool,
      {{"###tb_derive", "part.derive",
        "Derive (a copy of another part, to draw on)"},
       {"###tb_template", "part.template",
        "Insert template (one of the project's saved feature templates)"},
       {"###tb_swept_volume", "part.swept_volume",
        "Swept volume (the space an assembly's moving parts pass through, "
        "to design against)"}});

  Divider();

  // Turn a FINISHED sketch into a solid. The same operations live in the
  // sketch toolbar for a sketch you are still editing; without these, closing
  // a sketch with the check mark left no way to extrude it at all.
  btn("###tb_extrude", "part.extrude",
      "Extrude a sketch (the selected one, else the last)");
  btn("###tb_revolve", "part.revolve",
      "Revolve a sketch (the selected one, else the last)");
  // Curve-driven features (curves-3d): the sweep/loft/pipe and the 3D curve
  // they consume. Each command gates on the references it needs.
  static int sweepTool = 0;
  CommandGroup(
      state, "sweep", sweepTool,
      {{"###tb_sweep", "part.sweep", "Sweep a profile along a path"},
       {"###tb_loft", "part.loft", "Loft through sections"},
       {"###tb_pipe", "part.pipe", "Pipe / tube along a path"},
       {"###tb_curve3d", "part.curve3d", "3D Curve (helix / fit-spline)"}});

  Divider();

  static int datumTool = 0;
  CommandGroup(state, "datum", datumTool,
               {{"###tb_datum_plane", "part.datum_plane", "Datum Plane"},
                {"###tb_datum_axis", "part.datum_axis", "Datum Axis"},
                {"###tb_frame", "part.frame",
                 "Datum Frame (a named origin + axes a mate anchors to)"}});

  Divider();

  // Body combinators (need existing bodies).
  btn("###tb_boolean", "part.boolean",
      "Boolean (union / subtract / intersect)");
  btn("###tb_mirror", "part.mirror", "Mirror a body");
  btn("###tb_pattern", "part.pattern", "Pattern (linear / circular)");

  Divider();

  // Edge / wall / detail ops on a body: the four reached for on most parts,
  // then the rest in a group.
  btn("###tb_fillet", "part.fillet", "Fillet edges");
  btn("###tb_chamfer", "part.chamfer", "Chamfer edges");
  btn("###tb_hole", "part.hole", "Hole: pick a flat face, click the centres");
  btn("###tb_hole_pattern", "part.hole_pattern",
      "Hole pattern: a joint's holes on a flat face or a Frame, and a Hole "
      "on them");
  btn("###tb_shell", "part.shell", "Shell (hollow a body; pick faces to open)");
  static int detailTool = 0;
  CommandGroup(
      state, "detail", detailTool,
      {{"###tb_rib", "part.rib", "Rib (thin web from an open sketch)"},
       {"###tb_draft", "part.draft", "Draft (taper faces for moulding)"},
       {"###tb_split", "part.split",
        "Split a body with a plane or one of its faces"},
       {"###tb_refine", "part.refine",
        "Refine (merge coplanar faces and boolean seams)"},
       {"###tb_convex_hull", "part.convex_hull",
        "Convex hull (envelope around selected bodies, sketches or frames)"}});

  Divider();

  // Machine elements: a whole functional shape grown on a picked face.
  static int elementTool = 0;
  CommandGroup(
      state, "elements", elementTool,
      {{"###tb_thread", "part.thread", "Thread (cosmetic; pick a cyl. face)"},
       {"###tb_worm", "part.worm", "Worm (pick a cylindrical blank's outside)"},
       {"###tb_worm_wheel", "part.worm_wheel",
        "Worm wheel (hobbed; pick a cylindrical blank's rim)"},
       {"###tb_cam_profile", "part.cam_profile",
        "Cam profile (a disc cam from a motion; pick the hub's outside)"},
       {"###tb_snap_hook", "part.snap_hook",
        "Snap hook (a cantilever latch; pick the flat face it grows from)"}});

  // Working from a scan or another import.
  static int scanTool = 0;
  CommandGroup(
      state, "scan", scanTool,
      {{"###tb_align", "part.align",
        "Align an import (floor, three points, principal axes, scale)"},
       {"###tb_fit_primitive", "part.fit",
        "Fit a plane, cylinder, cone, sphere or torus to a body from a "
        "point, kept as a datum (a scan's datums)"},
       {"###tb_cradle", "part.cradle",
        "Cradle (a holder shaped to a scan, which lifts in and out)"}});

  Divider();

  // Direct edit (docs/modeling/README.md#direct-edit): changing a body's
  // faces where they are, the way an imported part has to be changed.
  static int directTool = 0;
  CommandGroup(
      state, "direct", directTool,
      {{"###tb_delete_face", "part.delete_face",
        "Delete face (remove faces and heal the gap: a hole fills, a boss "
        "levels, a fillet gives back its edge)"},
       {"###tb_offset_face", "part.offset_face",
        "Offset face (move faces along their own normals)"},
       {"###tb_move_face", "part.move_face",
        "Move face (move a hole, boss or pocket rigidly)"},
       {"###tb_replace_face", "part.replace_face",
        "Replace face (put a face onto a plane or another face)"}});

  Divider();

  // Sheet metal, in one group: ten tools in a row is most of a toolbar.
  static int sheetTool = 0;
  CommandGroup(
      state, "sheet", sheetTool,
      {{"###tb_base_flange", "part.sheet_base_flange",
        "Base flange (a sheet part one gauge thick from a profile)"},
       {"###tb_edge_flange", "part.sheet_edge_flange",
        "Edge flange (bend a wall up from a straight edge)"},
       {"###tb_hem", "part.sheet_hem",
        "Hem (fold a panel edge right back on itself)"},
       {"###tb_jog", "part.sheet_jog",
        "Jog (step a panel up along a one-line sketch)"},
       {"###tb_fold", "part.sheet_fold",
        "Fold (turn the sheet on one side of a one-line sketch: a tab, a "
        "blank folded up)"},
       {"###tb_corner_relief", "part.sheet_corner_relief",
        "Corner relief (cut where two bends cross, so neither tears)"},
       {"###tb_normal_cut", "part.sheet_normal_cut",
        "Normal cut (through the sheet, square to it wherever it lands)"},
       {"###tb_flat_pattern", "part.sheet_flat_pattern",
        "Flat pattern (lay the sheet flat; the blank a shop cuts)"},
       {"###tb_unfold", "part.sheet_unfold",
        "Unfold (lay bends flat, to draw a cut across them)"},
       {"###tb_refold", "part.sheet_refold",
        "Refold (fold the last Unfold back up, carrying its cuts)"}});

  Divider();

  btn("###tb_fit", "view.fit", "Fit view");
  // An eye: a visibility toggle should look like one (it was a grid, one row
  // from Datum Plane's), and it shows what the NEXT click does, which the
  // command's one glyph cannot — hence CommandButtonShowing. Every icon
  // is loaded at one fixed advance (Theme.cpp, min and max alike), so
  // swapping the glyph cannot change the button width or re-wrap the row.
  const std::string planesIcon =
      std::string(state.showPlanes ? ICON_FA_EYE : ICON_FA_EYE_SLASH) +
      "###tb_planes";
  CommandButtonShowing(state, planesIcon.c_str(), "view.toggle_planes",
                       "Toggle planes");

  // Enter the FEM simulation workspace (needs a body to analyze).
  btn("###tb_simulation", "part.simulation", "Simulation (FEM stress study)");

#ifdef HAVE_CAM
  // CAM left the part bar (docs/cam/gui.md#making-a-job): a job
  // is made from the tab bar's "+" the way an assembly is, then given a
  // machine, a stock and parts. The one-click "machine this part" built a
  // job around one part, which is the shape of "cut this" and not of "set
  // up a job".
#endif

  SectionToolButton(state);

  // Measure tool (C3): a viewport mode — pick a face/edge for its own measure,
  // a second element for the distance. The button reflects the armed state,
  // snapshotted BEFORE the click toggles it (a live read would unbalance the
  // style stack and trip ImGui's PopStyleColor assert).
  CommandButton(state, "###tb_measure", "view.measure",
                "Measure (pick 1-2 faces/edges; Esc to exit)",
                state.measure.active);
  // How far the model is from a scan, beside Measure: a map on the scan and
  // the places past the tolerance. Disabled, it says why.
  {
    const std::string why = ScanCompareRefusal(state);
    const std::string tip =
        why.empty() ? "Compare to scan (how far a body is from a scan, as a "
                      "map on the scan)"
                    : "Compare to scan: " + why;
    CommandButton(state, "###tb_compare_scan", "part.compare_scan", tip.c_str(),
                  state.scanCompareTool.open);
  }

  Divider();

  // Offline path-traced still (KeyShot-style). Opens the render dialog — the
  // command records the request rather than calling OpenPopup, because the
  // same command runs from a key press outside any window (Commands.h).
  btn("###tb_render", "view.render", "Render a still (quick or path traced)");
  if (TakePopupRequest(state, "Render Still"))
    ImGui::OpenPopup("Render Still");
  DrawRenderModal(state);

  ImGui::NewLine();
}

namespace {
// The sketch's mode toggles (were the Sketch panel's checkboxes, U8a), in one
// flyout: three lit-or-not buttons were most of a row, and they are set once
// a session rather than reached for. The face carries a dot while any of
// them is off its default, so a mode left on (or off) still shows at a
// glance; the tooltip names every state, and each row is a check item with
// its command's chord, answering to the "###tb_sk_*" id it had as a button.
void SketchModesFlyout(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  // The defaults are a fresh session's; a slice starts every session off.
  const SketchEditState fresh{};
  const bool unusual =
      edit.autoConstrain != fresh.autoConstrain ||
      edit.showConstraintGlyphs != fresh.showConstraintGlyphs ||
      state.sketchSlice;
  const auto onOff = [](bool b) { return b ? "on" : "off"; };
  char tip[256];
  std::snprintf(tip, sizeof(tip),
                "Sketch modes: auto-constrain %s, constraint glyphs %s, "
                "slice %s",
                onOff(edit.autoConstrain), onOff(edit.showConstraintGlyphs),
                onOff(state.sketchSlice));
  const bool clicked = ToolButton(ICON_FA_TOGGLE_ON "###tb_sk_modes", tip);
  // The state dot list rows wear, in the accent, inside the face's corner:
  // a lit face reads as an armed tool, which this is not.
  edit.modesDot = unusual;
  if (unusual) {
    const ImVec2 pad = ImGui::GetStyle().FramePadding;
    const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
    DrawStateDot(ImGui::GetWindowDrawList(), lo,
                 ImVec2(hi.x - pad.x * 0.35f, hi.y - pad.y * 0.2f),
                 AccentColor(), ImGui::GetColorU32(ImGuiCol_Button));
  }
  if (clicked)
    ImGui::OpenPopup("sketch_modes");
  if (!ImGui::BeginPopup("sketch_modes"))
    return;
  const auto row = [&](const char* tbId, const char* id, const char* label,
                       bool on, const char* why) {
    const std::string item = std::string(CommandIcon(id)) + "   " +
                             WithChord(state, id, label) + tbId;
    const bool enabled = CommandEnabled(state, id);
    if (ImGui::MenuItem(item.c_str(), nullptr, on, enabled))
      RunCommand(state, id);
    if (why != nullptr &&
        ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", why);
  };
  row("###tb_sk_autocon", "sketch.toggle_autoconstrain", "Auto-constrain",
      edit.autoConstrain,
      "Snap and add constraints while drawing (hold Ctrl to place freely)");
  row("###tb_sk_glyphs", "sketch.toggle_glyphs", "Constraint glyphs",
      edit.showConstraintGlyphs, "Show constraint glyphs");
  // Slice at the sketch plane: what helps when the sketch is INSIDE existing
  // material, where there is no consuming feature for the automatic rollback
  // to stop before. Greyed with a reason rather than clicking to no effect.
  row("###tb_sk_slice", "sketch.toggle_slice", "Slice at the sketch plane",
      state.sketchSlice,
      (state.sketchSlice || CanSketchSlice(state))
          ? "Hide everything between the camera and the sketch"
          : "No clip plane free: all four section planes are in use");
  ImGui::EndPopup();
}
} // namespace

// The sketch-mode toolbar: draw tools, generative ops, and constraints — the
// icon ribbon that replaces the model tools while a sketch is being edited.
void DrawSketchModeToolbar(AppState& state) {
  SketchEditState& edit = state.sketchEdit;

  // Finish (accept) the sketch. Escape is a MODAL VERB, not a command — it
  // resolves against the armed tool, then the selection, then the session —
  // so it is deliberately not in the keymap and its hint stays a literal
  // (docs/ui/keybindings.md).
  const bool holeSession = IsHolePurpose(edit.purpose);
  if (ToolButton(ICON_FA_CHECK "###tb_sk_finish",
                 holeSession ? "Hole options (Enter) - Esc cancels the hole"
                             : "Finish sketch (Esc)")) {
    if (holeSession)
      BeginSketchHole(state); // the sketch session is torn down inside
    else
      edit = SketchEditState{};
    ImGui::NewLine(); // close the row we are abandoning
    return;           // `edit` is gone; nothing below may touch it this frame
  }
  Divider();

  // A draw/modify tool button: the command arms the tool, and the button
  // lights up while that tool is the armed one.
  // Every sketch button answers to "###tb_sk_<command>", as every other bar's
  // buttons answer to their ###tb_* id: an icon-only label left them
  // addressable by nothing a test could name.
  static constexpr const char* kSketchId = "###tb_sk_"; // + the command's name
  const auto skId = [](const char* command) {
    const std::string c = command;
    return kSketchId + c.substr(c.find('.') + 1);
  };
  auto toolBtn = [&](const char* id, const char* tip, SketchTool t) {
    CommandButton(state, skId(id).c_str(), id, tip, edit.tool == t);
  };
  // A flyout group: the face shows the last-picked variant —
  // click it to use that tool — and the caret opens a popup to switch which
  // variant the group holds. `current` persists the pick across frames. Each
  // VARIANT is its own command, so every one of them can carry a chord.
  struct ToolVariant {
    const char* id;
    const char* label;
    SketchTool tool;
  };
  auto toolGroup = [&](const char* id, int& current,
                       std::initializer_list<ToolVariant> variants) {
    const ToolVariant* v = variants.begin();
    const int n = static_cast<int>(variants.size());
    if (current < 0 || current >= n)
      current = 0;
    bool groupActive = false;
    for (int i = 0; i < n; i++)
      if (edit.tool == v[i].tool) {
        groupActive = true;
        current = i;
        break;
      }
    const std::string face =
        std::string(CommandIcon(v[current].id)) + kSketchId + id;
    // The face and its caret wrap as one, so a caret never opens a row.
    WrapIfNeeded(ImGui::CalcTextSize(face.c_str(), nullptr, true).x +
                 ImGui::GetStyle().FramePadding.x * 2.0f +
                 std::floor(ImGui::GetFrameHeight() * 0.45f) +
                 ImGui::GetStyle().ItemSpacing.x);
    ImGui::PushID(id);
    if (groupActive)
      ImGui::PushStyleColor(ImGuiCol_Button,
                            ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
    if (ImGui::Button(face.c_str()))
      RunCommand(state, v[current].id);
    if (groupActive)
      ImGui::PopStyleColor();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip(
          "%s", WithChord(state, v[current].id, v[current].label).c_str());
    if (FlyoutCaret())
      ImGui::OpenPopup("variants");
    if (ImGui::BeginPopup("variants")) {
      for (int i = 0; i < n; i++) {
        // Each row answers to its command's "###tb_sk_<command>", the id
        // the tool would have as a button of its own.
        const std::string item = std::string(CommandIcon(v[i].id)) + "   " +
                                 WithChord(state, v[i].id, v[i].label) +
                                 skId(v[i].id);
        if (ImGui::Selectable(item.c_str(), i == current)) {
          current = i;
          RunCommand(state, v[i].id);
        }
      }
      ImGui::EndPopup();
    }
    ImGui::PopID();
    ImGui::SameLine();
  };
  // Which variant each group currently holds (remembered across frames).
  static int circleVariant = 0;
  static int rectVariant = 0;
  static int arcVariant = 0;
  static int cutVariant = 0;
  static int lineVariant = 0;

  toolGroup("linegrp", lineVariant,
            {{"sketch.line", "Line", SketchTool::Line},
             {"sketch.line_midpoint", "Midpoint Line (its middle, then an end)",
              SketchTool::LineMidpoint}});
  toolGroup("circlegrp", circleVariant,
            {{"sketch.circle", "Circle", SketchTool::Circle},
             {"sketch.ellipse", "Ellipse", SketchTool::Ellipse}});
  toolGroup("rectgrp", rectVariant,
            {{"sketch.rectangle", "Rectangle", SketchTool::Rectangle},
             {"sketch.rectangle_center", "Centre Rectangle",
              SketchTool::RectangleCenter}});
  toolGroup(
      "arcgrp", arcVariant,
      {{"sketch.arc_3point", "3-Point Arc", SketchTool::ArcThreePoint},
       {"sketch.arc_center", "Centre Arc (centre, start, end)",
        SketchTool::Arc},
       {"sketch.ellipse_arc", "Elliptic Arc (centre, major, minor, start, end)",
        SketchTool::EllipseArc}});
  toolBtn("sketch.spline", "Spline", SketchTool::Spline);
  toolBtn("sketch.point", "Point", SketchTool::Point);
  toolBtn("sketch.text", "Text: click to place a label", SketchTool::Text);
  // Trim and Split both cut a curve where it crosses another; one takes the
  // piece away, the other keeps both.
  toolGroup("cutgrp", cutVariant,
            {{"sketch.trim", "Trim", SketchTool::Trim},
             {"sketch.split", "Split a curve", SketchTool::Split}});
  toolBtn("sketch.dimension", "Dimension", SketchTool::Dimension);
  Divider();
  toolBtn("sketch.mirror", "Mirror", SketchTool::Mirror);
  toolBtn("sketch.fillet", "Fillet a corner", SketchTool::Fillet);
  toolBtn("sketch.pattern", "Pattern", SketchTool::Pattern);
  toolBtn("sketch.offset", "Offset", SketchTool::Offset);
  toolBtn("sketch.project",
          "Project geometry — click a body edge/face -> live reference",
          SketchTool::Project);
  // Insert reference image (U8 polish): file dialog, then the fresh image's
  // session (opacity/calibrate/delete) opens in the Tool window. Editing
  // later: double-click the image's Operations row in the Model panel. Next
  // to Project: both bring something from outside the sketch into it.
  CommandButton(state, "###tb_sk_image", "sketch.image",
                "Insert reference image\xe2\x80\xa6");
  // Only for a sketch traced over a section: what the scan supports.
  if (SketchHasTraced(state))
    CommandButton(state, "###tb_sk_scan_relations", "sketch.scan_relations",
                  "Relations the scan supports: what the traced lines and "
                  "arcs nearly are, with the evidence");
  Divider();

  // Constraints act on the current selection (validated in
  // ApplySketchConstraint; an invalid combination just no-ops with a hint).
  auto conBtn = [&](const char* id, const char* tip) {
    CommandButton(state, skId(id).c_str(), id, tip);
  };
  // The everyday constraints stay visible; the rest live in the flyout below.
  conBtn("sketch.constraint_horizontal", "Horizontal");
  conBtn("sketch.constraint_vertical", "Vertical");
  conBtn("sketch.constraint_coincident", "Coincident");
  conBtn("sketch.constraint_parallel", "Parallel");
  conBtn("sketch.constraint_perpendicular", "Perpendicular");

  // "More constraints" flyout: the less-common relational constraints, one
  // click away. Always openable (so the menu is discoverable); each item
  // applies to the current selection and ApplySketchConstraint no-ops with a
  // hint if the combination doesn't fit. Dimensional constraints are NOT here —
  // the Dimension tool covers distance / radius / diameter / angle /
  // arc length. These are
  // the keymap's unbound-but-bindable rows: a constraint used once a month
  // gets a Preferences row rather than an invented mnemonic.
  if (ImGui::Button(ICON_FA_ELLIPSIS "###tb_sk_more_constraints"))
    ImGui::OpenPopup("more_constraints");
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("More constraints…");
  ImGui::SameLine();
  if (ImGui::BeginPopup("more_constraints")) {
    // Disabled without a selection, like the visible constraint buttons — a
    // Selectable that runs and silently does nothing is worse than one that
    // says it cannot.
    auto conItem = [&](const char* label, const char* id, const char* tip) {
      const bool enabled = CommandEnabled(state, id);
      ImGui::BeginDisabled(!enabled);
      if (ImGui::Selectable(WithChord(state, id, label).c_str()) && enabled)
        RunCommand(state, id);
      ImGui::EndDisabled();
      if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", tip);
    };
    conItem("Tangent", "sketch.constraint_tangent",
            "Tangent (line/curve + curve)");
    conItem("Curvature (G2)", "sketch.constraint_curvature",
            "Curvature continuity: tangent with equal curvature, where a "
            "spline meets a line, an arc or another spline end to end");
    conItem("Equal", "sketch.constraint_equal",
            "Equal size (2 curves, or 2 lines)");
    conItem("Concentric", "sketch.constraint_concentric",
            "Concentric (2 curves share a centre)");
    ImGui::Separator();
    conItem("Point on line", "sketch.constraint_point_on_line",
            "Point lies on a line (point + line)");
    conItem("Symmetric", "sketch.constraint_symmetric",
            "Symmetric (2 points + a line)");
    conItem("Midpoint", "sketch.constraint_midpoint",
            "Point at a line's midpoint (point + line)");
    conItem("Fix / pin", "sketch.constraint_fixed", "Pin a point in place");
    conItem("Collinear", "sketch.constraint_collinear", "Collinear (2 lines)");
    ImGui::EndPopup();
  }
  Divider();

  CommandButton(state, "###tb_sk_construction", "sketch.toggle_construction",
                "Construction — reference geometry, dashed");
  SketchModesFlyout(state);
  Divider();

  // Extrude/Revolve straight from the sketch (were panel buttons, U8a);
  // Finish already exits without a solid. BeginSketchHole tears down the
  // sketch session, so `edit` must not be touched after these run — every
  // one of them is the last thing this function does with it.
  CommandButton(state, "###tb_sk_extrude", "sketch.extrude",
                "Extrude the sketch");
  CommandButton(state, "###tb_sk_revolve", "sketch.revolve",
                "Revolve the sketch");
  CommandButton(state, "###tb_sk_hole", "sketch.hole",
                "Drill holes at the sketch's points");
  Divider();

  CommandButton(state, "###tb_sk_fit", "view.fit", "Fit view");
  ImGui::NewLine();
}

namespace {
// X to drop the next occurrence at: clear of everything already placed, by
// the shared rule (ui/Placement.h). Measured between the SHAPES, so the gap
// looks right whatever local origin each part models around.
double NextInsertX(AppState& state, uint64_t slotId, OccurrenceRef kind) {
  // A5: a slot is a part OR an assembly, and an assembly's span is its whole
  // flattened subtree. Resolving only parts meant a placed sub-assembly did
  // not count as occupied, so the next insert could land inside it.
  const auto spanOf = [&](uint64_t id, OccurrenceRef k, Span& out) {
    out = {1e30, -1e30};
    const auto addBox = [&](const glm::dvec3& bmin, const glm::dvec3& bmax) {
      out.lo = std::min(out.lo, bmin.x);
      out.hi = std::max(out.hi, bmax.x);
    };
    if (k == OccurrenceRef::Assembly) {
      const AssemblyDocument* sub = AssemblyDocById(state, id);
      if (sub == nullptr)
        return false;
      auto flat = assembly::Flatten(*sub, PartResolverFor(state),
                                    AssemblyResolverFor(state));
      if (!flat)
        return false;
      for (const assembly::FlatInstance& inst : *flat) {
        if (!inst.visible)
          continue;
        for (const Body& b : inst.part->GetBodies()) {
          glm::dvec3 bmin, bmax;
          BodyBounds(b, bmin, bmax);
          for (int c = 0; c < 8; c++) {
            const glm::dvec3 corner((c & 1) ? bmax.x : bmin.x,
                                    (c & 2) ? bmax.y : bmin.y,
                                    (c & 4) ? bmax.z : bmin.z);
            const glm::dvec3 w(inst.world * glm::dvec4(corner, 1.0));
            addBox(w, w);
          }
        }
      }
      return out.lo <= out.hi;
    }
    Document* doc = PartDocById(state, id);
    if (doc == nullptr || doc->GetBodies().empty())
      return false;
    for (const Body& b : doc->GetBodies()) {
      glm::dvec3 bmin, bmax;
      BodyBounds(b, bmin, bmax);
      addBox(bmin, bmax);
    }
    return out.lo <= out.hi;
  };
  std::vector<Span> taken;
  for (const Occurrence& o : state.assembly->GetOccurrences()) {
    Span s;
    if (spanOf(o.partId, o.refKind, s))
      taken.push_back({s.lo + o.position.x, s.hi + o.position.x});
  }
  Span incoming;
  if (!spanOf(slotId, kind, incoming))
    return 0.0;
  return ClearOffset(taken, incoming);
}
} // namespace

// The assembly-mode toolbar: mate-creation tools (A3). Shown when an assembly
// tab is active (no part document). Fit reuses FitCameraToDocument.
void DrawAssemblyToolbar(AppState& state) {
  // Insert: place an occurrence of a part OR of another assembly (A5). ONE
  // button, because "insert" is one intent — you know the NAME of what you
  // want, and making the user classify it first is backwards. Two labelled
  // sections rather than a submenu: a submenu costs a click and hides the
  // smaller group, which is usually the assemblies, and those are the more
  // consequential insert. Assemblies come first for the same reason, each
  // with the part count you are about to place.
  // The command records the request rather than calling OpenPopup, because
  // the same command runs from a key press outside any window (Commands.h).
  CommandButton(state, "###tb_insert", "assembly.insert",
                "Insert a part or sub-assembly (place an occurrence)");
  if (TakePopupRequest(state, "insert_occurrence"))
    ImGui::OpenPopup("insert_occurrence");
  if (ImGui::BeginPopup("insert_occurrence")) {
    const auto place = [&](const PartSlot& slot, OccurrenceRef kind) {
      SnapshotAssembly(state);
      Occurrence occ;
      occ.partId = slot.id;
      occ.refKind = kind;
      occ.name = slot.name;
      occ.fixed = state.assembly->OccurrenceCount() == 0; // first = anchor
      // Everything models around its own origin, so inserting two of them
      // buries the second inside the first — you had to drag them apart
      // before you could even see what you inserted. Park each new one clear
      // of what is already placed, along +X (mates move it anyway).
      occ.position.x = NextInsertX(state, slot.id, kind);
      const uint64_t id = state.assembly->AddOccurrence(occ);
      SelectOccurrence(state, id);
      SolveActiveAssembly(state);
    };

    // Which slot is the assembly being edited? It can never contain itself.
    uint64_t selfId = 0;
    for (const PartSlot& s : state.parts)
      if (s.kind == DocKind::Assembly &&
          AssemblyDocById(state, s.id) == state.assembly.get())
        selfId = s.id;

    bool anyAsm = false;
    for (const PartSlot& s : state.parts) {
      if (s.kind != DocKind::Assembly || s.id == selfId)
        continue;
      if (!anyAsm) {
        ImGui::TextDisabled("Assemblies");
        ImGui::Separator();
        anyAsm = true;
      }
      // A reference that would close a cycle is shown DISABLED with the
      // reason, not hidden: hiding it reads as the app forgetting the
      // assembly exists.
      std::string why;
      const bool cycles = assembly::WouldCycle(
          *state.assembly, selfId, s.id, OccurrenceRef::Assembly,
          AssemblyResolverFor(state), &why);
      int leaves = 0;
      if (const AssemblyDocument* sub = AssemblyDocById(state, s.id)) {
        auto flat = assembly::Flatten(*sub, PartResolverFor(state),
                                      AssemblyResolverFor(state));
        if (flat)
          leaves = static_cast<int>(flat->size());
      }
      const std::string label =
          s.name + "  (" + std::to_string(leaves) + " parts)";
      ImGui::BeginDisabled(cycles);
      if (ImGui::MenuItem(label.c_str()))
        place(s, OccurrenceRef::Assembly);
      ImGui::EndDisabled();
      if (cycles && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", why.c_str());
    }

    bool anyPart = false;
    for (const PartSlot& s : state.parts) {
      if (s.kind != DocKind::Part)
        continue;
      if (!anyPart) {
        if (anyAsm)
          ImGui::Spacing();
        ImGui::TextDisabled("Parts");
        ImGui::Separator();
        anyPart = true;
      }
      if (ImGui::MenuItem(s.name.c_str()))
        place(s, OccurrenceRef::Part);
    }
    if (!anyAsm && !anyPart)
      ImGui::TextDisabled("Nothing to insert yet — add a part first.");
    ImGui::EndPopup();
  }
  ImGui::SameLine();
  Divider();

  // Every button carries a stable "###tb_*" id like the model toolbar's, so
  // tests and scripted humans address them by name rather than by icon
  // codepoint (the assembly/drawing/simulation bars had none at all).
  auto mateBtn = [&](const char* tbId, const char* id, const char* tip,
                     MateType t) {
    CommandButton(state, tbId, id, tip,
                  state.mateTool.active && state.mateTool.type == t);
  };
  mateBtn("###tb_mate_fastened", "assembly.mate_fastened",
          "Fastened mate (rigid)", MateType::Fastened);
  mateBtn("###tb_mate_revolute", "assembly.mate_revolute",
          "Revolute mate (hinge)", MateType::Revolute);
  mateBtn("###tb_mate_slider", "assembly.mate_slider", "Slider mate",
          MateType::Slider);
  mateBtn("###tb_mate_cylindrical", "assembly.mate_cylindrical",
          "Cylindrical mate (spin + slide)", MateType::Cylindrical);
  mateBtn("###tb_mate_planar", "assembly.mate_planar",
          "Planar mate (slide in a plane)", MateType::Planar);
  mateBtn("###tb_mate_ball", "assembly.mate_ball", "Ball mate (free rotation)",
          MateType::Ball);
  // A part placed by its holes (docs/assemblies/README.md#pattern-mates).
  CommandButton(state, "###tb_mate_pattern", "assembly.mate_pattern",
                "Fasten by pattern (place a part by its holes: pick a hole "
                "pattern on each part)",
                PatternMateToolOpen(state));
  Divider();
  // A standard part is placed the way a mate is made: pick geometry, and the
  // numbers derive from it (docs/parts/README.md).
  CommandButton(state, "###tb_fastener", "assembly.fastener",
                "Fastener (pick a hole's rim; size and length derive)",
                state.fastenerTool.open);
  CommandButton(state, "###tb_bearing", "assembly.bearing",
                "Bearing (pick the shaft or bore; the size derives)",
                state.bearingTool.open);
  // What HOLDS two parts where no fastener does
  // (docs/assemblies/README.md#joints-and-attachment).
  CommandButton(state, "###tb_joint", "assembly.joint",
                "Joint (a weld, bond or clamp between two faces that touch)",
                state.jointTool.open);
  // A hose, cable or hard line between two ports
  // (docs/assemblies/routing.md#in-the-gui).
  CommandButton(state, "###tb_route", "assembly.route",
                "Route (drag from a port to another: a hose, cable or hard "
                "line, sized from the port's bore)",
                RouteToolOpen(state));
  // A hole cut where a route or a part passes through a panel
  // (docs/assemblies/routing.md#openings-in-the-gui).
  CommandButton(state, "###tb_opening", "assembly.opening",
                "Opening (pick a panel, then what passes through it: the "
                "hole is cut and follows it)",
                OpeningToolOpen(state));
  // A hole or a slot through the parts where they stand, the parts left as
  // designed (docs/assemblies/README.md#assembly-cuts-in-the-gui).
  CommandButton(state, "###tb_asm_cut", "assembly.cut",
                "Cut (click a face: a hole or a slot through the parts, made "
                "in the assembly only)",
                AssemblyCutToolOpen(state));
  // One occurrence riding on another where it stands, or seated on a hole
  // (docs/assemblies/README.md#attaching-in-the-gui).
  CommandButton(state, "###tb_asm_attach", "assembly.attach",
                "Attach (the selected part rides on the one clicked next: "
                "where it stands, on two faces or on the hole under it)",
                AttachToolOpen(state));
  Divider();
  // The two viewport modes. They open the floating tool window rather than a
  // panel section, so they belong on the bar with the other tools that do
  // (docs/ui/panels.md#assembly-tab-the-model-panel).
  CommandButton(state, "###tb_asm_explode", "assembly.explode",
                "Exploded view (slide the parts apart)", state.explodeToolOpen);
  CommandButton(state, "###tb_asm_motion", "assembly.motion",
                "Motion study (drive a mate and scrub the mechanism)",
                state.motionToolOpen);
  CommandButton(state, "###tb_asm_simulation", "assembly.simulation",
                "Simulation (mesh one occurrence, clamp it where the others "
                "touch)",
                false);
  CommandButton(state, "###tb_asm_bom", "assembly.bom",
                "Bill of materials (parts, quantities, materials, mass)",
                state.bomWindowOpen);

  Divider();
  CommandButton(state, "###tb_asm_fit", "view.fit", "Fit view");
  const std::string refIcon =
      std::string(state.showReferenceGeometry ? ICON_FA_EYE
                                              : ICON_FA_EYE_SLASH) +
      "###tb_asm_reference_geometry";
  CommandButtonShowing(state, refIcon.c_str(), "view.toggle_reference_geometry",
                       "Show / hide reference geometry");

  // Measure across the assembly: same tool as the part tab — picks carry
  // their occurrence, so distances span occurrences in world space. Snapshot
  // the armed state so the toggling click can't unbalance the style stack (see
  // the model-toolbar measure button).
  SectionToolButton(state);

  CommandButton(state, "###tb_asm_measure", "view.measure",
                "Measure (pick 1-2 faces/edges; Esc to exit)",
                state.measure.active);

  Divider();

  // Offline path-traced still, same as the part tab. SyncRayTracingScene has
  // walked assembly occurrences at their solved placements since the RT work
  // landed; only the buttons and the RPC guard said otherwise, so an assembly
  // could be modelled, mated and exploded but never rendered.
  CommandButton(state, "###tb_asm_render", "view.render",
                "Render a still (quick or path traced)");
  if (TakePopupRequest(state, "Render Still"))
    ImGui::OpenPopup("Render Still");
  DrawRenderModal(state);

  if (state.mateTool.active && !state.mateTool.message.empty()) {
    ImGui::SameLine();
    ImGui::TextDisabled("%s", state.mateTool.message.c_str());
  }
  if (state.mateTool.active && state.mateTool.hasHover &&
      state.mateTool.previewMateId == 0) {
    const bool edgeSnap = state.mateTool.hover.anchor.snapEdge.IsSet();
    ImGui::SameLine();
    ImGui::TextColored(edgeSnap ? ImVec4(1.0f, 0.78f, 0.22f, 1.0f)
                                : ImVec4(0.82f, 0.82f, 0.60f, 1.0f),
                       "%s",
                       !edgeSnap                          ? "Snap: face center"
                       : state.mateTool.hoverSnapIsCorner ? "Snap: corner"
                       : state.mateTool.hoverSnapIsMidpoint
                           ? "Snap: edge midpoint"
                           : "Snap: hole center");
  }
  ImGui::NewLine();
}

// The simulation-mode toolbar: boundary-condition tools, run, exit — replaces
// the model tools while a FEM study is being set up.
// A simulation command's button: CommandButton, with the reason it is off
// in its tooltip (SimCommandRefusal) -- "a tool that cannot apply yet is
// disabled with its reason on hover"
// (docs/ui/panels.md#the-simulation-toolbar).
std::string SimTip(AppState& state, const char* id, const char* tip) {
  const std::string why = SimCommandRefusal(state, id);
  return WithChord(state, id, tip) + (why.empty() ? "" : "\n" + why);
}

bool SimButton(AppState& state, const char* tbId, const char* id,
               const char* tip, bool active = false) {
  if (active)
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
  const bool clicked =
      ToolButton((std::string(CommandIcon(id)) + tbId).c_str(),
                 SimTip(state, id, tip).c_str(), CommandEnabled(state, id));
  if (active)
    ImGui::PopStyleColor();
  if (clicked)
    RunCommand(state, id);
  return clicked;
}

// A drop-down of simulation commands showing the last one used -- the
// supports, the loads, the kinds of study. The face shows the last used
// that can act now (a thermal study's group shows Temperature, not a greyed
// Fixed); the caret lists every one, each disabled with its reason. Each
// keeps its "###tb_*" id, on the face or on its row.
void SimGroup(AppState& state, const char* groupId, int& current,
              std::initializer_list<CommandVariant> variants,
              SimulationState::Tool armed = SimulationState::Tool::None) {
  const CommandVariant* v = variants.begin();
  const int n = static_cast<int>(variants.size());
  if (current < 0 || current >= n)
    current = 0;
  if (!CommandEnabled(state, v[current].id))
    for (int i = 0; i < n; i++)
      if (CommandEnabled(state, v[i].id)) {
        current = i;
        break;
      }
  // The armed tool shows on the face, lit, whichever group armed it.
  for (int i = 0; i < n; i++)
    if (armed != SimulationState::Tool::None &&
        SimCommandTool(v[i].id) == armed)
      current = i;
  ImGui::PushID(groupId);
  const bool lit = armed != SimulationState::Tool::None &&
                   SimCommandTool(v[current].id) == armed;
  SimButton(state, v[current].tbId, v[current].id, v[current].label, lit);
  if (FlyoutCaret())
    ImGui::OpenPopup("variants");
  if (ImGui::BeginPopup("variants")) {
    for (int i = 0; i < n; i++) {
      const std::string item = std::string(CommandIcon(v[i].id)) + "   " +
                               WithChord(state, v[i].id, v[i].label) +
                               v[i].tbId;
      const std::string why = SimCommandRefusal(state, v[i].id);
      ImGui::BeginDisabled(!why.empty());
      if (ImGui::Selectable(item.c_str(), i == current)) {
        current = i;
        RunCommand(state, v[i].id);
      }
      ImGui::EndDisabled();
      if (!why.empty() &&
          ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", why.c_str());
    }
    ImGui::EndPopup();
  }
  ImGui::PopID();
  ImGui::SameLine();
}

// Clear stored meshes and results, asked first: what it drops is not undone
// (it is derived, and rebuilt by the next run).
void DrawClearStorageModal(AppState& state) {
  constexpr const char* kTitle = "Clear stored meshes and results";
  ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 26.0f, 0),
                           ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(kTitle, nullptr,
                              ImGuiWindowFlags_AlwaysAutoResize))
    return;
  const SimStorage stored = SimStorageOf(state);
  // What goes, and what it takes on disk with the project: the reason a
  // person clears it.
  const SimStoredBytes& bytes = SimStoredBytesOf(state);
  size_t resultBytes = 0, meshBytes = 0;
  for (const auto& [id, n] : bytes.results)
    resultBytes += n;
  for (const auto& [key, n] : bytes.meshes)
    meshBytes += n;
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 25.0f);
  ImGui::Text("%zu stored result%s (%s) and %zu mesh%s (%s) of this "
              "simulation.",
              stored.results, stored.results == 1 ? "" : "s",
              ByteSize(resultBytes).c_str(), stored.meshes,
              stored.meshes == 1 ? "" : "es", ByteSize(meshBytes).c_str());
  ImGui::TextDisabled("The studies stay; each is meshed and solved again on "
                      "its next run. This is not undone.");
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  if (ImGui::Button("Clear###sim_clear_storage_ok", ImVec2(120, 0))) {
    ClearSimStorage(state);
    ImGui::CloseCurrentPopup();
  }
  ImGui::SameLine();
  if (ImGui::Button("Cancel###sim_clear_storage_cancel", ImVec2(120, 0)) ||
      ImGui::IsKeyPressed(ImGuiKey_Escape))
    ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
}

// The simulation tab's toolbar (docs/ui/panels.md#the-simulation-toolbar):
// every tool, left to right in the order the work goes -- the study, its
// mesh, its supports and loads, check and run, what the result shows -- and
// the tree holds none of them.
void DrawSimulationToolbar(AppState& state) {
  SimulationState& sim = state.simulation;

  static int studyKind = 0;
  SimGroup(state, "sim_study", studyKind,
           {{"###tb_sim_add_static", "sim.add_static",
             "Add a static study (stress and deflection under load)"},
            {"###tb_sim_add_modal", "sim.add_modal",
             "Add a modal study (natural frequencies)"},
            {"###tb_sim_add_buckling", "sim.add_buckling",
             "Add a buckling study (the load factor it buckles at)"},
            {"###tb_sim_add_thermal", "sim.add_thermal",
             "Add a thermal study (steady temperatures)"},
            {"###tb_sim_add_topology", "sim.add_topology",
             "Add a topology study (the shape that carries the load)"}});

  Divider();

  // The geometry the analysis sees (docs/simulation/README.md
  // #the-geometry-step), before it is meshed.
  SimButton(state, "###tb_sim_suppress", "sim.suppress",
            "Suppress for the analysis (click a face: the feature that made "
            "it, a hole or a logo, leaves the analysis; the part keeps it)",
            sim.tool == SimulationState::Tool::Suppress);
  SimButton(state, "###tb_sim_symmetry", "sim.symmetry",
            "Symmetry plane (click a flat face, or choose a datum: the "
            "analysis is cut on it, a roller on the cut)",
            sim.tool == SimulationState::Tool::Symmetry);
  SimButton(state, "###tb_sim_refine", "sim.refine",
            "Refine (click a face: smaller elements there, in the "
            "simulation's mesh)",
            sim.tool == SimulationState::Tool::Refine);
  SimButton(state, "###tb_sim_shell", "sim.shell",
            "Shell (click one side of a thin wall: the body is solved as "
            "shells on it, the wall measured across the face or typed)",
            sim.tool == SimulationState::Tool::Shell);
  SimButton(state, "###tb_sim_mesh", "sim.mesh",
            "Mesh the study and draw its elements (Run meshes by itself; "
            "this is for looking first)");

  Divider();

  static int support = 0, load = 0;
  SimGroup(state, "sim_supports", support,
           {{"###tb_sim_fixed", "sim.fixed", "Fixed support (click a face)"},
            {"###tb_sim_pin", "sim.pin",
             "Pin (click a bore or a shaft; free to turn)"},
            {"###tb_sim_contact", "sim.contact",
             "Contact (click a flat face: it rests on the ground)"},
            {"###tb_sim_roller", "sim.roller",
             "Roller (click a face: held along its normal)"},
            {"###tb_sim_held", "sim.held",
             "Held directions (click a face: the ticked axes held)"},
            {"###tb_sim_cylindrical", "sim.cylindrical",
             "Cylindrical support (click a bore or a shaft)"},
            {"###tb_sim_temperature", "sim.temperature",
             "Temperature (click a face: held at it)"},
            {"###tb_sim_convection", "sim.convection",
             "Convection (click a face: cooled by a fluid)"}},
           sim.tool);
  SimGroup(
      state, "sim_loads", load,
      {{"###tb_sim_force", "sim.force", "Force (click a face)"},
       {"###tb_sim_pressure", "sim.pressure", "Pressure (click a face)"},
       {"###tb_sim_torque", "sim.torque", "Torque (click the face it turns)"},
       {"###tb_sim_remote", "sim.remote",
        "Remote load (a force at a point, carried by the face clicked)"},
       {"###tb_sim_bearing", "sim.bearing",
        "Bearing load (click a bore or a shaft: a force pressed on the half "
        "it pushes, as a pin or a shaft in it does)"},
       {"###tb_sim_heat_flux", "sim.heat_flux",
        "Heat flux (click a face: heat into it)"},
       {"###tb_sim_heat_source", "sim.heat_source",
        "Heat source (click a face of the body that makes it)"}},
      sim.tool);
  SimButton(state, "###tb_sim_add_case", "sim.add_case",
            "Add a load case (each case is solved on its own)");
  // Only on a topology study, as the rotary verbs are only on a machine
  // with the axis: a button for a kind of study you do not have is a
  // question with no answer.
  if (const StudyHost host = StudyHostOf(state))
    if (const fem::Study* s = host.Find(sim.activeStudyId);
        s != nullptr && s->type == fem::AnalysisType::Topology)
      SimButton(state, "###tb_sim_keep", "sim.keep",
                "Keep a face solid (click it; the optimizer leaves it)",
                sim.tool == SimulationState::Tool::Keep);

  Divider();

  SimButton(state, "###tb_sim_check", "sim.check",
            "Check the study: everything a run would refuse",
            sim.focus.kind == SimulationState::Focus::Kind::Check);
  SimButton(state, "###tb_sim_run", "sim.run",
            "Run the study (mesh + solve); Shift+click computes again what a "
            "stored result would answer");

  Divider();

  SimButton(state, "###tb_sim_result", "sim.result",
            "Result: the field shown, its range and the numbers",
            sim.focus.kind == SimulationState::Focus::Kind::Result);
  SimButton(state, "###tb_sim_probe", "sim.probe",
            "Probe: hover a face for its stress, click to pin it",
            sim.tool == SimulationState::Tool::Probe);
  SimButton(state, "###tb_sim_export_vtu", "sim.export_vtu",
            "Export the result as VTU (ParaView or another post-processor)");
  SimButton(state, "###tb_sim_labels", "sim.toggle_labels",
            "Labels: each support's and load's value in the viewport",
            sim.showLabels);
  SimButton(state, "###tb_sim_clear_storage", "sim.clear_storage",
            "Clear stored meshes and results (rebuilt on the next run)");
  if (TakePopupRequest(state, "Clear stored meshes and results"))
    ImGui::OpenPopup("Clear stored meshes and results");
  DrawClearStorageModal(state);

  Divider();
  CommandButton(state, "###tb_sim_fit", "view.fit", "Fit view");
  CommandButton(state, "###tb_sim_measure", "view.measure", "Measure",
                state.measure.active);
  // No Exit: a simulation is a tab, left as any tab is (another tab, or its
  // subject row's Open in the tree).
  ImGui::NewLine();
}

} // namespace

// The drawing-mode toolbar: add a projected view of a part/assembly (the
// "add part" of a sheet), re-project, the dimension tools, fit, export.
void DrawDrawingToolbar(AppState& state) {
  // Add view: the tool window with the source, configuration, orientation
  // and scale -- the sheet equivalent of inserting a part.
  CommandButton(state, "###tb_dwg_add_view", "drawing.add_view",
                "Add view (project a part/assembly)", state.drawingAddViewOpen);
  CommandButton(state, "###tb_dwg_detail", "drawing.detail",
                "Detail view (press on a view, drag out the circle)",
                state.detailTool.active);
  ImGui::SameLine();
  Divider();

  CommandButton(state, "###tb_dwg_update", "drawing.update",
                "Update views (re-project)");

  Divider();

  // Dimension tools: arm state.dimTool; the sheet then picks projected refs.
  auto dimBtn = [&](const char* tbId, const char* id, const char* tip,
                    DrawingDimKind k) {
    CommandButton(state, tbId, id, tip,
                  state.dimTool.active && state.dimTool.kind == k);
  };
  dimBtn("###tb_dwg_dist", "drawing.dim_distance", "Distance dimension",
         DrawingDimKind::Distance);
  dimBtn("###tb_dwg_distx", "drawing.dim_distance_x", "Horizontal (X) distance",
         DrawingDimKind::DistanceX);
  dimBtn("###tb_dwg_disty", "drawing.dim_distance_y", "Vertical (Y) distance",
         DrawingDimKind::DistanceY);
  dimBtn("###tb_dwg_radius", "drawing.dim_radius", "Radius dimension",
         DrawingDimKind::Radius);
  dimBtn("###tb_dwg_diameter", "drawing.dim_diameter", "Diameter dimension",
         DrawingDimKind::Diameter);
  dimBtn("###tb_dwg_angle", "drawing.dim_angle", "Angle dimension",
         DrawingDimKind::Angle);
  dimBtn("###tb_dwg_hole_callout", "drawing.dim_hole_callout",
         "Hole callout (pick a drilled hole's circle)",
         DrawingDimKind::HoleCallout);
  dimBtn("###tb_dwg_pattern_callout", "drawing.dim_pattern_callout",
         "Pattern callout (pick 2+ circles, Enter finishes)",
         DrawingDimKind::PatternCallout);
  // Part note: it existed only as a button in the docked panel.
  dimBtn("###tb_dwg_part_note", "drawing.dim_part_note",
         "Part note (pick a fastener or a part to label)",
         DrawingDimKind::FastenerCallout);

  Divider();

  // Annotations: a frame on a feature or under a dimension, a datum feature,
  // and the balloons of an assembly view's parts list.
  using NoteKind = AppState::DrawingNoteTool::Kind;
  CommandButton(state, "###tb_dwg_fcf", "drawing.fcf",
                "Feature control frame (pick an edge or a dimension)",
                state.drawingNoteTool.kind == NoteKind::Fcf);
  CommandButton(state, "###tb_dwg_datum", "drawing.datum",
                "Datum feature (pick an edge)",
                state.drawingNoteTool.kind == NoteKind::Datum);
  CommandButton(state, "###tb_dwg_balloons", "drawing.balloons",
                "Lay out balloons (one per parts-list row, none crossing)");

  Divider();

  // `view.fit` knows a drawing tab has a sheet scale rather than a camera.
  CommandButton(state, "###tb_dwg_fit", "view.fit", "Fit sheet");
  // Export needs a native save dialog; without one (bare session, container)
  // the click used to do nothing at all. Say so on the button instead.
  CommandButton(state, "###tb_dwg_export", "drawing.export",
                FileDialogsAvailable()
                    ? "Export drawing (SVG / PDF)"
                    : "Export needs a system file dialog (unavailable here) - "
                      "use export_drawing over the script API");

  if (state.dimTool.active) {
    ImGui::SameLine();
    const int picked = static_cast<int>(state.dimTool.refs.size());
    if (state.dimTool.kind == DrawingDimKind::PatternCallout) {
      ImGui::TextDisabled("pick circles (%d so far) - Enter finishes, Esc "
                          "cancels",
                          picked);
    } else {
      const bool one = state.dimTool.kind == DrawingDimKind::Radius ||
                       state.dimTool.kind == DrawingDimKind::Diameter ||
                       state.dimTool.kind == DrawingDimKind::HoleCallout;
      ImGui::TextDisabled("pick edge %d of %d (Esc to cancel)", picked + 1,
                          one ? 1 : 2);
    }
  }
  ImGui::NewLine();
}

// The JOB toolbar: the CAM verbs, one button each, the way the part bar has
// one button per feature (docs/cam/gui.md#the-job-toolbar). A job
// tab used to draw the PART bar -- thirty modelling tools, every one of them
// disabled, and the way into CAM a floating window listing the verbs. The
// verbs ARE the tools of this document kind; this is where a person looks
// for them. Each one is a command, so the keys, the palette and the tooltips
// agree with the bar (keys/registry_is_one_to_one).
//
// Ids are "###tb_job_*" so a test or an agent addresses the verb, not the
// glyph. `job_tab_has_its_own_toolbar` asserts the row FITS and that no two
// wear one glyph, the way the part bar's tests do.
void DrawJobToolbar(AppState& state) {
  const auto btn = [&state](const char* tbId, const char* id, const char* tip,
                            bool active = false) {
    CommandButton(state, tbId, id, tip, active);
  };
  const bool armed = state.slotPick.featureId == kCamToolSlot;
  const auto armedFor = [&](PickSlot slot) {
    return armed && state.slotPick.slot == static_cast<int>(slot);
  };

  // Set up: Z zero first, and loudly, because it is the number that breaks
  // tools; then how the part is clamped.
  btn("###tb_job_top_face", "job.top_face",
      "Pick the top face: Z zero for the job (also lays the part flat on it)",
      armedFor(PickSlot::CamTopFace));
  btn("###tb_job_lay_face_up", "job.lay_face_up",
      "Lay a face up: clamp the part with this face towards the spindle",
      armedFor(PickSlot::CamLayFaceUp));
  // Only on a machine that has the axis -- the command's gate says so, and a
  // disabled button for an axis you do not own is a question with no answer.
#ifdef HAVE_CAM
  if (const cam::Setup* setup = ActiveCamSetup(state);
      setup != nullptr && setup->machine.hasRotaryAxis)
    btn("###tb_job_index_face", "job.index_face",
        "Turn a face up: index the rotary table so this face points at the "
        "spindle",
        armedFor(PickSlot::CamIndexFace));
#endif
  btn("###tb_job_spindle", "job.look_down_spindle",
      "Look down the spindle: the plan view of this setup, framed on the "
      "stock");

  Divider();

  // Machine it: each verb is one click on the model. The lit one is armed.
  btn("###tb_job_pocket", "job.pocket", "Clear a pocket: click its floor",
      armedFor(PickSlot::CamPocketFloor));
  btn("###tb_job_profile", "job.profile",
      "Cut it out: click the wall to follow",
      armedFor(PickSlot::CamProfileOutline));
  btn("###tb_job_drill", "job.drill", "Drill a hole: click inside it",
      armedFor(PickSlot::CamDrillHole));
  btn("###tb_job_edge", "job.edge",
      "Break an edge: click the wall whose top edge to round or chamfer",
      armedFor(PickSlot::CamEdgeWall));
  btn("###tb_job_engrave", "job.engrave",
      "Engrave: click a label or a curve drawn on the part (a V-bit)",
      armedFor(PickSlot::CamEngraveCurve));
  btn("###tb_job_whole", "job.whole", "Cut out the whole part (no pick)");
  btn("###tb_job_face", "job.face",
      "Face the top: skim the material above the part (no pick)");

  Divider();

  // Rough, finish, clean up (docs/cam/gui.md#the-job-toolbar,
  // docs/cam/operations.md#rough-a-surface-and-rest-machining): a curved or
  // tilted face, which every verb above refuses, and -- with a 4th axis -- the
  // whole part turned.
  btn("###tb_job_surface_rough", "job.surface_rough",
      "Rough a surface: the stock down to a curved part in layers, leaving a "
      "skin (no pick)");
  btn("###tb_job_surface", "job.surface",
      "Finish a surface: click it, curved or sloped (rough it out first)",
      state.camVerb == AppState::CamVerb::Surface &&
          armedFor(PickSlot::CamSurfaceRegion));
  btn("###tb_job_walls", "job.walls",
      "Finish walls: click the surface, lapped at constant depths (for steep "
      "walls)",
      state.camVerb == AppState::CamVerb::Walls &&
          armedFor(PickSlot::CamSurfaceRegion));
#ifdef HAVE_CAM
  if (const cam::Setup* setup = ActiveCamSetup(state);
      setup != nullptr && setup->machine.hasRotaryAxis) {
    btn("###tb_job_rotary_rough", "job.rotary_rough",
        "Rough on the rotary: the blank down to the part in layers, leaving a "
        "skin (no pick)");
    btn("###tb_job_rotary_finish", "job.rotary_finish",
        "Finish on the rotary: the whole part, turned under a ball nose (no "
        "pick; the pattern is in its settings)");
  }
#endif
  btn("###tb_job_rest", "job.rest",
      "Clean up what's left: a smaller ball, only where the last finish's "
      "could not reach (no pick)");

  Divider();

  btn("###tb_job_generate", "job.generate",
      "Generate every toolpath and verify the job");
  btn("###tb_job_simulate", "job.simulate",
      "Simulate the cut: play the posted file against the stock",
      state.camPlaybackOpen);

  Divider();

  btn("###tb_job_fit", "view.fit", "Fit view");
  CommandButton(state, "###tb_job_measure", "view.measure", "Measure",
                state.measure.active);
  ImGui::NewLine();
}

void DrawToolbar(AppState& state) {
  if (state.sketchEdit.IsEditing())
    DrawSketchModeToolbar(state);
  else if (state.simulation.IsActive())
    DrawSimulationToolbar(state);
  else if (state.assembly)
    DrawAssemblyToolbar(state);
  else if (state.drawing)
    DrawDrawingToolbar(state);
  else if (state.job)
    DrawJobToolbar(state);
  else
    DrawModelToolbar(state);
}

} // namespace ui
