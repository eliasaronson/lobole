// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The Source section of a part's Variables panel
// (docs/assemblies/README.md#part-sources): bought from a vendor, made by a
// process, or unsourced -- and, for a made part, what makes it as found in
// the project. Beside Print process, the other "how is this part made"
// declaration.

#include "ui/PartSources.h"

#include "core/Command.h"
#include "core/Document.h"
#include "ui/AppState.h"
#include "ui/ExprInput.h"   // ExprInputDouble
#include "ui/PanelLayout.h" // LeftLabel
#include "ui/TextFit.h"     // TextDisabledWrapped
#include "ui/Widgets.h"     // SectionHeader

#include <imgui.h>

#include <cstdio>
#include <memory>
#include <string>

namespace ui {

namespace {

// A text field over a std::string, committed as it is typed (the draft is
// not the document until Apply).
void TextField(const char* label, const char* id, std::string& value) {
  LeftLabel(label);
  char buf[256];
  std::snprintf(buf, sizeof buf, "%s", value.c_str());
  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::InputText(id, buf, sizeof buf))
    value = buf;
}

} // namespace

void DrawPartSourceSection(AppState& state) {
  if (state.document == nullptr)
    return;
  Document& doc = *state.document;
  const partsource::Source& have = doc.PartSource();
  if (!SectionHeader("Source", -1, have.IsSet() || doc.IsReference()))
    return;
  bool isRef = doc.IsReference();
  if (ImGui::Checkbox("Reference part###part_reference", &isRef) &&
      state.commands != nullptr)
    state.commands->Execute(std::make_unique<SetPartReferenceCommand>(isRef),
                            doc);
  ImGui::SetItemTooltip(
      "Exclude this part from the BOM, sourcing checks, mass, clash, "
      "attachment, exports and stills; draw it translucent with its Frames "
      "in assembly viewports");
  if (doc.IsReference())
    TextDisabledWrapped(
        "Reference part: omitted from the BOM and sourcing checks.");
  // What is being typed for a bought part: the vendor and the part number
  // are both needed before it can be declared, so the fields fill a draft
  // and Apply declares it. Re-read whenever the part or its source changes
  // under it (another tab, an undo, an RPC).
  static uint64_t draftFor = 0;
  static partsource::Source synced, draft;
  if (draftFor != doc.InstanceId() || !(synced == have)) {
    draftFor = doc.InstanceId();
    synced = have;
    draft = have;
  }
  const auto set = [&](const partsource::Source& next) {
    if (state.commands != nullptr && !(have == next))
      state.commands->Execute(std::make_unique<SetPartSourceCommand>(next),
                              doc);
    draft = next;
  };

  std::string current = "Unsourced";
  if (draft.kind == partsource::Kind::Bought)
    current = "Bought";
  else if (draft.kind == partsource::Kind::Made)
    current = std::string("Made: ") + partsource::ProcessName(draft.process);
  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::BeginCombo("###source_kind", current.c_str())) {
    if (ImGui::Selectable("Unsourced###source_unsourced",
                          draft.kind == partsource::Kind::Unsourced))
      set(partsource::Source{});
    if (ImGui::Selectable("Bought###source_bought",
                          draft.kind == partsource::Kind::Bought) &&
        draft.kind != partsource::Kind::Bought) {
      // A draft until it names a vendor and a part number.
      draft = partsource::Source{};
      draft.kind = partsource::Kind::Bought;
    }
    ImGui::Separator();
    // Only the processes the list carries: the picker cannot choose what
    // set_part_source would refuse.
    for (const char* name : partsource::kProcessNames) {
      partsource::Process p{};
      if (!partsource::ProcessFromString(name, p))
        continue;
      const bool on =
          draft.kind == partsource::Kind::Made && draft.process == p;
      const std::string label =
          std::string("Made: ") + name + "###source_made_" + name;
      if (ImGui::Selectable(label.c_str(), on) && !on) {
        partsource::Source next;
        next.kind = partsource::Kind::Made;
        next.process = p;
        set(next);
      }
    }
    ImGui::EndCombo();
  }

  std::string standard, designation;
  const bool isStandard = StandardOf(&doc, standard, designation);
  if (draft.kind == partsource::Kind::Unsourced) {
    if (isStandard)
      TextDisabledWrapped("Bought as a standard part: " + designation +
                          ". Declare it bought to name a vendor.");
    else
      TextDisabledWrapped("Say whether it is bought or made: an unsourced "
                          "part fails check_sources.");
    return;
  }
  if (draft.kind == partsource::Kind::Bought) {
    TextField("Vendor", "###source_vendor", draft.vendor);
    TextField("Part number", "###source_part_number", draft.partNumber);
    TextField("URL", "###source_url", draft.url);
    LeftLabel("Catalogue g");
    double mass = draft.catalogueMassG.value_or(0.0);
    ImGui::SetNextItemWidth(-1.0f);
    if (ExprInputDouble(state, "###source_mass", &mass, "%.4g"))
      draft.catalogueMassG =
          mass > 0.0 ? std::optional<double>(mass) : std::nullopt;
    ImGui::SetItemTooltip("What the catalogue says one weighs; 0 = not "
                          "given. check_sources holds the model to it.");
    const std::string why = partsource::Refusal(draft);
    ImGui::BeginDisabled(!why.empty() || draft == have);
    if (ImGui::Button("Apply###source_apply"))
      set(draft);
    ImGui::EndDisabled();
    if (!why.empty())
      TextDisabledWrapped(why);
    return;
  }
  // Made: what makes it, found in the project.
  const uint64_t partId =
      state.activePart >= 0 &&
              static_cast<size_t>(state.activePart) < state.parts.size()
          ? state.parts[state.activePart].id
          : 0;
  const FoundOutput found = FindOutput(state, partId, doc, draft.process);
  if (found.found) {
    TextDisabledWrapped("Made from: " + found.output);
  } else {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.80f, 0.40f, 1.0f));
    ImGui::TextWrapped("Missing: %s", found.why.c_str());
    ImGui::PopStyleColor();
  }
}

} // namespace ui
