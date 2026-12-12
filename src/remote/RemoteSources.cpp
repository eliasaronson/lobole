// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteSources.h"
#include "remote/results/SourcesResults.h"

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/MassProps.h"
#include "core/PartSource.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteProject.h" // ResolveSlotIndex
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/PartSources.h"

#include <cmath>
#include <string>

using nlohmann::json;

namespace remote {

// describe: one row per `m ==` branch below -- extend together.
static constexpr MethodDoc SourcesMethods[] = {
    {"set_part_source",
     "Say where a PART comes from (docs/assemblies/README.md#part-sources): "
     "{source: bought, vendor, part_number, url?, catalogue_mass_g?} -- who "
     "sells it and what they call it, both required, and what their "
     "catalogue says one weighs in grams -- or {source: made, process} with "
     "process one of tube, sheet, machined, turned, printed, layup, cast, "
     "weldment -- or {source: unsourced} to take it back. An unknown source "
     "or process is REFUSED naming the accepted ones, and so is a key of the "
     "other kind (a vendor on a made part). Never defaulted: a part nobody "
     "declared is unsourced, whatever print process or sheet rules it has; "
     "a standard part (a fastener, bearing, rod end, retaining ring) is "
     "bought under its designation without being told, and a source set on "
     "it replaces that. What MAKES a made part is found, not named here: "
     "the answer's `output` says what was found (a CAM job, a drawing, a "
     "flat pattern, the cut list, a print process) or `missing` what is "
     "not. Drives no geometry; undoable in that part's history. `part` "
     "(name, stable id or slot index) sets it on any part, else the active "
     "one.",
     "catalogue_mass_g, part, part_number, process, source, url, vendor",
     NoFlags, remote::Returns<PartSourceAnswer>()},
    {"get_part_source",
     "Where a part comes from (`part`: name, stable id or slot index; else "
     "the active part): `source` as declared (null when unsourced), "
     "`effective` bought | made | unsourced (a standard part is bought, its "
     "`designation` the part number), and for a made part the `output` "
     "found or what is `missing` (docs/assemblies/README.md#part-sources).",
     "part", Deferrable, remote::Returns<PartSourceAnswer>()},
    {"check_sources",
     "Is every part of an assembly bought or made, with what makes it? "
     "(docs/assemblies/README.md#part-sources) One row per BOM row "
     "(`assembly`: name or stable id; else the active one), each with its "
     "source, vendor, part_number, process, the `output` found, `checks` "
     "[{what, state: pass|fail|not_checked, why}] and `ok`. Unsourced "
     "fails, naming the source it looks like in `suggest` (a print process, "
     "sheet rules, a CAM job, tube rules, an import) without assuming it. "
     "Bought passes with a vendor and part number or a standard "
     "designation, and fails when a catalogue mass is given and the model "
     "weighs more than 2 % off it. Made fails without its output: sheet a "
     "FlatPattern on every bent body that UNFOLDS (each unfolded here), "
     "tube every body a member of the cut list, machined/turned a CAM job "
     "with operations or a drawing, printed a print process on it or its "
     "plate, layup/cast/weldment a drawing. What cannot be checked here "
     "(that a vendor stocks it, that a job verifies, the tooling) is "
     "listed not_checked, never passed. `ok` only when every row passes; "
     "`failing` names the rows that do not. The `sourced` requirement "
     "reads this.",
     "assembly", NoFlags, remote::Returns<SourcesCheck>()},
    {"set_part_mass",
     "Say what a whole PART weighs (docs/inspect/README.md#a-parts-mass): "
     "mass_g (grams), or from_source: true -- the catalogue_mass_g its "
     "bought source gives (set_part_source), read at every reading so the "
     "mass and the purchase order cannot drift apart. Shared among the "
     "part's bodies by volume at every reading, so a body added later "
     "takes its share and the centre of mass and inertia follow the "
     "bodies; a body with a mass_g override of its own keeps it and is "
     "left out of the sharing. Each body row of mass_properties then says "
     "mass_source: part_mass, the total names it in `part_mass`, and the "
     "mirrored hand weighs the same. basis (measured, datasheet or "
     "estimate) and note say where the number came from; unset is "
     "reported as unset. Neither mass_g nor from_source clears it. "
     "REFUSED: both forms, a mass that is not positive, an unknown basis, "
     "a basis or note with no mass, from_source on a part whose source "
     "gives no catalogue mass, a mass below what its bodies' own mass_g "
     "overrides state, a part with no body to weigh, a reference part. "
     "Drives no geometry (out of the regen hash); undoable in that part's "
     "history. `part` (name, stable id or slot index) sets it on any part, "
     "else the active one.",
     "mass_g?:number, from_source?:bool, basis?:string, note?:string, "
     "part?:string|int",
     NoFlags, remote::Returns<PartMassAnswer>()},
    {"set_part_reference",
     "Mark or unmark a PART as reference geometry "
     "(docs/modeling/derived.md#reference-parts): {reference: true|false, "
     "part?: name|id|index}. At the end of regeneration every body of a "
     "reference part is stamped reference, and a 0-body reference part (a "
     "Frame-only skeleton) counts as one too. Omitted from the BOM, "
     "`check_sources`, mass, clash, contact, attachment, FEM, exports and "
     "stills; drawn translucent with its Frames in assembly viewports while "
     "Reference geometry is on. Undoable in that part's history.",
     "part?:string|int, reference:bool", NoFlags,
     remote::Returns<PartReferenceAnswer>()},
};

std::span<const MethodDoc> SourcesMethodDocs() { return SourcesMethods; }

namespace {

// The undo history `part` keeps: the active tab's, or its stashed slot's.
CommandStack& CommandsOf(ui::AppState& state, const Document& part) {
  if (state.document.get() == &part && state.commands)
    return *state.commands;
  for (ui::PartSlot& slot : state.parts)
    if (slot.doc.get() == &part) {
      if (!slot.commands)
        slot.commands = std::make_unique<CommandStack>();
      return *slot.commands;
    }
  throw std::runtime_error("that part has no undo history of its own -- "
                           "switch to its tab and set it there");
}

// The part a call names, or the active one.
Document& PartOf(ui::AppState& state, Document* active, const RpcParams& p,
                 const char* what) {
  if (p.contains("part")) {
    Document* d = ResolvePartParam(state, p.at("part"));
    if (d == nullptr)
      throw std::runtime_error(std::string(what) +
                               ": no such part (see list_parts)");
    return *d;
  }
  if (active == nullptr)
    throw std::runtime_error(
        std::string(what) +
        ": no active part -- pass `part` (a name, stable id or slot index, "
        "see list_parts)");
  return *active;
}

std::pair<uint64_t, std::string> SlotOf(ui::AppState& state,
                                        const Document& part) {
  for (const ui::PartSlot& slot : state.parts)
    if (slot.kind == ui::DocKind::Part &&
        ui::PartDocById(state, slot.id) == &part)
      return {slot.id, slot.name};
  return {0, ""};
}

std::string Text(const RpcParams& p, const char* key,
                 const char* method = "set_part_source") {
  const json& v = p.at(key);
  if (!v.is_string())
    throw std::runtime_error(std::string(method) + ": `" + key +
                             "` is text, not " + v.dump());
  return v.get<std::string>();
}

// A declared source as partsource::ToJson writes it; empty when unsourced.
std::optional<PartSourceDeclared> DeclaredOf(const partsource::Source& s) {
  PartSourceDeclared out;
  out.kind = partsource::KindName(s.kind);
  switch (s.kind) {
  case partsource::Kind::Bought:
    out.vendor = s.vendor;
    out.part_number = s.partNumber;
    if (!s.url.empty())
      out.url = s.url;
    out.catalogue_mass_g = s.catalogueMassG;
    return out;
  case partsource::Kind::Made:
    out.process = partsource::ProcessName(s.process);
    return out;
  case partsource::Kind::Unsourced:
    break;
  }
  return std::nullopt;
}

// The part's source as get_part_source and set_part_source answer it.
PartSourceAnswer Describe(ui::AppState& state, const Document& part) {
  const auto [id, name] = SlotOf(state, part);
  PartSourceAnswer out;
  out.part = name;
  const partsource::Source& s = part.PartSource();
  out.source = DeclaredOf(s);
  std::string standard, designation;
  if (s.kind == partsource::Kind::Made) {
    out.effective = "made";
    const ui::FoundOutput found = ui::FindOutput(state, id, part, s.process);
    if (found.found)
      out.output = found.output;
    else
      out.missing = found.why;
  } else if (s.kind == partsource::Kind::Bought) {
    out.effective = "bought";
  } else if (ui::StandardOf(&part, standard, designation)) {
    out.effective = "bought";
    out.designation = designation;
  } else {
    out.effective = "unsourced";
  }
  return out;
}

} // namespace

bool HandleSourcesRpc(ui::AppState& state, Document* doc, const std::string& m,
                      const RpcParams& p, json& out) {
  if (m == "set_part_source") {
    // Every parameter read and checked before the part is touched.
    // rpc-params: part
    Document& part = PartOf(state, doc, p, "set_part_source");
    if (!p.contains("source"))
      throw std::runtime_error("set_part_source needs `source`: bought, made "
                               "or unsourced");
    const std::string kindText = Text(p, "source");
    partsource::Source next;
    if (!partsource::KindFromString(kindText, next.kind))
      throw std::runtime_error("set_part_source: source '" + kindText +
                               "' is not one of: bought, made, unsourced");
    const char* boughtKeys[] = {"vendor", "part_number", "url",
                                "catalogue_mass_g"};
    if (next.kind != partsource::Kind::Bought)
      for (const char* k : boughtKeys)
        if (p.contains(k))
          throw std::runtime_error(std::string("set_part_source: `") + k +
                                   "` is a bought part's, not a " + kindText +
                                   " one's");
    if (next.kind != partsource::Kind::Made && p.contains("process"))
      throw std::runtime_error("set_part_source: `process` is a made part's, "
                               "not a " +
                               kindText + " one's");
    if (next.kind == partsource::Kind::Bought) {
      if (p.contains("vendor"))
        next.vendor = Text(p, "vendor");
      if (p.contains("part_number"))
        next.partNumber = Text(p, "part_number");
      if (p.contains("url"))
        next.url = Text(p, "url");
      if (p.contains("catalogue_mass_g")) {
        const json& v = p.at("catalogue_mass_g");
        if (!v.is_number())
          throw std::runtime_error("set_part_source: `catalogue_mass_g` is "
                                   "grams, a number, not " +
                                   v.dump());
        next.catalogueMassG = v.get<double>();
      }
      if (const std::string why = partsource::Refusal(next); !why.empty())
        throw std::runtime_error("set_part_source: " + why);
    } else if (next.kind == partsource::Kind::Made) {
      if (!p.contains("process"))
        throw std::runtime_error("set_part_source: a made part names its "
                                 "`process`, one of: " +
                                 partsource::ProcessList());
      const std::string process = Text(p, "process");
      if (!partsource::ProcessFromString(process, next.process))
        throw std::runtime_error(
            "set_part_source: process '" + process +
            "' is not one of: " + partsource::ProcessList());
    }
    // A part that weighs its source's catalogue mass keeps one: losing it
    // would leave the part's mass unknown (docs/inspect/README.md
    // #a-parts-mass).
    if (part.GetPartMass().fromSource &&
        (next.kind != partsource::Kind::Bought || !next.catalogueMassG))
      throw std::runtime_error(
          "set_part_source: this part weighs its source's catalogue mass "
          "(set_part_mass from_source), so its source keeps a "
          "catalogue_mass_g; state the mass with set_part_mass first, or "
          "clear it");
    // The same source again is no edit: no undo step.
    if (!(part.PartSource() == next))
      CommandsOf(state, part)
          .Execute(std::make_unique<SetPartSourceCommand>(next), part);
    out = remote::Answer(Describe(state, part));
    return true;
  }
  if (m == "set_part_mass") {
    // Every parameter read and checked before the part is touched.
    // rpc-params: part
    Document& part = PartOf(state, doc, p, "set_part_mass");
    PartMass next;
    if (p.contains("mass_g")) {
      const json& v = p.at("mass_g");
      if (!v.is_number())
        throw std::runtime_error("set_part_mass: `mass_g` is grams, a "
                                 "number, not " +
                                 v.dump());
      next.massG = v.get<double>();
    }
    if (p.contains("from_source")) {
      const json& v = p.at("from_source");
      if (!v.is_boolean())
        throw std::runtime_error("set_part_mass: `from_source` is true or "
                                 "false, not " +
                                 v.dump());
      next.fromSource = v.get<bool>();
    }
    if (p.contains("basis")) {
      const std::string b = Text(p, "basis", "set_part_mass");
      if (!MassBasisFromString(b, next.basis))
        throw std::runtime_error("set_part_mass: basis '" + b +
                                 "' is not one of: " + MassBasisList());
    }
    if (p.contains("note"))
      next.note = Text(p, "note", "set_part_mass");
    if (const std::string why = PartMassRefusal(next); !why.empty())
      throw std::runtime_error("set_part_mass: " + why);
    if (next.Any()) {
      if (part.IsReference())
        throw std::runtime_error(
            "set_part_mass: this is a reference part, which weighs nothing; "
            "call set_part_reference {reference: false} first");
      if (next.fromSource) {
        const partsource::Source& src = part.PartSource();
        if (src.kind != partsource::Kind::Bought || !src.catalogueMassG)
          throw std::runtime_error(
              "set_part_mass: from_source reads the catalogue_mass_g of a "
              "bought part's source, and this part's source gives none "
              "(set_part_source {source: bought, ..., catalogue_mass_g})");
      }
      bool anyBody = false;
      for (const Body& b : part.GetBodies())
        anyBody = anyBody || !b.reference;
      if (!anyBody)
        throw std::runtime_error("set_part_mass: the part has no body to "
                                 "share a mass among");
      // Weighed as it would be: refused where its bodies' own mass_g
      // overrides weigh more, or leave no body to take the rest.
      Measure::PartShare share{next.massG ? *next.massG
                                          : *part.PartSource().catalogueMassG,
                               next.basis};
      std::string err;
      if (!Measure::MassOfBodies(part.GetBodies(), &err, {}, nullptr, &share))
        throw std::runtime_error("set_part_mass: " + err);
    }
    if (!(part.GetPartMass() == next))
      CommandsOf(state, part)
          .Execute(std::make_unique<SetPartMassCommand>(next), part);
    PartMassAnswer out_;
    out_.part = SlotOf(state, part).second;
    if (next.Any()) {
      PartMassDeclared d;
      d.mass_g = next.massG;
      if (next.fromSource)
        d.from_source = true;
      d.basis = MassBasisName(next.basis);
      if (!next.note.empty())
        d.note = next.note;
      out_.part_mass = d;
    }
    std::string err;
    if (const auto mass = Measure::MassOfPart(part, &err);
        mass && mass->massKnown) {
      out_.mass_g = mass->massG;
      out_.by_source = mass->bySource;
    }
    out = remote::Answer(out_);
    return true;
  }
  if (m == "get_part_source") {
    // rpc-params: part
    const Document& part = PartOf(state, doc, p, "get_part_source");
    out = remote::Answer(Describe(state, part));
    return true;
  }
  if (m == "check_sources") {
    const AssemblyDocument* asmDoc = state.assembly.get();
    std::string name;
    if (p.contains("assembly")) {
      const size_t slot = ResolveSlotIndex(state, p.at("assembly"));
      if (state.parts[slot].kind != ui::DocKind::Assembly)
        throw std::runtime_error("check_sources: '" + state.parts[slot].name +
                                 "' is not an assembly (see list_parts)");
      asmDoc = ui::AssemblyDocById(state, state.parts[slot].id);
      name = state.parts[slot].name;
    } else if (asmDoc != nullptr) {
      for (const ui::PartSlot& slot : state.parts)
        if (slot.kind == ui::DocKind::Assembly &&
            ui::AssemblyDocById(state, slot.id) == asmDoc)
          name = slot.name;
    }
    if (asmDoc == nullptr)
      throw std::runtime_error("check_sources: name the `assembly` (see "
                               "list_parts), or run it from an assembly tab");
    auto flat = assembly::Flatten(*asmDoc, ui::PartResolverFor(state),
                                  ui::AssemblyResolverFor(state));
    if (!flat)
      throw std::runtime_error("check_sources: the assembly cannot be "
                               "walked: " +
                               flat.error());
    const ui::BomTable bom = ui::ComputeBomOf(state, *flat);
    const ui::SourcesReport report = ui::CheckSources(state, bom);
    SourcesCheck answer;
    answer.ok = report.ok;
    answer.assembly = name;
    for (const ui::SourceRowCheck& r : report.rows) {
      SourceCheckRow& row = answer.rows.emplace_back();
      row.row = r.row;
      row.part = r.part;
      row.quantity = r.quantity;
      row.source = r.source;
      row.standard = r.standard;
      row.vendor = r.vendor;
      row.part_number = r.partNumber;
      row.process = r.process;
      row.output = r.output;
      row.ok = r.ok;
      for (const ui::SourceCheckItem& c : r.checks)
        row.checks.push_back({c.what, c.state, c.why});
      if (!r.why.empty())
        row.why = r.why;
      if (!r.suggest.empty())
        row.suggest = r.suggest;
      if (!r.ok)
        answer.failing.push_back(r.part);
    }
    answer.by_source = {report.bought, report.made, report.unsourced};
    out = remote::Answer(answer);
    return true;
  }
  if (m == "set_part_reference") {
    // rpc-params: part
    Document& part = PartOf(state, doc, p, "set_part_reference");
    const json& refVal = p.at("reference");
    if (!refVal.is_boolean())
      throw std::runtime_error(
          "set_part_reference: `reference` must be true or false, got " +
          refVal.dump());
    const bool reference = refVal.get<bool>();
    const auto before = remote::BodyDigestOf(&part);
    if (part.IsReference() != reference)
      CommandsOf(state, part)
          .Execute(std::make_unique<SetPartReferenceCommand>(reference), part);
    const auto [id, name] = SlotOf(state, part);
    (void)id;
    PartReferenceAnswer answer;
    answer.part = name;
    answer.reference = part.IsReference();
    answer.bodies = part.GetBodies().size();
    answer.reference_bodies = 0;
    for (const Body& b : part.GetBodies())
      if (b.reference)
        answer.reference_bodies++;
    remote::SetRegen(answer, part, before);
    out = remote::Answer(answer);
    return true;
  }
  return false;
}

} // namespace remote
