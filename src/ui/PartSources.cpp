// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/PartSources.h"

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/sheet/Unfold.h"
#include "core/tube/CutList.h"
#include "ui/AppActionsInternal.h" // SlotJob, SlotDrawing
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // BomRow, PartDocById

#include <BRepBuilderAPI_Copy.hxx>

#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <tuple>

namespace ui {

namespace {

std::string Quoted(const std::string& s) { return "'" + s + "'"; }

std::string Joined(const std::vector<std::string>& items) {
  std::string out;
  for (const std::string& s : items)
    out += (out.empty() ? "" : ", ") + s;
  return out;
}

// The jobs that hold the part and cut something, by tab name.
std::vector<std::string> JobsCutting(AppState& state, uint64_t partId) {
  std::vector<std::string> out;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].kind != DocKind::Job)
      continue;
    const cam::JobDocument* job = SlotJob(state, i);
    if (job == nullptr)
      continue;
    bool holds = false;
    for (const cam::JobPart& jp : job->GetParts())
      holds = holds || jp.sourceDocId == partId;
    size_t ops = 0;
    for (const cam::Setup& s : job->GetSetups())
      ops += s.operations.size();
    if (holds && ops > 0)
      out.push_back(Quoted(state.parts[i].name));
  }
  return out;
}

// The drawings with a view of the part itself (not of an assembly it is in:
// a part is made from its own detail drawing).
std::vector<std::string> DrawingsOf(AppState& state, uint64_t partId) {
  std::vector<std::string> out;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].kind != DocKind::Drawing)
      continue;
    const DrawingDocument* drawing = SlotDrawing(state, i);
    if (drawing == nullptr)
      continue;
    for (const DrawingView& v : drawing->GetViews())
      if (v.sourceDocId == partId) {
        out.push_back(Quoted(state.parts[i].name));
        break;
      }
  }
  return out;
}

// The bodies that are sheet, and the FlatPatterns that name them.
struct SheetFind {
  std::vector<const FlatPatternFeature*> flats;
  std::vector<std::string> bentWithout; // bent bodies no FlatPattern names
  bool anyBent = false;
};

SheetFind FindSheet(const Document& part) {
  SheetFind out;
  std::set<uint64_t> flattened;
  for (const auto& f : part.GetFeatures())
    if (const auto* fp = dynamic_cast<const FlatPatternFeature*>(f.get())) {
      out.flats.push_back(fp);
      flattened.insert(fp->bodyId);
    }
  for (const Body& b : part.GetBodies()) {
    if (b.reference || b.bends.empty())
      continue;
    out.anyBent = true;
    if (!flattened.contains(b.createdBy))
      out.bentWithout.push_back(Quoted(b.name));
  }
  return out;
}

std::string FlatNames(const SheetFind& s) {
  std::vector<std::string> names;
  for (const FlatPatternFeature* fp : s.flats)
    names.push_back(Quoted(fp->GetName()));
  return Joined(names);
}

// Does `fp` lay its body flat? Its own result when it is active; else a
// COPY of the folded body unfolded here -- an OpenCASCADE boolean writes
// onto its arguments, and the document's shape is shared with whatever else
// is reading it. Kept per (document, version, feature): a requirement asks
// again on every check.
std::string UnfoldRefusal(const Document& part, const FlatPatternFeature& fp) {
  if (!fp.IsSuppressed())
    return fp.GetError();
  const auto* rules = part.SheetMetal() ? &*part.SheetMetal() : nullptr;
  if (rules == nullptr)
    return "the part has no sheet-metal rules";
  using Key = std::tuple<uint64_t, uint64_t, uint64_t>;
  static std::map<Key, std::string> cache;
  const Key key{part.InstanceId(), part.Version(), fp.GetId()};
  if (const auto it = cache.find(key); it != cache.end())
    return it->second;
  std::string why;
  const Body* body = nullptr;
  for (const Body& b : part.GetBodies())
    if (b.createdBy == fp.bodyId)
      body = &b;
  if (body == nullptr) {
    why = "the sheet body it flattens no longer exists";
  } else {
    Body copy = *body;
    BRepBuilderAPI_Copy copier(body->shape.GetShape());
    if (copier.IsDone())
      copy.shape = CADShape(copier.Shape());
    if (!sheet::Unfold(copy, *rules, fp.fixedFace, fp.GetId(), {}, &why))
      if (why.empty())
        why = "the body could not be flattened";
  }
  if (cache.size() > 256)
    cache.clear();
  cache[key] = why;
  return why;
}

} // namespace

FoundOutput FindOutput(AppState& state, uint64_t partId, const Document& part,
                       partsource::Process process) {
  using P = partsource::Process;
  FoundOutput out;
  const auto drawings = [&] {
    const std::vector<std::string> d = DrawingsOf(state, partId);
    if (!d.empty()) {
      out.found = true;
      out.output = "drawing " + Joined(d);
    }
    return !d.empty();
  };
  switch (process) {
  case P::Sheet: {
    if (!part.SheetMetal()) {
      out.why = "it has no sheet-metal rules (set_sheet_metal_rules), so "
                "nothing says what it is cut from or how it bends";
      return out;
    }
    const SheetFind s = FindSheet(part);
    if (!s.bentWithout.empty()) {
      out.why = "no flat pattern of " + Joined(s.bentWithout) +
                ": add a FlatPattern on it (suppressed, and unsuppressed in a "
                "configuration named Flat)";
      return out;
    }
    out.found = true;
    out.output = s.flats.empty() ? std::string("flat: it has no bends, so "
                                               "the body is its blank")
                                 : "flat pattern " + FlatNames(s);
    return out;
  }
  case P::Tube: {
    std::set<const Body*> members;
    for (const tube::MemberBody& m : tube::MemberBodies(part))
      members.insert(m.body);
    std::vector<std::string> strays;
    size_t bodies = 0;
    for (const Body& b : part.GetBodies()) {
      if (b.reference)
        continue;
      bodies++;
      if (!members.contains(&b))
        strays.push_back(Quoted(b.name));
    }
    if (bodies == 0) {
      out.why = "it has no bodies";
      return out;
    }
    if (!strays.empty()) {
      out.why = Joined(strays) + (strays.size() == 1 ? " is" : " are") +
                " not in the cut list: a member is a Pipe swept along a "
                "bent path (docs/tube/README.md#members-and-their-paths)";
      return out;
    }
    out.found = true;
    out.output = "cut list: " + std::to_string(members.size()) +
                 (members.size() == 1 ? " member" : " members");
    return out;
  }
  case P::Machined:
  case P::Turned: {
    const std::vector<std::string> jobs = JobsCutting(state, partId);
    if (!jobs.empty()) {
      out.found = true;
      out.output = "CAM job " + Joined(jobs);
      return out;
    }
    if (drawings())
      return out;
    out.why = "no CAM job with an operation holds it and no drawing shows "
              "it: a shop makes it from one or the other";
    return out;
  }
  case P::Printed: {
    if (part.PrintProcess()) {
      out.found = true;
      out.output = "print process " + printfit::Label(*part.PrintProcess());
      return out;
    }
    // Printed on a plate: a printed part holding a Derived copy of it.
    for (size_t i = 0; i < state.parts.size(); i++) {
      const PartSlot& slot = state.parts[i];
      if (slot.kind != DocKind::Part || slot.id == partId)
        continue;
      const Document* plate = PartDocById(state, slot.id);
      if (plate == nullptr || plate->IsReference() || !plate->PrintProcess())
        continue;
      for (const auto& f : plate->GetFeatures())
        if (const auto* dv = dynamic_cast<const DerivedFeature*>(f.get()))
          if (dv->sourcePart == partId && !dv->reference &&
              !f->IsSuppressed()) {
            out.found = true;
            out.output = "printed on " + Quoted(slot.name) + ", " +
                         printfit::Label(*plate->PrintProcess());
            return out;
          }
    }
    out.why = "no print process on it or on a plate that holds it "
              "(set_print_process)";
    return out;
  }
  case P::Layup:
  case P::Cast:
  case P::Weldment:
    if (drawings())
      return out;
    out.why = "no drawing shows it: a shop makes it from one";
    return out;
  }
  return out;
}

void FillRowSource(AppState& state, const Document* part, BomRow& row) {
  if (part == nullptr)
    return; // a missing part stays unsourced
  const partsource::Source& s = part->PartSource();
  if (s.kind == partsource::Kind::Bought) {
    row.source = "bought";
    row.vendor = s.vendor;
    row.partNumber = s.partNumber;
    row.url = s.url;
    row.catalogueMassG = s.catalogueMassG;
    row.output = s.vendor + " " + s.partNumber;
  } else if (s.kind == partsource::Kind::Made) {
    row.source = "made";
    row.process = partsource::ProcessName(s.process);
    // The part's own document, not the configured copy the row was weighed
    // in: a flat pattern is a feature of the part whatever configuration
    // the placement shows -- the live part.
    const Document* own = PartDocById(state, row.partId);
    const FoundOutput found =
        FindOutput(state, row.partId, own ? *own : *part, s.process);
    row.output = found.found ? found.output : std::string();
  } else if (!row.standard.empty()) {
    // A standard part is bought under its designation, from anyone who
    // sells to the standard.
    row.source = "bought";
    row.partNumber = row.designation;
    row.output = row.designation;
  }
}

SourcesReport CheckSources(AppState& state, const BomTable& bom) {
  SourcesReport report;
  for (size_t i = 0; i < bom.rows.size(); i++) {
    const BomRow& r = bom.rows[i];
    SourceRowCheck c;
    c.row = i;
    c.part = r.configuration.empty()
                 ? r.partName
                 : r.partName + " (" + r.configuration + ")";
    c.quantity = r.quantity;
    c.source = r.source;
    c.vendor = r.vendor;
    c.partNumber = r.partNumber;
    c.process = r.process;
    c.output = r.output;
    // Its source, features and outputs, whatever configuration the row was
    // weighed in: the live part.
    const Document* part = PartDocById(state, r.partId);
    const auto add = [&](std::string what, const char* st, std::string why) {
      c.checks.push_back({std::move(what), st, std::move(why)});
      if (std::string(st) == "fail" && c.why.empty())
        c.why = c.checks.back().what + ": " + c.checks.back().why;
    };
    if (part == nullptr) {
      add("source", "fail", "the part is missing");
    } else if (r.source == "unsourced") {
      report.unsourced++;
      add("source", "fail",
          "unsourced: say whether it is bought (vendor, part number) or "
          "made (a process) -- set_part_source, or the Source section of "
          "its Variables panel");
      // What it looks like, said and not assumed.
      if (part->PrintProcess())
        c.suggest = "made printed: it has a print process";
      else if (part->SheetMetal())
        c.suggest = "made sheet: it has sheet-metal rules";
      else if (!JobsCutting(state, r.partId).empty())
        c.suggest = "made machined: a CAM job cuts it";
      else if (part->Tube())
        // The rules, not the members: a plate a Pipe was cut through leads
        // back to that Pipe too.
        c.suggest = "made tube: it has tube rules";
      else if (part->FeatureCount() > 0 &&
               part->GetFeature(0)->TypeName() == "Import")
        c.suggest = "bought: it is an imported model -- name its vendor and "
                    "part number, or the process that makes it";
    } else if (r.source == "bought") {
      report.bought++;
      c.standard = !r.standard.empty() && !part->PartSource().IsSet();
      if (c.standard)
        add("part number", "pass",
            "a standard part, bought as " + r.designation);
      else
        add("part number", "pass", r.vendor + " " + r.partNumber);
      if (r.catalogueMassG) {
        const double cat = *r.catalogueMassG;
        char buf[160];
        if (!r.massKnown) {
          add("mass", "fail",
              "the catalogue says one weighs " + std::to_string(cat) +
                  " g and the model's mass is unknown (a body has no "
                  "material): give it one, or a mass override");
        } else if (std::abs(r.unitMassG - cat) >
                   partsource::kCatalogueMassTolerance * cat) {
          std::snprintf(buf, sizeof buf,
                        "the model weighs %.4g g and the catalogue %.4g g "
                        "(%+.1f %%): fix the model or set a mass override "
                        "(set_mass_override {mass_g})",
                        r.unitMassG, cat, (r.unitMassG - cat) / cat * 100.0);
          add("mass", "fail", buf);
        } else {
          std::snprintf(buf, sizeof buf,
                        "the model weighs %.4g g, the catalogue %.4g g",
                        r.unitMassG, cat);
          add("mass", "pass", buf);
        }
      } else {
        add("mass", "not_checked", "no catalogue mass given");
      }
      add("stocked", "not_checked",
          "whether a vendor stocks it is not something the app can see");
    } else {
      report.made++;
      partsource::Process process{};
      if (!partsource::ProcessFromString(r.process, process)) {
        add("process", "fail", "unknown process '" + r.process + "'");
      } else {
        const FoundOutput found = FindOutput(state, r.partId, *part, process);
        add("output", found.found ? "pass" : "fail",
            found.found ? found.output : found.why);
        using P = partsource::Process;
        if (found.found && process == P::Sheet) {
          for (const FlatPatternFeature* fp : FindSheet(*part).flats) {
            const std::string why = UnfoldRefusal(*part, *fp);
            add("unfolds", why.empty() ? "pass" : "fail",
                why.empty() ? Quoted(fp->GetName()) + " lays it flat"
                            : Quoted(fp->GetName()) + ": " + why);
          }
          add("bend rules", "not_checked",
              "radii, flanges and reliefs are check_sheet_metal's");
        }
        if (process == P::Machined || process == P::Turned)
          add("verified", "not_checked",
              "whether a job's toolpaths cut it right is cam_verify's");
        if (process == P::Printed)
          add("printable", "not_checked",
              "overhangs, walls and the bed are check_print's");
        if (process == P::Tube)
          add("bendable", "not_checked",
              "formers and straights are check_tube's");
        if (process == P::Layup || process == P::Cast || process == P::Weldment)
          add("tooling", "not_checked",
              "the mould, pattern or jig is not modelled");
      }
    }
    c.ok = c.why.empty();
    report.rows.push_back(std::move(c));
  }
  report.ok = !report.rows.empty();
  for (const SourceRowCheck& c : report.rows)
    report.ok = report.ok && c.ok;
  return report;
}

uint64_t SourcesStamp(AppState& state) {
  inputhash::Hasher h;
  h.Str("part-sources/1");
  for (size_t i = 0; i < state.parts.size(); i++) {
    const PartSlot& slot = state.parts[i];
    h.U64(slot.id);
    h.U64(static_cast<uint64_t>(slot.kind));
    if (slot.kind == DocKind::Part) {
      if (const Document* d = PartDocById(state, slot.id)) {
        h.Json(partsource::ToJson(d->PartSource()));
        // The recipe (every feature, the active configuration's
        // suppression, the sheet's rules), not the session's instance and
        // version counters: those differ in every session, and a sourced
        // requirement opened stale on every reopen.
        h.U64(d->TipChainHash());
        h.U64(d->Tube() ? 1 : 0); // what an unsourced row suggests
        h.Str(d->PrintProcess() ? printfit::Label(*d->PrintProcess()) : "");
        h.U64(d->SheetMetal() ? 1 : 0);
        h.U64(d->IsReference() ? 1 : 0);
      }
    } else if (slot.kind == DocKind::Job) {
      if (const cam::JobDocument* job = SlotJob(state, i)) {
        for (const cam::JobPart& jp : job->GetParts())
          h.U64(jp.sourceDocId);
        for (const cam::Setup& s : job->GetSetups())
          h.U64(s.operations.size());
      }
    } else if (slot.kind == DocKind::Drawing) {
      if (const DrawingDocument* dr = SlotDrawing(state, i))
        for (const DrawingView& v : dr->GetViews())
          h.U64(v.sourceDocId);
    }
  }
  return h.Digest();
}

} // namespace ui
