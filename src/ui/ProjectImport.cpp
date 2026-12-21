// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ProjectImport.h"

#include "cad/CADKernel.h" // ArmOccSignalHandlers
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/DocumentRefs.h"
#include "core/Parallel.h"
#include "core/Requirements.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/cam/JobDocument.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/DerivedFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/fem/SimDocument.h"
#include "core/io/Autosaver.h"
#include "core/io/ReadContext.h"
#include "ui/AppActionsInternal.h" // SlotDoc, EvictPartRenderCache
#include "ui/DocumentSlots.h"
#include "ui/ImportActions.h" // StoreImportFiles
#include "ui/ProjectActions.h"
#include "ui/ProjectRead.h"
#include "ui/VariableActions.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <thread>
#include <unordered_map>

namespace ui {

namespace {

namespace fs = std::filesystem;

// "a, b and c", for a refusal that names what there is.
std::string ListNames(const std::vector<std::string>& names) {
  std::string out;
  for (size_t i = 0; i < names.size(); i++) {
    if (i != 0)
      out += i + 1 == names.size() ? " and " : ", ";
    out += "'" + names[i] + "'";
  }
  return out.empty() ? "none" : out;
}

// The project an import reads: its index, and the scope its parts were
// built in.
struct Source {
  std::string root;
  bool container = false;
  nlohmann::json index;
  nlohmann::json docs = nlohmann::json::array();
  std::map<uint64_t, size_t> byId;
  std::vector<Parameter> parameters;
  SymbolTable symbols;
  std::vector<lookuptable::Table> tables;
  std::vector<route::RouteType> routeTypes;

  std::string NameOf(size_t i) const {
    return docs[i].at("name").get<std::string>();
  }
  std::string TypeOf(size_t i) const {
    return docs[i].value("type", std::string("part"));
  }
  std::vector<std::string> NamesOf(const std::string& type) const {
    std::vector<std::string> out;
    for (size_t i = 0; i < docs.size(); i++)
      if (TypeOf(i) == type)
        out.push_back(NameOf(i));
    return out;
  }
  // The document `name` is, or the refusal: `call` takes a `type`.
  std::expected<size_t, std::string> Find(const std::string& name,
                                          const std::string& type,
                                          const std::string& call) const {
    for (size_t i = 0; i < docs.size(); i++) {
      if (NameOf(i) != name)
        continue;
      if (const std::string got = TypeOf(i); got != type)
        return std::unexpected(
            "'" + name + "' in '" + root + "' is " +
            (got == "assembly" ? "an " : "a ") + got + ", not " +
            (type == "assembly" ? "an assembly" : "a part") + "; " + call +
            (type == "assembly" ? " copies an assembly and all it needs"
                                : " copies parts"));
      return i;
    }
    return std::unexpected("'" + root + "' holds no " + type + " named '" +
                           name + "'; its " +
                           (type == "assembly" ? "assemblies" : "parts") +
                           " are " + ListNames(NamesOf(type)));
  }
};

std::expected<std::string, std::string> SourceRoot(const std::string& path) {
  std::error_code ec;
  if (!fs::exists(path, ec))
    return std::unexpected("'" + path + "' does not exist");
  if (!IsProjectPath(path))
    return std::unexpected("'" + path +
                           "' is not a Lobole project (.lob folder or .json "
                           "file)");
  std::string root = NormalizeProjectPick(path);
  if (!fs::exists(root, ec))
    return std::unexpected("'" + path + "' does not exist");
  if (Autosaver::IsUnsavedSlotPath(root) && fs::is_directory(root, ec))
    return std::unexpected(
        "unsaved work of several documents is not a project");
  return root;
}

std::expected<Source, std::string> OpenSource(const std::string& path) {
  const auto root = SourceRoot(path);
  if (!root)
    return std::unexpected(root.error());
  Source src;
  src.root = *root;
  const fs::path rootPath(src.root);
  std::error_code ec;
  src.container = fs::is_directory(rootPath, ec) &&
                  fs::exists(rootPath / "project.json", ec);
  if (!src.container) {
    // A project of one part: named, as the open names it, after its file.
    src.docs.push_back(
        {{"id", 1}, {"name", rootPath.stem().string()}, {"type", "part"}});
    src.byId[1] = 0;
    return src;
  }
  try {
    readctx::InFile("project.json", [&] {
      std::ifstream f(rootPath / "project.json", std::ios::binary);
      if (!f)
        throw std::runtime_error("cannot be read");
      src.index =
          readctx::ParseStrict(std::string((std::istreambuf_iterator<char>(f)),
                                           std::istreambuf_iterator<char>()));
      CheckProjectIndex(src.index);
    });
    if (src.index.contains("documents")) {
      src.docs = src.index.at("documents");
    } else {
      for (const auto& p : src.index.value("parts", nlohmann::json::array()))
        src.docs.push_back(
            {{"name", p.at("name")}, {"dir", p.at("dir")}, {"type", "part"}});
    }
    for (size_t i = 0; i < src.docs.size(); i++)
      src.byId[src.docs[i].value("id", static_cast<uint64_t>(i + 1))] = i;
    EvaluateIndexScope(src.index, src.parameters, src.symbols);
    src.tables =
        lookuptable::ListFromJson(src.index.value("tables", nlohmann::json()));
    src.routeTypes =
        route::TypesFromJson(src.index.value("route_types", nlohmann::json()));
  } catch (const std::exception& e) {
    return std::unexpected(std::string(e.what()));
  }
  return src;
}

// One document on its way in: its slot (its id and name are the source's
// until RenumberAndRename), and what is known of it.
struct Incoming {
  PartSlot slot;
  size_t index = 0; // in the source's list
  bool rebuilt = false;
  std::string because;
};

// Loads the documents at `indices` side by side, as an open loads them,
// each part from its baked geometry where that still matches its features.
std::expected<std::vector<Incoming>, std::string>
LoadDocuments(Source& src, const std::vector<size_t>& indices,
              OpenProgress* progress) {
  std::vector<Incoming> out(indices.size());
  std::vector<std::string> errors(indices.size());
  std::vector<readctx::LoadReport> drops(indices.size());
  const DocumentIO::ProjectScope scope{&src.symbols, &src.parameters};
  const auto cancelled = [&] {
    return progress && progress->cancel && progress->cancel->load();
  };
  if (progress)
    progress->total.fetch_add(static_cast<int>(indices.size()));
  parallel::For(indices.size(), [&](size_t k) {
    if (cancelled())
      return;
    ArmOccSignalHandlers();
    const size_t i = indices[k];
    const std::string name = src.NameOf(i);
    if (progress) {
      if (progress->delayEachMs > 0)
        std::this_thread::sleep_for(
            std::chrono::milliseconds(progress->delayEachMs));
      std::lock_guard lock(progress->mutex);
      progress->building.push_back(name);
    }
    readctx::CollectDrops collect;
    Incoming& in = out[k];
    in.index = i;
    try {
      if (src.container) {
        std::string reason;
        auto slot = ReadSlot(src.docs[i], i, src.root, &reason, scope);
        if (!slot)
          errors[k] = slot.error();
        else
          in.slot = std::move(*slot);
        in.rebuilt = !reason.empty();
      } else {
        auto r = DocumentIO::Load(src.root);
        if (!r) {
          errors[k] = r.error();
        } else {
          in.rebuilt = WasRebuilt(**r);
          in.slot.id = 1;
          in.slot.name = name;
          in.slot.doc = std::move(*r);
        }
      }
      if (in.slot.doc) {
        // The file an Import came from is its project's; the copy keeps the
        // bytes, wherever that project goes.
        StoreImportFiles(*in.slot.doc);
        WarmOpeningInputs(*in.slot.doc);
        WarmBodyBoxes(*in.slot.doc);
      }
    } catch (const std::exception& e) {
      errors[k] = e.what();
    }
    drops[k] = collect.Take();
    if (progress) {
      std::lock_guard lock(progress->mutex);
      auto& b = progress->building;
      if (auto it = std::find(b.begin(), b.end(), name); it != b.end())
        b.erase(it);
      progress->done.fetch_add(1);
    }
  });
  if (cancelled())
    return std::unexpected(std::string("cancelled"));
  for (size_t k = 0; k < indices.size(); k++) {
    const std::string what =
        src.TypeOf(indices[k]) + " '" + src.NameOf(indices[k]) + "'";
    if (!errors[k].empty())
      return std::unexpected(what + ": " + errors[k]);
    if (drops[k].Lossy())
      return std::unexpected(what +
                             " does not read whole, and an import would lose "
                             "what it drops: " +
                             drops[k].Summary(/*lossyOnly=*/true));
  }
  return out;
}

// ---- What a document reads ----------------------------------------------

// The names (variables and table cells) expression texts read, each text
// compiled once.
class NamesIn {
public:
  void Text(const std::string& text) {
    if (text.empty() || !m_seen.insert(text).second)
      return;
    if (const auto c = ExpressionEngine::Default().Compile(text))
      names.insert((*c)->Dependencies().begin(), (*c)->Dependencies().end());
  }
  std::set<std::string> names;

private:
  std::set<std::string> m_seen;
};

// What a part reads from outside itself: its own variables shadow the
// project's. `texts`, when given, takes every expression.
std::set<std::string> NamesRead(Document& d,
                                std::vector<std::string>* texts = nullptr) {
  NamesIn in;
  const auto text = [&](const std::string& t) {
    in.Text(t);
    if (texts && !t.empty())
      texts->push_back(t);
  };
  for (const Parameter& p : d.GetParameters())
    text(p.expression);
  d.ForEachExprText([&](const std::string&, const std::string& t) { text(t); });
  for (const Configuration& c : d.GetConfigurations())
    for (const auto& [name, expr] : c.parameterOverrides) {
      in.names.insert(name); // an override names the variable it overrides
      text(expr);
    }
  for (const Parameter& p : d.GetParameters())
    in.names.erase(p.name);
  return std::move(in.names);
}

std::set<std::string> NamesRead(AssemblyDocument& a,
                                std::vector<std::string>* texts = nullptr) {
  NamesIn in;
  a.VisitExprs([&](const std::string&, const ExprSlot& slot) {
    if (!slot.Bound())
      return;
    in.Text(slot.Expr());
    if (texts)
      texts->push_back(slot.Expr());
  });
  return std::move(in.names);
}

std::set<std::string> NamesRead(PartSlot& slot,
                                std::vector<std::string>* texts = nullptr) {
  if (slot.doc)
    return NamesRead(*slot.doc, texts);
  if (slot.assembly)
    return NamesRead(*slot.assembly, texts);
  return {};
}

void VisitRefs(PartSlot& slot, const docrefs::Visitor& visit) {
  if (slot.doc)
    docrefs::Visit(*slot.doc, visit);
  else if (slot.assembly)
    docrefs::Visit(*slot.assembly, visit);
}

// Every lookup's table in `text`, by `names` (old -> new), in one pass: a
// new name is never read as an old one.
std::string RenameTables(const std::string& text,
                         const std::map<std::string, std::string>& names) {
  std::string out;
  size_t from = 0;
  for (size_t at = text.find("lookup"); at != std::string::npos;
       at = text.find("lookup", at + 1)) {
    size_t i = at + 6;
    const auto space = [&] {
      while (i < text.size() &&
             std::isspace(static_cast<unsigned char>(text[i])))
        i++;
    };
    space();
    if (i >= text.size() || text[i] != '(')
      continue;
    i++;
    space();
    if (i >= text.size() || (text[i] != '"' && text[i] != '\''))
      continue;
    const size_t open = i + 1;
    const size_t close = text.find(text[i], open);
    if (close == std::string::npos)
      break;
    const auto it = names.find(text.substr(open, close - open));
    if (it == names.end())
      continue;
    out += text.substr(from, open - from) + it->second;
    from = close;
  }
  return out + text.substr(from);
}

// `name` renamed by `names`, longest first: a new name that is also an old
// one (`x_2` beside `x`) belongs to a name already done.
std::vector<std::pair<std::string, std::string>>
InRenameOrder(const std::map<std::string, std::string>& names) {
  std::vector<std::pair<std::string, std::string>> out(names.begin(),
                                                       names.end());
  std::stable_sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
    return a.first.size() > b.first.size();
  });
  return out;
}

// A prefix as an identifier takes it: "Car 12: " -> "Car_12_". Empty when
// nothing of it can be one.
std::string AsIdentifierPrefix(const std::string& prefix) {
  std::string out;
  for (const char c : prefix) {
    const bool word = std::isalnum(static_cast<unsigned char>(c)) != 0;
    if (word)
      out += c;
    else if (!out.empty() && out.back() != '_')
      out += '_';
  }
  if (out.empty() || out == "_")
    return {};
  if (out.back() != '_')
    out += '_';
  if (std::isdigit(static_cast<unsigned char>(out.front())))
    out.insert(out.begin(), '_');
  return out;
}

// ---- A route's saved run -------------------------------------------------

// The keys each route of `a` has as its documents stand
// (docs/assemblies/routing.md#a-saved-solution): what a solve compares its
// saved run's with. Walked as the solve walks them, each keeping clear of
// the runs before it.
struct RouteKeys {
  uint64_t run = 0, field = 0;
};
std::map<uint64_t, RouteKeys>
KeysOfRoutes(const AssemblyDocument& a,
             const std::vector<route::RouteType>& types,
             const assembly::PartResolver& parts,
             const assembly::AssemblyResolver& assemblies) {
  std::map<uint64_t, RouteKeys> out;
  AssemblyDocument copy = a; // DeriveMirror writes the mirrored route
  std::set<uint64_t> unmirrored;
  bool clears = false;
  for (Route& r : copy.GetRoutes()) {
    std::string why;
    if (r.mirrorOf && !route::DeriveMirror(copy, r, parts, assemblies, &why))
      unmirrored.insert(r.id);
    clears = clears || (r.clearanceMm && r.solved);
  }
  std::optional<route::Leaves> leaves;
  if (clears)
    leaves.emplace(copy, parts, assemblies);
  std::vector<route::Tube> tubes;
  for (const size_t i : route::SolveOrder(copy.GetRoutes())) {
    const Route& r = copy.GetRoutes()[i];
    if (!r.solved)
      continue;
    std::string why;
    const auto section = route::ResolveSection(r, types, &why);
    if (section && !unmirrored.contains(r.id)) {
      const route::Resolution res =
          route::Resolve(copy, r, *section, parts, assemblies);
      if (res.error.empty()) {
        RouteKeys k{res.key, 0};
        if (r.clearanceMm && leaves) {
          uint64_t others = 0;
          (void)route::TubeLeaves(r, res.nodes, route::SizeOf(*section), tubes,
                                  r.solved->reads, &others);
          k.field = route::CombineKeys(leaves->Key(r.solved->reads), others);
        }
        out[r.id] = k;
      }
    }
    tubes.push_back(route::MakeTube(r, r.solved));
  }
  return out;
}

// The documents of an import by their ids as they stand.
struct Resolvers {
  std::map<uint64_t, const Document*> parts;
  std::map<uint64_t, const AssemblyDocument*> assemblies;
  explicit Resolvers(const std::vector<Incoming>& in) {
    for (const Incoming& d : in) {
      if (d.slot.doc)
        parts[d.slot.id] = d.slot.doc.get();
      if (d.slot.assembly)
        assemblies[d.slot.id] = d.slot.assembly.get();
    }
  }
  // A placement in a configuration reads a copy the app makes: none here,
  // so what depends on one keeps the keys it had.
  assembly::PartResolver Parts() const {
    return [this](uint64_t id, uint64_t configuration) -> const Document* {
      const auto it = parts.find(id);
      return configuration == 0 && it != parts.end() ? it->second : nullptr;
    };
  }
  assembly::AssemblyResolver Assemblies() const {
    return [this](uint64_t id) -> const AssemblyDocument* {
      const auto it = assemblies.find(id);
      return it != assemblies.end() ? it->second : nullptr;
    };
  }
};

// Every route's keys, by the assembly's place in `in`.
std::vector<std::map<uint64_t, RouteKeys>>
KeysOfEveryRoute(const std::vector<Incoming>& in,
                 const std::vector<route::RouteType>& types) {
  const Resolvers r(in);
  std::vector<std::map<uint64_t, RouteKeys>> out(in.size());
  for (size_t i = 0; i < in.size(); i++)
    if (const AssemblyDocument* a = in[i].slot.assembly.get();
        a != nullptr && !a->GetRoutes().empty()) {
      try {
        out[i] = KeysOfRoutes(*a, types, r.Parts(), r.Assemblies());
      } catch (const std::exception& e) {
        LOG_WARN("import: the routes of '{}' are solved again when next "
                 "asked for: {}",
                 in[i].slot.name, e.what());
      }
    }
  return out;
}

// ---- The read's steps ----------------------------------------------------

// The features that do not build, in order.
std::vector<ImportedFailure> FailuresIn(const PartSlot& slot) {
  std::vector<ImportedFailure> out;
  if (slot.doc)
    for (const auto& f : slot.doc->GetFeatures())
      if (!f->GetError().empty())
        out.push_back({slot.name, f->GetName(), f->GetId(), f->GetError()});
  return out;
}

// One generated component per namespace and key
// (docs/scripting/rpc.md, claim_component): the tab here that already is
// `d`'s, or "".
std::string ComponentHere(const ImportTarget& target, const Document& d,
                          std::pair<std::string, std::string>* key) {
  if (!d.Generator().is_object())
    return {};
  *key = {d.Generator().value("namespace", ""), d.Generator().value("key", "")};
  const auto it = target.components.find(*key);
  return it == target.components.end() ? std::string() : it->second;
}

// Ids: each document keeps its own where the open project never handed it
// out (at or above its allocator), else takes the next one. A lower id may
// still be named by a requirement or a simulation of a deleted document,
// which would then resolve to the import. source id -> id here.
std::map<uint64_t, uint64_t> ChooseIds(const std::vector<Incoming>& in,
                                       uint64_t allocator, uint64_t* next) {
  *next = allocator;
  for (const Incoming& d : in)
    if (d.slot.id >= allocator)
      *next = std::max(*next, d.slot.id + 1);
  std::map<uint64_t, uint64_t> ids;
  for (const Incoming& d : in)
    ids[d.slot.id] = d.slot.id >= allocator ? d.slot.id : (*next)++;
  return ids;
}

// Which names a read gives what it brings: every map old -> new.
struct Names {
  std::string prefix, suffix, varPrefix, varSuffix;
  std::map<std::string, std::string> variables, tables, routeTypes;
  std::string Tab(const std::string& name) const {
    return prefix + name + suffix;
  }
  std::string Var(const std::string& name) const {
    return varPrefix + name + varSuffix;
  }
};

// The documents given their ids and names here, evaluated in the scope they
// will have: what reads a renamed variable, table, route type or document
// follows it, and nothing is built again for it (Document::RenameInPlace).
// Refused when one of them would come out another part.
std::string RenumberAndRename(std::vector<Incoming>& in, const Names& names,
                              const std::map<uint64_t, uint64_t>& ids,
                              ProjectImportRead::Scope& scope) {
  std::map<uint64_t, std::string> tabs; // by the source's id
  for (const Incoming& d : in)
    tabs[d.slot.id] = names.Tab(d.slot.name);
  const auto variables = InRenameOrder(names.variables);
  std::vector<std::string> errors(in.size());
  parallel::For(in.size(), [&](size_t k) {
    ArmOccSignalHandlers();
    Incoming& d = in[k];
    try {
      if (Document* doc = d.slot.doc.get()) {
        const std::vector<ImportedFailure> before = FailuresIn(d.slot);
        const std::set<std::string> read = NamesRead(*doc);
        const size_t tip = doc->TipChainHash();
        bool renamed = !names.tables.empty();
        const bool kept = doc->RenameInPlace([&] {
          for (const auto& [from, to] : variables)
            if (from != to && read.contains(from))
              renamed |= doc->RewriteProjectVarRefs(from, to);
          if (!names.tables.empty())
            doc->RewriteExprTexts([&](const std::string& t) {
              return RenameTables(t, names.tables);
            });
          for (size_t i = 0; i < doc->FeatureCount(); i++) {
            Feature& f = *doc->GetFeature(i);
            if (const uint64_t source = derived::LinkSource(f);
                source != 0 && derived::LinkSourceName(f) != tabs.at(source)) {
              derived::SetLinkSourceName(f, tabs.at(source));
              renamed = true;
            }
            if (auto* swept = dynamic_cast<SweptVolumeFeature*>(&f);
                swept != nullptr && swept->assembly != 0)
              swept->assemblyName = tabs.at(swept->assembly);
          }
          docrefs::Visit(*doc, [&](const std::string&, uint64_t& id) {
            renamed |= ids.at(id) != id;
            id = ids.at(id);
          });
          doc->SetProjectSymbols(&scope.symbols);
          doc->SetProjectParameters(&scope.parameters);
        });
        doc->RegeneratePreservingUnchanged();
        d.rebuilt = d.rebuilt || !kept;
        if (!kept && !renamed && doc->TipChainHash() != tip)
          errors[k] = "part '" + d.slot.name +
                      "' builds differently in the open project than where it "
                      "comes from (something it reads has another value here)";
        const std::vector<ImportedFailure> after = FailuresIn(d.slot);
        for (const ImportedFailure& f : after)
          if (std::none_of(
                  before.begin(), before.end(),
                  [&](const ImportedFailure& b) { return b.id == f.id; }))
            errors[k] =
                "part '" + d.slot.name + "': feature '" + f.feature +
                "' builds in its own project and not in this one: " + f.error;
      } else if (AssemblyDocument* a = d.slot.assembly.get()) {
        a->VisitExprs([&](const std::string&, const ExprSlot& slot) {
          if (!slot.Bound())
            return;
          for (const auto& [from, to] : variables)
            if (from != to)
              (void)RenameInSlot(slot, from, to);
          if (!names.tables.empty())
            slot.Expr() = RenameTables(slot.Expr(), names.tables);
        });
        const auto type = [&](std::string& name) {
          const auto it = names.routeTypes.find(name);
          if (it == names.routeTypes.end() || it->second == name)
            return false;
          name = it->second;
          return true;
        };
        for (Route& r : a->GetRoutes()) {
          (void)type(r.type);
          (void)type(r.sleeve);
          for (RouteWire& w : r.wires)
            // An unnumbered wire is ordered as its type is called.
            if (const std::string was = w.type; type(w.type))
              if (w.partNumber.empty())
                w.partNumber = was;
        }
        docrefs::Visit(
            *a, [&](const std::string&, uint64_t& id) { id = ids.at(id); });
        a->MarkEdited();
      }
    } catch (const std::exception& e) {
      errors[k] = "'" + d.slot.name + "': " + e.what();
    }
    d.slot.name = names.Tab(d.slot.name);
    d.slot.id = ids.at(d.slot.id);
  });
  for (const std::string& e : errors)
    if (!e.empty())
      return e;
  return {};
}

} // namespace

// ---- The two imports -----------------------------------------------------

namespace {

std::expected<ProjectImportRead, std::string>
Finish(Source& src, std::vector<Incoming>&& in, const Names& names,
       ProjectImportRead&& read, bool assembly) {
  // In the source's order, so the tabs read as they do there.
  std::sort(in.begin(), in.end(), [](const Incoming& a, const Incoming& b) {
    return a.index < b.index;
  });
  const ImportTarget& target = read.target;
  const std::map<uint64_t, uint64_t> ids =
      ChooseIds(in, target.nextId, &read.nextId);

  // The scope they land in: the project's, with what they bring.
  read.scope = std::make_unique<ProjectImportRead::Scope>();
  read.scope->parameters = target.parameters;
  read.scope->parameters.insert(read.scope->parameters.end(),
                                read.parameters.begin(), read.parameters.end());
  std::vector<lookuptable::Table> tables = target.tables;
  tables.insert(tables.end(), read.tables.begin(), read.tables.end());
  SymbolTable cells;
  lookuptable::AddCellSymbols(tables, cells);
  EvaluateParameterTable(read.scope->parameters, read.scope->symbols, &cells,
                         {});
  for (const auto& [from, to] : names.variables) {
    const double was = src.symbols.at(from);
    const double now = read.scope->symbols.at(to);
    if (was != now && !(std::isnan(was) && std::isnan(now)))
      return std::unexpected(
          "the variable '" + from + "' is " + std::to_string(was) +
          " in its own project and would be " + std::to_string(now) +
          " here; nothing was imported");
  }

  // A saved run that reads current goes on reading current: its keys name
  // what it was solved from, which is now called otherwise.
  std::vector<route::RouteType> types = target.routeTypes;
  types.insert(types.end(), read.routeTypes.begin(), read.routeTypes.end());
  std::vector<std::map<uint64_t, RouteKeys>> was;
  if (assembly)
    was = KeysOfEveryRoute(in, src.routeTypes);

  std::vector<std::string> fromNames;
  std::vector<uint64_t> fromIds;
  for (const Incoming& d : in) {
    fromNames.push_back(d.slot.name);
    fromIds.push_back(d.slot.id);
  }
  if (std::string why = RenumberAndRename(in, names, ids, *read.scope);
      !why.empty())
    return std::unexpected(why);

  if (assembly) {
    const auto now = KeysOfEveryRoute(in, types);
    for (size_t i = 0; i < in.size(); i++)
      if (AssemblyDocument* a = in[i].slot.assembly.get())
        for (Route& r : a->GetRoutes()) {
          const auto before = was[i].find(r.id);
          const auto after = now[i].find(r.id);
          if (r.solved && before != was[i].end() && after != now[i].end() &&
              r.solvedKey == before->second.run &&
              (!r.clearanceMm || r.solvedFieldKey == before->second.field)) {
            r.solvedKey = after->second.run;
            if (r.clearanceMm)
              r.solvedFieldKey = after->second.field;
          }
        }
  }

  for (size_t i = 0; i < in.size(); i++) {
    Incoming& d = in[i];
    if (!d.slot.folder.empty())
      d.slot.folder = names.Tab(d.slot.folder);
    if (AssemblyDocument* a = d.slot.assembly.get()) {
      // Its numbers that are expressions, and what is wrong with them. One
      // whose value moved is solved where it lands, as an open solves it.
      AssemblyDocument probe = *a;
      if (assembly::EvaluateExprs(probe, read.scope->symbols))
        read.solve = true;
      else
        (void)assembly::EvaluateExprs(*a, read.scope->symbols);
    }
    ImportedDocument row;
    row.name = d.slot.name;
    row.fromName = fromNames[i];
    row.id = d.slot.id;
    row.fromId = fromIds[i];
    row.kind = d.slot.kind;
    row.bodies = d.slot.doc ? d.slot.doc->GetBodies().size() : 0;
    row.rebuilt = d.rebuilt;
    row.folder = d.slot.folder;
    row.because = d.because;
    read.report.documents.push_back(std::move(row));
    for (ImportedFailure& f : FailuresIn(d.slot))
      read.report.failed.push_back(std::move(f));
    d.slot.lastSavedVersion = 0; // never saved here
    if (d.slot.doc && !d.slot.commands)
      d.slot.commands = std::make_unique<CommandStack>();
    if (!d.slot.folder.empty() &&
        std::find(read.folders.begin(), read.folders.end(), d.slot.folder) ==
            read.folders.end() &&
        std::find(target.folders.begin(), target.folders.end(),
                  d.slot.folder) == target.folders.end())
      read.folders.push_back(d.slot.folder);
    read.slots.push_back(std::move(d.slot));
  }
  if (assembly)
    WarmMateFrames(read.slots);
  return std::move(read);
}

std::expected<ProjectImportRead, std::string>
ReadParts(const ProjectImportRequest& request, ImportTarget&& target,
          OpenProgress* progress) {
  const std::vector<std::string>& names = request.parts;
  if (request.path.empty())
    return std::unexpected("import_parts: `path` is required");
  if (names.empty())
    return std::unexpected("import_parts: `parts` names no part; list the "
                           "name of each part to copy");
  std::set<std::string> asked;
  for (const std::string& n : names) {
    if (n.empty())
      return std::unexpected("import_parts: a name in `parts` is empty");
    if (!asked.insert(n).second)
      return std::unexpected("import_parts: '" + n +
                             "' is listed twice in `parts`");
    for (const ImportTarget::Tab& tab : target.tabs)
      if (tab.name == n)
        return std::unexpected(
            "the open project already has a document named '" + n +
            "'; rename it (rename_part) or delete it before importing "
            "another under that name");
  }
  auto opened = OpenSource(request.path);
  if (!opened)
    return std::unexpected(opened.error());
  Source& src = *opened;
  if (!src.container && (names.size() != 1 || names.front() != src.NameOf(0)))
    return std::unexpected(
        "'" + src.root + "' is a project of one part, named '" + src.NameOf(0) +
        "' after its file: `parts` is [\"" + src.NameOf(0) + "\"]");
  std::vector<size_t> indices;
  for (const std::string& n : names) {
    const auto i = src.Find(n, "part", "import_parts");
    if (!i)
      return std::unexpected(i.error());
    indices.push_back(*i);
  }
  auto loaded = LoadDocuments(src, indices, progress);
  if (!loaded)
    return std::unexpected(loaded.error());
  std::vector<Incoming>& in = *loaded;

  // A lone part carries its project's variables, tables, templates,
  // catalogues and requirements. Its variables stay with it as its own;
  // its tables are checked as a project's are, below; the rest is the
  // project's, not the part's.
  if (!src.container) {
    Document& d = *in.front().slot.doc;
    src.tables = d.TakeTables();
    (void)d.TakeTemplates();
    (void)d.TakeCatalogs();
    (void)d.TakeRequirementsRaw();
  }

  // What each part reads from outside itself must read the same here: a
  // project variable the open project lacks or gives another value, a table
  // it lacks or holds otherwise, would build a different part under the
  // same name. Refused, naming it, never substituted.
  std::set<uint64_t> importing;
  for (const Incoming& d : in)
    importing.insert(d.slot.id);
  for (Incoming& p : in) {
    Document& d = *p.slot.doc;
    const std::string part = "part '" + p.slot.name + "'";
    std::vector<std::string> texts;
    const std::set<std::string> read = NamesRead(d, &texts);
    for (const Parameter& v : src.parameters) {
      if (!read.contains(v.name))
        continue;
      const double was = src.symbols.at(v.name);
      const auto here = target.symbols.find(v.name);
      if (here == target.symbols.end())
        return std::unexpected(
            part + " reads the project variable '" + v.name + "' (" +
            v.expression +
            "), which the open project does not have; set_variable it "
            "first");
      if (here->second != was)
        return std::unexpected(
            part + " reads the project variable '" + v.name + "', which is " +
            std::to_string(was) + " where it comes from and " +
            std::to_string(here->second) +
            " in the open project; it would build another part");
    }
    for (const lookuptable::Table& t : src.tables) {
      if (std::none_of(texts.begin(), texts.end(), [&](const std::string& s) {
            return ExprReadsTable(s, t.name);
          }))
        continue;
      const lookuptable::Table* here = lookuptable::Find(target.tables, t.name);
      if (here == nullptr || !(*here == t))
        return std::unexpected(
            part + " reads the table '" + t.name + "', which " +
            (here == nullptr ? std::string("the open project does not have; "
                                           "set_table it first")
                             : std::string("the open project holds with "
                                           "other cells")));
    }
    // References to other documents: a copy (Derived, a hole pattern's)
    // names its source part, a route's output part its assembly.
    std::string refused;
    const auto nameOf = [&](uint64_t id) {
      const auto it = src.byId.find(id);
      return it == src.byId.end() ? std::string("?") : src.NameOf(it->second);
    };
    const bool output = d.AssemblyOutput();
    if (output)
      refused =
          part + " is the output of a " +
          (d.RouteOwnerOf().IsSet() ? "route" : "spring") + " in assembly '" +
          nameOf(d.RouteOwnerOf().IsSet() ? d.RouteOwnerOf().assembly
                                          : d.SpringOwnerOf().assembly) +
          "', and is that " + (d.RouteOwnerOf().IsSet() ? "route" : "spring") +
          "'s to write; import_parts copies parts, and "
          "import_assembly that assembly";
    docrefs::Visit(d, [&](const std::string& what, uint64_t& id) {
      if (!refused.empty() || importing.contains(id))
        return;
      const auto it = src.byId.find(id);
      if (it == src.byId.end())
        refused = part + ": " + what +
                  " copies from a part its project no longer has (document " +
                  std::to_string(id) + ")";
      else if (src.TypeOf(it->second) == "assembly")
        refused = part + ": " + what + " reads the assembly '" +
                  src.NameOf(it->second) +
                  "', which import_parts does not copy; import_assembly "
                  "brings it with its parts";
      else
        refused = part + ": " + what + " copies from '" +
                  src.NameOf(it->second) +
                  "', which `parts` does not list; import it too";
    });
    if (!refused.empty())
      return std::unexpected(refused);
    std::pair<std::string, std::string> key;
    if (const std::string here = ComponentHere(target, d, &key); !here.empty())
      return std::unexpected(part + " is the generated component " + key.first +
                             "/" + key.second + ", which '" + here +
                             "' of the open project already is");
  }
  ProjectImportRead read;
  read.target = std::move(target);
  read.report.path = src.root;
  auto done = Finish(src, std::move(in), Names{}, std::move(read), false);
  if (!done)
    return std::unexpected(done.error());
  // The answer in the order asked.
  std::vector<ImportedDocument> rows;
  for (const std::string& n : names)
    for (const ImportedDocument& d : done->report.documents)
      if (d.fromName == n)
        rows.push_back(d);
  done->report.documents = std::move(rows);
  return done;
}

// The assembly at `index` and every document it needs, following the
// references of each as it is read.
std::expected<std::vector<Incoming>, std::string>
LoadClosure(Source& src, size_t root, OpenProgress* progress) {
  std::vector<Incoming> in;
  std::set<size_t> asked{root};
  std::vector<size_t> next{root};
  std::map<uint64_t, std::string> because; // the first that asked, by id
  std::set<uint64_t> placed;
  while (!next.empty()) {
    auto loaded = LoadDocuments(src, next, progress);
    if (!loaded)
      return std::unexpected(loaded.error());
    next.clear();
    for (Incoming& d : *loaded) {
      std::string gone;
      VisitRefs(d.slot, [&](const std::string& what, uint64_t& id) {
        const auto it = src.byId.find(id);
        if (it == src.byId.end()) {
          if (gone.empty())
            gone = what + " of '" + d.slot.name + "' names document " +
                   std::to_string(id) +
                   ", which its project no longer has; delete it there, or "
                   "unlink it, and import again";
          return;
        }
        because.try_emplace(id, what + " of '" + d.slot.name + "' reads it");
        if (asked.insert(it->second).second)
          next.push_back(it->second);
      });
      if (!gone.empty())
        return std::unexpected(gone);
      if (const AssemblyDocument* a = d.slot.assembly.get())
        for (const Occurrence& o : a->GetOccurrences())
          placed.insert(o.partId);
      in.push_back(std::move(d));
    }
    std::sort(next.begin(), next.end());
  }
  for (Incoming& d : in)
    if (d.index != root && !placed.contains(d.slot.id))
      if (const auto it = because.find(d.slot.id); it != because.end())
        d.because = it->second;
  return in;
}

std::expected<ProjectImportRead, std::string>
ReadAssembly(const ProjectImportRequest& request, ImportTarget&& target,
             OpenProgress* progress) {
  if (request.path.empty())
    return std::unexpected("import_assembly: `path` is required");
  if (request.assembly.empty())
    return std::unexpected("import_assembly: `assembly` names no assembly");
  auto opened = OpenSource(request.path);
  if (!opened)
    return std::unexpected(opened.error());
  Source& src = *opened;
  if (!src.container)
    return std::unexpected("'" + src.root +
                           "' is a project of one part and holds no assembly; "
                           "import_parts copies the part");
  const auto root = src.Find(request.assembly, "assembly", "import_assembly");
  if (!root)
    return std::unexpected(root.error());
  auto closure = LoadClosure(src, *root, progress);
  if (!closure)
    return std::unexpected(closure.error());
  std::vector<Incoming>& in = *closure;

  ProjectImportRead read;
  read.report.path = src.root;
  ProjectImportReport& report = read.report;
  const auto left = [&](const std::string& kind, std::vector<std::string> n) {
    if (!n.empty())
      report.leftBehind.emplace_back(kind, std::move(n));
  };

  // What the documents read of the project, and what their own project
  // leaves unresolved.
  std::set<std::string> reads, unresolved, locals;
  std::vector<std::string> texts;
  std::map<std::string, std::string> readBy; // the first reader
  std::vector<std::string> assertions, studies;
  for (Incoming& d : in) {
    for (const std::string& n : NamesRead(d.slot, &texts)) {
      reads.insert(n);
      readBy.try_emplace(n, d.slot.name);
      if (!src.symbols.contains(n))
        unresolved.insert(n);
    }
    if (d.slot.doc) {
      for (const Parameter& p : d.slot.doc->GetParameters())
        locals.insert(p.name);
      if (d.slot.doc->TakeOldStudies())
        studies.push_back(d.slot.name);
      std::pair<std::string, std::string> key;
      if (!ComponentHere(target, *d.slot.doc, &key).empty()) {
        d.slot.doc->SetGeneratorRaw(nullptr);
        report.unclaimed.push_back(d.slot.name);
      }
    }
    if (AssemblyDocument* a = d.slot.assembly.get()) {
      if (a->TakeOldStudies())
        studies.push_back(d.slot.name);
      // Requirements of the project since v160.
      for (const ClearanceAssertion& c : a->GetAssertions())
        assertions.push_back(c.name);
      a->GetAssertions().clear();
    }
  }
  for (const std::string& n : unresolved)
    if (target.symbols.contains(n))
      return std::unexpected(
          "'" + readBy.at(n) + "' reads '" +
          (lookuptable::IsCellSymbol(n) ? std::string("a table cell") : n) +
          "', which its own project does not have and this one does: it would "
          "take a value nobody gave it. Set or remove it in '" +
          src.root + "' first");

  // The variables they read, and those these read, in the project's order.
  std::set<std::string> wanted;
  std::vector<std::string> open;
  std::map<std::string, const Parameter*> byName;
  for (const Parameter& p : src.parameters)
    byName[p.name] = &p;
  const auto want = [&](const std::string& n) {
    if (byName.contains(n) && wanted.insert(n).second)
      open.push_back(n);
  };
  for (const std::string& n : reads)
    want(n);
  while (!open.empty()) {
    const Parameter& p = *byName.at(open.back());
    open.pop_back();
    texts.push_back(p.expression);
    NamesIn names;
    names.Text(p.expression);
    for (const std::string& n : names.names)
      want(n);
  }
  std::vector<const lookuptable::Table*> tables;
  for (const lookuptable::Table& t : src.tables)
    if (std::any_of(texts.begin(), texts.end(), [&](const std::string& s) {
          return ExprReadsTable(s, t.name);
        }))
      tables.push_back(&t);
  // The project's route types they are built with. One this project holds
  // with the same content is the same stock item, and stays one.
  std::set<std::string> typeNames;
  for (const Incoming& d : in)
    if (const AssemblyDocument* a = d.slot.assembly.get())
      for (const Route& r : a->GetRoutes()) {
        typeNames.insert(r.type);
        typeNames.insert(r.sleeve);
        for (const RouteWire& w : r.wires)
          typeNames.insert(w.type);
      }
  std::vector<const route::RouteType*> types;
  for (const route::RouteType& t : src.routeTypes) {
    if (!typeNames.contains(t.name))
      continue;
    if (std::find(target.routeTypes.begin(), target.routeTypes.end(), t) !=
        target.routeTypes.end())
      report.sharedRouteTypes.push_back(t.name);
    else
      types.push_back(&t);
  }

  // The names they get. `clash` is the first one that is taken.
  const ExpressionEngine& engine = ExpressionEngine::Default();
  std::set<std::string> tabsHere, varsHere = target.unresolved, tablesHere,
                                  typesHere;
  for (const ImportTarget::Tab& t : target.tabs)
    tabsHere.insert(t.name);
  for (const Parameter& p : target.parameters)
    varsHere.insert(p.name);
  for (const lookuptable::Table& t : target.tables)
    tablesHere.insert(t.name);
  for (const route::RouteType& t : target.routeTypes)
    typesHere.insert(t.name);
  Names names;
  const auto clash = [&]() -> std::string {
    const bool renames = !names.varPrefix.empty() || !names.varSuffix.empty();
    // (A folder is only a grouping: one that is here takes the tabs in.)
    for (const Incoming& d : in)
      if (const std::string n = names.Tab(d.slot.name); tabsHere.contains(n))
        return "a document named '" + n + "'";
    for (const std::string& v : wanted) {
      const std::string n = names.Var(v);
      if (varsHere.contains(n))
        return "a variable named '" + n + "'";
      // A new name a part has for a variable of its own would be read as
      // that one.
      if (renames && (locals.contains(n) || unresolved.contains(n) ||
                      !engine.IsValidParameterName(n)))
        return "no room for a variable named '" + n + "'";
    }
    for (const lookuptable::Table* t : tables)
      if (const std::string n = names.Var(t->name); tablesHere.contains(n))
        return "a table named '" + n + "'";
    for (const route::RouteType* t : types)
      if (const std::string n = names.Var(t->name);
          typesHere.contains(n) || route::FindType({}, n) != nullptr)
        return "a route type named '" + n + "' of other content";
    return {};
  };
  if (!request.prefix.empty()) {
    names.prefix = request.prefix;
    names.varPrefix = AsIdentifierPrefix(request.prefix);
    if (names.varPrefix.empty())
      return std::unexpected(
          "import_assembly: `prefix` '" + request.prefix +
          "' has no letter or digit, so a variable cannot take it");
    if (const std::string c = clash(); !c.empty())
      return std::unexpected("import_assembly: with the prefix '" +
                             request.prefix + "' this project already has " +
                             c + "; give another");
  } else {
    for (int n = 2; !clash().empty(); n++) {
      names.suffix = " " + std::to_string(n);
      names.varSuffix = "_" + std::to_string(n);
    }
  }
  for (const Parameter& p : src.parameters)
    if (wanted.contains(p.name))
      names.variables[p.name] = names.Var(p.name);
  if (!names.varPrefix.empty() || !names.varSuffix.empty())
    for (const lookuptable::Table* t : tables)
      names.tables[t->name] = names.Var(t->name);
  for (const route::RouteType* t : types)
    names.routeTypes[t->name] = names.Var(t->name);

  const auto rename = InRenameOrder(names.variables);
  for (const Parameter& p : src.parameters) {
    if (!wanted.contains(p.name))
      continue;
    Parameter v = p;
    v.name = names.Var(p.name);
    for (const auto& [from, to] : rename)
      if (from != to)
        v.expression = engine.RenameIdentifier(v.expression, from, to);
    v.expression = RenameTables(v.expression, names.tables);
    report.variables.push_back(v.name);
    read.parameters.push_back(std::move(v));
  }
  for (const lookuptable::Table* t : tables) {
    read.tables.push_back(*t);
    read.tables.back().name = names.Var(t->name);
    report.tables.push_back(read.tables.back().name);
  }
  for (const route::RouteType* t : types) {
    read.routeTypes.push_back(*t);
    read.routeTypes.back().name = names.Var(t->name);
    report.routeTypes.push_back(read.routeTypes.back().name);
  }
  report.prefix = names.prefix;
  report.suffix = names.suffix;
  report.variablePrefix = names.varPrefix;
  report.variableSuffix = names.varSuffix;

  // What stays.
  std::set<size_t> brought;
  for (const Incoming& d : in)
    brought.insert(d.index);
  for (const char* type :
       {"part", "assembly", "drawing", "job", "simulation"}) {
    std::vector<std::string> n;
    for (size_t i = 0; i < src.docs.size(); i++)
      if (src.TypeOf(i) == type && !brought.contains(i))
        n.push_back(src.NameOf(i));
    left(type, std::move(n));
  }
  std::vector<std::string> requirements;
  try {
    for (const req::Requirement& r : ReadRequirements(src.root))
      requirements.push_back(r.name);
  } catch (const std::exception& e) {
    report.warnings.push_back("the requirements of '" + src.root +
                              "' do not read (" + e.what() +
                              "); an import leaves them there");
  }
  requirements.insert(requirements.end(), assertions.begin(), assertions.end());
  left("requirement", std::move(requirements));
  left("study", std::move(studies));
  std::vector<std::string> variables;
  for (const Parameter& p : src.parameters)
    if (!wanted.contains(p.name))
      variables.push_back(p.name);
  left("variable", std::move(variables));
  std::vector<std::string> templates;
  for (const tmpl::Template& t :
       tmpl::LibraryFromJson(src.index.value("templates", nlohmann::json())))
    templates.push_back(t.name);
  left("template", std::move(templates));
  std::vector<std::string> catalogs;
  for (const auto& c : src.index.value("catalogs", nlohmann::json::array()))
    catalogs.push_back(c.value("id", std::string("?")));
  left("catalog", std::move(catalogs));

  if (SamePath(src.root, target.projectPath) && target.dirty)
    report.warnings.push_back(
        "this is the open project, which has unsaved changes; what came is "
        "what was saved");
  else if (Autosaver::HasNewerAutosave(src.root))
    report.warnings.push_back(
        "'" + src.root +
        "' has work that was autosaved and never saved; what came is what "
        "was saved");

  const uint64_t rootId =
      src.docs[*root].value("id", static_cast<uint64_t>(*root + 1));
  read.target = std::move(target);
  auto done = Finish(src, std::move(in), names, std::move(read), true);
  if (!done)
    return done;
  for (const ImportedDocument& d : done->report.documents)
    if (d.fromId == rootId) {
      done->report.assembly = d.name;
      done->report.assemblyId = d.id;
    }
  return done;
}

} // namespace

// ---- The public calls ----------------------------------------------------

ImportTarget TakeImportTarget(AppState& state) {
  EnsureParts(state); // the tab in front has its slot, and its name
  ImportTarget t;
  t.projectPath = state.projectPath;
  t.dirty = ProjectDirty(state);
  t.projectGeneration = state.projectGeneration;
  t.nextId = state.nextPartId;
  t.folders = state.tabFolders;
  t.parameters = state.projectParameters;
  t.tables = state.projectTables;
  t.routeTypes = state.projectRouteTypes;
  t.symbols = state.projectSymbols;
  const auto unresolved = [&](const std::set<std::string>& names) {
    for (const std::string& n : names)
      if (!state.projectSymbols.contains(n) && !lookuptable::IsCellSymbol(n))
        t.unresolved.insert(n);
  };
  for (const Parameter& p : state.projectParameters)
    if (!p.error.empty()) {
      NamesIn in;
      in.Text(p.expression);
      unresolved(in.names);
    }
  for (size_t i = 0; i < state.parts.size(); i++) {
    t.tabs.push_back({state.parts[i].id, state.parts[i].name});
    if (Document* d = SlotDoc(state, i)) {
      if (d->Generator().is_object())
        t.components.try_emplace({d->Generator().value("namespace", ""),
                                  d->Generator().value("key", "")},
                                 state.parts[i].name);
      // Only a document that says something is wrong reads a name nothing
      // defines: the others' expressions are not compiled for it.
      bool wrong = !d->ExprProblems().empty();
      for (const Parameter& p : d->GetParameters())
        wrong = wrong || !p.error.empty();
      for (const auto& f : d->GetFeatures())
        wrong = wrong || !f->GetError().empty();
      if (wrong)
        unresolved(NamesRead(*d));
    }
    if (AssemblyDocument* a = SlotAssembly(state, i);
        a != nullptr && !a->ExprProblems().empty())
      unresolved(NamesRead(*a));
  }
  return t;
}

bool ImportTarget::SameAs(const ImportTarget& now) const {
  const auto sameTable = [](const std::vector<Parameter>& a,
                            const std::vector<Parameter>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                      [](const Parameter& x, const Parameter& y) {
                        return x.name == y.name && x.expression == y.expression;
                      });
  };
  return projectGeneration == now.projectGeneration && nextId == now.nextId &&
         tabs == now.tabs && folders == now.folders &&
         sameTable(parameters, now.parameters) && tables == now.tables &&
         routeTypes == now.routeTypes && unresolved == now.unresolved &&
         components == now.components;
}

std::expected<ProjectImportRead, std::string>
ReadProjectImport(const ProjectImportRequest& request, ImportTarget target,
                  OpenProgress* progress) {
  try {
    return request.parts.empty() && !request.assembly.empty()
               ? ReadAssembly(request, std::move(target), progress)
               : ReadParts(request, std::move(target), progress);
  } catch (const std::exception& e) {
    return std::unexpected(std::string(e.what()));
  }
}

std::expected<ProjectImportReport, std::string>
LandProjectImport(AppState& state, ProjectImportRead&& read) {
  if (!read.target.SameAs(TakeImportTarget(state)))
    return std::unexpected(
        "this project's tabs, folders, variables, tables or route types "
        "changed while '" +
        read.report.path +
        "' was read, and the names and ids chosen may no longer be free; "
        "nothing was imported, so call it again");
  // From here the open project changes.
  auto documents = std::make_shared<ImportedDocuments>();
  documents->folders = read.folders;
  ProjectVarSnapshot undo;
  undo.params = state.projectParameters;
  undo.tables = state.projectTables;
  undo.templates = state.projectTemplates;
  undo.routeTypes = state.projectRouteTypes;
  undo.stamp = NextActionStamp();
  undo.imported = documents;
  state.projectVarHistory.undo.push_back(std::move(undo));
  state.projectVarHistory.redo.clear();

  state.projectParameters = std::move(read.scope->parameters);
  state.projectSymbols = std::move(read.scope->symbols);
  state.projectTables.insert(state.projectTables.end(),
                             std::make_move_iterator(read.tables.begin()),
                             std::make_move_iterator(read.tables.end()));
  state.projectRouteTypes.insert(
      state.projectRouteTypes.end(),
      std::make_move_iterator(read.routeTypes.begin()),
      std::make_move_iterator(read.routeTypes.end()));
  if (!read.parameters.empty() || !read.tables.empty())
    for (size_t i = 0; i < state.parts.size(); i++)
      if (Document* d = SlotDoc(state, i))
        d->RefreshSymbols(); // a new variable is one it may name
  documents->held = std::move(read.slots);
  for (const PartSlot& s : documents->held)
    documents->ids.push_back(s.id);
  documents->here = false;
  MoveImported(state, *documents, true);
  state.nextPartId = read.nextId;
  if (read.solve)
    (void)SolveAssembliesPlacing(state, {}, /*exprs=*/true);
  LOG_INFO("edit: import {} document(s) from {}", documents->ids.size(),
           read.report.path);
  return std::move(read.report);
}

std::expected<ProjectImportReport, std::string>
ImportFromProject(AppState& state, const ProjectImportRequest& request) {
  auto read = ReadProjectImport(request, TakeImportTarget(state));
  if (!read)
    return std::unexpected(read.error());
  return LandProjectImport(state, std::move(*read));
}

std::expected<std::vector<ImportedDocument>, std::string>
ImportParts(AppState& state, const std::string& path,
            const std::vector<std::string>& names) {
  auto report = ImportFromProject(state, {path, names, {}, {}});
  if (!report)
    return std::unexpected(report.error());
  return std::move(report->documents);
}

std::expected<std::vector<std::string>, std::string>
ListProjectAssemblies(const std::string& path) {
  const auto src = OpenSource(path);
  if (!src)
    return std::unexpected(src.error());
  return src->NamesOf("assembly");
}

// ---- Undo ----------------------------------------------------------------

std::vector<std::string> ImportStillUsedBy(AppState& state,
                                           const ImportedDocuments& documents,
                                           const ProjectVarSnapshot& after) {
  const std::set<uint64_t> ids(documents.ids.begin(), documents.ids.end());
  std::set<std::string> variables;
  for (const Parameter& p : state.projectParameters)
    variables.insert(p.name);
  for (const Parameter& p : after.params)
    variables.erase(p.name);
  std::vector<lookuptable::Table> tables;
  for (const lookuptable::Table& t : state.projectTables)
    if (lookuptable::Find(after.tables, t.name) == nullptr)
      tables.push_back(t);
  std::set<std::string> types;
  for (const route::RouteType& t : state.projectRouteTypes)
    types.insert(t.name);
  for (const route::RouteType& t : after.routeTypes)
    types.erase(t.name);

  std::vector<std::string> out;
  const auto uses = [&](const std::string& what, const std::string& in) {
    out.push_back(what + " in '" + in + "'");
  };
  bool other = false; // a tab that is not the import's
  for (size_t i = 0; i < state.parts.size(); i++) {
    const std::string& tab = state.parts[i].name;
    if (ids.contains(state.parts[i].id))
      continue;
    other = true;
    const auto ref = [&](const std::string& what, uint64_t& id) {
      if (ids.contains(id))
        uses(what, tab);
    };
    std::vector<std::string> texts;
    std::set<std::string> names;
    const auto slot = [&](const std::string&, const ExprSlot& s) {
      if (s.Bound())
        texts.push_back(s.Expr());
    };
    if (Document* d = SlotDoc(state, i)) {
      docrefs::Visit(*d, ref);
      names = NamesRead(*d, &texts);
    } else if (AssemblyDocument* a = SlotAssembly(state, i)) {
      docrefs::Visit(*a, ref);
      names = NamesRead(*a, &texts);
      for (const Route& r : a->GetRoutes()) {
        bool uses1 = types.contains(r.type) || types.contains(r.sleeve);
        for (const RouteWire& w : r.wires)
          uses1 = uses1 || types.contains(w.type);
        if (uses1)
          uses("the type of route '" + r.name + "'", tab);
      }
    } else if (DrawingDocument* d = SlotDrawing(state, i)) {
      for (const DrawingView& v : d->GetViews())
        if (ids.contains(v.sourceDocId))
          uses("view '" + v.name + "'", tab);
      d->VisitExprs(slot);
    } else if (cam::JobDocument* j = SlotJob(state, i)) {
      for (const cam::JobPart& p : j->GetParts())
        if (ids.contains(p.sourceDocId))
          uses("part '" + p.name + "'", tab);
      j->VisitExprs(slot);
    } else if (const fem::SimDocument* s = SlotSim(state, i)) {
      if (ids.contains(s->Subject().docId))
        uses("the subject", tab);
    }
    if (names.empty() && !texts.empty()) {
      NamesIn in;
      for (const std::string& t : texts)
        in.Text(t);
      names = std::move(in.names);
    }
    for (const std::string& n : names)
      if (variables.contains(n)) {
        uses("the variable '" + n + "'", tab);
        break;
      }
    for (const lookuptable::Table& t : tables)
      if (std::any_of(texts.begin(), texts.end(), [&](const std::string& s) {
            return ExprReadsTable(s, t.name);
          }))
        uses("the table '" + t.name + "'", tab);
  }
  for (const req::Requirement& r : state.requirements) {
    bool about = ids.contains(r.Document());
    for (const std::string& v : variables)
      about = about || req::ReadsName(r, v);
    if (about)
      out.push_back("requirement '" + r.name + "'");
  }
  if (!other)
    out.push_back("the project itself, which would hold no document");
  return out;
}

void MoveImported(AppState& state, ImportedDocuments& documents, bool here) {
  if (documents.here == here)
    return;
  documents.here = here;
  if (here) {
    for (const std::string& f : documents.folders)
      if (std::find(state.tabFolders.begin(), state.tabFolders.end(), f) ==
          state.tabFolders.end())
        state.tabFolders.push_back(f);
    for (PartSlot& slot : documents.held) {
      if (slot.doc) {
        slot.doc->SetProjectSymbols(&state.projectSymbols);
        slot.doc->SetProjectParameters(&state.projectParameters);
      }
      state.parts.push_back(std::move(slot));
    }
    documents.held.clear();
    state.projectMetaDirty = true;
    return;
  }
  const std::set<uint64_t> ids(documents.ids.begin(), documents.ids.end());
  // Another tab first, so AppState always holds a live document.
  if (const auto active = static_cast<size_t>(state.activePart);
      active < state.parts.size() && ids.contains(state.parts[active].id))
    for (size_t i = 0; i < state.parts.size(); i++)
      if (!ids.contains(state.parts[i].id)) {
        SetActivePart(state, i);
        break;
      }
  const uint64_t front = state.parts[state.activePart].id;
  std::vector<PartSlot> kept;
  for (PartSlot& slot : state.parts) {
    if (!ids.contains(slot.id)) {
      kept.push_back(std::move(slot));
      continue;
    }
    // Its tessellation and GPU assets go with the tab, as a deletion's do.
    EvictPartRenderCache(state, slot.id);
    documents.held.push_back(std::move(slot));
  }
  state.parts = std::move(kept);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].id == front)
      state.activePart = static_cast<int>(i);
  for (const std::string& f : documents.folders)
    if (std::none_of(state.parts.begin(), state.parts.end(),
                     [&](const PartSlot& s) { return s.folder == f; }))
      std::erase(state.tabFolders, f);
  state.projectMetaDirty = true;
}

} // namespace ui
