// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/UndoMemory.h"

#include "common/Logger.h"
#include "core/SolvedSketches.h"
#include "core/fem/Calculix.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/ProjectActions.h"
#include "ui/ProjectImport.h"

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

namespace ui {

namespace {

size_t StepBytes(const std::vector<AssemblySnapshot>& steps, size_t i) {
  return steps[i].BytesBeside(i + 1 < steps.size() ? &steps[i + 1] : nullptr);
}
size_t StepBytes(const std::vector<DrawingDocument>& steps, size_t i) {
  size_t n = sizeof(DrawingDocument) +
             steps[i].GetNotes().size() * sizeof(DrawingNote);
  for (const DrawingView& v : steps[i].GetViews())
    n += HeapBytes(DocumentIO::DrawingViewToJson(v));
  for (const DrawingDim& d : steps[i].GetDims())
    n += HeapBytes(DocumentIO::DrawingDimToJson(d));
  return n;
}
size_t StepBytes(const std::vector<cam::JobDocument>& steps, size_t i) {
  size_t n = sizeof(cam::JobDocument);
  for (const cam::Setup& s : steps[i].GetSetups())
    n += HeapBytes(DocumentIO::CamSetupToJson(s));
  return n;
}
size_t StepBytes(const std::vector<fem::SimDocument>& steps, size_t i) {
  size_t n = sizeof(fem::SimDocument); // its results and meshes are shared
  for (const fem::Study& s : steps[i].GetStudies())
    n += HeapBytes(DocumentIO::StudyToJson(s));
  return n;
}
size_t StepBytes(const std::vector<std::unique_ptr<Command>>& steps, size_t i) {
  return sizeof(Command) + steps[i]->Description().size() +
         steps[i]->HeldBytes();
}
size_t StepBytes(const std::vector<CatalogSnapshot>& steps, size_t i) {
  return sizeof(CatalogSnapshot) + HeapBytes(steps[i].entries);
}
size_t StepBytes(const std::vector<ProjectVarSnapshot>& steps, size_t i) {
  const ProjectVarSnapshot& s = steps[i];
  size_t n = sizeof(s) + s.routeTypes.size() * sizeof(route::RouteType);
  for (const Parameter& p : s.params)
    n += sizeof(p) + p.name.size() + p.expression.size() + p.comment.size();
  for (const lookuptable::Table& t : s.tables)
    n += HeapBytes(lookuptable::ToJson(t));
  for (const tmpl::Template& t : s.templates)
    n += HeapBytes(tmpl::ToJson(t));
  for (const auto& f : s.features)
    n += sizeof(f) + HeapBytes(f.json);
  for (const auto& p : s.partParams)
    n += sizeof(p) + p.params.size() * sizeof(Parameter);
  for (const auto& [part, sketches] : s.solved)
    n += sketches->HeldBytes();
  // An import undone holds the documents it brought.
  if (s.imported)
    for (const PartSlot& held : s.imported->held)
      if (held.doc) {
        n += HeapBytes(held.doc->GetBodies());
        for (const auto& f : held.doc->GetFeatures())
          n += HeapBytes(f.get());
      }
  if (s.layout)
    n += s.layout->tabs.size() * sizeof(TabLayout::Tab);
  return n;
}

// One history of one tab: its steps in the order they were made, and its
// redo. `redoStamp` is the newest action's on redo -- the first undone, which
// needs all the others redone before it, so redo goes whole or not at all.
struct Stack {
  std::vector<uint64_t> undo;
  std::vector<size_t> undoBytes;
  uint64_t redoStamp = 0;
  size_t redoBytes = 0;
  std::function<void(size_t)> dropOldest;
  std::function<void()> dropRedo;
};

// The steps as they stand, each one's size worked out once: a step does not
// change once another is made after it, and the newest is asked again.
class Sizes {
public:
  explicit Sizes(AppState& state) : m_kept(state.undoStepBytes) {}
  ~Sizes() { m_kept = std::move(m_now); }
  template <class Steps>
  size_t Of(const Steps& steps, size_t i, uint64_t stamp, bool redo) {
    const uint64_t key = stamp * 2 + (redo ? 1 : 0);
    size_t bytes = 0;
    if (const auto it = m_kept.find(key);
        it != m_kept.end() && i + 1 < steps.size())
      bytes = it->second;
    else
      bytes = StepBytes(steps, i);
    if (i + 1 < steps.size())
      m_now[key] = bytes;
    return bytes;
  }

private:
  std::unordered_map<uint64_t, size_t>& m_kept;
  std::unordered_map<uint64_t, size_t> m_now;
};

template <class Steps, class StampOf>
void Read(Stack& s, Sizes& sizes, const Steps& undo, const Steps& redo,
          const StampOf& undoStamp, const StampOf& redoStamp) {
  s.undo.reserve(undo.size());
  for (size_t i = 0; i < undo.size(); i++) {
    s.undo.push_back(undoStamp(i));
    s.undoBytes.push_back(sizes.Of(undo, i, s.undo.back(), false));
  }
  for (size_t i = 0; i < redo.size(); i++) {
    const uint64_t stamp = redoStamp(i);
    s.redoStamp = std::max(s.redoStamp, stamp);
    s.redoBytes += sizes.Of(redo, i, stamp, true);
  }
}

using StampAt = std::function<uint64_t(size_t)>;

// A history kept as snapshots with their stamps beside them.
template <class History>
void AddSnapshots(std::vector<Stack>& out, Sizes& sizes, History& h) {
  if (h.undo.empty() && h.redo.empty())
    return;
  Stack& s = out.emplace_back();
  Read(s, sizes, h.undo, h.redo, StampAt([&](size_t i) {
         return i < h.undoStamps.size() ? h.undoStamps[i] : 0;
       }),
       StampAt([&](size_t i) {
         return i < h.redoStamps.size() ? h.redoStamps[i] : 0;
       }));
  s.dropOldest = [&h](size_t n) {
    const auto k = static_cast<std::ptrdiff_t>(n);
    if constexpr (requires { h.partSteps; })
      for (size_t i = 0; i < n; i++)
        h.partSteps.erase(h.undoStamps[i]);
    h.undo.erase(h.undo.begin(), h.undo.begin() + k);
    h.undoStamps.erase(h.undoStamps.begin(), h.undoStamps.begin() + k);
  };
  s.dropRedo = [&h] {
    if constexpr (requires { h.partSteps; })
      for (const uint64_t stamp : h.redoStamps)
        h.partSteps.erase(stamp);
    h.redo.clear();
    h.redoStamps.clear();
  };
}

// The project's own, each step carrying its stamp.
template <class History>
void AddStamped(std::vector<Stack>& out, Sizes& sizes, History& h) {
  if (h.undo.empty() && h.redo.empty())
    return;
  Stack& s = out.emplace_back();
  Read(s, sizes, h.undo, h.redo,
       StampAt([&](size_t i) { return h.undo[i].stamp; }),
       StampAt([&](size_t i) { return h.redo[i].stamp; }));
  s.dropOldest = [&h](size_t n) {
    h.undo.erase(h.undo.begin(),
                 h.undo.begin() + static_cast<std::ptrdiff_t>(n));
  };
  s.dropRedo = [&h] { h.redo.clear(); };
}

void AddCommands(std::vector<Stack>& out, Sizes& sizes, CommandStack* cs) {
  if (cs == nullptr || (!cs->CanUndo() && !cs->CanRedo()))
    return;
  Stack& s = out.emplace_back();
  Read(s, sizes, cs->UndoSteps(), cs->RedoSteps(),
       StampAt([cs](size_t i) { return cs->UndoSteps()[i]->Stamp(); }),
       StampAt([cs](size_t i) { return cs->RedoSteps()[i]->Stamp(); }));
  s.dropOldest = [cs](size_t n) { cs->DropOldest(n); };
  s.dropRedo = [cs] { cs->DropRedo(); };
}

std::vector<Stack> Stacks(AppState& state) {
  Sizes sizes(state);
  std::vector<Stack> out;
  AddCommands(out, sizes, state.commands.get());
  AddSnapshots(out, sizes, state.assemblyHistory);
  AddSnapshots(out, sizes, state.drawingHistory);
  AddSnapshots(out, sizes, state.jobHistory);
  AddSnapshots(out, sizes, state.simHistory);
  for (PartSlot& slot : state.parts) {
    AddCommands(out, sizes, slot.commands.get());
    AddSnapshots(out, sizes, slot.history);
    AddSnapshots(out, sizes, slot.drawingHistory);
    AddSnapshots(out, sizes, slot.jobHistory);
    AddSnapshots(out, sizes, slot.simHistory);
  }
  AddStamped(out, sizes, state.catalogHistory);
  AddStamped(out, sizes, state.projectVarHistory);
  return out;
}

size_t Held(const std::vector<Stack>& stacks) {
  size_t n = 0;
  for (const Stack& s : stacks) {
    n += s.redoBytes;
    for (const size_t b : s.undoBytes)
      n += b;
  }
  return n;
}

// The actions made of steps in several tabs, each the oldest and newest stamp
// of its steps.
std::vector<std::pair<uint64_t, uint64_t>> JointSteps(const AppState& state) {
  std::vector<std::pair<uint64_t, uint64_t>> out;
  const auto add = [&](const AssemblyHistory& h) {
    for (const auto& [stamp, parts] : h.partSteps) {
      std::pair<uint64_t, uint64_t> span{stamp, stamp};
      for (const auto& part : parts) {
        span.first = std::min(span.first, part.second);
        span.second = std::max(span.second, part.second);
      }
      out.push_back(span);
    }
  };
  add(state.assemblyHistory);
  for (const PartSlot& slot : state.parts)
    add(slot.history);
  return out;
}

} // namespace

uint64_t UndoMemoryLimit(const AppState& state) {
  if (state.settings.undoMemoryMb > 0.0)
    return static_cast<uint64_t>(state.settings.undoMemoryMb * 1e6);
  static const uint64_t ceiling = fem::MemoryCeilingBytes();
  return ceiling / 16;
}

size_t UndoMemoryHeld(AppState& state) { return Held(Stacks(state)); }

size_t TrimUndoHistory(AppState& state) {
  const uint64_t limit = UndoMemoryLimit(state);
  const std::pair<uint64_t, uint64_t> now{LastActionStamp(), limit};
  if (limit == 0 || state.undoTrimmed == now)
    return 0;
  state.undoTrimmed = now;
  std::vector<Stack> stacks = Stacks(state);
  const size_t held = Held(stacks);
  if (held <= limit)
    return 0;

  struct Item {
    uint64_t stamp = 0;
    size_t bytes = 0;
  };
  std::vector<Item> items;
  for (const Stack& s : stacks) {
    for (size_t i = 0; i < s.undo.size(); i++)
      items.push_back({s.undo[i], s.undoBytes[i]});
    if (s.redoBytes > 0)
      items.push_back({s.redoStamp, s.redoBytes});
  }
  std::sort(items.begin(), items.end(),
            [](const Item& a, const Item& b) { return a.stamp < b.stamp; });

  // Every step up to one action goes: `cutoff`, short of the newest. A tenth
  // more than the limit asks, so that a history at its limit is not cut again
  // at every edit.
  const auto joint = JointSteps(state);
  // The step undo would take next, or with all of them undone the redo that
  // holds them.
  uint64_t newest = 0;
  for (const Stack& s : stacks)
    if (!s.undo.empty())
      newest = std::max(newest, s.undo.back());
  if (newest == 0)
    newest = items.back().stamp;
  for (const auto& [from, to] : joint)
    if (from <= newest && newest <= to)
      newest = from;
  const size_t keep = limit - limit / 10;
  size_t left = held;
  uint64_t cutoff = 0;
  for (const Item& it : items) {
    if (left <= keep || it.stamp >= newest)
      break;
    left -= it.bytes;
    cutoff = it.stamp;
  }
  // An action across tabs goes whole, or stays whole where the newest would
  // go with it.
  const auto settle = [&](bool grow) {
    for (bool moved = true; moved;) {
      moved = false;
      for (const auto& [from, to] : joint)
        if (from <= cutoff && cutoff < to) {
          cutoff = grow ? to : from - 1;
          moved = true;
        }
    }
  };
  settle(true);
  if (cutoff >= newest) {
    cutoff = newest - 1;
    settle(false);
  }

  size_t dropped = 0;
  for (Stack& s : stacks) {
    const size_t n = static_cast<size_t>(
        std::upper_bound(s.undo.begin(), s.undo.end(), cutoff) -
        s.undo.begin());
    if (n > 0)
      s.dropOldest(n);
    dropped += n;
    if (s.redoStamp > 0 && s.redoStamp <= cutoff) {
      s.dropRedo();
      dropped++;
    }
  }
  if (dropped == 0)
    return 0;
  LOG_INFO("undo: the {} oldest step(s) dropped, the history held {} MB of the "
           "{} MB it may (undo_memory_mb)",
           dropped, held / 1000000, limit / 1000000);
  ReturnFreedHeap();
  return dropped;
}

} // namespace ui
