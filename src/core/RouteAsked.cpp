// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteAsked.h"

#include "core/InputHash.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace route {

namespace {

constexpr double kCellMm = 8.0;
constexpr size_t kBlock = 24;
// A leaf's box is the exact shape's and its mesh a float's rounding off it.
constexpr double kMarginMm = 1e-3;

uint64_t CellOf(const glm::dvec3& p) {
  const auto at = [](double v) {
    return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v / kCellMm)) +
                                 (1 << 20)) &
           0x1fffffu;
  };
  return (at(p.x) << 42) | (at(p.y) << 21) | at(p.z);
}

float Down(double v) {
  return std::nextafter(static_cast<float>(v),
                        -std::numeric_limits<float>::infinity());
}
float Up(double v) {
  return std::nextafter(static_cast<float>(v),
                        std::numeric_limits<float>::infinity());
}

double Gap2(const glm::vec3& lo, const glm::vec3& hi, const Box& b) {
  const glm::dvec3 d = glm::max(
      glm::max(glm::dvec3(lo) - b.hi, b.lo - glm::dvec3(hi)), glm::dvec3(0.0));
  return glm::dot(d, d);
}

void HashPoint(inputhash::Hasher& h, const glm::dvec3& p) {
  h.F64(p.x);
  h.F64(p.y);
  h.F64(p.z);
}

} // namespace

bool Asked::Layer::Near(const Box& b, double extraMm) const {
  if (b.Empty())
    return false;
  const auto within = [&](const auto& c) {
    const double r = static_cast<double>(c.reach) + extraMm + kMarginMm;
    return Gap2(c.lo, c.hi, b) <= r * r;
  };
  for (const Block& bl : blocks) {
    if (!within(bl))
      continue;
    for (uint32_t i = 0; i < bl.count; i++)
      if (within(cells[bl.start + i]))
        return true;
  }
  return false;
}

uint64_t Asked::KeyOver(const std::vector<const FieldLeaf*>& bodyLeaves,
                        const std::vector<FieldLeaf>& tubes) const {
  inputhash::Hasher h;
  uint64_t n = 0;
  for (const FieldLeaf* l : bodyLeaves)
    if (bodies.Near(l->box, l->deflectionMm)) {
      h.U64(l->identity);
      n++;
    }
  h.U64(n);
  // whether another route is in the region at all: the solve answers a row
  // for it then
  h.U64(tubes.empty() ? 0 : 1);
  std::vector<const FieldLeaf*> order;
  for (const FieldLeaf& t : tubes)
    order.push_back(&t);
  std::stable_sort(order.begin(), order.end(),
                   [](const FieldLeaf* a, const FieldLeaf* b) {
                     return LeafBefore(*a, *b);
                   });
  for (const FieldLeaf* t : order) {
    const TubeLine& line = *t->tube;
    const double outer = line.radiusMm + line.padMm + line.deflectionMm;
    if (!runs.Near(t->box, 0.0))
      continue;
    uint64_t within = 0;
    inputhash::Hasher s;
    const size_t segs =
        line.points.size() > 1 ? line.points.size() - 1 : line.points.size();
    for (size_t c = 0; c < line.chunks.size(); c++) {
      if (!runs.Near(line.chunks[c], outer))
        continue;
      for (size_t i = c * TubeLine::kChunk;
           i < std::min((c + 1) * TubeLine::kChunk, segs); i++) {
        const glm::dvec3& a = line.points[i];
        const glm::dvec3& b =
            line.points[std::min(i + 1, line.points.size() - 1)];
        Box box;
        box.Add(a);
        box.Add(b);
        if (!runs.Near(box, outer))
          continue;
        HashPoint(s, a);
        HashPoint(s, b);
        s.U64(i < line.shared.size() && line.shared[i] ? 1 : 0);
        within++;
      }
    }
    if (within == 0)
      continue;
    h.U64(t->route);
    h.U64(t->body);
    h.Str(t->path);
    h.F64(line.radiusMm);
    h.F64(line.padMm);
    h.F64(line.deflectionMm);
    h.U64(static_cast<uint64_t>(t->bundle));
    h.U64(within);
    h.U64(s.Digest());
  }
  return h.Digest();
}

void AskedLog::Add(const std::vector<Probe>& pts, double reachMm, Measure m) {
  const auto into = [&](Cells& cells) {
    uint64_t last = 0;
    Cell* at = nullptr;
    for (const Probe& p : pts) {
      if (!p.measured)
        continue;
      const uint64_t k = CellOf(p.p);
      const double reach = std::max(0.0, reachMm + p.radius);
      if (at == nullptr || k != last) {
        const auto [it, fresh] = cells.try_emplace(k, Cell{p.p, p.p, reach});
        at = &it->second;
        last = k;
      }
      at->lo = glm::min(at->lo, p.p);
      at->hi = glm::max(at->hi, p.p);
      at->reach = std::max(at->reach, reach);
    }
  };
  if (m != Measure::Routes)
    into(m_bodies);
  if (m != Measure::Bodies)
    into(m_runs);
}

void AskedLog::Merge(const AskedLog& o) {
  const auto into = [](Cells& to, const Cells& from) {
    for (const auto& [k, c] : from) {
      const auto [it, fresh] = to.try_emplace(k, c);
      if (fresh)
        continue;
      it->second.lo = glm::min(it->second.lo, c.lo);
      it->second.hi = glm::max(it->second.hi, c.hi);
      it->second.reach = std::max(it->second.reach, c.reach);
    }
  };
  into(m_bodies, o.m_bodies);
  into(m_runs, o.m_runs);
}

Asked::Layer AskedLog::Frozen(const Cells& cells) {
  Asked::Layer out;
  // Along a coarse grid's cells, so a block's box is a small one; by the
  // cell itself within, so the order is not the map's.
  std::vector<std::pair<uint64_t, const Cell*>> order;
  order.reserve(cells.size());
  for (const auto& [k, c] : cells)
    order.push_back({k, &c});
  const auto coarse = [](uint64_t k) {
    const uint64_t m = 0x1ffffcu; // four cells a side
    return k & ((m << 42) | (m << 21) | m);
  };
  std::sort(order.begin(), order.end(), [&](const auto& a, const auto& b) {
    const uint64_t ca = coarse(a.first), cb = coarse(b.first);
    return ca != cb ? ca < cb : a.first < b.first;
  });
  out.cells.reserve(order.size());
  uint64_t in = 0;
  for (const auto& [k, c] : order) {
    Asked::Cell f;
    f.lo = {Down(c->lo.x), Down(c->lo.y), Down(c->lo.z)};
    f.hi = {Up(c->hi.x), Up(c->hi.y), Up(c->hi.z)};
    f.reach = Up(c->reach);
    if (out.blocks.empty() || coarse(k) != in ||
        out.blocks.back().count >= kBlock) {
      out.blocks.push_back(
          {f.lo, f.hi, f.reach, static_cast<uint32_t>(out.cells.size()), 0});
      in = coarse(k);
    }
    Asked::Layer::Block& b = out.blocks.back();
    b.lo = glm::min(b.lo, f.lo);
    b.hi = glm::max(b.hi, f.hi);
    b.reach = std::max(b.reach, f.reach);
    b.count++;
    out.cells.push_back(f);
  }
  return out;
}

Asked AskedLog::Freeze() const {
  Asked out;
  out.bodies = Frozen(m_bodies);
  out.runs = Frozen(m_runs);
  return out;
}

uint64_t NodesKey(const Resolution& res) {
  inputhash::Hasher h;
  for (const ResolvedNode& n : res.nodes) {
    h.U64(n.id);
    h.Str(n.label);
    h.U64(n.stop ? 1 : 0);
    HashPoint(h, n.at);
    HashPoint(h, n.z);
    h.F64(n.boreMm.value_or(-1.0));
    h.F64(n.stubMm.value_or(-1.0));
    h.F64(n.internalMm.value_or(-1.0));
    h.F64(n.radiusMm);
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 4; r++)
        h.F64(n.frame[c][r]);
    h.F64(n.swivelDeg);
    h.U64(n.hasSwivelAxis ? 1 : 0);
    HashPoint(h, n.swivelAxis);
  }
  return h.Digest();
}

uint64_t RunStore::KeyOf(const Route& r, const Resolution& res,
                         const std::vector<SteerSeed>* seeds, bool field) {
  inputhash::Hasher h;
  h.U64(field ? 1 : 0);
  h.U64(r.id);
  h.U64(res.key);
  h.U64(NodesKey(res));
  // what a caller changes on the route after it was resolved (a run held at
  // a length, or measured taut)
  h.F64(r.fixedLengthMm.value_or(-1.0));
  h.F64(r.slackPct.value_or(-1.0));
  h.U64(r.spans.size());
  for (const RouteSpan& s : r.spans) {
    h.U64(s.from);
    h.U64(s.to);
    h.F64(s.slackPct.value_or(-1.0));
    h.F64(s.lengthMm.value_or(-1.0));
  }
  h.U64(seeds ? seeds->size() : 0);
  if (seeds)
    for (const SteerSeed& s : *seeds) {
      HashPoint(h, s.at);
      h.Str(s.body);
    }
  return h.Digest();
}

std::shared_ptr<const Solved>
RunStore::Find(uint64_t key, const std::function<bool(const Solved&)>& same) {
  std::vector<std::shared_ptr<const Solved>> runs;
  {
    std::lock_guard lock(m_mutex);
    const auto [lo, hi] = m_byKey.equal_range(key);
    for (auto it = lo; it != hi; ++it)
      runs.push_back(it->second->run);
  }
  for (const std::shared_ptr<const Solved>& run : runs)
    if (same(*run)) {
      std::lock_guard lock(m_mutex);
      const auto [lo, hi] = m_byKey.equal_range(key);
      for (auto it = lo; it != hi; ++it)
        if (it->second->run == run) {
          m_entries.splice(m_entries.begin(), m_entries, it->second);
          break;
        }
      return run;
    }
  return nullptr;
}

void RunStore::Add(uint64_t key, std::shared_ptr<const Solved> run) {
  if (!run)
    return;
  size_t bytes = sizeof(Solved) + 512;
  const auto points = [](const auto& b) {
    return (b.samples.size() + b.hermitePoints.size() +
            b.hermiteTangents.size()) *
               sizeof(glm::dvec3) +
           b.sampleS.size() * sizeof(double);
  };
  bytes += points(*run);
  for (const Solved::Branch& b : run->branches)
    bytes += points(b);
  if (run->asked)
    bytes += run->asked->Bytes();
  std::lock_guard lock(m_mutex);
  m_entries.push_front({key, std::move(run), bytes});
  m_byKey.emplace(key, m_entries.begin());
  m_bytes += bytes;
  while (m_bytes > kBytes && m_entries.size() > 1) {
    const auto last = std::prev(m_entries.end());
    const auto [lo, hi] = m_byKey.equal_range(last->key);
    for (auto it = lo; it != hi; ++it)
      if (it->second == last) {
        m_byKey.erase(it);
        break;
      }
    m_bytes -= last->bytes;
    m_entries.erase(last);
  }
}

void RunStore::Clear() {
  std::lock_guard lock(m_mutex);
  m_entries.clear();
  m_byKey.clear();
  m_bytes = 0;
}

size_t RunStore::Count() const {
  std::lock_guard lock(m_mutex);
  return m_entries.size();
}

RunStore& RunStore::Shared() {
  static RunStore store;
  return store;
}

StoredBuild BuildStored(const Route& r, const Section& section,
                        const Resolution& res, std::string* why,
                        const Surroundings* around,
                        const std::vector<SteerSeed>* seeds, bool wantField,
                        RunStore& store) {
  StoredBuild out;
  const bool clears = around != nullptr && r.clearanceMm.has_value();
  const uint64_t key = RunStore::KeyOf(r, res, seeds, clears);
  if (!clears) {
    out.run = store.Find(key, [](const Solved&) { return true; });
    out.reused = out.run != nullptr;
    if (!out.run) {
      out.run = Build(r, section, res, why, nullptr, seeds);
      store.Add(key, out.run);
    }
    return out;
  }
  const Leaves& all = *around->bodies;
  const auto tubesIn = [&](const Reach& reads, uint64_t* tubeKey) {
    return TubeLeaves(r, res.nodes, SizeOf(section), *around->before, reads,
                      tubeKey);
  };
  if (all.Error().empty()) {
    // one solve of these nodes reads one region: the candidates share it
    std::vector<const FieldLeaf*> bodies;
    std::vector<FieldLeaf> tubes;
    bool have = false;
    out.run = store.Find(key, [&](const Solved& run) {
      if (!run.asked)
        return false;
      if (!have) {
        bodies = all.Near(run.reads);
        tubes = tubesIn(run.reads, nullptr);
        have = true;
      }
      return run.asked->key == run.asked->KeyOver(bodies, tubes);
    });
    if (out.run) {
      out.reused = true;
      uint64_t tk = 0;
      std::vector<FieldLeaf> others = tubesIn(out.run->reads, &tk);
      out.fieldKey = CombineKeys(all.Key(out.run->reads), tk);
      if (wantField)
        out.field = WithTubes(all.Take(out.run->reads), std::move(others));
      return out;
    }
  }
  AskedLog log;
  std::vector<FieldLeaf> tubes;
  bool bounded = true; // each body's mesh within the deflection its leaf says
  const auto built = BuildAround(
      r, section, res, why,
      [&](const Reach& reads) -> std::shared_ptr<const Field> {
        uint64_t tk = 0;
        tubes = tubesIn(reads, &tk);
        out.fieldKey = CombineKeys(all.Key(reads), tk);
        if (!all.Error().empty())
          return nullptr; // unchecked, and the row says so
        const std::shared_ptr<const Field> bodies = all.Take(reads);
        for (const FieldLeaf& l : bodies->Leaves())
          bounded =
              bounded && (!l.mesh || l.mesh->Deflection() <= l.deflectionMm);
        out.field = WithTubes(bodies, tubes);
        return out.field;
      },
      seeds, &log);
  out.run = built;
  if (built && out.field && bounded) {
    auto asked = std::make_shared<Asked>(log.Freeze());
    asked->key = asked->KeyOver(all.Near(built->reads), tubes);
    auto kept = std::make_shared<Solved>(*built);
    kept->asked = std::move(asked);
    out.run = std::move(kept);
    store.Add(key, out.run);
  }
  return out;
}

} // namespace route
