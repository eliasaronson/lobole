// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A renderer's instances by id (docs/rendering/README.md#instance-ids): ids
// handed out increasing and never reused, each item in the order it was
// added. A removed item leaves a hole, so the slots of the others hold
// while a sync removes and adds; once the holes outnumber the items (and
// there are more than a few thousand) they are squeezed out, the order
// kept. Before, the holes stayed for the process's life: every full resync
// of a 4,000-leaf assembly appended 4,000 mesh and 8,000 outline slots,
// which each frame's loops and draw-cache key walked.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace render {

template <class T> class IdSlots {
public:
  // Every slot, a hole null; iterate as a vector.
  auto begin() { return m_items.begin(); }
  auto end() { return m_items.end(); }
  auto begin() const { return m_items.begin(); }
  auto end() const { return m_items.end(); }
  size_t size() const { return m_items.size(); }
  bool empty() const { return m_items.empty(); }

  // `id` must be above every id added before.
  void Add(uint32_t id, std::unique_ptr<T> item) {
    m_items.push_back(std::move(item));
    m_ids.push_back(id);
  }
  // The item `id` names; null when it was removed or never added.
  T* Find(uint32_t id) const {
    const auto it = std::lower_bound(m_ids.begin(), m_ids.end(), id);
    if (it == m_ids.end() || *it != id)
      return nullptr;
    return m_items[static_cast<size_t>(it - m_ids.begin())].get();
  }
  // Frees the item `id` names; a no-op for one that is not here.
  void Remove(uint32_t id) {
    const auto it = std::lower_bound(m_ids.begin(), m_ids.end(), id);
    if (it == m_ids.end() || *it != id)
      return;
    std::unique_ptr<T>& item = m_items[static_cast<size_t>(it - m_ids.begin())];
    if (!item)
      return;
    item.reset();
    if (++m_holes > kMinHoles && 2 * m_holes > m_items.size())
      Compact();
  }
  void Clear() {
    m_items.clear();
    m_ids.clear();
    m_holes = 0;
  }
  size_t Holes() const { return m_holes; }

private:
  static constexpr size_t kMinHoles = 4096;
  void Compact() {
    size_t to = 0;
    for (size_t from = 0; from < m_items.size(); from++)
      if (m_items[from]) {
        m_items[to] = std::move(m_items[from]);
        m_ids[to] = m_ids[from];
        to++;
      }
    m_items.resize(to);
    m_ids.resize(to);
    m_items.shrink_to_fit();
    m_ids.shrink_to_fit();
    m_holes = 0;
  }
  std::vector<std::unique_ptr<T>> m_items;
  std::vector<uint32_t> m_ids;
  size_t m_holes = 0;
};

} // namespace render
