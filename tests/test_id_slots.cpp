// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A renderer's instances by id (src/render/IdSlots.h,
// docs/rendering/README.md#instance-ids): a full resync removes every
// instance and adds them again, and the holes the removed ones left stayed
// for the process's life -- the FS car's rack set to 200 new values, each
// drawn, left 830,000 mesh slots and 1.7 million outline slots behind 4,000
// and 8,000 live ones, each walked every frame. They are squeezed out, the
// ids and the order kept.

#include "render/IdSlots.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <memory>
#include <vector>

TEST_CASE("Instance slots stay bounded through full resyncs, ids and order "
          "kept",
          "[render][memory]") {
  render::IdSlots<int> slots;
  uint32_t next = 100; // above an earlier renderer's ids
  // One instance that lives through every resync, then 5000 a resync.
  const uint32_t kept = ++next;
  slots.Add(kept, std::make_unique<int>(-1));
  std::vector<uint32_t> live;
  for (int sync = 0; sync < 50; sync++) {
    for (uint32_t id : live)
      slots.Remove(id);
    live.clear();
    for (int i = 0; i < 5000; i++) {
      live.push_back(++next);
      slots.Add(live.back(), std::make_unique<int>(sync * 5000 + i));
    }
    // Never more than the live ones and the holes a compaction waits for.
    CHECK(slots.size() <= 2 * (live.size() + 1) + 4096);
  }
  // Every live id finds its own item, a removed one nothing.
  REQUIRE(slots.Find(kept) != nullptr);
  CHECK(*slots.Find(kept) == -1);
  for (size_t i = 0; i < live.size(); i++) {
    REQUIRE(slots.Find(live[i]) != nullptr);
    CHECK(*slots.Find(live[i]) == 49 * 5000 + static_cast<int>(i));
  }
  CHECK(slots.Find(live.front() - 1) == nullptr);
  CHECK(slots.Find(next + 1) == nullptr);
  CHECK(slots.Find(0) == nullptr);
  // The order they were added in, holes skipped: what the draw walks.
  std::vector<int> order;
  for (const auto& item : slots)
    if (item)
      order.push_back(*item);
  REQUIRE(order.size() == live.size() + 1);
  CHECK(order.front() == -1);
  for (size_t i = 1; i < order.size(); i++)
    CHECK(order[i] == 49 * 5000 + static_cast<int>(i - 1));
  // Removing twice, or what was never there, changes nothing.
  slots.Remove(kept);
  const size_t holes = slots.Holes();
  slots.Remove(kept);
  slots.Remove(12345678);
  CHECK(slots.Holes() == holes);
}
