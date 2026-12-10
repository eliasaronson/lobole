// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

// A fingerprint of everything a frame draws, so an idle window whose frame
// would come out the same as the one on screen does not draw it again
// (docs/rendering/frame-pacing.md#an-unchanged-frame-is-not-drawn).
//
// Each scene renderer feeds it what its Render() reads
// (SceneRenderer::HashContent), the frame loop adds the view, the prepass
// settings and the interface's draw data. Equal keys mean the same commands
// over the same data, so the same pixels. A collision would keep a stale
// frame on screen until the next change, which at 64 bits is not a case.
//
// Fed raw bytes, so a struct with padding may hash differently for equal
// values: that only costs a redraw, never a stale frame.
namespace render {

class FrameKey {
public:
  void Bytes(const void* data, size_t size) {
    const auto* p = static_cast<const unsigned char*>(data);
    size_t i = 0;
    for (; i + 8 <= size; i += 8) {
      uint64_t w;
      std::memcpy(&w, p + i, 8);
      Mix(w);
    }
    uint64_t tail = 0;
    if (i < size)
      std::memcpy(&tail, p + i, size - i);
    Mix(tail ^ (static_cast<uint64_t>(size) << 56));
  }

  template <class T> void Pod(const T& value) {
    static_assert(std::is_trivially_copyable_v<T>,
                  "FrameKey::Pod hashes bytes; give it plain data");
    Bytes(&value, sizeof(T));
  }

  template <class T> void Vector(const std::vector<T>& values) {
    static_assert(std::is_trivially_copyable_v<T>,
                  "FrameKey::Vector hashes bytes; give it plain data");
    Pod(values.size());
    if (!values.empty())
      Bytes(values.data(), values.size() * sizeof(T));
  }

  // State whose next draw differs from the last even though nothing here
  // can say how (a pending upload, a silhouette pass waiting to run): a
  // value no other frame has, so this frame draws.
  void Unique() {
    static std::atomic<uint64_t> s_unique{0};
    Mix(0x9E3779B97F4A7C15ull ^ ++s_unique);
    Mix(reinterpret_cast<uintptr_t>(this));
  }

  [[nodiscard]] uint64_t Value() const { return Finish(m_h); }

private:
  void Mix(uint64_t w) {
    m_h ^= Finish(w + 0x9E3779B97F4A7C15ull + m_n++);
    m_h = (m_h << 27 | m_h >> 37) * 0x94D049BB133111EBull;
  }
  static uint64_t Finish(uint64_t x) {
    x ^= x >> 30;
    x *= 0xBF58476D1CE4E5B9ull;
    x ^= x >> 27;
    x *= 0x94D049BB133111EBull;
    x ^= x >> 31;
    return x;
  }
  uint64_t m_h = 0x243F6A8885A308D3ull;
  uint64_t m_n = 0;
};

} // namespace render
