// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/PngEncode.h"

#include "core/Parallel.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace png {

namespace {

// ---------------------------------------------------------------- checksums

constexpr uint32_t kAdlerBase = 65521;

uint32_t Adler32(const uint8_t* p, size_t n) {
  uint32_t a = 1, b = 0;
  while (n > 0) {
    // 5552 is the most bytes whose sums cannot overflow 32 bits before the
    // modulo (zlib's NMAX).
    const size_t k = std::min<size_t>(n, 5552);
    for (size_t i = 0; i < k; ++i) {
      a += p[i];
      b += a;
    }
    a %= kAdlerBase;
    b %= kAdlerBase;
    p += k;
    n -= k;
  }
  return (b << 16) | a;
}

// The Adler-32 of A followed by B, from each one's and B's length (zlib's
// adler32_combine): the bands' sums are taken in parallel and joined here.
uint32_t AdlerCombine(uint32_t a1, uint32_t a2, size_t len2) {
  const uint32_t rem = static_cast<uint32_t>(len2 % kAdlerBase);
  uint32_t s1 = a1 & 0xffff;
  uint32_t s2 = static_cast<uint32_t>((uint64_t(rem) * s1) % kAdlerBase);
  s1 += (a2 & 0xffff) + kAdlerBase - 1;
  s2 += (a1 >> 16) + (a2 >> 16) + kAdlerBase - rem;
  if (s1 >= kAdlerBase)
    s1 -= kAdlerBase;
  if (s1 >= kAdlerBase)
    s1 -= kAdlerBase;
  if (s2 >= 2 * kAdlerBase)
    s2 -= 2 * kAdlerBase;
  if (s2 >= kAdlerBase)
    s2 -= kAdlerBase;
  return (s2 << 16) | s1;
}

struct CrcTable {
  std::array<std::array<uint32_t, 256>, 4> t{};
  CrcTable() {
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k)
        c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      t[0][i] = c;
    }
    for (uint32_t i = 0; i < 256; ++i)
      for (int s = 1; s < 4; ++s)
        t[s][i] = (t[s - 1][i] >> 8) ^ t[0][t[s - 1][i] & 0xff];
  }
};

uint32_t Crc32(uint32_t crc, const uint8_t* p, size_t n) {
  static const CrcTable tab;
  const auto& t = tab.t;
  crc = ~crc;
  while (n >= 4) { // slicing by four
    crc ^= uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 |
           uint32_t(p[3]) << 24;
    crc = t[3][crc & 0xff] ^ t[2][(crc >> 8) & 0xff] ^
          t[1][(crc >> 16) & 0xff] ^ t[0][crc >> 24];
    p += 4;
    n -= 4;
  }
  while (n-- > 0)
    crc = t[0][(crc ^ *p++) & 0xff] ^ (crc >> 8);
  return ~crc;
}

// ---------------------------------------------------------------- filtering

// The four filters over a row's bytes past its first pixel: `left` the row a
// pixel back, `above` and `corner` the row over it. Free of branches and of
// aliasing, so each is a vector loop on GCC 13 as well as on 16.
void FilterRest(const uint8_t* __restrict row, const uint8_t* __restrict left,
                const uint8_t* __restrict above,
                const uint8_t* __restrict corner, size_t n,
                uint8_t* __restrict f1, uint8_t* __restrict f2,
                uint8_t* __restrict f3, uint8_t* __restrict f4) {
  for (size_t i = 0; i < n; ++i)
    f1[i] = static_cast<uint8_t>(row[i] - left[i]);
  for (size_t i = 0; i < n; ++i)
    f2[i] = static_cast<uint8_t>(row[i] - above[i]);
  for (size_t i = 0; i < n; ++i)
    f3[i] = static_cast<uint8_t>(row[i] - ((left[i] + above[i]) >> 1));
  for (size_t i = 0; i < n; ++i) {
    // Paeth in 16 bits, which twice as many fit a vector of.
    const int16_t a = left[i], b = above[i], c = corner[i];
    const int16_t db = static_cast<int16_t>(b - c),
                  da = static_cast<int16_t>(a - c);
    const int16_t dc = static_cast<int16_t>(da + db);
    const int16_t pa = static_cast<int16_t>(db < 0 ? -db : db);
    const int16_t pb = static_cast<int16_t>(da < 0 ? -da : da);
    const int16_t pc = static_cast<int16_t>(dc < 0 ? -dc : dc);
    const int16_t bc = pb <= pc ? b : c;
    const int16_t least = pb <= pc ? pb : pc;
    f4[i] = static_cast<uint8_t>(row[i] - (pa <= least ? a : bc));
  }
}

// Filters one row into `out` (filter byte first): each of the five filters
// is tried and the one whose bytes, read as signed, sum smallest is kept --
// the heuristic libpng and stb use, and the one that gives deflate the most
// repetition on a rendered frame.
void FilterRow(const uint8_t* row, const uint8_t* prev, size_t n, size_t bpp,
               uint8_t* out, std::array<std::vector<uint8_t>, 5>& scratch) {
  for (auto& s : scratch)
    s.resize(n);
  uint8_t* f1 = scratch[1].data();
  uint8_t* f2 = scratch[2].data();
  uint8_t* f3 = scratch[3].data();
  uint8_t* f4 = scratch[4].data();
  if (prev == nullptr) { // the first row: nothing is above it
    std::fill(scratch[0].begin(), scratch[0].end(), uint8_t{0});
    prev = scratch[0].data();
  }
  const size_t head = std::min(bpp, n); // the first pixel has no left
  for (size_t i = 0; i < head; ++i) {
    f1[i] = row[i];
    f2[i] = f4[i] = static_cast<uint8_t>(row[i] - prev[i]);
    f3[i] = static_cast<uint8_t>(row[i] - (prev[i] >> 1));
  }
  FilterRest(row + head, row, prev + head, prev, n - head, f1 + head, f2 + head,
             f3 + head, f4 + head);
  const auto cost = [n](const uint8_t* f) {
    uint64_t s = 0;
    for (size_t i = 0; i < n; ++i)
      s += static_cast<uint64_t>(std::abs(static_cast<int8_t>(f[i])));
    return s;
  };
  int best = 0;
  uint64_t bestCost = cost(row);
  const uint8_t* filtered[5] = {row, f1, f2, f3, f4};
  for (int k = 1; k < 5; ++k) {
    const uint64_t c = cost(filtered[k]);
    if (c < bestCost) {
      bestCost = c;
      best = k;
    }
  }
  out[0] = static_cast<uint8_t>(best);
  std::memcpy(out + 1, filtered[best], n);
}

// ---------------------------------------------------------------- deflate

struct BitWriter {
  std::vector<uint8_t>& out;
  uint64_t acc = 0;
  int bits = 0;
  explicit BitWriter(std::vector<uint8_t>& o) : out(o) {}
  // `v` holds `n` (<= 32) bits, least significant first.
  void Put(uint32_t v, int n) {
    acc |= uint64_t(v) << bits;
    bits += n;
    while (bits >= 8) {
      out.push_back(static_cast<uint8_t>(acc));
      acc >>= 8;
      bits -= 8;
    }
  }
  void Align() {
    if (bits > 0)
      Put(0, 8 - bits);
  }
};

constexpr int kLenBase[29] = {3,  4,  5,  6,   7,   8,   9,   10,  11, 13,
                              15, 17, 19, 23,  27,  31,  35,  43,  51, 59,
                              67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr int kLenExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                               2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr int kDistBase[30] = {1,    2,    3,    4,     5,     7,    9,    13,
                               17,   25,   33,   49,    65,    97,   129,  193,
                               257,  385,  513,  769,   1025,  1537, 2049, 3073,
                               4097, 6145, 8193, 12289, 16385, 24577};
constexpr int kDistExtra[30] = {0, 0, 0,  0,  1,  1,  2,  2,  3,  3,
                                4, 4, 5,  5,  6,  6,  7,  7,  8,  8,
                                9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

struct Codes {
  std::array<uint8_t, 259> lenCode{};  // match length -> 0..28
  std::array<uint8_t, 512> distCode{}; // see DistCode
  Codes() {
    for (int c = 0; c < 29; ++c) {
      const int last = c == 28 ? 258 : kLenBase[c] + (1 << kLenExtra[c]) - 1;
      for (int l = kLenBase[c]; l <= last && l <= 258; ++l)
        lenCode[l] = static_cast<uint8_t>(c);
    }
    lenCode[258] = 28;
    // zlib's split table: distances up to 256 directly, larger ones by
    // their (d - 1) >> 7.
    for (int c = 0; c < 30; ++c)
      for (int d = kDistBase[c]; d < kDistBase[c] + (1 << kDistExtra[c]); ++d) {
        if (d <= 256)
          distCode[d - 1] = static_cast<uint8_t>(c);
        else
          distCode[256 + ((d - 1) >> 7)] = static_cast<uint8_t>(c);
      }
  }
  int DistCode(int d) const {
    return d <= 256 ? distCode[d - 1] : distCode[256 + ((d - 1) >> 7)];
  }
};

const Codes& TheCodes() {
  static const Codes c;
  return c;
}

// Code lengths for `freq`, none longer than `maxBits`: a Huffman tree, and
// when it comes out too deep the counts are halved (never below one) and it
// is built again. At least two symbols get a code, so every tree written is
// complete -- the shape every inflater accepts.
std::vector<uint8_t> CodeLengths(std::vector<uint32_t> freq, int maxBits) {
  const size_t n = freq.size();
  std::vector<uint8_t> len(n, 0);
  std::vector<size_t> used;
  for (size_t i = 0; i < n; ++i)
    if (freq[i] > 0)
      used.push_back(i);
  for (size_t i = 0; used.size() < 2 && i < n; ++i)
    if (freq[i] == 0) {
      freq[i] = 1;
      used.push_back(i);
    }
  std::sort(used.begin(), used.end());
  for (;;) {
    // Two-queue Huffman over the used symbols sorted by count: leaves in
    // one queue, merged nodes (made in nondecreasing order) in the other.
    const size_t m = used.size();
    std::vector<size_t> leaves = used;
    std::stable_sort(leaves.begin(), leaves.end(),
                     [&](size_t a, size_t b) { return freq[a] < freq[b]; });
    std::vector<uint64_t> weight(2 * m);
    std::vector<int> parent(2 * m, -1);
    for (size_t i = 0; i < m; ++i)
      weight[i] = freq[leaves[i]];
    size_t li = 0, ni = m, next = m;
    const auto take = [&]() {
      if (li < m && (ni >= next || weight[li] <= weight[ni]))
        return li++;
      return ni++;
    };
    while (next < 2 * m - 1) {
      const size_t a = take(), b = take();
      weight[next] = weight[a] + weight[b];
      parent[a] = parent[b] = static_cast<int>(next);
      ++next;
    }
    std::vector<int> depth(2 * m - 1, 0);
    int deepest = 0;
    for (size_t k = 2 * m - 1; k-- > 0;)
      if (parent[k] >= 0) {
        depth[k] = depth[parent[k]] + 1;
        deepest = std::max(deepest, depth[k]);
      }
    if (deepest <= maxBits) {
      for (size_t i = 0; i < m; ++i)
        len[leaves[i]] = static_cast<uint8_t>(depth[i]);
      return len;
    }
    for (size_t s : used)
      freq[s] = std::max<uint32_t>(1, freq[s] >> 1);
  }
}

// Canonical codes for `len`, bit-reversed for deflate's LSB-first stream.
std::vector<uint16_t> CanonicalCodes(const std::vector<uint8_t>& len) {
  std::array<uint16_t, 16> count{}, next{};
  for (uint8_t l : len)
    if (l)
      ++count[l];
  uint16_t code = 0;
  for (int b = 1; b < 16; ++b) {
    code = static_cast<uint16_t>((code + count[b - 1]) << 1);
    next[b] = code;
  }
  std::vector<uint16_t> out(len.size(), 0);
  for (size_t i = 0; i < len.size(); ++i)
    if (len[i]) {
      uint16_t c = next[len[i]]++, r = 0;
      for (int b = 0; b < len[i]; ++b)
        r = static_cast<uint16_t>((r << 1) | ((c >> b) & 1));
      out[i] = r;
    }
  return out;
}

// One LZ77 token: a literal (dist 0, value in `len`) or a match.
struct Token {
  uint16_t len;
  uint16_t dist;
};

constexpr int kHashBits = 15;
constexpr int kMaxChain = 8;     // candidates tried per position
constexpr int kNiceLength = 128; // a match this long ends the search
constexpr int kWindow = 32768;

// Greedy LZ77 over one band's filtered bytes, matches only within the band.
void Tokenize(const uint8_t* p, size_t n, std::vector<Token>& tokens) {
  tokens.clear();
  tokens.reserve(n / 2 + 16);
  std::vector<int32_t> head(size_t(1) << kHashBits, -1);
  std::vector<int32_t> prev(n, -1);
  const auto hash = [p](size_t i) {
    const uint32_t v =
        uint32_t(p[i]) | uint32_t(p[i + 1]) << 8 | uint32_t(p[i + 2]) << 16;
    return (v * 2654435761u) >> (32 - kHashBits);
  };
  const auto insert = [&](size_t i) {
    const uint32_t h = hash(i);
    prev[i] = head[h];
    head[h] = static_cast<int32_t>(i);
  };
  size_t i = 0;
  while (i < n) {
    int bestLen = 0, bestDist = 0;
    if (i + 3 <= n) {
      const int maxLen = static_cast<int>(std::min<size_t>(258, n - i));
      int32_t cand = head[hash(i)];
      for (int chain = 0; chain < kMaxChain && cand >= 0; ++chain) {
        const size_t c = static_cast<size_t>(cand);
        if (i - c > static_cast<size_t>(kWindow))
          break;
        if (p[c + bestLen] == p[i + bestLen] && p[c] == p[i]) {
          int l = 0;
          while (l < maxLen && p[c + l] == p[i + l])
            ++l;
          if (l > bestLen) {
            bestLen = l;
            bestDist = static_cast<int>(i - c);
            if (l >= kNiceLength || l == maxLen)
              break;
          }
        }
        cand = prev[c];
      }
    }
    if (bestLen >= 3) {
      tokens.push_back(
          {static_cast<uint16_t>(bestLen), static_cast<uint16_t>(bestDist)});
      const size_t end = i + bestLen;
      for (; i < end; ++i)
        if (i + 3 <= n)
          insert(i);
    } else {
      tokens.push_back({p[i], 0});
      if (i + 3 <= n)
        insert(i);
      ++i;
    }
  }
}

// Writes the band's tokens as ONE dynamic-Huffman block. A band that is not
// the last ends with an empty stored block (a sync flush), which leaves the
// stream byte-aligned, so the next band's bytes simply follow.
void WriteBlock(const std::vector<Token>& tokens, bool last,
                std::vector<uint8_t>& out) {
  const Codes& codes = TheCodes();
  std::vector<uint32_t> litFreq(286, 0), distFreq(30, 0);
  for (const Token& t : tokens) {
    if (t.dist == 0) {
      ++litFreq[t.len];
    } else {
      ++litFreq[257 + codes.lenCode[t.len]];
      ++distFreq[codes.DistCode(t.dist)];
    }
  }
  litFreq[256] = 1; // end of block
  const std::vector<uint8_t> litLen = CodeLengths(litFreq, 15);
  const std::vector<uint8_t> distLen = CodeLengths(distFreq, 15);
  const std::vector<uint16_t> litCode = CanonicalCodes(litLen);
  const std::vector<uint16_t> distCode = CanonicalCodes(distLen);

  size_t numLit = 286, numDist = 30;
  while (numLit > 257 && litLen[numLit - 1] == 0)
    --numLit;
  while (numDist > 1 && distLen[numDist - 1] == 0)
    --numDist;

  // The two trees' lengths, run-length coded (16: repeat the previous 3-6
  // times, 17: 3-10 zeros, 18: 11-138 zeros).
  std::vector<uint8_t> all(litLen.begin(), litLen.begin() + numLit);
  all.insert(all.end(), distLen.begin(), distLen.begin() + numDist);
  struct Rle {
    uint8_t sym, extra;
  };
  std::vector<Rle> rle;
  for (size_t i = 0; i < all.size();) {
    const uint8_t v = all[i];
    size_t run = 1;
    while (i + run < all.size() && all[i + run] == v)
      ++run;
    size_t left = run;
    if (v == 0) {
      while (left >= 11) {
        const size_t k = std::min<size_t>(left, 138);
        rle.push_back({18, static_cast<uint8_t>(k - 11)});
        left -= k;
      }
      if (left >= 3) {
        rle.push_back({17, static_cast<uint8_t>(left - 3)});
        left = 0;
      }
    } else {
      rle.push_back({v, 0});
      --left;
      while (left >= 3) {
        const size_t k = std::min<size_t>(left, 6);
        rle.push_back({16, static_cast<uint8_t>(k - 3)});
        left -= k;
      }
    }
    for (; left > 0; --left)
      rle.push_back({v, 0});
    i += run;
  }
  std::vector<uint32_t> clFreq(19, 0);
  for (const Rle& r : rle)
    ++clFreq[r.sym];
  const std::vector<uint8_t> clLen = CodeLengths(clFreq, 7);
  const std::vector<uint16_t> clCode = CanonicalCodes(clLen);
  static constexpr int kClOrder[19] = {16, 17, 18, 0, 8,  7, 9,  6, 10, 5,
                                       11, 4,  12, 3, 13, 2, 14, 1, 15};
  int numCl = 19;
  while (numCl > 4 && clLen[kClOrder[numCl - 1]] == 0)
    --numCl;

  BitWriter bw(out);
  bw.Put(last ? 1 : 0, 1);
  bw.Put(2, 2); // dynamic Huffman
  bw.Put(static_cast<uint32_t>(numLit - 257), 5);
  bw.Put(static_cast<uint32_t>(numDist - 1), 5);
  bw.Put(static_cast<uint32_t>(numCl - 4), 4);
  for (int k = 0; k < numCl; ++k)
    bw.Put(clLen[kClOrder[k]], 3);
  for (const Rle& r : rle) {
    bw.Put(clCode[r.sym], clLen[r.sym]);
    if (r.sym == 16)
      bw.Put(r.extra, 2);
    else if (r.sym == 17)
      bw.Put(r.extra, 3);
    else if (r.sym == 18)
      bw.Put(r.extra, 7);
  }
  for (const Token& t : tokens) {
    if (t.dist == 0) {
      bw.Put(litCode[t.len], litLen[t.len]);
      continue;
    }
    const int lc = codes.lenCode[t.len];
    bw.Put(litCode[257 + lc], litLen[257 + lc]);
    if (kLenExtra[lc])
      bw.Put(static_cast<uint32_t>(t.len - kLenBase[lc]), kLenExtra[lc]);
    const int dc = codes.DistCode(t.dist);
    bw.Put(distCode[dc], distLen[dc]);
    if (kDistExtra[dc])
      bw.Put(static_cast<uint32_t>(t.dist - kDistBase[dc]), kDistExtra[dc]);
  }
  bw.Put(litCode[256], litLen[256]);
  if (!last) {
    bw.Put(0, 3); // an empty stored block, not the last...
    bw.Align();
    bw.Put(0x0000, 16); // ...of length 0
    bw.Put(0xFFFF, 16);
  }
  bw.Align();
}

void PutBe32(std::vector<uint8_t>& out, uint32_t v) {
  out.push_back(static_cast<uint8_t>(v >> 24));
  out.push_back(static_cast<uint8_t>(v >> 16));
  out.push_back(static_cast<uint8_t>(v >> 8));
  out.push_back(static_cast<uint8_t>(v));
}

void PutChunk(std::vector<uint8_t>& out, const char type[4],
              const uint8_t* data, size_t n) {
  PutBe32(out, static_cast<uint32_t>(n));
  const size_t start = out.size();
  out.insert(out.end(), type, type + 4);
  if (n > 0)
    out.insert(out.end(), data, data + n);
  PutBe32(out, Crc32(0, out.data() + start, n + 4));
}

// Raw bytes per band: big enough that a band's Huffman tables and lost
// cross-band matches cost nothing measurable, small enough that a 720p
// frame is a dozen bands for the cores.
constexpr size_t kBandBytes = 256 * 1024;

size_t RowsPerBand(size_t rowBytes) {
  return std::max<size_t>(1, kBandBytes / std::max<size_t>(1, rowBytes));
}

} // namespace

size_t BandCount(uint32_t width, uint32_t height, uint32_t channels) {
  const size_t rows = RowsPerBand(size_t(width) * channels + 1);
  return (size_t(height) + rows - 1) / rows;
}

std::vector<uint8_t> Encode(const uint8_t* pixels, uint32_t width,
                            uint32_t height, uint32_t channels,
                            size_t rowStride) {
  if (width == 0 || height == 0 || channels < 1 || channels > 4 ||
      width > 0x7fffffffu || height > 0x7fffffffu)
    return {};
  const size_t rowBytes = size_t(width) * channels;
  if (rowStride == 0)
    rowStride = rowBytes;
  const size_t rows = RowsPerBand(rowBytes + 1);
  const size_t bands = BandCount(width, height, channels);

  struct Band {
    std::vector<uint8_t> deflated;
    uint32_t adler = 1;
    size_t rawBytes = 0;
    uint32_t crc = 0;
  };
  std::vector<Band> out(bands);
  parallel::For(bands, [&](size_t k) {
    const size_t y0 = k * rows, y1 = std::min<size_t>(height, y0 + rows);
    std::vector<uint8_t> filtered((y1 - y0) * (rowBytes + 1));
    std::array<std::vector<uint8_t>, 5> scratch;
    for (size_t y = y0; y < y1; ++y)
      FilterRow(pixels + y * rowStride,
                y > 0 ? pixels + (y - 1) * rowStride : nullptr, rowBytes,
                channels, filtered.data() + (y - y0) * (rowBytes + 1), scratch);
    Band& b = out[k];
    b.rawBytes = filtered.size();
    b.adler = Adler32(filtered.data(), filtered.size());
    std::vector<Token> tokens;
    Tokenize(filtered.data(), filtered.size(), tokens);
    const bool first = k == 0, last = k + 1 == bands;
    if (first) { // the zlib header: deflate, 32 KiB window, no dictionary
      b.deflated.push_back(0x78);
      b.deflated.push_back(0x01);
    }
    WriteBlock(tokens, last, b.deflated);
    // The chunk's CRC covers its type too.
    static constexpr uint8_t kIdat[4] = {'I', 'D', 'A', 'T'};
    b.crc = Crc32(Crc32(0, kIdat, 4), b.deflated.data(), b.deflated.size());
  });

  // The stream's Adler-32 is the bands' joined in order; it goes at the end
  // of the last IDAT, so that chunk's CRC is taken again.
  uint32_t adler = out[0].adler;
  for (size_t k = 1; k < bands; ++k)
    adler = AdlerCombine(adler, out[k].adler, out[k].rawBytes);
  PutBe32(out.back().deflated, adler);

  std::vector<uint8_t> file = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  size_t total = file.size() + 25 + 12;
  for (const Band& b : out)
    total += b.deflated.size() + 12;
  file.reserve(total);
  uint8_t ihdr[13];
  const auto be = [](uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>(v >> 16);
    p[2] = static_cast<uint8_t>(v >> 8);
    p[3] = static_cast<uint8_t>(v);
  };
  be(ihdr, width);
  be(ihdr + 4, height);
  static constexpr uint8_t kColorType[5] = {0, 0, 4, 2, 6};
  ihdr[8] = 8; // bit depth
  ihdr[9] = kColorType[channels];
  ihdr[10] = ihdr[11] = ihdr[12] = 0; // deflate, adaptive filters, no interlace
  PutChunk(file, "IHDR", ihdr, sizeof ihdr);
  for (size_t k = 0; k < bands; ++k) {
    Band& b = out[k];
    if (k + 1 == bands) {
      PutChunk(file, "IDAT", b.deflated.data(), b.deflated.size());
      continue;
    }
    PutBe32(file, static_cast<uint32_t>(b.deflated.size()));
    file.insert(file.end(), {'I', 'D', 'A', 'T'});
    file.insert(file.end(), b.deflated.begin(), b.deflated.end());
    PutBe32(file, b.crc);
  }
  PutChunk(file, "IEND", nullptr, 0);
  return file;
}

bool Write(const std::string& path, const uint8_t* pixels, uint32_t width,
           uint32_t height, uint32_t channels, std::string* error,
           size_t rowStride) {
  const std::vector<uint8_t> bytes =
      Encode(pixels, width, height, channels, rowStride);
  if (bytes.empty()) {
    if (error)
      *error = "a PNG cannot hold a " + std::to_string(width) + "x" +
               std::to_string(height) + " image of " +
               std::to_string(channels) + " channels";
    return false;
  }
  FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) {
    if (error)
      *error = "could not write " + path;
    return false;
  }
  const bool ok = std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
  if (std::fclose(f) != 0 || !ok) {
    if (error)
      *error = "could not write " + path;
    return false;
  }
  return true;
}

} // namespace png
