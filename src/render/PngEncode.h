// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The PNG writer every still, screenshot, sheet and frame goes through.
//
// stb_image_write's encoder was half the cost of a quick still: 139 ms of a
// 250 ms 1280x720 render_still, single-threaded, in a deflate built for
// size of code rather than speed. This one cuts the image into bands of
// rows that are filtered and deflated independently on every core, each
// band ending in a sync flush so their streams concatenate into ONE zlib
// stream, written as one IDAT chunk per band
// (docs/rendering/still-render.md#the-png-encoder).
//
// The pixels a reader decodes are exactly the ones given; the FILE is not
// stb's (other filters, other matches, dynamic Huffman codes), so a check
// that pins a render compares decoded pixels, never file bytes. The bands
// depend only on the image's size, never on the thread count, so the same
// pixels always give the same bytes.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace png {

// Encodes 8-bit pixels of `channels` (1 grey, 2 grey+alpha, 3 RGB, 4 RGBA)
// per pixel, rows `rowStride` bytes apart (0: tightly packed), top row
// first. An empty result means the size is not one a PNG can hold.
std::vector<uint8_t> Encode(const uint8_t* pixels, uint32_t width,
                            uint32_t height, uint32_t channels,
                            size_t rowStride = 0);

// Encode, then write the file. False with `error` set when the size is not
// a PNG's or the file cannot be written.
bool Write(const std::string& path, const uint8_t* pixels, uint32_t width,
           uint32_t height, uint32_t channels, std::string* error = nullptr,
           size_t rowStride = 0);

// The bands an image of this size is cut into: the unit of parallel work,
// and the thing that keeps the output independent of the thread count.
size_t BandCount(uint32_t width, uint32_t height, uint32_t channels);

} // namespace png
