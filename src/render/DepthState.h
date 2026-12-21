// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "render/DepthConvention.h"

#include <vulkan/vulkan.h>

// The Vulkan half of render/DepthConvention.h: how a pipeline compares,
// biases and clears the camera's REVERSED depth (nearer = greater).
namespace camdepth {

// A fragment passes where it is nearer than what is there.
inline constexpr VkCompareOp kNearer = VK_COMPARE_OP_GREATER;
// ... or at the same depth (a re-draw of the same geometry: highlights).
inline constexpr VkCompareOp kNearerOrEqual = VK_COMPARE_OP_GREATER_OR_EQUAL;
// The sign of a depth bias that pulls a fragment toward the camera.
inline constexpr float kTowardCamera = 1.0f;

inline VkClearDepthStencilValue ClearValue() { return {kClear, 0}; }

} // namespace camdepth
