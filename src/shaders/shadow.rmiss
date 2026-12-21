// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#version 460
#extension GL_EXT_ray_tracing : require
#extension GL_GOOGLE_include_directive : require

#include "still.glsl"  // the payload every stage shares

layout(location = 1) rayPayloadInEXT RayPayload shadowRay;

void main() {
    // Nothing opaque in the way; whatever glass it crossed is already in
    // shadowRay.radiance (section.rahit).
    shadowRay.flags &= ~kFlagBlocked;
}
