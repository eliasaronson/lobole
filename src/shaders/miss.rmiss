// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#version 460
#extension GL_EXT_ray_tracing : require
#extension GL_GOOGLE_include_directive : require

#define STILL_ENVIRONMENT
#include "still.glsl"

layout(location = 0) rayPayloadInEXT RayPayload payload;

void main() {
    // No geometry: the outline pass reads this as the background, so anything
    // drawn against it gets a silhouette.
    payload.gnormal = vec3(0.0);
    payload.hitT = -1.0;
    payload.instId = 0u;
    if ((payload.flags & kFlagAux) != 0u) return;

    vec3 dir = normalize(gl_WorldRayDirectionEXT);
    // A path that has met a surface shows the lighting environment, as every
    // other reflection in the still does through the IBL: the backdrop is the
    // picture's background, not what lights the model or what a pane
    // reflects.
    if (ubo.params.w != 0.0 && ubo.path.y < 0.0 &&
        (payload.flags & kFlagReflected) == 0u) {
        payload.radiance = studioBackdrop(dir);
        return;
    }
    vec3 light = environmentRadiance(dir);
    // The surface it left drew a direction from the environment too
    // (closesthit.rchit): each is weighed by how likely it was to find this
    // one (the power heuristic), so together they count it once.
    if ((payload.flags & kFlagIndirect) != 0u && payload.lastPdf > 0.0) {
        float a = payload.lastPdf * payload.lastPdf;
        float b = float(environmentDraws(payload.flags)) * environmentPdf(dir);
        light *= a / (a + b * b);
    }
    // The path's last ray asks only whether the environment is there
    // (raygen.rgen): its radiance came in as what glass on the way let by.
    if ((payload.flags & kFlagBlocked) != 0u) {
        light *= payload.radiance;
        payload.flags &= ~kFlagBlocked;
    }
    payload.radiance = light;
}
