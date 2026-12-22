// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What the path tracer's five stages share: the ray payload, the still's
// uniform block, and the light environment (its radiance, its backdrop, and
// how likely a direction is to be drawn from it). Included by raygen.rgen,
// closesthit.rchit, miss.rmiss, shadow.rmiss and section.rahit.
#ifndef STILL_GLSL
#define STILL_GLSL

// Radiance + random numbers, plus the primary-hit G-buffer the outline pass reads.
// The viewport draws crisp edges over every body and the still drew none, so a
// row of butted deck boards came back as one continuous slab. gnormal is the
// FACE normal, not the interpolated one: a hard edge is then an exact
// discontinuity, while a finely tessellated cylinder is not.
struct RayPayload {
    vec3 radiance;
    uint seed;    // this pixel's, the same for all its samples
    uint drawn;   // pairs of random numbers this path has used (nextPair)
    vec3 gnormal;
    float hitT;   // < 0.0 on a miss
    uint instId;  // 0 = miss or shadow catcher, else geometry index + 1
    // A path that goes on (docs/rendering/still-render.md#the-path-tracer):
    // closest-hit sets kFlagContinue and the next ray, and raygen's loop
    // traces it, weighting what it finds by `throughput`. SHADOW rays carry
    // this payload too, so the one hit group's any-hit can read it: then
    // radiance is the ray's transmittance and kFlagBlocked says something
    // opaque was in the way.
    uint flags;
    vec3 throughput;
    // The density nextDir was drawn with, per steradian, at the last opaque
    // surface: a miss weighs the environment it finds against closest-hit's
    // own sample of it. 0 where only this ray can find it (a glass mirror).
    float lastPdf;
    vec3 nextOrigin;
    vec3 nextDir;
};
const uint kFlagContinue = 1u;
const uint kFlagReflected = 2u; // past a surface: a miss shows the HDRI
const uint kFlagBlocked = 4u;
const uint kFlagIndirect = 8u;  // the path has scattered off an opaque surface
const uint kFlagScattered = 16u; // THIS hit scattered it (glass does not)
const uint kFlagManyDraws = 64u; // the last surface drew kEnvDraws directions
const uint kFlagAux = 32u; // the outline launch: the G-buffer, no shading

// Instance masks (RayTracingRenderer.h RTInstanceMask): the ground plane is
// there for the camera, its shadow and the contact AO, and not for light on
// its way between surfaces.
const uint kMaskAll = 0xffu;
const uint kMaskModel = 0x01u;

layout(binding = 2, set = 0) uniform UniformBufferObject {
    mat4 viewInverse;
    mat4 projInverse;
    vec4 viewPos;
    vec4 lightDir;
    vec4 lightColor;
    vec4 ambientColor;
    vec4 params;      // x = prefilter mips, y = ray far, z = AO, w = backdrop
    // The viewport's other two lights (conv::kFillLight / kRimLight). The
    // still ran the key alone, which is why wood came out flat: the cool fill
    // and the rim are what give a face its form and its edge separation.
    vec4 fillDir;     // xyz = travel direction, w = intensity
    vec4 fillColor;
    vec4 rimDir;
    vec4 rimColor;
    // Section planes; a hit is removed where dot(n, p) > w. clipInfo.x is how
    // many are live, so a scene with no section costs one compare per ray.
    // y = 1 when some material transmits.
    vec4 clipPlanes[4];
    vec4 clipInfo;
    // World direction -> environment-map direction (core/LightRig.h): the
    // studio turns with the camera unless the lights are locked to the model.
    mat4 envRotation;
    // x = how many times light may bounce between surfaces (0 = none: the
    // split-sum ambient with one AO ray), y >= 0 = every direction shows
    // this radiance instead of the environment (debug_still_lighting).
    vec4 path;
} ubo;

// Per-launch data: raygen's, and the sample a path is for the hit shader.
layout(push_constant) uniform PushConstants {
    uint sampleIndex;
    uint frameSeed;
    // 1 = the outline G-buffer launch: trace one unjittered ray through the
    // pixel centre and write auxImage instead of accumulating radiance.
    uint auxPass;
    // The G-buffer is traced in STRIPS of rows
    // (docs/rendering/still-render.md#outlines-on-a-traced-still): a launch
    // covers rows [auxRow0, auxRow0 + launch height) of an image auxHeight rows
    // tall, and writes them to the strip-sized auxImage from row 0.
    uint auxRow0;
    uint auxHeight;
} pc;

// ---- Random numbers ------------------------------------------------------
//
// A pixel's samples are spread evenly over each choice a path makes (where in
// the pixel, where on the key light, which way on) rather than thrown at it:
// Sobol points, shuffled and scrambled from a hash (Burley, "Practical
// Hash-based Owen Scrambling", 2020), so 64 samples of a soft shadow or a
// rough reflection are about as smooth as several hundred independent ones.
// Every choice has a scramble of its own, and so has every pixel.

uint hashUint(uint v) {
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

uint owenScramble(uint x, uint seed) {
    x = bitfieldReverse(x);
    x += seed;
    x ^= x * 0x6c50b47cu;
    x ^= x * 0xb82f1e52u;
    x ^= x * 0xc7afe638u;
    x ^= x * 0x8d22f6e6u;
    return bitfieldReverse(x);
}

// The `index`-th point of the choice the path has come to, in [0, 1)^2.
vec2 pairAt(RayPayload p, uint index) {
    uint key = hashUint(p.seed + 0x9e3779b9u * p.drawn);
    uint i = owenScramble(index, key);
    uint x = bitfieldReverse(i), y = x;
    // The second Sobol dimension's matrix (Pascal's triangle, mod 2) in five
    // steps rather than a loop over the index's bits.
    y ^= y << 16u;
    y ^= (y & 0x00ff00ffu) << 8u;
    y ^= (y & 0x0f0f0f0fu) << 4u;
    y ^= (y & 0x33333333u) << 2u;
    y ^= (y & 0x55555555u) << 1u;
    x = owenScramble(x, hashUint(key ^ 0x5bd1e995u));
    y = owenScramble(y, hashUint(key ^ 0x1b873593u));
    return vec2(x >> 8u, y >> 8u) * (1.0 / 16777216.0);
}

// The path's next two random numbers, each in [0, 1).
vec2 nextPair(inout RayPayload p) {
    p.drawn += 1u;
    return pairAt(p, pc.sampleIndex);
}

const float STILL_PI = 3.14159265359;

// How many directions the first surface of a path draws from the environment
// before it sends a shadow ray along one of them (closesthit.rchit). It is
// the noise the eye sees; the surfaces after it draw one.
const uint kEnvDraws = 8u;
uint environmentDraws(uint flags) {
    return (flags & kFlagManyDraws) != 0u ? kEnvDraws : 1u;
}

// Must match IBL.cpp DirToEquirectUV / mesh.frag dirToUV exactly (including
// the world -> env swizzle: the HDRI is Y-polar, the world Z-up).
vec2 dirToUV(vec3 d) {
    d = normalize(mat3(ubo.envRotation) * d); // the rig's turn of the studio
    d = vec3(d.x, d.z, -d.y); // world -> env
    float u = atan(d.z, d.x) / (2.0 * STILL_PI) + 0.5;
    float v = acos(clamp(d.y, -1.0, 1.0)) / STILL_PI;
    return vec2(u, v);
}

// World up, matching conv::kWorldUp (core/Conventions.h).
const vec3 kWorldUp = vec3(0.0, 0.0, 1.0);

// The studio backdrop (params.w != 0): what the camera sees where it sees no
// geometry. The HDRI stays the light source and stays in every reflection —
// it is simply not the picture's background any more. A 1024x512 photograph
// stretched across the frame is a smear, and a part standing in a photograph
// of a room has no scale relationship with it; a product still is shot
// against a sweep for exactly these two reasons.
//
// Vertical gradient in WORLD up, so the horizon sits where the model's floor
// is rather than sliding with the camera: dark at the base, opening out
// above, which is what gives a sweep its depth.
//
// Radiance, so it passes through the tone curve (tonecurve.glsl) like the
// model. These are the values that land on the bytes the sweep was designed
// at — floor 73, horizon 162, top 227 — under exposure 0.6 + ACES + sRGB.
vec3 studioBackdrop(vec3 dir) {
    const vec3 kFloor = vec3(0.108, 0.112, 0.121);
    const vec3 kHorizon = vec3(0.402, 0.425, 0.472);
    const vec3 kSky = vec3(1.432, 1.528, 1.739);
    float h = clamp(dot(normalize(dir), kWorldUp), -1.0, 1.0);
    return h < 0.0 ? mix(kHorizon, kFloor, pow(-h, 0.35))
                   : mix(kHorizon, kSky, pow(h, 0.55));
}

#ifdef STILL_ENVIRONMENT
// Full-resolution source HDRI (the prefilter chain's base mip is only 128x64,
// which upscales to a mushy background).
layout(binding = 8, set = 0) uniform sampler2D uEnvironment;

// The environment as a thing to draw directions from: IBLPrecompute's
// EnvTable (IBL.h says what the entries are), in cells of the map.
struct EnvEntry {
    float upTo;
    float density;
    uint from;
};
layout(binding = 10, set = 0, std430) readonly buffer EnvTable {
    uint envWidth;
    uint envHeight;
    EnvEntry envEntries[]; // the rows, then the cells row by row
};

vec3 environmentRadiance(vec3 dir) {
    if (ubo.path.y >= 0.0) return vec3(ubo.path.y);
    return textureLod(uEnvironment, dirToUV(dir), 0.0).rgb;
}

// Per steradian. The map's cells crowd toward its poles by sin(theta).
float environmentPdf(float density, float v) {
    return density / (2.0 * STILL_PI * STILL_PI * max(sin(STILL_PI * v), 1e-4));
}
float environmentPdf(vec3 dir) {
    vec2 uv = dirToUV(dir);
    uint x = min(uint(fract(uv.x) * float(envWidth)), envWidth - 1u);
    uint y = min(uint(uv.y * float(envHeight)), envHeight - 1u);
    return environmentPdf(envEntries[envHeight + y * envWidth + x].density, uv.y);
}
#endif

#endif  // STILL_GLSL
