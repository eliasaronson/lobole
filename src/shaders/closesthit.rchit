// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#version 460
#extension GL_EXT_ray_tracing : require
#extension GL_EXT_buffer_reference2 : require
#extension GL_GOOGLE_include_directive : require

// Compiled twice (CMakeLists.txt): with STILL_PATHS for a still that follows
// light between surfaces, without it for one that does not (`bounces: 0`),
// which so carries none of the other's state.

#include "brdf.glsl"   // the reflectance model, shared with mesh.frag
#define STILL_ENVIRONMENT
#include "still.glsl"  // the payload, the uniform block, the environment
#include "finish.glsl" // brushing and clear coat, shared with mesh.frag
#include "grain.glsl"  // procedural wood/plywood grain, shared with mesh.frag

layout(location = 0) rayPayloadInEXT RayPayload payload;
layout(location = 1) rayPayloadEXT RayPayload shadowRay;

hitAttributeEXT vec3 attribs;

layout(binding = 0, set = 0) uniform accelerationStructureEXT topLevelAS;

// Per-body vertex/index data reached by device address. std430 float/uint
// arrays have stride 4, matching the 6-float Vertex3D layout exactly.
layout(buffer_reference, std430, buffer_reference_align = 4) readonly buffer FloatBuf { float f[]; };
layout(buffer_reference, std430, buffer_reference_align = 4) readonly buffer UintBuf { uint u[]; };

// Geometry behavior flags (must match RTGeometryFlags in RayTracingRenderer.h).
const uint kFlagShadowCatcher = 1u;
const uint kFlagPerTriangleMaterial = 2u;

struct GeometryInfo {
    FloatBuf verts;
    UintBuf inds;
    uint materialIndex;
    uint flags;
    // One material index per triangle, read only under
    // kFlagPerTriangleMaterial (faces with looks of their own, v164).
    UintBuf triMats;
};
layout(binding = 3, set = 0, std430) readonly buffer GeometryInfos {
    GeometryInfo geoms[];
};

struct Material {
    vec3 baseColor;
    float metallic;
    vec3 emissive;
    float roughness;
    vec3 specular;
    float transmission;
    // Procedural surface pattern: x = GRAIN_PATTERN_* (see grain.glsl),
    // y = patternScale, z = patternContrast, w = pattern-axis index (0/1/2).
    // Matches RTMaterial.
    vec4 procParams;
    // x = glass's index of refraction (transmission > 0), y = a dielectric's
    // reflectance at normal incidence.
    vec4 optics;
    Finish finish;
};
layout(binding = 4, set = 0, std430) readonly buffer Materials {
    Material materials[];
};

// Shared IBL maps (same textures the raster viewport uses; equirectangular).
layout(binding = 5, set = 0) uniform sampler2D uIrradiance;
layout(binding = 6, set = 0) uniform sampler2D uPrefilter;
layout(binding = 7, set = 0) uniform sampler2D uBrdfLut;

struct Vertex {
    vec3 pos;
    vec3 normal;
};

const float kSunCos = 0.9994; // shadow-ray cone, ~2 degree half-angle
// Ambient-occlusion reach and the shadow rays' far limit both arrive in the
// UBO (params.z / params.y), sized from the scene: as literals they were a
// length in whatever unit the model happened to use.

vec3 cosineSample(vec3 n, vec2 u) {
    float r = sqrt(u.x);
    float phi = 2.0 * BRDF_PI * u.y;
    vec3 t, b;
    brdf_basis(n, t, b);
    return normalize(t * (r * cos(phi)) + b * (r * sin(phi)) +
                     n * sqrt(max(0.0, 1.0 - u.x)));
}

// Uniform direction within a cone of half-angle acos(cosMax) around dir.
vec3 coneSample(vec3 dir, float cosMax, vec2 u) {
    float cosT = mix(cosMax, 1.0, u.x);
    float sinT = sqrt(max(0.0, 1.0 - cosT * cosT));
    float phi = 2.0 * BRDF_PI * u.y;
    vec3 t, b;
    brdf_basis(dir, t, b);
    return normalize(t * (sinT * cos(phi)) + b * (sinT * sin(phi)) +
                     dir * cosT);
}

Vertex unpackVertex(GeometryInfo g, uint index) {
    uint vi = g.inds.u[index];
    uint o = vi * 6u; // 3 pos + 3 normal
    Vertex v;
    v.pos = vec3(g.verts.f[o + 0], g.verts.f[o + 1], g.verts.f[o + 2]);
    v.normal = vec3(g.verts.f[o + 3], g.verts.f[o + 4], g.verts.f[o + 5]);
    return v;
}

// How much of the light arriving along `dir` reaches `origin` within `tMax`:
// 0 where something opaque is in the way, and the product of every pane's
// tint where only glass is — section.rahit multiplies it in and lets the ray
// through. It was a bool, and a watch crystal blacked out the dial under it
// twice over: in the key light's shadow and in every AO ray.
vec3 traceVisibility(vec3 origin, vec3 dir, float tMax, uint mask) {
    shadowRay.radiance = vec3(1.0);
    shadowRay.flags = kFlagBlocked; // shadow.rmiss clears it on a miss
    // OpaqueEXT skips any-hit, and any-hit is what removes sectioned material
    // and what lets a shadow ray through glass. Left on with a section live,
    // cut-away material keeps casting shadows and occluding AO -- a correctly
    // cut model lit by geometry that is no longer there, which reads as a
    // lighting bug rather than a section one. Dropped only when something IS
    // cut or something transmits (clipInfo.y), so the common path keeps the
    // fast flag.
    uint flags = gl_RayFlagsTerminateOnFirstHitEXT |
                 gl_RayFlagsSkipClosestHitShaderEXT |
                 (ubo.clipInfo.x > 0.5 || ubo.clipInfo.y > 0.5
                      ? 0u : gl_RayFlagsOpaqueEXT);
    // sbtRecordOffset 0 keeps the ray in the single hit region; missIndex 1 is
    // the shadow-miss shader, which clears kFlagBlocked on a miss.
    traceRayEXT(topLevelAS, flags, mask, 0, 0, 1, origin, 0.001, dir, tMax, 1);
    return (shadowRay.flags & kFlagBlocked) != 0u ? vec3(0.0)
                                                  : shadowRay.radiance;
}

// How far a ray leaves a surface, in model units (mm): more than a float's
// rounding at this distance from the origin. A fixed 0.002 was one float step
// for a surface 20 m out (a car on a track), so glass there could find
// itself again; opaque surfaces have always scaled. Every ray that leaves a
// surface -- glass, the shadow and AO rays, the ground's -- takes this.
float surfaceEps(vec3 p) {
    vec3 far = abs(p);
    return 1e-3 + 1e-6 * max(far.x, max(far.y, far.z));
}

// A dielectric surface (Material.transmission > 0, optics.x = IOR). Reflect
// or refract, chosen at random in proportion to Fresnel (Schlick; total
// internal reflection where refraction has no answer), and hand the
// continuation back to raygen's path loop. Entering glass tints the path by
// the glass colour. Its own light is only the key light's glint: everything
// else it shows is what the continuation finds. `Nsurf` is the shading
// normal BEFORE the flip toward the viewer, which is what says whether the
// ray is entering or leaving.
vec3 glassSurface(vec3 worldPos, vec3 Nsurf, Material mat) {
    vec3 D = normalize(gl_WorldRayDirectionEXT);
    bool entering = dot(D, Nsurf) < 0.0;
    vec3 n = entering ? Nsurf : -Nsurf; // faces the incoming ray
    float ior = max(mat.optics.x, 1.0);
    vec3 T = refract(D, n, entering ? 1.0 / ior : ior);
    float f0 = (ior - 1.0) / (ior + 1.0);
    f0 *= f0;
    float F = 1.0;
    if (dot(T, T) > 0.0) {
        // The angle on the AIR side of the surface.
        float c = entering ? -dot(D, n) : -dot(T, n);
        F = f0 + (1.0 - f0) * pow(1.0 - clamp(c, 0.0, 1.0), 5.0);
    }
    payload.flags |= kFlagContinue;
    if (nextPair(payload).x < F) {
        payload.nextDir = reflect(D, n);
        payload.nextOrigin = worldPos + n * (2.0 * surfaceEps(worldPos));
        payload.throughput = vec3(1.0);
        payload.flags |= kFlagReflected;
        payload.lastPdf = 0.0; // no light sampled at a surface reaches here
    } else {
        payload.nextDir = T;
        payload.nextOrigin = worldPos - n * (2.0 * surfaceEps(worldPos));
        payload.throughput =
            entering ? mat.baseColor * mat.transmission : vec3(1.0);
    }
    if (!entering || (payload.flags & kFlagIndirect) != 0u)
        return vec3(0.0);
    vec3 L = normalize(-ubo.lightDir.xyz);
    float glint = pow(max(dot(n, normalize(L - D)), 0.0), 2048.0);
    return ubo.lightColor.rgb * ubo.lightDir.w * glint * F * 4.0;
}

// Which of the `count` table entries from `first` the share `u` falls in;
// `u` becomes how far into it, 0 to 1.
uint findShare(uint first, uint count, inout float u) {
    uint i = envEntries[first + min(uint(u * float(count)), count - 1u)].from;
    float below = i > 0u ? envEntries[first + i - 1u].upTo : 0.0;
    float upTo = envEntries[first + i].upTo;
    while (upTo <= u && i + 1u < count) {
        below = upTo;
        upTo = envEntries[first + ++i].upTo;
    }
    u = upTo > below ? clamp((u - below) / (upTo - below), 0.0, 1.0) : 0.5;
    return i;
}

// A direction drawn from the environment in proportion to its light, and its
// density per steradian. In map space, turned back through the rig's
// rotation, so a turned studio is sampled where it is seen. The inverse of
// dirToUV (still.glsl).
vec3 sampleEnvironment(vec2 pick, out float pdf) {
    uint y = findShare(0u, envHeight, pick.y);
    uint first = envHeight + y * envWidth;
    uint x = findShare(first, envWidth, pick.x);
    vec2 uv = (vec2(x, y) + pick) / vec2(envWidth, envHeight);
    pdf = environmentPdf(envEntries[first + x].density, uv.y);
    float theta = uv.y * STILL_PI, phi = (uv.x - 0.5) * 2.0 * STILL_PI;
    vec3 e = vec3(sin(theta) * cos(phi), cos(theta), sin(theta) * sin(phi));
    return normalize(vec3(e.x, -e.z, e.y) * mat3(ubo.envRotation));
}

// The rig's light on a surface, times how much of the key reaches it. Fill
// and rim are the viewport's: soft, placed from the camera and unshadowed,
// they stand for no light in the scene, so only the surface the camera sees
// gets them; further along a path they would light closed rooms from nowhere.
vec3 rigFillAndRim(BrdfSurface surf, vec3 specularScale) {
    return ubo.fillColor.rgb * ubo.fillDir.w *
               brdf_light(surf, normalize(-ubo.fillDir.xyz), BRDF_SOFT_ANGLE,
                          specularScale) +
           ubo.rimColor.rgb * ubo.rimDir.w *
               brdf_light(surf, normalize(-ubo.rimDir.xyz), BRDF_SOFT_ANGLE,
                          specularScale);
}

#ifdef STILL_PATHS
// One opaque surface on a path (docs/rendering/still-render.md
// #light-between-surfaces): the light it is given directly -- the key behind
// a shadow ray, the environment behind another -- and the next ray, drawn
// from the BRDF, for the light other surfaces give it. `P` is where rays
// leave it and `Ns` its interpolated normal, on the viewer's side.
vec3 pathSurface(BrdfSurface surf, vec3 P, vec3 Ns, Material mat) {
    vec3 found = mat.emissive;

    vec3 L = normalize(-ubo.lightDir.xyz);
    vec3 key = 0.5 * ubo.lightColor.rgb * ubo.lightDir.w *
               brdf_light(surf, L, BRDF_KEY_ANGLE, mat.specular);
    vec3 Ls = coneSample(L, kSunCos, nextPair(payload));
    if (brdf_luma(key) > 0.0)
        found += key * traceVisibility(P, Ls, ubo.params.y, kMaskAll);
    if ((payload.flags & kFlagIndirect) == 0u)
        found += 0.5 * rigFillAndRim(surf, mat.specular);

    // Several directions are drawn and one of them gets the shadow ray, each
    // as likely as what it would bring. A lobe takes in little of the map
    // and the light in it is uneven, so a single draw mostly found nothing.
    payload.flags &= ~kFlagManyDraws;
    if ((payload.flags & kFlagIndirect) == 0u)
        payload.flags |= kFlagManyDraws;
    const uint draws = environmentDraws(payload.flags);
    payload.drawn += 2u;
    vec3 chosen = vec3(0.0), E = Ns;
    float total = 0.0;
    float pick = pairAt(payload, pc.sampleIndex).x;
    payload.drawn -= 1u;
    for (uint i = 0u; i < draws; ++i) {
        float pdf;
        vec3 dir = sampleEnvironment(
            pairAt(payload, pc.sampleIndex * draws + i), pdf);
        vec3 f = brdf_eval(surf, dir);
        if (brdf_luma(f) <= 0.0 || dot(dir, Ns) <= 0.0) continue;
        float a = float(draws) * pdf, b = brdf_pdf(surf, dir);
        vec3 g = f * environmentRadiance(dir) * (a / (a * a + b * b));
        float l = brdf_luma(g);
        if (l <= 0.0) continue;
        total += l;
        // One uniform number serves every choice: what is left of it after
        // each is uniform again.
        float p = l / total;
        if (pick < p) {
            chosen = g / l;
            E = dir;
            pick /= p;
        } else {
            pick = (pick - p) / (1.0 - p);
        }
    }
    payload.drawn += 1u;
    if (total > 0.0)
        found += total * chosen *
                 traceVisibility(P, E, ubo.params.y, kMaskModel);

    vec3 u = vec3(nextPair(payload), nextPair(payload).x);
    payload.throughput = brdf_sample(surf, u, payload.nextDir, payload.lastPdf);
    payload.nextOrigin = P;
    // A direction a pattern's bent normal allows and the surface does not.
    if (brdf_luma(payload.throughput) > 0.0 && dot(payload.nextDir, Ns) > 0.0)
        payload.flags |= kFlagContinue | kFlagScattered | kFlagIndirect |
                         kFlagReflected;
    return found;
}
#endif

// The body's finish on a shaded surface: `p` and `n` its object-space point
// and normal, `toWorld` its placement, `coatN` the world normal a coat lies
// along.
void applyFinish(inout BrdfSurface s, Finish f, vec3 p, vec3 n, mat3 toWorld,
                 vec3 coatN) {
    if (f.anisotropy > 0.0)
        brdf_brush(s, f.anisotropy * (toWorld * finish_brushing(f, p, n)));
    if (f.coat > 0.0) {
        float r = clamp(f.coatRoughness, 0.03, 1.0);
        brdf_coat(s, f.coat, r, coatN,
                  textureLod(uBrdfLut, vec2(max(dot(coatN, s.V), 0.0), r),
                             0.0).rg);
    }
}

// What the maps say comes back along V from a lobe of this roughness.
vec3 prefilteredAlong(vec3 dir, float roughness) {
    if (ubo.path.y >= 0.0) return vec3(ubo.path.y);
    float maxLod = max(ubo.params.x - 1.0, 0.0);
    vec3 c = textureLod(uPrefilter, dirToUV(dir), roughness * maxLod).rgb;
    // Near-mirror surfaces reflect the full-res environment instead of the
    // low-res prefilter base, so chrome shows a crisp room.
    float sharp = 1.0 - smoothstep(0.0, 0.15, roughness);
    return sharp > 0.0
               ? mix(c, textureLod(uEnvironment, dirToUV(dir), 0.0).rgb, sharp)
               : c;
}

// How far apart two neighbouring rays land on the surface, the way they are
// farthest: what mesh.frag reads off its derivatives. By way of another
// surface they are spread as wide as the lobe that sent them.
float rayFootprint(vec3 worldPos, float NdotV) {
    float pixel = 2.0 * abs(ubo.projInverse[1][1]) / float(gl_LaunchSizeEXT.y);
    float apart = distance(worldPos, ubo.viewPos.xyz) * pixel;
    if ((payload.flags & kFlagIndirect) != 0u && payload.lastPdf > 0.0)
        apart = max(apart,
                    gl_HitTEXT * 2.0 / sqrt(BRDF_PI * payload.lastPdf));
    return apart / max(NdotV, 0.05);
}

void main() {
    GeometryInfo g = geoms[gl_InstanceCustomIndexEXT];
    uint prim = gl_PrimitiveID;
    Vertex v0 = unpackVertex(g, prim * 3 + 0);
    Vertex v1 = unpackVertex(g, prim * 3 + 1);
    Vertex v2 = unpackVertex(g, prim * 3 + 2);

    vec3 bc = vec3(1.0 - attribs.x - attribs.y, attribs.x, attribs.y);
    vec3 pos = v0.pos * bc.x + v1.pos * bc.y + v2.pos * bc.z;
    vec3 nrm = normalize(v0.normal * bc.x + v1.normal * bc.y + v2.normal * bc.z);

    vec3 worldPos = vec3(gl_ObjectToWorldEXT * vec4(pos, 1.0));
    vec3 N = normalize(mat3(gl_ObjectToWorldEXT) * nrm);
    const vec3 Nsurf = N; // unflipped: glass needs the side it is hit from
    // Toward where the ray CAME from. It was the camera position, which is
    // only right for camera rays; a ray continuing through glass comes from
    // the pane.
    vec3 V = -normalize(gl_WorldRayDirectionEXT);
    // Remembered so a pattern's normal relief (below) bends the same way the
    // shading normal was flipped, instead of against it.
    float nrmFlip = 1.0;
    if (dot(N, V) < 0.0) { N = -N; nrmFlip = -1.0; }

    // G-buffer for the outline pass, written before the shadow-catcher branch
    // below returns. The FACE normal (from the triangle, not the interpolated
    // vertex normals) is what makes a hard edge an exact discontinuity.
    //
    // NOT flipped toward the viewer, unlike the shading normal N above. The
    // flip manufactures a 180-degree discontinuity wherever two neighbouring
    // facets straddle grazing incidence -- which is every silhouette on every
    // curved surface -- and the outline pass drew a band of false edges down
    // the side of each barrel because of it. Consistent winding already gives
    // neighbouring facets consistent normals.
    vec3 faceCross = cross(v1.pos - v0.pos, v2.pos - v0.pos);
    // A sliver triangle's cross product is noise; its normalize() would be a
    // random direction and a random edge with it.
    payload.gnormal = length(faceCross) > 1e-12
                          ? normalize(mat3(gl_ObjectToWorldEXT) * faceCross)
                          : N;
    payload.hitT = gl_HitTEXT;
    // The ground is invisible, so it reads as background: a body still gets a
    // silhouette against it, and the quad's own far border draws no horizon.
    payload.instId = (g.flags & kFlagShadowCatcher) != 0u
                         ? 0u
                         : gl_InstanceCustomIndexEXT + 1u;
    if (payload.instId == 0u) payload.hitT = -1.0;
    if ((payload.flags & kFlagAux) != 0u) return; // all the outlines need

    // ---- Shadow catcher (the ground plane): show the environment as if the
    // ray had missed, darkened by key-light shadow + contact occlusion. Keeps
    // the backdrop photographic while giving bodies something to sit on. ----
    if ((g.flags & kFlagShadowCatcher) != 0u) {
        vec3 dir = normalize(gl_WorldRayDirectionEXT);
        // Whatever the camera would have seen through this point, so the
        // plane is invisible except for what falls on it.
        vec3 env = ubo.params.w != 0.0 && ubo.path.y < 0.0
            ? studioBackdrop(dir)
            : environmentRadiance(dir);
        vec3 Lc = normalize(-ubo.lightDir.xyz);
        vec3 Lcs = coneSample(Lc, kSunCos, nextPair(payload));
        float sun = brdf_luma(traceVisibility(worldPos + N * surfaceEps(worldPos), Lcs, ubo.params.y, kMaskAll));
        // The ground looks further for what stands over it than a surface
        // does for its own creases: a tenth of the scene's diagonal. At a
        // surface's reach (45 mm for a car, whose floor is 40 mm up) four
        // rays in five missed the floor right above them.
        const float kGroundAOReach = 8.0;
        vec3 aoDir = cosineSample(N, nextPair(payload));
        float ao = brdf_luma(traceVisibility(worldPos + N * surfaceEps(worldPos), aoDir, kGroundAOReach * ubo.params.z, kMaskAll));
        const float kShadowStrength = 0.55; // how dark the umbra gets
        const float kAOStrength = 0.35;     // extra contact darkening
        float shade = mix(1.0, sun, kShadowStrength) * mix(1.0, ao, kAOStrength);
        payload.radiance = env * shade;
        return;
    }

    Material mat = materials[(g.flags & kFlagPerTriangleMaterial) != 0u
                                 ? g.triMats.u[prim]
                                 : g.materialIndex];
    if (mat.transmission > 0.0) {
        payload.radiance = glassSurface(worldPos, Nsurf, mat);
        return;
    }
    float roughness = clamp(mat.roughness, 0.03, 1.0);

#ifdef STILL_PATHS
    // A path is lit from the side of the FACE it met: at a silhouette the
    // interpolated normal can lean away from the viewer, and turning it over
    // there would light the edge from inside the body.
    vec3 Ng = dot(payload.gnormal, Nsurf) < 0.0 ? -payload.gnormal
                                                : payload.gnormal;
    nrmFlip = dot(Ng, V) < 0.0 ? -1.0 : 1.0;
    Ng *= nrmFlip;
    N = nrmFlip * Nsurf;
#endif
    const vec3 Ns = N;

    // Procedural surface pattern. A mesh is in its body's own frame and the
    // instance transform places it, so `pos`/`nrm` are in the frame the
    // raster path feeds as fragLocalPos, and the pattern axis is derived from
    // an extent measured in that frame. Modifies mat.baseColor + roughness in
    // place so both the direct and IBL terms below pick it up.
    vec3 dNormalObj;
    grain_apply(mat.baseColor, roughness, dNormalObj, mat.procParams, pos,
                abs(dot(nrm, grain_axisUnit(int(mat.procParams.w + 0.5)))),
                rayFootprint(worldPos, dot(N, V)));
    if (dot(dNormalObj, dNormalObj) > 0.0)
        N = normalize(N + nrmFlip * mat3(gl_ObjectToWorldEXT) * dNormalObj);

#ifdef STILL_PATHS
    float lean = dot(N, V);
    if (lean < 1e-3) N = normalize(N + (1e-3 - lean) * V);
    // What a path meets by way of a wide lobe is not seen sharply, and a
    // mirror there throws rare bright samples (the key, off a polished
    // rod, on dark carbon). Its own lobe is taken as wide as the one it
    // was found by, up to a roughness of 0.5, past which a single
    // reflection loses light. A surface seen directly or in a mirror
    // keeps its polish.
    if ((payload.flags & kFlagIndirect) != 0u && payload.lastPdf > 0.0)
        roughness = max(roughness,
                        min(pow(4.0 * BRDF_PI * payload.lastPdf, -0.25),
                            0.5));
    // Rays leave the smooth surface the normals describe, not the flat
    // triangle under it, which would shade its own neighbours in bands
    // (Hanika, "Hacking the shadow terminator"): out to where the
    // vertices' tangent planes put it, never in.
    vec3 lift = vec3(0.0);
    Vertex v[3] = Vertex[3](v0, v1, v2);
    for (int i = 0; i < 3; ++i) {
        vec3 n = nrmFlip * v[i].normal;
        lift -= bc[i] * min(dot(pos - v[i].pos, n), 0.0) * n;
    }
    // Then off it by more than a float's rounding at this distance from
    // the origin.
    float eps = surfaceEps(worldPos);
    vec3 P = worldPos + mat3(gl_ObjectToWorldEXT) * lift + eps * Ng;
    vec2 table = textureLod(uBrdfLut,
                            vec2(max(dot(N, V), 0.0), roughness), 0.0).rg;
    BrdfSurface surf = brdf_surface(N, V, mat.baseColor, mat.metallic,
                                    roughness, mat.optics.y, table);
    applyFinish(surf, mat.finish, pos, nrm, mat3(gl_ObjectToWorldEXT), Ns);
    payload.radiance = pathSurface(surf, P, Ns, mat);
#else
    // ---- No bounces: the picture the viewport draws, with a traced shadow
    // and a traced AO ray (docs/rendering/still-render.md#without-bounces).
    // The three-light rig, exactly as the viewport draws it: only the
    // KEY is shadowed; fill and rim are the soft fill that keeps shadows from
    // going black (mesh.frag's rule, and the reason the still used to read
    // flat -- it ran the key alone).
    float NdotV = max(dot(N, V), 0.0);
    vec2 envBRDF = textureLod(uBrdfLut, vec2(NdotV, roughness), 0.0).rg;
    BrdfSurface surf = brdf_surface(N, V, mat.baseColor, mat.metallic,
                                    roughness, mat.optics.y, envBRDF);
    applyFinish(surf, mat.finish, pos, nrm, mat3(gl_ObjectToWorldEXT), Ns);
    vec3 L = normalize(-ubo.lightDir.xyz);
    // Jitter the shadow ray in a small cone -> penumbrae as samples accumulate.
    vec3 Ls = coneSample(L, kSunCos, nextPair(payload));
    vec3 shadow = traceVisibility(worldPos + N * surfaceEps(worldPos), Ls, ubo.params.y, kMaskAll);
    vec3 direct = ubo.lightColor.rgb * ubo.lightDir.w * shadow *
                  brdf_light(surf, L, BRDF_KEY_ANGLE, mat.specular);
    direct += rigFillAndRim(surf, mat.specular);

    // ---- IBL ambient (split-sum, shared with the raster viewport) ----
    vec3 prefiltered = vec3(0.0);
    if (!surf.brushed) {
        prefiltered = prefilteredAlong(reflect(-V, N), roughness);
    } else {
        for (int i = 0; i < BRDF_TAPS; ++i)
            prefiltered +=
                prefilteredAlong(brdf_tap(surf, i), brdf_tapRoughness(surf));
        prefiltered /= float(BRDF_TAPS);
    }
    vec3 irradiance = ubo.path.y >= 0.0 ? vec3(ubo.path.y)
                                        : texture(uIrradiance, dirToUV(N)).rgb;
    vec3 around = surf.diffuse * irradiance +
                  surf.specAlbedo * prefiltered;
    if (surf.coat > 0.0)
        around = around * (1.0 - surf.coatAlbedo) +
                 surf.coatAlbedo *
                     prefilteredAlong(reflect(-V, surf.coatN),
                                      sqrt(surf.coatAlpha));

    // ---- Ambient occlusion: one cosine-hemisphere ray, local radius ----
    vec3 aoDir = cosineSample(N, nextPair(payload));
    vec3 ao = traceVisibility(worldPos + N * surfaceEps(worldPos), aoDir, ubo.params.z, kMaskAll);

    vec3 ambient = around * ao;

    // Direct dialed back (IBL supplies the environment fill), matching mesh.frag.
    payload.radiance = ambient + 0.5 * direct + mat.emissive;
#endif
}
