// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#version 450
#extension GL_GOOGLE_include_directive : require

#include "grain.glsl"  // procedural wood/plywood grain, shared with the ray tracer
#include "brdf.glsl"  // the reflectance model, shared with the ray tracer
#include "finish.glsl"  // brushing and clear coat, shared with the ray tracer
#include "tonecurve.glsl"  // the display transform, shared with the still

struct Light {
    vec4 direction;  // xyz = direction, w = intensity
    vec4 color;      // rgb = color, a = unused
};

layout(location = 0) in vec3 fragColor;
layout(location = 1) in vec3 fragNormal;
layout(location = 2) in vec3 fragWorldPos;
layout(location = 3) in vec3 fragViewPos;
layout(location = 4) in Light fragPrimaryLight;
layout(location = 6) in Light fragFillLight;
layout(location = 8) in Light fragRimLight;
layout(location = 10) in vec3 fragAmbientColor;
layout(location = 11) in float fragHighlight;
layout(location = 12) in vec4 fragClipDist;
layout(location = 13) in vec4 fragShadowCoord;
layout(location = 14) in vec4 fragShadowParams;
layout(location = 15) in vec4 fragAOParams;
layout(location = 18) in vec4 fragAOParams2;
layout(location = 16) in vec3 fragLocalPos;  // object space, for procedural grain

layout(location = 0) out vec4 outColor;

layout(push_constant) uniform PushConstants {
    mat4 model;        // world transform (also read here for the plywood axis)
    uvec4 highlight;   // used in the vertex stage
    vec4 material;      // x=metallic, y=roughness, z=specular, w=reflectance
    vec4 baseColor;     // per-instance albedo (used in the vertex stage)
    // Procedural surface pattern: x=GRAIN_PATTERN_* (see grain.glsl) + 8 *
    // the look's row in the finish buffer below, y=patternScale, z=patternContrast, w=pattern-axis index (0/1/2).
    // See the grain helpers below.
    vec4 procMaterial;
} pc;

// The vertex stage's UBO (mesh.vert), declared here for envRotation alone;
// the block must match mesh.vert's member for member.
layout(binding = 0) uniform UniformBufferObject {
    mat4 view;
    mat4 proj;
    vec4 viewPos;
    Light primaryLight;
    Light fillLight;
    Light rimLight;
    vec4 ambientColor;
    vec4 clipPlanes[4];
    mat4 lightViewProj;
    vec4 shadowParams;
    vec4 aoParams;
    vec4 aoParams2;
    // World direction -> the direction the environment maps are sampled in:
    // the studio turns with the camera unless the lights are locked to the
    // model (core/LightRig.h).
    mat4 envRotation;
} ubo;

// Image-based lighting maps (equirectangular; see IBL.cpp for the convention).
layout(set = 0, binding = 1) uniform sampler2D uIrradiance;  // diffuse env
layout(set = 0, binding = 2) uniform sampler2D uPrefilter;   // specular mips
layout(set = 0, binding = 3) uniform sampler2D uBrdfLut;     // env BRDF (RG)
// Key-light shadow map (ShadowRenderer, S1): compare sampler with a white
// border, so anything outside the light frustum reads unshadowed.
layout(set = 0, binding = 4) uniform sampler2DShadow uShadowMap;
// Blurred SSAO (SSAORenderer, S2): half-res, sampled by framebuffer position.
layout(set = 0, binding = 5) uniform sampler2D uAO;

// Finishes (docs/rendering/materials.md#finishes), one row to a look that
// has one. A look's row rides above its pattern id in procMaterial.x
// (pattern + 8 * row), because the push constant is full; row 0 is no finish.
// FINISHED is set in the pipeline such looks are drawn with, so every other
// body's shader has none of this in it.
layout(constant_id = 0) const bool FINISHED = false;
layout(set = 0, binding = 6, std430) readonly buffer Finishes {
    Finish finishes[];
};

const float PI = 3.14159265359;
// Must match IBL.cpp DirToEquirectUV exactly. The HDRI format is Y-polar;
// the world is Z-up, so world dirs swizzle into env space first.
vec2 dirToUV(vec3 d) {
    d = normalize(mat3(ubo.envRotation) * d); // the rig's turn of the studio
    d = vec3(d.x, d.z, -d.y); // world -> env
    float u = atan(d.z, d.x) / (2.0 * PI) + 0.5;
    float v = acos(clamp(d.y, -1.0, 1.0)) / PI;
    return vec2(u, v);
}

// Shadow factor for the primary light: 1 = fully lit, 1 - strength = fully
// shadowed. 3x3 PCF on top of the sampler's hardware 2x2 compare gives the
// soft penumbra; the normal-offset bias is applied in the vertex stage.
float primaryShadow() {
    if (fragShadowParams.w < 0.5) return 1.0;
    vec3 sc = fragShadowCoord.xyz; // ortho projection: w == 1
    if (sc.z <= 0.0 || sc.z >= 1.0) return 1.0; // outside the light's depth range
    vec2 uv = sc.xy * 0.5 + 0.5;
    float texel = fragShadowParams.z;
    float lit = 0.0;
    for (int x = -1; x <= 1; x++) {
        for (int y = -1; y <= 1; y++) {
            lit += texture(uShadowMap, vec3(uv + vec2(x, y) * texel, sc.z));
        }
    }
    return 1.0 - fragShadowParams.x * (1.0 - lit / 9.0);
}

// One of the rig's lights on the surface (brdf.glsl).
vec3 rigLight(BrdfSurface surf, Light light, float sourceAngle, float specularScale) {
    return light.color.rgb * light.direction.w *
           brdf_light(surf, normalize(light.direction.xyz), sourceAngle,
                      vec3(specularScale));
}

void main() {
    // Section view: clip fragments past ANY enabled plane (sections
    // intersect). Distances come interpolated from the vertex stage;
    // disabled planes carry a large negative value.
    if (any(greaterThan(fragClipDist, vec4(0.0)))) {
        discard;
    }
    // How far apart two neighbouring pixels are on the surface, the way they
    // are farthest. Out here because a derivative needs its whole quad.
    float footprint = max(length(dFdx(fragLocalPos)), length(dFdy(fragLocalPos)));
    // Normalize vectors
    vec3 normal = normalize(fragNormal);
    vec3 viewDir = normalize(fragViewPos - fragWorldPos);
    
    // Albedo from the per-instance base color (via the vertex stage).
    vec3 albedo = fragColor;

    // Real PBR params from the assigned material (no more color guessing).
    float metallic = pc.material.x;
    float roughness = clamp(pc.material.y, 0.03, 1.0);
    float specularScale = pc.material.z;
    float reflectance = pc.material.w;

    // Procedural surface pattern (object space so it tracks the part; shared
    // with the ray tracer via grain.glsl). facing = how parallel the surface
    // is to the pattern axis — the plywood layup, or a weave's sheet normal.
    // Taken against the geometric normal, BEFORE the weave's relief bends it.
    vec4 proc = pc.procMaterial;
    uint packed = uint(proc.x + 0.5);
    proc.x = float(packed & 7u);
    uint finishRow = packed >> 3;
    vec3 faceNormal = normal;
    vec3 patternAxis = grain_axisUnit(int(proc.w + 0.5));
    float patternFacing =
        abs(dot(normal, normalize(mat3(pc.model) * patternAxis)));
    vec3 dNormalObj;
    grain_apply(albedo, roughness, dNormalObj, proc, fragLocalPos,
                patternFacing, footprint);
    if (dot(dNormalObj, dNormalObj) > 0.0)
        normal = normalize(normal + mat3(pc.model) * dNormalObj);

    // Image-based ambient/environment lighting (split-sum). Replaces the flat
    // ambient term: diffuse from the irradiance map, specular from the
    // prefiltered map + BRDF LUT.
    vec3 R = reflect(-viewDir, normal);
    float NdotV = max(dot(normal, viewDir), 0.0);
    vec2 envBRDF = texture(uBrdfLut, vec2(NdotV, roughness)).rg;
    BrdfSurface surf = brdf_surface(normal, viewDir, albedo, metallic,
                                    roughness, reflectance, envBRDF);
    if (FINISHED) {
        Finish f = finishes[finishRow];
        if (f.anisotropy > 0.0) {
            // The mesh normal is turned by the inverse transpose, which for
            // the rigid placements bodies have is this, back to front.
            vec3 n = normalize(faceNormal * mat3(pc.model));
            brdf_brush(surf, f.anisotropy * (mat3(pc.model) *
                                 finish_brushing(f, fragLocalPos, n)));
        }
        if (f.coat > 0.0) {
            float r = clamp(f.coatRoughness, 0.03, 1.0);
            brdf_coat(surf, f.coat, r, faceNormal,
                      textureLod(uBrdfLut,
                                 vec2(max(dot(faceNormal, viewDir), 0.0), r),
                                 0.0).rg);
        }
    }

    vec3 irradiance = texture(uIrradiance, dirToUV(normal)).rgb;

    const float kMaxReflectionLod = 4.0; // kPrefilterMips - 1
    vec3 prefiltered =
        textureLod(uPrefilter, dirToUV(R), roughness * kMaxReflectionLod).rgb;
    if (surf.brushed) {
        float lod = brdf_tapRoughness(surf) * kMaxReflectionLod;
        prefiltered = vec3(0.0);
        for (int i = 0; i < BRDF_TAPS; ++i)
            prefiltered +=
                textureLod(uPrefilter, dirToUV(brdf_tap(surf, i)), lod).rgb;
        prefiltered /= float(BRDF_TAPS);
    }
    // The split sum takes F0 (inside specAlbedo), never a grazing-boosted F:
    // the table's bias already integrates the Fresnel rise, and multiplying
    // by it again washed rough dark dielectrics out to grey.
    vec3 specularIBL = prefiltered * surf.specAlbedo;
    vec3 diffuseIBL = surf.diffuse * irradiance;
    if (surf.coat > 0.0) {
        // The coat takes its share first and reflects the room itself.
        vec3 room = textureLod(uPrefilter, dirToUV(reflect(-viewDir, surf.coatN)),
                               sqrt(surf.coatAlpha) * kMaxReflectionLod).rgb;
        diffuseIBL *= 1.0 - surf.coatAlbedo;
        specularIBL = specularIBL * (1.0 - surf.coatAlbedo) +
                      room * surf.coatAlbedo;
    }

    // SSAO attenuates only the ambient/IBL terms — direct light occlusion is
    // the shadow map's job. gl_FragCoord * (1/framebufferSize) lands on the
    // matching texel of the (normalized-uv) AO target; the MSAA fragments of
    // one pixel share the single 1x AO value (accepted by design).
    float ao = 1.0;
    if (fragAOParams2.x > 0.5) {
        // Map the fragment through the 3D VIEWPORT rect, not the framebuffer:
        // the scene occupies a sub-rect (panels take the rest) while the SSAO
        // prepass fills its whole target, so a plain gl_FragCoord/framebuffer
        // divide sampled the wrong texel and ghosted nearby geometry onto
        // flat faces (visible as rails smeared across a deck).
        vec2 aoUV = gl_FragCoord.xy * fragAOParams.xy + fragAOParams.zw;
        ao = texture(uAO, aoUV).r;
    }
    // Specular occlusion (Lagarde/Frostbite): rough surfaces lose ambient
    // specular in occluded areas faster than smooth ones; identity when
    // ao == 1, so AO-off behavior is unchanged.
    float so = clamp(pow(NdotV + ao, exp2(-16.0 * roughness - 1.0)) - 1.0 + ao,
                     0.0, 1.0);

    vec3 ambient = ao * diffuseIBL + so * specularIBL;

    // Direct analytic lights add crisp key/fill/rim highlights on top of IBL.
    // Dialed back since IBL now supplies the environment fill.
    vec3 primaryLighting = rigLight(surf, fragPrimaryLight, BRDF_KEY_ANGLE, specularScale);
    vec3 fillLighting = rigLight(surf, fragFillLight, BRDF_SOFT_ANGLE, specularScale);
    vec3 rimLighting = rigLight(surf, fragRimLight, BRDF_SOFT_ANGLE, specularScale);

    // Combine IBL ambient + direct lights (direct scaled down to avoid
    // double-lighting now that IBL carries the environment). Only the primary
    // (key) light is shadowed; fill/rim/IBL are the soft fill that keeps
    // shadows from going black.
    vec3 finalColor = ambient + 0.5 * (primaryShadow() * primaryLighting +
                                       fillLighting + rimLighting);

    // GLASS (MeshRenderer::SetInstanceGlass marks it with a NEGATIVE alpha;
    // the push constant has no room for a flag). Clear glass scatters almost
    // nothing: what a pane shows is what is BEHIND it (the blend supplies
    // that), the environment REFLECTED — rising to a mirror at grazing
    // angles (Schlick at glass's F0) — and the lights' highlights, the glare,
    // which are not see-through at all. Shading it as a lit white surface
    // at low alpha, as a plain ghost is, read every pane as a grey veil.
    // bodyAlpha keeps only a faint, unlit tint of the glass's own colour.
    float outAlpha = pc.baseColor.a;
    if (pc.baseColor.a < 0.0) {
        float tint = -pc.baseColor.a;
        const float kGlassF0 = 0.04; // ((1.52 - 1) / (1.52 + 1))^2
        float Fv = kGlassF0 + (1.0 - kGlassF0) * pow(1.0 - NdotV, 5.0);
        vec3 mirror = textureLod(uPrefilter, dirToUV(R), 0.0).rgb;
        // The glare: the KEY light's glint, as the still draws it — a mirror
        // highlight sharp enough that a flat pane shows it only where it
        // really reflects the light. Fill and rim at an ordinary shininess
        // lit the whole face of a pane evenly and read as a grey sheen.
        vec3 Lk = normalize(fragPrimaryLight.direction.xyz);
        vec3 Hk = normalize(Lk + viewDir);
        float FH = kGlassF0 +
                   (1.0 - kGlassF0) * pow(1.0 - max(dot(viewDir, Hk), 0.0), 5.0);
        vec3 glare = primaryShadow() * fragPrimaryLight.color.rgb *
                     fragPrimaryLight.direction.w *
                     pow(max(dot(normal, Hk), 0.0), 2048.0) * FH * 4.0;
        float glareLuma = dot(glare, vec3(0.2126, 0.7152, 0.0722));
        float tintAlpha = 0.35 * tint;
        outAlpha = clamp(tintAlpha + Fv + glareLuma, 0.02, 1.0);
        // Hovered (0.5) or selected (1.0), a pane has to SHOW it. The tint
        // below is mixed into the colour either way, but at glass's own
        // alpha — 0.05 face-on — the blend threw it away and a picked
        // crystal looked exactly like an unpicked one.
        outAlpha = max(outAlpha, min(fragHighlight, 1.0) * 0.7);
        vec3 premultiplied =
            albedo * 0.5 * tintAlpha + mirror * Fv + glare;
        finalColor = premultiplied / outAlpha;
    }

    // Radiance -> sRGB display value (tonecurve.glsl): exposure, ACES, the
    // sRGB encode — the curve the path-traced still applies on the CPU.
    finalColor = toneToDisplay(finalColor);

    // Face highlight tint: selected (>= 1) strong, hovered (0.5) subtle.
    // The selected value carries a palette index (1 + tint, see mesh.vert):
    // the selection's amber, then the simulation's boundary conditions --
    // a fixed support, a loaded face, a topology keep face, a bonded
    // interface -- so a face reads as what it IS, not as "picked". The
    // order is MeshRenderer::HighlightTint's.
    const vec3 kTints[5] = vec3[5](
        vec3(1.0, 0.65, 0.15),   // selection
        vec3(0.20, 0.80, 0.35),  // fixture: green, every FEM tool's convention
        vec3(0.85, 0.30, 0.75),  // load: magenta
        vec3(0.25, 0.75, 0.95),  // keep: cyan, like its diamond glyph
        vec3(0.95, 0.80, 0.20)); // bond: amber seam
    float strength = fragHighlight >= 0.75 ? 0.55 : fragHighlight * 0.55;
    int tintIndex = clamp(int(fragHighlight + 0.5) - 1, 0, 4);
    finalColor = mix(finalColor, kTints[tintIndex], strength);

    // Extra multi-select sub-draws (highlight.z sentinel): the geometry was
    // already shaded by the main draw; keep ONLY this range's tinted
    // fragments, or the redraw's plain fragments would overwrite the other
    // ranges' tint at equal depth.
    if (pc.highlight.z == 0xFFFFFFFFu && fragHighlight < 0.75)
        discard;

    // Per-instance alpha (ghosted in-context instances, A4; glass, above).
    // Opaque instances carry 1.0 and render through a blend-disabled
    // pipeline, so this only takes effect on the ghost pass.
    outColor = vec4(finalColor, outAlpha);
}