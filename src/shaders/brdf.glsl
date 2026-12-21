// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// How a surface reflects light: the ONE model, shared by the raster viewport
// (mesh.frag) and the path-traced still (closesthit.rchit), as grain.glsl
// shares the procedural figure. A Lambert diffuse under a GGX specular lobe
// with height-correlated Smith visibility and Schlick's Fresnel
// (docs/rendering/materials.md#the-reflectance-model). Included via
// GL_GOOGLE_include_directive; src/render/IBL.cpp integrates the same lobe
// into the table `envBRDF` comes from.
#ifndef BRDF_GLSL
#define BRDF_GLSL

const float BRDF_PI = 3.14159265359;

// The rig's lights are sources of a finite size, not points: without one, a
// polished surface would show each as a dot smaller than a pixel. Half the
// source's half-angle widens the lobe it is reflected in (Karis 2013). The
// key's 2 degrees is the cone the still jitters its shadow ray in; fill and
// rim stand for large soft sources.
const float BRDF_KEY_ANGLE = 0.035;
const float BRDF_SOFT_ANGLE = 0.15;

struct BrdfSurface {
    vec3 N;
    vec3 V;           // toward the viewer
    float NdotV;
    vec3 diffuse;     // the diffuse albedo, what the specular lobe left it
    vec3 F0;
    float alpha;      // roughness squared
    vec3 specAlbedo;  // the share of light from all round the lobe reflects
};

// `envBRDF` is the split-sum table's (scale, bias) at (NdotV, roughness).
// The diffuse gets what the specular lobe does not reflect toward this
// viewer, so a white surface in an even light returns exactly that light.
BrdfSurface brdf_surface(vec3 N, vec3 V, vec3 baseColor, float metallic,
                         float roughness, float reflectance, vec2 envBRDF) {
    BrdfSurface s;
    s.N = N;
    s.V = V;
    s.NdotV = max(dot(N, V), 1e-4);
    s.F0 = mix(vec3(reflectance), baseColor, metallic);
    s.alpha = roughness * roughness;
    s.specAlbedo = min(s.F0 * envBRDF.x + envBRDF.y, vec3(1.0));
    s.diffuse = baseColor * (1.0 - metallic) * (1.0 - s.specAlbedo);
    return s;
}

vec3 brdf_fresnel(vec3 F0, float cosT) {
    float c = clamp(1.0 - cosT, 0.0, 1.0);
    float c2 = c * c;
    return F0 + (1.0 - F0) * (c2 * c2 * c);
}

// GGX, from N x H rather than 1 - NdotH^2: at a polished surface's alpha the
// difference is smaller than a float's rounding of the subtraction.
float brdf_distGGX(vec3 N, vec3 H, float a) {
    vec3 NxH = cross(N, H);
    float NdotH = max(dot(N, H), 0.0);
    float a2 = a * a;
    float d = a2 * NdotH * NdotH + dot(NxH, NxH);
    return a2 / (BRDF_PI * d * d);
}

// Height-correlated Smith, over 4 NdotL NdotV.
float brdf_visGGX(float NdotV, float NdotL, float a) {
    float a2 = a * a;
    float gv = NdotL * sqrt(NdotV * NdotV * (1.0 - a2) + a2);
    float gl = NdotV * sqrt(NdotL * NdotL * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-7);
}

// What one of the rig's lights gives the eye, per unit of its colour times
// intensity. That intensity is the radiance a white matte surface square to
// the light shows, so the BRDF is times pi here. `specularScale` is the
// material's own `specular`, which dims these highlights only.
vec3 brdf_light(BrdfSurface s, vec3 L, float sourceAngle, vec3 specularScale) {
    float NdotL = dot(s.N, L);
    if (NdotL <= 0.0) return vec3(0.0);
    vec3 H = normalize(L + s.V);
    float a = min(s.alpha + 0.5 * sourceAngle, 1.0);
    vec3 spec = brdf_fresnel(s.F0, max(dot(s.V, H), 0.0)) *
                (brdf_distGGX(s.N, H, a) * brdf_visGGX(s.NdotV, NdotL, a));
    return NdotL * (s.diffuse + BRDF_PI * spec * specularScale);
}

#endif  // BRDF_GLSL
