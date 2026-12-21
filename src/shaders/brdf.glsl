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
    // Brushed (brdf_brush): the lobe's widths along the brushing T and across
    // it. A surface that is not brushed takes the round lobe and reads none of
    // this; a flag says so, which a compiler can fold where it is constant.
    bool brushed;
    vec2 alphaTB;
    vec3 T;
    vec3 B;
    // Under a clear coat (brdf_coat): its weight, its own GGX width, and the
    // normal it lies along, which is the surface's before a pattern bent it.
    float coat;
    float coatAlpha;
    vec3 coatN;
    float coatNdotV;
    float coatAlbedo; // the coat's own specAlbedo, times its weight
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
    s.brushed = false;
    s.alphaTB = vec2(s.alpha);
    s.T = s.B = s.coatN = N;
    s.coat = s.coatAlpha = s.coatAlbedo = 0.0;
    s.coatNdotV = s.NdotV;
    return s;
}

// Brushed along `t` (in the surface, its length how strongly, 0 to 1). The
// grooves leave the surface as smooth along them and rough across, so the
// highlight is drawn out ACROSS the brushing: Kulla and Conty's widths.
void brdf_brush(inout BrdfSurface s, vec3 t) {
    float strength = length(t);
    if (strength < 1e-3) return;
    s.T = normalize(t - s.N * dot(s.N, t));
    s.B = cross(s.N, s.T);
    s.brushed = true;
    s.alphaTB = max(s.alpha * vec2(1.0 - strength, 1.0 + strength), 1e-3);
}

// Under a clear coat of refractive index 1.5 lying along `n`. `envBRDF` is
// the table's at the coat's roughness and angle.
const float BRDF_COAT_F0 = 0.04;
void brdf_coat(inout BrdfSurface s, float weight, float roughness, vec3 n,
               vec2 envBRDF) {
    s.coat = weight;
    s.coatAlpha = roughness * roughness;
    s.coatN = n;
    s.coatNdotV = max(dot(n, s.V), 1e-4);
    s.coatAlbedo = weight * min(BRDF_COAT_F0 * envBRDF.x + envBRDF.y, 1.0);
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

// The two together where the lobe is not round (Burley's GGX, Heitz's
// Smith), and the round pair everywhere else. `wide` is added to both widths.
float brdf_lobe(BrdfSurface s, vec3 L, vec3 H, float NdotL, float wide) {
    if (!s.brushed) {
        float a = min(s.alpha + wide, 1.0);
        return brdf_distGGX(s.N, H, a) * brdf_visGGX(s.NdotV, NdotL, a);
    }
    vec2 a = min(s.alphaTB + wide, vec2(1.0));
    vec3 h = vec3(dot(s.T, H) / a.x, dot(s.B, H) / a.y, dot(s.N, H));
    float d = dot(h, h);
    float gv = NdotL * length(vec3(a * vec2(dot(s.T, s.V), dot(s.B, s.V)),
                                   s.NdotV));
    float gl = s.NdotV * length(vec3(a * vec2(dot(s.T, L), dot(s.B, L)),
                                     NdotL));
    return 0.5 / (max(gv + gl, 1e-7) * BRDF_PI * a.x * a.y * d * d);
}

// What the coat leaves of `base`, light that went in along L and came out
// toward the viewer, and what it reflects itself (times the cosine, as the
// base is): the same share is taken each way, so the whole is reciprocal and
// never more than came in.
vec3 brdf_underCoat(BrdfSurface s, vec3 L, vec3 H, float wide, float scale,
                    vec3 base) {
    float NdotL = max(dot(s.coatN, L), 0.0);
    float Fl = brdf_fresnel(vec3(BRDF_COAT_F0), NdotL).x;
    float Fv = brdf_fresnel(vec3(BRDF_COAT_F0), s.coatNdotV).x;
    base *= (1.0 - s.coat * Fl) * (1.0 - s.coat * Fv);
    if (NdotL <= 0.0) return base;
    float a = min(s.coatAlpha + wide, 1.0);
    float Fh = brdf_fresnel(vec3(BRDF_COAT_F0), max(dot(s.V, H), 0.0)).x;
    return base + scale * s.coat * NdotL * Fh * brdf_distGGX(s.coatN, H, a) *
                      brdf_visGGX(s.coatNdotV, NdotL, a);
}

// What one of the rig's lights gives the eye, per unit of its colour times
// intensity. That intensity is the radiance a white matte surface square to
// the light shows, so the BRDF is times pi here. `specularScale` is the
// material's own `specular`, which dims these highlights only.
vec3 brdf_light(BrdfSurface s, vec3 L, float sourceAngle, vec3 specularScale) {
    float NdotL = dot(s.N, L);
    if (NdotL <= 0.0) return vec3(0.0);
    vec3 H = normalize(L + s.V);
    vec3 spec = brdf_fresnel(s.F0, max(dot(s.V, H), 0.0)) *
                brdf_lobe(s, L, H, NdotL, 0.5 * sourceAngle);
    vec3 base = NdotL * (s.diffuse + BRDF_PI * spec * specularScale);
    if (s.coat <= 0.0) return base;
    return brdf_underCoat(s, L, H, 0.5 * sourceAngle, BRDF_PI, base);
}

// Reading a map filtered for a round lobe on a brushed surface: this many
// directions spread across the strokes, each as likely as the next, whose
// mean stands for the drawn-out lobe. The i-th; read each at the roughness
// brdf_tapRoughness, wide enough that the steps between them do not show.
const int BRDF_TAPS = 7;
vec3 brdf_tap(BrdfSurface s, int i) {
    float x = (2.0 * float(i) + 1.0) / float(BRDF_TAPS) - 1.0;
    // The slope below which that share of a GGX surface's facets lie.
    float slope = s.alphaTB.y * x / sqrt(1.0 - x * x);
    return reflect(-s.V, normalize(s.N + slope * s.B));
}
float brdf_tapRoughness(BrdfSurface s) {
    return sqrt(max(s.alphaTB.x, 0.4 * s.alphaTB.y));
}

// ---- What a path tracer needs of the same model ------------------------
//
// brdf_eval is the BRDF times the cosine for light from L, brdf_sample draws
// an L about where that is large, and brdf_pdf is the density it is drawn
// with, per steradian, so a sampled light and a sampled direction can be
// weighed against each other.

// An orthonormal frame round n (Frisvad).
void brdf_basis(vec3 n, out vec3 t, out vec3 b) {
    float sgn = n.z >= 0.0 ? 1.0 : -1.0;
    float a = -1.0 / (sgn + n.z);
    float bb = n.x * n.y * a;
    t = vec3(1.0 + sgn * n.x * n.x * a, sgn * bb, -sgn * n.x);
    b = vec3(bb, sgn + n.y * n.y * a, -n.y);
}

float brdf_luma(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }

// How often the coat's lobe is drawn: as the specular share below.
float brdf_coatShare(BrdfSurface s) {
    if (s.coat <= 0.0) return 0.0;
    float rest = brdf_luma(s.specAlbedo + s.diffuse);
    return clamp(s.coatAlbedo / (s.coatAlbedo + rest), 0.15, 0.85);
}

// How often the specular lobe is drawn of the rest: its share of what the
// surface reflects, and never so seldom that a dim lobe is found only by
// luck.
float brdf_specularShare(BrdfSurface s) {
    float spec = brdf_luma(s.specAlbedo), diff = brdf_luma(s.diffuse);
    if (diff <= 0.0) return 1.0;
    return clamp(spec / (spec + diff), 0.15, 0.85);
}

vec3 brdf_eval(BrdfSurface s, vec3 L) {
    float NdotL = dot(s.N, L);
    if (NdotL <= 0.0) return vec3(0.0);
    vec3 H = normalize(L + s.V);
    vec3 spec = brdf_fresnel(s.F0, max(dot(s.V, H), 0.0)) *
                brdf_lobe(s, L, H, NdotL, 0.0);
    vec3 base = NdotL * (s.diffuse / BRDF_PI + spec);
    return s.coat > 0.0 ? brdf_underCoat(s, L, H, 0.0, 1.0, base) : base;
}

// The visible normals' density (Heitz 2018), through the reflection.
float brdf_pdfGGX(vec3 N, vec3 H, float NdotV, float a) {
    float a2 = a * a;
    return brdf_distGGX(N, H, a) /
           (2.0 * (NdotV + sqrt(NdotV * NdotV * (1.0 - a2) + a2)));
}

float brdf_pdf(BrdfSurface s, vec3 L) {
    float NdotL = dot(s.N, L);
    if (NdotL <= 0.0) return 0.0;
    vec3 H = normalize(L + s.V);
    float spec;
    if (!s.brushed) {
        spec = brdf_pdfGGX(s.N, H, s.NdotV, s.alpha);
    } else {
        vec3 h = vec3(dot(s.T, H) / s.alphaTB.x, dot(s.B, H) / s.alphaTB.y,
                      dot(s.N, H));
        float d = dot(h, h);
        float v = length(vec3(s.alphaTB * vec2(dot(s.T, s.V), dot(s.B, s.V)),
                              s.NdotV));
        spec = 1.0 / (2.0 * (s.NdotV + v) * BRDF_PI * s.alphaTB.x *
                      s.alphaTB.y * d * d);
    }
    float base = mix(NdotL / BRDF_PI, spec, brdf_specularShare(s));
    if (s.coat <= 0.0) return base;
    float coat = dot(s.coatN, L) > 0.0
                     ? brdf_pdfGGX(s.coatN, H, s.coatNdotV, s.coatAlpha)
                     : 0.0;
    return mix(base, coat, brdf_coatShare(s));
}

// A GGX normal among those the viewer sees (Heitz 2018); V in the frame.
vec3 brdf_sampleVisibleNormal(vec3 V, vec2 a, vec2 u) {
    vec3 Vh = normalize(vec3(a * V.xy, V.z));
    float lensq = dot(Vh.xy, Vh.xy);
    vec3 T1 = lensq > 0.0 ? vec3(-Vh.y, Vh.x, 0.0) * inversesqrt(lensq)
                          : vec3(1.0, 0.0, 0.0);
    vec3 T2 = cross(Vh, T1);
    float r = sqrt(u.x), phi = 2.0 * BRDF_PI * u.y;
    float t1 = r * cos(phi);
    float w = 0.5 * (1.0 + Vh.z);
    float t2 = mix(sqrt(max(0.0, 1.0 - t1 * t1)), r * sin(phi), w);
    vec3 Nh = t1 * T1 + t2 * T2 + sqrt(max(0.0, 1.0 - t1 * t1 - t2 * t2)) * Vh;
    return normalize(vec3(a * Nh.xy, max(0.0, Nh.z)));
}

// Returns brdf_eval / pdf for the L it drew, or 0 when that L is under the
// surface: the share of a rough lobe that one reflection loses.
vec3 brdf_sample(BrdfSurface s, vec3 u, out vec3 L, out float pdf) {
    vec3 N = s.N, T, B;
    vec3 l;
    float coat = brdf_coatShare(s);
    if (u.z < coat) {
        N = s.coatN;
        brdf_basis(N, T, B);
        vec3 V = vec3(dot(s.V, T), dot(s.V, B), s.coatNdotV);
        l = reflect(-V, brdf_sampleVisibleNormal(V, vec2(s.coatAlpha), u.xy));
    } else if ((u.z - coat) < (1.0 - coat) * brdf_specularShare(s)) {
        T = s.T;
        B = s.B;
        if (!s.brushed) brdf_basis(N, T, B);
        vec3 V = vec3(dot(s.V, T), dot(s.V, B), s.NdotV);
        l = reflect(-V, brdf_sampleVisibleNormal(V, s.alphaTB, u.xy));
    } else {
        brdf_basis(N, T, B);
        float r = sqrt(u.x), phi = 2.0 * BRDF_PI * u.y;
        l = vec3(r * cos(phi), r * sin(phi), sqrt(max(0.0, 1.0 - u.x)));
    }
    L = normalize(l.x * T + l.y * B + l.z * N);
    pdf = brdf_pdf(s, L);
    return pdf > 0.0 ? brdf_eval(s, L) / pdf : vec3(0.0);
}

#endif  // BRDF_GLSL
