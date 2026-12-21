// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// How a surface was worked and coated: the brushing that draws its highlight
// out, and a clear coat over it (docs/rendering/materials.md#finishes).
// Shared by the raster viewport (a row of the Finish buffer) and the
// path-traced still (the tail of its material), as grain.glsl shares the
// procedural figure. Everything is in OBJECT space, so a finish stays with
// the part; there are no UVs to run it along.
#ifndef FINISH_GLSL
#define FINISH_GLSL

// Mirrors CADMaterials::FinishRow, which CADMaterials::RowOf fills.
struct Finish {
    float anisotropy;   // 0 = not brushed
    float circular;     // 0 = brushed along `axis`, 1 = round it
    float coat;         // the clear coat's weight, 0 = none
    float coatRoughness;
    vec3 axis;          // unit
    float fadeRadius;   // round `centre`, where a circular brushing runs out
    vec4 centre;        // xyz, on the axis
};

// The direction the surface is brushed in at `p`, in object space, and how
// strongly: the length runs to 0 where the brushing has no direction in the
// surface -- a sheet's cut end, the middle of a spun disc -- and with it the
// anisotropy, rather than the highlight turning about at random there.
vec3 finish_brushing(Finish f, vec3 p, vec3 n) {
    vec3 dir = f.axis;
    float fade = 1.0;
    if (f.circular > 0.5) {
        dir = cross(f.axis, p - f.centre.xyz);
        float r = length(dir);
        fade = smoothstep(0.0, f.fadeRadius, r);
        dir /= max(r, 1e-6);
    }
    vec3 t = dir - n * dot(n, dir);
    float s = length(t);
    return s > 1e-4 ? t * (fade * smoothstep(0.1, 0.4, s) / s) : vec3(0.0);
}

#endif  // FINISH_GLSL
