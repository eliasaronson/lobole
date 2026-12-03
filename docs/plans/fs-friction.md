# Frictions from the FS car: what is left

The Formula Student car (a 2009-placement assembly) found frictions in the
app; most have landed and are described in the area docs. Two are not
built.

## The first frame after opening a big assembly

The first projection tessellates every part body in parallel
(`PrewarmTessellations`) but on the frame: windowed, the first frame of
the FS car holds the main thread 1.8 s (docs/assemblies/README.md
#opening-a-big-assembly). The fix is the open's tessellation as a job:
the prewarm started when the open lands, the frame drawing what is ready
(each body's mesh appears when its group finishes) and the upload of each
finished group on the frame, so no frame waits on the mesher. Measure it
first with `tools/profile.sh --app` on the car, windowed under Xvfb, to
confirm the prewarm (and not the upload or the outline adjacency) is the
1.8 s.

## A sandwich core's shear strength

A ply marked `core` carries the section's transverse shear
(docs/simulation/README.md#laminates), but nothing checks the core's shear
STRESS against its strength, and a honeycomb core fails in shear (or the
faces wrinkle) long before a face ply's Tsai-Wu index says so.

- The core ply gets shear strengths (`tau_L`, `tau_W` for a honeycomb's
  ribbon and transverse directions; one value for a foam), in the material
  row or the ply.
- The shell result reports the core's transverse shear stress
  (Q / (d) with d the faces' centroid distance, Allen) and a core shear
  index, beside the ply indices; the governing factor of safety includes it.
- Face wrinkling (Hoff-Mautner, 0.5 (E_f E_c G_c)^(1/3)) as a second index,
  where the core's E is stated.

Verified against a sandwich beam in three-point bending whose core
shear failure load is closed-form, and a `[shells]` test that a layup with
no core strength stated refuses the index rather than reading it as zero.
