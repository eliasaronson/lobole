# Materials and appearance

How a body gets its look: the physical material it is made of, the
procedural figure some materials carry, an optional visual override, and
glass.

## Materials

A material is a slug on the body's creating feature (`Feature::m_material`),
stamped onto its bodies each regeneration (`Body::material`), and resolved
into `CADMaterials::MaterialProperties` (`src/cad/CADMaterials.{h,cpp}`):
base colour, metallic, roughness, specular, reflectance, plus the physics —
density, Young's modulus, Poisson's ratio, yield, and for a printed plastic
its interlayer strength — that mass properties, the
BOM and FEM read. `DEFAULT` is the empty slug and carries no physics
(density 0, so mass reports none rather than a guess). The accepted slugs
are `MaterialLibrary::AllSlugs()` (`describe` reports them as
`material_slugs`). `petg` and `pla` are the printed parts' materials:
1270 and 1240 kg/m³ and their filament datasheets' moduli, where generic
plastic would read a printed part a fifth light; how a printed part is modelled to fit is its print process,
not its material ([../tolerances/README.md](../tolerances/README.md#printed-parts)).
`tpu` is TPU 95A as printed (a gasket, a bumper): 1220 kg/m³ and a
modulus of 7.8 MPa from Bambu Lab's datasheet, and no yield, since an
elastomer has none; a study on it reports stress without a factor of
safety, and its linear solve is honest only for small strains. A CAM job
does not cut it (no chip-load band exists for an elastomer).
`steel_4130_normalized` is AISI 4130 chromium-molybdenum steel,
normalized, the tube of a space frame or a wishbone: 7850 kg/m³, E 205 GPa,
ν 0.29 and a yield of 435 MPa, from MatWeb's "AISI 4130 Steel, normalized
at 870°C (1600°F)" (ASM data; the ultimate is 670 MPa), a typical figure
where the aluminium grades carry their specification's minimum, since
AMS 6360's tube minimum is not public. It looks like `steel`, cuts and
bends as steel (`FamilySlug`), prints `AISI 4130 N` on a drawing, and
has no thermal row (the sheet gives no expansion).
`polycarbonate` is clear sheet (a guard, a cover): 1200 kg/m³, Makrolon GP
sheet's typical modulus and yield, and it transmits like glass at its
index, 1.586. `fr4` is the glass-epoxy laminate (EPGC 202): 1900 kg/m³ and
a 24 GPa modulus from Röchling's Durostone EPF S3 sheet, an isotropic
approximation of a woven laminate. No Poisson's ratio is published for
it, so a structural study of an FR4 body is refused and the row is for its
mass, as the bimetal's is. `epp_foam` is expanded polypropylene bead foam
at 45 kg/m³ (an impact attenuator, a seat's padding): a bead foam is sold
by its moulded density in grams per litre, so another grade is this row
with `set_mass_override {density_kg_m3}`. It carries no stiffness -- a
foam crushes, and a linear study of one is not a study of it -- so a
structural study of it is refused.


### The feature that holds a material

The material is written on the feature that CREATED the body (its
`created_by`), and the stamp keys on it, so the regeneration that a
material edit skips (material is out of the chain hash: a recolour is a
cache hit) still reaches every body.

- Add and Cut keep a body's creator, so a body's material survives every
  pocket, boss and fillet.
- A Boolean, a body pattern or mirror, and a Split RE-OWN a body: they erase
  the one they were given and make a new one, named and owned by
  themselves. With no material of their own they continue their source's
  (`Feature::MaterialSource`: the Boolean's target, the pattern's seed, the
  split body), followed back through a chain of them. So a steel block
  unioned with a boss and then subtracted from is still steel, and stays
  so when the steel is set after the booleans exist. A material set on the
  re-owning feature wins; the tool of a Boolean gives none.
- `set_material` and `set_appearance` address a body by `feature_id` (its
  `created_by`), by index into `get_state`'s bodies, or by `body_name`. A
  name two bodies share is refused naming them; an unknown one is refused
  listing the bodies there are. Every form writes the creating feature,
  so after a Boolean the body has the Boolean's name and a write lands on
  the Boolean. The feature tree's right-click menu writes there too.
- A `feature_id` that creates no body -- a cut, a fillet, a modelled
  thread, a sketch -- is **refused**, naming the feature that made the body
  it modifies ("It modifies 'boss', made by feature_id 2 (Extrude
  'boss')"), or the bodies there are when it touches none: the write would
  land on a feature no body takes its material from, and the call used to
  answer ok and set nothing (the clock and the counter weighed every body
  null that way). A feature a body's material is continued from (a
  Boolean's target, through `MaterialSource`) is accepted, since its
  material reaches that body.
- A body's [mass override](../inspect/README.md#mass-overrides) is held
  beside the material and stamped by the same key: a density override is
  continued as the material is; a mass override (one body's mass) follows
  the body through a Boolean or a Cradle and is shared by volume among a
  Split's pieces
  ([mass overrides](../inspect/README.md#mass-overrides)).
- The appearance override is not continued the same way: a Boolean's body
  shows the Boolean's appearance, which is empty unless one was set on it.

### Grades

A shop orders an alloy and a temper, not "aluminium", so aluminium is
graded rows only: `aluminum_6061_t6`, `aluminum_6082_t6`,
`aluminum_7075_t6` and the sheet alloy `aluminum_5052_h32`. There is no
generic `aluminum`: across alloys the yield runs from under 100 MPa to over
500 and the conductivity from 120 to 237 W/(m·K), so no one row is right,
and a document naming it is refused at load, naming the grades. Each grade
carries its specification's MINIMUM yield for plate (240 MPa: ASTM B209 for
6061-T6/T651 at 6.3-100 mm, EN 485-2 for 6082-T6/T651 at 12.5-100 mm; 460
MPa, EN 485-2 for 7075-T6/T651 at 3-50 mm; 151.7 MPa, MIL-HDBK-5J Table
3.5.1.0(b1) for 5052-H32 at 0.43-50.8 mm, across the grain), which
is what a design may count on; its modulus (68.9, 70, 72 and 69.6 GPa); its
thermal numbers, but for 5052's, which is not cited yet ([../simulation/README.md](../simulation/README.md#thermal)); and
one density and look. Every row has a `grade`,
what a drawing's parts list and title block print: a grade row its grade
(`6082-T6`), a generic row its name in capitals (`STEEL`), which says
that no grade was chosen (`MaterialLibrary::GradeOf`,
[../drawings/README.md](../drawings/README.md#parts-lists-and-balloons)).

Titanium has a grade row beside the generic one: `titanium_6al4v`
(Ti-6Al-4V, ASTM Grade 5, annealed), what a machined titanium part is
made of. 4430 kg/m³, E 113.8 GPa and nu 0.342 (ASM Aerospace
Specification Metals' Grade 5 annealed datasheet, MatWeb data), yield
830 MPa and an ultimate of 900 MPa, the annealed condition's minimums as
voestalpine's Grade 5 datasheet gives them (the ASM sheet's typical 880 and
950 are not), 6.7 W/(m·K) and 8.6e-6 per K over 20-100 °C. Its grade is
`Ti-6Al-4V`. The generic `titanium` is commercially pure Grade 2 (UNS
R50400) throughout, not a blend: 4510 kg/m³, E 105 GPa, nu 0.37, yield
275 MPa (the low end of the datasheet's 275-410, Grade 2's minimum) and
ultimate 344 MPa, 16.4 W/(m·K) and 8.6e-6 per K over 0-100 °C (ASM
Aerospace Specification Metals' *Titanium Grade 2* datasheet, MatWeb
data); its grade prints `Ti Grade 2`. A part that needs the alloy's
strength names `titanium_6al4v`. A row's ultimate strength, where one is cited, is reported as
`ultimate_mpa` in `describe`'s materials and read by no study.

`MaterialLibrary::FamilySlug` reads a grade as its family (`aluminum`) for
a consumer that knows materials only that way: CAM's chipload classes
(`cam::CutClassOf`). Sheet metal's bend data is for 6061-T6 and 5052-H32
among the aluminium grades and the tube rules for 6061-T6, and each refuses
a grade it does not carry.

### Building materials

What a house is made of, so its mass and its parts list mean something and
a finish is not an appearance override on concrete: `brick` (fired clay,
1850 kg/m³), `roof_tile` (concrete tile, 2200), `plaster` (gypsum, 1150),
`roofing_felt` (bitumen, 1100), `render` (cement render, 1900) and `soil`
(1650). Each density is the middle of a handbook range for the material of
the body, not a wall's bulk with its mortar and voids; the ranges and their
sources are beside the values in `CADMaterials.cpp`. All are matte and
non-metallic: brick a muted red-brown, tile a darker one, plaster
off-white, felt near-black, render light grey, soil dark brown.

FEM moduli are given where a source gives one (brick masonry 10 GPa, a
concrete tile 25, gypsum plaster 2, render 12), with no yield, since all are
brittle: a study reports stress and no factor of safety. Felt (viscoelastic)
and soil (not a linear solid) carry none, as rubber carries none, so a study
on them refuses rather than answering with a made-up modulus. CAM's cutting
data reads them, with concrete, glass and ruby, as `NotCut`: a feed check on
such a body says the material is not one a router cuts, rather than that no
material was set (`cam::CutClassOf`).

The viewport shades metallic-roughness PBR in `mesh.frag`; the path tracer
reads the same values through `RTMaterial` (`RayTracingRenderer.h`), so the
two agree.

### The reflectance model

One model, `src/shaders/brdf.glsl`, `#include`d by both `mesh.frag` and
`closesthit.rchit`, so a surface reflects light the same way in both:

- a **GGX lobe** (height-correlated Smith, Schlick's Fresnel) of width
  roughness², whose reflectance at normal incidence is `reflectance`, going
  to the base colour with `metallic`;
- a **Lambert diffuse** that gets exactly what the lobe does not reflect
  toward the viewer: 1 minus the lobe's total reflectance at this angle, read
  from the table the split sum uses. `IBL.cpp` integrates the same lobe into
  that table, so a white surface gives back all the light it gets. A rough
  white metal does not (0.31 of it at roughness 1): light that would bounce
  between the facets of one lobe is left out;
- a [finish](#finishes) over them.

The rig's lights have a size: half the source's half-angle widens the lobe a
highlight is drawn with (`BRDF_KEY_ANGLE`, the 2° the still jitters its shadow
ray over; `BRDF_SOFT_ANGLE` for fill and rim, about the width a polished
surface's highlight had before the model was one). `specular` scales those
highlights and nothing else.

**An unknown slug is refused, never defaulted.** A default would render as a
plausible metal while reporting no mass.

- `CADMaterials::MaterialTypeFromString` throws, naming the accepted set
  (`SlugList()`); the empty slug stays legal and means default.
- `TryMaterialTypeFromString` is the `[[nodiscard]] bool` form.
- `GetMaterialOrDefault` is for draw-time consumers that must not throw —
  renderer sync, mass properties, mesh export, panel labels.
- **`Feature::SetMaterial` is the one funnel** and validates there; every
  ingress goes through it — the `set_material` RPC and `FeatureFromJson`,
  which is what `add_feature`, `modify_feature` and document load use.

`tests/test_conventions.cpp` scans string-to-enum parsers by the name
`*FromString`, so a new parser belongs under that name.

## Surface patterns

A figure — wood grain, plywood plies, a woven composite — is procedural.
There are no textures and no UVs anywhere in the appearance system. The
figure is evaluated in object (part-local) space, so it stays glued to the
part under any transform, and it lives in exactly one place,
`src/shaders/grain.glsl`, `#include`d by both `mesh.frag` and
`closesthit.rchit` so the viewport and the still cannot drift.

1. **The material names the figure**: `MaterialProperties::pattern` — a
   `CADMaterials::SurfacePattern`: `Flat`, `Wood`, `Plywood`, `Weave` — with
   `patternScale` (per mm) and `patternContrast` (0..1), set per material in
   the `pattern(...)` table in `CADMaterials.cpp` (oak, pine, walnut, maple,
   beech, birch and pine plywood, carbon fibre). Every metal, plastic and ceramic, and MDF,
   is `Flat`.
2. **One `vec4` carries it**: `(pattern, scale, contrast, axis)` — the
   `procMaterial` field of the mesh push constant on the raster path and
   `RTMaterial::procParams` on the traced one.
3. **`CADMaterials::PatternAxis`** derives the axis from the part's
   object-local extent: solid wood runs along the **longest** extent (a
   board's length), sheet patterns (plywood, weave) across the **thinnest**
   (the sheet normal). Both paths call it on the untransformed extent — the
   rule belongs to the pattern, not to a renderer — so a rotated occurrence's
   grain runs the same way in the viewport and in a still.
4. **`grain_apply()`** darkens albedo toward the figure, raises roughness,
   and returns an object-space normal perturbation (`dNormalObj`) for the
   caller to rotate into its own frame. It is a no-op for `Flat`.

**Patterns are functions and materials are parameters to them.** Never
branch on a `MaterialType` in a shader. A new material is a row; a new
pattern is a row plus one branch in `grain.glsl`. The raster push-constant
block is at the 128-byte Vulkan floor, so **a new pattern must fit inside the
existing `vec4`**; one needing more parameters needs an id-indexed material
buffer, the shape the path tracer already uses.

**The weave** is a 2/2 twill: cells are `floor(uv * scale)`, the warp floats
on top when `mod(ci.x - ci.y + 4, 4) < 2` (the one-cell shift per row is what
reads as twill's diagonal rather than a checkerboard), and the tow
cross-section is `sin(pi * f)`, so the gaps fall out as `1 - h`. The figure
is carried by **normal relief**, not tint: carbon's albedo is near black, and
the look of a laminate is light running along each tow, which bending the
shading normal across the tow produces from a round lobe. The resin's gloss is
a [clear coat](#finishes) lying flat over the relief. The weave
fades out on cut edges. Base colours and relief strengths are tuned against a
render, not derived.

**Seen from afar** the tows come near the size of a pixel, and drawn they
would beat against the pixel grid into moiré. `grain_weave` is told how far
apart two neighbouring pixels land on the surface: `mesh.frag` reads it off
the derivatives of the object-space position, `closesthit.rchit` works it out
from the ray's length and angle, wider by way of a rough surface. From three
and a half pixels to a tow down to under two, the tint and the relief fade to
what they average to, and the slopes that went with the relief come back as
roughness (their variance, twice, on the lobe's alpha squared), so the sheet
keeps the breadth of its shine.

## Appearance override

The look can be overridden without changing the physics — blue HDPE barrels,
painted steel, stained pine:

```cpp
struct Appearance {                    // src/core/Feature.h
  std::optional<glm::vec3> color;      // LINEAR base colour
  std::optional<float> roughness;      // 0..1
  std::optional<float> metallic;       // 0..1
  // and a finish: anisotropy, brush, brushAxis, clearcoat, clearcoatRoughness
  bool painted;                        // `color` hides the material's own look
};
```

- Persisted on the creating feature (`Feature::m_appearance`), stamped onto
  its bodies (`Body::appearance`) in a post-pass of `Document::Regenerate`,
  and **stripped from the regeneration chain hash**, so a recolour executes
  no features (`tests/appearance_smoke.py` asserts `executed == 0`).
- **Resolve order** (`ui::ResolveBodyLook`, `src/ui/BodyAppearance.cpp`):
  palette colour → import colour (`Body::displayColor`, from an XCAF STEP
  import) → material → appearance fields on top. A colour-only override on a
  body with no material resolves against a neutral dielectric (metallic 0,
  roughness 0.6), not `DEFAULT`'s metal. Overriding the colour of a patterned
  material keeps the pattern; [painting](#painted) it does not.
- The merge edits CPU-resolved values, so the push constant does not grow.
- Mass properties, FEM and the BOM read `Body::material` only (or, in an
  assembly, the placement's `material`, which overrides every body's); an
  appearance never reaches physics.
- The colour is **linear**, not sRGB: the renderer lights it as linear and
  STEP/GLB export is handed it as linear, so an sRGB 0.5 grey is about 0.2.
  The [tone curve](README.md#tone-mapping) shows a lit linear colour about as
  its sRGB encode, so a value converted from a photograph (c^2.2) renders
  near the photograph — no extra darkening.

`set_appearance {feature_id | body, color?, roughness?, metallic?,
anisotropy?, brush?, brush_axis?, clearcoat?, clearcoat_roughness?, painted?}`
sets it; no optional field clears it; a colour given as 0..255 is refused with
a hint. `get_state` echoes it per body; the body context menu in the feature
tree has an **Appearance** submenu for the first three and **Painted**.

### Painted

A colour over a material with a figure is a TINT: stained pine keeps its
grain, and a red carbon panel its weave. Paint covers. `painted: true` (vNEXT,
with a `color`, refused without one) puts a plain matt dielectric of that
colour in place of everything the material looks like: its pattern, metal,
brushing, clear coat and transparency. The other fields then describe the
paint: gloss car paint is `{color, painted: true, clearcoat: 1,
clearcoat_roughness: 0.05}`. On a [face](#a-face-of-its-own) it covers that
face alone. The mass, FEM and BOM still see the material under it. In the
menu, ticking **Painted** paints the colour shown.

### A face of its own

One face of a body can wear its own appearance (v164) — a wall brick outside
and plaster inside, a painted end on a bare bar:

- **Held** on the body's creating feature beside the body override, as
  `Feature::m_faceAppearances` (`FaceAppearance {element, look}`), keyed by
  the face's **element name** ([toponaming](../modeling/toponaming.md)). A
  face a later feature made — a cut's floor or wall — is still a face of the
  body, named in its `ElementMap`, so it is painted on the body's creating
  feature too. Serialized as `face_appearance` [{`element`, and the
  appearance's fields}]; stripped from the chain hash like
  `appearance`.
- **Resolved** at every regeneration by the same stamp
  (`Document::Regenerate`): each name is looked up in the `ElementMap` of
  every body its feature created and lands in `Body::faceAppearances` (face
  index → override). A face a later feature modified or cut in pieces is
  renamed `…;M<tag>` / `…;M<tag>[…]` (a piece,
  [split pieces](../modeling/toponaming.md#split-pieces)); the paint follows it to every face
  so descended (a pocket in a painted top leaves the top painted). A name that resolves on none of them is **kept and
  reported** — `Feature::UnresolvedFaceLooks`, a warning carrying
  `face_appearance` in every regeneration summary (so the response to the
  edit that lost the face says so), and `face_appearance_unresolved` on the
  feature in `get_state`. A feature with no body this time (suppressed,
  rolled back, failed) reports nothing; its faces are absent, not stale.
- **Look:** `ui::ResolveFaceLook` lays the face's set fields over the BODY's
  resolved look, so an unset field inherits the body's appearance, then its
  material. On a body with no material a face override is the same neutral
  dielectric a body override is.
- **Viewport:** the body stays one tessellation and one instance.
  `ui::FaceLookRuns` cuts its triangles (`triangleFaces`; a face's triangles
  are contiguous) into runs that share a look, and `MeshRenderer` draws one
  `vkCmdDrawIndexed` per run with its own push constant (`MeshLookRun`).
  Highlight ranges are vertex ranges, which a sub-draw keeps, so selection
  and hover look as before. A body with no face override draws exactly as it
  did — the pixel baseline does not move. A Derived reference ghost ignores
  face looks (it is one translucent tint).
- **Path tracer:** the body stays ONE geometry with a material per look and
  a per-triangle material index (`RT_GEOM_PER_TRIANGLE_MATERIAL`, read by
  `closesthit.rchit` and `section.rahit`). One geometry per colour would
  have made the still's outline pass draw a body boundary along every colour
  change.
- **STEP:** an XCAF colour on the face's sub-shape label, over the body
  product's own colour (`StepBody::faceColors`). Import reads the product
  colour only, so a round trip through our own importer loses the face.
- **glTF/OBJ/PLY:** a colour and a PBR material on the face's sub-shape of
  the prototype shape, so the writer emits that face as its own primitive.

`set_appearance {feature_id | body, element, ...}` with an appearance's fields
paints one face; `element` is a face name from `list_elements` on that body
(an edge is refused, as is a name that names no face). With no optional field
it clears that face — even a stale one, which is how a stale override goes.
`get_state` lists a body's painted faces as `face_appearance` [{`element`,
`face`, …}], the face index being the one `list_elements` and `select_face`
use. There is no GUI for it yet.

Not supported: a per-occurrence appearance override (the same part coloured
differently in two places of an assembly), and image textures. A per-occurrence MATERIAL does exist (`set_occurrence_material`,
v135): it replaces every body's material for mass, the BOM, rendering and
STEP ([assemblies](../assemblies/README.md#configurations-per-placement)).

## Finishes

What was done to a surface over its colour and roughness
(`CADMaterials::Finish`), on a material row or an
[appearance](#appearance-override), a body's or one face's:

| field | meaning | range |
|---|---|---|
| `anisotropy` | brushed: how far the highlight is drawn out ACROSS the strokes | 0..1, 0 = not |
| `brush` | `linear` (strokes along the axis) or `circular` (round it) | refused otherwise |
| `brush_axis` | the axis, in the body's own frame | a direction; default derived |
| `clearcoat` | a clear coat's weight: lacquer, or the resin over a laminate | 0..1, 0 = none |
| `clearcoat_roughness` | the coat's own roughness | 0..1 |

Brushed sheet is `anisotropy` about 0.5; a spun or faced disc the same with
`brush: circular`; car paint is a colour with `clearcoat: 1,
clearcoat_roughness: 0.05` and `metallic: 0`.

- **The brushing's direction needs no UVs.** `finish.glsl` derives it from the
  object-space position, the axis and the body's local centre, so it stays
  with the part. Linear strokes are the axis laid into the surface, and fade
  out where the surface faces along it (a sheet's cut end); circular ones run
  round the axis, and fade out in the middle of a disc. The default axis
  (`CADMaterials::BrushAxis`) is the longest extent for linear strokes, and
  for circular ones the extent farthest from the median of the three: a
  shaft's length, a disc's thickness, Z for a cube.
- **The lobe** gets a width along the strokes and one across
  (`alpha * (1 ∓ anisotropy)`, Kulla and Conty). The environment map is
  filtered for a round lobe, so the viewport and a still without bounces take
  the mean of seven reads spread across the strokes (`brdf_tap`); a still that
  follows bounces samples the lobe itself.
- **The coat** is a smooth dielectric (reflectance 0.04, index 1.5) of its own
  roughness along the unpatterned normal, over the base. It takes its Fresnel
  share of the light going in and again of the light coming out, so the
  whole never gives back more than it got.
- **Viewport:** the mesh push constant is full, so a look with a finish takes
  a row in a per-frame storage buffer (`MeshRenderer::UploadFinishes`, binding
  6) whose index rides above the pattern id in `procMaterial.x` (`pattern +
  8 * row`), and is drawn with a pipeline of its own: the same shader with
  `FINISHED` set. Every other body's has none of the code in it. Ghosts and
  glass have no finish.
- **Still:** the row is the tail of `RTMaterial` (128 bytes).
- **Section caps** have no finish: a cut face is neither brushed nor coated.
  Neither glTF nor STEP export carries one.

**Two material rows have one**, because the stock comes that way; the numbers
are tuned against a render, not measured. `stainless_steel` is brushed 0.5
along its length, as sheet and tube are sold. `carbon_fibre` is a laminate of
roughness 0.45 under a full coat of 0.05, the clear resin it cures under. No
other row has one: a grade is what a shop orders, a finish is what is done to
the part. `anisotropy: 0` on the appearance takes the brushing off a turned
or polished stainless part.

## Glass

`MaterialProperties::transmission` (0..1, 0 = opaque) and `ior`. `glass` is
1.0 and 1.52, `polycarbonate` 1.0 and 1.586 (clear sheet); every other
material is 0. It is a material property, not an
appearance field.

### In the viewport

A transmissive body is drawn in the ghost pass (alpha-blended, depth writes
off, not a shadow caster, not in the SSAO prepass) at
`CADMaterials::ViewportAlpha` (a clear body keeps a tenth of its colour). It
is shaded **as glass**, not as a plain ghost: `MeshRenderer::SetInstanceGlass`
marks it with a negative alpha — the push constant has no room for a flag —
and `mesh.frag`'s glass branch composites the tinted body faintly, the
environment reflected with a Fresnel weight rising to a mirror at grazing
angles, and the lights' highlights at full strength. A plain ghost multiplies
everything by its alpha and reads as a grey veil.

It is see-through, not refractive. It samples the AO of the surface behind
it, and overlapping panes blend unsorted.

A section cap of a transmissive body is drawn as glass too.

### In the still

- **A path loop in `raygen.rgen`**, up to 8 segments. The payload carries
  `flags`, `throughput`, `nextOrigin`, `nextDir`; closest-hit hands the
  continuation back instead of tracing it, so a ray crossing many panes does
  not deepen recursion. The outline G-buffer is written from the first hit
  only.
- **A dielectric branch in `closesthit.rchit`**: entering or leaving is
  decided from the unflipped normal; reflect or refract is chosen at random
  in proportion to Schlick's Fresnel (total internal reflection when
  refraction fails); entering tints the path by the glass colour; the view
  vector comes from the ray, not the camera.
- **Shadow and AO rays pass through glass, tinted.** They use the camera
  rays' payload type so the hit group's any-hit (`section.rahit`) can
  multiply a shadow ray's transmittance and ignore the glass hit;
  `traceVisibility` returns a colour, not a bool. Shadow rays drop
  `OpaqueEXT` when the scene has glass or a section, and BLAS geometry is
  `NO_DUPLICATE_ANY_HIT` so a pane is never counted twice. Without this, a
  crystal would black out the dial under it through both the key-light shadow
  and the AO.
- **`miss.rmiss`** returns the lighting environment to a path that has
  reflected, and the backdrop otherwise.

## Tests

- `tests/render_finish_smoke.py` — a black ball's highlights turn a quarter
  turn with its brushing, and a clear coat shines on a rough black block, in a
  screenshot and in a still; refusals, undo, save and open.
- `tools/ctest -L materials` (`tests/test_materials.cpp`) — the pattern partition,
  `PatternAxis` (a long board picks its length, a sheet its thickness, a
  cube is deterministic), `BrushAxis` and the finish's shader row, which rows
  have a finish, slug refusal, that glass and clear
  polycarbonate, and nothing else, transmit with an IOR over 1, and that each building material has its
  density in its handbook range, a matte look, a modulus where one is
  sourced and the `NotCut` class.
- `tests/appearance_smoke.py` — override, clear, zero features executed.
- `tools/ctest -L appearance` (`tests/test_face_appearance.cpp`) — a face
  override resolves by name, survives an upstream edit, rebuilds nothing; a
  cut's floor painted on the box and reported when the cut is suppressed;
  the round trip; the face look's inheritance and the runs that tile a
  tessellation. `tests/test_step_export.cpp` checks the files: the colour on
  the STEP face, the face's own glTF primitive.
- `tests/face_appearance_smoke.py` — the RPC: paint, edit, a cut face, the
  stale-name warning in the response that lost it, clearing a stale name,
  undo, refusals, persistence.
- `tests/render_glass_smoke.py` — a red block behind a pane: it shows through
  `glass` and not through `steel` (skips without ray tracing).
- `tests/render_pixel_smoke.py` — its scene assigns no materials, so a
  pattern change must leave it byte-identical; if it moves, a shared helper
  in `grain.glsl` changed for everyone.
