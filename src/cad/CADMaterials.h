// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace CADMaterials {

enum class MaterialType {
  // Metals
  STEEL,
  STAINLESS_STEEL,
  // AISI 4130 (UNS G41300) chromium-molybdenum steel, normalized: the tube
  // a space frame, a wishbone or a steering column is drawn from (AMS 6360
  // tubing is normalized 4130). Its own row because its yield is 1.7 times
  // the generic steel's 250 MPa, which is what a study's factor of safety
  // reads. Cuts and bends as steel.
  STEEL_4130_NORMALIZED,
  BRASS,
  BRONZE,
  COPPER,
  CHROME,
  GOLD,
  SILVER,
  TITANIUM,
  // Ti-6Al-4V (ASTM Grade 5, UNS R56400), annealed: the alloy a machined
  // titanium part is made of. Its own row because the generic `titanium` is
  // commercially pure titanium's density, and a grade is what a drawing
  // orders and what a study's yield is.
  TITANIUM_6AL4V,
  // KANTHAL 94S thermostatic bimetal, roll-bonded strip (two NiCr steels):
  // bought by its curvature constant, not modelled by its layers, whose
  // data the maker does not publish. A row for its mass, conductivity and
  // stiffness; a structural study of a body of it is refused, since it has
  // no Poisson's ratio (docs/simulation/README.md#material-data).
  BIMETAL_KANTHAL_94S,
  // Aluminium alloys by grade (EN 573 / AA designation and temper), and
  // only by grade: a grade is what a drawing orders, what a study's yield is
  // and what its conductivity is, and across alloys those run 95 to 500 MPa
  // and 120 to 237 W/(m K). There is no generic aluminium row; a document
  // naming one is refused, naming these. One appearance; CAM cuts them as
  // aluminium (FamilySlug).
  ALUMINUM_6061_T6,
  ALUMINUM_6082_T6,
  // The high-strength plate alloy an upright, a hub or a rocker is machined
  // from: about twice 6082's yield.
  ALUMINUM_7075_T6,
  // The sheet alloy: bends tighter than 6061-T6 and welds, at about two
  // thirds of its yield.
  ALUMINUM_5052_H32,

  // Non-metals
  PLASTIC_WHITE,
  PLASTIC_BLACK,
  // PETG as an FDM printer lays it down: the printed parts of a pan/tilt
  // head. Its own row because 1270 kg/m3 against generic plastic's 1040 reads
  // a printed part a fifth light, and a study wants its own modulus. The
  // process allowance a printed part is MODELLED with is not a material
  // property (docs/tolerances/README.md#printed-parts).
  PETG,
  // PLA as an FDM printer lays it down: what most printed parts are. Its own
  // row for the filament's density and modulus, as PETG has.
  PLA,
  // TPU 95A as an FDM printer lays it down: a printed gasket, a bumper, a
  // tyre. Its own row because it is an elastomer -- a modulus three hundred
  // times under PLA's, which is what a squeeze or a study reads.
  TPU,
  // 3K twill carbon plate: the material a frame, an arm or a drone's whole
  // structure is cut from, and 1550 kg/m3 against black plastic's 1040 —
  // modelling one as the other reads a third light, which is a third of an
  // airframe's structural mass. Rendered with SurfacePattern::Weave, which is
  // what tells it from PLASTIC_BLACK on sight — the two differ only in gloss
  // otherwise.
  CARBON_FIBRE,
  RUBBER,
  GLASS,
  // Synthetic corundum (Al2O3): watch jewels, bearings, windows. Its own row
  // because its density is half a steel's — a jewel modelled as steel with a
  // red appearance weighs twice what it does. Blued steel is NOT a row: the
  // blue is an oxide film a few hundred nanometres thick, so steel with a
  // blue appearance is the honest model of it.
  RUBY,
  CONCRETE,
  // Cured casting epoxy, the fill of an inlay (a chess board's dark
  // squares). Its own row for its density and stiffness; the colour is the
  // pigmented black an inlay is poured in -- a clear pour is this with a
  // glass appearance.
  EPOXY,
  // Polycarbonate sheet: a guard, a window, a battery box's cover. Its own
  // row because PETG's 1270 kg/m3 reads it a twentieth heavy and its
  // stiffness is another plastic's.
  POLYCARBONATE,
  // FR4 (EPGC 202) glass-epoxy laminate: a circuit board, an insulating
  // barrier. A woven laminate, so its stiffness is a sheet's, in-plane; the
  // row is an ISOTROPIC approximation and carries no Poisson's ratio (none
  // is published for it), so a structural study of it is refused.
  FR4,
  // Expanded polypropylene bead foam, 45 kg/m3: an impact attenuator, a
  // seat's padding, a packing insert. A foam is named by its density, and
  // a solid plastic's row weighed one twenty times over; it carries no
  // stiffness (a foam crushes, and a linear study of it is not one), so a
  // structural study of it is refused and the row is for mass.
  EPP_FOAM,

  // Building materials (v165): what a house is made of, so its mass and its
  // parts list mean something and a finish is not an override on concrete.
  BRICK,        // fired clay brick
  ROOF_TILE,    // concrete roof tile
  PLASTER,      // gypsum plaster
  ROOFING_FELT, // bitumen roofing felt
  RENDER,       // cement render
  SOIL,         // the ground a building stands on

  // Wood & engineered wood. Appearance is a procedural surface pattern shaded
  // from local object-space position (no textures / UVs); see SurfacePattern.
  WOOD_OAK,
  WOOD_PINE,
  WOOD_WALNUT,
  WOOD_MAPLE, // hard maple: the pale wood of a turned set or a board
  WOOD_BEECH,
  PLYWOOD_BIRCH,
  PLYWOOD_PINE,
  MDF,

  // Default
  DEFAULT
};

// A procedural surface figure, evaluated in object space by
// src/shaders/grain.glsl and shared verbatim by the raster (mesh.frag) and
// ray-traced (closesthit.rchit) paths. There are no textures and no UVs
// anywhere in the appearance system.
//
// Patterns are FUNCTIONS and materials are PARAMETERS to them — carbon,
// fibreglass and Kevlar are one Weave at three scales, not three patterns.
// That asymmetry is what keeps this scalable as the library grows: material
// count and pattern count grow at very different rates (6061/7075/2024 are
// three rows and one appearance). So never branch on a MaterialType in a
// shader.
//
// Values are mirrored as GRAIN_PATTERN_* in src/shaders/grain.glsl and reach
// the GPU in the x component of a single vec4 (see PatternAxis for w). The
// raster push-constant block is at the 128-byte Vulkan floor, so a new pattern
// must fit inside that vec4 rather than add another.
enum class SurfacePattern : int {
  Flat = 0,    // every metal, plastic, ceramic — and MDF, which really is flat
  Wood = 1,    // solid-wood rings + turbulence
  Plywood = 2, // face veneer, ply stripes on the cut edges
  Weave = 3,   // 2/2 twill, for woven composites
};

// Which object-local axis the pattern runs along, given the part's local
// extent. Solid wood runs along the LONGEST extent (a board's length); sheet
// patterns (plywood, weave) run across the THINNEST (the sheet normal).
//
// This lives here rather than in a renderer because it is a property of the
// pattern, not of a draw call: the raster and ray-traced paths each carried
// their own copy of the rule, and the copies disagreed — the ray tracer
// measured the extent AFTER the occurrence transform was baked into the
// vertices, so a rotated part's grain ran one way in the viewport and another
// in a still.
int PatternAxis(SurfacePattern pattern, const glm::vec3& localExtent);

// How a surface is brushed: in straight strokes along the brushing axis (a
// sheet, a tube off the belt), or round it (a turned shaft, a spun disc).
enum class BrushMode : int { Linear = 0, Circular = 1 };
// Throws on any other word, naming both.
BrushMode BrushModeFromString(const std::string& name);
const char* BrushModeName(BrushMode mode);

// How a surface was worked and coated, over its colour and roughness
// (docs/rendering/materials.md#finishes).
struct Finish {
  // How far the highlight is drawn out across the brushing, 0..1; 0 is a
  // surface that is not brushed, whatever the rest says.
  float anisotropy = 0.0f;
  BrushMode brush = BrushMode::Linear;
  // The brushing's axis in the body's own frame; unset takes BrushAxis.
  std::optional<glm::vec3> brushAxis;
  // A clear coat's weight and roughness, 0..1: lacquer, or the resin over a
  // laminate. The coat reflects as a smooth dielectric of its own, over
  // whatever roughness the surface under it has.
  float clearcoat = 0.0f;
  float clearcoatRoughness = 0.0f;
  bool Any() const { return anisotropy > 0.0f || clearcoat > 0.0f; }
};

// Which object-local axis a body of this extent is brushed along or round,
// when nobody said. Linear strokes run the way a sheet or a bar is brushed,
// along the LONGEST extent. Circular ones run round the axis the body was
// turned about: the extent farthest from the median of the three, a shaft's
// length and a disc's thickness, and Z for a cube.
int BrushAxis(BrushMode mode, const glm::vec3& localExtent);

// A finish as the shaders read it, for one body: `Finish` in
// src/shaders/finish.glsl. Zero is no finish.
struct FinishRow {
  glm::vec4 params{0.0f}; // anisotropy, circular (0/1), coat, coat roughness
  glm::vec4 axis{0.0f};   // xyz unit; w = the radius a circular brushing
                          // fades out in round the axis, a fiftieth of the
                          // body's reach from it
  glm::vec4 centre{0.0f}; // xyz = the body's local centre, on the axis
};
FinishRow RowOf(const Finish& finish, const glm::vec3& localMin,
                const glm::vec3& localMax);

struct MaterialProperties {
  glm::vec3 baseColor;
  float metallic;
  float roughness;
  float specular;
  float reflectance;
  std::string name;
  // kg/m^3; 0 = unknown, so mass_properties reports no mass rather than a
  // guessed one (DEFAULT deliberately stays 0).
  double density = 0.0;
  // Linear-elastic properties for FEM (same 0 = unknown convention as
  // density; DEFAULT stays 0 so a study on an unassigned body fails with
  // "material has no stiffness data" rather than guessing).
  double youngGPa = 0.0; // Young's modulus, GPa
  double poisson = 0.0;  // Poisson's ratio (dimensionless)
  double yieldMPa = 0.0; // yield strength, MPa (0 = no factor-of-safety)
  // Ultimate tensile strength, MPa; 0 = none cited. Reported, not read by
  // any study.
  double ultimateMPa = 0.0;
  // A printed material's tensile strength ACROSS its layers, MPa: what
  // pulls a layer off the one below (docs/simulation/README.md
  // #printed-layers). 0 = not a printed material, or unknown.
  double interlayerMPa = 0.0;
  // The elongation at yield, percent: the strain a member that is MEANT to
  // bend (a snap hook, a flexure) is sized against, since its deflection
  // and not its load is given. 0 = none given, and `yieldStrainBasis` is
  // then empty; it is not yield / E, because a polymer's curve bends over
  // well before it yields.
  double yieldStrainPct = 0.0;
  std::string yieldStrainBasis;
  // The hardening curve a plastic study reads (docs/simulation/README.md
  // #plasticity): the von Mises stress (MPa) against the equivalent plastic
  // strain, (yieldMPa, 0) first. Empty where no source for one is cited
  // beside the data: a plastic study on such a material is refused, never
  // run perfectly plastic.
  std::vector<std::pair<double, double>> hardening;

  // Thermal numbers (docs/simulation/README.md#thermal), each entered only
  // with its source cited beside it; 0 = unknown, and a thermal study or a
  // thermal load on the material is refused rather than guessed.
  // Conductivity at room temperature, W/(m K); the linear expansion
  // coefficient, 1/K.
  double conductivityWmK = 0.0;
  double expansionPerK = 0.0;
  // The conductivity is the bulk resin's, and a part printed from it
  // conducts less (air between its roads and layers).
  bool bulkConductivity = false;
  // The temperature (degrees C) past which the material no longer holds its
  // room-temperature stiffness and strength, and what that number is (for a
  // printed plastic, its heat deflection temperature at 0.45 MPa, ISO 75-2
  // method B). NaN = none given; `serviceBasis` is then empty.
  double serviceMaxC = std::numeric_limits<double>::quiet_NaN();
  std::string serviceBasis;

  // A thermostatic bimetal's maker's constants (0 = not a bimetal), each
  // cited beside it: the specific curvature k (1/K: a strip of thickness s
  // curves by k dT / s), its tolerance as a fraction (0.04 = +/- 4 %), the
  // specific deflection a (1/K: a strip of length L clamped at one end
  // moves its tip by a dT L^2 / s), and the range (degrees C) over which
  // both hold.
  double specificCurvaturePerK = 0.0;
  double specificCurvatureTolerance = 0.0;
  double specificDeflectionPerK = 0.0;
  double linearFromC = 0.0;
  double linearToC = 0.0;

  // Procedural surface figure. Both fields are pattern-relative, and are 0
  // exactly when pattern is Flat:
  //   Wood     scale = rings per local unit, contrast = late-wood darkening
  //   Plywood  scale = plies per local unit, contrast = glue-line darkening
  //   Weave    scale = tows per local unit,  contrast = tow-gap darkening
  // Contrast is 0..1. Scale is per-mm — tune it against a render.
  SurfacePattern pattern = SurfacePattern::Flat;
  float patternScale = 0.0f;
  float patternContrast = 0.0f;

  // Light passing THROUGH the body: 0 = opaque (every row but glass), 1 =
  // clear. The still refracts through it at `ior`; the viewport draws it
  // see-through at ViewportAlpha. docs/rendering/materials.md#glass.
  float transmission = 0.0f;
  float ior = 0.0f; // index of refraction; meaningful only with transmission

  // Its usual finish; none for nearly every row, since a grade is what a
  // shop orders and a finish is what is done to it (an appearance override).
  Finish finish;

  // What a drawing's parts list and title block write for it (v151): the
  // grade a shop orders ("6061-T6", "PETG"), or the material's name in
  // capitals for a generic row ("STEEL") -- which then says, truthfully,
  // that no grade was chosen.
  std::string grade;
};

// How opaque the viewport draws a body (1 = opaque). A transmissive one goes
// through the ghost pass — alpha-blended, no depth write, no shadow — which
// is see-through but not refractive; a fully clear body keeps a tenth of its
// colour, and its reflection and highlights (mesh.frag's glass branch) give it
// the rest of its presence.
float ViewportAlpha(const MaterialProperties& m);

// Why a structural study (static, modal, buckling, topology) cannot solve a
// body of this material: no modulus ("has no stiffness data"), or no
// Poisson's ratio. Empty when it can. The caller puts the body and the
// material in front of it.
std::string ElasticDataRefusal(const MaterialProperties& m);

class MaterialLibrary {
public:
  static const MaterialProperties& GetMaterial(MaterialType type);

  // Stable serialization token (e.g. "stainless_steel"), independent of the
  // human-facing display name in MaterialProperties::name.
  static std::string Slug(MaterialType type);
  // Reverse of Slug. The empty slug is legal and means DEFAULT — that is what
  // set_material material="" writes and what Slug(DEFAULT) returns — but any
  // other unrecognised token is REFUSED, naming what IS accepted. It used to
  // resolve to DEFAULT, which is an aluminium appearance carrying density 0,
  // so a document written by a newer build looked like machined aluminium
  // while honestly reporting no mass. Named *FromString so the silent-parser
  // scan in tests/test_conventions.cpp covers it.
  static MaterialType MaterialTypeFromString(const std::string& slug);
  // Non-throwing form, for consumers that resolve a slug lazily somewhere that
  // must not throw (renderer sync mid-frame, mass properties, mesh export).
  // False for an unrecognised non-empty slug; `out` is then untouched.
  [[nodiscard]] static bool TryMaterialTypeFromString(const std::string& slug,
                                                      MaterialType& out);
  // GetMaterial(MaterialTypeFromString(slug)) for the lazy consumers that
  // resolve a slug somewhere that MUST NOT throw — renderer sync mid-frame,
  // mass properties, mesh export, panel labels. Falls back to DEFAULT.
  //
  // This is not a hole in the refuse-don't-substitute rule: every ingress
  // (Feature::SetMaterial, and so set_material / add_feature / modify_feature
  // / document load) refuses an unknown slug, so nothing that reaches a draw
  // call can carry one. The fallback exists so that if one ever did, it costs
  // a wrong-looking body rather than a dead frame.
  static const MaterialProperties&
  GetMaterialOrDefault(const std::string& slug);
  // All assignable materials in display order (for UI enumeration).
  static const std::vector<MaterialType>& AllTypes();
  // All assignable slugs in display order (RPC/describe enumeration).
  static const std::vector<std::string>& AllSlugs();
  // AllSlugs() joined with ", ", for refusal messages (cf.
  // cam::OpTypeNameList()).
  static const std::string& SlugList();
  // The slugs of the materials with a hardening curve, joined with ", ":
  // what a plastic study's refusal names.
  static const std::string& HardeningSlugList();
  // The same for the materials with a thermal conductivity, and with an
  // expansion coefficient: what a thermal study's and a thermal load's
  // refusals name.
  static const std::string& ConductivitySlugList();
  static const std::string& ExpansionSlugList();
  // The generic material a grade row is one of ("aluminum_6061_t6" ->
  // "aluminum"), and any other slug itself: what a consumer that knows
  // materials only by family (CAM's cutting data) looks up. Not used where
  // the alloy decides the answer -- sheet metal's bend radii and a tube's
  // rules are for one alloy, and refuse a grade they do not carry.
  static std::string FamilySlug(const std::string& slug);
  // The grade a drawing writes for a slug (MaterialProperties::grade);
  // empty for the empty slug, the slug itself in capitals for one this
  // build does not know.
  static std::string GradeOf(const std::string& slug);

private:
  static std::unordered_map<MaterialType, MaterialProperties> materials;
  static void InitializeMaterials();
};

} // namespace CADMaterials
