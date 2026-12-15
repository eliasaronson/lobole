// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/Icons.h"

#include "IconsDesigner.h"
#include "IconsFontAwesome6.h"

#include <array>

namespace ui {

namespace {

// Grouped by the toolbar the command sits on. Two commands on ONE toolbar
// must not share a glyph — ui/toolbar_icons_distinct fails if they do. The
// same command on several toolbars (fit, measure, section) is one entry.
constexpr std::array kIcons = std::to_array<CommandIconEntry>({
    // View verbs, on several bars.
    {"view.fit", ICON_FA_UP_RIGHT_AND_DOWN_LEFT_FROM_CENTER},
    {"view.toggle_planes", ICON_FA_EYE},
    {"view.toggle_reference_geometry", ICON_FA_EYE},
    {"view.section", ICON_DS_SECTION},
    {"view.measure", ICON_FA_RULER},
    {"view.render", ICON_FA_CAMERA},
    {"file.import", ICON_FA_FILE_IMPORT},

    // Part.
    {"part.new_sketch", ICON_FA_PENCIL},
    {"part.box", ICON_FA_CUBE},
    {"part.sphere", ICON_DS_SPHERE},
    {"part.cylinder", ICON_DS_CYLINDER},
    {"part.derive", ICON_FA_LINK},
    {"part.template", ICON_FA_STAMP},
    {"part.extrude", ICON_DS_EXTRUDE},
    {"part.revolve", ICON_DS_REVOLVE},
    {"part.curve3d", ICON_DS_HELIX},
    {"part.sweep", ICON_DS_SWEEP},
    {"part.loft", ICON_DS_LOFT},
    {"part.pipe", ICON_DS_PIPE},
    {"part.datum_plane", ICON_DS_DATUM_PLANE},
    {"part.datum_axis", ICON_DS_DATUM_AXIS},
    {"part.frame", ICON_FA_LOCATION_CROSSHAIRS},
    {"part.boolean", ICON_DS_BOOLEAN},
    {"part.cradle", ICON_FA_HAND_HOLDING},
    {"part.convex_hull", ICON_FA_DIAMOND},
    {"part.swept_volume", ICON_FA_FAN},
    {"part.align", ICON_FA_ARROWS_TO_DOT},
    {"part.fit", ICON_FA_MAGNIFYING_GLASS_LOCATION},
    {"part.compare_scan", ICON_FA_CODE_COMPARE},
    {"part.mirror", ICON_DS_MIRROR},
    {"part.pattern", ICON_FA_GRIP},
    {"part.fillet", ICON_DS_FILLET},
    {"part.chamfer", ICON_DS_CHAMFER},
    {"part.rib", ICON_DS_RIB},
    {"part.hole", ICON_FA_BULLSEYE},
    {"part.hole_pattern", ICON_FA_BRAILLE},
    {"part.thread", ICON_DS_THREAD},
    {"part.delete_face", ICON_FA_ERASER},
    {"part.offset_face", ICON_FA_EXPAND},
    {"part.move_face", ICON_FA_UP_DOWN_LEFT_RIGHT},
    {"part.replace_face", ICON_FA_RIGHT_LEFT},
    {"part.worm", ICON_FA_BARS_STAGGERED},
    {"part.worm_wheel", ICON_FA_DHARMACHAKRA},
    {"part.cam_profile", ICON_FA_EGG},
    {"part.snap_hook", ICON_FA_PAPERCLIP},
    {"part.shell", ICON_DS_SHELL},
    {"part.draft", ICON_DS_DRAFT},
    {"part.split", ICON_DS_SPLIT},
    {"part.refine", ICON_FA_BROOM},
    {"part.sheet_base_flange", ICON_DS_BASE_FLANGE},
    {"part.sheet_edge_flange", ICON_DS_EDGE_FLANGE},
    {"part.sheet_hem", ICON_DS_HEM},
    {"part.sheet_jog", ICON_DS_JOG},
    {"part.sheet_fold", ICON_DS_FOLD},
    {"part.sheet_corner_relief", ICON_DS_CORNER_RELIEF},
    {"part.sheet_normal_cut", ICON_DS_NORMAL_CUT},
    {"part.sheet_flat_pattern", ICON_DS_FLAT_PATTERN},
    {"part.sheet_unfold", ICON_DS_UNFOLD},
    {"part.sheet_refold", ICON_DS_REFOLD},
    {"part.simulation", ICON_FA_GAUGE_HIGH},

    // Sketch.
    {"sketch.line", ICON_FA_SLASH},
    {"sketch.line_midpoint", ICON_DS_LINE_MIDPOINT},
    {"sketch.circle", ICON_DS_CIRCLE},
    {"sketch.ellipse", ICON_DS_ELLIPSE_TOOL},
    {"sketch.rectangle", ICON_DS_RECTANGLE},
    {"sketch.rectangle_center", ICON_DS_CENTRE_RECTANGLE},
    {"sketch.arc_3point", ICON_DS_ARC_3POINT},
    {"sketch.arc_center", ICON_DS_ARC_CENTRE},
    {"sketch.ellipse_arc", ICON_DS_ELLIPSE_ARC},
    {"sketch.spline", ICON_FA_BEZIER_CURVE},
    {"sketch.point", ICON_FA_CIRCLE_DOT},
    {"sketch.text", ICON_FA_FONT},
    {"sketch.trim", ICON_FA_SCISSORS},
    {"sketch.split", ICON_DS_SPLIT},
    {"sketch.scan_relations", ICON_FA_LIST_CHECK},
    {"sketch.dimension", ICON_FA_RULER_COMBINED},
    {"sketch.mirror", ICON_DS_MIRROR},
    {"sketch.fillet", ICON_DS_FILLET},
    {"sketch.pattern", ICON_FA_GRIP},
    {"sketch.offset", ICON_DS_OFFSET},
    {"sketch.project", ICON_DS_PROJECT},
    {"sketch.constraint_horizontal", ICON_DS_HORIZONTAL},
    {"sketch.constraint_vertical", ICON_DS_VERTICAL},
    {"sketch.constraint_coincident", ICON_DS_COINCIDENT},
    {"sketch.constraint_parallel", ICON_DS_PARALLEL},
    {"sketch.constraint_perpendicular", ICON_DS_PERPENDICULAR},
    {"sketch.toggle_construction", ICON_DS_CONSTRUCTION},
    {"sketch.toggle_autoconstrain", ICON_FA_MAGNET},
    {"sketch.toggle_glyphs", ICON_FA_EYE},
    // Slicing the part at the sketch plane IS a section, at that plane.
    {"sketch.toggle_slice", ICON_DS_SECTION},
    {"sketch.image", ICON_FA_IMAGE},
    {"sketch.extrude", ICON_DS_EXTRUDE},
    {"sketch.revolve", ICON_DS_REVOLVE},
    {"sketch.hole", ICON_FA_BULLSEYE},

    // Assembly.
    {"assembly.insert", ICON_FA_CIRCLE_PLUS},
    {"assembly.mate_fastened", ICON_DS_MATE_FASTENED},
    {"assembly.mate_revolute", ICON_DS_MATE_REVOLUTE},
    {"assembly.mate_slider", ICON_DS_MATE_SLIDER},
    {"assembly.mate_cylindrical", ICON_DS_MATE_CYLINDRICAL},
    {"assembly.mate_planar", ICON_DS_MATE_PLANAR},
    {"assembly.mate_ball", ICON_DS_MATE_BALL},
    {"assembly.fastener", ICON_FA_SCREWDRIVER},
    {"assembly.bearing", ICON_FA_LIFE_RING},
    {"assembly.joint", ICON_FA_FIRE_FLAME_SIMPLE},
    {"assembly.mate_pattern", ICON_FA_GRIP_VERTICAL},
    {"assembly.route", ICON_FA_ROUTE},
    {"assembly.opening", ICON_FA_DOOR_OPEN},
    {"assembly.cut", ICON_FA_BORE_HOLE},
    {"assembly.push_cut", ICON_FA_RIGHT_TO_BRACKET},
    {"assembly.attach", ICON_FA_OBJECT_GROUP},
    {"assembly.explode", ICON_FA_EXPLOSION},
    {"assembly.motion", ICON_FA_CIRCLE_PLAY},
    {"assembly.simulation", ICON_FA_GAUGE_HIGH},
    {"assembly.bom", ICON_FA_TABLE_LIST},

    // Simulation workspace (docs/ui/panels.md#the-simulation-toolbar): a
    // study's glyph is the command that adds one, a support's or a load's
    // the command that places it, on the bar and on the tree's rows alike.
    {"sim.add_static", ICON_FA_BRIDGE},
    {"sim.add_modal", ICON_FA_WAVE_SQUARE},
    {"sim.add_buckling", ICON_FA_COMPRESS},
    {"sim.add_thermal", ICON_FA_TEMPERATURE_HIGH},
    {"sim.add_topology", ICON_FA_DRAW_POLYGON},
    {"sim.suppress", ICON_FA_EYE_SLASH},
    {"sim.symmetry", ICON_FA_ARROWS_LEFT_RIGHT_TO_LINE},
    {"sim.refine", ICON_FA_TABLE_CELLS_LARGE},
    {"sim.shell", ICON_FA_NOTE_STICKY},
    {"sim.mesh", ICON_FA_VECTOR_SQUARE},
    {"sim.fixed", ICON_FA_LOCK},
    {"sim.pin", ICON_FA_THUMBTACK},
    {"sim.contact", ICON_FA_ARROWS_DOWN_TO_LINE},
    {"sim.roller", ICON_FA_CIRCLE_HALF_STROKE},
    {"sim.held", ICON_FA_ANCHOR},
    {"sim.cylindrical", ICON_FA_RING},
    {"sim.temperature", ICON_FA_TEMPERATURE_HALF},
    {"sim.convection", ICON_FA_WIND},
    {"sim.force", ICON_FA_BOLT},
    {"sim.pressure", ICON_FA_DOWN_LONG},
    {"sim.torque", ICON_FA_ROTATE},
    {"sim.remote", ICON_FA_LOCATION_ARROW},
    {"sim.bearing", ICON_FA_CIRCLE_NOTCH},
    {"sim.heat_flux", ICON_FA_ARROW_RIGHT_TO_BRACKET},
    {"sim.heat_source", ICON_FA_FIRE},
    {"sim.add_case", ICON_FA_LAYER_GROUP},
    {"sim.keep", ICON_FA_SHIELD_HALVED},
    {"sim.check", ICON_FA_STETHOSCOPE},
    {"sim.run", ICON_FA_PLAY},
    {"sim.result", ICON_FA_PALETTE},
    {"sim.probe", ICON_FA_EYE_DROPPER},
    {"sim.export_vtu", ICON_FA_FILE_ARROW_DOWN},
    {"sim.toggle_labels", ICON_FA_TAGS},
    {"sim.clear_storage", ICON_FA_BROOM_BALL},

    // Drawing.
    {"drawing.add_view", ICON_FA_CIRCLE_PLUS},
    {"drawing.update", ICON_FA_ARROWS_ROTATE},
    {"drawing.dim_distance", ICON_DS_DIM_ALIGNED},
    {"drawing.dim_distance_x", ICON_DS_DIM_X},
    {"drawing.dim_distance_y", ICON_DS_DIM_Y},
    {"drawing.dim_radius", ICON_DS_DIM_RADIUS},
    {"drawing.dim_diameter", ICON_DS_DIM_DIAMETER},
    {"drawing.dim_angle", ICON_DS_DIM_ANGLE},
    {"drawing.dim_hole_callout", ICON_FA_BULLSEYE},
    {"drawing.dim_pattern_callout", ICON_FA_GRIP},
    {"drawing.dim_part_note", ICON_FA_TAG},
    {"drawing.fcf", ICON_FA_TABLE_CELLS},
    {"drawing.datum", ICON_FA_FLAG},
    {"drawing.detail", ICON_FA_MAGNIFYING_GLASS_PLUS},
    {"drawing.balloons", ICON_FA_CIRCLE_NODES},
    {"drawing.export", ICON_FA_FILE_EXPORT},

    // CAM job.
    {"job.top_face", ICON_FA_CROSSHAIRS},
    {"job.lay_face_up", ICON_FA_HAND},
    {"job.index_face", ICON_FA_ROTATE_RIGHT},
    {"job.look_down_spindle", ICON_FA_VIDEO},
    {"job.pocket", ICON_DS_CAM_POCKET},
    {"job.profile", ICON_DS_CAM_PROFILE},
    {"job.drill", ICON_FA_BULLSEYE},
    // Breaking an edge IS a fillet, cut rather than modelled.
    {"job.edge", ICON_DS_FILLET},
    // A pen's nib: the V-bit draws the sketch's lines into the part.
    {"job.engrave", ICON_FA_PEN_NIB},
    {"job.whole", ICON_FA_BORDER_ALL},
    {"job.face", ICON_DS_CAM_FACE},
    {"job.surface_rough", ICON_DS_CAM_SURFACE_ROUGH},
    {"job.surface", ICON_DS_CAM_SURFACE},
    {"job.walls", ICON_DS_CAM_WALLS},
    {"job.rotary_rough", ICON_DS_CAM_ROTARY_ROUGH},
    {"job.rotary_finish", ICON_DS_CAM_ROTARY_FINISH},
    {"job.rest", ICON_FA_WAND_MAGIC_SPARKLES},
    {"job.generate", ICON_FA_GEARS},
    {"job.simulate", ICON_FA_PLAY},
});

} // namespace

const char* const kUnknownIcon = ICON_FA_SHAPES;

std::span<const CommandIconEntry> CommandIcons() { return kIcons; }

const char* CommandIcon(std::string_view command) {
  for (const CommandIconEntry& e : kIcons)
    if (command == e.command)
      return e.icon;
  return kUnknownIcon;
}

} // namespace ui
