// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>

#include <vector>

namespace sketch {

// The outline of a curved face seen along `view`: the curves on it where the
// surface turns from facing the viewer to facing away. They are no edges of
// the body -- the side of a cylinder has none down its length -- yet they are
// what the face looks like from there, and what a sketch beside a round part
// is drawn against.
//
// Answered for the surfaces whose outline is a curve of the surface itself:
//  - a cylinder or a cone, from any direction: its two straight sides;
//  - a sphere, from any direction: a great circle;
//  - a torus or any surface of revolution seen square to its axis: the
//    profile it was turned from, on both sides;
//  - a torus seen along its axis: its inner and outer circles.
// Each is cut to the face (a half cylinder gives the one side it has), and a
// curve that runs along the face's own boundary is left out: that edge is
// already there. Empty for a plane, and for a view the list does not name
// (a torus seen at an angle, a free-form surface), whose outline is no curve
// of the surface.
std::vector<TopoDS_Edge> FaceSilhouette(const TopoDS_Face& face,
                                        const gp_Dir& view);

} // namespace sketch
