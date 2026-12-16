// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Where lines cross one B-Rep face: IntCurvesFace_ShapeIntersector's answer,
// without the classifier it builds for a line that misses
// (docs/inspect/README.md#settling-a-graze).

#include <cstdint>
#include <memory>
#include <vector>

class TopoDS_Shape;
class gp_Lin;

class FaceLine {
public:
  // `face` is read, and its curves and surface adapted, by one thread at a
  // time: hand it a copy of its own.
  explicit FaceLine(const TopoDS_Shape& face);
  ~FaceLine();
  FaceLine(const FaceLine&) = delete;
  FaceLine& operator=(const FaceLine&) = delete;

  // The parameters on `line`, from 0 to `to`, at which it crosses the face
  // (a tangent touch is none), in no order.
  void Crossings(const gp_Lin& line, double to, std::vector<double>& out);

  // How many lines OpenCASCADE's intersector was asked in this process:
  // what a test counts. `Own(false)`: it is asked every one.
  static uint64_t Asked();
  static void Own(bool on);

private:
  struct State;
  std::unique_ptr<State> m_state;
};
