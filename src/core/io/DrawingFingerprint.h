// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A drawing's content as saved -- its sheet, views, dimensions and notes --
// as one string, the drawing's half of its input key
// (remote::DrawingKey). A header of its own, beside Serialization.cpp's
// writers that make it, so a reader of it does not include the whole
// serialization header.

#include <string>

class DrawingDocument;

namespace DocumentIO {
[[nodiscard]] std::string DrawingFingerprint(const DrawingDocument& drawing);
} // namespace DocumentIO
