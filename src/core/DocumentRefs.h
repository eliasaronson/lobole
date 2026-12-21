// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Every place a part or an assembly names ANOTHER document of its project by
// id: the one walk over them. An import from another project follows it to
// what an assembly needs, and renumbers through it
// (docs/assemblies/README.md#importing-an-assembly); an import's undo asks it
// what still uses the documents it would take away.
//
// A new field that holds a document's id is visited here, or an import
// carries a number that names some other document of the project it lands in.
// tests/test_import_assembly.cpp scans the headers for one that is not.

#include <cstdint>
#include <functional>
#include <string>

class AssemblyDocument;
class Document;

namespace docrefs {

// `id` is the stored field, never 0 (an unset one is not visited); `what` is
// the thing holding it, as a refusal names it: "occurrence 'Wheel FL'".
using Visitor = std::function<void(const std::string& what, uint64_t& id)>;

void Visit(Document& doc, const Visitor& visit);
void Visit(AssemblyDocument& doc, const Visitor& visit);

} // namespace docrefs
