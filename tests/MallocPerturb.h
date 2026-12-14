// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The byte glibc fills freed and fresh heap blocks with in this test
// process, 0 when nothing is filled (tests/MallocPerturb.cpp,
// docs/ui/testing.md#freed-memory-is-overwritten).
int MallocPerturbByte();

// Turns the filling off for its scope, for a measurement it would distort:
// filling a block writes every page of it, so the resident set counts what
// was allocated and never touched. The setting is the process's, so an
// allocation on another thread inside the scope goes unfilled too.
struct UnperturbedMalloc {
  UnperturbedMalloc();
  ~UnperturbedMalloc();
  UnperturbedMalloc(const UnperturbedMalloc&) = delete;
  UnperturbedMalloc& operator=(const UnperturbedMalloc&) = delete;
};
