// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What every case of designer_tests starts from, however many cases ran
// before it in the process
// (docs/ui/testing.md#independence-any-partition-is-valid).
//
// The route run store (route::RunStore::Shared) keeps runs by everything
// their solve read, across documents: a case that builds the same route as
// an earlier one is handed that case's run and builds nothing. The answer
// is the same, but a case counting builds (route::BuildCount) read 0 where
// it reads 2 alone or under ctest, one process a case. So each case starts
// with the store empty, as ctest starts it.

#include "core/RouteAsked.h"

#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

namespace {

class CaseStartListener : public Catch::EventListenerBase {
public:
  using EventListenerBase::EventListenerBase;
  void testCaseStarting(const Catch::TestCaseInfo&) override {
    route::RunStore::Shared().Clear();
  }
};
CATCH_REGISTER_LISTENER(CaseStartListener)

} // namespace
