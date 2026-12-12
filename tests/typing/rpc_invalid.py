# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

from lobole.sdk import App


def mistakes(app: App) -> None:
    app.add_mate(a={}, b={}, rotation_deg="90")  # type-error
    app.add_mate(a={}, b={}, replace_fastener_mates="yes")  # type-error
    app.add_mate(a={}, b={}, derive="exact")  # type-error
    app.remove_mate(id="3")  # type-error
    app.get_state(prat="Bracket")  # type-error
    app.measure(a={}, kind="far")  # type-error
    app.set_variable(name="w", expression=True, scope="global")  # type-error
    app.add_feature(feature={}, expect_revision={"version": 1})  # type-error
    app.list_parts(part=1)  # type-error
    app.list_parts()["parts"][0]["nmae"]  # type-error
    count: int = app.mass_properties()["total"]["volume_mm3"]  # type-error
    app.route_report()["routes"][0]["segments"][0]["lenght_mm"]  # type-error
    app.get_state()["features"][0]["distanse"]  # type-error
    app.list_requirements()["requirements"][0]["detail"]["sampels"]  # type-error
