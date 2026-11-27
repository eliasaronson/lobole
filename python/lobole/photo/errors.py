# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The refusal every photo tool raises: a message that names what was wrong
and what is accepted, for a person or an agent to act on."""


class PhotoError(ValueError):
    pass
