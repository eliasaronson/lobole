# Kernel case corpus: a pinned STEP manifest

## The problem

`tools/step-bakeoff.py` (`docs/interchange/README.md#the-step-bake-off`) has no
pinned public STEP manifest naming which corpora to run, their SHA-256 digests,
and their reference volumes.

## The shape of the fix

- Add a pinned manifest for `tools/step-bakeoff.py`
  (`docs/interchange/README.md#the-step-bake-off`): which public STEP corpora,
  their SHA-256 digests, and reference volumes.
