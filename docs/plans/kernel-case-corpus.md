# Kernel case corpus: what is left

Stages D (metamorphic checks), E (`check_geometry` tolerance watch and `deep`
check, `query_geometry` conditions, and `fuzz.py one --minimise` `conditions`),
and F (`tools/bench_workloads.py` scaling rows) have landed. Only Stage C
remains.

## The problem

`tools/step-bakeoff.py` (`docs/interchange/README.md#the-step-bake-off`) has no
pinned public STEP manifest naming which corpora to run, their SHA-256 digests,
and their reference volumes.

## Stage C (remaining)

- Add a pinned manifest for `tools/step-bakeoff.py`
  (`docs/interchange/README.md#the-step-bake-off`): which public STEP corpora,
  their SHA-256 digests, and reference volumes.
