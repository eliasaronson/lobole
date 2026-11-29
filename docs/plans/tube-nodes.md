# Tube nodes: a through member at every crowded node, and one build call

## The problem

At the FS EV frame's rear top corner six member ends meet and no tube runs
through. `chassis_frame.Frame.fit` calls each pair a mitre; a mitre is a
plane between TWO tubes, and with several planes at one end the part of the
cross-section none of them reaches stays: a fin 9.2 mm past the node
(`checks.overruns`). Nothing said so — the builder accepted the node, the
app's `check_frame` has no notion of a node's shape, and the overrun was
found by a bounding-box check the generator wrote for itself.

The model a frame is built on, and which the tools should hold the caller
to: at a node where three or more ends meet, ONE member runs through (or is
capped flush across it) and every other end is coped to it, and to what was
tacked before it. A mitre is for two ends only.

Building a frame is also one RPC per feature: ~230 `add_feature` calls, a
regeneration each, 67 s for the FS EV frame's members.

## The fix

1. **`chassis_frame.Frame`** finds its nodes (member ends within the sum of
   radii) before it builds anything. A node of three or more ends with no
   member running through it is REFUSED, naming the node, the members ending
   there and the fix. The caller says which member runs through:
   `Frame.add(..., through=(False, True))` caps that end — it is drawn past
   the node by the largest radius ending there, so its end face is flush with
   their outsides, and every other end at the node copes `against` it (and
   against the other ends tacked before it, by rank). `Frame.allow_mitre(pt)`
   is the explicit opt-in to a multi-way mitre. Docstring with an example.
2. **`check_frame`** (src/core/tube/Frame.cpp) reports two new kinds:
   `node_without_through_member` (three or more ends meet, none runs through:
   names the members and says "run one through and cope the others to it"),
   and `mitre_at_crowded_node` (a member mitred to two or more neighbours at
   one end, from the part's Cope features: the planes leave a sliver). The
   RPC handler passes each member's mitre neighbours in. Tests in
   tests/test_frame.cpp.
3. **The FS EV frame**: the rear upright runs through the rear top corner,
   capped flush; the rail, the brace, the rear top, the V and the bay
   diagonal cope onto it. Zero overruns; the frame stage's rules, torsion and
   mass compared before/after.
4. **One call**: `Frame.build` sends its paths, pipes and copes as ONE
   `batch` (`$ref` for the ids), so the part regenerates once. Measured
   before and after on the FS EV frame and generators/chassis; the chassis
   generator's cut list diffed before/after.
5. **Docs**: docs/tube/README.md gets the node/through-member model and the
   new `check_frame` kinds; the `check_frame` describe row names them.

## Verified by

tests/test_frame.cpp (the two new kinds, and a capped corner reported
clean), `tools/test-fast.sh`, `tools/ctest -L tube`, the frame stage's
receipt (overruns empty, check_frame, rules, torsion, mass), the chassis
generator's cut list diff, and a render of the corner.
