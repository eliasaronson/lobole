# A Formula Student EV: what is left to build

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md): how to run it, what each
module does, the measured car and the rules report). This plan is the part
not built yet.

## The problem

The bought parts are datasheet envelopes where a vendor's STEP exists: the
motor, the caliper, the damper and the rod ends are weighed, clash-checked
and rendered as the envelope the generator drew from a datasheet.

## The shape of the fix

- **Bought parts** (`fs_parts.py`): a vendor STEP where one can be fetched
  (motor, caliper, damper, rod ends), imported in place of the envelope and
  checked against the envelope it replaces (its bounding box inside the
  envelope, its mounting faces where the envelope's are).
- **The car** (`fs_car.py`) places the imported parts in place of the
  envelopes; its receipt's clash table must have no row left to resolve.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the corner and car
receipts name each imported STEP and its fit against the envelope it
replaced; `clash.to_resolve` stays at 0.
