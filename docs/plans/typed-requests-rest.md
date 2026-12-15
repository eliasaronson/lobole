# Typed requests for the rest of the RPC surface

## The gap

Every answer is struct-backed, but only 163 of the 432 `MethodDoc` rows type
their request (docs/scripting/rpc.md#typed-contracts). The other 269 name
their keys only, so a wrong type is caught inside the handler — after a
`p.at("x").get<double>()` has thrown nlohmann's `type_error`, or worse, after
`p.value("x", 0)` has truncated a `1.5` it was handed. The SDK stubs have no
TypedDict for them, and `describe` publishes no `request_schema`.

Untyped rows by area (describe's areas, this tree before the work):

| area | typed | untyped |
|---|---|---|
| cam | 1 | 26 |
| studies | 3 | 35 |
| project | 22 | 27 |
| assembly | 19 | 19 |
| standard_parts | 0 | 18 |
| modeling | 9 | 18 |
| gui | 0 | 16 |
| drawings | 7 | 14 |
| sketch | 6 | 13 (2 free-form) |
| measure | 22 | 12 |
| requirements | 3 | 12 |
| print | 6 | 10 |
| motion | 16 | 8 |
| view | 4 | 8 |
| tubes | 0 | 7 |
| bom | 10 | 5 |
| catalog | 1 | 5 |
| sheet_metal | 0 | 5 |
| io | 2 | 4 |
| session | 13 | 4 (1 free-form) |
| configurations | 3 | 2 |
| routing | 16 | 1 |

The revision guard (`expect_revision`) covers the active part's writes only:
an assembly or a CAM job has no revision a caller can read or name.

## The fix

1. **Type each row in its own column**, with the grammar that is already
   there (`src/remote/RpcContract.{h,cpp}`, `tools/rpc_contract.py`). No new
   mechanism: a typed column is what the dispatcher validates before the
   handler, what `describe` publishes as `request_schema`, and what
   `tools/generate_rpc_contracts.py` writes the SDK's TypedDicts from. Each
   key gets the type its handler reads (`get<double>` is `number`, an id read
   as `get<uint64_t>` is `int`, a part named by id or name is `int|string`,
   a number that takes an expression is `number|string` beside its
   `_expr?:string`), an enum the branch compares against is a union of
   literals, and a vocabulary a parser owns is `@name`. `rpc_params_gate`
   already holds a typed row's `?` and literals to its handler.
2. **Extend the revision guard** to the active assembly and the CAM job a
   call acts on. A revision is `{session, part_id, instance, version}` for
   every guarded document kind: `part_id` is the tab's id (`list_parts`),
   `instance` a counter handed out when the document object is made (a
   reopen is a new one; `validation_revision`'s assembly `instance`, which
   was a pointer, becomes it too), and `version` the document's save stamp
   — the content counter dirty tracking already trusts — read back as it
   stood when a refused call's rollback restores it, as a part's is. The
   dispatcher adds `revision` to a guarded answer, so it moves to the
   `Envelope`; `list_occurrences` and `list_cam_setups`/`list_job_parts`
   report the revision a first guarded write names. A CAM call naming `job`
   is checked against that job, not the tab in front.
3. **A gate**: `tests/rpc_typed_requests_gate.py` fails a row whose column
   is untyped unless it is on the gate's exception list, each entry with its
   reason, and fails an entry that is typed now or no longer exists.

## Order

One commit per area, each with its regenerated `python/lobole/rpc.py`
(and `api/rpc-surface.json` where keys change): CAM first (with the job and
assembly revision guard), then studies, project, assembly and standard
parts, modeling and sketch, measure, requirements, print, motion, view and
gui, the small areas, and drawings last, after the multi-sheet + DXF work
lands on main. The batch refusal list is not touched.

## Verified by

- `rpc_params_gate` (each `?` and literal against its handler),
  `rpc_units_gate` (unit suffixes), `rpc_contracts_generated`,
  `api_surface_gate`.
- `rpc_contracts_smoke`: every typed row refuses a missing key, a wrong type,
  an enum miss and a range miss before the handler and changes nothing; the
  assembly and job revision guard refuses a stale revision and changes
  nothing, and chains.
- `tests/rpc_typed_requests_gate.py` with a planted untyped row.
- `mcp_smoke` and `mcp_formats_gate`: describe's index under 15000, each area
  under 14000, the MCP tool list under 24400 (`request_schema` is only in
  `describe(method)`, so neither should move).
- The headless, GUI and pygui suites: a request the suites make that a new
  type refuses is either a wrong type or a caller to fix.
