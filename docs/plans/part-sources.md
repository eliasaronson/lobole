# Part sources: every part bought or made

## The problem

The BOM says what a part is (designation, material, mass) but not where it
comes from. A standard bolt is implicitly bought; an imported vendor STEP, a
motor envelope and a machined upright all look the same. Nothing says how a
made part is made, or whether its manufacturing output (cut list, flat
pattern, CAM job, print profile, drawing) exists. So a design can carry parts
nobody can buy or make, and nothing flags them.

## The shape of the fix

1. **A source on every part document** (and on an imported body):
   - `bought`: vendor, part number, optional URL and catalogue mass;
     standard-library parts are bought with their designation, filled in.
   - `made`: a process from a fixed list (`tube` (cut and welded/bent),
     `sheet` (laser/bend), `machined`, `turned`, `printed`, `layup`, `cast`,
     `weldment`) and the output that makes it: a CAM job, a flat pattern, a
     tube cut list row, a print profile, a drawing.
   - Unset is `unsourced` -- never defaulted (CLAUDE.md "refuse, don't
     substitute"). An envelope stand-in is `unsourced` until it is replaced or
     declared bought.
2. **The process checks what it can**: `sheet` has a flat pattern that
   unfolds; `tube` is in the frame's cut list; `machined` has a CAM job or a
   drawing; `printed` has a print profile; a `bought` part's mass is its
   catalogue mass (or a mass override) when one is given. A check the app
   cannot make is listed as not checked, not passed.
3. **BOM columns**: source, vendor, part number, process, output; the CSV
   export carries them, and the BOM groups bought vs made.
4. **`check_sources {assembly}`** and a **`sourced` requirement**: every BOM
   row has a source and its process's output where one is needed; fails
   naming the rows.
5. **RPC/GUI**: `set_part_source`; a Source field in the part's properties.

Format change (`vNEXT`): the source on part documents and imported bodies,
and the requirement.

## Files

`src/core/Document*` (the part's source), the BOM (`src/core/Assembly*` BOM
code), `src/core/Requirements.cpp`, `src/core/io/Serialize*.cpp`,
`src/remote/Remote*.cpp` (+ MethodDoc rows), the properties panel,
`docs/assemblies/README.md` (BOM), the standard-parts docs.

## Verification

Unit tests: a standard bolt is bought with its designation; an unsourced part
fails `sourced`; a `sheet` part without a flat pattern fails, with one passes;
a `bought` part with a part number passes; the BOM CSV has the columns. A
smoke over RPC. The FS EV car's BOM run through `check_sources` lists every
unsourced row -- the input to the car's next round.
