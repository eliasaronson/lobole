#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Joints and the attachment check over the wire
(docs/assemblies/README.md#joints-and-attachment).

A tab on a tube, placed where it belongs and held by nothing:

- check_attachment lists it floating, touching the tube, and the `attached`
  requirement fails naming it;
- add_mate {joint} refuses an unknown kind (naming the six), a side that
  names no face, two faces a millimetre apart (naming the gap), and a
  number its pose is read for;
- a weld mate whose faces touch holds it: the check passes, the
  requirement passes, list_mates reads the joint, `bom` lists the weldment;
  fixed and lifted a millimetre, the weld is held apart -- said by the move
  and by solve_assembly, not an error -- and the check refuses it with its
  gap; set_mate changes its weld;
- remove_mate, and it floats again; a second fixed part held by nothing
  makes the default ground refuse, and `ground` names it;
- add_mate {joint} with no faces joins the two where they touch: found,
  refused with the gap when they are apart, refused naming the candidates
  when a bar lies across two rails alike, and `all` joins each; the sets'
  `join` job cancelled joins nothing, and one overtaken -- an occurrence
  removed, or a part tab brought to the front, while it ran -- is refused
  saying the assembly changed, joining nothing;
- check_attachment runs as an `attachment` job (held here by
  LOBOLE_TEST_ATTACHMENT_MS, so the smoke sees it): background_jobs lists
  it while the call waits, and a cancel refuses the call, saying so.

Usage: attachment_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from lobole.client import Client  # noqa: E402
from lobole.sdk import connect  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(app_, method, needle, **params):
    try:
        app_.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- any refusal, read for its words
        expect(needle in str(e), f"{method}: refused, but {e}")
        return str(e)
    raise AssertionError(f"{method} {params} was accepted")


def requirement_state(a, name):
    a.call("check_requirements")
    rows = {r["name"]: r for r in a.call("list_requirements")["requirements"]}
    return rows[name]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_attachment_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    # Holds each attachment job before it runs (tests only), so the smoke
    # sees one waiting off the frame.
    env["LOBOLE_TEST_ATTACHMENT_MS"] = "600"
    app = launch_app(binary, env=env)
    try:
        a = connect(app.port)
        a.new()
        tube = a.part("Tube")
        tube.box("Top", width=100, depth=20, height=20, at=(0, 0),
                 centered=False, name="Tube")
        top = tube.body().face(normal=(0, 0, 1)).ref
        tab = a.part("Tab")
        tab.box("Top", width=20, depth=20, height=5, at=(0, 0),
                centered=False, name="Tab")
        under = tab.body().face(normal=(0, 0, -1)).ref
        rig = a.assembly("Frame")
        t = rig.place(tube, fixed=True)
        b = rig.place(tab, at=(40, 0, 20))
        doc = next(p["id"] for p in a.call("list_parts")["parts"]
                   if p["name"] == "Frame")
        a.call("add_requirement", name="held",
               measure={"kind": "attached", "document": doc},
               bound={"kind": "pass"})

        # ---- Placed, touching, held by nothing ---------------------------
        r = a.call("check_attachment")
        expect(not r["ok"], f"the tab floats: {r}")
        part = r["floating"][0]["parts"][0]
        expect(part["path"] == "Tab", part)
        expect(part["touching"] == ["Tube"], part)
        expect("no joint, fastener or seat holds it" in part["line"], part)
        expect(r["ground"] == ["Tube"], r)
        row = requirement_state(a, "held")
        expect(row["state"] == "fail", row)
        expect(any("'Tab'" in f for f in row.get("findings", [])) or
               "'Tab'" in str(row), row)

        # ---- add_mate {joint}'s refusals ----------------------------------
        side_a = {"occurrence": t.id, "face": top}
        side_b = {"occurrence": b.id, "face": under}

        def weld(**kw):
            return dict(joint={"kind": kw.pop("kind", "weld")}, **kw)

        refused(a, "add_mate", "weld, braze, bond, press, clamp, clip",
                **weld(kind="glue", a=side_a, b=side_b))
        refused(a, "add_mate", "`face` is {feature_id, element}",
                **weld(a=side_a, b={"occurrence": b.id, "face": 7}))
        refused(a, "add_mate", "names nothing",
                **weld(a=side_a, b={"occurrence": 999, "face": under}))
        refused(a, "add_mate", "not taken with a joint",
                **weld(a=side_a, b=side_b, offset=2.0))
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 21]})
        why = refused(a, "add_mate", "1.000 mm apart",
                      **weld(a=side_a, b=side_b))
        expect("touch" in why, why)
        # Where they touch, asked of parts a millimetre apart: the gap.
        refused(a, "add_mate", "1.000 mm apart",
                **weld(a={"occurrence": t.id}, b={"occurrence": b.id}))
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 20]})
        expect(len(a.call("list_mates")["mates"]) == 0, "nothing added")

        # ---- The weld holds it -------------------------------------------
        j = a.call("add_mate", name="Tab weld", **weld(a=side_a, b=side_b))
        expect(j["gap_mm"] < 1e-6 and j["kind"] == "weld", j)
        expect(j["joint"] == {"kind": "weld"} and j["type"] == "fastened", j)
        r = a.call("check_attachment")
        expect(r["ok"] and r["credited"] == {"weld": 1}, r)
        row = requirement_state(a, "held")
        expect(row["state"] == "pass", f"now held: {row}")
        mates = a.call("list_mates")["mates"]
        expect(len(mates) == 1 and mates[0]["name"] == "Tab weld" and
               mates[0]["joint"]["kind"] == "weld" and
               mates[0]["status"] == "holding", mates)
        bom = a.call("bom")
        expect(bom.get("weldments") == [{"parts": ["Tube", "Tab"]}], bom)
        # Its weld, stated and unstated.
        s1 = a.call("set_mate", id=j["id"],
                    joint={"kind": "weld", "weld": {"form": "fillet",
                                                    "a_mm": 3}})
        expect(s1["joint"]["weld"] == {"form": "fillet", "a_mm": 3.0}, s1)
        refused(a, "set_mate", "only a weld carries",
                id=j["id"], joint={"kind": "bond", "weld": {"form": "butt"}})
        a.call("set_mate", id=j["id"], joint={"kind": "weld"})

        # Fixed and lifted a millimetre off the tube: the weld is held
        # apart -- said by the move and by solve_assembly, and not an error
        # -- and the check refuses it with its gap.
        a.call("set_occurrence_fixed", id=b.id, fixed=True)
        moved = a.call("set_occurrence_transform", id=b.id,
                       transform={"position": [40, 0, 21]})
        expect(moved["solve"]["errored_mates"] == 0 and
               moved["solve"]["held_apart"] == [j["id"]], moved)
        solved = a.call("solve_assembly")
        expect(solved["errored_mates"] == 0 and
               solved["held_apart_mates"] == [j["id"]] and
               solved["mates"][0]["status"] == "held_apart" and
               "'Tube'" in solved["mates"][0]["error"] and
               "'Tab'" in solved["mates"][0]["error"], solved)
        r = a.call("check_attachment", ground=["Tube"])
        expect(not r["ok"], r)
        expect(r["refused"][0]["kind"] == "weld" and
               abs(r["refused"][0]["gap_mm"] - 1.0) < 1e-6, r["refused"])
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 20]})
        a.call("set_occurrence_fixed", id=b.id, fixed=False)

        # ---- Removed, it floats again; two fixed pieces need a ground ------
        a.call("remove_mate", id=j["id"])
        refused(a, "remove_mate", "no such mate", id=j["id"])
        expect(not a.call("check_attachment")["ok"], "floats again")
        a.call("set_occurrence_fixed", id=b.id, fixed=True)
        refused(a, "check_attachment", "Name the ground")
        r = a.call("check_attachment", ground=["Tube"])
        expect([p["path"] for p in r["floating"][0]["parts"]] == ["Tab"], r)
        r = a.call("check_attachment", ground=[t.id], occurrences=["Tube"])
        expect(r["ok"] and r["checked"] == 1 and r["limited"], r)
        refused(a, "check_attachment", "names no part", ground=["Tub"])

        # ---- Joined where they touch -------------------------------------
        a.call("set_occurrence_fixed", id=b.id, fixed=False)
        j = a.call("add_mate", **weld(a={"occurrence": t.id},
                                      b={"occurrence": b.id}))
        expect(j["faces"]["a"] == top and j["faces"]["b"] == under, j)
        expect(abs(j["faces"]["contact_mm2"] - 400.0) < 5.0, j)
        expect(a.call("check_attachment")["ok"], "held by the found weld")
        a.call("remove_mate", id=j["id"])
        rails = a.part("Rails")
        rails.box("Top", width=20, depth=20, height=20, at=(0, 0),
                  centered=False, name="Left")
        rails.box("Top", width=20, depth=20, height=20, at=(30, 0),
                  centered=False, name="Right")
        bar = a.part("Bar")
        bar.box("Top", width=40, depth=20, height=5, at=(0, 0),
                centered=False, name="Bar")
        rig2 = a.assembly("Rail rig")
        on = rig2.place(rails, fixed=True)
        across = rig2.place(bar, at=(5, 0, 20))
        why = refused(a, "add_mate", "face pairs alike",
                      **weld(kind="bond", a={"occurrence": on.id},
                             b={"occurrence": across.id}))
        expect("all: true" in why, why)
        j = a.call("add_mate", all=True,
                   **weld(kind="bond", a={"occurrence": on.id},
                          b={"occurrence": across.id}))
        expect(len(j["joints"]) == 2, j)
        mates = a.call("list_mates")["mates"]
        expect(len(mates) == 2 and
               all(m["joint"]["kind"] == "bond" for m in mates), mates)

        # ---- A job: listed while the call waits, and cancelled -------------
        r = a.call("check_attachment")
        expect(r["ok"] and r["credited"] == {"bond": 2}, r)
        other = Client.wait_for(app.port)
        out = {}

        def go():
            try:
                out["answer"] = a.call("check_attachment")
            except Exception as e:  # noqa: BLE001 -- read for its words
                out["error"] = str(e)

        worker = threading.Thread(target=go)
        worker.start()
        job, deadline = None, time.time() + 30
        while job is None:
            job = next((x for x in other.call("background_jobs")["jobs"]
                        if x["kind"] == "attachment"), None)
            if job is None:
                expect(worker.is_alive() and time.time() < deadline,
                       f"no attachment job while the check waited: {out}")
                time.sleep(0.02)
        expect(job["cancellable"] is True, job)
        asked = other.call("cancel_background_job", kind="attachment")
        expect(asked.get("asked", 0) >= 1, asked)
        worker.join(60)
        expect(not worker.is_alive(), "the cancelled check never answered")
        expect("cancelled" in out.get("error", ""), out)

        # ---- Stage 1: connector at_mm + occ.at() ---------------------------
        for m in a.call("list_mates")["mates"]:
            a.call("remove_mate", id=m["id"])
        rig.activate()
        # t.at() / b.at(): edge on Tab (x=40, z=20) resolved automatically to
        # the face facing Tube on a joint mate, and explicit toward on set_mate.
        j_pt = rig.join(t.at(50, 10, 20), b.at(40, 10, 20))
        expect(j_pt["a"]["anchor"]["face"] == top and
               j_pt["b"]["anchor"]["face"] == under, j_pt)
        s_pt = a.call("set_mate", id=j_pt["id"],
                      b={"occurrence": b.id, "at_mm": [40, 10, 20],
                         "toward": [0, 0, -1]})
        expect(s_pt["a"]["anchor"]["face"] == top and
               s_pt["b"]["anchor"]["face"] == under, s_pt)
        expect(a.call("check_attachment")["ok"], "at_mm weld holds Tab")
        a.call("remove_mate", id=j_pt["id"])

        # ---- Stage 2: joining sets, per_body, dry_run, same-placement ------
        ears = a.part("TwoEars")
        ears.box("Top", width=15, depth=20, height=5, at=(0, 0),
                 centered=False, name="EarLeft")
        ears.box("Top", width=15, depth=20, height=5, at=(30, 0),
                 centered=False, name="EarRight")
        set_asm = a.assembly("SetRig")
        st = set_asm.place(tube, fixed=True)       # x=0..100, z=0..20
        sb1 = set_asm.place(tab, at=(5, 0, 20))    # touches Tube
        sb_off = set_asm.place(tab, at=(70, 0, 20.2))  # 0.2 mm off Tube
        se = set_asm.place(ears, at=(85, 0, 20))   # EarLeft on Tube, EarRight off
        # Dry run mutates nothing and reports mates + apart.
        dry = set_asm.join([sb1, sb_off], [st], dry_run=True)
        expect(dry["dry_run"] is True and len(dry["mates"]) == 1 and
               len(dry["apart"]) == 1 and
               abs(dry["apart"][0]["gap_mm"] - 0.2) < 1e-3 and
               dry["work"]["pairs"] == 2, dry)
        expect(len(a.call("list_mates")["mates"]) == 0,
               "dry_run added nothing")
        # Real run joins sb1 and reports sb_off in apart.
        res = set_asm.join([sb1, sb_off], [st])
        expect(len(res["mates"]) == 1 and len(res["apart"]) == 1 and
               len(a.call("list_mates")["mates"]) == 1, res)
        # per_body=False accepts TwoEars (EarLeft touches); per_body=True puts
        # EarRight in apart.
        no_pb = set_asm.join([se], [st], dry_run=True, per_body=False)
        expect(len(no_pb["mates"]) == 1 and len(no_pb["apart"]) == 0, no_pb)
        yes_pb = set_asm.join([se], [st], dry_run=True, per_body=True)
        expect(len(yes_pb["mates"]) == 1 and len(yes_pb["apart"]) == 1 and
               yes_pb["apart"][0]["nearest"] == "Tube", yes_pb)
        # b omitted pairs a with itself; undo removes all mates from one call.
        for m in a.call("list_mates")["mates"]:
            a.call("remove_mate", id=m["id"])
        sb2 = set_asm.place(tab, at=(40, 0, 20))
        self_res = set_asm.join([st, sb1, sb2])
        expect(len(self_res["mates"]) == 2 and
               len(a.call("list_mates")["mates"]) == 2, self_res)
        # Sub-assembly with two touching parts placed once: refused with sub-asm
        # document name; dry_run exposes same_placement cleanly.
        sub_asm = a.assembly("SubUnit")
        sub_asm.place(tube, fixed=True)
        sub_asm.place(tab, at=(40, 0, 20))
        top_asm = a.assembly("TopUnit")
        top_unit = top_asm.place(sub_asm, fixed=True)
        sp_dry = top_asm.join([top_unit], dry_run=True)
        expect(len(sp_dry.get("same_placement", [])) == 1 and
               sp_dry["same_placement"][0]["document"] == "SubUnit", sp_dry)
        refused(a, "add_mate", "SubUnit",
                joint={"kind": "weld"}, a=[top_unit.id])
        expect(len(a.call("list_mates")["mates"]) == 0,
               "same_placement refusal left TopUnit empty")

        # Cancel a join job while it runs off the frame.
        set_asm.activate()
        join_out = {}

        def go_join():
            try:
                join_out["answer"] = set_asm.join([sb1, sb2], [st], dry_run=True)
            except Exception as e:  # noqa: BLE001
                join_out["error"] = str(e)

        jworker = threading.Thread(target=go_join)
        jworker.start()
        jjob, jdeadline = None, time.time() + 30
        while jjob is None:
            jjob = next((x for x in other.call("background_jobs")["jobs"]
                         if x["kind"] == "join"), None)
            if jjob is None:
                expect(jworker.is_alive() and time.time() < jdeadline,
                       f"no join job while add_mate waited: {join_out}")
                time.sleep(0.02)
        expect(jjob["cancellable"] is True, jjob)
        other.call("cancel_background_job", kind="join")
        jworker.join(60)
        expect(not jworker.is_alive(), "the cancelled join never answered")
        expect("cancelled" in join_out.get("error", ""), join_out)

        # A join job overtaken: the plan names its leaves by their place in
        # the assembly as it was flattened, and lands on whichever assembly
        # is in front, so an occurrence removed or another tab brought
        # forward while it ran (another client, the GUI) would put the
        # joints on the wrong parts. Refused instead, joining nothing.
        for edit in ("remove", "tab"):
            set_asm.activate()
            # by id: the removal takes the removed occurrence's own mates
            mates0 = {m["id"] for m in a.call("list_mates")["mates"]}
            join_out = {}

            def go_join_all():
                try:
                    join_out["answer"] = set_asm.join([sb1, sb2], [st],
                                                      all=True)
                except Exception as e:  # noqa: BLE001
                    join_out["error"] = str(e)

            jworker = threading.Thread(target=go_join_all)
            jworker.start()
            jdeadline = time.time() + 30
            while not any(x["kind"] == "join"
                          for x in other.call("background_jobs")["jobs"]):
                expect(jworker.is_alive() and time.time() < jdeadline,
                       f"no join job while add_mate waited: {join_out}")
                time.sleep(0.02)
            if edit == "remove":
                other.call("remove_occurrence", id=sb_off.id)
            else:
                other.call("set_active_part", name="SubUnit")
            expect(any(x["kind"] == "join"
                       for x in other.call("background_jobs")["jobs"]),
                   "the join landed before the edit: the test proves nothing")
            jworker.join(60)
            expect(not jworker.is_alive(), "the overtaken join never answered")
            expect("changed" in join_out.get("error", ""),
                   f"an overtaken join ({edit}) is refused: {join_out}")
            if edit == "tab":
                expect(len(a.call("list_mates")["mates"]) == 0,
                       "the tab in front got no joints")
            set_asm.activate()
            added = {m["id"] for m in a.call("list_mates")["mates"]} - mates0
            expect(not added, f"an overtaken join added no mate: {added}")
        other.close()
    finally:
        app.terminate()
        app.wait(timeout=30)
    print("attachment_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
