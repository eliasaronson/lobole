#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A heavy feature builds off the frame, and its cancel follows the rule.

docs/ui/long-operations.md#heavy-features. A Delete Face of many faces (the
fan grill's 916: 14 s of Defeaturing) held the main thread for all of it,
twice for an add_feature. Now, over the RPC:

- add_feature of one is tried off the frame on a copy before it is
  committed (a `feature` job, "Trying ..."), and answers when that lands,
  with the regen and digest of the part as built, while the instance
  answers other calls and the part does not have it yet;
- one whose build fails is refused with nothing moved, the revision
  included (docs/scripting/rpc.md#a-refused-call-changes-nothing);
- its trial cancelled from another connection, the call is refused and the
  document is as before: the features, the revision, no undo step;
- a reopen in the same session reuses the build (no job);
- an open that rebuilds it, cancelled, answers with the feature not built
  (`regen.unbuilt`, state `cancelled`), and build_feature builds it.
- while an open's rebuild builds it, a call that reads geometry
  (solve_assembly, list_mates, bom) waits and answers the model as built,
  and one that does not (ping, a tab switch, get_state) answers at once.

LOBOLE_TEST_HEAVY_FORCE sends every Delete Face to a job (a bore is two
faces, far under the estimate) and LOBOLE_TEST_HEAVY_DELAY_MS holds the
worker first, so "while it builds" is a state the test reaches.

Usage: heavy_feature_smoke.py <path-to-designer-binary>
"""
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "python"))
from smoke_app import launch  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402
from lobole.client import Client  # noqa: E402


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def env(delay_ms):
    e = dict(os.environ)
    e["LOBOLE_TEST_HEAVY_FORCE"] = "1"
    e["LOBOLE_TEST_HEAVY_DELAY_MS"] = str(delay_ms)
    return e


def feature_jobs(c):
    return [j for j in c.call("background_jobs")["jobs"]
            if j["kind"] == "feature"]


def wait_for(cond, what, timeout=60.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        got = cond()
        if got:
            return got
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


class Call:
    """One RPC on its own thread, so the test can watch while it waits."""

    def __init__(self, client, method, params):
        self.result = None
        self.error = None

        def go():
            try:
                self.result = client.request(method, params, timeout=600)
            except Exception as e:  # noqa: BLE001 -- the message is the point
                self.error = str(e)

        self.thread = threading.Thread(target=go)
        self.thread.start()

    def join(self):
        self.thread.join(timeout=600)
        expect(not self.thread.is_alive(), "the call never answered")
        return self


def pipelined(port, calls):
    """The calls written in one send on a connection of their own, and their
    answers in order: each is queued before the one ahead of it answers."""
    with socket.create_connection(("127.0.0.1", port)) as sock:
        sock.sendall(b"".join(
            json.dumps({"id": i, "method": m, "params": p}).encode() + b"\n"
            for i, (m, p) in enumerate(calls)))
        answers, buf = {}, b""
        sock.settimeout(120)
        while len(answers) < len(calls):
            chunk = sock.recv(65536)
            expect(chunk, f"the connection closed after {len(answers)} answers")
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                msg = json.loads(line)
                if msg.get("id") in range(len(calls)):
                    answers[msg["id"]] = msg
        return [answers[i] for i in range(len(calls))]


def drilled(d):
    """A 40x30x20 block with a D10 through bore; the body id and the bore."""
    blk = box(d, [0, 0, 0], [40, 30, 20], name="Block")["id"]
    cylinder(d, [20, 15, -1], "z", 5.0, 22.0, name="Bore", mode="cut")
    m = d.call("query_geometry", element_type="face", on_point=[25, 15, 10],
               max_distance=0.05, max_results=5)["matches"]
    expect(m, "no bore face found")
    return blk, {"feature_id": blk, "element": m[0]["element"]}


def delete_face(blk, bore):
    return {"type": "DeleteFace", "name": "Fill", "body_id": blk,
            "faces": [bore]}


def volume(d):
    return sum(b["volume_mm3"] for b in d.call("get_state")["bodies"])


def main():
    binary = sys.argv[1]
    with tempfile.TemporaryDirectory(prefix="lobole-heavy-") as tmp:
        project = os.path.join(tmp, "plate.lob")

        # It answers when the build lands, with the part as built; meanwhile
        # the instance answers, and says what is building.
        with launch(binary, env=env(2500)) as app:
            d = app.client
            other = Client.wait_for(app.port)
            blk, bore = drilled(d)
            v0 = volume(d)
            call = Call(d, "add_feature", {"feature": delete_face(blk, bore)})
            seen = wait_for(lambda: feature_jobs(other), "the feature job")
            expect(seen[0]["cancellable"], f"not cancellable: {seen[0]}")
            expect("Fill" in seen[0]["label"], f"label: {seen[0]}")
            expect("Trying" in seen[0]["label"], f"label: {seen[0]}")
            # Tried on a copy: the part does not have it until it builds.
            st = other.call("get_state")
            expect(not [f for f in st["features"] if f.get("name") == "Fill"],
                   f"committed while it is tried: {st['features']}")
            expect("unbuilt" not in st["regen"],
                   f"regen while it is tried: {st['regen']}")
            other.call("ping")
            call.join()
            expect(call.error is None, f"add_feature failed: {call.error}")
            r = call.result
            expect(r["regen"]["ok"] and "unbuilt" not in r["regen"],
                   f"the reply's regen is not the part as built: {r['regen']}")
            filled = r["digest"]["delta"]["volume_mm3"]
            expect(abs(filled - 3.14159265 * 25 * 20) < 1e-3,
                   f"the digest does not say the bore filled: {r['digest']}")
            expect(abs(volume(d) - (v0 + filled)) < 1e-6, "volume after")
            d.call("save_project", path=project)
            # Reopened in the same session: the build is reused, no job.
            for root, dirs, _ in os.walk(project):
                for name in dirs:
                    if name == "geometry":
                        shutil.rmtree(os.path.join(root, name))
            t = time.monotonic()
            o = d.call("open_project", path=project)
            expect(time.monotonic() - t < 2.0, "the reopen built it again")
            expect(not feature_jobs(other), "the reopen started a job")
            st = d.call("get_state")
            expect(st["regen"]["ok"], f"reopened: {st['regen']} {o}")
            other.close()

        # A heavy edit whose own build fails: refused, and nothing moved --
        # the features, the revision, the undo stack, the dirty flag. It was
        # committed, built and rolled back, which moved the revision and
        # left the part unsaved (golden v137-text in the action matrix).
        with launch(binary, env=env(0)) as app:
            d = app.client
            blk, _ = drilled(d)
            top = d.call("query_geometry", element_type="face",
                         on_point=[5, 5, 20], max_distance=0.05,
                         max_results=5)["matches"]
            expect(top, "no top face found")
            before = d.call("get_state")
            dirty = d.call("ping")["dirty"]
            try:
                d.call("add_feature", feature=delete_face(
                    blk, {"feature_id": blk, "element": top[0]["element"]}))
                raise AssertionError("deleting the top face built")
            except AssertionError:
                raise
            except Exception as e:  # noqa: BLE001 -- the message is the point
                expect("DeleteFace refused" in str(e) and
                       "unchanged" in str(e), f"refusal: {e}")
            after = d.call("get_state")
            expect(after["revision"] == before["revision"],
                   f"the revision moved: {before['revision']} -> "
                   f"{after['revision']}")
            expect(after["features"] == before["features"],
                   "the features are not as before the edit")
            expect(after["can_undo"] == before["can_undo"] and
                   not after["can_redo"], "an undo or redo step was left")
            expect(d.call("ping")["dirty"] == dirty, "the dirty flag moved")

        # A cancel of the edit's trial: refused, the document as it was.
        with launch(binary, env=env(60000)) as app:
            d = app.client
            other = Client.wait_for(app.port)
            blk, bore = drilled(d)
            before = d.call("get_state")
            call = Call(d, "add_feature", {"feature": delete_face(blk, bore)})
            wait_for(lambda: feature_jobs(other), "the feature job")
            other.call("cancel_background_job", kind="feature")
            call.join()
            expect(call.error is not None and "cancelled" in call.error and
                   "unchanged" in call.error,
                   f"the cancelled edit answered {call.result} {call.error}")
            after = d.call("get_state")
            expect(after["revision"] == before["revision"],
                   "the revision moved")
            expect(after["features"] == before["features"],
                   "the features are not as before the edit")
            expect(after["can_undo"] == before["can_undo"] and
                   not after["can_redo"], "an undo or redo step was left")
            expect(abs(volume(d) - sum(b["volume_mm3"]
                                       for b in before["bodies"])) < 1e-9,
                   "the bodies are not as before")
            wait_for(lambda: not feature_jobs(other), "the job to end")
            other.close()

        # An open that rebuilds it, cancelled: the feature is not built, and
        # says so in the open's own reply; build_feature builds it.
        with launch(binary, env=env(4000)) as app:
            d = app.client
            other = Client.wait_for(app.port)
            call = Call(d, "open_project", {"path": project})
            wait_for(lambda: feature_jobs(other), "the rebuild's job")
            other.call("cancel_background_job", kind="feature")
            call.join()
            expect(call.error is None, f"open_project failed: {call.error}")
            regen = d.call("get_state")["regen"]
            states = [u["state"] for u in regen.get("unbuilt", [])]
            expect(states == ["cancelled"] and not regen["ok"],
                   f"after the cancelled rebuild: {regen}")
            fid = [f for f in d.call("get_state")["features"]
                   if f.get("build") == "cancelled"][0]["id"]
            r = d.call("build_feature", feature_id=fid)
            expect(r["regen"]["ok"] and "unbuilt" not in r["regen"],
                   f"build_feature: {r}")
            try:
                d.call("build_feature", feature_id=fid)
                raise AssertionError("build_feature of a built feature")
            except Exception as e:  # noqa: BLE001
                expect("is built" in str(e), f"refusal: {e}")
            other.close()
        placed_while_building(binary, tmp)
        reads_while_building(binary, tmp)
    print("heavy_feature_smoke: OK")


def placed_while_building(binary, tmp):
    """An assembly placing a part that builds off the frame is solved when
    the build lands, not against the bodies before it
    (docs/ui/long-operations.md#heavy-features). The FS car's open rebuilt
    a rim's import off the frame; a part-scope set_variable on another part
    the same assembly places solved it meanwhile, and its mate on a face of
    the import's body was reported broken: "the body ... no longer exists"
    -- or not, as the build had landed or not."""
    project = os.path.join(tmp, "rig.lob")
    with launch(binary, env=env(0)) as app:
        d = app.client
        blk, bore = drilled(d)
        d.call("add_feature", feature=delete_face(blk, bore))
        # A body made after the heavy feature: while it builds, it is not.
        lug = box(d, [60, 0, 0], [10, 10, 10], name="Lug")["id"]
        top = d.call("query_geometry", element_type="face",
                     on_point=[65, 5, 10], max_distance=0.05,
                     max_results=5)["matches"][0]["element"]
        d.call("add_part", name="Tab")
        tab = box(d, [0, 0, 0], [10, 10, 4], name="TabBox")["id"]
        bottom = d.call("query_geometry", element_type="face",
                        on_point=[5, 5, 0], max_distance=0.05,
                        max_results=5)["matches"][0]["element"]
        d.call("set_variable", name="tx", expression="0", scope="part")
        d.call("add_feature", feature={
            "type": "Frame", "name": "Mark", "kind": "explicit",
            "origin": [0, 0, 0], "origin_expr": ["tx", "0", "0"]})
        d.call("add_assembly", name="Rig")
        d.call("add_occurrence", part="Part 1", name="Base", fixed=True)
        d.call("add_occurrence", part="Tab", name="Tab")
        d.call("add_mate", type="fastened", name="OnLug",
               a={"occurrence": "Base",
                  "face": {"feature_id": lug, "element": top}},
               b={"occurrence": "Tab",
                  "face": {"feature_id": tab, "element": bottom}})
        d.call("save_project", path=project)
    for root, dirs, _ in os.walk(project):
        for name in dirs:
            if name == "geometry":
                shutil.rmtree(os.path.join(root, name))
    with launch(binary, env=env(5000)) as app:
        d = app.client
        other = Client.wait_for(app.port)
        # The open's rebuild is a job by the next call, however soon that
        # comes: written in the same send, background_jobs is queued before
        # the open answers, so the pump reaches it with no tick between.
        # It found the build not yet started, since only a tick started the
        # job of a part other than the active one; under load an ordinary
        # client's next call arrived that soon too.
        opened, jobs = pipelined(app.port, [
            ("open_project", {"path": project}), ("background_jobs", {})])
        expect("result" in opened, f"open_project failed: {opened}")
        expect([j for j in jobs["result"]["jobs"] if j["kind"] == "feature"],
               f"the open's rebuild is not a job by the next call: {jobs}")
        d.call("set_active_part", part="Tab")
        expect(feature_jobs(other), "the open's rebuild is not building")
        # The edit moves Tab, which Rig places beside the building part:
        # the answer waits for the build and the solve after it.
        call = Call(d, "set_variable",
                    {"name": "tx", "expression": "3", "scope": "part"})
        time.sleep(1.0)
        expect(call.thread.is_alive() and feature_jobs(other),
               "set_variable answered while the assembly it moved waits "
               "for the build")
        other.call("ping")
        call.join()
        expect(call.error is None, f"set_variable failed: {call.error}")
        expect(not feature_jobs(other), "answered before the build landed")
        r = call.result
        failed = [f for a in r.get("regen", {}).get("assemblies", [])
                  for f in a["failed"]]
        expect(not failed, f"a mate on the building part was reported "
                           f"broken: {failed}")
        d.call("set_active_part", part="Rig")
        mates = d.call("list_mates")["mates"]
        expect(all(not m.get("error") for m in mates),
               f"a mate left in error after the build landed: {mates}")
        other.close()



def reads_while_building(binary, tmp):
    """A call whose answer reads geometry waits while a part it may read
    builds (docs/ui/long-operations.md#calls-while-features-build). After the
    FS car's open, solve_assembly reported 36 errored mates ("holes have no
    partner", faces that "no longer exist") and a residual of 3917.8 mm; a
    minute later, 0 and 2.3e-13. A call that does not read it -- ping, the
    jobs, a tab switch, get_state, which reports the build -- answers at
    once. Each waiting call is on a connection of its own: a parked request
    holds only its own connection's later ones."""
    project = os.path.join(tmp, "rig.lob")
    for root, dirs, _ in os.walk(project):
        for name in dirs:
            if name == "geometry":
                shutil.rmtree(os.path.join(root, name))
    with launch(binary, env=env(5000)) as app:
        d = app.client
        other = Client.wait_for(app.port)
        rows = {r["name"]: r for r in d.call("describe", all=True)["methods"]}
        expect(not rows["solve_assembly"]["answers_while_building"] and
               rows["get_state"]["answers_while_building"] and
               rows["get_state"]["read_only"] and
               not rows["solve_assembly"]["read_only"],
               "describe's read_only / answers_while_building")
        opened, jobs = pipelined(app.port, [
            ("open_project", {"path": project}), ("background_jobs", {})])
        expect("result" in opened, f"open_project failed: {opened}")
        expect([j for j in jobs["result"]["jobs"] if j["kind"] == "feature"],
               f"the open's rebuild is not a job by the next call: {jobs}")
        # Answered at once while it builds.
        d.call("set_active_part", part="Rig")
        other.call("ping")
        other.call("list_parts")
        base = other.call("get_state", part="Part 1")
        expect(any(f.get("build") in ("building", "waiting")
                   for f in base["features"]),
               f"get_state does not say what builds: {base['features']}")
        expect(feature_jobs(other), "a call that reads no geometry waited")
        # Each waits for the build, and answers the model as built.
        clients = [Client.wait_for(app.port) for _ in range(3)]
        calls = [Call(clients[0], "solve_assembly", {}),
                 Call(clients[1], "list_mates", {}),
                 Call(clients[2], "bom", {})]
        time.sleep(1.0)
        expect(feature_jobs(other) and
               all(c.thread.is_alive() for c in calls),
               "a geometry read answered while a part it reads builds")
        for c in calls:
            c.join()
            expect(c.error is None, f"failed: {c.error}")
        expect(not feature_jobs(other), "answered before the build landed")
        solved = calls[0].result
        expect(solved.get("errored_mates", 0) == 0 and
               not solved.get("errors"),
               f"solve_assembly reported mates broken by a part not built "
               f"yet: {solved}")
        expect(all(not m.get("error") for m in calls[1].result["mates"]),
               f"list_mates: {calls[1].result}")
        for c in clients:
            c.close()
        other.close()


if __name__ == "__main__":
    main()
