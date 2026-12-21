#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""--headless starts its renderer the first time something asks for pixels
(docs/rendering/README.md#starting-the-renderer-when-first-asked).

  1. Nothing renders, nothing is paid: after edits, get_state, measure, an
     export and a save, ping.renderer.state is `not_started` and the log
     holds no `Rendering:` line -- no Vulkan instance, no driver loaded.
  2. The first screenshot starts it: exactly one `Document synced` line, a
     framed picture with no warnings, `bodies[].mesh` appears, and the state
     is `ready`.
  3. The projection stays lazy once it is up: edits nobody looks at project
     nothing, and a stale projection reports no render id rather than a
     wrong one.
  4. An open's exact camera fit waits for the first look: get_state reports
     it owed (`fit_pending`, no placement), and the first screenshot frames
     as an exact fit does.
  5. COST, same binary (docs/ui/testing.md#tests-that-time-things): launched
     with no LOBOLE_RENDERER and with LOBOLE_RENDERER=none, launch-to-ping
     CPU time and VmRSS agree within the noise of repeated pairs -- the lazy
     mode costs what a mode that cannot render costs.

Skips (77) where no renderer can be had at all (a container with no ICD).
"""
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generator_runs import fast_cores  # noqa: E402
from smoke_app import launch, check_cost  # noqa: E402
from smoke_shapes import box  # noqa: E402

_T0 = time.time()
_PHASE = "startup"


def phase(name):
    global _PHASE
    print(f"  [{time.time() - _T0:6.1f}s] {name}", flush=True)
    _PHASE = name


def expect(condition, message):
    if not condition:
        raise AssertionError(f"[phase: {_PHASE}] {message}")


def env_with(renderer):
    """The shell's environment with LOBOLE_RENDERER as given ('' is the
    automatic choice, which smoke_app leaves alone because it is named)."""
    e = dict(os.environ)
    e["LOBOLE_RENDERER"] = renderer
    for k in ("XDG_CONFIG_HOME", "XDG_STATE_HOME"):
        e.pop(k, None)
    return e


def proc_cost(pid):
    """(CPU seconds, VmRSS kB) of a live process."""
    with open(f"/proc/{pid}/stat") as f:
        fields = f.read().rsplit(")", 1)[1].split()
    ticks = os.sysconf("SC_CLK_TCK")
    cpu = (int(fields[11]) + int(fields[12])) / ticks
    rss = 0
    with open(f"/proc/{pid}/status") as f:
        for line in f:
            if line.startswith("VmRSS:"):
                rss = int(line.split()[1])
    return cpu, rss


def launch_cost(binary, renderer, cpus=None):
    with launch(binary, extra_args=["--autosave", "0"],
                env=env_with(renderer), cpus=cpus) as app:
        app.client.call("ping")
        return proc_cost(app.pid)


def main():
    binary = sys.argv[1]

    phase("launch with no LOBOLE_RENDERER")
    with launch(binary, extra_args=["--autosave", "0"],
                env=env_with("")) as app:
        d = app.client
        tmp = app.tmp
        pong = d.call("ping")
        expect(pong["renderer"]["state"] == "not_started",
               f"no renderer at launch ({pong['renderer']})")
        expect(pong["gpu"] == "", f"no gpu named yet ({pong['gpu']})")

        phase("nothing renders, nothing is paid")
        box(d, (0, 0, 0), (20, 30, 40), "Box 1")
        box(d, (20, 0, 0), (20, 12, 40), "Box 2")
        d.call("get_state")
        body = d.call("list_elements")["bodies"][0]
        d.call("measure", a={"feature_id": body["created_by"],
                             "element": body["faces"][0]["name"]})
        d.call("mass_properties")
        d.call("export_step", path=os.path.join(tmp, "out.step"))
        d.call("save_project", path=os.path.join(tmp, "p.lob"))
        d.call("get_settings")
        pong = d.call("ping")
        expect(pong["renderer"]["state"] == "not_started",
               f"still no renderer after modelling ({pong['renderer']})")
        log = app.log()
        expect("Rendering:" not in log and "Selected GPU" not in log,
               "the log holds no Rendering: line: nothing loaded a driver")

        phase("the first screenshot starts it, and projects once")
        syncs = lambda: app.log().count("Document synced")  # noqa: E731
        before = syncs()
        shot = os.path.join(tmp, "first.png")
        try:
            r = d.request("screenshot", {"path": shot, "view": "iso",
                                         "fit": True}, timeout=180)
        except RuntimeError as e:
            if "no_renderer" in str(e):
                print(f"SKIP: no renderer can be had here ({e})")
                return 77
            raise
        expect(syncs() == before + 1,
               f"exactly one Document synced ({syncs() - before})")
        expect(os.path.getsize(shot) > 1000 and not r.get("warnings"),
               f"a framed, non-blank picture ({r})")
        renderer = d.call("ping")["renderer"]
        expect(renderer["state"] == "ready" and renderer["device"],
               f"the renderer is up ({renderer})")
        bodies = d.call("get_state")["bodies"]
        expect(bodies and all("mesh" in b for b in bodies),
               f"bodies[].mesh appears once something has drawn ({bodies})")
        expect(d.call("renderer_start")["state"] == "ready",
               "renderer_start answers ready once it is up")

        phase("the projection is LAZY: edits nobody looks at cost nothing")
        # The document->renderer projection (tessellate + upload EVERY body,
        # seconds on a 200-body part) must not run on the tick after an
        # edit. Read the app's own sync log rather than a timing.
        def feature_count():
            return len(d.call("get_state")["features"])

        before = syncs()
        first_lazy = feature_count()
        for i in range(5):
            box(d, (0, 0, 60 + i * 30), (10, 10, 10), f"Lazy {i}")
        time.sleep(0.5)  # several ticks: an eager loop would have projected
        expect(syncs() == before,
               f"5 edits with nothing looking projected nothing "
               f"({syncs() - before} syncs)")
        d.request("screenshot", {"path": os.path.join(tmp, "lazy.png")})
        expect(syncs() == before + 1,
               f"the capture projects exactly once ({syncs() - before})")
        expect(f"{5 + 2} bodies" in app.log().rsplit("Document synced", 1)[-1],
               "the projection the capture forced is the current document")
        for i in reversed(range(first_lazy, feature_count())):
            d.call("delete_feature", index=i)
        time.sleep(0.2)

        phase("a stale projection reports no render id rather than a wrong one")
        # get_state is the hot poll and does NOT force a projection, so after
        # an edit the volatile bodies[].mesh id would describe superseded
        # geometry. It is omitted instead: absent is loud, wrong is silent.
        probe_first = feature_count()
        box(d, (0, 0, 200), (10, 10, 10), "Stale probe")
        bodies = d.call("get_state")["bodies"]
        expect(all("mesh" not in b for b in bodies),
               f"no render ids while the projection is behind ({bodies})")
        for i in reversed(range(probe_first, feature_count())):
            d.call("delete_feature", index=i)
        d.request("screenshot", {"path": os.path.join(tmp, "current.png")})
        bodies = d.call("get_state")["bodies"]
        expect(all("mesh" in b for b in bodies),
               f"render ids are back once something has drawn ({bodies})")

        phase("an open's exact camera fit waits for the first look")
        # docs/rendering/README.md#the-camera-fit-waits-for-a-look: the open
        # frames on the cheap boxes; get_state, the hot poll, reports the fit
        # owed rather than the stand-in, and the first screenshot frames
        # exactly as the open used to (as an asked-for fit does). Answers
        # round to 6 significant figures: the same camera rounds alike.
        # An assembly's project: its parts open on their baked geometry, so
        # the open has bodies to frame.
        part = d.call("list_parts")["parts"][0]["name"]
        d.call("add_assembly", name="Fit")
        d.call("add_occurrence", part=part)
        project = os.path.join(tmp, "fit.lob")
        d.call("save_project", path=project)
        d.call("open_project", path=project)

        def camera():
            return d.call("get_state", part=part)["camera"]

        for _ in range(2):  # a poll does not settle it
            cam = camera()
            expect(cam.get("fit_pending") is True and "position" not in cam
                   and "distance" not in cam and "fov_deg" in cam,
                   f"the owed fit is reported, its stand-in omitted ({cam})")
        d.request("screenshot", {"path": os.path.join(tmp, "opened.png")})
        looked = camera()
        expect("fit_pending" not in looked and "position" in looked,
               f"the look made the fit ({looked})")
        d.call("fit_view")
        fitted = camera()
        for key in ("position", "target"):
            expect(all(abs(a - b) <= 1e-5 * (1.0 + abs(b))
                       for a, b in zip(looked[key], fitted[key])),
                   f"the first look framed as an exact fit does: {key} "
                   f"{looked[key]} against {fitted[key]}")
        expect(abs(looked["distance"] - fitted["distance"])
               <= 1e-5 * fitted["distance"],
               f"distance {looked['distance']} against {fitted['distance']}")

        phase("a closed project is let go of by the renderers")
        # With no window nothing draws again until something looks: what was
        # drawn last stayed in the renderers -- 1 GB of the FS car -- however
        # long the instance then served projects nobody looked at.
        let_go = lambda: app.log().count(  # noqa: E731
            "of the closed project let go")
        before, drawn = let_go(), syncs()
        d.call("new_project")
        expect(let_go() == before + 1, "the drawn meshes went with it")
        d.call("new_project")
        expect(let_go() == before + 1, "and there were none left to go")
        expect(syncs() == drawn, "nothing was projected for it")

    phase("COST: the lazy mode costs what a mode that cannot render costs")
    # Pairs, alternating, so a machine getting busier mid-run loads both. On
    # the performance cores: the same launch takes about twice the CPU on an
    # efficiency core, and with three pairs landing on either, one mode
    # against ITSELF failed 7 % of the time on a loaded machine. Seven pairs
    # on one kind of core: 0.1 %, and 0.1 s of real cost is caught 88 % of
    # the time where it was 52 %.
    cores = fast_cores()
    lazy, none = [], []
    for _ in range(7):
        lazy.append(launch_cost(binary, "", cores))
        none.append(launch_cost(binary, "none", cores))
    cpu_lazy = statistics.median(c for c, _ in lazy)
    cpu_none = statistics.median(c for c, _ in none)
    rss_lazy = statistics.median(r for _, r in lazy)
    rss_none = statistics.median(r for _, r in none)
    # The noise of repeated launches of the SAME mode, which the difference
    # between the modes must not exceed (plus a floor for a quiet machine):
    # of three, since a range only widens with more.
    some = none[:3]
    cpu_noise = max(max(c for c, _ in some) - min(c for c, _ in some), 0.05)
    rss_noise = max(max(r for _, r in some) - min(r for _, r in some), 8192)
    print(f"      launch-to-ping cpu {cpu_lazy:.3f} s vs {cpu_none:.3f} s "
          f"(noise {cpu_noise:.3f}), rss {rss_lazy} kB vs {rss_none} kB "
          f"(noise {rss_noise})", flush=True)
    check_cost(binary, cpu_lazy - cpu_none <= cpu_noise,
               f"CPU to the first ping: {cpu_lazy:.3f} s lazy against "
               f"{cpu_none:.3f} s with LOBOLE_RENDERER=none", expect)
    check_cost(binary, rss_lazy - rss_none <= rss_noise,
               f"VmRSS at the first ping: {rss_lazy} kB lazy against "
               f"{rss_none} kB with LOBOLE_RENDERER=none", expect)
    return 0


if __name__ == "__main__":
    sys.exit(main())
