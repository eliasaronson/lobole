# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Close-up renders of the car's subsystems, to LOOK at against photographs
of real cars: the tyre and wheel, the steering wheel, the dash, the
cooling at the radiator and at the motors, the TS bay's electronics, the
rear wing's mounting.

    tools/nix-run 'python3 generators/fs_ev/closeups.py --port <port>
        [--project scratch/fs_ev/car.lob] [--prefix realism_after]
        [--only tyre,dash] [--path]'

Writes scratch/fs_ev/<prefix>_<view>.png. The bodywork (and, for views
inside the car, the driver) is hidden where it stands between the camera
and what the view is for; nothing is saved.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "python"))

OUT = os.path.join(ROOT, "scratch", "fs_ev")

# name: (eye, target, what to hide in `Car` by top-level occurrence name)
VIEWS = {
    "tyre": ((-650.0, 1250.0, 420.0), (0.0, 600.0, 190.0), ()),
    "tyre_section": ((0.0, 1500.0, 197.0), (0.0, 600.0, 197.0), ()),
    # the dampers (Öhlins' STEP) on their rockers and frame tabs
    "damper_front": ((-160.0, 700.0, 640.0), (15.0, 300.0, 300.0),
                     ("Bodywork (car)",)),
    "damper_rear": ((1300.0, 760.0, 620.0), (1420.0, 330.0, 270.0),
                    ("Bodywork (car)", "Aero (car)")),
    "steering_wheel": ((760.0, 260.0, 760.0), (300.0, 0.0, 560.0),
                       ("Bodywork (car)",)),
    "steering_wheel_back": ((120.0, 420.0, 520.0), (300.0, 0.0, 560.0),
                            ("Bodywork (car)",)),
    "dash": ((-250.0, 420.0, 820.0), (220.0, 0.0, 560.0),
             ("Bodywork (car)",)),
    "cooling_radiator": ((420.0, 1100.0, 650.0), (480.0, 360.0, 200.0),
                         ("Bodywork (car)",)),
    "cooling_front_motor": ((330.0, 180.0, 560.0), (10.0, 440.0, 210.0),
                            ("Bodywork (car)",)),
    "cooling_rear_motor": ((1250.0, 180.0, 580.0), (1540.0, 420.0, 210.0),
                           ("Bodywork (car)",)),
    "cooling_tanks": ((900.0, 800.0, 650.0), (1100.0, 340.0, 300.0),
                      ("Bodywork (car)",)),
    # the driverless hardware (fs_dv): the camera ahead of the main
    # hoop's top bar, a side ASSI on its brace, the rear ASSI over the
    # brake light, the RES module behind the hoop
    "dv_camera": ((700.0, 520.0, 1250.0), (1110.0, 45.0, 1060.0),
                  ("Bodywork (car)",)),
    "dv_assi_side": ((1050.0, 900.0, 1050.0), (1330.0, 140.0, 820.0),
                     ("Bodywork (car)",)),
    "dv_assi_rear": ((2350.0, 450.0, 800.0), (1640.0, 0.0, 420.0),
                     ("Bodywork (car)",)),
    "dv_res": ((1600.0, 700.0, 1100.0), (1190.0, 110.0, 850.0),
               ("Bodywork (car)",)),
    "dv_overview": ((2600.0, 1900.0, 1700.0), (900.0, 0.0, 600.0), ()),
    "ts_bay": ((700.0, -700.0, 800.0), (1000.0, 0.0, 250.0),
               ("Bodywork (car)", "Cockpit (car)")),
    "rear_wing_mount": ((2300.0, 900.0, 800.0), (1700.0, 0.0, 600.0),
                        ("Bodywork (car)",)),
    "rear_wing_front": ((800.0, -1100.0, 1100.0), (1750.0, 0.0, 700.0),
                        ("Bodywork (car)",)),
    "front_wing_mount": ((-1300.0, 700.0, 500.0), (-650.0, 0.0, 150.0),
                         ()),
    "master_switches": ((1300.0, -900.0, 600.0), (1250.0, -290.0, 450.0),
                        ("Bodywork (car)",)),
    # the cockpit: from the front left, above (the review's view); from
    # the driver's eye; the switch panel beside the wheel; the dash's
    # side (the line over the hoop)
    "cockpit_front_left": ((-700.0, 900.0, 1100.0), (250.0, 0.0, 520.0),
                           ()),
    "cockpit_driver": ((815.0, 0.0, 765.0), (150.0, 0.0, 520.0), ()),
    "cockpit_switch": ((560.0, -520.0, 700.0), (200.0, -200.0, 480.0),
                       ("Bodywork (car)",)),
    "cockpit_side": ((250.0, -1300.0, 600.0), (250.0, 0.0, 560.0),
                     ("Bodywork (car)",)),
    "rear_wing_side": ((1800.0, -1500.0, 850.0), (1800.0, 0.0, 850.0),
                       ()),
    "rear_wing_flaps": ((2400.0, -900.0, 1200.0), (1800.0, 0.0, 850.0),
                        ()),
    # the front right damper, eye to eye (fs_suspension: frame eye at
    # x 89, rocker eye at x -60, both z 299, |y| 254-340), from outboard
    # and above the wheel
    "damper": ((-200.0, -720.0, 620.0), (15.0, -297.0, 300.0),
               ("Bodywork (car)", "Aero (car)")),
    "pedals": ((-150.0, 450.0, 600.0), (-380.0, 0.0, 200.0),
               ("Bodywork (car)",)),
    # the pedal box from above (its tray's pockets, the bracket's braces,
    # what the systems bolt to the tray) and from the front left
    "pedal_tray_top": ((-380.0, 0.0, 950.0), (-465.0, 0.0, 70.0),
                       ("Bodywork (car)", "Aero (car)")),
    "pedal_box": ((-700.0, 420.0, 420.0), (-450.0, 30.0, 120.0),
                  ("Bodywork (car)", "Aero (car)")),
    # the suspension's frame tabs and pickups (front left, rear left)
    "pickups_front": ((350.0, 700.0, 700.0), (0.0, 250.0, 200.0),
                      ("Bodywork (car)", "Aero (car)")),
    "pickups_rear": ((1150.0, 750.0, 700.0), (1520.0, 270.0, 200.0),
                     ("Bodywork (car)", "Aero (car)")),
    # the rear wing's pylons and flap brackets
    # the rear impact structure from behind (the N, the rungs, the rear
    # lower wishbones' rear pivots' tabs on them)
    "rear_plane": ((2700.0, 250.0, 450.0), (1716.0, 0.0, 190.0),
                   ("Bodywork (car)", "Aero (car)")),
    # the front motor's rear end among the links (the end cap, its ports,
    # the tie rod, the wishbones' legs)
    "front_corner_inboard": ((-60.0, 80.0, 520.0), (0.0, 460.0, 200.0),
                             ("Bodywork (car)",)),
    "rear_pylons": ((1350.0, -900.0, 900.0), (1640.0, 0.0, 560.0),
                    ("Bodywork (car)",)),
    "tsac_plugs": ((1700.0, -700.0, 900.0), (1450.0, 0.0, 300.0),
                   ("Bodywork (car)",)),
    # the brake lines and hoses (the routing round): the cylinders and
    # the manifold, the rear circuit's trunk along the cockpit's side,
    # the tee and the rear unions, each axle's hose to its caliper
    "brake_pedals": ((-120.0, 520.0, 520.0), (-470.0, 60.0, 120.0),
                     ("Bodywork (car)", "Aero (car)")),
    "brake_side": ((450.0, -250.0, 1050.0), (480.0, 260.0, 300.0),
                   ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "brake_rear": ((900.0, 650.0, 750.0), (1250.0, 0.0, 235.0),
                   ("Bodywork (car)", "Aero (car)")),
    "brake_front_hose": ((-650.0, 120.0, 850.0), (-110.0, 430.0, 190.0),
                         ("Bodywork (car)", "Aero (car)")),
    "brake_rear_hose": ((1950.0, 120.0, 850.0), (1400.0, 430.0, 200.0),
                        ("Bodywork (car)", "Aero (car)")),
    # the hard line on the corner: out of the caliper, through the channel
    # between the upright and the rim, to the union in the end cap's ear
    "brake_front_upright": ((-430.0, 170.0, 330.0), (-90.0, 500.0, 180.0),
                            ("Bodywork (car)", "Aero (car)")),
    "brake_rear_upright": ((1250.0, 250.0, 120.0), (1450.0, 480.0, 180.0),
                           ("Bodywork (car)", "Aero (car)",
                            "Cockpit (car)")),
    # the LV loom and its supports (fs_loom): the cockpit's right side
    # from inside, the plate and the firewall's junctions, the rear bay,
    # up the main hoop, the footwell's run to the APPS and the dash
    "loom_cockpit": ((700.0, 250.0, 900.0), (700.0, -240.0, 300.0),
                     ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "loom_firewall": ((850.0, 150.0, 750.0), (1170.0, -120.0, 320.0),
                      ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "loom_rear": ((1350.0, -750.0, 950.0), (1350.0, -150.0, 350.0),
                  ("Bodywork (car)", "Aero (car)")),
    "loom_plate": ((900.0, 250.0, 650.0), (1110.0, -90.0, 300.0),
                   ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "loom_hoop": ((1650.0, -750.0, 1050.0), (1190.0, -140.0, 700.0),
                  ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "loom_footwell": ((100.0, 250.0, 750.0), (-250.0, -180.0, 320.0),
                      ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    # the tractive system outside the TSAC (fs_hv): the junction box with
    # the HVD (with the bodywork: what a marshal sees), its inside, the HV
    # DC runs, the grounding straps, the front duct and its footwell
    # cover, the TSMPs
    "hv_junction_box": ((1150.0, 650.0, 950.0), (1470.0, 0.0, 450.0),
                        ("Aero (car)",)),
    "hv_ts_run": ((1120.0, 750.0, 620.0), (1330.0, 120.0, 260.0),
                  ("Bodywork (car)", "Aero (car)")),
    "hv_grounding": ((1380.0, 20.0, 520.0), (1380.0, 250.0, 110.0),
                     ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "hv_duct": ((760.0, -250.0, 820.0), (430.0, 235.0, 300.0),
                ("Bodywork (car)", "Aero (car)", "Cockpit (car)")),
    "hv_footwell_cover": ((280.0, -150.0, 520.0), (20.0, 215.0, 190.0),
                          ("Bodywork (car)", "Aero (car)")),
    "hv_tsmp": ((1280.0, -850.0, 620.0), (1255.0, -260.0, 440.0),
                ("Aero (car)",)),
    # the cov2 round: the single TSAL under the main hoop's top (from the
    # rear left, the front right); the BOTS on its flap and the pedal at
    # rest from the front left; the accelerator's return springs; the
    # junction box's LV connector and its branch; the fans' guards; the
    # footwell's steering covers; the padding; the wheel's fairings
    "cov2_tsal_rear": ((1700.0, 600.0, 1350.0), (1153.0, 30.0, 1080.0),
                       ()),
    "cov2_tsal_front": ((700.0, -500.0, 1300.0), (1153.0, 30.0, 1080.0),
                        ()),
    "cov2_bots": ((-300.0, 330.0, 420.0), (-450.0, 45.0, 215.0),
                  ("Bodywork (car)", "Aero (car)")),
    "cov2_bots_side": ((-450.0, 520.0, 250.0), (-440.0, 45.0, 200.0),
                       ("Bodywork (car)", "Aero (car)")),
    "cov2_springs": ((-330.0, -380.0, 330.0), (-445.0, -85.0, 140.0),
                     ("Bodywork (car)", "Aero (car)")),
    "cov2_jb_lv": ((1450.0, -600.0, 700.0), (1430.0, -110.0, 430.0),
                   ("Aero (car)",)),
    "cov2_radiator_guard": ((800.0, 700.0, 450.0), (550.0, 367.0, 206.0),
                            ("Bodywork (car)",)),
    "cov2_tsac_guards": ((1050.0, 500.0, 700.0), (1260.0, 0.0, 260.0),
                         ("Bodywork (car)", "Cockpit (car)")),
    "cov2_leg_cover": ((450.0, 380.0, 520.0), (100.0, 0.0, 170.0),
                       ("Bodywork (car)", "Aero (car)")),
    "cov2_padding": ((850.0, 500.0, 1150.0), (1153.0, 0.0, 900.0),
                     ("Bodywork (car)",)),
    "cov2_wheel": ((600.0, 0.0, 700.0), (330.0, 0.0, 480.0), ()),
    # the frame round: the harness's two-bolt brackets (the lap eye
    # bracket on its pad, the shoulder fitting on its tab), the posts and
    # the rail the design cases sized (the rear bay's first post with the
    # damper's eye and the UCA's pivot; the front LCA's front pivot's tab
    # on the lower rail); the main hoop's top with the TSAL
    "frame_lap_anchor": ((760.0, 120.0, 240.0), (570.0, 233.0, 95.0),
                         ("Bodywork (car)", "Cockpit (car)",
                          "hose pump to inverter",
                          "hose inverter to tee")),
    "frame_shoulder_anchor": ((900.0, 330.0, 780.0),
                              (1145.0, 100.0, 545.0),
                              ("Bodywork (car)", "Cockpit (car)")),
    "frame_rear_bay_post": ((1250.0, 950.0, 520.0), (1340.0, 285.0, 220.0),
                            ("Bodywork (car)", "Aero (car)")),
    "frame_front_lca_tab": ((-330.0, 620.0, 380.0), (-80.0, 210.0, 80.0),
                            ("Bodywork (car)", "Aero (car)")),
    "frame_hoop_top": ((1650.0, 700.0, 1300.0), (1153.0, 0.0, 1050.0),
                       ("Bodywork (car)",)),
    # the systems round: the TSAL ahead of the main hoop on its arm (from
    # the rear left, the front right, the side); the cooling's covers
    # from inside the cockpit (the driver hidden) and from above; the
    # LV loom up the hoop to the lamp
    "sys_tsal_rear": ((1750.0, 650.0, 1400.0), (1080.0, -80.0, 1050.0),
                      ()),
    "sys_tsal_front": ((450.0, -700.0, 1350.0), (1080.0, -100.0, 1040.0),
                       ()),
    "sys_tsal_side": ((1080.0, -1300.0, 1150.0), (1100.0, -100.0, 1040.0),
                      ("Bodywork (car)",)),
    "sys_cooling_inside": ((700.0, -120.0, 750.0), (750.0, 330.0, 250.0),
                           ("Driver",)),
    "sys_cooling_top": ((750.0, 0.0, 1900.0), (750.0, 250.0, 250.0),
                        ("Driver",)),
    "sys_cooling_low": ((600.0, -60.0, 450.0), (900.0, 260.0, 120.0),
                        ("Driver", "Cockpit (car)")),
    # the front phase cable and the motor's coolant tails at the corner
    "front_corner_top": ((150.0, 300.0, 900.0), (0.0, 450.0, 240.0),
                         ("Bodywork (car)", "Aero (car)")),
    "front_corner_rear": ((450.0, 350.0, 450.0), (20.0, 440.0, 240.0),
                          ("Bodywork (car)", "Aero (car)")),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", default="scratch/fs_ev/car.lob")
    ap.add_argument("--prefix", default="realism")
    ap.add_argument("--only", default="")
    ap.add_argument("--path", action="store_true",
                    help="path-traced (slow) instead of quick")
    ap.add_argument("--no-open", action="store_true",
                    help="render the project already open")
    a = ap.parse_args()
    from lobole import Client
    d = Client(a.port, timeout=900)
    if not a.no_open:
        d.request("open_project", {"path": a.project}, timeout=900)
    d.call("set_active_part", part="Car")
    occ = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    only = [v for v in a.only.split(",") if v]
    for name, (eye, tgt, hide) in VIEWS.items():
        if only and name not in only:
            continue
        d.call("set_active_part", part="Car")
        for nm, oid in occ.items():
            d.call("set_occurrence_visible", id=oid, visible=nm not in hide)
        d.call("set_camera", eye=list(eye), target=list(tgt),
               up=[0.0, 0.0, 1.0])
        path = os.path.join(OUT, f"{a.prefix}_{name}.png")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        args = {"path": path, "width": 1400, "height": 1000, "fit": False}
        if a.path:
            args.update(mode="path", samples=96)
        else:
            args.update(mode="quick", supersample=2)
        r = d.request("render_still", args, timeout=900)
        print(name, path, r.get("ok", True))
    d.call("set_active_part", part="Car")
    for oid in occ.values():
        d.call("set_occurrence_visible", id=oid, visible=True)


if __name__ == "__main__":
    main()
