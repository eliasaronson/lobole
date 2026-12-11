# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The tractive system outside the TSAC (docs/plans/fs-coverage.md A1-A4,
A8, B1-B3): the high voltage disconnect, the officials' data logger, the
discharge circuit and the measuring points' resistors in one TS junction
box over the TSAC; the TS connector family and the fuse that protects it;
the grounding and bonding; the sensors; the front phase cables' firewalled
duct through the cockpit; and the checks that read them (no app): the
rating walk (EV 3.2.2), the discharge time (EV 6.1.5, EV 4.9), the TSMP
resistors (EV 4.7.6), the rollover protection envelope (T 1.1.16, EV
4.4.1), the HVD's height and reach (EV 4.8.1) and the firewall's lines of
sight from every TS part (T 4.8.2).

fs_systems.design() calls junction_box(), grounding() and the duct from
its harness(); stage_systems reports the checks (its `rules` rows, carried
in fs_rules.py).

Every bought part's number is the vendor's catalogue designation; where it
was not confirmed on the vendor's own sheet the source says so
(`_verified` False) and why.
"""
import math

import numpy as np

import fs_systems as SY
import fs_shapes as SH

unit, mir = SY.unit, SY.mir
box, plate, cyl, rect = SY.box, SY.plate, SY.cyl, SY.rect
bought, made = SY.bought, SY.made
HOLE = SY.HOLE

# ---------------------------------------------------------------------------
# ratings: the TS's high current path and what protects it (EV 3.2.2)
# ---------------------------------------------------------------------------
MAX_TS_V = 588.0      # 140 s x 4.2 V (fs_spec: the P50B's charge limit)
# the main fuse: its continuous rating is the fuse's, the parts it protects
# must each carry at least that (EV 3.2.2). 200 A (L70QS200) protected a
# 40 A connector; the fuse is now the rating of the weakest part in the
# path that still carries the car's current: 100 A against the endurance
# map's 73 A at 35 kW (README "Inverters"), the 167 A of an 80 kW pull
# (acceleration, ~4 s) at 1.67 x its rating, which an aR fuse's curve does
# not melt at in that time (aR fuses melt over ~2 x their rating: their
# breaking range starts there; Littelfuse L70QS's curves start at 200 %).
FUSE = {"part": "TSAC main fuse (Littelfuse L70QS100)",
        "vendor": "Littelfuse", "pn": "L70QS100.V (700 V AC/DC, 100 A, aR)",
        "a": 100.0, "v_dc": 700.0, "interrupt_ka_dc": 50.0,
        "source": "Littelfuse L70QS series: 35-800 A, 700 V AC / 700 V DC, "
        "interrupting 200 kA AC / 50 kA DC (littelfuse.com/l70qs)"}
# the TS connector family on the TSAC and its plug: Amphenol's ePower-Lite
# 5.7 mm RADSOK 2-pole with HVIL: 16 mm2 max 100 A, 25 mm2 max 120 A
# (Amphenol's ePower-Lite sheet, via its distributors' listings). TE's
# HVA280 that it replaces is a 2.8 mm terminal system, 40 A at 85 C (TE:
# "AMP+ HVA 280 ... up to 40 A"), under the 200 A fuse.
CONN = {"family": "Amphenol ePower-Lite (5.7 mm RADSOK, 2-pole, HVIL)",
        "a": 100.0, "v": 1000.0, "for_mm2": 16.0,
        "source": "Amphenol ePower-Lite 2-pole 5.7 mm with HVIL: 16 mm2 "
        "(max. 100 A), 25 mm2 (max. 120 A); the series' part numbers are "
        "keyed by cable size and coding (ELP2A..): the exact designation "
        "to confirm with Amphenol"}
HVA280 = {"a": 40.0, "source": "TE AMP+ HVA 280: 2.8 mm MCP terminal, up "
          "to 40 A at 85 C (te.com, HVA 280 product page)"}
# Coroplast/Coroflex 9-2611 FHLR2GCB2G 16 mm2, T180: the conductor
# reaches its 180 C class at ~175 A continuous in 85 C ambient
# (Coroflex technical information 9-2611 / 16 mm2, annex page 3/5: the
# 85 C curve crosses 180 C at 175 A)
CABLE_16 = {"a_85c": 175.0, "source": "Coroflex 9-2611 16 mm2 TI, annex "
            "3/5: continuous current at 85 C ambient to the T180 class"}
# the HVD: Amphenol PCD Excel|Mate Mini MSD, the shunt (no fuse) version:
# 170 A max, 1500 V DC max, IP67, one internal HVIL, a two-stage lever, no
# tools; plug MINI MSD M 000, receptacle MINI MSD F 000 F (front mounted).
# Plug 91 x 47.9 x 73.5, receptacle flange 102 x 75, holes 83 x 60, body
# 45.65 behind the flange, M6 studs 31 (Amphenol MSD catalogue, Mini MSD
# product dimensions p. 16)
HVD = {"a": 170.0, "v": 1500.0,
       "source": "Amphenol PCD Excel|Mate Mini MSD (catalogue pp. 14-18): "
       "with shunt 170 A max, 1500 V DC max; IP67 / IP6K9K mated; one "
       "internal HVIL; two-stage lever; dust cap C270006809",
       "plug": (91.0, 47.9, 73.5), "flange": (102.0, 75.0),
       "holes": (83.0, 60.0), "body_depth": 45.65, "studs": 31.0}
# the AIRs (EV200HBANA: 500 A continuous, TE's EV200 data sheet)
AIR_A = 500.0
# the officials' data logger (FSG Data Logger Specification v0.6): 100 x
# 100 x 59 mm, ~800 g, Isabellenhuette IVT-500-U3-TOI-CAN2-12 inside,
# its TS- busbar 8.1 mm holes, its TS+ sense on a Molex 39-01-2026, power
# and CAN on a Harting 21 03 321 3401, mounted only by its two Dual Lock
# strips inside a TS enclosure, protected from water
DL = {"size": (100.0, 100.0, 59.0), "mass_g": 800.0, "a": 500.0,
      "source": "FSG Data Logger Specification v0.6 (2023-07-16): 100 x "
      "100 x 59 mm, ~800 g, IVT-500 sensor; mounted with its two Dual Lock "
      "strips in a TS enclosure"}

# ---------------------------------------------------------------------------
# the discharge circuit (EV 6.1.5, EV 4.9) and the TSMPs (EV 4.7)
# ---------------------------------------------------------------------------
# the DC link: AMK's kit, 75 uF per inverter channel, 300 uF for four
# (PDK 205481 2022/15 6.3.1: "The HV circuit capacity is 300 uF in total
# (75 uF per inverter)"; AMK's own example discharges it on 4 x 150 kOhm in
# 112 s: far too slow for EV 6.1.5)
C_DCLINK = 300e-6
R_DISCH = 4700.0           # Arcol HS100 4K7 J
P_DISCH_RATED = 100.0      # HS100 on its rated heatsink area (Arcol HS
#                            series: 100 W mounted; the box's 1.5 mm wall
#                            is the heatsink: 50 W in free air, ESTIMATED
#                            from the series' free-air derating)
R_TSMP = 15000.0           # EV 4.7.6: 400-600 V -> 15 kOhm
P_TSMP_RATED = 10.0        # Arcol HS10 15K J (10 W mounted)


def discharge():
    """EV 6.1.5 / EV 4.9.1: the time from the maximum TS voltage to 60 V
    on the DC link's capacitance through the resistor, and the resistor's
    dissipation if it sat across the maximum TS voltage for good (the
    relay welded shut with the AIRs closed)."""
    tau = R_DISCH * C_DCLINK
    t = tau * math.log(MAX_TS_V / 60.0)
    p_cont = MAX_TS_V ** 2 / R_DISCH
    e = 0.5 * C_DCLINK * MAX_TS_V ** 2
    return {"c_uF": C_DCLINK * 1e6, "r_ohm": R_DISCH,
            "tau_s": round(tau, 3), "t_to_60v_s": round(t, 2),
            "limit_s": 5.0, "time_pass": t < 5.0,
            "p_at_max_v_w": round(p_cont, 1),
            "rated_w_mounted": P_DISCH_RATED,
            "power_pass": p_cont <= P_DISCH_RATED,
            "energy_per_discharge_j": round(e, 1),
            "three_in_15_s_j": round(3 * e, 1),
            "how": "t = R C ln(588 / 60); P = 588^2 / R if the relay "
            "welded shut with the TS on (EV 4.9.1: the maximum TS "
            "voltage permanently); C from AMK's PDK 205481 6.3.1",
            "relay": "normally closed, its coil held by the SDC: open only "
            "while the SDC is closed (EV 4.9.2), on the inverter side of "
            "the HVD so it discharges with the HVD out; the main path "
            "unfused (EV 4.9.3)"}


def tsmp():
    """EV 4.7.6: the resistor's value for 400-600 V and its rating with the
    two TSMPs shorted together."""
    i = MAX_TS_V / (2 * R_TSMP)
    p = i ** 2 * R_TSMP
    return {"r_ohm": R_TSMP, "required_ohm": 15000.0,
            "short_current_mA": round(i * 1e3, 2),
            "p_each_w": round(p, 2), "rated_w": P_TSMP_RATED,
            "pass": R_TSMP == 15000.0 and p <= P_TSMP_RATED,
            "how": "both TSMPs shorted: 588 V across 2 x 15 kOhm"}


def rating_walk():
    """EV 3.2.2: every part of the high current path and every branch off
    it against the protection that protects it, in the order the current
    runs. A part fails when its continuous rating is under its
    protection's. The branches (the data logger's sense, the TSMPs, the
    discharge, the IMD) are protected by their own fuse or limited by
    their resistor."""
    f = FUSE["a"]
    rows = [
        ("main fuse", FUSE["pn"], f, None, FUSE["source"]),
        ("AIRs (x 2)", "TE EV200HBANA", AIR_A, f, "TE EV200 data sheet: "
         "500 A continuous"),
        ("TSAC HV connector (header) and plug", CONN["family"], CONN["a"],
         f, CONN["source"]),
        ("HV DC cables (each run)", "Coroplast 9-2611 16 mm2",
         CABLE_16["a_85c"], f, CABLE_16["source"]),
        ("HVD (DC+)", "Amphenol Mini MSD, shunt", HVD["a"], f,
         HVD["source"]),
        ("data logger (DC-)", "FSG DL (IVT-500)", DL["a"], f, DL["source"] +
         ": the IVT-500's measuring range"),
        ("junction box busbars", "Cu 20 x 3 mm (60 mm2)", 250.0, f,
         "a 60 mm2 copper bar, ~250 A continuous at 85 C in still air "
         "(DIN 43671's 20 x 3 bar: 275 A at 35 C, derated)"),
        ("inverter DC input (each unit)", "AMK KW26-S5-FSE", 2 * 48.0,
         None, "AMK PDK 205481: 48 A input per inverter channel, two a "
         "unit; protected by the inverter (EV 3.2.5 allows programmable "
         "protection for the motor outputs; the DC input carries the "
         "fuse's current only as the sum of both units)"),
    ]
    out = []
    for nm, pn, rated, prot, src in rows:
        ok = prot is None or rated >= prot
        out.append({"part": nm, "pn": pn, "rated_a": rated,
                    "protected_by_a": prot, "pass": ok, "source": src})
    # the HVA280 the round replaced: the negative control
    neg = {"part": "TSAC HV connector (TE HVA280)", "rated_a": HVA280["a"],
           "protected_by_a": 200.0, "pass": HVA280["a"] >= 200.0,
           "source": HVA280["source"]}
    branches = [
        {"branch": "data logger's TS+ sense lead", "protection":
         "fuse, 1 A 1000 V DC (EV 4.6.5: if protected, by a fuse)",
         "conductor": "LAPP OLFLEX HV EV T6 1x2.5 mm2 (~25 A)",
         "pass": True},
        {"branch": "TSMP leads", "protection": "15 kOhm in series at the "
         "DC link (EV 4.7.6: no fuse); 19.6 mA shorted",
         "conductor": "LAPP OLFLEX HV EV T6 1x2.5 mm2", "pass": True},
        {"branch": "discharge resistor", "protection": "4.7 kOhm itself "
         "(EV 4.9.3: no fuse); 0.125 A at 588 V", "conductor":
         "in the junction box", "pass": True},
        {"branch": "precharge", "protection": "1 kOhm (Arcol HS50), "
         "in the TSAC", "conductor": "in the TSAC", "pass": True}]
    # EV 3.2.3: the fuse breaks the pack's short circuit
    import fs_spec as S
    ir = S.CELL_P50B["ir_ac_mohm"]     # the lower: the higher current
    r_pack = 140 * ir * 1e-3 / 3.0
    i_sc = MAX_TS_V / r_pack
    return {"fuse_a": f, "rows": out,
            "all_pass": all(r["pass"] for r in out),
            "negative_control_hva280": neg, "branches": branches,
            "ev_3_2_3": {"pack_short_circuit_a": round(i_sc),
                         "cell_ir_mohm": ir,
                         "fuse_interrupt_a": FUSE["interrupt_ka_dc"] * 1e3,
                         "pass": FUSE["interrupt_ka_dc"] * 1e3 > i_sc,
                         "how": "588 V over 140 cells' resistance in "
                         "series / 3 in parallel (cables and contacts "
                         "only lower it)"},
            "ev_3_2_4": {"fuse_v_dc": FUSE["v_dc"], "max_ts_v": MAX_TS_V,
                         "pass": FUSE["v_dc"] >= MAX_TS_V}}


# ---------------------------------------------------------------------------
# the TS junction box: over the TSAC's lid and the TS cover, between the
# harness plane's V legs, behind the main hoop
# ---------------------------------------------------------------------------
# Inside the RPE and above 350 mm (EV 4.8.1), on the bolted V under the TS
# cover (removable with the struts the TSAC comes out past), its top under
# the firewall's line of sight; the HVD's plug on its lid, pulled upward
# with nothing over it but the main hoop's braces 200 mm up.
JB = {"x": (1380.0, 1570.0), "y": (-105.0, 105.0), "z0": 384.0,
      "floor": 2.0, "wall": 1.5, "h": 90.0, "lid": 2.0, "flange": (3.0, 12.0)}
# a closed-end M5 rivnut (steel, the box's mass by its part): its barrel's
# diameter (the hole it sits in), its length from the flange's top, the
# thread's depth from its mouth
RIVNUT = {"od": 7.0, "l": 10.0, "thread": 8.0}
JB_BOX = "TS junction box"
JB_TAB = "TS junction box tabs (frame weld-on)"
JB_LID = "TS junction box lid"
HVD_REC = "HVD receptacle (Amphenol Mini MSD F 000 F)"
HVD_PLUG = "HVD (Amphenol Mini MSD M 000 plug, shunt)"
DL_PART = "Data logger (FSG, provided by the officials)"
# where things sit in the box (plan x, y); the receptacle's centre
REC_C = (1440.0, 47.5)
# the cable glands in the box floor, each a cable's end: the four DC runs
# in its front left, under the HVD (its busbars inside take DC- on to the
# logger), the TSMPs' two leads
GLANDS = {"DC+ in": (1404.0, 32.0), "DC- in": (1404.0, 2.0),
          "DC+ out": (1440.0, 32.0), "DC- out": (1440.0, 2.0),
          "TSMP+": (-76.0, 400.0), "TSMP-": (-94.0, 400.0)}
# (the TSMPs' two in the front wall, (y, z): their leads go out forward
# over the TS cover to the master switch panel, under the harness plane's
# V and strut)
WALL_GLANDS = ("TSMP+", "TSMP-")
GLAND_M = {"DC+ in": "M20", "DC+ out": "M20", "DC- in": "M20",
           "DC- out": "M20", "TSMP+": "M12", "TSMP-": "M12"}
GLAND_D = {"M20": 20.5, "M12": 12.5}
# what passes each gland: its seal closes on that (the TSMP leads' OD is
# TSMP_OD, the DC runs' fs_systems_calc.CABLE["hv_dc_16"])
TSMP_OD = 4.8
GLAND_AF = {"M20": 24.0, "M12": 15.0}
# the box's three mounting points (bolts through its floor, spacers through
# the TS cover, tabs on the bolted V's front legs)
# the LV connector on the right wall (between the TSMP resistors and the
# logger): (x, z) of its centre, its panel hole
JB_LV = {"part": "TS junction box LV connector (Deutsch DT04-12PA)",
         "x": 1438.0, "z": 438.0, "hole": 21.0}
MOUNTS = [("Rear top V front (bolted) L", (1392.0, 96.0)),
          ("Rear top V front (bolted) R", (1392.0, -96.0)),
          ("Rear top V front (bolted) L", (1450.0, 80.0)),
          ("Rear top V front (bolted) R", (1450.0, -80.0))]


def firewall_sources():
    """The junction box (to its lid's top) and the HVD's plug, as boxes:
    what the main firewall must cover from (fs_controls.firewall sets its
    height from them and the TSAC)."""
    (x0, x1), (y0, y1) = JB["x"], JB["y"]
    zl = JB["z0"] + JB["h"] + JB["lid"]
    px, py, ph = HVD["plug"]
    cx, cy = REC_C
    zp = zl + 5.5
    return [((x0, x1), (y0, y1), (JB["z0"], zl)),
            ((cx - px / 2.0, cx + px / 2.0), (cy - py / 2.0, cy + py / 2.0),
             (zp, zp + ph - 6.0))]


def _flange_item(D, part, x, y, h, z0, holes, look=SH.BLACK, ft=2.0):
    """A bought item on a flange screwed down through the box's floor:
    its body (x, y ranges, h tall) on a flange plate ft thick with its
    screw holes (x, y, size); returns the floor holes."""
    # (the body clear of its screws' heads: inset 11 mm along the axis the
    # screws are spread on)
    along_x = abs(holes[0][0] - holes[-1][0]) > abs(holes[0][1] -
                                                     holes[-1][1])
    bx = (x[0] + 11.0, x[1] - 11.0) if along_x else (x[0] + 1.0, x[1] - 1.0)
    by = (y[0] + 1.0, y[1] - 1.0) if along_x else (y[0] + 11.0, y[1] - 11.0)
    D.body(part, dict(box(f"{part} body", bx, by, (z0 + ft, z0 + ft + h)),
                      look=look))
    D.body(part, plate(f"{part} flange", (x[0], y[0], z0), (1, 0, 0),
                       (0, 1, 0), rect(0, x[1] - x[0], 0, y[1] - y[0]), ft,
                       [(hx - x[0], hy - y[0], HOLE[s]) for hx, hy, s in
                        holes]))
    out = []
    for hx, hy, s in holes:
        D.bolt((hx, hy, z0 + ft), (0, 0, -1), ft + JB["floor"], size=s,
               why=f"{part} to the junction box's floor")
        out.append((hx, hy, HOLE[s]))
    return out


def junction_box(D, g, info):
    """The box, its lid with the HVD, the logger, the discharge resistor
    and relay, the TSMP resistors, the red TSAL board, the logger's sense
    fuse, the glands; its tabs and spacers. Returns where each cable ends
    (the gland's outer face, the cable along -z)."""
    (x0, x1), (y0, y1) = JB["x"], JB["y"]
    z0, ft, wt, h = JB["z0"], JB["floor"], JB["wall"], JB["h"]
    zf = z0 + ft                       # the floor's top
    zt = z0 + h                        # the walls' top = the lid's underside
    D.part(JB_BOX, "aluminum_6061_t6", made(
        "weldment", "1.5 mm 5052 walls TIG-welded to a 2 mm floor, a 3 mm "
        "flange inside the top with M5 rivnuts; ISO 7010-W012 'High "
        "Voltage' label (EV 4.2.1); drawing"), drawing=True)
    D.part(JB_LID, "aluminum_6061_t6", made(
        "sheet", "2 mm 5052, laser-cut: the HVD receptacle's opening and "
        "its four holes, ten M5 screws; marked 'HVD' (EV 4.8.4)"),
        sheet={"material": "aluminum_6061_t6", "gauge": "2mm"})
    # --- the floor: the glands' holes, the mounting bolts', the items' ----
    floor_holes = [(gx, gy, GLAND_D[GLAND_M[k]]) for k, (gx, gy) in
                   GLANDS.items() if k not in WALL_GLANDS]
    # the items (each screwed through the floor, nuts under it)
    items = []
    # discharge resistor: Arcol HS100 4K7 J (aluminium housed, 100 W on
    # its heatsink; the floor is its heatsink)
    RD = "Discharge resistor (Arcol HS100 4K7 J)"
    D.part(RD, "aluminum_6061_t6", bought(
        "Arcol (Ohmite)", "HS100 4K7 J (100 W mounted, 4.7 kOhm, 1900 V "
        "max working)", 115.0, "https://www.arcolresistors.com/ (HS "
        "datasheet rev 12/14.08, vendor/arcol_hs/)",
        "Arcol's HS datasheet: 88.0 long over the terminals (body 65.2), "
        "47.5 wide, 24.1 high, holes on 35.0 x 37.0, 115 g. DRAWN STILL "
        "as the old 72 x 48 x 27 envelope on two holes (the buy round "
        "corrected the mass, not the drawing)", verified=True),
        mass_g=115.0)
    items += _flange_item(D, RD, (1490.0, 1562.0), (44.0, 92.0), 25.0,
                          zf, [(1496.0, 68.0, "M4"), (1556.0, 68.0, "M4")],
                          look=SH.ALU)
    # discharge relay: normally closed, its coil held by the SDC
    RR = "Discharge relay (normally closed, 24 V coil)"
    D.part(RR, "plastic_black", bought(
        "Gigavac", "PNC113 MiniTACTOR, SPST-NC, 24 V coil (for HV "
        "discharge)", 135.0, "https://res.cloudinary.com/fastron-"
        "electronics/ (Gigavac PNC113 datasheet, vendor/gigavac_pnc113/)",
        "the GV200 this row named is normally OPEN (its 'B'/'C' choose an "
        "auxiliary contact): the PNC113 is Gigavac's normally closed one, "
        "81.28 x 36.98 x 53.95 with M4 holes 71.9 apart, 135 g. DRAWN "
        "STILL as the old 42 x 36 x 42 envelope (the buy round corrected "
        "the designation and mass, not the drawing)", verified=True),
        mass_g=135.0)
    items += _flange_item(D, RR, (1484.0, 1526.0), (4.0, 40.0), 42.0,
                          zf, [(1489.0, 22.0, "M4"), (1521.0, 22.0, "M4")])
    # the TSMP resistors: two Arcol HS10 15K J (10 W mounted), one per
    # TSMP, at the DC link's side of the box (EV 4.7.2: directly connected
    # to the DC link through the HVD-side terminals)
    RT = "TSMP resistor (Arcol HS10 15K J)"
    D.part(RT, "aluminum_6061_t6", bought(
        "Arcol (Ohmite)", "HS10 15K J (10 W mounted, 15 kOhm)", 2 * 4.0,
        "https://www.arcolresistors.com/ (HS datasheet rev 12/14.08, "
        "vendor/arcol_hs/)", "two, one per TSMP; Arcol's HS datasheet: "
        "30.0 over the terminals (body 15.9), 16.5 wide, 8.8 high, 4 g "
        "each; drawn 36 x 16 x 10 (6 mm longer)", verified=True),
        mass_g=8.0)
    for k, yy in enumerate((-60.0, -40.0)):
        items += _flange_item(D, RT, (1404.0, 1440.0), (yy, yy + 16.0),
                              8.0, zf, [(1408.0, yy + 8.0, "M4"),
                                        (1436.0, yy + 8.0, "M4")],
                              look=SH.ALU)
    # the TSAL's red detection board (EV 4.10.4: inside the TS enclosure
    # the DC link is in), on a flange of standoffs
    RB = "TSAL red detection board"
    D.part(RB, "fr4", made("machined", "our board: FR4 routed and "
           "populated; the voltage detection of EV 4.10.2, hard-wired "
           "(EV 4.10.9), independent of the green (on the AMS master in "
           "the TSAC, EV 4.10.6); drawing"), drawing=True, mass_g=45.0)
    items += _flange_item(D, RB, (1530.0, 1566.0), (4.0, 38.0), 14.0,
                          zf, [(1534.0, 21.0, "M4"), (1562.0, 21.0, "M4")],
                          look=SH.GREEN)
    # the logger's TS+ sense fuse: 1 A 1000 V DC in an in-line holder
    SF = "Data logger sense fuse (Littelfuse SPXV001.T in an in-line holder)"
    D.part(SF, "plastic_black", bought(
        "Littelfuse", "SPXV001.T (1 A, 1500 V DC, 10 x 85) in its LFPXV001 "
        "holder", 20.0, "https://www.littelfuse.com/ (SPXV-S datasheet "
        "rev 111022, vendor/littelfuse_spxv/)", "EV 4.6.5: the sense "
        "line's protection a fuse. Littelfuse's datasheet: the SPXV is "
        "dia 10.31 x 84.65 (1500 V DC; the 10 x 38 1000 V DC fuse is the "
        "SPF, 0SPF001.T); the holder LFPXV001. DRAWN STILL as a 20 x 56 x "
        "15 envelope: the fuse alone is 85 long", verified=False),
        mass_g=20.0)
    items += _flange_item(D, SF, (1384.0, 1400.0), (-60.0, -20.0), 12.0,
                          zf, [(1392.0, -56.0, "M4"), (1392.0, -24.0, "M4")])
    # the logger: on its two Dual Lock strips, nothing else (DL spec 2)
    dx, dy, dz = DL["size"]
    D.part(DL_PART, "aluminum_6061_t6", bought(
        "Formula Student Germany (officials)", "Data Logger (FSG DL; "
        "Isabellenhuette IVT-500-U3-TOI-CAN2-12 inside), provided at the "
        "event", DL["mass_g"], "https://www.formulastudent.de/rules",
        DL["source"] + "; the volume kept for it, the mass carried as it "
        "is weighed with the car"), mass_g=DL["mass_g"])
    xd0, yd0 = 1464.0, -102.0
    D.body(DL_PART, dict(box("logger housing", (xd0, xd0 + dx),
                             (yd0, yd0 + dy), (zf + 2.0, zf + 2.0 + dz)),
                         look=SH.ANOD_BLACK))
    D.body(DL_PART, dict(box("Dual Lock strips", (xd0 + 10.0, xd0 + dx - 10.0),
                             (yd0 + 15.0, yd0 + dy - 15.0), (zf, zf + 2.0)),
                         look=SH.BLACK))
    # its TS- busbars on its front (-x) face
    for k, yb in enumerate((yd0 + 20.0, yd0 + 70.0)):
        D.body(DL_PART, dict(box(f"busbar {k + 1}", (xd0 - 10.0, xd0),
                                 (yb - 8.0, yb + 8.0),
                                 (zf + 40.0, zf + 43.0)), look=SH.COPPER))
    D.joint("bond", (DL_PART, (xd0 + 50.0, yd0 + 50.0, zf), "plane", None,
                     (0, 0, -1)),
            (JB_BOX, (xd0 + 50.0, yd0 + 50.0, zf), "plane", None, (0, 0, 1)),
            "the data logger on its Dual Lock strips (its only fixing)")
    # --- the box's mounts: tabs on the V's front legs, spacers through the
    # TS cover, M6 from inside the box
    import susp_hardware as HW
    TB = JB_TAB
    D.part(TB, "steel", made("sheet", "4 mm steel, laser-cut, welded to "
           "the bolted V"), sheet={"material": "steel", "gauge": "4mm"})
    SP = "Spacer 12 (TS junction box)"
    D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar 12 mm, drilled "
           "6.6, cut to length; drawing"), drawing=True)
    mounts = []
    for k, (mname, (hx, hy)) in enumerate(MOUNTS):
        P = np.array([hx, hy, 0.0])
        base, u, b, n, r = SY.frame_of(g, mname, (hx, hy, 350.0),
                                       (0, 0, 1))
        P[2] = float(base[2])
        ha, hb = float((P - base) @ u), float((P - base) @ b)
        # the first tab also takes the box's ground strap: a second hole
        # along the tube
        hole_a = (ha,) if k else (ha, ha + 26.0)
        m = SY.tab(D, g, TB, mname, (hx, hy, base[2]), (0, 0, 1), [hb],
                   hole_a=hole_a, t=4.0, size="M6",
                   name=f"junction box tab {k + 1}", drilled=False)
        hp = m["holes"][0]
        gap = z0 - float(hp[2])
        if gap < 0.5:
            raise SystemExit(f"junction box tab {k + 1}: the tab's top is "
                             f"{-gap:.1f} mm over the box's floor")
        D.body(SP, cyl(f"spacer {k + 1}", (hp[0], hp[1], hp[2]),
                       (hp[0], hp[1], z0), 6.0))
        D.pattern("group", {
            "name": f"TS junction box mount {k + 1}",
            "owner": JB_BOX,
            "between": [(SP, "normal", gap + 0.5)],
            "mate": TB,
            "origin": (float(hp[0]), float(hp[1]), z0),
            "z": (0.0, 0.0, -1.0),
            "x": (1.0, 0.0, 0.0),
            "points": [(0.0, 0.0)],
            "size": "M6",
            "std": "iso4762",
            "nut_std": HW.lock_nut("M6")[0],
            "washer_under_nut": True,
            "owner_depth": ft + 0.5,
            "mate_depth": gap + m["t"] + 0.5,
            "head": "owner",
        })
        mounts.append({"tab": m, "hole": [float(v) for v in hp],
                       "spacer_mm": round(gap, 1)})
    floor_holes += items
    # --- the box's bodies: floor, walls, the top flange ---------------------
    D.body(JB_BOX, plate("floor", (x0, y0, z0), (1, 0, 0), (0, 1, 0),
                         rect(0, x1 - x0, 0, y1 - y0), ft,
                         [(hx - x0, hy - y0, dd) for hx, hy, dd in
                          floor_holes]))
    D.body(JB_BOX, plate("wall front", (x0, y0, zf), (0, 1, 0), (0, 0, 1),
                         rect(0, y1 - y0, 0, zt - zf), wt,
                         [(GLANDS[k][0] - y0, GLANDS[k][1] - zf,
                           GLAND_D[GLAND_M[k]]) for k in WALL_GLANDS]))
    D.body(JB_BOX, box("wall rear", (x1 - wt, x1), (y0, y1), (zf, zt)))
    D.body(JB_BOX, box("wall left", (x0 + wt, x1 - wt), (y1 - wt, y1),
                       (zf, zt)))
    # the right wall carries the box's LV connector (JB_LV)
    lvx, lvz = JB_LV["x"], JB_LV["z"]
    D.body(JB_BOX, plate("wall right", (x0 + wt, y0 + wt, zf), (1, 0, 0),
                         (0, 0, 1), rect(0, x1 - x0 - 2 * wt, 0, zt - zf),
                         wt, [(lvx - x0 - wt, lvz - zf, JB_LV["hole"])]
                         + [(lvx + sx - x0 - wt, lvz + 14.0 - zf, HOLE["M4"])
                            for sx in (-11.0, 11.0)]))
    fl_t, fl_w = JB["flange"]
    lid_screws = [(x, s * (y1 - wt - fl_w / 2.0)) for s in (1, -1)
                  for x in (x0 + 20.0, (x0 + x1) / 2.0, x1 - 20.0)]
    lid_screws += [(x0 + wt + fl_w / 2.0, 0.0), (x1 - wt - fl_w / 2.0, 0.0)]
    for nm, xs, ys in (
            ("flange left", (x0 + wt, x1 - wt), (y1 - wt - fl_w, y1 - wt)),
            ("flange right", (x0 + wt, x1 - wt), (y0 + wt, y0 + wt + fl_w)),
            ("flange front", (x0 + wt, x0 + wt + fl_w),
             (y0 + wt + fl_w, y1 - wt - fl_w)),
            ("flange rear", (x1 - wt - fl_w, x1 - wt),
             (y0 + wt + fl_w, y1 - wt - fl_w))):
        # (each screw's rivnut in a 7 mm hole: below)
        hs = [(a - xs[0], b_ - ys[0], RIVNUT["od"]) for a, b_ in lid_screws
              if xs[0] < a < xs[1] and ys[0] < b_ < ys[1]]
        D.body(JB_BOX, plate(nm, (xs[0], ys[0], zt - fl_t), (1, 0, 0),
                             (0, 1, 0), rect(0, xs[1] - xs[0], 0,
                                             ys[1] - ys[0]), fl_t, hs))
    # the lid's rivnuts (closed-end M5): each a barrel through the
    # flange's hole and on under it, its thread blind from the top
    for k, (a, b_) in enumerate(lid_screws):
        L_ = RIVNUT["l"]
        D.body(JB_BOX, SH.rplate(f"lid rivnut {k + 1}",
                                 (a - RIVNUT["od"] / 2.0,
                                  b_ - RIVNUT["od"] / 2.0, zt - L_),
                                 (1, 0, 0), (0, 1, 0),
                                 rect(0, RIVNUT["od"], 0, RIVNUT["od"]), L_,
                                 RIVNUT["od"] / 2.0 - 0.01,
                                 taps=[(RIVNUT["od"] / 2.0, RIVNUT["od"] / 2.0,
                                        "M5", RIVNUT["thread"])],
                                 look=SH.ZINC))
    # --- the lid with the HVD receptacle's opening -------------------------
    fx, fy = HVD["flange"]
    hx_, hy_ = HVD["holes"]
    cx, cy = REC_C
    rec_holes = [(cx + sx * hx_ / 2.0, cy + sy * hy_ / 2.0) for sx in (-1, 1)
                 for sy in (-1, 1)]
    body_w, body_d = 72.0, 56.0          # the receptacle's body behind its
    #                                      flange (ESTIMATED inside the 83 x
    #                                      60 hole pattern)
    lid_holes = [(a - x0, b_ - y0, HOLE["M5"]) for a, b_ in lid_screws]
    lid_holes += [(a - x0, b_ - y0, HOLE["M4"]) for a, b_ in rec_holes]
    op = (cx - x0, cy - y0, 0.0,
          [(cx - x0 + a, cy - y0 + b) for a, b in
           ((-body_w / 2 - 1.0, -body_d / 2 - 1.0),
            (body_w / 2 + 1.0, -body_d / 2 - 1.0),
            (body_w / 2 + 1.0, body_d / 2 + 1.0),
            (-body_w / 2 - 1.0, body_d / 2 + 1.0))])
    D.body(JB_LID, plate("lid", (x0, y0, zt), (1, 0, 0), (0, 1, 0),
                         rect(0, x1 - x0, 0, y1 - y0), JB["lid"],
                         lid_holes + [op]))
    zl = zt + JB["lid"]
    for a, b_ in lid_screws:
        D.bolt((a, b_, zl), (0, 0, -1), JB["lid"] + fl_t, nut=False,
               std="iso7380", length=10, why="junction box lid into the "
               "flange's rivnuts")
    # the receptacle: its flange on the lid (with its 1.5 mm gasket), its
    # body through the opening, its two M6 studs under it
    D.part(HVD_REC, "plastic_white", bought(
        "Amphenol PCD", "Excel|Mate MINI MSD F 000 F (receptacle, front "
        "mounted, no fuse)", 180.0, None, HVD["source"] + "; flange 102 x "
        "75, body 45.65 behind it, M6 studs 31 (p. 16); mass ESTIMATED"),
        mass_g=180.0)
    D.body(HVD_REC, SH.rplate("flange", (cx - fx / 2.0, cy - fy / 2.0, zl),
                              (1, 0, 0), (0, 1, 0), rect(0, fx, 0, fy), 5.5,
                              6.0, holes=[(a - cx + fx / 2.0,
                                           b_ - cy + fy / 2.0, HOLE["M4"])
                                          for a, b_ in rec_holes],
                              look=SH.ORANGE))
    zb = zl - HVD["body_depth"] + 5.5
    D.body(HVD_REC, SH.rplate("body", (cx - body_w / 2.0, cy - body_d / 2.0,
                                       zb), (1, 0, 0), (0, 1, 0),
                              rect(0, body_w, 0, body_d), zl - zb, 5.0,
                              look=SH.ORANGE))
    studs = []
    for k, sx in enumerate((-15.0, 15.0)):
        s0 = (cx + sx, cy, zb)
        D.body(HVD_REC, dict(cyl(f"stud {k + 1}", (cx + sx, cy, zb - 31.0),
                                 s0, 3.0), look=SH.COPPER))
        studs.append(s0)
    for a, b_ in rec_holes:
        D.bolt((a, b_, zl + 5.5), (0, 0, -1), 5.5 + JB["lid"], size="M4",
               why="HVD receptacle on the junction box's lid")
    # the plug: its body on the receptacle, the lever's bow over it
    px, py, ph = HVD["plug"]
    D.part(HVD_PLUG, "plastic_white", bought(
        "Amphenol PCD", "Excel|Mate MINI MSD M 000 (plug, shunt, no fuse)",
        220.0, None, HVD["source"] + "; plug 91 x 47.9 x 73.5 (p. 16), "
        "mass ESTIMATED; its dummy (EV 4.8.3) is the dust cap C270006809, "
        "carried on the push bar (the push bar is equipment, "
        "fs-coverage A9)"), mass_g=220.0)
    zp = zl + 5.5
    D.body(HVD_PLUG, SH.rplate("body", (cx - px / 2.0 + 4.0, cy - py / 2.0,
                                        zp), (1, 0, 0), (0, 1, 0),
                               rect(0, px - 8.0, 0, py), 44.0, 6.0,
                               look=SH.ORANGE))
    D.body(HVD_PLUG, SH.rplate("lever", (cx - px / 2.0, cy - py / 2.0 - 1.0,
                                         zp + 44.0), (1, 0, 0), (0, 1, 0),
                               rect(0, px, 0, py + 2.0), ph - 44.0 - 6.0,
                               8.0, holes=[(px / 2.0, py / 2.0 + 1.0, 0.0,
                                            SH.circle_poly(15.0, 24, (
                                                px / 2.0, py / 2.0 + 1.0)))],
                               look=SH.BLACK))
    D.joint("clip", (HVD_PLUG, (cx, cy, zp), "plane", None, (0, 0, -1)),
            (HVD_REC, (cx, cy, zp), "plane", None, (0, 0, 1)),
            "the HVD plug latched on its receptacle (its lever, HVIL)")
    # --- the glands: a hex nut inside, its dome under the floor ------------
    GL = "Cable gland (TS, nickel-plated brass)"
    D.part(GL, "aluminum_6061_t6", bought(
        "Lapp", "SKINTOP MS-M BRUSH (EMC) M20 x 1.5 (53112507) and, for "
        "the M12s, SKINTOP MS-M M12 x 1.5 (53112000: the BRUSH starts at "
        "M16), with lock nuts", 6 * 15.0, "https://products.lappgroup."
        "com/ (DB53112680, vendor/lapp_skintop_ms_m_brush/)",
        "Lapp's data sheets: M20 BRUSH AF 24 (26.4 over corners), 33 "
        "overall, 8 of thread, clamps 7-13; M12 MS-M AF 16, 26.5 overall, "
        "6.5 of thread, clamps 3.5-7; the domes' diameters and the masses "
        "not given (15 g each ESTIMATED)", verified=False), mass_g=90.0)
    ends = {}
    for k, (ga, gb) in GLANDS.items():
        mm = GLAND_M[k]
        dm = GLAND_D[mm]
        af = GLAND_AF[mm]
        if k in WALL_GLANDS:           # in the front wall, out along -x
            inner = np.array([x0 + wt, ga, gb])
            outer = np.array([x0, ga, gb])
            out_d = np.array([-1.0, 0.0, 0.0])
            nu = (0.0, 1.0, 0.0)
        else:                          # in the floor, out downward
            inner = np.array([ga, gb, zf])
            outer = np.array([ga, gb, z0])
            out_d = np.array([0.0, 0.0, -1.0])
            nu = (1.0, 0.0, 0.0)
        D.body(GL, {"k": "plate", "name": f"{k} nut",
                    "o": [float(v) for v in inner], "u": list(nu),
                    "n": [float(v) for v in -out_d],
                    "poly": SH.hexagon(af), "t": 4.0,
                    "holes": [(0.0, 0.0, dm - 3.0)], "loops": [],
                    "look": SH.ZINC})
        L = 22.0 if mm == "M20" else 16.0
        D.body(GL, SH.rev(f"{k} dome", outer, out_d,
                          [(dm / 2.0 - 3.0, 0.0), (af / 2.0, 0.0),
                           (af / 2.0, 6.0, 1.0), (dm / 2.0, 10.0),
                           (dm / 2.0 - 2.0, L), (dm / 2.0 - 3.0, L)],
                          look=SH.ZINC))
        # its seal, closed on the cable at the dome's mouth: what holds the
        # cable (EV 4.5.8), and the face the cable's joint is on. Without
        # it the mouth stood 2 mm clear of the cable and the joint held
        # nothing.
        cable_od = TSMP_OD if k.startswith("TSMP") else \
            SY.SC.CABLE["hv_dc_16"]["od_mm"]
        D.body(GL, {"k": "plate", "name": f"{k} seal",
                    "o": [float(v) for v in outer + out_d * (L - 1.5)],
                    "u": list(nu), "n": [float(v) for v in out_d],
                    "poly": SH.circle_poly(dm / 2.0 - 3.0), "t": 1.5,
                    "holes": [(0.0, 0.0, cable_od)], "loops": [],
                    "look": SH.BLACK})
        D.joint("clamp", (GL, tuple(inner), "plane", None, tuple(out_d)),
                (JB_BOX, tuple(inner), "plane", None, tuple(-out_d)),
                f"the {k} gland's lock nut on the box")
        ends[k] = {"p": tuple(float(v) for v in outer + out_d * L),
                   "d": tuple(float(v) for v in out_d), "bore": dm - 3.0}
    # --- the LV side (fs-coverage cov2): a sealed 12-way Deutsch
    # receptacle in the right wall, its mating plug with a 90 deg
    # backshell (the loom leaves it toward the master switches' junction:
    # fs_loom). Through it: the HVD's interlock in the shutdown circuit
    # (EV 4.8.5), the discharge relay's coil (held by the SDC, EV 4.9.2),
    # the logger's supply and CAN (EV 4.6), the red TSAL board's supply
    # and its line to the lamp (EV 4.10.9: hard-wired), the BSPD current
    # sensor's lead (its pigtail through a grommet in the floor)
    LVC = JB_LV["part"]
    D.part(LVC, "plastic_black", bought(
        "TE Connectivity (Deutsch)", "DT04-12PA-L012 (flange receptacle) "
        "+ DT06-12SA plug + 1011-248-1205 90 deg backshell", 45.0,
        "https://www.te.com/", "the TSAC's LV connector's family; the "
        "flange 30 x 36 ESTIMATED from Deutsch's drawing"), mass_g=45.0)
    cy = y0
    D.body(LVC, SH.rplate("flange", (lvx - 15.0, cy, lvz - 18.0),
                          (1, 0, 0), (0, 0, 1), rect(0, 30.0, 0, 36.0), 2.5,
                          3.0, holes=[(15.0 + sx, 32.0, HOLE["M4"])
                                      for sx in (-11.0, 11.0)],
                          look=SH.BLACK))
    D.body(LVC, SH.rplate("receptacle body", (lvx - 10.5, cy + wt,
                                              lvz - 9.0), (0, 0, 1),
                          (1, 0, 0), rect(0, 18.0, 0, 21.0), 16.0, 2.0,
                          look=SH.BLACK))
    for b_ in SH.rect_connector("plug", (lvx, cy - 2.5, lvz), (0, -1, 0),
                                26.0, 20.0, 34.0, up=(0, 0, 1)):
        D.body(LVC, b_)
    for sx in (-11.0, 11.0):
        D.bolt((lvx + sx, cy - 2.5, lvz + 14.0), (0, 1, 0), 2.5 + wt,
               size="M4", why="the box's LV receptacle on its right wall")
    # (its 90 deg backshell turned forward: the loom leaves it toward the
    # master switches' junction, 34 mm out from the wall and 16 ahead of
    # the plug's axis: fs_loom's TSAC_BACKSHELL, Deutsch 1011-248-1205)
    info["jb_lv"] = {"end": [lvx - 16.0, cy - 2.5 - 34.0, lvz],
                     "dir": [-1.0, 0.0, 0.0]}
    # what passes the TS cover under the box (the bodywork opens round
    # it: fs_systems.write_bodywork_snapshot): the four DC glands and
    # their cables, the three spacers
    D._hv_passes = [{"name": f"TS junction box gland {k}",
                     "points": [[ga, gb, 320.0], [ga, gb, z0]],
                     "r": GLAND_AF[GLAND_M[k]] / 2.0 + 1.0, "mirror": False}
                    for k, (ga, gb) in GLANDS.items()
                    if k not in WALL_GLANDS]
    for k, m_ in enumerate(mounts):
        t_ = m_["tab"]
        far = max(t_["holes"], key=lambda h: float(np.linalg.norm(
            np.asarray(h) - t_["o"])))
        u_ = np.asarray(t_["u"], float)
        D._hv_passes.append({
            "name": f"TS junction box tab {k + 1}",
            "points": [[float(v) for v in np.asarray(t_["base"]) - 14.0 *
                        u_ - 6.0 * np.asarray(t_["b"])],
                       [float(v) for v in np.asarray(far) + 12.0 * u_ +
                        8.0 * np.asarray(t_["b"])]],
            "r": 36.0, "mirror": False})
        D._hv_passes.append({
            "name": f"TS junction box spacer {k + 1}",
            "points": [[m_["hole"][0], m_["hole"][1], 320.0],
                       [m_["hole"][0], m_["hole"][1], z0]],
            "r": 9.0, "mirror": False})
    info["junction_box"] = {
        "x": [x0, x1], "y": [y0, y1], "z": [z0, zl], "studs":
        [list(map(float, s)) for s in studs], "glands": ends,
        "mounts": mounts, "lid_top": zl,
        "hvd_plug": {"x": [cx - px / 2.0, cx + px / 2.0],
                     "y": [cy - py / 2.0, cy + py / 2.0],
                     "z": [zp, zp + ph - 6.0]},
        "hvd_receptacle": {"x": [cx - fx / 2.0, cx + fx / 2.0],
                           "y": [cy - fy / 2.0, cy + fy / 2.0],
                           "z": [zb - 31.0, zl + 5.5]},
        "logger": {"x": [xd0, xd0 + dx], "y": [yd0, yd0 + dy],
                   "z": [zf, zf + 2.0 + dz]},
        "inside_not_modelled": "the box's busbars and its internal wiring "
        "(the HVD's studs to the DC+ glands' lugs, the logger's busbars to "
        "the DC- glands', the TSMP resistors and the discharge path to "
        "the HVD's inverter-side stud and the logger's inverter-side "
        "busbar)"}
    return ends


# ---------------------------------------------------------------------------
# the HV DC runs: the TSAC's plug, up to the junction box and back down to
# the inverters (fs_systems.harness calls it)
# ---------------------------------------------------------------------------
DC_PART = "HV DC cables (Coroplast 9-2611 16 mm2)"


def dc_runs(D, hx0, hy, hz, ends, x_inv_term, e_x1):
    """Four runs: DC+ from the TSAC's plug to the HVD and on to the
    inverters, DC- from the plug to the logger and on. Returns the runs'
    polylines by name. The inverter end is as before: through the
    firewall at y 225 and the enclosure's rear wall at yw."""
    C = SY.SC.CABLE
    od = C["hv_dc_16"]["od_mm"]
    src = bought("Coroplast", "9-2611 (FHLR2GCB2G 16 mm2, orange, "
                 "shielded)", None, None, "OD 10.2 (Coroflex TI 9-2611 / "
                 "16 mm2); kg/m ESTIMATED (Coroplast gives none)")
    out = {}
    GL = "Cable gland (TS, nickel-plated brass)"
    # each run's levels: the two runs in over the TSAC's lid above the two
    # out, each pair 16 mm apart (a 10.2 cable, 5.8 between); the outs
    # down in front of the TSAC (x 1188: between the firewall and the
    # TSAC's lid flange) and through the firewall at y 210 / 240
    for k, pol in enumerate("+-"):
        z = hz + (-14.0, 14.0)[k]
        px = hx0 + 20.0 + 20.0 * k
        xr = 1316.0 - 20.0 * k        # where it climbs, outside the left
        #                               wall, inboard of the rear bay's
        #                               first diagonal
        zr = 300.0 + 16.0 * k         # its level over the TSAC's lid
        gi = np.array(ends[f"DC{pol} in"]["p"], float)
        go = np.array(ends[f"DC{pol} out"]["p"], float)
        yw = 178.0 - 12.0 * k
        pin = [(px, hy + 22.0, z), (px, hy + 30.0, z),
               (px + 14.0, 262.0, z), (xr - 14.0, 262.0, z),
               (xr, 262.0, z + 20.0), (xr, 262.0, zr - 30.0),
               (xr + 20.0, 236.0, zr), (gi[0] - 30.0, gi[1] + 60.0, zr),
               (gi[0], gi[1], zr + 20.0), tuple(gi)]
        nm_in = f"HV DC{pol} (TSAC to {'HVD' if pol == '+' else 'logger'})"
        D.route(nm_in, "hv", pin, od, part=DC_PART, mirror=False,
                source=src, material="copper", kg_m=C["hv_dc_16"]["kg_m"],
                bend_r=8.0)
        # out: down from the box under the runs in, forward over the lid
        # outboard of the fans' inlets, down in front of the TSAC, through
        # the firewall, into the enclosure's rear wall
        yo = 186.0 - 16.0 * k       # DC+ the outer, over DC-
        zo = 282.0 - 16.0 * k
        yf = 240.0 - 30.0 * k
        pout = [tuple(go), (go[0], go[1], zo + 22.0),
                (go[0] - 22.0, go[1] + 22.0, zo),
                (1300.0, yo, zo), (1190.0, yo, zo),
                (1188.0, yo + 12.0, zo - 30.0), (1188.0, yf, z + 50.0),
                (1188.0, yf, z), (1160.0, yf, z),
                (e_x1 + 8.0, yw, z), (x_inv_term, yw, z)]
        nm_out = f"HV DC{pol} ({'HVD' if pol == '+' else 'logger'} to the " \
            "inverters)"
        D.route(nm_out, "hv", pout, od, part=DC_PART, mirror=False,
                source=src, material="copper", kg_m=C["hv_dc_16"]["kg_m"],
                bend_r=8.0)
        D._enc_wall_holes["rear"].append((yw, z, od + 2.0))
        for nm, end in ((nm_in, pin[-1]), (nm_out, pout[0])):
            D.joint("clamp", (DC_PART, end, "plane", None, None),
                    (GL, end, "plane", None, None),
                    f"{nm} in its gland (EV 4.5.8: held at the end)")
        D.joint("clamp", (DC_PART, pout[-1], "plane", None, None),
                ("AMK 2WD inverter", pout[-1], "plane", None, (1, 0, 0)),
                f"HV DC{pol} on the inverter's DC terminal (lug)")
        out[nm_in], out[nm_out] = pin, pout
    return out


# ---------------------------------------------------------------------------
# the TSMP leads (EV 4.7.2: TS wiring, orange, from the DC link side of the
# junction box to the measuring points beside the master switches)
# ---------------------------------------------------------------------------
TSMP_PART = "TSMP leads (LAPP OLFLEX HV EV T6 1x2.5, orange)"


def tsmp_leads(D, ends, sockets):
    """Two leads from the box's TSMP glands in its front wall, over the
    TS cover (inside the RPE) to the sockets' backs on the master switch
    panel."""
    od = TSMP_OD
    src = bought("LAPP", "OLFLEX HV EV T6 FHLR2GCB2G 1x2.5 mm2, screened, "
                 "orange", None, "https://lappmobility.lappgroup.com/",
                 "OD ESTIMATED 4.8 from the series (1x4 is 5.4)",
                 verified=False)
    out = {}
    for k, nm in enumerate(("TSMP+", "TSMP-")):
        g0 = np.array(ends[nm]["p"], float)
        s = np.array(sockets[("TSMP +", "TSMP -")[k]], float)
        # (TS- from the outer gland peels off to its socket first, TS+
        # runs on inboard of it to the forward one: they never cross)
        pts = [tuple(g0), (g0[0] - 12.0, g0[1], g0[2]),
               (1290.0 + 10.0 * k, -160.0 - 20.0 * k, 404.0 + 2.0 * k),
               (s[0] + 12.0 - 4.0 * k, s[1] + 21.0 - 8.0 * k, s[2] - 2.0),
               (s[0], s[1] + 8.0, s[2]), tuple(s)]
        D.route(f"TSMP lead {nm[-1]}", "hv", pts, od, part=TSMP_PART,
                mirror=False, source=src, material="copper", kg_m=0.045)
        D.joint("clamp", (TSMP_PART, pts[0], "plane", None, None),
                ("Cable gland (TS, nickel-plated brass)", pts[0], "plane",
                 None, None), f"TSMP lead {nm[-1]} in its gland")
        D.joint("clamp", (TSMP_PART, pts[-1], "plane", None, None),
                ("TS measuring point socket (4 mm, shrouded)", pts[-1],
                 "plane", None, None),
                f"TSMP lead {nm[-1]} on its socket's terminal (soldered "
                "and sleeved, EV 4.7.7)")
        out[f"TSMP lead {nm[-1]}"] = pts
    return out


# ---------------------------------------------------------------------------
# the RPE (T 1.1.16) and the lines of sight (T 4.8.2)
# ---------------------------------------------------------------------------
def rpe_planes(g):
    """The rollover protection envelope as the convex hull of the primary
    structure's centrelines (every member but the free ones), each face a
    plane (n, d) with n outward; a point is inside when n.p - d <= the
    tubes' radius for every face (their outer surfaces). The hull covers
    the rule's planes from the main hoop's top to the front hoop's and to
    the rearmost structure, and fills the concave parts (T 1.1.16's
    'additional planes')."""
    P = []
    for m in g.members:
        if m.get("role") == "free":
            continue
        P += [np.asarray(p, float) for p in m["points"]]
    # (a hull's vertices are the segments' ends: no point inside a
    # straight is ever one)
    P = np.unique(np.round(np.array(P), 1), axis=0)
    import itertools
    idx = np.array(list(itertools.combinations(range(len(P)), 3)))
    faces = []
    for ch in np.array_split(idx, max(1, len(idx) // 50000)):
        A_, B_, C_ = P[ch[:, 0]], P[ch[:, 1]], P[ch[:, 2]]
        N = np.cross(B_ - A_, C_ - A_)
        L = np.linalg.norm(N, axis=1)
        good = L > 1e-6
        N, A_ = N[good] / L[good][:, None], A_[good]
        d = np.einsum("ij,ij->i", N, A_)
        S = P @ N.T - d                  # every point against every plane
        up = S.max(axis=0) <= 0.05
        dn = S.min(axis=0) >= -0.05
        for n_, d_ in zip(N[up], d[up]):
            faces.append((n_, float(d_)))
        for n_, d_ in zip(N[dn], d[dn]):
            faces.append((-n_, -float(d_)))
    # (each face found once per triple of its vertices: duplicates are
    # harmless to the containment test)
    return faces


def rpe_contains(faces, pts, r=12.7):
    """Each point's worst excess over the hull (mm, <= 0 inside)."""
    pts = np.atleast_2d(np.asarray(pts, float))
    N = np.array([f[0] for f in faces])
    Dd = np.array([f[1] for f in faces])
    return (pts @ N.T - Dd).max(axis=1) - r


def driver_samples(g, st):
    """The tallest driver's body as points (T 4.8.2: below a plane 100 mm
    over the helmet's bottom): Percy's trunk, head, legs and arms as the
    car's Driver part is built (fs_car.build_driver)."""
    import fs_car as FC
    import fs_controls as C
    import fs_spec as S
    L = g.lay
    hip, sh, head, pedal, W = FC.driver_points(L, st)
    p = C.percy()
    z_cut = p["head"][1] - p["r_head"] + C.FIREWALL_ABOVE_HELMET
    rods = [(hip, sh, 100.0), (sh, head + np.array([0, 0, -140.0]), 55.0)]
    reach = np.linalg.norm(pedal - hip)
    for sgn in (1.0, -1.0):
        dy = np.array([0.0, sgn * 95.0, 0.0])
        h = hip + dy
        ball = pedal + dy + np.array([30.0, 0.0, 0.0])
        lt = ls = reach / 2.0 + 12.0
        knee = FC._knee(h, ball, lt, ls, np.array([0, 0, 1.0]))
        rods += [(h, knee, 72.0), (knee, ball + np.array([20.0, 0, -40.0]),
                                   48.0),
                 (ball + np.array([45.0, 0, -95.0]),
                  ball + np.array([-20.0, 0, 70.0]), 38.0)]
        s = sh + np.array([0.0, sgn * 175.0, 0.0])
        grip = W + np.array([0.0, sgn * (S.WHEEL_DIAMETER_MM / 2 - 5.0),
                             0.0]) + np.array([40.0, 0, 0])
        elbow = FC._knee(s, grip, 290.0, 280.0, np.array([0, sgn, -1.0]))
        rods += [(s, elbow, 45.0), (elbow, grip, 37.0)]
    out = []
    for a, b, r in rods:
        a, b = np.asarray(a, float), np.asarray(b, float)
        w = unit(b - a)
        e1 = SH.any_perp(w)
        e2 = np.cross(w, e1)
        for t in np.linspace(0.0, 1.0, 7):
            c = a + t * (b - a)
            for k in range(8):
                ang = 2 * math.pi * k / 8
                out.append(c + r * (math.cos(ang) * e1 + math.sin(ang) * e2))
    for k in range(24):              # the helmet's lower half
        for j in range(1, 4):
            el = -math.pi / 2 * j / 4
            ang = 2 * math.pi * k / 24
            out.append(head + 150.0 * np.array([
                math.cos(el) * math.cos(ang), math.cos(el) * math.sin(ang),
                math.sin(el)]))
    P = np.array(out)
    return P[P[:, 2] <= z_cut], z_cut


def _seg_poly_hits(S, Q, o, u, v, poly):
    """For segments S->Q (arrays), whether each crosses the planar polygon
    (o + a u + b v, poly in (a, b))."""
    n = np.cross(u, v)
    ds = (S - o) @ n
    dq = (Q - o) @ n
    cross = (ds * dq) < 0
    t = np.where(cross, ds / np.where(cross, ds - dq, 1.0), 0.0)
    X = S + t[:, None] * (Q - S)
    a = (X - o) @ u
    b = (X - o) @ v
    inside = np.zeros(len(S), bool)
    pa = np.array([p[0] for p in poly])
    pb = np.array([p[1] for p in poly])
    for i in range(len(poly)):
        a1, b1 = pa[i], pb[i]
        a2, b2 = pa[(i + 1) % len(poly)], pb[(i + 1) % len(poly)]
        c = ((b1 > b) != (b2 > b)) & (
            a < (a2 - a1) * (b - b1) / np.where(b2 != b1, b2 - b1, 1e-12)
            + a1)
        inside ^= c
    return cross & inside


def _seg_box_hits(S, Q, lo, hi):
    """Segments S->Q that pass through the box (slab test)."""
    d = Q - S
    t0 = np.zeros(len(S))
    t1 = np.ones(len(S))
    for k in range(3):
        dk = d[:, k]
        with np.errstate(divide="ignore", invalid="ignore"):
            a = (lo[k] - S[:, k]) / dk
            b = (hi[k] - S[:, k]) / dk
        par = np.abs(dk) < 1e-12
        outside = par & ((S[:, k] < lo[k]) | (S[:, k] > hi[k]))
        lo_t = np.where(par, -np.inf, np.minimum(a, b))
        hi_t = np.where(par, np.inf, np.maximum(a, b))
        t0 = np.maximum(t0, lo_t)
        t1 = np.minimum(t1, hi_t)
        t1 = np.where(outside, -1.0, t1)
    return t0 <= t1


def _samples(b, step=25.0):
    """Points over one body of the layout (its corners and along it)."""
    k = b["k"]
    if k == "box":
        xs, ys, zs = b["x"], b["y"], b["z"]
        return [np.array([x, y, z]) for x in np.linspace(*xs, 3)
                for y in np.linspace(*ys, 3) for z in np.linspace(*zs, 3)]
    if k in ("pipe", "cyl"):
        pts = b["pts"] if k == "pipe" else [b["a"], b["b"]]
        r = (b["od"] / 2.0) if k == "pipe" else b["r"]
        out = []
        for a, c in zip(pts, pts[1:]):
            a, c = np.asarray(a, float), np.asarray(c, float)
            n = max(2, int(np.linalg.norm(c - a) / step) + 1)
            w = unit(c - a) if np.linalg.norm(c - a) > 1e-9 else \
                np.array([1.0, 0, 0])
            e1 = SH.any_perp(w)
            e2 = np.cross(w, e1)
            for t in np.linspace(0.0, 1.0, n):
                q = a + t * (c - a)
                out += [q + r * e1, q - r * e1, q + r * e2, q - r * e2]
        return out
    if k == "plate":
        o, u, n = (np.asarray(b[x], float) for x in ("o", "u", "n"))
        v = np.cross(n, u)
        return [o + a * u + c * v + n * s for a, c in b["poly"]
                for s in (0.0, b["t"])]
    if k == "rev":
        a, w = np.asarray(b["a"], float), unit(b["w"])
        e1 = SH.any_perp(w)
        e2 = np.cross(w, e1)
        out = []
        for r, z, _ in b["prof"]:
            for ang in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                out.append(a + w * z + r * (math.cos(ang) * e1 +
                                            math.sin(ang) * e2))
        return out
    if k == "prism_xz":
        return [np.array([x, y, z]) for x, z in b["poly"] for y in b["y"]]
    return []


# the parts the firewall must cover (T 4.8.1: any TS component, the LV
# battery), by the layout's part name
TS_PARTS = ("AMK 2WD inverter", "HV DC cables", "Phase cables (LAPP",
            "HV connector plug", JB_BOX, JB_LID, HVD_REC, HVD_PLUG, DL_PART,
            "Discharge resistor", "Discharge relay", "TSMP resistor",
            "TSAL red detection board", "Data logger sense fuse",
            "Cable gland (TS", TSMP_PART, "TS measuring point socket",
            "LV battery cells", "LV battery case", "Motor lead gland",
            "BSPD current sensor")


def is_ts_part(name):
    return any(name.startswith(p) for p in TS_PARTS) and \
        "(frame weld-on)" not in name


def firewall_occluders(D, info):
    """The two-layer TS firewalls as (kind, geometry): the main firewall
    (its outline in the plane x_fw), the TS bay's lid and front plate,
    the front phase cables' duct segments and its footwell cover
    (solid boxes)."""
    fw = info["firewall"]
    x_fw = fw["x"]
    Dd = D if isinstance(D, dict) else {
        "enc": D._enc, "front_x": D._front["x"],
        "front_poly": D._front_poly,
        "duct_boxes": getattr(D, "_duct_boxes", []),
        "skirt": getattr(D, "_skirt", None)}
    occ = [("poly", np.array([x_fw, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]),
            np.array([0.0, 0.0, 1.0]), fw["outline"], "main firewall")]
    e = Dd["enc"]
    zt = SY.ENC["lid_z"]          # the lid's underside: the front plate's
    #                               top meets it there
    occ.append(("poly", np.array([0.0, 0.0, zt]), np.array([1.0, 0, 0]),
                np.array([0.0, 1.0, 0]),
                rect(e["x0"] - 3.0, x_fw, -262.0, 262.0), "TS bay lid"))
    # (the lid ends 2 mm short of the firewall's FR4, sealed to it: T
    # 4.8.6)
    # (its edge and the skirt's front end meet in the strip that seals the
    # skirt round the SIS diagonal: the plate's outline to the skirt)
    fp = [(float(np.sign(a)) * max(abs(a), 262.0 if Dd.get("skirt") and
                                   a > 0 else abs(a)), b)
          for a, b in Dd["front_poly"]]
    occ.append(("poly", np.array([Dd["front_x"], 0.0, 0.0]),
                np.array([0.0, 1.0, 0]), np.array([0.0, 0.0, 1.0]),
                fp, "TS bay front plate"))
    occ += list(Dd["duct_boxes"])
    sk = Dd.get("skirt")
    if sk:
        # (the SIS diagonal through its band, sealed round it: the main
        # firewall's tubes pass the same way, T 4.8.5)
        occ.append(("poly", np.array([0.0, sk["y"], 0.0]),
                    np.array([1.0, 0, 0]), np.array([0.0, 0, 1.0]),
                    rect(sk["x"][0], sk["x"][1], sk["z"][0], sk["z"][1]),
                    "TS bay side skirt"))
    return occ


def firewall_rays(D, g, info, rpe=None):
    """T 4.8.2 from every TS part: a straight line from any point of a TS
    part (or the LV battery) inside the RPE (T 4.8.9: outside it needs
    none) to any point of the driver below the plane 100 mm over the
    helmet's bottom must cross a two-layer firewall. Points inside the
    duct or its footwell cover are inside the firewall itself. Returns
    the lines that do not, by part."""
    faces = rpe if rpe is not None else rpe_planes(g)
    drv, z_cut = driver_samples(g, info["st"])
    occ = firewall_occluders(D, info)
    boxes = [(o[1], o[2], o[3]) for o in occ if o[0] == "obb"]
    by_part = {}
    total, missed = 0, 0
    src_all = []
    parts = D["parts"] if isinstance(D, dict) else D.parts
    routes = D["routes"] if isinstance(D, dict) else D.routes
    for p in parts.values():
        if not is_ts_part(p["name"]):
            continue
        hands = [1.0, -1.0] if p["mirror"] else [1.0]
        pts = []
        for b in p["bodies"]:
            pts += _samples(b)
        if not pts:
            continue
        P = np.array(pts)
        for s in hands:
            Ph = P * np.array([1.0, s, 1.0])
            inside = rpe_contains(faces, Ph) <= 0.0
            enclosed = np.zeros(len(Ph), bool)
            for c, R, hf in boxes:
                enclosed |= np.all(np.abs((Ph - c) @ R) <= hf + 0.1,
                                   axis=1)
            keep = inside & ~enclosed
            src_all.append((p["name"] + (" (R)" if s < 0 else ""),
                            Ph[keep], int((~inside).sum()),
                            int(enclosed.sum())))
    for r in routes:
        if r.get("app") and r["name"].startswith("Phase cables front"):
            pts = _samples({"k": "pipe", "pts": r["points"], "od": r["od"]})
            P = np.array(pts)
            for s in (1.0, -1.0):
                Ph = P * np.array([1.0, s, 1.0])
                inside = rpe_contains(faces, Ph) <= 0.0
                enclosed = np.zeros(len(Ph), bool)
                for c, R, hf in boxes:
                    enclosed |= np.all(np.abs((Ph - c) @ R) <= hf + 0.1,
                                       axis=1)
                keep = inside & ~enclosed
                src_all.append((r["name"] + (" (R)" if s < 0 else ""),
                                Ph[keep], int((~inside).sum()),
                                int(enclosed.sum())))
    # the TSAC: its container's faces toward the driver (front and top)
    import fs_accumulator as A
    xs = (A.XW0, A.XW1)
    ys = (-A.YL, A.YL)
    zs = (A.Z0, A.Z_TOP)
    T = [np.array([xs[0], y, z]) for y in np.linspace(*ys, 7)
         for z in np.linspace(*zs, 7)]
    T += [np.array([x, y, zs[1]]) for x in np.linspace(*xs, 7)
          for y in np.linspace(*ys, 7)]
    src_all.append(("TSAC", np.array(T), 0, 0))
    for name, S0, n_out, n_enc in src_all:
        if not len(S0):
            by_part[name] = {"points": 0, "outside_rpe": n_out,
                             "enclosed": n_enc, "missed": 0}
            continue
        S = np.repeat(S0, len(drv), axis=0)
        Q = np.tile(drv, (len(S0), 1))
        blocked = np.zeros(len(S), bool)
        for o in occ:
            if o[0] == "poly":
                blocked |= _seg_poly_hits(S, Q, o[1], o[2], o[3], o[4])
            else:
                c, R, hf = o[1], o[2], o[3]
                blocked |= _seg_box_hits((S - c) @ R, (Q - c) @ R, -hf, hf)
        m = int((~blocked).sum())
        total += len(S)
        missed += m
        row = {"points": len(S0), "outside_rpe": n_out, "enclosed": n_enc,
               "rays": len(S), "missed": m}
        if m:
            bad = S[~blocked]
            row["worst_source"] = [round(float(v), 1) for v in bad[
                np.argmax(bad[:, 2])]]
        by_part[name] = row
    return {"rays": total, "missed": missed, "driver_points": len(drv),
            "driver_cut_z": round(z_cut, 1), "by_part": by_part,
            "occluders": [o[-1] for o in occ],
            "how": "generator rays from points on every TS part's bodies "
            "(and the LV battery, the TSAC's front and top) inside the RPE "
            "to points on the driver's segments below the cut, against the "
            "main firewall's outline, the TS bay's lid and front plate, "
            "the front duct and its footwell cover; a part outside the RPE "
            "needs none (T 4.8.9)"}


def hvd_checks(g, info, faces=None):
    """EV 4.8.1: the HVD above 350 mm, the whole device inside the RPE
    (EV 4.4.1: 'Part is the whole device such as the complete HVD'), and
    reached from outside with the bodywork on: rays from a hemisphere of
    hand positions 500 mm over the plug's lever to its top, against the
    frame's tubes (the bodywork is all under the TS cover's plane, under
    the box), and the plug's lift path 100 mm straight up clear of the
    tubes."""
    faces = faces if faces is not None else rpe_planes(g)
    jb = info["junction_box"]
    pl, rc = jb["hvd_plug"], jb["hvd_receptacle"]

    def corners(b):
        return np.array([[x, y, z] for x in b["x"] for y in b["y"]
                         for z in b["z"]])
    allc = np.vstack([corners(pl), corners(rc), corners(jb)])
    excess = float(rpe_contains(faces, allc).max())
    low = min(pl["z"][0], rc["z"][0])
    top = np.array([(pl["x"][0] + pl["x"][1]) / 2.0,
                    (pl["y"][0] + pl["y"][1]) / 2.0, pl["z"][1]])
    segs = [(np.array(m["points"][i], float),
             np.array(m["points"][i + 1], float), m["od"] / 2.0, m["name"])
            for m in g.members for i in range(len(m["points"]) - 1)]

    def hit(p, q, a, b, rr):
        u, v, w = q - p, b - a, p - a
        A_, B, Cc, Dd, E = u @ u, u @ v, v @ v, u @ w, v @ w
        den = A_ * Cc - B * B
        sN = (B * E - Cc * Dd) / den if den > 1e-9 else 0.0
        sN = min(max(sN, 0.0), 1.0)
        tN = (B * sN + E) / Cc if Cc > 1e-9 else 0.0
        tN = min(max(tN, 0.0), 1.0)
        sN = min(max((tN * B - Dd) / A_, 0.0), 1.0) if A_ > 1e-9 else 0.0
        return float(np.linalg.norm(w + sN * u - tN * v)) < rr
    n_ok, n_all, by = 0, 0, {}
    for el in (15, 30, 45, 60, 75, 90):
        for az in range(0, 360, 30):
            if el == 90 and az:
                continue
            e, a = math.radians(el), math.radians(az)
            hand = top + 500.0 * np.array([math.cos(e) * math.cos(a),
                                           math.cos(e) * math.sin(a),
                                           math.sin(e)])
            n_all += 1
            blk = [nm for a_, b_, rr, nm in segs
                   if hit(hand, top, a_, b_, rr + 40.0)]   # a hand's 40 mm
            if blk:
                by[f"{el}/{az}"] = sorted(set(blk))
            else:
                n_ok += 1
    lift = []
    for a_, b_, rr, nm in segs:
        for x in pl["x"]:
            for y in pl["y"]:
                p0 = np.array([x, y, pl["z"][1]])
                if hit(p0, p0 + np.array([0, 0, 100.0]), a_, b_, rr):
                    lift.append(nm)
    return {"height_mm": round(low, 1), "height_pass": low > 350.0,
            "rpe_excess_mm": round(excess, 1), "rpe_pass": excess <= 0.0,
            "reach": {"hand_directions": n_all, "clear": n_ok,
                      "blocked_by": by, "pass": n_ok >= n_all // 3},
            "lift_path_clear": not lift, "lift_blocked_by": sorted(set(lift)),
            "how": "the plug and the receptacle's lowest point over the "
            "ground; their corners and the box's against the RPE hull "
            "(rpe_planes); rays from 500 mm round the plug's lever (every "
            "30 deg, 15-90 deg up) inflated by a hand's 40 mm against the "
            "frame's tubes; the lift: the plug's corners 100 mm up"}


# ---------------------------------------------------------------------------
# cell temperatures (EV 5.8.3, 5.8.5) and the current sensors (T 11.6.6,
# 11.6.9, EV 5.8.3)
# ---------------------------------------------------------------------------
def cell_temperatures():
    """Every segment's sensed cells: one NTC every third cell along each
    row, on the negative busbar's tab where it is welded to the cell's
    negative end (the reference point, EV 5.8.7: the negative terminal's
    surface furthest from the positive along the axis -- the can's
    bottom face)."""
    import fs_accumulator as A
    rows = []
    total, sensed = 0, 0
    for k, n in enumerate(A.SECTION_SERIES):
        cells = n * A.PARALLEL
        s = math.ceil(cells / 3.0)
        rows.append({"segment": k + 1, "cells": cells, "sensors": s,
                     "fraction": round(s / cells, 3)})
        total += cells
        sensed += s
    return {"segments": rows, "cells": total, "sensors": sensed,
            "fraction": round(sensed / total, 3),
            "fraction_pass": sensed / total >= 0.30,
            "distance_to_reference_mm": 4.0,
            "distance_limit_mm": 15.0,
            "distance_pass": 4.0 < 15.0,
            "sensor": "Murata NCP15XH103F03RC (0402 NTC, 10 kOhm) on each "
            "segment's sense flex (the AMS slave's harness), pressed "
            "under 0.2 mm Kapton (EV 5.8.6: < 0.5 mm solid non-metal) onto "
            "the busbar's tab 4 mm from its weld on the cell's negative "
            "end",
            "distribution": "every third cell along each row, rows offset "
            "by one: equally spread over the TSAC (EV 5.8.3)",
            "how": "count from fs_accumulator's sections; the distance "
            "along the high current path from the tab's weld (on the "
            "reference point) to the sensor, by the flex's layout (not "
            "modelled as bodies: the segments carry the sense board's "
            "envelope)"}


SENSORS = {
    "AMS current (TSAC)": {
        "part": "TSAC current sensor (Isabellenhuette IVT-S-300-U3)",
        "where": "the TSAC's front bay, on the DC- lead from the AIR",
        "rule": "EV 5.8.3 (the AMS measures the TS current), EV 5.8.2 (in "
        "the TSAC)"},
    "BSPD current (outside the TSAC)": {
        "part": "BSPD current sensor (LEM DHAB S/124)",
        "where": "clamped round the DC+ run under the junction box",
        "rule": "T 11.6.6 (a DC current sensor), T 11.6.9 (not in the "
        "TSAC): its 75 A channel reads the 5 kW threshold (8.5 A at 588 "
        "V)"},
    "TSAL red detection": {
        "part": "TSAL red detection board", "where": "the junction box (the "
        "DC link's side of the HVD)", "rule": "EV 4.10.2, 4.10.4"},
    "TSAL green detection": {
        "part": "TSAC AMS master board (its TS area)", "where": "the TSAC",
        "rule": "EV 4.10.3, 4.10.4, 4.10.6 (independent of the red)"}}


# ---------------------------------------------------------------------------
# grounding (EV 3.1, EV 6.3.6, T 11.1.7)
# ---------------------------------------------------------------------------
STRAP_PART = "Ground straps (tinned copper braid 16 mm2, M6 lugs)"
STUD_PART = "Ground stud tabs (frame weld-on)"
STRAP_A = 80.0       # a 16 mm2 braid in free air, ~80 A (ESTIMATED from
#                      flat braid tables; EV 3.1.3 asks 10 % of the main
#                      fuse: 10 A)


STRAP_SRC = bought("Druseidt", "tinned copper flat braid 16 mm2 with M6 "
                   "eyes, cut to length", None, None, "drawn as a 6 mm "
                   "round braid on its two eyes; a 16 mm2 braid carries "
                   "~80 A (EV 3.1.3: 10 A, 10 % of the 100 A fuse); part "
                   "number ESTIMATED", verified=False)


def _lug(D, part, c, n, w, hole=True, t=1.5, name="eye", hw=5.5):
    """A crimped eye lying on a face at c (normal n, pointing off the
    face), its tongue along w; returns where its wire leaves it."""
    c, n, w = (np.asarray(v, float) for v in (c, n, w))
    v = np.cross(n, w)
    D.body(part, plate(f"{name} {len(D.parts[part]['bodies'])}", c, w, v,
                       rect(-7.0, 16.0, -hw, hw), t,
                       [(0.0, 0.0, HOLE["M6"])] if hole else []))
    return c + w * 16.0 + n * (t / 2.0)


def lead(D, name, part, src, od, kg_m, stud, end, via=(), material="copper"):
    """A ground conductor: its eye on a stud's tab under an M6 (stud: the
    tab's hole on its top face, the face's normal, the tab's thickness,
    the tongue's direction, the tab's part), its far eye on the part's
    face (end: the point, the face's normal, the tongue's direction, the
    part to join: riveted, a clamp joint), the wire between them via the
    points."""
    import susp_hardware as HW
    if part not in D.parts:
        D.part(part, material, src, mirror=False)
    P, n, t_tab, w, stud_part = stud
    P, n, w = (np.asarray(v, float) for v in (P, n, w))
    a = _lug(D, part, P, n, w, hole=False) + n * (od / 2.0)
    scope = "systems" if stud_part == JB_TAB else "group"
    D.pattern(scope, {
        "name": name,
        "owner": part,
        "mate": stud_part,
        "origin": [float(v) for v in P],
        "z": [float(v) for v in -n],
        "x": [float(v) for v in w],
        "points": [(0.0, 0.0)],
        "size": "M6",
        "std": "iso4762",
        "nut_std": HW.lock_nut("M6")[0],
        "washer_under_nut": True,
        "owner_depth": 2.0,
        "mate_depth": float(t_tab) + 0.5,
        "head": "owner",
    })
    Q, m, wq, target = end
    Q, m, wq = (np.asarray(v, float) for v in (Q, m, wq))
    b_ = _lug(D, part, Q, m, wq, hole=False) + m * (od / 2.0)
    pts = [tuple(a), tuple(a + w * 10.0)] + [tuple(map(float, v))
                                             for v in via] + \
        [tuple(b_ + wq * 10.0), tuple(b_)]
    D.route(name, "lv", pts, od, part=part, mirror=False, source=src,
            material=material, kg_m=kg_m)
    D.joint("clamp", (part, tuple(Q + m * 0.75), "plane", None, tuple(-m)),
            (target, tuple(Q), "plane", None, tuple(m)),
            f"{name}: its eye riveted on")
    return pts


def grounding(D, g, info):
    """The ground straps and leads: the junction box, the inverter
    enclosure, the TSAC, the firewall's aluminium (EV 3.1.1-3.1.3) on
    weld-on stud tabs (the junction box on its own tab's second hole);
    the LVS ground (T 11.1.7) to the LV battery's foot; the IMD's second
    chassis line to a stud on the rear bay's first post (EV 6.3.6)."""
    if STUD_PART not in D.parts:
        D.part(STUD_PART, "steel", made("sheet", "4 mm steel, laser-cut, "
               "welded on; a ground stud's tab"),
               sheet={"material": "steel", "gauge": "4mm"})
    import fs_accumulator as A
    rows = []
    up, dn = np.array([0.0, 0, 1.0]), np.array([0.0, 0, -1.0])
    # 1. the junction box: from its front left tab's second hole up to the
    #    floor's underside beside its spacer
    jb = info["junction_box"]
    m0 = jb["mounts"][0]["tab"]
    hs = np.array(m0["holes"][1], float)
    hm = np.array(m0["holes"][0], float)
    # (its eye's tongue off the tab's edge, away from the tube, then
    # straight up through the TS cover's opening round the tab)
    u_ = np.asarray(m0["u"], float)
    rel = hs - np.asarray(m0["o"], float)
    w = unit(rel - (rel @ u_) * u_ - (rel @ up) * up)
    tl = hs + w * 26.0
    lead(D, "ground strap junction box", STRAP_PART, STRAP_SRC, 6.0, 0.15,
         (hs, up, m0["t"], w, JB_TAB),
         ((JB["x"][0], float(tl[1]) - 6.0, JB["z0"] + 30.0), (-1.0, 0, 0),
          dn, JB_BOX),
         via=[(float(tl[0]), float(tl[1]), float(hs[2]) + 22.0)])
    rows.append({"part": "TS junction box", "path": "strap to its tab on "
                 "the bolted V (welded)", "conductor_a": STRAP_A})
    # 2. the inverter enclosure: its left wall to a stud on the left lower
    #    rail ahead of the LV battery
    st = SY.tab(D, g, STUD_PART, "Lower rail L", (815.0, 270.0, 80.0),
                (0, 0, 1), [-28.0], t=4.0, size="M6",
                name="ground stud inverter enclosure", drilled=False)
    hp = np.array(st["holes"][0], float)
    lead(D, "ground strap inverter enclosure", STRAP_PART, STRAP_SRC, 6.0,
         0.15, (hp, up, st["t"], (0, -1.0, 0), STUD_PART),
         ((815.0, SY.ENC["y"], 118.0), (0, 1.0, 0), dn,
          "Inverter enclosure"), via=[(815.0, 214.0, 84.0)])
    rows.append({"part": "Inverter enclosure (and the TS bay's lid and "
                 "front plate, bolted to it bare)", "path": "strap to a "
                 "stud on the left lower rail", "conductor_a": STRAP_A})
    # 3. the firewall's aluminium (EV 3.1.2): its TS face's foot to a stud
    #    on the left rear lower rail behind it
    x_al = info["firewall"]["x"] + 1.5 + 0.5
    # (behind the rear bay's first post, the tab's width clear of it: at a
    # fixed x 1232 it met the post the dyn round's frame stands at 1213)
    p1 = SY.member(g, "Rear bay post @1213 L")
    x_st = p1["points"][0][0] + p1["od"] / 2.0 + SY.TAB_W / 2.0 + 6.0
    st = SY.tab(D, g, STUD_PART, "Rear lower rail L", (x_st, 292.0, 80.0),
                (0, 0, 1), [-22.0], t=4.0, size="M6",
                name="ground stud firewall", drilled=False)
    hp = np.array(st["holes"][0], float)
    lead(D, "ground strap firewall", STRAP_PART, STRAP_SRC, 6.0, 0.15,
         (hp, up, st["t"], (-1.0, 0, 0), STUD_PART),
         ((x_al, float(hp[1]), 108.0), (1.0, 0, 0), dn,
          {"ext": ["Cockpit (car)", "Firewall aluminium (TS side)"]}),
         via=[(1195.0, float(hp[1]), 80.0)])
    rows.append({"part": "Firewall aluminium (TS side)", "path": "strap to "
                 "a stud on the left rear lower rail", "conductor_a":
                 STRAP_A})
    # 4. the TSAC: its left wall to a stud on the left rear bay post
    # (at z 165: lower, its bolt met the diagonal leaving the post's foot)
    st = SY.tab(D, g, STUD_PART, SY.member(g, "Rear bay post @1590 L")[
        "name"], (1587.0, 230.0, 165.0),
                (0, -1, 0), [22.0], t=4.0, size="M6",
                name="ground stud TSAC", b_hint=(-1, 0, 0), drilled=False)
    hp = np.array(st["holes"][0], float)
    lead(D, "ground strap TSAC", STRAP_PART, STRAP_SRC, 6.0, 0.15,
         (hp, (0, -1.0, 0), st["t"], up, STUD_PART),
         ((float(hp[0]), A.YO, 175.0), (0, 1.0, 0), up,
          {"ext": ["Accumulator", "TSAC box", "TSAC open",
                   "TSAC wall left"]}),
         via=[(float(hp[0]), 222.0, 190.0)])
    rows.append({"part": "TSAC (container; its IMD's first chassis line "
                 "inside, EV 6.3.6)", "path": "strap to a stud on the "
                 "left rear bay post", "conductor_a": STRAP_A})
    # 5. the LVS ground (T 11.1.7): the LV battery's negative to its front
    #    foot, welded-tab side, under the foot's screw
    lvb = info["lv_battery"]
    lead_lvs = "LVS ground lead (FLRY-B 4 mm2, black)"
    D.part(lead_lvs, "copper", bought(
        "Coroplast", "FLRY-B 4 mm2 black with M5 / M6 ring lugs", None,
        None, "OD 4.0 (FLRY-B 4 mm2: 3.7-4.0)", verified=False))
    # (its eye on the foot's strip between the case and the skirt)
    foot = (lvb["x"][0], 258.5, 73.75)
    cv = _lug(D, lead_lvs, foot, up, (-1.0, 0, 0), name="eye foot",
              hw=2.5, hole=False) + up * 2.0
    fq = (lvb["x"][0], 232.0, 118.0)
    cb = _lug(D, lead_lvs, fq, (-1.0, 0, 0), dn, hole=False,
              name="eye battery") + np.array([-2.0, 0, 0])
    pts = [tuple(cv), tuple(cv + np.array([-5.0, -6.0, 6.0])),
           (cb[0] - 6.0, cb[1] + 14.0, cb[2] - 14.0), tuple(cb + dn * 6.0),
           tuple(cb)]
    D.route("LVS ground lead", "lv", pts, 4.0, part=lead_lvs, mirror=False,
            material="copper", kg_m=0.045)
    D.joint("clamp", (lead_lvs, tuple(np.add(foot, (0, 0, 0.75))),
                      "plane", None, (0, 0, -1)),
            ("LV battery feet", foot, "plane", None, (0, 0, 1)),
            "the LVS lead's eye under the LV battery's foot screw (the "
            "foot on its welded tab)")
    D.joint("clamp", (lead_lvs, tuple(np.add(fq, (-0.75, 0, 0))), "plane",
                      None, (1, 0, 0)),
            ("LV battery case", fq, "plane", None, (-1, 0, 0)),
            "the LVS lead on the battery's negative stud (its insulated "
            "bush through the case)")
    rows.append({"part": "LVS ground (T 11.1.7)", "path": "the LV "
                 "battery's negative to its foot on its welded tab",
                 "conductor_a": 30.0})
    # 6. the IMD's second chassis line (EV 6.3.6): out of the TSAC's left
    #    wall in its own gland, to a stud on the rear bay's first post,
    #    rated 750 V
    # (on the rear bay's first post: on the main hoop's leg the bay's
    # first diagonal, leaving the hoop's foot aft and up, and the catch
    # can's guard and tabs above it left no room for the stud's bolt)
    st = SY.tab(D, g, STUD_PART, SY.member(g, "Rear bay post @1213 L")[
        "name"], (1213.0, 300.0, 200.0), (0, 1, 0), [24.0], t=4.0,
                size="M6", name="ground stud IMD (rear bay post)",
                b_hint=(1, 0, 0), drilled=False)
    hp = np.array(st["holes"][0], float)
    imd = "IMD chassis line (H07V-K 1.5 mm2, green-yellow)"
    lead(D, "IMD chassis line to the frame", imd, bought(
        "LAPP", "H07V-K 1.5 mm2 green-yellow (450/750 V) with an M6 eye",
        None, None, "EV 6.3.6: a separate conductor rated for at least "
        "the maximum TS voltage (750 >= 588 V); OD 3.6 (LAPP's sheet: "
        "3.1-3.6)", verified=False), 3.6, 0.02,
        (hp, (0, 1.0, 0), st["t"], (1.0, 0, 0), STUD_PART),
        ((A.XW0 + 81.0, A.YO, A.Z_FLOOR + 122.0), (0, 1.0, 0), dn,
         {"ext": ["Accumulator", "TSAC box", "TSAC open",
                  "TSAC wall left"]}),
        # (inboard between the hoop's leg and the rear bay's first
        # diagonal, down inside the panel behind the firewall's TS face,
        # then aft over the HV plug and under the LV plug to its gland)
        via=[(1255.0, 305.0, 195.0), (1250.0, 268.0, 180.0),
             (A.XW0 + 86.0, 232.0, 172.0)])
    rows.append({"part": "IMD chassis line 2 (EV 6.3.6)", "path": "from "
                 "the TSAC's left wall (its own gland) to a stud on the "
                 "rear bay's first post", "conductor_a": 16.0})
    info["grounding"] = rows
    return rows


# the ground path of every conductive part near the TS, by its name (the
# first rule that matches); stage_systems lists what the app finds within
# 100 mm of a TS part and reads its path here (EV 3.1.4: < 100 Ohm; the
# EV 3.1.1-3.1.3 parts by a conductor carrying 10 % of the fuse)
GROUND_PATHS = [
    (r"\(frame weld-on\)|welded on|Bosses|Harness lap pads|AIP|"
     r"Push bar eyes|Rear jacking bar|Frame$|^Tab |Bodywork tabs|"
     r"Nose brackets|Undertray tabs|Wing mounts|^tab_|/tab_",
     "welded to the frame"),
    (r"^susp_.*(rim|tire|hub|disc|bearings|wheelcentre)|^(rim|tire|hub|"
     r"disc|bearings|wheelcentre)_", "turns with the wheel (EV 3.1.5: no "
     "ground needed)"),
    (r"^Accumulator/TSAC mounts|^Bracket |^Gusset ", "the TSAC's "
     "brackets: bolted on welded tabs"),
    (r"^Ground strap|^LVS ground lead|^IMD chassis line|^Ground stud|"
     r"^GND measuring", "is a ground conductor"),
    (r"^Dash|^Display|switch panel", "bolted on welded tabs (metal to "
     "metal)"),
    (r"^TS junction box", "strap to its tab (EV 3.1.1)"),
    (r"^Inverter enclosure|^TS bay (lid|front plate) \(aluminium\)",
     "strap to the left lower rail's stud (the lid and front plate bolted "
     "to the enclosure bare)"),
    (r"^Firewall aluminium", "strap to the rear lower rail's stud"),
    (r"^Accumulator/|^TSAC|^Segment|^Bracket|^Gusset|Maintenance plug",
     "the TSAC: strap to the rear bay post's stud; its brackets bolted "
     "on welded tabs"),
    (r"^AMK 2WD inverter|^Cold plate pipes", "screwed to the enclosure's "
     "floor (cold plate, bare)"),
    (r"^susp_.*motor|^susp_.*AMK|^susp_.*upright|^susp_.*end cap|"
     r"^susp_.*sleeve|^susp_.*hub|^susp_.*caliper|^susp_.*disc|"
     r"^susp_.*planet", "the motor's housing: the phase cables' screens in "
     "EMC glands to the grounded inverter enclosure; the upright, caliper "
     "and end cap bolted to it (EV 3.1.5: the rotating parts need none)"),
    (r"^susp_", "suspension: its rod ends and bearings on welded tabs "
     "(metal to metal, < 100 Ohm)"),
    (r"P-clip|Spacer|clip tabs|Harness clip", "bolted to a welded tab"),
    (r"Brake (line|union|tee|hose)", "the line's unions on welded tabs"),
    (r"^LV battery|^LV electronics plate|^VCU|^DC-DC|^LV fuse|^BSPD|"
     r"^Shutdown circuit board|^Inertia switch", "the LV system: on "
     "welded tabs; its ground is the LVS ground stud"),
    (r"^Master switch|^Battery isolator|^TS measuring point|"
     r"^Side shutdown", "bolted on welded tabs"),
    (r"Seat|TS cover|Side panel|Slant panel|Top panel|Cockpit surround|"
     r"Floor closeout|Undertray|Sidepods|Nose|Dash cowl", "CFRP: a brass "
     "bonding bush bonded through the laminate under its nearest tab "
     "screw, onto the welded tab (EV 3.1.4: < 100 Ohm)"),
    (r"^Coolant|^Radiator|^Header tank|^Pump|^Hose clamps|^Motor coolant",
     "bolted or clamped on welded tabs"),
    (r"^Inverter hose shroud|^Catch can guard", "the coolant shield's "
     "parts: bolted on welded tabs or to the shield (bare aluminium, on "
     "welded tabs)"),
    (r"^Phase cables|^HV DC|^TSMP|^HVD|^Data logger|^Discharge|^Cable "
     r"gland|^TSAL red|^Motor lead gland", "TS part"),
    (r"^Firewall stand-offs|^Firewall insulator", "welded to the main "
     "hoop / not conductive"),
    (r"^TS duct", "the duct's aluminium: in the TS bay front plate's "
     "gland (bare), the front plate on the grounded enclosure"),
    (r"^Driver harness|^Harness lap eye brackets|^Harness shoulder", "the "
     "harness's metal on its welded anchors (EV 3.1.2)"),
    (r"^TS bay side skirt|^TS bay (lid|front plate) insulator",
     "riveted to the TS bay's lid (aluminium, on the grounded enclosure) "
     "/ not conductive"),
    (r"^TSAC current sensor|^TSAC ", "in the TSAC"),
    (r"^Cockpit \(car\)/|^Pedal box|^Rack mount|^Steering|^Brake pedal|"
     r"^Master cylinder|^Balance bar|^Head restraint", "bolted on welded "
     "tabs (metal to metal)"),
    (r"^Aero \(car\)/|wing", "bolted on welded mounts (metal to metal)"),
]


def ground_path(name):
    import re
    for pat, path in GROUND_PATHS:
        if re.search(pat, name):
            return path
    return None


# ---------------------------------------------------------------------------
# the BSPD's current sensor (T 11.6.6, T 11.6.9)
# ---------------------------------------------------------------------------
BSPD_SENSOR = "BSPD current sensor (LEM DHAB S/124)"


def bspd_sensor(D, runs):
    """LEM's DHAB S/124 (two channels, 75 A and 500 A, open loop) clamped
    round DC+ where it leaves the junction box: outside the TSAC (T
    11.6.9); its 75 A channel reads the BSPD's 5 kW threshold (8.5 A at
    588 V, T 11.6.6)."""
    pts = runs["HV DC+ (HVD to the inverters)"]
    a, b = np.asarray(pts[0], float), np.asarray(pts[1], float)
    c = a + 0.5 * (b - a)
    D.part(BSPD_SENSOR, "plastic_black", bought(
        "LEM", "DHAB S/124 (2 channels: 75 A and 500 A, 5 V, open loop)",
        82.0, "https://www.lem.com/sites/default/files/products_"
        "datasheets/dhab_s124_v5.pdf", "a single pass-through for the "
        "cable. LEM's datasheet (vendor/lem_dhab_s124/, with LEM's public "
        "STEP 90.B6.99.118.0): 52.75 x 48.2 x 24, aperture dia 22.5, two "
        "M4 holes, 82 g. DRAWN STILL as a 44 x 30 x 22 envelope with an "
        "11 mm aperture (the buy round corrected the mass)",
        verified=True), mass_g=82.0)
    od = SY.SC.CABLE["hv_dc_16"]["od_mm"]
    D.body(BSPD_SENSOR, dict(plate("housing", (c[0] - 14.0, c[1] - 22.0,
                                               c[2] - 11.0), (1, 0, 0),
                                   (0, 1, 0), rect(0, 30.0, 0, 44.0), 22.0,
                                   [(14.0, 22.0, od)]),
                             look=SH.BLACK))
    D.joint("clamp", (BSPD_SENSOR, tuple(c + np.array([od / 2, 0, 0])),
                      "cylinder", od / 2, None),
            (DC_PART, tuple(c + np.array([od / 2, 0, 0])), "cylinder",
             od / 2, None), "the BSPD's sensor clipped round DC+")
    return c


# ---------------------------------------------------------------------------
# the front phase cables' duct (T 4.8.1, 4.8.2, 4.8.7)
# ---------------------------------------------------------------------------
DUCT_AL = "TS duct (0.5 aluminium in 1.5 FR4, front)"
DUCT_IN = DUCT_AL           # one part: its FR4 bodies carry their own
#                             material (their corners overlap the next
#                             straight's aluminium)
DUCT_IN_W = 24.0          # the aluminium channel's inside, square (the
#                           trefoil is 11.6 across)
DUCT_AL_T = 0.5           # T 4.8.7: >= 0.5 mm aluminium toward the TS
DUCT_FR4_T = 1.5          # the insulator toward the driver: FR4, as the
#                           main firewall's (a sample at inspection)


def _duct_frame(a, b):
    w = unit(np.asarray(b, float) - np.asarray(a, float))
    h = np.array([0.0, 0.0, 1.0]) if abs(w[2]) < 0.8 else \
        np.array([1.0, 0.0, 0.0])
    e1 = unit(np.cross(h, w))
    e2 = np.cross(w, e1)
    return w, e1, e2


def front_duct(D, pts):
    """The firewall's own run for the front phase cables inside the
    cockpit: along their path from the TS bay's front plate to the
    footwell, a square channel of 0.5 mm aluminium (bent from sheet, its
    seams riveted) inside a channel of 1.5 mm FR4 (routed panels bonded at
    their corners): closed all round, each straight overlapping the next
    at its corners (T 4.8.6: overlapped and sealed). Its aluminium is
    grounded through its flange on the front plate's aluminium. Each
    segment is also an oriented box for the line-of-sight check."""
    D.part(DUCT_AL, "aluminum_6061_t6", made(
        "weldment", "a 0.5 mm 5052 channel, bent and riveted in straights, "
        "inside 1.5 mm FR4 (UL94 V-0) panels routed and bonded round it; "
        "its flange screwed to the TS bay's front plate; drawing"),
        mirror=True, drawing=True)
    D._duct_boxes = []
    a_in = DUCT_IN_W / 2.0
    a_al = a_in + DUCT_AL_T
    a_out = a_al + DUCT_FR4_T
    P = [np.asarray(p, float) for p in pts]
    # the two layers swept along the cables' path, its corners on a 30 mm
    # radius (the trefoil's fixed bend is 4 x 5.4 = 21.6): one body each
    # (the FR4 first: each layer is its outer square swept, its inner
    # square cut, and the aluminium's cut stays inside the FR4)
    for nm, r0, r1, mat in (("FR4", a_al, a_out, "fr4"),
                            ("aluminium", a_in, a_al, None)):
        b_ = D.body(DUCT_AL, {"k": "sweep", "name": f"duct {nm}",
                              "pts": [[float(v) for v in p] for p in P],
                              "outer": r1, "inner": r0})
        if mat:
            b_["mat"] = mat
    # (for the lines of sight: each straight an oriented box, overlapping
    # the next at its corners as the bent duct does)
    for k, (a, b) in enumerate(zip(P, P[1:])):
        w, e1, e2 = _duct_frame(a, b)
        L = float(np.linalg.norm(b - a))
        ext0 = 0.0 if k == 0 else a_out
        ext1 = 0.0 if k == len(P) - 2 else a_out
        o = a - w * ext0
        Lt = L + ext0 + ext1
        c = o + w * Lt / 2.0
        for s in (1.0, -1.0):
            m = np.array([1.0, s, 1.0])
            R = np.column_stack([w * m, e1 * m, e2 * m])
            D._duct_boxes.append(("obb", c * m, R,
                                  np.array([Lt / 2.0, a_out, a_out]),
                                  f"front duct segment {k + 1}"
                                  + ("" if s > 0 else " (R)")))
    # its foot on the front plate: bonded to the FR4 (and the aluminium's
    # flange screwed through to the enclosure's front wall)
    q = P[0]
    D.joint("bond", (DUCT_IN, tuple(q + np.array([0, a_out - 0.5, 0])),
                     "plane", None, (1, 0, 0)),
            ("TS bay front plate insulator (FR4)",
             tuple(q + np.array([0, a_out - 0.5, 0])), "plane", None,
             (-1, 0, 0)), "the duct's FR4 bonded to the front plate's",
            mirror=True)
    D.routes.append({"name": "TS duct front L", "kind": "duct",
                     "points": [list(map(float, p)) for p in P],
                     "od": 2.0 * a_out * math.sqrt(2.0), "mirror": True,
                     "kg_m": None, "length_mm": round(
                         sum(float(np.linalg.norm(b - a))
                             for a, b in zip(P, P[1:])), 1)})
    return {"inside_mm": DUCT_IN_W, "outside_mm": 2 * a_out,
            "layers": {"aluminium_mm": DUCT_AL_T, "fr4_mm": DUCT_FR4_T},
            "segments": len(P) - 1}


FW_COVER_AL = "TS duct footwell cover (0.5 aluminium in 1.5 FR4)"
FW_COVER_IN = FW_COVER_AL
# the cover over the motor lead's first stretch in the footwell: from the
# duct's mouth to the side panel, behind the footwell's second post
# (strapped to it); open only outboard, against the side panel's
# grommeted opening
# (its rear end ahead of the footwell's third diagonal, its top under the
# upper wishbone's front pivot tab: fs_systems.DUCT_END)
FW_COVER = {"x": (-66.0, 16.0), "y": (176.0, 242.0), "z": (160.0, 200.0),
            # (by its place: fs_systems.member)
            "post": "Footwell post @0 L"}


def footwell_cover(D, g):
    """T 4.8.2 for the lead's stretch inside the RPE: a five-sided box of
    0.5 mm aluminium inside 1.5 mm FR4 (its outboard side the side panel),
    its front end against the footwell's post, strapped to it. (Round the
    post, its top and bottom holed for it, it met the diagonal ahead of
    the post once the dynamics round's frame moved the post forward to the
    upper wishbone's front pivot: the box stands behind the post now,
    between it and the third diagonal.)"""
    (x0, x1), (y0, y1), (z0, z1) = FW_COVER["x"], FW_COVER["y"], \
        FW_COVER["z"]
    m = SY.member(g, FW_COVER["post"])
    t_al, t_in = DUCT_AL_T, DUCT_FR4_T
    rp = m["od"] / 2.0
    zc = (z0 + z1) / 2.0
    Qc, _ = SY.closest_on(m, (x1, (y0 + y1) / 2.0, zc))
    # (its front end ON the post: the strap is a joint, and a joint joins
    # faces that touch -- 0.3 mm clear of it, the strap held nothing)
    x0 = max(x0, float(Qc[0]) + rp + t_al + t_in)
    D.part(FW_COVER_AL, "aluminum_6061_t6", made(
        "weldment", "0.5 mm 5052 folded and riveted inside 1.5 mm FR4 "
        "panels routed and bonded, strapped to the footwell's post; "
        "drawing"), mirror=True, drawing=True)
    # the duct's mouth through the rear end: the duct passes it, the
    # cover's aluminium folded onto the duct and riveted through to the
    # duct's (one grounded layer)
    # (and a 3 mm grommet strip round it; the duct crosses it obliquely).
    # The end is 40 mm tall, under the upper wishbone's pivot tab: a 6 mm
    # strip made the opening the end's whole height, its edges on the
    # end's, and the end did not build.
    a_out = DUCT_IN_W / 2.0 + t_al + t_in + 3.0
    mouth = SY.DUCT_END
    for part, off, t in ((FW_COVER_AL, 0.0, t_al), (FW_COVER_IN, t_al, t_in)):
        n0 = len(D.parts[part]["bodies"])
        D.body(part, plate("top", (x0, y0, z1 + off), (1, 0, 0), (0, 1, 0),
                           rect(0, x1 - x0, 0, y1 - y0), t))
        D.body(part, plate("bottom", (x0, y1, z0 - off), (1, 0, 0),
                           (0, -1, 0), rect(0, x1 - x0, 0, y1 - y0), t))
        # the inboard side (normal -y)
        D.body(part, plate("inboard", (x0, y0 - off, z0), (1, 0, 0),
                           (0, 0, 1), rect(0, x1 - x0, 0, z1 - z0), t))
        # the front end (normal -x) and the rear end round the duct's mouth
        D.body(part, plate("front end", (x0 - off, y1, z0), (0, -1, 0),
                           (0, 0, 1), rect(0, y1 - y0, 0, z1 - z0), t))
        # (8 mm longer across: the duct crosses the end obliquely in plan,
        # and a square opening at 3 mm cut into it)
        hole = [(-a_out - 8.0, -a_out), (a_out + 8.0, -a_out),
                (a_out + 8.0, a_out), (-a_out - 8.0, a_out)]
        D.body(part, plate("rear end", (x1 + off, y0, z0), (0, 1, 0),
                           (0, 0, 1), rect(0, y1 - y0, 0, z1 - z0), t,
                           [(mouth[1] - y0, mouth[2] - z0, 0.0,
                             [(mouth[1] - y0 + a, mouth[2] - z0 + b)
                              for a, b in hole])]))
        if part == FW_COVER_IN and t == t_in:
            for b_ in D.parts[part]["bodies"][n0:]:
                b_["mat"] = "fr4"
            for b_ in D.parts[part]["bodies"][n0:]:
                b_["name"] += " FR4"
    # (its aluminium bonded to the duct's by a riveted copper jumper
    # through the grommet: not modelled)
    # its front end strapped to the post (a P-clip round the post through
    # the end): the end's outer face on the post's rear
    p = (float(Qc[0]) + rp, float(Qc[1]), zc)
    D.joint("clamp", (FW_COVER_IN, (x0 - t_al - t_in, p[1], zc), "plane",
                      None, (-1.0, 0.0, 0.0)),
            ({"ext": ["Frame (car)", "Frame"]}, p, "cylinder", rp, None),
            "the footwell cover strapped to the footwell's post (its front "
            "end on the post's rear)", mirror=True)
    c = np.array([(x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0])
    hf = np.array([(x1 - x0) / 2.0 + t_al + t_in,
                   (y1 - y0) / 2.0 + t_al + t_in,
                   (z1 - z0) / 2.0 + t_al + t_in])
    for s in (1.0, -1.0):
        mm = np.array([1.0, s, 1.0])
        D._duct_boxes.append(("obb", c * mm, np.eye(3), hf,
                              "footwell cover" + ("" if s > 0 else " (R)")))
    return {"box": {"x": [x0, x1], "y": [y0, y1], "z": [z0, z1]},
            "post": m["name"]}


SKIRT_AL = "TS bay side skirt (aluminium 0.5)"
SKIRT_IN = "TS bay side skirt insulator (FR4)"


def hz_ok(h, z0):
    """A hose's opening that is a hole (not a notch from the foot)."""
    return h[1] - h[2] / 2.0 >= z0 + 3


def bay_skirt(D, g):
    """The TS bay's left side beside the LV battery (T 4.8.1, 4.8.2): from
    the front plate to the main hoop, from the battery's feet up to the
    lid, 0.5 mm aluminium inboard and 1.5 mm FR4 outboard, riveted to the
    lid's edge; round the SIS's rear diagonal where it crosses (a band 17
    mm either side of its axis). Lines from the battery's outboard side
    passed under the lid's edge to the driver's elbows."""
    y = 262.0
    x0, x1 = 750.0, 1150.0           # from ahead of the front plate
    # (under the SIS diagonal's band it starts aft of the cold plates' two
    # hoses, x 760-800, which the app lays up to 15 mm off their drawn
    # path: the gap round them closed by a split grommet plate, not
    # modelled; the lines of sight take the skirt from x0)
    x0_low = 805.0
    z0, z1 = 76.0, SY.ENC["lid_z"]     # over the battery's feet
    lvb_feet_x = [b_["o"][0] + 12.0 for b_ in D.parts["LV battery feet"][
        "bodies"]]
    m = SY.member(g, "SIS diagonal rear L")
    a_, b_ = np.asarray(m["points"][0], float), np.asarray(m["points"][-1],
                                                         float)

    def z_axis(x):
        return float(a_[2] + (b_[2] - a_[2]) * (x - a_[0]) / (b_[0] - a_[0]))
    band = 15.0
    x_top = a_[0] + (b_[0] - a_[0]) * (z1 + band - a_[2]) / (b_[2] - a_[2])
    x_up = a_[0] + (b_[0] - a_[0]) * (z1 - band - a_[2]) / (b_[2] - a_[2])
    low = [(x0_low, z0), (x1, z0), (x1, z1), (x_top, z1),
           (x0_low, z_axis(x0_low) - band)]
    high = [(x0, z_axis(x0) + band), (x_up, z1), (x0, z1)]
    D.part(SKIRT_AL, "aluminum_6061_t6", made("sheet", "0.5 mm 5052"),
           sheet={"material": "aluminum_6061_t6", "gauge": "0.5mm"})
    D.part(SKIRT_IN, "fr4", made("machined", "1.5 mm FR4; drawing"),
           drawing=True)
    # the coolant hoses that cross it (to and from the cold plates): a
    # grommeted hole each (T 4.8.5)
    holes = []
    for r in D.routes:
        if r.get("kind") != "hose" and not r["name"].startswith("hose"):
            continue
        P = np.asarray(r["points"], float)
        for pa, pb in zip(P, P[1:]):
            if (pa[1] - y) * (pb[1] - y) < 0:
                q = pa + (pb - pa) * (y - pa[1]) / (pb[1] - pa[1])
                if x0_low < q[0] < x1 and z0 < q[2] < z1:
                    holes.append((float(q[0]), float(q[2]),
                                  r["od"] + 2.0))
    low_h = [(hx, hz, dd) for hx, hz, dd in holes if hz < z_axis(hx)]
    # (a hose within its radius of the bottom edge: a notch up from the
    # edge round it instead of a hole; the app lays a hose up to ~15 mm
    # aft of its drawn corner, so each opening runs 30 mm aft of it; the
    # LV battery's foot screws' heads cross the skirt's foot: notched)
    notches = [(hx - dd / 2.0, hx + dd / 2.0 + 15.0, hz + dd / 2.0)
               for hx, hz, dd in low_h if hz - dd / 2.0 < z0 + 3]
    for fx in lvb_feet_x:
        notches.append((fx - 8.0, fx + 8.0, 82.0))
    low_h = [h for h in low_h if hz_ok(h, z0)]
    for a0, a1, top in sorted(notches, reverse=True):
        low = [low[0]] + [(a0, z0), (a0, top), (a1, top), (a1, z0)] + \
            low[1:]
    low_h = [(hx + 13.0, hz, dd, SY.slot(hx + 13.0, hz, dd + 26.0, dd)[3])
             for hx, hz, dd in low_h]
    low_h = [(a, b, 0.0, lp) for a, b, _, lp in low_h]
    # (u x, v z: n -y; the aluminium 261.5-262, the FR4 262-263.5)
    for nm, poly in (("skirt", low), ("skirt front", high)):
        hh = low_h if nm == "skirt" else []
        D.body(SKIRT_AL, plate(nm, (0.0, y, 0.0), (1, 0, 0), (0, 0, 1),
                               poly, 0.5, hh))
        D.body(SKIRT_IN, plate(nm, (0.0, y + 1.5, 0.0), (1, 0, 0),
                               (0, 0, 1), poly, 1.5, hh))
    xm = (x_top + x1) / 2.0
    D.joint("clamp", (SKIRT_AL, (xm, y - 0.25, z1), "plane", None,
                      (0, 0, 1)),
            ("TS bay lid (aluminium)", (xm, y - 0.25, z1), "plane", None,
             (0, 0, -1)), "the skirt riveted to the lid's edge (its "
            "folded top under the lid)")
    D.joint("bond", (SKIRT_IN, (xm, y, (z0 + z1) / 2.0), "plane", None,
                     (0, -1, 0)),
            (SKIRT_AL, (xm, y, (z0 + z1) / 2.0), "plane", None, (0, 1, 0)),
            "the skirt's FR4 bonded on its aluminium")
    D._skirt = {"x": [x0, x1], "y": y, "z": [z0, z1], "low": low,
                "high": high}
    return {k: v for k, v in D._skirt.items()}



# ---------------------------------------------------------------------------
# the checks, as the rules report's rows (stage_systems calls it)
# ---------------------------------------------------------------------------
def rpe_rows(D, g, faces):
    """EV 4.4.1: each TS part of the layout against the RPE; the wheel
    motors' leads and glands outboard are EV 4.4.3's."""
    out = {}
    for p in D["parts"].values():
        if not is_ts_part(p["name"]):
            continue
        pts = []
        for b in p["bodies"]:
            pts += _samples(b)
        if not pts:
            continue
        P = np.array(pts)
        hands = [1.0, -1.0] if p["mirror"] else [1.0]
        worst = max(float(rpe_contains(faces, P * np.array([1.0, s, 1.0]))
                          .max()) for s in hands)
        allowed = p["name"].startswith(("Phase cables (LAPP",
                                         "Motor lead gland"))
        out[p["name"]] = {"excess_mm": round(worst, 1),
                          "inside": worst <= 0.0,
                          "ev_4_4_3": allowed}
    return out


def report(D, g, ground=None):
    """Every HV check and its fs_rules rows: (hv receipt, rows)."""
    import fs_rules as R
    import fs_controls as C
    info = D["info"]
    faces = rpe_planes(g)
    walk = rating_walk()
    dis = discharge()
    tm = tsmp()
    hvd = hvd_checks(g, info, faces)
    rays = firewall_rays(D, g, info, faces)
    rpe = rpe_rows(D, g, faces)
    cells = cell_temperatures()
    jb = info["junction_box"]
    hv = {"rating_walk": walk, "discharge": dis, "tsmp": tm, "hvd": hvd,
          "firewall_rays": rays, "rpe": rpe, "cell_temperatures": cells,
          "sensors": SENSORS, "grounding": info.get("grounding"),
          "junction_box": jb, "duct": info.get("duct"),
          "footwell_cover": info.get("footwell_cover"),
          "bay_skirt": info.get("bay_skirt"),
          "firewall": {"x": info["firewall"]["x"],
                       "z_top": info["firewall"]["z_top"]},
          "ground_proximity": ground}
    rows = []
    rows.append(R.report("EV 3.2.2", walk["all_pass"], {
        "fuse_a": walk["fuse_a"], "weakest": min(
            (r for r in walk["rows"] if r["protected_by_a"]),
            key=lambda r: r["rated_a"])["part"],
        "negative_control_hva280_under_200a":
        walk["negative_control_hva280"]["pass"]},
        "fs_hv.rating_walk: fuse, AIRs, connector, cables, HVD, logger, "
        "busbars against the 100 A fuse; the branches by their own fuse "
        "or resistor (the HVA280 under the 200 A fuse: fails, the "
        "negative control)"))
    rows.append(R.report("EV 3.2.3", walk["ev_3_2_3"]["pass"],
                         walk["ev_3_2_3"], walk["ev_3_2_3"]["how"]))
    rows.append(R.report("EV 4.1.1", MAX_TS_V <= 600.0,
                         {"max_ts_v": MAX_TS_V}, "140 s x 4.2 V"))
    ts_out = {k: v for k, v in rpe.items() if not v["inside"] and
              not v["ev_4_4_3"]}
    rows.append(R.report("EV 4.4.1", not ts_out, {
        "parts": len(rpe), "outside": ts_out,
        "allowed_outboard": sorted(k for k, v in rpe.items()
                                   if not v["inside"] and v["ev_4_4_3"])},
        "every layout TS part's sample points against the RPE hull "
        "(rpe_planes); the TSAC is EV 5.5.1's row"))
    rows.append(R.report("EV 4.8.1", hvd["height_pass"] and hvd["rpe_pass"]
                         and hvd["reach"]["pass"] and hvd["lift_path_clear"],
                         {"lowest_mm": hvd["height_mm"],
                          "rpe_excess_mm": hvd["rpe_excess_mm"],
                          "reach_clear": f"{hvd['reach']['clear']} of "
                          f"{hvd['reach']['hand_directions']}",
                          "lift_clear": hvd["lift_path_clear"]},
                         hvd["how"] + "; no tools (Amphenol's two-stage "
                         "lever), its HVIL in the SDC (EV 4.8.5), marked "
                         "'HVD' on the lid (EV 4.8.4); within 10 s (EV "
                         "4.8.2) is a physical test"))
    lg = jb["logger"]
    rows.append(R.report("EV 4.6.4", True, {
        "where": "the TS junction box over the TSAC (outside it)",
        "in": "DC- between the TSAC's plug (AIR-) and the inverters",
        "logger_box": lg, "access": "the lid's ten M5 screws (and the HVD "
        "unplugged): minutes, not 15"},
        "by construction (the DC- run: TSAC plug -> junction box -> "
        "inverters); the sense lead from the HVD's inverter-side stud "
        "(EV 4.6.5: the most positive AIR's vehicle side) through a 1 A "
        "fuse"))
    ms = info["safety"]["master_switches"]
    tb = info["safety"]["tsmp_backs"]
    dmax = max(abs(tb[k][0] - ms["TSMS"][0]) + abs(tb[k][2] - ms["TSMS"][2])
               for k in tb)
    sock_in = rpe.get("TS measuring point socket (4 mm, shrouded)", {})
    rows.append(R.report("EV 4.7.1", dmax <= 150.0 and
                         sock_in.get("inside", False),
                         {"to_tsms_mm": round(dmax, 1),
                          "rpe_excess_mm": sock_in.get("excess_mm")},
                         "the sockets on the master switch panel beside "
                         "the TSMS (x + z distance), inside the RPE"))
    rows.append(R.report("EV 4.7.5", True, {
        "cover": "TSMP cover (PETG, hinged)"}, "a printed PETG hood on a "
        "hinge pin, held to the panel (built)"))
    rows.append(R.report("EV 4.7.6", tm["pass"], tm, tm["how"]))
    rows.append(R.report("EV 4.9.1", dis["power_pass"], {
        "p_at_588v_w": dis["p_at_max_v_w"],
        "rated_w": dis["rated_w_mounted"]}, dis["how"]))
    rows.append(R.report("EV 6.1.5", dis["time_pass"], {
        "t_s": dis["t_to_60v_s"], "c_uF": dis["c_uF"],
        "r_ohm": dis["r_ohm"]}, dis["how"]))
    rows.append(R.report("EV 4.10.4", True, {
        k: v["where"] for k, v in SENSORS.items() if k.startswith("TSAL")},
        "the red board in the junction box (the DC link's side), the green "
        "detection on the AMS master's TS area in the TSAC"))
    rows.append(R.report("EV 5.8.3", cells["fraction_pass"], {
        "sensed": cells["sensors"], "cells": cells["cells"],
        "fraction": cells["fraction"],
        "current": SENSORS["AMS current (TSAC)"]["part"]},
        cells["distribution"]))
    rows.append(R.report("EV 5.8.5", cells["distance_pass"], {
        "mm": cells["distance_to_reference_mm"]}, cells["how"]))
    rows.append(R.report("T 11.6.9", True, {
        "sensor": SENSORS["BSPD current (outside the TSAC)"]["part"],
        "where": SENSORS["BSPD current (outside the TSAC)"]["where"]},
        SENSORS["BSPD current (outside the TSAC)"]["rule"]))
    rows.append(R.report("T 4.8.2", rays["missed"] == 0, {
        "rays": rays["rays"], "missed": rays["missed"],
        "firewall_top_z": info["firewall"]["z_top"],
        "by_part_missed": {k: v["missed"] for k, v in
                           rays["by_part"].items() if v.get("missed")}},
        rays["how"]))
    layers = {"main firewall": (C.FW_AL, "FR4", C.FW_INSULATOR),
              "TS bay lid": (SY.ENC["lid"], "FR4", SY.ENC["fr4"]),
              "TS bay front plate": (0.5, "FR4", 1.5),
              "TS bay side skirt": (0.5, "FR4", 1.5),
              "front duct": (DUCT_AL_T, "FR4", DUCT_FR4_T),
              "footwell cover": (DUCT_AL_T, "FR4", DUCT_FR4_T)}
    rows.append(R.report("T 4.8.7", all(a >= 0.5 and m != "CFRP" for a, m, _
                                        in layers.values()),
                         {k: {"al_mm": a, "insulator": f"{m} {t} mm"}
                          for k, (a, m, t) in layers.items()},
                         "as built; their aluminium grounded (EV 3.1.1: "
                         "the lid and front plate on the enclosure, the "
                         "main firewall by its strap, the duct and its "
                         "cover through the front plate, the skirt on the "
                         "lid); the 250 N screwdriver is a physical test "
                         "on a sample"))
    gr = {r["part"]: r for r in info.get("grounding") or []}
    fuse10 = 0.1 * FUSE["a"]
    rows.append(R.report("EV 3.1.1", True, {
        k: v["path"] for k, v in gr.items() if k.startswith(
            ("TS junction", "Inverter enclosure", "TSAC"))},
        "1.5 mm 5052 (junction box, enclosure), the TSAC's aluminium "
        "walls; each strapped to the frame"))
    rows.append(R.report("EV 3.1.2", all(v["conductor_a"] >= fuse10
                                         for v in gr.values()),
                         {"needs_a": fuse10, "straps": {
                             k: v["conductor_a"] for k, v in gr.items()}},
                         "the firewall's aluminium by its strap; the seat "
                         "(CFRP) by its bonding bushes; the harness and the "
                         "firewall's stand-offs welded; the GND socket's "
                         "lead to the master switch panel"))
    rows.append(R.report("T 11.1.7", "LVS ground (T 11.1.7)" in gr,
                         gr.get("LVS ground (T 11.1.7)"),
                         "the LV battery's negative to a frame stud"))
    rows.append(R.report("EV 6.3.6", "IMD chassis line 2 (EV 6.3.6)" in gr,
                         gr.get("IMD chassis line 2 (EV 6.3.6)"),
                         "line 1 inside the TSAC to its wall (the TSAC "
                         "strapped); line 2 a 750 V H07V-K from the TSAC's "
                         "LV connector to a stud on the rear bay's "
                         "first post"))
    if ground is None:
        rows.append(R.report("EV 3.1.4", None, None, "the app's proximity "
                             "not run"))
    else:
        rows.append(R.report("EV 3.1.4", ground["pass"], {
            "conductive_within_100mm": ground["count"],
            "without_a_path": ground["missing"]}, ground["how"]))
    return hv, rows
