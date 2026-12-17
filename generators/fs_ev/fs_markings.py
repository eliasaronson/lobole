# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's markings, each a cut film bonded where it is read: the car
numbers (T 12.1.2), the university's name (T 12.3.2), the master switches'
fields (T 11.3, EV 6.2), the TSAC's label (EV 5.3.5, EV 5.5.22), the TS
enclosures' warning stickers (EV 4.2.1) and the cockpit lamps' lettering
(EV 5.8.12, EV 6.3.8, EV 4.10.10).

A film is a part of FILM_T thick bodies (background, field, characters on
it) standing on the face it is bonded to, in a frame (o, u, v): u the
reader's right, v the reader's up, u x v out of the face to the reader.
Letters are the app's sans outline text (Roman sans-serif); the car's
number is drawn, because the font's strokes are under T 12.1.2's 20 mm at
the rule's height.

`design` adds the parts to the systems' design and returns a spec per
marking; `rows` judges the specs against the rules with the characters'
heights measured on the built bodies."""
import math

import numpy as np

import fs_rules as R
import fs_shapes as SH

CAR_NUMBER = "E00"
# T 12.3.1: written fully; "Technical University" may be TU when the city
# is written fully
UNIVERSITY = "TU EXAMPLE CITY"
ESO_PHONE = "ESO +00 000 000 000"

FILM_T = 0.1            # cast vinyl with its adhesive
FILM = "petg"           # the library's nearest sheet plastic (1.27 against
#                         cast PVC's about 1.4 g/cm3: 40 g on the car)
VINYL = "cast vinyl film, plotter-cut, bonded"

# T 12.1.2
NUM_H = 152.0           # >= 150
NUM_STROKE = 24.0       # >= 20
NUM_GAP = 22.0          # >= 20 between the characters
NUM_MARGIN = 26.0       # >= 25 to the background's edge
NUM_W = {"E": 80.0, "0": 84.0, "1": 24.0, "7": 82.0}
SCREW_HEAD_D = 9.5      # ISO 7380 M5, the panels' screws
# T 12.3.2
NAME_H = 53.0           # >= 50
NAME_TOP_MAX = 50.0     # its top no more than this under the bodywork's
FONT_EM = 0.95          # a capital's mean advance over its cap height (the
#                         app's layout decides; only the room is judged)


def _line(a, b):
    return {"type": "line", "a": [float(a[0]), float(a[1])],
            "b": [float(b[0]), float(b[1])]}


def _loop(pts):
    return [_line(a, b) for a, b in zip(pts, pts[1:] + pts[:1])]


def _rrect(x0, x1, y0, y1, r):
    return SH.rounded_entities([(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
                               [r] * 4)


def glyph(ch, x, y, h, s):
    """The outline of a number's character, its lower left at (x, y), `h`
    high with strokes `s` wide."""
    if ch not in NUM_W:
        raise SystemExit(f"fs_markings: no drawn character {ch!r}: "
                         f"{', '.join(sorted(NUM_W))} are")
    w = NUM_W[ch]
    if ch == "E":
        m0, m1 = h / 2.0 - s / 2.0, h / 2.0 + s / 2.0
        p = [(0, 0), (w, 0), (w, s), (s, s), (s, m0), (w * 0.9, m0),
             (w * 0.9, m1), (s, m1), (s, h - s), (w, h - s), (w, h), (0, h)]
        return _loop([(x + a, y + b) for a, b in p])
    if ch == "0":
        ro = w / 2.0 - 0.5
        return _rrect(x, x + w, y, y + h, ro) + \
            _rrect(x + s, x + w - s, y + s, y + h - s, ro - s)
    if ch == "1":
        return _loop([(x, y), (x + w, y), (x + w, y + h), (x, y + h)])
    k = s / math.sin(math.atan2(h - s, w - s))    # 7: a slanted leg
    p = [(0, h - s), (w - k, h - s), (0.25 * w, 0), (0.25 * w + k, 0),
         (w, h - s), (w, h), (0, h)]
    return _loop([(x + a, y + b) for a, b in p])


def number_width(text):
    return sum(NUM_W[c] for c in text) + NUM_GAP * (len(text) - 1)


class Film:
    """A film part in the frame (o, u, v) on a face; `bond` the part it is
    stuck to."""

    def __init__(self, D, name, o, u, v, what, **carried):
        import fs_systems as SY
        self.D, self.name = D, name
        self.o = np.asarray(o, float)
        self.u, self.v = SH.unit(u), SH.unit(v)
        self.n = np.cross(self.u, self.v)
        D.part(name, FILM, SY.made("machined", f"{VINYL}: {what}"), **carried)

    def at(self, a, b, h=0.0):
        return self.o + a * self.u + b * self.v + h * self.n

    def add(self, body, ents, look, layer=0):
        self.D.body(self.name, {
            "k": "film", "name": body, "look": look, "t": FILM_T,
            "o": [float(c) for c in self.at(0, 0, layer * FILM_T)],
            "u": [float(c) for c in self.u],
            "n": [float(c) for c in self.n], "entities": ents})

    def rect(self, body, a0, a1, b0, b1, look, layer=0, r=0.0, holes=()):
        self.add(body, _rrect(a0, a1, b0, b1, r) if r else
                 _loop([(a0, b0), (a1, b0), (a1, b1), (a0, b1)]), look,
                 layer) if not holes else self.add(
            body, (_rrect(a0, a1, b0, b1, r) if r else _loop(
                [(a0, b0), (a1, b0), (a1, b1), (a0, b1)])) + [
                {"type": "circle", "center": [float(a), float(b)],
                 "radius": d / 2.0} for a, b, d in holes], look, layer)

    def disc(self, body, a, b, d, look, layer=0, holes=()):
        self.add(body, [{"type": "circle", "center": [float(x), float(y)],
                         "radius": dd / 2.0}
                        for x, y, dd in ((a, b, d),) + tuple(holes)], look,
                 layer)

    def text(self, body, s, a, b, h, look, layer=0, halign="center",
             spacing=0.0):
        self.add(body, [{"type": "text", "text": s, "font": "sans",
                         "height": float(h), "anchor": [float(a), float(b)],
                         "halign": halign, "valign": "baseline",
                         "spacing": float(spacing)}], look, layer)

    def number(self, s, a, b, look, layer=1):
        """`s` centred on a, its foot at b; a body a character."""
        x = a - number_width(s) / 2.0
        for k, c in enumerate(s):
            self.add(f"character {k + 1} ({c})",
                     glyph(c, x, b, NUM_H, NUM_STROKE), look, layer)
            x += NUM_W[c] + NUM_GAP

    def w012(self, tag, a, b, side, layer=0):
        """ISO 7010-W012: a yellow triangle of `side` with a black border
        and a black lightning bolt, its foot centred at (a, b). One layer:
        the border, the field in it, the bolt in that."""
        hgt = side * math.sqrt(3.0) / 2.0
        c = (a, b + hgt / 3.0)
        tri = lambda k: [(c[0] + k * side * x, c[1] + k * side * y)  # noqa: E731
                         for x, y in ((-0.5, -math.sqrt(3.0) / 6.0),
                                      (0.5, -math.sqrt(3.0) / 6.0),
                                      (0.0, math.sqrt(3.0) / 3.0))]
        bolt = [(c[0] + side * x, c[1] + side * y) for x, y in (
            (0.030, 0.270), (-0.085, 0.010), (-0.005, 0.035),
            (-0.040, -0.140), (-0.075, -0.120), (-0.015, -0.225),
            (0.065, -0.130), (0.020, -0.140), (0.085, 0.085),
            (0.005, 0.060), (0.075, 0.250))]
        self.add(f"{tag} border", _loop(tri(1.0)) + _loop(tri(0.84)),
                 SH.BLACK, layer)
        self.add(f"{tag} field", _loop(tri(0.84)) + _loop(bolt), SH.YELLOW,
                 layer)
        self.add(f"{tag} bolt", _loop(bolt), SH.BLACK, layer)
        return hgt

    def bond(self, part, at, why):
        """Stuck to `part` (a systems part's name, or a path from the car)
        at (a, b)."""
        p = tuple(float(c) for c in self.at(*at))
        to = {"ext": part} if isinstance(part, (list, tuple)) else part
        self.D.joint("bond", (self.name, p, "plane", None,
                              tuple(float(c) for c in -self.n)),
                     (to, p, "plane", None, tuple(float(c) for c in self.n)),
                     why)


def numbers_and_name(D, g, out):
    """T 12.1.2's three numbers and T 12.3.2's two names. The sides' on
    the sidepods' outer faces, upright and between the wheels: nothing of
    the car stands outboard of them; the front's on the top panel behind
    the nose."""
    import fs_bodywork as B
    st = B.sidepod(g)
    y = st[0]["y_out"]
    if abs(st[1]["y_out"] - y) > 1e-6:
        raise SystemExit("fs_markings: the sidepod's outer face is not "
                         "square to y; the markings are laid on one that is")
    x0 = st[0]["x"] + B.POD_FRONT_R
    x1 = st[1]["x"] - B.POD_REAR_R
    z0, z1 = st[0]["zb"], st[0]["zt"] - B.POD_R      # the flat face
    xc = (x0 + x1) / 2.0
    z_top = B.panels(g)["Cockpit surround"]["plane"].d_in + B.PANEL_T
    name_top = z1 - 3.0
    name_b = name_top - NAME_H
    w, h = number_width(CAR_NUMBER), NUM_H
    bw, bh = w + 2 * NUM_MARGIN, h + 2 * NUM_MARGIN
    # the background midway in what the name leaves under it
    zn = (z0 + name_b - 8.0) / 2.0
    if bh > name_b - 8.0 - z0 or bw > x1 - x0:
        raise SystemExit(f"fs_markings: the number's {bw:.0f} x {bh:.0f} "
                         f"background does not fit the sidepod's flat "
                         f"{x1 - x0:.0f} x {name_b - 8.0 - z0:.0f}")
    for side, sy in (("left", 1.0), ("right", -1.0)):
        u = (-sy, 0.0, 0.0)
        pod = ["Bodywork (car)", "Undertray, nose and sidepods",
               "Sidepods"]
        f = Film(D, f"Car number ({side})", (xc, sy * y, zn), u,
                 (0, 0, 1), f"'{CAR_NUMBER}' black on white")
        f.rect("background", -bw / 2, bw / 2, -bh / 2, bh / 2, SH.WHITE)
        f.number(CAR_NUMBER, 0.0, -h / 2, SH.BLACK)
        f.bond(pod, (bw / 2 - 8.0, bh / 2 - 8.0),
               f"the {side} car number on its sidepod")
        out["numbers"].append(_number_spec(f, side, bw, bh, 0.0))
        t = Film(D, f"University name ({side})", (xc, sy * y, name_b), u,
                 (0, 0, 1), f"'{UNIVERSITY}' white on the black sidepod")
        t.text("name", UNIVERSITY, 0.0, 0.0, NAME_H, SH.WHITE)
        t.bond(pod, (0.0, NAME_H / 2), f"the name on the {side} sidepod")
        out["names"].append({
            "part": t.name, "side": side, "h_mm": NAME_H,
            "v": t.v.tolist(), "bodies": ["name"],
            "top_under_bodywork_mm": z_top - name_top,
            "x_mm": [x0, x1], "x_main_hoop_mm": g.lay["x_mh"]})
    pl = B.panels(g)["Top panel"]
    P, cs = pl["plane"], pl["corners"]
    v = np.array([-P.n[2], 0.0, P.n[0]]) * -1.0
    # the background from just behind the panel's two front screws; a screw
    # further back stands through a hole in its margin, clear of the digits
    screws = [P.at(*q["screw_st"], B.PANEL_T) for k, p in
              B.panel_set(g)[0].items() if k.startswith("Top panel")
              for q in p["fasteners"]]
    first = sorted(float(q @ v) for q in screws)[1]
    o = np.array([0.0, 0.0, (P.d_in + B.PANEL_T) / P.n[2]])
    o = o + v * (first + SCREW_HEAD_D / 2.0 + 2.0 - float(o @ v))
    u = np.array([0.0, -1.0, 0.0])
    inside = []
    for q in screws:
        a, b_ = float((q - o) @ u), float((q - o) @ v)
        if abs(a) < bw / 2 + 2.0 and -2.0 < b_ < bh + 2.0:
            if abs(a) < w / 2 + SCREW_HEAD_D / 2 + 2.0 and \
                    NUM_MARGIN < b_ + SCREW_HEAD_D / 2 + 2.0 and \
                    b_ - SCREW_HEAD_D / 2 - 2.0 < bh - NUM_MARGIN:
                raise SystemExit("fs_markings: a screw of the top panel "
                                 "stands in the front number")
            inside.append((a, b_, SCREW_HEAD_D + 2.0))
    half = np.interp(o[0], *zip(*sorted((float(c[0]), abs(float(c[1])))
                                        for c in cs[:2])))
    if bw / 2.0 > half - 5.0:
        raise SystemExit(f"fs_markings: the top panel is {half:.0f} half "
                         f"wide at the front number, its background "
                         f"{bw / 2:.0f}")
    f = Film(D, "Car number (front)", o, (0, -1, 0), v,
             f"'{CAR_NUMBER}' black on white")
    f.rect("background", -bw / 2, bw / 2, 0.0, bh, SH.WHITE, holes=inside)
    f.number(CAR_NUMBER, 0.0, NUM_MARGIN, SH.BLACK)
    f.bond(["Bodywork (car)", "Body panels", "Top panel"],
           (bw / 2 - 8.0, bh - 8.0), "the front car number on the top panel")
    out["numbers"].append(_number_spec(f, "front", bw, bh, bh / 2.0))


def _number_spec(f, where, bw, bh, mid):
    return {"part": f.name, "where": where, "stroke_mm": NUM_STROKE,
            "gap_mm": NUM_GAP, "v": f.v.tolist(), "u": f.u.tolist(),
            "bodies": [f"character {k + 1} ({c})"
                       for k, c in enumerate(CAR_NUMBER)],
            "margin_mm": NUM_MARGIN, "background_mm": [bw, bh],
            "centre": f.at(0.0, mid).tolist(), "text": CAR_NUMBER}


# T 11.3.2, EV 6.2.3: the discs' diameter (>= 50; HELLA's housing is behind
# the panel, so only its barrel, two screws and the lockout's clear base
# stand on them)
DISC_D = 62.0


def switch_fields(D, out):
    """The master switch panel's film: a white ground with the TSMS's
    orange and the LVMS's red disc round the barrels, "ON" where the key
    lies level and "OFF" where it stands (T 11.2.3), and over each switch
    its name and symbol: "TS" with W012 (EV 6.2.4), "LV" with the red
    spark in a white-edged blue triangle (T 11.3.3). The film is cut out
    round the switches' screws, which bear on the panel."""
    import fs_systems as SY
    I_ = SY.ISOLATOR
    ms = out["master_switches"]
    px0, px1, pz0, pz1 = out["switch_panel"]["x"] + out["switch_panel"]["z"]
    y = ms["TSMS"][1]
    o = (px0, y, 0.0)
    f = Film(D, "Master switch panel markings", o, (1, 0, 0), (0, 0, 1),
             "the switches' fields, names, symbols and positions")
    # ground from over the sockets' cover to the panel's top, its middle
    # under the discs
    zs = ms["TSMS"][2]
    g0 = zs - DISC_D / 2.0
    a0, a1 = 2.0, px1 - px0 - 2.0
    cut = []
    for nm in ("TSMS", "LVMS"):
        x = ms[nm][0] - px0
        cut += [(x, zs, I_["cutout"] - 1.0)] + [
            (x + dx, zs, 11.5) for dx in (-I_["pitch"] / 2.0,
                                          I_["pitch"] / 2.0)]
    f.rect("ground", a0, a1, g0, pz1 - 2.0, SH.WHITE, holes=cut)
    for nm, look, word in (("TSMS", SH.ORANGE, "TS"), ("LVMS", SH.RED, "LV")):
        x = ms[nm][0] - px0
        f.disc(f"{nm} field", x, zs, DISC_D, look, 1,
               [(x, zs, I_["cutout"] - 1.0)] + [
                   (x + dx, zs, 11.5) for dx in (-I_["pitch"] / 2.0,
                                                 I_["pitch"] / 2.0)])
        zl = zs + DISC_D / 2.0 + 8.0
        f.text(f"{nm} name", word, x + 17.0, zl + 4.0, 14.0, SH.BLACK, 1)
        if nm == "TSMS":
            f.w012("W012", x - 14.0, zl, 32.0, 1)
        else:
            lv_symbol(f, x - 14.0, zl, 32.0, 1)
        f.text(f"{nm} off", "OFF", x, zs + DISC_D / 2.0 + 1.5, 4.5,
               SH.BLACK, 1)
        f.text(f"{nm} on", "ON", x - DISC_D / 2.0 - 1.0, zs - 24.0, 4.5,
               SH.BLACK, 1, halign="right" if nm == "TSMS" else "center")
    f.bond("Master switch panel", (a0 + 3.0, pz1 - 6.0),
           "the switches' fields on their panel")
    # the lockout's base stands on the TSMS's disc: its adhesive ring beside
    # the barrel
    lk = out["lockout"]["part"]
    at = (ms["TSMS"][0] + SY.LOCKOUT["base"][1] / 2.0 - 2.0, y - 2 * FILM_T, zs)
    D.joint("bond", (lk, at, "plane", None, (0, 1, 0)),
            (f.name, at, "plane", None, (0, -1, 0)),
            "the TSMS's lockout base on its orange disc")
    out["fields"] = {nm: {"part": f.name, "body": f"{nm} field",
                          "d_mm": DISC_D, "colour": c,
                          "centre": ms[nm],
                          "ground": "white"}
                     for nm, c in (("TSMS", "orange"), ("LVMS", "red"))}


def lv_symbol(f, a, b, side, layer):
    """T 11.3.3: a red spark in a white-edged blue triangle."""
    hgt = side * math.sqrt(3.0) / 2.0
    c = (a, b + hgt / 3.0)

    def tri(k):
        return [(c[0] + k * side * x, c[1] + k * side * y) for x, y in (
            (-0.5, -math.sqrt(3.0) / 6.0), (0.5, -math.sqrt(3.0) / 6.0),
            (0.0, math.sqrt(3.0) / 3.0))]
    spark = [(c[0] + side * x, c[1] + side * y) for x, y in (
        (0.030, 0.270), (-0.085, 0.010), (-0.005, 0.035), (-0.040, -0.225),
        (0.085, 0.085), (0.005, 0.060), (0.075, 0.250))]
    # (the edge white on the white ground: a black line round it shows it)
    f.add("LV edge line", _loop(tri(1.06)) + _loop(tri(1.0)), SH.BLACK,
          layer)
    f.add("LV field", _loop(tri(0.84)) + _loop(spark), SH.BLUE, layer)
    f.add("LV spark", _loop(spark), SH.RED, layer)


# EV 5.3.5 (>= 20 mm) and EV 5.5.22 (>= 100 mm)
LID_TEXT_H = 22.0
LID_TRI = 110.0


def tsac_label(D, out):
    """The TSAC lid's label between the fans and the rear edge: the car's
    number, the university and the ESO's phone, and the W012 triangle with
    "Always Energized" and "High Voltage", read from behind the car."""
    import fs_accumulator as A
    xa = A.FAN_X[1] + 30.0
    f = Film(D, "Label (TSAC lid)", (xa, 0.0, A.Z_TOP), (0, 1, 0), (-1, 0, 0),
             "the car's number, university and ESO phone and the W012 "
             "warning, black and yellow on white")
    L = 3 * LID_TEXT_H + 4 * 10.0
    W = 340.0
    H = LID_TRI * math.sqrt(3.0) / 2.0
    total = L + H + 20.0
    if xa + total > A.X1 - 25.0:
        raise SystemExit(f"fs_markings: the TSAC's label ends at x "
                         f"{xa + total:.0f}, its lid at {A.X1:.0f}")
    f.rect("ground", -W / 2, W / 2, -total, 0.0, SH.WHITE, r=6.0)
    names = {}
    for k, (key, t) in enumerate((("number", CAR_NUMBER),
                                  ("university", UNIVERSITY),
                                  ("phone", ESO_PHONE))):
        f.text(key, t, 0.0, -(k + 1) * (LID_TEXT_H + 10.0), LID_TEXT_H,
               SH.BLACK, 1)
        names[key] = t
    yb = -total + 10.0
    f.w012("W012", -W / 2 + 12.0 + LID_TRI / 2, yb, LID_TRI, 1)
    for k, t in enumerate(("High Voltage", "Always Energized")):
        f.text(t, t, W / 2 - 10.0, yb + 20.0 + 34.0 * k, 18.0, SH.BLACK, 1,
               halign="right")
    f.bond(["Accumulator", "TSAC box", A.PARTS["lid"]],
           (W / 2 - 8.0, -total / 2), "the TSAC's label on its lid")
    out["tsac"] = {"part": f.name, "v": f.v.tolist(), "texts": names,
                   "h_mm": LID_TEXT_H, "triangle_mm": LID_TRI,
                   "warning": ["High Voltage", "Always Energized"]}


def warning_h(side):
    """A warning sticker's height for its triangle's side."""
    return side * (math.sqrt(3.0) / 2.0 + 0.11 + 0.2)


def warning(D, name, o, u, v, side, to, out, why, **carried):
    """A W012 sticker with "HIGH VOLTAGE" under it (EV 4.2.1) centred on o;
    `to` what it is bonded to."""
    f = Film(D, name, o, u, v, "ISO 7010-W012 and 'High Voltage' (EV 4.2.1)",
             **carried)
    hgt = side * math.sqrt(3.0) / 2.0
    th = 0.11 * side
    w, h = side * 1.12, warning_h(side)
    f.rect("ground", -w / 2, w / 2, -h / 2, h / 2, SH.WHITE,
           r=0.05 * side)
    f.w012("W012", 0.0, h / 2 - 0.05 * side - hgt, side, 1)
    f.text("text", "High Voltage", 0.0, -h / 2 + 0.06 * side, th, SH.BLACK,
           1)
    f.bond(to, (w / 2 - 0.04 * side, 0.0), why)
    out["warnings"].append({"part": name, "on": why, "triangle_mm": side,
                            "text": "High Voltage"})


DUCT_TRI = 17.0          # the ducts' stickers' triangle, on a 28 mm face


def _carried(P, up):
    """A swept section's axis `up` at the path's start, as it stands on the
    path's last straight: carried round each corner by the least turn."""
    T = [SH.unit(b - a) for a, b in zip(P, P[1:])]
    n = SH.unit(np.asarray(up, float) - (np.asarray(up, float) @ T[0]) * T[0])
    for t0, t1 in zip(T, T[1:]):
        ax = np.cross(t0, t1)
        s, c = float(np.linalg.norm(ax)), float(t0 @ t1)
        if s > 1e-9:
            k = ax / s
            n = n * c + np.cross(k, n) * s + k * (k @ n) * (1.0 - c)
    return SH.unit(n)


def enclosures(D, g, out):
    """EV 4.2.1 on every housing of TS parts that is met on the car: the
    inverters' under the TS bay's lid (on the lid), the junction box and
    the front phase cables' ducts, the four motors; the TSAC carries its
    own (EV 5.5.22)."""
    import fs_hv as HV
    import fs_systems as SY
    JB = HV.JB
    zt = JB["z0"] + JB["h"] + JB["lid"]
    (x0, x1), (y0, y1) = JB["x"], JB["y"]
    # the lid beside the HVD, read from the car's right side
    warning(D, "Warning sticker (TS junction box)",
            ((x0 + x1) / 2.0 + 10.0, y0 + 48.0, zt), (1, 0, 0), (0, 1, 0),
            52.0, HV.JB_LID, out, "the TS junction box")
    # the TS bay's front plate, read from the cockpit, between its middle
    # screws
    warning(D, "Warning sticker (TS bay)",
            (SY.ENC["x"][0] - 0.5 - 0.5 - 1.5, 0.0, 145.0), (0, -1, 0),
            (0, 0, 1), 46.0, "TS bay front plate insulator (FR4)", out,
            "the TS bay (the inverters' enclosure)")
    # the front phase cables' ducts, on the top of their longest straight
    P = next(r["points"] for r in D.routes if r["name"] == "TS duct front L")
    P = [np.asarray(p, float) for p in P]
    i = max(range(len(P) - 1),
            key=lambda k: float(np.linalg.norm(P[k + 1] - P[k])))
    ro = HV.DUCT_IN_W / 2.0 + HV.DUCT_AL_T + HV.DUCT_FR4_T
    for side, sy in (("left", 1.0), ("right", -1.0)):
        m = np.array([1.0, sy, 1.0])
        a, b = P[i] * m, P[i + 1] * m
        w = SH.unit(b - a)
        # (its top face as the sweep carries it round the corners ahead,
        # 5 degrees off level here)
        n = _carried(P[:i + 2], (0.0, 0.0, 1.0)) * m
        u = w if np.cross(n, w) @ np.array([0.0, sy, 0.0]) < 0 else -w
        # (forward of the middle, clear of the brake line's clip over the
        # left one, and up to the face's inboard edge: from above the side
        # tube hides the outboard one, where the words stand)
        v = np.cross(n, u)
        up = ro - warning_h(DUCT_TRI) / 2.0 - 0.5
        if up < 0.0:
            raise SystemExit(f"fs_markings: a {warning_h(DUCT_TRI):.1f} mm "
                             f"sticker on the duct's {2 * ro:.1f} mm face")
        warning(D, f"Warning sticker (TS duct, {side})",
                a + 0.75 * (b - a) + n * ro + up * v, u, v, DUCT_TRI,
                HV.DUCT_AL + ("" if sy > 0 else " (R)"), out,
                f"the {side} front phase cables' duct")
    # the motors, on the rear cover's face inside the end cap's ring,
    # beside the lead's gland: read from between the wheels, carried by
    # the motor. (the gland stands toward one end of the car; the sticker
    # on the other side of the cover's middle)
    for ax in ("front", "rear"):
        G, n = D._motor_ports[ax]["gland"]
        wc = D._motor_ports[ax]["frame"][0]
        for hand, sy in (("L", 1.0), ("R", -1.0)):
            m = np.array([1.0, sy, 1.0])
            c, nn = np.asarray(G, float) * m, np.asarray(n, float) * m
            # (the gland's nut 14 about it; the cover's middle at wc's x)
            side = 2.0 * float(wc[0]) - c[0] + 17.5 * (
                1.0 if c[0] > wc[0] else -1.0)
            v = SH.unit(np.array([0.0, 0.0, 1.0]) - nn[2] * nn)
            w = ax[0].upper() + hand
            warning(D, f"Warning sticker (motor {w})",
                    (side, c[1], c[2]), np.cross(v, nn), v, 26.0,
                    [f"susp_{ax}", f"motor_{w}"], out, f"motor {w}",
                    on_motor=ax, on_hand=hand)


def lamp_names(D, out):
    """The cockpit lamps' lettering on the cowl, on the driver's side of
    each (EV 5.8.12, EV 6.3.8, EV 4.10.10)."""
    for nm, pt, n in D._lamps:
        v = SH.unit(np.cross(n, (0.0, 1.0, 0.0)))     # away from the driver
        name = f"Lamp lettering ({nm})"
        f = Film(D, name, pt, (0, 1, 0), v, f"'{nm.upper()}' white")
        f.text("letters", nm.upper(), 0.0, -26.0, 8.0, SH.WHITE)
        f.bond("Dash cowl", (0.0, -22.0), f"the {nm} lamp's lettering on "
               "the cowl")
        out["lamps"].append({"part": name, "lamp": nm,
                             "text": nm.upper(), "h_mm": 8.0})


def design(D, g, info):
    """Every marking, added to the design D; the specs `rows` judges."""
    out = {"numbers": [], "names": [], "warnings": [], "lamps": [],
           "master_switches": info["safety"]["master_switches"],
           "switch_panel": info["safety"]["switch_panel"],
           "lockout": info["safety"]["lockout"]}
    D.group = "Markings"
    numbers_and_name(D, g, out)
    switch_fields(D, out)
    tsac_label(D, out)
    enclosures(D, g, out)
    lamp_names(D, out)
    return out


# --- the rules -------------------------------------------------------------
NUM_STROKE_MIN = 20.0
NUM_MARGIN_MIN = 25.0
LOCKOUT_LAY = 1.0       # the disc's middle on its switch's axis within this


def extent(d, part, body, axis):
    """`part`'s `body` along the unit vector `axis` as built: (low, high) in
    mm by the app's box, the film's own thickness taken off where the axis
    leans; None where the part has no such body. (The films stand square to
    the car's axes but the top panel's and the cowl's, which lean about y:
    a leaning extent is the box's longest side over the axis' share.)"""
    d.call("set_active_part", part=part)
    names = [b["name"] for b in d.call("get_state").get("bodies") or []]
    if names.count(body) != 1:
        return None
    b = d.call("mass_properties", part=part)["bodies"][names.index(body)]
    ax = np.asarray(axis, float)
    k = int(np.argmax(np.abs(ax)))
    lo, hi = float(b["bbox_min"][k]), float(b["bbox_max"][k])
    t = FILM_T * math.sqrt(max(0.0, 1.0 - ax[k] ** 2))
    c, h = (lo + hi) / 2.0, (hi - lo - t) / abs(ax[k])
    return (float(c - h / 2.0), float(c + h / 2.0))


def measured(d, part, body, axis):
    e = extent(d, part, body, axis)
    return None if e is None else round(e[1] - e[0], 2)


def judge_numbers(d, specs, h_min=None):
    """T 12.1.2 on the built films: (pass, value)."""
    h_min = h_min or R.rule("T 12.1.2").values["h_mm"]
    val, ok = {}, {s["where"] for s in specs} == {"front", "left", "right"}
    for s in specs:
        hs = [measured(d, s["part"], b, s["v"]) for b in s["bodies"]]
        val[s["where"]] = {"text": s["text"], "heights_mm": hs,
                           "stroke_mm": s["stroke_mm"],
                           "margin_mm": s["margin_mm"]}
        ok = ok and len(hs) == len(s["text"]) and all(
            h is not None and h >= h_min for h in hs) and \
            s["stroke_mm"] >= NUM_STROKE_MIN and \
            s["margin_mm"] >= NUM_MARGIN_MIN
    return ok, val


def rows(d, M):
    """The rules' lines from the specs `design` returned (D["info"]
    ["markings"]), each letter, disc and triangle measured on the built
    parts. What is bonded where is check_attachment's and the joints'."""
    by = "fs_markings"
    out = []
    ok, val = judge_numbers(d, M["numbers"])
    out.append(R.report("T 12.1.2", ok, val, "each character's height "
                        "measured on the built film; its stroke and its "
                        "margin to the white ground's edge as drawn; black "
                        "on white; the panels behind it flat. That no part "
                        "of the car hides one is the app's own row "
                        "(fs_seen)", by=by))
    val, ok = {}, {s["side"] for s in M["names"]} == {"left", "right"}
    for s in M["names"]:
        h = measured(d, s["part"], "name", (0, 0, 1))
        x = extent(d, s["part"], "name", (1, 0, 0))
        val[s["side"]] = {"height_mm": h, "x_mm": x and [
            round(v, 1) for v in x], "main_hoop_x_mm": round(
                s["x_main_hoop_mm"], 1),
            "under_the_bodywork_top_mm": round(
                s["top_under_bodywork_mm"], 1)}
        ok = ok and h is not None and h >= R.rule(
            "T 12.3.2").values["h_mm"] and x[1] < s["x_main_hoop_mm"] and \
            s["top_under_bodywork_mm"] <= NAME_TOP_MAX
    out.append(R.report("T 12.3.2", ok, val, "the name's height and its end "
                        "ahead of the main hoop measured on the built film; "
                        "its top against the cockpit surround's, the "
                        "bodywork's top beside it", by=by))
    for rid, sw in (("T 11.3.2", "LVMS"), ("EV 6.2.3", "TSMS")):
        f = M["fields"][sw]
        ex = [extent(d, f["part"], f["body"], a)
              for a in ((1, 0, 0), (0, 0, 1))]
        if None in ex:
            out.append(R.report(rid, False, None, f"no {sw} field", by=by))
            continue
        dia = min(e[1] - e[0] for e in ex)
        off = math.hypot(sum(ex[0]) / 2 - f["centre"][0],
                         sum(ex[1]) / 2 - f["centre"][2])
        out.append(R.report(rid, dia >= R.rule(rid).values["d_mm"]
                            and off <= LOCKOUT_LAY, {
            "d_mm": round(dia, 2), "colour": f["colour"],
            "off_the_switch_mm": round(off, 2), "ground": f["ground"]},
            f"the {sw}'s disc measured on the built film, round the switch's "
            "axis, on a white ground (the contrast)", by=by))
    f = M["fields"]["TSMS"]["part"]
    d.call("set_active_part", part=f)
    have = {b["name"] for b in d.call("get_state").get("bodies") or []}

    def holds(rid, want, note):
        miss = sorted(set(want) - have)
        out.append(R.report(rid, not miss, {"missing": miss} if miss else
                            {"drawn": sorted(want)}, note, by=by))
    holds("T 11.3.3", ("LVMS name", "LV field", "LV spark"),
          "'LV' and a red spark in a white-edged blue triangle over the LVMS")
    holds("EV 6.2.4", ("TSMS name", "W012 border", "W012 field",
                       "W012 bolt"), "'TS' and ISO 7010-W012 over the TSMS")
    holds("T 11.2.3", ("TSMS on", "TSMS off", "LVMS on", "LVMS off"),
          "each master switch's ON and OFF written where its key points")
    import fs_systems as SY
    lk, L = M["lockout"], SY.LOCKOUT
    out.append(R.report("EV 6.2.2", lk["barrel_d"] <= L["fits_d"]
                        and lk["barrel_proud"] <= L["fits_tall"]
                        and lk["heads_over"] < L["opening"], {
        "lockout": lk["part"], "barrel_d_mm": lk["barrel_d"],
        "barrel_proud_mm": lk["barrel_proud"],
        "screw_heads_over_mm": lk["heads_over"],
        "cover_takes_mm": [L["fits_d"], L["fits_tall"]]},
        "the switch's red key is out in OFF (HELLA: removable only there); "
        "Master Lock's cover then closes over the barrel and takes a "
        "padlock: its limits against the barrel and the screws' heads. Its "
        "base is on the car, the cover is fitted to lock it", by=by))
    t = M["tsac"]
    hs = {k: measured(d, t["part"], k, t["v"]) for k in t["texts"]}
    out.append(R.report("EV 5.3.5", set(hs) == {"number", "university",
                                                "phone"} and all(
        h is not None and h >= R.rule("EV 5.3.5").values["h_mm"]
        for h in hs.values()), {"heights_mm": hs, "texts": t["texts"]},
        "the lines on the TSAC's lid, measured on the built film (the phone "
        "a placeholder: the team's ESO's goes on it)", by=by))
    w = measured(d, t["part"], "W012 border", (0, 1, 0))
    hw = {k: measured(d, t["part"], k, t["v"]) for k in t["warning"]}
    out.append(R.report("EV 5.5.22", w is not None and w >= R.rule(
        "EV 5.5.22").values["mm"] and None not in hw.values(), {
        "triangle_side_mm": w, "text_mm": hw},
        "the W012 triangle's side on the TSAC's lid, with 'Always "
        "Energized' and 'High Voltage'", by=by))
    want = {"the TS junction box", "the TS bay (the inverters' enclosure)",
            "the left front phase cables' duct",
            "the right front phase cables' duct",
            "motor FL", "motor FR", "motor RL", "motor RR"}
    got = {}
    for s in M["warnings"]:
        d.call("set_active_part", part=s["part"])
        bs = {b["name"] for b in d.call("get_state").get("bodies") or []}
        if {"W012 border", "W012 field", "W012 bolt", "text"} <= bs:
            got[s["on"]] = s["triangle_mm"]
    out.append(R.report("EV 4.2.1", want == set(got) and w is not None, {
        "on": got, "the TSAC": w, "without": sorted(want - set(got))},
        "every housing of TS parts: the TSAC (its EV 5.5.22 label), the "
        "junction box, the TS bay, the front phase cables' ducts and the "
        "motors each carry ISO 7010-W012 and 'High Voltage'", by=by))
    return out
