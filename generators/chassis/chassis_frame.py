# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame: members along paths, coped where they meet.

A member is a bent path and a pipe swept along it, which is what a bender and
a tube laser are each given. Nothing here unions anything: every member stays
its own body so it can be cut, labelled and sent out on its own, and the
joints are COPES, which cut the member and leave its neighbour standing.

Which member copes to which is a RANK: a hoop is primary and is coped to
nothing, a rail copes to the hoops, a brace copes to both. That is the order
a frame is actually tacked up in, and it is what stops two members eating
each other.

NODES. A node is where member ends meet (within the sum of their radii;
docs/tube/README.md#nodes-and-the-through-member). What a node is decides
every cut at it:

- an end landing on the SIDE of a member that runs on past the node is coped
  to it (a fishmouth) -- a tee, or any number of ends round one through tube;
- TWO ends meeting with nothing running through are mitred: one plane,
  bisecting them, and each is swept a diameter long so the plane has metal
  to cut;
- THREE OR MORE ends with nothing running through is REFUSED. A mitre is a
  plane between two tubes; with more ends there is a plane per pair, and the
  part of a cross-section none of them reaches is left standing past the
  node as a fin. The fix is to run one member THROUGH: `through=` caps its
  end, drawn past the node by the largest radius ending there so its end
  face is flush with their outsides, and every other end is coped to it (and
  to the ends tacked before it that it still meets). `Frame(d,
  crowded="cap")` runs the member tacked first (the lowest rank) through
  every such node; `allow_mitre(point)` builds one node's mitres anyway, and
  `crowded="mitre"` all of them, for a caller who means it.

    f = Frame(d)
    f.add("Upright", [(0, 0, 0), (0, 0, 300)], "25x2", rank=0,
          through=(False, True))           # runs through the top corner
    f.add("Rail", [(-500, 0, 300), (0, 0, 300)], "25x2", rank=1)
    f.add("Cross", [(0, -400, 300), (0, 0, 300)], "25x2", rank=2)
    f.build()      # Rail and Cross cope to Upright, Cross to Rail too

Without `through=` that corner (three ends, nothing through) is refused
before anything is built, naming the node and its members.

`build` sends the whole frame -- paths, pipes, copes -- as ONE `batch`, so
the part regenerates once rather than once per feature.
"""
import math
import chassis_spec as S


class FrameError(ValueError):
    """A frame that cannot be built as asked, said before anything is."""


def _fmt(p):
    return "(" + ", ".join(f"{c:.1f}" for c in p) + ")"


class Frame:
    """Collects members, works out which meet which, and builds them."""

    CROWDED = ("refuse", "cap", "mitre")

    def __init__(self, d, crowded="refuse"):
        """`crowded` is what to do at a node where three or more ends meet
        and nothing runs through: "refuse" (say which nodes, before
        building), "cap" (run the member tacked FIRST there -- the lowest
        rank -- through it), or "mitre" (a plane per pair, fins and all)."""
        if crowded not in self.CROWDED:
            raise ValueError(f"crowded={crowded!r}: one of "
                             f"{', '.join(self.CROWDED)}")
        self.d = d
        self.crowded = crowded
        self.members = []  # dicts: name, points, size, rank, ids
        self._allowed = []      # points where a multi-way mitre is meant
        self._node_list = None

    # -- geometry helpers --------------------------------------------------
    def add(self, name, points, size, rank, former=None,
            through=(False, False)):
        """One member. `points` are the CORNERS of its centreline.

        `through` = (first, last): this member runs THROUGH the node at that
        end. It is capped there -- drawn past the node, flush with the
        outsides of the ends meeting it -- copes to none of them, and each
        of them is coped to it. A node of three or more ends needs one."""
        pts = [tuple(float(c) for c in p) for p in points]
        if len(pts) < 2:
            raise ValueError(f"{name}: a member needs two ends")
        through = tuple(bool(t) for t in through)
        if len(through) != 2:
            raise ValueError(f"{name}: through is (first end, last end)")
        self.members.append(dict(name=name, points=pts, size=size, rank=rank,
                                 former=former or S.BRACE_FORMER,
                                 through=through))
        self._node_list = None
        return self.members[-1]

    def allow_mitre(self, point):
        """Build the node at `point` as mitres although three or more ends
        meet there and nothing runs through -- the cut leaves whatever the
        planes do not reach, so this is for a caller who has looked."""
        self._allowed.append(tuple(float(c) for c in point))
        self._node_list = None

    def pair(self, name, points, size, rank, former=None,
             through=(False, False)):
        """The member and its mirror image, one per side.

        Built as two members rather than mirrored, because each side is its
        own length of tube with its own label in the shop, and because a
        cut list that says 'two of these' has to have two of them.
        """
        out = []
        for side, tag in ((1.0, "L"), (-1.0, "R")):
            mirrored = [(x, side * y, z) for (x, y, z) in points]
            out.append(self.add(f"{name} {tag}", mirrored, size, rank,
                                former, through))
        return out

    # -- coping ------------------------------------------------------------
    @staticmethod
    def _arc_polyline(points, radius, per_corner=6):
        """The centreline as the METAL follows it, not as it was typed.

        A corner is where two straights would meet; the tube turns short of
        it on a former, and with a 152 mm former on a hoop the metal is 63 mm
        from the corner. Testing joints against the corners says two members
        meet where there is nothing but air — which is how a brace came to be
        attached to a point the hoop does not pass through.
        """
        if len(points) < 3 or radius <= 0.0:
            return list(points)

        def sub(a, b):
            return tuple(a[i] - b[i] for i in range(3))

        def add(a, b):
            return tuple(a[i] + b[i] for i in range(3))

        def scale(a, k):
            return tuple(a[i] * k for i in range(3))

        def unit(a):
            n = math.sqrt(sum(c * c for c in a))
            return scale(a, 1.0 / n) if n > 1e-12 else a

        out = [points[0]]
        for i in range(1, len(points) - 1):
            prev, corner, nxt = points[i - 1], points[i], points[i + 1]
            u, v = unit(sub(prev, corner)), unit(sub(nxt, corner))
            cosang = max(-1.0, min(1.0, sum(u[k] * v[k] for k in range(3))))
            half = math.acos(cosang) / 2.0
            if half <= 1e-9 or abs(half - math.pi / 2.0) < 1e-9:
                out.append(corner)
                continue
            tangent = radius / math.tan(half)   # back off along each straight
            a = add(corner, scale(u, tangent))
            b = add(corner, scale(v, tangent))
            out.append(a)
            # The arc between them, sampled: good enough to answer "does this
            # member pass through that end", which is all this is for.
            for k in range(1, per_corner):
                t = k / float(per_corner)
                # a quadratic Bezier through the corner is within a few
                # tenths of a true arc at these radii
                p0 = add(scale(a, (1 - t) ** 2), scale(corner, 2 * (1 - t) * t))
                out.append(add(p0, scale(b, t * t)))
            out.append(b)
        out.append(points[-1])
        return out

    def _metal(self, member):
        """The member's centreline where the metal actually runs."""
        if "metal" not in member:
            member["metal"] = self._arc_polyline(self._capped(member),
                                                 member["former"])
        return member["metal"]

    @staticmethod
    def _segments(member):
        pts = member["points"]
        return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]

    @staticmethod
    def _segment_distance(a0, a1, b0, b1):
        """Shortest distance between two 3D segments."""
        def sub(p, q):
            return tuple(p[i] - q[i] for i in range(3))

        def dot(p, q):
            return sum(p[i] * q[i] for i in range(3))

        u, v, w = sub(a1, a0), sub(b1, b0), sub(a0, b0)
        a, b, c = dot(u, u), dot(u, v), dot(v, v)
        dd, e = dot(u, w), dot(v, w)
        den = a * c - b * b
        if den < 1e-12:
            sc, tc = 0.0, (e / c if c > 1e-12 else 0.0)
        else:
            sc = max(0.0, min(1.0, (b * e - c * dd) / den))
            tc = max(0.0, min(1.0, (a * e - b * dd) / den))
        # One refinement pass, since clamping one end moves the other.
        if c > 1e-12:
            tc = max(0.0, min(1.0, (b * sc + e) / c))
        if a > 1e-12:
            sc = max(0.0, min(1.0, (b * tc - dd) / a))
        p = tuple(a0[i] + sc * u[i] for i in range(3))
        q = tuple(b0[i] + tc * v[i] for i in range(3))
        return math.dist(p, q)

    @staticmethod
    def _closest_on(points, e):
        """Closest point on a polyline to `e`, as (distance, arc length along
        the polyline, total length)."""
        best, at, total = None, 0.0, 0.0
        run = 0.0
        for i in range(len(points) - 1):
            a, b = points[i], points[i + 1]
            ab = tuple(b[k] - a[k] for k in range(3))
            ll = sum(c * c for c in ab)
            t = 0.0 if ll < 1e-12 else max(0.0, min(1.0, sum(
                (e[k] - a[k]) * ab[k] for k in range(3)) / ll))
            q = tuple(a[k] + t * ab[k] for k in range(3))
            dist = math.dist(e, q)
            seg = math.sqrt(ll)
            if best is None or dist < best:
                best, at = dist, run + t * seg
            run += seg
        return best, at, run

    # -- nodes -------------------------------------------------------------
    @staticmethod
    def _r(m):
        return S.OD[m["size"]] / 2.0

    def nodes(self):
        """Where member ENDS meet: [{point, ends: [(member, 0|-1)], through:
        [members running on past it], cap: the member capped across it or
        None, r: the largest radius ending there}]. Two ends are one node
        when they are closer than the sum of their radii."""
        if self._node_list is not None:
            return self._node_list
        out = []
        for m in self.members:
            rm = self._r(m)
            for idx in (0, -1):
                e = m["points"][idx]
                for n in out:
                    if math.dist(e, n["point"]) < rm + n["r"]:
                        n["ends"].append((m, idx))
                        n["r"] = max(n["r"], rm)
                        break
                else:
                    out.append({"point": e, "r": rm, "ends": [(m, idx)]})
        for n in out:
            enders = [m for m, _ in n["ends"]]
            n["cap"] = None
            caps = [m for m, idx in n["ends"] if m["through"][idx]]
            if len(caps) > 1:
                raise FrameError(
                    f"node at {_fmt(n['point'])}: "
                    f"{' and '.join(c['name'] for c in caps)} are each said "
                    f"to run through it, and one member runs through a node")
            if caps:
                n["cap"] = caps[0]
            n["through"] = []
            for o in self.members:
                if any(o is m for m in enders):
                    continue
                ro = self._r(o)
                dist, at, total = self._closest_on(
                    self._arc_polyline(o["points"], o["former"]), n["point"])
                if dist is not None and dist <= ro + n["r"] and \
                        ro < at < total - ro:
                    n["through"].append(o)
        if self.crowded == "cap":
            # The caller asked for it: the member tacked first at a crowded
            # node runs through it.
            for n in out:
                if len(n["ends"]) < 3 or n["cap"] is not None or \
                        n["through"]:
                    continue
                m, idx = min(n["ends"], key=lambda e: e[0]["rank"])
                t = list(m["through"])
                t[idx] = True
                m["through"] = tuple(t)
                m.pop("metal", None)
                n["cap"] = m
        self._node_list = out
        return out

    def _node_of(self, m, idx):
        for n in self.nodes():
            for o, j in n["ends"]:
                if o is m and j == idx:
                    return n
        return None

    def _cap_length(self, m, idx):
        """How far a capped end is drawn past its node: to the far side of
        the OTHER ends there (each one's radius past where it ends, along
        the capped member's way out: an end a little short of the node, as
        a bigger tube raised to keep its underside flush, counts that much
        less), so its end face is flush with their outsides and no cope
        against it runs off its end."""
        n = self._node_of(m, idx)
        e = m["points"][idx]
        q = m["points"][1 if idx == 0 else -2]
        d = [a - b for a, b in zip(e, q)]
        ln = math.sqrt(sum(c * c for c in d)) or 1.0
        out = [c / ln for c in d]
        others = [sum((a - b) * c for a, b, c in zip(o["points"][j], e, out))
                  + self._r(o) for o, j in n["ends"] if o is not m]
        return max(0.0, max(others)) if others else 0.0

    def _capped(self, m):
        """The member's corners with each capped end drawn past its node."""
        pts = list(m["points"])
        if not any(m["through"]):
            return pts
        first, last = m["through"]
        if first:
            pts[0] = tuple(self._step(pts[0], pts[1],
                                      self._cap_length(m, 0)))
        if last:
            pts[-1] = tuple(self._step(pts[-1], pts[-2],
                                       self._cap_length(m, -1)))
        return pts

    @staticmethod
    def _step(a, b, by):
        """`a` moved `by` AWAY from `b`."""
        d = [b[i] - a[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        if n < 1e-9:
            return list(a)
        return [a[i] - d[i] / n * by for i in range(3)]

    def audit(self):
        """Refuse what would build wrong, before anything is built: a node
        where three or more ends meet with nothing running through it. (A
        `through` at an end nothing else reaches -- a sub-frame built from
        some of the members -- is simply not drawn past it.)"""
        problems = []
        for n in self.nodes():
            enders = [m["name"] for m, _ in n["ends"]]
            if len(n["ends"]) < 3 or n["cap"] is not None or n["through"]:
                continue
            if self.crowded == "mitre" or any(
                    math.dist(n["point"], a) < 2.0 * n["r"]
                    for a in self._allowed):
                continue
            problems.append(
                f"node at {_fmt(n['point'])}: {len(enders)} ends meet "
                f"({', '.join(enders)}) and no member runs through it. A "
                f"mitre is a plane between TWO tubes; with {len(enders)} the "
                f"part of a cross-section no plane reaches stands past the "
                f"node as a fin. Run one of them THROUGH this node -- "
                f"through=(first, last) on its add() caps that end flush "
                f"across the node, or bend it through -- and the others are "
                f"coped to it. Frame(d, crowded='cap') runs the member tacked "
                f"first at each such node through it; allow_mitre("
                f"{_fmt(n['point'])}) builds the mitres anyway.")
        if problems:
            raise FrameError("the frame cannot be built as drawn:\n  "
                             + "\n  ".join(problems))

    def _meet_outside(self, m, idx, o, cap):
        """How deep the ends of `m` and `o` at a capped node still overlap
        OUTSIDE the capping member, in mm (None: the cap keeps them apart).
        Where they do, the later of them is coped to the earlier as well."""
        rc = self._r(cap)
        line = self._metal(cap)
        rm, ro = self._r(m), self._r(o)
        oidx = 0 if math.dist(o["points"][0], m["points"][idx]) < \
            math.dist(o["points"][-1], m["points"][idx]) else -1

        def axis(mem, j, reach):
            a = mem["points"][j]
            b = mem["points"][1 if j == 0 else -2]
            L = math.dist(a, b)
            k = max(1, int(min(reach, L)))
            pts = []
            for s in range(k + 1):
                t = s / float(k) * min(reach, L) / L
                q = tuple(a[i] + (b[i] - a[i]) * t for i in range(3))
                if self._closest_on(line, q)[0] > rc:
                    pts.append(q)
            return pts

        reach = 4.0 * max(rm, ro, rc)
        mine, theirs = axis(m, idx, reach), axis(o, oidx, reach)
        if not mine or not theirs:
            return None
        depth = rm + ro - min(math.dist(p, q) for p in mine for q in theirs)
        return depth if depth > 0.5 else None

    def fit(self, m, other):
        """How does `m` meet `other` -- "against", "mitre", or None?

        A member whose end lands on a neighbour's SIDE wants a fishmouth; one
        that meets a neighbour END TO END wants a mitre, because there is no
        round side to cut into. Which it is is a question about the NODES,
        and it has to be asked here: the tubes are drawn past their nodes, so
        in the geometry a corner and a tee look alike.
        """
        rm = self._r(m)
        rn = self._r(other)
        theirs = self._metal(other)
        for idx in (0, -1):
            e = m["points"][idx]
            node = self._node_of(m, idx)
            cap = node["cap"] if node else None
            if cap is not None:
                # A capped node: the cap copes to none of the ends there,
                # each of them copes to the cap, and to an earlier end only
                # where the two still meet outside it.
                if cap is m:
                    continue
                if cap is other:
                    return "against"
                if any(o is other for o, _ in node["ends"]):
                    if self._meet_outside(m, idx, other, cap) is not None:
                        return "against"
                    continue
            dist, at, total = self._closest_on(theirs, e)
            if dist is None or dist > rm + rn:
                continue
            # Clear of the neighbour's own ends means it runs PAST: a side to
            # land on. At one of its ends, the two stop together: a corner.
            if rn < at < total - rn:
                return "against"
            # Unless a third tube runs THROUGH the node: then both ends land
            # on its side and are coped to it, and they do not meet each
            # other at all. Called a mitre, the two on opposite sides of
            # that tube are refused ("in line"), and a few degrees off line
            # the mitre is accepted and its member is drawn a diameter long
            # past the node, standing proud of the frame.
            if self._runs_through(e, rm, m):
                continue
            return "mitre"
        return None

    def _runs_through(self, e, rm, m):
        """Does a member `m` copes to (lower rank) run past the point `e`,
        close enough for `m`'s end to land on its side?"""
        for o in self.members:
            if o is m or o["rank"] >= m["rank"]:
                continue
            ro = S.OD[o["size"]] / 2.0
            dist, at, total = self._closest_on(self._metal(o), e)
            if dist is not None and dist <= rm + ro and ro < at < total - ro:
                return True
        return False

    def meets(self, m, other):
        return self.fit(m, other) is not None

    def joints(self, m):
        """What `m` is cut against: ([against], [mitre]) members. Everything
        of LOWER rank it meets -- the order a frame is tacked up in, and
        what stops two members eating each other -- and, whatever its rank,
        the member capped across a node `m` ends at."""
        caps, cluster, against, mitre = [], [], [], []
        ends_at = {}       # neighbour -> how deep it overlaps m past a cap
        for idx in (0, -1):
            n = self._node_of(m, idx)
            if n is None or n["cap"] is None or n["cap"] is m:
                continue
            for o, _ in n["ends"]:
                if o is not m and o is not n["cap"]:
                    depth = self._meet_outside(m, idx, o, n["cap"])
                    if depth is not None:
                        ends_at[id(o)] = depth
        for o in self.members:
            if o is m:
                continue
            kind = self.fit(m, o)
            if kind is None:
                continue
            capped_for_m = any(
                n["cap"] is o and any(x is m for x, _ in n["ends"])
                for n in self.nodes())
            if o["rank"] >= m["rank"] and not capped_for_m:
                continue
            if capped_for_m:
                caps.append(o)
            elif kind == "against" and id(o) in ends_at:
                cluster.append(o)
            else:
                (against if kind == "against" else mitre).append(o)
        # In ORDER: the cap first -- the cut every end at its node is sure to
        # need, and a cope that removes nothing is refused -- then the ends
        # it still meets past the cap, deepest overlap first (cut shallow
        # first, the kernel was seen to fail a cut that a deeper one before
        # it makes trivial).
        cluster.sort(key=lambda o: -ends_at[id(o)])
        return caps + cluster + against, mitre

    # -- building ----------------------------------------------------------
    def _mitred_ends(self, m):
        """Which of `m`'s ENDS are MITRED, as (first, last).

        Only a mitred end may be drawn long, and the reason is worth keeping:
        a mitre is a PLANE, and it takes everything past itself, overrun and
        all. A cope is a SADDLE cut from the node outward — on two tubes of
        one diameter its horns reach only to the node — so an overrun on a
        coped end is not removed by anything and stands proud of the frame.
        That is exactly what four hoop feet did.
        """
        rm = S.OD[m["size"]] / 2.0
        first = last = False
        for o in self.members:
            if o is m or o["rank"] >= m["rank"]:
                continue
            if self.fit(m, o) != "mitre":
                continue
            theirs = self._metal(o)
            rn = S.OD[o["size"]] / 2.0
            for idx, e in ((0, m["points"][0]), (-1, m["points"][-1])):
                node = self._node_of(m, idx)
                if node is not None and node["cap"] is not None:
                    continue    # a capped node is coped, never mitred
                dist, at, total = self._closest_on(theirs, e)
                if dist is not None and dist < rm + rn:
                    if idx == 0:
                        first = True
                    else:
                        last = True
        return first, last

    @staticmethod
    def _drawn_long(points, od, ends):
        """The path the tube is SWEPT along: a diameter past each END THAT
        WILL BE CUT.

        A mitre is a plane through the node, and a plane through the very end
        of a tube shaves a wedge off it instead of cutting it — so the metal
        has to reach past the node and be trimmed back, which is how a frame
        is built. The NODES stay as they are: they are the topology.
        """
        def step(a, b, by):
            import math
            d = [b[i] - a[i] for i in range(3)]
            n = math.sqrt(sum(c * c for c in d))
            if n < 1e-9:
                return list(a)
            return [a[i] - d[i] / n * by for i in range(3)]

        out = list(points)
        if ends[0]:
            out[0] = step(points[0], points[1], od)
        if ends[1]:
            out[-1] = step(points[-1], points[-2], od)
        return out

    def build(self, log=None):
        """Build every member and its joints in the active part, as ONE
        `batch`: the paths, the pipes on them and the copes, the ids passed
        by `$ref`, so the part regenerates once at the end instead of once
        per feature (on the FS EV frame, ~250 regenerations). Refuses a node
        `audit` refuses before anything is sent."""
        self.audit()
        calls, what = [], []

        def call(feature, label):
            calls.append({"method": "add_feature",
                          "params": {"feature": feature}})
            what.append(label)
            return len(calls)          # the 1-based index $ref names

        for m in self.members:
            path = self._capped(m)
            path = self._drawn_long(path, S.OD[m["size"]],
                                    self._mitred_ends(m))
            m["_path_call"] = call({
                "type": "Curve3D", "name": f"{m['name']} CL",
                "kind": "bent_path", "radius": m["former"],
                "points": [list(p) for p in path]}, m["name"] + " centreline")
            m["_pipe_call"] = call({
                "type": "Pipe", "name": m["name"],
                "path_id": {"$ref": m["_path_call"]},
                "outer_diameter": S.OD[m["size"]],
                "wall_thickness": S.WALL[m["size"]]}, m["name"])

        copes, fits = 0, []
        for m in self.members:
            against, mitre = self.joints(m)
            if not against and not mitre:
                continue
            call({"type": "Cope", "name": f"Fit {m['name']}",
                  "member_id": {"$ref": m["_pipe_call"]},
                  "against": [{"$ref": o["_pipe_call"]} for o in against],
                  "mitre": [{"$ref": o["_pipe_call"]} for o in mitre],
                  "gap": S.WELD_GAP}, f"fit {m['name']}")
            copes += 1
            fits.append((m, against, mitre))

        try:
            r = d_batch(self.d, calls)
        except Exception as e:      # the refusal names the call by number
            import re
            got = re.search(r"batch call (\d+)", str(e))
            who = what[int(got.group(1)) - 1] if got else "the frame"
            raise FrameError(f"{who}: {e}") from e
        ids = [row.get("id") for row in r["results"]]
        for m in self.members:
            m["path_id"] = ids[m["_path_call"] - 1]
            m["pipe_id"] = ids[m["_pipe_call"] - 1]
        self._check(r, "the frame")
        if log:
            for m, against, mitre in fits:
                log(f"    {m['name']}: {len(against)} coped, "
                    f"{len(mitre)} mitred")
        return copes

    @staticmethod
    def _check(result, what):
        from lobole.errors import raise_for_regen
        if result.get("error"):
            raise FrameError(f"{what}: {result['error']}")
        raise_for_regen(result, what)


def d_batch(d, calls):
    """One `batch`, with a timeout a whole frame's one regeneration fits in
    (the client's default is a single call's)."""
    return d.request("batch", {"calls": calls}, timeout=1800.0)
