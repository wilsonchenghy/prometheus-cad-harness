"""Hinged doors for shells and armour: a door (a group of plates and the liner they are glued to) turning on a pin
along a seam, driven by a servo, against a frame (the plates that stay).

    h = Hinge(p0, p1, door_dir, out_dir)        # the axis p0 -> p1 at the seam; door_dir: square to the axis, along
                                                 #  the surface toward the door; out_dir: outward from the surface
    plate = plate - h.groove()                   # every plate and liner on both sides, near the axis
    ks = h.knuckles(door_glue=door_liner, frame_glue=frame_liner)   # {name: (shape, "door" | "frame")}
    pin = h.pin()
    sv = h.servo(end=1, glue=frame_liner, horn_glue=door_liner)     # the servo on the axis past one end
    moved = h.swing(shape, deg)                  # a door part turned open

Why the axis sits at the seam, at most a couple of millimetres under the surface: a door opening 60-120 deg on an axis
deep under its plates swings its edge into the frame's (the edge's height over the axis sweeps sideways). On a shallow
axis the plates' edges are cut back round it (``groove``, radius r + gap) and the knuckles fill the groove: a hinge
line like a piano hinge's, and the door clears the frame to ~120 deg. Pick the seam where the surface is nearly
straight along the axis (``straightness``): a curved one puts the axis deep in its middle.

The servo is coaxial (direct drive, as the chest's flaps): its output on the axis past one end of the knuckles, its
case reaching in under the frame; the horn's arm points at the door and a tab from it is glued under the door. The
load is the door's weight about the axis over the travel (``load``).
"""
import math

import numpy as np
from build123d import Align, Axis, Box, Compound, Cylinder, Location, Plane, Pos, Rot

_C_MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _largest(s):
    sols = s.solids() if hasattr(s, "solids") else [s]
    sols = [x for x in sols if x.volume > 1e-6]
    return max(sols, key=lambda x: x.volume) if sols else None


def _holding(s, point):
    """the solid of ``s`` that holds ``point`` (else the largest)"""
    from build123d import Vector
    sols = [x for x in (s.solids() if hasattr(s, "solids") else [s]) if x.volume > 1e-6]
    for x in sols:
        try:
            if x.is_inside(Vector(*point)):
                return x
        except Exception:                                                  # noqa: BLE001
            pass
    return max(sols, key=lambda x: x.volume) if sols else None


def straightness(points):
    """how far a seam (points along it, in order) bulges from the line through its ends (mm, max over the points)"""
    P = np.asarray(points, float)
    U = _unit(P[-1] - P[0])
    Q = P - P[0]
    Q = Q - np.outer(Q @ U, U)
    return float(np.linalg.norm(Q, axis=1).max())


class Hinge:
    def __init__(self, p0, p1, door_dir, out_dir, r=2.5, pin_r=1.0, gap=0.4, n=5, margin=8.0, name="hinge"):
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        self.L = float(np.linalg.norm(self.p1 - self.p0))
        self.U = _unit(self.p1 - self.p0)
        o = np.asarray(out_dir, float)
        self.o = _unit(o - self.U * (self.U @ o))
        s = np.cross(self.o, self.U)
        self.s = s if s @ np.asarray(door_dir, float) > 0 else -s       # toward the door, square to U and o
        self.W = np.cross(self.s, self.o)                                # turning +deg about W takes s toward o
        self.r, self.pin_r, self.gap, self.n, self.margin, self.name = r, pin_r, gap, n, margin, name

    # ------------------------------------------------------------------ frames and motion
    def at(self, t, x=None):
        """a Location on the axis at t mm from p0, z along the axis, x along ``x`` (default: toward the door)"""
        x = self.s if x is None else _unit(x)
        return Location(Plane(origin=tuple(self.p0 + self.U * t), x_dir=tuple(x), z_dir=tuple(self.U)))

    def swing(self, shape, deg):
        """``shape`` turned ``deg`` open about the axis (the door's side toward the outside)"""
        if not deg:
            return shape
        return shape.rotate(Axis(tuple(self.p0), tuple(self.W)), deg)

    # ------------------------------------------------------------------ parts
    def groove(self, extra=0.0):
        """the cylinder (r + gap) round the whole axis to cut out of every plate and liner on both sides"""
        return self.at(-extra) * Cylinder(self.r + self.gap, self.L + 2 * extra, align=_C_MIN)

    def spans(self):
        """[(t0, t1, side)]: n knuckles along the axis, the frame's at both ends, gaps between them"""
        t, step = self.margin, (self.L - 2 * self.margin) / self.n
        return [(t + i * step + (self.gap / 2 if i else 0), t + (i + 1) * step - (self.gap / 2 if i < self.n - 1 else 0),
                 "frame" if i % 2 == 0 else "door") for i in range(self.n)]

    def knuckles(self, door_glue, frame_glue, leaf=24.0, depth=8.0, only=None):
        """{name: (shape, side)}: each knuckle a barrel on the axis, a web under it and a leaf running along the
        surface to its own side under that side's plates and liner (``*_glue``: their union), cut to them (it is glued
        there) and bored for the pin. The leaf starts past the groove, so nothing but barrels sits in it"""
        out = {}
        for i, (t0, t1, side) in enumerate(self.spans()):
            if only is not None and i != only:
                continue
            sgn = 1.0 if side == "door" else -1.0
            glue = door_glue if side == "door" else frame_glue
            h = t1 - t0
            side_dir = self.s * sgn

            def box(a0, a1, o0, o1):
                c = self.p0 + self.U * (t0 + h / 2) + side_dir * (a0 + a1) / 2 + self.o * (o0 + o1) / 2
                return Location(Plane(origin=tuple(c), x_dir=tuple(side_dir), z_dir=tuple(self.o))) * \
                    Box(a1 - a0, h, o1 - o0)
            barrel = self.at(t0) * Cylinder(self.r, h, align=_C_MIN)
            web = box(0.0, self.r + self.gap + 1.0, -depth, -1.5)
            slab = box(self.r + self.gap, leaf, -depth, 0.0)       # (no higher than the axis: under the plates)
            centre = self.p0 + self.U * (t0 + h / 2) + side_dir * 1.0 - self.o * 1.0
            k = barrel + web + slab
            # cut only by the glue's solids that reach the knuckle (a B-spline boolean costs seconds to minutes; most
            # plates of a half are nowhere near its hinge)
            kb = k.bounding_box()
            near = [x for x in (glue.solids() if hasattr(glue, "solids") else [glue])
                    if not (x.bounding_box().min.X > kb.max.X or x.bounding_box().max.X < kb.min.X or
                            x.bounding_box().min.Y > kb.max.Y or x.bounding_box().max.Y < kb.min.Y or
                            x.bounding_box().min.Z > kb.max.Z or x.bounding_box().max.Z < kb.min.Z)]
            for x in near:
                k = k - x
            # (Oct 17, part_audit: where a plate dips to within a hair of the leaf's underside the cut left a skin
            #  0.07 mm thick - the leaf's bottom 1.2 mm taken off wherever a plate comes within 1 mm of it)
            bottom = box(self.r + self.gap, leaf, -depth, -depth + 1.2)
            dn = Pos(*(-self.o * 1.0))
            for x in near:
                try:
                    k = k - bottom.intersect(dn * x)
                except Exception:                    # noqa: BLE001
                    pass
            k = _holding(k, centre)
            k = k - self.at(t0 - 1) * Cylinder(self.pin_r + (0.15 if side == "door" else 0.0), h + 2, align=_C_MIN)
            out[f"{self.name}_knuckle{i}"] = (_holding(k, centre), side)
        return out

    def pin(self):
        """the steel pin through every knuckle (a press fit in the frame's, the door's turn on it)"""
        sp = self.spans()
        t0, t1 = sp[0][0], sp[-1][1]
        return self.at(t0) * Cylinder(self.pin_r, t1 - t0, align=_C_MIN)

    def servo(self, model, build, end=1, glue=None, horn_glue=None, deg=0.0, body_dir=None, clearance=0.4):
        """the servo on the axis just past one ``end`` (0: p0, 1: p1) of the knuckles, its output toward them: (servo
        posed with its horn turned ``deg`` with the door, bracket glued to ``glue``, horn tab glued to ``horn_glue``).
        ``model`` the catalogue dict (pcad.SG90), ``build`` its shape function (pcad.sg90)."""
        sp = self.spans()
        z_top = model["horn_z"][1] + 0.8                    # the horn's face to the knuckle's end: 0.8 mm
        if end == 1:
            origin = self.p0 + self.U * (sp[-1][1] + z_top)
            axis = -self.U
        else:
            origin = self.p0 + self.U * (sp[0][0] - z_top)
            axis = self.U
        bd = -self.o if body_dir is None else _unit(body_dir)
        bd = _unit(bd - axis * (axis @ bd))
        from pcad import joint_frame
        loc = joint_frame(tuple(origin), axis=tuple(axis), body_dir=tuple(bd))
        _x = lambda p: np.array([p.X, p.Y, p.Z])
        X = _x((loc * Pos(1, 0, 0)).position) - origin
        Y = _x((loc * Pos(0, 1, 0)).position) - origin
        # the horn points at the door at rest; turning the door +deg about W turns it about the servo's own z
        horn0 = math.degrees(math.atan2(self.s @ Y, self.s @ X))
        zs = float(np.cross(X, Y) @ self.W)                 # +1 if the servo's z is along W
        sv = loc * build(horn=True, horn_angle=horn0 + math.copysign(deg, zs))
        parts = {f"{self.name}_servo": sv}
        if glue is not None:                                 # a block round the case's tabs, up into the frame's glue
            tz0, tz1 = model["tab_z"]
            bx0, bx1 = model["tab_x"]
            blk = Pos((bx0 + bx1) / 2, 0, (tz0 + tz1) / 2 - 1.5) * Box(bx1 - bx0 + 4, 2 * model["body_half_y"] + 6,
                                                                    tz1 - tz0 + 3)
            up = Pos((bx0 + bx1) / 2, 0, (tz0 + tz1) / 2 - 1.5) * Box(bx1 - bx0 + 4, 30.0, 6.0)
            b = loc * (blk + up) - loc * build(clearance=clearance) - glue
            b = _largest(b)
            if b is not None:
                parts[f"{self.name}_bracket"] = b
        if horn_glue is not None:                            # a tab on the horn's arm, out to the door's glue
            hz0, hz1 = model["horn_z"]
            hl = loc * Rot(0, 0, horn0)
            tab = hl * (Pos(model["horn_r"] - 3.0, 0, hz1) * Box(10.0, 7.0, 2.5, align=_C_MIN))
            mid = _x((hl * Pos(model["horn_r"] - 3.0, 0, hz1 + 1.2)).position)
            riser = Location(Plane(origin=tuple(mid), x_dir=tuple(self.U), z_dir=tuple(self.o))) * \
                Box(2.5, 7.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            t = _largest(tab + riser - horn_glue)
            if t is not None:
                parts[f"{self.name}_horn_tab"] = self.swing(t, deg)
        return parts, horn0, loc

    def load(self, door_shapes, travel, density=1.27, extra=1.1):
        """the worst torque (N m) the door's weight puts on the axis over ``travel`` (deg list), parts of PETG
        (g/cm3) with ``extra`` for paint and glue, gravity -z"""
        worst = 0.0
        for a in travel:
            tq = 0.0
            for sh in door_shapes:
                m = sh.volume / 1000.0 * density * extra / 1000.0
                c = sh.center()
                c = self.swing(Pos(c.X, c.Y, c.Z) * Box(0.1, 0.1, 0.1), a).center()
                arm = np.array([c.X, c.Y, c.Z]) - self.p0
                tq += float(np.cross(arm, np.array([0.0, 0.0, -9.81 * m])) @ self.W) / 1000.0
            worst = max(worst, abs(tq))
        return worst


# ------------------------------------------------------------------------------------------- the four-bar drive
class FourBar:
    """A servo driving a door through a link, in the plane square to the hinge axis: (a, b) mm, a along the surface
    toward the door (Hinge.s), b outward (Hinge.o), the hinge axis at (0, 0). The door's lever: its pin at r2 from the
    axis at angle phi0 (deg, at rest) turning with the door; the servo's shaft at S, its horn pin at r1 (a horn hole),
    angle psi; the link (length Lc) between the two pins. For a shallow hinge (the servo's 12 mm case cannot sit on
    an axis 1 mm under the surface) the servo goes deeper, under the frame's liner."""

    def __init__(self, S, r1, r2, phi0, Lc, psi0):
        self.S, self.r1, self.r2, self.phi0, self.Lc, self.psi0 = np.asarray(S, float), r1, r2, phi0, Lc, psi0

    def lever(self, alpha):
        t = math.radians(self.phi0 + alpha)
        return np.array([self.r2 * math.cos(t), self.r2 * math.sin(t)])

    def crank(self, psi):
        t = math.radians(psi)
        return self.S + self.r1 * np.array([math.cos(t), math.sin(t)])

    def psi(self, alpha, prev=None):
        """the horn's angle (deg) that puts the door at ``alpha``: the circle-circle solution nearest ``prev``"""
        D = self.lever(alpha)
        d = float(np.linalg.norm(D - self.S))
        if d > self.r1 + self.Lc or d < abs(self.r1 - self.Lc):
            return None
        a = (self.r1 ** 2 - self.Lc ** 2 + d ** 2) / (2 * d)
        h = math.sqrt(max(self.r1 ** 2 - a ** 2, 0.0))
        e = (D - self.S) / d
        n = np.array([-e[1], e[0]])
        cands = [self.S + e * a + n * h, self.S + e * a - n * h]
        angs = [math.degrees(math.atan2(*(c - self.S)[::-1])) for c in cands]
        ref = self.psi0 if prev is None else prev
        return min(angs, key=lambda x: abs((x - ref + 180) % 360 - 180))

    def sweep(self, travel, n=17):
        """[(alpha, psi)] over the travel, psi unwrapped; None if the linkage locks somewhere"""
        out, prev = [], None
        for al in np.linspace(travel[0], travel[1], n):
            p = self.psi(al, prev)
            if p is None:
                return None
            if prev is not None:
                p = prev + ((p - prev + 180) % 360 - 180)
            out.append((float(al), p))
            prev = p
        return out

    def transmission(self, alpha, psi):
        """(angle at the lever between link and lever's tangent-normal, angle at the horn): 90 is ideal"""
        D, C = self.lever(alpha), self.crank(psi)
        link = D - C
        lv = D
        hn = C - self.S
        ang = lambda u, v: math.degrees(math.acos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1)))
        return ang(link, lv), ang(link, hn)

    def torque_ratio(self, alpha, psi):
        """servo torque per unit door torque at this pose (virtual work: d alpha / d psi)"""
        da = 0.5
        p2 = self.psi(alpha + da, psi)
        if p2 is None:
            return float("inf")
        p2 = psi + ((p2 - psi + 180) % 360 - 180)
        return abs(da / (p2 - psi)) if p2 != psi else float("inf")

    @staticmethod
    def design(travel, allowed, horn_rs=(8.0, 10.0, 12.0, 14.0), servo_travel=170.0, box=((-40, -6), (-26, -8)),
               step=2.0, max_ratio=1.2, n=17):
        """search a linkage that moves the door over ``travel`` (deg) within the servo's travel, every pin and link
        point at every pose passing ``allowed(points_ab, alpha) -> bool per point`` (the caller's keep-out: liners,
        wearer), servo torque per door torque at most ``max_ratio``, best worst transmission angle. Vectorised over the
        horn's starting angle and the travel (numpy): ~2 s a door. Returns the FourBar or None"""
        als = np.linspace(travel[0], travel[1], n)
        psi0s = np.radians(np.arange(0, 360, 15.0))
        best, best_score = None, -1.0
        u = np.linspace(0.0, 1.0, 7)
        for sa in np.arange(box[0][0], box[0][1] + 0.01, step):
            for sb in np.arange(box[1][0], box[1][1] + 0.01, step):
                S = np.array([sa, sb])
                for r1 in horn_rs:
                    C0 = S + r1 * np.c_[np.cos(psi0s), np.sin(psi0s)]                    # (k, 2)
                    for r2 in (8.0, 10.0, 12.0, 14.0):
                        for phi0 in range(-170, -40, 10):
                            t = np.radians(phi0 + als)
                            D = r2 * np.c_[np.cos(t), np.sin(t)]                          # (n, 2)
                            Lc = np.linalg.norm(D[0] - C0, axis=1)                        # (k,)
                            ok = Lc >= 6.0
                            # circle (S, r1) with circle (D_a, Lc): both solutions, for every alpha and psi0
                            dv = D[:, None, :] - S                                        # (n, 1, 2)
                            dd = np.linalg.norm(dv, axis=-1)                              # (n, 1)
                            aa = (r1 ** 2 - Lc[None] ** 2 + dd ** 2) / (2 * dd)           # (n, k)
                            h2 = r1 ** 2 - aa ** 2
                            ok &= (h2 >= 0).all(0)
                            if not ok.any():
                                continue
                            hh = np.sqrt(np.clip(h2, 0, None))
                            e = dv / dd[..., None]
                            nrm = np.stack([-e[..., 1], e[..., 0]], -1)
                            base = S + e * aa[..., None]
                            c1, c2 = base + nrm * hh[..., None], base - nrm * hh[..., None]  # (n, k, 2)
                            g1 = np.arctan2(c1[..., 1] - S[1], c1[..., 0] - S[0])
                            g2 = np.arctan2(c2[..., 1] - S[1], c2[..., 0] - S[0])
                            psi = np.empty((n, len(psi0s)))
                            prev = psi0s.copy()
                            for i in range(n):                                            # (the continuous branch)
                                d1 = (g1[i] - prev + np.pi) % (2 * np.pi) - np.pi
                                d2 = (g2[i] - prev + np.pi) % (2 * np.pi) - np.pi
                                psi[i] = prev + np.where(np.abs(d1) <= np.abs(d2), d1, d2)
                                prev = psi[i]
                            span = np.degrees(np.abs(psi[-1] - psi[0]))
                            dpsi = np.abs(np.diff(psi, axis=0))
                            ratio = np.where(dpsi > 1e-9, np.radians(als[1] - als[0]) / np.maximum(dpsi, 1e-9), np.inf)
                            ok &= (span <= servo_travel) & (ratio.max(0) <= max_ratio)
                            if not ok.any():
                                continue
                            C = S + r1 * np.stack([np.cos(psi), np.sin(psi)], -1)         # (n, k, 2)
                            link = D[:, None, :] - C
                            ang = lambda p_, q_: np.degrees(np.arccos(np.clip((p_ * q_).sum(-1) / np.linalg.norm(p_, axis=-1)
                                                                              / np.linalg.norm(q_, axis=-1), -1, 1)))
                            t1 = ang(link, np.broadcast_to(D[:, None, :], link.shape))
                            t2 = ang(link, C - S)
                            worst = np.minimum(90 - np.abs(90 - t1), 90 - np.abs(90 - t2)).min(0)   # (k,)
                            ok &= worst > best_score
                            if not ok.any():
                                continue
                            for i, al in enumerate(als[::2]):                             # (the keep-out, all at once)
                                j = 2 * i
                                pts = C[j][:, None, :] + (D[j] - C[j])[:, None, :] * u[None, :, None]   # (k, 7, 2)
                                good = np.asarray(allowed(pts.reshape(-1, 2), float(al))).reshape(len(psi0s), -1)
                                ok &= good.all(1)
                                if not ok.any():
                                    break
                            if not ok.any():
                                continue
                            kbest = int(np.argmax(np.where(ok, worst, -1)))
                            best_score = float(worst[kbest])
                            best = FourBar(S, r1, r2, phi0, float(Lc[kbest]), float(np.degrees(psi0s[kbest])))
        if best is not None:
            best.worst_transmission = best_score
        return best


def fourbar_parts(h, fb, model, build, alpha, frame_glue, link_t=3.0, lever_t=3.0, pin_r=1.0, clearance=0.4,
                  with_bracket=True):
    """the four-bar drive of hinge ``h`` at its door's last knuckle (spans()[-1] must be the door's), posed with the
    door open ``alpha`` deg: {"lever" (to union into that knuckle, at rest), "link", "pin_horn", "pin_lever",
    "servo", "bracket"} and the horn angle. The lever's plane is the knuckle's last ``lever_t`` mm, the link just past
    the knuckle's end, the horn past the link, the servo's case past that, on the axis's extension under the frame
    (``frame_glue``: the frame's liner and plates, which the bracket is cut to and glued under)."""
    from pcad import joint_frame, tapered_link
    t0, t1, side = h.spans()[-1]
    assert side == "door", "fourbar_parts: the last knuckle must be the door's"
    sgn = 1.0 if np.cross(h.U, h.s) @ h.o > 0 else -1.0       # local y of a (s, U) frame is +-o
    pl = lambda t: Location(Plane(origin=tuple(h.p0 + h.U * t), x_dir=tuple(h.s), z_dir=tuple(h.U)))
    loc2d = lambda p: (float(p[0]), float(sgn * p[1]))
    D0 = fb.lever(0.0)
    lever = pl(t1 - lever_t) * (tapered_link((0.0, 0.0), h.r, loc2d(D0), 3.0, lever_t, z0=0.0)
                                - Pos(*loc2d(D0), -1) * Cylinder(pin_r + 0.1, lever_t + 2, align=_C_MIN))
    sw = fb.sweep((0.0, alpha), n=max(2, int(abs(alpha) / 5) + 2)) if alpha else [(0.0, fb.psi0)]
    psi = sw[-1][1]
    C, D = fb.crank(psi), fb.lever(alpha)
    zl = t1 + 0.4
    hr = min(pin_r, model.get("horn_hole_d", 2 * pin_r) / 2 - 0.05)     # (the horn's screw: its hole's size)
    link = pl(zl) * (tapered_link(loc2d(C), 2.8, loc2d(D), 2.8, link_t, z0=0.0)
                     - Pos(*loc2d(C), -1) * Cylinder(hr + 0.1, link_t + 2, align=_C_MIN)
                     - Pos(*loc2d(D), -1) * Cylinder(pin_r + 0.1, link_t + 2, align=_C_MIN))
    z_horn = zl + link_t + 0.4                                   # the horn's face toward the link
    origin = h.p0 + h.U * (z_horn + model["horn_z"][1]) + h.s * fb.S[0] + h.o * fb.S[1]
    loc = joint_frame(tuple(origin), axis=tuple(-h.U), body_dir=tuple(-h.s))
    _x = lambda p: np.array([p.X, p.Y, p.Z])
    X = _x((loc * Pos(1, 0, 0)).position) - origin
    Y = _x((loc * Pos(0, 1, 0)).position) - origin
    v = h.s * (C[0] - fb.S[0]) + h.o * (C[1] - fb.S[1])
    horn = math.degrees(math.atan2(v @ Y, v @ X))
    # (the horn's hole at r1: the sg90 horn's holes are along its arm at horn_hole_r)
    servo = loc * build(horn=True, horn_angle=horn)
    # (the horn's own holes are small (SG90: 1.1 mm): its screw fits the hole, through a link bored to the same)
    hr = min(pin_r, model.get("horn_hole_d", 2 * pin_r) / 2 - 0.05)
    pin_h = pl(zl - 0.2) * Pos(*loc2d(C), 0) * Cylinder(hr, link_t + 0.6 + model["horn_z"][1] - model["horn_z"][0] + 0.4,
                                                       align=_C_MIN)
    pin_l = pl(t1 - lever_t - 0.2) * Pos(*loc2d(D), 0) * Cylinder(pin_r, lever_t + link_t + 0.8, align=_C_MIN)
    tz0, tz1 = model["tab_z"]
    bx0, bx1 = model["tab_x"]
    blk = Pos((bx0 + bx1) / 2, 0, (tz0 + tz1) / 2) * Box(bx1 - bx0 + 4, 2 * model["body_half_y"] + 5, tz1 - tz0 + 4)
    b = loc * blk
    # the riser: from the tabs out to the frame's underside, over the case (the case lies toward -s of the shaft,
    # the joint frame's x being +s), no higher than the axis's level
    tab_mid = _x((loc * Pos((bx0 + bx1) / 2, 0, (tz0 + tz1) / 2)).position)
    top = -(tab_mid - h.p0) @ h.o                                         # (up to b = 0)
    up = Location(Plane(origin=tuple(tab_mid), x_dir=tuple(h.s), z_dir=tuple(h.o))) * \
        Box(bx1 - bx0 + 4, tz1 - tz0 + 4, max(top, 1.0), align=(Align.CENTER, Align.CENTER, Align.MIN))
    inside = _x((loc * Pos((bx0 + bx1) / 2, model["body_half_y"] + 1.5, (tz0 + tz1) / 2)).position)
    # (the bracket never moves: a caller posing the door many times builds it once, with_bracket=False after)
    bracket = _holding(b + up - loc * build(clearance=clearance) - frame_glue, inside) if with_bracket else None
    # the door's parts turn with it: the lever (unioned into the knuckle by the caller) is returned at rest
    bores = pl(t0 - 1) * Cylinder(h.pin_r + 0.15, t1 - t0 + 2, align=_C_MIN) + \
        pl(t1 - lever_t - 6) * Pos(*loc2d(D0), 0) * Cylinder(pin_r + 0.1, lever_t + 7, align=_C_MIN)
    return {"lever": lever, "bores": bores, "link": link, "pin_horn": pin_h, "pin_lever": pin_l,
            "servo": servo, "bracket": bracket}, horn, psi
