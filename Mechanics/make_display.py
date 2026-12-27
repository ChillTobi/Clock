"""Clock display (4 digits, colon, days, alarms, sync) for 3 mm LEDs, as a SimpleCAD project.

    python make_display.py                  # digit height 20 mm
    python make_display.py --height 25      # any other digit height (the panel grows with it)
    python make_display.py --panel 130 55   # another size of the front panel

Writes into this folder (H = digit height):

    clock_display.obj           SimpleCAD project: the parts beside each other and the assembly "Display"
                                (clock_display_H.obj for other digit heights)
    display_H_face.stl/.step    front panel with its pillars (the STL lies with the front side down)
    display_H_grid.stl/.step    separator: one light chamber per opening or word, holes for the pillars
    display_H_inserts.stl       all transparent inserts in one print
    display_H_leds.csv          LED, light sensor, header and screw positions for the LED board
    display_H_pcb.dxf           board outline, screw holes and LED centres

Every part is a stack of extrusions, there are no cut extrusions: openings, chambers and holes are loops
in the sketches. The further layers of a part belong to its first one, so a part moves as one.
The case and the lid come from make_case.py.

Stack (z from the LED board towards the viewer): separator 0 .. GRID_T, front panel on top of it.
The inserts go into the front panel from the back, their tie bridges lie in notches. The words (days,
alarms, sync) are cut through the panel and shine themselves: a word is one insert, its letters stand
on a thin plate in a recess of the panel. The centres of O, D, A and R hang on a small stencil bridge. The pillars of
the front panel go through the separator; the LED board is screwed to the pillars from behind (M3 x 8,
self tapping) and clamps the separator and the inserts, because the pillars end PILLAR_SHORT before
the board. A light sensor looks through a round hole
left of digit 1. The edge of the front panel (RIM) is free all round: it sits in notches of the case.

The front panel slides from above into a groove in the side walls and the floor of the case. It stands out
of the case by CASE_HOLD at the top: the lid needs the same groove (CASE_GROOVE deep, SLOT_T wide,
CASE_LIP behind the front).

Coordinates: seen from the front, x = 0 on the colon, y = 0 in the middle of the digits.
The panel is centred on everything it shows, so its middle lies a little right of the colon (Display.cx).
"""
import argparse, itertools, json, math, os, sys

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType

HERE = os.path.dirname(os.path.abspath(__file__))
LED_STEP = os.path.join(os.path.dirname(HERE), "Hardware", "Display", "LED_Board.step")
SIMPLECAD = r"D:\Dokumente\Elektronik\Projekte\Python\SimpleCAD"

# ---- fixed sizes (they do not scale with the digit height)
FACE_T = 2.0            # face plate, also the height of the inserts
GRID_T = 8.0            # depth of the light chambers (a 3 mm LED is 5.3 high)
GAP = 0.8               # wall between two openings / two chambers
PLAY = 0.10             # insert smaller than its opening, each side
TIE_W, TIE_T = 1.0, 0.4             # tie bridge of the inserts
NOTCH_W, NOTCH_T = 1.3, 0.45        # its notch in the back of the face plate
LED_FLANGE = 3.8
LED_ROOM = 1.55         # wall share: room a small opening's LED body asks from its neighbour
ROOM_D = 3.9            # every chamber is at least this wide around its LED, so the flange fits
MIN_WALL = 0.8          # thinnest wall between two chambers (two lines of a 0.4 nozzle)
TEXT_H = 5.0            # words in the front panel: height of the capitals
TEXT_FONT = "Arial"     # bold, strokes thickened by TEXT_BOLDER in x and y
TEXT_BOLDER = (0.15, 0.36)          # makes the strokes 1.1 mm or more
LETTER_GAP = 0.85                   # between two letters
LETTER_WALL = 0.78                  # thinnest part of the panel inside a letter (S, E, M ...), two printed lines
STENCIL = 0.8                       # bridge that holds the centre of O, D, A, R
WORD_EDGE = 0.6                     # light chamber wider than the word, each side
WORD_PLATE = 1.3                    # plate behind the letters wider than the word, held by the separator
DIGIT_GAP = 5.9                     # least room between two digits (colon chamber and two walls)
CHAMBER_R = 2.3         # chamber around an LED
CHAMBER_EDGE = 1.3      # chamber wider than its opening
PILOT_D, BOARD_HOLE_D = 2.5, 3.2    # M3 self tapping, or cut the thread
PANEL = (120.0, 56.0)   # front panel for a digit height of 20 mm
RIM = 3.0               # edge of the front panel beyond separator and LED board, for the notches of the case
PILLAR_D, PILLAR_HOLE_D = 6.0, 6.4
PILLAR_FILLET = 0.5     # at the feet of the pillars, on the back of the front panel
HOLE_FILLET = 0.6       # at the pillar holes of the separator, makes room for the one of the pillars
PILLAR_SHORT = 0.2      # the pillars end before the LED board, so that the screws clamp the separator
PILLAR_L = GRID_T - PILLAR_SHORT
CORNER_R = 3.0
# 2x9 pin header on the back of the LED board; its solder joints need a pocket in the separator
POCKET = (24.0, 6.4, 2.5)           # width, height, depth; the header lies between the digits and the top edge
# light sensor PDIC144-6C/L378: 3 mm body with a flat lens, its flange rests on the back of the panel, the
# legs reach down to the LED board through a closed tube in the separator (no LED light gets in there)
SENSOR_HOLE_D = 3.3                 # body 3.0 ... 3.1
SENSOR_TUBE_D = 4.4                 # flange 3.8
SENSOR_FLANGE_T = 1.0
# case
CASE_WALL = 4.0
CASE_LIP = 2.0                      # wall in front of the panel
CASE_GROOVE = 2.0                   # depth of the groove in the wall
CASE_PLAY = 0.3                     # panel to the bottom of the groove, each side
CASE_HOLD = CASE_GROOVE - CASE_PLAY # how far the panel sits in the groove
SLOT_T = FACE_T + 0.3               # width of the groove
# THT pads of KiCad's LED_D3.0mm footprint: pad 1 (cathode) square, pad 2 round
PAD, PAD_PITCH = 1.8, 2.54
PAD_CLEARANCE = 0.25
PAD_EDGE = 0.7                      # pads to the edge of the LED board
SCREW_HEAD_D = 6.0                  # M3, on the solder side of the LED board


# ------------------------------------------------------------------ plane geometry
def sub(a, b): return (a[0] - b[0], a[1] - b[1])
def add(a, b): return (a[0] + b[0], a[1] + b[1])
def mul(a, s): return (a[0] * s, a[1] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1]
def cross(a, b): return a[0] * b[1] - a[1] * b[0]
def unit(a): return mul(a, 1.0 / math.hypot(*a))


def area(p):
    return 0.5 * sum(cross(p[i], p[(i + 1) % len(p)]) for i in range(len(p)))


def ccw(p):
    return list(p) if area(p) > 0 else list(p)[::-1]


def circle_poly(c, r, n=48):
    return [(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def hull(points):
    pts = sorted(set(points))

    def half(seq):
        out = []
        for p in seq:
            while len(out) > 1 and cross(sub(out[-1], out[-2]), sub(p, out[-2])) <= 1e-12:
                out.pop()
            out.append(p)
        return out[:-1]
    return half(pts) + half(pts[::-1])


def clip(poly, normal, limit):
    """The part of a convex polygon with dot(p, normal) <= limit."""
    out = []
    for i, a in enumerate(poly):
        b = poly[(i + 1) % len(poly)]
        fa, fb = dot(a, normal) - limit, dot(b, normal) - limit
        if fa <= 0:
            out.append(a)
        if fa * fb < 0:
            out.append(add(a, mul(sub(b, a), fa / (fa - fb))))
    return out


def offset(poly, d):
    """Convex polygon moved outwards by d (negative: inwards), mitred corners."""
    p = ccw(poly)
    lines = []
    for i, a in enumerate(p):
        e = unit(sub(p[(i + 1) % len(p)], a))
        n = (e[1], -e[0])
        lines.append((n, dot(a, n) + d, e))
    out = []
    for i, (n2, c2, e2) in enumerate(lines):
        n1, c1, e1 = lines[i - 1]
        det = cross(n1, n2)
        out.append(mul(n2, c2) if abs(det) < 1e-9 else
                   ((c1 * n2[1] - c2 * n1[1]) / det, (n1[0] * c2 - n2[0] * c1) / det))
    return out


def point_segment(p, a, b):
    ab = sub(b, a)
    t = max(0.0, min(1.0, dot(sub(p, a), ab) / dot(ab, ab)))
    q = add(a, mul(ab, t))
    return math.dist(p, q), q


def closest(p, q):
    """(distance, point on p, point on q) of two convex polygons that do not overlap.
    Parallel facing edges give the middle of the part where they face each other."""
    found = []
    for first, second, swap in ((p, q, False), (q, p, True)):
        for v in first:
            for i in range(len(second)):
                d, w = point_segment(v, second[i], second[(i + 1) % len(second)])
                found.append((d, w, v) if swap else (d, v, w))
    best = min(f[0] for f in found)
    same = [f for f in found if f[0] < best + 1e-6]
    a = mul((sum(f[1][0] for f in same), sum(f[1][1] for f in same)), 1.0 / len(same))
    b = mul((sum(f[2][0] for f in same), sum(f[2][1] for f in same)), 1.0 / len(same))
    return best, a, b


def inside(point, poly):
    hit = False
    for i, a in enumerate(poly):
        b = poly[(i + 1) % len(poly)]
        if (a[1] > point[1]) != (b[1] > point[1]):
            if point[0] < a[0] + (b[0] - a[0]) * (point[1] - a[1]) / (b[1] - a[1]):
                hit = not hit
    return hit


def union(polys, windows=()):
    """Outline loops of the union of polygons (no two edges may lie on each other).
    With `windows`: the outline loops of (the union of the windows) minus the polygons."""
    pieces = []
    polys = [ccw(p) for p in polys]
    first = len(polys)                                  # from here on: windows
    polys += [ccw(w) for w in windows]
    for k, p in enumerate(polys):
        for i, a in enumerate(p):
            b = p[(i + 1) % len(p)]
            cuts = [0.0, 1.0]
            for m, o in enumerate(polys):
                if m == k:
                    continue
                for j, c in enumerate(o):
                    d = o[(j + 1) % len(o)]
                    den = cross(sub(b, a), sub(d, c))
                    if abs(den) > 1e-12:
                        t = cross(sub(c, a), sub(d, c)) / den
                        u = cross(sub(c, a), sub(b, a)) / den
                        if 0 < t < 1 and 0 <= u <= 1:
                            cuts.append(t)
            cuts.sort()
            for t0, t1 in zip(cuts, cuts[1:]):
                s, e = add(a, mul(sub(b, a), t0)), add(a, mul(sub(b, a), t1))
                mid = mul(add(s, e), 0.5)
                if math.dist(s, e) <= 1e-7:
                    continue
                others = [m for m, o in enumerate(polys) if m != k and inside(mid, o)]
                if not windows or k >= first:             # also: a window's edge outside all the rest
                    if not others:
                        pieces.append((s, e))
                elif others and min(others) >= first:     # a shape's edge inside a window, turned round
                    pieces.append((e, s))
    loops = []
    while pieces:
        start, end = pieces.pop()
        loop = [start]
        while math.dist(end, loop[0]) > 2e-3:
            i = min(range(len(pieces)), key=lambda n: math.dist(pieces[n][0], end))
            if math.dist(pieces[i][0], end) > 2e-3:
                raise ValueError("outline of an insert does not close")
            s, e = pieces.pop(i)
            loop.append(s)
            end = e
        clean = [v for i, v in enumerate(loop) if math.dist(v, loop[i - 1]) > 2e-3]
        if len(clean) > 2:                               # (a sliver of no size leaves fewer)
            loops.append(clean)
    return loops


def strip(a, b, width, over):
    """Rectangle along a -> b, `over` longer at both ends."""
    e = unit(sub(b, a))
    n = (-e[1] * width / 2, e[0] * width / 2)
    a, b = sub(a, mul(e, over)), add(b, mul(e, over))
    return [sub(a, n), sub(b, n), add(b, n), add(a, n)]


# ------------------------------------------------------------------ words
def load_simplecad(folder):
    sys.path.insert(0, folder)
    os.chdir(folder)
    from PyQt5.QtWidgets import QApplication
    import SimpleCAD as cad
    cad.application = QApplication.instance() or QApplication(sys.argv[:1])
    return cad


def sweep(shapes, hx, hy):
    """Outlines (some may be holes) made bigger by hx, hy on every side: the Minkowski sum with an ellipse."""
    shape = CrossSection([ccw(c) for c in shapes], FillRule.EvenOdd).scale((1 / hx, 1 / hy))
    grown = shape.offset(1.0, JoinType.Round, 2.0, 32).scale((hx, hy)).simplify(0.001)
    return [[(float(x), float(y)) for x, y in c] for c in grown.to_polygons()]


def tidy(poly, tol=0.004):
    """Without the points that hardly change the outline (they leave slivers in the cut meshes)."""
    pts = list(poly)
    i = 0
    while i < len(pts) and len(pts) > 3:
        a, q, b = pts[i - 1], pts[i], pts[(i + 1) % len(pts)]
        if math.dist(a, q) < 0.01 or point_segment(q, a, b)[0] < tol:
            pts.pop(i)
        else:
            i += 1
    return pts


def inset(poly, d):
    """Any outline made smaller by d on every side."""
    x0, y0 = min(v[0] for v in poly) - 1.03, min(v[1] for v in poly) - 1.07
    x1, y1 = max(v[0] for v in poly) + 1.05, max(v[1] for v in poly) + 1.09
    loops = sweep([[(x0, y0), (x1, y0), (x1, y1), (x0, y1)], poly], d, d)
    loops.remove(max(loops, key=lambda c: abs(area(c))))
    return [ccw(tidy(c)) for c in loops]


def own_letter(letter, x0, x1, y0, y1):
    """S, E, F and M in the given box. The font's own ones leave less than two printed lines of the panel
    between their strokes."""
    t = 1.05                                           # strokes; the rest of the height is for the panel
    if letter == "S":
        gap = (y1 - y0 - 3 * t) / 2
        big, small = t + gap / 2, gap / 2
        def arc(cx, cy, r, a0, a1):
            n = 12
            return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                     cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
        up, low = (x0 + big, y1 - big), (x1 - big, y0 + big)
        return [(x1 - 0.2, y1)] + arc(*up, big, 90, 270) + arc(*low, small, 90, -90) + [(x0 + 0.2, y0 + t), (x0 + 0.2, y0)] \
            + arc(*low, big, -90, 90) + arc(*up, small, 270, 90) + [(x1 - 0.2, y1 - t)]
    if letter in "EF":
        gap = (y1 - y0 - 3 * t) / 2
        a, b, c = y1 - t, y1 - t - gap, y1 - 2 * t - gap
        foot = [(x0, y0), (x1, y0), (x1, y0 + t), (x0 + 1.2, y0 + t)] if letter == "E" else [(x0, y0), (x0 + 1.2, y0)]
        return foot + [(x0 + 1.2, c), (x1 - 0.3, c), (x1 - 0.3, b), (x0 + 1.2, b), (x0 + 1.2, a), (x1, a), (x1, y1), (x0, y1)]
    if letter == "M":                                  # its V ends above the base line
        m = (x0 + x1) / 2
        return [(x0, y0), (x0 + t, y0), (x0 + t, y0 + 3.55), (m - 0.3, y0 + 1.15), (m + 0.3, y0 + 1.15), (x1 - t, y0 + 3.55),
                (x1 - t, y0), (x1, y0), (x1, y1), (x1 - 1.45, y1), (m, y0 + 2.75), (x0 + 1.45, y1), (x0, y1)]
    return None


def regrow(poly, *steps):
    """An outline made bigger (or smaller, if negative) by one step after the other, round at the corners."""
    shape = CrossSection([poly])
    for d in steps:
        shape = shape.offset(d, JoinType.Round, 2.0, 32)
    return [tidy([tuple(v) for v in c]) for c in shape.to_polygons()]


def fill_tips(poly, wide):
    """An outline without the notches (or the ends of notches) that are narrower than `wide`."""
    loops = regrow(poly, wide / 2, -wide / 2)
    if len(loops) != 1:
        raise ValueError("a letter falls apart")
    return loops[0]


WORDS = {}


def word(text):
    """The openings of a word, one outline per letter; its middle is (0, 0)."""
    if text in WORDS:
        return WORDS[text]
    cad = load_simplecad(SIMPLECAD)
    style = {"font_family": TEXT_FONT, "font_size": 100.0, "bold": True}      # (large: finer curves)
    ys = [y for c in cad.text_contours("H", **style) for _, y in c]
    base, high = min(ys), max(ys) - min(ys)
    kx, ky = TEXT_H / high, (TEXT_H - TEXT_BOLDER[1]) / high
    letters, before = [], None
    for letter in text:
        plain = []
        for c in cad.text_contours(letter, **style):
            pts = []
            for x, y in c:
                q = (x * kx, (y - base) * ky + TEXT_BOLDER[1] / 2)
                if not pts or math.dist(q, pts[-1]) > 2e-3:
                    pts.append(q)
            while math.dist(pts[0], pts[-1]) <= 2e-3:
                pts.pop()
            plain.append(pts)
        loops = sorted(sweep(plain, TEXT_BOLDER[0] / 2, TEXT_BOLDER[1] / 2), key=lambda c: -abs(area(c)))
        outer, holes = loops[0], loops[1:]
        (x0, y0), (x1, y1) = [[f(v[i] for v in outer) for i in (0, 1)] for f in (min, max)]
        own = own_letter(letter, x0, x1, y0, y1)
        if own:                                        # (its corners a little rounded, like the others)
            outer, holes = regrow(ccw(own), -0.12, 0.12)[0], []
        for hole in holes:                             # the bridge runs down from the centre
            x0, x1 = min(v[0] for v in hole), max(v[0] for v in hole)
            y = (min(v[1] for v in hole) + max(v[1] for v in hole)) / 2
            x = x0 + 0.12 + STENCIL / 2 if letter == "R" else (x0 + x1) / 2
            end = -1.0 if letter in "OD" else 0.45     # A and R: into the gap between the legs
            bar = [(x - STENCIL / 2, end), (x + STENCIL / 2, end), (x + STENCIL / 2, y), (x - STENCIL / 2, y)]
            cut = union([hole, bar], windows=[outer])
            if len(cut) != 1 or len(holes) != 1:
                raise ValueError("stencil bridge of %s does not work" % letter)
            outer = cut[0]
        outer = fill_tips(outer, LETTER_WALL)
        shift = 0.0
        if before:
            shift = max(x for x, _ in before) + LETTER_GAP - min(x for x, _ in outer)
            for _ in range(10):                        # slanted neighbours (AL, SY) may move closer
                if closest(before, [(x + shift - 0.06, y) for x, y in outer])[0] < LETTER_GAP:
                    break
                shift -= 0.06
        before = [(x + shift, y) for x, y in outer]
        letters.append(before)
    xs = [x for c in letters for x, _ in c]
    middle = (min(xs) + max(xs)) / 2
    WORDS[text] = [ccw(tidy([(x - middle, y - TEXT_H / 2) for x, y in c])) for c in letters]
    return WORDS[text]


def box(points, margin=0.0):
    x0, x1 = min(v[0] for v in points) - margin, max(v[0] for v in points) + margin
    y0, y1 = min(v[1] for v in points) - margin, max(v[1] for v in points) + margin
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ------------------------------------------------------------------ layout
class Display:
    def __init__(self, height, panel=None):
        H = self.H = float(height)
        k = H / 30.6                                   # datasheet (30.6 mm digit) -> model
        f = H / 20.0                                   # layout distances drawn at 20 mm
        W, S = 17.6 * k, 3.0 * k
        T = math.tan(math.radians(10))
        dot_d = max(2.0, 3 * k)
        pitch = max(25 * k, W + DIGIT_GAP)                  # the same between all digits
        xd = [(i - 1.5) * pitch for i in range(4)]
        self.emitters = {}                             # name -> {led, window, round, group}
        self.ties = []                                 # (name, name)

        def slant(x, y):
            return (x + y * T, y)

        def emitter(name, led, group, window=None, diameter=None, leds=1):
            if diameter:
                window = circle_poly(led, diameter / 2)
            letters = None
            if group == "word":                        # opening = the letters, window = the box around them
                letters = [[add(v, led) for v in c] for c in word(self.word_text.get(name, name))]
                window = box([v for c in letters for v in c])
            self.emitters[name] = {"led": led, "window": ccw(window), "d": diameter, "group": group,
                                   "letters": letters, "count": leds}

        # a word may have several LEDs side by side in its one chamber: how many, and their distance. The
        # distance is fixed, because the LED board is made for it, whatever the word is
        self.word_leds = {"SYNC": (2, 9.897)}
        # printed word, if it differs from the name of the LEDs on the LED board
        self.word_text = {"SYNC": "MODE"}

        d = 0.46                                       # ends of the segments: keeps GAP despite the slant
        ya, yg, yd = H / 2 - S / 2, 0.0, -H / 2 + S / 2
        xl, xr = -W / 2 + S / 2, W / 2 - S / 2
        s = S / 2

        def hseg(y):
            a, b = xl + d * 1.4, xr - d * 1.4
            return [(a, y), (a + s, y + s), (b - s, y + s), (b, y), (b - s, y - s), (a + s, y - s)]

        def vseg(x, y0, y1):
            a, b = y0 + d * 1.4, y1 - d * 1.4
            return [(x, a), (x + s, a + s), (x + s, b - s), (x, b), (x - s, b - s), (x - s, a + s)]

        segments = {"A": (hseg(ya), (0, ya)), "G": (hseg(yg), (0, yg)), "D": (hseg(yd), (0, yd)),
                    "F": (vseg(xl, yg, ya), (xl, ya / 2)), "B": (vseg(xr, yg, ya), (xr, ya / 2)),
                    "E": (vseg(xl, yd, yg), (xl, yd / 2)), "C": (vseg(xr, yd, yg), (xr, yd / 2))}
        for i, x in enumerate(xd, 1):
            group = "digit%d" % i
            for n, (pts, c) in segments.items():
                emitter("%d%s" % (i, n), slant(x + c[0], c[1]), group,
                        window=[slant(x + px, py) for px, py in pts])
            emitter("DP%d" % i, slant(x + W / 2 + 2.6 * f, yd), group, diameter=dot_d)
            for a, b in ("AF", "AB", "FG", "BG", "GE", "GC", "ED", "CD"):
                self.ties.append(("%d%s" % (i, a), "%d%s" % (i, b)))
            self.ties.append(("%dC" % i, "DP%d" % i))
        # equal digit pitch leaves little room for the colon: the LEDs of the four segments beside
        # it sit a bit further inside their digit (the openings stay where they are)
        need = ROOM_D + MIN_WALL + 0.05
        for name, way, cy in (("2B", -1, 0.21 * H), ("2C", -1, -0.21 * H), ("3E", 1, -0.21 * H), ("3F", 1, 0.21 * H)):
            x, y = self.emitters[name]["led"]
            shift = max(0.0, math.sqrt(max(0.0, need ** 2 - (y - cy) ** 2)) - abs(x - cy * T))
            self.emitters[name]["led"] = (x + way * shift, y)
        emitter("UP", slant(xd[3] + W / 2 + 2.6 * f, ya), "digit4", diameter=dot_d)
        self.ties.append(("4B", "UP"))
        for name, y in (("COL_TOP", 0.21 * H), ("COL_BOT", -0.21 * H)):
            emitter(name, (y * T, y), "colon", diameter=dot_d)
        self.ties.append(("COL_TOP", "COL_BOT"))
        xa = xd[3] + W / 2 + 15.0 * f
        for name, y in (("AL1", 10.0), ("AL2", 1.0), ("SYNC", -8.0)):
            emitter(name, (xa, y * f), "word", leds=self.word_leds.get(name, (1, 0.0))[0])
        day_y = -H / 2 - 8.0 * f
        for i, name in enumerate(["MO", "TU", "WE", "TH", "FR", "SA", "SU"]):
            emitter(name, ((i - 3) * 14.5 * f, day_y), "word")

        width, height = panel or (PANEL[0] * f, PANEL[1] * f)
        self.hw = width / 2                            # half width of the front panel
        high = max(max(v[1] for v in e["window"]) for e in self.emitters.values())
        low = min(min(v[1] for v in e["window"]) for e in self.emitters.values())
        left = min(min(v[0] for v in e["window"]) for e in self.emitters.values())
        # (words with several LEDs count with their LEDs, so that a longer word does not move the panel)
        right = max(e["led"][0] + e["count"] / 2 * self.word_leds[n][1] if n in self.word_leds else
                    max(v[0] for v in e["window"]) for n, e in self.emitters.items())
        self.cx = round((left + right) / 2, 1)         # middle of the panel, seen from the colon
        self.leds = {}                                 # every single LED: name -> (x, y)
        for n, e in self.emitters.items():
            step = self.word_leds.get(n, (1, 0.0))[1]
            for i in range(e["count"]):
                x = e["led"][0] + step * (i - (e["count"] - 1) / 2)
                self.leds[n + (str(i + 1) if e["count"] > 1 else "")] = (x, e["led"][1])
        self.top = (high + low + height) / 2           # everything in the middle of its height
        self.bottom = self.top - height
        over = H / 2 + CHAMBER_EDGE + 0.02 + MIN_WALL  # free strip above the digits
        self.header = (self.cx, max(over + POCKET[1] / 2, (over + self.top - RIM) / 2))
        self.chambers = {n: self._chamber(n) for n in self.emitters}
        # four pillars: three corners, and above MO on the left, because that word fills its corner
        r = PILLAR_HOLE_D / 2
        x0, x1 = self.cx - self.hw + RIM + 1.5 + r, self.cx + self.hw - RIM - 1.5 - r
        high, low = self.top - RIM - 1.0 - r, self.bottom + RIM + 2.0 + r
        over_mo = max(v[1] for v in self.chambers["MO"]) + 1.0 + r
        self.screws = [(x0, high), (x1, low), (x1, high), (x0, over_mo)]
        self.sensor = (self.emitters["MO"]["led"][0], 0.0)

    def _chamber(self, name):
        me = self.emitters[name]
        cell = hull(offset(me["window"], WORD_EDGE if me["letters"] else CHAMBER_EDGE) + circle_poly(me["led"], CHAMBER_R))
        for other, o in self.emitters.items():
            if other == name or math.dist(o["led"], me["led"]) > self.H:
                continue
            gap, p, q = closest(me["window"], o["window"])
            n = unit(sub(q, p))
            # the wall stands in the middle, unless a small opening's LED needs more room
            mine, theirs = [max(0.0, LED_ROOM + 0.05 - x["d"] / 2) if x["d"] else 0.0 for x in (me, o)]
            wall = GAP + 0.02                     # (a hair more: circles are drawn as polygons)
            share = (gap - wall) / 2
            share = min(max(share, mine), gap - wall - max(min(theirs, gap - wall - 0.01), 0.01))   # an opening stays in its own chamber
            cell = clip(cell, n, dot(p, n) + share)
        # leave room for the neighbours' LED flanges
        keep = ROOM_D / 2 + MIN_WALL + 0.02
        for other, o in self.emitters.items():
            led = o["led"]
            if other == name or math.dist(led, me["led"]) > self.H:
                continue
            window = me["window"]
            _, q = min(point_segment(led, window[i], window[(i + 1) % len(window)]) for i in range(len(window)))
            n = unit(sub(led, q))
            cell = clip(cell, n, dot(led, n) - keep)
        # and widen it where its own flange needs it: straight walls from the board to the face plate
        loops = union([cell, circle_poly(me["led"], ROOM_D / 2)])
        if len(loops) != 1:
            raise ValueError("chamber %s is not one piece" % name)
        return loops[0]

    def outline(self, inset=0.0):
        """The front panel; with inset=RIM the separator and the LED board."""
        return self._rounded(self.cx - self.hw + inset, self.cx + self.hw - inset, self.bottom + inset, self.top - inset)

    @staticmethod
    def _rounded(x0, x1, y0, y1, r=CORNER_R):
        out = []
        for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
            out += [(cx + r * math.cos(math.radians(a0 + a)), cy + r * math.sin(math.radians(a0 + a)))
                    for a in range(0, 91, 10)]
        return out

    def pocket(self):
        x, y = self.header
        high = y + POCKET[1] / 2
        if high > self.top - RIM - MIN_WALL:           # open towards the edge of the separator: no thin rib there
            high = self.top - RIM + 1.0
        return box([(x - POCKET[0] / 2, y - POCKET[1] / 2), (x + POCKET[0] / 2, high)])

    def case(self):
        """Sizes of the case; x = 0 in its middle, y = 0 at the front, z = 0 under the floor."""
        half = self.hw - CASE_HOLD                     # half of the clear width
        return {"half": half, "outer": half + CASE_WALL, "groove": half + CASE_GROOVE,
                "panel z": CASE_WALL - CASE_HOLD, "top": CASE_WALL + self.top - self.bottom - 2 * CASE_HOLD}

    def tie(self, a, b):
        _, p, q = closest(self.emitters[a]["window"], self.emitters[b]["window"])
        return p, q

    def check(self):
        """Every rule the shapes must keep; returns the list of broken ones."""
        bad = []
        names = list(self.emitters)
        for n in names:
            e, cell = self.emitters[n], self.chambers[n]
            for one in [n] if n in self.leds else [n + str(i + 1) for i in range(e["count"])]:
                led = self.leds[one]
                edge = min(point_segment(led, cell[i], cell[(i + 1) % len(cell)])[0] for i in range(len(cell)))
                if not inside(led, cell) or edge < LED_FLANGE / 2:
                    bad.append("LED %s: flange does not fit its chamber (%.2f mm to the wall)" % (one, edge))
            if not all(inside(add(v, mul(sub(e["led"], v), 0.01)), cell) for v in e["window"]):
                bad.append("opening %s reaches beyond its chamber" % n)
        for a, b in itertools.combinations(self.leds, 2):
            apart = math.dist(self.leds[a], self.leds[b])
            if apart < LED_FLANGE + 0.1:
                bad.append("LEDs %s / %s only %.2f mm apart" % (a, b, apart))
        for a, b in itertools.combinations(names, 2):
            if math.dist(self.emitters[a]["led"], self.emitters[b]["led"]) < self.H:
                gap = closest(self.emitters[a]["window"], self.emitters[b]["window"])[0]
                if gap < GAP - 1e-6:
                    bad.append("openings %s / %s only %.2f mm apart" % (a, b, gap))
        for a, b in itertools.combinations(names, 2):
            if math.dist(self.emitters[a]["led"], self.emitters[b]["led"]) >= self.H:
                continue
            one, two = self.chambers[a], self.chambers[b]
            if any(inside(v, two) for v in one) or any(inside(v, one) for v in two) \
                    or closest(one, two)[0] < MIN_WALL - 0.01:
                bad.append("chambers %s / %s: wall thinner than %g mm" % (a, b, MIN_WALL))
        for p in self.screws:
            for n, cell in self.chambers.items():
                edge = min(point_segment(p, cell[i], cell[(i + 1) % len(cell)])[0] for i in range(len(cell)))
                if inside(p, cell) or edge < PILLAR_HOLE_D / 2 + MIN_WALL:
                    bad.append("pillar hole too close to chamber %s" % n)
        tube = circle_poly(self.sensor, SENSOR_TUBE_D / 2)
        for n, shape in list(self.chambers.items()) + [("pillar", circle_poly(p, PILLAR_HOLE_D / 2)) for p in self.screws]:
            if inside(self.sensor, shape) or closest(tube, shape)[0] < MIN_WALL:
                bad.append("light sensor too close to %s" % n)
        if self.sensor[0] - SENSOR_TUBE_D / 2 < self.cx - self.hw + RIM + MIN_WALL:
            bad.append("light sensor too close to the edge")
        pocket = self.pocket()
        for n, cell in self.chambers.items():
            if any(inside(v, pocket) for v in cell) or any(inside(v, cell) for v in pocket) \
                    or closest(pocket, cell)[0] < MIN_WALL:
                bad.append("header pocket too close to chamber %s" % n)
        if any(closest(pocket, circle_poly(p, PILLAR_HOLE_D / 2))[0] < MIN_WALL for p in self.screws):
            bad.append("header pocket too close to a pillar")
        if self.header[1] + 1.27 + 0.85 + 0.6 > self.top - RIM:
            bad.append("header too close to the top edge of the LED board")
        plates = {n: box(e["window"], WORD_PLATE + PLAY) for n, e in self.emitters.items() if e["letters"]}
        for n, plate in plates.items():
            for o, e in self.emitters.items():
                other = plates.get(o, e["window"])
                if o != n and (any(inside(v, other) for v in plate) or any(inside(v, plate) for v in other)
                               or closest(plate, other)[0] < MIN_WALL):
                    bad.append("plate of %s too close to %s" % (n, o))
            if any(inside(p, plate) or closest(plate, circle_poly(p, PILLAR_D / 2))[0] < 0.3 for p in self.screws):
                bad.append("plate of %s too close to a pillar" % n)
        x, y0, y1 = self.hw - RIM - MIN_WALL, self.bottom + RIM + MIN_WALL, self.top - RIM - MIN_WALL
        for n, cell in self.chambers.items():
            if any(abs(v[0] - self.cx) > x or not y0 < v[1] < y1 for v in cell):
                bad.append("chamber %s does not fit on the separator" % n)
        return bad


# ------------------------------------------------------------------ SimpleCAD project
class Project:
    def __init__(self, round_at=()):
        self.objects = []
        self.children = []              # (surface, first body of the part)
        self.fillets = []               # (name, body, centres of the round edges, radius)
        self.round = [tuple(c) for c in round_at]       # outlines around these points become real circles

    def surface(self, name, z):
        self.objects.append({"type": "surface", "name": name, "visible": False, "parent": None, "face": None,
                             "offset": [0.0, 0.0, float(z)], "rotation": [0.0, 0.0, 0.0],
                             "tangent_position": None, "width": 120.0, "height": 120.0})
        return len(self.objects) - 1

    def sketch(self, name, surface=None, polygons=(), circles=()):
        d = {"name": name, "plane": "XY" if surface is None else "Surface",
             "frame": [[0, 0, 0] if surface is None else self.objects[surface]["offset"],
                       [1, 0, 0], [0, 1, 0], [0, 0, 1]],
             "face_rotation": [1.0, 0.0], "vertices": [], "segments": [], "circles": [], "arcs": [],
             "ellipses": [], "points_free": [], "text_groups": [], "groups": [], "constraints": [],
             "reference_boundaries": {"segments": {}, "circles": {}, "arcs": {}},
             "reference_generated_levels": [],
             "reference_levels": {"vertices": {}, "segments": {}, "circles": {}, "arcs": {}, "ellipses": {}},
             "reference_sources": {"vertices": {}, "segments": {}, "circles": {}}}
        for poly in polygons:
            first = len(d["vertices"])
            d["vertices"] += [[round(x, 4), round(y, 4), False] for x, y in poly]
            d["segments"] += [[first + i, first + (i + 1) % len(poly), False, False] for i in range(len(poly))]
        for (x, y), diameter in circles:
            d["vertices"].append([round(x, 4), round(y, 4), False])
            d["constraints"].append({"__type__": "CDimension", "target": {"c": len(d["circles"])}, "value": diameter,
                                     "orient": None, "dim_mode": "diameter", "sign": 1.0, "off_mm": None,
                                     "side": None, "t_frac": 0.5, "angle": None})
            d["circles"].append([len(d["vertices"]) - 1, diameter / 2.0, False, False])
        self.objects.append({"type": "sketch", "name": name, "visible": False, "parent": surface, "face": None,
                             "sketch": d, "opacity": 1.0})
        return len(self.objects) - 1

    def extrude(self, name, sketch, height, cut=False, colour=(0.2, 0.2, 0.22), opacity=1.0):
        d = {"type": "extrusion", "name": name, "visible": True, "parent": sketch, "height": float(height),
             "opacity": opacity, "direction": "one", "cut": cut, "through": False, "to_surface": False,
             "color": list(colour)}
        if not cut:
            d["material"] = "PLA"
        self.objects.append(d)
        return len(self.objects) - 1

    def body(self, root, name, shape, z0, z1, colour=(0.2, 0.2, 0.22), opacity=1.0, dx=0.0, dy=0.0):
        """One extrusion of a plane shape (CrossSection); with `root` it is a further layer of that part."""
        loops, circles = [], []
        for ring in shape.simplify(0.001).to_polygons():
            centre, diameter = self.full_circle(ring)
            if centre:
                circles.append(((centre[0] + dx, centre[1] + dy), diameter))
            else:
                loops.append([(x + dx, y + dy) for x, y in ring])
        level = self.surface(name + " level", z0)
        if root is not None:
            self.children.append((level, root))
        return self.extrude(name, self.sketch(name + " sketch", level, loops, circles), z1 - z0,
                            colour=colour, opacity=opacity)

    def fillet(self, name, body, centres, radius):
        """Fillet on the round edges of a body; centres: (x, y, z, radius of the edge)."""
        self.fillets.append((name, body, centres, radius))

    def add_fillets(self, cad, loaded):
        """The edges are found by their place: SimpleCAD's face numbers are only known now."""
        for name, body, centres, radius in self.fillets:
            entry = loaded[body]
            chains = [c for c in cad.mesh_edge_chains(entry["solid"][0], entry["solid"][1], entry["faces"]) if c["closed"]]
            edges = []
            for q in centres:
                c = min(chains, key=lambda c: abs(np.ptp(c["P"][:, 0]) - 2 * q[3]) + 10 * np.linalg.norm(c["mid"] - q[:3]))
                if np.linalg.norm(c["mid"] - q[:3]) > 0.05 or abs(np.ptp(c["P"][:, 0]) - 2 * q[3]) > 0.05:
                    raise ValueError("%s: no round edge at %s" % (name, q))
                edges.append({"faces": [int(f) for f in c["faces"]], "mid": [float(x) for x in c["mid"]], "closed": True,
                              "normals": [[float(x) for x in n] for n in c["frames"][len(c["frames"]) // 2][1:3]]})
            self.objects.append({"type": "feature", "name": name, "visible": True, "parent": body, "feat": {
                "type": "fillet", "edges": edges, "visible": True, "outside": False, "mode": "sym", "length": radius,
                "radius": radius, "length2": 2.0, "angle": 45.0, "flip": False, "auto_material": True}})
        self.fillets = []

    def full_circle(self, ring):
        """Centre and diameter of an outline that is a whole circle around one of the points in `round`."""
        for c in self.round:
            r = np.hypot(*(np.asarray(ring, float) - c).T)
            if len(ring) >= 24 and np.ptp(r) < 1e-4:
                return c, round(2 * float(r.mean()), 3)
        return None, None

    def load(self, win, cad=None):
        """Refer the levels of the further layers to a flat face of the first one; returns SimpleCAD's objects."""
        objects = self.objects

        def read(some):
            return win._objects_from_data({"format": "cad3d-project", "version": 1, "objects": json.loads(json.dumps(some))})
        for root in sorted({r for _, r in self.children}):
            first = read([dict(o, parent=q) for o, q in zip(objects[root - 2:root + 1], (None, 0, 1))])[-1]
            face, origin = next((i, np.asarray(f["frame"][0], float)) for i, f in enumerate(first["faces"])
                                if f.get("planar") and np.allclose(f["frame"][1:4], np.eye(3)))
            for level, r in self.children:
                if r == root:
                    objects[level].update(parent=root, face=face,
                                          offset=[float(x) for x in np.subtract(objects[level]["offset"], origin)])
        self.children = []
        loaded = read(objects)
        if self.fillets:
            self.add_fillets(cad, loaded)
            loaded = read(objects)
        win.state["objects"] = loaded
        win._apply_cuts()
        failed = [(o["name"], o["_error"]) for o in loaded if o.get("_error")]
        if failed:
            raise ValueError("not applied: %s" % failed)
        return loaded


# plane shapes for the sketches
def rect(x0, y0, x1, y1):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))


def disc(c, dia):
    return CrossSection.circle(dia / 2, 48).translate(tuple(c))


def join(shapes):
    out = CrossSection()
    for one in shapes:
        out += one
    return out


def holes(where, dia):
    return join(disc(c, dia) for c in where)


def poly(points):
    return CrossSection([ccw(points)])


def stagger(polys, step=0.0005):
    """Every outline a hair higher than the one before: SimpleCAD leaves open edges in a face when the
    edges of several openings lie exactly on one line."""
    return [[(x, y + i * step) for x, y in one] for i, one in enumerate(polys)]


def part_solid(cad, objects, name):
    """All layers of a part as one closed body (vertices, triangles)."""
    first = cad.assembly_find_source(name, objects)
    v, t, f = first["solid"][0], first["solid"][1], first["faces"]
    rest = [(e["solid"][0], e["solid"][1], e["faces"]) for e in cad.assembly_part_entries(first, objects) if e is not first]
    if rest:
        v, t, _ = cad.csg_subtract((v, t, f), rest, label="", union=True)
    if not cad._mesh_is_closed(t):
        raise ValueError("%s is not a closed solid" % name)
    return np.asarray(v, float), np.asarray(t, int)


def place(cad, c, rotation, local, world):
    """Turn a part of an assembly, then bring its point `local` to `world`."""
    c["rotation"], c["position"] = [float(a) for a in rotation], [0.0, 0.0, 0.0]
    c["position"] = [float(x) for x in np.asarray(world, float) - cad.assembly_world_point(c, local)]


def add_led_board(cad, a, step, disp):
    """The LED board in an assembly; also returns its middle on the LED side, in its own coordinates."""
    c = cad.assembly_add_file_component(a, step)
    v = np.vstack([b["vertices"] for b in c["bodies"]])
    hole = np.array([disp.screws[1][0] - disp.cx, disp.screws[1][1] - (disp.top + disp.bottom) / 2])
    z = v[np.abs(np.hypot(*(v[:, :2] - hole).T) - BOARD_HOLE_D / 2) < 0.01][:, 2].max()
    return c, (0.0, 0.0, z)


def assembly_entry(cad, name, a):
    return {"type": "assembly", "name": name, "visible": True, "parent": None, "assembly": json.loads(
        json.dumps(cad.assembly_to_data(a), default=lambda x: x.tolist() if hasattr(x, "tolist") else x))}


def save_project(path, objects):
    """Never replaces a project: the one that is there gets another name."""
    if os.path.exists(path):
        n = 1
        while os.path.exists("%s_previous%d.obj" % (path[:-4], n)):
            n += 1
        os.replace(path, "%s_previous%d.obj" % (path[:-4], n))
        print("the project that was there is now %s_previous%d.obj" % (path[:-4], n))
    with open(path, "w", encoding="utf-8") as h:
        json.dump({"format": "cad3d-project", "version": 1, "objects": objects}, h)
    print("written", path, os.path.getsize(path) // 1024, "KB")


def build_project(disp):
    p = Project(list(disp.screws) + [disp.sensor])
    em = disp.emitters
    away = disp.top - disp.bottom + 8.0            # the other parts lie beside the separator

    # -- separator (as seen from the front, board side on the bed)
    chambers = join([poly(c) for c in stagger(disp.chambers.values())]) + holes(disp.screws, PILLAR_HOLE_D) + disc(disp.sensor, SENSOR_TUBE_D)
    grid = poly(disp.outline(RIM)) - chambers
    root = p.body(None, "Separator", grid, POCKET[2], GRID_T)
    p.body(root, "Separator, header pocket", grid - poly(disp.pocket()), 0.0, POCKET[2])
    p.fillet("Fillet, pillar holes", root, [(x, y, GRID_T, PILLAR_HOLE_D / 2) for x, y in disp.screws], HOLE_FILLET)

    # -- front panel, standing on its pillars, front side up
    openings = join([poly(c) for e in em.values() if not e["d"] for c in e["letters"] or [e["window"]]]
                    + [disc(e["led"], e["d"]) for e in em.values() if e["d"]])
    words = [n for n, e in em.items() if e["letters"]]
    seats = join([poly(strip(*disp.tie(a, b), NOTCH_W, 0.75)) for a, b in disp.ties]
                 + [poly(c) for c in stagger([box(em[n]["window"], WORD_PLATE + PLAY) for n in words])])
    plate = poly(disp.outline()) - openings - disc(disp.sensor, SENSOR_HOLE_D)
    root = p.body(None, "Front panel", plate, PILLAR_L + NOTCH_T, PILLAR_L + FACE_T, dy=away)
    p.body(root, "Front panel, seats of the inserts", plate - seats, PILLAR_L, PILLAR_L + NOTCH_T, dy=away)
    pillars = p.body(root, "Front panel, pillars", holes(disp.screws, PILLAR_D) - holes(disp.screws, PILOT_D), 0.0, PILLAR_L, dy=away)
    p.fillet("Fillet, pillar feet", pillars, [(x, y + away, PILLAR_L, PILLAR_D / 2) for x, y in disp.screws], PILLAR_FILLET)

    # -- transparent inserts (back side on the bed, seen from the front): a thin layer with the ties or the
    #    plate behind a word, the segments or letters on top of it
    look = {"colour": (0.75, 0.9, 1.0), "opacity": 0.7, "dy": -away}
    for group in ("digit1", "digit2", "digit3", "digit4", "colon"):
        tops = join(disc(e["led"], e["d"] - 2 * PLAY) if e["d"] else poly(offset(e["window"], -PLAY))
                    for e in em.values() if e["group"] == group)
        ties = join(poly(strip(*disp.tie(a, b), TIE_W, 0.6)) for a, b in disp.ties if em[a]["group"] == group)
        root = p.body(None, "Insert " + group, tops + ties, 0.0, TIE_T, **look)
        p.body(root, "Insert %s, segments" % group, tops, TIE_T, FACE_T, **look)
    for n in words:
        root = p.body(None, "Insert " + disp.word_text.get(n, n), poly(box(em[n]["window"], WORD_PLATE)), 0.0, TIE_T, **look)
        p.body(root, "Insert %s, letters" % disp.word_text.get(n, n), join(poly(c) for opening in em[n]["letters"] for c in inset(opening, PLAY)),
               TIE_T, FACE_T, **look)
    return p


def add_assembly(cad, p, objects, disp):
    """Everything in its place: separator from z = 0, the LED board below it."""
    a = cad.assembly_new()
    away = disp.top - disp.bottom + 8.0
    for name in [o["name"] for o in objects if o.get("name") in ("Separator", "Front panel") or
                 (o["type"] == "extrusion" and o["name"].startswith("Insert ") and "," not in o["name"])]:
        c = cad.assembly_add_project_component(a, cad.assembly_find_source(name, objects), objects)
        dy, z = {"Separator": (0.0, 0.0), "Front panel": (-away, PILLAR_SHORT)}.get(name, (away, GRID_T))
        place(cad, c, (0, 0, 0), (0, 0, 0), (0, dy, z))
    if disp.H == 20 and os.path.exists(LED_STEP):
        c, middle = add_led_board(cad, a, LED_STEP, disp)
        place(cad, c, (0, 0, 0), middle, (disp.cx, (disp.top + disp.bottom) / 2, 0))
    p.objects.append(assembly_entry(cad, "Display", a))


# ------------------------------------------------------------------ files for the LED board
def led_pads(centre, angle):
    """The two pads of an LED turned by `angle` (degrees, counter-clockwise, 0: pad 1 on the left)."""
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    one = (centre[0] - c * PAD_PITCH / 2, centre[1] - s * PAD_PITCH / 2)
    two = (centre[0] + c * PAD_PITCH / 2, centre[1] + s * PAD_PITCH / 2)
    h = PAD / 2
    square = [(one[0] + h * (c * a - s * b), one[1] + h * (s * a + c * b)) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return one, two, (square, circle_poly(two, h, 24))


def pads_clear(p, q):
    if any(inside(v, q) for v in p) or any(inside(v, p) for v in q):
        return False
    return closest(p, q)[0] >= PAD_CLEARANCE


def pad_angles(disp):
    """A rotation for every LED so that no two pads come closer than PAD_CLEARANCE."""
    names = list(disp.leds)
    heads = [circle_poly(p, SCREW_HEAD_D / 2) for p in disp.screws] + list(led_pads(disp.sensor, 0)[2])
    x0, x1 = disp.cx - disp.hw + RIM, disp.cx + disp.hw - RIM
    choices = {}
    for n in names:
        led = disp.leds[n]
        choices[n] = []
        for angle in (0, 90, 180, 270, 45, 135, 225, 315, 15, 165, 30, 150, 60, 120, 75, 105):
            pads = led_pads(led, angle)[2]
            if all(pads_clear(pad, head) for pad in pads for head in heads) \
                    and all(x0 + PAD_EDGE <= v[0] <= x1 - PAD_EDGE for pad in pads for v in pad):
                choices[n].append((angle, pads))
    near = {n: [m for m in names if m != n and math.dist(disp.leds[n], disp.leds[m]) < 6]
            for n in names}
    chosen, steps = {}, [0]

    def place():
        if len(chosen) == len(names):
            return True
        open_ones = {n: [c for c in choices[n]
                         if all(pads_clear(a, b) for m in near[n] if m in chosen for a in c[1] for b in chosen[m][1])]
                     for n in names if n not in chosen}
        name = min(open_ones, key=lambda n: (len(open_ones[n]) > 1, -sum(m in chosen for m in near[n])))
        for option in open_ones[name]:
            steps[0] += 1
            if steps[0] > 3000:
                break
            chosen[name] = option
            if place():
                return True
            del chosen[name]
        return False

    if not place():
        raise ValueError("no rotation of the LEDs keeps all pads apart")
    return {n: chosen[n][0] for n in names}


def write_board(disp, stem):
    angles = {n: (a + 180) % 360 for n, a in pad_angles(disp).items()}      # common cathode: pad 1 faces the other way
    with open(stem + "_leds.csv", "w", encoding="utf-8") as h:
        h.write("name,x_mm,y_mm,rotation_deg,pad1_x_mm,pad1_y_mm\n")
        for n, led in disp.leds.items():
            one = led_pads(led, angles[n])[0]
            h.write("%s,%.3f,%.3f,%d,%.3f,%.3f\n" % (n, led[0], led[1], angles[n], one[0], one[1]))
        for i, (x, y) in enumerate(disp.screws, 1):
            h.write("SCREW%d,%.3f,%.3f,,,\n" % (i, x, y))
        h.write("HEADER,%.3f,%.3f,,,\n" % disp.header)
        h.write("LUX,%.3f,%.3f,0,%.3f,%.3f\n" % (disp.sensor + led_pads(disp.sensor, 0)[0]))
    out = ["0", "SECTION", "2", "ENTITIES"]
    outline = disp.outline(RIM)
    for i, a in enumerate(outline):
        b = outline[(i + 1) % len(outline)]
        out += ["0", "LINE", "8", "outline", "10", "%.4f" % a[0], "20", "%.4f" % a[1],
                "11", "%.4f" % b[0], "21", "%.4f" % b[1]]
    pocket = disp.pocket()
    for a, b in zip(pocket, pocket[1:] + pocket[:1]):
        out += ["0", "LINE", "8", "header", "10", "%.4f" % a[0], "20", "%.4f" % a[1],
                "11", "%.4f" % b[0], "21", "%.4f" % b[1]]
    for layer, points, r in (("screws", disp.screws, BOARD_HOLE_D / 2),
                             ("leds", list(disp.leds.values()), 1.5),
                             ("sensor", [disp.sensor], 1.5),
                             ("pads", [q for n, led in disp.leds.items()
                                       for q in led_pads(led, angles[n])[:2]] + list(led_pads(disp.sensor, 0)[:2]), PAD / 2)):
        for x, y in points:
            out += ["0", "CIRCLE", "8", layer, "10", "%.4f" % x, "20", "%.4f" % y, "40", "%.4f" % r]
    out += ["0", "ENDSEC", "0", "EOF"]
    with open(stem + "_pcb.dxf", "w", encoding="ascii") as h:
        h.write("\n".join(out) + "\n")


# ------------------------------------------------------------------ rebuild with SimpleCAD and export
def export(cad, win, objects, stem):
    solids = {}
    for name in [o["name"] for o in objects if o["type"] == "extrusion" and "," not in o["name"]]:
        v, t = solids[name] = part_solid(cad, objects, name)
        print("%-14s closed, %6.2f cm3, %s" % (name, abs(cad.mesh_volume(v.tolist(), t.tolist())) / 1000,
                                               " x ".join("%.1f" % q for q in np.ptp(v, axis=0))))

    v, t = solids["Front panel"]
    win._write_step(stem + "_face.step", v.tolist(), t.tolist())
    win._write_stl(stem + "_face.stl", (v * [1, -1, -1] + [0, 0, PILLAR_L + FACE_T]).tolist(), t.tolist())   # front side down
    v, t = solids["Separator"]
    win._write_step(stem + "_grid.step", v.tolist(), t.tolist())
    win._write_stl(stem + "_grid.stl", v.tolist(), t.tolist())
    verts, tris = [], []
    for name, (v, t) in solids.items():
        if name.startswith("Insert "):
            tris += (t + len(verts)).tolist()
            verts += v.tolist()
    win._write_stl(stem + "_inserts.stl", verts, tris)


def main():
    global SIMPLECAD
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--height", type=float, default=20.0, help="digit height in mm (default 20)")
    ap.add_argument("--panel", type=float, nargs=2, metavar=("W", "H"),
                    help="front panel in mm (default %g x %g at 20 mm digits, growing with them)" % PANEL)
    ap.add_argument("--simplecad", default=SIMPLECAD, help="folder of SimpleCAD.py")
    ap.add_argument("--out", default=HERE, help="folder for the files")
    args = ap.parse_args()
    SIMPLECAD, out = args.simplecad, os.path.abspath(args.out)          # before SimpleCAD changes the folder
    disp = Display(args.height, args.panel)
    bad = disp.check()
    if bad:
        print("this size does not work:")
        print("  " + "\n  ".join(bad[:8]))
        return 1
    stem = os.path.join(out, "display_%g" % args.height)
    project = os.path.join(out, "clock_display.obj" if args.height == 20 else "clock_display_%g.obj" % args.height)
    write_board(disp, stem)
    print("front panel %g x %g mm, total thickness %g mm, %d LEDs"
          % (2 * disp.hw, disp.top - disp.bottom, FACE_T + GRID_T, len(disp.leds)))
    cad = load_simplecad(args.simplecad)
    win = cad.MainWindow()
    p = build_project(disp)
    objects = p.load(win, cad)
    export(cad, win, objects, stem)
    add_assembly(cad, p, objects, disp)
    save_project(project, p.objects)
    win._dirty = False
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)
