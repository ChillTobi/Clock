"""Simple flat-faced stand-ins for the round parts of the main board, in the coordinates of KiCad's models
(mm, pin 1 at 0,0, y up, board surface at z = 0). Outer sizes follow KiCad's detailed models."""
import math
from step_solids import led_solids


def box(x0, x1, y0, y1, z0, z1):
    lo = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)]
    hi = [(p[0], p[1], z1) for p in lo]
    return [lo[::-1], hi] + [[lo[k], lo[(k + 1) % 4], hi[(k + 1) % 4], hi[k]] for k in range(4)]


def cyl(axis, c, r, a, b, n=16):
    """Cylinder along axis from a to b; c = centre in the other two coordinates (cyclic order)."""
    place = {'z': lambda u, v, w: (u, v, w), 'x': lambda u, v, w: (w, u, v), 'y': lambda u, v, w: (v, w, u)}[axis]
    lo, hi = [[place(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n), w) for k in range(n)]
              for w in (a, b)]
    return [lo[::-1], hi] + [[lo[k], lo[(k + 1) % n], hi[(k + 1) % n], hi[k]] for k in range(n)]


def legs(points, low, top, h=.3):
    return [box(x - h, x + h, y - h, y + h, low, top) for x, y in points]


def axial(r, a, b, z, h, low):                       # body along x, bent leads to 0 and 10.16
    wires = [box(-h, a, -h, h, z - h, z + h), box(b, 10.16 + h, -h, h, z - h, z + h)]
    return [cyl('x', (0, z), r, a, b)] + wires + legs([(0, 0), (10.16, 0)], low, z - h, h)


PARTS = {
    'R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal': axial(1.25, 1.93, 8.23, 1.25, .3, -3),
    'D_DO-41_SOD81_P10.16mm_Horizontal': axial(1.36, 2.48, 7.68, 1.85, .4, -2.5),
    'C_Disc_D3.4mm_W2.1mm_P2.50mm': [cyl('y', (1.8, 1.25), 1.7, -1.05, 1.05)] + legs([(0, 0), (2.5, 0)], -2, 1.8, .25),
    'L_Radial_D12.5mm_P7.00mm_Fastron_09HCP': [cyl('z', (3.5, 0), 6.25, .2, 10.85, 24)] + legs([(0, 0), (7, 0)], -3, .2, .45),
    'CP_Radial_D10.0mm_P3.50mm': [cyl('z', (1.75, 0), 5, 0, 10, 24)] + legs([(0, 0), (3.5, 0)], -2, 0),
    'Crystal_C38-LF_D3.0mm_L8.0mm_Horizontal_1EP_style2': [cyl('y', (1.5, .95), 1.5, -9.85, -1.85)]
        + [box(x - .15, x + .15, -1.85, .15, .85, 1.15) for x in (0, 1.9)] + legs([(0, 0), (1.9, 0)], -3, .85, .15),
    'SW_PUSH_6mm_H9.5mm': [box(.25, 6.25, -5.25, .75, 0, 3.5), cyl('z', (3.25, -2.25), 1.75, 3.5, 9.5)]
        + legs([(0, 0), (6.5, 0), (0, -4.5), (6.5, -4.5)], -3.5, 1.2),
    'LED_D5.0mm': led_solids(((2.9, 0.0), (2.9, 1.0), (2.5, 1.0), (2.5, 6.15), (2.17, 7.4), (1.25, 8.27)), 8.6),
}

# parts KiCad has no 3D model for; the board uses these files from the 3d folder
MISSING = {
    'Relay_SPDT_Omron-G5Q-1': [box(-1.24, 19.06, -1.34, 8.96, 0, 15.8)]                      # 20.3 x 10.3 x 15.8 max.
        + legs([(0, 0), (10.16, 0), (17.78, 0), (15.24, 7.62), (0, 7.62)], -3.5, 0),
    'BatteryHolder_Keystone_1065': [box(-1.68, 24.74, -2.7, 3.33, 0, 5.9), box(8.33, 17.83, 3.33, 4.93, 0, 5.2),     # base
        box(1.34, 4.3, -2.7, 3.33, 5.9, 23.3), box(21.8, 24.74, -2.7, 3.33, 5.9, 23.3),                                 # posts
        cyl('y', (15.4, 13.08), 10, -1.3, 1.9, 32)]                                                                     # cell, top at 25.4
        + legs([(0, 0), (13.08, 3)], -3.8, 0) + [cyl('z', (x, 0), 1.6, -3.4, 0, 12) for x in (5.82, 21.06)],
}
