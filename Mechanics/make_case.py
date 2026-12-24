"""Case and lid of the clock, made from stacked extrusions in SimpleCAD (no cut extrusions).

    python make_case.py [folder]   writes clock_case.obj (SimpleCAD project with an assembly),
                                   clock_case.stl / .step and clock_lid.stl / .step

x = 0 middle, y = 0 front, z = 0 under the floor, seen from the front. The main board hangs under the lid,
parts side down; its socket J16 is plugged on the pins of the LED board. Two M3 screws from below go
through the pillars that stand in the slots at the sides of the main board.
"""
import json
import math
import os
import sys

import numpy as np
from manifold3d import CrossSection

import make_display as m

HERE = os.path.dirname(os.path.abspath(__file__))
HARD = os.path.join(os.path.dirname(HERE), "Hardware")
MAIN_STEP = os.path.join(HARD, "Main", "Clock.step")
LED_STEP = os.path.join(HARD, "Display", "LED_Board.step")

WALL = m.CASE_WALL                      # 4 mm all round, floor and top too
RADIUS = 3.0                            # outer upright edges
# main board (Hardware/Main); u to the right on the parts side, v from the rear edge to the front edge
BOARD_W, BOARD_L, BOARD_T = 114.0, 90.0, 1.6
MOUNT = [(5.6, 5.6), (108.4, 5.6), (5.6, 84.4), (108.4, 84.4)]
SLOTS = [(8.0, 45.0), (106.0, 45.0)]    # middle of the round end, slot 10 mm wide
BUTTONS = [(u, 73.7) for u in (19.5, 44.5, 69.5, 94.5)]
LIGHTS = [(u, 25.2) for u in range(29, 86, 8)]
SOCKET_FACE = 97.37                     # v of the front of J16
SOCKET_MID = 2.54                       # middle of its two rows below the board
JACK = (13.95, 23.06, 10.7)             # u from, to; height below the board
RELAYS = [(62.35, 79.45, 8.6), (84.45, 101.55, 8.6)]
# LED board and how the two boards meet
LED_BOARD_T, HEADER_BODY = 1.6, 2.54
PLUG_GAP = 0.3                          # J16 to the plastic of the pin header
REAR_GAP = 0.5                          # main board to the rear wall
# lid
BUTTON_H, BUTTON_HOLE, LIGHT_HOLE = 9.5, 4.5, 5.2
BUTTON_OUT = 1.2                        # the buttons stand out of the lid
STANDOFF_D, M4_PILOT = 10.0, 3.3        # M4 self tapping, or cut the thread
M4_DEEP = 2.3                           # the pilot hole goes on into the top plate
RIM_T = 1.5                             # inner rim of the lid, keeps the side walls in line
RIM_PLAY = 0.25
# the two case screws, M3 from below
LID_PILLAR, CASE_PILLAR = 8.6, 9.6      # widths; the slot is 10 mm
HEAD_BORE, M3_HOLE, M3_PILOT = 6.2, 3.4, 2.5
JOINT, SEAT = 40.0, 4.0                 # height where the pillars meet; plastic under the screw head
OPEN_PLAY = 0.5                         # around the connectors


def rect(x0, y0, x1, y1):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))


def disc(c, dia):
    return CrossSection.circle(dia / 2, 48).translate(tuple(c))


def union(shapes):
    out = CrossSection()
    for s in shapes:
        out += s
    return out


def holes(where, dia):
    return union(disc(c, dia) for c in where)


def layout():
    d = m.Display(20)
    c = d.case()
    g = {"d": d, "half": c["half"], "outer": c["outer"], "groove": c["groove"], "panel z": c["panel z"], "rim": c["top"]}
    g["panel y"] = m.CASE_LIP + (m.SLOT_T - m.FACE_T) / 2
    g["led y"] = g["panel y"] + m.FACE_T + m.GRID_T              # front of the LED board
    g["header y"] = g["led y"] + LED_BOARD_T + HEADER_BODY
    g["front y"] = g["header y"] + PLUG_GAP + SOCKET_FACE - BOARD_L     # front edge of the main board
    g["back y"] = g["front y"] + BOARD_L
    g["room y"] = g["back y"] + REAR_GAP
    g["depth"] = g["room y"] + WALL
    g["header z"] = g["panel z"] + d.header[1] - d.bottom
    g["low"] = g["header z"] + SOCKET_MID                        # parts side of the main board
    g["high"] = g["low"] + BOARD_T
    g["top"] = g["high"] + BUTTON_H - BUTTON_OUT
    g["under"] = g["top"] - WALL
    return g


def build():
    g = layout()
    H, W, G, D, R = g["half"], g["outer"], g["groove"], g["depth"], g["room y"]

    def at(u, v):
        return (BOARD_W / 2 - u, g["back y"] - v)

    def pillar(c, w, x):
        """Round towards the middle, straight on to the side wall at x."""
        x = math.copysign(x, c[0])
        return disc(c, w) + rect(min(c[0], x), c[1] - w / 2, max(c[0], x), c[1] + w / 2)

    def opening(u0, u1, play):
        x0, x1 = sorted((at(u0, 0)[0], at(u1, 0)[0]))
        return rect(x0 - play, R - 1, x1 + play, D + 1)

    outline = union(disc((x, y), 2 * RADIUS) for x in (RADIUS - W, W - RADIUS) for y in (RADIUS, D - RADIUS))
    outline += rect(-W + RADIUS, 0, W - RADIUS, D) + rect(-W, RADIUS, W, D - RADIUS)
    slot = rect(-G, m.CASE_LIP, G, m.CASE_LIP + m.SLOT_T)
    screws = [at(*s) for s in SLOTS]
    p, children = m.Project(), []

    def body(root, name, shape, z0, z1, colour, dx):
        """One extrusion; every further one belongs to the first, so that all move as one part."""
        loops = [[(x + dx, y) for x, y in ring] for ring in shape.simplify(0.001).to_polygons()]
        s = p.surface(name + " level", z0)
        if root is not None:
            children.append((s, root))
        p.extrude(name, p.sketch(name + " sketch", s, polygons=loops), z1 - z0, colour=colour)
        return len(p.objects) - 1

    # ---- case
    grey = (0.45, 0.47, 0.5)
    walls = outline - rect(-H, -1, H, R) - slot
    jack = opening(JACK[0], JACK[1], OPEN_PLAY)
    relays = union([opening(a, b, OPEN_PLAY) for a, b, _ in RELAYS])
    jack_z = g["low"] - JACK[2] - OPEN_PLAY
    relay_z = g["low"] - RELAYS[0][2] - OPEN_PLAY
    posts = union([pillar(s, CASE_PILLAR, H + 1) for s in screws])
    floor = m.CASE_WALL - m.CASE_GROOVE
    case = body(None, "Case", outline - holes(screws, HEAD_BORE), 0, floor, grey, 0)
    body(case, "Case floor with panel groove", outline - slot - holes(screws, HEAD_BORE), floor, WALL, grey, 0)
    body(case, "Case walls", walls, WALL, jack_z, grey, 0)
    body(case, "Case walls beside the DC jack", walls - jack, jack_z, relay_z, grey, 0)
    body(case, "Case walls beside the connectors", walls - jack - relays, relay_z, g["rim"], grey, 0)
    body(case, "Case pillars", posts - holes(screws, HEAD_BORE), WALL, JOINT - SEAT, grey, 0)
    body(case, "Case pillars, screw seat", posts - holes(screws, M3_HOLE), JOINT - SEAT, JOINT, grey, 0)

    # ---- lid (drawn beside the case, at its real height)
    dark, dx = (0.3, 0.33, 0.38), 2 * W + 15
    rim_in, rim_out = H - RIM_PLAY - RIM_T, H - RIM_PLAY
    rear_in, rear_out = R - RIM_PLAY - RIM_T, R - RIM_PLAY
    behind = m.CASE_LIP + m.SLOT_T + 2.0                         # lid behind the front panel
    mounts = [at(*q) for q in MOUNT]
    lights = holes([at(*q) for q in LIGHTS], LIGHT_HOLE) + holes([at(*q) for q in BUTTONS], BUTTON_HOLE)
    pilots = holes(mounts, M4_PILOT)
    ring = outline - rect(-rim_in, behind, rim_in, rear_in)
    seat = g["panel z"] + g["d"].top - g["d"].bottom + m.CASE_PLAY       # top of the groove for the panel
    legs = union([pillar(s, LID_PILLAR, rim_out) for s in screws])
    solid_z = JOINT + 13.5
    rim = rect(-rim_out, behind + 12, rim_out, rear_out) - rect(-rim_in, behind, rim_in, rear_in)
    tabs = union([opening(a, b, OPEN_PLAY - 0.2) for a, b, _ in [JACK] + RELAYS]) ^ rect(-W, R, W, D)
    lid = body(None, "Lid", outline - lights, g["under"] + M4_DEEP, g["top"], dark, dx)
    body(lid, "Lid, lower half of the top", outline - lights - pilots, g["under"], g["under"] + M4_DEEP, dark, dx)
    body(lid, "Lid walls", ring, seat, g["under"], dark, dx)
    body(lid, "Lid walls with panel groove", ring - slot, g["rim"], seat, dark, dx)
    body(lid, "Lid standoffs for the main board", holes(mounts, STANDOFF_D) - pilots, g["high"], g["under"], dark, dx)
    body(lid, "Lid pillars", legs, solid_z, g["under"], dark, dx)
    body(lid, "Lid pillars with screw hole", legs - holes(screws, M3_PILOT), JOINT + 0.2, solid_z, dark, dx)
    body(lid, "Lid rim", rim, g["high"] + 0.5, g["rim"], dark, dx)
    body(lid, "Lid tabs above the connectors", tabs, g["low"] + 0.3, g["rim"], dark, dx)
    g.update(dx=dx, screws=screws, mounts=mounts, at=at, children=children)
    return p, g


def hang_on_roots(win, objects, children):
    """Refer the levels of the further extrusions to a flat face of the first one."""
    for root in sorted({r for _, r in children}):
        three = [dict(o, parent=q) for o, q in zip(objects[root - 2:root + 1], (None, 0, 1))]     # level, sketch, body
        first = win._objects_from_data({"format": "cad3d-project", "version": 1, "objects": json.loads(json.dumps(three))})[-1]
        face, origin = next((i, np.asarray(f["frame"][0], float)) for i, f in enumerate(first["faces"]) if f.get("planar")
                            and np.allclose(f["frame"][1:4], np.eye(3)))
        for s, r in children:
            if r == root:
                objects[s].update(parent=root, face=face, offset=[float(x) for x in np.subtract(objects[s]["offset"], origin)])


def fuse(cad, entries):
    first, *rest = [(e["solid"][0], e["solid"][1], e["faces"]) for e in entries]
    v, t, _ = cad.csg_subtract(first, rest, label="", union=True)
    if not cad._mesh_is_closed(t):
        raise ValueError("%s is not a closed solid" % entries[0]["name"])
    return np.asarray(v, float), np.asarray(t, int)


def add_assembly(cad, data, objects, g):
    d, a = g["d"], cad.assembly_new()

    def place(c, rotation, local, world):
        """Turn the part, then bring its point `local` to `world`."""
        c["rotation"], c["position"] = [float(r) for r in rotation], [0.0, 0.0, 0.0]
        c["position"] = [float(x) for x in np.asarray(world, float) - cad.assembly_world_point(c, local)]

    def points(c):
        return np.vstack([b["vertices"] for b in c["bodies"]])

    for name, dx in (("Case", 0), ("Lid", g["dx"])):
        c = cad.assembly_add_project_component(a, cad.assembly_find_source(name, objects), objects)
        place(c, (0, 0, 0), (dx, 0, 0), (0, 0, 0))
    mid = g["panel z"] + (d.top - d.bottom) / 2
    for name, front in (("display_20_face.step", g["panel y"]), ("display_20_grid.step", g["panel y"] + m.FACE_T)):
        c = cad.assembly_add_file_component(a, os.path.join(HERE, name))
        place(c, (90, 0, 0), (0, 0, points(c)[:, 2].max()), (0, front, mid))
    c = cad.assembly_add_file_component(a, LED_STEP)
    v = points(c)
    hole = np.array([d.screws[1][0] - d.cx, d.screws[1][1] - (d.top + d.bottom) / 2])
    z = v[np.abs(np.hypot(*(v[:, :2] - hole).T) - 1.35) < 0.01][:, 2].max()
    place(c, (90, 0, 0), (0, 0, z), (0, g["led y"], mid))
    c = cad.assembly_add_file_component(a, MAIN_STEP)
    v = points(c)
    # the 4.2 mm holes give the place of the board in the file
    x0, y0 = -BOARD_W / 2 + MOUNT[0][0], -MOUNT[0][1]

    def on_rim(dy):
        return np.abs(np.hypot(v[:, 0] - x0, v[:, 1] + dy - y0) - 2.1) < 0.012
    dy = max(np.arange(-70, 70, 0.01), key=lambda s: int(on_rim(s).sum()))
    rim = v[on_rim(dy)]
    print("main board in the STEP: %d points of a hole found, offset %.2f, thickness %.2f" % (len(rim), dy, np.ptp(rim[:, 2])))
    place(c, (0, 180, 0), (-BOARD_W / 2, -dy, rim[:, 2].max()), (BOARD_W / 2, g["back y"], g["low"]))
    data["objects"].append({"type": "assembly", "name": "Clock", "visible": True, "parent": None, "assembly": json.loads(
        json.dumps(cad.assembly_to_data(a), default=lambda x: x.tolist() if hasattr(x, "tolist") else x))})


def main():
    out = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else HERE
    project = os.path.join(out, "clock_case.obj")
    p, g = build()
    print("  ".join("%s %.2f" % (k, g[k]) for k in ("panel y", "led y", "header y", "front y", "back y", "depth", "header z",
                                                     "low", "high", "rim", "under", "top")))
    cad = m.load_simplecad(m.SIMPLECAD)
    win = cad.MainWindow()
    data = {"format": "cad3d-project", "version": 1, "objects": p.objects}
    hang_on_roots(win, p.objects, g["children"])
    objects = win._objects_from_data(json.loads(json.dumps(data)))
    win.state["objects"] = objects
    win._apply_cuts()
    for name, stem in (("Case", "clock_case"), ("Lid", "clock_lid")):
        v, t = fuse(cad, [e for e in objects if e["type"] == "extrusion" and e["name"].startswith(name)])
        print("%s: closed, %.1f cm3, %s mm" % (name, abs(cad.mesh_volume(v.tolist(), t.tolist())) / 1000, " x ".join("%.1f" % s for s in np.ptp(v, axis=0))))
        if name == "Lid":                          # printed with its outside on the bed
            v = np.column_stack([v[:, 0] - g["dx"], g["depth"] - v[:, 1], g["top"] - v[:, 2]])
        win._write_stl(os.path.join(out, stem + ".stl"), v.tolist(), t.tolist())
        win._write_step(os.path.join(out, stem + ".step"), v.tolist(), t.tolist())
    add_assembly(cad, data, objects, g)
    if os.path.exists(project):
        old = project[:-4] + "_previous.obj"
        os.replace(project, old)
        print("the project that was there is now", old)
    with open(project, "w", encoding="utf-8") as h:
        json.dump(data, h)
    win._dirty = False
    print("written", project, os.path.getsize(project) // 1024, "KB")


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)
