"""Board of the clock's LED module: 2 layers, all parts THT, LEDs on the front, 2x9 pin header on the back.

Run with KiCad's own Python after gen_schematic.py:
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_pcb.py
Outline, screw holes, header and LED positions come from ../../Mechanics/display_20_pcb.dxf and _leds.csv.
The tracks are found by router.cpp (compiled with g++ when needed).
"""
import csv, json, math, os, subprocess, sys
import pcbnew
from sexpr import parse, S
from step_solids import write_sensor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROJECT = "LED_Board"
MECH = os.path.join(os.path.dirname(ROOT), "Mechanics", "display_20")
BIN = r"C:\Program Files\KiCad\10.0\bin"
KICAD_FP = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
GXX = os.environ.get("GXX", r"C:\MinGW\bin\g++.exe")
OX, OY = 145.0, 100.0                   # where the colon lies on the sheet
TRACK, CLEARANCE = 0.3, 0.2
VIA, VIA_DRILL = 0.8, 0.4
HOLE_D = 2.7                            # M2.5
HOLE_KEEP = HOLE_D / 2 + 2.0            # no copper around the screws (screw head 4.7)


def mm(v):
    return pcbnew.FromMM(float(v))


def pt(x, y):                           # seen from the front, y up -> sheet, y down
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY - y))


def find(node, name):
    return [c for c in node if isinstance(c, list) and c and c[0] == S(name)]


def read_netlist():
    path = os.path.join(HERE, PROJECT + ".net")
    subprocess.run([os.path.join(BIN, "kicad-cli.exe"), "sch", "export", "netlist", "-o", path,
                    os.path.join(ROOT, PROJECT + ".kicad_sch")], check=True, capture_output=True)
    with open(path, encoding="utf-8") as h:
        tree = parse(h.read())
    os.remove(path)
    comps = {}
    for c in find(find(tree, "components")[0], "comp"):
        fields = {}
        for key in ("description", "datasheet"):
            node = find(c, key)
            if node and len(node[0]) > 1:
                fields[key.capitalize()] = node[0][1]
        comps[find(c, "ref")[0][1]] = (find(c, "value")[0][1], find(c, "footprint")[0][1],
                                       find(c, "tstamps")[0][1], fields)
    nets = {}
    for net in find(find(tree, "nets")[0], "net"):
        nets[find(net, "name")[0][1]] = [(find(n, "ref")[0][1], find(n, "pin")[0][1]) for n in find(net, "node")]
    return comps, nets


def read_mechanics():
    where, screws, header = {}, [], None
    with open(MECH + "_leds.csv", encoding="utf-8") as h:
        for line in csv.DictReader(h):
            p = (float(line["x_mm"]), float(line["y_mm"]))
            if line["name"].startswith("SCREW"):
                screws.append(p)
            elif line["name"] == "HEADER":
                header = p
            else:
                where[line["name"]] = ((float(line["pad1_x_mm"]), float(line["pad1_y_mm"])), float(line["rotation_deg"]))
    with open(MECH + "_pcb.dxf", encoding="ascii") as h:
        rows = h.read().split("\n")
    outline = []
    for k in range(0, len(rows) - 1, 2):
        if rows[k] == "0":
            kind, layer = rows[k + 1], ""
        elif rows[k] == "8":
            layer = rows[k + 1]
        elif kind == "LINE" and layer == "outline" and rows[k] == "10":
            outline.append((float(rows[k + 1]), float(rows[k + 3])))
    return where, screws, header, outline


def load(lib_id):
    lib, name = lib_id.split(":")
    fp = pcbnew.FootprintLoad(os.path.join(KICAD_FP, lib + ".pretty"), name)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def text(board, string, x, y, layer, size=1.0, angle=0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(string)
    t.SetPosition(pt(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetTextThickness(mm(size * 0.15))
    t.SetTextAngleDegrees(angle)
    t.SetMirrored(layer == pcbnew.B_SilkS)
    board.Add(t)


def polygon(zone, points):
    poly = zone.Outline()
    poly.NewOutline()
    for x, y in points:
        p = pt(x, y)
        poly.Append(p.x, p.y)


def route(board, nets, net_items, screws, outline):
    exe = os.path.join(HERE, "router.exe")
    src = os.path.join(HERE, "router.cpp")
    if not os.path.exists(exe) or os.path.getmtime(exe) < os.path.getmtime(src):
        env = dict(os.environ, PATH=os.path.dirname(GXX) + os.pathsep + os.environ["PATH"])
        subprocess.run([GXX, "-O2", "-std=c++17", "-static", "-o", exe, src], check=True, env=env)
    names = [n for n in nets if n != "GND"]
    pads = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetAttribute() != pcbnew.PAD_ATTRIB_PTH:
                continue
            p, size = pad.GetPosition(), pcbnew.ToMM(pad.GetSize().x)
            n = names.index(pad.GetNetname()) if pad.GetNetname() in names else -1
            pads.append("%d %.5f %.5f %.4f %d" % (n, pcbnew.ToMM(p.x), pcbnew.ToMM(p.y), size / 2,
                                                  pad.GetShape() != pcbnew.PAD_SHAPE_CIRCLE))
    xs, ys = [OX + p[0] for p in outline], [OY - p[1] for p in outline]
    edge = 1.0
    data = ["%g %g %g" % (TRACK, CLEARANCE + 0.02, VIA / 2),
            "%.3f %.3f %.3f %.3f 0.25" % (min(xs) + edge, min(ys) + edge, max(xs) - edge, max(ys) - edge),
            str(len(screws))] + ["%.4f %.4f %.3f" % (OX + x, OY - y, HOLE_KEEP + TRACK / 2 + 0.02) for x, y in screws]
    data += [str(len(pads))] + pads
    if os.environ.get("ROUTER_INPUT"):
        with open(os.environ["ROUTER_INPUT"], "w") as h:
            h.write("\n".join(data) + "\n")
    run = subprocess.run([exe, "1.2", "20", "1.6", "60"], input="\n".join(data) + "\n", capture_output=True, text=True, timeout=600)
    print(run.stderr.strip().split("\n")[-1])
    lines = run.stdout.strip().split("\n")
    if lines[-1] != "OK":
        sys.exit("routing failed: " + lines[-1])
    done, vias = set(), 0
    for line in lines[:-1]:
        f = line.split()
        if line in done:
            continue
        done.add(line)
        v = [float(q) for q in f[2:]]
        if f[0] == "V":
            item = pcbnew.PCB_VIA(board)
            item.SetPosition(pcbnew.VECTOR2I(mm(v[0]), mm(v[1])))
            item.SetWidth(mm(VIA)); item.SetDrill(mm(VIA_DRILL))
            vias += 1
        else:
            item = pcbnew.PCB_TRACK(board)
            item.SetLayer(pcbnew.B_Cu if v[0] else pcbnew.F_Cu)
            item.SetStart(pcbnew.VECTOR2I(mm(v[1]), mm(v[2]))); item.SetEnd(pcbnew.VECTOR2I(mm(v[3]), mm(v[4])))
            item.SetWidth(mm(TRACK))
        item.SetNet(net_items[names[int(f[1])]])
        board.Add(item)
    print("%d track pieces, %d vias" % (len(done) - vias, vias))


def ground_vias(board, item, screws, outline, pitch=9.0, room=0.35):
    """GND vias on a loose grid, wherever they keep clear of everything else: they join both ground areas."""
    f = pcbnew.ToMM
    things = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            p = pad.GetPosition()
            things.append((f(p.x), f(p.y), f(p.x), f(p.y), f(pad.GetSize().x) / 2 * 1.42))
    for t in board.GetTracks():
        a, b = t.GetStart(), t.GetEnd()
        things.append((f(a.x), f(a.y), f(b.x), f(b.y), f(t.GetWidth(pcbnew.F_Cu) if t.GetClass() == "PCB_VIA" else t.GetWidth()) / 2))
    things += [(OX + x, OY - y, OX + x, OY - y, HOLE_KEEP) for x, y in screws]

    def clear(x, y):
        for x0, y0, x1, y1, r in things:
            n = (x1 - x0) ** 2 + (y1 - y0) ** 2
            u = 0 if n == 0 else max(0, min(1, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / n))
            if math.hypot(x - x0 - u * (x1 - x0), y - y0 - u * (y1 - y0)) < r + VIA / 2 + room:
                return False
        return True

    x0, x1 = min(p[0] for p in outline) + OX + 2, max(p[0] for p in outline) + OX - 2
    y0, y1 = OY - max(p[1] for p in outline) + 2, OY - min(p[1] for p in outline) - 2
    nx, ny = round((x1 - x0) / pitch), round((y1 - y0) / pitch)
    count = 0
    for i in range(nx + 1):
        for j in range(ny + 1):
            cx, cy = x0 + (x1 - x0) * i / nx, y0 + (y1 - y0) * j / ny
            near = sorted((abs(a) + abs(b), a, b) for a in range(-6, 7) for b in range(-6, 7))
            for _, a, b in near:
                x, y = cx + a * 0.4, cy + b * 0.4
                if x0 <= x <= x1 and y0 <= y <= y1 and clear(x, y) and min(math.hypot(x - cx2, y - cy2) for cx2 in (x0 - 2, x1 + 2) for cy2 in (y0 - 2, y1 + 2)) > 3:
                    v = pcbnew.PCB_VIA(board)
                    v.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
                    v.SetWidth(mm(VIA)); v.SetDrill(mm(VIA_DRILL)); v.SetNet(item)
                    board.Add(v)
                    things.append((x, y, x, y, VIA / 2 + 2))
                    count += 1
                    break
    print("%d ground vias" % count)


def main():
    comps, nets = read_netlist()
    where, screws, header, outline = read_mechanics()
    write_sensor(ROOT)
    path = os.path.join(ROOT, PROJECT + ".kicad_pcb")
    board = pcbnew.BOARD()
    board.SetFileName(path)
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    ds.m_MinClearance = mm(CLEARANCE)
    ds.m_CopperEdgeClearance = mm(0.5)
    ds.m_TrackMinWidth = mm(0.2)
    ds.m_ViasMinSize = mm(VIA); ds.m_MinThroughDrill = mm(VIA_DRILL)
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(mm(CLEARANCE)); nc.SetTrackWidth(mm(TRACK))
    nc.SetViaDiameter(mm(VIA)); nc.SetViaDrill(mm(VIA_DRILL))

    net_items, pad_net = {}, {}
    for name, nodes in nets.items():
        net_items[name] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(net_items[name])
        pad_net.update({node: name for node in nodes})
    for ref, (value, footprint, stamp, fields) in comps.items():
        fp = load(footprint)
        fp.SetReference(ref); fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH("/" + stamp))
        board.Add(fp)
        for key, v in fields.items():
            if not fp.HasField(key):
                fp.SetField(key, v)
            fp.GetField(key).SetText(v)
            fp.GetField(key).SetVisible(False)
        for pad in fp.Pads():
            pad.SetThermalSpokeAngleDegrees(90.0)
            if (ref, pad.GetNumber()) in pad_net:
                pad.SetNet(net_items[pad_net[(ref, pad.GetNumber())]])
        if ref == "J1":
            fp.SetPosition(pt(*header))
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
            fp.SetOrientationDegrees(90)
            pads = [p.GetPosition() for p in fp.Pads()]                # its middle onto the header position
            mid = pcbnew.VECTOR2I(sum(p.x for p in pads) // len(pads), sum(p.y for p in pads) // len(pads))
            fp.Move(pt(*header) - mid)
            fp.Reference().SetPosition(pt(header[0] + 13.5, header[1]))
            fp.Reference().SetTextAngleDegrees(0)
        else:
            sensor = ref == "U1"
            pad1, angle = where["LUX" if sensor else value]
            fp.SetPosition(pt(*pad1)); fp.SetOrientationDegrees(angle)
            models = fp.Models()                  # KiCad's model floats 3 mm above the board, ours sit on it
            model = models[0]
            model.m_Offset = pcbnew.VECTOR3D(0, 0, -3.0)
            if sensor:                            # stands on long legs, its flange against the front panel
                model.m_Filename = "${KIPRJMOD}/3d/PDIC144-6C-L378.step"
                model.m_Offset = pcbnew.VECTOR3D(0, 0, 0)
            models[0] = model
            # name under the LED body, visible until the LED is fitted; the outline would cross neighbours' pads
            for item in fp.GraphicalItems():
                if item.GetLayer() == pcbnew.F_SilkS:
                    item.SetLayer(pcbnew.F_Fab)
            r = fp.Reference()
            r.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8))); r.SetTextThickness(mm(0.12))
            a = math.radians(angle)
            r.SetPosition(pt(pad1[0] + 1.27 * math.cos(a) - 1.55 * math.sin(a), pad1[1] + 1.27 * math.sin(a) + 1.55 * math.cos(a)))
            r.SetTextAngleDegrees(angle)
    for k, p in enumerate(screws, 1):
        fp = load("MountingHole:MountingHole_2.7mm_M2.5")
        fp.SetReference("H%d" % k); fp.SetValue("M2.5")
        fp.SetBoardOnly(True)
        fp.Reference().SetVisible(False)
        fp.SetPosition(pt(*p))
        board.Add(fp)
        z = pcbnew.ZONE(board)
        z.SetIsRuleArea(True)
        ls = pcbnew.LSET(); ls.AddLayer(pcbnew.F_Cu); ls.AddLayer(pcbnew.B_Cu)
        z.SetLayerSet(ls)
        polygon(z, [(p[0] + HOLE_KEEP * math.cos(a * math.pi / 24), p[1] + HOLE_KEEP * math.sin(a * math.pi / 24)) for a in range(48)])
        z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
        z.SetZoneName("keep-out H%d" % k)
        board.Add(z)

    for a, b in zip(outline, outline[1:] + outline[:1]):
        line = pcbnew.PCB_SHAPE(board)
        line.SetShape(pcbnew.SHAPE_T_SEGMENT)
        line.SetStart(pt(*a)); line.SetEnd(pt(*b))
        line.SetLayer(pcbnew.Edge_Cuts); line.SetWidth(mm(0.1))
        board.Add(line)

    route(board, nets, net_items, screws, outline)
    ground_vias(board, net_items["GND"], screws, outline)

    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        polygon(z, outline)
        z.SetNet(net_items["GND"])
        z.SetZoneName("GND " + board.GetLayerName(layer))
        z.SetLocalClearance(mm(0.3)); z.SetMinThickness(mm(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.4)); z.SetThermalReliefSpokeWidth(mm(0.5))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        board.Add(z)
    left, bottom = min(p[0] for p in outline), min(p[1] for p in outline)
    top = max(p[1] for p in outline)
    text(board, "Clock LED board 2.0", -28, top - 1.6, pcbnew.F_SilkS)
    x, y = where["LUX"][0]
    text(board, "+5V", x - 2.6, y, pcbnew.F_SilkS, 0.8)
    text(board, "long lead", x - 0.2, y - 1.8, pcbnew.F_SilkS, 0.8)
    text(board, "LED side: flat side / cathode = square pad", 10, bottom + 1.6, pcbnew.F_SilkS)
    text(board, "Clock LED board 2.0  -  solder side, 2x9 to the main board", 5, bottom + 1.6, pcbnew.B_SilkS)
    board.BuildConnectivity()
    pcbnew.SaveBoard(path, board)
    # KiCad only fills zones reliably on a board that was loaded from a file, one board per process
    subprocess.run([sys.executable, "-B", os.path.abspath(__file__), "--fill", path], check=True)

    # the LEDs stand closer together than their courtyards allow; the printed separator proves that they fit
    pro = os.path.join(ROOT, PROJECT + ".kicad_pro")
    with open(pro, encoding="utf-8") as h:
        data = json.load(h)
    settings = data.setdefault("board", {}).setdefault("design_settings", {})
    settings.setdefault("rule_severities", {}).update({"courtyards_overlap": "ignore",
                                                       "lib_footprint_mismatch": "ignore"})     # LED outline moved to F.Fab
    settings.setdefault("rules", {})["min_resolved_spokes"] = 1       # the two GND pins of the header
    with open(pro, "w", encoding="utf-8") as h:
        json.dump(data, h, indent=2)
    print("board written")


def fill(path):
    board = pcbnew.LoadBoard(path)
    zones = [z for z in board.Zones() if not z.GetIsRuleArea()]
    while True:                         # ground vias that do not reach the copper on both sides go again
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
        alone = [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND"
                 and not all(z.GetFilledPolysList(z.GetFirstLayer()).Collide(t.GetPosition(), mm(VIA / 2)) for z in zones)]
        if not alone:
            break
        for t in alone:
            board.Delete(t)
        print("%d ground vias removed again" % len(alone))
    pcbnew.SaveBoard(path, board)


if sys.argv[1:2] == ["--fill"]:
    fill(sys.argv[2])
else:
    main()
sys.stdout.flush()
os._exit(0)
