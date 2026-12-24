"""Core of the schematic generator (copied from PowerControl/tools/gen_schematic.py): library access, parts, wires, writer."""
import os, sys, uuid, json

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sexpr import parse, dump, find, find_all, S

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KICAD_SYMBOLS = os.environ.get('KICAD10_SYMBOL_DIR', r"C:\Program Files\KiCad\10.0\share\kicad\symbols")
PROJECT = "LED_Board"
POWER_NETS = ("GND", "+5V", "+3V3", "+1V8")

R0805 = "Resistor_SMD:R_0805_2012Metric"
R1206 = "Resistor_SMD:R_1206_3216Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
C1206 = "Capacitor_SMD:C_1206_3216Metric"
CPOL = "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm"
LED3 = "LED_THT:LED_D3.0mm_Horizontal_O1.27mm_Z6.0mm"     # bent, lens in a panel hole
SOD123 = "Diode_SMD:D_SOD-123"
SOT23 = "Package_TO_SOT_SMD:SOT-23"
BANANA = "Connector:Banana_Cliff_FCR7350%s_S16N-PC_Horizontal"
MSTBA2 = "Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_2-G_1x02_P5.00mm_Horizontal"
MSTBA3 = "Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_3-G_1x03_P5.00mm_Horizontal"


def r(value):
    return round(value + 0.0, 4)


class Library:
    def __init__(self):
        self.files = {}
        self.used = {}

    def _lib(self, lib):
        if lib not in self.files:
            path = os.path.join(ROOT, lib + '.kicad_sym') if lib == PROJECT else os.path.join(KICAD_SYMBOLS, lib + '.kicad_sym')
            with open(path, encoding='utf-8') as h:
                tree = parse(h.read())
            self.files[lib] = {s[1]: s for s in find_all(tree, 'symbol')}
        return self.files[lib]

    def get(self, lib_id):
        """Flattened symbol definition named 'Lib:Name' as it is embedded in a schematic."""
        if lib_id in self.used:
            return self.used[lib_id]
        lib, name = lib_id.split(':')
        symbols = self._lib(lib)
        own = symbols[name]
        chain = [own]
        while find(chain[-1], 'extends') is not None:
            chain.append(symbols[find(chain[-1], 'extends')[1]])
        base = chain[-1]
        out = [S('symbol'), lib_id]
        props = {}
        for level in reversed(chain):
            for p in find_all(level, 'property'):
                props[p[2] if p[1] == S("private") else p[1]] = p
        for item in base[2:]:
            if isinstance(item, list) and item[0] in ('property', 'symbol', 'extends'):
                continue
            out.append(item)
        out.extend(props.values())
        for unit in find_all(base, 'symbol'):
            copy = list(unit)
            copy[1] = name + unit[1][len(base[1]):]
            out.append(copy)
        self.used[lib_id] = out
        return out

    def sides(self, lib_id):
        """{number: side of the symbol the pin is on ('left', 'right', 'up', 'down')}."""
        result = {}
        for unit in find_all(self.get(lib_id), 'symbol'):
            for pin in find_all(unit, 'pin'):
                angle = int(float(find(pin, 'at')[3])) % 360
                result[find(pin, 'number')[1]] = {0: 'left', 180: 'right', 90: 'down', 270: 'up'}[angle]
        return result

    def pins(self, lib_id):
        """{number: (x, y, unit)} in library coordinates (y up)."""
        result = {}
        for unit in find_all(self.get(lib_id), 'symbol'):
            unit_no = int(unit[1].rsplit('_', 2)[1])
            for pin in find_all(unit, 'pin'):
                at = find(pin, 'at')
                result[find(pin, 'number')[1]] = (float(at[1]), float(at[2]), unit_no)
        return result


class Part:
    def __init__(self, ref, lib_id, x, y, rot, pins, unit):
        self.ref, self.lib_id, self.x, self.y, self.rot, self._pins, self.unit = ref, lib_id, x, y, rot, pins, unit

    def pin(self, number):
        px, py, _ = self._pins[str(number)]
        if self.rot == 0:
            return (r(self.x + px), r(self.y - py))
        if self.rot == 90:
            return (r(self.x - py), r(self.y - px))
        if self.rot == 180:
            return (r(self.x - px), r(self.y + py))
        return (r(self.x + py), r(self.y + px))


class Schematic:
    def __init__(self):
        self.lib = Library()
        self.items = []
        self.wires = []
        self.pin_points = []
        self.count = 0
        self.root = self.uid('root')
        self.power_count = 0
        self.flag_count = 0
        self.parts = {}

    def uid(self, hint=''):
        self.count += 1
        return str(uuid.uuid5(uuid.NAMESPACE_URL, 'clock-led-board/%s/%d' % (hint, self.count)))

    # ------------------------------------------------------------------ symbols
    def _field(self, name, value, x, y, angle=0, hide=False, size=1.27):
        node = [S('property'), name, value, [S('at'), r(x), r(y), angle]]
        if hide:
            node.append([S('hide'), S('yes')])
        node.append([S('effects'), [S('font'), [S('size'), size, size]]])
        return node

    def place(self, lib_id, ref, value, x, y, rot=0, fp="", fields='right', unit=1, bom=True, extra=None,
              ref_at=None, val_at=None, show_value=True):
        x, y = r(x), r(y)
        pins = self.lib.pins(lib_id)
        part = Part(ref, lib_id, x, y, rot, pins, unit)
        fa = 0
        width = lambda text: len(text) * 1.05
        if fields == 'right':
            ref_pos = (x + 2.54 + width(ref) / 2, y - 1.27); val_pos = (x + 2.54 + width(value) / 2, y + 1.27)
        elif fields == 'left':
            ref_pos = (x - 2.54 - width(ref) / 2, y - 1.27); val_pos = (x - 2.54 - width(value) / 2, y + 1.27)
        elif fields == 'top':
            ref_pos = (x, y - 5.08); val_pos = (x, y - 3.05)
        elif fields == 'bottom':
            ref_pos = (x, y + 3.05); val_pos = (x, y + 5.08)
        else:
            ref_pos = (x, y); val_pos = (x, y)
        if ref_at:
            ref_pos = (x + ref_at[0], y + ref_at[1])
        if val_at:
            val_pos = (x + val_at[0], y + val_at[1])
        if rot in (90, 270):
            fa = 90
        power = ref.startswith('#')
        node = [S('symbol'), [S('lib_id'), lib_id], [S('at'), x, y, rot], [S('unit'), unit],
                [S('exclude_from_sim'), S('no')], [S('in_bom'), S('yes' if bom else 'no')],
                [S('on_board'), S('yes')], [S('dnp'), S('no')], [S('uuid'), self.uid(ref)]]
        node.append(self._field('Reference', ref, ref_pos[0], ref_pos[1], fa, hide=power))
        node.append(self._field('Value', value, val_pos[0], val_pos[1], fa, hide=not show_value))
        node.append(self._field('Footprint', fp, x, y, 0, hide=True))
        datasheet = ''
        description = ''
        for p in find_all(self.lib.get(lib_id), 'property'):
            if p[1] == 'Datasheet':
                datasheet = p[2]
            if p[1] == 'Description':
                description = p[2]
        node.append(self._field('Datasheet', datasheet, x, y, 0, hide=True))
        node.append(self._field('Description', description, x, y, 0, hide=True))
        for key, text in (extra or {}).items():
            node.append(self._field(key, text, x, y, 0, hide=True))
        for number, (_, _, pin_unit) in pins.items():
            if pin_unit in (0, unit):
                node.append([S('pin'), number, [S('uuid'), self.uid(ref + number)]])
                self.pin_points.append(part.pin(number))
        node.append([S('instances'), [S('project'), PROJECT,
                    [S('path'), '/' + self.root, [S('reference'), ref], [S('unit'), unit]]]])
        self.items.append(node)
        self.parts[(ref, unit)] = part
        return part

    def power(self, name, pos, rot=0):
        self.power_count += 1
        x, y = pos
        offset = {0: (0, 3.3 if name.startswith('GND') else -3.3)}.get(rot, (0, 0))
        down = name.startswith('GND')
        val = (0, 4.4) if down else (0, -4.4)
        return self.place('power:' + name, '#PWR%03d' % self.power_count, name, x, y, rot, fields='none',
                          bom=False, val_at=val)

    def flag(self, pos):
        self.flag_count += 1
        return self.place('power:PWR_FLAG', '#FLG%02d' % self.flag_count, 'PWR_FLAG', pos[0], pos[1], 0,
                          fields='none', bom=False, val_at=(0, -4.9))

    # ------------------------------------------------------------------ wiring
    def wire(self, *points):
        points = [(r(p[0]), r(p[1])) for p in points]
        for a, b in zip(points, points[1:]):
            if a == b:
                continue
            assert a[0] == b[0] or a[1] == b[1], 'diagonal wire %s %s' % (a, b)
            self.wires.append((a, b))
        return points[-1]

    def hv(self, a, b):
        """a -> horizontal -> vertical -> b"""
        return self.wire(a, (b[0], a[1]), b)

    def vh(self, a, b):
        return self.wire(a, (a[0], b[1]), b)

    def label(self, name, pos, angle=0):
        justify = {0: 'left', 180: 'right', 90: 'left', 270: 'right'}[angle]
        self.items.append([S('label'), name, [S('at'), r(pos[0]), r(pos[1]), angle],
                           [S('effects'), [S('font'), [S('size'), 1.27, 1.27]], [S('justify'), S(justify), S('bottom')]],
                           [S('uuid'), self.uid('label' + name)]])

    def net(self, name, pos, side='right', length=2.54):
        """Stub from pos with a net label (or power symbol) at its end."""
        dx = {'right': length, 'left': -length}.get(side, 0)
        dy = {'down': length, 'up': -length}.get(side, 0)
        end = (r(pos[0] + dx), r(pos[1] + dy))
        self.wire(pos, end)
        if name in POWER_NETS:
            self.power(name, end)
        else:
            self.label(name, end, {'right': 0, 'left': 180, 'up': 90, 'down': 270}[side])
        return end

    def nc(self, pos):
        self.items.append([S('no_connect'), [S('at'), r(pos[0]), r(pos[1])], [S('uuid'), self.uid('nc')]])

    def text(self, text, x, y, size=1.27, bold=False):
        font = [S('font'), [S('size'), size, size]]
        if bold:
            font.append([S('bold'), S('yes')])
        self.items.append([S('text'), text, [S('exclude_from_sim'), S('no')], [S('at'), r(x), r(y), 0],
                           [S('effects'), font, [S('justify'), S('left'), S('bottom')]],
                           [S('uuid'), self.uid('text')]])

    def frame(self, x0, y0, x1, y1, title):
        self.items.append([S('rectangle'), [S('start'), r(x0), r(y0)], [S('end'), r(x1), r(y1)],
                           [S('stroke'), [S('width'), 0.15], [S('type'), S('dash')]],
                           [S('fill'), [S('type'), S('none')]], [S('uuid'), self.uid('frame')]])
        self.text(title, x0 + 1.5, y0 + 4.2, size=2.0, bold=True)

    # ------------------------------------------------------------------ output
    def _junctions(self):
        ends = {}
        for a, b in self.wires:
            ends[a] = ends.get(a, 0) + 1
            ends[b] = ends.get(b, 0) + 1
        for p in self.pin_points:
            ends[p] = ends.get(p, 0) + 1
        result = set()
        for p, n in ends.items():
            if n >= 3:
                result.add(p)
                continue
            for a, b in self.wires:
                if p in (a, b):
                    continue
                if a[0] == b[0] == p[0] and min(a[1], b[1]) < p[1] < max(a[1], b[1]):
                    result.add(p)
                elif a[1] == b[1] == p[1] and min(a[0], b[0]) < p[0] < max(a[0], b[0]):
                    result.add(p)
        return sorted(result)

    def write(self, path, title_block, paper='A3'):
        tree = [S('kicad_sch'), [S('version'), 20250114], [S('generator'), 'eeschema'],
                [S('generator_version'), '9.0'], [S('uuid'), self.root], [S('paper')] + (list(paper) if isinstance(paper, (tuple, list)) else [paper]), title_block]
        tree.append([S('lib_symbols')] + [self.lib.used[k] for k in sorted(self.lib.used)])
        for p in self._junctions():
            tree.append([S('junction'), [S('at'), p[0], p[1]], [S('diameter'), 0], [S('color'), 0, 0, 0, 0],
                         [S('uuid'), self.uid('junction')]])
        for a, b in self.wires:
            tree.append([S('wire'), [S('pts'), [S('xy'), a[0], a[1]], [S('xy'), b[0], b[1]]],
                         [S('stroke'), [S('width'), 0], [S('type'), S('default')]], [S('uuid'), self.uid('wire')]])
        tree.extend(self.items)
        tree.append([S('sheet_instances'), [S('path'), '/', [S('page'), '1']]])
        tree.append([S('embedded_fonts'), S('no')])
        with open(path, 'w', encoding='utf-8', newline='\n') as h:
            h.write(dump(tree) + '\n')


# ====================================================================== circuit (rev 2.0)
R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
SOT23 = "Package_TO_SOT_SMD:SOT-23"
SOIC8 = "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"
FERRITE = "Inductor_SMD:L_0603_1608Metric"

