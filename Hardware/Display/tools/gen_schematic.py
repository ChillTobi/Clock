"""Schematic of the LED board of the clock: 46 LEDs in the matrix of the main board a light sensor and a 2x9 pin header.

Run with any Python 3; the parts come from ../../Mechanics/display_20_leds.csv.
"""
import csv, json, os
from sch_core import Schematic, S, ROOT, PROJECT

CSV = os.path.join(os.path.dirname(ROOT), "Mechanics", "display_20_leds.csv")
ROWS = ["A", "B", "C", "D", "E", "F", "G", "DP"]                    # anodes, from PORTB through 150R on the main board
COLS = ["DIG1", "DIG2", "DIG3", "DIG4", "AUX", "DAY"]               # common cathodes, switched to GND by the ULN2803A
AUX = {"COL_TOP": "A", "COL_BOT": "B", "UP": "C", "AL1": "D", "AL2": "E", "SYNC1": "F", "SYNC2": "G"}
DAY = dict(zip(("MO", "TU", "WE", "TH", "FR", "SA", "SU"), "ABCDEFG"))
HEADER = ["A_SEG_" + r for r in ROWS] + ["K_" + c for c in COLS] + ["GND", "GND", "AIN_LUX", "+5V"]     # pin 1 ... 18


SENSOR_PINS = (1, 2)                                                 # supply, output


def leds():
    """[(ref, name, row, column, x, y)], numbered column by column."""
    found = {}
    with open(CSV, encoding="utf-8") as h:
        for line in csv.DictReader(h):
            n = line["name"]
            if n.startswith(("SCREW", "HEADER", "LUX")):
                continue
            if n in AUX:
                cell = (AUX[n], "AUX")
            elif n in DAY:
                cell = (DAY[n], "DAY")
            elif n.startswith("DP"):
                cell = ("DP", "DIG" + n[2])
            else:
                cell = (n[1], "DIG" + n[0])
            assert cell not in found
            found[cell] = (n, float(line["x_mm"]), float(line["y_mm"]))
    out = []
    for c in COLS:
        for r in ROWS:
            if (r, c) in found:
                n, x, y = found[(r, c)]
                out.append(("D%d" % (len(out) + 1), n, r, c, x, y))
    return out


def main():
    s = Schematic()
    parts = {(r, c): (ref, n) for ref, n, r, c, _, _ in leds()}
    x0, y0, dx, dy = 137.16, 50.8, 40.64, 22.86
    for j, r in enumerate(ROWS):
        y = y0 + j * dy
        row = [i for i, c in enumerate(COLS) if (r, c) in parts]
        for i in row:
            ref, n = parts[(r, COLS[i])]
            led = s.place("Device:LED", ref, n, x0 + i * dx, y, 180, fp="LED_THT:LED_D3.0mm", fields="top")
            k = led.pin(2)
            s.wire(k, (k[0], y + 7.62))
        s.label("A_SEG_" + r, (x0 - 15.24, y + 7.62), 180)
        s.wire((x0 - 15.24, y + 7.62), (x0 + row[-1] * dx - 3.81, y + 7.62))
    for i, c in enumerate(COLS):
        x = x0 + i * dx + 3.81
        col = [j for j, r in enumerate(ROWS) if (r, c) in parts]
        s.label("K_" + c, (x, y0 - 12.7), 90)
        s.wire((x, y0 - 12.7), (x, y0 + col[-1] * dy))
    j1 = s.place("Connector_Generic:Conn_02x09_Odd_Even", "J1", "2x9 to the main board", 60.96, 101.6, 0,
                 fp="Connector_PinHeader_2.54mm:PinHeader_2x09_P2.54mm_Vertical", fields="none",
                 ref_at=(1.27, -12.7), val_at=(1.27, 24.13))
    for p, name in enumerate(HEADER[:14], 1):
        s.net(name, j1.pin(p), "left" if p % 2 else "right", 5.08)
    a, b = j1.pin(15), j1.pin(16)
    g = (a[0] - 5.08, a[1] + 15.24)
    s.wire(a, (g[0], a[1]), g)
    s.wire(b, (b[0] + 5.08, b[1]), (b[0] + 5.08, g[1]), g)
    s.power("GND", g)
    s.flag((b[0] + 5.08, g[1]))
    s.net("AIN_LUX", j1.pin(17), "left", 12.7)
    five = (j1.pin(18)[0] + 12.7, j1.pin(18)[1])
    s.wire(j1.pin(18), five)
    s.power("+5V", five)
    s.flag(s.wire(five, (five[0] + 10.16, five[1])))
    # light sensor: pin 1 (the longer lead) = supply, pin 2 = current output
    u1 = s.place("Sensor_Optical:SFH309", "U1", "PDIC144-6C/L378", 60.96, 175.26, 0, fp="LED_THT:LED_D3.0mm_FlatTop",
                 fields="none", ref_at=(8.89, -1.27), val_at=(14.5, 1.27))
    collector, emitter = SENSOR_PINS
    assert u1.pin(collector)[1] < u1.pin(emitter)[1]
    s.wire(u1.pin(collector), (u1.pin(collector)[0], u1.pin(collector)[1] - 5.08))
    s.power("+5V", (u1.pin(collector)[0], u1.pin(collector)[1] - 5.08))
    s.net("AIN_LUX", u1.pin(emitter), "down", 5.08)
    s.text("Light sensor ALS-PDIC144-6C/L378, looks through the front panel.\n"
           "Pin 1 = longer lead = +5V, pin 2 = output current, about 0.33 uA per lux.\n"
           "Its flange rests on the back of the front panel, 7 mm above the board.\n"
           "Its load resistor to GND is on the main board (R15).", 20.32, 200.66, 1.6)
    s.text("Matrix as on the main board: anodes A_SEG_* come from PORTB through R1 ... R8 (150R), common cathodes K_* go to U5 (ULN2803A).\n"
           "The columns light one after the other, so 8 resistors on the main board are enough and none sit here.\n"
           "AUX column: A colon top, B colon bottom, C upper dot, D alarm 1, E alarm 2, F and G sync (2 LEDs).\n"
           "DAY column: A Monday ... G Sunday.  All LEDs: 3 mm THT, one type and colour per column.", 20.32, 250, 1.6)
    title = [S("title_block"), [S("title"), "Clock LED board"], [S("date"), "2026-12-23"], [S("rev"), "2.0"],
             [S("comment"), 1, "46 LEDs and a light sensor behind the printed front panel, positions from Mechanics/make_display.py"]]
    s.write(os.path.join(ROOT, PROJECT + ".kicad_sch"), title, paper="A3")
    pro = os.path.join(ROOT, PROJECT + ".kicad_pro")
    if not os.path.exists(pro):
        with open(pro, "w", encoding="utf-8") as h:
            json.dump({"meta": {"filename": PROJECT + ".kicad_pro", "version": 3}, "board": {}, "schematic": {}}, h, indent=2)


if __name__ == "__main__":
    main()
