"""LED_Board.step for SimpleCAD's assembly: the board with holes, header and simplified LEDs.

Run with KiCad's Python. KiCad's own LED model makes 280 000 triangles for 46 LEDs; the one written here
has the same size (flange 3.8 x 1, body 3.0, 5.3 mm high, legs) and only a few flat faces.
"""
import os, subprocess, sys, tempfile
import pcbnew
from step_solids import led_solids, step_text, write_sensor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"

def main():
    out = os.path.join(ROOT, "LED_Board.step")
    with tempfile.TemporaryDirectory() as tmp:               # a copy: the board file itself stays as it is
        led = os.path.join(tmp, "led.step")
        with open(led, "w", encoding="ascii") as h:
            h.write(step_text(led_solids()))
        board = pcbnew.LoadBoard(os.path.join(ROOT, "LED_Board.kicad_pcb"))
        for fp in board.GetFootprints():
            if fp.GetReference().startswith("D"):
                models = fp.Models()
                model = models[0]
                model.m_Filename = led
                model.m_Offset = pcbnew.VECTOR3D(0, 0, 0)
                models[0] = model
            elif fp.GetReference() == "U1":              # ${KIPRJMOD} would point to the temporary folder
                models = fp.Models()
                model = models[0]
                model.m_Filename = write_sensor(ROOT)
                models[0] = model
        copy = os.path.join(tmp, "LED_Board.kicad_pcb")
        pcbnew.SaveBoard(copy, board)
        run = subprocess.run([CLI, "pcb", "export", "step", "-f", "-o", out, copy], capture_output=True, text=True)
        print((run.stdout + run.stderr).strip()[-600:])
    print(out, os.path.getsize(out) // 1024, "KB")


main()
sys.stdout.flush()
os._exit(0)
