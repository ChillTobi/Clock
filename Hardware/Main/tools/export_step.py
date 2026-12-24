"""Clock.step for SimpleCAD's assembly. Run with KiCad's Python.

KiCad's own export of this board makes 1.8 million triangles; here the round parts are replaced by simple solids
of the same size and the small solder holes are left out (M4 holes and slots stay). The board file itself stays as it is.
"""
import os, subprocess, sys, tempfile
import pcbnew
from step_solids import step_text
from part_solids import PARTS, MISSING

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"


def write(folder, solids):
    os.makedirs(folder, exist_ok=True)
    for name, faces in solids.items():
        with open(os.path.join(folder, name + '.step'), 'w', encoding='ascii') as h:
            h.write(step_text(faces, name))


def main():
    out = os.path.join(ROOT, 'Clock.step')
    write(os.path.join(ROOT, '3d'), MISSING)
    with tempfile.TemporaryDirectory() as tmp:
        write(tmp, PARTS)
        board = pcbnew.LoadBoard(os.path.join(ROOT, 'Clock.kicad_pcb'))
        swapped = 0
        for via in [t for t in board.GetTracks() if t.GetClass() == 'PCB_VIA']:
            board.Delete(via)
        for fp in board.GetFootprints():
            if not fp.GetReference().startswith('H'):
                for pad in fp.Pads():
                    if pad.GetDrillSizeX():
                        pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
                        pad.SetDrillSize(pcbnew.VECTOR2I(0, 0))
            models = fp.Models()
            for i in range(len(models)):
                m = models[i]
                name = os.path.splitext(os.path.basename(m.m_Filename))[0]
                if name in PARTS:
                    m.m_Filename = os.path.join(tmp, name + '.step')
                    swapped += 1
                    if name == 'LED_D5.0mm':
                        m.m_Offset = pcbnew.VECTOR3D(0, 0, 0)
                elif '${KIPRJMOD}' in m.m_Filename:              # would point to the temporary folder
                    m.m_Filename = m.m_Filename.replace('${KIPRJMOD}', ROOT)
                models[i] = m
        copy = os.path.join(tmp, 'Clock.kicad_pcb')
        pcbnew.SaveBoard(copy, board)
        run = subprocess.run([CLI, 'pcb', 'export', 'step', '-f', '--subst-models', '-o', out, copy], capture_output=True, text=True)
        print(swapped, 'parts simplified;', (run.stdout + run.stderr).strip()[-600:])
    print(out, os.path.getsize(out) // 1024, 'KB')


main()
sys.stdout.flush()
os._exit(0)
