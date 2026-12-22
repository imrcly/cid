"""Point a board footprint's (first) 3D model at a file with a given rotation, and print the absolute
position of a pad, for checking the result in an exported STEP. KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" set_model.py board.kicad_pcb REF MODEL_PATH RX RY RZ PAD [--apply]
"""
import sys

import pcbnew

board_path, ref, model, rx, ry, rz, pad_no = sys.argv[1:8]
apply = "--apply" in sys.argv
board = pcbnew.LoadBoard(board_path)
fp = board.FindFootprintByReference(ref)
m = fp.Models()[0]
print(f"{ref} at ({pcbnew.ToMM(fp.GetPosition().x):.3f}, {pcbnew.ToMM(fp.GetPosition().y):.3f}) rot {fp.GetOrientationDegrees()}")
print(f"model now: {m.m_Filename} rot ({m.m_Rotation.x}, {m.m_Rotation.y}, {m.m_Rotation.z}) offset ({m.m_Offset.x}, {m.m_Offset.y}, {m.m_Offset.z})")
pad = next(p for p in fp.Pads() if p.GetNumber() == pad_no)
print(f"pad {pad_no} absolute ({pcbnew.ToMM(pad.GetPosition().x):.3f}, {pcbnew.ToMM(pad.GetPosition().y):.3f})")
if apply:
    m.m_Filename = model
    m.m_Rotation = pcbnew.VECTOR3D(float(rx), float(ry), float(rz))
    m.m_Offset = pcbnew.VECTOR3D(0, 0, 0)
    pcbnew.SaveBoard(board_path, board)
    print(f"model set: {model} rot ({rx}, {ry}, {rz})")
