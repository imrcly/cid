"""Largest CL10A226MP8NUNE body (1.85 x 1.05 x 1.05 mm) at each bulk capacitor: gap to the case parts and display."""
import os
import sys

from build123d import Box, Pos, Rotation, import_step

CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path.insert(0, os.path.join(CID, 'case', 'parametric'))
import cid_params as CP

BOARD_X, BOARD_Y, BOARD_TOP = -96, 215, 14.8  # case/checks/board-fit/run_cid.py PLACE, board 1.6 mm thick
CAPS = {'C11': (110.390, 149.534, 90), 'C12': (115.933, 136.405, 0), 'C15': (115.900, 108.500, 0),
        'C21': (110.000, 135.910, 90), 'C29': (116.325, 148.950, 90)}
out = os.path.join(CID, 'case', 'parametric', 'out')
near = {n: import_step(os.path.join(out, n + '.step')) for n in ('cid_base', 'cid_top', 'cid_bracket', 'cid_laser_clip')}
near['LCD module'], near['laser module'] = CP.lcd_module(), CP.laser_module()
live = [s.bounding_box() for s in import_step(os.path.join(CID, 'case', 'checks', 'board-fit', 'scene', 'board-live.step')).solids()]
for ref, (x, y, rot) in CAPS.items():
    body = Pos(BOARD_X + x, BOARD_Y - y, BOARD_TOP + 1.05 / 2) * Rotation(0, 0, rot) * Box(1.85, 1.05, 1.05)
    c = body.center()
    assert any(abs(b.center().X - c.X) < 0.1 and abs(b.center().Y - c.Y) < 0.1 and abs(b.min.Z - BOARD_TOP) < 0.1
               and 0.7 < b.size.Z < 0.9 for b in live), f'{ref}: no capacitor body on the live board here'
    gaps = sorted((body.distance_to(s), n) for n, s in near.items())
    assert gaps[0][0] > 0.5, (ref, gaps)
    print(ref, ', '.join(f'{n} {d:.2f} mm' for d, n in gaps[:3]))
