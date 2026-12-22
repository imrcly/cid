import sys,os
sys.path.insert(0,os.path.expanduser('~/.claude/skills/board-review/scripts'))
import footprint_check as fc
def load(p):
    d={}
    for f in fc.load_footprints(p):
        pads=sorted((q['num'],q['kind'],q['shape'],round(q['x'],3),round(q['y'],3),q['size'],q['drill'] or ()) for q in f['pads'])
        d[f['ref']]=(f.get('lib') or f.get('name') or f.get('footprint'),fc.geometry_hash(f),pads)
    return d
import pathlib
new=load(pathlib.Path('main-board/main-board.kicad_pcb'))
for r in('d52f417','bbd50e6','eec843f'):
    old=load(pathlib.Path(sys.argv[1]+f'/{r}.kicad_pcb'))
    print('==',r,'only old',sorted(set(old)-set(new)),'only new',sorted(set(new)-set(old)))
    for k in sorted(set(new)&set(old)):
        if old[k][2]!=new[k][2]: print('  PAD GEOMETRY CHANGED',k,old[k][0],'->',new[k][0])
        elif old[k][1]!=new[k][1]: print('  layers/courtyard only',k,old[k][0],'->',new[k][0])
