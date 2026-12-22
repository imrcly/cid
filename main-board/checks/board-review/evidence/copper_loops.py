import pcbnew,sys
b=pcbnew.LoadBoard('main-board/main-board.kicad_pcb')
mm=pcbnew.ToMM
boxes={'3V3 a':(119.5,105.2,120.8,106.0,'+3V3'),'3V3 b':(106.0,131.5,106.9,133.4,'+3V3'),'GND a':(112.2,148.1,113.4,149.6,'GND'),'GND b':(110.2,149.8,111.4,151.5,'GND')}
for n,(x0,y0,x1,y1,net) in boxes.items():
    print('==',n)
    for t in b.GetTracks():
        if t.GetNetname()!=net: continue
        s,e=t.GetStart(),t.GetEnd()
        if all(x0<=mm(p.x)<=x1 and y0<=mm(p.y)<=y1 for p in(s,e)):
            print('  ','via' if t.Type()==pcbnew.PCB_VIA_T else b.GetLayerName(t.GetLayer()),round(mm(s.x),3),round(mm(s.y),3),round(mm(e.x),3),round(mm(e.y),3),'w',round(mm(t.GetWidth(pcbnew.F_Cu) if t.Type()==pcbnew.PCB_VIA_T else t.GetWidth()),2))
    for f in b.GetFootprints():
        for p in f.Pads():
            c=p.GetPosition()
            if x0-.8<=mm(c.x)<=x1+.8 and y0-.8<=mm(c.y)<=y1+.8 and p.GetNetname()==net: print('   pad',f.GetReference(),p.GetNumber(),round(mm(c.x),2),round(mm(c.y),2))
