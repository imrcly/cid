import sys,xml.etree.ElementTree as ET
r=ET.parse(sys.argv[1]).getroot(); want=set(sys.argv[2:])
v={c.get('ref'):c.findtext('value') for c in r.iter('comp')}
for n in r.iter('net'):
    m=[(x.get('ref'),x.get('pin')) for x in n.iter('node')]
    if want&{a for a,_ in m} and n.get('name')!='GND': print(n.get('name'),'|',', '.join(f'{a}.{b}({v[a]})' for a,b in m))
