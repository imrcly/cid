import sys,xml.etree.ElementTree as ET
def pins(p):
    r=ET.parse(p).getroot(); nets={}
    for n in r.iter('net'):
        m=frozenset((x.get('ref'),x.get('pin')) for x in n.iter('node'))
        for k in m: nets[k]=(n.get('name'),m)
    comps={c.get('ref'):(c.findtext('value'),next((f.text for f in c.iter('field') if f.get('name')=='Manufacturer_Part_Number'),None)) for c in r.iter('comp')}
    return nets,comps
a,ca=pins(sys.argv[1]); b,cb=pins(sys.argv[2])
print('parts added',sorted(set(cb)-set(ca)),'removed',sorted(set(ca)-set(cb)))
for k in sorted(set(ca)&set(cb)):
    if ca[k]!=cb[k]: print(' value/MPN',k,ca[k],'->',cb[k])
seen=set()
for k in sorted(set(a)|set(b)):
    ma=a.get(k,(None,frozenset()))[1]; mb=b.get(k,(None,frozenset()))[1]
    if ma!=mb and (ma,mb) not in seen:
        seen.add((ma,mb)); print(' pin',k,a.get(k,('-',))[0],'->',b.get(k,('-',))[0],'| lost',sorted(ma-mb),'| gained',sorted(mb-ma))
