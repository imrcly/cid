import sys,os,json,urllib.request,time
sys.path.insert(0,os.path.expanduser('~/.claude/skills/board-review/scripts'))
import parts as P
for k in('DIGIKEY_CLIENT_ID','DIGIKEY_CLIENT_SECRET','MOUSER_SEARCH_API_KEY'): os.environ[k]=P.user_env(k)
sys.path[:0]=[str(P.SKILLS/'digikey'/'scripts')]
import provider_digikey as dk
tok,cid=dk.get_oauth_token()
h={"X-DIGIKEY-Client-Id":cid,"Authorization":f"Bearer {tok}","X-DIGIKEY-Locale-Site":"US","X-DIGIKEY-Locale-Currency":"USD","Content-Type":"application/json","Accept":"application/json"}
for kw in('4.7uF 16V X5R 0603 ceramic capacitor','4.7uF 25V X5R 0603 ceramic capacitor','GRM188R61C475','SM05B-SRSS-TB','CI1105M1HR0-NH'):
    b=json.dumps({"Keywords":kw,"Limit":50,"Offset":0}).encode()
    r=json.load(urllib.request.urlopen(urllib.request.Request("https://api.digikey.com/products/v4/search/keyword",data=b,headers=h),timeout=30))
    print('==',kw); n=0
    for p in sorted(r.get('Products',[])+[],key=lambda p:-(p.get('QuantityAvailable') or 0)):
        pr={q['ParameterText']:q['ValueText'] for q in p.get('Parameters',[])}
        if 'capacitor' in kw and not('0603' in pr.get('Package / Case','') and pr.get('Capacitance','').startswith('4.7')): continue
        ct=[v['DigiKeyProductNumber'] for v in p['ProductVariations'] if 'Cut' in v['PackageType']['Name']]
        print('  ',p['ManufacturerProductNumber'],p['Manufacturer']['Name'],ct,p.get('QuantityAvailable'),p['ProductStatus']['Status'],pr.get('Voltage - Rated'),pr.get('Temperature Coefficient'),pr.get('Tolerance'),pr.get('Thickness (Max)')); n+=1
        if n>=7: break
