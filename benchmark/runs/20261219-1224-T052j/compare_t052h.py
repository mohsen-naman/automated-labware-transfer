import csv,glob,sys
R,H=sys.argv[1:3]
def jobs(d,s):
    o=[]
    for p in sorted(glob.glob(f'{d}/browser/{s}/**/*.csv',recursive=True)):
        rows=list(csv.DictReader(open(p,encoding='utf-8-sig')))
        o.append((p.split('/')[-1],rows))
    return o
strip=lambda rows,drop:[tuple((k,v) for k,v in r.items() if k not in drop) for r in rows]
for s in ('file','web'):
    a,b=jobs(R,s),jobs(H,s)
    print(s,'jobs T052j',len(a),'T052h',len(b))
    for i in range(max(len(a),len(b))):
        x=a[i] if i<len(a) else None; y=b[i] if i<len(b) else None
        if x and y:
            full=strip(x[1],{'Job'})==strip(y[1],{'Job'}); nost=strip(x[1],{'Job','Start (s)'})==strip(y[1],{'Job','Start (s)'})
            print(i+1,x[0],y[0],'lines',len(x[1]),len(y[1]),'identical but Job:',full,'| but Job and Start:',nost)
            if not nost and len(x[1])==len(y[1]):
                for p,q in zip(x[1],y[1]):
                    for k in p:
                        if k not in('Job','Start (s)') and p[k]!=q[k]: print('     line',p['Line'],k,repr(p[k]),'vs',repr(q[k]))
        z=x or y
        ty=next((k for k in z[1][0] if k.startswith('Tube size') or k in('Type','Item')),None)
        print('     first row:',list(z[1][0].values())[2:11], 'results',{v:sum(r['Result']==v for r in z[1]) for v in {r['Result'] for r in z[1]}})
