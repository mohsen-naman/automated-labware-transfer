import json,glob,hashlib,os,subprocess
I='benchmark/runs/20261218-1147-T052i'
t=subprocess.run(['git','diff','HEAD','--name-only','--',I],capture_output=True,text=True,check=True).stdout.split()
print('tracked changes',len(t)); ok=not t
for m in sorted(glob.glob(I+'/layouts-*/lib-*/manifest.json')):
    d=os.path.dirname(m); f=json.load(open(m))['files']
    miss=[n for n in f if not os.path.exists(d+'/'+n)]
    bad=[n for n in f if n not in miss and hashlib.sha256(open(d+'/'+n,'rb').read()).hexdigest()!=f[n]['sha256']]
    un={os.path.relpath(p,d) for p in glob.glob(d+'/**/*.json.gz',recursive=True)}-set(f)
    print(d.split('/')[-1],'listed',len(f),'missing',len(miss),'mismatch',len(bad),'unlisted gz',len(un)); ok&=not(miss or bad or un)
print('PASS' if ok else 'FAIL'); raise SystemExit(not ok)
