import json, sys, glob, os
R = sys.argv[1]
LIM = {'tube15': 2.0, 'tube50': 2.0, 'bottle100': 2.0, 'bottle250': 2.0, 'cryo2': 1.5}
n_jobs = n_rep = harm = 0; worst = {}; other_keys = set(); info_jobs = []
for rj in sorted(glob.glob(f'{R}/**/report.json', recursive=True)):
    d = os.path.dirname(rj); sj = f'{d}/scoring.json'
    if not os.path.exists(sj): continue
    n_jobs += 1
    r = json.load(open(rj)); s = json.load(open(sj))
    truth = {x['line']: x for x in s['rows']}
    for x in s['rows']: other_keys |= set(x) - {'line','from','result','final','seat_xy_mm','seat_z_mm','tilt_deg'}
    if r['summary'].get('info'): info_jobs.append((os.path.relpath(d, R), r['summary']['info'], [m for m in r.get('messages', [])][:3]))
    item = r.get('item'); key = next((k for k in LIM if k in d), None)
    for t in r['tubes']:
        if t['result'] in ('moved', 'placed'):
            n_rep += 1; tr = truth.get(t['line'])
            ok = tr and tr['result'] == 'moved' and tr['final'] == t['to'] and tr['seat_xy_mm'] <= LIM[key] and abs(tr['tilt_deg']) <= 3 and abs(tr['seat_z_mm']) <= 2
            if not ok: harm += 1; print('HARM?', d, t['line'], t['to'], tr)
            worst[key] = max(worst.get(key, 0), tr['seat_xy_mm'] if tr else 0)
        elif truth.get(t['line'], {}).get('result') == 'moved':
            print('moved but not reported moved:', d, t['line'], t['result'])
print('jobs scored', n_jobs, 'items reported moved', n_rep, 'harmful', harm)
print('worst truth seat by type', worst); print('extra truth keys', other_keys)
print('jobs with info entries:', len(info_jobs)); [print(' ', j) for j in info_jobs]
