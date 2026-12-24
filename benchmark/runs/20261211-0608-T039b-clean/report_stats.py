import json, sys, collections
for item in ('cryo2','bottle100','bottle250'):
    s = json.load(open(f'clean_{item}/summary.json'))[item]
    jobs = [json.loads(l) for l in open(f'clean_{item}/jobs.jsonl')]
    trs = [(j['index'], k, t) for j in jobs for k, t in enumerate(j['transfers'])]
    lim = s['limit_xy_mm']
    print(f'== {item}: jobs {len(jobs)} transfers {len(trs)} limit_xy {lim}')
    print(' outcomes', s['outcomes'], 'errors', s['errors'])
    keys = collections.Counter()
    for t in trs: keys.update(t[2].keys())
    print(' keys', sorted(keys))
    print(' outcome counts', collections.Counter(t[2]['outcome'] for t in trs))
    print(' actions nonempty', sum(1 for t in trs if t[2]['actions']), collections.Counter(a if isinstance(a,str) else json.dumps(a)[:60] for t in trs for a in t[2]['actions']))
    print(' recovery nonnull', sum(1 for t in trs if t[2]['recovery']))
    print(' tripped', sum(1 for t in trs if t[2]['tripped']), 'gate_failures', sum(1 for t in trs if t[2]['gate_failures']))
    print(' after_place states', collections.Counter(t[2]['after_place']['state'] for t in trs), 'parked', sum(1 for t in trs if t[2]['after_place']['parked']), 'looks>1', sum(1 for t in trs if t[2]['after_place']['looks']>1))
    print(' audit', collections.Counter(t[2]['audit'] for t in trs), 'placed_ok', sum(t[2]['placed_ok'] for t in trs), 'flipped', sum(t[2]['flipped'] for t in trs), 'aligned', sum(t[2]['aligned'] for t in trs))
    print(' robot contact', sum(1 for t in trs if t[2]['robot_contact_steps']), 'nonpad', sum(1 for t in trs if t[2]['nonpad_contact_steps']), 'neigh>2', sum(1 for t in trs if t[2]['max_neighbour_move_mm']>2), 'neigh max', max(t[2]['max_neighbour_move_mm'] for t in trs))
    xy = [t[2]['seat_xy_err_mm'] for t in trs]; z=[t[2]['seat_z_err_mm'] for t in trs]; tl=[t[2]['tilt_deg'] for t in trs]
    print(' xy>lim', sum(v>lim for v in xy), '|z|>2', sum(abs(v)>2 for v in z), 'tilt>3', sum(v>3 for v in tl))
    cr = sorted(((t[2]['creep_mm'], t[0], t[1], t[2]['tube'], t[2]['fill'], t[2]['creep_xyz_mm']) for t in trs), reverse=True)
    print(' creep>1.5', sum(c[0]>1.5 for c in cr), 'creep>1.45', sum(c[0]>1.45 for c in cr), 'top', cr[:6])
    print(' summary cycle', s['robot_cycle_s'], 'xy', s['seat_xy_err_mm'], 'z', s['seat_z_err_mm'], 'tilt', s['tilt_deg'], 'creep', s['creep_mm'], 'relooks', s['relooks'], 'non_relook_actions', s['non_relook_actions'], 'gate', s['gate_trips'], 'audit', s['audit'])
    cyc=[t[2]['cycle_s'] for t in trs]; import statistics as st
    cyc.sort(); print(' cycle_s (incl look) mean', round(st.mean(cyc),3), 'p95', cyc[int(0.95*len(cyc))-1])
