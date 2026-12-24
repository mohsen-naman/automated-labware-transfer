"""Coordinator B: T039d tables from the run's jobs.jsonl only (no simulation). Usage: python3 clean_tables.py <run>"""
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
def st(v):
    v = sorted(v); n = len(v)
    return f"n {n} mean {sum(v)/n:.3f} p95 {v[min(n-1, int(0.95*n))]:.3f} max {v[-1]:.3f}" if n else "n 0"
for item in ("cryo2", "bottle100", "bottle250"):
    T = [t for l in open(run / f"clean_{item}" / "jobs.jsonl") for t in json.loads(l)["transfers"]]
    print(f"## {item}: {len(T)} transfers")
    for k in ("cycle_s", "robot_cycle_s"):
        print(f"  {k}: {st([t[k] for t in T if t.get(k) is not None])}")
    rs = [t for t in T if "re-seat" in (t.get("outcome") or "")]
    print(f"  outcomes with a re-seat: {len(rs)}")
    calls = [t for t in T if (t.get("outcome") or "").startswith("operator")]
    for t in calls:
        print(f"  CALL {t.get('tube')}: {t['outcome']} actions={t.get('actions')} placed_at={t.get('placed_at')} seated={t.get('seated')} "
              f"xy={t.get('seat_xy_err_mm')} z={t.get('seat_z_err_mm')} tilt={t.get('tilt_deg')} neighbour={t.get('max_neighbour_move_mm')} "
              f"robot_contact={t.get('robot_contact_steps')} creep={t.get('creep_mm')}")
