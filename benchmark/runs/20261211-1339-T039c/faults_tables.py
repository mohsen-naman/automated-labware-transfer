"""Coordinator B: report tables for T039 and T039b part F, read from the run's case records only (no simulation).
Usage: python3 faults_tables.py <run directory>"""
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
for item in ("cryo2", "bottle100", "bottle250"):
    rows = [json.loads(l) for l in open(run / f"faults_{item}" / "cases.jsonl")]
    for kind in ("missing", "blocked", "moved"):
        rs = [r for r in rows if r["kind"] == kind]
        w = {}
        for r in rs: w[r["word"]] = w.get(r["word"], 0) + 1
        print(f"## {item} {kind}: cases {len(rs)}, " + ", ".join(f"{k} {v}" for k, v in sorted(w.items())))
        for r in rs:
            subs = r.get("transfers") or [r]
            calls = [t for t in subs if (t.get("outcome") or "").startswith("operator called")]
            fu = r.get("follow_up") or {}
            bad = [t for t in subs if t.get("class") not in (None, "completed", "returned_reported", "not_attempted")]
            if r["word"] != "recovered" or calls or bad or (fu and not fu.get("ok", True)):
                print(f"  case {r['index']}: class {r['class']}")
                for t in calls: print(f"    operator call: {t.get('tube')}: {t['outcome']} actions={t.get('actions')}")
                for t in bad:
                    if t not in calls: print(f"    {t.get('tube')}: {t.get('outcome')} class={t.get('class')} seated={t.get('seated')} xy={t.get('seat_xy_err_mm')} z={t.get('seat_z_err_mm')} tilt={t.get('tilt_deg')} audit={t.get('audit_placed')}")
                if fu and not fu.get("ok", True): print(f"    follow-up: {json.dumps(fu)}")
            for rel in r.get("relocations") or []:
                m = rel.get("mark") or {}
                print(f"  case {r['index']} relocation: holder {rel['rack']} turned {r['params'].get('yaw_deg')} deg (nominal {r['params'].get('yaw_nominal_deg')}),"
                      f" result {rel.get('result')}, centre_error_mm {rel.get('centre_error_mm')}, yaw_error_deg {rel.get('yaw_error_deg')},"
                      f" fits_yaw {rel.get('fits_yaw')}, fits_half_turn {rel.get('fits_half_turn')}, mark {m.get('status')} flip={m.get('flip')} {m.get('reason') or ''},"
                      f" resolved_by_mark {rel.get('resolved_by_mark', False)}, v5_apart_mm {(rel.get('search') or {}).get('v5_apart_mm')}")
