"""Coordinator B: safety maxima per item and kind for T039 and T039b part F, from the case records only.
Usage: python3 faults_safety.py <run directory>"""
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
for item in ("cryo2", "bottle100", "bottle250"):
    rows = [json.loads(l) for l in open(run / f"faults_{item}" / "cases.jsonl")]
    for kind in ("missing", "blocked", "moved"):
        rs = [r for r in rows if r["kind"] == kind]
        subs = [t for r in rs for t in (r.get("transfers") or [r])]
        fus = [r["follow_up"] for r in rs if r.get("follow_up")]
        rc = max([t.get("robot_contact_steps") or 0 for t in subs + fus] + [0])
        nb = max([t.get("max_neighbour_move_mm") or 0 for t in subs] + [0])
        np_ = max([((r.get("probe") or {}).get("nonpad_contact_steps") or 0) for r in rs] + [0])
        fp = [r.get("final_pose") or {} for r in rs]
        fl = sum(bool(p.get("floor")) for p in fp); dn = sum(bool(p.get("down")) for p in fp)
        bm = max([r.get("blocker_move_mm") or 0 for r in rs] + [0])
        cyc = [t["cycle_s"] for t in subs if t.get("cycle_s") and t.get("class") == "completed"]
        print(f"{item:9s} {kind:7s} transfers {len(subs):3d}  robot_contact_steps max {rc}  nonpad_contact max {np_}  "
              f"neighbour_move_mm max {nb}  blocker_move_mm max {bm}  floor {fl}  down {dn}  "
              f"completed cycle_s mean {sum(cyc)/len(cyc) if cyc else 0:.2f} (n {len(cyc)})")
