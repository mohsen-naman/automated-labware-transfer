"""T038: compare a re-run of the version 2 fault study (T023, studies V2-15 and V2-50) with its registered record.

Usage:
  .venv/bin/python tools/t038_compare.py <T038 run directory>

For each study S in V2-15 and V2-50 it reads <run>/<S>/cases.jsonl (merged by t008_merge.py) and the registered record
benchmark/runs/20261209-2040-T023-<S>/cases.jsonl, and compares them case by case: same cases in the same order, and
every field equal except the wall-clock fields (wall_s, wall_min, timing_s). It also compares each shard's cell.xml with
the record's. It writes <run>/compare.json and prints one verdict line per criterion; exit 0 only if all hold.

Criteria (benchmark/protocols/T038-protocol.md):
  G1  V2-15: every case identical to T023's record (wall-clock fields apart)
  G2  V2-50: every case identical to T023's record (wall-clock fields apart)
  G3  every shard's cell.xml identical to the record's (the built cell is unchanged)
  G4  the five replays: "5/5 replays matched their records" in <run>/replay.log
"""
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RECORD = {"V2-15": ROOT / "benchmark/runs/20261209-2040-T023-V2-15", "V2-50": ROOT / "benchmark/runs/20261209-2040-T023-V2-50"}
WALL = ("wall_s", "wall_min", "timing_s", "wall_min_per_shard")
REPLAY_OK = "5/5 replays matched their records"


def strip(x):
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if k not in WALL}
    if isinstance(x, list):
        return [strip(v) for v in x]
    return x


def cases(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compare_study(run, study):
    rec_dir, new_dir = RECORD[study], run / study
    rec, new = cases(rec_dir / "cases.jsonl"), cases(new_dir / "cases.jsonl")
    diffs = []
    for i in range(max(len(rec), len(new))):
        a = strip(rec[i]) if i < len(rec) else None
        b = strip(new[i]) if i < len(new) else None
        if a != b:
            keys = sorted({k for k in (a or {}) if (b or {}).get(k) != a.get(k)} | {k for k in (b or {}) if k not in (a or {})})
            diffs.append({"position": i, "kind": (a or b or {}).get("kind"), "index": (a or b or {}).get("index"), "fields": keys})
    xml = {}
    for k in range(3):
        r, n = rec_dir / f"shard{k}" / "cell.xml", new_dir / f"shard{k}" / "cell.xml"
        xml[f"shard{k}"] = {"record": sha(r) if r.exists() else None, "new": sha(n) if n.exists() else None}
        xml[f"shard{k}"]["equal"] = xml[f"shard{k}"]["record"] is not None and xml[f"shard{k}"]["record"] == xml[f"shard{k}"]["new"]
    return {"record_dir": str(rec_dir.relative_to(ROOT)), "record_cases_sha256": sha(rec_dir / "cases.jsonl"),
            "cases_record": len(rec), "cases_new": len(new), "identical": not diffs and len(rec) == len(new) > 0,
            "differences": diffs[:50], "n_differences": len(diffs), "cell_xml": xml}


def main():
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        print(__doc__)
        sys.exit(2)
    run = Path(sys.argv[1])
    out = {s: compare_study(run, s) for s in RECORD}
    log = run / "replay.log"
    replay_ok = log.exists() and REPLAY_OK in log.read_text()
    crit = {
        "G1 V2-15 identical": out["V2-15"]["identical"],
        "G2 V2-50 identical": out["V2-50"]["identical"],
        "G3 cell unchanged": all(v["equal"] for s in out.values() for v in s["cell_xml"].values()),
        "G4 replays": replay_ok,
    }
    result = {"task": "T038", "run": str(run), "studies": out, "criteria": crit, "all_pass": all(crit.values())}
    (run / "compare.json").write_text(json.dumps(result, indent=1))
    for s, v in out.items():
        print(f"{s}: {v['cases_new']} cases against {v['cases_record']} recorded, {v['n_differences']} differ")
    for k, v in crit.items():
        print(f"{'PASS' if v else 'FAIL'}  {k}")
    print(f"ALL PASS: {result['all_pass']}")
    sys.exit(0 if result["all_pass"] else 1)


if __name__ == "__main__":
    main()
