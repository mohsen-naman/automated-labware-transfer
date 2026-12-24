"""T012: pair every case of the supervisor-off run with the same case of T008c (supervisor on).

Usage:
  .venv/bin/python tools/t012_compare.py <T008c run directory> <T012 run directory>
Writes comparison.json and comparison.md into the T012 run directory. Exits with an error if any pair's
drawn case (conditions, source tube, fault parameters, clean picks) differs: then the arms are not the same cases.
Protocol: benchmark/protocols/T012-protocol.md.
"""
import json
import sys
from pathlib import Path

CLASSES = ("completed", "flagged", "safe_stop", "silent_failure", "unsafe", "not_attempted")
ARMS = ("clean", "missing", "slip_lift", "slip_carry", "blocked", "shifted")
SAME = ("conditions", "source", "params", "picks")


def load(run):
    rows = {}
    for line in open(Path(run) / "cases.jsonl"):
        r = json.loads(line)
        rows[(r["kind"], r["index"])] = r
    return rows


def units(rows, arm):
    """Scored units of an arm: clean transfers, or fault cases."""
    out = []
    for (kind, _), r in sorted(rows.items()):
        if kind != arm or "error" in r:
            continue
        out += r["transfers"] if arm == "clean" else [r]
    return out


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    on_dir, off_dir = Path(sys.argv[1]), Path(sys.argv[2])
    on, off = load(on_dir), load(off_dir)
    mismatched = [list(k) for k in off if k not in on or any(on[k].get(f) != off[k].get(f) for f in SAME)]
    if mismatched:
        sys.exit(f"not the same cases: {mismatched[:10]} ({len(mismatched)} in all)")
    table = {}
    for arm in ARMS:
        a_off, a_on = units(off, arm), units({k: on[k] for k in off if k in on}, arm)   # paired cases only
        row = {"cases": {"off": len(a_off), "on": len(a_on)},
               "off": {c: sum(u["class"] == c for u in a_off) for c in CLASSES},
               "on": {c: sum(u["class"] == c for u in a_on) for c in CLASSES},
               "off_checks_would_act": sum(bool(u.get("would_act")) for u in a_off)}
        if arm != "clean":           # per case: what the supervisor changed
            pairs = [(off[k], on[k]) for k in sorted(off) if k[0] == arm and "error" not in off[k] and k in on
                     and "error" not in on[k]]
            bad = ("silent_failure", "unsafe")
            row["rescued"] = sum(f["class"] in bad and n["class"] == "completed" for f, n in pairs)
            row["made_safe"] = sum(f["class"] in bad and n["class"] in ("safe_stop", "flagged") for f, n in pairs)
            row["worse_with_supervisor"] = [[f["index"], f["class"], n["class"]] for f, n in pairs
                                            if f["class"] not in bad and n["class"] in bad]
        table[arm] = row
    errors = {"off": sum("error" in r for r in off.values()), "on": sum("error" in r for r in on.values())}
    out = {"t008c_run": str(on_dir), "t012_run": str(off_dir), "same_cases": True, "pairs": len(off),
           "errors": errors, "arms": table}
    (off_dir / "comparison.json").write_text(json.dumps(out, indent=2))
    lines = ["| Arm | Cases | Without the supervisor: completed / silent failure / unsafe | "
             "With the supervisor: completed / safe stop / silent failure / unsafe | Rescued | Made safe |",
             "|---|---|---|---|---|---|"]
    for arm, r in table.items():
        f, n = r["off"], r["on"]
        lines.append(f"| {arm} | {r['cases']['off']} | {f['completed']} / {f['silent_failure']} / {f['unsafe']} | "
                     f"{n['completed']} / {n['safe_stop']} / {n['silent_failure']} / {n['unsafe']} | "
                     f"{r.get('rescued', '—')} | {r.get('made_safe', '—')} |")
    (off_dir / "comparison.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"pairs {len(off)}, same cases: yes, errors off {errors['off']} on {errors['on']}")


if __name__ == "__main__":
    main()
