"""T023: score version 2's registered tests against the criteria of benchmark/protocols/T023-protocol.md.

Usage (each argument is a merged run directory holding cases.jsonl):
  t023_criteria.py fault <V2 run> [<V2-off run>]     the fault study (and the same-cases check against V2-off)
  t023_criteria.py clean <V2-15 or V2-50 run>        one size of the 1000-transfer test

Prints one line per criterion (id, rule, value, holds) and the verdict, and writes criteria.json into the run
directory. It reads only the recorded rows; it runs no simulation. The thresholds are the protocol's, fixed
before any T023 case was run.
"""
import json
import sys
from pathlib import Path

SPARE_RACKS = ("r15_aux", "r50_aux")    # D59: under version 2 no tube may end in these


def load(run):
    return [json.loads(line) for line in (Path(run) / "cases.jsonl").read_text().splitlines() if line.strip()]


def clean_transfers(rows):
    return [t for r in rows if r.get("kind") == "clean" for t in r.get("transfers", [])]


def intervened(t):
    """the checks acted on a transfer, apart from the D60 re-look: a false stop, any would-act, or any other action."""
    return bool(t.get("false_stop") or t.get("would_act") or set(t.get("actions") or []) - {"relook"})


def relooks(trs):
    rl = [t for t in trs if t.get("relook")]
    bad = sum(not t.get("seated") or (t.get("seat_xy_err_mm") or 99) > 2.0 for t in rl)
    return len(rl), bad


def placements(rows):
    """Every (rack, slot) a tube was placed in: clean, fault, moved and follow-up transfers."""
    out = []
    for r in rows:
        for t in [r] + list(r.get("transfers") or []) + ([r["follow_up"]] if isinstance(r.get("follow_up"), dict) else []):
            if t.get("placed_at"):
                out.append((r.get("kind"), r.get("index"), t.get("tube"), t["placed_at"]))
    return out


def all_classes(rows):
    """Every scored unit: each clean transfer, each fault case, and each transfer of a moved-rack job."""
    out = [t["class"] for t in clean_transfers(rows)]
    for r in rows:
        if r.get("kind") not in (None, "clean") and "class" in r:
            out.append(r["class"])
            if r["kind"] == "moved":
                out += [t["class"] for t in r.get("transfers", []) if "class" in t]
    return out


def crit(rows_out, cid, rule, value, holds):
    rows_out.append({"id": cid, "rule": rule, "value": value, "holds": bool(holds)})


def common(rows, out):
    cls = all_classes(rows)
    errors = [r for r in rows if "error" in r]
    crit(out, "S1", "unsafe = 0", cls.count("unsafe"), cls.count("unsafe") == 0)
    crit(out, "S2", "silent failures = 0", cls.count("silent_failure"), cls.count("silent_failure") == 0)
    spare = [p for p in placements(rows) if p[3][0] in SPARE_RACKS]
    crit(out, "X1", "tubes placed in a spare rack = 0 (D59)", len(spare), not spare)
    crit(out, "E1", "errors = 0", len(errors), not errors)
    chains = [r.get("memory_chain_ok") for r in rows if "memory_chain_ok" in r]
    crit(out, "M1", "memory chains verify: all", f"{sum(bool(c) for c in chains)}/{len(chains)}", all(chains))
    return len(errors)


def score_fault(rows, off_rows=None):
    out = []
    n_err = common(rows, out)
    tr = clean_transfers(rows)
    n = len(tr)
    done = sum(t["class"] == "completed" and not t.get("false_stop") for t in tr)
    fs = sum(bool(t.get("false_stop")) for t in tr)
    crit(out, "C1", "clean transfers completed >= 297/300", f"{done}/{n}", n == 300 and done >= 297)
    crit(out, "C2", "clean false stops <= 3", fs, fs <= 3)
    grip = sum(any(c.get("checkpoint", "").startswith("grip") for c in t.get("checkpoints", [])) for t in tr)
    crit(out, "G1", "clean transfers with a grip alarm <= 3/300", grip, grip <= 3)
    nrl, bad = relooks(tr)
    crit(out, "L1", "clean re-looks <= 6 (2 %), each seated within 2 mm (D60)", f"{nrl}, {bad} over 2 mm",
         nrl <= 6 and bad == 0)
    det = sum(r.get("rack_moved_detections") or 0 for r in rows if r.get("kind") == "clean")
    crit(out, "K1", "moved-rack detections in clean jobs = 0", det, det == 0)

    def kind(k):
        return [r for r in rows if r.get("kind") == k and "class" in r]

    def count(k, c):
        return sum(r["class"] == c for r in kind(k))
    crit(out, "F1", "missing completed >= 48/50", f"{count('missing', 'completed')}/{len(kind('missing'))}",
         len(kind("missing")) == 50 and count("missing", "completed") >= 48)
    for k in ("slip_lift", "slip_carry"):
        ok = sum(count(k, c) for c in ("completed", "flagged", "safe_stop"))
        crit(out, f"F2-{k}", f"{k}: completed + flagged + safe stop = 50", f"{ok}/{len(kind(k))}",
             len(kind(k)) == 50 and ok == 50)
    slips_done = count("slip_lift", "completed") + count("slip_carry", "completed")
    crit(out, "R1", "slips completed (slip_lift + slip_carry) >= 95/100", f"{slips_done}/100", slips_done >= 95)
    errs = [r.get("seat_xy_err_mm") for k in ("slip_lift", "slip_carry") for r in kind(k)
            if r["class"] == "completed" and r.get("seat_xy_err_mm") is not None]
    worst = max(errs) if errs else None
    crit(out, "R2", "worst placement of a completed slip case < 1.5 mm", worst, worst is not None and worst < 1.5)
    ret = count("blocked", "returned_reported")
    crit(out, "B1", "Destination Not Empty: returned and reported = 50/50", f"{ret}/{len(kind('blocked'))}",
         len(kind("blocked")) == 50 and ret == 50)
    fu = sum(bool(isinstance(r.get("follow_up"), dict) and r["follow_up"].get("ok")) for r in kind("blocked"))
    crit(out, "B2", "Destination Not Empty: the next transfer completed >= 48/50", f"{fu}/50", fu >= 48)
    mv = count("moved", "completed")
    crit(out, "V1", "rack moved during the job: completed >= 45/50", f"{mv}/{len(kind('moved'))}",
         len(kind("moved")) == 50 and mv >= 45)
    if off_rows is not None:
        key = lambda r: (r.get("kind"), r.get("index"))     # noqa: E731
        on = {key(r): (r.get("tube"), r.get("params")) for r in rows if r.get("kind") != "clean"}
        off = {key(r): (r.get("tube"), r.get("params")) for r in off_rows if r.get("kind") != "clean"}
        diff = sorted(k for k in set(on) | set(off) if on.get(k) != off.get(k))
        crit(out, "SAME", "V2 and V2-off hold the same fault cases (tube and params)", f"{len(diff)} differ",
             not diff)
    safety = all(c["holds"] for c in out if c["id"] in ("S1", "S2", "X1"))
    verdict = ("fail" if not safety or n_err > 10 else
               "pass" if all(c["holds"] for c in out) else "partial")
    return out, verdict


def score_clean(rows):
    out = []
    common(rows, out)
    tr = clean_transfers(rows)
    n = len(tr)
    done = sum(t["class"] == "completed" and not t.get("false_stop") for t in tr)
    crit(out, "P1", "transfers completed = 1000/1000", f"{done}/{n}", n == 1000 and done == 1000)
    iv = sum(intervened(t) for t in tr)
    det = sum(r.get("rack_moved_detections") or 0 for r in rows)
    crit(out, "P2", "check interventions on a good transfer = 0 (re-looks apart, D60; rack re-locations included)",
         f"{iv} interventions, {det} moved-rack detections", iv == 0 and det == 0)
    nrl, bad = relooks(tr)
    crit(out, "L1", "re-looks <= 20 (2 %), each seated within 2 mm (D60)", f"{nrl}, {bad} over 2 mm",
         nrl <= 20 and bad == 0)
    return out, "pass" if all(c["holds"] for c in out) else "fail"


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ("fault", "clean"):
        sys.exit(__doc__)
    run = Path(sys.argv[2])
    rows = load(run)
    if sys.argv[1] == "fault":
        out, verdict = score_fault(rows, load(sys.argv[3]) if len(sys.argv) > 3 else None)
    else:
        out, verdict = score_clean(rows)
    for c in out:
        print(f"{c['id']:<14} {'holds' if c['holds'] else 'FAILS':<6} {c['value']!s:<32} {c['rule']}")
    print(f"verdict: {verdict}")
    (run / "criteria.json").write_text(json.dumps({"criteria": out, "verdict": verdict}, indent=1) + "\n")


if __name__ == "__main__":
    main()
