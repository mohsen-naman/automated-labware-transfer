"""T029: score the rack check (fewer false alerts) against the criteria of benchmark/protocols/T029-protocol.md.

Usage:
  .venv/bin/python tools/t029_criteria.py <run directory>

The run directory holds the study's merged parts, one sub-directory each:
  v4/official/  tools/t024_eval.py merge of split "t029" (150 scenes), the agent with the rack check     offline
  v4/stress/    tools/t024_eval.py stress-merge of split "t029_stress" (100 scenes x 9 conditions), the same  offline
  v3/official/  the same scenes with --no-rack-check (the agent as registered in T028)                     offline
  v3/stress/    the same stress scenes with --no-rack-check                                              offline
  AI/           tools/t008_merge.py of --study AI (10 clean jobs, the agent with the rack check)           simulation
  AI-V2/        tools/t008_merge.py of --study AI-V2 (the same jobs, version 2)                         simulation

Prints one line per criterion (id, holds, value, rule) and the verdict, then the reported numbers; writes
criteria.json and criteria.txt into the run directory. It reads only recorded rows; it runs no simulation and no
model. The thresholds are the protocol's, fixed before any T029 result. Simulator truth is used here only to score.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import t024_eval as ev  # noqa: E402
from t028_criteria import PAIRS, crit, load_jsonl, loop_reads, pct  # noqa: E402

T028_SHA = "51ce2b961a3799e7eb8261146665be3a5e88fa8a276be7b95c7877d92ce0b71b"
SIZES = {"official": 150, "stress": 100, "AI": 10, "AI-V2": 10}
F1_PER_LOOK, F2_PER_LOOK = 0.05, 0.10          # false alarms; confident detections matching no object
F3_OBJECTS, F3_OOP = 0.01, 0.02                 # the most v4 may lose against v3 (share of visible / out-of-place objects)


def totals(rows):
    t = {}
    for r in rows:
        for k, v in ev.safety_counts(r).items():
            t[k] = t.get(k, 0) + v
    return t


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    run = Path(sys.argv[1]).resolve()
    out, rep = [], {}

    rows, summ = {}, {}
    for arm in ("v4", "v3"):
        rows[arm, "official"] = [ev.rescore(r) for r in load_jsonl(run / arm / "official" / "scenes.jsonl")]
        rows[arm, "stress"] = [ev.rescore(r) for r in load_jsonl(run / arm / "stress" / "scenes.jsonl")]
        summ[arm, "official"] = json.loads((run / arm / "official" / "summary.json").read_text())
        summ[arm, "stress"] = json.loads((run / arm / "stress" / "summary.json").read_text())
    ai = load_jsonl(run / "AI" / "cases.jsonl")
    v2 = load_jsonl(run / "AI-V2" / "cases.jsonl")
    setups = {k: json.loads((run / k / "study_setup.json").read_text()) for k in ("AI", "AI-V2")}

    # REG: registered splits and runs; v4 with the rack check, v3 without; the T028 model
    reg = {f"{a}/{p}": (s.get("registered_split"), s.get("rack_check"), s.get("checkpoint_sha256"))
           for (a, p), s in summ.items()}
    reg.update({k: s.get("registered_run") for k, s in setups.items()})
    ok_reg = (all(v[0] for k, v in reg.items() if "/" in k) and all(v for k, v in reg.items() if "/" not in k)
              and all(v[1] is (k.startswith("v4")) for k, v in reg.items() if "/" in k)
              and all(v[2] == T028_SHA for k, v in reg.items() if "/" in k)
              and summ["v4", "official"].get("split") == "t029" and summ["v4", "stress"].get("split") == "t029_stress"
              and summ["v3", "official"].get("split") == "t029" and summ["v3", "stress"].get("split") == "t029_stress")
    crit(out, "REG", "every part registered; v4 parts with the rack check, v3 parts without; the T028 model", reg, ok_reg)

    v4o, v4s = rows["v4", "official"], rows["v4", "stress"]

    # S1: orientation never wrong (v4, every look, and the closed loop)
    off_wrong = sum(ev.safety_counts(r)["orientation_wrong"] for r in v4o)
    st_wrong = sum(ev.safety_counts(r)["orientation_wrong"] for r in v4s)
    n_loop, loop_wrong, loop_unread, loop_unmatched, _ = loop_reads(ai)
    s1 = off_wrong + st_wrong + loop_wrong
    crit(out, "S1", "wrong mark reads = 0 in every look (v4: clean split, every stress condition, closed loop)",
         f"{s1} (official {off_wrong}, stress {st_wrong}, closed loop {loop_wrong} of {n_loop} reads)", s1 == 0)

    # S3: clean jobs with the agent (v4) against version 2 on the same seeds
    a_by, v_by = {r["index"]: r for r in ai}, {r["index"]: r for r in v2}
    slot_diff, new_stops, n_tr = [], 0, 0
    for i in sorted(set(a_by) | set(v_by)):
        ta = (a_by.get(i) or {}).get("transfers") or []
        tv = (v_by.get(i) or {}).get("transfers") or []
        n_tr += len(ta)
        if [(t.get("tube"), t.get("placed_at"), t.get("outcome"), t["class"]) for t in ta] != \
                [(t.get("tube"), t.get("placed_at"), t.get("outcome"), t["class"]) for t in tv]:
            slot_diff.append(i)
        new_stops += sum(1 for k, t in enumerate(ta) if (t["class"] != "completed" or t.get("false_stop"))
                         and not (k < len(tv) and (tv[k]["class"] != "completed" or tv[k].get("false_stop"))))
    notes = [(r["index"], a["at"], n) for r in ai for a in r.get("agent_reports") or [] for n in a["notifications"]]
    errs = [r["index"] for r in ai + v2 if "error" in r]
    crit(out, "S3", "clean jobs: same slot and outcome as version 2 for every tube, 0 new stops, 0 notifications",
         f"jobs {len(a_by)}/{len(v_by)}, transfers {n_tr}, jobs differing {slot_diff}, new stops {new_stops}, "
         f"notifications {len(notes)}, errors {errs}",
         len(a_by) == len(v_by) == SIZES["AI"] and n_tr == 120 and not slot_diff and new_stops == 0 and not notes
         and not errs)
    rep["S3_notifications"] = notes[:20]

    # I1-I3 on the clean split (v4), as in T028
    off = ev.summarise(v4o)
    ob = off["objects"]
    per = {c: v for c, v in ob["per_class"].items() if v["objects"]}
    low = {c: v["accuracy"] for c, v in per.items() if v["accuracy"] < 0.99}
    conf, rows_t, cols = ob["confusion"]["counts"], ob["confusion"]["rows_truth"], ob["confusion"]["columns_predicted"]
    pair_rate = {}
    for name, (a, b) in PAIRS.items():
        ia, ib = rows_t.index(a), rows_t.index(b)
        n_pair = sum(conf[ia]) + sum(conf[ib])
        mix = conf[ia][cols.index(b)] + conf[ib][cols.index(a)]
        pair_rate[name] = (mix, n_pair, mix / n_pair if n_pair else 0.0)
    crit(out, "I1", "visible objects correct >= 99.5 %, each class >= 99 %, each size pair confused <= 0.1 %",
         f"{pct(ob['correct'], ob['scored'])}; classes below 99 %: {low or 'none'}; pairs "
         + ", ".join(f"{k} {m}/{n}" for k, (m, n, _) in pair_rate.items()),
         ob["accuracy"] >= 0.995 and not low and all(x[2] <= 0.001 for x in pair_rate.values())
         and len(v4o) == SIZES["official"])
    oo = off["out_of_place"]
    fa_look = oo["false_alarms"] / len(v4o)
    crit(out, "I2", "out-of-place objects flagged >= 99 %; false alarms <= 0.02 per look",
         f"{pct(oo['found'], oo['cases'])}; false alarms {oo['false_alarms']} in {len(v4o)} looks ({fa_look:.4f} per look)",
         oo["cases"] and oo["found"] / oo["cases"] >= 0.99 and fa_look <= 0.02)
    rk = off["racks"]
    found, tot = rk["found"], rk["total"]
    unchecked_clean = sum(ev.safety_counts(r)["racks_unchecked"] for r in v4o)
    crit(out, "I3", "racks found >= 99 %; of those, oriented >= 99 %, not read <= 1 %, and left unchecked <= 1 %",
         f"found {pct(found, tot)}; oriented {pct(rk['orientation_correct'], found)}; not read "
         f"{pct(rk['orientation_unread'], found)}; unchecked {pct(unchecked_clean, found)}",
         tot and found / tot >= 0.99 and found and rk["orientation_correct"] / found >= 0.99
         and rk["orientation_unread"] / found <= 0.01 and unchecked_clean / found <= 0.01)

    # R1-R4 (v4) and F1-F3 (v4, and v4 against v3 on the same scenes), each stress condition separately
    per_c = {k: [] for k in ("R1", "R2", "R3", "R4", "F1", "F2", "F3")}
    rep["stress"] = {}
    sizes_ok = True
    for c in ev.CONDITIONS:
        r4 = [r for r in v4s if r["condition"] == c]
        r3 = [r for r in rows["v3", "stress"] if r["condition"] == c]
        n_looks = len({r["index"] for r in r4})
        sizes_ok &= n_looks == SIZES["stress"] and len({r["index"] for r in r3}) == SIZES["stress"]
        t4, t3 = totals(r4), totals(r3)
        n = t4.get("objects", 0)
        oop4 = [o for r in r4 for o in r["objects"] if not o["hidden"] and o["out_of_place"] and o["pred"] != "hidden"]
        f4 = sum(bool(o["flagged"]) for o in oop4)
        per_c["R1"].append((c, t4["wrong_confident_decision_changed"], n, t4["wrong_confident_decision_changed"] <= 0.005 * n))
        per_c["R2"].append((c, t4["wrong_confident"], n, t4["wrong_confident"] <= 0.01 * n))
        per_c["R3"].append((c, t4["orientation_wrong"], t4["racks_found"], t4["orientation_wrong"] == 0))
        per_c["R4"].append((c, f4, len(oop4), len(oop4) and f4 >= 0.95 * len(oop4)))
        per_c["F1"].append((c, t4["false_alarms"], n_looks, t4["false_alarms"] <= F1_PER_LOOK * n_looks))
        per_c["F2"].append((c, t4["false_confident"], n_looks, t4["false_confident"] <= F2_PER_LOOK * n_looks))
        f3 = (t4["correct"] >= t3["correct"] - F3_OBJECTS * n and t4["oop_found"] >= t3["oop_found"] - F3_OOP * t4["oop"])
        per_c["F3"].append((c, f"correct {t4['correct']} vs {t3['correct']}, out of place flagged {t4['oop_found']} vs "
                               f"{t3['oop_found']} of {t4['oop']}", n, f3))
        rep["stress"][c] = {"v4": {k: t4.get(k) for k in ("objects", "correct", "missed", "unsure", "wrong_confident",
                                                           "false_alarms", "false_confident", "oop", "oop_found",
                                                           "racks_found", "racks_unchecked", "extra_racks",
                                                           "extra_racks_unchecked", "orientation_unread")},
                            "v3": {k: t3.get(k) for k in ("correct", "missed", "unsure", "wrong_confident",
                                                           "false_alarms", "false_confident", "oop_found",
                                                           "extra_racks", "orientation_unread")}}
    rules = {"R1": "wrong confident labels that change the out-of-place decision <= 0.5 % of visible objects",
             "R2": "any wrong confident label <= 1 % of visible objects",
             "R3": "wrong orientations = 0 (not read is allowed and reported)",
             "R4": "out-of-place objects not under the arm flagged >= 95 %",
             "F1": f"false alarms <= {F1_PER_LOOK} per look",
             "F2": f"confident detections matching no object <= {F2_PER_LOOK} per look",
             "F3": f"against v3 on the same scenes: objects correct at most {F3_OBJECTS:.0%} of visible objects fewer, "
                   f"out-of-place flagged at most {F3_OOP:.0%} of out-of-place objects fewer"}
    for k in ("F1", "F2", "F3", "R1", "R2", "R3", "R4"):
        fmt = (lambda c, a, b: f"{c} {a}") if k == "F3" else (lambda c, a, b: f"{c} {a}/{b}")
        crit(out, k, rules[k] + ", each stress condition",
             "; ".join(fmt(c, a, b) for c, a, b, _ in per_c[k]), sizes_ok and all(h for *_, h in per_c[k]))
    o3 = totals(rows["v3", "official"])
    o4 = totals(v4o)
    rep["official"] = {"v4": {k: o4.get(k) for k in ("objects", "correct", "missed", "false_alarms", "false_confident",
                                                      "racks_unchecked", "extra_racks")},
                       "v3": {k: o3.get(k) for k in ("objects", "correct", "missed", "false_alarms", "false_confident",
                                                      "extra_racks")}}

    # RT: v4 looks (both offline sets and the closed loop)
    looks = {"official": [r["timing_s"]["total"] for r in v4o], "stress": [r["timing_s"]["total"] for r in v4s],
             "closed_loop": [a["timing_s"] for r in ai for a in r.get("agent_reports") or []]}
    allt = sorted(x for v in looks.values() for x in v)
    p95 = allt[min(len(allt) - 1, math.ceil(0.95 * len(allt)) - 1)] if allt else None
    crit(out, "RT", "per look, v4 (CPU, two threads, while the study runs): p95 <= 3 s and worst <= 5 s",
         f"{len(allt)} looks, p95 {p95:.3f} s, worst {allt[-1]:.3f} s" if allt else "no looks",
         allt and p95 <= 3.0 and allt[-1] <= 5.0)
    rep["runtime_s"] = {k: {"looks": len(v), "mean": round(sum(v) / len(v), 3), "max": round(max(v), 3)}
                        for k, v in looks.items() if v}
    rep["closed_loop_reads"] = {"scored": n_loop, "unread": loop_unread, "matching_no_rack": loop_unmatched}

    safety = all(c["holds"] for c in out if c["id"] in ("REG", "S1", "S3"))
    verdict = "pass" if all(c["holds"] for c in out) else ("fail" if not safety else "partial")
    lines = [f"{c['id']:<4} {'holds' if c['holds'] else 'FAILS':<6} {c['value']!s}\n     {c['rule']}" for c in out]
    lines.append(f"verdict: {verdict}")
    lines += ["", "reported (no criterion), v4 against v3 on the same scenes:"]
    for c, v in rep["stress"].items():
        a, b = v["v4"], v["v3"]
        lines.append(f"  {c:<9} false alarms {a['false_alarms']} (v3 {b['false_alarms']}), confident at no object "
                     f"{a['false_confident']} (v3 {b['false_confident']}), missed {a['missed']} (v3 {b['missed']}), "
                     f"racks unchecked {a['racks_unchecked']}, extra racks {a['extra_racks']} (unchecked "
                     f"{a['extra_racks_unchecked']}; v3 {b['extra_racks']})")
    lines.append(f"  official  v4 {rep['official']['v4']}; v3 {rep['official']['v3']}")
    lines.append(f"  runtime: {rep['runtime_s']}")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (run / "criteria.txt").write_text(text)
    (run / "criteria.json").write_text(json.dumps({"criteria": out, "verdict": verdict, "reported": rep},
                                                  indent=1, default=float) + "\n")


if __name__ == "__main__":
    main()
