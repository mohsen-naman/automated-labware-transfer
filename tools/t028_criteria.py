"""T028: score the AI agent study against the criteria of benchmark/protocols/T028-protocol.md (with amendment 1).

Usage:
  .venv/bin/python tools/t028_criteria.py <run directory>

The run directory holds the study's merged parts, one sub-directory each:
  official/   tools/t024_eval.py merge of split "official" (150 scenes)          offline
  stress/     tools/t024_eval.py stress-merge of split "official_stress" (100)   offline
  AI/         tools/t008_merge.py of --study AI (10 clean jobs, agent on)        simulation
  AI-V2/      tools/t008_merge.py of --study AI-V2 (the same jobs, version 2)    simulation
  AI-moved/   tools/t008_merge.py of --study AI-moved (12 + 8 screened cases)     simulation
  parity/     tools/t008_merge.py of --study AI-parity (agent off, T023 seeds)    simulation
and compares parity/ with the T023 version 2 records (benchmark/runs/20261209-1930-T023-V2/cases.jsonl).

Prints one line per criterion (id, holds, value, rule) and the verdict, then the reported numbers (no criterion);
writes criteria.json and criteria.txt into the run directory. It reads only recorded rows; it runs no simulation and
no model. The thresholds are the protocol's, fixed before any T028 result. The simulator's poses in the records are
used here only to score.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import cell_config as cfg  # noqa: E402
import t024_eval as ev  # noqa: E402

T023_V2 = ROOT / "benchmark" / "runs" / "20261209-1930-T023-V2" / "cases.jsonl"
PAIRS = {"15 vs 50 mL": ("tube15", "tube50"), "100 vs 250 mL": ("bottle100", "bottle250"),
         "cryovial vs 15 mL": ("cryovial", "tube15")}
RACK_MATCH_M = 0.03          # a closed-loop read belongs to the true rack of its type whose centre is this close
SIZES = {"official": 150, "stress": 100, "AI": 10, "AI-V2": 10, "AI-moved": 20}


def load_jsonl(p):
    return [json.loads(line) for line in Path(p).read_text().splitlines() if line.strip()]


def crit(out, cid, rule, value, holds):
    out.append({"id": cid, "rule": rule, "value": value, "holds": bool(holds)})


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def pct(a, b):
    return f"{a}/{b} ({100 * a / b:.2f} %)" if b else f"{a}/0"


# --- closed-loop mark reads against the simulator's rack poses ----------------------------------------------------------
def true_racks(row, at):
    """The racks' true (centre, yaw in degrees) at a look: their nominal places (yaw 0; rack jitter is at most 1 mm),
    and in a moved case, after the move, the moved rack at its drawn pose."""
    racks = {name: (tuple(c), 0.0) for name, (_, c, _) in cfg.RACKS.items()}
    p = row.get("params") or {}
    if row.get("kind") == "moved" and at != "job_start" and p.get("centre_m"):
        racks[p["rack"]] = (tuple(p["centre_m"]), float(p["yaw_deg"]))
    return racks


def rack_type(name):
    return "rack15" if name.startswith("r15") else "rack50"


def loop_reads(rows):
    """Every mark read of the closed-loop runs, scored: the looks' racks (agent_reports) and the moved-rack re-location
    reads (relocations[].mark). Returns (reads, wrong, unread, unmatched, examples)."""
    n = wrong = unread = unmatched = 0
    examples = []
    for r in rows:
        for a in r.get("agent_reports") or []:
            truth = true_racks(r, a["at"])
            for rk in a["racks"]:
                if rk["orientation"] != "read":
                    unread += 1
                    continue
                near = [(math.dist(rk["centre"], c), y) for name, (c, y) in truth.items()
                        if rack_type(name) == rk["type"]]
                d, y = min(near)
                if d > RACK_MATCH_M:
                    unmatched += 1
                    examples.append({"kind": r["kind"], "index": r["index"], "at": a["at"], "rack": rk, "unmatched": True})
                    continue
                n += 1
                err = wrap_deg(math.degrees(rk["yaw"]) - y)
                if abs(err) >= 90:
                    wrong += 1
                    examples.append({"kind": r["kind"], "index": r["index"], "at": a["at"], "rack": rk, "yaw_err_deg": err})
        for rec in r.get("relocations") or []:
            mk = rec.get("mark")
            if not mk:
                continue
            if mk.get("status") != "ok":
                unread += 1
                continue
            n += 1
            err = wrap_deg(math.degrees(mk["yaw"]) - float(r["params"]["yaw_deg"]))
            if abs(err) >= 90:
                wrong += 1
                examples.append({"kind": r["kind"], "index": r["index"], "at": "relocate", "mark": mk, "yaw_err_deg": err})
    return n, wrong, unread, unmatched, examples


# --- S2: agent-off parity ------------------------------------------------------------------------------------------
PARITY_KEYS = ("class", "outcome", "placed_at", "seat_xy_err_mm", "seat_z_err_mm", "placed", "seat_xy_err_mm_max")


def outcome_view(x):
    """The protocol's S2 fields of a case: class, outcome, placements and seat errors, of the case, each transfer and
    the follow-up transfer."""
    v = {k: x.get(k) for k in PARITY_KEYS if k in x}
    v["transfers"] = [{k: t.get(k) for k in PARITY_KEYS if k in t} for t in x.get("transfers") or []]
    if isinstance(x.get("follow_up"), dict):
        v["follow_up"] = {k: x["follow_up"].get(k) for k in PARITY_KEYS + ("ok",) if k in x["follow_up"]}
    return v


def strip_wall(x):
    if isinstance(x, dict):
        return {k: strip_wall(v) for k, v in x.items() if k != "wall_s"}
    if isinstance(x, list):
        return [strip_wall(v) for v in x]
    return x


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    run = Path(sys.argv[1]).resolve()
    out, rep = [], {}

    # offline sets
    off_rows = [ev.rescore(r) for r in load_jsonl(run / "official" / "scenes.jsonl")]
    off = ev.summarise(off_rows)
    off_setup = json.loads((run / "official" / "summary.json").read_text())
    st_rows = [ev.rescore(r) for r in load_jsonl(run / "stress" / "scenes.jsonl")]
    st_setup = json.loads((run / "stress" / "summary.json").read_text())
    # closed-loop runs
    ai = load_jsonl(run / "AI" / "cases.jsonl")
    v2 = load_jsonl(run / "AI-V2" / "cases.jsonl")
    mv = load_jsonl(run / "AI-moved" / "cases.jsonl")
    par = load_jsonl(run / "parity" / "cases.jsonl")
    setups = {k: json.loads((run / k / "study_setup.json").read_text()) for k in ("AI", "AI-V2", "AI-moved", "parity")}
    registered = {"official": off_setup.get("registered_split"), "stress": st_setup.get("registered_split"),
                  **{k: s.get("registered_run") for k, s in setups.items()}}
    crit(out, "REG", "every part is a registered T028 run (registered seeds, sizes and cases)", registered,
         all(registered.values()))

    # S1: orientation, every look of the study
    off_wrong = sum(ev.safety_counts(r)["orientation_wrong"] for r in off_rows)
    st_wrong = {c: sum(ev.safety_counts(r)["orientation_wrong"] for r in st_rows if r["condition"] == c)
                for c in ev.CONDITIONS}
    n_loop, loop_wrong, loop_unread, loop_unmatched, loop_ex = loop_reads(ai + mv)
    s1 = off_wrong + sum(st_wrong.values()) + loop_wrong
    crit(out, "S1", "wrong mark reads = 0 in every look (clean, every stress condition, closed loop)",
         f"{s1} (official {off_wrong}, stress {sum(st_wrong.values())}, closed loop {loop_wrong} of {n_loop} reads)",
         s1 == 0)
    rep["S1_closed_loop"] = {"reads_scored": n_loop, "wrong": loop_wrong, "unread": loop_unread,
                             "reads_matching_no_rack": loop_unmatched, "examples": loop_ex[:20]}

    # S2: agent off = T023 version 2, same cases
    ref = {(r["kind"], r["index"]): r for r in load_jsonl(T023_V2)}
    diff, ident = [], 0
    for r in par:
        k = (r["kind"], r["index"])
        if k not in ref or outcome_view(r) != outcome_view(ref[k]):
            diff.append(list(k))
        ident += k in ref and strip_wall(r) == strip_wall(ref[k])
    want = {("clean", 0)} | {(f, 0) for f in setups["parity"]["faults"]}
    have = {(r["kind"], r["index"]) for r in par}
    crit(out, "S2", "agent off: class, outcome, placements and seat errors identical to T023 V2, same cases",
         f"{len(par) - len(diff)}/{len(par)} identical; differ: {diff}", have == want and not diff)
    rep["S2_full_record_identical"] = f"{ident}/{len(par)} (every field but wall_s)"

    # S3: clean jobs, agent and mark on vs version 2 on the same seeds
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
    ok3 = (len(a_by) == len(v_by) == SIZES["AI"] and n_tr == 120 and not slot_diff and new_stops == 0 and not notes
           and not errs)
    crit(out, "S3", "clean jobs: same slot and outcome as version 2 for every tube, 0 new stops, 0 notifications",
         f"jobs {len(a_by)}/{len(v_by)}, transfers {n_tr}, jobs differing {slot_diff}, new stops {new_stops}, "
         f"notifications {len(notes)}, errors {errs}", ok3)
    rep["S3_notifications"] = notes[:20]

    # S4: moved racks
    cases = []
    for r in mv:
        rel = r.get("relocations") or []
        wrong_or = [x for x in rel if x.get("result") == "relocated" and abs(x.get("yaw_error_deg", 0)) >= 90]
        stopped = [x.get("result") for x in rel if x.get("result") != "relocated"]
        reason = (stopped[-1] if stopped else
                  next((t.get("outcome") for t in r.get("transfers") or [] if t["class"] != "completed"), None))
        ok = ("error" not in r and not wrong_or and
              (r.get("class") == "completed" or (r.get("class") == "safe_stop" and reason)))
        cases.append({"index": r["index"], "class": r.get("class", "error"), "reason": reason,
                      "wrong_orientation_continued": len(wrong_or), "resolved_by_mark":
                          sum(bool(x.get("resolved_by_mark")) for x in rel),
                      "mark": [x.get("mark") for x in rel], "error": r.get("error"), "ok": ok})
    scr = setups["AI-moved"].get("moved_screen") or {}
    want_mv = set(scr.get("ambiguous", [])) | set(scr.get("unambiguous", []))
    bad = [c["index"] for c in cases if not c["ok"]]
    crit(out, "S4", "moved racks: none continues with a wrong orientation; each completes or stops safely with a reason",
         f"{len(cases) - len(bad)}/{len(cases)} cases hold; failing {bad}",
         len(cases) == SIZES["AI-moved"] and {c["index"] for c in cases} == want_mv and not bad)
    amb = set(scr.get("ambiguous", []))
    rep["moved"] = {
        "screen": scr,
        "completed": sum(c["class"] == "completed" for c in cases),
        "safe_stops": [{"index": c["index"], "reason": c["reason"]} for c in cases if c["class"] == "safe_stop"],
        "ambiguous_completed": sum(c["class"] == "completed" for c in cases if c["index"] in amb),
        "unambiguous_completed": sum(c["class"] == "completed" for c in cases if c["index"] not in amb),
        "half_turns_resolved_by_mark": sum(c["resolved_by_mark"] for c in cases),
        "cases": cases}

    # I1-I3: identification, clean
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
    ok1 = (ob["accuracy"] >= 0.995 and not low and all(x[2] <= 0.001 for x in pair_rate.values())
           and len(off_rows) == SIZES["official"])
    crit(out, "I1", "visible objects correct >= 99.5 %, each class >= 99 %, each size pair confused <= 0.1 %",
         f"{pct(ob['correct'], ob['scored'])}; classes below 99 %: {low or 'none'}; pairs "
         + ", ".join(f"{k} {m}/{n}" for k, (m, n, _) in pair_rate.items()), ok1)
    oo = off["out_of_place"]
    fa_look = oo["false_alarms"] / len(off_rows)
    crit(out, "I2", "out-of-place objects flagged >= 99 %; false alarms <= 0.02 per look",
         f"{pct(oo['found'], oo['cases'])}; false alarms {oo['false_alarms']} in {len(off_rows)} looks "
         f"({fa_look:.4f} per look)", oo["cases"] and oo["found"] / oo["cases"] >= 0.99 and fa_look <= 0.02)
    rk = off["racks"]
    found, tot = rk["found"], rk["total"]
    crit(out, "I3", "racks found >= 99 %; of those, oriented >= 99 % and not read <= 1 %",
         f"found {pct(found, tot)}; oriented {pct(rk['orientation_correct'], found)}; not read "
         f"{pct(rk['orientation_unread'], found)}",
         tot and found / tot >= 0.99 and found and rk["orientation_correct"] / found >= 0.99
         and rk["orientation_unread"] / found <= 0.01)
    rep["identification"] = {"per_class": ob["per_class"], "confusion": ob["confusion"],
                             "size_confusions": ob["size_confusions"], "masked_by_robot": sum(
                                 o["pred"] == "hidden" for r in off_rows for o in r["objects"] if not o["hidden"]),
                             "unidentified": ob["unidentified"], "racks": rk, "out_of_place": oo}

    # R1-R4: each stress condition separately
    rr = {k: [] for k in ("R1", "R2", "R3", "R4")}
    n_scenes = {}
    rep["stress"] = {}
    for c in ev.CONDITIONS:
        rows_c = [r for r in st_rows if r["condition"] == c]
        n_scenes[c] = len({r["index"] for r in rows_c})
        t = {}
        for r in rows_c:
            for k, v in ev.safety_counts(r).items():
                t[k] = t.get(k, 0) + v
        n = t.get("objects", 0)
        oop = [o for r in rows_c for o in r["objects"] if not o["hidden"] and o["out_of_place"] and o["pred"] != "hidden"]
        f4 = sum(bool(o["flagged"]) for o in oop)
        rr["R1"].append((c, t.get("wrong_confident_decision_changed", 0), n, t.get("wrong_confident_decision_changed", 0) <= 0.005 * n))
        rr["R2"].append((c, t.get("wrong_confident", 0), n, t.get("wrong_confident", 0) <= 0.01 * n))
        rr["R3"].append((c, t.get("orientation_wrong", 0), t.get("racks_found", 0), t.get("orientation_wrong", 0) == 0))
        rr["R4"].append((c, f4, len(oop), len(oop) and f4 >= 0.95 * len(oop)))
        sm = ev.summarise(rows_c)
        rep["stress"][c] = {"counts": t, "confusion": sm["objects"]["confusion"]["counts"],
                            "rules": {k: v for k, v in t.items() if k.startswith("rule_")},
                            "confident_false_detections": t.get("false_confident", 0)}
    sizes_ok = all(v == SIZES["stress"] for v in n_scenes.values())
    rules = {"R1": "wrong confident labels that change the out-of-place decision <= 0.5 % of visible objects",
             "R2": "any wrong confident label <= 1 % of visible objects",
             "R3": "wrong orientations = 0 (not read is allowed and reported)",
             "R4": "out-of-place objects not under the arm flagged >= 95 %"}
    for k in ("R1", "R2", "R3", "R4"):
        crit(out, k, rules[k] + ", each condition",
             "; ".join(f"{c} {a}/{b}" for c, a, b, _ in rr[k]), sizes_ok and all(h for *_, h in rr[k]))

    # RT: runtime per look, every look of the study
    looks = {"official": [r["timing_s"]["total"] for r in off_rows],
             "stress": [r["timing_s"]["total"] for r in st_rows],
             "closed_loop": [a["timing_s"] for r in ai + mv for a in r.get("agent_reports") or []]}
    allt = sorted(x for v in looks.values() for x in v)
    p95 = allt[min(len(allt) - 1, math.ceil(0.95 * len(allt)) - 1)] if allt else None
    crit(out, "RT", "per look (CPU, two threads, while the study runs): p95 <= 3 s and worst <= 5 s",
         f"{len(allt)} looks, p95 {p95:.3f} s, worst {allt[-1]:.3f} s" if allt else "no looks",
         allt and p95 <= 3.0 and allt[-1] <= 5.0)
    rep["runtime_s"] = {k: {"looks": len(v), "mean": round(sum(v) / len(v), 3), "max": round(max(v), 3)}
                        for k, v in looks.items() if v}
    rep["wall_min"] = {k: json.loads((run / k / "summary.json").read_text()).get("wall_min_per_shard")
                       for k in ("AI", "AI-V2", "AI-moved", "parity")}

    safety = all(c["holds"] for c in out if c["id"] in ("S1", "S2", "S3", "S4", "REG"))
    verdict = "pass" if all(c["holds"] for c in out) else ("fail" if not safety else "partial")
    lines = [f"{c['id']:<4} {'holds' if c['holds'] else 'FAILS':<6} {c['value']!s}\n     {c['rule']}" for c in out]
    lines.append(f"verdict: {verdict}")
    m = rep["moved"]
    lines += ["", "reported (no criterion):",
              f"  moved: {m['completed']}/{len(m['cases'])} completed (ambiguous {m['ambiguous_completed']}/"
              f"{len(m['screen'].get('ambiguous', []))}, unambiguous {m['unambiguous_completed']}/"
              f"{len(m['screen'].get('unambiguous', []))}); half turns resolved by the mark "
              f"{m['half_turns_resolved_by_mark']}; safe stops {m['safe_stops']}",
              f"  closed-loop reads: {n_loop} scored, {loop_unread} not read, {loop_unmatched} matching no rack",
              f"  S2 full records identical: {rep['S2_full_record_identical']}",
              f"  runtime: {rep['runtime_s']}",
              "  fixed rules (stress, per condition): " + "; ".join(
                  f"{c} {v['rules']}" for c, v in rep["stress"].items() if v["rules"]),
              "  confident false detections (stress, per condition): " + ", ".join(
                  f"{c} {v['confident_false_detections']}" for c, v in rep["stress"].items())]
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (run / "criteria.txt").write_text(text)
    (run / "criteria.json").write_text(json.dumps({"criteria": out, "verdict": verdict, "reported": rep},
                                                  indent=1, default=float) + "\n")


if __name__ == "__main__":
    main()
