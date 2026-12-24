"""T035 step 7a development measurement: does a tube's move depend on its context (which tubes are present or already
moved, which tube came before, which load)? Real jobs through the job runner, traced (operator_ui/demo/demo_trace.py),
on one cell (the same conditions seed per size), then compared slot by slot.

  .venv/bin/python tools/t035_demo_measure.py run <out.json.gz> --size 15 --slots all|A1,B3,..|random:N:K
                                                  [--loads 1|2] [--seed-base N] [--pause 5,9] [--stop 7] [--hz 100]
  .venv/bin/python tools/t035_demo_measure.py compare <out.json> <trace.json.gz> ...

compare: for every slot moved in two or more traces of the same size, per pair of moves of that slot:
  prev          the tube before it in each job (its slot and load; "-" for the first tube of a load)
  start_q_deg   the largest difference of the arm's angles at the tube's start (the end of the tube before)
  dur_ms        the tube's duration (simulated time) and its working time
  phase_ms      the largest difference in the start of a controller phase, from the tube's start
  q_deg, tcp_mm the largest difference of the arm's path, aligned at the tube's start ("whole"), and from the grasp's
                descent on ("from_descend": pick, carry, place, aligned at the first "descend")
  actions       the tube system's actions for each (a relook, for example)
Development measurement only, not evidence.
"""
import gzip
import json
import sys
from itertools import combinations
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "operator_ui"), str(ROOT / "operator_ui" / "demo"), str(ROOT / "tools")]

import t035_common as tc  # noqa: E402

GRID = 0.01     # s, the comparison grid


def slot_names(size):
    import runner as rn
    import demo_trace as dt_
    dt_.configure(size)
    src = dt_.RACKS[size][0]
    return [rn.slot_name(s, src) for s in rn.rack_slots(src)]


def cmd_run(args):
    out = Path(args.pop(0))
    import demo_trace as dt_
    size = dt_.parse_type(tc.take_option(args, "--size", str, "15"))       # step 9: or an item type
    slots = tc.take_option(args, "--slots", str, "all")
    loads = tc.take_option(args, "--loads", int, 1)
    base = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    pause = [int(x) for x in tc.take_option(args, "--pause", str, "").split(",") if x]
    stop = tc.take_option(args, "--stop", int, None)
    hz = tc.take_option(args, "--hz", int, 100)
    official = tc.take_flag(args, "--official")
    tc.check_seed_base(base, official)
    if out.exists():
        sys.exit(f"{out} exists")
    if slots.startswith("random:"):
        names = slot_names(size)
        _, n, k = slots.split(":")
        rng = np.random.default_rng([base, 900 + int(k)])
        pick = set(rng.choice(len(names), int(n), replace=False).tolist())
        slots = [names[i] for i in range(len(names)) if i in pick]
    elif slots != "all":
        slots = slots.split(",")
    import demo_trace as dt_
    import time
    w0 = time.perf_counter()
    res = dt_.run_job(size, slots, loads, [base, dt_.SEED_INDEX[size], 0], hz=hz, pause_before=pause, stop_before=stop)
    res["wall_s_indicative"] = round(time.perf_counter() - w0, 1)
    res["run"] = tc.run_record(base, official)
    out.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(out, "wt") as f:
        json.dump(res, f, default=str)
    s = res["report"]["summary"]
    print(f"{out.name}: {size if dt_.is_item(size) else str(size) + ' mL'} slots {slots if slots == 'all' else len(slots)} loads {loads}: end {res['report']['end']} "
          f"moved {s['moved']} of {s['planned']}, messages {len(res['report']['messages'])}, samples {len(res['samples'])}, "
          f"{res['wall_s_indicative']} s")


# ---- compare --------------------------------------------------------------------------------------------------

def segments(tr):
    """Per tube moved: (load, slot) -> segment."""
    marks, rows = tr["marks"], tr["samples"]
    t = np.array([r["t"] for r in rows])
    rep_tubes = {r["line"]: r for r in tr["report"]["tubes"]}
    starts = {m["line"]: m for m in marks if m["kind"] == "tube_start"}
    ends = {m["line"]: m for m in marks if m["kind"] == "tube_end"}
    out, prev = {}, {}
    for line, m0 in sorted(starts.items()):
        m1 = ends.get(line)
        if m1 is None:
            continue
        row = rep_tubes[line]
        load = row["load"]
        k = (t >= m0["t"] - 1e-9) & (t <= m1["t"] + 1e-9)
        idx = np.nonzero(k)[0]
        seg = {"line": line, "load": load, "slot": row["from"]["slot"], "t0": m0["t"], "t1": m1["t"],
               "w0": m0["w"], "w1": m1["w"], "q0": np.array(m0["q"]), "q1": np.array(m1["q"]),
               "ts": t[idx] - m0["t"], "q": np.array([rows[i]["q"] for i in idx]),
               "tcp": np.array([rows[i]["tcp"] for i in idx]), "phase": [rows[i]["phase"] for i in idx],
               "actions": [a["actions"] for a in row["attempts"]], "prev": prev.get(load, "-")}
        prev[load] = seg["slot"]
        out[(load, seg["slot"])] = seg
    return out


def phase_starts(seg):
    out = {}
    for ts, ph in zip(seg["ts"], seg["phase"]):
        out.setdefault(ph, ts)
    return out


def path_diff(a, b, ta0=0.0, tb0=0.0, half_turns=False):
    """Largest joint (deg) and TCP (mm) difference over the common span, a and b aligned at ta0 and tb0. half_turns:
    the last wrist joint's difference taken modulo a half turn (the gripper's two fingers swap places: the same grasp)."""
    span = min(a["ts"][-1] - ta0, b["ts"][-1] - tb0)
    if span <= 0:
        return None, None
    g = np.arange(0, span, GRID)
    qa = np.stack([np.interp(g + ta0, a["ts"], a["q"][:, j]) for j in range(6)], 1)
    qb = np.stack([np.interp(g + tb0, b["ts"], b["q"][:, j]) for j in range(6)], 1)
    pa = np.stack([np.interp(g + ta0, a["ts"], a["tcp"][:, j]) for j in range(3)], 1)
    pb = np.stack([np.interp(g + tb0, b["ts"], b["tcp"][:, j]) for j in range(3)], 1)
    dq = qa - qb
    if half_turns:
        dq[:, 5] -= np.pi * np.round(dq[:, 5] / np.pi)
    return (float(np.degrees(np.abs(dq).max())), float(np.linalg.norm(pa - pb, axis=1).max() * 1000))


def compare_pair(a, b):
    pa, pb = phase_starts(a), phase_starts(b)
    common = [p for p in pa if p in pb]
    dq, dp = path_diff(a, b)
    da, db = pa.get("descend"), pb.get("descend")
    dq2, dp2 = path_diff(a, b, da, db) if da is not None and db is not None else (None, None)
    dq3, _ = path_diff(a, b, da, db, half_turns=True) if da is not None and db is not None else (None, None)
    turns = int(np.round(np.degrees(a["q0"][5] - b["q0"][5]) / 180))
    return {"prev": [a["prev"], b["prev"]], "lines": [a["line"], b["line"]],
            "start_q_deg": round(float(np.degrees(np.abs(a["q0"] - b["q0"]).max())), 3),
            "end_q_deg": round(float(np.degrees(np.abs(a["q1"] - b["q1"]).max())), 3),
            "dur_ms": round((a["t1"] - a["t0"] - (b["t1"] - b["t0"])) * 1000, 1),
            "work_ms": round((a["w1"] - a["w0"] - (b["w1"] - b["w0"])) * 1000, 1),
            "phase_ms": round(max([abs(pa[p] - pb[p]) * 1000 for p in common] or [0.0]), 1),
            "phases_same": list(pa) == list(pb),
            "whole": {"q_deg": None if dq is None else round(dq, 3), "tcp_mm": None if dp is None else round(dp, 2)},
            "wrist_half_turns_at_start": turns,
            "from_descend": {"q_deg": None if dq2 is None else round(dq2, 3),
                             "q_deg_half_turns_removed": None if dq3 is None else round(dq3, 3),
                             "tcp_mm": None if dp2 is None else round(dp2, 2),
                             "descend_ms": None if da is None or db is None else round((da - db) * 1000, 1)},
            "actions": [a["actions"], b["actions"]]}


def cmd_compare(args):
    out = Path(args.pop(0))
    traces = {}
    for p in args:
        with gzip.open(p, "rt") as f:
            traces[Path(p).name] = json.load(f)
    by_size = {}
    for name, tr in traces.items():
        by_size.setdefault(tr["order"]["tube_size_ml"], {})[name] = segments(tr)
    result = {"traces": {n: {"slots": t["order"]["tubes"] if t["order"]["tubes"] == "all" else len(t["order"]["tubes"]),
                             "loads": t["order"]["loads"], "seed": t["seed"], "end": t["report"]["end"],
                             "messages": len(t["report"]["messages"])} for n, t in traces.items()},
              "pairs": [], "worst": {}}
    for size, segs in by_size.items():
        keys = sorted({k for s in segs.values() for k in s})
        for key in keys:
            have = [(n, s[key]) for n, s in segs.items() if key in s]
            # the same slot in another load too (load 2 against load 1)
            for (na, a), (nb, b) in combinations(have, 2):
                result["pairs"].append({"size": size, "load": key[0], "slot": key[1], "a": na, "b": nb,
                                        **compare_pair(a, b)})
        for name, s in segs.items():
            for (load, slot), seg in s.items():
                if load == 2 and (1, slot) in s:
                    result["pairs"].append({"size": size, "load": "2 vs 1", "slot": slot, "a": name, "b": name,
                                            **compare_pair(seg, s[(1, slot)])})

    def worst(sel, f):
        v = [f(p) for p in result["pairs"] if sel(p) and f(p) is not None]
        return round(max(v), 3) if v else None
    same_w = lambda p: p["wrist_half_turns_at_start"] == 0  # noqa: E731
    for label, sel in (("same prev, same wrist, load 1",
                        lambda p: p["load"] == 1 and p["prev"][0] == p["prev"][1] and same_w(p)),
                       ("same prev, wrist half-turned, load 1",
                        lambda p: p["load"] == 1 and p["prev"][0] == p["prev"][1] and not same_w(p)),
                       ("other prev, load 1", lambda p: p["load"] == 1 and p["prev"][0] != p["prev"][1]),
                       ("load 2 vs 1", lambda p: p["load"] == "2 vs 1")):
        result["worst"][label] = {
            "pairs": sum(1 for p in result["pairs"] if sel(p)),
            "start_q_deg": worst(sel, lambda p: p["start_q_deg"]), "end_q_deg": worst(sel, lambda p: p["end_q_deg"]),
            "dur_ms": worst(sel, lambda p: abs(p["dur_ms"])), "work_ms": worst(sel, lambda p: abs(p["work_ms"])),
            "phase_ms": worst(sel, lambda p: p["phase_ms"]),
            "whole_q_deg": worst(sel, lambda p: p["whole"]["q_deg"]), "whole_tcp_mm": worst(sel, lambda p: p["whole"]["tcp_mm"]),
            "descend_on_q_deg": worst(sel, lambda p: p["from_descend"]["q_deg"]),
            "descend_on_tcp_mm": worst(sel, lambda p: p["from_descend"]["tcp_mm"]),
            "descend_on_q_deg_half_turns_removed": worst(sel, lambda p: p["from_descend"]["q_deg_half_turns_removed"]),
            "descend_ms": worst(sel, lambda p: abs(p["from_descend"]["descend_ms"] or 0)),
            "phases_differ": sum(1 for p in result["pairs"] if sel(p) and not p["phases_same"]),
            "actions_differ": sum(1 for p in result["pairs"] if sel(p) and p["actions"][0] != p["actions"][1])}
    out.write_text(json.dumps(result, indent=1))
    for k, v in result["worst"].items():
        print(k, v)


def main():
    args = sys.argv[1:]
    if not args or args[0] not in ("run", "compare"):
        sys.exit(__doc__)
    {"run": cmd_run, "compare": cmd_compare}[args.pop(0)](args)


if __name__ == "__main__":
    main()
