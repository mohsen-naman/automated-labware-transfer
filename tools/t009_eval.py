"""T009 evaluation: the holding network against the truth labels and against the finger-gap hold check.

Usage:
  .venv/bin/python tools/t009_eval.py <checkpoint.pt> <dataset dir> [<dataset dir> ...] [--split val|train|all]
      [--out eval.json] [--threads 3]
(--split all: every episode of the given dataset directories, e.g. a separate test set.)

Frame metrics (threshold 0.5 on the holding probability; "positive" = the network says holding):
  accuracy
  false_holding_rate      says holding when no tube is held (dangerous): false holding / truth not-held frames
  false_not_holding_rate  says not holding while a tube is held (false alarm): / truth held frames
  segments_with_false_alarm  carry segments of clean episodes with at least one false "not holding" frame
                             (each would be a false stop if the supervisor acted on single frames)
Loss events: a held -> not-held change of the truth label that stays not-held for at least MIN_LOSS_S (or to the
end of the segment). Detection latency after the first not-held frame, for:
  net           first frame with p < 0.5
  net_2         first of two consecutive frames with p < 0.5
  gap_now       first frame with the finger gap below (tube body diameter - 2.5 mm): the empty-hand rule of
                supervisor/recovery.py, applied on every frame
  hold_check    the current supervisor, replayed on the recorded gap: the hold check trips when the gap leaves
                the cap band (gates.py); the fingers settle for SETTLE_S; then the gap decides "empty" or "held
                by body" (recovery.py); after "held by body" the T013 carry-low watches the body band, and a trip
                there means "lost". Latency: from the loss to the first "empty" or "lost" decision (negative if
                that came first). "held_by_body_after_loss": it said "held by body" after the tube had gone.
The gap-based numbers are computed from the recorded gap at the dataset's frame rate (20 ms at 50 Hz), so
they are 0-20 ms coarser than the real 10 ms hold check.
Breakdowns: by episode mode and kind, by phase, by tube size and by fill (the tube's liquid mass, drawn per job;
and the liquid drawn in the image, fixed per slot when the cell is built: the two differ, t008_study.Conditions).
False holding is listed per episode (frames, phases, times).

Slipping (auxiliary head; slip_labels() below): a frame is "slipping" when the tube touching the fingers moves
along its own axis, relative to the pinch, by more than SLIP_MM over SLIP_WINDOW_S (centred on the frame:
the previous and the next frame at 50 Hz), i.e. faster than 75 mm/s. Frames where no tube touches a finger
have no slip label and are left out of the slip loss and metrics. Slip events: the first frame of a run of at
least two slipping frames (runs closer than 0.2 s are one event). For each slip event, detection by the slip head
(p_slip >= 0.5, from 0.1 s before the onset) and by the hold check's first trip, relative to the onset; for each
loss event, the slip head's first alarm (from 0.5 s before the loss) relative to the first not-held frame and to
the gap rule (gap_now). An alarm that was already on before the window (0.6-0.1 s before a slip onset, 1.0-0.5 s
before a loss) does not count as a detection; those events are counted as slip_head_alarm_before.
Truth is used here only to score.
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent1  # noqa: E402
import cell_config as cfg  # noqa: E402

MIN_LOSS_S = 0.1
SETTLE_S = 0.2                 # t007_recovery_check.transfer: ex.seconds(0.2) after a hold trip
GAP_LOW_MM, GAP_HIGH_MM = -2.5, 2.0     # supervisor/gates.py
EMPTY_GAP_BELOW_MM = 2.5               # supervisor/recovery.py
PHASES = ("lift", "place_transit", "place_approach", "lower", "settle", "carry_low_wait", "other", "transit")  # as t009_dataset
SLIP_MM = 3.0
SLIP_WINDOW_S = 0.04
SLIP_RUN_FRAMES = 2
SLIP_MERGE_S = 0.2


def tube_of(name):
    rack = name[len("tube_"):].rsplit("_", 2)[0]
    return cfg.RACKS[rack][0].tube


def load_episode(path):
    z = np.load(path)
    return {k: z[k] for k in z.files}


def episode_names(dirs):
    out = []
    for d in dirs:
        out += [(Path(d), p.stem) for p in sorted((Path(d) / "episodes").glob("*.npz"))]
    return out


def split_episodes(names, val_frac, seed):
    """Split by episode (never by frame), stratified by mode and kind, deterministic."""
    rng = np.random.default_rng(seed)
    groups = {}
    for d, n in names:
        mode, rest = n.split("_", 1)
        kind = rest.rsplit("_", 1)[0]
        groups.setdefault((mode, kind), []).append((d, n))
    train, val = [], []
    for key in sorted(groups):
        g = sorted(groups[key], key=lambda x: (str(x[0]), x[1]))
        order = rng.permutation(len(g))
        k = int(round(len(g) * val_frac))
        if len(g) >= 2:
            k = max(1, min(len(g) - 1, k))
        else:
            k = 0
        val += [g[i] for i in order[:k]]
        train += [g[i] for i in order[k:]]
    return train, val


def predict(net, ep, batch=512):
    """(p_hold, p_slip) per frame. A feedback-only network gets no image (it would ignore it)."""
    import torch
    feedback_only = getattr(net, "inputs", "both") == "feedback"
    n = len(ep["label"])
    ph, ps = [], []
    with torch.no_grad():
        for i in range(0, n, batch):
            f = torch.from_numpy(ep["feat"][i:i + batch])
            img = torch.zeros(len(f), 1) if feedback_only else \
                torch.from_numpy(agent1.dequantise(ep["rgb"][i:i + batch], ep["depth"][i:i + batch]))
            h, sl = net(img, f)
            ph.append(torch.sigmoid(h).numpy())
            ps.append(torch.sigmoid(sl).numpy())
    cat = (lambda a: np.concatenate(a) if a else np.zeros(0))
    return cat(ph), cat(ps)


def slip_labels(ep):
    """(slipping 0/1, defined mask) per frame from the axial truth (see the module docstring)."""
    ax, t, seg = ep["axial"], ep["t"], ep["seg"]
    lab = np.zeros(len(t), np.uint8)
    mask = np.isfinite(ax)
    for s in np.unique(seg):
        idx = np.where(seg == s)[0]
        a, tt = ax[idx], t[idx]
        for i in range(len(idx)):
            if not np.isfinite(a[i]):
                continue
            lo = i - 1 if i > 0 and np.isfinite(a[i - 1]) else i
            hi = i + 1 if i < len(idx) - 1 and np.isfinite(a[i + 1]) else i
            if hi == lo:
                continue
            v = (a[hi] - a[lo]) / (tt[hi] - tt[lo])
            lab[idx[i]] = abs(v) * SLIP_WINDOW_S > SLIP_MM / 1000
    return lab, mask


def frame_metrics(y, p):
    pred = p >= 0.5
    pos, neg = y == 1, y == 0
    fh = int((pred & neg).sum())
    fn = int((~pred & pos).sum())
    return {"frames": int(len(y)), "held": int(pos.sum()), "not_held": int(neg.sum()),
            "accuracy": round(float((pred == pos).mean()), 4) if len(y) else None,
            "false_holding": fh, "false_holding_rate": round(fh / max(1, int(neg.sum())), 4),
            "false_not_holding": fn, "false_not_holding_rate": round(fn / max(1, int(pos.sum())), 4)}


def slip_metrics(y, m, p):
    y, p = y[m], p[m]
    pred = p >= 0.5
    pos, neg = y == 1, y == 0
    return {"frames_with_label": int(len(y)), "slipping": int(pos.sum()),
            "detected": int((pred & pos).sum()), "recall": round(float((pred & pos).sum()) / max(1, int(pos.sum())), 4),
            "false_slip": int((pred & neg).sum()), "false_slip_rate": round(float((pred & neg).sum()) / max(1, int(neg.sum())), 4)}


def loss_events(ep):
    """(segment, index of the first not-held frame) for every persistent held -> not-held change."""
    out = []
    y, t, seg = ep["label"], ep["t"], ep["seg"]
    for s in np.unique(seg):
        idx = np.where(seg == s)[0]
        ys = y[idx]
        for k in range(1, len(idx)):
            if ys[k - 1] == 1 and ys[k] == 0:
                rest = np.where(ys[k:] == 1)[0]
                end = idx[k + rest[0] - 1] if len(rest) else idx[-1]
                if len(rest) == 0 or t[end] - t[idx[k]] >= MIN_LOSS_S:
                    out.append((int(s), int(idx[k])))
    return out


def first(cond, idx, start):
    """First index in idx at or after `start` where cond holds."""
    for i in idx:
        if i >= start and cond[i]:
            return int(i)
    return None


def hold_check_decisions(ep, idx, tube):
    """The current supervisor replayed on one segment's recorded gap: [(decision time, decision, trip index)].
    First the cap band (gates.py); after a trip, SETTLE_S, then "empty" or "held_by_body" from the settled gap
    (recovery.py). After "held_by_body" the T013 carry-low watches the body band, and a trip there is "lost"."""
    gap, t = ep["gap"], ep["t"]
    band, start, out = tube.cap_od * 1000, idx[0], []
    while True:
        trip = first((gap < band + GAP_LOW_MM) | (gap > band + GAP_HIGH_MM), idx, start)
        if trip is None:
            return out
        if band != tube.cap_od * 1000:
            out.append((float(t[trip]), "lost", trip))
            return out
        after = [i for i in idx if t[i] >= t[trip] + SETTLE_S - 1e-9]
        if not after:
            out.append((float(t[trip] + SETTLE_S), "segment ended", trip))
            return out
        dec = "empty" if gap[after[0]] < tube.od * 1000 - EMPTY_GAP_BELOW_MM else "held_by_body"
        out.append((float(t[after[0]]), dec, trip))
        if dec == "empty":
            return out
        band, start = tube.od * 1000, after[0]


def latency_table(ep, p, ps, name):
    rows = []
    t, seg, gap = ep["t"], ep["seg"], ep["gap"]
    low = p < 0.5
    low2 = low & np.concatenate([low[1:], [False]])
    slip_on = ps >= 0.5
    for s, k in loss_events(ep):
        idx = np.where(seg == s)[0]
        target = str(ep["target"][k]) or str(ep["target"][idx[0]])
        tube = tube_of(target)
        empty_now = gap < tube.od * 1000 - EMPTY_GAP_BELOW_MM
        r = {"episode": name, "segment": s, "t_loss": round(float(t[k]), 3), "tube": tube.name,
             "phase": PHASES[int(ep["phase"][k])]}
        for key, cond in (("net", low), ("net_2", low2), ("gap_now", empty_now)):
            i = first(cond, idx, k)
            r[key + "_s"] = None if i is None else round(float(t[i] - t[k]), 3)
            if key == "net":       # did the network already say "not holding" before the truth changed?
                j = first(cond, idx, idx[0])
                r["net_before_loss"] = bool(j is not None and j < k)
        win = [i for i in idx if t[i] >= t[k] - 0.5]
        j = first(slip_on, win, win[0]) if win else None
        pre = [i for i in idx if t[k] - 1.0 <= t[i] < t[k] - 0.5]
        r["slip_head_alarm_before"] = bool(any(slip_on[i] for i in pre))   # already on before the window
        if r["slip_head_alarm_before"]:
            j = None
        r["slip_head_s"] = None if j is None else round(float(t[j] - t[k]), 3)
        r["slip_head_minus_gap_now_s"] = None if j is None or r["gap_now_s"] is None else \
            round(r["slip_head_s"] - r["gap_now_s"], 3)
        decs = hold_check_decisions(ep, idx, tube)
        lost = [x for x in decs if x[1] in ("empty", "lost")]
        r["hold_check"] = [[round(x[0] - float(t[k]), 3), x[1]] for x in decs] or "no trip"
        r["hold_check_s"] = round(lost[0][0] - float(t[k]), 3) if lost else None
        r["hold_trip_s"] = round(float(t[decs[0][2]] - t[k]), 3) if decs else None
        r["hold_check_held_by_body_after_loss"] = any(x[1] == "held_by_body" and x[0] >= t[k] for x in decs)
        rows.append(r)
    return rows


def slip_events(ep, ys):
    """(segment, onset index) of every slip event (see the module docstring)."""
    out = []
    t, seg = ep["t"], ep["seg"]
    for s in np.unique(seg):
        idx = np.where(seg == s)[0]
        run, last_end = [], -1e9
        for i in list(idx) + [None]:
            if i is not None and ys[i] == 1:
                run.append(i)
                continue
            if len(run) >= SLIP_RUN_FRAMES and t[run[0]] - last_end > SLIP_MERGE_S:
                out.append((int(s), int(run[0])))
            if run:
                last_end = t[run[-1]]
            run = []
    return out


def slip_table(ep, ys, ps, name):
    rows = []
    t, seg, y = ep["t"], ep["seg"], ep["label"]
    for s, k in slip_events(ep, ys):
        idx = np.where(seg == s)[0]
        target = str(ep["target"][k]) or str(ep["target"][idx[0]])
        tube = tube_of(target)
        win = [i for i in idx if t[k] - 0.1 <= t[i] <= t[k] + 1.0]
        j = first(ps >= 0.5, win, win[0]) if win else None
        pre = [i for i in idx if t[k] - 0.6 <= t[i] < t[k] - 0.1]
        alarm_before = bool(any(ps[i] >= 0.5 for i in pre))   # already on before the window: not a detection
        if alarm_before:
            j = None
        decs = [x for x in hold_check_decisions(ep, idx, tube) if t[x[2]] >= t[k] - 0.1]
        later = [i for i in idx if i >= k and y[i] == 0]
        rows.append({"episode": name, "segment": s, "t_onset": round(float(t[k]), 3), "tube": tube.name,
                     "phase": PHASES[int(ep["phase"][k])],
                     "lost_within_1s": bool(later and t[later[0]] - t[k] <= 1.0), "slip_head_alarm_before": alarm_before,
                     "slip_head_s": None if j is None else round(float(t[j] - t[k]), 3),
                     "hold_trip_s": round(float(t[decs[0][2]] - t[k]), 3) if decs else None})
    return rows


def _stats(v):
    return {"detected": len(v), "median": round(float(np.median(v)), 3) if v else None,
            "p90": round(float(np.percentile(v, 90)), 3) if v else None,
            "max": round(float(max(v)), 3) if v else None}


def summarise_latency(rows):
    out = {"events": len(rows)}
    for key in ("net_s", "net_2_s", "gap_now_s", "hold_check_s", "hold_trip_s", "slip_head_s",
                "slip_head_minus_gap_now_s"):
        out[key] = _stats([r[key] for r in rows if r.get(key) is not None])
    out["hold_check_decided_held_by_body_after_loss"] = sum(r["hold_check_held_by_body_after_loss"] for r in rows)
    out["hold_check_no_trip"] = sum(r.get("hold_check") == "no trip" for r in rows)
    out["net_said_not_holding_before_loss"] = sum(r.get("net_before_loss", False) for r in rows)
    out["slip_head_alarm_before"] = sum(r.get("slip_head_alarm_before", False) for r in rows)
    return out


def summarise_slips(rows):
    out = {"events": len(rows), "lost_within_1s": sum(r["lost_within_1s"] for r in rows),
           "slip_head_alarm_before": sum(r["slip_head_alarm_before"] for r in rows)}
    for key in ("slip_head_s", "hold_trip_s"):
        out[key] = _stats([r[key] for r in rows if r.get(key) is not None])
    both = [r["slip_head_s"] - r["hold_trip_s"] for r in rows
            if r.get("slip_head_s") is not None and r.get("hold_trip_s") is not None]
    out["slip_head_minus_hold_trip_s"] = _stats(both)
    return out


def load_meta(dirs):
    """Episode metadata (index_*.jsonl) and the drawn liquid per slot (setup_*.json) of each dataset directory."""
    meta, visual = {}, {}
    for d in dirs:
        d = Path(d)
        for f in d.glob("index_*.jsonl"):
            for line in f.read_text().splitlines():
                m = json.loads(line)
                meta[(str(d), m["episode"])] = m
        for f in d.glob("setup_*.json"):
            visual.update(json.loads(f.read_text()).get("visual_fill", {}))
    return meta, visual


class _Groups:
    def __init__(self):
        self.g = {}

    def add(self, key, *arrays):
        lst = self.g.setdefault(key, [[] for _ in arrays])
        for k, a in enumerate(arrays):
            lst[k].append(a)

    def out(self, fn):
        return {str(k): fn(*[np.concatenate(a) for a in v]) for k, v in sorted(self.g.items(), key=lambda x: str(x[0]))}


def evaluate(net, episodes, meta=None, visual=None):
    """episodes: list of (dataset dir, episode name). Returns the metrics dictionary."""
    if meta is None:
        meta, visual = load_meta(sorted({d for d, _ in episodes}))
    allg, kinds, phases, sizes, mfill, vfill = (_Groups() for _ in range(6))
    lat, slips, false_holding = [], [], []
    seg_alarm = seg_total = seg_slip_alarm = 0
    for d, n in episodes:
        ep = load_episode(d / "episodes" / f"{n}.npz")
        p, ps = predict(net, ep)
        y = ep["label"]
        ys, ms = slip_labels(ep)
        mode, rest = n.split("_", 1)
        m = meta.get((str(d), n), {})
        targets = [str(x) for x in ep["target"]]
        size = np.array([tube_of(x).name if x else "?" for x in targets])
        mf = np.array([str(m.get("mass_fill", {}).get(x, "?")) for x in targets])
        vf = np.array([str(visual.get(x, "?")) for x in targets])
        allg.add("all", y, p, ys, ms, ps)
        kinds.add(f"{mode}_{rest.rsplit('_', 1)[0]}", y, p, ys, ms, ps)
        for ph in np.unique(ep["phase"]):
            sel = ep["phase"] == ph
            phases.add(PHASES[int(ph)], y[sel], p[sel], ys[sel], ms[sel], ps[sel])
        for grp, keys in ((sizes, size), (mfill, mf), (vfill, vf)):
            for k in np.unique(keys):
                sel = keys == k
                grp.add(k, y[sel], p[sel], ys[sel], ms[sel], ps[sel])
        fh = (p >= 0.5) & (y == 0)
        if fh.any():
            ph_names = [PHASES[int(x)] for x in ep["phase"][fh]]
            false_holding.append({"episode": n, "dataset": str(d), "frames": int(fh.sum()),
                                  "phases": {q: ph_names.count(q) for q in sorted(set(ph_names))},
                                  "t_first": round(float(ep["t"][fh][0]), 3), "t_last": round(float(ep["t"][fh][-1]), 3),
                                  "tubes": sorted(set(size[fh].tolist()))})
        if rest.startswith("clean"):
            for sg in np.unique(ep["seg"]):
                sel = ep["seg"] == sg
                seg_total += 1
                seg_alarm += bool(((p[sel] < 0.5) & (y[sel] == 1)).any())
                seg_slip_alarm += bool(((ps[sel] >= 0.5) & (ys[sel] == 0)).any())
        lat += latency_table(ep, p, ps, n)
        slips += slip_table(ep, ys, ps, n)

    def fm(y, p, ys, ms, ps):
        return {**frame_metrics(y, p), "slip": slip_metrics(ys, ms.astype(bool), ps)}
    by_size = {}
    for size in ("15ml", "50ml"):
        by_size[size] = {"loss": summarise_latency([r for r in lat if r["tube"] == size]),
                         "slip": summarise_slips([r for r in slips if r["tube"] == size])}
    return {"episodes": len(episodes), "overall": allg.out(fm).get("all", frame_metrics(np.zeros(0), np.zeros(0))),
            "by_episode_kind": kinds.out(fm), "by_phase": phases.out(fm), "by_tube": sizes.out(fm),
            "by_fill_mass": mfill.out(fm), "by_fill_visual": vfill.out(fm),
            "false_holding_episodes": false_holding,
            "clean_segments": seg_total, "clean_segments_with_false_alarm": seg_alarm,
            "clean_segments_with_false_slip_alarm": seg_slip_alarm,
            "latency": summarise_latency(lat), "slip_events_summary": summarise_slips(slips),
            "latency_by_tube": by_size, "loss_events": lat, "slip_events": slips}


def load_net(path):
    import torch
    ck = torch.load(path, map_location="cpu", weights_only=False)
    net = agent1.build_net(ck["config"].get("width", 16), ck["config"].get("inputs", "both"))
    net.load_state_dict(ck["state_dict"])
    net.eval()
    return net, ck


def report_line(res, label):
    o, lt, sl = res["overall"], res["latency"], res["slip_events_summary"]
    return (f"{label}: {res['episodes']} episodes, {o['frames']} frames; accuracy {o['accuracy']}, false holding "
            f"{o['false_holding']}/{o['not_held']} ({o['false_holding_rate']}) in "
            f"{len(res['false_holding_episodes'])} episodes, false not-holding {o['false_not_holding']}/{o['held']} "
            f"({o['false_not_holding_rate']}); clean segments with a false alarm "
            f"{res['clean_segments_with_false_alarm']}/{res['clean_segments']}; loss events {lt['events']}: net median "
            f"{lt['net_s']['median']} s, gap_now median {lt['gap_now_s']['median']} s, hold check median "
            f"{lt['hold_check_s']['median']} s; slip events {sl['events']}: slip head median {sl['slip_head_s']['median']} s "
            f"(detected {sl['slip_head_s']['detected']}), hold trip median {sl['hold_trip_s']['median']} s")


def main():
    a = sys.argv[1:]

    def opt(name, default, cast=str):
        if name in a:
            k = a.index(name)
            v = cast(a[k + 1])
            del a[k:k + 2]
            return v
        return default
    split = opt("--split", "val")
    out = opt("--out", None)
    threads = opt("--threads", 3, int)
    if len(a) < 2:
        sys.exit(__doc__)
    import torch
    torch.set_num_threads(threads)
    net, ck = load_net(a[0])
    dirs = [Path(x).resolve() for x in a[1:]]
    names = episode_names(dirs)
    if split == "all":
        eps = names
    else:
        chosen = set(map(tuple, ck["config"][f"{split}_episodes"]))
        eps = [(d, n) for d, n in names if (str(d), n) in chosen]
    res = evaluate(net, eps)
    res.update({"split": split, "checkpoint": str(Path(a[0]).resolve()), "inputs": ck["config"].get("inputs", "both"),
                "checkpoint_epoch": ck.get("epoch")})
    if out:
        Path(out).write_text(json.dumps(res, indent=1, default=float))
    print(report_line(res, f"{res['inputs']} / {split}"))


if __name__ == "__main__":
    main()
