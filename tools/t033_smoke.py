"""T033 step 1 smoke test (development check, not evidence): the table map on the ideal overhead stream during one
clean 50 mL job.

Usage: .venv/bin/python tools/t033_smoke.py <out dir> [--seed-base N] [--index K] [--transfers N] [--fps F] [--no-map]
Output (development scratch, never the repository): events.jsonl, snapshots.jsonl (one per simulated second),
summary.json. Default sizes: one clean job of 10 transfers from r50_src (the V2-50 study's job size) on the
development seed base 33 000 001 (T033's own; no registered split or seed base).

The cell: version 2 with every switch of the V2-50 study (t008_study.apply_study), the racks carrying the A1 mark
(cell_config.RACK_MARK, D61, as in the AI studies). The agent's own two looks (t007 AGENT_ID) stay off: the map is
the only identification here, and nothing that moves the robot reads it.

The stream: sim/camera_stream.CameraStream with overhead_spec() (ideal), polled after every physics step through
tools/t005_gates_check.Executor.on_step (T032). --no-map runs the same job without the stream and the map, for the
parity check: the job's record (job.json) must be the same with and without them.
Simulator truth (the tubes' positions at the end) is read here only to score the map's final slot states.
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import vision  # noqa: E402
import agent_id  # noqa: E402
import camera_stream as cs  # noqa: E402
import table_map as tm  # noqa: E402
import t008_study as t8  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip  # noqa: E402

SEED_BASE = 33_000_001          # T033 development; not a registered seed base (t008_study.STUDIES)
SNAPSHOT_EVERY_S = 1.0


def attach(job, fn):
    """Call fn(data) after every physics step of the job: Executor.on_step (T032, on main since 24b9e45). The
    fallback, for a checkout without it, wraps the job's step function (as t007 Job does for its fault clock)."""
    hooks = getattr(job.ex, "on_step", None)
    if isinstance(hooks, list):
        hooks.append(fn)
        return
    step = job.ex.step

    def stepped(n=1):
        for _ in range(n):
            step(1)
            fn(job.d)
    job.ex.step = stepped


class Monitor:
    """The camera stream and the table map, attached to one job."""

    def __init__(self, cell, job, spec, out):
        self.stream = cs.CameraStream(cell.model, [spec])
        self.map = tm.TableMap([spec], net=agent_id.shared_net(), now=job.d.time)
        self.events, self.snaps = [], []
        self.next_snap = 0.0
        self.fh = open(out / "events.jsonl", "w")
        self.sh = open(out / "snapshots.jsonl", "w")
        self.render_s = []
        self.trace, self.next_trace = [], 0.0
        self.hidden_count = {}

    def __call__(self, d):
        t0 = time.perf_counter()
        frames = self.stream.poll(d)
        if frames:
            self.render_s.append(time.perf_counter() - t0)
        for f in frames:
            evs = self.map.update(f)
            for a, k in enumerate(self.map.akeys):     # development: how often each area is hidden
                c = self.hidden_count.setdefault(k, [0, 0])
                c[0] += int(self.map.ahidden[a])
                c[1] += 1
            for e in evs:
                self.events.append(e)
                self.fh.write(json.dumps(e, default=float) + "\n")
                print(f"  t={e['t']:7.3f} {e['kind']:15s} {json.dumps(e['where'])} "
                      f"{json.dumps({k: v for k, v in e['detail'].items() if k not in ('t_capture', 'seq')})}",
                      flush=True)
            if f.t_capture >= self.next_trace:      # development trace: the hand and the hidden areas
                self.next_trace += 0.5
                self.trace.append({"t": round(f.t_capture, 3),
                                   "pinch": np.round(self.map.robot.d.site_xpos[self.map._pinch], 3).tolist(),
                                   "hidden_areas": int(self.map.ahidden.sum()) if len(self.map.akeys) else None,
                                   "frame_s": self.map.last_timing.get("total")})
            if f.t_capture >= self.next_snap:
                self.next_snap += SNAPSHOT_EVERY_S
                s = self.map.snapshot()
                self.snaps.append(s)
                self.sh.write(json.dumps(s, default=float) + "\n")

    def close(self):
        self.fh.close()
        self.sh.close()
        self.stream.close()


def truth_slots(cell, d, snap):
    """Scoring only: each map slot of the two 50 mL racks against the simulator (a tube within 8 mm of the slot's
    centre, standing in it)."""
    out = {"agree": 0, "disagree": [], "unknown": 0}
    for s in snap["slots"]:
        r = snap["racks"][s["rack"]]
        if r["type"] != "rack50":
            continue
        rt = cfg.RACK_50
        c = agent_id.slot_centres(rt, r["centre"], r["yaw_full"] if r["yaw_full"] is not None else r["yaw"])[tuple(s["slot"])]
        occ = any(math.hypot(*(cell.tube_pos(d, n)[:2] - c)) < 0.008 and cell.tube_pos(d, n)[2] < 0.05
                  for n in cell.tube_body)
        if s["class"] is None:
            out["unknown"] += 1
        elif (s["class"] == "tube50") == occ and s["class"] in ("tube50", "none"):
            out["agree"] += 1
        else:
            out["disagree"].append({"slot": s, "truth_occupied": occ})
    return out


def main():
    args = sys.argv[1:]

    def opt(name, default, cast=int):
        if name in args:
            k = args.index(name)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    seed_base = opt("--seed-base", SEED_BASE)
    index = opt("--index", 0)
    transfers = opt("--transfers", 10)
    fps = opt("--fps", 30.0, float)
    no_map = "--no-map" in args
    if no_map:
        args.remove("--no-map")
    if len(args) != 1:
        sys.exit(__doc__)
    if seed_base in set(t8.STUDIES.values()):
        sys.exit(f"seed base {seed_base} belongs to a registered study: development checks use their own")
    out = Path(args[0]).resolve()
    if ROOT in out.parents or out == ROOT:
        sys.exit("development output goes outside the repository (for example /tmp/mas_pi_dev/T033/)")
    out.mkdir(parents=True, exist_ok=True)

    t8.apply_study("V2-50")
    cfg.RACK_MARK = vision.MARK_CORNERS_EXCLUDED = True       # marked racks (D61); t7.AGENT_ID stays off
    t8.CLEAN_SOURCE, t8.CLEAN_PER_JOB = "r50_src", transfers
    cell = GravCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    spec = cs.overhead_spec(fps=fps)
    holder = {}
    new_job = t8.new_job

    def new_job_monitored(cell_, cond, extra_shift=None):
        job = new_job(cell_, cond, extra_shift)
        holder["job"] = job
        holder["mon"] = mon = Monitor(cell_, job, spec, out)
        attach(job, mon)
        orig_close = job.close

        def close():
            holder["final_snapshot"] = mon.map.snapshot()
            holder["truth"] = truth_slots(cell_, job.d, holder["final_snapshot"])
            holder["sim_t"] = float(job.d.time)
            orig_close()
        job.close = close
        return job
    if not no_map:
        t8.new_job = new_job_monitored
    print(f"T033 smoke: clean 50 mL job, seed base {seed_base} index {index}, {transfers} transfers, "
          + ("no stream, no map (parity)" if no_map else f"ideal overhead stream at {fps} fps"), flush=True)
    w0 = time.perf_counter()
    row = t8.run_clean_job(cell, seed_base, index)
    wall = time.perf_counter() - w0
    (out / "job.json").write_text(json.dumps(row, indent=1, sort_keys=True, default=float))
    if no_map:
        print(f"job done in {wall:.1f} s: {[r['class'] for r in row.get('transfers', [])]}")
        return
    mon = holder["mon"]
    mon.close()
    snap = holder["final_snapshot"]
    kinds = {k: sum(e["kind"] == k for e in mon.events) for k in tm.KINDS}
    cls = [r["class"] for r in row.get("transfers", [])]
    summary = {"seed_base": seed_base, "index": index, "transfers": transfers, "fps": fps,
               "job": {"classes": {c: cls.count(c) for c in set(cls)}, "error": row.get("error")},
               "sim_s": round(holder["sim_t"], 3), "wall_s": round(wall, 1),
               "frames": mon.map.frames, "events": len(mon.events), "events_by_kind": kinds,
               "timing_s": snap["timing_s"], "render_s_mean": round(float(np.mean(mon.render_s)), 4),
               "initial_report": mon.map.initial_report,
               "final_map": {"racks": snap["racks"],
                             "slots_by_class": {c: sum(s["class"] == c for s in snap["slots"])
                                                for c in sorted({str(s["class"]) for s in snap["slots"]})},
                             "free_objects": snap["free_objects"], "hidden": len(snap["hidden"])},
               "truth_50ml_slots": holder["truth"], "trace": mon.trace,
               "hidden_share": sorted(([list(k), round(h / n, 3)] for k, (h, n) in mon.hidden_count.items()
                                       if h / n >= 0.5), key=lambda x: -x[1])}
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    (out / "final_snapshot.json").write_text(json.dumps(snap, indent=2, default=float))
    print(json.dumps({k: summary[k] for k in ("job", "sim_s", "wall_s", "frames", "events", "events_by_kind",
                                                "timing_s", "render_s_mean")}, indent=1, default=float))
    print("final map:", json.dumps(summary["final_map"]["slots_by_class"]), "racks:",
          [(r["type"], r["centre"], r["orientation"], r["checked"]) for r in snap["racks"]])
    print("truth (50 mL slots, scoring only):", json.dumps({k: v if k != "disagree" else len(v)
                                                            for k, v in holder["truth"].items()}))


if __name__ == "__main__":
    main()
