"""Labware Transfer demo (T035 step 7, D77): a real job through the job runner, traced for the motion library and for
the validity check. Nothing is reimplemented: the job runs exactly as the server runs it (operator_ui/runner.py), and
the tracer only reads the simulation after each controller step.

run_job(size, slots, loads, seed, ...) returns the job's report and a trace:
  samples   at a fixed rate of simulated time (hz): simulated time, the job clock's working time, the arm's 6 joint
            angles, the gripper's 8 joint angles, the tool point (TCP, m), the tube in the gripper (planner's belief:
            its name) and its true pose (position, quaternion; for drawing), the controller's phase, the current tube
  marks     exact events: each tube's start and end (simulated time, working time, arm angles), the tube boundaries
            (where a Pause or Stop takes effect), state changes, the rack swap
The operator is scripted: Start, an optional Pause before given tubes (resumed at once), an optional Stop before a
given tube, and for two loads the rack swap as tools/t035_check.py's S6 person does it (a full source rack and an empty
destination rack, put down in place).
"""
import datetime as dt
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
UI = HERE.parent
ROOT = UI.parent
for p in (str(UI), str(ROOT / "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

import runner as rn  # noqa: E402

# Step 9 (D78): every type, the tube sizes (15, 50) and the item cell's items (cryo2, bottle100, bottle250)
RACKS = {**{k: v["racks"] for k, v in rn.TUBE_TYPES.items()}, **{k: v["racks"] for k, v in rn.ITEM_TYPES.items()}}
SEED_INDEX = {15: 1, 50: 2,       # the cell's conditions: seed (base, k, 0), as the check's S1 and S2
              "cryo2": 41, "bottle100": 42, "bottle250": 43}   # step 9: the items (the item checks use 11 to 30)
TYPES = (15, 50, "cryo2", "bottle100", "bottle250")


def is_item(size):
    return size in rn.ITEM_TYPES


def parse_type(x):
    """A type from the command line: 15, 50 or an item key."""
    return int(x) if str(x).isdigit() else str(x)


def order_type(size):
    """The order's type field: tube_size_ml for a tube size, item for an item (runner.item_type)."""
    return {"item": size} if is_item(size) else {"tube_size_ml": size}


def configure(size):
    rn.configure("items" if is_item(size) else "tubes")
START = "2026-12-10T10:00:00"


class Script(rn.Operator):
    def __init__(self, tracer, pause_before=(), stop_before=None):
        self.tr, self.pause_before, self.stop_before = tracer, set(pause_before), stop_before
        self.cellx = None

    def ready(self, r, check):
        self.tr.mark(r, "start", check=check)
        return "start"

    def before_tube(self, r, line):
        self.tr.mark(r, "boundary", line=line)
        if self.stop_before is not None and line == self.stop_before:
            return "stop"
        if line in self.pause_before:
            self.pause_before.discard(line)
            return "pause"
        return None

    def paused(self, r):
        self.tr.mark(r, "paused")
        return "resume"

    def swap(self, r, m):
        self.tr.mark(r, "swap_prompt", message=m)
        src = r.src
        cx = self.cellx
        for (i, j) in rn.rack_slots(src):
            cx.put_tube(f"tube_{src}_{i}_{j}", cx.seat(src, (i, j)), "rack swap")
        import mujoco
        for _ in range(200):
            mujoco.mj_step(cx.m, cx.d)
        self.tr.mark(r, "swapped", tubes={n: [float(v) for v in r.job.d.xpos[b]] for n, b in r.cell.tube_body.items()})
        return "continue"

    def _not_normal(self, what):
        raise RuntimeError(f"not a normal job: {what}")

    def precheck(self, r, m):
        self._not_normal(f"precheck {m.get('code')}")

    def stop(self, r, m):
        self._not_normal(f"stop {m.get('code')}")

    def remove_tube(self, r, m):
        self._not_normal("held tube")

    def area_clear(self, r, m):
        self._not_normal("area clear")

    def notice(self, r, m):
        self._not_normal(f"notice {m.get('code')}")


class Tracer:
    def __init__(self, hz):
        self.hz, self.rows, self.marks, self.next_t = hz, [], [], 0.0
        self.r = None

    def attach(self, r):
        self.r = r
        c = r.cell
        self.qa, self.qg, self.site = c.ik.qadr, c.planner.grip_qadr, c.ik.site
        self.body_name = {b: n for n, b in c.tube_body.items()}
        ex = r.job.ex
        orig = ex.step

        def step(*a, **k):
            out = orig(*a, **k)
            self.sample()
            return out
        ex.step = step
        last = {"state": None, "current": None}

        def changed(rr):
            if rr.state != last["state"]:
                last["state"] = rr.state
                self.mark(rr, "state", state=rr.state)
            cur = rr.current[0] if rr.current else None
            if cur != last["current"]:
                if last["current"] is not None:
                    self.mark(rr, "tube_end", line=last["current"])
                if cur is not None:
                    self.mark(rr, "tube_start", line=cur, src=rn.slot_name(rr.current[1], rr.src),
                              dst=rn.slot_name(rr.current[2], rr.dst))
                last["current"] = cur
        r.on_change.append(changed)

    def sample(self, force=False):
        r = self.r
        d = r.job.d
        if not force and d.time + 1e-9 < self.next_t:
            return
        self.next_t = (np.floor(d.time * self.hz + 1e-6) + 1) / self.hz
        p = r.cell.planner
        held = p.attached[0] if p.attached is not None else None
        self.rows.append({
            "t": float(d.time), "w": float(r.working()),
            "q": d.qpos[self.qa].astype(float).tolist(), "g": d.qpos[self.qg].astype(float).tolist(),
            "tcp": d.site_xpos[self.site].astype(float).tolist(),
            "held": self.body_name.get(held) if held is not None else None,
            "held_pose": (d.xpos[held].astype(float).tolist() + d.xquat[held].astype(float).tolist()) if held is not None else None,
            "phase": r.job.watch.phase, "line": r.current[0] if r.current else None, "state": r.state})

    def mark(self, r, kind, **kw):
        d = r.job.d if r.job is not None else None
        self.marks.append({"kind": kind, "t": float(d.time) if d is not None else None,
                           "w": float(r.working()), "job_s": r.t(),
                           "q": d.qpos[self.qa].astype(float).tolist() if d is not None and hasattr(self, "qa") else None,
                           **kw})


def run_job(size, slots, loads, seed, hz=100, pause_before=(), stop_before=None, job_id="J-DEMO", operator="Demo"):
    """slots: "all" or a list of slot names (A1 ...). Returns {"report", "samples", "marks", "order"}."""
    import t035_check as tk
    configure(size)
    cell = rn.build_cell(Path(tempfile.mkdtemp(prefix="t035demo")))
    src, dst = RACKS[size]
    order = {"format": "tube-transfer-job/1", "job_id": job_id, "created": START, **order_type(size),
             "from_rack": src, "to_rack": dst,
             "tubes": "all" if slots == "all" else [{"from": s, "to": s} for s in slots],
             "slot_map": "same", "order": "rows", "loads": loads, "operator": operator}
    cond = rn.t8.Conditions(cell, np.random.default_rng(seed))
    tracer = Tracer(hz)
    op = Script(tracer, pause_before, stop_before)
    r = rn.Runner(cell, order, op, cond, start_time=dt.datetime.fromisoformat(START), wait_clock=lambda: 0.0)
    job = r.prepare()
    op.cellx = cx = tk.Cell(cell, job)
    tracer.attach(r)
    tracer.mark(r, "prepared")
    try:
        rep = r.run()
        tracer.sample(force=True)
        tracer.mark(r, "end")
    finally:
        job.close()
        cx.restore()
        cond.restore()
    return {"order": order, "seed": list(seed), "report": rep, "samples": tracer.rows, "marks": tracer.marks,
            "hz": hz}
