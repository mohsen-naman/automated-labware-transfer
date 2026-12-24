"""Labware Transfer demo (T035 step 7b, D77): the motion library, recorded from the real job runner and the real tube
system (tools/t007_recovery_check.transfer), keyed as docs/T035-design.md section 12.3 says.

  .venv/bin/python operator_ui/demo/record_library.py <out dir> --seed-base N [--official] [--sizes 15,50]
                                                       [--loads 1,2] [--procs 3] [--max-states 250]
  (step 9) --sizes cryo2,bottle100,bottle250   the item types, on the item cell: a library holds tubes or items, not both
  (demo Layout) --layout <t034 layout.json>   a drawn layout's library: the cell is built with the layout as the
              server builds it (tools/t034_layout.build_cell); otherwise as the standard library (loads 1 and 2,
              every reached state: chosen slots and the swap work as on the standard layout; owner, 17 Dec 2026).
              --chain (T052c, load 1 only): each state after the look pose records only the next slot's transfer and
              its return (the look pose itself still records every slot); such a library serves every position and
              one load only.

Keys (per size and load):
  arm state   "P0": load 1's look pose (the job's start). "<slot>/<k>[@<j><n>...]": the end of a tube from that slot,
              wrist branch k (the last wrist joint k half turns from the canonical end) and, step 10, any other joint j
              n full turns from it ("@0-1": the base joint one turn back; the controller then moves from there).
              "P<<state>" (step 10): load 2's look pose, reached for real after load 1 ended in <state>: the return,
              the swap and the check (the arm's exact rest there depends on where it came from)
  transit     (arm state, slot): from the arm state to the first "descend" of the slot's transfer
  body        (slot): from the first "descend" to the transfer's end, from the look-pose state's transfer of that
              slot ("canonical"); used with the transit's half turns added to the last wrist joint and its full turns
              to the others
  return      (arm state): the move to the look pose (job.park), at the end of a job, at Stop, before the swap

How: every arm state is a separate real job (a worker process): the job runner prepares the cell, starts the job and
runs its check to the first tube boundary of the load (for load 2: one real tube, the real swap, the second load's
check; for "P<<state>" the arm is put into <state> before the real return of load 1's end); there the recorder puts the
robot into the arm state's recorded robot state (joint positions, velocities, servo commands, the controller's last
command and its belief of the arm's position; the joints turned by the state's half and full turns) and runs the real
transfer for every later slot, the robot put back into the state before each, then the real return to the look pose.
The states come breadth first from the robot's own results: the look pose's transfers give the canonical bodies and the
states after each slot; a state's transfers give the states after later slots; each load 1 state gives a load 2 look
pose, whose transfers cover the slots up to that state's (load 2's first tube is the job's first chosen slot). Only
reached states are recorded.

Each worker writes <out>/<size>/L<load>/<state>.json.gz; the driver writes <out>/<size>/L<load>/index.json (states,
edges, branches) and <out>/manifest.json (run record, counts, SHA-256 of every file). At most --procs workers at once.
Seeds: the cell's conditions (base, 1, 0) for 15 mL and (base, 2, 0) for 50 mL, as the measurement and the check.
"""
import gzip
import hashlib
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
UI = HERE.parent
ROOT = UI.parent
for p in (str(HERE), str(UI), str(ROOT / "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

HZ = 30                      # library samples per second of simulated time
START = "2026-12-10T10:00:00"


def _dt():
    import demo_trace
    return demo_trace


def slot_list(size):
    """The type's source slots in job order (the item cell must be configured for an item: one cell per process)."""
    import runner as rn
    src = _dt().RACKS[size][0]
    return [rn.slot_name(s, src) for s in sorted(rn.rack_slots(src), key=lambda s: rn.run_key(src, s))]   # run order


def half_turns(a, b):
    return int(round((a - b) / math.pi))


def fname(key):
    """A state key as a file name ("A1/0" -> "A1_0", step 10: "P<A1/0@0-1" -> "P_from_A1_0@0-1")."""
    return key.replace("<", "_from_").replace("/", "_")


def winding(q, ref):
    """Step 10: how q is wound against ref: the last wrist joint's half turns (the fingers swap: the same grasp) and
    the other five joints' full turns (the same pose, but the controller then moves from another angle: the base joint
    can be a full turn apart after a different history). Returns (k, [5 full turns])."""
    return half_turns(q[5], ref[5]), [int(round((q[j] - ref[j]) / (2 * math.pi))) for j in range(5)]


def wind_suffix(w):
    """The state key's winding part: empty when no joint is a full turn apart (the keys of step 7), else "@<joint><turns>"
    for each such joint, for example "@0-1" for the base joint one turn back."""
    return "".join(f"@{j}{n:+d}" for j, n in enumerate(w or []) if n)


# ---- worker: one arm state ------------------------------------------------------------------------------------

class Sampler:
    """Samples the robot at HZ of simulated time while on, after each controller step."""

    def __init__(self, r):
        self.r, self.on, self.rows, self.next_t = r, False, [], 0.0
        c = r.cell
        self.qa, self.qg = c.ik.qadr, c.planner.grip_qadr
        self.body_name = {b: n for n, b in c.tube_body.items()}
        ex = r.job.ex
        orig = ex.step

        def step(*a, **k):
            out = orig(*a, **k)
            if self.on:
                self.sample()
            return out
        ex.step = step

    def start(self):
        self.rows, self.on, self.next_t = [], True, 0.0
        self.sample(force=True)

    def stop(self):
        self.sample(force=True)
        self.on = False
        return self.rows

    def sample(self, force=False):
        r = self.r
        d = r.job.d
        if not force and d.time + 1e-9 < self.next_t:
            return
        self.next_t = (math.floor(d.time * HZ + 1e-6) + 1) / HZ
        p = r.cell.planner
        held = p.attached[0] if p.attached is not None else None
        self.rows.append([round(float(d.time), 5), [round(float(x), 5) for x in d.qpos[self.qa]],
                          [round(float(x), 5) for x in d.qpos[self.qg]], r.job.watch.phase,
                          self.body_name.get(held) if held is not None else None,
                          [round(float(x), 5) for x in (*d.xpos[held], *d.xquat[held])] if held is not None else None])


def robot_state(r, q_belief):
    c, d, ex = r.cell, r.job.d, r.job.ex
    m = c.model
    dof = lambda qadr: [int(m.jnt_dofadr[j]) for j in range(m.njnt) if m.jnt_qposadr[j] in set(int(x) for x in qadr)]  # noqa: E731
    return {"qpos_arm": d.qpos[c.ik.qadr].tolist(), "qvel_arm": d.qvel[dof(c.ik.qadr)].tolist(),
            "ctrl_arm": d.ctrl[c.arm_act].tolist(), "q_ref": None if ex.q_ref is None else list(map(float, ex.q_ref)),
            "qpos_grip": d.qpos[c.planner.grip_qadr].tolist(), "qvel_grip": d.qvel[dof(c.planner.grip_qadr)].tolist(),
            "ctrl_grip": float(d.ctrl[c.grip_act]), "q_belief": list(map(float, q_belief))}


def turned(state, k, w=None):
    """The robot state with the last wrist joint turned by k half turns (the fingers swap places: the same grasp) and
    joint j (0 to 4) by w[j] full turns (step 10)."""
    s = json.loads(json.dumps(state))
    for key in ("qpos_arm", "ctrl_arm", "q_ref", "q_belief"):
        if s.get(key) is not None:
            s[key][5] += k * math.pi
            for j, n in enumerate(w or []):
                s[key][j] += n * 2 * math.pi
    return s


def put_state(r, s):
    import mujoco
    c, d, ex = r.cell, r.job.d, r.job.ex
    m = c.model
    dof = lambda qadr: [int(m.jnt_dofadr[j]) for j in range(m.njnt) if m.jnt_qposadr[j] in set(int(x) for x in qadr)]  # noqa: E731
    d.qpos[c.ik.qadr] = s["qpos_arm"]
    d.qvel[dof(c.ik.qadr)] = s["qvel_arm"]
    d.ctrl[c.arm_act] = s["ctrl_arm"]
    d.qpos[c.planner.grip_qadr] = s["qpos_grip"]
    d.qvel[dof(c.planner.grip_qadr)] = s["qvel_grip"]
    d.ctrl[c.grip_act] = s["ctrl_grip"]
    ex.q_ref = None if s["q_ref"] is None else np.array(s["q_ref"])
    mujoco.mj_forward(m, d)
    return np.array(s["q_belief"])


def tube_poses(r):
    d = r.job.d
    return {n: [round(float(x), 5) for x in (*d.xpos[b], *d.xquat[b])] for n, b in r.cell.tube_body.items()}


def worker(task_file):
    import datetime as dt_
    import runner as rn
    import demo_trace as dtr
    import t035_check as tk
    task = json.loads(Path(task_file).read_text())
    size, load, base = task["size"], task["load"], task["seed_base"]
    src, dst = dtr.RACKS[size]
    item = dtr.is_item(size)
    dtr.configure(size)
    names = slot_list(size)
    t_wall = time.perf_counter()
    if task.get("layout"):                       # demo Layout: the cell as the server builds it for this layout
        import t034_layout as L
        cell, _ = L.build_cell(task["layout"], Path(tempfile.mkdtemp(prefix="t035lib")), rn.build_cell)
    else:
        cell = rn.build_cell(Path(tempfile.mkdtemp(prefix="t035lib")))
    first = names[0]
    order = {"format": "tube-transfer-job/1", "job_id": "J-LIB", "created": START, **dtr.order_type(size),
             "from_rack": src, "to_rack": dst, "tubes": "all" if load == 1 else [{"from": first, "to": first}],
             "slot_map": "same", "order": "rows", "loads": load, "operator": "Library"}
    cond = rn.t8.Conditions(cell, np.random.default_rng([base, dtr.SEED_INDEX[size], 0]))
    out = {"task": task, "edges": {}, "return": None}
    boundary_line = 1 if load == 1 else 2

    class Op(dtr.Script):
        def before_tube(self, r, line):
            if line == boundary_line:
                harness(r)
                return "stop"
            return None

    tracer = dtr.Tracer(HZ)
    op = Op(tracer)
    r = rn.Runner(cell, order, op, cond, start_time=dt_.datetime.fromisoformat(START), wait_clock=lambda: 0.0)
    job = r.prepare()
    op.cellx = cx = tk.Cell(cell, job)
    tracer.attach(r)
    real_precheck = r.precheck

    def precheck(phase, pairs):                 # the real check; per slot as well, for the page's check items
        items, problems, affected = real_precheck(phase, pairs)
        if task.get("canonical_job"):
            per = {}
            for a, b in rn.tube_pairs({**order, "tubes": "all"}):
                it, _, _ = real_precheck(phase, [(a, b)])
                per[rn.slot_name(a, src)] = it
            out.setdefault("precheck_per_slot", {})[f"{phase}@{len(r.prechecks)}"] = per
        return items, problems, affected
    r.precheck = precheck
    def harness(r):
        sampler = Sampler(r)
        base_state = robot_state(r, r.q)
        out["base_state"] = base_state
        out["at_boundary"] = {"t": float(job.d.time), "w": r.working(), "job_s": r.t(), "events": list(r.events),
                              "prechecks": list(r.prechecks), "swaps": list(r.swaps), "messages": list(r.messages),
                              "tubes": tube_poses(r), "q_park": list(map(float, r.q))}
        if task.get("canonical_job"):
            # the camera's view of every source slot from the look pose, before anything moves (the final look's
            # verdict on a tube left in its own slot)
            out["source_seen"] = {rn.slot_name(a, src): job.measure(src, a).get("status") for a, _ in rn.tube_pairs(
                {**order, "tubes": "all"})}
        if task["state"].startswith("P"):
            # a look-pose state, as the real job reached it: load 1's start, or (step 10) load 2's look pose after the
            # real return from the state load 1 ended in ("P<slot/k": the origin), the real swap and the real check
            state = base_state
            if load == 2:
                # step 13: the swap check's own motion (the second look, runner.run_precheck relook), from the swap
                # message to this boundary, in working time, with the second look's event
                m = next(x for x in r.messages if x["code"] == "rack_swap")
                w0, w1 = float(m["t_job_s"]), float(r.working())
                pts = [[round(x["w"] - w0, 4), x["q"], x["g"]] for x in tracer.rows if w0 - 1e-9 <= x["w"] <= w1 + 1e-9]
                ev = [e for e in r.events if e.get("robot") == "looked again" and e["t_job_s"] >= w0 - 1e-9]
                out["swap_check"] = {"rows": pts, "dur": round(w1 - w0, 4),
                                     "t_event": round(ev[0]["t_job_s"] - w0, 4) if ev else None,
                                     "event": {k: v for k, v in ev[0].items() if k not in ("t_job_s", "wall")} if ev else None}
        else:
            state = turned(task["robot_state"], task.get("turn", 0), task.get("wind"))
        out["state"] = state
        # step 13: the hidden-holder relook (tools/t034_recover.relook_hidden, T034 step 11). A real job's first
        # transfer into or out of a holder the job start could not measure (the cryovial destination on D89) first
        # looks at it from a second look pose, once per job, and applies its offset. A look-pose state's transfers are
        # each a job's first: each starts from the job start's beliefs, so each makes that relook. Any other load 1
        # state is reached after the first transfer: the relook has been made, from the look pose (the job's start,
        # where the arm is now), so it is made here once before the state's transfers.
        relook_snap = None
        if item:
            import copy
            import t034_recover as t34
            if task["state"].startswith("P"):
                relook_snap = {"done": set(getattr(job, "t034_relooked", set())),
                               "start": copy.deepcopy(getattr(job, "t034_start_offsets", None)),
                               "offset": dict(rn.tr.RACK_OFFSET), "relook": list(getattr(job, "t034_relook", []))}
                # The relook's measurement is the first transfer's (an empty destination, as at every job's first
                # transfer); later transfers of this state make the same motion and take the same measurement,
                # not one of a destination already holding the items the earlier transfers placed there
                ro_cache, ro_mode = [], {"mode": None, "k": 0}
                orig_ro, orig_relook = t34.vision.rack_offset, t34.relook_hidden

                def rack_offset_once(*a_, **k_):
                    if ro_mode["mode"] == "record":
                        res_ = orig_ro(*a_, **k_)
                        ro_cache.append(copy.deepcopy(res_))
                        return res_
                    if ro_mode["mode"] == "replay" and ro_mode["k"] < len(ro_cache):
                        ro_mode["k"] += 1
                        return copy.deepcopy(ro_cache[ro_mode["k"] - 1])
                    return orig_ro(*a_, **k_)

                def relook_once(*a_, **k_):
                    ro_mode.update(mode="replay" if ro_cache else "record", k=0)
                    try:
                        return orig_relook(*a_, **k_)
                    finally:
                        ro_mode["mode"] = None
                t34.vision.rack_offset, t34.relook_hidden = rack_offset_once, relook_once
            elif load == 1 and t34.HIDDEN_RELOOK:
                t34.relook_hidden(job, (src, dst), np.array(r.q, float))

        def restore_relook():
            """Undo a relook an earlier transfer of this state made (beliefs only: the offset, the planner's holder)."""
            if relook_snap is None:
                return
            p = r.cell.planner
            for rack in (src, dst):
                now, then = rn.tr.RACK_OFFSET.get(rack), relook_snap["offset"].get(rack)
                if now != then:
                    dxy = np.subtract(then or (0.0, 0.0), now or (0.0, 0.0))
                    bodies = [r.cell.tube_body[n] for (rk, _), n in job.contents.items()
                              if rk == rack and n in r.cell.tube_body]
                    p.shift_rack(r.cell.model.body(rack).id, bodies, dxy)
                    if then is None:
                        rn.tr.RACK_OFFSET.pop(rack, None)
                    else:
                        rn.tr.RACK_OFFSET[rack] = then
            job.t034_relooked = set(relook_snap["done"])
            if relook_snap["start"] is not None:
                job.t034_start_offsets = copy.deepcopy(relook_snap["start"])
            job.t034_relook = list(relook_snap["relook"])
        # step 9: the item cell's own steps as the screens show them (runner._activity: the look after the place),
        # each with its time from the transfer's start, for the page to show at the same moment
        acts, cur = [], {"t0": None}
        if item:
            orig_act = r._activity

            def act(rec):
                n, before = len(r.events), r.activity
                orig_act(rec)
                if r.activity is not before and cur["t0"] is not None:
                    acts.append({"dt": round(float(job.d.time) - cur["t0"], 4),
                                 "activity": {k: r.activity[k] for k in ("text", "look")},
                                 "event": ({k: v for k, v in r.events[-1].items() if k not in ("t_job_s", "wall")}
                                           if len(r.events) > n else None)})
            r._activity = act
        for slot in task["slots"]:
            a = rn.slot_index(slot, src)
            restore_relook()
            q = put_state(r, state)
            t0 = float(job.d.time)
            cur["t0"] = t0
            del acts[:]
            sampler.start()
            res, q_end = rn.t7.transfer(job, src, dst, a, q)
            rows = sampler.stop()
            cur["t0"] = None
            out["edges"][slot] = {
                "t0": t0, "rows": rows, "outcome": res["outcome"], "actions": list(res["actions"]),
                "placed_at": ([res["placed_at"][0], rn.slot_name(res["placed_at"][1], res["placed_at"][0])]
                              if res.get("placed_at") else None),
                "robot_cycle_s": res.get("robot_cycle_s"), "end": robot_state(r, q_end),
                "tube_end": tube_poses(r).get(f"tube_{src}_{a[0]}_{a[1]}")}
            if item:                     # step 9: the item cell's look after the place (as the runner records it)
                out["edges"][slot]["after_place"] = rn.after_place_of(res)
                out["edges"][slot]["held_after"] = r.cell.planner.attached is not None
                out["edges"][slot]["acts"] = list(acts)
        # the return to the look pose from this state
        q = put_state(r, state)
        sampler.start()
        q_park = job.park(q, "final")
        rows = sampler.stop()
        out["return"] = {"rows": rows, "q_end": list(map(float, q_park)), "end": robot_state(r, q_park)}
        import fusion
        # step 13: the look at the placements from the second look pose (runner.look_placements, relook), after the
        # return from this state: its motion (out, the look, back to the look pose) and the event; the canonical
        # state's also gives the verdicts from there (every slot placed)
        if item and dst in r.unmeasured_at_start():
            r.q = q_park
            n_ev = len(r.events)
            sampler.start()
            t_s = float(job.d.time)
            if r.relook_hidden([(dst, None)]):
                t_ev = float(job.d.time) - t_s
                job.capture("relook")
                seen2 = {rn.slot_name(a, dst): fusion.fuse_seated(job.measure(dst, a), rn.t7.seated_top(dst))["state"]
                         for a, _ in rn.tube_pairs({**order, "tubes": "all"})}
                r.return_from_relook()
                rows2 = sampler.stop()
                ev = {k: v for k, v in r.events[n_ev].items() if k not in ("t_job_s", "wall")}
                out["return"]["relook"] = {"rows": rows2, "t_event": round(t_ev, 4)}
                if task.get("canonical_job"):
                    out["final_relook"] = {"event": ev, "placed_seen": seen2}
            else:
                sampler.stop()
        if task.get("canonical_job"):
            # the final look's verdict on each placed tube (every slot placed, the arm at the look pose)
            q = put_state(r, state)
            job.park(q, "final")
            out["placed_seen"] = {rn.slot_name(a, src): fusion.fuse_seated(job.measure(dst, a), rn.t7.seated_top(dst))["state"]
                                  for a, _ in rn.tube_pairs({**order, "tubes": "all"})}

    if task.get("origin") is not None:
        # step 10: load 1 ends in the origin state (the arm as the last tube of load 1 left it), so the return to the
        # look pose, the swap and the check run from there, as in a real job whose load 1 ended in that state
        orig_park, once = job.park, {"done": False}

        def park(q, why, *a, **k):
            if why == "load_end" and not once["done"]:
                once["done"] = True
                q = put_state(r, task["origin"])
            return orig_park(q, why, *a, **k)
        job.park = park
    try:
        rep = r.run()
    finally:
        job.close()
        cx.restore()
        cond.restore()
    if task.get("canonical_job"):
        out["job_start"] = {"marks": tracer.marks, "samples": [s for s in tracer.rows if s["line"] is None and s["state"] != "done"],
                            "report_head": {k: rep[k] for k in ("precheck", "swaps", "events", "messages")}}
    out["wall_s_indicative"] = round(time.perf_counter() - t_wall, 1)
    Path(task["out"]).parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(task["out"], "wt") as f:
        json.dump(out, f, default=float)


# ---- driver ---------------------------------------------------------------------------------------------------

def first_descend(rows):
    for k, row in enumerate(rows):
        if row[3] == "descend":
            return k
    return None


class Lane:
    """One size and load: the states, breadth first."""

    def __init__(self, out, size, load, seed_base, layout=None, chain=False):
        self.out, self.size, self.load, self.seed_base = out, size, load, seed_base
        self.layout, self.chain = layout, chain
        self.dir = out / str(size) / f"L{load}"
        self.names = slot_list(size)
        self.states = {}          # key -> {"task": ..., "done": bool}
        self.canon = None         # slot -> canonical edge (from P0)
        self.edges = {}           # (state, slot) -> summary
        self.index = {"states": {}, "edges": {}, "returns": {}, "branches": {}}

    def task(self, key, slots, robot_state=None, turn=0, canonical=False, wind=None):
        return {"size": self.size, "load": self.load, "seed_base": self.seed_base, "state": key, "slots": slots,
                "robot_state": robot_state, "turn": turn, "wind": wind, "canonical_job": canonical,
                "layout": self.layout,
                "out": str(self.dir / f"{fname(key)}.json.gz")}


def run_driver(out, sizes, loads, seed_base, procs, max_states, run_record, layout=None, chain=False):
    out.mkdir(parents=True, exist_ok=True)
    lanes = {(z, l): Lane(out, z, l, seed_base, layout, chain) for z in sizes for l in loads}
    queue, running, log = [], [], []
    tasks_dir = out / "tasks"
    tasks_dir.mkdir(exist_ok=True)
    p_ref = {}                    # size -> load 1's look pose, the arm's 6 joints (the returns' winding, shown only)

    def queue_state(lane, key, task):
        if key in lane.states:
            return
        if len(lane.states) >= max_states:
            log.append(f"{lane.size} mL L{lane.load}: state limit {max_states} reached; {key} not recorded")
            print(log[-1], flush=True)
            return
        lane.states[key] = {"queued": True}
        queue.append((lane, key, task))

    def queue_p(l1, x, origin):
        """Step 10: load 2's look pose after load 1 ended in state x (its first tube is one of the job's chosen slots,
        so at most x's slot in run order)."""
        if (l1.size, 2) not in lanes:
            return
        l2 = lanes[(l1.size, 2)]
        slot = x.split("/")[0]
        t = l2.task(f"P<{x}", l2.names[:l2.names.index(slot) + 1])
        t.update(origin=origin)
        queue_state(l2, f"P<{x}", t)

    for (z, l), lane in lanes.items():
        if l == 1:
            t = lane.task("P0", lane.names, canonical=True)
            queue_state(lane, "P0", t)

    def finished(lane, key, path):
        with gzip.open(path, "rt") as f:
            res = json.load(f)
        names = lane.names
        if res["task"].get("canonical_job"):
            lane.canon = res["edges"]
            lane.index["canonical"] = path.name
            if lane.load == 1:
                p_ref[lane.size] = res["at_boundary"]["q_park"]
                if (lane.size, 2) in lanes:
                    # load 2's canonical job: load 1 is the first slot alone, so its look pose is "P<first/0"
                    l2 = lanes[(lane.size, 2)]
                    t = l2.task("Pbase", l2.names, canonical=True)
                    queue_state(l2, "Pbase", t)
            else:
                own = f"P<{names[0]}/0"
                lane.index["canonical_p"] = own
                lane.states[own] = {"queued": True, "same_as": "Pbase"}
                key = own
        lane.index["states"][key] = {"file": path.name, "slots": list(res["edges"]), "wall_s": res["wall_s_indicative"]}
        for slot, e in res["edges"].items():
            canon = lane.canon[slot]
            k_end, w_end = winding(e["end"]["qpos_arm"], canon["end"]["qpos_arm"])     # step 10: the full turns too
            new = f"{slot}/{k_end}{wind_suffix(w_end)}"
            i, ic = first_descend(e["rows"]), first_descend(canon["rows"])
            k_desc = half_turns(e["rows"][i][1][5], canon["rows"][ic][1][5]) if i is not None and ic is not None else None
            lane.index["edges"][f"{key}>{slot}"] = {"to": new, "descend_turns": k_desc, "outcome": e["outcome"],
                                                    "actions": e["actions"], "robot_cycle_s": e["robot_cycle_s"]}
            lane.index["branches"].setdefault(slot, set()).add(new.split("/", 1)[1])
            later = names[names.index(slot) + 1:]
            if lane.chain:                       # demo Layout: every position in order, so only the next slot
                if key != "P0" and slot != res["task"]["slots"][0]:
                    continue
                if key == "P0" and slot != names[0]:
                    continue
                later = later[:1]
            if new == f"{slot}/0":
                st_new, k_new, w_new = canon["end"], k_end, w_end
            else:
                # step 13: a state the canonical transfer does not reach (a winding of its own) starts from where
                # the transfer that first reached it actually stopped, not from the canonical end turned by whole
                # turns (the arm's settle there differs: bottle250 load 2 B1/0@0+1>B3 ended 25 ms late)
                st_new, k_new, w_new = e["end"], 0, None
            queue_state(lane, new, lane.task(new, later, robot_state=st_new, turn=k_new, wind=w_new))
            if lane.load == 1 and new != f"{names[0]}/0":       # that one is load 2's canonical job (Pbase)
                queue_p(lane, new, turned(st_new, k_new, w_new))
        if res["return"] is not None:
            # where the arm is after the return: in load 1 from a tube's state, load 2's look pose from that origin
            # (the engine goes on there after the swap); otherwise the look pose (the job's end), with its winding
            if lane.load == 1 and "/" in key and (lane.size, 2) in lanes:
                to = f"P<{key}"
            else:
                k_p, w_p = winding(res["return"]["q_end"], p_ref[lane.size]) if lane.size in p_ref else (None, None)
                to = f"P{k_p}{wind_suffix(w_p)}"
            lane.index["returns"][key] = {"to": to}

    t0 = time.perf_counter()
    while queue or running:
        ready = [x for x in queue if x[2].get("canonical_job") or x[0].canon is not None]
        while ready and len(running) < procs:
            item = ready.pop(0)
            queue.remove(item)
            lane, key, task = item
            tf = tasks_dir / f"{lane.size}-L{lane.load}-{fname(key)}.json"
            tf.write_text(json.dumps(task))
            logf = open(tasks_dir / (tf.stem + ".log"), "w")
            pr = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--worker", str(tf)],
                                  stdout=logf, stderr=subprocess.STDOUT)
            running.append((pr, lane, key, Path(task["out"]), logf))
        time.sleep(0.5)
        for item in list(running):
            pr, lane, key, path, logf = item
            if pr.poll() is None:
                continue
            running.remove(item)
            logf.close()
            if pr.returncode != 0 or not path.exists():
                log.append(f"{lane.size} mL L{lane.load} {key}: worker failed ({pr.returncode})")
                print(log[-1], flush=True)
                continue
            finished(lane, key, path)
            n = {f"{z}L{l}": len(x.index["states"]) for (z, l), x in lanes.items()}
            print(f"[{time.perf_counter() - t0:7.0f} s] done {lane.size} mL L{lane.load} {key}; states done {n}; "
                  f"queued {len(queue)}, running {len(running)}", flush=True)
    for lane in lanes.values():
        idx = lane.index
        idx["branches"] = {k: sorted(v) for k, v in idx["branches"].items()}
        lane.dir.mkdir(parents=True, exist_ok=True)
        (lane.dir / "index.json").write_text(json.dumps(idx, indent=1))
    files = sorted(p for p in out.rglob("*") if p.is_file() and "tasks" not in p.parts)
    manifest = {"format": "tube-transfer-library/1", "run": run_record, "sizes": sizes, "loads": loads, "hz": HZ,
                "layout": layout, "chain": chain,
                "log": log, "wall_s_indicative": round(time.perf_counter() - t0, 1),
                "states": {f"{z}L{l}": len(x.index["states"]) for (z, l), x in lanes.items()},
                "edges": {f"{z}L{l}": len(x.index["edges"]) for (z, l), x in lanes.items()},
                "max_branches": {f"{z}L{l}": max((len(v) for v in x.index["branches"].values()), default=0)
                                 for (z, l), x in lanes.items()},
                "files": {str(p.relative_to(out)): {"bytes": p.stat().st_size,
                                                    "sha256": hashlib.sha256(p.read_bytes()).hexdigest()} for p in files}}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    print(json.dumps({k: manifest[k] for k in ("states", "edges", "max_branches", "log", "wall_s_indicative")}))
    return manifest


def main():
    args = sys.argv[1:]
    if args[:1] == ["--worker"]:
        return worker(args[1])
    import t035_common as tc
    base = tc.take_option(args, "--seed-base", int, None)
    official = tc.take_flag(args, "--official")
    own = tuple(tc.take_option(args, "--own", str, "T035").split(","))   # the run's own protocols (seed guard)
    import demo_trace as dtr
    sizes = [dtr.parse_type(x) for x in tc.take_option(args, "--sizes", str, "15,50").split(",")]
    kinds = {dtr.is_item(z) for z in sizes}
    if len(kinds) != 1:
        sys.exit("--sizes: tube sizes and items go in separate libraries (one cell per process)")
    if kinds == {True}:
        dtr.configure(sizes[0])                  # the item cell's holders, for the slot names
    loads = [int(x) for x in tc.take_option(args, "--loads", str, "1,2").split(",")]
    procs = tc.take_option(args, "--procs", int, 3)
    max_states = tc.take_option(args, "--max-states", int, 250)    # step 10: load 2 has a look pose per origin
    layout_file = tc.take_option(args, "--layout", str, None)
    chain = tc.take_flag(args, "--chain")
    layout = json.loads(Path(layout_file).read_text()) if layout_file else None
    if (chain and (layout is None or loads != [1])):
        sys.exit("--chain needs --layout and --loads 1")
    if base is None or len(args) != 1:
        sys.exit(__doc__)
    tc.check_seed_base(base, official, own=own)
    out = Path(args[0]).resolve()
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty: use a new directory")
    man = run_driver(out, sizes, loads, base, min(procs, 3), max_states, tc.run_record(base, official), layout, chain)
    if man["log"]:                       # a worker failed or a state was not recorded: the library is not complete
        print("FAIL: " + "; ".join(man["log"]), flush=True)
        sys.exit(1)


if __name__ == "__main__":
    main()
