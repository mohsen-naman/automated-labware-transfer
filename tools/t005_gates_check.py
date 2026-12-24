"""T005 gate check: the supervisor's grasp, hold and release gates on clean transfers and injected faults.

Usage: .venv/bin/python tools/t005_gates_check.py <run directory> [--clean-limit N]
(--clean-limit is for development only; the task runs all 36 clean transfers.)
Every check records "ok" or its exact error in gates_check.json; nothing raises.

Part A, clean: the T004 sequence (36 transfers) with the supervisor active. Every gate should pass.
Part B, faults: single transfers from a fresh cell, each with one injected fault, run twice:
  supervised (gates act) and unsupervised (gates are evaluated and logged but ignored).
Faults (labelled, injected by this harness only; the controller and supervisor are not told):
  missing   the source tube is removed before the pick;
  slip      after the fingers close, friction of the tube and the finger pads is set to 0 (wet cap);
  blocked   another tube is placed in the destination slot before the transfer.
Response policy when a gate trips (supervised):
  grasp     open, retract to transit height, skip the slot;
  hold      stop, retract to transit height, halt;
  lower     stop lowering, retract to transit height with the tube, halt.
Simulator ground truth (tube poses, contacts) is used here only to score.
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import arm_control  # noqa: E402
from arm_control import V_TRANSIT, waypoint_seconds  # noqa: E402
from gates import HOLD_PERIOD_S, Supervisor  # noqa: E402
from planner import PlanError, Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration, ctrl_for_gap, record  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, arm_q, grip_q, measure_open_grip  # noqa: E402
from t004_transfer_check import (NEIGHBOUR_MOVE_MM, PAIRS, SEAT_TILT_DEG, SEAT_XY_MM, SEAT_Z_MM,  # noqa: E402
                                 SPEED, TOL, WAIT_MAX_S, Watch, cart_v)
import transfer as tr  # noqa: E402

CLOSE_RAMP_S, CLOSE_HOLD_S = 0.3, 0.3
OPEN_RAMP_S, OPEN_HOLD_S = 0.15, 0.3
SETTLE_AFTER_S = 0.2
GRIP_FORCE_CHECK = False      # D40 (T013b): the supervisor also watches the gripper force while holding
GRIP_PUT_BACK = False         # T011 phase 4: a weak grip during the lift halts it (gate "grip"): the caller puts the
                              # tube back into its own hole (in a fast chain, after GripSlow's controlled stop)
FAULT_CASES = (  # (fault, source rack, destination rack, slot, blocker tube for "blocked")
    ("missing", "r15_src", "r15_dst", (1, 2), None),
    ("missing", "r50_src", "r50_dst", (1, 1), None),
    ("slip", "r15_src", "r15_dst", (1, 2), None),
    ("slip", "r50_src", "r50_dst", (1, 1), None),
    ("blocked", "r15_src", "r15_dst", (1, 2), "tube_r15_src_3_5"),
    ("blocked", "r50_src", "r50_dst", (1, 1), "tube_r50_src_2_3"),
)
# Where each fault must be caught: the phase of the first trip (any gate or monitor).
#   missing: at the grasp gate; slip: while the tube is lifted or carried, before lowering;
#   blocked: on the way down into the destination, approach or lower (effort or gap, whichever first).
EXPECTED_PHASE = {"missing": {"close"}, "slip": {"lift", "place_transit"},
                  "blocked": {"place_approach", "lower"}}


class Halt(Exception):
    def __init__(self, gate):
        super().__init__(gate)
        self.gate = gate


class SimulationReset(RuntimeError):
    """The simulator reset its state after an instability; the case cannot be scored (recorded as an error)."""


class GripSlow(Exception):
    """T011 phase 3: a fast chain stopped on a weak grip. rest: the pieces still to run; phase: where it stopped;
    stop_s: how long the controlled stop took."""

    def __init__(self, rest, phase, stop_s):
        super().__init__(f"weak grip during {phase}")
        self.rest, self.phase, self.stop_s = rest, phase, stop_s


class Executor:
    """Runs planned motion in 1 ms steps with the supervisor's monitors attached."""

    def __init__(self, cell, watch, d, sup, supervised):
        self.cell, self.watch, self.d, self.sup, self.supervised = cell, watch, d, sup, supervised
        self.hold_cap = None          # cap diameter (mm) while a tube should be held
        self.lowering = False
        self.lower_ok = True
        self.next_hold = 0.0
        self.tripped = []             # (gate, phase) of every trip, supervised or not
        self.q_ref = None             # last commanded arm configuration (T011: a fast chain starts from it)
        self.lead = None              # T011: servo lead per arm joint (kv / kp), from the robot's actuator model
        self.kp = None                # T011: servo stiffness per arm joint
        self.on_phase_start = []      # T011: each is called with the phase name when a fast chain enters a phase
        self.trace = None             # T011 development: dict of signal extremes (effort while lowering, hold gap)
        self.weak_grip = False        # D40: the grip monitor found a weak grip during this transfer
        self.in_fast = False          # T011: a fast chain is running (it stops on a weak grip itself)
        self.on_step = []             # T032 (D64): each is called with data after every physics step (the live
                                      # cameras: sim/camera_stream.CameraStream.poll); empty by default

    def step(self, n=1):
        c, d = self.cell, self.d
        for _ in range(n):
            c.step(d, c.model.opt.timestep, self.watch)
            if d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
                # MuJoCo found a non-finite or huge acceleration and reset the whole state (T013b development:
                # a tube jammed between the pads and its seat). Every later number would be wrong: stop the case.
                raise SimulationReset(f"MuJoCo reset the simulation (bad acceleration, dof "
                                      f"{d.warning[mujoco.mjtWarning.mjWARN_BADQACC].lastinfo}) during {self.watch.phase}")
            for hook in self.on_step:
                hook(d)
            if GRIP_FORCE_CHECK:
                if self.hold_cap is None:
                    self.sup.grip_ref = None
                elif not self.sup.grip_step(d.actuator_force[c.grip_act], d.time, self.watch.phase):
                    self.weak_grip = True
                    if ("grip", self.watch.phase) not in self.tripped:
                        self.tripped.append(("grip", self.watch.phase))
                    if GRIP_PUT_BACK and self.supervised and not self.in_fast and self.watch.phase == "lift":
                        raise Halt("grip")
            if self.hold_cap is not None and d.time >= self.next_hold:
                self.next_hold = d.time + HOLD_PERIOD_S
                if self.trace is not None:
                    self._trace_gap()
                if not self.sup.hold(arm_q(c, d), grip_q(c, d), self.hold_cap, d.time, self.watch.phase):
                    self._trip("hold")
            if self.lowering and self.lower_ok:
                if self.trace is not None:
                    self._trace_effort()
                if not self.sup.lower_step(d.actuator_force[c.arm_act], d.time):
                    self.lower_ok = False
                    self._trip("lower")

    def _trip(self, gate):
        if (gate, self.watch.phase) not in self.tripped:
            self.tripped.append((gate, self.watch.phase))
        if gate == "hold":
            self.hold_cap = None      # report a lost tube once
        if self.supervised:
            raise Halt(gate)

    def seconds(self, s):
        self.step(max(1, int(round(s / self.cell.model.opt.timestep))))

    def run(self, path, v_max, phase, timing):
        c, d = self.cell, self.d
        self.in_fast = False
        self.watch.phase = phase
        t0, q_prev = d.time, arm_q(c, d)
        for q in path:
            d.ctrl[c.arm_act] = q
            self.seconds(waypoint_seconds(q_prev, q, v_max, c.model.opt.timestep))
            q_prev = q
        self.q_ref = path[-1]
        waited = 0.0
        while np.max(np.abs(arm_q(c, d) - path[-1])) > TOL[phase] and waited < WAIT_MAX_S:
            self.seconds(0.005)
            waited += 0.005
        timing[phase] = {"s": round(d.time - t0, 3), "wait_s": round(waited, 3)}

    def run_fast(self, pieces, timing, settle, check=None, slow_on_weak_grip=False):
        """T011: run a chain of planned paths as one smooth trajectory.
        pieces: dicts with path, phase, kind ("joint" or "cartesian"), v (rad/s or pinch m/s), a (rad/s^2 or
        m/s^2), and optionally lowering (the effort check is on from this piece) and join: how the piece follows
        the one before it:
          "zone"   (default) same profile: the speed changes along the line without stopping (a corner, if any,
                   is taken at the near-stop speed that arm_control.FAST_CORNER_JUMP allows);
          "stop"   the arm comes to rest before this piece starts (no convergence wait);
          "blend"  the corner is rounded: this piece starts while the previous one is still slowing down
                   (the two motions overlap and add). The rounded reference is collision-checked with the
                   planner at every FAST_BLEND_CHECK_S; on a hit the overlap is halved, up to 3 times, then 0.
        check: (grip_q, ignore) for the planner's collision check of rounded corners.
        The command is the reference plus the servo lead times its velocity plus (FAST_ACCEL_FF) the arm's inertia
        times its acceleration over the servo stiffness. The chain ends at rest; settle: then wait for convergence
        to the smaller of TOL of the last phase and FAST_SETTLE_TOL (only at the cap and in the slot). Every monitor
        runs each millisecond, as in run().
        slow_on_weak_grip (T011 phase 3): when the grip monitor finds a weak grip (D40) during the chain, or found
        one before it, the chain comes to a controlled stop along its path, decelerating at the planned
        acceleration limit, and GripSlow is raised with the pieces still to run (from the next waypoint on): the
        caller runs them at the speeds and convergence waits of the switch-off execution."""
        c, d, p = self.cell, self.d, self.cell.planner
        if self.lead is None:
            self.lead = arm_control.servo_lead(c.model, c.arm_act)
            self.kp = arm_control.servo_gain(c.model, c.arm_act)
            self.qdd_full = np.zeros(c.model.nv)
            self.m_qdd = np.zeros(c.model.nv)
        q_now = arm_q(c, d)
        q0 = self.q_ref if (self.q_ref is not None and np.max(np.abs(q_now - self.q_ref)) < 0.05) else q_now
        # strokes: runs of pieces joined by "zone", each one profile from rest to rest
        strokes, start = [], np.asarray(q0, float)
        for k, pc in enumerate(pieces):
            join = pc.get("join", "zone")
            if k == 0 or join != "zone":
                strokes.append({"q0": start, "wps": [], "v": [], "a": [], "ends": [], "pieces": [], "first": [],
                                "blend": k > 0 and join == "blend"})
            st = strokes[-1]
            path = pc["path"]
            if pc["kind"] == "cartesian":     # pinch limits to joint max-norm limits, per segment
                end_xyz = p._place(path[-1]).site_xpos[p.site].copy()     # _place reuses one MjData: copy
                h = float(np.linalg.norm(end_xyz - p._place(start).site_xpos[p.site]))
                h = max(h / len(path), 1e-6)
            prev = start
            st["first"].append(len(st["wps"]))
            for q in path:
                L = float(np.max(np.abs(np.asarray(q) - prev)))
                scale = L / h if pc["kind"] == "cartesian" else 1.0
                st["wps"].append(q)
                st["v"].append(pc["v"] * scale)
                st["a"].append(pc["a"] * scale)
                prev = np.asarray(q)
            st["ends"].append(len(st["wps"]) - 1)
            st["pieces"].append(k)
            start = np.asarray(path[-1], float)
        for st in strokes:
            prof = arm_control.Profile(st["q0"], st["wps"], st["v"], st["a"])
            st["prof"] = prof
            st["piece_t"] = [0.0] + [float(prof.t[prof.wp_node[i]]) for i in st["ends"][:-1]]   # piece starts
            vmax = float(np.max(prof.vn)) if len(prof.vn) else 0.0
            fast = np.nonzero(prof.vn >= 0.98 * vmax)[0] if vmax > 0 else np.array([0])
            st["t_acc"], st["t_dec"] = float(prof.t[fast[0]]), prof.duration - float(prof.t[fast[-1]])
        # stroke start times, with checked overlaps at "blend" joins
        blends = []
        strokes[0]["T"] = 0.0
        for i in range(1, len(strokes)):
            a, b = strokes[i - 1], strokes[i]
            o = min(a["t_dec"], b["t_acc"]) if b["blend"] else 0.0
            tries = 0
            while o > 0 and check is not None and not self._blend_clear(a, b, o, check):
                o, tries = (o / 2 if tries < 3 else 0.0), tries + 1
            b["T"] = a["T"] + a["prof"].duration - o
            if b["blend"]:
                blends.append(round(o, 3))
        duration = max(st["T"] + st["prof"].duration for st in strokes)
        starts = sorted((st["T"] + st["piece_t"][j], k) for st in strokes for j, k in enumerate(st["pieces"]))
        dt = c.model.opt.timestep
        t0, spent = d.time, {}

        def enter(k):
            pc = pieces[k]
            self.watch.phase = pc["phase"]
            if pc.get("lowering") and not self.lowering:
                self.sup.reset_lower()
                self.lowering, self.lower_ok = True, True
            for hook in list(self.on_phase_start):
                hook(pc["phase"])
        slow_on_weak_grip = slow_on_weak_grip and self.supervised     # a the checks response: only with the supervisor on
        if slow_on_weak_grip and self.weak_grip:     # weak before the chain: none of it runs fast
            raise GripSlow(list(pieces), pieces[0]["phase"], 0.0)
        nxt, cur, k_start = 1, starts[0][1], d.time
        self.in_fast = True
        enter(cur)
        n_steps, i, t = int(math.ceil(duration / dt - 1e-9)), 0, 0.0
        rate, stop = 1.0, None          # controlled stop: the reference's time runs at this rate, falling to 0
        while True:
            if stop is None:
                if i >= n_steps:
                    break
                i += 1
                t = min(i * dt, duration)
            else:
                if rate <= 0.0 or t >= duration:
                    break
                _, qd_ref, _ = self._blended(strokes, t)
                a_stop = min(self._acc_limit(strokes, t), arm_control.FAST_GRIP_STOP_A)
                r1 = max(rate - a_stop / max(float(np.max(np.abs(qd_ref))), 1e-6) * dt, 0.0)
                alpha = (rate - r1) / dt
                t = min(t + 0.5 * (rate + r1) * dt, duration)
                rate = r1
            while nxt < len(starts) and t > starts[nxt][0] + 1e-12:
                spent[pieces[cur]["phase"]] = spent.get(pieces[cur]["phase"], 0.0) + d.time - k_start
                cur, k_start = starts[nxt][1], d.time
                nxt += 1
                enter(cur)
            q, qd, qdd = self._blended(strokes, t)
            if stop is not None:          # time scaling: velocity times the rate, the slowing adds -qd alpha
                qdd = qdd * rate * rate - qd * alpha
                qd = qd * rate
            cmd = q + self.lead * qd
            if arm_control.FAST_ACCEL_FF and np.any(qdd):
                self.qdd_full[c.ik.dadr] = qdd                   # M qdd from the arm's joint state (qM of the
                mujoco.mj_mulM(c.model, d, self.m_qdd, self.qdd_full)   # last step), arm block only
                cmd = cmd + self.m_qdd[c.ik.dadr] / self.kp
            d.ctrl[c.arm_act] = cmd
            self.step(1)
            if stop is None and slow_on_weak_grip and self.weak_grip:
                stop = {"phase": pieces[cur]["phase"], "t": d.time}
        if stop is not None and t < duration:
            spent[pieces[cur]["phase"]] = spent.get(pieces[cur]["phase"], 0.0) + d.time - k_start
            self.q_ref = np.asarray(self._blended(strokes, t)[0], float)
            d.ctrl[c.arm_act] = self.q_ref
            for ph, sec in spent.items():
                timing[ph] = {"s": round(sec, 3), "wait_s": 0.0, "fast": True}
            timing.setdefault("_chains", []).append({"phases": [pc["phase"] for pc in pieces],
                                                     "s": round(d.time - t0, 3), "move_s": round(d.time - t0, 3),
                                                     "wait_s": 0.0, "blend_overlap_s": blends,
                                                     "grip_slow_stop_s": round(d.time - stop["t"], 3)})
            self.in_fast = False
            raise GripSlow(self._rest(strokes, pieces, cur, t), stop["phase"], round(d.time - stop["t"], 3))
        while nxt < len(starts):              # pieces of zero length at the end
            spent[pieces[cur]["phase"]] = spent.get(pieces[cur]["phase"], 0.0) + d.time - k_start
            cur, k_start = starts[nxt][1], d.time
            nxt += 1
            enter(cur)
        self.in_fast = False
        self.q_ref = np.asarray(strokes[-1]["prof"].pts[-1], float)
        d.ctrl[c.arm_act] = self.q_ref
        phase = pieces[-1]["phase"]
        waited = 0.0
        if settle:
            tol = min(TOL[phase], arm_control.FAST_SETTLE_TOL)
            while np.max(np.abs(arm_q(c, d) - self.q_ref)) > tol and waited < WAIT_MAX_S:
                self.seconds(0.005)
                waited += 0.005
        spent[phase] = spent.get(phase, 0.0) + d.time - k_start
        for ph, sec in spent.items():
            timing[ph] = {"s": round(sec, 3), "wait_s": round(waited if ph == phase else 0.0, 3), "fast": True}
        timing.setdefault("_chains", []).append({"phases": [pc["phase"] for pc in pieces],
                                                 "s": round(d.time - t0, 3), "move_s": round(duration, 3),
                                                 "wait_s": round(waited, 3), "blend_overlap_s": blends})

    @staticmethod
    def _acc_limit(strokes, t):
        """The smallest planned acceleration limit (joint max-norm) of the strokes moving at time t."""
        lim = []
        for st in strokes:
            prof, tl = st["prof"], t - st["T"]
            if len(prof.dt) and 0.0 <= tl < prof.duration:
                lim.append(float(prof.acc[min(int(np.searchsorted(prof.t, tl, side="right")) - 1, len(prof.dt) - 1)]))
        return min(lim) if lim else arm_control.FAST_A_DOWN

    @staticmethod
    def _rest(strokes, pieces, cur, t):
        """The pieces still to run after a stop at time t in piece cur: cur from its next waypoint on, then the rest."""
        st = next(s for s in strokes if cur in s["pieces"])
        j0 = st["pieces"].index(cur)
        first, end, prof = st["first"][j0], st["ends"][j0], st["prof"]
        node = int(np.searchsorted(prof.t, t - st["T"], side="right")) - 1
        ahead = [j for j in range(first, end + 1) if prof.wp_node[j] > node]
        rest = [dict(pieces[cur], path=pieces[cur]["path"][ahead[0] - first:])] if ahead else []
        return rest + list(pieces[cur + 1:])

    @staticmethod
    def _blended(strokes, t):
        """Reference at time t: the first stroke's position plus every started stroke's displacement."""
        q = None
        for st in strokes:
            tau = t - st["T"]
            if q is None:
                q, qd, qdd = (x.copy() for x in st["prof"].at(max(tau, 0.0)))
                continue
            if tau <= 0:
                break
            qs, qds, qdds = st["prof"].at(tau)
            q += qs - st["q0"]
            qd += qds
            qdd += qdds
        return q, qd, qdd

    def _blend_clear(self, a, b, o, check):
        """Planner check of the rounded corner between strokes a and b with overlap o (seconds)."""
        p = self.cell.planner
        grip, ignore = check
        sub = [dict(a, T=0.0), dict(b, T=a["prof"].duration - o)]
        t, t_end = a["prof"].duration - o, a["prof"].duration
        while t <= t_end + 1e-9:
            q, _, _ = self._blended(sub, t)
            if not p.in_family(q) or p.collisions(q, grip, ignore):
                return False
            t += arm_control.FAST_BLEND_CHECK_S
        return True

    def _trace_gap(self):
        c, d = self.cell, self.d
        g = self.sup.finger_gap_mm(arm_q(c, d), grip_q(c, d)) - self.hold_cap
        rec = self.trace.setdefault("hold_gap_minus_cap_mm", {}).setdefault(self.watch.phase, [g, g])
        rec[0], rec[1] = min(rec[0], g), max(rec[1], g)

    def _trace_effort(self):
        c, d = self.cell, self.d
        from gates import EFFORT_JOINTS
        e = float(np.max(np.abs(d.actuator_force[c.arm_act][list(EFFORT_JOINTS)])))
        rec = self.trace.setdefault("peak_effort_nm", {})
        rec[self.watch.phase] = max(rec.get(self.watch.phase, 0.0), e)
        from gates import EFFORT_NM          # longest run of milliseconds above the threshold (trips at EFFORT_MS)
        self.trace["_run"] = self.trace.get("_run", 0) + 1 if e > EFFORT_NM else 0
        runs = self.trace.setdefault("effort_over_threshold_ms", {})
        runs[self.watch.phase] = max(runs.get(self.watch.phase, 0), self.trace["_run"])

    def grip(self, start, end, ramp_s, hold_s, phase, timing):
        c, d = self.cell, self.d
        self.watch.phase = phase
        t0, n = d.time, max(1, int(round(ramp_s / 0.02)))
        for k in range(1, n + 1):
            d.ctrl[c.grip_act] = start + (end - start) * k / n
            self.seconds(ramp_s / n)
        self.seconds(hold_s)
        timing[phase] = {"s": round(d.time - t0, 3)}


def retreat(cell, ex, timing, ignore=()):
    """Straight up from wherever the arm is to TRANSIT_Z, unsupervised, as the safe response."""
    c, d, p = cell, ex.d, cell.planner
    ex.hold_cap, ex.lowering = None, False
    q_now = arm_q(c, d)
    pos = p._place(q_now).site_xpos[p.site].copy()
    # T011 (ALIGN_CARRY): the hand may hold another rack diagonal angle (the other diagonal, or a half turn): keep it
    rot = tr.down(tr.hand_yaw(p, q_now)) if tr.ALIGN_CARRY else tr.down()
    try:
        path = p.cartesian_path(pos, [pos[0], pos[1], tr.TRANSIT_Z], rot, q_now, tr.FINE_STEP,
                                grip_q(c, d), ignore)
    except PlanError as exc:
        timing["retreat"] = {"error": str(exc)[:160]}
        return q_now
    ex.run(path, cart_v(path, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
    return path[-1]


def transfer(cell, ex, src, dst, slot, q_from, fault=None):
    """One transfer with the supervisor attached. Returns (outcome dict, arm configuration at the end)."""
    c, d, p, sup, watch = cell, ex.d, cell.planner, ex.sup, ex.watch
    rt = cfg.RACKS[src][0]
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    body = c.tube_body[name]
    cap_mm = rt.tube.cap_od * 1000
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq_open = c.open_grip[rt.tube.name]
    watch.reset(body)
    others = {n: c.tube_pos(d, n) for n in c.tube_body if n != name}
    t_start, timing, halted = d.time, {}, None
    d.ctrl[c.grip_act] = open_ctrl
    saved_friction = None
    q_end = q_from
    try:
        pick = tr.plan_pick(p, body, src, slot, q_from, gq_open)
        ex.run(pick["transit"], V_TRANSIT, "transit", timing)
        ex.run(pick["approach"], cart_v(pick["approach"], tr.APPROACH_STEP, SPEED["approach"]), "approach", timing)
        ex.run(pick["descend"], cart_v(pick["descend"], tr.FINE_STEP, SPEED["descend"]), "descend", timing)
        ex.grip(open_ctrl, 255.0, CLOSE_RAMP_S, CLOSE_HOLD_S, "close", timing)
        if not sup.grasp(arm_q(c, d), grip_q(c, d), cap_mm, d.time):
            ex.tripped.append(("grasp", "close"))
            if ex.supervised:
                ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
                p.set_body_pos(body, [9.0, 9.0, -1.0])      # task log: this slot is empty
                q_end = retreat(c, ex, timing, {body})
                halted = "grasp: skipped slot"
                raise Halt("grasp")
        if fault == "slip":                                  # injected after the grasp gate
            saved_friction = c.model.geom_friction[:, 0].copy()
            for g in range(c.model.ngeom):
                if c.model.geom_bodyid[g] == body or c.model.geom_bodyid[g] in c.gripper_bodies:
                    c.model.geom_friction[g, 0] = 0.0
        q_grasp = pick["descend"][-1]
        p.attach(body, q_grasp)
        watch.carrying = True
        ex.hold_cap, ex.next_hold = cap_mm, d.time
        lift = tr.plan_lift(p, src, slot, q_grasp, grip_q(c, d))
        ex.run(lift, cart_v(lift, tr.FINE_STEP, SPEED["lift"]), "lift", timing)
        place = tr.plan_place(p, dst, slot, lift[-1], grip_q(c, d))
        ex.run(place["transit"], V_TRANSIT, "place_transit", timing)
        sup.reset_lower()
        ex.lowering, ex.lower_ok = True, True       # effort monitor on for both downward phases
        ex.run(place["approach"], cart_v(place["approach"], tr.APPROACH_STEP, SPEED["place_approach"]),
               "place_approach", timing)
        ex.run(place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
        ex.lowering = False
        if not sup.release(arm_q(c, d), grip_q(c, d), cap_mm, d.time, ex.lower_ok) and ex.supervised:
            raise Halt("release")
        ex.hold_cap = None
        ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
        watch.carrying = False
        _, seat = tr.slot_pose(dst, slot)
        if p.attached is not None:
            p.detach(seat)
        retract = tr.plan_retract(p, body, dst, slot, place["lower"][-1], gq_open)
        ex.run(retract, cart_v(retract, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
        q_end = retract[-1]
    except Halt as h:
        if halted is None:
            halted = f"{h.gate}: halted"
            ex.lowering = False
            q_end = retreat(c, ex, timing, {body})
    finally:
        if saved_friction is not None:
            c.model.geom_friction[:, 0] = saved_friction
    watch.phase = "settle"
    ex.seconds(SETTLE_AFTER_S)

    pos = c.tube_pos(d, name)
    _, seat = tr.slot_pose(dst, slot)
    xy_err = float(np.linalg.norm(pos[:2] - seat[:2])) * 1000
    z_err = float(pos[2] - seat[2]) * 1000
    tilt = c.tube_tilt_deg(d, name)
    moves = {n: float(np.linalg.norm(c.tube_pos(d, n) - q)) * 1000 for n, q in others.items()}
    worst = max(moves, key=moves.get)
    seated = xy_err <= SEAT_XY_MM and abs(z_err) <= SEAT_Z_MM and tilt <= SEAT_TILT_DEG
    out = {"tube": name, "to": f"{dst} {list(slot)}", "fault": fault, "supervised": ex.supervised,
           "gates_tripped": [list(t) for t in ex.tripped], "halted": halted, "seated": bool(seated),
           "seat_xy_err_mm": round(xy_err, 2), "seat_z_err_mm": round(z_err, 2), "tilt_deg": round(tilt, 2),
           "tube_final_pos_m": np.round(pos, 4).tolist(),
           "max_neighbour_move_mm": round(moves[worst], 2), "worst_neighbour": worst if moves[worst] >= 0.01 else None,
           "robot_contact_steps": watch.robot_steps, "robot_contact_steps_by_phase": watch.by_phase,
           "carried_contact_steps_by_phase": watch.carried_by_phase,
           "cycle_s": round(d.time - t_start, 3), "timing": timing}
    out["success"] = bool(seated and moves[worst] <= NEIGHBOUR_MOVE_MM and watch.robot_steps == 0
                          and not ex.tripped)
    return out, q_end


def new_episode(cell, supervised):
    m = cell.model
    d = mujoco.MjData(m)
    cell.set_arm(d, cfg.HOME, 0.0, teleport=True)
    p = cell.planner
    p.world, p.attached = p.pm.qpos0.copy(), None
    sup = Supervisor(m, cell.ik.qadr, p.grip_qadr,
                     (m.geom("gripper/left_pad1").id, m.geom("gripper/right_pad1").id),
                     cell.pinch, cfg.PAD_THICKNESS)
    watch = Watch(cell)
    watch.reset(None)
    return d, sup, watch, Executor(cell, watch, d, sup, supervised)


def check_clean(cell, limit):
    d, sup, watch, ex = new_episode(cell, supervised=True)
    watch.phase = "start"
    ex.seconds(0.5)
    q, log = np.array(cfg.HOME, float), []
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                if limit is not None and len(log) >= limit:
                    break
                ex.tripped = []
                started = time.perf_counter()
                try:
                    res, q = transfer(cell, ex, src, dst, (i, j), q)
                except PlanError as exc:
                    log.append({"tube": f"tube_{src}_{i}_{j}", "success": False, "error": f"PlanError: {exc}"})
                    break
                res["wall_s"] = round(time.perf_counter() - started, 2)
                log.append(res)
                print(f"  clean {res['tube']}: {'ok' if res['success'] else 'FAIL'} gates tripped "
                      f"{res['gates_tripped'] or 'none'}, cycle {res['cycle_s']} s", flush=True)
                if res["halted"]:
                    break
    grasp_gaps = [e["gap_mm"] for e in sup.events if e["gate"] == "grasp"]
    cycles = [r["cycle_s"] for r in log if "cycle_s" in r]
    return {"attempted": len(log), "succeeded": sum(r["success"] for r in log),
            "false_alarms": sum(bool(r.get("gates_tripped")) for r in log),
            "grasp_gap_mm": {"min": min(grasp_gaps), "max": max(grasp_gaps)} if grasp_gaps else None,
            "cycle_s": {"mean": round(float(np.mean(cycles)), 3), "min": min(cycles), "max": max(cycles)}
            if cycles else None,
            "supervisor_events": sup.events[:200], "transfers": log}


def check_fault(cell, fault, src, dst, slot, blocker, supervised):
    d, sup, watch, ex = new_episode(cell, supervised)
    m = cell.model
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    if fault == "missing":                         # move the tube off the table, out of reach
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
        d.qpos[a:a + 7] = [-0.70, 0.70, 0.0, 1, 0, 0, 0]
    if fault == "blocked":
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[blocker]]]
        _, seat = tr.slot_pose(dst, slot)
        d.qpos[a:a + 7] = [*seat, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    watch.phase = "start"
    ex.seconds(0.5)
    res, _ = transfer(cell, ex, src, dst, slot, np.array(cfg.HOME, float), fault)
    if blocker:
        _, seat = tr.slot_pose(dst, slot)
        bpos = cell.tube_pos(d, blocker)
        res["blocker_move_mm"] = round(float(np.linalg.norm(bpos - seat)) * 1000, 2)
        res["blocker_tilt_deg"] = round(cell.tube_tilt_deg(d, blocker), 2)
    res["expected_phase"] = sorted(EXPECTED_PHASE[fault])
    res["first_trip"] = list(res["gates_tripped"][0]) if res["gates_tripped"] else None
    res["detected_in_expected_phase"] = bool(res["first_trip"] and res["first_trip"][1] in EXPECTED_PHASE[fault])
    res["supervisor_events"] = sup.events
    return res


def check_faults(cell):
    out = []
    for fault, src, dst, slot, blocker in FAULT_CASES:
        for supervised in (True, False):
            r = check_fault(cell, fault, src, dst, slot, blocker, supervised)
            out.append(r)
            print(f"  {fault:8s} {src} {'supervised  ' if supervised else 'unsupervised'}: first trip "
                  f"{r['first_trip']}, halted {r['halted']}, tube at {r['tube_final_pos_m']}, "
                  f"seated {r['seated']}, neighbour move {r['max_neighbour_move_mm']} mm", flush=True)
    sup = [r for r in out if r["supervised"]]
    uns = [r for r in out if not r["supervised"]]
    return {"supervised_detected_in_expected_phase": sum(r["detected_in_expected_phase"] for r in sup),
            "supervised_cases": len(sup),
            "unsupervised_would_have_tripped": sum(r["detected_in_expected_phase"] for r in uns),
            "cases": out}


def main():
    args = sys.argv[1:]
    limit = None
    if "--clean-limit" in args:
        k = args.index("--clean-limit")
        limit = int(args[k + 1])
        del args[k:k + 2]
    if len(args) != 1:
        sys.exit("usage: t005_gates_check.py <run directory> [--clean-limit N]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results, holder = {}, {}

    def setup():
        import gates
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        holder["cell"] = cell
        return {"thresholds": {"gap_low_mm": gates.GAP_LOW_MM, "gap_high_mm": gates.GAP_HIGH_MM,
                               "hold_period_s": gates.HOLD_PERIOD_S, "effort_nm": gates.EFFORT_NM,
                               "effort_ms": gates.EFFORT_MS, "effort_joints": list(gates.EFFORT_JOINTS)},
                "faults": [list(f[:4]) + [f[4]] for f in FAULT_CASES],
                "expected_phase": {k: sorted(v) for k, v in EXPECTED_PHASE.items()},
                "clean_limit": limit}

    record(results, "setup", setup)
    cell = holder.get("cell")
    if cell is not None:
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        record(results, "open_grip", lambda: measure_open_grip(cell))
        record(results, "clean", lambda: check_clean(cell, limit))
        record(results, "faults", lambda: check_faults(cell))
    (out / "gates_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    cl = results.get("clean", {}).get("value") or {}
    fa = results.get("faults", {}).get("value") or {}
    total = limit if limit is not None else 36
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; clean transfers succeeded: "
          f"{cl.get('succeeded', 0)}/{total}, false alarms: {cl.get('false_alarms', 'n/a')}; "
          f"faults detected in the expected phase (supervised): {fa.get('supervised_detected_in_expected_phase', 0)}/"
          f"{len(FAULT_CASES)}" + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
