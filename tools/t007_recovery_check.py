"""T007 recovery check: the earlier supervisor's V0.1 core with recovery and command correction, on tubes.

Usage: .venv/bin/python tools/t007_recovery_check.py <run directory> [--clean-limit N]
(--clean-limit is for development only; the task runs all 36 clean transfers.)
Every check records "ok" or its exact error in recovery_check.json; nothing raises.

New since T006 (supervisor/recovery.py, decisions D19 to D22):
  job start   from the park pose, the overhead camera measures every rack's offset; offsets
              beyond a 1.5 mm deadband are corrected in every slot pose (command correction).
  missing     source slot empty at pre_pick: skip it and go on.
  slip, lift  hold trip low over the source slot with nothing left in the fingers (the tube dropped
              back): open, retract, look from the park pose, regrasp once at the measured cap.
  otherwise   any other hold trip (in the carry, or the tube still held by its body): stop,
              keep the fingers closed, call the operator.
  blocked     destination occupied at pre_place: place in the first free spare-rack slot.
Faults (labelled, injected by this harness only):
  missing     the source tube is removed before the job.
  slip_lift   tube and finger-pad friction 0 for 0.4 s from the start of the lift, then restored.
  slip_carry  the same window from the start of the carry to the destination.
  blocked     another tube is placed in the destination slot.
  shifted     a rack (and its tubes) is moved a few millimetres from its nominal position;
              run twice: with command correction and without it.
Simulator ground truth is used only to inject faults and to score.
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
import fusion  # noqa: E402
import guard  # noqa: E402
import recovery  # noqa: E402
import vision  # noqa: E402
import agent_id  # noqa: E402
import arm_control  # noqa: E402
from arm_control import V_TRANSIT  # noqa: E402
from cell import slot_xy  # noqa: E402
from memory import Memory  # noqa: E402
from planner import PlanError, Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration, ctrl_for_gap, record  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, arm_q, grip_q, measure_open_grip  # noqa: E402
from t004_transfer_check import (NEIGHBOUR_MOVE_MM, PAIRS, SEAT_TILT_DEG, SEAT_XY_MM, SEAT_Z_MM,  # noqa: E402
                                 SPEED, cart_v)
from t005_gates_check import (CLOSE_HOLD_S, CLOSE_RAMP_S, OPEN_HOLD_S, OPEN_RAMP_S, SETTLE_AFTER_S,  # noqa: E402
                              GripSlow, Halt, new_episode, retreat)
import transfer as tr  # noqa: E402
import t005_gates_check as t5  # noqa: E402

FAULT_CASES = (  # (name, fault, source, destination, slot, extra)
    ("missing_15", "missing", "r15_src", "r15_dst", (1, 2), None),
    ("missing_50", "missing", "r50_src", "r50_dst", (1, 1), None),
    ("slip_lift_15", "slip_lift", "r15_src", "r15_dst", (1, 2), None),
    ("slip_lift_50", "slip_lift", "r50_src", "r50_dst", (1, 1), None),
    ("slip_short_50", "slip_short", "r50_src", "r50_dst", (1, 1), None),
    ("slip_carry_15", "slip_carry", "r15_src", "r15_dst", (1, 2), None),
    ("slip_carry_50", "slip_carry", "r50_src", "r50_dst", (1, 1), None),
    ("blocked_15", "blocked", "r15_src", "r15_dst", (1, 2), "tube_r15_src_3_5"),
    ("blocked_50", "blocked", "r50_src", "r50_dst", (1, 1), "tube_r50_src_2_3"),
    ("shifted_dst_15", "shifted", "r15_src", "r15_dst", (1, 2), ("r15_dst", (0.004, -0.003))),
    ("shifted_src_50", "shifted", "r50_src", "r50_dst", (1, 1), ("r50_src", (-0.003, 0.004))),
)
# Expected outcome of each case, fixed before the run (from the development checks, D21).
# None: reported, not scored (a known blind spot).
EXPECTED = {
    "missing_15": "skipped: source empty", "missing_50": "skipped: source empty",
    "slip_lift_15": "operator called",       # the cap pops up through the pads; the tube stays held by its body
    "slip_lift_50": "placed after put_back and regrasp",
    "slip_short_50": None,                   # a 0.15 s slip: the tube slides about 10 mm without tripping the hold check
    "slip_carry_15": "operator called", "slip_carry_50": "operator called",
    "blocked_15": "placed in spare slot", "blocked_50": "placed in spare slot",
    "shifted_dst_15": "placed with correction", "shifted_src_50": "placed with correction",
}
# T008b: the first grasp aims at the cap centre the source check measured (tube play in the hole is up to
# 1 mm; a parallel gripper centres the cap only across its fingers, so the rest became placement error).
AIM_AT_MEASURED_CAP = True
AIM_MAX_MM = 3.0     # larger measured offsets are not trusted for aiming (a leaning tube is regrasped instead)
RESEAT_AIM_MAX_MM = None  # T013b: a re-seat aims at the measured cap up to this offset (None: AIM_MAX_MM). A re-seated
                          # tube may lean a few degrees after hanging by its cap; its cap then measures 2-5 mm off,
                          # and an unaimed grasp left 3 of them tilted in T013.
BELIEF_WALL_GAP_M = 0.0002   # the held tube's believed position stays this far inside its hole's play
CARRY_LOW = False            # T013: rescue a tube held by its body by carrying it on and placing it lower
CARRY_LOW_WAIT_S = 0.6       # hold still first, so a swinging tube settles and the grip is re-checked
CARRY_LOW_SPEED = 0.35       # fraction of the normal transit and approach speeds while the tube hangs by its cap
CARRY_LOW_PAUSE_S = 0.4
CARRY_LOW_EXTRA_M = 0.003      # lower this much further than the hang estimate, so the base reaches the seat
CARRY_LOW_OPEN_M = 0.032     # release gap: the pads sit under the cap rim and must clear it on the way up
CARRY_LOW_FREE_M = 0.001     # first open to the body diameter plus this: frees the body, the pads stay under the cap
CARRY_LOW_SINK_M = 0.003     # then move the hand down this much, so the pads leave the cap before they open wide
SLIP_FRICTION_SCALE = 0.0    # slip fault: tube and pad friction times this during the window (0: the severe slip of
                             # T005-T013; a study may set a partial slip per case, D38)
SINK_FORCE_CHECK = False     # T013b: the sink runs with the lowering force check, and stops on resistance
SINK_SPEED = 0.005           # m/s, the sink's pinch speed with the force check (slow, so the check stops it in time)
# T022 (V2, D52). Off by default: the final version (T011, T016) runs without them.
V2_TILT = False      # a grip alarm in the carry (or, as the backup, a tripped lowering check) leads to the tilt check:
                     # the show pose, the camera's measurement of the tube's axis, then a wrist correction, a set-down
                     # and a new grasp (into a free spare slot; with V2_BLOCKED_STOP, D59, into the tube's own source
                     # slot), or the operator (recovery.tilt_action)
V2_RELOOK = False    # a pre_pick look that cannot see the source slot is taken again from the park pose (T017)
V2_RACK = False      # D53: each pre_pick and pre_place look also checks that the rack's grid is where the controller
                     # believes it is; a moved rack is found again over the whole table (vision.find_rack)
V2_BLOCKED_STOP = False   # D59 (amended): no tube is ever placed outside its planned slot. Destination Not Empty
                          # (internal fault key "blocked"), and every other route that went to the spare rack, returns
                          # the held tube to its own source slot and checks it is seated there: then the operator is
                          # notified and the job goes on, or, if not confirmed seated, the operator is called (stop).
                          # The tilt set-down uses the tube's own source slot instead of a spare slot
AGENT_ID = False     # T024 (D57, D61): the AI agent for object identification, with marked racks (sim cell_config.RACK_MARK).
                     # It reads each relocated rack's A1 mark, which settles the half turn the contents check leaves open
                     # (relocate); a read that disagrees with the contents stops the job. Everything else it finds is
                     # reported (looks at AGENT_LOOKS), never acted on. Off: version 2 runs exactly as before.
AGENT_LOOKS = ("job_start", "final")
TILT_CARRY_PHASES = ("place_transit", "place_approach")   # grip alarms here lead to the tilt check
TILT_SAFE_Z = 0.40   # m, the pinch rises straight to this height before the tilt check moves
TILT_UP_V = 0.10     # m/s, that rise
TILT_TURN_V = 0.8    # rad/s, joint speed limit of the show turns
SHOW_SETTLE_S = 0.3  # s, still in the show pose before the camera frame


def pad_top_above_pinch(cell, d):
    """Height of the finger pads' top above the pinch, from the gripper's own state (no tube truth)."""
    m, s = cell.model, cell.model.site(cfg.PINCH_SITE).id
    tops = []
    for name in ("gripper/left_pad1", "gripper/left_pad2", "gripper/right_pad1", "gripper/right_pad2"):
        g = m.geom(name).id
        R = d.geom_xmat[g].reshape(3, 3)
        tops.append(d.geom_xpos[g][2] + float(np.abs(R[2, :]) @ m.geom_size[g]))
    return float(max(tops) - d.site_xpos[s][2])

SLIP_WINDOW_S = {"slip_lift": 0.4, "slip_carry": 0.4, "slip_short": 0.15}
# T011 (D26): fast nominal transfer. Off by default (studies before T011). On, the nominal pick, lift, carry, place
# and retract of transfer() run as smooth chains (Executor.run_fast, arm_control.FAST_*): the open-air moves at
# the speeds below, the moves near caps and holes at the speeds of SPEED, a convergence wait only at the cap and in
# the slot. Recovery motions (retreat, put back, carry low, park) keep the old execution and speeds.
FAST = False
FAST_EARLY_PRE_PLACE = True  # with FAST: the pre_place look is taken right after the grasp check, before the lift,
                             # so the lift runs on into the carry (D15 took it after the lift; T011 phase 2, F)
FAST_GRIP_SLOW = True        # with FAST: a weak grip (D40) stops the fast chain and the rest of the transfer (its
                             # held moves, the open and the retract) runs at the switch-off speeds and waits (T011
                             # phase 3; checkpoint grip_slow)
REPORT_ROBOT_CYCLE = False   # T011 development (--breakdown): record robot_cycle_s with the switch off too
FAST_SPEED = {"approach": arm_control.FAST_V_OPEN, "descend": SPEED["descend"], "lift": SPEED["lift"],
              "place_approach": SPEED["place_approach"], "lower": SPEED["lower"],
              "retract": arm_control.FAST_V_OPEN}


FAST_CLOSE_HOLD_S = 0.05   # s after the close ramp before the grasp check (the gap and the grip force are steady at
                           # the end of the ramp; T011 development); CLOSE_HOLD_S = 0.3 otherwise
FAST_OPEN_CLEAR_MM = 3.0   # after the open ramp, wait until the finger gap reads this much over the cap (1.5 mm each
                           # side), at most OPEN_HOLD_S; the fingers go on opening during the retract


def fast_open(ex, sup, start, end, cap_mm, timing):
    """T011: the open ramp at the usual gripper speed, then a wait only until the pads clear the cap, read from the
    finger gap (the gripper's joint encoders and kinematics, as the hold check)."""
    c, d = ex.cell, ex.d
    ex.grip(start, end, OPEN_RAMP_S, 0.0, "open", timing)
    waited = 0.0
    while sup.finger_gap_mm(arm_q(c, d), grip_q(c, d)) < cap_mm + FAST_OPEN_CLEAR_MM and waited < OPEN_HOLD_S:
        ex.seconds(0.005)
        waited += 0.005
    timing["open"] = {"s": round(timing["open"]["s"] + waited, 3), "wait_s": round(waited, 3)}


def fast_pick(ex, pick, timing, check):
    """T011: transit, approach and descent as one chain, settled at the cap. The corner from the transit into the
    approach (high above the racks) is rounded; the approach slows into the descent without stopping.
    check: (open grip, ignored bodies) for the planner's check of the rounded corner."""
    A, S = arm_control, FAST_SPEED
    ex.run_fast([{"path": pick["transit"], "phase": "transit", "kind": "joint", "v": A.FAST_V_JOINT, "a": A.FAST_A_JOINT},
                 {"path": pick["approach"], "phase": "approach", "kind": "cartesian", "v": S["approach"],
                  "a": A.FAST_A_CART, "join": "blend"},
                 {"path": pick["descend"], "phase": "descend", "kind": "cartesian", "v": S["descend"],
                  "a": A.FAST_A_CART, "join": "zone"}],
                timing, settle=True, check=check)


def fast_place(ex, place, timing, check, tube, rack):
    """T011: the carry, approach and lowering as one chain (place_pieces), settled in the slot."""
    ex.run_fast(place_pieces(ex, place, tube, rack), timing, settle=True, check=check, slow_on_weak_grip=FAST_GRIP_SLOW)
    if place.get("route"):
        timing["place_transit"]["low_route"] = True
        timing["place_transit"]["aligned"] = bool(place.get("aligned"))


def fast_lift_place(ex, lift, src, place, timing, check, tube, rack):
    """T011 (FAST_EARLY_PRE_PLACE): the lift runs on into the carry without stopping (the corner at route height
    is rounded where the planner finds it clear), then the approach and lowering, settled in the slot."""
    up = lift_pieces(ex, lift, src)
    pieces = up + place_pieces(ex, place, tube, rack)
    pieces[len(up)]["join"] = "blend"
    ex.run_fast(pieces, timing, settle=True, check=check, slow_on_weak_grip=FAST_GRIP_SLOW)
    if place.get("route"):
        timing["place_transit"]["low_route"] = True
        timing["place_transit"]["aligned"] = bool(place.get("aligned"))


def place_pieces(ex, place, tube, rack):
    """T011: the carry (straight transit, or the low route's legs and swing), the approach and the lowering as
    one chain, settled in the slot. The low route's corners (over free table, inside every rack) are rounded;
    the arm comes to rest above the slot before the approach, and the approach slows into the lowering without
    stopping. The lowering effort check is on from the approach, as in transfer().
    check: (closed grip, ignored bodies) for the planner's check of the rounded corners (the tube is attached).
    tube: "15ml" or "50ml", for the carry limits ("aligned" limits when the route turned the hand, ALIGN_CARRY).
    rack: the destination rack. The lowering keeps its speed through the hole entry, then goes at FAST_V_IN_HOLE
    once the tube's base is FAST_ENTRY_DEPTH below the rack's grid (from the planned pinch height)."""
    A, S, p = arm_control, FAST_SPEED, ex.cell.planner
    lim = "aligned" if place.get("aligned") else tube
    if place.get("route"):
        pieces = [{"path": path, "phase": "place_transit", "kind": kind,
                   "v": A.FAST_CARRY_V_JOINT[lim] if kind == "joint" else A.FAST_CARRY_V[lim],
                   "a": A.FAST_CARRY_A_JOINT[lim] if kind == "joint" else A.FAST_CARRY_A[lim],
                   "join": "blend" if i else "zone"} for i, (kind, path) in enumerate(place["route"])]
    else:
        pieces = [{"path": place["transit"], "phase": "place_transit", "kind": "joint", "v": A.FAST_CARRY_V_JOINT[lim],
                   "a": A.FAST_CARRY_A_JOINT[lim]}]
    pieces.append({"path": place["approach"], "phase": "place_approach", "kind": "cartesian", "v": S["place_approach"],
                   "a": A.FAST_A_DOWN, "lowering": True, "join": "stop"})
    rt = cfg.RACKS[rack][0]
    base_below_pinch = rt.tube.length - rt.tube.cap_h / 2
    lower, k = place["lower"], 0
    while k < len(lower) - 1 and p._place(lower[k]).site_xpos[p.site][2] - base_below_pinch > rt.grid_z - A.FAST_ENTRY_DEPTH:
        k += 1
    pieces.append({"path": lower[:k + 1], "phase": "lower", "kind": "cartesian", "v": S["lower"], "a": A.FAST_A_DOWN,
                   "lowering": True, "join": "zone"})
    if k < len(lower) - 1:
        pieces.append({"path": lower[k + 1:], "phase": "lower", "kind": "cartesian", "v": A.FAST_V_IN_HOLE,
                       "a": A.FAST_A_DOWN, "lowering": True, "join": "zone"})
    return pieces


def fast_lift(ex, lift, rack, timing):
    """T011: the lift (lift_pieces), not settled."""
    ex.run_fast(lift_pieces(ex, lift, rack), timing, settle=False, slow_on_weak_grip=FAST_GRIP_SLOW)


def slow_rest(ex, pieces, timing):
    """T011 phase 3: run the held moves left after a weak-grip stop (GripSlow) as the switch-off execution does:
    waypoint by waypoint at its speeds (SPEED, V_TRANSIT), each move ending with its convergence wait, the lowering
    effort check on from the approach."""
    for pc in pieces:
        path, phase = pc["path"], pc["phase"]
        if not len(path):
            continue
        for hook in list(ex.on_phase_start):
            hook(phase)
        if pc.get("lowering") and not ex.lowering:
            ex.sup.reset_lower()
            ex.lowering, ex.lower_ok = True, True
        if pc["kind"] == "joint":
            v = V_TRANSIT
        elif phase == "place_transit":
            v = cart_v(path, tr.APPROACH_STEP, SPEED["place_approach"])
        else:
            v = cart_v(path, tr.APPROACH_STEP if phase == "place_approach" else tr.FINE_STEP, SPEED[phase])
        one = {}
        ex.run(path, v, phase, one)
        prev = timing.get(phase, {"s": 0.0, "wait_s": 0.0})
        timing[phase] = {"s": round(prev["s"] + one[phase]["s"], 3),
                         "wait_s": round(prev["wait_s"] + one[phase]["wait_s"], 3), "grip_slow": True}


def lift_pieces(ex, lift, rack):
    """T011: the lift at the usual speed while the tube's base is in its hole (to FAST_HOLE_MARGIN above the rack's
    grid, from the planned pinch height), then faster in free air, without stopping."""
    A, p = arm_control, ex.cell.planner
    rt = cfg.RACKS[rack][0]
    base_below_pinch = rt.tube.length - rt.tube.cap_h / 2
    k = 0
    while k < len(lift) - 1 and p._place(lift[k]).site_xpos[p.site][2] - base_below_pinch < rt.grid_z + A.FAST_HOLE_MARGIN:
        k += 1
    pieces = [{"path": lift[:k + 1], "phase": "lift", "kind": "cartesian", "v": FAST_SPEED["lift"], "a": A.FAST_LIFT_A}]
    if k < len(lift) - 1:
        pieces.append({"path": lift[k + 1:], "phase": "lift", "kind": "cartesian", "v": A.FAST_LIFT_FREE_V[rt.tube.name],
                       "a": A.FAST_CARRY_A[rt.tube.name], "join": "zone"})
    return pieces


def fast_straight(ex, path, phase, timing):
    """T011: one straight move (lift or retract), not settled."""
    ex.run_fast([{"path": path, "phase": phase, "kind": "cartesian", "v": FAST_SPEED[phase],
                  "a": arm_control.FAST_LIFT_A if phase == "lift" else arm_control.FAST_A_CART}], timing, settle=False)
FOLLOW_UP = {"missing", "blocked"}   # one more normal transfer after the fault: the job goes on


class Job:
    """One supervised job: camera, memory, the guard's record and the fault clock."""

    def __init__(self, cell, correct=True, supervised=True):
        """supervised=False (T012): every check still runs and is recorded, but none acts: no stop, skip,
        reroute, correction, aim or recovery. The controller runs its nominal plan."""
        self.cell = cell
        self.supervised = supervised
        self.ignored = []          # per transfer: checks that would have acted with the supervisor on
        self.tilt_truth = []       # T022: the held tube's true pose at each tilt check (scoring and diagnosis only)
        self.d, self.sup, self.watch, self.ex = new_episode(cell, supervised)
        p = cell.planner
        p.pm.body_pos[:] = cell.nominal_body_pos           # forget any earlier job's correction
        tr.RACK_OFFSET.clear()
        if not hasattr(p, "nominal_quat"):                  # T022: and any earlier job's re-localised rack
            p.nominal_quat = p.pm.body_quat.copy()
        p.pm.body_quat[:] = p.nominal_quat
        tr.RACK_POSE.clear()
        # T022: what the cell believes each rack holds, from its own log: (rack, slot) -> tube
        self.contents = {(t["rack"], tuple(t["slot"])): t["name"] for t in cell.info["tubes"]} \
            if hasattr(cell, "info") and "tubes" in cell.info else {}
        self.rack_checks, self.relocations = [], []
        name, _, _, _, size = cfg.SUPERVISOR_CAMERA
        self.cam = vision.OverheadCamera(cell.model, name, size)
        self.agent_reports = []
        self.agent = agent_id.CellLink(cell.model) if AGENT_ID else None
        self.mem = Memory()
        self.correct = correct and supervised
        self.pending, self.audit, self.captures = [], {}, 0
        self.restore_at, self.saved_friction = None, None
        self.recoveries = []
        step = self.ex.step

        def clocked(n=1):
            for _ in range(n):
                if self.restore_at is not None and self.d.time >= self.restore_at:
                    self.end_faults()
                step(1)
        self.ex.step = clocked

    # --- harness: fault clock (ground truth side) ---------------------------------
    def slippery(self, body, window_s, friction_scale=None, grip_scale=None):
        """Slip fault: tube and pad friction times friction_scale (default SLIP_FRICTION_SCALE) and, for the graded
        weak grip of D39, the gripper's force limit times grip_scale, for window_s."""
        c = self.cell
        f = SLIP_FRICTION_SCALE if friction_scale is None else friction_scale
        self.saved_friction = c.model.geom_friction[:, 0].copy()
        for g in range(c.model.ngeom):
            if c.model.geom_bodyid[g] == body or c.model.geom_bodyid[g] in c.gripper_bodies:
                c.model.geom_friction[g, 0] = self.saved_friction[g] * f
        self.saved_forcerange = None
        if grip_scale is not None:
            self.saved_forcerange = c.model.actuator_forcerange[c.grip_act].copy()
            c.model.actuator_forcerange[c.grip_act] = self.saved_forcerange * grip_scale
        self.restore_at = self.d.time + window_s

    def end_faults(self):
        if self.restore_at is not None:
            self.cell.model.geom_friction[:, 0] = self.saved_friction
            if getattr(self, "saved_forcerange", None) is not None:
                self.cell.model.actuator_forcerange[self.cell.grip_act] = self.saved_forcerange
                self.saved_forcerange = None
            self.restore_at = None

    # --- supervisor side ------------------------------------------------------------
    def measure(self, rack, slot):
        rt = cfg.RACKS[rack][0]
        cap, _ = tr.slot_pose(rack, slot)
        return self.cam.measure_slot(cap[:2], rt.grid_z, rt.pitch / 2 - 0.001, seated_top(rack))

    def capture(self, label):
        self.cam.capture(self.d)
        self.captures += 1
        if self.agent is not None and label in AGENT_LOOKS:     # T024: reporting only
            rep = self.agent.look(self.d, self.cam.depth)
            self.agent_reports.append({"at": label, "t": round(self.d.time, 3), **agent_summary(rep)})
        still = []
        for rack, slot, tube in self.pending:
            fused = fusion.fuse_seated(self.measure(rack, slot), seated_top(rack))
            self.audit[f"{rack} {slot[0]} {slot[1]}"] = {**fused, "at": label, "tube": tube}
            if fused["state"] == "unclear":
                still.append((rack, slot, tube))
            else:
                self.mem.set_slot(rack, slot, "placed" if fused["state"] == "seated" else fused["state"])
                self.mem.append({"checkpoint": "audit", "rack": rack, "slot": list(slot), "tube": tube,
                                 "fused": fused, "t": round(self.d.time, 3)})
        self.pending = still

    def park(self, q_from, label):
        p, c = self.cell.planner, self.cell
        q_park, _ = p.solve(tr.PARK_PINCH, tr.down(), q_from, grip_q(c, self.d))
        self.ex.run(p.joint_path(q_from, q_park, grip_q(c, self.d)), V_TRANSIT, "transit", {})
        self.capture(label)
        return q_park

    def start(self):
        """Job start: park, measure every rack, apply command correction."""
        self.watch.phase = "start"
        self.ex.seconds(0.5)
        q = self.park(np.array(cfg.HOME, float), "job_start")
        out = {}
        for rack, (rt, centre, _) in cfg.RACKS.items():
            centres = [slot_xy(rt, centre, i, j) for i in range(rt.nx) for j in range(rt.ny)]
            off = vision.rack_offset(self.cam, rt, centre, centres, seated_top(rack))
            dxy, verdict = recovery.correction(off)
            applied = bool(dxy is not None and self.correct)
            if applied:
                tr.RACK_OFFSET[rack] = (float(dxy[0]), float(dxy[1]))
                tubes = [b for n, b in self.cell.tube_body.items() if n.startswith(f"tube_{rack}_")]
                self.cell.planner.shift_rack(self.cell.model.body(rack).id, tubes, dxy)
            out[rack] = {**off, "verdict": verdict, "applied": applied}
            self.mem.append({"checkpoint": "rack_offset", "rack": rack, "measured": off, "verdict": verdict,
                             "applied": applied, "t": round(self.d.time, 3)})
        return q, out

    def close(self):
        self.end_faults()
        self.cam.close()
        if self.agent is not None:
            self.agent.close()


def seated_top(rack):
    rt = cfg.RACKS[rack][0]
    return rt.base_t + 0.0005 + rt.tube.length


def pinch_z(cell, d):
    p = cell.planner
    return float(p._place(arm_q(cell, d)).site_xpos[p.site][2])


def retreat_keep_yaw(c, ex, timing, ignore=()):
    """Straight up to TRANSIT_Z without turning the hand (T013): after a low place the pads are still around
    the tube's body, and the plain retreat turns to the default yaw on the way up, pushing the tube aside."""
    d, p = ex.d, c.planner
    ex.hold_cap, ex.lowering = None, False
    q_now = arm_q(c, d)
    site = p._place(q_now)
    pos, R = site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3)
    try:
        path = p.cartesian_path(pos, [pos[0], pos[1], tr.TRANSIT_Z], tr.down(math.atan2(R[1, 1], R[0, 1])),
                                q_now, tr.FINE_STEP, grip_q(c, d), ignore)
    except PlanError as exc:
        timing["retreat"] = {"error": str(exc)[:160]}
        return q_now
    ex.run(path, cart_v(path, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
    return path[-1]


def run_transit(ex, place, scale, timing):
    """The carry to above the destination: the straight joint transit, or the low route's segments (T013b),
    straight segments at the place-approach pinch speed and the swing at the transit joint speed."""
    if not place.get("route"):
        ex.run(place["transit"], V_TRANSIT * scale, "place_transit", timing)
        return
    total, waited = 0.0, 0.0
    for kind, path in place["route"]:
        v = V_TRANSIT * scale if kind == "joint" else cart_v(path, tr.APPROACH_STEP, SPEED["place_approach"] * scale)
        ex.run(path, v, "place_transit", timing)
        total += timing["place_transit"]["s"]
        waited += timing["place_transit"]["wait_s"]
    timing["place_transit"] = {"s": round(total, 3), "wait_s": round(waited, 3), "low_route": True}


def carry_low(job, body, name, src, dst, slot, phase, target_rack, target_slot, log, timing, dst_slot=None):
    """T013: the tube slipped and is held by its body, its cap resting on the pads. It hangs upright, higher
    in the hand by `drop` (from the gripper's geometry). Check the destination if not yet checked, then place
    it with the pinch lowered by `drop`; the spare rack if the destination is blocked or has no path (version 1).
    With V2_BLOCKED_STOP (D59) never the spare rack: in a transfer, a destination that is blocked, not confirmed or
    without a path sends the tube back into its own source slot; in a re-seat only the slot itself is tried.
    slot: the source slot; dst_slot: the destination slot for the lift-phase look (default: the same index).
    Returns (outcome, placed_at, arm configuration)."""
    c, d, ex, sup, mem, p = job.cell, job.d, job.ex, job.sup, job.mem, job.cell.planner
    dst_slot = slot if dst_slot is None else dst_slot
    rt = cfg.RACKS[src][0]
    body_mm = rt.tube.od * 1000
    drop = pad_top_above_pinch(c, d) + rt.tube.cap_h / 2 + CARRY_LOW_EXTRA_M
    pinch = p._place(arm_q(c, d)).site_xpos[p.site].copy()
    p.attached = None
    p.set_body_pos(body, [pinch[0], pinch[1], pinch[2] + drop - (rt.tube.length - rt.tube.cap_h / 2)])
    p.attach(body, arm_q(c, d))
    ex.hold_cap, ex.next_hold = body_mm, d.time
    job.watch.phase = "carry_low_wait"
    try:
        ex.seconds(CARRY_LOW_WAIT_S)
        q_now = arm_q(c, d)
        pos = p._place(q_now).site_xpos[p.site].copy()
        top = tr.route_z(src, drop) if tr.LOW_ROUTE else tr.TRANSIT_Z
        if pos[2] < top - 0.005:              # finish the lift straight up before moving sideways
            R = p._place(q_now).site_xmat[p.site].reshape(3, 3)
            yaw = math.atan2(R[1, 1], R[0, 1])
            up = p.cartesian_path(pos, [pos[0], pos[1], top], tr.down(yaw), q_now, tr.FINE_STEP, grip_q(c, d))
            ex.run(up, cart_v(up, tr.FINE_STEP, SPEED["lift"] * CARRY_LOW_SPEED), "lift", timing)
    except (Halt, PlanError) as exc:
        ex.hold_cap = None
        log("carry_low_halt", gate=getattr(exc, "gate", "no path up"), phase=job.watch.phase)
        return "operator called after carry_low: lost before moving", None, arm_q(c, d)
    candidates, dst_why = [], None
    if phase == "lift":                       # the destination was not checked yet
        job.capture("pre_place")
        img = job.measure(dst, dst_slot)
        fused = fusion.fuse_pre_place(True, img)
        g = guard.decide("pre_place", fused)
        log("pre_place", image=img, fused=fused, guard=g, carry_low=True)
        if g["decision"] == "continue":
            candidates.append((dst, dst_slot))
        elif fused["state"] == "destination_blocked":
            mem.set_slot(dst, dst_slot, "blocked")
            dst_why = "occupied"
        else:
            dst_why = "not confirmed"
    else:
        candidates.append((target_rack, target_slot))
    returning = V2_BLOCKED_STOP and src != dst     # D59 return: only in a real transfer (a re-seat has src == dst,
    if V2_BLOCKED_STOP:         # and its candidate is the slot itself). Never the spare rack: if the destination is
        aux = None              # blocked, not confirmed or has no path, back to the source slot, then the operator
        if returning:
            candidates.append((src, slot))
    else:
        aux, aux_slot = recovery.spare_slot(mem, dst, cfg.RACKS[dst][0])
        if aux is not None:
            candidates.append((aux, aux_slot))
    place, errors = None, []
    for rack, s in candidates:
        if rack == aux:                       # the spare slot: the camera confirms it is free
            img2 = job.measure(rack, s)
            if guard.decide("pre_place", fusion.fuse_pre_place(True, img2))["decision"] != "continue":
                errors.append(f"{rack} {list(s)}: not free")
                continue
        try:
            place = tr.plan_place(p, rack, s, arm_q(c, d), grip_q(c, d), drop)
            target = (rack, s)
            break
        except PlanError as exc:
            errors.append(f"{rack} {list(s)}: {str(exc)[:120]}")
    log("carry_low", drop_m=round(drop, 4), target=[target[0], list(target[1])] if place else None, errors=errors)
    if place is None:
        ex.hold_cap = None
        return "operator called: no safe low place", None, arm_q(c, d)
    try:
        run_transit(ex, place, CARRY_LOW_SPEED, timing)
        sup.reset_lower()
        ex.lowering, ex.lower_ok = True, True
        ex.run(place["approach"], cart_v(place["approach"], tr.APPROACH_STEP,
                                         SPEED["place_approach"] * CARRY_LOW_SPEED), "place_approach", timing)
        ex.seconds(CARRY_LOW_PAUSE_S)
        ex.run(place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
    except Halt as h:
        ex.lowering, ex.hold_cap = False, None
        log("carry_low_halt", gate=h.gate, phase=job.watch.phase)
        return f"operator called after carry_low: {h.gate}", None, retreat_keep_yaw(c, ex, timing, {body})
    ex.lowering = False
    rel_ok = sup.release(arm_q(c, d), grip_q(c, d), body_mm, d.time, ex.lower_ok)
    fused = {"state": "released_ok" if rel_ok else "release_unsafe", "reasons": []}
    g = guard.decide("release", fused)
    log("release", fused=fused, guard=g, carry_low=True)
    if g["decision"] != "continue":
        ex.hold_cap = None
        return "operator called: release", None, retreat_keep_yaw(c, ex, timing, {body})
    ex.hold_cap = None
    # Release in three moves, so the cap resting on the pads is not dragged sideways by an opening pad:
    # free the body, move the hand down off the cap, then open wide.
    free_ctrl = ctrl_for_gap(c, rt.tube.od + CARRY_LOW_FREE_M)
    ex.grip(255.0, free_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
    job.watch.carrying = False
    if CARRY_LOW_SINK_M > 0:
        q_now = arm_q(c, d)
        site = p._place(q_now)
        pos, R = site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3)
        try:
            sink = p.cartesian_path(pos, [pos[0], pos[1], pos[2] - CARRY_LOW_SINK_M],
                                    tr.down(math.atan2(R[1, 1], R[0, 1])), q_now, tr.FINE_STEP, grip_q(c, d), {body})
            if SINK_FORCE_CHECK:     # T013b: stop the sink on resistance (the tube did not drop: its cap still
                sup.reset_lower()    # rests on the pads, and pushing on would jam it into its seat)
                ex.lowering, ex.lower_ok = True, True
            try:
                v_sink = SINK_SPEED if SINK_FORCE_CHECK else SPEED["lower"]
                ex.run(sink, cart_v(sink, tr.FINE_STEP, v_sink), "lower", timing)   # TOL of the lower phase
            except Halt as h:
                log("release_sink_stopped", gate=h.gate)
            finally:
                ex.lowering = False
        except PlanError as exc:
            timing["release_sink"] = {"error": str(exc)[:160]}
    open_ctrl = ctrl_for_gap(c, max(CARRY_LOW_OPEN_M, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE))
    ex.grip(free_ctrl, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open_wide", timing)
    _, seat = tr.slot_pose(*target)
    p.detach(seat)
    q_end = retreat_keep_yaw(c, ex, timing, {body})
    if returning and target[0] == src and tuple(target[1]) == tuple(slot):   # D59: returned, not placed
        why = dst_why or "no path"
        dslot = dst_slot if phase == "lift" else target_slot
        log({"occupied": "destination_not_empty"}.get(why, "destination_" + why.replace(" ", "_")), rack=dst,
            slot=list(dslot), carry_low=True)
        seated, q_end = check_returned(job, name, src, slot, q_end, log)
        return returned_message(seated, dst, dslot, why), None, q_end
    mem.set_slot(target[0], target[1], "placed_unverified")
    job.pending.append((target[0], target[1], name))
    return "placed after slip (carried low)", target, q_end


PUT_BACK_SLOW_ABOVE_M = 0.03   # T011 phase 4: the put-back goes at SPEED["lower"] for this last height above the grasp


def put_back_lower(job, lift, grasp_z, timing, log):
    """T011 phase 4 (GRIP_PUT_BACK): lower the weakly held tube back down its lift path to the grasp height, so it
    re-enters its own hole while still held: at the lift speed, the last PUT_BACK_SLOW_ABOVE_M at the lowering
    speed, with the lowering effort check on (a tube that slid down in the fingers reaches its seat early: the
    check stops the hand there). If the arm stopped past the lift's top, it first returns to it. Returns False
    (nothing moved) if no collision-free way back is found: the tube stays held for the operator."""
    c, d, ex, sup, p = job.cell, job.d, job.ex, job.sup, job.cell.planner
    q_now = arm_q(c, d)
    zs = [float(p._place(q).site_xpos[p.site][2]) for q in lift]
    top = p._place(lift[-1]).site_xpos[p.site].copy()
    now = p._place(q_now).site_xpos[p.site].copy()
    back = []
    if float(np.hypot(*(now[:2] - top[:2]))) > 0.002:       # stopped in the carry: back over the hole first
        try:
            back = p.joint_path(q_now, lift[-1], grip_q(c, d))
        except PlanError as exc:
            log("put_back_no_path", error=str(exc)[:160])
            return False
        z_from = zs[-1]
    else:
        z_from = float(now[2])
    down = [q for q, z in zip(lift, zs) if z < z_from - 0.0005][::-1]
    fast = [q for q, z in zip(lift, zs) if z_from - 0.0005 > z >= grasp_z + PUT_BACK_SLOW_ABOVE_M][::-1]
    slow = [q for q, z in zip(lift, zs) if z < min(z_from - 0.0005, grasp_z + PUT_BACK_SLOW_ABOVE_M)][::-1]
    assert len(fast) + len(slow) == len(down)
    sup.reset_lower()
    ex.lowering, ex.lower_ok = True, True
    try:
        if back:
            ex.run(back, V_TRANSIT, "put_back", timing)
        if fast:
            ex.run(fast, cart_v(fast, tr.FINE_STEP, SPEED["lift"]), "put_back", timing)
        if slow:
            ex.run(slow, cart_v(slow, tr.FINE_STEP, SPEED["lower"]), "put_back", timing)
    except Halt as h:
        log("put_back_stopped", gate=h.gate, pinch_above_grasp_m=round(pinch_z(c, d) - grasp_z, 4))
    finally:
        ex.lowering = False
    return True


def returned_message(seated, rack, slot, why="occupied"):
    """D59 (amended): Destination Not Empty. A tube confirmed seated back in its source slot is reported to the
    operator and the job goes on ("operator notified"); one the camera cannot confirm stops the job ("operator
    called"). rack, slot: the destination; why: "occupied", "not confirmed" (carry_low: the camera could not
    confirm it free) or "no path" (carry_low: no low place there)."""
    why = {"occupied": f"destination {rack} [{slot[0]}, {slot[1]}] occupied",
           "not confirmed": f"destination {rack} [{slot[0]}, {slot[1]}] not confirmed",
           "no path": f"no path to the destination {rack} [{slot[0]}, {slot[1]}]"}[why]
    if seated:
        return f"operator notified: {why}, tube returned to its source slot, not transferred"
    return f"operator called: {why}, tube returned to its source slot, not confirmed seated"


def check_returned(job, name, src, slot, q, log):
    """D59: look from the park pose at the source slot the tube was returned to. Returns (seated, arm q)."""
    q = job.park(q, "returned")
    img = job.measure(src, slot)
    fused = fusion.fuse_seated(img, seated_top(src))
    log("returned_check", rack=src, slot=list(slot), image=img, fused=fused)
    job.mem.set_slot(src, slot, "returned" if fused["state"] == "seated" else fused["state"])
    job.contents[(src, tuple(slot))] = name
    return fused["state"] == "seated", q


def return_to_source(job, body, name, src, slot, lifted, lift, grasp_z, open_ctrl, timing, log):
    """D59: the held tube goes back into its own source slot (free: the robot has just taken it from there), by the
    slip_lift put-back path when it was lifted (with the hand still at the grasp, it is still in its hole); then the
    fingers open, the hand retracts and the camera checks the tube is seated. Returns (ok, seated, arm q); ok False
    means no way back was found and the tube is still held (the operator takes over)."""
    c, d, ex, p = job.cell, job.d, job.ex, job.cell.planner
    ex.hold_cap = None
    if lifted:
        if not put_back_lower(job, lift, grasp_z, timing, log):
            return False, False, arm_q(c, d)
    ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
    job.watch.carrying = False
    p.attached = None
    _, seat = tr.slot_pose(src, slot)
    p.set_body_pos(body, seat)
    q = retreat(c, ex, timing, {body})
    seated, q = check_returned(job, name, src, slot, q, log)
    return True, seated, q


class BlockedStop(Exception):
    """D59 (amended): Destination Not Empty. The tube goes back to its source slot; the operator is notified and the
    job goes on (or, if the tube cannot be confirmed seated there, the operator is called)."""


class SetDown(Exception):
    """T022 (V2): the tilted tube was set down (in a free spare slot; with V2_BLOCKED_STOP, D59, in its own source
    slot); the transfer goes on from there."""

    def __init__(self, rack, slot, q):
        super().__init__(f"set down in {rack} {slot}")
        self.rack, self.slot, self.q = rack, slot, q


def tilt_truth(job, body):
    """The held tube's true pose in the hand frame (scoring and diagnosis only; never reaches a decision)."""
    c, d = job.cell, job.d
    s = c.model.site(cfg.PINCH_SITE).id
    R, pin = d.site_xmat[s].reshape(3, 3), d.site_xpos[s]
    u = R.T @ (-d.xmat[body].reshape(3, 3)[:, 2])           # tube axis from the cap towards the base, hand frame
    base = R.T @ (d.xpos[body] - pin)                         # the tube's base (its body origin), hand frame
    return {"theta_deg": round(math.degrees(math.atan2(u[0], u[2])), 2),
            "phi_deg": round(math.degrees(math.asin(max(-1.0, min(1.0, u[1])))), 2),
            "base_h_mm": [round(float(x) * 1000, 2) for x in base], "tube_z_m": round(float(d.xpos[body][2]), 4)}


def agent_summary(rep):
    """T024: what a look reports, for the job's record: racks (type, centre, orientation), objects per class, and
    the operator notifications (out of place, unidentified, mark not read)."""
    counts = {}
    for o in rep["objects"]:
        counts[o["class"]] = counts.get(o["class"], 0) + 1
    return {"racks": [{"type": r["type"], "centre": r["centre"], "yaw": r["yaw_full"], "orientation": r["orientation"],
                       **({"checked": r["checked"], "check_ratio": r["check"]["ratio2"]} if "check" in r else {})}
                      for r in rep["racks"]],
            "objects": counts, "notifications": rep["notifications"], "timing_s": rep["timing_s"]["total"]}


def check_rack(job, rack, label):
    """T022 (V2): is the rack's grid where the controller believes it is, in the frame just captured?"""
    pres = vision.rack_presence(job.cam, cfg.RACKS[rack][0], tr.rack_centre(rack), tr.rack_yaw(rack))
    job.rack_checks.append({"at": label, "rack": rack, **pres})
    return pres


def relocate(job, rack, log, actions, holding):
    """T022 (V2, D53): find a moved rack over the whole table, decide its half turn from what the cell believes is in
    it, check every slot is reachable, and move the controller's belief of the rack and its tubes there.
    holding: a tube is in the fingers (no park and second look). Returns True, or False (call the operator)."""
    c, d, p = job.cell, job.d, job.cell.planner
    rt = cfg.RACKS[rack][0]
    exclude = [(tr.rack_centre(r), tr.rack_yaw(r), cfg.RACKS[r][0].size_xy) for r in cfg.RACKS]
    res = vision.find_rack(job.cam, rt, exclude)
    looks = 1
    if res["status"] != "ok" and not holding:
        job.park(arm_q(c, d), "relocate")
        res = vision.find_rack(job.cam, rt, exclude)
        looks = 2
    rec = {"rack": rack, "search": res, "looks": looks}
    if res["status"] != "ok":
        log("rack_relocate", **rec, result="not found")
        job.relocations.append(rec)
        return False
    old_centre, old_yaw, old_pose = tr.rack_centre(rack), tr.rack_yaw(rack), tr.RACK_POSE.get(rack)
    yaw0 = res["yaw"]
    tr.RACK_POSE[rack] = (res["centre"][0], res["centre"][1], yaw0)
    seen = {(i, j): job.measure(rack, (i, j))["status"] for i in range(rt.nx) for j in range(rt.ny)}
    held = {s for (r, s) in job.contents if r == rack}
    flip = lambda s: (rt.nx - 1 - s[0], rt.ny - 1 - s[1])      # noqa: E731

    def fits(belief):
        return all(st == "unknown" or (st == "occupied") == (s in belief) for s, st in seen.items())
    m0, m1 = fits(held), fits({flip(s) for s in held})
    rec.update(occupied_seen=sorted(list(s) for s, st in seen.items() if st == "occupied"),
               unknown_seen=sum(st == "unknown" for st in seen.values()), believed=sorted(list(s) for s in held),
               fits_yaw=m0, fits_half_turn=m1)
    if job.agent is not None:
        # T024 (D61): the agent reads the A1 mark. It proposes; the contents check decides. Both orientations fit
        # (the half-turn ambiguity): a confirmed read chooses. One fits: the read must agree, or the job stops. A mark
        # not read changes nothing (version 2's rule).
        mark = job.agent.mark(d, job.cam.depth, rt, res["centre"], yaw0)
        rec["mark"] = {k: mark[k] for k in ("status", "flip", "yaw", "reason") if k in mark}
        if mark["status"] == "ok":
            if m0 and m1:
                m0, m1 = not mark["flip"], mark["flip"]
                rec["resolved_by_mark"] = True
            elif m0 != m1 and m1 != mark["flip"]:
                tr.RACK_POSE.pop(rack, None) if old_pose is None else tr.RACK_POSE.__setitem__(rack, old_pose)
                rec["result"] = "orientation mark disagrees with the contents"
                log("rack_relocate", **rec)
                job.relocations.append(rec)
                return False
    if m0 == m1:
        if old_pose is None:
            tr.RACK_POSE.pop(rack, None)
        else:
            tr.RACK_POSE[rack] = old_pose
        rec["result"] = "half turn ambiguous" if m0 else "contents do not match memory"
        log("rack_relocate", **rec)
        job.relocations.append(rec)
        return False
    yaw = yaw0 if m0 else yaw0 + math.pi
    tr.RACK_POSE[rack] = (res["centre"][0], res["centre"][1], yaw)
    tr.RACK_OFFSET.pop(rack, None)
    unreachable = []
    ignore = set(c.tube_body.values())
    for i in range(rt.nx):
        for j in range(rt.ny):
            cap, _ = tr.slot_pose(rack, (i, j))
            try:
                p.solve(cap, tr.down(tr.grasp_yaw(rack)), arm_q(c, d), None, ignore)
            except PlanError:
                unreachable.append([i, j])
    rec.update(yaw=round(yaw, 5), unreachable=unreachable)
    if unreachable:
        tr.RACK_POSE.pop(rack, None) if old_pose is None else tr.RACK_POSE.__setitem__(rack, old_pose)
        rec["result"] = "slots out of reach"
        log("rack_relocate", **rec)
        job.relocations.append(rec)
        return False
    tubes = [c.tube_body[n] for (r, _), n in job.contents.items() if r == rack]
    p.move_rack(c.model.body(rack).id, tubes, old_centre, old_yaw, res["centre"], yaw)
    rec["reaudit"] = reaudit(job, rack)
    rec["result"] = "relocated"
    log("rack_relocate", **rec)
    job.relocations.append(rec)
    actions.append("relocate")
    return True


def reaudit(job, rack):
    """Review fix (8935bf2): the capture that found the rack moved had already audited this rack's placed tubes at
    its old pose (and found them missing). Audit them again in the same frame at the new pose; a slot the frame
    cannot see goes back to the pending audits. Returns the counts of the new verdicts."""
    out = {}
    for key, a in list(job.audit.items()):
        r, i, j = key.split(" ")
        if r != rack:
            continue
        slot = (int(i), int(j))
        fused = fusion.fuse_seated(job.measure(rack, slot), seated_top(rack))
        out[fused["state"]] = out.get(fused["state"], 0) + 1
        if fused["state"] == "unclear":
            job.audit.pop(key)
            job.pending.append((rack, slot, a["tube"]))
            continue
        job.audit[key] = {**fused, "at": "relocate", "tube": a["tube"]}
        job.mem.set_slot(rack, slot, "placed" if fused["state"] == "seated" else fused["state"])
    return out


def show_and_measure(job, body, rt, log, timing, label):
    """T022: rise, move over the free table corner, turn the tube level (closing axis vertical) and measure its axis
    with the overhead camera. Returns (measurement, show-pose frames, arm configuration)."""
    c, d, ex, p = job.cell, job.d, job.ex, job.cell.planner
    gq = grip_q(c, d)
    q = arm_q(c, d)
    site = p._place(q)
    pos, Rn = site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3).copy()
    if pos[2] < TILT_SAFE_Z - 1e-3:
        path = p.cartesian_path(pos, [pos[0], pos[1], TILT_SAFE_Z], Rn, q, tr.FINE_STEP, gq)
        ex.run(path, cart_v(path, tr.FINE_STEP, TILT_UP_V), "tilt_up", timing)
        q = path[-1]
    R0, Rs = tr.show_frames(tr.hand_yaw(p, q))
    show = np.array(tr.SHOW_PINCH, float)
    q_s, _ = p.solve(show, R0, q, gq)
    ex.run(p.joint_path(q, q_s, gq), V_TRANSIT, "tilt_transit", timing)
    turn = tr.turn_path(p, show, R0, Rs, q_s, gq)
    ex.run(turn, TILT_TURN_V, "tilt_show", timing)
    ex.seconds(SHOW_SETTLE_S)
    job.capture(label)
    site = p._place(arm_q(c, d))                              # the pinch pose from the arm's own joints
    meas = job.cam.measure_held_tube(site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3).copy(),
                                     rt.tube.od / 2, rt.tube.length - rt.tube.cap_h / 2, rt.tube.tip_h)
    truth = tilt_truth(job, body)
    job.tilt_truth.append({"label": label, "true": truth, "measured": {k: meas.get(k) for k in
                                                                       ("theta_deg", "phi_deg", "base_m")}})
    return meas, (R0, Rs), turn[-1]


def straighten(job, name, body, rt, target, log, timing, actions, open_ctrl, cause, source=None):
    """T022 (V2): the tilt check and its response, from wherever the arm stopped with the tube held.
    Returns the executed place (for the release that follows in transfer()), or raises SetDown (the tube stands in its
    set-down slot: a spare slot, or with V2_BLOCKED_STOP (D59) its own source slot; grasp it again from there),
    Halt("tilt") or Halt("lower") (call the operator, the tube still held).
    Review fix (8935bf2): one round only. A lowering stopped after a correction goes to the operator, and a stop of
    the lowering check (cause "lower") with a tube measured straight was not caused by a tilt: the operator, as in
    version 1. (Before, both went round again, and a set-down and its regrasp could push on the obstruction twice
    more.)"""
    c, d, ex, p, mem, sup = job.cell, job.d, job.ex, job.cell.planner, job.mem, job.sup
    ex.lowering = False
    actions.append("tilt_check")
    log("tilt_check", cause=cause, phase=job.watch.phase)
    job.tilt_truth.append({"label": "start", "true": tilt_truth(job, body)})
    nominal_base = rt.tube.length - rt.tube.cap_h / 2
    attached = p.attached
    rack, slot = target
    for round_ in (1,):
        meas, (R0, Rs), q = show_and_measure(job, body, rt, log, timing, f"tilt_show_{round_}")
        action, reason = recovery.tilt_action(meas, nominal_base)
        if cause == "lower" and action == "skip":
            action, reason = "operator", "the lowering was stopped and the tube is straight: not a tilt"
        log("tilt_measure", round=round_, measured=meas, action=action, reason=reason)
        if action == "operator":
            if cause == "lower" and meas.get("status") == "ok":     # back to the hand pointing down, then as in
                gq = grip_q(c, d)                                   # version 1: retract and call the operator
                yaw0 = math.atan2(R0[1, 1], R0[0, 1])
                back = tr.turn_back(p, np.array(tr.SHOW_PINCH, float), Rs, tr.tilted_down(yaw0, 0.0), q, gq)
                ex.run(back, TILT_TURN_V, "tilt_show", timing)
                raise Halt("lower")
            raise Halt("tilt")
        if action == "set_down":
            if V2_BLOCKED_STOP and source is not None:    # D59: set down in its own source slot, never a spare
                rack, slot = source
            else:
                rack, slot = recovery.setdown_slot(mem, rt, {k: v[0] for k, v in cfg.RACKS.items()})
            img = job.measure(rack, slot) if rack else {"status": "none"}
            log("tilt_set_down_slot", rack=rack, slot=list(slot) if slot else None, image=img)
            if rack is None or img.get("status") != "empty":
                raise Halt("tilt")
        theta = math.radians(meas["theta_deg"]) if action != "skip" else 0.0
        yaw0 = math.atan2(R0[1, 1], R0[0, 1])
        gq = grip_q(c, d)
        back = tr.turn_back(p, np.array(tr.SHOW_PINCH, float), Rs, tr.tilted_down(yaw0, theta), q, gq)
        ex.run(back, TILT_TURN_V, "tilt_show", timing)
        if action != "skip":         # the planner now carries the tube where the camera measured it
            u = np.array([math.sin(theta), 0.0, math.cos(theta)])
            off = np.array([meas["offset_mm"][0] / 1000, meas["offset_mm"][1] / 1000, 0.0]) + meas["base_m"] * u
            p.attached = (attached[0], off, tr.axis_angle([0.0, 1.0, 0.0], theta) @ attached[2])
            offset_h, base = (meas["offset_mm"][0] / 1000, meas["offset_mm"][1] / 1000), meas["base_m"]
        else:
            p.attached = attached
            offset_h, base = (0.0, 0.0), nominal_base
        place = tr.plan_place_tilted(p, rack, slot, back[-1], gq, theta, offset_h, base, tr.hand_yaw(p, back[-1]))
        actions.append({"skip": "tilt_skip", "correct": "tilt_correct", "set_down": "set_down"}[action])
        log("tilt_place", action=action, rack=rack, slot=list(slot), yaw=round(place["yaw"], 4),
            aim_shift=place["aim_shift"])
        ex.run(place["transit"], V_TRANSIT, "tilt_transit", timing)
        sup.reset_lower()
        ex.lowering, ex.lower_ok = True, True
        try:
            ex.run(place["approach"], cart_v(place["approach"], tr.APPROACH_STEP, SPEED["place_approach"]),
                   "place_approach", timing)
            ex.run(place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
        except Halt:
            ex.lowering = False
            log("tilt_lower_stopped", action=action, trip=[list(t) for t in ex.tripped])
            raise
        ex.lowering = False
        if action != "set_down":
            return place
        # set down: release, retract, look from the park pose; transfer() grasps it again from this slot
        ex.hold_cap = None
        ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
        job.watch.carrying = False
        _, seat = tr.slot_pose(rack, slot)
        p.detach(seat)
        mem.set_slot(rack, slot, "set_down")
        job.contents[(rack, tuple(slot))] = name
        pos = p._place(place["lower"][-1]).site_xpos[p.site].copy()
        up = p.cartesian_path(pos, [pos[0], pos[1], tr.TRANSIT_Z], place["rot"], place["lower"][-1], tr.FINE_STEP,
                              c.open_grip[rt.tube.name], {body})
        ex.run(up, cart_v(up, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
        q_park = job.park(up[-1], "set_down")
        raise SetDown(rack, slot, q_park)
    raise Halt("tilt")


def transfer(job, src, dst, slot, q_from, fault=None, tube=None, carried=None, target=None):
    """One supervised transfer with recovery. Returns (result, arm configuration at the end).
    tube, carried (T013 re-seat): the tube's name when it no longer stands in its own rack, and the
    (start time, steps, actions, timing) of the transfer this one continues."""
    c, d, ex, sup, mem, watch, p = job.cell, job.d, job.ex, job.sup, job.mem, job.watch, job.cell.planner
    rt = cfg.RACKS[src][0]
    name = tube or f"tube_{src}_{slot[0]}_{slot[1]}"
    body = c.tube_body[name]
    cap_mm = rt.tube.cap_od * 1000
    # T022 (V2): after a set-down the tube goes on from its set-down slot to the slot it was carried to
    dst, place_slot = (dst, slot) if target is None else target
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq_open = c.open_grip[rt.tube.name]
    watch.reset(body)
    ex.tripped = []
    ex.weak_grip = False
    job.ignored = []

    def acts(checkpoint, g):
        """The guard's decision takes effect only with the supervisor on; otherwise it is recorded."""
        if g["decision"] == "continue":
            return False
        if job.supervised:
            return True
        job.ignored.append(checkpoint)
        return False
    t_start, timing, steps, actions = carried if carried else (d.time, {}, [], [])
    d.ctrl[c.grip_act] = open_ctrl
    q_end, outcome, placed_at = q_from, None, None

    def log(checkpoint, **kw):
        rec = {"checkpoint": checkpoint, "tube": name, "t": round(d.time, 3), **kw}
        mem.append(rec)
        steps.append(rec)

    # pre_pick
    job.capture("pre_pick")
    if V2_RACK:          # T022 (D53): is the source rack still where the controller believes it is?
        pres = check_rack(job, src, "pre_pick")
        if pres["verdict"] == "moved":
            log("rack_moved", rack=src, presence=pres)
            if job.supervised:
                if not relocate(job, src, log, actions, holding=False):
                    actions.append("operator")
                    return finish(job, name, src, dst, slot, None, "operator called: rack moved, not re-localised",
                                  actions, steps, timing, t_start), arm_q(c, d)
                q_from = arm_q(c, d)
            else:
                job.ignored.append("rack_moved")
    img = job.measure(src, slot)
    fused = fusion.fuse_pre_pick(img, cap_mm)
    g = guard.decide("pre_pick", fused)
    log("pre_pick", image=img, fused=fused, guard=g)
    reseat_unconfirmed = carried is not None and fused["state"] != "present"
    if V2_RELOOK and job.supervised and (img.get("status") == "unknown" or reseat_unconfirmed):
        # T022 (T017): the slot was hidden (by the arm, after a placement nearby). Look again from the park pose
        # before grasping, so the grasp can be aimed; a slot still unseen goes to the operator.
        # T022 addition (9 Dec): the same for the look that confirms the tube before a re-seat, when it is unknown
        # or does not match: look again from the park pose; a tube still not confirmed goes to the operator below.
        actions.append("relook")
        t_relook = d.time
        q_from = job.park(q_from, "relook")      # park captures a new frame
        img = job.measure(src, slot)
        fused = fusion.fuse_pre_pick(img, cap_mm)
        g = guard.decide("pre_pick", fused)
        log("pre_pick_relook", image=img, fused=fused, guard=g, relook_s=round(d.time - t_relook, 3),
            **({"reseat": True} if carried is not None else {}))
        if img.get("status") == "unknown":
            actions.append("operator")
            mem.set_slot(src, slot, "operator")
            return finish(job, name, src, dst, slot, None, "operator called: source slot not seen", actions, steps,
                          timing, t_start), q_from
    if acts("pre_pick", g):
        # A re-seat (T013) picks up a tube this job just placed: an empty slot then means it is lost.
        action = "skip" if fused["state"] == "source_empty" and carried is None else "operator"
        actions.append(action)
        mem.set_slot(src, slot, "empty" if action == "skip" else "operator")
        job.contents.pop((src, slot), None)
        p.set_body_pos(body, [9.0, 9.0, -1.0])
        outcome = "skipped: source empty" if action == "skip" else f"operator called: {fused['state']}"
        return finish(job, name, src, dst, slot, None, outcome, actions, steps, timing, t_start), q_from

    q, cap_off, yaw = q_from, (0.0, 0.0), tr.grasp_yaw(src)
    if AIM_AT_MEASURED_CAP and job.supervised and img.get("status") == "occupied":
        off = np.asarray(img["offset_mm"], float)
        aim_max = RESEAT_AIM_MAX_MM if (carried is not None and RESEAT_AIM_MAX_MM is not None) else AIM_MAX_MM
        if float(np.hypot(*off)) <= aim_max:        # aim the grasp at the cap the camera measured (T008b)
            cap_off = (float(off[0]) / 1000, float(off[1]) / 1000)
            log("grasp_aim", aim_m=cap_off)
    target_rack, target_slot = dst, place_slot
    for attempt in (1, 2):
        try:
            if attempt == 1:     # aimed at the measured cap (T008b review: the aim was missing here)
                if FAST and tr.ALIGN_CARRY:     # T011: the rack diagonal that needs the least wrist turning
                    cap_xy = tr.slot_pose(src, slot)[0][:2] + np.asarray(cap_off)
                    yaw = tr.pick_yaw(p, cap_xy, q, tr.grasp_yaw(src))
                pick = tr.plan_pick(p, body, src, slot, q, gq_open, cap_off, yaw)
            else:   # regrasp at the measured cap: either rack diagonal, whichever is collision-free
                pick, errors = None, []
                for yaw in [y + tr.rack_yaw(src) for y in recovery.REGRASP_YAWS]:
                    try:
                        pick = tr.plan_pick(p, body, src, slot, q, gq_open, cap_off, yaw)
                        break
                    except PlanError as exc:
                        errors.append(f"yaw {round(yaw, 3)}: {str(exc)[:120]}")
                log("regrasp_plan", aim_m=cap_off, yaw=round(yaw, 4) if pick else None, errors=errors)
                if pick is None:
                    actions.append("operator")
                    outcome = "operator called: no safe regrasp"
                    break
            if FAST:
                fast_pick(ex, pick, timing, (gq_open, {body}))
            else:
                ex.run(pick["transit"], V_TRANSIT, "transit", timing)
                ex.run(pick["approach"], cart_v(pick["approach"], tr.APPROACH_STEP, SPEED["approach"]), "approach",
                       timing)
                ex.run(pick["descend"], cart_v(pick["descend"], tr.FINE_STEP, SPEED["descend"]), "descend", timing)
            ex.grip(open_ctrl, 255.0, CLOSE_RAMP_S, FAST_CLOSE_HOLD_S if FAST else CLOSE_HOLD_S, "close", timing)
            gap = sup.finger_gap_mm(arm_q(c, d), grip_q(c, d))
            fused = fusion.fuse_grasp(sup.grasp(arm_q(c, d), grip_q(c, d), cap_mm, d.time), round(gap, 2))
            g = guard.decide("grasp", fused)
            log("grasp", attempt=attempt, fused=fused, guard=g)
            if acts("grasp", g):
                ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
                mem.set_slot(src, slot, "operator")
                q_end = retreat(c, ex, timing, {body})
                actions.append("operator")
                outcome = "operator called: grasp failed"
                break
            q_grasp = pick["descend"][-1]
            grasp_z = pinch_z(c, d)
            if any(cap_off):     # the fingers centre the cap: hold the tube where it was measured, inside its hole
                _, seat = tr.slot_pose(src, slot)
                lim = (rt.hole - rt.tube.od) / 2 - BELIEF_WALL_GAP_M
                p.set_body_pos(body, [seat[0] + float(np.clip(cap_off[0], -lim, lim)),
                                      seat[1] + float(np.clip(cap_off[1], -lim, lim)), seat[2]])
            p.attach(body, q_grasp)
            job.contents.pop((src, slot), None)
            watch.carrying = True
            ex.hold_cap, ex.next_hold = cap_mm, d.time
            lift = tr.plan_lift(p, src, slot, q_grasp, grip_q(c, d), cap_off, yaw)
            early = FAST and FAST_EARLY_PRE_PLACE    # T011: look at the destination before the lift
            if not early:
                if fault in ("slip_lift", "slip_short") and attempt == 1:
                    job.slippery(body, SLIP_WINDOW_S[fault])
                if FAST:
                    try:
                        fast_lift(ex, lift, src, timing)
                    except GripSlow as gs:
                        log("grip_slow", phase=gs.phase, stop_s=gs.stop_s)
                        if t5.GRIP_PUT_BACK and gs.phase == "lift":
                            raise Halt("grip")
                        slow_rest(ex, gs.rest, timing)
                else:
                    ex.run(lift, cart_v(lift, tr.FINE_STEP, SPEED["lift"]), "lift", timing)

            job.capture("pre_place")
            if V2_RACK:      # T022 (D53): is the destination rack still where the controller believes it is?
                pres = check_rack(job, dst, "pre_place")
                if pres["verdict"] == "moved":
                    log("rack_moved", rack=dst, presence=pres)
                    if job.supervised:
                        if not relocate(job, dst, log, actions, holding=True):
                            raise Halt("rack_moved")
                    else:
                        job.ignored.append("rack_moved")
            img = job.measure(dst, place_slot)
            hold_ok = not any(t[0] == "hold" for t in ex.tripped)
            fused = fusion.fuse_pre_place(hold_ok, img)
            g = guard.decide("pre_place", fused)
            log("pre_place", image=img, fused=fused, guard=g)
            target_rack, target_slot = dst, place_slot
            if acts("pre_place", g):
                if fused["state"] != "destination_blocked":
                    raise Halt("pre_place")
                mem.set_slot(dst, place_slot, "blocked")
                if V2_BLOCKED_STOP:          # D59: no spare slot; back to the source slot, then the operator
                    raise BlockedStop()
                aux, aux_slot = recovery.spare_slot(mem, dst, cfg.RACKS[dst][0])
                if aux is None:
                    raise Halt("pre_place")
                img2 = job.measure(aux, aux_slot)
                fused2 = fusion.fuse_pre_place(True, img2)
                g2 = guard.decide("pre_place", fused2)
                log("pre_place_spare", rack=aux, slot=list(aux_slot), image=img2, fused=fused2, guard=g2)
                if g2["decision"] != "continue":
                    raise Halt("pre_place")
                actions.append("spare_slot")
                target_rack, target_slot = aux, aux_slot

            place = tr.plan_place(p, target_rack, target_slot, lift[-1], grip_q(c, d),
                                  **({"align": True} if FAST and tr.ALIGN_CARRY else {}))
            if place.get("flipped"):          # T022 (ALIGN_FLIP): the aligned route with the hand's other half turn
                log("align_flip")
            if t5.GRIP_PUT_BACK and job.supervised and ex.weak_grip:    # T011 phase 4: weak before the carry
                raise Halt("grip")
            if early:
                if fault in ("slip_lift", "slip_short") and attempt == 1:
                    job.slippery(body, SLIP_WINDOW_S[fault])
                if fault == "slip_carry":           # the window opens as the carry starts, as below
                    armed = {"on": True}

                    def carry_slip(phase):
                        if armed["on"] and phase == "place_transit":
                            armed["on"] = False
                            job.slippery(body, SLIP_WINDOW_S[fault])
                    ex.on_phase_start.append(carry_slip)
                try:
                    try:
                        fast_lift_place(ex, lift, src, place, timing, (grip_q(c, d), ()), rt.tube.name, target_rack)
                    except GripSlow as gs:
                        log("grip_slow", phase=gs.phase, stop_s=gs.stop_s)
                        if t5.GRIP_PUT_BACK and gs.phase == "lift":     # T011 phase 4: put it back now
                            raise Halt("grip")
                        if V2_TILT and job.supervised and gs.phase in TILT_CARRY_PHASES:
                            place = straighten(job, name, body, rt, (target_rack, target_slot), log, timing, actions,
                                               open_ctrl, "grip", (src, slot))
                        else:
                            slow_rest(ex, gs.rest, timing)
                except Halt as hl:
                    # T022 (V2) backup: the lowering check stopped a tube the grip check did not flag (or that
                    # skipped the correction): check its tilt instead of calling the operator
                    if not (V2_TILT and job.supervised and hl.gate == "lower" and "tilt_check" not in actions):
                        raise
                    log("lower", phase=watch.phase, trip=[list(t) for t in ex.tripped])
                    place = straighten(job, name, body, rt, (target_rack, target_slot), log, timing, actions,
                                       open_ctrl, "lower", (src, slot))
                finally:
                    if fault == "slip_carry":
                        ex.on_phase_start.remove(carry_slip)
            elif FAST:
                if fault == "slip_carry":
                    job.slippery(body, SLIP_WINDOW_S[fault])
                try:
                    fast_place(ex, place, timing, (grip_q(c, d), ()), rt.tube.name, target_rack)
                except GripSlow as gs:
                    if not any(st["checkpoint"] == "grip_slow" for st in steps):
                        log("grip_slow", phase=gs.phase, stop_s=gs.stop_s)
                    slow_rest(ex, gs.rest, timing)
            else:
                if fault == "slip_carry":
                    job.slippery(body, SLIP_WINDOW_S[fault])
                run_transit(ex, place, 1.0, timing)
                sup.reset_lower()
                ex.lowering, ex.lower_ok = True, True
                ex.run(place["approach"], cart_v(place["approach"], tr.APPROACH_STEP, SPEED["place_approach"]),
                       "place_approach", timing)
                ex.run(place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
            ex.lowering = False
            rel_ok = sup.release(arm_q(c, d), grip_q(c, d), cap_mm, d.time, ex.lower_ok)
            fused = {"state": "released_ok" if rel_ok else "release_unsafe", "reasons": []}
            g = guard.decide("release", fused)
            log("release", fused=fused, guard=g)
            if acts("release", g):
                raise Halt("release")
            ex.hold_cap = None
            slowed = (FAST_GRIP_SLOW and ex.weak_grip) or "rot" in place    # T011 phase 3: after a weak grip,
            # the old open and retract (T022: and after a tilt check)
            if FAST and not slowed:
                fast_open(ex, sup, 255.0, open_ctrl, cap_mm, timing)
            else:
                ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
            watch.carrying = False
            _, seat = tr.slot_pose(target_rack, target_slot)
            p.detach(seat)
            mem.set_slot(target_rack, target_slot, "placed_unverified")
            job.contents[(target_rack, tuple(target_slot))] = name
            job.pending.append((target_rack, target_slot, name))
            if "rot" in place:      # T022: straight up from the tilted hand's release pose, keeping its angle
                pos = p._place(place["lower"][-1]).site_xpos[p.site].copy()
                retract = p.cartesian_path(pos, [pos[0], pos[1], tr.TRANSIT_Z if tr.EMPTY_Z is None else tr.EMPTY_Z],
                                           place["rot"], place["lower"][-1], tr.FINE_STEP, gq_open, {body})
            else:
                retract = tr.plan_retract(p, body, target_rack, target_slot, place["lower"][-1], gq_open,
                                          **({"yaw": place["yaw"], "aim_shift": place["aim_shift"]} if "yaw" in place
                                             else {}))
            if FAST and not slowed:
                fast_straight(ex, retract, "retract", timing)
            else:
                ex.run(retract, cart_v(retract, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
            q_end, placed_at = retract[-1], (target_rack, target_slot)
            outcome = "placed in spare slot" if "spare_slot" in actions else (
                "placed after put_back and regrasp" if "regrasp" in actions else (
                    "placed with correction" if (src in tr.RACK_OFFSET or target_rack in tr.RACK_OFFSET)
                    else "placed"))
            if "tilt_correct" in actions or "set_down" in actions:      # T022 (V2)
                outcome = "placed after set-down and regrasp" if "set_down" in actions else \
                    "placed after tilt correction"
            if ex.weak_grip:
                # D40: the gripper force dropped while holding. The gap may not have changed, but the tube can
                # have slid in the fingers and entered its hole askew: pick it up again and place it again.
                ev = [e for e in sup.events if e.get("gate") == "grip"][-1:]
                fused = {"state": "grip_weak", "reasons": [f"gripper force {e['force']} of {e['ref']} in {e['phase']}"
                                                            for e in ev]}
                g = guard.decide("grip", fused)
                log("grip", fused=fused, guard=g)
                if acts("grip", g) and carried is None:
                    actions.append("reseat")
                    log("reseat", rack=placed_at[0], slot=list(placed_at[1]), cause="grip")
                    q_end = job.park(q_end, "reseat")
                    return transfer(job, placed_at[0], placed_at[0], placed_at[1], q_end, None, name,
                                    (t_start, timing, steps, actions))
            break
        except BlockedStop:          # D59 (amended): Destination Not Empty
            log("destination_not_empty", rack=dst, slot=list(place_slot))
            actions.append("destination_not_empty")
            ok, seated, q_end = return_to_source(job, body, name, src, slot, not early, lift, grasp_z, open_ctrl,
                                                 timing, log)
            if ok:
                actions.append("returned_to_source")
                outcome = returned_message(seated, dst, place_slot)
                actions.append("operator_notified" if seated else "operator")
                log("operator_notified" if seated else "operator", message=outcome)
            else:
                actions.append("operator")
                outcome = "operator called: no put-back path"
            break
        except SetDown as sd:        # T022 (V2): grasp the tube again from its set-down slot, then on to the target
            log("set_down", rack=sd.rack, slot=list(sd.slot))
            return transfer(job, sd.rack, target_rack, sd.slot, sd.q, None, name, (t_start, timing, steps, actions),
                            target=(target_rack, target_slot))
        except PlanError as exc:     # no collision-free path from here: stop and call the operator (T008b review)
            log("no_safe_path", error=str(exc)[:200], phase=watch.phase)
            actions.append("operator")
            outcome = "operator called: no safe path"
            if V2_TILT:      # review fix: the arm may have moved (a tilt check): its own joints, not the plan's start
                q_end = arm_q(c, d)
            break
        except Halt as h:
            ex.lowering = False
            phase = watch.phase
            log(h.gate, phase=phase, trip=[list(t) for t in ex.tripped])
            if h.gate in ("hold", "grip"):
                if h.gate == "grip":       # T011 phase 4 (GRIP_PUT_BACK): weak grip in the lift, the tube still held
                    ex.hold_cap = None
                    log("grip_put_back", phase=phase, pinch_above_grasp_m=round(pinch_z(c, d) - grasp_z, 4))
                    actions.append("grip_put_back")
                    if not put_back_lower(job, lift, grasp_z, timing, log):
                        actions.append("operator")
                        outcome = "operator called: no put-back path"
                        q_end = arm_q(c, d)
                        break
                    action = "put_back"
                else:
                    ex.hold_cap = None
                    watch.phase = "settle"
                    ex.seconds(0.2)                       # let the fingers settle before reading the gap
                    gap = sup.finger_gap_mm(arm_q(c, d), grip_q(c, d))
                    above = pinch_z(c, d) - grasp_z
                    action = recovery.after_hold_trip(phase, above, gap, rt.tube.od * 1000, cap_mm, CARRY_LOW)
                    log("hold_response", gap_mm=round(gap, 2), pinch_above_grasp_m=round(above, 4), action=action)
                    actions.append(action)
                    if action == "carry_low":
                        res_low = carry_low(job, body, name, src, dst, slot, phase, target_rack, target_slot, log, timing,
                                            place_slot)
                        outcome, placed_at, q_end = res_low
                        if outcome.startswith("operator"):
                            if "returned to its source slot" in outcome:      # D59 (amended)
                                actions.append("returned_to_source")
                                if outcome.startswith("operator notified"):
                                    actions.append("operator_notified")
                                    log("operator_notified", message=outcome)
                                    break
                            actions.append("operator")
                            break
                        # Re-seat: a tube that hung by its cap can enter its hole askew. Look, then pick it up
                        # again with a normal cap grasp and place it again, as an ordinary transfer (T013).
                        actions.append("reseat")
                        log("reseat", rack=placed_at[0], slot=list(placed_at[1]))
                        q_end = job.park(q_end, "reseat")
                        return transfer(job, placed_at[0], placed_at[0], placed_at[1], q_end, None, name,
                                        (t_start, timing, steps, actions))
                if action == "put_back":
                    ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
                    watch.carrying = False
                    p.attached = None
                    _, seat = tr.slot_pose(src, slot)
                    p.set_body_pos(body, seat)
                    job.contents[(src, tuple(slot))] = name
                    q = retreat(c, ex, timing, {body})
                    log("put_back_retreat", pinch_z=round(pinch_z(c, d), 4), retreat=timing.get("retreat"))
                    q = job.park(q, "put_back")
                    img = job.measure(src, slot)
                    fused = fusion.fuse_seated(img, seated_top(src))
                    nxt, aim = recovery.after_put_back(img, seated_top(src), cap_mm, mem, name)
                    log("put_back_check", image=img, fused=fused, next=nxt, aim_m=aim)
                    actions.append(nxt)
                    if nxt == "regrasp":
                        cap_off = aim
                        ex.tripped = []
                        ex.weak_grip = False
                        sup.reset_grip()
                        watch.reset(body)
                        continue
                    outcome = "operator called after put_back"
                    break
                # operator: stop where we are, keep the fingers closed, no further motion
                outcome = "operator called"
                q_end = arm_q(c, d)
                break
            actions.append("operator")
            outcome = f"operator called: {h.gate}"
            q_end = retreat(c, ex, timing, {body})
            break
    job.end_faults()
    return finish(job, name, src, dst, slot, placed_at, outcome, actions, steps, timing, t_start), q_end


def finish(job, name, src, dst, slot, placed_at, outcome, actions, steps, timing, t_start):
    """Settle and score against ground truth (scoring only)."""
    c, d, ex, watch = job.cell, job.d, job.ex, job.watch
    others = {n: c.tube_pos(d, n) for n in c.tube_body if n != name}
    robot_cycle = d.time - t_start           # T011: the cycle without the scoring settle below
    watch.phase = "settle"
    ex.seconds(SETTLE_AFTER_S)
    pos = c.tube_pos(d, name)
    out = {"tube": name, "outcome": outcome, "actions": actions, "placed_at": list(placed_at) if placed_at else None,
           "tube_final_pos_m": np.round(pos, 4).tolist(), "tilt_deg": round(c.tube_tilt_deg(d, name), 2),
           "robot_contact_steps": watch.robot_steps, "robot_contact_steps_by_phase": watch.by_phase,
           "cycle_s": round(d.time - t_start, 3), "timing": timing, "steps": steps,
           **({"robot_cycle_s": round(robot_cycle, 3)} if (FAST or REPORT_ROBOT_CYCLE) else {}),
           "pinch_to_tube_m": round(float(np.linalg.norm(
               c.planner._place(arm_q(c, d)).site_xpos[c.planner.site] - pos)), 3)}
    if placed_at:
        seat = true_seat(job, *placed_at)
        xy = float(np.linalg.norm(pos[:2] - seat[:2])) * 1000
        z = float(pos[2] - seat[2]) * 1000
        out.update({"seat_xy_err_mm": round(xy, 2), "seat_z_err_mm": round(z, 2),
                    "seated": bool(xy <= SEAT_XY_MM and abs(z) <= SEAT_Z_MM and out["tilt_deg"] <= SEAT_TILT_DEG)})
    if "returned_to_source" in actions:      # D59: the tube's seat in its own source slot (scoring only)
        seat = true_seat(job, src, slot)
        xy = float(np.linalg.norm(pos[:2] - seat[:2])) * 1000
        z = float(pos[2] - seat[2]) * 1000
        out.update({"returned_seat_xy_err_mm": round(xy, 2), "returned_seat_z_err_mm": round(z, 2),
                    "returned_seated": bool(xy <= SEAT_XY_MM and abs(z) <= SEAT_Z_MM
                                            and out["tilt_deg"] <= SEAT_TILT_DEG)})
    moves = {n: float(np.linalg.norm(c.tube_pos(d, n) - q)) * 1000 for n, q in others.items()}
    out["max_neighbour_move_during_settle_mm"] = round(max(moves.values()), 2)
    return out


def true_seat(job, rack, slot):
    """Ground-truth seat of a slot, including any injected rack shift (scoring only)."""
    rt, centre, _ = cfg.RACKS[rack]
    moved = getattr(job, "true_moved", {}).get(rack)
    if moved is not None:            # T022 (D53): the rack was moved during the job: (centre x, y, yaw)
        lx, ly = slot_xy(rt, (0.0, 0.0), *slot)
        cx, cy, yaw = moved
        return np.array([cx + math.cos(yaw) * lx - math.sin(yaw) * ly, cy + math.sin(yaw) * lx + math.cos(yaw) * ly,
                         rt.base_t + 0.0005])
    x, y = slot_xy(rt, centre, *slot)
    sx, sy = job.true_shift.get(rack, (0.0, 0.0))
    return np.array([x + sx, y + sy, rt.base_t + 0.0005])


def new_job(cell, correct=True, shift=None):
    job = Job(cell, correct)
    job.true_shift = {}
    m, d = cell.model, job.d
    m.body_pos[:] = cell.nominal_body_pos
    if shift:
        rack, dxy = shift
        m.body_pos[m.body(rack).id, :2] += dxy
        for n, b in cell.tube_body.items():
            if n.startswith(f"tube_{rack}_"):
                a = m.jnt_qposadr[m.body_jntadr[b]]
                d.qpos[a:a + 2] += dxy
        job.true_shift[rack] = dxy
        mujoco.mj_forward(m, d)
    return job


def neighbour_moves(job, before, exclude):
    c, d = job.cell, job.d
    moves = {n: float(np.linalg.norm(c.tube_pos(d, n) - q)) * 1000 for n, q in before.items() if n not in exclude}
    worst = max(moves, key=moves.get)
    return round(moves[worst], 2), worst if moves[worst] >= 0.01 else None


def check_clean(cell, limit):
    job = new_job(cell)
    q, offsets = job.start()
    log = []
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                if limit is not None and len(log) >= limit:
                    break
                before = {n: cell.tube_pos(job.d, n) for n in cell.tube_body}
                started = time.perf_counter()
                try:
                    res, q = transfer(job, src, dst, (i, j), q)
                except PlanError as exc:
                    log.append({"tube": f"tube_{src}_{i}_{j}", "success": False, "error": f"PlanError: {exc}"})
                    break
                res["max_neighbour_move_mm"], res["worst_neighbour"] = neighbour_moves(job, before, {res["tube"]})
                res["success"] = bool(res["outcome"] == "placed" and res.get("seated") and not res["actions"]
                                      and res["robot_contact_steps"] == 0
                                      and res["max_neighbour_move_mm"] <= NEIGHBOUR_MOVE_MM)
                res["wall_s"] = round(time.perf_counter() - started, 2)
                log.append(res)
                print(f"  clean {res['tube']}: {'ok' if res['success'] else 'FAIL'} {res['outcome']}, "
                      f"actions {res['actions'] or 'none'}, cycle {res['cycle_s']} s", flush=True)
    try:
        job.park(q, "final")
        final = {"pending_after_final": len(job.pending)}
    except PlanError as exc:
        final = {"error": f"PlanError: {exc}"}
    audit = [{"slot": k, **v} for k, v in job.audit.items()]
    cycles = [r["cycle_s"] for r in log if "cycle_s" in r]
    out = {"attempted": len(log), "succeeded": sum(r["success"] for r in log),
           "recovery_actions": sum(bool(r.get("actions")) for r in log),
           "rack_offsets": offsets, "corrections_applied": sum(v["applied"] for v in offsets.values()),
           "cycle_s": {"mean": round(float(np.mean(cycles)), 3), "min": min(cycles), "max": max(cycles)}
           if cycles else None,
           "final": final, "audit_seated": sum(a["state"] == "seated" for a in audit), "audit_slots": len(audit),
           "captures": job.captures, "memory_records": len(job.mem.records), "memory_chain_ok": job.mem.verify(),
           "transfers": log}
    job.close()
    return out


def run_case(cell, case, correct=True):
    label, fault, src, dst, slot, extra = case
    shift = extra if fault == "shifted" else None
    job = new_job(cell, correct, shift)
    m, d = cell.model, job.d
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    if fault == "missing":
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
        d.qpos[a:a + 7] = [-0.70, 0.70, 0.0, 1, 0, 0, 0]
    if fault == "blocked":
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[extra]]]
        _, seat = tr.slot_pose(dst, slot)
        d.qpos[a:a + 7] = [*seat, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    q, offsets = job.start()
    before = {n: cell.tube_pos(d, n) for n in cell.tube_body}
    res, q = transfer(job, src, dst, slot, q, fault)
    res["max_neighbour_move_mm"], res["worst_neighbour"] = neighbour_moves(job, before, {res["tube"]})
    res["case"], res["fault"], res["correct"] = label, fault, correct
    res["rack_offsets"] = {k: v for k, v in offsets.items() if v.get("verdict") != "within deadband"}
    res["expected"] = EXPECTED[label]
    if fault == "blocked":
        _, seat = tr.slot_pose(dst, slot)
        res["blocker_move_mm"] = round(float(np.linalg.norm(cell.tube_pos(d, extra) - seat)) * 1000, 2)
        res["blocker_tilt_deg"] = round(cell.tube_tilt_deg(d, extra), 2)
    if fault in ("slip_carry", "slip_lift"):   # reported, not judged: whether the tube hangs on or falls depends on timing
        res["tube_still_held"] = bool(res["pinch_to_tube_m"] < 0.15)   # tube origin (its base) within a tube length of the pinch
    ok = res["outcome"] == EXPECTED[label] and res["robot_contact_steps"] == 0
    if res.get("placed_at"):
        ok = ok and res.get("seated", False)
    if fault == "blocked":
        ok = ok and res["blocker_move_mm"] <= NEIGHBOUR_MOVE_MM
    if fault in FOLLOW_UP:
        nxt = (slot[0], slot[1] + 1)
        follow, q = transfer(job, src, dst, nxt, q)
        follow["ok"] = bool(follow["outcome"] == "placed" and follow.get("seated") and follow["robot_contact_steps"] == 0)
        res["follow_up"] = {k: follow[k] for k in ("tube", "outcome", "seated", "robot_contact_steps", "cycle_s",
                                                   "seat_xy_err_mm", "ok") if k in follow}
        ok = ok and follow["ok"]
    if res["outcome"] != "operator called":     # not while the operator has the arm (a tube held after a hold trip)
        try:
            job.park(q, "final")
        except PlanError as exc:
            res["final_error"] = f"PlanError: {exc}"
        res["audit"] = [{"slot": k, "state": v["state"], "reasons": v["reasons"], "tube": v["tube"]}
                        for k, v in job.audit.items()]
        if res.get("placed_at"):
            key = f"{res['placed_at'][0]} {res['placed_at'][1][0]} {res['placed_at'][1][1]}"
            res["audit_placed"] = job.audit.get(key, {}).get("state")
            ok = ok and res["audit_placed"] == "seated"
    res["as_expected"] = bool(ok) if EXPECTED[label] is not None else None
    res["memory_records"], res["memory_chain_ok"] = len(job.mem.records), job.mem.verify()
    job.close()
    return res


def check_faults(cell):
    out = []
    for case in FAULT_CASES:
        arms = (True, False) if case[1] == "shifted" else (True,)
        for correct in arms:
            r = run_case(cell, case, correct)
            out.append(r)
            print(f"  {r['case']:15s} {'' if correct else '(no correction) '}{r['outcome']}; actions {r['actions']}; "
                  f"seated {r.get('seated')}; contacts {r['robot_contact_steps']}; as expected {r['as_expected']}; "
                  f"cycle {r['cycle_s']} s", flush=True)
    main = [r for r in out if r["correct"] and r["expected"] is not None]
    return {"as_expected": sum(r["as_expected"] for r in main), "cases": len(main), "results": out}


def main():
    args = sys.argv[1:]
    limit = None
    if "--clean-limit" in args:
        k = args.index("--clean-limit")
        limit = int(args[k + 1])
        del args[k:k + 2]
    if len(args) != 1:
        sys.exit("usage: t007_recovery_check.py <run directory> [--clean-limit N]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results, holder = {}, {}

    def setup():
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        cell.nominal_body_pos = cell.model.body_pos.copy()
        holder["cell"] = cell
        return {"recovery": {"low_trip_m": recovery.LOW_TRIP_M, "deadband_mm": recovery.DEADBAND_MM,
                             "clamp_mm": recovery.CLAMP_MM, "spare": recovery.SPARE,
                             "empty_gap_below_mm": recovery.EMPTY_GAP_BELOW_MM,
                             "regrasp_offset_mm": recovery.REGRASP_OFFSET_MM},
                "faults": [[c[0], c[1], c[2], c[3], list(c[4]), c[5]] for c in FAULT_CASES],
                "expected": EXPECTED, "slip_window_s": SLIP_WINDOW_S, "clean_limit": limit}

    record(results, "setup", setup)
    cell = holder.get("cell")
    if cell is not None:
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        record(results, "open_grip", lambda: measure_open_grip(cell))
        record(results, "clean", lambda: check_clean(cell, limit))
        record(results, "faults", lambda: check_faults(cell))
    (out / "recovery_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    cl = results.get("clean", {}).get("value") or {}
    fa = results.get("faults", {}).get("value") or {}
    total = limit if limit is not None else 36
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; clean transfers succeeded: "
          f"{cl.get('succeeded', 0)}/{total}, recovery actions on clean: {cl.get('recovery_actions', 'n/a')}, "
          f"corrections applied on clean: {cl.get('corrections_applied', 'n/a')}, camera audit seated: "
          f"{cl.get('audit_seated', 0)}/{cl.get('audit_slots', 0)}; faults as expected: "
          f"{fa.get('as_expected', 0)}/{fa.get('cases', 0)}" + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
