"""T003 grasp check: planned reach over all slots, then the four T002 grasp tests with planned motion.

Usage: .venv/bin/python tools/t003_grasp_check.py <run directory>
Every check records "ok" or its exact error in grasp_check.json; nothing raises.

Motion: start at HOME, joint-space move to a transit pose above the target, straight descent to
pregrasp and grasp, close, straight lift. Every planned configuration is in the elbow-up,
wrist-down family and clear of the nominal world (controller/planner.py). Contacts are watched
on every simulation step from t = 0, including the initial settle.
Simulator ground truth (tube poses, contacts) is used here only to score.
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
from cell import slot_xy  # noqa: E402
from ik import ArmIK  # noqa: E402
from arm_control import (CONVERGE_MAX_S, CONVERGE_TOL, V_CARTESIAN, V_TRANSIT,  # noqa: E402
                         gravity_compensate, waypoint_seconds)
from planner import PlanError, Planner  # noqa: E402
from t002_cell_check import CASES, Cell, check_gripper_calibration, ctrl_for_gap, record  # noqa: E402

TRANSIT_Z = 0.30          # pinch height for moves between racks (tube tops are at about 0.125 m)
PLAN_MARGIN = 0.002       # planning clearance between robot geoms and the world
SETTLE_S = 0.5
GRASP_YAW = math.pi / 4   # fingers close along the rack diagonal, where neighbouring caps are sqrt(2) x pitch apart


class GravCell(Cell):
    """The T002 cell, stepped with gravity compensation on the arm joints."""

    def step(self, data, seconds, watch=None):
        for _ in range(max(1, int(round(seconds / self.model.opt.timestep)))):
            gravity_compensate(data, self.ik.dadr)
            mujoco.mj_step(self.model, data)
            if watch is not None:
                watch(data)


class Trial:
    """One grasp attempt with step-by-step contact accounting."""

    def __init__(self, cell, target=None):
        self.cell, m = cell, cell.model
        self.target_id = cell.tube_body.get(target) if target else None
        self.tubes = set(cell.tube_body.values())
        self.robot = cell.planner.robot
        self.phase = "settle"
        self.counts = {"neighbour_tube_steps": 0, "arm_contact_steps": 0, "robot_contact_steps": 0}
        self.by_phase = {}
        self.first = None
        self.m = m

    def watch(self, d):
        neighbour = arm = robot = False
        hit = None
        for c in d.contact[:d.ncon]:
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            for a, b in ((b1, b2), (b2, b1)):
                if a not in self.robot or b in self.robot:
                    continue
                if a in self.cell.gripper_bodies and b in self.tubes and b != self.target_id:
                    neighbour = True          # T002 definition
                if a in self.cell.arm_bodies:
                    arm = True                # T002 definition
                if b != self.target_id:
                    robot = True              # T003: any robot body against anything but the target
                    hit = hit or (self.m.body(a).name, self.m.body(b).name)
        self.counts["neighbour_tube_steps"] += neighbour
        self.counts["arm_contact_steps"] += arm
        self.counts["robot_contact_steps"] += robot
        if robot:
            self.by_phase[self.phase] = self.by_phase.get(self.phase, 0) + 1
            if self.first is None:
                self.first = [*hit, round(d.time, 3), self.phase]


def arm_q(cell, d):
    return d.qpos[cell.ik.qadr].copy()


def grip_q(cell, d):
    return d.qpos[cell.planner.grip_qadr].copy()


def open_grip_state(cell, ctrl):
    """Gripper joint positions after settling at `ctrl` (robot proprioception, used for planning)."""
    d = cell.fresh(cfg.HOME, ctrl)
    cell.step(d, 0.6)
    return grip_q(cell, d)


def measure_open_grip(cell):
    """Open gripper state per tube type: ctrl for cap + 2 x clearance, and the settled joint positions."""
    cell.open_grip, out = {}, {}
    for rt, _, _ in cfg.RACKS.values():
        ctrl = ctrl_for_gap(cell, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
        cell.open_grip[rt.tube.name] = open_grip_state(cell, ctrl)
        out[rt.tube.name] = {"ctrl": round(ctrl, 1), "joint_q": np.round(cell.open_grip[rt.tube.name], 4).tolist()}
    return out


def plan_slot(cell, rack, slot, q_from, gq):
    """Plan transit, pregrasp and grasp for one slot; returns the paths and key configurations."""
    rt, centre, filled = cfg.RACKS[rack]
    x, y = slot_xy(rt, centre, *slot)
    z = cell.grasp_z(rack)
    rot = ArmIK.down_frame(GRASP_YAW)
    ignore = {cell.model.body(f"tube_{rack}_{slot[0]}_{slot[1]}").id} if filled else set()
    p = cell.planner
    q_transit, _ = p.solve((x, y, TRANSIT_Z), rot, q_from, gq, ignore)
    transit = p.joint_path(q_from, q_transit, gq, ignore)
    approach = p.cartesian_path((x, y, TRANSIT_Z), (x, y, z + cfg.PREGRASP_LIFT), rot, q_transit, 0.01, gq, ignore)
    descend = p.cartesian_path((x, y, z + cfg.PREGRASP_LIFT), (x, y, z), rot, approach[-1], 0.004, gq, ignore)
    return {"xyz": (x, y, z), "rot": rot, "ignore": ignore, "transit": transit, "approach": approach,
            "descend": descend}


def check_planned_reach(cell):
    out = {}
    for rack, (rt, _, _) in cfg.RACKS.items():
        gq = cell.open_grip[rt.tube.name]
        ok, failed = 0, []
        for i in range(rt.nx):
            for j in range(rt.ny):
                try:
                    plan_slot(cell, rack, (i, j), np.array(cfg.HOME), gq)
                    ok += 1
                except PlanError as exc:
                    failed.append({"slot": [i, j], "error": str(exc)[:200]})
        out[rack] = {"planned": ok, "slots": rt.nx * rt.ny, "failed": failed}
    return out


def run(cell, trial, d, path, v_max, phase):
    """Send each configuration for as long as v_max allows, then wait until the arm converges."""
    trial.phase = phase
    q_prev = arm_q(cell, d)
    for q in path:
        d.ctrl[cell.arm_act] = q
        cell.step(d, waypoint_seconds(q_prev, q, v_max, cell.model.opt.timestep), trial.watch)
        q_prev = q
    waited = 0.0
    while np.max(np.abs(arm_q(cell, d) - path[-1])) > CONVERGE_TOL and waited < CONVERGE_MAX_S:
        cell.step(d, 0.01, trial.watch)
        waited += 0.01
    return {"err_rad": round(float(np.max(np.abs(arm_q(cell, d) - path[-1]))), 5), "wait_s": round(waited, 2)}


def cartesian_v(path, step):
    """Joint speed limit that moves the pinch at about V_CARTESIAN along a path of `step`-metre segments."""
    dq = max(float(np.max(np.abs(b - a))) for a, b in zip(path, path[1:])) if len(path) > 1 else 0.01
    return max(dq, 1e-4) * V_CARTESIAN / step


def grasp_case(cell, label, rack, slot):
    rt, _, _ = cfg.RACKS[rack]
    target = f"tube_{rack}_{slot[0]}_{slot[1]}"
    open_ctrl = ctrl_for_gap(cell, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq = cell.open_grip[rt.tube.name]
    plan = plan_slot(cell, rack, slot, np.array(cfg.HOME), gq)
    x, y, z = plan["xyz"]

    trial = Trial(cell, target)
    d = mujoco.MjData(cell.model)
    cell.set_arm(d, cfg.HOME, open_ctrl, teleport=True)
    cell.step(d, SETTLE_S, trial.watch)
    others = {n: cell.tube_pos(d, n) for n in cell.tube_body if n != target}

    track = {}
    track["transit"] = run(cell, trial, d, plan["transit"], V_TRANSIT, "transit")
    track["approach"] = run(cell, trial, d, plan["approach"], cartesian_v(plan["approach"], 0.01), "approach")
    track["descend"] = run(cell, trial, d, plan["descend"], cartesian_v(plan["descend"], 0.004), "descend")
    trial.phase = "close"
    cell.step(d, 0.2, trial.watch)
    for k in range(1, 16):
        d.ctrl[cell.grip_act] = open_ctrl + (255 - open_ctrl) * k / 15
        cell.step(d, 0.02, trial.watch)
    cell.step(d, 0.5, trial.watch)
    rel0 = cell.tube_pos(d, target) - d.site_xpos[cell.pinch]
    z0 = cell.tube_pos(d, target)[2]

    lift = cell.planner.cartesian_path((x, y, z), (x, y, z + cfg.LIFT_HEIGHT), plan["rot"], arm_q(cell, d), 0.004,
                                       grip_q(cell, d), plan["ignore"])
    track["lift"] = run(cell, trial, d, lift, cartesian_v(lift, 0.004), "lift")
    trial.phase = "hold"
    cell.step(d, 0.5, trial.watch)

    rise = cell.tube_pos(d, target)[2] - z0
    slip = float(np.linalg.norm(cell.tube_pos(d, target) - d.site_xpos[cell.pinch] - rel0))
    disturb = {n: float(np.linalg.norm(cell.tube_pos(d, n) - p)) for n, p in others.items()}
    worst = max(disturb, key=disturb.get)
    result = {"tube": target, "fill": next(t["fill"] for t in cell.info["tubes"] if t["name"] == target),
              "open_ctrl": round(open_ctrl, 1), "q_transit": np.round(plan["transit"][-1], 3).tolist(),
              "q_grasp": np.round(plan["descend"][-1], 3).tolist(),
              "waypoints": {k: len(plan[k]) for k in ("transit", "approach", "descend")} | {"lift": len(lift)},
              "tracking": track,
              "rise_mm": round(rise * 1000, 1), "slip_mm": round(slip * 1000, 2),
              "tilt_deg": round(cell.tube_tilt_deg(d, target), 2),
              "max_neighbour_move_mm": round(disturb[worst] * 1000, 2), "worst_neighbour": worst,
              **trial.counts, "robot_contact_steps_by_phase": trial.by_phase, "first": trial.first,
              "sim_time_s": round(d.time, 3)}
    # T002 criteria, unchanged.
    result["pass"] = bool(rise >= cfg.LIFT_HEIGHT - 0.02 and slip <= 0.003 and disturb[worst] <= 0.002
                          and trial.counts["neighbour_tube_steps"] == 0)
    # T003 stricter reading: also no robot contact with anything but the target tube.
    result["pass_strict"] = bool(result["pass"] and trial.counts["robot_contact_steps"] == 0)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = cell.tube_pos(d, target)
    cam.distance, cam.azimuth, cam.elevation = 0.55, 135, -25
    result["image"] = cell.render(d, cell.out / f"grasp_{label}.png", cam)
    return result


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: t003_grasp_check.py <run directory>")
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results, holder = {}, {}

    def setup():
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        holder["cell"] = cell
        home_hits = cell.planner.collisions(np.array(cfg.HOME))
        return {"plan_margin_mm": PLAN_MARGIN * 1000, "transit_z_m": TRANSIT_Z,
                "grasp_yaw_deg": math.degrees(GRASP_YAW), "home_in_family": cell.planner.in_family(cfg.HOME),
                "home_collisions": home_hits}

    record(results, "setup", setup)
    cell = holder.get("cell")
    if cell is not None:
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        record(results, "open_grip", lambda: measure_open_grip(cell))
        record(results, "planned_reach", lambda: check_planned_reach(cell))
        for label, rack, slot in CASES:
            record(results, f"grasp_{label}", lambda l=label, r=rack, s=slot: grasp_case(cell, l, r, s))
    (out / "grasp_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    grasps = {k: v["value"] for k, v in results.items() if k.startswith("grasp_") and v["ok"]}
    reach = results.get("planned_reach", {}).get("value", {})
    planned = sum(r["planned"] for r in reach.values())
    slots = sum(rt.nx * rt.ny for rt, _, _ in cfg.RACKS.values())
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; planned slots: {planned}/{slots}; "
          f"grasp tests passed: {sum(g['pass'] for g in grasps.values())}/{len(CASES)} "
          f"(strict: {sum(g['pass_strict'] for g in grasps.values())}/{len(CASES)})"
          + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
