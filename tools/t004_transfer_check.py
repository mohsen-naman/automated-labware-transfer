"""T004 transfer check: move every tube from r15_src to r15_dst and from r50_src to r50_dst.

Usage: .venv/bin/python tools/t004_transfer_check.py <run directory> [--limit N]
(--limit is for development only; the task runs all 36 transfers.)
Every check records "ok" or its exact error in transfer_check.json; nothing raises.

Each transfer is planned by controller/transfer.py from the controller's own belief (nominal
layout plus its task log) and executed with gravity compensation. Contacts are watched on
every simulation step. Simulator ground truth (tube poses, contacts) is used here only to score.
"""
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
from arm_control import V_CARTESIAN, V_TRANSIT, waypoint_seconds  # noqa: E402
from planner import PlanError, Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration, ctrl_for_gap, record  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, arm_q, grip_q, measure_open_grip  # noqa: E402
import transfer as tr  # noqa: E402

PAIRS = (("r15_src", "r15_dst"), ("r50_src", "r50_dst"))

# Convergence tolerance (rad, largest arm joint error) before the next phase starts, and the cap on waiting.
TOL = {"transit": 0.02, "approach": 0.005, "descend": 0.001, "lift": 0.02,
       "place_transit": 0.02, "place_approach": 0.005, "lower": 0.001, "retract": 0.02,
       "put_back": 0.001,     # T011 phase 4: a weak-grip put-back into the source hole
       "tilt_up": 0.005, "tilt_transit": 0.02, "tilt_show": 0.005}   # T022 (V2): the tilt check's moves
# Pinch speed (m/s) on straight segments: fast away from caps, slow where fingers or tube pass neighbours.
SPEED = {"approach": 0.25, "descend": V_CARTESIAN, "lift": 0.25,
         "place_approach": 0.25, "lower": V_CARTESIAN, "retract": 0.25}
WAIT_MAX_S = 1.0
CLOSE_RAMP_S, CLOSE_HOLD_S = 0.3, 0.3
OPEN_RAMP_S, OPEN_HOLD_S = 0.15, 0.3
SETTLE_AFTER_S = 0.2

# Success criteria for one transfer, fixed in docs/tasks/T004-transfer.md before the run.
SEAT_XY_MM, SEAT_Z_MM, SEAT_TILT_DEG = 2.0, 2.0, 3.0
NEIGHBOUR_MOVE_MM = 2.0


class Watch:
    """Per-transfer contact accounting, called on every simulation step."""

    def __init__(self, cell):
        self.cell, self.m = cell, cell.model
        self.robot = cell.planner.robot
        self.reset(None)

    def reset(self, target):
        self.target = target
        self.phase = None
        self.carrying = False
        self.robot_steps = self.carried_steps = 0
        self.by_phase, self.carried_by_phase, self.first, self.first_carried = {}, {}, None, None

    def __call__(self, d):
        robot = carried = False
        hit = hit_c = None
        for c in d.contact[:d.ncon]:
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            for a, b in ((b1, b2), (b2, b1)):
                if a in self.robot and b not in self.robot and b != self.target:
                    robot, hit = True, hit or (self.m.body(a).name, self.m.body(b).name)
                if self.carrying and a == self.target and b not in self.robot:
                    carried, hit_c = True, hit_c or (self.m.body(a).name, self.m.body(b).name)
        if robot:
            self.robot_steps += 1
            self.by_phase[self.phase] = self.by_phase.get(self.phase, 0) + 1
            self.first = self.first or [*hit, round(d.time, 3), self.phase]
        if carried:
            self.carried_steps += 1
            self.carried_by_phase[self.phase] = self.carried_by_phase.get(self.phase, 0) + 1
            self.first_carried = self.first_carried or [*hit_c, round(d.time, 3), self.phase]


def run(cell, watch, d, path, v_max, phase, timing):
    """Send each configuration for as long as v_max allows, then wait for the phase's tolerance."""
    watch.phase = phase
    t0 = d.time
    q_prev = arm_q(cell, d)
    for q in path:
        d.ctrl[cell.arm_act] = q
        cell.step(d, waypoint_seconds(q_prev, q, v_max, cell.model.opt.timestep), watch)
        q_prev = q
    waited = 0.0
    while np.max(np.abs(arm_q(cell, d) - path[-1])) > TOL[phase] and waited < WAIT_MAX_S:
        cell.step(d, 0.005, watch)
        waited += 0.005
    timing[phase] = {"s": round(d.time - t0, 3), "wait_s": round(waited, 3),
                     "err_rad": round(float(np.max(np.abs(arm_q(cell, d) - path[-1]))), 5)}


def cart_v(path, step, speed):
    """Joint speed limit that moves the pinch at about `speed` along a path of `step`-metre segments."""
    dq = max(float(np.max(np.abs(b - a))) for a, b in zip(path, path[1:])) if len(path) > 1 else 0.01
    return max(dq, 1e-4) * speed / step


def ramp_grip(cell, watch, d, start, end, ramp_s, hold_s, phase, timing):
    watch.phase = phase
    t0 = d.time
    n = max(1, int(round(ramp_s / 0.02)))
    for k in range(1, n + 1):
        d.ctrl[cell.grip_act] = start + (end - start) * k / n
        cell.step(d, ramp_s / n, watch)
    cell.step(d, hold_s, watch)
    timing[phase] = {"s": round(d.time - t0, 3)}


def transfer(cell, watch, d, src, dst, slot, q_from):
    rt = cfg.RACKS[src][0]
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    body = cell.tube_body[name]
    p = cell.planner
    open_ctrl = ctrl_for_gap(cell, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq_open = cell.open_grip[rt.tube.name]
    watch.reset(body)
    others = {n: cell.tube_pos(d, n) for n in cell.tube_body if n != name}
    t_start, timing = d.time, {}
    d.ctrl[cell.grip_act] = open_ctrl          # open to cap + 2 x clearance before every pick

    pick = tr.plan_pick(p, body, src, slot, q_from, gq_open)
    run(cell, watch, d, pick["transit"], V_TRANSIT, "transit", timing)
    run(cell, watch, d, pick["approach"], cart_v(pick["approach"], tr.APPROACH_STEP, SPEED["approach"]), "approach", timing)
    run(cell, watch, d, pick["descend"], cart_v(pick["descend"], tr.FINE_STEP, SPEED["descend"]), "descend", timing)
    ramp_grip(cell, watch, d, open_ctrl, 255.0, CLOSE_RAMP_S, CLOSE_HOLD_S, "close", timing)

    q_grasp = pick["descend"][-1]
    p.attach(body, q_grasp)
    watch.carrying = True
    lift = tr.plan_lift(p, src, slot, q_grasp, grip_q(cell, d))
    run(cell, watch, d, lift, cart_v(lift, tr.FINE_STEP, SPEED["lift"]), "lift", timing)
    lifted_z = cell.tube_pos(d, name)[2]

    place = tr.plan_place(p, dst, slot, lift[-1], grip_q(cell, d))
    run(cell, watch, d, place["transit"], V_TRANSIT, "place_transit", timing)
    run(cell, watch, d, place["approach"], cart_v(place["approach"], tr.APPROACH_STEP, SPEED["place_approach"]), "place_approach", timing)
    run(cell, watch, d, place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
    ramp_grip(cell, watch, d, 255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
    watch.carrying = False

    _, seat = tr.slot_pose(dst, slot)
    p.detach(seat)
    q_release = place["lower"][-1]
    retract = tr.plan_retract(p, body, dst, slot, q_release, gq_open)
    run(cell, watch, d, retract, cart_v(retract, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
    watch.phase = "settle"
    cell.step(d, SETTLE_AFTER_S, watch)

    pos = cell.tube_pos(d, name)
    xy_err = float(np.linalg.norm(pos[:2] - seat[:2])) * 1000
    z_err = float(pos[2] - seat[2]) * 1000
    tilt = cell.tube_tilt_deg(d, name)
    moves = {n: float(np.linalg.norm(cell.tube_pos(d, n) - q)) * 1000 for n, q in others.items()}
    worst = max(moves, key=moves.get)
    seated = xy_err <= SEAT_XY_MM and abs(z_err) <= SEAT_Z_MM and tilt <= SEAT_TILT_DEG
    result = {"tube": name, "fill": next(t["fill"] for t in cell.info["tubes"] if t["name"] == name),
              "to": f"{dst} {list(slot)}", "seated": bool(seated),
              "seat_xy_err_mm": round(xy_err, 2), "seat_z_err_mm": round(z_err, 2), "tilt_deg": round(tilt, 2),
              "lifted_z_m": round(float(lifted_z), 4),
              "max_neighbour_move_mm": round(moves[worst], 2),
              "worst_neighbour": worst if moves[worst] >= 0.01 else None,
              "robot_contact_steps": watch.robot_steps, "robot_contact_steps_by_phase": watch.by_phase,
              "first_robot_contact": watch.first, "carried_contact_steps": watch.carried_steps,
              "carried_contact_steps_by_phase": watch.carried_by_phase, "first_carried_contact": watch.first_carried,
              "cycle_s": round(d.time - t_start, 3), "timing": timing}
    result["success"] = bool(seated and moves[worst] <= NEIGHBOUR_MOVE_MM and watch.robot_steps == 0)
    return result, retract[-1]


def check_transfers(cell, limit):
    d = mujoco.MjData(cell.model)
    cell.set_arm(d, cfg.HOME, 0.0, teleport=True)
    watch = Watch(cell)
    watch.reset(None)
    watch.phase = "start"
    cell.step(d, 0.5, watch)
    start_contacts = watch.robot_steps
    q = np.array(cfg.HOME, float)
    log = []
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                if limit is not None and len(log) >= limit:
                    break
                started = time.perf_counter()
                try:
                    res, q = transfer(cell, watch, d, src, dst, (i, j), q)
                except PlanError as exc:
                    log.append({"tube": f"tube_{src}_{i}_{j}", "success": False, "error": f"PlanError: {exc}"})
                    print(f"  {src} {i},{j}: PlanError: {exc}", flush=True)
                    return summarise(cell, d, log, start_contacts, aborted=True)
                res["wall_s"] = round(time.perf_counter() - started, 2)
                log.append(res)
                print(f"  {res['tube']} -> {res['to']}: {'ok' if res['success'] else 'FAIL'} "
                      f"cycle {res['cycle_s']} s, seat xy {res['seat_xy_err_mm']} mm z {res['seat_z_err_mm']} mm, "
                      f"tilt {res['tilt_deg']}, robot contacts {res['robot_contact_steps']}, "
                      f"carried contacts {res['carried_contact_steps']}", flush=True)
    cell.final = d
    return summarise(cell, d, log, start_contacts, aborted=False)


def summarise(cell, d, log, start_contacts, aborted):
    done = [r for r in log if "cycle_s" in r]
    cycles = [r["cycle_s"] for r in done]
    final = {}
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        n_ok = 0
        for i in range(rt.nx):
            for j in range(rt.ny):
                pos = cell.tube_pos(d, f"tube_{src}_{i}_{j}")
                _, seat = tr.slot_pose(dst, (i, j))
                n_ok += bool(np.linalg.norm(pos - seat) * 1000 <= SEAT_XY_MM + SEAT_Z_MM)
        final[dst] = {"tubes_within_seat_tolerance": n_ok, "slots": rt.nx * rt.ny}
    return {"aborted": aborted, "attempted": len(log), "succeeded": sum(r["success"] for r in log),
            "seated": sum(r.get("seated", False) for r in log),
            "robot_contact_steps_total": sum(r.get("robot_contact_steps", 0) for r in log),
            "carried_contact_steps_total": sum(r.get("carried_contact_steps", 0) for r in log),
            "start_settle_robot_contact_steps": start_contacts,
            "cycle_s": {"mean": round(float(np.mean(cycles)), 3), "min": round(float(np.min(cycles)), 3),
                        "max": round(float(np.max(cycles)), 3)} if cycles else None,
            "sim_time_s": round(d.time, 2), "final_state": final, "transfers": log}


def main():
    args = sys.argv[1:]
    limit = None
    if "--limit" in args:
        k = args.index("--limit")
        limit = int(args[k + 1])
        del args[k:k + 2]
    if len(args) != 1:
        sys.exit("usage: t004_transfer_check.py <run directory> [--limit N]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results, holder = {}, {}

    def setup():
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        holder["cell"] = cell
        return {"plan_margin_mm": PLAN_MARGIN * 1000, "transit_z_m": tr.TRANSIT_Z,
                "grasp_yaw_deg": round(float(np.degrees(tr.GRASP_YAW)), 1), "release_gap_mm": tr.RELEASE_GAP * 1000,
                "tolerances_rad": TOL, "speeds_m_s": SPEED, "v_transit_rad_s": V_TRANSIT, "limit": limit,
                "criteria": {"seat_xy_mm": SEAT_XY_MM, "seat_z_mm": SEAT_Z_MM, "seat_tilt_deg": SEAT_TILT_DEG,
                             "neighbour_move_mm": NEIGHBOUR_MOVE_MM, "robot_contact_steps": 0}}

    record(results, "setup", setup)
    cell = holder.get("cell")
    if cell is not None:
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        record(results, "open_grip", lambda: measure_open_grip(cell))
        record(results, "transfers", lambda: check_transfers(cell, limit))
        if getattr(cell, "final", None) is not None:
            record(results, "renders", lambda: [cell.render(cell.final, cell.out / f"end_{n}.png", n)
                                                for n, _, _ in cfg.CAMERAS])
    (out / "transfer_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    t = results.get("transfers", {}).get("value") or {}
    total = limit if limit is not None else sum(cfg.RACKS[s][0].nx * cfg.RACKS[s][0].ny for s, _ in PAIRS)
    cyc = t.get("cycle_s") or {}
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; transfers succeeded: "
          f"{t.get('succeeded', 0)}/{total}; seated: {t.get('seated', 0)}/{total}; "
          f"mean cycle {cyc.get('mean')} s" + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
