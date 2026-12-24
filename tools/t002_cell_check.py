"""T002 cell check: build, settle, render, reach, gripper calibration, grasp tests.

Usage: .venv/bin/python tools/t002_cell_check.py <run directory>
Every check records "ok" or its exact error in cell_check.json; nothing raises.
Simulator ground truth is used here only to score the checks.
"""
import json
import math
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import cell_config as cfg  # noqa: E402
from cell import build_cell, slot_xy  # noqa: E402
from ik import ArmIK  # noqa: E402

CASES = (  # (label, rack, slot): fills follow cfg.FILLS by slot index
    ("15ml_full", "r15_src", (1, 2)),
    ("15ml_empty", "r15_src", (1, 3)),
    ("50ml_full", "r50_src", (1, 1)),
    ("50ml_empty", "r50_src", (1, 2)),
)


def record(results, name, fn):
    started = time.perf_counter()
    try:
        results[name] = {"ok": True, "value": fn()}
    except Exception as exc:  # noqa: BLE001
        results[name] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "trace": traceback.format_exc(limit=4)}
    results[name]["seconds"] = round(time.perf_counter() - started, 2)
    print(f"[{'ok' if results[name]['ok'] else 'FAIL'}] {name} ({results[name]['seconds']} s)", flush=True)


class Cell:
    def __init__(self, out_dir):
        self.out = out_dir
        started = time.perf_counter()
        self.model, self.info = build_cell()
        self.compile_s = time.perf_counter() - started
        (out_dir / "cell.xml").write_text(self.info["xml"])
        m = self.model
        self.ik = ArmIK(m, cfg.PINCH_SITE, cfg.ARM_JOINTS)
        self.arm_act = [m.actuator(a).id for a in cfg.ARM_ACTUATORS]
        self.grip_act = m.actuator(cfg.GRIPPER_ACTUATOR).id
        self.pinch = m.site(cfg.PINCH_SITE).id
        self.tube_body = {t["name"]: m.body(t["name"]).id for t in self.info["tubes"]}
        self.gripper_bodies = {b for b in range(m.nbody) if m.body(b).name.startswith("gripper/")}
        self.arm_bodies = {m.body(n).id for n in ("shoulder_link", "upper_arm_link", "forearm_link",
                                                  "wrist_1_link", "wrist_2_link", "wrist_3_link")}
        self.pads = (m.geom("gripper/left_pad1").id, m.geom("gripper/right_pad1").id)
        self.calibration = None

    def fresh(self, q=cfg.HOME, grip=0.0):
        data = mujoco.MjData(self.model)
        self.set_arm(data, q, grip, teleport=True)
        return data

    def set_arm(self, data, q, grip, teleport=False):
        if teleport:
            data.qpos[self.ik.qadr] = q
            data.qvel[self.ik.dadr] = 0
        data.ctrl[self.arm_act] = q
        data.ctrl[self.grip_act] = grip
        if teleport:
            mujoco.mj_forward(self.model, data)

    def step(self, data, seconds, watch=None):
        for _ in range(max(1, int(round(seconds / self.model.opt.timestep)))):
            mujoco.mj_step(self.model, data)
            if watch is not None:
                watch(data)

    def tube_pos(self, data, name):
        return data.xpos[self.tube_body[name]].copy()

    def tube_tilt_deg(self, data, name):
        z = data.xmat[self.tube_body[name]].reshape(3, 3)[:, 2]
        return math.degrees(math.acos(max(-1.0, min(1.0, z[2]))))

    def grasp_z(self, rack):
        rt = cfg.RACKS[rack][0]
        return rt.base_t + 0.0005 + rt.tube.length - rt.tube.cap_h / 2

    def render(self, data, path, camera):
        with mujoco.Renderer(self.model, height=cfg.RENDER_SIZE[1], width=cfg.RENDER_SIZE[0]) as r:
            r.update_scene(data, camera=camera)
            Image.fromarray(r.render()).save(path)
        return path.name


def check_build(cell):
    m = cell.model
    data = cell.fresh()
    started = time.perf_counter()
    cell.step(data, 0.5)
    rate = int(0.5 / m.opt.timestep / (time.perf_counter() - started))
    return {"nq": m.nq, "nv": m.nv, "nu": m.nu, "nbody": m.nbody, "ngeom": m.ngeom, "tubes": len(cell.info["tubes"]),
            "compile_s": round(cell.compile_s, 3), "timestep_s": m.opt.timestep, "steps_per_s": rate,
            "realtime_factor": round(rate * m.opt.timestep, 1)}


def check_settle(cell):
    data = cell.fresh()
    start = {n: cell.tube_pos(data, n) for n in cell.tube_body}
    cell.step(data, 1.0)
    drift = {n: float(np.linalg.norm((cell.tube_pos(data, n) - start[n])[:2])) for n in cell.tube_body}
    tilt = {n: cell.tube_tilt_deg(data, n) for n in cell.tube_body}
    cell.settled = data
    worst = max(drift, key=drift.get)
    return {"max_xy_drift_mm": round(drift[worst] * 1000, 2), "worst_tube": worst,
            "max_tilt_deg": round(max(tilt.values()), 2), "tubes_tilted_over_5deg": sum(v > 5 for v in tilt.values())}


def check_renders(cell):
    data = getattr(cell, "settled", None) or cell.fresh()
    return [cell.render(data, cell.out / f"camera_{name}.png", name) for name, _, _ in cfg.CAMERAS]


def check_reach(cell):
    out = {}
    for rack, (rt, centre, _) in cfg.RACKS.items():
        z = cell.grasp_z(rack)
        ok, worst_pos, worst_rot, failed = 0, 0.0, 0.0, []
        for i in range(rt.nx):
            for j in range(rt.ny):
                x, y = slot_xy(rt, centre, i, j)
                reached = False
                for yaw in (0.0, math.pi / 2):
                    rot = ArmIK.down_frame(yaw)
                    q1, a = cell.ik.solve_best((x, y, z + cfg.PREGRASP_LIFT), rot, cfg.HOME)
                    q2, b = cell.ik.solve_best((x, y, z), rot, cfg.HOME, prefer=q1)
                    if a["ok"] and b["ok"]:
                        reached = True
                        worst_pos = max(worst_pos, a["pos_err"], b["pos_err"])
                        worst_rot = max(worst_rot, a["rot_err"], b["rot_err"])
                        break
                ok += reached
                if not reached:
                    failed.append([i, j])
        out[rack] = {"reachable": ok, "slots": rt.nx * rt.ny, "unreachable_slots": failed,
                     "worst_pos_err_mm": round(worst_pos * 1000, 3), "worst_rot_err": round(worst_rot, 5)}
    return out


def check_gripper_calibration(cell):
    rot = ArmIK.down_frame(0.0)
    q, info = cell.ik.solve_best((0.40, 0.0, 0.35), rot, cfg.HOME)
    if not info["ok"]:
        raise RuntimeError(f"no IK pose for calibration: {info}")
    table = []
    for ctrl in range(0, 256, 25):
        data = cell.fresh(q, ctrl)
        cell.step(data, 0.6)
        y_axis = data.site_xmat[cell.pinch].reshape(3, 3)[:, 1]
        centre_gap = abs(float(np.dot(data.geom_xpos[cell.pads[0]] - data.geom_xpos[cell.pads[1]], y_axis)))
        table.append({"ctrl": ctrl, "inner_gap_mm": round((centre_gap - cfg.PAD_THICKNESS) * 1000, 2)})
    cell.calibration = table
    return table


def ctrl_for_gap(cell, gap):
    table = cell.calibration or []
    if len(table) < 2:
        return 0.0
    gaps = np.array([row["inner_gap_mm"] for row in table]) / 1000
    ctrls = np.array([row["ctrl"] for row in table], float)
    order = np.argsort(gaps)
    return float(np.interp(gap, gaps[order], ctrls[order]))


def grasp_case(cell, label, rack, slot):
    rt, centre, _ = cfg.RACKS[rack]
    target = f"tube_{rack}_{slot[0]}_{slot[1]}"
    x, y = slot_xy(rt, centre, *slot)
    z = cell.grasp_z(rack)
    rot = ArmIK.down_frame(0.0)
    open_ctrl = ctrl_for_gap(cell, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)

    q_pre, info = cell.ik.solve_best((x, y, z + cfg.PREGRASP_LIFT), rot, cfg.HOME)
    if not info["ok"]:
        raise RuntimeError(f"pregrasp unreachable: {info}")
    data = cell.fresh(q_pre, open_ctrl)
    cell.step(data, 0.5)
    others = {n: cell.tube_pos(data, n) for n in cell.tube_body if n != target}
    hits = {"neighbour_tube_steps": 0, "arm_contact_steps": 0, "first": None}
    target_id = cell.tube_body[target]

    def watch(d):
        neighbour = arm = False
        for c in d.contact[:d.ncon]:
            b1, b2 = cell.model.geom_bodyid[c.geom1], cell.model.geom_bodyid[c.geom2]
            for a, b in ((b1, b2), (b2, b1)):
                if a in cell.gripper_bodies and b in cell.tube_body.values() and b != target_id:
                    neighbour = True
                if a in cell.arm_bodies and b not in cell.arm_bodies and b not in cell.gripper_bodies:
                    arm = True
            if (neighbour or arm) and hits["first"] is None:
                hits["first"] = [cell.model.body(b1).name, cell.model.body(b2).name, round(d.time, 3)]
        hits["neighbour_tube_steps"] += neighbour
        hits["arm_contact_steps"] += arm

    def move(z0, z1, prefer):
        q = prefer
        for k in range(1, 11):
            q, inf = cell.ik.solve_best((x, y, z0 + (z1 - z0) * k / 10), rot, cfg.HOME, prefer=q)
            if not inf["ok"]:
                raise RuntimeError(f"waypoint {k} unreachable: {inf}")
            data.ctrl[cell.arm_act] = q
            cell.step(data, 0.06, watch)
        return q

    q_grasp = move(z + cfg.PREGRASP_LIFT, z, q_pre)
    cell.step(data, 0.2, watch)
    for k in range(1, 16):
        data.ctrl[cell.grip_act] = open_ctrl + (255 - open_ctrl) * k / 15
        cell.step(data, 0.02, watch)
    cell.step(data, 0.5, watch)
    rel0 = cell.tube_pos(data, target) - data.site_xpos[cell.pinch]
    z0 = cell.tube_pos(data, target)[2]
    move(z, z + cfg.LIFT_HEIGHT, q_grasp)
    cell.step(data, 0.5, watch)

    rise = cell.tube_pos(data, target)[2] - z0
    slip = float(np.linalg.norm(cell.tube_pos(data, target) - data.site_xpos[cell.pinch] - rel0))
    disturb = max(float(np.linalg.norm(cell.tube_pos(data, n) - p)) for n, p in others.items())
    result = {"tube": target, "fill": next(t["fill"] for t in cell.info["tubes"] if t["name"] == target),
              "open_ctrl": round(open_ctrl, 1), "rise_mm": round(rise * 1000, 1), "slip_mm": round(slip * 1000, 2),
              "tilt_deg": round(cell.tube_tilt_deg(data, target), 2),
              "max_neighbour_move_mm": round(disturb * 1000, 2), **hits}
    result["pass"] = (rise >= cfg.LIFT_HEIGHT - 0.02 and slip <= 0.003 and disturb <= 0.002
                      and hits["neighbour_tube_steps"] == 0)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = cell.tube_pos(data, target)
    cam.distance, cam.azimuth, cam.elevation = 0.55, 135, -25
    result["image"] = cell.render(data, cell.out / f"grasp_{label}.png", cam)
    return result


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: t002_cell_check.py <run directory>")
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results = {}
    holder = {}
    record(results, "build", lambda: holder.setdefault("cell", Cell(out)) and check_build(holder["cell"]))
    cell = holder.get("cell")
    if cell is not None:
        record(results, "settle", lambda: check_settle(cell))
        record(results, "renders", lambda: check_renders(cell))
        record(results, "reach", lambda: check_reach(cell))
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        for label, rack, slot in CASES:
            record(results, f"grasp_{label}", lambda l=label, r=rack, s=slot: grasp_case(cell, l, r, s))
    (out / "cell_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    grasp_pass = [k for k, v in results.items() if k.startswith("grasp_") and v["ok"] and v["value"]["pass"]]
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; grasp tests passed: {len(grasp_pass)}/{len(CASES)}"
          + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
