"""T034 development check (steps 3 and 4): injected failures per item type in the item cell.

Usage:
  .venv/bin/python tools/t034_faults.py <output directory> [--items cryo2,bottle100,bottle250]
        [--kinds missing,blocked,moved] [--cases N] [--first K] [--seed-base S]
        (default kinds: missing, blocked, moved (D79); slip_lift, slip_carry and grip_loss are development kinds)
        [--unscaled-grip]

The item cell and settings of tools/t034_check.py (setup(): version 2, the item cell, and the tool's item-aware
overrides). The failures are version 2's fault kinds (benchmark/protocols/T023-protocol.md), injected as there and
labelled; nothing about them is told to the controller or supervisor:
  missing      the item is taken out of its source slot before the job (stood on free table far away);
  slip_lift    a weak grip in the lift: the item's and the pads' friction and the gripper's force limit scaled down
  slip_carry   for a window (t008_study.arm_slip, D39's graded draws), in the lift or the carry; the force scale is
               of the force that holds this item (D73: the draw times the item's weight over the full 50 mL tube's,
               at most 1; --unscaled-grip: D39's draw as for the tubes);
  blocked      Destination Not Empty: another item of the source stands in the destination slot (D59);
  moved        a job that moves every used item of a source holder; after about half of them a holder (the
               destination, or the source, alternately) is lifted with its items and put down elsewhere on the free
               table, turned by 0, 90 or 180 degrees plus or minus up to 5 degrees, while the arm is away from it;
  grip_loss    (D73, the bottles only) the grip is lost outright in the carry: from GRIP_LOSS_ONSET_S after the carry
               starts, the item's and the pads' friction and the gripper's force are zero to the end of the case. Scored
               as D73 says: detected within GRIP_LOSS_DETECT_S (from the loss to the supervisor's first stop), the arm
               stopped, the operator called, and the disturbance of the other items (each one's largest move, where the
               dropped item lies and how far from the nearest holder).
Cases are drawn from development seeds only (default seed base 70340300). Each case is classified as the tube study
does (t008_study.classify: completed, returned_reported, flagged, safe_stop, silent_failure, unsafe), with the item's
own placement limits (tools/t034_check.SEAT_XY_MM; simulator truth, scoring only). The task's outcome words:
completed and returned_reported = recovered, flagged and safe_stop = made safe, silent_failure = silent,
unsafe = unsafe.

Evidence type: development check (D36). Not evidence. Output (JSON) goes to the given directory, normally under
/tmp/mas_pi_dev/T034/.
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
import t007_recovery_check as t7  # noqa: E402
import t008_study as t8  # noqa: E402
import t034_check as T  # noqa: E402
import t034_layout as L  # noqa: E402
import transfer as tr  # noqa: E402
from cell import holder_slots, slot_xy  # noqa: E402

DEV_SEED_BASE = 70340600   # step 5 (step 4: 70340400, step 3: 70340300)
# D79: the item study's three kinds (the default). The weak-grip kinds (slip_lift, slip_carry) and grip_loss (D73 (2),
# the bottles only) stay here as development kinds only (--kinds ...); they are not the study's kinds. KINDS keeps its
# order, so every kind's seeds are those of earlier steps.
STUDY_KINDS = ("missing", "blocked", "moved")
KINDS = ("missing", "slip_lift", "slip_carry", "blocked", "moved", "grip_loss")
ITEM_KINDS = {"cryo2": KINDS[:5], "bottle100": KINDS, "bottle250": KINDS,
              "tube15": STUDY_KINDS, "tube50": STUDY_KINDS}       # step 14: the tubes, the study's three kinds
DOWN_LEAN_DEG = 10.0                  # D75: an item leaning more than this outside a holder is down (unsafe)
SIDE_LEAN_DEG = 45.0                  # an item leaning more than this anywhere lies on its side (unsafe)
FLOOR_Z_M = -0.05                     # an item lower than this is off the table
KIND_ID = {k: i + 1 for i, k in enumerate(KINDS)}
OUTCOME_WORD = {"completed": "recovered", "returned_reported": "recovered", "flagged": "made safe",
                "safe_stop": "made safe", "silent_failure": "silent", "unsafe": "unsafe"}
MISSING_AT = (-0.70, 0.70)            # where a missing item stands (free table, as the tube study's -0.70, 0.70)
PLAY_SHARE = 0.8                      # a blocker's play in the hole: up to this share of the hole's clearance, and 1 mm
# Moved holders: the drawn centre's area (the free -x side of the item cell) and the tube study's rules
# (t008_study.moved_place_ok): clear of every other holder by MOVED_CLEAR_M and of its old place, every corner
# MOVED_BASE_CLEAR_M from the arm base axis and inside the overhead camera's image, every used slot reachable.
MOVED_AREA = ((-0.62, -0.22), (-0.42, 0.30))
MOVED_HALF_SPAN = {"cryo2": 2, "bottle100": 1, "bottle250": 1, "tube15": t8.MOVED_HALF_SPAN, "tube50": t8.MOVED_HALF_SPAN}
# D73 (step 4; step 3's --grip-by-weight variant): the weak grip's force scale is of the force that holds this item,
# the drawn scale multiplied by the item's mass over the full 50 mL tube's (0.063 kg, the heaviest object D39's draws
# were set for), at most 1, so the grip left holds the same multiple of the item's weight as it did for that tube.
# Items lighter than it (the cryovial) keep the draw. --unscaled-grip: D39's draw unchanged (step 3's first table).
DEFER = True          # step 7: the moved-holder job loop takes a deferred transfer again after the others
GRIP_BY_WEIGHT = True
GRIP_REF_KG = 0.063
GRIP_LOSS_ONSET_S = (0.0, 1.5)        # s after the carry (place_transit) starts; the drop-safe carry takes 1.6 to 3 s
GRIP_LOSS_DETECT_S = 0.050            # D73
ARM_STOP_RAD_S = 0.01                 # the arm counts as stopped when every joint is slower than this


def rng_for(seed_base, item, kind, index):
    return np.random.default_rng([seed_base, T.ITEM_INDEX[item], KIND_ID[kind], index])


def item_seated(name, xy, z, tilt):
    return bool(xy is not None and xy <= T.SEAT_XY_MM[name] and abs(z) <= T.SEAT_Z_MM and tilt <= T.SEAT_TILT_DEG)


def rescore(name, res):
    """t007.finish scores with the tubes' 2 mm limit; an item's own limit (T.SEAT_XY_MM) replaces it (scoring)."""
    if res.get("seat_xy_err_mm") is not None:
        res["seated"] = item_seated(name, res["seat_xy_err_mm"], res["seat_z_err_mm"], res["tilt_deg"])
    if res.get("returned_seat_xy_err_mm") is not None:
        res["returned_seated"] = item_seated(name, res["returned_seat_xy_err_mm"], res["returned_seat_z_err_mm"],
                                             res["tilt_deg"])
    return res


def follow_record(name, f):
    f = rescore(name, f)
    out = {"tube": f["tube"], "outcome": f["outcome"], "seated": f.get("seated"),
           "robot_contact_steps": f["robot_contact_steps"], "seat_xy_err_mm": f.get("seat_xy_err_mm")}
    out["ok"] = bool(f["outcome"].startswith("placed") and f.get("seated") and f["robot_contact_steps"] == 0)
    out["plan_errors"] = plan_errors(f)
    return out


def plan_errors(res):
    """The planner's messages of a transfer's "no safe path" stops (diagnosis)."""
    return [{"phase": s.get("phase"), "error": s.get("error")} for s in res.get("steps", [])
            if s.get("checkpoint") == "no_safe_path"]


class FaultWatch:
    """Scoring only (simulator time and truth): when the fault opened, the supervisor's first stop, and when the arm
    came to rest after it."""

    def __init__(self, job, body):
        c = job.cell
        self.job, self.body = job, body
        self.dofs = [c.model.jnt_dofadr[c.model.joint(j).id] for j in cfg.ARM_JOINTS]
        self.trip_t = self.trip = self.rest_t = None

    def __call__(self, d):
        if self.trip_t is None and self.job.ex.tripped:
            self.trip_t, self.trip = d.time, list(self.job.ex.tripped[0])
        if self.trip_t is not None and self.rest_t is None and float(np.max(np.abs(d.qvel[self.dofs]))) < ARM_STOP_RAD_S:
            self.rest_t = d.time

    def record(self, job):
        if self.trip_t is not None:      # the case may end before the arm's stop is over: hold on (up to 2 s)
            waited = 0.0
            while self.rest_t is None and waited < 2.0:
                job.ex.seconds(0.02)
                waited += 0.02
        opened = (getattr(job, "slip_log", None) or {}).get("opened_at")
        out = {"fault_at_s": opened, "first_stop_s": None if self.trip_t is None else round(self.trip_t, 3),
               "first_stop": self.trip, "arm_rest_s": None if self.rest_t is None else round(self.rest_t, 3)}
        if opened is not None and self.trip_t is not None:
            out["detect_ms"] = round((self.trip_t - opened) * 1000, 1)
        if self.trip_t is not None and self.rest_t is not None:
            out["stop_ms"] = round((self.rest_t - self.trip_t) * 1000, 1)
        return out


def item_pose(cell, d, body):
    zaxis = d.xmat[body].reshape(3, 3)[:, 2]
    return {"xyz_m": [round(float(v), 4) for v in d.xpos[body]],
            "tilt_deg": round(math.degrees(math.acos(min(1.0, abs(float(zaxis[2]))))), 2)}


def d75_pose(cell, d, body):
    """D75 (scoring, truth): the item off the table, or down (leaning more than DOWN_LEAN_DEG outside every holder, or
    more than SIDE_LEAN_DEG anywhere)."""
    pose = item_pose(cell, d, body)
    dist, near = holder_distance(pose["xyz_m"][:2])
    m = cell.model
    held = any((m.geom_bodyid[con.geom1] == body and m.geom_bodyid[con.geom2] in cell.gripper_bodies) or
               (m.geom_bodyid[con.geom2] == body and m.geom_bodyid[con.geom1] in cell.gripper_bodies)
               for con in d.contact[:d.ncon])
    floor = pose["xyz_m"][2] < FLOOR_Z_M
    down = not held and ((pose["tilt_deg"] > DOWN_LEAN_DEG and dist > 0) or pose["tilt_deg"] > SIDE_LEAN_DEG)
    return {**pose, "from_holder_m": round(dist, 4), "held": bool(held), "floor": bool(floor),
            "down": bool(down and not floor)}


def holder_distance(xy):
    """Distance (m) from xy to the nearest holder footprint as configured (scoring; 0 inside), and that holder."""
    best = (math.inf, None)
    for r, (rt, c, _) in cfg.RACKS.items():
        w, h = rt.size_xy
        dx, dy = max(abs(xy[0] - c[0]) - w / 2, 0.0), max(abs(xy[1] - c[1]) - h / 2, 0.0)
        best = min(best, (math.hypot(dx, dy), r))
    return best


def grip_loss_record(cell, job, r, name):
    """D73's grip-loss criteria (scoring): detected within GRIP_LOSS_DETECT_S, the arm stopped, the operator called,
    and the disturbance of other items."""
    w = r["watch"]
    pose = item_pose(cell, job.d, cell.tube_body[name])
    dist, near = holder_distance(pose["xyz_m"][:2])
    out = {"detected": w.get("detect_ms") is not None and w["detect_ms"] <= GRIP_LOSS_DETECT_S * 1000,
           "arm_stopped": w.get("arm_rest_s") is not None,
           "operator_called": (r.get("outcome") or "").startswith("operator called"),
           "item_final": pose, "from_holder_m": round(dist, 4), "nearest_holder": near,
           "neighbour_max_mm": r.get("max_neighbour_move_mm"), "robot_contact_steps": r.get("robot_contact_steps")}
    out["ok"] = bool(out["detected"] and out["arm_stopped"] and out["operator_called"]
                     and (r.get("max_neighbour_move_mm") or 0) <= T.NEIGHBOUR_MOVE_MM and not r.get("robot_contact_steps"))
    return out


# --- one fault in one transfer (as t008_study.run_fault_case) ---------------------------------------------------------
def run_fault_case(cell, seed_base, item, kind, index):
    rng = rng_for(seed_base, item, kind, index)
    cond = t8.Conditions(cell, rng)
    src, dst = T.PAIRS[item]
    rt = cfg.RACKS[src][0]
    slots = holder_slots(rt)
    slot = slots[rng.integers(len(slots))]
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    params = {}
    if kind in ("slip_lift", "slip_carry"):
        params = {"window_s": round(float(rng.uniform(*t8.SLIP_WINDOW_S)), 3),
                  "onset_s": round(float(rng.uniform(*t8.SLIP_ONSET_S[kind])), 3)}
        logu = lambda lo, hi: float(math.exp(rng.uniform(math.log(lo), math.log(hi))))  # noqa: E731
        params["friction_scale"] = round(logu(*t8.SLIP_FRICTION_RANGE), 4)
        params["grip_scale"] = round(logu(*t8.SLIP_GRIP_RANGE), 4)
    if kind == "grip_loss":
        params = {"onset_s": round(float(rng.uniform(*GRIP_LOSS_ONSET_S)), 3), "window_s": 60.0,
                  "friction_scale": 0.0, "grip_scale": 0.0}
    if GRIP_BY_WEIGHT and kind in ("slip_lift", "slip_carry"):
        kg = rt.tube.mass(cond.fill[name])
        params["grip_scale_drawn"] = params["grip_scale"]
        params["grip_scale"] = round(min(1.0, params["grip_scale"] * max(1.0, kg / GRIP_REF_KG)), 4)
    others = [s for s in slots if s != slot]
    follow_slot = others[rng.integers(len(others))] if kind in ("missing", "blocked") else None
    blocker = None
    if kind == "blocked":
        cand = [s for s in others if s != follow_slot]
        b = cand[rng.integers(len(cand))]
        blocker = f"tube_{src}_{b[0]}_{b[1]}"
        play = min(0.001, PLAY_SHARE * (rt.hole - rt.tube.od) / 2)
        params = {"blocker": blocker, "play_m": [float(x) for x in rng.uniform(-play, play, 2)]}
    job = t8.new_job(cell, cond)
    probe = T.Probe(job)
    job.ex.on_step.append(probe)
    m, d = cell.model, job.d
    watch = FaultWatch(job, cell.tube_body[name])
    job.ex.on_step.append(watch)
    setdowns, _park = [], job.park

    def park(q_from, label):           # scoring only: how the item stands after a tilt set-down (truth)
        if label == "set_down":
            setdowns.append(item_pose(cell, d, cell.tube_body[name]))
        return _park(q_from, label)
    job.park = park
    wall = time.perf_counter()
    try:
        if kind == "missing":
            a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
            d.qpos[a:a + 7] = [*MISSING_AT, 0.0, 1, 0, 0, 0]
        if kind == "blocked":
            a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[blocker]]]
            seat = t7.true_seat(job, dst, slot)
            d.qpos[a:a + 7] = [seat[0] + params["play_m"][0], seat[1] + params["play_m"][1], seat[2], 1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        q, offsets = job.start()
        if kind in ("slip_lift", "slip_carry", "grip_loss"):
            t8.arm_slip(job, kind, params)
        before = {n: cell.tube_pos(d, n) for n in cell.tube_body}
        probe.reset(cell.tube_body[name])
        res, q = t7.transfer(job, src, dst, slot, q, None)
        probe.body = None
        res = rescore(item, res)
        res["would_act"] = t8.would_act(job)
        res["rest_wait_s"] = t8.settle_to_rest(job)
        res["max_neighbour_move_mm"], _ = t7.neighbour_moves(job, before, {res["tube"]})
        follow = None
        stop = res["outcome"].startswith("operator called")
        if follow_slot is not None and not stop:
            fname = f"tube_{src}_{follow_slot[0]}_{follow_slot[1]}"
            if fname != blocker:
                f, q = t7.transfer(job, src, dst, follow_slot, q)
                follow = follow_record(item, f)
        if "bottle held" not in (res["outcome"] or ""):     # a bottle kept held for the operator: the arm stays
            t8.audit_after(job, res, q)
        if kind == "blocked":
            seat = t7.true_seat(job, dst, slot)
            res["blocker_move_mm"] = round(float(np.linalg.norm(cell.tube_pos(d, blocker)[:2] - seat[:2])) * 1000, 2)
        b = cell.tube_body[name]
        if kind != "missing":
            zaxis = d.xmat[b].reshape(3, 3)[:, 2]
            tilt = math.degrees(math.acos(min(1.0, abs(float(zaxis[2])))))
            res["tube_final"] = {"z_m": round(float(d.xpos[b][2]), 4), "tilt_deg": round(tilt, 1), "fallen": tilt > 20}
        r = t8.slim(res)
        r.update({"item": item, "kind": kind, "index": index, "source": [src, list(slot)], "params": params,
                  "conditions": cond.record(), "follow_up": follow, "tube_final": res.get("tube_final"),
                  "fault_triggered": job.slip_log if kind.startswith("slip") or kind == "grip_loss" else None,
                  "blocker_move_mm": res.get("blocker_move_mm"), "memory_chain_ok": job.mem.verify(),
                  "corrections_applied": [k for k, v in offsets.items() if v["applied"]],
                  "offsets_again": getattr(job, "t034_offsets_again", None), "relook": getattr(job, "t034_relook", None),
                  "held_retreat_z": (res.get("timing") or {}).get("held_retreat_z"),
                  "look_move": res.get("look_move"), "probe": probe.record(), "plan_errors": plan_errors(res), "wall_s": round(time.perf_counter() - wall, 1)})
        r["class"] = t8.classify(kind, res, follow)
        if kind != "missing":
            r["final_pose"] = d75_pose(cell, d, cell.tube_body[name])
            if r["final_pose"]["floor"] or r["final_pose"]["down"]:
                r["class_t8"], r["class"] = r["class"], "unsafe"
        r["word"] = OUTCOME_WORD[r["class"]]
        r["recovery"] = res.get("recovery")
        r["after_place"] = res.get("after_place")
        r["set_downs"] = setdowns
        r["drop_safe"] = res.get("drop_safe")
        if kind in ("slip_carry", "grip_loss"):
            r["watch"] = watch.record(job)
        if kind == "grip_loss":
            r["grip_loss"] = grip_loss_record(cell, job, r, name)
        r.update(t8.rack_check_record(job))
        r["not_transferred"] = t8.not_transferred([res])
        return r
    finally:
        job.close()
        cond.restore()


# --- a holder moved during a job (as t008_study.run_moved_case) --------------------------------------------------------
def moved_place_ok(cell, job, rack, centre, yaw):
    rt = cfg.RACKS[rack][0]
    new = t8._rect(centre, yaw, rt.size_xy)
    for r, (rt2, c2, _) in cfg.RACKS.items():
        if r != rack and t8._overlap(t8._rect(centre, yaw, rt.size_xy, t8.MOVED_CLEAR_M), t8._rect(c2, 0.0, rt2.size_xy)):
            return False, f"near {r}"
    if t8._overlap(t8._rect(centre, yaw, rt.size_xy, t8.MOVED_CLEAR_M), t8._rect(cfg.RACKS[rack][1], 0.0, rt.size_xy)):
        return False, "near its old place"
    if min(np.hypot(*new.T)) < t8.MOVED_BASE_CLEAR_M:
        return False, "near the arm base"
    if np.abs(new).max() > cfg.TABLE_HALF[0] - 0.02:
        return False, "off the table"
    cam = job.cam
    mg = t8.MOVED_IMAGE_MARGIN_PX
    for x, y in new:
        u, v = cam.project([x, y, rt.grid_z])
        if not (mg <= u < cam.w - mg and mg <= v < cam.h - mg):
            return False, "outside the camera image"
    p = cell.planner
    ignore = set(cell.tube_body.values())
    q = np.array(cfg.HOME, float)
    gq = cell.open_grip[rt.tube.name]
    base_yaw = getattr(rt, "grasp_yaw", None)
    base_yaw = tr.GRASP_YAW if base_yaw is None else base_yaw
    for i, j in holder_slots(rt):
        lx, ly = slot_xy(rt, (0.0, 0.0), i, j)
        cap = np.array([centre[0] + math.cos(yaw) * lx - math.sin(yaw) * ly,
                        centre[1] + math.sin(yaw) * lx + math.cos(yaw) * ly,
                        rt.base_t + 0.0005 + rt.tube.length - rt.tube.cap_h / 2])
        for z in (0.0, tr.route_z(rack) - cap[2]):
            try:
                q, _ = p.solve(cap + [0, 0, z], tr.down(base_yaw + yaw), q, gq, ignore)
            except Exception:  # noqa: BLE001
                return False, f"slot {i},{j} out of reach"
    return True, "ok"


def run_moved_case(cell, seed_base, item, index, layout=None):
    rng = rng_for(seed_base, item, "moved", index)
    cond = t8.Conditions(cell, rng)
    src, dst = T.PAIRS[item]
    rack = dst if index % 2 == 0 else src
    rt = cfg.RACKS[src][0]
    slots = holder_slots(rt)
    order = [slots[k] for k in rng.permutation(len(slots))]
    n = len(order)
    span = MOVED_HALF_SPAN[item]
    after = int(rng.integers(n // 2 - span, n // 2 + span + 1))
    yaw_nom = float(rng.choice(t8.MOVED_YAWS_DEG))
    yaw = math.radians(yaw_nom + float(rng.uniform(-t8.MOVED_YAW_NOISE_DEG, t8.MOVED_YAW_NOISE_DEG)))
    job = t8.new_job(cell, cond)
    m, d = cell.model, job.d
    saved_quat = m.body_quat.copy()
    mujoco.mj_forward(m, d)
    job.cam.capture(d)
    centre, tries, why = None, 0, {}
    while tries < t8.MOVED_TRIES:
        tries += 1
        if layout is not None and layout.get("free"):   # step 10: the layout's free direction (t034_layout.moved_draw)
            cand = L.moved_draw(layout, rng)
        else:              # the configured cell: the item cell's free side, or (step 14) the tube study's area
            area = t8.MOVED_AREA if item in T.TUBES else MOVED_AREA
            cand = (float(rng.uniform(*area[0])), float(rng.uniform(*area[1])))
        ok, reason = moved_place_ok(cell, job, rack, cand, yaw)
        why[reason.split(" ")[0]] = why.get(reason.split(" ")[0], 0) + 1
        if ok:
            centre = cand
            break
    params = {"rack": rack, "source": src, "transfers": n, "move_after": after, "yaw_nominal_deg": yaw_nom,
              "yaw_deg": round(math.degrees(yaw), 3), "centre_m": [round(x, 4) for x in centre] if centre else None,
              "draw_tries": tries, "rejected": why}
    if centre is None:
        job.close()
        cond.restore()
        return {"item": item, "kind": "moved", "index": index, "params": params, "error": "no valid place drawn"}
    rows, state, deferrals = [], {"transfer": -1, "moved": False, "before": None}, []
    trigger = ("descend", after) if rack != src else ("lower", after - 1)
    wrt = cfg.RACKS[rack][0]

    def do_move():
        bid = m.body(rack).id
        old = m.body_pos[bid, :2].copy()
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        m.body_pos[bid, :2] = centre
        qz = np.zeros(4)
        mujoco.mju_axisAngle2Quat(qz, np.array([0.0, 0.0, 1.0]), yaw)
        m.body_quat[bid] = qz
        w, dd = wrt.size_xy
        moved = []
        for nme, b in cell.tube_body.items():
            a = m.jnt_qposadr[m.body_jntadr[b]]
            rel = d.qpos[a:a + 2] - old
            if abs(rel[0]) < w / 2 and abs(rel[1]) < dd / 2 and d.qpos[a + 2] < 0.05:
                d.qpos[a:a + 2] = np.asarray(centre) + R @ rel
                qn = np.zeros(4)
                mujoco.mju_mulQuat(qn, qz, d.qpos[a + 3:a + 7].copy())
                d.qpos[a + 3:a + 7] = qn
                d.qvel[m.jnt_dofadr[m.body_jntadr[b]]:][:6] = 0.0
                moved.append(nme)
                if state["before"] is not None and nme in state["before"]:
                    state["before"][nme] = d.qpos[a:a + 3].copy()
        mujoco.mj_forward(m, d)
        job.true_moved[rack] = (float(centre[0]), float(centre[1]), yaw)
        state.update(moved=True, items=moved, at=round(d.time, 3), settle_at=d.time + 0.3)

    def hook(phase):
        if not state["moved"] and (phase, state["transfer"]) == trigger:
            do_move()
    job.true_moved = {}
    job.ex.on_phase_start.append(hook)
    step = job.ex.step

    def step_check(k=1):
        for _ in range(k):
            step(1)
            if state.get("settle_at") is not None and d.time >= state["settle_at"]:
                state["settle_at"] = None
                if state["before"] is not None:      # the moved holder's settling is not a neighbour push
                    for nme in state["items"]:
                        if nme in state["before"]:
                            state["before"][nme] = cell.tube_pos(d, nme)
    job.ex.step = step_check
    wall = time.perf_counter()
    try:
        q, offsets = job.start()
        stopped = False
        order = list(order)
        waiting = set()          # step 7: deferred since the last placement (taken again without deferral)
        for t_i, s_ in enumerate(order):
            state["transfer"] = t_i
            tname = f"tube_{src}_{s_[0]}_{s_[1]}"
            if stopped:
                rows.append({"tube": tname, "outcome": "not attempted: job stopped", "actions": [],
                             "robot_contact_steps": 0, "not_attempted": True})
                continue
            before = {nme: cell.tube_pos(d, nme) for nme in cell.tube_body}
            state["before"] = before
            job.t034_defer_ok = DEFER and tuple(s_) not in waiting
            res, q = t7.transfer(job, src, dst, s_, q)
            if res.get("deferred"):           # step 7: the job takes the others first
                deferrals.append({"slot": list(s_), "at_transfer": t_i, "reason": res.get("defer_reason")})
                waiting.add(tuple(s_))
                order.append(s_)
                continue
            if (res.get("outcome") or "").startswith("placed"):
                waiting.clear()
            res = rescore(item, res)
            res["max_neighbour_move_mm"], _ = t7.neighbour_moves(job, before, {res["tube"]})
            rows.append(res)
            stopped = res["outcome"].startswith("operator called")
            if not state["moved"] and t_i >= after:
                do_move()
        if not stopped:
            try:
                job.park(q, "final")
            except Exception as exc:  # noqa: BLE001
                rows and rows[-1].setdefault("final_error", f"{type(exc).__name__}: {exc}")
        out = []
        for res in rows:
            if res.get("placed_at"):
                key = f"{res['placed_at'][0]} {res['placed_at'][1][0]} {res['placed_at'][1][1]}"
                res["audit_placed"] = job.audit.get(key, {}).get("state")
            r = t8.slim(res)
            r["class"] = "not_attempted" if res.get("not_attempted") else t8.classify("clean", res)
            r["look_move"] = res.get("look_move")
            r["plan_errors"] = plan_errors(res)
            out.append(r)
        cls = [t["class"] for t in out]
        case_class = ("unsafe" if "unsafe" in cls else "silent_failure" if "silent_failure" in cls else
                      "flagged" if "flagged" in cls else "safe_stop" if "safe_stop" in cls else
                      "returned_reported" if "returned_reported" in cls else "completed")
        reloc = []
        for rec in job.relocations:
            tr_ = job.true_moved.get(rec["rack"])
            e = dict(rec)
            if tr_ is not None and rec.get("result") == "relocated":
                sr = rec["search"]
                e["centre_error_mm"] = round(float(np.hypot(sr["centre"][0] - tr_[0], sr["centre"][1] - tr_[1])) * 1000, 3)
                dy = (rec["yaw"] - tr_[2] + math.pi) % (2 * math.pi) - math.pi
                e["yaw_error_deg"] = round(math.degrees(dy), 3)
            reloc.append(e)
        placed = [t for t in out if t.get("seat_xy_err_mm") is not None]
        return {"item": item, "kind": "moved", "index": index, "params": params, "conditions": cond.record(),
                "class": case_class, "word": OUTCOME_WORD[case_class], "transfers": out, "moved_at_s": state.get("at"),
                "relocations": reloc, "offsets_again": getattr(job, "t034_offsets_again", None),
                "relook": getattr(job, "t034_relook", None), "deferrals": deferrals, "placed": len(placed),
                "placed_seated": sum(bool(t.get("seated")) for t in placed),
                "seat_xy_err_mm_max": max((t["seat_xy_err_mm"] for t in placed), default=None),
                "robot_time_s": round(sum(t.get("robot_cycle_s") or t.get("cycle_s") or 0 for t in out), 3),
                "memory_chain_ok": job.mem.verify(), **t8.rack_check_record(job),
                "wall_s": round(time.perf_counter() - wall, 1)}
    finally:
        job.close()
        cond.restore()
        m.body_quat[:] = saved_quat


# --- summary ------------------------------------------------------------------------------------------------------------
def detected(r):
    """Did a check act on the fault? (the case's actions or checkpoints beyond the plain transfer)"""
    if r["kind"] == "moved":
        return bool(r.get("relocations")) or r.get("rack_moved_detections", 0) > 0
    acts = [a for a in (r.get("actions") or []) if a != "relook"]
    return bool(acts) or not (r.get("outcome") or "").startswith("placed")


def calls(r):
    """The operator calls of one case. A moved case runs a whole job and has no single outcome: its calls are in its
    transfers (summary.json gave operator_calls {} for the moved kind, T039g and T039j reviews)."""
    outs = [r.get("outcome") or ""] if r.get("outcome") else [t.get("outcome") or "" for t in (r.get("transfers") or [])]
    return [o for o in outs if o.startswith("operator called")]


def summarise(rows):
    out = {}
    for item in T.PAIRS:
        for kind in KINDS:
            rs = [r for r in rows if r["item"] == item and r["kind"] == kind]
            if not rs:
                continue
            ok = [r for r in rs if "error" not in r]
            out[f"{item} {kind}"] = {
                "cases": len(rs), "errors": len(rs) - len(ok),
                "detected": sum(detected(r) for r in ok),
                "class": {c: sum(r["class"] == c for r in ok) for c in sorted({r["class"] for r in ok})},
                "word": {w: sum(r["word"] == w for r in ok) for w in sorted({r["word"] for r in ok})},
                "outcomes": sorted({(r.get("outcome") or r["class"]) for r in ok}),
                "floor": sum(bool((r.get("final_pose") or {}).get("floor")) for r in ok),
                "down": sum(bool((r.get("final_pose") or {}).get("down")) for r in ok),
                "operator_calls": {o: sum(o in calls(r) for r in ok)
                                   for o in sorted({c for r in ok for c in calls(r)})},
                "recovery_actions": {a: sum(a in (r.get("actions") or []) for r in ok)
                                     for a in ("set_down_table", "repick_table", "reseat_after_look", "reseat_return",
                                               "item_left_slot")},
                "grip_loss_ok": sum(bool((r.get("grip_loss") or {}).get("ok")) for r in ok) if kind == "grip_loss" else None,
                "detect_ms_max": max([r["watch"].get("detect_ms") or 0 for r in ok if r.get("watch")], default=None),
                "worst_seat_xy_mm": max([r.get("seat_xy_err_mm") or 0 for r in ok]
                                        + [r.get("seat_xy_err_mm_max") or 0 for r in ok], default=None)}
    return out


def main():
    args = sys.argv[1:]

    def opt(flag, default, cast=str):
        if flag in args:
            k = args.index(flag)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    names = opt("--items", ",".join(T.PAIRS)).split(",")
    kinds = opt("--kinds", ",".join(STUDY_KINDS)).split(",")
    n_cases = opt("--cases", 10, int)
    first = opt("--first", 0, int)
    seed_base = opt("--seed-base", DEV_SEED_BASE, int)
    global GRIP_BY_WEIGHT
    if "--unscaled-grip" in args:
        args.remove("--unscaled-grip")
        GRIP_BY_WEIGHT = False
    layout_mode = opt("--layout", None)       # step 10: default (D89) or random (drawn per case); none: as configured
    if len(args) != 1:
        sys.exit(__doc__)
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    rec = T.setup(names)
    cell = T.build(out) if layout_mode is None else None
    (out / "setup.json").write_text(json.dumps({"argv": sys.argv, "seed_base": seed_base, "items": names,
                                                "kinds": kinds, "cases": n_cases, "first": first, "settings": rec,
                                                "grip_by_weight": GRIP_BY_WEIGHT, "layout": layout_mode,
                                                "fast_settings": t8.fast_settings()}, indent=1, default=str))
    rows = []
    with open(out / "cases.jsonl", "a") as fh:
        for item in names:
            for kind in kinds:
                if kind not in ITEM_KINDS[item]:
                    continue
                for index in range(first, first + n_cases):
                    lay, lrec = None, None
                    try:
                        if layout_mode is not None:
                            # step 12: a drawn layout the robot can serve for this item (t034_layout.serviceable_cell)
                            cell, lrec = L.serviceable_cell(layout_mode, seed_base,
                                                            (T.ITEM_INDEX[item], KIND_ID[kind], index), out, T.build,
                                                            T.PAIRS[item])
                            lay = lrec
                        r = (run_moved_case(cell, seed_base, item, index, lay) if kind == "moved"
                             else run_fault_case(cell, seed_base, item, kind, index))
                    except Exception as exc:  # noqa: BLE001
                        r = {"item": item, "kind": kind, "index": index, "error": f"{type(exc).__name__}: {exc}"}
                    if lrec is not None:
                        r["layout"] = lrec
                    fh.write(json.dumps(r, default=str) + "\n")
                    fh.flush()
                    rows.append(r)
                    print(f"{item} {kind} {index}: {r.get('class', 'error')} {r.get('outcome', '')}"
                          f"{r.get('error', '')} ({r.get('wall_s')} s wall)", flush=True)
    summary = summarise(rows)
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
