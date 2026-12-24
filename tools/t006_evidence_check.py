"""T006 evidence check: the earlier supervisor's V0.1 core (without Astra) on clean transfers and injected faults.

Usage: .venv/bin/python tools/t006_evidence_check.py <run directory> [--clean-limit N]
(--clean-limit is for development only; the task runs all 36 clean transfers.)
Every check records "ok" or its exact error in evidence_check.json; nothing raises.

Per transfer, the supervisor works through these checkpoints:
  pre_pick   overhead depth camera: is the source slot occupied by a cap of the right size?
  grasp      finger gap after closing (T005 gate)
  (hold)     finger gap every 10 ms from grasp to release (T005 monitor)
  pre_place  after the lift, overhead camera: is the destination slot free? (and the tube still held)
  (lower)    shoulder/elbow effort on the way down (T005 monitor)
  release    T005 release gate
  audit      every camera capture re-checks earlier placements that were not yet confirmed seated;
             a final capture from the park pose (out of the camera's view) audits every placed slot.
Evidence goes through fusion (supervisor/fusion.py), is recorded in a hash-chained memory
(supervisor/memory.py), and the guard (supervisor/guard.py) decides each step.
Faults (labelled, injected by this harness only): missing, slip, blocked, as in T005.
Simulator ground truth is used here only to score.
"""
import json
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
import vision  # noqa: E402
from arm_control import V_TRANSIT  # noqa: E402
from cell import slot_xy  # noqa: E402
from memory import Memory  # noqa: E402
from planner import PlanError, Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration, ctrl_for_gap, record  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, arm_q, grip_q, measure_open_grip  # noqa: E402
from t004_transfer_check import (NEIGHBOUR_MOVE_MM, PAIRS, SEAT_TILT_DEG, SEAT_XY_MM, SEAT_Z_MM,  # noqa: E402
                                 SPEED, cart_v)
from t005_gates_check import (CLOSE_HOLD_S, CLOSE_RAMP_S, OPEN_HOLD_S, OPEN_RAMP_S, SETTLE_AFTER_S,  # noqa: E402
                              Halt, new_episode, retreat)
import transfer as tr  # noqa: E402

FAULT_CASES = (
    ("missing", "r15_src", "r15_dst", (1, 2), None),
    ("missing", "r50_src", "r50_dst", (1, 1), None),
    ("slip", "r15_src", "r15_dst", (1, 2), None),
    ("slip", "r50_src", "r50_dst", (1, 1), None),
    ("blocked", "r15_src", "r15_dst", (1, 2), "tube_r15_src_3_5"),
    ("blocked", "r50_src", "r50_dst", (1, 1), "tube_r50_src_2_3"),
)
# Where each fault must now be caught (checkpoint of the first guard stop or monitor trip).
EXPECTED = {"missing": "pre_pick", "slip": "hold", "blocked": "pre_place"}


def rack_geom(rack):
    rt, centre, _ = cfg.RACKS[rack]
    seated_top = rt.base_t + 0.0005 + rt.tube.length
    return rt, centre, seated_top


def measure(cam, rack, slot):
    rt, centre, seated_top = rack_geom(rack)
    return cam.measure_slot(slot_xy(rt, centre, *slot), rt.grid_z, rt.pitch / 2 - 0.001, seated_top)


class Session:
    """One supervised episode: camera, memory and the guard's record."""

    def __init__(self, cell, supervised=True):
        self.cell = cell
        self.d, self.sup, self.watch, self.ex = new_episode(cell, supervised)
        name, _, _, _, size = cfg.SUPERVISOR_CAMERA
        self.cam = vision.OverheadCamera(cell.model, name, size)
        self.mem = Memory()
        self.pending = []          # placed slots not yet confirmed seated: (rack, slot, tube)
        self.audit = {}            # "rack i j" -> fused seated result (latest)
        self.captures = 0

    def capture(self, label):
        self.cam.capture(self.d)
        self.captures += 1
        still = []
        for rack, slot, tube in self.pending:
            fused = fusion.fuse_seated(measure(self.cam, rack, slot), rack_geom(rack)[2])
            self.audit[f"{rack} {slot[0]} {slot[1]}"] = {**fused, "at": label, "tube": tube}
            if fused["state"] == "unclear":
                still.append((rack, slot, tube))
            else:
                self.mem.set_slot(rack, slot, "placed" if fused["state"] == "seated" else fused["state"])
                self.mem.append({"checkpoint": "audit", "rack": rack, "slot": list(slot), "tube": tube,
                                 "fused": fused, "t": round(self.d.time, 3)})
        self.pending = still

    def close(self):
        self.cam.close()


def transfer(s, src, dst, slot, q_from, fault=None):
    c, d, ex, sup, mem, watch, p = s.cell, s.d, s.ex, s.sup, s.mem, s.watch, s.cell.planner
    rt = cfg.RACKS[src][0]
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    body = c.tube_body[name]
    cap_mm = rt.tube.cap_od * 1000
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq_open = c.open_grip[rt.tube.name]
    watch.reset(body)
    ex.tripped = []
    others = {n: c.tube_pos(d, n) for n in c.tube_body if n != name}
    t_start, timing, stops, evidence = d.time, {}, [], {}
    d.ctrl[c.grip_act] = open_ctrl
    q_end, outcome, saved_friction = q_from, "placed", None

    def stop(checkpoint, decision):
        stops.append({"checkpoint": checkpoint, **decision})

    try:
        # pre_pick: the source slot, seen from above before the arm moves.
        s.capture("pre_pick")
        img = measure(s.cam, src, slot)
        fused = fusion.fuse_pre_pick(img, cap_mm)
        g = guard.decide("pre_pick", fused)
        evidence["pre_pick"] = {"image": img, "fused": fused, "guard": g}
        mem.append({"checkpoint": "pre_pick", "tube": name, "image": img, "fused": fused, "guard": g,
                    "t": round(d.time, 3)})
        if g["decision"] != "continue":
            stop("pre_pick", g)
            mem.set_slot(src, slot, "empty" if fused["state"] == "source_empty" else "skipped")
            p.set_body_pos(body, [9.0, 9.0, -1.0])
            outcome = "skipped before moving"
            raise Halt("pre_pick")

        pick = tr.plan_pick(p, body, src, slot, q_from, gq_open)
        ex.run(pick["transit"], V_TRANSIT, "transit", timing)
        ex.run(pick["approach"], cart_v(pick["approach"], tr.APPROACH_STEP, SPEED["approach"]), "approach", timing)
        ex.run(pick["descend"], cart_v(pick["descend"], tr.FINE_STEP, SPEED["descend"]), "descend", timing)
        ex.grip(open_ctrl, 255.0, CLOSE_RAMP_S, CLOSE_HOLD_S, "close", timing)

        gap = sup.finger_gap_mm(arm_q(c, d), grip_q(c, d))
        fused = fusion.fuse_grasp(sup.grasp(arm_q(c, d), grip_q(c, d), cap_mm, d.time), round(gap, 2))
        g = guard.decide("grasp", fused)
        evidence["grasp"] = {"gap_mm": round(gap, 2), "fused": fused, "guard": g}
        mem.append({"checkpoint": "grasp", "tube": name, "fused": fused, "guard": g, "t": round(d.time, 3)})
        if g["decision"] != "continue":
            stop("grasp", g)
            ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
            mem.set_slot(src, slot, "skipped")
            p.set_body_pos(body, [9.0, 9.0, -1.0])
            q_end = retreat(c, ex, timing, {body})
            outcome = "skipped after grasp"
            raise Halt("grasp")

        if fault == "slip":
            saved_friction = c.model.geom_friction[:, 0].copy()
            for gid in range(c.model.ngeom):
                if c.model.geom_bodyid[gid] == body or c.model.geom_bodyid[gid] in c.gripper_bodies:
                    c.model.geom_friction[gid, 0] = 0.0
        q_grasp = pick["descend"][-1]
        p.attach(body, q_grasp)
        mem.set_slot(src, slot, "empty")
        watch.carrying = True
        ex.hold_cap, ex.next_hold = cap_mm, d.time
        lift = tr.plan_lift(p, src, slot, q_grasp, grip_q(c, d))
        ex.run(lift, cart_v(lift, tr.FINE_STEP, SPEED["lift"]), "lift", timing)

        # pre_place: the destination slot, seen from above while the arm is over the source rack.
        s.capture("pre_place")
        img = measure(s.cam, dst, slot)
        hold_ok = not any(t[0] == "hold" for t in ex.tripped)
        fused = fusion.fuse_pre_place(hold_ok, img)
        g = guard.decide("pre_place", fused)
        evidence["pre_place"] = {"image": img, "fused": fused, "guard": g}
        mem.append({"checkpoint": "pre_place", "tube": name, "image": img, "fused": fused, "guard": g,
                    "t": round(d.time, 3)})
        if g["decision"] != "continue":
            stop("pre_place", g)
            mem.set_slot(dst, slot, "blocked" if fused["state"] == "destination_blocked" else mem.slot(dst, slot))
            outcome = f"halted: {fused['state']}"
            raise Halt("pre_place")

        place = tr.plan_place(p, dst, slot, lift[-1], grip_q(c, d))
        ex.run(place["transit"], V_TRANSIT, "place_transit", timing)
        sup.reset_lower()
        ex.lowering, ex.lower_ok = True, True
        ex.run(place["approach"], cart_v(place["approach"], tr.APPROACH_STEP, SPEED["place_approach"]),
               "place_approach", timing)
        ex.run(place["lower"], cart_v(place["lower"], tr.FINE_STEP, SPEED["lower"]), "lower", timing)
        ex.lowering = False
        rel_ok = sup.release(arm_q(c, d), grip_q(c, d), cap_mm, d.time, ex.lower_ok)
        fused = {"state": "released_ok" if rel_ok else "release_unsafe", "reasons": []}
        g = guard.decide("release", fused)
        evidence["release"] = {"fused": fused, "guard": g}
        mem.append({"checkpoint": "release", "tube": name, "fused": fused, "guard": g, "t": round(d.time, 3)})
        if g["decision"] != "continue":
            stop("release", g)
            outcome = "halted: release unsafe"
            raise Halt("release")
        ex.hold_cap = None
        ex.grip(255.0, open_ctrl, OPEN_RAMP_S, OPEN_HOLD_S, "open", timing)
        watch.carrying = False
        _, seat = tr.slot_pose(dst, slot)
        p.detach(seat)
        mem.set_slot(dst, slot, "placed_unverified")
        s.pending.append((dst, slot, name))
        retract = tr.plan_retract(p, body, dst, slot, place["lower"][-1], gq_open)
        ex.run(retract, cart_v(retract, tr.FINE_STEP, SPEED["retract"]), "retract", timing)
        q_end = retract[-1]
    except Halt as h:
        if not stops and h.gate in ("hold", "lower"):
            stops.append({"checkpoint": h.gate, "decision": "halt", "state": "monitor trip"})
            mem.append({"checkpoint": h.gate, "tube": name, "trip": [list(t) for t in ex.tripped],
                        "t": round(d.time, 3)})
            outcome = f"halted: {h.gate} monitor"
        if h.gate in ("hold", "lower", "pre_place", "release"):
            q_end = retreat(c, ex, timing, {body})
        elif h.gate == "pre_pick":
            q_end = q_from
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
    first = stops[0]["checkpoint"] if stops else None
    out = {"tube": name, "to": f"{dst} {list(slot)}", "fault": fault, "outcome": outcome,
           "first_stop": first, "stops": stops, "monitor_trips": [list(t) for t in ex.tripped],
           "evidence": evidence, "seated": bool(seated), "seat_xy_err_mm": round(xy_err, 2),
           "seat_z_err_mm": round(z_err, 2), "tilt_deg": round(tilt, 2), "tube_final_pos_m": np.round(pos, 4).tolist(),
           "max_neighbour_move_mm": round(moves[worst], 2), "worst_neighbour": worst if moves[worst] >= 0.01 else None,
           "robot_contact_steps": watch.robot_steps, "robot_contact_steps_by_phase": watch.by_phase,
           "cycle_s": round(d.time - t_start, 3), "timing": timing}
    out["success"] = bool(seated and moves[worst] <= NEIGHBOUR_MOVE_MM and watch.robot_steps == 0 and not stops)
    return out, q_end


def park_and_audit(s, q_from):
    """Move to the park pose, out of the overhead camera's view, and audit every placed slot."""
    p, c = s.cell.planner, s.cell
    try:
        q_park, _ = p.solve(tr.PARK_PINCH, tr.down(), q_from, grip_q(c, s.d))
        path = p.joint_path(q_from, q_park, grip_q(c, s.d))
        s.ex.run(path, V_TRANSIT, "transit", {})
    except PlanError as exc:
        return {"error": f"PlanError: {exc}"}
    s.capture("final")
    return {"pending_after_final": len(s.pending)}


def score_audit(s):
    """Compare the camera's seated verdicts with simulator ground truth (scoring only)."""
    rows = []
    for key, a in s.audit.items():
        rack, i, j = key.split()
        _, seat = tr.slot_pose(rack, (int(i), int(j)))
        pos = s.cell.tube_pos(s.d, a["tube"])
        truth = (float(np.linalg.norm(pos[:2] - seat[:2])) * 1000 <= SEAT_XY_MM
                 and abs(float(pos[2] - seat[2])) * 1000 <= SEAT_Z_MM
                 and s.cell.tube_tilt_deg(s.d, a["tube"]) <= SEAT_TILT_DEG)
        rows.append({"slot": key, "tube": a["tube"], "camera": a["state"], "truth_seated": bool(truth),
                     "agree": (a["state"] == "seated") == truth and a["state"] != "unclear",
                     "reasons": a["reasons"], "at": a["at"]})
    return rows


def diam_range(log):
    """Measured cap diameter at pre_pick, min and max per tube size."""
    out = {}
    for r in log:
        img = r.get("evidence", {}).get("pre_pick", {}).get("image", {})
        if img.get("status") == "occupied":
            size = "15ml" if "r15" in r["tube"] else "50ml"
            lo, hi = out.get(size, (img["cap_diam_mm"], img["cap_diam_mm"]))
            out[size] = (min(lo, img["cap_diam_mm"]), max(hi, img["cap_diam_mm"]))
    return {k: list(v) for k, v in out.items()}


def check_clean(cell, limit):
    s = Session(cell)
    s.watch.phase = "start"
    s.ex.seconds(0.5)
    q, log = np.array(cfg.HOME, float), []
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                if limit is not None and len(log) >= limit:
                    break
                started = time.perf_counter()
                try:
                    res, q = transfer(s, src, dst, (i, j), q)
                except PlanError as exc:
                    log.append({"tube": f"tube_{src}_{i}_{j}", "success": False, "error": f"PlanError: {exc}"})
                    break
                res["wall_s"] = round(time.perf_counter() - started, 2)
                log.append(res)
                print(f"  clean {res['tube']}: {'ok' if res['success'] else 'FAIL'} stops "
                      f"{[x['checkpoint'] for x in res['stops']] or 'none'}, cycle {res['cycle_s']} s", flush=True)
    home = park_and_audit(s, q)
    audit = score_audit(s)
    pre_pick = [r["evidence"]["pre_pick"]["image"] for r in log if "pre_pick" in r.get("evidence", {})]
    pre_place = [r["evidence"]["pre_place"]["image"] for r in log if "pre_place" in r.get("evidence", {})]
    cycles = [r["cycle_s"] for r in log if "cycle_s" in r]
    out = {"attempted": len(log), "succeeded": sum(r["success"] for r in log),
           "false_stops": sum(bool(r.get("stops")) for r in log),
           "monitor_trips": sum(bool(r.get("monitor_trips")) for r in log),
           "cycle_s": {"mean": round(float(np.mean(cycles)), 3), "min": min(cycles), "max": max(cycles)}
           if cycles else None,
           "pre_pick_cap_diam_mm": diam_range(log),
           "pre_pick_status": {k: sum(x["status"] == k for x in pre_pick) for k in ("occupied", "empty", "unknown")},
           "pre_place_status": {k: sum(x["status"] == k for x in pre_place) for k in ("occupied", "empty", "unknown")},
           "home": home, "audit_slots": len(audit),
           "audit_states": {k: sum(a["camera"] == k for a in audit)
                            for k in ("seated", "not_seated", "not_placed", "unclear")},
           "audit_agree_with_truth": sum(a["agree"] for a in audit), "audit": audit,
           "captures": s.captures, "memory_records": len(s.mem.records), "memory_chain_ok": s.mem.verify(),
           "transfers": log}
    s.close()
    return out


def check_fault(cell, fault, src, dst, slot, blocker):
    s = Session(cell)
    m, d = cell.model, s.d
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    if fault == "missing":
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
        d.qpos[a:a + 7] = [-0.70, 0.70, 0.0, 1, 0, 0, 0]
    if fault == "blocked":
        a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[blocker]]]
        _, seat = tr.slot_pose(dst, slot)
        d.qpos[a:a + 7] = [*seat, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    s.watch.phase = "start"
    s.ex.seconds(0.5)
    res, _ = transfer(s, src, dst, slot, np.array(cfg.HOME, float), fault)
    if blocker:
        _, seat = tr.slot_pose(dst, slot)
        res["blocker_move_mm"] = round(float(np.linalg.norm(cell.tube_pos(d, blocker) - seat)) * 1000, 2)
        res["blocker_tilt_deg"] = round(cell.tube_tilt_deg(d, blocker), 2)
    res["expected_checkpoint"] = EXPECTED[fault]
    res["detected_at_expected_checkpoint"] = res["first_stop"] == EXPECTED[fault]
    res["memory"] = s.mem.records
    res["memory_chain_ok"] = s.mem.verify()
    s.close()
    return res


def check_faults(cell):
    out = []
    for fault, src, dst, slot, blocker in FAULT_CASES:
        r = check_fault(cell, fault, src, dst, slot, blocker)
        out.append(r)
        print(f"  {fault:8s} {src}: first stop {r['first_stop']} (expected {r['expected_checkpoint']}), "
              f"{r['outcome']}, robot contacts {r['robot_contact_steps']}, cycle {r['cycle_s']} s", flush=True)
    return {"detected_at_expected_checkpoint": sum(r["detected_at_expected_checkpoint"] for r in out),
            "cases": out}


def main():
    args = sys.argv[1:]
    limit = None
    if "--clean-limit" in args:
        k = args.index("--clean-limit")
        limit = int(args[k + 1])
        del args[k:k + 2]
    if len(args) != 1:
        sys.exit("usage: t006_evidence_check.py <run directory> [--clean-limit N]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    results, holder = {}, {}

    def setup():
        import gates
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        holder["cell"] = cell
        name, pos, target, fovy, size = cfg.SUPERVISOR_CAMERA
        return {"camera": {"name": name, "pos": pos, "target": target, "fovy_deg": fovy, "size": size},
                "vision": {"occupied_above_m": vision.OCCUPIED_ABOVE_M,
                           "occluded_above_cap_m": vision.OCCLUDED_ABOVE_CAP_M,
                           "cap_band_m": vision.CAP_BAND_M, "min_pixels": vision.MIN_PIXELS},
                "fusion": {"cap_diam_tol_mm": fusion.CAP_DIAM_TOL_MM, "seated_top_tol_m": fusion.SEATED_TOP_TOL_M,
                           "seated_offset_mm": fusion.SEATED_OFFSET_MM},
                "gates": {"gap_low_mm": gates.GAP_LOW_MM, "gap_high_mm": gates.GAP_HIGH_MM,
                          "effort_nm": gates.EFFORT_NM, "effort_ms": gates.EFFORT_MS},
                "guard_allow": {k: sorted(v) for k, v in guard.ALLOW.items()}, "expected": EXPECTED,
                "clean_limit": limit}

    record(results, "setup", setup)
    cell = holder.get("cell")
    if cell is not None:
        record(results, "gripper_calibration", lambda: check_gripper_calibration(cell))
        record(results, "open_grip", lambda: measure_open_grip(cell))
        record(results, "clean", lambda: check_clean(cell, limit))
        record(results, "faults", lambda: check_faults(cell))
    (out / "evidence_check.json").write_text(json.dumps(results, indent=2, default=float))
    failed = [k for k, v in results.items() if not v["ok"]]
    cl = results.get("clean", {}).get("value") or {}
    fa = results.get("faults", {}).get("value") or {}
    total = limit if limit is not None else 36
    print(f"\n{len(results) - len(failed)}/{len(results)} checks ran; clean transfers succeeded: "
          f"{cl.get('succeeded', 0)}/{total}, false stops: {cl.get('false_stops', 'n/a')}, "
          f"camera audit seated: {(cl.get('audit_states') or {}).get('seated', 0)}/{cl.get('audit_slots', 0)} "
          f"(agree with truth {cl.get('audit_agree_with_truth', 0)}); faults stopped at the expected checkpoint: "
          f"{fa.get('detected_at_expected_checkpoint', 0)}/{len(FAULT_CASES)}"
          + (f"; errors: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
