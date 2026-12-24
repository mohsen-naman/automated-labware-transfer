"""T034 step 2 development check: clean supervised transfers of cryovials and media bottles in the item cell.

Usage:
  .venv/bin/python tools/t034_check.py <output directory> [--items cryo2,bottle100,bottle250] [--transfers N]
        [--seed-base S] [--no-place-offset]
  .venv/bin/python tools/t034_check.py <output directory> --camera-sweep [--rounds R] [--seed-base S]

The item cell (controller/items.py, cell_config.ITEM_CELL) with the version 2 settings
(t008_study.apply_study("V2")), the T013 carry-low rescue off (it does not apply to items, design note section 6).
Each job draws its conditions as the tube studies do (t008_study.Conditions: rack jitter, play in the hole, fill,
friction) and moves up to PER_JOB items from the type's source rack to the same slots of its destination rack with
the existing t007.transfer. Per transfer it records, from simulator truth (scoring only):
  placement error (base centre to the true seat), seat height, tilt, against the item's limits (SEAT_XY_MM);
  simulated time; the lowest gripper force between grasp and release relative to the D40 reference; in-hand creep
  (the item's displacement in the pinch frame between the confirmed grasp and the release); the peak lowering
  effort; the finger gap at the grasp; gate trips; robot contacts; non-pad gripper contact with the carried item;
  neighbours moved; the camera audit's verdict and its cap-centre error.
--camera-sweep: the overhead camera's cryovial measurement error, static: cryovials stood in the destination rack at
known offsets from their slot centres (upright, no physics), measured from the park pose; the measured centre offset
against the true one, and the false-alarm and miss rates of candidate audit limits.

Evidence type: development check (D36). Not evidence; development seed bases only (default 70340000).
Output (JSON) goes to the given directory, normally under /tmp/mas_pi_dev/T034/.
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
import t008_study as t8  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import t005_gates_check as t5  # noqa: E402
import transfer as tr  # noqa: E402
from planner import PlanError  # noqa: E402
import items  # noqa: E402
import fusion  # noqa: E402
import recovery  # noqa: E402
from arm_control import gravity_compensate  # noqa: E402
from cell import holder_slots  # noqa: E402
from gates import EFFORT_JOINTS  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, arm_q, grip_q, measure_open_grip  # noqa: E402

DEV_SEED_BASE = 70340000
PAIRS = {"cryo2": ("c2_src", "c2_dst"), "bottle100": ("b100_src", "b100_dst"), "bottle250": ("b250_src", "b250_dst")}
PER_JOB = {"cryo2": 10, "bottle100": 5, "bottle250": 5}
SEAT_XY_MM = {"cryo2": 1.5, "bottle100": 2.0, "bottle250": 2.0}     # coordinator decision 3 (the holes' clearance)
SEAT_Z_MM, SEAT_TILT_DEG, NEIGHBOUR_MOVE_MM = 2.0, 3.0, 2.0
CARRY_PHASES = ("lift", "place_transit", "place_approach", "lower")
ITEM_INDEX = {"cryo2": 0, "bottle100": 1, "bottle250": 2}
# Step 14 (D100): the 15 and 50 mL tubes in the tube cell, version 2 as registered (t008_study.apply_study("V2"), the
# V2-15 and V2-50 studies' switches; no item setting, no item override), through the same job loop, probe and layout
# rules as the items. Their transfers move a tube to the same slot of the destination rack (as t008_study does), 10 per
# job (the V2-15 and V2-50 jobs' size), scored with the tubes' 2 mm limit (t007.finish). A run is tubes only or items
# only: the two cells are different models.
TUBES = ("tube15", "tube50")
PAIRS.update(tube15=("r15_src", "r15_dst"), tube50=("r50_src", "r50_dst"))
PER_JOB.update(tube15=10, tube50=10)
SEAT_XY_MM.update(tube15=2.0, tube50=2.0)
ITEM_INDEX.update(tube15=3, tube50=4)


def tube_run(names):
    """True for a tubes-only run, False for an items-only run; a mixed list is refused."""
    kinds = {n in TUBES for n in names}
    if len(kinds) != 1:
        sys.exit(f"--items: tubes ({', '.join(TUBES)}) and items cannot run in one process: {names}")
    return kinds.pop()


# --- settings -------------------------------------------------------------------------------------------------------
def setup(names=None):
    """Version 2's switches, then the item cell. The tool's two development-only substitutions are recorded.
    Step 14: for the tubes (names all in TUBES), version 2's switches only: the tube cell as the registered V2-15 and
    V2-50 studies run it (t008_study.apply_study("V2"); nothing of the item cell, no tool substitution)."""
    if names is not None and tube_run(names):
        t8.apply_study("V2", ())
        return {"tube_cell": True, "study_switches": "V2 (as V2-15 and V2-50)", "carry_low": t7.CARRY_LOW,
                "racks": {k: [rt.name, list(c), f] for k, (rt, c, f) in cfg.RACKS.items()},
                "park_pinch": list(tr.PARK_PINCH), "place_offset_m": tr.PLACE_OFFSET_M}
    t8.apply_study("V2", ())
    t7.CARRY_LOW = False            # the T013 rescue does not apply to an item (design note, section 6)
    rec = items.enable()
    _place_pieces, _lift_pieces = t7.place_pieces, t7.lift_pieces

    def place_pieces(ex, place, tube, rack):
        # An item's tier holds for its aligned carry too: the tubes' "aligned" limits are not an item's.
        if tube in items.labware.HANDLED and place.get("aligned"):
            place = {**place, "aligned": False}
        pieces = _place_pieces(ex, place, tube, rack)
        ds = place.get("drop_safe") or {}
        cap = items.LONG_CARRY_A.get(tube)
        if cap is not None and ds.get("length_m") is not None and ds["length_m"] >= items.LONG_CARRY_M:   # step 10, 12
            for pc in pieces:
                if pc["phase"] == "place_transit":
                    pc["a"] = min(pc["a"], cap)
        return pieces

    def lift_pieces(ex, lift, rack):
        pieces = _lift_pieces(ex, lift, rack)
        cap = items.ITEM_LIFT_A.get(cfg.RACKS[rack][0].tube.name)
        if cap is not None:
            for pc in pieces:
                pc["a"] = min(pc["a"], cap)
        return pieces
    t7.place_pieces, t7.lift_pieces = place_pieces, lift_pieces
    rec["tool_substitutions"] = ["t007.place_pieces: an item's own carry tier also when the route is aligned; a long "
                                 "drop-safe carry's legs at items.LONG_CARRY_A (step 10)",
                                 "t007.lift_pieces: every lift piece's acceleration capped by items.ITEM_LIFT_A"]
    rec["tool_substitutions"] += step3_overrides()
    rec["tool_substitutions"] += step4_overrides()
    import t034_recover
    rec["tool_substitutions"] += t034_recover.install()
    rec["recovery"] = {"pb_seated_m": t034_recover.PB_SEATED_M, "set_down_gap_m": t034_recover.SET_DOWN_GAP_M,
                       "look2_pinch": t034_recover.LOOK2_PINCH, "find_near_m": t034_recover.FIND_NEAR_M,
                       "set_down_lean_deg": items.SET_DOWN_LEAN_DEG, "upright_lean_deg": items.UPRIGHT_LEAN_DEG,
                       "still_mm": items.STILL_MM, "still_wait_s": items.STILL_WAIT_S, "still_looks": items.STILL_LOOKS,
                       "find_top_tol_m": items.FIND_TOP_TOL_M,
                       "rim_stop_m": t034_recover.RIM_STOP_M, "reseat_return": t034_recover.RESEAT_RETURN,
                       "grip_force_frac_item": items.GRIP_FORCE_FRAC_ITEM, "look_move_rt": items.LOOK_MOVE_RT}
    rec["drop_safe"] = {"items": list(items.DROP_SAFE), "clear_m": items.DROP_SAFE_CLEAR,
                        "margin_m": items.DROP_SAFE_MARGIN_M, "radius_m": list(items.DROP_SAFE_R),
                        "low_z": {r: round(items.low_z(r), 4) for r in cfg.RACKS if items.drop_safe(r)}}
    rec["pad_solreffriction"] = {k: list(v) for k, v in items.labware.PAD_SOLREFFRICTION.items()}   # step 15
    rec["seated_limit_mm"] = items.SEATED_LIMIT_MM
    rec["tilt_min_points"] = items.TILT_MIN_POINTS
    rec["no_set_down"] = list(items.NO_SET_DOWN)
    rec["held_transit_z"] = {n: round(items.held_transit_z(n), 4) for n in PAIRS if n not in TUBES}
    rec["regrasp_yaws"] = {r: items.regrasp_yaws(r) for r in cfg.RACKS}
    rec["look_move_m"] = items.LOOK_MOVE_M
    rec["carry_low"] = t7.CARRY_LOW
    return rec


# --- step 4: the drop-safe carry of the bottles (D73) ----------------------------------------------------------------
def step4_overrides():
    """transfer.plan_lift and transfer.plan_place for a bottle (items.DROP_SAFE, with the low route on): the low lift
    and the drop-safe carry (items.plan_lift_low, items.plan_place_low). A re-seat into the position the hand is over
    (the D59 return) keeps transfer.plan_place. No free path: the planner's PlanError (no safe path: the operator).
    The route of each place is recorded in the transfer's result ("drop_safe")."""
    _plan_lift, _plan_place, _transfer = tr.plan_lift, tr.plan_place, t7.transfer
    last = {}

    def plan_lift(planner, rack, slot, q_grasp, grip_closed_q, cap_offset=(0.0, 0.0), yaw=None):
        if items.drop_safe(rack):
            return items.plan_lift_low(planner, rack, slot, q_grasp, grip_closed_q, cap_offset, yaw)
        return _plan_lift(planner, rack, slot, q_grasp, grip_closed_q, cap_offset, yaw)

    def plan_place(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False):
        gap = items.release_gap(rack)          # step 10: an item's own release height (items.ITEM_RELEASE_GAP)
        if gap is None:
            out = _plan_place_at(planner, rack, slot, q_from, grip_closed_q, drop, align)
        else:
            keep, tr.RELEASE_GAP = tr.RELEASE_GAP, gap
            try:
                out = _plan_place_at(planner, rack, slot, q_from, grip_closed_q, drop, align)
            finally:
                tr.RELEASE_GAP = keep
        last["yaw"] = out.get("yaw")          # step 10: the place's hand angle (the place-offset calibration)
        return out

    def _plan_place_at(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False):
        if items.drop_safe(rack):
            pos = planner._place(q_from).site_xpos[planner.site]
            here = items.source_of(pos[:2])
            if here != (rack, tuple(slot)):
                try:
                    out = items.plan_place_low(planner, rack, slot, q_from, grip_closed_q, drop, align)
                except PlanError as exc:
                    last.setdefault("routes", []).append({"to": [rack, list(slot)], "error": str(exc)[:160]})
                    raise
                last.setdefault("routes", []).append({"to": [rack, list(slot)], **out["drop_safe"]})
                return out
        return _plan_place(planner, rack, slot, q_from, grip_closed_q, drop, align)

    def transfer(job, src, dst, slot, q_from, *args, **kw):
        last.clear()
        res, q = _transfer(job, src, dst, slot, q_from, *args, **kw)
        if last.get("routes"):
            res["drop_safe"] = list(last["routes"])
        if last.get("yaw") is not None:
            res["place_yaw"] = round(float(last["yaw"]), 4)
        return res, q
    tr.plan_lift, tr.plan_place, t7.transfer = plan_lift, plan_place, transfer
    return ["transfer.plan_lift, transfer.plan_place: a bottle's low lift and drop-safe carry (items.plan_lift_low, "
            "items.plan_place_low; D73); an item's own release height (items.ITEM_RELEASE_GAP, step 10)"]


# --- step 3: the item-aware overrides of validated code (t005, t007, fusion, recovery stay unchanged; D68) -------------
def step3_overrides():
    """Item-aware versions of validated functions, as module substitutions inside this tool:
      fusion.fuse_seated       the seated check's centre limit per item (items.SEATED_LIMIT_MM; step 8: on the item's base), told
                               apart by the seated height it is called with (t007.seated_top: one height per item type)
      t007.retreat, t007.retreat_keep_yaw
                               with an item in the hand, straight up to items.held_transit_z (the 250 mL bottle's base
                               clears the 250 mL caps); with an empty hand the tubes' TRANSIT_Z
      recovery.tilt_action     the fewest points of the held item's axis fit per item (items.TILT_MIN_POINTS), and no
                               set-down for the items in items.NO_SET_DOWN (the operator instead), the item told apart
                               by the pinch height above the base it is called with (one per item type)
      t007.transfer            the regrasp's hand angles per holder (items.regrasp_yaws: the SBS rack's closing angle
                               and its half turn), and the look move after a placement (items.LOOK_MOVE_M)"""
    limits = {}
    for rack, (rt, _, _) in cfg.RACKS.items():
        lim = items.SEATED_LIMIT_MM.get(rt.tube.name)
        if lim is not None:
            limits[round(t7.seated_top(rack), 5)] = lim
    tops = {round(t7.seated_top(r), 5) for r in cfg.RACKS}
    assert all(sum(abs(t - u) < 1e-5 for u in tops) == 1 for t in tops)
    _fuse_seated = fusion.fuse_seated

    def fuse_seated(image, seated_top_z, offset_mm=None):
        if offset_mm is None:
            offset_mm = limits.get(round(float(seated_top_z), 5))
        return _fuse_seated(image, seated_top_z, offset_mm)
    fusion.fuse_seated = fuse_seated

    def held_height(fn):
        def retreat(c, ex, timing, ignore=()):
            att = c.planner.attached
            if att is None or att[0] not in c.body_item:
                return fn(c, ex, timing, ignore)
            saved, tr.TRANSIT_Z = tr.TRANSIT_Z, items.held_transit_z(c.body_item[att[0]])
            timing.setdefault("held_retreat_z", round(tr.TRANSIT_Z, 4))
            try:
                return fn(c, ex, timing, ignore)
            finally:
                tr.TRANSIT_Z = saved
        return retreat
    t7.retreat, t7.retreat_keep_yaw = held_height(t7.retreat), held_height(t7.retreat_keep_yaw)
    bases = {round(rt.tube.length - rt.tube.cap_h / 2, 5): rt.tube.name for rt, _, _ in cfg.RACKS.values()}
    _tilt_action = recovery.tilt_action

    def tilt_action(meas, nominal_base_m):
        name = bases.get(round(float(nominal_base_m), 5))
        saved = recovery.TILT_MIN_POINTS
        recovery.TILT_MIN_POINTS = items.TILT_MIN_POINTS.get(name, saved)
        try:
            action, reason = _tilt_action(meas, nominal_base_m)
        finally:
            recovery.TILT_MIN_POINTS = saved
        if action == "set_down" and name in items.NO_SET_DOWN:
            return "operator", f"{reason}; a {name} is not set down (items.NO_SET_DOWN)"
        return action, reason
    recovery.tilt_action = tilt_action
    _transfer = t7.transfer

    def transfer(job, src, dst, slot, q_from, *args, **kw):
        yaws, saved = items.regrasp_yaws(src), recovery.REGRASP_YAWS
        if yaws is not None:
            recovery.REGRASP_YAWS = yaws
        try:
            res, q = _transfer(job, src, dst, slot, q_from, *args, **kw)
        finally:
            recovery.REGRASP_YAWS = saved
        return res, look_move(job, res, src, q)
    t7.transfer = transfer
    return ["fusion.fuse_seated: the centre limit per item (items.SEATED_LIMIT_MM)",
            "t007.retreat, t007.retreat_keep_yaw: with an item in the hand, up to items.held_transit_z",
            "recovery.tilt_action: the fewest axis-fit points per item (items.TILT_MIN_POINTS), no set-down for "
            "items.NO_SET_DOWN",
            "t007.transfer: the regrasp angles per holder (items.regrasp_yaws) and the look move after a placement "
            "(items.LOOK_MOVE_M)"]


def look_move(job, res, src, q):
    """After a placement of an item in items.LOOK_MOVE_M, the empty hand moves that far straight on from the retract's
    top, away from the source holder (its configured centre), so the arm no longer hides the source's near row from
    the overhead camera at the next pre-pick look. The time is added to the transfer's cycle."""
    rt = cfg.RACKS[src][0]
    dist = items.LOOK_MOVE_M.get(rt.tube.name)
    placed = res.get("placed_at")
    if not dist or not (res.get("outcome") or "").startswith("placed") or not placed or "look_move" in res:
        return q
    if placed[0] == src and rt.tube.name not in items.LOOK_MOVE_RT:
        return q
    c, d, p = job.cell, job.d, job.cell.planner
    site = p._place(q)
    pos, R = site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3)
    if rt.tube.name in items.LOOK_MOVE_RT:            # step 5: radially out and round (the after-place look)
        rad = pos[:2] / np.linalg.norm(pos[:2])
        a, b = items.LOOK_MOVE_RT[rt.tube.name]
        u = rad * a + np.array([-rad[1], rad[0]]) * b
        dist = float(np.linalg.norm(u))
        u = u / dist
    else:
        u = np.asarray(cfg.RACKS[placed[0]][1], float) - np.asarray(cfg.RACKS[src][1], float)
        u /= np.linalg.norm(u)
    t0 = d.time
    try:
        path = p.cartesian_path(pos, pos + np.append(u * dist, 0.0), tr.down(math.atan2(R[1, 1], R[0, 1])), q,
                                tr.APPROACH_STEP, grip_q(c, d))
        t7.fast_straight(job.ex, path, "retract", {})
    except Exception as exc:  # noqa: BLE001   (no path: the next look may need the re-look, as before)
        res["look_move"] = {"error": f"{type(exc).__name__}: {str(exc)[:120]}"}
        return q
    dt = round(d.time - t0, 3)
    res["look_move"] = {"s": dt, "m": dist}
    for k in ("cycle_s", "robot_cycle_s"):
        if res.get(k) is not None:
            res[k] = round(res[k] + dt, 3)
    return path[-1]


class ItemCell(GravCell):
    """The item cell, stepped with the arm's gravity feed-forward plus the held item's weight (items.Payload) while
    the controller holds an item (the planner's attachment; the item type from the rack it was picked from)."""

    def __init__(self, out):
        super().__init__(out)
        self.payload = items.Payload(self.model, self.pinch, self.ik.dadr)
        self.body_item = {self.tube_body[t["name"]]: items.item_of(t["rack"]).name for t in self.info["tubes"]}

    def step(self, data, seconds, watch=None):
        p = getattr(self, "planner", None)
        for _ in range(max(1, int(round(seconds / self.model.opt.timestep)))):
            gravity_compensate(data, self.ik.dadr)
            if p is not None and p.attached is not None:
                self.payload.apply(data, self.body_item[p.attached[0]])
            mujoco.mj_step(self.model, data)
            if watch is not None:
                watch(data)


def build(out):
    if not cfg.ITEM_CELL:      # step 14: the tube cell, built as t008_study builds it (GravCell)
        cell = GravCell(out)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        cell.nominal_body_pos = cell.model.body_pos.copy()
        check_gripper_calibration(cell)
        measure_open_grip(cell)
        return cell
    cell = ItemCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    return cell


# --- per-transfer probe (scoring only: simulator truth) ---------------------------------------------------------------
class Probe:
    """Called after every physics step (Executor.on_step). Observes only."""

    def __init__(self, job):
        self.job, c = job, job.cell
        m = c.model
        self.pads = {m.geom(f"gripper/{s}_pad{k}").id for s in ("left", "right") for k in (1, 2)}
        self.grip_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in c.gripper_bodies} - self.pads
        self.reset(None)

    def reset(self, body):
        self.body = body
        self.nonpad_steps, self.nonpad_first = 0, None
        self.min_force, self.min_force_phase = None, None
        self.peak_lower, self.peak_lower_phase, self.peak_lower_at = 0.0, None, None
        self.held, self.rel0, self.rel_end, self.tilt0, self.tilt_end = False, None, None, None, None

    def rel(self, d):
        c = self.job.cell
        R = d.site_xmat[c.pinch].reshape(3, 3)
        pos = R.T @ (d.xpos[self.body] - d.site_xpos[c.pinch])
        axis = R.T @ d.xmat[self.body].reshape(3, 3)[:, 2]
        return pos, axis

    def __call__(self, d):
        if self.body is None:
            return
        job, ex = self.job, self.job.ex
        m = job.cell.model
        for con in d.contact[:d.ncon]:
            g1, g2 = con.geom1, con.geom2
            if (g1 in self.grip_geoms and m.geom_bodyid[g2] == self.body) or \
                    (g2 in self.grip_geoms and m.geom_bodyid[g1] == self.body):
                self.nonpad_steps += 1
                if self.nonpad_first is None:
                    other = g1 if g1 in self.grip_geoms else g2
                    self.nonpad_first = [m.geom(other).name, round(d.time, 3), job.watch.phase]
                break
        phase = job.watch.phase
        if ex.hold_cap is not None:
            ref = getattr(job.sup, "grip_ref", None)
            if ref and phase in CARRY_PHASES:
                r = abs(float(d.actuator_force[job.cell.grip_act])) / ref
                if self.min_force is None or r < self.min_force:
                    self.min_force, self.min_force_phase = r, phase
            pos, axis = self.rel(d)
            if not self.held:
                self.held, self.rel0, self.tilt0 = True, pos, axis
                self.by_phase = {}
            if phase not in self.by_phase:
                self.by_phase[phase] = [round(float(x) * 1000, 2) for x in pos - self.rel0]
            self.rel_end, self.tilt_end = pos, axis
        if ex.lowering:
            f = np.abs(d.actuator_force[job.cell.arm_act][list(EFFORT_JOINTS)])
            e = float(np.max(f))
            if e > self.peak_lower:
                c = job.cell
                pz = float(d.site_xpos[c.pinch][2])
                self.peak_lower, self.peak_lower_phase = e, phase
                self.peak_lower_at = {"joint": ("shoulder_lift", "elbow")[int(np.argmax(f))], "t": round(d.time, 3),
                                      "pinch_z_m": round(pz, 4), "pinch_vz_m_s": round(float(
                                          (d.site_xpos[c.pinch][2] - getattr(self, "_pz", pz)) / c.model.opt.timestep), 3)}
            self._pz = float(d.site_xpos[job.cell.pinch][2])

    def record(self):
        out = {"nonpad_contact_steps": self.nonpad_steps, "nonpad_first": self.nonpad_first,
               "min_grip_force_frac": round(self.min_force, 4) if self.min_force is not None else None,
               "min_grip_force_phase": self.min_force_phase,
               "peak_lower_effort_nm": round(self.peak_lower, 2), "peak_lower_phase": self.peak_lower_phase,
               "peak_lower_at": getattr(self, "peak_lower_at", None)}
        if self.rel0 is not None:
            out["creep_mm"] = round(float(np.linalg.norm(self.rel_end - self.rel0)) * 1000, 3)
            cosang = float(np.clip(np.dot(self.tilt0, self.tilt_end), -1, 1))
            out["creep_tilt_deg"] = round(math.degrees(math.acos(cosang)), 3)
            out["creep_xyz_mm"] = [round(float(x) * 1000, 2) for x in self.rel_end - self.rel0]
            out["creep_at_phase_start_mm"] = self.by_phase
        return out


def camera_point(job, rack, slot, name):
    """The overhead camera's measured cap centre against the true cap-top centre (scoring only), from the park pose."""
    c, d = job.cell, job.d
    img = job.measure(rack, slot)
    if img.get("status") != "occupied":
        return {"status": img.get("status")}
    centre = tr.slot_pose(rack, slot)[0][:2]
    meas = centre + np.asarray(img["offset_mm"]) / 1000
    b = c.tube_body[name]
    top = d.xpos[b] + d.xmat[b].reshape(3, 3)[:, 2] * cfg.RACKS[rack][0].tube.length
    err = (meas - top[:2]) * 1000
    true_off = (top[:2] - centre) * 1000
    return {"status": "occupied", "offset_mm": img["offset_mm"], "measured_off_mm": round(float(np.hypot(*img["offset_mm"])), 3),
            "true_cap_off_mm": round(float(np.hypot(*true_off)), 3), "err_mm": [round(float(x), 3) for x in err],
            "err_norm_mm": round(float(np.hypot(*err)), 3), "cap_top_z": img.get("cap_top_z")}


def job_draws(cell, name, index, seed_base, n):
    """A job's conditions and its source positions in order, from the job's own random stream."""
    rng = np.random.default_rng([seed_base, ITEM_INDEX[name], index])
    cond = t8.Conditions(cell, rng)
    slots = holder_slots(cfg.RACKS[PAIRS[name][0]][0])
    return cond, [slots[k] for k in rng.choice(len(slots), min(n, len(slots)), replace=False)]


def run_job(cell, name, index, seed_base, n):
    src, dst = PAIRS[name]
    cond, picks = job_draws(cell, name, index, seed_base, n)
    job = t8.new_job(cell, cond)
    probe = Probe(job)
    job.ex.on_step.append(probe)
    rows, wall = [], time.perf_counter()
    try:
        q, offsets = job.start()
        for slot in picks:
            tname = f"tube_{src}_{slot[0]}_{slot[1]}"
            before = {k: cell.tube_pos(job.d, k) for k in cell.tube_body}
            probe.reset(cell.tube_body[tname])
            n_ev = len(job.sup.events)
            try:
                res, q = t7.transfer(job, src, dst, slot, q)
            except Exception as exc:  # noqa: BLE001
                rows.append({"tube": tname, "error": f"{type(exc).__name__}: {exc}"})
                break
            probe.body = None
            ev = job.sup.events[n_ev:]
            grasp = [e for e in ev if e.get("gate") == "grasp"]
            release = [e for e in ev if e.get("gate") == "release"]
            mv, who = t7.neighbour_moves(job, before, {tname})
            row = {k: res.get(k) for k in ("tube", "outcome", "actions", "placed_at", "seat_xy_err_mm", "seat_z_err_mm",
                                            "tilt_deg", "robot_contact_steps", "robot_contact_steps_by_phase",
                                            "cycle_s", "robot_cycle_s", "look_move", "drop_safe", "after_place", "relook_s",
                                            "recovery")}
            row.update(probe.record())
            row.update({"fill": cond.fill[tname], "tripped": [list(t) for t in job.ex.tripped],
                        "gate_failures": [e for e in ev if e.get("ok") is False],
                        "grasp_gap_mm": grasp[-1]["gap_mm"] if grasp else None,
                        "release_gap_mm": release[-1]["gap_mm"] if release else None,
                        "max_neighbour_move_mm": mv, "neighbour_moved": who, "place_yaw": res.get("place_yaw"),
                        "aligned": bool((res.get("timing") or {}).get("place_transit", {}).get("aligned")),
                        "flipped": any(s.get("checkpoint") == "align_flip" for s in res.get("steps", []))})
            ok_xy = row["seat_xy_err_mm"] is not None and row["seat_xy_err_mm"] <= SEAT_XY_MM[name]
            row["placed_ok"] = bool(res.get("placed_at") and ok_xy and abs(row["seat_z_err_mm"]) <= SEAT_Z_MM
                                    and row["tilt_deg"] <= SEAT_TILT_DEG)
            rows.append(row)
            if (res.get("outcome") or "").startswith("operator"):
                break
        try:
            job.park(q, "final")
        except Exception as exc:  # noqa: BLE001
            rows and rows[-1].setdefault("final_error", f"{type(exc).__name__}: {exc}")
        for row in rows:
            if row.get("placed_at"):
                rack, slot = row["placed_at"][0], tuple(row["placed_at"][1])
                row["audit"] = job.audit.get(f"{rack} {slot[0]} {slot[1]}", {}).get("state")
                row["camera"] = camera_point(job, rack, slot, row["tube"])
        return {"item": name, "index": index, "conditions": cond.record(), "picks": [list(p) for p in picks],
                "rack_offsets": {k: {"verdict": v["verdict"], "applied": v["applied"]} for k, v in offsets.items()},
                "offsets_again": getattr(job, "t034_offsets_again", None),
                "relook": getattr(job, "t034_relook", None),
                "wall_s": round(time.perf_counter() - wall, 1), "transfers": rows}
    finally:
        job.close()
        cond.restore()


# --- summary ----------------------------------------------------------------------------------------------------------
def stats(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None
    return {"n": len(xs), "mean": round(float(np.mean(xs)), 3), "p95": round(float(np.percentile(xs, 95)), 3),
            "min": round(float(min(xs)), 3), "max": round(float(max(xs)), 3)}


def summarise(jobs):
    out = {}
    for name in PAIRS:
        rows = [r for j in jobs if j["item"] == name for r in j["transfers"]]
        if not rows:
            continue
        placed = [r for r in rows if r.get("placed_at")]
        cam = [r["camera"] for r in placed if r.get("camera", {}).get("status") == "occupied"]
        out[name] = {
            "transfers": len(rows), "placed_ok": sum(bool(r.get("placed_ok")) for r in rows),
            "limit_xy_mm": SEAT_XY_MM[name],
            "outcomes": {o: sum((r.get("outcome") or r.get("error", "error")) == o for r in rows)
                         for o in sorted({r.get("outcome") or r.get("error", "error") for r in rows})},
            "errors": [r for r in rows if "error" in r],
            "seat_xy_err_mm": stats([r.get("seat_xy_err_mm") for r in placed]),
            "seat_z_err_mm": stats([r.get("seat_z_err_mm") for r in placed]),
            "tilt_deg": stats([r.get("tilt_deg") for r in placed]),
            "robot_cycle_s": stats([r.get("robot_cycle_s") for r in rows]),
            "min_grip_force_frac": stats([r.get("min_grip_force_frac") for r in rows]),
            "creep_mm": stats([r.get("creep_mm") for r in rows]),
            "creep_tilt_deg": stats([r.get("creep_tilt_deg") for r in rows]),
            "peak_lower_effort_nm": stats([r.get("peak_lower_effort_nm") for r in rows]),
            "grasp_gap_mm": stats([r.get("grasp_gap_mm") for r in rows]),
            "release_gap_mm": stats([r.get("release_gap_mm") for r in rows]),
            "gate_trips": sum(bool(r.get("tripped")) for r in rows),
            "non_relook_actions": sum(bool([a for a in (r.get("actions") or []) if a != "relook"]) for r in rows),
            "relooks": sum("relook" in (r.get("actions") or []) for r in rows),
            "robot_contact_transfers": sum((r.get("robot_contact_steps") or 0) > 0 for r in rows),
            "nonpad_contact_transfers": sum(r.get("nonpad_contact_steps", 0) > 0 for r in rows),
            "neighbour_over_2mm": sum((r.get("max_neighbour_move_mm") or 0) > NEIGHBOUR_MOVE_MM for r in rows),
            "neighbour_move_mm": stats([r.get("max_neighbour_move_mm") for r in rows]),
            "aligned": sum(bool(r.get("aligned")) for r in rows),
            "look_move_s": stats([(r.get("look_move") or {}).get("s") for r in rows]),
            "audit": {s: sum(r.get("audit") == s for r in placed) for s in sorted({str(r.get("audit")) for r in placed})},
            "camera_err_mm": stats([c["err_norm_mm"] for c in cam]),
            "camera_err_mean_xy_mm": [round(float(np.mean([c["err_mm"][k] for c in cam])), 3) for k in (0, 1)] if cam else None,
        }
    return out


# --- camera sweep -------------------------------------------------------------------------------------------------------
def camera_sweep(cell, rounds, seed_base, out_dir):
    """Static: the c2_src cryovials stood in c2_dst's slots at drawn offsets (radius uniform in area up to 2.5 mm, any
    direction), upright; the arm at the park pose; measured by job.measure. Rendering only, no physics step."""
    rng = np.random.default_rng([seed_base, 99])
    job = t7.Job(cell, True, True)
    job.true_shift = {}
    m, d = cell.model, job.d
    p = cell.planner
    q_park, _ = p.solve(tr.PARK_PINCH, tr.down(), np.array(cfg.HOME), grip_q(cell, d))
    d.qpos[cell.ik.qadr] = q_park
    rt = cfg.RACKS["c2_dst"][0]
    rows = []
    try:
        for r in range(rounds):
            for i, j in holder_slots(rt):
                name = f"tube_c2_src_{i}_{j}"
                seat = tr.slot_pose("c2_dst", (i, j))[1]
                rad, ang = 0.0025 * math.sqrt(rng.uniform()), rng.uniform(0, 2 * math.pi)
                a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
                d.qpos[a:a + 3] = [seat[0] + rad * math.cos(ang), seat[1] + rad * math.sin(ang), seat[2]]
                d.qpos[a + 3:a + 7] = [1, 0, 0, 0]
            mujoco.mj_forward(m, d)
            job.cam.capture(d)
            for i, j in holder_slots(rt):
                pt = camera_point(job, "c2_dst", (i, j), f"tube_c2_src_{i}_{j}")
                rows.append({"round": r, "slot": [i, j], **pt})
    finally:
        job.close()
    occ = [x for x in rows if x["status"] == "occupied"]
    errs = [x["err_norm_mm"] for x in occ]
    rates = {}
    for lim in (1.0, 1.25, 1.5, 1.75, 2.0):
        good = [x for x in occ if x["true_cap_off_mm"] <= 1.5]
        bad = [x for x in occ if x["true_cap_off_mm"] > 1.5]
        rates[str(lim)] = {
            "false_alarm": round(sum(x["measured_off_mm"] > lim for x in good) / len(good), 4) if good else None,
            "false_alarm_true_le_1": round(sum(x["measured_off_mm"] > lim for x in good if x["true_cap_off_mm"] <= 1.0)
                                           / max(1, sum(x["true_cap_off_mm"] <= 1.0 for x in good)), 4),
            "miss": round(sum(x["measured_off_mm"] <= lim for x in bad) / len(bad), 4) if bad else None,
            "miss_true_1p5_to_2": round(sum(x["measured_off_mm"] <= lim for x in bad if x["true_cap_off_mm"] <= 2.0)
                                        / max(1, sum(x["true_cap_off_mm"] <= 2.0 for x in bad)), 4),
            "n_good": len(good), "n_bad": len(bad)}
    summary = {"measurements": len(rows), "occupied": len(occ), "err_mm": stats(errs),
               "err_mean_xy_mm": [round(float(np.mean([x["err_mm"][k] for x in occ])), 3) for k in (0, 1)],
               "limits": rates}
    (out_dir / "camera_sweep.json").write_text(json.dumps({"summary": summary, "rows": rows}, indent=1))
    print(json.dumps(summary, indent=1))


def main():
    args = sys.argv[1:]

    def opt(flag, default, cast=str):
        if flag in args:
            k = args.index(flag)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    names = opt("--items", ",".join(PAIRS)).split(",")
    n_transfers = opt("--transfers", 20, int)
    seed_base = opt("--seed-base", DEV_SEED_BASE, int)
    rounds = opt("--rounds", 20, int)
    layout_mode = opt("--layout", None)       # step 10: default (D89) or random (drawn per job); none: as configured
    sweep = "--camera-sweep" in args
    if sweep:
        args.remove("--camera-sweep")
    out = Path([a for a in args if not a.startswith("--")][0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    rec = setup(names)
    if "--no-place-offset" in args:     # development: the uncompensated placements the place-offset calibration uses
        args.remove("--no-place-offset")
        tr.PLACE_OFFSET_M = {k: (0.0, 0.0) for k in tr.PLACE_OFFSET_M}
        rec["place_offset_m"] = tr.PLACE_OFFSET_M
    if len(args) != 1:
        sys.exit(__doc__)
    cell = build(out) if layout_mode is None or sweep else None
    (out / "setup.json").write_text(json.dumps({"argv": sys.argv, "seed_base": seed_base, "items": names,
                                                "transfers_per_item": n_transfers, "settings": rec,
                                                "layout": layout_mode,
                                                "fast_settings": t8.fast_settings()}, indent=1, default=str))
    if sweep:
        camera_sweep(cell, rounds, seed_base, out)
        return
    jobs = []
    with open(out / "jobs.jsonl", "a") as fh:
        for name in names:
            done, index = 0, 0
            while done < n_transfers:
                lrec = None
                if layout_mode is not None:
                    import t034_layout as L
                    # step 12: a drawn layout the robot can serve for this item (t034_layout.serviceable_cell)
                    # step 13: planned as the job plans, in the job's own order (t034_layout.plan_check)
                    n_job = min(PER_JOB[name], n_transfers - done)
                    cell, lrec = L.serviceable_cell(
                        layout_mode, seed_base, (ITEM_INDEX[name], 0, index), out, build, PAIRS[name],
                        order=lambda c_, n_=name, i_=index, k_=n_job: job_draws(c_, n_, i_, seed_base, k_)[1])
                j = run_job(cell, name, index, seed_base, min(PER_JOB[name], n_transfers - done))
                if lrec is not None:
                    j["layout"] = lrec
                fh.write(json.dumps(j) + "\n")
                fh.flush()
                jobs.append(j)
                done += len(j["transfers"])
                bad = [r for r in j["transfers"] if not r.get("placed_ok")]
                print(f"{name} job {index}: {len(j['transfers'])} transfers, {len(bad)} not placed ok, "
                      f"{j['wall_s']} s wall", flush=True)
                index += 1
    summary = summarise(jobs)
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
