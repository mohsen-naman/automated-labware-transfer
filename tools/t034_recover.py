"""T034 step 5 (D74, D75 and the owner's target of 10 December 2026): the item cell recovers by itself.

Installed by t034_check.setup() as module substitutions inside the T034 tools (t007, t005, recovery and fusion stay
unchanged, D68). Every decision below reads only what the cell itself has: the arm's and the gripper's joint readings,
the supervisor's checks, the overhead camera's depth frame and the controller's own beliefs. Simulator truth is never
read here.

  (a, g) put-back of a bottle   t007.put_back_lower: the weakly held bottle is lowered straight back into its own
                                pocket with the fingers closed. It is let go only if the hand reached the grasp height
                                (the bottle stands on its pocket floor as it did when grasped) or nothing is held any
                                more; then the camera looks and the bottle is grasped again, as for the tubes. If the
                                lowering stopped higher (the bottle's base on the pocket rim) it stays held: (h).
  (h) set-down on the table     a bottle still held after a slip (put-back not seated; a weak grip in the carry, where
                                the tubes' tilt check would lift it to the show pose; the hold check's stop) is carried
                                low to the nearest free table point on its drop-safe route, lowered until it stands
                                (lowering check), let go; then found and picked up again (f). Its lean must be
                                items.SET_DOWN_LEAN_DEG or less (D75 2-degree rule).
  (f) re-pick from the table    an item found standing on the free table (items.find_standing), still on a second
                                look, is grasped by its cap with the normal approach and carried on the drop-safe route
                                to its planned slot.
  (b) after-place look          (D74 point 4) every placement is reported "placed" only once the cell's own look sees
                                it seated: after the look move, from where the hand is (from the park pose if the arm
                                hides the slot). Not seated: re-seat (pick up again and lower again) once, or, if the
                                slot is empty, the table search (f); then the operator.
  (j) unclear return            a returned item (D59) the camera does not confirm seated is re-seated once by a
                                regrasp and lower before the operator is called (RESEAT_RETURN). Off in steps 5 to 7:
                                it gave silent failures (the camera did not see a re-seated vial's tilt); on again in
                                step 8 with the look that sees the tilt and judges the base.

Step 6:
  (c) moved holder              a bottle plate (with the side tab, cell_config.RACK_MARK on) is found again by the
                                AI agent v5 (agent_id_v5.locate on both cameras, read only): its "agree" check and its
                                side-tab reading of the A1 end; the pose is the cell's own grid fit. Where v5 does not
                                confirm the holder, or its pose lies more than V5_AGREE_M or agree_deg(type) from the grid
                                fit's, its tab read is not used: step 5's search and contents check decide alone.

Step 7 (only after a re-localisation in the job; the clean path is unchanged):
  deferred transfer             the whole drop-safe route is planned before the grasp; none yet (a moved plate's
                                position whose free sides face other holders), the transfer is deferred and the job
                                loop takes the others first, which empties the plate's other positions.
  corner look                   the source slot of a re-localised holder hidden from the overhead camera before the grasp (the arm, next to its
                                base) is looked at by the D455 corner camera; taken only if the whole cap top is seen.
  clear look                    a source slot still hidden from both cameras (a plate moved under the park pose) is
                                looked at from a pose away from it (CLEAR_LOOK_PINCHES), and the arm goes back.
  (controller/items.py: the drop-safe route may pass nearer the arm base, items.DROP_SAFE_R_NEAR, tried last.)
"""
import math

import mujoco
import numpy as np

import agent_id_v5 as A5
import cell_config as cfg
import fusion
import gates
import guard
import items
import recovery
import t005_gates_check as t5
import t007_recovery_check as t7
import transfer as tr
import vision
import arm_control
from arm_control import V_TRANSIT
from planner import PlanError
from t002_cell_check import ctrl_for_gap
from t003_grasp_check import arm_q, grip_q
from t004_transfer_check import SPEED, cart_v

V5_RELOCATE = True        # step 6 (c): a moved item holder is found again by agent_id_v5 (read only), with its side tab
TAB_TYPES = ("plateB100", "plateB250")   # step 6 (c): the holders that carry T037's side tab here. Not the SBS rack: with
                          # its tab, 100 clean cryovial transfers needed 3 re-seats and placed 2 vials 1.3 mm off and
                          # tilted 1.7 to 1.9 degrees (the rack offset's centroid moved 0.3 mm), and in 10 moved-rack
                          # cases its contents decided the half turn every time (development, seed bases 70340100 and
                          # 70340750); the rack keeps step 5's search
DEFER_MOVED = True        # step 7: after a re-localisation, a transfer with no drop-safe route yet is put back in the
                          # job's queue (only where the job loop allows it: job.t034_defer_ok)
CORNER_LOOK = True        # step 7: a slot of a re-localised holder hidden from the overhead camera is looked at by the
                          # D455 corner camera
CORNER_CAP_BAND_M = 0.002 # the cap's top face: within this of the seated cap top
CORNER_SEARCH_M = 0.004   # the cap top is looked for this far beyond its seated circle (less than the gap to the
                          # nearest neighbour's cap: 6.5 mm in the SBS rack, 26 mm on the 100 mL plate)
CORNER_MIN_POINTS = 30    # ASSUMED: fewer points than this on the cap's top (or on the pocket's floor) says nothing
                          # (the whole cap top of a 100 mL bottle is about 115 points from the corner camera)
CLEAR_LOOK = True         # step 7: a source slot of a re-localised holder still hidden from both cameras (the arm over
                          # it: a holder moved under the park pose) is looked at from a pose away from it, then the arm
                          # returns to where it was
CLEAR_LOOK_PINCHES = ((-0.35, -0.35, 0.45), (0.0, -0.45, 0.50), (0.35, -0.35, 0.45))
                          # ASSUMED: over the empty table (the tube cell's park pose first); each seen clear of a slot
                          # under the item park pose in development (seed base 70340760, 100 mL moved case 5)
CLEAR_LOOK_MIN_M = 0.25   # ASSUMED: a look pose at least this far (in the table plane) from the slot looked at
SEAT_CHECK = True         # step 8 (T039-F, 3 silent placements): the seated decision measures the cap top's tilt and
                          # judges the item's base, not its cap: base = cap-top centre minus the item's length times
                          # the cap top's normal (a vial leaning 2.5 degrees in its hole had its cap on the slot's centre
                          # and its base 1.55 mm off); tilt and height with margins (LOOK_*)
LOOK_TILT_MAX_DEG = 2.5   # ASSUMED: seated only below this measured tilt (the limit is 3 degrees; section 20.4 gives
                          # the measured error)
LOOK_Z_TOL_MM = 1.5       # ASSUMED: and the cap top within this of its seated height (the limit is 2 mm on the base's
                          # height; fusion's own 3 mm stays for the tubes)
HOLE_UPRIGHT_DEG = {"cryo2": 1.0}   # step 8: an item in a hole that leaves little play (the cryovial in the SBS rack:
                          # 14.0 mm hole, 12.7 mm vial) is seated when it stands upright within this and its cap top is
                          # at its seated height: then its foot is on the floor, its body passes the hole's top
                          # 21 mm above it, and its base is at most the square hole's play into a corner,
                          # (hole - od) / 2 x sqrt(2), plus 21 mm x tan(limit + LOOK_TILT_ERR_DEG) = 1.30 mm from the
                          # hole's centre (scoring limit 1.5 mm), whatever the slot's believed centre
                          # (hole_bound_mm; development: 0.82 mm worst over 582 such vials). Its estimated base is not
                          # used: after a re-localisation the believed centre is up to 0.63 mm off, which left no margin
D96_IN_HOLE = True        # step 11 (D96, owner): an item in HOLE_UPRIGHT_DEG that the look sees with its cap top at its seated
                          # height (LOOK_Z_TOL_MM: its foot on the holder's floor, not on a bar or a rim, which leaves it
                          # 21 mm or more higher) and leaning no more than its hole lets it (in_hole_lean_deg: 5.1
                          # degrees for the cryovial), its estimated base within its hole (hole_bound_mm at the measured
                          # tilt, plus D96_BASE_MARGIN_MM), is placed: no re-seat, no operator call. Leaning more, or
                          # higher: as before (re-seat, the lean-out check, the operator). Camera only
D96_BASE_MARGIN_MM = 1.0  # ASSUMED: the look's base error (0.70 mm worst, section 20.4) with room; the next hole is 20 mm off
LOOK_TILT_ERR_DEG = 0.05  # the look's tilt error allowed for in hole_bound_mm (0.03 degrees worst in development)
LOOK_PLANE_MIN = 8        # fewer cap-top points than this: the cap top is not measured, the placement is unclear
LOOK_PLANE_R = 0.75       # the plane is fitted to the cap top within this share of its radius (clear of its rim)
SHADOW_OFFSET = True      # step 8: an item holder's job-start offset by its grid (few slots occupied, as a blocker in
                          # a destination) leaves out the grid each standing item hides in perspective, and its mirror
                          # through the holder's centre (vision.rack_offset leaves out 0.75 pitch around each: a 250 mL
                          # blocker biased the plate's offset by 3 mm, T039-F bottle250 blocked 6 and 12)
ITEM_NAMES = ("cryo2", "bottle100", "bottle250")
SHADOW_MARGIN_M = 0.004   # ASSUMED: around the item's side, in the shadow test
GRID_TOP_BAND_M = 0.0003  # step 9: an item holder's grid top: points within this of its height (vision.rack_offset
                          # takes 2 mm). The camera looks straight down from 1.6 m at holders 0.2 to 0.6 m off its
                          # axis: inside each hole it sees the wall on the side away from it, and a 2 mm band takes
                          # the top 2 mm of those walls, all on that side (250 mL plate, empty: 113 of 7279 points,
                          # their centroid 11 mm off the plate's centre, +0.18 mm of bias along y, away from the
                          # camera). The rendered depth of the flat top lies within 0.2 mm of its height (7166 points)
SHADOW_ITERATE = True     # step 9: the mirror of the hidden grid is taken through the current estimate of the holder's
                          # centre, refined with the mark's windows; step 8 took it through the nominal centre, so a
                          # plate 1 mm off kept a region 2 mm off its mirror (the rest of the 250 mL bias, about
                          # (-0.2, +0.2) mm with a blocker standing)
OFFSET_REMEASURE = True   # step 9 (decision 2): an item holder's offset is measured again before the next transfer
                          # that uses it, after an item has left it or after a return (D59) into or away from it. Only
                          # a holder its job start measured by its grid, with no more items standing than then: a
                          # source rack re-measured by its grid with 11 vials standing read -6.4 mm (development,
                          # 70340750 cryovial moved case 0: the picks went 7 mm off, 5 vials placed leaning)
REMEASURE_MAX_CHANGE_MM = 0.6  # ASSUMED: a new measurement more than this from the holder's earlier one is not taken (a
                          # holder does not move between two looks unless the moved check sees it; two good grid
                          # measurements differ by at most twice their 0.24 mm worst error, development, section 21)
HIDDEN_RELOOK = True      # step 11 (T039c/T039d cryovial operator calls): an item holder the job start could not measure
                          # (a position hidden by the arm at the park pose: vision.rack_offset "unknown") is looked at
                          # once more, from a second look pose, before the job's first transfer into or out of it. On
                          # the default layout (D89) the arm at the park pose hides the cryovial destination's unused
                          # row (j = 3), so c2_dst was never measured (109 of 109 T039d jobs: "not measured") and its
                          # placement error (the rack's jitter, up to 1 mm a side) went uncorrected. With 0.75 mm or
                          # more of it across the hole (0.65 mm of play a side), the vial went down pressed against a
                          # bar, sprang off it as the pads opened and ended leaning in its hole (all 11 T039d calls,
                          # the T039c call; design note section 22). Bottle holders are measured at the job start.
RELOOK_AWAY_DEG = 60.0    # ASSUMED: the second look pose is the park pose turned about the arm's base axis to this angle
                          # from the holder's direction (the park's own side first, then the other); same radius and
                          # height. Development: c2_dst seen whole from 45 to 55 degrees either side, its offset within
                          # 0.12 mm of the truth (3 jobs), against 0.5 mm off from the park pose over its used rows only
MAX_RESEATS = 2           # step 9 (decision 1): re-seats before an operator call, each followed by its own look
RESEAT_LEAN_CHECK = True  # step 10 (T039b-F, cryo2 moved case 8): an item the look sees leaning more than its hole lets
                          # it lean (in_hole_lean_deg) is not in its hole: on the rim, or fallen against a neighbour. It
                          # is never re-seated (a re-seat grasped a vial lying at 43 degrees and pushed a neighbour
                          # 6.3 mm): the operator is called and nothing touches it
MISSED_REGRASP = True     # step 8: a grasp that closed on nothing: the source slot is looked at again; the item still
                          # there, it is grasped once more; gone, a bottle goes to the table search (as before)
PICK_STOP_MOVED = True    # step 8: after a re-localisation in the job, the empty hand's transit to the source is its own
                          # chain and the arm converges at its end before the approach. In development (70340750, 250 mL
                          # moved case 5) the transit swept 1.1 m about the base 70 mm above the cap; at its end the arm
                          # lagged its reference by 56 mm, the approach and descent started at once, the hand came down
                          # diagonally and a pad landed on the cap's top edge 9 mm off its axis: the grasp missed. A
                          # "stop" join brings only the reference to rest and did not help
MOVED_SEAT_MM = 1.0       # step 8, ASSUMED: after a re-localisation in the job, a bottle the first after-place look
                          # sees more than this off its slot's centre is re-seated once (the usual limit 1.5 mm stays
                          # for the look after the re-seat). The long drop-safe carries round a moved plate let the cap
                          # creep along the pads (development: 1.2 to 2.1 mm over a 1.1 to 1.4 m route, 0.2 to 0.3 mm
                          # on the clean routes); the re-seat's own carry is short
V5_AGREE_M = 0.005        # the cell's grid fit must lie this close to v5's pose (v5's own agree limit, CHECK_AGREE_M)
                          # and turned at most v5's own agree limit for the holder's type (D84:
                          # agent_id_v5.agree_deg, 2.5 degrees, SBS 3.0; was 2.0 here against v5's scalar 1.5)
PB_SEATED_M = 0.002       # ASSUMED: the put-back lowering ended within this of its lowest waypoint (the lift's first,
                          # one fine step above the grasp): seated. A bottle whose base rests on its pocket's rim stops
                          # 4 to 22 mm higher (development, step 4 cases)
RESEAT_RETURN = SEAT_CHECK  # (j) step 5 had it off: in development (cryovial blocked, seed base 70340400) both
                          # re-seated vials ended 1.8 to 2.0 mm off and tilted 3.7 to 4.2 degrees while the camera saw
                          # them seated (silent): the seated check saw the cap only. Step 8: on again with the look that
                          # sees the tilt and judges the base (SEAT_CHECK); a return still not confirmed after its
                          # re-seat stays an operator call
HELD_OPEN_MM = 3.0        # a finger gap more than this over the cap's diameter: the fingers are open (the open gap is the
                          # cap plus 6 mm), nothing is held. A cap held askew widens the closed gap (55.8 mm on a 54 mm
                          # cap, development): with 1 mm that bottle was taken for dropped and lifted to the park pose
RIM_STOP_M = 0.010        # a put-back stopped this far or more above its lowest waypoint (the pocket's depth, 10 mm):
                          # the bottle's base is on its pocket's rim and the bottle hangs askew in the fingers (step 5
                          # development: the six bottles that then fell when set down had slid 16 to 30 mm in the
                          # fingers and stopped 13 to 22 mm up; one stopped 8 mm up and stood). It is kept held, still,
                          # and the operator is called: without a measure of its lean it cannot be set down upright.
SET_DOWN_GAP_M = tr.RELEASE_GAP  # the set-down lowering ends with the base this far above the table (as a placement's
                                 # release); a bottle lower in the fingers meets the table first: the lowering check
LOOK2_PINCH = (0.10, -0.25, 0.50)   # ASSUMED: a second look pose, if the bottle is not seen from the park pose (the
                                    # arm hides part of the table there)
SPOT_MIN_CLEAR_M = 0.02  # a set-down spot that is not DROP_SAFE_MARGIN_M from every holder: at least this between the
                          # bottle's side and any holder
FIND_NEAR_M = 0.40        # a found bottle farther than this from where it left the hand is not taken for it
RECOVERY_KEYS = ("operator called",)


def _item(job, rack):
    return cfg.RACKS[rack][0].tube.name


def held(job, rt):
    """The fingers still hold something (the finger gap from the gripper's joints, as the hold check reads it)."""
    gap = job.sup.finger_gap_mm(arm_q(job.cell, job.d), grip_q(job.cell, job.d))
    cap = rt.tube.cap_od * 1000
    return cap - recovery.EMPTY_GAP_BELOW_MM <= gap <= cap + HELD_OPEN_MM, round(float(gap), 2)


def install():
    _put_back_lower, _straighten, _retreat = t7.put_back_lower, t7.straighten, t7.retreat

    def put_back_lower(job, lift, grasp_z, timing, log):
        c = job.cell
        att = c.planner.attached
        name = c.body_item.get(att[0]) if att else None
        if name not in items.DROP_SAFE:
            return _put_back_lower(job, lift, grasp_z, timing, log)
        if not _put_back_lower(job, lift, grasp_z, timing, log):
            job.t034_held = "no way back into its pocket"
            return False
        p = c.planner
        low = min(float(p._place(q_).site_xpos[p.site][2]) for q_ in lift)    # the put-back's lowest waypoint
        above = t7.pinch_z(c, job.d) - low
        rt = next(rt for rt, _, _ in cfg.RACKS.values() if rt.tube.name == name)
        h, gap = held(job, rt)
        if above <= PB_SEATED_M or not h:
            log("put_back_seated" if h else "put_back_empty", pinch_above_low_m=round(above, 4), gap_mm=gap)
            return True
        log("put_back_not_seated", pinch_above_low_m=round(above, 4), gap_mm=gap)
        job.t034_held = "askew" if above >= RIM_STOP_M else "not seated back in its pocket"
        return False
    t7.put_back_lower = put_back_lower

    def straighten(job, name, body, rt, target, log, timing, actions, open_ctrl, cause, source=None):
        if rt.tube.name not in items.DROP_SAFE:
            return _straighten(job, name, body, rt, target, log, timing, actions, open_ctrl, cause, source)
        log("set_down_wanted", cause=cause, phase=job.watch.phase)
        job.t034_held = f"weak grip in the {job.watch.phase}" if cause == "grip" else "lowering stopped"
        job.cell.t034_hold_still = True
        raise t5.Halt("held")
    t7.straighten = straighten

    def retreat(c, ex, timing, ignore=()):
        if getattr(c, "t034_hold_still", False):     # the bottle is still held: it is set down low, not lifted
            c.t034_hold_still = False
            return arm_q(c, ex.d)
        return _retreat(c, ex, timing, ignore)
    t7.retreat = retreat

    _transfer = t7.transfer

    def transfer(job, src, dst, slot, q_from, *args, **kw):
        depth = getattr(job, "t034_depth", 0)
        if depth == 0:
            job.t034_held = None
            job.cell.t034_hold_still = False
        job.t034_depth = depth + 1
        if depth == 0:
            _CURRENT.update(job=job, move=(src, dst, tuple(slot)))
        saved = gates.GRIP_FORCE_FRAC
        gates.GRIP_FORCE_FRAC = items.GRIP_FORCE_FRAC_ITEM.get(cfg.RACKS[src][0].tube.name, saved)
        try:
            relook_s = 0.0
            if depth == 0 and HIDDEN_RELOOK and job.supervised:
                q_from, relook_s = relook_hidden(job, (src, dst), q_from)
            if depth == 0 and OFFSET_REMEASURE and job.supervised:
                remeasure_offsets(job, (src, dst))
            try:
                res, q = _transfer(job, src, dst, slot, q_from, *args, **kw)
            except Defer as df:
                if depth != 0:
                    raise
                c = job.cell
                res = {"tube": kw.get("tube") or f"tube_{src}_{slot[0]}_{slot[1]}", "outcome": "deferred",
                       "deferred": True, "defer_reason": str(df)[:200], "actions": ["deferred"],
                       "robot_contact_steps": 0}
                return res, arm_q(c, job.d)
            if depth == 0 and job.supervised:
                res, q = after_transfer(job, src, dst, slot, res, q, kw.get("target"))
                mark_remeasure(job, src, dst, slot, res.get("outcome"))
                if relook_s:                       # the second look's time is the transfer's
                    res["relook_s"] = relook_s
                    for k in ("cycle_s", "robot_cycle_s"):
                        if res.get(k) is not None:
                            res[k] = round(res[k] + relook_s, 3)
        finally:
            job.t034_depth = depth
            gates.GRIP_FORCE_FRAC = saved
            if depth == 0:
                _CURRENT.clear()
                cam = getattr(job, "t034_corner_cam", None)
                if cam is not None:
                    cam.close()
                job.t034_corner_cam = None
                for _, rgb, dep in (getattr(job, "t034_v5", None) or {}).get("cams", {}).values():
                    rgb.close()
                    dep.close()
                job.t034_v5 = None
        return res, q
    t7.transfer = transfer

    _plan_pick = tr.plan_pick

    def plan_pick(planner, body, rack, slot, q_from, grip_open_q, cap_offset=(0.0, 0.0), yaw=None):
        """Step 7: after a re-localisation of the transfer's source or destination (a drop-safe item), the whole
        route is planned before the grasp: no drop-safe route yet, the transfer is deferred (Defer)."""
        pick = _plan_pick(planner, body, rack, slot, q_from, grip_open_q, cap_offset, yaw)
        job, move = _CURRENT.get("job"), _CURRENT.get("move")
        if (DEFER_MOVED and job is not None and getattr(job, "t034_defer_ok", False) and move is not None
                and move[0] == rack and move[2] == tuple(slot) and getattr(job, "t034_depth", 0) == 1
                and items.drop_safe(rack)):
            moved = {r["rack"] for r in job.relocations if r.get("result") == "relocated"}
            if moved & {move[0], move[1]}:
                ok, why = route_exists(planner, body, rack, slot, move[1], pick, grip_open_q, cap_offset, yaw)
                if not ok:
                    raise Defer(f"no drop-safe route yet: {why}")
        return pick
    tr.plan_pick = plan_pick

    _fuse_seated = fusion.fuse_seated

    def fuse_seated(image, seated_top_z, offset_mm=None):
        """Step 8: an item's seated decision on its base (cap_pose), its cap top's tilt and its height, each with a
        margin for the look's measured error (section 20). Euclidean distances, whatever fusion's flag says."""
        if not (SEAT_CHECK and image.get("status") == "occupied" and "cap_points" in image):
            return _fuse_seated(image, seated_top_z, offset_mm)
        if image["cap_points"] < LOOK_PLANE_MIN:
            return {"state": "unclear", "reasons": [f"cap top not measured ({image['cap_points']} points)"]}
        lim = items.SEATED_LIMIT_MM[image["item"]] if offset_mm is None else offset_mm
        base = math.hypot(*image["base_offset_mm"])
        dz = (image["cap_top_z"] - seated_top_z) * 1000
        up = HOLE_UPRIGHT_DEG.get(image["item"])
        if up is not None:
            ok = image["tilt_deg"] <= up and abs(dz) <= LOOK_Z_TOL_MM
            why = [f"tilt {image['tilt_deg']:.2f} deg (upright limit {up}), cap top {dz:+.2f} mm (limit "
                   f"{LOOK_Z_TOL_MM}): base within {image.get('hole_bound_mm')} mm of the hole's centre; "
                   f"estimated base {base:.2f} mm"]
            if not ok and D96_IN_HOLE and abs(dz) <= LOOK_Z_TOL_MM:
                rt = next(r for r, _, _ in cfg.RACKS.values() if r.tube.name == image["item"])
                lean, bound = in_hole_lean_deg(rt), hole_bound_mm(rt, image["tilt_deg"]) + D96_BASE_MARGIN_MM
                if image["tilt_deg"] <= lean and base <= bound:
                    return {"state": "seated", "in_hole_lean": True,
                            "reasons": why + [f"D96: down in its own hole, leaning {image['tilt_deg']:.2f} deg within "
                                              f"the hole's play ({lean} deg), base {base:.2f} mm (bound {bound:.2f})"]}
            return {"state": "seated" if ok else "not_seated", "reasons": why}
        why = [f"base {base:.2f} mm (limit {lim}), tilt {image['tilt_deg']:.2f} deg (limit {LOOK_TILT_MAX_DEG}), "
               f"cap top {dz:+.2f} mm (limit {LOOK_Z_TOL_MM})"]
        ok = base <= lim and image["tilt_deg"] <= LOOK_TILT_MAX_DEG and abs(dz) <= LOOK_Z_TOL_MM
        return {"state": "seated" if ok else "not_seated", "reasons": why}
    fusion.fuse_seated = fuse_seated

    _start = t7.Job.start

    def start(self):         # step 9: the job start's offsets, for OFFSET_REMEASURE
        q, out = _start(self)
        self.t034_start_offsets = {r: v for r, v in out.items() if cfg.RACKS[r][0].tube.name in ITEM_NAMES}
        return q, out
    t7.Job.start = start

    _rack_offset = vision.rack_offset

    def rack_offset(cam, rt, centre_xy, slot_centres, cap_top_z):
        r = _rack_offset(cam, rt, centre_xy, slot_centres, cap_top_z)
        if SHADOW_OFFSET and r.get("method") == "grid" and rt.tube.name in ITEM_NAMES:
            return item_grid_offset(cam, rt, centre_xy, slot_centres, cap_top_z, r)
        return r
    vision.rack_offset = rack_offset

    _fast_pick = t7.fast_pick

    def fast_pick(ex, pick, timing, check):
        """Step 8: after a re-localisation in the job, the transit is its own chain and the arm converges at its end
        (run_fast settle: arm_control.FAST_SETTLE_TOL) before the approach and the descent."""
        job = _CURRENT.get("job")
        if not (PICK_STOP_MOVED and job is not None and relocated_in_job(job)):
            return _fast_pick(ex, pick, timing, check)
        A, S = arm_control, t7.FAST_SPEED
        ex.run_fast([{"path": pick["transit"], "phase": "transit", "kind": "joint", "v": A.FAST_V_JOINT,
                      "a": A.FAST_A_JOINT}], timing, settle=True, check=check)
        ex.run_fast([{"path": pick["approach"], "phase": "approach", "kind": "cartesian", "v": S["approach"],
                      "a": A.FAST_A_CART},
                     {"path": pick["descend"], "phase": "descend", "kind": "cartesian", "v": S["descend"],
                      "a": A.FAST_A_CART, "join": "zone"}],
                    timing, settle=True, check=check)
    t7.fast_pick = fast_pick

    _measure = t7.Job.measure

    def measure(self, rack, slot):
        """Step 7: a slot hidden from the overhead camera, in a holder re-localised in this job, is looked at by the
        D455 corner camera (corner_measure); its answer is used only if it is occupied or empty. Still unknown: the
        clear look (clear_look). Both only for the source slot of the job's own transfer, before its grasp, with
        nothing held."""
        res = _measure(self, rack, slot)
        if SEAT_CHECK and res.get("status") == "occupied" and "camera" not in res:
            res = {**res, **cap_pose(self.cam, rack, slot, res)}
        move = _CURRENT.get("move")
        # only the look before the grasp of the job's own transfer (not a re-seat, an after-place look or an audit:
        # there the cell's park-and-look stays; in development the corner camera's centre, read on the cap's side
        # facing it, lay 0.6 mm from the overhead camera's and a re-seat aimed with it failed)
        if (res.get("status") == "unknown" and self.supervised and move is not None and rack == move[0]
                and tuple(slot) == move[2] and getattr(self, "t034_depth", 0) == 1
                and self.cell.planner.attached is None
                and any(r.get("rack") == rack and r.get("result") == "relocated" for r in self.relocations)):
            if CORNER_LOOK:
                res2 = corner_measure(self, rack, slot)
                if res2["status"] in ("occupied", "empty"):
                    return {**res2, "overhead": {k: res.get(k) for k in ("status", "reason")}}
                res = {**res, "corner": res2}
            if CLEAR_LOOK:
                return clear_look(self, rack, slot, _measure, res)
        return res
    t7.Job.measure = measure

    _relocate = t7.relocate

    def relocate(job, rack, log, actions, holding):
        """Step 6 (c): an item holder is found again by the AI agent v5's holder finder (read-only), accepted only
        when v5's "agree" check holds, its half turn read from its side tab. Its pose is the cell's grid fit
        (vision.find_rack), accepted only within V5_AGREE_M and agent_id_v5.agree_deg(type) of v5's: v5's centre lay 1.6 to 1.9 mm
        off in development, the grid fit's within 0.1 mm (the plates' seat limit is 2 mm). Not confirmed by v5, or
        apart: the grid fit alone, without the tab read (step 5's search). t007's relocate keeps the rest (the
        contents check, the reach check, the move of the beliefs)."""
        if not (V5_RELOCATE and cfg.RACKS[rack][0].name in TAB_TYPES):
            return _relocate(job, rack, log, actions, holding)
        saved_find, saved_agent = vision.find_rack, job.agent
        state = {}

        def find_rack(cam, rt, exclude, table_half=0.8):
            # v5 finds and checks the holder and reads its side tab; the cell's grid fit (vision.find_rack, the fine
            # search on the overhead camera) gives the pose, accepted only where the two agree
            res5, state["loc"] = v5_find(job, rt, exclude)
            res = saved_find(cam, rt, exclude, table_half)
            if res5["status"] != "ok":
                # v5 did not confirm the holder (its agree check failed, or nothing or several found): step 5's search
                # alone, the half turn from the contents only (no tab read: v5's pose is not confirmed)
                state["loc"] = {"holder": None}
                return {**res, "v5": {k: res5.get(k) for k in ("reason", "v5_candidates")}, "v5_used": False}
            if res["status"] != "ok":
                return {**res, "v5": res5}
            moved = math.hypot(res["centre"][0] - res5["centre"][0], res["centre"][1] - res5["centre"][1])
            turned = abs(math.degrees((res["yaw"] - res5["yaw"] + math.pi / 2) % math.pi - math.pi / 2))
            rec = {"v5": {k: res5[k] for k in ("centre", "yaw")}, "v5_apart_mm": round(moved * 1000, 2),
                   "v5_turned_deg": round(turned, 3)}
            if moved > V5_AGREE_M or turned > A5.agree_deg(rt.name) + 1e-6:     # D84: v5's per-type turn limit
                state["loc"] = {"holder": None}          # two different poses: the tab read is not used
                return {**res, **rec, "v5_used": False, "v5_reason": "v5 and the grid fit disagree"}
            return {**res, **rec, "v5_used": True}
        vision.find_rack = find_rack
        job.agent = _V5Mark(state)
        try:
            return _relocate(job, rack, log, actions, holding)
        finally:
            vision.find_rack, job.agent = saved_find, saved_agent
    t7.relocate = relocate
    subs = []
    if V5_RELOCATE:
        import cell as cell_mod
        cfg.RACK_MARK = True         # the plates' side tabs (T037 step 1; the item cell has no tube racks)
        cell_mod.SIDE_MARK_TYPES = TAB_TYPES
        _add_mark, _mark_boxes = cell_mod._add_mark, cell_mod.mark_boxes

        def add_mark(body, name, rt):   # cell.py gives a holder without the tab the tube racks' L: not the SBS rack
            if rt.name not in A5.SIDE_MARK_TYPES:
                _add_mark(body, name, rt)
        cell_mod._add_mark = add_mark

        def mark_boxes(rt):          # the side tab is the plates' mark (vision.rack_offset excludes it); the SBS rack
            if rt.name in TAB_TYPES:  # has no mark in the item cell
                return [cell_mod.side_mark_box(rt)]
            return [] if rt.name in A5.SIDE_MARK_TYPES else _mark_boxes(rt)
        cell_mod.mark_boxes = mark_boxes
        vision.MARK_CORNERS_EXCLUDED = True
        subs = ["cell_config.RACK_MARK = True, cell.SIDE_MARK_TYPES = the two plates: the plates carry their side "
                "tabs, the SBS rack none (step 6 c)",
                "cell.mark_boxes: an item holder's mark is its side tab (cell.side_mark_box), so vision.rack_offset "
                "(MARK_CORNERS_EXCLUDED, set with RACK_MARK as for the marked tube racks) leaves it out at all four "
                "corners (step 6 c)",
                "t007.relocate: an item holder is found by agent_id_v5 (holder finder, agree check, side tab), read "
                "only (step 6 c)"]
    subs += ["transfer.plan_pick: after a re-localisation, the whole drop-safe route is planned before the grasp; "
             "none yet: the transfer is deferred where the job loop allows it (step 7)",
             "t007.Job.measure: a slot of a re-localised holder hidden from the overhead camera is looked at by the "
             "D455 corner camera, then (a source slot, nothing held) from a pose away from it (step 7)"]
    if SEAT_CHECK:
        subs += ["t007.Job.measure, fusion.fuse_seated: an item's seated decision on its base (cap-top centre less its "
                 "length times the cap top's normal), its tilt and its height, within items.SEATED_LIMIT_MM, "
                 "LOOK_TILT_MAX_DEG and LOOK_Z_TOL_MM (step 8)"]
    if SHADOW_OFFSET:
        subs += ["vision.rack_offset: an item holder's grid offset leaves out the grid its standing items hide in "
                 "perspective, and its mirror (step 8) through the current estimate (step 9), on the grid's top face "
                 "only (step 9, GRID_TOP_BAND_M)"]
    if OFFSET_REMEASURE:
        subs += ["t007.transfer: an item holder's offset is measured again (no move) before the next transfer that uses "
                 "it, after an item left it or a return (step 9)"]
    if SEAT_CHECK:
        subs += [f"t007.transfer: at most {MAX_RESEATS} re-seats, each with its own look, before an operator call "
                 "(step 9)"]
    if PICK_STOP_MOVED:
        subs += ["t007.fast_pick: after a re-localisation, the transit converges before the approach (step 8)"]
    if MISSED_REGRASP:
        subs += ["t007.transfer: a missed grasp looks at the source slot again and grasps once more (step 8)"]
    if MOVED_SEAT_MM is not None:
        subs += [f"after-place look: after a re-localisation, a bottle over {MOVED_SEAT_MM} mm is re-seated once "
                 "(step 8)"]
    return subs + ["gates.GRIP_FORCE_FRAC: a bottle's own share (items.GRIP_FORCE_FRAC_ITEM) during its transfer (D75)",
            "t007.put_back_lower: a bottle is let go only when seated back in its pocket, else kept held (step 5 a, g)",
            "t007.straighten: a bottle with a weak grip in the carry is set down on the free table (step 5 h)",
            "t007.retreat: a bottle kept held is not lifted (step 5 h)",
            "t007.transfer: the after-place look (D74), the set-down, table search and re-pick of a bottle, the "
            "re-seat of an unclear placement or return (step 5 b, f, h, j)"]


# --- the outer layer of a transfer ------------------------------------------------------------------------------------
def after_transfer(job, src, dst, slot, res, q, target=None):
    c, d = job.cell, job.d
    rt = cfg.RACKS[src][0]
    name = res["tube"]
    body = c.tube_body[name]
    target = target or (dst, slot)
    steps, actions = res.setdefault("steps", []), res.setdefault("actions", [])
    t_start = d.time - res["cycle_s"]
    timing = {}
    rec = {"timing": timing}

    def log(checkpoint, **kw):
        r = {"checkpoint": checkpoint, "tube": name, "t": round(d.time, 3), **kw}
        job.mem.append(r)
        steps.append(r)
    out = res.get("outcome") or ""
    placed_at, outcome, changed = res.get("placed_at"), out, False
    if out.startswith("placed") and placed_at:
        state, q = after_place_look(job, placed_at, q, log, res)
        if state != "seated":
            changed = True
            try:
                outcome, placed_at, q = not_seated(job, rt, body, name, src, slot, placed_at, state, q, log, actions,
                                                   timing, rec)
            except (t5.Halt, t5.GripSlow, PlanError) as exc:
                job.ex.lowering = False
                log("recovery_stopped", error=f"{type(exc).__name__}: {getattr(exc, 'gate', str(exc)[:120])}")
                actions.append("operator")
                outcome, placed_at, q = (f"operator called: recovery stopped ({type(exc).__name__} "
                                         f"{getattr(exc, 'gate', '')})"), None, arm_q(c, d)
    elif RESEAT_RETURN and "returned to its source slot, not confirmed seated" in out:       # (j)
        changed = True
        outcome, q = reseat_return(job, rt, name, src, dst, slot, q, log, actions, out)
    elif MISSED_REGRASP and out == "operator called: grasp failed":
        changed = True
        try:
            outcome, placed_at, q = missed_grasp(job, rt, body, name, src, dst, slot, target, q, log, actions, timing,
                                                 rec)
        except (t5.Halt, t5.GripSlow, PlanError) as exc:
            job.ex.lowering = False
            log("recovery_stopped", error=f"{type(exc).__name__}: {getattr(exc, 'gate', str(exc)[:120])}")
            actions.append("operator")
            outcome, placed_at, q = (f"operator called: recovery stopped ({type(exc).__name__} "
                                     f"{getattr(exc, 'gate', '')})"), None, arm_q(c, d)
    elif rt.tube.name in items.DROP_SAFE and out.startswith("operator called") and recoverable(out):
        changed = True
        try:
            outcome, placed_at, q = recover_bottle(job, rt, body, name, src, slot, target, q, log, actions, timing,
                                                   rec)
        except (t5.Halt, t5.GripSlow, PlanError) as exc:     # a check stopped the recovery: the operator
            job.ex.lowering = False
            log("recovery_stopped", error=f"{type(exc).__name__}: {getattr(exc, 'gate', str(exc)[:120])}")
            actions.append("operator")
            outcome, placed_at, q = (f"operator called: recovery stopped ({type(exc).__name__} "
                                     f"{getattr(exc, 'gate', '')})"), None, arm_q(c, d)
    if not changed:
        return res, q
    res2 = t7.finish(job, name, src, dst, slot, placed_at, outcome, actions, steps, res.get("timing") or {}, t_start)
    for k in ("look_move", "drop_safe", "after_place"):
        if k in res and k not in res2:
            res2[k] = res[k]
    res2["recovery"] = {k: v for k, v in rec.items() if k != "timing"}
    res2["recovery"]["timing"] = {k: v.get("s") if isinstance(v, dict) else v for k, v in timing.items()}
    return res2, q


def cap_pose(cam, rack, slot, img):
    """Step 8: the cap top of an occupied slot from the overhead camera's depth: a plane fitted to its points within
    LOOK_PLANE_R of its radius gives its normal (tilt); its centre is the centroid of the points on that plane within
    the cap's radius; the item's base is that centre minus the item's length times the normal's horizontal part.
    Returns cap_points, tilt_deg, cap_centre_mm and base_offset_mm (from the slot's believed centre)."""
    rt = cfg.RACKS[rack][0]
    r_cap, length = rt.tube.cap_od / 2, rt.tube.length
    cap, _ = tr.slot_pose(rack, slot)
    c = np.asarray(cap[:2], float) + np.asarray(img["offset_mm"], float) / 1000
    top = float(img["cap_top_z"])
    u, v = cam.project([c[0], c[1], top])
    r_px = int(math.ceil((r_cap + 0.004) * cam.f / (cam.pos[2] - top))) + 2
    u0, u1 = max(0, int(u) - r_px), min(cam.w, int(u) + r_px + 1)
    v0, v1 = max(0, int(v) - r_px), min(cam.h, int(v) + r_px + 1)
    P = cam.points(v0, v1, u0, u1).reshape(-1, 3)
    P = P[np.isfinite(P).all(axis=1)]
    n_pts, normal = 0, np.array([0.0, 0.0, 1.0])
    for _ in range(2):
        rr = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1])
        sel = (rr <= LOOK_PLANE_R * r_cap) & (np.abs(P[:, 2] - top) < 0.004)
        n_pts = int(sel.sum())
        if n_pts < LOOK_PLANE_MIN:
            return {"item": rt.tube.name, "cap_points": n_pts, "tilt_deg": None, "base_offset_mm": None}
        Q = P[sel]
        A = np.c_[Q[:, 0] - c[0], Q[:, 1] - c[1], np.ones(len(Q))]
        (a, b, z0), *_ = np.linalg.lstsq(A, Q[:, 2], rcond=None)
        normal = np.array([-a, -b, 1.0]) / math.sqrt(a * a + b * b + 1.0)
        on = (np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= r_cap + 0.003) & \
             (np.abs(P[:, 2] - (z0 + a * (P[:, 0] - c[0]) + b * (P[:, 1] - c[1]))) < 0.001)
        if on.sum() >= LOOK_PLANE_MIN:
            c = P[on, :2].mean(axis=0)
        top = float(z0)
    base = c - length * normal[:2]
    up = HOLE_UPRIGHT_DEG.get(rt.tube.name)
    bound = None if up is None else hole_bound_mm(rt, up)
    return {"item": rt.tube.name, "hole_bound_mm": bound, "cap_points": n_pts, "tilt_deg": round(math.degrees(math.acos(min(1.0, normal[2]))), 3),
            "cap_centre_mm": [round(float(c[0] - cap[0]) * 1000, 2), round(float(c[1] - cap[1]) * 1000, 2)],
            "base_offset_mm": [round(float(base[0] - cap[0]) * 1000, 2), round(float(base[1] - cap[1]) * 1000, 2)]}


def in_hole_lean_deg(rt):
    """Step 10: the most an item standing on its holder's floor can lean inside its (square) hole: the hole's play into
    its corner over the height from the floor to the hole's top, plus the look's tilt error. SBS rack and cryovial:
    5.1 degrees; the plates: 24 to 29 degrees."""
    play = (rt.hole - rt.tube.od) * math.sqrt(2)
    return round(math.degrees(math.atan2(play, rt.grid_z - rt.base_t)) + LOOK_TILT_ERR_DEG, 2)


def leaning_out(job, rt, rack, slot, img=None):
    """Step 10 (RESEAT_LEAN_CHECK): the look's measured tilt of the item in (rack, slot), if it is beyond what its
    hole allows; else None. A fresh look when no image is given."""
    if not RESEAT_LEAN_CHECK:
        return None
    if img is None:
        job.capture("lean_check")
        img = job.measure(rack, tuple(slot))
    tilt = img.get("tilt_deg") if img else None
    if tilt is not None and tilt > in_hole_lean_deg(rt):
        return tilt
    return None


def hole_bound_mm(rt, tilt_deg):
    """Step 8: the farthest an item's base can be from its hole's centre when it stands on the holder's floor, its body
    passing the hole's top, tilted at most tilt_deg (plus the look's error): the hole's play plus the lean over the
    height from the floor to the hole's top."""
    play = (rt.hole - rt.tube.od) / 2 * math.sqrt(2)    # a square hole (the grid is built of bars): into its corner
    h = rt.grid_z - rt.base_t
    return round((play + h * math.tan(math.radians(tilt_deg + LOOK_TILT_ERR_DEG))) * 1000, 3)


ARM_SHADOW = True          # step 10: the grid the arm hides from the overhead camera is left out with its mirror image
ARM_Z_M = 0.18            # ASSUMED: a camera point higher than this over a holder is the arm (the tallest item's top is
                          # 0.16 m): with the arm at the park pose, a few dozen of the 250 mL plate's ~7200 grid points
                          # hidden at one edge moved its estimate 0.9 mm (development, section 21.5)
ARM_BIN_M = 0.002         # the hidden grid positions, binned this fine and grown by one bin


def _arm_hidden(cam, pts, grid_z):
    """Step 10 (ARM_SHADOW): a function (px, py) -> mask of the grid-plane positions the arm hides from the camera:
    each image point higher than ARM_Z_M, carried along its camera ray down to the grid's height. None if none."""
    if not ARM_SHADOW:
        return None
    a = pts[pts[..., 2] > ARM_Z_M]
    if not len(a):
        return None
    k = (cam.pos[2] - grid_z) / np.maximum(cam.pos[2] - a[:, 2], 1e-6)
    hid = np.asarray(cam.pos[:2]) + (a[:, :2] - np.asarray(cam.pos[:2])) * k[:, None]
    ij = np.floor(hid / ARM_BIN_M).astype(np.int64)
    lo = ij.min(axis=0) - 1
    occ = np.zeros(tuple(ij.max(axis=0) - lo + 2), bool)
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            occ[ij[:, 0] - lo[0] + di, ij[:, 1] - lo[1] + dj] = True

    def hidden(px, py):
        ii = np.floor(px / ARM_BIN_M).astype(np.int64) - lo[0]
        jj = np.floor(py / ARM_BIN_M).astype(np.int64) - lo[1]
        ok = (ii >= 0) & (jj >= 0) & (ii < occ.shape[0]) & (jj < occ.shape[1])
        out = np.zeros(px.shape, bool)
        out[ok] = occ[ii[ok], jj[ok]]
        return out
    return hidden


GRID_WINDOW_M = 0.012   # as vision.rack_offset's grid window, beyond the nominal footprint
GRID_EDGE_M = 0.001     # a kept point this close to the window edge: the grid may run past it


def item_grid_offset(cam, rt, centre_xy, slot_centres, cap_top_z, first):
    """An item holder's offset by its grid's top (vision.rack_offset's grid estimate, for item holders): the top face
    only (GRID_TOP_BAND_M); with items standing, the grid each one hides in perspective is left out (any grid point
    whose ray to the camera passes within the item's radius plus SHADOW_MARGIN_M of its axis below its top), with the
    mirror of that region through the current estimate of the centre (SHADOW_ITERATE), so what is left stays
    symmetric; the mark's windows as vision.rack_offset. The estimate is refined four times. Returns the result with
    method "grid_item" (step 8: "grid_shadow", with items standing only)."""
    meas = [cam.measure_slot(xy, rt.grid_z, rt.pitch / 2 - 0.001, cap_top_z) for xy in slot_centres]
    axes = [np.asarray(xy, float) + np.asarray(m["offset_mm"], float) / 1000
            for xy, m in zip(slot_centres, meas) if m["status"] == "occupied"]
    w, dpt = rt.size_xy
    cx, cy = float(centre_xy[0]), float(centre_xy[1])
    corners = [(cx + sx * (w / 2 + 0.02), cy + sy * (dpt / 2 + 0.02), rt.grid_z) for sx in (-1, 1) for sy in (-1, 1)]
    uv = np.array([cam.project(c) for c in corners])
    u0, v0 = np.maximum(0, np.floor(uv.min(axis=0)).astype(int))
    u1, v1 = np.minimum([cam.w, cam.h], np.ceil(uv.max(axis=0)).astype(int) + 1)
    pts = cam.points(v0, v1, u0, u1)
    dx, dy = pts[..., 0] - cx, pts[..., 1] - cy
    top0 = ((np.abs(pts[..., 2] - rt.grid_z) < GRID_TOP_BAND_M) & (np.abs(dx) < w / 2 + GRID_WINDOW_M)
            & (np.abs(dy) < dpt / 2 + GRID_WINDOW_M))
    s_max = (cap_top_z - rt.grid_z) / max(cam.pos[2] - rt.grid_z, 1e-6)
    radius = rt.tube.od / 2 + SHADOW_MARGIN_M

    def shadowed(px, py):
        hit = np.zeros(px.shape, bool)
        ddx, ddy = cam.pos[0] - px, cam.pos[1] - py
        dd = ddx * ddx + ddy * ddy + 1e-12
        for a in axes:
            s = np.clip(((a[0] - px) * ddx + (a[1] - py) * ddy) / dd, 0.0, s_max)
            hit |= np.hypot(px + s * ddx - a[0], py + s * ddy - a[1]) <= radius
        return hit
    px, py = pts[..., 0], pts[..., 1]
    if axes:
        top0 = top0 & ~shadowed(px, py)
    arm = _arm_hidden(cam, pts, rt.grid_z)
    if arm is not None:                  # the shadow itself, grown as its mirror is (the two stay symmetric)
        top0 = top0 & ~arm(px, py)
    import cell as cell_mod
    boxes = cell_mod.mark_boxes(rt) if vision.MARK_CORNERS_EXCLUDED else []
    sh, keep = np.zeros(2), top0
    for _ in range(4):
        top = top0
        if axes:
            mx, my = (cx + sh[0], cy + sh[1]) if SHADOW_ITERATE else (cx, cy)
            top = top & ~shadowed(2 * mx - px, 2 * my - py)
        if arm is not None:              # step 10: the arm's shadow, mirrored through the current centre
            top = top & ~arm(2 * (cx + sh[0]) - px, 2 * (cy + sh[1]) - py)
        lx, ly = dx - sh[0], dy - sh[1]
        win = np.zeros(dx.shape, bool)
        for (hx, hy, _), (qx, qy, _) in boxes:
            for sx in (-1, 1):
                for sy in (-1, 1):
                    win |= ((np.abs(lx - sx * abs(qx)) <= hx + vision.MARK_MARGIN_M)
                            & (np.abs(ly - sy * abs(qy)) <= hy + vision.MARK_MARGIN_M))
        keep = top & ~win
        if keep.sum() < 200:
            return {"status": "unknown", "reason": "grid not found (item holder)", "first": first.get("offset_mm")}
        sh = np.array([dx[keep].mean(), dy[keep].mean()])
    # T035 L1 (d): the window ends GRID_WINDOW_M beyond the nominal footprint, so a holder shifted further is clipped and
    # its centroid reads short (20 mm reads about 9 mm, under the clamp, and was "corrected" by the wrong amount). A grid
    # that fills the window to within GRID_EDGE_M of its edge may run past it: flagged, and recovery.correction then sends
    # it to the operator as "beyond clamp".
    beyond = bool((np.abs(dx[keep]).max() > w / 2 + GRID_WINDOW_M - GRID_EDGE_M)
                  or (np.abs(dy[keep]).max() > dpt / 2 + GRID_WINDOW_M - GRID_EDGE_M))
    return {"status": "ok", "method": "grid_item", "n": int(keep.sum()), "standing": len(axes), "arm_shadow": arm is not None,
            "offset_mm": [round(float(sh[0]) * 1000, 2), round(float(sh[1]) * 1000, 2)],
            "beyond_window": beyond, "first": first.get("offset_mm")}


def relook_hidden(job, racks, q):
    """Step 11 (HIDDEN_RELOOK): each item holder in racks that the job start could not measure (status unknown) and
    that has not been looked at again yet: the arm moves to a second look pose (RELOOK_AWAY_DEG), the camera looks,
    and a measured offset is applied as the job start applies it (tr.RACK_OFFSET, the planner's holder and the items
    the controller believes in it). Camera only, no simulator truth. Returns (arm q, seconds spent)."""
    start = getattr(job, "t034_start_offsets", None) or {}
    done = job.__dict__.setdefault("t034_relooked", set())
    todo = [r for r in dict.fromkeys(racks) if r not in done and r not in tr.RACK_POSE
            and (start.get(r) or {}).get("status") == "unknown"]
    if not todo:
        return q, 0.0
    c, d, p = job.cell, job.d, job.cell.planner
    t0 = d.time
    park = np.asarray(tr.PARK_PINCH, float)
    r_p, a_p = float(np.hypot(*park[:2])), math.atan2(park[1], park[0])
    for rack in todo:
        done.add(rack)
        rt, centre, _ = cfg.RACKS[rack]
        a_h = math.atan2(centre[1], centre[0])
        side = 1.0 if tr.wrap(a_p - a_h) >= 0 else -1.0
        rec = {"checkpoint": "rack_offset_relook", "rack": rack, "tries": []}
        off = {"status": "unknown"}
        for s in (side, -side):
            a = a_h + s * math.radians(RELOOK_AWAY_DEG)
            pinch = [r_p * math.cos(a), r_p * math.sin(a), float(park[2])]
            try:
                q_look, _ = p.solve(pinch, tr.down(), q, grip_q(c, d))
                job.ex.run(p.joint_path(q, q_look, grip_q(c, d)), V_TRANSIT, "transit", {})
            except Exception as exc:  # noqa: BLE001   (no pose or no path: the other side, else as before)
                rec["tries"].append({"pinch": [round(x, 3) for x in pinch], "error": f"{type(exc).__name__}: {str(exc)[:80]}"})
                continue
            q = q_look
            job.cam.capture(d)
            job.captures += 1
            centres = [t7.slot_xy(rt, centre, i, j) for i in range(rt.nx) for j in range(rt.ny)]
            off = vision.rack_offset(job.cam, rt, centre, centres, t7.seated_top(rack))
            rec["tries"].append({"pinch": [round(x, 3) for x in pinch], "measured": off})
            if off.get("status") == "ok":
                break
        dxy, verdict = recovery.correction(off)
        applied = bool(dxy is not None and job.correct)
        if applied:
            tr.RACK_OFFSET[rack] = (float(dxy[0]), float(dxy[1]))
            bodies = [c.tube_body[n] for (r, _), n in job.contents.items() if r == rack and n in c.tube_body]
            p.shift_rack(c.model.body(rack).id, bodies, dxy)
        rec.update(verdict=verdict, applied=applied, t=round(d.time, 3))
        job.mem.append(rec)
        start[rack] = {**off, "verdict": verdict, "applied": applied, "relook": True}
        job.t034_relook = getattr(job, "t034_relook", []) + [{k: v for k, v in rec.items() if k != "checkpoint"}]
    return q, round(d.time - t0, 3)


def remeasure_offsets(job, racks):
    """Step 9 (OFFSET_REMEASURE): measure again the offset of each item holder in racks marked since its last
    measurement (an item left it, or a return), from where the arm is (no move). A grid measurement replaces the
    holder's correction (the planner's holder and the items it believes in it move by the difference); a holder the
    arm hides keeps its mark for the next transfer; a caps measurement (half or more of its slots occupied) is not
    taken (the caps' mean gets noisier as items leave; the grid is what removals uncover)."""
    marks = getattr(job, "t034_remeasure", None)
    if not marks:
        return
    c = job.cell
    todo = [r for r in racks if r in marks]
    if not todo:
        return
    job.cam.capture(job.d)          # a look only (no move); the job's pending slots are left to its own looks
    job.captures += 1
    for rack in todo:
        if rack in tr.RACK_POSE:             # re-localised: its pose comes from the re-localisation
            marks.discard(rack)
            continue
        rt, centre, _ = cfg.RACKS[rack]
        centres = [t7.slot_xy(rt, centre, i, j) for i in range(rt.nx) for j in range(rt.ny)]
        off = vision.rack_offset(job.cam, rt, centre, centres, t7.seated_top(rack))
        rec = {"checkpoint": "rack_offset_again", "rack": rack, "measured": off, "t": round(job.d.time, 3)}
        start = (getattr(job, "t034_start_offsets", None) or {}).get(rack) or {}
        earlier = getattr(job, "t034_last_offsets", {}).get(rack, start.get("offset_mm"))
        if off.get("status") != "ok":
            rec["result"] = "hidden: kept for the next transfer"
        elif off.get("method") != "grid_item" or start.get("method") != "grid_item":
            marks.discard(rack)
            rec["result"] = "not taken (not measured by its grid, now or at the job start)"
        elif off.get("standing", 0) > start.get("standing", 0):
            marks.discard(rack)
            rec["result"] = "not taken (more items standing than at the job start)"
        elif earlier is None or float(np.hypot(*np.subtract(off["offset_mm"], earlier))) > REMEASURE_MAX_CHANGE_MM:
            marks.discard(rack)
            rec["result"] = f"not taken (more than {REMEASURE_MAX_CHANGE_MM} mm from the earlier measurement)"
        else:
            marks.discard(rack)
            job.t034_last_offsets = {**getattr(job, "t034_last_offsets", {}), rack: off["offset_mm"]}
            dxy, verdict = recovery.correction(off)
            if verdict == "beyond clamp: operator":
                rec["result"] = "not taken (beyond clamp)"
            else:
                new = np.zeros(2) if dxy is None else np.asarray(dxy, float)
                old = np.asarray(tr.RACK_OFFSET.get(rack, (0.0, 0.0)), float)
                delta = new - old
                if dxy is None:
                    tr.RACK_OFFSET.pop(rack, None)
                else:
                    tr.RACK_OFFSET[rack] = (float(new[0]), float(new[1]))
                bodies = [c.tube_body[n] for (r, _), n in job.contents.items() if r == rack and n in c.tube_body]
                if float(np.hypot(*delta)) > 0:
                    c.planner.shift_rack(c.model.body(rack).id, bodies, delta)
                rec.update(result=verdict, correction_mm=[round(float(x) * 1000, 2) for x in new],
                           change_mm=[round(float(x) * 1000, 2) for x in delta])
        job.mem.append(rec)
        job.t034_offsets_again = getattr(job, "t034_offsets_again", []) + [
            {k: v for k, v in rec.items() if k != "checkpoint"}]


def mark_remeasure(job, src, dst, slot, outcome):
    """Step 9: after a transfer, the item holders to measure again: both after a return (D59), else the source when
    the item is no longer in its slot there (the controller's own record)."""
    if not OFFSET_REMEASURE:
        return
    marks = job.__dict__.setdefault("t034_remeasure", set())
    holders = [r for r in dict.fromkeys((src, dst)) if cfg.RACKS[r][0].tube.name in ITEM_NAMES]
    if "returned to its source slot" in (outcome or ""):
        marks.update(holders)
    elif src != dst and src in holders and (src, tuple(slot)) not in job.contents:
        marks.add(src)


def relocated_in_job(job):
    """Step 8: a holder was re-localised in this job."""
    return any(r.get("result") == "relocated" for r in getattr(job, "relocations", None) or [])


def missed_grasp(job, rt, body, name, src, dst, slot, target, q, log, actions, timing, rec):
    """Step 8: the grasp closed on nothing (t007's "grasp failed"; the hand is open and back above the slot). The source
    slot is looked at again (from the park pose if hidden). The item still there: one more grasp and transfer (as a
    re-seat continues its transfer), with the after-place look; a second miss is the operator's. The slot empty: a
    bottle goes to the table search (step 5), any other item to the operator."""
    d = job.d
    job.capture("missed_look")
    img = job.measure(src, slot)
    if img.get("status") == "unknown":
        q = job.park(q, "missed_look")
        img = job.measure(src, slot)
    fused = fusion.fuse_pre_pick(img, rt.tube.cap_od * 1000)
    log("missed_look", image=img, fused=fused)
    rec["missed_look"] = fused["state"]
    if fused["state"] == "present":
        if "operator" in actions:          # t007's call for the miss: taken back, the cell continues by itself
            actions.remove("operator")
        actions.append("regrasp_after_miss")
        res2, q = t7.transfer(job, src, dst, slot, q, None, name, (d.time, {}, [], []), target)
        out2 = res2.get("outcome") or ""
        log("regrasp_after_miss", outcome=out2)
        if out2.startswith("placed") and res2.get("placed_at"):
            pa = (res2["placed_at"][0], tuple(res2["placed_at"][1]))
            st, q = after_place_look(job, pa, q, log, rec)
            if st == "seated":
                return "placed after a regrasp", pa, q
            return not_seated(job, rt, body, name, src, slot, pa, st, q, log, actions, timing, rec)
        actions.append("operator")
        return f"operator called: regrasp after a missed grasp: {out2[:100]}", None, q
    if fused["state"] == "source_empty" and rt.tube.name in items.DROP_SAFE:
        return recover_bottle(job, rt, body, name, src, slot, target, q, log, actions, timing, rec)
    actions.append("operator")
    return f"operator called: grasp failed, source slot {fused['state']}", None, q


def recoverable(outcome):
    """The operator calls the bottle recovery acts on: where the bottle may have left the hand or is still held after
    a slip. Not: a rack that moved (its pose, and so the planned slot, is not known: the operator), a slot not seen,
    a source found empty, a blocked destination (D59 handles it), no safe path (the planner's answer stands)."""
    skip = ("rack moved", "rack_moved", "source slot not seen", "source_empty", "returned to its source slot",
            "destination", "no safe regrasp", "pre_place", "no safe path")
    return not any(s in outcome for s in skip)


# --- (b) the after-place look -----------------------------------------------------------------------------------------
def after_place_look(job, placed_at, q, log, res):
    """The cell's own look at the slot it just placed into, from where the hand is after the look move; from the park
    pose if the arm hides the slot. Returns (state, arm q); the time is added to the transfer's cycle."""
    rack, slot = placed_at[0], tuple(placed_at[1])
    t0 = job.d.time
    job.capture("after_place")
    img = job.measure(rack, slot)
    fused = fusion.fuse_seated(img, t7.seated_top(rack))
    parked = False
    if fused["state"] == "unclear":
        q = job.park(q, "after_place")
        img = job.measure(rack, slot)
        fused = fusion.fuse_seated(img, t7.seated_top(rack))
        parked = True
    rt = cfg.RACKS[rack][0]
    if (MOVED_SEAT_MM is not None and fused["state"] == "seated" and rt.tube.name in items.DROP_SAFE
            and not _CURRENT.get("seat_looks") and relocated_in_job(job)
            and float(np.hypot(*(img.get("base_offset_mm") or img["offset_mm"]))) > MOVED_SEAT_MM):     # step 8: re-seat once (MOVED_SEAT_MM)
        fused = {"state": "not_seated", "reasons": fused["reasons"] + [f"over {MOVED_SEAT_MM} mm after a re-localisation"]}
    _CURRENT["seat_looks"] = _CURRENT.get("seat_looks", 0) + 1      # the first look of the job's transfer only
    _CURRENT["last_look"] = img
    dt = round(job.d.time - t0, 3)
    job.pending = [x for x in job.pending if (x[0], tuple(x[1])) != (rack, slot)]
    job.mem.set_slot(rack, slot, "placed" if fused["state"] == "seated" else fused["state"])
    job.audit[f"{rack} {slot[0]} {slot[1]}"] = {**fused, "at": "after_place", "tube": res.get("tube")}
    log("after_place_look", rack=rack, slot=list(slot), fused=fused, parked=parked, s=dt)
    prev = res.get("after_place") or {}
    first = prev.get("first") or {"state": fused["state"], "reasons": [str(x)[:120] for x in fused.get("reasons", [])][:3],
                                  "offset_mm": img.get("base_offset_mm") or img.get("offset_mm"),
                                  "tilt_deg": img.get("tilt_deg")}      # step 12: the record keeps the first look
    res["after_place"] = {"state": fused["state"], "parked": parked or prev.get("parked", False),
                          "s": round(dt + (prev.get("s") or 0.0), 3), "looks": prev.get("looks", 0) + 1,
                          "first": first}
    for k in ("cycle_s", "robot_cycle_s"):
        if res.get(k) is not None:
            res[k] = round(res[k] + dt, 3)
    return fused["state"], q


def not_seated(job, rt, body, name, src, slot, placed_at, state, q, log, actions, timing, rec):
    """The after-place look did not see the item seated: re-seat it (pick it up again from the slot and lower it
    again), each re-seat followed by its own look, at most MAX_RESEATS times (step 8: once); or if the slot is empty
    (it fell), the table search; else the operator."""
    rack, pslot = placed_at[0], tuple(placed_at[1])
    rec["after_place_state"] = state
    if state == "not_seated":
        for k in range(MAX_RESEATS):
            lean = leaning_out(job, rt, rack, pslot, _CURRENT.get("last_look"))
            if lean is not None:               # step 10: not in its hole: nothing touches it
                log("leaning_out", tilt_deg=lean, limit_deg=in_hole_lean_deg(rt))
                actions.append("operator")
                return (f"operator called: item leaning {lean:.1f} deg, out of its hole (not re-seated)"), None, q
            actions.append("reseat_after_look")
            res2, q = t7.transfer(job, rack, rack, pslot, q, None, name, (job.d.time, {}, [], []))
            log("reseat_after_look", outcome=res2["outcome"], reseat=k + 1)
            if not ((res2.get("outcome") or "").startswith("placed") and res2.get("placed_at")):
                break
            st, q = after_place_look(job, res2["placed_at"], q, log, rec)
            if st == "seated":
                return ("placed after re-seat" if k == 0 else f"placed after {k + 1} re-seats"), (rack, pslot), q
            if st != "not_seated":
                break
        actions.append("operator")
        return "operator called: placement not confirmed seated after a re-seat", None, q
    if state == "not_placed" and rt.tube.name in items.DROP_SAFE:
        actions.append("item_left_slot")
        return find_and_repick(job, rt, body, name, src, slot, (rack, pslot), q, log, actions, timing, rec,
                               items.UPRIGHT_LEAN_DEG, near=np.asarray(tr.slot_pose(rack, pslot)[1][:2]))
    actions.append("operator")
    return f"operator called: placement {state}", None, q


# --- (j) a returned item the camera does not confirm -------------------------------------------------------------------
def reseat_return(job, rt, name, src, dst, slot, q, log, actions, out):
    """(j) A returned item the look does not confirm seated: re-seated in its source slot, each re-seat followed by
    its own look, at most MAX_RESEATS times (step 9; step 8: once); still not confirmed: the operator."""
    if "operator" in actions:
        actions.remove("operator")
    img = None
    for k in range(MAX_RESEATS):
        lean = leaning_out(job, rt, src, slot, img)
        if lean is not None:                   # step 10: not in its hole: nothing touches it
            log("leaning_out", tilt_deg=lean, limit_deg=in_hole_lean_deg(rt))
            actions.append("operator")
            return out + f"; item leaning {lean:.1f} deg, out of its hole (not re-seated)", q
        actions.append("reseat_return")
        res2, q = t7.transfer(job, src, src, tuple(slot), q, None, name, (job.d.time, {}, [], []))
        log("reseat_return", outcome=res2["outcome"], reseat=k + 1)
        if not ((res2.get("outcome") or "").startswith("placed") and res2.get("placed_at")):
            break
        st, q = after_place_look(job, res2["placed_at"], q, log, {})
        img = _CURRENT.get("last_look")
        if st == "seated":
            actions.append("operator_notified")
            return t7.returned_message(True, dst, slot), q
        if st != "not_seated":
            break
    actions.append("operator")
    return out, q


_CURRENT = {}


class Defer(Exception):
    """Step 7: the transfer is not started (nothing has moved): the job loop takes it again later."""


def route_exists(planner, body, rack, slot, dst, pick, grip_q_, cap_offset, yaw):
    """Step 7: the lift and the drop-safe place to (dst, slot) planned from the grasp, the item attached in the
    planner's own model only for the check, then put back as it was. Returns (ok, why)."""
    a = planner._free_adr(body)
    saved, att = planner.world[a:a + 7].copy(), planner.attached
    try:
        q_grasp = pick["descend"][-1]
        planner.attach(body, q_grasp)
        lift = tr.plan_lift(planner, rack, slot, q_grasp, grip_q_, cap_offset, yaw)
        items.plan_place_low(planner, dst, slot, lift[-1], grip_q_)
        return True, None
    except PlanError as exc:
        return False, str(exc)[:160]
    finally:
        planner.attached = att
        planner.world[a:a + 7] = saved


def clear_look(job, rack, slot, measure, res):
    """Step 7: the source slot looked at from the first pose of CLEAR_LOOK_PINCHES at least CLEAR_LOOK_MIN_M from it
    that the arm can reach on a free joint path there and back; the overhead camera's measure there (the corner camera's
    if the overhead's is unknown), then the arm returns to where it was. No reachable pose: `res` unchanged."""
    c, d, p = job.cell, job.d, job.cell.planner
    cap, _ = tr.slot_pose(rack, slot)
    q0, g = arm_q(c, d), grip_q(c, d)
    tried = []
    for pin in CLEAR_LOOK_PINCHES:
        if math.hypot(pin[0] - cap[0], pin[1] - cap[1]) < CLEAR_LOOK_MIN_M:
            tried.append({"pinch": list(pin), "skipped": "near the slot"})
            continue
        try:
            q1, _ = p.solve(pin, tr.down(), q0, g)
            there, back = p.joint_path(q0, q1, g), p.joint_path(q1, q0, g)
        except PlanError as e:
            tried.append({"pinch": list(pin), "error": str(e)[:160]})
            continue
        t0 = d.time
        job.ex.run(there, V_TRANSIT, "transit", {})
        job.cam.capture(d)
        job.captures += 1
        out = measure(job, rack, slot)
        if out.get("status") == "unknown":
            out2 = corner_measure(job, rack, slot)
            out = out2 if out2["status"] in ("occupied", "empty") else {**out, "corner": out2}
        job.ex.run(back, V_TRANSIT, "transit", {})
        return {**out, "clear_look": {"pinch": list(pin), "s": round(d.time - t0, 3), "tried": tried,
                                      "before": {k: res.get(k) for k in ("status", "reason")}}}
    return {**res, "clear_look": {"tried": tried}}


def corner_measure(job, rack, slot):
    """Step 7: the slot seen by the D455 corner camera (one frame now), in world coordinates: the cap's top face
    (points within CORNER_CAP_BAND_M of the seated cap top, inside the cap's radius) gives "occupied" and the cap's
    offset; the pocket's floor seen with nothing at cap height gives "empty"; anything else "unknown"."""
    cam = getattr(job, "t034_corner_cam", None)
    if cam is None:
        cam = job.t034_corner_cam = vision.OverheadCamera(job.cell.model, "d455_corner", (1280, 720))
    cam.capture(job.d)
    rt = cfg.RACKS[rack][0]
    cap, _ = tr.slot_pose(rack, slot)
    P = cam.points(0, cam.h, 0, cam.w).reshape(-1, 3)
    P = P[np.isfinite(P).all(axis=1)]
    rxy = np.hypot(P[:, 0] - cap[0], P[:, 1] - cap[1])
    top = t7.seated_top(rack)
    # the cap's top face anywhere within CORNER_SEARCH_M beyond its seated circle: a circle centred on the slot would cut
    # the far side of an offset cap and pull its measured centre towards the slot's (development: 0.5 mm read for a
    # cap the overhead camera saw 1.5 mm off, which spoilt the re-seat's aim)
    on_cap = (rxy <= rt.tube.cap_od / 2 + CORNER_SEARCH_M) & (np.abs(P[:, 2] - top) <= CORNER_CAP_BAND_M)
    # the cap's diameter from the points' area, as the overhead measure: one pixel covers (R / f)^2 / cos(incidence)
    # of a level face at range R; a cap partly hidden reads small and is not taken (the fusion's diameter check)
    ray = np.array([cap[0], cap[1], top]) - cam.pos
    rng = float(np.linalg.norm(ray))
    px_area = (rng / cam.f) ** 2 / max(abs(ray[2]) / rng, 0.1)
    diam = 2 * math.sqrt(on_cap.sum() * px_area / math.pi)
    out = {"camera": "d455_corner", "cap_points": int(on_cap.sum()), "cap_diam_mm": round(diam * 1000, 1)}
    if on_cap.sum() >= CORNER_MIN_POINTS:
        if abs(diam * 1000 - rt.tube.cap_od * 1000) > fusion.CAP_DIAM_TOL_MM:
            return {**out, "status": "unknown", "reason": "cap partly hidden from the corner camera"}
        off = P[on_cap, :2].mean(axis=0) - cap[:2]
        return {**out, "status": "occupied", "cap_top_z": round(float(np.max(P[on_cap, 2])), 4),
                "offset_mm": [round(float(off[0]) * 1000, 2), round(float(off[1]) * 1000, 2)]}
    floor = (rxy <= rt.hole / 2 - 0.003) & (P[:, 2] < rt.grid_z - 0.003)
    high = (rxy <= rt.hole / 2) & (P[:, 2] > rt.grid_z + 0.01) & (P[:, 2] < top + 0.01)
    out.update(floor_points=int(floor.sum()), high_points=int(high.sum()))
    if floor.sum() >= CORNER_MIN_POINTS and high.sum() < CORNER_MIN_POINTS:
        return {**out, "status": "empty"}
    return {**out, "status": "unknown", "reason": "not seen by the corner camera"}


class _V5Mark:
    """For t007.relocate's mark step: the side tab read by v5 in the look that found the holder."""

    def __init__(self, state):
        self.state = state

    def mark(self, d, depth, rt, centre, yaw):
        r = (self.state.get("loc") or {}).get("holder")
        if r is None:
            return {"status": "unread", "reason": "no v5 look"}
        m = r.get("mark") or {}
        if m.get("status") != "ok":
            return {"status": "unread", "reason": m.get("reason", "unread")}
        # v5's full yaw (the A1 end read), against the yaw find_rack returned (yaw0): a flip when half a turn apart
        flip = abs((m["yaw"] - yaw + math.pi) % (2 * math.pi) - math.pi) > math.pi / 2
        return {"status": "ok", "flip": bool(flip), "yaw": m["yaw"]}


def v5_views(job):
    """Step 6 (c): one look of the overhead camera and the corner camera (depth and colour, ideal renders as the cell's
    other looks) as agent_id_v5 views, each with the robot masked from the arm's joint readings."""
    c, d = job.cell, job.d
    st = getattr(job, "t034_v5", None)
    if st is None:
        m = c.model
        cams = {}
        for name, mount, roll in (("rack_rgbd", cfg.SUPERVISOR_CAMERA, cfg.SUPERVISOR_CAMERA_ROLL_DEG),
                                  ("d455_corner", cfg.D455_CORNER, cfg.D455_CORNER_ROLL_DEG)):
            w, h = mount[4]
            rgb = mujoco.Renderer(m, height=h, width=w)
            dep = mujoco.Renderer(m, height=h, width=w)
            dep.enable_depth_rendering()
            cams[name] = (A5.CameraCalib.from_mount(mount[1], mount[2], mount[3], mount[4], roll), rgb, dep)
        st = job.t034_v5 = {"cams": cams, "robot": A5.RobotMask(m)}
    q = st["robot"].joint_reading(d)
    views = []
    for name, (cal, rgb, dep) in st["cams"].items():
        rgb.update_scene(d, camera=name)
        dep.update_scene(d, camera=name)
        views.append({"name": name, "calib": cal, "depth": dep.render().astype(np.float32), "rgb": rgb.render().copy(),
                      "mask": st["robot"].mask(cal, q), "ideal": True})
    return views


def v5_find(job, rt, exclude):
    """Step 6 (c): the holder of type rt found by agent_id_v5.locate in one look, outside the footprints `exclude`
    (the other holders where the controller believes them), checked by v5's agree check. Returns (vision.find_rack's
    result, {"holder": v5's record}). Several candidates: the operator (not guessed)."""
    views = v5_views(job)
    with np.errstate(all="ignore"):
        _, found = A5.locate(views, mode="first")     # every holder type: a plate taken for the other is dropped
                                                        # by v5 (find_holders keeps the better check at one place)
    cands = []
    for r in found:
        if r["type"] != rt.name:
            continue
        inside = False
        for c0, yaw, (w, dd) in exclude:
            loc = _rot2(-yaw) @ (np.asarray(r["centre"], float) - np.asarray(c0, float))
            if abs(loc[0]) < w / 2 and abs(loc[1]) < dd / 2:
                inside = True
        if not inside:
            cands.append(r)
    rec = {"v5_candidates": [{"centre": r["centre"], "yaw": r["yaw"], "checked": r.get("checked"),
                              "mark": (r.get("mark") or {}).get("status"),
                              "refit": {k: (r.get("refit") or {}).get(k) for k in ("moved_mm", "turned_deg", "accepted")}}
                             for r in cands]}
    ok = [r for r in cands if r.get("checked")]
    if len(ok) != 1:
        why = "not found" if not cands else ("not checked (agree)" if not ok else "several candidates")
        return {"status": "not_found", "reason": f"v5: {why}", **rec}, {"holder": None}
    r = ok[0]
    # v5's side-tab flip is relative to v5's own yaw, so that yaw is returned as it is
    return {"status": "ok", "centre": [float(r["centre"][0]), float(r["centre"][1])], "yaw": float(r["yaw"]),
            "finder": "agent_id_v5", **rec}, {"holder": r}


def _rot2(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


# --- (h), (f) the bottle recovery -------------------------------------------------------------------------------------
def recover_bottle(job, rt, body, name, src, slot, target, q, log, actions, timing, rec):
    c, d, ex, p = job.cell, job.d, job.ex, job.cell.planner
    h, gap = held(job, rt)
    why = getattr(job, "t034_held", None)
    rec["start"] = {"held": h, "gap_mm": gap, "cause": why}
    hand_xy = p._place(arm_q(c, d)).site_xpos[p.site][:2].copy()
    if h and why == "askew":
        actions.append("operator")
        return ("operator called: bottle held askew, its base on its pocket's rim (its lean cannot be measured in "
                "the hand; set down, it would fall)"), None, arm_q(c, d)
    if h:
        ok, q, info = set_down_table(job, rt, body, name, src, q, log, timing)
        rec["set_down"] = info
        if not ok:
            actions.append("operator")
            return f"operator called: bottle held, no set-down ({info.get('error', '')[:80]})", None, arm_q(c, d)
        actions.append("set_down_table")
        return find_and_repick(job, rt, body, name, src, slot, target, q, log, actions, timing, rec,
                               items.SET_DOWN_LEAN_DEG, near=np.asarray(info["spot"]))
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    if gap < rt.tube.cap_od * 1000 + HELD_OPEN_MM:       # closed on nothing: open before moving
        ex.grip(255.0, open_ctrl, t5.OPEN_RAMP_S, t5.OPEN_HOLD_S, "open", timing)
    ex.hold_cap = None
    job.watch.carrying = False
    if p.attached is not None:
        p.attached = None
    q = t7.retreat(c, ex, timing, {body})
    return find_and_repick(job, rt, body, name, src, slot, target, q, log, actions, timing, rec,
                           items.UPRIGHT_LEAN_DEG, near=hand_xy)


def set_down_table(job, rt, body, name, src, q, log, timing):
    """(h) The held bottle, low, to the nearest free table point on its drop-safe route (where it is, if that is free;
    else the exit point of the holder position it is over), lowered until it stands, let go. Returns (ok, q, info)."""
    c, d, ex, p = job.cell, job.d, job.ex, job.cell.planner
    gq = grip_q(c, d)
    q = arm_q(c, d)
    site = p._place(q)
    pos = site.site_xpos[p.site].copy()
    yaw = tr.hand_yaw(p, q)
    margin = items.DROP_SAFE_MARGIN_M[rt.tube.name]
    z = items.low_z(src)
    if items._free(pos[:2], margin):
        spots = [pos[:2].copy()]
    else:
        r, s = items.source_of(pos[:2])
        if r is None:          # beside a holder, nearer than the carry's margin: where it is, if the bottle fits there
            if not items._free(pos[:2], rt.tube.od / 2 + SPOT_MIN_CLEAR_M):
                return False, q, {"error": "not over a holder nor over free table"}
            legs = [pos[:2].copy()]
        else:
            legs = [leg[0] for leg in items.side_legs(r, s, margin)]
        spots = [x for x in legs if items._free(x, margin)] or \
            [x for x in legs if items._free(x, rt.tube.od / 2 + SPOT_MIN_CLEAR_M)]
        spots.sort(key=lambda x: float(np.linalg.norm(x - pos[:2])))
    errors = []
    for spot in spots:
        try:
            _, segs, _ = items._legs(p, pos, [], np.append(spot, 0.0), z, yaw, yaw, q, gq)
            q1 = segs[-1][1][-1] if segs else q
            stand = rt.tube.length - rt.tube.cap_h / 2 + SET_DOWN_GAP_M
            down = p.cartesian_path([spot[0], spot[1], z], [spot[0], spot[1], stand], tr.down(yaw), q1, tr.FINE_STEP,
                                    gq)
            break
        except PlanError as exc:
            errors.append(str(exc)[:80])
    else:
        return False, q, {"error": "; ".join(errors)[:160]}
    t0 = d.time
    ex.hold_cap = None
    try:
        for _, path in segs:
            ex.run(path, cart_v(path, tr.APPROACH_STEP, SPEED["lift"]), "place_transit", timing)
    except t5.Halt as h:
        log("set_down_stopped", gate=h.gate)
    job.sup.reset_lower()
    ex.lowering, ex.lower_ok = True, True
    stopped = None
    try:
        ex.run(down, cart_v(down, tr.FINE_STEP, SPEED["lower"]), "lower", timing)
    except t5.Halt as h:
        stopped = h.gate
    finally:
        ex.lowering = False
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    ex.grip(255.0, open_ctrl, t5.OPEN_RAMP_S, t5.OPEN_HOLD_S, "open", timing)
    job.watch.carrying = False
    if p.attached is not None:
        p.detach([spot[0], spot[1], 0.0])
    else:
        p.set_body_pos(body, [spot[0], spot[1], 0.0])
    job.contents = {k: v for k, v in job.contents.items() if v != name}
    above = round(t7.pinch_z(c, d) - (rt.tube.length - rt.tube.cap_h / 2), 4)
    q = t7.retreat(c, ex, timing, {body})
    info = {"spot": [round(float(v), 4) for v in spot], "s": round(d.time - t0, 3), "lowering_stop": stopped,
            "pinch_above_stand_m": above}
    log("set_down_table", **info)
    return True, q, info


def look_for(job, rt, q, near, log, label):
    """Park, look; if no standing item of the type is seen near, look again from LOOK2_PINCH. Returns (cands, q)."""
    c, d, p = job.cell, job.d, job.cell.planner
    q = job.park(q, label)
    found = [x for x in items.find_standing(job.cam.depth, rt.tube.name)
             if float(np.linalg.norm(np.asarray(x["xy"]) - near)) <= FIND_NEAR_M]
    looks = 1
    if not found:
        try:
            q2, _ = p.solve(LOOK2_PINCH, tr.down(), q, grip_q(c, d))
            job.ex.run(p.joint_path(q, q2, grip_q(c, d)), V_TRANSIT, "transit", {})
            q = q2
            job.capture(label + "_2")
            found = [x for x in items.find_standing(job.cam.depth, rt.tube.name)
                     if float(np.linalg.norm(np.asarray(x["xy"]) - near)) <= FIND_NEAR_M]
            looks = 2
        except PlanError:
            pass
    found.sort(key=lambda x: float(np.linalg.norm(np.asarray(x["xy"]) - near)))
    log("table_look", found=found[:3], looks=looks)
    return found, q


def find_and_repick(job, rt, body, name, src, slot, target, q, log, actions, timing, rec, lean_max, near):
    """(f) Find the bottle standing on the free table, check it stands still, pick it up by its cap and carry it to its
    planned slot; the operator if it is not seen standing, leans more than lean_max, moves, or cannot be reached."""
    c, d, ex, p = job.cell, job.d, job.ex, job.cell.planner
    t0 = d.time
    found, q = look_for(job, rt, q, near, log, "table_look")
    rec["found"] = found[:3]
    if not found:
        actions.append("operator")
        return "operator called: bottle not found standing on the free table", None, q
    cand = found[0]
    still = None
    for _ in range(items.STILL_LOOKS):    # a bottle still rocking after its fall: look again until it stands still
        ex.seconds(items.STILL_WAIT_S)
        job.capture("table_still")
        again = [x for x in items.find_standing(job.cam.depth, rt.tube.name)
                 if float(np.linalg.norm(np.asarray(x["xy"]) - np.asarray(cand["xy"]))) <= 0.02]
        moved = float(np.linalg.norm(np.asarray(again[0]["xy"]) - np.asarray(cand["xy"]))) * 1000 if again else None
        log("table_still", moved_mm=None if moved is None else round(moved, 2),
            lean_deg=again[0]["lean_deg"] if again else None)
        if moved is None:
            break
        if moved <= items.STILL_MM:
            still = again[0]
            break
        cand = again[0]
    if still is None:
        actions.append("operator")
        return "operator called: bottle not standing still", None, q
    if still["lean_deg"] > lean_max:
        actions.append("operator")
        return f"operator called: bottle leans {still['lean_deg']:.1f} deg (limit {lean_max:g})", None, q
    again = [still]
    rack, pslot = target
    img = job.measure(rack, pslot)
    pre = fusion.fuse_pre_place(True, img)
    if guard.decide("pre_place", pre)["decision"] != "continue":
        actions.append("operator")
        return f"operator called: target {rack} {list(pslot)} not free for the re-pick", None, q
    actions.append("repick_table")
    out, placed, q = repick(job, rt, body, name, again[0], rack, pslot, q, log, timing, rec)
    rec["repick_s"] = round(d.time - t0, 3)
    if placed is None:
        actions.append("operator")
        return out, None, q
    job.mem.set_slot(src, slot, "empty")
    st, q = after_place_look(job, placed, q, log, rec)
    if st != "seated":
        actions.append("operator")
        return f"operator called: re-picked bottle {st}", None, q
    return "placed after re-pick from the table", placed, q


def repick(job, rt, body, name, cand, rack, slot, q, log, timing, rec):
    c, d, ex, p, sup = job.cell, job.d, job.ex, job.cell.planner, job.sup
    cap_mm = rt.tube.cap_od * 1000
    open_ctrl = ctrl_for_gap(c, rt.tube.cap_od + 2 * cfg.GRASP_CLEARANCE)
    gq_open = c.open_grip[rt.tube.name]
    x, y = cand["xy"]
    cap = np.array([x, y, cand["top_m"] - rt.tube.cap_h / 2])
    p.set_body_pos(body, [x, y, 0.0])
    d.ctrl[c.grip_act] = open_ctrl
    pick, errors = None, []
    y0 = tr.grasp_yaw(rack)
    for yaw in (y0, y0 + math.pi / 2, y0 + math.pi, y0 - math.pi / 2):
        rot = tr.down(yaw)
        try:
            z_above = tr.TRANSIT_Z if tr.EMPTY_Z is None else tr.EMPTY_Z
            above = np.array([x, y, z_above])
            q_above, _ = p.solve(above, rot, q, gq_open, {body})
            transit = p.joint_path(q, q_above, gq_open, {body})
            pre = cap + [0, 0, cfg.PREGRASP_LIFT if tr.PICK_PRE_LIFT is None else tr.PICK_PRE_LIFT]
            approach = p.cartesian_path(above, pre, rot, q_above, tr.APPROACH_STEP, gq_open, {body})
            descend = p.cartesian_path(pre, cap, rot, approach[-1], tr.FINE_STEP, gq_open, {body})
            pick = {"transit": transit, "approach": approach, "descend": descend}
            break
        except PlanError as exc:
            errors.append(f"yaw {yaw:.2f}: {str(exc)[:80]}")
    if pick is None:
        log("repick_plan", errors=errors)
        return "operator called: bottle on the table not reachable", None, q
    t7.fast_pick(ex, pick, timing, (gq_open, {body}))
    ex.grip(open_ctrl, 255.0, t5.CLOSE_RAMP_S, t7.FAST_CLOSE_HOLD_S, "close", timing)
    gap = sup.finger_gap_mm(arm_q(c, d), grip_q(c, d))
    fused = fusion.fuse_grasp(sup.grasp(arm_q(c, d), grip_q(c, d), cap_mm, d.time), round(gap, 2))
    g = guard.decide("grasp", fused)
    log("repick_grasp", fused=fused, guard=g)
    if g["decision"] != "continue":
        ex.grip(255.0, open_ctrl, t5.OPEN_RAMP_S, t5.OPEN_HOLD_S, "open", timing)
        q = t7.retreat(c, ex, timing, {body})
        return "operator called: re-pick grasp failed", None, q
    q_grasp = pick["descend"][-1]
    p.attach(body, q_grasp)
    job.watch.carrying = True
    ex.hold_cap, ex.next_hold = cap_mm, d.time
    ex.tripped, ex.weak_grip = [], False
    sup.reset_grip()
    try:
        place = items.plan_place_low(p, rack, slot, q_grasp, grip_q(c, d), from_table=True)
    except PlanError as exc:
        log("repick_place_plan", error=str(exc)[:160])
        c.t034_hold_still = False
        ok, q, info = set_down_table(job, rt, body, name, rack, q_grasp, log, timing)
        return "operator called: no drop-safe path from the table", None, q
    rec["repick_route"] = place["drop_safe"]
    try:
        t7.fast_place(ex, place, timing, (grip_q(c, d), ()), rt.tube.name, rack)
    except (t5.Halt, t5.GripSlow) as exc:
        ex.lowering = False
        log("repick_carry_stopped", error=f"{type(exc).__name__}: {getattr(exc, 'gate', '')}")
        return "operator called: re-picked bottle stopped in the carry", None, arm_q(c, d)
    ex.lowering = False
    rel_ok = sup.release(arm_q(c, d), grip_q(c, d), cap_mm, d.time, ex.lower_ok)
    log("repick_release", ok=bool(rel_ok))
    if not rel_ok:
        return "operator called: re-picked bottle release unsafe", None, arm_q(c, d)
    ex.hold_cap = None
    t7.fast_open(ex, sup, 255.0, open_ctrl, cap_mm, timing)
    job.watch.carrying = False
    _, seat = tr.slot_pose(rack, slot)
    p.detach(seat)
    job.mem.set_slot(rack, slot, "placed_unverified")
    job.contents[(rack, tuple(slot))] = name
    job.pending.append((rack, slot, name))
    retract = tr.plan_retract(p, body, rack, slot, place["lower"][-1], gq_open, yaw=place["yaw"],
                              aim_shift=place["aim_shift"])
    t7.fast_straight(ex, retract, "retract", timing)
    return "placed", (rack, tuple(slot)), retract[-1]
