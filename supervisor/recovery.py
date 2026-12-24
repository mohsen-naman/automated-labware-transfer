"""Recovery policy and command correction for tube transfers (T007).

Port of the earlier supervisor's V0.1 recovery path (bounded retry after a verified slip, `post_release.py`,
`camera_retry.py`) and command correction (`command_correction`: deadband and clamp), adapted
to racks. The guard still has final authority; this module only proposes the next action from
the fused evidence, the memory and the budgets.

Actions:
  skip             the source slot is empty: record it and go on with the next tube.
  put_back         the hold check tripped during the lift, low over the source slot, and the fingers
                   hold nothing any more (the tube dropped back): open, retract, look from the park pose, and
                   regrasp once, aimed at the measured cap, if the camera sees the right cap at the
                   seated height within REGRASP_OFFSET_MM of the slot centre (the tube may lean).
  operator         anything the cell cannot verify or recover safely: stop and call the operator.
                   A tube still in the fingers stays held (no drop over the racks).
  spare_slot       (version 1; replaced by D59 from version 2 on) the destination is occupied: place the
                   tube in the first free slot of the spare
                   (aux) rack for that size instead.
Command correction: a rack whose measured offset exceeds DEADBAND_MM is corrected in every slot
pose; one beyond CLAMP_MM is not corrected but reported to the operator.
"""
import math

import numpy as np

LOW_TRIP_M = 0.06        # hold trip with the pinch at most this far above the grasp: the tube's lower end is still in or just above its hole
DEADBAND_MM = 0.75       # rack offsets below this are within measurement error (about 0.3 mm since T008b;
                         # was 1.5 mm, below the old 1.65 mm p95 error, so noise triggered 514 wrong corrections in T008)
FAST_DEADBAND_MM = 0.3   # T011 phase 3 (with the fast execution): the rack offset measurement error (dev check: 0.23 mm
                         # mean, 0.42 mm p95 over 228 rack measurements), so offsets above it are corrected
CLAMP_MM = 10.0          # larger offsets are a misplaced rack: report, do not correct
SPARE = {"r15_dst": "r15_aux", "r50_dst": "r50_aux"}


REGRASP_YAWS = (math.pi / 4, -math.pi / 4)   # the two rack diagonals (D5), tried in this order
REGRASP_OFFSET_MM = 8.0  # regrasp at the measured cap if it is at most this far from the slot centre
CAP_DIAM_TOL_MM = 4.0    # and the right cap size (as fusion.CAP_DIAM_TOL_MM)
CAP_TOP_TOL_M = 0.003    # and its top at the seated height (the tube stands in its hole, maybe leaning)
EMPTY_GAP_BELOW_MM = 2.5   # settled finger gap below (tube body diameter - this): nothing is held any more


def held_by_body(settled_gap_mm, body_od_mm, cap_od_mm):
    """The fingers closed past the cap onto the tube body: the cap rests on top of the pads (T013)."""
    return body_od_mm - EMPTY_GAP_BELOW_MM <= settled_gap_mm < cap_od_mm - EMPTY_GAP_BELOW_MM


def after_hold_trip(phase, pinch_above_grasp_m, settled_gap_mm, body_od_mm, cap_od_mm=None, carry_low=False):
    """carry_low (T013): if the tube is held by its body, its cap rests on the pads: it hangs upright, higher
    in the hand by a height known from the gripper's own geometry. Carry it on and place it with the
    pinch lowered by that height (action "carry_low"). Without carry_low, the T007-T012 rules below."""
    if carry_low and cap_od_mm is not None and phase in ("lift", "place_transit") \
            and held_by_body(settled_gap_mm, body_od_mm, cap_od_mm):
        return "carry_low"
    if carry_low and phase == "lift" and settled_gap_mm < body_od_mm - EMPTY_GAP_BELOW_MM:
        # The lift is straight up over the source slot, so a dropped tube fell towards its own hole,
        # from any height. Open the empty hand, look: the camera decides whether it is regrasped.
        return "put_back"
    return _after_hold_trip_t007(phase, pinch_above_grasp_m, settled_gap_mm, body_od_mm)


def _after_hold_trip_t007(phase, pinch_above_grasp_m, settled_gap_mm, body_od_mm):
    """After the hold check trips and the fingers settle:
    put_back  the trip came during the lift, low over the source slot, and the fingers hold nothing:
              the tube has dropped back towards its hole. Open, retract, look, maybe regrasp.
    operator  anything else. If the fingers still hold the tube (a 15 mL cap can pop up through the
              pads, leaving the tube held by its body), keep holding: opening over the rack threw
              the tube out of the rack in development, and lowering it first was not collision-free."""
    if (phase == "lift" and pinch_above_grasp_m <= LOW_TRIP_M
            and settled_gap_mm < body_od_mm - EMPTY_GAP_BELOW_MM):
        return "put_back"
    return "operator"


def after_put_back(image, seated_top_z, cap_od_mm, memory, tube):
    """After a put-back: regrasp once, aimed at the measured cap, if the camera sees the right cap
    at the seated height near the slot centre. Returns (action, cap offset in m)."""
    if image.get("status") != "occupied":
        return "operator", None
    off = image["offset_mm"]
    ok = (abs(image["cap_diam_mm"] - cap_od_mm) <= CAP_DIAM_TOL_MM
          and abs(image["cap_top_z"] - seated_top_z) <= CAP_TOP_TOL_M
          and max(abs(off[0]), abs(off[1])) <= REGRASP_OFFSET_MM)
    if ok and memory.take(tube, "retry"):
        return "regrasp", (off[0] / 1000.0, off[1] / 1000.0)
    return "operator", None


def spare_slot(memory, dst_rack, rack_type):
    """First slot of the spare rack that memory does not record as used."""
    aux = SPARE.get(dst_rack)
    if aux is None:              # the destination is itself a spare rack (T013 re-seat)
        return None, None
    for i in range(rack_type.nx):
        for j in range(rack_type.ny):
            if memory.slot(aux, (i, j)) in (None, "empty"):
                return aux, (i, j)
    return None, None


def correction(offset):
    """Command correction for one rack from its measured offset (mm). Returns (dxy in m or None, verdict)."""
    if offset.get("status") != "ok":
        return None, "not measured"
    if offset.get("beyond_window"):          # T035 L1 (d): clipped grid, the true offset is larger than measured
        return None, "beyond clamp: operator"
    off = np.asarray(offset["offset_mm"], float)
    n = float(np.hypot(*off))
    if n < DEADBAND_MM:
        return None, "within deadband"
    if n > CLAMP_MM:
        return None, "beyond clamp: operator"
    return off / 1000.0, "corrected"


# --- T022 (V2): a tube tilted in the fingers. Used only when a V2 study switches the tilt check on.
TILT_SKIP_DEG = 2.5      # below this the measured tilt is within the measurement error: no correction (the D40 path)
TILT_MAX_DEG = 20.0      # largest tilt corrected with the wrist into the destination (neighbours around it). Beyond
                         # it: set down and grasp again. With D59 (V2_BLOCKED_STOP) the set-down goes into the tube's
                         # own source slot, among its neighbours: the planner's collision check guards them, and no
                         # collision-free path means an operator call (T022: 15 mL at +30 deg found none; 50 mL did)
TILT_PHI_MAX_DEG = 3.0   # the tube turned out of the pads' plane by more than this: not a pivot about the pad line
TILT_SLIDE_MAX_M = 0.010  # the tube slid this far along its axis in the pads: grasp it again
TILT_RMS_MAX_MM = 1.0    # the cylinder fit is not trusted beyond this
TILT_MIN_POINTS = 200


def tilt_action(meas, nominal_base_m):
    """From the show-pose measurement (vision.measure_held_tube): skip (straight within the measurement error),
    correct (turn the wrist and place), set_down (put it down, correcting the tilt there, then grasp it again: in a
    free spare slot in version 1 of T022; with D59 (V2_BLOCKED_STOP) in the tube's own source slot, among its
    neighbours, guarded by the planner's collision check, an operator call if no path), or operator (the tube's axis
    could not be measured). Returns (action, reason)."""
    if meas.get("status") != "ok" or meas["n"] < TILT_MIN_POINTS or meas["rms_mm"] > TILT_RMS_MAX_MM:
        return "operator", "tube axis not measured: " + str({k: meas.get(k) for k in ("status", "reason", "n", "rms_mm")})
    th = abs(meas["theta_deg"])
    if abs(meas["phi_deg"]) > TILT_PHI_MAX_DEG:
        return "set_down", f"tube turned {meas['phi_deg']} deg out of the pads' plane"
    if abs(meas["base_m"] - nominal_base_m) > TILT_SLIDE_MAX_M:
        return "set_down", f"tube slid {round((meas['base_m'] - nominal_base_m) * 1000, 1)} mm in the pads"
    if th < TILT_SKIP_DEG:
        return "skip", f"tilt {meas['theta_deg']} deg, within the measurement error"
    if th <= TILT_MAX_DEG:
        return "correct", f"tilt {meas['theta_deg']} deg"
    return "set_down", f"tilt {meas['theta_deg']} deg, over {TILT_MAX_DEG} deg"


def setdown_slot(memory, rack_type, racks):
    """A free slot of the spare rack for this tube size whose eight neighbours memory also records as free, so a
    set-down can disturb no tube. racks: name -> rack type. Returns (rack, slot) or (None, None)."""
    for aux in SPARE.values():
        if racks[aux] is not rack_type:
            continue
        free = lambda i, j: memory.slot(aux, (i, j)) in (None, "empty")     # noqa: E731
        for i in range(rack_type.nx):
            for j in range(rack_type.ny):
                if all(free(i + a, j + b) for a in (-1, 0, 1) for b in (-1, 0, 1)
                       if 0 <= i + a < rack_type.nx and 0 <= j + b < rack_type.ny):
                    return aux, (i, j)
    return None, None
