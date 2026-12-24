"""Rack-to-rack tube transfer: motion plans for pick and place (T004).

Every plan comes from controller/planner.py, so it uses only the controller's belief of the
cell (nominal layout plus its own task log) and the robot's joints. Execution and scoring
live in the tool that runs the task.

One transfer:
  pick:  joint move to TRANSIT_Z above the source slot, straight approach to pregrasp,
         slow straight descent to the cap, (close), straight lift back to TRANSIT_Z with the
         tube attached;
  place: joint move to TRANSIT_Z above the destination slot, straight approach to preplace,
         slow straight lowering until the tube base is RELEASE_GAP above its seat, (open),
         straight retract to TRANSIT_Z.
"""
import math

import numpy as np

import cell_config as cfg
from cell import slot_xy
from ik import ArmIK
from planner import PlanError

TRANSIT_Z = 0.30          # pinch height between racks: carried tube bottoms clear the caps by about 6 cm
GRASP_YAW = math.pi / 4   # close along the rack diagonal (decision D5)
ITEM_GRASP_YAW = {}       # T034: {rack: closing angle} for holders of the item cell (controller/items.enable)
RELEASE_GAP = 0.003       # tube base above its seat when the gripper opens
APPROACH_STEP = 0.01      # m between waypoints on fast straight segments
FINE_STEP = 0.004         # m between waypoints near caps and rack holes
PARK_PINCH = (-0.35, -0.35, 0.45)  # over the empty table corner: the overhead camera sees every slot (T006)

# Command correction (T007): measured rack offsets the controller applies to every slot pose.
# Filled only by the supervisor's camera measurement (supervisor/vision.py rack_offset), never
# from the simulator. Cleared at the start of each job.
RACK_OFFSET = {}
# T022 (V2, D53): a rack the supervisor re-localised after it was moved: rack -> (x, y, yaw) of its centre, from the
# overhead camera only (supervisor/vision.py find_rack). It replaces the nominal centre and RACK_OFFSET for that rack.
# Empty unless a V2 study's rack check found a moved rack; cleared at the start of each job.
RACK_POSE = {}


def rack_yaw(rack):
    """The rack's yaw as the controller believes it (0 unless re-localised)."""
    return RACK_POSE[rack][2] if rack in RACK_POSE else 0.0


def grasp_yaw(rack):
    """The rack-diagonal closing angle in this rack: GRASP_YAW turned with the rack (D5, T022).
    T034: a holder of the item cell may close at its own angle (ITEM_GRASP_YAW, empty for the tubes)."""
    base = ITEM_GRASP_YAW.get(rack, GRASP_YAW)
    return base + rack_yaw(rack) if rack in RACK_POSE else base


def rack_centre(rack):
    """The rack's centre as the controller believes it."""
    if rack in RACK_POSE:
        return np.array(RACK_POSE[rack][:2], float)
    ox, oy = RACK_OFFSET.get(rack, (0.0, 0.0))
    return np.array(cfg.RACKS[rack][1], float) + [ox, oy]

# Low route for a carried tube (T013b, D37). Off by default: the registered studies before T013b used the
# straight transit at TRANSIT_Z. On: the tube leaves its source rack low (its base ROUTE_CLEAR above the
# caps around it, per tube), moves toward the arm base to a pinch radius of ROUTE_R, where no rack lies, swings
# around the base on that circle, and enters the destination rack low the same way. A tube that slips out
# over a rack then falls 1.5 cm (50 mL) or 4 cm (15 mL) instead of about 7 cm, and the swing does not pass over other racks.
LOW_ROUTE = False
# Carried tube base above the cap tops of a rack it passes over, per tube. A 15 mL tube that slips usually
# slides about 27 mm until its cap rests on the pads (pad top above the pinch + half the cap): with less room
# its base lands on the caps around it and it is lost (T013b development). A 50 mL tube that slips mostly
# falls out whole, so it is carried as low as is safe.
ROUTE_CLEAR = {"15ml": 0.040, "50ml": 0.015}
# T034: the items (design note, section 7). The cryovial takes the 15 mL tube's 40 mm: with 15 mm its route height
# (112 mm) lay below the place approach's start (cap + PREGRASP_LIFT, 128.5 mm), so the approach went up, then the
# lowering down, a reversal that raised the lowering effort to 13 N m (step 2 development).
ROUTE_CLEAR.update(cryo2=0.040, bottle100=0.015, bottle250=0.015)
ROUTE_R = 0.30            # pinch radius from the arm base axis for the swing; every rack is >= 0.12 m away
ROUTE_SAME_M = 0.01       # source and destination closer than this (a re-seat): no route, straight down


# T011 (D26): the slow descent to the cap starts this far above it. None (default, the studies before T011): the
# whole approach ends at cfg.PREGRASP_LIFT. The fast execution sets arm_control.FAST_PREGRASP_LIFT: the straight
# line down is the same, only the point where the speed drops moves closer to the cap.
PICK_PRE_LIFT = None
# T011 (D26), set with the fast execution; off by default (the studies before T011):
# ALIGN_CARRY: on the low route the hand turns so the fingers close along the radial line to the arm base: the out
#   leg turns the hand while it moves, the swing keeps the hand's angle to the radial line, the in leg turns it back
#   to the rack diagonal. The swing's sideways (centripetal) load then presses the cap into a pad instead of pushing
#   it along the pads, where it crept (T011 development). At the cap and in the slot the fingers close along the rack
#   diagonal GRASP_YAW as before (D5); the 2F-85 is symmetric under a half turn, so every hand angle is chosen modulo
#   pi, whichever needs the least turning. (In development, grasping along the other diagonal when it is closer to
#   the radial line turned the hand less but tripled the 15 mL placement error, and turning the hand during the lift
#   made the lift slower than the turn it saved; neither is used.) A route that cannot be planned so falls back to the
#   plain low route.
# EMPTY_Z: pinch height of the empty hand between racks (None: TRANSIT_Z); a pick plan that fails at EMPTY_Z is
#   planned again at TRANSIT_Z.
ALIGN_CARRY = False
EMPTY_Z = None
ALIGN_FLIP = False        # T022 (V2): an aligned route that cannot be planned is tried with the hand's other half turn on
                          # the radial line before falling back to the plain low route, whose swing has the fingers
                          # across the radial line, so the swing's centripetal load slides the tube along the pads
                          # (3 mm on the long swing to a rack moved to the -x side; T022 development)
TURN_STEP = 0.04          # rad, largest hand turn between two waypoints of a turning straight line
# T011 phase 3 (with ALIGN_CARRY): a placed tube's centre ends a fixed offset from the pinch's aim, per tube size,
# in the table frame (x, y) in m; the place aims the pinch that much the other way. None: no compensation.
# Calibrated with the overhead camera on the fast motion (docs/calibration/T011-place-offset.md). The offset is the
# same for both half-turns of the hand, so it is not held in the gripper's frame.
PLACE_OFFSET_M = None
FAST_PLACE_OFFSET_M = {"15ml": (-0.00014, -0.00018), "50ml": (0.00034, -0.00078)}   # set as PLACE_OFFSET_M with FAST


def hand_yaw(planner, q):
    """Angle of the fingers' closing axis (the pinch frame's y axis) in the table plane, from the arm's own joints."""
    R = planner._place(q).site_xmat[planner.site].reshape(3, 3)
    return math.atan2(R[1, 1], R[0, 1])


def nearest_rep(yaw, target):
    """yaw + k pi closest to target: the same finger axis, the least turning."""
    return yaw + math.pi * round((target - yaw) / math.pi)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def turning_line(planner, p0, p1, yaw0, yaw1, q, step, grip_q, ignore=()):
    """Straight pinch line from p0 to p1 on which the hand turns from yaw0 to yaw1."""
    n_turn = int(math.ceil(abs(yaw1 - yaw0) / TURN_STEP))
    return planner.cartesian_path(p0, p1, None, q, step, grip_q, ignore,
                                  rot_at=lambda f: down(yaw0 + f * (yaw1 - yaw0)), min_steps=n_turn)


def pick_yaw(planner, cap, q_from, yaw=None):
    """T011 (ALIGN_CARRY): the grasp angle (GRASP_YAW, or yaw, modulo pi) that the empty transit reaches with the
    least wrist turning: during a joint move the hand turns with the base, so aim at the current angle plus the
    base's turn."""
    yaw = GRASP_YAW if yaw is None else yaw
    pos = planner._place(q_from).site_xpos[planner.site].copy()
    turn = wrap(math.atan2(cap[1], cap[0]) - math.atan2(pos[1], pos[0]))
    return nearest_rep(yaw, hand_yaw(planner, q_from) + turn)


def route_z(rack, drop=0.0):
    """Pinch height that keeps a carried tube's base ROUTE_CLEAR above the caps seated in `rack`.
    drop: how much higher the tube hangs in the hand than in a normal grasp (T013 carry low)."""
    rt = cfg.RACKS[rack][0]
    seat_z = rt.base_t + 0.0005
    below_pinch = rt.tube.length - rt.tube.cap_h / 2 - drop
    return seat_z + rt.tube.length + ROUTE_CLEAR[rt.tube.name] + below_pinch


def plan_route(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False, flip=False):
    """Low route from the current pinch position (above the source, at route height) to above (rack, slot)
    at route height. Returns (segments, configuration at the end, hand angle at the end); each segment is
    (kind, path), kind "cartesian" (straight pinch line, APPROACH_STEP) or "joint" (the swing).
    align (T011, ALIGN_CARRY): the hand turns so the fingers close along the radial line during the carry."""
    if align:
        return plan_route_aligned(planner, rack, slot, q_from, grip_closed_q, drop, flip)
    pos = planner._place(q_from).site_xpos[planner.site].copy()
    R = planner._place(q_from).site_xmat[planner.site].reshape(3, 3)
    yaw_now = math.atan2(R[1, 1], R[0, 1])
    cap, _ = slot_pose(rack, slot)
    z_dst = route_z(rack, drop)
    end = np.array([cap[0], cap[1], z_dst])
    if np.hypot(*(end[:2] - pos[:2])) < ROUTE_SAME_M:     # a re-seat: only turn the hand to the place yaw
        q_end, _ = planner.solve(end, down(grasp_yaw(rack)), q_from, grip_closed_q)
        path = planner.joint_path(q_from, q_end, grip_closed_q)
        return [("joint", path)], path[-1], grasp_yaw(rack)
    segs, q = [], q_from
    a_in = pos[:2] * (ROUTE_R / np.hypot(*pos[:2]))
    b_in = end[:2] * (ROUTE_R / np.hypot(*end[:2]))
    p1 = np.array([a_in[0], a_in[1], pos[2]])                    # out of the source rack, low
    path = planner.cartesian_path(pos, p1, down(yaw_now), q, APPROACH_STEP, grip_closed_q)
    segs.append(("cartesian", path))
    q = path[-1]
    if abs(z_dst - pos[2]) > 1e-4:                               # change height over free table
        p2 = np.array([a_in[0], a_in[1], z_dst])
        path = planner.cartesian_path(p1, p2, down(yaw_now), q, APPROACH_STEP, grip_closed_q)
        segs.append(("cartesian", path))
        q = path[-1]
    p3 = np.array([b_in[0], b_in[1], z_dst])                     # swing around the base on the inner circle
    q3, _ = planner.solve(p3, down(grasp_yaw(rack)), q, grip_closed_q)
    path = planner.joint_path(q, q3, grip_closed_q)
    segs.append(("joint", path))
    q = path[-1]
    path = planner.cartesian_path(p3, end, down(grasp_yaw(rack)), q, APPROACH_STEP, grip_closed_q)   # into the destination, low
    segs.append(("cartesian", path))
    return segs, path[-1], grasp_yaw(rack)


def plan_route_aligned(planner, rack, slot, q_from, grip_closed_q, drop=0.0, flip=False):
    """T011: the low route of plan_route with the hand turned so the fingers close along the radial line.
    flip (T022, ALIGN_FLIP): the other half turn of the hand on the radial line (more turning on the out leg)."""
    pos = planner._place(q_from).site_xpos[planner.site].copy()
    yaw_now = hand_yaw(planner, q_from)
    cap, _ = slot_pose(rack, slot)
    z_dst = route_z(rack, drop)
    end = np.array([cap[0], cap[1], z_dst])
    if np.hypot(*(end[:2] - pos[:2])) < ROUTE_SAME_M:     # a re-seat: turn to the nearest rack diagonal
        yaw_p = nearest_rep(grasp_yaw(rack), yaw_now)
        q_end, _ = planner.solve(end, down(yaw_p), q_from, grip_closed_q)
        path = planner.joint_path(q_from, q_end, grip_closed_q)
        return [("joint", path)], path[-1], yaw_p
    segs, q = [], q_from
    th_a, th_b = math.atan2(pos[1], pos[0]), math.atan2(end[1], end[0])
    a_in = pos[:2] * (ROUTE_R / np.hypot(*pos[:2]))
    b_in = end[:2] * (ROUTE_R / np.hypot(*end[:2]))
    yaw1 = nearest_rep(th_a, yaw_now) + (math.pi * (1 if nearest_rep(th_a, yaw_now) < yaw_now else -1) if flip else 0.0)
    p1 = np.array([a_in[0], a_in[1], pos[2]])                      # out of the source rack, low, turning
    path = turning_line(planner, pos, p1, yaw_now, yaw1, q, APPROACH_STEP, grip_closed_q)
    segs.append(("cartesian", path))
    q = path[-1]
    if abs(z_dst - pos[2]) > 1e-4:                                 # change height over free table
        p2 = np.array([a_in[0], a_in[1], z_dst])
        path = planner.cartesian_path(p1, p2, down(yaw1), q, APPROACH_STEP, grip_closed_q)
        segs.append(("cartesian", path))
        q = path[-1]
    yaw3 = yaw1 + wrap(th_b - th_a)                                # the hand turns with the base
    p3 = np.array([b_in[0], b_in[1], z_dst])
    q3, _ = planner.solve(p3, down(yaw3), q, grip_closed_q)
    path = planner.joint_path(q, q3, grip_closed_q)
    segs.append(("joint", path))
    q = path[-1]
    yaw_p = nearest_rep(grasp_yaw(rack), yaw3)                     # back to the rack diagonal, into the destination
    path = turning_line(planner, p3, end, yaw3, yaw_p, q, APPROACH_STEP, grip_closed_q)
    segs.append(("cartesian", path))
    return segs, path[-1], yaw_p


def slot_pose(rack, slot):
    """Pinch position at a seated tube's cap, and the tube's nominal seat position."""
    rt, centre, _ = cfg.RACKS[rack]
    if rack in RACK_POSE:            # T022: a re-localised rack
        cx, cy, yaw = RACK_POSE[rack]
        lx, ly = slot_xy(rt, (0.0, 0.0), *slot)
        x = cx + math.cos(yaw) * lx - math.sin(yaw) * ly
        y = cy + math.sin(yaw) * lx + math.cos(yaw) * ly
    else:
        x, y = slot_xy(rt, centre, *slot)
        ox, oy = RACK_OFFSET.get(rack, (0.0, 0.0))
        x, y = x + ox, y + oy
    seat_z = rt.base_t + 0.0005
    return np.array([x, y, seat_z + rt.tube.length - rt.tube.cap_h / 2]), np.array([x, y, seat_z])


def down(yaw=GRASP_YAW):
    return ArmIK.down_frame(yaw)


def plan_pick(planner, tube_body, rack, slot, q_from, grip_open_q, cap_offset=(0.0, 0.0), yaw=None):
    """Transit, approach and descent to grasp the tube in (rack, slot). The tube is not attached yet.
    cap_offset: a measured cap position relative to the slot (T007 regrasp), metres in x and y.
    yaw: GRASP_YAW, or the other rack diagonal (GRASP_YAW - pi/2) for a regrasp (T007)."""
    cap, _ = slot_pose(rack, slot)
    cap = cap + [cap_offset[0], cap_offset[1], 0.0]
    rot, ignore = down(grasp_yaw(rack) if yaw is None else yaw), {tube_body}
    above = np.array([cap[0], cap[1], TRANSIT_Z if EMPTY_Z is None else EMPTY_Z])
    pre = cap + [0, 0, cfg.PREGRASP_LIFT if PICK_PRE_LIFT is None else PICK_PRE_LIFT]
    try:
        q_above, _ = planner.solve(above, rot, q_from, grip_open_q, ignore)
        transit = planner.joint_path(q_from, q_above, grip_open_q, ignore)
    except PlanError:
        if EMPTY_Z is None:
            raise
        above = np.array([cap[0], cap[1], TRANSIT_Z])              # T011: the empty hand goes high after all
        q_above, _ = planner.solve(above, rot, q_from, grip_open_q, ignore)
        transit = planner.joint_path(q_from, q_above, grip_open_q, ignore)
    approach = planner.cartesian_path(above, pre, rot, q_above, APPROACH_STEP, grip_open_q, ignore)
    descend = planner.cartesian_path(pre, cap, rot, approach[-1], FINE_STEP, grip_open_q, ignore)
    return {"transit": transit, "approach": approach, "descend": descend}


def plan_lift(planner, rack, slot, q_grasp, grip_closed_q, cap_offset=(0.0, 0.0), yaw=None):
    """Straight lift from the grasp to TRANSIT_Z; the carried tube must already be attached."""
    cap, _ = slot_pose(rack, slot)
    cap = cap + [cap_offset[0], cap_offset[1], 0.0]
    top = route_z(rack) if LOW_ROUTE else TRANSIT_Z
    return planner.cartesian_path(cap, [cap[0], cap[1], top], down(grasp_yaw(rack) if yaw is None else yaw), q_grasp,
                                  FINE_STEP, grip_closed_q)


# T034: the object types whose PLACE_OFFSET_M is held in the hand's frame (the pinch frame's x and y), not the table's:
# an item's offset is where it sits in the fingers, so it turns with the hand (a moved holder can take the other half
# turn). Empty for the tubes: their offset stays in the table frame, as calibrated (T011).
PLACE_OFFSET_HAND = ()


def place_shift(rack, yaw=None):
    """T011: a placed tube's offset from the pinch's aim in the table plane (m), PLACE_OFFSET_M. T034: for a type in
    PLACE_OFFSET_HAND, the offset is in the hand's frame and is turned into the table plane with the place's hand
    angle `yaw`."""
    if not PLACE_OFFSET_M:
        return np.zeros(2)
    name = cfg.RACKS[rack][0].tube.name
    off = np.array(PLACE_OFFSET_M[name], float)
    if name in PLACE_OFFSET_HAND and yaw is not None:
        return down(yaw)[:2, :2] @ off
    return off


def plan_place(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False):
    """T034: for an object type in PLACE_OFFSET_HAND, the planner holds the carried object where the place offset
    says it sits in the fingers while the place is planned: across the table plane at the offset from the pinch (pinch
    frame), at its believed height. So the aim that centres the object in its hole is also centred in the planner's
    world. (At the grasp, the belief keeps the object inside its source hole's play while the pinch aims at the
    measured cap, which can leave the believed object up to about 1 mm off the pinch; the fingers centre it.) The tubes
    plan unchanged (_plan_place)."""
    name = cfg.RACKS[rack][0].tube.name
    held = planner.attached
    if not (PLACE_OFFSET_M and name in PLACE_OFFSET_HAND and held is not None):
        return _plan_place(planner, rack, slot, q_from, grip_closed_q, drop, align)
    off = PLACE_OFFSET_M[name]
    planner.attached = (held[0], np.array([off[0], off[1], held[1][2]]), held[2])
    try:
        return _plan_place(planner, rack, slot, q_from, grip_closed_q, drop, align)
    finally:
        planner.attached = held


def _plan_place(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False):
    """Transit to above (rack, slot), approach, and lower the carried tube to RELEASE_GAP above its seat.
    drop: how much higher the tube hangs in the hand than in a normal grasp (T013): the pinch goes that much lower.
    align (T011): the aligned low route (ALIGN_CARRY), or the plain one if it cannot be planned; "aligned" and
    "yaw" (the hand angle in the slot) are returned, and the pinch aims off the slot by -place_shift ("aim_shift")."""
    cap, _ = slot_pose(rack, slot)
    cap = cap - [0, 0, drop]
    rot, yaw, aligned = down(grasp_yaw(rack)), grasp_yaw(rack), False
    above = np.array([cap[0], cap[1], TRANSIT_Z])
    pre = cap + [0, 0, cfg.PREGRASP_LIFT]
    release = cap + [0, 0, RELEASE_GAP]
    if LOW_ROUTE:
        route = None
        if align:
            for flip in ((False, True) if ALIGN_FLIP else (False,)):
                try:
                    route, q_above, yaw = plan_route(planner, rack, slot, q_from, grip_closed_q, drop, align=True,
                                                     flip=flip)
                    rot, aligned = down(yaw), True
                    sh = np.append(place_shift(rack, yaw), 0.0)
                    approach = planner.cartesian_path(np.array([cap[0], cap[1], route_z(rack, drop)]), pre - sh, rot,
                                                      q_above, APPROACH_STEP, grip_closed_q)
                    lower = planner.cartesian_path(pre - sh, release - sh, rot, approach[-1], FINE_STEP, grip_closed_q)
                    return {"transit": [q for _, path in route for q in path], "route": route, "approach": approach,
                            "lower": lower, "yaw": yaw, "aligned": True, "aim_shift": [float(x) for x in sh[:2]],
                            **({"flipped": True} if flip else {})}
                except PlanError:
                    route, rot, yaw = None, down(grasp_yaw(rack)), grasp_yaw(rack)
        route, q_above, _ = plan_route(planner, rack, slot, q_from, grip_closed_q, drop)
        above = np.array([cap[0], cap[1], route_z(rack, drop)])
        transit = [q for _, path in route for q in path]
    else:
        route = None
        q_above, _ = planner.solve(above, rot, q_from, grip_closed_q)
        transit = planner.joint_path(q_from, q_above, grip_closed_q)
    sh = np.append(place_shift(rack, yaw), 0.0) if align else np.zeros(3)
    approach = planner.cartesian_path(above, pre - sh, rot, q_above, APPROACH_STEP, grip_closed_q)
    lower = planner.cartesian_path(pre - sh, release - sh, rot, approach[-1], FINE_STEP, grip_closed_q)
    out = {"transit": transit, "route": route, "approach": approach, "lower": lower}
    if align:
        out.update(yaw=yaw, aligned=aligned, aim_shift=[float(x) for x in sh[:2]])
    return out


def plan_retract(planner, tube_body, rack, slot, q_release, grip_open_q, yaw=None, aim_shift=None):
    """Straight retract from the released tube to TRANSIT_Z (the tube is detached and ignored).
    T011: yaw, the hand angle in the slot (default GRASP_YAW); the top is EMPTY_Z when set; aim_shift: the place's
    pinch offset from the slot (plan_place)."""
    cap, _ = slot_pose(rack, slot)
    if aim_shift is not None:
        cap = cap - [aim_shift[0], aim_shift[1], 0.0]
    start = cap + [0, 0, RELEASE_GAP]
    top = TRANSIT_Z if EMPTY_Z is None else EMPTY_Z
    return planner.cartesian_path(start, [cap[0], cap[1], top], down(grasp_yaw(rack) if yaw is None else yaw), q_release,
                                  FINE_STEP, grip_open_q, {tube_body})


# --- T022 (V2): straighten a tube that tilted in the fingers. Off unless a V2 study sets the switches in
# tools/t007_recovery_check.py; nothing below is used by the earlier studies.
# Pinch over free table on the -y side of the park area, 0.60 m from the arm base at -120 degrees: the level tube
# (to 0.71 m) is in the overhead camera's view with no arm link above it, and at least 0.25 m from every rack, so a
# tube dropped there hits nothing. Closer in, the turned hand leaves the planner's posture family (T022 development).
SHOW_PINCH = (-0.30, -0.5196, 0.38)
SHOW_TURN_STEP = 0.03               # rad of hand turn between waypoints of the show turn
TILT_TRANSIT_Z = 0.32               # pinch height for the corrected tube's transit (its base clears the caps by ~8 cm)


def axis_angle(axis, angle):
    """Rotation matrix about a unit axis (world or frame coordinates, as the caller applies it)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def rot_between(Ra, Rb):
    """f -> rotation from Ra (f = 0) to Rb (f = 1) about one fixed axis; and the total angle."""
    Rr = Ra.T @ Rb
    angle = math.acos(max(-1.0, min(1.0, (np.trace(Rr) - 1) / 2)))
    if angle < 1e-9:
        return (lambda f: Ra), 0.0
    w = np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]]) / (2 * math.sin(angle))
    return (lambda f: Ra @ axis_angle(w, f * angle)), angle


def tilted_down(yaw, theta):
    """Hand orientation that holds a tube tilted by theta about the closing axis (hand y) vertical: the pinch frame
    turned by -theta about its own y axis from down(yaw). The closing axis stays level, along yaw."""
    return down(yaw) @ axis_angle([0.0, 1.0, 0.0], -theta)


def show_frames(yaw_ref, show_pinch=SHOW_PINCH):
    """Hand frames for the show pose: R0 tool down with the fingers closing along the radial line (the half turn
    nearest yaw_ref), and R_show turned 90 degrees about the tangent so the tool points level away from the arm base
    and the closing axis is vertical."""
    r = np.array([show_pinch[0], show_pinch[1], 0.0])
    r /= np.linalg.norm(r)
    t = np.cross([0.0, 0.0, 1.0], r)
    R0 = down(nearest_rep(math.atan2(r[1], r[0]), yaw_ref))
    return R0, axis_angle(-t, math.pi / 2) @ R0


def turn_path(planner, pos, Ra, Rb, q, grip_q, ignore=()):
    """The hand turns from Ra to Rb about a fixed axis with the pinch held at pos."""
    f, angle = rot_between(Ra, Rb)
    n = max(1, int(math.ceil(angle / SHOW_TURN_STEP)))
    return planner.cartesian_path(pos, pos, None, q, 0.005, grip_q, ignore, rot_at=f, min_steps=n)


def turn_back(planner, pos, R_show, R_end, q, grip_q):
    """From the show pose back to R_end (tool down, maybe turned about the closing axis): a turn about one axis
    with the pinch held, or, where that leaves the posture family, a joint move to the same pose."""
    try:
        return turn_path(planner, pos, R_show, R_end, q, grip_q)
    except PlanError:
        q_end, _ = planner.solve(pos, R_end, q, grip_q)
        return planner.joint_path(q, q_end, grip_q)


def plan_place_tilted(planner, rack, slot, q_from, grip_closed_q, theta, offset_h, base_m, yaw_from):
    """Place a tube that hangs tilted by theta about the closing axis, with the hand turned so the tube is vertical.
    offset_h: where the tube's axis crosses the hand's z = 0 plane (hand x, y; m); base_m: pinch to the tube's base
    along its axis. The pinch aims so the tube's base ends RELEASE_GAP above the seat, on the slot centre.
    The fingers close along a rack diagonal (GRASP_YAW modulo pi/2), the one needing the least turning that plans."""
    _, seat = slot_pose(rack, slot)
    errors = []
    g = grasp_yaw(rack)
    for k in sorted(range(4), key=lambda k: abs(wrap(g + k * math.pi / 2 - yaw_from))):
        yaw = yaw_from + wrap(g + k * math.pi / 2 - yaw_from)
        R = tilted_down(yaw, theta)
        o = R @ np.array([offset_h[0], offset_h[1], 0.0])
        release = seat + [0.0, 0.0, RELEASE_GAP + base_m] - o
        pre = release + [0.0, 0.0, cfg.PREGRASP_LIFT]
        above = np.array([pre[0], pre[1], max(TILT_TRANSIT_Z, pre[2])])
        try:
            q_above, _ = planner.solve(above, R, q_from, grip_closed_q)
            transit = planner.joint_path(q_from, q_above, grip_closed_q)
            approach = planner.cartesian_path(above, pre, R, q_above, APPROACH_STEP, grip_closed_q)
            lower = planner.cartesian_path(pre, release, R, approach[-1], FINE_STEP, grip_closed_q)
        except PlanError as exc:
            errors.append(f"yaw {round(yaw, 3)}: {str(exc)[:120]}")
            continue
        return {"transit": transit, "approach": approach, "lower": lower, "yaw": yaw, "rot": R,
                "aim_shift": [float(-o[0]), float(-o[1])], "release_pinch": release.tolist()}
    raise PlanError("no tilted place plan: " + "; ".join(errors))
