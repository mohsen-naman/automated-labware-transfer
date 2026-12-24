"""T034 (D64): the robot moves cryovials and media bottles, rack to rack, with the tubes' safety checks.

Design: docs/T034-items-design.md. Every object is grasped by its cap, as the tubes are. The transfer, planning, gate
and camera code reads an item through labware.HandledItem, which carries the tube's field names; the items' carry
tiers are keys of arm_control.FAST_CARRY_* and FAST_LIFT_FREE_V, and their low-route clearance a key of
transfer.ROUTE_CLEAR. Nothing here is imported by the tube cell, and nothing changes until enable() is called.

The controller side sees no simulator truth: the payload term below uses only the item type's configured mass and
geometry and the arm's own joint readings (the forward kinematics in data, as gravity_compensate's qfrc_bias does).
"""
import heapq
import math

import mujoco
import numpy as np

import cell_config as cfg
import labware
import transfer as tr
from cell import slot_xy
from planner import PlanError

# Item cell settings (design note, section 7).
ITEM_PARK_PINCH = (-0.30, -0.20, 0.45)  # the D15 look from over free table: every slot of the layout is seen (step 10:
                                        # the default layout, D89; tools/t034_layout sets it per drawn layout)
ITEM_EMPTY_Z = 0.22                     # empty hand between racks: the 250 mL bottle's cap top is at 159.5 mm
# The lift's acceleration cap per item (design note, section 4), for every piece of the lift (in the hole and in free
# air). The 250 mL bottle's weight on its cap halves the tubes' arm_control.FAST_LIFT_A (1.0 m/s^2); the other items
# lift as the tubes do (FAST_LIFT_A in the hole, then their FAST_CARRY_A).
ITEM_LIFT_A = {"bottle250": 0.5}
# The place aim's offset per item (T011 phase 3 method, docs/calibration/T011-place-offset.md): the mean of the overhead
# camera's measured cap offset from the planned aim over 20 uncompensated development placements per item
# (tools/t034_check.py --no-place-offset, seed base 70340000; standard error 0.03 to 0.05 mm). Step 2 development.
# The bottles' offsets are in the table frame, as the tubes'. Step 3: the cryovial's is in the hand's frame (pinch x,
# across the fingers, and y, the closing axis; ITEM_OFFSET_HAND, transfer.PLACE_OFFSET_HAND), turned from the step 2
# table-frame value with the hand angle of all 20 calibration placements (90 degrees). The vial sits about 0.4 to 0.7 mm
# across the fingers from the pinch at the release (simulator truth, development), whichever way the hand faces; a
# holder moved during a job can take the other half turn, and with the table-frame offset the correction then doubled
# the vial's offset instead of cancelling it (1.3 to 1.8 mm placements). The 100 mL bottle's offset does not turn with
# the hand (a regrasp at the other diagonal then placed it 2.2 mm off), so the bottles keep the table frame.
# Step 4: the bottles calibrated again on the drop-safe carry (the same method, 20 uncompensated placements each,
# seed base 70340000; standard error 0.03 to 0.05 mm): the hand no longer turns on the way, and the 100 mL bottle's
# step 2 offset (0.62, -0.77 mm) then placed it 0.9 to 1.4 mm off (10 development transfers).
# Step 10: the 250 mL bottle calibrated again on drawn layouts (the same method: 19 uncompensated placements, seed base
# 70341200, standard error 0.07 mm; the long carry at 0.3 m/s^2); step 4's value (0.13, -0.46) mm left a steady bias of
# about (-0.5, +0.85) mm there. The hand frame fitted worse for both bottles (residual 0.43 against 0.40 mm).
# Step 11: the cryovial's offset is zero. Its step 3 value (0.35, 0.22) mm was measured with the pinch at 44.7 mm; since
# step 8 (pinch 47.0 mm) the vial sits on the pinch at the release, (0.01, -0.05) mm in the hand's frame, sd 0.14 and
# 0.07 mm (200 placements, simulator truth, development), so the old offset put every vial 0.41 mm off its hole's centre,
# most of the hole's 0.65 mm play a side. Calibrated again (T011 method, 27 camera-measured uncompensated placements,
# seed bases 70341100 and 70341110, default layout): (0.21, 0.14) mm in the table frame, of which the camera's own
# bias in the same placements is (0.17, 0.16) mm; the true mean is within 0.05 mm of the aim. Design note section 22.
ITEM_PLACE_OFFSET_M = {"cryo2": (0.0, 0.0), "bottle100": (-0.00006, -0.00007), "bottle250": (-0.00015, 0.00006)}
ITEM_OFFSET_HAND = ("cryo2",)
# Payload compensation (design note, section 4): the item type's mass at half fill, as a UR program sets it with
# set_target_payload for a known labware type. The fill is unknown to the controller. The cryovial (6 g) gets none.
PAYLOAD_FILL = 0.5
PAYLOAD_ITEMS = ("bottle100", "bottle250")
# Step 3 (coordinator decision 2): the camera's seated check per item, the largest centre offset of a seated item
# (fusion.fuse_seated offset_mm). The cryovial's hole leaves 0.65 mm per side; the others keep fusion.SEATED_OFFSET_MM.
# Step 4: the bottles 1.5 mm, their 2.0 mm scoring limit less the camera's worst cap-centre error in the clean
# placements (0.52 mm): a bottle placed 2.05 mm off after a moved holder was seen at under 2.0 mm and reported seated
# (a silent failure, development); clean placements are measured at most about 1.2 mm off, so none is flagged.
# Step 8 (T039-F, 3 silent placements): the limits are on the item's base as the after-place look estimates it (cap
# top centre and tilt, t034_recover.cap_pose), each its scoring limit less the look's worst full error against the true
# seat (the look's own error and the slot's believed centre together) over the development placements, with room
# left (section 20.4): cryovial 1.5 - 0.70 measured = 0.80, set 0.65; 100 mL 2.0 - 0.66 = 1.34, set 1.20; 250 mL
# 2.0 - 0.83 = 1.17, set 1.05 (the plate's job-start offset with a 250 mL bottle standing in it is up to 0.79 mm off,
# section 20.2). The clean development placements are measured at most 0.53, 0.66 and 0.86 mm off.
# The cryovial's after-place look uses its hole instead (t034_recover.HOLE_UPRIGHT_DEG: upright and down in a
# 14.0 mm hole is within 1.30 mm of the hole's centre); its 0.65 mm applies where the cap top is not fitted.
SEATED_LIMIT_MM = {"cryo2": 0.65, "bottle100": 1.20, "bottle250": 1.05}
# Step 3: the transit height with an item in the hand (the plain retreat, straight up, before the operator takes
# over): the held item's base this far above the tallest seated item in the cell, and never below the tubes'
# transfer.TRANSIT_Z. The 250 mL bottle (pinch 145 mm above its base) goes to 0.346 m over the 250 mL caps' 160.5 mm;
# the others stay at 0.30 m. With an empty hand the tubes' heights hold.
ITEM_HELD_CLEAR = 0.040
# Step 3: after placing an item of these types, the empty hand moves this far on from the retract's top, straight away
# from the source holder, so the arm does not hide the source's near row from the overhead camera at the next look (the
# 250 mL bottle: the arm over b250_dst row 0 hid b250_src row 2, 7 re-looks in 100 transfers in step 2; 0.08 m clears
# every slot in a static check of the poses).
LOOK_MOVE_M = {"cryo2": 0.08, "bottle100": 0.08, "bottle250": 0.08}
# Step 5 (D74 point 4): the look move also makes the placed slot visible for the after-place look. From the retract's
# top, the hand moves radially away from the arm's base by the first value and turns about it (clockwise seen from
# above) by the second, so the forearm no longer lies over the slot (a static check of every destination slot from the
# retract height: straight on 8 cm left 18 of 24 bottle slots hidden; this offset left none hidden).
# Step 6 (a): the next pick's source slots must stay in view as well. With every source slot full and each destination
# slot filled in turn, a grid of offsets (radial 0.06 to 0.18 m, round -0.16 to +0.16 m) was checked from the retract
# height: for the cryovial and the 100 mL bottle (0.12, -0.08) leaves nothing hidden; for the 250 mL bottle it hid
# source slots (0, 2) and (1, 2) from two destination slots (12 park-and-look moves in 100 clean transfers, step 5),
# and only (0.18, -0.03) left all six destination slots and every source slot in view.
LOOK_MOVE_RT = {"cryo2": (0.12, -0.08), "bottle100": (0.12, -0.08), "bottle250": (0.18, -0.03)}
TUBE_TRANSIT_Z = tr.TRANSIT_Z
# Step 3: the tilt check's fewest camera points on the held item's body (recovery.TILT_MIN_POINTS, 200, set for the
# tubes' long bodies). The cryovial shows only about 17 mm of body beyond the pads (pinch 44.7 mm above its base, fit
# from 28 mm): 72 to 95 points in development, with the tilt measured within 0.25 degrees of the truth and a fit rms of
# 0.08 to 0.09 mm (10 weak-grip carries). ASSUMED: 50, about the tubes' 200 scaled by the visible length.
TILT_MIN_POINTS = {"cryo2": 50}
# Step 3: items the tilt check never sets down (recovery.tilt_action's "set_down": put the tilted object down in its own
# source slot, correcting the tilt there, and grasp it again). The 250 mL bottle (up to 0.54 kg, 70 mm across, in a
# 10 mm pocket) set down tilted stood leaning in its pocket once and fell off the table once, knocking a neighbour 61 mm
# (2 of 2 set-downs, development, weak grip scaled by weight); it stays held and the operator is called instead.
NO_SET_DOWN = ("bottle250",)


def enable():
    """Switch to the item cell. Call after t008_study.apply_study (which sets the version 2 switches) and before the
    cell is built. Returns the settings it applied, for the run record."""
    cfg.ITEM_CELL = True
    cfg.D455_CORNER_ENABLED = True       # step 6 (c): the AI agent v5 finds a moved holder from both cameras (a camera
                                         # has no dynamics: nothing else in the cell changes)
    cfg.RACKS = labware.item_racks()
    tr.PARK_PINCH = ITEM_PARK_PINCH
    tr.ITEM_GRASP_YAW = {k: rt.grasp_yaw for k, (rt, _, _) in cfg.RACKS.items()
                         if getattr(rt, "grasp_yaw", None) is not None}
    if tr.EMPTY_Z is not None:
        tr.EMPTY_Z = ITEM_EMPTY_Z
    if tr.PLACE_OFFSET_M:
        tr.PLACE_OFFSET_M = dict(ITEM_PLACE_OFFSET_M)
        tr.PLACE_OFFSET_HAND = ITEM_OFFSET_HAND
    return {"item_cell": True, "racks": {k: [rt.name, list(c), f] for k, (rt, c, f) in cfg.RACKS.items()},
            "park_pinch": list(tr.PARK_PINCH), "grasp_yaw": tr.ITEM_GRASP_YAW, "empty_z": tr.EMPTY_Z, "place_offset_m": tr.PLACE_OFFSET_M,
            "place_offset_hand": list(tr.PLACE_OFFSET_HAND),
            "lift_a": ITEM_LIFT_A, "d455_corner": True, "payload": {n: round(payload_mass(n), 4) for n in PAYLOAD_ITEMS}}


def item_of(rack):
    """The HandledItem a rack holds (configuration)."""
    return cfg.RACKS[rack][0].tube


def payload_mass(name):
    return labware.HANDLED[name].mass(PAYLOAD_FILL)


class Payload:
    """Jᵀ m g at the held item's centre of mass, added to the arm's gravity feed-forward while the controller holds
    an item (from the confirmed grasp until the gripper opens: the planner's attachment)."""

    def __init__(self, model, site, dofs):
        self.m, self.site, self.dofs = model, site, np.asarray(dofs)
        self.body = model.site_bodyid[site]
        self.jacp = np.zeros((3, model.nv))
        self.g = -float(model.opt.gravity[2])

    def apply(self, data, name):
        """Add the term for item type `name` (a HandledItem name) to data.qfrc_applied; nothing for an item not in
        PAYLOAD_ITEMS. The item hangs along the hand's axis: its centre of mass is (pinch height - com height) below
        the pinch, opposite the hand's approach axis (the pinch frame's z points down)."""
        if name not in PAYLOAD_ITEMS:
            return
        h = labware.HANDLED[name]
        R = data.site_xmat[self.site].reshape(3, 3)
        point = data.site_xpos[self.site] + R[:, 2] * (h.pinch_z - h.com_z(PAYLOAD_FILL))
        mujoco.mj_jac(self.m, data, self.jacp, None, point, self.body)
        data.qfrc_applied[self.dofs] += self.jacp[2, self.dofs] * (payload_mass(name) * self.g)


def tallest_top():
    """The highest seated item top in the cell (configuration: the holders' floor and the items' heights)."""
    return max(rt.base_t + 0.0005 + rt.tube.length for rt, _, _ in cfg.RACKS.values())


def held_transit_z(name):
    """Pinch height for the straight retreat with item type `name` in the hand (ITEM_HELD_CLEAR)."""
    return max(TUBE_TRANSIT_Z, tallest_top() + ITEM_HELD_CLEAR + labware.HANDLED[name].pinch_z)


def regrasp_yaws(rack):
    """The regrasp's hand angles in the rack's frame (recovery.REGRASP_YAWS for the tube racks: the two diagonals). A
    holder with its own closing angle (the SBS rack: across the rows, into the empty rows) has only that angle and its
    half turn, the fits measured for the alternate rows; None: the tubes' diagonals."""
    gy = getattr(cfg.RACKS[rack][0], "grasp_yaw", None)
    return None if gy is None else (gy, gy - np.pi)


# --- Step 4 (D73): the drop-safe carry for the bottles ------------------------------------------------------------------
# A bottle that the grip loses outright falls where it is. The carry therefore never takes a bottle over another holder
# or item: the bottle is lifted only clear of its pocket (base DROP_SAFE_CLEAR above the holder's top), leaves its
# holder straight out through the nearest free side of its own position (a side with no other position of the holder
# between it and the edge: a 2 x 3 plate has one for every position), crosses free table on the shortest path that
# keeps DROP_SAFE_MARGIN_M from every holder's footprint (as the controller believes it, camera re-localisation
# included) and the arm base, and enters the destination position straight through its own free side, low. A drop then
# lands on free table, or in its own source or destination position, from about 2 to 3 cm. The tubes and the cryovial
# keep the low route.
DROP_SAFE = ("bottle100", "bottle250")
DROP_SAFE_CLEAR = 0.015          # m, the carried bottle's base above its holder's top (the pockets' rim)
DROP_SAFE_MARGIN_M = {"bottle100": 0.06, "bottle250": 0.06}   # m, the path from every holder's footprint
DROP_SAFE_R = (0.25, 0.85)       # m, the path's pinch radius from the arm base axis: clear of the base (the planner
                                 # decides the reach)
DROP_SAFE_TURN = 0.08            # m, the bottle's own exit or entry leg at least this long beyond its holder's edge
STEP_CHECK_M = 0.005
# A drop-safe path the planner cannot follow at the low height (far holders, a moved holder turned) is tried again
# with its legs over free table this much higher: the path still keeps DROP_SAFE_MARGIN_M from every holder.
DROP_SAFE_RAISE_M = (0.05, 0.10)
DROP_SAFE_THROUGH = True         # step 6: with no plan through the free sides, the legs may also cross the holder's other
                                 # positions (empty ones only: the planner's collision check); tried only after that
DROP_SAFE_R_NEAR = 0.20          # step 7, ASSUMED: with no plan on the free sides nor through the other positions, the path
                                 # may pass this close to the arm base axis (a plate moved next to the base, its position's
                                 # only free side towards it); the planner still checks the arm and the bottle against the
                                 # base. Tried last, so clean transfers are unchanged. 0.20 m: the carried 250 mL bottle's
                                 # side then stays about 0.09 m from the base's housing (development, seed base 70340760)
MOVED_LEG_TURNS = True           # step 5: plan_place_low may turn the hand on the exit leg and take the other half turn
# Step 10 (D89, carries across the table): the cap creeps along the pads' width (the direction friction alone holds)
# under the carry's sideways accelerations, up to 1.1 mm (250 mL) and 1.9 mm (100 mL) on the default layout's
# crossings (development, design note section 21; 0.4 to 0.9 mm on step 8's short carries). Measured per item, one job
# of 6 each: the 100 mL bottle creeps least with the hand keeping its angle on the table over free table (0.48 mm,
# cycle 7.4 s; turning with the base: 1.94 mm), the 250 mL bottle with the hand turning with the base, as before, and a
# gentler acceleration on a long carry (0.83 mm at 0.3 m/s^2, cycle 11.8 s; 1.10 mm at 0.8; its hand kept: 1.14 mm).
# Carrying each leg with the closing axis along the travel was worse for both (2.1 and 2.5 mm).
# Step 10 (T039b-F, cryo2 moved case 8): the cryovial's release height. With transfer.RELEASE_GAP (3 mm) a vial that
# reaches its hole off centre by more than the hole's play (0.25 mm a side: 14.0 mm hole, 13.5 mm vial; it was 0.63 mm,
# 1.1 mm of it the vial's shift in the hand on a long carry) is held against a bar 2.9 mm above the floor; as the pads
# open, one pad can drag it, its base swings out under the bar into the next position and it falls against its
# neighbour (43 degrees, the neighbour pushed 5.6 mm). Released 1.5 mm above the floor it has half the room to swing:
# the case's release then stands (1 and 2 mm tried: both stand; 0.5 mm: a base touches the floor before the release).
# Step 12: with the cryovial's pinch at 47.8 mm (sim/labware.ITEM_PINCH_Z), the vial rises 0.78 mm (0.71 to 0.84) into the
# hand during every carry, back to where it sat with the pinch at 47.0 mm; the base then hangs 1.0 + 0.8 = 1.8 mm over
# the floor at the release, inside the range that stood (1 to 2 mm), and 1.0 mm if it did not rise (design note 23).
ITEM_RELEASE_GAP = {"cryo2": 0.0010}   # m; ASSUMED (step 10: 1.5 mm with the pinch at 47.0 mm; section 21)


def release_gap(rack):
    """The release height for the item a holder takes (ITEM_RELEASE_GAP), or None: transfer.RELEASE_GAP."""
    it = item_of(rack) if rack in cfg.RACKS else None
    return ITEM_RELEASE_GAP.get(it.name) if it is not None else None


# On drawn layouts the 100 mL bottle's kept hand angle then placed it 1.2 to 2.5 mm off after crossings with a base
# turn near 180 degrees (front to back; 14 re-seats in 62 transfers, development, section 21.5), so no item keeps it:
# the 100 mL bottle is carried as the 250 mL one, with a gentle long carry (1.14 mm, cycle 10.4 s on the default layout).
HAND_FIXED = ()                  # items whose hand keeps its angle on the table over free table (plus the share of the
                                 # turn to the destination's closing angle, at most a quarter turn); none (step 10)
# Step 12 (drawn layouts, T039c review item 5): the gentle carry on every drop-safe carry. Carries shorter than the
# step 10 threshold (0.8 m) crept up to 1.14 mm along the pads on drawn layouts (100 mL, a 45 degree crossing of 0.72 m)
# against 0.57 mm with the gentle legs, on the same layouts and seeds; mean robot cycle +0.5 s (100 mL) and +0.14 s
# (250 mL) over 50 to 55 transfers (design note, section 23). The default layout's carries are all longer than 0.8 m,
# so it is unchanged.
LONG_CARRY_M = 0.0               # a drop-safe carry at least this long takes LONG_CARRY_A (step 10: 0.8 m)
LONG_CARRY_A = {"bottle250": 0.3, "bottle100": 0.3}   # m/s^2, its legs' acceleration (FAST_CARRY_A: 0.8 and 1.5)


def _holder(rack):
    """The holder's footprint as the controller believes it: centre, yaw, half sizes."""
    rt = cfg.RACKS[rack][0]
    w, h = rt.size_xy
    return tr.rack_centre(rack), tr.rack_yaw(rack), w / 2, h / 2


def _local(rack, xy):
    c, yaw, _, _ = _holder(rack)
    d = np.asarray(xy, float) - c
    return np.array([math.cos(yaw) * d[0] + math.sin(yaw) * d[1], -math.sin(yaw) * d[0] + math.cos(yaw) * d[1]])


def _world(rack, lxy):
    c, yaw, _, _ = _holder(rack)
    return c + np.array([math.cos(yaw) * lxy[0] - math.sin(yaw) * lxy[1], math.sin(yaw) * lxy[0] + math.cos(yaw) * lxy[1]])


def _inside(rack, xy, grow):
    _, _, hw, hh = _holder(rack)
    lx, ly = _local(rack, xy)
    return abs(lx) < hw + grow - 1e-6 and abs(ly) < hh + grow - 1e-6


def _free(xy, margin):
    r = math.hypot(*xy)
    return (DROP_SAFE_R[0] <= r <= DROP_SAFE_R[1] and abs(xy[0]) < cfg.TABLE_HALF[0] - 0.05
            and abs(xy[1]) < cfg.TABLE_HALF[1] - 0.05 and not any(_inside(r_, xy, margin) for r_ in cfg.RACKS))


def _segment_free(a, b, margin):
    n = max(1, int(math.ceil(np.linalg.norm(b - a) / STEP_CHECK_M)))
    return all(_free(a + (b - a) * k / n, margin) for k in range(n + 1))


def side_legs(rack, slot, margin, through=False):
    """The free sides of (rack, slot): for each, the point over free table straight out from the position, beyond the
    holder's edge by `margin` (or DROP_SAFE_TURN). Returns [(point xy, position xy)].
    through (step 6, DROP_SAFE_THROUGH): instead, the sides that are not free: the leg crosses the holder's other
    positions in that row or column (the planner's collision check refuses it if one holds an item it knows of; a
    drop over an empty one lands in its pocket)."""
    rt = cfg.RACKS[rack][0]
    _, _, hw, hh = _holder(rack)
    lx, ly = slot_xy(rt, (0.0, 0.0), *slot)
    i, j = slot
    out = []
    for ok, d in ((i == 0, (-1, 0)), (i == rt.nx - 1, (1, 0)), (j == 0, (0, -1)), (j == rt.ny - 1, (0, 1))):
        if ok == through:
            continue
        reach = max(margin, DROP_SAFE_TURN) + 0.002
        lp = np.array([-hw - reach if d[0] < 0 else hw + reach if d[0] > 0 else lx,
                       -hh - reach if d[1] < 0 else hh + reach if d[1] > 0 else ly])
        out.append((_world(rack, lp), _world(rack, (lx, ly))))
    return out


def free_path(starts, goals, margin, start_margin=None):
    """Shortest path over free table (visibility graph on the corners of every holder's footprint grown by margin)
    from any of `starts` to any of `goals` (xy points). Returns (start index, goal index, [xy points]) or None.
    start_margin (step 5): the starts, and the legs from them, need only this margin (a bottle picked up from the
    table where it stands)."""
    nodes = [np.asarray(x, float) for x in starts] + [np.asarray(x, float) for x in goals]
    ns, ng = len(starts), len(goals)
    for r in cfg.RACKS:
        _, _, hw, hh = _holder(r)
        g = margin + 0.003
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            pt = _world(r, (sx * (hw + g), sy * (hh + g)))
            if _free(pt, margin):
                nodes.append(pt)
    n = len(nodes)
    sm = margin if start_margin is None else start_margin
    ok = [_free(x, sm if k < ns else margin) for k, x in enumerate(nodes)]
    dist = [math.inf] * n
    prev = [None] * n
    heap = []
    for k in range(ns):
        if ok[k]:
            dist[k] = 0.0
            heapq.heappush(heap, (0.0, k))
    done = set()
    while heap:
        dk, k = heapq.heappop(heap)
        if k in done:
            continue
        done.add(k)
        if ns <= k < ns + ng:
            path, x = [], k
            while x is not None:
                path.append(nodes[x])
                x = prev[x]
            path.reverse()
            src = next(i for i in range(ns) if np.allclose(nodes[i], path[0]))
            return src, k - ns, path
        for m in range(n):
            if m in done or not ok[m] or m < ns:
                continue
            dm = dk + float(np.linalg.norm(nodes[m] - nodes[k]))
            if dm < dist[m] and _segment_free(nodes[k], nodes[m], sm if k < ns else margin):
                dist[m], prev[m] = dm, k
                heapq.heappush(heap, (dm, m))
    return None


def source_of(xy):
    """The holder and position the pinch stands over (the controller's beliefs), or (None, None)."""
    best = (None, None, math.inf)
    for r in cfg.RACKS:
        if not _inside(r, xy, 0.0):
            continue
        rt = cfg.RACKS[r][0]
        lxy = _local(r, xy)
        for i in range(rt.nx):
            for j in range(rt.ny):
                d = float(np.linalg.norm(lxy - np.array(slot_xy(rt, (0.0, 0.0), i, j))))
                if d < best[2]:
                    best = (r, (i, j), d)
    return best[0], best[1]


def low_z(rack, drop=0.0):
    """Pinch height for the drop-safe carry: the bottle's base DROP_SAFE_CLEAR above the holder's top."""
    rt = cfg.RACKS[rack][0]
    return rt.grid_z + DROP_SAFE_CLEAR + rt.tube.length - rt.tube.cap_h / 2 - drop


def _legs(planner, p_now, pts, aim, z, yaw_now, yaw_p, q, grip_closed_q, up=0.0, exit_yaw=None, flip=0.0,
          high=(0.0, 0.0)):
    """The carry's straight legs at height z: out of the source with the hand's angle kept; over free table with the
    hand turning with the arm's base (its angle to the radial line kept, as the low route's swing does, so the wrist
    does not wind up), plus an even share of the turn left to reach the destination's closing angle (modulo a half
    turn); into the destination at that angle. up: the legs over free table this much higher (straight up at the exit
    point, straight down at the entry point). Returns (points, segments, the hand's angle at the destination).
    Step 5 (moved holder): exit_yaw, the hand turns to this angle on the exit leg (the source holder's closing angle,
    or the other half turn); flip, the hand's other half turn (+-pi) at the destination.
    Step 13: high, the exit and entry legs this much higher than z (the high route, DROP_SAFE_HIGH): the lift goes on
    straight up to the exit leg's height; the legs over free table stay at z + up."""
    yaw_start = yaw_now
    if exit_yaw is not None:
        yaw_now = exit_yaw
    xy = [np.asarray(p_now[:2], float)] + [np.asarray(x, float) for x in pts] + [np.asarray(aim[:2], float)]
    n = len(xy) - 1
    lens = [float(np.linalg.norm(xy[k + 1] - xy[k])) for k in range(n)]
    total = sum(lens[1:n - 1])                     # the legs over free table
    turn = 0.0
    for k in range(1, n - 1):                      # the base's turn over the free legs, summed in small steps
        m = max(1, int(math.ceil(lens[k] / 0.01)))
        for j in range(m):
            a, b = xy[k] + (xy[k + 1] - xy[k]) * j / m, xy[k] + (xy[k + 1] - xy[k]) * (j + 1) / m
            turn += tr.wrap(math.atan2(b[1], b[0]) - math.atan2(a[1], a[0]))
    follow = 0.0 if _HELD[0] in HAND_FIXED and not _TURN_WITH_BASE[0] else 1.0
    turn *= follow
    yaw_end = tr.nearest_rep(yaw_p, yaw_now + turn) + flip
    extra = yaw_end - (yaw_now + turn)
    segs = []
    zk = [z + high[0]] + [z + up] * (n - 2) + [z + high[1]]
    if abs(p_now[2] - zk[0]) > 1e-4:
        path = planner.cartesian_path(p_now, [p_now[0], p_now[1], zk[0]], tr.down(yaw_start), q, tr.FINE_STEP,
                                      grip_closed_q)
        segs.append(("cartesian", path))
        q = path[-1]
    done, base_turn = 0.0, 0.0
    for k in range(n):
        if k > 0 and zk[k] != zk[k - 1]:          # up or down at the exit or entry point, the hand's angle kept
            yk = yaw_now if k == 1 else yaw_end
            path = planner.cartesian_path(np.append(xy[k], zk[k - 1]), np.append(xy[k], zk[k]), tr.down(yk), q,
                                          tr.APPROACH_STEP, grip_closed_q)
            segs.append(("cartesian", path))
            q = path[-1]
        a, b = np.append(xy[k], zk[k]), np.append(xy[k + 1], zk[k])
        if lens[k] < 1e-4:
            continue
        if 0 < k < n - 1 and total > 1e-6:
            d0, t0, A, B = done, base_turn, xy[k], xy[k + 1]

            def rot_at(f, d0=d0, t0=t0, A=A, B=B, L=lens[k]):
                pt = A + (B - A) * f
                tb = t0 + follow * tr.wrap(math.atan2(pt[1], pt[0]) - math.atan2(A[1], A[0]))
                return tr.down(yaw_now + tb + extra * (d0 + L * f) / total)
            y_start = yaw_now + t0 + extra * d0 / total
            base_turn = t0 + follow * tr.wrap(math.atan2(B[1], B[0]) - math.atan2(A[1], A[0]))
            done += lens[k]
            y_stop = yaw_now + base_turn + extra * done / total
            steps = int(math.ceil(abs(y_stop - y_start) / tr.TURN_STEP)) + 1
            path = planner.cartesian_path(a, b, None, q, tr.APPROACH_STEP, grip_closed_q, rot_at=rot_at,
                                          min_steps=steps)
        elif k == 0:
            path = (tr.turning_line(planner, a, b, yaw_start, yaw_now, q, tr.APPROACH_STEP, grip_closed_q)
                    if abs(yaw_now - yaw_start) > 1e-6 else
                    planner.cartesian_path(a, b, tr.down(yaw_now), q, tr.APPROACH_STEP, grip_closed_q))
        else:                                      # into the destination
            y0 = yaw_end if total > 1e-6 else yaw_now
            path = (tr.turning_line(planner, a, b, y0, yaw_end, q, tr.APPROACH_STEP, grip_closed_q)
                    if abs(yaw_end - y0) > 1e-6 else
                    planner.cartesian_path(a, b, tr.down(yaw_end), q, tr.APPROACH_STEP, grip_closed_q))
        segs.append(("cartesian", path))
        q = path[-1]
    return xy, segs, yaw_end


def drop_safe(rack):
    return tr.LOW_ROUTE and item_of(rack).name in DROP_SAFE


def plan_lift_low(planner, rack, slot, q_grasp, grip_closed_q, cap_offset=(0.0, 0.0), yaw=None):
    """The lift of a drop-safe bottle: straight up only until its base is DROP_SAFE_CLEAR above the holder."""
    cap, _ = tr.slot_pose(rack, slot)
    cap = cap + [cap_offset[0], cap_offset[1], 0.0]
    return planner.cartesian_path(cap, [cap[0], cap[1], low_z(rack)],
                                  tr.down(tr.grasp_yaw(rack) if yaw is None else yaw), q_grasp, tr.FINE_STEP,
                                  grip_closed_q)


def plan_place_low(planner, rack, slot, q_from, grip_closed_q, drop=0.0, align=False, from_table=False):
    """The drop-safe carry of a bottle to (rack, slot), from the end of its low lift (above its source position):
    out through a free side of the source position, the shortest free-table path, in through a free side of the
    destination position, all at low_z; the hand keeps its angle and turns to the destination's closing angle on the
    way in; then down into the position (as transfer.plan_place's approach and lowering, aimed with place_shift).
    Raises PlanError if no free path or no plan; the result has the keys of transfer.plan_place plus "drop_safe"."""
    p_now = planner._place(q_from).site_xpos[planner.site].copy()
    yaw_now = tr.hand_yaw(planner, q_from)
    name = item_of(rack).name
    margin = DROP_SAFE_MARGIN_M[name]
    z = low_z(rack, drop)
    src, sslot = source_of(p_now[:2])
    on_table = src is None and from_table
    if src is None and not on_table:
        raise PlanError("drop-safe route: the hand is not over a holder")
    cap, _ = tr.slot_pose(rack, slot)
    yaw_p = tr.nearest_rep(tr.grasp_yaw(rack), yaw_now)
    sh = np.append(tr.place_shift(rack, yaw_p), 0.0)
    aim = cap - sh
    if not on_table and (src, tuple(sslot)) == (rack, tuple(slot)):
        raise PlanError("drop-safe route: a re-seat")
    try:
        return _place_low(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src,
                          sslot, on_table, aim, sh, cap, yaw_p, False)
    except PlanError as exc:
        if not DROP_SAFE_THROUGH:
            raise
        first = exc
    try:     # step 6: no plan through the free sides: also through the holders' other (empty) positions
        out = _place_low(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src,
                         sslot, on_table, aim, sh, cap, yaw_p, True)
    except PlanError as exc:
        second = exc
    else:
        out["drop_safe"]["through"] = True
        return out
    if DROP_SAFE_R_NEAR is None:
        raise PlanError(f"{str(first)[:120]}; through the other positions: {str(second)[:100]}") from None
    global DROP_SAFE_R
    saved = DROP_SAFE_R
    DROP_SAFE_R = (DROP_SAFE_R_NEAR, saved[1])
    out = None
    try:     # step 7: also nearer the arm base, through the free sides first, then the other positions too
        for through in (False, True):
            try:
                out = _place_low(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z,
                                 src, sslot, on_table, aim, sh, cap, yaw_p, through)
                break
            except PlanError as exc:
                third = exc
    finally:
        DROP_SAFE_R = saved
    if out is not None:
        out["drop_safe"]["near_base"] = DROP_SAFE_R_NEAR
        out["drop_safe"]["through"] = through
        return out
    msg = (f"{str(first)[:120]}; through the other positions: {str(second)[:100]}; near the base: "
           f"{str(third)[:80]}")
    if not DROP_SAFE_HIGH:
        raise PlanError(msg) from None
    src, _ = source_of(p_now[:2])
    hi = [(high_up(src) if src is not None else 0.0, 0.0), (high_up(src) if src is not None else 0.0, high_up(rack))]
    fourth = None
    for ex_up, in_up in hi:     # step 13: last, the exit leg (then the entry leg too) high over the holders' items
        if ex_up <= 0.0 and in_up <= 0.0:
            continue
        _HIGH[:] = [ex_up, in_up]
        try:
            out = _place_low(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src,
                             sslot, on_table, aim, sh, cap, yaw_p, True)
        except PlanError as exc:
            fourth = exc
            continue
        finally:
            _HIGH[:] = [0.0, 0.0]
        out["drop_safe"]["through"] = True
        out["drop_safe"]["high"] = {"exit_up_m": round(ex_up, 4), "entry_up_m": round(in_up, 4)}
        return out
    raise PlanError(f"{msg}; high: {str(fourth)[:80]}") from None


# Step 13 (T039g, 250 mL job 0): a source position whose only free side ends within the drop-safe margin of another
# holder (there by 0.8 mm after the job start's measured holder offsets), and whose other sides cross the holder's own
# items, had no drop-safe route, and the operator was called. Tried last, after every drop-safe option: the bottle's exit
# leg (then the entry leg too) runs high enough that its base clears the tops of the items standing in the holder it
# leaves (enters) by DROP_SAFE_CLEAR; it comes back down to the drop-safe height over free table, so the legs over
# free table, and the drop-safe margin from every holder there, are kept. Only over its own source (destination) holder
# can a dropped bottle then land on an item: the compromise the owner chose against calling the operator.
DROP_SAFE_HIGH = True
_HIGH = [0.0, 0.0]               # the exit and entry legs' extra height while the high route is planned


def high_up(rack):
    """How much higher than low_z the carried item's base clears the tops of the items seated in `rack`."""
    rt = cfg.RACKS[rack][0]
    return rt.base_t + 0.0005 + rt.tube.length - rt.grid_z


_HELD = [None]
_TURN_WITH_BASE = [False]


def _place_low(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src, sslot, on_table,
               aim, sh, cap, yaw_p, through):
    """Step 10: an item in HAND_FIXED whose carry cannot be planned with the hand keeping its angle (the wrist would
    turn against a long base turn) is planned again with the hand turning with the base, as before step 10."""
    _HELD[0] = item_of(rack).name
    args = (planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src, sslot, on_table,
            aim, sh, cap, yaw_p, through)
    try:
        out = _place_low_once(*args)
        if _HELD[0] in HAND_FIXED:
            out["drop_safe"]["hand"] = "keeps its angle"
        return out
    except PlanError:
        if _HELD[0] not in HAND_FIXED:
            raise
    _TURN_WITH_BASE[0] = True
    try:
        out = _place_low_once(*args)
    finally:
        _TURN_WITH_BASE[0] = False
    out["drop_safe"]["hand"] = "turns with the base (fallback)"
    return out


def _place_low_once(planner, rack, slot, q_from, grip_closed_q, drop, align, p_now, yaw_now, margin, z, src, sslot,
                    on_table, aim, sh, cap, yaw_p, through):
    ins = side_legs(rack, slot, margin) + (side_legs(rack, slot, margin, True) if through else [])
    if on_table:            # step 5: a bottle picked up from the free table, from where it stands
        outs = [(p_now[:2].copy(), p_now[:2].copy())]
    else:
        outs = side_legs(src, sslot, margin) + (side_legs(src, sslot, margin, True) if through else [])
    options = []
    for o in outs:
        for g in ins:
            found = free_path([o[0]], [g[0]], margin, TABLE_START_MARGIN_M if on_table else None)
            if found is not None:
                options.append(found[2])
    if not options:
        raise PlanError("drop-safe route: no free path")
    options.sort(key=lambda pts: sum(float(np.linalg.norm(pts[k + 1] - pts[k])) for k in range(len(pts) - 1)))
    errors, raised, turns = [], 0.0, None
    # step 5 (moved holder, ideas 1 and 2): if no plan, the exit leg at the source holder's closing angle, and the
    # hand's other half turn on the exit and entry legs (the parallel fingers hold the cap the same way)
    alts = [(None, 0.0)]
    if MOVED_LEG_TURNS:
        alts += [(None, math.pi), (None, -math.pi)]
    if MOVED_LEG_TURNS and not on_table:
        y_src = tr.nearest_rep(tr.grasp_yaw(src), yaw_now)
        for e in (y_src, y_src + math.pi, y_src - math.pi, yaw_now + math.pi, yaw_now - math.pi):
            for f in (0.0, math.pi, -math.pi):
                if abs(e - yaw_now) > 1e-6 and all(a[0] is None or abs(a[0] - e) > 1e-6 or a[1] != f for a in alts):
                    alts.append((e, f))
    for ey, fl in alts:                       # the hand's own angles first (as step 4), then the turns
        for up in (0.0,) + DROP_SAFE_RAISE_M:     # low first; over free table only, a little higher if needed
            for pts in options:               # the shortest path the planner can follow
                try:
                    xy, segs, yaw_p2 = _legs(planner, p_now, pts, aim, z, yaw_now, yaw_p, q_from, grip_closed_q, up,
                                             ey, fl, tuple(_HIGH))
                    turns = (ey, fl)
                    break
                except PlanError as exc:
                    errors.append(str(exc)[:80])
            else:
                continue
            raised = up
            break
        else:
            continue
        break
    else:
        raise PlanError(f"drop-safe route: no plan on {len(options)} free paths: {errors[0]}")
    yaw_p = yaw_p2
    q = segs[-1][1][-1]
    rt = cfg.RACKS[rack][0]
    rot = tr.down(yaw_p)
    above = np.array([aim[0], aim[1], z + _HIGH[1]])      # where the legs end
    if item_of(rack).name in tr.PLACE_OFFSET_HAND:     # step 10: a hand-frame offset at the hand's final angle
        sh = np.append(tr.place_shift(rack, yaw_p), 0.0)
        aim = cap - sh
    entry = aim.copy()
    entry[2] = rt.grid_z + 0.005 + rt.tube.length - rt.tube.cap_h / 2 - drop     # the base 5 mm above the rim
    release = cap + [0, 0, tr.RELEASE_GAP] - sh
    approach = planner.cartesian_path(above, entry, rot, q, tr.FINE_STEP, grip_closed_q)
    lower = planner.cartesian_path(entry, release, rot, approach[-1], tr.FINE_STEP, grip_closed_q)
    return {"transit": [q_ for _, path in segs for q_ in path], "route": segs, "approach": approach, "lower": lower,
            "yaw": yaw_p, "aligned": bool(align), "aim_shift": [float(x) for x in sh[:2]],
            "drop_safe": {"from": ["table", [round(float(v), 4) for v in p_now[:2]]] if on_table else [src, list(sslot)], "points": [[round(float(v), 4) for v in pt] for pt in xy],
                          "raised_m": raised, "turns": None if not turns or turns == (None, 0.0) else
                          [None if turns[0] is None else round(turns[0] - yaw_now, 3), round(turns[1], 3)],
                          "length_m": round(float(sum(np.linalg.norm(np.asarray(xy[k + 1]) - np.asarray(xy[k]))
                                                      for k in range(len(xy) - 1))), 4), "z": round(z, 4)}}


# --- step 5: a bottle standing on the free table (the owner's target: the robot recovers by itself) ------------------
# A bottle that left the hand, or that the cell set down on the free table, is found with the overhead camera's depth
# frame only (the agent's ortho map, agent_id.Ortho and agent_id.level, imported unchanged): an upright cylinder of the
# item's height outside every holder; its cap's top face gives its centre and its lean. Then it is picked up by its cap,
# as from a holder, and carried on the drop-safe route from where it stands (plan_place_low, from_table).
# D75 (find out why a slip drops a bottle): the weight-scaled slip (D73) often leaves the gripper's force just above the
# D40 limit (half the force at the confirmed grasp: 0.51 in two 250 mL cases) while the pads' friction is cut, so the
# bottle slid 14 to 64 mm in the fingers unseen and fell. A bottle's grip check uses a higher share: in every clean
# bottle transfer of steps 2 to 4 the lowest force was the grasp's own (share 1.00).
GRIP_FORCE_FRAC_ITEM = {"bottle100": 0.9, "bottle250": 0.9}   # ASSUMED (real cell: the force reading's noise)
TABLE_START_MARGIN_M = 0.0       # m, a bottle picked from the table: its start (and first leg) needs only to be outside
                                 # every holder's footprint (it is lifted straight up first)
FIND_TOP_TOL_M = 0.012           # ASSUMED: a found top within this of the item's height is a standing item (a 10 degree
                                 # lean raises a 100 mL bottle's top edge by 3.3 mm, lowers its far edge by 6.6 mm)
FIND_HOLDER_GROW_M = 0.01        # ASSUMED: points within this of a holder's footprint belong to the holder
FIND_FACE_BAND_M = 0.012         # the cap's top face: cells within this below the found top, then a plane fit
FIND_FACE_KEEP_M = 0.0015        # plane fit: cells farther than this from the plane are dropped (cap edge, side)
FIND_MIN_FACE_CELLS = 40         # fewer face cells: not judged (a 54 mm cap top is about 360 cells of 2.5 mm)
FIND_MAX_ABOVE_M = 0.25          # points higher than this are the robot
SET_DOWN_LEAN_DEG = 2.0          # D75 (h): a set-down bottle leaning more than this is not picked up again
UPRIGHT_LEAN_DEG = 10.0          # (f): a dropped bottle leaning less than this is picked up again
STILL_MM = 1.0                   # ASSUMED: two looks STILL_WAIT_S apart within this: the bottle stands still
STILL_WAIT_S = 0.3
STILL_LOOKS = 5                  # at most this many looks STILL_WAIT_S apart (a bottle rocking after its fall: in
                                 # development one leaned 3.8 degrees and moved at the first look, then stood upright)
_CALIB = {}


def table_points(depth):
    """World points of a depth frame from the configured camera mount, heights from the table's plane (agent_id.level)."""
    import agent_id as A
    if "c" not in _CALIB:
        _CALIB["c"] = A.CameraCalib.from_config()
    P = _CALIB["c"].points(depth).reshape(-1, 3)
    P, _ = A.level(P)
    return P


def find_standing(depth, name):
    """The items of type `name` standing on the free table (outside every holder as the controller believes them).
    Returns [{"xy", "top_m", "lean_deg", "cells"}], from the camera's depth frame only (no simulator truth)."""
    import agent_id as A
    from scipy import ndimage
    length = next(rt.tube.length for rt, _, _ in cfg.RACKS.values() if rt.tube.name == name)
    P = table_points(depth)
    z = P[:, 2]
    ok = np.isfinite(z) & (z > A.FREE_ABOVE_M) & (z < FIND_MAX_ABOVE_M)
    ok &= np.hypot(P[:, 0], P[:, 1]) > A.ROBOT_BASE_R
    ok &= (np.abs(P[:, 0]) < cfg.TABLE_HALF[0]) & (np.abs(P[:, 1]) < cfg.TABLE_HALF[1])
    for r in cfg.RACKS:
        c, yaw, hw, hh = _holder(r)
        dx, dy = P[:, 0] - c[0], P[:, 1] - c[1]
        lx, ly = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
        ok &= ~((np.abs(lx) < hw + FIND_HOLDER_GROW_M) & (np.abs(ly) < hh + FIND_HOLDER_GROW_M))
    Q = np.full_like(P, np.nan)
    Q[ok] = P[ok]
    om = A.Ortho(Q, np.zeros((len(Q), 3), np.uint8))
    with np.errstate(invalid="ignore"):
        near = np.isfinite(om.Z) & (np.abs(om.Z - length) < FIND_TOP_TOL_M)    # cells at the item's height
    lab, nlab = ndimage.label(near, structure=np.ones((3, 3)))
    out = []
    for k, sl in enumerate(ndimage.find_objects(lab), 1):
        msk = lab[sl] == k
        if msk.sum() < FIND_MIN_FACE_CELLS:
            continue
        zz = om.Z[sl]
        top = float(np.nanmax(np.where(msk, zz, np.nan)))
        a0, a1 = max(sl[0].start - 4, 0), min(sl[0].stop + 4, A.N)
        b0, b1 = max(sl[1].start - 4, 0), min(sl[1].stop + 4, A.N)
        ring = ndimage.binary_dilation(lab[a0:a1, b0:b1] == k, iterations=4) & (lab[a0:a1, b0:b1] != k)
        with np.errstate(invalid="ignore"):
            if np.any(om.Z[a0:a1, b0:b1][ring] > top + 0.005):
                continue                   # part of a taller object (a 250 mL bottle's shoulder)
        ii, jj = np.nonzero(msk & (zz > top - FIND_FACE_BAND_M))
        X = np.column_stack([(ii + sl[0].start) * A.RES - A.HALF + A.RES / 2,
                             (jj + sl[1].start) * A.RES - A.HALF + A.RES / 2, zz[ii, jj]]).astype(float)
        keep = np.ones(len(X), bool)
        coef = np.zeros(3)
        for _ in range(4):
            if keep.sum() < FIND_MIN_FACE_CELLS:
                break
            M = np.column_stack([X[keep, 0], X[keep, 1], np.ones(keep.sum())])
            coef = np.linalg.lstsq(M, X[keep, 2], rcond=None)[0]
            keep = np.abs(X[:, 2] - (coef[0] * X[:, 0] + coef[1] * X[:, 1] + coef[2])) < FIND_FACE_KEEP_M
        if keep.sum() < FIND_MIN_FACE_CELLS:
            continue
        xy = X[keep, :2].mean(axis=0)
        lean = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        out.append({"xy": [round(float(v), 4) for v in xy], "top_m": round(top, 4), "lean_deg": round(lean, 2),
                    "cells": int(keep.sum())})
    return out

